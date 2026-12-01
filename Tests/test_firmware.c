#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <limits.h>
/* Include the real transport and state machine to exercise their static
 * functions with mocked UART/motor outputs. Hardware init is not executed. */
#include "../Hardware/ROSBridge.c"
#define main firmware_main
#include "../User/main.c"
#undef main

static uint32_t mock_ms;
static char tx[2][2048];
static unsigned int tx_length[2];
static unsigned int stops;
static uint8_t mock_enable_level;

uint32_t Timer_GetMs(void) { return mock_ms; }
FlagStatus USART_GetFlagStatus(USART_TypeDef *uart, uint16_t flag)
{
    (void)uart; (void)flag;
    return SET;
}
void USART_SendData(USART_TypeDef *uart, uint16_t value)
{
    unsigned int port = (uart == USART1) ? 0u : 1u;
    assert(tx_length[port] + 1u < sizeof tx[port]);
    tx[port][tx_length[port]++] = (char)value;
    tx[port][tx_length[port]] = '\0';
}
void Motor_StopAll(void) { stops++; }
uint8_t GPIO_ReadInputDataBit(GPIO_TypeDef *port, uint16_t pin)
{
    assert(port == GPIOD && pin == GPIO_Pin_3);
    return mock_enable_level;
}
void GPIO_SetBits(GPIO_TypeDef *port, uint16_t pin) { (void)port; (void)pin; }
void GPIO_ResetBits(GPIO_TypeDef *port, uint16_t pin) { (void)port; (void)pin; }

static void test_enable_switch(void)
{
    mock_enable_level = Bit_RESET; /* OFF connects PD3 to GND. */
    assert(Board_IsEnabled() == 0u);
    mock_enable_level = Bit_SET;   /* ON connects PD3 to 3V3. */
    assert(Board_IsEnabled() == 1u);
}

static uint8_t process(const char *text, ROS_Command *command)
{
    char line[128];
    assert(strlen(text) < sizeof line);
    strcpy(line, text);
    return ROSBridge_ProcessLine(line, command);
}

static void feed(unsigned int port, const char *text)
{
    ROS_RxContext *ctx = &rx_context[port];
    while (*text)
    {
        uint16_t next = (uint16_t)((ctx->head + 1u) % RX_BUFFER_SIZE);
        assert(next != ctx->tail);
        ctx->buffer[ctx->head] = (uint8_t)*text++;
        ctx->head = next;
    }
}

static void test_diagnostics(void)
{
    ROS_Command c;
    uint32_t counts[4] = {0u, UINT32_MAX, 1496u, 42u};
    diagnostics_enabled = 0u;
    assert(!process("TEST,A,120", &c));
    mock_ms = 123u;
    last_valid_command_ms = 10u;
    assert(!process("DIAG", &c));
    assert(diagnostics_enabled && last_valid_command_ms == 10u);
    assert(process("TEST,A,-1600", &c));
    assert(c.command == ROS_CMD_TEST && c.test_motor == 0u && c.test_pwm == -1600);
    assert(process("TEST,D,0", &c) && c.test_motor == 3u);
    mock_ms++;
    assert(!process("TEST,A,1601", &c));
    assert(process("BOOST,A,6000", &c) && c.test_pwm == 6000);
    assert(process("BOOST,C,-6000", &c) && c.test_motor == MOTOR_C && c.test_pwm == -6000);
    assert(!process("BOOST,A,6001", &c));
    assert(!process("BOOST,A,42949672960", &c));
    assert(!process("BOOST,A,", &c));
    assert(!process("BOOST,E,2400", &c));
    assert(!process("BOOS", &c));
    mock_ms++;
    assert(!process("TEST,E,100", &c));
    assert(!process("TEST,A,", &c));
    assert(!process("TEST,A,42949672960", &c));
    assert(!process("TEST,A,120junk", &c));
    assert(ROSBridge_GetCommandAgeMs() == 1u);
    memset(tx_length, 0, sizeof tx_length);
    ROSBridge_SendEncoder(123u, 0u, counts);
    assert(strstr(tx[0], "ENC,MS=123,EN=0,RAW_A=0,RAW_B=4294967295,RAW_C=1496,RAW_D=42"));
    assert(strlen(tx[0]) < 160u);
    assert(strcmp(tx[0], tx[1]) == 0);
    test_active = 1u; test_motor = MOTOR_B; test_pwm = -1600;
    settle_ticks = 0u; motor_pwm[MOTOR_B] = 0;
    assert(Drive_CalculateOutput(MOTOR_A, 0.0f) == 0);
    assert(Drive_CalculateOutput(MOTOR_B, 0.0f) == -120);
    motor_pwm[MOTOR_B] = -1560;
    assert(Drive_CalculateOutput(MOTOR_B, 0.0f) == -1600);
    settle_ticks = 1u;
    assert(Drive_CalculateOutput(MOTOR_B, 0.0f) == 0);
    Drive_EnterState(DRIVE_STOP, "ROS_STOP");
    assert(!test_active && test_pwm == 0);
    test_locked = 0u;
    mock_enable_level = Bit_RESET;
    c.test_motor = MOTOR_A; c.test_pwm = 120;
    Drive_ApplyTest(&c);
    assert(drive_state == DRIVE_STOP && !test_active);
    mock_enable_level = Bit_SET;
    mock_ms = UINT32_MAX - 100u;
    Drive_ApplyTest(&c);
    assert(test_active && test_started_ms == mock_ms && settle_ticks == 1u);
    mock_ms = 100u;
    Drive_ApplyTest(&c);
    assert(test_started_ms == UINT32_MAX - 100u); /* heartbeat cannot extend */
    assert(!Drive_TestTimedOut());
    mock_ms = 7899u;
    assert(Drive_TestTimedOut()); /* 8000ms including uint32 wrap */
    assert(test_locked && !test_active && drive_state == DRIVE_STOP);
    Drive_ApplyTest(&c);
    assert(!test_active && drive_state == DRIVE_STOP); /* cannot restart */
    test_locked = 0u;
    diagnostics_enabled = 0u;
    memset(tx_length, 0, sizeof tx_length);
}

static void test_geometry(void)
{
    /* Recover body velocity from the four tangent projections. This checks
     * translations produce no yaw and rotation produces no translation. */
    MotionId m;
    for (m = MOTION_FORWARD; m <= MOTION_CCW; m++)
    {
        int16_t w[4];
        int forward, left, ccw;
        Motion_GetTargets(m, 40u, w);
        forward = -w[0] + w[1] - w[2] + w[3];
        left = w[0] + w[1] - w[2] - w[3];
        ccw = w[0] + w[1] + w[2] + w[3];
        assert(forward == ((m == MOTION_FORWARD) ? 160 : (m == MOTION_BACKWARD) ? -160 : 0));
        assert(left == ((m == MOTION_LEFT) ? 160 : (m == MOTION_RIGHT) ? -160 : 0));
        assert(ccw == ((m == MOTION_CCW) ? 160 : (m == MOTION_CW) ? -160 : 0));
    }
}

static void test_parser_and_watchdog(void)
{
    static const char *bad[] = {"", "R", "RU", "RUNX", "FWD,", "LEFT,-40", "CW,19",
        "CCW,81", "RUN,0", "BACK,4294967336", "RIGHT,40,1", "FWD,40junk", "STOP,40", "STATUS"};
    static const char *commands[] = {"FWD", "BACK", "LEFT", "RIGHT", "CW", "CCW"};
    ROS_Command c;
    unsigned int i;
    for (i = 0u; i < 6u; i++)
    {
        assert(process(commands[i], &c));
        assert(c.motion == (MotionId)(MOTION_FORWARD + i));
        assert(c.target_rpm == 40u);
    }
    mock_ms = 100u;
    assert(process(" \trun, 20 \t", &c));
    assert(c.command == ROS_CMD_RUN && c.motion == MOTION_FORWARD && c.target_rpm == 20u);
    assert(process("ccw,80", &c) && c.motion == MOTION_CCW && c.target_rpm == 80u);
    mock_ms = 600u;
    for (i = 0u; i < sizeof bad / sizeof bad[0]; i++) assert(!process(bad[i], &c));
    assert(!process("PING", &c));
    assert(ROSBridge_GetCommandAgeMs() == ROS_COMMAND_TIMEOUT_MS);
    assert(strcmp(tx[0], "PONG\r\n") == 0 && strcmp(tx[0], tx[1]) == 0);
    assert(process("STOP", &c) && c.command == ROS_CMD_STOP && c.motion == MOTION_STOP);
    assert(ROSBridge_GetCommandAgeMs() == 0u);
    mock_ms = UINT32_MAX - 20u;
    assert(process("LEFT", &c));
    mock_ms = 30u;
    assert(ROSBridge_GetCommandAgeMs() == 51u);

    feed(0u, "FWD,4");
    assert(!ROSBridge_PollCommand(&c));
    feed(0u, "0\r\n");
    assert(ROSBridge_PollCommand(&c) && c.motion == MOTION_FORWARD);
    feed(1u, "LEFT,30\nSTOP\n");
    assert(ROSBridge_PollCommand(&c) && c.motion == MOTION_LEFT && c.target_rpm == 30u);
    assert(ROSBridge_PollCommand(&c) && c.command == ROS_CMD_STOP);
    assert(!ROSBridge_PollCommand(&c));
    /* Overlong line must be discarded, not interpreted as a new command. */
    for (i = 0u; i < 70u; i++) feed(1u, "X");
    feed(1u, "FWD\nRIGHT,40\n");
    assert(ROSBridge_PollCommand(&c) && c.motion == MOTION_RIGHT);
}

static void test_state_and_feedback(void)
{
    unsigned int i, before;
    ROS_Status status;
    for (i = 0u; i < MOTOR_COUNT; i++) PID_Init(&wheel_pid[i]);
    Drive_ApplyTarget(MOTION_LEFT, 40u);
    Drive_EnterState(DRIVE_RUN, "ROS_RUN");
    assert(wheel_pid[0].target == 40.0f && wheel_pid[1].target == 40.0f);
    wheel_pid[0].integral = 123.0f;
    before = stops;
    Drive_ApplyTarget(MOTION_LEFT, 40u);
    assert(stops == before && wheel_pid[0].integral == 123.0f);
    Drive_ApplyTarget(MOTION_RIGHT, 40u);
    assert(stops > before && settle_ticks == 1u && wheel_pid[0].integral == 0.0f);
    Drive_EnterState(DRIVE_STOP, "TIMEOUT");
    assert(motion == MOTION_STOP && settle_ticks == 0u);
    for (i = 0u; i < MOTOR_COUNT; i++) assert(wheel_target[i] == 0 && motor_pwm[i] == 0);

    memset(&status, 0, sizeof status);
    status.running = 1u;
    status.motion = MOTION_LEFT;
    status.target_rpm = 40u;
    status.reason = "ROS_RUN";
    Motion_GetTargets(status.motion, 40u, status.wheel_target);
    for (i = 0u; i < 4u; i++) status.actual_rpm[i] = status.wheel_target[i];
    memset(tx_length, 0, sizeof tx_length);
    ROSBridge_SendStatus(&status);
    assert(strstr(tx[0], "MOTION=LEFT") && strstr(tx[0], "ACTUAL_RPM=40,"));
    assert(strstr(tx[0], "TARGET_A=40,TARGET_B=40,TARGET_C=-40,TARGET_D=-40"));
    assert(strcmp(tx[0], tx[1]) == 0);
    /* Worst-case numeric widths must fit the on-target status buffer. */
    status.age_ms = UINT32_MAX;
    status_sequence = UINT32_MAX - 1u;
    status.target_rpm = UINT16_MAX;
    status.command_valid = UINT8_MAX;
    status.motion = MOTION_RIGHT;
    status.running = 0u;
    status.reason = "HW_DISABLED";
    for (i = 0u; i < 4u; i++)
        status.wheel_target[i] = status.actual_rpm[i] = status.pwm[i] = INT16_MIN;
    memset(tx_length, 0, sizeof tx_length);
    ROSBridge_SendStatus(&status);
    assert(tx_length[0] < 448u);
}

static void test_c_commissioning_output(void)
{
    unsigned int i;
    static const float captured_rpm[] = {0.0f, -258.0f, 10.0f, -635.0f,
                                         -1755.0f, 40.0f, -1066.0f};
    assert(MOTOR_SIGN_B == -1 && MOTOR_SIGN_C == -1);
    Drive_ApplyTarget(MOTION_FORWARD, 20u);
    Drive_EnterState(DRIVE_RUN, "ROS_RUN");
    assert(Drive_CalculateOutput(MOTOR_C, -1755.0f) == 0); /* reversal guard */
    settle_ticks = 0u;
    for (i = 0u; i < 20u; i++)
    {
        int16_t before = motor_pwm[MOTOR_C];
        motor_pwm[MOTOR_C] = Drive_CalculateOutput(MOTOR_C,
            captured_rpm[i % (sizeof captured_rpm / sizeof captured_rpm[0])]);
        assert(motor_pwm[MOTOR_C] <= before);
        assert(before - motor_pwm[MOTOR_C] <= C_OPEN_LOOP_SLEW_STEP);
    }
    assert(motor_pwm[MOTOR_C] == -1200);
    /* Same heartbeat must keep the established output; overspeed cannot cut it. */
    Drive_ApplyTarget(MOTION_FORWARD, 20u);
    assert(Drive_CalculateOutput(MOTOR_C, -1755.0f) == -1200);
    Drive_ApplyTarget(MOTION_BACKWARD, 80u);
    assert(motor_pwm[MOTOR_C] == 0);
    assert(Drive_CalculateOutput(MOTOR_C, 0.0f) == 0);
    settle_ticks = 0u;
    for (i = 0u; i < 40u; i++)
        motor_pwm[MOTOR_C] = Drive_CalculateOutput(MOTOR_C, -1755.0f);
    assert(motor_pwm[MOTOR_C] == C_OPEN_LOOP_MAX_PWM);
    Drive_EnterState(DRIVE_STOP, "ROS_STOP");
    assert(motor_pwm[MOTOR_C] == 0);
    assert(Drive_CalculateOutput(MOTOR_C, 1000.0f) == 0);
}

static void test_pid_drive_direction(void)
{
    PID_Controller pid;
    unsigned int i;
    PID_Init(&pid);
    PID_SetParam(&pid, 25.0f, 0.8f, 2.0f);
    PID_SetTarget(&pid, -20.0f);
    assert(PID_Calc(&pid, 0.0f) < 0.0f);
    /* Captured on C: overspeed used to command +4638 and reverse the wheel. */
    assert(PID_Calc(&pid, -191.0f) == 0.0f);
    PID_SetTarget(&pid, 20.0f);
    assert(PID_Calc(&pid, 0.0f) > 0.0f);
    assert(PID_Calc(&pid, 191.0f) == 0.0f);
    /* Persistent overspeed must not build an integral in the wrong direction. */
    PID_SetTarget(&pid, 20.0f);
    for (i = 0u; i < 100u; i++) assert(PID_Calc(&pid, 50.0f) == 0.0f);
    assert(pid.integral == 0.0f);
    assert(PID_Calc(&pid, 0.0f) > 0.0f);
    /* Saturation must not accumulate more integral; command reversal resets it. */
    PID_SetParam(&pid, 1000.0f, 0.8f, 0.0f);
    PID_SetTarget(&pid, 20.0f);
    for (i = 0u; i < 100u; i++) assert(PID_Calc(&pid, 0.0f) == pid.out_max);
    assert(pid.integral == 0.0f);
    PID_SetTarget(&pid, -20.0f);
    assert(PID_Calc(&pid, 0.0f) == -pid.out_max);
    PID_SetTarget(&pid, 0.0f);
    assert(PID_Calc(&pid, 100.0f) == 0.0f);
}

int main(void)
{
    assert(GEAR_RATIO == 20.0f);
    assert(Encoder_CountsToRPM(880, 1000u) > 59.99f);
    assert(Encoder_CountsToRPM(880, 1000u) < 60.01f);
    assert(Encoder_CountsToRPM(44, 50u) > 59.99f);
    assert(Encoder_CountsToRPM(-44, 50u) < -59.99f);
    assert(Encoder_CountsToRPM(0, 50u) == 0.0f);
    assert(Encoder_CountsToRPM(44, 0u) == 0.0f);
    test_enable_switch();
    test_diagnostics();
    test_geometry();
    test_parser_and_watchdog();
    test_state_and_feedback();
    test_pid_drive_direction();
    test_c_commissioning_output();
    puts("PASS: omni geometry, commands, serial framing, heartbeat age, direction switch, status bounds, PID overspeed and anti-windup, C ramp and captured-feedback regression");
    return 0;
}

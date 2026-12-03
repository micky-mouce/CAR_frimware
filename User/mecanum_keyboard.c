#include "stm32f4xx.h"
#include "Board.h"
#include "Timer.h"
#include "Motor.h"
#include "Encoder.h"
#include "OLED.h"
#include "PS2.h"
#include "MecanumTest.h"
#include "ROSBridge.h"
#include "Battery.h"
#ifndef C30D_MECANUM_TEST
#error Build with EXTRA_DEFS=-DC30D_MECANUM_TEST for R3 motor polarity
#endif

/* Keyboard-only drive. PS2 bus stays initialized but cannot command motors. */
volatile uint32_t keyboard_diag[8];
static MotionId motion = MOTION_STOP;
/* Legacy RUN rpm field is retained for wire compatibility only. */
#define KEYBOARD_PWM 3025
#if MC_TEST_PWM != KEYBOARD_PWM
#error Build keyboard firmware with EXTRA_DEFS="-DC30D_MECANUM_TEST -DMC_TEST_PWM=3025"
#endif
static uint16_t speed = 40u;
static int16_t output[4], rpm[4];
static MC_TestState drive;
static const char *reason = "BOOT";

static uint8_t action_for(MotionId m)
{
    /* ROS MotionId orders CW before CCW; test mixer orders CCW before CW. */
    static const uint8_t action[7] = {0,1,2,3,4,6,5};
    return (unsigned)m <= MOTION_CCW ? action[m] : 0u;
}

static void stop(const char *why)
{
    uint8_t i;
    for (i = 0u; i < 4u; i++) Encoder_SetCommand(i, 0);
    Motor_StopAll();
    motion = MOTION_STOP;
    drive.moving = drive.action = 0u;
    /* STOP releases the virtual PS2 buttons. Faults also require rearming. */
    if (why[0] == 'H' || why[0] == 'T')
        drive.armed = drive.neutral_count = 0u;
    for (i = 0u; i < 4u; i++) drive.pwm[i] = 0;
    reason = why;
    for (i = 0u; i < 4u; i++) output[i] = 0;
}

int main(void)
{
    ROS_Command cmd;
    uint32_t last_status = 0u, last_display = 0u, last_drive = 0u;
    uint8_t i;
    Board_Init();
    Timer_Init();
    Motor_Init();
    PS2_Init();
    Encoder_Init();
    Battery_Init();
    ROSBridge_Init();
    OLED_Init();
    stop("BOOT");
    ROSBridge_SendReady();
    while (1)
    {
        uint32_t now = Timer_GetMs();
        uint8_t power_ok;
        Battery_Update(now);
        power_ok = PowerGuard_Allow(Battery_State(), now);
        while (ROSBridge_PollCommand(&cmd))
        {
            if (cmd.command == ROS_CMD_STOP) stop("ROS_STOP");
            else if (cmd.command == ROS_CMD_RUN)
            {
                if (!power_ok || !Board_IsEnabled()) stop("HW_DISABLED");
                else
                {
                    motion = cmd.motion;
                    speed = cmd.target_rpm;
                    reason = "ROS_RUN";
                }
            }
            else stop("ROS_STOP"); /* single-wheel/BOOST ignored in this build */
        }
        if (!power_ok || !Board_IsEnabled()) stop("HW_DISABLED");
        else if (motion != MOTION_STOP &&
                 (!ROSBridge_HasValidCommand() ||
                  ROSBridge_GetCommandAgeMs() >= ROS_COMMAND_TIMEOUT_MS))
            stop("TIMEOUT");

        /* Exactly the PS2 motor state machine: neutral arm, R2 deadman,
         * X mixing, zero step on action changes and 120 PWM / 30 ms slew.
         * A fresh keyboard RUN acts as held R2 + the corresponding PS2 key. */
        if ((uint32_t)(now - last_drive) > 100u) stop("TIMEOUT");
        if ((uint32_t)(now - last_drive) >= 30u)
        {
            static const uint16_t buttons[7] = {0, 0x10, 0x40, 0x80, 0x20, 0x400, 0x800};
            uint8_t action = action_for(motion);
            uint16_t held = action ? (uint16_t)(0x200u | buttons[action]) : 0u;
            uint8_t fresh = ROSBridge_HasValidCommand() &&
                            ROSBridge_GetCommandAgeMs() < ROS_COMMAND_TIMEOUT_MS;
            last_drive = now;
            MC_TestStep(&drive, now, fresh, power_ok && Board_IsEnabled(), held);
            for (i = 0u; i < 4u; i++)
            {
                output[i] = drive.pwm[i];
                Encoder_SetCommand(i, output[i]);
                Motor_SetCommand((MotorId)i, output[i]);
            }
        }
        if (speed_update_flag)
        {
            speed_update_flag = 0u;
            for (i = 0u; i < 4u; i++)
            {
                float measured = Encoder_GetRPM(i, CONTROL_PERIOD_MS);
                rpm[i] = (int16_t)(measured + (measured >= 0 ? 0.5f : -0.5f));
            }
        }
        if ((uint32_t)(now - last_status) >= 100u)
        {
            ROS_Status status;
            uint32_t counts[4];
            int16_t targets[4];
            last_status = now;
            MC_TestMix(action_for(motion), speed, targets);
            status.running = drive.moving;
            status.motion = motion;
            status.target_rpm = status.running ? speed : 0u;
            status.age_ms = ROSBridge_GetCommandAgeMs();
            status.command_valid = ROSBridge_HasValidCommand();
            status.reason = reason;
            for (i = 0u; i < 4u; i++)
            {
                status.wheel_target[i] = targets[i];
                status.actual_rpm[i] = rpm[i];
                status.pwm[i] = output[i];
                counts[i] = Encoder_GetTotal(i);
            }
            ROSBridge_SendStatus(&status);
            if (ROSBridge_DiagnosticsEnabled())
                ROSBridge_SendEncoder(now, Board_IsEnabled(), counts);
            keyboard_diag[0] = now;
            keyboard_diag[1] = motion;
            keyboard_diag[2] = Board_IsEnabled();
            keyboard_diag[3] = ROSBridge_GetCommandAgeMs();
            for (i = 0u; i < 4u; i++) keyboard_diag[4u+i] = (int32_t)output[i];
        }
        if ((uint32_t)(now - last_display) >= 200u)
        {
            last_display = now;
            OLED_Clear();
            OLED_ShowString(1, 1, "MEC X KEYBOARD");
            OLED_ShowString(2, 1, (char *)Motion_Name(motion));
            OLED_ShowString(3, 1, Board_IsEnabled() ? "MOTOR SW ON" : "MOTOR SW OFF");
            OLED_ShowString(4, 1, "PWM");
            OLED_ShowNum(4, 6, KEYBOARD_PWM, 4);
            for (i = 0u; i < 4u; i++)
            {
                OLED_ShowChar(5u+i, 1, 'A'+i);
                OLED_ShowSignedNum(5u+i, 4, output[i], 4);
            }
            OLED_Refresh();
            ROSBridge_SendPower(Battery_State()->mv, Battery_Raw(),
                                Battery_State()->fault, power_ok, 0u,
                                Board_IsEnabled(), output);
            Board_SetLed(motion != MOTION_STOP);
        }
    }
}

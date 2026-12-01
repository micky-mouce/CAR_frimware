#include "stm32f4xx.h"
#include "Board.h"
#include "Timer.h"
#include "Motor.h"
#include "Encoder.h"
#include "OLED.h"
#include "PS2.h"
#include "MecanumTest.h"
#include "ROSBridge.h"
#ifndef C30D_MECANUM_TEST
#error Build with EXTRA_DEFS=-DC30D_MECANUM_TEST for R3 motor polarity
#endif

/* Keyboard-only drive. PS2 bus stays initialized but cannot command motors. */
volatile uint32_t keyboard_diag[8];
static MotionId motion = MOTION_STOP;
static uint16_t speed = 40u;
static int16_t output[4], rpm[4];
static uint8_t settling;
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
    settling = 0u;
    reason = why;
    for (i = 0u; i < 4u; i++) output[i] = 0;
}

int main(void)
{
    ROS_Command cmd;
    uint32_t last_status = 0u, last_display = 0u;
    uint8_t i;
    Board_Init();
    Timer_Init();
    Motor_Init();
    PS2_Init();
    Encoder_Init();
    ROSBridge_Init();
    OLED_Init();
    stop("BOOT");
    ROSBridge_SendReady();
    while (1)
    {
        uint32_t now = Timer_GetMs();
        while (ROSBridge_PollCommand(&cmd))
        {
            if (cmd.command == ROS_CMD_STOP) stop("ROS_STOP");
            else if (cmd.command == ROS_CMD_RUN)
            {
                if (!Board_IsEnabled()) stop("HW_DISABLED");
                else
                {
                    if (motion != cmd.motion)
                    {
                        stop("ROS_STOP");
                        settling = 1u;
                    }
                    motion = cmd.motion;
                    speed = cmd.target_rpm;
                    reason = "ROS_RUN";
                }
            }
            else stop("ROS_STOP"); /* single-wheel/BOOST ignored in this build */
        }
        if (!Board_IsEnabled()) stop("HW_DISABLED");
        else if (motion != MOTION_STOP &&
                 (!ROSBridge_HasValidCommand() ||
                  ROSBridge_GetCommandAgeMs() >= ROS_COMMAND_TIMEOUT_MS))
            stop("TIMEOUT");

        if (speed_update_flag)
        {
            int16_t target[4];
            speed_update_flag = 0u;
            MC_TestMix(action_for(motion), (int16_t)(speed * 15u), target);
            for (i = 0u; i < 4u; i++)
            {
                float measured = Encoder_GetRPM(i, CONTROL_PERIOD_MS);
                rpm[i] = (int16_t)(measured + (measured >= 0 ? 0.5f : -0.5f));
                if (motion == MOTION_STOP || settling) output[i] = 0;
                else if (target[i] > output[i] + 120) output[i] += 120;
                else if (target[i] < output[i] - 120) output[i] -= 120;
                else output[i] = target[i];
                Encoder_SetCommand(i, output[i]);
                Motor_SetCommand((MotorId)i, output[i]);
            }
            if (settling) settling--;
        }
        if ((uint32_t)(now - last_status) >= 100u)
        {
            ROS_Status status;
            uint32_t counts[4];
            int16_t targets[4];
            last_status = now;
            MC_TestMix(action_for(motion), speed, targets);
            status.running = motion != MOTION_STOP;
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
            OLED_ShowNum(4, 6, speed * 15u, 4);
            for (i = 0u; i < 4u; i++)
            {
                OLED_ShowChar(5u+i, 1, 'A'+i);
                OLED_ShowSignedNum(5u+i, 4, output[i], 4);
            }
            OLED_Refresh();
            Board_SetLed(motion != MOTION_STOP);
        }
    }
}

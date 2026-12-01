#include "stm32f4xx.h"
#include "Board.h"
#include "Timer.h"
#include "Motor.h"
#include "Encoder.h"
#include "OLED.h"
#include "PS2.h"
#include "MecanumTest.h"
#include "Battery.h"
#include "ROSBridge.h"
#ifndef C30D_MECANUM_TEST
#error Build with EXTRA_DEFS=-DC30D_MECANUM_TEST to bypass old chassis polarity
#endif

volatile uint32_t mecanum_diag[16];
volatile uint32_t mecanum_encoder[4];

int main(void)
{
    static MC_TestState state;
    uint32_t last_poll = 0u, last_display = 0u;
    uint8_t packet[9] = {0}, valid = 0u, i;
    uint16_t buttons = 0u;
    Board_Init();
    Timer_Init();
    Motor_Init();
    Encoder_Init();
    PS2_Init();
    Battery_Init();
    ROSBridge_Init(); /* diagnostic output only, no command polling */
    OLED_Init();
    while (1)
    {
        uint32_t now = Timer_GetMs();
        const PowerGuard *power;
        uint8_t power_ok;
        Battery_Update(now);
        power=Battery_State();
        power_ok=PowerGuard_Allow(power,now);
        if (speed_update_flag)
        {
            speed_update_flag = 0u;
            for (i = 0u; i < 4u; i++)
            {
                (void)Encoder_GetDelta(i);
                mecanum_encoder[i] = Encoder_GetTotal(i);
            }
        }
        if (!power_ok || !Board_IsEnabled() || (uint32_t)(now - last_poll) > 100u)
        {
            Motor_StopAll();
            state.armed = state.moving = state.neutral_count = state.action = 0u;
            for (i = 0u; i < 4u; i++) state.pwm[i] = 0;
        }
        if ((uint32_t)(now - last_poll) >= 30u)
        {
            last_poll = now;
            valid = PS2_Read(packet);
            buttons = valid ? (uint16_t)((uint16_t)(uint8_t)~packet[3] |
                                ((uint16_t)(uint8_t)~packet[4] << 8)) : (uint16_t)0;
            MC_TestStep(&state, now, valid, power_ok && Board_IsEnabled(), buttons);
            for (i = 0u; i < 4u; i++)
                Motor_SetCommand((MotorId)i, state.pwm[i]);
            mecanum_diag[0] = now;
            mecanum_diag[1] = valid;
            mecanum_diag[2] = buttons;
            mecanum_diag[3] = state.armed;
            mecanum_diag[4] = state.action;
            mecanum_diag[5] = Board_IsEnabled();
            for (i = 0u; i < 4u; i++) mecanum_diag[6u+i] = (int32_t)state.pwm[i];
            for (i = 0u; i < 6u; i++) mecanum_diag[10u+i] = packet[i];
        }
        if ((uint32_t)(now - last_display) >= 200u)
        {
            last_display = now;
            OLED_Clear();
            OLED_ShowString(1, 1, "BATT");
            OLED_ShowNum(1,6,power->mv/1000u,2);
            OLED_ShowChar(1,8,'.');
            OLED_ShowNum(1,9,(power->mv%1000u)/10u,2);
            OLED_ShowChar(1,11,'V');
            OLED_ShowString(2, 1, valid ? "LINK OK" : "WAIT PS2");
            OLED_ShowString(3, 1, power->fault==POWER_HIGH ? "HIGH VOLT STOP" :
                (power->fault==POWER_ADC_FAULT ? "ADC FAULT STOP" :
                (!power_ok ? "CHECK BATTERY" :
                (power->mv<POWER_WARN_MV ? "LOW BATT WARN" :
                (!Board_IsEnabled() ? "MOTOR SW OFF" :
                (state.armed ? "HOLD R2 TO RUN" : "RELEASE KEYS"))))));
            OLED_ShowString(4, 1, power->fault ? "RESTART NEEDED" : (char *)MC_TestName(state.action));
            for (i = 0u; i < 4u; i++)
            {
                OLED_ShowChar(5u+i, 1, 'A'+i);
                OLED_ShowSignedNum(5u+i, 4, state.pwm[i], 4);
            }
            OLED_Refresh();
            ROSBridge_SendPower(power->mv,Battery_Raw(),power->fault,power_ok,
                                valid,Board_IsEnabled(),state.pwm);
            Board_SetLed(valid);
        }
    }
}

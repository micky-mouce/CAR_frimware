#include "stm32f4xx.h"
#include "Board.h"
#include "Timer.h"
#include "Motor.h"
#include "OLED.h"
#include "PS2.h"

/* Observable through ST-Link without any serial connection. */
volatile uint32_t ps2_diag[12];

int main(void)
{
    uint32_t last_poll = 0u, last_display = 0u;
    uint8_t packet[9] = {0};
    uint8_t valid = 0u, i;
    Board_Init();
    Timer_Init();
    Motor_Init();
    PS2_Init();
    OLED_Init();
    while (1)
    {
        Motor_StopAll();
        if ((uint32_t)(Timer_GetMs() - last_poll) >= 30u)
        {
            last_poll = Timer_GetMs();
            valid = PS2_Read(packet);
            ps2_diag[0] = last_poll;
            ps2_diag[1] = valid;
            if (valid) ps2_diag[2]++;
            for (i = 0u; i < 9u; i++) ps2_diag[i + 3u] = packet[i];
        }
        if ((uint32_t)(Timer_GetMs() - last_display) >= 200u)
        {
            last_display = Timer_GetMs();
            OLED_Clear();
            OLED_ShowString(1, 1, "PS2 TEST");
            OLED_ShowString(2, 1, valid ? "LINK OK" : "WAIT PS2");
            OLED_ShowString(3, 1, "MOTORS OFF");
            OLED_ShowString(4, 1, "MODE");
            OLED_ShowNum(4, 7, packet[1], 3);
            OLED_ShowString(5, 1, "BTN");
            OLED_ShowNum(5, 5, valid ? ((uint8_t)~packet[3]) : 0u, 3);
            OLED_ShowNum(5, 10, valid ? ((uint8_t)~packet[4]) : 0u, 3);
            OLED_ShowString(6, 1, "LX LY");
            OLED_ShowNum(6, 7, valid && packet[1] != 0x41u ? packet[7] : 0u, 3);
            OLED_ShowNum(6, 11, valid && packet[1] != 0x41u ? packet[8] : 0u, 3);
            OLED_ShowString(7, 1, "RX RY");
            OLED_ShowNum(7, 7, valid && packet[1] != 0x41u ? packet[5] : 0u, 3);
            OLED_ShowNum(7, 11, valid && packet[1] != 0x41u ? packet[6] : 0u, 3);
            OLED_ShowString(8, 1, "UP SEC");
            OLED_ShowNum(8, 8, (Timer_GetMs() / 1000u) % 100000u, 5);
            OLED_Refresh();
            Board_SetLed(valid);
        }
    }
}

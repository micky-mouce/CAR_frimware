#include "PS2.h"
#include "Timer.h"

#define CLK GPIO_Pin_0
#define CS  GPIO_Pin_1
#define CMD GPIO_Pin_2
#define DAT GPIO_Pin_3

static uint32_t initialized_ms;
static void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = (SystemCoreClock / 1000000u) * us;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {}
}

void PS2_Init(void)
{
    GPIO_InitTypeDef io;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    /* Set output latches before enabling outputs: no initial low pulse. */
    GPIO_SetBits(GPIOC, CLK | CS | CMD);
    GPIO_StructInit(&io);
    io.GPIO_Pin = CLK | CS | CMD;
    io.GPIO_Mode = GPIO_Mode_OUT;
    io.GPIO_OType = GPIO_OType_PP;
    io.GPIO_Speed = GPIO_Speed_2MHz;
    io.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOC, &io);
    io.GPIO_Pin = DAT;
    io.GPIO_Mode = GPIO_Mode_IN;
    GPIO_Init(GPIOC, &io);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    initialized_ms = Timer_GetMs();
}

static uint8_t transfer(uint8_t value)
{
    uint8_t received = 0u;
    uint8_t bit;
    for (bit = 0u; bit < 8u; bit++)
    {
        if (value & (1u << bit)) GPIO_SetBits(GPIOC, CMD);
        else GPIO_ResetBits(GPIOC, CMD);
        GPIO_ResetBits(GPIOC, CLK);
        delay_us(16u);
        GPIO_SetBits(GPIOC, CLK);
        if (GPIO_ReadInputDataBit(GPIOC, DAT)) received |= (1u << bit);
        delay_us(16u);
    }
    GPIO_SetBits(GPIOC, CMD);
    delay_us(16u);
    return received;
}

uint8_t PS2_Read(uint8_t packet[9])
{
    uint8_t i;
    /* Allow the receiver to boot before the first transaction. */
    if ((uint32_t)(Timer_GetMs() - initialized_ms) < 1000u) return 0u;
    GPIO_ResetBits(GPIOC, CS);
    delay_us(16u);
    for (i = 0u; i < 9u; i++)
        packet[i] = transfer(i == 0u ? 0x01u : (i == 1u ? 0x42u : 0u));
    GPIO_SetBits(GPIOC, CS | CLK | CMD);
    return packet[2] == 0x5au &&
           (packet[1] == 0x41u || packet[1] == 0x73u || packet[1] == 0x79u);
}

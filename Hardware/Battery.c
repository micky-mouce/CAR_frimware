#include "stm32f4xx.h"
#include "Timer.h"
#include "Battery.h"

static PowerGuard guard;
static uint32_t last_sample;
static uint16_t raw;

void Battery_Init(void)
{
    GPIO_InitTypeDef io;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);
    GPIO_StructInit(&io);
    io.GPIO_Pin=GPIO_Pin_0;
    io.GPIO_Mode=GPIO_Mode_AN;
    io.GPIO_PuPd=GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOB,&io);
    ADC->CCR=(ADC->CCR & ~(3u<<16)) | (3u<<16); /* APB2 / 8 */
    ADC1->CR1=0u;
    ADC1->CR2=0u;
    ADC1->SMPR2=(7u<<24); /* channel8, 480 cycles */
    ADC1->SQR1=0u;
    ADC1->SQR2=0u;
    ADC1->SQR3=8u;
    ADC1->CR2=ADC_CR2_ADON;
    last_sample=Timer_GetMs();
}

void Battery_Update(uint32_t now)
{
    uint32_t started;
    if ((uint32_t)(now-last_sample)<50u) return;
    /* A stale sampler is a latched fault, not an automatic restart. */
    if (guard.samples && (uint32_t)(now-guard.last_ms)>POWER_FRESH_MS)
        PowerGuard_Sample(&guard,now,0u,0u);
    last_sample=now;
    ADC1->SR=0u;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    started=Timer_GetMs();
    while (!(ADC1->SR & ADC_SR_EOC))
    {
        if ((uint32_t)(Timer_GetMs()-started)>=2u)
        {
            PowerGuard_Sample(&guard,now,0u,0u);
            return;
        }
    }
    raw=(uint16_t)(ADC1->DR & 0xfffu);
    PowerGuard_Sample(&guard,now,PowerGuard_RawToMv(raw),raw<4090u);
}

const PowerGuard *Battery_State(void) { return &guard; }
uint16_t Battery_Raw(void) { return raw; }

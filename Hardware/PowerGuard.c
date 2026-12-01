#include "PowerGuard.h"

uint32_t PowerGuard_RawToMv(uint16_t raw)
{
    /* PB0: 100k/10k divider, assumed VDDA=3.300V. Not meter-calibrated. */
    return ((uint32_t)raw * 36300u + 2047u) / 4095u;
}

void PowerGuard_Sample(PowerGuard *s, uint32_t now, uint32_t mv, uint8_t valid)
{
    if (!valid)
    {
        s->fault = POWER_ADC_FAULT;
        return;
    }
    s->last_ms = now;
    /* 50ms sample period, 1/4 IIR suppresses ADC noise. */
    if (!s->samples) s->mv = mv;
    else s->mv = (s->mv * 3u + mv + 2u) / 4u;
    if (s->samples < 4u) s->samples++;
    if (s->fault) return; /* fault latch never auto-clears */
    if (s->mv > POWER_HIGH_MV)
    {
        if (!s->high_active) { s->high_active=1u; s->high_since=now; }
        if ((uint32_t)(now-s->high_since) >= POWER_HIGH_DELAY_MS) s->fault=POWER_HIGH;
    }
    else s->high_active=0u;
}

uint8_t PowerGuard_Allow(const PowerGuard *s, uint32_t now)
{
    return !s->fault && s->samples >= 4u &&
           s->mv <= POWER_HIGH_MV &&
           (uint32_t)(now-s->last_ms) <= POWER_FRESH_MS;
}

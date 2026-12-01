#ifndef C30D_POWER_GUARD_H
#define C30D_POWER_GUARD_H
#include <stdint.h>
/* Conservative pack thresholds for the user-confirmed 3S 11.1/12.6V pack.
 * Pack measurement cannot replace cell protection, a fuse, or a BMS. */
#define POWER_WARN_MV 11100u
#define POWER_HIGH_MV 13000u
#define POWER_HIGH_DELAY_MS 200u
#define POWER_FRESH_MS 200u
enum { POWER_OK=0, POWER_HIGH=2, POWER_ADC_FAULT=3 };
typedef struct {
    uint32_t mv, last_ms, high_since;
    uint8_t samples, high_active, fault;
} PowerGuard;
void PowerGuard_Sample(PowerGuard *s, uint32_t now, uint32_t mv, uint8_t valid);
uint8_t PowerGuard_Allow(const PowerGuard *s, uint32_t now);
uint32_t PowerGuard_RawToMv(uint16_t raw);
#endif

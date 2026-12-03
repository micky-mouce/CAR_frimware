#ifndef C30D_MECANUM_TEST_H
#define C30D_MECANUM_TEST_H
#include <stdint.h>
#ifndef MC_TEST_PWM
#define MC_TEST_PWM 1200
#endif
typedef struct {
    uint8_t armed;
    uint8_t moving;
    uint8_t neutral_count;
    uint8_t action;
    int16_t pwm[4];
} MC_TestState;
/* No hardware dependencies. Call every 30 ms with a fresh validated packet. */
void MC_TestStep(MC_TestState *s, uint32_t now, uint8_t valid,
                 uint8_t enabled, uint16_t buttons);
const char *MC_TestName(uint8_t action);
void MC_TestMix(uint8_t action, int16_t amplitude, int16_t targets[4]);
#endif

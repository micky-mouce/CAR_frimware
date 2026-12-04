#ifndef R3_BENCH_H
#define R3_BENCH_H
#include <stdint.h>
#include "wheel_pi.h"
#ifdef R3_PS2_CONTROL
#define R3_CONTROL_SOURCE 1
#else
#define R3_CONTROL_SOURCE 0
#endif
extern volatile uint8_t bench_active;
extern uint32_t bench_cycles,bench_dt;
extern unsigned bench_mode,bench_mask;
extern int bench_value;
void bench_rx_byte(uint8_t c);
void bench_poll(uint32_t now);
void bench_apply_pwm(void);
#endif

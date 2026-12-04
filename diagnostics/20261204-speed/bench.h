#ifndef R3_BENCH_H
#define R3_BENCH_H
#include <stdint.h>
extern volatile uint8_t bench_active;
extern uint32_t bench_cycles,bench_dt;
void bench_rx_byte(uint8_t c);
void bench_poll(uint32_t now);
#endif

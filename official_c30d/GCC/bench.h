#ifndef R3_BENCH_H
#define R3_BENCH_H
#ifdef R3_ROS_CONTROL
#include "imu_feedback.h"
#include "user_button.h"
#include "status_display.h"
#endif
#include <stdint.h>
#include "wheel_pi.h"
#ifdef R3_PS2_CONTROL
#define R3_CONTROL_SOURCE 1
#elif defined(R3_ROS_CONTROL)
#define R3_CONTROL_SOURCE 2
#else
#define R3_CONTROL_SOURCE 0
#endif
extern volatile uint8_t bench_active;
extern uint32_t bench_cycles,bench_dt;
extern unsigned bench_mode,bench_mask;
extern int bench_value;
#ifdef R3_ROS_CONTROL
extern volatile uint32_t r3_encoder_count[4],r3_encoder_ms;
#endif
void bench_rx_byte(uint8_t c);
void bench_poll(uint32_t now);
void bench_apply_pwm(void);
#endif

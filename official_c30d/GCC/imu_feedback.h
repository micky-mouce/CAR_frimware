#ifndef R3_IMU_FEEDBACK_H
#define R3_IMU_FEEDBACK_H
#include <stdint.h>
extern volatile uint8_t r3_imu_id,r3_imu_addr,r3_imu_ok,r3_imu_cal;
extern volatile uint32_t r3_imu_ms,r3_imu_samples,r3_imu_bad;
extern volatile int16_t r3_imu_gx,r3_imu_gy,r3_imu_gz;
extern volatile float r3_imu_bias,r3_imu_rate,r3_imu_yaw;
void r3_imu_task(void *unused);
#endif

#ifndef R3_WHEEL_PI_H
#define R3_WHEEL_PI_H
#include <stdint.h>
typedef struct {float kp,ki,low_kp,low_ki,offset[2],slope[2],start[2],run[2],integral;uint8_t ticks;int8_t direction;} WheelPI;
extern WheelPI wheel_pi[4];
void wheel_pi_reset(unsigned i);
float wheel_pi_update(unsigned i,float measured,float target,int allowed);
#endif

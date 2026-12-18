#ifndef R3_ROS_RAMP_H
#define R3_ROS_RAMP_H
#include <math.h>
/* Fixed 100 Hz control: translation 0.30 m/s^2, yaw 0.80 rad/s^2,
 * combined wheel delta <= 0.40 m/s^2 before kinematic speed limiting.
 * Scale the whole body delta together; approach targets without overshoot.
 * Explicit STOP/zero and faults bypass this ramp in bench_poll(). */
static inline void r3_ros_ramp(float *x,float *y,float *z,
                               float tx,float ty,float tz,float radius) {
    float dx=tx-*x,dy=ty-*y,dz=tz-*z,scale=1.0f;
    float linear=sqrtf(dx*dx+dy*dy),angular=fabsf(dz);
    float wheel=fabsf(dx)+fabsf(dy)+fabsf(radius*dz);
    if(linear>0.003f)scale=0.003f/linear;
    if(angular*scale>0.008f)scale=0.008f/angular;
    if(wheel*scale>0.004f)scale=0.004f/wheel;
    *x+=dx*scale;*y+=dy*scale;*z+=dz*scale;
}
#endif

#include "wheel_pi.h"
#include <math.h>
/* 2026-12-04: suspended-wheel calibration, approximately 11 V. */
WheelPI wheel_pi[4]={
    {.kp=10000,.ki=1500,.low_kp=8000,.low_ki=700,.offset={313,360},.slope={12850,12920},.start={1000,1200},.run={625,625}},
    {.kp=10000,.ki=1500,.low_kp=10000,.low_ki=1500,.offset={497,526},.slope={13115,12988},.start={1200,1500},.run={725,775}},
    {.kp=10000,.ki=1500,.low_kp=5000,.low_ki=500,.offset={407,548},.slope={12837,12823},.start={1050,1400},.run={725,775}},
    {.kp=10000,.ki=1500,.low_kp=5000,.low_ki=500,.offset={315,344},.slope={12770,12743},.start={950,1000},.run={575,575}}
};
void wheel_pi_reset(unsigned i){wheel_pi[i].integral=0;wheel_pi[i].ticks=0;wheel_pi[i].direction=0;}
float wheel_pi_update(unsigned i,float measured,float target,int allowed){
 WheelPI *c=&wheel_pi[i];float error,ff,next,u,kp,ki;int sign,side;
 if(!allowed || fabsf(target)<.000001f){wheel_pi_reset(i);return 0;}
 sign=target>0?1:-1;side=sign>0?0:1;
 if(sign!=c->direction){wheel_pi_reset(i);c->direction=sign;}
 ff=c->offset[side]+c->slope[side]*fabsf(target);
 if(ff<c->run[side])ff=c->run[side];
 kp=fabsf(target)<.08f?c->low_kp:c->kp;
 ki=fabsf(target)<.08f?c->low_ki:c->ki;
 if(c->ticks<8 && fabsf(measured)<.005f && c->start[side]>ff)ff=c->start[side];
 if(c->ticks<255)c->ticks++;
 ff*=sign;error=target-measured;next=c->integral+ki*error;u=ff+kp*error+next;
 /* Conditional integration prevents windup when saturation is pushed further. */
 if(!((u>16500 && error>0)||(u< -16500 && error<0)))c->integral=next;
 u=ff+kp*error+c->integral;
 if(u>16500)u=16500;if(u< -16500)u=-16500;
 return u;
}

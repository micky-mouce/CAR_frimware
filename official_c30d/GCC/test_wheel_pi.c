#include "wheel_pi.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
int main(void) {
    for(unsigned i=0;i<4;i++) {
        WheelPI saved=wheel_pi[i];
        assert(saved.kp>0 && saved.ki>0 && saved.low_kp>0 && saved.low_ki>0);
        assert(saved.start[0]>=saved.run[0] && saved.start[1]>=saved.run[1]);
        wheel_pi[i].integral=200;
        assert(wheel_pi_update(i,0,0,1)==0 && wheel_pi[i].integral==0);
        assert(wheel_pi_update(i,0,.1f,0)==0 && wheel_pi[i].direction==0);
        float f=wheel_pi_update(i,0,.1f,1);assert(f>0 && f<=16500);
        float r=wheel_pi_update(i,0,-.1f,1);assert(r<0 && r>=-16500);
        for(unsigned j=0;j<1000;j++)assert(fabsf(wheel_pi_update(i,-1,.5f,1))<=16500);
        assert(fabsf(wheel_pi[i].integral)<16500);
        wheel_pi_reset(i);
        wheel_pi[i].kp=1000;wheel_pi[i].ki=0;wheel_pi[i].low_kp=2000;wheel_pi[i].low_ki=0;
        wheel_pi[i].offset[0]=wheel_pi[i].slope[0]=wheel_pi[i].start[0]=wheel_pi[i].run[0]=0;
        assert(fabsf(wheel_pi_update(i,.02f,.03f,1)-20)<.01f);
        wheel_pi_reset(i);assert(fabsf(wheel_pi_update(i,.09f,.1f,1)-10)<.01f);
        wheel_pi_reset(i);wheel_pi[i].kp=wheel_pi[i].low_kp=0;wheel_pi[i].run[0]=600;
        assert(wheel_pi_update(i,0,.001f,1)==600);
        assert(wheel_pi_update(i,0,0,1)==0);
        wheel_pi[i]=saved;wheel_pi_reset(i);
    }
    puts("PASS: calibrated defaults, independent state, zero/disable, reversal, antiwindup, gain scheduling and running-deadzone floor");
}

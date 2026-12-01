#include <assert.h>
#include <stdio.h>
#include "MecanumTest.h"
static MC_TestState s;
static uint32_t now;
static void step(uint8_t valid, uint8_t enabled, uint16_t keys)
{
    now += 30u;
    MC_TestStep(&s, now, valid, enabled, keys);
}
static void zero(void)
{
    unsigned i;
    for (i=0;i<4;i++) assert(s.pwm[i]==0);
}
static void arm(void)
{
    step(1,1,0); step(1,1,0); step(1,1,0);
    assert(s.armed);
}
int main(void)
{
    const uint16_t r2=0x0200;
    const uint16_t keys[]={0x10,0x40,0x80,0x20,0x400,0x800,
                           0x1000,0x2000,0x8000,0x4000};
    const int signs[][4]={{1,1,1,1},{-1,-1,-1,-1},{-1,1,1,-1},
        {1,-1,-1,1},{-1,1,-1,1},{1,-1,1,-1},
        {1,0,0,0},{0,1,0,0},{0,0,1,0},{0,0,0,1}};
    unsigned a,i,j;
    step(1,1,r2|0x10); zero(); assert(!s.armed);
    for(a=0;a<10;a++)
    {
        arm();
        step(1,1,keys[a]); zero(); /* deadman required */
        step(1,1,r2|keys[a]); zero(); /* switching pause */
        for(j=0;j<12;j++) step(1,1,r2|keys[a]);
        for(i=0;i<4;i++) assert(s.pwm[i]==signs[a][i]*MC_TEST_PWM);
        step(1,1,0); zero(); /* immediate release */
    }
    arm();
    for(j=0;j<14;j++) step(1,1,r2|0x1000|0x100); /* L2 reverses A */
    assert(s.pwm[0]==-MC_TEST_PWM);
    for(i=1;i<4;i++) assert(s.pwm[i]==0);
    step(1,1,r2|0x1000); zero(); /* reverse pause */
    step(1,1,r2|0x10|0x40); zero(); /* conflicting directions */
    step(0,1,0); zero(); assert(!s.armed);
    step(1,1,r2|0x10); zero(); assert(!s.armed);
    arm();
    for(j=0;j<15;j++) step(1,1,r2|0x10);
    assert(s.pwm[0]>0);
    step(1,0,r2|0x10); zero(); assert(!s.armed);
    arm();
    for(j=0;j<15;j++) step(1,1,r2|0x10);
    step(1,1,r2|0x10|0x08); zero(); assert(!s.armed); /* START */
    arm();
    for(j=0;j<1000;j++) step(1,1,r2|0x10);
    assert(s.armed && s.pwm[0]==MC_TEST_PWM); /* no three-second hold limit */
    step(1,1,0); zero();
    for(j=0;j<1000;j++) step(1,1,r2|0x1000|0x100);
    assert(s.pwm[0]==-MC_TEST_PWM); /* L2 reverse also has no hold limit */
    step(0,1,0); zero(); assert(!s.armed); /* still stops on link failure */
    arm();
    now=0xfffffff0u;
    for(j=0;j<15;j++) step(1,1,r2|0x10);
    assert(s.pwm[0]==MC_TEST_PWM); /* uint32 clock wrap */
    puts("PASS: X mixing, single wheels, reverse, deadman, release, faults, unlimited hold, clock wrap");
    return 0;
}

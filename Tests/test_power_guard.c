#include <assert.h>
#include <stdio.h>
#include "PowerGuard.h"
#include "MecanumTest.h"

static void normal(PowerGuard *s)
{
    unsigned i;
    for(i=0;i<4;i++) PowerGuard_Sample(s,i*50u,12000u,1);
    assert(PowerGuard_Allow(s,150u));
}

int main(void)
{
    PowerGuard s={0}, low={0}, high={0}, bad={0}, wrap={0};
    unsigned i;
    assert(!PowerGuard_Allow(&s,0));
    normal(&s);
    assert(!PowerGuard_Allow(&s,351)); /* stale samples stop output */
    for(i=0;i<=20;i++) PowerGuard_Sample(&low,i*50u,10000u,1);
    assert(!low.fault && PowerGuard_Allow(&low,1000)); /* low only warns */
    for(i=0;i<40;i++) PowerGuard_Sample(&low,1050+i*50u,12000u,1);
    assert(!low.fault && PowerGuard_Allow(&low,3000));
    for(i=0;i<=4;i++) PowerGuard_Sample(&high,i*50u,13500u,1);
    assert(high.fault==POWER_HIGH && !PowerGuard_Allow(&high,200));
    normal(&bad);
    PowerGuard_Sample(&bad,200,12000,0);
    PowerGuard_Sample(&bad,250,12000,1);
    assert(bad.fault==POWER_ADC_FAULT && !PowerGuard_Allow(&bad,250));
    for(i=0;i<=4;i++) PowerGuard_Sample(&wrap,0xffffff80u+i*50u,13500,1);
    assert(wrap.fault==POWER_HIGH);
    for(i=0;i<40;i++) PowerGuard_Sample(&high,250+i*50u,12000u,1);
    assert(high.fault==POWER_HIGH && !PowerGuard_Allow(&high,2200));
    assert(PowerGuard_RawToMv(0)==0);
    assert(PowerGuard_RawToMv(4095)==36300);
    assert(PowerGuard_RawToMv(1354)>11990 && PowerGuard_RawToMv(1354)<12020);
    { PowerGuard pending={0};
      for(i=0;i<4;i++) PowerGuard_Sample(&pending,i*50,10400,1);
      assert(!pending.fault && PowerGuard_Allow(&pending,150)); }
    { PowerGuard noise={0};
      normal(&noise);
      PowerGuard_Sample(&noise,200,10000,1); /* one transient, filtered */
      assert(!noise.fault && PowerGuard_Allow(&noise,200)); }
    { PowerGuard voltage={0}; MC_TestState drive={0};
      normal(&voltage);
      for(i=0;i<3;i++) MC_TestStep(&drive,150,1,PowerGuard_Allow(&voltage,150),0);
      for(i=0;i<15;i++) MC_TestStep(&drive,150,1,PowerGuard_Allow(&voltage,150),0x210);
      assert(drive.pwm[0]>0);
      PowerGuard_Sample(&voltage,200,12000,0);
      MC_TestStep(&drive,200,1,PowerGuard_Allow(&voltage,200),0x210);
      for(i=0;i<4;i++) assert(drive.pwm[i]==0);
      assert(!drive.armed);
      PowerGuard_Sample(&voltage,250,12000,1);
      MC_TestStep(&drive,250,1,PowerGuard_Allow(&voltage,250),0x210);
      assert(!drive.armed && drive.pwm[0]==0); }
    { PowerGuard usb={0};
      for(i=0;i<100;i++) PowerGuard_Sample(&usb,i*50u,4100,1);
      assert(!usb.fault && PowerGuard_Allow(&usb,4950)); }
    puts("PASS: voltage conversion, startup inhibit, stale samples, high latch, low warning only, ADC fault, rebound, wrap, noise");
    return 0;
}

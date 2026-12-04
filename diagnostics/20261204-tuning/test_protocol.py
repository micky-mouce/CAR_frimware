from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[2]/'official_c30d/GCC'
s='\n'.join(l for l in (root/'bench.c').read_text().splitlines() if not l.startswith('#include'))
pre='''#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "wheel_pi.h"
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
int EN=1;float Voltage=11.5f,Move_X,Move_Y,Move_Z;
typedef struct {float Target,Encoder,Motor_Pwm;} Motor_parameter;
Motor_parameter MOTOR_A,MOTOR_B,MOTOR_C,MOTOR_D;
struct {float VX,VY,VZ;} smooth_control;
struct {int Time_count;} SysVal={1200};
static void Set_Pwm(int a,int b,int c,int d,int e){assert(a==0&&b==0&&c==0&&d==0&&e==0);}
'''
post='''
static void send(const char*s,uint32_t now){while(*s)bench_rx_byte(*s++);bench_rx_byte('\\n');bench_poll(now);}
int main(void){
 send("!V,1,100",12000);assert(bench_active&&MOTOR_A.Target>0&&MOTOR_B.Target==0);
 bench_poll(12301);assert(!bench_active&&MOTOR_A.Target==0);
 send("!V,100",12400);assert(!bench_active);
 send("!STOP",12500);send("!P,2,-500",12600);assert(bench_active&&bench_mode==2);bench_apply_pwm();assert(MOTOR_B.Motor_Pwm==-500&&MOTOR_A.Motor_Pwm==0);
 send("!P,3,500",12601);assert(!bench_active);
 send("!STOP",12700);send("!V,501",12800);assert(!bench_active);
 send("!STOP",12900);send("!P,1,6001",12901);assert(!bench_active);
 send("!STOP",13000);send("!V,100",13001);EN=0;bench_poll(13002);assert(!bench_active);EN=1;
 send("!STOP",14000);send("!V,100",14001);Voltage=9;bench_poll(14002);assert(!bench_active);Voltage=11.5f;
 send("!STOP",15000);send("!V,100",15001);
 for(unsigned t=15101;t<21001;t+=100){send("!V,100",t);assert(bench_active);}
 send("!V,100",21001);assert(!bench_active);
 send("!V,100",21002);assert(!bench_active);
 send("!STOP",21100);send("!V,100",21200);assert(bench_active);
 MOTOR_A.Encoder=.7f;bench_poll(21201);assert(!bench_active);MOTOR_A.Encoder=0;
 send("!STOP",22000);send("!G,2,1000,400",22001);assert(wheel_pi[2].kp==1000&&wheel_pi[2].ki==400);
 send("!F,0,300,13000,350,13100,500,550",22002);assert(wheel_pi[0].start[1]==550&&wheel_pi[0].slope[0]==13000);
 send("!F,0,-1,13000,350,13100,500,550",22003);assert(!bench_active);
 assert(wheel_pi_update(0,0,0,1)==0);
 for(int i=0;i<1000;i++)assert(wheel_pi_update(0,-1,.5,1)<=16500);
 assert(wheel_pi_update(0,0,.5,0)==0&&wheel_pi[0].integral==0);
 puts("PASS: single wheels, signed PWM, bounds, lease, session limit, hardware/voltage/overspeed stops, gains, FF and PI antiwindup/reset");
}
'''
with tempfile.TemporaryDirectory() as td:
 f=Path(td)/'test.c';f.write_text(pre+s+post)
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-I'+str(root),str(f),str(root/'wheel_pi.c'),'-lm','-o',td+'/test'],check=True)
 subprocess.run([td+'/test'],check=True)

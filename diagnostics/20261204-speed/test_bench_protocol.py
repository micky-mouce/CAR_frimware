from pathlib import Path
import subprocess,tempfile
p=Path(__file__).with_name('bench.c')
s='\n'.join(l for l in p.read_text().splitlines() if not l.startswith('#include'))
pre='''#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
#include <stdio.h>
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
int EN=1;float Voltage=11.5f,Move_X,Move_Y,Move_Z;
struct {float VX,VY,VZ;} smooth_control;
struct {float Target,Motor_Pwm;} MOTOR_A,MOTOR_B,MOTOR_C,MOTOR_D;
struct {int Time_count;} SysVal={1200};
static void Set_Pwm(int a,int b,int c,int d,int e){assert(a==0&&b==0&&c==0&&d==0&&e==0);}
static void Incremental_PI_A(int a,int b){(void)a;(void)b;}
#define Incremental_PI_B Incremental_PI_A
#define Incremental_PI_C Incremental_PI_A
#define Incremental_PI_D Incremental_PI_A
'''
post='''
static void send(const char*s,uint32_t now){while(*s)bench_rx_byte(*s++);bench_rx_byte('\\n');bench_poll(now);}
int main(void){
 send("!V,100",12000);assert(bench_active&&Move_X>0.099f&&Move_X<.101f);
 bench_poll(12301);assert(!bench_active&&Move_X==0);
 send("!V,100",12400);assert(!bench_active);
 send("!STOP",12500);send("!V,500",12600);assert(bench_active&&Move_X==.5f);
 send("!V,501",12700);assert(!bench_active);
 send("!STOP",13000);send("!V,100",13001);EN=0;bench_poll(13002);assert(!bench_active);EN=1;
 send("!STOP",14000);send("!V,100",14001);Voltage=9;bench_poll(14002);assert(!bench_active);Voltage=11.5f;
 send("!STOP",15000);send("!V,100",15001);
 for(unsigned t=15101;t<21001;t+=100){send("!V,100",t);assert(bench_active);}
 send("!V,100",21001);assert(!bench_active);
 send("!V,100",21002);assert(!bench_active);
 send("!STOP",21100);send("!V,100",21200);assert(bench_active);
 send("garbage",21201);assert(!bench_active);
 puts("PASS: bench speed ceiling, 300ms lease, 6s limit, hardware-off, low voltage, invalid command and explicit rearm");
}
'''
with tempfile.TemporaryDirectory() as td:
 f=Path(td)/'test.c';f.write_text(pre+s+post)
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra',str(f),'-o',td+'/test'],check=True)
 subprocess.run([td+'/test'],check=True)

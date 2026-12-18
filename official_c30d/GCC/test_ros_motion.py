#!/usr/bin/env python3
"""Compile actual RX parser, ROS dispatch and existing kinematics on host."""
import ast
from pathlib import Path
import re
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
# Reuse declarations from existing motion tests without executing those tests.
tree = ast.parse((root / 'GCC/test_motion.py').read_text())
pre = next(ast.literal_eval(n.value) for n in tree.body
           if isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id == 'pre' for t in n.targets))
pre = pre.replace('int bench_active=0;', '')
pre += '''
#include <stdlib.h>
#include <string.h>
#include "wheel_pi.h"
extern volatile uint8_t bench_active;
#define R3_ROS_CONTROL
#include "ros_ramp.h"
#define CONTROL_DELAY 1000
typedef Motor Motor_parameter;
float Voltage=11.5f;
struct {int Time_count;} SysVal={1200};
static void Set_Pwm(int a,int b,int c,int d,int e){assert(!(a||b||c||d||e));}
'''
s = (root / 'BALANCE/balance.c').read_text()
def function(name):
    m = re.search(r'(?:void|int|float)\s+' + name + r'\s*\([^;]*?\)\s*\{', s)
    i, depth = m.end(), 1
    while depth:
        depth += (s[i] == '{') - (s[i] == '}')
        i += 1
    return s[m.start():i]
functions = '\n'.join(function(n) for n in ('target_limit_int', 'target_limit_float', 'float_abs', 'Smooth_control', 'Drive_Motor'))
bench = (root / 'GCC/bench.c').read_text().replace('#include "system.h"', '').replace('#include "bench.h"', '')
test = r'''
static void send(const char*s,uint32_t now){while(*s)bench_rx_byte(*s++);bench_rx_byte('\n');bench_poll(now);}
static void zero(void){assert(!bench_active);assert(!MOTOR_A.Target&&!MOTOR_B.Target&&!MOTOR_C.Target&&!MOTOR_D.Target);assert(!smooth_control.VX&&!smooth_control.VY&&!smooth_control.VZ);}
int main(void){
 PS2_ON_Flag=0;
 send("!CMD,200,0,0",12000);assert(bench_active);
 for(int i=0;i<100;i++)send("!CMD,200,0,0",12001+i);
 assert(fabsf(MOTOR_A.Target-.2f)<.00001f);
 bench_poll(12400);zero();
 send("!CMD,0,200,0",13000);for(int i=0;i<80;i++)send("!CMD,0,200,0",13001+i);
 assert(MOTOR_A.Target<0&&MOTOR_B.Target>0&&MOTOR_C.Target>0&&MOTOR_D.Target<0);
 send("!CMD,0,0,1000",13100);for(int i=0;i<150;i++)send("!CMD,0,0,1000",13200+i*10);
 assert(MOTOR_A.Target<0&&MOTOR_B.Target>0&&MOTOR_C.Target<0&&MOTOR_D.Target>0);
 for(int i=0;i<100;i++)send("!CMD,500,500,3000",17000+i*100);
 assert(bench_active);assert(fabsf(MOTOR_A.Target)<=.50001f&&fabsf(MOTOR_B.Target)<=.50001f&&fabsf(MOTOR_C.Target)<=.50001f&&fabsf(MOTOR_D.Target)<=.50001f);
 send("!CMD,0,0,0",28000);zero();
 const char *bad[]={"!CMD,501,0,0","!CMD,0,-501,0","!CMD,0,0,3001","!CMD,1,2","!CMD,1,2,3,4","!CMD,1,2,x","!CMD,1,2,3,","!CMD,9999999999999999999999999,0,0","!P,15,1000","!G,0,1,1"};
 for(unsigned i=0;i<sizeof(bad)/sizeof(*bad);i++){send("!CMD,100,0,0",29000);send(bad[i],29001);zero();}
 send("!CMD,100,0,0",30000);EN=0;bench_poll(30001);zero();EN=1;bench_poll(30002);zero();
 EN=0;send("!CMD,100,0,0",30003);EN=1;bench_poll(30004);zero();
 Voltage=9;send("!CMD,100,0,0",31000);zero();Voltage=11.5f;
 Flag_Stop=1;send("!CMD,100,0,0",31001);zero();Flag_Stop=0;
 SysVal.Time_count=999;send("!CMD,100,0,0",31002);zero();SysVal.Time_count=1000;
 send("!CMD,100,0,0",32000);send("!STOP",32001);zero();
 send("!CMD,100,0,0",33000);for(int i=0;i<150;i++)bench_rx_byte('a');bench_rx_byte('\n');bench_poll(33001);zero();
 /* A second newline may not corrupt the complete pending line. */
 const char *queued="!CMD,100,0,0\n\n";while(*queued)bench_rx_byte(*queued++);bench_poll(34000);assert(bench_active);
 send("!STOP",34001);zero();
 send("!CMD,100,0,0",0xfffffff0u);bench_poll(0x11cu);zero();
 puts("PASS: ROS actual parser, kinematics, continuous motion, limits, startup, invalid/oversize packets, Motor/voltage/software gates, timeout including wraparound, STOP");
}
'''
with tempfile.TemporaryDirectory() as td:
    f = Path(td) / 'test.c'
    f.write_text(pre + functions + bench + test)
    subprocess.run(['gcc', '-std=c99', '-Wall', '-Wextra', '-I'+str(root/'GCC'), str(f), str(root/'GCC/wheel_pi.c'), '-lm', '-o', td+'/test'], check=True)
    subprocess.run([td+'/test'], check=True)

#!/usr/bin/env python3
"""Exercise the actual packet decoder, joystick kinematics, and calibrated PI."""
from pathlib import Path
import re,subprocess,tempfile
root=Path(__file__).resolve().parents[1]
ps=(root/'HARDWARE/pstwo.c').read_text();motion=(root/'BALANCE/balance.c').read_text();bench=(root/'GCC/bench.c').read_text()
def fn(s,name):
 m=re.search(r'(?:static\s+)?(?:void|float|int)\s+'+name+r'\s*\([^;]*?\)\s*\{',s);assert m,name
 i=m.end();level=1
 while level:level+=(s[i]=='{')-(s[i]=='}');i+=1
 return s[m.start():i]
pre=r'''
#include <stdint.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "wheel_pi.h"
typedef uint8_t u8;typedef uint16_t u16;typedef uint32_t u32;
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
#define CONTROL_DELAY 1000
#define PI 3.14159265359f
#define X_PARAMETER .866025f
#define Y_PARAMETER .5f
#define SERVO_INIT 1500
#define Mec_Car 0
#define Omni_Car 1
#define Akm_Car 2
#define Diff_Car 3
#define FourWheel_Car 4
#define Tank_Car 5
#define PS2_Control_Mode 1
#define APP_Control_Mode 0
int EN=1,Mode=1,Car_Mode=0,Servo;
int RC_Lidar_Avoid_FLAG,Lidar_Success_Receive_flag;
volatile u8 bench_active;
static volatile char line[96];static volatile u8 index_rx,ready,overflow;
u16 Handkey;static u16 last_buttons;static u8 start_released;
volatile u8 r3_ps2_reason;volatile u32 r3_ps2_good_frames,r3_ps2_bad_frames;u8 r3_ps2_raw[4];
volatile u8 r3_ps2_valid;volatile u32 r3_ps2_last_ms;
float PS2_LX=128,PS2_LY=128,PS2_RX=128,PS2_RY=128,PS2_KEY;
u8 PS2_ON_Flag;
float Move_X,Move_Y,Move_Z,RC_Velocity=500;
float Axle_spacing=.085f,Wheel_spacing=.093f,Omni_turn_radiaus=.109f;
struct {int Time_count;} SysVal={1200};
struct {float VX,VY,VZ;} smooth_control;
struct {float Target,Encoder,Motor_Pwm;} MOTOR_A,MOTOR_B,MOTOR_C,MOTOR_D;
void RC_Lidar_Aviod(float*x,float*y,float*z){(void)x;(void)y;(void)z;}
'''
body=re.search(r'enum \{PS2_STOP_NONE=.*?\};',(root/'HARDWARE/pstwo.h').read_text(),re.S)[0]+'\n'+'\n'.join(fn(ps,n) for n in ['PS2_DisarmReason','PS2_Disarm','neutral','PS2_ResetInput','PS2_ProcessPacket','PS2_CheckTimeout'])+'\n'+'\n'.join(fn(motion,n) for n in ['target_limit_int','target_limit_float','float_abs','Smooth_control','Drive_Motor','PS2_Control'])
body+='\n'+fn(bench,'bench_rx_byte')+'\n'+fn(bench,'bench_poll')
post=r'''
static u32 now=20000;
static void packet(u16 buttons,u8 lx,u8 ly,u8 rx,u8 enabled){
 u8 p[9]={0xff,0x73,0x5a,(u8)~buttons,(u8)(~buttons>>8),rx,128,lx,ly};now+=20;
 PS2_ProcessPacket(p,now,enabled);
}
static void uart(const char*s){while(*s)bench_rx_byte(*s++);bench_rx_byte('\n');bench_poll(now);}
static void arm(void){packet(0,128,128,128,1);packet(8,128,128,128,1);assert(PS2_ON_Flag);packet(0,128,128,128,1);}
static void settle(void){for(int i=0;i<300;i++)PS2_Control();}
static void zero(void){PS2_Control();assert(MOTOR_A.Target==0&&MOTOR_B.Target==0&&MOTOR_C.Target==0&&MOTOR_D.Target==0);}
int main(void){
 PS2_ResetInput();packet(8,128,128,128,1);assert(!PS2_ON_Flag); /* held START at power-up */
 SysVal.Time_count=500;packet(0,128,128,128,1);packet(8,128,128,128,1);assert(!PS2_ON_Flag);
 SysVal.Time_count=1200;
 packet(0,128,128,128,1);packet(8,108,128,128,1);assert(!PS2_ON_Flag);
 arm();
 packet(0,128,0,128,1);PS2_Control();assert(fabsf(MOTOR_A.Target-.05f)<.00001f); /* original b9b32de PS2 ramp */
 settle();assert(fabsf(MOTOR_A.Target-.5f)<.00001f&&MOTOR_B.Target==MOTOR_A.Target&&MOTOR_C.Target==MOTOR_A.Target&&MOTOR_D.Target==MOTOR_A.Target);
 for(unsigned i=0;i<4;i++)assert(wheel_pi_update(i,0,.5f,PS2_ON_Flag)>0);
 packet(0,128,128,128,1);zero();
 packet(0,128,255,128,1);settle();assert(MOTOR_A.Target<0&&MOTOR_B.Target<0&&MOTOR_C.Target<0&&MOTOR_D.Target<0);
 packet(0,0,128,128,1);settle();assert(MOTOR_A.Target<0&&MOTOR_B.Target>0&&MOTOR_C.Target>0&&MOTOR_D.Target<0);
 packet(0,255,128,128,1);settle();assert(MOTOR_A.Target>0&&MOTOR_B.Target<0&&MOTOR_C.Target<0&&MOTOR_D.Target>0);
 packet(0,128,128,0,1);settle();assert(MOTOR_A.Target<0&&MOTOR_B.Target>0&&MOTOR_C.Target<0&&MOTOR_D.Target>0);
 packet(0,128,128,255,1);settle();assert(MOTOR_A.Target>0&&MOTOR_B.Target<0&&MOTOR_C.Target>0&&MOTOR_D.Target<0);
 packet(0,0,0,0,1);settle();assert(fabsf(MOTOR_A.Target)<=.500001f&&fabsf(MOTOR_B.Target)<=.500001f&&fabsf(MOTOR_C.Target)<=.500001f&&fabsf(MOTOR_D.Target)<=.500001f);
 packet(0,140,140,140,1);zero(); /* deadzone */
 packet(1,128,0,128,1);assert(!PS2_ON_Flag);zero();
 arm();EN=0;PS2_CheckTimeout(now);assert(!PS2_ON_Flag);zero();EN=1;
 packet(8,128,128,128,0);packet(8,128,128,128,1);assert(!PS2_ON_Flag); /* switch ON never auto-arms */
 arm();packet(0,128,0,128,1);PS2_Control();PS2_CheckTimeout(now+101);assert(!PS2_ON_Flag&&!r3_ps2_valid);zero();
 packet(8,128,128,128,1);assert(!PS2_ON_Flag);arm();
 {u8 bad[9]={0xff,0x41,0x5a,0xff,0xff,0,0,0,0};PS2_ProcessPacket(bad,now+20,1);assert(!PS2_ON_Flag&&!r3_ps2_valid);zero();}
 arm();
 {float kp=wheel_pi[0].kp;uart("!V,15,500");assert(PS2_ON_Flag&&bench_active==0);zero();
  uart("!G,0,1,2");assert(wheel_pi[0].kp==kp);uart("!STOP");assert(!PS2_ON_Flag);zero();}
 arm();PS2_Disarm();assert(!PS2_ON_Flag);zero();
 puts("PASS: real PS2 decoder -> six directions / mixed kinematics -> calibrated PI, 0.5 ceiling, ramp, release, SELECT, link timeout and safe rearm");
}
'''
with tempfile.TemporaryDirectory() as td:
 p=Path(td)/'ps2.c';p.write_text(pre+body+post)
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Wno-misleading-indentation','-I'+str(root/'GCC'),str(p),str(root/'GCC/wheel_pi.c'),'-lm','-o',td+'/test'],check=True)
 subprocess.run([td+'/test'],check=True)

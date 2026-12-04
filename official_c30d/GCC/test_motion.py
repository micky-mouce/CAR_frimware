#!/usr/bin/env python3
"""Exercise actual vendor/adapted functions on the host, without MCU I/O."""
from pathlib import Path
import subprocess,tempfile,re
root=Path(__file__).resolve().parents[1]
s=(root/'BALANCE/balance.c').read_text()
def fn(name):
    m=re.search(r'(?:void|int|float)\s+'+name+r'\s*\([^;]*?\)\s*\{',s)
    assert m,name
    i=m.end();level=1
    while level:
        level+=(s[i]=='{')-(s[i]=='}');i+=1
    return s[m.start():i]
names=['target_limit_int','target_limit_float','float_abs','approach_speed','Smooth_control','Drive_Motor','Get_Velocity_Form_Encoder','PS2_Control']+['Incremental_PI_'+c for c in 'ABCD']
pre=r'''
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
typedef uint8_t u8;typedef uint32_t u32;
enum {Mec_Car,Omni_Car,Akm_Car,Diff_Car,FourWheel_Car,Tank_Car};
enum {PS2_Control_Mode=1,APP_Control_Mode=0};
typedef struct {float Target,Encoder,Motor_Pwm;} Motor;
Motor MOTOR_A,MOTOR_B,MOTOR_C,MOTOR_D;
struct {float A,B,C,D;} OriginalEncoder;
struct {float VX,VY,VZ;} smooth_control;
int bench_active=0;
int Car_Mode=Mec_Car,Mode=PS2_Control_Mode,PS2_ON_Flag=1,RC_Lidar_Avoid_FLAG=0,Lidar_Success_Receive_flag=0,EN=1,Flag_Stop=0,Servo=0;
float Move_X=1,Move_Y=0,Move_Z=0,Velocity_KP=700,Velocity_KI=700;
float PS2_LX=128,PS2_LY=128,PS2_RX=128,PS2_KEY=0,RC_Velocity=500;
#define PI 3.14159265359f
float Axle_spacing=.085f,Wheel_spacing=.093f,Omni_turn_radiaus=.109f;
float Encoder_precision=60000,Wheel_perimeter=.075f*3.14159265359f;
#define CONTROL_FREQUENCY 100
#define X_PARAMETER .866025f
#define Y_PARAMETER .5f
#define SERVO_INIT 1500
static int counts[6];
int Read_Encoder(int i) {return counts[i];}
void RC_Lidar_Aviod(float *x,float *y,float *z) {(void)x;(void)y;(void)z;}
'''
test=r'''
static void near(float a,float b){assert(fabsf(a-b)<.00001f);}
static void mix(float x,float y,float z,float a,float b,float c,float d) {
    int i;smooth_control.VX=smooth_control.VY=smooth_control.VZ=0;
    for(i=0;i<100;i++)Drive_Motor(x,y,z);
    near(MOTOR_A.Target,a);near(MOTOR_B.Target,b);near(MOTOR_C.Target,c);near(MOTOR_D.Target,d);
}
int main(void) {
    float k=Axle_spacing+Wheel_spacing;
    mix(1,0,0,.5f,.5f,.5f,.5f);mix(-1,0,0,-.5f,-.5f,-.5f,-.5f);
    mix(0,1,0,-.5f,.5f,.5f,-.5f);mix(0,-1,0,.5f,-.5f,-.5f,.5f);
    mix(0,0,1,-k,k,-k,k);
    mix(.2f,.1f,.3f,.1f-.3f*k,.3f+.3f*k,.3f-.3f*k,.1f+.3f*k);
    mix(1,1,0,0,.5f,.5f,0); /* combined directions cannot exceed wheel ceiling */
    {float scale=.5f/(1+k);mix(1,0,1,(1-k)*scale,.5f,(1-k)*scale,.5f);}
    {int i; PS2_LY=0; PS2_KEY=11; RC_Velocity=500;
     for(i=0;i<30;i++)PS2_Control();
     near(RC_Velocity,500);near(Move_X,.5f);near(MOTOR_A.Target,.5f);
     PS2_LY=128;PS2_KEY=0;PS2_Control();Move_X=1;}

    Drive_Motor(0,0,0);near(MOTOR_A.Target,0);near(MOTOR_B.Target,0);
    counts[2]=600;counts[3]=-600;counts[4]=600;counts[5]=-600;
    Get_Velocity_Form_Encoder();
    near(MOTOR_A.Encoder,Wheel_perimeter);near(MOTOR_B.Encoder,Wheel_perimeter);
    near(MOTOR_C.Encoder,Wheel_perimeter);near(MOTOR_D.Encoder,Wheel_perimeter);
    assert(Incremental_PI_A(0,1)>0);assert(Incremental_PI_B(0,1)>0);
    assert(Incremental_PI_C(0,1)>0);assert(Incremental_PI_D(0,1)>0);
    PS2_ON_Flag=0;
    assert(Incremental_PI_A(0,1)==0);assert(Incremental_PI_B(0,1)==0);
    assert(Incremental_PI_C(0,1)==0);assert(Incremental_PI_D(0,1)==0);
    PS2_ON_Flag=1;Move_X=0;
    assert(Incremental_PI_A(.01f,0)==0);
    puts("PASS: 0.5 m/s ceiling, proportional combined-motion scaling, PS2 acceleration ceiling, directions, encoder and PI stop");
}
'''
with tempfile.TemporaryDirectory() as td:
    f=Path(td)/'motion.c';f.write_text(pre+'\n'.join(fn(n) for n in names)+test)
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra',str(f),'-lm','-o',td+'/test'],check=True)
    subprocess.run([td+'/test'],check=True)

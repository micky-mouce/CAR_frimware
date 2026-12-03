#!/usr/bin/env python3
"""Compare physical PWM registers to the verified pre-migration PS2 driver."""
from pathlib import Path
import re,subprocess,tempfile
root=Path(__file__).resolve().parents[1];legacy=root.parent

def function(source,name):
 m=re.search(r'(?:static\s+)?(?:void|int8_t)\s+'+name+r'\s*\([^;]*?\)\s*\{',source)
 assert m,name
 i=m.end();level=1
 while level:
  level+=(source[i]=='{')-(source[i]=='}');i+=1
 return source[m.start():i]
balance=(root/'BALANCE/balance.c').read_text()
motor=(legacy/'Hardware/Motor.c').read_text()
pwm=(legacy/'Hardware/PWM.c').read_text()
oldmix=(legacy/'Hardware/MecanumTest.c').read_text()
header=(root/'HARDWARE/motor.h').read_text()
macros='\n'.join(l for l in header.splitlines() if re.match(r'#define PWM[A-D][12]\s',l))
pwm_enum=re.search(r'typedef enum\s*\{.*?\}\s*PWM_Channel;', (legacy/'Hardware/PWM.h').read_text(),re.S)[0]
motor=re.sub(r'\bMOTOR_([ABCD])\b',r'OLD_MOTOR_\1',motor)
motor_enum=re.search(r'typedef enum\s*\{.*?\}\s*MotorId;', (legacy/'Hardware/Motor.h').read_text(),re.S)[0]
motor_enum=re.sub(r'\bMOTOR_([ABCD])\b',r'OLD_MOTOR_\1',motor_enum)
limits='\n'.join(l for l in (legacy/'Hardware/Motor.h').read_text().splitlines() if l.startswith(('#define MOTOR_MAX_CMD','#define MOTOR_DEADBAND')))
call=re.search(r'case Mec_Car:\s*(Set_Pwm\([^;]+;)',balance)[1]
pre='''
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define C30D_MECANUM_TEST
#define MC_TEST_PWM 1200
#define PWM_PERIOD_TICKS 8399u
typedef struct {uint32_t CCR1,CCR2,CCR3,CCR4;} Timer;
static Timer t1,t9,t10,t11;
#define TIM1 (&t1)
#define TIM9 (&t9)
#define TIM10 (&t10)
#define TIM11 (&t11)
static void TIM_SetCompare1(Timer*t,uint32_t v){t->CCR1=v;}
static void TIM_SetCompare2(Timer*t,uint32_t v){t->CCR2=v;}
static void TIM_SetCompare3(Timer*t,uint32_t v){t->CCR3=v;}
static void TIM_SetCompare4(Timer*t,uint32_t v){t->CCR4=v;}
struct {float Motor_Pwm;} MOTOR_A,MOTOR_B,MOTOR_C,MOTOR_D;
'''+pwm_enum+'\n'+motor_enum+'\n'+limits+'\n'+macros+'\n'
body='\n'.join([function(pwm,'PWM_SetDuty'),function(motor,'Motor_GetSign'),function(motor,'Motor_GetChannels'),function(motor,'Motor_SetCommand'),function(oldmix,'MC_TestMix'),function(balance,'Set_Pwm')])
test='''
static void apply_official(void){'''+call+'''}
static int direction(uint32_t a,uint32_t b) {return (a>b)-(a<b);}
static void signs(int out[4]) {
    out[0]=direction(t10.CCR1,t11.CCR1);out[1]=direction(t9.CCR1,t9.CCR2);
    out[2]=direction(t1.CCR1,t1.CCR2);out[3]=direction(t1.CCR3,t1.CCR4);
}
int main(void) {
    int action,i,expected[4],actual[4];int16_t target[4];
    for(action=0;action<=6;action++) {
        MC_TestMix(action,600,target);
        for(i=0;i<4;i++)Motor_SetCommand((MotorId)i,target[i]);
        signs(expected);
        MOTOR_A.Motor_Pwm=target[0];MOTOR_B.Motor_Pwm=target[1];
        MOTOR_C.Motor_Pwm=target[2];MOTOR_D.Motor_Pwm=target[3];
        apply_official();signs(actual);
        for(i=0;i<4;i++) {
            if(actual[i]!=expected[i]) fprintf(stderr,"action=%d wheel=%d old=%d new=%d\\n",action,i,expected[i],actual[i]);
            assert(actual[i]==expected[i]);
        }
    }
    puts("PASS: STOP and six motion directions match legacy PS2 at all eight physical PWM registers");
}
'''
with tempfile.TemporaryDirectory() as td:
 src=Path(td)/'driver.c';src.write_text(pre+body+test)
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(src),'-o',td+'/test'],check=True)
 subprocess.run([td+'/test'],check=True)

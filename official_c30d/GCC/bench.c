#include "system.h"
#include "bench.h"
volatile uint8_t bench_active;
#ifdef R3_ROS_CONTROL
volatile uint32_t r3_encoder_count[4],r3_encoder_ms;
#endif
uint32_t bench_cycles,bench_dt;
unsigned bench_mode,bench_mask;
int bench_value;
static volatile char line[96];
static volatile uint8_t index_rx,ready,overflow;
static uint32_t last_rx,session_start;
static uint8_t locked;
static float command_target[4];
void bench_rx_byte(uint8_t c) {
 if(ready)return;
 if(c=='\r')return;
 if(c=='\n') {if(overflow){strcpy((char*)line,"!INVALID");ready=1;}else if(index_rx>0){line[index_rx]=0;ready=1;}index_rx=overflow=0;return;}
 if(c==0)overflow=1;
 if(index_rx<sizeof(line)-1)line[index_rx++]=c;else overflow=1;
}
static void stop(void) {
 unsigned i;bench_active=0;bench_mode=0;bench_value=0;
 Move_X=Move_Y=Move_Z=0;smooth_control.VX=smooth_control.VY=smooth_control.VZ=0;
 MOTOR_A.Target=MOTOR_B.Target=MOTOR_C.Target=MOTOR_D.Target=0;
 MOTOR_A.Motor_Pwm=MOTOR_B.Motor_Pwm=MOTOR_C.Motor_Pwm=MOTOR_D.Motor_Pwm=0;
 for(i=0;i<4;i++){command_target[i]=0;wheel_pi_reset(i);}
 Set_Pwm(0,0,0,0,0);
}
static int numbers(char *s,long *values,int max){
 char *end;int n=0;
 while(*s){if(n==max)return -1;values[n++]=strtol(s,&end,10);if(end==s)return -1;
 if(*end==0)return n;if(*end!=',')return -1;s=end+1;if(!*s)return -1;}
 return n;
}
#ifdef R3_PS2_CONTROL
/* PS2 owns motion; UART accepts only an emergency disarm command. */
void bench_poll(uint32_t now) {
 char cmd[96];(void)now;
 if(ready){
  taskENTER_CRITICAL();memcpy(cmd,(const void*)line,sizeof(cmd));ready=0;taskEXIT_CRITICAL();
  if(strcmp(cmd,"!STOP")==0)PS2_Disarm();
 }
 bench_active=0;
}
#elif defined(R3_ROS_CONTROL)
#include "ros_motion.inc"
#else
void bench_poll(uint32_t now) {
 char cmd[96];long v[8];int n;unsigned i;
 Motor_parameter *m[4]={&MOTOR_A,&MOTOR_B,&MOTOR_C,&MOTOR_D};
 if(ready) {
  taskENTER_CRITICAL();memcpy(cmd,(const void*)line,sizeof(cmd));ready=0;taskEXIT_CRITICAL();
  if(strcmp(cmd,"!STOP")==0){stop();locked=0;}
  else if(strncmp(cmd,"!G,",3)==0 && !bench_active){
   n=numbers(cmd+3,v,3);
   if(n==3&&v[0]>=0&&v[0]<4&&v[1]>=0&&v[1]<=12000&&v[2]>=0&&v[2]<=3000){wheel_pi[v[0]].kp=v[1];wheel_pi[v[0]].ki=v[2];wheel_pi_reset(v[0]);}
   else stop();
  } else if(strncmp(cmd,"!L,",3)==0&&!bench_active){
   n=numbers(cmd+3,v,3);
   if(n==3&&v[0]>=0&&v[0]<4&&v[1]>=0&&v[1]<=12000&&v[2]>=0&&v[2]<=3000){wheel_pi[v[0]].low_kp=v[1];wheel_pi[v[0]].low_ki=v[2];wheel_pi_reset(v[0]);}
   else stop();
  } else if(strncmp(cmd,"!F,",3)==0&&!bench_active){
   n=numbers(cmd+3,v,7);
   if(n==7&&v[0]>=0&&v[0]<4&&v[1]>=0&&v[1]<=2000&&v[2]>=0&&v[2]<=30000&&v[3]>=0&&v[3]<=2000&&v[4]>=0&&v[4]<=30000&&v[5]>=0&&v[5]<=2500&&v[6]>=0&&v[6]<=2500){
    WheelPI*c=&wheel_pi[v[0]];c->offset[0]=v[1];c->slope[0]=v[2];c->offset[1]=v[3];c->slope[1]=v[4];c->start[0]=v[5];c->start[1]=v[6];wheel_pi_reset(v[0]);
   }else stop();
  } else if(strncmp(cmd,"!V,",3)==0||strncmp(cmd,"!P,",3)==0){
   unsigned mode=cmd[1]=='P'?2:1;n=numbers(cmd+3,v,2);
   if(n==1){v[1]=v[0];v[0]=15;n=2;}
   if(n!=2||v[0]<1||v[0]>15||v[1]<(mode==1?-500:-6000)||v[1]>(mode==1?500:6000)||locked||!EN||Voltage<10||SysVal.Time_count<1000)stop();
   else if(v[1]==0)stop();
   else if(bench_active&&(bench_mode!=mode||bench_mask!=(unsigned)v[0]))stop();
   else {if(!bench_active)session_start=now;bench_active=1;bench_mode=mode;bench_mask=v[0];bench_value=v[1];last_rx=now;}
  }else stop();
 }
 if(bench_active&&(!EN||Voltage<10||now-last_rx>300||now-session_start>=6000)){stop();locked=1;}
 for(i=0;i<4;i++) {
  float desired=bench_active&&bench_mode==1&&(bench_mask&(1u<<i))?bench_value/1000.0f:0;
  if(desired==0)command_target[i]=0;
  else if(command_target[i]<desired){command_target[i]+=.01f;if(command_target[i]>desired)command_target[i]=desired;}
  else if(command_target[i]>desired){command_target[i]-=.01f;if(command_target[i]<desired)command_target[i]=desired;}
  m[i]->Target=command_target[i];
  if(bench_active&&fabsf(m[i]->Encoder)>.65f){stop();locked=1;break;}
 }
 Move_X=bench_active?1:0;Move_Y=Move_Z=0;
}
#endif

void bench_apply_pwm(void){
 Motor_parameter*m[4]={&MOTOR_A,&MOTOR_B,&MOTOR_C,&MOTOR_D};unsigned i;
 for(i=0;i<4;i++){m[i]->Motor_Pwm=bench_active&&(bench_mask&(1u<<i))?bench_value:0;wheel_pi_reset(i);}
}

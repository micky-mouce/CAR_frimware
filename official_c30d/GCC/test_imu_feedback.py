"""Host-test actual detection, stationary bias and gyro integration task."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parent
s=(root/'imu_feedback.c').read_text()
globals_=s[s.index('volatile uint8_t'):s.index('static int read_reg')]
logic=s[s.index('static int init_sensor'):]
pre=r'''
#include <stdint.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <setjmp.h>
static jmp_buf done;
static unsigned calls,ms,model=234,bank;
int bench_active;
struct {float Encoder;} MOTOR_A,MOTOR_B,MOTOR_C,MOTOR_D;
void vTaskDelay(unsigned n){ms+=n;}
void vTaskDelayUntil(uint32_t *wake,unsigned n){(void)wake;if(++calls>300)longjmp(done,1);ms+=n;}
uint32_t getSysTickCnt(void){return ms;}
void vTaskDelete(void *p){(void)p;longjmp(done,2);}
static int write_reg(uint8_t addr,uint8_t reg,uint8_t value){if(addr!=0xd0||!model)return 0;if(reg==0x7f)bank=value;return 1;}
static int read_reg(uint8_t addr,uint8_t reg,uint8_t *data,unsigned n){
 if(addr!=0xd0||!model)return 0;
 if(n==1){*data=reg==0&&model==234&&bank==0?234:reg==0x75&&model==104?104:reg==1&&bank==32?0x33:reg==0x1b?8:0;return 1;}
 assert(n==6);for(int i=0;i<6;i++)data[i]=0;
 int16_t z=calls<=200?100:755;data[4]=(uint16_t)z>>8;data[5]=(uint8_t)z;return 1;
}
'''
test=r'''
int main(void){
 if(setjmp(done)==0)r3_imu_task(NULL);
 assert(r3_imu_id==234&&r3_imu_addr==104&&r3_imu_cal&&r3_imu_ok);
 assert(fabsf(r3_imu_bias-100)<.001f);assert(fabsf(r3_imu_rate-.174532925f)<.00001f);
 assert(fabsf(r3_imu_yaw-.34906585f)<.0001f);
 model=104;bank=0;assert(init_sensor()&&r3_imu_id==104);
 model=0;assert(!init_sensor());
 puts("PASS: actual IMU task, ICM/MPU identity and configuration, no-device failure, stationary calibration, signed scale and yaw integration");
}
'''
with tempfile.TemporaryDirectory() as td:
 p=Path(td)/'test.c';p.write_text(pre+globals_+logic+test)
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra',str(p),'-lm','-o',td+'/test'],check=True)
 subprocess.run([td+'/test'],check=True)

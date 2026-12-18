/* Checked I2C transactions. Sampling stays below the motor task priority. */
#include "system.h"
#include "imu_feedback.h"
volatile uint8_t r3_imu_id,r3_imu_addr,r3_imu_ok,r3_imu_cal;
volatile uint32_t r3_imu_ms,r3_imu_samples,r3_imu_bad;
volatile int16_t r3_imu_gx,r3_imu_gy,r3_imu_gz;
volatile float r3_imu_bias,r3_imu_rate,r3_imu_yaw;
static uint8_t device,gyro_reg;
static int read_reg(uint8_t addr,uint8_t reg,uint8_t *buf,unsigned n) {
 unsigned i;int ok=0;
 I2C_Start();I2C_WriteByte(addr);
 if(!I2C_WaiteForAck())goto done;
 I2C_WriteByte(reg);if(!I2C_WaiteForAck())goto done;
 I2C_Start();I2C_WriteByte(addr|1);if(!I2C_WaiteForAck())goto done;
 for(i=0;i<n;i++)buf[i]=I2C_ReadByte(i+1==n?I2C_NACK:I2C_ACK);
 ok=1;
done:I2C_Stop();return ok;
}
static int write_reg(uint8_t addr,uint8_t reg,uint8_t value) {
 int ok=0;I2C_Start();I2C_WriteByte(addr);if(!I2C_WaiteForAck())goto done;
 I2C_WriteByte(reg);if(!I2C_WaiteForAck())goto done;
 I2C_WriteByte(value);ok=I2C_WaiteForAck();
done:I2C_Stop();return ok;
}
static int init_sensor(void) {
 uint8_t addr,id,config;
 for(addr=0xd0;addr<=0xd2;addr+=2) {
  if(read_reg(addr,0x00,&id,1)&&id==0xea) {
   if(!write_reg(addr,0x06,0x01)||!write_reg(addr,0x07,0)||
      !write_reg(addr,0x7f,0x20)||!write_reg(addr,0x00,10)||
      !write_reg(addr,0x01,0x33)||!read_reg(addr,0x01,&config,1)||config!=0x33||
      !write_reg(addr,0x7f,0))return 0;
   device=addr;gyro_reg=0x33;r3_imu_id=id;r3_imu_addr=addr/2;return 1;
  }
  if(read_reg(addr,0x75,&id,1)&&id==0x68) {
   if(!write_reg(addr,0x6b,1)||!write_reg(addr,0x6c,0)||
      !write_reg(addr,0x1b,8)||!write_reg(addr,0x1a,3)||
      !write_reg(addr,0x19,9)||!read_reg(addr,0x1b,&config,1)||config!=8)return 0;
   device=addr;gyro_reg=0x43;r3_imu_id=id;r3_imu_addr=addr/2;return 1;
  }
 }
 return 0;
}
void r3_imu_task(void *unused) {
 uint32_t wake,last=0,now;unsigned n=0;float sum=0,sumsq=0;uint8_t data[6];
 (void)unused;
 vTaskDelay(500);
 if(!init_sensor()) {r3_imu_bad++;vTaskDelete(NULL);return;}
 vTaskDelay(500);wake=getSysTickCnt();
 while(1) {
  vTaskDelayUntil(&wake,20);now=getSysTickCnt();
  if(!read_reg(device,gyro_reg,data,6)) {
   r3_imu_bad++;r3_imu_ok=r3_imu_cal=0;n=0;sum=sumsq=0;last=0;continue;
  }
  r3_imu_gx=(int16_t)((uint16_t)data[0]<<8|data[1]);
  r3_imu_gy=(int16_t)((uint16_t)data[2]<<8|data[3]);
  r3_imu_gz=(int16_t)((uint16_t)data[4]<<8|data[5]);
  if(!r3_imu_cal) {
   if(bench_active||fabsf(MOTOR_A.Encoder)>.005f||fabsf(MOTOR_B.Encoder)>.005f||
      fabsf(MOTOR_C.Encoder)>.005f||fabsf(MOTOR_D.Encoder)>.005f) {n=0;sum=sumsq=0;}
   else {
    float z=r3_imu_gz;sum+=z;sumsq+=z*z;n++;
    if(n>=200) {
     float variance=sumsq/n-(sum/n)*(sum/n);
     if(variance<400.0f&&fabsf(sum/n)<655.0f) {
      r3_imu_bias=sum/n;r3_imu_cal=1;r3_imu_yaw=0;
     }else {n=0;sum=sumsq=0;}
    }
   }
  }
  r3_imu_rate=r3_imu_cal?(r3_imu_gz-r3_imu_bias)*(3.14159265359f/(180.0f*65.5f)):0;
  if(r3_imu_cal&&last&&(uint32_t)(now-last)<=60)r3_imu_yaw+=r3_imu_rate*((uint32_t)(now-last)/1000.0f);
  else if(last&&(uint32_t)(now-last)>60){r3_imu_ok=r3_imu_cal=0;r3_imu_bad++;n=0;sum=sumsq=0;}
  last=now;r3_imu_ms=now;r3_imu_samples++;r3_imu_ok=1;
 }
}

#include "system.h"
#include "bench.h"
volatile uint8_t bench_active;
uint32_t bench_cycles,bench_dt;
static volatile char line[24];
static volatile uint8_t index_rx,ready;
static uint32_t last_rx,session_start;
static uint8_t locked;
void bench_rx_byte(uint8_t c) {
    if(c=='\r')return;
    if(c=='\n') {if(index_rx>0){line[index_rx]=0;ready=1;} index_rx=0;return;}
    if(ready)return;
    if(index_rx<sizeof(line)-1)line[index_rx++]=c;else index_rx=0;
}
static void stop(void) {
    bench_active=0;Move_X=Move_Y=Move_Z=0;
    smooth_control.VX=smooth_control.VY=smooth_control.VZ=0;
    MOTOR_A.Target=MOTOR_B.Target=MOTOR_C.Target=MOTOR_D.Target=0;
    MOTOR_A.Motor_Pwm=MOTOR_B.Motor_Pwm=MOTOR_C.Motor_Pwm=MOTOR_D.Motor_Pwm=0;
    Incremental_PI_A(0,0);Incremental_PI_B(0,0);Incremental_PI_C(0,0);Incremental_PI_D(0,0);
    Set_Pwm(0,0,0,0,0);
}
void bench_poll(uint32_t now) {
    char cmd[24],*end;long value;
    if(ready) {
        taskENTER_CRITICAL();memcpy(cmd,(const void*)line,sizeof(cmd));ready=0;taskEXIT_CRITICAL();
        if(strcmp(cmd,"!STOP")==0){stop();locked=0;}
        else if(strncmp(cmd,"!V,",3)==0) {
            value=strtol(cmd+3,&end,10);
            if(*end || value<0 || value>500 || locked || !EN || Voltage<10 || SysVal.Time_count<1000)stop();
            else if(value==0)stop();
            else {if(!bench_active)session_start=now;bench_active=1;last_rx=now;Move_X=value/1000.0f;Move_Y=Move_Z=0;}
        } else stop();
    }
    if(bench_active && (!EN || Voltage<10 || now-last_rx>300 || now-session_start>=6000)) {stop();locked=1;}
    if(!bench_active)Move_X=Move_Y=Move_Z=0;
}

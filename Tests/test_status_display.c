#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../official_c30d/GCC/status_display.h"

/* Execute the real ROS command handler with motion IO stubbed on the host. */
static char line[96];
static int ready,EN=1,Flag_Stop;
static float Voltage=11.5f,Move_X,Move_Y,Move_Z;
static unsigned last_rx,bench_active,bench_mode;
static struct { unsigned Time_count; } SysVal={2000};
#define CONTROL_DELAY 1000
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
static void stop(void){bench_active=0;Move_X=Move_Y=Move_Z=0;}
static void Drive_Motor(float x,float y,float z){(void)x;(void)y;(void)z;}
static int numbers(char *s,long *values,int max){
    char *end;int n=0;
    while(*s){if(n==max)return -1;values[n++]=strtol(s,&end,10);if(end==s)return -1;
        if(*end==0)return n;if(*end!=',')return -1;s=end+1;if(!*s)return -1;}
    return n;
}
#include "../official_c30d/GCC/ros_motion.inc"

static void command(const char *s,unsigned now){snprintf(line,sizeof(line),"%s",s);ready=1;bench_poll(now);}

int main(void){
    char rows[5][22];R3DisplayStatus status;
    command("!CMD,100,0,0",100);
    assert(bench_active&&last_rx==100&&Move_X==.1f);
    command("!UI,1,0,2,0,0",200);
    assert(bench_active&&last_rx==100&&Move_X==.1f);
    status=r3_display_snapshot();
    r3_display_render(&status,200,11300,1,0,1,rows);
    assert(strcmp(rows[0],"BAT 11.30V MOTOR ON")==0);
    assert(strcmp(rows[1],"STATE: READY")==0);
    assert(strcmp(rows[2],"STEP: WAIT USER")==0);
    assert(strcmp(rows[3],"VISION: READY")==0);
    assert(strcmp(rows[4],"FAULT: NONE")==0);
    for(unsigned i=0;i<5;i++)assert(strlen(rows[i])<=21);
    command("!UI,9,0,2,0,0",220); /* Bad UI cannot move or renew motion. */
    assert(r3_display_snapshot().state==R3_UI_READY&&last_rx==100);
    command("!UI,2,2,2,0,0",400);
    assert(!bench_active&&Move_X==0); /* UI cannot defeat the 300ms watchdog. */
    command("!UI,2,2,2,0,0",410);
    assert(!bench_active); /* UI alone never starts a motor. */
    command("!CMD,100,0,0",500);
    Voltage=9.9f;command("!UI,1,0,2,0,0",510);
    assert(!bench_active); /* Retain immediate low-voltage stopping. */
    status=r3_display_snapshot();
    r3_display_render(&status,510,9900,1,0,1,rows);
    assert(strcmp(rows[1],"STATE: WAIT")==0&&strstr(rows[4],"LOW VOLT"));
    r3_display_render(&status,520,11400,0,0,1,rows);
    assert(strstr(rows[0],"MOTOR OFF")&&strstr(rows[4],"MOTOR OFF"));
    r3_display_render(&status,2500,11400,1,0,1,rows);
    assert(strstr(rows[1],"WAIT")&&strstr(rows[4],"PI OFFLINE"));
    assert(r3_display_update(3,0,2,4,1,2500));status=r3_display_snapshot();
    r3_display_render(&status,2501,11400,1,0,1,rows);
    assert(strcmp(rows[4],"MOTOR OFF TO RESET")==0);
    assert(!r3_display_update(1,12,2,0,0,2600));
    puts("PASS: five-line OLED, offline/low-voltage overrides, UI cannot move or renew motion");
    return 0;
}

#include "status_display.h"
#include <stdio.h>

static volatile R3DisplayStatus display;

int r3_display_update(long state, long step, long vision, long fault, long latched, uint32_t now) {
    if(state<0||state>4||step<0||step>11||vision<0||vision>4||fault<0||fault>10||latched<0||latched>1)
        return 0;
    display.state=state;display.step=step;display.vision=vision;
    display.fault=fault;display.latched=latched;display.received_ms=now;display.valid=1;
    return 1;
}

R3DisplayStatus r3_display_snapshot(void) { return display; }

void r3_display_render(const R3DisplayStatus *host, uint32_t now, unsigned millivolts,
                       int motor_on, int stopped, int warmed_up, char rows[5][22]) {
    static const char *states[]={"WAIT","READY","RUNNING","FAULT","DONE"};
    static const char *steps[]={"WAIT USER","PRECHECK","1/8 OUT DRIVE","2/8 OUT TURN",
        "3/8 OUT DRIVE","4/8 OUT TURN","CAPTURE","5/8 BACK TURN","6/8 BACK DRIVE",
        "7/8 BACK TURN","8/8 BACK DRIVE","COMPLETE"};
    static const char *visions[]={"OFF","LOADING","READY","BUSY","ERROR"};
    static const char *faults[]={"NONE","LOW VOLT","MOTOR OFF","PI/LINK LOST","GYRO INVALID",
        "NO FEEDBACK","WHEEL OUTPUT","POSE LIMIT","TIMEOUT","VISION ERROR","CHECK LOG"};
    int fresh=host->valid&&(uint32_t)(now-host->received_ms)<1500u;
    const char *state=fresh?states[host->state]:"WAIT";
    const char *fault=fresh?faults[host->fault]:"PI OFFLINE";
    if(!warmed_up){state="BOOT";fault="INITIALIZING";}
    if(stopped){state="WAIT";fault="STOP SWITCH";}
    if(!motor_on){state="WAIT";fault="MOTOR OFF";}
    if(millivolts<10000u){state="WAIT";fault="LOW VOLT";}
    snprintf(rows[0],22,"BAT %u.%02uV MOTOR %s",(millivolts/1000u)%100u,(millivolts/10u)%100u,motor_on?"ON":"OFF");
    snprintf(rows[1],22,"STATE: %s",state);
    snprintf(rows[2],22,"STEP: %s",fresh?steps[host->step]:"WAIT PI");
    snprintf(rows[3],22,"VISION: %s",fresh?visions[host->vision]:"WAIT PI");
    if(fresh&&host->latched&&motor_on&&millivolts>=10000u&&(now/2000u)%2u)
        snprintf(rows[4],22,"MOTOR OFF TO RESET");
    else snprintf(rows[4],22,"FAULT: %s",fault);
}

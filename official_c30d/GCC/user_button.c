#include "system.h"
#include "user_button.h"
volatile uint32_t r3_key_sequence,r3_key_ms;
volatile uint8_t r3_key_down,r3_key_accept;
void r3_user_button_poll(uint32_t now) {
 static R3UserButton state={.stable=1,.candidate=1};
 int event=r3_button_sample(&state,KEY?1:0,now);
 r3_key_down=!state.stable;
 if(event) {
  r3_key_accept=EN&&Voltage>=10&&!Flag_Stop&&SysVal.Time_count>=CONTROL_DELAY&&
    r3_imu_ok&&r3_imu_cal&&(uint32_t)(now-r3_imu_ms)<80;
  r3_key_ms=now;r3_key_sequence=state.sequence;
 }
}

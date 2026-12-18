#ifndef R3_USER_BUTTON_H
#define R3_USER_BUTTON_H
#include <stdint.h>
typedef struct {
 uint8_t stable,candidate,ticks,released;
 uint32_t sequence,last_ms;
} R3UserButton;
/* Raw is 1 while released, 0 while pressed; call every 10 ms. */
static inline int r3_button_sample(R3UserButton *s,uint8_t raw,uint32_t now) {
 if(raw!=s->candidate){s->candidate=raw;s->ticks=1;}
 else if(s->ticks<3)s->ticks++;
 if(s->ticks<3)return 0;
 if(raw){s->stable=1;s->released=1;return 0;}
 if(s->stable){
  s->stable=0;
  if(s->released){s->released=0;s->sequence++;s->last_ms=now;return 1;}
 }
 return 0;
}
extern volatile uint32_t r3_key_sequence,r3_key_ms;
extern volatile uint8_t r3_key_down,r3_key_accept;
void r3_user_button_poll(uint32_t now);
#endif

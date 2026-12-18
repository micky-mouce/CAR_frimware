#include "user_button.h"
#include <assert.h>
#include <stdio.h>
static uint32_t now;
static int samples(R3UserButton*s,int raw,int n){int events=0;while(n--){now+=10;events+=r3_button_sample(s,raw,now);}return events;}
int main(void){
 R3UserButton b={.stable=1,.candidate=1};
 assert(samples(&b,0,100)==0&&b.sequence==0); /* held during boot */
 assert(samples(&b,1,3)==0);
 assert(samples(&b,0,1)==0);assert(samples(&b,1,1)==0); /* bounce */
 assert(samples(&b,0,2)==0);assert(samples(&b,0,1)==1&&b.sequence==1);
 assert(samples(&b,0,100)==0);assert(samples(&b,1,3)==0);
 assert(samples(&b,0,3)==1&&b.sequence==2);
 assert(b.last_ms==now);
 puts("PASS: boot-held ignore, 30ms debounce, one event per press, hold/release and re-press");
}

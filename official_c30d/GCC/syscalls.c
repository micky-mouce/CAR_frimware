#include "system.h"
#include <sys/stat.h>
#include <errno.h>
int _write(int fd,const char *buf,int len) {
    int i;(void)fd;
    for(i=0;i<len;i++) {while(!(USART2->SR&USART_SR_TXE)){} USART2->DR=(u8)buf[i];}
    return len;
}
void *_sbrk(int incr) {
    extern char _end;static char *heap;char *old;
    if(!heap)heap=&_end;old=heap;
    if(incr<0 || heap+incr>(char*)0x2001e000) {errno=ENOMEM;return (void*)-1;}
    heap+=incr;return old;
}
int _close(int fd){(void)fd;return -1;}
int _fstat(int fd,struct stat *st){(void)fd;st->st_mode=S_IFCHR;return 0;}
int _isatty(int fd){(void)fd;return 1;}
int _lseek(int fd,int o,int w){(void)fd;(void)o;(void)w;return 0;}
int _read(int fd,char *b,int n){(void)fd;(void)b;(void)n;return 0;}
int _getpid(void){return 1;}
int _kill(int p,int s){(void)p;(void)s;return -1;}
void _exit(int status){(void)status;__disable_irq();for(;;){}}

void r3_assert_failed(void) { Set_Pwm(0,0,0,0,0); __disable_irq(); for(;;){} }

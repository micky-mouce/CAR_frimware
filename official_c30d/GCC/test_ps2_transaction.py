#!/usr/bin/env python3
"""Verify actual GPIO transaction is protected from RTOS task switches."""
from pathlib import Path
import re,subprocess,tempfile
root=Path(__file__).resolve().parents[1]
s=(root/'HARDWARE/pstwo.c').read_text()
m=re.search(r'void PS2_Read\(void\)\s*\{',s);i=m.end();depth=1
while depth:depth+=(s[i]=='{')-(s[i]=='}');i+=1
fn=s[m.start():i]
pre=r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
typedef uint8_t u8;typedef uint32_t u32;
#define GPIOC 0
#define CS 1
#define CLK 2
#define CMD 4
static int scheduler_locked,critical,cs_low,transfers,decoded,resets;
static u32 init_ms;static u8 Data[9];static int EN=1;
static struct {int Time_count;} SysVal={1200};
static u32 getSysTickCnt(void){return 20000;}
static void PS2_ResetInput(void){resets++;}
static void vTaskSuspendAll(void){assert(!scheduler_locked);scheduler_locked=1;}
static int xTaskResumeAll(void){assert(scheduler_locked&&!cs_low&&transfers==9);scheduler_locked=0;return 0;}
#define taskENTER_CRITICAL() do { assert(!scheduler_locked);critical=1; } while(0)
#define taskEXIT_CRITICAL() do { assert(critical);critical=0; } while(0)
static void GPIO_ResetBits(int port,int bits){(void)port;assert(bits==CS&&scheduler_locked);cs_low=1;}
static void GPIO_SetBits(int port,int bits){(void)port;assert(bits==(CS|CLK|CMD)&&scheduler_locked&&transfers==9);cs_low=0;}
static void bus_delay(void){assert(scheduler_locked&&cs_low);}
static u8 transfer(u8 tx){assert(scheduler_locked&&cs_low);assert(tx==(transfers==0?1:transfers==1?0x42:0));transfers++;return 128;}
static void PS2_ProcessPacket(const u8 p[9],u32 now,u8 enabled){assert(critical&&!scheduler_locked&&now==20000&&enabled);for(int j=0;j<9;j++)assert(p[j]==128);decoded++;}
'''
post=r'''
int main(void){PS2_Read();assert(transfers==9&&decoded==1&&!scheduler_locked&&!critical);SysVal.Time_count=0;PS2_Read();assert(resets==1&&decoded==1);puts("PASS: complete PS2 transaction cannot be task-switched; coherent input publish; startup sends no transaction");}
'''
# The old bench overspeed latch must not be callable in the PS2 motion branch.
motion=(root/'BALANCE/balance.c').read_text()
start=motion.index('PS2_CheckTimeout(getSysTickCnt());');end=motion.index('#else',start)
assert 'PS2_STOP_OVERSPEED' not in motion[start:end]
with tempfile.TemporaryDirectory() as td:
 p=Path(td)/'transaction.c';p.write_text(pre+fn+post)
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra',str(p),'-o',td+'/test'],check=True)
 subprocess.run([td+'/test'],check=True)
# Exercise the real task's initial phase and subsequent 20 ms poll cadence.
m=re.search(r'void pstwo_task\(void \*unused\)\s*\{',s);i=m.end();depth=1
while depth:depth+=(s[i]=='{')-(s[i]=='}');i+=1
task=s[m.start():i]
sim=r'''
#include <stdint.h>
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
typedef uint32_t u32;
#define R3_PS2_CONTROL 1
#define RATE_50_HZ 50
#define F2T(x) (1000u/(x))
static u32 now,last;static unsigned calls;static jmp_buf done;
static u32 getSysTickCnt(void){return now;}
static void vTaskDelay(u32 dt){assert(dt<20);now+=dt;}
static void vTaskDelayUntil(u32 *wake,u32 dt){assert(dt==20);assert(*wake<=now);*wake+=dt;now=*wake;}
static void PS2_Read(void){assert(now%20==5);if(calls)assert(now-last==20);last=now;if(++calls==4)longjmp(done,1);}
'''
main=r'''
int main(void){for(unsigned start=0;start<100;start++){now=start;calls=0;if(!setjmp(done))pstwo_task(0);assert(calls==4);}puts("PASS: actual PS2 task polls at 5 ms offset, every 20 ms, between 100 Hz control samples");}
'''
with tempfile.TemporaryDirectory() as td:
 p=Path(td)/'phase.c';p.write_text(sim+task+main)
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra',str(p),'-o',td+'/test'],check=True)
 subprocess.run([td+'/test'],check=True)

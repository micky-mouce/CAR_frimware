/* GPIO receiver adapter for the user's PC0/PC1/PC2/PC3 wiring.
 * Clock timing and pull-ups match the previously verified CAR/Hardware/PS2.c.
 * Official PS2_Control / Drive_Motor / PI remain the motion control path.
 */
#include "pstwo.h"

u8 usb_ps2_ready=0;
u8 Data[9];
u16 Handkey;
u16 MASK[]={1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
int Strat=0;
volatile u8 r3_ps2_valid;
volatile u32 r3_ps2_last_ms;
volatile u8 r3_ps2_reason=PS2_STOP_BOOT;
volatile u32 r3_ps2_good_frames,r3_ps2_bad_frames,r3_ps2_config_count;
u8 r3_ps2_raw[4]={128,128,128,128};
static u8 start_released;
static u16 last_buttons;
static u32 init_ms;
#define CLK GPIO_Pin_0
#define CS GPIO_Pin_1
#define CMD GPIO_Pin_2
#define DAT GPIO_Pin_3

static void bus_delay(void) {
    uint32_t start=DWT->CYCCNT;
    while((uint32_t)(DWT->CYCCNT-start)<SystemCoreClock/1000000u*16u) {}
}
static u8 transfer(u8 value) {
    u8 r=0,bit;
    for(bit=0;bit<8;bit++) {
        if(value&(1u<<bit)) GPIO_SetBits(GPIOC,CMD);
        else GPIO_ResetBits(GPIOC,CMD);
        GPIO_ResetBits(GPIOC,CLK); bus_delay();
        GPIO_SetBits(GPIOC,CLK);
        if(GPIO_ReadInputDataBit(GPIOC,DAT)) r|=1u<<bit;
        bus_delay();
    }
    GPIO_SetBits(GPIOC,CMD); bus_delay();
    return r;
}
void PS2_Init(void) {
    GPIO_InitTypeDef io;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC,ENABLE);
    GPIO_SetBits(GPIOC,CLK|CS|CMD);
    GPIO_StructInit(&io);
    io.GPIO_Pin=CLK|CS|CMD; io.GPIO_Mode=GPIO_Mode_OUT;
    io.GPIO_OType=GPIO_OType_PP; io.GPIO_Speed=GPIO_Speed_2MHz;
    io.GPIO_PuPd=GPIO_PuPd_UP; GPIO_Init(GPIOC,&io);
    io.GPIO_Pin=DAT;io.GPIO_Mode=GPIO_Mode_IN;GPIO_Init(GPIOC,&io);
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT=0;DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
    init_ms=getSysTickCnt();
    PS2_ResetInput();
}
void PS2_DisarmReason(u8 reason) {
    if(PS2_ON_Flag || reason==PS2_STOP_BOOT)r3_ps2_reason=reason;
    PS2_ON_Flag=0;Move_X=Move_Y=Move_Z=0;start_released=0;
}
void PS2_Disarm(void) {PS2_DisarmReason(PS2_STOP_SERIAL);}

static void neutral(void) {
    PS2_LX=PS2_LY=PS2_RX=PS2_RY=128;PS2_KEY=0;
    PS2_DisarmReason(PS2_STOP_FRAME);
}
void PS2_ResetInput(void) {
    neutral();r3_ps2_valid=0;r3_ps2_last_ms=0;last_buttons=0;
    r3_ps2_reason=PS2_STOP_BOOT;
}
void PS2_ProcessPacket(const u8 packet[9],u32 now,u8 enabled) {
    u16 buttons;u8 index;
    r3_ps2_raw[0]=packet[7];r3_ps2_raw[1]=packet[8];r3_ps2_raw[2]=packet[5];r3_ps2_raw[3]=packet[6];
    r3_ps2_valid=packet[2]==0x5a && (packet[1]==0x73 || packet[1]==0x79);
    if(!r3_ps2_valid){r3_ps2_bad_frames++;neutral();last_buttons=0;return;}
    r3_ps2_good_frames++;r3_ps2_last_ms=now;
    Handkey=((u16)packet[4]<<8)|packet[3];buttons=(u16)~Handkey;
    /* Restore b9b32de direct axes and button mapping, without added filters. */
    PS2_LX=packet[7];PS2_LY=packet[8];PS2_RX=packet[5];PS2_RY=packet[6];
    PS2_KEY=0;
    for(index=0;index<16;index++)if(buttons&(1u<<index)){PS2_KEY=index+1;break;}
    if(!enabled)PS2_DisarmReason(PS2_STOP_MOTOR);
    else if(buttons&1u)PS2_DisarmReason(PS2_STOP_SELECT);
    else {
        if(!(buttons&8u))start_released=1;
        if((buttons&8u)&&!(last_buttons&8u)&&start_released&&
           PS2_LX>108&&PS2_LX<148&&PS2_LY>108&&PS2_LY<148&&
           PS2_RX>108&&PS2_RX<148&&SysVal.Time_count>=CONTROL_DELAY){
            PS2_ON_Flag=1;Mode=PS2_Control_Mode;start_released=0;r3_ps2_reason=PS2_STOP_NONE;
        }
    }
    last_buttons=buttons;
}
void PS2_CheckTimeout(u32 now) {
    if(!r3_ps2_valid || now-r3_ps2_last_ms>100u){
        r3_ps2_valid=0;PS2_DisarmReason(PS2_STOP_TIMEOUT);
    }
    if(!EN)PS2_DisarmReason(PS2_STOP_MOTOR);
}

void PS2_Read(void) {
    u8 j;
    if(SysVal.Time_count<100 || getSysTickCnt()-init_ms<1000){PS2_ResetInput();return;}
    /* Match the original bare-metal driver: a frame cannot be time-sliced.
     * IRQs (including SysTick/UART) stay enabled; defer task switches only. */
    vTaskSuspendAll();
    GPIO_ResetBits(GPIOC,CS);bus_delay();
    for(j=0;j<9;j++)Data[j]=transfer(j==0?1:(j==1?0x42:0));
    GPIO_SetBits(GPIOC,CS|CLK|CMD);
    xTaskResumeAll();
    /* Publish axes, buttons and arming as one coherent input update. */
    taskENTER_CRITICAL();
    PS2_ProcessPacket(Data,getSysTickCnt(),EN!=0);
    taskEXIT_CRITICAL();
}
void pstwo_task(void *unused) {
    u32 wake,period=F2T(RATE_50_HZ),now=getSysTickCnt();(void)unused;
    /* Poll at 5,25,45... ms: the ~2.5 ms wire frame fits between the
     * 100 Hz encoder/control samples at 0,10,20... ms. */
    vTaskDelay((period+period/4u-now%period)%period);
    wake=getSysTickCnt();
    while(1) {
        vTaskDelayUntil(&wake,F2T(RATE_50_HZ));
#ifdef R3_PS2_CONTROL
        PS2_Read();
#endif
    }
}

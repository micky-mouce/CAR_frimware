#ifndef C30D_PS2_H
#define C30D_PS2_H
#include "stm32f4xx.h"
/* CLK=PC0, CS=PC1, CMD=PC2, DAT=PC3. No motor control. */
void PS2_Init(void);
uint8_t PS2_Read(uint8_t packet[9]);
#endif

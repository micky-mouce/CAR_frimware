#ifndef C30D_BATTERY_H
#define C30D_BATTERY_H
#include "PowerGuard.h"
void Battery_Init(void);
void Battery_Update(uint32_t now);
const PowerGuard *Battery_State(void);
uint16_t Battery_Raw(void);
#endif

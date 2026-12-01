#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f4xx.h"

void Encoder_Init(void);
/* Call before applying a changed logical PWM sign, including STOP. */
void Encoder_SetCommand(uint8_t index, int16_t pwm);
int16_t Encoder_GetDelta(uint8_t encoder_index);
float Encoder_GetRPM(uint8_t encoder_index, uint16_t period_ms);
uint32_t Encoder_GetTotal(uint8_t encoder_index);
float Encoder_CountsToRPM(int16_t delta, uint16_t period_ms);

#endif

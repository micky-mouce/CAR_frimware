#include <assert.h>
#include <stdio.h>
#include "Encoder.h"
#include "Motor.h"

static uint32_t counter;
uint32_t TIM_GetCounter(TIM_TypeDef *timer)
{
    (void)timer;
    return counter;
}

int main(void)
{
    counter = 10u;
    assert(Encoder_GetDelta(MOTOR_A) == 0); /* unknown direction at rest */
    assert(Encoder_GetTotal(MOTOR_A) == 0u);
    Encoder_SetCommand(MOTOR_A, 600);
    counter += 11u;
    assert(Encoder_GetDelta(MOTOR_A) == 11);
    assert(Encoder_GetTotal(MOTOR_A) == 11u);
    counter += 3u;
    Encoder_SetCommand(MOTOR_A, -600); /* pending edges keep previous sign */
    assert(Encoder_GetTotal(MOTOR_A) == 14u);
    counter += 5u;
    assert(Encoder_GetDelta(MOTOR_A) == -5);
    assert(Encoder_GetTotal(MOTOR_A) == 9u);
    counter += 2u;
    Encoder_SetCommand(MOTOR_A, 0);
    assert(Encoder_GetTotal(MOTOR_A) == 7u);
    counter += 10u;
    assert(Encoder_GetDelta(MOTOR_A) == 0);
    assert(Encoder_GetTotal(MOTOR_A) == 7u);
    Encoder_SetCommand(MOTOR_A, 600);
    counter += 11u;
    assert(Encoder_GetRPM(MOTOR_A, 50u) > 59.99f);
    counter += 11u;
    assert(Encoder_GetRPM(MOTOR_A, 50u) < 60.01f);
    Encoder_SetCommand(MOTOR_A, -600);
    counter += 11u;
    assert(Encoder_GetRPM(MOTOR_A, 50u) < -59.99f);
    counter = 65530u; /* establish a sample just before low-16-bit wrap */
    (void)Encoder_GetDelta(MOTOR_A);
    counter = 65540u;
    assert(Encoder_GetDelta(MOTOR_A) == -10);
    assert(Encoder_GetDelta(4u) == 0);
    puts("PASS: single A0 pulses, inferred direction, transition drain, stop, 1x RPM and counter wrap");
    return 0;
}

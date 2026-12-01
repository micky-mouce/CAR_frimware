#include "Encoder.h"
#include "Motor.h"
#include "BoardConfig.h"

static TIM_TypeDef * const encoder_timer[MOTOR_COUNT] =
{
    TIM2, TIM3, TIM4, TIM5
};

static int16_t encoder_last_count[MOTOR_COUNT] = {0, 0, 0, 0};
/* Before ENCODER_SIGN, modulo 2^32. A single-channel mode instead assigns
 * the command sign to real A0 pulses; it is not a measured direction. */
static uint32_t encoder_total[MOTOR_COUNT];
#if ENCODER_A_SINGLE_CHANNEL
static int8_t a_command_direction;
#endif

void Encoder_SetCommand(uint8_t index, int16_t pwm)
{
#if ENCODER_A_SINGLE_CHANNEL
    int8_t direction = pwm > 0 ? 1 : (pwm < 0 ? -1 : 0);
    if (index == MOTOR_A && direction != a_command_direction)
    {
        /* Account for pending edges with the OLD command sign first. */
        (void)Encoder_GetDelta(MOTOR_A);
        a_command_direction = direction;
    }
#else
    (void)index;
    (void)pwm;
#endif
}

uint32_t Encoder_GetTotal(uint8_t index)
{
    return (index < MOTOR_COUNT) ? encoder_total[index] : 0u;
}

static void Encoder_InitTimer(TIM_TypeDef *timer, uint32_t period)
{
    TIM_TimeBaseInitTypeDef time_base;
    TIM_ICInitTypeDef input_capture;

    TIM_TimeBaseStructInit(&time_base);
    time_base.TIM_Prescaler = 0u;
    time_base.TIM_CounterMode = TIM_CounterMode_Up;
    time_base.TIM_Period = period;
    time_base.TIM_ClockDivision = TIM_CKD_DIV1;
    time_base.TIM_RepetitionCounter = 0u;
    TIM_TimeBaseInit(timer, &time_base);

    TIM_EncoderInterfaceConfig(timer, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising,
                               TIM_ICPolarity_Rising);

    TIM_ICStructInit(&input_capture);
    input_capture.TIM_Channel = TIM_Channel_1;
    input_capture.TIM_ICFilter = 10u;
    TIM_ICInit(timer, &input_capture);
    input_capture.TIM_Channel = TIM_Channel_2;
    TIM_ICInit(timer, &input_capture);

    TIM_SetCounter(timer, 0u);
    TIM_Cmd(timer, ENABLE);
}

void Encoder_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    uint8_t index;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB,
                           ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM3 |
                           RCC_APB1Periph_TIM4 | RCC_APB1Periph_TIM5,
                           ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource15, GPIO_AF_TIM2);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource3, GPIO_AF_TIM2);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource4, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource5, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource6, GPIO_AF_TIM4);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_TIM4);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_TIM5);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource1, GPIO_AF_TIM5);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_15;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_5 |
                                  GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    Encoder_InitTimer(TIM2, 0xFFFFFFFFu);
#if ENCODER_A_SINGLE_CHANNEL
    /* Replace quadrature decoding with a filtered TI1 external pulse clock.
     * CH2/PB3 does not participate. One rising edge per A0 pulse. */
    TIM_Cmd(TIM2, DISABLE);
    TIM_SelectSlaveMode(TIM2, TIM_SlaveMode_External1);
    TIM_TIxExternalClockConfig(TIM2, TIM_TIxExternalCLK1Source_TI1,
                               TIM_ICPolarity_Rising, 10u);
    TIM_CounterModeConfig(TIM2, TIM_CounterMode_Up);
    TIM_SetCounter(TIM2, 0u);
    a_command_direction = 0;
    TIM_Cmd(TIM2, ENABLE);
#endif
    Encoder_InitTimer(TIM3, 0xFFFFu);
    Encoder_InitTimer(TIM4, 0xFFFFu);
    Encoder_InitTimer(TIM5, 0xFFFFu);

    for (index = 0u; index < MOTOR_COUNT; index++)
    {
        encoder_last_count[index] = 0;
        encoder_total[index] = 0u;
    }
}

int16_t Encoder_GetDelta(uint8_t encoder_index)
{
    int16_t now;
    int16_t delta;

    if (encoder_index >= MOTOR_COUNT)
    {
        return 0;
    }

    now = (int16_t)TIM_GetCounter(encoder_timer[encoder_index]);
    delta = (int16_t)(now - encoder_last_count[encoder_index]);
    encoder_last_count[encoder_index] = now;
#if ENCODER_A_SINGLE_CHANNEL
    if (encoder_index == MOTOR_A)
    {
        /* At rest direction is unknown: discard signed displacement rather
         * than assigning hand motion/coasting an invented direction. */
        delta = (int16_t)((uint16_t)delta * a_command_direction);
    }
#endif
    encoder_total[encoder_index] += (uint32_t)(int32_t)delta;
    return delta;
}

float Encoder_CountsToRPM(int16_t delta, uint16_t period_ms)
{
    float counts_per_output_rev = ENCODER_PPR * 4.0f * GEAR_RATIO;
    if (period_ms == 0u) return 0.0f;
    return ((float)delta / counts_per_output_rev) *
           (60000.0f / (float)period_ms);
}

float Encoder_GetRPM(uint8_t encoder_index, uint16_t period_ms)
{
    static const int8_t encoder_sign[MOTOR_COUNT] =
    {
        ENCODER_SIGN_A, ENCODER_SIGN_B, ENCODER_SIGN_C, ENCODER_SIGN_D
    };
    int16_t delta;

    if (encoder_index >= MOTOR_COUNT)
    {
        return 0.0f;
    }

    delta = Encoder_GetDelta(encoder_index);
#if ENCODER_A_SINGLE_CHANNEL
    if (encoder_index == MOTOR_A)
    {
        /* A0 rising-edge count is 1x; the common converter expects 4x. */
        return Encoder_CountsToRPM(delta, period_ms) * 4.0f;
    }
#endif
    delta *= encoder_sign[encoder_index];
    return Encoder_CountsToRPM(delta, period_ms);
}

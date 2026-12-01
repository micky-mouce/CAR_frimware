#include "MecanumTest.h"

/* Standard PS2 pressed bits, low byte from packet[3]. */
#define R2 (1u << 9)
#define L2 (1u << 8)
#define STOP_KEYS ((1u << 0) | (1u << 3))
#define ACTION_KEYS (0xf000u | 0x0c00u | 0x00f0u)

const char *MC_TestName(uint8_t action)
{
    static const char * const name[] = {
        "STOP", "FWD", "BACK", "LEFT", "RIGHT", "CCW", "CW",
        "A ONLY", "B ONLY", "C ONLY", "D ONLY"
    };
    return action < 11u ? name[action] : "STOP";
}

void MC_TestMix(uint8_t action, int16_t amplitude, int16_t targets[4])
{
    /* X rollers, TOP VIEW. All logical positive speeds mean wheel-forward.
     * Columns: A front-left, B front-right, C rear-left, D rear-right. */
    static const int8_t mix[11][4] = {
        {0,0,0,0}, {1,1,1,1}, {-1,-1,-1,-1},
        {-1,1,1,-1}, {1,-1,-1,1}, {-1,1,-1,1}, {1,-1,1,-1},
        {1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}
    };
    uint8_t i;
    if (action > 10u) action = 0u;
    if (amplitude > MC_TEST_PWM) amplitude = MC_TEST_PWM;
    if (amplitude < -MC_TEST_PWM) amplitude = -MC_TEST_PWM;
    for (i = 0u; i < 4u; i++) targets[i] = mix[action][i] * amplitude;
}

void MC_TestStep(MC_TestState *s, uint32_t now, uint8_t valid,
                 uint8_t enabled, uint16_t buttons)
{
    int16_t targets[4];
    uint16_t keys = buttons & ACTION_KEYS;
    uint8_t action = 0u, i;
    int16_t reverse = 1;
    (void)now; /* Continuous held operation has no duration limit. */

    if (!valid || !enabled || (buttons & STOP_KEYS))
    {
        s->armed = 0u;
        s->neutral_count = 0u;
    }
    else if (!(buttons & (ACTION_KEYS | R2 | L2)))
    {
        if (s->neutral_count < 3u) s->neutral_count++;
        if (s->neutral_count >= 3u) s->armed = 1u;
    }
    else s->neutral_count = 0u;

    /* Exactly one action: conflicting keys always stop. R2 is hold-to-run. */
    if (valid && enabled && s->armed && !(buttons & STOP_KEYS) &&
        (buttons & R2) && keys && !(keys & (keys - 1u)))
    {
        switch (keys)
        {
            case 0x0010: action = 1u; break; /* up */
            case 0x0040: action = 2u; break; /* down */
            case 0x0080: action = 3u; break; /* left strafe */
            case 0x0020: action = 4u; break; /* right strafe */
            case 0x0400: action = 5u; break; /* L1 CCW */
            case 0x0800: action = 6u; break; /* R1 CW */
            case 0x1000: action = 7u; break; /* triangle A */
            case 0x2000: action = 8u; break; /* circle B */
            case 0x8000: action = 9u; break; /* square C */
            case 0x4000: action = 10u; break; /* cross D */
            default: break;
        }
        if (action >= 7u && (buttons & L2)) reverse = -1;
    }
    s->moving = action != 0u;
    MC_TestMix(action, MC_TEST_PWM * reverse, targets);
    /* Any action/direction change inserts a complete zero-output step. */
    for (i = 0u; i < 4u; i++)
    {
        int16_t target = targets[i];
        int16_t previous = s->pwm[i];
        if (!action || action != s->action || (int32_t)target * previous < 0)
            s->pwm[i] = 0;
        else if (target > previous + 120) s->pwm[i] = previous + 120;
        else if (target < previous - 120) s->pwm[i] = previous - 120;
        else s->pwm[i] = target;
    }
    s->action = action;
}

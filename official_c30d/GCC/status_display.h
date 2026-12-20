#ifndef R3_STATUS_DISPLAY_H
#define R3_STATUS_DISPLAY_H
#include <stdint.h>

/* Display-only protocol. These values never enter the motor controller. */
enum { R3_UI_WAIT, R3_UI_READY, R3_UI_RUN, R3_UI_FAULT, R3_UI_DONE };
enum { R3_VISION_OFF, R3_VISION_LOADING, R3_VISION_READY, R3_VISION_BUSY, R3_VISION_ERROR };
enum { R3_FAULT_NONE, R3_FAULT_VOLTAGE, R3_FAULT_MOTOR, R3_FAULT_LINK,
       R3_FAULT_IMU, R3_FAULT_FEEDBACK, R3_FAULT_OUTPUT, R3_FAULT_POSE,
       R3_FAULT_TIMEOUT, R3_FAULT_VISION, R3_FAULT_OTHER };
typedef struct {
    uint32_t received_ms;
    uint8_t valid, state, step, vision, fault, latched;
} R3DisplayStatus;

int r3_display_update(long state, long step, long vision, long fault, long latched, uint32_t now);
R3DisplayStatus r3_display_snapshot(void);
void r3_display_render(const R3DisplayStatus *host, uint32_t now, unsigned millivolts,
                       int motor_on, int stopped, int warmed_up, char rows[5][22]);
#endif

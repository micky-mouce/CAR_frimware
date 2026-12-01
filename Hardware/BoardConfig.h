#ifndef __BOARDCONFIG_H
#define __BOARDCONFIG_H

/*
 * Radial 4-omni layout, TOP VIEW (front is BETWEEN A and B):
 *                  FRONT
 *              A           B
 *                    +
 *              C           D
 * A/B/C/D connect to the correspondingly labelled board motor sockets.
 * Positive wheel RPM drives the chassis along the CCW tangent at that wheel.
 * Raw electrical polarities cannot be inferred from a chassis photo.
 * These +1 values are starting values; verify motor AND encoder polarity.
 * If positive PWM drives a wheel along the CW tangent, change MOTOR_SIGN.
 * If CCW-chassis wheel rotation reads negative, change ENCODER_SIGN.
 * The two signs are calibrated independently, not blindly flipped together.
 * MOTOR_SIGN reverses the bridge output, ENCODER_SIGN corrects the measured
 * speed polarity used by PID.
 */
#define MOTOR_SIGN_A       1
#define MOTOR_SIGN_B       -1
#define MOTOR_SIGN_C       -1
#define MOTOR_SIGN_D       1

#define ENCODER_SIGN_A     1
#define ENCODER_SIGN_B     1
#define ENCODER_SIGN_C     1
#define ENCODER_SIGN_D     1

/* New replacement board uses normal two-channel quadrature on all wheels.
 * Old damaged-board workaround is opt-in with -DENCODER_A_SINGLE_CHANNEL=1. */
#ifndef ENCODER_A_SINGLE_CHANNEL
#define ENCODER_A_SINGLE_CHANNEL 0
#endif

#define ENCODER_PPR        11.0f
/* User-confirmed 20:1 reduction. Encoder 11 PPR still needs turn-count check. */
#define GEAR_RATIO         20.0f

/* Temporary C-channel commissioning mode: its captured encoder readings are
 * not yet validated. Keep reporting them, but do not use them to drive C.
 * In this mode the requested RPM is a speed setting, not regulated wheel RPM.
 */
#define C_USE_ENCODER_PID          0
#define C_OPEN_LOOP_PWM_PER_RPM    60
#define C_OPEN_LOOP_MAX_PWM        3200
#define C_OPEN_LOOP_SLEW_STEP       120 /* per 50 ms control tick */

#endif

# GCC calibration build

Run `make -C CAR` from the workspace root. The default toolchain is the existing
cached Ubuntu ARM GCC. Output: `CAR/build-calibration/C30D_calibration.bin`.
The build uses the existing vendor SystemInit (8MHz HSE, 168MHz core), a minimal
GCC startup/vector table for SysTick and USART1/3, and the real ARM instructions
required by this project's CMSIS subset. No test shim is used on the target.
Other interrupts are not enabled by this project. Do not enable additional IRQs
without extending the vector table.

New diagnostic protocol, in addition to existing motion commands:

- `DIAG`: enables extra feedback and returns
  `DIAG,VERSION=1,MAX_PWM=1600,BOOST_MAX_PWM=6000,MAX_TEST_MS=8000`. Does not renew motion heartbeat.
- `ENC,MS=...,EN=...,RAW_A=...,RAW_B=...,RAW_C=...,RAW_D=...`:
  automatic extra feedback after DIAG; raw integrated counts before encoder
  polarity mapping, modulo 2^32; EN is the sampled motor enable input.
- `TEST,A,120`: run only A with logical PWM +120; A/B/C/D supported, signed PWM
  limited to +/-1600. Existing MOTOR_SIGN values still apply. Resend every 100ms.
  Uses 120-count slew per 50ms tick. Hardware enable and the existing 500ms
  watchdog remain in force. Each test session has an independent 8s limit;
  an explicit STOP is needed after that limit. Wheel/direction changes require
  STOP; otherwise the controller stops and locks further tests until STOP.
- `BOOST,A,2400`: explicit short startup test with the same single-wheel,
  slew, enable, 500ms heartbeat and 8s hard-limit protections, but +/-6000 cap.
  Normal TEST retains +/-1600 cap. The host pulse command limits duration to6s.
- `STOP`: clears all drive outputs and test state/lock.

TEST reports normal STATUS with MOTION=STOP, zero target RPM, and measured
RPM/PWM. The updated ROS bridge relays ENC as /c30d/rx and validated JSON on
/c30d/encoder, but does not forward TEST commands. Use the dedicated direct-serial tool with exclusive port ownership.
Do not run the ROS bridge/keyboard at the same time as the calibration tool.

2026-11-28: the generated binary was flashed with successful write verification.
DIAG/ENC and Motor-OFF refusal of TEST were verified live. Initial UART output
was unavailable and recovered after debug halt/resume without a code change;
the root cause remains unresolved. Motor-ON tests and full calibration are
not yet completed. See ros2_ws/log/calibration/flash_verification_20261128.json.
Before flashing, keep Motor OFF, back up the board's current flash twice using
`c30d_bringup/tools/stlink_read.py --backup`, verify matching hashes, then use
the existing ST-LINK flash tool with write verification. Do not assume an older
backup matches the current board.

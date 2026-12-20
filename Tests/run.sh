#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
build_dir=$(mktemp -d)
trap 'rm -rf "$build_dir"' EXIT HUP INT TERM
# CMSIS shim only supplies host compiler definitions; no MCU init is run.
cc=${CC:-gcc}
"$cc" -std=gnu99 -Wall -Wextra -Werror -Wno-int-to-pointer-cast -Wno-unknown-pragmas \
    -DSTM32F40_41xxx -DUSE_STDPERIPH_DRIVER \
    -ITests/support -IHardware -IUser -IVendor/CMSIS/Include \
    -IVendor/Device/Include -IVendor/Device/StdPeriph_Driver/inc \
    -ffunction-sections -fdata-sections \
    Tests/test_firmware.c Hardware/Motion.c Hardware/PID.c Hardware/Board.c Hardware/Encoder.c \
    -Wl,--gc-sections -o "$build_dir/test_firmware"
"$build_dir/test_firmware"
"$cc" -std=c99 -Wall -Wextra -Werror -IHardware \
    Tests/test_mecanum.c Hardware/MecanumTest.c -o "$build_dir/test_mecanum"
"$build_dir/test_mecanum"
"$cc" -std=gnu99 -Wall -Wextra -Werror -Wno-int-to-pointer-cast -Wno-unknown-pragmas \
    -DSTM32F40_41xxx -DUSE_STDPERIPH_DRIVER -DC30D_MECANUM_TEST -DENCODER_A_SINGLE_CHANNEL=1 \
    -ITests/support -IHardware -IUser -IVendor/CMSIS/Include \
    -IVendor/Device/Include -IVendor/Device/StdPeriph_Driver/inc \
    -ffunction-sections -fdata-sections Tests/test_single_encoder.c Hardware/Encoder.c \
    -Wl,--gc-sections -o "$build_dir/test_single_encoder"
"$build_dir/test_single_encoder"
"$cc" -std=c99 -Wall -Wextra -Werror -IHardware \
    Tests/test_power_guard.c Hardware/PowerGuard.c Hardware/MecanumTest.c -o "$build_dir/test_power_guard"
"$build_dir/test_power_guard"

"$cc" -std=c99 -Wall -Wextra -Werror -Wno-misleading-indentation \
    Tests/test_status_display.c official_c30d/GCC/status_display.c -o "$build_dir/test_status_display"
"$build_dir/test_status_display"

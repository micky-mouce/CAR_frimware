TOOLCHAIN ?= $(HOME)/.cache/c30d-tools/ubuntu24.04/usr/bin/arm-none-eabi-
CC := $(TOOLCHAIN)gcc
OBJCOPY := $(TOOLCHAIN)objcopy
FLAGS := -mcpu=cortex-m4 -mthumb -mfloat-abi=soft -Os -g -ffreestanding -fno-builtin -ffunction-sections -fdata-sections -Wall -Wextra
DEFS := -DSTM32F40_41xxx -DUSE_STDPERIPH_DRIVER -DHSE_VALUE=8000000
DEFS += $(EXTRA_DEFS)
INCLUDES := -IGCC -IHardware -IUser -IVendor/CMSIS/Include -IVendor/Device/Include -IVendor/Device/StdPeriph_Driver/inc
BUILD_DIR ?= build-calibration
MAIN_SOURCE ?= User/main.c
BINARY_NAME ?= C30D_calibration
SOURCES := $(wildcard Hardware/*.c) $(MAIN_SOURCE) User/stm32f4xx_it.c Vendor/Device/Source/system_stm32f4xx.c $(wildcard Vendor/Device/StdPeriph_Driver/src/*.c)
OBJECTS := $(patsubst %.c,$(BUILD_DIR)/%.o,$(SOURCES)) $(BUILD_DIR)/GCC/startup.o
.PHONY: all
all: $(BUILD_DIR)/$(BINARY_NAME).bin
$(BUILD_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(FLAGS) $(DEFS) $(INCLUDES) -MMD -MP -c $< -o $@
$(BUILD_DIR)/GCC/startup.o: GCC/startup.S
	@mkdir -p $(dir $@)
	$(CC) $(FLAGS) -c $< -o $@
$(BUILD_DIR)/$(BINARY_NAME).elf: $(OBJECTS) GCC/stm32f407ve.ld
	$(CC) $(FLAGS) -nostdlib -T GCC/stm32f407ve.ld -Wl,--gc-sections,-Map,$(BUILD_DIR)/$(BINARY_NAME).map $(OBJECTS) -lgcc -o $@
$(BUILD_DIR)/$(BINARY_NAME).bin: $(BUILD_DIR)/$(BINARY_NAME).elf
	$(OBJCOPY) -O binary $< $@
-include $(OBJECTS:.o=.d)

.PHONY: keyboard
keyboard:
	$(MAKE) BUILD_DIR=build-keyboard-ps2logic MAIN_SOURCE=User/mecanum_keyboard.c BINARY_NAME=C30D_mecanum_keyboard EXTRA_DEFS="-DC30D_MECANUM_TEST -DMC_TEST_PWM=3025" all

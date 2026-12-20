TOOLCHAIN ?= $(HOME)/.cache/c30d-tools/ubuntu24.04/usr/bin/arm-none-eabi-
CC := $(TOOLCHAIN)gcc
OBJCOPY := $(TOOLCHAIN)objcopy
NEWLIB := $(HOME)/.cache/c30d-tools/ubuntu24.04/usr
CPU := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
FLAGS := $(CPU) -std=gnu99 -Os -g -ffunction-sections -fdata-sections -fcommon -Wall -Wno-pointer-sign -Wno-unused-variable -Wno-unused-but-set-variable -Wno-misleading-indentation
CONTROL_MODE ?= ros
BUILD_DIR ?= build-$(CONTROL_MODE)
DEFS := -DSTM32F40_41xxx -DUSE_STDPERIPH_DRIVER -DHSE_VALUE=8000000 -D__FPU_PRESENT=1 -DARM_MATH_CM4
ifeq ($(CONTROL_MODE),ps2)
DEFS += -DR3_PS2_CONTROL
else ifeq ($(CONTROL_MODE),ros)
DEFS += -DR3_ROS_CONTROL
else ifneq ($(CONTROL_MODE),bench)
$(error CONTROL_MODE must be ros, ps2 or bench)
endif
INC := -ICORE -ISYSTEM/delay -ISYSTEM/sys -ISYSTEM/usart -IUSER -IHARDWARE -IHARDWARE/ICM20948 -IHARDWARE/MPU6050 -IGCC -IBALANCE -IFWLIB/inc -IFreeRTOS/include -IFreeRTOS/portable/GCC/ARM_CM4F -isystem $(NEWLIB)/include/newlib
SOURCES := USER/main.c USER/stm32f4xx_it.c USER/system_stm32f4xx.c HARDWARE/adc.c HARDWARE/encoder.c HARDWARE/key.c HARDWARE/LED.C HARDWARE/motor.c HARDWARE/oled.c HARDWARE/pstwo.c HARDWARE/timer.c HARDWARE/usartx.c HARDWARE/ICM20948/ICM20948.c HARDWARE/MPU6050/MPU6050.c HARDWARE/I2C.c SYSTEM/delay/delay.c SYSTEM/sys/sys.c SYSTEM/usart/usart.c FWLIB/src/misc.c FWLIB/src/stm32f4xx_gpio.c FWLIB/src/stm32f4xx_rcc.c FWLIB/src/stm32f4xx_syscfg.c FWLIB/src/stm32f4xx_usart.c FWLIB/src/stm32f4xx_adc.c FWLIB/src/stm32f4xx_can.c FWLIB/src/stm32f4xx_tim.c FWLIB/src/stm32f4xx_pwr.c FreeRTOS/croutine.c FreeRTOS/event_groups.c FreeRTOS/list.c FreeRTOS/queue.c FreeRTOS/tasks.c FreeRTOS/timers.c FreeRTOS/portable/GCC/ARM_CM4F/port.c FreeRTOS/portable/MemMang/heap_4.c BALANCE/system.c BALANCE/balance.c BALANCE/robot_select_init.c BALANCE/show.c GCC/syscalls.c GCC/bench.c GCC/wheel_pi.c
ifeq ($(CONTROL_MODE),ros)
SOURCES += GCC/imu_feedback.c GCC/user_button.c GCC/status_display.c
endif
OBJECTS := $(addprefix $(BUILD_DIR)/,$(addsuffix .o,$(SOURCES))) $(BUILD_DIR)/GCC/startup.o
all: $(BUILD_DIR)/C30D_R3_official.bin
$(BUILD_DIR)/%.c.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(FLAGS) $(DEFS) $(INC) -MMD -MP -c $< -o $@
$(BUILD_DIR)/%.C.o: %.C
	@mkdir -p $(dir $@)
	$(CC) -x c $(FLAGS) $(DEFS) $(INC) -MMD -MP -c $< -o $@
$(BUILD_DIR)/GCC/startup.o: GCC/startup.S
	@mkdir -p $(dir $@)
	$(CC) $(CPU) -c $< -o $@
$(BUILD_DIR)/C30D_R3_official.elf: $(OBJECTS) GCC/stm32f407ve.ld
	$(CC) $(CPU) -nostartfiles -T GCC/stm32f407ve.ld -Wl,--gc-sections,-Map,$(BUILD_DIR)/C30D_R3_official.map $(OBJECTS) -L$(NEWLIB)/lib/arm-none-eabi/newlib/thumb/v7e-m+fp/hard -lc -lm -lgcc -o $@
$(BUILD_DIR)/C30D_R3_official.bin: $(BUILD_DIR)/C30D_R3_official.elf
	$(OBJCOPY) -O binary $< $@
	$(TOOLCHAIN)size $<
-include $(OBJECTS:.o=.d)

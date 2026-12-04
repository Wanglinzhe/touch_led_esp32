# STM32G431CBT6 lower-board firmware Makefile
#
# PC unit tests:
#   make test
#
# ARM Cortex-M4F firmware (needs STM32_LIBS pointing to ST's cmsis_core,
# cmsis_device_g4 and stm32g4xx_hal_driver repositories):
#   make firmware STM32_LIBS=/tmp/stm

STM32_LIBS ?= /tmp/stm
BUILD      ?= build
CC_HOST    ?= gcc
CC_ARM     ?= arm-none-eabi-gcc
OBJCOPY    ?= arm-none-eabi-objcopy
SIZE       ?= arm-none-eabi-size

HOST_DIR   := ../../main

APP_SRCS := \
	app/lower_fw.c \
	$(HOST_DIR)/lower_link_protocol.c \
	$(HOST_DIR)/adc_debug_protocol.c

HAL_DIR    := $(STM32_LIBS)/stm32g4xx_hal_driver
CMSIS_DEV  := $(STM32_LIBS)/cmsis_device_g4
CMSIS_CORE := $(STM32_LIBS)/cmsis_core

HAL_SRCS := \
	$(HAL_DIR)/Src/stm32g4xx_hal.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_adc.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_adc_ex.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_comp.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_cortex.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_dac.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_dac_ex.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_dma.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_dma_ex.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_exti.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_flash.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_flash_ex.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_gpio.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_i2c.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_i2c_ex.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_pwr.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_pwr_ex.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_rcc.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_rcc_ex.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_tim.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_tim_ex.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_uart.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_uart_ex.c \
	$(CMSIS_DEV)/Source/Templates/system_stm32g4xx.c

PORT_SRCS := \
	port/main.c \
	port/stm32g4xx_it.c

ASM_SRCS := $(CMSIS_DEV)/Source/Templates/gcc/startup_stm32g431xx.s

ARM_CFLAGS := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
	-std=c11 -Os -ffunction-sections -fdata-sections -Wall -Wextra \
	-DSTM32G431xx -DUSE_HAL_DRIVER \
	-Iapp -Iport -I$(HOST_DIR) \
	-I$(HAL_DIR)/Inc -I$(CMSIS_DEV)/Include -I$(CMSIS_CORE)/Include -I$(CMSIS_CORE)/CMSIS/Core/Include

ARM_LDFLAGS := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
	-Tport/STM32G431CBTx_FLASH.ld -specs=nano.specs -specs=nosys.specs \
	-Wl,--gc-sections -Wl,-Map=$(BUILD)/lower_g431.map

.PHONY: test firmware clean

test:
	@mkdir -p $(BUILD)
	$(CC_HOST) -std=c11 -Wall -Wextra -Werror -Iapp -I$(HOST_DIR) \
		tests/test_lower_fw.c $(APP_SRCS) -o $(BUILD)/test_lower_fw
	$(BUILD)/test_lower_fw

firmware:
	@mkdir -p $(BUILD)
	$(CC_ARM) $(ARM_CFLAGS) $(APP_SRCS) $(PORT_SRCS) $(HAL_SRCS) $(ASM_SRCS) \
		$(ARM_LDFLAGS) -o $(BUILD)/lower_g431.elf
	$(OBJCOPY) -O binary $(BUILD)/lower_g431.elf $(BUILD)/lower_g431.bin
	$(SIZE) $(BUILD)/lower_g431.elf

clean:
	rm -rf $(BUILD)

# STM32G431CBT6 lower-board firmware Makefile (C++17 OOP, zero-heap)
#
# PC unit tests (C++17 OOP + legacy C regression):
#   make test
#
# ARM Cortex-M4F firmware (needs STM32_LIBS pointing to ST's cmsis_core,
# cmsis_device_g4 and stm32g4xx_hal_driver repositories):
#   make firmware STM32_LIBS=/path/to/stm_libs

STM32_LIBS ?= /tmp/stm
BUILD      ?= build
CC_HOST    ?= gcc
CXX_HOST   ?= g++
CC_ARM     ?= arm-none-eabi-gcc
CXX_ARM    ?= arm-none-eabi-g++
OBJCOPY    ?= arm-none-eabi-objcopy
SIZE       ?= arm-none-eabi-size

HOST_DIR   := ../../main

PROTO_C_SRCS := \
	$(HOST_DIR)/lower_link_protocol.c \
	$(HOST_DIR)/lower_link_crypto.c \
	$(HOST_DIR)/adc_debug_protocol.c

APP_CPP_SRCS := \
	app/lower_board_app.cpp

PORT_CPP_SRCS := \
	port/stm32_board_hal.cpp \
	port/main.cpp \
	port/stm32g4xx_it.cpp

HAL_DIR    := $(STM32_LIBS)/stm32g4xx_hal_driver
CMSIS_DEV  := $(STM32_LIBS)/cmsis_device_g4
CMSIS_CORE := $(STM32_LIBS)/cmsis_core

HAL_SRCS := \
	$(HAL_DIR)/Src/stm32g4xx_hal.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_adc.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_adc_ex.c \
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
	$(HAL_DIR)/Src/stm32g4xx_hal_iwdg.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_pwr.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_pwr_ex.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_rcc.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_rcc_ex.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_tim.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_tim_ex.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_uart.c \
	$(HAL_DIR)/Src/stm32g4xx_hal_uart_ex.c \
	$(CMSIS_DEV)/Source/Templates/system_stm32g4xx.c

ASM_SRCS := $(CMSIS_DEV)/Source/Templates/gcc/startup_stm32g431xx.s

ARM_COMMON := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
	-Os -ffunction-sections -fdata-sections -Wall -Wextra \
	-DSTM32G431xx -DUSE_HAL_DRIVER \
	-Iapp -Iport -I$(HOST_DIR) \
	-I$(HAL_DIR)/Inc -I$(CMSIS_DEV)/Include -I$(CMSIS_CORE)/Include -I$(CMSIS_CORE)/CMSIS/Core/Include

ARM_CFLAGS   := $(ARM_COMMON) -std=c11
ARM_CXXFLAGS := $(ARM_COMMON) -std=c++17 -fno-exceptions -fno-rtti -fno-threadsafe-statics

ARM_LDFLAGS := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
	-Tport/STM32G431CBTx_FLASH.ld -specs=nano.specs -specs=nosys.specs \
	-Wl,--gc-sections -Wl,-Map=$(BUILD)/lower_g431.map

HOST_PROTO_OBJS := $(BUILD)/lower_link_protocol.o $(BUILD)/lower_link_crypto.o $(BUILD)/adc_debug_protocol.o
ARM_C_OBJS      := $(patsubst %.c,$(BUILD)/arm_%.o,$(notdir $(PROTO_C_SRCS) $(HAL_SRCS)))
ARM_CPP_OBJS    := $(patsubst %.cpp,$(BUILD)/arm_%.o,$(notdir $(APP_CPP_SRCS) $(PORT_CPP_SRCS)))

.PHONY: test firmware clean

test:
	@mkdir -p $(BUILD)
	$(CC_HOST) -std=c11 -Wall -Wextra -Werror -I$(HOST_DIR) -c $(HOST_DIR)/lower_link_protocol.c -o $(BUILD)/lower_link_protocol.o
	$(CC_HOST) -std=c11 -Wall -Wextra -Werror -I$(HOST_DIR) -c $(HOST_DIR)/lower_link_crypto.c   -o $(BUILD)/lower_link_crypto.o
	$(CC_HOST) -std=c11 -Wall -Wextra -Werror -I$(HOST_DIR) -c $(HOST_DIR)/adc_debug_protocol.c  -o $(BUILD)/adc_debug_protocol.o
	$(CXX_HOST) -std=c++17 -fno-exceptions -fno-rtti -fno-threadsafe-statics -Wall -Wextra -Werror \
		-Iapp -I$(HOST_DIR) tests/test_lower_app.cpp $(APP_CPP_SRCS) $(HOST_PROTO_OBJS) -o $(BUILD)/test_lower_app
	./$(BUILD)/test_lower_app

firmware:
	@mkdir -p $(BUILD)/obj
	@for f in $(PROTO_C_SRCS) $(HAL_SRCS); do \
		$(CC_ARM) $(ARM_CFLAGS) -c "$$f" -o "$(BUILD)/obj/$$(basename "$$f" .c).o" || exit 1; \
	done
	@for f in $(APP_CPP_SRCS) $(PORT_CPP_SRCS); do \
		$(CXX_ARM) $(ARM_CXXFLAGS) -c "$$f" -o "$(BUILD)/obj/$$(basename "$$f" .cpp).o" || exit 1; \
	done
	$(CC_ARM) $(ARM_CFLAGS) -c $(ASM_SRCS) -o $(BUILD)/obj/startup_stm32g431xx.o
	$(CXX_ARM) $(BUILD)/obj/*.o $(ARM_LDFLAGS) -o $(BUILD)/lower_g431.elf
	$(OBJCOPY) -O binary $(BUILD)/lower_g431.elf $(BUILD)/lower_g431.bin
	$(OBJCOPY) -O ihex   $(BUILD)/lower_g431.elf $(BUILD)/lower_g431.hex
	$(SIZE) $(BUILD)/lower_g431.elf

clean:
	rm -rf $(BUILD)

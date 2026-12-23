cmake_minimum_required(VERSION 3.20)
project(grating_lower_g431 C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(HOST_PROTO_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../main")

set(PROTO_C_SRCS
    ${HOST_PROTO_DIR}/lower_link_protocol.c
    ${HOST_PROTO_DIR}/lower_link_crypto.c
    ${HOST_PROTO_DIR}/adc_debug_protocol.c
)

set(APP_CPP_SRCS
    app/lower_board_app.cpp
)

set(PORT_CPP_SRCS
    port/stm32_board_hal.cpp
    port/main.cpp
    port/stm32g4xx_it.cpp
)

option(BUILD_HOST_TESTS "Build PC C++17 OOP unit tests" ON)
option(BUILD_FIRMWARE   "Build STM32G431CBT6 ARM Cortex-M4F firmware" OFF)
set(STM32_LIBS "" CACHE PATH "Root containing cmsis_core, cmsis_device_g4, stm32g4xx_hal_driver")

if(BUILD_HOST_TESTS AND NOT CMAKE_CROSSCOMPILING)
    enable_testing()
    add_executable(test_lower_app tests/test_lower_app.cpp ${APP_CPP_SRCS} ${PROTO_C_SRCS})
    target_include_directories(test_lower_app PRIVATE app ${HOST_PROTO_DIR})
    target_compile_options(test_lower_app PRIVATE
        -Wall -Wextra -Werror
        $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti -fno-threadsafe-statics>
    )
    add_test(NAME lower_board_app_oop_tests COMMAND test_lower_app)
endif()

if(BUILD_FIRMWARE)
    if(NOT STM32_LIBS)
        message(FATAL_ERROR "Set -DSTM32_LIBS=/path/to/stm_libs (cmsis_core, cmsis_device_g4, stm32g4xx_hal_driver)")
    endif()
    set(HAL_DIR    "${STM32_LIBS}/stm32g4xx_hal_driver")
    set(CMSIS_DEV  "${STM32_LIBS}/cmsis_device_g4")
    set(CMSIS_CORE "${STM32_LIBS}/cmsis_core")

    set(HAL_SRCS
        ${HAL_DIR}/Src/stm32g4xx_hal.c
        ${HAL_DIR}/Src/stm32g4xx_hal_adc.c
        ${HAL_DIR}/Src/stm32g4xx_hal_adc_ex.c
        ${HAL_DIR}/Src/stm32g4xx_hal_cortex.c
        ${HAL_DIR}/Src/stm32g4xx_hal_dac.c
        ${HAL_DIR}/Src/stm32g4xx_hal_dac_ex.c
        ${HAL_DIR}/Src/stm32g4xx_hal_dma.c
        ${HAL_DIR}/Src/stm32g4xx_hal_dma_ex.c
        ${HAL_DIR}/Src/stm32g4xx_hal_exti.c
        ${HAL_DIR}/Src/stm32g4xx_hal_flash.c
        ${HAL_DIR}/Src/stm32g4xx_hal_flash_ex.c
        ${HAL_DIR}/Src/stm32g4xx_hal_gpio.c
        ${HAL_DIR}/Src/stm32g4xx_hal_i2c.c
        ${HAL_DIR}/Src/stm32g4xx_hal_i2c_ex.c
        ${HAL_DIR}/Src/stm32g4xx_hal_iwdg.c
        ${HAL_DIR}/Src/stm32g4xx_hal_pwr.c
        ${HAL_DIR}/Src/stm32g4xx_hal_pwr_ex.c
        ${HAL_DIR}/Src/stm32g4xx_hal_rcc.c
        ${HAL_DIR}/Src/stm32g4xx_hal_rcc_ex.c
        ${HAL_DIR}/Src/stm32g4xx_hal_tim.c
        ${HAL_DIR}/Src/stm32g4xx_hal_tim_ex.c
        ${HAL_DIR}/Src/stm32g4xx_hal_uart.c
        ${HAL_DIR}/Src/stm32g4xx_hal_uart_ex.c
        ${CMSIS_DEV}/Source/Templates/system_stm32g4xx.c
    )

    add_executable(lower_g431.elf
        ${PROTO_C_SRCS}
        ${APP_CPP_SRCS}
        ${PORT_CPP_SRCS}
        ${HAL_SRCS}
        ${CMSIS_DEV}/Source/Templates/gcc/startup_stm32g431xx.s
    )
    target_compile_definitions(lower_g431.elf PRIVATE STM32G431xx USE_HAL_DRIVER)
    target_include_directories(lower_g431.elf PRIVATE
        app port ${HOST_PROTO_DIR}
        ${HAL_DIR}/Inc ${CMSIS_DEV}/Include
        ${CMSIS_CORE}/Include ${CMSIS_CORE}/CMSIS/Core/Include
    )
    target_compile_options(lower_g431.elf PRIVATE
        -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
        -Os -ffunction-sections -fdata-sections -Wall -Wextra
        $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti -fno-threadsafe-statics>
    )
    target_link_options(lower_g431.elf PRIVATE
        -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
        -T${CMAKE_CURRENT_SOURCE_DIR}/port/STM32G431CBTx_FLASH.ld
        -specs=nano.specs -specs=nosys.specs -Wl,--gc-sections
        -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/lower_g431.map
    )
endif()

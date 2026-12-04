# Lower board firmware & RTL (I2C slave 0x42)

## Primary: STM32G431CBT6 (`stm32g431/`)

3× DB15 (identical pinout):
- **J1**: 1Vpp analog SIN±/COS± → ADC1/ADC2 dual simultaneous 16× oversampling (50 kHz), Z± → COMP4 + TIM3 filtered capture, RXD/TXD (3.3V) → USART1 (STC32), P/Q limits (open-collector, active high).
- **J2**: TTL/RS422 A±/B±/Z± → AM26LV32 → TIM2 32-bit encoder + PB9 EXTI, RXD/TXD (3.3V) → USART3 (STC32), P/Q limits.
- **J3**: Heydemann-calibrated 1Vpp SIN±/COS± output via DAC1 (PA4/PA5) + ADA4940-2 (5V_A, VOCM 2.5V), Z± 0.6Vpp output, P/Q open-drain forwarding, 5V/500 mA power.
- **Power**: sealed 5V 3000 mAh Li-Po pack (charge while discharging) + 5V rail monitoring on PB1.

### Build & test

```text
# PC unit tests (Heydemann cal, FIFO, encoder, zero/limit forwarding, STC32 host & tunnel, 5V rail)
make -C stm32g431 test

# ARM Cortex-M4F build (needs ST cmsis_core, cmsis_device_g4, stm32g4xx_hal_driver)
make -C stm32g431 firmware STM32_LIBS=/path/to/stm_libs
```

### Files

| Path | Role |
| --- | --- |
| `stm32g431/app/lower_fw.h/.c` | Platform-independent core: register file, FIFO, Heydemann Q14 calibration, STC32 host & tunnel, power rail policy |
| `stm32g431/port/board_pins.h` | LQFP48 pin map (37 GPIOs, zero conflicts) |
| `stm32g431/port/main.c` | STM32G431 HAL peripheral wiring (170 MHz, VREFBUF 2.5V, ADC1/2, DAC1, COMP4+TIM3, TIM2, TIM6, I2C2, USART1/3) |
| `stm32g431/port/stm32g4xx_it.c` | Interrupt handlers |
| `stm32g431/port/STM32G431CBTx_FLASH.ld` | 128 KB Flash / 32 KB RAM linker script |
| `stm32g431/tests/test_lower_fw.c` | Self-checking PC unit tests |

## Alternative: LTC2324-12 + HME-H7P20 FPGA (`fpga/`)

Retained for high-speed 4-channel simultaneous sampling (`cd fpga/sim && ./run_sim.sh`).

## Protocol

Shared header: `main/lower_link_protocol.h` (I2C addr `0x42`, CRC16-CCITT-FALSE, FW_VER `0x21` for STM32G431 v6).

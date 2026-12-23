# Lower board firmware & RTL (I2C slave 0x42)

## Primary: STM32G431CBT6 (`stm32g431/`)

3× DB15 (identical pinout):
- **J1**: 1Vpp analog SIN±/COS± → THS4521 (G=3) → ADC1/ADC2 dual simultaneous 16× oversampling (50 kHz, 14-bit), Z± → AM26LV32E Ch4 → PB0 EXTI0, RXD/TXD (3.3V) → USART1 (STC32), P/Q limits (open-collector, active high).
- **J2**: TTL/RS422 A±/B±/Z± → AM26LV32E → TIM2 32-bit encoder (PA15/PB3) + PB9 EXTI9_5, SW1 DIP4 → PB2 mode detect, RXD/TXD (3.3V) → USART3 (STC32), P/Q limits.
- **J3**: Heydemann-calibrated 1Vpp SIN±/COS± output via DAC1 (PA4/PA5) + R55/R62=100R + THS4521 (5V_A, VOCM 2.5V), Z± via MAX485ESA (PA3), P/Q open-drain forwarding (2N7002DW, PC14/PC15), 5V/500 mA power.
- **Host / Power**: I2C2 slave `0x42` (PA8/PA9 via HY2.0-4P `J_I2C`) + DRDY (PA10); sealed 5V Li-Po / USB-C OR-ing + 5V rail monitoring on PB1 (4× 12-bit injected sum).

### Build & test

```text
# PC unit tests (Heydemann cal, FIFO, encoder, zero/limit forwarding, STC32 host & tunnel, 5V rail)
make -C stm32g431 test

# ARM Cortex-M4F build (needs ST cmsis_core, cmsis_device_g4, stm32g4xx_hal_driver)
make -C stm32g431 firmware STM32_LIBS=/path/to/stm_libs
```

### Files (C++17 Embedded OOP Architecture, Zero-Heap)

| Path | Role |
| --- | --- |
| `stm32g431/app/board_hal.hpp` | Pure virtual `IBoardHal` interface decoupling logic from STM32 HAL |
| `stm32g431/app/heydemann_calibrator.hpp` | `HeydemannCalibrator` class (Q14 5-parameter real-time calibration -> 12-bit DAC) |
| `stm32g431/app/sample_fifo.hpp` | `SampleFifo<T, Capacity>` zero-allocation power-of-two ring buffer |
| `stm32g431/app/power_monitor.hpp` | `PowerMonitor` class (5V rail 14-bit conversion & battery threshold policy) |
| `stm32g431/app/stc_serial_host.hpp` | `StcSerialHost` class (STC32 serial host poller, baud/TX-RX swap, I2C tunnel) |
| `stm32g431/app/lower_board_app.hpp/.cpp` | `LowerBoardApp` top-level controller composing all modules + I2C2 `0x42` register file |
| `stm32g431/port/board_pins.h` | Final 0-DRC LQFP48 pin map (37 GPIOs, zero conflicts) |
| `stm32g431/port/stm32_board_hal.hpp/.cpp` | `Stm32BoardHal` concrete HAL driver (24 MHz HSE->170 MHz + HSI16 fallback, VREFBUF 2.5V, dual ADC1/2 DMA, DAC1, TIM2/TIM6, I2C2, USART1/3, error recovery) |
| `stm32g431/port/main.cpp` | RAII `IrqGuard` + main loop (non-blocking UART TX outside IRQ lock, 4x 12-bit 5V rail sampling) |
| `stm32g431/port/stm32g4xx_it.cpp` | Cortex-M4 fault & peripheral IRQ bridges to `Stm32BoardHal::instance()` |
| `stm32g431/port/STM32G431CBTx_FLASH.ld` | 128 KB Flash / 32 KB RAM linker script |
| `stm32g431/tests/test_lower_app.cpp` | Self-checking C++17 OOP PC unit tests (`MockBoardHal`) |

## Alternative: LTC2324-12 + HME-H7P20 FPGA (`fpga/`)

Retained for high-speed 4-channel simultaneous sampling (`cd fpga/sim && ./run_sim.sh`).

## Protocol

Shared header: `main/lower_link_protocol.h` (I2C addr `0x42`, CRC16-CCITT-FALSE, FW_VER `0x21` for STM32G431 v6).

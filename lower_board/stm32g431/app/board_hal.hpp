#ifndef GRATING_LOWER_BOARD_HAL_HPP
#define GRATING_LOWER_BOARD_HAL_HPP

#include <cstddef>
#include <cstdint>

namespace grating::lower {

/**
 * Pure virtual Hardware Abstraction Layer (HAL) interface for the STM32G431
 * lower board. Decouples all real-time control, calibration, FIFO, and I2C/UART
 * protocol logic from ST HAL drivers so the firmware can be unit-tested on a PC
 * with zero hardware dependencies.
 */
class IBoardHal {
public:
    virtual ~IBoardHal() = default;

    /** Start/stop TIM6 ADC trigger with reload period = (rate_div + 1) us. */
    virtual void setAcquisition(bool run, uint16_t rate_div) = 0;

    /** Drive PA10 open-drain DRDY line (asserted = active low). */
    virtual void setDrdy(bool asserted) = 0;

    /** Simultaneously update DAC1 CH1 (SIN) & CH2 (COS), 12-bit 0..4095. */
    virtual void writeDac(uint16_t dac_sin, uint16_t dac_cos) = 0;

    /** Enable/disable J1/J2/J3 TPS2051B 5V head power switches (bitmask). */
    virtual void setHeadPower(uint8_t mask) = 0;

    /** Drive J3 open-drain P/Q limit forwarding MOSFETs (2N7002DW). */
    virtual void setJ3Limits(bool p_triggered, bool q_triggered) = 0;

    /** Drive J3 differential Z output via MAX485ESA (PA3). */
    virtual void setJ3Zero(bool asserted) = 0;

    /** Apply TIM2 quadrature encoder enable/invert/clear controls. */
    virtual void applyEncoderCtrl(uint8_t enc_ctrl, bool clear_cnt) = 0;

    /** Reconfigure USART1/USART3 baud rate and optional hardware TX/RX swap. */
    virtual void applySerialConfig(uint32_t baudrate, bool swap_txrx) = 0;

    /** Transmit one STC32 frame on J1 (USART1) or J2 (USART3). */
    virtual void uartSend(bool port_j1, const uint8_t *data, size_t len) = 0;

    /**
     * Hardware-accelerated CORDIC phase + modulus evaluation.
     * Inputs: signed 14/16-bit (cos_val, sin_val) quadrature pair.
     * Outputs:
     *   phase_q31     - signed Q1.31 angle in [-pi, +pi) -> [-2^31, +2^31-1]
     *                   (one full 360 deg electrical cycle = 2^32 counts)
     *   radius_counts - Euclidean amplitude sqrt(cos^2 + sin^2) in ADC counts.
     */
    virtual void cordicPhaseModulus(int16_t cos_val, int16_t sin_val,
                                    int32_t &phase_q31, uint16_t &radius_counts) = 0;

    /** Generate a fresh 32-bit per-session salt for encrypted I2C handshake. */
    virtual uint32_t nextSessionSalt() = 0;
};

}  // namespace grating::lower

#endif

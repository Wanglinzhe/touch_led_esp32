/*
 * Object-Oriented STM32G431CBT6 Firmware Entry Point (C++17, zero heap).
 */
#include "lower_board_app.hpp"
#include "stm32_board_hal.hpp"

#if defined(__ARMCC_VERSION)
__asm(".global __use_no_semihosting");
extern "C" {
void _sys_exit(int) {
    grating::lower::Stm32BoardHal::instance().enterSafeFaultState();
}
void _ttywrch(int) {}
}
#endif

namespace {

/** RAII critical section guard masking interrupts for ~2 us state handoffs. */
class IrqGuard {
public:
    IrqGuard() { __disable_irq(); }
    ~IrqGuard() { __enable_irq(); }
    IrqGuard(const IrqGuard &) = delete;
    IrqGuard &operator=(const IrqGuard &) = delete;
};

}  // namespace

int main() {
    using grating::lower::LowerBoardApp;
    using grating::lower::StcSerialHost;
    using grating::lower::Stm32BoardHal;

    Stm32BoardHal &hal = Stm32BoardHal::instance();
    static LowerBoardApp app(hal);

    hal.initCorePeripherals();
    app.init();
    hal.attachAndStartComm(app);

    uint32_t last_tick_ms = hal.nowMs() - 1U;
    uint32_t next_pwr_ms  = 0U;
    uint32_t next_rate_ms = 0U;

    while (true) {
        const uint32_t now = hal.nowMs();
        if (now == last_tick_ms) {
            hal.sleepUntilEvent();
            continue;
        }
        last_tick_ms = now;

        const uint8_t io_now = hal.sampleIoStatus();
        StcSerialHost::TxFrame tx_frame{};
        bool has_tx = false;

        {
            IrqGuard lock;
            app.updateIoStatus(io_now);
            has_tx = app.prepareStcTx(now, tx_frame);
        }

        /* Non-blocking interrupt-driven UART TX outside IrqGuard */
        if (has_tx && (tx_frame.len > 0U)) {
            hal.uartSend(tx_frame.port_j1, tx_frame.data, tx_frame.len);
        }

        /* Refresh TTL pulse density (Hz) & TIM2 count every 50 ms. */
        if (static_cast<int32_t>(now - next_rate_ms) >= 0) {
            next_rate_ms = now + 50U;
            const int32_t j2_cnt = hal.readTtlEncoderCount();
            IrqGuard lock;
            app.updatePeriodicMetrics(now, j2_cnt);
        }

        /* Sample 5V supply rail every 100 ms (4x 12-bit injected sum -> 14-bit). */
        if (static_cast<int32_t>(now - next_pwr_ms) >= 0) {
            int32_t code14 = 0;
            next_pwr_ms = now + 100U;
            if (hal.sample5vRail14Bit(code14)) {
                IrqGuard lock;
                app.updatePowerRailCode14(code14, VREF_MV, RAIL_DIV_RATIO_MILLI);
            }
        }

        hal.pollI2cWatchdog(now);
        hal.feedWatchdog();
    }
}

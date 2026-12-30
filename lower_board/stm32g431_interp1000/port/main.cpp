/*
 * Standalone STM32G431CBT6 1Vpp -> Heydemann Lissajous Correction -> 1000x TTL Interpolator
 * Relocated at 0x08004000 (compatible with existing USB CDC Bootloader at 0x08000000).
 * Output: J3 DB15 differential (PA4/PA5 -> A+-/B+-, PA3 -> Z+-, PC14/15 -> P/Q).
 */
#include <cctype>
#include <cstring>

#include "interp_engine.hpp"
#include "stm32_interp_hal.hpp"
#include "usb_cdc.h"

#if defined(__ARMCC_VERSION)
__asm(".global __use_no_semihosting");
extern "C" {
void _sys_exit(int) {
    grating::interp1000::Stm32InterpHal::instance().enterSafeFaultState();
}
void _ttywrch(int) {}
}
#endif

namespace {

using grating::interp1000::CalMode;
using grating::interp1000::DriveMode;
using grating::interp1000::HeydemannParams;
using grating::interp1000::InterpEngine;
using grating::interp1000::InterpNvRecord;
using grating::interp1000::InterpTelemetry;
using grating::interp1000::OnlineLissajousCalibrator;
using grating::interp1000::OutputMode;
using grating::interp1000::Stm32InterpHal;
using grating::interp1000::ZMode;

class IrqGuard {
public:
    IrqGuard() { __disable_irq(); }
    ~IrqGuard() { __enable_irq(); }
    IrqGuard(const IrqGuard &) = delete;
    IrqGuard &operator=(const IrqGuard &) = delete;
};

bool commitCalUnderIrq(void *, HeydemannParams &p, OnlineLissajousCalibrator &cal) {
    IrqGuard lock;
    cal.commitParams(p);
    return true;
}

/* Lightweight zero-printf formatting helpers */
struct Buf {
    char  *data;
    size_t cap;
    size_t pos = 0U;

    void ch(char c) {
        if (pos < cap) { data[pos++] = c; }
    }
    void str(const char *s) {
        while (*s != '\0') { ch(*s++); }
    }
    void u32(uint32_t v) {
        char tmp[10];
        size_t n = 0U;
        do {
            tmp[n++] = static_cast<char>('0' + (v % 10U));
            v /= 10U;
        } while (v != 0U);
        while (n > 0U) { ch(tmp[--n]); }
    }
    void i32(int32_t v) {
        if (v < 0) {
            ch('-');
            u32(0U - static_cast<uint32_t>(v));
        } else {
            u32(static_cast<uint32_t>(v));
        }
    }
    void i64(int64_t v) {
        uint64_t mag = 0U;
        if (v < 0) {
            ch('-');
            mag = 0ULL - static_cast<uint64_t>(v);
        } else {
            mag = static_cast<uint64_t>(v);
        }
        char tmp[20];
        size_t n = 0U;
        do {
            tmp[n++] = static_cast<char>('0' + (mag % 10ULL));
            mag /= 10ULL;
        } while (mag != 0ULL);
        while (n > 0U) { ch(tmp[--n]); }
    }
    void hex32(uint32_t v) {
        static const char kHex[] = "0123456789ABCDEF";
        str("0x");
        for (int s = 28; s >= 0; s -= 4) {
            ch(kHex[(v >> s) & 0x0FU]);
        }
    }
    void fixed2(int32_t centi) {
        if (centi < 0) {
            ch('-');
            centi = -centi;
        }
        u32(static_cast<uint32_t>(centi) / 100U);
        ch('.');
        const uint32_t frac = static_cast<uint32_t>(centi) % 100U;
        ch(static_cast<char>('0' + (frac / 10U)));
        ch(static_cast<char>('0' + (frac % 10U)));
    }
};

void usbWrite(const char *s, size_t len) {
    if (!usb_cdc_is_configured() || (len == 0U)) {
        return;
    }
    (void)usb_cdc_write(reinterpret_cast<const uint8_t *>(s), static_cast<uint32_t>(len));
}

void usbWriteStr(const char *s) {
    usbWrite(s, std::strlen(s));
}

bool parseU32(const char *s, uint32_t &out) {
    while (*s == ' ') { s++; }
    if (*s == '\0') { return false; }
    uint32_t val = 0U;
    bool any = false;
    while ((*s >= '0') && (*s <= '9')) {
        val = val * 10U + static_cast<uint32_t>(*s - '0');
        s++;
        any = true;
    }
    if (!any) { return false; }
    out = val;
    return true;
}

bool parseI32(const char *s, int32_t &out) {
    while (*s == ' ') { s++; }
    bool neg = false;
    if (*s == '-') { neg = true; s++; }
    else if (*s == '+') { s++; }
    uint32_t mag = 0U;
    if (!parseU32(s, mag)) { return false; }
    out = neg ? -static_cast<int32_t>(mag) : static_cast<int32_t>(mag);
    return true;
}

void toUpperStr(char *s) {
    while (*s != '\0') {
        if ((*s >= 'a') && (*s <= 'z')) {
            *s = static_cast<char>(*s - 'a' + 'A');
        }
        s++;
    }
}

void printHelp() {
    usbWriteStr(
        "\r\n=== STM32G431 1Vpp->1000x TTL Interpolator (J3 Diff Out) ===\r\n"
        "Commands:\r\n"
        "  STAT               Show full status & Lissajous fit\r\n"
        "  STREAM ON [ms]     Start CSV telemetry (default 100ms)\r\n"
        "  STREAM OFF         Stop CSV telemetry\r\n"
        "  CAL AUTO|FREEZE|BYPASS|RESET\r\n"
        "  OUT 1VPP|TTL       J3 output: calibrated 1Vpp analog (def) or 1000x TTL\r\n"
        "  DACAMP <200..2047> 1Vpp DAC half-amp counts (def 1067 = 1.0Vpp hi-Z)\r\n"
        "  DACOFF <-400..400> 1Vpp DAC zero-offset trim counts (def -57)\r\n"
        "  DRIVE DAC|GPIO     TTL mode PA4/PA5 drive (default GPIO+DMA)\r\n"
        "  TMIN <1..200>      Min edge spacing in us (maps to TMIN_NS)\r\n"
        "  TMIN_NS <80..200000> Min edge spacing in ns (def 100; HW floor 82ns)\r\n"
        "  HYST <0..120>      Hysteresis in 1/256 edge (default 64)\r\n"
        "  ZWIDTH <1..4>      Z pulse width in edges (default 1)\r\n"
        "  ZMODE HEAD|CYCLE   Z source: J1 index or 1/cycle (def CYCLE)\r\n"
        "  DIR <0|1>          Direction normal / inverted\r\n"
        "  LOS <100..4000>    LOS min radius in ADC counts\r\n"
        "  LPF <0..6>         Phase-domain EMA shift (0=off, default 1)\r\n"
        "  STILL <0..32>      Standstill lock band in edges (default 0=off)\r\n"
        "  FAST               Ultra-low-latency DMA preset (TMIN_NS=100)\r\n"
        "  SAFE               Unmodified PCB C30/C31 preset (TMIN_NS=4000)\r\n"
        "  ZERO               Zero logical counter & clear overspeed\r\n"
        "  PWR ON|OFF         Toggle J1+J3 5V power (clears OCP)\r\n"
        "  SAVE               Save config+calibration to Flash P61\r\n"
        "  BOOT               Enter USB Bootloader (0x08000000)\r\n"
        "  HELP               Show this message\r\n\r\n");
}

void printStat(const InterpEngine &engine, const Stm32InterpHal &hal) {
    const auto &cfg = engine.config();
    InterpTelemetry t{};
    {
        IrqGuard lock;
        t = engine.telemetry();
    }
    char out[640];
    Buf b{out, sizeof(out)};
    b.str("STAT mode=");
    if (cfg.cal_mode == CalMode::AutoOnline) { b.str("AUTO"); }
    else if (cfg.cal_mode == CalMode::Frozen) { b.str("FREEZE"); }
    else { b.str("BYPASS"); }
    b.str(" drive=");
    b.str((cfg.drive_mode == DriveMode::DacSymmetric) ? "DAC" : "GPIO");
    b.str(" out=");
    if (cfg.out_mode == OutputMode::Analog1Vpp) {
        b.str("1VPP");
    } else {
        b.str((cfg.drive_mode == DriveMode::DacSymmetric) ? "TTL_DAC" : "TTL_DMA");
    }
    b.str(" dac_amp="); b.u32(cfg.dac_amp_counts);
    b.str(" dac_off="); b.i32(cfg.dac_zero_trim);
    b.str(" adc_khz=100");
    b.str(" tmin_ns="); b.u32(cfg.min_edge_ns);
    b.str(" tmin_us="); b.u32(cfg.min_edge_us);
    b.str(" hyst="); b.u32(cfg.hyst_q8);
    b.str(" zwidth="); b.u32(cfg.z_width_edges);
    b.str(" zmode="); b.str((cfg.z_mode == ZMode::PerCycle) ? "CYCLE" : "HEAD");
    b.str(" dir="); b.u32(cfg.invert_dir);
    b.str(" lpf="); b.u32(cfg.lpf_shift);
    b.str(" still="); b.u32(cfg.still_band_edges);
    b.str(" lock="); b.u32(t.still_locked ? 1U : 0U);
    b.str(" pwr="); b.str(hal.isHeadPowerOn() ? "ON" : "OFF");
    b.str(" en_j1="); b.u32(((PIN_PWR_J1_PORT->ODR & PIN_PWR_J1_EN) != 0U) ? 1U : 0U);
    b.str(" en_j3="); b.u32(((PIN_PWR_J3_PORT->ODR & PIN_PWR_J3_EN) != 0U) ? 1U : 0U);
    b.str(" v5_mv="); b.u32(t.v5_mv);
    b.str("\r\n");

    b.str("SIG raw=("); b.i32(t.raw_sin); b.ch(','); b.i32(t.raw_cos);
    b.str(") R="); b.u32(t.raw_radius);
    b.str(" cal=("); b.i32(t.cal_sin); b.ch(','); b.i32(t.cal_cos);
    b.str(") R="); b.u32(t.cal_radius);
    b.str(" ph_deg="); b.fixed2(t.phase_deg_milli / 10);
    b.str("\r\n");

    b.str("CAL valid="); b.u32(t.cal.valid ? 1U : 0U);
    b.str(" fits="); b.u32(t.cal.fit_count);
    b.str(" sectors="); b.hex32(t.sector_mask);
    b.str(" off=("); b.i32(t.cal.offset_sin); b.ch(','); b.i32(t.cal.offset_cos);
    b.str(") gs="); b.i32(t.cal.gain_sin_q14);
    b.str(" gc="); b.i32(t.cal.gain_cos_q14);
    b.str(" pk="); b.i32(t.cal.phase_k_q14);
    b.str(" dphi_deg="); b.fixed2(static_cast<int32_t>(t.cal.phase_err_deg * 100.0f));
    b.str(" rms_pct="); b.fixed2(static_cast<int32_t>(t.cal.fit_rms_pct * 100.0f));
    b.str("\r\n");

    b.str("OUT tgt="); b.i64(t.target_edge_64);
    b.str(" emit="); b.i64(t.emitted_edge_64);
    b.str(" lag="); b.i32(t.backlog);
    b.str(" peak_lag="); b.i32(t.peak_backlog);
    b.str(" vel_e/s="); b.i32(t.vel_edges_s);
    b.str(" Z="); b.u32(t.z_in_count); b.ch('/'); b.u32(t.z_out_count);
    b.str(" flt=[");
    b.str(t.los_fault ? "LOS " : "");
    b.str(t.overspeed_fault ? "OVR " : "");
    b.str(t.pwr_fault ? "OCP " : "");
    b.str("]\r\n");

    b.str("CNT dec="); b.i64(t.decoded_edge_64);
    b.str(" ill="); b.u32(t.illegal_jumps);
    b.str(" j2="); b.i32(t.j2_tim2_count);
    b.str(" j2z="); b.u32(t.j2_z_count);
    b.str("\r\n");

    b.str("USB rst="); b.u32(g_usb_stats.reset_cnt);
    b.str(" err="); b.u32(g_usb_stats.err_cnt);
    b.str(" susp="); b.u32(g_usb_stats.suspend_cnt);
    b.str(" drop="); b.u32(g_usb_stats.tx_drop);
    b.str(" pma="); b.u32(g_usb_stats.pmaovr_cnt);
    b.str(" isr_cyc="); b.u32(hal.isrLastCycles()); b.ch('/'); b.u32(hal.isrMaxCycles());
    b.str("\r\n");

    usbWrite(out, b.pos);
}

void printCsvRow(const InterpEngine &engine, uint32_t now_ms) {
    InterpTelemetry t{};
    {
        IrqGuard lock;
        t = engine.telemetry();
    }
    char out[256];
    Buf b{out, sizeof(out)};
    b.u32(now_ms); b.ch(',');
    b.i32(t.raw_sin); b.ch(',');
    b.i32(t.raw_cos); b.ch(',');
    b.i32(t.cal_sin); b.ch(',');
    b.i32(t.cal_cos); b.ch(',');
    b.u32(t.raw_radius); b.ch(',');
    b.u32(t.cal_radius); b.ch(',');
    b.fixed2(t.phase_deg_milli / 10); b.ch(',');
    b.i64(t.emitted_edge_64); b.ch(',');
    b.i32(t.backlog); b.ch(',');
    b.i32(t.vel_edges_s); b.ch(',');
    b.u32(t.z_out_count); b.ch(',');
    b.u32((t.los_fault ? 1U : 0U) | (t.overspeed_fault ? 2U : 0U) | (t.pwr_fault ? 4U : 0U)); b.ch(',');
    b.i64(t.target_edge_64); b.ch(',');
    b.i64(t.decoded_edge_64); b.ch(',');
    b.u32(t.illegal_jumps); b.ch(',');
    b.i32(t.j2_tim2_count); b.ch(',');
    b.u32(t.j2_z_count); b.ch(',');
    b.u32(t.cal.valid ? 1U : 0U); b.ch(',');
    b.u32(t.still_locked ? 1U : 0U); b.ch(',');
    b.u32(t.v5_mv);
    b.str("\r\n");
    usbWrite(out, b.pos);
}

void handleCommand(char *line, InterpEngine &engine, Stm32InterpHal &hal,
                   bool &stream_en, uint32_t &stream_period_ms, bool &ocp_latched) {
    /* Trim leading/trailing spaces */
    while ((*line == ' ') || (*line == '\t')) { line++; }
    size_t len = std::strlen(line);
    while ((len > 0U) && ((line[len - 1U] == ' ') || (line[len - 1U] == '\t'))) {
        line[--len] = '\0';
    }
    if (len == 0U) { return; }
    toUpperStr(line);

    uint32_t val = 0U;
    if ((std::strcmp(line, "HELP") == 0) || (std::strcmp(line, "?") == 0)) {
        printHelp();
    } else if (std::strcmp(line, "STAT") == 0) {
        printStat(engine, hal);
    } else if (std::strncmp(line, "STREAM ON", 9U) == 0) {
        stream_en = true;
        if (parseU32(line + 9, val) && (val >= 5U) && (val <= 5000U)) {
            stream_period_ms = val;
        }
        usbWriteStr("ms,rs,rc,cs,cc,rr,cr,ph_deg,emit,lag,vel,z_out,flt,tgt,dec,ill,j2,j2z,cal_ok,lock,v5_mv\r\n");
    } else if (std::strcmp(line, "STREAM OFF") == 0) {
        stream_en = false;
        usbWriteStr("OK STREAM OFF\r\n");
    } else if (std::strcmp(line, "CAL AUTO") == 0) {
        engine.setCalMode(CalMode::AutoOnline);
        usbWriteStr("OK CAL AUTO\r\n");
    } else if (std::strcmp(line, "CAL FREEZE") == 0) {
        engine.setCalMode(CalMode::Frozen);
        usbWriteStr("OK CAL FREEZE\r\n");
    } else if (std::strcmp(line, "CAL BYPASS") == 0) {
        engine.setCalMode(CalMode::Bypass);
        usbWriteStr("OK CAL BYPASS\r\n");
    } else if (std::strcmp(line, "CAL RESET") == 0) {
        IrqGuard lock;
        engine.resetCalibration();
        usbWriteStr("OK CAL RESET\r\n");
    } else if (std::strcmp(line, "OUT 1VPP") == 0) {
        engine.setOutputMode(OutputMode::Analog1Vpp);
        hal.setOutputMode(OutputMode::Analog1Vpp);
        usbWriteStr("OK OUT 1VPP\r\n");
    } else if (std::strcmp(line, "OUT TTL") == 0) {
        engine.setOutputMode(OutputMode::Ttl1000x);
        hal.setOutputMode(OutputMode::Ttl1000x);
        usbWriteStr("OK OUT TTL\r\n");
    } else if ((std::strncmp(line, "DACAMP ", 7U) == 0) && parseU32(line + 7, val)) {
        engine.setDacAmpCounts(static_cast<uint16_t>(val));
        usbWriteStr("OK DACAMP\r\n");
    } else if (std::strncmp(line, "DACOFF ", 7U) == 0) {
        int32_t sv = 0;
        if (parseI32(line + 7, sv)) {
            engine.setDacZeroTrim(static_cast<int16_t>(sv));
            usbWriteStr("OK DACOFF\r\n");
        } else {
            usbWriteStr("ERR DACOFF RANGE -400..400\r\n");
        }
    } else if (std::strcmp(line, "DRIVE DAC") == 0) {
        engine.setDriveMode(DriveMode::DacSymmetric);
        hal.setDriveMode(DriveMode::DacSymmetric);
        usbWriteStr("OK DRIVE DAC\r\n");
    } else if (std::strcmp(line, "DRIVE GPIO") == 0) {
        engine.setDriveMode(DriveMode::GpioPushPull);
        hal.setDriveMode(DriveMode::GpioPushPull);
        usbWriteStr("OK DRIVE GPIO\r\n");
    } else if ((std::strncmp(line, "TMIN_NS ", 8U) == 0) && parseU32(line + 8, val)) {
        engine.setMinEdgeNs(val);
        hal.setMinEdgeNs(engine.config().min_edge_ns);
        usbWriteStr("OK TMIN_NS\r\n");
    } else if ((std::strncmp(line, "TMIN ", 5U) == 0) && parseU32(line + 5, val)) {
        engine.setMinEdgeUs(static_cast<uint16_t>(val));
        hal.setMinEdgeNs(engine.config().min_edge_ns);
        usbWriteStr("OK TMIN\r\n");
    } else if ((std::strncmp(line, "HYST ", 5U) == 0) && parseU32(line + 5, val)) {
        engine.setHystQ8(static_cast<uint16_t>(val));
        usbWriteStr("OK HYST\r\n");
    } else if ((std::strncmp(line, "ZWIDTH ", 7U) == 0) && parseU32(line + 7, val)) {
        engine.setZWidthEdges(static_cast<uint8_t>(val));
        usbWriteStr("OK ZWIDTH\r\n");
    } else if (std::strcmp(line, "ZMODE HEAD") == 0) {
        engine.setZMode(ZMode::HeadIndex);
        usbWriteStr("OK ZMODE HEAD\r\n");
    } else if (std::strcmp(line, "ZMODE CYCLE") == 0) {
        engine.setZMode(ZMode::PerCycle);
        usbWriteStr("OK ZMODE CYCLE\r\n");
    } else if ((std::strncmp(line, "DIR ", 4U) == 0) && parseU32(line + 4, val)) {
        engine.setInvertDir(val != 0U);
        usbWriteStr("OK DIR\r\n");
    } else if ((std::strncmp(line, "LOS ", 4U) == 0) && parseU32(line + 4, val)) {
        if ((val >= 100U) && (val <= 4000U)) {
            engine.setLosMinRadius(static_cast<uint16_t>(val));
            usbWriteStr("OK LOS\r\n");
        } else {
            usbWriteStr("ERR LOS RANGE 100..4000\r\n");
        }
    } else if ((std::strncmp(line, "LPF ", 4U) == 0) && parseU32(line + 4, val)) {
        engine.setLpfShift(static_cast<uint8_t>(val));
        usbWriteStr("OK LPF\r\n");
    } else if ((std::strncmp(line, "STILL ", 6U) == 0) && parseU32(line + 6, val)) {
        engine.setStillBandEdges(static_cast<uint8_t>(val));
        usbWriteStr("OK STILL\r\n");
    } else if (std::strcmp(line, "FAST") == 0) {
        engine.setMinEdgeNs(100U);
        hal.setMinEdgeNs(100U);
        engine.setLpfShift(1U);
        engine.setStillBandEdges(0U);
        engine.setHystQ8(64U);
        usbWriteStr("OK FAST (TMIN_NS=100 LPF=1 STILL=0 HYST=64)\r\n");
    } else if (std::strcmp(line, "SAFE") == 0) {
        engine.setMinEdgeNs(4000U);
        hal.setMinEdgeNs(4000U);
        engine.setLpfShift(1U);
        engine.setStillBandEdges(0U);
        engine.setHystQ8(64U);
        usbWriteStr("OK SAFE (TMIN_NS=4000 LPF=1 STILL=0 HYST=64)\r\n");
    } else if (std::strcmp(line, "ZERO") == 0) {
        IrqGuard lock;
        hal.reapDmaOutput();
        engine.zeroPosition();
        hal.zeroJ2Counters();
        hal.resetIsrCycleStats();
        usbWriteStr("OK ZERO\r\n");
    } else if (std::strcmp(line, "PWR ON") == 0) {
        ocp_latched = false;
        hal.setHeadPower(true);
        usbWriteStr("OK PWR ON\r\n");
    } else if (std::strcmp(line, "PWR OFF") == 0) {
        hal.setHeadPower(false);
        usbWriteStr("OK PWR OFF\r\n");
    } else if (std::strcmp(line, "SAVE") == 0) {
        InterpNvRecord rec{};
        engine.exportNvRecord(rec);
        const bool ok = hal.saveNvRecord(rec);
        usbWriteStr(ok ? "OK SAVE P61\r\n" : "ERR SAVE\r\n");
    } else if (std::strcmp(line, "BOOT") == 0) {
        usbWriteStr("OK REBOOT TO BOOTLOADER\r\n");
        hal.rebootToBootloader();
    } else {
        usbWriteStr("ERR UNKNOWN CMD (try HELP)\r\n");
    }
}

}  // namespace

int main() {
    /* Relocated vector table for existing USB Bootloader at 0x08000000 */
    SCB->VTOR = grating::interp1000::kAppBase;
    __DSB();
    __ISB();
    __enable_irq();

    static InterpEngine engine;
    Stm32InterpHal &hal = Stm32InterpHal::instance();

    hal.init(engine);

    /* Load persisted config & calibration from Flash Page 61 if valid */
    InterpNvRecord nv{};
    if (hal.loadNvRecord(nv)) {
        engine.applyNvRecord(nv);
        hal.setDriveMode(engine.config().drive_mode);
        hal.setMinEdgeNs(engine.config().min_edge_ns);
        hal.setOutputMode(engine.config().out_mode);
    }

    /* Power on J1 (1Vpp input) and J3 (TTL diff output); J2 stays OFF */
    hal.setHeadPower(true);
    HAL_Delay(25U);
    hal.feedWatchdog();
    hal.startOutputTimer(true);
    hal.startAdc(true);

    char cmd_buf[96]{};
    size_t cmd_len = 0U;
    bool stream_en = false;
    uint32_t stream_period_ms = 100U;
    uint32_t next_stream_ms = 0U;
    uint32_t next_io_ms = 0U;
    uint32_t next_pwr_ms = 0U;
    uint16_t v5_mv = 0U;
    bool ocp_latched = false;
    uint32_t prev_dtr = 0U;

    while (true) {
        hal.pollUsb();

        /* Stop periodic telemetry stream when host closes COM port (DTR 1 -> 0).
         * Do NOT gate usbWrite on dtr so WinSerial / bootloader tools keep working. */
        const uint32_t cur_dtr = g_usb_stats.dtr;
        if ((prev_dtr != 0U) && (cur_dtr == 0U)) {
            stream_en = false;
        }
        prev_dtr = cur_dtr;

        /* Process USB CDC CLI lines */
        uint8_t rx[32];
        const uint32_t n = usb_cdc_rx_available();
        if (n > 0U) {
            const uint32_t got = usb_cdc_read(rx, (n < sizeof(rx)) ? n : sizeof(rx));
            for (uint32_t i = 0U; i < got; ++i) {
                const char c = static_cast<char>(rx[i]);
                if ((c == '\r') || (c == '\n')) {
                    if (cmd_len > 0U) {
                        cmd_buf[cmd_len] = '\0';
                        handleCommand(cmd_buf, engine, hal, stream_en, stream_period_ms, ocp_latched);
                        cmd_len = 0U;
                    }
                } else if ((c == '\b') || (c == 0x7F)) {
                    if (cmd_len > 0U) { cmd_len--; }
                } else if (cmd_len < (sizeof(cmd_buf) - 1U)) {
                    cmd_buf[cmd_len++] = c;
                }
            }
        }

        const uint32_t now = hal.nowMs();

        /* Run non-blocking 5-parameter Heydemann ellipse fit & velocity update */
        (void)engine.serviceMainLoop(now, &commitCalUnderIrq, nullptr);

        /* Forward J1 P/Q limits to J3 every 1 ms */
        if (static_cast<int32_t>(now - next_io_ms) >= 0) {
            next_io_ms = now + 1U;
            const bool p = hal.readJ1P();
            const bool q = hal.readJ1Q();
            hal.setJ3Limits(p, q);
            if (hal.isOcpFault() && hal.isHeadPowerOn()) {
                ocp_latched = true;
                hal.setHeadPower(false);
            }
            engine.setJ2LoopbackStatus(hal.readJ2Tim2Count(), hal.readJ2ZCount());
            engine.setBoardStatus(v5_mv, ocp_latched, p, q);
        }

        /* Sample 5V rail every 100 ms */
        if (static_cast<int32_t>(now - next_pwr_ms) >= 0) {
            next_pwr_ms = now + 100U;
            uint16_t mv = 0U;
            if (hal.sample5vRailMv(mv)) {
                v5_mv = mv;
            }
        }

        /* Periodic CSV telemetry stream (when enabled via STREAM ON) */
        if (stream_en && usb_cdc_is_configured() &&
            (static_cast<int32_t>(now - next_stream_ms) >= 0)) {
            next_stream_ms = now + stream_period_ms;
            printCsvRow(engine, now);
        }

        hal.feedWatchdog();
    }
}

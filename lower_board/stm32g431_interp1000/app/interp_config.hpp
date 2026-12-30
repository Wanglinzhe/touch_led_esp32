#ifndef INTERP_CONFIG_HPP
#define INTERP_CONFIG_HPP

#include <cstddef>
#include <cstdint>

namespace grating::interp1000 {

/* Interpolation geometry: 1000 full A/B cycles per 1Vpp electrical period = 4000 quadrature edges.
 * On a 20 um pitch scale: 20 um / 4000 = 5 nm per quadrature edge.
 *
 * Standard 1.000 Vpp differential target radius on PCB (VREF=2500 mV, 100 kSPS 1-rank dual
 * hardware differential ADC with 4x HW oversampling -> 0..16380, midpoint 8192, THS4521 AFE G=3.0x):
 *   +/-0.500 V peak at J1 -> +/-1.500 V diff at ADC -> (1500 / 2500) * 8192 = 4915 (~4914) counts. */
constexpr uint32_t kInterpCycles         = 1000U;
constexpr uint32_t kEdgesPerCycle        = 4000U;
constexpr int32_t  kStd1VppRadiusCounts  = 4914;
constexpr int32_t  kTargetRadius         = kStd1VppRadiusCounts;

/* STM32G431 Flash layout (compatible with existing USB CDC Bootloader at 0x08000000) */
constexpr uint32_t kAppBase           = 0x08004000U;
constexpr uint32_t kAppMaxSize        = 0x0001A800U;  /* 106 KB: Pages 8..60 */
constexpr uint32_t kNvFlashBase       = 0x0801E800U;  /* 2 KB: Page 61 */
constexpr uint32_t kNvFlashPage       = 61U;
constexpr uint32_t kFlashPageSize     = 0x00000800U;  /* 2 KB */
constexpr uint32_t kBkpBootMagic      = 0xB007C0DEU;

constexpr uint32_t kNvMagic           = 0x4B53314BU;  /* "KS1K" */
constexpr uint16_t kNvVersion         = 3U;

/* J3 calibrated 1.000 Vpp analog DAC output (R55/R62=100R, C30/C31=10nF -> -3dB = 167 kHz).
 * Open-circuit / oscilloscope high-Z full-scale (0..4095) = 1.918 Vpp with -57 count zero offset.
 *   +/-1067 counts around 1991 (~0.56..1.87 V) -> exact 1.000 Vpp into oscilloscope high-Z.
 *   (Use DACAMP 2047 when driving a 120 Ohm terminated differential receiver.) */
constexpr uint16_t kDacMidCode        = 2048U;
constexpr uint16_t kDac1VppAmpDefault = 1067U;
constexpr uint16_t kDac1VppAmpMin     = 200U;
constexpr uint16_t kDac1VppAmpMax     = 2047U;
constexpr int16_t  kDacTrimDefault    = -57;
constexpr int16_t  kDacTrimMin        = -400;
constexpr int16_t  kDacTrimMax        = 400;

/* J3 DAC symmetric levels (PA4/PA5 -> R55/R62 -> THS4521 U4/U5 with VOCM_1V25=1.25V)
 * Kept inside STM32G4 DAC output-buffer linear range [0.20 V, 2.30 V] to avoid
 * bottom-rail NMOS pull-down saturation. With -57 board trim:
 *   low_raw  = 360  -> trimmed 303  (~0.19 V)
 *   high_raw = 3740 -> trimmed 3683 (~2.25 V) */
constexpr uint16_t kDacLowCode        = 360U;
constexpr uint16_t kDacHighCode       = 3740U;

/* Default runtime tuning limits (ultra-low-latency DMA burst profile) */
constexpr uint32_t kMinEdgeNsDefault  = 100U;     /* 10.0 MEdges/s (2.50 MHz A/B) */
constexpr uint32_t kMinEdgeNsMin      = 80U;      /* 12.5 MEdges/s req; HW clamps 14 ticks @ 170 MHz = 82.35 ns (12.14 MEdges/s) */
constexpr uint32_t kMinEdgeNsMax      = 200000U;  /* 200 us (5 kEdges/s) */

constexpr uint16_t kMinEdgeUsDefault  = 1U;    /* Display/legacy mirror (100 ns rounds to 1 us min) */
constexpr uint16_t kMinEdgeUsMin      = 1U;    /* 1.0 MEdges/s (5.0 mm/s), for C30/C31 removed */
constexpr uint16_t kMinEdgeUsMax      = 200U;

constexpr uint16_t kHystQ8Default     = 64U;   /* 64/256 = 0.250 edge (1.25 nm) hysteresis */
constexpr uint16_t kHystQ8Max         = 120U;  /* <= 0.469 edge */

constexpr uint8_t  kZWidthDefault     = 1U;
constexpr uint8_t  kZWidthMin         = 1U;
constexpr uint8_t  kZWidthMax         = 4U;

constexpr uint16_t kLosMinRadiusDef   = 400U;  /* ~40 mVpp input-referred LOS threshold */
constexpr uint16_t kCalCollectMinRad  = 300U;

constexpr uint8_t  kLpfShiftDefault   = 1U;    /* EMA alpha = 1/2 (ultra-low latency @ 200 kHz) */
constexpr uint8_t  kLpfShiftMax       = 6U;    /* 0 = bypass, 6 = alpha 1/64 */

constexpr uint8_t  kStillBandDefault  = 0U;    /* 0 = disabled (zero breakout deadband by default) */
constexpr uint8_t  kStillBandMax      = 32U;   /* 0 = disabled */

/* IEEE 802.3 CRC32 (portable, zero-table-RAM bit-by-bit) */
inline uint32_t calcCrc32(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (uint8_t b = 0U; b < 8U; ++b) {
            const uint32_t mask = 0U - (crc & 1U);
            crc = (crc >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

enum class OutputMode : uint8_t {
    Ttl1000x   = 0U,  /* J3 outputs 1000x interpolated quadrature A/B/Z */
    Analog1Vpp = 1U   /* J3 outputs Heydemann+AGC calibrated 1.000 Vpp SIN/COS via DAC1 */
};

enum class DriveMode : uint8_t {
    DacSymmetric = 0U,
    GpioPushPull = 1U
};

enum class CalMode : uint8_t {
    AutoOnline = 0U,
    Frozen     = 1U,
    Bypass     = 2U
};

enum class ZMode : uint8_t {
    HeadIndex = 0U,  /* Forward physical J1 Z+- index mark */
    PerCycle  = 1U   /* Emit 1 phase-locked Z pulse per 1Vpp electrical cycle (4000 edges) */
};

struct RuntimeConfig {
    OutputMode out_mode         = OutputMode::Analog1Vpp;
    DriveMode  drive_mode       = DriveMode::GpioPushPull;
    CalMode    cal_mode         = CalMode::AutoOnline;
    uint16_t   min_edge_us      = kMinEdgeUsDefault;
    uint32_t   min_edge_ns      = kMinEdgeNsDefault;
    uint16_t   hyst_q8          = kHystQ8Default;
    uint8_t    z_width_edges    = kZWidthDefault;
    uint8_t    invert_dir       = 0U;
    uint16_t   los_min_radius   = kLosMinRadiusDef;
    uint8_t    lpf_shift        = kLpfShiftDefault;
    uint8_t    still_band_edges = kStillBandDefault;
    ZMode      z_mode           = ZMode::PerCycle;
    uint16_t   dac_amp_counts   = kDac1VppAmpDefault;
    int16_t    dac_zero_trim    = kDacTrimDefault;
};

struct HeydemannParams {
    int16_t  offset_sin    = 0;
    int16_t  offset_cos    = 0;
    int32_t  gain_sin_q14  = 16384;
    int32_t  gain_cos_q14  = 16384;
    int32_t  phase_k_q14   = 0;
    float    amp_sin       = 0.0f;
    float    amp_cos       = 0.0f;
    float    phase_err_deg = 0.0f;
    float    fit_rms_pct   = 0.0f;
    bool     valid         = false;
    uint32_t fit_count     = 0U;
};

/* 64-byte NV record (multiple of 8 bytes for STM32G4 double-word Flash programming) */
struct alignas(8) InterpNvRecord {
    uint32_t magic;            /* 0..3   */
    uint16_t version;          /* 4..5   */
    uint8_t  drive_mode;       /* 6      */
    uint8_t  cal_mode;         /* 7      */
    uint16_t min_edge_us;      /* 8..9   */
    uint16_t hyst_q8;          /* 10..11 */
    uint8_t  z_width_edges;    /* 12     */
    uint8_t  invert_dir;       /* 13     */
    uint16_t los_min_radius;   /* 14..15 */
    int16_t  offset_sin;       /* 16..17 */
    int16_t  offset_cos;       /* 18..19 */
    int32_t  gain_sin_q14;     /* 20..23 */
    int32_t  gain_cos_q14;     /* 24..27 */
    int32_t  phase_k_q14;      /* 28..31 */
    uint8_t  cal_valid;        /* 32     */
    uint8_t  lpf_shift;        /* 33     */
    uint8_t  still_band_edges; /* 34     */
    uint8_t  z_mode;           /* 35     */
    uint32_t min_edge_ns;      /* 36..39 */
    uint8_t  out_mode;         /* 40     */
    uint8_t  nv_pad;           /* 41     */
    uint16_t dac_amp_counts;   /* 42..43 */
    int16_t  dac_zero_trim;    /* 44..45 */
    uint8_t  reserved[14];     /* 46..59 */
    uint32_t crc32;            /* 60..63 */

    void updateCrc() {
        crc32 = calcCrc32(reinterpret_cast<const uint8_t *>(this),
                          offsetof(InterpNvRecord, crc32));
    }

    bool isValid() const {
        if ((magic != kNvMagic) || (version != kNvVersion)) {
            return false;
        }
        const uint32_t expected = calcCrc32(reinterpret_cast<const uint8_t *>(this),
                                            offsetof(InterpNvRecord, crc32));
        if (crc32 != expected) {
            return false;
        }
        if ((drive_mode > static_cast<uint8_t>(DriveMode::GpioPushPull)) ||
            (cal_mode > static_cast<uint8_t>(CalMode::Bypass)) ||
            (min_edge_ns < kMinEdgeNsMin) || (min_edge_ns > kMinEdgeNsMax) ||
            (hyst_q8 > kHystQ8Max) ||
            (z_width_edges < kZWidthMin) || (z_width_edges > kZWidthMax) ||
            (invert_dir > 1U) || (lpf_shift > kLpfShiftMax) ||
            (still_band_edges > kStillBandMax) ||
            (z_mode > static_cast<uint8_t>(ZMode::PerCycle)) ||
            (out_mode > static_cast<uint8_t>(OutputMode::Analog1Vpp)) ||
            (dac_amp_counts < kDac1VppAmpMin) || (dac_amp_counts > kDac1VppAmpMax) ||
            (dac_zero_trim < kDacTrimMin) || (dac_zero_trim > kDacTrimMax)) {
            return false;
        }
        return true;
    }
};

static_assert(sizeof(InterpNvRecord) == 64U, "InterpNvRecord must be 64 bytes");
static_assert((sizeof(InterpNvRecord) % 8U) == 0U, "InterpNvRecord must be 8-byte aligned");

struct InterpTelemetry {
    int16_t         raw_sin         = 0;
    int16_t         raw_cos         = 0;
    int16_t         cal_sin         = 0;
    int16_t         cal_cos         = 0;
    uint16_t        raw_radius      = 0U;
    uint16_t        cal_radius      = 0U;
    int32_t         phase_deg_milli = 0;   /* -180000 .. +180000 (mdeg) */
    int64_t         target_edge_64  = 0;
    int64_t         emitted_edge_64 = 0;
    int64_t         decoded_edge_64 = 0;
    uint32_t        illegal_jumps   = 0U;
    int32_t         j2_tim2_count   = 0;
    uint32_t        j2_z_count      = 0U;
    int32_t         backlog         = 0;
    int32_t         peak_backlog    = 0;
    int32_t         vel_edges_s     = 0;
    uint32_t        z_in_count      = 0U;
    uint32_t        z_out_count     = 0U;
    uint32_t        sector_mask     = 0U;
    uint32_t        adc_sample_cnt  = 0U;
    uint16_t        v5_mv           = 0U;
    bool            los_fault       = false;
    bool            overspeed_fault = false;
    bool            pwr_fault       = false;
    bool            still_locked    = false;
    bool            j1_p            = false;
    bool            j1_q            = false;
    HeydemannParams cal{};
};

}  // namespace grating::interp1000

#endif  // INTERP_CONFIG_HPP

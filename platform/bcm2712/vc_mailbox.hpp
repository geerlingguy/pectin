#pragma once
/* BCM2712 VideoCore Property Mailbox driver (clocks, thermal, board info). */

#include <stdint.h>

#include "hdr.hpp"
#include "overscan.hpp"

namespace pectin::mbox {

/* Clock IDs defined by Raspberry Pi firmware Property Mailbox protocol */
inline constexpr uint32_t kClkArm      = 3u;
inline constexpr uint32_t kClkCore     = 4u;
inline constexpr uint32_t kClkV3d      = 5u;
inline constexpr uint32_t kClkEmmc2    = 12u;
inline constexpr uint32_t kClkM2mc     = 13u; /* HDMI HSM clock */
inline constexpr uint32_t kClkPixelBvb = 14u; /* HDMI Pixel BVB clock */
inline constexpr uint32_t kClkDisp     = 16u; /* HVS DISP clock */

struct Telemetry {
    uint32_t board_rev;
    uint32_t arm_cur_hz;
    uint32_t arm_meas_hz;
    uint32_t arm_max_hz;
    uint32_t v3d_cur_hz;
    uint32_t v3d_meas_hz;
    uint32_t v3d_max_hz;
    uint32_t temp_millic;
    uint32_t throttled;
};

struct FramebufferInfo {
    uint64_t phys_addr;
    uint32_t size;
    uint32_t width;
    uint32_t height;
    uint32_t virtual_height;
    uint32_t pitch;
    uint32_t depth;
};

inline constexpr uint32_t kEdidMaxTimings = 32u;
inline constexpr uint8_t kEdidFlagPreferred = 1u << 0;
inline constexpr uint8_t kEdidFlagHasDtd    = 1u << 1;
inline constexpr uint8_t kEdidFlagHPos      = 1u << 2;
inline constexpr uint8_t kEdidFlagVPos      = 1u << 3;

struct EdidTiming {
    uint16_t width;
    uint16_t height;
    uint32_t refresh_mhz;
    uint16_t h_blank;
    uint16_t h_fp;
    uint16_t h_sw;
    uint16_t v_blank;
    uint16_t v_fp;
    uint16_t v_sw;
    uint32_t pclk_hz;
    uint8_t flags;
    uint8_t vic;
    bool preferred;
    uint8_t hdr_peak;             /* shown as HDR10 with this peak brightness (EDID code), 0: SDR */

    // Clock of the cable, in characters per second. Ten bits per color need a quarter more.
    constexpr uint32_t link_hz() const noexcept { return hdr_peak ? pclk_hz + pclk_hz / 4u : pclk_hz; }
};

struct EdidMode {
    bool valid;
    char manufacturer[4];
    char monitor_name[14];
    char serial_text[14];
    uint8_t blocks;               /* in full_edid(), zero if it holds nothing for this display */
    uint8_t features;             /* byte 24: power states and default color space */
    uint16_t native_w, native_h;  /* the panel, also when no mode of that size can be shown */
    uint16_t product_id;
    uint32_t serial_number;
    uint8_t week_of_manufacture;
    uint16_t year_of_manufacture;
    uint32_t width;
    uint32_t height;
    uint32_t refresh_mhz;
    uint32_t width_cm;
    uint32_t height_cm;
    bool interlaced;
    uint8_t min_vrefresh;
    uint8_t max_vrefresh;
    uint16_t max_hfreq_khz;
    uint16_t max_pclk_mhz;
    uint16_t max_tmds_mhz;
    bool is_hdmi;
    bool scdc_supported;
    display::overscan::Sink scan;
    display::hdr::Sink hdr;
    /* 16.16 fixed-point CIE 1931 chromaticity coordinates (0..65535) */
    uint32_t red_x, red_y;
    uint32_t green_x, green_y;
    uint32_t blue_x, blue_y;
    uint32_t white_x, white_y;
    uint32_t timing_count;
    EdidTiming timings[kEdidMaxTimings];
};

/* Prepare the property channel without configuring clocks or starting the thermal limit. */
bool prepare() noexcept;
bool init() noexcept;
bool is_ready() noexcept;
// Switches the HEVC and ISP clocks on, once per start, after the caller has
// validated the device tree. Then the decoder's version and registers are valid.
[[nodiscard]] bool hevc_clocks_hold(uint32_t &version,volatile uint32_t *&mapping) noexcept;
bool hevc_clocks_live() noexcept;
bool hevc_clocks_owned() noexcept;  // the same without the momentary thermal limit
bool get_physical_wh(uint32_t *out_w, uint32_t *out_h) noexcept;
bool alloc_framebuffer(uint32_t width, uint32_t height, uint32_t depth, FramebufferInfo &out,
                       bool double_buffer = true) noexcept;
bool set_virtual_offset(uint32_t x, uint32_t y) noexcept;
bool wait_vsync() noexcept;
bool blank_screen(bool blank) noexcept;
bool blank_screen_on_display(uint32_t index, bool blank) noexcept;
uint32_t get_num_displays() noexcept;
struct DisplaySettings {
    uint32_t width, height, depth, pitch, virtual_width, virtual_height;
};
bool query_display_count(uint32_t &count) noexcept;
bool get_display_id(uint32_t index, uint32_t &id) noexcept;
bool get_display_settings(uint32_t index, DisplaySettings &settings) noexcept;
bool set_display_num(uint32_t display_id) noexcept;
bool get_edid_block(uint32_t block_num, uint8_t out_block[128]) noexcept;
bool read_ddc_edid(uint8_t out_edid[256], uint32_t *out_len, uint32_t *out_port = nullptr,
                   uint32_t *out_attempts = nullptr) noexcept;
bool read_ddc_edid_on_port(uint32_t port, uint8_t out_edid[256], uint32_t *out_len,
                           uint32_t *out_attempts = nullptr) noexcept;
/* Write one HDMI 2.0 SCDC register (7-bit I2C slave 0x54) on HDMI port 0/1 DDC bus. */
bool scdc_write(uint32_t port, uint8_t reg, uint8_t val) noexcept;
/* Synthesize a VESA CVT Reduced Blanking timing for (w, h, hz). */
void compute_cvt_rb_timing(uint32_t w, uint32_t h, uint32_t hz, EdidTiming &out) noexcept;

/* One 32-byte DDC read of EDID offset 0 on HDMI port 0/1 (monitor presence probe, no retries).
 * kEdid: the EDID block-0 header answered; kNoAnswer: NAK/timeout (out_st = BSC IIC_EN status). */
enum class DdcProbe : uint8_t { kNoAnswer, kEdid, kNotEdid, kUnavailable };
DdcProbe probe_ddc(uint32_t port, uint8_t out_head[32], uint32_t *out_st = nullptr) noexcept;

/* Words the firmware returned for the last alloc_framebuffer() property message. */
struct FbAllocDiag {
    uint32_t req_w, req_h, double_buffer, call_ok;
    uint32_t msg_code;                 /* 0x80000000 = processed */
    uint32_t phys_rc, phys_w, phys_h;  /* set physical WH tag: response code, width, height */
    uint32_t alloc_rc, alloc_base, alloc_size, pitch;
};
const FbAllocDiag &last_fb_alloc_diag() noexcept;
bool parse_edid_preferred_mode(const uint8_t edid[128], EdidMode &out) noexcept;
/* With a DDC port, blocks after the first two are read from the display as well. */
inline constexpr uint32_t kNoDdcPort = ~0u;
bool parse_edid_full(const uint8_t *edid, uint32_t edid_len, EdidMode &out,
                     uint32_t ddc_port = kNoDdcPort) noexcept;
/* The whole record of a display with more than two blocks, as last read on this port. */
const uint8_t *full_edid(uint32_t port) noexcept;

// Switches on a device by its number in the firmware's list.
[[nodiscard]] bool power_on(uint32_t device) noexcept;
bool set_clock_state(uint32_t clk_id, uint32_t state) noexcept;
bool set_clock_rate(uint32_t clk_id, uint32_t rate_hz, uint32_t skip_turbo,
                    uint32_t *actual_hz = nullptr) noexcept;
bool get_clock_rate(uint32_t clk_id, uint32_t *out_hz) noexcept;
bool get_max_clock_rate(uint32_t clk_id, uint32_t *out_hz) noexcept;
bool get_clock_measured(uint32_t clk_id, uint32_t *out_hz) noexcept;
bool get_temperature(uint32_t *out_millic) noexcept;
uint32_t heat_level() noexcept; // clock_policy::Heat, updated every 5 seconds
bool get_rtc_reg(uint32_t reg_id, uint32_t *out_val) noexcept;
bool set_rtc_reg(uint32_t reg_id, uint32_t val) noexcept;
bool get_board_mac(uint8_t out_mac[6]) noexcept;
bool get_board_mac(uint8_t out_mac[6], uint32_t *tag_response) noexcept;
bool get_board_rev(uint32_t *out_rev) noexcept;
bool get_board_serial(uint64_t *out_serial) noexcept;
/* Read-only probe of the 256-bit device private OTP key (tag 0x00030081). Never writes OTP.
 * Returns true only when the firmware answers and the 8 words are not all zero. */
bool get_otp_private_key(uint8_t out_key[32]) noexcept;
/* Run a firmware "vcgencmd" command (e.g. "readmr 5", "version"). out receives the
 * NUL-terminated response; out_status the firmware's gencmd return code (0 = ok). */
bool gencmd(const char *cmd, char *out, uint32_t out_len, uint32_t *out_status = nullptr) noexcept;

uint32_t restore_v3d_clock() noexcept;

/* Cortex-A76 idle <-> boost governor (cpu_dvfs_governor.hpp). init() starts it
 * unless the boot-arg pi5_dvfs=0 is set; it then owns the ARM clock and moves it between the
 * firmware's GET_MIN_CLOCK_RATE and the ceiling (pi5_arm_mhz / SET_CLOCKS, thermal guard). */
struct CpuDvfsStatus {
    bool governed;          /* the governor owns the ARM clock */
    uint32_t cur_hz;        /* ARM rate the firmware acknowledged for the last SET_CLOCK_RATE */
    uint32_t min_hz;        /* firmware GET_MIN_CLOCK_RATE (ARM) */
    uint32_t max_hz;        /* firmware GET_MAX_CLOCK_RATE (ARM) */
    uint32_t ceiling_hz;    /* current cap: pi5_arm_mhz / SET_CLOCKS, thermal guard */
    uint64_t transitions;   /* ARM clock changes made by the governor */
};
void cpu_dvfs_start() noexcept;
void cpu_dvfs_status(CpuDvfsStatus &out) noexcept;
bool latest_pmic(uint64_t *out_uv, uint64_t *out_ua) noexcept;
void query_telemetry(Telemetry &out) noexcept;
void set_target_clocks(uint32_t arm_mhz, uint32_t v3d_mhz,
                       uint32_t *actual_arm_mhz, uint32_t *actual_v3d_mhz) noexcept;

}  // namespace pectin::mbox

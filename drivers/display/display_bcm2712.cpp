/* Raspberry Pi 5 (BCM2712) Display bring-up for macOS 27.2.1 (vma2).
 *
 * Provides:
 *   1. Live VideoCore HDMI, RP1 DSI or reserved 1920x1080x32 fallback framebuffer + IOBootFramebuffer.
 *   2. `PectinMobileFramebuffer` (IOMobileFramebuffer subclass) +
 *      `IOMobileFramebufferPectinUserClient` (IOSurface scanout to the selected display)
 *      so macOS 27 WindowServer / SkyLight / QuartzCore composites frames natively.
 */

#include "display_bcm2712.hpp"
#include "boot_device.hpp"
#include "dsi_rp1.hpp"
#include "dsi_tree.hpp"
#include "addon_slot.h"
#include "software_frame.hpp"
#include "swap.hpp"
#include "cursor.hpp"
#include "hvs_plane.hpp"
#include "display_iommu.hpp"
#include "film_layer.hpp"
#include "board_planes.hpp"
#include "board_timing.hpp"
#include "scanout_storage.hpp"
#include "text_console.hpp"
#include "display_firmware_scanout.hpp"
#include "hdmi_kms_bcm2712.hpp"
#include "hdr_offer.hpp"
#include "receiver_gate.hpp"
#include "bcm2712_resources.hpp"
#include "hdmi_audio_bcm2712.hpp"
#include "display_hotplug.hpp"
#include "vc_mailbox.hpp"
#include "monitor_service.hpp"
#include "platform.hpp"
#include "vma2_kpi.hpp"
#include "v3d71_hw.hpp"

extern "C" const volatile addon_slot pectin_addon_slot;
inline void *operator new(size_t, void *memory) noexcept { return memory; }

namespace pectin::display {

namespace {

inline constexpr uint32_t kPEGraphicsMode = 1u;
inline constexpr uint32_t kProvInstanceSize = 0x180u;
inline constexpr uint32_t kMfbInstanceSize  = 0x2000u;
inline constexpr uint32_t kUcInstanceSize   = 0x280u;

CustomMetaClass g_prov_meta{};
uint64_t *g_prov_vptr = nullptr;
void *g_prov_instance = nullptr;
IOService *g_boot_fb = nullptr;
uint32_t g_display_count = 1u;
/* Logical display mode table (for TimingElements + sel=23 set_digital_out_mode) */
struct DisplayModeEntry {
    uint32_t timing_id;
    uint32_t width;
    uint32_t height;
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
};

inline constexpr uint32_t kMaxModes = 32u;
inline constexpr uint32_t kTimingIdBase = 1000u;
inline constexpr uint32_t kColorIdBase  = 100u;
inline constexpr uint32_t kColorIdHdr   = 101u;

struct DisplayState {
    FramebufferDesc fb{};
    IOMemoryDescriptor *fb_md = nullptr;
    IOMemoryMap *fb_map = nullptr;
    uint8_t *fb_pixels = nullptr;
    IOLock *fb_lock = nullptr;
    bool fb_double_buffered = false;
    uint32_t fb_back_idx = 0u;
    uint32_t fb_frame_bytes = 0u;
    uint32_t hdr_white = hdr::usual_white;  /* nits of SDR white, set by macOS */
    uint64_t vsync_flips = 0ULL;
    uint64_t last_flip_us = 0ULL;
    uint64_t frame_dt_accum_us = 0ULL;
    uint64_t vbl_ts_ticks = 0ULL;
    uint64_t vbl_seq = 0ULL;
    uint8_t edid_raw[256]{};
    uint32_t edid_len = 0u;
    bool has_edid = false;
    mbox::EdidMode edid_mode{};
    DisplayModeEntry modes[kMaxModes]{};
    uint32_t mode_count = 0u;
    uint32_t active_timing_id = kTimingIdBase;
    uint32_t active_color_id = kColorIdBase;
    uint32_t logical_w = 1920u;
    uint32_t logical_h = 1080u;
    uint32_t canvas_w = 0u;
    uint32_t canvas_h = 0u;
    uint32_t fb_generation = 1u;
    bool fb_is_firmware = false;
    bool fb_dram = false;
    bool kms_active = false;
    uint32_t clear_bytes = 0u;     /* part of the reused buffer to blank before a mode change */
    bool mode_busy = false;
    bool kms_uncertain = false;
    bool lost_power = false;       /* in a deep sleep, and the output has not been set up since */
    bool blocked() const noexcept { return __atomic_load_n(&kms_uncertain, __ATOMIC_ACQUIRE); }
    // A late failure cannot prove which address the hardware still reads.
    ScanoutStorage held_candidate{};
    ScanoutStorage retired_scan{};
    mbox::EdidTiming active_kms_timing{};
    uint32_t active_refresh_mhz = 60000u;
    uint32_t fb_phys_gen = 1u;            /* bumped whenever g_primary.fb moves or changes size */
    uint64_t digital_out_state = 1u;      /* IOMobileFramebufferGetDigitalOutState: 1 = connected */
    uint32_t timing_id_base = kTimingIdBase;  /* TimingElements IDs; new range for a new mode list */
    IOMemoryDescriptor *fb_md_retired = nullptr;  /* previous framebuffer, freed one change later */
    IOMemoryMap *fb_map_retired = nullptr;
    bool hvs_cursor_ready = false;
    bool blanked = false;
    // What the monitor gets. The watch thread lets it follow `blanked`, see follow_power().
    enum class Signal : uint8_t { on, off, unanswered } signal = Signal::on;
    uint64_t woken_us = 0u;        /* the signal is back, but the monitor has not answered on DDC since */
    uint32_t hvs_ch = 0u;
    uint32_t hvs_orig_dl = 0u;
    uint32_t hvs_active_slot = 0u;
    uint32_t hvs_primary[8]{};
    Raster scan_layout{}; // shared by the desktop flip and later cursor-only lists
    scanout::Rect desktop_area{}; // underscan or borders, empty for the whole output
    platform::UncachedDmaRegion cursor_memory{};
    cursor::Storage cursor_storage{};
    cursor::Snapshot pointer{};
    int32_t refused_pointer = 0;   /* fb_lock: how wide it would have been */
    void *mfb_instance = nullptr;
    uint32_t mfb_display_id = 1u;
    ScanoutStorage scan1{};
    uint32_t scan_front = 0u;      /* buffer the newest armed display list scans out */
    uint64_t scan_address = 0;    // expected primary plane address
    uint32_t scan_arm_frcnt = 0u;  /* SCALER6_DISPX_STATUS.FRCNT when it was armed, for DSI the frame that shows it */
    bool scan_pending = false;     /* armed, not yet known to be taken over by HVS6 */
    bool scan_broken = false;      /* setup failed or a flip was never taken over: single buffer */
    uintptr_t scan_owner = 0u;     /* the one client that flips (WindowServer's) */
    ScanoutStats scan_stats{};
    uint64_t scan_waits = 0ULL;
    uint32_t port = 0u;
    uint32_t firmware_index = 0u;
    bool secondary = false;        /* any but g_primary */
    uint32_t index = 0u;           /* 0 g_primary, 1 g_secondary, then g_cards */
    // Only on a monitor of the add-on's card, which also draws it: no port, no picture in RAM.
    bool on_card() const noexcept { return index > 1u; }
    bool fixed_timing = false;
    bool dsi_panel = false;        /* on RP1's DSI: one plane, no scaler, always the same timing */
    bool present_failed = false;
    uint32_t rejected_presents = 0u;
    /* a surface whose picture WindowServer draws straight into the back buffer (present_lock) */
    uint32_t direct_state = 0u;    /* 0 none, 1 being drawn, 2 handed over, waiting for its swap,
                                    * 3 swapped, shown as soon as its GPU job is done */
    uint64_t direct_seq = 0ULL;    /* that job (uAPI v2 seqno), 0: done already */
    ConversionHistory conversions{};
    uint32_t direct_sid = 0u;
    uint32_t direct_index = 0u;
    uint32_t direct_gen = 0u;
    Raster direct_layout{};        /* of a picture that the HVS scales, empty at the display's own size */
    uint32_t direct_shown = 0u;    /* the surface of the last flip, if it came this way */
    uint64_t direct_time = 0ULL;
    uint64_t direct_flips = 0ULL;
    uint64_t direct_skips = 0ULL;
    uint32_t direct_tint = 0u;     /* the matrix it is drawn with */
    tint::Again again{};
    tint::Light pointer_tint{};    /* fb_lock */
    IOLock *present_lock = nullptr;
};

DisplayState g_primary;
TextConsole g_text_console;
bool g_text_boot = false;   /* the booter selected the text console */
DisplayState g_secondary;
/* never held while something waits: WindowServer's main thread takes it for every swap */
IOLock *g_swaps_lock = nullptr;
AwaitedSwaps g_awaited{};
SurfaceDisplays g_surface_displays{};
tint::Displays g_tints{};   /* g_swaps_lock, which tint_wait() sleeps on */
uint32_t g_refused_film = 0;   /* the same: a film's surface that the display cannot show, until tint_wait() reports it */
IOLock *g_dual_lock = nullptr;
uintptr_t g_dual_owner = 0;
task_t g_dual_task = nullptr;
bool g_dual_published = false;
bool g_secondary_prepared = false;

// An add-on that shows a display on another GPU's monitor reads addon_view() all the time.
// The hot-plug thread looks every 15 s, and a mirror that restarts must not lose the display.
constexpr uint64_t kAddonAwayUs = 30000000ull;
struct AddonDisplay {
    uint64_t seen_us = 0u;
    uint64_t asked_us = 0u;        // when the add-on last asked for a buffer to write to
    uint64_t swap = 0u;            // addon_scanout::swap
    const uint8_t *edid = nullptr; // first block, of the monitor on the add-on's card; under g_dual_lock
    uint8_t *copy = nullptr;       // what edid points to, and after it the modes
    uint32_t mode_count = 0u;
    bool holds = false;            // no monitor, but connected for macOS because of the add-on
    bool gone = false;             // the add-on said that its monitor was unplugged
    bool away = false;             // and macOS hasn't connected the display again since
};
constexpr uint32_t kCardDisplays = 4u; // as many outputs as a card has
DisplayState *g_cards[kCardDisplays]{}; // published before anything reads them, and kept
AddonDisplay g_addon[2u + kCardDisplays]; // by DisplayState::index

AddonDisplay &addon_of(const DisplayState &d) noexcept { return g_addon[d.index]; }

uint32_t g_hp_mode_list_gen = 0u;

constexpr uint32_t kCardMaxRefresh = 500000u;

uint32_t card_timing_ids(const DisplayState &d) noexcept {
    return kTimingIdBase + 256u * d.index + 32u * (g_hp_mode_list_gen & 7u);
}

// Its size is only what macOS draws: the card's driver sets the monitor's mode.
void resize_card_display(DisplayState &d, uint32_t width, uint32_t height, uint32_t refresh_mhz) noexcept {
    kpi_IOLockLock(d.fb_lock);
    d.fb.width = width;
    d.fb.height = height;
    d.fb.stride = width * 4u;
    d.fb.size = d.fb.stride * height;
    d.active_refresh_mhz = refresh_mhz >= 23000u && refresh_mhz <= kCardMaxRefresh ? refresh_mhz : 60000u;
    kpi_IOLockUnlock(d.fb_lock);
}

DisplayState *card_display(uint32_t i) noexcept { return __atomic_load_n(&g_cards[i], __ATOMIC_ACQUIRE); }

bool addon_watching(const DisplayState &d) noexcept {
    const auto &a = addon_of(d);
    const uint64_t seen = __atomic_load_n(&a.seen_us, __ATOMIC_ACQUIRE);
    return seen != 0u && !__atomic_load_n(&a.gone, __ATOMIC_ACQUIRE) && now_usec() - seen < kAddonAwayUs;
}

// The add-on's card draws the desktop, and copies it to a monitor on this display's own port.
bool addon_writing(const DisplayState &d) noexcept {
    const uint64_t asked = __atomic_load_n(&addon_of(d).asked_us, __ATOMIC_ACQUIRE);
    return asked != 0u && now_usec() - asked < kAddonAwayUs;
}

bool dual_displays_published() noexcept {
    return __atomic_load_n(&g_dual_published, __ATOMIC_ACQUIRE);
}

bool dual_swaps_active() noexcept {
    return __atomic_load_n(&g_dual_owner, __ATOMIC_ACQUIRE) != 0u;
}

void register_dual_boot_display() noexcept;
struct MfbUcState;
IOReturn present_display_swap(MfbUcState *, uint32_t) noexcept;

DisplayState &mfb_display(const void *self) noexcept {
    for (uint32_t i = 0u; i < kCardDisplays; ++i) {
        if (auto *d = card_display(i); d && d->mfb_instance == self) return *d;
    }
    return self == g_secondary.mfb_instance ? g_secondary : g_primary;
}

// Each output owns three HVS lists. A list always includes the desktop
// and can also reference a premultiplied BGRA cursor.
inline constexpr uint64_t kHvs6PhysBase   = bcm2712_resources::hvs.base;
inline constexpr uint32_t kHvs6MmioSize   = bcm2712_resources::hvs.size;
inline constexpr uint32_t kHvs6DlistOff   = scanout_image::list_base_bytes;
// Three lists and one immutable filter per output. Each list must hold
// two independently scaled planes plus the final list terminator.
constexpr unsigned kListBase = 0x600u;
constexpr unsigned kListWords = 0x30u;
constexpr unsigned kOutputWords = 0xa0u;
constexpr unsigned list_base(bool secondary) noexcept {
    return kListBase + (secondary ? kOutputWords : 0u);
}
constexpr unsigned filter_address(bool secondary) noexcept {
    return list_base(secondary) + cursor::banks * kListWords;
}
// Both native modeset slots must contain the complete unscaled list.
static_assert(scanout_image::fits(list_base(false)) && scanout_image::fits(list_base(true)));
static_assert(sizeof(scanout_image::Image::words) <= kListWords * sizeof(uint32_t));
static_assert(2 * hvs::Plane::limit + 1 <= kListWords);
static_assert(film::Plane::limit - 1 + hvs::Plane::limit + 1 <= kListWords);
// The largest film with 10 bits, and room for the offset of its first plane.
static_assert(uint64_t(film::max_width) * film::max_height * 3 + 65536 <= iommu::window_bytes - kHostPageSize);
static_assert(filter_address(false) + hvs::filter_words <= list_base(true));
static_assert(filter_address(true) + hvs::filter_words <= 4096);

MmioRegion g_hvs{};
bool g_hvs_d0 = false;
MmioRegion g_hvs_intc{};
MmioRegion g_hpd_intc{};
bool g_hvs_irq_enabled = false;
bool g_hpd_irq_enabled = false;
bool g_hpd_irq_pending = false;
uint32_t g_vsync_eof_mask = 0u;
uint32_t g_vsync_wake = 0u;
bool g_vsync_thread_started = false;

inline constexpr uint64_t kHvsIntcPhys    = 0x107c502000ULL;
inline constexpr uint64_t kHdmiIntcPhys   = 0x107d510600ULL;
inline constexpr uint32_t kL2CpuStatus    = 0x00u;
inline constexpr uint32_t kL2CpuClear     = 0x08u;
inline constexpr uint32_t kL2CpuMaskStat  = 0x0cu;
inline constexpr uint32_t kL2CpuMaskSet   = 0x10u;
inline constexpr uint32_t kL2CpuMaskClear = 0x14u;
inline constexpr uint32_t kHvsEofAllMask  = (1u << 2) | (1u << 9) | (1u << 16);
inline constexpr uint32_t kHdmiHpdAllMask = (1u << 7) | (1u << 8) | (1u << 14) | (1u << 15);
inline constexpr unsigned kHvsIntId       = 129u; /* GIC SPI 97 */
inline constexpr unsigned kHdmiHpdIntId   = 271u; /* GIC SPI 239 */

inline uint32_t hvs_eof_bit(uint32_t ch) noexcept {
    return ch == 0u ? (1u << 2) : (ch == 1u ? (1u << 9) : (1u << 16));
}

bool register_l2_intc(const char *dt_path, uint64_t phys, unsigned intid,
                      uint32_t, IOInterruptHandlerFn handler,
                      MmioRegion &reg) noexcept {
    if (!reg.valid() && !reg.map(phys, 0x30u)) return false;
    /* Mask and clear all 32 L2 lines so firmware-enabled display/HDMI sources
     * outside our handled bits cannot hold the shared level GIC SPI asserted. */
    reg.wr32(kL2CpuMaskSet, 0xFFFFFFFFu);
    reg.wr32(kL2CpuClear, 0xFFFFFFFFu);
    (void)reg.rd32(kL2CpuMaskStat);
    IORegistryEntry *entry = kpi_IOBSDRegistryEntryForDeviceTree(dt_path);
    if (!entry) return false;
    auto *nub = static_cast<IOService *>(kpi_OSMetaClassBase_metaCast(entry, "IOService"));
    if (!nub) {
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(entry));
        return false;
    }
    auto *owner = reinterpret_cast<OSObject *>(nub);
    if (kpi_IOService_registerInterrupt(nub, 0, owner, handler, nullptr) != kIOReturnSuccess) return false;
    register uint64_t x0 __asm__("x0") = 0x77770008ULL;
    register uint64_t x1 __asm__("x1") = intid;
    register uint64_t x2 __asm__("x2") = 1u;
    __asm__ volatile("hvc #0" : "+r"(x0) : "r"(x1), "r"(x2) : "memory");
    if (kpi_IOService_enableInterrupt(nub, 0) != kIOReturnSuccess || static_cast<int64_t>(x0) != 0) {
        (void)kpi_IOService_unregisterInterrupt(nub, 0);
        return false;
    }
    return true;
}

void hvs_eof_irq_handler(OSObject *, void *, IOService *, int) noexcept {
    const uint32_t raw = g_hvs_intc.rd32(kL2CpuStatus);
    const uint32_t stray = raw & ~kHvsEofAllMask;
    if (stray) {
        g_hvs_intc.wr32(kL2CpuMaskSet, stray);
        g_hvs_intc.wr32(kL2CpuClear, stray);
    }
    const uint32_t st = raw & kHvsEofAllMask;
    if (!st) return;
    const uint32_t keep_mask = __atomic_load_n(&g_vsync_eof_mask, __ATOMIC_ACQUIRE);
    const uint32_t to_mask = st & ~keep_mask;
    if (to_mask) g_hvs_intc.wr32(kL2CpuMaskSet, to_mask);
    g_hvs_intc.wr32(kL2CpuClear, st);
    uint64_t now_ticks = 0ULL;
    // Unlike the counter register, this excludes sleep, as the clocks of the clients do.
    if (st & keep_mask) now_ticks = kpi_mach_absolute_time();
    const uint32_t pri_bit = hvs_eof_bit(g_primary.hvs_ch);
    const uint32_t sec_bit = (g_secondary.hvs_ch != g_primary.hvs_ch)
        ? hvs_eof_bit(g_secondary.hvs_ch) : 0u;
    if (st & pri_bit) {
        kpi_thread_wakeup_prim(&g_primary.scan_pending, false, kThreadAwakened);
        if (keep_mask & pri_bit) {
            __atomic_store_n(&g_primary.vbl_ts_ticks, now_ticks, __ATOMIC_RELEASE);
            __atomic_add_fetch(&g_primary.vbl_seq, 1ULL, __ATOMIC_ACQ_REL);
        }
    }
    if (st & sec_bit) {
        kpi_thread_wakeup_prim(&g_secondary.scan_pending, false, kThreadAwakened);
        if (keep_mask & sec_bit) {
            __atomic_store_n(&g_secondary.vbl_ts_ticks, now_ticks, __ATOMIC_RELEASE);
            __atomic_add_fetch(&g_secondary.vbl_seq, 1ULL, __ATOMIC_ACQ_REL);
        }
    }
    if (st & keep_mask) kpi_thread_wakeup_prim(&g_vsync_wake, false, kThreadAwakened);
}

void hdmi_hpd_irq_handler(OSObject *, void *, IOService *, int) noexcept {
    const uint32_t raw = g_hpd_intc.rd32(kL2CpuStatus);
    const uint32_t stray = raw & ~kHdmiHpdAllMask;
    if (stray) {
        g_hpd_intc.wr32(kL2CpuMaskSet, stray);
        g_hpd_intc.wr32(kL2CpuClear, stray);
    }
    const uint32_t st = raw & kHdmiHpdAllMask;
    if (!st) return;
    g_hpd_intc.wr32(kL2CpuClear, st);
    __atomic_store_n(&g_hpd_irq_pending, true, __ATOMIC_RELEASE);
    kpi_thread_wakeup_prim(&g_hpd_irq_pending, false, kThreadAwakened);
}

void setup_hvs_eof_irq() noexcept {
    if (g_hvs_irq_enabled) return;
    if (register_l2_intc("/arm-io/hvs-intc", kHvsIntcPhys, kHvsIntId,
                         kHvsEofAllMask, hvs_eof_irq_handler, g_hvs_intc)) {
        g_hvs_irq_enabled = true;
        const uint32_t armed = __atomic_load_n(&g_vsync_eof_mask, __ATOMIC_ACQUIRE);
        if (armed) g_hvs_intc.wr32(kL2CpuMaskClear, armed);
        klog("[pectin:hvs] HVS6 EOF interrupt enabled (GIC INTID=%u)\n", kHvsIntId);
    }
}

void setup_hdmi_hpd_irq() noexcept {
    if (g_hpd_irq_enabled) return;
    if (register_l2_intc("/arm-io/hdmi-intc", kHdmiIntcPhys, kHdmiHpdIntId,
                         kHdmiHpdAllMask, hdmi_hpd_irq_handler, g_hpd_intc)) {
        g_hpd_intc.wr32(kL2CpuMaskClear, kHdmiHpdAllMask);
        g_hpd_irq_enabled = true;
        klog("[pectin:hotplug] HDMI HPD interrupt enabled (GIC INTID=%u)\n", kHdmiHpdIntId);
    }
}
ScanoutStorage g_kms_fb0{};
ScanoutStorage g_kms_fb0_retired{};
ScanoutStorage g_kms_fb1{};
ScanoutStorage g_kms_fb1_retired{};

inline uint32_t hvs_ctrl0_reg(uint32_t ch) noexcept {
    return scanout_image::channel(g_hvs_d0, ch).control0;
}
inline uint32_t hvs_lptrs_reg(uint32_t ch) noexcept {
    return scanout_image::channel(g_hvs_d0, ch).head;
}
inline uint32_t hvs_status_reg(uint32_t ch) noexcept {
    return scanout_image::channel(g_hvs_d0, ch).status;
}
inline uint32_t hvs_dl_reg(uint32_t ch) noexcept {
    return scanout_image::channel(g_hvs_d0, ch).active;
}

[[gnu::noinline]] void upload_pointer(DisplayState &d) noexcept {
    d.pointer.upload(d.cursor_memory.as<volatile uint32_t>() +
                     d.cursor_storage.current * cursor::bank_bytes / sizeof(uint32_t), d.fb.hdr_white,
                     d.pointer_tint);
}

// The film of the primary output, under its fb_lock. `lock` is taken before it. Its owner alone fills and
// empties windows, and switches the address translation.
struct FilmState {
    film::Layers layers{};
    film::Picture picture{};
    film::Windows windows{};
    struct { IOSurface *surface; IOMemoryDescriptor *memory; } pictures[film::Windows::count]{};
    IOLock *lock = nullptr;
    const void *client = nullptr;   // the connection that sent it
    uint32_t refused_format = 0;
    uint32_t held = 0;              // atomic: a picture waits for the end of a frame
} g_film;

film::Layers::Show film_show(const DisplayState &d) noexcept {
    return &d == &g_primary ? g_film.layers.show : film::Layers::Show::desktop;
}

void commit_planes_locked(DisplayState &d, bool upload = false) noexcept {
    if (d.blocked()) return;
    if (!d.cursor_memory.valid()) return;
    if (!d.hvs_cursor_ready) { // no output here, but an add-on may show the pointer
        if (upload) upload_pointer(d);
        return;
    }
    // Do not write either the active list or the next list armed for vblank.
    const uint32_t lact = g_hvs.rd32(hvs_dl_reg(d.hvs_ch)) & 0xfffu;
    const uint32_t armed = g_hvs.rd32(hvs_lptrs_reg(d.hvs_ch)) & 0xfffu;
    const uint32_t slot_a = list_base(d.secondary);
    const uint32_t slot_b = slot_a + kListWords;
    const uint32_t slot_c = slot_b + kListWords;
    const uint32_t slot = (slot_a != lact && slot_a != armed) ? slot_a
                        : (slot_b != lact && slot_b != armed) ? slot_b
                        : slot_c;
    const uint32_t base = kHvs6DlistOff + slot * 4u;
    using Show = film::Layers::Show;
    const auto show = film_show(d);
    // Before the list names it, and also while nothing is shown.
    if (&d == &g_primary) g_film.windows.lists[(slot - slot_a) / kListWords] = show == Show::film ? g_film.windows.current : film::Windows::none;
    if (d.blanked) {
        g_hvs.wr32(base, hvs::end);
    } else {
        const unsigned filter = filter_address(d.secondary);
        unsigned below = 0;
        if (show == Show::film) {
            const film::Plane plane(d.hvs_primary, g_film.picture, g_hvs_d0, d.port, filter);
            below = plane.size;
            for (unsigned i = 0; i < below; ++i) g_hvs.wr32(base + 4 * i, plane.words[i]);
        } else if (show == Show::desktop) {
            const hvs::Desktop desktop(d.hvs_primary, d.scan_layout, d.fb.width, d.fb.height, d.port, filter,
                                       d.desktop_area);
            below = desktop.size;
            for (unsigned i = 0; i < below; ++i) g_hvs.wr32(base + 4 * i, desktop.words[i]);
        }

        auto &storage = d.cursor_storage;
        if (upload) {
            storage.current = storage.available((lact - slot_a) / kListWords, (armed - slot_a) / kListWords);
            upload_pointer(d);
        }
        storage.images[(slot - slot_a) / kListWords] = storage.current;
        const auto address = d.cursor_memory.phys + storage.current * cursor::bank_bytes;
        const cursor::Plane pointer(d.pointer, d.fb.width, d.fb.height, address, d.hvs_primary[0], d.port, filter);
        const uint32_t overlay = base + 4 * below;
        for (unsigned i = 0; i < pointer.size; ++i) g_hvs.wr32(overlay + 4 * i, pointer.words[i]);
        g_hvs.wr32(overlay + 4 * pointer.size, hvs::end);
    }

    asm volatile("dsb sy" ::: "memory");
    /* SCALER6_DISPX_LPTRS is the writable dlist head pointer (bits 11:0);
     * SCALER6_DISPX_DL is the read-only hardware-latched LACT status! */
    g_hvs.wr32(hvs_lptrs_reg(d.hvs_ch), slot & 0xfffu);
    d.hvs_active_slot = slot;
}

// The desktop takes its place again with the next list. The pictures go back when no list needs them.
void film_ended_locked() noexcept {
    g_film.windows.current = film::Windows::none;
    g_film.client = nullptr;
}

// Cursor swaps can precede publication of the second display.
[[gnu::noinline, clang::minsize]] void load_filter(const DisplayState &d) noexcept {
    for (unsigned i = 0; i < hvs::filter_words; ++i)
        g_hvs.wr32(kHvs6DlistOff + 4 * (filter_address(d.secondary) + i), hvs::coefficient_word(i));
}

/* Runs at boot and again after every hot-plug framebuffer change (the HVS6 is mapped and the
 * cursor buffer allocated only once). */
[[gnu::cold, clang::minsize]] void hvs_cursor_init(DisplayState &d) noexcept {
    if (d.blocked()) return;
    if (d.hvs_cursor_ready || d.fb.phys_addr == 0ULL || d.fb.width == 0u || d.fb.height == 0u) return;
    if (!g_hvs.valid() && !g_hvs.map(kHvs6PhysBase, kHvs6MmioSize)) return;
    setup_hvs_eof_irq();
    const uint32_t ver = g_hvs.rd32(0x00u);
    const uint32_t ver_id = ver & 0xFFu;
    klog("[pectin:hvs] SCALER6_VERSION=0x%08x (id=0x%02x %s)\n",
         ver, ver_id, (ver_id == 0x53u) ? "C0" : ((ver_id == 0x54u) ? "D0" : "unk"));
    if (g_prov_instance && !d.secondary) {
        auto *prov = static_cast<IOService *>(g_prov_instance);
        kpi_IORegistryEntry_setPropU64(prov, "PectinHvsVer", ver, 32u);
        kpi_IORegistryEntry_setPropU64(prov, "PectinHvsFbPa", d.fb.phys_addr, 64u);
    }
    if (ver_id != 0x53u && ver_id != 0x54u) {
        if (g_prov_instance) kpi_IORegistryEntry_setPropU64(static_cast<IOService *>(g_prov_instance), "PectinHvsFail", 1u, 32u);
        return; /* Only BCM2712 C0 (0x53) and D0 (0x54) layouts are supported */
    }
    g_hvs_d0 = (ver_id == 0x54u);

    // Both allocations live with the output, including across mode changes, and are kept without
    // a running output too: an add-on may show the pointer.
    const bool again = d.cursor_memory.valid();
    if (!again) {
        auto *pixels = static_cast<uint32_t *>(kpi_IOMallocData(cursor::source_bytes));
        if (!pixels) return;
        if (!d.cursor_memory.alloc(cursor::banks * cursor::bank_bytes, kHostPageSize)) {
            kpi_IOFreeData(pixels, cursor::source_bytes);
            klog("[pectin:hvs] Cannot allocate cursor buffers\n");
            return;
        }
        mem_zero(pixels, cursor::source_bytes);
        d.pointer.pixels = pixels;
    }

    const uint32_t fb_lo = static_cast<uint32_t>(d.fb.phys_addr & 0xFFFFFFFFu);
    const uint32_t scan1_lo = d.scan1.valid() ? static_cast<uint32_t>(d.scan1.phys & 0xFFFFFFFFu) : 0u;
    bool found = false;
    uint32_t last_w6[3]{0u, 0u, 0u};
    for (uint32_t attempt = 0; attempt < 5u && !found; ++attempt) {
        if (attempt > 0u) kpi_IOSleep(20u); /* wait for next VSYNC after mailbox FB switch */
        for (uint32_t ch = 0; ch < 3u && !found; ++ch) {
            const uint32_t ctrl0 = g_hvs.rd32(hvs_ctrl0_reg(ch));
            const uint32_t stat  = g_hvs.rd32(hvs_status_reg(ch));
            const uint32_t lptrs = g_hvs.rd32(hvs_lptrs_reg(ch)) & 0xFFFu;
            const uint32_t lact  = g_hvs.rd32(hvs_dl_reg(ch));
            if (attempt == 0u)
                klog("[pectin:hvs] C0 ch%u: ctrl0=0x%08x stat=0x%08x dl=0x%08x lptrs=0x%x\n", ch, ctrl0, stat, lact, lptrs);
            if ((ctrl0 & (1u << 31)) == 0u) continue;
            const uint32_t heads[2]{lact, lptrs};
            for (uint32_t h = 0; h < 2u && !found; ++h) {
                const uint32_t dl = heads[h];
                if (dl >= 0x1000u || (h == 1u && dl == lact)) continue;
                uint32_t w[8];
                for (uint32_t i = 0; i < 8u; ++i) {
                    w[i] = g_hvs.rd32(kHvs6DlistOff + (dl + i) * 4u);
                }
                last_w6[ch] = w[6];
                const bool match_fb = (w[6] == fb_lo || (w[6] & 0x3FFFFFFFu) == (fb_lo & 0x3FFFFFFFu));
                const bool match_s1 = (scan1_lo != 0u) && (w[6] == scan1_lo);
                if ((w[0] & (1u << 30)) != 0u && (match_fb || match_s1)) {
                    d.hvs_ch = ch;
                    d.hvs_orig_dl = dl;
                    d.scan_layout = {};
                    d.desktop_area = {};
                    for (uint32_t i = 0; i < 8u; ++i) d.hvs_primary[i] = w[i];
                    if (match_s1 && !match_fb) {
                        /* HVS6 was still scanning our two-buffer scan1 after a no-op hotplug alloc:
                         * restore primary plane address to buffer 0 (d.fb.phys_addr). */
                        d.hvs_primary[5] = (d.hvs_primary[5] & ~0xffu) | static_cast<uint32_t>((d.fb.phys_addr >> 32) & 0xffu);
                        d.hvs_primary[6] = fb_lo;
                    }
                    found = true;
                }
            }
        }
    }
    if (!found) {
        if (g_prov_instance) {
            auto *prov = static_cast<IOService *>(g_prov_instance);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsFail", 2u, 32u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsCursorReady", 0u, 32u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsCh0W6", last_w6[0], 32u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsCh1W6", last_w6[1], 32u);
        }
        klog("[pectin:hvs] No active C0 channel matched FB pa=0x%llx; HW cursor disabled\n",
             static_cast<unsigned long long>(d.fb.phys_addr));
        return;
    }
    load_filter(d);
    if (again) {
        /* hot-plug re-init: same cursor buffer and image, new channel / primary plane */
        if (d.fb_lock) kpi_IOLockLock(d.fb_lock);
        if (!d.secondary && g_film.layers.forget()) film_ended_locked();
        d.hvs_cursor_ready = true;
        commit_planes_locked(d);
        if (d.fb_lock) kpi_IOLockUnlock(d.fb_lock);
        if (g_prov_instance) {
            auto *prov = static_cast<IOService *>(g_prov_instance);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsFail", 0u, 32u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsCursorReady", 1u, 32u);
        }
        klog("[pectin:hvs] HW Cursor ONLINE again: ch%u orig_dl=0x%x primary w6=0x%08x\n",
             d.hvs_ch, d.hvs_orig_dl, d.hvs_primary[6]);
        return;
    }

    if (d.fb_lock) kpi_IOLockLock(d.fb_lock);
    d.hvs_cursor_ready = true;
    commit_planes_locked(d);
    if (d.fb_lock) kpi_IOLockUnlock(d.fb_lock);
    if (g_prov_instance) {
        auto *prov = static_cast<IOService *>(g_prov_instance);
        if (!d.secondary) {
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsFail", 0u, 32u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsCursorReady", 1u, 32u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsCh0Ctrl", g_hvs.rd32(hvs_ctrl0_reg(d.hvs_ch)), 32u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsPriW1", d.hvs_primary[1], 32u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsPriW3", d.hvs_primary[3], 32u);
        } else {
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsSecCursorReady", 1u, 32u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsSecFbPa", d.fb.phys_addr, 64u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsSecCtrl", g_hvs.rd32(hvs_ctrl0_reg(d.hvs_ch)), 32u);
        }
    }

    kpi_IOSleep(25u); /* Wait >1 VSYNC (16.7ms @ 60Hz) to verify HVS6 latched new dlist */
    const uint32_t lptrs   = g_hvs.rd32(hvs_lptrs_reg(d.hvs_ch));
    const uint32_t lact    = g_hvs.rd32(hvs_dl_reg(d.hvs_ch));
    const uint32_t w4_pri  = g_hvs.rd32(kHvs6DlistOff + (d.hvs_active_slot + 4u) * 4u);
    const uint32_t w13_cur = g_hvs.rd32(kHvs6DlistOff + (d.hvs_active_slot + 13u) * 4u);
    const uint32_t ubm_sz  = g_hvs.rd32(0x0cu);
    const uint32_t bad_upm = g_hvs.rd32(0x22cu);
    const uint32_t bad_axi = g_hvs.rd32(0x230u);
    klog("[pectin:hvs] HW Cursor ONLINE: ch%u orig_dl=0x%x "
         "post-vsync lptrs=0x%x dl_lact=0x%x w4=0x%08x w13=0x%08x ubm=0x%x bad_upm=0x%x bad_axi=0x%x\n",
         d.hvs_ch, d.hvs_orig_dl,
         lptrs, lact, w4_pri, w13_cur, ubm_sz, bad_upm, bad_axi);
}

/* IOMobileFramebuffer + UserClient state (with intermediate AppleCLCD2 for SPDisplaysReporter) */
CustomMetaClass g_clcd2_meta{};
CustomMetaClass g_mfb_meta{};
CustomMetaClass g_mfb_uc_meta{};
// WindowServer requires the IOMobileFramebuffer prefix when opening the client.
constexpr char kFramebufferClientName[] = "IOMobileFramebufferPectinUserClient";
uint64_t *g_mfb_vptr = nullptr;
uint64_t *g_mfb_uc_vptr = nullptr;
using DtorFn = void (*)(void *);
DtorFn g_mfb_uc_base_dtor = nullptr;
IOSurfaceRoot *g_surface_root = nullptr;

struct MfbUcState {
    DisplayState *display;
    task_t owner;
    IOLock *lock;
    bool closed;
    bool powered;
    SwapReceipts swaps;
    uint32_t background;
    uint32_t last_surface_id[4];
    uint32_t block_log_count;
    uint32_t told; /* the connection state this client knows, plus 1; 0: none yet */
    uint32_t film_ticket; /* a swap whose film picture is not on the screen yet */
};

inline constexpr uint32_t kUcStateOffset = 0x180u;
static_assert(kUcStateOffset + sizeof(MfbUcState) <= kUcInstanceSize, "MfbUcState outgrew the instance");

inline MfbUcState *uc_state(void *self) noexcept {
    return reinterpret_cast<MfbUcState *>(static_cast<uint8_t *>(self) + kUcStateOffset);
}

// Which lists the hardware uses: the one on the screen and the one that comes next. The first says nothing
// while the output is off. fb_lock.
struct ListsInUse { unsigned live, armed; };
ListsInUse film_lists_locked(const DisplayState &d) noexcept {
    const auto index = [](uint32_t at) { at &= 0xfffu; return at < list_base(false) ? ~0u : (at - list_base(false)) / kListWords; };
    const bool running = g_hvs.rd32(hvs_status_reg(d.hvs_ch)) >> 13 & 3u;
    const uint32_t live = g_hvs.rd32(hvs_dl_reg(d.hvs_ch)), armed = g_hvs.rd32(hvs_lptrs_reg(d.hvs_ch));
    return {running ? index(live) : ~0u, index(armed)};
}

/* Notification ports and hot-plug callouts of the IOMobileFramebuffer user clients
 * (display_hotplug.hpp). Lock order: a client's st->lock, then g_notify_lock. */
hotplug::NotifyTable<void> g_notify{};
IOLock *g_notify_lock = nullptr;
uint32_t g_notify_logs = 0u;

void release_port(void *port) noexcept { kpi_ipc_port_release_send(port); }

void send_vsync(DisplayState &d, uint64_t ts_ticks, uint64_t vbl_seq) noexcept {
    if (!g_notify_lock) return;
    uint64_t freq = 0ULL;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(freq));
    if (!freq) freq = 54000000ULL;
    const uint64_t delta_ticks = hotplug::frame_ticks(freq, d.kms_active || d.on_card() || d.dsi_panel ? d.active_refresh_mhz : 0u,
                                                      d.has_edid ? d.edid_mode.refresh_mhz : 0u);
    uint64_t a[6] = {
        ts_ticks & 0xffffffffULL, ts_ticks >> 32,
        delta_ticks & 0xffffffffULL, delta_ticks >> 32,
        vbl_seq & 0xffffffffULL, vbl_seq >> 32,
    };
    kpi_IOLockLock(g_notify_lock);
    (void)g_notify.for_each_vsync([&](hotplug::NotifyClient<void> &e) {
        if (uc_state(const_cast<void *>(e.uc))->display != &d) return;
        (void)kpi_IOUserClient_sendAsyncResult64WithOptions(e.vsync_ref, kIOReturnSuccess, a, 6u,
                                                            1u /* kIOUserNotifyOptionCanDrop */);
    });
    kpi_IOLockUnlock(g_notify_lock);
}

// Gives every picture back that no list needs, with g_film.lock held. macOS may write a picture again as soon as
// its use count falls.
void give_back_pictures_locked() noexcept {
    auto &d = g_primary;
    auto &w = g_film.windows;
    if (w.empty() || !d.fb_lock) return;
    bool done[film::Windows::count]{};
    kpi_IOLockLock(d.fb_lock);
    const auto lists = film_lists_locked(d);
    for (unsigned i = 0; i < w.count; ++i) done[i] = w.held[i] && !w.needed(i, lists.live, lists.armed);
    kpi_IOLockUnlock(d.fb_lock);
    for (unsigned i = 0; i < w.count; ++i) {
        if (!done[i]) continue;
        auto &picture = g_film.pictures[i];
        iommu::unmap(i);
        kpi_IOGeneralMemoryDescriptor_complete(picture.memory, kIODirectionOut);
        kpi_IOSurface_decrement_use_count(picture.surface);
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(picture.surface));
        picture = {};
        w.held[i] = false;
    }
    if (w.empty()) iommu::off();
}

void sync_vsync_irq_mask_locked() noexcept;

// Keeps the interrupt at the end of a frame on for as long as pictures wait for it.
void watch_pictures() noexcept {
    const uint32_t held = !g_film.windows.empty();
    if (__atomic_exchange_n(&g_film.held, held, __ATOMIC_ACQ_REL) == held || !g_notify_lock) return;
    kpi_IOLockLock(g_notify_lock);
    sync_vsync_irq_mask_locked();
    kpi_IOLockUnlock(g_notify_lock);
}

void give_back_pictures() noexcept {
    if (!g_film.lock || !__atomic_load_n(&g_film.held, __ATOMIC_ACQUIRE)) return;
    kpi_IOLockLock(g_film.lock);
    give_back_pictures_locked();
    watch_pictures();
    kpi_IOLockUnlock(g_film.lock);
}

// A swap with a film picture has finished once the picture is on the screen, or never will be.
void finish_film_swap(MfbUcState &st) noexcept {
    if (!st.film_ticket) return;
    auto &d = g_primary;
    kpi_IOLockLock(d.fb_lock);
    const auto &w = g_film.windows;
    const auto lists = film_lists_locked(d);
    const bool waits = g_film.client == &st && w.current != w.none && d.hvs_cursor_ready && !d.blocked() &&
                       lists.live != ~0u && (lists.live >= 3 || w.lists[lists.live] != w.current);
    kpi_IOLockUnlock(d.fb_lock);
    if (waits) return;
    st.swaps.complete(st.film_ticket);
    st.film_ticket = 0;
}

void vsync_notify_thread(void *) {
    uint64_t last_pri = __atomic_load_n(&g_primary.vbl_seq, __ATOMIC_ACQUIRE);
    uint64_t last_sec = __atomic_load_n(&g_secondary.vbl_seq, __ATOMIC_ACQUIRE);
    for (;;) {
        const uint64_t cur_pri = __atomic_load_n(&g_primary.vbl_seq, __ATOMIC_ACQUIRE);
        const uint64_t cur_sec = __atomic_load_n(&g_secondary.vbl_seq, __ATOMIC_ACQUIRE);
        if (cur_pri != last_pri) {
            last_pri = cur_pri;
            send_vsync(g_primary, __atomic_load_n(&g_primary.vbl_ts_ticks, __ATOMIC_ACQUIRE), cur_pri);
            give_back_pictures();
        }
        if (cur_sec != last_sec) {
            last_sec = cur_sec;
            send_vsync(g_secondary, __atomic_load_n(&g_secondary.vbl_ts_ticks, __ATOMIC_ACQUIRE), cur_sec);
        }
        if (__atomic_load_n(&g_primary.vbl_seq, __ATOMIC_ACQUIRE) == last_pri &&
            __atomic_load_n(&g_secondary.vbl_seq, __ATOMIC_ACQUIRE) == last_sec) {
            const int w = kpi_assert_wait_deadline(&g_vsync_wake, 0, UINT64_MAX);
            if (__atomic_load_n(&g_primary.vbl_seq, __ATOMIC_ACQUIRE) == last_pri &&
                __atomic_load_n(&g_secondary.vbl_seq, __ATOMIC_ACQUIRE) == last_sec &&
                w == kThreadWaiting) {
                (void)kpi_thread_block(nullptr);
            } else {
                kpi_thread_wakeup_prim(&g_vsync_wake, false, kThreadAwakened);
            }
        }
    }
}

uint32_t g_card_vsync = 0u; // which of g_cards have a client for it
uint32_t g_card_wake = 0u;
bool g_card_thread_started = false;

// No display controller here runs for these displays, so a timer ticks at their rate.
[[gnu::cold]] void card_vsync_thread(void *) {
    uint64_t next[kCardDisplays]{}, count[kCardDisplays]{};
    for (;;) {
        uint64_t now = 0u, wake = 0u;
        kpi_clock_get_uptime(&now);
        kpi_nanoseconds_to_absolutetime(1000000000ull, &wake);
        wake += now;
        for (uint32_t i = 0u; i < kCardDisplays; ++i) {
            auto *d = card_display(i);
            if (!d || !(__atomic_load_n(&g_card_vsync, __ATOMIC_ACQUIRE) >> i & 1u) ||
                __atomic_load_n(&d->digital_out_state, __ATOMIC_ACQUIRE) == 0u) {
                next[i] = 0u;
                continue;
            }
            uint64_t period = 0u;
            kpi_nanoseconds_to_absolutetime(1000000000000ull / d->active_refresh_mhz, &period);
            if (next[i] && now >= next[i]) {
                uint64_t ticks = 0u;
                __asm__ volatile("mrs %0, cntvct_el0" : "=r"(ticks));
                send_vsync(*d, ticks, ++count[i]);
                next[i] += period;
            }
            if (next[i] <= now) next[i] = now + period;
            if (next[i] < wake) wake = next[i];
        }
        if (kpi_assert_wait_deadline(&g_card_wake, 0, wake) == kThreadWaiting) (void)kpi_thread_block(nullptr);
    }
}

void sync_vsync_irq_mask_locked() noexcept {
    uint32_t mask = 0u, cards = 0u;
    bool panel = false;
    (void)g_notify.for_each_vsync([&](hotplug::NotifyClient<void> &e) {
        if (auto *disp = uc_state(const_cast<void *>(e.uc))->display) {
            if (disp->dsi_panel) {   // its frames always interrupt
                panel = true;
                return;
            }
            if (disp->on_card()) {
                cards |= 1u << (disp->index - 2u);
                return;
            }
            if (disp->secondary && disp->hvs_ch == g_primary.hvs_ch) return;
            mask |= hvs_eof_bit(disp->hvs_ch);
        }
    });
    if (__atomic_load_n(&g_film.held, __ATOMIC_ACQUIRE)) mask |= hvs_eof_bit(g_primary.hvs_ch);
    const uint32_t prev = __atomic_exchange_n(&g_vsync_eof_mask, mask, __ATOMIC_ACQ_REL);
    if (g_hvs_irq_enabled && prev != mask) {
        const uint32_t added = mask & ~prev;
        const uint32_t removed = prev & ~mask;
        if (removed) g_hvs_intc.wr32(kL2CpuMaskSet, removed);
        if (added) {
            g_hvs_intc.wr32(kL2CpuClear, added);
            g_hvs_intc.wr32(kL2CpuMaskClear, added);
        }
    }
    if (cards & ~__atomic_exchange_n(&g_card_vsync, cards, __ATOMIC_ACQ_REL)) {
        if (g_card_thread_started) kpi_thread_wakeup_prim(&g_card_wake, false, kThreadAwakened);
        else g_card_thread_started = kpi_IOCreateThread(card_vsync_thread, nullptr) != nullptr;
    }
    if ((mask || panel) && !g_vsync_thread_started) {
        g_vsync_thread_started = true;
        kpi_IOCreateThread(vsync_notify_thread, nullptr);
    }
}

/* Drops every port `uc` registered (client closed or freed). */
void notify_forget(void *uc) noexcept {
    if (!g_notify_lock) return;
    void *drop[hotplug::kNotifyTypes]{};
    uint32_t n = 0u;
    kpi_IOLockLock(g_notify_lock);
    g_notify.remove(uc, [&](void *p) { if (n < hotplug::kNotifyTypes) drop[n++] = p; });
    sync_vsync_irq_mask_locked();
    kpi_IOLockUnlock(g_notify_lock);
    for (uint32_t i = 0; i < n; ++i) release_port(drop[i]);
}

/* IOUserClient::registerNotificationPort(ipc_port *, uint32 type, uint32 refcon), called by
 * IOConnectSetNotificationPort. IOMobileFramebuffer.framework registers one port per
 * notification type it listens to. Accepted ports belong to the table until replaced or the
 * client goes away; a refused port is released by MIG. */
IOReturn mfb_uc_registerNotificationPort(void *self, void *port, uint32_t type, uint32_t) noexcept {
    if (!g_notify_lock) return kIOReturnNotReady;
    void *old = nullptr;
    kpi_IOLockLock(g_notify_lock);
    const IOReturn rc = g_notify.register_port(self, type, port, [&](void *p) { old = p; });
    if (type == hotplug::kNotifyVSync) sync_vsync_irq_mask_locked();
    const bool log = g_notify_logs < 24u;
    if (log) ++g_notify_logs;
    kpi_IOLockUnlock(g_notify_lock);
    if (old) release_port(old);
    if (log) {
        klog("[pectin:hotplug] IOMFB client 0x%llx: notification port type %u %s (rc=0x%x)\n",
             static_cast<unsigned long long>(reinterpret_cast<uintptr_t>(self) & 0xffffu), type,
             port ? "registered" : "cleared", static_cast<uint32_t>(rc));
    }
    return rc;
}

void resend_hotplug_locked() noexcept;

/* External method 72 SetNotify {callback, refcon, type, tag mask} (IOMobileFramebufferUserClient::
 * s_set_notify in 26B131). Runs in the client's task, which setAsyncReference64 needs. */
IOReturn mfb_uc_set_notify(void *self, task_t task, uint64_t callback, uint64_t refcon, uint32_t type) noexcept {
    if (!g_notify_lock) return kIOReturnNotReady;
    kpi_IOLockLock(g_notify_lock);
    const IOReturn rc = g_notify.set_notify(
        self, callback, refcon, type, [&](void *port, uint64_t cb, uint64_t rf, uint64_t ref[8]) {
            kpi_IOUserClient_setAsyncReference64(ref, port, cb, rf, task);
        });
    if (type == hotplug::kNotifyVSync) sync_vsync_irq_mask_locked();
    const bool log = (type == hotplug::kNotifyHotPlug || type == hotplug::kNotifyVSync) && g_notify_logs < 24u;
    if (log) ++g_notify_logs;
    if (type == hotplug::kNotifyHotPlug) resend_hotplug_locked();
    kpi_IOLockUnlock(g_notify_lock);
    if (log) {
        klog("[pectin:hotplug] IOMFB client 0x%llx: %s callout %s (rc=0x%x)\n",
             static_cast<unsigned long long>(reinterpret_cast<uintptr_t>(self) & 0xffffu),
             type == hotplug::kNotifyVSync ? "vsync" : "hot-plug",
             callback ? "armed" : "removed", static_cast<uint32_t>(rc));
    }
    return rc;
}

/* Delivers a hot-plug state change the way IOMobileFramebufferLegacy::hotPlug_notify does:
 * async result kIOReturnSuccess with two 32-bit arguments (state low, high), may be dropped if
 * the client's queue is full (kIOUserNotifyOptionCanDrop). QuartzCore's
 * IOMFBServer::hotplug_callback then re-reads the display modes. */
[[gnu::noinline]] IOReturn tell_hotplug(hotplug::NotifyClient<void> &e, uint64_t state) noexcept {
    uint64_t a[2] = {state & 0xffffffffULL, state >> 32};
    const IOReturn r = kpi_IOUserClient_sendAsyncResult64WithOptions(e.hotplug_ref, kIOReturnSuccess, a, 2u,
                                                                     1u /* kIOUserNotifyOptionCanDrop */);
    if (r == kIOReturnSuccess)
        __atomic_store_n(&uc_state(const_cast<void *>(e.uc))->told, uint32_t(state) + 1u, __ATOMIC_RELEASE);
    return r;
}

// A client that read the state before a change, but armed its callout after it, never hears of
// it; nor does one whose message was dropped. WindowServer then stays on a virtual display.
// Unlike Apple: IOMobileGraphicsFamily sends a change only once.
[[gnu::cold, clang::minsize]] void resend_hotplug_locked() noexcept {
    (void)g_notify.for_each_hotplug([](hotplug::NotifyClient<void> &e) {
        const auto *st = uc_state(const_cast<void *>(e.uc));
        const uint64_t state = __atomic_load_n(&st->display->digital_out_state, __ATOMIC_ACQUIRE);
        const uint32_t told = __atomic_load_n(&st->told, __ATOMIC_ACQUIRE);
        if (told == 0u || told == uint32_t(state) + 1u) return;
        const IOReturn r = tell_hotplug(e, state);
        klog("[pectin:hotplug] a client missed state %llu: sent again (rc=0x%x)\n",
             static_cast<unsigned long long>(state), static_cast<uint32_t>(r));
    });
}

void send_hotplug(DisplayState &d, uint64_t state) noexcept {
    if (!g_notify_lock) return;
    uint32_t failed = 0u;
    IOReturn last_err = kIOReturnSuccess;
    kpi_IOLockLock(g_notify_lock);
    uint32_t sent = 0;
    (void)g_notify.for_each_hotplug([&](hotplug::NotifyClient<void> &e) {
        if (uc_state(const_cast<void *>(e.uc))->display != &d) return;
        ++sent;
        const IOReturn r = tell_hotplug(e, state);
        if (r != kIOReturnSuccess) {
            ++failed;
            last_err = r;
        }
    });
    kpi_IOLockUnlock(g_notify_lock);
    klog("[pectin:hotplug] hot-plug state %llu sent to %u IOMobileFramebuffer client(s), %u failed (last 0x%x)\n",
         static_cast<unsigned long long>(state), sent, failed, static_cast<uint32_t>(last_err));
}

const OSMetaClass *prov_getMetaClass(const void *) noexcept { return g_prov_meta.as_meta(); }
const OSMetaClass *mfb_getMetaClass(const void *) noexcept { return g_mfb_meta.as_meta(); }
const OSMetaClass *mfb_uc_getMetaClass(const void *) noexcept { return g_mfb_uc_meta.as_meta(); }
uint32_t mfb_display_width(const void *self) noexcept { return mfb_display(self).logical_w ? mfb_display(self).logical_w : mfb_display(self).fb.width; }
uint32_t mfb_display_height(const void *self) noexcept { return mfb_display(self).logical_h ? mfb_display(self).logical_h : mfb_display(self).fb.height; }
void mfb_get_display_size(const void *self, uint32_t *w, uint32_t *h) noexcept {
    if (w) *w = mfb_display(self).logical_w ? mfb_display(self).logical_w : mfb_display(self).fb.width;
    if (h) *h = mfb_display(self).logical_h ? mfb_display(self).logical_h : mfb_display(self).fb.height;
}

uint32_t compute_dpi_u32(DisplayState &d) noexcept {
    const uint32_t w = d.logical_w ? d.logical_w : d.fb.width;
    if (d.has_edid && d.edid_mode.width_cm > 0u) {
        const uint32_t dpi = (w * 254u) / (d.edid_mode.width_cm * 100u);
        if (dpi >= 48u && dpi <= 320u) return dpi;
    }
    return 96u;
}

/* Pure-integer IEEE-754 binary32 encoder (-mgeneral-regs-only safe, no FP regs). */
uint32_t u32_to_f32_bits(uint32_t v) noexcept {
    if (v == 0u) return 0u;
    uint32_t msb = 31u;
    while (msb > 0u && ((v >> msb) & 1u) == 0u) --msb;
    const uint32_t exp = msb + 127u;
    uint32_t mant = (msb > 23u) ? (v >> (msb - 23u)) : (v << (23u - msb));
    return (exp << 23) | (mant & 0x7FFFFFu);
}

void dict_set_str(OSDictionary *d, const char *key, const char *val) noexcept {
    if (!d || !key || !val) return;
    if (OSObject *s = kpi_OSString_withCString(val)) {
        kpi_OSDictionary_setObject(d, key, s);
        kpi_OSObject_release(s);
    }
}

void dict_set_u32(OSDictionary *d, const char *key, uint32_t val) noexcept {
    if (!d || !key) return;
    if (OSObject *n = kpi_OSNumber_withNumber(val, 32u)) {
        kpi_OSDictionary_setObject(d, key, n);
        kpi_OSObject_release(n);
    }
}

void dict_set_bool(OSDictionary *d, const char *key, bool val) noexcept {
    if (!d || !key) return;
    /* OSBoolean::withBoolean returns singleton kOSBooleanTrue/False (do not release). */
    if (OSObject *b = kpi_OSBoolean_withBoolean(val)) {
        kpi_OSDictionary_setObject(d, key, b);
    }
}

void dict_set_subdict(OSDictionary *d, const char *key, OSDictionary *sub) noexcept {
    if (!d || !key || !sub) return;
    kpi_OSDictionary_setObject(d, key, reinterpret_cast<const OSObject *>(sub));
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(sub));
}

OSDictionary *make_color_point_dict(uint32_t x16, uint32_t y16, uint32_t gamma16) noexcept {
    OSDictionary *pt = kpi_OSDictionary_withCapacity(3u);
    if (!pt) return nullptr;
    dict_set_u32(pt, "X", x16);
    dict_set_u32(pt, "Y", y16);
    dict_set_u32(pt, "Gamma", gamma16);
    return pt;
}

void add_display_mode(DisplayState &d, uint32_t w, uint32_t h, uint32_t refresh_mhz, bool preferred,
                      const mbox::EdidTiming *dtd = nullptr) noexcept {
    if (w < 640u || w > 4096u || h < 480u || h > 2160u) return;
    // Never hide the active scanout. Check optional modes on initial
    // publication and on later extensions of the same EDID base.
    if (!preferred && dtd && dtd->pclk_hz && !d.on_card()) {
        if ((dtd->flags & mbox::kEdidFlagHasDtd) &&
            !raster_image::fits_vertical({dtd->height, dtd->v_blank, dtd->v_fp, dtd->v_sw})) return;
        if (d.has_edid && !display_guard::permits(dtd->pclk_hz, d.edid_mode.max_tmds_mhz,
                                                  d.edid_mode.scdc_supported)) return;
    }
    if (refresh_mhz < 23000u || refresh_mhz > (d.on_card() ? kCardMaxRefresh : 240000u)) refresh_mhz = 60000u;
    for (uint32_t i = 0; i < d.mode_count; ++i) {
        const uint32_t diff = (d.modes[i].refresh_mhz > refresh_mhz)
            ? (d.modes[i].refresh_mhz - refresh_mhz) : (refresh_mhz - d.modes[i].refresh_mhz);
        if (d.modes[i].width == w && d.modes[i].height == h && diff < 300u) return;
    }
    if (d.mode_count >= kMaxModes) return;
    DisplayModeEntry e{};
    e.timing_id = d.timing_id_base + d.mode_count;
    e.width = w;
    e.height = h;
    e.refresh_mhz = refresh_mhz;
    e.preferred = preferred;
    if (dtd && (dtd->flags & mbox::kEdidFlagHasDtd)) {
        e.h_blank = dtd->h_blank;
        e.h_fp = dtd->h_fp;
        e.h_sw = dtd->h_sw;
        e.v_blank = dtd->v_blank;
        e.v_fp = dtd->v_fp;
        e.v_sw = dtd->v_sw;
        e.pclk_hz = dtd->pclk_hz;
        e.flags = dtd->flags;
        e.vic = dtd->vic;
    }
    d.modes[d.mode_count++] = e;
}

[[gnu::cold, clang::minsize]] void build_display_mode_table(DisplayState &d) noexcept {
    d.mode_count = 0u;
    if (d.dsi_panel) {
        // The panel keeps its timing. Another size is the desktop's, which the GPU scales.
        const dsi::Desktops desktops(bootdev::display_port().panel);
        for (unsigned i = 0; i < desktops.count; ++i)
            add_display_mode(d, desktops.sizes[i].width, desktops.sizes[i].height, d.active_refresh_mhz, i == 0u);
        d.active_timing_id = d.timing_id_base;
        d.active_color_id = kColorIdBase;
        d.logical_w = d.canvas_w = desktops.sizes[0].width;
        d.logical_h = d.canvas_h = desktops.sizes[0].height;
        return;
    }
    const mbox::EdidTiming *pref_dtd = nullptr;
    uint32_t pref_hz = 60000u;
    if (d.kms_active && d.active_kms_timing.width == d.fb.width &&
        d.active_kms_timing.height == d.fb.height && d.active_kms_timing.pclk_hz) {
        pref_dtd = &d.active_kms_timing;
        pref_hz = pref_dtd->refresh_mhz;
    } else if (d.has_edid) {
        if (d.edid_mode.width == d.fb.width && d.edid_mode.height == d.fb.height &&
            d.edid_mode.refresh_mhz >= 23000u) {
            pref_hz = d.edid_mode.refresh_mhz;
        }
        for (uint32_t i = 0; i < d.edid_mode.timing_count; ++i) {
            const auto &t = d.edid_mode.timings[i];
            if (t.width == d.fb.width && t.height == d.fb.height &&
                (!t.pclk_hz || d.on_card() || display_guard::permits(t.pclk_hz, d.edid_mode.max_tmds_mhz,
                                                     d.edid_mode.scdc_supported))) {
                pref_dtd = &t;
                if (t.refresh_mhz >= 23000u) pref_hz = t.refresh_mhz;
                break;
            }
        }
    }
    /* Index 0 (ID timing_id_base) is always the active native/boot resolution. */
    add_display_mode(d, d.fb.width, d.fb.height, pref_hz, true, pref_dtd);
    if (d.fixed_timing) {
        d.active_timing_id = d.timing_id_base;
        d.active_color_id = kColorIdBase;
        d.logical_w = d.fb.width;
        d.logical_h = d.fb.height;
        return;
    }
    /* Add all real EDID timings (resolutions + refresh rates) reported by the monitor. */
    if (d.has_edid && d.edid_mode.timing_count > 0u) {
        for (uint32_t i = 0; i < d.edid_mode.timing_count; ++i) {
            const auto &t = d.edid_mode.timings[i];
            add_display_mode(d, t.width, t.height, t.refresh_mhz, false, &t);
        }
    } else {
        /* Headless fallback modes only when no EDID is available. */
        static constexpr struct { uint32_t w, h; } kFallbackModes[] = {
            {1920u, 1080u}, {1600u, 900u}, {1280u, 720u}, {1024u, 768u},
        };
        for (const auto &m : kFallbackModes) {
            if (m.w <= d.fb.width && m.h <= d.fb.height) {
                add_display_mode(d, m.w, m.h, 60000u, false);
            }
        }
    }
    d.active_timing_id = d.timing_id_base;
    d.active_color_id = d.fb.hdr_white ? kColorIdHdr : kColorIdBase;
    d.logical_w = d.fb.width;
    d.logical_h = d.fb.height;
}

/* macOS sets how bright SDR content is on an HDR display, in 1 / 65536 of 100 nits. In SDR modes the
 * same parameter is a factor of at most one. */
inline constexpr uint64_t kParameterUiScale = 6u;
void set_hdr_white(DisplayState &d, uint64_t scale) noexcept {
    const uint64_t nits = (scale * 100u + 0x8000u) >> 16;
    if (!d.fb_lock) return;
    kpi_IOLockLock(d.fb_lock);
    if (d.fb.hdr_white && nits && nits <= 10000u && nits != d.fb.hdr_white) {
        d.hdr_white = d.fb.hdr_white = static_cast<uint32_t>(nits);
        commit_planes_locked(d, true);
    }
    kpi_IOLockUnlock(d.fb_lock);
}

/* The caller holds g_swaps_lock. */
void tints_changed_locked() noexcept { kpi_IOLockWakeup(g_swaps_lock, &g_tints, false); }

/* PectinMetal then keeps films like this one on the GPU. */
void film_refused(uint32_t sid) noexcept {
    if (!g_swaps_lock) return;
    kpi_IOLockLock(g_swaps_lock);
    g_refused_film = sid;
    tints_changed_locked();
    kpi_IOLockUnlock(g_swaps_lock);
}

/* The desktop and the pointer are converted with one matrix for Night Shift and the color filter, and with the contrast and
 * inversion of Accessibility. The hardware has no matrix that works on linear light. Source `gone`: the client has closed
 * and its colors go with it. */
void set_tint(DisplayState &d, const void *client, tint::Displays::Source source, const tint::Matrix *from,
              uint32_t value = 0u) noexcept {
    if (!g_swaps_lock || !d.fb_lock || d.on_card()) return;
    const uint32_t which = d.secondary ? 1u : 0u;
    const auto id = reinterpret_cast<uintptr_t>(client);
    kpi_IOLockLock(g_swaps_lock);
    const uint64_t now = now_usec();
    const bool changed = source == tint::Displays::gone ? g_tints.leave(which, id, now)
                       : from ? g_tints.give(which, source, *from, id, now) : g_tints.give(which, source, value, id, now);
    if (changed) tints_changed_locked();
    const tint::Colors colors = g_tints.display[which].colors;
    kpi_IOLockUnlock(g_swaps_lock);
    if (!changed) return;
    kpi_IOLockLock(d.fb_lock);
    d.pointer_tint = tint::Light(colors);
    commit_planes_locked(d, true);
    kpi_IOLockUnlock(d.fb_lock);
}

/* This surface is on the screen now, converted with that matrix. 0: nothing is. */
void tint_shown(const DisplayState &d, uint32_t sid, uint32_t id) noexcept {
    if (!g_swaps_lock) return;
    kpi_IOLockLock(g_swaps_lock);
    g_tints.show(d.secondary ? 1u : 0u, sid, id, now_usec());
    tints_changed_locked();
    kpi_IOLockUnlock(g_swaps_lock);
}

bool parse_boot_res_arg(uint32_t &out_w, uint32_t &out_h) noexcept {
    char buf[32]{};
    if (!kpi_PE_parse_boot_argn("pi5_res", buf, static_cast<int>(sizeof(buf) - 1u))) return false;
    uint32_t w = 0u, h = 0u;
    uint32_t i = 0u;
    while (buf[i] >= '0' && buf[i] <= '9') {
        w = w * 10u + static_cast<uint32_t>(buf[i] - '0');
        ++i;
    }
    if (buf[i] != 'x' && buf[i] != 'X') return false;
    ++i;
    while (buf[i] >= '0' && buf[i] <= '9') {
        h = h * 10u + static_cast<uint32_t>(buf[i] - '0');
        ++i;
    }
    if (w < 640u || w > 3840u || h < 480u || h > 2160u) return false;
    out_w = w;
    out_h = h;
    return true;
}

bool alloc_vc_fb_safe(uint32_t w, uint32_t h, mbox::FramebufferInfo &fbi) noexcept {
    /* Allocate single-buffered VideoCore FB so higher resolutions (e.g. 2560x1080 = 10.55 MiB,
     * 2560x1440 = 14.06 MiB) fit inside VideoCore's <16 MiB legacy FB heap and HVS6 two-buffer
     * direct scanout remains active (buffer 1 lives in XNU DRAM). */
    if (!mbox::alloc_framebuffer(w, h, 32u, fbi, false)) return false;
    /* Reject silent firmware fallback (e.g. 640x480 when requesting ultrawide 2560x1080)
     * and guard against any VideoCore FB colliding with EL2 stub @ 0x40080000. */
    if (fbi.width != w || fbi.height != h) return false;
    if (fbi.phys_addr == 0ULL || fbi.size == 0u || (fbi.phys_addr + fbi.size) > 0x40000000ULL) {
        return false;
    }
    return true;
}

void set_boot_console(IOService *platform, PE_Video &video) noexcept {
    if (!g_text_boot) {
        kpi_IOPlatformExpert_setConsoleInfo(platform, &video, kPEGraphicsMode);
        return;
    }
    g_text_console.move(&video, [platform](PE_Video *info, uint32_t operation) {
        kpi_IOPlatformExpert_setConsoleInfo(platform, info, operation);
    });
}

void stop_text_console() noexcept {
    g_text_console.stop([](PE_Video *info, uint32_t operation) {
        if (auto *platform = kpi_IOService_getPlatform())
            kpi_IOPlatformExpert_setConsoleInfo(platform, info, operation);
    });
}

// Not for the text console, which starts on an empty screen.
bool prepare_boot_frame(const DisplayState &d, scanout::Canvas target) noexcept {
    const auto &fb = d.fb;
    const uint64_t bytes = uint64_t(fb.stride) * fb.height;
    if (!d.fb_md || !fb.phys_addr || fb.phys_addr >= kFirmwareLimit ||
        bytes > fb.size || bytes > kFirmwareLimit - fb.phys_addr) return false;
    auto *map = kpi_IOMemoryDescriptor_map(d.fb_md, 0u);
    if (!map) return false;
    const auto *pixels = reinterpret_cast<const uint8_t *>(kpi_IOMemoryMap_getVirtualAddress(map));
    const bool copied = copy_boot_frame({pixels, fb.width, fb.height, fb.stride, bytes}, target);
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(map));
    return copied;
}

// Do not queue a stale hotplug or mode request across another publication.
// Admission spans the outer operation, including the final audio notification.
struct DisplayChange {
    DisplayState &d;
    bool owned;
    explicit DisplayChange(DisplayState &display) noexcept
        : d(display), owned(!__atomic_exchange_n(&d.mode_busy, true, __ATOMIC_ACQUIRE)) {}
    // A client may immediately acquire the display after a connected event.
    // Once released, this object must never clear a later owner's admission.
    void finish() noexcept {
        if (!owned) return;
        owned = false;
        __atomic_store_n(&d.mode_busy, false, __ATOMIC_RELEASE);
        kpi_thread_wakeup_prim(&d.mode_busy, false, kThreadAwakened);
    }
    /* macOS sets its mode the moment it has turned the display on, while the signal is still coming back. An error
     * makes WindowServer give the display up as stuck, and 40 s later the watchdog restarts the desktop.
     * So wait for what is going on, but not past a new mode: the request would be stale. */
    void wait() noexcept {
        const uint32_t generation = __atomic_load_n(&d.fb_generation, __ATOMIC_ACQUIRE);
        uint64_t now_abs = 0, delta_abs = 0;
        kpi_clock_get_uptime(&now_abs);
        kpi_nanoseconds_to_absolutetime(2'000'000'000ull, &delta_abs);
        for (int woken = kThreadAwakened; !owned && woken == kThreadAwakened;) {
            const int waiting = kpi_assert_wait_deadline(&d.mode_busy, 0, now_abs + delta_abs);
            owned = !__atomic_exchange_n(&d.mode_busy, true, __ATOMIC_ACQUIRE);
            if (owned) kpi_thread_wakeup_prim(&d.mode_busy, false, kThreadAwakened); // ends the wait of this thread
            woken = waiting == kThreadWaiting ? kpi_thread_block(nullptr) : waiting;
        }
        if (owned && generation != __atomic_load_n(&d.fb_generation, __ATOMIC_ACQUIRE)) finish();
    }
    ~DisplayChange() { finish(); }
    DisplayChange(const DisplayChange &) = delete;
    DisplayChange &operator=(const DisplayChange &) = delete;
};

enum class ModeChange { Runtime, Boot, AdoptStage1, Hotplug };

// These run once the request is accepted, right before the old output stops.
// The old picture has another row length and would show as noise at the new size.
void before_primary_mode() noexcept {
    hdmi_audio::invalidate_link(g_primary.port);
    if (g_primary.clear_bytes) g_kms_fb0.clear(g_primary.clear_bytes);
}
void before_secondary_mode() noexcept {
    hdmi_audio::invalidate_link(g_secondary.port);
    if (g_secondary.clear_bytes) g_kms_fb1.clear(g_secondary.clear_bytes);
}

/* Native BCM2712 HDMI0/HDMI1 KMS mode switch: allocates/reuses a contiguous XNU DRAM
 * framebuffer (supporting up to 4K 3840x2160 / 4096x2160 without VideoCore's 16 MiB FB cap),
 * reprograms PHY/PLL/SCDC/PV/HVS6 directly, re-arms the hardware cursor & two-buffer scanout,
 * and bumps fb_phys_gen so WindowServer seamlessly re-maps the new scanout geometry. */
[[gnu::cold, clang::minsize]]
bool kms_apply_mode(DisplayState &d, const mbox::EdidTiming &requested,
                    ModeChange change = ModeChange::Runtime, const mbox::EdidMode *incoming = nullptr,
                    const hdmi_kms::ModeSetResult *completed = nullptr) noexcept {
    const bool is_boot = change == ModeChange::Boot || change == ModeChange::AdoptStage1;
    if (d.blocked() || (!completed && !hdmi_kms::is_supported())) return false;
    // Validate the arriving display before allocating or disturbing either
    // output. Paired starts also check both receivers before their first stop.
    const auto *sink = incoming ? incoming : (d.has_edid ? &d.edid_mode : nullptr);
    const bool is_hdmi = !sink || sink->is_hdmi;
    const bool scdc_ok = sink && sink->scdc_supported;
    auto timing = requested;
    // Another display may have taken the place of the one that was shown HDR.
    if (timing.hdr_peak && !(sink && hdr::offer(*sink, timing))) {
        timing.hdr_peak = 0u;
        timing.ycc422 = false;
    }
    if (timing.width < 640u || timing.width > 4096u ||
        timing.height < 480u || timing.height > 2160u || timing.pclk_hz < 25000000u ||
        !display_guard::permits(timing.link_hz(), sink ? sink->max_tmds_mhz : 0u, scdc_ok)) {
        return false;
    }
    const uint32_t stride = (timing.width * 4u + 63u) & ~63u;
    const uint32_t frame_bytes = stride * timing.height;
    if (frame_bytes == 0u || frame_bytes > (36u * 1024u * 1024u)) return false;

    ScanoutStorage &kms_fb = d.secondary ? g_kms_fb1 : g_kms_fb0;
    ScanoutStorage &kms_fb_retired = d.secondary ? g_kms_fb1_retired : g_kms_fb0_retired;
    // The descriptor owns the mapping until the scanout buffer is released.
    ScanoutStorage next_fb{};
    bool allocated_new = false;
    uint64_t target_pa = 0ULL;
    uintptr_t target_va = 0u;
    size_t target_size = 0u;
    IOBufferMemoryDescriptor *target_desc = nullptr;

    // Contiguous memory for a 4K picture is rarely left once macOS runs, so
    // every size that fits uses the buffer reserved at startup.
    if (kms_fb.fits(frame_bytes)) {
        target_pa = kms_fb.phys;
        target_va = kms_fb.pixels;
        target_size = kms_fb.size_bytes;
        target_desc = kms_fb.desc;
    } else {
        if (!next_fb.alloc(frame_bytes, 65536u)) {
            klog("[pectin:kms] DRAM fb%u alloc (%u bytes for %ux%u) failed\n",
                 d.secondary ? 1u : 0u, frame_bytes, timing.width, timing.height);
            return false;
        }
        allocated_new = true;
        target_pa = next_fb.phys;
        target_va = next_fb.pixels;
        target_size = next_fb.size_bytes;
        target_desc = next_fb.desc;
    }

    if (!completed && change == ModeChange::AdoptStage1 && !g_text_boot) {
        auto *pixels = static_cast<uint8_t *>(kpi_IOBufferMemoryDescriptor_getBytesNoCopy(target_desc));
        const bool copied = prepare_boot_frame(d, {pixels, timing.width, timing.height, stride});
        if (copied) cpu_cache_clean_inv(pixels, frame_bytes);
        klog("[pectin:disp] boot frame %ux%u -> %ux%u copied=%u\n",
             d.fb.width, d.fb.height, timing.width, timing.height, copied ? 1u : 0u);
    }

    if (d.present_lock) {
        kpi_IOLockLock(d.present_lock);
        // A GPU job may still draw the old size into this buffer.
        const uint64_t drawing = !is_boot && d.direct_state ? d.direct_seq : 0ULL;
        if (drawing) {
            kpi_IOLockUnlock(d.present_lock);
            v3d::QueueStatus st;
            (void)v3d::wait_seqno(drawing, 1000000ULL, st);
            kpi_IOLockLock(d.present_lock);
        }
    }
    bool cursor_was_ready = false;
    bool was_broken = false;
    if (d.fb_lock) {
        kpi_IOLockLock(d.fb_lock);
        cursor_was_ready = d.hvs_cursor_ready;
        d.hvs_cursor_ready = false;
        was_broken = d.scan_broken;
        d.scan_broken = true;
        kpi_IOLockUnlock(d.fb_lock);
    }

    const uint32_t dlist_slot = list_base(d.secondary);
    hdmi_kms::ModeSetResult res{};
    // A rejected request leaves the previous picture and primary link usable.
    const bool keeps_picture = d.fb.phys_addr == target_pa && d.fb.width == timing.width &&
                               d.fb.height == timing.height &&
                               (d.fb.hdr_white != 0u) == (timing.hdr_peak != 0u);
    d.clear_bytes = is_boot || allocated_new || keeps_picture ? 0u : frame_bytes;
    const auto notify = is_boot ? nullptr : d.secondary ? before_secondary_mode : before_primary_mode;
    if (completed) res = *completed;
    const bool started = completed || hdmi_kms::set_mode(d.port, timing, target_pa, stride, dlist_slot,
                                            is_hdmi, scdc_ok, res, notify);
    if (!started || !res.ok) {
        // Once programming may have started, pin both buffers and block retries.
        const bool uncertain = started || res.waits.checked || res.waits.expired || res.ok;
        if (d.fb_lock) kpi_IOLockLock(d.fb_lock);
        if (uncertain) {
            if (allocated_new) d.held_candidate = next_fb;
            d.hvs_cursor_ready = false;
            d.scan_broken = true;
            __atomic_store_n(&d.kms_uncertain, true, __ATOMIC_RELEASE);
        } else {
            d.hvs_cursor_ready = cursor_was_ready;
            d.scan_broken = was_broken;
        }
        if (d.fb_lock) kpi_IOLockUnlock(d.fb_lock);
        if (d.present_lock) kpi_IOLockUnlock(d.present_lock);
        if (!uncertain && allocated_new) next_fb.release();
        klog("[pectin:kms] HDMI%u unconfirmed=%u checked=%u expired=%u\n",
             d.port, unsigned(uncertain), unsigned(res.waits.checked), unsigned(res.waits.expired));
        return false;
    }

    if (!g_hvs.valid()) (void)g_hvs.map(kHvs6PhysBase, kHvs6MmioSize);
    auto *new_md = reinterpret_cast<IOMemoryDescriptor *>(target_desc);
    kpi_OSObject_retain(reinterpret_cast<const OSObject *>(new_md));

    IOMemoryDescriptor *free_md = nullptr;
    IOMemoryMap *free_map = nullptr;
    ScanoutStorage free_kms{};
    ScanoutStorage free_scan{};

    if (d.fb_lock) kpi_IOLockLock(d.fb_lock);
    free_md = d.fb_md_retired;
    free_map = d.fb_map_retired;
    d.fb_md_retired = d.fb_md;
    d.fb_map_retired = d.fb_map;

    if (allocated_new) {
        free_kms = kms_fb_retired;
        kms_fb_retired = kms_fb;
        kms_fb = next_fb;
    }

    d.fb = {target_pa, timing.width, timing.height, stride, static_cast<uint32_t>(target_size),
            timing.hdr_peak ? d.hdr_white : 0u};
    d.fb_md = new_md;
    d.fb_map = nullptr;
    d.fb_pixels = reinterpret_cast<uint8_t *>(target_va);
    d.fb_frame_bytes = frame_bytes;
    d.fb_double_buffered = false;
    d.fb_back_idx = 0u;
    d.fb_is_firmware = true;
    __atomic_store_n(&d.fb_dram, true, __ATOMIC_RELEASE);
    d.kms_active = true;
    d.signal = DisplayState::Signal::on;
    d.active_kms_timing = timing;
    d.active_refresh_mhz = timing.refresh_mhz;

    g_hvs_d0 = res.hvs_d0;
    d.hvs_ch = d.port;
    d.hvs_orig_dl = dlist_slot;
    d.scan_layout = {};
    d.desktop_area = {};
    d.hvs_active_slot = dlist_slot;
    for (uint32_t i = 0u; i < 8u; ++i) d.hvs_primary[i] = res.hvs_primary[i];

    free_scan = d.retired_scan;
    d.retired_scan = ScanoutStorage{};
    if (d.scan1.valid() && d.scan1.size_bytes < static_cast<size_t>(frame_bytes)) {
        d.retired_scan = d.scan1;
        d.scan1 = ScanoutStorage{};
    }
    d.scan_front = 0u;
    d.scan_stats.settle();
    d.scan_pending = false;
    d.scan_broken = false;
    d.present_failed = false;
    d.rejected_presents = 0u;
    d.direct_state = 0u;
    d.conversions.invalid = true;
    d.direct_shown = 0u;
    tint_shown(d, 0u, 0u);

    if (d.cursor_memory.valid()) {
        load_filter(d); // the first output after a start without a monitor
        if (!d.secondary && g_film.layers.forget()) film_ended_locked();
        // A power-off refused while nothing was plugged in is still noted here, and macOS never undoes it.
        if (change == ModeChange::Hotplug) d.blanked = false;
        d.hvs_cursor_ready = true;
        commit_planes_locked(d, true); // HDR has other pixels for the pointer
    }
    ++d.fb_phys_gen;
    ++d.fb_generation;
    if (d.fb_lock) kpi_IOLockUnlock(d.fb_lock);
    if (d.present_lock) kpi_IOLockUnlock(d.present_lock);
    if (g_notify_lock) {
        kpi_IOLockLock(g_notify_lock);
        sync_vsync_irq_mask_locked();
        kpi_IOLockUnlock(g_notify_lock);
    }
    if (!d.secondary) give_back_pictures();

    free_scan.release();
    free_kms.release();
    if (free_map) kpi_OSObject_release(reinterpret_cast<const OSObject *>(free_map));
    if (free_md) kpi_OSObject_release(reinterpret_cast<const OSObject *>(free_md));

    if (g_prov_instance) {
        auto *prov = static_cast<IOService *>(g_prov_instance);
        if (!d.secondary) {
            kpi_IORegistryEntry_setPropU64(prov, "width", d.fb.width, 32u);
            kpi_IORegistryEntry_setPropU64(prov, "height", d.fb.height, 32u);
            kpi_IORegistryEntry_setPropU64(prov, "stride", d.fb.stride, 32u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsFbPa", d.fb.phys_addr, 64u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsCh0Ctrl", res.hvs_ctrl0, 32u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsPriW1", d.hvs_primary[1], 32u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsPriW3", d.hvs_primary[3], 32u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinKmsPclkKHz", res.pclk_hz / 1000u, 32u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinKmsRefreshMHz", d.active_refresh_mhz, 32u);
            if (d.hvs_cursor_ready) {
                kpi_IORegistryEntry_setPropU64(prov, "PectinHvsFail", 0u, 32u);
                kpi_IORegistryEntry_setPropU64(prov, "PectinHvsCursorReady", 1u, 32u);
            }
        } else {
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsSecFbPa", d.fb.phys_addr, 64u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinHvsSecCtrl", res.hvs_ctrl0, 32u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinKmsSecPclkKHz", res.pclk_hz / 1000u, 32u);
            kpi_IORegistryEntry_setPropU64(prov, "PectinKmsSecRefreshMHz", d.active_refresh_mhz, 32u);
            if (d.hvs_cursor_ready) {
                kpi_IORegistryEntry_setPropU64(prov, "PectinHvsSecCursorReady", 1u, 32u);
            }
        }
    }
    // A single-display hotplug still has the outgoing EDID here. Its caller
    // reconnects audio only after publishing the newly acquired bytes.
    if (change == ModeChange::Runtime && d.has_edid && __atomic_load_n(&d.digital_out_state, __ATOMIC_ACQUIRE) != 0u &&
        !addon_of(d).holds) {
        hdmi_audio::reconnect_sink(d.port, d.edid_raw, d.edid_len, d.edid_mode.monitor_name);
    }
    return true;
}

/* IOMobileFramebufferSetDigitalOutMode (sel=23) passes (color_id, timing_id).
 * Also accept (timing_id, color_id) if a caller swaps the argument order. */
IOReturn apply_digital_out_mode(DisplayState &d, uint32_t arg0, uint32_t arg1) noexcept {
    DisplayChange admission(d);
    admission.wait();
    if (!admission.owned) return kIOReturnBusy;
    if (d.blocked()) return kIOReturnIOError;
    uint32_t color_id = arg0;
    uint32_t timing_id = arg1;
    const DisplayModeEntry *chosen = nullptr;
    for (uint32_t i = 0; i < d.mode_count; ++i) {
        if (d.modes[i].timing_id == timing_id) {
            chosen = &d.modes[i];
            break;
        }
    }
    if (!chosen) {
        for (uint32_t i = 0; i < d.mode_count; ++i) {
            if (d.modes[i].timing_id == arg0) {
                chosen = &d.modes[i];
                timing_id = arg0;
                color_id = arg1;
                break;
            }
        }
    }
    if (!chosen) {
        klog("[pectin:disp] set_digital_out_mode(0x%x, 0x%x) -> not found (modes=%u)\n",
             arg0, arg1, d.mode_count);
        return kIOReturnBadArgument;
    }

    if (d.fixed_timing && !d.dsi_panel && (chosen->width != d.fb.width || chosen->height != d.fb.height)) {
        return kIOReturnUnsupported;
    }

    /* Native BCM2712 HDMI KMS hardware modeset whenever resolution or refresh rate changes. */
    const uint32_t hz_diff = (chosen->refresh_mhz > d.active_refresh_mhz)
        ? (chosen->refresh_mhz - d.active_refresh_mhz)
        : (d.active_refresh_mhz - chosen->refresh_mhz);
    if (d.on_card()) resize_card_display(d, chosen->width, chosen->height, chosen->refresh_mhz);
    const bool wants_hdr = color_id == kColorIdHdr;
    mbox::EdidTiming probe{};
    probe.pclk_hz = chosen->pclk_hz;
    if (wants_hdr && !(d.has_edid && hdr::offer(d.edid_mode, probe))) return kIOReturnUnsupported;
    const bool need_kms = !d.fixed_timing && !d.on_card() && hdmi_kms::is_supported() &&
                          (chosen->width != d.fb.width || chosen->height != d.fb.height || hz_diff >= 500u ||
                           (color_id != 0u && (d.fb.hdr_white != 0u) != wants_hdr));
    if (need_kms) {
        mbox::EdidTiming t;
        mem_zero(&t, sizeof(t));
        bool have_timing = false;
        if ((chosen->flags & mbox::kEdidFlagHasDtd) &&
            chosen->pclk_hz >= 25000000u && chosen->pclk_hz <= 600000000u &&
            chosen->h_blank > (chosen->h_fp + chosen->h_sw) &&
            chosen->v_blank > (chosen->v_fp + chosen->v_sw)) {
            t.width = chosen->width;
            t.height = chosen->height;
            t.refresh_mhz = chosen->refresh_mhz;
            t.h_blank = chosen->h_blank;
            t.h_fp = chosen->h_fp;
            t.h_sw = chosen->h_sw;
            t.v_blank = chosen->v_blank;
            t.v_fp = chosen->v_fp;
            t.v_sw = chosen->v_sw;
            t.pclk_hz = chosen->pclk_hz;
            t.flags = chosen->flags;
            t.vic = chosen->vic;
            have_timing = true;
        } else {
            mbox::compute_cvt_rb_timing(
                chosen->width, chosen->height, (chosen->refresh_mhz + 500u) / 1000u, t);
            have_timing = (t.pclk_hz >= 25000000u && t.pclk_hz <= 600000000u);
        }
        t.hdr_peak = probe.hdr_peak;
        t.ycc422 = probe.ycc422;
        if (have_timing && display_guard::permits(t.link_hz(), d.has_edid ? d.edid_mode.max_tmds_mhz : 0u,
                                                  d.has_edid && d.edid_mode.scdc_supported)) {
            if (!kms_apply_mode(d, t)) return kIOReturnIOError;
        } else return kIOReturnUnsupported;
    }

    if (d.fb_lock) kpi_IOLockLock(d.fb_lock);
    const bool size_changed = (d.logical_w != chosen->width || d.logical_h != chosen->height);
    d.logical_w = chosen->width;
    d.logical_h = chosen->height;
    d.canvas_w = chosen->width;
    d.canvas_h = chosen->height;
    d.active_timing_id = chosen->timing_id;
    if (color_id != 0u) d.active_color_id = color_id;
    ++d.fb_generation;
    if (size_changed) ++d.fb_phys_gen;
    if (d.mfb_instance) {
        *reinterpret_cast<uint32_t *>(static_cast<uint8_t *>(d.mfb_instance) + 0x1bf0u) = d.logical_w;
        *reinterpret_cast<uint32_t *>(static_cast<uint8_t *>(d.mfb_instance) + 0x1bf4u) = d.logical_h;
        auto *mfb = static_cast<IOService *>(d.mfb_instance);
        kpi_IORegistryEntry_setPropU64(mfb, "DisplayWidth", d.logical_w, 32u);
        kpi_IORegistryEntry_setPropU64(mfb, "DisplayHeight", d.logical_h, 32u);
        kpi_IORegistryEntry_setPropU64(mfb, "canvas-width", d.logical_w, 32u);
        kpi_IORegistryEntry_setPropU64(mfb, "canvas-height", d.logical_h, 32u);
        kpi_IORegistryEntry_setPropU64(mfb, "DPTimingModeId", d.active_timing_id, 32u);
        kpi_IORegistryEntry_setPropU64(mfb, "DPColorModeId", d.active_color_id, 32u);
        kpi_IORegistryEntry_setPropU64(mfb, "DisplayRefreshMHz", chosen->refresh_mhz, 32u);
    }
    if (d.fb_lock) kpi_IOLockUnlock(d.fb_lock);
    klog("[pectin:disp] set_digital_out_mode(timing=%u, color=%u) -> %ux%u@%u.%03uHz (phys %ux%u@%u.%03uHz gen=%u)\n",
         d.active_timing_id, d.active_color_id, d.logical_w, d.logical_h,
         chosen->refresh_mhz / 1000u, chosen->refresh_mhz % 1000u,
         d.fb.width, d.fb.height, d.active_refresh_mhz / 1000u, d.active_refresh_mhz % 1000u,
         d.fb_generation);
    return kIOReturnSuccess;
}

[[gnu::cold, clang::minsize]] void publish_iomfb_display_attributes(DisplayState &d, IOService *mfb) noexcept {
    if (!mfb) return;

    const bool panel = d.has_edid && d.edid_mode.native_w >= 640u && d.edid_mode.native_h >= 480u;
    const uint32_t nat_w = panel ? d.edid_mode.native_w : (d.has_edid && d.edid_mode.width >= 640u) ? d.edid_mode.width : d.fb.width;
    const uint32_t nat_h = panel ? d.edid_mode.native_h : (d.has_edid && d.edid_mode.height >= 480u) ? d.edid_mode.height : d.fb.height;
    const uint32_t w_cm  = (d.has_edid && d.edid_mode.width_cm > 0u) ? d.edid_mode.width_cm : 53u;
    const uint32_t h_cm  = (d.has_edid && d.edid_mode.height_cm > 0u) ? d.edid_mode.height_cm : 30u;
    const auto &dsi = bootdev::display_port().panel;

    /* 1. DisplayAttributes dictionary (matching AppleParavirtDisplay::createDisplayAttributes) */
    if (OSDictionary *disp_attr = kpi_OSDictionary_withCapacity(12u)) {
        if (OSDictionary *prod = d.dsi_panel ? kpi_OSDictionary_withCapacity(1u) : nullptr) {
            dict_set_str(prod, "ProductName", "DSI Display");
            dict_set_subdict(disp_attr, "ProductAttributes", prod);
        } else if ((prod = kpi_OSDictionary_withCapacity(6u))) {
            dict_set_str(prod, "ManufacturerID",
                         (d.has_edid && d.edid_mode.manufacturer[0]) ? d.edid_mode.manufacturer : "RPI");
            /* The only one that QuartzCore reads, for CGDisplayVendorNumber and the override files. */
            if (d.has_edid) dict_set_u32(prod, "LegacyManufacturerID", (uint32_t{d.edid_raw[8]} << 8) | d.edid_raw[9]);
            if (d.has_edid && d.edid_mode.serial_text[0]) dict_set_str(prod, "AlphanumericSerialNumber", d.edid_mode.serial_text);
            dict_set_u32(prod, "ProductID",
                         (d.has_edid && d.edid_mode.product_id) ? d.edid_mode.product_id : 0x2712u);
            dict_set_u32(prod, "SerialNumber",
                         (d.has_edid && d.edid_mode.serial_number) ? d.edid_mode.serial_number : 1u);
            dict_set_str(prod, "ProductName",
                         (d.has_edid && d.edid_mode.monitor_name[0]) ? d.edid_mode.monitor_name : "HDMI Display");
            dict_set_u32(prod, "WeekOfManufacture",
                         d.has_edid ? d.edid_mode.week_of_manufacture : 1u);
            dict_set_u32(prod, "YearOfManufacture",
                         (d.has_edid && d.edid_mode.year_of_manufacture >= 1990u)
                             ? d.edid_mode.year_of_manufacture : 2025u);
            dict_set_subdict(disp_attr, "ProductAttributes", prod);
        }

        /* The display's own colors (16.16). sRGB when it reports none or impossible ones. */
        static constexpr uint32_t kSrgb[8] = {41943u, 21627u, 19661u, 39322u, 9830u, 3932u, 20493u, 21561u};
        const auto &m = d.edid_mode;
        const uint32_t reported[8] = {m.red_x, m.red_y, m.green_x, m.green_y, m.blue_x, m.blue_y, m.white_x, m.white_y};
        bool own_colors = d.has_edid && m.red_x > m.green_x && m.green_y > m.blue_y;
        for (const uint32_t v : reported) own_colors = own_colors && v != 0u;
        const uint32_t *const c = own_colors ? reported : kSrgb;

        if (OSDictionary *chroma = kpi_OSDictionary_withCapacity(3u)) {
            dict_set_subdict(chroma, "Red",   make_color_point_dict(c[0], c[1], 0x10000u));
            dict_set_subdict(chroma, "Green", make_color_point_dict(c[2], c[3], 0x10000u));
            dict_set_subdict(chroma, "Blue",  make_color_point_dict(c[4], c[5], 0x10000u));
            dict_set_subdict(disp_attr, "Chromaticity", chroma);
        }
        dict_set_subdict(disp_attr, "DefaultWhitePoint", make_color_point_dict(c[6], c[7], 0x10000u));
        dict_set_bool(disp_attr, "DefaultColorSpaceIsSRGB", !own_colors || (m.features & 0x04u) != 0u);
        dict_set_bool(disp_attr, "SupportsStandby", true);
        const bool hdr = d.has_edid && m.is_hdmi && m.hdr.ready() && hdmi_kms::is_supported() && !d.fixed_timing;
        dict_set_bool(disp_attr, "SupportsPQEOTF", hdr);
        dict_set_bool(disp_attr, "SupportsBT2020YCC", hdr);
        dict_set_bool(disp_attr, "SupportsHDRStaticMetadataType1", hdr);
        if (OSDictionary *light = hdr && m.hdr.peak ? kpi_OSDictionary_withCapacity(3u) : nullptr) {
            const uint32_t peak = hdr::nits(m.hdr.peak) << 16;   /* 16.16 */
            dict_set_u32(light, "Max", peak);
            dict_set_u32(light, "MaxFrameAverage", m.hdr.average ? hdr::nits(m.hdr.average) << 16 : 0u);
            dict_set_u32(light, "Min", static_cast<uint32_t>(uint64_t{peak} * m.hdr.darkest * m.hdr.darkest / 6502500u));
            dict_set_subdict(disp_attr, "Luminance", light);
        }
        dict_set_u32(disp_attr, "ContinuousFrequencySupport", 0u);
        if (!d.dsi_panel || (dsi.width_mm && dsi.height_mm)) {
            dict_set_u32(disp_attr, "MaxHorizontalImageSize", d.dsi_panel ? (dsi.width_mm + 5u) / 10u : w_cm);
            dict_set_u32(disp_attr, "MaxVerticalImageSize", d.dsi_panel ? (dsi.height_mm + 5u) / 10u : h_cm);
        }
        dict_set_u32(disp_attr, "NativeFormatHorizontalPixels", nat_w);
        dict_set_u32(disp_attr, "NativeFormatVerticalPixels", nat_h);
        dict_set_u32(disp_attr, "PreciseAspectRatio",
                     nat_h ? static_cast<uint32_t>((static_cast<uint64_t>(nat_w) << 16) / nat_h) : 0x1C71Cu);

        kpi_IORegistryEntry_setPropObj(mfb, "DisplayAttributes", reinterpret_cast<OSObject *>(disp_attr));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(disp_attr));
    }

    /* 2. Transport dictionary */
    if (OSDictionary *transport = kpi_OSDictionary_withCapacity(2u)) {
        dict_set_str(transport, "Upstream", d.dsi_panel ? "DSI" : "HDMI");
        dict_set_str(transport, "Downstream", d.dsi_panel ? "DSI" : "HDMI");
        kpi_IORegistryEntry_setPropObj(mfb, "Transport", reinterpret_cast<OSObject *>(transport));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(transport));
    }

    /* 3. IOMFBMaxSrcPixels & IOMFBScalingLimits
     * Match real Apple Silicon IOMobileFramebufferShim units: MinScaleFraction=2 (0.5x downscale,
     * unlocking 2x Retina HiDPI scaled modes) and MaxScale=4 (4x upscale), capped at V3D 7.1.7's
     * 4096px max 2D texture width so every HiDPI canvas stays GPU-accelerated.
     * macOS keeps a layer on the GPU if either side is longer than the smaller of the two buffer sizes. */
    if (OSDictionary *max_src = kpi_OSDictionary_withCapacity(6u)) {
        dict_set_u32(max_src, "MaxSrcBufferWidth", 4096u);
        dict_set_u32(max_src, "MaxSrcBufferHeight", film::max_width);
        dict_set_u32(max_src, "MaxSrcRectWidth", 4096u);
        dict_set_u32(max_src, "MaxSrcRectTotal", 4096u * 2560u);
        dict_set_u32(max_src, "IOMFBMaxCompressedSizeInBytes", 0u);
        dict_set_u32(max_src, "IOMFBCompressionSupport", 0u);
        kpi_IORegistryEntry_setPropObj(mfb, "IOMFBMaxSrcPixels", reinterpret_cast<OSObject *>(max_src));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(max_src));
    }
    if (OSDictionary *scale_lim = kpi_OSDictionary_withCapacity(4u)) {
        dict_set_u32(scale_lim, "RGBLayer_MinScaleFraction", 2u);
        dict_set_u32(scale_lim, "RGBLayer_MaxScale", cursor::max_scale);
        dict_set_u32(scale_lim, "YUVLayer_MinScaleFraction", 2u);
        dict_set_u32(scale_lim, "YUVLayer_MaxScale", 4u);
        kpi_IORegistryEntry_setPropObj(mfb, "IOMFBScalingLimits", reinterpret_cast<OSObject *>(scale_lim));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(scale_lim));
    }

    /* 4. ColorElements & TimingElements via Apple's IOAVFamily (matching AppleParavirtDisplay) */
    const int av_rc = kpi_OSKextLoadKextWithIdentifier("com.apple.iokit.IOAVFamily");
    const bool has_ioav =
        (av_rc == 0) &&
        (*reinterpret_cast<const volatile uint64_t *>(&kpi_gMetaClass_IOAVVideoTimingElement) != 0ULL) &&
        (*reinterpret_cast<const volatile uint64_t *>(&kpi_gMetaClass_IOAVVideoColorElement) != 0ULL);
    if (!has_ioav) {
        klog("[pectin:disp] IOAVFamily load rc=0x%x (skipping TimingElements/ColorElements)\n", av_rc);
        return;
    }

    const auto add_colors = [](OSArray *to, uint32_t id, uint32_t depth, uint32_t eotf, uint32_t colorimetry,
                               uint32_t encoding = 0u, uint32_t range = 0u) {
        IOAVVideoColorElement *ce = to ? kpi_IOAVVideoColorElement_withCapabilities(
            2u, depth, encoding, range, eotf, colorimetry, false, nullptr, nullptr, nullptr, nullptr) : nullptr;
        if (!ce) return;
        auto *raw = reinterpret_cast<uint8_t *>(ce);
        *reinterpret_cast<uint64_t *>(raw + 0x10u) = id;
        *reinterpret_cast<uint32_t *>(raw + 0x18u) = id;
        kpi_OSArray_setObject(to, reinterpret_cast<const OSObject *>(ce));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(ce));
    };
    /* The names behind the numbers are in IOKit's _IOAVVideo...String functions. Colorimetry 10 = sRGB,
     * 9 = BT.2020 RGB, 7 = BT.2020 YCbCr. EOTF 2 = PQ. Encoding 2 = YCbCr 4:2:2. Range 1 = limited.
     * A resolution lists the HDR colors only when they fit through the cable: macOS does not check that. */
    enum : unsigned { kSdr, kHdr422, kHdrRgb, kColorLists };
    const auto colors_of = [&](const DisplayModeEntry &m) -> unsigned {
        mbox::EdidTiming t{};
        t.pclk_hz = m.pclk_hz;
        if (!d.has_edid || d.fixed_timing || !hdmi_kms::is_supported() || !hdr::offer(d.edid_mode, t)) return kSdr;
        return t.ycc422 ? kHdr422 : kHdrRgb;
    };
    OSArray *colors[kColorLists];
    for (auto &list : colors) {
        list = kpi_OSArray_withCapacity(2u);
        add_colors(list, kColorIdBase, 8u, 0u, 10u);
    }
    add_colors(colors[kHdrRgb], kColorIdHdr, 10u, 2u, 9u);
    add_colors(colors[kHdr422], kColorIdHdr, 10u, 2u, 7u, 2u, 1u);
    unsigned best = kSdr;

    OSArray *timing_arr = kpi_OSArray_withCapacity(d.mode_count ? d.mode_count : 1u);
    OSArray *pref_arr = kpi_OSArray_withCapacity(1u);
    if (timing_arr) {
        for (uint32_t i = 0; i < d.mode_count; ++i) {
            const auto &m = d.modes[i];
            const uint32_t refresh_16_16 =
                static_cast<uint32_t>((static_cast<uint64_t>(m.refresh_mhz) << 16) / 1000ULL);
            const bool has_dtd = (m.flags & mbox::kEdidFlagHasDtd) != 0u &&
                                 m.h_blank > (m.h_fp + m.h_sw) && m.v_blank > (m.v_fp + m.v_sw);
            const uint32_t h_fp = has_dtd ? m.h_fp : 48u;
            const uint32_t h_sw = has_dtd ? m.h_sw : 32u;
            const uint32_t h_bp = has_dtd ? static_cast<uint32_t>(m.h_blank - m.h_fp - m.h_sw) : 80u;
            const uint32_t v_fp = has_dtd ? m.v_fp : 3u;
            const uint32_t v_sw = has_dtd ? m.v_sw : 5u;
            const uint32_t v_bp = has_dtd ? static_cast<uint32_t>(m.v_blank - m.v_fp - m.v_sw) : 23u;
            const uint32_t h_total = m.width + h_fp + h_sw + h_bp;
            const uint32_t v_total = m.height + v_fp + v_sw + v_bp;
            const uint32_t pclk_hz = (has_dtd && m.pclk_hz > 0u) ? m.pclk_hz : static_cast<uint32_t>(
                (static_cast<uint64_t>(h_total) * v_total * m.refresh_mhz) / 1000ULL);
            IOAVVideoTimingData td;
            mem_zero(&td, sizeof(td));
            auto *tw = reinterpret_cast<uint32_t *>(&td);
            tw[0]  = 0u;      /* interlaced = false */
            tw[1]  = h_total;
            tw[2]  = m.width;
            tw[3]  = h_sw;
            tw[4]  = h_bp;
            tw[5]  = h_fp;
            tw[6]  = static_cast<uint32_t>((static_cast<uint64_t>(v_total) * refresh_16_16) / 1000ULL);
            tw[7]  = (!has_dtd || (m.flags & mbox::kEdidFlagHPos)) ? 1u : 0u;
            tw[8]  = 0u;      /* h_pixel_rep */
            tw[9]  = v_total;
            tw[10] = m.height;
            tw[11] = v_sw;
            tw[12] = v_bp;
            tw[13] = v_fp;
            tw[14] = refresh_16_16;
            tw[15] = (has_dtd && (m.flags & mbox::kEdidFlagVPos)) ? 1u : 0u;
            tw[16] = 0u;      /* v_pixel_rep */
            tw[17] = pclk_hz;
            if (d.has_edid)
                tw[19] = uint32_t(d.edid_mode.scan.timing((m.flags & mbox::kEdidFlagPreferred) != 0u, m.vic));
            IOAVVideoTimingElement *te = kpi_IOAVVideoTimingElement_withData(&td, 2u, 4u);
            if (!te) continue;
            auto *raw = reinterpret_cast<uint8_t *>(te);
            *reinterpret_cast<uint64_t *>(raw + 0x10u) = m.timing_id;
            *reinterpret_cast<uint32_t *>(raw + 0x18u) = 1000u - i;
            if (m.preferred) {
                kpi_IOAVVideoTimingElement_setIsPreferred(te, true);
                if (pref_arr) kpi_OSArray_setObject(pref_arr, reinterpret_cast<const OSObject *>(te));
            }
            const unsigned shown = colors_of(m);
            if (shown > best) best = shown;
            if (OSArray *list = colors[shown]) kpi_IOAVVideoTimingElement_setColorElements(te, list);
            kpi_OSArray_setObject(timing_arr, reinterpret_cast<const OSObject *>(te));
            kpi_OSObject_release(reinterpret_cast<const OSObject *>(te));
        }
        kpi_IORegistryEntry_setPropObj(mfb, "TimingElements", reinterpret_cast<OSObject *>(timing_arr));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(timing_arr));
    }
    if (OSArray *all = colors[best])
        kpi_IORegistryEntry_setPropObj(mfb, "ColorElements", reinterpret_cast<OSObject *>(all));
    if (pref_arr) {
        kpi_IORegistryEntry_setPropObj(mfb, "PreferredTimingElements", reinterpret_cast<OSObject *>(pref_arr));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(pref_arr));
    }
    for (OSArray *list : colors)
        if (list) kpi_OSObject_release(reinterpret_cast<const OSObject *>(list));
    klog("[pectin:disp] Published DisplayAttributes + %u TimingElements + ColorElements (IOAVFamily OK)\n",
         d.mode_count);
}

/* Geometry, EDID and mode properties of the IOMFB node (at registration and after a hot-plug
 * reconfiguration; WindowServer re-reads them when it gets the hot-plug callout). */
[[gnu::cold, clang::minsize]] void publish_mode_properties(DisplayState &d, IOService *mfb) noexcept {
    if (!mfb) return;
    /* IOMobileFramebufferLegacy cached width/height fields at +0x1bf0/+0x1bf4 */
    *reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(mfb) + 0x1bf0u) = d.logical_w;
    *reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(mfb) + 0x1bf4u) = d.logical_h;
    kpi_IORegistryEntry_setPropU64(mfb, "DisplayWidth", d.logical_w, 32u);
    kpi_IORegistryEntry_setPropU64(mfb, "DisplayHeight", d.logical_h, 32u);
    kpi_IORegistryEntry_setPropU64(mfb, "canvas-width", d.logical_w, 32u);
    kpi_IORegistryEntry_setPropU64(mfb, "canvas-height", d.logical_h, 32u);
    kpi_IORegistryEntry_setPropU64(mfb, "DPTimingModeId", d.active_timing_id, 32u);
    kpi_IORegistryEntry_setPropU64(mfb, "DPColorModeId", d.active_color_id, 32u);
    kpi_IORegistryEntry_setPropU64(mfb, "DisplayCount", g_display_count, 32u);
    kpi_IORegistryEntry_setPropBool(mfb, "PectinDoubleBuffered", d.fb_double_buffered);
    if (d.dsi_panel) {
        kpi_IORegistryEntry_setPropU64(mfb, "DisplayNativeWidth", d.fb.width, 32u);
        kpi_IORegistryEntry_setPropU64(mfb, "DisplayNativeHeight", d.fb.height, 32u);
        kpi_IORegistryEntry_setPropU64(mfb, "DisplayRefreshMHz", d.active_refresh_mhz, 32u);
    }
    if (d.has_edid) {
        kpi_IORegistryEntry_setPropU64(mfb, "DisplayNativeWidth", d.edid_mode.width, 32u);
        kpi_IORegistryEntry_setPropU64(mfb, "DisplayNativeHeight", d.edid_mode.height, 32u);
        kpi_IORegistryEntry_setPropU64(mfb, "DisplayRefreshMHz", d.edid_mode.refresh_mhz, 32u);
        const uint32_t edid_bytes = d.edid_mode.blocks ? d.edid_mode.blocks * 128u : (d.edid_len >= 256u) ? 256u : 128u;
        if (OSData *edid_data = kpi_OSData_withBytes(d.edid_mode.blocks ? mbox::full_edid(d.port) : d.edid_raw, edid_bytes)) {
            kpi_IORegistryEntry_setPropObj(mfb, "IODisplayEDID", reinterpret_cast<OSObject *>(edid_data));
            kpi_OSObject_release(reinterpret_cast<const OSObject *>(edid_data));
        }
    }
    publish_iomfb_display_attributes(d, mfb);
}
uint32_t mfb_get_framebuffer_id(const void *self) noexcept { return mfb_display(self).mfb_display_id; }
OSObject *alloc_null(const OSMetaClass *) noexcept { return nullptr; }
void dtor_noop(void *) noexcept {}

template <typename Ret, typename... Args>
inline Ret vcall(void *obj, uint32_t slot, Args... args) noexcept {
    auto *vt = *reinterpret_cast<uint64_t **>(obj);
    using Fn = Ret (*)(void *, Args...);
    return reinterpret_cast<Fn>(vt[slot])(obj, args...);
}

IOSurfaceRoot *get_surface_root() noexcept {
    if (g_surface_root) return g_surface_root;
    OSDictionary *match = kpi_IOService_serviceMatching("IOSurfaceRoot", nullptr);
    if (!match) return nullptr;
    IOService *svc = kpi_IOService_copyMatchingService(match);
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(match));
    if (svc) {
        g_surface_root = reinterpret_cast<IOSurfaceRoot *>(svc);
    }
    return g_surface_root;
}

void wake_monitor_watch() noexcept {
    __atomic_store_n(&g_hpd_irq_pending, true, __ATOMIC_RELEASE);
    kpi_thread_wakeup_prim(&g_hpd_irq_pending, false, kThreadAwakened);
}

bool set_display_blank(DisplayState &d, bool blank) noexcept {
    if (d.on_card()) {   // the add-on asks, see addon_off()
        __atomic_store_n(&d.blanked, blank, __ATOMIC_RELEASE);
        return true;
    }
    bool hvs_blanked = false, dsi_blanked = false;
    if (d.fb_lock) {
        kpi_IOLockLock(d.fb_lock);
        d.blanked = blank;
        if (d.dsi_panel) {
            dsi_blanked = !d.blocked() && dsi::blank(blank);
        } else if (d.hvs_cursor_ready && d.cursor_memory.valid()) {
            commit_planes_locked(d);
            hvs_blanked = true;
        }
        kpi_IOLockUnlock(d.fb_lock);
    }
    if (!blank && g_swaps_lock) {   // the matrix may have changed while it was off
        kpi_IOLockLock(g_swaps_lock);
        tints_changed_locked();
        kpi_IOLockUnlock(g_swaps_lock);
    }
    if (d.dsi_panel) return dsi_blanked;
    if (d.kms_active) {
        wake_monitor_watch();
        return true;
    }
    const bool mbox_ok = dual_displays_published()
        ? mbox::blank_screen_on_display(d.firmware_index, blank)
        : mbox::blank_screen(blank);
    return hvs_blanked || mbox_ok;
}

/* =========================================================================
 * Framebuffer user client virtual methods
 * ========================================================================= */
// The connection is closed and its lock held, so no other picture can come.
void forget_film(DisplayState &d, const void *client) noexcept {
    if (d.secondary || !d.fb_lock) return;
    kpi_IOLockLock(d.fb_lock);
    if (g_film.client == client && g_film.layers.forget()) {
        film_ended_locked();
        commit_planes_locked(d);
    }
    kpi_IOLockUnlock(d.fb_lock);
}

void mfb_uc_dtor_d1(void *self) noexcept {
    auto *st = uc_state(self);
    auto &d = st->display ? *st->display : g_primary;
    notify_forget(self);
    if (IOLock *lk = st->lock) {
        kpi_IOLockLock(lk);
        st->closed = true;
        forget_film(d, st);
        if (!st->powered) {
            st->powered = true;
            (void)set_display_blank(d, false);
        }
        st->lock = nullptr;
        kpi_IOLockUnlock(lk);
        kpi_IOLockFree(lk);
    }
    if (g_mfb_uc_base_dtor) g_mfb_uc_base_dtor(self);
}

void mfb_uc_dtor_d0(void *self) noexcept {
    mfb_uc_dtor_d1(self);
    kpi_IOFreeData(self, kUcInstanceSize);
}

bool mfb_uc_initWithTask4(void *self, task_t task, void *security, uint32_t type,
                          OSDictionary *props) noexcept {
    if (!kpi_IOUserClient_initWithTask4(self, task, security, type, props)) return false;
    auto *st = uc_state(self);
    mem_zero(st, sizeof(*st));
    st->owner = task;
    st->lock = kpi_IOLockAlloc();
    st->powered = true;
    st->background = 0xff000000u;
    return st->lock != nullptr;
}

IOReturn mfb_uc_clientClose(void *self) noexcept {
    auto *st = uc_state(self);
    auto &d = st->display ? *st->display : g_primary;
    notify_forget(self);
    if (st->lock) {
        kpi_IOLockLock(st->lock);
        st->closed = true;
        forget_film(d, st);
        st->swaps.cancel_all();
        /* A client that powered the display off and then exited (or crashed) must not leave
         * HDMI blanked for everyone else. */
        if (!st->powered) {
            st->powered = true;
            (void)set_display_blank(d, false);
        }
        kpi_IOLockUnlock(st->lock);
    }
    set_tint(d, self, tint::Displays::gone, nullptr);
    kpi_IOService_terminate(static_cast<IOService *>(self), 0u);
    return kIOReturnSuccess;
}

// Keep both retained objects alive for exactly one synchronous draw.
static bool paint_surface(IOSurfaceRoot *root, task_t owner, scanout::Canvas target,
                          scanout::SoftwareFrame &frame, const scanout::SoftwareFrame::Plane &plane) noexcept {
    auto *surface = kpi_IOSurfaceRoot_lookupSurface(root, plane.surface, owner);
    if (!surface) return false;
    auto *memory = kpi_IOSurface_getMemoryDescriptor(surface);
    auto *mapping = memory ? kpi_IOMemoryDescriptor_map(memory, 0) : nullptr;
    bool accepted = false;
    if (mapping) {
        const auto *base = reinterpret_cast<const uint8_t *>(kpi_IOMemoryMap_getVirtualAddress(mapping));
        const scanout::Image image{base, kpi_IOSurface_getWidth(surface), kpi_IOSurface_getHeight(surface),
                                   kpi_IOSurface_getBytesPerRow(surface), kpi_IOMemoryDescriptor_getLength(memory)};
        accepted = frame.paint(target, plane, image);
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(mapping));
    }
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(surface));
    return accepted;
}

// A cursor swap can arrive without a desktop swap. Consume its pixels while
// the submitting task still owns the surface, even if it reused the same ID.
static void submit_cursor(MfbUcState &client, const cursor::Update &update) noexcept {
    auto &d = *client.display;
    if (!d.fb_lock) return;
    auto *root = update.surface ? get_surface_root() : nullptr;
    auto *surface = root ? kpi_IOSurfaceRoot_lookupSurface(root, update.surface, client.owner) : nullptr;
    auto *memory = surface ? kpi_IOSurface_getMemoryDescriptor(surface) : nullptr;
    auto *map = memory ? kpi_IOMemoryDescriptor_map(memory, 0) : nullptr;
    scanout::Image image{};
    const uint32_t format = surface ? kpi_IOSurface_getPixelFormat(surface) : 0;
    if (map) {
        image = {reinterpret_cast<const uint8_t *>(kpi_IOMemoryMap_getVirtualAddress(map)),
                 kpi_IOSurface_getWidth(surface), kpi_IOSurface_getHeight(surface),
                 kpi_IOSurface_getBytesPerRow(surface), kpi_IOMemoryDescriptor_getLength(memory)};
    }
    const bool visible = update.surface && update.accepts(image, format);
    kpi_IOLockLock(d.fb_lock);
    if (visible && d.pointer.pixels) {
        const auto change = d.pointer.refresh(update, image);
        if (change != cursor::Snapshot::unchanged)
            commit_planes_locked(d, change == cursor::Snapshot::bitmap);
    } else {
        if (update.surface && update.destination.width != d.refused_pointer) {
            d.refused_pointer = update.destination.width;
            klog("[pectin:display] pointer not shown: format 0x%x, %dx%d as %dx%d\n", format, update.source.width,
                 update.source.height, update.destination.width, update.destination.height);
        }
        if (d.pointer.rect.width) {
            d.pointer.rect = {};
            commit_planes_locked(d);
        }
    }
    kpi_IOLockUnlock(d.fb_lock);
    if (map) kpi_OSObject_release(reinterpret_cast<const OSObject *>(map));
    if (surface) kpi_OSObject_release(reinterpret_cast<const OSObject *>(surface));
}

// macOS keeps the desktop's size for underscan and leaves the scaling to the display.
static void place_desktop(DisplayState &d, scanout::Rect area) noexcept {
    if (!d.fb_lock) return;
    kpi_IOLockLock(d.fb_lock);
    // The rectangle is in pixels of the mode, which firmware modes do not scan out 1:1.
    const bool native = d.logical_w == d.fb.width && d.logical_h == d.fb.height;
    area = native ? hvs::inset(area, d.fb.width, d.fb.height) : scanout::Rect{};
    const auto &old = d.desktop_area;
    if (area.x != old.x || area.y != old.y || area.width != old.width || area.height != old.height) {
        d.desktop_area = area;
        commit_planes_locked(d);
    }
    kpi_IOLockUnlock(d.fb_lock);
}

static uint32_t surface_format(const MfbUcState &st, uint32_t id) noexcept {
    auto *root = get_surface_root();
    auto *surface = root ? kpi_IOSurfaceRoot_lookupSurface(root, id, st.owner) : nullptr;
    if (!surface) return 0;
    const uint32_t format = kpi_IOSurface_getPixelFormat(surface);
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(surface));
    return format;
}

// The display reads memory, not the CPU's caches.
static bool write_back(IOMemoryDescriptor *memory, uint64_t bytes) noexcept {
    for (uint64_t at = 0; at < bytes;) {
        IOByteCount n = 0;
        const uint64_t pa = kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(memory, at, &n, 0x800u);
        if (!pa || !n) return false;
        if (n > bytes - at) n = bytes - at;
        const uintptr_t from = kpi_ml_static_ptovirt(pa);
        for (uintptr_t p = from & ~uintptr_t(63); p < from + n; p += 64) asm volatile("dc cvac, %0" :: "r"(p) : "memory");
        at += n;
    }
    asm volatile("dsb sy" ::: "memory");
    return true;
}

static film::Colors film_colors(const IOSurface *surface) noexcept {
    uint8_t block[film::Colors::block]{};
    uint64_t size = sizeof block;
    kpi_IOSurface_getBulkAttachments(surface, block, &size);
    return film::Colors::read(block);
}

static void load_film_colors(const film::Picture &picture) noexcept {
    const auto &colors = film::conversions[g_hvs_d0][picture.bt709][picture.full_range];
    for (unsigned i = 0; i < colors.count; ++i) g_hvs.wr32(colors.writes[i].offset, colors.writes[i].value);
}

// Where the planes lie in the picture's memory. 0: not as the display could read them.
static uint64_t film_planes(IOSurface *surface, IOMemoryDescriptor *memory, film::Picture &picture) noexcept {
    if (!memory || kpi_IOSurface_getPlaneCount(surface) != 2) return 0;
    const uint64_t length = kpi_IOMemoryDescriptor_getLength(memory);
    uint64_t bytes = 0;
    for (uint32_t i = 0; i < 2; ++i) {
        const uint64_t offset = kpi_IOSurface_getPlaneOffset(surface, i);
        const uint32_t pitch = kpi_IOSurface_getPlaneBytesPerRow(surface, i), rows = picture.height >> i;
        if (pitch < picture.width * (picture.ten_bits ? 2u : 1u) || pitch > 0xffffu || ((offset | pitch) & 7u) ||
            offset >= length || uint64_t(pitch) * rows > length - offset) return 0;
        picture.planes[i] = offset;
        picture.pitches[i] = pitch;
        if (offset + uint64_t(pitch) * rows > bytes) bytes = offset + uint64_t(pitch) * rows;
    }
    return bytes;
}

// Puts a picture into a window of its own and keeps it there, with g_film.lock held.
static unsigned take_picture(IOSurface *surface, IOMemoryDescriptor *memory, uint64_t bytes) noexcept {
    auto &w = g_film.windows;
    const unsigned window = w.free();
    if (window == w.none || kpi_IOGeneralMemoryDescriptor_prepare(memory, kIODirectionOut) != kIOReturnSuccess) return w.none;
    if (!iommu::map(window, memory, bytes) || !write_back(memory, bytes)) {
        iommu::unmap(window);
        kpi_IOGeneralMemoryDescriptor_complete(memory, kIODirectionOut);
        if (w.empty()) iommu::off();
        return w.none;
    }
    kpi_OSObject_retain(reinterpret_cast<const OSObject *>(surface));
    kpi_IOSurface_increment_use_count(surface);
    g_film.pictures[window] = {surface, memory};
    w.held[window] = true;
    return window;
}

static bool show_film(DisplayState &d, MfbUcState &st, const uint32_t *in, unsigned layer, uint32_t ticket) noexcept {
    const uint32_t id = in[0x9c / 4 + layer];
    auto *root = get_surface_root();
    auto *surface = root ? kpi_IOSurfaceRoot_lookupSurface(root, id, st.owner) : nullptr;
    if (!surface || !g_film.lock) {
        if (surface) kpi_OSObject_release(reinterpret_cast<const OSObject *>(surface));
        return false;
    }
    const uint32_t code = kpi_IOSurface_getPixelFormat(surface);
    const auto format = film::format(code);
    const auto colors = film_colors(surface);
    const auto *rect = in + 0xac / 4 + layer * 4;
    film::Picture picture{kpi_IOSurface_getWidth(surface), kpi_IOSurface_getHeight(surface), format.ten_bits, format.full_range, colors.bt709(),
                          {int32_t(rect[0]), int32_t(rect[1]), int32_t(rect[2]), int32_t(rect[3])},
                          film::on_output(scanout::destination(in, layer), d.logical_w, d.logical_h, d.fb.width, d.fb.height)};
    auto *memory = kpi_IOSurface_getMemoryDescriptor(surface);
    uint64_t bytes = 0;
    if (format.shown && colors.shown() && !d.fb.hdr_white && d.hvs_cursor_ready && picture.fits(d.fb.width, d.fb.height))
        bytes = film_planes(surface, memory, picture);

    kpi_IOLockLock(g_film.lock);
    give_back_pictures_locked();
    auto &w = g_film.windows;
    unsigned window = w.none;
    const bool full = w.free() == w.none;   // the next picture finds room again
    if (bytes) {
        // macOS may show a picture again. It stays where it is, but may have been drawn on.
        if (w.current != w.none && g_film.pictures[w.current].surface == surface) window = write_back(memory, bytes) ? w.current : w.none;
        else window = take_picture(surface, memory, bytes);
    }
    kpi_IOLockLock(d.fb_lock);
    const bool shown = window != w.none;
    if (shown) {
        for (uint64_t &plane : picture.planes) plane += iommu::address(window);
        if (g_film.layers.show != film::Layers::Show::film || g_film.picture.full_range != picture.full_range ||
            g_film.picture.bt709 != picture.bt709)
            load_film_colors(picture);
        g_film.picture = picture;
        w.current = window;
        g_film.layers.picture(id);
        g_film.client = &st;
        commit_planes_locked(d);
    } else if (g_film.layers.refuse()) {
        g_film.client = &st;
        commit_planes_locked(d);
    }
    kpi_IOLockUnlock(d.fb_lock);
    watch_pictures();
    kpi_IOLockUnlock(g_film.lock);
    if (shown) st.film_ticket = ticket;
    else if (!bytes || !full) film_refused(id);
    if (!shown && g_film.refused_format != code) {
        g_film.refused_format = code;
        klog("[pectin:display] film not shown: format 0x%x, %ux%u, output %ux%u\n", code, picture.width, picture.height,
             d.fb.width, d.fb.height);
    }
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(surface));
    return shown;
}

// True if the film takes the desktop's place in this swap.
static bool swap_layers(DisplayState &d, MfbUcState &st, const uint32_t *in, uint32_t updates, uint32_t disabled,
                        const uint32_t (&sids)[4], uint32_t ticket) noexcept {
    using film::Layers;
    if (!(updates & 7u) || !d.fb_lock) return false;
    Layers::Kind now[Layers::count]{};
    for (unsigned i = 0; i < Layers::count; ++i) {
        if (!(updates & ~disabled & 1u << i) || !sids[i]) continue;
        now[i] = film::format(surface_format(st, sids[i])).film ? Layers::Kind::film : Layers::Kind::desktop;
    }
    kpi_IOLockLock(d.fb_lock);
    const bool alone = g_film.layers.swapped(updates, disabled, sids, now);
    const int layer = g_film.layers.find(Layers::Kind::film);
    if (!alone && g_film.layers.desktop()) {
        film_ended_locked();
        commit_planes_locked(d);
    }
    kpi_IOLockUnlock(d.fb_lock);
    if (alone && st.powered && (updates & 1u << layer)) (void)show_film(d, st, in, unsigned(layer), ticket);
    return alone;
}

IOReturn handle_swap_submit(MfbUcState *st, const uint32_t *in, uint32_t in_size, uint32_t &ticket) noexcept {
    auto &d = *st->display;
    if (!in || in_size < 0x108u) return kIOReturnBadArgument;
    const bool routed = dual_swaps_active() && !d.on_card();
    if (routed && in_size != 0x6e0u) return kIOReturnUnsupported;
    // 26B131 SwapBegin stores the returned ticket at +0x98. Older clients
    // are serialized by the connection, with no verified ticket contract.
    ticket = in_size == 0x6e0u ? in[0x98u / 4u] : st->swaps.issued;
    if (!st->swaps.claim(ticket)) return kIOReturnNotReady;
    stop_text_console();
    if (d.secondary && !routed && !addon_watching(d) && !addon_writing(d)) return kIOReturnNotReady;
    if (routed && __atomic_load_n(&g_dual_task, __ATOMIC_ACQUIRE) != st->owner) {
        return kIOReturnUnsupported;
    }

    // 26B131 uses a per-layer update mask. Cursor-only submissions must
    // neither acquire a desktop buffer nor wait for a primary GPU job.
    if (in_size == 0x6e0u) {
        const uint32_t updates    = in[0x14cu / 4u];
        const uint32_t disabled   = in[0x150u / 4u];
        const uint32_t sids[4]    = {in[0x9cu / 4u], in[0xa0u / 4u], in[0xa4u / 4u], in[0xa8u / 4u]};
        const bool film_only = !d.secondary && swap_layers(d, *st, in, updates, disabled, sids, ticket);
        uint32_t shown = updates & ~disabled;
        for (uint32_t layer = 0; layer < cursor::layer; ++layer) if (!sids[layer]) shown &= ~(1u << layer);
        for (uint32_t layer = 0; d.secondary && layer < cursor::layer; ++layer)   // it has no plane for a film
            if (shown >> layer & 1u && film::format(surface_format(*st, sids[layer])).film) film_refused(sids[layer]);
        const auto way = film::route(routed, film_only, shown, d.secondary ? film::Layers{} : g_film.layers);
        // In the two-display way only the desktop, the film and the cursor have a hardware plane.
        if (way.refused) return kIOReturnUnsupported;
        if (const unsigned layer = way.layer; way.desktop) {
            uint64_t &swap = addon_of(d).swap;
            const uint64_t count = (__atomic_load_n(&swap, __ATOMIC_RELAXED) >> 32) + 1u;
            __atomic_store_n(&swap, count << 32 | sids[layer], __ATOMIC_RELEASE);
            place_desktop(d, scanout::destination(in, layer));
        }
        // Commit the hardware cursor plane before any blocking desktop VBlank/GPU wait
        // so cursor movement stays immediate even when a desktop frame waits for scanout.
        if (updates & cursor::mask) submit_cursor(*st, cursor::Update::read(in));
        if (way.copied && st->powered) {
            // Drop st->lock across the blocking desktop present so other client queries
            // (SwapWait, display properties, close) do not stall behind VBlank/GPU waits.
            // The ticket is already claimed, so externalMethod completes it by number.
            kpi_IOLockUnlock(st->lock);
            const IOReturn ret = present_display_swap(st, sids[0]);
            kpi_IOLockLock(st->lock);
            if (st->closed) return kIOReturnNotOpen;
            if (ret != kIOReturnSuccess) return ret;
        }
        for (uint32_t i = 0; i < 4u; ++i) {
            if (updates & (1u << i)) st->last_surface_id[i] = (disabled & (1u << i)) ? 0u : sids[i];
        }
        return kIOReturnSuccess;
    }

    scanout::SoftwareFrame frame(in, in_size, st->background);
    st->background = frame.background;
    if (!frame.count) return kIOReturnSuccess;
    auto *root = get_surface_root();
    if (!root) return kIOReturnSuccess;

    if (d.fb_lock) kpi_IOLockLock(d.fb_lock);
    if (st->powered && d.fb_pixels && uint64_t(d.fb.stride) * d.fb.height <= d.fb_frame_bytes) {
        const uint32_t target_idx = d.fb_double_buffered ? d.fb_back_idx : 0u;
        uint8_t *dst_fb = d.fb_pixels + static_cast<size_t>(target_idx) * d.fb_frame_bytes;
        const scanout::Canvas target{dst_fb, d.fb.width, d.fb.height, d.fb.stride};
        for (unsigned n = 0; n < frame.count; ++n) {
            const auto &plane = frame.planes[n];
            if (paint_surface(root, st->owner, target, frame, plane))
                st->last_surface_id[plane.slot] = plane.surface;
        }
        if (frame.painted) {
            cpu_cache_clean_inv(dst_fb, d.fb_frame_bytes);
            if (d.fb_double_buffered) {
                /* Tear-free 60 Hz hardware HDMI page-flip synchronized to VideoCore VSync */
                if (d.has_edid) mbox::wait_vsync();
                mbox::set_virtual_offset(0u, target_idx * d.fb.height);
                const uint64_t flip_now = now_usec();
                if (d.last_flip_us != 0ULL && flip_now > d.last_flip_us) {
                    const uint64_t dt = flip_now - d.last_flip_us;
                    if (dt < 1000000ULL) d.frame_dt_accum_us += dt;
                }
                d.last_flip_us = flip_now;
                ++d.vsync_flips;
                if ((d.vsync_flips % 300ULL) == 0ULL && d.vsync_flips > 0ULL) {
                    const uint64_t avg_us = d.frame_dt_accum_us / d.vsync_flips;
                    klog("[pectin:disp] VSync telemetry: flips=%llu avg_frame=%llu us\n",
                         static_cast<unsigned long long>(d.vsync_flips),
                         static_cast<unsigned long long>(avg_us));
                }
                d.fb_back_idx = target_idx ^ 1u;
            }
        }
    }
    if (d.fb_lock) kpi_IOLockUnlock(d.fb_lock);

    return kIOReturnSuccess;
}

IOReturn mfb_uc_externalMethod(void *self, uint32_t selector, IOExternalMethodArguments *args,
                               IOExternalMethodDispatch *, OSObject *, void *) noexcept {
    if (!args) return kIOReturnBadArgument;
    auto *st = uc_state(self);
    if (!st->display) return kIOReturnNotReady;
    auto &d = *st->display;
    if (!st->lock) return kIOReturnNotOpen;
    kpi_IOLockLock(st->lock);
    if (st->closed) {
        kpi_IOLockUnlock(st->lock);
        return kIOReturnNotOpen;
    }

    IOReturn ret = kIOReturnUnsupported;
    switch (selector) {
        case 4u: {  /* SwapBegin */
            if (st->swaps.open) {
                ret = kIOReturnBusy;
            } else if (!args->scalarOutput || !args->scalarOutputCount) {
                ret = kIOReturnBadArgument;
            } else {
                args->scalarOutput[0] = st->swaps.begin();
                args->scalarOutputCount = 1;
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 5u: {  /* SwapSubmit */
            uint32_t ticket = 0u;
            const uint32_t film = st->film_ticket;
            ret = handle_swap_submit(st, static_cast<const uint32_t *>(args->structureInput),
                                     args->structureInputSize, ticket);
            if (ret == kIOReturnSuccess) {
                if (st->film_ticket != film) st->swaps.complete(film); // its picture has been replaced
                if (st->film_ticket != ticket) st->swaps.complete(ticket);
                finish_film_swap(*st);
            }
            break;
        }
        case 6u: {  /* SwapWait / Poll */
            if (!args->scalarInput || args->scalarInputCount < 2u)
                ret = kIOReturnBadArgument;
            else
                finish_film_swap(*st), ret = st->swaps.ready(args->scalarInput[0], args->scalarInput[1])
                    ? kIOReturnSuccess : kIOReturnNotReady;
            break;
        }
        case 7u: {  /* GetID */
            if (!args->scalarOutput || args->scalarOutputCount < 1u) {
                ret = kIOReturnBadArgument;
            } else {
                args->scalarOutput[0] = d.mfb_display_id;
                args->scalarOutputCount = 1u;
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 8u: {  /* GetDisplaySize */
            if (!args->scalarOutput || args->scalarOutputCount < 2u) {
                ret = kIOReturnBadArgument;
            } else {
                args->scalarOutput[0] = d.logical_w ? d.logical_w : d.fb.width;
                args->scalarOutput[1] = d.logical_h ? d.logical_h : d.fb.height;
                args->scalarOutputCount = 2u;
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 12u: {  /* RequestPowerChange */
            if (!args->scalarInput || args->scalarInputCount < 1u) {
                ret = kIOReturnBadArgument;
            } else {
                const bool on = args->scalarInput[0] != 0ULL;
                if (on == st->powered || set_display_blank(d, !on) || !dual_displays_published()) {
                    st->powered = on;
                    ret = kIOReturnSuccess;
                } else {
                    ret = kIOReturnIOError;
                }
            }
            break;
        }
        case 23u: {  /* SetDigitalOutMode(color_id, timing_id) */
            if (!args->scalarInput || args->scalarInputCount < 2u) {
                ret = kIOReturnBadArgument;
            } else {
                ret = apply_digital_out_mode(d, static_cast<uint32_t>(args->scalarInput[0]),
                                             static_cast<uint32_t>(args->scalarInput[1]));
            }
            break;
        }
        case 24u: {  /* GetHDCPDownstreamState (stOut=0x10) */
            if (!args->structureOutput || args->structureOutputSize < 0x10u) {
                ret = kIOReturnBadArgument;
            } else {
                mem_zero(args->structureOutput, 0x10u);
                args->structureOutputSize = 0x10u;
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 25u: {  /* GetDigitalOutState: 1 = a monitor is attached and scanned out, 0 = none */
            if (!args->scalarOutput || args->scalarOutputCount < 1u) {
                ret = kIOReturnBadArgument;
            } else {
                args->scalarOutput[0] = __atomic_load_n(&d.digital_out_state, __ATOMIC_ACQUIRE);
                __atomic_store_n(&st->told, uint32_t(args->scalarOutput[0]) + 1u, __ATOMIC_RELEASE);
                args->scalarOutputCount = 1u;
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 42u: {  /* GetExternalMirroringCapability (stOut=0x14) */
            if (!args->structureOutput || args->structureOutputSize < 0x14u) {
                ret = kIOReturnBadArgument;
            } else {
                mem_zero(args->structureOutput, 0x14u);
                args->structureOutputSize = 0x14u;
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 49u: {  /* SurfaceIsReplaceable(sid) -> 0 */
            if (!args->scalarOutput || args->scalarOutputCount < 1u) {
                ret = kIOReturnBadArgument;
            } else {
                args->scalarOutput[0] = 0ULL;
                args->scalarOutputCount = 1u;
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 68u: {  /* SetParameter(id), values */
            const auto *values = static_cast<const uint64_t *>(args->structureInput);
            if (args->scalarInput && args->scalarInputCount > 0u && values && args->structureInputSize >= sizeof(*values)) {
                if (args->scalarInput[0] == kParameterUiScale) set_hdr_white(d, values[0]);
            }
            ret = kIOReturnSuccess;
            break;
        }
        case 51u: {  /* SetColorRemapMode: 1 inverts. macOS 27.2 sends 3 and 4 only for a grayscale it no longer offers. */
            if (!args->scalarInput || args->scalarInputCount < 1u) {
                ret = kIOReturnBadArgument;
            } else if (args->scalarInput[0] > 1u) {
                ret = kIOReturnUnsupported;
            } else {
                set_tint(d, self, tint::Displays::inversion, nullptr, static_cast<uint32_t>(args->scalarInput[0]));
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 84u: {  /* SetContrast */
            uint32_t level = 0u;
            ret = kIOReturnBadArgument;
            if (tint::read_contrast(args->structureInput, args->structureInputSize, level)) {
                set_tint(d, self, tint::Displays::contrast, nullptr, level);
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 53u: {  /* SetCanvasSize (supports up to 4096x2560 for 2x HiDPI/Retina backing buffers) */
            if (args->scalarInput && args->scalarInputCount >= 2u &&
                args->scalarInput[0] >= 640ULL && args->scalarInput[0] <= 4096ULL &&
                args->scalarInput[1] >= 480ULL && args->scalarInput[1] <= 2560ULL && d.mfb_instance) {
                const uint32_t cw = static_cast<uint32_t>(args->scalarInput[0]);
                const uint32_t ch = static_cast<uint32_t>(args->scalarInput[1]);
                if (d.fb_lock) kpi_IOLockLock(d.fb_lock);
                if (d.canvas_w != cw || d.canvas_h != ch) {
                    d.canvas_w = cw;
                    d.canvas_h = ch;
                    ++d.fb_phys_gen;
                }
                if (d.fb_lock) kpi_IOLockUnlock(d.fb_lock);
                auto *mfb = static_cast<IOService *>(d.mfb_instance);
                kpi_IORegistryEntry_setPropU64(mfb, "canvas-width", cw, 32u);
                kpi_IORegistryEntry_setPropU64(mfb, "canvas-height", ch, 32u);
            }
            ret = kIOReturnSuccess;
            break;
        }
        case 67u: {  /* SPLCGetBrightness -> 1.0 (16.16) */
            if (!args->scalarOutput || args->scalarOutputCount < 1u) {
                ret = kIOReturnBadArgument;
            } else {
                args->scalarOutput[0] = 0x10000ULL;
                args->scalarOutputCount = 1u;
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 74u: {  /* SupportedFrameInfo (sOut=2, stOut=0x40) */
            if (args->structureOutput && args->structureOutputSize > 0u) {
                mem_zero(args->structureOutput, args->structureOutputSize);
            }
            if (args->scalarOutput && args->scalarOutputCount >= 2u) {
                args->scalarOutput[0] = 0ULL;
                args->scalarOutput[1] = 0ULL;
                args->scalarOutputCount = 2u;
            }
            ret = kIOReturnSuccess;
            break;
        }
        case 77u: {  /* GetCurrentAbsoluteTime */
            if (!args->scalarOutput || args->scalarOutputCount < 1u) {
                ret = kIOReturnBadArgument;
            } else {
                args->scalarOutput[0] = kpi_mach_absolute_time();
                args->scalarOutputCount = 1u;
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 78u: {  /* SetBlock */
            if (st->block_log_count < 8u) {
                ++st->block_log_count;
                klog("[pectin:display] set_block type=0x%llx sub=0x%llx stIn=0x%x\n",
                     (args->scalarInput && args->scalarInputCount > 0u) ? args->scalarInput[0] : 0ULL,
                     (args->scalarInput && args->scalarInputCount > 1u) ? args->scalarInput[1] : 0ULL,
                     args->structureInputSize);
            }
            ret = kIOReturnSuccess;
            break;
        }
        case 79u: {  /* GetBlock (type 0x41 = IOMobileFramebufferGetDigitalOutMode, 0x2c bytes) */
            const uint64_t btype =
                (args->scalarInput && args->scalarInputCount > 0u) ? args->scalarInput[0] : 0ULL;
            if (btype == 0x41ULL) {
                if (!args->structureOutput || args->structureOutputSize < 8u) {
                    ret = kIOReturnBadArgument;
                } else {
                    mem_zero(args->structureOutput, args->structureOutputSize);
                    auto *out32 = static_cast<uint32_t *>(args->structureOutput);
                    out32[0] = d.active_color_id;
                    out32[1] = d.active_timing_id;
                    ret = kIOReturnSuccess;
                }
            } else {
                if (st->block_log_count < 8u) {
                    ++st->block_log_count;
                    klog("[pectin:display] get_block unsupported type=0x%llx sub=0x%llx stOut=0x%x\n",
                         btype,
                         (args->scalarInput && args->scalarInputCount > 1u) ? args->scalarInput[1] : 0ULL,
                         args->structureOutputSize);
                }
                ret = kIOReturnUnsupported;
            }
            break;
        }
        case 83u: {  /* DisplayedFbSurface(layer) -> IOSurfaceID */
            if (!args->scalarInput || args->scalarInputCount < 1u ||
                !args->scalarOutput || args->scalarOutputCount < 1u ||
                args->scalarInput[0] > 3ULL) {
                ret = kIOReturnBadArgument;
            } else {
                args->scalarOutput[0] = st->last_surface_id[args->scalarInput[0]];
                args->scalarOutputCount = 1u;
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 72u: {  /* SetNotify {callback, refcon, type, tag mask} */
            if (!args->scalarInput || args->scalarInputCount < 3u) {
                ret = kIOReturnBadArgument;
            } else {
                ret = mfb_uc_set_notify(self, st->owner, args->scalarInput[0], args->scalarInput[1],
                                        static_cast<uint32_t>(args->scalarInput[2]));
            }
            break;
        }
        case 52u:  /* SwapCancel */
            if (!args->scalarInput || !args->scalarInputCount)
                ret = kIOReturnBadArgument;
            else
                ret = st->swaps.claim(args->scalarInput[0]) ? kIOReturnSuccess : kIOReturnNotReady;
            break;
        case 81u:  /* SwapCancelAll */
            st->swaps.cancel_all();
            ret = kIOReturnSuccess;
            break;
        case 91u:  /* SwapGetCurrent */
        case 92u: { /* SwapCancelAllGetCurrent */
            if (!args->scalarOutput || args->scalarOutputCount < 1u) {
                ret = kIOReturnBadArgument;
            } else {
                finish_film_swap(*st);
                if (selector == 92u) st->swaps.cancel_all();
                args->scalarOutput[0] = st->swaps.accepted;
                args->scalarOutputCount = 1u;
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 55u:    /* SetMatrix(place), nine 32.32 numbers */
        case 69u: {  /* SwapSetColorMatrix, tint::Filter */
            tint::Matrix matrix;
            const auto request = selector == 69u
                ? tint::read_filter(args->structureInput, args->structureInputSize, matrix)
                : args->scalarInput && args->scalarInputCount == 1u
                ? tint::read(args->scalarInput[0], args->structureInput, args->structureInputSize, matrix)
                : tint::Request::bad;
            ret = request == tint::Request::bad ? kIOReturnBadArgument : kIOReturnSuccess;
            if (request == tint::Request::set) {
                set_tint(d, self, selector == 69u ? tint::Displays::filter : tint::Displays::night_shift, &matrix);
            } else if (request == tint::Request::zero) {
                static bool noted = false;
                if (!__atomic_exchange_n(&noted, true, __ATOMIC_RELAXED))
                    klog("[pectin:display] color matrix of zeros ignored\n");
            }
            break;
        }
        case 13u:  /* EnableStats */
        case 20u:  /* SwapSignal */
        case 22u:  /* SetDisplayDevice */
        case 30u:  /* EnableDisableDithering */
        case 31u:  /* SetUnderrunColor */
        case 33u:  /* EnableDisableVideoPowerSavings */
        case 43u:  /* SetRenderingAngle */
        case 44u:  /* SetOverscanSafeRegion */
        case 50u:  /* SetBrightnessCorrection */
        case 66u:  /* SPLCSetBrightness */
        case 73u:  /* SetTagMask */
        case 87u:  /* AnnounceNextSwapPTS */
        case 88u:  /* MapDisplayType (macOS 27 WindowServer hook) */
        case 89u:  /* SetClamshellState */
            ret = kIOReturnSuccess;
            break;
        case 14u:  /* SetFlags */
        case 15u:  /* SetDebugFlags */
        case 57u:  /* GetColorRemapMode */
        case 80u:  /* GetLinkQuality */
        case 82u:  /* GetProtectionOptions (0 = no HDCP required) */
            if (args->scalarOutput && args->scalarOutputCount >= 1u) {
                args->scalarOutput[0] = selector == 57u && !d.on_card() && g_tints.display[d.secondary ? 1u : 0u].colors.inverted ? 1ULL : 0ULL;
                args->scalarOutputCount = 1u;
            }
            ret = kIOReturnSuccess;
            break;
        case 18u: {  /* IsMainDisplay */
            if (!args->scalarOutput || args->scalarOutputCount < 1u) {
                ret = kIOReturnBadArgument;
            } else {
                args->scalarOutput[0] = d.secondary ? 0u : 1u;
                args->scalarOutputCount = 1u;
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 28u: {  /* GetDotPitch (16.16 fixed point DPI) */
            if (!args->scalarOutput || args->scalarOutputCount < 1u) {
                ret = kIOReturnBadArgument;
            } else {
                args->scalarOutput[0] = static_cast<uint64_t>(compute_dpi_u32(d)) << 16;
                args->scalarOutputCount = 1u;
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 90u: {  /* GetDotPitchFloat (IEEE-754 float DPI bits) */
            if (!args->scalarOutput || args->scalarOutputCount < 1u) {
                ret = kIOReturnBadArgument;
            } else {
                args->scalarOutput[0] = static_cast<uint64_t>(u32_to_f32_bits(compute_dpi_u32(d)));
                args->scalarOutputCount = 1u;
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 29u: {  /* GetDisplayArea / GetCanvasSize */
            if (!args->structureOutput || args->structureOutputSize < 8u) {
                ret = kIOReturnBadArgument;
            } else {
                auto *out = static_cast<uint32_t *>(args->structureOutput);
                out[0] = d.logical_w ? d.logical_w : d.fb.width;
                out[1] = d.logical_h ? d.logical_h : d.fb.height;
                args->structureOutputSize = 8u;
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 123u: { /* GetScanoutGeometry -> [physical width, physical height, HDMI port, connected?] */
            if (!args->scalarOutput || args->scalarOutputCount < 3u) {
                ret = kIOReturnBadArgument;
                break;
            }
            if (d.fb_lock) kpi_IOLockLock(d.fb_lock);
            args->scalarOutput[0] = d.fb.width;
            args->scalarOutput[1] = d.fb.height;
            args->scalarOutput[2] = d.port;
            if (args->scalarOutputCount >= 4u) {
                args->scalarOutput[3] = __atomic_load_n(&d.digital_out_state, __ATOMIC_ACQUIRE);
                args->scalarOutputCount = 4u;
            } else {
                args->scalarOutputCount = 3u;
            }
            if (d.fb_lock) kpi_IOLockUnlock(d.fb_lock);
            ret = kIOReturnSuccess;
            break;
        }
        default:
            ret = kIOReturnUnsupported;
            break;
    }

    kpi_IOLockUnlock(st->lock);
    return ret;
}

IOReturn mfb_newUserClient5(void *self, task_t owning_task, void *security_id, uint32_t type,
                            OSDictionary *properties, IOUserClient **handler) noexcept {
    if (!handler) return kIOReturnBadArgument;
    klog("[pectin:display] newUserClient(type=%u) opening!\n", type);
    void *mem = kpi_IOMallocData(kUcInstanceSize);
    if (!mem) return kIOReturnNoMemory;
    mem_zero(mem, kUcInstanceSize);

    kpi_IOUserClient_ctor(mem, g_mfb_uc_meta.as_meta());
    install_vptr(mem, g_mfb_uc_vptr);
    kpi_OSMetaClass_instanceConstructed(g_mfb_uc_meta.as_meta());

    auto *uc_svc = static_cast<IOService *>(mem);
    if (!mfb_uc_initWithTask4(mem, owning_task, security_id, type, properties)) {
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(mem));
        return kIOReturnError;
    }
    uc_state(mem)->display = &mfb_display(self);
    auto *provider = static_cast<IOService *>(self);
    if (!kpi_IOService_attach(uc_svc, provider)) {
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(mem));
        return kIOReturnError;
    }
    if (!kpi_IOService_start(uc_svc, provider)) {
        kpi_IOService_terminate(uc_svc, 0u);
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(mem));
        return kIOReturnError;
    }
    *handler = static_cast<IOUserClient *>(mem);
    return kIOReturnSuccess;
}

IOReturn mfb_newUserClient4(void *self, task_t owning_task, void *security_id, uint32_t type,
                            IOUserClient **handler) noexcept {
    return mfb_newUserClient5(self, owning_task, security_id, type, nullptr, handler);
}

[[gnu::cold, clang::minsize]] bool create_mobile_framebuffer(DisplayState &d, IOService *prov) noexcept {
    if (!prov || !g_mfb_vptr || d.mfb_instance) return false;
    d.mfb_instance = kpi_IOMallocData(kMfbInstanceSize);
    if (!d.mfb_instance) return false;
    mem_zero(d.mfb_instance, kMfbInstanceSize);
    auto *mfb = static_cast<IOService *>(d.mfb_instance);
    kpi_IOMobileFramebufferLegacy_ctor(mfb, g_mfb_meta.as_meta());
    install_vptr(mfb, g_mfb_vptr);
    kpi_OSMetaClass_instanceConstructed(g_mfb_meta.as_meta());
    if (!kpi_IOService_init(mfb, nullptr)) {
        d.mfb_instance = nullptr;
        return false;
    }

    build_display_mode_table(d);

    kpi_IORegistryEntry_setName(mfb, d.on_card() ? "PectinMobileFramebufferCard" : d.secondary ? "PectinMobileFramebufferSecondary"
                                                 : "PectinMobileFramebuffer", nullptr);
    char name[] = "display0";
    name[7] = static_cast<char>('0' + d.index);
    kpi_IORegistryEntry_setPropStr(mfb, "IOName", name);
    kpi_IORegistryEntry_setPropStr(mfb, "IOClass", "PectinMobileFramebuffer");
    kpi_IORegistryEntry_setPropStr(mfb, "IOUserClientClass", kFramebufferClientName);
    char uuid[] = "52415659-4E50-4935-4449-53504C415930";
    uuid[35] = d.dsi_panel ? 'D' : static_cast<char>('0' + d.index);
    kpi_IORegistryEntry_setPropStr(mfb, "IOMFBUUID", uuid);
    kpi_IORegistryEntry_setPropStr(mfb, "DisplayContainerID", uuid);
    // On 26B131 a nonzero "primary" selects secondary internal panel settings.
    // Both HDMI ports are external. Their UUIDs and DisplayIDs distinguish them.
    kpi_IORegistryEntry_setPropU64(mfb, "primary", 0u, 32u);
    kpi_IORegistryEntry_setPropBool(mfb, "external", true);
    kpi_IORegistryEntry_setPropBool(mfb, "dfr", false);
    kpi_IORegistryEntry_setPropBool(mfb, "AppleTV", false);
    kpi_IORegistryEntry_setPropBool(mfb, "NormalModeActive", true);
    // QuartzCore composites into a single BGRA8 scanout surface.
    kpi_IORegistryEntry_setPropBool(mfb, "IOMFBRGBMultiPlaneSupportKey", false);
    // The HVS cursor plane is separate from the composited layers. With one
    // composited layer 26B131 QuartzCore never moves desktop content to a plane.
    // RP1 has no second plane, so macOS draws the pointer into the picture.
    kpi_IORegistryEntry_setPropBool(mfb, "IOMFBSupportsGPLite", !d.dsi_panel);
    // The HVS path applies no ICC profiles. If this is absent, 26B131 QuartzCore
    // assumes support and composites in 64-bit w40a, which the scanout rejects.
    kpi_IORegistryEntry_setPropBool(mfb, "IOMFBSupportsICC", false);
    if (auto *layers = kpi_OSDictionary_withCapacity(2u)) {
        dict_set_u32(layers, "FullFrameRequired", 0u);
        dict_set_u32(layers, "MaxNumLayers", 1u);
        kpi_IORegistryEntry_setPropObj(mfb, "IOMFBNumLayers", reinterpret_cast<OSObject *>(layers));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(layers));
    }
    kpi_IORegistryEntry_setPropBool(mfb, "PectinDisplayConnected",
                                    __atomic_load_n(&d.digital_out_state, __ATOMIC_ACQUIRE) != 0u);
    publish_mode_properties(d, mfb);

    if (!kpi_IOService_attach(mfb, prov)) {
        d.mfb_instance = nullptr;
        return false;
    }
    if (!kpi_IOService_start(mfb, prov) && d.secondary) {
        kpi_IOService_terminate(mfb, 0u);
        d.mfb_instance = nullptr;
        return false;
    }
    d.mfb_display_id = static_cast<uint32_t>(kpi_IORegistryEntry_getRegistryEntryID(mfb));
    if (d.mfb_display_id == 0u) d.mfb_display_id = 1u;
    kpi_IORegistryEntry_setPropU64(mfb, "DisplayID", d.mfb_display_id, 32u);
    klog("[pectin:display] %s%u framebuffer %ux%u modes=%u stride=%u display-id=%u pa=0x%llx\n",
         d.on_card() ? "card display " : d.dsi_panel ? "DSI" : "HDMI", d.port, d.fb.width, d.fb.height, d.mode_count, d.fb.stride, d.mfb_display_id,
         static_cast<unsigned long long>(d.fb.phys_addr));
    return true;
}

bool monitor_port(const IOService *framebuffer, uint32_t &port) noexcept {
    const DisplayState &d = mfb_display(framebuffer);
    port = d.port;
    return __atomic_load_n(&d.digital_out_state, __ATOMIC_ACQUIRE) != 0u;
}

[[gnu::cold, clang::minsize]] void register_mobile_framebuffer(IOService *prov) noexcept {
    if (g_primary.mfb_instance || !prov || !g_primary.fb_md) return;
    const int krc = kpi_OSKextLoadKextWithIdentifier("com.apple.iokit.IOMobileGraphicsFamily");
    const bool has_mfb = (krc == 0) &&
                         (*reinterpret_cast<const volatile uint64_t *>(&kpi_gMetaClass_IOMobileFramebufferLegacy) != 0ULL);
    klog("[pectin:display] OSKextLoadKextWithIdentifier(IOMobileGraphicsFamily) rc=0x%x has_mfbl=%u\n",
         krc, has_mfb ? 1u : 0u);
    if (!has_mfb) return;

    if (!g_primary.fb_lock) g_primary.fb_lock = kpi_IOLockAlloc();
    if (!g_primary.dsi_panel) g_primary.fb_map = kpi_IOMemoryDescriptor_map(g_primary.fb_md, 0u);
    if (g_primary.fb_map) {
        g_primary.fb_pixels = reinterpret_cast<uint8_t *>(kpi_IOMemoryMap_getVirtualAddress(g_primary.fb_map));
    }

    void *mod = kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    /* Insert intermediate AppleCLCD2 MetaClass (zero collisions in vma2_arm64.img) so
     * SPDisplaysReporter's IOObjectConformsTo(entry, "AppleCLCD2") matches our IOMFB node. */
    const bool ok = g_mfb_uc_meta.init(kFramebufferClientName, &kpi_gMetaClass_IOUserClient,
                                       kUcInstanceSize, alloc_null) &&
                    g_clcd2_meta.init("AppleCLCD2", &kpi_gMetaClass_IOMobileFramebufferLegacy,
                                      kMfbInstanceSize, alloc_null) &&
                    g_mfb_meta.init("PectinMobileFramebuffer", g_clcd2_meta.as_meta(),
                                    kMfbInstanceSize, alloc_null);
    if (mod) kpi_OSMetaClass_postModLoad(mod);
    if (!ok) return;

    g_mfb_uc_vptr = clone_vtable(kpi_vtable_IOUserClient, kpi::kVtableSlotsIOUserClient);
    g_mfb_vptr = clone_vtable(kpi_vtable_IOMobileFramebufferLegacy, kpi::kVtableSlotsIOMobileFramebufferLegacy);
    if (!g_mfb_uc_vptr || !g_mfb_vptr) return;

    g_mfb_uc_base_dtor = reinterpret_cast<DtorFn>(g_mfb_uc_vptr[kpi::kSlotDtorD1]);
    set_vslot(g_mfb_uc_vptr, kpi::kSlotDtorD1, mfb_uc_dtor_d1);
    set_vslot(g_mfb_uc_vptr, kpi::kSlotDtorD0, mfb_uc_dtor_d0);
    set_vslot(g_mfb_uc_vptr, kpi::kSlotGetMetaClass, mfb_uc_getMetaClass);
    set_vslot(g_mfb_uc_vptr, kpi::kSlotUCInitWithTask4, mfb_uc_initWithTask4);
    set_vslot(g_mfb_uc_vptr, kpi::kSlotUCClientClose, mfb_uc_clientClose);
    set_vslot(g_mfb_uc_vptr, kpi::kSlotUCExternalMethod, mfb_uc_externalMethod);
    g_notify_lock = kpi_IOLockAlloc();
    g_film.lock = kpi_IOLockAlloc();
    if (g_notify_lock) {
        set_vslot(g_mfb_uc_vptr, kpi::kSlotUCRegisterNotificationPort, mfb_uc_registerNotificationPort);
    }

    set_vslot(g_mfb_vptr, kpi::kSlotDtorD1, dtor_noop);
    set_vslot(g_mfb_vptr, kpi::kSlotDtorD0, dtor_noop);
    set_vslot(g_mfb_vptr, kpi::kSlotGetMetaClass, mfb_getMetaClass);
    set_vslot(g_mfb_vptr, kpi::kSlotNewUserClient5, mfb_newUserClient5);
    set_vslot(g_mfb_vptr, kpi::kSlotNewUserClient4, mfb_newUserClient4);
    set_vslot(g_mfb_vptr, kpi::kSlotMfbDisplayWidth, mfb_display_width);
    set_vslot(g_mfb_vptr, kpi::kSlotMfbDisplayHeight, mfb_display_height);
    set_vslot(g_mfb_vptr, kpi::kSlotMfbGetDisplaySize, mfb_get_display_size);
    set_vslot(g_mfb_vptr, kpi::kSlotMfbGetFramebufferId, mfb_get_framebuffer_id);

    g_dual_lock = kpi_IOLockAlloc();
    if (g_primary.dsi_panel) {
        g_primary.present_lock = kpi_IOLockAlloc();
        g_swaps_lock = kpi_IOLockAlloc();
    }
    if (create_mobile_framebuffer(g_primary, prov)) {
        kpi_IOService_registerService(static_cast<IOService *>(g_primary.mfb_instance), 0u);
        if (!g_primary.dsi_panel) monitor_service::publish(static_cast<IOService *>(g_primary.mfb_instance), monitor_port);
    }
}

}  // namespace

void start_hotplug_monitor(uint32_t mode_arg, bool edid_from_ddc, uint32_t ddc_port, bool firmware_port_known) noexcept;

namespace {

constexpr uint32_t kHvsListAddressMask = scanout_image::capacity - 1;
constexpr uint32_t kHvsAxisMask = 0x1fffu;

struct HvsChannelSnapshot {
    uint32_t ctrl, head, status, list;

    bool enabled() const noexcept { return (ctrl & (1u << 31)) != 0u; }
    bool running() const noexcept { return enabled() && ((status >> 13) & 3u) >= 2u; }
};

HvsChannelSnapshot c0_channel_snapshot(uint32_t channel) noexcept {
    const auto regs = scanout_image::channel(false, channel);
    return {g_hvs.rd32(regs.control0), g_hvs.rd32(regs.head) & kHvsListAddressMask,
            g_hvs.rd32(regs.status), g_hvs.rd32(regs.active) & kHvsListAddressMask};
}

bool read_c0_linear_plane(uint32_t channel, uint32_t list, HvsPlane &plane, uint32_t &ctl0) noexcept {
    // C0 single-plane, linear, unscaled RGBA8888. Source size is word 3,
    // address words 5 and 6, and the optional pitch field is in word 7.
    constexpr uint32_t kEnd = 1u << 31;
    constexpr uint32_t kValid = 1u << 30;
    constexpr uint32_t kAddressModeMask = 7u << 20;
    constexpr uint32_t kUnity = 1u << 15;
    constexpr uint32_t kPixelFormatMask = 0x1fu;
    constexpr uint32_t kRgba8888 = 7u;
    constexpr uint32_t kFirstPlaneWords = 8u;
    if (list + kFirstPlaneWords > kHvsListAddressMask + 1u) return false;

    const uint32_t base = kHvs6DlistOff + list * sizeof(uint32_t);
    ctl0 = g_hvs.rd32(base);
    const uint32_t next = (ctl0 >> 24) & 0x3fu;
    if ((ctl0 & (kEnd | kValid | kAddressModeMask | kUnity | kPixelFormatMask)) !=
        (kValid | kUnity | kRgba8888) || next < kFirstPlaneWords) return false;

    const uint32_t size = g_hvs.rd32(base + 3u * sizeof(uint32_t));
    const uint32_t ptr0 = g_hvs.rd32(base + 5u * sizeof(uint32_t));
    const uint32_t ptr1 = g_hvs.rd32(base + 6u * sizeof(uint32_t));
    const uint32_t pitch = g_hvs.rd32(base + 7u * sizeof(uint32_t)) & kScanoutPitchMask;
    if (c0_channel_snapshot(channel).list != list || g_hvs.rd32(base) != ctl0) return false;
    plane = {(static_cast<uint64_t>(ptr0 & 0xffu) << 32) | ptr1,
             (size & kHvsAxisMask) + 1u, ((size >> 16) & kHvsAxisMask) + 1u, pitch};
    return true;
}

BootHdmiScanout g_boot_scanouts[2]{};
bool g_boot_scanouts_valid = false;

[[gnu::cold, clang::minsize]] void capture_boot_hdmi_scanouts(uint32_t primary_port) noexcept {
    if (!g_primary.fb_is_firmware || g_display_count != 2u || primary_port >= 2u ||
        (!g_hvs.valid() && !g_hvs.map(kHvs6PhysBase, kHvs6MmioSize)) ||
        (g_hvs.rd32(0u) & 0xffu) != 0x53u) return;

    BootHdmiScanout scanouts[2];
    mem_zero(scanouts, sizeof(scanouts));
    for (uint32_t index = 0; index < 2; ++index) {
        uint32_t id = 0;
        mbox::DisplaySettings mode{};
        if (!mbox::get_display_id(index, id) || !mbox::get_display_settings(index, mode)) {
            klog("[pectin:disp] Boot scanout: firmware metadata unavailable for index %u\n", index);
            return;
        }
        const int port = hotplug::hdmi_port_for_display_id(id);
        if (port < 0 || scanouts[port].firmware_id != 0u) {
            klog("[pectin:disp] Boot scanout: unexpected firmware index %u ID=%u\n", index, id);
            return;
        }

        // BCM2712 routes HDMI0 through HVS channel 0 and HDMI1 through 1.
        const uint32_t channel = static_cast<uint32_t>(port);
        const auto snapshot = c0_channel_snapshot(channel);
        HvsPlane plane{};
        uint32_t ctl0 = 0;
        if (!snapshot.running() || !read_c0_linear_plane(channel, snapshot.list, plane, ctl0) ||
            !firmware_scanout_desc<kHostPageSize>(mode, plane, scanouts[port].fb)) {
            klog("[pectin:disp] Boot scanout HDMI%u: no matching linear plane (status=0x%x, ctl0=0x%x)\n",
                 channel, snapshot.status, ctl0);
            return;
        }
        scanouts[port].firmware_index = index;
        scanouts[port].firmware_id = id;
    }

    const auto &primary = scanouts[primary_port];
    if (primary.firmware_index != 0u || primary.fb.phys_addr != g_primary.fb.phys_addr ||
        primary.fb.width != g_primary.fb.width || primary.fb.height != g_primary.fb.height || primary.fb.stride != g_primary.fb.stride) {
        klog("[pectin:disp] Boot scanout HDMI%u does not match the boot console buffer\n", primary_port);
        return;
    }
    if (!firmware_scanouts_disjoint<kHostPageSize>(scanouts[0].fb, scanouts[1].fb)) {
        klog("[pectin:disp] Boot scanout HDMI0 and HDMI1 overlap\n");
        return;
    }
    hdmi_kms::retain_firmware_clocks();
    mem_copy(g_boot_scanouts, scanouts, sizeof(g_boot_scanouts));
    __atomic_store_n(&g_boot_scanouts_valid, true, __ATOMIC_RELEASE);
}

} // namespace

bool boot_hdmi_scanout(uint32_t port, BootHdmiScanout &out) noexcept {
    if (port >= 2u || !__atomic_load_n(&g_boot_scanouts_valid, __ATOMIC_ACQUIRE)) return false;
    out = g_boot_scanouts[port];
    return true;
}

// Only for two verified firmware scanouts before either framebuffer is
// registered. Both output reservations stay alive for the entire transaction.
static bool boot_pair(const mbox::EdidTiming &first, bool copy_console) noexcept {
    const auto &second = g_secondary.edid_mode.timings[0];
    if (g_secondary.port != (g_primary.port ^ 1u)) return false;
    hdmi_kms::BootTarget targets[2];
    for (unsigned i = 0; i != 2u; ++i) {
        auto &d = i ? g_secondary : g_primary;
        auto &storage = i ? g_kms_fb1 : g_kms_fb0;
        const auto &t = i ? second : first;
        const auto stride = (t.width * 4u + 63u) & ~63u;
        const uint64_t bytes = uint64_t(stride) * t.height;
        if (!(t.flags & mbox::kEdidFlagHasDtd) || d.blocked() || d.kms_active ||
            !storage.valid() || storage.size_bytes < bytes ||
            !d.scan1.valid() || d.scan1.size_bytes < bytes ||
            !display_guard::permits(t.pclk_hz, d.edid_mode.max_tmds_mhz, d.edid_mode.scdc_supported)) return false;
        if (!d.fb_lock) d.fb_lock = kpi_IOLockAlloc();
        if (!d.fb_lock) return false;
        targets[i] = {t, storage.phys, stride, list_base(i != 0),
                      d.edid_mode.is_hdmi, d.edid_mode.scdc_supported};
    }
    if (copy_console && !g_text_boot) {
        auto *pixels = reinterpret_cast<uint8_t *>(g_kms_fb0.pixels);
        if (!prepare_boot_frame(g_primary, {pixels, first.width, first.height, targets[0].stride}))
            return false;
        cpu_cache_clean_inv(pixels, targets[0].stride * first.height);
    }
    hdmi_kms::ModeSetResult results[2]{};
    const bool began = hdmi_kms::set_boot_pair(g_primary.port, targets, results);
    if (!began || !results[0].ok || !results[1].ok) {
        if (began) {
            for (unsigned i = 0; i != 2; ++i) {
                auto *d = i ? &g_secondary : &g_primary;
                d->scan_broken = true;
                __atomic_store_n(&d->kms_uncertain, true, __ATOMIC_RELEASE);
            }
        }
        return false;
    }
    // Both ports are already programmed. Publish the descriptors without restarting either output.
    if (!kms_apply_mode(g_primary, first, ModeChange::Boot, nullptr, &results[0]) ||
        !kms_apply_mode(g_secondary, second, ModeChange::Boot, nullptr, &results[1])) {
        g_primary.kms_uncertain = g_secondary.kms_uncertain = true;
        return false;
    }
    g_boot_scanouts[g_secondary.port].fb = g_secondary.fb;
    return true;
}

[[gnu::cold, clang::minsize]] static IOService *publish_provider(IOService *resources, const PE_Video &vid) noexcept {
    void *mod = kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    if (!g_prov_meta.init("PectinPi5Display", &kpi_gMetaClass_IOService, kProvInstanceSize, alloc_null)) {
        if (mod) kpi_OSMetaClass_postModLoad(mod);
        klog("[pectin:display] failed to init PectinPi5Display OSMetaClass\n");
        return nullptr;
    }
    if (mod) kpi_OSMetaClass_postModLoad(mod);

    g_prov_vptr = clone_vtable(kpi_vtable_IOService, kpi::kVtableSlotsIOService);
    g_prov_instance = kpi_IOMallocData(kProvInstanceSize);
    if (!g_prov_vptr || !g_prov_instance) return nullptr;

    mem_zero(g_prov_instance, kProvInstanceSize);
    set_vslot(g_prov_vptr, kpi::kSlotDtorD1, dtor_noop);
    set_vslot(g_prov_vptr, kpi::kSlotDtorD0, dtor_noop);
    set_vslot(g_prov_vptr, kpi::kSlotGetMetaClass, prov_getMetaClass);

    auto *prov = static_cast<IOService *>(g_prov_instance);
    kpi_IOService_ctor(prov, g_prov_meta.as_meta());
    install_vptr(prov, g_prov_vptr);
    kpi_OSMetaClass_instanceConstructed(g_prov_meta.as_meta());

    if (!kpi_IOService_init(prov, nullptr)) return nullptr;
    kpi_IORegistryEntry_setName(prov, "PectinPi5Display", nullptr);
    kpi_IORegistryEntry_setPropStr(prov, "IOClass", "PectinPi5Display");
    kpi_IORegistryEntry_setPropStr(prov, "device_type", "display");
    kpi_IORegistryEntry_setPropU64(prov, "AAPL,boot-display", 1ULL, 32u);
    kpi_IORegistryEntry_setPropU64(prov, "width", vid.v_width, 32u);
    kpi_IORegistryEntry_setPropU64(prov, "height", vid.v_height, 32u);
    kpi_IORegistryEntry_setPropU64(prov, "stride", vid.v_rowBytes, 32u);

    if (!resources || !kpi_IOService_attach(prov, resources)) return nullptr;
    kpi_IOService_start(prov, resources);
    kpi_IOService_registerService(prov, 0u);
    return prov;
}

[[gnu::cold, clang::minsize]] static void attach_boot_framebuffer(IOService *prov) noexcept {
    /* Also attach Apple's built-in IOBootFramebuffer */
    IOService *fb = kpi_IOBootFramebuffer_alloc(&kpi_gMetaClass_IOBootFramebuffer);
    if (fb && kpi_IOService_init(fb, nullptr) && kpi_IOService_attach(fb, prov)) {
        int32_t score = 0;
        if (kpi_IOBootFramebuffer_probe(fb, prov, &score) && vcall<bool>(fb, kpi::kSlotStart, prov)) {
            kpi_IOService_registerService(fb, 0u);
            g_boot_fb = fb;
            klog("[pectin:display] IOBootFramebuffer attached\n");
        } else {
            kpi_OSObject_release(reinterpret_cast<const OSObject *>(fb));
        }
    }
}

// A display on CAM/DISP becomes the only one of this start, in memory of its own. HDMI is unchanged if it fails.
[[gnu::cold, clang::minsize]] static bool start_panel(IOService *platform, PE_Video &vid) noexcept {
    static ScanoutStorage front{};
    const auto &panel = bootdev::display_port().panel;
    auto &d = g_primary;
    if (!front.alloc(panel.bytes(), 65536u)) return false;
    if (!d.scan1.alloc(panel.bytes(), 65536u)) {
        front.release();
        return false;
    }
    // The logo, if the loader has drawn one into the firmware's framebuffer
    if (!g_text_boot && vid.v_depth == 32ul && vid.v_baseAddr && vid.v_baseAddr < kFirmwareLimit) {
        d.fb = {vid.v_baseAddr, static_cast<uint32_t>(vid.v_width), static_cast<uint32_t>(vid.v_height),
                static_cast<uint32_t>(vid.v_rowBytes), static_cast<uint32_t>(vid.v_rowBytes * vid.v_height)};
        d.fb_md = kpi_IOMemoryDescriptor_withPhysicalAddress(d.fb.phys_addr, d.fb.size, kIODirectionInOut);
        auto *pixels = reinterpret_cast<uint8_t *>(front.pixels);
        if (prepare_boot_frame(d, {pixels, panel.x.active, panel.y.active, panel.pitch()}))
            cpu_cache_clean_inv(pixels, panel.bytes());
        if (d.fb_md) kpi_OSObject_release(reinterpret_cast<const OSObject *>(d.fb_md));
        d.fb_md = nullptr;
        d.fb = {};
    }
    const auto vblank = [](uint64_t ticks) {
        __atomic_store_n(&g_primary.vbl_ts_ticks, ticks, __ATOMIC_RELEASE);
        __atomic_add_fetch(&g_primary.vbl_seq, 1ULL, __ATOMIC_ACQ_REL);
        kpi_thread_wakeup_prim(&g_vsync_wake, false, kThreadAwakened);
    };
    if (!dsi::start(front.phys, vblank)) {
        d.scan1.release();
        if (dsi::idle()) front.release();
        return false;
    }
    d.dsi_panel = d.fixed_timing = d.fb_dram = true;
    d.port = panel.port;
    d.fb_md = reinterpret_cast<IOMemoryDescriptor *>(front.desc);
    d.fb_pixels = reinterpret_cast<uint8_t *>(front.pixels);
    d.fb = {front.phys, panel.x.active, panel.y.active, panel.pitch(), panel.bytes()};
    d.fb_frame_bytes = panel.bytes();
    d.active_refresh_mhz = dsi::refresh_mhz();
    g_display_count = 1u;
    vid = {};
    vid.v_baseAddr = front.pixels;
    vid.v_rowBytes = d.fb.stride;
    vid.v_width    = d.fb.width;
    vid.v_height   = d.fb.height;
    vid.v_depth    = 32ul;
    vid.v_display  = g_text_boot ? 0ul : 1ul;
    vid.v_length   = d.fb.size;
    set_boot_console(platform, vid);
    return true;
}

[[gnu::cold, clang::minsize]] bool register_display() noexcept {
    if (g_boot_fb) return true;

    IOService *resources = kpi_IOService_getResourceService();
    g_display_count = mbox::get_num_displays();
    if (g_hvs.valid() || g_hvs.map(kHvs6PhysBase, kHvs6MmioSize)) setup_hvs_eof_irq();
    uint32_t firmware_id = 0u;
    const int firmware_port = mbox::get_display_id(0u, firmware_id)
        ? hotplug::hdmi_port_for_display_id(firmware_id) : -1;
    const bool firmware_port_known = firmware_port >= 0;
    uint32_t ddc_port = firmware_port_known ? static_cast<uint32_t>(firmware_port) : 0u;
    uint32_t ddc_attempts = 0u;
    if (firmware_port_known) {
        klog("[pectin:disp] boot display index 0 ID=%u -> DDC%u\n", firmware_id, ddc_port);
    }
    const bool ddc_read = firmware_port_known
        ? mbox::read_ddc_edid_on_port(ddc_port, g_primary.edid_raw, &g_primary.edid_len, &ddc_attempts)
        : mbox::read_ddc_edid(g_primary.edid_raw, &g_primary.edid_len, &ddc_port, &ddc_attempts);
    const char *edid_src = "none";
    if (ddc_read &&
        mbox::parse_edid_full(g_primary.edid_raw, g_primary.edid_len, g_primary.edid_mode, ddc_port)) {
        g_primary.has_edid = true;
        edid_src = (ddc_port == 0u) ? "ddc0" : "ddc1";
    } else if (mbox::get_edid_block(0u, g_primary.edid_raw) &&
               mbox::parse_edid_full(g_primary.edid_raw, 128u, g_primary.edid_mode)) {
        g_primary.edid_len = 128u;
        g_primary.has_edid = true;
        edid_src = "mbox";
    }
    // A monitor on either HDMI port comes before a display on CAM/DISP.
    const auto &dsi_port = bootdev::display_port();
    if (dsi_port.connected && !g_primary.has_edid && firmware_port_known &&
        mbox::read_ddc_edid_on_port(ddc_port ^ 1u, g_primary.edid_raw, &g_primary.edid_len, &ddc_attempts) &&
        mbox::parse_edid_full(g_primary.edid_raw, g_primary.edid_len, g_primary.edid_mode, ddc_port ^ 1u)) {
        ddc_port ^= 1u;
        g_primary.has_edid = true;
        edid_src = ddc_port ? "ddc1" : "ddc0";
    }
    if (g_primary.has_edid) {
        klog("[pectin:disp] EDID (%s, %uB, attempts=%u): mfg=%s pid=0x%04x name='%s' native=%ux%u@%u.%03uHz (%ux%u cm) timings=%u displays=%u\n",
             edid_src, g_primary.edid_len, ddc_attempts, g_primary.edid_mode.manufacturer, g_primary.edid_mode.product_id,
             g_primary.edid_mode.monitor_name[0] ? g_primary.edid_mode.monitor_name : "HDMI",
             g_primary.edid_mode.width, g_primary.edid_mode.height, g_primary.edid_mode.refresh_mhz / 1000u,
             g_primary.edid_mode.refresh_mhz % 1000u, g_primary.edid_mode.width_cm, g_primary.edid_mode.height_cm,
             g_primary.edid_mode.timing_count, g_display_count);
    } else {
        klog("[pectin:disp] EDID unavailable via DDC0/DDC1 (attempts=%u) or mailbox, displays=%u\n",
             ddc_attempts, g_display_count);
    }

    IOService *platform = kpi_IOService_getPlatform();
    if (!platform) {
        klog("[pectin:display] IOService::getPlatform() returned null\n");
        return false;
    }

    PE_Video vid{};
    const IOReturn kr = kpi_IOPlatformExpert_getConsoleInfo(platform, &vid);
    // Preserve the booter's selection across both framebuffer replacements.
    // PE_Video uses a boolean, while setConsoleInfo takes an operation code.
    g_text_boot = kr == kIOReturnSuccess && vid.v_display == 0;

    for (unsigned i = 0; i < 2u; ++i)
        if (dsi_port.reserved[i] && !(dsi_port.connected && dsi_port.panel.port == i))
            klog("[pectin:dsi] DISP%u is set up for a display that Pectin does not know\n", i);
    if (dsi_port.connected && !g_primary.has_edid && start_panel(platform, vid)) {
        auto *prov = publish_provider(resources, vid);
        if (!prov) return false;
        register_mobile_framebuffer(prov);
        attach_boot_framebuffer(prov);
        return g_primary.mfb_instance != nullptr || g_boot_fb != nullptr;
    }

    /* Choose boot resolution: pi5_res=WxH > EDID preferred > VC 0x00040003 > Stage-1 PE_Video > 1920x1080 */
    uint32_t req_w = 1920u, req_h = 1080u;
    uint32_t boot_w = 0u, boot_h = 0u;
    uint32_t phys_w = 0u, phys_h = 0u;
    const bool has_boot_res = parse_boot_res_arg(boot_w, boot_h);
    if (has_boot_res) {
        req_w = boot_w;
        req_h = boot_h;
    } else if (g_primary.has_edid && g_primary.edid_mode.width >= 640u && g_primary.edid_mode.width <= 3840u &&
               g_primary.edid_mode.height >= 480u && g_primary.edid_mode.height <= 2160u) {
        req_w = g_primary.edid_mode.width;
        req_h = g_primary.edid_mode.height;
    } else if (kr == kIOReturnSuccess && vid.v_baseAddr != 0ul && vid.v_baseAddr < 0x40000000ul &&
               vid.v_width >= 1024ul && vid.v_width <= 3840ul &&
               vid.v_height >= 720ul && vid.v_height <= 2160ul &&
               vid.v_depth == 32ul && vid.v_rowBytes >= vid.v_width * 4ul) {
        req_w = static_cast<uint32_t>(vid.v_width);
        req_h = static_cast<uint32_t>(vid.v_height);
    } else if (mbox::get_physical_wh(&phys_w, &phys_h) &&
               phys_w >= 640u && phys_w <= 3840u && phys_h >= 480u && phys_h <= 2160u) {
        req_w = phys_w;
        req_h = phys_h;
    } else if (kr == kIOReturnSuccess && vid.v_baseAddr != 0ul && vid.v_baseAddr < 0x40000000ul &&
               vid.v_width >= 640ul && vid.v_width <= 3840ul &&
               vid.v_height >= 480ul && vid.v_height <= 2160ul) {
        req_w = static_cast<uint32_t>(vid.v_width);
        req_h = static_cast<uint32_t>(vid.v_height);
    }

    const bool stage1_valid =
        (kr == kIOReturnSuccess && vid.v_baseAddr != 0ul && vid.v_baseAddr < 0x40000000ul &&
         vid.v_width >= 640ul && vid.v_height >= 480ul && vid.v_depth == 32ul &&
         vid.v_rowBytes >= vid.v_width * 4ul);
    const bool stage1_matches =
        stage1_valid && ((vid.v_width == req_w && vid.v_height == req_h) ||
                         g_display_count >= 2u || hdmi_kms::is_supported());

    mbox::FramebufferInfo fbi{};
    if (stage1_matches) {
        g_primary.fb_frame_bytes = static_cast<uint32_t>(vid.v_rowBytes * vid.v_height);
        g_primary.fb_double_buffered = false;
        g_primary.fb_back_idx = 0u;
        g_primary.fb_is_firmware = true;
        klog("[pectin:display] Adopted Stage-1 VideoCore HDMI FB: pa=0x%lx %lux%lu stride=%lu bpp=%lu\n",
             vid.v_baseAddr, vid.v_width, vid.v_height, vid.v_rowBytes, vid.v_depth);
    } else if (alloc_vc_fb_safe(req_w, req_h, fbi) ||
               ((req_w != 1920u || req_h != 1080u) && alloc_vc_fb_safe(1920u, 1080u, fbi)) ||
               alloc_vc_fb_safe(1024u, 768u, fbi)) {
        mem_zero(&vid, sizeof(vid));
        vid.v_baseAddr = static_cast<unsigned long>(fbi.phys_addr);
        vid.v_rowBytes = static_cast<unsigned long>(fbi.pitch);
        vid.v_width    = static_cast<unsigned long>(fbi.width);
        vid.v_height   = static_cast<unsigned long>(fbi.height);
        vid.v_depth    = static_cast<unsigned long>(fbi.depth);
        vid.v_display  = g_text_boot ? 0ul : 1ul;
        vid.v_length   = static_cast<unsigned long>(fbi.size);
        // XNU initialize_screen uses bit 0 to identify a physical address after VM startup.
        auto console = vid;
        console.v_baseAddr |= 1ul;
        set_boot_console(platform, console);
        g_primary.fb_frame_bytes = fbi.pitch * fbi.height;
        g_primary.fb_double_buffered = (fbi.virtual_height >= fbi.height * 2u) &&
                               (fbi.size >= g_primary.fb_frame_bytes * 2u);
        g_primary.fb_back_idx = g_primary.fb_double_buffered ? 1u : 0u;
        g_primary.fb_is_firmware = true;
        klog("[pectin:display] VideoCore HDMI FB allocated: pa=0x%llx %ux%u (vh=%u dbl=%u) stride=%u bpp=%u sz=%u\n",
             static_cast<unsigned long long>(fbi.phys_addr), fbi.width, fbi.height,
             fbi.virtual_height, g_primary.fb_double_buffered ? 1u : 0u, fbi.pitch, fbi.depth, fbi.size);
    } else if (kr == kIOReturnSuccess && vid.v_baseAddr != 0ul && vid.v_width != 0ul && vid.v_height != 0ul) {
        g_primary.fb_frame_bytes = static_cast<uint32_t>(vid.v_rowBytes * vid.v_height);
        g_primary.fb_double_buffered = false;
        g_primary.fb_back_idx = 0u;
        klog("[pectin:display] Headless fallback FB active: pa=0x%lx %lux%lu stride=%lu depth=%lu\n",
             vid.v_baseAddr, vid.v_width, vid.v_height, vid.v_rowBytes, vid.v_depth);
    } else {
        klog("[pectin:display] No VideoCore HDMI or fallback framebuffer available\n");
        return false;
    }

    auto *prov = publish_provider(resources, vid);
    if (!prov) return false;

    g_primary.fb.phys_addr = static_cast<uint64_t>(vid.v_baseAddr);
    g_primary.fb.width     = static_cast<uint32_t>(vid.v_width);
    g_primary.fb.height    = static_cast<uint32_t>(vid.v_height);
    g_primary.fb.stride    = static_cast<uint32_t>(vid.v_rowBytes);
    g_primary.fb.size      = static_cast<uint32_t>(vid.v_length ? vid.v_length : (vid.v_rowBytes * vid.v_height));
    g_primary.fb_md        = kpi_IOMemoryDescriptor_withPhysicalAddress(g_primary.fb.phys_addr, g_primary.fb.size, kIODirectionInOut);

    g_primary.port = ddc_port;
    g_primary.firmware_index = 0u;
    if (firmware_port_known) capture_boot_hdmi_scanouts(static_cast<uint32_t>(firmware_port));
    BootHdmiScanout secondary;
    if (firmware_port_known && boot_hdmi_scanout(ddc_port ^ 1u, secondary)) {
        auto &d = g_secondary;
        d.port = ddc_port ^ 1u;
        d.firmware_index = secondary.firmware_index;
        d.secondary = true;
        d.index = 1u;
        d.fixed_timing = true;
        d.fb = secondary.fb;
        d.fb_frame_bytes = d.fb.size;
        d.has_edid = mbox::read_ddc_edid_on_port(d.port, d.edid_raw, &d.edid_len) &&
                     mbox::parse_edid_full(d.edid_raw, d.edid_len, d.edid_mode, d.port);
        g_secondary_prepared = d.has_edid;
    } else if (hdmi_kms::is_supported()) {
        uint32_t dual_en = 1u;
        (void)kpi_PE_parse_boot_argn("pectin_dual_hdmi", &dual_en, sizeof(dual_en));
        if (dual_en != 0u) {
            auto &d = g_secondary;
            const uint32_t sec_port = ddc_port ^ 1u;
            d.port = sec_port;
            d.firmware_index = 1u;
            d.secondary = true;
            d.index = 1u;
            d.fixed_timing = false;
            if (mbox::read_ddc_edid_on_port(sec_port, d.edid_raw, &d.edid_len) &&
                mbox::parse_edid_full(d.edid_raw, d.edid_len, d.edid_mode, sec_port) &&
                d.edid_mode.timing_count > 0u) {
                d.has_edid = true;
                d.digital_out_state = 1u;
                g_secondary_prepared = true;
                klog("[pectin:disp] Native KMS dual display detected on DDC%u: '%s' %ux%u@%u.%03uHz\n",
                     sec_port, d.edid_mode.monitor_name[0] ? d.edid_mode.monitor_name : "HDMI",
                     d.edid_mode.width, d.edid_mode.height,
                     d.edid_mode.refresh_mhz / 1000u, d.edid_mode.refresh_mhz % 1000u);
            } else {
                /* Always register HDMI0 + HDMI1 as independent IOMFB outputs when pectin_dual_hdmi=1
                 * (matching Mac mini external ports) so plugging a 2nd monitor after a single-display
                 * or headless boot lights it up live without rebooting. */
                d.has_edid = false;
                d.digital_out_state = 0u;
                d.kms_active = false;
                g_secondary_prepared = true;
                klog("[pectin:disp] Native KMS secondary port HDMI%u armed for live hot-plug (standby)\n", sec_port);
            }
        }
    }
    for (uint32_t port = 0; port < 2u; ++port) {
        BootHdmiScanout scanout;
        if (!boot_hdmi_scanout(port, scanout)) continue;
        klog("[pectin:disp] Boot scanout HDMI%u: firmware index=%u ID=%u pa=0x%llx %ux%u stride=%u bytes=%u\n",
             port, scanout.firmware_index, scanout.firmware_id,
             static_cast<unsigned long long>(scanout.fb.phys_addr), scanout.fb.width,
             scanout.fb.height, scanout.fb.stride, scanout.fb.size);
    }

    /* Pre-allocate contiguous XNU DRAM scanout buffers while early-boot RAM is unfragmented,
     * so runtime switches to 2560x2160 PBP / 3840x2160 4K60 or late hot-plugging a 2nd display
     * never fail contiguous DMA allocation after macOS has been running. */
    if (hdmi_kms::is_supported()) {
        constexpr uint32_t kMaxKmsFbBytes = 4096u * 2160u * 4u; /* 33.75 MiB */
        constexpr uint32_t kPbpKmsFbBytes = 2560u * 2160u * 4u; /* 21.09 MiB */
        if (!g_kms_fb0.valid()) {
            if (!g_kms_fb0.alloc(kMaxKmsFbBytes, 65536u)) (void)g_kms_fb0.alloc(kPbpKmsFbBytes, 65536u);
            if (g_kms_fb0.valid()) {
                klog("[pectin:kms] Pre-allocated contiguous DRAM fb0: pa=0x%llx size=%lu bytes\n",
                     static_cast<unsigned long long>(g_kms_fb0.phys),
                     static_cast<unsigned long>(g_kms_fb0.size_bytes));
            }
        }
        if (g_secondary_prepared) {
            if (!g_kms_fb1.valid()) {
                if (!g_kms_fb1.alloc(kMaxKmsFbBytes, 65536u)) (void)g_kms_fb1.alloc(kPbpKmsFbBytes, 65536u);
            }
            if (!g_primary.scan1.valid()) {
                if (!g_primary.scan1.alloc(kMaxKmsFbBytes, 65536u)) (void)g_primary.scan1.alloc(kPbpKmsFbBytes, 65536u);
            }
            if (!g_secondary.scan1.valid()) {
                if (!g_secondary.scan1.alloc(kMaxKmsFbBytes, 65536u)) (void)g_secondary.scan1.alloc(kPbpKmsFbBytes, 65536u);
            }
            if (!g_secondary.has_edid) {
                if (g_kms_fb1.valid()) {
                    constexpr uint32_t kStandbyW = 1920u;
                    constexpr uint32_t kStandbyH = 1080u;
                    constexpr uint32_t kStandbyStride = kStandbyW * 4u;
                    g_secondary.fb = {g_kms_fb1.phys, kStandbyW, kStandbyH, kStandbyStride,
                                      static_cast<uint32_t>(g_kms_fb1.size_bytes)};
                    g_secondary.fb_pixels = reinterpret_cast<uint8_t *>(g_kms_fb1.pixels);
                    g_secondary.fb_frame_bytes = kStandbyStride * kStandbyH;
                    g_secondary.fb_md = reinterpret_cast<IOMemoryDescriptor *>(g_kms_fb1.desc);
                    kpi_OSObject_retain(reinterpret_cast<const OSObject *>(g_secondary.fb_md));
                    g_secondary.fb_is_firmware = true;
                    g_secondary.fb_dram = true;
                    if (!g_secondary.fb_lock) g_secondary.fb_lock = kpi_IOLockAlloc();
                    if (!g_secondary.present_lock) g_secondary.present_lock = kpi_IOLockAlloc();
                } else {
                    g_secondary_prepared = false;
                }
            }
            if (!g_primary.has_edid && g_kms_fb0.valid()) {
                g_primary.fb_dram = true;
                g_primary.kms_active = false;
            }
        }
    }

    bool paired = false;
    /* Native BCM2712 HDMI KMS boot modeset (primary HDMI, and secondary HDMI when dual-display):
     * upgrades each connected display from the bootloader's 1080p cap to its real preferred EDID
     * mode (e.g. 2560x1080, dual 2560x2160 PBP = 5120x2160 5K2K, 3840x2160 4K60, or >60 Hz). */
    if (hdmi_kms::is_supported() && g_primary.has_edid && g_primary.edid_mode.timing_count > 0u) {
        mbox::EdidTiming target;
        mem_zero(&target, sizeof(target));
        bool have_target = false;
        if (has_boot_res && !g_secondary_prepared) {
            for (uint32_t i = 0u; i < g_primary.edid_mode.timing_count; ++i) {
                const auto &t = g_primary.edid_mode.timings[i];
                if (t.width == boot_w && t.height == boot_h && (t.flags & mbox::kEdidFlagHasDtd)) {
                    target = t;
                    have_target = true;
                    break;
                }
            }
            if (!have_target) {
                mbox::compute_cvt_rb_timing(boot_w, boot_h, 60u, target);
                have_target = (target.pclk_hz >= 25000000u && target.pclk_hz <= 600000000u);
            }
        } else {
            const auto &pref = g_primary.edid_mode.timings[0];
            if ((pref.flags & mbox::kEdidFlagHasDtd) && pref.pclk_hz >= 25000000u && pref.pclk_hz <= 600000000u) {
                target = pref;
                have_target = true;
            }
        }
        const uint32_t hz_diff = (target.refresh_mhz > 60000u) ? (target.refresh_mhz - 60000u)
                                                               : (60000u - target.refresh_mhz);
        const bool force_dual_kms = g_secondary_prepared;
        const bool need_boot_kms = have_target &&
            (force_dual_kms || target.width != g_primary.fb.width || target.height != g_primary.fb.height || hz_diff >= 500u);
        // Rate admission belongs in boot_pair or kms_apply_mode. Both
        // firmware outputs must stay reserved if either target is denied.
        if (need_boot_kms) {
            if (!g_primary.fb_lock) g_primary.fb_lock = kpi_IOLockAlloc();
            const auto change = stage1_matches ? ModeChange::AdoptStage1 : ModeChange::Boot;
            uint32_t dual = 1u;
            (void)kpi_PE_parse_boot_argn("pectin_dual_hdmi", &dual, sizeof(dual));
            paired = g_boot_scanouts_valid && g_secondary_prepared && g_secondary.has_edid &&
                     g_secondary.edid_mode.timing_count && dual != 0u;
            if (paired ? boot_pair(target, stage1_matches) : kms_apply_mode(g_primary, target, change)) {
                if (g_boot_scanouts_valid && g_primary.port < 2u) {
                    g_boot_scanouts[g_primary.port].fb = g_primary.fb;
                }
                mem_zero(&vid, sizeof(vid));
                vid.v_baseAddr = reinterpret_cast<uintptr_t>(g_primary.fb_pixels);
                vid.v_rowBytes = static_cast<unsigned long>(g_primary.fb.stride);
                vid.v_width    = static_cast<unsigned long>(g_primary.fb.width);
                vid.v_height   = static_cast<unsigned long>(g_primary.fb.height);
                vid.v_depth    = 32ul;
                vid.v_display  = g_text_boot ? 0ul : 1ul;
                vid.v_length   = g_primary.fb_frame_bytes;
                set_boot_console(platform, vid);
                klog("[pectin:disp] Native KMS boot mode active (HDMI%u): %ux%u@%u.%03uHz pa=0x%llx stride=%u\n",
                     g_primary.port, g_primary.fb.width, g_primary.fb.height,
                     g_primary.active_refresh_mhz / 1000u, g_primary.active_refresh_mhz % 1000u,
                     static_cast<unsigned long long>(g_primary.fb.phys_addr), g_primary.fb.stride);
            }
        }
    }
    if (paired) {
        if (g_primary.blocked() || g_secondary.blocked()) return false;
        // The secondary builds its table before the dual publisher clears
        // fixed_timing. Keep the actual active mode first even on rejection.
        g_secondary.fixed_timing = false;
    }
    if (!paired && g_secondary_prepared && hdmi_kms::is_supported() && g_secondary.has_edid &&
        g_secondary.edid_mode.timing_count > 0u) {
        const auto &pref = g_secondary.edid_mode.timings[0];
        const uint32_t hz_diff = (pref.refresh_mhz > 60000u) ? (pref.refresh_mhz - 60000u)
                                                             : (60000u - pref.refresh_mhz);
        const bool need_sec_kms = (pref.flags & mbox::kEdidFlagHasDtd) &&
            pref.pclk_hz >= 25000000u && pref.pclk_hz <= 600000000u &&
            display_guard::permits(pref.pclk_hz, g_secondary.edid_mode.max_tmds_mhz, g_secondary.edid_mode.scdc_supported) &&
            (!g_boot_scanouts_valid || pref.width != g_secondary.fb.width || pref.height != g_secondary.fb.height || hz_diff >= 500u);
        if (need_sec_kms) {
            if (!g_secondary.fb_lock) g_secondary.fb_lock = kpi_IOLockAlloc();
            if (kms_apply_mode(g_secondary, pref, ModeChange::Boot)) {
                if (g_boot_scanouts_valid && g_secondary.port < 2u) {
                    g_boot_scanouts[g_secondary.port].fb = g_secondary.fb;
                }
                klog("[pectin:disp] Native KMS secondary boot mode active (HDMI%u): %ux%u@%u.%03uHz pa=0x%llx stride=%u\n",
                     g_secondary.port, g_secondary.fb.width, g_secondary.fb.height,
                     g_secondary.active_refresh_mhz / 1000u, g_secondary.active_refresh_mhz % 1000u,
                     static_cast<unsigned long long>(g_secondary.fb.phys_addr), g_secondary.fb.stride);
            }
        }
    }

    // Both the registry property and GetDigitalOutState are visible at registration.
    uint32_t hotplug_mode = 1u;
    (void)kpi_PE_parse_boot_argn("pi5_hotplug", &hotplug_mode, sizeof(hotplug_mode));
    g_primary.digital_out_state = hotplug::connected_at_boot(g_primary.fb_is_firmware, hotplug_mode);
    register_mobile_framebuffer(prov);

    /* Prepare the HVS desktop and cursor planes. */
    hvs_cursor_init(g_primary);

    register_dual_boot_display();

    attach_boot_framebuffer(prov);
    if (g_hvs.valid()) hdmi_audio::use_display(g_hvs.rd32(0) & 0xff);
    /* Share the boot EDID before the hot-plug thread starts owning the DDC bus. */
    if (!g_primary.blocked() && g_primary.fb_is_firmware && g_primary.has_edid && edid_src[0] == 'd') {
        hdmi_audio::reconnect_sink(g_primary.port, g_primary.edid_raw, g_primary.edid_len,
                                   g_primary.edid_mode.monitor_name);
    }
    if (dual_displays_published() && g_secondary.has_edid) {
        hdmi_audio::reconnect_sink(g_secondary.port, g_secondary.edid_raw, g_secondary.edid_len,
                                   g_secondary.edid_mode.monitor_name);
    }
    /* From here on the display follows the monitor (HDMI hot-plug). */
    if (g_primary.mfb_instance) {
        start_hotplug_monitor(hotplug_mode, g_primary.has_edid && edid_src[0] == 'd', ddc_port, firmware_port_known);
    }
    return g_primary.mfb_instance != nullptr || g_boot_fb != nullptr;
}

const FramebufferDesc &active_fb() noexcept { return g_primary.fb; }

uint32_t fb_generation() noexcept { return g_primary.fb_generation; }

uint32_t fb_snapshot(FramebufferDesc &out, uint32_t display) noexcept {
    auto &d = display ? g_secondary : g_primary;
    if (d.fb_lock) kpi_IOLockLock(d.fb_lock);
    out = d.fb;
    const uint32_t gen = d.fb_phys_gen;
    if (d.fb_lock) kpi_IOLockUnlock(d.fb_lock);
    return gen;
}

bool fb_is_dram(uint32_t display) noexcept {
    return __atomic_load_n(&(display ? g_secondary : g_primary).fb_dram, __ATOMIC_ACQUIRE);
}

IOMemoryDescriptor *retain_fb_memory(uint32_t display) noexcept {
    auto &d = display ? g_secondary : g_primary;
    if (d.fb_lock) kpi_IOLockLock(d.fb_lock);
    IOMemoryDescriptor *md = d.fb_md;
    if (md) kpi_OSObject_retain(reinterpret_cast<const OSObject *>(md));
    if (d.fb_lock) kpi_IOLockUnlock(d.fb_lock);
    return md;
}

/* =========================================================================
 * Tear-free scanout: two framebuffers, flipped on the HVS6 display list.
 *
 * Buffer 0 is the firmware framebuffer (g_primary.fb), buffer 1 a physically contiguous copy of the same
 * size and pitch. The V3D client renders a whole frame into the buffer that is not scanned out
 * (scanout_acquire), then scanout_flip() rewrites the primary plane's address in a fresh display
 * list slot and arms it in SCALER6_DISPX_LPTRS. HVS6 takes the armed list at the start of the
 * next frame, so a frame is never shown half old, half new. A buffer is handed out for rendering
 * only once the flip away from it has been taken over by the hardware (scanout_latched_locked).
 * Uses the same HVS6 display lists as cursor-only updates and is
 * not used with the firmware virtual-offset double buffer (g_primary.fb_double_buffered).
 * ========================================================================= */
namespace {

uint64_t scan_phys(DisplayState &d, uint32_t idx) noexcept { return idx ? static_cast<uint64_t>(d.scan1.phys) : d.fb.phys_addr; }

uint32_t hvs_frame_count(DisplayState &d) noexcept {
    return (g_hvs.rd32(hvs_status_reg(d.hvs_ch)) >> 16) & 0x3fu; /* SCALER6_DISPX_STATUS_FRCNT */
}

/* Has HVS6 taken over the last armed display list? Either the list it executes (DISPX_DL.LACT) is
 * the armed head and scans the armed buffer, or two frame-counter steps have passed since it was
 * armed (at least one frame start, where LPTRS is latched, lies in between). */
bool scanout_latched_locked(DisplayState &d) noexcept {
    if (!d.scan_pending) return true;
    auto retire = [&d](bool confirmed) noexcept {
        d.scan_stats.settle(confirmed);
        d.scan_pending = false;
        return true;
    };
    if (d.dsi_panel) return dsi::reached(dsi::frame(), d.scan_arm_frcnt) && retire(true);
    /* a disabled display channel (DPMS off, mode change) scans nothing out: the armed list is
     * taken when it starts again, and no buffer can tear until then. (INIT/RUN/EOF are phases of a
     * running channel and do not count.) */
    if (((g_hvs.rd32(hvs_status_reg(d.hvs_ch)) >> 13) & 3u) == 0u) { /* SCALER6_DISPX_STATUS_MODE_DISABLED */
        return retire(false);
    }
    const uint32_t lact = g_hvs.rd32(hvs_dl_reg(d.hvs_ch)) & 0xfffu;
    const uint32_t armed = g_hvs.rd32(hvs_lptrs_reg(d.hvs_ch)) & 0xfffu;
    if (lact == armed) {
        const uint32_t base = kHvs6DlistOff + lact * 4u;
        const auto pointer = base + hvs::pointer_word(g_hvs.rd32(base)) * 4u;
        const uint32_t low = g_hvs.rd32(pointer + 4u);
        if (low == static_cast<uint32_t>(d.scan_address)) {
            const uint64_t high = g_hvs.rd32(pointer) & 0xffu;
            // Keep the existing reuse decision. Count only a verified
            // 40-bit address with the same list still active.
            return retire(((high << 32) | low) == d.scan_address &&
                          (g_hvs.rd32(hvs_dl_reg(d.hvs_ch)) & 0xfffu) == lact);
        }
    }
    if (((hvs_frame_count(d) - d.scan_arm_frcnt) & 0x3fu) >= 2u) return retire(false);
    return false;
}

void scanout_arm_locked(DisplayState &d, uint32_t idx, Raster layout = {}) noexcept {
    if (d.blocked()) return;
    d.scan_layout = layout;
    const uint64_t pa = scan_phys(d, idx);
    d.scan_front = idx;
    d.scan_address = pa;
    d.scan_stats.settle();
    d.scan_pending = true;
    if (d.dsi_panel) {
        d.scan_arm_frcnt = dsi::flip(pa);
        return;
    }
    d.hvs_primary[5] = (d.hvs_primary[5] & ~0xffu) | static_cast<uint32_t>((pa >> 32) & 0xffu); /* PTR0 upper addr */
    d.hvs_primary[6] = static_cast<uint32_t>(pa & 0xffffffffu);                                 /* PTR1 */
    asm volatile("dsb sy" ::: "memory");
    commit_planes_locked(d); /* new list: primary plane (this buffer) + cursor plane, armed in LPTRS */
    d.scan_arm_frcnt = hvs_frame_count(d);
}

// Retained firmware geometry can exceed the smaller boot reservation.
static bool scanout_capacity(const DisplayState &d) noexcept {
    const auto bytes = uint64_t(d.fb.stride) * d.fb.height;
    return bytes && bytes <= d.fb.size && bytes <= d.scan1.size_bytes;
}

bool scanout_setup(DisplayState &d) noexcept {
    if (d.blocked()) return false;
    if (d.scan_broken) return false;
    if (d.scan1.valid()) return scanout_capacity(d);
    if (!d.hvs_cursor_ready && d.fb.phys_addr != 0ULL) hvs_cursor_init(d);
    if (!d.hvs_cursor_ready || !d.cursor_memory.valid() || d.fb_double_buffered || !d.fb_lock || !d.fb_pixels ||
        d.fb.phys_addr == 0ULL || (d.hvs_primary[6] & 0x3FFFFFFFu) != static_cast<uint32_t>(d.fb.phys_addr & 0x3FFFFFFFu)) {
        d.scan_broken = true;
        klog("[pectin:scanout] two-buffer scanout unavailable (hvs=%u cursor=%u fwdbl=%u)\n",
             d.hvs_cursor_ready ? 1u : 0u, d.cursor_memory.valid() ? 1u : 0u, d.fb_double_buffered ? 1u : 0u);
        return false;
    }
    /* hot-plug may move d.fb meanwhile: work on a snapshot, commit only if it is still current
     * (the previous framebuffer mapping stays valid for one more change) */
    kpi_IOLockLock(d.fb_lock);
    const FramebufferDesc fb = d.fb;
    uint8_t *const fb_pixels = d.fb_pixels;
    const uint32_t gen = d.fb_phys_gen;
    kpi_IOLockUnlock(d.fb_lock);
    const size_t bytes = static_cast<size_t>(fb.stride) * fb.height;
    ScanoutStorage r{};
    if (bytes == 0u || bytes > fb.size || !r.alloc(bytes, 65536u)) {
        d.scan_broken = true;
        klog("[pectin:scanout] second scanout buffer (%lu bytes) could not be allocated: single buffer\n",
             static_cast<unsigned long>(bytes));
        return false;
    }
    // Allocate unlocked, but validate before touching a possibly retired source.
    kpi_IOLockLock(d.fb_lock);
    if (gen != d.fb_phys_gen || d.blocked() || d.scan_broken || d.scan1.valid()) {
        const bool ready = !d.blocked() && !d.scan_broken && d.scan1.valid() && scanout_capacity(d);
        kpi_IOLockUnlock(d.fb_lock);
        r.release();
        return ready;
    }
    // V3D can bypass the CPU cache. Invalidate stale lines before copying the live frame.
    cpu_cache_clean_inv(fb_pixels, bytes);
    mem_copy(reinterpret_cast<void *>(r.pixels), fb_pixels, bytes);
    asm volatile("dsb sy" ::: "memory");
    d.scan1 = r;
    d.scan_front = 0u;
    d.scan_stats.settle();
    d.scan_pending = false;
    kpi_IOLockUnlock(d.fb_lock);
    klog("[pectin:scanout] two-buffer scanout ready: fb0 pa=0x%llx fb1 pa=0x%llx %ux%u stride=%u ch%u\n",
         static_cast<unsigned long long>(d.fb.phys_addr), static_cast<unsigned long long>(d.scan1.phys),
         d.fb.width, d.fb.height, d.fb.stride, d.hvs_ch);
    return true;
}

}  // namespace

static ScanoutResult scanout_acquire_for_display(DisplayState &d, uintptr_t owner, uint64_t timeout_us, ScanoutBuffer &out) noexcept {
    if (!scanout_setup(d)) return ScanoutResult::kUnavailable;
    kpi_IOLockLock(d.fb_lock);
    if (d.scan_broken || d.blocked() || !d.scan1.valid() || !scanout_capacity(d)) { kpi_IOLockUnlock(d.fb_lock); return ScanoutResult::kUnavailable; }
    if (d.scan_owner != 0u && d.scan_owner != owner) { kpi_IOLockUnlock(d.fb_lock); return ScanoutResult::kBusy; }
    d.scan_owner = owner;
    const uint32_t generation = d.fb_phys_gen;
    const uint64_t start = now_usec();
    bool waited = false;
    FlipWait wait;
    while (!scanout_latched_locked(d)) {
        if (now_usec() - start >= timeout_us) {
            if (d.dsi_panel || dual_displays_published()) {
                // Both buffers may still be in use. Leave the armed flip in
                // place so a later swap can acquire the back buffer safely.
                kpi_IOLockUnlock(d.fb_lock);
                return ScanoutResult::kUnavailable;
            }
            /* HVS6 did not take over an armed list within the timeout (it normally takes one frame):
             * give up on flipping for good and scan out buffer 0 again */
            const uint32_t front = d.scan_front;
            d.scan_broken = true;
            if (front != 0u) {
                mem_copy(d.fb_pixels, reinterpret_cast<const void *>(d.scan1.pixels),
                         static_cast<size_t>(d.fb.stride) * d.fb.height);
                cpu_cache_clean_inv(d.fb_pixels, static_cast<size_t>(d.fb.stride) * d.fb.height);
                scanout_arm_locked(d, 0u);
            }
            d.scan_stats.settle();
            d.scan_pending = false;
            kpi_IOLockUnlock(d.fb_lock);
            klog("[pectin:scanout] flip to buffer %u not taken over in %llu us (frcnt %u -> %u): single buffer\n",
                 front, static_cast<unsigned long long>(timeout_us), d.scan_arm_frcnt, hvs_frame_count(d));
            return ScanoutResult::kUnavailable;
        }
        waited = true;
        if (d.dsi_panel) {
            const uint32_t shown = dsi::frame();
            if (scanout_latched_locked(d)) break;
            const uint64_t elapsed = now_usec() - start;
            kpi_IOLockUnlock(d.fb_lock);
            if (elapsed < timeout_us) dsi::wait_frame(shown, timeout_us - elapsed);
        } else if (g_hvs_irq_enabled) {
            const uint64_t elapsed = now_usec() - start;
            const uint64_t rem_us = (elapsed < timeout_us) ? (timeout_us - elapsed) : 1u;
            const uint32_t eof_bit = hvs_eof_bit(d.hvs_ch);
            g_hvs_intc.wr32(kL2CpuClear, eof_bit);
            if (scanout_latched_locked(d)) break;
            uint64_t now_abs = 0, delta_abs = 0;
            kpi_clock_get_uptime(&now_abs);
            kpi_nanoseconds_to_absolutetime(wait.sleep_us(rem_us) * 1000ull, &delta_abs);
            const int wres = kpi_assert_wait_deadline(&d.scan_pending, 0, now_abs + delta_abs);
            g_hvs_intc.wr32(kL2CpuMaskClear, eof_bit);
            kpi_IOLockUnlock(d.fb_lock);
            wait.woke(wres == kThreadWaiting && kpi_thread_block(nullptr) == kThreadAwakened);
            if ((__atomic_load_n(&g_vsync_eof_mask, __ATOMIC_ACQUIRE) & eof_bit) == 0u)
                g_hvs_intc.wr32(kL2CpuMaskSet, eof_bit);
        } else {
            kpi_IOLockUnlock(d.fb_lock);
            kpi_IOSleep(1u);
        }
        kpi_IOLockLock(d.fb_lock);
        if (d.blocked() || d.scan_broken || !d.scan1.valid() || !scanout_capacity(d) ||
            d.scan_owner != owner || d.fb_phys_gen != generation) {
            kpi_IOLockUnlock(d.fb_lock);
            return ScanoutResult::kUnavailable;
        }
    }
    if (waited) ++d.scan_waits;
    out.index = d.scan_front ^ 1u;
    out.front = d.scan_front;
    out.phys = scan_phys(d, out.index);
    out.size = static_cast<uint32_t>(static_cast<size_t>(d.fb.stride) * d.fb.height);
    kpi_IOLockUnlock(d.fb_lock);
    return ScanoutResult::kOk;
}

static ScanoutResult scanout_flip_for_display(DisplayState &d, uintptr_t owner, uint32_t index,
                                              uint32_t *out_frame, Raster layout = {}) noexcept {
    if (index > 1u || !d.scan1.valid() || !d.fb_lock) return ScanoutResult::kUnavailable;
    if (d.dsi_panel && layout.width) return ScanoutResult::kBadState;   // nothing scales it
    kpi_IOLockLock(d.fb_lock);
    if (d.scan_broken || d.blocked() || !d.scan1.valid()) { kpi_IOLockUnlock(d.fb_lock); return ScanoutResult::kUnavailable; }
    if (d.scan_owner != owner) { kpi_IOLockUnlock(d.fb_lock); return ScanoutResult::kBusy; }
    /* only the buffer handed out by scanout_acquire may be flipped to */
    if (index == d.scan_front || !scanout_latched_locked(d)) {
        kpi_IOLockUnlock(d.fb_lock);
        return ScanoutResult::kBadState;
    }
    if (!d.secondary && g_film.layers.flipped()) film_ended_locked();
    scanout_arm_locked(d, index, layout);
    d.scan_stats.arm();
    if (out_frame) *out_frame = d.scan_arm_frcnt;
    const uint64_t flips = d.scan_stats.armed, waits = d.scan_waits;
    kpi_IOLockUnlock(d.fb_lock);
    if (flips <= 4u || (flips % 3600u) == 0u)
        klog("[pectin:scanout] flip #%llu -> buffer %u (frcnt %u, acquires that waited for vblank: %llu)\n",
             static_cast<unsigned long long>(flips), index, d.scan_arm_frcnt, static_cast<unsigned long long>(waits));
    return ScanoutResult::kOk;
}

static void scanout_release_for_display(DisplayState &d, uintptr_t owner) noexcept {
    /* (d.scan1 may be unset while a hot-plug size change waits for its reallocation: the owner
     * is still dropped) */
    if (!d.fb_lock || owner == 0u) return;
    kpi_IOLockLock(d.fb_lock);
    if (d.scan_owner == owner) {
        const bool filmed = !d.secondary && g_film.layers.forget();
        if (filmed) film_ended_locked();
        const bool placed = d.desktop_area.width != 0 || filmed;
        d.desktop_area = {};
        /* the flipping client is gone: put its last frame into buffer 0 and scan that out again,
         * so every other writer of the firmware framebuffer is visible */
        if (d.scan_layout.width && !d.scan_broken) {
            // A compact source cannot be exposed as the firmware's native raster.
            mem_zero(d.fb_pixels, d.fb_frame_bytes);
            cpu_cache_clean_inv(d.fb_pixels, d.fb_frame_bytes);
            scanout_arm_locked(d, 0u);
        } else if (d.scan_front != 0u && !d.scan_broken && d.scan1.valid()) {
            mem_copy(d.fb_pixels, reinterpret_cast<const void *>(d.scan1.pixels),
                     static_cast<size_t>(d.fb.stride) * d.fb.height);
            cpu_cache_clean_inv(d.fb_pixels, static_cast<size_t>(d.fb.stride) * d.fb.height);
            scanout_arm_locked(d, 0u);
        } else if (placed) {
            commit_planes_locked(d);
        }
        d.scan_owner = 0u;
    }
    kpi_IOLockUnlock(d.fb_lock);
}

ScanoutStats scanout_stats(uint32_t display) noexcept {
    auto &d = display ? g_secondary : g_primary;
    if (!d.fb_lock) return {};
    kpi_IOLockLock(d.fb_lock);
    auto stats = d.scan_stats;
    kpi_IOLockUnlock(d.fb_lock);
    stats.presentation = d.conversions.snapshot();
    return stats;
}

ScanoutResult scanout_acquire(uintptr_t owner, uint64_t timeout_us, ScanoutBuffer &out) noexcept {
    return scanout_acquire_for_display(g_primary, owner, timeout_us, out);
}

ScanoutResult scanout_flip(uintptr_t owner, uint32_t index, uint32_t *out_frame) noexcept {
    return scanout_flip_for_display(g_primary, owner, index, out_frame);
}

void scanout_release(uintptr_t owner) noexcept {
    scanout_release_for_display(g_primary, owner);
}

uint32_t addon_displays() noexcept {
    if (!dual_displays_published()) return 1u;
    uint32_t n = 2u;
    while (n < 2u + kCardDisplays && card_display(n - 2u)) ++n;
    return n;
}

[[clang::minsize]] bool addon_view(uint32_t display, addon_scanout &out) noexcept {
    if (display >= addon_displays()) return false;
    auto &d = display > 1u ? *card_display(display - 2u) : display ? g_secondary : g_primary;
    if ((!d.fb.phys_addr && !d.on_card()) || !d.fb_lock || d.fb.hdr_white) return false;
    __atomic_store_n(&addon_of(d).seen_us, now_usec(), __ATOMIC_RELEASE);
    if (__atomic_load_n(&d.digital_out_state, __ATOMIC_ACQUIRE) != 0u) {
        if (!addon_of(d).gone) addon_of(d).away = false;
    } else if (display || addon_of(d).away) {
        return false;
    }
    kpi_IOLockLock(d.fb_lock);
    const bool native = !d.scan_layout.width;
    out.phys = d.scan_address && !d.scan_broken ? d.scan_address : d.fb.phys_addr;
    out.width = native ? d.fb.width : d.scan_layout.width;
    out.height = native ? d.fb.height : d.scan_layout.height;
    out.pitch = native ? d.fb.stride : d.scan_layout.pitch;
    out.flip = d.on_card() ? d.active_refresh_mhz : static_cast<uint32_t>(d.scan_stats.armed);
    const auto &c = d.pointer.rect;
    const bool shown = d.cursor_memory.valid() && c.width > 0 && c.height > 0;
    out.cursor = shown ? d.cursor_memory.phys + d.cursor_storage.current * cursor::bank_bytes : 0u;
    out.cursor_x = c.x;
    out.cursor_y = c.y;
    // The bitmap's size: the display controller may show it scaled to c.
    out.cursor_w = uint32_t(d.pointer.width);
    out.cursor_h = uint32_t(d.pointer.height);
    out.cursor_pitch = cursor::row_bytes(uint32_t(d.pointer.width));
    out.swap = __atomic_load_n(&addon_of(d).swap, __ATOMIC_ACQUIRE);
    kpi_IOLockUnlock(d.fb_lock);
    return true;
}

[[clang::minsize]] bool addon_off(uint32_t display) noexcept {
    if (display >= addon_displays()) return false;
    const auto &d = display > 1u ? *card_display(display - 2u) : display ? g_secondary : g_primary;
    return __atomic_load_n(&d.blanked, __ATOMIC_ACQUIRE);
}

[[clang::minsize]] ScanoutResult addon_target(uint32_t display, uintptr_t owner, addon_scanout &out) noexcept {
    if (display > 1u || display >= addon_displays()) return ScanoutResult::kUnavailable;
    auto &d = display ? g_secondary : g_primary;
    __atomic_store_n(&addon_of(d).asked_us, now_usec(), __ATOMIC_RELEASE);
    if (__atomic_load_n(&d.digital_out_state, __ATOMIC_ACQUIRE) == 0u ||
        __atomic_load_n(&addon_of(d).holds, __ATOMIC_ACQUIRE) || d.fb.hdr_white) return ScanoutResult::kUnavailable;
    if (d.signal == DisplayState::Signal::off) return ScanoutResult::kBusy;
    // scanout_setup() gives up on two buffers for good when the output is not running.
    if (dual_swaps_active() || !d.hvs_cursor_ready || !scanout_setup(d)) return ScanoutResult::kBusy;
    auto result = ScanoutResult::kBusy;
    kpi_IOLockLock(d.fb_lock);
    // Check the routing again under the lock: enable_display_swaps() publishes its owner, then takes the display.
    if (owner && !dual_swaps_active() && d.hvs_cursor_ready && !d.blocked() && !d.scan_broken && d.scan1.valid() &&
        scanout_capacity(d) && (d.scan_owner == 0u || d.scan_owner == owner)) {
        result = ScanoutResult::kBadState;
        if (scanout_latched_locked(d)) {
            d.scan_owner = owner;
            out.flip = d.scan_front ^ 1u;
            out.phys = scan_phys(d, out.flip);
            out.width = d.fb.width;
            out.height = d.fb.height;
            out.pitch = d.fb.stride;
            out.swap = __atomic_load_n(&addon_of(d).swap, __ATOMIC_ACQUIRE);
            result = ScanoutResult::kOk;
        }
    }
    kpi_IOLockUnlock(d.fb_lock);
    return result;
}

bool addon_flip(uint32_t display, uintptr_t owner, uint32_t index) noexcept {
    return owner && display < 2u &&
           scanout_flip_for_display(display ? g_secondary : g_primary, owner, index, nullptr) == ScanoutResult::kOk;
}

void addon_release(uintptr_t owner) noexcept {
    scanout_release_for_display(g_primary, owner);
    scanout_release_for_display(g_secondary, owner);
}

IOMemoryDescriptor *retain_scanout_memory(uint32_t index, uint32_t display) noexcept {
    if (index == 0u) return retain_fb_memory(display);
    auto &d = display ? g_secondary : g_primary;
    if (index != 1u || !d.fb_lock) return nullptr;
    kpi_IOLockLock(d.fb_lock);
    if (!d.scan1.valid() || d.blocked() || d.scan_broken) {
        kpi_IOLockUnlock(d.fb_lock);
        return nullptr;
    }
    auto *md = reinterpret_cast<IOMemoryDescriptor *>(d.scan1.desc);
    kpi_OSObject_retain(reinterpret_cast<const OSObject *>(md));
    kpi_IOLockUnlock(d.fb_lock);
    return md;
}

namespace {

[[gnu::cold, clang::minsize]] bool prepare_dual_scanout(DisplayState &d) noexcept {
    // A prepared secondary may have EDID but no usable firmware or native buffer.
    if (!d.fb.phys_addr || !d.fb.size) return false;
    if (!d.present_lock) d.present_lock = kpi_IOLockAlloc();
    if (!g_swaps_lock) g_swaps_lock = kpi_IOLockAlloc();
    if (!d.fb_lock) d.fb_lock = kpi_IOLockAlloc();
    if (!d.fb_md) d.fb_md = kpi_IOMemoryDescriptor_withPhysicalAddress(d.fb.phys_addr, d.fb.size, kIODirectionInOut);
    if (!d.fb_map && d.fb_md) d.fb_map = kpi_IOMemoryDescriptor_map(d.fb_md, 0u);
    if (!d.fb_pixels && d.fb_map) {
        d.fb_pixels = reinterpret_cast<uint8_t *>(kpi_IOMemoryMap_getVirtualAddress(d.fb_map));
    }
    if (!d.fb_lock || !d.present_lock || !d.fb_pixels) return false;
    hvs_cursor_init(d);
    if (!d.hvs_cursor_ready || d.hvs_ch != d.port) return false;
    kpi_IOLockLock(d.fb_lock);
    // PTR2 can read as zero in the boot list. The matched firmware mode
    // supplies the pitch for driver-owned display lists and TFU writes.
    d.hvs_primary[7] = (d.hvs_primary[7] & ~kScanoutPitchMask) | d.fb.stride;
    kpi_IOLockUnlock(d.fb_lock);
    return scanout_setup(d);
}

/* a picture is prepared in the back buffer. A client that never sends its swap blocks others this long. */
constexpr uint64_t kDirectHoldUs = 100000ULL;
bool direct_held_locked(const DisplayState &d) noexcept {
    return d.direct_state != 0u && d.direct_gen == d.fb_phys_gen && now_usec() - d.direct_time < kDirectHoldUs;
}

/* 1 the picture's GPU job is done, 0 not yet, -1 it failed */
int direct_job_locked(DisplayState &d) noexcept {
    if (d.direct_seq == 0ULL) return 1;
    v3d::QueueStatus st;
    if (!v3d::wait_seqno(d.direct_seq, 0, st)) return 0;
    return st.outcome == v3d::JobOutcome::Succeeded ? 1 : -1;
}

/* The swap has come and the job is over: flip to the picture, or drop it if the job failed. */
void direct_show_locked(DisplayState &d, bool good) noexcept {
    const uintptr_t owner = __atomic_load_n(&g_dual_owner, __ATOMIC_ACQUIRE);
    const bool current = d.direct_gen == d.fb_phys_gen;
    d.direct_state = 0u;
    __atomic_store_n(&d.direct_seq, 0ULL, __ATOMIC_SEQ_CST);
    if (!good) d.conversions.failed();
    if (good && current && owner && scanout_flip_for_display(d, owner, d.direct_index, nullptr, d.direct_layout) == ScanoutResult::kOk) {
        d.direct_shown = d.direct_sid;
        tint_shown(d, d.direct_sid, d.direct_tint);
        if (++d.direct_flips <= 3u || (d.direct_flips % 36000u) == 0u) {
            klog("[pectin:direct] flip #%llu surface=%u buffer=%u, left out %llu\n",
                 static_cast<unsigned long long>(d.direct_flips), d.direct_sid, d.direct_index,
                 static_cast<unsigned long long>(d.direct_skips));
        }
    } else {
        d.direct_shown = 0u;
    }
}

/* A picture that only waits for its GPU job: let it be shown before anything else happens to the buffers.
 * Gives present_lock up while it waits. */
void direct_settle_locked(DisplayState &d) noexcept {
    if (d.direct_state != 3u) return;
    const uint64_t seq = d.direct_seq;
    kpi_IOLockUnlock(d.present_lock);
    v3d::QueueStatus st;
    const bool done = v3d::wait_seqno(seq, 1000000ULL, st);
    kpi_IOLockLock(d.present_lock);
    if (d.direct_state == 3u && d.direct_seq == seq) direct_show_locked(d, done && st.outcome == v3d::JobOutcome::Succeeded);
}

/* May the picture on the screen be drawn again, or does macOS have a newer one? The caller holds present_lock. */
bool may_draw_again_locked(const DisplayState &d, uint32_t sid) noexcept {
    const uint32_t display = d.secondary ? 1u : 0u;
    kpi_IOLockLock(g_swaps_lock);
    const bool shown = g_tints.stale(display) && g_tints.display[display].surface == sid && !g_awaited.drawing(sid);
    kpi_IOLockUnlock(g_swaps_lock);
    return shown && tint::free(d.direct_state, now_usec() - d.direct_time);
}

IOReturn present_surface(DisplayState &d, task_t task, uint32_t sid, bool again = false) noexcept {
    const auto owner = __atomic_load_n(&g_dual_owner, __ATOMIC_ACQUIRE);
    if (!owner || !d.present_lock || !__atomic_load_n(&d.digital_out_state, __ATOMIC_ACQUIRE)) {
        return kIOReturnNotReady;
    }

    const uint64_t begin = now_usec();
    kpi_IOLockLock(d.present_lock);
    const uint64_t locked = now_usec();
    if (d.direct_state == 3u) {
        if (d.direct_sid == sid) {   // swapped already, its GPU job still runs
            kpi_IOLockUnlock(d.present_lock);
            return kIOReturnSuccess;
        }
        direct_settle_locked(d);     // an older picture first
    }
    ScanoutBuffer back{};
    IOReturn ret = kIOReturnNotReady;
    if (d.present_failed || __atomic_load_n(&g_dual_owner, __ATOMIC_ACQUIRE) != owner ||
        __atomic_load_n(&g_dual_task, __ATOMIC_ACQUIRE) != task) {
        kpi_IOLockUnlock(d.present_lock);
        return ret;
    }
    if (again) {
        if (!may_draw_again_locked(d, sid)) {
            kpi_IOLockUnlock(d.present_lock);
            return kIOReturnBusy;
        }
        d.direct_shown = 0u;
    } else if (d.again.waits(d.direct_state, now_usec() - d.direct_time)) {
        // The old picture is being drawn into the back buffer once more. Swap as soon as that is over. Its shader may
        // have to be compiled, so this can take longer than a picture of macOS is held.
        d.again.swap(sid, d.direct_sid);
        kpi_IOLockUnlock(d.present_lock);
        return kIOReturnSuccess;
    }

    // A copy may be needed even before the first direct flip. Preserve
    // prepared and already shown images. Other surfaces can be rejected
    // before waiting for a buffer if they lack a required conversion.
    // A real copy still resolves its input again under both GPU locks.
    if (!d.dsi_panel && !d.direct_state && d.direct_shown != sid && d.fb_lock) {
        const auto start = now_usec();
        kpi_IOLockLock(d.fb_lock);
        const bool active = d.scan_owner == owner && !d.scan_broken && d.scan1.valid();
        kpi_IOLockUnlock(d.fb_lock);
        CopyTiming waits{};
        if (active && v3d::missing_conversion(sid, task, owner, d.fb.hdr_white, waits)) {
            d.conversions.reject_before_acquire(locked - begin, waits, now_usec() - start);
            kpi_IOLockUnlock(d.present_lock);
            return kIOReturnUnsupported;
        }
    }
    const uint64_t acquiring = now_usec();
    if (scanout_acquire_for_display(d, owner, 45000u, back) == ScanoutResult::kOk) {
        const uint64_t acquired = now_usec();
        // Its own picture is still there however late the swap is: whoever else writes the buffer clears the state.
        const bool prepared = d.direct_sid == sid && d.direct_state == 2u && d.direct_index == back.index &&
                              d.direct_gen == d.fb_phys_gen;
        if (prepared || direct_held_locked(d)) {
            if (prepared) {
                const int job = direct_job_locked(d);
                if (job == 0) {
                    d.direct_state = 3u;   // the GPU queue's thread flips to it: direct_job_done()
                    ret = kIOReturnSuccess;
                } else {
                    direct_show_locked(d, job > 0);
                    if (d.direct_shown == sid) ret = kIOReturnSuccess;
                }
            } else {
                // A newer picture is being drawn into the back buffer. Do not write an older one over it.
                d.conversions.held_swap(d.direct_state == 1u && d.direct_sid == sid &&
                                        d.direct_index == back.index && d.direct_gen == d.fb_phys_gen);
                ++d.direct_skips;
                ret = kIOReturnSuccess;
            }
            kpi_IOLockUnlock(d.present_lock);
            return ret;
        }
        if (d.direct_state != 0u) d.conversions.expire();
        d.direct_state = 0u;
        if (d.direct_shown != 0u && d.direct_shown == sid) {
            // Swapped again without a new picture: it is on the screen already.
            kpi_IOLockUnlock(d.present_lock);
            return kIOReturnSuccess;
        }
        if (d.dsi_panel) {   // only the GPU makes a picture of the panel's size, so the last one stays
            ++d.direct_skips;
            kpi_IOLockUnlock(d.present_lock);
            return kIOReturnSuccess;
        }
        CopyTiming waits{};
        const uint64_t copying = now_usec();
        // The presentation lock pins the timing and DMA pair. Only driver-owned
        // buffers may use space beyond the firmware-visible native frame.
        const auto &front = d.secondary ? g_kms_fb1 : g_kms_fb0;
        const auto &allocation = back.index ? d.scan1 : front;
        const auto capacity = allocation.valid() && allocation.phys == back.phys
                            ? static_cast<uint32_t>(allocation.size_bytes) : back.size;
        const Raster output{d.fb.width, d.fb.height, d.fb.stride};
        Raster layout{};
        uint32_t tint = 0u;
        const auto blit = v3d::present_iosurface_on_scanout(sid, task, owner, d.port, back.index,
                                                          back.phys, capacity, output, d.fb.hdr_white, layout, tint, waits);
        const bool rejected = blit != CopyResult::Done && blit != CopyResult::Fault;
        if (rejected) d.conversions.stats.rejection.record(blit, locked - begin, acquired - acquiring,
                                                         waits, now_usec() - copying);
        d.conversions.copy_attempt(rejected);
        if (blit == CopyResult::Done) {
            const ScanoutResult flip = scanout_flip_for_display(d, owner, back.index, nullptr, layout);
            if (flip == ScanoutResult::kOk) {
                ret = kIOReturnSuccess;
                d.direct_shown = 0u;
                tint_shown(d, sid, tint);
                if (d.scan_stats.armed <= 3u) {
                    klog("[pectin:dual-hdmi] HDMI%u display-id=%u surface=%u flipped buffer=%u pa=0x%llx\n",
                         d.port, d.mfb_display_id, sid, back.index,
                         static_cast<unsigned long long>(back.phys));
                }
            }
        } else {
            // A failed hardware copy must not flip or recycle its destination.
            d.present_failed = blit == CopyResult::Fault;
            if (d.present_failed) d.conversions.failed();
            if (d.present_failed || d.rejected_presents++ < 8u) {
                klog("[pectin:dual-hdmi] HDMI%u display-id=%u surface %u blit result=%u\n",
                     d.port, d.mfb_display_id, sid, static_cast<uint32_t>(blit));
            }
            ret = d.present_failed ? kIOReturnIOError : kIOReturnUnsupported;
        }
    }
    kpi_IOLockUnlock(d.present_lock);
    return ret;
}

IOReturn present_display_swap(MfbUcState *st, uint32_t sid) noexcept {
    auto &d = *st->display;
    if (g_swaps_lock) {
        const uint32_t display = d.secondary ? 1u : 0u;
        kpi_IOLockLock(g_swaps_lock);
        g_surface_displays.swapped(sid, display);
        const bool awaited = g_awaited.defer(sid, display);
        kpi_IOLockUnlock(g_swaps_lock);
        if (awaited) return kIOReturnSuccess;
    }
    return present_surface(d, st->owner, sid);
}

} // namespace

namespace {

[[gnu::cold, clang::minsize]] bool secondary_cursor_slots_free() noexcept {
    constexpr uint32_t first = list_base(true);
    constexpr uint32_t end = filter_address(true) + hvs::filter_words;
    // The primary cursor may already own the preceding three slots. Check the
    // head and the currently executing list of every channel for overlap.
    for (uint32_t channel = 0; channel < 3u; ++channel) {
        if (g_secondary.fb_dram && channel == g_secondary.port) continue;
        const auto snapshot = c0_channel_snapshot(channel);
        if (!snapshot.enabled()) continue;
        const uint32_t starts[2] = {snapshot.head, snapshot.list};
        for (uint32_t start : starts) {
            uint32_t word = start;
            bool terminated = false;
            for (uint32_t i = 0; i < 16u && word <= kHvsListAddressMask; ++i) {
                if (word >= first && word < end) return false;
                const uint32_t ctl0 = g_hvs.rd32(kHvs6DlistOff + word * 4u);
                if ((ctl0 & (1u << 31)) != 0u || (ctl0 & (1u << 30)) == 0u) {
                    terminated = true;
                    break;
                }
                const uint32_t length = (ctl0 >> 24) & 0x3fu;
                if (length == 0u || (word < end && word + length > first)) return false;
                word += length;
            }
            if (!terminated) return false;
        }
    }
    return true;
}

[[gnu::cold, clang::minsize]] bool publish_display_node(const char *name) noexcept {
    // IOMobileFramebuffer.framework counts /arm-io children by their OSData
    // device_type before waiting for the matching framebuffer services.
    if (!kpi_gIODTPlane) return false;
    IORegistryEntry *parent = kpi_IOBSDRegistryEntryForDeviceTree("/arm-io");
    if (!parent) return false;
    const char type[] = "ext-display-subsystem";
    OSData *data = kpi_OSData_withBytes(type, sizeof(type));
    IORegistryEntry *entry = data ? kpi_IORegistryEntry_alloc(&kpi_gMetaClass_IORegistryEntry) : nullptr;
    bool published = false;
    if (entry && kpi_IORegistryEntry_init(entry, nullptr) &&
        kpi_IORegistryEntry_setPropObj(entry, "device_type", reinterpret_cast<OSObject *>(data))) {
        kpi_IORegistryEntry_setName(entry, name, kpi_gIODTPlane);
        published = kpi_IORegistryEntry_attachToParent(entry, parent, kpi_gIODTPlane);
    }
    if (entry) kpi_OSObject_release(reinterpret_cast<const OSObject *>(entry));
    if (data) kpi_OSObject_release(reinterpret_cast<const OSObject *>(data));
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(parent));
    if (published) klog("[pectin:dual-hdmi] another display counted at /arm-io/%s\n", name);
    return published;
}

// Displays without a port of the Pi's, for monitors on an add-on's card that also draws them. macOS shows them only while
// addon_monitor() has a monitor for them. pectin_card_displays=0 leaves them out.
[[gnu::cold, clang::minsize]] void register_card_displays() noexcept {
    uint32_t wanted = kCardDisplays;
    (void)kpi_PE_parse_boot_argn("pectin_card_displays", &wanted, sizeof(wanted));
    for (uint32_t i = 0u; i < kCardDisplays && i < wanted && pectin_addon_slot.entry; ++i) {
        void *memory = kpi_IOMallocData(sizeof(DisplayState));
        if (!memory) return;
        auto &d = *new (memory) DisplayState{};
        d.index = d.port = 2u + i;
        d.secondary = true;
        d.digital_out_state = 0u;
        d.timing_id_base = card_timing_ids(d);
        d.fb_lock = kpi_IOLockAlloc();
        auto *pixels = static_cast<uint32_t *>(kpi_IOMallocData(cursor::source_bytes));
        if (!d.fb_lock || !pixels || !d.cursor_memory.alloc(cursor::banks * cursor::bank_bytes, kHostPageSize)) return;
        mem_zero(pixels, cursor::source_bytes);
        d.pointer.pixels = pixels;
        resize_card_display(d, 1920u, 1080u, 60000u);
        __atomic_store_n(&g_cards[i], &d, __ATOMIC_RELEASE); // before macOS asks for its size
        if (!create_mobile_framebuffer(d, static_cast<IOService *>(g_prov_instance))) {
            __atomic_store_n(&g_cards[i], static_cast<DisplayState *>(nullptr), __ATOMIC_RELEASE);
            return;
        }
        char name[] = "disp-card-2";
        name[10] = static_cast<char>('0' + d.index);
        if (!publish_display_node(name)) { // macOS would not wait for it
            __atomic_store_n(&g_cards[i], static_cast<DisplayState *>(nullptr), __ATOMIC_RELEASE);
            kpi_IOService_terminate(static_cast<IOService *>(d.mfb_instance), 0u);
            return;
        }
        kpi_IOService_registerService(static_cast<IOService *>(d.mfb_instance), 0u);
    }
}

[[gnu::cold, clang::minsize]] void register_dual_boot_display() noexcept {
    if (g_primary.blocked() || g_secondary.blocked()) return;
    uint32_t enabled = 1u;
    (void)kpi_PE_parse_boot_argn("pectin_dual_hdmi", &enabled, sizeof(enabled));
    if (enabled == 0u ||
        !g_dual_lock || !g_secondary_prepared || !g_primary.mfb_instance || !v3d::is_online()) return;

    BootHdmiScanout primary;
    const bool scanouts_ok =
        (boot_hdmi_scanout(g_primary.port, primary) && primary.fb.phys_addr == g_primary.fb.phys_addr) ||
        (g_primary.fb_dram && g_secondary.fb_dram);
    if (!scanouts_ok || !g_hvs.valid() || !secondary_cursor_slots_free()) return;
    const bool pri_ready = g_primary.has_edid ? prepare_dual_scanout(g_primary)
                                              : (g_primary.fb_lock != nullptr &&
                                                 (g_primary.present_lock || (g_primary.present_lock = kpi_IOLockAlloc()) != nullptr));
    if (!g_swaps_lock) g_swaps_lock = kpi_IOLockAlloc();
    const bool sec_ready = g_secondary.has_edid ? prepare_dual_scanout(g_secondary)
                                                : (g_secondary.fb_lock != nullptr && g_secondary.present_lock != nullptr &&
                                                   g_secondary.fb_pixels != nullptr);
    if (!pri_ready || !sec_ready ||
        !create_mobile_framebuffer(g_secondary, static_cast<IOService *>(g_prov_instance))) {
        klog("[pectin:dual-hdmi] independent boot scanout preparation failed\n");
        return;
    }
    if (!publish_display_node("disp-hdmi-secondary")) {
        kpi_IOService_terminate(static_cast<IOService *>(g_secondary.mfb_instance), 0u);
        g_secondary.mfb_instance = nullptr;
        klog("[pectin:dual-hdmi] could not publish the second display count\n");
        return;
    }
    const bool kms_ok = hdmi_kms::is_supported();
    g_primary.fixed_timing = !kms_ok;
    g_secondary.fixed_timing = !kms_ok;
    build_display_mode_table(g_primary);
    publish_mode_properties(g_primary, static_cast<IOService *>(g_primary.mfb_instance));
    __atomic_store_n(&g_dual_published, true, __ATOMIC_RELEASE);
    kpi_IOService_registerService(static_cast<IOService *>(g_secondary.mfb_instance), 0u);
    monitor_service::publish(static_cast<IOService *>(g_secondary.mfb_instance), monitor_port);
    register_card_displays();
}

} // namespace

IOReturn enable_display_swaps(task_t task, uintptr_t owner, bool can_scale, uint32_t &outputs) noexcept {
    const bool ready = g_primary.dsi_panel ? can_scale && g_primary.mfb_instance && g_primary.present_lock && g_swaps_lock
                                           : dual_displays_published();
    if (!task || !owner || !ready || !v3d::is_online()) return kIOReturnUnsupported;
    outputs = g_primary.dsi_panel ? 1u : 2u;
    kpi_IOLockLock(g_dual_lock);
    const uintptr_t current = __atomic_load_n(&g_dual_owner, __ATOMIC_ACQUIRE);
    if (current != 0u && current != owner) {
        kpi_IOLockUnlock(g_dual_lock);
        return kIOReturnBusy;
    }
    __atomic_store_n(&g_dual_task, task, __ATOMIC_RELEASE);
    __atomic_store_n(&g_dual_owner, owner, __ATOMIC_RELEASE);
    // Another client, such as an add-on, may still hold the first display. Every swap there would fail until it lets go.
    kpi_IOLockLock(g_primary.fb_lock);
    const uintptr_t holder = g_primary.scan_owner;
    kpi_IOLockUnlock(g_primary.fb_lock);
    if (holder != owner) scanout_release_for_display(g_primary, holder);
    if (g_primary.dsi_panel) klog("[pectin:dsi] native swap routing active: display-id=%u\n", g_primary.mfb_display_id);
    else klog("[pectin:dual-hdmi] native swap routing active: HDMI%u display-id=%u, HDMI%u display-id=%u\n",
         g_primary.port, g_primary.mfb_display_id, g_secondary.port, g_secondary.mfb_display_id);
    kpi_IOLockUnlock(g_dual_lock);
    return kIOReturnSuccess;
}

namespace {

bool connected(const DisplayState &d) noexcept {
    return __atomic_load_n(&d.digital_out_state, __ATOMIC_ACQUIRE) != 0u;
}

/* The surface has a new picture outside this display's buffers: its next swap has to copy that. */
void direct_forget(DisplayState &d, uint32_t sid) noexcept {
    if (!d.present_lock) return;
    kpi_IOLockLock(d.present_lock);
    if (d.direct_sid == sid) {
        direct_settle_locked(d);
        if (d.direct_sid == sid && d.direct_state != 0u) {   // an older picture that was never swapped
            d.conversions.expire();
            d.direct_state = 0u;
        }
    }
    if (d.direct_shown == sid) d.direct_shown = 0u;
    kpi_IOLockUnlock(d.present_lock);
}

} // namespace

int32_t tint_wait(task_t task, uintptr_t owner, const uint32_t (&given_up)[2], uint32_t &display, uint32_t &sid,
                  uint32_t &change) noexcept {
    // macOS locks a connection during each call. On the one that draws, this sleep would block every new mapping.
    if (owns_dual_presentation(owner) || !g_swaps_lock) return kIOReturnUnsupported;
    const DisplayState *const displays[2] = {&g_primary, &g_secondary};
    kpi_IOLockLock(g_swaps_lock);
    const auto result = tint::wait(g_tints, given_up, display,
        [=] { return owns_dual_presentation(task, __atomic_load_n(&g_dual_owner, __ATOMIC_ACQUIRE)); },
        [] { return g_refused_film != 0u; },
        [&](uint32_t i) { return connected(*displays[i]) && !__atomic_load_n(&displays[i]->blanked, __ATOMIC_RELAXED); },
        [&](uint32_t i) {
            const auto &d = *displays[i];
            return g_awaited.drawing(g_tints.display[i].surface) ||
                   !tint::free(__atomic_load_n(&d.direct_state, __ATOMIC_RELAXED),
                               now_usec() - __atomic_load_n(&d.direct_time, __ATOMIC_RELAXED));
        },
        now_usec,
        [](bool soon) {
            constexpr uint32_t abort_safe = 2u;   // THREAD_ABORTSAFE: a killed WindowServer leaves
            if (!soon) return kpi_IOLockSleep(g_swaps_lock, &g_tints, abort_safe) == kThreadAwakened;
            uint64_t now = 0, delta = 0;
            kpi_clock_get_uptime(&now);
            kpi_nanoseconds_to_absolutetime(4000000ull, &delta);
            const int woken = kpi_IOLockSleepDeadline(g_swaps_lock, &g_tints, now + delta, abort_safe);
            return woken == kThreadAwakened || woken == kThreadTimedOut;
        });
    if (result == tint::Wait::found && display == tint::film) {
        sid = g_refused_film;
        g_refused_film = change = 0u;
    } else if (result == tint::Wait::found) {
        sid = g_tints.display[display].surface;
        change = g_tints.display[display].change;
    }
    kpi_IOLockUnlock(g_swaps_lock);
    return result == tint::Wait::found ? kIOReturnSuccess
         : result == tint::Wait::closed ? kIOReturnNotOpen : kIOReturnAborted;
}

uint32_t tint_of(uint32_t display, tint::Colors &colors, uint32_t &hdr_white) noexcept {
    const auto &d = display ? g_secondary : g_primary;
    hdr_white = d.fb.hdr_white;
    colors = {};
    if (!g_swaps_lock) return 0u;
    kpi_IOLockLock(g_swaps_lock);
    const auto &wanted = g_tints.display[display ? 1u : 0u];
    colors = wanted.colors;
    const uint32_t id = wanted.id;
    kpi_IOLockUnlock(g_swaps_lock);
    return id;
}

int32_t show_again(task_t task, uintptr_t owner, uint32_t display, uint32_t sid) noexcept {
    if (display > 1u || !sid || !owns_dual_presentation(task, owner)) return kIOReturnUnsupported;
    return present_surface(display ? g_secondary : g_primary, task, sid, true);
}

uint32_t direct_display(task_t task, uintptr_t owner, uint32_t sid) noexcept {
    constexpr uint32_t none = 2u;
    if (!sid || !owns_dual_presentation(task, owner) || !g_swaps_lock) return none;
    if (g_primary.dsi_panel) return 0u;
    const bool first = connected(g_primary), second = connected(g_secondary);
    if (!first || !second) return first ? 0u : second ? 1u : none;
    kpi_IOLockLock(g_swaps_lock);
    const uint32_t waiting = g_awaited.displays(sid);
    const uint32_t usual = g_surface_displays.find(sid);
    kpi_IOLockUnlock(g_swaps_lock);
    if (waiting) return waiting == 1u ? 0u : waiting == 2u ? 1u : none;
    return usual < none ? usual : none;
}

/* WindowServer's driver converts a finished frame straight into the back buffer of its display and the
 * swap only flips to it, instead of converting into a buffer of its own that the swap then copies (8 MB, 5.7 ms).
 * A picture of another size goes there with its own row layout, and the HVS scales it.
 * kUnavailable / kBusy: the driver uses the copying way for this frame. */
ScanoutResult direct_acquire(task_t task, uintptr_t owner, uint32_t display, uint32_t sid, uint32_t width,
                             uint32_t height, uint32_t pitch, ScanoutBuffer &out, bool &lost, bool again) noexcept {
    lost = false;
    if (display > 1u || !sid || !owns_dual_presentation(task, owner)) return ScanoutResult::kUnavailable;
    auto &d = display ? g_secondary : g_primary;
    auto &other = display ? g_primary : g_secondary;
    if (!d.present_lock || !connected(d)) return ScanoutResult::kUnavailable;
    // The surface may have been on the other display until now.
    if (!again && (__atomic_load_n(&other.direct_sid, __ATOMIC_RELAXED) == sid ||
                   __atomic_load_n(&other.direct_shown, __ATOMIC_RELAXED) == sid)) direct_forget(other, sid);
    kpi_IOLockLock(d.present_lock);
    direct_settle_locked(d);
    ScanoutResult r = ScanoutResult::kUnavailable;
    const bool held = direct_held_locked(d);
    const Raster output{d.fb.width, d.fb.height, d.fb.stride};
    const Raster layout = Raster::for_direct(width, height, output, !d.dsi_panel);
    if ((held && d.direct_sid != sid) || (again && !may_draw_again_locked(d, sid))) {
        r = ScanoutResult::kBusy;   /* a finished picture still waits for its swap */
    } else if (!d.present_failed && layout.width && layout.pitch == pitch) {
        const uint32_t gen = d.fb_phys_gen;
        if (!held && d.direct_state != 0u) d.conversions.expire();
        if (held && d.direct_state == 2u) d.conversions.supersede();
        d.direct_state = 0u;
        r = scanout_acquire_for_display(d, owner, 45000u, out);
        if (r == ScanoutResult::kOk) {
            d.direct_state = 1u;
            d.direct_sid = sid;
            d.direct_index = out.index;
            d.direct_gen = gen;
            d.direct_layout = layout.scaled(output) ? layout : Raster{};
            d.direct_seq = 0ULL;
            d.direct_time = now_usec();
            lost = d.conversions.acquire();
            d.direct_tint = out.tint = tint_of(display, out.colors, out.hdr_white);
            d.again.begin(again);
        }
    }
    kpi_IOLockUnlock(d.present_lock);
    return r;
}

uint32_t awaited_open(task_t task, uintptr_t owner, uint32_t sid) noexcept {
    if (!owns_dual_presentation(task, owner) || !g_swaps_lock) return 0u;
    bool any = false;
    const DisplayState *const displays[2] = {&g_primary, &g_secondary};
    for (const auto *d : displays) {
        if (!connected(*d)) continue;
        if (!d->present_lock || d->present_failed) return 0u;
        any = true;
    }
    if (!any) return 0u;
    kpi_IOLockLock(g_swaps_lock);
    const uint32_t ticket = g_awaited.open(sid);
    kpi_IOLockUnlock(g_swaps_lock);
    return ticket;
}

uint32_t awaited_open(task_t task, uint32_t sid) noexcept {
    return awaited_open(task, __atomic_load_n(&g_dual_owner, __ATOMIC_ACQUIRE), sid);
}

bool awaited_swapped(task_t task, uintptr_t owner, uint32_t ticket) noexcept {
    if (!owns_dual_presentation(task, owner) || !g_swaps_lock) return false;
    kpi_IOLockLock(g_swaps_lock);
    const bool swapped = g_awaited.waiting(ticket);
    kpi_IOLockUnlock(g_swaps_lock);
    return swapped;
}

bool awaited_close(task_t task, uintptr_t owner, uint32_t sid, uint32_t ticket, int32_t &swap) noexcept {
    swap = kIOReturnSuccess;
    if (!owns_dual_presentation(task, owner) || !g_swaps_lock) return false;
    uint32_t displays = 0u;
    kpi_IOLockLock(g_swaps_lock);
    const bool open = g_awaited.close(ticket, displays);
    kpi_IOLockUnlock(g_swaps_lock);
    for (uint32_t i = 0; i < 2u; ++i) {
        if (!(displays & (1u << i))) continue;
        const IOReturn ret = present_surface(i ? g_secondary : g_primary, task, sid);
        if (ret != kIOReturnSuccess) swap = ret;
    }
    return open;
}

void direct_forget(uint32_t sid) noexcept {
    if (g_swaps_lock) {
        kpi_IOLockLock(g_swaps_lock);
        g_tints.drawn(sid);
        kpi_IOLockUnlock(g_swaps_lock);
    }
    direct_forget(g_primary, sid);
    direct_forget(g_secondary, sid);
}

bool direct_finish(task_t task, uintptr_t owner, uint32_t display, uint32_t sid, uint32_t index, DirectDraw draw,
                   uint64_t seqno) noexcept {
    if (display > 1u) return false;
    auto &d = display ? g_secondary : g_primary;
    if (!owns_dual_presentation(task, owner) || !d.present_lock) return false;
    kpi_IOLockLock(d.present_lock);
    const bool ok = d.direct_state == 1u && d.direct_sid == sid && d.direct_index == index;
    const bool drawn = draw == DirectDraw::drawn;
    d.conversions.finish(ok, draw);
    if (ok) {
        d.direct_state = drawn ? 2u : 0u;
        __atomic_store_n(&d.direct_seq, drawn ? seqno : 0ULL, __ATOMIC_SEQ_CST);
        d.direct_time = now_usec();
        if (drawn && d.again.drawing) {   // no swap comes for it
            const int job = direct_job_locked(d);
            if (job == 0) d.direct_state = 3u;
            else direct_show_locked(d, job > 0);
        }
    }
    const uint32_t swapped = d.again.end();
    kpi_IOLockUnlock(d.present_lock);
    if (swapped) (void)present_surface(d, task, swapped);
    return ok;
}

/* Called by the GPU queue's thread after each job, with no lock held. */
void direct_job_done(uint64_t seqno, bool ok) noexcept {
    DisplayState *const displays[2] = {&g_primary, &g_secondary};
    for (auto *d : displays) {
        if (!d->present_lock || __atomic_load_n(&d->direct_seq, __ATOMIC_SEQ_CST) != seqno) continue;
        kpi_IOLockLock(d->present_lock);
        if (d->direct_state == 3u && d->direct_seq == seqno) direct_show_locked(*d, ok);
        kpi_IOLockUnlock(d->present_lock);
    }
}

bool owns_dual_presentation(uintptr_t owner) noexcept {
    return owner && __atomic_load_n(&g_dual_owner, __ATOMIC_ACQUIRE) == owner;
}

bool owns_dual_presentation(task_t task, uintptr_t owner) noexcept {
    return task && owns_dual_presentation(owner) &&
           __atomic_load_n(&g_dual_task, __ATOMIC_ACQUIRE) == task;
}

void release_dual_presentation(uintptr_t owner) noexcept {
    if (!owner || !g_dual_lock || __atomic_load_n(&g_dual_owner, __ATOMIC_ACQUIRE) != owner) return;
    kpi_IOLockLock(g_dual_lock);
    if (__atomic_load_n(&g_dual_owner, __ATOMIC_ACQUIRE) == owner) {
        __atomic_store_n(&g_dual_owner, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&g_dual_task, static_cast<task_t>(nullptr), __ATOMIC_RELEASE);
        if (g_swaps_lock) {
            kpi_IOLockLock(g_swaps_lock);
            g_awaited = {};
            g_surface_displays = {};
            for (auto &shown : g_tints.display) shown.surface = 0u;
            tints_changed_locked();
            kpi_IOLockUnlock(g_swaps_lock);
        }
        DisplayState *displays[2] = {&g_primary, &g_secondary};
        for (auto *d : displays) {
            if (!d->present_lock) continue;
            kpi_IOLockLock(d->present_lock);
            d->conversions.invalid = true;
            d->direct_state = 0u;
            d->direct_shown = 0u;
            if (d->fb_lock) {
                kpi_IOLockLock(d->fb_lock);
                if (d->scan_owner == owner) d->scan_owner = 0u;
                if (!d->secondary && g_film.layers.forget()) {
                    film_ended_locked();
                    commit_planes_locked(*d);
                }
                kpi_IOLockUnlock(d->fb_lock);
            }
            kpi_IOLockUnlock(d->present_lock);
        }
    }
    kpi_IOLockUnlock(g_dual_lock);
}

/* =========================================================================
 * HDMI hot-plug.
 *
 * The display used to be decided once, in register_display(): if the monitor did not answer at
 * that moment (off, asleep, still starting, or an LT6911UXC receiver restarting on a
 * warm reboot), the firmware brought up no HDMI output, the kext fell back to a RAM
 * framebuffer that nothing scans out, told WindowServer a display was connected, and stayed so
 * until the next reboot. Now a thread watches the DDC bus (display_hotplug.hpp). When a monitor
 * answers it reads the EDID, asks the firmware for a framebuffer in the monitor's preferred
 * mode, moves the IOMFB, the hardware cursor and the two-buffer scanout onto it, republishes the
 * EDID and the mode list, and sends the IOMobileFramebuffer hot-plug callout (state 1). When the
 * monitor goes away it sends state 0. Without a monitor, GetDigitalOutState is 0 (as on a Mac
 * mini without display).
 * ========================================================================= */
namespace {

hotplug::Monitor g_mon{};
uint32_t g_hp_port = 0u;          /* DDC port the monitor answered on last */
bool g_hp_boot_port_known = false;
uint32_t g_hp_quiet_logs = 0u;    /* rate limit for repeated "still no framebuffer" lines */
bool g_edid_from_ddc = false;     /* the boot EDID came from the kext's own DDC read */

void hp_log_id(const char *what, uint32_t port, const hotplug::EdidId &id) noexcept {
    const uint16_t mfg = static_cast<uint16_t>((static_cast<uint16_t>(id.b[0]) << 8) | id.b[1]);
    const char m[4] = {static_cast<char>(((mfg >> 10) & 0x1Fu) + '@'), static_cast<char>(((mfg >> 5) & 0x1Fu) + '@'),
                       static_cast<char>((mfg & 0x1Fu) + '@'), 0};
    klog("[pectin:hotplug] %s on DDC%u: %s product 0x%02x%02x serial %02x%02x%02x%02x\n", what, port,
         id.valid ? m : "---", id.b[3], id.b[2], id.b[7], id.b[6], id.b[5], id.b[4]);
}

/* Before the first successful full DDC read, a firmware-driven monitor can acquire EDID
 * only from its known connector. Otherwise probe the last port first. */
bool hp_probe(hotplug::EdidId &id, uint32_t &port, uint32_t st_out[2]) noexcept {
    const bool first_edid_on_known_port = g_hp_boot_port_known && g_mon.awaiting_first_edid();
    const uint32_t port_count = first_edid_on_known_port ? 1u : 2u;
    for (uint32_t k = 0; k < port_count; ++k) {
        const uint32_t p = (g_hp_port + k) & 1u;
        uint8_t head[32];
        uint32_t st = 0u;
        const mbox::DdcProbe r = mbox::probe_ddc(p, head, &st);
        st_out[p] = st;
        if (r == mbox::DdcProbe::kEdid) {
            id = hotplug::edid_id_from(head, p);
            port = p;
            return true;
        }
    }
    id = hotplug::EdidId{};
    return false;
}

[[gnu::cold, clang::minsize]] void hp_set_connection(uint64_t state) noexcept {
    if (state == 0u) hdmi_audio::remove_sink(g_primary.port);
    __atomic_store_n(&g_primary.digital_out_state, state, __ATOMIC_RELEASE);
    if (g_primary.mfb_instance) {
        kpi_IORegistryEntry_setPropBool(static_cast<IOService *>(g_primary.mfb_instance), "PectinDisplayConnected", state != 0u);
    }
    send_hotplug(g_primary, state);
}

// Whether the add-on needs the first display without a monitor. Not while its card's monitors have displays of their own.
[[gnu::cold, clang::minsize]] bool addon_needs_first() noexcept {
    if (!addon_watching(g_primary)) return false;
    for (uint32_t i = 0u; i < kCardDisplays; ++i) {
        const auto *d = card_display(i);
        if (d && __atomic_load_n(&d->digital_out_state, __ATOMIC_ACQUIRE) != 0u) return false;
    }
    return true;
}

// The monitor has gone, but the add-on still shows the desktop: macOS must keep drawing it.
[[gnu::cold, clang::minsize]] bool hold_for_addon() noexcept {
    if (!addon_needs_first()) return false;
    klog("[pectin:hotplug] no monitor, but an add-on shows the desktop: staying connected\n");
    hdmi_audio::remove_sink(g_primary.port);
    __atomic_store_n(&g_addon[0].holds, true, __ATOMIC_RELEASE);
    return true;
}

// Connects the first display without a monitor when an add-on starts showing it, until it stops. The second one needs a
// monitor on the add-on's card.
[[gnu::cold, clang::minsize]] void follow_addon(const DisplayState &d, const hotplug::Monitor &monitor) noexcept {
    bool &holds = addon_of(d).holds;
    if (monitor.state == hotplug::State::kConnected) __atomic_store_n(&holds, monitor.stand_in(), __ATOMIC_RELEASE);
    if (monitor.state != hotplug::State::kAbsent || d.secondary) return;
    const bool watched = addon_needs_first();
    const bool connected = __atomic_load_n(&g_primary.digital_out_state, __ATOMIC_ACQUIRE) != 0u;
    if (watched == holds || (watched && connected)) return;
    klog("[pectin:hotplug] add-on %s the desktop\n", watched ? "shows" : "no longer shows");
    __atomic_store_n(&holds, watched, __ATOMIC_RELEASE);
    hp_set_connection(watched);
}

/* Moves the IOMFB onto a new firmware framebuffer. The previous mapping stays valid until the
 * change after this one (a two-buffer setup may still be copying from it). */
[[gnu::cold, clang::minsize]] bool hp_switch_fb(const mbox::FramebufferInfo &fbi) noexcept {
    IOMemoryDescriptor *md = kpi_IOMemoryDescriptor_withPhysicalAddress(fbi.phys_addr, fbi.size, kIODirectionInOut);
    IOMemoryMap *map = md ? kpi_IOMemoryDescriptor_map(md, 0u) : nullptr;
    uint8_t *pixels = map ? reinterpret_cast<uint8_t *>(kpi_IOMemoryMap_getVirtualAddress(map)) : nullptr;
    if (!md || !map || !pixels || !g_primary.fb_lock) {
        klog("[pectin:hotplug] cannot map framebuffer pa=0x%llx size=%u: keeping the old one\n",
             static_cast<unsigned long long>(fbi.phys_addr), fbi.size);
        if (map) kpi_OSObject_release(reinterpret_cast<const OSObject *>(map));
        if (md) kpi_OSObject_release(reinterpret_cast<const OSObject *>(md));
        return false;
    }
    const uint32_t frame = fbi.pitch * fbi.height;
    kpi_IOLockLock(g_primary.fb_lock);
    IOMemoryDescriptor *free_md = g_primary.fb_md_retired;
    IOMemoryMap *free_map = g_primary.fb_map_retired;
    g_primary.fb_md_retired = g_primary.fb_md;
    g_primary.fb_map_retired = g_primary.fb_map;
    g_primary.fb = {fbi.phys_addr, fbi.width, fbi.height, fbi.pitch, fbi.size};
    g_primary.fb_md = md;
    g_primary.fb_map = map;
    g_primary.fb_pixels = pixels;
    g_primary.fb_frame_bytes = frame;
    g_primary.fb_double_buffered = (fbi.virtual_height >= fbi.height * 2u) && (fbi.size >= frame * 2u);
    g_primary.fb_back_idx = g_primary.fb_double_buffered ? 1u : 0u;
    g_primary.fb_is_firmware = true;
    __atomic_store_n(&g_primary.fb_dram, false, __ATOMIC_RELEASE);
    g_primary.active_refresh_mhz = 60000u;
    /* the cursor display list and the two-buffer scanout refer to the old buffer and channel:
     * hold them until the HVS6 channel of the new buffer is found */
    g_primary.hvs_cursor_ready = false;
    g_primary.scan_stats.settle();
    g_primary.scan_pending = false;
    g_primary.scan_front = 0u;
    g_primary.scan_broken = true;
    ScanoutStorage free_scan = g_primary.retired_scan;
    g_primary.retired_scan = ScanoutStorage{};
    bool scan_realloc = false;
    if (g_primary.scan1.valid() && g_primary.scan1.size_bytes < static_cast<size_t>(frame)) {
        /* too small for the new mode: scanout_setup(g_primary) allocates a new one on the next acquire */
        g_primary.retired_scan = g_primary.scan1;
        g_primary.scan1 = ScanoutStorage{};
        scan_realloc = true;
    }
    kpi_IOLockUnlock(g_primary.fb_lock);
    free_scan.release();
    if (free_map) kpi_OSObject_release(reinterpret_cast<const OSObject *>(free_map));
    if (free_md) kpi_OSObject_release(reinterpret_cast<const OSObject *>(free_md));

    if (g_prov_instance) {
        auto *prov = static_cast<IOService *>(g_prov_instance);
        kpi_IORegistryEntry_setPropU64(prov, "width", fbi.width, 32u);
        kpi_IORegistryEntry_setPropU64(prov, "height", fbi.height, 32u);
        kpi_IORegistryEntry_setPropU64(prov, "stride", fbi.pitch, 32u);
    }
    hvs_cursor_init(g_primary);
    /* publish: the generation the V3D client sees (GET_FB_INFO) changes only now, so a client
     * that re-maps on it finds the cursor and the two-buffer scanout of the new buffer ready */
    kpi_IOLockLock(g_primary.fb_lock);
    g_primary.scan_broken = false;   /* new channel: two-buffer scanout is set up again (needs the cursor list) */
    ++g_primary.fb_phys_gen;
    ++g_primary.fb_generation;
    const uint32_t gen = g_primary.fb_phys_gen;
    kpi_IOLockUnlock(g_primary.fb_lock);
    klog("[pectin:hotplug] framebuffer now pa=0x%llx %ux%u stride=%u size=%u (vh=%u dbl=%u) gen=%u, HVS scans it: %s%s\n",
         static_cast<unsigned long long>(fbi.phys_addr), fbi.width, fbi.height, fbi.pitch, fbi.size,
         fbi.virtual_height, g_primary.fb_double_buffered ? 1u : 0u, gen,
         g_primary.hvs_cursor_ready ? "yes" : "no (see [pectin:hvs] lines)",
         scan_realloc ? ", second scanout buffer reallocated on next acquire" : "");
    return true;
}

/* Is a firmware HDMI output still running? (Some HVS6 display channel enabled: ctrl0 bit 31; on
 * the boots where the firmware found no monitor all channels read ctrl0=0.) Only the verified C0
 * layout is read; otherwise the answer is "running" and nothing changes. */
bool hvs_output_running() noexcept {
    if (!g_hvs.valid() && !g_hvs.map(kHvs6PhysBase, kHvs6MmioSize)) return true;
    const uint32_t vid = g_hvs.rd32(0x00u) & 0xFFu;
    if (vid != 0x53u && vid != 0x54u) return true;
    g_hvs_d0 = (vid == 0x54u);
    for (uint32_t ch = 0; ch < 3u; ++ch) {
        if ((g_hvs.rd32(hvs_ctrl0_reg(ch)) & (1u << 31)) != 0u) return true;
    }
    return false;
}

/* Firmware framebuffer for the monitor: preferred mode, then 1920x1080, then 1024x768. */
[[gnu::cold, clang::minsize]] bool hp_bring_up(const mbox::EdidMode &mode, mbox::FramebufferInfo &fbi) noexcept {
    uint32_t boot_w = 0u, boot_h = 0u;
    (void)parse_boot_res_arg(boot_w, boot_h);
    hotplug::Mode cand[4];
    const uint32_t n = hotplug::scanout_candidates(boot_w, boot_h, mode.width, mode.height, cand);
    for (uint32_t i = 0; i < n; ++i) {
        const bool ok = alloc_vc_fb_safe(cand[i].w, cand[i].h, fbi);
        const mbox::FbAllocDiag &d = mbox::last_fb_alloc_diag();
        klog("[pectin:hotplug] firmware framebuffer %ux%u: %s (call=%u msg=0x%08x phys rc=0x%08x %ux%u, alloc rc=0x%08x "
             "base=0x%08x size=%u pitch=%u)\n",
             cand[i].w, cand[i].h, ok ? "allocated" : "refused", d.call_ok, d.msg_code, d.phys_rc, d.phys_w,
             d.phys_h, d.alloc_rc, d.alloc_base, d.alloc_size, d.pitch);
        if (ok) return true;
    }
    return false;
}

enum class ConnectKind : uint8_t { kFresh, kSwap, kFirstEdid };

/* Reads the EDID and (re)configures scanout for it. Returns false if the monitor cannot be
 * driven yet (no EDID, or the firmware gave no framebuffer): macOS stays at "no display". */
[[gnu::cold, clang::minsize]] bool hp_connect(ConnectKind kind, uint32_t port, hotplug::EdidId &out_id) noexcept {
    if (g_primary.blocked() || (g_secondary.blocked() && port == g_secondary.port)) return false;
    uint8_t raw[256];
    uint32_t len = 0u;
    // Sole hot-plug thread. Reuse its parser scratch for the life of the thread.
    static mbox::EdidMode *workspace = nullptr;
    if (!workspace) workspace = static_cast<mbox::EdidMode *>(kpi_IOMallocData(sizeof(mbox::EdidMode)));
    if (!workspace) return false;
    auto &mode = *workspace; // parse_edid_full clears its destination

    if (!mbox::read_ddc_edid_on_port(port, raw, &len) || !mbox::parse_edid_full(raw, len, mode, port)) {
        klog("[pectin:hotplug] DDC%u full EDID read failed: monitor not driven yet\n", port);
        out_id = hotplug::EdidId{};
        return false;
    }
    out_id = hotplug::edid_id_from(raw, port);
    g_hp_port = port;
    g_edid_from_ddc = true;
    klog("[pectin:hotplug] EDID (ddc%u, %uB): mfg=%s pid=0x%04x name='%s' native=%ux%u@%u.%03uHz (%ux%u cm) timings=%u\n",
         port, len, mode.manufacturer, mode.product_id, mode.monitor_name[0] ? mode.monitor_name : "HDMI",
         mode.width, mode.height, mode.refresh_mhz / 1000u, mode.refresh_mhz % 1000u, mode.width_cm,
         mode.height_cm, mode.timing_count);

    uint32_t boot_w = 0u, boot_h = 0u;
    (void)parse_boot_res_arg(boot_w, boot_h);
    hotplug::Mode cand[4];
    const uint32_t n = hotplug::scanout_candidates(boot_w, boot_h, mode.width, mode.height, cand);
    const uint32_t old_port = g_primary.port;
    const bool port_switched = (kind != ConnectKind::kFirstEdid && port != old_port);
    /* the firmware chose the mode of a display it brought up itself: keep it */
    bool realloc = port_switched || (kind != ConnectKind::kFirstEdid && n > 0u &&
                   hotplug::needs_new_scanout(g_primary.fb_is_firmware, g_primary.fb.width, g_primary.fb.height, cand[0]));
    // Matching dimensions alone cannot authorize the old refresh rate.
    // Use the existing EDID timing selection when the link limit changed.
    if (!realloc && kind != ConnectKind::kFirstEdid && g_primary.fb_dram && g_primary.kms_active &&
        !display_guard::permits(g_primary.active_kms_timing.pclk_hz, mode.max_tmds_mhz, mode.scdc_supported)) {
        if (!mode.timing_count) return false;
        realloc = true;
    }
    if (!realloc && kind != ConnectKind::kFirstEdid && g_primary.fb_is_firmware && !hvs_output_running()) {
        /* same size, but the firmware stopped its HDMI output while the monitor was away */
        klog("[pectin:hotplug] framebuffer %ux%u is the right size but no HVS6 channel runs: new framebuffer\n",
             g_primary.fb.width, g_primary.fb.height);
        realloc = true;
    }
    if ((kind == ConnectKind::kSwap || g_addon[0].holds) && __atomic_load_n(&g_primary.digital_out_state, __ATOMIC_ACQUIRE) != 0u) {
        /* another monitor replaced this one between two polls: macOS first sees the old one go,
         * as with a real unplug, and stops presenting before the framebuffer may change */
        klog("[pectin:hotplug] monitor replaced: reporting the old one removed first\n");
        hp_set_connection(0u);
        kpi_IOSleep(1000u);
    }
    if (realloc) {
        hdmi_audio::invalidate_link(g_primary.port);
        bool kms_ok = false;
        if (hdmi_kms::is_supported() && mode.timing_count > 0u) {
            if (port_switched && !dual_displays_published()) {
                /* Disable the previous HVS6 channel + PV + PHY before re-using dlist slot 0x600
                 * on the new port; otherwise both channels collide on the same display list & UPM! */
                // Do not arm the old display while its shutdown is in flight.
                if (g_primary.fb_lock) kpi_IOLockLock(g_primary.fb_lock);
                const bool ready = g_primary.hvs_cursor_ready;
                const bool broken = g_primary.scan_broken;
                g_primary.hvs_cursor_ready = false;
                g_primary.scan_broken = true;
                if (g_primary.fb_lock) kpi_IOLockUnlock(g_primary.fb_lock);
                bool began = false;
                if (!hdmi_kms::disable_port(old_port, &began)) {
                    if (g_primary.fb_lock) kpi_IOLockLock(g_primary.fb_lock);
                    if (began) {
                        __atomic_store_n(&g_primary.kms_uncertain, true, __ATOMIC_RELEASE);
                    } else {
                        g_primary.hvs_cursor_ready = ready;
                        g_primary.scan_broken = broken;
                    }
                    if (g_primary.fb_lock) kpi_IOLockUnlock(g_primary.fb_lock);
                    return false;
                }
            }
            g_primary.port = port;
            mbox::EdidTiming target;
            mem_zero(&target, sizeof(target));
            if (boot_w >= 640u && boot_h >= 480u) {
                bool have_target = false;
                for (uint32_t i = 0u; i < mode.timing_count; ++i) {
                    if (mode.timings[i].width == boot_w && mode.timings[i].height == boot_h &&
                        (mode.timings[i].flags & mbox::kEdidFlagHasDtd)) {
                        target = mode.timings[i];
                        have_target = true;
                        break;
                    }
                }
                if (!have_target) {
                    mbox::compute_cvt_rb_timing(boot_w, boot_h, 60u, target);
                    have_target = (target.pclk_hz >= 25000000u && target.pclk_hz <= 600000000u);
                }
                if (have_target && display_guard::permits(target.pclk_hz, mode.max_tmds_mhz, mode.scdc_supported)) {
                    kms_ok = kms_apply_mode(g_primary, target, ModeChange::Hotplug, &mode);
                }
            } else {
                /* Try preferred EDID timing first, then lower valid EDID timings, then 1920x1080 CVT-RB. */
                for (uint32_t i = 0u; i < mode.timing_count && !kms_ok; ++i) {
                    const auto &t = mode.timings[i];
                    if ((t.flags & mbox::kEdidFlagHasDtd) && t.pclk_hz >= 25000000u && t.pclk_hz <= 600000000u &&
                        display_guard::permits(t.pclk_hz, mode.max_tmds_mhz, mode.scdc_supported)) {
                        kms_ok = kms_apply_mode(g_primary, t, ModeChange::Hotplug, &mode);
                    }
                }
            }
            if (g_primary.blocked()) return false;
            if (!kms_ok && g_primary.fb_dram) {
                mbox::compute_cvt_rb_timing(1920u, 1080u, 60u, target);
                kms_ok = kms_apply_mode(g_primary, target, ModeChange::Hotplug, &mode);
                // Do not publish a rejected replacement or reauthorize audio.
                // The monitor will retry through its existing no-scanout state.
                if (!kms_ok) return false;
            }
            if (kms_ok && !g_primary.cursor_memory.valid()) hvs_cursor_init(g_primary);
        }
        if (!kms_ok && !g_primary.fb_dram) {
            uint8_t fw_edid[128];
            const bool fw_edid_ok = mbox::get_edid_block(0u, fw_edid);
            klog("[pectin:hotplug] bringing up scanout: current fb %ux%u (%s), firmware displays=%u, firmware EDID read %s\n",
                 g_primary.fb.width, g_primary.fb.height, g_primary.fb_is_firmware ? "firmware" : "RAM fallback, not scanned out",
                 mbox::get_num_displays(), fw_edid_ok ? "ok" : "failed");
            bool cursor_was_ready = false;
            if (g_primary.fb_lock) {
                /* Return HVS6 to buffer 0 (d.fb.phys_addr) before asking VideoCore for a framebuffer
                 * so a no-op mailbox realloc does not leave HVS6 scanning scan1 (breaking hvs_cursor_init). */
                bool armed_buf0 = false;
                kpi_IOLockLock(g_primary.fb_lock);
                cursor_was_ready = g_primary.hvs_cursor_ready;
                if (cursor_was_ready && g_primary.scan_front != 0u && g_primary.scan1.valid()) {
                    scanout_arm_locked(g_primary, 0u);
                    armed_buf0 = true;
                }
                g_primary.hvs_cursor_ready = false;
                kpi_IOLockUnlock(g_primary.fb_lock);
                if (armed_buf0) kpi_IOSleep(25u);
            }
            g_primary.blanked = false;
            mbox::blank_screen(false);
            mbox::FramebufferInfo fbi{};
            if (!hp_bring_up(mode, fbi) || !hp_switch_fb(fbi)) {
                if (g_primary.fb_lock && cursor_was_ready) {
                    /* the firmware refused: it still scans the old buffer through our display list */
                    kpi_IOLockLock(g_primary.fb_lock);
                    g_primary.hvs_cursor_ready = true;
                    kpi_IOLockUnlock(g_primary.fb_lock);
                }
                return false;
            }
        }
    } else if (kind != ConnectKind::kFirstEdid && g_primary.fb_dram && g_primary.kms_active &&
               hdmi_kms::is_supported()) {
        /* Same monitor / active HDMI->DP bridge replugged on a KMS-owned output:
         * re-train PHY/PLL, AVI InfoFrame, and HDMI 2.0 SCDC scrambling (>340 MHz) so
         * active DP adapters that lost power/SCDC state on unplug recover immediately. */
        g_primary.port = port;
        if (!kms_apply_mode(g_primary, g_primary.active_kms_timing, ModeChange::Hotplug, &mode)) return false;
    }

    if (g_primary.fb_lock) kpi_IOLockLock(g_primary.fb_lock);
    bool new_monitor = !g_primary.has_edid || len != g_primary.edid_len;
    for (uint32_t i = 0; !new_monitor && i < len; ++i) new_monitor = raw[i] != g_primary.edid_raw[i];
    mem_copy(g_primary.edid_raw, raw, len);
    g_primary.edid_len = len;
    mem_copy(&g_primary.edid_mode, &mode, sizeof(mode));
    g_primary.has_edid = true;
    /* same monitor on the same framebuffer: keep the mode table (and a scaled mode the user chose) */
    const bool rebuild = new_monitor || realloc;
    if (rebuild) {
        g_primary.timing_id_base = kTimingIdBase + 32u * ((++g_hp_mode_list_gen) & 7u);
        build_display_mode_table(g_primary);
    }
    if (g_primary.fb_lock) kpi_IOLockUnlock(g_primary.fb_lock);
    const bool was_connected = __atomic_load_n(&g_primary.digital_out_state, __ATOMIC_ACQUIRE) != 0u;
    if (rebuild) {
        g_display_count = mbox::get_num_displays();
        if (g_primary.mfb_instance) publish_mode_properties(g_primary, static_cast<IOService *>(g_primary.mfb_instance));
    }
    klog("[pectin:hotplug] display %ux%u ready: %u modes (ids %u..), %s, %s\n", g_primary.fb.width, g_primary.fb.height, g_primary.mode_count,
         g_primary.timing_id_base, realloc ? "new firmware framebuffer" : "framebuffer kept",
         rebuild ? "EDID and modes republished" : "same monitor, modes kept");
    if (g_primary.fb_is_firmware) hdmi_audio::reconnect_sink(port, raw, len, mode.monitor_name);
    /* a callout only when macOS has something to re-read: the state or the modes changed */
    if (rebuild || !was_connected) hp_set_connection(1u);
    return true;
}

/* macOS turned the display off or on. Without a signal the monitor goes into standby, as on a Mac. A black picture
 * would leave its backlight on. Every buffer stays where it is, so this is no new mode and the desktop keeps drawing. */
[[gnu::cold, clang::minsize]] void follow_power(DisplayState &d) noexcept {
    using Signal = DisplayState::Signal;
    const bool off = __atomic_load_n(&d.blanked, __ATOMIC_ACQUIRE);
    if (off == (d.signal == Signal::off) && d.signal != Signal::unanswered) return;
    DisplayChange admission(d);
    if (!admission.owned || !d.kms_active || !connected(d)) return;
    if (off) {
        hdmi_audio::invalidate_link(d.port);
        kpi_IOLockLock(d.fb_lock);
        const bool stopped = hdmi_kms::disable_port(d.port);
        d.signal = Signal::off;
        d.woken_us = 0u;
        kpi_IOLockUnlock(d.fb_lock);
        klog("[pectin:kms] HDMI%u signal off, confirmed=%u\n", d.port, stopped ? 1u : 0u);
        return;
    }
    if (d.signal == Signal::off) {
        const auto *sink = d.has_edid ? &d.edid_mode : nullptr;
        hdmi_kms::ModeSetResult res{};
        kpi_IOLockLock(d.fb_lock);
        if (d.lost_power) {
            load_filter(d);
            if (!d.secondary && g_film.layers.forget()) film_ended_locked(); // its colors are gone too
            d.lost_power = false;
        }
        (void)hdmi_kms::set_mode(d.port, d.active_kms_timing, scan_phys(d, d.scan_front), d.fb.stride,
                                 list_base(d.secondary), !sink || sink->is_hdmi, sink && sink->scdc_supported, res, nullptr);
        if (res.pclk_hz) {
            d.signal = res.ok ? Signal::on : Signal::unanswered;
            d.scan_pending = false;
            commit_planes_locked(d);
        }
        kpi_IOLockUnlock(d.fb_lock);
        d.woken_us = now_usec();
        klog("[pectin:kms] HDMI%u signal %s\n", d.port, res.ok ? "on" : res.pclk_hz ? "on, no answer yet" : "failed");
    } else if (hdmi_kms::offer_scrambling(d.port)) {
        d.signal = Signal::on;
        klog("[pectin:kms] HDMI%u answered after %llu ms\n", d.port, (now_usec() - d.woken_us) / 1000ull);
    }
    if (d.signal == Signal::on && d.has_edid)
        hdmi_audio::reconnect_sink(d.port, d.edid_raw, d.edid_len, d.edid_mode.monitor_name);
}

// A monitor in standby may be silent on DDC, and for a while after it wakes up. That is no unplugged cable.
[[gnu::cold]] bool sleeps(DisplayState &d, bool answered) noexcept {
    constexpr uint64_t patience_us = 10'000'000u;
    if (!d.woken_us) return false;
    if (!answered && now_usec() - d.woken_us < patience_us) return true;
    klog("[pectin:hotplug] HDMI%u DDC %s %llu ms after the signal\n", d.port, answered ? "answers" : "silent",
         (now_usec() - d.woken_us) / 1000ull);
    d.woken_us = 0u;
    return false;
}

bool follows_power(const DisplayState &d) noexcept {
    return !connected(d) || (!d.woken_us && d.signal == (__atomic_load_n(&d.blanked, __ATOMIC_ACQUIRE)
        ? DisplayState::Signal::off : DisplayState::Signal::on));
}

// With no monitor here, the one on the add-on's card stands in for it: this port runs at its size with nothing
// plugged in. Not when the desktop has that size already, so that pulling a cable changes nothing.
[[gnu::cold, clang::minsize]] bool addon_stands_in(const DisplayState &d, const hotplug::Monitor &monitor) noexcept {
    const uint8_t *e = addon_of(d).edid;
    if (!e || !d.fb_dram || !addon_watching(d) || !hdmi_kms::is_supported()) return false;
    return d.secondary || monitor.stand_in() || hotplug::edid_width(e) != d.fb.width || hotplug::edid_height(e) != d.fb.height;
}

[[gnu::cold, clang::minsize]] void poll_dual_connector(DisplayState &d, hotplug::Monitor &monitor, uint32_t interval) noexcept {
    DisplayChange admission(d);
    if (!admission.owned || d.blocked()) return;
    AddonDisplay &addon = addon_of(d);
    uint8_t head[32];
    if (d.signal == DisplayState::Signal::off && connected(d)) return;
    const bool present = mbox::probe_ddc(d.port, head) == mbox::DdcProbe::kEdid;
    if (connected(d) && sleeps(d, present)) return;
    const bool stand_in = !present && addon_stands_in(d, monitor);
    const uint32_t id_port = d.port + (stand_in ? hotplug::kStandInPorts : 0u);
    const auto id = present || stand_in ? hotplug::edid_id_from(stand_in ? addon.edid : head, id_port) : hotplug::EdidId{};
    auto event = monitor.on_probe(id.valid, id, interval);
    const bool confirm_base = event == hotplug::Event::kNone && present && !d.secondary &&
                              !g_edid_from_ddc && d.has_edid && d.edid_len == 128u &&
                              monitor.state == hotplug::State::kConnected &&
                              monitor.ok_streak >= hotplug::Monitor::kConnectConfirm;
    if (event == hotplug::Event::kNone && !confirm_base) return;
    auto *service = static_cast<IOService *>(d.mfb_instance);
    uint8_t raw[256];
    uint32_t len = 0u;
    mbox::EdidMode mode;
    const auto read = [&]() noexcept {
        if (stand_in) mem_copy(raw, addon.edid, len = 128u);
        return (stand_in || mbox::read_ddc_edid_on_port(d.port, raw, &len)) &&
               mbox::parse_edid_full(raw, len, mode, d.port);
    };
    const auto failed = [&](const hotplug::EdidId &now_id) noexcept {
        monitor.scanout_failed(now_id);
        if (!stand_in) return;
        addon.edid = nullptr; // follow_addon() connects the first display again, at its old size
        monitor.disconnected();
    };
    if (confirm_base) {
        // A mailbox base alone can hide a directly readable extension.
        // Confirm on this port without disturbing the live scanout.
        if (!read()) {
            monitor.ok_streak = 0u;
            return;
        }
        bool same_base = len >= 128u;
        for (uint32_t i = 0; same_base && i < 128u; ++i) same_base = d.edid_raw[i] == raw[i];
        if (same_base) {
            g_edid_from_ddc = true;
            monitor.connected(id);
            if (len == 128u) return;
            kpi_IOLockLock(d.fb_lock);
            mem_copy(d.edid_raw, raw, len);
            d.edid_len = len;
            mem_copy(&d.edid_mode, &mode, sizeof(mode));
            // Append only. Rebuilding the table would reset the selected
            // logical size and IDs even though the base did not change.
            if (!d.fixed_timing) {
                for (uint32_t i = 0; i < mode.timing_count; ++i) {
                    const auto &t = mode.timings[i];
                    add_display_mode(d, t.width, t.height, t.refresh_mhz, false, &t);
                }
            }
            kpi_IOLockUnlock(d.fb_lock);
            publish_mode_properties(d, service);
            hdmi_audio::reconnect_sink(d.port, raw, len, mode.monitor_name); // The extension lists the sound formats.
            admission.finish();
            send_hotplug(d, 1u);
            return;
        }
        event = hotplug::Event::kChanged;
    }
    if (event == hotplug::Event::kDisconnect && !d.secondary && hold_for_addon()) return;
    // A monitor that replaces the held display: macOS sees that one go first.
    const bool held = addon.holds;
    if (event == hotplug::Event::kDisconnect || event == hotplug::Event::kChanged || held) {
        hdmi_kms::receiver_detached(d.port);
        __atomic_store_n(&d.digital_out_state, 0u, __ATOMIC_RELEASE);
        kpi_IORegistryEntry_setPropBool(service, "PectinDisplayConnected", false);
        hdmi_audio::remove_sink(d.port);
        send_hotplug(d, 0u);
        if (event == hotplug::Event::kDisconnect) {
            __atomic_store_n(&addon.holds, false, __ATOMIC_RELEASE);
            return;
        }
        if (held) {
            __atomic_store_n(&addon.holds, false, __ATOMIC_RELEASE);
            kpi_IOSleep(1000u);
        }
    }

    if (!confirm_base && !read()) {
        failed(id);
        return;
    }
    const auto incoming_id = hotplug::edid_id_from(raw, id_port);

    if (d.fb_dram && hdmi_kms::is_supported()) {
        /* KMS-owned output (works identically on C0 and D0, including standby port first-connect):
         * always re-train PHY/PLL, AVI InfoFrame, and HDMI 2.0 SCDC (>340 MHz) on reconnect so
         * active HDMI->DP adapters and late-plugged 2nd monitors come up cleanly without reboot. */
        bool new_edid = !d.has_edid || len != d.edid_len;
        for (uint32_t i = 0u; !new_edid && i < len; ++i) new_edid = (raw[i] != d.edid_raw[i]);
        const uint32_t old_w = d.fb.width;
        const uint32_t old_h = d.fb.height;
        const bool was_kms = d.kms_active;

        bool keep_current = was_kms && !new_edid;
        if (was_kms && !keep_current) {
            for (uint32_t i = 0u; i < mode.timing_count; ++i) {
                if (mode.timings[i].width == d.active_kms_timing.width &&
                    mode.timings[i].height == d.active_kms_timing.height) {
                    keep_current = true;
                    break;
                }
            }
        }
        bool kms_ok = false;
        if (keep_current && display_guard::permits(d.active_kms_timing.pclk_hz, mode.max_tmds_mhz, mode.scdc_supported)) {
            kms_ok = kms_apply_mode(d, d.active_kms_timing, ModeChange::Hotplug, &mode);
        }
        if (!kms_ok) {
            for (uint32_t i = 0u; i < mode.timing_count && !kms_ok; ++i) {
                const auto &t = mode.timings[i];
                if ((t.flags & mbox::kEdidFlagHasDtd) && t.pclk_hz >= 25000000u && t.pclk_hz <= 600000000u &&
                    display_guard::permits(t.pclk_hz, mode.max_tmds_mhz, mode.scdc_supported)) {
                    kms_ok = kms_apply_mode(d, t, ModeChange::Hotplug, &mode);
                }
            }
        }
        if (!kms_ok) {
            mbox::EdidTiming fb_t{};
            mbox::compute_cvt_rb_timing(1920u, 1080u, 60u, fb_t);
            kms_ok = kms_apply_mode(d, fb_t, ModeChange::Hotplug, &mode);
        }
        if (!kms_ok) {
            failed(incoming_id);
            return;
        }
        mem_copy(d.edid_raw, raw, len);
        mem_copy(&d.edid_mode, &mode, sizeof(mode));
        d.edid_len = len;
        d.has_edid = true;
        if (!d.cursor_memory.valid() || !d.hvs_cursor_ready) {
            hvs_cursor_init(d);
        }
        if (!was_kms || new_edid || d.fb.width != old_w || d.fb.height != old_h) {
            d.timing_id_base = (d.secondary ? (kTimingIdBase + 256u) : kTimingIdBase) +
                               32u * ((++g_hp_mode_list_gen) & 7u);
            build_display_mode_table(d);
        }
    } else {
        // Legacy firmware-owned fallback when KMS is disabled (pi5_kms=0).
        const auto channel = c0_channel_snapshot(d.port);
        HvsPlane plane{};
        uint32_t ctl0 = 0u;
        kpi_IOLockLock(d.fb_lock);
        const bool has_buffer = channel.running() && read_c0_linear_plane(d.port, channel.list, plane, ctl0) &&
                                (plane.address == d.fb.phys_addr ||
                                 (d.scan1.valid() && plane.address == d.scan1.phys)) &&
                                plane.width == d.fb.width && plane.height == d.fb.height;
        kpi_IOLockUnlock(d.fb_lock);
        if (!has_buffer) {
            failed(incoming_id);
            return;
        }
        mem_copy(d.edid_raw, raw, len);
        mem_copy(&d.edid_mode, &mode, sizeof(mode));
        d.edid_len = len;
        d.has_edid = true;
    }
    publish_mode_properties(d, service);
    __atomic_store_n(&d.digital_out_state, 1u, __ATOMIC_RELEASE);
    kpi_IORegistryEntry_setPropBool(service, "PectinDisplayConnected", true);
    hdmi_audio::reconnect_sink(d.port, raw, len, mode.monitor_name);
    if (!d.secondary) g_edid_from_ddc = true;
    monitor.connected(incoming_id);
    admission.finish();
    send_hotplug(d, 1u);
}

bool card_displays_settled() noexcept {
    for (uint32_t i = 0u; i < kCardDisplays; ++i) {
        const auto *d = card_display(i);
        if (d && (addon_of(*d).edid != nullptr) != (__atomic_load_n(&d->digital_out_state, __ATOMIC_ACQUIRE) != 0u)) return false;
    }
    return true;
}

// The add-on's list replaces the timings of the first EDID block, which are only some of the monitor's.
void take_card_modes(const AddonDisplay &a, mbox::EdidMode &mode) noexcept {
    const auto *modes = reinterpret_cast<const addon_mode *>(a.copy + 128u);
    uint32_t n = 0u;
    for (uint32_t i = 0u; i < a.mode_count; ++i) {
        const auto &m = modes[i];
        if (m.hdisplay < 640u || m.hdisplay > 4096u || m.vdisplay < 480u || m.vdisplay > 2160u || !m.clock ||
            m.htotal <= m.hdisplay || m.vtotal <= m.vdisplay) continue;
        mbox::EdidTiming t{};
        t.width = m.hdisplay;
        t.height = m.vdisplay;
        t.h_blank = static_cast<uint16_t>(m.htotal - m.hdisplay);
        t.h_fp = static_cast<uint16_t>(m.hsync_start - m.hdisplay);
        t.h_sw = static_cast<uint16_t>(m.hsync_end - m.hsync_start);
        t.v_blank = static_cast<uint16_t>(m.vtotal - m.vdisplay);
        t.v_fp = static_cast<uint16_t>(m.vsync_start - m.vdisplay);
        t.v_sw = static_cast<uint16_t>(m.vsync_end - m.vsync_start);
        t.refresh_mhz = static_cast<uint32_t>(m.clock * 1000000ull / (static_cast<uint32_t>(m.htotal) * m.vtotal));
        t.pclk_hz = m.clock > ~0u / 1000u ? ~0u : m.clock * 1000u;
        t.flags = mbox::kEdidFlagHasDtd;
        if (!(m.negative & 1u)) t.flags |= mbox::kEdidFlagHPos;
        if (!(m.negative & 2u)) t.flags |= mbox::kEdidFlagVPos;
        t.preferred = n == 0u;
        mode.timings[n] = t;
        if (++n == mbox::kEdidMaxTimings) break;
    }
    if (!n) return;
    mode.timing_count = n;
    mode.width = mode.timings[0].width;
    mode.height = mode.timings[0].height;
    mode.refresh_mhz = mode.timings[0].refresh_mhz;
}

// The add-on's word is all there is about the monitor.
[[gnu::cold, clang::minsize]] void poll_card_display(DisplayState &d) noexcept {
    DisplayChange admission(d);
    if (!admission.owned) return;
    auto *service = static_cast<IOService *>(d.mfb_instance);
    const uint8_t *const edid = addon_watching(d) ? addon_of(d).edid : nullptr;
    const bool connected = __atomic_load_n(&d.digital_out_state, __ATOMIC_ACQUIRE) != 0u;
    bool same = edid && d.has_edid;
    for (uint32_t i = 0u; same && i < 128u; ++i) same = edid[i] == d.edid_raw[i];
    if (connected ? same : !edid) return;
    if (connected) {
        __atomic_store_n(&d.digital_out_state, 0u, __ATOMIC_RELEASE);
        kpi_IORegistryEntry_setPropBool(service, "PectinDisplayConnected", false);
        send_hotplug(d, 0u);
        if (!edid) return;
        kpi_IOSleep(1000u); // macOS sees the old monitor go first
    }
    if (!same) {
        mbox::EdidMode mode;
        if (!mbox::parse_edid_full(edid, 128u, mode)) return;
        take_card_modes(addon_of(d), mode);
        mem_copy(d.edid_raw, edid, d.edid_len = 128u);
        mem_copy(&d.edid_mode, &mode, sizeof(mode));
        d.has_edid = true;
        const bool fits = mode.width >= 640u && mode.width <= 4096u && mode.height >= 480u && mode.height <= 2160u;
        resize_card_display(d, fits ? mode.width : 1920u, fits ? mode.height : 1080u, fits ? mode.refresh_mhz : 60000u);
        ++g_hp_mode_list_gen;
        d.timing_id_base = card_timing_ids(d);
        build_display_mode_table(d);
        publish_mode_properties(d, service);
    }
    __atomic_store_n(&d.digital_out_state, 1u, __ATOMIC_RELEASE);
    kpi_IORegistryEntry_setPropBool(service, "PectinDisplayConnected", true);
    admission.finish();
    send_hotplug(d, 1u);
}

struct DisplayWatchGuard {
    DisplayWatchGuard() noexcept { if (g_dual_lock) kpi_IOLockLock(g_dual_lock); }
    ~DisplayWatchGuard() { if (g_dual_lock) kpi_IOLockUnlock(g_dual_lock); }
};

uint32_t hp_sleep_or_hpd(uint32_t ms) noexcept {
    if (!g_hpd_irq_enabled) {
        kpi_IOSleep(ms);
        return ms;
    }
    const uint64_t t0 = now_usec();
    uint64_t now_abs = 0, delta_abs = 0;
    kpi_clock_get_uptime(&now_abs);
    kpi_nanoseconds_to_absolutetime(static_cast<uint64_t>(ms) * 1000000ull, &delta_abs);
    const int wres = kpi_assert_wait_deadline(&g_hpd_irq_pending, 0, now_abs + delta_abs);
    if (__atomic_exchange_n(&g_hpd_irq_pending, false, __ATOMIC_ACQ_REL)) {
        kpi_thread_wakeup_prim(&g_hpd_irq_pending, false, kThreadAwakened);
    }
    if (wres == kThreadWaiting) (void)kpi_thread_block(nullptr);
    __atomic_store_n(&g_hpd_irq_pending, false, __ATOMIC_RELEASE);
    const uint64_t dt_ms = (now_usec() - t0) / 1000ull;
    return dt_ms ? static_cast<uint32_t>(dt_ms) : 1u;
}

bool hp_monitor_settled(const hotplug::Monitor &m) noexcept {
    if (m.state == hotplug::State::kNoScanout) return false;
    if (m.fail_streak != 0u) return false;
    if (m.state == hotplug::State::kAbsent && m.ok_streak != 0u) return false;
    return m.ok_streak != 1u; // another monitor, seen once
}

[[gnu::cold, clang::minsize]] void hp_thread(void *) noexcept {
    setup_hdmi_hpd_irq();
    klog("[pectin:hotplug] monitor watch started: %s, DDC seen=%u, HPD IRQ=%u\n",
         g_mon.state == hotplug::State::kConnected ? "display connected"
         : g_mon.state == hotplug::State::kNoScanout ? "monitor present, no framebuffer yet" : "no display",
         g_mon.ddc_seen ? 1u : 0u, g_hpd_irq_enabled ? 1u : 0u);
    bool last_answer = g_mon.ddc_seen;
    hotplug::Monitor per_port[2];
    bool dual_started = false;
    for (;;) {
        const bool settled = dual_started
            ? (hp_monitor_settled(per_port[0]) && hp_monitor_settled(per_port[1]) &&
               card_displays_settled())
            : hp_monitor_settled(g_mon);
        const uint32_t interval = (g_hpd_irq_enabled && settled && follows_power(g_primary) && follows_power(g_secondary))
            ? 15000u
            : (dual_started ? hotplug::Monitor::kPollAbsentMs : g_mon.poll_interval_ms());
        const uint32_t elapsed = hp_sleep_or_hpd(interval);
        DisplayWatchGuard guard;
        if (g_notify_lock) {
            kpi_IOLockLock(g_notify_lock);
            resend_hotplug_locked();
            kpi_IOLockUnlock(g_notify_lock);
        }
        if (dual_displays_published()) {
            if (!dual_started) {
                const bool pri_conn = __atomic_load_n(&g_primary.digital_out_state, __ATOMIC_ACQUIRE) != 0u;
                const bool sec_conn = __atomic_load_n(&g_secondary.digital_out_state, __ATOMIC_ACQUIRE) != 0u;
                per_port[g_primary.port].boot(
                    pri_conn, g_primary.has_edid,
                    g_primary.has_edid ? hotplug::edid_id_from(g_primary.edid_raw, g_primary.port) : hotplug::EdidId{});
                if (pri_conn && g_primary.has_edid && !g_edid_from_ddc) {
                    // Require fresh confirmations before acquiring the first direct record.
                    per_port[g_primary.port].ok_streak = 0u;
                }
                per_port[g_secondary.port].boot(
                    sec_conn, g_secondary.has_edid,
                    g_secondary.has_edid ? hotplug::edid_id_from(g_secondary.edid_raw, g_secondary.port) : hotplug::EdidId{});
                dual_started = true;
            }
            follow_power(g_primary);
            follow_power(g_secondary);
            poll_dual_connector(g_primary, per_port[g_primary.port], elapsed);
            poll_dual_connector(g_secondary, per_port[g_secondary.port], elapsed);
            follow_addon(g_primary, per_port[g_primary.port]);
            follow_addon(g_secondary, per_port[g_secondary.port]);
            for (uint32_t i = 0u; i < kCardDisplays; ++i) {
                if (auto *d = card_display(i)) poll_card_display(*d);
            }
            continue;
        }
        follow_power(g_primary);
        if (g_primary.signal == DisplayState::Signal::off && connected(g_primary)) continue;
        hotplug::EdidId seen{};
        uint32_t port = g_hp_port;
        uint32_t st[2] = {0u, 0u};
        const bool answered = hp_probe(seen, port, st);
        if (connected(g_primary) && sleeps(g_primary, answered)) continue;
        if (answered != last_answer) {
            if (answered) hp_log_id("monitor answers", port, seen);
            else klog("[pectin:hotplug] DDC silent (DDC0 st=0x%x, DDC1 st=0x%x)\n", st[0], st[1]);
            last_answer = answered;
        }
        DisplayChange admission(g_primary);
        if (!admission.owned || g_primary.blocked()) continue;
        const hotplug::Event ev = g_mon.on_probe(answered, seen, elapsed);
        if (ev == hotplug::Event::kNone) follow_addon(g_primary, g_mon);
        if (ev == hotplug::Event::kNone) continue;
        if (ev != hotplug::Event::kRetry || g_hp_quiet_logs < 6u) {
            klog("[pectin:hotplug] event %s\n", hotplug::event_name(ev));
        }
        hotplug::EdidId id{};
        switch (ev) {
            case hotplug::Event::kConnect:
            case hotplug::Event::kRetry:
                g_hp_port = port;
                if (hp_connect(ConnectKind::kFresh, port, id)) {
                    g_mon.connected(id);
                    g_hp_quiet_logs = 0u;
                } else {
                    g_mon.scanout_failed(id.valid ? id : seen);
                    if (g_hp_quiet_logs < 6u && ++g_hp_quiet_logs == 6u) {
                        klog("[pectin:hotplug] still no framebuffer: retrying every %u ms, further retries not logged\n",
                             hotplug::Monitor::kRetryScanoutMs);
                    }
                }
                break;
            case hotplug::Event::kChanged: {
                g_hp_port = port;
                const bool first_edid = !g_primary.has_edid || !g_edid_from_ddc;
                if (!first_edid) hdmi_kms::receiver_detached(g_primary.port);
                const ConnectKind kind = first_edid ? ConnectKind::kFirstEdid : ConnectKind::kSwap;
                if (hp_connect(kind, port, id)) {
                    g_mon.connected(id);
                } else if (kind == ConnectKind::kSwap) {
                    /* the new monitor could not be driven: it is not connected for macOS */
                    if (__atomic_load_n(&g_primary.digital_out_state, __ATOMIC_ACQUIRE) != 0u) hp_set_connection(0u);
                    g_mon.scanout_failed(id.valid ? id : seen);
                } else {
                    g_mon.first_edid_failed();  /* firmware display keeps running */
                }
                break;
            }
            case hotplug::Event::kDisconnect:
                if (hold_for_addon()) break;
                hdmi_kms::receiver_detached(g_primary.port);
                klog("[pectin:hotplug] monitor removed (DDC silent for %u polls): display disconnected\n",
                     hotplug::Monitor::kRemoveConfirm);
                hp_set_connection(0u);
                break;
            case hotplug::Event::kNone:
                break;
        }
    }
}

}  // namespace

// The locks keep every picture, pointer and mode change away from the hardware until system_wake().
[[gnu::cold, clang::minsize]] void system_sleep() noexcept {
    if (!g_dual_lock) return;
    kpi_IOLockLock(g_dual_lock);
    DisplayState *const displays[] = {&g_primary, &g_secondary};
    for (auto *d : displays)
        if (d->present_lock) kpi_IOLockLock(d->present_lock);
    for (auto *d : displays)
        if (d->kms_active && d->signal != DisplayState::Signal::off) hdmi_audio::invalidate_link(d->port);
    for (auto *d : displays)
        if (d->fb_lock) kpi_IOLockLock(d->fb_lock);
    if (g_primary.dsi_panel) (void)dsi::blank(true);
    if (!g_primary.kms_active && g_primary.fb_is_firmware)
        klog("[pectin:disp] the firmware's picture does not come back after sleep\n");
    for (auto *d : displays) {
        if (!d->kms_active || d->blocked()) continue;
        if (d->signal != DisplayState::Signal::off) (void)hdmi_kms::disable_port(d->port);
        d->signal = DisplayState::Signal::off;
        d->woken_us = 0u;
        d->lost_power = true;
    }
}

// An output starts again when macOS wants a picture, as after the display was turned off.
[[gnu::cold, clang::minsize]] void system_wake(bool rp1) noexcept {
    if (!g_dual_lock) return;
    if (g_primary.dsi_panel) {
        if (!rp1) __atomic_store_n(&g_primary.kms_uncertain, true, __ATOMIC_RELEASE);
        else if (!g_primary.blanked) (void)dsi::blank(false);
    }
    if (g_primary.lost_power || g_secondary.lost_power) hdmi_kms::power_lost();
    DisplayState *const displays[] = {&g_primary, &g_secondary};
    for (auto *d : displays) {
        if (d->fb_lock) kpi_IOLockUnlock(d->fb_lock);
        if (d->present_lock) kpi_IOLockUnlock(d->present_lock);
    }
    kpi_IOLockUnlock(g_dual_lock);
    wake_monitor_watch();
}

[[gnu::cold, clang::minsize]] void addon_monitor(uint32_t display, const uint8_t *edid, bool gone, const addon_mode *modes,
                                                   uint32_t count) noexcept {
    if (display >= addon_displays()) return;
    DisplayWatchGuard guard;
    auto &a = g_addon[display];
    if (!a.copy) a.copy = static_cast<uint8_t *>(kpi_IOMallocData(128u + kMaxModes * sizeof(addon_mode)));
    a.edid = edid ? a.copy : nullptr;
    if (a.edid) {
        mem_copy(a.copy, edid, 128u);
        a.mode_count = !modes ? 0u : count < kMaxModes ? count : kMaxModes;
        if (a.mode_count) mem_copy(a.copy + 128u, modes, a.mode_count * sizeof(addon_mode));
    }
    a.away |= gone;
    __atomic_store_n(&a.gone, gone, __ATOMIC_RELEASE);
    wake_monitor_watch();
}

[[gnu::cold, clang::minsize]] void start_hotplug_monitor(uint32_t mode_arg, bool edid_from_ddc, uint32_t ddc_port, bool firmware_port_known) noexcept {
    if (mode_arg == 0u) {
        klog("[pectin:hotplug] disabled by pi5_hotplug=0: display decided at boot, always reported connected\n");
        return;
    }
    g_edid_from_ddc = edid_from_ddc;
    g_hp_port = ddc_port;
    g_hp_boot_port_known = firmware_port_known;
    const hotplug::EdidId boot_id = (g_primary.has_edid && edid_from_ddc) ? hotplug::edid_id_from(g_primary.edid_raw, ddc_port) : hotplug::EdidId{};
    g_mon.boot(g_primary.fb_is_firmware, g_primary.has_edid && edid_from_ddc, boot_id);
    klog("[pectin:hotplug] boot: %s -> GetDigitalOutState=%u (pi5_hotplug=%u)\n",
         g_primary.fb_is_firmware ? "firmware framebuffer scanned out" : "no firmware display (RAM fallback framebuffer)",
         static_cast<uint32_t>(g_primary.digital_out_state), mode_arg);
    if (!mbox::is_ready() || !kpi_IOCreateThread(hp_thread, nullptr)) {
        klog("[pectin:hotplug] monitor watch thread not started (mailbox ready=%u)\n", mbox::is_ready() ? 1u : 0u);
    }
}

}  // namespace pectin::display

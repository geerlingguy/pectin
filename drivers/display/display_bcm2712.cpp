/* Raspberry Pi 5 (BCM2712) Display bring-up for macOS 27.2.1 (vma2).
 *
 * Provides:
 *   1. Live VideoCore HDMI (or reserved 1024x768x32 fallback) framebuffer + IOBootFramebuffer.
 *   2. `PectinMobileFramebuffer` (IOMobileFramebuffer subclass) +
 *      `IOMobileFramebufferPectinUserClient` (IOSurface scanout to the selected display)
 *      so macOS 27 WindowServer / SkyLight / QuartzCore composites frames natively.
 */

#include "display_bcm2712.hpp"
#include "software_frame.hpp"
#include "swap.hpp"
#include "cursor.hpp"
#include "hvs_plane.hpp"
#include "display_firmware_scanout.hpp"
#include "hdmi_kms_bcm2712.hpp"
#include "hdmi_audio_bcm2712.hpp"
#include "display_hotplug.hpp"
#include "vc_mailbox.hpp"
#include "platform.hpp"
#include "vma2_kpi.hpp"
#include "v3d71_hw.hpp"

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
inline constexpr uint32_t kGammaTableSize = 0xc0cu;

struct DisplayState {
    FramebufferDesc fb{};
    IOMemoryDescriptor *fb_md = nullptr;
    IOMemoryMap *fb_map = nullptr;
    uint8_t *fb_pixels = nullptr;
    IOLock *fb_lock = nullptr;
    bool fb_double_buffered = false;
    uint32_t fb_back_idx = 0u;
    uint32_t fb_frame_bytes = 0u;
    uint64_t vsync_flips = 0ULL;
    uint64_t last_flip_us = 0ULL;
    uint64_t frame_dt_accum_us = 0ULL;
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
    mbox::EdidTiming active_kms_timing{};
    uint32_t active_refresh_mhz = 60000u;
    uint32_t fb_phys_gen = 1u;            /* bumped whenever g_primary.fb moves or changes size */
    uint64_t digital_out_state = 1u;      /* IOMobileFramebufferGetDigitalOutState: 1 = connected */
    uint32_t timing_id_base = kTimingIdBase;  /* TimingElements IDs; new range for a new mode list */
    IOMemoryDescriptor *fb_md_retired = nullptr;  /* previous framebuffer, freed one change later */
    IOMemoryMap *fb_map_retired = nullptr;
    uint32_t color_remap_mode = 0u;
    uint8_t *gamma_table = nullptr;
    bool gamma_valid = false;
    bool hvs_cursor_ready = false;
    bool cursor_soft = false;   /* no HVS output (headless): the cursor image is kept only for a mirror */
    uint32_t hvs_ch = 0u;
    uint32_t hvs_orig_dl = 0u;
    uint32_t hvs_active_slot = 0u;
    uint32_t hvs_primary[8]{};
    Raster scan_layout{}; // shared by the desktop flip and later cursor-only lists
    platform::UncachedDmaRegion cursor_memory{};
    cursor::Storage cursor_storage{};
    cursor::Snapshot pointer{};
    void *mfb_instance = nullptr;
    uint32_t mfb_display_id = 1u;
    platform::UncachedDmaRegion scan1{};
    uint32_t scan_front = 0u;      /* buffer the newest armed display list scans out */
    uint64_t scan_address = 0;    // expected primary plane address
    uint32_t scan_arm_frcnt = 0u;  /* SCALER6_DISPX_STATUS.FRCNT when it was armed */
    bool scan_pending = false;     /* armed, not yet known to be taken over by HVS6 */
    bool scan_broken = false;      /* setup failed or a flip was never taken over: single buffer */
    uintptr_t scan_owner = 0u;     /* the one client that flips (WindowServer's) */
    ScanoutStats scan_stats{};
    uint64_t scan_waits = 0ULL;
    uint32_t port = 0u;
    uint32_t firmware_index = 0u;
    bool secondary = false;
    bool fixed_timing = false;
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
    uint32_t direct_shown = 0u;    /* the surface of the last flip, if it came this way */
    uint64_t direct_time = 0ULL;
    uint64_t direct_flips = 0ULL;
    uint64_t direct_skips = 0ULL;
    IOLock *present_lock = nullptr;
};

DisplayState g_primary;
DisplayState g_secondary;
IOLock *g_dual_lock = nullptr;
uintptr_t g_dual_owner = 0;
task_t g_dual_task = nullptr;
bool g_dual_published = false;
bool g_secondary_prepared = false;

/* Last time an external mirror (the AMD card's desktop copy) asked for the scanout. */
uint64_t g_mirror_seen_us = 0u;

bool mirror_active() noexcept {
    const uint64_t seen = __atomic_load_n(&g_mirror_seen_us, __ATOMIC_ACQUIRE);
    return seen != 0u && now_usec() - seen < 5000000ULL;   /* the mirror polls at least once a second */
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
    return self == g_secondary.mfb_instance ? g_secondary : g_primary;
}

// Each output owns three HVS lists. A list always includes the desktop
// and can also reference a premultiplied BGRA cursor.
inline constexpr uint64_t kHvs6PhysBase   = 0x107c580000ULL;
inline constexpr uint32_t kHvs6MmioSize   = 0x1a000u;
inline constexpr uint32_t kHvs6DlistOff   = 0x4000u;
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
static_assert(2 * hvs::Plane::limit + 1 <= kListWords);
static_assert(filter_address(false) + hvs::filter_words <= list_base(true));
static_assert(filter_address(true) + hvs::filter_words <= 4096);

MmioRegion g_hvs{};
bool g_hvs_d0 = false;
platform::UncachedDmaRegion g_kms_fb0{};
platform::UncachedDmaRegion g_kms_fb0_retired{};
platform::UncachedDmaRegion g_kms_fb1{};
platform::UncachedDmaRegion g_kms_fb1_retired{};
platform::UncachedDmaRegion g_scan1_retired{};

inline uint32_t hvs_ctrl0_reg(uint32_t ch) noexcept  { return g_hvs_d0 ? (0x100u + ch * 0x40u) : (0x30u + ch * 0x20u); }
inline uint32_t hvs_lptrs_reg(uint32_t ch) noexcept  { return g_hvs_d0 ? (0x110u + ch * 0x40u) : (0x3cu + ch * 0x20u); }
inline uint32_t hvs_status_reg(uint32_t ch) noexcept { return g_hvs_d0 ? (0x118u + ch * 0x40u) : (0x44u + ch * 0x20u); }
inline uint32_t hvs_dl_reg(uint32_t ch) noexcept     { return g_hvs_d0 ? (0x11cu + ch * 0x40u) : (0x48u + ch * 0x20u); }

void commit_planes_locked(DisplayState &d, bool upload = false) noexcept {
    if (!d.hvs_cursor_ready || !d.cursor_memory.valid()) return;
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

    const unsigned filter = filter_address(d.secondary);
    const hvs::Desktop desktop(d.hvs_primary, d.scan_layout, d.fb.width, d.fb.height, d.port, filter);
    for (unsigned i = 0; i < desktop.size; ++i) g_hvs.wr32(base + 4 * i, desktop.words[i]);

    auto &storage = d.cursor_storage;
    if (upload) {
        storage.current = storage.available((lact - slot_a) / kListWords, (armed - slot_a) / kListWords);
        d.pointer.upload(d.cursor_memory.as<volatile uint32_t>() + storage.current * cursor::bank_bytes / sizeof(uint32_t));
    }
    storage.images[(slot - slot_a) / kListWords] = storage.current;
    const auto address = d.cursor_memory.phys + storage.current * cursor::bank_bytes;
    const cursor::Plane pointer(d.pointer, d.fb.width, d.fb.height, address, d.hvs_primary[0], d.port, filter);
    const uint32_t overlay = base + 4 * desktop.size;
    for (unsigned i = 0; i < pointer.size; ++i) g_hvs.wr32(overlay + 4 * i, pointer.words[i]);
    g_hvs.wr32(overlay + 4 * pointer.size, hvs::end);

    asm volatile("dsb sy" ::: "memory");
    /* SCALER6_DISPX_LPTRS is the writable dlist head pointer (bits 11:0);
     * SCALER6_DISPX_DL is the read-only hardware-latched LACT status! */
    g_hvs.wr32(hvs_lptrs_reg(d.hvs_ch), slot & 0xfffu);
    d.hvs_active_slot = slot;
}

/* Runs at boot and again after every hot-plug framebuffer change (the HVS6 is mapped and the
 * cursor buffer allocated only once). */
void hvs_cursor_init(DisplayState &d) noexcept {
    if (d.hvs_cursor_ready || d.fb.phys_addr == 0ULL || d.fb.width == 0u || d.fb.height == 0u) return;
    if (!g_hvs.valid() && !g_hvs.map(kHvs6PhysBase, kHvs6MmioSize)) return;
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
        /* No HDMI output (headless): keep the cursor image anyway, for a mirror (scanout_view) */
        if (!d.cursor_memory.valid() && !d.pointer.pixels) {
            auto *pixels = static_cast<uint32_t *>(kpi_IOMallocData(cursor::source_bytes));
            if (pixels && d.cursor_memory.alloc(cursor::banks * cursor::bank_bytes, kHostPageSize)) {
                mem_zero(pixels, cursor::source_bytes);
                d.pointer.pixels = pixels;
                d.cursor_soft = true;
                klog("[pectin:hvs] headless: cursor kept for mirrors only\n");
            } else if (pixels) {
                kpi_IOFreeData(pixels, cursor::source_bytes);
            }
        }
        return;
    }
    if (d.cursor_memory.valid()) {
        if (d.cursor_soft) {
            /* first real output after a headless start: its filter was never written */
            for (unsigned i = 0; i < hvs::filter_words; ++i)
                g_hvs.wr32(kHvs6DlistOff + 4 * (filter_address(d.secondary) + i), hvs::coefficient_word(i));
            d.cursor_soft = false;
        }
        /* hot-plug re-init: same cursor buffer and image, new channel / primary plane */
        if (d.fb_lock) kpi_IOLockLock(d.fb_lock);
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

    // Both allocations live with the output, including across mode changes.
    auto *pixels = static_cast<uint32_t *>(kpi_IOMallocData(cursor::source_bytes));
    if (!pixels) return;
    if (!d.cursor_memory.alloc(cursor::banks * cursor::bank_bytes, kHostPageSize)) {
        kpi_IOFreeData(pixels, cursor::source_bytes);
        klog("[pectin:hvs] Cannot allocate cursor buffers\n");
        return;
    }
    // Cursor swaps can precede publication of the second display.
    for (unsigned i = 0; i < hvs::filter_words; ++i)
        g_hvs.wr32(kHvs6DlistOff + 4 * (filter_address(d.secondary) + i), hvs::coefficient_word(i));
    mem_zero(pixels, cursor::source_bytes);
    d.pointer.pixels = pixels;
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
};

inline constexpr uint32_t kUcStateOffset = 0x180u;
static_assert(kUcStateOffset + sizeof(MfbUcState) <= kUcInstanceSize, "MfbUcState outgrew the instance");

inline MfbUcState *uc_state(void *self) noexcept {
    return reinterpret_cast<MfbUcState *>(static_cast<uint8_t *>(self) + kUcStateOffset);
}

/* Notification ports and hot-plug callouts of the IOMobileFramebuffer user clients
 * (display_hotplug.hpp). Lock order: a client's st->lock, then g_notify_lock. */
hotplug::NotifyTable<void> g_notify{};
IOLock *g_notify_lock = nullptr;
uint32_t g_notify_logs = 0u;

void release_port(void *port) noexcept { kpi_ipc_port_release_send(port); }

/* Drops every port `uc` registered (client closed or freed). */
void notify_forget(void *uc) noexcept {
    if (!g_notify_lock) return;
    void *drop[hotplug::kNotifyTypes]{};
    uint32_t n = 0u;
    kpi_IOLockLock(g_notify_lock);
    g_notify.remove(uc, [&](void *p) { if (n < hotplug::kNotifyTypes) drop[n++] = p; });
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

/* External method 72 SetNotify {callback, refcon, type, tag mask} (IOMobileFramebufferUserClient::
 * s_set_notify in 26B131). Runs in the client's task, which setAsyncReference64 needs. */
IOReturn mfb_uc_set_notify(void *self, task_t task, uint64_t callback, uint64_t refcon, uint32_t type) noexcept {
    if (!g_notify_lock) return kIOReturnNotReady;
    kpi_IOLockLock(g_notify_lock);
    const IOReturn rc = g_notify.set_notify(
        self, callback, refcon, type, [&](void *port, uint64_t cb, uint64_t rf, uint64_t ref[8]) {
            kpi_IOUserClient_setAsyncReference64(ref, port, cb, rf, task);
        });
    const bool log = type == hotplug::kNotifyHotPlug && g_notify_logs < 24u;
    if (log) ++g_notify_logs;
    kpi_IOLockUnlock(g_notify_lock);
    if (log) {
        klog("[pectin:hotplug] IOMFB client 0x%llx: hot-plug callout %s (rc=0x%x)\n",
             static_cast<unsigned long long>(reinterpret_cast<uintptr_t>(self) & 0xffffu),
             callback ? "armed" : "removed", static_cast<uint32_t>(rc));
    }
    return rc;
}

/* Delivers a hot-plug state change the way IOMobileFramebufferLegacy::hotPlug_notify does:
 * async result kIOReturnSuccess with two 32-bit arguments (state low, high), may be dropped if
 * the client's queue is full (kIOUserNotifyOptionCanDrop). QuartzCore's
 * IOMFBServer::hotplug_callback then re-reads the display modes. */
void send_hotplug(DisplayState &d, uint64_t state) noexcept {
    if (!g_notify_lock) return;
    uint32_t failed = 0u;
    IOReturn last_err = kIOReturnSuccess;
    kpi_IOLockLock(g_notify_lock);
    uint32_t sent = 0;
    (void)g_notify.for_each_hotplug([&](hotplug::NotifyClient<void> &e) {
        if (uc_state(const_cast<void *>(e.uc))->display != &d) return;
        ++sent;
        uint64_t a[2] = {state & 0xffffffffULL, state >> 32};
        const IOReturn r = kpi_IOUserClient_sendAsyncResult64WithOptions(e.hotplug_ref, kIOReturnSuccess, a, 2u,
                                                                         1u /* kIOUserNotifyOptionCanDrop */);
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
    if (refresh_mhz < 23000u || refresh_mhz > 240000u) refresh_mhz = 60000u;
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
    const mbox::EdidTiming *pref_dtd = nullptr;
    uint32_t pref_hz = 60000u;
    if (d.has_edid) {
        if (d.edid_mode.width == d.fb.width && d.edid_mode.height == d.fb.height &&
            d.edid_mode.refresh_mhz >= 23000u) {
            pref_hz = d.edid_mode.refresh_mhz;
        }
        for (uint32_t i = 0; i < d.edid_mode.timing_count; ++i) {
            const auto &t = d.edid_mode.timings[i];
            if (t.width == d.fb.width && t.height == d.fb.height) {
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
    d.active_color_id = kColorIdBase;
    d.logical_w = d.fb.width;
    d.logical_h = d.fb.height;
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

enum class ModeChange { Runtime, Boot, AdoptStage1 };

/* Native BCM2712 HDMI0/HDMI1 KMS mode switch: allocates/reuses a contiguous XNU DRAM
 * framebuffer (supporting up to 4K 3840x2160 / 4096x2160 without VideoCore's 16 MiB FB cap),
 * reprograms PHY/PLL/SCDC/PV/HVS6 directly, re-arms the hardware cursor & two-buffer scanout,
 * and bumps fb_phys_gen so WindowServer seamlessly re-maps the new scanout geometry. */
bool kms_apply_mode(DisplayState &d, const mbox::EdidTiming &timing,
                    ModeChange change = ModeChange::Runtime) noexcept {
    const bool is_boot = change != ModeChange::Runtime;
    if (!hdmi_kms::is_supported()) return false;
    if (timing.width < 640u || timing.width > 4096u ||
        timing.height < 480u || timing.height > 2160u ||
        timing.pclk_hz < 25000000u || timing.pclk_hz > 600000000u) {
        return false;
    }
    const uint32_t stride = (timing.width * 4u + 63u) & ~63u;
    const uint32_t frame_bytes = stride * timing.height;
    if (frame_bytes == 0u || frame_bytes > (36u * 1024u * 1024u)) return false;

    platform::UncachedDmaRegion &kms_fb = d.secondary ? g_kms_fb1 : g_kms_fb0;
    platform::UncachedDmaRegion &kms_fb_retired = d.secondary ? g_kms_fb1_retired : g_kms_fb0_retired;
    platform::UncachedDmaRegion next_fb{};
    bool allocated_new = false;
    uint64_t target_pa = 0ULL;
    uintptr_t target_va = 0u;
    size_t target_size = 0u;
    IOBufferMemoryDescriptor *target_desc = nullptr;

    if (kms_fb.valid() && kms_fb.size_bytes >= frame_bytes) {
        target_pa = kms_fb.phys;
        target_va = kms_fb.uncached_va;
        target_size = kms_fb.size_bytes;
        target_desc = kms_fb.desc;
        if (!is_boot && (timing.width != d.fb.width || timing.height != d.fb.height)) {
            if (void *cached_va = kpi_IOBufferMemoryDescriptor_getBytesNoCopy(kms_fb.desc)) {
                mem_zero(cached_va, frame_bytes);
                cpu_cache_clean_inv(cached_va, frame_bytes);
            }
        }
    } else {
        if (!next_fb.alloc(frame_bytes, 65536u)) {
            klog("[pectin:kms] DRAM fb%u alloc (%u bytes for %ux%u) failed\n",
                 d.secondary ? 1u : 0u, frame_bytes, timing.width, timing.height);
            return false;
        }
        allocated_new = true;
        target_pa = next_fb.phys;
        target_va = next_fb.uncached_va;
        target_size = next_fb.size_bytes;
        target_desc = next_fb.desc;
    }

    if (change == ModeChange::AdoptStage1) {
        auto *pixels = static_cast<uint8_t *>(kpi_IOBufferMemoryDescriptor_getBytesNoCopy(target_desc));
        const bool copied = prepare_boot_frame(d, {pixels, timing.width, timing.height, stride});
        if (copied) cpu_cache_clean_inv(pixels, frame_bytes);
        klog("[pectin:disp] boot frame %ux%u -> %ux%u copied=%u\n",
             d.fb.width, d.fb.height, timing.width, timing.height, copied ? 1u : 0u);
    }

    if (!is_boot && !d.secondary) hdmi_audio::invalidate_link();

    if (d.present_lock) kpi_IOLockLock(d.present_lock);
    bool cursor_was_ready = false;
    if (d.fb_lock) {
        kpi_IOLockLock(d.fb_lock);
        cursor_was_ready = d.hvs_cursor_ready;
        d.hvs_cursor_ready = false;
        d.scan_stats.settle();
        d.scan_pending = false;
        d.scan_front = 0u;
        d.scan_broken = true;
        kpi_IOLockUnlock(d.fb_lock);
    }

    const uint32_t dlist_slot = list_base(d.secondary);
    const bool is_hdmi = !d.has_edid || d.edid_mode.is_hdmi;
    const bool scdc_ok = d.has_edid && d.edid_mode.scdc_supported;
    hdmi_kms::ModeSetResult res{};
    if (!hdmi_kms::set_mode(d.port, timing, target_pa, stride, dlist_slot, is_hdmi, scdc_ok, res)) {
        if (allocated_new) next_fb.release();
        if (d.fb_lock) {
            kpi_IOLockLock(d.fb_lock);
            d.hvs_cursor_ready = cursor_was_ready;
            d.scan_broken = false;
            kpi_IOLockUnlock(d.fb_lock);
        }
        if (d.present_lock) kpi_IOLockUnlock(d.present_lock);
        klog("[pectin:kms] HDMI%u set_mode %ux%u@%u.%03uHz failed\n",
             d.port, timing.width, timing.height, timing.refresh_mhz / 1000u, timing.refresh_mhz % 1000u);
        return false;
    }

    if (!g_hvs.valid()) (void)g_hvs.map(kHvs6PhysBase, kHvs6MmioSize);
    auto *new_md = reinterpret_cast<IOMemoryDescriptor *>(target_desc);
    kpi_OSObject_retain(reinterpret_cast<const OSObject *>(new_md));

    IOMemoryDescriptor *free_md = nullptr;
    IOMemoryMap *free_map = nullptr;
    platform::UncachedDmaRegion free_kms{};
    platform::UncachedDmaRegion free_scan{};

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

    d.fb = {target_pa, timing.width, timing.height, stride, static_cast<uint32_t>(target_size)};
    d.fb_md = new_md;
    d.fb_map = nullptr;
    d.fb_pixels = reinterpret_cast<uint8_t *>(target_va);
    d.fb_frame_bytes = frame_bytes;
    d.fb_double_buffered = false;
    d.fb_back_idx = 0u;
    d.fb_is_firmware = true;
    __atomic_store_n(&d.fb_dram, true, __ATOMIC_RELEASE);
    d.kms_active = true;
    d.active_kms_timing = timing;
    d.active_refresh_mhz = timing.refresh_mhz;

    g_hvs_d0 = res.hvs_d0;
    d.hvs_ch = d.port;
    d.hvs_orig_dl = dlist_slot;
    d.scan_layout = {};
    d.hvs_active_slot = dlist_slot;
    for (uint32_t i = 0u; i < 8u; ++i) d.hvs_primary[i] = res.hvs_primary[i];

    free_scan = g_scan1_retired;
    g_scan1_retired = platform::UncachedDmaRegion{};
    if (d.scan1.valid() && d.scan1.size_bytes < static_cast<size_t>(frame_bytes)) {
        g_scan1_retired = d.scan1;
        d.scan1 = platform::UncachedDmaRegion{};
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

    if (d.cursor_memory.valid()) {
        d.hvs_cursor_ready = true;
        commit_planes_locked(d);
    }
    ++d.fb_phys_gen;
    ++d.fb_generation;
    if (d.fb_lock) kpi_IOLockUnlock(d.fb_lock);
    if (d.present_lock) kpi_IOLockUnlock(d.present_lock);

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
    if (!is_boot && !d.secondary && d.has_edid) {
        hdmi_audio::reconnect_sink(d.port, d.edid_raw, d.edid_len);
    }
    return true;
}

/* IOMobileFramebufferSetDigitalOutMode (sel=23) passes (color_id, timing_id).
 * Also accept (timing_id, color_id) if a caller swaps the argument order. */
IOReturn apply_digital_out_mode(DisplayState &d, uint32_t arg0, uint32_t arg1) noexcept {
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

    if (d.fixed_timing && (chosen->width != d.fb.width || chosen->height != d.fb.height)) {
        return kIOReturnUnsupported;
    }

    /* Native BCM2712 HDMI KMS hardware modeset whenever resolution or refresh rate changes. */
    const uint32_t hz_diff = (chosen->refresh_mhz > d.active_refresh_mhz)
        ? (chosen->refresh_mhz - d.active_refresh_mhz)
        : (d.active_refresh_mhz - chosen->refresh_mhz);
    const bool need_kms = !d.fixed_timing && hdmi_kms::is_supported() &&
                          (chosen->width != d.fb.width || chosen->height != d.fb.height || hz_diff >= 500u);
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
        const bool scdc_ok = !d.has_edid || d.edid_mode.scdc_supported;
        if (have_timing && t.pclk_hz <= 600000000u && (t.pclk_hz <= 340000000u || scdc_ok)) {
            (void)kms_apply_mode(d, t);
        }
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

    const uint32_t nat_w = (d.has_edid && d.edid_mode.width >= 640u) ? d.edid_mode.width : d.fb.width;
    const uint32_t nat_h = (d.has_edid && d.edid_mode.height >= 480u) ? d.edid_mode.height : d.fb.height;
    const uint32_t w_cm  = (d.has_edid && d.edid_mode.width_cm > 0u) ? d.edid_mode.width_cm : 53u;
    const uint32_t h_cm  = (d.has_edid && d.edid_mode.height_cm > 0u) ? d.edid_mode.height_cm : 30u;

    /* 1. DisplayAttributes dictionary (matching AppleParavirtDisplay::createDisplayAttributes) */
    if (OSDictionary *disp_attr = kpi_OSDictionary_withCapacity(12u)) {
        if (OSDictionary *prod = kpi_OSDictionary_withCapacity(6u)) {
            dict_set_str(prod, "ManufacturerID",
                         (d.has_edid && d.edid_mode.manufacturer[0]) ? d.edid_mode.manufacturer : "RPI");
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

        /* Publish fixed sRGB primaries regardless of EDID. WindowServer can still
         * choose RGBA16Float (115) for composition with these display attributes. */
        const uint32_t rx = 41943u;
        const uint32_t ry = 21627u;
        const uint32_t gx = 19661u;
        const uint32_t gy = 39322u;
        const uint32_t bx = 9830u;
        const uint32_t by = 3932u;
        const uint32_t wx = 20493u;
        const uint32_t wy = 21561u;

        if (OSDictionary *chroma = kpi_OSDictionary_withCapacity(3u)) {
            dict_set_subdict(chroma, "Red",   make_color_point_dict(rx, ry, 0x10000u));
            dict_set_subdict(chroma, "Green", make_color_point_dict(gx, gy, 0x10000u));
            dict_set_subdict(chroma, "Blue",  make_color_point_dict(bx, by, 0x10000u));
            dict_set_subdict(disp_attr, "Chromaticity", chroma);
        }
        dict_set_subdict(disp_attr, "DefaultWhitePoint", make_color_point_dict(wx, wy, 0x10000u));
        dict_set_bool(disp_attr, "DefaultColorSpaceIsSRGB", true);
        dict_set_bool(disp_attr, "SupportsStandby", true);
        dict_set_bool(disp_attr, "SupportsPQEOTF", false);
        dict_set_u32(disp_attr, "ContinuousFrequencySupport", 0u);
        dict_set_u32(disp_attr, "MaxHorizontalImageSize", w_cm);
        dict_set_u32(disp_attr, "MaxVerticalImageSize", h_cm);
        dict_set_u32(disp_attr, "NativeFormatHorizontalPixels", nat_w);
        dict_set_u32(disp_attr, "NativeFormatVerticalPixels", nat_h);
        dict_set_u32(disp_attr, "PreciseAspectRatio",
                     nat_h ? static_cast<uint32_t>((static_cast<uint64_t>(nat_w) << 16) / nat_h) : 0x1C71Cu);

        kpi_IORegistryEntry_setPropObj(mfb, "DisplayAttributes", reinterpret_cast<OSObject *>(disp_attr));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(disp_attr));
    }

    /* 2. Transport dictionary */
    if (OSDictionary *transport = kpi_OSDictionary_withCapacity(2u)) {
        dict_set_str(transport, "Upstream", "HDMI");
        dict_set_str(transport, "Downstream", "HDMI");
        kpi_IORegistryEntry_setPropObj(mfb, "Transport", reinterpret_cast<OSObject *>(transport));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(transport));
    }

    /* 3. IOMFBMaxSrcPixels & IOMFBScalingLimits
     * Match real Apple Silicon IOMobileFramebufferShim units: MinScaleFraction=2 (0.5x downscale,
     * unlocking 2x Retina HiDPI scaled modes) and MaxScale=4 (4x upscale), capped at V3D 7.1.7's
     * 4096px max 2D texture width so every HiDPI canvas stays GPU-accelerated. */
    if (OSDictionary *max_src = kpi_OSDictionary_withCapacity(5u)) {
        dict_set_u32(max_src, "MaxSrcBufferWidth", 4096u);
        dict_set_u32(max_src, "MaxSrcBufferHeight", 2560u);
        dict_set_u32(max_src, "MaxSrcRectWidth", 4096u);
        dict_set_u32(max_src, "MaxSrcRectTotal", 4096u * 2560u);
        dict_set_u32(max_src, "IOMFBMaxCompressedSizeInBytes", 0u);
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

    OSArray *color_arr = kpi_OSArray_withCapacity(1u);
    if (color_arr) {
        /* IOAVVideoColorimetry: 10 (0x0a) = sRGB (verified from _IOAVVideoColorimetryString). */
        IOAVVideoColorElement *ce = kpi_IOAVVideoColorElement_withCapabilities(
            2u, 8u, 0u, 0u, 0u, 10u, false, nullptr, nullptr, nullptr, nullptr);
        if (ce) {
            auto *raw = reinterpret_cast<uint8_t *>(ce);
            *reinterpret_cast<uint64_t *>(raw + 0x10u) = kColorIdBase;
            *reinterpret_cast<uint32_t *>(raw + 0x18u) = kColorIdBase;
            kpi_OSArray_setObject(color_arr, reinterpret_cast<const OSObject *>(ce));
            kpi_OSObject_release(reinterpret_cast<const OSObject *>(ce));
        }
        kpi_IORegistryEntry_setPropObj(mfb, "ColorElements", reinterpret_cast<OSObject *>(color_arr));
    }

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
            IOAVVideoTimingElement *te = kpi_IOAVVideoTimingElement_withData(&td, 2u, 4u);
            if (!te) continue;
            auto *raw = reinterpret_cast<uint8_t *>(te);
            *reinterpret_cast<uint64_t *>(raw + 0x10u) = m.timing_id;
            *reinterpret_cast<uint32_t *>(raw + 0x18u) = 1000u - i;
            if (m.preferred) {
                kpi_IOAVVideoTimingElement_setIsPreferred(te, true);
                if (pref_arr) kpi_OSArray_setObject(pref_arr, reinterpret_cast<const OSObject *>(te));
            }
            if (color_arr) kpi_IOAVVideoTimingElement_setColorElements(te, color_arr);
            kpi_OSArray_setObject(timing_arr, reinterpret_cast<const OSObject *>(te));
            kpi_OSObject_release(reinterpret_cast<const OSObject *>(te));
        }
        kpi_IORegistryEntry_setPropObj(mfb, "TimingElements", reinterpret_cast<OSObject *>(timing_arr));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(timing_arr));
    }
    if (pref_arr) {
        kpi_IORegistryEntry_setPropObj(mfb, "PreferredTimingElements", reinterpret_cast<OSObject *>(pref_arr));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(pref_arr));
    }
    if (color_arr) {
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(color_arr));
    }
    klog("[pectin:disp] Published DisplayAttributes + %u TimingElements + ColorElements (IOAVFamily OK)\n",
         d.mode_count);
}

/* Geometry, EDID and mode properties of the IOMFB node (at registration and after a hot-plug
 * reconfiguration; WindowServer re-reads them when it gets the hot-plug callout). */
void publish_mode_properties(DisplayState &d, IOService *mfb) noexcept {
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
    if (d.has_edid) {
        kpi_IORegistryEntry_setPropU64(mfb, "DisplayNativeWidth", d.edid_mode.width, 32u);
        kpi_IORegistryEntry_setPropU64(mfb, "DisplayNativeHeight", d.edid_mode.height, 32u);
        kpi_IORegistryEntry_setPropU64(mfb, "DisplayRefreshMHz", d.edid_mode.refresh_mhz, 32u);
        const uint32_t edid_bytes = (d.edid_len >= 256u) ? 256u : 128u;
        if (OSData *edid_data = kpi_OSData_withBytes(d.edid_raw, edid_bytes)) {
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

bool set_display_blank(const DisplayState &d, bool blank) noexcept {
    if (dual_displays_published()) return mbox::blank_screen_on_display(d.firmware_index, blank);
    return mbox::blank_screen(blank);
}

/* =========================================================================
 * Framebuffer user client virtual methods
 * ========================================================================= */
void mfb_uc_dtor_d1(void *self) noexcept {
    auto *st = uc_state(self);
    auto &d = st->display ? *st->display : g_primary;
    notify_forget(self);
    if (IOLock *lk = st->lock) {
        kpi_IOLockLock(lk);
        st->closed = true;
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
        st->swaps.cancel_all();
        /* A client that powered the display off and then exited (or crashed) must not leave
         * HDMI blanked for everyone else. */
        if (!st->powered) {
            st->powered = true;
            (void)set_display_blank(d, false);
        }
        kpi_IOLockUnlock(st->lock);
    }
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
    if (visible && d.hvs_cursor_ready) {
        const auto change = d.pointer.refresh(update, image);
        if (change != cursor::Snapshot::unchanged)
            commit_planes_locked(d, change == cursor::Snapshot::bitmap);
    } else if (visible && d.cursor_soft) {
        /* headless: only a mirror shows it, from bank 0 */
        if (d.pointer.refresh(update, image) == cursor::Snapshot::bitmap)
            d.pointer.upload(d.cursor_memory.as<volatile uint32_t>());
        d.cursor_storage.current = 0;
    } else if (d.pointer.rect.width) {
        d.pointer.rect = {};
        if (d.hvs_cursor_ready) commit_planes_locked(d);
    }
    kpi_IOLockUnlock(d.fb_lock);
    if (map) kpi_OSObject_release(reinterpret_cast<const OSObject *>(map));
    if (surface) kpi_OSObject_release(reinterpret_cast<const OSObject *>(surface));
}

static uint64_t g_desktop_swap; // ScanoutView::swap: tells a mirror which surface WindowServer has finished

IOReturn handle_swap_submit(MfbUcState *st, const uint32_t *in, uint32_t in_size) noexcept {
    auto &d = *st->display;
    if (!in || in_size < 0x108u) return kIOReturnBadArgument;
    const bool routed = dual_swaps_active();
    if (routed && in_size != 0x6e0u) return kIOReturnUnsupported;
    // 26B131 SwapBegin stores the returned ticket at +0x98. Older clients
    // are serialized by the connection, with no verified ticket contract.
    const uint32_t ticket = in_size == 0x6e0u ? in[0x98u / 4u] : st->swaps.issued;
    if (!st->swaps.claim(ticket)) return kIOReturnNotReady;
    if (st->display->secondary && !routed) return kIOReturnNotReady;
    if (routed && __atomic_load_n(&g_dual_task, __ATOMIC_ACQUIRE) != st->owner) {
        return kIOReturnUnsupported;
    }

    // 26B131 uses a per-layer update mask. Cursor-only submissions must
    // neither acquire a desktop buffer nor wait for a primary GPU job.
    if (in_size == 0x6e0u) {
        const uint32_t updates    = in[0x14cu / 4u];
        const uint32_t disabled   = in[0x150u / 4u];
        const uint32_t sids[4]    = {in[0x9cu / 4u], in[0xa0u / 4u], in[0xa4u / 4u], in[0xa8u / 4u]};
        if (routed) {
            for (uint32_t layer = 2u; layer < 4u; ++layer) {
                if ((updates & ~disabled & (1u << layer)) && sids[layer]) return kIOReturnUnsupported;
            }
            if ((updates & 1u) != 0u && (disabled & 1u) == 0u && sids[0] != 0u && st->powered) {
                const IOReturn ret = present_display_swap(st, sids[0]);
                if (ret != kIOReturnSuccess) return ret;
            }
        }
        if ((updates & ~disabled & 1u) && sids[0] && !d.secondary) {
            const uint64_t count = (__atomic_load_n(&g_desktop_swap, __ATOMIC_RELAXED) >> 32) + 1u;
            __atomic_store_n(&g_desktop_swap, count << 32 | sids[0], __ATOMIC_RELEASE);
        }
        if (updates & cursor::mask) submit_cursor(*st, cursor::Update::read(in));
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
            ret = handle_swap_submit(st, static_cast<const uint32_t *>(args->structureInput),
                                     args->structureInputSize);
            if (ret == kIOReturnSuccess) {
                st->swaps.complete();
            }
            break;
        }
        case 6u: {  /* SwapWait / Poll */
            if (!args->scalarInput || args->scalarInputCount < 2u)
                ret = kIOReturnBadArgument;
            else
                ret = st->swaps.ready(args->scalarInput[0], args->scalarInput[1])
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
                if (!dual_displays_published()) {
                    st->powered = on;
                    (void)mbox::blank_screen(!on);
                    ret = kIOReturnSuccess;
                } else if (on == st->powered || set_display_blank(d, !on)) {
                    st->powered = on;
                    ret = kIOReturnSuccess;
                } else {
                    ret = kIOReturnIOError;
                }
            }
            break;
        }
        case 17u: {  /* SetGammaTable (0xc0c bytes) */
            if (!args->structureInput || args->structureInputSize < kGammaTableSize) {
                ret = kIOReturnBadArgument;
            } else {
                if (!d.gamma_table) {
                    d.gamma_table = static_cast<uint8_t *>(kpi_IOMallocData(kGammaTableSize));
                }
                if (d.gamma_table) {
                    mem_copy(d.gamma_table, args->structureInput, kGammaTableSize);
                    d.gamma_valid = true;
                }
                ret = kIOReturnSuccess;
            }
            break;
        }
        case 27u: {  /* GetGammaTable (0xc0c bytes) */
            if (!args->structureOutput || args->structureOutputSize < kGammaTableSize) {
                ret = kIOReturnBadArgument;
            } else {
                if (d.gamma_table && d.gamma_valid) {
                    mem_copy(args->structureOutput, d.gamma_table, kGammaTableSize);
                } else {
                    mem_zero(args->structureOutput, kGammaTableSize);
                }
                args->structureOutputSize = kGammaTableSize;
                ret = kIOReturnSuccess;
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
        case 51u: {  /* SetColorRemapMode */
            if (!args->scalarInput || args->scalarInputCount < 1u) {
                ret = kIOReturnBadArgument;
            } else {
                d.color_remap_mode = static_cast<uint32_t>(args->scalarInput[0]);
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
                uint64_t ticks = 0ULL;
                asm volatile("mrs %0, cntpct_el0" : "=r"(ticks));
                args->scalarOutput[0] = ticks;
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
                if (selector == 92u) st->swaps.cancel_all();
                args->scalarOutput[0] = st->swaps.accepted;
                args->scalarOutputCount = 1u;
                ret = kIOReturnSuccess;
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
        case 55u:  /* SetMatrix */
        case 66u:  /* SPLCSetBrightness */
        case 68u:  /* SetParameter */
        case 69u:  /* SwapSetColorMatrix */
        case 73u:  /* SetTagMask */
        case 84u:  /* SetContrast */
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
                args->scalarOutput[0] = (selector == 57u) ? static_cast<uint64_t>(d.color_remap_mode) : 0ULL;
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

bool create_mobile_framebuffer(DisplayState &d, IOService *prov) noexcept {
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

    kpi_IORegistryEntry_setName(mfb, d.secondary ? "PectinMobileFramebufferSecondary" : "PectinMobileFramebuffer", nullptr);
    kpi_IORegistryEntry_setPropStr(mfb, "IOName", d.secondary ? "display1" : "display0");
    kpi_IORegistryEntry_setPropStr(mfb, "IOClass", "PectinMobileFramebuffer");
    kpi_IORegistryEntry_setPropStr(mfb, "IOUserClientClass", kFramebufferClientName);
    const char *uuid = d.secondary ? "52415659-4E50-4935-4449-53504C415931"
                                   : "52415659-4E50-4935-4449-53504C415930";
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
    // 26B131 QuartzCore reads CursorPlane as a layer index on virtual
    // displays. Reserve one plane for it without splitting desktop content.
    kpi_IORegistryEntry_setPropU64(mfb, "CursorPlane", cursor::layer, 32u);
    if (auto *layers = kpi_OSDictionary_withCapacity(2u)) {
        dict_set_u32(layers, "FullFrameRequired", 0u);
        dict_set_u32(layers, "MaxNumLayers", 2u);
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
    klog("[pectin:display] HDMI%u framebuffer %ux%u modes=%u stride=%u display-id=%u pa=0x%llx\n",
         d.port, d.fb.width, d.fb.height, d.mode_count, d.fb.stride, d.mfb_display_id,
         static_cast<unsigned long long>(d.fb.phys_addr));
    return true;
}

void register_mobile_framebuffer(IOService *prov) noexcept {
    if (g_primary.mfb_instance || !prov || !g_primary.fb_md) return;
    const int krc = kpi_OSKextLoadKextWithIdentifier("com.apple.iokit.IOMobileGraphicsFamily");
    const bool has_mfb = (krc == 0) &&
                         (*reinterpret_cast<const volatile uint64_t *>(&kpi_gMetaClass_IOMobileFramebufferLegacy) != 0ULL);
    klog("[pectin:display] OSKextLoadKextWithIdentifier(IOMobileGraphicsFamily) rc=0x%x has_mfbl=%u\n",
         krc, has_mfb ? 1u : 0u);
    if (!has_mfb) return;

    g_primary.fb_lock = kpi_IOLockAlloc();
    g_primary.fb_map = kpi_IOMemoryDescriptor_map(g_primary.fb_md, 0u);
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
    if (create_mobile_framebuffer(g_primary, prov)) {
        kpi_IOService_registerService(static_cast<IOService *>(g_primary.mfb_instance), 0u);
    }
}

}  // namespace

void start_hotplug_monitor(uint32_t mode_arg, bool edid_from_ddc, uint32_t ddc_port, bool firmware_port_known) noexcept;

namespace {

constexpr uint32_t kHvsListAddressMask = 0xfffu;
constexpr uint32_t kHvsAxisMask = 0x1fffu;

struct HvsChannelSnapshot {
    uint32_t ctrl, head, status, list;

    bool enabled() const noexcept { return (ctrl & (1u << 31)) != 0u; }
    bool running() const noexcept { return enabled() && ((status >> 13) & 3u) >= 2u; }
};

HvsChannelSnapshot c0_channel_snapshot(uint32_t channel) noexcept {
    const uint32_t regs = channel * 0x20u;
    return {g_hvs.rd32(0x30u + regs), g_hvs.rd32(0x3cu + regs) & kHvsListAddressMask,
            g_hvs.rd32(0x44u + regs), g_hvs.rd32(0x48u + regs) & kHvsListAddressMask};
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

void capture_boot_hdmi_scanouts(uint32_t primary_port) noexcept {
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
    mem_copy(g_boot_scanouts, scanouts, sizeof(g_boot_scanouts));
    __atomic_store_n(&g_boot_scanouts_valid, true, __ATOMIC_RELEASE);
}

} // namespace

bool boot_hdmi_scanout(uint32_t port, BootHdmiScanout &out) noexcept {
    if (port >= 2u || !__atomic_load_n(&g_boot_scanouts_valid, __ATOMIC_ACQUIRE)) return false;
    out = g_boot_scanouts[port];
    return true;
}

[[gnu::cold, clang::minsize]] static void log_hdmi_topology() noexcept {
    uint32_t enabled = 0u;
    if (!kpi_PE_parse_boot_argn("pi5_hdmi_probe", &enabled, sizeof(enabled)) || enabled != 1u) return;

    for (uint32_t port = 0; port < 2u; ++port) {
        uint8_t raw[256];
        uint32_t status = 0u;
        uint32_t len = 0u;
        mbox::EdidMode mode;
        const auto probe = mbox::probe_ddc(port, raw, &status);
        if (probe == mbox::DdcProbe::kEdid && mbox::read_ddc_edid_on_port(port, raw, &len) &&
            mbox::parse_edid_full(raw, len, mode)) {
            klog("[pectin:hdmi-probe] HDMI%u EDID: %s 0x%04x '%s' %ux%u @ %u mHz (%u bytes)\n",
                 port, mode.manufacturer, mode.product_id, mode.monitor_name,
                 mode.width, mode.height, mode.refresh_mhz, len);
        } else {
            klog("[pectin:hdmi-probe] HDMI%u: full EDID unavailable (probe=%u DDC status=0x%x)\n",
                 port, static_cast<uint32_t>(probe), status);
        }
    }

    uint32_t count = 0u;
    if (mbox::query_display_count(count)) {
        klog("[pectin:hdmi-probe] firmware display count=%u\n", count);
        for (uint32_t index = 0; index < count && index < 2u; ++index) {
            uint32_t id = 0u;
            if (mbox::get_display_id(index, id)) {
                klog("[pectin:hdmi-probe] firmware display %u ID=%u\n", index, id);
            } else {
                klog("[pectin:hdmi-probe] firmware display %u ID unavailable\n", index);
            }
            mbox::DisplaySettings settings{};
            if (mbox::get_display_settings(index, settings)) {
                klog("[pectin:hdmi-probe] firmware display %u: %ux%u virtual=%ux%u pitch=%u depth=%u\n",
                     index, settings.width, settings.height, settings.virtual_width,
                     settings.virtual_height, settings.pitch, settings.depth);
            } else {
                klog("[pectin:hdmi-probe] firmware display %u settings unavailable\n", index);
            }
        }
    } else {
        klog("[pectin:hdmi-probe] firmware display count unavailable\n");
    }

    if (!g_hvs.valid() && !g_hvs.map(kHvs6PhysBase, kHvs6MmioSize)) return;
    const uint32_t version = g_hvs.rd32(0u) & 0xffu;
    if (version != 0x53u) {
        klog("[pectin:hdmi-probe] HVS revision=0x%x, C0 channel probe unavailable\n", version);
        return;
    }
    for (uint32_t channel = 0; channel < 3u; ++channel) {
        if (g_secondary.fb_dram && channel == g_secondary.port) continue;
        const auto snapshot = c0_channel_snapshot(channel);
        const uint32_t width = snapshot.enabled() ? ((snapshot.ctrl >> 16) & kHvsAxisMask) + 1u : 0u;
        const uint32_t height = snapshot.enabled() ? (snapshot.ctrl & kHvsAxisMask) + 1u : 0u;
        klog("[pectin:hdmi-probe] HVS C0 ch%u: ctrl=0x%08x status=0x%08x %ux%u head=0x%x list=0x%x\n",
             channel, snapshot.ctrl, snapshot.status, width, height, snapshot.head, snapshot.list);
        if (!snapshot.enabled()) continue;

        HvsPlane plane{};
        uint32_t ctl0 = 0u;
        if (!read_c0_linear_plane(channel, snapshot.list, plane, ctl0)) {
            klog("[pectin:hdmi-probe] HVS C0 ch%u: first plane layout unavailable (ctl0=0x%08x)\n", channel, ctl0);
            continue;
        }
        klog("[pectin:hdmi-probe] HVS C0 ch%u first plane: addr=0x%llx %ux%u pitch=%u ctl0=0x%08x\n",
             channel, static_cast<unsigned long long>(plane.address), plane.width, plane.height, plane.pitch, ctl0);
    }
}

bool register_display() noexcept {
    if (g_boot_fb) return true;

    IOService *resources = kpi_IOService_getResourceService();
    g_display_count = mbox::get_num_displays();
    log_hdmi_topology();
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
        mbox::parse_edid_full(g_primary.edid_raw, g_primary.edid_len, g_primary.edid_mode)) {
        g_primary.has_edid = true;
        edid_src = (ddc_port == 0u) ? "ddc0" : "ddc1";
    } else if (mbox::get_edid_block(0u, g_primary.edid_raw) &&
               mbox::parse_edid_full(g_primary.edid_raw, 128u, g_primary.edid_mode)) {
        g_primary.edid_len = 128u;
        g_primary.has_edid = true;
        edid_src = "mbox";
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
    /* With no monitor the stage-1 console is a small placeholder: try a desktop-sized one first,
     * which a mirror (the AMD card) can show. */
    const bool headless_small = !g_primary.has_edid && !has_boot_res && stage1_valid &&
                                (vid.v_width < req_w || vid.v_height < req_h);
    const bool stage1_matches =
        stage1_valid && !headless_small &&
        ((vid.v_width == req_w && vid.v_height == req_h) || g_display_count >= 2u || hdmi_kms::is_supported());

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
        vid.v_display  = 1ul; /* kPEGraphicsMode */
        vid.v_length   = static_cast<unsigned long>(fbi.size);
        // XNU initialize_screen uses bit 0 to identify a physical address after VM startup.
        auto console = vid;
        console.v_baseAddr |= 1ul;
        kpi_IOPlatformExpert_setConsoleInfo(platform, &console, kPEGraphicsMode);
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

    void *mod = kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    if (!g_prov_meta.init("PectinPi5Display", &kpi_gMetaClass_IOService, kProvInstanceSize, alloc_null)) {
        if (mod) kpi_OSMetaClass_postModLoad(mod);
        klog("[pectin:display] failed to init PectinPi5Display OSMetaClass\n");
        return false;
    }
    if (mod) kpi_OSMetaClass_postModLoad(mod);

    g_prov_vptr = clone_vtable(kpi_vtable_IOService, kpi::kVtableSlotsIOService);
    g_prov_instance = kpi_IOMallocData(kProvInstanceSize);
    if (!g_prov_vptr || !g_prov_instance) return false;

    mem_zero(g_prov_instance, kProvInstanceSize);
    set_vslot(g_prov_vptr, kpi::kSlotDtorD1, dtor_noop);
    set_vslot(g_prov_vptr, kpi::kSlotDtorD0, dtor_noop);
    set_vslot(g_prov_vptr, kpi::kSlotGetMetaClass, prov_getMetaClass);

    auto *prov = static_cast<IOService *>(g_prov_instance);
    kpi_IOService_ctor(prov, g_prov_meta.as_meta());
    install_vptr(prov, g_prov_vptr);
    kpi_OSMetaClass_instanceConstructed(g_prov_meta.as_meta());

    if (!kpi_IOService_init(prov, nullptr)) return false;
    kpi_IORegistryEntry_setName(prov, "PectinPi5Display", nullptr);
    kpi_IORegistryEntry_setPropStr(prov, "IOClass", "PectinPi5Display");
    kpi_IORegistryEntry_setPropStr(prov, "device_type", "display");
    kpi_IORegistryEntry_setPropU64(prov, "AAPL,boot-display", 1ULL, 32u);
    kpi_IORegistryEntry_setPropU64(prov, "width", vid.v_width, 32u);
    kpi_IORegistryEntry_setPropU64(prov, "height", vid.v_height, 32u);
    kpi_IORegistryEntry_setPropU64(prov, "stride", vid.v_rowBytes, 32u);

    if (!resources || !kpi_IOService_attach(prov, resources)) return false;
    kpi_IOService_start(prov, resources);
    kpi_IOService_registerService(prov, 0u);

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
        d.fixed_timing = true;
        d.fb = secondary.fb;
        d.fb_frame_bytes = d.fb.size;
        d.has_edid = mbox::read_ddc_edid_on_port(d.port, d.edid_raw, &d.edid_len) &&
                     mbox::parse_edid_full(d.edid_raw, d.edid_len, d.edid_mode);
        g_secondary_prepared = d.has_edid;
    } else if (hdmi_kms::is_supported()) {
        uint32_t dual_en = 0u;
        if (kpi_PE_parse_boot_argn("pectin_dual_hdmi", &dual_en, sizeof(dual_en)) && dual_en == 1u) {
            auto &d = g_secondary;
            const uint32_t sec_port = ddc_port ^ 1u;
            d.port = sec_port;
            d.firmware_index = 1u;
            d.secondary = true;
            d.fixed_timing = false;
            d.fb_dram = true;
            if (mbox::read_ddc_edid_on_port(sec_port, d.edid_raw, &d.edid_len) &&
                mbox::parse_edid_full(d.edid_raw, d.edid_len, d.edid_mode) &&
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
                    g_secondary.fb_pixels = reinterpret_cast<uint8_t *>(g_kms_fb1.uncached_va);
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
        /* No monitor and no firmware framebuffer: the desktop would be the bootloader's small
         * console. Give it a 1920x1080 one in DRAM instead, which a mirror (the AMD card) can show. */
        constexpr uint32_t kHeadlessW = 1920u, kHeadlessH = 1080u, kHeadlessStride = kHeadlessW * 4u;
        if (!g_primary.has_edid && !g_primary.fb_is_firmware && g_kms_fb0.valid() &&
            g_kms_fb0.size_bytes >= kHeadlessStride * kHeadlessH &&
            (g_primary.fb.width < kHeadlessW || g_primary.fb.height < kHeadlessH)) {
            klog("[pectin:display] headless: %ux%u console replaced by a %ux%u DRAM framebuffer at pa=0x%llx\n",
                 g_primary.fb.width, g_primary.fb.height, kHeadlessW, kHeadlessH,
                 static_cast<unsigned long long>(g_kms_fb0.phys));
            if (g_primary.fb_md) kpi_OSObject_release(reinterpret_cast<const OSObject *>(g_primary.fb_md));
            g_primary.fb = {g_kms_fb0.phys, kHeadlessW, kHeadlessH, kHeadlessStride,
                            static_cast<uint32_t>(g_kms_fb0.size_bytes)};
            g_primary.fb_md = reinterpret_cast<IOMemoryDescriptor *>(g_kms_fb0.desc);
            kpi_OSObject_retain(reinterpret_cast<const OSObject *>(g_primary.fb_md));
            g_primary.fb_frame_bytes = kHeadlessStride * kHeadlessH;
            g_primary.fb_double_buffered = false;
            g_primary.fb_back_idx = 0u;
            g_primary.fb_dram = true;
            g_primary.kms_active = false;
            mem_zero(reinterpret_cast<void *>(g_kms_fb0.uncached_va), g_primary.fb_frame_bytes);
        }
    }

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
            (force_dual_kms || target.width != g_primary.fb.width || target.height != g_primary.fb.height || hz_diff >= 500u) &&
            (target.pclk_hz <= 340000000u || g_primary.edid_mode.scdc_supported);
        if (need_boot_kms) {
            if (!g_primary.fb_lock) g_primary.fb_lock = kpi_IOLockAlloc();
            const auto change = stage1_matches ? ModeChange::AdoptStage1 : ModeChange::Boot;
            if (kms_apply_mode(g_primary, target, change)) {
                if (g_boot_scanouts_valid && g_primary.port < 2u) {
                    g_boot_scanouts[g_primary.port].fb = g_primary.fb;
                }
                mem_zero(&vid, sizeof(vid));
                vid.v_baseAddr = reinterpret_cast<uintptr_t>(g_primary.fb_pixels);
                vid.v_rowBytes = static_cast<unsigned long>(g_primary.fb.stride);
                vid.v_width    = static_cast<unsigned long>(g_primary.fb.width);
                vid.v_height   = static_cast<unsigned long>(g_primary.fb.height);
                vid.v_depth    = 32ul;
                vid.v_display  = 1ul;
                vid.v_length   = g_primary.fb_frame_bytes;
                kpi_IOPlatformExpert_setConsoleInfo(platform, &vid, kPEGraphicsMode);
                klog("[pectin:disp] Native KMS boot mode active (HDMI%u): %ux%u@%u.%03uHz pa=0x%llx stride=%u\n",
                     g_primary.port, g_primary.fb.width, g_primary.fb.height,
                     g_primary.active_refresh_mhz / 1000u, g_primary.active_refresh_mhz % 1000u,
                     static_cast<unsigned long long>(g_primary.fb.phys_addr), g_primary.fb.stride);
            }
        }
    }
    if (g_secondary_prepared && hdmi_kms::is_supported() && g_secondary.has_edid &&
        g_secondary.edid_mode.timing_count > 0u) {
        const auto &pref = g_secondary.edid_mode.timings[0];
        const uint32_t hz_diff = (pref.refresh_mhz > 60000u) ? (pref.refresh_mhz - 60000u)
                                                             : (60000u - pref.refresh_mhz);
        const bool need_sec_kms = (pref.flags & mbox::kEdidFlagHasDtd) &&
            pref.pclk_hz >= 25000000u && pref.pclk_hz <= 600000000u &&
            (pref.pclk_hz <= 340000000u || g_secondary.edid_mode.scdc_supported) &&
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
    /* Share the boot EDID before the hot-plug thread starts owning the DDC bus. */
    if (g_primary.fb_is_firmware && g_primary.has_edid && edid_src[0] == 'd' &&
        g_hvs.valid() && hdmi_audio::enabled()) {
        hdmi_audio::capture_boot_sink(ddc_port, g_primary.edid_raw, g_primary.edid_len, g_hvs.rd32(0) & 0xff,
                                      g_primary.edid_mode.monitor_name);
    }
    /* From here on the display follows the monitor (HDMI hot-plug). */
    if (g_primary.mfb_instance) {
        start_hotplug_monitor(hotplug_mode, g_primary.has_edid && edid_src[0] == 'd', ddc_port, firmware_port_known);
    }
    return g_primary.mfb_instance != nullptr || g_boot_fb != nullptr;
}

const FramebufferDesc &active_fb() noexcept { return g_primary.fb; }

uint32_t fb_generation() noexcept { return g_primary.fb_generation; }

uint32_t fb_snapshot(FramebufferDesc &out) noexcept {
    if (g_primary.fb_lock) kpi_IOLockLock(g_primary.fb_lock);
    out = g_primary.fb;
    const uint32_t gen = g_primary.fb_phys_gen;
    if (g_primary.fb_lock) kpi_IOLockUnlock(g_primary.fb_lock);
    return gen;
}

bool fb_is_dram() noexcept {
    return __atomic_load_n(&g_primary.fb_dram, __ATOMIC_ACQUIRE);
}

IOMemoryDescriptor *retain_fb_memory() noexcept {
    if (g_primary.fb_lock) kpi_IOLockLock(g_primary.fb_lock);
    IOMemoryDescriptor *md = g_primary.fb_md;
    if (md) kpi_OSObject_retain(reinterpret_cast<const OSObject *>(md));
    if (g_primary.fb_lock) kpi_IOLockUnlock(g_primary.fb_lock);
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
    d.scan_layout = layout;
    const uint64_t pa = scan_phys(d, idx);
    d.hvs_primary[5] = (d.hvs_primary[5] & ~0xffu) | static_cast<uint32_t>((pa >> 32) & 0xffu); /* PTR0 upper addr */
    d.hvs_primary[6] = static_cast<uint32_t>(pa & 0xffffffffu);                                 /* PTR1 */
    asm volatile("dsb sy" ::: "memory");
    commit_planes_locked(d); /* new list: primary plane (this buffer) + cursor plane, armed in LPTRS */
    d.scan_front = idx;
    d.scan_address = pa;
    d.scan_stats.settle();
    d.scan_arm_frcnt = hvs_frame_count(d);
    d.scan_pending = true;
}

bool scanout_setup(DisplayState &d) noexcept {
    if (d.scan_broken) return false;
    if (d.scan1.valid()) return true;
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
    platform::UncachedDmaRegion r{};
    if (bytes == 0u || bytes > fb.size || !r.alloc(bytes, 65536u)) {
        d.scan_broken = true;
        klog("[pectin:scanout] second scanout buffer (%lu bytes) could not be allocated: single buffer\n",
             static_cast<unsigned long>(bytes));
        return false;
    }
    /* start with what is on screen, so the first flip never shows an empty frame (the V3D wrote
     * buffer 0 behind the CPU cache: drop any stale lines of the cached mapping first) */
    cpu_cache_clean_inv(fb_pixels, bytes);
    mem_copy(reinterpret_cast<void *>(r.uncached_va), fb_pixels, bytes);
    asm volatile("dsb sy" ::: "memory");
    kpi_IOLockLock(d.fb_lock);
    if (gen != d.fb_phys_gen) {
        kpi_IOLockUnlock(d.fb_lock);
        r.release();
        return false;   /* the framebuffer changed: set up again on the next acquire */
    }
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
    if (d.scan_broken) { kpi_IOLockUnlock(d.fb_lock); return ScanoutResult::kUnavailable; }
    if (d.scan_owner != 0u && d.scan_owner != owner) { kpi_IOLockUnlock(d.fb_lock); return ScanoutResult::kBusy; }
    d.scan_owner = owner;
    const uint64_t start = now_usec();
    bool waited = false;
    while (!scanout_latched_locked(d)) {
        if (now_usec() - start >= timeout_us) {
            if (dual_displays_published()) {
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
                mem_copy(d.fb_pixels, reinterpret_cast<const void *>(d.scan1.uncached_va),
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
        kpi_IOLockUnlock(d.fb_lock);
        kpi_IOSleep(1u);
        kpi_IOLockLock(d.fb_lock);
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
    kpi_IOLockLock(d.fb_lock);
    if (d.scan_broken) { kpi_IOLockUnlock(d.fb_lock); return ScanoutResult::kUnavailable; }
    if (d.scan_owner != owner) { kpi_IOLockUnlock(d.fb_lock); return ScanoutResult::kBusy; }
    /* only the buffer handed out by scanout_acquire may be flipped to */
    if (index == d.scan_front || !scanout_latched_locked(d)) {
        kpi_IOLockUnlock(d.fb_lock);
        return ScanoutResult::kBadState;
    }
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
        /* the flipping client is gone: put its last frame into buffer 0 and scan that out again,
         * so every other writer of the firmware framebuffer is visible */
        if (d.scan_layout.width && !d.scan_broken) {
            // A compact source cannot be exposed as the firmware's native raster.
            mem_zero(d.fb_pixels, d.fb_frame_bytes);
            cpu_cache_clean_inv(d.fb_pixels, d.fb_frame_bytes);
            scanout_arm_locked(d, 0u);
        } else if (d.scan_front != 0u && !d.scan_broken && d.scan1.valid()) {
            mem_copy(d.fb_pixels, reinterpret_cast<const void *>(d.scan1.uncached_va),
                     static_cast<size_t>(d.fb.stride) * d.fb.height);
            cpu_cache_clean_inv(d.fb_pixels, static_cast<size_t>(d.fb.stride) * d.fb.height);
            scanout_arm_locked(d, 0u);
        }
        d.scan_owner = 0u;
    }
    kpi_IOLockUnlock(d.fb_lock);
}

ScanoutStats primary_scanout_stats() noexcept {
    auto &d = g_primary;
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

bool scanout_view(ScanoutView &out) noexcept {
    DisplayState &d = g_primary;
    if (!d.fb.phys_addr) return false;
    __atomic_store_n(&g_mirror_seen_us, now_usec(), __ATOMIC_RELEASE);
    if (d.fb_lock) kpi_IOLockLock(d.fb_lock);
    out.phys = d.scan_address && !d.scan_broken ? d.scan_address : d.fb.phys_addr;
    const Raster r = d.scan_layout.width ? d.scan_layout : Raster{d.fb.width, d.fb.height, d.fb.stride};
    out.width = r.width;
    out.height = r.height;
    out.pitch = r.pitch;
    out.flip = d.scan_arm_frcnt;
    const auto &c = d.pointer.rect;
    out.cursor = (d.hvs_cursor_ready || d.cursor_soft) && d.cursor_memory.valid() && c.width > 0 && c.height > 0
                     ? d.cursor_memory.phys + d.cursor_storage.current * cursor::bank_bytes : 0u;
    out.cursor_x = c.x, out.cursor_y = c.y;
    out.cursor_w = uint32_t(c.width), out.cursor_h = uint32_t(c.height);
    out.cursor_pitch = cursor::row_bytes(uint32_t(c.width));
    out.swap = __atomic_load_n(&g_desktop_swap, __ATOMIC_ACQUIRE);
    if (d.fb_lock) kpi_IOLockUnlock(d.fb_lock);
    return true;
}

IOMemoryDescriptor *retain_scanout_memory(uint32_t index) noexcept {
    if (index == 0u) return retain_fb_memory();
    if (index != 1u || !g_primary.scan1.valid()) return nullptr;
    auto *md = reinterpret_cast<IOMemoryDescriptor *>(g_primary.scan1.desc);
    kpi_OSObject_retain(reinterpret_cast<const OSObject *>(md));
    return md;
}

namespace {

bool prepare_dual_scanout(DisplayState &d) noexcept {
    if (!d.present_lock) d.present_lock = kpi_IOLockAlloc();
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
    if (good && current && owner && scanout_flip_for_display(d, owner, d.direct_index, nullptr) == ScanoutResult::kOk) {
        d.direct_shown = d.direct_sid;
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

IOReturn present_display_swap(MfbUcState *st, uint32_t sid) noexcept {
    auto &d = *st->display;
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
        __atomic_load_n(&g_dual_task, __ATOMIC_ACQUIRE) != st->owner) {
        kpi_IOLockUnlock(d.present_lock);
        return ret;
    }

    // A copy may be needed even before the first direct flip. Preserve
    // prepared and already shown images. Other surfaces can be rejected
    // before waiting for a buffer if they lack a required conversion.
    // A real copy still resolves its input again under both GPU locks.
    if (!d.direct_state && d.direct_shown != sid && d.fb_lock) {
        const auto start = now_usec();
        kpi_IOLockLock(d.fb_lock);
        const bool active = d.scan_owner == owner && !d.scan_broken && d.scan1.valid();
        kpi_IOLockUnlock(d.fb_lock);
        CopyTiming waits{};
        if (active && v3d::missing_conversion(sid, st->owner, owner, waits)) {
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
        const auto blit = v3d::present_iosurface_on_scanout(sid, st->owner, owner, d.port, back.index,
                                                          back.phys, capacity, output, layout, waits);
        const bool rejected = blit != CopyResult::Done && blit != CopyResult::Fault;
        if (rejected) d.conversions.stats.rejection.record(blit, locked - begin, acquired - acquiring,
                                                         waits, now_usec() - copying);
        d.conversions.copy_attempt(rejected);
        if (blit == CopyResult::Done) {
            const ScanoutResult flip = scanout_flip_for_display(d, owner, back.index, nullptr, layout);
            if (flip == ScanoutResult::kOk) {
                ret = kIOReturnSuccess;
                d.direct_shown = 0u;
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

} // namespace

namespace {

bool secondary_cursor_slots_free() noexcept {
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

bool publish_secondary_display_node() noexcept {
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
        kpi_IORegistryEntry_setName(entry, "disp-hdmi-secondary", kpi_gIODTPlane);
        published = kpi_IORegistryEntry_attachToParent(entry, parent, kpi_gIODTPlane);
    }
    if (entry) kpi_OSObject_release(reinterpret_cast<const OSObject *>(entry));
    if (data) kpi_OSObject_release(reinterpret_cast<const OSObject *>(data));
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(parent));
    if (published) klog("[pectin:dual-hdmi] second display counted at /arm-io/disp-hdmi-secondary\n");
    return published;
}

void register_dual_boot_display() noexcept {
    uint32_t enabled = 0u;
    if (!kpi_PE_parse_boot_argn("pectin_dual_hdmi", &enabled, sizeof(enabled)) || enabled != 1u ||
        !g_dual_lock || !g_secondary_prepared || !g_primary.mfb_instance || !v3d::is_online()) return;

    BootHdmiScanout primary;
    const bool scanouts_ok =
        (boot_hdmi_scanout(g_primary.port, primary) && primary.fb.phys_addr == g_primary.fb.phys_addr) ||
        (g_primary.fb_dram && g_secondary.fb_dram);
    if (!scanouts_ok || !secondary_cursor_slots_free()) return;
    const bool pri_ready = g_primary.has_edid ? prepare_dual_scanout(g_primary)
                                              : (g_primary.fb_lock != nullptr &&
                                                 (g_primary.present_lock || (g_primary.present_lock = kpi_IOLockAlloc()) != nullptr));
    const bool sec_ready = g_secondary.has_edid ? prepare_dual_scanout(g_secondary)
                                                : (g_secondary.fb_lock != nullptr && g_secondary.present_lock != nullptr &&
                                                   g_secondary.fb_pixels != nullptr);
    if (!pri_ready || !sec_ready ||
        !create_mobile_framebuffer(g_secondary, static_cast<IOService *>(g_prov_instance))) {
        klog("[pectin:dual-hdmi] independent boot scanout preparation failed\n");
        return;
    }
    if (!publish_secondary_display_node()) {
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
}

} // namespace

IOReturn enable_dual_presentation(task_t task, uintptr_t owner) noexcept {
    if (!task || !owner || !dual_displays_published() || !v3d::is_online()) return kIOReturnUnsupported;
    kpi_IOLockLock(g_dual_lock);
    const uintptr_t current = __atomic_load_n(&g_dual_owner, __ATOMIC_ACQUIRE);
    if (current != 0u && current != owner) {
        kpi_IOLockUnlock(g_dual_lock);
        return kIOReturnBusy;
    }
    __atomic_store_n(&g_dual_task, task, __ATOMIC_RELEASE);
    __atomic_store_n(&g_dual_owner, owner, __ATOMIC_RELEASE);
    klog("[pectin:dual-hdmi] native swap routing active: HDMI%u display-id=%u, HDMI%u display-id=%u\n",
         g_primary.port, g_primary.mfb_display_id, g_secondary.port, g_secondary.mfb_display_id);
    kpi_IOLockUnlock(g_dual_lock);
    return kIOReturnSuccess;
}

/* with one monitor, WindowServer's driver converts a finished frame straight into the back buffer and the
 * swap only flips to it, instead of converting into a buffer of its own that the swap then copies (8 MB, 5.7 ms).
 * kUnavailable / kBusy: the driver uses the copying way for this frame. */
ScanoutResult direct_acquire(task_t task, uintptr_t owner, uint32_t sid, uint32_t width, uint32_t height,
                             uint32_t pitch, ScanoutBuffer &out, bool &lost) noexcept {
    auto &d = g_primary;
    lost = false;
    if (!sid || !owns_dual_presentation(task, owner) || !d.present_lock ||
        __atomic_load_n(&d.digital_out_state, __ATOMIC_ACQUIRE) == 0u ||
        __atomic_load_n(&g_secondary.digital_out_state, __ATOMIC_ACQUIRE) != 0u) return ScanoutResult::kUnavailable;
    kpi_IOLockLock(d.present_lock);
    direct_settle_locked(d);
    ScanoutResult r = ScanoutResult::kUnavailable;
    const bool held = direct_held_locked(d);
    if (held && d.direct_sid != sid) {
        r = ScanoutResult::kBusy;   /* a finished picture still waits for its swap */
    } else if (!d.present_failed && d.fb.width == width && d.fb.height == height && d.fb.stride == pitch) {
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
            d.direct_seq = 0ULL;
            d.direct_time = now_usec();
            lost = d.conversions.acquire();
        }
    }
    kpi_IOLockUnlock(d.present_lock);
    return r;
}

/* The surface has a new picture in a buffer of the driver's: its next swap has to copy that. */
void direct_forget(uint32_t sid) noexcept {
    auto &d = g_primary;
    if (!d.present_lock) return;
    kpi_IOLockLock(d.present_lock);
    if (d.direct_sid == sid) direct_settle_locked(d);
    if (d.direct_shown == sid) d.direct_shown = 0u;
    kpi_IOLockUnlock(d.present_lock);
}

bool direct_finish(task_t task, uintptr_t owner, uint32_t sid, uint32_t index, bool drawn, uint64_t seqno) noexcept {
    auto &d = g_primary;
    if (!owns_dual_presentation(task, owner) || !d.present_lock) return false;
    kpi_IOLockLock(d.present_lock);
    const bool ok = d.direct_state == 1u && d.direct_sid == sid && d.direct_index == index;
    if (!ok || !drawn) d.conversions.failed();
    if (ok) {
        d.direct_state = drawn ? 2u : 0u;
        __atomic_store_n(&d.direct_seq, drawn ? seqno : 0ULL, __ATOMIC_SEQ_CST);
        d.direct_time = now_usec();
    }
    kpi_IOLockUnlock(d.present_lock);
    return ok;
}

/* Called by the GPU queue's thread after each job, with no lock held. */
void direct_job_done(uint64_t seqno, bool ok) noexcept {
    auto &d = g_primary;
    if (!d.present_lock || __atomic_load_n(&d.direct_seq, __ATOMIC_SEQ_CST) != seqno) return;
    kpi_IOLockLock(d.present_lock);
    if (d.direct_state == 3u && d.direct_seq == seqno) direct_show_locked(d, ok);
    kpi_IOLockUnlock(d.present_lock);
}

bool owns_dual_presentation(task_t task, uintptr_t owner) noexcept {
    return owner && task && __atomic_load_n(&g_dual_owner, __ATOMIC_ACQUIRE) == owner &&
           __atomic_load_n(&g_dual_task, __ATOMIC_ACQUIRE) == task;
}

void release_dual_presentation(uintptr_t owner) noexcept {
    if (!owner || !g_dual_lock || __atomic_load_n(&g_dual_owner, __ATOMIC_ACQUIRE) != owner) return;
    kpi_IOLockLock(g_dual_lock);
    if (__atomic_load_n(&g_dual_owner, __ATOMIC_ACQUIRE) == owner) {
        __atomic_store_n(&g_dual_owner, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&g_dual_task, static_cast<task_t>(nullptr), __ATOMIC_RELEASE);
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
 * warm reboot), the firmware brought up no HDMI output, the kext fell back to the 1024x768 RAM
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
bool g_hp_mirror_held = false;    /* no monitor, but kept connected because a mirror shows the desktop */
uint32_t g_hp_mode_list_gen = 0u;
bool g_edid_from_ddc = false;     /* the boot EDID came from the kext's own DDC read */

void hp_log_id(const char *what, uint32_t port, const hotplug::EdidId &id) noexcept {
    const uint16_t mfg = static_cast<uint16_t>((static_cast<uint16_t>(id.b[0]) << 8) | id.b[1]);
    const char m[4] = {static_cast<char>(((mfg >> 10) & 0x1Fu) + '@'), static_cast<char>(((mfg >> 5) & 0x1Fu) + '@'),
                       static_cast<char>((mfg & 0x1Fu) + '@'), 0};
    klog("[pectin:hotplug] %s on DDC%u: %s product 0x%02x%02x serial %02x%02x%02x%02x\n", what, port,
         id.valid ? m : "---", id.b[3], id.b[2], id.b[7], id.b[6], id.b[5], id.b[4]);
}

/* Before the first DDC answer, a firmware-driven monitor can acquire EDID
 * only from its known connector. Otherwise probe the last port first. */
bool hp_probe(hotplug::EdidId &id, uint32_t &port, uint32_t st_out[2]) noexcept {
    const bool first_edid_on_known_port = g_hp_boot_port_known && !g_mon.ddc_seen &&
                                          g_mon.state == hotplug::State::kConnected;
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

void hp_set_connection(uint64_t state) noexcept {
    if (state == 0u) hdmi_audio::invalidate_link();
    __atomic_store_n(&g_primary.digital_out_state, state, __ATOMIC_RELEASE);
    if (g_primary.mfb_instance) {
        kpi_IORegistryEntry_setPropBool(static_cast<IOService *>(g_primary.mfb_instance), "PectinDisplayConnected", state != 0u);
    }
    send_hotplug(g_primary, state);
}

/* Moves the IOMFB onto a new firmware framebuffer. The previous mapping stays valid until the
 * change after this one (a two-buffer setup may still be copying from it). */
bool hp_switch_fb(const mbox::FramebufferInfo &fbi) noexcept {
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
    platform::UncachedDmaRegion free_scan = g_scan1_retired;
    g_scan1_retired = platform::UncachedDmaRegion{};
    bool scan_realloc = false;
    if (g_primary.scan1.valid() && g_primary.scan1.size_bytes < static_cast<size_t>(frame)) {
        /* too small for the new mode: scanout_setup(g_primary) allocates a new one on the next acquire */
        g_scan1_retired = g_primary.scan1;
        g_primary.scan1 = platform::UncachedDmaRegion{};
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
bool hp_bring_up(const mbox::EdidMode &mode, mbox::FramebufferInfo &fbi) noexcept {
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
bool hp_connect(ConnectKind kind, uint32_t port, hotplug::EdidId &out_id) noexcept {
    uint8_t raw[256];
    uint32_t len = 0u;
    static mbox::EdidMode mode;   /* hot-plug thread only; parse_edid_full clears it */
    if (!mbox::read_ddc_edid_on_port(port, raw, &len) || !mbox::parse_edid_full(raw, len, mode)) {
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
    if (!realloc && kind != ConnectKind::kFirstEdid && g_primary.fb_is_firmware && !hvs_output_running()) {
        /* same size, but the firmware stopped its HDMI output while the monitor was away */
        klog("[pectin:hotplug] framebuffer %ux%u is the right size but no HVS6 channel runs: new framebuffer\n",
             g_primary.fb.width, g_primary.fb.height);
        realloc = true;
    }
    if ((kind == ConnectKind::kSwap || (kind == ConnectKind::kFresh && g_hp_mirror_held)) &&
        __atomic_load_n(&g_primary.digital_out_state, __ATOMIC_ACQUIRE) != 0u) {
        /* another monitor replaced this one between two polls: macOS first sees the old one go,
         * as with a real unplug, and stops presenting before the framebuffer may change */
        klog("[pectin:hotplug] monitor replaced: reporting the old one removed first\n");
        hp_set_connection(0u);
        kpi_IOSleep(1000u);
    }
    if (realloc) {
        hdmi_audio::invalidate_link();
        bool kms_ok = false;
        if (hdmi_kms::is_supported() && mode.timing_count > 0u) {
            if (port_switched && !dual_displays_published()) {
                /* Disable the previous HVS6 channel + PV + PHY before re-using dlist slot 0x600
                 * on the new port; otherwise both channels collide on the same display list & UPM! */
                hdmi_kms::disable_port(old_port);
            }
            g_primary.port = port;
            g_primary.edid_mode.is_hdmi = mode.is_hdmi;
            g_primary.edid_mode.scdc_supported = mode.scdc_supported;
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
                if (have_target && (target.pclk_hz <= 340000000u || mode.scdc_supported)) {
                    kms_ok = kms_apply_mode(g_primary, target);
                }
            } else {
                /* Try preferred EDID timing first, then lower valid EDID timings, then 1920x1080 CVT-RB. */
                for (uint32_t i = 0u; i < mode.timing_count && !kms_ok; ++i) {
                    const auto &t = mode.timings[i];
                    if ((t.flags & mbox::kEdidFlagHasDtd) && t.pclk_hz >= 25000000u && t.pclk_hz <= 600000000u &&
                        (t.pclk_hz <= 340000000u || mode.scdc_supported)) {
                        kms_ok = kms_apply_mode(g_primary, t);
                    }
                }
            }
            if (!kms_ok && g_primary.fb_dram) {
                mbox::compute_cvt_rb_timing(1920u, 1080u, 60u, target);
                kms_ok = kms_apply_mode(g_primary, target);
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
        g_primary.edid_mode.is_hdmi = mode.is_hdmi;
        g_primary.edid_mode.scdc_supported = mode.scdc_supported;
        (void)kms_apply_mode(g_primary, g_primary.active_kms_timing);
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
    if (g_primary.fb_is_firmware) hdmi_audio::reconnect_sink(port, raw, len);
    /* a callout only when macOS has something to re-read: the state or the modes changed */
    if (rebuild || !was_connected) hp_set_connection(1u);
    return true;
}

void poll_dual_connector(DisplayState &d, hotplug::Monitor &monitor, uint32_t interval) noexcept {
    uint8_t head[32];
    const bool present = mbox::probe_ddc(d.port, head) == mbox::DdcProbe::kEdid;
    const auto id = present ? hotplug::edid_id_from(head, d.port) : hotplug::EdidId{};
    const auto event = monitor.on_probe(present, id, interval);
    if (event == hotplug::Event::kNone) return;
    auto *service = static_cast<IOService *>(d.mfb_instance);
    if (event == hotplug::Event::kDisconnect && !d.secondary && mirror_active()) {
        /* the AMD card still shows the desktop: macOS must keep drawing */
        klog("[pectin:hotplug] HDMI%u monitor removed, but a mirror shows the desktop: staying connected\n", d.port);
        g_hp_mirror_held = true;
        return;
    }
    if (event == hotplug::Event::kConnect && !d.secondary &&
        __atomic_load_n(&d.digital_out_state, __ATOMIC_ACQUIRE) != 0u) {
        /* the mirror held a monitorless display: macOS sees it go first, as with a real unplug, so
         * it resets the desktop and pointer bounds for the monitor's mode */
        klog("[pectin:hotplug] monitor on HDMI%u replaces the mirror-held display: reporting it removed first\n", d.port);
        g_hp_mirror_held = false;
        hp_set_connection(0u);
        kpi_IOSleep(1000u);
    }
    if (event == hotplug::Event::kDisconnect || event == hotplug::Event::kChanged) {
        __atomic_store_n(&d.digital_out_state, 0u, __ATOMIC_RELEASE);
        kpi_IORegistryEntry_setPropBool(service, "PectinDisplayConnected", false);
        if (!d.secondary) hdmi_audio::invalidate_link();
        send_hotplug(d, 0u);
        if (event == hotplug::Event::kDisconnect) return;
    }

    uint8_t raw[256];
    uint32_t len = 0u;
    mbox::EdidMode mode;
    if (!mbox::read_ddc_edid_on_port(d.port, raw, &len) ||
        !mbox::parse_edid_full(raw, len, mode)) {
        monitor.scanout_failed(id);
        return;
    }

    if (d.fb_dram && hdmi_kms::is_supported()) {
        /* KMS-owned output (works identically on C0 and D0, including standby port first-connect):
         * always re-train PHY/PLL, AVI InfoFrame, and HDMI 2.0 SCDC (>340 MHz) on reconnect so
         * active HDMI->DP adapters and late-plugged 2nd monitors come up cleanly without reboot. */
        bool new_edid = !d.has_edid || len != d.edid_len;
        for (uint32_t i = 0u; !new_edid && i < len; ++i) new_edid = (raw[i] != d.edid_raw[i]);
        const uint32_t old_w = d.fb.width;
        const uint32_t old_h = d.fb.height;
        const bool was_kms = d.kms_active;
        mem_copy(d.edid_raw, raw, len);
        mem_copy(&d.edid_mode, &mode, sizeof(mode));
        d.edid_len = len;
        d.has_edid = true;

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
        if (keep_current && (d.active_kms_timing.pclk_hz <= 340000000u || mode.scdc_supported)) {
            kms_ok = kms_apply_mode(d, d.active_kms_timing);
        }
        if (!kms_ok) {
            for (uint32_t i = 0u; i < mode.timing_count && !kms_ok; ++i) {
                const auto &t = mode.timings[i];
                if ((t.flags & mbox::kEdidFlagHasDtd) && t.pclk_hz >= 25000000u && t.pclk_hz <= 600000000u &&
                    (t.pclk_hz <= 340000000u || mode.scdc_supported)) {
                    kms_ok = kms_apply_mode(d, t);
                }
            }
        }
        if (!kms_ok) {
            mbox::EdidTiming fb_t{};
            mbox::compute_cvt_rb_timing(1920u, 1080u, 60u, fb_t);
            kms_ok = kms_apply_mode(d, fb_t);
        }
        if (!kms_ok) {
            monitor.scanout_failed(id);
            return;
        }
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
            monitor.scanout_failed(id);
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
    if (!d.secondary) hdmi_audio::reconnect_sink(d.port, raw, len);
    monitor.connected(hotplug::edid_id_from(raw, d.port));
    send_hotplug(d, 1u);
}

struct DisplayWatchGuard {
    DisplayWatchGuard() noexcept { if (g_dual_lock) kpi_IOLockLock(g_dual_lock); }
    ~DisplayWatchGuard() { if (g_dual_lock) kpi_IOLockUnlock(g_dual_lock); }
};

void hp_thread(void *) noexcept {
    klog("[pectin:hotplug] monitor watch started: %s, DDC seen=%u, polling every %u ms (%u ms with a display)\n",
         g_mon.state == hotplug::State::kConnected ? "display connected"
         : g_mon.state == hotplug::State::kNoScanout ? "monitor present, no framebuffer yet" : "no display",
         g_mon.ddc_seen ? 1u : 0u, hotplug::Monitor::kPollAbsentMs, hotplug::Monitor::kPollConnectedMs);
    bool last_answer = g_mon.ddc_seen;
    hotplug::Monitor per_port[2];
    bool dual_started = false;
    for (;;) {
        const uint32_t interval = dual_started ? hotplug::Monitor::kPollAbsentMs : g_mon.poll_interval_ms();
        kpi_IOSleep(interval);
        DisplayWatchGuard guard;
        if (dual_displays_published()) {
            if (!dual_started) {
                const bool pri_conn = __atomic_load_n(&g_primary.digital_out_state, __ATOMIC_ACQUIRE) != 0u;
                const bool sec_conn = __atomic_load_n(&g_secondary.digital_out_state, __ATOMIC_ACQUIRE) != 0u;
                per_port[g_primary.port].boot(
                    pri_conn, g_primary.has_edid,
                    g_primary.has_edid ? hotplug::edid_id_from(g_primary.edid_raw, g_primary.port) : hotplug::EdidId{});
                per_port[g_secondary.port].boot(
                    sec_conn, g_secondary.has_edid,
                    g_secondary.has_edid ? hotplug::edid_id_from(g_secondary.edid_raw, g_secondary.port) : hotplug::EdidId{});
                dual_started = true;
            }
            {
                const bool pri_conn = __atomic_load_n(&g_primary.digital_out_state, __ATOMIC_ACQUIRE) != 0u;
                const bool mirror = mirror_active();
                const bool absent = per_port[g_primary.port].state == hotplug::State::kAbsent;
                if (absent && !pri_conn && mirror) {
                    klog("[pectin:hotplug] no monitor on HDMI%u, but a mirror shows the desktop: display connected\n",
                         g_primary.port);
                    g_hp_mirror_held = true;
                    hp_set_connection(1u);
                } else if (absent && pri_conn && g_hp_mirror_held && !mirror) {
                    klog("[pectin:hotplug] mirror stopped and no monitor: display disconnected\n");
                    g_hp_mirror_held = false;
                    hp_set_connection(0u);
                }
            }
            poll_dual_connector(g_primary, per_port[g_primary.port], interval);
            poll_dual_connector(g_secondary, per_port[g_secondary.port], interval);
            continue;
        }
        const bool connected_now = __atomic_load_n(&g_primary.digital_out_state, __ATOMIC_ACQUIRE) != 0u;
        if (g_mon.state == hotplug::State::kAbsent) {
            const bool mirror = mirror_active();
            if (!connected_now && mirror) {
                klog("[pectin:hotplug] no monitor, but a mirror shows the desktop: display connected\n");
                g_hp_mirror_held = true;
                hp_set_connection(1u);
            } else if (connected_now && g_hp_mirror_held && !mirror) {
                klog("[pectin:hotplug] mirror stopped and no monitor: display disconnected\n");
                g_hp_mirror_held = false;
                hp_set_connection(0u);
            }
        }
        hotplug::EdidId seen{};
        uint32_t port = g_hp_port;
        uint32_t st[2] = {0u, 0u};
        const bool answered = hp_probe(seen, port, st);
        if (answered != last_answer) {
            if (answered) hp_log_id("monitor answers", port, seen);
            else klog("[pectin:hotplug] DDC silent (DDC0 st=0x%x, DDC1 st=0x%x)\n", st[0], st[1]);
            last_answer = answered;
        }
        const hotplug::Event ev = g_mon.on_probe(answered, seen, interval);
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
                    g_hp_mirror_held = false;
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
                const ConnectKind kind = first_edid ? ConnectKind::kFirstEdid : ConnectKind::kSwap;
                if (hp_connect(kind, port, id)) {
                    g_mon.connected(id);
                } else if (kind == ConnectKind::kSwap) {
                    /* the new monitor could not be driven: it is not connected for macOS */
                    if (__atomic_load_n(&g_primary.digital_out_state, __ATOMIC_ACQUIRE) != 0u) hp_set_connection(0u);
                    g_mon.scanout_failed(id.valid ? id : seen);
                } else {
                    g_mon.connected(id.valid ? id : seen);   /* firmware display keeps running */
                }
                break;
            }
            case hotplug::Event::kDisconnect:
                if (mirror_active()) {
                    /* the AMD card still shows the desktop: macOS must keep drawing */
                    klog("[pectin:hotplug] monitor removed, but a mirror shows the desktop: staying connected\n");
                    g_hp_mirror_held = true;
                    break;
                }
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

void start_hotplug_monitor(uint32_t mode_arg, bool edid_from_ddc, uint32_t ddc_port, bool firmware_port_known) noexcept {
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

ScanoutResult scanout_mirror_target(uintptr_t owner, ScanoutView &out) noexcept {
    DisplayState &d = g_primary;
    if (__atomic_load_n(&g_hp_mirror_held, __ATOMIC_ACQUIRE) || !__atomic_load_n(&d.digital_out_state, __ATOMIC_ACQUIRE))
        return ScanoutResult::kUnavailable;
    /* not scanout_setup() without an output: it would give up on two buffers for good */
    if (dual_swaps_active() || !d.hvs_cursor_ready || !scanout_setup(d)) return ScanoutResult::kBusy;
    ScanoutResult r = ScanoutResult::kBusy;
    kpi_IOLockLock(d.fb_lock);
    if (d.hvs_cursor_ready && !d.scan_broken && d.scan1.valid() && (!d.scan_owner || d.scan_owner == owner)) {
        d.scan_owner = owner;
        r = ScanoutResult::kBadState;
        if (scanout_latched_locked(d)) {
            out.flip = d.scan_front ^ 1u;
            out.phys = scan_phys(d, out.flip);
            out.width = d.fb.width, out.height = d.fb.height, out.pitch = d.fb.stride;
            r = ScanoutResult::kOk;
        }
    }
    kpi_IOLockUnlock(d.fb_lock);
    return r;
}

}  // namespace pectin::display

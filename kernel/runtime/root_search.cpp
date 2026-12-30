#include "../translation/kept_sites.h"
#include "addon_slot.h"
#include "aes_accel.hpp"
#include "keystore_identity.hpp"
#include "bluetooth_cyw43455.hpp"
#include "boot_device.hpp"
#include "cam_rp1_csi.hpp"
#include "display_bcm2712.hpp"
#include "dummy_audio.hpp"
#include "eth_rp1_macb.hpp"
#include "fan_rp1.hpp"
#include "header.hpp"
#include "rp1.hpp"
#include "nvram_controller.hpp"
#include "hdmi_audio_bcm2712.hpp"
#include "v3d_service.hpp"
#include "nvme_bcm2712.hpp"
#include "nvstore_ean.hpp"
#include "panic_log.hpp"
#include "power_supply.hpp"
#include "pwrbtn_bcm2712.hpp"
#include "act_led.hpp"
#include "rtc_bcm2712.hpp"
#include "sdhci_bcm2712.hpp"
#include "sleep.hpp"
#include "smc_pi5.hpp"
#include "sysinfo_pi5.hpp"
#include "usb_device.hpp"
#include "usb_host.hpp"
#include "v3d71_hw.hpp"
#include "vc_mailbox.hpp"
#include "vma2_kpi.hpp"
#include "watchdog.hpp"
#include "wifi_cyw43455.hpp"

// Volatile: an installer fills the slot in the finished image.
extern "C" const volatile addon_slot pectin_addon_slot;

// The first word of the driver's data, where the EL1 shim looks for it.
extern "C" uint64_t *volatile pectin_kept_sites;

namespace pectin {
namespace {

int addon_view(addon_scanout *out) { return display::addon_view(0, *out); }
int addon_display_view(uint32_t display, addon_scanout *out) { return display::addon_view(display, *out); }
void addon_monitor(const uint8_t *edid) { display::addon_monitor(0, edid, false); }
void addon_display_monitor(uint32_t display, const uint8_t *edid, const addon_mode *modes, uint32_t count) {
    display::addon_monitor(display, edid, !edid, modes, count);
}

int32_t addon_display_target(uint32_t display, uintptr_t owner, addon_scanout *out) {
    switch (display::addon_target(display, owner, *out)) {
        case display::ScanoutResult::kOk: return kIOReturnSuccess;
        case display::ScanoutResult::kUnavailable: return kIOReturnNotReady;
        case display::ScanoutResult::kBadState: return kIOReturnBusy;
        default: return kIOReturnError;
    }
}

int addon_display_off(uint32_t display) { return display::addon_off(display); }
int addon_display_flip(uint32_t display, uintptr_t owner, uint32_t index) { return display::addon_flip(display, owner, index); }
int32_t addon_target(uintptr_t owner, addon_scanout *out) { return addon_display_target(0, owner, out); }
int addon_flip(uintptr_t owner, uint32_t index) { return addon_display_flip(0, owner, index); }

addon_host g_addon_host = {
    .bytes = sizeof(addon_host),
    .reserved = 0,
    .name = "pectin",
    .kext_lock = reinterpret_cast<void *const *>(&kpi_OSKext_sKextLock),
    .scanout_view = addon_view,
    .scanout_target = addon_target,
    .scanout_flip = addon_flip,
    .scanout_release = display::addon_release,
    .monitor = addon_monitor,
    .display_view = addon_display_view,
    .display_monitor = addon_display_monitor,
    .display_target = addon_display_target,
    .display_flip = addon_display_flip,
    .displays = 2, // until they are registered
    .displays_in_ram = 2,
    .display_off = addon_display_off,
};

void start_addon() {
    const uint32_t entry = pectin_addon_slot.entry;
    if (entry) reinterpret_cast<addon_entry_t>(reinterpret_cast<uintptr_t>(&pectin_addon_slot) + entry)(&g_addon_host);
}

void start_flag_sites() {
    auto *sites = static_cast<uint64_t *>(kpi_IOMallocData(KEPT_SITES * sizeof(uint64_t)));
    if (!sites) return;
    for (unsigned i = 0; i < KEPT_SITES; ++i) const_cast<volatile uint64_t *>(sites)[i] = 0;
    __atomic_store_n(&pectin_kept_sites, sites, __ATOMIC_RELEASE);
}

// The drivers lie in Apple's acfs kext (interfaces/host_kext.py). XNU charges memory to the loaded kext that
// contains the caller.
void load_host_kext() {
    if (const int error = kpi_OSKextLoadKextWithIdentifier("com.apple.filesystems.acfs"))
        klog("[pectin:platform] host kext did not load: %#x\n", error);
}

// Matching can block before the rest of the board is ready. Get en0 into
// TimeSync's discovery window and satisfy the AES service wait first.
void unblock_matching() {
    bootdev::init(); // Firmware supplies the MAC on older Pi 5 and CM5 boards.
    header::prepare();
    rp1::initialize();
    eth::prepare_boot_mac();
    if (!eth::register_timesync_stub())
        klog("[pectin:platform] en0 unavailable for early clock discovery\n");
    keystore::init();
    aes::register_service();
    start_flag_sites();
}

void discover_board() {
    klog("[pectin:platform] initializing board and storage\n");
    mbox::init();
    watchdog::take_over(bootdev::watchdog_open_timeout());
    sysinfo::publish();
    // Before the store, which looks for the startup drive and then for nvram.bin on it.
    nvram::register_controller();
    nvstore::init();
    // Before the SD driver, which shares the LED's GPIO bank.
    if (!led::start()) klog("[pectin:led] ACT LED left as the firmware set it\n");
    rtc::register_rtc();
    sdhci::register_service();
    nvme::register_nvme();
    start_addon();
}

void connect_peripherals() {
    klog("[pectin:platform] attaching display and peripherals\n");
    if (v3d::init()) v3d_svc::register_service();
    display::register_display();
    const uint32_t displays = display::addon_displays();
    g_addon_host.displays_in_ram = displays < 2u ? displays : 2u;
    __atomic_store_n(&g_addon_host.displays, displays, __ATOMIC_RELEASE);
    header::start();
    eth::register_ethernet();
    fan::init();
    // Complete the WLAN probe before Bluetooth takes over the shared GPIO words.
    wifi::probe();
    bt::register_bluetooth();
}

// The serial BSD startup path can retry root selection. Consume the one
// discovery opportunity before calling out, including on a non-board boot.
bool begin_discovery() {
    static bool pending = true;
    if (!pending) return false;
    pending = false;
    int enabled = 0;
    return kpi_PE_parse_boot_argn("pectin_pi5", &enabled, sizeof enabled) && enabled == 1;
}

// A lookup can supply a disk name even when it fails. Check the store on
// every named result, but only advertise a UUID for a selected root.
void report_media(const char *name, bool selected) {
    const auto id = bootdev::root_resolved(name);
    nvstore::verify_root(id, name);
    if (selected) bootdev::publish_boot_uuid(id);
}

void finish_search(bool selected) {
    if (selected) {
        rtc::resume_start();
        pwrbtn::start();
        smc::start();
        // Not earlier, unless config.txt asks for it: a freeze during startup would restart the Pi
        // forever instead of showing where it stopped.
        watchdog::start();
        sleep::start();
    }

    // Release deferred SD devices once startup disk numbering is settled.
    sdhci::root_device_resolved();
    if (!selected) return;

    panic_log::publish();
    dummy_audio::register_device();
    hdmi_audio::register_device();
    cam::init();
    usb::port::start();
    usb::host::start();
    supply::publish();
}

} // namespace

extern "C" int pectin_find_bsd_root(char *name, unsigned capacity,
                                             uint32_t *device, uint32_t *flags) {
    if (begin_discovery()) {
        load_host_kext();
        unblock_matching();
        discover_board();
        connect_peripherals();
    }
    const int status = kpi_IOFindBSDRoot(name, capacity, device, flags);
    if (name && capacity) report_media(name, status == 0);
    finish_search(status == 0);
    return status;
}
} // namespace pectin

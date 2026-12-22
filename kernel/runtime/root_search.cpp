#include "addon_slot.h"
#include "aes_accel.hpp"
#include "keystore_identity.hpp"
#include "bluetooth_cyw43455.hpp"
#include "boot_device.hpp"
#include "cam_rp1_csi.hpp"
#include "display_bcm2712.hpp"
#include "eth_rp1_macb.hpp"
#include "fan_rp1.hpp"
#include "header.hpp"
#include "rp1.hpp"
#include "nvram_controller.hpp"
#include "hdmi_audio_bcm2712.hpp"
#include "v3d_service.hpp"
#include "nvme_bcm2712.hpp"
#include "nvstore_ean.hpp"
#include "pwrbtn_bcm2712.hpp"
#include "act_led.hpp"
#include "rtc_bcm2712.hpp"
#include "sdhci_bcm2712.hpp"
#include "smc_pi5.hpp"
#include "sysinfo_pi5.hpp"
#include "v3d71_hw.hpp"
#include "vc_mailbox.hpp"
#include "vma2_kpi.hpp"
#include "wifi_cyw43455.hpp"

// Volatile: an installer fills the slot in the finished image.
extern "C" const volatile addon_slot pectin_addon_slot;

namespace pectin {
namespace {

// The display's own type has the add-on interface's layout.
static_assert(sizeof(addon_scanout) == sizeof(display::ScanoutView) &&
              __builtin_offsetof(addon_scanout, cursor) == __builtin_offsetof(display::ScanoutView, cursor) &&
              __builtin_offsetof(addon_scanout, swap) == __builtin_offsetof(display::ScanoutView, swap));

int addon_scanout_view(addon_scanout *out) {
    return display::scanout_view(*reinterpret_cast<display::ScanoutView *>(out));
}

int32_t addon_scanout_target(uintptr_t owner, addon_scanout *out) {
    switch (display::scanout_mirror_target(owner, *reinterpret_cast<display::ScanoutView *>(out))) {
        case display::ScanoutResult::kOk: return kIOReturnSuccess;
        case display::ScanoutResult::kUnavailable: return kIOReturnNotReady;
        case display::ScanoutResult::kBadState: return kIOReturnBusy;
        default: return kIOReturnError;
    }
}

int addon_scanout_flip(uintptr_t owner, uint32_t index) {
    return display::scanout_flip(owner, index, nullptr) == display::ScanoutResult::kOk;
}

const addon_host kAddonHost = {
    .bytes = sizeof(addon_host),
    .reserved = 0,
    .name = "pectin",
    .kext_lock = reinterpret_cast<void *const *>(&kpi_OSKext_sKextLock),
    .scanout_view = addon_scanout_view,
    .scanout_target = addon_scanout_target,
    .scanout_flip = addon_scanout_flip,
    .scanout_release = display::scanout_release,
};

void start_addon() {
    const uint32_t entry = pectin_addon_slot.entry;
    if (entry) reinterpret_cast<addon_entry_t>(reinterpret_cast<uintptr_t>(&pectin_addon_slot) + entry)(&kAddonHost);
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
}

void discover_board() {
    klog("[pectin:platform] initializing board and storage\n");
    mbox::init();
    sysinfo::publish();
    nvstore::init();
    // Before the SD driver, which shares the LED's GPIO bank.
    if (!led::start()) klog("[pectin:led] ACT LED left as the firmware set it\n");
    rtc::register_rtc();
    nvram::register_controller();
    sdhci::register_service();
    nvme::register_nvme();
    start_addon();
}

void connect_peripherals() {
    klog("[pectin:platform] attaching display and peripherals\n");
    if (v3d::init()) v3d_svc::register_service();
    display::register_display();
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
        pwrbtn::start();
        smc::start();
    }

    // Release deferred SD devices once startup disk numbering is settled.
    sdhci::root_device_resolved();
    if (!selected) return;

    hdmi_audio::register_device();
    cam::init();
}

} // namespace

extern "C" int pectin_find_bsd_root(char *name, unsigned capacity,
                                             uint32_t *device, uint32_t *flags) {
    if (begin_discovery()) {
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

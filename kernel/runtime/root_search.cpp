#include "../translation/kept_sites.h"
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

// The first word of the driver's data, where the EL1 shim looks for it.
extern "C" uint64_t *volatile pectin_kept_sites;

namespace pectin {
namespace {

int addon_view(addon_scanout *out) { return display::addon_view(*out); }

int32_t addon_target(uintptr_t owner, addon_scanout *out) {
    switch (display::addon_target(owner, *out)) {
        case display::ScanoutResult::kOk: return kIOReturnSuccess;
        case display::ScanoutResult::kUnavailable: return kIOReturnNotReady;
        case display::ScanoutResult::kBadState: return kIOReturnBusy;
        default: return kIOReturnError;
    }
}

int addon_flip(uintptr_t owner, uint32_t index) {
    return owner && display::scanout_flip(owner, index, nullptr) == display::ScanoutResult::kOk;
}

const addon_host kAddonHost = {
    .bytes = sizeof(addon_host),
    .reserved = 0,
    .name = "pectin",
    .kext_lock = reinterpret_cast<void *const *>(&kpi_OSKext_sKextLock),
    .scanout_view = addon_view,
    .scanout_target = addon_target,
    .scanout_flip = addon_flip,
    .scanout_release = display::scanout_release,
    .monitor = display::addon_monitor,
};

void start_addon() {
    const uint32_t entry = pectin_addon_slot.entry;
    if (entry) reinterpret_cast<addon_entry_t>(reinterpret_cast<uintptr_t>(&pectin_addon_slot) + entry)(&kAddonHost);
}

void start_flag_sites() {
    auto *sites = static_cast<uint64_t *>(kpi_IOMallocData(KEPT_SITES * sizeof(uint64_t)));
    if (!sites) return;
    for (unsigned i = 0; i < KEPT_SITES; ++i) const_cast<volatile uint64_t *>(sites)[i] = 0;
    __atomic_store_n(&pectin_kept_sites, sites, __ATOMIC_RELEASE);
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

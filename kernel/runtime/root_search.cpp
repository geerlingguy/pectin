#include "aes_accel.hpp"
#include "bluetooth_cyw43455.hpp"
#include "boot_device.hpp"
#include "cam_rp1_csi.hpp"
#include "display_bcm2712.hpp"
#include "eth_rp1_macb.hpp"
#include "fan_rp1.hpp"
#include "header.hpp"
#include "rp1.hpp"
#include "freeze_probe.hpp"
#include "hdmi_audio_bcm2712.hpp"
#include "v3d_service.hpp"
#include "nvme_bcm2712.hpp"
#include "nvstore_ean.hpp"
#include "pwrbtn_bcm2712.hpp"
#include "rtc_bcm2712.hpp"
#include "sdhci_bcm2712.hpp"
#include "smc_pi5.hpp"
#include "sysinfo_pi5.hpp"
#include "v3d71_hw.hpp"
#include "vc_mailbox.hpp"
#include "vma2_kpi.hpp"
#include "wifi_cyw43455.hpp"

namespace pectin {
namespace {

// Matching can block before the rest of the board is ready. Get en0 into
// TimeSync's discovery window and satisfy the AES service wait first.
void unblock_matching() {
    bootdev::init(); // Firmware supplies the MAC on older Pi 5 and CM5 boards.
    header::prepare();
    rp1::initialize();
    eth::prepare_boot_mac();
    if (!eth::register_timesync_stub())
        klog("[pectin:platform] en0 unavailable for early clock discovery\n");
    aes::register_service();
}

void discover_board() {
    klog("[pectin:platform] initializing board and storage\n");
    mbox::init();
    sysinfo::publish();
    nvstore::init();
    rtc::register_rtc();
    sdhci::register_service();
    nvme::register_nvme();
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
    freeze_probe::start();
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

// Exercise the actual entry point against the driver's declarations. Each
// process has a fresh boot lifetime. Multiple calls share that lifetime.
#include <algorithm>
#include <cassert>
#include <cstring>
#include <cstdio>
#include <string_view>
#include <vector>
#include "root_search.cpp"

namespace {
using namespace std;
vector<string_view> events;
string_view scenario;
int result;
char name[32];
uint32_t dev, flags;
constexpr uint64_t media = 0x100000005;
bool record(string_view event) {
    events.push_back(event);
    return scenario != "unavailable";
}
void expect(initializer_list<string_view> trace) {
    assert(events == vector<string_view>(trace));
    events.clear();
}
}

extern "C" int kpi_PE_parse_boot_argn(const char *arg, void *value, int size) {
    assert(strcmp(arg, "pectin_pi5") == 0 && size == sizeof(int));
    record("check");
    *static_cast<int *>(value) = scenario == "disabled" ? 0 : scenario == "wrong" ? 2 : 1;
    return scenario != "absent";
}
extern "C" int kpi_IOFindBSDRoot(char *buffer, unsigned size, uint32_t *device, uint32_t *out) {
    assert((!buffer || buffer == name) && (!size || size == sizeof(name)));
    assert(device == &dev && out == &flags);
    if (buffer && size) strcpy(buffer, "disk0s4");
    record("lookup");
    return result;
}
extern "C" int kpi_OSKextLoadKextWithIdentifier(const char *id) {
    assert(strcmp(id, "com.apple.filesystems.acfs") == 0);
    return record("host") ? 0 : static_cast<int>(0xdc008001);
}
extern "C" void pectin_darwin_iolog_tramp(const char *, const uint64_t *, size_t) {}
void pectin::sleep::start() noexcept {}
extern "C" { pectin::IORecursiveLock *kpi_OSKext_sKextLock; }
extern "C" { uint64_t *volatile pectin_kept_sites; }
extern "C" void *kpi_IOMallocData(size_t size) {
    static uint64_t sites[KEPT_SITES];
    assert(size == sizeof sites && !pectin_kept_sites);
    return memset(sites, 0xff, size);
}

// The slot of a finished image: empty as built, or filled by an installer. In code memory, as in the kernel.
#ifdef FILLED_SLOT
#define SLOT_ENTRY "1f - _pectin_addon_slot"
#else
#define SLOT_ENTRY "0"
#endif
asm(".text\n.globl _pectin_addon_slot\n.p2align 12\n_pectin_addon_slot:\n"
    ".ascii \"" ADDON_SLOT_MAGIC "\"\n.long 0x10000, " SLOT_ENTRY ", 0, 0\n"
    "1: b _addon_entry\n");
static uintptr_t released;
static const uint8_t *monitor;
static uint32_t monitor_display;
static bool monitor_gone;
static uint32_t written; // the display of the last addon_target() or addon_flip()
static const addon_mode *monitor_modes;
static uint32_t monitor_mode_count;
[[maybe_unused]] static const addon_host *kept;
extern "C" __attribute__((used)) void addon_entry(const addon_host *host) {
    assert(host->bytes == sizeof(addon_host) && strcmp(host->name, "pectin") == 0);
    assert(host->kext_lock == reinterpret_cast<void *const *>(&kpi_OSKext_sKextLock));
    addon_scanout screen{};
    assert(host->scanout_view(&screen) == 1 && screen.width == 1920);
    assert(host->scanout_target(1, &screen) == pectin::kIOReturnSuccess && screen.flip == 1);
    assert(host->scanout_target(2, &screen) == pectin::kIOReturnNotReady);
    assert(host->scanout_target(3, &screen) == pectin::kIOReturnBusy);
    assert(host->scanout_target(4, &screen) == pectin::kIOReturnError);
    assert(host->scanout_flip(1, 1) == 1 && host->scanout_flip(1, 0) == 0);
    assert(host->scanout_flip(0, 1) == 0); // 0 is nobody
    assert(written == 0);
    assert(host->display_target(1, 1, &screen) == pectin::kIOReturnSuccess && written == 1);
    assert(host->display_flip(1, 1, 1) == 1 && written == 1);
    host->scanout_release(1);
    assert(released == 1);
    static const uint8_t edid[128]{};
    host->monitor(edid);
    assert(monitor == edid && monitor_display == 0 && !monitor_gone);
    host->monitor(nullptr); // no monitor known, but the desktop stays
    assert(!monitor && !monitor_gone);
    assert(host->display_view(1, &screen) == 1 && screen.width == 1280 && host->display_view(2, &screen) == 0);
    assert(host->displays == 2 && host->displays_in_ram == 2);
    assert(host->display_off(2) == 1 && host->display_off(0) == 0);
    static const addon_mode modes[2]{};
    host->display_monitor(1, edid, modes, 2);
    assert(monitor == edid && monitor_display == 1 && !monitor_gone && monitor_modes == modes && monitor_mode_count == 2);
    host->display_monitor(1, nullptr, nullptr, 0); // unplugged
    assert(!monitor && monitor_display == 1 && monitor_gone);
    kept = host;
    record("add-on");
}

namespace pectin {
void bootdev::init() noexcept { record("tree"); }
void header::prepare() noexcept { record("console"); }
void header::start() noexcept { record("pins"); }
void eth::prepare_boot_mac() noexcept { record("mac"); }
void rp1::initialize() noexcept { record("rp1"); }
bool eth::register_timesync_stub() noexcept { return record("sync"); }
const keystore::BoardKeys &keystore::init() noexcept {
    static const keystore::BoardKeys k{};
    record("keystore");
    return k;
}
bool aes::register_service() noexcept { return record("aes"); }
bool mbox::init() noexcept { return record("mailbox"); }
void sysinfo::publish() noexcept { record("board"); }
void nvstore::init() noexcept { record("store"); }
bool led::start() noexcept { return record("led"); }
bool rtc::register_rtc() noexcept { return record("rtc"); }
void rtc::resume_start() noexcept { record("clock"); }
bool nvram::register_controller() noexcept { return record("nvram"); }
bool sdhci::register_service() noexcept { return record("sd"); }
bool nvme::register_nvme() noexcept { return record("nvme"); }
bool v3d::init() noexcept { return record("gpu"); }
bool v3d_svc::register_service() noexcept { return record("accelerator"); }
bool display::register_display() noexcept { return record("display"); }
uint32_t display::addon_displays() noexcept { return 6; }
bool display::addon_view(uint32_t display, addon_scanout &out) noexcept {
    out.width = display ? 1280 : 1920;
    return display < 2;
}
bool display::addon_off(uint32_t display) noexcept { return display == 2; }
display::ScanoutResult display::addon_target(uint32_t display, uintptr_t owner, addon_scanout &out) noexcept {
    written = display;
    out.flip = 1;
    constexpr ScanoutResult results[] = {ScanoutResult::kOk, ScanoutResult::kUnavailable, ScanoutResult::kBadState,
                                         ScanoutResult::kBusy};
    return results[owner - 1];
}
bool display::addon_flip(uint32_t display, uintptr_t owner, uint32_t index) noexcept {
    written = display;
    return owner && index;
}
void display::addon_release(uintptr_t owner) noexcept { released = owner; }
void display::addon_monitor(uint32_t display, const uint8_t *edid, bool gone, const addon_mode *modes,
                            uint32_t count) noexcept {
    monitor = edid, monitor_display = display, monitor_gone = gone, monitor_modes = modes, monitor_mode_count = count;
}
bool eth::register_ethernet() noexcept { return record("ethernet"); }
bool fan::init() noexcept { return record("fan"); }
void wifi::probe() noexcept { record("wifi"); }
bool bt::register_bluetooth() noexcept { return record("bt"); }
uint64_t bootdev::root_resolved(const char *path) noexcept {
    assert(path == name && strcmp(path, "disk0s4") == 0);
    record("media");
    return media;
}
void nvstore::verify_root(uint64_t id, const char *path) noexcept {
    assert(id == media && path == name);
    record("verify");
}
void bootdev::publish_boot_uuid(uint64_t id) noexcept {
    assert(id == media);
    record("uuid");
}
bool pwrbtn::start() noexcept { return record("button"); }
bool smc::start() noexcept { return record("smc"); }
uint32_t bootdev::watchdog_open_timeout() noexcept { return 90; }
void watchdog::take_over(uint32_t seconds) noexcept {
    assert(seconds == 90);
    record("take over");
}
void watchdog::start() noexcept { record("watchdog"); }
void sdhci::root_device_resolved() noexcept { record("release sd"); }
void panic_log::publish() noexcept { record("panic log"); }
void dummy_audio::register_device() noexcept { record("dummy audio"); }
void hdmi_audio::register_device() noexcept { record("audio"); }
bool cam::init() noexcept { return record("camera"); }
void usb::port::start() noexcept { record("usb-c"); }
void usb::host::start() noexcept { record("usb-c host"); }
void supply::publish() noexcept { record("supply"); }
}

int main(int argc, char **argv) {
    assert(argc == 2);
    scenario = argv[1];
    result = 17;
    assert(pectin::pectin_find_bsd_root(name, sizeof(name), &dev, &flags) == result);
    if (scenario == "normal" || scenario == "unavailable") {
        vector<string_view> once{"check", "host", "tree", "console", "rp1", "mac", "sync", "keystore", "aes", "mailbox",
                                 "take over", "board", "nvram", "store", "led", "rtc", "sd", "nvme"};
#ifdef FILLED_SLOT
        once.push_back("add-on");
#endif
        once.push_back("gpu");
        if (scenario == "normal") once.push_back("accelerator");
        once.insert(once.end(), {"display", "pins", "ethernet", "fan", "wifi", "bt"});
        assert(events.size() >= once.size() && equal(once.begin(), once.end(), events.begin()));
        events.erase(events.begin(), events.begin() + once.size());
#ifdef FILLED_SLOT
        assert(kept->displays == 6 && kept->displays_in_ram == 2);
#endif
        assert(pectin_kept_sites && count(pectin_kept_sites, pectin_kept_sites + KEPT_SITES, 0u) == KEPT_SITES);
    } else {
        assert(!events.empty() && events.front() == "check" && !pectin_kept_sites);
        events.erase(events.begin());
    }
    expect({"lookup", "media", "verify", "release sd"});
    result = 0;
    assert(!pectin::pectin_find_bsd_root(name, sizeof(name), &dev, &flags));
    expect({"lookup", "media", "verify", "uuid", "clock", "button", "smc", "watchdog", "release sd", "panic log", "dummy audio", "audio", "camera", "usb-c", "usb-c host", "supply"});
    assert(!pectin::pectin_find_bsd_root(nullptr, sizeof(name), &dev, &flags));
    expect({"lookup", "clock", "button", "smc", "watchdog", "release sd", "panic log", "dummy audio", "audio", "camera", "usb-c", "usb-c host", "supply"});
    result = -1;
    assert(pectin::pectin_find_bsd_root(name, 0, &dev, &flags) == -1);
    expect({"lookup", "release sd"});
    printf("PASS platform startup and root retries (%s)\n", argv[1]);
}

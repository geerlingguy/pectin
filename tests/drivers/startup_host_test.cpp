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
extern "C" void pectin_darwin_iolog_tramp(const char *, const uint64_t *, size_t) {}

namespace pectin {
void bootdev::init() noexcept { record("tree"); }
void header::prepare() noexcept { record("console"); }
void header::start() noexcept { record("pins"); }
void eth::prepare_boot_mac() noexcept { record("mac"); }
void rp1::initialize() noexcept { record("rp1"); }
bool eth::register_timesync_stub() noexcept { return record("sync"); }
bool aes::register_service() noexcept { return record("aes"); }
bool mbox::init() noexcept { return record("mailbox"); }
void sysinfo::publish() noexcept { record("board"); }
void nvstore::init() noexcept { record("store"); }
bool rtc::register_rtc() noexcept { return record("rtc"); }
bool sdhci::register_service() noexcept { return record("sd"); }
bool nvme::register_nvme() noexcept { return record("nvme"); }
bool v3d::init() noexcept { return record("gpu"); }
bool v3d_svc::register_service() noexcept { return record("accelerator"); }
bool display::register_display() noexcept { return record("display"); }
bool eth::register_ethernet() noexcept { return record("ethernet"); }
bool fan::init() noexcept { return record("fan"); }
void wifi::probe() noexcept { record("wifi"); }
bool bt::register_bluetooth() noexcept { return record("bt"); }
bool freeze_probe::start() noexcept { return record("probe"); }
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
void sdhci::root_device_resolved() noexcept { record("release sd"); }
void hdmi_audio::register_device() noexcept { record("audio"); }
bool cam::init() noexcept { return record("camera"); }
}

int main(int argc, char **argv) {
    assert(argc == 2);
    scenario = argv[1];
    result = 17;
    assert(pectin::pectin_find_bsd_root(name, sizeof(name), &dev, &flags) == result);
    if (scenario == "normal" || scenario == "unavailable") {
        vector<string_view> once{"check", "tree", "console", "rp1", "mac", "sync", "aes", "mailbox", "board",
                                 "store", "rtc", "sd", "nvme", "gpu"};
        if (scenario == "normal") once.push_back("accelerator");
        once.insert(once.end(), {"display", "pins", "ethernet", "fan", "wifi", "bt", "probe"});
        assert(events.size() >= once.size() && equal(once.begin(), once.end(), events.begin()));
        events.erase(events.begin(), events.begin() + once.size());
    } else {
        assert(!events.empty() && events.front() == "check");
        events.erase(events.begin());
    }
    expect({"lookup", "media", "verify", "release sd"});
    result = 0;
    assert(!pectin::pectin_find_bsd_root(name, sizeof(name), &dev, &flags));
    expect({"lookup", "media", "verify", "uuid", "button", "smc", "release sd", "audio", "camera"});
    assert(!pectin::pectin_find_bsd_root(nullptr, sizeof(name), &dev, &flags));
    expect({"lookup", "button", "smc", "release sd", "audio", "camera"});
    result = -1;
    assert(pectin::pectin_find_bsd_root(name, 0, &dev, &flags) == -1);
    expect({"lookup", "release sd"});
    printf("PASS platform startup and root retries (%s)\n", argv[1]);
}

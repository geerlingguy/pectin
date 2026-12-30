// RP1's IOPCIDevice reports MSI-X, whether USB or the board starts first.
#include "../../platform/bcm2712/rp1.cpp"
#include "../../platform/bcm2712/rp1_msi.cpp"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

using namespace pectin;
static std::map<uint64_t, std::vector<uint8_t>> memory;
static std::map<std::string, bool> flags;
static bool registered, reported;   // reported: IOPCIMSIMode was there when macOS first saw the device

extern "C" {
uintptr_t kpi_ml_io_map(uint64_t address, uint64_t length) {
    auto &bytes = memory[address];
    if (bytes.size() < length) bytes.resize(length);
    return reinterpret_cast<uintptr_t>(bytes.data());
}
void *kpi_IOMallocData(size_t n) { return calloc(1, n); }
IOLock *kpi_IOLockAlloc() { return reinterpret_cast<IOLock *>(calloc(1, 8)); }
void kpi_IOLockFree(IOLock *lock) { free(lock); }
void kpi_IOLockLock(IOLock *lock) { auto *held = reinterpret_cast<char *>(lock); assert(!*held); *held = 1; }
void kpi_IOLockUnlock(IOLock *lock) { auto *held = reinterpret_cast<char *>(lock); assert(*held); *held = 0; }
void pectin_darwin_iolog_tramp(const char *, const uint64_t *, size_t) {}
extern const uint64_t kpi_vtable_OSMetaClass[kpi::kVtableSlotsOSMetaClass + 2] = {};
extern const uint64_t kpi_vtable_IOService[kpi::kVtableSlotsIOService + 2] = {};
extern const OSMetaClass kpi_gMetaClass_IOPCIDevice;
asm(".data\n.globl _kpi_gMetaClass_IOPCIDevice\n.p2align 3\n_kpi_gMetaClass_IOPCIDevice: .quad 1\n.text\n");
void kpi_OSMetaClass_ctor(OSMetaClass *, const char *, const OSMetaClass *, unsigned) {}
void *kpi_OSMetaClass_preModLoad(const char *) { return &memory; }
int kpi_OSMetaClass_postModLoad(void *) { return 0; }
void kpi_OSMetaClass_instanceConstructed(const OSMetaClass *) {}
int kpi_OSKextLoadKextWithIdentifier(const char *) { return 0; }
IOService *kpi_IOService_getResourceService() { return reinterpret_cast<IOService *>(&memory); }
void kpi_IOService_ctor(IOService *, const OSMetaClass *) {}
bool kpi_IOService_init(IOService *, OSDictionary *) { return true; }
bool kpi_IOService_attach(IOService *, IOService *) { return true; }
bool kpi_IOService_start(IOService *, IOService *) { return true; }
void kpi_IOService_registerService(IOService *, unsigned) { registered = true; reported = flags["IOPCIMSIMode"]; }
OSObject *kpi_OSDictionary_getObject(const OSDictionary *, const char *) { return nullptr; }
OSData *kpi_OSData_withBytes(const void *, unsigned) { return nullptr; }
void kpi_OSObject_release(const OSObject *) {}
void kpi_IORegistryEntry_setName(void *, const char *, const IORegistryPlane *) {}
bool kpi_IORegistryEntry_setPropObj(void *, const char *, OSObject *) { return true; }
bool kpi_IORegistryEntry_setPropStr(void *, const char *, const char *) { return true; }
bool kpi_IORegistryEntry_setPropU64(void *, const char *, uint64_t, unsigned) { return true; }
bool kpi_IORegistryEntry_setPropBool(void *, const char *key, bool value) { return flags[key] = value; }
}

int main(int, char **argv) {
    const std::string order = argv[1];
    MmioRegion host;
    assert(host.map(platform::kPcie2RcBase, 0x10000));
    host.wr32(platform::kPcieMiscPcieStatus, platform::kPcieLinkReady);
    host.wr32(platform::kPcieWin0PciLo, 0x80000000);
    host.wr32(platform::kPcieWin0BaseHi, 0x1c);
    host.wr32(platform::kPcieWin0LimitHi, 0x1c);
    host.wr32(platform::kPcieWin0BaseLimit, 0xf00000);
    const auto config = [&host](unsigned off, uint32_t value) { host.wr32(platform::kPcieExtCfgData + off, value); };
    config(0, 0x00011de4);
    config(rp1::pci::commandStatus, 0x100006);
    config(8, 0x02000002);
    config(rp1::pci::bar0, 0x80410000);
    config(rp1::pci::bar1, 0x80000000);
    config(rp1::pci::capabilities, 0x40);
    config(0x40, (60u << 16) | rp1::pci::msixId);

    if (order == "usb") assert(rp1::msi::prepare(rp1::acquire().base));
    rp1::initialize();
    assert(registered && rp1::provider() && reported == (order == "usb"));
    if (order == "off") {   // MSI-X stays off if something else already set it up
        config(0x40, (60u << 16) | rp1::pci::msixId | rp1::pci::msixEnabled);
        assert(!rp1::msi::prepare(rp1::base()) && !flags["IOPCIMSIMode"]);
    } else {
        assert(rp1::msi::prepare(rp1::base()) && flags["IOPCIMSIMode"]);
    }
    printf("PASS RP1 reports MSI-X (%s)\n", order.c_str());
}

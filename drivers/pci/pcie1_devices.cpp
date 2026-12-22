#include "pcie1_devices.hpp"
#include "atom_bios.hpp"
#include "windfall_accel.hpp"
#include "pcie.hpp"
#include "pcie_bars.hpp"
#include "platform.hpp"
#include "vma2_kpi.hpp"

namespace pectin::pci {
namespace {
// Outbound window 0: CPU 0x1B_8000_0000 -> PCI 0x8000_0000, 2 GiB.
constexpr uint64_t kWinCpu = 0x1B80000000ULL;
constexpr uint64_t kWinPci = 0x0080000000ULL;
constexpr uint64_t kWinLimit = 0x00FFFFFFFFULL;
constexpr unsigned kMaxFunctions = 8;
constexpr unsigned kMaxBars = kMaxFunctions * 6;

struct Function {
    uint8_t fn;
    uint32_t id, classRevision, subsystem;
    IOService *service;
};

struct State {
    CustomMetaClass pci;
    uint64_t *methods;
    CustomMetaClass client;
    uint64_t *clientMethods;
    void (*clientBaseDtor)(void *);
    unsigned count;
    Function functions[kMaxFunctions];
    platform::pcie::Bar bars[kMaxBars];
    unsigned barCount;
};
// The kext's RW section is full, so the state lives on the heap and the
// cloned method table's unused type slot points back to it.
State *owner(const void *self) {
    const auto *methods = *static_cast<const uint64_t *const *>(self);
    return reinterpret_cast<State *>(methods[-1]);
}

uint32_t cfg_rd(MmioRegion &rc, uint8_t fn, uint16_t off) noexcept {
    rc.wr32(platform::kPcieExtCfgIndex, (1u << 20) | (uint32_t(fn) << 12));
    platform::dsb_sy();
    return rc.rd32(platform::kPcieExtCfgData + (off & 0xFFCu));
}
void cfg_wr(MmioRegion &rc, uint8_t fn, uint16_t off, uint32_t v) noexcept {
    rc.wr32(platform::kPcieExtCfgIndex, (1u << 20) | (uint32_t(fn) << 12));
    platform::dsb_sy();
    rc.wr32(platform::kPcieExtCfgData + (off & 0xFFCu), v);
    platform::dsb_sy();
}
bool present(uint32_t id) noexcept { return id && (id & 0xFFFFu) != 0xFFFFu; }

const OSMetaClass *meta(const void *self) { return owner(self)->pci.as_meta(); }
OSObject *noFactory(const OSMetaClass *) { return nullptr; }
void permanent(void *) {}
// No personality may claim these nubs yet: an unprepared driver touching
// an unconfigured device can hang the bus.
bool matches(const void *, OSDictionary *table) {
    return !table || (!kpi_OSDictionary_getObject(table, "IOClass") &&
                      !kpi_OSDictionary_getObject(table, "CFBundleIdentifier"));
}
bool scored(const void *self, OSDictionary *table, int32_t *) { return matches(self, table); }

void data(IOService *s, const char *key, const void *bytes, unsigned size) {
    auto *value = reinterpret_cast<OSObject *>(kpi_OSData_withBytes(bytes, size));
    if (!value) return;
    kpi_IORegistryEntry_setPropObj(s, key, value);
    kpi_OSObject_release(value);
}

char hex(unsigned v) { return "0123456789abcdef"[v & 15]; }
// "pci1002,67ef" without printf.
void pci_name(char *out, uint32_t id) {
    const char prefix[] = "pci";
    unsigned n = 0;
    for (char c : prefix) if (c) out[n++] = c;
    auto put16 = [&](uint16_t v) {
        bool lead = true;
        for (int s = 12; s >= 0; s -= 4) {
            const unsigned d = (v >> s) & 15;
            if (lead && !d && s) continue;
            lead = false;
            out[n++] = hex(d);
        }
    };
    put16(uint16_t(id));
    out[n++] = ',';
    put16(uint16_t(id >> 16));
    out[n] = 0;
}

// PectinPCIe1UserClient: lets an administrator map a function's memory BARs
// (clientMemoryForType(type = BAR index)) for user-space bring-up tools.
constexpr unsigned kClientBytes = 0x200;
constexpr unsigned kClientFunction = 0x1f8; // function number, after the IOUserClient fields

uint8_t &client_function(void *self) { return static_cast<uint8_t *>(self)[kClientFunction]; }
const OSMetaClass *client_meta(const void *self) { return owner(self)->client.as_meta(); }
void client_dtor_d1(void *self) {
    if (auto *base = owner(self)->clientBaseDtor) base(self);
}
void client_dtor_d0(void *self) {
    client_dtor_d1(self);
    kpi_IOFreeData(self, kClientBytes);
}
IOReturn client_close(void *self) {
    kpi_IOService_terminate(static_cast<IOService *>(self), 0);
    return kIOReturnSuccess;
}
IOReturn client_memory(void *self, uint32_t type, IOOptionBits *options, IOMemoryDescriptor **memory) {
    if (!memory) return kIOReturnBadArgument;
    State *state = owner(self);
    for (unsigned i = 0; i < state->barCount; ++i) {
        const auto &bar = state->bars[i];
        if (bar.function != client_function(self) || bar.index != type || !bar.address) continue;
        auto *md = kpi_IOMemoryDescriptor_withPhysicalAddress(kWinCpu + (bar.address - kWinPci), bar.size,
                                                              kIODirectionInOut);
        if (!md) return kIOReturnNoMemory;
        *memory = md;
        // kIOMapWriteCombineCache for prefetchable BARs (VRAM), else kIOMapInhibitCache.
        if (options) *options = bar.prefetch ? 0x400u : 0x100u;
        return kIOReturnSuccess;
    }
    return kIOReturnNotFound;
}

IOReturn new_client5(void *self, task_t task, void *security, uint32_t type, OSDictionary *props,
                     IOUserClient **handler) {
    State *state = owner(self);
    if (!handler || !state->clientMethods) return kIOReturnBadArgument;
    if (kpi_IOUserClient_clientHasPrivilege(security, "root") != kIOReturnSuccess) return kIOReturnNotPrivileged;
    const Function *f = nullptr;
    for (unsigned i = 0; i < state->count; ++i)
        if (state->functions[i].service == self) f = &state->functions[i];
    if (!f) return kIOReturnNotFound;
    auto *client = static_cast<IOService *>(kpi_IOMallocData(kClientBytes));
    if (!client) return kIOReturnNoMemory;
    mem_zero(client, kClientBytes);
    kpi_IOUserClient_ctor(client, state->client.as_meta());
    install_vptr(client, state->clientMethods);
    kpi_OSMetaClass_instanceConstructed(state->client.as_meta());
    client_function(client) = f->fn;
    if (kpi_IOUserClient_initWithTask4(client, task, security, type, props) &&
        kpi_IOService_attach(client, static_cast<IOService *>(self)) &&
        kpi_IOService_start(client, static_cast<IOService *>(self))) {
        *handler = reinterpret_cast<IOUserClient *>(client);
        return kIOReturnSuccess;
    }
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(client));
    return kIOReturnError;
}
IOReturn new_client4(void *self, task_t task, void *security, uint32_t type, IOUserClient **handler) {
    return new_client5(self, task, security, type, nullptr, handler);
}

bool prepare_class(State *state) {
    if (state->methods) return true;
    if (kpi_OSKextLoadKextWithIdentifier("com.apple.iokit.IOPCIFamily") ||
        !*reinterpret_cast<const volatile uint64_t *>(&kpi_gMetaClass_IOPCIDevice)) return false;
    constexpr unsigned bytes = 0x180;
    auto *mod = kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    if (!mod) return false;
    const bool ready = state->pci.init("PectinPCIe1Device", &kpi_gMetaClass_IOPCIDevice, bytes, noFactory);
    const bool clients =
        ready && state->client.init("PectinPCIe1UserClient", &kpi_gMetaClass_IOUserClient, kClientBytes, noFactory);
    if (kpi_OSMetaClass_postModLoad(mod) || !ready) return false;
    if (clients) {
        if (auto *uc = clone_vtable(kpi_vtable_IOUserClient, kpi::kVtableSlotsIOUserClient)) {
            state->clientBaseDtor = reinterpret_cast<void (*)(void *)>(uc[kpi::kSlotDtorD1]);
            set_vslot(uc, kpi::kSlotDtorD1, client_dtor_d1);
            set_vslot(uc, kpi::kSlotDtorD0, client_dtor_d0);
            set_vslot(uc, kpi::kSlotGetMetaClass, client_meta);
            set_vslot(uc, kpi::kSlotUCClientClose, client_close);
            set_vslot(uc, kpi::kSlotUCClientMemoryForType, client_memory);
            uc[-1] = reinterpret_cast<uintptr_t>(state);
            state->clientMethods = uc;
        }
    }
    auto *methods = clone_vtable(kpi_vtable_IOService, kpi::kVtableSlotsIOService);
    if (!methods) return false;
    set_vslot(methods, kpi::kSlotDtorD1, permanent);
    set_vslot(methods, kpi::kSlotDtorD0, permanent);
    set_vslot(methods, kpi::kSlotGetMetaClass, meta);
    set_vslot(methods, kpi::kSlotMatchPropertyTableScore, scored);
    set_vslot(methods, kpi::kSlotMatchPropertyTable, matches);
    set_vslot(methods, kpi::kSlotNewUserClient5, new_client5);
    set_vslot(methods, kpi::kSlotNewUserClient4, new_client4);
    methods[-1] = reinterpret_cast<uintptr_t>(state);
    state->methods = methods;
    return true;
}

OSArray *bar_array(State *state, uint8_t fn) {
    auto *list = kpi_OSArray_withCapacity(6);
    if (!list) return nullptr;
    for (unsigned i = 0; i < state->barCount; ++i) {
        const auto &bar = state->bars[i];
        if (bar.function != fn || !bar.size || !bar.address) continue;
        auto *entry = kpi_OSDictionary_withCapacity(5);
        if (!entry) continue;
        auto num = [entry](const char *key, uint64_t v) {
            auto *n = kpi_OSNumber_withNumber(v, 64);
            if (!n) return;
            kpi_OSDictionary_setObject(entry, key, n);
            kpi_OSObject_release(n);
        };
        num("index", bar.index);
        num("pci-address", bar.address);
        num("cpu-address", kWinCpu + (bar.address - kWinPci));
        num("size", bar.size);
        num("flags", (bar.wide ? 1u : 0u) | (bar.prefetch ? 2u : 0u));
        kpi_OSArray_setObject(list, reinterpret_cast<OSObject *>(entry));
        kpi_OSObject_release(reinterpret_cast<OSObject *>(entry));
    }
    return list;
}

IOService *publish(State *state, const Function &f, uint8_t gen, uint8_t width) {
    auto *resources = kpi_IOService_getResourceService();
    if (!resources || !prepare_class(state)) return nullptr;
    constexpr unsigned bytes = 0x180;
    auto *dev = static_cast<IOService *>(kpi_IOMallocData(bytes));
    if (!dev) return nullptr;
    mem_zero(dev, bytes);
    kpi_IOService_ctor(dev, state->pci.as_meta());
    install_vptr(dev, state->methods);
    kpi_OSMetaClass_instanceConstructed(state->pci.as_meta());
    if (!kpi_IOService_init(dev, nullptr)) return nullptr;
    char name[16];
    pci_name(name, f.id);
    kpi_IORegistryEntry_setName(dev, name, nullptr);
    kpi_IORegistryEntry_setPropStr(dev, "IOClass", "PectinPCIe1Device");
    kpi_IORegistryEntry_setPropStr(dev, "IOUserClientClass", "PectinPCIe1UserClient");
    kpi_IORegistryEntry_setPropStr(dev, "name", name);
    const uint32_t code = f.classRevision >> 8;
    data(dev, "class-code", &code, sizeof code);
    auto id = [dev](const char *key, uint64_t value) { data(dev, key, &value, sizeof value); };
    id("vendor-id", f.id & 0xffff);
    id("device-id", f.id >> 16);
    id("revision-id", f.classRevision & 255);
    if (present(f.subsystem)) {
        id("subsystem-vendor-id", f.subsystem & 0xffff);
        id("subsystem-id", f.subsystem >> 16);
    }
    // Same layout as PCIe Link Status: speed in bits 3:0, width in 9:4.
    kpi_IORegistryEntry_setPropU64(dev, "IOPCIExpressLinkStatus", uint64_t(gen) | (uint64_t(width) << 4), 32);
    data(dev, "AAPL,slot-name", "Slot-1", sizeof("Slot-1"));
    if (auto *bars = bar_array(state, f.fn)) {
        kpi_IORegistryEntry_setPropObj(dev, "PectinBARs", reinterpret_cast<OSObject *>(bars));
        kpi_OSObject_release(reinterpret_cast<OSObject *>(bars));
    }
    if (!kpi_IOService_attach(dev, resources) || !kpi_IOService_start(dev, resources)) return nullptr;
    kpi_IOService_registerService(dev, 0);
    return dev;
}

void size_bars(State *state, MmioRegion &rc, uint8_t fn) {
    for (uint8_t i = 0; i < 6 && state->barCount < kMaxBars; ++i) {
        const uint16_t off = uint16_t(0x10 + i * 4);
        const uint32_t original = cfg_rd(rc, fn, off);
        cfg_wr(rc, fn, off, 0xFFFFFFFFu);
        const uint32_t low = cfg_rd(rc, fn, off);
        cfg_wr(rc, fn, off, original);
        uint32_t high = 0;
        const bool wide = !(original & 1) && ((original >> 1) & 3) == 2 && i < 5;
        if (wide) {
            const uint32_t upper = cfg_rd(rc, fn, off + 4);
            cfg_wr(rc, fn, off + 4, 0xFFFFFFFFu);
            high = cfg_rd(rc, fn, off + 4);
            cfg_wr(rc, fn, off + 4, upper);
        }
        const auto bar = platform::pcie::decode_bar(fn, i, original, low, high);
        if (bar.size) state->bars[state->barCount++] = bar;
        if (wide) ++i;
    }
}

void write_bars(State *state, MmioRegion &rc) {
    for (unsigned i = 0; i < state->barCount; ++i) {
        const auto &bar = state->bars[i];
        if (!bar.address) continue;
        const uint16_t off = uint16_t(0x10 + bar.index * 4);
        const uint32_t flags = cfg_rd(rc, bar.function, off) & 0xFu;
        cfg_wr(rc, bar.function, off, uint32_t(bar.address) | flags);
        if (bar.wide) cfg_wr(rc, bar.function, off + 4, uint32_t(bar.address >> 32));
    }
}

// Display controllers: prove the CPU can reach the device by reading a few
// registers and copying the option ROM into the registry. An AMD GPU that
// the firmware left unposted is then initialized by running its VBIOS
// ASIC_Init table, as amdgpu does on hosts without an x86 option ROM.
constexpr unsigned kRomMax = 256u << 10;

// AMD GCN register offsets (dword index), from amdgpu's VI headers.
constexpr uint32_t kMmIndex = 0x0;          // mmMM_INDEX
constexpr uint32_t kMmData = 0x1;           // mmMM_DATA
constexpr uint32_t kConfigMemsize = 0x150a; // mmCONFIG_MEMSIZE, MiB
constexpr uint32_t kGrbmStatus = 0x2004;    // mmGRBM_STATUS
constexpr uint32_t kBiosScratch0 = 0x5c9;   // mmBIOS_SCRATCH_0
constexpr uint32_t kAsicInitComplete = 0x200; // ATOM_S7_ASIC_INIT_COMPLETE_MASK in BIOS_SCRATCH_7

struct Regs {
    MmioRegion mmio;
    uint32_t size;
};
// amdgpu_device_rreg/wreg: direct inside the BAR, else through MM_INDEX/MM_DATA.
uint32_t gpu_rd(void *cookie, uint32_t reg) {
    auto *r = static_cast<Regs *>(cookie);
    const uint64_t off = uint64_t(reg) * 4;
    if (off + 4 <= r->size) return r->mmio.rd32(uint32_t(off));
    r->mmio.wr32(kMmIndex * 4, uint32_t(off));
    return r->mmio.rd32(kMmData * 4);
}
void gpu_wr(void *cookie, uint32_t reg, uint32_t value) {
    auto *r = static_cast<Regs *>(cookie);
    const uint64_t off = uint64_t(reg) * 4;
    if (off + 4 <= r->size) return r->mmio.wr32(uint32_t(off), value);
    r->mmio.wr32(kMmIndex * 4, uint32_t(off));
    r->mmio.wr32(kMmData * 4, value);
}

// Copies the option ROM image to the heap and publishes it as PectinVBIOS.
// Returns the copy (caller frees `*length` bytes) or nullptr.
uint32_t *read_rom(MmioRegion &rc, const Function &f, IOService *dev, uint64_t next, uint32_t *length) {
    *length = 0;
    // Expansion ROM BAR (PCI 3.0 section 6.2.5.2).
    const uint32_t original = cfg_rd(rc, f.fn, 0x30);
    cfg_wr(rc, f.fn, 0x30, 0xFFFFF800u);
    const uint32_t mask = cfg_rd(rc, f.fn, 0x30) & 0xFFFFF800u;
    cfg_wr(rc, f.fn, 0x30, original);
    if (!mask || !next) {
        klog("[pectin:pci] 01:00.%u has no option ROM BAR\n", f.fn);
        return nullptr;
    }
    const uint64_t size = uint64_t(~mask) + 1;
    const uint64_t base = (next + size - 1) & ~(size - 1);
    if (base + size - 1 > kWinLimit) return nullptr;
    cfg_wr(rc, f.fn, 0x30, uint32_t(base) | 1u);
    MmioRegion rom;
    uint32_t *bytes = nullptr;
    const uint32_t window = size < kRomMax ? uint32_t(size) : kRomMax;
    if (rom.map(kWinCpu + (base - kWinPci), window)) {
        const uint32_t head = rom.rd32(0);
        const uint32_t image = (head & 0xffff) == 0xaa55 ? ((head >> 16) & 0xff) * 512u : 0;
        char sig[11] = {};
        for (unsigned i = 0; i < 12 && image; i += 4) {
            const uint32_t w = rom.rd32(0x30 + i);
            for (unsigned b = 0; b < 4 && i + b < 10; ++b) sig[i + b] = char(w >> (8 * b));
        }
        // Device memory faults on unaligned loads, so assemble words from aligned reads.
        auto byte = [&rom](uint32_t off) { return (rom.rd32(off & ~3u) >> (8 * (off & 3))) & 0xffu; };
        auto word = [&byte](uint32_t off) {
            return byte(off) | byte(off + 1) << 8 | byte(off + 2) << 16 | byte(off + 3) << 24;
        };
        const uint32_t header = image ? (byte(0x48) | byte(0x49) << 8) : 0;
        const uint32_t magic = header && header + 8 <= window ? word(header + 4) : 0;
        klog("[pectin:pci] 01:00.%u ROM pci=0x%llx size=0x%llx signature=0x%04x image=%u bytes id='%s' "
             "atom=%s\n", f.fn, (unsigned long long)base, (unsigned long long)size, head & 0xffff, image, sig,
             magic == 0x4d4f5441u ? "yes" : "no");
        const uint32_t copy = image && image <= window ? image : 0;
        bytes = copy ? static_cast<uint32_t *>(kpi_IOMallocData(copy)) : nullptr;
        if (bytes) {
            for (uint32_t i = 0; i < copy; i += 4) bytes[i / 4] = rom.rd32(i);
            data(dev, "PectinVBIOS", bytes, copy);
            *length = copy;
        }
    }
    cfg_wr(rc, f.fn, 0x30, original & ~1u);
    return bytes;
}

// Writes and reads back a pattern 1 MiB into the VRAM aperture (BAR0),
// restoring the original contents. Returns the number of mismatched words.
unsigned vram_check(const platform::pcie::Bar &aperture) {
    constexpr uint32_t kOffset = 1u << 20, kWords = 1024;
    if (aperture.size < kOffset + kWords * 4) return kWords;
    MmioRegion vram;
    if (!vram.map(kWinCpu + (aperture.address - kWinPci) + kOffset, kWords * 4)) return kWords;
    auto pattern = [](uint32_t i) { return (i * 0x9E3779B1u) ^ 0xA5A55A5Au; };
    unsigned bad = 0;
    for (uint32_t i = 0; i < kWords; i += 256) {
        uint32_t saved[256];
        for (uint32_t j = 0; j < 256; ++j) saved[j] = vram.rd32((i + j) * 4);
        for (uint32_t j = 0; j < 256; ++j) vram.wr32((i + j) * 4, pattern(i + j));
        for (uint32_t j = 0; j < 256; ++j) bad += vram.rd32((i + j) * 4) != pattern(i + j);
        for (uint32_t j = 0; j < 256; ++j) vram.wr32((i + j) * 4, saved[j]);
    }
    return bad;
}

void post_amd(State *state, const Function &f, IOService *dev, Regs &regs, const uint8_t *rom, uint32_t length) {
    const atom::Card card{&regs, gpu_rd, gpu_wr};
    atom::Context *ctx = atom::parse(card, rom, length);
    if (!ctx) {
        klog("[pectin:pci] 01:00.%u VBIOS is not a usable AtomBIOS image\n", f.fn);
        return;
    }
    uint32_t sclk = 0, mclk = 0;
    atom::default_clocks(ctx, &sclk, &mclk);
    klog("[pectin:pci] 01:00.%u running ASIC_Init: default sclk %u MHz, mclk %u MHz\n", f.fn, sclk / 100,
         mclk / 100);
    const uint64_t started = now_usec();
    const int result = atom::asic_init(ctx);
    const uint64_t elapsed = now_usec() - started;
    const uint32_t memsize = gpu_rd(&regs, kConfigMemsize);
    const uint32_t scratch7 = gpu_rd(&regs, kBiosScratch0 + 7);
    klog("[pectin:pci] 01:00.%u ASIC_Init %s (result %d) in %llu ms: %u tables, %u problems; "
         "CONFIG_MEMSIZE=0x%08x (%u MiB) GRBM_STATUS=0x%08x BIOS_SCRATCH_7=0x%08x%s\n", f.fn,
         result ? "failed" : "finished", result, (unsigned long long)(elapsed / 1000), atom::tables_run(ctx),
         atom::errors(ctx), memsize, memsize, gpu_rd(&regs, kGrbmStatus), scratch7,
         scratch7 & kAsicInitComplete ? " init-complete" : "");
    atom::destroy(ctx);
    kpi_IORegistryEntry_setPropU64(dev, "PectinVRAMMiB", memsize, 32);
    kpi_IORegistryEntry_setPropU64(dev, "PectinAsicInitResult", uint64_t(uint32_t(result)), 32);
    if (result || !memsize || memsize == 0xffffffffu) return;

    const platform::pcie::Bar *aperture = nullptr;
    for (unsigned i = 0; i < state->barCount; ++i) {
        const auto &bar = state->bars[i];
        if (bar.function == f.fn && bar.address && bar.prefetch && (!aperture || bar.size > aperture->size))
            aperture = &bar;
    }
    if (!aperture) return;
    const unsigned bad = vram_check(*aperture);
    klog("[pectin:pci] 01:00.%u VRAM check through BAR%u: %s (%u of 1024 words wrong)\n", f.fn, aperture->index,
         bad ? "FAILED" : "ok", bad);
    kpi_IORegistryEntry_setPropU64(dev, "PectinVRAMCheckErrors", bad, 32);
}

void probe_display(State *state, MmioRegion &rc, const Function &f, IOService *dev, uint64_t next) {
    uint32_t length = 0;
    uint32_t *rom = read_rom(rc, f, dev, next, &length);

    const platform::pcie::Bar *bar5 = nullptr;
    for (unsigned i = 0; i < state->barCount; ++i) {
        const auto &bar = state->bars[i];
        // AMD GCN: registers are the 256 KiB non-prefetchable BAR5.
        if (bar.function == f.fn && bar.address && !bar.prefetch && bar.size >= (256u << 10)) bar5 = &bar;
    }
    Regs regs;
    regs.size = bar5 ? uint32_t(bar5->size) : 0;
    if (bar5 && (f.id & 0xffff) == 0x1002 && regs.mmio.map(kWinCpu + (bar5->address - kWinPci), regs.size)) {
        const uint32_t memsize = gpu_rd(&regs, kConfigMemsize);
        const uint32_t grbm = gpu_rd(&regs, kGrbmStatus);
        const uint32_t scratch = gpu_rd(&regs, kBiosScratch0);
        klog("[pectin:pci] 01:00.%u MMIO BAR%u: CONFIG_MEMSIZE=0x%08x (%u MiB) GRBM_STATUS=0x%08x "
             "BIOS_SCRATCH_0=0x%08x\n", f.fn, bar5->index, memsize, memsize, grbm, scratch);
        kpi_IORegistryEntry_setPropU64(dev, "PectinVRAMMiB", memsize, 32);
        kpi_IORegistryEntry_setPropU64(dev, "PectinGRBMStatus", grbm, 32);
        // amdgpu_device_need_post(): a posted ASIC reports its memory size.
        uint32_t post = 1;
        kpi_PE_parse_boot_argn("pectin_gpu_post", &post, sizeof post);
        if ((!memsize || memsize == 0xffffffffu) && rom && post)
            post_amd(state, f, dev, regs, reinterpret_cast<const uint8_t *>(rom), length);
        else if (!post)
            klog("[pectin:pci] 01:00.%u ASIC_Init skipped (pectin_gpu_post=0)\n", f.fn);
        // A posted card gets the compute service (pectin_polaris=0 leaves it out).
        const uint32_t posted = gpu_rd(&regs, kConfigMemsize);
        uint32_t accel = 1;
        kpi_PE_parse_boot_argn("pectin_polaris", &accel, sizeof accel);
        const platform::pcie::Bar *vram = nullptr;
        for (unsigned i = 0; i < state->barCount; ++i) {
            const auto &bar = state->bars[i];
            if (bar.function == f.fn && bar.address && bar.prefetch && (!vram || bar.size > vram->size)) vram = &bar;
        }
        if (accel && vram && posted && posted != 0xffffffffu)
            windfall::publish({dev, kWinCpu + (vram->address - kWinPci), vram->size, kWinCpu + (bar5->address - kWinPci),
                               regs.size, posted, uint16_t(f.id >> 16), uint8_t(f.classRevision), f.subsystem,
                               nullptr, 0, 0, 0});
    }
    if (rom) kpi_IOFreeData(rom, length);
}
} // namespace

unsigned publish_pcie1(MmioRegion &rc, uint8_t link_gen, uint8_t link_width) noexcept {
    // Called once per boot from register_nvme(). Published nubs keep the state alive.
    auto *state = static_cast<State *>(kpi_IOMallocData(sizeof(State)));
    if (!state) return 0;
    mem_zero(state, sizeof(State));

    const uint32_t id0 = cfg_rd(rc, 0, 0x00);
    if (!present(id0)) return 0;
    const bool multi = (cfg_rd(rc, 0, 0x0C) >> 16) & 0x80u;
    for (uint8_t fn = 0; fn < (multi ? kMaxFunctions : 1u); ++fn) {
        const uint32_t id = cfg_rd(rc, fn, 0x00);
        if (!present(id)) continue;
        // Header type 0 only; a switch or bridge behind the port is not handled yet.
        if (((cfg_rd(rc, fn, 0x0C) >> 16) & 0x7Fu) != 0) {
            klog("[pectin:pci] PCIe1 01:00.%u id=0x%08x is a bridge; skipped\n", fn, id);
            continue;
        }
        // Decode off while sizing.
        cfg_wr(rc, fn, 0x04, cfg_rd(rc, fn, 0x04) & ~0x7u & 0xFFFFu);
        auto &f = state->functions[state->count++];
        f = {fn, id, cfg_rd(rc, fn, 0x08), cfg_rd(rc, fn, 0x2C), nullptr};
        size_bars(state, rc, fn);
    }
    if (!state->count) return 0;

    // Open the root port's non-prefetchable window over all of window 0 and
    // leave its prefetchable window closed; prefetchable BARs use it too.
    rc.wr32(0x20, platform::pcie::bridge_memory_window(kWinPci, kWinLimit));
    rc.wr32(0x24, 0x0000FFF0u);
    rc.wr32(0x28, 0);
    rc.wr32(0x2C, 0);

    const uint64_t end = platform::pcie::assign_bars(state->bars, state->barCount, kWinPci, kWinLimit);
    if (!end && state->barCount) klog("[pectin:pci] PCIe1 BARs do not fit in the 2 GiB window\n");
    write_bars(state, rc);

    for (unsigned i = 0; i < state->count; ++i) {
        auto &f = state->functions[i];
        // Memory decode. Bus mastering only for an AMD GPU, whose accelerator gives it host
        // memory through its GART (PectinPolarisAccelerator HOSTALLOC).
        const bool amdGpu = (f.id & 0xFFFFu) == 0x1002u && (f.classRevision >> 24) == 0x03;
        if (end) cfg_wr(rc, f.fn, 0x04, (cfg_rd(rc, f.fn, 0x04) & 0xFFFFu & ~0x7u) | (amdGpu ? 0x6u : 0x2u));
        for (unsigned b = 0; b < state->barCount; ++b) {
            const auto &bar = state->bars[b];
            if (bar.function == f.fn && bar.address)
                klog("[pectin:pci] PCIe1 01:00.%u BAR%u pci=0x%llx cpu=0x%llx size=0x%llx%s%s\n", f.fn, bar.index,
                     (unsigned long long)bar.address, (unsigned long long)(kWinCpu + bar.address - kWinPci),
                     (unsigned long long)bar.size, bar.wide ? " 64-bit" : "", bar.prefetch ? " prefetch" : "");
        }
        f.service = publish(state, f, link_gen, link_width);
        if (f.service && end && (f.classRevision >> 24) == 0x03) probe_display(state, rc, f, f.service, end);
        klog("[pectin:pci] PCIe1 01:00.%u id=0x%08x class=0x%06x Gen%u x%u %s\n", f.fn, f.id, f.classRevision >> 8,
             link_gen, link_width, f.service ? "published" : "not published");
    }
    return state->count;
}

} // namespace pectin::pci

#include "polaris_accel.hpp"
#include "platform.hpp"
#include "display_bcm2712.hpp"

namespace pectin::pci::polaris {
namespace {

// GFX8 register offsets (dword index) and packets, from amdgpu's VI headers
// (gfx_8_0_d.h, oss_3_0_d.h, vid.h); pectin-amdgpu's gfx8.cpp uses the same.
constexpr uint32_t kHdpDebug0 = 0xbcc;          // mmHDP_DEBUG0: invalidate the HDP read cache
constexpr uint32_t kHdpFlush = 0x1520;          // mmHDP_MEM_COHERENCY_FLUSH_CNTL
constexpr uint32_t kRb0Rptr = 0x21c0;           // mmCP_RB0_RPTR
constexpr uint32_t kRb0Wptr = 0x3045;           // mmCP_RB0_WPTR
constexpr uint32_t kIndirectBuffer = 0x3f, kEventWriteEop = 0x47, kNop = 0x10;
constexpr uint32_t packet3(uint32_t op, uint32_t count) { return 3u << 30 | (count & 0x3fffu) << 16 | op << 8; }
// gfx_v8_0_ring_emit_fence_gfx: flush and invalidate TC L1/L2, then write a
// 32-bit value at end of pipe.
constexpr uint32_t kEopFlush = 1u << 15 | 1u << 16 | 1u << 17 | 0x14u | 5u << 8;

constexpr IOReturn kIOReturnTimeout = static_cast<IOReturn>(0xe00002d6U); // IOReturn.h
constexpr unsigned kSvcBytes = 0x400, kClientBytes = 0x200;
constexpr unsigned kClientRoot = 0x1f8; // after the IOUserClient fields

// A VRAM range a client allocated (aperture offsets), kept sorted by offset.
struct Block {
    uint64_t offset, size;
    const void *owner; // the user client
};
constexpr unsigned kMaxBlocks = 4096; // every client together (WindowServer keeps hundreds of small buffers)

// Host memory a client got with HOSTALLOC: contiguous RAM the GPU reaches at its PCIe bus
// address (gfx-init maps the inbound window 1:1 with the AGP aperture).
struct Host {
    platform::DeviceDmaRegion dma;
    const void *owner; // null: free slot
};
constexpr unsigned kMaxHosts = 16;
constexpr uint64_t kHostMax = 32u << 20;

struct Accel {
    CustomMetaClass svc, client;
    uint64_t *svcMethods, *clientMethods;
    void (*clientBaseDtor)(void *);
    IOLock *lock;
    MmioRegion regs, ring, fence;
    uint64_t vramCpu, vramBytes, fbMc, clientOffset, clientBytes;
    uint64_t ringOffset, fenceOffset;
    uint32_t vramMiB, ringMask, wptr, seq;
    bool ready;
    uint32_t blockCount;
    Block *blocks; // kMaxBlocks
    Host *hosts; // kMaxHosts
};
// The kext's RW section is full: state lives on the heap, reached through
// the cloned method tables' unused type slot.
Accel *owner(const void *self) { return reinterpret_cast<Accel *>((*static_cast<const uint64_t *const *>(self))[-1]); }
uint8_t &is_root(void *self) { return static_cast<uint8_t *>(self)[kClientRoot]; }

uint32_t rd(Accel *a, uint32_t reg) { return a->regs.rd32(reg * 4); }
void wr(Accel *a, uint32_t reg, uint32_t v) { a->regs.wr32(reg * 4, v); }
uint32_t fence_value(Accel *a) {
    wr(a, kHdpDebug0, 1);
    (void)rd(a, kHdpDebug0);
    return a->fence.rd32(0);
}

OSObject *no_factory(const OSMetaClass *) { return nullptr; }
void permanent(void *) {}
const OSMetaClass *svc_meta(const void *self) { return owner(self)->svc.as_meta(); }
const OSMetaClass *client_meta(const void *self) { return owner(self)->client.as_meta(); }
void client_dtor_d1(void *self) {
    if (auto *base = owner(self)->clientBaseDtor) base(self);
}
void client_dtor_d0(void *self) {
    client_dtor_d1(self);
    kpi_IOFreeData(self, kClientBytes);
}
// VRAM the VBIOS may keep for itself at the top (ATOM firmware scratch).
constexpr uint64_t kTopReserve = 16u << 20;
// First fit in the client area, or with `high` in the VRAM above the CPU's
// aperture (GPU-only); 64 KiB granules.
IOReturn alloc(Accel *a, const void *client, uint64_t bytes, bool high, uint64_t *offset) {
    const uint64_t size = (bytes + 0xffff) & ~uint64_t(0xffff);
    const uint64_t vramEnd = uint64_t(a->vramMiB) << 20;
    const uint64_t lo = high ? a->vramBytes : a->clientOffset;
    const uint64_t hi = high ? (vramEnd > lo + kTopReserve ? vramEnd - kTopReserve : lo) : lo + a->clientBytes;
    if (!bytes || size > hi - lo || a->blockCount == kMaxBlocks) return kIOReturnNoMemory;
    uint64_t at = lo;
    unsigned i = 0;
    while (i < a->blockCount && a->blocks[i].offset < lo) ++i;
    for (; i < a->blockCount && a->blocks[i].offset < hi && a->blocks[i].offset - at < size; ++i)
        at = a->blocks[i].offset + a->blocks[i].size;
    if (hi - at < size) return kIOReturnNoMemory;
    for (unsigned j = a->blockCount++; j > i; --j) a->blocks[j] = a->blocks[j - 1];
    a->blocks[i] = {at, size, client};
    *offset = at;
    return kIOReturnSuccess;
}
// Frees the client's block at offset, or with all, every block it holds.
void release(Accel *a, const void *client, uint64_t offset, bool all) {
    unsigned kept = 0;
    for (unsigned i = 0; i < a->blockCount; ++i)
        if (a->blocks[i].owner != client || (!all && a->blocks[i].offset != offset)) a->blocks[kept++] = a->blocks[i];
    a->blockCount = kept;
}

// The RAM is never given back: once a client has mapped it uncached, macOS
// reusing those pages hung the Pi (round 26). A freed slot keeps its region
// for the next HOSTALLOC that fits, cleared first (no data between clients).
void host_free(Host &h) { h.owner = nullptr; }
// HOSTALLOC: out[0] GPU (bus) address, out[1] index (clientMemoryForType index + 1 maps it).
IOReturn host_alloc(Accel *a, const void *client, uint64_t bytes, uint64_t *out) {
    if (!a->hosts || !bytes || bytes > kHostMax) return kIOReturnBadArgument;
    const uint64_t size = (bytes + 0xffff) & ~uint64_t(0xffff);
    unsigned pick = kMaxHosts;
    for (unsigned i = 0; i < kMaxHosts; ++i) {
        const Host &h = a->hosts[i];
        if (h.owner) continue;
        if (h.dma.size_bytes >= size) { // a kept region that fits
            pick = i;
            break;
        }
        if (!h.dma.desc && pick == kMaxHosts) pick = i;
    }
    if (pick == kMaxHosts) return kIOReturnNoMemory;
    Host &h = a->hosts[pick];
    if (!h.dma.desc) {
        if (!h.dma.alloc(size, 0x10000)) return kIOReturnNoMemory; // zeroed
    } else {
        void *p = kpi_IOBufferMemoryDescriptor_getBytesNoCopy(h.dma.desc);
        mem_zero(p, h.dma.size_bytes);
        cpu_cache_clean_inv(p, h.dma.size_bytes);
        __asm__ volatile("dsb sy" ::: "memory");
    }
    h.owner = client;
    out[0] = platform::phys_to_bcm2712_dma(h.dma.phys);
    out[1] = pick;
    return kIOReturnSuccess;
}

IOReturn client_close(void *self) {
    Accel *a = owner(self);
    kpi_IOLockLock(a->lock);
    release(a, self, 0, true);
    for (unsigned i = 0; a->hosts && i < kMaxHosts; ++i)
        if (a->hosts[i].owner == self) host_free(a->hosts[i]);
    kpi_IOLockUnlock(a->lock);
    kpi_IOService_terminate(static_cast<IOService *>(self), 0);
    return kIOReturnSuccess;
}
IOReturn client_memory(void *self, uint32_t type, IOOptionBits *options, IOMemoryDescriptor **memory) {
    Accel *a = owner(self);
    const bool cached = type & 0x100u; // host memory only: a cacheable mapping (the client cleans)
    type &= ~0x100u;
    if (!memory || type > kMaxHosts || (cached && !type)) return kIOReturnBadArgument;
    uint64_t phys = a->vramCpu, bytes = a->vramBytes;
    if (type) { // host memory from HOSTALLOC, index type - 1
        if (!a->hosts || a->hosts[type - 1].owner != self) return kIOReturnBadArgument;
        const Host &h = a->hosts[type - 1];
        phys = h.dma.phys;
        bytes = h.dma.size_bytes;
    }
    auto *md = kpi_IOMemoryDescriptor_withPhysicalAddress(phys, bytes, kIODirectionInOut);
    if (!md) return kIOReturnNoMemory;
    *memory = md;
    if (options) *options = cached ? 0u : 0x400u; // kIOMapDefaultCache / kIOMapWriteCombineCache
    return kIOReturnSuccess;
}

bool map(Accel *a, MmioRegion &r, uint64_t &mapped, uint64_t offset, uint32_t bytes) {
    if (offset + bytes > a->vramBytes || (offset & 3)) return false;
    if (r.valid() && mapped == offset) return true;
    if (!r.map(a->vramCpu + offset, bytes)) return false;
    mapped = offset;
    return true;
}

IOReturn handoff(Accel *a, const uint64_t *in) {
    const uint64_t dwords = in[1];
    if (!dwords || dwords > (1u << 16) || (dwords & (dwords - 1)) || in[2] >= dwords) return kIOReturnBadArgument;
    a->ready = false;
    if (!map(a, a->ring, a->ringOffset, in[0], uint32_t(dwords * 4)) || !map(a, a->fence, a->fenceOffset, in[3], 4))
        return kIOReturnBadArgument;
    a->ringMask = uint32_t(dwords - 1);
    a->wptr = uint32_t(in[2]);
    a->seq = uint32_t(in[4]);
    a->fbMc = in[5];
    a->clientOffset = in[6];
    a->clientBytes = in[7];
    a->blockCount = 0; // a new GPU start: earlier allocations are gone
    a->ready = true;
    return kIOReturnSuccess;
}

// One INDIRECT_BUFFER and an end-of-pipe fence, padded to 8 dwords as amdgpu does.
IOReturn submit(Accel *a, uint64_t ib, uint64_t dwords, uint64_t *seq) {
    if (!dwords || dwords > 0xfffff || (ib & 3)) return kIOReturnBadArgument;
    const uint32_t used = (a->wptr - rd(a, kRb0Rptr)) & a->ringMask;
    if (a->ringMask - used < 16) return kIOReturnBusy;
    auto emit = [a](uint32_t v) { a->ring.wr32((a->wptr++ & a->ringMask) * 4, v); };
    emit(packet3(kIndirectBuffer, 2));
    emit(uint32_t(ib));
    emit(uint32_t(ib >> 32) & 0xffff);
    emit(uint32_t(dwords)); // VMID 0
    const uint64_t fence = a->fbMc + a->fenceOffset;
    emit(packet3(kEventWriteEop, 4));
    emit(kEopFlush);
    emit(uint32_t(fence));
    emit((uint32_t(fence >> 32) & 0xffff) | 1u << 29); // DATA_SEL 1: 32-bit value
    emit(*seq = ++a->seq);
    emit(0);
    while (a->wptr & 7) emit(packet3(kNop, 0x3fff));
    // The client wrote the IB through the BAR: drain the HDP before the CP reads it.
    wr(a, kHdpFlush, 1);
    (void)rd(a, kHdpFlush);
    wr(a, kRb0Wptr, a->wptr & a->ringMask);
    return kIOReturnSuccess;
}

IOReturn wait(Accel *a, uint32_t seq, uint64_t timeoutUs, uint64_t *last) {
    for (uint64_t waited = 0;; waited += 50) {
        *last = fence_value(a);
        if (int32_t(*last - seq) >= 0) return kIOReturnSuccess;
        if (waited >= timeoutUs) return kIOReturnTimeout;
        if (waited < 2000) kpi_IODelay(50);
        else {
            kpi_IOSleep(1);
            waited += 950;
        }
    }
}

IOReturn client_method(void *self, uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *,
                       OSObject *, void *) {
    Accel *a = owner(self);
    static constexpr uint8_t kIn[] = {0, 2, 2, 8, 1, 1, 1, 1, 0}, kOut[] = {7, 1, 1, 0, 1, 0, 2, 0, 4};
    if (!args || selector > 8 || args->scalarInputCount < kIn[selector] ||
        (kOut[selector] && (!args->scalarOutput || args->scalarOutputCount < kOut[selector])))
        return kIOReturnBadArgument;
    const uint64_t *in = args->scalarInput;
    uint64_t *out = args->scalarOutput;
    if ((selector == 3 || selector == 8) && !is_root(self)) return kIOReturnNotPrivileged;
    if (selector == 8) { // the Pi's scanout, for a mirror that reads it over PCIe
        display::ScanoutView v{};
        if (!display::scanout_view(v)) return kIOReturnNotReady;
        out[0] = platform::phys_to_bcm2712_dma(v.phys), out[1] = v.width | uint64_t(v.height) << 32, out[2] = v.pitch, out[3] = v.flip;
        if (args->scalarOutputCount >= 7) { // and the hardware cursor
            out[4] = v.cursor ? platform::phys_to_bcm2712_dma(v.cursor) : 0;
            out[5] = uint32_t(v.cursor_x) | uint64_t(uint32_t(v.cursor_y)) << 32;
            out[6] = v.cursor_w | uint64_t(v.cursor_h) << 16 | uint64_t(v.cursor_pitch) << 32;
            args->scalarOutputCount = 7;
        } else {
            args->scalarOutputCount = 4;
        }
        return kIOReturnSuccess;
    }
    if (selector && selector != 3 && !a->ready) return kIOReturnNotReady;
    args->scalarOutputCount = kOut[selector];
    if (selector == 2) return wait(a, uint32_t(in[0]), in[1], out); // no lock: reads only
    kpi_IOLockLock(a->lock);
    IOReturn r = kIOReturnSuccess;
    if (selector == 0) {
        const uint64_t info[7] = {a->ready, a->vramBytes, a->vramMiB, a->fbMc,
                                  a->clientOffset, a->clientBytes, a->ready ? fence_value(a) : 0};
        for (unsigned i = 0; i < 7; ++i) out[i] = info[i];
    } else if (selector == 1) {
        r = submit(a, in[0], in[1], out);
    } else if (selector == 4) {
        r = alloc(a, self, in[0], args->scalarInputCount > 1 && (in[1] & 1), out);
    } else if (selector == 5) {
        release(a, self, in[0], false);
    } else if (selector == 6) {
        r = host_alloc(a, self, in[0], out);
    } else if (selector == 7) {
        if (in[0] < kMaxHosts && a->hosts && a->hosts[in[0]].owner == self) host_free(a->hosts[in[0]]);
    } else {
        r = handoff(a, in);
    }
    kpi_IOLockUnlock(a->lock);
    return r;
}

IOReturn new_client5(void *self, task_t task, void *security, uint32_t type, OSDictionary *props,
                     IOUserClient **handler) {
    Accel *a = owner(self);
    if (!handler) return kIOReturnBadArgument;
    auto *client = static_cast<IOService *>(kpi_IOMallocData(kClientBytes));
    if (!client) return kIOReturnNoMemory;
    mem_zero(client, kClientBytes);
    kpi_IOUserClient_ctor(client, a->client.as_meta());
    install_vptr(client, a->clientMethods);
    kpi_OSMetaClass_instanceConstructed(a->client.as_meta());
    is_root(client) = kpi_IOUserClient_clientHasPrivilege(security, "root") == kIOReturnSuccess;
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

// Marketing name by PCI device and revision, from libdrm's amdgpu.ids (MIT),
// for Polaris 11 (0x67ef, 0x67ff) and Polaris 10/20/30 (0x67df, 0x6fdf):
// the parts this driver brings up. Others get amdgpu's default name.
constexpr const char *kSuffix[] = {"RX Graphics",    "RX 460 Graphics", "Pro Series",     "RX Series",      "RX 560 Series",
                                   "RX 560X",        "550 Series",      "Pro 465",        "RX 550 Series",  "Graphics",
                                   "Pro 580X",       "RX 580 Series",   "RX 570 Series",  "RX 480 Graphics", "RX 470 Graphics",
                                   "RX 470 Series",  "RX 590 Series",   "RX P30PH",       "RX 590 GME",     "RX 580 2048SP"};
constexpr uint16_t kDevice[] = {0x67ef, 0x67ff, 0x67df, 0x6fdf};
constexpr uint8_t kName[][2] = { // revision, device index << 5 | suffix index
    {0xc0, 0},  {0xc1, 1},  {0xc2, 2},  {0xc3, 3},  {0xc5, 1},  {0xc7, 0},  {0xcf, 1},  {0xe0, 4},  {0xe1, 3},
    {0xe2, 5},  {0xe3, 3},  {0xe5, 4},  {0xe7, 4},  {0xef, 6},  {0xff, 1},  {0xc0, 39}, {0xc1, 36}, {0xcf, 36},
    {0xef, 36}, {0xff, 40}, {0xc0, 74}, {0xc1, 75}, {0xc2, 76}, {0xc3, 75}, {0xc4, 77}, {0xc5, 78}, {0xc6, 76},
    {0xc7, 77}, {0xcf, 78}, {0xd7, 78}, {0xe0, 79}, {0xe1, 80}, {0xe3, 67}, {0xe7, 75}, {0xeb, 74}, {0xef, 76},
    {0xf7, 81}, {0xff, 79}, {0xe7, 114}, {0xef, 115}};
void model_name(char *out, uint16_t device, uint8_t revision) {
    const char *suffix = kSuffix[9];
    for (const auto &n : kName)
        if (n[0] == revision && device == kDevice[n[1] >> 5]) suffix = kSuffix[n[1] & 0x1f];
    const char *prefix = "AMD Radeon ";
    while (*prefix) *out++ = *prefix++;
    while ((*out++ = *suffix++)) {}
}

bool prepare(Accel *a, bool gpu) {
    auto *mod = kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    if (!mod) return false;
    const bool ok = a->svc.init("PectinPolarisAccelerator", gpu ? &kpi_gMetaClass_IOGPU : &kpi_gMetaClass_IOAccelerator,
                                kSvcBytes, no_factory) &&
                    a->client.init("PectinPolarisUserClient", &kpi_gMetaClass_IOUserClient, kClientBytes, no_factory);
    if (kpi_OSMetaClass_postModLoad(mod) || !ok) return false;
    auto *uc = clone_vtable(kpi_vtable_IOUserClient, kpi::kVtableSlotsIOUserClient);
    auto *sm = gpu ? clone_vtable(kpi_vtable_IOGPU, kpi::kVtableSlotsIOGPU)
                   : clone_vtable(kpi_vtable_IOAccelerator, kpi::kVtableSlotsIOAccelerator);
    if (!uc || !sm) return false;
    a->clientBaseDtor = reinterpret_cast<void (*)(void *)>(uc[kpi::kSlotDtorD1]);
    set_vslot(uc, kpi::kSlotDtorD1, client_dtor_d1);
    set_vslot(uc, kpi::kSlotDtorD0, client_dtor_d0);
    set_vslot(uc, kpi::kSlotGetMetaClass, client_meta);
    set_vslot(uc, kpi::kSlotUCClientClose, client_close);
    set_vslot(uc, kpi::kSlotUCClientMemoryForType, client_memory);
    set_vslot(uc, kpi::kSlotUCExternalMethod, client_method);
    set_vslot(sm, kpi::kSlotDtorD1, permanent);
    set_vslot(sm, kpi::kSlotDtorD0, permanent);
    set_vslot(sm, kpi::kSlotGetMetaClass, svc_meta);
    set_vslot(sm, kpi::kSlotNewUserClient4, new_client4);
    set_vslot(sm, kpi::kSlotNewUserClient5, new_client5);
    uc[-1] = sm[-1] = reinterpret_cast<uintptr_t>(a);
    a->clientMethods = uc;
    a->svcMethods = sm;
    return true;
}

} // namespace

void publish(IOService *nub, uint64_t vramCpu, uint64_t vramBytes, uint64_t regsCpu, uint32_t regsBytes,
             uint32_t vramMiB, uint16_t device, uint8_t revision) noexcept {
    auto *a = static_cast<Accel *>(kpi_IOMallocData(sizeof(Accel)));
    if (!a) return;
    mem_zero(a, sizeof(Accel));
    // Like PectinV3DAccelerator: an IOGPU when IOGPUFamily is available.
    const bool gpu = !kpi_OSKextLoadKextWithIdentifier("com.apple.iokit.IOGPUFamily") &&
                     *reinterpret_cast<const volatile uint64_t *>(&kpi_gMetaClass_IOGPU);
    a->lock = kpi_IOLockAlloc();
    a->blocks = static_cast<Block *>(kpi_IOMallocData(kMaxBlocks * sizeof(Block)));
    a->hosts = static_cast<Host *>(kpi_IOMallocData(kMaxHosts * sizeof(Host)));
    if (a->hosts) mem_zero(a->hosts, kMaxHosts * sizeof(Host));
    // One 16 MiB region (the bundle's default) while RAM is still unfragmented:
    // after a desktop login, contiguous blocks that big were gone (round 44).
    if (a->hosts) (void)a->hosts[0].dma.alloc(16u << 20, 0x10000);
    a->vramCpu = vramCpu;
    a->vramBytes = vramBytes;
    a->vramMiB = vramMiB;
    if (!a->lock || !a->blocks || !a->regs.map(regsCpu, regsBytes) || !prepare(a, gpu)) {
        klog("[pectin:pci] PectinPolarisAccelerator not published\n");
        return;
    }
    auto *svc = static_cast<IOService *>(kpi_IOMallocData(kSvcBytes));
    if (!svc) return;
    mem_zero(svc, kSvcBytes);
    (gpu ? kpi_IOGPU_ctor : kpi_IOAccelerator_ctor)(svc, a->svc.as_meta());
    install_vptr(svc, a->svcMethods);
    kpi_OSMetaClass_instanceConstructed(a->svc.as_meta());
    if (!kpi_IOService_init(svc, nullptr)) return;
    kpi_IORegistryEntry_setName(svc, "PectinPolarisAccelerator", nullptr);
    kpi_IORegistryEntry_setPropStr(svc, "IOClass", "PectinPolarisAccelerator");
    kpi_IORegistryEntry_setPropStr(svc, "IOUserClientClass", "PectinPolarisUserClient");
    kpi_IORegistryEntry_setPropStr(svc, "IOMatchCategory", "IOAccelerator");
    // Metal loads /Library/GPUBundles/PectinPolaris.bundle for this service.
    // The device it makes is headless and removable, so it is never the
    // system default, and it is nil until pectin-amdgpu gfx-init has run.
    kpi_IORegistryEntry_setPropStr(svc, "MetalPluginName", "PectinPolaris");
    kpi_IORegistryEntry_setPropStr(svc, "MetalPluginClassName", "PectinPolarisDevice");
    // System Information: the PCI list shows the nub's model; VRAM,totalMB is
    // what it reads for a discrete GPU's memory.
    char model[40];
    model_name(model, device, revision);
    kpi_IORegistryEntry_setPropStr(svc, "model", model);
    unsigned length = 0;
    while (model[length++]) {}
    auto *value = reinterpret_cast<OSObject *>(kpi_OSData_withBytes(model, length));
    if (value) {
        kpi_IORegistryEntry_setPropObj(nub, "model", value);
        kpi_OSObject_release(value);
    }
    kpi_IORegistryEntry_setPropU64(nub, "VRAM,totalMB", vramMiB, 32);
    kpi_IORegistryEntry_setPropU64(svc, "VRAM,totalMB", vramMiB, 32);
    if (!kpi_IOService_attach(svc, nub)) return;
    (void)kpi_IOService_start(svc, nub);
    kpi_IOService_registerService(svc, 0);
    klog("[pectin:pci] PectinPolarisAccelerator published (%s)\n", gpu ? "IOGPU" : "IOAccelerator");
}

} // namespace pectin::pci::polaris

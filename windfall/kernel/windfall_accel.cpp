// SPDX-License-Identifier: MIT
// PectinPolarisAccelerator for every Windfall host. Merged from pectin's
// drivers/pci/polaris_accel.cpp (Pi 5, d3a6bc8) and macos-on-ampere's
// malum/malum-kext/polaris_accel.cpp (Altra, after PR #59); host-specific
// parts are behind WF_HOST_* (windfall_host.hpp).
#include "windfall_accel.hpp"
#include "windfall_abi.h"

namespace windfall {
namespace {

// GFX8 register offsets (dword index) and packets, from amdgpu's VI headers
// (gfx_8_0_d.h, oss_3_0_d.h, vid.h); pectin-amdgpu's gfx8.cpp uses the same.
constexpr uint32_t kHdpDebug0 = 0xbcc;          // mmHDP_DEBUG0: invalidate the HDP read cache
constexpr uint32_t kHdpFlush = 0x1520;          // mmHDP_MEM_COHERENCY_FLUSH_CNTL
constexpr uint32_t kRb0Rptr = 0x21c0;           // mmCP_RB0_RPTR
constexpr uint32_t kRb0Wptr = 0x3045;           // mmCP_RB0_WPTR
#if WF_HOST_LATE_POST
constexpr uint32_t kConfigMemsize = 0x150a;     // mmCONFIG_MEMSIZE: VRAM MiB once posted
#endif
#if WF_HOST_PROGRAM_AGP
constexpr uint32_t kAgpTop = 0x80a, kAgpBot = 0x80b, kAgpBase = 0x80c; // mmMC_VM_AGP_*, as gfx8.cpp has them
constexpr uint32_t kApertureLow = 0x80d, kApertureHigh = 0x80e; // mmMC_VM_SYSTEM_APERTURE_LOW/HIGH_ADDR
#endif
constexpr uint32_t kIndirectBuffer = 0x3f, kEventWriteEop = 0x47, kNop = 0x10;
constexpr uint32_t packet3(uint32_t op, uint32_t count) { return 3u << 30 | (count & 0x3fffu) << 16 | op << 8; }
// gfx_v8_0_ring_emit_fence_gfx: flush and invalidate TC L1/L2, then write a
// 32-bit value at end of pipe.
constexpr uint32_t kEopFlush = 1u << 15 | 1u << 16 | 1u << 17 | 0x14u | 5u << 8;

constexpr IOReturn kIOReturnTimeout = static_cast<IOReturn>(0xe00002d6U); // IOReturn.h
constexpr unsigned kSvcBytes = 0x400, kClientBytes = 0x200;
constexpr unsigned kClientRoot = 0x1f8; // after the IOUserClient fields

// A VRAM (or host window) range a client allocated, kept sorted by offset.
struct Block {
    uint64_t offset, size;
    const void *owner; // the user client
};
constexpr unsigned kMaxBlocks = 4096; // every client together (WindowServer keeps hundreds of small buffers)

#if WF_HOST_CAPS & WF_CAP_HOSTALLOC
// Host memory a client got with HOSTALLOC: contiguous RAM the GPU reaches at its PCIe bus
// address (on the Pi gfx-init maps the inbound window 1:1 with the AGP aperture).
struct Host {
    host::DmaRegion dma;
    const void *owner; // null: free slot
};
constexpr unsigned kMaxHosts = 16;
constexpr uint64_t kHostMax = 32u << 20;
#endif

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
#if WF_HOST_CAPS & WF_CAP_HOSTALLOC
    Host *hosts; // kMaxHosts
#endif
#if WF_HOST_CAPS & WF_CAP_IDS
    uint64_t regsCpu;
    uint32_t regsBytes, romBytes, subsystem;
    uint16_t device;
    uint8_t revision;
    IOMemoryDescriptor *rom;
#endif
#if WF_HOST_CAPS & WF_CAP_HOST_WINDOW
    uint64_t hostPa, hostBytes;
#endif
#if WF_HOST_LATE_POST
    IOService *service, *nub;
#endif
#if WF_HOST_CAPS & WF_CAP_CURSOR_FLIP
    MmioRegion cursor;
    uint64_t cursorSum; // of the glyph in VRAM, so a move alone writes no pixels
#endif
};
// The Pi kext's RW section is full: state lives on the heap, reached through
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
// First fit in the client area, with WF_ALLOC_HIGH in the VRAM above the CPU's aperture (GPU-only), or with
// WF_ALLOC_HOST in the host window (offsets from WF_HOST_OFFSET); 64 KiB granules.
IOReturn alloc(Accel *a, const void *client, uint64_t bytes, uint64_t flags, uint64_t *offset) {
    const uint64_t size = (bytes + 0xffff) & ~uint64_t(0xffff);
    const uint64_t vramEnd = uint64_t(a->vramMiB) << 20;
    const bool high = flags & WF_ALLOC_HIGH;
    uint64_t lo = high ? a->vramBytes : a->clientOffset;
    uint64_t hi = high ? (vramEnd > lo + kTopReserve ? vramEnd - kTopReserve : lo) : lo + a->clientBytes;
#if WF_HOST_CAPS & WF_CAP_HOST_WINDOW
    if (flags & WF_ALLOC_HOST) lo = WF_HOST_OFFSET, hi = WF_HOST_OFFSET + a->hostBytes;
#endif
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

#if WF_HOST_CAPS & WF_CAP_HOSTALLOC
// The RAM is never given back: once a client has mapped it uncached, macOS
// reusing those pages hung the Pi (pectin round 26). A freed slot keeps its
// region for the next HOSTALLOC that fits, cleared first (no data between clients).
void host_free(Host &h) { h.owner = nullptr; }
// HOSTALLOC: out[0] GPU (bus) address, out[1] index (clientMemoryForType WF_MAP_HOSTALLOC + index maps it).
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
        host::clean_inv(p, h.dma.size_bytes);
    }
    h.owner = client;
    out[0] = host::bus_addr(h.dma.phys);
    out[1] = pick;
    return kIOReturnSuccess;
}
#endif

IOReturn client_close(void *self) {
    Accel *a = owner(self);
    kpi_IOLockLock(a->lock);
    release(a, self, 0, true);
#if WF_HOST_CAPS & WF_CAP_HOSTALLOC
    for (unsigned i = 0; a->hosts && i < kMaxHosts; ++i)
        if (a->hosts[i].owner == self) host_free(a->hosts[i]);
#endif
    kpi_IOLockUnlock(a->lock);
    kpi_IOService_terminate(static_cast<IOService *>(self), 0);
    return kIOReturnSuccess;
}

constexpr IOOptionBits kMapDefault = 0, kMapWriteCombine = 0x400u; // IOTypes.h
#if WF_HOST_CAPS & WF_CAP_IDS
constexpr IOOptionBits kMapInhibit = 0x100u;
#endif
IOReturn client_memory(void *self, uint32_t type, IOOptionBits *options, IOMemoryDescriptor **memory) {
    Accel *a = owner(self);
    if (!memory) return kIOReturnBadArgument;
    const bool cached = type & WF_MAP_CACHED; // host memory only
    type &= ~WF_MAP_CACHED;
    uint64_t phys = a->vramCpu, bytes = a->vramBytes;
    IOOptionBits cache = kMapWriteCombine;
    if (type == WF_MAP_VRAM) {
        if (cached) return kIOReturnBadArgument;
#if WF_HOST_CAPS & WF_CAP_IDS
    } else if (type == WF_MAP_REGS && !cached) {
        if (!is_root(self)) return kIOReturnNotPrivileged;
        phys = a->regsCpu, bytes = a->regsBytes, cache = kMapInhibit;
    } else if (type == WF_MAP_ROM && !cached) {
        if (!a->rom) return kIOReturnNotReady;
        kpi_OSObject_retain(reinterpret_cast<const OSObject *>(a->rom)); // the caller releases it
        *memory = a->rom;
        return kIOReturnSuccess;
#endif
#if WF_HOST_CAPS & WF_CAP_HOST_WINDOW
    } else if (type == WF_MAP_HOST_WINDOW) {
        if (!a->hostBytes) return kIOReturnNotReady;
        phys = a->hostPa, bytes = a->hostBytes;
        // Altra: write-back, from pmap-io-ranges; the GPU's DMA snoops (macos-on-ampere boot 23).
        cache = (cached || (WF_HOST_CAPS & WF_CAP_COHERENT)) ? kMapDefault : kMapWriteCombine;
#endif
#if WF_HOST_CAPS & WF_CAP_HOSTALLOC
    } else if (type >= WF_MAP_HOSTALLOC && type < WF_MAP_HOSTALLOC + kMaxHosts) {
        if (!a->hosts || a->hosts[type - WF_MAP_HOSTALLOC].owner != self) return kIOReturnBadArgument;
        const Host &h = a->hosts[type - WF_MAP_HOSTALLOC];
        phys = h.dma.phys, bytes = h.dma.size_bytes;
        cache = cached ? kMapDefault : kMapWriteCombine; // cached: the client cleans and invalidates
#endif
    } else {
        return kIOReturnBadArgument;
    }
    auto *md = kpi_IOMemoryDescriptor_withPhysicalAddress(phys, bytes, kIODirectionInOut);
    if (!md) return kIOReturnNoMemory;
    *memory = md;
    if (options) *options = cache;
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
#if WF_HOST_PROGRAM_AGP
    if (a->hostBytes) {
        // GPU address = host physical address in the window (address - BOT + BASE, 4 MiB units). The system
        // aperture must cover it as well as VRAM, or the writes go nowhere (macos-on-ampere boot 22).
        wr(a, kAgpBase, uint32_t(a->hostPa >> 22));
        wr(a, kAgpBot, uint32_t(a->hostPa >> 22));
        wr(a, kAgpTop, uint32_t((a->hostPa + a->hostBytes - 1) >> 22));
    }
    // VMID 0 has no page table: an access outside the system aperture goes out as a raw bus address and never
    // completes, hanging the GPU (boots 27-28). Spanning all 40 bits sends every miss of VRAM and the window to
    // the scratch page (MC_VM_SYSTEM_APERTURE_DEFAULT_ADDR) instead (boot 29).
    wr(a, kApertureLow, 0);
    wr(a, kApertureHigh, 0x0fffffffu);
#endif
#if WF_HOST_LATE_POST
    // The card may have been posted after publish(): CONFIG_MEMSIZE is valid now.
    const uint32_t mib = rd(a, kConfigMemsize);
    if (mib && mib != 0xffffffffu && mib != a->vramMiB) {
        a->vramMiB = mib;
        kpi_IORegistryEntry_setPropU64(a->nub, "VRAM,totalMB", mib, 32);
        kpi_IORegistryEntry_setPropU64(a->service, "VRAM,totalMB", mib, 32);
    }
#endif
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

#if WF_HOST_CAPS & (WF_CAP_MIRROR | WF_CAP_CURSOR_FLIP)
// Writes through the BAR wait in the HDP until this; the display engine reads VRAM behind it.
void flush_hdp(void *ctx) {
    auto *a = static_cast<Accel *>(ctx);
    wr(a, kHdpFlush, 1);
    (void)rd(a, kHdpFlush);
}
// The renderer's three scanout buffers (MALUM_GPU_SCANOUT=16), 8 MiB apart: below the cursor at 60 MiB.
constexpr uint64_t kScanoutOffset = 16u << 20, kScanoutSlotBytes = 8u << 20;
#endif

// Inputs and outputs per selector (windfall_abi.h); INFO may return 9.
constexpr uint8_t kIn[WF_SEL_COUNT] = {0, 2, 2, 8, 1, 1, 0, 4, 0, 1, 1, 0};
constexpr uint8_t kOut[WF_SEL_COUNT] = {7, 1, 1, 0, 1, 0, 7, 0, 2, 2, 0, 4};
constexpr uint32_t kSelMask = 0x3fu | (WF_HOST_CAPS & WF_CAP_IDS ? 1u << WF_SEL_IDS : 0) |
                              (WF_HOST_CAPS & WF_CAP_MIRROR ? 1u << WF_SEL_MIRROR : 0) |
                              (WF_HOST_CAPS & WF_CAP_HOST_WINDOW ? 1u << WF_SEL_HOST : 0) |
                              (WF_HOST_CAPS & WF_CAP_HOSTALLOC ? 3u << WF_SEL_HOSTALLOC : 0) |
                              (WF_HOST_CAPS & WF_CAP_SCANOUT ? 1u << WF_SEL_SCANOUT : 0);

IOReturn client_method(void *self, uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *,
                       OSObject *, void *) {
    Accel *a = owner(self);
    if (!args || selector >= WF_SEL_COUNT || !(kSelMask >> selector & 1)) return kIOReturnBadArgument;
    if (args->scalarInputCount < kIn[selector] ||
        (kOut[selector] && (!args->scalarOutput || args->scalarOutputCount < kOut[selector])))
        return kIOReturnBadArgument;
    const uint64_t *in = args->scalarInput;
    uint64_t *out = args->scalarOutput;
    if ((selector == WF_SEL_HANDOFF || selector == WF_SEL_MIRROR || selector == WF_SEL_SCANOUT) && !is_root(self))
        return kIOReturnNotPrivileged;
#if WF_HOST_CAPS & WF_CAP_SCANOUT
    if (selector == WF_SEL_SCANOUT) { // the host's scanout, for a mirror that reads it over PCIe
        host::ScanoutView v{};
        if (!host::scanout_view(v)) return kIOReturnNotReady;
        out[0] = host::bus_addr(v.phys), out[1] = v.width | uint64_t(v.height) << 32, out[2] = v.pitch, out[3] = v.flip;
        if (args->scalarOutputCount >= 7) { // and the hardware cursor
            out[4] = v.cursor ? host::bus_addr(v.cursor) : 0;
            out[5] = uint32_t(v.cursor_x) | uint64_t(uint32_t(v.cursor_y)) << 32;
            out[6] = v.cursor_w | uint64_t(v.cursor_h) << 16 | uint64_t(v.cursor_pitch) << 32;
            args->scalarOutputCount = 7;
        } else {
            args->scalarOutputCount = 4;
        }
        return kIOReturnSuccess;
    }
#endif
    args->scalarOutputCount = kOut[selector];
#if WF_HOST_CAPS & WF_CAP_MIRROR
    if (selector == WF_SEL_MIRROR) {
        // The display needs no ring: pectin-amdgpu modeset programs it from user space.
        uint64_t offset = in[0];
        const uint64_t width = in[1], height = in[2], pitch = in[3];
        // After GPU direct the CRTC may be on any scanout buffer; mirror() shows the first, so copy there.
        if (offset > kScanoutOffset && offset < kScanoutOffset + 3 * kScanoutSlotBytes &&
            (offset - kScanoutOffset) % kScanoutSlotBytes == 0)
            offset = kScanoutOffset;
        if (width && (offset % 8 || pitch % 8 || width > pitch / 4 || height > 4096 ||
                      offset + pitch * height > a->vramBytes))
            return kIOReturnBadArgument;
        return host::mirror(width ? a->vramCpu + offset : 0, uint32_t(width), uint32_t(height), uint32_t(pitch),
                            flush_hdp, a)
                   ? kIOReturnSuccess
                   : kIOReturnNoMemory;
    }
#endif
#if WF_HOST_CAPS & WF_CAP_HOST_WINDOW
    if (selector == WF_SEL_HOST) {
        out[0] = host::bus_addr(a->hostPa);
        out[1] = a->hostBytes;
        return kIOReturnSuccess;
    }
#endif
#if WF_HOST_CAPS & WF_CAP_IDS
    if (selector == WF_SEL_IDS) {
        const uint64_t ids[7] = {a->device, a->revision, a->subsystem & 0xffffu, a->subsystem >> 16, a->romBytes,
                                 a->regsBytes, a->vramBytes};
        for (unsigned i = 0; i < 7; ++i) out[i] = ids[i];
        return kIOReturnSuccess;
    }
#endif
    if (selector && selector != WF_SEL_HANDOFF && !a->ready) return kIOReturnNotReady;
    if (selector == WF_SEL_WAIT) return wait(a, uint32_t(in[0]), in[1], out); // no lock: reads only
    kpi_IOLockLock(a->lock);
    IOReturn r = kIOReturnSuccess;
    if (selector == WF_SEL_INFO) {
        const uint64_t info[9] = {a->ready, a->vramBytes, a->vramMiB, a->fbMc, a->clientOffset, a->clientBytes,
                                  a->ready ? fence_value(a) : 0, WF_ABI_VERSION, WF_HOST_CAPS};
        const unsigned n = args->scalarOutputCount >= 9 ? 9 : 7;
        for (unsigned i = 0; i < n; ++i) out[i] = info[i];
        args->scalarOutputCount = n;
    } else if (selector == WF_SEL_SUBMIT) {
        r = submit(a, in[0], in[1], out);
    } else if (selector == WF_SEL_ALLOC) {
        r = alloc(a, self, in[0], args->scalarInputCount > 1 ? in[1] : 0, out);
    } else if (selector == WF_SEL_FREE) {
        release(a, self, in[0], false);
#if WF_HOST_CAPS & WF_CAP_HOSTALLOC
    } else if (selector == WF_SEL_HOSTALLOC) {
        r = host_alloc(a, self, in[0], out);
    } else if (selector == WF_SEL_HOSTFREE) {
        if (in[0] < kMaxHosts && a->hosts && a->hosts[in[0]].owner == self) host_free(a->hosts[in[0]]);
#endif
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
    if (!host::before_register()) return false;
    [[maybe_unused]] host::RegisterGuard guard;
    auto *mod = kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    if (!mod) return false;
    const bool ok = a->svc.init(WF_SERVICE_CLASS, gpu ? &kpi_gMetaClass_IOGPU : &kpi_gMetaClass_IOAccelerator,
                                kSvcBytes, no_factory) &&
                    a->client.init(WF_CLIENT_CLASS, &kpi_gMetaClass_IOUserClient, kClientBytes, no_factory);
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

#if WF_HOST_CAPS & WF_CAP_CURSOR_FLIP
// CRTC0's cursor (dce_11_2_d.h, dce_11_2_sh_mask.h, dce_11_2_enum.h: AMD, MIT).
constexpr uint32_t kGrphEnable = 0x1a00, kCurControl = 0x1a66, kCurSurfaceAddress = 0x1a67, kCurSize = 0x1a68,
                   kCurSurfaceAddressHigh = 0x1a69, kCurPosition = 0x1a6a, kCurHotSpot = 0x1a6b, kCurUpdate = 0x1a6e;
constexpr uint32_t kCursorEn = 1u, kCursorPremultiplied = 2u << 8, kCursorUpdateLock = 1u << 16;
// Between pectin-amdgpu's scanout (VRAM +16 MiB, under 38 MiB even at 4096x2304) and the clients (+64 MiB).
constexpr uint64_t kCursorOffset = 60u << 20;
constexpr uint32_t kCursorSide = 128u; // the largest cursor; always the whole square, so its pitch is never in doubt
// CRTC0's surface: the address latches at the next vertical blank (GRPH_FLIP_CONTROL's H_RETRACE_EN is 0).
constexpr uint32_t kGrphPrimarySurfaceAddress = 0x1a04, kGrphPrimarySurfaceAddressHigh = 0x1a07;
#endif

} // namespace

#if WF_HOST_CAPS & WF_CAP_CURSOR_FLIP
void flip(void *ctx, uint32_t slot) noexcept {
    auto *a = static_cast<Accel *>(ctx);
    if (!a || !a->ready || slot > 2u || !(rd(a, kGrphEnable) & 1u)) return;
    const uint64_t mc = a->fbMc + kScanoutOffset + slot * kScanoutSlotBytes;
    if (rd(a, kGrphPrimarySurfaceAddress) == uint32_t(mc)) return;
    wr(a, kGrphPrimarySurfaceAddressHigh, uint32_t(mc >> 32));
    wr(a, kGrphPrimarySurfaceAddress, uint32_t(mc));
}

void hw_cursor(void *ctx, const uint8_t *px, uint32_t stride, uint32_t w, uint32_t h, int32_t x, int32_t y) noexcept {
    auto *a = static_cast<Accel *>(ctx);
    if (!a || !a->ready || !(rd(a, kGrphEnable) & 1u)) return; // nothing scanned out on CRTC0
    wr(a, kCurUpdate, kCursorUpdateLock);                    // all of it takes effect at once
    if (!px || !w || !h) {
        wr(a, kCurControl, 0);
    } else {
        uint64_t mapped = ~0ull;
        if (!a->cursor.valid() && !map(a, a->cursor, mapped, kCursorOffset, kCursorSide * kCursorSide * 4u)) {
            wr(a, kCurUpdate, 0);
            return;
        }
        uint64_t sum = 0xcbf29ce484222325ull ^ (uint64_t(w) << 32 | h); // FNV-1a over the glyph
        for (uint32_t r = 0; r < h; ++r)
            for (uint32_t c = 0; c < w; ++c)
                sum = (sum ^ reinterpret_cast<const uint32_t *>(px + size_t(r) * stride)[c]) * 0x100000001b3ull;
        if (sum != a->cursorSum) {
            for (uint32_t r = 0; r < kCursorSide; ++r)
                for (uint32_t c = 0; c < kCursorSide; ++c)
                    a->cursor.wr32((r * kCursorSide + c) * 4u,
                                   r < h && c < w ? reinterpret_cast<const uint32_t *>(px + size_t(r) * stride)[c] : 0u);
            flush_hdp(a);
            a->cursorSum = sum;
        }
        const uint64_t mc = a->fbMc + kCursorOffset;
        // The position is unsigned: a cursor past the left or top edge moves its hot spot instead.
        const uint32_t hx = x < 0 ? uint32_t(x < -127 ? 127 : -x) : 0u, hy = y < 0 ? uint32_t(y < -127 ? 127 : -y) : 0u;
        wr(a, kCurSurfaceAddressHigh, uint32_t(mc >> 32));
        wr(a, kCurSurfaceAddress, uint32_t(mc));
        wr(a, kCurSize, (kCursorSide - 1u) << 16 | (kCursorSide - 1u));
        wr(a, kCurPosition, uint32_t(x < 0 ? 0 : x) << 16 | uint32_t(y < 0 ? 0 : y));
        wr(a, kCurHotSpot, hx << 16 | hy);
        wr(a, kCurControl, kCursorEn | kCursorPremultiplied);
    }
    wr(a, kCurUpdate, 0);
}
#endif

void publish(const Card &card) noexcept {
    auto *a = static_cast<Accel *>(kpi_IOMallocData(sizeof(Accel)));
    if (!a) return;
    mem_zero(a, sizeof(Accel));
#if WF_HOST_IOGPU
    // Like PectinV3DAccelerator: an IOGPU when IOGPUFamily is available.
    const bool gpu = !kpi_OSKextLoadKextWithIdentifier("com.apple.iokit.IOGPUFamily") &&
                     *reinterpret_cast<const volatile uint64_t *>(&kpi_gMetaClass_IOGPU);
#else
    // An IOAccelerator, never an IOGPU: the host's own IOGPU drives WindowServer (Malum).
    const bool gpu = false;
#endif
    a->lock = kpi_IOLockAlloc();
    a->blocks = static_cast<Block *>(kpi_IOMallocData(kMaxBlocks * sizeof(Block)));
#if WF_HOST_CAPS & WF_CAP_HOSTALLOC
    a->hosts = static_cast<Host *>(kpi_IOMallocData(kMaxHosts * sizeof(Host)));
    if (a->hosts) mem_zero(a->hosts, kMaxHosts * sizeof(Host));
    // One 16 MiB region (the bundle's default) while RAM is still unfragmented:
    // after a desktop login, contiguous blocks that big were gone (pectin round 44).
    if (a->hosts) (void)a->hosts[0].dma.alloc(16u << 20, 0x10000);
#endif
#if WF_HOST_CAPS & WF_CAP_IDS
    a->regsCpu = card.regsCpu;
    a->regsBytes = card.regsBytes;
    a->device = card.device;
    a->revision = card.revision;
    a->subsystem = card.subsystem;
    a->rom = card.rom;
    a->romBytes = card.romBytes;
#endif
#if WF_HOST_CAPS & WF_CAP_HOST_WINDOW
    a->hostPa = card.hostPa;
    a->hostBytes = card.hostBytes;
#endif
#if WF_HOST_LATE_POST
    a->nub = card.nub;
#endif
    a->vramCpu = card.vramCpu;
    a->vramBytes = card.vramBytes;
    a->vramMiB = card.vramMiB;
    if (!a->lock || !a->blocks || !a->regs.map(card.regsCpu, card.regsBytes) || !prepare(a, gpu)) {
        klog(WF_HOST_LOG "PectinPolarisAccelerator not published\n");
        return;
    }
    auto *svc = static_cast<IOService *>(kpi_IOMallocData(kSvcBytes));
    if (!svc) return;
    mem_zero(svc, kSvcBytes);
    (gpu ? kpi_IOGPU_ctor : kpi_IOAccelerator_ctor)(svc, a->svc.as_meta());
    install_vptr(svc, a->svcMethods);
    kpi_OSMetaClass_instanceConstructed(a->svc.as_meta());
    if (!kpi_IOService_init(svc, nullptr)) return;
    kpi_IORegistryEntry_setName(svc, WF_SERVICE_CLASS, nullptr);
    kpi_IORegistryEntry_setPropStr(svc, "IOClass", WF_SERVICE_CLASS);
    kpi_IORegistryEntry_setPropStr(svc, "IOUserClientClass", WF_CLIENT_CLASS);
    kpi_IORegistryEntry_setPropStr(svc, "IOMatchCategory", "IOAccelerator");
    // Metal loads /Library/GPUBundles/PectinPolaris.bundle for this service.
    // The device it makes is headless and removable, so it is never the
    // system default, and it is nil until pectin-amdgpu gfx-init has run.
    kpi_IORegistryEntry_setPropStr(svc, "MetalPluginName", "PectinPolaris");
    kpi_IORegistryEntry_setPropStr(svc, "MetalPluginClassName", "PectinPolarisDevice");
#if WF_HOST_LATE_POST
    a->service = svc;
#endif
    // System Information: the PCI list shows the nub's model; VRAM,totalMB is
    // what it reads for a discrete GPU's memory.
    char model[40];
    model_name(model, card.device, card.revision);
    kpi_IORegistryEntry_setPropStr(svc, "model", model);
    unsigned length = 0;
    while (model[length++]) {}
    auto *value = reinterpret_cast<OSObject *>(kpi_OSData_withBytes(model, length));
    if (value) {
        kpi_IORegistryEntry_setPropObj(card.nub, "model", value);
        kpi_OSObject_release(value);
    }
    if (card.vramMiB) {
        kpi_IORegistryEntry_setPropU64(card.nub, "VRAM,totalMB", card.vramMiB, 32);
        kpi_IORegistryEntry_setPropU64(svc, "VRAM,totalMB", card.vramMiB, 32);
    }
    if (!kpi_IOService_attach(svc, card.nub)) return;
    (void)kpi_IOService_start(svc, card.nub);
    kpi_IOService_registerService(svc, 0);
    klog(WF_HOST_LOG "PectinPolarisAccelerator published (%s)\n", gpu ? "IOGPU" : "IOAccelerator");
}

} // namespace windfall

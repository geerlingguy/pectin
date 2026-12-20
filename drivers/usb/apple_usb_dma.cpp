/* Adapted from Cam396/ProjectMalum (MIT), copyright (c) 2026 cam396.
 * See docs/apple-usb.md and third_party/licenses/cam396.txt. */
#include "platform.hpp"

namespace pectin::apple_usb {
namespace {

constexpr uint32_t kIOWriteCombineCache = 4u;
constexpr uint64_t kMaxDramPhys = 16ull << 30;
constexpr uint32_t kIOMemoryIncoherentIOFlush = 1u;
constexpr uint32_t kIOMemoryMapperNone = 0x800u;

void dcache_maintain(uintptr_t va, uint64_t len, bool invalidate) {
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uint64_t line = 4ULL << ((ctr >> 16) & 0xFu);
    platform::dsb_sy();
    for (uintptr_t p = va & ~(line - 1u); p < va + len; p += line) {
        if (invalidate)
            __asm__ volatile("dc civac, %0" ::"r"(p) : "memory");
        else
            __asm__ volatile("dc cvac, %0" ::"r"(p) : "memory");
    }
    platform::dsb_sy();
}

// The physical aperture is contiguous only within each kernel page.
void dcache_maintain_phys(uint64_t pa, uint64_t len, bool invalidate) {
    if (pa >= kMaxDramPhys || len > kMaxDramPhys - pa) return;
    while (len != 0u) {
        uint64_t n = kHostPageSize - (pa & (kHostPageSize - 1u));
        if (n > len) n = len;
        dcache_maintain(kpi_ml_static_ptovirt(pa), n, invalidate);
        pa += n;
        len -= n;
    }
}

// RP1 and the CPU share the xHCI rings without explicit synchronization.
// Map their dedicated kernel pages as write-combining memory.
bool make_uncached(void *md, size_t capacity) {
    void *va = kpi_IOBufferMemoryDescriptor_getBytesNoCopy(static_cast<IOBufferMemoryDescriptor *>(md));
    const uintptr_t addr = reinterpret_cast<uintptr_t>(va);
    constexpr size_t mask = kHostPageSize - 1;
    if (!va || (addr & mask) || !capacity || capacity > SIZE_MAX - mask) return false;
    const size_t len = (capacity + mask) & ~mask;
    // Flush the allocator's dirty zero-fill before remapping, then invalidate
    // any lines fetched while the cache attributes were changing.
    dcache_maintain(addr, len, true);
    const IOReturn ret = kpi_IOSetProcessorCacheMode(kpi_kernel_task, addr, len, kIOWriteCombineCache);
    dcache_maintain(addr, len, true);
    return ret == kIOReturnSuccess;
}

} // namespace

// Synchronize the physical segment before exposing its RP1 bus address.
extern "C" bool pectin_apple_usb_output_host64(void *target, uint64_t address, uint64_t length,
                                               void *segments, uint32_t index) {
    dcache_maintain_phys(address & ~platform::pcie::dma_base, length, true);
    return kpi_IODMACommand_OutputHost64(target, platform::phys_to_rp1_dma(address), length, segments, index);
}

// XNU implements both incoherent I/O operations as barriers on 26B131.
// Clean each CPU-physical segment on store and invalidate it on flush.
extern "C" IOReturn pectin_apple_usb_incoherent_io(void *md, uint32_t op, uint64_t offset, uint64_t length) {
    using GetLength = uint64_t (*)(void *);
    using GetSegment = uint64_t (*)(void *, uint64_t, uint64_t *, uint32_t);
    void *const *vt = *static_cast<void *const *const *>(md);
    const uint64_t total = reinterpret_cast<GetLength>(vt[kpi::kSlotMdGetLength])(md);
    const auto get_segment = reinterpret_cast<GetSegment>(vt[kpi::kSlotMdGetPhysicalSegment]);
    if (offset >= total) return kIOReturnSuccess;
    if (length > total - offset) length = total - offset;
    const bool invalidate = op == kIOMemoryIncoherentIOFlush;
    while (length != 0u) {
        uint64_t seg = 0u;
        const uint64_t pa = get_segment(md, offset, &seg, kIOMemoryMapperNone);
        if (pa == 0u || seg == 0u) return kIOReturnIOError;
        if (seg > length) seg = length;
        dcache_maintain_phys(pa, seg, invalidate);
        offset += seg;
        length -= seg;
    }
    return kIOReturnSuccess;
}

extern "C" uint64_t pectin_apple_usb_get_physical_address(void *md) {
    const uint64_t pa = kpi_IOMemoryDescriptor_getPhysicalAddress(md);
    return pa != 0u ? platform::phys_to_rp1_dma(pa) : 0u;
}

extern "C" void *pectin_apple_usb_dma_buffer(void *task, uint32_t options, size_t capacity, size_t alignment,
                                             uint32_t address_bits, void *mapper) {
    void *md = kpi_AppleUSBHostDMABufferMemoryDescriptor_inTaskWithOptions(task, options, capacity, alignment,
                                                                           address_bits, mapper);
    if (md && task == kpi_kernel_task && !make_uncached(md, capacity)) {
        klog("[pectin:apple-usb] cannot share DMA buffer with RP1\n");
        kpi_OSObject_release(static_cast<OSObject *>(md));
        return nullptr;
    }
    return md;
}

// Identify USB commands by fOutSeg (+80) and request non-coherent DMA.
// The hooks resume after the verified first instruction. Only complete
// needs to replay a load. The other entry instructions are A76 hints.
__asm__(".pushsection .text.apple_usb_hooks,\"ax\"\n"
        ".p2align 2\n"
        ".globl pectin_apple_usb_setspec_hook\n"
        "pectin_apple_usb_setspec_hook:\n"
        "  adrp x16, pectin_apple_usb_output_host64\n"
        "  add  x16, x16, :lo12:pectin_apple_usb_output_host64\n"
        "  cmp  x1, x16\n"
        "  b.ne 1f\n"
        "  and  w3, w3, #0xfffffff0\n"
        "  orr  w3, w3, #2\n"
        "1:\n"
        "  b    kpi_IODMACommand_setSpecification + 4\n"
        "\n"
        ".globl pectin_apple_usb_prepare_hook\n"
        "pectin_apple_usb_prepare_hook:\n"
        "  ldr  x16, [x0, #80]\n"
        "  adrp x17, pectin_apple_usb_output_host64\n"
        "  add  x17, x17, :lo12:pectin_apple_usb_output_host64\n"
        "  cmp  x16, x17\n"
        "  b.ne 1f\n"
        "  mov  w3, #1\n"
        "1:\n"
        "  b    kpi_IODMACommand_prepare + 4\n"
        "\n"
        ".globl pectin_apple_usb_complete_hook\n"
        "pectin_apple_usb_complete_hook:\n"
        "  ldr  x16, [x0, #80]\n"
        "  adrp x17, pectin_apple_usb_output_host64\n"
        "  add  x17, x17, :lo12:pectin_apple_usb_output_host64\n"
        "  cmp  x16, x17\n"
        "  b.ne 1f\n"
        "  mov  w1, #1\n"
        "1:\n"
        "  ldr  w8, [x0, #104]\n"
        "  b    kpi_IODMACommand_complete + 4\n"
        "\n"
        // Dispatch only flush and store to the cache maintenance routine.
        ".globl pectin_apple_usb_perfop_hook\n"
        "pectin_apple_usb_perfop_hook:\n"
        "  sub  w16, w1, #1\n"
        "  cmp  w16, #1\n"
        "  b.ls pectin_apple_usb_incoherent_io\n"
        "  b    kpi_IOMemoryDescriptor_performOperation + 4\n"
        "\n"
        // MapperNone and SourceSegment requests need CPU physical addresses.
        // Plain segment queries supply bus addresses for transfer descriptors.
        ".globl pectin_apple_usb_dmabuf_segment_hook\n"
        "pectin_apple_usb_dmabuf_segment_hook:\n"
        "  stp  x29, x30, [sp, #-32]!\n"
        "  mov  x29, sp\n"
        "  str  w3, [sp, #16]\n"
        "  bl   kpi_AppleUSBHostDMABufferMemoryDescriptor_getPhysicalSegment + 4\n"
        "  ldr  w3, [sp, #16]\n"
        "  tbnz w3, #11, 1f\n"
        "  tbnz w3, #13, 1f\n"
        "  cbz  x0, 1f\n"
        "  lsr  x9, x0, #36\n"
        "  cbnz x9, 1f\n"
        "  orr  x0, x0, #0x1000000000\n"
        "1:\n"
        "  ldp  x29, x30, [sp], #32\n"
        "  ret\n"
        ".popsection\n");

} // namespace pectin::apple_usb

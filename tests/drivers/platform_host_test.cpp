#include "platform.hpp"
#include "pcie_bars.hpp"

#include <cassert>
#include <cstdio>

using namespace pectin;
using namespace pectin::platform;

struct Writes {
    struct Entry { uint32_t offset, value; };
    Entry items[18]{};
    unsigned used{};
    uint32_t command, control;

    uint32_t rd32(uint32_t offset) const {
        assert(offset == 4 || offset == 0x4008);
        return offset == 4 ? command : control;
    }
    void wr32(uint32_t offset, uint32_t value) {
        assert(used < 18);
        items[used++] = {offset, value};
    }
};

static void verify_windows() {
    // Captured register sequence for BAR2 and the three extended windows.
    constexpr Writes::Entry expected[] = {
        {0x4034,16}, {0x4038,0}, {0x40b4,1},
        {0x40d4,21}, {0x40d8,16}, {0x4110,0}, {0x410c,1},
        {0x40dc,17}, {0x40e0,1}, {0x4118,1}, {0x4114,1},
        {0x40e4,0xc000000f}, {0x40e8,0}, {0x4120,0}, {0x411c,0xc0000001}
    };
    for (unsigned command = 0; command < 8; ++command) {
        for (unsigned aperture = 0; aperture < 32; ++aperture) {
            Writes io{};
            io.command = command | 0x400;
            io.control = (aperture << 27) | 0xa051;
            pcie::inbound(io);
            unsigned pos = 0;
            if ((command & 6) != 6) {
                assert(io.items[pos].offset == 4 && io.items[pos].value == (io.command | 6));
                ++pos;
            }
            const auto size = aperture < 19 ? 19 : aperture;
            assert(io.items[pos].offset == 0x4008 && io.items[pos].value == ((size << 27) | 0xb051));
            ++pos;
            for (auto e : expected) {
                assert(io.items[pos].offset == e.offset && io.items[pos].value == e.value);
                ++pos;
            }
            assert(pos == io.used);
        }
    }
}

namespace pectin {
struct IOBufferMemoryDescriptor {};
struct IOLock {};
}

static IOBufferMemoryDescriptor backing;
enum class Fault { none, allocation, preparation, missing, fragmented, mapping };
static Fault fault;
static unsigned releases, completions, allocations, locks;
static uint64_t ticks;

extern "C" {
void kpi_clock_get_uptime(uint64_t *value) { *value = ticks; }
void kpi_absolutetime_to_nanoseconds(uint64_t t, uint64_t *n) { *n = 1000 * t; }
void kpi_IODelay(unsigned us) { ticks += us; }
void kpi_IOLockLock(IOLock *) { assert(!locks); ++locks; }
void kpi_IOLockUnlock(IOLock *) { assert(locks == 1); --locks; }
IOBufferMemoryDescriptor *kpi_IOBufferMemoryDescriptor_withOptions(IOOptionBits flags, size_t n, size_t align) {
    ++allocations;
    assert(flags == 0x413 && n == 8192 && align == 16384);   // contiguous, write-combined
    return fault == Fault::allocation ? nullptr : &backing;
}
IOReturn kpi_IOGeneralMemoryDescriptor_prepare(IOMemoryDescriptor *, IODirection dir) {
    assert(dir == kIODirectionInOut);
    return fault == Fault::preparation ? kIOReturnError : kIOReturnSuccess;
}
IOReturn kpi_IOGeneralMemoryDescriptor_complete(IOMemoryDescriptor *, IODirection) {
    ++completions;
    return kIOReturnSuccess;
}
addr64_t kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(IOMemoryDescriptor *, IOByteCount offset,
                                                         IOByteCount *length, IOOptionBits options) {
    assert(offset == 0 && options == 0);
    *length = fault == Fault::fragmented ? 8191 : 8192;
    return fault == Fault::missing ? 0 : 0x8000;
}
alignas(16) static uint8_t mapped[8192];
void *kpi_IOBufferMemoryDescriptor_getBytesNoCopy(IOBufferMemoryDescriptor *) {
    return fault == Fault::mapping ? nullptr : mapped;
}
void kpi_OSObject_release(const OSObject *ptr) {
    assert(ptr == reinterpret_cast<OSObject *>(&backing));
    ++releases;
}
}

static void verify_buffers() {
    UncachedDmaRegion region{};
    assert(!region.alloc(0) && !region.alloc(36 * 1024 * 1024 + 1) && !allocations);
    const Fault cases[] = {Fault::allocation, Fault::preparation, Fault::missing,
                           Fault::fragmented, Fault::mapping, Fault::none};
    for (auto attempt : cases) {
        fault = attempt;
        releases = completions = 0;
        assert(region.alloc(4097, 16384) == (fault == Fault::none));
        if (region.valid()) {
            assert(region.phys == 0x8000 && region.size_bytes == 8192 &&
                   region.uncached_va == reinterpret_cast<uintptr_t>(mapped));
            assert(!releases && !completions);
        } else assert(fault != Fault::none);
        region.release();
        region.release();
        assert(!region.valid() && !region.size_bytes && !region.phys && !region.uncached_va);
        assert(releases == (fault != Fault::allocation));
        assert(completions == (fault != Fault::allocation && fault != Fault::preparation));
    }
}

static void verify_pcie_bars() {
    using namespace pectin::platform::pcie;
    // RX 460: BAR0 256 MiB 64-bit prefetch, BAR2 2 MiB 64-bit prefetch, BAR4 I/O, BAR5 256 KiB.
    static_assert(decode_bar(0, 0, 0xc, 0xf000000c, 0xffffffff).size == 256ull << 20);
    static_assert(decode_bar(0, 0, 0xc, 0xf000000c, 0xffffffff).wide);
    static_assert(decode_bar(0, 0, 0xc, 0xf000000c, 0xffffffff).prefetch);
    static_assert(decode_bar(0, 4, 0x1, 0xffffff01, 0).size == 0);
    static_assert(decode_bar(0, 5, 0x0, 0xfffc0000, 0).size == 256u << 10);
    static_assert(decode_bar(0, 1, 0x0, 0, 0).size == 0);
    static_assert(bridge_memory_window(0x80000000, 0xffffffff) == 0xfff08000u);
    Bar bars[] = {decode_bar(0, 5, 0, 0xfffc0000, 0), decode_bar(0, 2, 0xc, 0xffe0000c, 0xffffffff),
                  decode_bar(0, 0, 0xc, 0xf000000c, 0xffffffff)};
    const uint64_t end = assign_bars(bars, 3, 0x80000000, 0xffffffff);
    assert(bars[0].index == 0 && bars[0].address == 0x80000000);
    assert(bars[1].index == 2 && bars[1].address == 0x90000000);
    assert(bars[2].index == 5 && bars[2].address == 0x90200000);
    assert(end == 0x90240000);
    Bar big[] = {decode_bar(0, 0, 0, 0x80000000, 0), decode_bar(0, 1, 0, 0x80000000, 0)};
    assert(!assign_bars(big, 2, 0x80000000, 0xffffffff));
}

int main() {
    static_assert(!is_bcm2712_d0(0xd04170) && is_bcm2712_d0(0xd04171));
    static_assert(is_bcm2712_d0(0x180) && is_bcm2712_d0(0x1a0));
    static_assert(phys_to_bcm2712_dma(0) == 1ULL << 36);
    static_assert(phys_to_rp1_dma(0xfffffffff) == 0x1fffffffff);
    {
        // max-link-speed is one big-endian cell. Out-of-range values keep Gen 2.
        constexpr uint8_t gen[][4] = {{0, 0, 0, 1}, {0, 0, 0, 3}, {0, 0, 0, 0}, {0, 0, 0, 4}, {1, 0, 0, 3}};
        static_assert(pcie::link_speed_limit(gen[0], 4) == 1 && pcie::link_speed_limit(gen[1], 4) == 3);
        static_assert(pcie::link_speed_limit(gen[2], 4) == 2 && pcie::link_speed_limit(gen[3], 4) == 2);
        static_assert(pcie::link_speed_limit(gen[4], 4) == 2 && pcie::link_speed_limit(gen[1], 8) == 2);
        static_assert(pcie::link_speed_limit(nullptr, 0) == 2);
    }
    verify_windows();
    verify_pcie_bars();
    verify_buffers();
    IOLock lock;
    { ScopedIoLock guard(&lock); ScopedIoLock empty(nullptr); assert(locks == 1); }
    assert(!locks);
    uint64_t n = 7;
    assert(!checked_add_u64(UINT64_MAX, 1, n) && n == 7);
    assert(!checked_mul_u64(UINT64_MAX, 2, n) && n == 7);
    assert(checked_mul_u64(UINT64_MAX, 0, n) && !n);
    assert(checked_add_u64(UINT64_MAX - 1, 1, n) && n == UINT64_MAX);
    assert(wait_us_until(0, 0, []{ return true; }));
    assert(!wait_us_until(20, 5, []{ return false; }) && ticks == 20);
    assert(wait_us_until(10, 5, []{ return ticks == 30; }));
    puts("PASS BCM2712 register traces, DMA lifetime, locks, overflow and timeouts");
}

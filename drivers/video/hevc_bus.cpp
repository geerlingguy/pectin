#include "hevc_bus.hpp"
#include "vma2_kpi.hpp"
namespace pectin::hevc::hw::bus {
namespace {
// One alias for all accesses. Only CTRL may be sampled at IOMMU5.
uint32_t mapping=0;
pectin::IOLock *gate=nullptr;
pectin::MmioRegion page;
constexpr uint32_t base=0x1100;
static_assert(base+static_cast<uint32_t>(Reg::shared)==0x1b00);
}
bool map_once() noexcept {
    uint32_t idle=0;
    if (!__atomic_compare_exchange_n(&mapping,&idle,1,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE))
        return idle==2;
    if (!gate) gate=kpi_IOLockAlloc();
    const bool ready=gate && page.map(0x1000004000ull,pectin::kHostPageSize);
    __atomic_store_n(&mapping,ready?2u:0u,__ATOMIC_RELEASE);
    return ready;
}
uint32_t read(Reg reg) noexcept { return page.rd32(base+static_cast<uint32_t>(reg)); }
void write(Reg reg,uint32_t value) noexcept {
    // Whitelist the configuration registers of IOMMU2 and IOMMU4, and IOMMUC.
    switch (reg) {
        case Reg::control: case Reg::root: case Reg::cap: case Reg::start: case Reg::end:
        case Reg::misc: case Reg::illegal: case Reg::shared:
        case Reg::control4: case Reg::root4: case Reg::cap4: case Reg::start4: case Reg::end4:
        case Reg::misc4: case Reg::illegal4:
            page.wr32(base+static_cast<uint32_t>(reg),value);
            return;
        default: return;
    }
}
Gate::Gate() noexcept { kpi_IOLockLock(gate); }
Gate::~Gate() noexcept { kpi_IOLockUnlock(gate); }
uint64_t usec() noexcept { return pectin::now_usec(); }
void barrier() noexcept { __asm__ volatile("dsb sy" ::: "memory"); }
void publish(void *p,size_t n) noexcept { pectin::cpu_cache_clean_inv(p,n); }
void acquire(void *p,size_t n) noexcept {
    // All ranges cover exclusive whole host pages cleaned before device use.
    // Never clean stale CPU data over bytes just produced by the decoder.
    barrier();
    const auto a=reinterpret_cast<uintptr_t>(p);
    for (size_t offset=0;offset<n;offset+=64u)
        __asm__ volatile("dc ivac, %0" :: "r"(a+offset) : "memory");
    barrier();
}
} // namespace pectin::hevc::hw::bus

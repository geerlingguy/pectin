#include "hevc_irq_bus.hpp"
#include "vma2_kpi.hpp"
namespace pectin::hevc::hw::irqbus {
namespace { pectin::MmioRegion local; }
bool map_once() noexcept {
    return local.valid() || local.map(0x1000840000ull,0x1000);
}
uint32_t read() noexcept { return local.rd32(0); }
void write(uint32_t v) noexcept { local.wr32(0,v); }
void issue(volatile uint32_t *base,unsigned offset,uint32_t value) noexcept {
    __asm__ volatile("dsb sy" ::: "memory");
    base[offset/4]=value;
    __asm__ volatile("dsb sy" ::: "memory");
}
uint32_t apb(volatile uint32_t *base,unsigned offset) noexcept {
    const uint32_t value=base[offset/4];
    __asm__ volatile("dmb ld" ::: "memory");
    return value;
}
bool relay(uint32_t intid,bool enable) noexcept {
    register uint64_t x0 __asm__("x0")=0x77770008ull;
    register uint64_t x1 __asm__("x1")=intid;
    register uint64_t x2 __asm__("x2")=enable ? 1u : 0u;
    __asm__ volatile("hvc #0" : "+r"(x0) : "r"(x1),"r"(x2) : "memory");
    return x0==0;
}
} // namespace pectin::hevc::hw::irqbus

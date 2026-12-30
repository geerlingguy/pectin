#pragma once
#include <stdint.h>
#include <stddef.h>
#include "vma2_kpi.hpp"

namespace pectin::hevc::hw::bus {
// The only permissible windows inside the shared 16 KiB host page.
// Offset 0 is the IOMMU2 controller, 0xa00 the centralized IOMMUC. IOMMU4 at
// 0x100 belongs to the display and is only set up in display_iommu.cpp.
enum class Reg : uint32_t {
    control=0, root=4, cap=0x14, shoot=0x18, start=0x1c, end=0x20,
    misc=0x24, illegal=0x30, violation=0x34, debug=0x38,
    control4=0x100, root4=0x104, cap4=0x114, start4=0x11c, end4=0x120,
    misc4=0x124, illegal4=0x130, violation4=0x134, debug4=0x138,
    control5=0x180, shared=0xa00
};
// Translation on, with every violation aborted. The same for each unit.
inline constexpr uint32_t operating=(1u<<26)|(1u<<19)|(1u<<16)|(1u<<11)|3u;
inline constexpr uint32_t clear_tlb=4u, clearing=128u, shared_busy=4u;
inline constexpr uint32_t shared_disabled=0x80000000u, shared_enabled=0x80000001u;
bool map_once() noexcept;
// Decoder, camera processor and display use the units at the same time. Whoever
// changes a translation, or judges the registers, holds this. After map_once().
struct Gate {
    Gate() noexcept;
    ~Gate() noexcept;
    Gate(const Gate &)=delete;
    Gate &operator=(const Gate &)=delete;
};
uint32_t read(Reg) noexcept;
void write(Reg,uint32_t) noexcept;
uint64_t usec() noexcept;
void publish(void *,size_t) noexcept;
void acquire(void *,size_t) noexcept;
void barrier() noexcept;
// Requests a flush and waits at most 1 ms for it, since another unit may be
// running. Done is done: being descheduled meanwhile must not look like a fault,
// so the clock only counts while the unit still reports busy.
inline bool settle(Reg reg,uint32_t value,uint32_t request,uint32_t busy,uint32_t expected) noexcept {
    write(reg,value);
    barrier();
    const uint64_t start=usec();
    for (;;) {
        const auto late=usec()-start>=1000;     // before the read it judges
        const auto v=read(reg);
        if ((v&~(busy|request))!=expected) return false;    // includes every fault bit
        if (!(v&busy)) return v==expected;
        if (late) return false;
    }
}
} // namespace pectin::hevc::hw::bus

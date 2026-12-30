#include "display_iommu.hpp"
#include "hevc_bus.hpp"
#include "scanout_storage.hpp"
#include "vma2_kpi.hpp"

// 4 KiB pages, two levels of tables with 1024 entries of four bytes, and one cache
// that all units share.
namespace pectin::display::iommu {
namespace {
using namespace hevc::hw::bus;
constexpr uint32_t page=4096, host_page=16384, entries=1024, pages_per_window=window_bytes/page;
constexpr uint32_t tables=windows*pages_per_window/entries;
constexpr uint32_t valid=1u<<28, enable=1u<<31;
constexpr uint32_t faults=1u<<27|1u<<20|1u<<12;     // stay set until written
constexpr uint64_t ram_end=16ull<<30, aperture=256ull<<20;
static_assert(base>=ram_end && !(base%(4ull<<30)) && windows*window_bytes<=aperture);

// The first level, a page of zeros for reads that go astray, then the second level.
constexpr uint32_t zeros_at=page, tables_at=host_page;
ScanoutStorage memory{};
bool on=false, used=false;

uint32_t *table(uint32_t at) noexcept { return reinterpret_cast<uint32_t *>(memory.pixels+at); }
uint32_t number(uint32_t at) noexcept { return uint32_t((memory.phys+at)/page); }
// Entries without a picture lead to zeros. A read there is harmless and no fault.
void clear(unsigned window,uint32_t from) noexcept {
    auto *entry=table(tables_at)+window*pages_per_window;
    for (uint32_t i=from;i<pages_per_window;++i) entry[i]=valid|number(zeros_at);
    barrier();
}
bool allocate() noexcept {
    if (memory.valid()) return true;
    if (!memory.alloc(tables_at+tables*page,host_page)) return false;
    if (memory.phys+memory.size_bytes>ram_end) { memory.release(); return false; }
    for (uint32_t i=0;i<tables;++i) table(0)[i]=valid|(number(tables_at)+i);
    for (unsigned i=0;i<windows;++i) clear(i,0);
    return true;
}
// Version 4 has two levels. The other fields count address bits above 30.
bool suitable(uint32_t debug) noexcept {
    return (debug&15u)>=4u && (debug>>4&15u)>=6u && (debug>>8&15u)>=6u && (debug&1u<<29);
}
uint32_t bypass_end(uint32_t debug) noexcept { return enable|uint32_t(base>>(debug&1u<<28 ? 22 : 28)); }
constexpr uint32_t cap=enable|uint32_t(((base+aperture)>>28)-1);
uint32_t root() noexcept { return number(0)-uint32_t(base>>32); }
bool programmed() noexcept {
    const auto debug=read(Reg::debug4);
    return suitable(debug) && !(read(Reg::misc4)&enable) && read(Reg::root4)==root() && read(Reg::cap4)==cap &&
        !read(Reg::start4) && read(Reg::end4)==bypass_end(debug) && read(Reg::illegal4)==(enable|number(zeros_at));
}
bool flush() noexcept {
    used=true;
    return settle(Reg::shared,3u,2u,shared_busy,shared_enabled) && programmed() &&
        settle(Reg::control4,operating|clear_tlb,clear_tlb,clearing,operating);
}
bool idle() noexcept { return settle(Reg::control4,faults|clear_tlb,faults|clear_tlb,clearing,0); }
bool switch_on() noexcept {
    const auto debug=read(Reg::debug4);
    if (read(Reg::control4) || !suitable(debug) || !idle()) return false;
    write(Reg::misc4,read(Reg::misc4)&~enable);
    write(Reg::cap4,cap);
    write(Reg::start4,0);
    write(Reg::end4,bypass_end(debug));
    write(Reg::root4,root());
    write(Reg::illegal4,enable|number(zeros_at));
    barrier();
    if (!programmed()) return false;
    on=true;
    return flush();
}
} // namespace

bool map(unsigned window,IOMemoryDescriptor *from,uint64_t bytes) noexcept {
    // The last pages of a window stay zeros, for reads ahead of the picture's end.
    constexpr uint32_t most=pages_per_window-host_page/page;
    if (window>=windows || !from || !bytes || bytes>uint64_t(most)*page || !map_once() || !allocate()) return false;
    auto *entry=table(tables_at)+window*pages_per_window;
    const uint32_t count=uint32_t((bytes+page-1)/page);
    for (uint32_t i=0;i<count;) {
        IOByteCount n=0;
        const uint64_t pa=kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(from,uint64_t(i)*page,&n,0x800u);
        if (!pa || pa%page || n<page || pa>=ram_end || n>ram_end-pa) return false;
        for (uint64_t k=0;k+page<=n && i<count;k+=page) entry[i++]=valid|uint32_t((pa+k)/page);
    }
    clear(window,count);
    Gate g;
    if (on ? flush() : switch_on()) return true;
    klog("[pectin:display] address translation refused: control 0x%x info 0x%x fault 0x%x cache 0x%x\n",
         read(Reg::control4),read(Reg::debug4),read(Reg::violation4),read(Reg::shared));
    return false;
}
void unmap(unsigned window) noexcept {
    if (window<windows && memory.valid()) clear(window,0);
}
void off() noexcept {
    if (!memory.valid()) return;
    Gate g;
    if (on && idle()) on=false;
}
bool sound() noexcept {
    return on ? read(Reg::control4)==operating && programmed() : !read(Reg::control4);
}
bool cache_used() noexcept { return used; }
} // namespace pectin::display::iommu

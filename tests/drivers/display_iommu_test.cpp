// The display's address translation and the decoder's rules about it, both real,
// on simulated registers. A page table entry counts only after a flush.
#include "display_iommu.hpp"
#include "hevc_bus.hpp"
#include "hevc_engine.hpp"
#include "hevc_irq_bus.hpp"
#include "vc_mailbox.hpp"
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <thread>
#include <vector>
using namespace pectin;
using namespace pectin::hevc;
using hw::bus::Reg;
#define CHECK(x) do { if (!(x)) { std::printf("FAILED line %d: %s\n",__LINE__,#x); std::fflush(stdout); std::_Exit(1); } } while (0)
namespace pectin::hevc { extern uint32_t identity_valid; uint32_t identity_valid=1; }
namespace {
struct Memory { uint8_t *cpu; size_t bytes; uint64_t physical; bool scattered; };
std::mutex memories;
std::map<uint64_t,Memory *> everything;
uint64_t next_physical=1ull<<30;
Memory *allocate(size_t n,bool scattered=false) {
    std::lock_guard l(memories);
    n=(n+16383)/16384*16384;
    auto *m=new Memory{static_cast<uint8_t *>(std::aligned_alloc(16384,n)),n,next_physical,scattered};
    std::memset(m->cpu,0,n);
    everything[m->physical]=m;
    next_physical+=(scattered ? 2*n : n)+16384;
    return m;
}
uint32_t word(uint64_t pa) {
    std::lock_guard l(memories);
    auto i=std::prev(everything.upper_bound(pa));
    CHECK(pa-i->first<i->second->bytes);
    uint32_t v;
    std::memcpy(&v,i->second->cpu+(pa-i->first),4);
    return v;
}

// ---- registers ----
std::recursive_mutex chip;
std::map<uint32_t,uint32_t> regs;
std::vector<uint32_t> seen;                     // the display's windows as its cache knows them
uint64_t busy_until=0;                         // a flush takes 2 us, however often it is asked about
unsigned flushes=0;
bool cache_flushed=false;
uint32_t info=0x20804774u;
std::mutex gate;
thread_local bool inside=false;
uint32_t &reg(Reg r) { return regs[uint32_t(r)]; }
void power_up() {
    regs.clear();
    reg(Reg::debug)=0x20804774u; reg(Reg::misc)=reg(Reg::misc4)=0x80003ffcu;
    reg(Reg::cap)=reg(Reg::end)=reg(Reg::cap4)=reg(Reg::end4)=0xfffu;
    reg(Reg::shared)=0x80000000u; reg(Reg::debug4)=info;
}
void walk() {                                   // as the hardware finds an entry
    seen.assign(3*8192,0);
    for (uint32_t i=0;i<seen.size();++i) {
        const uint64_t va=display::iommu::base+uint64_t(i)*4096;
        const uint32_t first=word((uint64_t(reg(Reg::root4))+(va>>32))*4096+(va>>22&1023)*4);
        CHECK(first>>28==1);                    // valid, not writable, small
        seen[i]=word(uint64_t(first&0x0fffffffu)*4096+(va>>12&1023)*4);
        CHECK(seen[i]>>28==1);
    }
}
uint64_t where(uint64_t va) {
    CHECK(reg(Reg::control4)==hw::bus::operating && va>=uint64_t(reg(Reg::end4)&~(1u<<31))<<(info&1u<<28 ? 22 : 28));
    return uint64_t(seen.at((va-display::iommu::base)/4096)&0x0fffffffu)*4096+va%4096;
}
bool passes(uint64_t pa) {                      // the desktop, translation on or off
    return !(reg(Reg::control4)&1) ||
        (!reg(Reg::start4) && pa<uint64_t(reg(Reg::end4)&~(1u<<31))<<(info&1u<<28 ? 22 : 28));
}

// ---- decoder ----
std::atomic<uint32_t> irq{0x444444u};
std::atomic<unsigned> phases{0};
IOInterruptHandlerFn handler;
int nub_storage;
auto *nub=reinterpret_cast<IOService *>(&nub_storage);
std::mutex sleeping;
std::condition_variable wake;
bool woken=false;
uint32_t apb_words[64];
}
namespace pectin::hevc::hw::bus {
bool map_once() noexcept { return true; }
Gate::Gate() noexcept { gate.lock(); inside=true; }
Gate::~Gate() noexcept { inside=false; gate.unlock(); }
uint64_t usec() noexcept {
    return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
}
void publish(void *,size_t) noexcept {}
void acquire(void *,size_t) noexcept {}
void barrier() noexcept { std::atomic_thread_fence(std::memory_order_seq_cst); }
uint32_t read(Reg r) noexcept {
    CHECK(inside);
    std::lock_guard l(chip);
    if (busy_until && usec()>=busy_until) {
        busy_until=0;
        reg(Reg::shared)&=~4u;
        reg(Reg::control)&=~128u;
        reg(Reg::control4)&=~128u;
    }
    return reg(r);
}
void write(Reg r,uint32_t v) noexcept {
    CHECK(inside);
    std::lock_guard l(chip);
    if (r==Reg::shared) {
        CHECK(v==3u);
        reg(r)=0x80000005u;
        cache_flushed=true;
        busy_until=usec()+2;
    } else if (r==Reg::control || r==Reg::control4) {
        constexpr uint32_t faults=1u<<27|1u<<20|1u<<12;
        const uint32_t kept=reg(r)&faults&~v;
        reg(r)=(v&~(faults|4u))|kept|(v&4u ? 128u : 0u);
        busy_until=usec()+2;
        if (r==Reg::control4 && v&1u) {
            CHECK(cache_flushed && v&4u);
            walk();
            ++flushes;
        }
        cache_flushed=false;
    } else {
        CHECK(!(reg(uint32_t(r)>=0x100 ? Reg::control4 : Reg::control)&1u));
        reg(r)=v;
    }
}
}
namespace pectin::hevc::hw::irqbus {
bool map_once() noexcept { return true; }
bool relay(uint32_t,bool) noexcept { return true; }
uint32_t read() noexcept { return irq; }
void write(uint32_t v) noexcept { irq=v&0x44u; }
void issue(volatile uint32_t *,unsigned,uint32_t) noexcept {
    if (irq!=0x44u) return;
    irq=phases++%2 ? 0x54u : 0x45u;
    std::thread([] { handler(nullptr,nullptr,nub,0); }).detach();
}
uint32_t apb(volatile uint32_t *,unsigned at) noexcept { return at==60 ? 0x202u : at==56 ? 0u : 7u; }
}
namespace pectin::hevc::isp {
bool untouched() noexcept { return true; }
bool start() noexcept { return true; }
bool run(const Job &,uint32_t &us) noexcept { us=1; std::this_thread::sleep_for(std::chrono::microseconds(30)); return true; }
}
namespace pectin::mbox {
void query_telemetry(Telemetry &t) noexcept { t={}; t.board_rev=1u<<23|4u<<12; t.temp_millic=50000; }
bool hevc_clocks_hold(uint32_t &v,volatile uint32_t *&m) noexcept { v=0x202; m=apb_words; return true; }
bool hevc_clocks_live() noexcept { return true; }
bool hevc_clocks_owned() noexcept { return true; }
}
extern "C" {
void pectin_darwin_iolog_tramp(const char *f,const uint64_t *,size_t) { if (std::getenv("LOG")) std::fputs(f,stderr); }
IOReturn kpi_IOService_registerInterrupt(IOService *,int,OSObject *,IOInterruptHandlerFn f,void *) { handler=f; return kIOReturnSuccess; }
IOReturn kpi_IOService_enableInterrupt(IOService *,int) { return kIOReturnSuccess; }
int kpi_PE_parse_boot_argn(const char *,void *,int) { return 0; }
IOService *kpi_IOService_getPlatform() { return nullptr; }
bool kpi_IORegistryEntry_setPropU64(void *,const char *,uint64_t,unsigned int) { return true; }
IOBufferMemoryDescriptor *kpi_IOBufferMemoryDescriptor_withOptions(IOOptionBits,size_t n,size_t) {
    return reinterpret_cast<IOBufferMemoryDescriptor *>(allocate(n));
}
void *kpi_IOBufferMemoryDescriptor_getBytesNoCopy(IOBufferMemoryDescriptor *d) { return reinterpret_cast<Memory *>(d)->cpu; }
IOReturn kpi_IOGeneralMemoryDescriptor_prepare(IOMemoryDescriptor *,IODirection) { return kIOReturnSuccess; }
IOReturn kpi_IOGeneralMemoryDescriptor_complete(IOMemoryDescriptor *,IODirection) { return kIOReturnSuccess; }
addr64_t kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(IOMemoryDescriptor *m,IOByteCount o,IOByteCount *n,IOOptionBits) {
    const auto &d=*reinterpret_cast<Memory *>(m);
    CHECK(o<d.bytes);
    if (!d.scattered) { *n=d.bytes-o; return d.physical+o; }
    *n=16384-o%16384;                           // every second page of 16 KiB
    return d.physical+o/16384*32768+o%16384;
}
void kpi_OSObject_release(const OSObject *) {}
IORegistryEntry *kpi_IOBSDRegistryEntryForDeviceTree(const char *) { return reinterpret_cast<IORegistryEntry *>(nub); }
void *kpi_OSMetaClassBase_metaCast(const void *p,const char *) { return const_cast<void *>(p); }
IOSimpleLock *kpi_IOSimpleLockAlloc() { return reinterpret_cast<IOSimpleLock *>(new std::mutex); }
void kpi_IOSimpleLockLock(IOSimpleLock *l) { reinterpret_cast<std::mutex *>(l)->lock(); }
void kpi_IOSimpleLockUnlock(IOSimpleLock *l) { reinterpret_cast<std::mutex *>(l)->unlock(); }
bool kpi_ml_set_interrupts_enabled(bool) { return true; }
void kpi_clock_get_uptime(uint64_t *t) { *t=uint64_t(std::chrono::steady_clock::now().time_since_epoch().count()); }
void kpi_nanoseconds_to_absolutetime(uint64_t ns,uint64_t *t) { *t=ns; }
void kpi_absolutetime_to_nanoseconds(uint64_t t,uint64_t *ns) { *ns=t; }
int kpi_assert_wait_deadline(void *,uint32_t,uint64_t) { std::lock_guard l(sleeping); woken=false; return kThreadWaiting; }
int kpi_thread_block(void (*)(void *,int)) { std::unique_lock l(sleeping); wake.wait(l,[] { return woken; }); return kThreadAwakened; }
int kpi_thread_wakeup_prim(void *,bool,int) { std::lock_guard l(sleeping); woken=true; wake.notify_all(); return 0; }
}
namespace {
IOMemoryDescriptor *descriptor(Memory *m) { return reinterpret_cast<IOMemoryDescriptor *>(m); }
bool sound() { hw::bus::Gate g; return display::iommu::sound(); }
void shows(unsigned window,const Memory &m,uint64_t bytes) {
    std::lock_guard l(chip);
    for (uint64_t o=0;o<bytes;o+=4096) CHECK(where(display::iommu::address(window)+o+123)==m.physical+o/16384*32768+o%16384+123);
    // Reads past the end find zeros, up to the next window.
    for (uint64_t o=(bytes+4095)/4096*4096;o<display::iommu::window_bytes;o+=4096)
        CHECK(!word(where(display::iommu::address(window)+o)));
}
int run_case(const char *name) {
    using namespace display;
    if (!std::strcmp(name,"small-bypass")) info|=1u<<28;
    if (!std::strcmp(name,"old-unit")) info=0x20804773u;
    power_up();
    constexpr uint64_t uhd=3840ull*2160*3+512;
    auto *a=allocate(uhd,true), *b=allocate(uhd,true), *c=allocate(6225920,true), *big=allocate(iommu::window_bytes,true);
    Space space{};
    const hfe_write one[HFE_PHASE1_WRITES]{}, two[HFE_PHASE2_WRITES]{};
    const auto decode=[&] { Took t; return engine::run(space,one,two,7,t); };
    if (!std::strcmp(name,"old-unit")) {
        CHECK(!iommu::map(0,descriptor(a),uhd) && sound() && !reg(Reg::control4));
        CHECK(engine::start() && decode()==Ran::done);
        return 0;
    }
    if (!std::strcmp(name,"foreign")) {         // somebody else has set up the display's unit
        reg(Reg::control4)=hw::bus::operating;
        CHECK(!sound() && !iommu::map(0,descriptor(a),uhd) && reg(Reg::control4)==hw::bus::operating && !engine::start());
        return 0;
    }
    if (!std::strcmp(name,"decoder-first")) CHECK(engine::start() && decode()==Ran::done);
    CHECK(passes(1ull<<30) && passes((16ull<<30)-1) && sound());
    CHECK(iommu::map(0,descriptor(a),uhd) && sound());
    CHECK(reg(Reg::control4)==hw::bus::operating && passes(0) && passes((16ull<<30)-1) && !passes(iommu::base));
    shows(0,*a,uhd);
    CHECK(engine::start() && decode()==Ran::done);
    CHECK(iommu::map(1,descriptor(b),uhd) && iommu::map(2,descriptor(c),6225920));
    shows(0,*a,uhd); shows(1,*b,uhd); shows(2,*c,6225920);
    CHECK(iommu::map(0,descriptor(c),6225920));
    shows(0,*c,6225920); shows(1,*b,uhd);
    CHECK(!iommu::map(3,descriptor(a),uhd) && !iommu::map(0,descriptor(big),iommu::window_bytes) && !iommu::map(0,nullptr,1));
    CHECK(sound() && decode()==Ran::done);
    if (!std::strcmp(name,"fault")) {           // a read that hit nothing: refused, and the decoder stops
        reg(Reg::control4)|=1u<<20;
        CHECK(!sound() && !iommu::map(0,descriptor(a),uhd) && decode()==Ran::dead);
        iommu::off();
        CHECK(sound() && !reg(Reg::control4) && iommu::map(0,descriptor(a),uhd));
        return 0;
    }
    if (!std::strcmp(name,"changed")) {         // on, but not as we set it up
        reg(Reg::end4)+=1;
        CHECK(!sound() && decode()==Ran::dead);
        return 0;
    }
    for (unsigned i=0;i<3;++i) iommu::unmap(i);
    iommu::off();
    CHECK(!reg(Reg::control4) && sound() && reg(Reg::shared)==hw::bus::shared_enabled && decode()==Ran::done);
    iommu::off();

    // Films come and go while the decoder and the camera processor work.
    std::atomic<bool> stop{false};
    std::thread films([&] {
        for (unsigned i=0;i<400;++i) {
            CHECK(iommu::map(i%3,descriptor(i%2 ? c : b),6225920));
            if (i%7==6) { for (unsigned w=0;w<3;++w) iommu::unmap(w); iommu::off(); }
        }
        stop=true;
    });
    std::thread converter([&] { isp::Job j{}; uint32_t us; while (!stop) CHECK(engine::convert(space,j,us)==Ran::done && engine::forget(space)); });
    unsigned pictures=0;
    while (!stop) { CHECK(decode()==Ran::done); ++pictures; }
    films.join(); converter.join();
    CHECK(pictures && !engine::reason() && sound());
    return 0;
}
}
int main(int argc,char **argv) {
    CHECK(argc==2 && !run_case(argv[1]));
    std::printf("PASS display address translation: %s, %u flushes\n",argv[1],flushes);
    std::fflush(stdout);
    std::_Exit(0);
}

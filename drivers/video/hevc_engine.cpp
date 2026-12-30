#include "hevc_engine.hpp"
#include "display_iommu.hpp"
#include "hevc_bus.hpp"
#include "hevc_irq_bus.hpp"
#include "vc_mailbox.hpp"
#include "vma2_kpi.hpp"
namespace pectin::hevc { extern uint32_t identity_valid; }

// Start-up, ownership, IOMMU2 and interrupt rules were tested on the
// Pi 5 C0. There is no reset sequence. The first thing that does
// not match stops all register access for this boot.
namespace pectin::hevc::engine {
namespace {
using namespace pectin;
using hw::bus::Reg;
using hw::bus::read;
using hw::bus::write;
using hw::bus::Gate;
using hw::bus::operating;
using hw::bus::settle;
namespace irqbus=hw::irqbus;
constexpr uint32_t single=1u<<31, cap=0x8000000fu;
constexpr uint32_t debug_c0=0x20804774u, misc_c0=0x80003ffcu;
constexpr uint32_t enabled_hevc=0x44u, latch=0x11u;
constexpr uint64_t ram_end=16ull<<30;
constexpr bool is_bcm2712_board(uint32_t rev) noexcept {
    return ((rev & (1u << 23)) != 0u) && (((rev >> 12) & 0xfu) == 4u);
}
constexpr uint64_t phase_limit=500000000ull;    // ns. A picture needs a few ms

enum : uint32_t { cold, running, dead_state };
uint32_t life=cold, why=0;
bool die(uint32_t line) noexcept {
    uint32_t none=0;
    (void)__atomic_compare_exchange_n(&why,&none,line,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE);
    __atomic_store_n(&life,dead_state,__ATOMIC_RELEASE);
    klog("[pectin:hevc] decoder stopped until reboot, line %u\n",line);
    if (auto *pe=kpi_IOService_getPlatform()) {
        // Reads only, so that a fault can be explained afterwards.
        kpi_IORegistryEntry_setPropU64(pe,"Pi5HEVCDeadControl",read(Reg::control),32u);
        kpi_IORegistryEntry_setPropU64(pe,"Pi5HEVCDeadAddress",read(Reg::violation),32u);
        kpi_IORegistryEntry_setPropU64(pe,"Pi5HEVCDead",line,32u);
    }
    return false;
}
#define MUST(x) do { if (!(x)) return die(__LINE__); } while (0)

volatile uint32_t *apb=nullptr;
uint32_t *root=nullptr, *fault=nullptr;
uint32_t root_page=0, illegal_page=0;
Space *current=nullptr;

// Nobody else on the shared translation cache, except the display with exactly
// the setup of display_iommu.cpp.
bool alone() noexcept { return display::iommu::sound() && !read(Reg::control5); }
bool table(uint32_t *&cpu,uint32_t &page) noexcept {
    // One contiguous host page, no mapper, kept for this boot.
    auto *d=kpi_IOBufferMemoryDescriptor_withOptions(0x883u,host_page,host_page);
    if (!d) return false;
    auto *md=reinterpret_cast<IOMemoryDescriptor *>(d);
    if (kpi_IOGeneralMemoryDescriptor_prepare(md,kIODirectionInOut)==kIOReturnSuccess) {
        IOByteCount n=0;
        const uint64_t pa=kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(md,0,&n,0x800u);
        cpu=static_cast<uint32_t *>(kpi_IOBufferMemoryDescriptor_getBytesNoCopy(d));
        if (pa && !(pa%host_page) && n>=host_page && pa<=ram_end-host_page && cpu) {
            mem_zero(cpu,host_page);
            hw::bus::publish(cpu,host_page);
            page=uint32_t(pa/leaf);
            return true;
        }
        (void)kpi_IOGeneralMemoryDescriptor_complete(md,kIODirectionInOut);
    }
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(d));
    cpu=nullptr;
    return false;
}
bool programmed() noexcept {
    return read(Reg::debug)==debug_c0 && read(Reg::misc)==(misc_c0&~single) && !read(Reg::shoot) &&
        read(Reg::root)==root_page && read(Reg::illegal)==(single|illegal_page) &&
        read(Reg::cap)==cap && !read(Reg::start) && !read(Reg::end);
}
bool translating() noexcept {
    return read(Reg::control)==operating && read(Reg::shared)==hw::bus::shared_enabled && programmed();
}
// Before the first flush. The display may have switched the cache on already.
bool cache_ready() noexcept {
    return read(Reg::shared)==(display::iommu::cache_used() ? hw::bus::shared_enabled : hw::bus::shared_disabled);
}
// Shared cache first, then IOMMU2, which this also enables the first time.
bool translate() noexcept {
    return alone() && settle(Reg::shared,3u,2u,hw::bus::shared_busy,hw::bus::shared_enabled) && programmed() && alone() &&
        settle(Reg::control,operating|hw::bus::clear_tlb,hw::bus::clear_tlb,hw::bus::clearing,operating) && translating();
}
// The firmware is asked at most once a second while jobs run.
uint64_t asked=0;
bool fit() noexcept {
    const auto now=hw::bus::usec();
    if (asked && now-asked<1000000u) return true;
    if (!healthy()) return false;
    asked=now;
    return true;
}
bool clean() noexcept {     // no abandoned access was redirected to the fault page
    hw::bus::acquire(fault,host_page);
    for (unsigned i=0;i<host_page/4;++i) if (fault[i]) return false;
    return true;
}
void publish_root(const Space *s) noexcept {
    for (uint32_t i=0;i<table_count;++i) root[i]=s && i<s->count ? s->l1[i] : 0u;
    hw::bus::publish(root,host_page);
    hw::bus::barrier();
}
// The caller holds the gate. If this is another space, neither unit runs.
bool select(Space &s) noexcept {
    if (current==&s) return true;
    s.reachable=true;       // before the first store, and it stays if this fails
    publish_root(&s);
    if (!translate()) return false;
    if (current) current->reachable=false;
    current=&s;
    return true;
}

// ---- interrupt ----
struct Line {
    IOSimpleLock *lock;
    IOService *nub;
    uint32_t wanted;        // exact word for the running phase, 0 when idle
    bool triggered,pending,broken;
    uint32_t value,consumed,count,status;
    uint64_t began,ended;
} line;
struct Guard {
    bool on;
    Guard() noexcept : on(kpi_ml_set_interrupts_enabled(false)) { kpi_IOSimpleLockLock(line.lock); }
    ~Guard() noexcept { kpi_IOSimpleLockUnlock(line.lock); kpi_ml_set_interrupts_enabled(on); }
};
void isr(OSObject *,void *,IOService *nub,int source) noexcept {
    uint64_t now=0;
    kpi_clock_get_uptime(&now);
    kpi_IOSimpleLockLock(line.lock);
    const uint32_t value=irqbus::read();
    // Acknowledge only our own latches and leave everything masked until the
    // next arm. Any other bit, a second or an unasked interrupt is final.
    irqbus::write(value&latch);
    if (irqbus::read() || source || nub!=line.nub || line.pending || !line.triggered ||
        !line.wanted || value!=line.wanted) line.broken=true;
    if (!line.broken && line.wanted==0x45u) {
        line.consumed=irqbus::apb(apb,116);
        line.count=irqbus::apb(apb,112);
        line.status=irqbus::apb(apb,56);
    }
    line.value=value;
    line.ended=now;
    line.triggered=false;
    line.wanted=0;
    line.pending=true;
    (void)kpi_thread_wakeup_prim(&line.pending,true,kThreadAwakened);
    kpi_IOSimpleLockUnlock(line.lock);
}
bool bind() noexcept {
    auto *entry=kpi_IOBSDRegistryEntryForDeviceTree("/arm-io/hevc");
    if (!entry) return false;
    line.nub=static_cast<IOService *>(kpi_OSMetaClassBase_metaCast(entry,"IOService"));
    line.lock=kpi_IOSimpleLockAlloc();
    if (!line.nub || !line.lock || !irqbus::map_once()) return false;
    // Exact C0 startup word, then the two-way mask test. No source is foreign.
    if (irqbus::read()!=0x444444u || irqbus::read()!=0x444444u) return false;
    irqbus::write(0);
    if (irqbus::read() || irqbus::read()) return false;
    irqbus::write(enabled_hevc);
    const auto on=irqbus::read();
    irqbus::write(0);
    if (on!=enabled_hevc || irqbus::read()) return false;
    // The handler and its state are static and stay registered until reboot.
    return kpi_IOService_registerInterrupt(line.nub,0,reinterpret_cast<OSObject *>(line.nub),isr,nullptr)==kIOReturnSuccess &&
        kpi_IOService_enableInterrupt(line.nub,0)==kIOReturnSuccess && irqbus::relay(130,true);
}
// Writes one phase, starts it and sleeps until its interrupt.
bool phase(const hfe_write *w,unsigned n,uint32_t wanted) noexcept {
    for (unsigned i=0;i<n-1;++i) irqbus::issue(apb,w[i].reg,w[i].value);
    uint64_t limit=0,now=0;
    kpi_nanoseconds_to_absolutetime(phase_limit,&limit);
    bool block=false;
    {
        Guard g;
        if (line.broken || line.pending || line.triggered || line.wanted || irqbus::read()) return false;
        irqbus::write(enabled_hevc);
        if (irqbus::read()!=enabled_hevc) { irqbus::write(0); return false; }
        line.wanted=wanted;
        line.triggered=true;
        kpi_clock_get_uptime(&now);
        line.began=now;
        irqbus::issue(apb,w[n-1].reg,w[n-1].value);
    }
    const uint64_t deadline=now+limit;
    {
        Guard g;
        if (!line.pending) block=kpi_assert_wait_deadline(&line.pending,kThreadUnint,deadline)==kThreadWaiting;
    }
    if (block) (void)kpi_thread_block(nullptr);
    Guard g;
    // A late wake-up is not a timeout. Only a missing interrupt is.
    if (!line.pending) { irqbus::write(0); line.broken=true; line.wanted=0; return false; }
    line.pending=false;
    return !line.broken && line.value==wanted;
}
uint32_t micros(uint64_t from,uint64_t to) noexcept {
    uint64_t ns=0;
    if (to>from) kpi_absolutetime_to_nanoseconds(to-from,&ns);
    return uint32_t(ns/1000u);
}
} // namespace

uint32_t reason() noexcept { return __atomic_load_n(&why,__ATOMIC_ACQUIRE); }
bool usable() noexcept {
    uint32_t on=1;
    (void)kpi_PE_parse_boot_argn("pi5_hevc_irq",&on,sizeof(on));
    return __atomic_load_n(&life,__ATOMIC_ACQUIRE)!=dead_state &&
        __atomic_load_n(&pectin::hevc::identity_valid,__ATOMIC_ACQUIRE)!=0u &&
        on!=0u;
}
bool suitable() noexcept {
    mbox::Telemetry t;
    mbox::query_telemetry(t);
    return is_bcm2712_board(t.board_rev);
}
bool healthy() noexcept {
    mbox::Telemetry t;
    mbox::query_telemetry(t);
    return is_bcm2712_board(t.board_rev) && t.temp_millic && t.temp_millic<75000u;
}
bool start() noexcept {
    if (!usable()) return false;
    if (__atomic_load_n(&life,__ATOMIC_ACQUIRE)==running) return true;
    // Up to here a refusal can be repeated later. No decoder access yet.
    if (!healthy()) return false;
    if ((!root && !table(root,root_page)) || (!fault && !table(fault,illegal_page)) ||
        !hw::bus::map_once()) return false;
    // Both clocks are requested once per boot. From here every failure is final.
    uint32_t version=0;
    MUST(mbox::hevc_clocks_hold(version,apb));
    MUST(version==0x202u && apb);
    MUST(mbox::hevc_clocks_live() && isp::untouched());
    Gate g;
    MUST(alone());
    // The exact disabled C0 state, so nobody else has ever set up IOMMU2.
    MUST(read(Reg::debug)==debug_c0 && read(Reg::misc)==misc_c0 && !read(Reg::control) && !read(Reg::shoot));
    MUST(!read(Reg::root) && !read(Reg::illegal) && !read(Reg::start));
    MUST(read(Reg::cap)==0xfffu && read(Reg::end)==0xfffu && cache_ready());
    MUST(irqbus::apb(apb,60)==0x202u);
    MUST(bind());
    // Enable translation with an empty root table: nothing is reachable.
    write(Reg::misc,misc_c0&~single);
    write(Reg::cap,cap);
    write(Reg::root,root_page);
    write(Reg::start,0);
    write(Reg::end,0);
    write(Reg::illegal,single|illegal_page);
    hw::bus::barrier();
    MUST(programmed() && !read(Reg::control) && cache_ready());
    MUST(translate());
    // Only now can the camera processor reach nothing but what we map.
    MUST(isp::start());
    __atomic_store_n(&life,running,__ATOMIC_RELEASE);
    klog("[pectin:hevc] service ready\n");
    return true;
}
bool isolate(Space &s) noexcept {
    if (!s.reachable) return true;
    if (__atomic_load_n(&life,__ATOMIC_ACQUIRE)!=running || current!=&s) return false;
    Gate g;
    publish_root(nullptr);
    MUST(translate());
    s.reachable=false;
    current=nullptr;
    return true;
}
namespace {
bool sound() noexcept {
    Gate g;
    return alone() && translating() && clean();
}
Ran stop(uint32_t line) noexcept { (void)die(line); return Ran::dead; }
}
#undef MUST
#define MUST(x) do { if (!(x)) return stop(__LINE__); } while (0)
Ran run(Space &s,const hfe_write (&one)[HFE_PHASE1_WRITES],const hfe_write (&two)[HFE_PHASE2_WRITES],
        uint32_t commands,Took &t) noexcept {
    t={0,0,0,0};
    if (__atomic_load_n(&life,__ATOMIC_ACQUIRE)!=running) return Ran::dead;
    // Heat only refuses this job. A lost clock is final.
    if (!mbox::hevc_clocks_live() || !fit()) { MUST(mbox::hevc_clocks_owned()); return Ran::refused; }
    {
        Gate g;
        MUST(alone() && translating());
        MUST(select(s));
    }
    MUST(irqbus::apb(apb,60)==0x202u);
    MUST(phase(one,HFE_PHASE1_WRITES,0x45u));
    const uint64_t began=line.began;
    t.entropy=micros(line.began,line.ended);
    t.status=line.status;
    MUST(line.count==commands && line.consumed<=commands);
    MUST(sound());
    // The vendor driver treats this as a failed picture on a healthy decoder.
    if (line.consumed!=commands) return Ran::stream;
    if (!mbox::hevc_clocks_live()) { MUST(mbox::hevc_clocks_owned()); return Ran::refused; }
    MUST(phase(two,HFE_PHASE2_WRITES,0x54u));
    t.rebuild=micros(line.began,line.ended);
    t.total=micros(began,line.ended);
    MUST(mbox::hevc_clocks_owned() && sound());
    return Ran::done;
}
Ran convert(Space &s,const isp::Job &j,uint32_t &us) noexcept {
    us=0;
    if (__atomic_load_n(&life,__ATOMIC_ACQUIRE)!=running) return Ran::dead;
    {
        Gate g;
        MUST(alone() && translating());
        MUST(select(s));
        MUST(translate());      // the output was just mapped
    }
    if (!mbox::hevc_clocks_live()) { MUST(mbox::hevc_clocks_owned()); return Ran::refused; }
    MUST(isp::run(j,us));
    MUST(sound());
    return Ran::done;
}
#undef MUST
bool forget(Space &s) noexcept {
    if (__atomic_load_n(&life,__ATOMIC_ACQUIRE)!=running) return false;
    Gate g;
    // A space that is not in force was flushed when it was replaced.
    return current!=&s || translate() || die(__LINE__);
}
} // namespace pectin::hevc::engine

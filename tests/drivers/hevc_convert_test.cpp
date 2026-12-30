// Several programs decode, convert, close and crash at once against the real
// service. Below it, a decoder and a camera processor of which only the rules
// are real: who may run together, and what must be mapped when.
#include "hevc_engine.hpp"
#include "hevc_service.hpp"
#include "hevc_uapi.h"
#include "v3d71_hw.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <random>
#include <thread>
#include <unistd.h>
#include <vector>
using namespace pectin;
using namespace pectin::hevc;
#define CHECK(x) do { if (!(x)) { std::printf("FAILED line %d: %s\n",__LINE__,#x); std::fflush(stdout); std::_Exit(1); } } while (0)
namespace {
thread_local std::mt19937 dice(std::random_device{}());
uint32_t below(uint32_t n) { return uint32_t(dice()%n); }
void nap(uint32_t us) { std::this_thread::sleep_for(std::chrono::microseconds(below(us)+1)); }

// ---- memory: every descriptor has its own range of physical addresses ----
struct Object { std::atomic<int> references{1}; virtual ~Object()=default; };
struct Descriptor : Object {
    uint8_t *cpu; size_t bytes; uint64_t physical; std::atomic<int> wired{0};
    explicit Descriptor(size_t n);
    ~Descriptor() override;
};
struct Mapping : Object { Descriptor *of; };
std::mutex memory;
uint64_t next_physical=1u<<30;
std::map<uint64_t,Descriptor *> everything;
Descriptor::Descriptor(size_t n) : cpu(static_cast<uint8_t *>(std::aligned_alloc(16384,(n+16383)/16384*16384))), bytes(n) {
    std::lock_guard l(memory);
    physical=next_physical;
    everything[physical]=this;
    next_physical+=(n+16383)/16384*16384+16384;
}
Descriptor::~Descriptor() {
    std::lock_guard l(memory);
    everything.erase(physical);
    std::free(cpu);
}
uint8_t *at(uint64_t address) {         // of tables, by the hardware
    std::lock_guard l(memory);
    auto i=everything.upper_bound(address);
    CHECK(i!=everything.begin());
    --i;
    CHECK(address<i->first+i->second->bytes);
    return i->second->cpu+(address-i->first);
}
struct Surface : Object {
    Descriptor *memory;
    std::atomic<bool> cleaned{false}, written{false};
    explicit Surface(size_t n) : memory(new Descriptor(n)) {}
    ~Surface() override { delete memory; }
};
constexpr uint32_t width=64, height=64, surface_bytes=1u<<16, surfaces=9;
Surface *surface[surfaces];
Surface *of(const void *p) { for (auto *s:surface) if (s->memory->cpu==p) return s; return nullptr; }

// ---- the two units ----
std::atomic<Space *> decoding{nullptr}, converting{nullptr};
std::atomic<bool> dead{false};
std::atomic<unsigned> starts{0}, together{0}, converted{0};
std::atomic<int> die_after{-1};
// For the part that is not random: nothing fails, and the camera processor
// keeps its picture until it is let go.
std::atomic<bool> steady{false}, hold{false};
std::atomic<int> asleep{0};
std::vector<Surface *> order;           // of the pictures in the camera processor
uint32_t entry(const Space &s,uint64_t address) {
    CHECK(address>>22<s.count);
    const auto l1=s.l1[address>>22];
    CHECK(l1&pte_valid);
    return reinterpret_cast<const uint32_t *>(at(uint64_t(l1&~(pte_valid|pte_write))*leaf))[address/leaf%1024];
}
uint64_t where(const Space &s,uint64_t address,bool write) {
    const auto e=entry(s,address);
    CHECK((e&pte_valid) && (!write || (e&pte_write)));
    return uint64_t(e&~(pte_valid|pte_write))*leaf+address%leaf;
}
}

extern "C" {
struct Waiting { std::condition_variable_any wake; unsigned turn=0; };
struct pectin_test_lock { std::mutex mutex; std::map<void *,Waiting> events; };
IOLock *kpi_IOLockAlloc() { return reinterpret_cast<IOLock *>(new pectin_test_lock); }
void kpi_IOLockLock(IOLock *l) { reinterpret_cast<pectin_test_lock *>(l)->mutex.lock(); }
void kpi_IOLockUnlock(IOLock *l) { reinterpret_cast<pectin_test_lock *>(l)->mutex.unlock(); }
int kpi_IOLockSleepDeadline(IOLock *lock,void *event,uint64_t deadline,uint32_t kind) {
    auto &l=*reinterpret_cast<pectin_test_lock *>(lock);
    if (kind==2 && !steady && !below(200)) { l.mutex.unlock(); nap(50); l.mutex.lock(); return 2; }    // interrupted
    auto &e=l.events[event];
    const auto turn=e.turn;
    const auto woken=[&] { return e.turn!=turn; };      // never without a wake-up, so a lost one shows
    if (!deadline) { ++asleep; e.wake.wait(l.mutex,woken); --asleep; return kThreadAwakened; }
    return e.wake.wait_until(l.mutex,std::chrono::steady_clock::time_point(std::chrono::nanoseconds(deadline)),woken)
        ? kThreadAwakened : kThreadTimedOut;
}
int kpi_IOLockSleep(IOLock *l,void *event,uint32_t kind) { return kpi_IOLockSleepDeadline(l,event,0,kind); }
void kpi_IOLockWakeup(IOLock *l,void *event,bool) {
    auto &e=reinterpret_cast<pectin_test_lock *>(l)->events[event];
    ++e.turn;
    e.wake.notify_all();
}
void kpi_clock_get_uptime(uint64_t *t) { *t=uint64_t(std::chrono::steady_clock::now().time_since_epoch().count()); }
void kpi_nanoseconds_to_absolutetime(uint64_t ns,uint64_t *t) { *t=ns; }
void *kpi_IOCreateThread(IOThreadFunc f,void *a) { std::thread(f,a).detach(); return &decoding; }
void *kpi_IOMallocData(size_t n) { return std::malloc(n); }
void kpi_IOFreeData(void *p,size_t) { std::free(p); }
IOService *kpi_IOService_getPlatform() { return nullptr; }
bool kpi_IORegistryEntry_setPropU64(void *,const char *,uint64_t,unsigned int) { return true; }
IOBufferMemoryDescriptor *kpi_IOBufferMemoryDescriptor_withOptions(IOOptionBits,size_t n,size_t) {
    return reinterpret_cast<IOBufferMemoryDescriptor *>(new Descriptor(n));
}
void *kpi_IOBufferMemoryDescriptor_getBytesNoCopy(IOBufferMemoryDescriptor *d) { return reinterpret_cast<Descriptor *>(d)->cpu; }
IOByteCount kpi_IOMemoryDescriptor_getLength(const IOMemoryDescriptor *d) { return reinterpret_cast<const Descriptor *>(d)->bytes; }
IOReturn kpi_IOGeneralMemoryDescriptor_prepare(IOMemoryDescriptor *d,IODirection) { ++reinterpret_cast<Descriptor *>(d)->wired; return kIOReturnSuccess; }
IOReturn kpi_IOGeneralMemoryDescriptor_complete(IOMemoryDescriptor *d,IODirection) {
    CHECK(--reinterpret_cast<Descriptor *>(d)->wired>=0);
    return kIOReturnSuccess;
}
addr64_t kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(IOMemoryDescriptor *m,IOByteCount o,IOByteCount *n,IOOptionBits) {
    const auto &d=*reinterpret_cast<Descriptor *>(m);
    CHECK(o<d.bytes);
    *n=16384-o%16384;
    return d.physical+o;
}
IOMemoryMap *kpi_IOMemoryDescriptor_map(IOMemoryDescriptor *d,IOOptionBits) {
    auto *m=new Mapping;
    m->of=reinterpret_cast<Descriptor *>(d);
    return reinterpret_cast<IOMemoryMap *>(m);
}
uintptr_t kpi_IOMemoryMap_getVirtualAddress(IOMemoryMap *m) { return uintptr_t(reinterpret_cast<Mapping *>(m)->of->cpu); }
IOMemoryDescriptor *kpi_IOSurface_getMemoryDescriptor(const IOSurface *s) {
    return reinterpret_cast<IOMemoryDescriptor *>(reinterpret_cast<const Surface *>(s)->memory);
}
void kpi_OSObject_release(const OSObject *o) {
    auto *x=const_cast<Object *>(reinterpret_cast<const Object *>(o));
    const int left=--x->references;
    CHECK(left>=0);
    if (!left) delete x;
}
// The stream is not under test here.
bool hfe_check_fifo(const hfe_picture *,const hfe_buffers *,const uint64_t *) { return true; }
hfe_status hfe_registers(const hfe_picture *,const hfe_buffers *,hfe_write *,hfe_write *) { return HFE_OK; }
}
namespace pectin::v3d {
struct Buffer { Descriptor *memory; bool mapped=false; };
bool codec_pin(uint32_t handle,uintptr_t,size_t need,CodecPin &out) noexcept {
    auto *d=new Descriptor(std::max<size_t>(need,16384));
    static const volatile bool never=false;
    out={handle,reinterpret_cast<IOMemoryDescriptor *>(d),d->cpu,d->bytes,&never};
    return true;
}
void codec_unpin(CodecPin &p,bool abandon) noexcept {
    CHECK(abandon==dead || !abandon);
    if (!abandon) delete reinterpret_cast<Descriptor *>(p.md);
    p.handle=0;
}
IOSurface *codec_surface(uint32_t id,task_t) noexcept {
    if (!id || id>surfaces) return nullptr;
    ++surface[id-1]->references;
    return reinterpret_cast<IOSurface *>(surface[id-1]);
}
}
namespace pectin::hevc::hw::bus {
uint64_t usec() noexcept { return uint64_t(std::chrono::steady_clock::now().time_since_epoch().count())/1000; }
void publish(void *p,size_t) noexcept { if (auto *s=of(p)) { CHECK(!s->written); s->cleaned=true; } }
void acquire(void *p,size_t) noexcept { if (auto *s=of(p)) { CHECK(s->written); s->written=false; } }
}
namespace pectin::hevc::engine {
bool usable() noexcept { return !dead; }
bool suitable() noexcept { return true; }
bool healthy() noexcept { return true; }
bool start() noexcept { return !dead; }
uint32_t reason() noexcept { return 0; }
namespace { std::atomic<Space *> current{nullptr}; }
void enter(Space &s,std::atomic<Space *> &mine,std::atomic<Space *> &other) {
    Space *none=nullptr;
    CHECK(mine.compare_exchange_strong(none,&s));       // one at a time
    if (auto *o=other.load()) { CHECK(o==&s); ++together; }     // and both only for one session
    if (auto *old=current.exchange(&s); old!=&s) {
        if (old) old->reachable=false;
        s.reachable=true;
    }
    ++starts;
}
Ran run(Space &s,const hfe_write (&)[HFE_PHASE1_WRITES],const hfe_write (&)[HFE_PHASE2_WRITES],uint32_t,Took &t) noexcept {
    t={};
    if (dead) return Ran::dead;
    enter(s,decoding,converting);
    nap(300);
    CHECK(decoding.exchange(nullptr)==&s);
    return steady || below(50) ? Ran::done : Ran::stream;
}
Ran convert(Space &s,const isp::Job &j,uint32_t &us) noexcept {
    us=0;
    if (dead) return Ran::dead;
    enter(s,converting,decoding);
    // Input and tiles readable, output writable, and all of one surface.
    const auto &p=j.picture;
    const uint64_t luma=where(s,j.output[0],true), base=luma/16384*16384;
    (void)where(s,j.input[0],false);
    (void)where(s,j.input[1],false);
    (void)where(s,j.tiles+j.count*sizeof(isp::Tile)-1,false);
    Surface *to=nullptr;
    for (auto *x:surface) if (x->memory->physical==base) to=x;
    CHECK(to && to->memory->wired>0 && to->cleaned.exchange(false));
    for (int k=0;k<2;++k) for (uint32_t y=0;y<p.shown_height>>k;++y)
        CHECK(where(s,j.output[k]+y*p.stride[k],true)==base+(j.output[k]-j.output[0])+luma%16384+y*p.stride[k]);
    if (steady) order.push_back(to);
    while (hold) nap(50);
    nap(200);
    CHECK(converting.exchange(nullptr)==&s);
    if (die_after>=0 && !die_after--) { dead=true; return Ran::dead; }
    if (!steady && !below(40)) return Ran::refused;
    to->written=true;
    ++converted;
    us=100;
    return Ran::done;
}
bool forget(Space &s) noexcept {
    CHECK(!converting);
    // Behind the tiles and their guard, nothing of the window is left.
    for (uint64_t a=0;a<uint64_t(s.count)<<22;a+=leaf) if (const auto e=entry(s,a))
        for (auto *x:surface) CHECK(uint64_t(e&~(pte_valid|pte_write))*leaf-x->memory->physical>=surface_bytes);
    return !dead;
}
bool isolate(Space &s) noexcept {
    CHECK(!decoding && !converting);
    if (!s.reachable) return true;
    if (dead) return false;
    CHECK(current.exchange(nullptr)==&s);
    s.reachable=false;
    return true;
}
}

namespace {
struct Reply { IOReturn r; uint64_t v[2]; };
Reply call(uintptr_t owner,uint32_t selector,std::vector<uint64_t> in,const void *structure,size_t bytes,uint32_t results) {
    Reply y{};
    IOExternalMethodArguments a{};
    a.scalarInput=in.data();
    a.scalarInputCount=uint32_t(in.size());
    a.structureInput=structure;
    a.structureInputSize=uint32_t(bytes);
    a.scalarOutput=y.v;
    a.scalarOutputCount=results;
    y.r=service::call(owner,&decoding,selector,a);
    return y;
}
mh_convert request(uint64_t session,uint32_t frame,uint32_t id) {
    return {MH_VERSION,uint32_t(session),frame,id,0,0,width,height,{0,8192},{128,128}};
}
Reply decode(uintptr_t owner,uint64_t session,uint32_t slot,uint32_t frame) {
    struct __attribute__((packed)) { mh_job j; uint64_t fifo[2]; } m{};
    m.j.version=MH_VERSION;
    m.j.session=uint32_t(session);
    m.j.bitstream=slot;
    m.j.bitstream_bytes=64;
    m.j.fifo_entries=2;
    m.j.config2=0x88u|4u<<10|2u<<16;
    m.j.frame=uint8_t(frame);
    m.j.log2_ctb=4;
    return call(owner,MH_SEL_SUBMIT,{},&m,sizeof(m),1);
}
uint64_t open(uintptr_t owner) {
    mh_open o{MH_VERSION,width,height,8,6,2,{},{}};
    for (uint32_t i=0;i<6;++i) o.frame_bo[i]=i+1;
    for (uint32_t i=0;i<2;++i) o.bitstream_bo[i]=i+10;
    const auto y=call(owner,MH_SEL_OPEN,{},&o,sizeof(o),1);
    CHECK(y.r==kIOReturnSuccess || dead);
    return y.v[0];
}
// Always has jobs waiting and never takes a picture, as after a jump.
void greedy(uintptr_t owner,const std::atomic<bool> &stop) {
    const auto id=open(owner);
    for (uint32_t i=0;!stop;++i) while (!stop && decode(owner,id,i%2,i%6).r==kIOReturnBusy) nap(20);
    service::close_owner(owner);
}
std::atomic<unsigned> most{0};
void program(uintptr_t owner,unsigned rounds,uint32_t own) {
    for (unsigned n=0;n<rounds;++n) {
        const auto id=open(owner);
        if (dead) return;
        std::atomic<bool> stop{false};
        // A second thread that misbehaves: any frame, at any time.
        std::thread other([&] { while (!stop) {
            const auto c=request(id,below(7),own);
            const auto r=call(owner,MH_SEL_CONVERT,{},&c,sizeof(c),1).r;
            CHECK(r==kIOReturnSuccess || r==kIOReturnBusy || r==kIOReturnNotReady || r==kIOReturnAborted ||
                  r==kIOReturnNotOpen || r==kIOReturnBadArgument || (r==kIOReturnOffline && dead));
            if (stop) break;
            nap(400);
        } });
        // Take the picture that used a buffer before it is used again. Two threads
        // do that for pictures that follow each other, as in the plug-in.
        const unsigned pictures=20+below(40);
        uint64_t serial[2]={};
        std::thread taker[2];
        const auto take=[&,id](uint64_t job,uint32_t frame,uint32_t to) {
            uint64_t state=MH_PENDING;
            while (state==MH_PENDING) {
                const auto w=call(owner,MH_SEL_WAIT,{id,job,50000},nullptr,0,2);
                CHECK(w.r==kIOReturnSuccess || w.r==kIOReturnAborted);
                if (w.r==kIOReturnSuccess) state=w.v[0];
            }
            const auto c=request(id,frame,to);
            if (state==MH_DONE) for (;;) {
                const unsigned before=starts;
                const auto r=call(owner,MH_SEL_CONVERT,{},&c,sizeof(c),1);
                if (dead) break;
                if (r.r==kIOReturnSuccess) {
                    CHECK(r.v[0]==100);
                    for (unsigned was=most,now=starts-before;was<now && !most.compare_exchange_weak(was,now);) {}
                }
                if (r.r!=kIOReturnBusy && r.r!=kIOReturnAborted) { CHECK(!r.r || r.r==kIOReturnNotReady); break; }
                nap(20);
            }
        };
        for (unsigned i=0;i<pictures && !dead;++i) {
            const uint32_t slot=i%2, frame=i%6;
            if (taker[slot].joinable()) taker[slot].join();
            const auto s=decode(owner,id,slot,frame);
            if (dead) break;
            CHECK(s.r==kIOReturnSuccess);
            serial[slot]=s.v[0];
            taker[slot]=std::thread(take,serial[slot],frame,own+1+slot);
        }
        for (auto &x:taker) if (x.joinable()) x.join();
        if (below(2)) {
            const auto r=call(owner,MH_SEL_CLOSE,{id},nullptr,0,0).r;
            CHECK(r==kIOReturnSuccess);
        } else service::close_owner(owner);     // the program crashed, perhaps in the middle of a call
        stop=true;
        other.join();
    }
}
void everybody(unsigned rounds) {
    std::thread t[3];
    for (uint32_t i=0;i<3;++i) t[i]=std::thread(program,uintptr_t(i+1),rounds,1+3*i);
    for (auto &x:t) x.join();
}
// ---- two calls for one film, step by step ----
template <class F> void until(F &&f) { while (!f()) nap(50); }
void ready(uintptr_t owner,uint64_t id,uint32_t slot,uint32_t frame) {
    const auto s=decode(owner,id,slot,frame);
    CHECK(s.r==kIOReturnSuccess);
    until([&] { return call(owner,MH_SEL_WAIT,{id,s.v[0],0},nullptr,0,2).v[0]==MH_DONE; });
}
struct Call {
    std::atomic<bool> done{false};
    IOReturn r=0;
    std::thread thread;
    Call(uintptr_t owner,uint64_t id,uint32_t frame,uint32_t to) : thread([=,this] {
        const auto c=request(id,frame,to);
        r=call(owner,MH_SEL_CONVERT,{},&c,sizeof(c),1).r;
        done=true;
    }) {}
    IOReturn end() { thread.join(); return r; }
};
void step_by_step() {
    steady=true;
    const int idle=1;                   // the worker of the service, waiting for jobs
    until([&] { return asleep==idle; });
    for (const bool crash:{false,true}) {
        const auto film=open(11), other=open(12);
        for (uint32_t i=0;i<3;++i) ready(11,film,i%2,i);
        ready(12,other,0,0);
        until([&] { return asleep==idle; });
        order.clear();
        hold=true;
        Call one(11,film,0,1);
        until([] { return converting!=nullptr; });
        Call two(11,film,1,2);
        until([&] { return asleep==idle+1; });
        // Its surface is wired and clean, but the hardware cannot see it yet.
        CHECK(surface[1]->memory->wired==1 && surface[1]->cleaned && !surface[1]->written);
        CHECK(order.size()==1 && !one.done && !two.done);
        const auto c=request(film,2,3);
        CHECK(call(11,MH_SEL_CONVERT,{},&c,sizeof(c),1).r==kIOReturnBusy);
        // Another film came later, so it goes last.
        Call last(12,other,0,4);
        until([&] { return asleep==idle+2; });
        if (!crash) {
            hold=false;
            CHECK(!one.end() && !two.end() && !last.end());
            CHECK((order==std::vector<Surface *>{surface[0],surface[1],surface[3]}));
            hold=true;                  // both places are free again
            Call three(11,film,2,3), four(11,film,0,1);
            until([&] { return converting!=nullptr && asleep==idle+1; });
            ready(11,film,0,4);         // the decoder goes on beside them
            hold=false;
            CHECK(!three.end() && !four.end());
        }
        if (crash) {
            // The waiting call leaves at once, the picture in the hardware is
            // finished first, and only then is the film gone.
            std::atomic<bool> gone{false};
            std::thread close([&] { service::close_owner(11); gone=true; });
            CHECK(two.end()==kIOReturnNotOpen);
            nap(5000);
            CHECK(!gone && !one.done && surface[0]->memory->wired==1 && !surface[1]->memory->wired);
            surface[1]->cleaned=false;
            hold=false;
            CHECK(!one.end());
            close.join();
            CHECK(!last.end() && (order==std::vector<Surface *>{surface[0],surface[3]}));
        }
        service::close_owner(11);
        service::close_owner(12);
        for (auto *s:surface) CHECK(s->references==1 && !s->memory->wired && !s->written);
    }
    steady=false;
    std::puts("PASS one film gets a picture ready while the camera processor has the one before, in order, and closes in between");
}
}
int main() {
    alarm(60);         // a program that waits forever
    for (auto &s:surface) s=new Surface(surface_bytes);
    CHECK(service::init());
    std::atomic<bool> stop{false};
    std::thread always([&] { greedy(4,stop); });
    everybody(15);
    stop=true;
    always.join();
    CHECK(converted>300 && together>100);
    for (auto *s:surface) CHECK(s->references==1 && !s->memory->wired && !s->written);
    CHECK(!engine::current);
    std::printf("PASS %u conversions, %u starts beside the other unit, at most %u starts during one call\n",
                converted.load(),together.load(),most.load());
    CHECK(most<100);    // nobody starves
    step_by_step();
    die_after=40;
    everybody(1000);
    CHECK(dead);
    int kept=0;
    for (auto *s:surface) kept+=s->references-1;
    CHECK(kept>=1);     // the hardware may still write to it
    std::puts("PASS after a failure of the camera processor every call returns and its surface is never freed");
    std::fflush(stdout);
    std::_Exit(0);      // the worker of the service never ends
}

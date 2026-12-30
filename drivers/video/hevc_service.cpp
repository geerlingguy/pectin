#include "hevc_service.hpp"
#include "hevc_engine.hpp"
#include "hevc_bus.hpp"
#include "v3d71_hw.hpp"
extern "C" {
#include "check.h"
}
#include "hevc_uapi.h"

// Clang lowers large initializers and copies to these. Keep them inside.
extern "C" __attribute__((visibility("hidden"),noinline)) void *memset(void *dst,int value,size_t n) noexcept {
    volatile auto *b=static_cast<volatile uint8_t *>(dst);
    for (size_t i=0;i<n;++i) b[i]=uint8_t(value);
    return dst;
}
extern "C" __attribute__((visibility("hidden"),noinline)) void *memcpy(void *dst,const void *src,size_t n) noexcept {
    volatile auto *d=static_cast<volatile uint8_t *>(dst);
    const auto *s=static_cast<const uint8_t *>(src);
    for (size_t i=0;i<n;++i) d[i]=s[i];
    return dst;
}

namespace pectin::hevc::service {
namespace {
using namespace pectin;
using v3d::CodecPin;
constexpr uint32_t max_sessions=4, max_queue=max_sessions*MH_MAX_BITSTREAMS, history=16;
constexpr uint32_t map_anywhere=1u, map_read_only=0x1000u;    // kIOMapAnywhere, kIOMapReadOnly
constexpr uint32_t fifo_bytes=MH_MAX_FIFO*8u, max_stream=16u<<20;
constexpr uint32_t tiles_at=fifo_bytes*MH_MAX_BITSTREAMS+host_page;     // behind the FIFOs and a page of zeros, one page per call
constexpr uint64_t max_wait_us=10000000u;
constexpr uint64_t output_limit=64u<<20;    // address space for the surface of a conversion
constexpr uint32_t abort_safe=2u;           // THREAD_ABORTSAFE: a killed client leaves
constexpr IOReturn not_permitted=IOReturn(0xe00002e2u);
static_assert(MH_BITSTREAM_BASE==guard && MH_BITSTREAM_BASE==HFE_MIN_IOVA && sizeof(uint64_t)*MH_MAX_FIFO==65536u);
static_assert(sizeof(isp::Tile)*isp::max_tiles<=host_page);
static_assert(uint32_t(MH_MAX_FRAMES)<=uint32_t(HFE_MAX_SLOTS) && uint32_t(MH_MAX_REFS)==uint32_t(HFE_MAX_REFS));

struct Memory { IOMemoryDescriptor *md; uint8_t *cpu; size_t bytes; bool prepared; };
enum Content : uint8_t { none, waiting, good, failed };
struct Frame {
    CodecPin pin;
    uint64_t writer;                    // last accepted job that writes it
    Content accepted, actual;           // after all accepted jobs, and right now
    bool accepted_motion, actual_motion;
};
struct Stream {                         // a bitstream buffer and its one job
    CodecPin pin;
    uint32_t bytes;
    bool busy;
    uint32_t used, commands;
    uint64_t serial;
    uint8_t frame, refs, collocated;    // collocated is a frame, or 0xff
    bool motion;
    uint8_t ref[HFE_MAX_REFS];
    hfe_write one[HFE_PHASE1_WRITES], two[HFE_PHASE2_WRITES];
};
struct Result { uint64_t serial; uint32_t state,us; };
// A conversion call. Nothing in it is shared with the other one, so that one can
// get its picture ready while the other's is in the camera processor.
struct Conversion {
    bool used;
    hfe_window tiles;
    uint64_t output;                    // output_limit from here, mapped only while the hardware writes
    uint64_t asking;                    // since when it waits for its turn, or 0
};
struct Session {
    uintptr_t owner;
    uint32_t id, width, height, depth, frames, streams;
    bool open;
    uint32_t users;                     // calls and the job that use it unlocked
    uint32_t results;
    Result result[history];
    Space space;
    hfe_buffers map;
    hfe_window source[MH_MAX_BITSTREAMS], fifo[MH_MAX_BITSTREAMS];
    Conversion conversion[MH_MAX_CONVERSIONS];
    Memory commands, prediction, coefficients, motion, tables;
    Frame frame[MH_MAX_FRAMES];
    Stream stream[MH_MAX_BITSTREAMS];
};
struct Entry { Session *s; uint32_t slot; };
struct State {
    IOLock *lock;                       // everything below and all Session fields
    IOLock *setup;                      // open and close, taken before lock
    Session *session[max_sessions];
    Entry queue[max_queue];
    uint32_t head, count, closers, opened;
    bool worker;
    // The decoder and the camera processor share one translation, so both can
    // work at the same time, but only for the same session.
    Session *decoding, *converting;
    uint64_t serial;                    // of jobs and conversions, in order of arrival
    uint64_t done, errors, entropy_us, rebuild_us, converted, convert_us, convert_cpu_us;
    uint8_t event, work;
} g;

struct Locked {
    Locked() noexcept { kpi_IOLockLock(g.lock); }
    ~Locked() noexcept { kpi_IOLockUnlock(g.lock); }
};
void changed() noexcept { kpi_IOLockWakeup(g.lock,&g.event,false); }
// Nobody from another session came before this one.
bool first(const Session &s,uint64_t serial) noexcept {
    if (g.count) {
        const auto &e=g.queue[g.head];
        if (e.s!=&s && e.s->stream[e.slot].serial<serial) return false;
    }
    for (const auto *o:g.session) if (o && o!=&s)
        for (const auto &c:o->conversion) if (c.asking && c.asking<serial) return false;
    return true;
}
bool decoder_may() noexcept {
    if (!g.count || g.closers) return false;
    const auto &e=g.queue[g.head];
    return (!g.converting || g.converting==e.s) && first(*e.s,e.s->stream[e.slot].serial);
}
bool converter_may(const Session &s,const Conversion &mine) noexcept {
    for (const auto &c:s.conversion) if (c.asking && c.asking<mine.asking) return false;
    return !g.closers && !g.converting && (!g.decoding || g.decoding==&s) && first(s,mine.asking);
}
void put(const char *key,uint64_t v) noexcept {
    if (auto *pe=kpi_IOService_getPlatform()) kpi_IORegistryEntry_setPropU64(pe,key,v,64u);
}
constexpr uint64_t up(uint64_t v,uint64_t n) noexcept { return (v+n-1)/n*n; }

// ---- kernel memory ----
// Normal cached memory. In device memory, an unaligned write stops the machine.
bool allocate(Memory &m,size_t bytes) noexcept {
    bytes=up(bytes,host_page);
    auto *d=kpi_IOBufferMemoryDescriptor_withOptions(kIODirectionInOut,bytes,host_page);
    if (!d) return false;
    m={reinterpret_cast<IOMemoryDescriptor *>(d),nullptr,bytes,false};
    if (kpi_IOGeneralMemoryDescriptor_prepare(m.md,kIODirectionInOut)!=kIOReturnSuccess) return false;
    m.prepared=true;
    m.cpu=static_cast<uint8_t *>(kpi_IOBufferMemoryDescriptor_getBytesNoCopy(d));
    if (!m.cpu) return false;
    mem_zero(m.cpu,bytes);
    hw::bus::publish(m.cpu,bytes);
    return true;
}
void release(Memory &m) noexcept {
    if (!m.md) return;
    if (m.prepared) (void)kpi_IOGeneralMemoryDescriptor_complete(m.md,kIODirectionInOut);
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(m.md));
    m={};
}

// ---- address space ----
// Buffers follow each other with at least 64 KiB of unmapped space between.
struct Plan {
    Session &s;
    uint64_t at=guard;
    bool ok=true;
    bool leaves(IOMemoryDescriptor *md,uint64_t offset,uint64_t bytes,uint64_t iova,uint32_t flags) noexcept {
        auto *pte=reinterpret_cast<uint32_t *>(s.tables.cpu);
        for (uint64_t end=offset+bytes;offset<end;) {
            IOByteCount n=0;
            const uint64_t pa=kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(md,offset,&n,0x800u);
            if (!pa || pa%leaf || n<leaf || pa>=(16ull<<30) || n>(16ull<<30)-pa) return false;
            for (uint64_t k=0;k+leaf<=n && offset<end;k+=leaf,offset+=leaf,iova+=leaf)
                pte[iova/leaf]=pte_valid|flags|uint32_t((pa+k)/leaf);
        }
        return true;
    }
    // bytes are rounded up to whole leaves. With pad, 16 KiB of kernel zeros
    // follow read-only, so reading ahead of the data cannot fault.
    hfe_window place(IOMemoryDescriptor *md,uint64_t offset,uint64_t size,uint32_t flags,bool pad) noexcept {
        const uint64_t bytes=up(size,leaf), start=at;
        at=up(start+bytes+(pad?host_page:0u)+guard,guard);
        if (at>space_limit) ok=false;
        if (ok && s.tables.cpu)
            ok=leaves(md,offset,bytes,start,flags) &&
                (!pad || leaves(s.commands.md,fifo_bytes*MH_MAX_BITSTREAMS,host_page,start+bytes,0u));
        return {start,size};
    }
    uint64_t skip(uint64_t bytes) noexcept {
        const uint64_t start=at;
        at=up(start+bytes+guard,guard);
        if (at>space_limit) ok=false;
        return start;
    }
};
// The first call only measures, the second one writes the tables.
bool layout(Session &s,const struct hfe_sizes &z,uint64_t &end) noexcept {
    Plan p{s};
    for (uint32_t i=0;i<s.streams;++i) s.source[i]=p.place(s.stream[i].pin.md,0,s.stream[i].bytes,0u,true);
    const auto all=p.place(s.commands.md,0,uint64_t(fifo_bytes)*MH_MAX_BITSTREAMS,0u,true);
    for (uint32_t i=0;i<MH_MAX_CONVERSIONS;++i) {
        s.conversion[i].tiles=p.place(s.commands.md,tiles_at+i*host_page,sizeof(isp::Tile)*isp::max_tiles,0u,false);
        s.conversion[i].output=p.skip(output_limit);
    }
    for (uint32_t i=0;i<MH_MAX_BITSTREAMS;++i) s.fifo[i]={all.iova+i*fifo_bytes,fifo_bytes};
    s.map.prediction=p.place(s.prediction.md,0,z.prediction,pte_write,false);
    s.map.coefficients=p.place(s.coefficients.md,0,z.coefficients,pte_write,false);
    s.map.luma_pitch=s.map.chroma_pitch=z.luma_pitch;
    s.map.motion_pitch=z.motion_pitch;
    for (uint32_t i=0;i<s.frames;++i) {
        const auto f=p.place(s.frame[i].pin.md,0,z.output,pte_write,false);
        s.map.slot[i].luma=f;
        s.map.slot[i].chroma={f.iova+z.chroma_offset,f.size-z.chroma_offset};
        s.map.slot[i].motion=p.place(s.motion.md,i*up(z.motion,host_page),z.motion,pte_write,false);
    }
    end=p.at;
    return p.ok;
}
bool tables(Session &s,uint64_t end) noexcept {
    s.space.count=uint32_t(up(end,uint64_t(leaf)<<10)>>22);
    if (!allocate(s.tables,uint64_t(s.space.count)*leaf)) return false;
    for (uint32_t i=0;i<s.space.count;++i) {
        IOByteCount n=0;
        const uint64_t pa=kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(s.tables.md,uint64_t(i)*leaf,&n,0x800u);
        if (!pa || pa%leaf || n<leaf || pa>=(16ull<<30)) return false;
        s.space.l1[i]=pte_valid|uint32_t(pa/leaf);
    }
    return true;
}

// ---- life of a session ----
void destroy(Session *s) noexcept {
    const bool keep=s->space.reachable;
    for (auto &f:s->frame) if (f.pin.handle) v3d::codec_unpin(f.pin,keep);
    for (auto &b:s->stream) if (b.pin.handle) v3d::codec_unpin(b.pin,keep);
    if (keep) return;       // the hardware may still write. Everything stays until reboot
    release(s->tables); release(s->motion); release(s->coefficients);
    release(s->prediction); release(s->commands);
    kpi_IOFreeData(s,sizeof(Session));
}
Session *find(uintptr_t owner,uint64_t id) noexcept {
    for (auto *s:g.session) if (s && s->open && s->owner==owner && s->id==id) return s;
    return nullptr;
}
void finish(Session &s,Stream &b,uint32_t state,uint32_t us) noexcept {
    for (auto &r:s.result) if (r.serial==b.serial) { r.state=state; r.us=us; }
    auto &f=s.frame[b.frame];
    f.actual=state==MH_DONE ? good : failed;
    f.actual_motion=state==MH_DONE && b.motion;
    if (f.writer==b.serial) f.accepted=f.actual;
    b.busy=false;
    (state==MH_DONE ? g.done : g.errors)++;
    changed();
}
void worker(void *) noexcept;
IOReturn open_session(uintptr_t owner,const mh_open &in,uint64_t &id) noexcept {
    struct hfe_sizes z;
    if (in.version!=MH_VERSION || !in.frames || in.frames>MH_MAX_FRAMES || !in.bitstreams ||
        in.bitstreams>MH_MAX_BITSTREAMS || hfe_sizes(in.width,in.height,in.depth,&z)!=HFE_OK)
        return kIOReturnBadArgument;
    uint32_t slot=0;
    {
        Locked l;
        while (slot<max_sessions && g.session[slot]) ++slot;
    }
    if (!engine::usable()) return kIOReturnOffline;
    if (slot==max_sessions) return kIOReturnNoResources;
    if (!engine::healthy()) return kIOReturnNotReady;
    auto *s=static_cast<Session *>(kpi_IOMallocData(sizeof(Session)));
    if (!s) return kIOReturnNoMemory;
    mem_zero(s,sizeof(Session));
    const auto fail=[s](IOReturn r) noexcept { destroy(s); return r; };
    s->owner=owner;
    s->width=in.width; s->height=in.height; s->depth=in.depth;
    s->frames=in.frames; s->streams=in.bitstreams;
    for (uint32_t i=0;i<in.frames;++i)      // a second use of a handle is refused here
        if (!v3d::codec_pin(in.frame_bo[i],owner,z.output,s->frame[i].pin)) return fail(not_permitted);
    for (uint32_t i=0;i<in.bitstreams;++i) {
        auto &b=s->stream[i];
        if (!v3d::codec_pin(in.bitstream_bo[i],owner,leaf,b.pin)) return fail(not_permitted);
        b.bytes=b.pin.bytes<max_stream ? uint32_t(b.pin.bytes) : max_stream;
    }
    uint64_t end=0;
    if (!allocate(s->commands,tiles_at+MH_MAX_CONVERSIONS*host_page) || !allocate(s->prediction,z.prediction) ||
        !allocate(s->coefficients,z.coefficients) || !allocate(s->motion,in.frames*up(z.motion,host_page)))
        return fail(kIOReturnNoMemory);
    if (!layout(*s,z,end)) return fail(kIOReturnNoResources);
    if (!tables(*s,end) || !layout(*s,z,end)) return fail(kIOReturnNoMemory);
    hw::bus::publish(s->tables.cpu,s->tables.bytes);
    // Frames were zeroed when they were made. A client that mapped one may have
    // written since, so nothing dirty may be left over.
    for (uint32_t i=0;i<s->frames;++i) if (*s->frame[i].pin.mapped) hw::bus::publish(s->frame[i].pin.cpu,s->frame[i].pin.bytes);
    if (!g.worker && !(g.worker=kpi_IOCreateThread(worker,nullptr)!=nullptr)) return fail(kIOReturnNoResources);
    // The worker is idle here only if no other session runs. The first start
    // happens before any session exists, later ones do not touch hardware.
    if (!engine::start()) return fail(engine::usable() ? kIOReturnNotReady : kIOReturnOffline);
    Locked l;
    s->id=id=uint64_t((++g.opened&0x3fffffffu)<<2|slot);
    s->open=true;
    g.session[slot]=s;
    return kIOReturnSuccess;
}
// Caller holds setup. The session is out of the table and idle afterwards.
void close_session(Session *s) noexcept {
    kpi_IOLockLock(g.lock);
    s->open=false;
    uint32_t kept=0;
    for (uint32_t i=0;i<g.count;++i) {
        const auto e=g.queue[(g.head+i)%max_queue];
        if (e.s==s) finish(*s,s->stream[e.slot],MH_ERROR,0);
        else g.queue[(g.head+kept++)%max_queue]=e;
    }
    g.count=kept;
    ++g.closers;            // the worker starts nothing new
    changed();
    while (s->users || g.decoding || g.converting) (void)kpi_IOLockSleep(g.lock,&g.event,kThreadUnint);
    for (auto &p:g.session) if (p==s) p=nullptr;
    kpi_IOLockUnlock(g.lock);
    (void)engine::isolate(s->space);
    destroy(s);
    kpi_IOLockLock(g.lock);
    --g.closers;
    const uint64_t v[]={g.done,g.errors,g.entropy_us,g.rebuild_us,g.converted,g.convert_us,g.convert_cpu_us};
    kpi_IOLockWakeup(g.lock,&g.work,true);
    changed();
    kpi_IOLockUnlock(g.lock);
    put("Pi5HEVCDone",v[0]); put("Pi5HEVCErrors",v[1]);
    put("Pi5HEVCEntropyUs",v[2]); put("Pi5HEVCRebuildUs",v[3]);
    put("Pi5HEVCConverted",v[4]); put("Pi5HEVCConvertUs",v[5]); put("Pi5HEVCConvertCPUUs",v[6]);
}

// ---- the one job ----
bool readable(const Session &s,const Stream &b) noexcept {
    for (uint32_t i=0;i<b.refs;++i) if (s.frame[b.ref[i]].actual!=good) return false;
    return b.collocated==0xff || s.frame[b.collocated].actual_motion;
}
void worker(void *) noexcept {
    kpi_IOLockLock(g.lock);
    for (;;) {
        while (!decoder_may()) (void)kpi_IOLockSleep(g.lock,&g.work,kThreadUnint);
        const auto e=g.queue[g.head];
        g.head=(g.head+1)%max_queue;
        --g.count;
        auto &s=*e.s;
        auto &b=s.stream[e.slot];
        if (!engine::usable()) { finish(s,b,MH_DEAD,0); continue; }
        // A reference may have failed after this job was accepted.
        if (!readable(s,b)) { finish(s,b,MH_ERROR,0); continue; }
        auto &f=s.frame[b.frame];
        f.actual=waiting;
        f.actual_motion=false;
        g.decoding=&s;
        ++s.users;
        kpi_IOLockUnlock(g.lock);

        // Nothing dirty may be written back over the new picture, and the
        // decoder must see what the client and we wrote.
        if (*f.pin.mapped) hw::bus::publish(f.pin.cpu,f.pin.bytes);
        hw::bus::publish(b.pin.cpu,up(b.used,64));
        hw::bus::publish(s.commands.cpu+e.slot*fifo_bytes,b.commands*8ull);
        Took t;
        const auto r=engine::run(s.space,b.one,b.two,b.commands,t);
        // Lines read ahead while the decoder was writing are stale.
        if (r==Ran::done && *f.pin.mapped) hw::bus::acquire(f.pin.cpu,f.pin.bytes);

        kpi_IOLockLock(g.lock);
        g.decoding=nullptr;
        --s.users;
        g.entropy_us+=t.entropy;
        g.rebuild_us+=t.rebuild;
        finish(s,b,r==Ran::done ? MH_DONE : r==Ran::dead ? MH_DEAD : MH_ERROR,t.total);
    }
}

// ---- conversion ----
// The client's surface, wired and mapped. It stays so for good if the hardware
// may still write to it.
struct Surface {
    IOSurface *surface=nullptr;
    IOMemoryDescriptor *md=nullptr;
    IOMemoryMap *map=nullptr;
    uint8_t *cpu=nullptr;
    bool wired=false, lost=false;
    Surface(uint32_t id,task_t task,uint64_t bytes) noexcept : surface(v3d::codec_surface(id,task)) {
        if (surface) md=kpi_IOSurface_getMemoryDescriptor(surface);
        if (!md || kpi_IOMemoryDescriptor_getLength(md)<bytes) return;
        wired=kpi_IOGeneralMemoryDescriptor_prepare(md,kIODirectionInOut)==kIOReturnSuccess;
        if (wired) map=kpi_IOMemoryDescriptor_map(md,0u);
        if (map) cpu=reinterpret_cast<uint8_t *>(kpi_IOMemoryMap_getVirtualAddress(map));
    }
    ~Surface() noexcept {
        if (lost) return;
        if (map) kpi_OSObject_release(reinterpret_cast<const OSObject *>(map));
        if (wired) (void)kpi_IOGeneralMemoryDescriptor_complete(md,kIODirectionInOut);
        if (surface) kpi_OSObject_release(reinterpret_cast<const OSObject *>(surface));
    }
};
// The camera processor is ours. Lets it see the surface only as long as it runs.
Ran fill(Session &s,uint64_t output,Surface &o,uint64_t bytes,const isp::Job &j,uint32_t &us) noexcept {
    auto *pte=reinterpret_cast<uint32_t *>(s.tables.cpu)+output/leaf;
    const size_t entries=bytes/leaf*sizeof(uint32_t);
    const bool mapped=Plan{s}.leaves(o.md,0,bytes,output,pte_write);
    hw::bus::publish(pte,entries);
    const auto r=mapped ? engine::convert(s.space,j,us) : Ran::refused;
    if (r!=Ran::dead) {
        mem_zero(pte,entries);
        hw::bus::publish(pte,entries);
        if (engine::forget(s.space)) return r;
    }
    o.lost=true;
    return Ran::dead;
}
// The session cannot go away meanwhile, and no other call uses mine.
IOReturn convert(Session &s,Conversion &mine,task_t task,const mh_convert &c,uint32_t &us,uint64_t &cpu_us) noexcept {
    const auto began=hw::bus::usec();
    isp::Job j{};
    j.picture={s.depth,s.width,s.height,s.map.luma_pitch,c.x,c.y,c.width,c.height,{c.stride[0],c.stride[1]}};
    auto &tiles=*reinterpret_cast<isp::Tile (*)[isp::max_tiles]>(s.commands.cpu+tiles_at+(&mine-s.conversion)*host_page);
    j.count=isp::split(j.picture,tiles);
    if (!j.count) return kIOReturnBadArgument;
    // split() has bounded the height, so this cannot overflow.
    uint64_t bytes=0;
    for (uint32_t i=0;i<2;++i) {
        const uint64_t end=c.offset[i]+uint64_t(c.stride[i])*(c.height>>i);
        if (c.offset[i]%16u) return kIOReturnBadArgument;
        if (bytes<end) bytes=end;
    }
    bytes=up(bytes,leaf);
    if (bytes>output_limit) return kIOReturnBadArgument;
    j.input[0]=s.map.slot[c.frame].luma.iova;
    j.input[1]=s.map.slot[c.frame].chroma.iova;
    j.output[0]=mine.output+c.offset[0];
    j.output[1]=mine.output+c.offset[1];
    j.tiles=mine.tiles.iova;
    Surface o(c.surface,task,bytes);
    if (!o.cpu) return kIOReturnBadArgument;
    hw::bus::publish(tiles,sizeof(tiles));
    // Nothing dirty may be written back over the new picture.
    hw::bus::publish(o.cpu,bytes);
    cpu_us=hw::bus::usec()-began;
    {
        Locked l;
        mine.asking=++g.serial;
        auto r=kIOReturnSuccess;
        for (;;) {
            if (!s.open) r=kIOReturnNotOpen;            // before any sleep: close waits for us
            if (r || converter_may(s,mine)) break;
            if (kpi_IOLockSleep(g.lock,&g.event,abort_safe)!=kThreadAwakened) r=kIOReturnAborted;
        }
        mine.asking=0;
        if (r) {
            kpi_IOLockWakeup(g.lock,&g.work,true);      // others may have waited for us
            changed();
            return r;
        }
        g.converting=&s;
    }
    const auto turn=hw::bus::usec();
    const auto r=fill(s,mine.output,o,bytes,j,us);
    {
        Locked l;
        g.converting=nullptr;
        kpi_IOLockWakeup(g.lock,&g.work,true);
        changed();
    }
    // Lines read ahead while it was writing are stale.
    if (r==Ran::done) hw::bus::acquire(o.cpu,bytes);
    cpu_us+=hw::bus::usec()-turn-us;
    return r==Ran::done ? kIOReturnSuccess : r==Ran::dead ? kIOReturnOffline : kIOReturnNotReady;
}
IOReturn convert(uintptr_t owner,task_t task,const mh_convert &c,uint64_t &took) noexcept {
    Session *s;
    Conversion *mine=nullptr;
    {
        Locked l;
        if (!engine::usable()) return kIOReturnOffline;
        if (!(s=find(owner,c.session))) return kIOReturnNotOpen;
        if (c.version!=MH_VERSION || c.frame>=s->frames) return kIOReturnBadArgument;
        for (auto &x:s->conversion) if (!x.used) mine=&x;
        if (!mine) return kIOReturnBusy;
        // Neither a picture that is still to come nor one about to be replaced.
        if (s->frame[c.frame].actual!=good || s->frame[c.frame].accepted!=good) return kIOReturnNotReady;
        mine->used=true;
        ++s->users;
    }
    uint32_t us=0;
    uint64_t cpu_us=0;
    const auto r=convert(*s,*mine,task,c,us,cpu_us);
    Locked l;
    mine->used=false;
    --s->users;
    if (!r) {
        ++g.converted;
        g.convert_us+=us;
        g.convert_cpu_us+=cpu_us;
        took=us;
    }
    changed();
    return r;
}

// ---- submit ----
#ifndef HEVC_COPIED
#define HEVC_COPIED(a,at)               // host tests change the client's copy here
#endif
// Inline or, over 4096 bytes, a descriptor. Each byte is read once. The
// descriptor is mapped and not read with IOMemoryDescriptor::readBytes: on the
// Pi 5 that froze the whole machine whenever a copy reached the end of a page.
struct Source {
    IOExternalMethodArguments &a;
    const uint8_t *from=nullptr;
    size_t size=0;
    IOMemoryMap *map=nullptr;
    bool wired=false;
    explicit Source(IOExternalMethodArguments &args) noexcept : a(args) {
        if (!a.structureInputDescriptor) {
            from=static_cast<const uint8_t *>(a.structureInput);
            size=from ? a.structureInputSize : 0;
        } else if (!a.structureInputSize) {
            wired=kpi_IOGeneralMemoryDescriptor_prepare(a.structureInputDescriptor,kIODirectionOut)==kIOReturnSuccess;
            if (wired) map=kpi_IOMemoryDescriptor_map(a.structureInputDescriptor,map_anywhere|map_read_only);
            if (map) from=reinterpret_cast<const uint8_t *>(kpi_IOMemoryMap_getVirtualAddress(map));
            if (from) size=kpi_IOMemoryDescriptor_getLength(a.structureInputDescriptor);
        }
    }
    ~Source() noexcept {
        if (map) kpi_OSObject_release(reinterpret_cast<const OSObject *>(map));
        if (wired)
            (void)kpi_IOGeneralMemoryDescriptor_complete(a.structureInputDescriptor,kIODirectionOut);
    }
    bool copy(size_t at,void *to,size_t n) noexcept {
        if (at>size || n>size-at) return false;
        mem_copy(to,from+at,n);
        HEVC_COPIED(a,at);
        return true;
    }
};
// Works only on kernel copies: the job by value and the FIFO in b's buffer.
bool accept(Session &s,uint32_t slot,const mh_job &j) noexcept {
    auto &b=s.stream[slot];
    if (j.frame>=s.frames || j.ref_count>MH_MAX_REFS || j.write_motion>1 || j.has_collocated>1 ||
        j.log2_ctb<4 || j.log2_ctb>6 || (j.has_collocated && j.collocated>=j.ref_count)) return false;
    const bool deep=s.depth>8;
    const uint32_t c=j.config2, merge=c>>16&7u;
    // Same depth twice, both deep flags, motion as stated, and no unknown bit.
    if ((c&0x3ffu)!=(s.depth|s.depth<<4|(deep?0x300u:0u)) || (c>>10&7u)!=j.log2_ctb ||
        (c>>15&1u)!=j.write_motion || merge<2 || merge>j.log2_ctb || c>>31) return false;
    hfe_picture p;
    mem_zero(&p,sizeof(p));
    p.poc=j.poc;
    p.slot=j.frame;
    p.write_motion=j.write_motion;
    p.has_collocated=j.has_collocated;
    p.collocated=j.has_collocated ? j.collocated : 0;
    p.ref_count=j.ref_count;
    p.segments=j.segments;
    p.commands=j.fifo_entries;
    // Bit 19 makes the decoder fetch collocated motion even if every slice is
    // intra. Without a collocated picture that is address 0 and an IOMMU fault.
    p.config2=j.has_collocated ? c : c&~(1u<<19);
    p.width=uint16_t(s.width);
    p.height=uint16_t(s.height);
    p.depth=uint8_t(s.depth);
    p.log2_ctb=j.log2_ctb;
    p.ctb_rows=uint16_t((s.height+(1u<<j.log2_ctb)-1)>>j.log2_ctb);
    for (uint32_t i=0;i<MH_MAX_REFS;++i) {
        if (i<j.ref_count) {
            if (j.ref_frame[i]>=s.frames || j.ref_frame[i]==j.frame) return false;
            b.ref[i]=j.ref_frame[i];
            p.ref_poc[i]=j.ref_poc[i];
        }
        // Unused entries repeat the last reference, or the frame itself.
        p.ref_slot[i]=i<j.ref_count ? j.ref_frame[i] : j.ref_count ? j.ref_frame[j.ref_count-1] : j.frame;
    }
    // The client counts from MH_BITSTREAM_BASE. Move that to the real place,
    // then check exactly what the hardware will read.
    auto *fifo=reinterpret_cast<uint64_t *>(s.commands.cpu+slot*fifo_bytes);
    const uint64_t shift=(s.source[slot].iova-MH_BITSTREAM_BASE)>>6;
    const bool temporal=c>>19&1u;
    for (uint32_t i=0;i<j.fifo_entries;++i) {
        const auto reg=uint32_t(fifo[i]);
        if (reg==0x40u) fifo[i]+=shift<<32;
        // A P or B slice with temporal prediction reads the collocated motion.
        if (reg==0x4000u && temporal && !j.has_collocated && (fifo[i]>>32&3u)!=1u) return false;
    }
    auto map=s.map;
    map.bitstream={s.source[slot].iova,j.bitstream_bytes};
    map.fifo=s.fifo[slot];
    if (!hfe_check_fifo(&p,&map,fifo) || hfe_registers(&p,&map,b.one,b.two)!=HFE_OK) return false;
    b.used=j.bitstream_bytes;
    b.commands=j.fifo_entries;
    b.frame=j.frame;
    b.refs=j.ref_count;
    b.collocated=j.has_collocated ? j.ref_frame[j.collocated] : 0xff;
    b.motion=j.write_motion;
    return true;
}
IOReturn submit(uintptr_t owner,IOExternalMethodArguments &a,uint64_t &serial) noexcept {
    Source in(a);
    if (a.structureInputDescriptor && !in.from && !a.structureInputSize) return kIOReturnNoResources;    // try again
    mh_job j;
    if (!in.copy(0,&j,sizeof(j)) || j.version!=MH_VERSION || !j.fifo_entries || j.fifo_entries>MH_MAX_FIFO ||
        in.size!=sizeof(j)+j.fifo_entries*8ull || !j.bitstream_bytes) return kIOReturnBadArgument;
    Session *s;
    {
        Locked l;
        if (!engine::usable()) return kIOReturnOffline;
        if (!(s=find(owner,j.session))) return kIOReturnNotOpen;
        if (j.bitstream>=s->streams || j.bitstream_bytes>s->stream[j.bitstream].bytes) return kIOReturnBadArgument;
        if (s->stream[j.bitstream].busy) return kIOReturnBusy;
        s->stream[j.bitstream].busy=true;
        ++s->users;         // keeps the session while the copy may sleep
    }
    auto &b=s->stream[j.bitstream];
    const bool fine=in.copy(sizeof(j),s->commands.cpu+j.bitstream*fifo_bytes,j.fifo_entries*8ull) &&
        accept(*s,j.bitstream,j);
    Locked l;
    --s->users;
    auto r=kIOReturnSuccess;
    if (!fine) r=kIOReturnBadArgument;
    else if (!s->open) r=kIOReturnNotOpen;
    else if (!engine::usable()) r=kIOReturnOffline;
    for (uint32_t i=0;!r && i<b.refs;++i) {
        const auto &f=s->frame[b.ref[i]];
        if (f.accepted!=good && f.accepted!=waiting) r=kIOReturnNotReady;
    }
    if (!r && b.collocated!=0xff && !s->frame[b.collocated].accepted_motion) r=kIOReturnNotReady;
    if (r) { b.busy=false; changed(); return r; }
    // Jobs run strictly in this order, one at a time. So a frame is rewritten
    // only after its own last job and every job accepted to read it.
    b.serial=serial=++g.serial;
    auto &f=s->frame[b.frame];
    f.writer=serial;
    f.accepted=waiting;
    f.accepted_motion=b.motion;
    s->result[s->results++%history]={serial,MH_PENDING,0};
    g.queue[(g.head+g.count++)%max_queue]={s,j.bitstream};
    kpi_IOLockWakeup(g.lock,&g.work,true);
    return kIOReturnSuccess;
}
IOReturn wait(uintptr_t owner,uint64_t id,uint64_t serial,uint64_t timeout,uint64_t &state,uint64_t &us) noexcept {
    uint64_t deadline=0,now=0;
    kpi_nanoseconds_to_absolutetime((timeout<max_wait_us ? timeout : max_wait_us)*1000u,&deadline);
    kpi_clock_get_uptime(&now);
    deadline+=now;
    Locked l;
    for (;;) {
        auto *s=find(owner,id);     // again after every sleep: it may be closed
        if (!s) return kIOReturnNotOpen;
        const Result *r=nullptr;
        for (auto &x:s->result) if (x.serial==serial) r=&x;
        if (!serial || !r) return kIOReturnBadArgument;
        state=r->state;
        us=r->us;
        if (state!=MH_PENDING || !timeout) return kIOReturnSuccess;
        kpi_clock_get_uptime(&now);
        if (now>=deadline) return kIOReturnSuccess;     // still MH_PENDING, ask again
        const int w=kpi_IOLockSleepDeadline(g.lock,&g.event,deadline,abort_safe);
        if (w!=kThreadAwakened && w!=kThreadTimedOut) return kIOReturnAborted;
    }
}
struct Setup {
    Setup() noexcept { kpi_IOLockLock(g.setup); }
    ~Setup() noexcept { kpi_IOLockUnlock(g.setup); }
};
} // namespace

bool init() noexcept {
    if (!g.lock) g.lock=kpi_IOLockAlloc();
    if (!g.setup) g.setup=kpi_IOLockAlloc();
    return g.lock && g.setup;
}
void close_owner(uintptr_t owner) noexcept {
    if (!g.lock || !g.setup || !owner) return;
    Setup one;
    for (;;) {
        Session *s=nullptr;
        {
            Locked l;
            for (auto *x:g.session) if (x && x->owner==owner) s=x;
        }
        if (!s) return;
        close_session(s);
    }
}
IOReturn call(uintptr_t owner,task_t task,uint32_t selector,IOExternalMethodArguments &a) noexcept {
    if (!g.lock || !g.setup || !owner) return kIOReturnUnsupported;
    const auto *in=a.scalarInput;
    auto *out=a.scalarOutput;
    const auto shape=[&](uint32_t scalars,size_t bytes,uint32_t results) noexcept {
        return !a.asyncWakePort && a.scalarInputCount==scalars && (in || !scalars) &&
            (bytes ? a.structureInput && a.structureInputSize==bytes && !a.structureInputDescriptor
                   : !a.structureInputSize && !a.structureInputDescriptor) &&
            a.scalarOutputCount==results && (out || !results) && !a.structureOutputDescriptor;
    };
    switch (selector) {
        case MH_SEL_QUERY: {
            if (!shape(0,0,0) || !a.structureOutput || a.structureOutputSize!=sizeof(mh_caps)) return kIOReturnBadArgument;
            // Clients take 0 for a decoder that is gone for good. Being warm or
            // having four sessions already is answered by OPEN.
            const mh_caps c={MH_VERSION,engine::usable() && engine::suitable(),HFE_MAX_SIDE,HFE_MAX_SIDE,
                             HFE_MAX_LUMA,10,max_sessions,0};
            mem_copy(a.structureOutput,&c,sizeof(c));
            return kIOReturnSuccess;
        }
        case MH_SEL_OPEN: {
            if (!shape(0,sizeof(mh_open),1) || a.structureOutputSize) return kIOReturnBadArgument;
            mh_open o;
            mem_copy(&o,a.structureInput,sizeof(o));
            Setup one;
            return open_session(owner,o,out[0]);
        }
        case MH_SEL_SUBMIT:
            if (a.asyncWakePort || a.scalarInputCount || a.scalarOutputCount!=1u || !out ||
                a.structureOutputSize || a.structureOutputDescriptor) return kIOReturnBadArgument;
            return submit(owner,a,out[0]);
        case MH_SEL_WAIT:
            if (!shape(3,0,2) || a.structureOutputSize) return kIOReturnBadArgument;
            return wait(owner,in[0],in[1],in[2],out[0],out[1]);
        case MH_SEL_CLOSE: {
            if (!shape(1,0,0) || a.structureOutputSize) return kIOReturnBadArgument;
            Setup one;
            Session *s;
            {
                Locked l;
                s=find(owner,in[0]);
            }
            if (!s) return kIOReturnNotOpen;
            close_session(s);
            return kIOReturnSuccess;
        }
        case MH_SEL_CONVERT: {
            if (!shape(0,sizeof(mh_convert),1) || a.structureOutputSize) return kIOReturnBadArgument;
            mh_convert c;
            mem_copy(&c,a.structureInput,sizeof(c));
            return convert(owner,task,c,out[0]);
        }
        default: return kIOReturnUnsupported;
    }
}
} // namespace pectin::hevc::service

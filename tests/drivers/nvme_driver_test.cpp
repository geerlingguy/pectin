// Runs the read, write, flush and reset paths of the real NVMe driver against a model drive on other
// threads. The drive answers late and out of order, fails commands or stops, and as on the Pi it does
// not see the CPU's cache.
#include "vma2_kpi.hpp"

namespace pectin { void cache_sync(void *address, size_t bytes) noexcept; }
#define cpu_cache_clean_inv ::pectin::cache_sync
#include "../../drivers/storage/nvme/nvme_bcm2712.cpp"
#undef cpu_cache_clean_inv

#include <atomic>
#include <cassert>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <thread>
#include <utility>
#include <vector>

using namespace pectin;
using namespace pectin::nvme;
namespace pr = pectin::nvme::protocol;
#define CHECK(x) ((x) ? (void)0 : (fprintf(stderr, "line %d: %s\n", __LINE__, #x), abort()))

// ---- The kernel: one second of the test's clock is much shorter in reality. ----
constexpr uint64_t kSpeed = 100;
static uint64_t uptime() {
    static const auto start = std::chrono::steady_clock::now();
    return uint64_t(std::chrono::nanoseconds(std::chrono::steady_clock::now() - start).count()) * kSpeed;
}
static void real_sleep(uint64_t ns) { std::this_thread::sleep_for(std::chrono::nanoseconds(ns / kSpeed)); }

namespace pectin {
struct IOLock { std::mutex mutex; };
struct IOSimpleLock { std::mutex mutex; };
}
struct Sleeper { void *event; uint64_t deadline; bool awake; };
static std::mutex sched;
static std::condition_variable woken;
static std::vector<Sleeper *> sleepers;
static thread_local Sleeper self;
static thread_local bool interrupts = true;
static thread_local int spinning, locked;

extern "C" {
void pectin_darwin_iolog_tramp(const char *fmt, const uint64_t *, size_t) { if (getenv("LOG")) fputs(fmt, stderr); }
void kpi_IODelay(unsigned us) { real_sleep(us * 1000ull); }
void kpi_clock_get_uptime(uint64_t *t) { *t = uptime(); }
void kpi_absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
void kpi_nanoseconds_to_absolutetime(uint64_t ns, uint64_t *t) { *t = ns; }
void *kpi_IOMallocData(size_t n) { return malloc(n); }
void kpi_IOFreeData(void *p, size_t) { free(p); }
bool kpi_ml_set_interrupts_enabled(bool on) { return std::exchange(interrupts, on); }
void kpi_IOLockLock(IOLock *l) { CHECK(!spinning && interrupts); l->mutex.lock(); ++locked; }
void kpi_IOLockUnlock(IOLock *l) { --locked; l->mutex.unlock(); }
void kpi_IOSimpleLockLock(IOSimpleLock *l) { CHECK(!interrupts && !spinning); l->mutex.lock(); ++spinning; }
void kpi_IOSimpleLockUnlock(IOSimpleLock *l) { --spinning; l->mutex.unlock(); }
int kpi_assert_wait_deadline(void *event, uint32_t, uint64_t deadline) {
    std::lock_guard g(sched);
    self = {event, deadline, false};
    sleepers.push_back(&self);
    return kThreadWaiting;
}
int kpi_thread_block(void (*)(void *, int)) {
    CHECK(!spinning && interrupts);
    std::unique_lock g(sched);
    while (!self.awake) {
        const uint64_t now = uptime();
        if (now >= self.deadline) { std::erase(sleepers, &self); return kThreadTimedOut; }
        const uint64_t left = (self.deadline - now) / kSpeed;
        woken.wait_for(g, std::chrono::nanoseconds(left < 1000000000 ? left + 1000 : 1000000000));
    }
    return kThreadAwakened;
}
int kpi_thread_wakeup_prim(void *event, bool one, int) {
    std::lock_guard g(sched);
    for (size_t i = 0; i < sleepers.size();) {
        if (sleepers[i]->event != event) { ++i; continue; }
        sleepers[i]->awake = true;
        sleepers.erase(sleepers.begin() + long(i));
        if (one) break;
    }
    woken.notify_all();
    return 0;
}
int kpi_IOLockSleep(IOLock *l, void *event, uint32_t) {
    kpi_assert_wait_deadline(event, 0, UINT64_MAX);
    kpi_IOLockUnlock(l);
    kpi_thread_block(nullptr);
    kpi_IOLockLock(l);
    return 0;
}
void kpi_IOLockWakeup(IOLock *, void *event, bool one) { CHECK(locked); kpi_thread_wakeup_prim(event, one, 0); }
void *kpi_IOCreateThread(IOThreadFunc fn, void *arg) { std::thread(fn, arg).detach(); return arg; }
}

// ---- Memory: `cpu` is what programs see, `ram` is what the drive sees. ----
struct Buffer {
    void *const *methods;
    std::vector<uint8_t> cpu_store, ram_store, clean;
    uint8_t *cpu, *ram;
    uint64_t length;
    IODirection direction;
    unsigned scatter;            // bytes in one physical segment
    std::atomic<int> references{1}, maps{0};
    std::atomic<bool> given_back{false};
};
static uint8_t *align(std::vector<uint8_t> &v, size_t offset) {
    return reinterpret_cast<uint8_t *>((uintptr_t(v.data()) + 16383) & ~uintptr_t(16383)) + offset;
}
// The driver marks a bus address with a bit that this computer's pointers may use. Move that bit up.
constexpr uint64_t kBusBit = platform::phys_to_bcm2712_dma(0);
constexpr unsigned kBusShift = 20;
static_assert(kBusBit == 1ull << 36);
static uint64_t physical(const void *p) {
    const uint64_t at = uintptr_t(p);
    return (at & ~kBusBit) | (at & kBusBit) << kBusShift;
}
static uintptr_t host(uint64_t bus) {
    CHECK(bus & kBusBit);
    return uintptr_t((bus & ~(kBusBit | kBusBit << kBusShift)) | (bus >> kBusShift & kBusBit));
}
static std::mutex memory;
static std::map<uintptr_t, Buffer *> by_cpu, by_ram;

static uint64_t get_segment(Buffer *b, uint64_t offset, uint64_t *length, uint32_t) {
    const uint64_t at = physical(b->ram + offset), room = b->scatter - at % b->scatter;
    *length = std::min(room, b->length - offset);
    return at;
}
static void *methods[kpi::kSlotMdGetPhysicalSegment + 1];

static std::unique_ptr<Buffer> make_buffer(uint64_t length, bool write, unsigned scatter = 16384, size_t offset = 0) {
    methods[kpi::kSlotMdGetPhysicalSegment] = reinterpret_cast<void *>(get_segment);
    auto b = std::make_unique<Buffer>();
    b->methods = methods;
    b->cpu_store.resize(length + 49152);
    b->ram_store.resize(length + 49152);
    b->cpu = align(b->cpu_store, offset);
    b->ram = align(b->ram_store, offset);
    b->length = length;
    b->direction = write ? kIODirectionOut : kIODirectionIn;
    b->scatter = scatter;
    for (uint64_t i = 0; i < length; ++i) b->cpu[i] = uint8_t(i * 7 + length);   // dirty lines, never cleaned
    b->clean.assign(b->ram, b->ram + length);
    std::lock_guard g(memory);
    by_cpu[uintptr_t(b->cpu)] = by_ram[uintptr_t(b->ram)] = b.get();
    return b;
}
static void forget(Buffer &b) {
    std::lock_guard g(memory);
    by_cpu.erase(uintptr_t(b.cpu));
    by_ram.erase(uintptr_t(b.ram));
}
static Buffer *find(std::map<uintptr_t, Buffer *> &map, uintptr_t address) {
    auto it = map.upper_bound(address);
    if (it == map.begin()) return nullptr;
    auto *b = std::prev(it)->second;
    return address < std::prev(it)->first + b->length ? b : nullptr;
}

// Write dirty lines back, then drop them all, as DC CIVAC does.
void pectin::cache_sync(void *address, size_t bytes) noexcept {
    std::lock_guard g(memory);
    auto *b = find(by_cpu, uintptr_t(address));
    CHECK(b && !b->given_back);
    size_t from = size_t(static_cast<uint8_t *>(address) - b->cpu) & ~size_t(63);
    const size_t end = std::min<size_t>(size_t(static_cast<uint8_t *>(address) - b->cpu) + bytes, b->length);
    CHECK(size_t(static_cast<uint8_t *>(address) - b->cpu) + bytes <= b->length);
    for (; from < end; from += 64) {
        const size_t n = std::min<size_t>(64, b->length - from);
        if (memcmp(b->cpu + from, &b->clean[from], n)) memcpy(b->ram + from, b->cpu + from, n);
        memcpy(b->cpu + from, b->ram + from, n);
        memcpy(&b->clean[from], b->ram + from, n);
    }
}

struct Map { Buffer *buffer; };
extern "C" {
IOMemoryMap *kpi_IOMemoryDescriptor_map(IOMemoryDescriptor *md, IOOptionBits) {
    auto *b = reinterpret_cast<Buffer *>(md);
    ++b->maps;
    return reinterpret_cast<IOMemoryMap *>(new Map{b});
}
uintptr_t kpi_IOMemoryMap_getVirtualAddress(IOMemoryMap *m) { return uintptr_t(reinterpret_cast<Map *>(m)->buffer->cpu); }
IOByteCount kpi_IOMemoryDescriptor_getLength(const IOMemoryDescriptor *md) { return reinterpret_cast<const Buffer *>(md)->length; }
IODirection kpi_IOMemoryDescriptor_getDirection(const IOMemoryDescriptor *md) { return reinterpret_cast<const Buffer *>(md)->direction; }
IOByteCount kpi_IOMemoryDescriptor_readBytes(IOMemoryDescriptor *md, IOByteCount at, void *to, IOByteCount n) {
    memcpy(to, reinterpret_cast<Buffer *>(md)->cpu + at, n);
    return n;
}
IOByteCount kpi_IOMemoryDescriptor_writeBytes(IOMemoryDescriptor *md, IOByteCount at, const void *from, IOByteCount n) {
    memcpy(reinterpret_cast<Buffer *>(md)->cpu + at, from, n);
    return n;
}
// The driver's own copy buffer, and its release together with maps.
static std::mutex own_lock;
static std::map<const void *, std::unique_ptr<Buffer>> own;
IOBufferMemoryDescriptor *kpi_IOBufferMemoryDescriptor_withOptions(IOOptionBits, size_t bytes, size_t) {
    auto b = make_buffer(bytes, true);
    auto *raw = b.get();
    std::lock_guard g(own_lock);
    own[raw] = std::move(b);
    return reinterpret_cast<IOBufferMemoryDescriptor *>(raw);
}
void *kpi_IOBufferMemoryDescriptor_getBytesNoCopy(IOBufferMemoryDescriptor *md) { return reinterpret_cast<Buffer *>(md)->cpu; }
IOReturn kpi_IOGeneralMemoryDescriptor_prepare(IOMemoryDescriptor *, IODirection) { return kIOReturnSuccess; }
IOReturn kpi_IOGeneralMemoryDescriptor_complete(IOMemoryDescriptor *, IODirection) { return kIOReturnSuccess; }
void kpi_OSObject_release(const OSObject *object) {
    std::unique_ptr<Buffer> gone;
    {
        std::lock_guard g(own_lock);
        if (auto it = own.find(object); it != own.end()) {
            gone = std::move(it->second);
            own.erase(it);
        }
    }
    if (gone) {
        CHECK(!gone->maps);
        forget(*gone);
        return;
    }
    auto *map = reinterpret_cast<const Map *>(object);
    --map->buffer->maps;
    delete map;
}
}

// ---- The drive ----
constexpr uint32_t kSector = 512;
constexpr uint64_t kBlocks = 65536;
struct Drive {
    alignas(16384) uint8_t bar[0x10000]{}, rc[0x10000]{};
    std::vector<uint8_t> media = std::vector<uint8_t>(kBlocks * kSector);
    struct Pending { pr::Command c; uint64_t due; };
    std::vector<Pending> pending;
    std::mt19937_64 random{1};
    pr::QueueAddresses at[2]{};
    unsigned depth[2]{}, sq[2]{}, cq[2]{};
    bool phase[2]{};
    bool enabled = false;
    // What the test asks for.
    std::atomic<uint64_t> latency{200000};   // ns, at most
    std::atomic<int> fail_reads{0}, fail_writes{0};
    std::atomic<uint16_t> fail_status{uint16_t(0x281 << 1)};
    std::atomic<bool> stalled{false};        // takes commands but answers none
    std::atomic<bool> stubborn{false};       // ignores CC.EN
    std::atomic<bool> silent{false};         // finishes commands but loses the interrupt
    std::atomic<bool> quit{false};
    // What the test looks at.
    std::atomic<unsigned> most{0}, starts{0}, writes{0}, dma_errors{0}, flushed_with_writes{0};
    std::atomic<uint64_t> commands{0};
    std::thread thread;

    volatile uint32_t &reg(unsigned offset) { return *reinterpret_cast<volatile uint32_t *>(bar + offset); }
    uint64_t reg64(unsigned offset) { return reg(offset) | uint64_t(reg(offset + 4)) << 32; }
    bool bus_master() { return *reinterpret_cast<volatile uint32_t *>(rc + platform::kPcieExtCfgData + 4) & 4; }

    void answer(unsigned q, uint16_t id, uint16_t status) {
        auto *entry = reinterpret_cast<volatile pr::Completion *>(host(at[q].completion)) + cq[q];
        entry->result = 0;
        entry->id = id;
        platform::dsb_st();
        entry->status = uint16_t(status | phase[q]);
        platform::dsb_st();
        if (++cq[q] == depth[q]) { cq[q] = 0; phase[q] = !phase[q]; }
        // Never more unread completions than the queue holds.
        const unsigned head = reg(pr::doorbell(uint16_t(q), pr::Queue::completion, 4));
        CHECK(cq[q] != head);
        if (silent && q) return;
        kpi_ml_set_interrupts_enabled(false);
        nvme_interrupt(nullptr, nullptr, nullptr, 0);
        kpi_ml_set_interrupts_enabled(true);
    }

    // Move the data with the PRP list as it is now, not as it was when the command arrived.
    void transfer(const pr::Command &c) {
        const bool write = (c.word[0] & 0xff) == 1;
        const uint64_t lba = c.word[10] | uint64_t(c.word[11]) << 32;
        uint64_t left = uint64_t((c.word[12] & 0xffff) + 1) * kSector, done = 0;
        CHECK(lba + (c.word[12] & 0xffff) < kBlocks);
        const uint64_t first = c.word[6] | uint64_t(c.word[7]) << 32, second = c.word[8] | uint64_t(c.word[9]) << 32;
        const uint64_t head = std::min<uint64_t>(left, 4096 - first % 4096);
        const bool list = left - head > 4096;
        for (unsigned page = 0; left; ++page) {
            const uint64_t bus = page == 0 ? first : !list ? second : reinterpret_cast<volatile uint64_t *>(host(second))[page - 1];
            const uint64_t n = std::min<uint64_t>(left, 4096 - bus % 4096);
            std::lock_guard g(memory);
            auto *b = find(by_ram, host(bus));
            if (b && b->given_back) ++dma_errors;
            auto *ram = reinterpret_cast<uint8_t *>(host(bus)), *disk = media.data() + lba * kSector + done;
            if (write) memcpy(disk, ram, n);
            else memcpy(ram, disk, n);
            done += n;
            left -= n;
        }
    }

    void finish(const pr::Command &c) {
        const unsigned op = c.word[0] & 0xff;
        uint16_t status = 0;
        if (op == 2 && fail_reads > 0) { --fail_reads; status = fail_status; }
        if (op == 1 && fail_writes > 0) { --fail_writes; status = fail_status; }
        if (op == 0)
            for (auto &p : pending) flushed_with_writes += (p.c.word[0] & 0xff) == 1;
        if (!status && (op == 1 || op == 2)) transfer(c);
        if (op == 1) ++writes;
        answer(1, uint16_t(c.word[0] >> 16), status);
    }

    void fetch(unsigned q) {
        const unsigned tail = reg(pr::doorbell(uint16_t(q), pr::Queue::submission, 4));
        while (sq[q] != tail) {
            const pr::Command c = reinterpret_cast<pr::Command *>(host(at[q].submission))[sq[q]];
            if (++sq[q] == depth[q]) sq[q] = 0;
            if (q == 0) {
                const uint64_t address = c.word[6] | uint64_t(c.word[7]) << 32;
                if ((c.word[0] & 0xff) == 5) at[1].completion = address;
                if ((c.word[0] & 0xff) == 1) at[1].submission = address;
                answer(0, uint16_t(c.word[0] >> 16), 0);
                continue;
            }
            for (auto &p : pending) CHECK((p.c.word[0] >> 16) != (c.word[0] >> 16));
            ++commands;
            pending.push_back({c, uptime() + (latency ? random() % latency : 0)});
            most = std::max<unsigned>(most, unsigned(pending.size()));
        }
    }

    void run() {
        while (!quit) {
            const bool on = reg(pr::config) & 1;
            if (!on && enabled && !stubborn) {
                enabled = false;
                pending.clear();
                for (unsigned i = 0x1000; i < 0x1010; i += 4) reg(i) = 0;
                reg(pr::status) = 0;
            } else if (on && !enabled) {
                enabled = true;
                ++starts;
                depth[0] = pr::admin_depth;
                depth[1] = pr::io_depth;
                at[0] = {reg64(pr::submissions), reg64(pr::completions)};
                for (unsigned q = 0; q < 2; ++q) { sq[q] = cq[q] = 0; phase[q] = true; }
                reg(pr::status) = 1;
            }
            if (enabled && bus_master()) {
                if (!stubborn) fetch(0);
                fetch(1);
                if (!stalled) {
                    for (size_t i = 0; i < pending.size();) {
                        if (pending[i].due > uptime()) { ++i; continue; }
                        const auto c = pending[i].c;
                        pending.erase(pending.begin() + long(i));
                        finish(c);
                    }
                }
            }
            std::this_thread::sleep_for(std::chrono::microseconds(1));
        }
    }
};

static NvmeDriver *driver;
static Drive *drive;

static platform::UncachedDmaRegion region(size_t bytes) {
    auto *raw = static_cast<uint8_t *>(aligned_alloc(16384, (bytes + 16383) & ~size_t(16383)));
    memset(raw, 0, bytes);
    return {nullptr, physical(raw), uintptr_t(raw), bytes};
}

static void boot(uint32_t max_transfer) {
    // The model, driver and its threads of an earlier test stay behind, stopped.
    if (drive) { drive->quit = true; drive->thread.join(); }
    drive = new Drive;
    driver = static_cast<NvmeDriver *>(calloc(1, sizeof(NvmeDriver)));
    auto &d = *driver;
    d.lock = new IOLock;
    d.irq_lock = new IOSimpleLock;
    d.bar0.map(uint64_t(drive->bar), sizeof drive->bar);
    d.rc.map(uint64_t(drive->rc), sizeof drive->rc);
    *reinterpret_cast<uint32_t *>(drive->rc + platform::kPcieExtCfgData + 4) = 6;
    d.where = {1, 0};
    d.db_stride_bytes = 4;
    d.timeout_ms = 1000;
    d.scratch_dma = region(4096);
    d.prp_list_dma = region(NvmeDriver::kPages * 4096);
    for (unsigned q = 0; q < 2; ++q) {
        auto &pair = q ? d.io_q : d.admin_q;
        pair.depth = q ? pr::io_depth : pr::admin_depth;
        pair.qid = uint16_t(q);
        pair.sq_dma = region(pair.depth * sizeof(pr::Command));
        pair.cq_dma = region(pair.depth * sizeof(pr::Completion));
        pair.reset();
    }
    d.info.sector_bytes = kSector;
    d.info.total_blocks = kBlocks;
    d.info.max_transfer_bytes = max_transfer;
    d.info.supports_trim = true;
    g_nvme_irq = driver;
    drive->thread = std::thread([d = drive] { d->run(); });
    CHECK(enable_controller_and_create_ioq(d));
    d.has_threads = true;
    CHECK(kpi_IOCreateThread(watch_drive, driver) && kpi_IOCreateThread(finish_requests, driver));
    set_io_online(d, true);
    d.online = true;
    g_nvme = driver;
}
extern "C" uintptr_t kpi_ml_io_map(uint64_t address, uint64_t) { return address; }

// ---- Programs ----
struct Io {
    std::unique_ptr<Buffer> buffer;
    uint64_t block, count;
    std::atomic<bool> done{false};
    IOReturn status{};
    uint64_t bytes{};
    std::function<void()> then;
};
static void completed(void *target, void *, IOReturn status, uint64_t bytes) {
    auto &io = *static_cast<Io *>(target);
    CHECK(!spinning && interrupts && !locked);
    CHECK(!io.done && !io.buffer->maps);
    io.status = status;
    io.bytes = bytes;
    io.buffer->given_back = true;
    if (io.then) io.then();
    io.done = true;
}
static std::unique_ptr<Io> start(uint64_t block, uint64_t count, bool write, unsigned scatter = 16384,
                                 size_t offset = 0, uint8_t seed = 0, std::function<void()> then = {}) {
    auto io = std::make_unique<Io>();
    io->buffer = make_buffer(count * kSector, write, scatter, offset);
    io->block = block;
    io->count = count;
    io->then = std::move(then);
    if (write)
        for (uint64_t i = 0; i < count * kSector; ++i) io->buffer->cpu[i] = uint8_t((block + i / kSector) * 31 + i * 5 + seed);
    IOStorageCompletion completion{io.get(), completed, nullptr};
    CHECK(blk_doAsyncReadWrite(nullptr, reinterpret_cast<IOMemoryDescriptor *>(io->buffer.get()), block, count, nullptr,
                               &completion) == kIOReturnSuccess);
    return io;
}
static Io &wait(Io &io, uint64_t seconds = 200) {
    const uint64_t limit = uptime() + seconds * 1000000000ull;
    while (!io.done) {
        CHECK(uptime() < limit);
        std::this_thread::sleep_for(std::chrono::microseconds(20));
    }
    return io;
}
static bool holds(const Io &io, uint8_t seed) {
    for (uint64_t i = 0; i < io.count * kSector; ++i)
        if (io.buffer->cpu[i] != uint8_t((io.block + i / kSector) * 31 + i * 5 + seed)) return false;
    return true;
}
static void end(std::unique_ptr<Io> io) { forget(*io->buffer); }

static void write_ok(uint64_t block, uint64_t count, uint8_t seed) {
    auto io = start(block, count, true, 16384, 0, seed);
    CHECK(wait(*io).status == kIOReturnSuccess && io->bytes == count * kSector);
    end(std::move(io));
}
static void read_ok(uint64_t block, uint64_t count, uint8_t seed, unsigned scatter = 16384, size_t offset = 0) {
    auto io = start(block, count, false, scatter, offset);
    CHECK(wait(*io).status == kIOReturnSuccess && io->bytes == count * kSector);
    CHECK(holds(*io, seed));
    end(std::move(io));
}

// Every thread writes and compares its own part of the disk, in all sizes and alignments.
static void storm(unsigned threads, unsigned rounds) {
    std::vector<std::thread> all;
    const uint64_t share = kBlocks / threads;
    for (unsigned t = 0; t < threads; ++t)
        all.emplace_back([=] {
            std::mt19937 random(t);
            for (unsigned i = 0; i < rounds; ++i) {
                const uint64_t count = i % 5 == 4 ? share : 1 + random() % std::min<uint64_t>(share, 64);
                const uint64_t block = t * share + random() % (share - count + 1);
                const size_t offset = std::initializer_list<size_t>{0, 0, 512, 64, 100}.begin()[random() % 5];
                const unsigned scatter = random() % 2 ? 4096 : 16384;
                auto w = start(block, count, true, scatter, offset & ~size_t(3), uint8_t(i));
                CHECK(wait(*w).status == kIOReturnSuccess);
                end(std::move(w));
                if (i % 7 == 0) CHECK(blk_doSynchronizeCache(nullptr) == kIOReturnSuccess);
                if (i % 11 == 0) CHECK(blk_doDiscard(nullptr, block, 1) == kIOReturnSuccess);
                read_ok(block, count, uint8_t(i), scatter, offset);
            }
        });
    for (auto &t : all) t.join();
    CHECK(!driver->resets && !drive->dma_errors && driver->online);
}

static void errors() {
    // A read that fails once is repeated. A write is not, and reports what is on the disk before it.
    write_ok(0, 1024, 3);
    drive->fail_reads = 1;
    read_ok(0, 8, 3);
    drive->fail_reads = 1;
    read_ok(0, 1024, 3);
    drive->fail_reads = 1;
    drive->fail_status = 0x4000 | 0x281 << 1 | 0x8000;   // do not retry
    auto r = start(0, 8, false);
    CHECK(wait(*r).status == kIOReturnIOError && !r->bytes);
    end(std::move(r));
    drive->fail_status = 0x281 << 1;
    drive->fail_writes = 1;
    auto w = start(0, 1024, true, 16384, 0, 9);
    CHECK(wait(*w).status == kIOReturnIOError && w->bytes < 1024 * kSector && w->bytes % kSector == 0);
    CHECK(!memcmp(drive->media.data(), w->buffer->cpu, w->bytes));
    end(std::move(w));
    CHECK(!driver->resets);
}

// The drive stops for a while with reads and writes of several threads in it. Nobody notices but the clock.
static void hang() {
    write_ok(0, 4096, 1);
    drive->stalled = true;
    std::vector<std::thread> all;
    for (unsigned t = 0; t < 8; ++t)
        all.emplace_back([=] {
            if (t & 1) read_ok(t * 512, 512, 1);
            else write_ok(t * 512, 512, 2);
        });
    const uint64_t began = uptime();
    while (!driver->resets) std::this_thread::sleep_for(std::chrono::microseconds(50));
    CHECK(uptime() - began >= 20000000000ull);   // the drive gets its full 25 s
    drive->stalled = false;
    for (auto &t : all) t.join();
    CHECK(driver->resets == 1 && drive->starts == 2 && driver->online && !drive->dma_errors);
    for (unsigned t = 0; t < 8; ++t) read_ok(t * 512, 512, t & 1 ? 1 : 2);
}

// The drive hangs again on every command. The requests fail, and nothing touches their memory later.
static void gives_up() {
    write_ok(0, 1024, 1);
    drive->stalled = true;
    std::vector<std::unique_ptr<Io>> all(4);
    std::vector<std::thread> threads;
    for (unsigned t = 0; t < 4; ++t) threads.emplace_back([&, t] { all[t] = start(t * 64, 64, t & 1, 16384, 0, 8); });
    for (auto &t : threads) t.join();
    for (auto &io : all) CHECK(wait(*io).status == kIOReturnIOError && !io->bytes);
    drive->stalled = false;
    real_sleep(20000000000ull);
    CHECK(driver->resets == 2 && driver->online && !drive->dma_errors);
    for (auto &io : all) end(std::move(io));
    read_ok(0, 1024, 1);
}

// The drive neither answers nor resets. It must lose the bus before the requests end.
static void dead() {
    write_ok(0, 64, 1);
    drive->stalled = drive->stubborn = true;
    std::vector<std::unique_ptr<Io>> all(4);
    std::vector<std::thread> threads;
    for (unsigned t = 0; t < 4; ++t) threads.emplace_back([&, t] { all[t] = start(t * 64, 64, t & 1, 16384, 0, 8); });
    for (auto &t : threads) t.join();
    for (auto &io : all) CHECK(wait(*io).status == kIOReturnIOError && !io->bytes);
    CHECK(!driver->online && !drive->bus_master());
    drive->stalled = false;                      // too late
    real_sleep(20000000000ull);
    CHECK(!drive->dma_errors);
    CHECK(blk_doSynchronizeCache(nullptr) != kIOReturnSuccess);
    for (auto &io : all) end(std::move(io));
}

// An answer whose interrupt got lost is found without a reset.
static void lost_interrupt() {
    drive->silent = true;
    write_ok(0, 64, 5);
    drive->silent = false;
    read_ok(0, 64, 5);
    CHECK(!driver->resets);
}

// Wait until the drive has as many commands as it will get.
static void settle(unsigned commands) {
    for (int tries = 0; drive->most < commands && tries < 5000; ++tries) real_sleep(100000000ull);
    real_sleep(1000000000ull);
    if (drive->most != commands) fprintf(stderr, "%u commands at the drive, not %u\n", drive->most.load(), commands);
    CHECK(drive->most == commands);
}

// One thread sends many requests before the first is done.
static void one_thread() {
    write_ok(0, 32768, 4);
    drive->latency = 0;
    drive->stalled = true;
    std::vector<std::unique_ptr<Io>> all;
    for (unsigned i = 0; i < NvmeDriver::kMaxIoSlots; ++i) all.push_back(start(i * 64, 64, i & 1, 16384, 0, 4));
    for (auto &io : all) CHECK(!io->done);
    // Request 33 has to wait for a slot, on its own thread.
    std::atomic<bool> sent{false};
    std::unique_ptr<Io> extra;
    std::thread waits([&] { extra = start(4096, 1024, false); sent = true; });
    settle(NvmeDriver::kMaxIoSlots);
    CHECK(!sent);
    drive->stalled = false;
    waits.join();
    all.push_back(std::move(extra));
    for (auto &io : all) CHECK(wait(*io).status == kIOReturnSuccess && holds(*io, 4));
    for (auto &io : all) end(std::move(io));

    // One large request leaves room for others.
    drive->most = 0;
    drive->stalled = true;
    std::thread large([] { read_ok(0, 32768, 4); });
    settle(NvmeDriver::kRequestDepth);
    auto small = start(8, 8, false);
    drive->stalled = false;
    CHECK(wait(*small).status == kIOReturnSuccess && holds(*small, 4));
    end(std::move(small));
    large.join();
    CHECK(!driver->resets && !drive->dma_errors);
}

// IOBlockStorageDriver may send the next request from the callback. Fill the queue while it does.
static void chains() {
    write_ok(0, 32768, 6);
    constexpr unsigned kThreads = 40, kEach = 10;
    std::unique_ptr<Io> all[kThreads][kEach];
    std::atomic<unsigned> sent{0};
    std::function<void(unsigned, unsigned)> send = [&](unsigned t, unsigned i) {
        if (i == kEach) return;
        // The callback can run before start() returns, so later requests may be stored first.
        all[t][i] = start((t * kEach + i) * 16, i % 3 ? 16 : 4096, false, 4096, 0, 0, [&, t, i] { send(t, i + 1); });
        ++sent;
    };
    std::vector<std::thread> threads;
    for (unsigned t = 0; t < kThreads; ++t) threads.emplace_back(send, t, 0);
    for (auto &t : threads) t.join();
    while (sent < kThreads * kEach) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    for (auto &chain : all)
        for (auto &io : chain) {
            CHECK(wait(*io).status == kIOReturnSuccess && holds(*io, 6));
            end(std::move(io));
        }
    CHECK(!driver->resets && !drive->dma_errors);
}

// A request that fails while it waits for a slot leaves that slot to the next one.
static void failure_in_a_queue() {
    auto &d = *driver;
    Request full{}, failing{}, next{};
    int slots[NvmeDriver::kMaxIoSlots];
    for (int &slot : slots) slot = claim_slot(d, full);
    const auto waiting = [&](uint32_t n) {
        for (;;) {
            { IrqLock held(d); if (d.slot_waiters == n) return; }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    };
    std::atomic<int> got{-2};
    std::thread first([&] { CHECK(claim_slot(d, failing) == -1); });
    waiting(1);
    std::thread second([&] { got = claim_slot(d, next); });
    waiting(2);
    {
        IrqLock held(d);
        failing.failed = true;
        free_slot_locked(d, uint32_t(slots[5]));
    }
    first.join();
    for (int tries = 0; got == -2 && tries < 2000; ++tries) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    CHECK(got == slots[5]);
    second.join();
    IrqLock held(d);
    for (int slot : slots) free_slot_locked(d, uint32_t(slot));
}

// Everything already at the drive is done before the shutdown notification. Later requests fail.
extern "C" void kpi_IOService_systemWillShutdown(IOService *, IOOptionBits) {}
static void shutdown() {
    drive->stalled = true;
    std::vector<std::unique_ptr<Io>> all;
    for (unsigned i = 0; i < 16; ++i) all.push_back(start(i * 64, 64, true, 16384, 0, 7));
    std::thread off([] { prov_systemWillShutdown(nullptr, power::will_power_off); });
    real_sleep(1000000000ull);
    CHECK(!(drive->reg(pr::config) >> 14 & 3));
    CHECK(blk_doSynchronizeCache(nullptr) == kIOReturnNotReady);
    drive->stalled = false;
    off.join();
    CHECK((drive->reg(pr::config) >> 14 & 3) == 1 && drive->writes == 16);
    for (auto &io : all) CHECK(wait(*io).status == kIOReturnSuccess);
    for (auto &io : all) end(std::move(io));
}

// Behind a switch, an SSD without the startup partition is opened, read and closed.
extern "C" void kpi_IOLockFree(IOLock *) { CHECK(!"the threads still use the lock"); }
extern "C" void kpi_IOSimpleLockFree(IOSimpleLock *) { CHECK(!"the threads still use the lock"); }
extern "C" IOReturn kpi_IOService_disableInterrupt(IOService *, int) { return kIOReturnSuccess; }
extern "C" IOReturn kpi_IOService_unregisterInterrupt(IOService *, int) { return kIOReturnSuccess; }
static void closed(bool fatal) {
    uint8_t sectors[34 * kSector];
    int memory;
    driver->irq_nub = reinterpret_cast<IOService *>(kpi_IOBufferMemoryDescriptor_withOptions(0, 16, 16));   // any object
    driver->prp_list_dma.desc = reinterpret_cast<IOBufferMemoryDescriptor *>(&memory);
    if (fatal) {   // the watchdog wants to reset the drive while it is closed
        drive->fail_reads = 2;
        drive->reg(pr::status) = 3;
    }
    CHECK(raw_transfer(*driver, false, 0, 34, sectors) == !fatal);
    for (unsigned i = 0; !fatal && i < sizeof sectors; ++i) CHECK(sectors[i] == drive->media[i]);
    driver->prp_list_dma.desc = nullptr;   // the test's own, not to be released
    close_drive(driver);
    CHECK(!(drive->reg(pr::config) & 1) && !raw_transfer(*driver, false, 0, 34, sectors));
    real_sleep(30000000000ull);
    CHECK(!(drive->reg(pr::config) & 1) && !driver->io_online && driver->resets <= fatal);
}

int main() {
    for (uint32_t most : {4096u, 131072u, 2097152u}) {
        boot(most);
        storm(8, 25);
        boot(most);
        storm(48, 6);
        CHECK(drive->most > 8 && drive->most <= NvmeDriver::kMaxIoSlots);
    }
    boot(131072);
    one_thread();
    boot(131072);
    chains();
    boot(4096);
    failure_in_a_queue();
    boot(131072);
    shutdown();
    boot(131072);
    closed(false);
    for (unsigned i = 0; i < 20; ++i) {
        boot(131072);
        closed(true);
    }
    boot(131072);
    errors();
    boot(131072);
    hang();
    boot(131072);
    gives_up();
    boot(131072);
    dead();
    boot(131072);
    lost_interrupt();
    drive->quit = true;
    drive->thread.join();
    puts("PASS NVMe reads, writes, flushes and TRIM against a model drive: many threads, many requests from one thread, errors, hangs, resets, a dead drive, lost interrupts and shutdown");
    fflush(stdout);
    _Exit(0);
}

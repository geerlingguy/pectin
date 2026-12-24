#include "recovery.hpp"
#include "completion.hpp"
#include "submission.hpp"
#include "display_mapping.hpp"
#include "conversion.hpp"
#include "diagnostics.hpp"
#include "address_index.hpp"
#include "buffer_use.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>

using namespace pectin::v3d::diagnostics;

static void timing() {
    for (unsigned fail = 0; fail <= 9; ++fail) {
        unsigned calls = 0, stamps = 0;
        auto submit = [&](uint64_t *dt) {
            assert((dt != nullptr) == (calls == 0));
            if (dt) *dt = 31;
            return calls++ != fail;
        };
        auto clock = [&] { return ++stamps * 32u; };
        auto t = measure(submit, clock, true);
        assert(t.started == (fail > 0) && t.complete == (fail == 9));
        assert(t.first_us == 31 && t.series_us == (fail ? 32 : 0));
        assert(calls == (fail < 9 ? fail + 1 : 9) && stamps == (fail ? 2 : 0));
        auto zero = [](uint64_t *) { return true; };
        assert(!measure(zero, clock, true).started);
        assert(measure(zero, clock, false).complete);
    }
}

static void transfer() {
    static uint32_t src[copy::pixels], dst[copy::pixels];
    copy::prepare(src, dst);
    for (unsigned i = 0; i < copy::pixels; ++i) {
        assert(src[i] == (0xff000000u ^ (i * 2654435761u)));
        assert(dst[i] == 0xdeadbeefu);
    }
    memcpy(dst, src, sizeof src);
    assert(!copy::mismatches(src, dst));
    ++dst[1];
    ++dst[copy::pixels - 1];
    assert(copy::mismatches(src, dst) == 2);
    constexpr auto job = copy::request(0x10000, 0x20000);
    constexpr uint32_t expected[] = {0x650000, 65536, 1024, 0, 0, 131072, 0x03000400, 0x4000000, 0, 0, 0, 0};
    assert(!memcmp(expected, &job, sizeof job));
    static_assert(copy::megabytes_per_second(1024) == 49152);
}

static void dispatch() {
    uint64_t program[compute::words]{};
    compute::prepare(program);
    const uint64_t banks[] = {0x5400008005083001, 0x5400018405187105,
                              0x540002880528b209, 0x5400038c0538f30d};
    for (unsigned i = 0; i < 512; ++i) assert(program[i] == banks[i % 4]);
    for (unsigned i = 512; i < 518; ++i)
        assert(program[i] == (i < 514 ? 0x38200000bb03f000ull : 0x38000000bb03f000ull));
    constexpr auto old = compute::request(5, 0, 0);
    static_assert(old.cfg[4] == 16383);
    constexpr auto job = compute::request(7, 0x10000, 0x20000);
    constexpr uint32_t expected[] = {0x4000000, 65536, 65536, 0x4f0f100, 16384, 65542, 131072, 0};
    assert(!memcmp(expected, &job, sizeof job));
    static_assert(compute::rate(0, 16, 0).measured == 0);
    static_assert(compute::rate(32768, 16, 800000000).measured == 655);
    static_assert(compute::rate(32768, 16, 800000000).peak == 1024);
    static_assert(!compute::rate(1, 16, 800000000).plausible());
    static_assert(compute::rate(1, 16, 0).plausible());
}

static void page_table() {
    using namespace pectin::v3d;
    uint32_t values[] = {99, 0, 0, 0, 77};
    PageTable table{values};
    const PageRange span{1, 4};
    const auto untouched = [&] {
        assert(values[0] == 99 && !values[1] && !values[2] && !values[3] && values[4] == 77);
    };
    const auto empty = [](uint64_t) -> PhysicalRun { assert(false); return {}; };
    assert(!table.populate(span, 0, empty));
    assert(!table.populate(span, 12289, empty));
    assert(!table.populate({}, 4096, empty));
    assert(!table.populate(span, ~uint64_t{0}, empty));
    untouched();

    // A logical page split over contiguous descriptor runs needs one PTE.
    for (unsigned split = 1; split <= 4096; ++split) {
        assert(table.populate(span, 8193, [=](uint64_t at) -> PhysicalRun {
            if (!at) return {0x4000, split};
            if (at == split) return {0x4000 + split, 8192 - split};
            assert(at == 8192);
            return {PageTable::limit - 4096, 4096};
        }));
        assert(values[1] == 0x30000004 && values[2] == 0x30000005 && values[3] == 0x30ffffff);
        table.clear(1, 3);
        untouched();
    }
    const PhysicalRun invalid[] = {{0, 4096}, {0x8000, 0}, {0x8001, 16},
                                   {PageTable::limit, 4096}, {PageTable::limit - 4096, 4097}};
    for (auto run : invalid) {
        assert(!table.populate(span, 8193, [=](uint64_t at) {
            return at ? run : PhysicalRun{4096, 4096};
        }));
        untouched();
    }
    assert(!table.populate(span, 4096, [](uint64_t at) -> PhysicalRun {
        return {at ? 0x20800u : 0x10000u, 2048};
    }));
    untouched();
    assert(table.populate(span, 6144, [](uint64_t at) -> PhysicalRun {
        return {at ? 0x8000u : 0x1000u, 4096};
    }));
    assert(values[1] == 0x30000001 && values[2] == 0x30000008 && values[3] == 0);
    table.guard(3, 0x6001000);
    assert(values[3] == 0x10006001 && values[2] == 0x30000008 && values[4] == 77);
    table.clear(1, 3);
    untouched();
}

static void addresses() {
    using namespace pectin::v3d;
    using Arena = PageArena<1u << 20, 512>;
    static AddressIndex<Arena, 8192> index{};
    static_assert(sizeof(index) == 384 * 1024);
    struct Allocation { bool used; uint32_t gpu_va, size_bytes, owner; };
    static Allocation buffers[8192]{};
    PageRange holes[512];
    Arena arena{};
    arena.reset(holes);
    const auto first = arena.take(19), last = arena.take(16);
    const uint32_t a = first.first << 12, b = last.first << 12;
    auto find = [&](uint64_t va, uint64_t bytes) { return index.resolve(buffers, va, bytes); };
    assert(!find(a, 1));
    buffers[0] = {true, a, 73729, 1};
    buffers[8191] = {true, b, 65536, 2};
    index.assign(first, 0);
    index.assign(last, 8191);
    assert(find(a, 73729) == buffers && find(a + 65535, 2) == buffers);
    assert(find(a + 73728, 1) == buffers && !find(a + 73728, 2));
    assert(!find(a + 73729, 1) && !find(b - 1, 1));
    assert(index.holder(buffers, a) == buffers && index.holder(buffers, a + 73729) == buffers);
    assert(index.holder(buffers, b) == buffers + 8191 && !index.holder(buffers, b + 65536));
    assert(!index.holder(buffers, 0) && !index.holder(buffers, 1ULL << 32));
    assert(find(b, 65536) == buffers + 8191 && !find(b, 65537));
    assert(!find(0, 1) && !find(a, 0) && !find(a, UINT64_MAX));
    assert(!find(UINT32_MAX, 2) && !find(UINT64_MAX, 2) && !find((1ULL << 32) + a, 1));
    const auto owns = [&](uint32_t va, uint32_t bytes) {
        auto *entry = find(va, bytes);
        return entry && entry->owner == 1;
    };
    assert(command_spans({a, a + 256, a + 256, a + 272, a + 65536, 8193, 0}, owns));
    assert(!command_spans({a, a + 1, 0, 0, b, 1, 0}, owns));
    assert(command_spans({0, 0, a, a + 1, b, 1, 0}, owns));
    assert(!command_spans({a, a + 1, b, b + 1, 0, 0, 0}, owns));
    assert(!command_spans({a, a - 1, 0, 0, 0, 0, 0}, owns));
    assert(!command_spans({a, a, a, a, 0, 0, 0}, owns));

    index.retire(first, 7);
    arena.give(first);
    assert(index.retired[a >> 16] == 7 && index.retired[(a >> 16) + 1] == 7 && !index.retired[b >> 16]);
    assert(!find(a, 1) && !find(a + 65536, 1) && find(b, 1));
    assert(!index.holder(buffers, a) && !index.holder(buffers, a + 73729));
    const auto reused = arena.take(1);
    assert(reused.first == first.first);
    buffers[42] = {true, a, 100, 2};
    index.assign(reused, 42);
    assert(!owns(a, 1) && find(a, 100) == buffers + 42 && !find(a, 101));
    assert(!find(a + 65536, 1));
    buffers[42].used = false;
    assert(!find(a, 1));

    // Exercise independent slot and address reuse. Check the right boundary
    // of every new span and both ends of each released reservation.
    index.retire(reused);
    index.retire(last);
    arena.reset(holes);
    PageRange live[91]{};
    uint32_t seed = 82265;
    auto next = [&] {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        return seed;
    };
    for (unsigned step = 0; step < 24000; ++step) {
        const auto i = next() % 91;
        auto &r = live[i];
        if (r.first) {
            index.retire(r);
            assert(!find(r.first * 4096, 1) && !find(r.end * 4096 - 1, 1));
            arena.give(r);
            r = {};
        } else {
            const uint32_t size = 1 + next() % (3 * 65536);
            r = arena.take((size + 4095) / 4096);
            assert(r.first && !find(r.first * 4096, 1));
            const auto base = r.first * 4096;
            buffers[i] = {true, base, size, 1};
            index.assign(r, i);
            assert(find(base, size) == buffers + i && !find(base, size + 1));
        }
        for (unsigned j = 0; j < 91; ++j) {
            if (!live[j].first) continue;
            const auto end = buffers[j].gpu_va + buffers[j].size_bytes;
            assert(find(end - 1, 1) == buffers + j && !find(end - 1, 2));
        }
    }
}

static void pages() {
    using namespace pectin::v3d;
    PageArena<1u << 20, 512> arena;
    PageRange holes[512];
    arena.reset(holes);
    assert(!arena.take(0).first && !arena.take(~0u).first);
    const auto a = arena.take(1), b = arena.take(31), c = arena.take(15), d = arena.take(17);
    assert(a.first == 4096 && a.count() == 16 && b.first == a.end && b.count() == 32);
    arena.give(c);
    arena.give(a);
    assert(arena.take(7).first == c.first);
    arena.give(c);
    arena.give(b);
    assert(arena.used == 1 && holes[0].first == a.first && holes[0].end == c.end);
    auto low = arena.take(18);
    assert(low.first == a.first && holes[0].first == low.end);
    arena.give(d);
    assert(!arena.used && arena.frontier == low.end);
    arena.give(low);
    assert(arena.frontier == arena.base);
    assert(!arena.take(arena.limit - arena.base).first);
    auto full = arena.take(arena.limit - arena.base - 16);
    assert(full.first && !arena.take(1).first);
    arena.give(full);
    assert(arena.frontier == arena.base);

    // Release every other buffer of a busy desktop. Each one leaves a hole.
    static PageRange many[8192];
    const auto churn = [](auto &table) {
        table.reset(many);
        PageRange live[1200];
        for (auto &r : live) r = table.take(16 + 16 * (&r - live) % 48);
        for (unsigned i = 0; i < 1200; i += 2) table.give(live[i]);
        return table.used;
    };
    PageArena<1u << 20, 512> small;
    assert(churn(small) == 512 && small.lost);
    PageArena<1u << 20, 8192> enough;
    assert(churn(enough) == 600 && !enough.lost);
}

static void jobs() {
    using namespace pectin;
    using namespace v3d_svc;
    using Status = v3d::V2Result;
    static unsigned calls;
    static bool finished;
    static Status queued;
    auto sync = +[](const PectinClBatch &job, uintptr_t owner, uint64_t *dt) noexcept {
        assert(owner == 71 && job.post_sync_handles[3] == 54);
        ++calls;
        *dt = 41;
        return finished;
    };
    auto enqueue = +[](const PectinQueuedTfu &job, uintptr_t owner, uint64_t *seq) noexcept {
        assert(owner == 93 && job.bo_handles[63] == 25);
        ++calls;
        *seq = 0x100000005ull;
        return queued;
    };
    IOExternalMethodArguments request{};
    alignas(8) unsigned char storage[sizeof(PectinQueuedTfu) + 2]{};
    PectinClBatch batch{};
    batch.post_sync_handles[3] = 54;
    memcpy(storage + 1, &batch, sizeof batch);
    request.structureInputSize = sizeof batch;
    assert(submit(request, 71, sync) == kIOReturnBadArgument);
    request.structureInput = storage + 1;
    --request.structureInputSize;
    assert(submit(request, 71, sync) == kIOReturnBadArgument && !calls);
    ++request.structureInputSize;
    finished = true;
    assert(submit(request, 71, sync) == kIOReturnSuccess && calls == 1);
    uint64_t output[] = {99, 98, 97, 96};
    request.scalarOutput = output;
    request.scalarOutputCount = 4;
    finished = false;
    assert(submit(request, 71, sync) == kIOReturnIOError && calls == 2);
    assert(output[0] == 99 && request.scalarOutputCount == 4);
    finished = true;
    assert(submit(request, 71, sync) == kIOReturnSuccess && calls == 3);
    assert(output[0] == 41 && request.scalarOutputCount == 1);
    PectinQueuedTfu job{};
    job.bo_handles[63] = 25;
    memcpy(storage + 1, &job, sizeof job);
    request.structureInputSize = sizeof job - 1;
    assert(submit(request, 93, enqueue) == kIOReturnBadArgument);
    request.structureInputSize = sizeof job + 1;
    request.scalarOutputCount = 0;
    assert(submit(request, 93, enqueue) == kIOReturnBadArgument);
    request.scalarOutputCount = 4;
    request.scalarOutput = nullptr;
    assert(submit(request, 93, enqueue) == kIOReturnBadArgument && calls == 3);
    request.scalarOutput = output;
    const struct { Status result; IOReturn code; } failures[] = {
        {Status::kRejected, static_cast<IOReturn>(0xe00002e2u)},
        {Status::kQueueFull, kIOReturnBusy}, {Status::kOffline, kIOReturnNotReady},
        {Status::kBadArgs, kIOReturnBadArgument}
    };
    for (auto failure : failures) {
        queued = failure.result;
        assert(submit(request, 93, enqueue) == failure.code);
        assert(output[0] == 41 && request.scalarOutputCount == 4);
    }
    queued = Status::kOk;
    assert(submit(request, 93, enqueue) == kIOReturnSuccess && calls == 8);
    assert(output[0] == 0x100000005ull && output[1] == 98 && request.scalarOutputCount == 1);

    unsigned allocations = 0;
    auto acquire = [&](v3d::BoCreateResult &bo) {
        bo = {1, 2, 0x100000000ull};
        return ++allocations > 1;
    };
    assert(publish_buffer(request, kIOReturnNoMemory, acquire) == kIOReturnBadArgument && !allocations);
    request.scalarOutputCount = 4;
    assert(publish_buffer(request, kIOReturnNoMemory, acquire) == kIOReturnNoMemory);
    assert(request.scalarOutputCount == 4 && output[0] == 0x100000005ull);
    assert(publish_buffer(request, kIOReturnNotFound, acquire) == kIOReturnSuccess);
    assert(request.scalarOutputCount == 3 && output[0] == 1 && output[1] == 2 &&
           output[2] == 0x100000000ull && output[3] == 96);
}

static void displays() {
    using namespace pectin::v3d;
    DisplayMapping front{}, back{};
    BoCreateResult out{};
    struct Page { uint32_t handle, gpu_va; size_t size_bytes; } page{};
    unsigned calls = 0;
    auto map = [&](uint64_t base, size_t size) -> Page * {
        ++calls;
        if (base == 9) return nullptr;
        page = {calls, 0xffffe000, (size + 4095) & ~size_t(4095)};
        return &page;
    };
    assert(!front.owns(0) && !front.contains(0));
    assert(!front.resolve(0, 1, out, map) && !front.resolve(1, 0, out, map) && !calls);
    assert(front.resolve(1, 12, out, map) && out.handle == 1 && out.aligned_size == 4096);
    assert(front.contains(0xffffe000) && front.contains(0xffffefff));
    assert(!front.contains(0xffffdfff) && !front.contains(0xfffff000));
    assert(front.resolve(1, 4096, out, map) && calls == 1);
    assert(back.resolve(2, 4097, out, map) && calls == 2 && back.contains(0xffffffff));
    assert(!front.resolve(9, 8, out, map) && out.handle == 2 && front.owns(1));
    assert(front.resolve(1, 8, out, map) && calls == 3 && out.handle == 1);
    assert(front.resolve(1, 4097, out, map) && front.owns(4) && !front.owns(1));
    assert(front.resolve(3, 8, out, map) && front.owns(5) && back.owns(2));
}

static void completions() {
    using namespace pectin::v3d;
    CompletionHistory<3> history{};
    assert(history.result(0) == JobOutcome::Succeeded);
    assert(history.result(1) == JobOutcome::Pending);
    history.retire(1, false, false);
    history.retire(2, false, false);
    history.retire(3, true, true);
    for (unsigned i = 4; i < 1000; ++i) history.retire(i, true, false);
    assert(history.result(1) == JobOutcome::Failed);
    assert(history.result(2) == JobOutcome::Failed);
    assert(history.result(3) == JobOutcome::Cancelled);
    assert(history.result(4) == JobOutcome::Succeeded);
    assert(history.result(1000) == JobOutcome::Pending);
    history.retire(1000, false, false);
    assert(history.result(1) == JobOutcome::Expired);
    assert(history.result(2) == JobOutcome::Failed);
    assert(history.result(3) == JobOutcome::Cancelled);
    assert(history.result(999) == JobOutcome::Succeeded);
    assert(history.result(1000) == JobOutcome::Failed);

    // A failure keeps its reason; cancelled, successful and expired jobs report none.
    history.retire(1001, false, false, JobFault::Timeout);
    history.retire(1002, false, false, JobFault::PageFault);
    history.retire(1003, false, true, JobFault::Timeout);
    assert(history.fault(1001) == JobFault::Timeout && history.fault(1002) == JobFault::PageFault);
    assert(history.fault(1003) == JobFault::None && history.result(1003) == JobOutcome::Cancelled);
    assert(history.fault(1000) == JobFault::None && history.fault(999) == JobFault::None);
    assert(history.fault(1004) == JobFault::None && history.fault(0) == JobFault::None);
    history.retire(1004, false, false);
    assert(history.fault(1004) == JobFault::Other);
}

static void coherency() {
    pectin::v3d::MappingChanges changes{};
    unsigned attempts = 0;
    auto fail = [&] { ++attempts; return false; };
    assert(changes.synchronize(fail) && !attempts);
    changes.publish();
    changes.publish();
    assert(!changes.synchronize(fail) && !changes.idle() && attempts == 1);
    assert(changes.synchronize([&] { changes.publish(); return true; }));
    assert(!changes.idle());
    assert(changes.synchronize([] { return true; }) && changes.idle());
    assert(!changes.synchronize(fail, true) && attempts == 2 && !changes.idle());

    for (unsigned fail_at = 0; fail_at < 3; ++fail_at) {
        unsigned calls = 0;
        bool clean = pectin::v3d::finish_writes([&](uint32_t value, uint32_t busy) {
            assert(value == (calls ? 5u : 256u));
            assert(busy == (calls ? 1u : 256u));
            return calls++ != fail_at;
        });
        assert(clean == (fail_at == 2));
        assert(calls == (fail_at ? 2 : 1));
    }
}

static void recovery() {
    using namespace pectin::v3d;
    struct Sms {
        unsigned port, command, reads;
        bool stalled;
        void wr32(unsigned offset, unsigned value) {
            port = offset;
            command = value;
            reads = 0;
        }
        unsigned rd32(unsigned offset) {
            assert(port == offset);
            ++reads;
            if (stalled || reads == 1) return 0xfa;
            return reads == 2 ? 0xfb : 0xf0;
        }
    } sms{};
    unsigned waits = 0;
    auto delay = [&](unsigned us) { assert(us == 1); ++waits; };
    assert(transition(sms, Transition::Power, delay));
    assert(sms.port == 0x400 && sms.command == (1u << 29) && waits == 2);
    Recovery state{};
    unsigned attempts = 0, restores = 0;
    bool mmu = false;
    uint64_t now = 15;
    auto clock = [&] { return now; };
    auto reset = [&] { ++attempts; return transition(sms, Transition::Reset, delay); };
    auto restore = [&] { ++restores; return mmu; };
    auto retry = [&] { return state.attempt(reset, restore, clock); };
    assert(state.ready(clock, retry) && !attempts);
    sms.stalled = true;
    assert(!retry() && state.blocked() && !restores);
    assert(sms.port == 0 && sms.command == 4 && waits == 100002);
    sms.stalled = false;
    now += 999999;
    assert(!state.ready(clock, retry) && attempts == 1);
    ++now;
    assert(!state.ready(clock, retry) && restores == 1 && state.failed == 2);
    mmu = true;
    assert(!state.ready(clock, retry) && attempts == 2);
    now += 1000000;
    assert(state.ready(clock, retry) && !state.blocked() && state.completed == 1);
    assert(state.ready(clock, retry) && attempts == 3 && restores == 2);

    TileReserve pool{};
    TileOverflow first{}, second{};
    assert(!first.borrow(pool));
    pool.address = 4096;
    pool.bytes = TileOverflow::chunk;
    assert(first.borrow(pool) && !first.borrow(pool) && !second.borrow(pool));
    unsigned freed = 0;
    auto release = [&](const uint32_t *ids, unsigned n) {
        assert(n == TileOverflow::limit);
        for (unsigned i = 0; i < n; ++i) assert(ids[i] == 10 + i);
        freed += n;
    };
    for (unsigned i = 0; i < TileOverflow::limit; ++i) first.handles[first.count++] = 10 + i;
    assert(first.regions() == 5 && !first.retire(pool, true, release));
    assert(!first.regions() && freed == 4 && second.borrow(pool));
    assert(!first.retire(pool, true, release) && !first.borrow(pool));
    second.handles[second.count++] = 82;
    assert(second.retire(pool, false, release) == 1 && !second.regions());
    assert(!second.retire(pool, true, release) && freed == 4);
    assert(pool.state == TileReserve::State::Quarantined && !first.borrow(pool));
}

static void converted_sources() {
    using namespace pectin::v3d;
    static_assert(needs_conversion(kScanoutRgbaHalf));
    static_assert(!needs_conversion(kScanoutBgra));
    static_assert(!needs_conversion(0));
    int a, b;
    struct Buffer {
        bool used;
        int *scanout_source;
        uintptr_t owner;
        uint32_t scanout_pitch;
        uint64_t size_bytes;
    } slots[] = {{false, &a, 7, 64, 256}, {true, &b, 7, 64, 256},
                 {true, &a, 8, 64, 256}, {true, &a, 7, 63, 256},
                 {true, &a, 7, 64, 255}, {true, &a, 7, 64, 256}};
    assert(!find_conversion(slots, 5, &a, 7, 16, 4));
    assert(find_conversion(slots, 6, &a, 7, 16, 4) == &slots[5]);
    assert(find_conversion(slots, 6, &b, 7, 16, 4) == &slots[1]);
    assert(!find_conversion(slots, 6, &a, 7, UINT32_MAX, UINT32_MAX));
    slots[0].used = true;
    assert(find_conversion(slots, 6, &a, 7, 16, 4) == slots);
    slots[0].scanout_source = &b;
    assert(find_conversion(slots, 6, &a, 7, 16, 4) == &slots[5]);
}

static void independence() {
    constexpr unsigned n = PECTIN_JOB_BUFFERS;
    uint32_t a[n], b[n];
    for (unsigned i = 0; i < n; ++i) {
        a[i] = i + 1;
        b[i] = n + i + 1;
    }
    assert(!pectin_disjoint_jobs(a, 0, b, n));
    assert(!pectin_disjoint_jobs(a, n, b, 0));
    assert(!pectin_disjoint_jobs(a, n + 1, b, n));
    assert(!pectin_disjoint_jobs(a, n, b, n + 1));
    assert(pectin_disjoint_jobs(a, n, b, n));
    a[0] = b[n-1];
    assert(!pectin_disjoint_jobs(a, n, b, n));
    assert(!pectin_disjoint_jobs(b, n, a, n));
    assert(pectin_disjoint_jobs(a, n, b, n - 1));
    a[n-1] = b[0];
    assert(!pectin_disjoint_jobs(a, n, b, 1));
}

static void releases() {
    pectin::v3d::BufferUse idle{};
    assert(!idle.released() && idle.release() && idle.released());

    pectin::v3d::BufferUse busy{};
    assert(busy.pin() && busy.pin());
    assert(!busy.release() && busy.released());
    assert(!busy.unpin());
    assert(busy.unpin() && !busy.users());

    pectin::v3d::BufferUse kept{};
    assert(kept.pin() && !kept.unpin() && !kept.users());
    for (unsigned i = 0; i < 255; ++i) assert(kept.pin());
    assert(!kept.pin() && kept.users() == 255);
}

int main() {
    releases();
    // A full desktop leaves clients their slots, and the other way round.
    assert(pectin_queue_room(256, 0, 0) && pectin_queue_room(256 + 63, 63, 0));
    assert(!pectin_queue_room(64, 64, 0) && !pectin_queue_room(256 + 64, 64, 0));
    assert(pectin_queue_room(64, 64, 1) && pectin_queue_room(255 + 64, 64, 1) && !pectin_queue_room(256, 0, 1));
    independence();
    converted_sources();
    completions();
    coherency();
    recovery();
    displays();
    jobs();
    page_table();
    pages();
    addresses();
    timing();
    transfer();
    dispatch();
    puts("PASS GPU reset, tile retirement, job replies, display mappings, page reuse, copy, QPU instruction stream, job layouts and timing");
}

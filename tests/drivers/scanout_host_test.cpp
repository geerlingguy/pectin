#include "software_frame.hpp"
#include "cursor.hpp"
#include "hvs_plane.hpp"
#include "swap.hpp"
#include "display_bcm2712.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

using namespace pectin::display::scanout;

static void display_scaling() {
    using namespace pectin::display;
    constexpr Raster hd{1920, 1080, 7680}, qhd{2560, 1440, 10240};
    constexpr auto bytes = 1280 * 720 * 4;
    constexpr auto frame = Raster::for_copy(1280, 720, qhd, bytes);
    static_assert(frame.pitch == 5120);
    static_assert(!Raster::for_copy(1280, 720, qhd, bytes - 1).width);
    static_assert(!Raster::for_copy(4097, 720, hd, UINT32_MAX).width);
    static_assert(!Raster::for_copy(1280, 0, hd, UINT32_MAX).width);
    static_assert(Raster::for_copy(1281, 720, hd, UINT32_MAX).pitch == 5184);
    static_assert(Raster::for_copy(1920, 1080, {1920, 1080, 8192}, UINT32_MAX).pitch == 8192);
    static_assert(hvs::coefficient_word(5) == (240u | 240u << 9));
    for (unsigned i = 0; i < 5; ++i) assert(hvs::coefficient_word(i) == hvs::coefficient_word(10 - i));
    for (bool d0 : {false, true}) {
        const uint32_t base[] = {d0 ? 0x490cc007u : 0x6000c007u, 0, d0 ? 0xfff0u : 0x4000fff0u,
                                 (1439u << 16) | 2559u, 0, 0x1000801, 0xabc00000, 10240};
        const hvs::Desktop native(base, {}, 2560, 1440, 1, 0x6c0);
        assert(native.size == 9 && native.words[0] == (d0 ? 0x490cc007u : 0x4900c007u));
        assert(hvs::pointer_word(native.words[0]) == 5 && native.words[7] == base[7]);
        // A single 720p source, two 16:9 destinations. Only the swap knows which one.
        const hvs::Desktop a(base, frame, hd.width, hd.height, 0, 0x6c0);
        const hvs::Desktop b(base, frame, qhd.width, qhd.height, 1, 0x6c0);
        assert(a.size == 18 && b.size == 18);
        assert(a.words[3] == ((1079u << 16) | 1919) && b.words[3] == base[3]);
        assert(a.words[9] == 0 && b.words[9] == 512);
        assert(b.words[0] == (d0 ? 0x520c4007u : 0x52004007u));
        assert(b.words[2] == base[2] && b.words[4] == ((719u << 16) | 1279));
        assert(hvs::pointer_word(b.words[0]) == 6 && b.words[6] == base[5] && b.words[7] == base[6]);
        assert(b.words[8] == 5120 && b.words[10] == 0x40800060 && b.words[11] == b.words[10]);
        assert(b.words[12] == hvs::context && b.words[13] == 0x6c0 && b.words[16] == 0x6c0);
        assert(b.words[17] == hvs::end && ((b.words[0] >> 24) & 63) == b.size);
        const hvs::Desktop cursor_update(base, frame, qhd.width, qhd.height, 1, 0x6c0);
        for (unsigned i = 0; i < b.size; ++i) assert(cursor_update.words[i] == b.words[i]);
        const hvs::Desktop restored(base, qhd, 2560, 1440, 1, 0x6c0);
        for (unsigned i = 0; i < native.size; ++i) assert(restored.words[i] == native.words[i]);
        const hvs::Desktop inset(base, {1440, 1080, 5760}, 1920, 1080, 0, 0x6c0);
        assert(inset.size == 9 && inset.words[1] == 240 && inset.words[7] == 5760);
        const hvs::Desktop narrow(base, {1024, 768, 4096}, 1920, 1080, 0, 0x6c0);
        assert(narrow.words[1] == 240 && narrow.words[3] == ((1079u << 16) | 1439));
        const hvs::Desktop wide(base, {2560, 1080, 10240}, 1920, 1080, 1, 0x6c0);
        assert(wide.words[1] == (135u << 16) && wide.words[3] == ((809u << 16) | 1919));
        const hvs::Desktop half(base, {3840, 2160, 15360}, 1920, 1080, 0, 0x6c0);
        assert(half.size == 16 && half.words[10] == 0x02000000 && half.words[11] == 32767);
        assert(half.words[12] == half.words[10] && half.words[14] == hvs::context);
        const hvs::Desktop mixed(base, {1921, 1080, 7744}, 1280, 720, 1, 0x6c0);
        assert(mixed.size == hvs::Desktop::limit && mixed.words[mixed.size - 1] == hvs::end);
    }
}

static void cursor_scaling() {
    using namespace pectin::display::cursor;
    using namespace pectin::display::hvs;
    static_assert(banks * bank_bytes == 192 * 1024);
    // Replay the 26B131 cursor rectangles, including the letterboxed mode.
    for (unsigned n : {64, 85, 128, 192, 230, 256, 512}) {
        for (unsigned skip = 0; skip < n; ++skip) {
            const auto part = span(128, n, skip, n - skip);
            assert(part.offset + part.axis.input <= 128 && part.axis.output == n - skip);
            if (n == 128 || n == 64) {
                assert(part.offset == skip * (128 / n));
                continue;
            }
            // The first visible output keeps the same sampling coordinate
            // as it had before clipping, to within one 1/64 phase step.
            const int phase = int(part.axis.phase ^ 64) - 64;
            const int start = int(part.offset * 65536) + phase * 1024;
            const auto full = span(128, n, 0, n);
            const int expected = (int(full.axis.phase ^ 64) - 64) * 1024 +
                                 int(skip * full.axis.increment);
            assert(start <= expected && expected - start < 1024);
        }
    }

    Snapshot image{nullptr, {25, 30, 192, 192}, 128, 128};
    for (unsigned port : {0, 1}) for (unsigned control : {0x490cc007u, 0x4900c007u}) {
        const pectin::display::cursor::Plane plane(image, 1920, 1080, 0x12abc00000ull, control, port, 0x690);
        assert(plane.size == 18 && plane.words[0] == 0x52004007u);
        assert(plane.words[1] == (30u << 16 | 25) && plane.words[2] == 0x2000fff0u);
        assert(plane.words[3] == 0x00bf00bfu && plane.words[4] == 0x007f007fu);
        assert(plane.words[5] == context && (plane.words[6] & 255) == 0x12);
        assert(plane.words[7] == 0xabc00000 && plane.words[8] == 512);
        assert(plane.words[9] == port * port_lines + desktop_lines);
        assert(plane.words[10] == 0x40aaaa75 && plane.words[11] == plane.words[10]);
        assert(plane.words[12] == context && plane.words[17] == end);
        for (unsigned i = 13; i < 17; ++i) assert(plane.words[i] == 0x690);
    }
    image.rect = {-3, -7, 192, 192};
    const pectin::display::cursor::Plane clipped(image, 1920, 1080, 0, 0x490cc007, 0, 0x690);
    assert(clipped.words[1] == 0 && clipped.words[3] == (184u << 16 | 188));
    assert(clipped.words[7] == 4 * 512 + 4);
    image.rect = {1919, 1079, 256, 64};
    const pectin::display::cursor::Plane mixed(image, 1920, 1080, 0, 0x490cc007, 0, 0x690);
    assert(mixed.size == mixed.limit && mixed.words[3] == 0);
    assert(mixed.words[11] == 0x02000000 && mixed.words[12] == 32767);
}

static void cursor_plane() {
    using namespace pectin::display::cursor;
    uint32_t record[0x6e0 / 4]{};
    record[0x14c / 4] = mask;
    record[0xa0 / 4] = 37;
    record[0xbc / 4] = 1;
    record[0xc4 / 4] = 4;
    record[0xc8 / 4] = 2;
    record[0x11c / 4] = uint32_t(-2);
    record[0x120 / 4] = 7;
    record[0x124 / 4] = 4;
    record[0x128 / 4] = 2;
    const auto frame = Update::read(record);
    assert(frame.surface == 37 && frame.destination.x == -2);
    record[0x150 / 4] = mask;
    assert(!Update::read(record).surface);

    uint32_t raw[12] = {99, 0, 0, 0x80665544, 0xff446688, 0, 99, 0, 4, 5, 6, 0};
    Image src{reinterpret_cast<uint8_t *>(raw), 5, 2, 24, sizeof(raw)};
    constexpr uint32_t bgra = 0x42475241;
    assert(frame.accepts(src, bgra) && !frame.accepts(src, 0));
    static uint32_t pixels[bank_bytes / sizeof(uint32_t)]{};
    uint32_t shadow[source_side * source_side]{};
    Snapshot cache{shadow};
    assert(cache.refresh(frame, src) == Snapshot::bitmap);
    assert(cache.refresh(frame, src) == Snapshot::unchanged);
    auto move = frame;
    move.destination.x += 8;
    assert(cache.refresh(move, src) == Snapshot::geometry);
    cache.upload(pixels);
    assert(!pixels[0] && !pixels[1] && pixels[2] == 0x80665544 && pixels[16+3] == 6);
    raw[3] = 7; // same surface, new frame
    assert(cache.refresh(move, src) == Snapshot::bitmap);
    cache.upload(pixels);
    assert(pixels[2] == 7);
    src.bytes = 43;
    assert(!frame.accepts(src, bgra));
    src.bytes = sizeof(raw);
    src.pitch = 16;
    assert(!frame.accepts(src, bgra));
    const auto place = [](Rect r) {
        return Plane({nullptr, r, r.width, r.height}, 10, 8, 0, 0x490cc007, 0, 0x690);
    };
    const auto pos = place(frame.destination);
    assert(pos.size == 9 && pos.words[0] == 0x4900c007);
    assert(pos.words[6] == 8 && pos.words[1] == (7u << 16) && pos.words[3] == 1);
    const auto edge = place({9, -1, 128, 128});
    assert(edge.words[6] == 512 && edge.words[7] == 512 && edge.words[1] == 9 && edge.words[3] == (7u << 16));
    assert(!place({INT32_MIN, 0, 128, 128}).size);
    assert(!place({0, INT32_MAX, 128, 128}).size);
    assert(!place({}).size);
    for (int n : {64, 65, 128}) {
        Update size{37, {0, 0, n, n}, {0, 0, n, n}};
        Image all{reinterpret_cast<uint8_t *>(pixels), 128, 128, 512, source_bytes};
        assert(size.accepts(all, bgra));
        const auto end = (n-1) * 128 + n-1;
        pixels[end] = 0xff3377aa;
        assert(cache.refresh(size, all) == Snapshot::bitmap);
        pixels[end] = 0;
        cache.upload(pixels);
        assert(pixels[(n-1) * (row_bytes(n)/4) + n-1] == 0xff3377aa);
    }
    // Same 128px surface on a 1080p output with multiple logical modes.
    uint32_t pattern[128 * 128]{};
    for (unsigned y = 0; y < 128; ++y) for (unsigned x = 0; x < 128; ++x)
        pattern[y * 128 + x] = 0xff000000u | (2 * y << 8) | (2 * x);
    Image full{reinterpret_cast<uint8_t *>(pattern), 128, 128, 512, sizeof(pattern)};
    Update oversized{37, {0, 0, 129, 128}, {0, 0, 128, 128}};
    Image large{reinterpret_cast<uint8_t *>(pixels), 129, 128, 576, bank_bytes};
    assert(!oversized.accepts(large, bgra));
    bool first = true;
    for (int n : {128, 192, 230, 256, 512, 64, 128}) {
        Update size{37, {0, 0, 128, 128}, {-3, -7, n, n}};
        assert(size.accepts(full, bgra));
        const auto change = cache.refresh(size, full);
        assert(change == (first ? Snapshot::bitmap : Snapshot::geometry));
        if (first) cache.upload(pixels);
        first = false;
        for (unsigned i = 0; i < 128 * 128; ++i) assert(pixels[i] == pattern[i]);
        size.destination.x = 50;
        assert(cache.refresh(size, full) == Snapshot::geometry);
        assert(cache.refresh(size, full) == Snapshot::unchanged);
        size.destination.width = 513;
        assert(!size.accepts(full, bgra));
        size.destination = {0, 0, 128, 513};
        assert(!size.accepts(full, bgra));
    }
    Storage storage{};
    for (unsigned a = 0; a < banks; ++a) for (unsigned b = 0; b < banks; ++b) {
        storage.images[0] = a;
        storage.images[1] = b;
        unsigned i = storage.available(0, 1);
        assert(i < banks && i != a && i != b);
    }
    puts("PASS native cursor swaps, HVS scaling, alpha, image reuse, storage bounds and clipping");
}

static void compositing() {
    for (unsigned a = 0; a <= 255; ++a) {
        for (unsigned dst = 0; dst <= 255; ++dst) {
            for (unsigned src = 0; src <= 255; ++src) {
                unsigned expected = src + (dst * (255 - a) + 127) / 255;
                if (expected > 255) expected = 255;
                assert(channel(src, dst, 255 - a) == expected);
            }
        }
    }
    assert(over(0x00010203, 0x40112233) == 0x40112233);
    assert(over(0x80010203, 0xff020406) == 0xff020406);
    assert(over(0x80f04021, 0xffffffff) == 0xffffbfa0);
    for (unsigned input = 1; input <= 192; input++) {
        for (unsigned output = 1; output <= 192; output++) {
            Samples samples(input, output);
            for (unsigned i = 0; i < output; i++, samples.advance())
                assert(samples.index == i * input / output);
        }
    }
}

static void receipts() {
    using pectin::display::SwapReceipts;
    SwapReceipts client{};
    constexpr uint64_t poll = 0x80000001ULL;
    assert(!client.ready(0, 1) && !client.ready(0, poll));
    assert(client.begin() == 1 && !client.begin());
    assert(!client.claim(0) && !client.claim(2) && !client.claim(0x100000001ULL));
    assert(client.claim(1));
    client.complete();
    assert(client.ready(1, 1) && !client.ready(0x100000001ULL, poll));
    assert(!client.ready(1, 0x100000001ULL));
    assert(!client.claim(1));
    assert(client.begin() == 2 && !client.claim(1) && client.claim(2)); // cancel
    assert(!client.ready(2, poll) && client.ready(1, poll));
    assert(client.begin() == 3 && client.claim(3));
    client.complete();
    assert(!client.ready(1, 1) && client.ready(1, 0x80000000ULL));
    for (unsigned i = 4; i <= 18; ++i) {
        assert(client.begin() == i);
        client.cancel_all();
        assert(!client.ready(i, poll));
    }
    assert(client.ready(3, poll) && !client.ready(1, poll));
    assert(client.begin() == 19);
    assert(!client.ready(3, poll) && client.ready(3, 1));
    SwapReceipts wrap{UINT32_MAX, UINT32_MAX, 0xffff, false};
    assert(wrap.begin() == 1 && !wrap.ready(UINT32_MAX, poll) && !wrap.ready(1, poll));
    assert(!wrap.accepted && !wrap.history);
}

static void conversion_history() {
    pectin::display::ConversionHistory history{};
    history.copy_attempt(true);
    assert(history.acquire());     // cold even after a rejection
    history.copy_attempt(true);
    history.copy_attempt(true);
    assert(!history.acquire());    // nothing wrote either buffer
    history.copy_attempt(false);
    history.copy_attempt(true);
    assert(history.acquire());     // cannot undo a real overwrite
    history.copy_attempt(false);
    history.failed();
    assert(history.acquire());
    history.failed();
    history.copy_attempt(true);
    assert(history.acquire());     // a failed direct draw still matters
    history.expire();
    history.copy_attempt(true);
    assert(history.acquire() && !history.acquire());
    history.supersede();
    assert(!history.acquire());
    const auto stats = history.snapshot();
    assert(stats.rejected == 6 && stats.copies == 2);
    assert(stats.failures == 2 && stats.expired == 1 && stats.superseded == 1);
}

static void swap_timing() {
    using namespace pectin::display;
    ConversionHistory history{};
    history.acquire();
    history.held_swap(false);
    history.held_swap(true);
    history.held_swap(true);
    history.supersede();
    assert(!history.acquire());
    history.supersede();
    for (auto reason : {CopyResult::Done, CopyResult::Fault, CopyResult::InvalidTarget,
                        CopyResult::NoSurface, CopyResult::Unsupported, CopyResult::NoConversion,
                        CopyResult::Mapping})
        history.stats.rejection.record(reason, 2, 3, {7, 5}, 25);
    auto s = history.snapshot();
    assert(s.early == 2 && s.early_superseded == 1 && s.other_held == 1);
    auto r = s.rejection;
    assert(r.missing == 1 && r.invalid == 1 && r.unsupported == 1 && r.unconverted == 1 && r.mapping == 1);
    assert(r.hardware_us == 35 && r.buffers_us == 25 && r.resolve_us == 65);
    assert(r.present_us == 10 && r.acquire_us == 15);
    history.reject_before_acquire(2, {0, 3}, 41);
    s = history.snapshot();
    assert(s.rejected == 1 && s.rejection.before_acquire == 1 && s.rejection.unconverted == 2);
    assert(s.rejection.acquire_us == 15 && s.rejection.resolve_us == 103);
    assert(!history.acquire());
}

static void software_frame() {
    uint32_t request[0x108 / 4]{};
    request[0xd8 / 4] = 0x80000007;
    request[0xdc / 4] = 2;
    request[0xe0 / 4] = 0xff123456;
    request[0x54 / 4] = 19;
    request[0x58 / 4] = 20;
    request[0x5c / 4] = 21;
    request[0xa8 / 4] = 1;
    request[0xb0 / 4] = 2;
    request[0xb4 / 4] = 1;
    request[0x80 / 4] = 1;
    request[0x88 / 4] = 1;
    request[0x8c / 4] = 1;
    assert(!SoftwareFrame(request, 0x107, 0).count);
    assert(!SoftwareFrame(request, 0x6e0, 0).count);
    SoftwareFrame frame(request, sizeof request, 0);
    assert(frame.count == 2 && frame.planes[0].surface == 19);
    assert(frame.planes[1].surface == 21 && frame.planes[1].slot == 2);
    alignas(8) uint32_t out[10]{};
    Canvas target{reinterpret_cast<uint8_t *>(out), 4, 2, 20};
    const uint32_t pixels[] = {0x11334455, 0x80112233};
    Image image{reinterpret_cast<const uint8_t *>(pixels), 2, 1, 8, 8};
    auto base = frame.planes[0];
    base.destination.x = -1;
    assert(!frame.paint(target, base, image));
    base.destination.x = 3;
    assert(!frame.paint(target, base, image));
    image.bytes = 7;
    assert(!frame.paint(target, frame.planes[0], image));
    assert(!frame.painted);
    for (auto v : out) assert(v == 0);
    image.bytes = 8;
    assert(frame.paint(target, frame.planes[0], image) && frame.painted);
    assert(out[0] == 0xff563412 && out[1] == 0xff334455 && out[2] == 0xff112233);
    assert(out[5] == out[0] && out[8] == out[0] && !out[4] && !out[9]);
    assert(frame.paint(target, frame.planes[1], image));
    assert(out[1] == over(pixels[1], 0xff334455) && !out[4] && !out[9]);
    request[0xd8 / 4] = request[0xdc / 4] = 1;
    assert(!SoftwareFrame(request, sizeof request, 1).count);
    request[0x104 / 4] = 8;
    SoftwareFrame mode8(request, sizeof request, 5);
    assert(mode8.count == 1 && mode8.background == 5);
    request[0x54 / 4] = 0;
    assert(!SoftwareFrame(request, sizeof request, 5).count);
}

static void observations() {
    pectin::display::ScanoutStats counters{};
    counters.settle(true);  // no pending primary change
    counters.arm();
    counters.settle(true);
    counters.settle(true);  // second poll of the same list
    assert(counters.armed == 1 && counters.confirmed == 1 && !counters.uncertain);
    counters.arm();
    counters.settle();      // time elapsed without an observed latch
    counters.arm();
    counters.arm();         // a mode transition invalidates outstanding work
    counters.settle(true);
    assert(counters.armed == 4 && counters.confirmed == 2 && counters.uncertain == 2);
}

int main() {
    display_scaling();
    cursor_scaling();
    cursor_plane();
    swap_timing();
    software_frame();
    observations();
    conversion_history();
    receipts();
    compositing();
    alignas(8) uint32_t framebuffer[16]{};
    const Canvas target{reinterpret_cast<uint8_t *>(framebuffer), 5, 2, 32};
    target.clear(0xcc112233);
    for (unsigned i = 0; i < 16; ++i)
        assert(framebuffer[i] == ((i % 8) < 4 ? 0xcc332211 : 0));
    alignas(8) const uint32_t pixels[] = {1, 2, 3, 4, 5, 6};
    const Image image{reinterpret_cast<const uint8_t *>(pixels), 5, 1, 24, 24};
    target.draw(image, {0, 0, 5, 1}, {0, 0, 5, 1}, true);
    for (unsigned i = 0; i < 5; i++) assert(framebuffer[i] == (pixels[i] | 0xff000000));
    target.draw(image, {1, 0, 2, 1}, {1, 1, 4, 1}, true);
    assert(framebuffer[9] == 0xff000002 && framebuffer[10] == 0xff000002);
    assert(framebuffer[11] == 0xff000003 && framebuffer[12] == 0xff000003);
    assert(framebuffer[13] == 0);
    target.draw(image, {0, 0, 3, 1}, {1, 1, 3, 1}, true);
    assert(framebuffer[9] == 0xff000001 && framebuffer[10] == 0xff000002);
    target.draw(image, {0, 0, 1, 1}, {INT32_MAX, 0, 1, 1}, true);
    target.draw(image, {1, 0, 4, 1}, {2, 0, 4, 1}, true);
    Image truncated = image;
    truncated.bytes--;
    target.draw(truncated, {1, 0, 1, 1}, {0, 0, 1, 1}, true);
    for (unsigned i = 0; i < 5; i++) assert(framebuffer[i] == (pixels[i] | 0xff000000));
    puts("PASS BGRA blending, nearest-neighbor sampling, opaque spans, bounds and odd-width clears");
}

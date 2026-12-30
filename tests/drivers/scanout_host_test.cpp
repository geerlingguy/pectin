#include "software_frame.hpp"
#include "cursor.hpp"
#include "hvs_plane.hpp"
#include "display_iommu.hpp"
#include "film_layer.hpp"
#include "../../graphics/metal/renderer/films.h"
#include <cmath>
#include <utility>
#include "swap.hpp"
#include "overscan.hpp"
#include "display_bcm2712.hpp"
#include "text_console.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

using namespace pectin::display::scanout;

static void flip_wait() {
    using pectin::display::FlipWait;
    // The list switches `lag` after the end of the frame. Returns when the wait notices.
    const auto finish = [](uint64_t frame, uint64_t start, uint64_t lag) {
        FlipWait wait;
        uint64_t now = start;
        while (now < frame + lag) {
            const uint64_t interrupt = (now / frame + 1) * frame;
            const uint64_t timeout = now + wait.sleep_us(45000 - (now - start));
            const bool woken = interrupt <= timeout;
            now = woken ? interrupt : timeout;
            wait.woke(woken);
        }
        return now;
    };
    for (uint64_t frame : {6944u, 8333u, 16667u}) {
        for (uint64_t lag : {1u, 300u, 1500u}) {
            const uint64_t seen = finish(frame, 1000, lag);
            assert(seen >= frame + lag && seen < frame + lag + FlipWait::step_us);
        }
    }
    FlipWait wait;
    assert(wait.sleep_us(45000) == FlipWait::frame_us && wait.sleep_us(50) == 50);
    wait.woke(true);
    for (unsigned i = 0; i < FlipWait::steps; ++i) {
        assert(wait.sleep_us(45000) == FlipWait::step_us && wait.sleep_us(50) == 50);
        wait.woke(false);
    }
    assert(wait.sleep_us(45000) == FlipWait::frame_us);
    puts("PASS a flip is noticed in the vertical blank after its frame");
}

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
    // Drawn in the back buffer: any size that fits in the display's own frame, with the row layout of a copy.
    constexpr auto own = Raster::for_direct(1920, 1080, hd), smaller = Raster::for_direct(1280, 720, hd);
    static_assert(own.pitch == 7680 && !own.scaled(hd));
    static_assert(smaller.width == 1280 && smaller.height == 720 && smaller.pitch == 5120 && smaller.scaled(hd));
    static_assert(Raster::for_direct(1344, 756, hd).pitch == 5376);
    static_assert(!Raster::for_direct(2560, 1440, hd).width && !Raster::for_direct(320, 200, hd).width);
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

static void underscan() {
    using namespace pectin::display;
    using overscan::Scan;
    // The slider at 90%, a 4:3 mode, and rectangles that are not an inset.
    constexpr Rect small{96, 54, 1728, 972};
    static_assert(hvs::inset(small, 1920, 1080).width == 1728);
    static_assert(hvs::inset({240, 0, 1440, 1080}, 1920, 1080).x == 240);
    for (Rect r : {Rect{0, 0, 1920, 1080}, Rect{0, 0, 1728, 972}, Rect{96, 54, 1728, 970}, Rect{-96, 0, 2112, 1080},
                   Rect{960, 0, 0, 1080}, Rect{}}) assert(!hvs::inset(r, 1920, 1080).width);

    const uint32_t base[] = {0x490cc007u, 0, 0xfff0u, (1079u << 16) | 1919u, 0, 0x1000801, 0xabc00000, 7680};
    const hvs::Desktop native(base, {}, 1920, 1080, 0, 0x6c0, small);
    assert(native.size == 18 && native.words[1] == (54u << 16 | 96));
    assert(native.words[3] == (971u << 16 | 1727) && native.words[4] == base[3] && native.words[8] == 7680);
    // A picture with exactly the size of the area is not scaled, but has its own size and pitch.
    const hvs::Desktop exact(base, {1728, 972, 6912}, 1920, 1080, 0, 0x6c0, small);
    assert(exact.size == 9 && exact.words[1] == native.words[1]);
    assert(exact.words[3] == (971u << 16 | 1727) && exact.words[7] == 6912);
    // More than 2:1 falls back to the whole output.
    const hvs::Desktop dense(base, {3840, 2160, 15360}, 1920, 1080, 0, 0x6c0, small);
    assert(dense.words[1] == 0 && dense.words[3] == base[3]);
    // A 4:3 mode gets the same list with and without its area.
    const hvs::Desktop bars(base, {1024, 768, 4096}, 1920, 1080, 0, 0x6c0);
    const hvs::Desktop same(base, {1024, 768, 4096}, 1920, 1080, 0, 0x6c0, {240, 0, 1440, 1080});
    assert(bars.size == same.size);
    for (unsigned i = 0; i < bars.size; ++i) assert(bars.words[i] == same.words[i]);

    static_assert(overscan::plain.timing(true, 16) == Scan::underscan);
    uint8_t cta[128] = {2, 3, 4, 0};
    assert(overscan::read(cta).timing(true, 16) == Scan::overscan);
    assert(overscan::read(cta).timing(false, 0) == Scan::overscan);
    cta[3] = 0x80;   // computer formats are underscanned
    assert(overscan::read(cta).timing(false, 16) == Scan::overscan);
    assert(overscan::read(cta).timing(false, 0) == Scan::underscan && overscan::read(cta).timing(false, 1) == Scan::underscan);
    // A video block, then capabilities: preferred none, computer selectable, television underscanned.
    const uint8_t blocks[] = {0x41, 16, 0xe2, 0, 0x0e};
    for (unsigned i = 0; i < sizeof blocks; ++i) cta[4 + i] = blocks[i];
    cta[2] = 4 + sizeof blocks;
    cta[3] = 0;
    assert(overscan::read(cta).timing(true, 16) == Scan::underscan);
    assert(overscan::read(cta).timing(true, 0) == Scan::selectable);
    cta[8] |= 0x10;   // the preferred timing has a rule of its own
    assert(overscan::read(cta).timing(true, 16) == Scan::overscan && overscan::read(cta).timing(false, 16) == Scan::underscan);
    cta[2] = 8;       // the block no longer fits
    assert(overscan::read(cta).timing(false, 16) == Scan::overscan);
    cta[2] = 255;
    assert(overscan::read(cta).timing(false, 16) == Scan::overscan);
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
    // The surface and rectangle arrays of a swap record end at the update mask.
    static_assert(0x9c + 4 * (layer + 1) == 0xac && 0x10c + 16 * (layer + 1) == 0x14c);
    record[0x14c / 4] = mask;
    record[0xa8 / 4] = 37;
    record[0xdc / 4] = 1;
    record[0xe4 / 4] = 4;
    record[0xe8 / 4] = 2;
    record[0x13c / 4] = uint32_t(-2);
    record[0x140 / 4] = 7;
    record[0x144 / 4] = 4;
    record[0x148 / 4] = 2;
    const auto frame = Update::read(record);
    assert(frame.surface == 37 && frame.destination.x == -2);
    record[0x150 / 4] = mask;
    assert(!Update::read(record).surface);

    // The white outline of the arrow at 90 of 255, and pixels that stay as they are.
    static_assert(premultiply(0x5af1f1f1) == 0x5a555555 && premultiply(0x00ffffff) == 0);
    static_assert(premultiply(0xff3377aa) == 0xff3377aa && premultiply(0x80000000) == 0x80000000);

    uint32_t raw[12] = {99, 0, 0, 0x80665544, 0xff446688, 0, 99, 0, 4, 5, 0xff000006, 0};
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
    cache.upload(pixels, 0);
    assert(!pixels[0] && !pixels[1] && pixels[2] == 0x80332b22 && pixels[16+3] == 0xff000006);
    raw[3] = 0xff000007; // same surface, new frame
    assert(cache.refresh(move, src) == Snapshot::bitmap);
    cache.upload(pixels, 0);
    assert(pixels[2] == 0xff000007);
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
        cache.upload(pixels, 0);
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
        if (first) cache.upload(pixels, 0);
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
    client.complete(1);
    assert(client.ready(1, 1) && !client.ready(0x100000001ULL, poll));
    assert(!client.ready(1, 0x100000001ULL));
    assert(!client.claim(1));
    assert(client.begin() == 2 && !client.claim(1) && client.claim(2)); // cancel
    assert(!client.ready(2, poll) && client.ready(1, poll));
    assert(client.begin() == 3 && client.claim(3));
    client.complete(3);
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
    wrap.complete(UINT32_MAX);
    assert(!wrap.accepted && !wrap.history);
    // A cursor swap overtakes the desktop swap that is still being presented.
    SwapReceipts overlap{};
    assert(overlap.begin() == 1 && overlap.claim(1) && overlap.begin() == 2);
    assert(!overlap.ready(1, poll) && !overlap.ready(2, poll));
    assert(overlap.claim(2));
    overlap.complete(2);
    assert(overlap.ready(2, poll) && !overlap.ready(1, poll));
    overlap.complete(1);
    assert(overlap.ready(1, poll) && overlap.ready(2, poll) && overlap.accepted == 2);
}

static void awaited_swaps() {
    pectin::display::AwaitedSwaps swaps{};
    uint32_t swapped = 1;
    assert(!swaps.open(0) && !swaps.defer(7) && !swaps.close(1, swapped));
    // Two parts of one update: the swap shows the second.
    const auto first = swaps.open(7), second = swaps.open(7);
    assert(first && second && first != second && swaps.defer(7) && !swaps.defer(6));
    // The next update is recorded before the first one is drawn.
    const auto next = swaps.open(6);
    assert(!swaps.waiting(first) && swaps.waiting(second) && !swaps.waiting(next) && !swaps.waiting(0));
    assert(swaps.close(first, swapped) && !swapped && !swaps.close(first, swapped));
    assert(swaps.close(second, swapped) && swapped);
    assert(!swaps.defer(7) && !swaps.waiting(second));   // drawn: an ordinary swap again
    assert(swaps.defer(6) && swaps.defer(6));
    assert(swaps.close(next, swapped) && swapped && !swaps.count);
    uint32_t tickets[swaps.limit];
    for (auto &ticket : tickets) assert((ticket = swaps.open(5)));
    assert(!swaps.open(5) && swaps.defer(5));
    for (auto ticket : tickets) assert(swaps.close(ticket, swapped) && !!swapped == (ticket == tickets[swaps.limit - 1]));
    swaps.issued = UINT32_MAX;
    assert(swaps.open(5) == 1);

    // Each display's swap is remembered, and carried out for that display only.
    pectin::display::AwaitedSwaps two{};
    const auto one = two.open(3), other = two.open(4), mirrored = two.open(5);
    assert(!two.displays(3) && two.defer(3) && two.defer(4, 1) && two.defer(5) && two.defer(5, 1));
    assert(two.displays(3) == 1 && two.displays(4) == 2 && two.displays(5) == 3 && !two.displays(9));
    const auto newer = two.open(3);
    assert(two.displays(3) == 1 && !two.waiting(newer));   // the oldest picture is drawn first
    assert(two.close(one, swapped) && swapped == 1 && !two.displays(3));
    assert(two.close(other, swapped) && swapped == 2);
    assert(two.close(mirrored, swapped) && swapped == 3);
    assert(two.close(newer, swapped) && !swapped);
}

static void surface_displays() {
    using pectin::display::SurfaceDisplays;
    constexpr auto unknown = SurfaceDisplays::unknown;
    SurfaceDisplays known{};
    known.swapped(0, 0);
    assert(known.find(0) == unknown && known.find(7) == unknown);
    // Certain after a few swaps to one display.
    for (uint32_t i = 1; i <= 5; ++i) {
        known.swapped(7, 0);
        known.swapped(8, 1);
        assert(known.find(7) == (i < known.certain ? unknown : 0) && known.find(8) == (i < known.certain ? unknown : 1));
    }
    // It moves to the other display.
    known.swapped(7, 1);
    assert(known.find(7) == unknown);
    known.swapped(7, 1);
    known.swapped(7, 1);
    assert(known.find(7) == 1 && known.find(8) == 1);
    // Mirrored: on both displays in turn, never certain.
    for (uint32_t i = 0; i < 20; ++i) {
        known.swapped(9, i % 2);
        assert(known.find(9) == unknown);
    }
    // More surfaces than room: the ones in use stay.
    for (uint32_t i = 0; i < 100; ++i) {
        known.swapped(100 + i, 0);
        known.swapped(7, 1);
        assert(known.find(7) == 1);
    }
    assert(known.find(8) == unknown);
    // The clock wraps around.
    const uint32_t shift = UINT32_MAX - 1 - known.clock;
    for (auto &s : known.surfaces) s.use += shift;
    known.clock += shift;
    for (uint32_t i = 0; i < 40; ++i) {
        known.swapped(300 + i, 0);
        known.swapped(7, 1);
        assert(known.find(7) == 1);
    }
}


static void display_tints() {
    using namespace pectin::display::tint;
    const auto shade = [](int64_t blue) { auto m = Matrix::identity(); m.m[8] = blue; return m; };
    constexpr uint32_t any[2] = {~0u, ~0u};
    const auto on = [](uint32_t) { return true; };
    const auto idle = [](uint32_t) { return false; };
    bool soon;
    {
        Displays d;
        assert(!d.set(0, Matrix::identity(), 0) && d.next(any, 1000000, soon, on, idle) == Displays::none && !soon);
        d.show(0, 7, 0, 0);
        assert(d.set(0, shade(10), 1000) && !d.set(0, shade(10), 2000));
        // macOS gets a moment to draw by itself. Its picture then has the new matrix, and nothing is left to do.
        assert(d.next(any, 1000 + Displays::patience_us - 1, soon, on, idle) == Displays::none && soon);
        assert(d.next(any, 1000 + Displays::patience_us, soon, on, idle) == 0);
        d.show(0, 8, d.display[0].id, 5000);
        assert(d.next(any, 1000000, soon, on, idle) == Displays::none && !soon);

        // A slow driver gets only the newest matrix. If that one changed while it was drawing, it has to draw again.
        for (int64_t step = 20; step < 30; ++step) assert(d.set(0, shade(step), 1000000));
        assert(d.next(any, 2000000, soon, on, idle) == 0);
        const uint32_t drawn = d.display[0].id;
        assert(d.set(0, shade(30), 2000000));
        d.show(0, 8, drawn, 2000100);
        assert(d.next(any, 2100000, soon, on, idle) == 0);
        d.show(0, 8, d.display[0].id, 2100100);
        assert(d.next(any, 3000000, soon, on, idle) == Displays::none);

        // Off: exactly the identity again, which every picture without a conversion has.
        assert(d.set(0, Matrix::identity(), 3000000) && d.display[0].id == 0);
        assert(d.next(any, 4000000, soon, on, idle) == 0);
        // It could not be drawn. That holds for this time only: macOS draws the next matrix itself and Night Shift is
        // turned off again.
        const uint32_t gave_up[2] = {d.display[0].change, ~0u};
        assert(d.next(gave_up, 4000000, soon, on, idle) == Displays::none && !soon);
        d.set(0, shade(2), 4000000);
        d.show(0, 8, d.display[0].id, 4000000);
        d.set(0, Matrix::identity(), 4000000);
        assert(d.next(gave_up, 4100000, soon, on, idle) == 0);
        d.show(0, 8, 0, 4000000);
        assert(!d.stale(0));

        // Nothing is on the screen after a mode change, or once the surface has a newer picture.
        d.set(0, shade(1), 5000000);
        d.show(0, 0, 0, 5000000);
        assert(!d.stale(0));
        d.show(0, 9, 0, 5000000);
        assert(d.stale(0));
        d.drawn(9);
        assert(!d.stale(0));
    }
    {   // Two displays: the same matrix has one number, another one its own.
        Displays d;
        d.show(0, 1, 0, 0);
        d.show(1, 2, 0, 0);
        d.set(0, shade(5), 0);
        d.set(1, shade(5), 0);
        assert(d.display[0].id && d.display[0].id == d.display[1].id);
        d.set(1, shade(6), 0);
        assert(d.display[0].id != d.display[1].id);
        assert(d.next(any, 100000, soon, on, [](uint32_t i) { return i == 0; }) == 1 && soon);
        assert(d.next(any, 100000, soon, [](uint32_t i) { return i == 1; }, idle) == 1 && !soon);
        d.show(1, 2, d.display[1].id, 100000);
        assert(d.next(any, 100000, soon, on, idle) == 0);
        // One that is off waits for the event that turns it on, without a timer.
        assert(d.next(any, 100000, soon, [](uint32_t) { return false; }, idle) == Displays::none && !soon);
    }
    {   // Night Shift and a color filter share the picture. Each one can change or end without the other.
        Displays d;
        d.show(0, 4, 0, 0);
        assert(d.give(0, Displays::filter, shade(Matrix::one / 2), 70, 0) && d.stale(0));
        assert(d.give(0, Displays::night_shift, shade(Matrix::one / 4), 70, 0));
        assert(d.display[0].colors == shade(Matrix::one / 8) && d.display[1].colors == Matrix::identity());
        assert(!d.give(0, Displays::filter, shade(Matrix::one / 2), 70, 0));
        assert(d.give(0, Displays::filter, Matrix::identity(), 70, 0) && d.display[0].colors == shade(Matrix::one / 4));
        assert(d.give(0, Displays::night_shift, Matrix::identity(), 70, 0) && !d.display[0].id && !d.stale(0));

        // The colors go with their client, but not with another one.
        d.give(0, Displays::filter, shade(1), 70, 0);
        d.give(0, Displays::night_shift, shade(2), 70, 0);
        d.give(1, Displays::filter, shade(3), 71, 0);
        assert(!d.leave(0, 71, 0) && !d.leave(0, 0, 0) && d.display[0].id);
        assert(d.leave(0, 70, 0) && !d.display[0].id && d.display[1].id && !d.leave(0, 70, 0));
        assert(d.give(0, Displays::filter, shade(5), 72, 0) && d.display[0].colors == shade(5));
    }
    {   // Contrast and inversion are part of the same colors, next to a matrix, and go with the client as well.
        Displays d;
        d.show(0, 5, 0, 0);
        assert(!d.give(0, Displays::contrast, 0u, 70, 0) && !d.give(0, Displays::inversion, 0u, 70, 0) && !d.stale(0));
        assert(d.give(0, Displays::inversion, 1u, 70, 0) && d.stale(0) && d.display[0].id);
        assert(d.give(0, Displays::contrast, 9u, 70, 0) && d.give(0, Displays::filter, shade(4), 70, 0));
        assert(d.display[0].colors == Colors(shade(4), 9, true) && !(d.display[0].colors == Colors(shade(4), 9)));
        assert(d.display[0].colors.tone() == (9u | 1u << 31));
        assert(d.give(0, Displays::inversion, 0u, 70, 0) && d.give(0, Displays::filter, Matrix::identity(), 70, 0));
        assert(d.display[0].id && d.display[0].colors == Colors(Matrix::identity(), 9));
        assert(d.leave(0, 70, 0) && !d.display[0].id && d.display[0].colors == Colors{});
    }
    {   // The waiting thread: woken by a change, kept off by a picture of macOS, sent home by a closed client.
        Displays d;
        d.show(0, 3, 0, 0);
        uint64_t now = 1000;
        unsigned sleeps = 0;
        bool owner = true, drawing = false;
        uint32_t which = 0;
        const auto clock = [&] { return now; };
        const auto owned = [&] { return owner; };
        const auto busy = [&](uint32_t) { return drawing; };
        bool film_refused = false;
        const auto refused = [&] { return film_refused; };
        assert(wait(d, any, which, owned, refused, on, busy, clock, [&](bool timer) {
            now += 4000;
            if (!sleeps++) { assert(!timer); d.set(0, shade(1), now); drawing = true; }
            else assert(timer);
            if (sleeps == 6) drawing = false;
            return true;
        }) == Wait::found && which == 0 && sleeps == 6);
        d.show(0, 3, d.display[0].id, now);
        assert(wait(d, any, which, owned, refused, on, busy, clock, [&](bool timer) { assert(!timer); owner = false; return true; }) == Wait::closed);
        owner = true;
        assert(wait(d, any, which, owned, refused, on, busy, clock, [](bool) { return false; }) == Wait::interrupted);
        // A film that the display refused wakes it too, also without any new color.
        assert(wait(d, any, which, owned, refused, on, busy, clock, [&](bool) { return film_refused = true; }) == Wait::found);
        assert(which == pectin::display::tint::film);
    }
    // The back buffer is free only without a picture in it.
    assert(free(0, 0));
    for (uint32_t state : {1u, 2u, 3u}) assert(!free(state, 0) && !free(state, 999999) && free(state, 1000000));
    {   // A swap that comes while the old picture is drawn again is carried out afterwards, the last one only.
        Again again;
        again.begin(true);
        assert(again.drawing && again.waits(1, 0) && again.waits(1, 500000) && !again.waits(1, 1000000) && !again.waits(0, 0));
        again.swap(4, 3);
        again.swap(5, 3);
        assert(again.end() == 5 && !again.drawing && again.end() == 0);
        again.begin(true);
        again.swap(5, 3);
        again.swap(3, 3);
        assert(again.end() == 0);
        again.begin(false);
        assert(!again.drawing && !again.waits(1, 0) && again.end() == 0);
    }
    puts("PASS color matrices of two displays and pictures drawn again for them");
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

// During a fade the desktop is drawn again and again, and gives way whenever macOS draws.
static void redraw_gives_way() {
    using pectin::display::DirectDraw;
    pectin::display::ConversionHistory history{};
    assert(history.acquire());
    history.finish(true, DirectDraw::drawn);
    for (unsigned i = 0; i < 200; ++i) {
        assert(!history.acquire());
        history.finish(i % 7 != 0, DirectDraw::untouched);
    }
    assert(!history.acquire() && !history.snapshot().failures);   // macOS goes on where it was
    history.finish(true, DirectDraw::failed);                     // the GPU got a job
    assert(history.acquire() && history.snapshot().failures == 1);
    history.finish(false, DirectDraw::drawn);                     // drawn, but the buffer was taken back
    assert(history.acquire() && history.snapshot().failures == 2);
    puts("PASS a redraw that gives way to macOS leaves the buffers' history alone");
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

// A stand-in for XNU's console: what it believes about the screen.
static void text_console() {
    using pectin::display::TextConsole;
    struct Screen { unsigned columns; };
    struct { unsigned columns = 240, cleared = 0; bool acquired = true, enabled = true; } kernel;
    unsigned video = kernel.columns, requests = 0;
    const auto request = [&](Screen *screen, uint32_t operation) {
        ++requests;
        if (screen) video = screen->columns;
        if (operation == TextConsole::ReleaseScreen) kernel.acquired = kernel.enabled = false;
        if (operation == TextConsole::AcquireScreen && !kernel.acquired) {
            kernel.acquired = kernel.enabled = true;
            kernel.columns = video;
            ++kernel.cleared;
        }
    };
    TextConsole console;
    console.stop(request);              // a graphical boot
    assert(!requests && kernel.enabled);
    Screen wide{320}, tall{135};
    console.move(&wide, request);
    assert(kernel.enabled && kernel.columns == 320 && kernel.cleared == 1);
    console.move(&tall, request);       // a second framebuffer before the desktop
    assert(kernel.enabled && kernel.columns == 135 && kernel.cleared == 2);
    console.stop(request);
    assert(!kernel.enabled);
    const auto before = requests;
    console.stop(request);              // every later swap
    assert(requests == before);
}

// One display list as the hardware walks it: the words between the planes must chain up to the end.
struct Lists {
    static constexpr unsigned words = 48;
    uint32_t memory[3][words]{};
    unsigned live = 0, armed = 0;
    pectin::display::film::Layers layers{};
    pectin::display::film::Picture picture{};
    pectin::display::film::Windows windows{};
    uint32_t surface[3]{};      // whose picture each window holds
    pectin::display::cursor::Snapshot pointer{};
    bool stopped = false;       // the output is off: the list on the screen says nothing
    bool blanked = false, later = false;
    unsigned taken = 0, given = 0;
    uint32_t base[8]{0x6000c007u, 0, 0x4000fff0u, 1079u << 16 | 1919, 0, 0x801, 0xabc00000, 7680};

    void commit() {
        using namespace pectin::display;
        unsigned slot = 0;
        while (slot == live || slot == armed) ++slot;
        auto *list = memory[slot];
        windows.lists[slot] = layers.show == film::Layers::Show::film ? windows.current : film::Windows::none;
        if (blanked) list[0] = hvs::end;
        else {
            unsigned below = 0;
            if (layers.show == film::Layers::Show::film) {
                const film::Plane plane(base, picture, later, 0, 0x6c0);
                below = plane.size;
                for (unsigned i = 0; i < below; ++i) list[i] = plane.words[i];
            } else if (layers.show == film::Layers::Show::desktop) {
                const hvs::Desktop plane(base, {}, 1920, 1080, 0, 0x6c0);
                below = plane.size;
                for (unsigned i = 0; i < below; ++i) list[i] = plane.words[i];
            }
            const cursor::Plane above(pointer, 1920, 1080, 0x1300000000ull, base[0], 0, 0x6c0);
            assert(below + above.size + 1 <= words);
            for (unsigned i = 0; i < above.size; ++i) list[below + i] = above.words[i];
            list[below + above.size] = hvs::end;
        }
        armed = slot;
    }
    // The window that a list in memory really reads, whatever the driver believes.
    unsigned reads(unsigned slot) const {
        const auto *list = memory[slot];
        const unsigned format = list[0] & 31;
        if (list[0] >> 31 || !list[0] || (format != 9 && format != 24)) return 3;
        const unsigned first = list[0] & pectin::display::hvs::unity ? 5 : 6;
        const uint64_t at = uint64_t(list[first] & 255) << 32 | list[first + 1];
        return unsigned((at - pectin::display::iommu::base) / pectin::display::iommu::window_bytes);
    }
    void give_back() {
        bool done[3];
        for (unsigned i = 0; i < 3; ++i) done[i] = windows.held[i] && !windows.needed(i, stopped ? ~0u : live, armed);
        for (unsigned i = 0; i < 3; ++i) if (done[i]) {
            assert((stopped || reads(live) != i) && reads(armed) != i);
            windows.held[i] = false;
            ++given;
        }
    }
    void vblank() { live = armed; give_back(); }
    // What the monitor shows: 0 nothing, 1 the desktop, 2 the film. The pointer adds 10.
    int screen() const {
        const auto *list = memory[live];
        int seen = 0;
        for (unsigned at = 0; !(list[at] >> 31); at += list[at] >> 24 & 63) {
            assert(at < words && (list[at] >> 24 & 63));
            const unsigned format = list[at] & 31;
            if (format == 9 || format == 24) { assert(!at); seen += 2; }
            else seen += at ? 10 : 1;
        }
        return seen;
    }
    // A new picture gets a window that neither list reads.
    void film(uint32_t id) {
        using namespace pectin::display;
        give_back();
        if (windows.current == film::Windows::none || surface[windows.current] != id) {
            const unsigned window = windows.free();
            assert(window < 3 && reads(live) != window && reads(armed) != window);
            windows.held[window] = true;
            surface[window] = id;
            windows.current = window;
            picture.planes[0] = iommu::address(window) + 512;
            picture.planes[1] = iommu::address(window) + 4147712;
            ++taken;
        }
        layers.picture(id);
        commit();
    }
    void end() { windows.current = pectin::display::film::Windows::none; commit(); }
    // The driver's order in a swap.
    void swap(uint32_t updates, uint32_t disabled, uint32_t a, uint32_t b, uint32_t c, const char *kinds) {
        using L = pectin::display::film::Layers;
        const uint32_t ids[4] = {a, b, c, 0};
        L::Kind now[3]{};
        for (int i = 0; i < 3; ++i) now[i] = kinds[i] == 'f' ? L::Kind::film : kinds[i] == 'd' ? L::Kind::desktop : L::Kind::empty;
        const bool alone = layers.swapped(updates, disabled, ids, now);
        if (!alone && layers.desktop()) end();
        const int layer = layers.find(L::Kind::film);
        if (alone && updates >> layer & 1) film(ids[layer]);
    }
    void flip() { if (layers.flipped()) end(); else commit(); } // the GPU has drawn the desktop
};

// macOS, PectinMetal and the driver together. macOS offers a picture to the display if the setting is on, else the GPU
// draws it. PectinMetal hears of a refused picture two pictures later.
struct Cinema {
    struct Film { PectinFilm kind; bool scaled = false; };
    enum Shown { gpu, display, stuck };
    PectinFilms films{};
    uint64_t now = 5000000000u;
    unsigned late = 0;
    PectinFilm told{};
    bool hdr[2]{};              // the first display and the second

    static bool shows(const Film &f) {
        namespace film = pectin::display::film;
        const int w = int(f.kind.width), h = int(f.kind.height), out_w = f.scaled ? w / 3 : 3840, out_h = f.scaled ? h / 3 : 2160;
        const auto format = film::format(f.kind.code);
        const film::Picture p{f.kind.width, f.kind.height, format.ten_bits, format.full_range, true, {0, 0, w, h}, {0, 0, out_w, out_h}, {}, {}};
        return format.shown && f.kind.colors && p.fits(3840, 2160);
    }
    void time() {
        now += 16666667;
        if (late && !--late) pectin_film_refused(&films, told, now);
    }
    // One picture in full screen on the first display, or in a window.
    Shown full(const Film &f) {
        time();
        if (!films.on) return pectin_film_drawn(&films, f.kind, hdr[0] || hdr[1], now), gpu;
        if (shows(f) && !hdr[0]) return display;
        if (!late) late = 2, told = f.kind;
        return stuck;
    }
    void window(const Film &f) { pectin_film_drawn(&films, f.kind, hdr[0] || hdr[1], now); }
    // Counts how each of `n` pictures is shown.
    struct Count { unsigned way[3]; Shown last; };
    Count play(const Film &f, unsigned n, const Film *beside = nullptr) {
        Count c{};
        for (unsigned i = 0; i < n; ++i) {
            ++c.way[c.last = full(f)];
            if (beside) window(*beside);
        }
        return c;
    }
};

static void each_film() {
    using C = Cinema;
    const C::Film uhd{{0x78343230u, 3840, 2160, true}}, hd{{0x34323076u, 1920, 1080, true}};
    const C::Film phone{{0x78343230u, 3840, 2160, false}}, studio{{0x78343232u, 1920, 1080, true}}, small{{0x34323076u, 1280, 720, true}, true};
    // PectinMetal and the driver agree on every film, except where only the driver knows the size on the screen.
    for (uint32_t code : {0x78343230u, 0x34323076u, 0x34323066u, 0x78343232u, 0x32767579u, 0x34343466u})
        for (auto [w, h] : {std::pair{3840u, 2160u}, {3840u, 2176u}, {3840u, 2178u}, {4096u, 2160u}, {1921u, 1080u}, {1920u, 1080u}, {720u, 576u}})
            for (bool colors : {false, true}) {
                const PectinFilm f{code, w, h, colors};
                namespace film = pectin::display::film;
                const film::Picture p{w, h, false, false, true, {0, 0, int(w), int(h)}, {0, 0, int(w), int(h)}, {}, {}};
                assert(pectin_film_fits(f) == (film::format(code).shown && colors && p.fits(4096, 2304)));
            }
    for (const char *name : {"x420", "420v", "420f", "x422", "422v", "444f", "2vuy", "2VUY", "yuvs", "YUVF", "v210", "v216", "BGRA", "RGhA", "w30r", "w40a", "l10r", "L008"}) {
        const uint32_t code = uint32_t(name[0]) << 24 | uint32_t(name[1]) << 16 | uint32_t(name[2]) << 8 | uint32_t(name[3]);
        assert(pectin_film_code(code) == pectin::display::film::format(code).film);
    }
    { C c; auto n = c.play(uhd, 600); assert(n.way[C::gpu] == 1 && n.way[C::display] == 599); }     // one picture later
    for (const auto &bad : {phone, studio}) { C c; assert(c.play(bad, 600).way[C::gpu] == 600); }     // never offered
    // A change in full screen: the display refuses, and the GPU goes on. Back again a second later.
    for (const auto &bad : {phone, studio, small}) {
        C c;
        c.play(uhd, 60);
        auto n = c.play(bad, 600);
        assert(n.way[C::stuck] == 2 && n.way[C::gpu] == 598);
        n = c.play(uhd, 600);
        assert(!n.way[C::stuck] && n.way[C::gpu] == 60 && n.last == C::display);
    }
    {   // A film that only the driver refuses is not offered again, also not after a break or another one beside it.
        C c;
        assert(c.play(small, 600).way[C::stuck] == 2);
        c.now += 60000000000u;
        assert(!c.play(small, 600).way[C::stuck] && !c.play(small, 600, &hd).way[C::stuck]);
    }
    {   // Two films at once: the one beside it needs the GPU, or not.
        C c;
        c.play(uhd, 60);
        auto n = c.play(uhd, 600, &phone);
        assert(n.way[C::display] == 1 && n.way[C::gpu] == 599 && c.play(uhd, 120).last == C::display);
        assert(c.play(uhd, 600, &hd).way[C::display] == 600);
    }
    for (bool second : {false, true}) {     // HDR on either of two displays, switched on while the film plays or before
        C c;
        c.hdr[second] = true;
        assert(c.play(uhd, 600).way[C::gpu] == 600);
        c.hdr[second] = false;
        assert(c.play(uhd, 600).last == C::display);
        c.hdr[second] = true;
        const auto n = c.play(uhd, 600);
        assert(second ? n.way[C::display] == 600 : n.way[C::stuck] == 2 && n.last == C::gpu);
        c.hdr[second] = false;
        assert(c.play(uhd, 600).last == C::display);
    }
    {   // The film ends. The next one needs no picture from the GPU, however long that takes.
        C c;
        c.play(uhd, 60);
        c.now += 600000000000u;
        assert(c.play(hd, 600).way[C::display] == 600);
    }
    puts("PASS only films that the display can show leave the GPU, with other films, displays and HDR beside them");
}

static void film_layer() {
    using namespace pectin::display;
    using L = film::Layers;
    static_assert(film::format(0x78343230u).ten_bits && film::format(0x34323076u).shown && film::format(0x34323066u).full_range);
    static_assert(!film::format(0x42475241u).film && !film::format(0x77333072u).film && !film::format(0x77343061u).film && !film::format(0).film);
    static_assert(film::format(0x78343232u).film && !film::format(0x78343232u).shown && film::format(0x32767579u).film);

    // The numbers that macOS 27.2.1 writes for a video picture with these tags.
    struct Tags { const char *name; uint8_t matrix, primaries, curve; bool shown, bt709; };
    for (const Tags &t : {Tags{"BT.709", 1, 1, 1, true, true}, {"sRGB curve", 1, 1, 13, true, true}, {"gamma", 1, 1, 2, true, true}, {"none", 0, 0, 0, true, false},
                          {"BT.601", 6, 1, 1, true, false}, {"SMPTE C", 6, 6, 1, false, false}, {"EBU", 6, 5, 1, false, false}, {"SMPTE 240M", 7, 1, 7, false, false},
                          {"P3", 1, 12, 1, false, false}, {"BT.2020", 9, 9, 1, false, false}, {"HDR10", 9, 9, 16, false, false}, {"HLG", 9, 9, 18, false, false},
                          {"PQ alone", 1, 1, 16, false, false}, {"HLG alone", 0, 0, 18, false, false}}) {
        uint8_t block[film::Colors::block]{};
        block[0x3a] = t.matrix, block[0x3b] = t.primaries, block[0x3c] = t.curve;
        const auto colors = film::Colors::read(block);
        if (colors.shown() != t.shown || (t.shown && colors.bt709() != t.bt709)) { std::printf("%s\n", t.name); assert(false); }
    }

    // White, black and the three colors through each chip's own number format.
    for (bool bt709 : {false, true}) for (bool full : {false, true}) for (bool later : {false, true}) {
        const auto &c = film::conversions[later][bt709][full];
        const unsigned set = (full ? 3 : 0) + bt709;
        const auto at = [&](uint32_t offset) {
            for (unsigned i = 0; i < c.count; ++i) if (c.writes[i].offset == offset) return c.writes[i].value;
            assert(false); return 0u;
        };
        const auto convert = [&](double y, double cb, double cr, double (&rgb)[3]) {
            for (unsigned r = 0; r < 3; ++r) {
                if (later) {
                    const uint32_t base = 0x200 + set * 0x40;
                    const auto high = [&](uint32_t o) { return double(int16_t(at(o) >> 16)); };
                    const auto low = [&](uint32_t o) { return double(int16_t(at(o))); };
                    const auto offset = [&](uint32_t o) { return double(int32_t(at(o) >> 16 << 19) >> 19) / 16; };
                    rgb[r] = low(base + 16 * r) / 8192 * (y + offset(base)) + high(base + 16 * r + 4) / 8192 * (cb + offset(base + 16)) +
                             low(base + 16 * r + 4) / 8192 * (cr + offset(base + 32));
                } else {
                    const uint32_t row = 0xa008 + set * 0x3000 + r * 20;
                    const auto v = [&](unsigned i) { return double(int32_t(at(row + i * 4))) / 4194304; };
                    rgb[r] = v(0) * y + v(1) * cb + v(2) * cr + v(4) * 128;
                }
            }
        };
        const double kr = bt709 ? .2126 : .299, kb = bt709 ? .0722 : .114, kg = 1 - kr - kb, colors[][3] = {{1, 1, 1}, {0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {.5, .25, .75}};
        for (const auto &want : colors) {
            const double luma = kr * want[0] + kg * want[1] + kb * want[2];
            const double cb = (want[2] - luma) / (2 * (1 - kb)), cr = (want[0] - luma) / (2 * (1 - kr));
            double rgb[3];
            convert(full ? 255 * luma : 16 + 219 * luma, 128 + (full ? 255 : 224) * cb, 128 + (full ? 255 : 224) * cr, rgb);
            for (int i = 0; i < 3; ++i) assert(std::fabs(rgb[i] - 255 * want[i]) < 0.15);
        }
    }

    film::Picture hd{1920, 1080, true, false, true, {0, 0, 1920, 1080}, {0, 0, 1920, 1080}, {0x2340000200ull, 0x23403f4a00ull}, {3840, 3840}};
    assert(hd.fits(1920, 1080) && !hd.fits(1280, 720));
    for (auto [w, h] : {std::pair{4096u, 2160u}, {3840u, 2178u}, {1919u, 1080u}, {0u, 0u}}) {
        auto other = hd; other.width = w; other.height = h; other.source = {0, 0, int(w), int(h)};
        assert(!other.fits(1920, 1080));
    }
    for (bool later : {false, true}) {
        uint32_t base[8]{later ? 0x600cc007u : 0x6000c007u, 0, later ? 0xfff0u : 0x4000fff0u, 0, 0, 0x801, 0, 7680};
        const film::Plane p(base, hd, later, 0, 0x6c0);
        assert((p.words[0] & 31) == 24 && (p.words[0] & hvs::unity) && !(p.words[0] >> 13 & 3) && (p.words[0] >> 24 & 63) == p.size);
        assert(p.words[2] == (later ? 0x18fff0u : 0x4201fff0u) && p.words[3] == (1079u << 16 | 1919));
        assert((p.words[5] & 255) == 0x23 && (p.words[8] & 255) == 0x23 && p.words[6] == 0x40000200 && p.words[7] == 3840 && p.words[10] == 3840);
        assert(p.words[9] == 0x403f4a00 && (p.words[5] >> 10 & 31) != (p.words[8] >> 10 & 31));
        // Color is doubled both ways: half steps, from the left sample, between two rows.
        assert(p.words[12] == (1u << 30 | 32768u << 8 | 112) && p.words[13] == (1u << 30 | 32768u << 8 | 96));
        auto letterbox = hd; letterbox.source = {0, 140, 1920, 800}; letterbox.destination = {0, 140, 1920, 800};
        const film::Plane l(base, letterbox, later, 0, 0x6c0);
        assert(l.words[1] == 140u << 16 && l.words[6] == 0x40000200 + 140 * 3840 && l.words[9] == 0x403f4a00 + 70 * 3840);
        for (auto [w, h] : {std::pair{1920, 1080}, {1600, 900}, {1280, 720}, {960, 540}, {1921, 1081}, {2560, 1440}, {3840, 2160}}) {
            auto scaled = hd; scaled.destination = {0, 0, w, h};
            assert(scaled.fits(4096, 2160));
            const film::Plane s(base, scaled, later, 1, 0x6c0);
            assert(s.size <= film::Plane::limit - 1 && s.words[s.size - 1] == hvs::end && (s.words[0] >> 24 & 63) == s.size);
        }
    }

    {
        const auto same = film::on_output({0, 0, 1600, 900}, 1600, 900, 1600, 900), full = film::on_output({0, 0, 1600, 900}, 1600, 900, 1920, 1080);
        assert(!same.x && !same.y && same.width == 1600 && same.height == 900 && !full.x && !full.y && full.width == 1920 && full.height == 1080);
        const auto bars = film::on_output({0, 75, 1600, 750}, 1600, 900, 3840, 2160);
        assert(bars.y == 180 && bars.width == 3840 && bars.height == 1800);
        // The desktop's scaler moves 1.2 film pixels per pixel in both directions, color half of that.
        auto small = hd; small.destination = same;
        assert(small.fits(1600, 900));
        const film::Plane s(Lists{}.base, small, false, 0, 0x6c0);
        assert(!(s.words[0] & hvs::unity) && s.words[3] == (899u << 16 | 1599) && s.words[4] == (1079u << 16 | 1919));
        const unsigned color = s.words[13] >> 8 & 0x1fffff, luma = s.words[16] >> 8 & 0x1fffff;
        assert(color <= 39321 && color >= 39319 && luma <= 78643 && luma >= 78641); // the grid rounds down
    }
    const auto playing = [&](bool pointer) {
        Lists d;
        d.picture = hd;
        if (pointer) d.pointer = {nullptr, {100, 100, 32, 32}, 32, 32};
        d.swap(1, 0, 7, 0, 0, "d  "); d.commit(); d.vblank();
        assert(d.screen() == (pointer ? 11 : 1));
        for (uint32_t i = 0; i < 9; ++i) {
            d.swap(1, 0, 20 + i % 4, 0, 0, "f  ");
            if (i % 3) d.vblank();
            if (i == 4) d.commit();             // the pointer moves
        }
        d.vblank();
        assert(d.screen() == (pointer ? 12 : 2));
        assert(d.taken == 9 && d.taken - d.given == 1);
        return d;
    };
    for (bool pointer : {false, true}) {
        const int desktop = pointer ? 11 : 1, film = pointer ? 12 : 2;
        // The film ends, the player crashes, or the lock screen appears: macOS draws the desktop and swaps it in.
        for (int layer : {0, 1}) {
            auto d = playing(pointer);
            d.flip(); d.vblank(); assert(d.screen() == film);  // the GPU is one step ahead of the swap
            if (layer) d.swap(3, 1, 0, 8, 0, " d "); else d.swap(1, 0, 8, 0, 0, "d  ");
            d.vblank(); assert(d.screen() == desktop && d.windows.empty() && d.taken == d.given);
            d.flip(); d.vblank(); assert(d.screen() == desktop);
            d.swap(3, 2, 21, 0, 0, "f  "); d.vblank(); assert(d.screen() == film); // and the next film
        }
        // Film and desktop at once. This version shows the desktop.
        { auto d = playing(pointer); d.swap(3, 0, 21, 8, 0, "fd "); d.vblank(); assert(d.screen() == desktop); }
        // The film's layer is switched off without a new desktop.
        { auto d = playing(pointer); d.swap(1, 1, 0, 0, 0, "   "); d.vblank(); assert(d.screen() == desktop); }
        // Nobody takes the film away, but the GPU draws desktops.
        { auto d = playing(pointer); d.flip(); d.flip(); d.vblank(); assert(d.screen() == desktop); }
        // The GPU draws now and then while the film goes on.
        { auto d = playing(pointer); for (uint32_t i = 0; i < 8; ++i) { d.flip(); d.swap(1, 0, 30 + i, 0, 0, "f  "); d.vblank(); assert(d.screen() == film); } }
        // A paused film: the same surface again costs no copy, a moving pointer neither.
        { auto d = playing(pointer); const unsigned before = d.taken;
          for (int i = 0; i < 5; ++i) { d.swap(1, 0, d.layers.surface, 0, 0, "f  "); d.commit(); d.vblank(); }
          assert(d.screen() == film && before == d.taken); }
        // Sleep: nothing is shown, and the desktop comes back after it. The same if the film goes on instead.
        for (bool goes_on : {false, true}) {
            auto d = playing(pointer);
            d.blanked = true; d.commit(); d.vblank(); assert(d.screen() == 0);
            d.swap(1, 0, 41, 0, 0, "f  "); d.vblank(); assert(d.screen() == 0);
            if (!goes_on) d.swap(1, 0, 9, 0, 0, "d  ");
            d.blanked = false; d.commit(); d.vblank(); assert(d.screen() == (goes_on ? film : desktop));
        }
        // Unplugged and plugged in again with another mode, or WindowServer is gone.
        { auto d = playing(pointer); assert(d.layers.forget() && !d.layers.forget()); d.end(); d.vblank(); assert(d.screen() == desktop);
          assert(d.layers.find(L::Kind::film) < 0); d.swap(1, 0, 21, 0, 0, "f  "); d.vblank(); assert(d.screen() == film); }
    }
    // The output stops while its last list shows a film. The one that comes next still counts.
    {
        auto d = playing(false);
        d.swap(1, 0, 50, 0, 0, "f  ");
        d.stopped = true; d.give_back(); assert(d.reads(d.armed) == d.windows.current && !d.windows.empty());
        d.swap(1, 0, 8, 0, 0, "d  "); d.give_back(); assert(d.windows.empty());
        d.stopped = false; d.vblank(); assert(d.screen() == 1);
    }
    // A film in 4K: pixel by pixel, and on smaller outputs down to one half.
    for (bool later : {false, true}) for (auto [w, h] : {std::pair{3840, 2160}, {2560, 1440}, {1920, 1080}}) {
        film::Picture uhd{3840, 2160, true, false, true, {0, 0, 3840, 2160}, {0, 0, w, h}, {iommu::address(2) + 512, iommu::address(2) + 16589312}, {7680, 7680}};
        assert(uhd.fits(uint32_t(w), uint32_t(h)));
        const film::Plane p(Lists{}.base, uhd, later, 1, 0x6c0);
        const bool whole = w == 3840;
        const unsigned at = whole ? 5 : 6;
        assert(bool(p.words[0] & hvs::unity) == whole && p.words[at - 2] == (2159u << 16 | 3839) && p.size < film::Plane::limit);
        assert((p.words[at] & 255) == 0xa && p.words[at + 1] == 0x04000200 && p.words[at + 4] == 0x04fd2200 && p.words[at + 2] == 7680);
    }
    // One that cannot be shown right away: only the background, and nothing is held.
    {
        Lists d; d.commit(); d.vblank(); d.layers.refuse(); d.commit(); d.vblank();
        assert(d.screen() == 0 && d.windows.empty());
    }
    // With the ways for one and for two displays. One connected monitor may use either.
    for (bool two : {false, true}) {
        L now;
        const uint32_t film_id[4] = {21}, desktop_id[4] = {8}, both[4] = {21, 8};
        const L::Kind films[3] = {L::Kind::film}, desktops[3] = {L::Kind::desktop}, mixed[3] = {L::Kind::film, L::Kind::desktop};
        auto way = film::route(two, now.swapped(1, 0, film_id, films), 1, now);
        assert(!way.refused && !way.desktop && !way.copied);
        way = film::route(two, now.swapped(8, 0, film_id, films), 8, now); // the pointer alone
        assert(!way.refused && !way.desktop && !way.copied);
        way = film::route(two, now.swapped(1, 0, desktop_id, desktops), 1, now);
        assert(!way.refused && way.desktop && way.copied == two && way.layer == 0);
        way = film::route(two, now.swapped(3, 0, both, mixed), 3, now);
        assert(way.refused == two && (two || (way.desktop && way.layer == 1)));
        way = film::route(two, now.swapped(3, 3, both, mixed), 0, now);
        assert(!way.refused && !way.desktop && !way.copied);
    }
    // The film on a 4K output: twice the size, color four times.
    {
        auto big = hd; big.destination = {0, 0, 3840, 2160};
        const auto on = film::on_output({0, 0, 1600, 900}, 1600, 900, 3840, 2160);
        assert(on.width == 3840 && on.height == 2160 && big.fits(3840, 2160));
        const film::Plane plane(Lists{}.base, big, false, 0, 0x6c0);
        const unsigned color = plane.words[13] >> 8 & 0x1fffff, luma = plane.words[16] >> 8 & 0x1fffff;
        assert(color <= 16384 && color >= 16382 && luma <= 32768 && luma >= 32766);
    }
    // A film that cannot be shown: the background at first, the last picture after one that could.
    L layers;
    assert(layers.refuse() && layers.show == L::Show::plain && !layers.refuse() && layers.desktop());
    layers.picture(5);
    assert(!layers.refuse() && layers.show == L::Show::film && layers.surface == 5);
    puts("PASS a film takes the desktop's place, and every picture goes back once no list reads it");
}

int main() {
    film_layer();
    each_film();
    text_console();
    display_scaling();
    underscan();
    cursor_scaling();
    cursor_plane();
    flip_wait();
    redraw_gives_way();
    swap_timing();
    software_frame();
    observations();
    conversion_history();
    display_tints();
    receipts();
    awaited_swaps();
    surface_displays();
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

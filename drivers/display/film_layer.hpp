// SPDX-License-Identifier: MIT
#pragma once

#include "hvs_plane.hpp"
#include "opaque_plane.hpp"
#include "scanout.hpp"

// A full-screen film in a plane of its own, in place of the desktop. The display
// controller reads macOS's own picture, converts its colors and scales it. The GPU
// draws nothing and nobody copies anything.
namespace pectin::display::film {

constexpr uint32_t max_width = 3840, max_height = 2176;

constexpr uint32_t fourcc(const char (&s)[5]) noexcept {
    return uint32_t(uint8_t(s[0])) << 24 | uint32_t(uint8_t(s[1])) << 16 | uint32_t(uint8_t(s[2])) << 8 | uint8_t(s[3]);
}

struct Format {
    bool film, shown, ten_bits, full_range;
};

// Every YCbCr format counts as a film, so that none is mistaken for the desktop. Three can be shown.
constexpr Format format(uint32_t code) noexcept {
    if (code == fourcc("x420")) return {true, true, true, false};
    if (code == fourcc("420v")) return {true, true, false, false};
    if (code == fourcc("420f")) return {true, true, false, true};
    const uint32_t tail = code & 0xffffffu, all = code | 0x20202020u;
    constexpr uint32_t layouts[] = {fourcc(" 420") & 0xffffffu, fourcc(" 422") & 0xffffffu, fourcc(" 444") & 0xffffffu};
    constexpr uint32_t packed[] = {fourcc("2vuy"), fourcc("yuvs"), fourcc("yuvf"), fourcc("v210"), fourcc("v216")};
    for (uint32_t layout : layouts)
        if (tail == layout || code >> 8 == layout) return {true, false, false, false};
    for (uint32_t name : packed)
        if (all == (name | 0x20202020u)) return {true, false, false, false};
    return {};
}

// The matrix of a plane, from the luma weights of its standard. Calculated by the compiler: the kernel has no floating point.
struct Matrix {
    double luma, red_cr, green_cb, green_cr, blue_cb;
};
consteval Matrix matrix(bool bt709, bool full) noexcept {
    const double kr = bt709 ? 0.2126 : 0.299, kb = bt709 ? 0.0722 : 0.114, kg = 1 - kr - kb;
    const double y = full ? 1 : 255.0 / 219, c = full ? 1 : 255.0 / 224;
    return {y, 2 * (1 - kr) * c, -2 * kb * (1 - kb) / kg * c, -2 * kr * (1 - kr) / kg * c, 2 * (1 - kb) * c};
}
consteval uint32_t fixed(double value, double one) noexcept {
    const double scaled = value * one;
    return uint32_t(int32_t(scaled < 0 ? scaled - 0.5 : scaled + 0.5));
}

// The colors that a picture names. macOS keeps them as numbers in a block of 26B131's IOSurface, which has no names for
// them in the kernel. 0: not named.
struct Colors {
    static constexpr unsigned block = 0x84;
    uint8_t matrix, primaries, curve;

    static constexpr Colors read(const uint8_t (&b)[block]) noexcept { return {b[0x3a], b[0x3b], b[0x3c]}; }
    // The display converts the matrix of BT.709, 1, and of BT.601, 6, but no primaries and no curve of HDR: PQ is 16, HLG 18.
    constexpr bool shown() const noexcept { return (matrix <= 1 || matrix == 6) && primaries <= 1 && curve != 16 && curve != 18; }
    // A picture that names no matrix is BT.601, as it is for the GPU.
    constexpr bool bt709() const noexcept { return matrix == 1; }
};

struct Register {
    uint32_t offset, value;
};
// One of six conversions in the display controller: BT.601, BT.709 and BT.2020, first in video range, then in full range.
constexpr unsigned conversion(bool bt709, bool full) noexcept { return (full ? 3 : 0) + (bt709 ? 1 : 0); }

struct Conversion {
    Register writes[16];
    unsigned count = 0;

    consteval Conversion(bool later, bool bt709, bool full) noexcept : writes{} {
        const Matrix m = matrix(bt709, full);
        const double black = full ? 0 : 16;
        const auto put = [this](uint32_t offset, uint32_t value) { writes[count++] = {offset, value}; };
        if (later) { // D0: offsets before the matrix, in 12 bits. 13 bits after the point.
            const uint32_t at = 0x200u + conversion(bt709, full) * 0x40u;
            const auto pair = [](uint32_t high, uint32_t low) { return (high & 0xffffu) << 16 | (low & 0xffffu); };
            const uint32_t y = fixed(m.luma, 8192);
            const uint32_t minus_black = fixed(-black, 16) & 0x1fffu, minus_middle = fixed(-128, 16) & 0x1fffu;
            put(at, pair(minus_black, y));
            put(at + 4, pair(0, fixed(m.red_cr, 8192)));
            put(at + 8, 0xfff00000u);
            put(at + 12, 1);
            put(at + 16, pair(minus_middle, y));
            put(at + 20, pair(fixed(m.green_cb, 8192), fixed(m.green_cr, 8192)));
            put(at + 24, 0xfff00000u);
            put(at + 32, pair(minus_middle, y));
            put(at + 36, pair(fixed(m.blue_cb, 8192), 0));
            put(at + 40, 0xfff00000u);
        } else {     // C0: three rows of Y, Cb, Cr, unused, offset. 22 bits after the point.
            const uint32_t at = 0xa000u + conversion(bt709, full) * 0x3000u;
            const double rows[3][3] = {{m.luma, 0, m.red_cr}, {m.luma, m.green_cb, m.green_cr}, {m.luma, m.blue_cb, 0}};
            for (unsigned r = 0; r < 3; ++r) {
                for (unsigned c = 0; c < 3; ++c) put(at + 8 + r * 20 + c * 4, fixed(rows[r][c], 4194304));
                put(at + 8 + r * 20 + 12, 0);
                put(at + 8 + r * 20 + 16, fixed(-(rows[r][0] * black + (rows[r][1] + rows[r][2]) * 128) / 256, 8388608));
            }
            put(at, 1u << 15);
        }
    }
};
// By chip, standard and range.
inline constexpr Conversion conversions[2][2][2] = {
    {{{false, false, false}, {false, false, true}}, {{false, true, false}, {false, true, true}}},
    {{{true, false, false}, {true, false, true}}, {{true, true, false}, {true, true, true}}}};
static_assert(conversions[0][0][0].count == 16 && conversions[1][0][0].count == 10);

// From pixels of the desktop's mode to pixels of the output, which firmware modes do not scan out 1:1.
constexpr scanout::Rect on_output(scanout::Rect r, uint32_t mode_width, uint32_t mode_height, uint32_t width,
                                  uint32_t height) noexcept {
    if (!mode_width || !mode_height) return r;
    const auto edge = [](int32_t at, uint32_t from, uint32_t to) { return int32_t(int64_t(at) * to / from); };
    const int32_t x = edge(r.x, mode_width, width), y = edge(r.y, mode_height, height);
    return {x, y, edge(r.x + r.width, mode_width, width) - x, edge(r.y + r.height, mode_height, height) - y};
}

struct Picture {
    uint32_t width = 0, height = 0;
    bool ten_bits = false, full_range = false, bt709 = false;
    scanout::Rect source{}, destination{};
    uint64_t planes[2]{};       // brightness and color, as the display addresses them
    uint32_t pitches[2]{};

    // The hardware reads whole color samples and does not shrink below one half.
    bool fits(uint32_t output_width, uint32_t output_height) const noexcept {
        return width && height && width <= max_width && height <= max_height && !(width & 1) && !(height & 1) &&
               source.fits(width, height) && destination.fits(output_width, output_height) &&
               !((source.x | source.y | source.width | source.height) & 1) && source.width >= 16 && source.height >= 16 &&
               source.width <= 2 * destination.width && source.height <= 2 * destination.height &&
               destination.width <= 4 * source.width && destination.height <= 4 * source.height;
    }
};

// Color samples lie on the left luma sample, and between two rows.
constexpr hvs::Axis chroma(uint32_t input, uint32_t output, bool horizontal) noexcept {
    const hvs::PolyphaseGrid grid(static_cast<uint16_t>(input), static_cast<uint16_t>(output));
    if (2 * input > 3 * output) return hvs::Axis::desktop(input, output);
    return {input, output, hvs::Filter::Polyphase, grid.step_ticks,
            static_cast<uint32_t>(grid.first_boundary + (horizontal ? 16 : 0)) & 127u};
}

struct Plane {
    static constexpr unsigned limit = 29;
    uint32_t words[limit];
    unsigned size = 0;

    // `desktop`: the desktop's own command and alpha words. The film takes the desktop's place, so it uses that
    // plane's line buffers. Its two prefetch windows lie in the half of the desktop's share that no desktop uses.
    Plane(const uint32_t (&desktop)[8], const Picture &p, bool later, unsigned port,
          uint32_t filter_address) noexcept {
        const auto &from = p.source;
        const auto &to = p.destination;
        const auto x = hvs::Axis::desktop(uint32_t(from.width), uint32_t(to.width));
        const auto y = hvs::Axis::desktop(uint32_t(from.height), uint32_t(to.height));
        const auto cx = chroma(uint32_t(from.width) / 2, uint32_t(to.width), true);
        const auto cy = chroma(uint32_t(from.height) / 2, uint32_t(to.height), false);
        const bool unity = x.filter == hvs::Filter::Identity && y.filter == hvs::Filter::Identity;

        constexpr uint32_t order = 3u << 13, modes = 63u << 5;
        words[size++] = (desktop[0] & ~(order | modes | hvs::unity | opaque_plane::format_mask)) |
                        (unity ? hvs::unity : hvs::mode(x.filter, y.filter) << 8) |
                        hvs::mode(cx.filter, cy.filter) << 5 | (p.ten_bits ? 24u : 9u);
        words[size++] = uint32_t(to.y) << 16 | uint32_t(to.x);
        const unsigned set = conversion(p.bt709, p.full_range);
        words[size++] = desktop[2] | (later ? 1u << 19 | set << 20 : 1u << 25 | set << 16);
        if (!unity) words[size++] = (y.output - 1) << 16 | (x.output - 1);
        words[size++] = (y.input - 1) << 16 | (x.input - 1);
        words[size++] = hvs::context;

        const uint32_t bytes = p.ten_bits ? 2 : 1;
        for (unsigned i = 0; i < 2; ++i) {
            const uint64_t at = p.planes[i] + uint64_t(from.y >> i) * p.pitches[i] + uint32_t(from.x) * bytes;
            words[size++] = ((port * 256u + 128u + i * 64u) << 16) | ((3u + 2 * port + i) << 10) | uint32_t(at >> 32 & 255);
            words[size++] = uint32_t(at);
            words[size++] = p.pitches[i];
        }
        words[size++] = port * hvs::port_lines;
        scale(cx, cy);
        if (!unity) scale(x, y);
        for (unsigned i = 0; i < 4; ++i) words[size++] = filter_address;
        words[size++] = hvs::end;
        words[0] = hvs::chain(words[0], size);
    }

private:
    void scale(hvs::Axis h, hvs::Axis v) noexcept {
        using hvs::Filter;
        if (h.filter == Filter::Polyphase) words[size++] = 1u << 30 | h.increment << 8 | h.phase;
        if (v.filter == Filter::Polyphase) {
            words[size++] = 1u << 30 | v.increment << 8 | v.phase;
            words[size++] = hvs::context;
        }
        if (h.filter == Filter::Trapezoid) {
            words[size++] = h.increment << 8;
            words[size++] = inverse_grid::below(h.increment);
        }
        if (v.filter == Filter::Trapezoid) {
            words[size++] = v.increment << 8;
            words[size++] = inverse_grid::below(v.increment);
            words[size++] = hvs::context;
        }
    }
};
// The larger of both channels: color needs half the width in two components and four rows.
static_assert(max_width / 2 * 2 * 4 / 64 <= hvs::desktop_lines && max_width * 4 / 64 <= hvs::desktop_lines);
// Two rows of each plane.
static_assert((max_width * 2 + 62) / 32 * 32 * 2 <= 64 * 256);

// What each layer holds, and what the display has to show. The driver calls this with fb_lock held.
struct Layers {
    enum class Kind : uint8_t { empty, desktop, film };
    enum class Show : uint8_t { desktop, film, plain };
    static constexpr unsigned count = 3; // the pointer has its own

    Kind kinds[count]{};
    uint32_t surfaces[count]{};
    Show show = Show::desktop;
    uint32_t surface = 0;       // the film's picture on the screen
    unsigned flips = 0;         // desktop pictures from the GPU since the last film picture

    int find(Kind kind) const noexcept {
        for (unsigned i = 0; i < count; ++i)
            if (kinds[i] == kind) return int(i);
        return -1;
    }

    // A swap has changed the layers in `updates`. True if a film is there without a desktop.
    bool swapped(uint32_t updates, uint32_t disabled, const uint32_t (&ids)[4], const Kind (&now)[count]) noexcept {
        for (unsigned i = 0; i < count; ++i) {
            if (!(updates & 1u << i)) continue;
            const bool on = !(disabled & 1u << i) && ids[i];
            kinds[i] = on ? now[i] : Kind::empty;
            surfaces[i] = on ? ids[i] : 0;
        }
        return find(Kind::film) >= 0 && find(Kind::desktop) < 0;
    }

    void picture(uint32_t id) noexcept {
        show = Show::film;
        surface = id;
        flips = 0;
    }

    // A film that cannot be shown: the last picture of a film stays, else the plain background.
    bool refuse() noexcept {
        flips = 0;
        if (show != Show::desktop) return false;
        show = Show::plain;
        surface = 0;
        return true;
    }

    bool desktop() noexcept {
        const bool changed = show != Show::desktop;
        show = Show::desktop;
        surface = 0;
        flips = 0;
        return changed;
    }

    // The GPU draws the desktop just before the swap that brings it back, so one picture is no sign of trouble.
    bool flipped() noexcept { return show != Show::desktop && ++flips >= 2 && desktop(); }

    // The connection is gone or the output has changed. Nothing is known about any layer.
    bool forget() noexcept {
        for (unsigned i = 0; i < count; ++i) kinds[i] = Kind::empty, surfaces[i] = 0;
        return desktop();
    }
};

// The windows of the display's address translation, one picture in each. A picture keeps its window until
// no display list can read it any more: neither the one on the screen nor the one that comes next.
struct Windows {
    static constexpr unsigned count = 3, none = count;
    unsigned lists[3]{none, none, none};    // which window each display list shows
    unsigned current = none;                // the film's newest picture
    bool held[count]{};

    // `live` and `armed` are the lists' numbers, or anything else for a list that shows no film.
    bool needed(unsigned window, unsigned live, unsigned armed) const noexcept {
        return window == current || (live < 3 && lists[live] == window) || (armed < 3 && lists[armed] == window);
    }
    unsigned free() const noexcept {
        for (unsigned i = 0; i < count; ++i)
            if (!held[i]) return i;
        return none;
    }
    bool empty() const noexcept { return !held[0] && !held[1] && !held[2]; }
};

// What a swap means for the desktop. `shown`: the layers it switches on. `two_displays`: every swap of the desktop
// then goes through the GPU's copy, also with one monitor connected.
struct Route {
    bool refused, desktop, copied;
    unsigned layer;
};
constexpr Route route(bool two_displays, bool film_only, uint32_t shown, const Layers &layers) noexcept {
    if (film_only) return {false, false, false, 0};
    if (two_displays) return {(shown & 6u) != 0, (shown & 1u) != 0, (shown & 1u) != 0, 0};
    const unsigned layer = layers.kinds[0] != Layers::Kind::desktop && layers.kinds[1] == Layers::Kind::desktop ? 1 : 0;
    return {false, (shown >> layer & 1u) != 0, false, layer};
}

} // namespace pectin::display::film

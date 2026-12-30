// SPDX-License-Identifier: MIT
#pragma once

#include <stdint.h>

// The colors that macOS gives a whole display: Night Shift, and in Accessibility the Color Filters, the display contrast
// and Invert Colors.
namespace pectin::display::tint {

// Rows for red, green and blue out, signed 32.32. It applies to linear light.
struct Matrix {
    static constexpr int64_t one = 1ll << 32, largest = 16 * one;
    int64_t m[9];

    static constexpr Matrix identity() noexcept { return {{one, 0, 0, 0, one, 0, 0, 0, one}}; }

    constexpr bool operator==(const Matrix &other) const noexcept {
        for (unsigned i = 0; i < 9; ++i)
            if (m[i] != other.m[i]) return false;
        return true;
    }

    // This matrix after `first`. Entries within `largest` cannot overflow, and the identity changes nothing.
    constexpr Matrix after(const Matrix &first) const noexcept {
        Matrix out{};
        for (unsigned i = 0; i < 9; ++i) {
            __int128 sum = one / 2;
            for (unsigned k = 0; k < 3; ++k) sum += static_cast<__int128>(m[i / 3 * 3 + k]) * first.m[3 * k + i % 3];
            out.m[i] = static_cast<int64_t>(sum >> 32);
        }
        return out;
    }
};

// 26B131 names this place in the color pipeline for the matrix of the whole display.
inline constexpr uint64_t location = 9;

enum class Request { bad, zero, set };

// IOMobileFramebufferSetMatrix, which carries Night Shift.
inline Request read(uint64_t where, const void *data, uint32_t bytes, Matrix &out) noexcept {
    if (where != location || !data || bytes != sizeof(out.m)) return Request::bad;
    Matrix next;
    __builtin_memcpy(next.m, data, sizeof(next.m));
    bool zero = true;
    for (int64_t v : next.m) {
        if (v > Matrix::largest || v < -Matrix::largest) return Request::bad;
        zero = zero && !v;
    }
    if (zero) return Request::zero;
    out = next;
    return Request::set;
}

// IOMobileFramebufferSwapSetColorMatrix, which carries the Color Filters.
struct Filter {
    static constexpr uint32_t place = 2;   // the only one that 26B131 names
    uint8_t none, unused[7];               // 1: no matrix
    int64_t before[3];                     // added to the colors before and after the matrix, always zero in 26B131
    int64_t m[9];
    int64_t behind[3];
    uint32_t where, option;
};
static_assert(sizeof(Filter) == 0x88 && __builtin_offsetof(Filter, m) == 0x20 && __builtin_offsetof(Filter, where) == 0x80);

inline Request read_filter(const void *data, uint32_t bytes, Matrix &out) noexcept {
    Filter filter;
    if (!data || bytes != sizeof(filter)) return Request::bad;
    __builtin_memcpy(&filter, data, sizeof(filter));
    if (filter.where != Filter::place || filter.option) return Request::bad;
    if (filter.none) {
        out = Matrix::identity();
        return Request::set;
    }
    for (unsigned i = 0; i < 3; ++i)
        if (filter.before[i] || filter.behind[i]) return Request::bad;
    return read(location, filter.m, sizeof(filter.m), out);
}

// IOMobileFramebufferSetContrast: a float from 0 to 1, here 16.16. The kernel has no floating point.
inline bool read_contrast(const void *data, uint32_t bytes, uint32_t &out) noexcept {
    uint32_t bits;
    if (!data || bytes != sizeof(bits)) return false;
    __builtin_memcpy(&bits, data, sizeof(bits));
    if (bits == 1u << 31) bits = 0;       // -0
    if (bits > 0x3f800000u) return false;   // above 1, negative or not a number
    const uint32_t down = 134u - (bits >> 23);
    out = down < 32 ? ((bits & 0x7fffffu) | 0x800000u) >> down : 0;
    return true;
}

// Everything that changes the picture of one display. Contrast and inversion work on the sRGB signal and come first.
struct Colors {
    static constexpr uint32_t full = 65536;   // the highest contrast: only black and white are left of each channel
    Matrix matrix;
    uint32_t contrast;
    bool inverted;

    constexpr Colors(const Matrix &from = Matrix::identity(), uint32_t level = 0, bool invert = false) noexcept
        : matrix(from), contrast(level), inverted(invert) {}

    constexpr bool operator==(const Colors &other) const noexcept {
        return matrix == other.matrix && tone() == other.tone();
    }
    // For the Metal driver.
    constexpr uint32_t tone() const noexcept { return contrast | uint32_t{inverted} << 31; }
};

// The same for the pointer, which the CPU draws: 16.16 on light from 0 to 65535.
struct Light {
    int32_t m[9] = {65536, 0, 0, 0, 65536, 0, 0, 0, 65536};
    uint32_t contrast = 0;
    bool inverted = false, on = false;

    constexpr Light() noexcept = default;
    constexpr explicit Light(const Colors &from) noexcept
        : contrast(from.contrast), inverted(from.inverted), on(!(from == Colors{})) {
        for (unsigned i = 0; i < 9; ++i) m[i] = static_cast<int32_t>(from.matrix.m[i] >> 16);
    }

    // An 8-bit sRGB code with the contrast. macOS cuts off half of the level at either end and stretches the rest.
    constexpr uint32_t tone(uint32_t code) const noexcept {
        const int32_t rest = static_cast<int32_t>(Colors::full - contrast);
        const int64_t left = rest < 256 ? 256 : rest;   // a step of the 256 in macOS's table is the steepest
        const int64_t from = (2 * static_cast<int64_t>(code) - 255) * (inverted ? -65536 : 65536);
        const int64_t out = 255 * left + from + left;
        return out <= 0 ? 0 : out >= 510 * left ? 255 : static_cast<uint32_t>(out / (2 * left));
    }

    constexpr void apply(uint32_t (&rgb)[3]) const noexcept {
        if (!on) return;
        const int64_t in[3] = {rgb[0], rgb[1], rgb[2]};
        for (unsigned i = 0; i < 3; ++i) {
            const int64_t sum = (in[0] * m[3 * i] + in[1] * m[3 * i + 1] + in[2] * m[3 * i + 2] + 0x8000) >> 16;
            rgb[i] = static_cast<uint32_t>(sum < 0 ? 0 : sum > 65535 ? 65535 : sum);
        }
    }
};

// Which matrix each display should have, and which one its picture was made with. macOS changes the matrix without
// drawing a still desktop again, so WindowServer's Metal driver waits here and does that. A number stands for a
// matrix with its contrast and inversion. Displays with the same ones share it, as a mirrored picture is converted once.
// 0 changes nothing.
struct Displays {
    static constexpr uint32_t none = 2;
    // When macOS draws anyway, its picture comes this soon after the matrix.
    static constexpr uint64_t patience_us = 10000;
    // A picture that is drawn or handed over goes first. After this long its swap does not come any more.
    static constexpr uint64_t abandoned_us = 1000000;

    enum Source { night_shift, filter, contrast, inversion, gone };

    struct {
        Matrix from[2] = {Matrix::identity(), Matrix::identity()};   // by Source
        uintptr_t client = 0;                                        // sent the last of them
        Colors colors;                                               // all together
        uint32_t id = 0;
        uint32_t surface = 0, shown = 0;   // on the screen, 0: nothing that can be drawn again
        uint32_t change = 0;               // counts the matrices, as the identity always has the same number
        uint64_t since = 0;                // the picture has had an old matrix from then on
    } display[2];
    uint32_t issued = 0;

    bool set(uint32_t which, const Colors &colors, uint64_t now) noexcept {
        auto &d = display[which];
        const auto &other = display[which ^ 1u];
        if (d.colors == colors) return false;
        if (!stale(which)) d.since = now;
        d.colors = colors;
        ++d.change;
        if (colors == Colors{}) d.id = 0;
        else if (colors == other.colors) d.id = other.id;
        else d.id = ++issued ? issued : ++issued;
        return true;
    }

    // One of the two sources has a new matrix. macOS filters first and then applies Night Shift.
    bool give(uint32_t which, Source source, const Matrix &matrix, uintptr_t client, uint64_t now) noexcept {
        auto &d = display[which];
        d.from[source] = matrix;
        d.client = client;
        return set(which, {d.from[night_shift].after(d.from[filter]), d.colors.contrast, d.colors.inverted}, now);
    }

    // The contrast as 16.16, or whether the colors are inverted.
    bool give(uint32_t which, Source source, uint32_t value, uintptr_t client, uint64_t now) noexcept {
        auto &d = display[which];
        d.client = client;
        Colors next = d.colors;
        if (source == contrast) next.contrast = value;
        else next.inverted = value != 0;
        return set(which, next, now);
    }

    // The colors go with the client that sent them. A new WindowServer assumes a display without any and sends
    // nothing until one changes.
    bool leave(uint32_t which, uintptr_t client, uint64_t now) noexcept {
        auto &d = display[which];
        if (!client || d.client != client) return false;
        d.client = 0;
        d.from[night_shift] = d.from[filter] = Matrix::identity();
        return set(which, {}, now);
    }

    void show(uint32_t which, uint32_t surface, uint32_t id, uint64_t now) noexcept {
        auto &d = display[which];
        const bool was = stale(which);
        d.surface = surface;
        d.shown = id;
        if (!was) d.since = now;
    }

    // The surface has a new picture that waits for its swap.
    void drawn(uint32_t surface) noexcept {
        for (auto &d : display)
            if (d.surface == surface) d.surface = 0;
    }

    bool stale(uint32_t which) const noexcept {
        const auto &d = display[which];
        return d.surface && d.shown != d.id;
    }

    // The next display to draw again. `soon`: one that has to wait for macOS. One that is off waits for the event that
    // turns it on. A caller that could not draw a display after some change passes that as `given_up`.
    template<class On, class Busy>
    uint32_t next(const uint32_t (&given_up)[2], uint64_t now, bool &soon, On on, Busy busy) const noexcept {
        soon = false;
        for (uint32_t i = 0; i < 2; ++i) {
            if (!stale(i) || display[i].change == given_up[i] || !on(i)) continue;
            if (now - display[i].since >= patience_us && !busy(i)) return i;
            soon = true;
        }
        return none;
    }
};

// May the back buffer be taken for that? Never from a picture that macOS draws or has prepared.
constexpr bool free(uint32_t state, uint64_t age_us) noexcept {
    return !state || age_us >= Displays::abandoned_us;
}

// A picture that has no swap: the same surface drawn again with another matrix.
struct Again {
    bool drawing = false;
    uint32_t swapped = 0;   // another surface's swap came meanwhile and is carried out afterwards

    void begin(bool again) noexcept { *this = {again, 0}; }
    // state 1: the driver is still at it. A swap now would write to the same buffer.
    bool waits(uint32_t state, uint64_t age_us) const noexcept { return drawing && state == 1 && !free(state, age_us); }
    void swap(uint32_t surface, uint32_t own) noexcept { swapped = surface == own ? 0 : surface; }
    uint32_t end() noexcept {
        const uint32_t next = drawing ? swapped : 0;
        *this = {};
        return next;
    }
};

enum class Wait { found, closed, interrupted };

// The caller holds the lock that sleep() gives up. sleep(soon) returns false if the thread was interrupted.
// `which` is a display, or `film` if refused() says that a film could not be shown.
constexpr uint32_t film = 2;
template<class Owned, class Refused, class On, class Busy, class Now, class Sleep>
Wait wait(const Displays &displays, const uint32_t (&given_up)[2], uint32_t &which, Owned owned, Refused refused, On on,
          Busy busy, Now now, Sleep sleep) noexcept {
    for (;;) {
        if (!owned()) return Wait::closed;
        if (refused()) {
            which = film;
            return Wait::found;
        }
        bool soon;
        which = displays.next(given_up, now(), soon, on, busy);
        if (which != Displays::none) return Wait::found;
        if (!sleep(soon)) return Wait::interrupted;
    }
}

} // namespace pectin::display::tint

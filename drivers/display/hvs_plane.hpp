#pragma once

#include "transfer.hpp"

namespace pectin::display::hvs {

// BCM2712 HVS6 linear RGB planes. The hardware walks a variable-length
// instruction stream. A scaled plane has a second size before its pointers.
constexpr uint32_t unity = 1u << 15;
constexpr uint32_t end = 1u << 31;
constexpr uint32_t context = 0xc0c0c0c0u;
constexpr unsigned pointer_word(uint32_t control) noexcept { return control & unity ? 5 : 6; }
constexpr uint32_t chain(uint32_t control, unsigned words) noexcept {
    return (control & ~(63u << 24)) | (words << 24);
}

// Eight subpixel phases of a linear filter, sampled at phase centers.
// Four 9-bit taps per phase, normalized to 256. The second half mirrors
// the first in word order with a padding tap at the axis of symmetry.
constexpr unsigned filter_words = 11;
constexpr uint32_t coefficient_word(unsigned i) noexcept {
    if (i == 5) return 240u | (240u << 9);
    const unsigned start = 3 * (i < 5 ? i : 10 - i);
    uint32_t value = 0;
    for (unsigned j = 0; j < 3; ++j) {
        const unsigned tap = start + j;
        if (tap >= 8) value |= (16 + 32 * (tap - 8)) << (9 * j);
    }
    return value;
}

enum class Filter { Identity, Polyphase, Trapezoid };

// A clipped plane keeps the original sampling interval. Its visible
// source and destination sizes alone no longer determine that interval.
struct Axis {
    uint32_t input, output;
    Filter filter;
    uint32_t increment, phase;

    static constexpr Axis desktop(uint32_t input, uint32_t output) noexcept {
        if (input == output) return {input, output, Filter::Identity, 0, 0};
        const uint32_t step = (input << 16) / output;
        if (2 * input > 3 * output) return {input, output, Filter::Trapezoid, step, 0};
        const uint32_t increment = step & ~1u;
        const uint32_t correction = ((input << 16) - increment * output) >> 11;
        return {input, output, Filter::Polyphase, increment, (correction - 32u) & 127u};
    }
};

// Rows are horizontal, columns vertical, in Filter order. 1:1 bypasses
// both scaler fields via UNITY.
constexpr uint32_t mode(Filter horizontal, Filter vertical) noexcept {
    constexpr uint8_t fields[3][3] = {{0, 5, 6}, {4, 0, 2}, {7, 1, 3}};
    return fields[unsigned(horizontal)][unsigned(vertical)];
}

// Each port owns 512 line-buffer units (128 component samples per unit).
// Fixed-alpha RGB uses at most 4096 * 3 * 4 / 128 = 384 for polyphase,
// or 4096 * 4 * 2 / 128 = 256 for trapezoid. Reserve the tail for RGBA.
constexpr unsigned port_lines = 512;
constexpr unsigned desktop_lines = 384;

struct Plane {
    static constexpr unsigned limit = 19;
    uint32_t words[limit];
    unsigned size = 0;

    void compose(uint32_t control, uint32_t position, uint32_t alpha, Axis x, Axis y,
                 uint32_t ptr0, uint32_t ptr1, uint32_t pitch, unsigned lines,
                 unsigned filter_address) noexcept {
        const auto h = x.filter, v = y.filter;
        const bool scaled = h != Filter::Identity || v != Filter::Identity;
        const auto field = mode(h, v);
        words[size++] = (control & ~(unity | (63u << 5))) |
                        (scaled ? (field << 5) | (field << 8) : unity);
        words[size++] = position;
        words[size++] = alpha;
        if (scaled) words[size++] = ((y.output - 1) << 16) | (x.output - 1);
        words[size++] = ((y.input - 1) << 16) | (x.input - 1);
        words[size++] = context;
        words[size++] = ptr0;
        words[size++] = ptr1;
        words[size++] = pitch;
        if (v != Filter::Identity) words[size++] = lines;
        // The instruction stream groups scaler parameters by filter, then axis.
        if (h == Filter::Polyphase) polyphase(x);
        if (v == Filter::Polyphase) {
            polyphase(y);
            words[size++] = context;
        }
        if (h == Filter::Trapezoid) trapezoid(x);
        if (v == Filter::Trapezoid) {
            trapezoid(y);
            words[size++] = context;
        }
        if (h == Filter::Polyphase || v == Filter::Polyphase)
            for (unsigned i = 0; i < 4; ++i) words[size++] = filter_address;
        finish();
    }

    void finish() noexcept {
        words[size++] = end;
        words[0] = chain(words[0], size);
    }

private:
    void polyphase(Axis axis) noexcept {
        words[size++] = (1u << 30) | (axis.increment << 8) | axis.phase;
    }

    void trapezoid(Axis axis) noexcept {
        words[size++] = axis.increment << 8;
        words[size++] = UINT32_MAX / axis.increment;
    }
};

struct Desktop : Plane {
    Desktop(const uint32_t (&base)[8], Raster source, uint32_t width, uint32_t height,
            unsigned port, uint32_t filter_address) noexcept {
        if (!source.width || (source.width == width && source.height == height)) {
            for (unsigned i = 0; i < 8; ++i) words[size++] = base[i];
            words[4] = context;
            finish();
            return;
        }
        const auto across = source.width * height;
        const auto down = source.height * width;
        const auto x = Axis::desktop(source.width, across < down ? (across + source.height / 2) / source.height : width);
        const auto y = Axis::desktop(source.height, down < across ? (down + source.width / 2) / source.width : height);
        const auto position = ((height - y.output) / 2 << 16) | ((width - x.output) / 2);
        compose(base[0], position, base[2], x, y, base[5], base[6], (base[7] & ~0x1ffffu) | source.pitch,
                port * port_lines, filter_address);
    }
};

} // namespace pectin::display::hvs

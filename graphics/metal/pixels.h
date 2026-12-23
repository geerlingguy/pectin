#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef struct {
    size_t width, height;
} PectinBlock;

// Texels per block. MTLPixelFormatASTC_4x4_sRGB (186) to ASTC_12x12_sRGB (200) and
// MTLPixelFormatASTC_4x4_LDR (204) to ASTC_12x12_LDR (218); 191 and 209 are unused.
static inline PectinBlock pectin_block(size_t format) {
    static const PectinBlock astc[] = {
        {4, 4}, {5, 4}, {5, 5}, {6, 5}, {6, 6}, {1, 1}, {8, 5}, {8, 6},
        {8, 8}, {10, 5}, {10, 6}, {10, 8}, {10, 10}, {12, 10}, {12, 12},
    };
    if (format >= 186 && format <= 200) return astc[format - 186];
    if (format >= 204 && format <= 218) return astc[format - 204];
    return (PectinBlock){1, 1};
}

static inline bool pectin_compressed(size_t format) {
    return pectin_block(format).width > 1;
}

static inline bool pectin_same_block(size_t a, size_t b) {
    return pectin_block(a).width == pectin_block(b).width && pectin_block(a).height == pectin_block(b).height;
}

static inline size_t pectin_blocks(size_t extent, size_t side) {
    return extent / side + (extent % side != 0);
}

// CPU row access for the Metal plug-in. The format is the numeric
// MTLPixelFormat. The YCbCr widths describe plane zero only.
static inline size_t pectin_bpp(size_t format) {
    if ((format >= 10 && format <= 14) || format == 1 || format == 253 ||
        format == 500 || format == 502 || format == 503) return 1;
    if (format == 20 || (format >= 22 && format <= 25) ||
        (format >= 30 && format <= 34) || (format >= 40 && format <= 43) ||
        format == 240 || format == 241 || format == 501 || format == 505 || format == 562) return 2;
    if ((format >= 103 && format <= 105) || format == 110 || (format >= 112 && format <= 115) ||
        format == 260 || format == 552 || format == 553) return 8;
    if (pectin_compressed(format)) return 16; // bytes per compressed block
    if (format >= 123 && format <= 125) return 16;
    return 4;
}

// Byte width alone does not establish that the CPU rasterizer can sample
// a texture. Integer and half RGBA16 also use the separate four-lane path.
static inline bool pectin_can_read(size_t f) {
    return f == 1 || f == 10 || f == 11 || f == 30 || f == 31 ||
           f == 70 || f == 71 || f == 80 || f == 81 || f == 90 || f == 94 ||
           f == 110 || (f >= 113 && f <= 115) || (f >= 550 && f <= 555);
}

static inline uint32_t pectin_bgra(unsigned b, unsigned g, unsigned r, unsigned a) {
    return b | (g << 8) | (r << 16) | (a << 24);
}

static inline uint32_t pectin_swap_rb(uint32_t color) {
    return (color & 0xff00ff00u) | ((color >> 16) & 255) | ((color & 255) << 16);
}

// WindowServer supplies encoded values. Do not apply a second gamma curve.
// Negative values clamp to zero and positive nonfinite values to white.
static inline uint32_t pectin_half_byte(uint16_t h) {
    if (h & 0x8000) return 0;
    if (h >= 0x3c00) return 255;
    const unsigned shift = 25 - (h >> 10);
    const unsigned significand = 1024 + (h & 1023);
    return (significand * 255 + (1u << (shift - 1))) >> shift;
}

// Preserve truncation to ten fraction bits for the intermediate RGBA16F
// surface. A native half conversion would round some components up.
static inline uint16_t pectin_byte_half(uint8_t value) {
    if (!value) return 0;
    if (value == 255) return 0x3c00;
    const unsigned bit = 31 - __builtin_clz((unsigned)value);
    const unsigned normalized = ((unsigned)value << (18 - bit)) / 255;
    return (uint16_t)(((7 + bit) << 10) | (normalized & 1023));
}

static inline uint32_t pectin_xr_byte(uint32_t bits) {
    const unsigned code = bits & 1023;
    return code < 384 ? 0 : code > 894 ? 255 : (code - 384) >> 1;
}

static inline uint32_t pectin_byte_xr(uint32_t bits) {
    return 384 + 2 * (bits & 255);
}

static inline uint32_t pectin_read_alpha(const uint8_t *row, const uint8_t *alpha,
                                         size_t x, size_t format) {
    switch (pectin_bpp(format)) {
    case 1: return row[x] * 0x01010101u;
    case 2: return row[2 * x] * 0x010101u | ((uint32_t)row[2 * x + 1] << 24);
    case 8: {
        uint16_t v[4];
        memcpy(v, row + x * 8, sizeof v);
        if (format == 552 || format == 553)
            return pectin_bgra(pectin_xr_byte(v[0] >> 6), pectin_xr_byte(v[1] >> 6),
                               pectin_xr_byte(v[2] >> 6), pectin_xr_byte(v[3] >> 6));
        unsigned rgba[4];
        for (unsigned i = 0; i < 4; i++)
            rgba[i] = format == 115 ? pectin_half_byte(v[i]) : v[i] >> 8;
        return pectin_bgra(rgba[2], rgba[1], rgba[0], rgba[3]);
    }
    default: break;
    }

    uint32_t word;
    memcpy(&word, row + x * 4, sizeof word);
    switch (format) {
    case 70: case 71:
        return pectin_swap_rb(word);
    case 90: case 94: {
        const uint32_t c = pectin_bgra((word >> 2) & 255, (word >> 12) & 255,
                                       (word >> 22) & 255, (word >> 30) * 85);
        return format == 90 ? pectin_swap_rb(c) : c;
    }
    case 550: case 551: case 554: case 555: {
        // 550/551 have a separate coverage plane. Without it, preserve
        // the compositor convention for near-black transparent texels.
        const bool planar = format < 552;
        const unsigned a = planar && alpha ? alpha[x] : 255;
        const unsigned b = pectin_xr_byte(word);
        const unsigned g = pectin_xr_byte(word >> 10);
        const unsigned r = pectin_xr_byte(word >> 20);
        if (!a || (planar && !alpha && (b | g | r) < 4)) return 0;
        return pectin_bgra(b, g, r, a);
    }
    default: return word;
    }
}

static inline uint32_t pectin_read(const uint8_t *row, size_t x, size_t format) {
    return pectin_read_alpha(row, NULL, x, format);
}

static inline void pectin_write(uint8_t *row, size_t x, size_t format, uint32_t color) {
    switch (pectin_bpp(format)) {
    case 1:
        row[x] = color >> 24;
        return;
    case 2:
        row[2 * x] = color >> 16;
        row[2 * x + 1] = color >> 24;
        return;
    case 8: {
        const bool xr = format == 552 || format == 553;
        const uint32_t packed = xr ? color : pectin_swap_rb(color);
        uint16_t v[4];
        for (unsigned i = 0; i < 4; i++) {
            const uint8_t c = packed >> (8 * i);
            v[i] = xr ? pectin_byte_xr(c) << 6 : format == 115 ? pectin_byte_half(c) : c * 257;
        }
        memcpy(row + 8 * x, v, sizeof v);
        return;
    }
    default: break;
    }
    uint32_t word = color;
    if (format == 70 || format == 71) word = pectin_swap_rb(color);
    if (format == 90 || format == 94) {
        const uint32_t packed = format == 90 ? pectin_swap_rb(color) : color;
        word = (((packed >> 24) * 3u + 127u) / 255u) << 30;
        for (unsigned i = 0; i < 3; ++i) {
            const unsigned v = (packed >> (8 * i)) & 255;
            word |= ((v * 1023u + 127u) / 255u) << (10 * i);
        }
    }
    if (format == 550 || format == 551 || format == 554 || format == 555) {
        word = pectin_byte_xr(color) | (pectin_byte_xr(color >> 8) << 10) |
               (pectin_byte_xr(color >> 16) << 20);
        if (format < 552 && !(color >> 24)) word = 0;
    }
    memcpy(row + 4 * x, &word, sizeof word);
}

// Two disjoint 16-bit lanes hold the two weighted sums. Truncate each
// weight independently to eight fractional bits before accumulating it.
static inline uint32_t pectin_bilerp(uint32_t a, uint32_t b, uint32_t c, uint32_t d,
                                     uint32_t x, uint32_t y) {
    const uint32_t pixels[] = { a, b, c, d };
    const uint32_t mask = 0x00ff00ff;
    uint32_t br = 0x00800080, ga = 0x00800080;
    for (unsigned i = 0; i < 4; i++) {
        const unsigned weight = ((i & 1 ? x : 256 - x) * (i & 2 ? y : 256 - y)) >> 8;
        br += (pixels[i] & mask) * weight;
        ga += ((pixels[i] >> 8) & mask) * weight;
    }
    return ((br >> 8) & mask) | (ga & ~mask);
}

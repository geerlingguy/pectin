#pragma once
#include "pixels.h"
#include <stddef.h>
#include <stdint.h>
#include <string.h>

// A view's origin is relative to the allocation, including its selected
// mip and first slice. Its logical bounds exclude all row padding.
typedef struct {
    size_t capacity, offset, pitch, pixelBytes;
    size_t width, height, planes;
} PectinLevel;

typedef struct {
    size_t x, y, z, width, height, depth;
} PectinBox;

typedef struct {
    size_t row, plane;
} PectinStrides;

typedef struct {
    PectinStrides texture, host;
    size_t offset, bytes, rows, planes;
} PectinTransfer;

// A partial block is valid only at the end of the mip. Validate texel
// bounds before rounding the copy up to full blocks.
static inline int pectin_block_range(size_t origin, size_t extent, size_t limit, size_t side) {
    return origin < limit && extent && extent <= limit - origin && origin % side == 0 &&
           (extent % side == 0 || extent == limit - origin);
}

static inline int pectin_block_region(PectinLevel *l, PectinBox *b, PectinBlock block) {
    if (!pectin_block_range(b->x, b->width, l->width, block.width) ||
        !pectin_block_range(b->y, b->height, l->height, block.height)) return 0;
    l->width = pectin_blocks(l->width, block.width);
    l->height = pectin_blocks(l->height, block.height);
    b->x /= block.width;
    b->y /= block.height;
    b->width = pectin_blocks(b->width, block.width);
    b->height = pectin_blocks(b->height, block.height);
    return 1;
}

static inline int pectin_advance(size_t *offset, size_t count, size_t step) {
    size_t span;
    return !__builtin_mul_overflow(count, step, &span) &&
           !__builtin_add_overflow(*offset, span, offset);
}

// Both address ranges must be representable before touching either buffer.
// The Metal selectors give no length for the caller's memory.
static inline int pectin_transfer_plan(PectinLevel l, PectinBox b, PectinStrides host,
                                       PectinTransfer *out) {
    if (!l.pixelBytes || !b.width || !b.height || !b.depth ||
        b.x >= l.width || b.width > l.width - b.x ||
        b.y >= l.height || b.height > l.height - b.y ||
        b.z >= l.planes || b.depth > l.planes - b.z ||
        l.width > l.pitch / l.pixelBytes) return 0;

    const size_t bytes = b.width * l.pixelBytes;
    if (!host.row) host.row = bytes;
    if (host.row < bytes) return 0;
    size_t span = bytes;
    if (!pectin_advance(&span, b.height - 1, host.row)) return 0;
    if (b.depth > 1) {
        if (!host.plane && __builtin_mul_overflow(host.row, b.height, &host.plane)) return 0;
        if (host.plane < span || !pectin_advance(&span, b.depth - 1, host.plane)) return 0;
    }
    if (span > PTRDIFF_MAX) return 0;

    PectinStrides texture = {l.pitch, 0};
    size_t start = l.offset;
    if (__builtin_mul_overflow(l.pitch, l.height, &texture.plane) ||
        !pectin_advance(&start, b.z, texture.plane) ||
        !pectin_advance(&start, b.y, l.pitch) ||
        !pectin_advance(&start, b.x, l.pixelBytes)) return 0;
    size_t end = start;
    if (!pectin_advance(&end, b.depth - 1, texture.plane) ||
        !pectin_advance(&end, b.height - 1, l.pitch) ||
        end > l.capacity || bytes > l.capacity - end) return 0;

    *out = (PectinTransfer){texture, host, start, bytes, b.height, b.depth};
    return 1;
}

static inline void pectin_copy_rows(PectinTransfer plan, void *destination, PectinStrides to,
                                    const void *source, PectinStrides from) {
    if (plan.bytes == to.row && plan.bytes == from.row) {
        plan.bytes *= plan.rows;
        plan.rows = 1;
    }
    for (size_t z = 0; z < plan.planes; ++z) {
        uint8_t *dst = (uint8_t *)destination + z * to.plane;
        const uint8_t *src = (const uint8_t *)source + z * from.plane;
        for (size_t y = 0; y < plan.rows; ++y)
            memcpy(dst + y * to.row, src + y * from.row, plan.bytes);
    }
}

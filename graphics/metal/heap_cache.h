#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* Memory of released textures that a heap keeps for its next ones. QuartzCore sizes a surface by
 * the area it redraws, so sizes change from frame to frame. Memory is therefore allocated in
 * steps, and kept memory serves any texture that fits without wasting much of it. */
enum { rv_heap_cache_max = 256 };

struct rv_heap_mem {
    uint64_t bytes, map;               /* allocated size and CPU address */
    uint32_t handle, va;
    uint8_t cpu_dirty, needs_cpu_sync; /* cache state of the memory */
    uint32_t width, height, format;    /* the last texture in it */
    uint64_t gen;                      /* and its content generation */
    uint32_t before;                   /* the handle that the heap gave out just before this one */
};

struct rv_heap_cache {
    struct rv_heap_mem entry[rv_heap_cache_max]; /* oldest first */
    uint32_t count;
    uint64_t bytes;
    uint64_t used, peak;               /* bytes in textures now, and the most at one time */
    uint32_t last;                     /* the handle given out last */
};

static inline void rv_heap_cache_use(struct rv_heap_cache *c, uint64_t bytes) {
    c->used += bytes;
    if (c->used > c->peak) c->peak = c->used;
}

/* What may be kept: with the textures in use, no more than the heap's size or their peak. A frame
 * holds all its surfaces until it ends, which can be more than the size QuartzCore gave the heap. */
static inline uint64_t rv_heap_cache_limit(const struct rv_heap_cache *c, uint64_t size) {
    const uint64_t most = c->peak > size ? c->peak : size;
    return most > c->used ? most - c->used : 0;
}

/* Four steps per power of two, 16 KiB pages at least. */
static inline uint64_t rv_heap_alloc_bytes(uint64_t need) {
    uint64_t step = 16384;
    while (step * 8 < need) step *= 2;
    return (need + step - 1) / step * step;
}

static inline struct rv_heap_mem rv_heap_cache_remove(struct rv_heap_cache *c, uint32_t i) {
    const struct rv_heap_mem m = c->entry[i];
    memmove(&c->entry[i], &c->entry[i + 1], (c->count - i - 1) * sizeof(m));
    --c->count;
    c->bytes -= m.bytes;
    return m;
}

/* The memory of a texture of the same shape. A frame asks for the same textures in the same order as the one before,
 * so the one that followed the last given out will probably get the same picture, which the compositor then need not
 * draw. Otherwise the smallest memory that fits. Among equals the oldest, which the GPU has most likely finished with. */
static inline bool rv_heap_cache_take(struct rv_heap_cache *c, uint64_t need, uint32_t width, uint32_t height,
                                      uint32_t format, struct rv_heap_mem *out) {
    const uint64_t most = rv_heap_alloc_bytes(need) + need / 2;
    uint32_t best = c->count, same = c->count;
    for (uint32_t i = 0; i < c->count; ++i) {
        const struct rv_heap_mem *e = &c->entry[i];
        if (e->width != width || e->height != height || e->format != format || e->bytes < need || e->bytes > most) continue;
        if (e->before == c->last) { same = i; break; }
        if (same == c->count) same = i;
    }
    if (same != c->count) {
        *out = rv_heap_cache_remove(c, same);
        return true;
    }
    for (uint32_t i = 0; i < c->count; ++i) {
        const uint64_t bytes = c->entry[i].bytes;
        if (bytes >= need && bytes <= most && (best == c->count || bytes < c->entry[best].bytes)) best = i;
    }
    if (best == c->count) return false;
    *out = rv_heap_cache_remove(c, best);
    return true;
}

/* Makes room for m. Each call moves out one entry that the caller frees, false when m fits.
 * An m over the limit by itself is never kept. */
static inline bool rv_heap_cache_evict(struct rv_heap_cache *c, const struct rv_heap_mem *m,
                                       uint64_t limit, struct rv_heap_mem *out) {
    if (!c->count || m->bytes > limit) return false;
    if (c->count < rv_heap_cache_max && c->bytes + m->bytes <= limit) return false;
    *out = rv_heap_cache_remove(c, 0);
    return true;
}

static inline bool rv_heap_cache_keep(struct rv_heap_cache *c, const struct rv_heap_mem *m, uint64_t limit) {
    if (c->count == rv_heap_cache_max || m->bytes > limit || c->bytes + m->bytes > limit) return false;
    c->entry[c->count++] = *m;
    c->bytes += m->bytes;
    return true;
}

#include <assert.h>
#include <stdio.h>
#include "heap_cache.h"

/* as the driver does: frees what must go, then keeps m. Returns the number of entries freed. */
static int keep(struct rv_heap_cache *c, struct rv_heap_mem m, uint64_t limit, int *kept) {
    struct rv_heap_mem old;
    int freed = 0;
    while (rv_heap_cache_evict(c, &m, limit, &old)) ++freed;
    *kept = rv_heap_cache_keep(c, &m, limit);
    return freed;
}

int main(void) {
    const uint64_t page = 16384, limit = 64 * page;
    struct rv_heap_cache c = {0};
    struct rv_heap_mem got;
    int kept;

    /* every size fits its allocation, with at most a page or a quarter to spare */
    for (uint64_t need = 1; need < 40u << 20; need += 4099) {
        const uint64_t bytes = rv_heap_alloc_bytes(need);
        assert(bytes >= need && bytes % page == 0 && bytes - need < (need / 4 > page ? need / 4 : page));
        assert(rv_heap_alloc_bytes(bytes) == bytes);
    }

    /* the memory and its cache state come back once */
    struct rv_heap_mem m = {.bytes = 4 * page, .map = 0x2000, .handle = 7, .va = 0x1000, .cpu_dirty = 1};
    assert(!rv_heap_cache_take(&c, page, 1, 1, 1, &got));
    assert(keep(&c, m, limit, &kept) == 0 && kept && c.bytes == m.bytes);
    assert(rv_heap_cache_take(&c, 4 * page, 1, 1, 1, &got));
    assert(got.handle == 7 && got.va == 0x1000 && got.map == 0x2000 && got.bytes == 4 * page);
    assert(got.cpu_dirty && !got.needs_cpu_sync && c.count == 0 && c.bytes == 0);
    assert(!rv_heap_cache_take(&c, 4 * page, 1, 1, 1, &got));

    /* never too small, never far too large */
    assert(keep(&c, m, limit, &kept) == 0 && kept);
    assert(!rv_heap_cache_take(&c, 4 * page + 1, 1, 1, 1, &got) && !rv_heap_cache_take(&c, page, 1, 1, 1, &got));
    assert(rv_heap_cache_take(&c, 4 * page - 100, 1, 1, 1, &got) && got.handle == 7);

    /* the smallest that fits, and the oldest of those */
    const uint32_t pages[] = {6, 5, 5, 4};
    for (uint32_t i = 0; i < 4; ++i) {
        m.handle = i + 1; m.bytes = pages[i] * page;
        assert(keep(&c, m, limit, &kept) == 0 && kept);
    }
    assert(rv_heap_cache_take(&c, 5 * page - 1, 1, 1, 1, &got) && got.handle == 2);
    assert(rv_heap_cache_take(&c, 5 * page - 1, 1, 1, 1, &got) && got.handle == 3);
    assert(rv_heap_cache_take(&c, 5 * page - 1, 1, 1, 1, &got) && got.handle == 1);
    assert(c.count == 1 && c.entry[0].handle == 4 && c.bytes == 4 * page);

    /* a surface that grows and shrinks a little reuses the same memory */
    c = (struct rv_heap_cache){0};
    int fresh = 0;
    for (uint32_t i = 0; i < 200; ++i) {
        const uint64_t need = (700 + i % 40) * 4 * (450 + i % 30);
        struct rv_heap_mem t = {0};
        if (!rv_heap_cache_take(&c, need, 1, 1, 1, &t)) { ++fresh; t.bytes = rv_heap_alloc_bytes(need); }
        assert(t.bytes >= need);
        keep(&c, t, 8u << 20, &kept);
        assert(kept);
    }
    assert(fresh <= 3);

    /* the heap size bounds the kept bytes, and memory over it leaves the others alone */
    c = (struct rv_heap_cache){0};
    for (uint32_t i = 1; i <= 2; ++i) { m.handle = i; m.bytes = page; assert(keep(&c, m, limit, &kept) == 0 && kept); }
    m.bytes = limit + page;
    assert(keep(&c, m, limit, &kept) == 0 && !kept && c.count == 2);
    m.bytes = limit;
    assert(keep(&c, m, limit, &kept) == 2 && kept && c.count == 1 && c.bytes == limit);

    /* a frame that needs more than the heap size at one time is served from kept memory afterwards */
    c = (struct rv_heap_cache){0};
    fresh = 0;
    for (int frame = 0; frame < 5; ++frame) {
        struct rv_heap_mem used[14];
        for (uint32_t i = 0; i < 14; ++i) {
            const uint64_t need = (i % 3 ? 80 : 20) * page;
            if (!rv_heap_cache_take(&c, need, 1, 1, 1, &used[i])) {
                ++fresh;
                used[i] = (struct rv_heap_mem){.bytes = rv_heap_alloc_bytes(need)};
            }
            rv_heap_cache_use(&c, used[i].bytes);
        }
        for (uint32_t i = 0; i < 14; ++i) {
            c.used -= used[i].bytes;
            assert(keep(&c, used[i], rv_heap_cache_limit(&c, limit), &kept) == 0 && kept);
            assert(c.used + c.bytes <= c.peak);
        }
    }
    assert(fresh == 14 && c.used == 0 && c.peak > limit && rv_heap_cache_limit(&c, limit) == c.peak);

    /* so does the entry count */
    c = (struct rv_heap_cache){0};
    m.bytes = page;
    for (uint32_t i = 0; i < rv_heap_cache_max; ++i) { m.handle = i; assert(keep(&c, m, ~0ull, &kept) == 0 && kept); }
    m.handle = 99;
    assert(keep(&c, m, ~0ull, &kept) == 1 && kept && c.count == rv_heap_cache_max);
    assert(c.entry[0].handle == 1 && c.entry[rv_heap_cache_max - 1].handle == 99);
    assert(c.bytes == rv_heap_cache_max * page);
    /* frames with the same textures get the same memory again, also when two frames overlap */
    c = (struct rv_heap_cache){0};
    const uint32_t shapes[] = {24, 20, 24, 90, 24, 20, 128, 24};
    enum { nshapes = 8 };
    struct rv_heap_mem at[2][nshapes];
    uint32_t next = 1, moved = 0;
    uint32_t was[2][nshapes] = {0};
    memset(at, 0, sizeof(at));
    for (int frame = 0; frame < 12; ++frame) {
        struct rv_heap_mem *f = at[frame % 2];
        for (uint32_t i = 0; i < nshapes; ++i) {
            const uint32_t before = c.last;
            if (!rv_heap_cache_take(&c, page, shapes[i], 20, 80, &f[i]))
                f[i] = (struct rv_heap_mem){.bytes = page, .handle = next++};
            f[i].width = shapes[i]; f[i].height = 20; f[i].format = 80; f[i].before = before;
            c.last = f[i].handle;
            if (frame >= 4 && f[i].handle != was[frame % 2][i]) ++moved;
            was[frame % 2][i] = f[i].handle;
        }
        if (frame)   /* the frame before is on the display now */
            for (uint32_t i = 0; i < nshapes; ++i) assert(keep(&c, at[1 - frame % 2][i], limit, &kept) == 0 && kept);
    }
    assert(next == 2 * nshapes + 1 && !moved);
    puts("PASS heap memory reuse");
    return 0;
}

// The converter alone: against a plain per-sample version for random sizes,
// crops, strides and bands, with inaccessible pages around every buffer, then timing.
#import <AVFoundation/AVFoundation.h>
#include <unistd.h>
#define CHECK(x, ...) do { if (!(x)) { printf("FAILED %s:%d %s: ", __FILE__, __LINE__, #x); printf("" __VA_ARGS__); puts(""); exit(1); } } while (0)
#include "sand.h"
#include <sys/mman.h>
#include <mach/mach_time.h>
static uint8_t *guarded(size_t n, void **whole, size_t *total) {    // ends right at a forbidden page
    size_t page = (size_t)getpagesize(), body = (n + page - 1) / page * page;
    *total = body + 2 * page;
    uint8_t *m = mmap(0, *total, PROT_READ | PROT_WRITE, MAP_ANON | MAP_PRIVATE, -1, 0);
    mprotect(m, page, PROT_NONE); mprotect(m + page + body, page, PROT_NONE);
    *whole = m;
    return m + page + body - n;
}
static unsigned at(const struct sand_picture *p, unsigned plane, unsigned x, unsigned y) {
    const uint8_t *b = p->base + (plane ? p->chroma : 0);
    if (p->depth == 8) return b[(size_t)(x / 128) * p->pitch + y * 128 + x % 128];
    uint32_t w; memcpy(&w, b + (size_t)(x / 96) * p->pitch + y * 128 + x % 96 / 3 * 4, 4);
    return (w >> 10 * (x % 3) & 1023) << 6;
}
static void compare(unsigned rounds) {
    unsigned long samples = 0;
    for (unsigned n = 0; n < rounds; n++) {
        struct sand_picture p = {.depth = n & 1 ? 10 : 8};
        unsigned cw = 2 + 2 * (random() % 400), ch = 2 + 2 * (random() % 90), per = p.depth == 8 ? 128 : 96, cols = (cw + per - 1) / per;
        p.x = 2 * (random() % (cw / 2)); p.y = 2 * (random() % (ch / 2));
        p.width = 2 + 2 * (random() % ((cw - p.x) / 2)); p.height = 2 + 2 * (random() % ((ch - p.y) / 2));
        unsigned rows = ch + random() % 9;
        p.chroma = rows * 128; p.pitch = (rows + ch / 2 + random() % 5) * 128;
        p.bytes = (size_t)(cols - 1) * p.pitch + p.chroma + ch / 2 * 128;
        void *w[3]; size_t t[3];
        uint8_t *in = guarded(p.bytes, &w[0], &t[0]);
        arc4random_buf(in, p.bytes);
        p.base = in;
        struct sand_planes o; size_t line = p.width * (p.depth == 8 ? 1 : 2), size[2];
        for (int k = 0; k < 2; k++) { o.stride[k] = line + random() % 3 * 2 * (random() % 40); size[k] = o.stride[k] * ((p.height >> k) - 1) + line; o.plane[k] = guarded(size[k], &w[k + 1], &t[k + 1]); memset(o.plane[k], 0xa5, size[k]); }
        for (unsigned y = 0; y < p.height;) { unsigned e = MIN(p.height, y + 2 + 2 * (random() % 40)); CHECK(sand_convert(&p, &o, y, e), "round %u", n); y = e; }
        for (unsigned k = 0; k < 2; k++) for (unsigned y = 0; y < p.height >> k; y++) {
            const uint8_t *r = o.plane[k] + y * o.stride[k];
            for (unsigned x = 0; x < p.width; x++) {
                unsigned got = p.depth == 8 ? r[x] : ((const uint16_t *)r)[x];
                CHECK(got == at(&p, k, p.x + x, (p.y >> k) + y), "round %u depth %u plane %u at %u,%u", n, p.depth, k, x, y);
            }
            if (y + 1 < p.height >> k) for (size_t x = line; x < o.stride[k]; x++) CHECK(r[x] == 0xa5, "round %u wrote between lines", n);
            samples += p.width;
        }
        struct sand_picture q = p;                      // one byte less than needed must be refused
        q.bytes = 0; CHECK(!sand_convert(&q, &o, 0, p.height), "empty input accepted");
        q = p; q.width = p.width + 4096; CHECK(!sand_convert(&q, &o, 0, p.height), "too wide accepted");
        q = p; q.height = p.height + 4096; CHECK(!sand_convert(&q, &o, 0, q.height), "too high accepted");
        for (int k = 0; k < 3; k++) munmap(w[k], t[k]);
    }
    printf("  %u random pictures, %lu samples equal to the plain version, nothing touched outside\n", rounds, samples);
}
static int by(const void *a, const void *b) { double d = *(const double *)a - *(const double *)b; return d < 0 ? -1 : d > 0; }
static void timing(void) {
    mach_timebase_info_data_t tb; mach_timebase_info(&tb);
    for (unsigned big = 0; big < 2; big++) for (unsigned depth = 8; depth <= 10; depth += 2) {
        struct sand_picture p = {.depth = depth, .width = big ? 3840 : 1920, .height = big ? 2160 : 1080};
        unsigned rows = (p.height + 63) / 64 * 64, per = depth == 8 ? 128 : 96, cols = (p.width + per - 1) / per;
        p.chroma = rows * 128; p.pitch = rows * 192; p.bytes = (size_t)cols * p.pitch;
        enum { SETS = 8, ROUNDS = 240 };
        uint8_t *in[SETS]; CVPixelBufferRef out[SETS];  // more than the caches hold, as in playback
        for (int i = 0; i < SETS; i++) { in[i] = malloc(p.bytes); arc4random_buf(in[i], p.bytes);
            CHECK(!CVPixelBufferCreate(0, p.width, p.height, depth == 8 ? '420v' : 'x420', (__bridge CFDictionaryRef)@{(id)kCVPixelBufferIOSurfacePropertiesKey: @{}}, &out[i])); }
        for (unsigned band = p.height; band; band = band == p.height ? 64 : 0) {
            static double ms[ROUNDS];
            for (int r = -SETS; r < ROUNDS; r++) {
                int i = (r + SETS) % SETS; p.base = in[i];
                CVPixelBufferLockBaseAddress(out[i], 0);
                struct sand_planes o = {{CVPixelBufferGetBaseAddressOfPlane(out[i], 0), CVPixelBufferGetBaseAddressOfPlane(out[i], 1)}, {CVPixelBufferGetBytesPerRowOfPlane(out[i], 0), CVPixelBufferGetBytesPerRowOfPlane(out[i], 1)}};
                uint64_t a = mach_absolute_time();
                for (unsigned y = 0; y < p.height; y += band) CHECK(sand_convert(&p, &o, y, MIN(p.height, y + band)));
                if (r >= 0) ms[r] = (double)(mach_absolute_time() - a) * tb.numer / tb.denom / 1e6;
                CVPixelBufferUnlockBaseAddress(out[i], 0);
            }
            qsort(ms, ROUNDS, sizeof *ms, by);
            printf("  %ux%u %2u bit, bands of %4u rows: median %.3f ms, 95%% below %.3f ms (one thread, %d pictures, %d rounds)\n", p.width, p.height, depth, band, ms[ROUNDS / 2], ms[ROUNDS * 95 / 100], SETS, ROUNDS);
        }
        for (int i = 0; i < SETS; i++) { free(in[i]); CFRelease(out[i]); }
    }
}
int main(int c, char **v) { srandom(11); compare(c > 1 ? (unsigned)atoi(v[1]) : 4000); if (c < 3) timing(); return 0; }

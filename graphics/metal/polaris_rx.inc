/* polaris_rx.inc - mfws's RX 580 hook (mfws.h, mfws_set_rx): runs WindowServer draws on the Polaris card
 * with the compositor kernels of graphics/polaris/mfws_polaris.c. Opt-in: mfws calls the hook only while
 * /private/tmp/pectin_ws_rx exists.
 *
 * The card keeps VRAM copies of the surfaces it draws into. A copy holds a valid rectangle: each draw uploads
 * only the part of its area the copy doesn't hold yet, later draws stay in VRAM, and the rectangle they
 * changed goes back to Pi RAM only when mfws asks (MFWS_RX_SYNC: before the V3D, the CPU or the display
 * touches a surface). A SYNC for a writer also forgets what the copy holds (anything may change in Pi RAM
 * then, before the surface's generation does). A texture whose copy is whole and current is read from VRAM;
 * any other texture is read in place, by V3D address over PCIe. Draws are queued without waiting; SYNC waits
 * for the card only when it has something to write back or still reads one of those surfaces in Pi RAM.
 *
 * QuartzCore's own shader draws (AIR) can run on the card too: see "AIR draws on the card" below.
 *
 * The Polaris device is a second PectinPolarisDevice instance in this process, opened on a background thread
 * the first time the hook is asked (the bundle is in /Library/GPUBundles; this file only talks to it through
 * the Objective-C runtime). Until it is up, and for any key its kernels can't do, draws stay on the V3D. */

extern int pthread_create(void *thread, const void *attr, void *(*start)(void *), void *arg);
extern void *dlopen(const char *path, int mode);
extern void *objc_autoreleasePoolPush(void);
extern void objc_autoreleasePoolPop(void *pool);
extern int mfws_rx_logf(const char *fmt, ...);
/* mach ticks in ms: the Pi 5 under Pectin counts at 24 MHz (hw.tbfrequency), not the 54 MHz crystal */
static double rx_ms(uint64_t ticks) {
    static double perMs;
    if (!perMs) {
        struct PectinTimebase tb = {0, 0}; /* device.m */
        perMs = (mach_timebase_info(&tb) == 0 && tb.numer && tb.denom) ? 1e6 * tb.denom / tb.numer : 24e3;
    }
    return ticks / perMs;
}

/* PectinPolarisDevice refuses WindowServer unless asked with these options (graphics/polaris/device.m) */
#define RX_DEVICE_OPTS 0x5043525843ull
/* mfws_polaris.h */
#define RX_FMT_V3D_TEX0 0x200
#define RX_FMT_V3D_TEX1 0x400
#define RX_KEY_COPY_IN (~1ull)
#define RX_KEY_COPY_OUT (~2ull)
#define RX_KEY_SCANOUT (~3ull)

enum {
    RX_REC_BYTES = 4 << 20, RX_SLOTS = 512, RX_SURFS = 384, RX_KEEP = 1024, RX_KEEP_SOFT = 256, RX_INPLACE = 64, RX_BATCH = 256,
    RX_PRIVATE = 2 << 4 /* MTLResourceStorageModePrivate */
};
#define RX_VRAM_BUDGET (1536ull << 20)

typedef struct {
    uint32_t handle, va, bytes, pitch, rows;
    id buf;
    int dirty;
    uint32_t x0, x1, y0, y1; /* dirty bytes of each row, dirty rows */
    uint32_t vx0, vx1, vy0, vy1; /* the valid rectangle (bytes 16-aligned, rows); empty when vx1 <= vx0 */
    uint64_t used;
    uint64_t gen;            /* the surface's content generation the copy matches (0: unknown) */
    int awaiting;            /* drawn; the new generation comes with MFWS_RX_NOTE */
    int tex;                 /* a texture cache copy (rx_texcache): bytes as rows of 'pitch', never drawn into */
    int scan;                /* a desktop picture the card's display shows (rx_scanout): presenting doesn't write it
                              * back (the Pi's display doesn't read it); any other sync still does */
} RxSurf;

static struct {
    volatile int state;      /* 0 not started, 1 opening, 2 up, 3 failed */
    id dev, queue;
    id last;                 /* the last command buffer committed (in keep) */
    id cb, enc;              /* the open command buffer and its compute encoder (owned), committed by rx_submit */
    int ndisp;               /* dispatches in it */
    id keep[RX_KEEP];        /* command buffers and per-draw buffers, released once the card is idle */
    uint8_t keepCb[RX_KEEP]; /* keep[i] is a committed command buffer: it and everything kept before it are done
                              * once its fence is (rx_keep_trim) */
    int nkeep;
    uint64_t trims, trimWaits, roomWaits;
    uint64_t allocFail, wbFail; /* the card's allocations refused (the kernel's VRAM block table is shared and finite) */
    struct { int line; uint64_t n, ticks; } waitAt[16]; /* rx_wait by source line (the "rx waits at" log) */
    struct { int line; uint64_t n; } failAt[16];        /* rx_draw's refusals by source line */
    struct { const char *why; uint64_t n, ticks, noWb; } syncWait[16];
    struct { uint32_t handle, pitch, rows; uint64_t n, bytes; } presentWb[8]; /* what present's read-all wrote back */ /* waited syncs by caller (mfws's why) */
    struct { uint64_t key; int fmt; id pso; BOOL tried; } slot[RX_SLOTS];
    RxSurf surf[RX_SURFS];
    uint32_t inplace[RX_INPLACE]; /* BOs that queued work reads in Pi RAM (cleared once the card is idle) */
    int ninplace;                 /* > RX_INPLACE: too many to list */
    uint64_t tick, resident;
    uint64_t logAt, draws, uploads, upBytes, downs, downBytes, drops, evicts, waits, waitTicks, vramTex, v3dTex, stale;
    uint64_t syncs, syncWaits, submits, texCached, texBytes;
    struct { uint32_t handle, va; uint64_t gen, tick; } seen[64]; /* textures read in place, by generation */
    uint64_t texCheckAt, seenTick;
    struct { const char *why; uint64_t n, bytes; } lost[24];  /* writer syncs that forgot a copy's contents */
    struct { uint32_t handle, pitch, rows; uint64_t n, bytes; } lostDst[8];
    /* on by default (/private/tmp/pectin_ws_rx_presentwait turns it and presentDefer off): present's read-all writes back only surfaces that were ever an
     * IOSurface import (others can read those without a sync); the rest stay on the card until a sync asks */
    int presentIos;
    uint64_t presentIosAt, wbIos[2], wbPriv[2], wbKept[2]; /* read-all write-backs: count, bytes */
    /* on by default (see presentIos): when present's read-all wrote nothing back, it doesn't wait for
     * the card's queued work: the command buffer completes once the card is done (rx_take_deferred) */
    int presentDefer;
    uint64_t deferred;
    int noTexCache;          /* textures are always read in place unless /private/tmp/pectin_ws_rx_texcache exists:
                              * an app's surface can change without a new generation (stale Terminal text, round 2) */
    uint64_t throughAt;
    int through;             /* /private/tmp/pectin_ws_rx_through: write each draw back and forget it (diagnostic) */
    uint64_t airDstAt;
    int airDstVram;          /* /private/tmp/pectin_ws_rx_air_vram: AIR draws always into a VRAM copy (A/B) */
} gRx;

static void *rx_open(void *arg) {
    (void)arg;
    void *pool = objc_autoreleasePoolPush();
    id cls = objc_getClass("PectinPolarisDevice");
    if (!cls) {
        dlopen("/Library/GPUBundles/PectinPolaris.bundle/Contents/MacOS/PectinPolaris", 2 /* RTLD_NOW */);
        cls = objc_getClass("PectinPolarisDevice");
    }
    void *m = IOServiceMatching("PectinPolarisAccelerator");
    const mach_port_t svc = m ? IOServiceGetMatchingService(0u, m) : 0u;
    id dev = nil;
    if (cls && svc)
        dev = ((id (*)(id, SEL, mach_port_t, uint64_t))objc_msgSend)(
            ((id (*)(id, SEL))objc_msgSend)(cls, @selector(alloc)), @selector(initWithAcceleratorPort:options:), svc,
            RX_DEVICE_OPTS);
    id q = dev ? ((id (*)(id, SEL))objc_msgSend)(dev, @selector(newCommandQueue)) : nil;
    const BOOL ok = dev && q &&
                    ((BOOL (*)(id, SEL, SEL))objc_msgSend)(dev, @selector(respondsToSelector:),
                                                          @selector(newPectinCompositorPipelineWithKey:format:error:));
    if (ok) {
        gRx.dev = dev; gRx.queue = q;
    }
    mfws_rx_logf("mfws: RX 580 compositor %s (class %s, accelerator %s)", ok ? "ready" : "NOT available",
                 cls ? "found" : "missing", svc ? "found" : "missing");
    __atomic_store_n(&gRx.state, ok ? 2 : 3, __ATOMIC_RELEASE);
    objc_autoreleasePoolPop(pool);
    return 0;
}

static id rx_pipeline(uint64_t key, int fmt) {
    const unsigned h = (unsigned)((key * 0x9e3779b97f4a7c15ull) >> 40) ^ (unsigned)fmt * 0x9e37u;
    for (unsigned i = 0; i < RX_SLOTS; i++) {
        unsigned s = (h + i) % RX_SLOTS;
        if (gRx.slot[s].tried && gRx.slot[s].key == key && gRx.slot[s].fmt == fmt) return gRx.slot[s].pso;
        if (!gRx.slot[s].tried) {
            id err = nil;
            id pso = ((id (*)(id, SEL, uint64_t, int, id *))objc_msgSend)(
                gRx.dev, @selector(newPectinCompositorPipelineWithKey:format:error:), key, fmt, &err);
            gRx.slot[s].key = key; gRx.slot[s].fmt = fmt; gRx.slot[s].pso = pso; gRx.slot[s].tried = YES;
            mfws_rx_logf("mfws: RX kernel %016llx fmt 0x%x: %s", (unsigned long long)key, fmt, pso ? "compiled" : "declined");
            return pso;
        }
    }
    return nil; /* table full: the V3D keeps the rest */
}

/* Everything queued so far has finished; what was kept for it goes (released while the card is idle, so
 * nothing waits in -dealloc). */
static void rx_submit(void);
static void rxj_note_cb(id cb);
#define rx_wait() rx_wait_at(__LINE__)
static void rx_wait_at(int line) {
    rx_submit();
    if (gRx.last) {
        const uint64_t t0 = mach_absolute_time();
        ((void (*)(id, SEL))objc_msgSend)(gRx.last, @selector(waitUntilCompleted));
        const uint64_t dt = mach_absolute_time() - t0;
        gRx.waits++;
        gRx.waitTicks += dt;
        gRx.last = nil;
        int k = 0;
        while (k < 15 && gRx.waitAt[k].line && gRx.waitAt[k].line != line) k++;
        gRx.waitAt[k].line = line; gRx.waitAt[k].n++; gRx.waitAt[k].ticks += dt;
    }
    for (int i = 0; i < gRx.nkeep; i++) ((void (*)(id, SEL))objc_msgSend)(gRx.keep[i], @selector(release));
    gRx.nkeep = 0;
    gRx.ninplace = 0;
}

static void rx_inplace_add(uint32_t handle) {
    for (int i = 0; i < gRx.ninplace && i < RX_INPLACE; i++)
        if (gRx.inplace[i] == handle) return;
    if (gRx.ninplace < RX_INPLACE) gRx.inplace[gRx.ninplace] = handle;
    if (gRx.ninplace <= RX_INPLACE) gRx.ninplace++;
}

static BOOL rx_inplace_has(uint32_t handle) {
    if (gRx.ninplace > RX_INPLACE) return YES;
    for (int i = 0; i < gRx.ninplace; i++)
        if (gRx.inplace[i] == handle) return YES;
    return NO;
}

/* Full keep list: release what finished command buffers used, without waiting (one queue, in order). */
static BOOL rx_keep_trim(void) {
    static int hasFence = -1; /* PectinPolaris before the scanout round has no -pectinFence: wait as before */
    if (hasFence < 0 && gRx.last)
        hasFence = ((BOOL (*)(id, SEL, SEL))objc_msgSend)(gRx.last, @selector(respondsToSelector:), @selector(pectinFence));
    if (hasFence <= 0) return NO;
    int k = -1;
    for (int i = gRx.nkeep - 1; i >= 0 && k < 0; i--)
        if (gRx.keepCb[i] && !((uint32_t (*)(id, SEL))objc_msgSend)(gRx.keep[i], @selector(pectinFence))) k = i;
    if (k < 0) return NO;
    if (gRx.keep[k] == gRx.last) { gRx.last = nil; gRx.ninplace = 0; } /* the card is idle */
    for (int i = 0; i <= k; i++) ((void (*)(id, SEL))objc_msgSend)(gRx.keep[i], @selector(release));
    gRx.nkeep -= k + 1;
    __builtin_memmove(gRx.keep, gRx.keep + k + 1, (size_t)gRx.nkeep * sizeof(id));
    __builtin_memmove(gRx.keepCb, gRx.keepCb + k + 1, (size_t)gRx.nkeep);
    gRx.trims++;
    return YES;
}

/* Keep an object (owned: +1) until the card is done with it. */
static void rx_keep_as(id o, uint8_t cb) {
    if (gRx.nkeep == RX_KEEP && !rx_keep_trim()) { gRx.trimWaits++; rx_wait(); }
    gRx.keepCb[gRx.nkeep] = cb;
    gRx.keep[gRx.nkeep++] = o;
}
static void rx_keep(id o) { rx_keep_as(o, 0); }

/* At the start of a hook (nothing of this call kept yet): a long keep list holds that many VRAM blocks, and the kernel
 * has 1024 for every client together; with presents that don't wait (presentdefer) it filled and draws/writebacks
 * were refused (VS-19). Trim what the card finished, else wait for it. */
static void rx_keep_room(void) {
    if (gRx.nkeep < RX_KEEP_SOFT) return;
    rx_keep_trim();
    if (gRx.nkeep < RX_KEEP_SOFT) return;
    gRx.roomWaits++;
    rx_wait();
}

/* The dispatches queued so far go to the card as one submission (no wait). */
static void rx_submit(void) {
    if (!gRx.cb) return;
    id cb = gRx.cb, e = gRx.enc;
    gRx.cb = gRx.enc = nil;
    gRx.ndisp = 0;
    ((void (*)(id, SEL))objc_msgSend)(e, @selector(endEncoding));
    ((void (*)(id, SEL))objc_msgSend)(e, @selector(release));
    ((void (*)(id, SEL))objc_msgSend)(cb, @selector(commit));
    rx_keep_as(cb, 1); /* the reference taken in rx_encoder */
    gRx.last = cb;
    gRx.submits++;
    rxj_note_cb(cb);
}

/* The open compute encoder (dispatches in it run one after another), started if needed. */
static id rx_encoder(void) {
    if (gRx.enc) return gRx.enc;
    id cb = ((id (*)(id, SEL))objc_msgSend)(gRx.queue, @selector(commandBuffer));
    id e = cb ? ((id (*)(id, SEL))objc_msgSend)(cb, @selector(computeCommandEncoder)) : nil;
    if (!e) return nil;
    gRx.cb = ((id (*)(id, SEL))objc_msgSend)(cb, @selector(retain));
    gRx.enc = ((id (*)(id, SEL))objc_msgSend)(e, @selector(retain));
    return e;
}

/* After each dispatch: a long batch goes to the card without waiting for a sync. */
static void rx_dispatched(void) {
    if (++gRx.ndisp >= RX_BATCH) rx_submit();
}

/* A small shared buffer holding bytes (one upload with the command buffer); kept until the card is idle. */
static id rx_bytes(const void *a, uint32_t na, const void *b, uint32_t nb, uint32_t *b_off) {
    const uint32_t off = (na + 255u) & ~255u;
    id buf = ((id (*)(id, SEL, NSUInteger, NSUInteger))objc_msgSend)(gRx.dev, @selector(newBufferWithLength:options:),
                                                                    (NSUInteger)(off + (nb ? nb : 16u)), 0);
    if (!buf) { gRx.allocFail++; return nil; }
    uint8_t *p = ((void *(*)(id, SEL))objc_msgSend)(buf, @selector(contents));
    memcpy(p, a, na);
    if (nb) memcpy(p + off, b, nb);
    if (b_off) *b_off = off;
    rx_keep(buf);
    return buf;
}

static void rx_set(id e, id buf, NSUInteger off, NSUInteger slot) {
    ((void (*)(id, SEL, id, NSUInteger, NSUInteger))objc_msgSend)(e, @selector(setBuffer:offset:atIndex:), buf, off, slot);
}

static void rx_dispatch(id e, id pso, uint32_t gx, uint32_t gy) {
    ((void (*)(id, SEL, id))objc_msgSend)(e, @selector(setComputePipelineState:), pso);
    const MTLSize grid = { gx, gy, 1 }, tg = { 64, 1, 1 };
    ((void (*)(id, SEL, MTLSize, MTLSize))objc_msgSend)(e, @selector(dispatchThreadgroups:threadsPerThreadgroup:), grid, tg);
}

/* Copy rows [y0, y1), bytes [x0, x1) of each, between the V3D surface and its VRAM copy (queued). */
static BOOL rx_copy(RxSurf *s, BOOL in, uint32_t x0, uint32_t x1, uint32_t y0, uint32_t y1) {
    id pso = rx_pipeline(in ? RX_KEY_COPY_IN : RX_KEY_COPY_OUT, 0);
    x0 &= ~15u;
    x1 = (x1 + 15u) & ~15u;
    if (x1 > s->pitch) x1 = s->pitch;
    if (y1 > s->rows) y1 = s->rows;
    if (!pso) return NO;
    if (x1 <= x0 || y1 <= y0) return YES;
    struct mfws_rx_header hh, *h = &hh;
    memset(h, 0, sizeof(*h));
    h->ox = (int32_t)x0; h->oy = (int32_t)y0;
    h->clip[0] = (int32_t)(x1 - x0); h->clip[1] = (int32_t)(y1 - y0);
    h->dst_pitch = (int32_t)s->pitch; h->write_mask = (int32_t)s->pitch;
    h->va[2] = s->va; h->size[2] = s->bytes;
    id hb = rx_bytes(h, sizeof(*h), NULL, 0, NULL);
    id e = hb ? rx_encoder() : nil;
    if (!e) return NO;
    rx_set(e, hb, 0, 0);
    rx_set(e, s->buf, 0, 4);
    rx_dispatch(e, pso, ((x1 - x0) / 16u + 63u) / 64u, y1 - y0);
    rx_dispatched();
    const uint64_t bytes = (uint64_t)(x1 - x0) * (y1 - y0);
    if (in) { gRx.uploads++; gRx.upBytes += bytes; rx_inplace_add(s->handle); }
    else { gRx.downs++; gRx.downBytes += bytes; }
    return YES;
}

static BOOL rx_whole(const RxSurf *s) {
    return s->vx0 == 0 && s->vx1 >= s->pitch && s->vy0 == 0 && s->vy1 >= s->rows;
}

/* The copy holds bytes [x0, x1) of rows [y0, y1) (16-aligned x) afterwards: what it lacks is uploaded. The
 * valid rectangle grows to the bounding box, so only the bands around the old one are copied in. */
static BOOL rx_ensure(RxSurf *s, uint32_t x0, uint32_t x1, uint32_t y0, uint32_t y1) {
    x0 &= ~15u;
    x1 = (x1 + 15u) & ~15u;
    if (x1 > s->pitch) x1 = s->pitch;
    if (y1 > s->rows) y1 = s->rows;
    if (x1 <= x0 || y1 <= y0) return YES;
    if (s->vx1 <= s->vx0 || s->vy1 <= s->vy0) {
        if (!rx_copy(s, YES, x0, x1, y0, y1)) return NO;
        s->vx0 = x0; s->vx1 = x1; s->vy0 = y0; s->vy1 = y1;
        return YES;
    }
    if (x0 >= s->vx0 && x1 <= s->vx1 && y0 >= s->vy0 && y1 <= s->vy1) return YES;
    const uint32_t nx0 = x0 < s->vx0 ? x0 : s->vx0, nx1 = x1 > s->vx1 ? x1 : s->vx1;
    const uint32_t ny0 = y0 < s->vy0 ? y0 : s->vy0, ny1 = y1 > s->vy1 ? y1 : s->vy1;
    BOOL ok = YES;
    if (ny0 < s->vy0) ok &= rx_copy(s, YES, nx0, nx1, ny0, s->vy0);           /* above */
    if (ny1 > s->vy1) ok &= rx_copy(s, YES, nx0, nx1, s->vy1, ny1);           /* below */
    if (nx0 < s->vx0) ok &= rx_copy(s, YES, nx0, s->vx0, s->vy0, s->vy1);     /* left */
    if (nx1 > s->vx1) ok &= rx_copy(s, YES, s->vx1, nx1, s->vy0, s->vy1);     /* right */
    s->vx0 = nx0; s->vx1 = nx1; s->vy0 = ny0; s->vy1 = ny1;
    return ok;
}

/* Its changed rows go back to Pi RAM (queued). */
/* The card's changes go back to Pi RAM (queued). A copy that can't be queued (no VRAM block for its header) is retried
 * once the card is idle; if that fails too the copy stays dirty rather than its pixels being lost (VS-19 corruption). */
static BOOL rx_writeback(RxSurf *s) {
    if (!s->buf || !s->dirty) { s->dirty = 0; return YES; }
    if (!rx_copy(s, NO, s->x0, s->x1, s->y0, s->y1)) {
        rx_wait();
        if (!rx_copy(s, NO, s->x0, s->x1, s->y0, s->y1)) { gRx.wbFail++; return NO; }
    }
    s->dirty = 0;
    return YES;
}

/* Forget the VRAM copy; the caller has waited for the card. */
static void rx_free(RxSurf *s) {
    if (s->buf) {
        ((void (*)(id, SEL))objc_msgSend)(s->buf, @selector(release));
        gRx.resident -= s->bytes;
    }
    memset(s, 0, sizeof(*s));
}

static RxSurf *rx_find(uint32_t handle, uint32_t va) {
    for (int i = 0; i < RX_SURFS; i++)
        if (gRx.surf[i].buf && gRx.surf[i].handle == handle && gRx.surf[i].va == va) return &gRx.surf[i];
    return NULL;
}

static RxSurf *rx_containing(uint32_t handle, uint32_t va) {
    for (int i = 0; i < RX_SURFS; i++) {
        RxSurf *s = &gRx.surf[i];
        if (s->buf && s->handle == handle && va >= s->va && va - s->va < s->bytes) return s;
    }
    return NULL;
}

/* Would rx_dest copy anything from Pi RAM for 'need'? (Then CPU writes have to reach RAM first.) */
static BOOL rx_dest_uploads(uint32_t handle, uint32_t va, uint32_t pitch, uint32_t rows, uint64_t gen, const uint32_t need[4]) {
    const RxSurf *s = rx_find(handle, va);
    if (!s || s->tex || s->pitch != pitch || s->rows != rows) return YES;
    if (!s->dirty && (s->awaiting || !gen || s->gen != gen)) return YES;
    const uint32_t x0 = need[0] & ~15u, x1 = (need[1] + 15u) & ~15u;
    return !(x0 >= s->vx0 && (x1 <= s->vx1 || s->vx1 >= s->pitch) && need[2] >= s->vy0 && (need[3] <= s->vy1 || s->vy1 >= s->rows));
}

/* A VRAM copy of the destination that holds 'need' (bytes x0, x1, rows y0, y1). */
static RxSurf *rx_dest(uint32_t handle, uint32_t va, uint32_t pitch, uint32_t rows, uint64_t gen, const uint32_t keep[2],
                       const uint32_t need[4]) {
    RxSurf *s = rx_find(handle, va);
    if (s && (s->pitch != pitch || s->rows != rows)) { /* the BO now holds another surface */
        if (!rx_writeback(s)) return NULL;
        rx_wait();
        rx_free(s);
        s = NULL;
    }
    /* current: changes not yet written back (anything else writing it asks for them first), or the
     * generation the copy was made at */
    if (s && !s->dirty && (s->awaiting || !gen || s->gen != gen)) {
        gRx.stale += s->vx1 > s->vx0;
        s->vx0 = s->vx1 = s->vy0 = s->vy1 = 0;
        s->awaiting = 0;
        s->gen = gen;
    }
    if (s) {
        s->tex = 0;
        if (!rx_ensure(s, need[0], need[1], need[2], need[3])) { rx_wait(); rx_free(s); return NULL; }
        return s;
    }
    if ((va & 15u) || (pitch & 15u) || !pitch || !rows) return NULL;
    const uint64_t bytes = (uint64_t)pitch * rows;
    if (bytes > RX_VRAM_BUDGET / 4) return NULL;
    /* room: evict the least recently used copies (never one this draw reads) */
    for (;;) {
        RxSurf *slot = NULL, *lru = NULL;
        for (int i = 0; i < RX_SURFS; i++) {
            RxSurf *c = &gRx.surf[i];
            if (!c->buf) { if (!slot) slot = c; continue; }
            if ((keep[0] && c->handle == keep[0]) || (keep[1] && c->handle == keep[1])) continue;
            if (!lru || c->used < lru->used) lru = c;
        }
        if (slot && gRx.resident + bytes <= RX_VRAM_BUDGET) { s = slot; break; }
        if (!lru || !rx_writeback(lru)) return NULL;
        rx_wait();
        rx_free(lru);
        gRx.evicts++;
    }
    id buf = ((id (*)(id, SEL, NSUInteger, NSUInteger))objc_msgSend)(gRx.dev, @selector(newBufferWithLength:options:),
                                                                    (NSUInteger)bytes, RX_PRIVATE);
    if (!buf) return NULL;
    s->handle = handle; s->va = va; s->pitch = pitch; s->rows = rows; s->bytes = (uint32_t)bytes; s->buf = buf;
    s->gen = gen;
    gRx.resident += bytes;
    if (!rx_ensure(s, need[0], need[1], need[2], need[3])) {
        rx_wait();
        rx_free(s);
        return NULL;
    }
    return s;
}

/* A texture the card reads in place: the second time it is read at the same content generation it is
 * uploaded whole, and later draws read it from VRAM until its generation changes (a window that moves
 * crosses PCIe once). bytes: what the binding can reach from va (the rest of its BO). */
static RxSurf *rx_texcache(uint32_t handle, uint32_t va, uint32_t bytes, uint64_t gen, const uint32_t keep[2]) {
    const uint64_t now = mach_absolute_time();
    if (now - gRx.texCheckAt > 27000000ull) { /* ~0.5 s */
        gRx.texCheckAt = now;
        const int fd = open("/private/tmp/pectin_ws_rx_texcache", 0);
        if (fd >= 0) close(fd);
        if ((fd < 0) != gRx.noTexCache) mfws_rx_logf("mfws: RX texture cache %s", fd >= 0 ? "on" : "off");
        gRx.noTexCache = fd < 0;
    }
    if (gRx.noTexCache || !gen || !handle || (va & 15u) || bytes < 4096u || bytes > (32u << 20)) return NULL;
    int hit = -1, old = 0;
    for (int i = 0; i < 64; i++) {
        if (gRx.seen[i].handle == handle && gRx.seen[i].va == va) { hit = i; break; }
        if (gRx.seen[i].tick < gRx.seen[old].tick) old = i;
    }
    if (hit < 0 || gRx.seen[hit].gen != gen) {
        const int k = hit < 0 ? old : hit;
        gRx.seen[k].handle = handle; gRx.seen[k].va = va; gRx.seen[k].gen = gen; gRx.seen[k].tick = ++gRx.seenTick;
        return NULL;
    }
    gRx.seen[hit].tick = ++gRx.seenTick;
    uint32_t pitch = 4096;
    while (pitch > 16 && bytes % pitch) pitch >>= 1;
    if (bytes % pitch) return NULL;
    const uint32_t rows = bytes / pitch;
    RxSurf *s = rx_find(handle, va);
    if (s && (!s->tex || s->pitch != pitch || s->rows != rows || s->dirty)) return NULL;
    if (!s) {
        /* room, as for destinations */
        for (;;) {
            RxSurf *slot = NULL, *lru = NULL;
            for (int i = 0; i < RX_SURFS; i++) {
                RxSurf *c = &gRx.surf[i];
                if (!c->buf) { if (!slot) slot = c; continue; }
                if ((keep[0] && c->handle == keep[0]) || (keep[1] && c->handle == keep[1]) || c->used == gRx.tick) continue;
                if (!lru || c->used < lru->used) lru = c;
            }
            if (slot && gRx.resident + bytes <= RX_VRAM_BUDGET) { s = slot; break; }
            if (!lru || !rx_writeback(lru)) return NULL;
            rx_wait();
            rx_free(lru);
            gRx.evicts++;
        }
        id buf = ((id (*)(id, SEL, NSUInteger, NSUInteger))objc_msgSend)(gRx.dev, @selector(newBufferWithLength:options:),
                                                                        (NSUInteger)bytes, RX_PRIVATE);
        if (!buf) return NULL;
        s->handle = handle; s->va = va; s->pitch = pitch; s->rows = rows; s->bytes = bytes; s->buf = buf; s->tex = 1;
        gRx.resident += bytes;
    }
    s->vx0 = s->vx1 = s->vy0 = s->vy1 = 0;
    if (!rx_ensure(s, 0, pitch, 0, rows)) { rx_wait(); rx_free(s); return NULL; }
    s->gen = gen;
    s->awaiting = 0;
    gRx.texCached++;
    gRx.texBytes += bytes;
    return s;
}

/* AIR draws on the card (below) */
static struct { uint64_t draws, declined, compiling, failed, vbytes, dstInPlace, mirBytes, compileWaits; double compileWaitMs; uint64_t mirKind[4][2]; uint32_t mirMax[4]; int wholeVb; uint64_t wholeVbAt; } gRxAir;

static void rx_log(void) {
    const uint64_t now = mach_absolute_time();
    if (now - gRx.logAt < 270000000ull) return; /* ~5 s at the Pi's 54 MHz timebase */
    if (gRx.logAt)
        mfws_rx_logf("rx vram: %llu draws, textures %llu from VRAM %llu in place, %llu uploads %.1f MB (%llu stale), "
                     "%llu writebacks %.1f MB, %llu drops, %llu evictions, %.0f MB resident, %llu waits %.1f ms, "
                     "%llu of %llu syncs waited, %llu submissions, %llu textures cached %.1f MB",
                     (unsigned long long)gRx.draws, (unsigned long long)gRx.vramTex, (unsigned long long)gRx.v3dTex,
                     (unsigned long long)gRx.uploads, gRx.upBytes / 1e6, (unsigned long long)gRx.stale,
                     (unsigned long long)gRx.downs,
                     gRx.downBytes / 1e6, (unsigned long long)gRx.drops, (unsigned long long)gRx.evicts,
                     gRx.resident / 1e6, (unsigned long long)gRx.waits, rx_ms(gRx.waitTicks),
                     (unsigned long long)gRx.syncWaits, (unsigned long long)gRx.syncs,
                     (unsigned long long)gRx.submits, (unsigned long long)gRx.texCached, gRx.texBytes / 1e6);
    if (gRx.logAt && (gRx.allocFail || gRx.wbFail || gRx.roomWaits))
        mfws_rx_logf("rx vram: %llu card allocations refused, %llu writebacks failed (kept dirty), %llu waits for keep room",
                     (unsigned long long)gRx.allocFail, (unsigned long long)gRx.wbFail, (unsigned long long)gRx.roomWaits);
    if (gRx.logAt && (gRx.trims || gRx.trimWaits))
        mfws_rx_logf("rx vram: keep list trimmed %llu times, %llu full waits", (unsigned long long)gRx.trims,
                     (unsigned long long)gRx.trimWaits);
    if (gRx.logAt && gRx.waitAt[0].line) {
        char line[2048];
        int at = snprintf(line, sizeof(line), "rx waits at (polaris_rx.inc line: n ms):");
        for (int k = 0; k < 16 && gRx.waitAt[k].line && at < (int)sizeof(line) - 60; k++)
            at += snprintf(line + at, sizeof(line) - at, " %d: %llu %.1f;", gRx.waitAt[k].line,
                           (unsigned long long)gRx.waitAt[k].n, rx_ms(gRx.waitAt[k].ticks));
        if (gRx.syncWait[0].why) at += snprintf(line + at, sizeof(line) - at, " syncs waited by:");
        for (int k = 0; k < 16 && gRx.syncWait[k].why && at < (int)sizeof(line) - 90; k++)
            at += snprintf(line + at, sizeof(line) - at, " [%s] %llu %.1f ms (%llu without writeback);",
                           gRx.syncWait[k].why, (unsigned long long)gRx.syncWait[k].n, rx_ms(gRx.syncWait[k].ticks),
                           (unsigned long long)gRx.syncWait[k].noWb);
        if (gRx.failAt[0].line) at += snprintf(line + at, sizeof(line) - at, " draws refused at line:");
        for (int k = 0; k < 16 && gRx.failAt[k].line && at < (int)sizeof(line) - 40; k++)
            at += snprintf(line + at, sizeof(line) - at, " %d: %llu;", gRx.failAt[k].line, (unsigned long long)gRx.failAt[k].n);
        mfws_rx_logf("%s", line);
    }
    if (gRx.logAt && (gRxAir.draws || gRxAir.compiling || gRxAir.declined))
        mfws_rx_logf("rx air: %llu AIR draws on the RX 580 (%llu in place), %llu waited for a compile, %llu declined, "
                     "%.1f MB vertex data copied, %.1f MB brought up to date in Pi RAM",
                     (unsigned long long)gRxAir.draws, (unsigned long long)gRxAir.dstInPlace,
                     (unsigned long long)gRxAir.compiling, (unsigned long long)gRxAir.declined, gRxAir.vbytes / 1e6,
                     gRxAir.mirBytes / 1e6);
    if (gRx.logAt && gRxAir.compileWaits)
        mfws_rx_logf("rx air: %llu draws waited %.1f ms for their kernels' compiles", (unsigned long long)gRxAir.compileWaits,
                     gRxAir.compileWaitMs);
    if (gRx.logAt && gRxAir.mirBytes)
        mfws_rx_logf("rx air mirrors: vertex range %llu %.1f MB (max %u B), function size %llu %.1f MB (max %u B), "
                     "rest of binding %llu %.1f MB (max %u B), vertex elements %llu %.1f MB (max %u B)",
                     (unsigned long long)gRxAir.mirKind[0][0], gRxAir.mirKind[0][1] / 1e6, gRxAir.mirMax[0],
                     (unsigned long long)gRxAir.mirKind[1][0], gRxAir.mirKind[1][1] / 1e6, gRxAir.mirMax[1],
                     (unsigned long long)gRxAir.mirKind[2][0], gRxAir.mirKind[2][1] / 1e6, gRxAir.mirMax[2],
                     (unsigned long long)gRxAir.mirKind[3][0], gRxAir.mirKind[3][1] / 1e6, gRxAir.mirMax[3]);
    if (gRx.logAt) {
        char line[3072];
        int at = snprintf(line, sizeof(line), "rx lost by:");
        for (int k = 0; k < 24 && gRx.lost[k].why && at < (int)sizeof(line) - 100; k++)
            at += snprintf(line + at, sizeof(line) - at, " [%s] %llu %.1f MB;", gRx.lost[k].why,
                           (unsigned long long)gRx.lost[k].n, gRx.lost[k].bytes / 1e6);
        mfws_rx_logf("%s", line);
        at = snprintf(line, sizeof(line), "rx lost on:");
        for (int i = 0; i < 8 && at < (int)sizeof(line) - 80; i++)
            if (gRx.lostDst[i].n)
                at += snprintf(line + at, sizeof(line) - at, " bo %u %ux%u: %llu %.1f MB;", gRx.lostDst[i].handle,
                               gRx.lostDst[i].pitch, gRx.lostDst[i].rows, (unsigned long long)gRx.lostDst[i].n,
                               gRx.lostDst[i].bytes / 1e6);
        mfws_rx_logf("%s", line);
        mfws_rx_logf("rx read-all: IOSurfaces %llu %.1f MB, private %llu %.1f MB written back; private %llu %.1f MB "
                     "left on the card (presentios); %llu presents completed later (presentdefer)",
                     (unsigned long long)gRx.wbIos[0], gRx.wbIos[1] / 1e6,
                     (unsigned long long)gRx.wbPriv[0], gRx.wbPriv[1] / 1e6, (unsigned long long)gRx.wbKept[0],
                     gRx.wbKept[1] / 1e6, (unsigned long long)gRx.deferred);
        at = snprintf(line, sizeof(line), "rx read-all wrote back:");
        for (int i = 0; i < 8 && at < (int)sizeof(line) - 80; i++)
            if (gRx.presentWb[i].n)
                at += snprintf(line + at, sizeof(line) - at, " bo %u %ux%u: %llu %.1f MB;", gRx.presentWb[i].handle,
                               gRx.presentWb[i].pitch, gRx.presentWb[i].rows, (unsigned long long)gRx.presentWb[i].n,
                               gRx.presentWb[i].bytes / 1e6);
        mfws_rx_logf("%s", line);
    }
    gRx.logAt = now;
}

static int rx_fail_at(int line) {
    int k = 0;
    while (k < 15 && gRx.failAt[k].line && gRx.failAt[k].line != line) k++;
    gRx.failAt[k].line = line; gRx.failAt[k].n++;
    return 0;
}

static void rx_draw_unhold(id sb[2]) {
    for (int i = 0; i < 2; i++) if (sb[i]) ((void (*)(id, SEL))objc_msgSend)(sb[i], @selector(release));
}

static int rx_draw(const struct mfws_rx_draw *r) {
    const struct mfws_rx_header *rh = r->rec;
    rx_keep_room();
    if (r->rec_bytes > RX_REC_BYTES || r->param_bytes > (64u << 10) || !r->groups_x || !r->groups_y) return rx_fail_at(__LINE__);
    const uint32_t keep[2] = { r->handle[0], r->handle[1] };
    /* the rows and bytes this draw may read (blending) and change */
    const uint32_t bpp = r->dst_fmt == MFWS_FMT_RGBA16F ? 8u : 4u;
    int32_t ex = rh->ox + (int32_t)r->groups_x * 8, ey = rh->oy + (int32_t)r->groups_y * 8;
    if (ex > rh->clip[2]) ex = rh->clip[2];
    if (ey > rh->clip[3]) ey = rh->clip[3];
    if (ex <= rh->ox || ey <= rh->oy || rh->ox < 0 || rh->oy < 0) return rx_fail_at(__LINE__);
    const uint32_t x0 = (uint32_t)rh->ox * bpp, x1 = (uint32_t)ex * bpp, y0 = (uint32_t)rh->oy, y1 = (uint32_t)ey;
    const uint32_t need[4] = { x0, x1, y0, y1 };
    RxSurf *d = rx_dest(r->handle[2], rh->va[2], (uint32_t)rh->dst_pitch, r->dst_rows, r->gen[2], keep, need);
    if (!d) return rx_fail_at(__LINE__);
    d->used = ++gRx.tick;
    RxSurf *t[2] = { NULL, NULL };
    id sb[2] = { nil, nil };   /* staged textures copied with the draw */
    int fmt = r->dst_fmt;
    for (int i = 0; i < 2; i++) {
        if (r->stage[i] && r->stage_bytes[i]) {
            sb[i] = rx_bytes(r->stage[i], r->stage_bytes[i], NULL, 0, NULL);
            if (!sb[i]) { rx_draw_unhold(sb); return rx_fail_at(__LINE__); }
            /* our own reference: a wait below (writeback of the other texture) releases the keep list */
            ((void (*)(id, SEL))objc_msgSend)(sb[i], @selector(retain));
            gRx.vramTex++;
            continue;
        }
        if (r->handle[i]) t[i] = rx_containing(r->handle[i], rh->va[i]);
        /* the VRAM copy if it is whole and current (as for destinations); else the surface in place, once
         * changes only the copy has are back in Pi RAM */
        if (t[i] && !t[i]->dirty && (t[i]->awaiting || !r->gen[i] || t[i]->gen != r->gen[i])) t[i] = NULL;
        /* a partial copy with the card's own changes: the rest comes up (queued) rather than the changes going
         * back with a wait for the card (VS-7: 3710 waits, 2.7 s here), as for AIR textures (rx_air_tex_copy) */
        if (t[i] && !rx_whole(t[i]) && t[i]->dirty && !t[i]->tex && t[i]->va == rh->va[i]) {
            mfws_rx_cache_sync(t[i]->handle);
            if (!rx_ensure(t[i], 0, t[i]->pitch, 0, t[i]->rows)) { rx_writeback(t[i]); rx_wait(); t[i] = NULL; }
        }
        if (t[i] && !rx_whole(t[i])) {
            if (t[i]->dirty) { rx_writeback(t[i]); rx_wait(); }
            t[i] = NULL;
        }
        if (!t[i] && r->handle[i]) t[i] = rx_texcache(r->handle[i], rh->va[i], rh->size[i], r->gen[i], keep);
        if (t[i]) { t[i]->used = gRx.tick; gRx.vramTex++; }
        else if (r->handle[i]) {
            fmt |= i ? RX_FMT_V3D_TEX1 : RX_FMT_V3D_TEX0;
            gRx.v3dTex++;
            rx_inplace_add(r->handle[i]);
        }
    }
    id pso = rx_pipeline(r->key, fmt);
    if (!pso) { rx_draw_unhold(sb); return rx_fail_at(__LINE__); }
    uint32_t pa = 0;
    id rb = rx_bytes(r->rec, r->rec_bytes, r->params, r->param_bytes, &pa);
    id e = rb ? rx_encoder() : nil;
    if (!e) { rx_draw_unhold(sb); return rx_fail_at(__LINE__); }
    rx_set(e, rb, 0, 0);
    rx_set(e, rb, pa, 1);
    for (int i = 0; i < 2; i++)
        if (sb[i]) rx_set(e, sb[i], 0, 2 + i);
        else if (t[i]) rx_set(e, t[i]->buf, rh->va[i] - t[i]->va, 2 + i);
    rx_set(e, d->buf, 0, 4);
    rx_dispatch(e, pso, r->groups_x, r->groups_y);
    for (int i = 0; i < 2; i++) if (sb[i]) rx_keep(sb[i]); /* our reference, until the card is idle */
    rx_dispatched();
    if (!d->dirty) { d->x0 = x0; d->x1 = x1; d->y0 = y0; d->y1 = y1; d->dirty = 1; }
    else {
        if (x0 < d->x0) d->x0 = x0;
        if (x1 > d->x1) d->x1 = x1;
        if (y0 < d->y0) d->y0 = y0;
        if (y1 > d->y1) d->y1 = y1;
    }
    d->awaiting = 1; /* its generation changes now: MFWS_RX_NOTE brings the new one */
    const uint64_t now = mach_absolute_time();
    if (now - gRx.throughAt > 27000000ull) { /* ~0.5 s */
        gRx.throughAt = now;
        const int fd = open("/private/tmp/pectin_ws_rx_through", 0);
        if (fd >= 0) close(fd);
        if ((fd >= 0) != gRx.through) mfws_rx_logf("mfws: RX write-through %s", fd >= 0 ? "on" : "off");
        gRx.through = fd >= 0;
    }
    if (gRx.through) {
        rx_writeback(d);
        rx_wait();
        d->vx0 = d->vx1 = d->vy0 = d->vy1 = 0;
        d->gen = 0;
        d->awaiting = 0;
    }
    gRx.draws++;
    rx_log();
    return 1;
}

/* statistics: a writer sync forgot what copy s held */
static void rx_lost(const char *why, const RxSurf *s) {
    const uint64_t b = (uint64_t)(s->vx1 - s->vx0) * (s->vy1 - s->vy0);
    if (!why) why = "?";
    int k = 0;
    while (k < 24 && gRx.lost[k].why && strcmp(gRx.lost[k].why, why)) k++;
    if (k < 24) { gRx.lost[k].why = why; gRx.lost[k].n++; gRx.lost[k].bytes += b; }
    int j = -1, least = 0;
    for (int i = 0; i < 8; i++) {
        if (gRx.lostDst[i].n && gRx.lostDst[i].handle == s->handle) { j = i; break; }
        if (gRx.lostDst[i].bytes < gRx.lostDst[least].bytes) least = i;
    }
    if (j < 0) { j = least; memset(&gRx.lostDst[j], 0, sizeof(gRx.lostDst[j])); gRx.lostDst[j].handle = s->handle; }
    gRx.lostDst[j].pitch = s->pitch; gRx.lostDst[j].rows = s->rows;
    gRx.lostDst[j].n++; gRx.lostDst[j].bytes += b;
}

/* The card's command buffer a deferred read-all left for this thread's present (rx_take_deferred). */
static __thread id tRxDeferred;
static int rx_present_defer_wanted(void) { return __atomic_load_n(&gRx.presentDefer, __ATOMIC_RELAXED); }
/* Retained, or nil: present waited (or wrote something back) as before. */
static id rx_take_deferred(void) {
    id cb = tRxDeferred;
    tRxDeferred = nil;
    return cb;
}

static void rx_sync(const struct mfws_rx_draw *r) {
    rx_keep_room();
    if (r->nhandles == 0 && r->reads) {
        const uint64_t now = mach_absolute_time();
        if (now - gRx.presentIosAt > 12000000ull) { /* ~0.5 s */
            gRx.presentIosAt = now;
            /* default since VS-21 (776d174: +55% WS frames to the card, p99 28 -> 18.5 ms); this flag = old waits */
            const int fd = open("/private/tmp/pectin_ws_rx_presentwait", 0);
            if (fd >= 0) close(fd);
            const int on = fd < 0;
            if (on != gRx.presentIos)
                mfws_rx_logf("mfws: RX present writes back %s", on ? "IOSurfaces only" : "everything");
            gRx.presentIos = on;
            if (on != gRx.presentDefer)
                mfws_rx_logf("mfws: RX present %s", on ? "completes when the card is done (no wait)" : "waits");
            gRx.presentDefer = on;
        }
    }
    RxSurf *hit[RX_SURFS];
    int n = 0;
    BOOL wait = r->drop || (r->nhandles == 0 && gRx.ninplace > 0), hadDirty = NO;
    for (unsigned k = 0; k < r->nhandles && !wait; k++) wait = r->handles[k] && rx_inplace_has(r->handles[k]);
    for (int i = 0; i < RX_SURFS; i++) {
        RxSurf *s = &gRx.surf[i];
        if (!s->buf) continue;
        BOOL match = r->nhandles == 0;
        for (unsigned k = 0; k < r->nhandles && !match; k++) match = r->handles[k] && r->handles[k] == s->handle;
        if (!match) continue;
        if (r->nhandles == 0 && r->reads && s->scan) continue; /* present's "read all": only the card shows it */
        if (r->nhandles == 0 && r->reads && s->dirty) {
            const uint64_t b = (uint64_t)(s->x1 - s->x0) * (s->y1 - s->y0);
            if (!pectin_handle_was_iosurface(s->handle)) {
                if (gRx.presentIos) { gRx.wbKept[0]++; gRx.wbKept[1] += b; continue; }
                gRx.wbPriv[0]++; gRx.wbPriv[1] += b;
            } else {
                gRx.wbIos[0]++; gRx.wbIos[1] += b;
            }
        }
        wait |= s->dirty;
        hadDirty |= s->dirty;
        if (r->nhandles == 0 && r->reads && s->dirty) {
            int j = -1, least = 0;
            for (int q = 0; q < 8; q++) {
                if (gRx.presentWb[q].n && gRx.presentWb[q].handle == s->handle) { j = q; break; }
                if (gRx.presentWb[q].bytes < gRx.presentWb[least].bytes) least = q;
            }
            if (j < 0) { j = least; memset(&gRx.presentWb[j], 0, sizeof(gRx.presentWb[j])); gRx.presentWb[j].handle = s->handle; }
            gRx.presentWb[j].pitch = s->pitch; gRx.presentWb[j].rows = s->rows; gRx.presentWb[j].n++;
            gRx.presentWb[j].bytes += (uint64_t)(s->x1 - s->x0) * (s->y1 - s->y0);
        }
        rx_writeback(s);
        if (!r->reads && s->vx1 > s->vx0 && s->vy1 > s->vy0) rx_lost(r->why, s);
        if (!r->reads) { /* a writer: Pi RAM changes before the generation does, so the copy holds nothing now */
            s->vx0 = s->vx1 = s->vy0 = s->vy1 = 0;
            s->gen = 0;
            s->awaiting = 0;
        }
        hit[n++] = s;
    }
    gRx.syncs++;
    rx_submit(); /* nothing queued waits for a later sync to start */
    if (!wait) return;
    if (r->reads == 2 && !hadDirty && gRx.last && !tRxDeferred) {
        /* nothing came back to Pi RAM: what present waited for is the card's queued work, which reads surfaces
         * in place that their owners may change once the command buffer completes. It completes later. */
        tRxDeferred = ((id (*)(id, SEL))objc_msgSend)(gRx.last, @selector(retain));
        gRx.deferred++;
        return;
    }
    gRx.syncWaits++;
    const uint64_t t0 = mach_absolute_time();
    rx_wait(); /* the writebacks landed, and the card no longer reads anything the caller is about to change */
    const char *why = r->why ? r->why : (r->reads ? "read ?" : "write ?");
    int k = 0;
    while (k < 15 && gRx.syncWait[k].why && strcmp(gRx.syncWait[k].why, why)) k++;
    gRx.syncWait[k].why = why; gRx.syncWait[k].n++; gRx.syncWait[k].ticks += mach_absolute_time() - t0;
    if (!hadDirty) gRx.syncWait[k].noWb++;
    if (r->drop)
        for (int i = 0; i < n; i++) { rx_free(hit[i]); gRx.drops++; }
}

static void rx_note(const struct mfws_rx_draw *r) {
    for (int i = 0; i < RX_SURFS; i++) {
        RxSurf *s = &gRx.surf[i];
        if (s->buf && s->awaiting && s->handle == r->handle[2]) { s->gen = r->gen[2]; s->awaiting = 0; }
    }
}


/* ------------------------------------------------------------------------------------------------------------ */
/* AIR draws on the card (graphics/polaris/air_polaris.h): a QuartzCore render pipeline's vertex and fragment
 * functions as two compute kernels. Opt-in on top of RX compositing: /private/tmp/pectin_ws_rx_air (mfws.c polls
 * it). Pipelines are translated and their draw kinds compiled on background threads; until a kind is ready its
 * draws stay on the V3D. Vertex data, constants and the index list are copied with the draw; textures are read
 * from their VRAM copy when it is whole and current, else in place by V3D address; the destination is drawn in
 * its VRAM copy (rx_dest, as for mfws draws) when that already holds the box, else in place (rx_air_dst_copy). */
#include "../../windfall/compositor/air_polaris.h"

enum { RX_AIR_VARIANTS = 24 };
typedef struct {
    struct mfrp_pipeline_desc d;   /* a copy: the names and constants below, bitcode from the mapped metallibs */
    char vn[96], fn[96];
    struct mfcs_constants vc, fc;
    id air;                        /* PectinPolarisAirPipeline (+1) */
    struct airp_info info;
    volatile int state;            /* 0 new, 1 translating, 2 ready, -1 failed */
    char why[200];
    int nv;
    struct { struct airp_key key; id vs, fs; volatile int state; } v[RX_AIR_VARIANTS];
} RxAirPipe;

/* What device.m hands over for one draw (struct pointers valid for the call). */
typedef struct {
    void **slot;                         /* the pipeline's RxAirPipe (RvWsAir.rx), made on first use */
    const struct mfrp_pipeline_desc *desc;
    const struct mfrp_draw_state *st;    /* bindings as for mfrp (handle / va / offset), viewport, scissor ... */
    const struct mfrp_draw *dr;
    const uint8_t *buf[2][16];           /* CPU address of each bound buffer's binding (vertex, fragment) */
    uint32_t bufBytes[2][16];            /* and its bytes from there */
    uint32_t bufHandle[2][16], bufVa[2][16]; /* a V3D buffer's BO and V3D address of the binding (0: setBytes:) */
    void *mirBuf[16];                    /* a vertex binding's host buffer whose V3D mirror may be stale */
    uint32_t mirOff[16];                 /* and the binding's offset in it (rv_buf_upload_range) */
    const uint8_t *index;                /* CPU address of the first index */
    uint32_t dstHandle, dstVa, dstPitch, dstRows, dstFmt;
    uint64_t dstGen;
    int32_t box[4];                      /* x0, y0, x1, y1: scissor and target */
    uint64_t texGen[16];
    uint32_t texBytes[16];               /* bytes a texture's binding reaches (levels included) */
    const char *name;                    /* for the log */
} RxAirRec;

static void *rx_air_translate(void *arg) {
    RxAirPipe *p = (RxAirPipe *)arg;
    void *pool = objc_autoreleasePoolPush();
    id err = nil;
    id air = ((id (*)(id, SEL, const void *, id *))objc_msgSend)(gRx.dev, @selector(newPectinAirPipeline:error:), &p->d,
                                                               &err);
    if (air) {
        const void *in = ((const void *(*)(id, SEL, id))objc_msgSend)(gRx.dev, @selector(pectinAirInfo:), air);
        memcpy(&p->info, in, sizeof(p->info));
        p->air = air;
    } else {
        id s = err ? ((id (*)(id, SEL))objc_msgSend)(err, @selector(localizedDescription)) : nil;
        const char *c = s ? ((const char *(*)(id, SEL))objc_msgSend)(s, @selector(UTF8String)) : "?";
        snprintf(p->why, sizeof(p->why), "%s", c ? c : "?");
    }
    mfws_rx_logf("mfws: RX AIR %s + %s: %s%s", p->vn, p->fn, air ? "translated" : "NOT translated: ", air ? "" : p->why);
    __atomic_store_n(&p->state, air ? 2 : -1, __ATOMIC_RELEASE);
    objc_autoreleasePoolPop(pool);
    return 0;
}

static void *rx_air_compile(void *arg) {
    RxAirPipe *p = ((RxAirPipe **)arg)[0];
    const int i = (int)(intptr_t)((void **)arg)[1];
    free(arg);
    void *pool = objc_autoreleasePoolPush();
    id vs = nil, fs = nil, err = nil;
    const uint64_t t0 = mach_absolute_time();
    const BOOL ok = ((BOOL (*)(id, SEL, id, const void *, id *, id *, id *))objc_msgSend)(
        gRx.dev, @selector(pectinAirKernels:key:vertex:fragment:error:), p->air, &p->v[i].key, &vs, &fs, &err);
    if (ok) {
        p->v[i].vs = ((id (*)(id, SEL))objc_msgSend)(vs, @selector(retain));
        p->v[i].fs = ((id (*)(id, SEL))objc_msgSend)(fs, @selector(retain));
    }
    id s = !ok && err ? ((id (*)(id, SEL))objc_msgSend)(err, @selector(localizedDescription)) : nil;
    const char *c = s ? ((const char *(*)(id, SEL))objc_msgSend)(s, @selector(UTF8String)) : "";
    mfws_rx_logf("mfws: RX AIR %s + %s kind %d (dst pf %u, prim %u, idx %u, in place %08x): %s%s (%.0f ms)", p->vn, p->fn, i,
                 p->v[i].key.dst_format, p->v[i].key.primitive, p->v[i].key.index_type, p->v[i].key.in_place,
                 ok ? "compiled" : "declined: ", ok ? "" : (c ? c : "?"), rx_ms(mach_absolute_time() - t0));
    __atomic_store_n(&p->v[i].state, ok ? 2 : -1, __ATOMIC_RELEASE);
    objc_autoreleasePoolPop(pool);
    return 0;
}

static void rx_air_spawn(void *(*fn)(void *), void *arg) {
    uint64_t th;
    if (pthread_create(&th, NULL, fn, arg) != 0) fn(arg);
}

/* The pipeline's state, translation started on first use. NULL while it isn't ready (or can't be). */
static RxAirPipe *rx_air_pipe(const RxAirRec *a) {
    RxAirPipe *p = (RxAirPipe *)*a->slot;
    if (!p) {
        p = (RxAirPipe *)calloc(1, sizeof(RxAirPipe));
        if (!p) return NULL;
        p->d = *a->desc;
        snprintf(p->vn, sizeof(p->vn), "%s", a->desc->vs_name ? a->desc->vs_name : "?");
        snprintf(p->fn, sizeof(p->fn), "%s", a->desc->fs_name ? a->desc->fs_name : "?");
        p->d.vs_name = p->vn;
        p->d.fs_name = p->fn;
        if (a->desc->vs_constants) { p->vc = *a->desc->vs_constants; p->d.vs_constants = &p->vc; }
        if (a->desc->fs_constants) { p->fc = *a->desc->fs_constants; p->d.fs_constants = &p->fc; }
        p->d.vs_linked = p->d.fs_linked = NULL;
        p->d.vs_linked_count = p->d.fs_linked_count = 0;
        p->d.defer_translation = 0;
        p->state = 1;
        *a->slot = p;
        rx_air_spawn(rx_air_translate, p);
        return NULL;
    }
    return __atomic_load_n(&p->state, __ATOMIC_ACQUIRE) == 2 ? p : NULL;
}

/* Where texture t is read: its VRAM copy (whole and current) or NULL: in place. */
static RxSurf *rx_air_tex_copy(const RxAirRec *a, unsigned t) {
    const struct mfcs_texture *tx = &a->st->fs.textures[t];
    RxSurf *s = rx_containing(tx->handle, tx->va + tx->offset);
    if (s && !s->dirty && (s->awaiting || !a->texGen[t] || s->gen != a->texGen[t])) s = NULL;
    /* a partial copy with the card's own changes: the rest comes up (queued) rather than the changes going back to
     * Pi RAM with a wait for the card (round VS-2: rx_wait was a quarter of WindowServer's main thread) */
    if (s && !rx_whole(s) && s->dirty && !s->tex && s->va == tx->va + tx->offset) {
        mfws_rx_cache_sync(s->handle);
        if (!rx_ensure(s, 0, s->pitch, 0, s->rows)) s = NULL;
    }
    if (s && !rx_whole(s)) s = NULL;
    return s;
}

/* The VRAM copy of the destination the draw goes to, or NULL: drawn in place in Pi RAM (by V3D address; only
 * the pixels triangles cover cross PCIe). A copy is used when it holds the card's own changes, or is current and
 * holds the draw's box: uploading a whole desktop surface V3D just drew into for one small draw (round AIR-4:
 * 3 GB up in 90 s) costs more than reading and writing the covered pixels over PCIe. */
static RxSurf *rx_air_dst_copy(const RxAirRec *a, const uint32_t need[4]) {
    RxSurf *s = rx_find(a->dstHandle, a->dstVa);
    if (!s || s->tex || s->pitch != a->dstPitch || s->rows != a->dstRows) return NULL;
    if (s->dirty) return s;
    if (s->awaiting || !a->dstGen || s->gen != a->dstGen) return NULL;
    const uint32_t x0 = need[0] & ~15u, x1 = (need[1] + 15u) & ~15u;
    if (x0 >= s->vx0 && (x1 <= s->vx1 || s->vx1 >= s->pitch) && need[2] >= s->vy0 && need[3] <= s->vy1) return s;
    return NULL;
}

static void rx_air_need(const RxAirRec *a, uint32_t need[4]) {
    const uint32_t bpp = a->dstFmt == 115 ? 8u : 4u;
    need[0] = (uint32_t)a->box[0] * bpp; need[1] = (uint32_t)a->box[2] * bpp;
    need[2] = (uint32_t)a->box[1]; need[3] = (uint32_t)a->box[3];
}

/* The draw kind (struct airp_key) of a record. 0: not a kind the card takes. */
static int rx_air_key(const RxAirRec *a, const RxAirPipe *p, struct airp_key *k) {
    const struct mfrp_draw *dr = a->dr;
    memset(k, 0, sizeof(*k));
    if ((dr->primitive != 3 && dr->primitive != 4) || dr->instance_count > 1 || dr->base_instance) return 0;
    if (a->dstFmt != 115 && a->dstFmt != 80 && a->dstFmt != 70) return 0;
    k->primitive = dr->primitive;
    k->index_type = dr->indexed ? (dr->index_type ? 2 : 1) : 0;
    k->dst_format = a->dstFmt;
    if ((p->info.vs_buffers >> 16) || (p->info.fs_buffers >> AIRP_SLOT_TEX0)) return 0;   /* device.m binds 16 */
    for (unsigned t = 0; t < 16; t++) {
        const struct mfcs_texture *tx = &a->st->fs.textures[t];
        if (!(p->info.fs_textures & (1u << t)) || !tx->handle) continue;
        if (t >= AIRP_MAX_TEX) return 0;
        k->tex_format[t] = tx->pixel_format;
        k->tex_swizzle[t] = tx->swizzle == MFCS_SWIZZLE_IDENTITY ? 0 : tx->swizzle;
        k->tex_kind[t] = tx->kind;
        if (!rx_air_tex_copy(a, t)) k->in_place |= 1u << (AIRP_SLOT_TEX0 + t);
    }
    /* the vertex function's V3D buffers are read in place (only what it reads crosses PCIe), unless the fragment
     * function uses the same slot (the header has one address per slot) */
    for (unsigned i = 0; i < 16; i++)
        if ((p->info.vs_buffers & (1u << i)) && !(p->info.fs_buffers & (1u << i)) && a->bufVa[0][i]) k->in_place |= 1u << i;
    uint32_t need[4];
    rx_air_need(a, need);
    const uint64_t now = mach_absolute_time();
    if (now - gRx.airDstAt > 27000000ull) { /* ~0.5 s */
        gRx.airDstAt = now;
        const int fd = open("/private/tmp/pectin_ws_rx_air_vram", 0);
        if (fd >= 0) close(fd);
        if ((fd >= 0) != gRx.airDstVram) mfws_rx_logf("mfws: RX AIR targets %s", fd >= 0 ? "always in VRAM" : "in place unless their VRAM copy holds the box");
        gRx.airDstVram = fd >= 0;
    }
    if (a->dstVa && !gRx.airDstVram && !rx_air_dst_copy(a, need)) k->in_place |= 1u << AIRP_SLOT_DST;
    for (unsigned s = 0; s < 16; s++) {
        const struct mfcs_sampler *m = &a->st->fs.samplers[s];
        if (!(p->info.fs_samplers & (1u << s))) continue;
        k->smp[s].valid = m->valid; k->smp[s].min_linear = m->min_linear; k->smp[s].mag_linear = m->mag_linear;
        k->smp[s].addr_s = m->addr_s; k->smp[s].addr_t = m->addr_t; k->smp[s].normalized = m->normalized;
        k->smp[s].border = m->border; k->smp[s].mip = m->mip; k->smp[s].addr_r = m->addr_r;
        k->smp[s].compare = m->compare; k->smp[s].lod_clamp = m->lod_clamp; k->smp[s].max_aniso = m->max_aniso;
        k->smp[s].lod_min = m->lod_min; k->smp[s].lod_max = m->lod_max;
    }
    return 1;
}

/* The compiled kernels for the kind, compile started on first use. -1: never (declined), 0: not yet. */
static int rx_air_variant(RxAirPipe *p, const struct airp_key *k, id *vs, id *fs) {
    for (int i = 0; i < p->nv; i++) {
        if (memcmp(&p->v[i].key, k, sizeof(*k))) continue;
        const int st = __atomic_load_n(&p->v[i].state, __ATOMIC_ACQUIRE);
        if (st == 2) { *vs = p->v[i].vs; *fs = p->v[i].fs; return 1; }
        return st < 0 ? -1 : 0;
    }
    if (p->nv == RX_AIR_VARIANTS) return -1;
    const int i = p->nv++;
    p->v[i].key = *k;
    p->v[i].state = 1;
    void **arg = (void **)malloc(2 * sizeof(void *));
    if (!arg) { p->v[i].state = -1; return -1; }
    arg[0] = p;
    arg[1] = (void *)(intptr_t)i;
    rx_air_spawn(rx_air_compile, arg);
    return 0;
}

/* The vertices the draw reads: [lo, hi] (vertex ids, base vertex added). */
static void rx_air_vrange(const RxAirRec *a, uint32_t *lo, uint32_t *hi) {
    const struct mfrp_draw *dr = a->dr;
    if (!dr->indexed) { *lo = dr->vertex_start; *hi = dr->vertex_start + dr->vertex_count - 1u; return; }
    uint32_t l = ~0u, h = 0;
    for (uint32_t i = 0; i < dr->vertex_count; i++) {
        const uint32_t v = dr->index_type ? ((const uint32_t *)a->index)[i] : ((const uint16_t *)a->index)[i];
        if (v < l) l = v;
        if (v > h) h = v;
    }
    *lo = (uint32_t)((int64_t)l + dr->base_vertex);
    *hi = (uint32_t)((int64_t)h + dr->base_vertex);
}

static id gRxAirVout;
static uint64_t gRxAirVoutBytes;

/* op 0: can it be drawn now (no side effects but starting compiles); op 1: queue it (the V3D is drained). */
/* /private/tmp/pectin_ws_rx_air_waitcompile (A/B, round WR-3): a draw whose kernels are still being translated or
 * compiled waits for them (up to 1 s) instead of going to the V3D. Bad frames came right after compiles. */
static int rx_air_wait_compile(void) {
    static uint64_t at;
    static int on;
    const uint64_t now = mach_absolute_time();
    if (!at || rx_ms(now - at) > 500.0) {
        at = now;
        const int fd = open("/private/tmp/pectin_ws_rx_air_waitcompile", 0);
        if (fd >= 0) close(fd);
        if ((fd >= 0) != on) mfws_rx_logf("mfws: RX AIR draws %s for their compiles", fd >= 0 ? "wait" : "don't wait");
        on = fd >= 0;
    }
    return on;
}

static int rx_air(const RxAirRec *a, int op) {
    rx_keep_room();
    if (!op && rx_air_wait_compile()) {
        const uint64_t t0 = mach_absolute_time();
        for (;;) {
            RxAirPipe *q = rx_air_pipe(a);
            const RxAirPipe *slot = (const RxAirPipe *)*a->slot;
            if (!slot || __atomic_load_n(&slot->state, __ATOMIC_ACQUIRE) < 0) break;
            if (q) {
                struct airp_key k;
                id vs = nil, fs = nil;
                if (!rx_air_key(a, q, &k) || rx_air_variant(q, &k, &vs, &fs) != 0) break;
            }
            if (rx_ms(mach_absolute_time() - t0) > 1000.0) break;
            usleep(500u);
        }
        const double ms = rx_ms(mach_absolute_time() - t0);
        if (ms > 1.0) { gRxAir.compileWaits++; gRxAir.compileWaitMs += ms; }
    }
    RxAirPipe *p = rx_air_pipe(a);
    if (!p) { gRxAir.compiling += op; return 0; }
    struct airp_key k;
    if (!rx_air_key(a, p, &k)) { gRxAir.declined += op; return 0; }
    id vs = nil, fs = nil;
    const int v = rx_air_variant(p, &k, &vs, &fs);
    if (v <= 0) { if (op) { if (v < 0) gRxAir.declined++; else gRxAir.compiling++; } return 0; }
    if (!op) return 1;

    const struct mfrp_draw *dr = a->dr;
    const struct mfrp_draw_state *st = a->st;
    const uint32_t nvert = dr->vertex_count;
    const uint32_t ntri = dr->primitive == 3 ? nvert / 3 : (nvert >= 3 ? nvert - 2 : 0);
    if (!ntri || a->box[2] <= a->box[0] || a->box[3] <= a->box[1]) return 0;
    /* the destination: its VRAM copy holds the box (the draw may blend with it), or in place */
    uint32_t keep[2] = { 0, 0 };
    for (unsigned t = 0, n = 0; t < 16 && n < 2; t++)
        if (k.tex_format[t] && !(k.in_place & (1u << (AIRP_SLOT_TEX0 + t)))) keep[n++] = st->fs.textures[t].handle;
    uint32_t need[4];
    rx_air_need(a, need);
    struct airp_header h;
    memset(&h, 0, sizeof(h));
    const BOOL dstInPlace = (k.in_place >> AIRP_SLOT_DST) & 1;
    RxSurf *d = NULL;
    if (!dstInPlace) {
        if (rx_dest_uploads(a->dstHandle, a->dstVa, a->dstPitch, a->dstRows, a->dstGen, need))
            mfws_rx_cache_sync(a->dstHandle);
        d = rx_dest(a->dstHandle, a->dstVa, a->dstPitch, a->dstRows, a->dstGen, keep, need);
        if (!d) return 0;
        d->used = ++gRx.tick;
    } else {
        /* Pi RAM changes: a copy (stale or partial) holds nothing from now on */
        RxSurf *c = rx_find(a->dstHandle, a->dstVa);
        if (c && c->dirty) { rx_writeback(c); rx_wait(); }
        if (c) { c->vx0 = c->vx1 = c->vy0 = c->vy1 = 0; c->gen = 0; c->awaiting = 0; }
        mfws_rx_cache_sync(a->dstHandle);
        h.va[AIRP_SLOT_DST] = a->dstVa;
        h.size[AIRP_SLOT_DST] = a->dstPitch * a->dstRows;
        rx_inplace_add(a->dstHandle);
        gRxAir.dstInPlace++;
    }
    /* textures: VRAM copies, or in place once the card's changes are back in Pi RAM */
    RxSurf *tc[AIRP_MAX_TEX];
    for (unsigned t = 0; t < AIRP_MAX_TEX; t++) {
        tc[t] = NULL;
        if (!k.tex_format[t]) continue;
        const struct mfcs_texture *tx = &st->fs.textures[t];
        if (!(k.in_place & (1u << (AIRP_SLOT_TEX0 + t)))) {
            tc[t] = rx_air_tex_copy(a, t);
            if (!tc[t]) return 0;   /* changed since the check: can't happen with the lock held */
            tc[t]->used = gRx.tick;
            gRx.vramTex++;
            continue;
        }
        RxSurf *s = rx_containing(tx->handle, tx->va + tx->offset);
        if (s && s->dirty) { rx_writeback(s); rx_wait(); }
        mfws_rx_cache_sync(tx->handle);
        h.va[AIRP_SLOT_TEX0 + t] = tx->va + tx->offset;
        h.size[AIRP_SLOT_TEX0 + t] = a->texBytes[t];
        rx_inplace_add(tx->handle);
        gRx.v3dTex++;
    }
    /* header, parameters, buffers and index list in one shared buffer */
    h.ox = a->box[0]; h.oy = a->box[1];
    memcpy(h.clip, a->box, sizeof(h.clip));
    h.nvert = nvert; h.ntri = ntri;
    h.vertex_start = dr->indexed ? 0 : dr->vertex_start;
    h.base_vertex = dr->indexed ? dr->base_vertex : 0;
    h.dst_pitch = a->dstPitch;
    h.flags = (st->cull_mode == 1 ? AIRP_F_CULL_FRONT : 0) | (st->cull_mode == 2 ? AIRP_F_CULL_BACK : 0) |
              (st->winding ? AIRP_F_CCW : 0);
    for (int i = 0; i < 6; i++) h.vp[i] = (float)st->viewport[i];
    if (st->has_blend_color) memcpy(h.blend_color, st->blend_color, sizeof(h.blend_color));
    uint32_t vlo = 0, vhi = 0;
    rx_air_vrange(a, &vlo, &vhi);
    const uint64_t tnow = mach_absolute_time();
    if (tnow - gRxAir.wholeVbAt > 27000000ull) { /* ~0.5 s: A/B, whole bindings as before */
        gRxAir.wholeVbAt = tnow;
        const int fd = open("/private/tmp/pectin_ws_rx_air_wholevb", 0);
        if (fd >= 0) close(fd);
        if ((fd >= 0) != gRxAir.wholeVb) mfws_rx_logf("mfws: RX AIR whole vertex bindings %s", fd >= 0 ? "on" : "off");
        gRxAir.wholeVb = fd >= 0;
    }
    uint32_t off[2][16], len[2][16], src[2][16];
    uint32_t total = AIRP_HEADER_BYTES + AIRP_PARAM_BYTES;
    for (int s = 0; s < 2; s++)
        for (int i = 0; i < 16; i++) {
            off[s][i] = len[s][i] = src[s][i] = 0;
            const uint32_t mask = s ? p->info.fs_buffers : p->info.vs_buffers;
            if (!(mask & (1u << i))) continue;
            if (!s && (k.in_place & (1u << i)) && !a->mirBuf[i]) {
                mfws_rx_cache_sync(a->bufHandle[0][i]);
                h.va[i] = a->bufVa[0][i];
                h.size[i] = a->bufBytes[0][i];
                rx_inplace_add(a->bufHandle[0][i]);
                continue;
            }
            if (!a->buf[s][i]) return 0;   /* a buffer the function reads is not bound */
            uint32_t n = a->bufBytes[s][i], from = 0;
            const BOOL mir = !s && (k.in_place & (1u << i)) && a->mirBuf[i];
            int kind = 2; /* mirror statistics: 0 vertex range, 1 the function's buffer size, 2 rest of the binding,
                           * 3 vertex elements by AIR's element size */
            const uint32_t air = s ? p->info.fs_buffer_size[i] : p->info.vs_buffer_size[i];
            if (!s && (p->info.attr_buffers & (1u << i)) && p->d.layout[i].step_function == 1) {
                uint32_t stride = p->d.layout[i].stride;
                if (stride == MFRP_STRIDE_DYNAMIC) stride = st->vs.buffers[i].attr_stride;
                if (stride) {
                    from = (uint32_t)((uint64_t)vlo * stride);
                    const uint64_t to = (uint64_t)(vhi + 1u) * stride + 64u;
                    if (from > n) return 0;
                    if (to < n) n = (uint32_t)to;
                    n -= from;
                    kind = 0;
                    if (!mir) h.vbias[i] = from;
                }
            } else if (air && air < n) { n = air; kind = 1; }
            else if (!s && !air && !gRxAir.wholeVb && p->info.vs_buffer_elem[i] && p->info.vs_buffer_elem[i] <= 4096u &&
                     (!dr->instance_count || dr->instance_count == 1)) {
                /* a pointer into an array of vertices ([[vertex_id]]-indexed in QuartzCore's shaders): only this
                 * draw's elements (VS-10: copies to the binding's end were 6.75 GB of 6.75 GB) */
                const uint64_t el = p->info.vs_buffer_elem[i], to = (uint64_t)(vhi + 1u) * el;
                const uint32_t f = mir ? (uint32_t)((uint64_t)vlo * el) : 0u;
                if (to < n && f < to) { from = f; n = (uint32_t)(to - f); kind = 3; }
            }
            if (mir) { /* in place once the range it reads is in the mirror */
                gRxAir.mirKind[kind][0]++; gRxAir.mirKind[kind][1] += n;
                if (n > gRxAir.mirMax[kind]) gRxAir.mirMax[kind] = n;
                if (!rv_buf_upload_range(a->mirBuf[i], (uint64_t)a->mirOff[i] + from, n)) return 0;
                h.va[i] = a->bufVa[0][i];
                h.size[i] = a->bufBytes[0][i];
                rx_inplace_add(a->bufHandle[0][i]);
                gRxAir.mirBytes += n;
                continue;
            }
            if (n > (1u << 20)) n = 1u << 20;
            off[s][i] = total = (total + 255u) & ~255u;
            len[s][i] = n;
            src[s][i] = from;
            total += n ? n : 16u;
        }
    const uint32_t ib = total = (total + 255u) & ~255u;
    const uint32_t ibytes = dr->indexed ? nvert * (dr->index_type ? 4u : 2u) : 0;
    total += ibytes ? ibytes : 16u;
    id blob = ((id (*)(id, SEL, NSUInteger, NSUInteger))objc_msgSend)(gRx.dev, @selector(newBufferWithLength:options:),
                                                                     (NSUInteger)total, 0);
    if (!blob) return 0;
    rx_keep(blob);
    uint8_t *bp = ((uint8_t *(*)(id, SEL))objc_msgSend)(blob, @selector(contents));
    memcpy(bp, &h, sizeof(h));
    uint32_t *pw = (uint32_t *)(bp + AIRP_HEADER_BYTES);
    memset(pw, 0, AIRP_PARAM_BYTES);
    for (unsigned t = 0; t < AIRP_MAX_TEX; t++) {
        if (!k.tex_format[t]) continue;
        const struct mfcs_texture *tx = &st->fs.textures[t];
        pw[(16 + 16 * t) / 4 + 0] = tx->width; pw[(16 + 16 * t) / 4 + 1] = tx->height;
        pw[(16 + 16 * t) / 4 + 2] = tx->pitch; pw[(16 + 16 * t) / 4 + 3] = tx->layers > 1 ? tx->layers : 1;
        const uint32_t lvls = tx->levels > 1 ? (tx->levels < MFCS_MAX_LEVELS ? tx->levels : MFCS_MAX_LEVELS) : 1;
        uint32_t *mt = pw + (AIRP_MIP_TABLE + t * AIRP_MIP_SLOT_BYTES) / 4;
        for (uint32_t l = 0; l < MFCS_MAX_LEVELS; l++) {
            const uint32_t cl = l < lvls ? l : lvls - 1u;
            mt[l * 4 + 0] = tx->width >> cl ? tx->width >> cl : 1;
            mt[l * 4 + 1] = tx->height >> cl ? tx->height >> cl : 1;
            mt[l * 4 + 2] = cl ? tx->level_pitch[cl] : tx->pitch;
            mt[l * 4 + 3] = cl && tx->level_offset[cl] >= tx->offset ? tx->level_offset[cl] - tx->offset : 0;
        }
        mt[15 * 4] = lvls - 1u;
    }
    for (int s = 0; s < 2; s++)
        for (int i = 0; i < 16; i++)
            if (len[s][i]) { memcpy(bp + off[s][i], a->buf[s][i] + src[s][i], len[s][i]); gRxAir.vbytes += len[s][i]; }
    if (ibytes) memcpy(bp + ib, a->index, ibytes);
    /* vertex-out: one private buffer, reused (the dispatches of the encoder run in order) */
    const uint64_t vneed = AIRP_VOUT_BASE + (uint64_t)nvert * (1 + p->info.varyings) * 16 + 256;
    if (vneed > (64u << 20)) return 0;
    if (!gRxAirVout || vneed > gRxAirVoutBytes) {
        if (gRxAirVout) rx_keep(gRxAirVout);
        gRxAirVoutBytes = vneed < (1u << 20) ? (1u << 20) : (vneed + 0xfffffu) & ~(uint64_t)0xfffff;
        gRxAirVout = ((id (*)(id, SEL, NSUInteger, NSUInteger))objc_msgSend)(
            gRx.dev, @selector(newBufferWithLength:options:), (NSUInteger)gRxAirVoutBytes, RX_PRIVATE);
        if (!gRxAirVout) { gRxAirVoutBytes = 0; return 0; }
    }
    id e = rx_encoder();
    if (!e) return 0;
    ((void (*)(id, SEL, id))objc_msgSend)(e, @selector(setComputePipelineState:), vs);
    for (int i = 0; i < 16; i++) if (len[0][i] || off[0][i]) rx_set(e, blob, off[0][i], (NSUInteger)i);
    rx_set(e, blob, 0, AIRP_SLOT_HDR);
    rx_set(e, gRxAirVout, 0, AIRP_SLOT_VOUT);
    rx_set(e, blob, ib, AIRP_SLOT_INDEX);
    const MTLSize tg = { AIRP_LOCAL, 1, 1 };
    const MTLSize vg = { (nvert + AIRP_LOCAL - 1) / AIRP_LOCAL, 1, 1 };
    ((void (*)(id, SEL, MTLSize, MTLSize))objc_msgSend)(e, @selector(dispatchThreadgroups:threadsPerThreadgroup:), vg, tg);
    rx_dispatched();
    e = rx_encoder();
    if (!e) return 0;
    ((void (*)(id, SEL, id))objc_msgSend)(e, @selector(setComputePipelineState:), fs);
    for (int i = 0; i < AIRP_SLOT_TEX0; i++) if (len[1][i] || off[1][i]) rx_set(e, blob, off[1][i], (NSUInteger)i);
    for (unsigned t = 0; t < AIRP_MAX_TEX; t++)
        if (tc[t]) rx_set(e, tc[t]->buf, st->fs.textures[t].va + st->fs.textures[t].offset - tc[t]->va, AIRP_SLOT_TEX0 + t);
    rx_set(e, blob, AIRP_HEADER_BYTES, AIRP_SLOT_PARAM);
    rx_set(e, blob, 0, AIRP_SLOT_HDR);
    rx_set(e, gRxAirVout, 0, AIRP_SLOT_VOUT);
    if (d) rx_set(e, d->buf, a->dstVa - d->va, AIRP_SLOT_DST);
    const MTLSize fg = { (uint32_t)(a->box[2] - a->box[0] + 7) / 8, (uint32_t)(a->box[3] - a->box[1] + 7) / 8, 1 };
    ((void (*)(id, SEL, MTLSize, MTLSize))objc_msgSend)(e, @selector(dispatchThreadgroups:threadsPerThreadgroup:), fg, tg);
    rx_dispatched();
    if (!d) { gRxAir.draws++; gRx.draws++; rx_log(); return 1; }
    if (!d->dirty) { d->x0 = need[0]; d->x1 = need[1]; d->y0 = need[2]; d->y1 = need[3]; d->dirty = 1; }
    else {
        if (need[0] < d->x0) d->x0 = need[0];
        if (need[1] > d->x1) d->x1 = need[1];
        if (need[2] < d->y0) d->y0 = need[2];
        if (need[3] > d->y1) d->y1 = need[3];
    }
    d->awaiting = 1;
    gRxAir.draws++;
    gRx.draws++;
    rx_log();
    return 1;
}

/* ------------------------------------------------------------------------------------------------------------ */
/* VRAM scanout (graphics/compositor/rx_scanout.h): each finished desktop picture is converted on the card, from its
 * VRAM copy, into one of three BGRA scanout buffers, and the mirror (pectin-amdgpu desktop --scanout) shows it on
 * the card's HDMI. Nothing crosses PCIe once the picture's copy is in VRAM. */
#include "rx_scanout.h"

/* Frames are shown when WindowServer swaps them (rx_scanout.h, version 2): QuartzCore commits some pictures in
 * parts and redraws a buffer before its swap, and showing each commit put half-drawn pictures on the card's display
 * for a frame (rounds WR-1..5: Dock missing, window chrome blank, pieces of the window behind). Each frame names
 * the Pi display buffer the swap will flip to, and the mirror shows the newest frame of the buffer the Pi shows. */
static struct {
    RvRxsFile *f;
    const volatile RvRxsAck *ack;
    int failed;
    uint64_t ackTry;
    id buf[RV_RXS_BUFFERS];
    uint64_t bufFrame[RV_RXS_BUFFERS]; /* the frame each buffer holds (0: none) */
    uint32_t bufPi[RV_RXS_BUFFERS];    /* and its Pi buffer tag */
    uint32_t w, h, pitch;
    uint64_t seq;                      /* the newest frame's number */
    uint64_t flagPoll;
    int trace;                         /* /private/tmp/pectin_ws_rx_scantrace: a log line per conversion */
    uint64_t lastConv;
    /* /private/tmp/pectin_ws_rx_scancap: the last RXS_CAP converted frames are kept in VRAM; writing a number
     * greater than the last one into /private/tmp/pectin_ws_rx_scandump writes them out as BMPs to
     * /private/tmp/rxs_cap (at the next frame: move the mouse over something) */
    int cap;
    /* bisection (round WR-5): /private/tmp/pectin_ws_rx_nodraw: the card takes no draws (V3D draws everything,
     * the scanout converts the uploaded picture); /private/tmp/pectin_ws_rx_noair: no AIR draws on the card */
    int noDraw, noAir;
    /* /private/tmp/pectin_ws_rx_scanfull (round WR-7): each conversion uploads the whole picture from Pi RAM
     * unless the card holds changes to it (with nodraw: always) */
    int full;
    uint64_t fullUploads;
    id capBuf[32];
    uint64_t capN[32];
    uint32_t capW, capH, capPitch;
    unsigned capNext;
    long dumpSeen;
    uint64_t logAt, frames, noMirror, waited, waitTicks, dropped, failedConv, superseded, untagged;
} gRxs;

/* The mirror's acknowledgements, once it has made the file. */
static int rxs_files(void) {
    if (gRxs.failed) return 0;
    if (!gRxs.f) {
        const int fd = open(RV_RXS_PATH, 0x0202 /* O_RDWR | O_CREAT */, 0644);
        if (fd < 0 || ftruncate(fd, RV_RXS_FILE_BYTES) != 0) {
            if (fd >= 0) close(fd);
            gRxs.failed = 1;
            mfws_rx_logf("mfws: RX scanout: can't write %s", RV_RXS_PATH);
            return 0;
        }
        void *m = mmap(NULL, RV_RXS_FILE_BYTES, 3 /* PROT_READ | PROT_WRITE */, 1 /* MAP_SHARED */, fd, 0);
        close(fd);
        if (m == (void *)-1 || !m) { gRxs.failed = 1; return 0; }
        gRxs.f = (RvRxsFile *)m;
        memset(gRxs.f, 0, sizeof(*gRxs.f));
        gRxs.f->magic = RV_RXS_MAGIC;
        gRxs.f->version = RV_RXS_VERSION;
        gRxs.f->pid = getpid();
    }
    if (!gRxs.ack) {
        const uint64_t now = mach_absolute_time();
        if (gRxs.ackTry && now - gRxs.ackTry < 27000000ull) return 0; /* ~0.5 s */
        gRxs.ackTry = now;
        const int fd = open(RV_RXS_ACK_PATH, 0 /* O_RDONLY */);
        if (fd < 0) return 0;
        void *m = mmap(NULL, RV_RXS_FILE_BYTES, 1 /* PROT_READ */, 1 /* MAP_SHARED */, fd, 0);
        close(fd);
        if (m == (void *)-1 || !m) return 0;
        gRxs.ack = (const volatile RvRxsAck *)m;
    }
    return 1;
}

/* The mirror is polling (its heartbeat is fresh). */
static int rxs_mirror_live(void) {
    const volatile RvRxsAck *k = gRxs.ack;
    if (!k || k->magic != RV_RXS_ACK_MAGIC || k->version != RV_RXS_VERSION) return 0;
    const uint64_t beat = __atomic_load_n(&k->beat, __ATOMIC_ACQUIRE);
    return mach_absolute_time() - beat < RV_RXS_BEAT_TICKS;
}

/* The newest frame the card's display has taken (0: none of this generation). */
static uint64_t rxs_taken(void) {
    const volatile RvRxsAck *k = gRxs.ack;
    if (!k || __atomic_load_n(&k->generation, __ATOMIC_ACQUIRE) != gRxs.f->generation) return 0;
    return __atomic_load_n(&k->taken, __ATOMIC_ACQUIRE);
}

/* The frame the display has a flip to, not yet latched (0: none). */
static uint64_t rxs_pending(void) {
    const volatile RvRxsAck *k = gRxs.ack;
    if (!k || __atomic_load_n(&k->generation, __ATOMIC_ACQUIRE) != gRxs.f->generation) return 0;
    return __atomic_load_n(&k->pending, __ATOMIC_ACQUIRE);
}

/* The flag files, every ~0.5 s. */
static void rxs_poll_flags(void) {
    const uint64_t now = mach_absolute_time();
    if (gRxs.flagPoll && rx_ms(now - gRxs.flagPoll) < 500.0) return;
    gRxs.flagPoll = now;
    const int tf = open("/private/tmp/pectin_ws_rx_scantrace", 0);
    if (tf >= 0) close(tf);
    if ((tf >= 0) != gRxs.trace) mfws_rx_logf("mfws: RX scanout trace %s", tf >= 0 ? "on" : "off");
    gRxs.trace = tf >= 0;
    const int cf = open("/private/tmp/pectin_ws_rx_scancap", 0);
    if (cf >= 0) close(cf);
    if ((cf >= 0) != gRxs.cap) mfws_rx_logf("mfws: RX scanout capture %s", cf >= 0 ? "on" : "off");
    gRxs.cap = cf >= 0;
    const int nd = open("/private/tmp/pectin_ws_rx_nodraw", 0);
    if (nd >= 0) close(nd);
    if ((nd >= 0) != gRxs.noDraw) mfws_rx_logf("mfws: RX draws %s", nd >= 0 ? "off (V3D draws, card converts)" : "on");
    gRxs.noDraw = nd >= 0;
    const int na = open("/private/tmp/pectin_ws_rx_noair", 0);
    if (na >= 0) close(na);
    if ((na >= 0) != gRxs.noAir) mfws_rx_logf("mfws: RX AIR draws %s", na >= 0 ? "off (bisection)" : "on");
    gRxs.noAir = na >= 0;
    const int ff = open("/private/tmp/pectin_ws_rx_scanfull", 0);
    if (ff >= 0) close(ff);
    if ((ff >= 0) != gRxs.full) mfws_rx_logf("mfws: RX scanout whole uploads %s", ff >= 0 ? "on" : "off");
    gRxs.full = ff >= 0;
}

static double rxs_ms(uint64_t ticks) { return rx_ms(ticks); }

/* VRAM scanout stops: the mirror goes back to copying the Pi's display, and present writes desktop pictures back. */
static void rxs_stop(void) {
    if (gRxs.f && gRxs.f->active) {
        __atomic_store_n(&gRxs.f->active, 0u, __ATOMIC_RELEASE);
        mfws_rx_logf("mfws: RX scanout stopped after %llu frames", (unsigned long long)gRxs.seq);
    }
    for (int i = 0; i < RX_SURFS; i++) gRx.surf[i].scan = 0;
}

static void rxs_log(void) {
    const uint64_t now = mach_absolute_time();
    if (gRxs.logAt && rxs_ms(now - gRxs.logAt) < 5000.0) return;
    if (gRxs.logAt)
        mfws_rx_logf("rx scanout: %llu frames to the card's display (%llu written over a frame never shown, "
                     "%llu with no Pi buffer: shown at once), %llu waited %.1f ms for a free buffer, "
                     "%llu dropped (no free buffer), %llu without a mirror, %llu not converted, %llu forced whole uploads",
                     (unsigned long long)gRxs.frames, (unsigned long long)gRxs.superseded,
                     (unsigned long long)gRxs.untagged, (unsigned long long)gRxs.waited, rxs_ms(gRxs.waitTicks),
                     (unsigned long long)gRxs.dropped, (unsigned long long)gRxs.noMirror,
                     (unsigned long long)gRxs.failedConv, (unsigned long long)gRxs.fullUploads);
    gRxs.fullUploads = 0;
    gRxs.frames = gRxs.waited = gRxs.waitTicks = gRxs.dropped = gRxs.noMirror = gRxs.failedConv = 0;
    gRxs.superseded = gRxs.untagged = 0;
    gRxs.logAt = now;
}

/* New scanout buffers for w x h (a new generation: the mirror takes them from the next frame). */
static int rxs_buffers(uint32_t w, uint32_t h) {
    const uint32_t pitch = (w * 4u + 255u) & ~255u;
    id nb[RV_RXS_BUFFERS] = { nil };
    uint64_t mc[RV_RXS_BUFFERS] = { 0 };
    for (unsigned i = 0; i < RV_RXS_BUFFERS; i++) {
        nb[i] = ((id (*)(id, SEL, NSUInteger, NSUInteger))objc_msgSend)(gRx.dev, @selector(newBufferWithLength:options:),
                                                                       (NSUInteger)pitch * h, RX_PRIVATE);
        mc[i] = nb[i] ? ((uint64_t (*)(id, SEL))objc_msgSend)(nb[i], @selector(gpuAddress)) : 0;
        if (!nb[i] || !mc[i] || (mc[i] & 255u)) {
            for (unsigned j = 0; j <= i; j++) if (nb[j]) ((void (*)(id, SEL))objc_msgSend)(nb[j], @selector(release));
            mfws_rx_logf("mfws: RX scanout: no VRAM for %ux%u scanout buffers", w, h);
            return 0;
        }
    }
    /* the old buffers may still be on screen until the mirror takes the new generation: freed once the card is idle */
    for (unsigned i = 0; i < RV_RXS_BUFFERS; i++) if (gRxs.buf[i]) rx_keep(gRxs.buf[i]);
    RvRxsFile *f = gRxs.f;
    __atomic_store_n(&f->active, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&f->head, 0ull, __ATOMIC_RELEASE);
    for (unsigned i = 0; i < RV_RXS_RING; i++) f->ring[i].seq = 0;
    f->width = w; f->height = h; f->pitch = pitch; f->format = 0;
    for (unsigned i = 0; i < RV_RXS_BUFFERS; i++) {
        gRxs.buf[i] = nb[i]; f->mc[i] = mc[i]; f->owner[i] = 0; gRxs.bufFrame[i] = 0; gRxs.bufPi[i] = 0;
    }
    __atomic_store_n(&f->generation, mach_absolute_time() ^ ((uint64_t)getpid() << 40), __ATOMIC_RELEASE);
    gRxs.w = w; gRxs.h = h; gRxs.pitch = pitch; gRxs.seq = 0;
    mfws_rx_logf("mfws: RX scanout: %u buffers %ux%u pitch %u from MC 0x%llx", RV_RXS_BUFFERS, w, h, pitch,
                 (unsigned long long)mc[0]);
    return 1;
}

/* A buffer for frame n (rx_scanout.h): one holding nothing, a frame older than the one on screen, or a frame the
 * mirror will never show (a newer one is for the same Pi buffer, or it was untagged and is no longer the newest),
 * and never the frame the display has a flip to. Claimed in owner[] before 'pending' is read (the mirror does the
 * reverse). -1: none. */
static int rxs_free_buffer(uint64_t n) {
    RvRxsFile *f = gRxs.f;
    const uint64_t taken = rxs_taken();
    for (unsigned i = 0; i < RV_RXS_BUFFERS; i++) {
        const uint64_t fr = gRxs.bufFrame[i];
        int ok = !fr || fr < taken;
        if (!ok && fr > taken) {
            for (unsigned j = 0; j < RV_RXS_BUFFERS && !ok; j++)
                ok = j != i && gRxs.bufFrame[j] > fr && (!gRxs.bufPi[i] || gRxs.bufPi[j] == gRxs.bufPi[i]);
        }
        if (!ok) continue;
        if (!fr) return (int)i;
        __atomic_store_n(&f->owner[i], n, __ATOMIC_SEQ_CST);
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        if (rxs_pending() != fr) return (int)i;
        __atomic_store_n(&f->owner[i], fr, __ATOMIC_SEQ_CST);
    }
    return -1;
}

#define RXS_CAP 32u
extern int mkdir(const char *path, unsigned short mode);

/* Keep a VRAM copy of the frame just converted into buffer b (capture ring). */
static void rxs_cap_frame(unsigned b, uint64_t n) {
    const NSUInteger len = (NSUInteger)gRxs.pitch * gRxs.h;
    if (gRxs.capW != gRxs.w || gRxs.capH != gRxs.h || gRxs.capPitch != gRxs.pitch) {
        for (unsigned i = 0; i < RXS_CAP; i++) {
            if (gRxs.capBuf[i]) rx_keep(gRxs.capBuf[i]);
            gRxs.capBuf[i] = nil;
            gRxs.capN[i] = 0;
        }
        gRxs.capW = gRxs.w; gRxs.capH = gRxs.h; gRxs.capPitch = gRxs.pitch;
    }
    const unsigned i = gRxs.capNext % RXS_CAP;
    if (!gRxs.capBuf[i])
        gRxs.capBuf[i] = ((id (*)(id, SEL, NSUInteger, NSUInteger))objc_msgSend)(gRx.dev,
                             @selector(newBufferWithLength:options:), len, RX_PRIVATE);
    if (!gRxs.capBuf[i]) return;
    id cb = ((id (*)(id, SEL))objc_msgSend)(gRx.queue, @selector(commandBuffer));
    id e = cb ? ((id (*)(id, SEL))objc_msgSend)(cb, @selector(blitCommandEncoder)) : nil;
    if (!e) return;
    ((void (*)(id, SEL, id, NSUInteger, id, NSUInteger, NSUInteger))objc_msgSend)(e,
        @selector(copyFromBuffer:sourceOffset:toBuffer:destinationOffset:size:), gRxs.buf[b], 0, gRxs.capBuf[i], 0, len);
    ((void (*)(id, SEL))objc_msgSend)(e, @selector(endEncoding));
    ((void (*)(id, SEL))objc_msgSend)(cb, @selector(commit));
    rx_keep_as(((id (*)(id, SEL))objc_msgSend)(cb, @selector(retain)), 1);
    gRx.last = cb;
    gRxs.capN[i] = n;
    gRxs.capNext++;
}

/* The capture ring as top-down 32-bit BMPs, oldest first, when the dump file holds a new number. */
static void rxs_cap_dump(void) {
    const int fd = open("/private/tmp/pectin_ws_rx_scandump", 0);
    if (fd < 0) return;
    char t[16] = {0};
    const long nr = read(fd, t, sizeof(t) - 1);
    close(fd);
    long want = 0;
    for (long i = 0; i < nr && t[i] >= '0' && t[i] <= '9'; i++) want = want * 10 + (t[i] - '0');
    if (want <= gRxs.dumpSeen) return;
    gRxs.dumpSeen = want;
    if (!gRxs.capW) return;
    const uint32_t w = gRxs.capW, h = gRxs.capH, pitch = gRxs.capPitch;
    const NSUInteger len = (NSUInteger)pitch * h;
    id host = ((id (*)(id, SEL, NSUInteger, NSUInteger))objc_msgSend)(gRx.dev, @selector(newBufferWithLength:options:),
                                                                     len, 0);
    if (!host) return;
    rx_submit();
    (void)mkdir("/private/tmp/rxs_cap", 0777);
    unsigned written = 0;
    for (unsigned k = 0; k < RXS_CAP; k++) {
        const unsigned i = (gRxs.capNext + k) % RXS_CAP;
        if (!gRxs.capBuf[i] || !gRxs.capN[i]) continue;
        id cb = ((id (*)(id, SEL))objc_msgSend)(gRx.queue, @selector(commandBuffer));
        id e = cb ? ((id (*)(id, SEL))objc_msgSend)(cb, @selector(blitCommandEncoder)) : nil;
        if (!e) break;
        ((void (*)(id, SEL, id, NSUInteger, id, NSUInteger, NSUInteger))objc_msgSend)(e,
            @selector(copyFromBuffer:sourceOffset:toBuffer:destinationOffset:size:), gRxs.capBuf[i], 0, host, 0, len);
        ((void (*)(id, SEL))objc_msgSend)(e, @selector(endEncoding));
        ((void (*)(id, SEL))objc_msgSend)(cb, @selector(commit));
        ((void (*)(id, SEL))objc_msgSend)(cb, @selector(waitUntilCompleted));
        const uint8_t *px = ((const uint8_t *(*)(id, SEL))objc_msgSend)(host, @selector(contents));
        char path[96];
        snprintf(path, sizeof(path), "/private/tmp/rxs_cap/dump%ld-n%06llu.bmp", want, (unsigned long long)gRxs.capN[i]);
        const int o = open(path, 0x0601, 0644);
        if (o < 0) continue;
        uint8_t hd[54];
        memset(hd, 0, sizeof(hd));
        const uint32_t img = w * 4u * h, file = 54u + img;
        const int32_t neg = -(int32_t)h;
        hd[0] = 'B'; hd[1] = 'M';
        memcpy(hd + 2, &file, 4);
        hd[10] = 54; hd[14] = 40;
        memcpy(hd + 18, &w, 4);
        memcpy(hd + 22, &neg, 4);
        hd[26] = 1; hd[28] = 32;
        memcpy(hd + 34, &img, 4);
        (void)write(o, hd, sizeof(hd));
        for (uint32_t y = 0; y < h; y++) (void)write(o, px + (size_t)y * pitch, (size_t)w * 4u);
        close(o);
        written++;
    }
    ((void (*)(id, SEL))objc_msgSend)(host, @selector(release));
    mfws_rx_logf("mfws: RX scanout capture: dump %ld wrote %u frames to /private/tmp/rxs_cap", want, written);
}

static int rx_scanout(const struct mfws_rx_scanout *sc) {
    if (!sc) { rxs_stop(); return 0; }
    rx_keep_room();
    rxs_log();
    rxs_poll_flags();
    if (gRxs.cap) rxs_cap_dump();
    if (!rxs_files() || !rxs_mirror_live()) { gRxs.noMirror++; rxs_stop(); return 0; }
    if (!sc->width || !sc->height || sc->width > 4096u || sc->height > 2160u || sc->pitch < sc->width * 8u) return 0;
    if ((!gRxs.buf[0] || sc->width != gRxs.w || sc->height != gRxs.h) && !rxs_buffers(sc->width, sc->height)) return 0;
    const uint64_t t0 = mach_absolute_time();
    const uint64_t n = gRxs.seq + 1;
    int b = rxs_free_buffer(n);
    /* the display takes a flip within a refresh: wait up to two before leaving this picture to the Pi's path */
    if (b < 0) {
        while (rxs_ms(mach_absolute_time() - t0) < 33.0 && rxs_mirror_live()) {
            usleep(250u);
            b = rxs_free_buffer(n);
            if (b >= 0) break;
        }
        gRxs.waited++;
        gRxs.waitTicks += mach_absolute_time() - t0;
        if (b < 0) { gRxs.dropped++; return 0; }
    }
    id pso = rx_pipeline(RX_KEY_SCANOUT, 0);
    if (!pso) { gRxs.failedConv++; gRxs.bufFrame[b] = 0; return 0; }
    const uint32_t keep[2] = { sc->handle, 0 };
    const uint32_t need[4] = { 0, sc->pitch, 0, sc->rows };
    if (gRxs.full) {
        RxSurf *o = rx_find(sc->handle, sc->va);
        if (o && !o->dirty) { o->vx0 = o->vx1 = o->vy0 = o->vy1 = 0; o->awaiting = 1; gRxs.fullUploads++; }
    }
    const BOOL up = rx_dest_uploads(sc->handle, sc->va, sc->pitch, sc->rows, sc->gen, need);
    if (up) mfws_rx_cache_sync(sc->handle);
    RxSurf *s = rx_dest(sc->handle, sc->va, sc->pitch, sc->rows, sc->gen, keep, need);
    if (!s) { gRxs.failedConv++; gRxs.bufFrame[b] = 0; return 0; }
    s->used = ++gRx.tick;
    s->scan = 1;
    struct mfws_rx_header hh;
    memset(&hh, 0, sizeof(hh));
    hh.clip[0] = (int32_t)sc->width; hh.clip[1] = (int32_t)sc->height;
    hh.dst_pitch = (int32_t)gRxs.pitch; hh.write_mask = (int32_t)sc->pitch;
    id hb = rx_bytes(&hh, sizeof(hh), NULL, 0, NULL);
    id e = hb ? rx_encoder() : nil;
    if (!e) { gRxs.failedConv++; gRxs.bufFrame[b] = 0; return 0; }
    rx_set(e, hb, 0, 0);
    rx_set(e, s->buf, 0, 2);
    rx_set(e, gRxs.buf[b], 0, 4);
    rx_dispatch(e, pso, (sc->width + 63u) / 64u, sc->height);
    rx_dispatched();
    rx_submit();
    static int hasFence = -1;
    if (hasFence < 0)
        hasFence = gRx.last && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(gRx.last, @selector(respondsToSelector:),
                                                                     @selector(pectinFence));
    uint32_t fence = 0;
    if (hasFence > 0) fence = ((uint32_t (*)(id, SEL))objc_msgSend)(gRx.last, @selector(pectinFence));
    else if (gRx.last) ((void (*)(id, SEL))objc_msgSend)(gRx.last, @selector(waitUntilCompleted));
    gRxs.seq = n;
    if (gRxs.cap) {
        rxs_cap_frame((unsigned)b, n);
        fence = hasFence > 0 ? ((uint32_t (*)(id, SEL))objc_msgSend)(gRx.last, @selector(pectinFence)) : 0;
    }
    if (gRxs.bufFrame[b]) gRxs.superseded += gRxs.bufFrame[b] > rxs_taken();
    if (!sc->pi) gRxs.untagged++;
    gRxs.bufFrame[b] = n;
    gRxs.bufPi[b] = sc->pi;
    __atomic_store_n(&gRxs.f->owner[b], n, __ATOMIC_RELEASE);
    const uint64_t now = mach_absolute_time();
    if (gRxs.trace)
        mfws_rx_logf("rxs %.3f n=%llu sid=%u%s h=%u pi=%x buf=%u upload=%d +%.2f ms since the last (taken %llu)",
                     rxs_ms(now) / 1e3, (unsigned long long)n, sc->sid, sc->transient ? " transient" : "",
                     sc->handle, sc->pi, (unsigned)b, (int)up, gRxs.lastConv ? rxs_ms(now - gRxs.lastConv) : 0.0,
                     (unsigned long long)rxs_taken());
    gRxs.lastConv = now;
    RvRxsFile *f = gRxs.f;
    RvRxsFrame *fr = &f->ring[n % RV_RXS_RING];
    __atomic_store_n(&fr->seq, 0ull, __ATOMIC_RELEASE);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    fr->index = (uint32_t)b;
    fr->fence = fence;
    fr->pi = sc->pi;
    fr->handle = sc->handle;
    __atomic_store_n(&fr->seq, n, __ATOMIC_RELEASE);
    __atomic_store_n(&f->head, n, __ATOMIC_RELEASE);
    if (!f->active) {
        __atomic_store_n(&f->active, 1u, __ATOMIC_RELEASE);
        mfws_rx_logf("mfws: RX scanout started (generation %llx)", (unsigned long long)f->generation);
    }
    gRxs.frames++;
    return 1;
}

static int rx_hook(const struct mfws_rx_draw *r) {
    int st = __atomic_load_n(&gRx.state, __ATOMIC_ACQUIRE);
    if (r->op == MFWS_RX_NOTE) {
        if (st == 2) rx_note(r);
        return 1;
    }
    if (r->op == MFWS_RX_SYNC) {
        if (st != 2) return 1;
        void *pool = objc_autoreleasePoolPush();
        rx_sync(r);
        objc_autoreleasePoolPop(pool);
        return 1;
    }
    if (r->op == MFWS_RX_SCANOUT && !r->air) {
        if (st == 2) rx_scanout(NULL);
        return 0;
    }
    if (st == 0 && __atomic_compare_exchange_n(&gRx.state, &st, 1, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        uint64_t th;
        if (pthread_create(&th, NULL, rx_open, NULL) != 0) __atomic_store_n(&gRx.state, 3, __ATOMIC_RELEASE);
        return 0;
    }
    if (st != 2) return 0;
    if ((gRxs.noDraw || gRxs.noAir) && (r->op == MFWS_RX_AIR_CHECK || r->op == MFWS_RX_AIR)) return 0;
    if (gRxs.noDraw && r->op != MFWS_RX_SCANOUT && r->op != MFWS_RX_OWNS) return 0;
    if (r->op == MFWS_RX_AIR_CHECK || r->op == MFWS_RX_AIR) {
        void *pool = objc_autoreleasePoolPush();
        const int ok = rx_air((const RxAirRec *)r->air, r->op == MFWS_RX_AIR);
        objc_autoreleasePoolPop(pool);
        return ok;
    }
    if (r->op == MFWS_RX_SCANOUT) {
        void *pool = objc_autoreleasePoolPush();
        const int ok = rx_scanout((const struct mfws_rx_scanout *)r->air);
        objc_autoreleasePoolPop(pool);
        return ok;
    }
    if (r->op == MFWS_RX_OWNS) {
        for (int i = 0; i < RX_SURFS; i++) {
            const RxSurf *s = &gRx.surf[i];
            if (s->buf && !s->tex && s->dirty && s->handle == r->handle[2] && s->va == (uint32_t)r->key) return 1;
        }
        return 0;
    }
    if (r->op == MFWS_RX_CHECK) return rx_pipeline(r->key, r->dst_fmt | RX_FMT_V3D_TEX0 | RX_FMT_V3D_TEX1) != nil;
    void *pool = objc_autoreleasePoolPush();
    const int ok = rx_draw(r);
    objc_autoreleasePoolPop(pool);
    return ok;
}

/* ------------------------------------------------------------------------------------------------------------ */
/* Job check (/private/tmp/pectin_ws_rx_jobcheck): every V3D job (CL, TFU, CSD) is checked, as it is submitted,
 * against what the card holds. A job that uses a BO the card has newer pixels of (a dirty copy not written back),
 * or that the card's queued work reads or writes in place in Pi RAM while the card is busy, went past mfws's syncs:
 * that is the reader the deferred present can't allow (VS-5/7/13/15). Counted by call stack (5 frames, offsets in
 * PectinMetal for atos), logged every ~5 s with the totals. */
extern int backtrace(void **frames, int n);
#define RXJ_SITES 24
extern void (*volatile mf_iokit_job_hook)(const uint32_t *handles, uint32_t n, int kind); /* mfv3d_iokit.h */
static struct {
    rv_sd_lock_t lock;
    int on;
    uint64_t pollAt, logAt, jobs, hitsDirty, hitsInplace;
    uintptr_t base;
    struct { uintptr_t pc[5]; int kind, why; uint32_t handle, pitch, rows; uint64_t n; } site[RXJ_SITES];
    id busyCb; /* the card's newest command buffer (retained): busy while it hasn't completed */
} gRxj;

static void rxj_note_cb(id cb) {
    if (!gRxj.on) return;
    os_unfair_lock_lock(&gRxj.lock);
    id old = gRxj.busyCb;
    gRxj.busyCb = cb ? ((id (*)(id, SEL))objc_msgSend)(cb, @selector(retain)) : nil;
    os_unfair_lock_unlock(&gRxj.lock);
    if (old) ((void (*)(id, SEL))objc_msgSend)(old, @selector(release));
}

static void rxj_log(void) {
    static const char *const kinds[3] = { "CL", "TFU", "CSD" };
    mfws_rx_logf("rx job check: %llu V3D jobs, %llu used a BO the card holds newer pixels of, %llu one it uses in "
                 "place while busy", (unsigned long long)gRxj.jobs, (unsigned long long)gRxj.hitsDirty,
                 (unsigned long long)gRxj.hitsInplace);
    for (int i = 0; i < RXJ_SITES && gRxj.site[i].n; i++)
        mfws_rx_logf("rx job check site %d: %llu x %s %s bo %u %ux%u at 0x%lx 0x%lx 0x%lx 0x%lx 0x%lx", i,
                     (unsigned long long)gRxj.site[i].n, kinds[gRxj.site[i].kind % 3],
                     gRxj.site[i].why ? "in place" : "dirty", gRxj.site[i].handle, gRxj.site[i].pitch,
                     gRxj.site[i].rows, (unsigned long)gRxj.site[i].pc[0], (unsigned long)gRxj.site[i].pc[1],
                     (unsigned long)gRxj.site[i].pc[2], (unsigned long)gRxj.site[i].pc[3],
                     (unsigned long)gRxj.site[i].pc[4]);
}

static void rxj_hit(uint32_t handle, int kind, int why, const RxSurf *s) {
    void *fr[8] = {0};
    const int nf = backtrace(fr, 8);
    uintptr_t pc[5] = {0};
    for (int i = 0; i < 5 && i + 3 < nf; i++) /* past rxj_hit, rxj_check and job_hook */
        pc[i] = fr[i + 3] ? (uintptr_t)fr[i + 3] - gRxj.base : 0;
    if (why) gRxj.hitsInplace++; else gRxj.hitsDirty++;
    int k = 0;
    while (k < RXJ_SITES && gRxj.site[k].n &&
           (memcmp(gRxj.site[k].pc, pc, sizeof(pc)) || gRxj.site[k].why != why || gRxj.site[k].kind != kind))
        k++;
    if (k == RXJ_SITES) return;
    if (!gRxj.site[k].n) {
        memcpy(gRxj.site[k].pc, pc, sizeof(pc));
        gRxj.site[k].kind = kind; gRxj.site[k].why = why;
    }
    gRxj.site[k].handle = handle;
    gRxj.site[k].pitch = s ? s->pitch : 0; gRxj.site[k].rows = s ? s->rows : 0;
    gRxj.site[k].n++;
}

static void rxj_check(const uint32_t *handles, uint32_t n, int kind) {
    const uint64_t now = mach_absolute_time();
    if (now - gRxj.pollAt > 12000000ull) { /* ~0.5 s */
        gRxj.pollAt = now;
        const int fd = open("/private/tmp/pectin_ws_rx_jobcheck", 0);
        if (fd >= 0) close(fd);
        if ((fd >= 0) != gRxj.on) mfws_rx_logf("mfws: RX job check %s", fd >= 0 ? "on" : "off");
        gRxj.on = fd >= 0;
        if (gRxj.on && !gRxj.base) {
            PectinDlInfo di;
            memset(&di, 0, sizeof(di));
            if (dladdr((const void *)&rxj_check, &di)) gRxj.base = (uintptr_t)di.dli_fbase;
        }
    }
    if (!gRxj.on || __atomic_load_n(&gRx.state, __ATOMIC_ACQUIRE) != 2) return;
    os_unfair_lock_lock(&gRxj.lock);
    gRxj.jobs++;
    id cb = gRxj.busyCb;
    int busy = -1; /* asked once per job, and only if some BO is used in place */
    for (uint32_t i = 0; i < n; i++) {
        const uint32_t h = handles[i];
        if (!h) continue;
        const RxSurf *hit = NULL;
        for (int j = 0; j < RX_SURFS && !hit; j++) /* racy reads: a diagnostic */
            if (gRx.surf[j].buf && gRx.surf[j].handle == h && gRx.surf[j].dirty) hit = &gRx.surf[j];
        if (hit) { rxj_hit(h, kind, 0, hit); continue; }
        if (!rx_inplace_has(h)) continue;
        if (busy < 0) busy = cb && ((uint32_t (*)(id, SEL))objc_msgSend)(cb, @selector(pectinFence)) != 0;
        if (busy) rxj_hit(h, kind, 1, NULL);
    }
    if (gRxj.on && now - gRxj.logAt > 120000000ull) { /* ~5 s */
        gRxj.logAt = now;
        rxj_log();
    }
    os_unfair_lock_unlock(&gRxj.lock);
}

__attribute__((constructor)) static void rx_register(void) {
    mf_iokit_job_hook = rxj_check;
    mfws_set_rx(rx_hook);
    mfws_set_rx_drain(mfrp_desktop_barrier); /* AIR passes in flight write surfaces the card may use */
}

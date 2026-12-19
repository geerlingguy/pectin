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
 * The Polaris device is a second PectinPolarisDevice instance in this process, opened on a background thread
 * the first time the hook is asked (the bundle is in /Library/GPUBundles; this file only talks to it through
 * the Objective-C runtime). Until it is up, and for any key its kernels can't do, draws stay on the V3D. */

extern int pthread_create(void *thread, const void *attr, void *(*start)(void *), void *arg);
extern void *dlopen(const char *path, int mode);
extern void *objc_autoreleasePoolPush(void);
extern void objc_autoreleasePoolPop(void *pool);
extern int mfws_rx_logf(const char *fmt, ...);

/* PectinPolarisDevice refuses WindowServer unless asked with these options (graphics/polaris/device.m) */
#define RX_DEVICE_OPTS 0x5043525843ull
/* mfws_polaris.h */
#define RX_FMT_V3D_TEX0 0x200
#define RX_FMT_V3D_TEX1 0x400
#define RX_KEY_COPY_IN (~1ull)
#define RX_KEY_COPY_OUT (~2ull)

enum {
    RX_REC_BYTES = 4 << 20, RX_SLOTS = 512, RX_SURFS = 96, RX_KEEP = 1024, RX_INPLACE = 64, RX_BATCH = 256,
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
} RxSurf;

static struct {
    volatile int state;      /* 0 not started, 1 opening, 2 up, 3 failed */
    id dev, queue;
    id last;                 /* the last command buffer committed (in keep) */
    id cb, enc;              /* the open command buffer and its compute encoder (owned), committed by rx_submit */
    int ndisp;               /* dispatches in it */
    id keep[RX_KEEP];        /* command buffers and per-draw buffers, released once the card is idle */
    int nkeep;
    struct { uint64_t key; int fmt; id pso; BOOL tried; } slot[RX_SLOTS];
    RxSurf surf[RX_SURFS];
    uint32_t inplace[RX_INPLACE]; /* BOs that queued work reads in Pi RAM (cleared once the card is idle) */
    int ninplace;                 /* > RX_INPLACE: too many to list */
    uint64_t tick, resident;
    uint64_t logAt, draws, uploads, upBytes, downs, downBytes, drops, evicts, waits, waitTicks, vramTex, v3dTex, stale;
    uint64_t syncs, syncWaits, submits, texCached, texBytes;
    struct { uint32_t handle, va; uint64_t gen, tick; } seen[64]; /* textures read in place, by generation */
    uint64_t texCheckAt, seenTick;
    struct { const char *why; uint64_t n, bytes; } lost[12];  /* writer syncs that forgot a copy's contents */
    struct { uint32_t handle, pitch, rows; uint64_t n, bytes; } lostDst[8];
    int noTexCache;          /* textures are always read in place unless /private/tmp/pectin_ws_rx_texcache exists:
                              * an app's surface can change without a new generation (stale Terminal text, round 2) */
    uint64_t throughAt;
    int through;             /* /private/tmp/pectin_ws_rx_through: write each draw back and forget it (diagnostic) */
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
static void rx_wait(void) {
    rx_submit();
    if (gRx.last) {
        const uint64_t t0 = mach_absolute_time();
        ((void (*)(id, SEL))objc_msgSend)(gRx.last, @selector(waitUntilCompleted));
        gRx.waits++;
        gRx.waitTicks += mach_absolute_time() - t0;
        gRx.last = nil;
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

/* Keep an object (owned: +1) until the card is idle. */
static void rx_keep(id o) {
    if (gRx.nkeep == RX_KEEP) rx_wait();
    gRx.keep[gRx.nkeep++] = o;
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
    rx_keep(cb); /* the reference taken in rx_encoder */
    gRx.last = cb;
    gRx.submits++;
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
    if (!buf) return nil;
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
static void rx_writeback(RxSurf *s) {
    if (s->buf && s->dirty) rx_copy(s, NO, s->x0, s->x1, s->y0, s->y1);
    s->dirty = 0;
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

/* A VRAM copy of the destination that holds 'need' (bytes x0, x1, rows y0, y1). */
static RxSurf *rx_dest(uint32_t handle, uint32_t va, uint32_t pitch, uint32_t rows, uint64_t gen, const uint32_t keep[2],
                       const uint32_t need[4]) {
    RxSurf *s = rx_find(handle, va);
    if (s && (s->pitch != pitch || s->rows != rows)) { /* the BO now holds another surface */
        rx_writeback(s);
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
        if (!lru) return NULL;
        rx_writeback(lru);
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
            if (!lru) return NULL;
            rx_writeback(lru);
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
                     gRx.resident / 1e6, (unsigned long long)gRx.waits, gRx.waitTicks / 54e3,
                     (unsigned long long)gRx.syncWaits, (unsigned long long)gRx.syncs,
                     (unsigned long long)gRx.submits, (unsigned long long)gRx.texCached, gRx.texBytes / 1e6);
    if (gRx.logAt) {
        char line[1024];
        int at = snprintf(line, sizeof(line), "rx lost by:");
        for (int k = 0; k < 12 && gRx.lost[k].why && at < (int)sizeof(line) - 80; k++)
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
    }
    gRx.logAt = now;
}

static int rx_draw(const struct mfws_rx_draw *r) {
    const struct mfws_rx_header *rh = r->rec;
    if (r->rec_bytes > RX_REC_BYTES || r->param_bytes > (64u << 10) || !r->groups_x || !r->groups_y) return 0;
    const uint32_t keep[2] = { r->handle[0], r->handle[1] };
    /* the rows and bytes this draw may read (blending) and change */
    const uint32_t bpp = r->dst_fmt == MFWS_FMT_RGBA16F ? 8u : 4u;
    int32_t ex = rh->ox + (int32_t)r->groups_x * 8, ey = rh->oy + (int32_t)r->groups_y * 8;
    if (ex > rh->clip[2]) ex = rh->clip[2];
    if (ey > rh->clip[3]) ey = rh->clip[3];
    if (ex <= rh->ox || ey <= rh->oy || rh->ox < 0 || rh->oy < 0) return 0;
    const uint32_t x0 = (uint32_t)rh->ox * bpp, x1 = (uint32_t)ex * bpp, y0 = (uint32_t)rh->oy, y1 = (uint32_t)ey;
    const uint32_t need[4] = { x0, x1, y0, y1 };
    RxSurf *d = rx_dest(r->handle[2], rh->va[2], (uint32_t)rh->dst_pitch, r->dst_rows, r->gen[2], keep, need);
    if (!d) return 0;
    d->used = ++gRx.tick;
    RxSurf *t[2] = { NULL, NULL };
    int fmt = r->dst_fmt;
    for (int i = 0; i < 2; i++) {
        if (r->handle[i]) t[i] = rx_containing(r->handle[i], rh->va[i]);
        /* the VRAM copy if it is whole and current (as for destinations); else the surface in place, once
         * changes only the copy has are back in Pi RAM */
        if (t[i] && !t[i]->dirty && (t[i]->awaiting || !r->gen[i] || t[i]->gen != r->gen[i])) t[i] = NULL;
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
    if (!pso) return 0;
    uint32_t pa = 0;
    id rb = rx_bytes(r->rec, r->rec_bytes, r->params, r->param_bytes, &pa);
    id e = rb ? rx_encoder() : nil;
    if (!e) return 0;
    rx_set(e, rb, 0, 0);
    rx_set(e, rb, pa, 1);
    for (int i = 0; i < 2; i++)
        if (t[i]) rx_set(e, t[i]->buf, rh->va[i] - t[i]->va, 2 + i);
    rx_set(e, d->buf, 0, 4);
    rx_dispatch(e, pso, r->groups_x, r->groups_y);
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
    while (k < 12 && gRx.lost[k].why && strcmp(gRx.lost[k].why, why)) k++;
    if (k < 12) { gRx.lost[k].why = why; gRx.lost[k].n++; gRx.lost[k].bytes += b; }
    int j = -1, least = 0;
    for (int i = 0; i < 8; i++) {
        if (gRx.lostDst[i].n && gRx.lostDst[i].handle == s->handle) { j = i; break; }
        if (gRx.lostDst[i].bytes < gRx.lostDst[least].bytes) least = i;
    }
    if (j < 0) { j = least; memset(&gRx.lostDst[j], 0, sizeof(gRx.lostDst[j])); gRx.lostDst[j].handle = s->handle; }
    gRx.lostDst[j].pitch = s->pitch; gRx.lostDst[j].rows = s->rows;
    gRx.lostDst[j].n++; gRx.lostDst[j].bytes += b;
}

static void rx_sync(const struct mfws_rx_draw *r) {
    RxSurf *hit[RX_SURFS];
    int n = 0;
    BOOL wait = r->drop || (r->nhandles == 0 && gRx.ninplace > 0);
    for (unsigned k = 0; k < r->nhandles && !wait; k++) wait = r->handles[k] && rx_inplace_has(r->handles[k]);
    for (int i = 0; i < RX_SURFS; i++) {
        RxSurf *s = &gRx.surf[i];
        if (!s->buf) continue;
        BOOL match = r->nhandles == 0;
        for (unsigned k = 0; k < r->nhandles && !match; k++) match = r->handles[k] && r->handles[k] == s->handle;
        if (!match) continue;
        wait |= s->dirty;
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
    gRx.syncWaits++;
    rx_wait(); /* the writebacks landed, and the card no longer reads anything the caller is about to change */
    if (r->drop)
        for (int i = 0; i < n; i++) { rx_free(hit[i]); gRx.drops++; }
}

static void rx_note(const struct mfws_rx_draw *r) {
    for (int i = 0; i < RX_SURFS; i++) {
        RxSurf *s = &gRx.surf[i];
        if (s->buf && s->awaiting && s->handle == r->handle[2]) { s->gen = r->gen[2]; s->awaiting = 0; }
    }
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
    if (st == 0 && __atomic_compare_exchange_n(&gRx.state, &st, 1, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        uint64_t th;
        if (pthread_create(&th, NULL, rx_open, NULL) != 0) __atomic_store_n(&gRx.state, 3, __ATOMIC_RELEASE);
        return 0;
    }
    if (st != 2) return 0;
    if (r->op == MFWS_RX_CHECK) return rx_pipeline(r->key, r->dst_fmt | RX_FMT_V3D_TEX0 | RX_FMT_V3D_TEX1) != nil;
    void *pool = objc_autoreleasePoolPush();
    const int ok = rx_draw(r);
    objc_autoreleasePoolPop(pool);
    return ok;
}

__attribute__((constructor)) static void rx_register(void) {
    mfws_set_rx(rx_hook);
    mfws_set_rx_drain(mfrp_desktop_barrier); /* AIR passes in flight write surfaces the card may use */
}

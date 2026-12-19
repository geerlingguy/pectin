/* polaris_rx.inc - mfws's RX 580 hook (mfws.h, mfws_set_rx): runs one draw on the Polaris card with the
 * compositor kernels of graphics/polaris/mfws_polaris.c, reading and writing WindowServer's surfaces in place
 * by V3D address. Opt-in: mfws calls the hook only while /private/tmp/pectin_ws_rx exists.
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

enum { RX_MFWSP_FMT_V3D = 0x100, RX_REC_BYTES = 4 << 20, RX_PARAM_BYTES = 16 << 10, RX_SLOTS = 512 };

static struct {
    volatile int state;      /* 0 not started, 1 opening, 2 up, 3 failed */
    id dev, queue, rec, par; /* the device, its queue, the draw record and parameter buffers (shared) */
    struct { uint64_t key; int fmt; id pso; BOOL tried; } slot[RX_SLOTS];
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
    id rec = dev ? ((id (*)(id, SEL, NSUInteger, NSUInteger))objc_msgSend)(dev, @selector(newBufferWithLength:options:),
                                                                            RX_REC_BYTES, 0) : nil;
    id par = dev ? ((id (*)(id, SEL, NSUInteger, NSUInteger))objc_msgSend)(dev, @selector(newBufferWithLength:options:),
                                                                            RX_PARAM_BYTES, 0) : nil;
    const BOOL ok = dev && q && rec && par &&
                    ((BOOL (*)(id, SEL, SEL))objc_msgSend)(dev, @selector(respondsToSelector:),
                                                          @selector(newPectinCompositorPipelineWithKey:format:error:));
    if (ok) {
        gRx.dev = dev; gRx.queue = q; gRx.rec = rec; gRx.par = par;
    }
    mfws_rx_logf("mfws: RX 580 compositor %s (class %s, accelerator %s)", ok ? "ready" : "NOT available",
                 cls ? "found" : "missing", svc ? "found" : "missing");
    __atomic_store_n(&gRx.state, ok ? 2 : 3, __ATOMIC_RELEASE);
    objc_autoreleasePoolPop(pool);
    return 0;
}

static id rx_pipeline(uint64_t key, int fmt) {
    const unsigned h = (unsigned)((key * 0x9e3779b97f4a7c15ull) >> 40) ^ (unsigned)fmt;
    for (unsigned i = 0; i < RX_SLOTS; i++) {
        unsigned s = (h + i) % RX_SLOTS;
        if (gRx.slot[s].tried && gRx.slot[s].key == key && gRx.slot[s].fmt == fmt) return gRx.slot[s].pso;
        if (!gRx.slot[s].tried) {
            id err = nil;
            id pso = ((id (*)(id, SEL, uint64_t, int, id *))objc_msgSend)(
                gRx.dev, @selector(newPectinCompositorPipelineWithKey:format:error:), key, fmt | RX_MFWSP_FMT_V3D, &err);
            gRx.slot[s].key = key; gRx.slot[s].fmt = fmt; gRx.slot[s].pso = pso; gRx.slot[s].tried = YES;
            mfws_rx_logf("mfws: RX kernel %016llx fmt %d: %s", (unsigned long long)key, fmt, pso ? "compiled" : "declined");
            return pso;
        }
    }
    return nil; /* table full: the V3D keeps the rest */
}

static int rx_hook(const struct mfws_rx_draw *r) {
    int st = __atomic_load_n(&gRx.state, __ATOMIC_ACQUIRE);
    if (st == 0 && __atomic_compare_exchange_n(&gRx.state, &st, 1, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        uint64_t th;
        if (pthread_create(&th, NULL, rx_open, NULL) != 0) __atomic_store_n(&gRx.state, 3, __ATOMIC_RELEASE);
        return 0;
    }
    if (st != 2) return 0;
    id pso = rx_pipeline(r->key, r->dst_fmt);
    if (!pso) return 0;
    if (r->check_only) return 1;
    if (r->rec_bytes > RX_REC_BYTES || r->param_bytes > RX_PARAM_BYTES || !r->groups_x || !r->groups_y) return 0;
    void *pool = objc_autoreleasePoolPush();
    memcpy(((void *(*)(id, SEL))objc_msgSend)(gRx.rec, @selector(contents)), r->rec, r->rec_bytes);
    memcpy(((void *(*)(id, SEL))objc_msgSend)(gRx.par, @selector(contents)), r->params, r->param_bytes);
    id cb = ((id (*)(id, SEL))objc_msgSend)(gRx.queue, @selector(commandBuffer));
    id e = cb ? ((id (*)(id, SEL))objc_msgSend)(cb, @selector(computeCommandEncoder)) : nil;
    int ok = 0;
    if (e) {
        ((void (*)(id, SEL, id))objc_msgSend)(e, @selector(setComputePipelineState:), pso);
        ((void (*)(id, SEL, id, NSUInteger, NSUInteger))objc_msgSend)(e, @selector(setBuffer:offset:atIndex:), gRx.rec, 0, 0);
        ((void (*)(id, SEL, id, NSUInteger, NSUInteger))objc_msgSend)(e, @selector(setBuffer:offset:atIndex:), gRx.par, 0, 1);
        const MTLSize grid = { r->groups_x, r->groups_y, 1 }, tg = { 64, 1, 1 };
        ((void (*)(id, SEL, MTLSize, MTLSize))objc_msgSend)(e, @selector(dispatchThreadgroups:threadsPerThreadgroup:), grid, tg);
        ((void (*)(id, SEL))objc_msgSend)(e, @selector(endEncoding));
        ((void (*)(id, SEL))objc_msgSend)(cb, @selector(commit));
        ((void (*)(id, SEL))objc_msgSend)(cb, @selector(waitUntilCompleted));
        ok = ((NSUInteger (*)(id, SEL))objc_msgSend)(cb, @selector(status)) == 4 /* MTLCommandBufferStatusCompleted */;
    }
    objc_autoreleasePoolPop(pool);
    return ok;
}

__attribute__((constructor)) static void rx_register(void) { mfws_set_rx(rx_hook); }

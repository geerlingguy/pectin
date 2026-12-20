/*
 * PectinPolaris: a compute-only Metal device for Polaris GPUs (RX 460,
 * Polaris 11) on PCIe1, stage 4c of the RX 460 Metal plan.
 *
 * The kernel's PectinPolarisAccelerator (drivers/pci/polaris_accel.cpp) owns
 * the GFX ring that `sudo pectin-amdgpu gfx-init` started; this plug-in opens
 * it as any user, maps the VRAM aperture and submits indirect buffers:
 *
 *   selector 0 INFO   -> ready, VRAM bytes, VRAM MiB, VRAM MC base,
 *                        client area offset, client area bytes, last fence
 *   selector 1 SUBMIT (IB MC address, dwords) -> fence
 *   selector 2 WAIT   (fence, timeout us)
 *   memory type 0     the VRAM aperture (BAR0), write-combined
 *
 * Buffers live in the client area of the aperture. The aperture is device
 * memory to the CPU: unaligned accesses and DC ZVA (memset, memcpy) fault on
 * it, so apps never get a pointer into it. Each shared buffer has a host
 * copy that -contents returns; before a command buffer uses a buffer its copy
 * is written to VRAM with aligned stores if it changed since the two last
 * agreed (a hash tells), and the ranges the GPU wrote are read back after.
 * Private buffers have no host copy.
 *
 * Blits run the plug-in's own Metal kernels (graphics/compiler/
 * mfcs_fill_buffer.metal and mfcs_copy_bytes.metal), compiled for gfx803 by
 * pectin-aco at build time (kernels.h). Every operation is one submission
 * that the command buffer waits for: correct before fast.
 *
 * Compute pipelines compile the function's AIR with paco_compile
 * (tools/graphics/amdgpu/aco, linked in as libpaco.a), once per threadgroup
 * size; see graphics/polaris/README.md for what isn't supported yet.
 *
 * Built by graphics/polaris/build.sh on the Mac. Until the kernel names this
 * bundle in the accelerator's MetalPluginName, tools load it directly
 * (polaris_metal_test.m).
 */
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <IOKit/IOKitLib.h>
#include <dlfcn.h>
#include <execinfo.h>
#include <signal.h>
#include <unistd.h>
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <mach/mach_vm.h>
#include <libkern/OSCacheControl.h>
#include <objc/runtime.h>
#include <os/lock.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>

#include "kernels.h" /* kPolarisFillPaco, kPolarisCopyPaco: PACO files (tools/graphics/amdgpu/paco.h) */
#include "../../tools/graphics/amdgpu/paco.h"
#include "../../tools/graphics/amdgpu/aco/paco_compile.h"
#include "mfws_polaris.h"
#include "air_polaris.h"

@interface _MTLDevice : NSObject
@end
@interface NSObject (PectinPolarisAIR)
- (id)bitcodeData; /* -[_MTLFunction bitcodeData]: the function's AIR module */
@end

/* Blocks from the app. The bundle's arm64e slice is this arm64 code
 * relabelled (graphics/metal/packaging), with no pointer authentication: in
 * an arm64e process a block's invoke pointer is signed, so it is stripped
 * (user addresses are below 2^47) before the call, as PectinMetal does. */
struct polaris_block {
    void *isa;
    int flags, reserved;
    void *invoke;
};
static void *block_invoke(id block) {
    return (void *)((uintptr_t)((struct polaris_block *)(void *)block)->invoke & 0x00007fffffffffffull);
}
static void call_block1(id block, id a) {
    if (block) ((void (*)(id, id))block_invoke(block))(block, a);
}
static void call_block2(id block, id a, id b) {
    if (block) ((void (*)(id, id, id))block_invoke(block))(block, a, b);
}
static void call_block3(id block, id a, id b, id c) {
    if (block) ((void (*)(id, id, id, id))block_invoke(block))(block, a, b, c);
}

/* Selectors these classes don't implement: answered with zeros and named on
 * stderr (once each), instead of an unrecognized-selector exception, so a
 * test run shows what Metal or an app expected. The signature comes from the
 * Metal protocol that declares the selector when there is one. */
static NSMethodSignature *polaris_signature(SEL sel, const char *const *protocols) {
    for (; protocols && *protocols; ++protocols) {
        Protocol *p = objc_getProtocol(*protocols);
        for (int required = 1; p && required >= 0; --required) {
            struct objc_method_description d = protocol_getMethodDescription(p, sel, required, YES);
            if (d.types) return [NSMethodSignature signatureWithObjCTypes:d.types];
        }
    }
    char enc[40] = "q@:";
    size_t n = 3;
    for (const char *c = sel_getName(sel); *c && n < sizeof enc - 1; ++c)
        if (*c == ':') enc[n++] = 'Q';
    enc[n] = 0;
    return [NSMethodSignature signatureWithObjCTypes:enc];
}
static void polaris_forward(id self, NSInvocation *inv) {
    const NSUInteger len = [[inv methodSignature] methodReturnLength];
    if (len && len <= 256) {
        uint8_t zero[256] = {0};
        [inv setReturnValue:zero];
    }
    static SEL seen[64];
    static unsigned count;
    const SEL sel = [inv selector];
    for (unsigned i = 0; i < count; ++i)
        if (seen[i] == sel) return;
    if (count < 64) seen[count++] = sel;
    fprintf(stderr, "PectinPolaris: -[%s %s] is not implemented; answered with zeros\n", object_getClassName(self),
            sel_getName(sel));
}
#define POLARIS_FORWARDING(...)                                                                                        \
    -(NSMethodSignature *)methodSignatureForSelector : (SEL)sel {                                                      \
        static const char *const kProtocols[] = {__VA_ARGS__, NULL};                                                   \
        NSMethodSignature *sig = [super methodSignatureForSelector:sel];                                               \
        return sig ? sig : polaris_signature(sel, kProtocols);                                                         \
    }                                                                                                                  \
    -(void)forwardInvocation : (NSInvocation *)inv { polaris_forward(self, inv); }

/* ------------------------------------------------------------------------- */
/* PM4 (gfx_v8_0.c, vid.h)                                                   */
/* ------------------------------------------------------------------------- */
static inline uint32_t pm4_type3(uint32_t op, uint32_t count) { return 3u << 30 | (count & 0x3fff) << 16 | (op & 0xff) << 8; }
static inline uint32_t pm4_compute(uint32_t op, uint32_t count) { return pm4_type3(op, count) | 1u << 1; }
enum {
    PM4_NOP = 0x10,
    PM4_DISPATCH_DIRECT = 0x15,
    PM4_SURFACE_SYNC = 0x43,
    PM4_EVENT_WRITE = 0x46,
    PM4_EVENT_WRITE_EOP = 0x47,
    PM4_SET_SH_REG = 0x76,
    PM4_SET_SH_REG_START = 0x2c00,
    mmCOMPUTE_START_X = 0x2e04,
    mmCOMPUTE_PGM_LO = 0x2e0c,
    mmCOMPUTE_PGM_RSRC1 = 0x2e12,
    mmCOMPUTE_RESOURCE_LIMITS = 0x2e15,
    mmCOMPUTE_USER_DATA_0 = 0x2e40,
};
/* TCL1, TC, TC write-back, scalar and instruction caches (emit_mem_sync in
 * tools/graphics/amdgpu/gfx8.cpp: SURFACE_SYNC on the GFX ring). */
#define COHER_ALL (1u << 22 | 1u << 23 | 1u << 18 | 1u << 27 | 1u << 29)
/* Between dispatches of one submission only the per-CU caches (vector L1,
 * scalar K$) can be stale: L2 is shared by every CU, the CPU's writes for the
 * whole submission land before it starts (the first dispatch invalidates L2
 * for them), and the kernel's end-of-pipe fence writes L2 back for the CPU. */
#define COHER_CU (1u << 22 | 1u << 27)

/* ------------------------------------------------------------------------- */
/* Device state: one GPU per process                                         */
/* ------------------------------------------------------------------------- */
enum {
    /* Each process's own block of the client area (selector 4 ALLOC):
     * indirect buffer, the built-in kernels, the scratch arena that binding
     * tables and setBytes: data of a batch are placed in, then the staging
     * area that host copies of buffers in GPU-only VRAM pass through. */
    kIbOffset = 0,
    kIbBytes = 64u << 10,
    kCodeOffset = 64u << 10,
    kArenaOffset = 128u << 10,
    kArenaBytes = 1u << 20,
    kStageOffset = kArenaOffset + kArenaBytes,
    kStageBytes = 8u << 20,
    kPrivateBytes = kStageOffset + kStageBytes,
    /* VRAM above the CPU's aperture that the kernel hands out (ALLOC flag 1):
     * all of it but the top 16 MiB (drivers/pci/polaris_accel.cpp) */
    kTopReserve = 16u << 20,
    /* Host-backed buffers up to this size go in the aperture when there is
     * room (the CPU copies them directly); larger ones, and read-only client
     * memory (a mmap'd model file), go above it and pass through staging. */
    kDirectMaxBytes = 32u << 20,
    kInlineBytes = 4096, /* Metal's limit for setBytes:length:atIndex: */
    kAlign = 4096,
};

typedef struct {
    struct paco_header h;
    uint64_t codeOffset; /* aperture offset */
} PolarisKernel;

static struct {
    io_connect_t conn;
    io_service_t service;
    uint64_t registryID;
    volatile uint8_t *vram;   /* aperture mapping */
    uint64_t apertureBytes;
    uint64_t vramBytes, fbMc, clientOffset, clientBytes;
    uint64_t vramTotal;       /* all VRAM; vramBytes is the aperture's share */
    uint64_t highBytes;       /* GPU-only VRAM above the aperture, 0 with an older kernel */
    uint64_t priv;            /* this process's block: IB, code, arena */
    char model[64];           /* the accelerator's model property */
    os_unfair_lock heapLock;  /* allocated */
    uint64_t allocated;
    os_unfair_lock gpuLock;   /* the batch and submissions */
    PolarisKernel fill, copy;
    uint64_t commitGen;       /* counts commits, for once-per-commit upload and readback */
    int ready;
} gPol = {.heapLock = OS_UNFAIR_LOCK_INIT, .gpuLock = OS_UNFAIR_LOCK_INIT};

static void polaris_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void polaris_log(const char *fmt, ...) {
    if (!getenv("PECTIN_POLARIS_TRACE")) return;
    va_list ap;
    va_start(ap, fmt);
    fprintf(stderr, "[PectinPolaris] ");
    vfprintf(stderr, fmt, ap);
    fprintf(stderr, "\n");
    va_end(ap);
}

/* With PECTIN_POLARIS_TRACE: on a crash, print the stack to stderr (a GUI-less
 * process over SSH gets no crash report, and lldb can't attach there). */
static void polaris_crash(int sig) {
    static const char hdr[] = "[PectinPolaris] crashed, stack:\n";
    write(2, hdr, sizeof hdr - 1);
    void *frames[64];
    const int n = backtrace(frames, 64);
    backtrace_symbols_fd(frames, n, 2);
    signal(sig, SIG_DFL);
    raise(sig);
}
static void polaris_trace_crashes(void) {
    if (!getenv("PECTIN_POLARIS_TRACE")) return;
    const int sigs[] = {SIGABRT, SIGSEGV, SIGBUS, SIGILL, SIGTRAP, SIGFPE};
    for (size_t i = 0; i < sizeof sigs / sizeof sigs[0]; ++i) signal(sigs[i], polaris_crash);
}

/* Aligned accesses only: the aperture is device memory. */
static inline volatile uint32_t *vram32(uint64_t offset) { return (volatile uint32_t *)(gPol.vram + offset); }
static inline uint64_t vram_mc(uint64_t offset) { return gPol.fbMc + offset; }
static inline void vram_barrier(void) { __asm__ volatile("dsb sy" ::: "memory"); }

static uint64_t hash_bytes(const void *p, uint64_t n) {
    const uint8_t *b = (const uint8_t *)p;
    uint64_t h = 0x9e3779b97f4a7c15ull ^ n;
    for (uint64_t i = 0; i < n / 8; ++i) {
        uint64_t w;
        memcpy(&w, b + 8 * i, 8);
        h ^= w;
        h *= 0xff51afd7ed558ccdull;
        h ^= h >> 32;
    }
    if (n & 7) {
        uint64_t w = 0;
        memcpy(&w, b + (n & ~7ull), n & 7);
        h ^= w;
        h *= 0xff51afd7ed558ccdull;
    }
    return h;
}
/* Bulk CPU access to the aperture. Each store or load instruction becomes a
 * PCIe transaction of its own (the aperture behaves as Device memory: no
 * gathering, unaligned accesses fault), so wider instructions move more per
 * round trip: 8-byte accesses gave about 70 MB/s of uploads. The width is
 * 64 bytes (four NEON registers per instruction) unless
 * PECTIN_POLARIS_BAR_BYTES says 8 or 16. */
static unsigned gBarBytes = 64;
static void bar_width_from_env(void) {
    const char *e = getenv("PECTIN_POLARIS_BAR_BYTES");
    if (e && (atoi(e) == 8 || atoi(e) == 16)) gBarBytes = (unsigned)atoi(e);
}
static inline void bar_put8(volatile uint8_t *d, const uint8_t *s) {
    uint64_t w;
    memcpy(&w, s, 8);
    *(volatile uint64_t *)d = w;
}
static inline void bar_get8(uint8_t *d, const volatile uint8_t *s) {
    const uint64_t w = *(const volatile uint64_t *)s;
    memcpy(d, &w, 8);
}
static inline void bar_put16(volatile uint8_t *d, const uint8_t *s) {
    uint64_t a, b;
    memcpy(&a, s, 8);
    memcpy(&b, s + 8, 8);
    __asm__ volatile("stp %x0, %x1, [%x2]" ::"r"(a), "r"(b), "r"(d) : "memory");
}
static inline void bar_get16(uint8_t *d, const volatile uint8_t *s) {
    uint64_t a, b;
    __asm__ volatile("ldp %x0, %x1, [%x2]" : "=r"(a), "=r"(b) : "r"(s) : "memory");
    memcpy(d, &a, 8);
    memcpy(d + 8, &b, 8);
}
static inline void bar_put64(volatile uint8_t *d, const uint8_t *s) {
    __asm__ volatile("ld1 {v28.16b, v29.16b, v30.16b, v31.16b}, [%x1]\n\t"
                     "st1 {v28.16b, v29.16b, v30.16b, v31.16b}, [%x0]"
                     ::"r"(d), "r"(s) : "v28", "v29", "v30", "v31", "memory");
}
static inline void bar_get64(uint8_t *d, const volatile uint8_t *s) {
    __asm__ volatile("ld1 {v28.16b, v29.16b, v30.16b, v31.16b}, [%x1]\n\t"
                     "st1 {v28.16b, v29.16b, v30.16b, v31.16b}, [%x0]"
                     ::"r"(d), "r"(s) : "v28", "v29", "v30", "v31", "memory");
}

/* host memory of any alignment and length (a client's, for
 * newBufferWithBytesNoCopy:) to VRAM at an 8-byte aligned offset, and back;
 * a partial last word is padded with zeros / only partly copied back */
static void vram_write_any(uint64_t offset, const void *src, uint64_t n) {
    volatile uint8_t *d = gPol.vram + offset;
    const uint8_t *b = (const uint8_t *)src;
    uint64_t i = 0;
    const unsigned w = gBarBytes;
    for (; i + 8 <= n && ((offset + i) & (w - 1)); i += 8) bar_put8(d + i, b + i);
    if (w == 64)
        for (; i + 64 <= n; i += 64) bar_put64(d + i, b + i);
    else if (w == 16)
        for (; i + 16 <= n; i += 16) bar_put16(d + i, b + i);
    for (; i + 8 <= n; i += 8) bar_put8(d + i, b + i);
    if (n & 7) {
        uint64_t last = 0;
        memcpy(&last, b + i, n & 7);
        *(volatile uint64_t *)(d + i) = last;
    }
}
static void vram_read_any(void *dst, uint64_t offset, uint64_t n) {
    const volatile uint8_t *s = gPol.vram + offset;
    uint8_t *b = (uint8_t *)dst;
    uint64_t i = 0;
    const unsigned w = gBarBytes;
    for (; i + 8 <= n && ((offset + i) & (w - 1)); i += 8) bar_get8(b + i, s + i);
    if (w == 64)
        for (; i + 64 <= n; i += 64) bar_get64(b + i, s + i);
    else if (w == 16)
        for (; i + 16 <= n; i += 16) bar_get16(b + i, s + i);
    for (; i + 8 <= n; i += 8) bar_get8(b + i, s + i);
    if (n & 7) {
        const uint64_t last = *(const volatile uint64_t *)(s + i);
        memcpy(b + i, &last, n & 7);
    }
}
/* A BAR read is a PCIe round trip per access, and one core keeps only a few in flight:
 * a large readback (llama.cpp's logits, 500 KiB a token) goes faster split over cores. */
static void vram_read_parallel(void *dst, uint64_t offset, uint64_t n) {
    static int threads = -1;
    if (threads < 0) {
        const char *e = getenv("PECTIN_POLARIS_READ_THREADS");
        threads = e ? atoi(e) : 4;
        if (threads < 1) threads = 1;
        if (threads > 8) threads = 8;
    }
    if (threads == 1 || n < (256u << 10)) {
        vram_read_any(dst, offset, n);
        return;
    }
    const uint64_t chunk = ((n + threads - 1) / threads + 63) & ~63ull;
    uint8_t *d = (uint8_t *)dst;
    dispatch_apply((size_t)threads, dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^(size_t i) {
        const uint64_t a = i * chunk;
        if (a >= n) return;
        const uint64_t len = a + chunk > n ? n - a : chunk;
        vram_read_any(d + a, offset + a, len);
    });
}
/* n a multiple of 8, offset 8-byte aligned */
static void vram_write(uint64_t offset, const void *src, uint64_t n) { vram_write_any(offset, src, n); }

/* --- host memory (selector 6 HOSTALLOC): contiguous Pi RAM the GPU reaches
 * at its PCIe bus address (gfx-init's AGP aperture). Uploads and readbacks
 * go through it with one GPU copy each, instead of CPU accesses across PCIe
 * (~100 MB/s). Mapped write-combined, or cacheable with
 * PECTIN_POLARIS_HOST_CACHED=1; lines are flushed around GPU use either way. --- */
static struct {
    volatile uint8_t *cpu; /* NULL: no host memory (an older kernel, or it failed its check) */
    uint64_t mc, bytes, index, minBytes;
    int cached;
} gHost;
/* Round 26-28 (host-test): a CPU store to the "write-combined" mapping was
 * not visible to the GPU after a dsb, nor after sys_dcache_flush (a no-op on
 * arm64 macOS, whose DMA is coherent): the mapping is cacheable and the Pi's
 * PCIe doesn't snoop. Clean and invalidate by VA to the point of coherency
 * around every GPU use. */
static void dc_civac(const volatile void *p, uint64_t n) {
    const uintptr_t end = (uintptr_t)p + n;
    for (uintptr_t a = (uintptr_t)p & ~63ull; a < end; a += 64) __asm__ volatile("dc civac, %0" ::"r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}
#define sys_dcache_flush(p, n) dc_civac((p), (n))
static void host_write(uint64_t offset, const void *src, uint64_t n) {
    volatile uint8_t *d = gHost.cpu + offset;
    if (gHost.cached) {
        memcpy((void *)d, src, n);
    } else {
        const uint8_t *b = (const uint8_t *)src;
        uint64_t i = 0;
        for (; i + 64 <= n; i += 64) bar_put64(d + i, b + i);
        for (; i + 8 <= n; i += 8) bar_put8(d + i, b + i);
        if (n & 7) {
            uint64_t last = 0;
            memcpy(&last, b + i, n & 7);
            *(volatile uint64_t *)(d + i) = last;
        }
    }
    sys_dcache_flush((void *)d, (size_t)((n + 7) & ~7ull));
}
static void host_read(void *dst, uint64_t offset, uint64_t n) {
    const volatile uint8_t *s = gHost.cpu + offset;
    sys_dcache_flush((void *)s, (size_t)n); /* drop lines cached before the GPU wrote */
    if (gHost.cached) {
        memcpy(dst, (const void *)s, n);
        return;
    }
    uint8_t *b = (uint8_t *)dst;
    uint64_t i = 0;
    for (; i + 64 <= n; i += 64) bar_get64(b + i, s + i);
    for (; i + 8 <= n; i += 8) bar_get8(b + i, s + i);
    if (n & 7) {
        const uint64_t last = *(const volatile uint64_t *)(s + i);
        memcpy(b + i, &last, n & 7);
    }
}

/* --- VRAM: the kernel allocates (PectinPolarisAccelerator ALLOC/FREE), so
 * processes using the GPU at once get separate ranges; a process's blocks
 * are freed when it exits. --- */
static int heap_alloc_in(uint64_t size, int high, uint64_t *offset) {
    const uint64_t in[2] = {size, high ? 1u : 0u};
    uint64_t out = 0;
    uint32_t n = 1;
    if (IOConnectCallScalarMethod(gPol.conn, 4, in, 2, &out, &n) != KERN_SUCCESS) return 0;
    *offset = out;
    os_unfair_lock_lock(&gPol.heapLock);
    gPol.allocated += size;
    os_unfair_lock_unlock(&gPol.heapLock);
    return 1;
}
/* CPU-visible VRAM (in the aperture) */
static int heap_alloc(uint64_t size, uint64_t *offset) { return heap_alloc_in(size, 0, offset); }
/* Anywhere, the preferred kind first; *high says which it got. */
static int heap_alloc_any(uint64_t size, int preferHigh, uint64_t *offset, int *high) {
    if (preferHigh && gPol.highBytes && heap_alloc_in(size, 1, offset)) {
        *high = 1;
        return 1;
    }
    if (heap_alloc_in(size, 0, offset)) {
        *high = 0;
        return 1;
    }
    if (!preferHigh && gPol.highBytes && heap_alloc_in(size, 1, offset)) {
        *high = 1;
        return 1;
    }
    return 0;
}
static void heap_free(uint64_t offset, uint64_t size) {
    IOConnectCallScalarMethod(gPol.conn, 5, &offset, 1, NULL, NULL);
    os_unfair_lock_lock(&gPol.heapLock);
    gPol.allocated -= size;
    os_unfair_lock_unlock(&gPol.heapLock);
}

/* --- submission ---
 * Two slots of indirect buffer + arena: while the GPU runs one command
 * buffer's submission (not waited for, see commit), the next one is recorded
 * into the other slot. A slot is reused only after its last submission's
 * fence. */
static double now_s(void);
static uint64_t gSlotIb[2], gSlotArena[2];
static uint32_t gSlotFence[2];
static int gSlot, gAsyncSlots; /* gAsyncSlots: the second slot exists */
static double gWaitAll; /* every fence wait, stats */
static volatile uint32_t gSubmitted, gCompleted; /* last fence submitted / known complete */
static int gpu_wait(uint32_t fence);
static void slot_ready(void) {
    if (gSlotFence[gSlot]) gpu_wait(gSlotFence[gSlot]);
}
/* Submits dwords of ib from the current slot; returns the fence, 0 on failure. */
static uint32_t gpu_submit(const uint32_t *ib, uint32_t dwords) {
    slot_ready();
    const uint64_t ibOffset = gSlotIb[gSlot];
    vram_write_any(ibOffset, ib, 4ull * dwords);
    vram_barrier();
    const uint64_t in[2] = {vram_mc(ibOffset), dwords};
    uint64_t fence = 0;
    uint32_t n = 1;
    kern_return_t kr = IOConnectCallScalarMethod(gPol.conn, 1, in, 2, &fence, &n);
    if (kr != KERN_SUCCESS || !fence) {
        polaris_log("SUBMIT failed: 0x%x", kr);
        return 0;
    }
    gSlotFence[gSlot] = (uint32_t)fence;
    gSubmitted = (uint32_t)fence;
    if (gAsyncSlots) gSlot ^= 1;
    return (uint32_t)fence;
}
static int gpu_fence_done(uint32_t fence) { return (int32_t)(gCompleted - fence) >= 0; }
/* Waits for a fence. No gpuLock needed: reads the fence word, or the kernel's WAIT. */
static int gpu_wait_inner(uint32_t fence);
static int gpu_wait(uint32_t fence) {
    if (!fence || gpu_fence_done(fence)) return 1;
    const double t0 = now_s();
    const int ok = gpu_wait_inner(fence);
    gWaitAll += now_s() - t0;
    return ok;
}
static int gpu_wait_inner(uint32_t fence) {
    kern_return_t kr;
    uint32_t n;
    /* One submission can hold a whole command buffer: a 3B model's 512-token
     * prompt batch runs for several seconds, so the default wait is 60 s
     * (PECTIN_POLARIS_WAIT_S overrides it). */
    static uint64_t waitUs;
    if (!waitUs) {
        const char *e = getenv("PECTIN_POLARIS_WAIT_S");
        const long s = e ? strtol(e, NULL, 10) : 0;
        waitUs = (s > 0 ? (uint64_t)s : 60) * 1000000ull;
    }
    /* The kernel's WAIT polls every 50 us for 2 ms and then sleeps in 1 ms steps, which
     * oversleeps on long command buffers. The fence word lives in gfx-init's area at the top
     * of the aperture (writeback + 192, tools/graphics/amdgpu/gfx8.cpp), which this process
     * has mapped, so spin on it here; it is only trusted once it has matched what WAIT
     * returned. PECTIN_POLARIS_POLL=0 turns this off. */
    static volatile int poll = -1;
    static uint64_t fenceOff;
    if (poll < 0) {
        const char *e = getenv("PECTIN_POLARIS_POLL");
        poll = !e || atoi(e) ? 2 : 0;
        fenceOff = gPol.clientOffset + gPol.clientBytes + (64u << 10) + 192u;
        if (fenceOff + 4 > gPol.apertureBytes) poll = 0;
    }
    if (poll == 1) {
        const volatile uint32_t *f = (const volatile uint32_t *)(gPol.vram + fenceOff);
        const double p0 = now_s();
        for (uint64_t spins = 0;; ++spins) {
            const uint32_t now = *f;
            if ((int32_t)(now - fence) >= 0) {
                if ((int32_t)(now - gCompleted) > 0) gCompleted = now;
                return 1;
            }
            if ((spins & 1023) == 1023 && now_s() - p0 > 5.0) break; /* WAIT takes over */
        }
    }
    const uint64_t w[2] = {fence, waitUs};
    uint64_t last = 0;
    n = 1;
    const CFTimeInterval t0 = CFAbsoluteTimeGetCurrent();
    kr = IOConnectCallScalarMethod(gPol.conn, 2, w, 2, &last, &n);
    if (kr == KERN_SUCCESS && poll == 1 && (uint32_t)last != *(const volatile uint32_t *)(gPol.vram + fenceOff))
        poll = 0; /* not the fence word after all */
    if (kr == KERN_SUCCESS && poll == 2 && (uint32_t)last == *(const volatile uint32_t *)(gPol.vram + fenceOff)) {
        poll = 1;
        polaris_log("polling the fence at aperture offset 0x%llx", (unsigned long long)fenceOff);
    }
    if (kr != KERN_SUCCESS) {
        fprintf(stderr, "[PectinPolaris] WAIT for fence %llu failed after %.1f s: 0x%x\n",
                (unsigned long long)fence, CFAbsoluteTimeGetCurrent() - t0, kr);
        return 0;
    }
    if ((int32_t)((uint32_t)last - gCompleted) > 0) gCompleted = (uint32_t)last;
    if (!gpu_fence_done(fence)) gCompleted = fence;
    return 1;
}
static void gpu_wait_idle(void) { gpu_wait(gSubmitted); }
static int gpu_submit_and_wait(const uint32_t *ib, uint32_t dwords) {
    const uint32_t fence = gpu_submit(ib, dwords);
    return fence && gpu_wait(fence);
}

/* --- batches: the operations of a command buffer go into one indirect
 * buffer, submitted when it or the arena fills up and at the end of the
 * command buffer. Holds gpuLock. --- */
static struct {
    uint32_t dw[kIbBytes / 4];
    uint32_t n, dispatches;
    uint64_t arena; /* bytes of the arena in use */
} gBatch;

static inline void ib_emit(uint32_t v) { gBatch.dw[gBatch.n++] = v; }
static void ib_sh_regs(uint32_t reg, const uint32_t *v, uint32_t count) {
    ib_emit(pm4_compute(PM4_SET_SH_REG, count));
    ib_emit(reg - PM4_SET_SH_REG_START);
    for (uint32_t i = 0; i < count; ++i) ib_emit(v[i]);
}
/* PECTIN_POLARIS_STATS: where a process's GPU time went, printed at exit */
static struct {
    double prepare, record, gpu, finish;
    uint64_t commits, submits, asyncSubmits, dispatches, uploaded, staged;
    double hashT, readT, hostT;
    uint64_t hashed, readBytes, hostUp, hostDown;
} gStats;
static void print_stats(void) {
    fprintf(stderr,
            "[PectinPolaris] %llu commits, %llu submissions, %llu dispatches; upload %.1f ms (%.1f MiB, %.1f MiB "
            "of it staged), record %.1f ms, GPU wait %.1f ms, readback %.1f ms; %llu submissions not waited for\n",
            (unsigned long long)gStats.commits, (unsigned long long)gStats.submits,
            (unsigned long long)gStats.dispatches, gStats.prepare * 1e3, gStats.uploaded / 1048576.0,
            gStats.staged / 1048576.0, gStats.record * 1e3, gStats.gpu * 1e3, gStats.finish * 1e3,
            (unsigned long long)gStats.asyncSubmits);
    fprintf(stderr, "[PectinPolaris] all fence waits %.1f ms\n", gWaitAll * 1e3);
    fprintf(stderr, "[PectinPolaris] hashing %.1f ms (%.1f MiB), readback reads %.1f ms (%.1f MiB)\n",
            gStats.hashT * 1e3, gStats.hashed / 1048576.0, gStats.readT * 1e3, gStats.readBytes / 1048576.0);
    fprintf(stderr, "[PectinPolaris] host memory: %.1f MiB up, %.1f MiB down through it, CPU copies %.1f ms\n",
            gStats.hostUp / 1048576.0, gStats.hostDown / 1048576.0, gStats.hostT * 1e3);
}
static double now_s(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}
static uint64_t hash_bytes_timed(const void *p, uint64_t n) {
    const double t0 = now_s();
    const uint64_t h = hash_bytes(p, n);
    gStats.hashT += now_s() - t0;
    gStats.hashed += n;
    return h;
}

/* PECTIN_POLARIS_PROFILE=1 (debug): every operation is its own submission,
 * timed from submit to fence; at exit, the time per kernel. Includes one
 * submit and wait per operation (see the fill/copy rows for that cost). */
enum { kProfMax = 256 };
static struct {
    char name[96];
    uint64_t count;
    double total, max;
} gProf[kProfMax];
static int gProfCount;
static void prof_add(const char *name, double dt) {
    int i = 0;
    while (i < gProfCount && strcmp(gProf[i].name, name)) ++i;
    if (i == gProfCount) {
        if (gProfCount == kProfMax) return;
        snprintf(gProf[gProfCount++].name, sizeof gProf[0].name, "%s", name);
    }
    gProf[i].count++;
    gProf[i].total += dt;
    if (dt > gProf[i].max) gProf[i].max = dt;
}
static int prof_cmp(const void *a, const void *b) {
    const double x = ((const typeof(gProf[0]) *)a)->total, y = ((const typeof(gProf[0]) *)b)->total;
    return x < y ? 1 : x > y ? -1 : 0;
}
static void print_prof(void) {
    qsort(gProf, (size_t)gProfCount, sizeof gProf[0], prof_cmp);
    double all = 0;
    for (int i = 0; i < gProfCount; ++i) all += gProf[i].total;
    fprintf(stderr, "[PectinPolaris] PROFILE %.1f ms in all\n", all * 1e3);
    for (int i = 0; i < gProfCount && i < 30; ++i)
        fprintf(stderr, "[PectinPolaris] PROFILE %8.1f ms %5.1f%% %6llu x avg %7.1f us max %7.1f us  %s\n",
                gProf[i].total * 1e3, 100 * gProf[i].total / (all > 0 ? all : 1), (unsigned long long)gProf[i].count,
                gProf[i].total / gProf[i].count * 1e6, gProf[i].max * 1e6, gProf[i].name);
}
/* PECTIN_POLARIS_PROFILE=gpu: GPU timestamps (EVENT_WRITE_EOP, BOTTOM_OF_PIPE_TS, 64-bit GPU
 * clock) after every dispatch of a batch, so a kernel's time is measured inside the batch it
 * normally runs in, without a submission per operation. The clock is the 27 MHz reference. */
enum { kTsMax = 512, kTsHz = 27000000 };
static int gTsMode = -1;
static struct {
    uint32_t n;
    uint64_t at;               /* VRAM offset of the batch's timestamp slots */
    const char *name[kTsMax];  /* name of dispatch i of the batch */
} gTs;
static const char *gTsNext;    /* set by record_op before a dispatch */
static int ts_mode(void) {
    if (gTsMode < 0) {
        const char *e = getenv("PECTIN_POLARIS_PROFILE");
        gTsMode = e && !strcmp(e, "gpu");
    }
    return gTsMode;
}
static void ts_emit(uint64_t mc) {
    ib_emit(pm4_type3(PM4_EVENT_WRITE_EOP, 4));
    ib_emit(0x28u | 5u << 8);                    /* BOTTOM_OF_PIPE_TS, EVENT_INDEX 5 */
    ib_emit((uint32_t)mc);
    ib_emit(((uint32_t)(mc >> 32) & 0xffff) | 3u << 29); /* DATA_SEL 3: 64-bit GPU clock */
    ib_emit(0);
    ib_emit(0);
}
/* Host memory completion marker: the GPU's fence lands in VRAM, and the Pi's
 * PCIe can hand the GPU's earlier writes to host RAM to the memory system
 * after the CPU has already seen that fence (round 29: a 64 KiB copy into host
 * memory read back partly stale). So after copies into host memory the batch
 * ends with an end-of-pipe write of a sequence number to host memory (after
 * the L2 writeback), and the CPU waits for that word before reading. */
static uint32_t gHostSeq;
static void host_marker_emit(uint32_t seq) {
    const uint64_t mc = gHost.mc + gHost.bytes; /* the page after the staging area */
    ib_emit(pm4_type3(PM4_EVENT_WRITE_EOP, 4));
    ib_emit(0x14u | 5u << 8 | 1u << 15 | 1u << 17); /* CACHE_FLUSH_AND_INV_TS_EVENT, TC_WB + TC_ACTION */
    ib_emit((uint32_t)mc);
    ib_emit(((uint32_t)(mc >> 32) & 0xffff) | 1u << 29); /* DATA_SEL 1: 32-bit data */
    ib_emit(seq);
    ib_emit(0);
}
static int host_marker_wait(uint32_t seq) {
    volatile uint32_t *m = (volatile uint32_t *)(gHost.cpu + gHost.bytes);
    const double t0 = now_s();
    for (;;) {
        __asm__ volatile("dc civac, %0\n\tdsb sy" ::"r"(m) : "memory");
        if (*m == seq) return 1;
        if (now_s() - t0 > 2.0) {
            polaris_log("host memory marker %u never arrived (have %u)", seq, *m);
            return 0;
        }
    }
}
static void gpu_ts_after_dispatch(void) {
    if (!ts_mode() || gTs.n + 1 >= kTsMax) return;
    if (!gTs.n) {
        /* slot 0: the batch's start (after the first dispatch was queued: CP is idle before it) */
        gTs.at = gSlotArena[gSlot] + kArenaBytes - kTsMax * 8u;
    }
    gTs.name[gTs.n] = gTsNext ? gTsNext : "(dispatch)";
    ts_emit(vram_mc(gTs.at + 8u * (gTs.n + 1)));
    gTs.n++;
}
static void ts_batch_start(void) {
    if (!ts_mode()) return;
    gTs.n = 0;
    gTs.at = gSlotArena[gSlot] + kArenaBytes - kTsMax * 8u;
    ts_emit(vram_mc(gTs.at));
}
static void ts_batch_done(void) {
    if (!ts_mode() || !gTs.n) return;
    uint64_t t[kTsMax];
    vram_read_any(t, gTs.at, 8u * (gTs.n + 1));
    for (uint32_t i = 0; i < gTs.n; ++i)
        if (t[i + 1] >= t[i]) prof_add(gTs.name[i], (double)(t[i + 1] - t[i]) / kTsHz);
    gTs.n = 0;
}
static int batch_flush(void) {
    int ok = 1;
    if (gBatch.n) {
        while (gBatch.n & 7) ib_emit(pm4_type3(PM4_NOP, 0x3fff));
        polaris_log("submit: %u dwords, %u dispatches", gBatch.n, gBatch.dispatches);
        const int tsSlot = gSlot;
        const double t0 = now_s();
        ok = gpu_submit_and_wait(gBatch.dw, gBatch.n);
        gStats.gpu += now_s() - t0;
        if (ok) {
            const int cur = gSlot;
            gSlot = tsSlot; /* the timestamps are in the arena of the slot just run */
            ts_batch_done();
            gSlot = cur;
        }
        gTs.n = 0;
        gStats.submits++;
        gStats.dispatches += gBatch.dispatches;
    }
    gBatch.n = gBatch.dispatches = 0;
    gBatch.arena = 0;
    return ok;
}
/* Submits the batch without waiting (the end of a command buffer whose
 * results nobody reads back now); returns its fence, or 0 if nothing was
 * submitted. *ok is 0 on a failed submission. */
static uint32_t batch_flush_async(int *ok) {
    uint32_t fence = 0;
    *ok = 1;
    if (gBatch.n) {
        while (gBatch.n & 7) ib_emit(pm4_type3(PM4_NOP, 0x3fff));
        polaris_log("submit (async): %u dwords, %u dispatches", gBatch.n, gBatch.dispatches);
        fence = gpu_submit(gBatch.dw, gBatch.n);
        *ok = fence != 0;
        gTs.n = 0;
        gStats.submits++;
        gStats.asyncSubmits++;
        gStats.dispatches += gBatch.dispatches;
    }
    gBatch.n = gBatch.dispatches = 0;
    gBatch.arena = 0;
    return fence;
}
/* Room for one dispatch with arenaBytes of tables and data (each piece
 * rounded to 256 bytes). */
static int batch_reserve(uint64_t arenaBytes) {
    if (!gBatch.n && !gBatch.arena) slot_ready(); /* a fresh batch: its slot's last submission must be done */
    if (gBatch.n + 64 <= kIbBytes / 4 && gBatch.arena + arenaBytes <= kArenaBytes - (ts_mode() ? kTsMax * 8u : 0u)) return 1;
    return batch_flush();
}
/* Places data in the arena; returns its MC address. */
static uint64_t arena_put(const void *data, uint32_t length) {
    const uint64_t at = gSlotArena[gSlot] + gBatch.arena;
    vram_write_any(at, data, length); /* pads to 8 bytes; pieces are 256-byte aligned */
    gBatch.arena += (length + 255u) & ~255u;
    return vram_mc(at);
}
static uint64_t arena_need(uint32_t length) { return (length + 255u) & ~255u; }

/* A binding table entry: VRAM (MC) address and size of the buffer at a
 * Metal [[buffer(n)]] slot. */
typedef struct {
    uint64_t addr;
    uint32_t size;
} PolarisBinding;

/* Adds a dispatch of groups[0..2] threadgroups of the code at codeOffset with
 * the given binding table (batch_reserve first, with room for the table).
 * partial[i], if not 0, is the size of the last threadgroup in dimension i
 * (dispatchThreads: with a grid that isn't a multiple of the threadgroup
 * size). */
/* Set around batch_dispatch for a dispatch that may overlap the one before
 * it (a concurrent compute encoder with no memory barrier in between): no
 * wait for the previous dispatch and no cache invalidate. */
static int gDispatchConcurrent;
static uint64_t batch_dispatch(uint64_t codeOffset, const struct paco_header *h, const PolarisBinding table[PACO_TABLE_SLOTS],
                           const uint32_t groups[3], const uint32_t partial[3]) {
    /* only the slots the kernel declares (up to the highest): every byte goes through the BAR */
    const uint32_t slots = h->buffer_mask ? 32u - (uint32_t)__builtin_clz(h->buffer_mask) : PACO_TABLE_SLOTS;
    uint32_t entries[PACO_TABLE_SLOTS * 4];
    for (uint32_t s = 0; s < slots; ++s) {
        entries[4 * s] = (uint32_t)table[s].addr;
        entries[4 * s + 1] = (uint32_t)(table[s].addr >> 32);
        entries[4 * s + 2] = table[s].size;
        entries[4 * s + 3] = 0;
    }
    const uint64_t tableMc = arena_put(entries, slots * 16u);
    vram_barrier();
    const int first = !gBatch.dispatches;
    if (first) ts_batch_start();
    static int fullSync = -1;
    if (fullSync < 0) fullSync = getenv("PECTIN_POLARIS_FULLSYNC") != NULL; /* debug: L2 too, every dispatch */
    const int overlap = gDispatchConcurrent && !first && !fullSync && !ts_mode(); /* GPU timestamps need one at a time */
    /* debug: PECTIN_POLARIS_CONCURRENT_SKIP bits for an overlapping dispatch:
     * 1 no wait for the previous one, 2 no cache invalidate (default 3) */
    static int skip = -1;
    if (skip < 0) skip = getenv("PECTIN_POLARIS_CONCURRENT_SKIP") ? atoi(getenv("PECTIN_POLARIS_CONCURRENT_SKIP")) : 3;
    /* With async submission the previous submission may still be running when this one starts
     * (the ring does not wait between indirect buffers), so the first dispatch waits too. */
    static int submitWait = -1; /* PECTIN_POLARIS_SUBMIT_WAIT=0: off (A/B only; consecutive submissions may overlap) */
    if (submitWait < 0) submitWait = !getenv("PECTIN_POLARIS_SUBMIT_WAIT") || atoi(getenv("PECTIN_POLARIS_SUBMIT_WAIT"));
    if ((gBatch.dispatches++ || (gAsyncSlots && submitWait)) && !(overlap && (skip & 1))) {
        /* the previous dispatch finishes before this one starts (Metal's
         * serial dispatch type, or a memory barrier): EVENT_WRITE CS_PARTIAL_FLUSH */
        ib_emit(pm4_type3(PM4_EVENT_WRITE, 0));
        ib_emit(7u | 4u << 8);
    }
    if (!(overlap && (skip & 2))) {
        ib_emit(pm4_type3(PM4_SURFACE_SYNC, 3));
        ib_emit(first || fullSync ? COHER_ALL : COHER_CU);
        ib_emit(0xffffffff);
        ib_emit(0);
        ib_emit(0x0a);
    }
    const uint64_t pgm = vram_mc(codeOffset);
    /* COMPUTE_NUM_THREAD_*: NUM_THREAD_FULL, NUM_THREAD_PARTIAL << 16 */
    const uint32_t start[6] = {0, 0, 0, h->local[0] | partial[0] << 16, h->local[1] | partial[1] << 16,
                               h->local[2] | partial[2] << 16};
    const uint32_t pgmLo[2] = {(uint32_t)(pgm >> 8), (uint32_t)(pgm >> 40) & 0xff};
    const uint32_t rsrc[2] = {h->rsrc1, h->rsrc2};
    const uint32_t limits[6] = {0, 0xffffffff, 0xffffffff, 0, 0xffffffff, 0xffffffff};
    const uint32_t user[5] = {(uint32_t)tableMc, (uint32_t)(tableMc >> 32), groups[0], groups[1], groups[2]};
    ib_sh_regs(mmCOMPUTE_START_X, start, 6);
    ib_sh_regs(mmCOMPUTE_PGM_LO, pgmLo, 2);
    ib_sh_regs(mmCOMPUTE_PGM_RSRC1, rsrc, 2);
    /* the same for every dispatch: once per submission. Rewriting
     * COMPUTE_TMPRING_SIZE / STATIC_THREAD_MGMT while an overlapping dispatch
     * still runs may disturb it (PECTIN_POLARIS_LIMITS_EVERY=1: every dispatch) */
    static int limitsEvery = -1;
    if (limitsEvery < 0) limitsEvery = getenv("PECTIN_POLARIS_LIMITS_EVERY") != NULL;
    if (first || limitsEvery) ib_sh_regs(mmCOMPUTE_RESOURCE_LIMITS, limits, 6);
    ib_sh_regs(mmCOMPUTE_USER_DATA_0, user, 5);
    ib_emit(pm4_compute(PM4_DISPATCH_DIRECT, 3));
    ib_emit(groups[0]);
    ib_emit(groups[1]);
    ib_emit(groups[2]);
    /* COMPUTE_SHADER_EN, PARTIAL_TG_EN, FORCE_START_AT_000 */
    ib_emit(1u << 0 | (partial[0] | partial[1] | partial[2] ? 1u << 1 : 0) | 1u << 2);
    gpu_ts_after_dispatch();
    return tableMc;
}

/* Adds a GPU copy of length bytes from VRAM offset src to dst (any
 * alignment); dstEnd and srcEnd bound the buffers they are in. */
static const char *gCopyTag; /* profile name of the copies being issued (staging), else by size */
/* The same between any GPU (MC) addresses: VRAM or host memory through the GART. */
static int batch_copy_mc(uint64_t dst, uint64_t dstEnd, uint64_t src, uint64_t srcEnd, uint64_t length) {
    static const uint32_t kFull[3] = {0, 0, 0};
    if (!batch_reserve(arena_need(PACO_TABLE_SLOTS * PACO_TABLE_ENTRY_BYTES) + arena_need(32))) return 0;
    PolarisBinding table[PACO_TABLE_SLOTS];
    memset(table, 0, sizeof table);
    const uint64_t dw = dst & ~3ull, sw = src & ~3ull;
    const uint32_t threadsPerRow = (uint32_t)(((dst & 3) + length + 3) / 4), local = gPol.copy.h.local[0];
    const uint32_t params[8] = {(uint32_t)(dst & 3), (uint32_t)(src & 3), (uint32_t)length, 1, 0, 0, threadsPerRow, 0};
    table[0] = (PolarisBinding){dw, (uint32_t)(dstEnd - dw)};
    table[1] = (PolarisBinding){sw, (uint32_t)(srcEnd - sw)};
    table[2] = (PolarisBinding){arena_put(params, sizeof params), sizeof params};
    const uint32_t groups[3] = {(threadsPerRow + local - 1) / local, 1, 1};
    if (!gCopyTag) {
        gTsNext = length < (64u << 10) ? "(blit copy <64K)" : length < (1u << 20) ? "(blit copy <1M)"
                  : length < (16u << 20) ? "(blit copy <16M)" : "(blit copy >=16M)";
    } else {
        gTsNext = gCopyTag;
    }
    batch_dispatch(gPol.copy.codeOffset, &gPol.copy.h, table, groups, kFull);
    return 1;
}
static int batch_copy(uint64_t dst, uint64_t dstEnd, uint64_t src, uint64_t srcEnd, uint64_t length) {
    return batch_copy_mc(vram_mc(dst), vram_mc(dstEnd), vram_mc(src), vram_mc(srcEnd), length);
}

/* PECTIN_POLARIS_WATCH=<VRAM byte offset>[:<bytes>] (debug): after every
 * command buffer, reads that VRAM range (128 KiB by default) and reports the
 * first commits that change it, with the commit's operations and the VRAM
 * addresses they bind. For finding what overwrites a buffer. Up to four
 * ranges, separated by commas. */
enum { kWatchMax = 4 };
static int gWatchInit, gWatchCount, gWatchHaveSnap, gWatchReports;
static uint64_t gWatchAt[kWatchMax], gWatchLen[kWatchMax];
static uint8_t *gWatchSnap[kWatchMax], *gWatchNow[kWatchMax];
static uint32_t gWatchUploads[kWatchMax];
static void watch_note_upload(uint64_t dst, uint64_t n) {
    for (int w = 0; w < gWatchCount; ++w)
        if (dst < gWatchAt[w] + gWatchLen[w] && dst + n > gWatchAt[w]) ++gWatchUploads[w];
}

/* --- staging: buffers above the aperture (GPU-only VRAM) are filled and
 * read through this process's staging area, one GPU copy per chunk. Hold
 * gpuLock, outside a batch. --- */
/* Host memory as an upload ring (ring_upload): new buffers' bytes are written there and copied to VRAM by a
 * dispatch queued in the same submission as their readers, with no wait. Submissions not waited for may still read
 * [0, gRingHead), so the synchronous users of host memory below wait for the GPU first while it is in use. */
static uint64_t gRingHead;
static void ring_reset(void) {
    if (gRingHead) gpu_wait_idle();
    gRingHead = 0;
}
static int ring_upload(uint64_t dst, const void *src, uint64_t n) {
    const uint64_t need = (n + 255u) & ~255ull;
    if (!gHost.cpu || !n || need > gHost.bytes / 4) return 0;
    if (gRingHead + need > gHost.bytes) { /* wrap: what the ring held has been read */
        if (!batch_flush()) return 0;
        gpu_wait_idle();
        gRingHead = 0;
    }
    const uint64_t at = gRingHead;
    watch_note_upload(dst, n);
    const double t0 = now_s();
    host_write(at, src, n);
    gStats.hostT += now_s() - t0;
    gCopyTag = "(host ring upload copy)";
    const int ok = batch_copy_mc(vram_mc(dst), vram_mc(dst + ((n + 7) & ~7ull)), gHost.mc + at, gHost.mc + at + need, n);
    gCopyTag = NULL;
    if (!ok) return 0;
    gRingHead = at + need;
    gStats.staged += n;
    gStats.hostUp += n;
    return 1;
}

static int stage_upload(uint64_t dst, const void *src, uint64_t n) {
    const uint64_t stage = gPol.priv + kStageOffset;
    watch_note_upload(dst, n);
    if (!batch_flush()) return 0;
    ring_reset();
    if (gHost.cpu) {
        for (uint64_t done = 0; done < n;) {
            const uint64_t len = n - done < gHost.bytes ? n - done : gHost.bytes;
            const double t0 = now_s();
            host_write(0, (const uint8_t *)src + done, len);
            gStats.hostT += now_s() - t0;
            gCopyTag = "(host upload copy)";
            const int ok = batch_copy_mc(vram_mc(dst + done), vram_mc(dst + done + ((len + 7) & ~7ull)), gHost.mc,
                                         gHost.mc + gHost.bytes, len) &&
                           batch_flush();
            gCopyTag = NULL;
            if (!ok) return 0;
            done += len;
        }
        gStats.staged += n;
        gStats.hostUp += n;
        return 1;
    }
    for (uint64_t done = 0; done < n;) {
        const uint64_t len = n - done < kStageBytes ? n - done : kStageBytes;
        vram_write_any(stage, (const uint8_t *)src + done, len);
        vram_barrier();
        gCopyTag = "(staged upload copy)";
        const int ok = batch_copy(dst + done, dst + done + ((len + 7) & ~7ull), stage, stage + kStageBytes, len) &&
                       batch_flush();
        gCopyTag = NULL;
        if (!ok) return 0;
        done += len;
    }
    gStats.staged += n;
    return 1;
}
static int stage_download(void *dst, uint64_t src, uint64_t n) {
    const uint64_t stage = gPol.priv + kStageOffset;
    if (!batch_flush()) return 0;
    ring_reset();
    if (gHost.cpu) {
        for (uint64_t done = 0; done < n;) {
            const uint64_t len = n - done < gHost.bytes ? n - done : gHost.bytes;
            gCopyTag = "(host readback copy)";
            const uint32_t seq = ++gHostSeq;
            int ok = batch_copy_mc(gHost.mc, gHost.mc + gHost.bytes, vram_mc(src + done),
                                   vram_mc(src + done + ((len + 7) & ~7ull)), len);
            if (ok) host_marker_emit(seq);
            ok = ok && batch_flush() && host_marker_wait(seq);
            gCopyTag = NULL;
            if (!ok) return 0;
            const double t0 = now_s();
            host_read((uint8_t *)dst + done, 0, len);
            gStats.hostT += now_s() - t0;
            done += len;
        }
        gStats.hostDown += n;
        return 1;
    }
    for (uint64_t done = 0; done < n;) {
        const uint64_t len = n - done < kStageBytes ? n - done : kStageBytes;
        gCopyTag = "(staged readback copy)";
        const int ok = batch_copy(stage, stage + kStageBytes, src + done, src + done + ((len + 7) & ~7ull), len) &&
                       batch_flush();
        gCopyTag = NULL;
        if (!ok) return 0;
        vram_read_any((uint8_t *)dst + done, stage, len);
        done += len;
    }
    return 1;
}

static int load_kernel(PolarisKernel *k, const uint32_t *file, size_t words, uint64_t *codeOffset) {
    if (words * 4 < sizeof(struct paco_header)) return 0;
    memcpy(&k->h, file, sizeof k->h);
    if (k->h.magic != PACO_MAGIC || k->h.version != PACO_VERSION ||
        sizeof k->h / 4 + k->h.code_dw > words)
        return 0;
    k->codeOffset = *codeOffset;
    const uint32_t *code = file + sizeof k->h / 4;
    for (uint32_t i = 0; i < k->h.code_dw; ++i) *vram32(k->codeOffset + 4u * i) = code[i];
    *codeOffset += (k->h.code_dw * 4u + 255u) & ~255u; /* COMPUTE_PGM_LO is addr >> 8 */
    return 1;
}

static void host_close(void) {
    if (gHost.cpu) IOConnectUnmapMemory64(gPol.conn, (uint32_t)(gHost.index + 1) | (gHost.cached ? 0x100u : 0u),
                                          mach_task_self(), (mach_vm_address_t)gHost.cpu);
    IOConnectCallScalarMethod(gPol.conn, 7, &gHost.index, 1, NULL, NULL);
    gHost.cpu = NULL;
}
/* CP DMA (PM4 DMA_DATA, GFX7+ layout as in Mesa's si_cp_dma.c): the command
 * processor's own copy engine, in pieces of up to 1 MiB. tcl2: through the
 * GPU's L2 (DST/SRC_SEL 3), else straight to memory (0). The last piece waits
 * for its writes (CP_SYNC, write confirm); the others don't. For copies
 * across PCIe, whose 4-byte shader stores make small transactions. */
enum { PM4_DMA_DATA = 0x50 };
static int batch_cp_dma(uint64_t dst, uint64_t src, uint64_t length, int tcl2) {
    const uint64_t piece = 1u << 20;
    for (uint64_t done = 0; done < length;) {
        const uint64_t n = length - done < piece ? length - done : piece;
        const int last = done + n == length;
        if (!batch_reserve(0)) return 0;
        const uint32_t sel = tcl2 ? 3u : 0u;
        ib_emit(pm4_type3(PM4_DMA_DATA, 5));
        ib_emit(sel << 20 | sel << 29 | (last ? 1u << 31 : 0u)); /* ENGINE ME, DST_SEL, SRC_SEL, CP_SYNC */
        ib_emit((uint32_t)(src + done));
        ib_emit((uint32_t)((src + done) >> 32));
        ib_emit((uint32_t)(dst + done));
        ib_emit((uint32_t)((dst + done) >> 32));
        ib_emit((uint32_t)n | (last ? 0u : 1u << 21)); /* BYTE_COUNT, DISABLE_WR_CONFIRM */
        gBatch.dispatches++;
        done += n;
    }
    return 1;
}

/* PECTIN_POLARIS_HOST_PERF=1 (diagnostic): after the host memory check,
 * times the PCIe DMA paths a GPU compositor would use: GPU copies of the
 * whole host region into VRAM and back (GPU only, best of 4), and the CPU's
 * side of each (memcpy plus cache maintenance). Prints one line each. */
static void host_perf(void) {
    const uint64_t n = gHost.bytes & ~0xfffull;
    const uint64_t stage = gPol.priv + kStageOffset;
    const uint64_t vstart = stage, vend = stage + kStageBytes;
    const uint64_t len = n < kStageBytes ? n : kStageBytes;
    double up = 1e9, down = 1e9, cw = 1e9, cr = 1e9;
    uint8_t *buf = malloc(len);
    if (!buf) return;
    memset(buf, 0x5a, len);
    for (int r = 0; r < 4; ++r) {
        double t = now_s();
        if (!batch_copy_mc(vram_mc(vstart), vram_mc(vend), gHost.mc, gHost.mc + gHost.bytes, len) || !batch_flush())
            break;
        t = now_s() - t;
        if (t < up) up = t;
        const uint32_t seq = ++gHostSeq;
        t = now_s();
        int ok = batch_copy_mc(gHost.mc, gHost.mc + gHost.bytes, vram_mc(vstart), vram_mc(vend), len);
        if (ok) host_marker_emit(seq);
        if (!ok || !batch_flush() || !host_marker_wait(seq)) break;
        t = now_s() - t;
        if (t < down) down = t;
        t = now_s();
        host_write(0, buf, len);
        t = now_s() - t;
        if (t < cw) cw = t;
        t = now_s();
        host_read(buf, 0, len);
        t = now_s() - t;
        if (t < cr) cr = t;
    }
    free(buf);
    /* the same copies by CP DMA: through L2, then straight to memory */
    double cpUp[2] = {1e9, 1e9}, cpDown[2] = {1e9, 1e9};
    for (int mode = 0; mode < 2; ++mode)
        for (int r = 0; r < 3; ++r) {
            double t = now_s();
            if (!batch_cp_dma(vram_mc(vstart), gHost.mc, len, !mode) || !batch_flush()) break;
            t = now_s() - t;
            if (t < cpUp[mode]) cpUp[mode] = t;
            const uint32_t seq = ++gHostSeq;
            t = now_s();
            int ok = batch_cp_dma(gHost.mc, vram_mc(vstart), len, !mode);
            if (ok) host_marker_emit(seq);
            if (!ok || !batch_flush() || !host_marker_wait(seq)) break;
            t = now_s() - t;
            if (t < cpDown[mode]) cpDown[mode] = t;
        }
    fprintf(stderr, "PERF host CP DMA %llu KiB: via L2 host->VRAM %.0f MB/s, VRAM->host %.0f MB/s; "
                    "direct host->VRAM %.0f MB/s, VRAM->host %.0f MB/s\n",
            (unsigned long long)(len >> 10), len / cpUp[0] / 1e6, len / cpDown[0] / 1e6, len / cpUp[1] / 1e6,
            len / cpDown[1] / 1e6);
    fprintf(stderr, "PERF host DMA %llu KiB: GPU host->VRAM %.0f MB/s, VRAM->host %.0f MB/s; "
                    "CPU into host memory %.0f MB/s, out of it %.0f MB/s\n",
            (unsigned long long)(len >> 10), len / up / 1e6, len / down / 1e6, len / cw / 1e6, len / cr / 1e6);
}

/* After the built-in kernels are loaded: get host memory (PECTIN_POLARIS_HOST
 * MiB, 16 by default, 0 for none) and check the GPU reads and writes it. */
static void host_open(void) {
    const char *e = getenv("PECTIN_POLARIS_HOST");
    uint64_t mib = e ? strtoull(e, NULL, 0) : 16;
    if (!mib) return;
    if (mib > 32) mib = 32;
    const char *m = getenv("PECTIN_POLARIS_HOST_MIN"); /* smaller copies stay CPU accesses over PCIe */
    gHost.minBytes = m ? strtoull(m, NULL, 0) : (16u << 10);
    const char *c = getenv("PECTIN_POLARIS_HOST_CACHED");
    gHost.cached = c && atoi(c);
    /* contiguous RAM: after the desktop has been up a while a big block may
     * not be free, so try smaller ones down to 2 MiB */
    uint64_t in = mib << 20, out[2] = {0, 0};
    kern_return_t hk = KERN_FAILURE;
    for (; in >= (2u << 20); in >>= 1) {
        uint32_t n = 2;
        hk = IOConnectCallScalarMethod(gPol.conn, 6, &in, 1, out, &n);
        if (hk == KERN_SUCCESS) break;
    }
    if (hk != KERN_SUCCESS) {
        fprintf(stderr, "PectinPolaris: no host memory (HOSTALLOC 0x%x); using PCIe CPU copies\n", hk);
        return;
    }
    mib = in >> 20;
    gHost.index = out[1];
    mach_vm_address_t addr = 0;
    mach_vm_size_t size = 0;
    if (IOConnectMapMemory64(gPol.conn, (uint32_t)(out[1] + 1) | (gHost.cached ? 0x100u : 0u), mach_task_self(), &addr,
                             &size, kIOMapAnywhere) != KERN_SUCCESS ||
        size < in) {
        fprintf(stderr, "PectinPolaris: can't map host memory; using PCIe CPU copies\n");
        host_close();
        return;
    }
    gHost.cpu = (volatile uint8_t *)addr;
    gHost.mc = out[0];
    gHost.bytes = in - 4096; /* the last page holds the completion marker */
    /* the kernel keeps host regions between clients: a marker left by an
     * earlier process must not match one of ours */
    gHostSeq = (uint32_t)mach_absolute_time() | 1u;
    {
        const uint32_t zero[2] = {0, 0};
        host_write(gHost.bytes, zero, sizeof zero);
    }
    /* check: host -> VRAM staging (read over the BAR), then VRAM -> host */
    enum { kCheck = 64u << 10 };
    uint32_t *a = malloc(kCheck), *b = malloc(kCheck);
    int ok = a && b;
    const uint64_t stage = gPol.priv + kStageOffset;
    for (uint32_t i = 0; ok && i < kCheck / 4; ++i) a[i] = 0x9e3779b9u * (i + 1) ^ (uint32_t)(uintptr_t)a;
    if (ok) {
        host_write(0, a, kCheck);
        ok = batch_copy_mc(vram_mc(stage), vram_mc(stage + kStageBytes), gHost.mc, gHost.mc + kCheck, kCheck) &&
             batch_flush();
        if (ok) vram_read_any(b, stage, kCheck);
        uint32_t bad = 0;
        while (ok && bad < kCheck / 4 && a[bad] == b[bad]) ++bad;
        if (ok && bad < kCheck / 4) {
            fprintf(stderr, "PectinPolaris: GPU reads of host memory are wrong from word %u (0x%08x, want 0x%08x)\n",
                    bad, b[bad], a[bad]);
            ok = 0;
        }
    }
    if (ok) {
        for (uint32_t i = 0; i < kCheck / 4; ++i) a[i] = ~a[i] * 3u;
        vram_write_any(stage, a, kCheck);
        vram_barrier();
        const uint32_t seq = ++gHostSeq;
        ok = batch_copy_mc(gHost.mc + kCheck, gHost.mc + 2 * kCheck, vram_mc(stage), vram_mc(stage + kStageBytes),
                           kCheck);
        if (ok) host_marker_emit(seq);
        ok = ok && batch_flush();
        if (ok && !host_marker_wait(seq)) {
            fprintf(stderr, "PectinPolaris: the host memory completion marker never arrived\n");
            ok = 0;
        }
        if (ok) host_read(b, kCheck, kCheck);
        uint32_t bad = 0;
        while (ok && bad < kCheck / 4 && a[bad] == b[bad]) ++bad;
        if (ok && bad < kCheck / 4) {
            uint32_t nbad = 0;
            for (uint32_t i = bad; i < kCheck / 4; ++i) nbad += a[i] != b[i];
            fprintf(stderr, "PectinPolaris: GPU writes to host memory are wrong: %u of %u words, first at word %u "
                            "(0x%08x, want 0x%08x)\n", nbad, kCheck / 4, bad, b[bad], a[bad]);
            ok = 0;
        }
    }
    free(a);
    free(b);
    if (!ok) {
        fprintf(stderr, "PectinPolaris: host memory disabled; using PCIe CPU copies\n");
        host_close();
        return;
    }
    if (getenv("PECTIN_POLARIS_STATS") || getenv("PECTIN_POLARIS_TRACE"))
        fprintf(stderr, "[PectinPolaris] host memory: %llu MiB at GPU 0x%llx (%s), checked\n", (unsigned long long)mib,
                (unsigned long long)gHost.mc, gHost.cached ? "cached" : "write-combined");
    if (getenv("PECTIN_POLARIS_HOST_PERF")) host_perf();
}

/* Host memory is taken on first use (a commit, or a staged upload), not at
 * open: every process that merely lists Metal devices (WindowServer, Siri,
 * Spotlight...) opens this one, and each kept a 16 MiB region for its whole
 * life, so real clients got none. Holds gpuLock, with no batch pending. */
static void host_ensure(void) {
    static int tried;
    if (tried) return;
    tried = 1;
    host_open();
}

static int polaris_open(io_service_t service) {
    if (gPol.ready) return 1;
    if (IOServiceOpen(service, mach_task_self(), 0, &gPol.conn) != KERN_SUCCESS) return 0;
    uint64_t info[7] = {0};
    uint32_t n = 7;
    if (IOConnectCallScalarMethod(gPol.conn, 0, NULL, 0, info, &n) != KERN_SUCCESS || !info[0]) {
        polaris_log("the GPU is not running; run 'sudo pectin-amdgpu gfx-init' first");
        IOServiceClose(gPol.conn);
        gPol.conn = 0;
        return 0;
    }
    mach_vm_address_t addr = 0;
    mach_vm_size_t size = 0;
    if (IOConnectMapMemory64(gPol.conn, 0, mach_task_self(), &addr, &size, kIOMapAnywhere) != KERN_SUCCESS ||
        info[4] + info[5] > size) {
        IOServiceClose(gPol.conn);
        gPol.conn = 0;
        return 0;
    }
    gPol.vram = (volatile uint8_t *)addr;
    gPol.apertureBytes = size;
    gPol.vramBytes = info[1];
    gPol.fbMc = info[3];
    gPol.clientOffset = info[4];
    gPol.clientBytes = info[5];
    gPol.vramTotal = info[2] << 20;
    /* GPU-only VRAM above the aperture, if this kernel hands it out (an
     * older one ignores the flag and returns an aperture block) */
    uint64_t probe = 0;
    const char *highEnv = getenv("PECTIN_POLARIS_HIGH"); /* 0: aperture only, for comparisons */
    if ((!highEnv || atoi(highEnv)) && gPol.vramTotal > gPol.vramBytes + kTopReserve &&
        heap_alloc_in(1u << 16, 1, &probe)) {
        if (probe >= gPol.vramBytes) gPol.highBytes = gPol.vramTotal - kTopReserve - gPol.vramBytes;
        heap_free(probe, 1u << 16);
    }
    if (!heap_alloc(kPrivateBytes, &gPol.priv)) {
        fprintf(stderr, "PectinPolaris: no VRAM for the command area (a kernel without ALLOC, or VRAM is full)\n");
        IOServiceClose(gPol.conn);
        gPol.conn = 0;
        return 0;
    }
    gSlotIb[0] = gPol.priv + kIbOffset;
    gSlotArena[0] = gPol.priv + kArenaOffset;
    {
        /* the second slot (PECTIN_POLARIS_ASYNC=0: one slot, every command buffer waited for) */
        const char *e = getenv("PECTIN_POLARIS_ASYNC");
        uint64_t second = 0;
        if ((!e || atoi(e)) && heap_alloc(kIbBytes + kArenaBytes, &second)) {
            gSlotIb[1] = second;
            gSlotArena[1] = second + kIbBytes;
            gAsyncSlots = 1;
        }
    }
    uint64_t code = gPol.priv + kCodeOffset;
    if (!load_kernel(&gPol.fill, kPolarisFillPaco, sizeof kPolarisFillPaco / 4, &code) ||
        !load_kernel(&gPol.copy, kPolarisCopyPaco, sizeof kPolarisCopyPaco / 4, &code)) {
        fprintf(stderr, "PectinPolaris: built-in kernels are damaged\n");
        return 0;
    }
    vram_barrier();
    gPol.service = service;
    IOObjectRetain(service);
    snprintf(gPol.model, sizeof gPol.model, "AMD Radeon Graphics");
    CFTypeRef model = IORegistryEntryCreateCFProperty(service, CFSTR("model"), kCFAllocatorDefault, 0);
    if (model && CFGetTypeID(model) == CFStringGetTypeID())
        CFStringGetCString(model, gPol.model, sizeof gPol.model, kCFStringEncodingUTF8);
    if (model) CFRelease(model);
    IORegistryEntryGetRegistryEntryID(service, &gPol.registryID);
    gPol.ready = 1;
    polaris_trace_crashes();
    bar_width_from_env();
    if (getenv("PECTIN_POLARIS_STATS")) atexit(print_stats);
    polaris_log("opened: VRAM %llu MiB (aperture %llu MiB), client area %llu MiB at aperture offset 0x%llx, "
                "%llu MiB GPU-only above the aperture",
                (unsigned long long)(gPol.vramTotal >> 20), (unsigned long long)(gPol.vramBytes >> 20),
                (unsigned long long)(gPol.clientBytes >> 20), (unsigned long long)gPol.clientOffset,
                (unsigned long long)(gPol.highBytes >> 20));
    return 1;
}

/* ------------------------------------------------------------------------- */
/* Buffers                                                                   */
/* ------------------------------------------------------------------------- */
@class PectinPolarisDevice;

@interface PectinPolarisBuffer : NSObject {
@public
    id _device;
    NSString *_label;
    uint8_t *_host;      /* host copy (shared and managed); NULL for private */
    uint64_t _hostBytes; /* bytes of _host: _allocLength, or _length for a client's memory */
    id _deallocator;     /* newBufferWithBytesNoCopy: _host is the client's; this block (or nil) frees it */
    BOOL _clientHost;    /* newBufferWithBytesNoCopy: _host is the client's, never freed here */
    BOOL _readOnlyHost;  /* ...and mapped read-only (a mmap'd file): it can't change, so no rehashing */
    uint64_t _length, _allocLength, _offset; /* VRAM offset */
    BOOL _high;          /* above the aperture: the CPU reaches it only through staging */
    NSUInteger _options;
    uint64_t _syncedHash; /* hash of the host copy when it last matched VRAM */
    BOOL _synced;
    uint64_t _preparedGen, _writtenGen; /* commits that uploaded it / that the GPU wrote it in */
    uint64_t _readGen, _writeOnlyGen; /* a commit that reads it / that only writes it (no upload) */
    uint64_t _writtenStart, _writtenEnd;
    id _heapOwner;       /* newBufferWithLength:options: of a heap (retained): its usedSize counts this buffer */
}
@end
static void heap_owner_release(id heap, uint64_t bytes);

/* Read-only client memory above the aperture (a mmap'd model), for
 * PECTIN_POLARIS_VERIFY. Holds gpuLock or is set up before any commit. */
enum { kVerifyMax = 64 };
static PectinPolarisBuffer *gVerifyBufs[kVerifyMax];
static void verify_forget(PectinPolarisBuffer *b) {
    for (int i = 0; i < kVerifyMax; ++i)
        if (gVerifyBufs[i] == b) gVerifyBufs[i] = nil;
}

@implementation PectinPolarisBuffer
- (void)dealloc {
    if (_readOnlyHost && _high) { /* only those are in gVerifyBufs */
        os_unfair_lock_lock(&gPol.gpuLock);
        verify_forget(self);
        os_unfair_lock_unlock(&gPol.gpuLock);
    }
    gpu_wait_idle(); /* the GPU may still use the block */
    heap_free(_offset, _allocLength);
    if (_deallocator) {
        ((void (*)(id, void *, NSUInteger))block_invoke(_deallocator))(_deallocator, _host, (NSUInteger)_length);
        [_deallocator release];
    } else if (!_clientHost) {
        free(_host);
    }
    if (_heapOwner) heap_owner_release(_heapOwner, _allocLength);
    [_label release];
    [_device release];
    [super dealloc];
}
- (BOOL)conformsToProtocol:(Protocol *)p {
    const char *n = protocol_getName(p);
    if (!strcmp(n, "MTLBuffer") || !strcmp(n, "MTLResource") || !strcmp(n, "MTLAllocation")) return YES;
    return [super conformsToProtocol:p];
}
- (void *)contents { return _host; }
- (NSUInteger)length { return (NSUInteger)_length; }
- (uint64_t)gpuAddress { return vram_mc(_offset); }
- (id)device { return _device; }
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label {
    [_label release];
    _label = [label copy];
}
- (NSUInteger)resourceOptions { return _options; }
- (MTLStorageMode)storageMode { return (MTLStorageMode)((_options >> MTLResourceStorageModeShift) & 0xf); }
- (MTLCPUCacheMode)cpuCacheMode { return (MTLCPUCacheMode)(_options & 0xf); }
- (MTLHazardTrackingMode)hazardTrackingMode { return MTLHazardTrackingModeTracked; }
- (NSUInteger)allocatedSize { return (NSUInteger)_allocLength; }
- (id)heap { return _heapOwner; }
- (id)iosurface { return nil; }
- (NSUInteger)iosurfacePlane { return 0; }
- (NSUInteger)heapOffset { return 0; }
- (BOOL)isAliasable { return NO; }
- (void)makeAliasable { }
- (MTLPurgeableState)setPurgeableState:(MTLPurgeableState)state { (void)state; return MTLPurgeableStateNonVolatile; }
- (void)didModifyRange:(NSRange)range { (void)range; _synced = NO; }
- (void)addDebugMarker:(NSString *)marker range:(NSRange)range { (void)marker; (void)range; }
- (void)removeAllDebugMarkers { }

/* Before the GPU reads or writes the buffer, once per commit: VRAM gets the
 * host copy if it changed since they last matched. */
- (void)prepareForGPU {
    if (!_host || _preparedGen == gPol.commitGen) return;
    const BOOL fresh = !_preparedGen; /* no command buffer has used it yet */
    _preparedGen = gPol.commitGen;
    if (_readGen != gPol.commitGen) {
        /* only written (whole 8-byte words, by blits): nothing of the host
         * copy is needed in VRAM; the written range is read back after */
        _writeOnlyGen = gPol.commitGen;
        return;
    }
    if (_synced && _readOnlyHost) return;
    const uint64_t h = hash_bytes_timed(_host, _hostBytes);
    if (_synced && h == _syncedHash) return;
    if (!fresh) gpu_wait_idle(); /* a command buffer still running may read the old contents */
    static int ringOk = -1; /* PECTIN_POLARIS_RING=0: new buffers' uploads wait for the GPU as before (A/B) */
    if (ringOk < 0) ringOk = !getenv("PECTIN_POLARIS_RING") || atoi(getenv("PECTIN_POLARIS_RING"));
    if (fresh && ringOk && gHost.cpu && (_high || _hostBytes >= gHost.minBytes) && ring_upload(_offset, _host, _hostBytes)) {
        /* queued: copied by the GPU just before this commit's work */
    } else if (_high) {
        if (!stage_upload(_offset, _host, _hostBytes)) {
            polaris_log("staged upload of %llu bytes failed", (unsigned long long)_hostBytes);
            return;
        }
    } else if (gHost.cpu && _hostBytes >= gHost.minBytes) {
        if (!stage_upload(_offset, _host, _hostBytes)) {
            polaris_log("upload of %llu bytes through host memory failed", (unsigned long long)_hostBytes);
            return;
        }
    } else {
        watch_note_upload(_offset, _hostBytes);
        vram_write_any(_offset, _host, _hostBytes);
        vram_barrier();
    }
    gStats.uploaded += _hostBytes;
    _syncedHash = h;
    _synced = YES;
}
/* An operation of this commit writes [start, end). */
- (void)willWriteFrom:(uint64_t)start to:(uint64_t)end {
    if (!_host || end <= start) return;
    if (_writtenGen != gPol.commitGen) {
        _writtenGen = gPol.commitGen;
        _writtenStart = start;
        _writtenEnd = end;
    }
    if (start < _writtenStart) _writtenStart = start;
    if (end > _writtenEnd) _writtenEnd = end;
}
/* After the commit's last submission: the host copy reads back what it wrote. */
- (void)finishCommit {
    if (_writtenGen != gPol.commitGen || _writtenEnd <= _writtenStart) return;
    const uint64_t start = _writtenStart, end = _writtenEnd;
    _writtenEnd = _writtenStart = 0;
    [self gpuWroteFrom:start to:end];
}
/* After the GPU wrote [start, end): the host copy reads it back. */
- (void)gpuWroteFrom:(uint64_t)start to:(uint64_t)end {
    if (!_host || end <= start) return;
    start &= ~7ull;
    end = (end + 7) & ~7ull;
    if (end > _hostBytes) end = _hostBytes;
    if (end <= start) return;
    if (_high || (gHost.cpu && end - start >= gHost.minBytes)) {
        if (!stage_download(_host + start, _offset + start, end - start)) {
            polaris_log("staged readback of %llu bytes failed", (unsigned long long)(end - start));
            _synced = NO;
            return;
        }
    } else {
        const double t0 = now_s();
        vram_read_parallel(_host + start, _offset + start, end - start);
        gStats.readT += now_s() - t0;
        gStats.readBytes += end - start;
    }
    if (_writeOnlyGen == gPol.commitGen) {
        /* VRAM outside the written range never got the host copy */
        _synced = NO;
        return;
    }
    _syncedHash = hash_bytes_timed(_host, _hostBytes);
    _synced = YES;
}
POLARIS_FORWARDING("MTLBuffer", "MTLResource")
@end

/* Whether any page of [p, p + n) is mapped writable in this process (llama.cpp
 * wraps its read-only mmap of the model file with newBufferWithBytesNoCopy:;
 * hashing 100+ MiB of it before every commit cost most of the time). */
static BOOL host_range_writable(const void *p, uint64_t n) {
    mach_vm_address_t a = (mach_vm_address_t)(uintptr_t)p;
    const mach_vm_address_t end = a + n;
    while (a < end) {
        mach_vm_address_t r = a;
        mach_vm_size_t size = 0;
        vm_region_basic_info_data_64_t info;
        mach_msg_type_number_t count = VM_REGION_BASIC_INFO_COUNT_64;
        mach_port_t obj = MACH_PORT_NULL;
        if (mach_vm_region(mach_task_self(), &r, &size, VM_REGION_BASIC_INFO_64, (vm_region_info_t)&info, &count,
                           &obj) != KERN_SUCCESS || r > a)
            return YES; /* unknown: assume it can change */
        if (info.protection & VM_PROT_WRITE) return YES;
        a = r + size;
    }
    return NO;
}

/* preferHigh: GPU-only VRAM above the aperture first (private buffers, big
 * or read-only host-backed ones), else the aperture first. */
static PectinPolarisBuffer *new_buffer(id device, NSUInteger length, NSUInteger options, int preferHigh) {
    if (!length || !gPol.ready) return nil;
    const uint64_t alloc = ((uint64_t)length + kAlign - 1) & ~(uint64_t)(kAlign - 1);
    uint64_t offset = 0;
    int high = 0;
    if (!heap_alloc_any(alloc, preferHigh, &offset, &high)) return nil;
    PectinPolarisBuffer *b = [[PectinPolarisBuffer alloc] init];
    b->_device = [device retain];
    b->_length = length;
    b->_allocLength = alloc;
    b->_offset = offset;
    b->_high = (BOOL)high;
    b->_options = options;
    const NSUInteger mode = (options >> MTLResourceStorageModeShift) & 0xf;
    if (mode != MTLStorageModePrivate) {
        b->_host = calloc(1, alloc);
        b->_hostBytes = alloc;
        if (!b->_host) {
            [b release];
            return nil;
        }
    }
    return b;
}

/* MTLHeap (MPSGraph allocates through heaps): a budget, not a block of VRAM. Each buffer is its own allocation,
 * as from the device, and counts against the heap's size; placement heaps take any offset. Textures: none (the
 * device has none). */
@interface PectinPolarisHeap : NSObject {
@public
    id _device;
    NSString *_label;
    uint64_t _size;
    volatile uint64_t _used;
    NSUInteger _options; /* storage and CPU cache mode, as resource options */
    MTLHazardTrackingMode _hazard;
    MTLHeapType _type;
}
@end
static void heap_owner_release(id heap, uint64_t bytes) {
    PectinPolarisHeap *h = heap;
    __atomic_fetch_sub(&h->_used, bytes, __ATOMIC_RELAXED);
    [h release];
}
@implementation PectinPolarisHeap
- (void)dealloc {
    [_label release];
    [_device release];
    [super dealloc];
}
- (BOOL)conformsToProtocol:(Protocol *)p {
    const char *n = protocol_getName(p);
    if (!strcmp(n, "MTLHeap") || !strcmp(n, "MTLAllocation")) return YES;
    return [super conformsToProtocol:p];
}
- (id)device { return _device; }
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label {
    [_label release];
    _label = [label copy];
}
- (NSUInteger)size { return (NSUInteger)_size; }
- (NSUInteger)usedSize { return (NSUInteger)__atomic_load_n(&_used, __ATOMIC_RELAXED); }
- (NSUInteger)currentAllocatedSize { return (NSUInteger)_size; }
- (NSUInteger)allocatedSize { return (NSUInteger)_size; }
- (NSUInteger)maxAvailableSizeWithAlignment:(NSUInteger)alignment {
    (void)alignment;
    const uint64_t used = __atomic_load_n(&_used, __ATOMIC_RELAXED);
    return used < _size ? (NSUInteger)(_size - used) : 0;
}
- (MTLStorageMode)storageMode { return (MTLStorageMode)((_options >> MTLResourceStorageModeShift) & 0xf); }
- (MTLCPUCacheMode)cpuCacheMode { return (MTLCPUCacheMode)(_options & 0xf); }
- (MTLHazardTrackingMode)hazardTrackingMode { return _hazard; }
- (MTLResourceOptions)resourceOptions { return (MTLResourceOptions)_options; }
- (MTLHeapType)type { return _type; }
- (MTLPurgeableState)setPurgeableState:(MTLPurgeableState)state { (void)state; return MTLPurgeableStateNonVolatile; }
- (id)newBufferWithLength:(NSUInteger)length options:(MTLResourceOptions)options {
    const uint64_t alloc = ((uint64_t)length + kAlign - 1) & ~(uint64_t)(kAlign - 1);
    const uint64_t used = __atomic_load_n(&_used, __ATOMIC_RELAXED);
    if (!length || used + alloc > _size) return nil;
    /* the heap's storage mode wins over the options' */
    const NSUInteger opts = (options & ~(NSUInteger)(0xf << MTLResourceStorageModeShift)) |
                            (_options & (NSUInteger)(0xf << MTLResourceStorageModeShift));
    const NSUInteger mode = (opts >> MTLResourceStorageModeShift) & 0xf;
    PectinPolarisBuffer *b = new_buffer(_device, length, opts, mode == MTLStorageModePrivate || length > kDirectMaxBytes);
    if (!b) return nil;
    __atomic_fetch_add(&_used, b->_allocLength, __ATOMIC_RELAXED);
    b->_heapOwner = [self retain];
    return b;
}
- (id)newBufferWithLength:(NSUInteger)length options:(MTLResourceOptions)options offset:(NSUInteger)offset {
    (void)offset;
    return [self newBufferWithLength:length options:options];
}
- (id)newTextureWithDescriptor:(id)desc { (void)desc; return nil; }
- (id)newTextureWithDescriptor:(id)desc offset:(NSUInteger)offset { (void)desc; (void)offset; return nil; }
POLARIS_FORWARDING("MTLHeap", "MTLAllocation")
@end

/* ------------------------------------------------------------------------- */
/* Command queue, command buffer, blit encoder                               */
/* ------------------------------------------------------------------------- */
typedef enum { OpFill, OpCopy, OpDispatch } PolarisOpKind;
struct PolarisDispatch;
typedef struct {
    PolarisOpKind kind;
    PectinPolarisBuffer *dst, *src; /* retained */
    uint64_t dstOffset, srcOffset, length;
    uint8_t value;
    struct PolarisDispatch *dispatch; /* OpDispatch: owned */
} PolarisOp;
static void free_dispatch(struct PolarisDispatch *d);

@interface PectinPolarisCommandQueue : NSObject {
@public
    id _device;
    NSString *_label;
    /* Command buffers run in the order they were enqueued (or committed, if
     * never enqueued), as on any Metal queue, even when the app commits them
     * from several threads in another order (llama.cpp does). */
    pthread_mutex_t _orderLock;
    pthread_cond_t _orderCond;
    uint64_t _lastSeq, _doneSeq;
}
@end

@interface PectinPolarisCommandBuffer : NSObject {
@public
    PectinPolarisCommandQueue *_queue;
    NSString *_label;
    PolarisOp *_ops;
    uint32_t _opCount, _opCap;
    NSMutableArray *_completedHandlers, *_scheduledHandlers;
    MTLCommandBufferStatus _status;
    NSError *_error;
    BOOL _encoding, _encodeFailed;
    CFTimeInterval _gpuStart, _gpuEnd;
    uint64_t _seq; /* place in the queue's order; 0 until enqueued */
    uint32_t _fence; /* submitted and not waited for (commit): complete once this fence passes */
    BOOL _pending;
    NSMutableDictionary *_userDictionary; /* MPS keeps per-command-buffer state here (made on first use) */
}
- (void)addOp:(PolarisOp)op;
@end

@interface PectinPolarisBlitEncoder : NSObject {
@public
    PectinPolarisCommandBuffer *_cb; /* not retained: the command buffer outlives encoding */
    NSString *_label;
}
@end

static CFTimeInterval host_seconds(void) {
    static mach_timebase_info_data_t tb;
    if (!tb.denom) mach_timebase_info(&tb);
    return (double)mach_absolute_time() * tb.numer / tb.denom * 1e-9;
}

@implementation PectinPolarisBlitEncoder
- (void)dealloc {
    [_label release];
    [super dealloc];
}
- (BOOL)conformsToProtocol:(Protocol *)p {
    const char *n = protocol_getName(p);
    if (!strcmp(n, "MTLBlitCommandEncoder") || !strcmp(n, "MTLCommandEncoder")) return YES;
    return [super conformsToProtocol:p];
}
- (id)device { return _cb->_queue->_device; }
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label {
    [_label release];
    _label = [label copy];
}
- (void)fillBuffer:(id)buffer range:(NSRange)range value:(uint8_t)value {
    PectinPolarisBuffer *b = buffer;
    if (!b || !range.length || range.location + range.length > b->_length) return;
    [_cb addOp:(PolarisOp){.kind = OpFill, .dst = [b retain], .dstOffset = range.location, .length = range.length,
                           .value = value}];
}
- (void)copyFromBuffer:(id)src sourceOffset:(NSUInteger)so toBuffer:(id)dst destinationOffset:(NSUInteger)dO
                  size:(NSUInteger)size {
    PectinPolarisBuffer *s = src, *d = dst;
    if (!s || !d || !size || so + size > s->_length || dO + size > d->_length) return;
    [_cb addOp:(PolarisOp){.kind = OpCopy, .dst = [d retain], .src = [s retain], .dstOffset = dO, .srcOffset = so,
                           .length = size}];
}
- (void)synchronizeResource:(id)resource { (void)resource; }
- (void)optimizeContentsForGPUAccess:(id)resource { (void)resource; }
- (void)optimizeContentsForCPUAccess:(id)resource { (void)resource; }
- (void)insertDebugSignpost:(NSString *)s { (void)s; }
- (void)pushDebugGroup:(NSString *)s { (void)s; }
- (void)popDebugGroup { }
- (void)updateFence:(id)fence { (void)fence; }
- (void)waitForFence:(id)fence { (void)fence; }
- (void)endEncoding { _cb->_encoding = NO; }
POLARIS_FORWARDING("MTLBlitCommandEncoder", "MTLCommandEncoder")
@end

/* ------------------------------------------------------------------------- */
/* Compute pipelines                                                         */
/* ------------------------------------------------------------------------- */
/* paco_compile fixes the threadgroup size, so a pipeline keeps one compiled
 * variant per threadgroup size it is dispatched with. */
enum { kMaxVariants = 32, kMaxLds = 65536 };
typedef struct {
    struct paco_header h;
    uint32_t tgLen[PACO_MAX_TG_BUFFERS]; /* setThreadgroupMemoryLength: lengths it was compiled for */
    uint64_t codeOffset, codeBytes; /* heap allocation */
} PolarisVariant;

static pthread_mutex_t gCompileLock = PTHREAD_MUTEX_INITIALIZER; /* paco_compile isn't thread-safe */

@interface PectinPolarisComputePipeline : NSObject {
@public
    id _device;
    NSString *_label;
    NSData *_air;
    char *_name;
    PolarisVariant _variants[kMaxVariants];
    uint32_t _variantCount;
    NSUInteger _maxThreads;
    uint32_t _lds;
    uint32_t _tgMask; /* [[threadgroup(n)]] buffer arguments */
}
@end

/* VRAM for a variant's code, filled: in the CPU's aperture, or (when buffers filled it: Geekbench) above it
 * through staging. */
static int code_alloc(PolarisVariant *v, const struct paco_kernel *k) {
    if (heap_alloc(v->codeBytes, &v->codeOffset)) {
        for (uint32_t i = 0; i < k->h.code_dw; ++i) *vram32(v->codeOffset + 4u * i) = k->code[i];
        vram_barrier();
        return 1;
    }
    if (!gPol.highBytes || !heap_alloc_in(v->codeBytes, 1, &v->codeOffset)) return 0;
    os_unfair_lock_lock(&gPol.gpuLock);
    host_ensure();
    const int ok = stage_upload(v->codeOffset, k->code, (uint64_t)k->h.code_dw * 4u);
    os_unfair_lock_unlock(&gPol.gpuLock);
    if (!ok) heap_free(v->codeOffset, v->codeBytes);
    return ok;
}

/* Copies a compiled kernel into VRAM as the pipeline's next variant (under gCompileLock). NULL with a
 * reason in err if it can't run. */
static const PolarisVariant *install_variant(PectinPolarisComputePipeline *p, const struct paco_kernel *k,
                                             const uint32_t *tgLen, CFTimeInterval t0, char *err, size_t errlen) {
    const uint32_t *l = k->h.local;
    PolarisVariant v = {.h = k->h, .codeBytes = ((uint64_t)k->h.code_dw * 4 + kAlign - 1) & ~(uint64_t)(kAlign - 1)};
    if (tgLen) memcpy(v.tgLen, tgLen, sizeof v.tgLen);
    p->_tgMask = k->tg_mask;
    if (k->h.scratch_bytes_per_wave) {
        snprintf(err, errlen, "%s needs %u bytes of scratch per wave (register spills or a private array); "
                 "scratch memory is not supported yet", p->_name, k->h.scratch_bytes_per_wave);
    } else if (k->h.lds_bytes > kMaxLds) {
        snprintf(err, errlen, "%s uses %u bytes of threadgroup memory, more than %d", p->_name, k->h.lds_bytes,
                 kMaxLds);
    } else if (p->_variantCount == kMaxVariants) {
        snprintf(err, errlen, "%s: more than %d threadgroup sizes", p->_name, kMaxVariants);
    } else if (!code_alloc(&v, k)) {
        snprintf(err, errlen, "%s: out of VRAM for the kernel's code", p->_name);
    } else {
        p->_variants[p->_variantCount] = v;
        polaris_log("compiled %s for %ux%ux%u: %u dwords, %u SGPRs, %u VGPRs, %u bytes LDS, %.1f ms", p->_name,
                    l[0], l[1], l[2], k->h.code_dw, k->h.num_sgprs, k->h.num_vgprs, k->h.lds_bytes,
                    (CFAbsoluteTimeGetCurrent() - t0) * 1e3);
        return &p->_variants[p->_variantCount++];
    }
    return NULL;
}

/* The variant for a threadgroup size, compiled on first use. NULL with a
 * reason in err if it doesn't compile. */
static const PolarisVariant *pipeline_variant(PectinPolarisComputePipeline *p, const uint32_t local[3],
                                              const uint32_t *tgLenIn, char *err, size_t errlen) {
    pthread_mutex_lock(&gCompileLock);
    /* only the kernel's own threadgroup buffers matter, rounded as laid out */
    uint32_t tgLen[PACO_MAX_TG_BUFFERS] = {0};
    for (uint32_t i = 0; tgLenIn && i < PACO_MAX_TG_BUFFERS; ++i)
        if (p->_tgMask & (1u << i)) tgLen[i] = (tgLenIn[i] + 15u) & ~15u;
    const PolarisVariant *found = NULL;
    for (uint32_t i = 0; i < p->_variantCount && !found; ++i)
        if (!memcmp(p->_variants[i].h.local, local, sizeof(uint32_t) * 3) &&
            !memcmp(p->_variants[i].tgLen, tgLen, sizeof tgLen))
            found = &p->_variants[i];
    if (found || p->_variantCount == kMaxVariants) {
        if (!found) snprintf(err, errlen, "%s: more than %d threadgroup sizes", p->_name, kMaxVariants);
        pthread_mutex_unlock(&gCompileLock);
        return found;
    }
    if (!p->_air) {
        snprintf(err, errlen, "%s is compiled for %ux1x1 threads only", p->_name, p->_variants[0].h.local[0]);
        pthread_mutex_unlock(&gCompileLock);
        return NULL;
    }
    struct paco_kernel k = {0};
    const CFTimeInterval t0 = CFAbsoluteTimeGetCurrent();
    polaris_log("compiling %s for %ux%ux%u", p->_name, local[0], local[1], local[2]);
    const unsigned l[3] = {local[0], local[1], local[2]};
    /* PECTIN_POLARIS_DUMP=substring (debug): prints the code of matching kernels as hex words */
    const char *dump = getenv("PECTIN_POLARIS_DUMP");
    if (paco_compile([p->_air bytes], [p->_air length], p->_name, l, tgLen, false, false, &k, err, errlen)) {
        if (dump && strstr(p->_name, dump)) {
            fprintf(stderr, "[PectinPolaris] DUMP %s %ux%ux%u rsrc1 0x%08x rsrc2 0x%08x, %u dwords\n", p->_name, l[0], l[1],
                    l[2], k.h.rsrc1, k.h.rsrc2, k.h.code_dw);
            for (uint32_t i = 0; i < k.h.code_dw; i += 8) {
                fprintf(stderr, "[PectinPolaris] CODE");
                for (uint32_t j = i; j < i + 8 && j < k.h.code_dw; ++j) fprintf(stderr, " %08x", k.code[j]);
                fprintf(stderr, "\n");
            }
        }
        found = install_variant(p, &k, tgLen, t0, err, errlen);
    }
    paco_kernel_free(&k);
    pthread_mutex_unlock(&gCompileLock);
    return found;
}

@implementation PectinPolarisComputePipeline
- (void)dealloc {
    gpu_wait_idle();
    for (uint32_t i = 0; i < _variantCount; ++i) heap_free(_variants[i].codeOffset, _variants[i].codeBytes);
    free(_name);
    [_air release];
    [_label release];
    [_device release];
    [super dealloc];
}
- (BOOL)conformsToProtocol:(Protocol *)p {
    if (!strcmp(protocol_getName(p), "MTLComputePipelineState")) return YES;
    return [super conformsToProtocol:p];
}
- (id)device { return _device; }
- (NSString *)label { return _label; }
- (NSUInteger)maxTotalThreadsPerThreadgroup { return _maxThreads; }
/* SIMD-groups are 32 threads, as Metal code expects; a GCN wave holds two
 * (paco_compile's lower_simd32) */
- (NSUInteger)threadExecutionWidth { return 32; }
- (NSUInteger)staticThreadgroupMemoryLength { return _lds; }
- (NSUInteger)imageblockMemoryLengthForDimensions:(MTLSize)d { (void)d; return 0; }
- (BOOL)supportIndirectCommandBuffers { return NO; }
- (MTLShaderValidation)shaderValidation { return MTLShaderValidationDefault; }
POLARIS_FORWARDING("MTLComputePipelineState")
@end

static NSError *library_error(const char *msg) {
    NSDictionary *info = @{NSLocalizedDescriptionKey : [NSString stringWithUTF8String:msg]};
    return [NSError errorWithDomain:MTLLibraryErrorDomain code:MTLLibraryErrorCompileFailure userInfo:info];
}

/* A pipeline for an AIR kernel function, compiled for 64x1x1 to check it
 * (and to size maxTotalThreadsPerThreadgroup); other sizes compile when
 * dispatched. descMax: the descriptor's maxTotalThreadsPerThreadgroup, or 0. */
static PectinPolarisComputePipeline *new_compute_pipeline(id device, id fn, NSString *label, NSUInteger descMax,
                                                          NSError **error) {
    char err[400] = "";
    NSString *nm = fn && [fn respondsToSelector:@selector(name)] ? [fn name] : nil;
    id bc = fn && [fn respondsToSelector:@selector(bitcodeData)] ? [fn bitcodeData] : nil;
    if (!nm || !bc || ![bc length]) {
        snprintf(err, sizeof err, "compute pipeline: function %s (%s) has no AIR", nm ? [nm UTF8String] : "?",
                 fn ? object_getClassName(fn) : "nil");
        if (error) *error = library_error(err);
        return nil;
    }
    PectinPolarisComputePipeline *p = [[PectinPolarisComputePipeline alloc] init];
    p->_device = [device retain];
    p->_label = [label copy];
    p->_air = [[NSData alloc] initWithBytes:[bc bytes] length:[bc length]];
    p->_name = strdup([nm UTF8String]);
    static const uint32_t kProbe[3] = {64, 1, 1};
    const PolarisVariant *v = pipeline_variant(p, kProbe, NULL, err, sizeof err);
    if (!v) {
        fprintf(stderr, "PectinPolaris: %s\n", err);
        if (error) *error = library_error(err);
        [p release];
        return nil;
    }
    /* GCN: 256 VGPRs and 800 SGPRs per SIMD lane/SIMD, 4 SIMDs per CU, at
     * most 10 waves per SIMD; a threadgroup runs on one CU. */
    const uint32_t vgprs = v->h.num_vgprs ? (v->h.num_vgprs + 3) & ~3u : 4;
    const uint32_t sgprs = v->h.num_sgprs ? (v->h.num_sgprs + 7) & ~7u : 8;
    uint32_t waves = 256 / vgprs;
    if (800 / sgprs < waves) waves = 800 / sgprs;
    if (waves > 10) waves = 10;
    NSUInteger max = (NSUInteger)waves * 4 * 64;
    if (max > 1024) max = 1024;
    if (descMax && descMax < max) max = descMax;
    p->_maxThreads = max;
    p->_lds = v->h.lds_bytes;
    return p;
}

/* A pipeline for one of the RX 580 compositor's kernels (mfws_polaris.h): mfws's fragment shader for the
 * pipeline key, as a compute kernel for MFWSP_LOCAL x 1 x 1 threads, bound as mfws_polaris.h says. */
static PectinPolarisComputePipeline *new_compositor_pipeline(id device, uint64_t key, int dstFormat, NSError **error) {
    char err[400] = "", name[48];
    snprintf(name, sizeof name, "mfws_cs_%016llx_%d", (unsigned long long)key, dstFormat);
    PectinPolarisComputePipeline *p = [[PectinPolarisComputePipeline alloc] init];
    p->_device = [device retain];
    p->_name = strdup(name);
    pthread_mutex_lock(&gCompileLock);
    struct paco_kernel k = {0};
    const CFTimeInterval t0 = CFAbsoluteTimeGetCurrent();
    const PolarisVariant *v = NULL;
    if (mfwsp_compile(key, dstFormat, false, false, &k, err, sizeof err))
        v = install_variant(p, &k, NULL, t0, err, sizeof err);
    paco_kernel_free(&k);
    pthread_mutex_unlock(&gCompileLock);
    if (!v) {
        fprintf(stderr, "PectinPolaris: %s\n", err);
        if (error) *error = library_error(err);
        [p release];
        return nil;
    }
    p->_maxThreads = MFWSP_LOCAL;
    p->_lds = v->h.lds_bytes;
    return p;
}

/* A WindowServer render pipeline (QuartzCore AIR vertex + fragment function) as RX 580 compute kernels
 * (air_polaris.h): translated once, then one vertex + fragment kernel pair per draw kind (struct airp_key). */
enum { kAirVariants = 24 };
@interface PectinPolarisAirPipeline : NSObject {
@public
    struct airp_pipeline *_p;
    struct airp_info _info;
    uint32_t _n;
    struct { struct airp_key key; PectinPolarisComputePipeline *vs, *fs; char err[200]; } _v[kAirVariants];
}
@end
@implementation PectinPolarisAirPipeline
- (void)dealloc {
    for (uint32_t i = 0; i < _n; ++i) {
        [_v[i].vs release];
        [_v[i].fs release];
    }
    pthread_mutex_lock(&gCompileLock);
    airp_destroy(_p);
    pthread_mutex_unlock(&gCompileLock);
    [super dealloc];
}
@end

static PectinPolarisComputePipeline *air_kernel(id device, const char *name, const struct paco_kernel *k,
                                                CFTimeInterval t0, char *err, size_t errlen) {
    PectinPolarisComputePipeline *p = [[PectinPolarisComputePipeline alloc] init];
    p->_device = [device retain];
    p->_name = strdup(name);
    const PolarisVariant *v = install_variant(p, k, NULL, t0, err, errlen);
    if (!v) {
        [p release];
        return nil;
    }
    p->_maxThreads = AIRP_LOCAL;
    p->_lds = v->h.lds_bytes;
    return p;
}

/* The kernels of 'air' for 'key' (compiled on first use, under gCompileLock: seconds for a cold uber shader,
 * so the caller asks off its drawing thread). NO + reason when this kind of draw can't run here (remembered). */
static BOOL air_kernels(id device, PectinPolarisAirPipeline *air, const struct airp_key *key, id *vs, id *fs,
                        char *err, size_t errlen) {
    pthread_mutex_lock(&gCompileLock);
    for (uint32_t i = 0; i < air->_n; ++i) {
        if (memcmp(&air->_v[i].key, key, sizeof(*key))) continue;
        *vs = air->_v[i].vs;
        *fs = air->_v[i].fs;
        if (!*vs) snprintf(err, errlen, "%s", air->_v[i].err);
        pthread_mutex_unlock(&gCompileLock);
        return *vs != nil;
    }
    struct paco_kernel kv = {0}, kf = {0};
    const CFTimeInterval t0 = CFAbsoluteTimeGetCurrent();
    PectinPolarisComputePipeline *pv = nil, *pf = nil;
    char name[64];
    if (airp_compile(air->_p, key, getenv("PECTIN_POLARIS_AIR_NIR") != NULL, &kv, &kf, err, errlen)) {
        snprintf(name, sizeof name, "air_vs_%u", air->_n);
        pv = air_kernel(device, name, &kv, t0, err, errlen);
        snprintf(name, sizeof name, "air_fs_%u", air->_n);
        pf = pv ? air_kernel(device, name, &kf, t0, err, errlen) : nil;
        if (!pf) {
            [pv release];
            pv = nil;
        }
    }
    paco_kernel_free(&kv);
    paco_kernel_free(&kf);
    if (air->_n < kAirVariants) {
        air->_v[air->_n].key = *key;
        air->_v[air->_n].vs = pv;
        air->_v[air->_n].fs = pf;
        snprintf(air->_v[air->_n].err, sizeof air->_v[0].err, "%s", pv ? "" : err);
        air->_n++;
    } else {
        [pv autorelease];
        [pf autorelease];
    }
    *vs = pv;
    *fs = pf;
    pthread_mutex_unlock(&gCompileLock);
    return pv != nil;
}

/* A dispatch as encoded: the pipeline variant, grid, and what each Metal
 * buffer slot held. */
enum { kSlots = 31 };
struct PolarisDispatch {
    PectinPolarisComputePipeline *pso; /* retained */
    const PolarisVariant *variant;
    uint32_t groups[3], partial[3];
    PectinPolarisBuffer *buf[kSlots]; /* retained */
    uint64_t off[kSlots];
    uint8_t *bytes[kSlots];           /* setBytes: copies */
    uint32_t len[kSlots];
    uint64_t tableMc; /* binding table of the last recording (debug output) */
    BOOL concurrent;  /* may overlap the dispatch before it (concurrent encoder, no barrier between) */
};
static void free_dispatch(struct PolarisDispatch *d) {
    if (!d) return;
    for (uint32_t i = 0; i < kSlots; ++i) {
        [d->buf[i] release];
        free(d->bytes[i]);
    }
    [d->pso release];
    free(d);
}

/* Uploads what a dispatch reads; holds gpuLock. */
static void prepare_dispatch(const PolarisOp *op) {
    for (uint32_t s = 0; s < kSlots; ++s) [op->dispatch->buf[s] prepareForGPU];
}
/* Adds the dispatch to the batch; holds gpuLock. */
static int record_dispatch(const PolarisOp *op) {
    static const uint32_t kNone[3] = {0, 0, 0};
    const struct PolarisDispatch *d = op->dispatch;
    uint64_t need = arena_need(PACO_TABLE_SLOTS * PACO_TABLE_ENTRY_BYTES);
    for (uint32_t s = 0; s < kSlots; ++s)
        if (!d->buf[s] && d->bytes[s]) need += arena_need(d->len[s]);
    if (!batch_reserve(need)) return 0;
    PolarisBinding table[PACO_TABLE_SLOTS];
    memset(table, 0, sizeof table);
    for (uint32_t s = 0; s < kSlots; ++s) {
        if (d->buf[s]) {
            table[s] = (PolarisBinding){vram_mc(d->buf[s]->_offset + d->off[s]), (uint32_t)(d->buf[s]->_length - d->off[s])};
            /* Read back only what the kernel may store to: a read-only
             * slot can be the client's read-only memory (llama.cpp wraps
             * its mmap'd model file with newBufferWithBytesNoCopy:). */
            if (d->variant->h.write_mask & (1u << s)) [d->buf[s] willWriteFrom:d->off[s] to:d->buf[s]->_length];
        } else if (d->bytes[s]) {
            table[s] = (PolarisBinding){arena_put(d->bytes[s], d->len[s]), d->len[s]};
        }
    }
    const uint32_t *partial = d->partial[0] | d->partial[1] | d->partial[2] ? d->partial : kNone;
    gTsNext = d->pso->_name;
    /* debug: PECTIN_POLARIS_CONCURRENT_ONLY=name,name: only a dispatch of a
     * kernel whose name contains one of these may overlap, and only one
     * that also matched before it */
    static const char *only = (const char *)-1;
    static int prevMatched;
    if (only == (const char *)-1) only = getenv("PECTIN_POLARIS_CONCURRENT_ONLY");
    int overlap = d->concurrent;
    if (only) {
        int match = 0;
        for (const char *p = only; *p && !match;) {
            const char *e = strchr(p, ',');
            const size_t n = e ? (size_t)(e - p) : strlen(p);
            if (n && n < 64) {
                char w[64];
                memcpy(w, p, n);
                w[n] = 0;
                match = strstr(d->pso->_name, w) != NULL;
            }
            p += n + (e ? 1 : 0);
        }
        overlap = overlap && match && prevMatched;
        prevMatched = match;
    }
    /* debug: PECTIN_POLARIS_CONCURRENT_LOG=N prints the first N overlapping pairs */
    static int logLeft = -1;
    static const char *prevName;
    if (logLeft < 0) logLeft = getenv("PECTIN_POLARIS_CONCURRENT_LOG") ? atoi(getenv("PECTIN_POLARIS_CONCURRENT_LOG")) : 0;
    static char prevSlots[256];
    char slots[256];
    int sl = 0;
    slots[0] = 0;
    for (uint32_t s = 0; s < 6 && sl < 200; ++s)
        sl += snprintf(slots + sl, sizeof slots - sl, " %u:%llx", s, (unsigned long long)table[s].addr);
    if (overlap && logLeft > 0) {
        logLeft--;
        fprintf(stderr, "[PectinPolaris] overlap %s [%s] -> %s [%s] groups %ux%ux%u local %ux%ux%u\n", prevName ? prevName : "?",
                prevSlots, d->pso->_name, slots, d->groups[0], d->groups[1], d->groups[2], d->variant->h.local[0],
                d->variant->h.local[1], d->variant->h.local[2]);
    }
    prevName = d->pso->_name;
    memcpy(prevSlots, slots, sizeof slots);
    gDispatchConcurrent = overlap;
    ((struct PolarisDispatch *)d)->tableMc = batch_dispatch(d->variant->codeOffset, &d->variant->h, table, d->groups, partial);
    gDispatchConcurrent = 0;
    return 1;
}

@interface PectinPolarisComputeEncoder : NSObject {
@public
    PectinPolarisCommandBuffer *_cb; /* not retained, as the blit encoder */
    NSString *_label;
    PectinPolarisComputePipeline *_pso;
    PectinPolarisBuffer *_buf[kSlots];
    uint64_t _off[kSlots];
    uint8_t *_bytes[kSlots];
    uint32_t _len[kSlots];
    uint32_t _tgLen[PACO_MAX_TG_BUFFERS];
    BOOL _concurrent; /* MTLDispatchTypeConcurrent */
    BOOL _overlapOK;  /* the next dispatch may overlap the previous one (no barrier since) */
}
@end

@implementation PectinPolarisComputeEncoder
- (void)dealloc {
    for (uint32_t i = 0; i < kSlots; ++i) {
        [_buf[i] release];
        free(_bytes[i]);
    }
    [_pso release];
    [_label release];
    [super dealloc];
}
- (BOOL)conformsToProtocol:(Protocol *)p {
    const char *n = protocol_getName(p);
    if (!strcmp(n, "MTLComputeCommandEncoder") || !strcmp(n, "MTLCommandEncoder")) return YES;
    return [super conformsToProtocol:p];
}
- (id)device { return _cb->_queue->_device; }
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label {
    [_label release];
    _label = [label copy];
}
- (MTLDispatchType)dispatchType { return _concurrent ? MTLDispatchTypeConcurrent : MTLDispatchTypeSerial; }
- (void)setComputePipelineState:(id)pso {
    [_pso release];
    _pso = [pso retain];
}
- (void)clearSlot:(NSUInteger)i {
    [_buf[i] release];
    _buf[i] = nil;
    free(_bytes[i]);
    _bytes[i] = NULL;
    _len[i] = 0;
    _off[i] = 0;
}
- (void)setBuffer:(id)buffer offset:(NSUInteger)offset atIndex:(NSUInteger)index {
    if (index >= kSlots) return;
    [buffer retain];
    [self clearSlot:index];
    _buf[index] = buffer;
    _off[index] = offset;
}
- (void)setBuffers:(const id __unsafe_unretained *)buffers offsets:(const NSUInteger *)offsets withRange:(NSRange)range {
    for (NSUInteger i = 0; i < range.length; ++i)
        [self setBuffer:buffers[i] offset:offsets ? offsets[i] : 0 atIndex:range.location + i];
}
- (void)setBufferOffset:(NSUInteger)offset atIndex:(NSUInteger)index {
    if (index < kSlots) _off[index] = offset;
}
- (void)setBytes:(const void *)bytes length:(NSUInteger)length atIndex:(NSUInteger)index {
    if (index >= kSlots || !bytes || !length || length > kInlineBytes) return;
    [self clearSlot:index];
    _bytes[index] = malloc(length);
    memcpy(_bytes[index], bytes, length);
    _len[index] = (uint32_t)length;
}
- (void)setThreadgroupMemoryLength:(NSUInteger)length atIndex:(NSUInteger)index {
    if (index < PACO_MAX_TG_BUFFERS) _tgLen[index] = length > kMaxLds ? kMaxLds + 1u : (uint32_t)length;
}
/* groups: threadgroups per dimension; partial: threads in the last
 * threadgroup of a dimension when it is smaller, else 0. */
- (void)encodeGroups:(const uint32_t[3])groups partial:(const uint32_t[3])partial local:(MTLSize)tg {
    char err[400] = "";
    const uint32_t local[3] = {(uint32_t)tg.width, (uint32_t)tg.height, (uint32_t)tg.depth};
    const PolarisVariant *v = NULL;
    if (!_pso) {
        snprintf(err, sizeof err, "dispatch without a compute pipeline state");
    } else if (!local[0] || !local[1] || !local[2] || (NSUInteger)local[0] * local[1] * local[2] > _pso->_maxThreads) {
        snprintf(err, sizeof err, "%s: threadgroup %ux%ux%u is outside 1..%lu threads", _pso->_name, local[0],
                 local[1], local[2], (unsigned long)_pso->_maxThreads);
    } else {
        v = pipeline_variant(_pso, local, _tgLen, err, sizeof err);
    }
    if (!groups[0] || !groups[1] || !groups[2]) return; /* an empty grid does nothing */
    if (!v) {
        fprintf(stderr, "PectinPolaris: %s\n", err);
        _cb->_encodeFailed = YES;
        return;
    }
    struct PolarisDispatch *d = calloc(1, sizeof *d);
    d->pso = [_pso retain];
    d->variant = v;
    memcpy(d->groups, groups, sizeof d->groups);
    memcpy(d->partial, partial, sizeof d->partial);
    d->concurrent = _overlapOK; /* never the encoder's first dispatch */
    _overlapOK = _concurrent;
    for (uint32_t i = 0; i < kSlots; ++i) {
        d->buf[i] = [_buf[i] retain];
        d->off[i] = _off[i];
        if (_bytes[i]) {
            d->bytes[i] = malloc(_len[i]);
            memcpy(d->bytes[i], _bytes[i], _len[i]);
            d->len[i] = _len[i];
        }
    }
    [_cb addOp:(PolarisOp){.kind = OpDispatch, .dispatch = d}];
}
- (void)dispatchThreadgroups:(MTLSize)groups threadsPerThreadgroup:(MTLSize)tg {
    const uint32_t g[3] = {(uint32_t)groups.width, (uint32_t)groups.height, (uint32_t)groups.depth};
    const uint32_t none[3] = {0, 0, 0};
    [self encodeGroups:g partial:none local:tg];
}
- (void)dispatchThreads:(MTLSize)grid threadsPerThreadgroup:(MTLSize)tg {
    if (!tg.width || !tg.height || !tg.depth) {
        const uint32_t none[3] = {0, 0, 0}, one[3] = {1, 1, 1};
        [self encodeGroups:one partial:none local:tg];
        return;
    }
    const NSUInteger n[3] = {grid.width, grid.height, grid.depth}, l[3] = {tg.width, tg.height, tg.depth};
    uint32_t g[3], partial[3] = {0, 0, 0};
    BOOL uneven = NO;
    for (int i = 0; i < 3; ++i) {
        g[i] = (uint32_t)((n[i] + l[i] - 1) / l[i]);
        uneven |= n[i] % l[i] != 0;
    }
    /* With PARTIAL_TG_EN every dimension's last threadgroup takes its size
     * from NUM_THREAD_PARTIAL, so a dimension that divides evenly gets the
     * full size there (as RADV's unaligned dispatch). */
    for (int i = 0; i < 3 && uneven; ++i) partial[i] = (uint32_t)(n[i] % l[i] ? n[i] % l[i] : l[i]);
    [self encodeGroups:g partial:partial local:tg];
}
- (void)memoryBarrierWithScope:(MTLBarrierScope)scope {
    (void)scope;
    _overlapOK = NO;
}
- (void)memoryBarrierWithResources:(const id __unsafe_unretained *)r count:(NSUInteger)n {
    (void)r;
    (void)n;
    _overlapOK = NO;
}
- (void)useResource:(id)r usage:(MTLResourceUsage)u { (void)r; (void)u; }
- (void)useResources:(const id __unsafe_unretained *)r count:(NSUInteger)n usage:(MTLResourceUsage)u {
    (void)r; (void)n; (void)u;
}
- (void)useHeap:(id)h { (void)h; }
- (uint64_t)globalTraceObjectID { return (uint64_t)(uintptr_t)self; }
- (void)updateFence:(id)fence { (void)fence; }
- (void)waitForFence:(id)fence { (void)fence; }
- (void)insertDebugSignpost:(NSString *)s { (void)s; }
- (void)pushDebugGroup:(NSString *)s { (void)s; }
- (void)popDebugGroup { }
- (void)endEncoding { _cb->_encoding = NO; }
POLARIS_FORWARDING("MTLComputeCommandEncoder", "MTLCommandEncoder")
@end


/* Uploads what an operation reads or writes in part. Holds gpuLock. */
/* Marks the buffers an operation reads (before any prepare_op of the commit):
 * dispatch bindings always count as read; a blit destination doesn't when it
 * covers whole 8-byte words (the readback granule). */
static void mark_reads(const PolarisOp *op) {
    const uint64_t gen = gPol.commitGen;
    if (op->kind == OpDispatch) {
        for (uint32_t s = 0; s < kSlots; ++s)
            if (op->dispatch->buf[s]) op->dispatch->buf[s]->_readGen = gen;
        return;
    }
    if (op->src) op->src->_readGen = gen;
    if (op->dst && ((op->dstOffset | op->length) & 7)) op->dst->_readGen = gen;
}
static void prepare_op(const PolarisOp *op) {
    if (op->kind == OpDispatch) {
        prepare_dispatch(op);
        return;
    }
    [op->src prepareForGPU];
    [op->dst prepareForGPU];
}

/* Adds one operation to the batch. Holds gpuLock. */
static int record_op(const PolarisOp *op) {
    static const uint32_t kFull[3] = {0, 0, 0};
    if (op->kind == OpDispatch) return record_dispatch(op);
    PolarisBinding table[PACO_TABLE_SLOTS];
    memset(table, 0, sizeof table);
    if (!batch_reserve(arena_need(PACO_TABLE_SLOTS * PACO_TABLE_ENTRY_BYTES) + arena_need(32))) return 0;
    if (op->kind == OpFill) {
        const uint64_t start = op->dst->_offset + op->dstOffset, word = start & ~3ull;
        const uint32_t first = (uint32_t)(start & 3);
        const uint64_t threads = (first + op->length + 3) / 4, local = gPol.fill.h.local[0];
        const uint32_t params[4] = {first, (uint32_t)op->length, op->value * 0x01010101u, 0};
        table[0] = (PolarisBinding){vram_mc(word), (uint32_t)(op->dst->_allocLength - (word - op->dst->_offset))};
        table[1] = (PolarisBinding){arena_put(params, sizeof params), sizeof params};
        const uint32_t groups[3] = {(uint32_t)((threads + local - 1) / local), 1, 1};
        gTsNext = "(blit fill)";
        batch_dispatch(gPol.fill.codeOffset, &gPol.fill.h, table, groups, kFull);
    } else if (!batch_copy(op->dst->_offset + op->dstOffset, op->dst->_offset + op->dst->_allocLength,
                           op->src->_offset + op->srcOffset, op->src->_offset + op->src->_allocLength, op->length)) {
        return 0;
    }
    [op->dst willWriteFrom:op->dstOffset to:op->dstOffset + op->length];
    return 1;
}

/* Reads back what the commit wrote. Holds gpuLock. */
static void finish_op(const PolarisOp *op) {
    if (op->kind == OpDispatch) {
        for (uint32_t s = 0; s < kSlots; ++s) [op->dispatch->buf[s] finishCommit];
        return;
    }
    [op->dst finishCommit];
}

/* Debug output: the VRAM range each buffer slot of a dispatch binds. */
static void print_slots(const struct PolarisDispatch *d) {
    for (uint32_t s = 0; s < kSlots; ++s) {
        PectinPolarisBuffer *b = d->buf[s];
        if (!b) continue;
        fprintf(stderr, "[PectinPolaris]   slot %u%s: VRAM 0x%llx (buffer 0x%llx-0x%llx%s)\n", s,
                (d->variant->h.write_mask & (1u << s)) ? " writes" : "", (unsigned long long)(b->_offset + d->off[s]),
                (unsigned long long)b->_offset, (unsigned long long)(b->_offset + b->_allocLength), b->_high ? ", high" : "");
    }
}
static void print_op(uint32_t i, const PolarisOp *op) {
    if (op->kind == OpFill) {
        fprintf(stderr, "[PectinPolaris]  op %u fill VRAM 0x%llx, %llu bytes\n", i,
                (unsigned long long)(op->dst->_offset + op->dstOffset), (unsigned long long)op->length);
    } else if (op->kind == OpCopy) {
        fprintf(stderr, "[PectinPolaris]  op %u copy to VRAM 0x%llx from 0x%llx, %llu bytes\n", i,
                (unsigned long long)(op->dst->_offset + op->dstOffset),
                (unsigned long long)(op->src->_offset + op->srcOffset), (unsigned long long)op->length);
    } else {
        const struct PolarisDispatch *d = op->dispatch;
        fprintf(stderr, "[PectinPolaris]  op %u %s grid %ux%ux%u local %ux%ux%u\n", i, d->pso->_name, d->groups[0],
                d->groups[1], d->groups[2], d->variant->h.local[0], d->variant->h.local[1], d->variant->h.local[2]);
        print_slots(d);
    }
}

/* PECTIN_POLARIS_WATCH: see watch_note_upload. Holds gpuLock. */
/* opIndex >= 0: called right after that operation ran on its own. */
static void watch_check(const PolarisOp *ops, uint32_t count, int opIndex) {
    if (!gWatchInit) {
        gWatchInit = 1;
        const char *e = getenv("PECTIN_POLARIS_WATCH");
        while (e && *e && gWatchCount < kWatchMax) {
            char *end = NULL;
            const uint64_t at = strtoull(e, &end, 0) & ~7ull;
            uint64_t len = (end && *end == ':') ? strtoull(end + 1, &end, 0) : (128u << 10);
            len = (len + 7) & ~7ull;
            if (len > kStageBytes) len = kStageBytes;
            const int w = gWatchCount;
            gWatchSnap[w] = malloc(len);
            gWatchNow[w] = malloc(len);
            if (!gWatchSnap[w] || !gWatchNow[w] || !len) break;
            gWatchAt[w] = at;
            gWatchLen[w] = len;
            ++gWatchCount;
            fprintf(stderr, "[PectinPolaris] WATCH %d: VRAM 0x%llx, %llu bytes\n", w, (unsigned long long)at,
                    (unsigned long long)len);
            e = (end && *end == ',') ? end + 1 : NULL;
        }
    }
    if (!gWatchCount || gWatchReports >= 12) return;
    /* the binding tables as the GPU read them, before the reads below reuse the arena */
    static uint32_t tables[24][PACO_TABLE_SLOTS * 4];
    /* op i's table is tables[i], or tables[0] with opIndex */
    for (uint32_t i = opIndex >= 0 ? (uint32_t)opIndex : 0; i < count && (opIndex >= 0 ? i == (uint32_t)opIndex : i < 24); ++i)
        if (ops[i].kind == OpDispatch && ops[i].dispatch->tableMc)
            vram_read_any(tables[opIndex >= 0 ? 0 : i], ops[i].dispatch->tableMc - gPol.fbMc, sizeof tables[0]);
    int any = 0, printedOps = 0;
    for (int w = 0; w < gWatchCount; ++w) {
        const uint32_t uploads = gWatchUploads[w];
        gWatchUploads[w] = 0;
        if (gWatchAt[w] >= gPol.vramBytes) {
            if (!stage_download(gWatchNow[w], gWatchAt[w], gWatchLen[w])) return;
        } else {
            vram_read_any(gWatchNow[w], gWatchAt[w], gWatchLen[w]);
        }
        if (!gWatchHaveSnap) {
            memcpy(gWatchSnap[w], gWatchNow[w], gWatchLen[w]);
            continue;
        }
        uint64_t first = UINT64_MAX, last = 0, changed = 0;
        for (uint64_t i = 0; i < gWatchLen[w]; ++i) {
            if (gWatchSnap[w][i] == gWatchNow[w][i]) continue;
            if (first == UINT64_MAX) first = i;
            last = i;
            ++changed;
        }
        if (!changed) continue;
        any = 1;
        fprintf(stderr, "[PectinPolaris] WATCH %d changed in commit %llu (%u ops)%s: %llu bytes in +0x%llx..+0x%llx%s\n", w,
                (unsigned long long)gPol.commitGen, count, opIndex >= 0 ? ", by the op below" : "",
                (unsigned long long)changed, (unsigned long long)first, (unsigned long long)last,
                uploads ? ", an upload covered it" : "");
        const uint64_t at = first & ~15ull;
        fprintf(stderr, "[PectinPolaris]   was:");
        for (uint64_t i = at; i < at + 32 && i < gWatchLen[w]; ++i) fprintf(stderr, " %02x", gWatchSnap[w][i]);
        fprintf(stderr, "\n[PectinPolaris]   now:");
        for (uint64_t i = at; i < at + 32 && i < gWatchLen[w]; ++i) fprintf(stderr, " %02x", gWatchNow[w][i]);
        fprintf(stderr, "\n");
        memcpy(gWatchSnap[w], gWatchNow[w], gWatchLen[w]);
        if (uploads || printedOps) continue;
        printedOps = 1;
        for (uint32_t i = opIndex >= 0 ? (uint32_t)opIndex : 0; i < count && i < (opIndex >= 0 ? (uint32_t)opIndex + 1 : 24); ++i) {
            print_op(i, &ops[i]);
            if (ops[i].kind != OpDispatch || !ops[i].dispatch->tableMc) continue;
            fprintf(stderr, "[PectinPolaris]   table at MC 0x%llx as the GPU read it:",
                    (unsigned long long)ops[i].dispatch->tableMc);
            const uint32_t *tb = tables[opIndex >= 0 ? 0 : i];
            for (uint32_t t = 0; t < PACO_TABLE_SLOTS; ++t)
                if (tb[4 * t] | tb[4 * t + 1])
                    fprintf(stderr, " [%u] 0x%x%08x+0x%x", t, tb[4 * t + 1], tb[4 * t], tb[4 * t + 2]);
            fprintf(stderr, "\n");
        }
    }
    gWatchHaveSnap = 1;
    if (any) ++gWatchReports;
}

/* PECTIN_POLARIS_VERIFY=N (debug): every N command buffers, reads back all
 * read-only client memory above the aperture (llama.cpp's mmap'd model) and
 * compares it with the client's bytes; nothing on the GPU should ever write
 * it. Reports the ranges that differ. Slow (~70 MB/s). Holds gpuLock. */
static void verify_check(void) {
    static int every = -1;
    if (every < 0) {
        const char *e = getenv("PECTIN_POLARIS_VERIFY");
        every = e ? atoi(e) : 0;
    }
    if (every <= 0 || gPol.commitGen % (uint64_t)every) return;
    static uint8_t *tmp;
    if (!tmp) tmp = malloc(kStageBytes);
    if (!tmp) return;
    const double t0 = now_s();
    uint64_t checked = 0, bad = 0;
    int reports = 0;
    for (int i = 0; i < kVerifyMax; ++i) {
        PectinPolarisBuffer *b = gVerifyBufs[i];
        if (!b || !b->_synced) continue;
        const uint64_t n = b->_hostBytes & ~7ull;
        for (uint64_t at = 0; at < n; at += kStageBytes) {
            const uint64_t len = n - at < kStageBytes ? n - at : kStageBytes;
            if (!stage_download(tmp, b->_offset + at, len)) return;
            checked += len;
            if (!memcmp(tmp, b->_host + at, len)) continue;
            for (uint64_t j = 0; j < len; j += 64) {
                const uint64_t m = len - j < 64 ? len - j : 64;
                if (!memcmp(tmp + j, b->_host + at + j, m)) continue;
                uint64_t k = j;
                while (k + 64 <= len && memcmp(tmp + k, b->_host + at + k, 64)) k += 64;
                bad += k - j;
                if (reports++ < 8) {
                    fprintf(stderr, "[PectinPolaris] VERIFY commit %llu: VRAM 0x%llx-0x%llx differs (buffer +0x%llx)\n",
                            (unsigned long long)gPol.commitGen, (unsigned long long)(b->_offset + at + j),
                            (unsigned long long)(b->_offset + at + k), (unsigned long long)(at + j));
                    fprintf(stderr, "[PectinPolaris]   vram:");
                    for (uint64_t x = j; x < j + 16; ++x) fprintf(stderr, " %02x", tmp[x]);
                    fprintf(stderr, "\n[PectinPolaris]   host:");
                    for (uint64_t x = j; x < j + 16; ++x) fprintf(stderr, " %02x", b->_host[at + x]);
                    fprintf(stderr, "\n");
                }
                j = k;
            }
        }
    }
    fprintf(stderr, "[PectinPolaris] VERIFY commit %llu: %llu MiB checked, %llu bytes differ (%.1f s)\n",
            (unsigned long long)gPol.commitGen, (unsigned long long)(checked >> 20), (unsigned long long)bad,
            now_s() - t0);
}

/* PECTIN_POLARIS_NANCHECK=1: after each command buffer, scans the first MiB
 * each dispatch stored to for NaN/Inf floats and names the first few
 * dispatches that made any (kernel, grid, setBytes arguments). Slow; for
 * finding a kernel that goes wrong on real data. Holds gpuLock. */
static int gNanCheck = -1, gNanReports;
static void nan_check_op(const PolarisOp *op) {
    if (gNanCheck < 0) gNanCheck = getenv("PECTIN_POLARIS_NANCHECK") != NULL;
    if (!gNanCheck || op->kind != OpDispatch || gNanReports >= 6) return;
    const struct PolarisDispatch *d = op->dispatch;
    static uint32_t *tmp;
    if (!tmp) tmp = malloc(1u << 20);
    for (uint32_t s = 0; s < kSlots && tmp; ++s) {
        PectinPolarisBuffer *b = d->buf[s];
        if (!b || !(d->variant->h.write_mask & (1u << s)) || d->off[s] >= b->_length) continue;
        uint64_t n = b->_length - d->off[s];
        if (n > (1u << 20)) n = 1u << 20;
        n &= ~7ull;
        const uint64_t at = b->_offset + d->off[s];
        if (!n || (at & 7)) continue;
        if (b->_high ? !stage_download(tmp, at, n) : (vram_read_any(tmp, at, n), 0)) continue;
        uint32_t bad = 0, first = 0;
        for (uint32_t i = 0; i < n / 4; ++i)
            if ((tmp[i] & 0x7f800000u) == 0x7f800000u && !bad++) first = i;
        if (!bad) continue;
        ++gNanReports;
        fprintf(stderr, "[PectinPolaris] NaN/Inf: %s grid %ux%ux%u local %ux%ux%u, slot %u: %u of %llu words, first at %u\n",
                d->pso->_name, d->groups[0], d->groups[1], d->groups[2], d->variant->h.local[0], d->variant->h.local[1],
                d->variant->h.local[2], s, bad, (unsigned long long)(n / 4), first);
        for (uint32_t a = 0; a < kSlots; ++a) {
            if (!d->bytes[a]) continue;
            fprintf(stderr, "[PectinPolaris]   setBytes slot %u (%u bytes):", a, d->len[a]);
            for (uint32_t w = 0; w < d->len[a] / 4 && w < 24; ++w) fprintf(stderr, " %x", ((const uint32_t *)d->bytes[a])[w]);
            fprintf(stderr, "\n");
        }
        print_slots(d);
        fprintf(stderr, "[PectinPolaris]   bad word ranges:");
        uint32_t ranges = 0;
        for (uint32_t i = 0; i < n / 4 && ranges < 40; ++i) {
            if ((tmp[i] & 0x7f800000u) != 0x7f800000u) continue;
            uint32_t j = i;
            while (j + 1 < n / 4 && (tmp[j + 1] & 0x7f800000u) == 0x7f800000u) ++j;
            fprintf(stderr, " %u-%u(%08x)", i, j, tmp[i]);
            ++ranges;
            i = j;
        }
        fprintf(stderr, "\n");
    }
}

/* Whether finishing the operation reads anything back (a host copy the GPU wrote in this commit). */
static int buf_needs_finish(PectinPolarisBuffer *b) {
    return b && b->_host && b->_writtenGen == gPol.commitGen && b->_writtenEnd > b->_writtenStart;
}
static int op_needs_finish(const PolarisOp *op) {
    if (op->kind == OpDispatch) {
        for (uint32_t s = 0; s < kSlots; ++s)
            if (buf_needs_finish(op->dispatch->buf[s])) return 1;
        return 0;
    }
    return buf_needs_finish(op->dst);
}

/* the command buffer's turn on its queue: wait for every one enqueued before it */
static void queue_take_seq(PectinPolarisCommandBuffer *cb) {
    PectinPolarisCommandQueue *q = cb->_queue;
    pthread_mutex_lock(&q->_orderLock);
    if (!cb->_seq) cb->_seq = ++q->_lastSeq;
    pthread_mutex_unlock(&q->_orderLock);
}
static void queue_wait_turn(PectinPolarisCommandBuffer *cb) {
    PectinPolarisCommandQueue *q = cb->_queue;
    pthread_mutex_lock(&q->_orderLock);
    while (q->_doneSeq + 1 != cb->_seq) pthread_cond_wait(&q->_orderCond, &q->_orderLock);
    pthread_mutex_unlock(&q->_orderLock);
}
static void queue_done_turn(PectinPolarisCommandBuffer *cb) {
    PectinPolarisCommandQueue *q = cb->_queue;
    pthread_mutex_lock(&q->_orderLock);
    q->_doneSeq = cb->_seq;
    pthread_cond_broadcast(&q->_orderCond);
    pthread_mutex_unlock(&q->_orderLock);
}

@implementation PectinPolarisCommandBuffer
- (void)dealloc {
    if (_pending) gpu_wait(_fence); /* its buffers stay retained until the GPU is done */
    if (_seq && _status == MTLCommandBufferStatusEnqueued) {
        /* enqueued but never committed: let the ones after it run */
        queue_wait_turn(self);
        queue_done_turn(self);
    }
    for (uint32_t i = 0; i < _opCount; ++i) {
        [_ops[i].dst release];
        [_ops[i].src release];
        free_dispatch(_ops[i].dispatch);
    }
    free(_ops);
    [_completedHandlers release];
    [_scheduledHandlers release];
    [_error release];
    [_label release];
    [_userDictionary release];
    [_queue release];
    [super dealloc];
}
/* MPSCommandBuffer forwards only what the command buffer it wraps responds to (Geekbench's GPU run asked) */
- (NSMutableDictionary *)userDictionary {
    if (!_userDictionary) _userDictionary = [[NSMutableDictionary alloc] init];
    return _userDictionary;
}
- (uint64_t)globalTraceObjectID { return (uint64_t)(uintptr_t)self; }
- (NSUInteger)protectionOptions { return 0; }
- (BOOL)conformsToProtocol:(Protocol *)p {
    if (!strcmp(protocol_getName(p), "MTLCommandBuffer")) return YES;
    return [super conformsToProtocol:p];
}
- (void)addOp:(PolarisOp)op {
    if (_opCount == _opCap) {
        _opCap = _opCap ? _opCap * 2 : 16;
        _ops = realloc(_ops, _opCap * sizeof(PolarisOp));
    }
    _ops[_opCount++] = op;
}
- (id)device { return _queue->_device; }
- (id)commandQueue { return _queue; }
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label {
    [_label release];
    _label = [label copy];
}
- (BOOL)retainedReferences { return YES; }
/* A command buffer submitted without waiting: done once its fence passes. */
- (void)settle {
    if (!_pending) return;
    if (!gpu_wait(_fence)) {
        _error = [[NSError alloc] initWithDomain:MTLCommandBufferErrorDomain code:MTLCommandBufferErrorTimeout
                                        userInfo:nil];
        _status = MTLCommandBufferStatusError;
    } else {
        _status = MTLCommandBufferStatusCompleted;
    }
    _gpuEnd = host_seconds();
    _pending = NO;
}
- (MTLCommandBufferStatus)status {
    if (_pending && gpu_fence_done(_fence)) [self settle];
    return _status;
}
- (NSError *)error {
    [self settle];
    return _error;
}
- (MTLCommandBufferErrorOption)errorOptions { return MTLCommandBufferErrorOptionNone; }
- (CFTimeInterval)GPUStartTime { return _gpuStart; }
- (CFTimeInterval)GPUEndTime { return _gpuEnd; }
- (CFTimeInterval)kernelStartTime { return _gpuStart; }
- (CFTimeInterval)kernelEndTime { return _gpuEnd; }
- (id)logs { return nil; }
- (id)blitCommandEncoder {
    if (_status > MTLCommandBufferStatusEnqueued || _encoding) return nil; /* enqueue, then encode, is allowed */
    PectinPolarisBlitEncoder *e = [[PectinPolarisBlitEncoder alloc] init];
    e->_cb = self;
    _encoding = YES;
    return [e autorelease];
}
- (id)blitCommandEncoderWithDescriptor:(id)desc { (void)desc; return [self blitCommandEncoder]; }
- (id)computeCommandEncoder {
    if (_status > MTLCommandBufferStatusEnqueued || _encoding) return nil; /* enqueue, then encode, is allowed */
    PectinPolarisComputeEncoder *e = [[PectinPolarisComputeEncoder alloc] init];
    e->_cb = self;
    _encoding = YES;
    return [e autorelease];
}
/* Concurrent: with PECTIN_POLARIS_CONCURRENT=1, dispatches between memory
 * barriers may overlap on the GPU. Off by default: two overlapping
 * kernel_rope_norm_f32 dispatches with disjoint data gave wrong results
 * (rounds 50-54; not caches, limits registers or the shader; cause unknown),
 * for about 5% on token generation. */
- (id)computeCommandEncoderWithDispatchType:(MTLDispatchType)t {
    PectinPolarisComputeEncoder *e = [self computeCommandEncoder];
    static int allow = -1;
    if (allow < 0) {
        const char *v = getenv("PECTIN_POLARIS_CONCURRENT");
        allow = v && atoi(v) != 0;
    }
    if (e && t == MTLDispatchTypeConcurrent && allow) e->_concurrent = YES;
    return e;
}
- (id)computeCommandEncoderWithDescriptor:(id)desc { (void)desc; return [self computeCommandEncoder]; }
- (id)renderCommandEncoderWithDescriptor:(id)desc { (void)desc; return nil; }
- (void)addScheduledHandler:(MTLCommandBufferHandler)block {
    if (!_scheduledHandlers) _scheduledHandlers = [[NSMutableArray alloc] init];
    id copy = [block copy];
    [_scheduledHandlers addObject:copy];
    [copy release];
}
- (void)addCompletedHandler:(MTLCommandBufferHandler)block {
    if (!_completedHandlers) _completedHandlers = [[NSMutableArray alloc] init];
    id copy = [block copy];
    [_completedHandlers addObject:copy];
    [copy release];
}
- (void)enqueue {
    if (_status != MTLCommandBufferStatusNotEnqueued) return;
    queue_take_seq(self);
    _status = MTLCommandBufferStatusEnqueued;
}
- (void)encodeSignalEvent:(id)event value:(uint64_t)value { (void)event; (void)value; }
- (void)encodeWaitForEvent:(id)event value:(uint64_t)value { (void)event; (void)value; }
- (void)pushDebugGroup:(NSString *)s { (void)s; }
- (void)popDebugGroup { }
/* Runs the operations in order, now: every operation waits for the GPU, so
 * the command buffer is complete when commit returns. */
- (void)commit {
    if (_status > MTLCommandBufferStatusEnqueued) return;
    queue_take_seq(self);
    _status = MTLCommandBufferStatusCommitted;
    [self retain];
    queue_wait_turn(self);
    os_unfair_lock_lock(&gPol.gpuLock);
    host_ensure();
    _status = MTLCommandBufferStatusScheduled;
    for (id h in _scheduledHandlers) call_block1(h, self);
    _gpuStart = host_seconds();
    /* Upload once, record every operation (one submission, or more when the
     * indirect buffer or the arena fills), wait, then read back once. */
    ++gPol.commitGen;
    int ok = !_encodeFailed;
    const double t0 = now_s();
    for (uint32_t i = 0; i < _opCount && ok; ++i) mark_reads(&_ops[i]);
    for (uint32_t i = 0; i < _opCount && ok; ++i) prepare_op(&_ops[i]);
    vram_barrier();
    const double t1 = now_s();
    const double gpu0 = gStats.gpu;
    /* PECTIN_POLARIS_WATCH: each operation is its own submission, checked after it */
    const int watchOps = gWatchCount > 0 && getenv("PECTIN_POLARIS_WATCH_OPS");
    static int profile = -1;
    if (profile < 0) {
        profile = getenv("PECTIN_POLARIS_PROFILE") != NULL && !ts_mode();
        if (profile || ts_mode()) atexit(print_prof);
    }
    for (uint32_t i = 0; i < _opCount && ok; ++i) {
        ok = record_op(&_ops[i]);
        if (ok && profile) {
            const double p0 = now_s();
            ok = batch_flush();
            prof_add(_ops[i].kind == OpDispatch ? _ops[i].dispatch->pso->_name
                     : _ops[i].kind == OpCopy   ? "(blit copy)"
                                                : "(blit fill)",
                     now_s() - p0);
        }
        if (ok && watchOps) {
            ok = batch_flush();
            if (ok) watch_check(_ops, _opCount, (int)i);
        }
    }
    /* Submitted without waiting when nothing of it is read back now: the CPU
     * records the next command buffer while the GPU runs this one. */
    static int asyncOk = -1;
    if (asyncOk < 0)
        asyncOk = gAsyncSlots && !getenv("PECTIN_POLARIS_VERIFY") && !getenv("PECTIN_POLARIS_NANCHECK") &&
                  !gWatchCount;
    BOOL deferred = NO;
    if (ok && asyncOk && !profile && !watchOps && !ts_mode() && !_completedHandlers.count) {
        int needFinish = 0;
        for (uint32_t i = 0; i < _opCount && !needFinish; ++i) needFinish = op_needs_finish(&_ops[i]);
        if (!needFinish) {
            _fence = batch_flush_async(&ok);
            deferred = ok && _fence;
        }
    }
    if (deferred) {
        /* nothing to do now */
    } else if (ok) {
        ok = batch_flush();
    } else {
        gBatch.n = gBatch.dispatches = 0;
        gBatch.arena = 0;
    }
    const double t2 = now_s();
    const double gpuRecord = gStats.gpu - gpu0; /* waits inside recording (not the readbacks after t2) */
    if (deferred) {
        gStats.prepare += t1 - t0;
        gStats.record += (t2 - t1) - gpuRecord;
        gStats.commits++;
        _pending = YES;
        os_unfair_lock_unlock(&gPol.gpuLock);
        queue_done_turn(self);
        [self release];
        return;
    }
    for (uint32_t i = 0; i < _opCount && ok; ++i) finish_op(&_ops[i]);
    for (uint32_t i = 0; i < _opCount && ok; ++i) nan_check_op(&_ops[i]);
    if (ok && !watchOps) watch_check(_ops, _opCount, -1);
    if (ok) verify_check();
    gStats.prepare += t1 - t0;
    gStats.record += (t2 - t1) - gpuRecord;
    gStats.finish += now_s() - t2;
    gStats.commits++;
    _gpuEnd = host_seconds();
    os_unfair_lock_unlock(&gPol.gpuLock);
    queue_done_turn(self);
    if (!ok) {
        _error = [[NSError alloc] initWithDomain:MTLCommandBufferErrorDomain
                                            code:_encodeFailed ? MTLCommandBufferErrorInvalidResource
                                                               : MTLCommandBufferErrorTimeout
                                        userInfo:nil];
        _status = MTLCommandBufferStatusError;
    } else {
        _status = MTLCommandBufferStatusCompleted;
    }
    for (id h in _completedHandlers) call_block1(h, self);
    [self release];
}
- (void)waitUntilScheduled { }
- (void)waitUntilCompleted { [self settle]; }
/* Pectin private (polaris_rx.inc rx_scanout): the ring fence the card writes once this command buffer is done,
 * for another process to wait on (the accelerator's WAIT); 0 when it is done already. */
- (uint32_t)pectinFence { return _pending && !gpu_fence_done(_fence) ? _fence : 0u; }
POLARIS_FORWARDING("MTLCommandBuffer")
@end

@implementation PectinPolarisCommandQueue
- (instancetype)init {
    if ((self = [super init])) {
        pthread_mutex_init(&_orderLock, NULL);
        pthread_cond_init(&_orderCond, NULL);
    }
    return self;
}
- (void)dealloc {
    pthread_cond_destroy(&_orderCond);
    pthread_mutex_destroy(&_orderLock);
    [_label release];
    [_device release];
    [super dealloc];
}
- (BOOL)conformsToProtocol:(Protocol *)p {
    if (!strcmp(protocol_getName(p), "MTLCommandQueue")) return YES;
    return [super conformsToProtocol:p];
}
- (id)device { return _device; }
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label {
    [_label release];
    _label = [label copy];
}
- (id)commandBuffer {
    PectinPolarisCommandBuffer *cb = [[PectinPolarisCommandBuffer alloc] init];
    cb->_queue = [self retain];
    return [cb autorelease];
}
- (id)commandBufferWithUnretainedReferences { return [self commandBuffer]; }
- (id)commandBufferWithDescriptor:(id)desc { (void)desc; return [self commandBuffer]; }
- (void)insertDebugCaptureBoundary { }
POLARIS_FORWARDING("MTLCommandQueue")
@end

/* ------------------------------------------------------------------------- */
/* Device                                                                    */
/* ------------------------------------------------------------------------- */
/* -[MTLDevice architecture]: not an Apple GPU. */
@interface PectinPolarisArchitecture : NSObject
@end
@implementation PectinPolarisArchitecture
- (NSString *)name { return @"amd_gfx803"; }
POLARIS_FORWARDING("MTLArchitecture")
@end

/* -[MTLDevice compiler]: Metal's back-end compiler object. Pipelines don't go
 * through it here; whatever Metal asks it is answered with nothing. */
@interface PectinPolarisCompiler : NSObject {
@public
    id _device; /* not retained: the device lives as long as the process */
}
@end
@implementation PectinPolarisCompiler
- (id)device { return _device; }
- (uint64_t)compilerFlags { return 0; }
POLARIS_FORWARDING("MTLCompiler")
@end

@interface PectinPolarisDevice : _MTLDevice {
    id _polarisService;
}
- (instancetype)initWithAcceleratorPort:(io_service_t)port;
- (instancetype)initWithAcceleratorPort:(io_service_t)port options:(uint64_t)opts;
@end

@implementation PectinPolarisDevice
- (instancetype)initWithAcceleratorPort:(io_service_t)port { return [self initWithAcceleratorPort:port options:0]; }
- (instancetype)initWithAcceleratorPort:(io_service_t)port options:(uint64_t)opts {
    /* Not before [super init]: -[_MTLDevice dealloc] expects its ivars set up. */
    self = [super init];
    if (!self) return nil;
    /* WindowServer composites with PectinMetal; it gets no device here, except the one PectinMetal's
     * RX 580 compositing hook asks for by name (graphics/metal/polaris_rx.inc, RX_DEVICE_OPTS). */
    const BOOL compositor = opts == 0x5043525843ull; /* "PCRXC" */
    if ((!strcmp(getprogname(), "WindowServer") && !compositor) || !polaris_open(port)) {
        [self release];
        return nil;
    }
    return self;
}
- (BOOL)conformsToProtocol:(Protocol *)p {
    const char *n = protocol_getName(p);
    if (!strcmp(n, "MTLDevice") || !strcmp(n, "MTLDeviceSPI")) return YES;
    return [super conformsToProtocol:p];
}
- (io_service_t)acceleratorPort { return gPol.service; }
/* MTLIOAccelService hands the device its service object after init. */
- (void)_setAcceleratorService:(id)svc {
    [svc retain];
    [_polarisService release];
    _polarisService = svc;
}
- (id)_acceleratorService { return _polarisService; }
- (void)_purgeDevice { }
- (NSString *)name { return [NSString stringWithUTF8String:gPol.model]; }
- (NSString *)vendorName { return @"AMD"; }
- (NSString *)familyName { return @"Polaris"; }
- (NSString *)productName { return [self name]; }
- (uint64_t)registryID { return gPol.registryID; }
- (BOOL)hasUnifiedMemory { return NO; }
- (BOOL)isLowPower { return NO; }
- (BOOL)isHeadless { return YES; }
- (BOOL)isRemovable { return YES; }
- (MTLDeviceLocation)location { return MTLDeviceLocationExternal; }
- (NSUInteger)locationNumber { return 0; }
- (uint64_t)maxTransferRate { return 985000000ull; /* PCIe Gen3 x1 */ }
- (uint64_t)peerGroupID { return 0; }
- (uint32_t)peerCount { return 0; }
- (uint32_t)peerIndex { return 0; }
- (uint64_t)recommendedMaxWorkingSetSize { return gPol.highBytes + gPol.clientBytes - kPrivateBytes; }
- (uint64_t)dedicatedMemorySize { return gPol.vramTotal; }
- (NSUInteger)currentAllocatedSize { return (NSUInteger)gPol.allocated; }
- (NSUInteger)maxBufferLength {
    const uint64_t direct = gPol.clientBytes - kPrivateBytes;
    return (NSUInteger)(gPol.highBytes > direct ? gPol.highBytes : direct);
}
- (MTLSize)maxThreadsPerThreadgroup { return MTLSizeMake(1024, 1024, 1024); }
- (NSUInteger)maxThreadgroupMemoryLength { return kMaxLds; }
- (BOOL)supportsFamily:(MTLGPUFamily)family { return family == MTLGPUFamilyCommon1; }
- (BOOL)supportsFeatureSet:(NSUInteger)fs { (void)fs; return NO; }
- (BOOL)supportsTextureSampleCount:(NSUInteger)count { return count == 1; }
- (BOOL)supportsRaytracing { return NO; }
- (BOOL)supportsFunctionPointers { return NO; }
- (BOOL)supportsDynamicLibraries { return NO; }
- (BOOL)supports32BitFloatFiltering { return NO; }
- (BOOL)supports32BitMSAA { return NO; }
- (BOOL)supportsCounterSampling:(NSUInteger)pt { (void)pt; return NO; }
- (id)counterSets { return nil; }
- (void)sampleTimestamps:(MTLTimestamp *)cpu gpuTimestamp:(MTLTimestamp *)gpu {
    const uint64_t ns = (uint64_t)(host_seconds() * 1e9);
    if (cpu) *cpu = ns;
    if (gpu) *gpu = ns;
}
/* Libraries come from _MTLDevice (Apple's front end makes AIR); pipelines
 * compile that AIR with paco_compile. */
- (NSUInteger)featureProfile { return 10001; /* not an Apple GPU (see graphics/metal/device.m) */ }
- (void)initFeatureQueries { }
- (id)architecture {
    static PectinPolarisArchitecture *sArch;
    if (!sArch) {
        PectinPolarisArchitecture *a = [[PectinPolarisArchitecture alloc] init];
        if (!__sync_bool_compare_and_swap(&sArch, nil, a)) [a release];
    }
    return sArch;
}
- (id)compiler {
    static PectinPolarisCompiler *sCompiler;
    if (!sCompiler) {
        PectinPolarisCompiler *c = [[PectinPolarisCompiler alloc] init];
        c->_device = self;
        if (!__sync_bool_compare_and_swap(&sCompiler, nil, c)) [c release];
    }
    return sCompiler;
}
- (id)newComputePipelineStateWithFunction:(id)fn error:(NSError **)err {
    return new_compute_pipeline(self, fn, nil, 0, err);
}
/* Pectin private: the RX 580 compositor's kernel for an mfws pipeline key and destination format
 * (graphics/polaris/mfws_polaris.h), as a compute pipeline state for 64-thread threadgroups. */
- (id)newPectinCompositorPipelineWithKey:(uint64_t)key format:(int)dstFormat error:(NSError **)err {
    return new_compositor_pipeline(self, key, dstFormat, err);
}
/* Pectin private (air_polaris.h): a render pipeline described as mfrp does (struct mfrp_pipeline_desc,
 * graphics/compiler/mfcs.h) as RX 580 compute kernels. Translates its AIR: slow, call off the drawing thread. */
- (id)newPectinAirPipeline:(const void *)desc error:(NSError **)err {
    char e[400] = "";
    pthread_mutex_lock(&gCompileLock);
    struct airp_pipeline *p = airp_create((const struct mfrp_pipeline_desc *)desc, e, sizeof e);
    pthread_mutex_unlock(&gCompileLock);
    if (!p) {
        if (err) *err = library_error(e);
        return nil;
    }
    PectinPolarisAirPipeline *a = [[PectinPolarisAirPipeline alloc] init];
    a->_p = p;
    a->_info = *airp_info(p);
    return a;
}
/* struct airp_info of a pipeline from newPectinAirPipeline:error: */
- (const void *)pectinAirInfo:(id)air {
    return air ? &((PectinPolarisAirPipeline *)air)->_info : NULL;
}
/* Its vertex and fragment kernels for a draw kind (struct airp_key), compiled on first use (slow). Not retained:
 * they live as long as the pipeline. */
- (BOOL)pectinAirKernels:(id)air key:(const void *)key vertex:(id *)vs fragment:(id *)fs error:(NSError **)err {
    char e[400] = "";
    id v = nil, f = nil;
    const BOOL ok = air && air_kernels(self, air, key, &v, &f, e, sizeof e);
    if (vs) *vs = v;
    if (fs) *fs = f;
    if (!ok && err) *err = library_error(air ? e : "no AIR pipeline");
    return ok;
}
- (id)newComputePipelineStateWithFunction:(id)fn options:(MTLPipelineOption)opts reflection:(id *)refl
                                    error:(NSError **)err {
    (void)opts;
    if (refl) *refl = nil;
    return new_compute_pipeline(self, fn, nil, 0, err);
}
- (id)newComputePipelineStateWithDescriptor:(MTLComputePipelineDescriptor *)desc options:(MTLPipelineOption)opts
                                 reflection:(id *)refl error:(NSError **)err {
    (void)opts;
    if (refl) *refl = nil;
    return new_compute_pipeline(self, [desc computeFunction], [desc label], [desc maxTotalThreadsPerThreadgroup], err);
}
- (id)newComputePipelineStateWithDescriptor:(MTLComputePipelineDescriptor *)desc error:(NSError **)err {
    return [self newComputePipelineStateWithDescriptor:desc options:0 reflection:NULL error:err];
}
- (void)newComputePipelineStateWithFunction:(id)fn completionHandler:(void (^)(id, NSError *))handler {
    NSError *err = nil;
    id p = new_compute_pipeline(self, fn, nil, 0, &err);
    call_block2((id)handler, p, err);
    [p release];
}
- (void)newComputePipelineStateWithFunction:(id)fn options:(MTLPipelineOption)opts
                          completionHandler:(void (^)(id, id, NSError *))handler {
    (void)opts;
    NSError *err = nil;
    id p = new_compute_pipeline(self, fn, nil, 0, &err);
    call_block3((id)handler, p, nil, err);
    [p release];
}
- (void)newComputePipelineStateWithDescriptor:(MTLComputePipelineDescriptor *)desc options:(MTLPipelineOption)opts
                            completionHandler:(void (^)(id, id, NSError *))handler {
    NSError *err = nil;
    id p = [self newComputePipelineStateWithDescriptor:desc options:opts reflection:NULL error:&err];
    call_block3((id)handler, p, nil, err);
    [p release];
}
- (id)newCommandQueue {
    PectinPolarisCommandQueue *q = [[PectinPolarisCommandQueue alloc] init];
    q->_device = [self retain];
    return q;
}
- (id)newCommandQueueWithMaxCommandBufferCount:(NSUInteger)n { (void)n; return [self newCommandQueue]; }
static int is_private(NSUInteger options) {
    return ((options >> MTLResourceStorageModeShift) & 0xf) == MTLStorageModePrivate;
}
- (id)newBufferWithLength:(NSUInteger)length options:(MTLResourceOptions)options {
    return new_buffer(self, length, options, is_private(options) || length > kDirectMaxBytes);
}
/* The client's memory is the buffer's contents, so it is uploaded before
 * and read back after the GPU uses it, like any host copy. */
- (id)newBufferWithBytesNoCopy:(void *)ptr length:(NSUInteger)length options:(MTLResourceOptions)options
                   deallocator:(id)deallocator {
    const NSUInteger mode = (options >> MTLResourceStorageModeShift) & 0xf;
    if (!ptr || mode == MTLStorageModePrivate) return nil;
    const BOOL readOnly = !host_range_writable(ptr, length);
    PectinPolarisBuffer *b = new_buffer(self, length, MTLResourceStorageModePrivate, readOnly || length > kDirectMaxBytes);
    if (!b) return nil;
    b->_options = options;
    b->_host = ptr;
    b->_hostBytes = length;
    b->_clientHost = YES;
    b->_readOnlyHost = readOnly;
    b->_deallocator = [deallocator copy];
    if (readOnly && b->_high) {
        os_unfair_lock_lock(&gPol.gpuLock);
        for (int i = 0; i < kVerifyMax; ++i)
            if (!gVerifyBufs[i]) {
                gVerifyBufs[i] = b; /* not retained: dealloc takes it out */
                break;
            }
        os_unfair_lock_unlock(&gPol.gpuLock);
    }
    return b;
}
- (id)newBufferWithBytes:(const void *)ptr length:(NSUInteger)length options:(MTLResourceOptions)options {
    PectinPolarisBuffer *b = new_buffer(self, length, options, is_private(options) || length > kDirectMaxBytes);
    if (!b) return nil;
    if (b->_host) {
        memcpy(b->_host, ptr, length);
    } else if (b->_high) {
        os_unfair_lock_lock(&gPol.gpuLock);
        host_ensure();
        const int ok = stage_upload(b->_offset, ptr, length);
        os_unfair_lock_unlock(&gPol.gpuLock);
        if (!ok) {
            [b release];
            return nil;
        }
    } else {
        /* private: straight to VRAM through a padded copy */
        uint8_t *tmp = calloc(1, b->_allocLength);
        if (!tmp) {
            [b release];
            return nil;
        }
        memcpy(tmp, ptr, length);
        vram_write(b->_offset, tmp, b->_allocLength);
        vram_barrier();
        free(tmp);
    }
    return b;
}
- (BOOL)isDepth24Stencil8PixelFormatSupported { return NO; }
- (id)newHeapWithDescriptor:(MTLHeapDescriptor *)desc {
    if (!desc || ![desc size] || !gPol.ready) return nil;
    PectinPolarisHeap *h = [[PectinPolarisHeap alloc] init];
    h->_device = [self retain];
    h->_size = ([desc size] + kAlign - 1) & ~(uint64_t)(kAlign - 1);
    h->_options = (NSUInteger)[desc storageMode] << MTLResourceStorageModeShift | (NSUInteger)[desc cpuCacheMode];
    h->_hazard = [desc respondsToSelector:@selector(hazardTrackingMode)] ? [desc hazardTrackingMode]
                                                                         : MTLHazardTrackingModeTracked;
    h->_type = [desc respondsToSelector:@selector(type)] ? [desc type] : MTLHeapTypeAutomatic;
    return h;
}
- (MTLSizeAndAlign)heapBufferSizeAndAlignWithLength:(NSUInteger)length options:(MTLResourceOptions)options {
    (void)options;
    return (MTLSizeAndAlign){((NSUInteger)length + kAlign - 1) & ~(NSUInteger)(kAlign - 1), kAlign};
}
- (MTLSizeAndAlign)heapTextureSizeAndAlignWithDescriptor:(MTLTextureDescriptor *)desc {
    const uint64_t texels = (uint64_t)[desc width] * [desc height] * [desc depth] * [desc arrayLength];
    return (MTLSizeAndAlign){(NSUInteger)((texels * 16 + kAlign - 1) & ~(uint64_t)(kAlign - 1)), kAlign};
}
/* Metal enumerates this device in every process that lists devices: a
 * selector it lacks is answered with zeros and named on stderr rather than
 * raising. */
POLARIS_FORWARDING("MTLDevice", "MTLDeviceSPI")
@end

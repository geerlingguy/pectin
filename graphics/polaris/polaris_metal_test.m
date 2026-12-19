/*
 * polaris-metal-test: loads PectinPolaris.bundle, creates its Metal device
 * on PectinPolarisAccelerator and checks buffers, command queues and blits
 * through the ordinary Metal API. Runs as any user once
 * `sudo pectin-amdgpu gfx-init` has started the GPU.
 *
 *   polaris-metal-test [path/to/PectinPolaris.bundle]
 *   polaris-metal-test --system    (the device Metal itself lists)
 *   polaris-metal-test --system --compositor   (the RX 580 compositor's kernels against a CPU reference)
 *   polaris-metal-test ~/PectinPolaris.bundle --v3d-probe   (the RX 580 reads V3D memory through the V3D page table)
 *   polaris-metal-test ~/PectinPolaris.bundle --replay[-v3d] DIR   (captured WindowServer draws; -v3d: in V3D memory)
 *   polaris-metal-test ~/PectinPolaris.bundle --air-replay DIR   (captured WindowServer AIR draws: air_capture.h)
 */
#import <Foundation/Foundation.h>
#import <IOKit/IOKitLib.h>
#import <Metal/Metal.h>
#include <mach/mach_time.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <dlfcn.h>
#include <execinfo.h>
#include <signal.h>
#include <sys/mman.h>
#include <unistd.h>

#include "mfws_polaris.h"
#include "../compositor/mfws_capture.h"
#include "air_capture.h"
#include "air_polaris.h"
#pragma clang diagnostic ignored "-Wmissing-field-initializers" /* the test tables below */

static int failures = 0;

static void check(BOOL ok, NSString *what) {
    printf("  %s: %s\n", what.UTF8String, ok ? "PASS" : "FAIL");
    failures += !ok;
}

static double now_s(void) {
    static mach_timebase_info_data_t tb;
    if (!tb.denom) mach_timebase_info(&tb);
    return (double)mach_absolute_time() * tb.numer / tb.denom * 1e-9;
}

static uint8_t pattern(uint64_t i) { return (uint8_t)(i * 7 + 3); }

/* --vram-scan: fills every 256 MiB private buffer the device gives with a
 * hash of each word's index and checks it on the GPU, once written by a
 * kernel and once uploaded from the CPU through a shared buffer (the staged
 * path a mmap'd model takes). Counts wrong words per 8 MiB chunk. */
static NSString *const kScanSource = @
    "#include <metal_stdlib>\n"
    "using namespace metal;\n"
    "struct ScanParams { uint seed; uint base; };\n"
    "static uint scan_hash(uint x) {\n"
    "    x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; x ^= x >> 16; return x;\n"
    "}\n"
    "kernel void scan_fill(device uint *buf [[buffer(0)]], constant ScanParams &p [[buffer(1)]],\n"
    "                      uint i [[thread_position_in_grid]]) {\n"
    "    buf[i] = scan_hash(p.base + i + p.seed * 0x9e3779b9u);\n"
    "}\n"
    "kernel void scan_check(device const uint *buf [[buffer(0)]], constant ScanParams &p [[buffer(1)]],\n"
    "                       device atomic_uint *bad [[buffer(2)]], uint i [[thread_position_in_grid]]) {\n"
    "    if (buf[i] != scan_hash(p.base + i + p.seed * 0x9e3779b9u))\n"
    "        atomic_fetch_add_explicit(&bad[i >> 21], 1u, memory_order_relaxed);\n"
    "}\n"
    /* aliasing pass: every word holds its own VRAM word address, so a wrong
     * word names the address whose write landed there */
    /* --vram-find: word i starts a match of the 4-word pattern */
    "struct FindParams { uint p0; uint p1; uint p2; uint p3; uint words; uint base; };\n"
    "kernel void find4(device const uint *buf [[buffer(0)]], constant FindParams &p [[buffer(1)]],\n"
    "                  device atomic_uint *hits [[buffer(2)]], device uint *where [[buffer(3)]],\n"
    "                  uint i [[thread_position_in_grid]]) {\n"
    "    if (i + 3 >= p.words || buf[i] != p.p0 || buf[i + 1] != p.p1 || buf[i + 2] != p.p2 || buf[i + 3] != p.p3) return;\n"
    "    uint n = atomic_fetch_add_explicit(hits, 1u, memory_order_relaxed);\n"
    "    if (n < 16) where[n] = p.base + i;\n"
    "}\n"
    "kernel void alias_fill(device uint *buf [[buffer(0)]], constant ScanParams &p [[buffer(1)]],\n"
    "                       uint i [[thread_position_in_grid]]) {\n"
    "    buf[i] = p.base + i;\n"
    "}\n"
    "kernel void alias_check(device const uint *buf [[buffer(0)]], constant ScanParams &p [[buffer(1)]],\n"
    "                        device atomic_uint *bad [[buffer(2)]], device uint *seen [[buffer(3)]],\n"
    "                        uint i [[thread_position_in_grid]]) {\n"
    "    uint v = buf[i];\n"
    "    if (v == p.base + i) return;\n"
    "    atomic_fetch_add_explicit(&bad[i >> 21], 1u, memory_order_relaxed);\n"
    "    uint n = atomic_fetch_add_explicit(&bad[32], 1u, memory_order_relaxed);\n"
    "    if (n < 8) { seen[2 * n] = p.base + i; seen[2 * n + 1] = v; }\n"
    "}\n";
static uint32_t scan_hash(uint32_t x) {
    x ^= x >> 16;
    x *= 0x7feb352du;
    x ^= x >> 15;
    x *= 0x846ca68bu;
    x ^= x >> 16;
    return x;
}

static BOOL run(id<MTLCommandQueue> q, void (^encode)(id<MTLBlitCommandEncoder>)) {
    id<MTLCommandBuffer> cb = [q commandBuffer];
    id<MTLBlitCommandEncoder> e = [cb blitCommandEncoder];
    encode(e);
    [e endEncoding];
    [cb commit];
    [cb waitUntilCompleted];
    if (cb.status != MTLCommandBufferStatusCompleted)
        printf("  command buffer status %ld, error %s\n", (long)cb.status, cb.error.description.UTF8String);
    return cb.status == MTLCommandBufferStatusCompleted;
}

static BOOL run_compute(id<MTLCommandQueue> q, void (^encode)(id<MTLComputeCommandEncoder>)) {
    id<MTLCommandBuffer> cb = [q commandBuffer];
    id<MTLComputeCommandEncoder> e = [cb computeCommandEncoder];
    encode(e);
    [e endEncoding];
    [cb commit];
    [cb waitUntilCompleted];
    if (cb.status != MTLCommandBufferStatusCompleted)
        printf("  command buffer status %ld, error %s\n", (long)cb.status, cb.error.description.UTF8String);
    return cb.status == MTLCommandBufferStatusCompleted;
}

static NSString *const kComputeSource = @
    "#include <metal_stdlib>\n"
    "using namespace metal;\n"
    "kernel void vadd(device const float *a [[buffer(0)]], device const float *b [[buffer(1)]],\n"
    "                 device float *c [[buffer(2)]], constant uint &n [[buffer(3)]],\n"
    "                 uint i [[thread_position_in_grid]]) {\n"
    "    if (i < n) c[i] = a[i] + b[i];\n"
    "}\n"
    "struct SaxpyParams { float alpha; uint n; };\n"
    "kernel void saxpy(device const float *x [[buffer(0)]], device float *y [[buffer(1)]],\n"
    "                  constant SaxpyParams &p [[buffer(2)]], uint i [[thread_position_in_grid]]) {\n"
    "    if (i < p.n) y[i] = p.alpha * x[i] + y[i];\n"
    "}\n"
    "kernel void grid2d(device uint *out [[buffer(0)]], constant uint &w [[buffer(1)]],\n"
    "                   uint2 p [[thread_position_in_grid]]) {\n"
    "    out[p.y * w + p.x] = p.x * 1000 + p.y;\n"
    "}\n"
    "kernel void group_sum(device const uint *in [[buffer(0)]], device uint *out [[buffer(1)]],\n"
    "                      uint i [[thread_position_in_grid]], uint l [[thread_position_in_threadgroup]],\n"
    "                      uint g [[threadgroup_position_in_grid]]) {\n"
    "    threadgroup uint tmp[256];\n"
    "    tmp[l] = in[i];\n"
    "    threadgroup_barrier(mem_flags::mem_threadgroup);\n"
    "    for (uint s = 128; s > 0; s >>= 1) {\n"
    "        if (l < s) tmp[l] += tmp[l + s];\n"
    "        threadgroup_barrier(mem_flags::mem_threadgroup);\n"
    "    }\n"
    "    if (l == 0) out[g] = tmp[0];\n"
    "}\n"
    "kernel void count_odd(device const float *v [[buffer(0)]], device atomic_uint *count [[buffer(1)]],\n"
    "                      constant uint &n [[buffer(2)]], uint i [[thread_position_in_grid]]) {\n"
    "    if (i < n && (uint(v[i]) & 1)) atomic_fetch_add_explicit(count, 1, memory_order_relaxed);\n"
    "}\n"
    "kernel void simd_ops(device const float *in [[buffer(0)]], device uint *out [[buffer(1)]],\n"
    "                     threadgroup float *shm [[threadgroup(0)]], uint i [[thread_position_in_grid]],\n"
    "                     ushort lane [[thread_index_in_simdgroup]], ushort sg [[simdgroup_index_in_threadgroup]],\n"
    "                     ushort w [[threads_per_simdgroup]], ushort nsg [[simdgroups_per_threadgroup]]) {\n"
    "    float v = in[i];\n"
    "    float s = simd_sum(v);\n"
    "    float mx = simd_max(v);\n"
    "    float dn = simd_shuffle_down(v, 1);\n"
    "    float x = simd_shuffle_xor(v, 16);\n"
    "    float bc = simd_broadcast(v, 5);\n"
    "    uint pf = simd_prefix_exclusive_sum(uint(lane));\n"
    "    simd_vote::vote_t bal = (simd_vote::vote_t)simd_ballot((i & 1) != 0);\n"
    "    if (lane == 0) shm[sg] = s;\n"
    "    threadgroup_barrier(mem_flags::mem_threadgroup);\n"
    "    float tot = 0;\n"
    "    for (ushort k = 0; k < nsg; ++k) tot += shm[k];\n"
    "    device uint *o = out + i * 10;\n"
    "    o[0] = as_type<uint>(s); o[1] = as_type<uint>(mx); o[2] = as_type<uint>(dn); o[3] = as_type<uint>(x);\n"
    "    o[4] = as_type<uint>(bc); o[5] = pf; o[6] = uint(bal); o[7] = as_type<uint>(tot); o[8] = w;\n"
    "    o[9] = uint(nsg) | uint(sg) << 8 | uint(lane) << 16;\n"
    "}\n"
    "kernel void simd_matrix(device const float *a [[buffer(0)]], device const half *bh [[buffer(1)]],\n"
    "                        device float *out [[buffer(2)]], threadgroup half *tb [[threadgroup(0)]],\n"
    "                        ushort l [[thread_index_in_threadgroup]], ushort sg [[simdgroup_index_in_threadgroup]],\n"
    "                        ushort lane [[thread_index_in_simdgroup]]) {\n"
    "    tb[l] = bh[l];\n"
    "    tb[l + 64] = bh[l + 64];\n"
    "    threadgroup_barrier(mem_flags::mem_threadgroup);\n"
    "    device const float *as = a + sg * 128;\n"
    "    simdgroup_float8x8 ma, mt, md, me, mc = make_filled_simdgroup_matrix<float, 8>(0.5f);\n"
    "    simdgroup_half8x8 mb;\n"
    "    simdgroup_load(ma, as, 16, ulong2(8, 0), false);\n"
    "    simdgroup_load(mt, as, 16, 0, true);\n"
    "    simdgroup_load(mb, tb + sg * 64, 8);\n"
    "    simdgroup_multiply_accumulate(mc, ma, mb, mc);\n"
    "    simdgroup_multiply(md, mt, mc);\n"
    "    simdgroup_multiply(me, mc, simdgroup_float8x8(2.0f));\n"
    "    device float *o = out + sg * 512;\n"
    "    simdgroup_store(mc, o, 8);\n"
    "    simdgroup_store(md, o + 64, 8);\n"
    "    simdgroup_store(md, o + 128, 16, 0, true);\n"
    "    simdgroup_store(me, o + 256, 8);\n"
    "    o[320 + lane * 2] = mc.thread_elements()[0];\n"
    "    o[321 + lane * 2] = mc.thread_elements()[1];\n"
    "}\n"
    "kernel void uses_texture(texture2d<float, access::write> t [[texture(0)]], uint2 p [[thread_position_in_grid]]) {\n"
    "    t.write(float4(1), p);\n"
    "}\n";

/* A crash prints its stack (image and offset; symbolize the bundle's frames
 * with atos -o build/polaris-metal/PectinPolaris.arm64 -l 0) rather than
 * dying silently over ssh. */
static void on_crash(int sig, siginfo_t *info, void *ctx) {
    (void)ctx;
    char line[160];
    int n = snprintf(line, sizeof line, "\n*** signal %d at address %p; stack:\n", sig, info->si_addr);
    write(2, line, (size_t)n);
    void *frames[48];
    const int count = backtrace(frames, 48);
    for (int i = 0; i < count; ++i) {
        Dl_info d;
        if (dladdr(frames[i], &d) && d.dli_fname) {
            const char *base = strrchr(d.dli_fname, '/');
            n = snprintf(line, sizeof line, "frame %2d %s 0x%lx %s\n", i, base ? base + 1 : d.dli_fname,
                         (unsigned long)((uintptr_t)frames[i] - (uintptr_t)d.dli_fbase), d.dli_sname ? d.dli_sname : "");
        } else {
            n = snprintf(line, sizeof line, "frame %2d %p\n", i, frames[i]);
        }
        write(2, line, (size_t)n);
    }
    _exit(128 + sig);
}


/* --hold SECONDS: the aliasing pass waits this long, GPU idle, between
 * filling and checking (VRAM that loses data over time shows up then). */
static int gScanHold;
/* --bursts: during the hold, a short GPU job every 250 ms (the memory clock
 * then switches up and down, as between llama.cpp's command buffers). */
static int gScanBursts;
/* --staged: the aliasing pass uploads every buffer from the CPU (the staged
 * path a mmap'd model takes: 8 MiB chunks with the GPU idle in between)
 * instead of filling it on the GPU, and checks only after all are written. */
static int gScanStaged;

static NSString *const kPerfSource = @
    "#include <metal_stdlib>\n"
    "using namespace metal;\n"
    "kernel void empty(device uint *out [[buffer(0)]], uint i [[thread_position_in_grid]]) {\n"
    "    if (i == 0xffffffffu) out[0] = 1;\n"
    "}\n"
    "kernel void read4(device const float4 *a [[buffer(0)]], device float *out [[buffer(1)]],\n"
    "                  constant uint &n [[buffer(2)]], uint i [[thread_position_in_grid]],\n"
    "                  uint total [[threads_per_grid]]) {\n"
    "    float4 s = 0;\n"
    "    for (uint j = i; j < n; j += total) s += a[j];\n"
    "    if (s.x == 12345.0f) out[i & 1023] = s.y + s.z + s.w;\n"
    "}\n"
    "kernel void read4u(device const float4 *a [[buffer(0)]], device float *out [[buffer(1)]],\n"
    "                   constant uint &n [[buffer(2)]], uint i [[thread_position_in_grid]],\n"
    "                   uint total [[threads_per_grid]]) {\n"
    "    float4 s = 0;\n"
    "    for (uint j = i; j < n; j += 4 * total) {\n"
    "        s += a[j];\n"
    "        if (j + total < n) s += a[j + total];\n"
    "        if (j + 2 * total < n) s += a[j + 2 * total];\n"
    "        if (j + 3 * total < n) s += a[j + 3 * total];\n"
    "    }\n"
    "    if (s.x == 12345.0f) out[i & 1023] = s.y + s.z + s.w;\n"
    "}\n"
    "kernel void copy4(device const float4 *a [[buffer(0)]], device float4 *b [[buffer(1)]],\n"
    "                  uint i [[thread_position_in_grid]]) {\n"
    "    b[i] = a[i];\n"
    "}\n";

/* --perf: dispatch overhead and VRAM bandwidth, for tuning the driver.
 * Each figure is the best of 3 command buffers. */
static int perf(id<MTLDevice> dev, id<MTLCommandQueue> q) {
    NSError *err = nil;
    id<MTLLibrary> lib = [dev newLibraryWithSource:kPerfSource options:nil error:&err];
    NSMutableDictionary<NSString *, id<MTLComputePipelineState>> *p = [NSMutableDictionary dictionary];
    for (NSString *n in @[ @"empty", @"read4", @"read4u", @"copy4" ]) {
        id<MTLFunction> f = [lib newFunctionWithName:n];
        id<MTLComputePipelineState> ps = f ? [dev newComputePipelineStateWithFunction:f error:&err] : nil;
        if (!ps) {
            printf("%s did not compile: %s\n", n.UTF8String, err.localizedDescription.UTF8String);
            return 1;
        }
        p[n] = ps;
    }
    const NSUInteger size = 256u << 20;
    id<MTLBuffer> a = [dev newBufferWithLength:size options:MTLResourceStorageModePrivate];
    id<MTLBuffer> b = [dev newBufferWithLength:size options:MTLResourceStorageModePrivate];
    id<MTLBuffer> out = [dev newBufferWithLength:4096 options:MTLResourceStorageModePrivate];
    if (!a || !b || !out) {
        printf("no VRAM for the test buffers\n");
        return 1;
    }
    double (^best)(void (^)(id<MTLComputeCommandEncoder>)) = ^double(void (^enc)(id<MTLComputeCommandEncoder>)) {
        double m = 1e9;
        for (int r = 0; r < 4; ++r) { /* the first run compiles the dispatch variant */
            const double t = now_s();
            if (!run_compute(q, enc)) return -1;
            const double dt = now_s() - t;
            if (r && dt < m) m = dt;
        }
        return m;
    };
    printf("\n===== Results =====\n");
    const double one = best(^(id<MTLComputeCommandEncoder> e) {
        [e setComputePipelineState:p[@"empty"]];
        [e setBuffer:out offset:0 atIndex:0];
        [e dispatchThreadgroups:MTLSizeMake(1, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
    });
    printf("PERF command buffer with 1 empty dispatch: %.1f us\n", one * 1e6);
    for (int k = 0; k < 2; ++k) {
        const NSUInteger n = k ? 2000 : 200;
        const double t = best(^(id<MTLComputeCommandEncoder> e) {
            [e setComputePipelineState:p[@"empty"]];
            [e setBuffer:out offset:0 atIndex:0];
            for (NSUInteger i = 0; i < n; ++i)
                [e dispatchThreadgroups:MTLSizeMake(1, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
        });
        printf("PERF %lu empty dispatches in one command buffer: %.2f ms, %.1f us each\n", (unsigned long)n, t * 1e3,
               (t - one) / (n - 1) * 1e6);
    }
    {
        const NSUInteger n = 200;
        const double t = best(^(id<MTLComputeCommandEncoder> e) {
            [e setComputePipelineState:p[@"empty"]];
            [e setBuffer:out offset:0 atIndex:0];
            for (NSUInteger i = 0; i < n; ++i)
                [e dispatchThreadgroups:MTLSizeMake(4096, 1, 1) threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
        });
        printf("PERF %lu empty dispatches of 4096x256 threads: %.1f us each\n", (unsigned long)n, (t - one) / n * 1e6);
    }
    const uint32_t n4 = (uint32_t)(size / 16);
    for (NSString *k in @[ @"read4", @"read4u" ])
        for (NSUInteger groups = 36 * 4; groups <= 36 * 64; groups *= 4) {
            const double t = best(^(id<MTLComputeCommandEncoder> e) {
                [e setComputePipelineState:p[k]];
                [e setBuffer:a offset:0 atIndex:0];
                [e setBuffer:out offset:0 atIndex:1];
                [e setBytes:&n4 length:4 atIndex:2];
                for (int i = 0; i < 4; ++i)
                    [e dispatchThreadgroups:MTLSizeMake(groups, 1, 1) threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
            });
            printf("PERF %-6s 4 x 256 MiB, %4lu groups of 256: %.1f GB/s\n", k.UTF8String, (unsigned long)groups,
                   4.0 * size / (t - one) / 1e9);
        }
    {
        const double t = best(^(id<MTLComputeCommandEncoder> e) {
            [e setComputePipelineState:p[@"copy4"]];
            [e setBuffer:a offset:0 atIndex:0];
            [e setBuffer:b offset:0 atIndex:1];
            for (int i = 0; i < 4; ++i)
                [e dispatchThreads:MTLSizeMake(n4, 1, 1) threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
        });
        printf("PERF copy4 4 x 256 MiB: %.1f GB/s (read + write)\n", 4.0 * 2 * size / (t - one) / 1e9);
    }
    return 0;
}

/* --vram-find HEX: looks for 16 bytes (32 hex digits, 4-byte aligned) in
 * every 256 MiB private buffer the device gives, without writing them: what
 * earlier processes left in VRAM stays there. */
static int vram_find(id<MTLDevice> dev, id<MTLCommandQueue> q, const char *hex) {
    uint8_t pat[16];
    if (strlen(hex) != 32) {
        printf("--vram-find wants 32 hex digits\n");
        return 1;
    }
    for (int i = 0; i < 16; ++i) {
        unsigned v = 0;
        sscanf(hex + 2 * i, "%2x", &v);
        pat[i] = (uint8_t)v;
    }
    NSError *err = nil;
    id<MTLLibrary> lib = [dev newLibraryWithSource:kScanSource options:nil error:&err];
    id<MTLFunction> f = [lib newFunctionWithName:@"find4"];
    id<MTLComputePipelineState> find = f ? [dev newComputePipelineStateWithFunction:f error:&err] : nil;
    if (!find) {
        printf("find kernel did not compile: %s\n", err.localizedDescription.UTF8String);
        return 1;
    }
    const NSUInteger size = 256u << 20;
    NSMutableArray<id<MTLBuffer>> *bufs = [NSMutableArray array];
    for (int i = 0; i < 16; ++i) {
        id<MTLBuffer> b = [dev newBufferWithLength:size options:MTLResourceStorageModePrivate];
        if (!b) break;
        [bufs addObject:b];
    }
    id<MTLBuffer> out = [dev newBufferWithLength:32 * 4 options:MTLResourceStorageModeShared];
    printf("\n===== Looking for %s in %lu buffers of 256 MiB =====\n", hex, (unsigned long)bufs.count);
    unsigned total = 0;
    for (id<MTLBuffer> b in bufs) {
        struct { uint32_t p[4], words, base; } params;
        memcpy(params.p, pat, 16);
        params.words = (uint32_t)(size / 4);
        params.base = (uint32_t)b.gpuAddress / 4;
        memset(out.contents, 0, 32 * 4);
        run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
            [e setComputePipelineState:find];
            [e setBuffer:b offset:0 atIndex:0];
            [e setBytes:&params length:sizeof params atIndex:1];
            [e setBuffer:out offset:0 atIndex:2];
            [e setBuffer:out offset:16 * 4 atIndex:3];
            [e dispatchThreads:MTLSizeMake(size / 4, 1, 1) threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
        });
        const uint32_t *c = out.contents;
        const uint32_t n = c[0] < 15 ? c[0] : 15; /* where[] starts at word 16, hits at word 0 */
        total += c[0];
        for (uint32_t j = 0; j < n; ++j) printf("  found at VRAM 0x%08x\n", c[16 + j] * 4);
    }
    printf("RESULT: %u match(es)\n", total);
    return 0;
}

static int vram_scan(id<MTLDevice> dev, id<MTLCommandQueue> q) {
    NSError *err = nil;
    id<MTLLibrary> lib = [dev newLibraryWithSource:kScanSource options:nil error:&err];
    id<MTLFunction> ff = [lib newFunctionWithName:@"scan_fill"], cf = [lib newFunctionWithName:@"scan_check"];
    id<MTLComputePipelineState> fill = ff ? [dev newComputePipelineStateWithFunction:ff error:&err] : nil;
    id<MTLComputePipelineState> check = cf ? [dev newComputePipelineStateWithFunction:cf error:&err] : nil;
    if (!fill || !check) {
        printf("scan kernels did not compile: %s\n", err.localizedDescription.UTF8String);
        return 1;
    }
    const NSUInteger size = 256u << 20;
    const uint32_t words = (uint32_t)(size / 4);
    NSMutableArray<id<MTLBuffer>> *bufs = [NSMutableArray array];
    for (int i = 0; i < 16; ++i) {
        id<MTLBuffer> b = [dev newBufferWithLength:size options:MTLResourceStorageModePrivate];
        if (!b) break;
        [bufs addObject:b];
    }
    /* the CPU pass needs room for a 256 MiB staged source buffer */
    if (bufs.count) [bufs removeLastObject];
    printf("\n===== VRAM scan: %lu private buffers of 256 MiB =====\n", (unsigned long)bufs.count);
    id<MTLBuffer> bad = [dev newBufferWithLength:32 * 4 options:MTLResourceStorageModeShared];
    uint32_t *host = malloc(size);
    unsigned long totalBad = 0;
    for (int pass = 0; pass < 2 && !gScanHold && !gScanStaged; ++pass) { /* --hold, --staged: only the aliasing pass */
        printf("%s:\n", pass ? "Uploaded from the CPU (staged)" : "Written by the GPU");
        for (NSUInteger k = 0; k < bufs.count; ++k) {
            id<MTLBuffer> b = bufs[k];
            struct { uint32_t seed, base; } params = {(uint32_t)(pass * 7 + 1), (uint32_t)(k * words)};
            const double t0 = now_s();
            BOOL ok;
            if (!pass) {
                ok = run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
                    [e setComputePipelineState:fill];
                    [e setBuffer:b offset:0 atIndex:0];
                    [e setBytes:&params length:sizeof params atIndex:1];
                    [e dispatchThreads:MTLSizeMake(words, 1, 1) threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
                });
            } else {
                for (uint32_t i = 0; i < words; ++i) host[i] = scan_hash(params.base + i + params.seed * 0x9e3779b9u);
                @autoreleasepool {
                    id<MTLBuffer> src = [dev newBufferWithBytesNoCopy:host length:size
                                                              options:MTLResourceStorageModeShared deallocator:nil];
                    ok = src && run(q, ^(id<MTLBlitCommandEncoder> e) {
                        [e copyFromBuffer:src sourceOffset:0 toBuffer:b destinationOffset:0 size:size];
                    });
                    src = nil;
                }
            }
            const double t1 = now_s();
            memset(bad.contents, 0, 32 * 4);
            ok = ok && run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
                [e setComputePipelineState:check];
                [e setBuffer:b offset:0 atIndex:0];
                [e setBytes:&params length:sizeof params atIndex:1];
                [e setBuffer:bad offset:0 atIndex:2];
                [e dispatchThreads:MTLSizeMake(words, 1, 1) threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
            });
            const uint32_t *c = bad.contents;
            unsigned long n = 0;
            for (int j = 0; j < 32; ++j) n += c[j];
            totalBad += n + !ok;
            printf("  buffer %2lu at GPU address 0x%llx: %s, %lu wrong words (%.0f ms)", (unsigned long)k,
                   (unsigned long long)b.gpuAddress, ok ? "ran" : "FAILED TO RUN", n, (t1 - t0) * 1e3);
            if (n) {
                printf(" in 8 MiB chunks:");
                for (int j = 0; j < 32; ++j)
                    if (c[j]) printf(" %d:%u", j, c[j]);
            }
            printf("\n");
        }
    }
    free(host);

    /* Aliasing: fill every buffer first, then check every buffer, so a write
     * that lands at another address shows up (the passes above check each
     * buffer right after filling it). */
    id<MTLFunction> af = [lib newFunctionWithName:@"alias_fill"], ac = [lib newFunctionWithName:@"alias_check"];
    id<MTLComputePipelineState> afill = af ? [dev newComputePipelineStateWithFunction:af error:&err] : nil;
    id<MTLComputePipelineState> acheck = ac ? [dev newComputePipelineStateWithFunction:ac error:&err] : nil;
    id<MTLBuffer> abad = [dev newBufferWithLength:64 * 4 options:MTLResourceStorageModeShared];
    if (!afill || !acheck) {
        printf("alias kernels did not compile: %s\n", err.localizedDescription.UTF8String);
        return 1;
    }
    printf("Aliasing (every buffer %s with its own word addresses, then every buffer checked):\n",
           gScanStaged ? "uploaded from the CPU" : "filled");
    uint32_t *ahost = gScanStaged ? malloc(size) : NULL;
    for (NSUInteger k = 0; k < bufs.count; ++k) {
        id<MTLBuffer> b = bufs[k];
        struct { uint32_t seed, base; } params = {0, (uint32_t)b.gpuAddress / 4};
        if (ahost) {
            for (uint32_t i = 0; i < words; ++i) ahost[i] = params.base + i;
            @autoreleasepool {
                id<MTLBuffer> src = [dev newBufferWithBytesNoCopy:ahost length:size
                                                          options:MTLResourceStorageModeShared deallocator:nil];
                totalBad += !(src && run(q, ^(id<MTLBlitCommandEncoder> e) {
                    [e copyFromBuffer:src sourceOffset:0 toBuffer:b destinationOffset:0 size:size];
                }));
                src = nil;
            }
            continue;
        }
        totalBad += !run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
            [e setComputePipelineState:afill];
            [e setBuffer:b offset:0 atIndex:0];
            [e setBytes:&params length:sizeof params atIndex:1];
            [e dispatchThreads:MTLSizeMake(words, 1, 1) threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
        });
    }
    if (gScanHold > 0 && gScanBursts) {
        printf("  (waiting %d s, with a short GPU job every 250 ms, before checking)\n", gScanHold);
        id<MTLBuffer> scratch = [dev newBufferWithLength:4u << 20 options:MTLResourceStorageModeShared];
        const uint32_t sw = (4u << 20) / 4;
        struct { uint32_t seed, base; } sp = {0, 0};
        for (int t = 0; t < gScanHold * 4 && scratch; ++t) {
            run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
                [e setComputePipelineState:afill];
                [e setBuffer:scratch offset:0 atIndex:0];
                [e setBytes:&sp length:sizeof sp atIndex:1];
                [e dispatchThreads:MTLSizeMake(sw, 1, 1) threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
            });
            usleep(250000);
        }
    } else if (gScanHold > 0) {
        printf("  (waiting %d s with the GPU idle before checking)\n", gScanHold);
        sleep((unsigned)gScanHold);
    }
    for (NSUInteger k = 0; k < bufs.count; ++k) {
        id<MTLBuffer> b = bufs[k];
        struct { uint32_t seed, base; } params = {0, (uint32_t)b.gpuAddress / 4};
        memset(abad.contents, 0, 64 * 4);
        const BOOL ok = run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
            [e setComputePipelineState:acheck];
            [e setBuffer:b offset:0 atIndex:0];
            [e setBytes:&params length:sizeof params atIndex:1];
            [e setBuffer:abad offset:0 atIndex:2];
            [e setBuffer:abad offset:40 * 4 atIndex:3];
            [e dispatchThreads:MTLSizeMake(words, 1, 1) threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
        });
        const uint32_t *c = abad.contents;
        totalBad += c[32] + !ok;
        printf("  buffer %2lu at VRAM 0x%08x: %s, %u wrong words", (unsigned long)k, (uint32_t)b.gpuAddress,
               ok ? "ran" : "FAILED TO RUN", c[32]);
        if (c[32]) {
            printf(" in 8 MiB chunks:");
            for (int j = 0; j < 32; ++j)
                if (c[j]) printf(" %d:%u", j, c[j]);
            for (uint32_t j = 0; j < c[32] && j < 4; ++j)
                printf("\n    VRAM 0x%08x holds 0x%08x (the word address of 0x%08x)", c[40 + 2 * j] * 4, c[41 + 2 * j],
                       c[41 + 2 * j] * 4);
        }
        printf("\n");
    }
    if (totalBad)
        printf("\nRESULT: VRAM scan found %lu problem(s)\n", totalBad);
    else
        printf("\nRESULT: VRAM scan clean\n");
    return totalBad ? 1 : 0;
}


/* --compositor: mfws draws as RX 580 compute kernels (mfws_polaris.h), offscreen, against a CPU model of
 * the same draw: coverage with the same tie rule, varyings interpolated, the shader, the blend, the target's
 * precision after every triangle. Vertex coordinates sit on a half-pixel grid, so coverage ties are exact on
 * both sides. */
typedef struct { float x, y, u0, v0, u1, v1, r, g, b, a; } CVtx;
typedef struct {
    const char *name;
    unsigned op, in0, fmt0, lin0, blend;
    int dst, w, h, clip[4], wmask, st[6];
    int ntri;
    CVtx v[24];
    int tw, th; /* texture 0 size (0: none) */
} CCase;

static float cedge(const CVtx *a, const CVtx *c, float px, float py) {
    const int swap = c->y < a->y || (c->y == a->y && c->x < a->x);
    const CVtx *lo = swap ? c : a, *hi = swap ? a : c;
    const float e = (hi->x - lo->x) * (py - lo->y) - (hi->y - lo->y) * (px - lo->x);
    return swap ? -e : e;
}
static int cinside(float e, const CVtx *a, const CVtx *c, float sgn) {
    const float dx = (c->x - a->x) * sgn, dy = (c->y - a->y) * sgn, es = e * sgn;
    const int owns = dy > 0 || (dy == 0 && dx < 0);
    return es > 0 || (es == 0 && owns);
}
static double csat(double v) { return v < 0 ? 0 : v > 1 ? 1 : v; }
static double cq8(double v) { return floor(csat(v) * 255 + 0.5) / 255; }
static double chalf(double v) { return (double)(__fp16)(float)v; }

static void cfetch(const CCase *c, const uint8_t *tex, int pitch, int x, int y, double out[4]) {
    x = x < 0 ? 0 : x >= c->tw ? c->tw - 1 : x;
    y = y < 0 ? 0 : y >= c->th ? c->th - 1 : y;
    const uint8_t *px = tex + (size_t)y * pitch;
    if (c->fmt0 == MFWS_FMT_RGBA16F_RAW) {
        const __fp16 *h = (const __fp16 *)(px + x * 8);
        for (int i = 0; i < 4; i++) out[i] = h[i];
    } else { /* BGRA8 */
        const uint8_t *b = px + x * 4;
        out[0] = b[2] / 255.0; out[1] = b[1] / 255.0; out[2] = b[0] / 255.0; out[3] = b[3] / 255.0;
    }
}
static void csample(const CCase *c, const uint8_t *tex, int pitch, double u, double v, double out[4]) {
    double s = u * c->tw, t = v * c->th;
    if (!c->lin0) {
        cfetch(c, tex, pitch, (int)floor(s), (int)floor(t), out);
        return;
    }
    s -= 0.5; t -= 0.5;
    const int x0 = (int)floor(s), y0 = (int)floor(t);
    const double fx = s - x0, fy = t - y0;
    double c00[4], c10[4], c01[4], c11[4];
    cfetch(c, tex, pitch, x0, y0, c00); cfetch(c, tex, pitch, x0 + 1, y0, c10);
    cfetch(c, tex, pitch, x0, y0 + 1, c01); cfetch(c, tex, pitch, x0 + 1, y0 + 1, c11);
    for (int i = 0; i < 4; i++) {
        const double top = c00[i] + (c10[i] - c00[i]) * fx, bot = c01[i] + (c11[i] - c01[i]) * fx;
        out[i] = top + (bot - top) * fy;
    }
}
static double cfactor(int f, double sc, double dc, double sa, double da) {
    switch (f) {
    case 0: return 0; case 1: return 1; case 2: return sc; case 3: return 1 - sc; case 4: return sa;
    case 5: return 1 - sa; case 6: return dc; case 7: return 1 - dc; case 8: return da; case 9: return 1 - da;
    case 10: return fmin(sa, 1 - da); default: return 1;
    }
}

/* the CPU model: one pixel through every triangle in order */
static void cpixel(const CCase *c, const uint8_t *tex, int tpitch, int x, int y, double cur[4]) {
    const int f16 = c->dst == MFWS_FMT_RGBA16F;
    if (x < c->clip[0] || y < c->clip[1] || x >= c->clip[2] || y >= c->clip[3]) return;
    const float px = x + 0.5f, py = y + 0.5f;
    for (int t = 0; t < c->ntri; t++) {
        const CVtx *v = &c->v[3 * t];
        const float area = cedge(&v[0], &v[1], v[2].x, v[2].y);
        if (area == 0) continue;
        const float sgn = area < 0 ? -1.0f : 1.0f;
        const float e0 = cedge(&v[1], &v[2], px, py), e1 = cedge(&v[2], &v[0], px, py), e2 = cedge(&v[0], &v[1], px, py);
        if (!cinside(e0, &v[1], &v[2], sgn) || !cinside(e1, &v[2], &v[0], sgn) || !cinside(e2, &v[0], &v[1], sgn))
            continue;
        const double w0 = (double)e0 / area, w1 = (double)e1 / area, w2 = (double)e2 / area;
        const double col[4] = {w0 * v[0].r + w1 * v[1].r + w2 * v[2].r, w0 * v[0].g + w1 * v[1].g + w2 * v[2].g,
                               w0 * v[0].b + w1 * v[1].b + w2 * v[2].b, w0 * v[0].a + w1 * v[1].a + w2 * v[2].a};
        const double u = w0 * v[0].u0 + w1 * v[1].u0 + w2 * v[2].u0, vv = w0 * v[0].v0 + w1 * v[1].v0 + w2 * v[2].v0;
        double out[4];
        if (c->op == MFWS_OP_IMG) {
            double tc[4];
            csample(c, tex, tpitch, u, vv, tc);
            for (int i = 0; i < 4; i++) out[i] = tc[i] * col[i];
        } else {
            for (int i = 0; i < 4; i++) out[i] = col[i];
        }
        double d[4], res[4];
        for (int i = 0; i < 4; i++) d[i] = f16 ? csat(cur[i]) : cur[i];
        if (c->blend == MFWS_BLEND_NONE) {
            for (int i = 0; i < 4; i++) res[i] = f16 ? csat(out[i]) : out[i];
        } else if (c->blend == MFWS_BLEND_SOVER) {
            const double sa = csat(out[3]);
            for (int i = 0; i < 4; i++) res[i] = csat(csat(out[i]) + d[i] * (1 - sa));
        } else { /* STATE */
            double s4[4];
            for (int i = 0; i < 4; i++) s4[i] = csat(out[i]);
            for (int i = 0; i < 4; i++) {
                const double fs = cfactor(i == 3 ? c->st[3] : c->st[0], s4[i], d[i], s4[3], d[3]);
                const double fd = cfactor(i == 3 ? c->st[4] : c->st[1], s4[i], d[i], s4[3], d[3]);
                const int op = i == 3 ? c->st[5] : c->st[2];
                const double a = s4[i] * fs, b = d[i] * fd;
                res[i] = csat(op == 1 ? a - b : op == 2 ? b - a : op == 3 ? fmin(a, b) : op == 4 ? fmax(a, b) : a + b);
            }
        }
        for (int i = 0; i < 4; i++) {
            const int on = !c->wmask || (c->wmask & (8 >> i));
            const double r = on ? res[i] : cur[i];
            cur[i] = f16 ? chalf(r) : cq8(r);
        }
    }
}

static void quad(CCase *c, float x0, float y0, float x1, float y1, const float col[4][4]) {
    /* corners 0 (x0 y0), 1 (x1 y0), 2 (x0 y1), 3 (x1 y1); uv 0..1 */
    const float xs[4] = {x0, x1, x0, x1}, ys[4] = {y0, y0, y1, y1}, us[4] = {0, 1, 0, 1}, vs[4] = {0, 0, 1, 1};
    static const int idx[6] = {0, 1, 2, 2, 1, 3};
    for (int k = 0; k < 6; k++) {
        const int i = idx[k];
        c->v[3 * c->ntri + k] = (CVtx){xs[i], ys[i], us[i], vs[i], us[i], vs[i], col[i][0], col[i][1], col[i][2], col[i][3]};
    }
    c->ntri += 2;
}

static int compositor_test(id<MTLDevice> dev, id<MTLCommandQueue> q) {
    SEL sel = @selector(newPectinCompositorPipelineWithKey:format:error:);
    if (![dev respondsToSelector:sel]) {
        fprintf(stderr, "this PectinPolaris has no compositor kernels\n");
        return 1;
    }
    enum { NCASE = 7 };
    static CCase cs[NCASE];
    memset(cs, 0, sizeof cs);
    const float grad[4][4] = {{1, 0, 0, 1}, {0, 1, 0, 1}, {0, 0, 1, 1}, {1, 1, 1, 1}};
    const float half[4][4] = {{0.5f, 0, 0, 0.5f}, {0, 0.5f, 0, 0.5f}, {0, 0, 0.5f, 0.5f}, {0.25f, 0.25f, 0.25f, 0.5f}};
    const float tint[4][4] = {{0.8f, 0.8f, 0.8f, 0.8f}, {0.8f, 0.8f, 0.8f, 0.8f}, {0.8f, 0.8f, 0.8f, 0.8f}, {0.8f, 0.8f, 0.8f, 0.8f}};
    const float white[4][4] = {{1, 1, 1, 1}, {1, 1, 1, 1}, {1, 1, 1, 1}, {1, 1, 1, 1}};
    CCase *c = &cs[0];
    *c = (CCase){"fill, gradient quad, RGBA16F", MFWS_OP_COLOR, MFWS_IN_WHT, 0, 0, MFWS_BLEND_NONE, MFWS_FMT_RGBA16F, 48, 40, {0, 0, 48, 40}};
    quad(c, 4, 3, 44, 35, grad);
    c = &cs[1];
    *c = (CCase){"fill, source-over, clipped", MFWS_OP_COLOR, MFWS_IN_WHT, 0, 0, MFWS_BLEND_SOVER, MFWS_FMT_RGBA16F, 48, 40, {10, 8, 30, 25}};
    quad(c, 4.5f, 3.5f, 44, 35, half);
    c = &cs[2];
    *c = (CCase){"two overlapping quads, one draw, source-over", MFWS_OP_COLOR, MFWS_IN_WHT, 0, 0, MFWS_BLEND_SOVER, MFWS_FMT_RGBA16F, 48, 40, {0, 0, 48, 40}};
    quad(c, 2, 2, 30, 30, half);
    quad(c, 14, 10, 46, 38, half);
    c = &cs[3];
    *c = (CCase){"triangle fan, shared diagonal edges, source-over", MFWS_OP_COLOR, MFWS_IN_WHT, 0, 0, MFWS_BLEND_SOVER, MFWS_FMT_RGBA16F, 48, 40, {0, 0, 48, 40}};
    {
        const float rim[7][2] = {{40, 4}, {44, 20}, {40, 36}, {8, 36}, {4, 20}, {8, 4}, {40, 4}};
        for (int i = 0; i < 6; i++) {
            const int rev = i == 2; /* one triangle wound the other way */
            const float *p = rim[rev ? i + 1 : i], *n = rim[rev ? i : i + 1];
            c->v[3 * i + 0] = (CVtx){24, 20, 0, 0, 0, 0, 0.5f, 0.25f, 0, 0.5f};
            c->v[3 * i + 1] = (CVtx){p[0], p[1], 0, 0, 0, 0, 0, 0.5f, 0.25f, 0.5f};
            c->v[3 * i + 2] = (CVtx){n[0], n[1], 0, 0, 0, 0, 0.25f, 0, 0.5f, 0.5f};
        }
        c->ntri = 6;
    }
    c = &cs[4];
    *c = (CCase){"image, RGBA16F texture, nearest", MFWS_OP_IMG, MFWS_IN_TEX, MFWS_FMT_RGBA16F_RAW, 0, MFWS_BLEND_NONE, MFWS_FMT_RGBA16F, 48, 40, {0, 0, 48, 40}};
    c->tw = 16; c->th = 16;
    quad(c, 3, 5, 45, 37, tint);
    c = &cs[5];
    *c = (CCase){"image, BGRA8 texture, bilinear, source-over into BGRA8", MFWS_OP_IMG, MFWS_IN_TEX, MFWS_FMT_BGRA8, 1, MFWS_BLEND_SOVER, MFWS_FMT_BGRA8, 48, 40, {0, 0, 48, 40}};
    c->tw = 16; c->th = 12;
    quad(c, 3.5f, 2, 41, 39.5f, white);
    c = &cs[6];
    *c = (CCase){"fill, Metal blend state, BGRA8, write mask RGB", MFWS_OP_COLOR, MFWS_IN_WHT, 0, 0, MFWS_BLEND_STATE, MFWS_FMT_BGRA8, 48, 40, {0, 0, 48, 40}, 8 | 4 | 2, {1, 5, 0, 1, 5, 0}};
    quad(c, 6, 6, 40, 30, half);

    printf("\n===== Compositor kernels (RX 580) =====\n");
    for (int n = 0; n < NCASE; n++) {
        c = &cs[n];
        const int f16 = c->dst == MFWS_FMT_RGBA16F, bpp = f16 ? 8 : 4;
        const int pitch = c->w * bpp + 64;
        const uint64_t key = mfwsp_key(c->op, c->in0, MFWS_IN_WHT, c->fmt0, c->lin0, 0, 0, c->blend, MFWS_TF_NONE, c->dst);
        NSError *err = nil;
        const double t0 = now_s();
        id<MTLComputePipelineState> pso = ((id (*)(id, SEL, uint64_t, int, NSError **))objc_msgSend)(dev, sel, key, c->dst, &err);
        const double compileMs = (now_s() - t0) * 1e3;
        if (!pso) {
            check(NO, [NSString stringWithFormat:@"%s: compile (%s)", c->name, err.localizedDescription.UTF8String]);
            continue;
        }
        /* draw record */
        const size_t recBytes = sizeof(struct mfwsp_header) + (size_t)c->ntri * 3 * sizeof(CVtx);
        id<MTLBuffer> rec = [dev newBufferWithLength:recBytes options:MTLResourceStorageModeShared];
        struct mfwsp_header *hd = rec.contents;
        float bx0 = 1e9f, by0 = 1e9f, bx1 = -1e9f, by1 = -1e9f;
        for (int i = 0; i < 3 * c->ntri; i++) {
            bx0 = fminf(bx0, c->v[i].x); by0 = fminf(by0, c->v[i].y);
            bx1 = fmaxf(bx1, c->v[i].x); by1 = fmaxf(by1, c->v[i].y);
        }
        int ox = (int)floorf(bx0), oy = (int)floorf(by0), ex = (int)ceilf(bx1), ey = (int)ceilf(by1);
        ox = ox < c->clip[0] ? c->clip[0] : ox; oy = oy < c->clip[1] ? c->clip[1] : oy;
        ex = ex > c->clip[2] ? c->clip[2] : ex; ey = ey > c->clip[3] ? c->clip[3] : ey;
        *hd = (struct mfwsp_header){ox, oy, {c->clip[0], c->clip[1], c->clip[2], c->clip[3]}, c->ntri, pitch, c->wmask};
        memcpy(hd + 1, c->v, (size_t)c->ntri * 3 * sizeof(CVtx));
        /* parameters: tex[0] (sx sy fw fh w h pitch), blend[0..6] */
        id<MTLBuffer> par = [dev newBufferWithLength:1024 options:MTLResourceStorageModeShared];
        memset(par.contents, 0, 1024);
        const int tpitch = c->tw * (c->fmt0 == MFWS_FMT_RGBA16F_RAW ? 8 : 4) + 32;
        if (c->tw) {
            float *pf = par.contents;
            int32_t *pi = par.contents;
            pf[0] = (float)c->tw; pf[1] = (float)c->th; pf[2] = (float)c->tw; pf[3] = (float)c->th;
            pi[4] = c->tw; pi[5] = c->th; pi[6] = tpitch;
        }
        int32_t *bl = (int32_t *)((uint8_t *)par.contents + 64);
        for (int k = 0; k < 6; k++) bl[k] = c->st[k];
        bl[6] = c->wmask ? c->wmask : 15;
        id<MTLBuffer> tex = [dev newBufferWithLength:(NSUInteger)(c->tw ? tpitch * c->th : 256) options:MTLResourceStorageModeShared];
        uint8_t *tp = tex.contents;
        for (int y = 0; y < c->th; y++)
            for (int x = 0; x < c->tw; x++) {
                if (c->fmt0 == MFWS_FMT_RGBA16F_RAW) {
                    __fp16 *h = (__fp16 *)(tp + y * tpitch + x * 8);
                    const float a = (float)((x * 3 + y * 5) % 11) / 10.0f;
                    h[0] = (__fp16)(a * (float)x / 15.0f); h[1] = (__fp16)(a * (float)y / 15.0f); h[2] = (__fp16)(a * 0.5f); h[3] = (__fp16)a;
                } else {
                    uint8_t *b = tp + y * tpitch + x * 4;
                    const uint8_t a = (uint8_t)((x * 37 + y * 91) & 0xff);
                    b[3] = a; b[2] = (uint8_t)(a * x / 15); b[1] = (uint8_t)(a * y / 11); b[0] = (uint8_t)(a / 3);
                }
            }
        id<MTLBuffer> dst = [dev newBufferWithLength:(NSUInteger)(pitch * c->h) options:MTLResourceStorageModeShared];
        uint8_t *dp = dst.contents;
        uint8_t *before = malloc((size_t)pitch * c->h);
        for (int y = 0; y < c->h; y++)
            for (int x = 0; x < c->w; x++) {
                if (f16) {
                    __fp16 *h = (__fp16 *)(dp + y * pitch + x * 8);
                    for (int i = 0; i < 4; i++) h[i] = (__fp16)((float)(((x + 1) * (i + 3) + y * 7) % 17) / 16.0f);
                } else {
                    for (int i = 0; i < 4; i++) dp[y * pitch + x * 4 + i] = (uint8_t)((x * 29 + y * 53 + i * 71) & 0xff);
                }
            }
        memcpy(before, dp, (size_t)pitch * c->h);
        const NSUInteger gx = (NSUInteger)(ex - ox + MFWSP_TILE - 1) / MFWSP_TILE, gy = (NSUInteger)(ey - oy + MFWSP_TILE - 1) / MFWSP_TILE;
        const double t1 = now_s();
        const BOOL ran = ex > ox && ey > oy && run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
            [e setComputePipelineState:pso];
            [e setBuffer:rec offset:0 atIndex:MFWSP_SLOT_DRAW];
            [e setBuffer:par offset:0 atIndex:MFWSP_SLOT_PARAMS];
            [e setBuffer:tex offset:0 atIndex:MFWSP_SLOT_TEX0];
            [e setBuffer:tex offset:0 atIndex:MFWSP_SLOT_TEX1];
            [e setBuffer:dst offset:0 atIndex:MFWSP_SLOT_DST];
            [e dispatchThreadgroups:MTLSizeMake(gx, gy, 1) threadsPerThreadgroup:MTLSizeMake(MFWSP_LOCAL, 1, 1)];
        });
        const double runMs = (now_s() - t1) * 1e3;
        /* compare */
        int bad = 0, changed = 0, shown = 0;
        double worst = 0;
        for (int y = 0; y < c->h; y++)
            for (int x = 0; x < c->w; x++) {
                double cur[4], got[4];
                for (int i = 0; i < 4; i++) {
                    if (f16) {
                        cur[i] = ((__fp16 *)(before + y * pitch + x * 8))[i];
                        got[i] = ((__fp16 *)(dp + y * pitch + x * 8))[i];
                    } else {
                        static const int rgba[4] = {2, 1, 0, 3}; /* BGRA in memory */
                        cur[i] = before[y * pitch + x * 4 + rgba[i]] / 255.0;
                        got[i] = dp[y * pitch + x * 4 + rgba[i]] / 255.0;
                    }
                }
                double want[4] = {cur[0], cur[1], cur[2], cur[3]};
                cpixel(c, tp, tpitch, x, y, want);
                const double tol = f16 ? 3e-3 : 1.01 / 255.0;
                int off = 0;
                for (int i = 0; i < 4; i++) {
                    const double d = fabs(got[i] - want[i]);
                    worst = d > worst ? d : worst;
                    off |= d > tol;
                    changed |= want[i] != cur[i];
                }
                if (off) {
                    if (shown++ < 4)
                        printf("    (%d, %d): got %.4f %.4f %.4f %.4f, want %.4f %.4f %.4f %.4f\n", x, y, got[0], got[1],
                               got[2], got[3], want[0], want[1], want[2], want[3]);
                    bad++;
                }
            }
        free(before);
        check(ran && !bad && changed,
              [NSString stringWithFormat:@"%s (%d triangles, %lux%lu tiles; %d of %d pixels off, worst %.4f; compile %.1f ms, run %.2f ms)",
                                         c->name, c->ntri, (unsigned long)gx, (unsigned long)gy, bad, c->w * c->h, worst,
                                         compileMs, runMs]);
    }
    printf("\nRESULT: %s\n", failures ? "compositor kernels FAILED" : "compositor kernels match the CPU model");
    return failures ? 1 : 0;
}

/* --replay DIR: draws mfws captured in WindowServer (mfws_capture.h, /private/tmp/mfws_cap) run again on the RX 580
 * compositor kernels, compared with what V3D drew. The destination is the captured rectangle, coordinates moved to
 * its origin; V3D's fixed-function blend (key bit 25) becomes the same blend in the shader. */
typedef struct {
    uint64_t key;
    int dst;
    __unsafe_unretained id<MTLComputePipelineState> pso; /* kept alive by replay's 'keep' */
    char err[160];
    unsigned draws, badDraws;
    uint64_t px, badPx, chgPx, chgOk; /* chg: pixels the V3D's draw changed (the RX must too) */
    double worst, gpuMs;
} RKind;

static double replay_chan(int fmt, const uint8_t *p, int i) {
    if (fmt == MFWS_FMT_RGBA16F) return ((const __fp16 *)p)[i];
    if (fmt == MFWS_FMT_XR10) {
        const uint32_t w = *(const uint32_t *)p;
        return i == 3 ? 0 : ((w >> (20 - 10 * i)) & 0x3ff) / 1023.0;
    }
    static const int bgra[4] = {2, 1, 0, 3};
    return p[fmt == MFWS_FMT_BGRA8 ? bgra[i] : i] / 255.0;
}

/* --v3d-probe: the RX 580 reads memory the V3D (PectinMetal, the system default device in this process) owns,
 * by V3D virtual address, walking the V3D's page table in Pi RAM over PCIe: the first step to compositing
 * WindowServer's surfaces on the RX 580 without copying them. Checks the bytes, then times bigger reads. */
static int v3d_probe(id<MTLDevice> dev, id<MTLCommandQueue> q) {
    SEL sel = @selector(newPectinCompositorPipelineWithKey:format:error:);
    if (![dev respondsToSelector:sel]) {
        fprintf(stderr, "this PectinPolaris has no compositor kernels\n");
        return 1;
    }
    NSError *err = nil;
    id<MTLComputePipelineState> pso =
        ((id (*)(id, SEL, uint64_t, int, NSError **))objc_msgSend)(dev, sel, MFWSP_KEY_V3D_PROBE, 0, &err);
    id<MTLDevice> v3d = MTLCreateSystemDefaultDevice();
    if (!pso || !v3d || v3d == dev) {
        fprintf(stderr, "no %s\n", !pso ? "probe kernel" : "V3D device");
        return 1;
    }
    printf("V3D device: %s (%s)\n", v3d.name.UTF8String, object_getClassName(v3d));
    const size_t sizes[] = {64 << 10, 1 << 20, 16 << 20};
    int fails = 0;
    for (unsigned si = 0; si < sizeof sizes / sizeof sizes[0]; si++) @autoreleasepool {
        const size_t n = sizes[si];
        id<MTLBuffer> src = [v3d newBufferWithLength:n options:MTLResourceStorageModeShared];
        uint32_t *w = src.contents;
        const uint64_t va = [(id)src gpuAddress];
        if (!src || !w || !va || va >= (1ull << 32) || (va & 15)) {
            printf("V3D buffer of %zu bytes: no usable V3D address (0x%llx)\n", n, (unsigned long long)va);
            fails++;
            continue;
        }
        for (size_t i = 0; i < n / 4; i++) w[i] = (uint32_t)(i * 2654435761u) ^ (uint32_t)(si << 28) ^ 0x5a5a1234u;
        for (size_t o = 0; o < n; o += 64) /* the GPU reads RAM, not the CPU's cache */
            __asm__ volatile("dc civac, %0" ::"r"((const uint8_t *)w + o) : "memory");
        __asm__ volatile("dsb sy" ::: "memory");
        const uint32_t chunks = (uint32_t)(n / 16);
        id<MTLBuffer> prm = [dev newBufferWithLength:256 options:MTLResourceStorageModeShared];
        id<MTLBuffer> out = [dev newBufferWithLength:n options:MTLResourceStorageModeShared];
        if (!prm || !out) { printf("RX buffers: out of memory\n"); fails++; continue; }
        uint64_t *p64 = prm.contents;
        p64[0] = (1ull << 36) | MFWSP_V3D_PT_PHYS;
        p64[1] = 1ull << 36;
        uint32_t *p32 = (uint32_t *)(p64 + 2);
        p32[0] = (uint32_t)va;
        p32[1] = chunks;
        memset(out.contents, 0, n);
        double best = 1e9;
        BOOL ok = YES;
        for (int rep = 0; rep < 3 && ok; rep++) {
            const double t0 = now_s();
            ok = run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
                [e setComputePipelineState:pso];
                [e setBuffer:prm offset:0 atIndex:MFWSP_SLOT_DRAW];
                [e setBuffer:out offset:0 atIndex:MFWSP_SLOT_DST];
                [e dispatchThreadgroups:MTLSizeMake((chunks + MFWSP_LOCAL - 1) / MFWSP_LOCAL, 1, 1)
                  threadsPerThreadgroup:MTLSizeMake(MFWSP_LOCAL, 1, 1)];
            });
            best = fmin(best, now_s() - t0);
        }
        const uint32_t *got = out.contents;
        size_t bad = 0, unmapped = 0;
        for (size_t i = 0; i < n / 4; i++)
            if (got[i] != w[i]) {
                bad++;
                unmapped += (got[i] & 0xffff0000u) == 0xdead0000u;
                if (bad <= 4)
                    printf("    word %zu (V3D 0x%08llx): RX 0x%08x, CPU 0x%08x\n", i, (unsigned long long)(va + i * 4),
                           got[i], w[i]);
            }
        fails += !ok || bad;
        printf("  %6zu KiB at V3D 0x%08llx: %s, %zu of %zu words differ (%zu unmapped), best %.2f ms = %.0f MB/s\n",
               n >> 10, (unsigned long long)va, ok ? "ran" : "FAILED to run", bad, n / 4, unmapped, best * 1e3,
               n / best / 1e6);
    }
    printf("\nRESULT: %s\n", fails ? "the RX 580 did NOT read V3D memory correctly"
                                   : "the RX 580 reads V3D memory through the V3D page table");
    return fails ? 1 : 0;
}

static void cache_clean(const void *p, size_t n) { /* EL0 dc civac: the CPU's cache to and from RAM */
    for (uintptr_t a = (uintptr_t)p & ~(uintptr_t)63; a < (uintptr_t)p + n; a += 64)
        __asm__ volatile("dc civac, %0" ::"r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

/* --replay-v3d: textures and destination live in V3D (PectinMetal) buffers in Pi RAM, the way WindowServer's
 * surfaces do, and the RX 580 reads and writes them in place (MFWSP_FMT_V3D). */
static id<MTLBuffer> v3d_buffer(id<MTLDevice> v3d, const void *bytes, size_t n) {
    id<MTLBuffer> b = bytes ? [v3d newBufferWithBytes:bytes length:n options:MTLResourceStorageModeShared]
                            : [v3d newBufferWithLength:n options:MTLResourceStorageModeShared];
    if (!b || !b.contents || ![(id)b gpuAddress] || [(id)b gpuAddress] >= (1ull << 32)) return nil;
    cache_clean(b.contents, n);
    return b;
}

static int replay(id<MTLDevice> dev, id<MTLCommandQueue> q, const char *dir, bool inV3D) {
    SEL sel = @selector(newPectinCompositorPipelineWithKey:format:error:);
    if (![dev respondsToSelector:sel]) {
        fprintf(stderr, "this PectinPolaris has no compositor kernels\n");
        return 1;
    }
    id<MTLDevice> v3d = inV3D ? MTLCreateSystemDefaultDevice() : nil;
    if (inV3D && (!v3d || v3d == dev)) {
        fprintf(stderr, "no V3D device\n");
        return 1;
    }
    NSArray<NSString *> *names = [[[NSFileManager defaultManager] contentsOfDirectoryAtPath:@(dir) error:nil]
        sortedArrayUsingSelector:@selector(compare:)];
    enum { kMaxKinds = 256 };
    static RKind kinds[kMaxKinds];
    NSMutableArray *keep = [NSMutableArray array];
    int nk = 0;
    unsigned files = 0, ran = 0, skipped = 0, failedDraws = 0;
    uint64_t allPx = 0, allBad = 0;
    for (NSString *name in names) @autoreleasepool { /* each draw's file and buffers (up to ~50 MB) freed per draw */
        if (![name hasPrefix:@"draw-"] || ![name hasSuffix:@".bin"]) continue;
        NSData *file = [NSData dataWithContentsOfFile:[@(dir) stringByAppendingPathComponent:name]];
        const uint8_t *b = file.bytes;
        struct mfws_cap_head h;
        if (file.length < sizeof h) continue;
        memcpy(&h, b, sizeof h);
        if (h.magic != MFWS_CAP_MAGIC || h.version != MFWS_CAP_VERSION) continue;
        files++;
        const int rw = h.rect[2] - h.rect[0], rh = h.rect[3] - h.rect[1];
        const size_t rectBytes = (size_t)rw * rh * h.dst_bpp;
        const size_t vertBytes = (size_t)h.ntri * 3 * MFWS_CAP_VERTEX_FLOATS * sizeof(float);
        size_t off = sizeof h;
        const uint8_t *params = b + off; off += h.param_bytes;
        const float *verts = (const float *)(b + off); off += vertBytes;
        const uint8_t *tex[2] = {NULL, NULL};
        for (int t = 0; t < 2; t++)
            if (h.tex[t].used) { tex[t] = b + off; off += h.tex[t].bytes; }
        const uint8_t *before = b + off; off += rectBytes;
        const uint8_t *after = b + off; off += rectBytes;
        if (off > file.length || !h.ntri) { skipped++; continue; }
        /* V3D blended in hardware: blend in the shader instead */
        uint64_t key = h.key;
        if (KEY_BLEND(key)) {
            key &= ~((1ull << 25) | (15ull << 27));
            key |= (uint64_t)(h.blend == MFWS_BLEND_SOVER ? SB_SOVER : SB_STATE) << 27;
        }
        RKind *k = NULL;
        for (int i = 0; i < nk && !k; i++)
            if (kinds[i].key == key && kinds[i].dst == h.dst_fmt) k = &kinds[i];
        if (!k) {
            if (nk == kMaxKinds) { skipped++; continue; }
            k = &kinds[nk++];
            k->key = key;
            k->dst = h.dst_fmt;
            NSError *err = nil;
            id pso = ((id (*)(id, SEL, uint64_t, int, NSError **))objc_msgSend)(dev, sel, key, h.dst_fmt | (inV3D ? MFWSP_FMT_V3D : 0), &err);
            if (pso) [keep addObject:pso];
            k->pso = pso;
            if (!k->pso) snprintf(k->err, sizeof k->err, "%s", err.localizedDescription.UTF8String);
        }
        k->draws++;
        if (!k->pso) { skipped++; continue; }
        /* the draw, in rectangle coordinates */
        int sc[4] = {h.scissor[0] - h.rect[0], h.scissor[1] - h.rect[1], h.scissor[2] - h.rect[0], h.scissor[3] - h.rect[1]};
        if (sc[0] < 0) sc[0] = 0;
        if (sc[1] < 0) sc[1] = 0;
        if (sc[2] > rw) sc[2] = rw;
        if (sc[3] > rh) sc[3] = rh;
        if (sc[2] <= sc[0] || sc[3] <= sc[1]) { skipped++; continue; }
        const size_t recBytes = sizeof(struct mfwsp_header) + vertBytes;
        id<MTLBuffer> rec = [dev newBufferWithLength:recBytes options:MTLResourceStorageModeShared];
        if (!rec) { failedDraws++; continue; } /* out of VRAM */
        struct mfwsp_header *hd = rec.contents;
        float *v = (float *)(hd + 1);
        memcpy(v, verts, vertBytes);
        float bx0 = 1e30f, by0 = 1e30f, bx1 = -1e30f, by1 = -1e30f;
        for (uint32_t i = 0; i < h.ntri * 3; i++) {
            float *p = v + i * MFWS_CAP_VERTEX_FLOATS;
            p[0] -= (float)h.rect[0];
            p[1] -= (float)h.rect[1];
            bx0 = fminf(bx0, p[0]); by0 = fminf(by0, p[1]); bx1 = fmaxf(bx1, p[0]); by1 = fmaxf(by1, p[1]);
        }
        int ox = (int)floorf(bx0), oy = (int)floorf(by0), ex = (int)ceilf(bx1) + 1, ey = (int)ceilf(by1) + 1;
        if (ox < sc[0]) ox = sc[0];
        if (oy < sc[1]) oy = sc[1];
        if (ex > sc[2]) ex = sc[2];
        if (ey > sc[3]) ey = sc[3];
        *hd = (struct mfwsp_header){ox, oy, {sc[0], sc[1], sc[2], sc[3]}, (int32_t)h.ntri, rw * h.dst_bpp,
                                    h.write_mask == 15 ? 0 : h.write_mask};
        id<MTLBuffer> par = [dev newBufferWithLength:3 * 1024 options:MTLResourceStorageModeShared];
        memset(par.contents, 0, 3 * 1024);
        memcpy(par.contents, params, h.param_bytes < 3 * 1024 ? h.param_bytes : 3 * 1024);
        id<MTLBuffer> tb[2];
        id<MTLBuffer> dst;
        if (inV3D) {
            for (int t = 0; t < 2; t++) {
                tb[t] = v3d_buffer(v3d, tex[t], tex[t] ? h.tex[t].bytes : 256);
                hd->va[t] = tb[t] ? (uint32_t)[(id)tb[t] gpuAddress] : 0;
                hd->size[t] = tex[t] ? (uint32_t)h.tex[t].bytes : 256;
            }
            dst = v3d_buffer(v3d, before, rectBytes);
            hd->va[2] = dst ? (uint32_t)[(id)dst gpuAddress] : 0;
            hd->size[2] = (uint32_t)rectBytes;
        } else {
            for (int t = 0; t < 2; t++)
                tb[t] = tex[t] ? [dev newBufferWithBytes:tex[t] length:h.tex[t].bytes options:MTLResourceStorageModeShared]
                               : [dev newBufferWithLength:256 options:MTLResourceStorageModeShared];
            dst = [dev newBufferWithBytes:before length:rectBytes options:MTLResourceStorageModeShared];
        }
        if (!par || !tb[0] || !tb[1] || !dst) { failedDraws++; continue; } /* out of VRAM */
        BOOL okRun = YES;
        double ms = 0;
        if (ex > ox && ey > oy) {
            const NSUInteger gx = (NSUInteger)(ex - ox + MFWSP_TILE - 1) / MFWSP_TILE, gy = (NSUInteger)(ey - oy + MFWSP_TILE - 1) / MFWSP_TILE;
            const double t0 = now_s();
            id<MTLComputePipelineState> pso = k->pso;
            id<MTLBuffer> tex0 = tb[0], tex1 = tb[1];
            okRun = run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
                [e setComputePipelineState:pso];
                [e setBuffer:rec offset:0 atIndex:MFWSP_SLOT_DRAW];
                [e setBuffer:par offset:0 atIndex:MFWSP_SLOT_PARAMS];
                if (!inV3D) { /* V3D buffers are named in the header instead */
                    [e setBuffer:tex0 offset:0 atIndex:MFWSP_SLOT_TEX0];
                    [e setBuffer:tex1 offset:0 atIndex:MFWSP_SLOT_TEX1];
                    [e setBuffer:dst offset:0 atIndex:MFWSP_SLOT_DST];
                }
                [e dispatchThreadgroups:MTLSizeMake(gx, gy, 1) threadsPerThreadgroup:MTLSizeMake(MFWSP_LOCAL, 1, 1)];
            });
            ms = (now_s() - t0) * 1e3;
        }
        if (!okRun) { failedDraws++; continue; }
        if (inV3D) cache_clean(dst.contents, rectBytes); /* drop stale lines: the RX wrote RAM behind the CPU */
        ran++;
        k->gpuMs += ms;
        const uint8_t *got = dst.contents;
        uint64_t bad = 0;
        int shown = 0;
        const double tol = h.dst_fmt == MFWS_FMT_RGBA16F ? 4e-3 : h.dst_fmt == MFWS_FMT_XR10 ? 1.5 / 1023.0 : 1.5 / 255.0;
        for (int y = 0; y < rh; y++)
            for (int x = 0; x < rw; x++) {
                const size_t o = ((size_t)y * rw + x) * h.dst_bpp;
                double worstHere = 0;
                bool changed = false;
                for (int i = 0; i < 4; i++) {
                    const double g = replay_chan(h.dst_fmt, got + o, i), w = replay_chan(h.dst_fmt, after + o, i);
                    double d = fabs(g - w);
                    if (h.dst_fmt == MFWS_FMT_RGBA16F) d /= fmax(1.0, fabs(w));
                    if (d != d) d = 1e9;
                    worstHere = fmax(worstHere, d);
                    double c = fabs(replay_chan(h.dst_fmt, before + o, i) - w);
                    if (h.dst_fmt == MFWS_FMT_RGBA16F) c /= fmax(1.0, fabs(w));
                    changed |= c > tol || c != c;
                }
                k->chgPx += changed;
                k->chgOk += changed && worstHere <= tol;
                k->worst = fmax(k->worst, worstHere);
                if (worstHere > tol) {
                    bad++;
                    if (shown++ < 2 && k->badDraws < 2)
                        printf("    %s (%d, %d): RX %.4f %.4f %.4f %.4f, V3D %.4f %.4f %.4f %.4f, before %.4f %.4f %.4f %.4f\n",
                               name.UTF8String, x + h.rect[0], y + h.rect[1], replay_chan(h.dst_fmt, got + o, 0),
                               replay_chan(h.dst_fmt, got + o, 1), replay_chan(h.dst_fmt, got + o, 2),
                               replay_chan(h.dst_fmt, got + o, 3), replay_chan(h.dst_fmt, after + o, 0),
                               replay_chan(h.dst_fmt, after + o, 1), replay_chan(h.dst_fmt, after + o, 2),
                               replay_chan(h.dst_fmt, after + o, 3), replay_chan(h.dst_fmt, before + o, 0),
                               replay_chan(h.dst_fmt, before + o, 1), replay_chan(h.dst_fmt, before + o, 2),
                               replay_chan(h.dst_fmt, before + o, 3));
                }
            }
        k->px += (uint64_t)rw * rh;
        k->badPx += bad;
        k->badDraws += bad != 0;
        allPx += (uint64_t)rw * rh;
        allBad += bad;
    }
    printf("\n===== Replay of captured WindowServer draws%s =====\n", inV3D ? " (RX 580 reading and writing V3D memory in place)" : "");
    printf("%u files, %u run on the RX 580, %u skipped (kernel can't do them yet), %u failed to run\n", files, ran,
           skipped, failedDraws);
    printf("%-18s %-4s %6s %6s %10s %10s %8s %8s %8s  %s\n", "key", "dst", "draws", "bad", "pixels", "changed",
           "bad px", "worst", "ms/draw", "op in0 in1 fmt0 fmt1 sb tf");
    uint64_t allChg = 0, allChgOk = 0;
    for (int i = 0; i < nk; i++) {
        const RKind *k = &kinds[i];
        allChg += k->chgPx;
        allChgOk += k->chgOk;
        printf("0x%016llx %-4d %6u %6u %10llu %10llu %8llu %8.4f %8.2f  %u %u %u %u %u %u %u%s%s\n",
               (unsigned long long)k->key, k->dst, k->draws, k->badDraws, (unsigned long long)k->px,
               (unsigned long long)k->chgPx, (unsigned long long)k->badPx, k->worst,
               k->draws && k->pso ? k->gpuMs / k->draws : 0.0, KEY_OP(k->key), KEY_IN(k->key, 0), KEY_IN(k->key, 1),
               KEY_FMT(k->key, 0), KEY_FMT(k->key, 1), KEY_SB(k->key), KEY_TF(k->key), k->pso ? "" : "  NOT RUN: ",
               k->pso ? "" : k->err);
    }
    printf("\nRESULT: %llu of %llu compared pixels differ beyond tolerance (%.3f%%)\n", (unsigned long long)allBad,
           (unsigned long long)allPx, allPx ? 100.0 * allBad / allPx : 0.0);
    printf("        %llu pixels changed by the V3D's draws, %llu of them (%.3f%%) match on the RX 580\n",
           (unsigned long long)allChg, (unsigned long long)allChgOk, allChg ? 100.0 * allChgOk / allChg : 0.0);
    return 0;
}

/* --air-replay DIR: WindowServer AIR draws PectinMetal captured (air_capture.h, /private/tmp/air_cap) run again
 * as RX 580 compute kernels (air_polaris.h: the QuartzCore vertex + fragment functions from their AIR), compared
 * with what the V3D drew inside the captured rectangle. Pixels are compared per channel (tolerance 1/255 for
 * 8-bit targets, 2^-9 relative + 1/1024 for half float). */
typedef struct {
    struct aircap_head h;   /* the first capture of this pipeline (desc, constants, names) */
    __unsafe_unretained id air;   /* kept alive by air_replay's 'keep' */
    char err[200];
    unsigned draws, badDraws, skipped;
    uint64_t px, badPx, chgPx, chgOk;
    double worst, gpuMs, translateMs;
} AKind;

static double air_chan(uint32_t fmt, const uint8_t *p, int i) {
    if (fmt == 115) return ((const __fp16 *)p)[i];
    static const int bgra[4] = {2, 1, 0, 3};
    return p[fmt == 80 ? bgra[i] : i] / 255.0;
}

static int air_replay(id<MTLDevice> dev, id<MTLCommandQueue> q, const char *dir) {
    SEL sNew = @selector(newPectinAirPipeline:error:), sInfo = @selector(pectinAirInfo:),
        sKer = @selector(pectinAirKernels:key:vertex:fragment:error:);
    if (![dev respondsToSelector:sNew]) {
        fprintf(stderr, "this PectinPolaris has no AIR draw kernels\n");
        return 1;
    }
    NSArray<NSString *> *files = [[[NSFileManager defaultManager] contentsOfDirectoryAtPath:@(dir) error:nil]
        sortedArrayUsingSelector:@selector(compare:)];
    enum { kMaxKinds = 64 };
    static AKind kinds[kMaxKinds];
    unsigned nk = 0, nfiles = 0, bad = 0;
    NSMutableArray *keep = [NSMutableArray array];
    for (NSString *name in files) @autoreleasepool {
        if (![name hasPrefix:@"draw-"]) continue;
        NSData *data = [NSData dataWithContentsOfFile:[@(dir) stringByAppendingPathComponent:name]
                                              options:NSDataReadingMappedIfSafe error:nil];
        struct aircap_head h;
        if (!data || data.length < sizeof h) continue;
        memcpy(&h, data.bytes, sizeof h);
        if (h.magic != AIRCAP_MAGIC || h.version != AIRCAP_VERSION || h.head_bytes != sizeof h ||
            h.desc_bytes != sizeof h.desc || h.state_bytes != sizeof h.state || h.draw_bytes != sizeof h.draw ||
            h.tex_bytes_each != sizeof(struct mfcs_texture)) {
            printf("%s: not a capture of this build's layout\n", name.UTF8String);
            continue;
        }
        nfiles++;
        const uint8_t *p = (const uint8_t *)data.bytes + sizeof h, *end = (const uint8_t *)data.bytes + data.length;
        const uint8_t *vbc = p; p += h.vs_bc_bytes;
        const uint8_t *fbc = p; p += h.fs_bc_bytes;
        const uint8_t *buf[2][MFCS_MAX_BUFFERS];
        for (int s = 0; s < 2; s++)
            for (int i = 0; i < MFCS_MAX_BUFFERS; i++) { buf[s][i] = p; p += (s ? h.fs_buf_bytes : h.vs_buf_bytes)[i]; }
        const uint8_t *index = p; p += h.index_bytes;
        const uint8_t *tex[MFCS_MAX_TEXTURES];
        for (int t = 0; t < MFCS_MAX_TEXTURES; t++) { tex[t] = p; p += h.tex_bytes[t]; }
        const int32_t *r = h.rect;
        const size_t row = (size_t)(r[2] - r[0]) * h.dst_bpp, rb = row * (size_t)(r[3] - r[1]);
        const uint8_t *before = p, *after = p + rb;
        if (after + rb > end) { printf("%s: truncated\n", name.UTF8String); continue; }

        /* the pipeline: one translation per distinct description */
        AKind *k = NULL;
        for (unsigned i = 0; i < nk && !k; i++)
            if (!strcmp(kinds[i].h.vs_name, h.vs_name) && !strcmp(kinds[i].h.fs_name, h.fs_name) &&
                !memcmp(&kinds[i].h.desc, &h.desc, sizeof h.desc) && !memcmp(&kinds[i].h.vc, &h.vc, sizeof h.vc) &&
                !memcmp(&kinds[i].h.fc, &h.fc, sizeof h.fc) && kinds[i].h.vs_bc_bytes == h.vs_bc_bytes &&
                kinds[i].h.fs_bc_bytes == h.fs_bc_bytes)
                k = &kinds[i];
        if (!k) {
            if (nk == kMaxKinds) continue;
            k = &kinds[nk++];
            memset(k, 0, sizeof *k);
            k->h = h;
            struct mfrp_pipeline_desc d = h.desc;
            d.vs_bitcode = vbc; d.vs_size = h.vs_bc_bytes; d.vs_name = k->h.vs_name;
            d.fs_bitcode = h.fs_bc_bytes ? fbc : NULL; d.fs_size = h.fs_bc_bytes; d.fs_name = k->h.fs_name;
            d.vs_constants = h.has_vc ? &k->h.vc : NULL;
            d.fs_constants = h.has_fc ? &k->h.fc : NULL;
            d.defer_translation = 0;
            NSError *err = nil;
            const double t0 = now_s();
            id air = ((id (*)(id, SEL, const void *, NSError **))objc_msgSend)(dev, sNew, &d, &err);
            k->translateMs = (now_s() - t0) * 1e3;
            if (air) { [keep addObject:air]; k->air = air; }
            else snprintf(k->err, sizeof k->err, "%s", err.localizedDescription.UTF8String);
            printf("pipeline %u: %s + %s (%s): %s %.0f ms%s%s\n", nk - 1, h.vs_name, h.fs_name, h.spec,
                   air ? "translated in" : "NOT translated after", k->translateMs, air ? "" : ": ", air ? "" : k->err);
        }
        k->draws++;
        if (!k->air) { k->skipped++; continue; }
        const struct airp_info *info = ((const void *(*)(id, SEL, id))objc_msgSend)(dev, sInfo, k->air);
        const struct mfrp_draw *dr = &h.draw;
        const struct mfrp_draw_state *st = &h.state;
        if ((dr->primitive != 3 && dr->primitive != 4) || dr->instance_count > 1) {
            k->skipped++;
            printf("  %s: primitive %u x%u instances not taken\n", name.UTF8String, dr->primitive, dr->instance_count);
            continue;
        }
        struct airp_key key;
        memset(&key, 0, sizeof key);
        key.primitive = dr->primitive;
        key.index_type = dr->indexed ? (dr->index_type ? 2 : 1) : 0;
        key.dst_format = h.dst_format;
        for (int t = 0; t < AIRP_MAX_TEX; t++) {
            if (!(info->fs_textures & (1u << t)) || !h.tex_bytes[t]) continue;
            const struct mfcs_texture *tx = &st->fs.textures[t];
            key.tex_format[t] = tx->pixel_format;
            key.tex_swizzle[t] = tx->swizzle == MFCS_SWIZZLE_IDENTITY ? 0 : tx->swizzle;
            key.tex_kind[t] = tx->kind;
        }
        for (int s = 0; s < 16; s++) {
            if (!(info->fs_samplers & (1u << s))) continue;
            const struct mfcs_sampler *m = &st->fs.samplers[s];
            key.smp[s].valid = m->valid; key.smp[s].min_linear = m->min_linear; key.smp[s].mag_linear = m->mag_linear;
            key.smp[s].addr_s = m->addr_s; key.smp[s].addr_t = m->addr_t; key.smp[s].normalized = m->normalized;
            key.smp[s].border = m->border; key.smp[s].mip = m->mip; key.smp[s].addr_r = m->addr_r;
            key.smp[s].compare = m->compare; key.smp[s].lod_clamp = m->lod_clamp; key.smp[s].max_aniso = m->max_aniso;
            key.smp[s].lod_min = m->lod_min; key.smp[s].lod_max = m->lod_max;
        }
        id vs = nil, fs = nil;
        NSError *kerr = nil;
        const double tc = now_s();
        if (!((BOOL (*)(id, SEL, id, const void *, id *, id *, NSError **))objc_msgSend)(dev, sKer, k->air, &key, &vs,
                                                                                         &fs, &kerr)) {
            k->skipped++;
            if (!k->err[0]) snprintf(k->err, sizeof k->err, "%s", kerr.localizedDescription.UTF8String);
            printf("  %s: no kernels: %s\n", name.UTF8String, kerr.localizedDescription.UTF8String);
            continue;
        }
        const double compileMs = (now_s() - tc) * 1e3;
        /* bindings */
        const uint32_t nvert = dr->vertex_count;
        const uint32_t ntri = dr->primitive == 3 ? nvert / 3 : (nvert >= 3 ? nvert - 2 : 0);
        struct airp_header hd;
        memset(&hd, 0, sizeof hd);
        hd.ox = r[0]; hd.oy = r[1];
        hd.clip[0] = r[0]; hd.clip[1] = r[1]; hd.clip[2] = r[2]; hd.clip[3] = r[3];
        hd.nvert = nvert; hd.ntri = ntri;
        hd.vertex_start = dr->indexed ? 0 : dr->vertex_start;
        hd.base_vertex = dr->indexed ? dr->base_vertex : 0;
        hd.dst_pitch = h.dst_width * h.dst_bpp;
        hd.flags = (st->cull_mode == 1 ? AIRP_F_CULL_FRONT : 0) | (st->cull_mode == 2 ? AIRP_F_CULL_BACK : 0) |
                   (st->winding ? AIRP_F_CCW : 0);
        for (int i = 0; i < 6; i++) hd.vp[i] = (float)st->viewport[i];
        if (st->has_blend_color) memcpy(hd.blend_color, st->blend_color, sizeof hd.blend_color);
        id<MTLBuffer> hdr = [dev newBufferWithBytes:&hd length:sizeof hd options:MTLResourceStorageModeShared];
        id<MTLBuffer> zero = [dev newBufferWithLength:4096 options:MTLResourceStorageModeShared];
        memset(zero.contents, 0, 4096);
        id<MTLBuffer> vb[2][MFCS_MAX_BUFFERS] = {{nil}};
        for (int s = 0; s < 2; s++)
            for (int i = 0; i < AIRP_SLOT_PARAM; i++) {
                const uint32_t n = (s ? h.fs_buf_bytes : h.vs_buf_bytes)[i];
                if (!((s ? info->fs_buffers : info->vs_buffers) & (1u << i))) continue;
                if (n) {
                    vb[s][i] = [dev newBufferWithLength:(n + 4095) & ~4095u options:MTLResourceStorageModeShared];
                    memcpy(vb[s][i].contents, buf[s][i], n);
                } else vb[s][i] = zero;
            }
        id<MTLBuffer> ib = h.index_bytes ? [dev newBufferWithLength:(h.index_bytes + 4095) & ~4095u
                                                            options:MTLResourceStorageModeShared] : zero;
        if (h.index_bytes) memcpy(ib.contents, index, h.index_bytes);
        const size_t voutBytes = AIRP_VOUT_BASE + (size_t)nvert * (1 + info->varyings) * 16 + 256;
        id<MTLBuffer> vout = [dev newBufferWithLength:voutBytes options:MTLResourceStorageModePrivate];
        id<MTLBuffer> prm = [dev newBufferWithLength:AIRP_PARAM_BYTES + 256 options:MTLResourceStorageModeShared];
        memset(prm.contents, 0, prm.length);
        id<MTLBuffer> tb[AIRP_MAX_TEX] = {nil};
        for (int t = 0; t < AIRP_MAX_TEX; t++) {
            if (!key.tex_format[t]) continue;
            const struct mfcs_texture *tx = &st->fs.textures[t];
            tb[t] = [dev newBufferWithLength:(h.tex_bytes[t] + 4095) & ~4095u options:MTLResourceStorageModeShared];
            memcpy(tb[t].contents, tex[t], h.tex_bytes[t]);
            uint32_t *pw = (uint32_t *)prm.contents + (16 + 16 * t) / 4;
            pw[0] = tx->width; pw[1] = tx->height; pw[2] = tx->pitch; pw[3] = tx->layers > 1 ? tx->layers : 1;
            const uint32_t lvls = tx->levels > 1 ? (tx->levels < MFCS_MAX_LEVELS ? tx->levels : MFCS_MAX_LEVELS) : 1;
            uint32_t *mt = (uint32_t *)prm.contents + (AIRP_MIP_TABLE + t * AIRP_MIP_SLOT_BYTES) / 4;
            for (uint32_t l = 0; l < MFCS_MAX_LEVELS; l++) {   /* as captured: level offsets from level 0 */
                const uint32_t cl = l < lvls ? l : lvls - 1u;
                mt[l * 4 + 0] = tx->width >> cl ? tx->width >> cl : 1;
                mt[l * 4 + 1] = tx->height >> cl ? tx->height >> cl : 1;
                mt[l * 4 + 2] = cl ? tx->level_pitch[cl] : tx->pitch;
                mt[l * 4 + 3] = cl ? tx->level_offset[cl] : 0;
            }
            mt[15 * 4] = lvls - 1u;
        }
        const size_t dstBytes = (size_t)hd.dst_pitch * h.dst_height;
        id<MTLBuffer> dst = [dev newBufferWithLength:(dstBytes + 4095) & ~(size_t)4095 options:MTLResourceStorageModeShared];
        memset(dst.contents, 0, dst.length);
        for (int32_t y = r[1]; y < r[3]; y++)
            memcpy((uint8_t *)dst.contents + (size_t)y * hd.dst_pitch + (size_t)r[0] * h.dst_bpp,
                   before + (size_t)(y - r[1]) * row, row);
        const uint32_t gx = (uint32_t)(r[2] - r[0] + 7) / 8, gy = (uint32_t)(r[3] - r[1] + 7) / 8;
        const double t0 = now_s();
        BOOL ok = YES;
        if (nvert && ntri) {
            id<MTLCommandBuffer> cb = [q commandBuffer];
            id<MTLComputeCommandEncoder> e = [cb computeCommandEncoder];
            [e setComputePipelineState:vs];
            for (int i = 0; i < AIRP_SLOT_PARAM; i++) if (vb[0][i]) [e setBuffer:vb[0][i] offset:0 atIndex:i];
            [e setBuffer:hdr offset:0 atIndex:AIRP_SLOT_HDR];
            [e setBuffer:vout offset:0 atIndex:AIRP_SLOT_VOUT];
            [e setBuffer:ib offset:0 atIndex:AIRP_SLOT_INDEX];
            [e dispatchThreadgroups:MTLSizeMake((nvert + AIRP_LOCAL - 1) / AIRP_LOCAL, 1, 1)
              threadsPerThreadgroup:MTLSizeMake(AIRP_LOCAL, 1, 1)];
            [e memoryBarrierWithScope:MTLBarrierScopeBuffers];
            [e setComputePipelineState:fs];
            for (int i = 0; i < AIRP_SLOT_TEX0; i++) if (vb[1][i]) [e setBuffer:vb[1][i] offset:0 atIndex:i];
            for (int t = 0; t < AIRP_MAX_TEX; t++) if (tb[t]) [e setBuffer:tb[t] offset:0 atIndex:AIRP_SLOT_TEX0 + t];
            [e setBuffer:prm offset:0 atIndex:AIRP_SLOT_PARAM];
            [e setBuffer:hdr offset:0 atIndex:AIRP_SLOT_HDR];
            [e setBuffer:vout offset:0 atIndex:AIRP_SLOT_VOUT];
            [e setBuffer:dst offset:0 atIndex:AIRP_SLOT_DST];
            [e dispatchThreadgroups:MTLSizeMake(gx, gy, 1) threadsPerThreadgroup:MTLSizeMake(AIRP_LOCAL, 1, 1)];
            [e endEncoding];
            [cb commit];
            [cb waitUntilCompleted];
            ok = cb.status == MTLCommandBufferStatusCompleted;
            if (!ok) printf("  command buffer status %ld, error %s\n", (long)cb.status, cb.error.description.UTF8String);
        }
        const double ms = (now_s() - t0) * 1e3;
        k->gpuMs += ms;
        /* compare */
        uint64_t px = 0, badPx = 0, chg = 0, chgOk = 0;
        double worst = 0;
        int shown = 0;
        for (int32_t y = r[1]; y < r[3]; y++)
            for (int32_t x = r[0]; x < r[2]; x++) {
                const size_t o = (size_t)(y - r[1]) * row + (size_t)(x - r[0]) * h.dst_bpp;
                const uint8_t *g = (const uint8_t *)dst.contents + (size_t)y * hd.dst_pitch + (size_t)x * h.dst_bpp;
                const BOOL changed = memcmp(before + o, after + o, h.dst_bpp) != 0;
                double d = 0;
                BOOL off = NO;
                for (int c = 0; c < 4; c++) {
                    const double gv = air_chan(h.dst_format, g, c), wv = air_chan(h.dst_format, after + o, c);
                    const double tol = h.dst_format == 115 ? fabs(wv) / 512.0 + 1.0 / 1024 : 1.0 / 255 + 1e-6;
                    const double dd = fabs(gv - wv);
                    if (!(dd <= tol)) off = YES;
                    if (dd > d || dd != dd) d = dd != dd ? 1e9 : dd;
                }
                px++;
                chg += changed;
                if (off) {
                    badPx++;
                    if (shown++ < 3)
                        printf("    (%d,%d) RX %.4f %.4f %.4f %.4f, V3D %.4f %.4f %.4f %.4f, before %.4f %.4f %.4f %.4f\n", x, y,
                               air_chan(h.dst_format, g, 0), air_chan(h.dst_format, g, 1), air_chan(h.dst_format, g, 2),
                               air_chan(h.dst_format, g, 3), air_chan(h.dst_format, after + o, 0),
                               air_chan(h.dst_format, after + o, 1), air_chan(h.dst_format, after + o, 2),
                               air_chan(h.dst_format, after + o, 3), air_chan(h.dst_format, before + o, 0),
                               air_chan(h.dst_format, before + o, 1), air_chan(h.dst_format, before + o, 2),
                               air_chan(h.dst_format, before + o, 3));
                } else chgOk += changed;
                if (d > worst) worst = d;
            }
        if (badPx)
            for (int t = 0; t < AIRP_MAX_TEX; t++) {
                if (!key.tex_format[t]) continue;
                const struct mfcs_texture *tx = &st->fs.textures[t];
                printf("    texture %d: %ux%u pf %u, %u levels, pitch %u, swizzle %08x\n", t, tx->width, tx->height,
                       tx->pixel_format, tx->levels, tx->pitch, tx->swizzle);
            }
        if (badPx)
            for (int s = 0; s < 16; s++)
                if (key.smp[s].valid)
                    printf("    sampler %d: min %u mag %u mip %u addr %u/%u norm %u lod %u [%.2f, %.2f] aniso %u\n", s,
                           key.smp[s].min_linear, key.smp[s].mag_linear, key.smp[s].mip, key.smp[s].addr_s,
                           key.smp[s].addr_t, key.smp[s].normalized, key.smp[s].lod_clamp, key.smp[s].lod_min,
                           key.smp[s].lod_max, key.smp[s].max_aniso);
        k->px += px; k->badPx += badPx; k->chgPx += chg; k->chgOk += chgOk;
        if (worst > k->worst) k->worst = worst;
        if (!ok || badPx) { k->badDraws++; bad++; }
        printf("  %s: %u verts %u tris, %dx%d at %d,%d pf %u: %s, %llu of %llu px off (V3D changed %llu, RX matched "
               "%llu), worst %.4f, %.2f ms%s\n",
               name.UTF8String, nvert, ntri, r[2] - r[0], r[3] - r[1], r[0], r[1], h.dst_format,
               ok ? "ran" : "FAILED to run", (unsigned long long)badPx, (unsigned long long)px, (unsigned long long)chg,
               (unsigned long long)chgOk, worst, ms, compileMs > 20 ? [NSString stringWithFormat:@" (+%.0f ms compile)", compileMs].UTF8String : "");
    }
    printf("\n===== AIR replay =====\n");
    uint64_t tpx = 0, tbad = 0, tchg = 0, tok = 0;
    unsigned tdraws = 0, tskip = 0;
    for (unsigned i = 0; i < nk; i++) {
        const AKind *k = &kinds[i];
        printf("pipeline %u %s + %s: %u draws (%u skipped, %u off), %llu of %llu px off, V3D changed %llu, RX matched "
               "%llu, worst %.4f, %.2f ms GPU, translated %.0f ms%s%s\n",
               i, k->h.vs_name, k->h.spec[0] ? k->h.spec : k->h.fs_name, k->draws, k->skipped, k->badDraws,
               (unsigned long long)k->badPx, (unsigned long long)k->px, (unsigned long long)k->chgPx,
               (unsigned long long)k->chgOk, k->worst, k->gpuMs, k->translateMs, k->err[0] ? ": " : "", k->err);
        tpx += k->px; tbad += k->badPx; tchg += k->chgPx; tok += k->chgOk; tdraws += k->draws; tskip += k->skipped;
    }
    printf("RESULT: %u files, %u draws, %u skipped, %u with pixels off; %llu of %llu px off; of %llu px the V3D "
           "changed the RX matched %llu (%.3f%%)\n",
           nfiles, tdraws, tskip, bad, (unsigned long long)tbad, (unsigned long long)tpx, (unsigned long long)tchg,
           (unsigned long long)tok, tchg ? 100.0 * tok / tchg : 100.0);
    return bad || tskip ? 1 : 0;
}

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    struct sigaction sa = {0};
    sa.sa_sigaction = on_crash;
    sa.sa_flags = SA_SIGINFO;
    sigaction(SIGSEGV, &sa, NULL);
    sigaction(SIGBUS, &sa, NULL);
    sigaction(SIGILL, &sa, NULL);
    @autoreleasepool {
        id<MTLDevice> dev = nil;
        if (argc > 1 && !strcmp(argv[1], "--system")) {
            /* The way an app finds it: Metal loads /Library/GPUBundles/
             * PectinPolaris.bundle because the accelerator names it. */
            NSArray<id<MTLDevice>> *all = MTLCopyAllDevices();
            printf("MTLCopyAllDevices: %lu device(s)\n", (unsigned long)all.count);
            for (id<MTLDevice> d in all) {
                printf("  %s (%s)%s\n", d.name.UTF8String, object_getClassName(d),
                       d == MTLCreateSystemDefaultDevice() ? ", the system default" : "");
                if (!strcmp(object_getClassName(d), "PectinPolarisDevice")) dev = d;
            }
            if (!dev) {
                fprintf(stderr, "Metal lists no PectinPolarisDevice (is the bundle in /Library/GPUBundles, the "
                                "kernel the one built after it, and the GPU running?)\n");
                return 1;
            }
        } else {
            NSString *path = argc > 1 ? @(argv[1]) : @"PectinPolaris.bundle";
            NSBundle *bundle = [NSBundle bundleWithPath:path];
            NSError *err = nil;
            if (!bundle || ![bundle loadAndReturnError:&err]) {
                fprintf(stderr, "could not load %s: %s\n", path.UTF8String, err.description.UTF8String);
                return 1;
            }
            Class cls = NSClassFromString(@"PectinPolarisDevice");
            io_service_t svc =
                IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("PectinPolarisAccelerator"));
            if (!cls || !svc) {
                fprintf(stderr, "no %s\n", cls ? "PectinPolarisAccelerator" : "PectinPolarisDevice class in the bundle");
                return 1;
            }
            dev = ((id (*)(id, SEL, io_service_t))objc_msgSend)([cls alloc], @selector(initWithAcceleratorPort:), svc);
            if (!dev) {
                fprintf(stderr, "the device did not start (is the GPU running? sudo pectin-amdgpu gfx-init)\n");
                return 1;
            }
        }
        NSError *err = nil;
        printf("Device: %s, working set %llu MiB, max buffer %lu MiB, removable %d, headless %d\n",
               dev.name.UTF8String, (unsigned long long)(dev.recommendedMaxWorkingSetSize >> 20),
               (unsigned long)(dev.maxBufferLength >> 20), dev.isRemovable, dev.isHeadless);
        id<MTLCommandQueue> q = [dev newCommandQueue];
        for (int i = 1; i < argc; ++i)
            if (!strcmp(argv[i], "--hold") && i + 1 < argc) gScanHold = atoi(argv[i + 1]);
            else if (!strcmp(argv[i], "--bursts")) gScanBursts = 1;
            else if (!strcmp(argv[i], "--staged")) gScanStaged = 1;
        for (int i = 1; i < argc; ++i)
            if (!strcmp(argv[i], "--vram-scan")) return vram_scan(dev, q);
        for (int i = 1; i < argc; ++i)
            if (!strcmp(argv[i], "--perf")) return perf(dev, q);
        for (int i = 1; i < argc; ++i)
            if (!strcmp(argv[i], "--compositor")) return compositor_test(dev, q);
        for (int i = 1; i < argc; ++i)
            if (!strcmp(argv[i], "--v3d-probe")) return v3d_probe(dev, q);
        for (int i = 1; i + 1 < argc; ++i)
            if (!strcmp(argv[i], "--replay")) return replay(dev, q, argv[i + 1], false);
        for (int i = 1; i + 1 < argc; ++i)
            if (!strcmp(argv[i], "--replay-v3d")) return replay(dev, q, argv[i + 1], true);
        for (int i = 1; i + 1 < argc; ++i)
            if (!strcmp(argv[i], "--air-replay")) return air_replay(dev, q, argv[i + 1]);
        for (int i = 1; i + 1 < argc; ++i)
            if (!strcmp(argv[i], "--vram-find")) return vram_find(dev, q, argv[i + 1]);

        printf("\n===== Results =====\n");
        printf("Fill, through -[MTLBlitCommandEncoder fillBuffer:range:value:]:\n");
        const NSUInteger span = 128u << 10;
        id<MTLBuffer> buf = [dev newBufferWithLength:span options:MTLResourceStorageModeShared];
        struct { NSUInteger loc, len; uint8_t v; } fills[] = {
            {0, 4096, 0xa5}, {5, 13, 0x3c}, {43, 1, 0xe7}, {14, 1000, 0x81},
            {0, 2, 0x42},    {29, 2, 0x99}, {0, 65536, 0x5e}, {403, 40000, 0x17},
        };
        for (size_t n = 0; n < sizeof fills / sizeof fills[0]; ++n) {
            uint8_t *p = buf.contents;
            for (NSUInteger i = 0; i < span; ++i) p[i] = pattern(i);
            const NSRange range = NSMakeRange(fills[n].loc, fills[n].len);
            const uint8_t value = fills[n].v;
            const BOOL ran = run(q, ^(id<MTLBlitCommandEncoder> e) { [e fillBuffer:buf range:range value:value]; });
            NSUInteger wrong = 0;
            for (NSUInteger i = 0; i < span; ++i) {
                const BOOL in = i >= fills[n].loc && i < fills[n].loc + fills[n].len;
                wrong += p[i] != (in ? fills[n].v : pattern(i));
            }
            check(ran && !wrong, [NSString stringWithFormat:@"fill [%lu, %lu) with 0x%02x (%lu wrong bytes)",
                                                            (unsigned long)fills[n].loc,
                                                            (unsigned long)(fills[n].loc + fills[n].len), fills[n].v,
                                                            (unsigned long)wrong]);
        }

        printf("Copy, through -copyFromBuffer:sourceOffset:toBuffer:destinationOffset:size:\n");
        id<MTLBuffer> src = [dev newBufferWithLength:span options:MTLResourceStorageModeShared];
        id<MTLBuffer> dst = [dev newBufferWithLength:span options:MTLResourceStorageModeShared];
        uint8_t *sp = src.contents, *dp = dst.contents;
        for (NSUInteger i = 0; i < span; ++i) sp[i] = (uint8_t)arc4random();
        struct { NSUInteger so, dO, size; } copies[] = {
            {0, 0, 4096}, {1, 0, 100}, {0, 3, 100}, {7, 2, 1}, {5, 6, 3}, {123, 4561, 60000}, {2, 1, 131000},
        };
        uint8_t *want = malloc(span);
        for (size_t n = 0; n < sizeof copies / sizeof copies[0]; ++n) {
            for (NSUInteger i = 0; i < span; ++i) dp[i] = pattern(i);
            memcpy(want, dp, span);
            memcpy(want + copies[n].dO, sp + copies[n].so, copies[n].size);
            const NSUInteger so = copies[n].so, dO = copies[n].dO, size = copies[n].size;
            const BOOL ran = run(q, ^(id<MTLBlitCommandEncoder> e) {
                [e copyFromBuffer:src sourceOffset:so toBuffer:dst destinationOffset:dO size:size];
            });
            NSUInteger wrong = 0;
            for (NSUInteger i = 0; i < span; ++i) wrong += dp[i] != want[i];
            check(ran && !wrong, [NSString stringWithFormat:@"copy %lu bytes from %lu to %lu (%lu wrong bytes)",
                                                            (unsigned long)copies[n].size, (unsigned long)copies[n].so,
                                                            (unsigned long)copies[n].dO, (unsigned long)wrong]);
        }

        printf("Private buffers and command buffer behaviour:\n");
        id<MTLBuffer> priv = [dev newBufferWithBytes:sp length:span options:MTLResourceStorageModePrivate];
        check(priv && priv.contents == NULL, @"private buffer has no CPU contents");
        for (NSUInteger i = 0; i < span; ++i) dp[i] = 0;
        __block BOOL handled = NO;
        id<MTLCommandBuffer> cb = [q commandBuffer];
        [cb addCompletedHandler:^(id<MTLCommandBuffer> c) { handled = c.status == MTLCommandBufferStatusCompleted; }];
        id<MTLBlitCommandEncoder> e = [cb blitCommandEncoder];
        [e copyFromBuffer:priv sourceOffset:0 toBuffer:dst destinationOffset:0 size:span];
        [e fillBuffer:dst range:NSMakeRange(10, 10) value:0xee];
        [e endEncoding];
        [cb commit];
        [cb waitUntilCompleted];
        memcpy(want, sp, span);
        memset(want + 10, 0xee, 10);
        check(cb.status == MTLCommandBufferStatusCompleted && !memcmp(dp, want, span),
              @"copy from a private buffer, then a fill, in one command buffer");
        check(handled, @"completed handler ran with status completed");

        printf("Compute, through MTLLibrary, MTLComputePipelineState and MTLComputeCommandEncoder:\n");
        @autoreleasepool {
            double t = now_s();
            id<MTLLibrary> lib = [dev newLibraryWithSource:kComputeSource options:nil error:&err];
            const double libS = now_s() - t;
            check(lib != nil, [NSString stringWithFormat:@"compile Metal source to AIR (%.0f ms)%s%s", libS * 1e3,
                                                         lib ? "" : ": ", lib ? "" : err.description.UTF8String]);
            NSMutableDictionary<NSString *, id<MTLComputePipelineState>> *pso = [NSMutableDictionary dictionary];
            for (NSString *name in @[ @"vadd", @"saxpy", @"grid2d", @"group_sum", @"count_odd", @"simd_ops", @"simd_matrix" ]) {
                id<MTLFunction> fn = [lib newFunctionWithName:name];
                NSError *perr = nil;
                t = now_s();
                id<MTLComputePipelineState> p = fn ? [dev newComputePipelineStateWithFunction:fn error:&perr] : nil;
                const double ps = now_s() - t;
                if (p) pso[name] = p;
                check(p != nil, [NSString stringWithFormat:@"pipeline %@ (%.0f ms, max %lu threads, %lu bytes threadgroup "
                                                           @"memory)%s%s",
                                                           name, ps * 1e3, (unsigned long)p.maxTotalThreadsPerThreadgroup,
                                                           (unsigned long)p.staticThreadgroupMemoryLength, p ? "" : ": ",
                                                           p ? "" : (perr ? perr.localizedDescription.UTF8String
                                                                          : "no function")]);
            }

            const uint32_t n = 100003;
            id<MTLBuffer> a = [dev newBufferWithLength:n * 4 options:MTLResourceStorageModeShared];
            id<MTLBuffer> b = [dev newBufferWithLength:n * 4 options:MTLResourceStorageModeShared];
            id<MTLBuffer> c = [dev newBufferWithLength:n * 4 options:MTLResourceStorageModeShared];
            float *af = a.contents, *bf = b.contents, *cf = c.contents;
            for (uint32_t i = 0; i < n; ++i) {
                af[i] = (float)i * 0.5f;
                bf[i] = (float)(n - i);
                cf[i] = -1.0f;
            }
            if (pso[@"vadd"]) {
                const BOOL ran = run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
                    [e setComputePipelineState:pso[@"vadd"]];
                    [e setBuffer:a offset:0 atIndex:0];
                    [e setBuffer:b offset:0 atIndex:1];
                    [e setBuffer:c offset:0 atIndex:2];
                    [e setBytes:&n length:4 atIndex:3];
                    [e dispatchThreads:MTLSizeMake(n, 1, 1) threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
                });
                NSUInteger wrong = 0;
                for (uint32_t i = 0; i < n; ++i) wrong += cf[i] != af[i] + bf[i];
                check(ran && !wrong, [NSString stringWithFormat:@"vadd, %u floats, dispatchThreads with a partial "
                                                                @"threadgroup (%lu wrong)", n, (unsigned long)wrong]);
            }
            if (pso[@"saxpy"]) {
                struct { float alpha; uint32_t n; } params = {2.5f, n};
                for (uint32_t i = 0; i < n; ++i) cf[i] = (float)(i % 97);
                const BOOL ran = run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
                    [e setComputePipelineState:pso[@"saxpy"]];
                    [e setBuffer:a offset:0 atIndex:0];
                    [e setBuffer:c offset:0 atIndex:1];
                    [e setBytes:&params length:sizeof params atIndex:2];
                    [e dispatchThreadgroups:MTLSizeMake((n + 127) / 128, 1, 1) threadsPerThreadgroup:MTLSizeMake(128, 1, 1)];
                });
                NSUInteger wrong = 0;
                for (uint32_t i = 0; i < n; ++i) wrong += cf[i] != 2.5f * af[i] + (float)(i % 97);
                check(ran && !wrong, [NSString stringWithFormat:@"saxpy with setBytes parameters, dispatchThreadgroups "
                                                                @"(%lu wrong)", (unsigned long)wrong]);
            }
            if (pso[@"vadd"] && pso[@"saxpy"]) {
                for (uint32_t i = 0; i < n; ++i) cf[i] = -1.0f;
                struct { float alpha; uint32_t n; } p1 = {3.0f, n}, p2 = {-0.5f, n};
                id<MTLCommandBuffer> cb = [q commandBuffer];
                id<MTLComputeCommandEncoder> e = [cb computeCommandEncoder];
                [e setComputePipelineState:pso[@"vadd"]];
                [e setBuffer:a offset:0 atIndex:0];
                [e setBuffer:b offset:0 atIndex:1];
                [e setBuffer:c offset:0 atIndex:2];
                [e setBytes:&n length:4 atIndex:3];
                [e dispatchThreads:MTLSizeMake(n, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
                [e setComputePipelineState:pso[@"saxpy"]];
                [e setBuffer:a offset:0 atIndex:0];
                [e setBuffer:c offset:0 atIndex:1];
                [e setBytes:&p1 length:sizeof p1 atIndex:2];
                [e dispatchThreads:MTLSizeMake(n, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
                [e setBytes:&p2 length:sizeof p2 atIndex:2];
                [e dispatchThreads:MTLSizeMake(n, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
                [e endEncoding];
                id<MTLBlitCommandEncoder> bl = [cb blitCommandEncoder];
                [bl fillBuffer:b range:NSMakeRange(0, 4096) value:0];
                [bl endEncoding];
                const double t0 = now_s();
                [cb commit];
                [cb waitUntilCompleted];
                const double dt = now_s() - t0;
                NSUInteger wrong = 0;
                for (uint32_t i = 0; i < n; ++i) {
                    const float bi = (float)(n - i);
                    const float want = -0.5f * af[i] + (3.0f * af[i] + (af[i] + bi));
                    wrong += cf[i] != want;
                }
                for (uint32_t i = 0; i < 1024; ++i) wrong += bf[i] != 0.0f;
                for (uint32_t i = 0; i < 1024; ++i) bf[i] = (float)(n - i);
                check(cb.status == MTLCommandBufferStatusCompleted && !wrong,
                      [NSString stringWithFormat:@"one command buffer: vadd, saxpy twice with different setBytes, then a "
                                                 @"fill (%lu wrong, %.1f ms)", (unsigned long)wrong, dt * 1e3]);
            }
            if (pso[@"vadd"]) {
                /* llama.cpp enqueues a command buffer first, then encodes into it */
                for (uint32_t i = 0; i < n; ++i) cf[i] = -1.0f;
                id<MTLCommandBuffer> cb = [q commandBufferWithUnretainedReferences];
                [cb enqueue];
                id<MTLComputeCommandEncoder> e = [cb computeCommandEncoderWithDispatchType:MTLDispatchTypeConcurrent];
                [e setComputePipelineState:pso[@"vadd"]];
                [e setBuffer:a offset:0 atIndex:0];
                [e setBuffer:b offset:0 atIndex:1];
                [e setBuffer:c offset:0 atIndex:2];
                [e setBytes:&n length:4 atIndex:3];
                [e dispatchThreads:MTLSizeMake(n, 1, 1) threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
                [e endEncoding];
                [cb commit];
                [cb waitUntilCompleted];
                NSUInteger wrong = e ? 0 : n;
                for (uint32_t i = 0; i < n; ++i) wrong += cf[i] != af[i] + bf[i];
                check(cb.status == MTLCommandBufferStatusCompleted && !wrong,
                      [NSString stringWithFormat:@"enqueue, then encode a concurrent compute encoder (%lu wrong)",
                                                 (unsigned long)wrong]);
            }
            if (pso[@"grid2d"]) {
                const uint32_t w = 100, h = 37;
                id<MTLBuffer> g = [dev newBufferWithLength:128 * 48 * 4 options:MTLResourceStorageModeShared];
                uint32_t *gp = g.contents;
                for (uint32_t i = 0; i < 128 * 48; ++i) gp[i] = 0xdeadbeef;
                const BOOL ran = run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
                    [e setComputePipelineState:pso[@"grid2d"]];
                    [e setBuffer:g offset:0 atIndex:0];
                    [e setBytes:&w length:4 atIndex:1];
                    [e dispatchThreads:MTLSizeMake(w, h, 1) threadsPerThreadgroup:MTLSizeMake(16, 16, 1)];
                });
                NSUInteger wrong = 0;
                for (uint32_t i = 0; i < 128 * 48; ++i) {
                    const uint32_t x = i % w, y = i / w;
                    wrong += gp[i] != (i < w * h ? x * 1000 + y : 0xdeadbeef);
                }
                check(ran && !wrong, [NSString stringWithFormat:@"grid2d, %ux%u threads in 16x16 threadgroups, nothing "
                                                                @"written outside the grid (%lu wrong)",
                                                                w, h, (unsigned long)wrong]);
            }
            if (pso[@"group_sum"]) {
                const uint32_t groups = 64;
                id<MTLBuffer> in = [dev newBufferWithLength:groups * 256 * 4 options:MTLResourceStorageModeShared];
                id<MTLBuffer> out = [dev newBufferWithLength:groups * 4 options:MTLResourceStorageModeShared];
                uint32_t *ip = in.contents, *op = out.contents;
                for (uint32_t i = 0; i < groups * 256; ++i) ip[i] = arc4random() & 0xffff;
                const BOOL ran = run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
                    [e setComputePipelineState:pso[@"group_sum"]];
                    [e setBuffer:in offset:0 atIndex:0];
                    [e setBuffer:out offset:0 atIndex:1];
                    [e dispatchThreadgroups:MTLSizeMake(groups, 1, 1) threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
                });
                NSUInteger wrong = 0;
                for (uint32_t gi = 0; gi < groups; ++gi) {
                    uint32_t sum = 0;
                    for (uint32_t i = 0; i < 256; ++i) sum += ip[gi * 256 + i];
                    wrong += op[gi] != sum;
                }
                check(ran && !wrong, [NSString stringWithFormat:@"group_sum, threadgroup memory and barriers, %u groups "
                                                                @"(%lu wrong)", groups, (unsigned long)wrong]);
            }
            if (pso[@"count_odd"]) {
                id<MTLBuffer> counter = [dev newBufferWithLength:4 options:MTLResourceStorageModeShared];
                *(uint32_t *)counter.contents = 7;
                uint32_t want = 7;
                for (uint32_t i = 0; i < n; ++i) want += ((uint32_t)bf[i]) & 1;
                const BOOL ran = run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
                    [e setComputePipelineState:pso[@"count_odd"]];
                    [e setBuffer:b offset:0 atIndex:0];
                    [e setBuffer:counter offset:0 atIndex:1];
                    [e setBytes:&n length:4 atIndex:2];
                    [e dispatchThreads:MTLSizeMake(n, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
                });
                const uint32_t got = *(uint32_t *)counter.contents;
                check(ran && got == want, [NSString stringWithFormat:@"count_odd, device atomics (%u, want %u)", got, want]);
            }
            if (pso[@"simd_ops"]) {
                const uint32_t tg = 128, total = 4 * tg;
                id<MTLBuffer> in = [dev newBufferWithLength:total * 4 options:MTLResourceStorageModeShared];
                id<MTLBuffer> out = [dev newBufferWithLength:total * 40 options:MTLResourceStorageModeShared];
                float *iv = in.contents;
                for (uint32_t i = 0; i < total; ++i) iv[i] = (float)((i * 7) % 13) - 3.0f;
                const BOOL ran = run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
                    [e setComputePipelineState:pso[@"simd_ops"]];
                    [e setBuffer:in offset:0 atIndex:0];
                    [e setBuffer:out offset:0 atIndex:1];
                    [e setThreadgroupMemoryLength:16 atIndex:0];
                    [e dispatchThreads:MTLSizeMake(total, 1, 1) threadsPerThreadgroup:MTLSizeMake(tg, 1, 1)];
                });
                const uint32_t *ov = out.contents;
                static const char *const kWhat[10] = {"simd_sum", "simd_max", "simd_shuffle_down", "simd_shuffle_xor",
                                                      "simd_broadcast", "simd_prefix_exclusive_sum", "simd_ballot",
                                                      "threadgroup buffer", "threads_per_simdgroup", "simdgroup ids"};
                NSUInteger wrong[10] = {0};
                for (uint32_t i = 0; i < total; ++i) {
                    const uint32_t l = i % tg, lane = l % 32, sg = l / 32, base = i - lane, g0 = i - l;
                    float sum = 0, mx = -1e30f, tot = 0;
                    for (uint32_t j = 0; j < 32; ++j) {
                        sum += iv[base + j];
                        if (iv[base + j] > mx) mx = iv[base + j];
                    }
                    for (uint32_t j = 0; j < tg; ++j) tot += iv[g0 + j];
                    union { float f; uint32_t u; } w[10];
                    w[0].f = sum; w[1].f = mx; w[2].f = iv[i + 1]; w[3].f = iv[base + (lane ^ 16)]; w[4].f = iv[base + 5];
                    w[5].u = lane * (lane - 1) / 2; w[6].u = 0xaaaaaaaau; w[7].f = tot; w[8].u = 32;
                    w[9].u = 4u | sg << 8 | lane << 16;
                    for (int k = 0; k < 10; ++k) {
                        if (k == 2 && lane == 31) continue; /* past the SIMD-group: not checked */
                        wrong[k] += ov[i * 10 + k] != w[k].u;
                    }
                }
                for (int k = 0; k < 10; ++k)
                    check(ran && !wrong[k], [NSString stringWithFormat:@"%s, 32-wide SIMD-groups in a 128-thread "
                                                                       @"threadgroup (%lu of %u wrong)", kWhat[k],
                                                                       (unsigned long)wrong[k], total]);
            }
            if (pso[@"simd_matrix"]) {
                /* two SIMD-groups, each with its own matrices; small integers, so every result is exact */
                id<MTLBuffer> ab = [dev newBufferWithLength:256 * 4 options:MTLResourceStorageModeShared];
                id<MTLBuffer> bb = [dev newBufferWithLength:128 * 2 options:MTLResourceStorageModeShared];
                id<MTLBuffer> ob = [dev newBufferWithLength:1024 * 4 options:MTLResourceStorageModeShared];
                float *av = ab.contents, *ov = ob.contents;
                __fp16 *bv = bb.contents;
                for (uint32_t i = 0; i < 256; ++i) av[i] = (float)((int)(arc4random() % 7) - 3);
                for (uint32_t i = 0; i < 128; ++i) bv[i] = (__fp16)((int)(arc4random() % 5) - 2);
                for (uint32_t i = 0; i < 1024; ++i) ov[i] = -1234.0f;
                const BOOL ran = run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
                    [e setComputePipelineState:pso[@"simd_matrix"]];
                    [e setBuffer:ab offset:0 atIndex:0];
                    [e setBuffer:bb offset:0 atIndex:1];
                    [e setBuffer:ob offset:0 atIndex:2];
                    [e setThreadgroupMemoryLength:256 atIndex:0];
                    [e dispatchThreadgroups:MTLSizeMake(1, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
                });
                static const char *const kWhat[5] = {
                    "load (device, origin, rows of 16) x half load (threadgroup) + filled, store",
                    "transposed load, multiply", "transposed store into rows of 16 (other columns untouched)",
                    "multiply by a diagonal matrix", "thread_elements() layout (Apple's)"};
                NSUInteger wrong[5] = {0};
                for (uint32_t sg = 0; sg < 2; ++sg) {
                    const float *A = av + sg * 128;   /* 8 rows x 16 columns */
                    const __fp16 *B = bv + sg * 64;
                    const float *o = ov + sg * 512;
                    float mc[64], md[64];
                    for (int r = 0; r < 8; ++r)
                        for (int c = 0; c < 8; ++c) {
                            float s = 0.5f;
                            for (int k = 0; k < 8; ++k) s += A[r * 16 + 8 + k] * (float)B[k * 8 + c];
                            mc[r * 8 + c] = s;
                        }
                    for (int r = 0; r < 8; ++r)
                        for (int c = 0; c < 8; ++c) {
                            float s = 0;
                            for (int k = 0; k < 8; ++k) s += A[k * 16 + r] * mc[k * 8 + c];
                            md[r * 8 + c] = s;
                        }
                    for (int i = 0; i < 64; ++i) {
                        const int r = i / 8, c = i % 8;
                        wrong[0] += o[i] != mc[i];
                        wrong[1] += o[64 + i] != md[i];
                        wrong[2] += o[128 + r * 16 + c] != md[c * 8 + r] || o[128 + r * 16 + 8 + c] != -1234.0f;
                        wrong[3] += o[256 + i] != 2.0f * mc[i];
                    }
                    for (int lane = 0; lane < 32; ++lane) {
                        const int r = ((lane >> 4) & 1) * 4 + ((lane >> 1) & 3);
                        const int c = ((lane >> 3) & 1) * 4 + (lane & 1) * 2;
                        wrong[4] += o[320 + lane * 2] != mc[r * 8 + c] || o[321 + lane * 2] != mc[r * 8 + c + 1];
                    }
                }
                for (int k = 0; k < 5; ++k)
                    check(ran && !wrong[k], [NSString stringWithFormat:@"simdgroup_matrix 8x8: %s (%lu wrong)",
                                                                       kWhat[k], (unsigned long)wrong[k]]);
            }
            {
                /* newBufferWithBytesNoCopy: odd lengths and an odd address, as llama.cpp's staging buffers */
                const NSUInteger len = 40003;
                uint8_t *srcMem = malloc(len + 16), *dstMem = malloc(len + 16);
                uint8_t *src = srcMem + 3, *dst = dstMem + 5;
                for (NSUInteger i = 0; i < len; ++i) src[i] = pattern(i + 11);
                memset(dst, 0xee, len);
                __block int freed = 0;
                BOOL ran = NO, contentsOk = NO;
                NSUInteger wrong = 0;
                @autoreleasepool { /* the command buffer holds the buffers until the pool drains */
                id<MTLBuffer> bs = [dev newBufferWithBytesNoCopy:src length:len options:MTLResourceStorageModeShared
                                                     deallocator:^(void *ptr, NSUInteger n) { (void)ptr; (void)n; ++freed; }];
                id<MTLBuffer> bd = [dev newBufferWithBytesNoCopy:dst length:len options:MTLResourceStorageModeShared
                                                     deallocator:nil];
                id<MTLBuffer> mid = [dev newBufferWithLength:len options:MTLResourceStorageModePrivate];
                ran = bs && bd && mid && run(q, ^(id<MTLBlitCommandEncoder> e) {
                    [e copyFromBuffer:bs sourceOffset:0 toBuffer:mid destinationOffset:0 size:len];
                    [e copyFromBuffer:mid sourceOffset:0 toBuffer:bd destinationOffset:0 size:len];
                });
                for (NSUInteger i = 0; i < len; ++i) wrong += dst[i] != src[i];
                contentsOk = bs.contents == src && bd.contents == dst;
                bs = nil;
                bd = nil;
                mid = nil;
                }
                check(ran && !wrong && contentsOk && freed == 1,
                      [NSString stringWithFormat:@"newBufferWithBytesNoCopy: %lu bytes at an odd address through a "
                                                 @"private buffer and back (%lu wrong, deallocator ran %d times)",
                                                 (unsigned long)len, (unsigned long)wrong, freed]);
                free(srcMem);
                free(dstMem);
            }
            if (pso[@"vadd"]) {
                const uint32_t big = 8u << 20;
                id<MTLBuffer> x = [dev newBufferWithLength:big * 4 options:MTLResourceStorageModePrivate];
                id<MTLBuffer> y = [dev newBufferWithLength:big * 4 options:MTLResourceStorageModePrivate];
                id<MTLBuffer> z = [dev newBufferWithLength:big * 4 options:MTLResourceStorageModePrivate];
                if (x && y && z) {
                    t = now_s();
                    run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
                        [e setComputePipelineState:pso[@"vadd"]];
                        [e setBuffer:x offset:0 atIndex:0];
                        [e setBuffer:y offset:0 atIndex:1];
                        [e setBuffer:z offset:0 atIndex:2];
                        [e setBytes:&big length:4 atIndex:3];
                        [e dispatchThreads:MTLSizeMake(big, 1, 1) threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
                    });
                    const double s = now_s() - t;
                    printf("  vadd of 8M floats in VRAM: %.2f ms (%.1f GB/s of loads and stores)\n", s * 1e3,
                           3.0 * 4 * big / s / 1e9);
                }
            }
            printf("VRAM beyond the CPU's 256 MiB aperture (%llu MiB in all):\n",
                   (unsigned long long)(dev.recommendedMaxWorkingSetSize >> 20));
            @autoreleasepool {
                /* 1 GiB of private buffers: more than the aperture holds */
                const NSUInteger quarter = 256u << 20, len = 40u << 20, at = (200u << 20) + 3;
                NSMutableArray<id<MTLBuffer>> *huge = [NSMutableArray array];
                for (int i = 0; i < 4; ++i) {
                    id<MTLBuffer> h = [dev newBufferWithLength:quarter options:MTLResourceStorageModePrivate];
                    if (h) [huge addObject:h];
                }
                check(huge.count == 4, [NSString stringWithFormat:@"allocate 4 private buffers of 256 MiB (got %lu)",
                                                                  (unsigned long)huge.count]);
                uint8_t *pat = malloc(len);
                for (NSUInteger i = 0; i < len; ++i) pat[i] = pattern(i * 13 + 5);
                t = now_s();
                id<MTLBuffer> src = [dev newBufferWithBytes:pat length:len options:MTLResourceStorageModePrivate];
                const double upS = now_s() - t;
                id<MTLBuffer> out = [dev newBufferWithLength:len options:MTLResourceStorageModeShared];
                if (huge.count == 4 && src && out) {
                    memset(out.contents, 0, len);
                    t = now_s();
                    const BOOL ran = run(q, ^(id<MTLBlitCommandEncoder> e) {
                        [e fillBuffer:huge[3] range:NSMakeRange(0, quarter) value:0x6b];
                        [e copyFromBuffer:src sourceOffset:0 toBuffer:huge[3] destinationOffset:at size:len];
                        [e copyFromBuffer:huge[3] sourceOffset:at toBuffer:out destinationOffset:0 size:len];
                    });
                    const double rtS = now_s() - t;
                    check(ran && !memcmp(out.contents, pat, len),
                          [NSString stringWithFormat:@"40 MiB uploaded to a private buffer, copied to an odd offset "
                                                     @"200 MiB into the 4th 256 MiB buffer and back to a shared buffer "
                                                     @"(upload %.0f MB/s, fill + copies + readback %.0f ms)",
                                                     len / upS / 1e6, rtS * 1e3]);
                } else {
                    check(NO, @"allocate the 40 MiB buffers");
                }
                free(pat);
                /* read-only client memory, as llama.cpp's mmap'd model file */
                const NSUInteger roLen = 20u << 20;
                uint8_t *ro = mmap(NULL, roLen, PROT_READ | PROT_WRITE, MAP_ANON | MAP_PRIVATE, -1, 0);
                if (ro != MAP_FAILED) {
                    for (NSUInteger i = 0; i < roLen; ++i) ro[i] = pattern(i * 3 + 1);
                    mprotect(ro, roLen, PROT_READ);
                    id<MTLBuffer> rb = [dev newBufferWithBytesNoCopy:ro length:roLen options:MTLResourceStorageModeShared
                                                         deallocator:nil];
                    id<MTLBuffer> back = [dev newBufferWithLength:roLen options:MTLResourceStorageModeShared];
                    memset(back.contents, 0, roLen);
                    const BOOL ran = rb && back && huge.count == 4 && run(q, ^(id<MTLBlitCommandEncoder> e) {
                        [e copyFromBuffer:rb sourceOffset:0 toBuffer:huge[1] destinationOffset:4096 size:roLen];
                        [e copyFromBuffer:huge[1] sourceOffset:4096 toBuffer:back destinationOffset:0 size:roLen];
                    });
                    check(ran && !memcmp(back.contents, ro, roLen),
                          @"read-only newBufferWithBytesNoCopy: memory (20 MiB) through a private buffer and back");
                    rb = nil;
                    back = nil;
                    munmap(ro, roLen);
                }
            }
            if (pso[@"vadd"]) {
                /* shared buffers larger than 32 MiB live above the aperture too */
                const uint32_t m = 12u << 20; /* 48 MiB per buffer */
                id<MTLBuffer> a2 = [dev newBufferWithLength:m * 4 options:MTLResourceStorageModeShared];
                id<MTLBuffer> b2 = [dev newBufferWithLength:m * 4 options:MTLResourceStorageModeShared];
                id<MTLBuffer> c2 = [dev newBufferWithLength:m * 4 options:MTLResourceStorageModeShared];
                if (a2 && b2 && c2) {
                    float *x = a2.contents, *y = b2.contents, *z = c2.contents;
                    for (uint32_t i = 0; i < m; ++i) {
                        x[i] = (float)(i & 0xffff);
                        y[i] = (float)(i >> 16);
                        z[i] = -1.0f;
                    }
                    t = now_s();
                    const BOOL ran = run_compute(q, ^(id<MTLComputeCommandEncoder> e) {
                        [e setComputePipelineState:pso[@"vadd"]];
                        [e setBuffer:a2 offset:0 atIndex:0];
                        [e setBuffer:b2 offset:0 atIndex:1];
                        [e setBuffer:c2 offset:0 atIndex:2];
                        [e setBytes:&m length:4 atIndex:3];
                        [e dispatchThreads:MTLSizeMake(m, 1, 1) threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
                    });
                    const double s = now_s() - t;
                    NSUInteger wrong = 0;
                    for (uint32_t i = 0; i < m; ++i) wrong += z[i] != x[i] + y[i];
                    check(ran && !wrong, [NSString stringWithFormat:@"vadd on three 48 MiB shared buffers, uploaded "
                                                                    @"and read back through staging (%lu wrong, %.0f ms)",
                                                                    (unsigned long)wrong, s * 1e3]);
                } else {
                    check(NO, @"allocate three 48 MiB shared buffers");
                }
            }
            id<MTLFunction> tex = [lib newFunctionWithName:@"uses_texture"];
            NSError *perr = nil;
            id<MTLComputePipelineState> bad = tex ? [dev newComputePipelineStateWithFunction:tex error:&perr] : nil;
            check(tex && !bad && perr, [NSString stringWithFormat:@"a kernel with a texture is refused with an error (%s)",
                                                                  perr ? perr.localizedDescription.UTF8String : "none"]);
        }

        printf("Throughput (includes moving host copies over PCIe):\n");
        const NSUInteger big = 64u << 20;
        id<MTLBuffer> a = [dev newBufferWithLength:big options:MTLResourceStorageModePrivate];
        id<MTLBuffer> b = [dev newBufferWithLength:big options:MTLResourceStorageModePrivate];
        if (a && b) {
            double t = now_s();
            run(q, ^(id<MTLBlitCommandEncoder> x) { [x fillBuffer:a range:NSMakeRange(0, big) value:0x5a]; });
            const double fillS = now_s() - t;
            t = now_s();
            run(q, ^(id<MTLBlitCommandEncoder> x) {
                [x copyFromBuffer:a sourceOffset:0 toBuffer:b destinationOffset:0 size:big];
            });
            const double copyS = now_s() - t;
            printf("  fill 64 MiB of VRAM: %.2f ms (%.0f MB/s); copy 64 MiB VRAM to VRAM: %.2f ms (%.0f MB/s)\n",
                   fillS * 1e3, big / fillS / 1e6, copyS * 1e3, big / copyS / 1e6);
        } else {
            check(NO, @"allocate two 64 MiB private buffers");
        }
        free(want);
        if (failures)
            printf("\nRESULT: %d check(s) failed\n", failures);
        else
            printf("\nRESULT: all checks passed, Metal blits and compute kernels ran on the %s.\n", dev.name.UTF8String);
        return failures ? 1 : 0;
    }
}

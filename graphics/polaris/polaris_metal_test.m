/*
 * polaris-metal-test: loads PectinPolaris.bundle, creates its Metal device
 * on PectinPolarisAccelerator and checks buffers, command queues and blits
 * through the ordinary Metal API. Runs as any user once
 * `sudo pectin-amdgpu gfx-init` has started the GPU.
 *
 *   polaris-metal-test [path/to/PectinPolaris.bundle]
 *   polaris-metal-test --system    (the device Metal itself lists)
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

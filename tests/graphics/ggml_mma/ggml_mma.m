// SPDX-License-Identifier: MIT
// ggml_mma <ggml_mma.metal> [device name]: ggml's few-row matrix kernels, as they are ("simdgroup_matrix") and with
// the 8x8 matrices emulated ("emulated"). All inputs are small integers, so a right result equals the CPU's exactly.
// clang -fobjc-arc -framework Foundation -framework Metal ggml_mma.m -o ggml_mma
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>

typedef struct {
    int32_t ne00, ne01, ne02; uint64_t nb00, nb01, nb02, nb03;
    int32_t ne10, ne11, ne12; uint64_t nb10, nb11, nb12, nb13;
    int32_t ne0, ne1; int16_t r2, r3;
} kargs;
enum { COLS = 128, ROWS = 61, VECS = 13, BLOCKS = COLS / 32 };

static uint32_t seed;
static uint32_t rnd(void) { seed = seed * 1664525u + 1013904223u; return seed >> 16; }
static uint32_t fnv(const void *p, size_t n) { uint32_t v = 2166136261u; const uint8_t *c = p; while (n--) v = (v ^ *c++) * 16777619u; return v; }

int main(int argc, char **argv) { @autoreleasepool {
    setbuf(stdout, 0);
    if (argc < 2) { fprintf(stderr, "usage: ggml_mma ggml_mma.metal [device name]\n"); return 2; }
    id<MTLDevice> dev = argc > 2 ? nil : MTLCreateSystemDefaultDevice();
    if (argc > 2) for (id<MTLDevice> d in MTLCopyAllDevices()) if ([d.name containsString:@(argv[2])]) { dev = d; break; }
    if (!dev) { printf("no such Metal device\n"); return 1; }
    printf("device: %s\n", dev.name.UTF8String);
    NSError *e = nil; int bad = 0;
    NSString *src = [NSString stringWithContentsOfFile:@(argv[1]) encoding:NSUTF8StringEncoding error:&e];
    if (!src) { printf("%s\n", e.localizedDescription.UTF8String); return 1; }
    id<MTLCommandQueue> queue = [dev newCommandQueue];
    const struct { const char *name; int bits, nt, rt; } tests[] = {
        {"kernel_mul_mv_mma_q4_0_f32_nt1_rt1", 4, 1, 1}, {"kernel_mul_mv_mma_q4_0_f32_nt4_rt2", 4, 4, 2}, {"kernel_mul_mv_mma_q8_0_f32_nt4_rt1", 8, 4, 1}};
    for (int emulate = 1; emulate >= 0; emulate--) {
        const char *mode = emulate ? "emulated" : "simdgroup_matrix";
        MTLCompileOptions *o = [MTLCompileOptions new];
        o.preprocessorMacros = @{@"MMA_EMULATE" : emulate ? @"1" : @"0"};
        id<MTLLibrary> lib = [dev newLibraryWithSource:src options:o error:&e];
        if (!lib) { printf("%s: no library: %s\n", mode, e.localizedDescription.UTF8String); bad = 1; continue; }
        for (int t = 0; t < 3; t++) {
            const int block = 2 + tests[t].bits * 4; /* half d, then 32 weights */
            id<MTLBuffer> a = [dev newBufferWithLength:ROWS * BLOCKS * block options:0], b = [dev newBufferWithLength:VECS * COLS * 4 options:0];
            id<MTLBuffer> r = [dev newBufferWithLength:VECS * ROWS * 4 options:0], res = [dev newBufferWithLength:VECS * ROWS * 4 options:0];
            static float w[ROWS][COLS], want[VECS][ROWS]; float *x = b.contents; seed = 12345;
            for (int i = 0; i < ROWS; i++) for (int k = 0; k < BLOCKS; k++) {
                uint8_t *p = (uint8_t *)a.contents + (i * BLOCKS + k) * block;
                const uint16_t half = 0x3800 + 0x400 * (rnd() % 4); memcpy(p, &half, 2); /* d = 0.5, 1, 2 or 4 */
                const float d = 0.5f * (1 << ((half - 0x3800) >> 10));
                for (int j = 0; j < block - 2; j++) {
                    const uint8_t q = p[2 + j] = (uint8_t)rnd();
                    if (tests[t].bits == 8) w[i][k * 32 + j] = d * (int8_t)q;
                    else { w[i][k * 32 + j] = d * ((q & 15) - 8); w[i][k * 32 + j + 16] = d * ((q >> 4) - 8); }
                }
            }
            for (int i = 0; i < VECS * COLS; i++) x[i] = (int)(rnd() % 17) - 8;
            for (int v = 0; v < VECS; v++) for (int i = 0; i < ROWS; i++) {
                float s = 0; for (int k = 0; k < COLS; k++) s += w[i][k] * x[v * COLS + k];
                want[v][i] = s; ((float *)r.contents)[v * ROWS + i] = -12345;
            }
            int16_t one16 = 1; int32_t ne00 = COLS; bool no = false;
            MTLFunctionConstantValues *fc = [MTLFunctionConstantValues new];
            for (int i = 0; i < 4; i++) [fc setConstantValue:&one16 type:MTLDataTypeShort atIndex:2300 + i]; /* nsg, ne12, r2, r3 */
            [fc setConstantValue:&ne00 type:MTLDataTypeInt atIndex:2304]; [fc setConstantValue:&no type:MTLDataTypeBool atIndex:2305];
            e = nil;
            id<MTLFunction> f = [lib newFunctionWithName:[@(tests[t].name) stringByAppendingString:emulate ? @"_emulated" : @""] constantValues:fc error:&e];
            id<MTLComputePipelineState> p = f ? [dev newComputePipelineStateWithFunction:f error:&e] : nil;
            if (!p) { printf("%s %s: no pipeline: %s\n", mode, tests[t].name, e.localizedDescription.UTF8String); bad = 1; continue; }
            if (!emulate && p.threadExecutionWidth != 32) { printf("%s %s: builds, not run (SIMD width %lu, needs 32)\n", mode, tests[t].name, (unsigned long)p.threadExecutionWidth); continue; }
            const kargs k = {COLS, ROWS, 1, block, BLOCKS * block, ROWS * BLOCKS * block, ROWS * BLOCKS * block,
                             COLS, VECS, 1, 4, COLS * 4, VECS * COLS * 4, VECS * COLS * 4, ROWS, VECS, 1, 1};
            id<MTLCommandBuffer> cb = [queue commandBuffer]; id<MTLComputeCommandEncoder> c = [cb computeCommandEncoder];
            [c setComputePipelineState:p]; [c setBytes:&k length:sizeof k atIndex:0];
            [c setBuffer:a offset:0 atIndex:1]; [c setBuffer:b offset:0 atIndex:2]; [c setBuffer:r offset:0 atIndex:3]; [c setBuffer:res offset:0 atIndex:4];
            [c setThreadgroupMemoryLength:tests[t].nt * tests[t].rt * 64 * 4 atIndex:0];
            if (emulate) [c setThreadgroupMemoryLength:128 * 4 atIndex:1];
            [c dispatchThreadgroups:MTLSizeMake((ROWS + 8 * tests[t].nt - 1) / (8 * tests[t].nt), (VECS + 8 * tests[t].rt - 1) / (8 * tests[t].rt), 1) threadsPerThreadgroup:MTLSizeMake(32, 1, 1)];
            [c endEncoding]; [cb commit]; [cb waitUntilCompleted];
            const float *got = r.contents; int wrong = 0;
            for (int i = 0; i < VECS * ROWS; i++) wrong += got[i] != ((float *)want)[i];
            if (cb.error || wrong) bad = 1;
            printf("%s %s: %s, %d of %d wrong, %08x (CPU %08x) %s\n", mode, tests[t].name, wrong || cb.error ? "FAIL" : "OK", wrong, VECS * ROWS,
                   fnv(got, sizeof want), fnv(want, sizeof want), cb.error ? cb.error.localizedDescription.UTF8String : "");
        }
    }
    return bad;
} }

// SPDX-License-Identifier: GPL-3.0-or-later
// Visibility results: exact counts, and no GPU error in the passes after one whose last draw was counted.
// clang -fobjc-arc -framework Foundation -framework Metal visibility.m -o visibility
// ./visibility [part of the GPU's name] [rounds, default 300]
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>

enum { TestSize = 256 };

static NSString *const source = @"#include <metal_stdlib>\n"
"using namespace metal;\n"
"vertex float4 v(uint i [[vertex_id]], constant float4 &r [[buffer(0)]]) {\n"
"    return float4(i & 1 ? r.z : r.x, i & 2 ? r.w : r.y, 0.5, 1); }\n"
"fragment float4 f() { return float4(0, 1, 0, 1); }\n";

typedef struct { float x0, y0, x1, y1; } TestRect;

int main(int argc, char **argv) { @autoreleasepool {
    id<MTLDevice> device = nil;
    for (id<MTLDevice> d in MTLCopyAllDevices())
        if (!device && (argc < 2 || [d.name containsString:@(argv[1])])) device = d;
    if (!device) { puts("no such GPU"); return 2; }
    puts(device.name.UTF8String);
    const int rounds = argc > 2 ? atoi(argv[2]) : 300;
    NSError *error = nil;
    id<MTLLibrary> library = [device newLibraryWithSource:source options:nil error:&error];
    MTLRenderPipelineDescriptor *pd = [MTLRenderPipelineDescriptor new];
    pd.vertexFunction = [library newFunctionWithName:@"v"];
    pd.fragmentFunction = [library newFunctionWithName:@"f"];
    pd.colorAttachments[0].pixelFormat = MTLPixelFormatBGRA8Unorm;
    id<MTLRenderPipelineState> pipeline = pd.vertexFunction ? [device newRenderPipelineStateWithDescriptor:pd error:&error] : nil;
    if (!pipeline) { printf("FAILED: %s\n", error.localizedDescription.UTF8String); return 1; }
    MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm
                                                                                  width:TestSize height:TestSize mipmapped:NO];
    td.usage = MTLTextureUsageRenderTarget;
    id<MTLTexture> target = [device newTextureWithDescriptor:td];
    id<MTLCommandQueue> queue = [device newCommandQueue];
    id<MTLBuffer> results = [device newBufferWithLength:64 options:MTLResourceStorageModeShared];

    const TestRect all = { -1, -1, 1, 1 }, left = { -1, -1, 0, 1 }, corner = { -1, -1, -0.75, -0.75 };
    // Each pass: up to three draws, and the result offset each one counts at (-1: not counted).
    const struct { const char *name; int draws; TestRect r[3]; int at[3]; uint64_t want[3]; } passes[] = {
        { "last draw counted", 1, { all }, { 0 }, { 65536, 77, 77 } },
        { "clear only", 0, { all }, { -1 }, { 77, 77, 77 } },
        { "counted, then others not counted", 2, { all, corner }, { 0, -1 }, { 65536, 77, 77 } },
        { "not counted", 1, { all }, { -1 }, { 77, 77, 77 } },
        { "corner counted, then all not counted", 2, { corner, all }, { 8, -1 }, { 77, 1024, 77 } },
        { "three counters", 3, { left, corner, all }, { 0, 8, 16 }, { 32768, 1024, 65536 } },
        { "one counter for two draws", 3, { left, corner, all }, { 16, 16, -1 }, { 77, 77, 32768 + 1024 } },
        { "small, counted in no pixel", 1, { { 2, 2, 3, 3 } }, { 8 }, { 77, 0, 77 } },
    };
    int errors = 0, wrong = 0, total = 0;
    for (int round = 0; round < rounds; ++round)
        for (size_t p = 0; p < sizeof(passes) / sizeof(*passes); ++p) @autoreleasepool {
            uint64_t *out = results.contents;
            for (int k = 0; k < 3; ++k) out[k] = 77;
            id<MTLCommandBuffer> command = [queue commandBuffer];
            MTLRenderPassDescriptor *rp = [MTLRenderPassDescriptor renderPassDescriptor];
            rp.colorAttachments[0].texture = target;
            rp.colorAttachments[0].loadAction = MTLLoadActionClear;
            rp.colorAttachments[0].storeAction = MTLStoreActionStore;
            rp.visibilityResultBuffer = results;
            id<MTLRenderCommandEncoder> encoder = [command renderCommandEncoderWithDescriptor:rp];
            [encoder setRenderPipelineState:pipeline];
            for (int k = 0; k < passes[p].draws; ++k) {
                const int at = passes[p].at[k];
                if (!k || at != passes[p].at[k - 1])   // Metal wants each offset set once per pass
                    [encoder setVisibilityResultMode:at < 0 ? MTLVisibilityResultModeDisabled : MTLVisibilityResultModeCounting
                                              offset:at < 0 ? 0 : at];
                [encoder setVertexBytes:&passes[p].r[k] length:sizeof(TestRect) atIndex:0];
                [encoder drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4];
            }
            [encoder endEncoding];
            [command commit];
            [command waitUntilCompleted];
            ++total;
            if (command.error) {
                if (errors++ < 5)
                    printf("round %d, %s: %s\n", round, passes[p].name, command.error.localizedDescription.UTF8String);
                continue;
            }
            for (int k = 0; k < 3; ++k)
                if (out[k] != passes[p].want[k] && wrong++ < 10)
                    printf("round %d, %s: result %d is %llu, expected %llu\n", round, passes[p].name, k, out[k], passes[p].want[k]);
        }
    printf("%s: %d of %d passes failed, %d results wrong\n", errors || wrong ? "FAILED" : "PASSED", errors, total, wrong);
    return errors || wrong ? 1 : 0;
}}

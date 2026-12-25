// Constants at the end of a buffer and just past it, where Apple's GPUs read 0. V3D also fetches the next word, so the
// page behind the buffer must be mapped. Every second buffer is freed first, which leaves nothing behind the others.
// clang -fobjc-arc -framework Foundation -framework Metal prefetch.m -o prefetch
// ./prefetch [part of the GPU's name]
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>

enum { Bytes = 256 * 1024, Buffers = 64 };

static NSString *const source = @"#include <metal_stdlib>\n"
"using namespace metal;\n"
"kernel void run(constant uint4 *in [[buffer(0)]], device uint4 *out [[buffer(1)]],\n"
"                uint i [[thread_position_in_grid]]) { out[i] = in[16383] + in[16384] + i; }\n";

int main(int argc, char **argv) { @autoreleasepool {
    id<MTLDevice> device = nil;
    for (id<MTLDevice> d in MTLCopyAllDevices())
        if (!device && (argc < 2 || [d.name containsString:@(argv[1])])) device = d;
    if (!device) { puts("no such GPU"); return 2; }
    puts(device.name.UTF8String);
    NSError *error = nil;
    id<MTLLibrary> library = [device newLibraryWithSource:source options:nil error:&error];
    id<MTLFunction> function = [library newFunctionWithName:@"run"];
    id<MTLComputePipelineState> pipeline = function ? [device newComputePipelineStateWithFunction:function error:&error] : nil;
    if (!pipeline) { printf("FAILED: %s\n", error.localizedDescription.UTF8String); return 1; }

    id<MTLCommandQueue> queue = [device newCommandQueue];
    id<MTLBuffer> out = [device newBufferWithLength:256 options:0];
    id<MTLBuffer> in[Buffers];
    for (int i = 0; i < Buffers; ++i) in[i] = [device newBufferWithLength:Bytes options:0];
    for (int i = 1; i < Buffers; i += 2) in[i] = nil;

    int failed = 0, wrong = 0;
    for (int i = 0; i < Buffers; i += 2) @autoreleasepool {
        uint32_t *last = (uint32_t *)in[i].contents + Bytes / 4 - 4;
        for (int k = 0; k < 4; ++k) last[k] = 1000 * i + k;
        memset(out.contents, 0, 256);
        id<MTLCommandBuffer> command = [queue commandBuffer];
        id<MTLComputeCommandEncoder> encoder = [command computeCommandEncoder];
        [encoder setComputePipelineState:pipeline];
        [encoder setBuffer:in[i] offset:0 atIndex:0];
        [encoder setBuffer:out offset:0 atIndex:1];
        [encoder dispatchThreads:MTLSizeMake(16, 1, 1) threadsPerThreadgroup:MTLSizeMake(16, 1, 1)];
        [encoder endEncoding];
        [command commit];
        [command waitUntilCompleted];
        if (command.error && !failed++) printf("error: %s\n", command.error.localizedDescription.UTF8String);
        const uint32_t *result = out.contents;
        for (int k = 0; k < 64; ++k) wrong += result[k] != (uint32_t)(1000 * i + k % 4 + k / 4);
    }
    printf("%s: %d of %d jobs failed, %d values wrong\n", failed || wrong ? "FAILED" : "PASSED", failed, Buffers / 2, wrong);
    return failed || wrong ? 1 : 0;
}}

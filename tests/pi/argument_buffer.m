// Argument buffers on V3D: constants, buffers, textures and a sampler that a kernel reads through Metal's
// argument encoder, from the second of two records.
// clang -fobjc-arc -framework Foundation -framework Metal argument_buffer.m -o argument_buffer
// ./argument_buffer [part of the GPU's name]
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>

static NSString *const source = @"#include <metal_stdlib>\n"
"using namespace metal;\n"
"struct Item { float4 value; };\n"
"struct Scene { float scale [[id(1)]]; constant Item *items [[id(11)]]; device float4 *out [[id(12)]];\n"
"  float3 tint [[id(30)]]; sampler s [[id(200)]]; array<texture2d<float>, 2> textures [[id(210)]]; };\n"
"kernel void run(constant Scene &scene [[buffer(0)]], uint i [[thread_position_in_grid]]) {\n"
"  float4 color = scene.textures[0].sample(scene.s, float2(0.5), level(0)) + scene.textures[1].read(uint2(0));\n"
"  scene.out[i] = scene.items[i].value * scene.scale + color * float4(scene.tint, 1); }\n";

static id<MTLTexture> texture(id<MTLDevice> device, uint8_t r, uint8_t g) {
    MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm width:4 height:4 mipmapped:NO];
    id<MTLTexture> t = [device newTextureWithDescriptor:d];
    uint8_t pixels[16][4];
    for (int i = 0; i < 16; ++i) memcpy(pixels[i], (uint8_t[]){r, g, 0, 255}, 4);
    [t replaceRegion:MTLRegionMake2D(0, 0, 4, 4) mipmapLevel:0 withBytes:pixels bytesPerRow:16];
    return t;
}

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

    enum { Count = 64 };
    id<MTLBuffer> items = [device newBufferWithLength:16 + Count * 16 options:0], out = [device newBufferWithLength:Count * 16 options:0];
    float *item = (float *)items.contents + 4, *result = out.contents;
    for (int i = 0; i < Count * 4; ++i) item[i] = i;
    id<MTLTexture> red = texture(device, 255, 0), green = texture(device, 0, 255);
    MTLSamplerDescriptor *sd = [MTLSamplerDescriptor new];
    sd.supportArgumentBuffers = YES;
    id<MTLSamplerState> sampler = [device newSamplerStateWithDescriptor:sd];

    id<MTLArgumentEncoder> arguments = [function newArgumentEncoderWithBufferIndex:0];
    const NSUInteger size = arguments.encodedLength;
    printf("record: %lu bytes, align %lu\n", (unsigned long)size, (unsigned long)arguments.alignment);
    id<MTLBuffer> records = [device newBufferWithLength:size * 2 options:0];
    [arguments setArgumentBuffer:records startOffset:0 arrayElement:1];
    *(float *)[arguments constantDataAtIndex:1] = 2;
    memcpy([arguments constantDataAtIndex:30], (float[]){0.5f, 0.25f, 1}, 12);
    [arguments setBuffer:items offset:16 atIndex:11];
    [arguments setBuffer:out offset:0 atIndex:12];
    [arguments setSamplerState:sampler atIndex:200];
    [arguments setTexture:red atIndex:210];
    [arguments setTexture:green atIndex:211];

    id<MTLCommandBuffer> command = [[device newCommandQueue] commandBuffer];
    id<MTLComputeCommandEncoder> encoder = [command computeCommandEncoder];
    [encoder setComputePipelineState:pipeline];
    [encoder setBuffer:records offset:size atIndex:0];
    [encoder useResource:items usage:MTLResourceUsageRead];
    [encoder useResource:out usage:MTLResourceUsageWrite];
    [encoder useResource:red usage:MTLResourceUsageRead];
    [encoder useResource:green usage:MTLResourceUsageRead];
    [encoder dispatchThreads:MTLSizeMake(Count, 1, 1) threadsPerThreadgroup:MTLSizeMake(16, 1, 1)];
    [encoder endEncoding];
    [command commit];
    [command waitUntilCompleted];
    if (command.error) printf("error: %s\n", command.error.localizedDescription.UTF8String);

    const float color[] = {0.5f, 0.25f, 0, 2};
    int wrong = 0;
    for (int i = 0; i < Count * 4; ++i)
        if (result[i] != item[i] * 2 + color[i % 4] && ++wrong <= 4) printf("%d: %g, want %g\n", i, result[i], item[i] * 2 + color[i % 4]);
    printf("%s: %d of %d values wrong\n", wrong || command.error ? "FAILED" : "PASSED", wrong, Count * 4);
    return wrong || command.error ? 1 : 0;
}}

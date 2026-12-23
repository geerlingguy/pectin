// Host test: the driver's argument encoders put every field where the shader reads it. Metal makes them for a
// function from its AIR, so the test gives Apple's functions the driver's device, and compares with Apple's encoders.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <objc/runtime.h>
#include <dlfcn.h>

#pragma clang diagnostic ignored "-Wdeprecated-declarations"
static int fails = 0;
#define CHECK(c, ...) do { if (c) printf("ok   " __VA_ARGS__); else { printf("FAIL " __VA_ARGS__); ++fails; } printf("\n"); } while (0)

static NSString *const source = @"#include <metal_stdlib>\n"
"using namespace metal;\n"
"struct Light { float4 color; };\n"
"struct Wrapper { texture2d<half> storage [[id(0)]]; };\n"
"struct Pair { ushort offset [[id(0)]]; ushort count [[id(1)]]; };\n"
"struct Scene { float dt [[id(0)]]; float time [[id(1)]]; constant Light *lights [[id(11)]];\n"
"  texturecube<half> irradiance [[id(20)]]; float3 axis [[id(30)]]; bool on [[id(31)]]; Pair slice [[id(40)]];\n"
"  array<float, 3> weights [[id(50)]]; sampler s [[id(200)]]; Wrapper wrapped [[id(201)]];\n"
"  array<texture2d<float>, 3> list [[id(210)]]; float4x4 matrix [[id(220)]]; };\n"
"struct Small { half opacity [[id(530)]]; float3 pivot [[id(533)]]; };\n"
"kernel void encoders(constant Scene &scene [[buffer(0)]], device float *plain [[buffer(1)]], constant Small &small [[buffer(3)]]) {\n"
"  plain[0] = scene.time + small.opacity; }\n";

// The driver's device behind a function that Apple's device made
static id<MTLFunction> moved(id<MTLFunction> f, id dev) {
    Ivar device = class_getInstanceVariable(object_getClass(f), "_device");
    if (device) object_setIvar(f, device, (__bridge id)CFBridgingRetain(dev));
    return device && (id)f.device == dev ? f : nil;
}

int main(int argc, char **argv) { setbuf(stdout, NULL); @autoreleasepool {
    if (argc < 2 || !dlopen(argv[1], RTLD_NOW)) { printf("dlopen failed: %s\n", dlerror()); return 2; }
    Class cls = objc_getClass(PECTIN_DEVICE_CLASS);
    id<MTLDevice> dev = (__bridge id)CFBridgingRetain(class_createInstance(cls, 0)), apple = MTLCreateSystemDefaultDevice();
    NSError *e = nil;
    id<MTLLibrary> lib = [apple newLibraryWithSource:source options:nil error:&e];
    CHECK(lib != nil, "shaders compile (%s)", e.localizedDescription.UTF8String ?: "no error");
    if (!lib) return 1;
    // Metal can return one object for both, so they come from two libraries
    id<MTLLibrary> other = [apple newLibraryWithSource:[source stringByAppendingString:@"kernel void other() {}\n"] options:nil error:&e];
    id<MTLFunction> theirs = [lib newFunctionWithName:@"encoders"], ours = moved([other newFunctionWithName:@"encoders"], dev);
    CHECK(ours != nil && theirs.device != ours.device, "a function of the driver's device");
    if (!ours) return 1;
    // Constants are compared with Apple's encoder. The others are where Metal's reflection of the function has them.
    const struct { NSUInteger buffer; struct { int id; long offset; } fields[20]; } tables[] = {
        {0, {{0, -1}, {1, -1}, {11, 8}, {20, 16}, {30, -1}, {31, -1}, {40, -1}, {41, -1}, {50, -1}, {51, -1}, {52, -1},
             {200, 72}, {201, 80}, {210, 88}, {211, 96}, {212, 104}, {220, -1}, {-1, 0}}},
        {3, {{530, -1}, {533, -1}, {-1, 0}}},
    };
    id<MTLBuffer> room = [apple newBufferWithLength:4096 options:0], mine = [dev newBufferWithLength:4096 options:0];
    for (int t = 0; t < 2; ++t) {
        MTLAutoreleasedArgument reflection = nil;
        id<MTLArgumentEncoder> b = [theirs newArgumentEncoderWithBufferIndex:tables[t].buffer];
        id<MTLArgumentEncoder> a = [ours newArgumentEncoderWithBufferIndex:tables[t].buffer reflection:&reflection];
        CHECK(a && a.encodedLength == b.encodedLength && a.alignment == b.alignment, "buffer %lu: %lu bytes, align %lu (Apple %lu, %lu)",
              tables[t].buffer, a.encodedLength, a.alignment, b.encodedLength, b.alignment);
        CHECK(reflection.index == tables[t].buffer && reflection.bufferStructType, "buffer %lu: its reflection", tables[t].buffer);
        for (NSUInteger element = 0; element < 2; ++element) {
            [a setArgumentBuffer:mine startOffset:256 arrayElement:element];
            [b setArgumentBuffer:room startOffset:256 arrayElement:element];
            for (int i = 0; tables[t].fields[i].id >= 0; ++i) {
                const NSUInteger n = tables[t].fields[i].id;
                const long ours_at = (uint8_t *)[a constantDataAtIndex:n] - (uint8_t *)mine.contents;
                const long want = tables[t].fields[i].offset < 0 ? (uint8_t *)[b constantDataAtIndex:n] - (uint8_t *)room.contents
                                                                 : (long)(256 + element * b.encodedLength) + tables[t].fields[i].offset;
                CHECK(ours_at == want, "buffer %lu element %lu id %lu: at %ld, want %ld", tables[t].buffer, element, n, ours_at, want);
            }
        }
    }
    id<MTLArgumentEncoder> a = [ours newArgumentEncoderWithBufferIndex:0];
    [a setArgumentBuffer:mine offset:0];
    [a setBuffer:mine offset:16 atIndex:11];
    uint64_t address = 0;
    memcpy(&address, (uint8_t *)mine.contents + 8, sizeof address);
    CHECK(address == mine.gpuAddress + 16, "a buffer's address");
    printf("%s\n", fails ? "FAILED" : "PASSED");
    return fails ? 1 : 0;
}}

// Host test: the pipeline reflection equals Apple's for the same functions. The Mac has no V3D, so the
// methods that create the pipeline are replaced and only the reflection is the driver's.
// usage: reflection_host_test DRIVER [METALLIB...] also compares every kernel of these libraries.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <objc/runtime.h>
#include <dlfcn.h>

static int fails = 0;
#define CHECK(c, ...) do { if (c) printf("ok   " __VA_ARGS__); else { printf("FAIL " __VA_ARGS__); ++fails; } printf("\n"); } while (0)

static NSString *const source = @"#include <metal_stdlib>\n"
"using namespace metal;\n"
"enum E : ushort { A, B };\n"
"struct Light { float4 color; float3 position; packed_float3 direction; float4x4 matrix; int n[4]; };\n"
"struct Inner { half2 h; half3x3 hm; uchar4 bytes[2]; };\n"
"struct Uniforms { float4x4 mvp; Light lights[8]; float2 size; bool on; Inner inner; E e; ulong big; float grid[3][5]; };\n"
"struct Empty { };\n"
"struct Particles { device float3 *position; device float *age; constant Light *lights; };\n"
"struct Slot { texture2d<float> image; float2 size; array<sampler, 2> samplers; };\n"
"struct Material { texture2d<float> color; depth2d<float> shadow; texturecube<half> sky; texture2d<float, access::read_write> image;\n"
"  array<texture2d<half>, 3> layers; sampler s; device float4 *out; device const Light *lights; constant packed_float3 *axes;\n"
"  constant Particles *next; device atomic_uint *count; device uchar *bytes; float scale; float4x4 matrix; Inner inner; int n[4];\n"
"  Slot slots[3]; float grid[3][5]; };\n"
"struct In { float3 position [[attribute(0)]]; float2 uv [[attribute(1)]]; half4 color [[attribute(5)]]; };\n"
"struct Out { float4 position [[position]]; float2 uv; };\n"
"vertex Out v(In in [[stage_in]], constant Uniforms &u [[buffer(1)]], device const float4 *x [[buffer(2)]],\n"
"             constant float &unused [[buffer(3)]], uint id [[vertex_id]]) {\n"
"  Out o; o.position = u.mvp * float4(in.position, 1) + x[id] + u.lights[1].color; o.uv = in.uv; return o; }\n"
"vertex Out plain(uint id [[vertex_id]], constant packed_float3 *p [[buffer(0)]], constant half4 &c [[buffer(7)]],\n"
"                 constant uchar &small [[buffer(8)]]) {\n"
"  Out o; o.position = float4(p[id], c.x); o.uv = small; return o; }\n"
"fragment float4 f(Out in [[stage_in]], constant Uniforms &u [[buffer(0)]], texture2d<float> t [[texture(0)]],\n"
"                  depth2d<float> d [[texture(1)]], texturecube<half> c [[texture(3)]], sampler s [[sampler(0)]],\n"
"                  texture2d<float> unused [[texture(4)]], texture2d_array<uint> a [[texture(6)]],\n"
"                  texture3d<int> volume [[texture(7)]], sampler s2 [[sampler(4)]]) {\n"
"  return t.sample(s, in.uv) * u.lights[0].color + d.sample(s2, in.uv) + float4(c.sample(s, float3(1))) +\n"
"         float4(a.read(uint2(0), 1)) + float4(volume.read(uint3(0))); }\n"
"fragment half4 nothing() { return 1; }\n"
"fragment float4 bindless(Out in [[stage_in]], constant Material &m [[buffer(0)]], device Particles &p [[buffer(3)]],\n"
"                         constant Material *many [[buffer(4)]]) {\n"
"  m.out[0] = m.scale; p.position[0] = m.axes[0];\n"
"  return m.color.sample(m.s, in.uv) + m.shadow.sample(m.s, in.uv) + many[1].lights[2].color + m.next->age[1]; }\n"
"kernel void bindless_kernel(device Material &m [[buffer(1)]], constant Particles &p [[buffer(2)]]) {\n"
"  m.out[0] = p.age[0]; atomic_fetch_add_explicit(m.count, 1, memory_order_relaxed); }\n"
"kernel void k(device float *o [[buffer(0)]], texture2d<float, access::write> w [[texture(0)]],\n"
"              texture2d<float, access::read_write> rw [[texture(1)]], threadgroup float3 *tg [[threadgroup(0)]],\n"
"              constant Light &l [[buffer(2)]], device atomic_uint *count [[buffer(4)]], threadgroup Inner *ti [[threadgroup(1)]],\n"
"              uint2 g [[thread_position_in_grid]], array<texture2d<float>, 3> list [[texture(5)]],\n"
"              device const Uniforms *many [[buffer(9)]], device uchar *bytes [[buffer(10)]]) {\n"
"  tg[0] = l.position; ti[0].h = 1; atomic_fetch_add_explicit(count, 1, memory_order_relaxed); bytes[1] = 2;\n"
"  o[g.x] = l.color.x + tg[0].x + list[1].read(g).x + ti[0].h.x + many[1].grid[1][2]; w.write(1, g); rw.write(1, g); }\n";

static NSString *text(id reflection) {
    if (!reflection) return @"nil";
    NSMutableString *s = [[reflection description] mutableCopy];
    [s replaceOccurrencesOfString:@"0x[0-9a-f]+" withString:@"" options:NSRegularExpressionSearch range:NSMakeRange(0, s.length)];
    return s;
}

// The first line that differs, for the log
static NSString *difference(NSString *ours, NSString *apple) {
    NSArray<NSString *> *a = [ours componentsSeparatedByString:@"\n"], *b = [apple componentsSeparatedByString:@"\n"];
    NSString *name = @"";
    for (NSUInteger i = 0; i < MAX(a.count, b.count); ++i) {
        NSString *x = i < a.count ? a[i] : @"(end)", *y = i < b.count ? b[i] : @"(end)";
        if (![x isEqual:y]) return [NSString stringWithFormat:@"line %lu after%@: \"%@\", Apple \"%@\"", i, name, x, y];
        if ([x containsString:@"Name = "]) name = x;
    }
    return @"";
}

static int same(id ours, id apple, NSString *what) {
    NSString *a = text(ours), *b = text(apple);
    int equal = [a isEqual:b] && object_getClass(ours) == object_getClass(apple);
    if (!equal) printf("     %s: %s\n", what.UTF8String, difference(a, b).UTF8String);
    return equal;
}

static int same_value(id a, id b, NSString *key, NSString *at) {
    NSNumber *x = [a valueForKey:key], *y = [b valueForKey:key];
    if ([x isEqual:y]) return 1;
    printf("     %s %s: %s, Apple %s\n", at.UTF8String, key.UTF8String, x.description.UTF8String, y.description.UTF8String);
    return 0;
}

// The types of an argument buffer's fields, down to what they point to. Weather's effects bind their textures by them.
static int same_type(id a, id b, NSString *at) {
    if (!a && !b) return 1;
    if (object_getClass(a) != object_getClass(b)) {
        printf("     %s: %s, Apple %s\n", at.UTF8String, object_getClassName(a), object_getClassName(b));
        return 0;
    }
    NSArray *values = @[], *types = @[];
    int equal = 1;
    if ([a isKindOfClass:[MTLStructType class]]) {
        NSArray<MTLStructMember *> *x = ((MTLStructType *)a).members, *y = ((MTLStructType *)b).members;
        equal = x.count == y.count;
        if (!equal) printf("     %s: %lu members, Apple %lu\n", at.UTF8String, x.count, y.count);
        for (NSUInteger i = 0; i < MIN(x.count, y.count); ++i) {
            NSString *name = [NSString stringWithFormat:@"%@.%@", at, y[i].name];
            for (NSString *key in @[@"name", @"offset", @"dataType", @"argumentIndex"]) equal &= same_value(x[i], y[i], key, name);
            for (NSString *key in @[@"structType", @"arrayType", @"textureReferenceType", @"pointerType"])
                equal &= same_type([x[i] valueForKey:key], [y[i] valueForKey:key], name);
        }
    } else if ([a isKindOfClass:[MTLArrayType class]]) {
        values = @[@"arrayLength", @"elementType", @"stride", @"argumentIndexStride"];
        types = @[@"elementStructType", @"elementArrayType", @"elementTextureReferenceType", @"elementPointerType"];
    } else if ([a isKindOfClass:[MTLPointerType class]]) {
        values = @[@"elementType", @"access", @"alignment", @"dataSize", @"elementIsArgumentBuffer"];
        types = @[@"elementStructType", @"elementArrayType"];
    } else if ([a isKindOfClass:[MTLTextureReferenceType class]]) {
        values = @[@"textureDataType", @"textureType", @"access", @"isDepthTexture"];
    }
    for (NSString *key in values) equal &= same_value(a, b, key, at);
    for (NSString *key in types) equal &= same_type([a valueForKey:key], [b valueForKey:key], [at stringByAppendingString:@"[]"]);
    return equal;
}

// Properties of the bindings that the description leaves out
static int same_bindings(NSArray *ours, NSArray *apple) {
    if (ours.count != apple.count) return 0;
    int equal = 1;
    for (NSUInteger i = 0; i < ours.count; ++i) {
        id<MTLBufferBinding> a = ours[i], b = apple[i];
        if (object_getClass(a) != object_getClass(b) || a.isUsed != b.isUsed || a.isArgument != b.isArgument) return 0;
        if (a.type != MTLBindingTypeBuffer) continue;
        if (a.bufferDataType != b.bufferDataType || a.bufferStructType.members.count != b.bufferStructType.members.count ||
            !a.bufferPointerType != !b.bufferPointerType) return 0;
        equal &= same_type(a.bufferStructType, b.bufferStructType, b.name);
        MTLStructMember *m = a.bufferStructType.members.lastObject;
        if (m && [b.bufferStructType memberByName:m.name].offset != [a.bufferStructType memberByName:m.name].offset) return 0;
    }
    return equal;
}

static __attribute__((ns_returns_retained)) id made(id self, SEL cmd, id what, NSError **error) { (void)self; (void)cmd; (void)what; (void)error; return [NSObject new]; }

int main(int argc, char **argv) { setbuf(stdout, NULL); @autoreleasepool {
    if (argc < 2 || !dlopen(argv[1], RTLD_NOW)) { printf("dlopen failed: %s\n", dlerror()); return 2; }
    Class cls = objc_getClass(PECTIN_DEVICE_CLASS);
    id<MTLDevice> dev = (__bridge id)CFBridgingRetain(class_createInstance(cls, 0)), apple = MTLCreateSystemDefaultDevice();
    for (NSString *name in @[@"newRenderPipelineStateWithDescriptor:error:", @"newComputePipelineStateWithFunction:error:",
                             @"rvNewCSWithDescriptor:error:"]) {
        Method m = class_getInstanceMethod(cls, NSSelectorFromString(name));
        CHECK(m != NULL, "the driver has %s", name.UTF8String);
        if (m) method_setImplementation(m, (IMP)made);
    }
    NSError *e = nil;
    id<MTLLibrary> lib = [apple newLibraryWithSource:source options:nil error:&e];
    CHECK(lib != nil, "shaders compile (%s)", e.localizedDescription.UTF8String ?: "no error");
    if (!lib) return 1;

    MTLRenderPipelineDescriptor *(^pipeline)(NSString *, NSString *) = ^(NSString *vertex, NSString *fragment) {
        MTLRenderPipelineDescriptor *p = [MTLRenderPipelineDescriptor new];
        p.vertexFunction = [lib newFunctionWithName:vertex];
        if (fragment) p.fragmentFunction = [lib newFunctionWithName:fragment];
        p.colorAttachments[0].pixelFormat = MTLPixelFormatBGRA8Unorm;
        return p;
    };
    void (^attribute)(MTLRenderPipelineDescriptor *, int, MTLVertexFormat, int, int) =
        ^(MTLRenderPipelineDescriptor *p, int number, MTLVertexFormat format, int offset, int buffer) {
        MTLVertexDescriptor *d = p.vertexDescriptor ?: [MTLVertexDescriptor new];
        d.attributes[number].format = format;
        d.attributes[number].offset = offset;
        d.attributes[number].bufferIndex = buffer;
        d.layouts[buffer].stride = 32;
        p.vertexDescriptor = d;
    };
    MTLRenderPipelineDescriptor *one = pipeline(@"v", @"f"), *two = pipeline(@"v", @"nothing");
    attribute(one, 0, MTLVertexFormatFloat3, 0, 18);
    attribute(one, 1, MTLVertexFormatFloat2, 12, 18);
    attribute(one, 5, MTLVertexFormatUChar4Normalized, 20, 18);
    attribute(two, 0, MTLVertexFormatFloat3, 0, 20);
    attribute(two, 1, MTLVertexFormatFloat2, 12, 4);
    attribute(two, 5, MTLVertexFormatUChar4Normalized, 20, 4);
    attribute(two, 9, MTLVertexFormatFloat, 24, 25);
    NSArray *pipelines = @[one, two, pipeline(@"plain", @"nothing"), pipeline(@"plain", @"f"),
                           pipeline(@"plain", @"bindless")];
    for (NSUInteger i = 0; i < pipelines.count; ++i) for (NSUInteger options = 0; options < 4; ++options) {
        MTLRenderPipelineReflection *a = nil, *b = nil;
        [dev newRenderPipelineStateWithDescriptor:pipelines[i] options:options reflection:&a error:&e];
        id<MTLRenderPipelineState> state = [apple newRenderPipelineStateWithDescriptor:pipelines[i] options:options reflection:&b error:&e];
        CHECK(state && same(a, b, @"render") & same_bindings(a.vertexBindings, b.vertexBindings) &
              same_bindings(a.fragmentBindings, b.fragmentBindings), "render pipeline %lu, options %lu: %lu and %lu bindings",
              i, options, b.vertexBindings.count, b.fragmentBindings.count);
    }
    id<MTLFunction> k = [lib newFunctionWithName:@"k"];
    MTLComputePipelineDescriptor *kd = [MTLComputePipelineDescriptor new];
    kd.computeFunction = k;
    for (NSUInteger options = 0; options < 4; ++options) {
        MTLComputePipelineReflection *a = nil, *b = nil, *c = nil;
        [dev newComputePipelineStateWithFunction:k options:options reflection:&a error:&e];
        [apple newComputePipelineStateWithFunction:k options:options reflection:&b error:&e];
        [dev newComputePipelineStateWithDescriptor:kd options:options reflection:&c error:&e];
        CHECK(same(a, b, @"compute") && same(c, b, @"compute") && same_bindings(a.bindings, b.bindings),
              "compute pipeline, options %lu: %lu bindings", options, b.bindings.count);
    }
    MTLComputePipelineReflection *a = nil, *b = nil;
    id<MTLFunction> bindless = [lib newFunctionWithName:@"bindless_kernel"];
    [dev newComputePipelineStateWithFunction:bindless options:3 reflection:&a error:&e];
    [apple newComputePipelineStateWithFunction:bindless options:3 reflection:&b error:&e];
    CHECK(b && same(a, b, @"argument buffers") & same_bindings(a.bindings, b.bindings), "argument buffers of a kernel");
    __block id render = nil, compute = nil, descriptor = nil;
    [dev newRenderPipelineStateWithDescriptor:one options:3 completionHandler:^(id p, id r, NSError *x) { (void)p; (void)x; render = r; }];
    [dev newComputePipelineStateWithFunction:k options:3 completionHandler:^(id p, id r, NSError *x) { (void)p; (void)x; compute = r; }];
    [dev newComputePipelineStateWithDescriptor:kd options:3 completionHandler:^(id p, id r, NSError *x) { (void)p; (void)x; descriptor = r; }];
    CHECK([render vertexBindings].count && [compute bindings].count && [descriptor bindings].count, "completion handlers get the reflection");

    for (int i = 2; i < argc; ++i) {
        id<MTLLibrary> library = [apple newLibraryWithURL:[NSURL fileURLWithPath:@(argv[i])] error:&e];
        int equal = 0, all = 0;
        for (NSString *name in library.functionNames) @autoreleasepool {
            id<MTLFunction> f = [library newFunctionWithName:name];
            if (f.functionType != MTLFunctionTypeKernel || f.functionConstantsDictionary.count) continue;
            MTLComputePipelineReflection *a = nil, *b = nil;
            if (![apple newComputePipelineStateWithFunction:f options:3 reflection:&b error:&e]) continue;
            [dev newComputePipelineStateWithFunction:f options:3 reflection:&a error:&e];
            ++all;
            equal += same(a, b, name) && same_bindings(a.bindings, b.bindings);
        }
        CHECK(equal == all, "%s: %d of %d kernels", argv[i], equal, all);
    }
    printf("%s\n", fails ? "FAILED" : "PASSED");
    return fails ? 1 : 0;
}}

// Host test: the driver's argument encoders put every field where the shader reads it. Metal makes them for a
// function from its AIR, so the test gives Apple's functions the driver's device, and compares with Apple's encoders.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <objc/runtime.h>
#include <dlfcn.h>
#include <execinfo.h>
#include <signal.h>
#include <unistd.h>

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

// What Metal asks a device for: prints the calls, and passes them on
static void trace(Class target, Class from, BOOL pass) {
    NSMutableSet *seen = [NSMutableSet set];
    for (Class c = from; c && c != NSObject.class; c = class_getSuperclass(c)) {
        unsigned n = 0;
        Method *m = class_copyMethodList(c, &n);
        for (unsigned i = 0; i < n; ++i) {
            SEL sel = method_getName(m[i]);
            NSString *name = NSStringFromSelector(sel);
            if (![name containsString:@"rgument"] && ![name containsString:@"eflection"]) continue;
            const char *types = method_getTypeEncoding(m[i]);
            printf("     %s -%s %s\n", class_getName(c), name.UTF8String, types);
            if ([seen containsObject:name] || types[0] != '@') continue;
            if (![name containsString:@"rgument"] && ![name hasPrefix:@"functionReflection"]) continue;
            [seen addObject:name];
            char type[64] = "";
            if (method_getNumberOfArguments(m[i]) > 2) method_getArgumentType(m[i], 2, type, sizeof type);
            const BOOL object = type[0] == '@';
            IMP old = pass ? class_getMethodImplementation(target, sel) : NULL;
            class_replaceMethod(target, sel, imp_implementationWithBlock(^void *(void *self, void *a, void *b, void *d, void *g) {
                static int busy;   // a description may call these methods too
                if (!busy++) printf("     asked for -%s %s\n", name.UTF8String,
                                    object && a ? [(__bridge id)a debugDescription].UTF8String : "");
                --busy;
                void *r = old ? ((void *(*)(void *, SEL, void *, void *, void *, void *))old)(self, sel, a, b, d, g) : NULL;
                printf("     -%s gives a %s\n", name.UTF8String, r ? object_getClassName((__bridge id)r) : "nil");
                return r;
            }), types);
        }
        free(m);
    }
}

static void aborted(int sig) {
    (void)sig;
    void *frames[48];
    backtrace_symbols_fd(frames, backtrace(frames, 48), 1);
    _exit(1);
}

int main(int argc, char **argv) { setbuf(stdout, NULL); @autoreleasepool {
    if (argc < 2 || !dlopen(argv[1], RTLD_NOW)) { printf("dlopen failed: %s\n", dlerror()); return 2; }
    Class cls = objc_getClass(PECTIN_DEVICE_CLASS);
    id<MTLDevice> dev = (__bridge id)CFBridgingRetain(class_createInstance(cls, 0)), apple = MTLCreateSystemDefaultDevice();
    NSError *e = nil;
    id<MTLLibrary> lib = [apple newLibraryWithSource:source options:nil error:&e];
    CHECK(lib != nil, "shaders compile (%s)", e.localizedDescription.UTF8String ?: "no error");
    if (!lib) return 1;
    id<MTLFunction> theirs = [lib newFunctionWithName:@"encoders"], ours = moved([lib newFunctionWithName:@"encoders"], dev);
    CHECK(ours != nil, "a function of the driver's device");
    if (!ours) return 1;
    if (argc > 2) {   // "apple" or "driver": show how Metal makes the encoder of that device
        const BOOL driver = !strcmp(argv[2], "driver");
        id<MTLFunction> f = driver ? ours : theirs;
        signal(SIGABRT, aborted);
        MTLComputePipelineReflection *r = nil;
        [apple newComputePipelineStateWithFunction:theirs options:3 reflection:&r error:&e];
        for (id<MTLBufferBinding> b in r.bindings)
            printf("     %s: %s, type %lu, struct %d, pointer to an argument buffer %d\n", b.name.UTF8String, object_getClassName(b),
                   b.bufferDataType, b.bufferStructType != nil, b.bufferPointerType.elementIsArgumentBuffer);
        trace(driver ? cls : object_getClass(apple), driver ? cls : object_getClass(apple), YES);
        trace(object_getClass(f), object_getClass(f), YES);
        id made = [f newArgumentEncoderWithBufferIndex:0];
        printf("     made a %s\n", made ? object_getClassName(made) : "nil");
        return 0;
    }
    const struct { NSUInteger buffer; int ids[20]; } tables[] = {
        {0, {0, 1, 11, 20, 30, 31, 40, 41, 50, 51, 52, 200, 201, 210, 211, 212, 220, -1}}, {3, {530, 533, -1}},
    };
    for (int t = 0; t < 2; ++t) {
        id<MTLArgumentEncoder> a = nil, b = [theirs newArgumentEncoderWithBufferIndex:tables[t].buffer];
        @try {
            a = [ours newArgumentEncoderWithBufferIndex:tables[t].buffer];
        } @catch (NSException *x) { printf("     %s\n%s\n", x.reason.UTF8String, x.callStackSymbols.description.UTF8String); }
        CHECK(a && a.encodedLength == b.encodedLength && a.alignment == b.alignment, "buffer %lu: %lu bytes, align %lu (Apple %lu, %lu)",
              tables[t].buffer, a.encodedLength, a.alignment, b.encodedLength, b.alignment);
        printf("     Apple's encoder is a %s\n", object_getClassName(b));
        if (!a) continue;
        id<MTLBuffer> room = [apple newBufferWithLength:4096 options:0];
        [b setArgumentBuffer:room offset:0];
        uint8_t *base = [a constantDataAtIndex:tables[t].ids[0]];
        for (int i = 0; tables[t].ids[i] >= 0; ++i) {
            const NSUInteger n = tables[t].ids[i];
            const BOOL constant = n != 11 && n != 20 && (n < 200 || n >= 220);
            printf("     id %lu: %ld", n, (long)((uint8_t *)[a constantDataAtIndex:n] - base));
            if (constant) printf(", Apple %ld", (long)((uint8_t *)[b constantDataAtIndex:n] - (uint8_t *)room.contents));
            printf("\n");
        }
    }
    printf("%s\n", fails ? "FAILED" : "PASSED");
    return fails ? 1 : 0;
}}

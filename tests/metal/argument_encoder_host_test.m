// Host test: the driver's argument encoders put every field where the shader reads it. Metal makes them for a
// function from its AIR, so the test gives Apple's functions the driver's device, and compares with Apple's encoders.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <objc/runtime.h>
#include <dlfcn.h>
#include <execinfo.h>
#include <setjmp.h>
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

// Temporary probe: prints what Metal asks an object for, and passes the calls on
static NSString *shown(void *object) {
    static int busy;   // a description may call these methods too
    if (!object || busy) return object ? @"(object)" : @"nil";
    ++busy;
    NSString *s = [NSString stringWithFormat:@"%s %@", object_getClassName((__bridge id)object), [(__bridge id)object debugDescription]];
    --busy;
    return s;
}

static void methods(Class from) {
    for (Class c = from; c && c != NSObject.class; c = class_getSuperclass(c)) {
        unsigned n = 0;
        Method *m = class_copyMethodList(c, &n);
        for (unsigned i = 0; i < n; ++i)
            printf("     method %s -%s %s\n", class_getName(c), sel_getName(method_getName(m[i])), method_getTypeEncoding(m[i]));
        free(m);
    }
}

static void trace(Class target, Class from) {
    NSMutableSet *seen = [NSMutableSet set];
    for (Class c = from; c && c != NSObject.class; c = class_getSuperclass(c)) {
        unsigned n = 0;
        Method *m = class_copyMethodList(c, &n);
        for (unsigned i = 0; i < n; ++i) {
            SEL sel = method_getName(m[i]);
            NSString *name = NSStringFromSelector(sel);
            const char *types = method_getTypeEncoding(m[i]);
            const unsigned count = method_getNumberOfArguments(m[i]);
            if (![name containsString:@"rgument"] && ![name containsString:@"eflection"]) continue;
            if ([seen containsObject:name] || types[0] != '@' || count > 8) continue;
            [seen addObject:name];
            NSMutableString *kinds = [NSMutableString string];
            for (unsigned k = 2; k < count; ++k) {
                char type[256] = "";
                method_getArgumentType(m[i], k, type, sizeof type);
                [kinds appendString:type[0] == '@' && type[1] != '?' ? @"@" : @"-"];
            }
            Method own = class_getInstanceMethod(target, sel);
            IMP old = own ? method_getImplementation(own) : NULL;
            class_replaceMethod(target, sel, imp_implementationWithBlock(^void *(void *self, void *a, void *b, void *d, void *g, void *h, void *k) {
                void *args[6] = {a, b, d, g, h, k};
                printf("     asked for -%s%s\n", name.UTF8String, old ? "" : " (missing here)");
                for (NSUInteger x = 0; x < kinds.length; ++x)
                    printf("       argument %lu: %s\n", (unsigned long)x, [kinds characterAtIndex:x] == '@' ? shown(args[x]).UTF8String :
                           [NSString stringWithFormat:@"%p", args[x]].UTF8String);
                void *r = old ? ((void *(*)(void *, SEL, void *, void *, void *, void *, void *, void *))old)(self, sel, a, b, d, g, h, k) : NULL;
                printf("     -%s gives a %s\n", name.UTF8String, r ? object_getClassName((__bridge id)r) : "nil");
                if (r && [name containsString:@"Layout"]) methods(object_getClass((__bridge id)r));
                return r;
            }), types);
        }
        free(m);
    }
}

static sigjmp_buf stopped;
static void crashed(int sig) {
    void *frames[48];
    printf("     signal %d\n", sig);
    backtrace_symbols_fd(frames, backtrace(frames, 48), 1);
    siglongjmp(stopped, 1);
}

// Goes on with the next step after an assertion in Metal
static void step(const char *name, void (^work)(void)) {
    printf("== %s\n", name);
    if (sigsetjmp(stopped, 1)) { printf("== %s: stopped\n", name); return; }
    @try { work(); } @catch (NSException *x) { printf("     exception %s\n", x.reason.UTF8String); }
    printf("== %s: finished\n", name);
}

static void probe_encoder(id<MTLArgumentEncoder> a, id<MTLDevice> apple) {
    printf("     made a %s\n", a ? object_getClassName(a) : "nil");
    if (!a) return;
    printf("     %lu bytes, align %lu\n", (unsigned long)a.encodedLength, (unsigned long)a.alignment);
    id<MTLBuffer> room = [apple newBufferWithLength:4096 options:0];
    [a setArgumentBuffer:room offset:0];
    const int ids[] = {0, 1, 30, 31, 40, 41, 50, 51, 52, 220};
    for (int i = 0; i < 10; ++i)
        printf("     id %d at %ld\n", ids[i], (long)((uint8_t *)[a constantDataAtIndex:ids[i]] - (uint8_t *)room.contents));
}

static int probe(BOOL driver, Class cls, id<MTLDevice> dev, id<MTLDevice> apple) {
    signal(SIGABRT, crashed); signal(SIGSEGV, crashed); signal(SIGBUS, crashed); signal(SIGTRAP, crashed);
    __block id<MTLFunction> f = nil;
    __block MTLComputePipelineReflection *r = nil;
    step("Apple's function", ^{
        NSError *e = nil;
        id<MTLLibrary> lib = [apple newLibraryWithSource:source options:nil error:&e];
        f = [lib newFunctionWithName:@"encoders"];
        printf("     function %p, again %p, device %s, error %s\n", f, [lib newFunctionWithName:@"encoders"],
               object_getClassName(f.device), e.localizedDescription.UTF8String ?: "none");
    });
    step("reflection", ^{
        NSError *e = nil;
        id p = [apple newComputePipelineStateWithFunction:f options:3 reflection:&r error:&e];
        printf("     pipeline %s, reflection %s, %lu bindings, error %s\n", p ? object_getClassName(p) : "nil", r ? object_getClassName(r) : "nil",
               (unsigned long)r.bindings.count, e.localizedDescription.UTF8String ?: "none");
        for (id<MTLBinding> b in r.bindings) {
            printf("     %s: %s, index %lu, used %d, argument %d\n", b.name.UTF8String, object_getClassName(b), (unsigned long)b.index, b.isUsed, b.isArgument);
            if (b.type != MTLBindingTypeBuffer) continue;
            id<MTLBufferBinding> buffer = (id<MTLBufferBinding>)b;
            printf("       type %lu, struct %d, pointer to an argument buffer %d, %lu bytes, align %lu\n", (unsigned long)buffer.bufferDataType,
                   buffer.bufferStructType != nil, buffer.bufferPointerType.elementIsArgumentBuffer,
                   (unsigned long)buffer.bufferDataSize, (unsigned long)buffer.bufferAlignment);
        }
    });
    if (!driver) {
        step("Apple's encoder, nothing replaced", ^{ probe_encoder([f newArgumentEncoderWithBufferIndex:0], apple); });
        trace(object_getClass(apple), object_getClass(apple));
        trace(object_getClass(f), object_getClass(f));
        step("Apple's encoder, traced", ^{ probe_encoder([f newArgumentEncoderWithBufferIndex:0], apple); });
        step("Apple's encoder from the binding", ^{
            for (id<MTLBinding> b in r.bindings)
                if (b.index == 0 && b.type == MTLBindingTypeBuffer) probe_encoder([apple newArgumentEncoderWithBufferBinding:(id<MTLBufferBinding>)b], apple);
        });
        return 0;
    }
    __block id<MTLFunction> ours = nil;
    step("the driver's function", ^{
        // Other source, so that nothing is shared with Apple's function
        id<MTLLibrary> lib = [apple newLibraryWithSource:[source stringByAppendingString:@"kernel void other() {}\n"] options:nil error:nil];
        ours = moved([lib newFunctionWithName:@"encoders"], dev);
        printf("     function %p, device %s, Apple's still has %s\n", ours, object_getClassName(ours.device), object_getClassName(f.device));
    });
    trace(cls, object_getClass(apple));
    trace(object_getClass(ours), object_getClass(ours));
    step("the driver's encoder", ^{ probe_encoder([ours newArgumentEncoderWithBufferIndex:0], apple); });
    step("the driver's encoder from the binding", ^{
        for (id<MTLBinding> b in r.bindings)
            if (b.index == 0 && b.type == MTLBindingTypeBuffer) probe_encoder([dev newArgumentEncoderWithBufferBinding:(id<MTLBufferBinding>)b], apple);
    });
    return 0;
}

int main(int argc, char **argv) { setbuf(stdout, NULL); @autoreleasepool {
    if (argc < 2 || !dlopen(argv[1], RTLD_NOW)) { printf("dlopen failed: %s\n", dlerror()); return 2; }
    Class cls = objc_getClass(PECTIN_DEVICE_CLASS);
    id<MTLDevice> dev = (__bridge id)CFBridgingRetain(class_createInstance(cls, 0)), apple = MTLCreateSystemDefaultDevice();
    if (argc > 2) return probe(!strcmp(argv[2], "driver"), cls, dev, apple);
    NSError *e = nil;
    id<MTLLibrary> lib = [apple newLibraryWithSource:source options:nil error:&e];
    CHECK(lib != nil, "shaders compile (%s)", e.localizedDescription.UTF8String ?: "no error");
    if (!lib) return 1;
    id<MTLFunction> theirs = [lib newFunctionWithName:@"encoders"], ours = moved([lib newFunctionWithName:@"encoders"], dev);
    CHECK(ours != nil, "a function of the driver's device");
    if (!ours) return 1;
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

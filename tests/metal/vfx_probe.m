// Temporary: which of Apple's VFX functions the compiler refuses, for which function constants. No GPU work.
// vfx_probe [pipelines]: only the pipelines, not every function
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>
#include "air2nir.h"
#include "mfcs.h"
#include "mfv3d_offline.h"

extern void glsl_type_singleton_init_or_ref(void);
static struct { int done, refused; char err[500]; } *shared;
static NSCountedSet *refusals;
static NSMutableDictionary *examples;
static unsigned tried, crashed, unspecialised;

static id<MTLFunction> specialised(id<MTLLibrary> lib, NSString *name, NSDictionary<NSNumber *, NSNumber *> *set) {
    id<MTLFunction> plain = [lib newFunctionWithName:name];
    if (!plain.functionConstantsDictionary.count) return plain;
    MTLFunctionConstantValues *values = [MTLFunctionConstantValues new];
    for (MTLFunctionConstant *c in plain.functionConstantsDictionary.allValues) {
        int32_t value[16] = {[set[@(c.index)] intValue]};
        [values setConstantValue:value type:c.type atIndex:c.index];
    }
    return [lib newFunctionWithName:name constantValues:values error:nil];
}

static void translate(id<MTLFunction> f, NSString *what) {
    NSData *air = [f respondsToSelector:@selector(bitcodeData)] ? [f performSelector:@selector(bitcodeData)] : nil;
    if (!air.length) { ++unspecialised; return; }
    ++tried;
    memset(shared, 0, sizeof *shared);
    const void *bytes = air.bytes;
    const size_t size = air.length;
    const char *name = f.name.UTF8String;
    const pid_t child = fork();
    if (!child) {
        struct mf_air_varyings varyings = {0};
        struct mf_air_info info;
        alarm(20);
        shared->refused = !mf_air_to_nir(NULL, bytes, size, name, NULL, &varyings, &info, shared->err, sizeof shared->err);
        shared->done = 1;
        _exit(0);
    }
    int status;
    waitpid(child, &status, 0);
    if (shared->done && !shared->refused) return;
    if (!shared->done) ++crashed;
    NSString *why = shared->done ? [NSString stringWithUTF8String:shared->err] : [NSString stringWithFormat:@"stopped with signal %d", WTERMSIG(status)];
    why = [why stringByReplacingOccurrencesOfString:f.name withString:@"F"];
    [refusals addObject:why];
    if (!examples[why]) examples[why] = [NSMutableOrderedSet orderedSet];
    [examples[why] addObject:what];
}

static void pair(id<MTLLibrary> lib, NSString *vertex, NSString *fragment, NSDictionary *set) {
    id<MTLFunction> v = specialised(lib, vertex, set), f = fragment ? specialised(lib, fragment, set) : nil;
    NSData *va = [(id)v performSelector:@selector(bitcodeData)], *fa = f ? [(id)f performSelector:@selector(bitcodeData)] : nil;
    struct mfrp_pipeline_desc d = {
        .vs_bitcode = va.bytes, .vs_size = va.length, .vs_name = v.name.UTF8String,
        .fs_bitcode = fa.bytes, .fs_size = fa.length, .fs_name = f.name.UTF8String,
        .color[0] = {.pixel_format = 92, .write_mask = 15, .blend = 1, .src_rgb = 1, .dst_rgb = 5, .src_a = 1, .dst_a = 5},
        .depth_format = 252, .sample_count = 1, .rasterization_enabled = 1, .topology_class = 3,
    };
    int n = 0;
    for (MTLVertexAttribute *a in v.vertexAttributes) {
        if (!a.active || a.attributeIndex >= MFRP_MAX_ATTRS) continue;
        d.has_vertex_desc = 1;
        d.attr[a.attributeIndex].format = 31;   // float4
        d.attr[a.attributeIndex].buffer = 30;
        d.attr[a.attributeIndex].offset = 16 * n++;
    }
    if (n) d.layout[30].stride = 16 * n, d.layout[30].step_function = 1, d.layout[30].step_rate = 1;
    char err[500] = "";
    struct mfrp_pipeline *p = v && (f || !fragment) ? mfrp_pipeline_create(&d, err, sizeof err) : NULL;
    // Pipelines made without defer_translation compile a variant only when a draw asks for it.
    static struct mfrp_draw_state st;
    memset(&st, 0, sizeof st);
    st.pipeline = p;
    for (unsigned stage = 0; stage < 2; ++stage)
        for (unsigned t = 0; t < MFCS_MAX_TEXTURES; ++t)
            (stage ? &st.fs : &st.vs)->textures[t] = (struct mfcs_texture){.handle = 1, .pixel_format = 115, .width = 1, .height = 1, .pitch = 8};
    NSDate *start = [NSDate date];
    int ready = p ? 0 : -1;
    while (p && -start.timeIntervalSinceNow < 60) {
        ready = mfrp_draw_ready(&st, err, sizeof err);
        // A texture of another kind than 2D stays unbound, and reads as zero.
        const char *at = ready < 0 && strstr(err, "the function takes a") ? strstr(err, " texture ") : NULL;
        unsigned t;
        if (at && sscanf(at, " texture %u", &t) == 1 && t < MFCS_MAX_TEXTURES) {
            struct mfrp_stage_bindings *b = strstr(err, ": vertex texture") ? &st.vs : &st.fs;
            if (b->textures[t].handle) { b->textures[t].handle = 0; continue; }
        }
        int translated = 0;
        if (ready < 0 || (ready == 1 && mfrp_debug_pipeline_state(p, &translated))) break;
        usleep(20000);
    }
    int translated = 0;
    const uint32_t variants = p ? mfrp_debug_pipeline_state(p, &translated) : 0;
    printf("%s + %s %s: %s %s, %u variants in %.2f s\n", vertex.UTF8String, fragment.UTF8String ?: "-",
           [[set description] stringByReplacingOccurrencesOfString:@"\n" withString:@""].UTF8String,
           !p ? "REFUSED" : ready < 0 ? "DOES NOT COMPILE" : ready == 1 && variants ? "compiled" : "NOT FINISHED", err,
           variants, -start.timeIntervalSinceNow);
}

int main(int argc, char **argv) { setbuf(stdout, NULL); @autoreleasepool {
    const bool only_pipelines = argc > 1 && !strcmp(argv[1], "pipelines");
    NSString *path = nil;
    for (NSString *p in @[@"Versions/A/Resources/default.metallib", @"Resources/default.metallib", @"default.metallib"])
        for (NSString *root in @[@"/System/iOSSupport/System/Library/PrivateFrameworks/VFX.framework", @"/System/Library/PrivateFrameworks/VFX.framework"]) {
            NSString *candidate = [root stringByAppendingPathComponent:p];
            if (!path && [NSFileManager.defaultManager fileExistsAtPath:candidate]) path = candidate;
        }
    if (!path) { puts("no VFX metallib"); return 2; }
    printf("%s\n", path.UTF8String);
    NSError *error = nil;
    id<MTLLibrary> lib = [MTLCreateSystemDefaultDevice() newLibraryWithURL:[NSURL fileURLWithPath:path] error:&error];
    if (!lib) { printf("%s\n", error.localizedDescription.UTF8String); return 2; }
    glsl_type_singleton_init_or_ref();
    shared = mmap(NULL, sizeof *shared, PROT_READ | PROT_WRITE, MAP_ANON | MAP_SHARED, -1, 0);
    refusals = [NSCountedSet set];
    examples = [NSMutableDictionary dictionary];

    if (!only_pipelines) for (NSString *name in lib.functionNames) @autoreleasepool {
        id<MTLFunction> plain = [lib newFunctionWithName:name];
        const MTLFunctionType type = plain.functionType;
        if (type != MTLFunctionTypeVertex && type != MTLFunctionTypeFragment && type != MTLFunctionTypeKernel) continue;
        translate(specialised(lib, name, @{}), [name stringByAppendingString:@" (all off)"]);
        // One switch at a time for the functions that Weather uses, or that belong to the same families
        if (![name hasPrefix:@"particle_"] && ![name hasPrefix:@"custom_mesh"] && ![name hasPrefix:@"post_process"] && ![name hasPrefix:@"bloom"]) continue;
        for (MTLFunctionConstant *c in plain.functionConstantsDictionary.allValues)
            for (int value = 1; value <= (c.type == MTLDataTypeBool ? 1 : 4); ++value)
                translate(specialised(lib, name, @{@(c.index): @(value)}), [NSString stringWithFormat:@"%@ (%@ = %d)", name, c.name, value]);
    }
    printf("===== RESULTS =====\n%u translated, %lu different refusals (%u stopped), %u not specialised\n", tried,
           (unsigned long)refusals.count, crashed, unspecialised);
    for (NSString *why in [refusals.allObjects sortedArrayUsingComparator:^(id a, id b) {
             return [@([refusals countForObject:b]) compare:@([refusals countForObject:a])]; }]) {
        NSArray *all = [examples[why] array];
        printf("%4lu  %s\n        %s\n", (unsigned long)[refusals countForObject:why], why.UTF8String,
               [[all subarrayWithRange:NSMakeRange(0, MIN(all.count, 8))] componentsJoinedByString:@", "].UTF8String);
    }

    puts("===== PIPELINES =====");
    static struct mf_offline gpu;
    mf_offline_init(&gpu);
    if (!mfcs_init_backend(&mf_offline_ops, &gpu)) { puts("no back end"); return 1; }
    for (NSDictionary *set in @[@{}, @{@464: @1}, @{@464: @1, @601: @1, @504: @1, @522: @1}, @{@468: @1, @601: @1, @504: @1}])
        pair(lib, @"particle_quad_vert", @"particle_quad_frag", set);
    pair(lib, @"particle_quad_vert", nil, @{@464: @1});
    pair(lib, @"custom_mesh_vert", nil, @{@400: @1, @401: @1, @402: @1, @464: @1});
    pair(lib, @"custom_mesh_vert", nil, @{@400: @1, @401: @1, @402: @1, @464: @1, @468: @1});
    for (NSString *f in @[@"bloom_threshold", @"bloom_down_sample", @"bloom_up_sample_color_grading", @"post_process"])
        pair(lib, @"vertex_draw_quad", f, @{});
    puts("===== END =====");
    return 0;
}}

/*
 * polaris-metal-test: loads PectinPolaris.bundle, creates its Metal device
 * on PectinPolarisAccelerator and checks buffers, command queues and blits
 * through the ordinary Metal API. Runs as any user once
 * `sudo pectin-amdgpu gfx-init` has started the GPU.
 *
 *   polaris-metal-test [path/to/PectinPolaris.bundle]
 */
#import <Foundation/Foundation.h>
#import <IOKit/IOKitLib.h>
#import <Metal/Metal.h>
#include <mach/mach_time.h>
#include <objc/message.h>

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

int main(int argc, char **argv) {
    @autoreleasepool {
        NSString *path = argc > 1 ? @(argv[1]) : @"PectinPolaris.bundle";
        NSBundle *bundle = [NSBundle bundleWithPath:path];
        NSError *err = nil;
        if (!bundle || ![bundle loadAndReturnError:&err]) {
            fprintf(stderr, "could not load %s: %s\n", path.UTF8String, err.description.UTF8String);
            return 1;
        }
        Class cls = NSClassFromString(@"PectinPolarisDevice");
        io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("PectinPolarisAccelerator"));
        if (!cls || !svc) {
            fprintf(stderr, "no %s\n", cls ? "PectinPolarisAccelerator" : "PectinPolarisDevice class in the bundle");
            return 1;
        }
        id<MTLDevice> dev = ((id (*)(id, SEL, io_service_t))objc_msgSend)([cls alloc],
                                                                         @selector(initWithAcceleratorPort:), svc);
        if (!dev) {
            fprintf(stderr, "the device did not start (is the GPU running? sudo pectin-amdgpu gfx-init)\n");
            return 1;
        }
        printf("Device: %s, working set %llu MiB, max buffer %lu MiB, removable %d, headless %d\n",
               dev.name.UTF8String, (unsigned long long)(dev.recommendedMaxWorkingSetSize >> 20),
               (unsigned long)(dev.maxBufferLength >> 20), dev.isRemovable, dev.isHeadless);
        id<MTLCommandQueue> q = [dev newCommandQueue];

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
        printf(failures ? "\nRESULT: %d check(s) failed\n" : "\nRESULT: all checks passed, Metal blits ran on the RX 460.\n",
               failures);
        return failures ? 1 : 0;
    }
}

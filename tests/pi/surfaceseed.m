// SPDX-License-Identifier: GPL-3.0-or-later
// clang -fobjc-arc surfaceseed.m -o surfaceseed -framework Foundation -framework Metal -framework IOSurface
// ./surfaceseed [part of a GPU name]: does a surface's seed move when the CPU or the GPU writes it?
#import <Foundation/Foundation.h>
#import <IOSurface/IOSurface.h>
#import <Metal/Metal.h>

int main(int argc, char **argv) {
    @autoreleasepool {
        IOSurfaceRef s = IOSurfaceCreate((__bridge CFDictionaryRef)@{ (id)kIOSurfaceWidth: @256, (id)kIOSurfaceHeight: @256, (id)kIOSurfaceBytesPerElement: @4, (id)kIOSurfacePixelFormat: @((uint32_t)'BGRA') });
        if (!s) { puts("no surface"); return 1; }
        uint32_t seed = IOSurfaceGetSeed(s);
        int failed = 0;
#define MOVED(what) do { uint32_t now = IOSurfaceGetSeed(s); printf("%-34s +%u\n", what, now - seed); seed = now; } while (0)
        IOSurfaceLock(s, 0, NULL); MOVED("lock");
        IOSurfaceLock(s, 0, NULL); MOVED("second lock inside it");
        IOSurfaceUnlock(s, 0, NULL); MOVED("unlock of the second lock");
        IOSurfaceUnlock(s, 0, NULL); MOVED("last unlock");
        IOSurfaceLock(s, kIOSurfaceLockReadOnly, NULL); IOSurfaceUnlock(s, kIOSurfaceLockReadOnly, NULL); MOVED("read-only lock and unlock");

        NSString *want = argc > 1 ? @(argv[1]) : @"";
        id<MTLDevice> device = nil;
        for (id<MTLDevice> d in MTLCopyAllDevices()) {
            printf("GPU: %s\n", d.name.UTF8String);
            if (!device && (!want.length || [d.name containsString:want])) device = d;
        }
        if (!device) { puts("no such GPU"); return 1; }
        printf("using %s\n", device.name.UTF8String);
        MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm width:256 height:256 mipmapped:NO];
        td.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
        id<MTLTexture> texture = [device newTextureWithDescriptor:td iosurface:s plane:0];
        MOVED("texture made");
        id<MTLCommandQueue> queue = [device newCommandQueue];
        for (int i = 0; i < 3; ++i) {
            id<MTLCommandBuffer> cb = [queue commandBuffer];
            MTLRenderPassDescriptor *pass = [MTLRenderPassDescriptor renderPassDescriptor];
            pass.colorAttachments[0].texture = texture;
            pass.colorAttachments[0].loadAction = MTLLoadActionClear;
            pass.colorAttachments[0].storeAction = MTLStoreActionStore;
            pass.colorAttachments[0].clearColor = MTLClearColorMake(i == 0, i == 1, i == 2, 1);
            [[cb renderCommandEncoderWithDescriptor:pass] endEncoding];
            [cb commit];
            [cb waitUntilCompleted];
            const uint32_t before = seed;
            MOVED("GPU clear");
            failed += seed == before;
            const uint32_t pixel = *(const uint32_t *)IOSurfaceGetBaseAddress(s), expected = 0xff000000u | 0xff0000u >> 8 * i;
            printf("  pixel %08x, expected %08x%s\n", pixel, expected, pixel == expected ? "" : " WRONG");
            failed += pixel != expected;
        }
        printf("RESULT: %d failed\n", failed);
        CFRelease(s);
        return failed != 0;
    }
}

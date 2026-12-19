// SPDX-License-Identifier: MIT
//
// `pectin-amdgpu desktop`: extend the macOS desktop onto the RX 460's monitor.
//
// No kernel display driver is involved. The tool asks WindowServer for a virtual
// display the size of the mode `modeset` set, so macOS arranges windows on it like
// any other monitor. ScreenCaptureKit hands over each frame WindowServer
// composites for that display, with the rectangles that changed, and the tool copies
// those rectangles into the scanout surface in VRAM. The CPU moves every pixel.
//
// CGVirtualDisplay is private CoreGraphics API (Chromium's display tests use the
// same interface); it is looked up at run time so a missing class fails cleanly.

#import <CoreGraphics/CoreGraphics.h>
#import <CoreMedia/CoreMedia.h>
#import <CoreVideo/CoreVideo.h>
#import <Foundation/Foundation.h>
#import <ScreenCaptureKit/ScreenCaptureKit.h>

#include "desktop_mac.hpp"

#include <csignal>
#include <cstdlib>
#include <unistd.h>
#include <cstdio>
#include <ctime>

@interface CGVirtualDisplayDescriptor : NSObject
@property(retain, nullable) dispatch_queue_t queue;
@property(retain, nullable) NSString *name;
@property(nonatomic) unsigned int maxPixelsHigh;
@property(nonatomic) unsigned int maxPixelsWide;
@property(nonatomic) CGSize sizeInMillimeters;
@property(nonatomic) unsigned int serialNum;
@property(nonatomic) unsigned int productID;
@property(nonatomic) unsigned int vendorID;
@property(copy, nullable) void (^terminationHandler)(id _Nullable, id _Nullable);
@end

@interface CGVirtualDisplayMode : NSObject
- (instancetype _Nonnull)initWithWidth:(NSUInteger)width height:(NSUInteger)height refreshRate:(CGFloat)refreshRate;
@end

@interface CGVirtualDisplaySettings : NSObject
@property(nonatomic) unsigned int hiDPI;
@property(retain, nonatomic, nullable) NSArray *modes;
@end

@interface CGVirtualDisplay : NSObject
@property(readonly, nonatomic) CGDirectDisplayID displayID;
- (instancetype _Nullable)initWithDescriptor:(CGVirtualDisplayDescriptor *_Nonnull)descriptor;
- (BOOL)applySettings:(CGVirtualDisplaySettings *_Nonnull)settings;
@end

namespace {

const pectin_desktop::Target *g_target = nullptr;
bool g_gpu = false; // frames go by the target's copy_rects (GPU DMA)
uint64_t g_frames = 0, g_pixels = 0, g_idle = 0, g_start_ms = 0;

// ARC may release a local after its last use, even before dispatch_main(); a released
// timer source stops firing. Keep every long-lived object here.
id g_keep[6];

uint64_t now_ms() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return uint64_t(ts.tv_sec) * 1000u + uint64_t(ts.tv_nsec) / 1000000u;
}

// Leave the monitor black rather than frozen on the last desktop frame.
void clear_screen() {
    if (!g_target) return;
    const auto &t = *g_target;
    for (uint32_t y = 0; y < t.height; ++y)
        for (uint32_t x = 0; x < t.width; ++x) t.fb[size_t(y) * t.pitch + x] = 0xff000000u;
    t.flush(t.cookie);
}

// Device memory: aligned 32-bit stores only (memcpy's wide unaligned stores fault on the BAR).
void copy_rect(const uint8_t *base, size_t stride, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    const auto &t = *g_target;
    for (uint32_t row = 0; row < h; ++row) {
        const auto *src = reinterpret_cast<const uint32_t *>(base + size_t(y + row) * stride) + x;
        volatile uint32_t *dst = t.fb + size_t(y + row) * t.pitch + x;
        for (uint32_t i = 0; i < w; ++i) dst[i] = src[i] | 0xff000000u;
    }
    g_pixels += uint64_t(w) * h;
}

} // namespace

@interface PectinFrameSink : NSObject <SCStreamOutput, SCStreamDelegate>
@end

@implementation PectinFrameSink
- (void)stream:(SCStream *)stream didOutputSampleBuffer:(CMSampleBufferRef)sample ofType:(SCStreamOutputType)type {
    if (type != SCStreamOutputTypeScreen || !CMSampleBufferIsValid(sample)) return;
    CFArrayRef infos = CMSampleBufferGetSampleAttachmentsArray(sample, false);
    if (!infos || CFArrayGetCount(infos) < 1) return;
    NSDictionary *info = (__bridge NSDictionary *)CFArrayGetValueAtIndex(infos, 0);
    NSNumber *status = info[SCStreamFrameInfoStatus];
    if (!status || status.integerValue != SCFrameStatusComplete) {
        ++g_idle;
        return;
    }
    CVPixelBufferRef pixels = CMSampleBufferGetImageBuffer(sample);
    if (!pixels) return;
    const auto &t = *g_target;
    CVPixelBufferLockBaseAddress(pixels, kCVPixelBufferLock_ReadOnly);
    const auto *base = static_cast<const uint8_t *>(CVPixelBufferGetBaseAddress(pixels));
    const size_t stride = CVPixelBufferGetBytesPerRow(pixels);
    const uint32_t w = uint32_t(MIN(CVPixelBufferGetWidth(pixels), size_t(t.width)));
    const uint32_t h = uint32_t(MIN(CVPixelBufferGetHeight(pixels), size_t(t.height)));
    NSArray *dirty = info[SCStreamFrameInfoDirtyRects];
    uint32_t rects[64][4];
    unsigned count = 0;
    if (base && dirty.count && g_frames > 0 && dirty.count <= 64) {
        for (NSDictionary *d in dirty) {
            CGRect r;
            if (!CGRectMakeWithDictionaryRepresentation((__bridge CFDictionaryRef)d, &r)) continue;
            r = CGRectIntersection(CGRectIntegral(r), CGRectMake(0, 0, w, h));
            if (CGRectIsEmpty(r)) continue;
            rects[count][0] = uint32_t(r.origin.x);
            rects[count][1] = uint32_t(r.origin.y);
            rects[count][2] = uint32_t(r.size.width);
            rects[count][3] = uint32_t(r.size.height);
            ++count;
        }
    } else if (base) {
        rects[0][0] = rects[0][1] = 0; // first frame, or no usable dirty-rect list: everything
        rects[0][2] = w;
        rects[0][3] = h;
        count = 1;
    }
    if (count && g_gpu && !t.copy_rects(t.cookie, base, stride, rects, count)) {
        fprintf(stderr, "\nGPU copy failed; copying frames with the CPU from now on\n");
        g_gpu = false;
        for (unsigned i = 0; i < count; ++i) copy_rect(base, stride, rects[i][0], rects[i][1], rects[i][2], rects[i][3]);
    } else if (count && g_gpu) {
        for (unsigned i = 0; i < count; ++i) g_pixels += uint64_t(rects[i][2]) * rects[i][3];
    } else {
        for (unsigned i = 0; i < count; ++i) copy_rect(base, stride, rects[i][0], rects[i][1], rects[i][2], rects[i][3]);
    }
    CVPixelBufferUnlockBaseAddress(pixels, kCVPixelBufferLock_ReadOnly);
    if (!g_gpu) t.flush(t.cookie);
    ++g_frames;
}

- (void)stream:(SCStream *)stream didStopWithError:(NSError *)error {
    fprintf(stderr, "\ncapture stopped: %s\n", error.localizedDescription.UTF8String);
    clear_screen();
    exit(1);
}
@end

namespace pectin_desktop {

int run(const Target &target, double fps, bool left) {
    g_target = &target;
    g_gpu = target.copy_rects != nullptr;
    @autoreleasepool {
        Class descriptorClass = NSClassFromString(@"CGVirtualDisplayDescriptor");
        Class displayClass = NSClassFromString(@"CGVirtualDisplay");
        Class settingsClass = NSClassFromString(@"CGVirtualDisplaySettings");
        Class modeClass = NSClassFromString(@"CGVirtualDisplayMode");
        if (!descriptorClass || !displayClass || !settingsClass || !modeClass) {
            fprintf(stderr, "this macOS has no CGVirtualDisplay\n");
            return 1;
        }
        dispatch_queue_t queue = dispatch_queue_create("pectin.amdgpu.desktop", DISPATCH_QUEUE_SERIAL);

        // Mirroring the main display needs no virtual display: WindowServer would composite it for nothing.
        CGDirectDisplayID displayID = CGMainDisplayID();
        if (!target.capture_main) {
            CGVirtualDisplayDescriptor *desc = [[descriptorClass alloc] init];
            desc.queue = queue;
            desc.name = @"Radeon RX 460 (PCIe1)";
            desc.maxPixelsWide = target.width;
            desc.maxPixelsHigh = target.height;
            // About 96 dpi, so macOS picks a 1x scale for the mode.
            desc.sizeInMillimeters = CGSizeMake(target.width * 25.4 / 96.0, target.height * 25.4 / 96.0);
            desc.vendorID = 0x1002;
            desc.productID = 0x67ef;
            desc.serialNum = 0x0460;
            desc.terminationHandler = ^(id, id) {
              fprintf(stderr, "\nWindowServer removed the virtual display\n");
              clear_screen();
              exit(1);
            };
            CGVirtualDisplay *display = [[displayClass alloc] initWithDescriptor:desc];
            g_keep[0] = display;
            if (!display) {
                fprintf(stderr, "WindowServer refused to create a virtual display\n");
                return 1;
            }
            CGVirtualDisplaySettings *settings = [[settingsClass alloc] init];
            settings.hiDPI = 0;
            settings.modes = @[ [[modeClass alloc] initWithWidth:target.width height:target.height refreshRate:60] ];
            if (![display applySettings:settings]) {
                fprintf(stderr, "WindowServer rejected the %ux%u mode\n", target.width, target.height);
                return 1;
            }
            displayID = display.displayID;
            printf("Virtual display %u created at %ux%u; waiting for WindowServer to add it\n", displayID, target.width,
                   target.height);

            // Put it beside the main display, top edges aligned (left with --left).
            for (int attempt = 0; attempt < 50; ++attempt) {
                uint32_t count = 0;
                CGDirectDisplayID online[16];
                CGGetOnlineDisplayList(16, online, &count);
                bool present = false;
                for (uint32_t i = 0; i < count; ++i) present |= online[i] == displayID;
                if (present) break;
                usleep(100000);
            }
            const CGRect main = CGDisplayBounds(CGMainDisplayID());
            const int32_t x = left ? int32_t(main.origin.x) - int32_t(target.width) : int32_t(CGRectGetMaxX(main));
            CGDisplayConfigRef cfg = nullptr;
            if (CGBeginDisplayConfiguration(&cfg) == kCGErrorSuccess) {
                CGConfigureDisplayOrigin(cfg, displayID, x, int32_t(main.origin.y));
                if (CGCompleteDisplayConfiguration(cfg, kCGConfigureForSession) != kCGErrorSuccess)
                    fprintf(stderr, "could not move the display; drag it in System Settings > Displays\n");
            }
        }

        __block SCDisplay *scDisplay = nil;
        for (int attempt = 0; attempt < 50 && !scDisplay; ++attempt) {
            dispatch_semaphore_t done = dispatch_semaphore_create(0);
            __block NSError *failure = nil;
            [SCShareableContent getShareableContentWithCompletionHandler:^(SCShareableContent *content, NSError *error) {
              failure = error;
              for (SCDisplay *d in content.displays)
                  if (d.displayID == displayID) scDisplay = d;
              dispatch_semaphore_signal(done);
            }];
            dispatch_semaphore_wait(done, DISPATCH_TIME_FOREVER);
            if (failure) {
                fprintf(stderr,
                        "ScreenCaptureKit: %s\n"
                        "Allow Screen & System Audio Recording for the app that runs this tool (Terminal) in\n"
                        "System Settings > Privacy & Security, then run it again.\n",
                        failure.localizedDescription.UTF8String);
                return 1;
            }
            if (!scDisplay) usleep(100000);
        }
        if (!scDisplay) {
            fprintf(stderr, "the virtual display never appeared in ScreenCaptureKit\n");
            return 1;
        }

        SCContentFilter *filter = [[SCContentFilter alloc] initWithDisplay:scDisplay excludingWindows:@[]];
        SCStreamConfiguration *config = [[SCStreamConfiguration alloc] init];
        config.width = target.width;
        config.height = target.height;
        config.pixelFormat = kCVPixelFormatType_32BGRA;
        config.minimumFrameInterval = CMTimeMake(1000, int32_t(fps * 1000));
        config.queueDepth = 3;
        config.showsCursor = YES;
        PectinFrameSink *sink = [[PectinFrameSink alloc] init];
        SCStream *stream = [[SCStream alloc] initWithFilter:filter configuration:config delegate:sink];
        g_keep[1] = sink;
        g_keep[2] = stream;
        NSError *error = nil;
        if (![stream addStreamOutput:sink type:SCStreamOutputTypeScreen sampleHandlerQueue:queue error:&error]) {
            fprintf(stderr, "addStreamOutput: %s\n", error.localizedDescription.UTF8String);
            return 1;
        }
        dispatch_semaphore_t started = dispatch_semaphore_create(0);
        __block NSError *startError = nil;
        [stream startCaptureWithCompletionHandler:^(NSError *e) {
          startError = e;
          dispatch_semaphore_signal(started);
        }];
        dispatch_semaphore_wait(started, DISPATCH_TIME_FOREVER);
        if (startError) {
            fprintf(stderr, "startCapture: %s\n", startError.localizedDescription.UTF8String);
            return 1;
        }
        printf("Mirroring display %u to the card at up to %g fps. Arrange it in System Settings > Displays.\n"
               "Ctrl-C to stop.\n",
               displayID, fps);

        signal(SIGINT, SIG_IGN);
        signal(SIGTERM, SIG_IGN);
        dispatch_source_t sigterm = dispatch_source_create(DISPATCH_SOURCE_TYPE_SIGNAL, SIGTERM, 0, queue);
        dispatch_source_set_event_handler(sigterm, ^{
          clear_screen();
          exit(0);
        });
        g_keep[5] = sigterm;
        dispatch_resume(sigterm);
        dispatch_source_t sigint = dispatch_source_create(DISPATCH_SOURCE_TYPE_SIGNAL, SIGINT, 0, queue);
        dispatch_source_set_event_handler(sigint, ^{
          const double secs = double(now_ms() - g_start_ms) / 1000.0;
          printf("\n%llu frames in %.0f s (%.1f fps average; macOS sends frames only when something changes)\n",
                 (unsigned long long)g_frames, secs, secs > 0 ? double(g_frames) / secs : 0.0);
          clear_screen();
          printf("Screen cleared to black\n");
          exit(0);
        });
        g_keep[3] = sigint;
        dispatch_resume(sigint);

        __block uint64_t lastFrames = 0, lastPixels = 0, lastTime = now_ms(), lastSubmits = 0;
        __block double lastGpuMs = 0;
        dispatch_source_t timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, queue);
        dispatch_source_set_timer(timer, dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC), 5 * NSEC_PER_SEC,
                                  NSEC_PER_SEC / 10);
        dispatch_source_set_event_handler(timer, ^{
          const uint64_t t = now_ms(), dt = t - lastTime ? t - lastTime : 1;
          double gpuMs = 0;
          uint64_t submits = 0;
          if (g_gpu && target.gpu_stats) target.gpu_stats(target.cookie, &gpuMs, &submits);
          printf("  %.1f fps, %.1f MB/s to VRAM (%s), %llu frames so far", double(g_frames - lastFrames) * 1000.0 / dt,
                 double(g_pixels - lastPixels) * 4.0 / 1000.0 / dt, g_gpu ? "GPU DMA" : "CPU stores",
                 (unsigned long long)g_frames);
          if (g_gpu) printf("; GPU copies %.1f ms in %llu submissions", gpuMs - lastGpuMs, (unsigned long long)(submits - lastSubmits));
          printf("\n");
          fflush(stdout);
          lastFrames = g_frames;
          lastPixels = g_pixels;
          lastTime = t;
          lastGpuMs = gpuMs;
          lastSubmits = submits;
          if (target.seconds > 0 && double(t - g_start_ms) >= target.seconds * 1000.0) {
              const double secs = double(t - g_start_ms) / 1000.0;
              printf("\n%llu frames in %.0f s (%.1f fps average)\n", (unsigned long long)g_frames, secs,
                     secs > 0 ? double(g_frames) / secs : 0.0);
              clear_screen();
              exit(0);
          }
        });
        g_keep[4] = timer;
        g_start_ms = now_ms();
        dispatch_resume(timer);

        dispatch_main();
    }
}

} // namespace pectin_desktop

// Takes pictures of a still window. They all have to be the same and complete.
// xcrun clang -O2 -fobjc-arc tests/pi/window_pictures.m -framework AppKit -framework QuartzCore -o window_pictures && ./window_pictures
#import <AppKit/AppKit.h>
#import <QuartzCore/QuartzCore.h>
#include <dlfcn.h>

static int check(NSWindow *window, NSView *view, int layers) {
    CGImageRef (*picture)(CGRect, uint32_t, uint32_t, uint32_t) = dlsym(RTLD_DEFAULT, "CGWindowListCreateImage");
    view.layer.sublayers = nil;
    for (int i = 0; i < layers; i++) {
        CAGradientLayer *layer = [CAGradientLayer layer];
        layer.frame = CGRectMake(5 * (i % 20), 3 * (i % 20), 850, 600);
        layer.colors = @[(id)[NSColor colorWithHue:(double)i / layers saturation:1 brightness:1 alpha:0.4].CGColor, (id)NSColor.clearColor.CGColor];
        CALayer *mask = [CALayer layer];
        mask.frame = layer.bounds;
        mask.backgroundColor = NSColor.blackColor.CGColor;
        mask.cornerRadius = 40;
        layer.mask = mask;
        [view.layer addSublayer:layer];
    }
    [CATransaction flush];
    [NSRunLoop.currentRunLoop runUntilDate:[NSDate dateWithTimeIntervalSinceNow:1.5]];
    NSMutableSet<NSData *> *seen = [NSMutableSet set];
    for (int i = 0; i < 20; i++) {
        CGImageRef image = picture(CGRectNull, kCGWindowListOptionIncludingWindow, (uint32_t)window.windowNumber, kCGWindowImageBoundsIgnoreFraming);
        if (!image) return puts("no picture"), 1;
        [seen addObject:CFBridgingRelease(CGDataProviderCopyData(CGImageGetDataProvider(image)))];
        CGImageRelease(image);
    }
    printf("%d layers: %lu different pictures of 20\n", layers, (unsigned long)seen.count);
    return seen.count != 1;
}

int main(void) {
    @autoreleasepool {
        [NSApplication.sharedApplication setActivationPolicy:NSApplicationActivationPolicyAccessory];
        NSWindow *window = [[NSWindow alloc] initWithContentRect:NSMakeRect(60, 60, 1000, 700) styleMask:NSWindowStyleMaskTitled backing:NSBackingStoreBuffered defer:NO];
        window.contentView.wantsLayer = YES;
        window.contentView.layer.backgroundColor = NSColor.whiteColor.CGColor;
        [window orderFrontRegardless];
        int bad = check(window, window.contentView, 1) + check(window, window.contentView, 40);
        return puts(bad ? "FAILED" : "PASS"), bad;
    }
}

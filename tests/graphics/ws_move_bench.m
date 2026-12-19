// ws_move_bench.m - moves one window across the screen for a few seconds, so
// WindowServer's compositor can be timed and sampled (V3D against the RX 580).
//
// Runs on the Pi, in the logged-in user's GUI session. Build there with the
// Command Line Tools and start it through `open`, which works over SSH:
//
//   mkdir -p ~/WSMoveBench.app/Contents/MacOS
//   clang -fobjc-arc -O2 -framework Cocoa -framework QuartzCore -o ~/WSMoveBench.app/Contents/MacOS/WSMoveBench ws_move_bench.m
//   open -W ~/WSMoveBench.app --args SECONDS [WIDTHxHEIGHT [SCREEN]]
//
// SCREEN is an index into NSScreen.screens (0 = the one with the menu bar).
//
// Needs no permission: the app moves only its own window. The window holds a
// static picture (gradient, text) drawn once into its layer, like most app
// windows during a drag, so each step costs the compositor and not the app.
// Writes one result line to /tmp/ws_move_bench.txt: steps asked for, steps
// done, and the CPU time WindowServer used over the run is measured outside
// (top, sample).
#import <Cocoa/Cocoa.h>

@interface BenchView : NSView
@end
@implementation BenchView
- (BOOL)wantsUpdateLayer { return NO; }
- (void)drawRect:(NSRect)dirty {
    NSGradient *g = [[NSGradient alloc] initWithStartingColor:[NSColor systemBlueColor]
                                                  endingColor:[NSColor systemOrangeColor]];
    [g drawInRect:self.bounds angle:30];
    NSDictionary *a = @{NSFontAttributeName : [NSFont systemFontOfSize:28],
                        NSForegroundColorAttributeName : NSColor.whiteColor};
    for (int i = 0; i < 12; ++i)
        [[NSString stringWithFormat:@"WindowServer move bench, line %d", i + 1]
            drawAtPoint:NSMakePoint(24, 24 + 48 * i) withAttributes:a];
}
@end

@interface Bench : NSObject <NSApplicationDelegate>
@property NSWindow *window;
@property NSTimer *timer;
@property double seconds, start, x0, span;
@property long steps;
@end
@implementation Bench
- (void)applicationDidFinishLaunching:(NSNotification *)n {
    NSArray<NSString *> *args = NSProcessInfo.processInfo.arguments;
    self.seconds = args.count > 1 ? args[1].doubleValue : 10;
    if (self.seconds <= 0) self.seconds = 10;
    NSSize size = NSMakeSize(1000, 700);
    if (args.count > 2) {
        NSArray<NSString *> *wh = [args[2] componentsSeparatedByString:@"x"];
        if (wh.count == 2) size = NSMakeSize(wh[0].doubleValue, wh[1].doubleValue);
    }
    NSScreen *on = NSScreen.mainScreen;
    if (args.count > 3) {
        const NSInteger i = args[3].integerValue;
        if (i >= 0 && i < (NSInteger)NSScreen.screens.count) on = NSScreen.screens[i];
    }
    NSRect screen = on.visibleFrame;
    self.x0 = screen.origin.x;
    self.span = MAX(0, screen.size.width - size.width);
    self.window = [[NSWindow alloc]
        initWithContentRect:NSMakeRect(screen.origin.x, screen.origin.y + (screen.size.height - size.height) / 2,
                                       size.width, size.height)
                  styleMask:NSWindowStyleMaskTitled | NSWindowStyleMaskClosable
                    backing:NSBackingStoreBuffered
                      defer:NO];
    self.window.title = @"WindowServer move bench";
    self.window.contentView = [[BenchView alloc] initWithFrame:NSMakeRect(0, 0, size.width, size.height)];
    [self.window makeKeyAndOrderFront:nil];
    [NSApp activateIgnoringOtherApps:YES];
    // Let the first frame land before timing.
    [self performSelector:@selector(go) withObject:nil afterDelay:1.0];
}
- (void)go {
    self.start = CACurrentMediaTime();
    self.timer = [NSTimer scheduledTimerWithTimeInterval:1.0 / 240 target:self selector:@selector(step)
                                                userInfo:nil repeats:YES];
}
- (void)step {
    const double t = CACurrentMediaTime() - self.start;
    if (t >= self.seconds) {
        [self.timer invalidate];
        FILE *f = fopen("/tmp/ws_move_bench.txt", "w");
        if (f) {
            fprintf(f, "WSMoveBench %.1f s, window %.0fx%.0f: %ld moves, %.1f moves/s\n", t,
                    self.window.frame.size.width, self.window.frame.size.height, self.steps, self.steps / t);
            fclose(f);
        }
        [NSApp terminate:nil];
        return;
    }
    // Back and forth across the screen, one pass every 2 s.
    const double phase = fmod(t, 4.0) / 2.0;
    const double x = self.x0 + self.span * (phase < 1 ? phase : 2 - phase);
    [self.window setFrameOrigin:NSMakePoint(round(x), self.window.frame.origin.y)];
    self.steps++;
}
@end

int main(int argc, const char **argv) {
    @autoreleasepool {
        NSApplication *app = NSApplication.sharedApplication;
        Bench *b = [Bench new];
        app.delegate = b;
        app.activationPolicy = NSApplicationActivationPolicyRegular;
        [app run];
    }
    return 0;
}

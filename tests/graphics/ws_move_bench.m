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
// Writes one result line to /tmp/ws_move_bench.txt: moves done, moves/s, and
// the gaps between consecutive moves (median, 95th/99th percentile, worst):
// a move waits for WindowServer, so long gaps are the hitches a person sees
// while dragging. The CPU time WindowServer used is measured outside (top, sample).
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
@property double last;
@property NSMutableData *gaps; // double ms between moves
@end
static int cmp_double(const void *a, const void *b) {
    const double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y;
}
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
    self.last = 0;
    self.gaps = [NSMutableData data];
    self.timer = [NSTimer scheduledTimerWithTimeInterval:1.0 / 240 target:self selector:@selector(step)
                                                userInfo:nil repeats:YES];
}
- (void)step {
    const double t = CACurrentMediaTime() - self.start;
    if (t >= self.seconds) {
        [self.timer invalidate];
        const size_t n = self.gaps.length / sizeof(double);
        double *g = (double *)self.gaps.mutableBytes;
        double p50 = 0, p95 = 0, p99 = 0, worst = 0;
        long over50 = 0;
        if (n) {
            qsort(g, n, sizeof(double), cmp_double);
            p50 = g[n / 2]; p95 = g[(size_t)(n * 0.95)]; p99 = g[(size_t)(n * 0.99)]; worst = g[n - 1];
            for (size_t i = 0; i < n; ++i) over50 += g[i] > 50.0;
        }
        FILE *f = fopen("/tmp/ws_move_bench.txt", "w");
        if (f) {
            fprintf(f, "WSMoveBench %.1f s, window %.0fx%.0f: %ld moves, %.1f moves/s; "
                       "gap ms p50 %.1f p95 %.1f p99 %.1f max %.1f, %ld gaps > 50 ms\n", t,
                    self.window.frame.size.width, self.window.frame.size.height, self.steps, self.steps / t,
                    p50, p95, p99, worst, over50);
            fclose(f);
        }
        [NSApp terminate:nil];
        return;
    }
    // Back and forth across the screen, one pass every 2 s.
    const double phase = fmod(t, 4.0) / 2.0;
    const double x = self.x0 + self.span * (phase < 1 ? phase : 2 - phase);
    [self.window setFrameOrigin:NSMakePoint(round(x), self.window.frame.origin.y)];
    const double now = CACurrentMediaTime();
    if (self.last > 0) {
        const double ms = (now - self.last) * 1000.0;
        [self.gaps appendBytes:&ms length:sizeof(ms)];
    }
    self.last = now;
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

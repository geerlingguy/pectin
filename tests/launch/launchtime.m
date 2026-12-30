// SPDX-License-Identifier: MIT
// How long an app's window or a System Settings pane takes until its picture is complete.
//   launchtime app NAME PATH        starts PATH with open(1) and watches NAME's windows
//   launchtime pane URL             opens a pane in System Settings, which should be running already
//   launchtime mg                   times MobileGestalt's answers and AppKit's first color in this new process
// Build: clang -O2 -fobjc-arc -framework AppKit -framework CoreGraphics launchtime.m -o launchtime
// Reading windows' pictures needs the screen recording permission; without it only the window's time is right.
#import <AppKit/AppKit.h>
#include <CommonCrypto/CommonDigest.h>
#include <dlfcn.h>
#include <spawn.h>
#include <sys/wait.h>
extern char **environ;
static double now(void) { return clock_gettime_nsec_np(CLOCK_UPTIME_RAW) / 1e9; }
typedef CGImageRef (*ImageFn)(CGRect, uint32_t, uint32_t, uint32_t);

static void gestalt(void) {
    void *lib = dlopen("/usr/lib/libMobileGestalt.dylib", RTLD_LAZY);
    CFTypeRef (*copy)(CFStringRef) = (CFTypeRef(*)(CFStringRef))dlsym(lib, "MGCopyAnswer");
    if (!copy) { printf("no MGCopyAnswer\n"); return; }
    for (NSString *key in @[ @"IsVirtualDevice", @"ProductType", @"HWModelStr", @"DeviceHousingColor", @"DeviceColor",
                             @"DeviceEnclosureColor", @"DeviceRGBColor", @"RegionCode", @"RegionInfo", @"SerialNumber",
                             @"DeviceSupportsHDR", @"main-screen-class", @"DeviceClassNumber", @"UniqueDeviceID" ]) {
        double t = now();
        id answer = CFBridgingRelease(copy((__bridge CFStringRef)key));
        BOOL secret = [key isEqual:@"SerialNumber"] || [key isEqual:@"UniqueDeviceID"];
        printf("mg %-22s %8.3f s  %s\n", key.UTF8String, now() - t, !answer ? "none" : secret ? "(set)" : [[answer description] stringByReplacingOccurrencesOfString:@"\n" withString:@" "].UTF8String);
    }
}
// 0.27 us a hash on the Altra when corecrypto's instructions are rewritten, 7.85 when they are emulated
static void crypto(void) {
    uint8_t data[64] = {1}, out[32];
    double t = now();
    for (int i = 0; i < 100000; i++) CC_SHA256(data, 64, out), data[0] = out[0];
    printf("sha256 of 64 bytes           %8.3f us\n", (now() - t) * 10);
}
static void appkit(void) {
    double t = now();
    [NSApplication sharedApplication];
    printf("appkit sharedApplication     %8.3f s\n", now() - t);
    t = now();
    (void)[[NSColor controlAccentColor] colorUsingColorSpace:NSColorSpace.sRGBColorSpace];
    printf("appkit accent color          %8.3f s\n", now() - t);
}

// The largest ordinary window of the app: its number, or 0
static CGWindowID window_of(NSString *name, CGRect *box) {
    NSArray *all = CFBridgingRelease(CGWindowListCopyWindowInfo(kCGWindowListOptionOnScreenOnly, kCGNullWindowID));
    CGWindowID best = 0;
    double area = 100 * 100;
    for (NSDictionary *w in all) {
        CGRect r;
        if (![w[(id)kCGWindowOwnerName] isEqual:name] || [w[(id)kCGWindowLayer] intValue]) continue;
        CGRectMakeWithDictionaryRepresentation((__bridge CFDictionaryRef)w[(id)kCGWindowBounds], &r);
        if (r.size.width * r.size.height <= area) continue;
        area = r.size.width * r.size.height, best = [w[(id)kCGWindowNumber] unsignedIntValue], *box = r;
    }
    return best;
}
enum { W = 200, H = 150 };
static BOOL picture(ImageFn image, CGWindowID id, uint8_t *out) {
    CGImageRef i = image ? image(CGRectNull, 8 /* including window */, id, 1 | 16 /* no frame, nominal size */) : NULL;
    if (!i) return NO;
    CGColorSpaceRef gray = CGColorSpaceCreateDeviceGray();
    CGContextRef c = CGBitmapContextCreate(out, W, H, 8, W, gray, kCGImageAlphaNone);
    CGContextSetInterpolationQuality(c, kCGInterpolationLow);
    CGContextDrawImage(c, CGRectMake(0, 0, W, H), i);
    CGContextRelease(c), CGColorSpaceRelease(gray), CGImageRelease(i);
    return YES;
}
static double differs(const uint8_t *a, const uint8_t *b) {
    int n = 0;
    for (int i = 0; i < W * H; i++) n += abs(a[i] - b[i]) > 10;
    return 100.0 * n / (W * H);
}

static int watch(NSString *owner, NSArray<NSString *> *command, BOOL pane) {
    ImageFn image = (ImageFn)dlsym(RTLD_DEFAULT, "CGWindowListCreateImage");
    enum { MAX = 1200 };
    static uint8_t shot[MAX][W * H], before[W * H];
    static double at[MAX];
    int n = 0;
    CGRect box = CGRectZero;
    CGWindowID old = window_of(owner, &box);
    if (pane && !old) { printf("System Settings has no window\n"); return 1; }
    if (!pane && old) { printf("%s has a window already\n", owner.UTF8String); return 1; }
    BOOL had = pane && picture(image, old, before);
    char *args[8] = {0};
    for (NSUInteger i = 0; i < command.count && i < 7; i++) args[i] = strdup(command[i].UTF8String);
    pid_t child;
    double start = now(), window = pane ? 0 : -1, changed = -1;
    if (posix_spawn(&child, "/usr/bin/open", NULL, NULL, args, environ)) { perror("open"); return 1; }
    // Up to 40 s, or until 4 s pass without a change after the first one
    while (now() - start < 40 && n < MAX) {
        CGWindowID id = window_of(owner, &box);
        double t = now() - start;
        if (id && window < 0) window = t;
        if (id && picture(image, id, shot[n])) {
            const uint8_t *last = n ? shot[n - 1] : had ? before : NULL;
            if (!last || differs(last, shot[n]) > 0.05) at[n++] = t, changed = t;
        }
        if (changed >= 0 && t - changed > 4) break;
        if (window > 0 && !n && t - window > 4) break;
        usleep(15000);
    }
    waitpid(child, NULL, 0);
    printf("window %.2f s, %gx%g", window, box.size.width, box.size.height);
    if (!n) { printf(", no change of the picture seen\n"); return 0; }
    // Complete: from here on at most 1% of the picture differs from the last one
    double complete = at[n - 1], nearly = at[n - 1];
    for (int i = n - 1; i >= 0 && differs(shot[i], shot[n - 1]) <= 1; i--) complete = at[i];
    for (int i = n - 1; i >= 0 && differs(shot[i], shot[n - 1]) <= 10; i--) nearly = at[i];
    printf(", first change %.2f, 90%% %.2f, complete %.2f, last change %.2f (%d changes)\n", at[0], nearly, complete, at[n - 1], n);
    if (getenv("STEPS")) for (int i = 0; i < n; i++) printf("  %.2f s: %.1f%% still to change\n", at[i], differs(shot[i], shot[n - 1]));
    return 0;
}
int main(int argc, char **argv) {
    @autoreleasepool {
        setlinebuf(stdout);
        if (argc == 2 && !strcmp(argv[1], "mg")) { gestalt(); crypto(); appkit(); return 0; }
        if (argc == 3 && !strcmp(argv[1], "pane")) return watch(@"System Settings", @[ @"open", @(argv[2]) ], YES);
        if (argc == 4 && !strcmp(argv[1], "app")) return watch(@(argv[2]), @[ @"open", @(argv[3]) ], NO);
        fprintf(stderr, "usage: launchtime mg | pane URL | app NAME PATH\n");
        return 2;
    }
}

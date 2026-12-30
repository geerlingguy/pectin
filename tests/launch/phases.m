// SPDX-License-Identifier: MIT
// What a small AppKit program pays for as it starts: wall, user and system time and page faults of each step.
//   phases            all steps, in one new process
//   phases PID...     user and system time, page-ins, instructions and cycles that running processes used so far
// Build: clang -O2 -fobjc-arc -framework AppKit -framework Metal -framework QuartzCore phases.m -o phases
#import <AppKit/AppKit.h>
#import <Metal/Metal.h>
#import <QuartzCore/QuartzCore.h>
#include <libproc.h>
#include <mach/mach_time.h>
#include <sys/resource.h>
#include <sys/sysctl.h>
static double wall;
static struct rusage used;
static double seconds(struct timeval t) { return t.tv_sec + t.tv_usec / 1e6; }
static double now(void) { return clock_gettime_nsec_np(CLOCK_UPTIME_RAW) / 1e9; }
static void step(const char *name) {
    struct rusage u;
    double t = now();
    getrusage(RUSAGE_SELF, &u);
    printf("%-34s wall %7.1f ms  user %7.1f  system %7.1f  faults %5ld  page-ins %4ld\n", name, (t - wall) * 1e3,
           (seconds(u.ru_utime) - seconds(used.ru_utime)) * 1e3, (seconds(u.ru_stime) - seconds(used.ru_stime)) * 1e3,
           u.ru_minflt - used.ru_minflt, u.ru_majflt - used.ru_majflt);
    getrusage(RUSAGE_SELF, &used);
    wall = now();
}
static int running(int argc, char **argv) {
    for (int i = 1; i < argc; i++) {
        struct rusage_info_v4 r;
        char name[64] = "?";
        int pid = atoi(argv[i]);
        mach_timebase_info_data_t tb;
        mach_timebase_info(&tb);
        proc_name(pid, name, sizeof name);
        if (proc_pid_rusage(pid, RUSAGE_INFO_V4, (rusage_info_t *)&r)) { printf("%d: can't be read\n", pid); continue; }
        printf("%d %s user %.0f ms system %.0f ms page-ins %llu read %.1f MB instructions %.0fM cycles %.0fM\n", pid, name,
               r.ri_user_time * 1e-6 * tb.numer / tb.denom, r.ri_system_time * 1e-6 * tb.numer / tb.denom, r.ri_pageins,
               r.ri_diskio_bytesread / 1e6, r.ri_instructions / 1e6, r.ri_cycles / 1e6);
    }
    return 0;
}
int main(int argc, char **argv) {
    if (argc > 1) return running(argc, argv);
    @autoreleasepool {
        struct kinfo_proc me;
        size_t size = sizeof me;
        int mib[4] = {CTL_KERN, KERN_PROC, KERN_PROC_PID, getpid()};
        struct timeval t;
        gettimeofday(&t, NULL);
        if (!sysctl(mib, 4, &me, &size, NULL, 0)) wall = now() - (seconds(t) - seconds(me.kp_proc.p_starttime));
        step("start of the process to main()");
        NSArray *all = MTLCopyAllDevices();
        step("MTLCopyAllDevices");
        id<MTLDevice> device = MTLCreateSystemDefaultDevice();
        step("MTLCreateSystemDefaultDevice");
        id<MTLCommandQueue> queue = [device newCommandQueue];
        step("newCommandQueue");
        id<MTLCommandBuffer> work = [queue commandBuffer];
        [work commit];
        [work waitUntilCompleted];
        step("an empty command buffer");
        [NSApplication sharedApplication];
        step("sharedApplication");
        [NSApp setActivationPolicy:NSApplicationActivationPolicyAccessory];
        [NSApp finishLaunching];
        step("finishLaunching");
        NSWindow *w = [[NSWindow alloc] initWithContentRect:NSMakeRect(200, 200, 400, 300) styleMask:NSWindowStyleMaskTitled backing:NSBackingStoreBuffered defer:NO];
        step("a window");
        NSStackView *stack = [NSStackView stackViewWithViews:@[ [NSTextField labelWithString:@"A label"], [NSButton buttonWithTitle:@"A button" target:nil action:nil],
                                                               [NSSwitch new], [NSSlider new], [NSPopUpButton new] ]];
        stack.orientation = NSUserInterfaceLayoutOrientationVertical;
        w.contentView = stack;
        step("five controls");
        [w orderFrontRegardless];
        [w displayIfNeeded];
        [CATransaction flush];
        step("on screen and drawn");
        [[NSRunLoop currentRunLoop] runUntilDate:[NSDate dateWithTimeIntervalSinceNow:0.2]];
        step("200 ms of the run loop");
        printf("%lu devices:", all.count);
        for (id<MTLDevice> d in all) printf(" %s;", d.name.UTF8String);
        printf(" default %s\n", device.name.UTF8String);
    }
    return 0;
}

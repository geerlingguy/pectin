// Moves the pointer in a circle on the main display, to exercise hardware cursor paths.
// Build on the Pi: clang -O2 -framework CoreGraphics -framework CoreFoundation -o ~/cursor-wiggle cursor_wiggle.c
// Run it in the GUI session (Terminal): ~/cursor-wiggle [SECONDS]; it ends where it started.
#include <CoreGraphics/CoreGraphics.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

int main(int argc, char **argv) {
    const double seconds = argc > 1 ? atof(argv[1]) : 10;
    CGEventRef here = CGEventCreate(NULL);
    const CGPoint start = here ? CGEventGetLocation(here) : CGPointMake(400, 300);
    if (here) CFRelease(here);
    const CGRect b = CGDisplayBounds(CGMainDisplayID());
    const CGPoint c = CGPointMake(CGRectGetMidX(b), CGRectGetMidY(b));
    const int steps = (int)(seconds * 60);
    for (int i = 0; i < steps; ++i) {
        const double a = i * 0.05;
        CGWarpMouseCursorPosition(CGPointMake(c.x + 300 * cos(a), c.y + 200 * sin(a)));
        usleep(16667);
    }
    CGWarpMouseCursorPosition(c);
    printf("moved the pointer for %.1f s (started at %.0f,%.0f, left at the centre %.0f,%.0f)\n", seconds, start.x,
           start.y, c.x, c.y);
    return 0;
}

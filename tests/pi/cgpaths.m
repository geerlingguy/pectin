// SPDX-License-Identifier: GPL-3.0-or-later
// Draws what web pages draw through Core Graphics' GPU path (an IOSurface context, as WebKit uses) and in software, and compares them.
// clang -fobjc-arc cgpaths.m -o cgpaths -framework Foundation -framework CoreGraphics -framework IOSurface -framework ImageIO
#import <Foundation/Foundation.h>
#import <CoreGraphics/CoreGraphics.h>
#import <ImageIO/ImageIO.h>
#import <IOSurface/IOSurface.h>
#include <mach-o/dyld.h>
extern CGContextRef CGIOSurfaceContextCreate(IOSurfaceRef, size_t, size_t, size_t, size_t, CGColorSpaceRef, CGBitmapInfo);
enum { N = 128 };
static CGImageRef gPicture;
static void bars(CGContextRef c) {   // a menu icon: three bars with round ends, 24 units wide
    for (int i = 0; i < 3; i++) {
        CGFloat y = 5 + 6 * i;
        CGContextMoveToPoint(c, 20, y);
        CGContextAddLineToPoint(c, 4, y);
        CGContextAddArc(c, 4, y + 1, 1, -M_PI_2, M_PI_2, 1);
        CGContextAddLineToPoint(c, 20, y + 2);
        CGContextAddArc(c, 20, y + 1, 1, M_PI_2, -M_PI_2, 1);
        CGContextClosePath(c);
    }
}
static void lens(CGContextRef c) {   // a search icon: a ring with a handle
    CGContextAddEllipseInRect(c, CGRectMake(3, 3, 14, 14));
    CGContextAddEllipseInRect(c, CGRectMake(5, 5, 10, 10));
    CGContextMoveToPoint(c, 15, 16); CGContextAddLineToPoint(c, 21, 22);
    CGContextAddLineToPoint(c, 22, 21); CGContextAddLineToPoint(c, 16, 15); CGContextClosePath(c);
}
static void unit(CGContextRef c) { CGContextScaleCTM(c, N / 24.0, N / 24.0); }
static void draw(CGContextRef c, int k) {
    CGContextSetRGBFillColor(c, 1, 1, 1, 1); CGContextFillRect(c, CGRectMake(0, 0, N, N));
    CGContextSetRGBFillColor(c, 0.06, 0.06, 0.06, 1);
    CGRect all = CGRectMake(0, 0, N, N);
    switch (k) {
        case 0: CGContextFillRect(c, CGRectMake(20, 20, 50, 60)); break;
        case 1: unit(c); bars(c); CGContextFillPath(c); break;
        case 2: unit(c); lens(c); CGContextEOFillPath(c); break;
        case 3: CGContextScaleCTM(c, 2, 2); bars(c); CGContextFillPath(c); break;
        case 4: CGContextTranslateCTM(c, 10.25, 7.5); CGContextScaleCTM(c, 1, 1); lens(c); CGContextEOFillPath(c); break;
        case 5: CGContextFillEllipseInRect(c, CGRectMake(48, 48, 6, 6)); CGContextFillEllipseInRect(c, CGRectMake(48, 60, 6, 6)); CGContextFillEllipseInRect(c, CGRectMake(48, 72, 6, 6)); break;
        case 6: CGContextAddEllipseInRect(c, CGRectMake(14, 14, 100, 100)); CGContextClip(c); CGContextDrawImage(c, all, gPicture); break;
        case 7: { CGPathRef p = CGPathCreateWithRoundedRect(CGRectMake(14, 14, 100, 60), 12, 12, NULL);
                  CGContextAddPath(c, p); CGContextClip(c); CGContextDrawImage(c, all, gPicture); CGPathRelease(p); break; }
        case 8: CGContextSetAlpha(c, 0.5); CGContextBeginTransparencyLayer(c, NULL); unit(c); bars(c); CGContextFillPath(c); CGContextEndTransparencyLayer(c); break;
        case 9: unit(c); CGContextSetLineWidth(c, 1.5); CGContextAddEllipseInRect(c, CGRectMake(4, 4, 16, 16)); CGContextStrokePath(c); break;
        case 10: unit(c); lens(c); CGContextEOClip(c); CGContextFillRect(c, CGRectMake(0, 0, 24, 24)); break;
        case 11: CGContextDrawImage(c, CGRectMake(10.5, 20.25, 70, 50), gPicture); break;
        case 12: { CGFloat m[] = { 1, 0, 0, 1, 0, 0, 1, 1 }; CGColorSpaceRef s = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
                  CGGradientRef g = CGGradientCreateWithColorComponents(s, m, NULL, 2);
                  unit(c); bars(c); CGContextClip(c); CGContextDrawLinearGradient(c, g, CGPointZero, CGPointMake(24, 0), 0); CGGradientRelease(g); CGColorSpaceRelease(s); break; }
        case 13: unit(c); CGContextSetShadow(c, CGSizeMake(3, 3), 4); bars(c); CGContextFillPath(c); break;
    }
}
static const char *kName[] = { "rect", "bars", "lens even-odd", "bars at 2x", "lens at 1x, off grid", "three dots", "picture in a circle",
    "picture in a rounded rect", "bars in a layer", "ring stroke", "lens as clip", "picture", "gradient in bars", "bars with shadow" };
static void save(const uint8_t *px, size_t stride, CGColorSpaceRef cs, NSString *path) {
    CGContextRef c = CGBitmapContextCreate((void *)px, N, N, 8, stride, cs, kCGImageAlphaPremultipliedFirst | kCGBitmapByteOrder32Little);
    CGImageRef i = CGBitmapContextCreateImage(c);
    CGImageDestinationRef d = CGImageDestinationCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:path], CFSTR("public.png"), 1, NULL);
    CGImageDestinationAddImage(d, i, NULL); CGImageDestinationFinalize(d);
    CFRelease(d); CGImageRelease(i); CGContextRelease(c);
}
int main(int argc, char **argv) { @autoreleasepool {
    NSString *out = argc > 1 ? @(argv[1]) : @".";
    const CGBitmapInfo info = kCGImageAlphaPremultipliedFirst | kCGBitmapByteOrder32Little;
    CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    CGContextRef p = CGBitmapContextCreate(NULL, 64, 64, 8, 0, cs, info);
    for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) { CGContextSetRGBFillColor(p, x / 7.0, y / 7.0, (x ^ y) & 1, 1); CGContextFillRect(p, CGRectMake(x * 8, y * 8, 8, 8)); }
    gPicture = CGBitmapContextCreateImage(p);
    int bad = 0;
    for (int k = 0; k < (int)(sizeof(kName) / sizeof(*kName)); k++) {
        IOSurfaceRef s = IOSurfaceCreate((__bridge CFDictionaryRef)@{ (id)kIOSurfaceWidth: @(N), (id)kIOSurfaceHeight: @(N), (id)kIOSurfaceBytesPerElement: @4, (id)kIOSurfacePixelFormat: @((uint32_t)'BGRA') });
        CGContextRef g = CGIOSurfaceContextCreate(s, N, N, 8, 32, cs, info), b = CGBitmapContextCreate(NULL, N, N, 8, 0, cs, info);
        if (!g) { printf("no IOSurface context\n"); return 2; }
        const CFAbsoluteTime t = CFAbsoluteTimeGetCurrent();
        draw(g, k); CGContextFlush(g); draw(b, k);
        IOSurfaceLock(s, kIOSurfaceLockReadOnly, NULL);
        const double ms = (CFAbsoluteTimeGetCurrent() - t) * 1000;
        const uint8_t *x = IOSurfaceGetBaseAddress(s), *y = CGBitmapContextGetData(b);
        const size_t xs = IOSurfaceGetBytesPerRow(s), ys = CGBitmapContextGetBytesPerRow(b);
        int most = 0, off = 0, ink = 0, want = 0;
        for (int j = 0; j < N; j++) for (int i = 0; i < N; i++) {
            int d = 0;
            for (int q = 0; q < 4; q++) d = MAX(d, abs(x[j * xs + i * 4 + q] - y[j * ys + i * 4 + q]));
            most = MAX(most, d); off += d > 48; ink += x[j * xs + i * 4 + 1] < 200; want += y[j * ys + i * 4 + 1] < 200;
        }
        const int fail = off > N; bad += fail;   // edges may differ a little
        printf("%s %2d %-26s max difference %3d, %5d pixels off, dark pixels %5d of %5d, %.0f ms\n", fail ? "FAIL" : "ok  ", k, kName[k], most, off, ink, want, ms);
        save(x, xs, cs, [out stringByAppendingFormat:@"/%02d-gpu.png", k]); save(y, ys, cs, [out stringByAppendingFormat:@"/%02d-cpu.png", k]);
        IOSurfaceUnlock(s, kIOSurfaceLockReadOnly, NULL); CGContextRelease(g); CGContextRelease(b); CFRelease(s);
    }
    int seen = 0;
    for (uint32_t i = 0; i < _dyld_image_count(); i++) if (strstr(_dyld_get_image_name(i), "Pectin")) { printf("loaded %s\n", _dyld_get_image_name(i)); seen = 1; }
    printf("RESULT: %d failed%s\n", bad, seen ? "" : ", but no Pectin plug-in is loaded: this may be software drawing");
    return bad != 0;
} }

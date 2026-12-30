// Views inherit the texture swizzle unless they supply their own. Reject invalid swizzles.
// Textures made for a CAMetalLayer, and their views, say so.
#import <Foundation/Foundation.h>
#import <IOSurface/IOSurface.h>
#import <Metal/Metal.h>
#import <objc/runtime.h>
#import <objc/message.h>
#include <dlfcn.h>
static int fails = 0;
#define CHECK(c, ...) do { if (c) printf("ok   " __VA_ARGS__); else { printf("FAIL " __VA_ARGS__); ++fails; } printf("\n"); } while (0)
static uint32_t pk(MTLTextureSwizzleChannels c) { return c.red | c.green << 8 | c.blue << 16 | (uint32_t)c.alpha << 24; }
@interface NSObject (Drawable)
- (BOOL)isDrawable;
- (void)setIsDrawable:(BOOL)drawable;
@end
int main(int argc, char **argv) { setbuf(stdout, NULL); @autoreleasepool {
  if (argc < 2 || !dlopen(argv[1], RTLD_NOW)) { printf("dlopen failed: %s\n", dlerror()); return 2; }
  id<MTLDevice> dev = (__bridge id)CFBridgingRetain(class_createInstance(objc_getClass(PECTIN_DEVICE_CLASS), 0));
  CHECK(((BOOL (*)(id, SEL))objc_msgSend)(dev, NSSelectorFromString(@"supportsTextureSwizzle")), "supportsTextureSwizzle YES");
  MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm width:16 height:8 mipmapped:NO];
  td.usage = MTLTextureUsageShaderRead | MTLTextureUsagePixelFormatView;
  id<MTLTexture> plain = [dev newTextureWithDescriptor:td];
  CHECK(plain && pk(plain.swizzle) == 0x05040302u, "a texture without a swizzle reports the identity (%08x)", pk(plain.swizzle));
  td.swizzle = MTLTextureSwizzleChannelsMake(MTLTextureSwizzleBlue, MTLTextureSwizzleOne, MTLTextureSwizzleRed, MTLTextureSwizzleGreen);
  id<MTLTexture> t = [dev newTextureWithDescriptor:td];
  CHECK(t && pk(t.swizzle) == 0x03020104u, "the descriptor's swizzle is kept (%08x)", t ? pk(t.swizzle) : 0);
  uint32_t *sw = (uint32_t *)((uint8_t *)(__bridge void *)t + ivar_getOffset(class_getInstanceVariable(objc_getClass("PectinV3DTexture"), "_rvSwizzle")));
  CHECK(*sw == 0x03020104u, "and goes to the GPU bindings (_rvSwizzle %08x)", *sw);
  id<MTLTexture> v = [t newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureType2D levels:NSMakeRange(0, 1)
                                                slices:NSMakeRange(0, 1)
                                               swizzle:MTLTextureSwizzleChannelsMake(MTLTextureSwizzleAlpha, MTLTextureSwizzleRed, MTLTextureSwizzleZero, MTLTextureSwizzleBlue)];
  CHECK(v && v != t && pk(v.swizzle) == 0x04000205u, "a view made with a swizzle has it, replacing the texture's (%08x)", v ? pk(v.swizzle) : 0);
  id<MTLTexture> v2 = [t newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm_sRGB];
  CHECK(v2 && pk(v2.swizzle) == 0x03020104u, "a view made without one keeps the texture's (%08x)", v2 ? pk(v2.swizzle) : 0);
  id<MTLTexture> v3 = [t newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureType2D levels:NSMakeRange(0, 1) slices:NSMakeRange(0, 1)];
  CHECK(v3 && pk(v3.swizzle) == 0x03020104u, "so does the levels/slices form (%08x)", v3 ? pk(v3.swizzle) : 0);
  id<MTLTexture> v4 = [t newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureType2D levels:NSMakeRange(0, 1)
                                                 slices:NSMakeRange(0, 1) swizzle:MTLTextureSwizzleChannelsMake(2, 3, 4, 5)];
  CHECK(v4 && v4 != t && pk(v4.swizzle) == 0x05040302u, "a view with the identity swizzle of a swizzled texture is unswizzled (%08x)", v4 ? pk(v4.swizzle) : 0);
  id<MTLTexture> v5 = [plain newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureType2D levels:NSMakeRange(0, 1)
                                                     slices:NSMakeRange(0, 1) swizzle:MTLTextureSwizzleChannelsMake(2, 3, 4, 5)];
  CHECK(v5 == plain, "the same format, levels and swizzle: the texture itself");
  id<MTLTexture> bad = [plain newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureType2D levels:NSMakeRange(0, 1)
                                                      slices:NSMakeRange(0, 1) swizzle:MTLTextureSwizzleChannelsMake(2, 3, 9, 5)];
  CHECK(!bad, "a view with a channel value above 5 is refused");
  td.swizzle = MTLTextureSwizzleChannelsMake(2, 7, 4, 5);
  id<MTLTexture> badt = [dev newTextureWithDescriptor:td];
  CHECK(!badt, "a descriptor with a channel value above 5 is refused");
  td.swizzle = MTLTextureSwizzleChannelsMake(2, 3, 4, 5);
  td.pixelFormat = MTLPixelFormatBGRA8Unorm;
  IOSurfaceRef surface = IOSurfaceCreate((__bridge CFDictionaryRef)@{
      (id)kIOSurfaceWidth: @16, (id)kIOSurfaceHeight: @8, (id)kIOSurfaceBytesPerElement: @4, (id)kIOSurfacePixelFormat: @((uint32_t)'BGRA')});
  for (int marked = 0; marked < 2; ++marked) {
    [(NSObject *)td setIsDrawable:marked];
    const char *kind = marked ? "layer" : "plain";
    id<MTLTexture> layer = [dev newTextureWithDescriptor:td iosurface:surface plane:0], own = [dev newTextureWithDescriptor:td];
    id<MTLTexture> view = [layer newTextureViewWithPixelFormat:MTLPixelFormatBGRA8Unorm_sRGB];
    CHECK(layer && [(NSObject *)layer isDrawable] == marked, "%s descriptor: IOSurface texture", kind);
    CHECK(view && view != layer && [(NSObject *)view isDrawable] == marked, "%s descriptor: view of it", kind);
    CHECK(own && [(NSObject *)own isDrawable] == marked, "%s descriptor: texture with its own memory", kind);
  }
  CFRelease(surface);
  printf("%s\n", fails ? "FAILED" : "PASSED");
  return fails ? 1 : 0;
}}

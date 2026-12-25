// Host test of texture types: 1D arrays, 2D arrays, 3D and cube textures are made with their
// type, depth / array length and every image (per level, one after the other); uploads and
// read-backs address array slices, cube faces and 3D depth planes; views take slice ranges and the
// type changes Metal allows; cube arrays hold 6 images per cube; multisample arrays are refused; sampler states keep
// the r address mode and the compare function. What shaders read, sample, compare and write is
// checked on V3D against Apple's output by test_mfcs test_texture_types.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <objc/runtime.h>
#import <objc/message.h>
#include <dlfcn.h>
static int fails = 0;
#define CHECK(c, ...) do { if (c) printf("ok   " __VA_ARGS__); else { printf("FAIL " __VA_ARGS__); ++fails; } printf("\n"); } while (0)
static void pat(uint8_t *p, size_t n, unsigned seed) { for (size_t i = 0; i < n; ++i) p[i] = (uint8_t)(i * 7 + seed * 31 + (i >> 3)); }
static id ivar_obj(id o, const char *name) { return o; (void)name; }
static uint8_t ivar_u8(id o, const char *cls, const char *name) {
  return *((uint8_t *)(__bridge void *)o + ivar_getOffset(class_getInstanceVariable(objc_getClass(cls), name)));
}
static void astc8(id<MTLDevice> dev) {
  MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatASTC_8x8_sRGB
                                                                          width:128 height:128 mipmapped:YES];
  d.usage = MTLTextureUsageShaderRead | MTLTextureUsagePixelFormatView;
  id<MTLTexture> tex = [dev newTextureWithDescriptor:d];
  CHECK(tex && tex.mipmapLevelCount == 8 && tex.width == 128 && tex.height == 128, "ASTC dimensions are texels");
  uint8_t bytes[4096], out[4096];
  for (unsigned l = 0; l < 8; ++l) {
    unsigned n = 128 >> l;
    pat(bytes, sizeof(bytes), l);
    [tex replaceRegion:MTLRegionMake2D(0, 0, n, n) mipmapLevel:l withBytes:bytes bytesPerRow:16 * ((n + 7) / 8)];
  }
  for (unsigned l = 0; l < 8; ++l) {
    unsigned n = 128 >> l, blocks = (n + 7) / 8;
    pat(bytes, sizeof(bytes), l);
    memset(out, 0, sizeof(out));
    [tex getBytes:out bytesPerRow:16 * blocks fromRegion:MTLRegionMake2D(0, 0, n, n) mipmapLevel:l];
    CHECK(!memcmp(out, bytes, 16 * blocks * blocks), "ASTC level %u retains whole blocks", l);
  }
  id<MTLTexture> view = [tex newTextureViewWithPixelFormat:MTLPixelFormatASTC_8x8_LDR];
  pat(bytes, sizeof(bytes), 0);
  [view getBytes:out bytesPerRow:16 fromRegion:MTLRegionMake2D(8, 16, 8, 8) mipmapLevel:0];
  CHECK(view && !memcmp(out, bytes + 2 * 256 + 16, 16), "ASTC linear view reads the same block");
  CHECK(![tex newTextureViewWithPixelFormat:MTLPixelFormatRGBA32Float], "ASTC blocks are not 16-byte pixels");
}
static void astc_sizes(id<MTLDevice> dev) {
  static const struct { MTLPixelFormat f; unsigned w, h; } sizes[] = {
    { MTLPixelFormatASTC_4x4_LDR, 4, 4 }, { MTLPixelFormatASTC_5x4_sRGB, 5, 4 }, { MTLPixelFormatASTC_5x5_LDR, 5, 5 },
    { MTLPixelFormatASTC_6x5_sRGB, 6, 5 }, { MTLPixelFormatASTC_6x6_LDR, 6, 6 }, { MTLPixelFormatASTC_8x5_sRGB, 8, 5 },
    { MTLPixelFormatASTC_8x6_LDR, 8, 6 }, { MTLPixelFormatASTC_10x5_sRGB, 10, 5 }, { MTLPixelFormatASTC_10x6_LDR, 10, 6 },
    { MTLPixelFormatASTC_10x8_sRGB, 10, 8 }, { MTLPixelFormatASTC_10x10_LDR, 10, 10 },
    { MTLPixelFormatASTC_12x10_sRGB, 12, 10 }, { MTLPixelFormatASTC_12x12_LDR, 12, 12 },
  };
  CHECK(((BOOL (*)(id, SEL))objc_msgSend)(dev, sel_registerName("isASTCPixelFormatsSupported")), "ASTC support is reported");
  for (unsigned i = 0; i < sizeof(sizes) / sizeof(sizes[0]); ++i) {
    const unsigned w = sizes[i].w, h = sizes[i].h, bw = (61 + w - 1) / w, bh = (31 + h - 1) / h;
    MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:sizes[i].f width:61 height:31 mipmapped:NO];
    d.usage = MTLTextureUsageShaderRead;
    id<MTLTexture> tex = [dev newTextureWithDescriptor:d];
    uint8_t bytes[16 * 16 * 8], out[16 * 16 * 8], last[16];
    pat(bytes, sizeof(bytes), i); memset(out, 0, sizeof(out));
    [tex replaceRegion:MTLRegionMake2D(0, 0, 61, 31) mipmapLevel:0 withBytes:bytes bytesPerRow:16 * bw];
    [tex getBytes:out bytesPerRow:16 * bw fromRegion:MTLRegionMake2D(0, 0, 61, 31) mipmapLevel:0];
    const unsigned x = (bw - 1) * w, y = (bh - 1) * h;
    [tex getBytes:last bytesPerRow:16 fromRegion:MTLRegionMake2D(x, y, 61 - x, 31 - y) mipmapLevel:0];
    CHECK(tex && !memcmp(out, bytes, 16 * bw * bh) && !memcmp(last, bytes + 16 * (bw * bh - 1), 16),
          "ASTC %ux%u: %ux%u blocks and the partial last one", w, h, bw, bh);
  }
}

int main(int argc, char **argv) { setbuf(stdout, NULL); @autoreleasepool {
  if (argc < 2 || !dlopen(argv[1], RTLD_NOW)) { printf("dlopen failed: %s\n", dlerror()); return 2; }
  id<MTLDevice> dev = (__bridge id)CFBridgingRetain(class_createInstance(objc_getClass(PECTIN_DEVICE_CLASS), 0));
  (void)ivar_obj;
  astc8(dev);
  astc_sizes(dev);
  /* 2D array 5x4, 3 slices */
  MTLTextureDescriptor *td = [MTLTextureDescriptor new];
  td.textureType = MTLTextureType2DArray; td.pixelFormat = MTLPixelFormatRGBA8Unorm; td.width = 5; td.height = 4; td.arrayLength = 3;
  td.usage = MTLTextureUsageShaderRead | MTLTextureUsagePixelFormatView;
  id<MTLTexture> a = [dev newTextureWithDescriptor:td];
  CHECK(a && a.textureType == MTLTextureType2DArray && a.arrayLength == 3 && a.depth == 1,
        "2D array: type %lu, array length %lu, depth %lu", (unsigned long)a.textureType, (unsigned long)a.arrayLength, (unsigned long)a.depth);
  uint8_t s1[5 * 4 * 4], s2[5 * 4 * 4], got[5 * 4 * 4];
  pat(s1, sizeof(s1), 1); pat(s2, sizeof(s2), 2);
  [a replaceRegion:MTLRegionMake2D(0, 0, 5, 4) mipmapLevel:0 slice:1 withBytes:s1 bytesPerRow:20 bytesPerImage:80];
  [a replaceRegion:MTLRegionMake2D(0, 0, 5, 4) mipmapLevel:0 slice:2 withBytes:s2 bytesPerRow:20 bytesPerImage:80];
  memset(got, 0xee, sizeof(got));
  [a getBytes:got bytesPerRow:20 bytesPerImage:80 fromRegion:MTLRegionMake2D(0, 0, 5, 4) mipmapLevel:0 slice:1];
  CHECK(!memcmp(got, s1, sizeof(got)), "slice 1 reads back what was uploaded to it");
  [a getBytes:got bytesPerRow:20 bytesPerImage:80 fromRegion:MTLRegionMake2D(0, 0, 5, 4) mipmapLevel:0 slice:2];
  CHECK(!memcmp(got, s2, sizeof(got)), "slice 2 too");
  uint8_t zero[sizeof(got)] = { 0 };
  [a getBytes:got bytesPerRow:20 bytesPerImage:80 fromRegion:MTLRegionMake2D(0, 0, 5, 4) mipmapLevel:0 slice:0];
  CHECK(!memcmp(got, zero, sizeof(got)), "slice 0 is untouched");
  id<MTLTexture> v = [a newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureType2D levels:NSMakeRange(0, 1) slices:NSMakeRange(2, 1)];
  memset(got, 0, sizeof(got));
  [v getBytes:got bytesPerRow:20 fromRegion:MTLRegionMake2D(0, 0, 5, 4) mipmapLevel:0];
  CHECK(v && v.textureType == MTLTextureType2D && !memcmp(got, s2, sizeof(got)), "a 2D view of slice 2 is slice 2");
  id<MTLTexture> va = [a newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureType2DArray levels:NSMakeRange(0, 1) slices:NSMakeRange(1, 2)];
  [va getBytes:got bytesPerRow:20 bytesPerImage:80 fromRegion:MTLRegionMake2D(0, 0, 5, 4) mipmapLevel:0 slice:1];
  CHECK(va && va.arrayLength == 2 && !memcmp(got, s2, sizeof(got)), "a 2D array view of slices 1-2: its slice 1 is slice 2");
  CHECK(![a newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureTypeCube levels:NSMakeRange(0, 1) slices:NSMakeRange(0, 3)],
        "a cube view of 3 slices is refused");
  CHECK(![a newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureType2DArray levels:NSMakeRange(0, 1) slices:NSMakeRange(2, 2)],
        "a slice range past the end is refused");
  CHECK(![a newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureType3D levels:NSMakeRange(0, 1) slices:NSMakeRange(0, 1)],
        "a 3D view of a 2D array is refused");
  id<MTLTexture> same = [a newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm];
  CHECK(same && same.textureType == MTLTextureType2DArray && same.arrayLength == 3, "a format view keeps the type and every slice");

  /* 3D 4x3x5, 2 levels (4x3x5, 2x1x2) */
  td = [MTLTextureDescriptor new];
  td.textureType = MTLTextureType3D; td.pixelFormat = MTLPixelFormatRGBA8Unorm; td.width = 4; td.height = 3; td.depth = 5; td.mipmapLevelCount = 2;
  id<MTLTexture> t3 = [dev newTextureWithDescriptor:td];
  CHECK(t3 && t3.textureType == MTLTextureType3D && t3.depth == 5 && t3.arrayLength == 1 && t3.mipmapLevelCount == 2,
        "3D: type %lu, depth %lu, levels %lu", (unsigned long)t3.textureType, (unsigned long)t3.depth, (unsigned long)t3.mipmapLevelCount);
  uint8_t v3[4 * 3 * 4 * 3], g3[sizeof(v3)];
  pat(v3, sizeof(v3), 3);
  [t3 replaceRegion:MTLRegionMake3D(0, 0, 1, 4, 3, 3) mipmapLevel:0 slice:0 withBytes:v3 bytesPerRow:16 bytesPerImage:48];
  memset(g3, 0, sizeof(g3));
  [t3 getBytes:g3 bytesPerRow:16 bytesPerImage:48 fromRegion:MTLRegionMake3D(0, 0, 1, 4, 3, 3) mipmapLevel:0 slice:0];
  CHECK(!memcmp(g3, v3, sizeof(g3)), "depth planes 1-3 read back what was uploaded");
  uint8_t p2[48];
  [t3 getBytes:p2 bytesPerRow:16 fromRegion:MTLRegionMake3D(0, 0, 2, 4, 3, 1) mipmapLevel:0];
  CHECK(!memcmp(p2, v3 + 48, 48), "the region form without bytesPerImage reads plane 2");
  uint8_t l1[2 * 1 * 4 * 2], gl1[sizeof(l1)];
  pat(l1, sizeof(l1), 4);
  [t3 replaceRegion:MTLRegionMake3D(0, 0, 0, 2, 1, 2) mipmapLevel:1 slice:0 withBytes:l1 bytesPerRow:8 bytesPerImage:8];
  [t3 getBytes:gl1 bytesPerRow:8 bytesPerImage:8 fromRegion:MTLRegionMake3D(0, 0, 0, 2, 1, 2) mipmapLevel:1 slice:0];
  CHECK(!memcmp(gl1, l1, sizeof(l1)), "level 1 (2x1, 2 planes) too");
  [t3 getBytes:g3 bytesPerRow:16 bytesPerImage:48 fromRegion:MTLRegionMake3D(0, 0, 1, 4, 3, 3) mipmapLevel:0 slice:0];
  CHECK(!memcmp(g3, v3, sizeof(g3)), "and level 0 is unchanged by it");
  memset(g3, 0x5a, sizeof(g3));
  [t3 getBytes:g3 bytesPerRow:16 bytesPerImage:48 fromRegion:MTLRegionMake3D(0, 0, 4, 4, 3, 2) mipmapLevel:0 slice:0];
  CHECK(g3[0] == 0x5a, "planes past the depth are refused (nothing copied)");
  CHECK(![t3 newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureType2D levels:NSMakeRange(0, 1) slices:NSMakeRange(0, 1)],
        "a 2D view of a 3D texture is refused");
  id<MTLTexture> t3v = [t3 newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureType3D levels:NSMakeRange(1, 1) slices:NSMakeRange(0, 1)];
  CHECK(t3v && t3v.depth == 2 && t3v.width == 2, "a 3D view of level 1 is 2x1x2 (%lux%lux%lu)", (unsigned long)t3v.width,
        (unsigned long)t3v.height, (unsigned long)t3v.depth);
  memset(gl1, 0, sizeof(gl1));
  [t3v getBytes:gl1 bytesPerRow:8 bytesPerImage:8 fromRegion:MTLRegionMake3D(0, 0, 0, 2, 1, 2) mipmapLevel:0 slice:0];
  CHECK(!memcmp(gl1, l1, sizeof(l1)), "and reads level 1");

  // Check a padded read at a nonzero origin against the original input,
  // so equal addressing errors in upload and download cannot cancel.
  uint8_t expected[64], padded[64];
  memset(expected, 0xee, sizeof expected);
  memset(padded, 0xee, sizeof padded);
  for (int plane = 0; plane < 2; ++plane)
    for (int row = 0; row < 2; ++row)
      memcpy(expected + plane * 32 + row * 12, v3 + plane * 48 + 20 + row * 16, 8);
  [t3 getBytes:padded bytesPerRow:12 bytesPerImage:32 fromRegion:MTLRegionMake3D(1,1,1,2,2,2) mipmapLevel:0 slice:0];
  CHECK(!memcmp(padded, expected, sizeof padded), "3D copy preserves gaps in host rows and images");
  // Invalid requests must leave the entire destination alone.
  memset(expected, 0xee, sizeof expected);
  [v getBytes:expected bytesPerRow:12 fromRegion:MTLRegionMake2D(4,0,3,2) mipmapLevel:0];
  memset(padded, 0xee, sizeof padded);
  CHECK(!memcmp(padded, expected, sizeof padded), "view end excludes physical row padding");
  [a replaceRegion:MTLRegionMake2D(0,0,5,4) mipmapLevel:0 slice:1 withBytes:s2 bytesPerRow:16 bytesPerImage:80];
  [a getBytes:got bytesPerRow:20 bytesPerImage:80 fromRegion:MTLRegionMake2D(0,0,5,4) mipmapLevel:0 slice:1];
  CHECK(!memcmp(got, s1, sizeof got), "short host row refuses all slices before writing");
  [t3 replaceRegion:MTLRegionMake3D(0,0,0,2,1,2) mipmapLevel:1 slice:0 withBytes:s2 bytesPerRow:8 bytesPerImage:4];
  [t3v getBytes:gl1 bytesPerRow:8 bytesPerImage:8 fromRegion:MTLRegionMake3D(0,0,0,2,1,2) mipmapLevel:0 slice:0];
  CHECK(!memcmp(gl1, l1, sizeof l1), "overlapping host planes cannot alter any mip texels");

  /* cube 4x4 */
  td = [MTLTextureDescriptor textureCubeDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm size:4 mipmapped:NO];
  td.usage = MTLTextureUsageShaderRead | MTLTextureUsagePixelFormatView;
  id<MTLTexture> c = [dev newTextureWithDescriptor:td];
  CHECK(c && c.textureType == MTLTextureTypeCube && c.arrayLength == 1, "cube: type %lu", (unsigned long)c.textureType);
  uint8_t f4[64], gf[64];
  pat(f4, sizeof(f4), 5);
  [c replaceRegion:MTLRegionMake2D(0, 0, 4, 4) mipmapLevel:0 slice:4 withBytes:f4 bytesPerRow:16 bytesPerImage:64];
  [c getBytes:gf bytesPerRow:16 bytesPerImage:64 fromRegion:MTLRegionMake2D(0, 0, 4, 4) mipmapLevel:0 slice:4];
  CHECK(!memcmp(gf, f4, 64), "face 4 reads back what was uploaded");
  id<MTLTexture> cf = [c newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureType2DArray levels:NSMakeRange(0, 1) slices:NSMakeRange(3, 3)];
  memset(gf, 0, 64);
  [cf getBytes:gf bytesPerRow:16 bytesPerImage:64 fromRegion:MTLRegionMake2D(0, 0, 4, 4) mipmapLevel:0 slice:1];
  CHECK(cf && cf.arrayLength == 3 && !memcmp(gf, f4, 64), "a 2D array view of faces 3-5: its slice 1 is face 4");
  memset(gf, 0x77, 64);
  [c getBytes:gf bytesPerRow:16 bytesPerImage:64 fromRegion:MTLRegionMake2D(0, 0, 4, 4) mipmapLevel:0 slice:6];
  CHECK(gf[0] == 0x77, "face 6 does not exist (nothing copied)");

  /* cube array 4x4, 2 cubes, 2 levels: slice 6 * index + face */
  td = [MTLTextureDescriptor new];
  td.textureType = MTLTextureTypeCubeArray; td.pixelFormat = MTLPixelFormatRGBA8Unorm; td.width = 4; td.height = 4;
  td.arrayLength = 2; td.mipmapLevelCount = 2; td.usage = MTLTextureUsageShaderRead | MTLTextureUsagePixelFormatView;
  id<MTLTexture> ca = [dev newTextureWithDescriptor:td];
  CHECK(ca && ca.textureType == MTLTextureTypeCubeArray && ca.arrayLength == 2 && ca.mipmapLevelCount == 2,
        "cube array: type %lu, array length %lu", (unsigned long)ca.textureType, (unsigned long)ca.arrayLength);
  uint8_t c9[64], gc[64], c11l1[16], gl[16];
  pat(c9, 64, 9); pat(c11l1, 16, 10);
  [ca replaceRegion:MTLRegionMake2D(0, 0, 4, 4) mipmapLevel:0 slice:9 withBytes:c9 bytesPerRow:16 bytesPerImage:64];
  [ca replaceRegion:MTLRegionMake2D(0, 0, 2, 2) mipmapLevel:1 slice:11 withBytes:c11l1 bytesPerRow:8 bytesPerImage:16];
  [ca getBytes:gc bytesPerRow:16 bytesPerImage:64 fromRegion:MTLRegionMake2D(0, 0, 4, 4) mipmapLevel:0 slice:9];
  [ca getBytes:gl bytesPerRow:8 bytesPerImage:16 fromRegion:MTLRegionMake2D(0, 0, 2, 2) mipmapLevel:1 slice:11];
  CHECK(!memcmp(gc, c9, 64) && !memcmp(gl, c11l1, 16), "cube 1 face 3 (slice 9) and cube 1 face 5 level 1 (slice 11) round trip");
  memset(gc, 0x77, 64);
  [ca getBytes:gc bytesPerRow:16 bytesPerImage:64 fromRegion:MTLRegionMake2D(0, 0, 4, 4) mipmapLevel:0 slice:12];
  CHECK(gc[0] == 0x77, "slice 12 does not exist (nothing copied)");
  id<MTLTexture> cv = [ca newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureTypeCube levels:NSMakeRange(0, 2) slices:NSMakeRange(6, 6)];
  memset(gc, 0, 64);
  [cv getBytes:gc bytesPerRow:16 bytesPerImage:64 fromRegion:MTLRegionMake2D(0, 0, 4, 4) mipmapLevel:0 slice:3];
  memset(gl, 0, 16);
  [cv getBytes:gl bytesPerRow:8 bytesPerImage:16 fromRegion:MTLRegionMake2D(0, 0, 2, 2) mipmapLevel:1 slice:5];
  CHECK(cv && cv.textureType == MTLTextureTypeCube && !memcmp(gc, c9, 64) && !memcmp(gl, c11l1, 16),
        "a cube view of cube 1: its face 3 is slice 9, level 1 face 5 is slice 11");
  id<MTLTexture> c2a = [ca newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureType2DArray levels:NSMakeRange(0, 1) slices:NSMakeRange(0, 12)];
  CHECK(c2a && c2a.arrayLength == 12, "a 2D array view of all 12 faces");
  id<MTLTexture> c2d = [ca newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureType2D levels:NSMakeRange(1, 1) slices:NSMakeRange(11, 1)];
  memset(gl, 0, 16);
  [c2d getBytes:gl bytesPerRow:8 fromRegion:MTLRegionMake2D(0, 0, 2, 2) mipmapLevel:0];
  CHECK(c2d && c2d.width == 2 && !memcmp(gl, c11l1, 16), "a 2D view of level 1 slice 11 (what generateMipmaps writes per face)");
  CHECK(![ca newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureTypeCubeArray levels:NSMakeRange(0, 1) slices:NSMakeRange(0, 8)],
        "a cube array view of 8 slices is refused");
  id<MTLTexture> c1 = [c newTextureViewWithPixelFormat:MTLPixelFormatRGBA8Unorm textureType:MTLTextureTypeCubeArray levels:NSMakeRange(0, 1) slices:NSMakeRange(0, 6)];
  CHECK(c1 && c1.textureType == MTLTextureTypeCubeArray && c1.arrayLength == 1, "a cube array view of a cube: 1 cube");

  /* 1D array 7, 2 slices */
  td = [MTLTextureDescriptor new];
  td.textureType = MTLTextureType1DArray; td.pixelFormat = MTLPixelFormatRGBA8Unorm; td.width = 7; td.arrayLength = 2;
  id<MTLTexture> a1 = [dev newTextureWithDescriptor:td];
  uint8_t r1[28], gr[28];
  pat(r1, 28, 6);
  [a1 replaceRegion:MTLRegionMake1D(0, 7) mipmapLevel:0 slice:1 withBytes:r1 bytesPerRow:28 bytesPerImage:28];
  [a1 getBytes:gr bytesPerRow:28 bytesPerImage:28 fromRegion:MTLRegionMake1D(0, 7) mipmapLevel:0 slice:1];
  CHECK(a1 && a1.textureType == MTLTextureType1DArray && a1.height == 1 && !memcmp(gr, r1, 28), "1D array: slice 1 round trip");

  /* refusals */
  td = [MTLTextureDescriptor new];
  td.textureType = MTLTextureType2DMultisampleArray; td.pixelFormat = MTLPixelFormatRGBA8Unorm; td.width = 8; td.height = 8; td.sampleCount = 4; td.arrayLength = 2;
  CHECK(![dev newTextureWithDescriptor:td], "a multisample array is refused (4x textures: ms_host_test)");
  td = [MTLTextureDescriptor new];
  td.textureType = MTLTextureType2D; td.pixelFormat = MTLPixelFormatDepth32Float; td.width = 8; td.height = 6;
  id<MTLTexture> dt = [dev newTextureWithDescriptor:td];
  CHECK(dt && dt.pixelFormat == MTLPixelFormatDepth32Float, "a Depth32Float texture is made");

  /* samplers */
  MTLSamplerDescriptor *sd = [MTLSamplerDescriptor new];
  sd.rAddressMode = MTLSamplerAddressModeRepeat; sd.compareFunction = MTLCompareFunctionGreaterEqual;
  id<MTLSamplerState> ss = [dev newSamplerStateWithDescriptor:sd];
  CHECK(ss && ivar_u8(ss, "PectinV3DSamplerState", "_rvAddrR") == 2 && ivar_u8(ss, "PectinV3DSamplerState", "_rvCompare") == 6,
        "a sampler keeps rAddressMode and compareFunction");
  printf("%s\n", fails ? "FAILED" : "PASSED");
  return fails ? 1 : 0;
}}

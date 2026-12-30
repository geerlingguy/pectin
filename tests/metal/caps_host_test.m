// The same device contract must hold for clients and system processes.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <objc/runtime.h>
#import <objc/message.h>
#include <dlfcn.h>
static int fails = 0;
#define CHECK(c, ...) do { BOOL passed = !!(c); printf(passed ? "ok   " : "FAIL "); printf(__VA_ARGS__); printf("\n"); if (!passed) ++fails; } while (0)
@interface NSObject (SPI)
- (id)initWithAcceleratorPort:(mach_port_t)p;
- (BOOL)supportsFeatureSet:(NSUInteger)fs;
- (NSUInteger)featureProfile;
- (NSUInteger)maxTextureWidth2D;
- (NSUInteger)maxTextureHeight2D;
- (NSUInteger)maxTextureDimensionCube;
- (NSUInteger)maxColorAttachments;
- (NSUInteger)maxFragmentTextures;
- (NSUInteger)maxFragmentSamplers;
- (NSUInteger)maxVertexAttributes;
- (NSUInteger)maxFramebufferStorageBits;
- (NSUInteger)maxFunctionConstantIndices;
- (NSUInteger)maxTotalComputeThreadsPerThreadgroup;
- (NSUInteger)maxComputeThreadgroupMemory;
- (id)newSharedTextureWithHandle:(id)h;
- (void)setThreadgroupMemoryLength:(NSUInteger)l atIndex:(NSUInteger)i;
@end
int main(int argc, char **argv) { setbuf(stdout, NULL); @autoreleasepool {
  if (argc != 2 || !dlopen(argv[1], RTLD_NOW)) { printf("usage / dlopen failed\n"); return 2; }
  const char *prog = getprogname();
  Class V = objc_getClass(PECTIN_DEVICE_CLASS);
  id inited = [[V alloc] initWithAcceleratorPort:MACH_PORT_NULL];
  CHECK(inited == nil, "%s: init stops without the V3D user client", prog);
  id dev = (__bridge id)CFBridgingRetain(class_createInstance(V, 0));
  if (!strcmp(prog, "WindowServer")) {
    MTLTextureDescriptor *desc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
        width:64 height:32 mipmapped:YES];
    desc.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
    id<MTLTexture> tex = [dev newTextureWithDescriptor:desc];
    MTLRenderPassDescriptor *pass = [MTLRenderPassDescriptor renderPassDescriptor];
    pass.colorAttachments[0].texture = tex;
    pass.colorAttachments[0].level = 2;
    id<MTLCommandQueue> queue = [dev newCommandQueue];
    id<MTLCommandBuffer> cb = [queue commandBuffer];
    id enc = [cb renderCommandEncoderWithDescriptor:pass];
    Ivar target = class_getInstanceVariable([enc class], "_colorTex");
    id<MTLTexture> dst = target ? object_getIvar(enc, target) : nil;
    CHECK(dst && dst != tex && dst.width == 16 && dst.height == 8 && dst.mipmapLevelCount == 1,
          "desktop render attachment selects mip 2 without aliasing level 0");
    uint16_t sentinel[4] = {0x3c00, 0x4000, 0x4200, 0x4400};
    uint16_t base[4] = {0}, level[4] = {0};
    MTLRegion pixel = MTLRegionMake2D(0, 0, 1, 1);
    [dst replaceRegion:pixel mipmapLevel:0 withBytes:sentinel bytesPerRow:sizeof(sentinel)];
    [tex getBytes:level bytesPerRow:sizeof(level) fromRegion:pixel mipmapLevel:2];
    [tex getBytes:base bytesPerRow:sizeof(base) fromRegion:pixel mipmapLevel:0];
    CHECK(!memcmp(level, sentinel, sizeof(level)) && memcmp(base, sentinel, sizeof(base)),
          "render target writes reach only the requested mip");
    [enc endEncoding];
  }
  /* MetalPerformanceShaders makes a new heap and tries again for as long as a heap gives no texture. */
  MTLHeapDescriptor *hd = [MTLHeapDescriptor new];
  hd.size = 1u << 20; hd.storageMode = MTLStorageModePrivate;
  id<MTLHeap> heap = [dev newHeapWithDescriptor:hd];
  MTLTextureDescriptor *hs = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm
      width:64 height:64 mipmapped:NO];
  hs.storageMode = MTLStorageModePrivate;
  CHECK(heap && [heap newBufferWithLength:256 options:MTLResourceStorageModePrivate], "heap gives a buffer");
  int made = 0;
  for (int i = 0; i < 64; ++i) @autoreleasepool {
    id<MTLTexture> ht = [heap newTextureWithDescriptor:hs];
    made += ht && ht.width == 64 && ht.height == 64 && ht.pixelFormat == MTLPixelFormatBGRA8Unorm;
  }
  CHECK(made == 64, "a heap gives a texture every time");
  hs.width = hs.height = 2048;
  CHECK([heap newTextureWithDescriptor:hs] != nil, "a heap gives a texture larger than itself");
  [heap setPurgeableState:MTLPurgeableStateEmpty];
  [heap setPurgeableState:MTLPurgeableStateNonVolatile];
  hs.width = hs.height = 64;
  CHECK([heap newTextureWithDescriptor:hs] != nil, "a purged heap gives a texture");
  /* QuartzCore adds a completed handler for every surface of a frame. */
  id<MTLCommandBuffer> many = [[dev newCommandQueue] commandBuffer];
  __block int scheduledRuns = 0, completedRuns = 0, inOrder = 1;
  for (int i = 0; i < 100; ++i) {
    [many addScheduledHandler:^(id<MTLCommandBuffer> b) { (void)b; ++scheduledRuns; }];
    [many addCompletedHandler:^(id<MTLCommandBuffer> b) { (void)b; inOrder &= completedRuns++ == i; }];
  }
  [many commit]; [many waitUntilCompleted];
  CHECK(scheduledRuns == 100 && completedRuns == 100 && inOrder, "every command buffer handler runs once, in order (%d, %d)",
        scheduledRuns, completedRuns);
  CHECK(![dev supportsFamily:MTLGPUFamilyApple1], "Apple1 unavailable");
  /* Core Animation asks this with every surface, by way of Metal's table of pixel formats. Metal gets another answer than this program. */
  BOOL answers = NO;
  const uint64_t asked = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
  for (int i = 0; i < 100000; ++i) answers |= [dev supportsFamily:MTLGPUFamilyApple1];
  const double each = (double)(clock_gettime_nsec_np(CLOCK_UPTIME_RAW) - asked) / 100000;
  CHECK(!answers && each < 200, "Apple1 stays unavailable, %.0f ns for each question", each);
  id<MTLTexture> packed = [dev newTextureWithDescriptor:[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatB5G6R5Unorm width:8 height:8 mipmapped:NO]];
  CHECK(packed && [dev newTextureWithDescriptor:[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatB5G6R5Unorm width:8 height:8 mipmapped:NO]], "16-bit textures, also the second time");
  const BOOL webkit = !strcmp(prog, "com.apple.WebKit.GPU");
  CHECK([dev supportsFamily:MTLGPUFamilyMac2] == webkit && ![dev supportsFamily:MTLGPUFamilyCommon3] &&
        [dev supportsFamily:MTLGPUFamilyCommon1], "Common1 only, and Mac2 for WebKit's WebGL");
  CHECK(![dev supportsFeatureSet:10000], "macOS_GPUFamily1_v1 unavailable");
  CHECK([dev argumentBuffersSupport] == 0, "argument buffers tier 1");
  CHECK([dev supportsTextureSampleCount:4], "sample count 4 YES");
  /* textures */
  MTLTextureDescriptor *bc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBC1_RGBA width:64 height:64 mipmapped:NO];
  CHECK([dev newTextureWithDescriptor:bc] && [dev supportsBCTextureCompression], "BC1 texture made");
  CHECK(([dev newSharedTextureWithHandle:nil] == nil), "shared texture handle nil");
  /* Device limits */
  CHECK([dev maxTextureWidth2D] == 7680 && [dev maxTextureHeight2D] == 7680 &&
        [dev maxTextureDimensionCube] == 4096, "2D/cube texture size %lu", (unsigned long)[dev maxTextureWidth2D]);
  CHECK([dev maxColorAttachments] == 8, "colour attachments %lu", (unsigned long)[dev maxColorAttachments]);
  CHECK([dev maxFragmentTextures] == 16 && [dev maxFragmentSamplers] == 16 &&
        [dev maxVertexAttributes] == 16 && [dev maxFramebufferStorageBits] == 1024 &&
        [dev maxFunctionConstantIndices] == 128 && [dev maxTotalComputeThreadsPerThreadgroup] == 1024,
        "render/compute limits (fragment textures %lu, samplers %lu, attributes %lu, framebuffer bits %lu)",
        (unsigned long)[dev maxFragmentTextures],
        (unsigned long)[dev maxFragmentSamplers], (unsigned long)[dev maxVertexAttributes], (unsigned long)[dev maxFramebufferStorageBits]);
  MTLTextureDescriptor *big = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatR8Unorm width:8192 height:4 mipmapped:NO];
  id bt = [dev newTextureWithDescriptor:big];
  CHECK((bt == nil), "8192x4 texture refused");
  MTLTextureDescriptor *edge = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatR8Unorm width:4096 height:4096 mipmapped:NO];
  CHECK([dev newTextureWithDescriptor:edge] != nil, "4096x4096 texture made");
  MTLTextureDescriptor *t3 = [MTLTextureDescriptor new];
  t3.textureType = MTLTextureType3D; t3.pixelFormat = MTLPixelFormatR8Unorm; t3.width = 4; t3.height = 4; t3.depth = 2049;
  CHECK(([dev newTextureWithDescriptor:t3] == nil), "3D depth 2049 refused");
  /* always */
  CHECK([dev maxThreadgroupMemoryLength] == 32768 && [dev maxComputeThreadgroupMemory] == 32768, "threadgroup memory 32768");
  CHECK([dev featureProfile] == 10001, "featureProfile 10001 (a frozen, non-Apple profile to Metal)");
  /* GPU architecture */
  NSString *an = [[dev architecture] name];
  CHECK([an isEqualToString:@"broadcom_v3d71"], "architecture.name %s", an.UTF8String);
  /* setThreadgroupMemoryLength:atIndex: is kept for the dispatch */
  Class E = objc_getClass("PectinV3DComputeCommandEncoder");
  id ce = (__bridge id)CFBridgingRetain(class_createInstance(E, 0));
  [ce setThreadgroupMemoryLength:4096 atIndex:3];
  [ce setThreadgroupMemoryLength:64 atIndex:30];
  Ivar iv = class_getInstanceVariable(E, "_tgLen");
  const NSUInteger *tl = iv ? (const NSUInteger *)((const uint8_t *)(__bridge void *)ce + ivar_getOffset(iv)) : NULL;
  CHECK(tl && tl[3] == 4096 && tl[30] == 64 && tl[0] == 0, "threadgroup memory lengths kept per index (%lu, %lu)",
        tl ? (unsigned long)tl[3] : 0UL, tl ? (unsigned long)tl[30] : 0UL);
  printf("%s\n", fails ? "FAILED" : "PASSED");
  return fails ? 1 : 0;
}}

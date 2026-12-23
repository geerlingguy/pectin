// grid <grid.metal> [part of a GPU name]: [[threads_per_grid]] with full and partial threadgroups
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <dlfcn.h>
int main(int c, char **a) { @autoreleasepool {
  if (c < 2) { fprintf(stderr, "usage: %s grid.metal [part of a GPU name]\n", a[0]); return 2; }
  if (getenv("CAND") && !dlopen(getenv("CAND"), RTLD_NOW)) { puts(dlerror()); return 1; }
  id<MTLDevice> d = c > 2 ? nil : MTLCreateSystemDefaultDevice(); NSError *e = nil;
  if (c > 2) for (id<MTLDevice> x in MTLCopyAllDevices()) if (!d && [x.name containsString:@(a[2])]) d = x;
  if (!d) { puts("no such GPU"); return 1; }
  printf("%s\n", d.name.UTF8String);
  id<MTLLibrary> l = [d newLibraryWithSource:[NSString stringWithContentsOfFile:@(a[1]) encoding:NSUTF8StringEncoding error:nil] options:nil error:&e];
  if (!l) { NSLog(@"%@", e); return 1; }
  id<MTLComputePipelineState> p = [d newComputePipelineStateWithFunction:[l newFunctionWithName:@"grid"] error:&e];
  if (!p) { NSLog(@"%@", e); return 1; }
  id<MTLCommandQueue> q = [d newCommandQueue];
  // threads, threadgroup size, threadgroups; the last one goes through dispatchThreadgroups:
  const uint32_t t[][9] = { {100,1,1, 16,1,1, 7,1,1}, {100,37,3, 16,8,2, 7,5,2}, {64,16,4, 16,8,2, 4,2,2}, {1,1,1, 16,1,1, 1,1,1}, {48,16,2, 16,8,2, 3,2,1} };
  const int cases = sizeof t / sizeof *t; int bad = 0;
  for (int k = 0; k < cases; k++) {
    const uint32_t *w = t[k];
    id<MTLBuffer> o = [d newBufferWithLength:32 options:0], ran = [d newBufferWithLength:4 options:0];
    id<MTLCommandBuffer> cb = [q commandBuffer]; id<MTLComputeCommandEncoder> x = [cb computeCommandEncoder];
    [x setComputePipelineState:p]; [x setBuffer:o offset:0 atIndex:0]; [x setBuffer:ran offset:0 atIndex:1];
    const MTLSize tg = MTLSizeMake(w[3], w[4], w[5]);
    if (k < cases - 1) [x dispatchThreads:MTLSizeMake(w[0], w[1], w[2]) threadsPerThreadgroup:tg];
    else [x dispatchThreadgroups:MTLSizeMake(w[6], w[7], w[8]) threadsPerThreadgroup:tg];
    [x endEncoding]; [cb commit]; [cb waitUntilCompleted];
    const uint32_t *r = o.contents, n = *(const uint32_t *)ran.contents;
    const int ok = !cb.error && !memcmp(r, w, 12) && !memcmp(r + 4, w + 6, 12) && n == w[0] * w[1] * w[2];
    printf("%s case %d: threads %u %u %u, groups %u %u %u, ran %u\n", ok ? "ok" : "WRONG", k, r[0], r[1], r[2], r[4], r[5], r[6], n);
    bad += !ok;
  }
  puts(bad ? "FAIL" : "ok"); return bad != 0; } }

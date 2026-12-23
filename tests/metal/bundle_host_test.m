// Host test of the GPU bundle's app-Metal object code: loads the built bundle's arm64 slice
// into this process (its only constructor installs crash handlers) and drives
// PectinV3DEvent / PectinV3DCommandBuffer / -newBufferWithIOSurface: without any V3D.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <IOSurface/IOSurface.h>
#import <objc/runtime.h>
#import <objc/message.h>
#include <dlfcn.h>
#include <mach/mach.h>
static int fails = 0;
#define CHECK(c, ...) do { if (c) printf("ok   " __VA_ARGS__); else { printf("FAIL " __VA_ARGS__); ++fails; } printf("\n"); } while (0)

@interface NSObject (SPI)
- (id)_deviceWrapper;
- (void)_setDeviceWrapper:(id)wrapper;
- (id)newSharedEventWithMachPort:(mach_port_t)p;
- (id)newBufferWithIOSurface:(IOSurfaceRef)s;
- (id)newTextureWithDescriptor:(id)d iosurface:(IOSurfaceRef)s plane:(NSUInteger)p slice:(NSUInteger)sl options:(NSUInteger)o;
@end

@interface TestDeviceWrapper : NSObject
@property(nonatomic, strong) id outer;
@end
@implementation TestDeviceWrapper
- (id)_deviceWrapper { return self.outer; }
@end

@interface FakeDrawable : NSObject { @public int presents, atTimes, afterMins; double lastT; } @end
@implementation FakeDrawable
- (void)present { ++presents; }
- (void)presentAtTime:(double)t { ++atTimes; lastT = t; }
- (void)presentAfterMinimumDuration:(double)d { ++afterMins; lastT = d; }
@end

int main(int argc, char **argv) { setbuf(stdout, NULL); @autoreleasepool {
  if (argc < 2 || !dlopen(argv[1], RTLD_NOW)) { printf("dlopen failed: %s\n", dlerror()); return 2; }
  Class DevC = objc_getClass(PECTIN_DEVICE_CLASS), CbC = objc_getClass("PectinV3DCommandBuffer");
  if (!DevC || !CbC) { printf("classes missing\n"); return 2; }
  /* alloc only (no V3D to open); kept alive: -[_MTLDevice dealloc] expects an initialised device */
  id dev = (__bridge id)CFBridgingRetain(class_createInstance(DevC, 0));

  CHECK([dev _deviceWrapper] == dev, "Metal registry lookup resolves the unwrapped device");
  @autoreleasepool {
    TestDeviceWrapper *wrapper = [TestDeviceWrapper new];
    wrapper.outer = [NSObject new];
    [dev _setDeviceWrapper:wrapper];
    CHECK([dev _deviceWrapper] == wrapper.outer, "Metal registry lookup follows the wrapper chain");
    [dev _setDeviceWrapper:nil];
    CHECK([dev _deviceWrapper] == dev, "clearing the wrapper restores the device");
    [dev _setDeviceWrapper:wrapper];
  }
  CHECK([dev _deviceWrapper] == dev, "the device does not keep its wrapper alive");

  // SpriteKit unwraps a device for as long as it has an original object.
  CHECK(![dev respondsToSelector:NSSelectorFromString(@"originalObject")], "the device does not wrap another one");
  CHECK([(id<MTLDevice>)dev respondsToSelector:NSSelectorFromString(@"minBufferNoCopyAlignmentBytes")] &&
        ((NSUInteger (*)(id, SEL))objc_msgSend)(dev, NSSelectorFromString(@"minBufferNoCopyAlignmentBytes")) == vm_page_size,
        "shared buffers align to the pages of the app");

  // Shared events
  id<MTLSharedEvent> e = [dev newSharedEvent];
  CHECK(e && [(id)e conformsToProtocol:@protocol(MTLSharedEvent)], "newSharedEvent conforms to MTLSharedEvent (%s)", class_getName([(id)e class]));
  id ne = [dev newEvent];
  CHECK(![ne conformsToProtocol:@protocol(MTLSharedEvent)] && [ne conformsToProtocol:@protocol(MTLEvent)], "newEvent is an MTLEvent, not shared");
  e.signaledValue = 5;
  CHECK(e.signaledValue == 5, "signaledValue set/get 5");

  MTLSharedEventListener *L = [[MTLSharedEventListener alloc] init];
  dispatch_semaphore_t s1 = dispatch_semaphore_create(0);
  __block uint64_t got = 0; __block id gotEv = nil; __block BOOL onQueue = NO;
  [e notifyListener:L atValue:7 block:^(id<MTLSharedEvent> ev, uint64_t v) { got = v; gotEv = ev; onQueue = YES; dispatch_semaphore_signal(s1); }];
  usleep(20000);
  CHECK(got == 0, "listener at 7 not called at value 5");
  e.signaledValue = 7;
  long w = dispatch_semaphore_wait(s1, dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC));
  CHECK(w == 0 && got == 7 && gotEv == e, "listener called with (event, 7) after signal");

  dispatch_semaphore_t s2 = dispatch_semaphore_create(0); __block uint64_t got2 = 0;
  [e notifyListener:L atValue:3 block:^(id<MTLSharedEvent> ev, uint64_t v) { got2 = v; dispatch_semaphore_signal(s2); }];
  CHECK(dispatch_semaphore_wait(s2, dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC)) == 0 && got2 == 7, "listener for an already reached value runs at once (value 7)");

  MTLSharedEventHandle *h = [e newSharedEventHandle];
  CHECK([h isKindOfClass:[MTLSharedEventHandle class]], "newSharedEventHandle gives Metal's MTLSharedEventHandle");
  mach_port_t hp = ((mach_port_t (*)(id, SEL))objc_msgSend)(h, sel_registerName("eventPort"));
  CHECK(hp != 0, "handle carries a port (%u)", hp);
  id<MTLSharedEvent> e2 = [dev newSharedEventWithHandle:h];
  CHECK(e2 && e2 != e && e2.signaledValue == 7, "newSharedEventWithHandle maps the same value (7)");
  e.signaledValue = 9;
  CHECK(e2.signaledValue == 9, "value written through one object is read through the other (9)");
  e2.signaledValue = 11;
  CHECK(e.signaledValue == 11, "and back (11)");
  dispatch_semaphore_t s3 = dispatch_semaphore_create(0); __block uint64_t got3 = 0;
  [e2 notifyListener:L atValue:12 block:^(id<MTLSharedEvent> ev, uint64_t v) { got3 = v; dispatch_semaphore_signal(s3); }];
  e.signaledValue = 12; // signalled through the other mapping: only the poller can see it for e2
  CHECK(dispatch_semaphore_wait(s3, dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC)) == 0 && got3 == 12, "listener on the mapped event sees a signal made through the other mapping (poller)");
  h = nil;
  id bad = [dev newSharedEventWithMachPort:mach_task_self()];
  CHECK(bad == nil, "a port that is not an event page gives nil");

  CHECK(![e waitUntilSignaledValue:100 timeoutMS:30], "waitUntilSignaledValue times out (NO)");
  dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 20 * NSEC_PER_MSEC), dispatch_get_global_queue(0, 0), ^{ e.signaledValue = 100; });
  CHECK([e waitUntilSignaledValue:100 timeoutMS:2000], "waitUntilSignaledValue returns YES once signalled from another thread");

  // --- command buffer: encodeSignalEvent at commit, presentDrawable after scheduled
  id cb = [CbC new];
  FakeDrawable *d0 = [FakeDrawable new], *d1 = [FakeDrawable new], *d2 = [FakeDrawable new];
  [(id<MTLCommandBuffer>)cb encodeSignalEvent:e value:200];
  [(id<MTLCommandBuffer>)cb presentDrawable:(id)d0];
  [(id<MTLCommandBuffer>)cb presentDrawable:(id)d1 atTime:1.5];
  [(id<MTLCommandBuffer>)cb presentDrawable:(id)d2 afterMinimumDuration:0.25];
  __block uint64_t schedValue = 0; __block int schedPresents = -1;
  [(id<MTLCommandBuffer>)cb addScheduledHandler:^(id<MTLCommandBuffer> c) { schedValue = e.signaledValue; schedPresents = d0->presents; }];
  CHECK(e.signaledValue == 100 && d0->presents == 0, "nothing signalled or presented before commit");
  [(id<MTLCommandBuffer>)cb commit];
  CHECK(e.signaledValue == 200, "encodeSignalEvent value visible after commit (200)");
  CHECK(d0->presents == 1 && d1->atTimes == 1 && d2->afterMins == 1 && d1->lastT == 1.5 && d2->lastT == 0.25, "presentDrawable / atTime: / afterMinimumDuration: map to present / presentAtTime: / presentAfterMinimumDuration:");
  CHECK(schedPresents == 1 && schedValue == 200, "drawables presented before scheduled handlers run");
  CHECK([(id<MTLCommandBuffer>)cb status] == MTLCommandBufferStatusCompleted, "status Completed (%lu)", (unsigned long)[(id<MTLCommandBuffer>)cb status]);
  FakeDrawable *d3 = [FakeDrawable new];
  [(id<MTLCommandBuffer>)cb presentDrawable:(id)d3];
  CHECK(d3->presents == 1, "presentDrawable after scheduling presents at once");
  // Weather presents one drawable for every card, and its map awaits completed()
  id many = [CbC new];
  FakeDrawable *cards[20];
  for (int i = 0; i < 20; ++i) [(id<MTLCommandBuffer>)many presentDrawable:(id)(cards[i] = [FakeDrawable new])];
  dispatch_semaphore_t done = dispatch_semaphore_create(0);
  void (^wake)(id) = ^(id b) { if (b == many) dispatch_semaphore_signal(done); };
  [many performSelector:NSSelectorFromString(@"__waitUntilCompletedAsync:") withObject:wake];
  CHECK(dispatch_semaphore_wait(done, DISPATCH_TIME_NOW) != 0, "__waitUntilCompletedAsync: waits for the commit");
  [(id<MTLCommandBuffer>)many commit];
  int presented = 0;
  for (int i = 0; i < 20; ++i) presented += cards[i]->presents == 1;
  CHECK(presented == 20, "20 drawables on one command buffer (%d presented)", presented);
  for (NSString *name in @[@"__waitUntilCompletedAsync:", @"__waitUntilScheduledAsync:"])
      [many performSelector:NSSelectorFromString(name) withObject:wake];
  int woken = 0;
  while (woken < 3 && !dispatch_semaphore_wait(done, dispatch_time(DISPATCH_TIME_NOW, 2 * NSEC_PER_SEC))) ++woken;
  CHECK(woken == 3, "__waitUntilCompletedAsync: and __waitUntilScheduledAsync: call their blocks (%d of 3)", woken);
  id cb2 = [CbC new];
  [(id<MTLCommandBuffer>)cb2 encodeSignalEvent:e value:150];
  [(id<MTLCommandBuffer>)cb2 commit];
  CHECK(e.signaledValue == 200, "a command buffer signal never lowers the value (stays 200)");

  // IOSurface buffers
  IOSurfaceRef surf = IOSurfaceCreate((__bridge CFDictionaryRef)@{ (id)kIOSurfaceWidth: @64, (id)kIOSurfaceHeight: @32, (id)kIOSurfaceBytesPerElement: @4, (id)kIOSurfacePixelFormat: @((uint32_t)'BGRA') });
  @autoreleasepool {
  id<MTLBuffer> b = nil;
  @autoreleasepool { b = [dev newBufferWithIOSurface:surf]; }
  CHECK(b && b.length == IOSurfaceGetAllocSize(surf), "buffer length = surface alloc size (%lu)", (unsigned long)b.length);
  CHECK(b.contents == IOSurfaceGetBaseAddress(surf), "buffer contents are the surface's memory");
  ((uint32_t *)b.contents)[5] = 0xdeadbeef;
  CHECK(((uint32_t *)IOSurfaceGetBaseAddress(surf))[5] == 0xdeadbeef, "write through the buffer is in the surface");
  CHECK(CFGetRetainCount(surf) == 2, "surface retained while the buffer lives");
  b = nil;
  }
  CHECK(CFGetRetainCount(surf) == 1, "surface released with the buffer (retain count %ld)", CFGetRetainCount(surf));
  CHECK([dev newBufferWithIOSurface:NULL] == nil, "nil surface gives nil");
  MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm width:64 height:32 mipmapped:NO];
  CHECK([dev newTextureWithDescriptor:td iosurface:surf plane:0 slice:1 options:0] == nil, "IOSurface texture of slice 1 refused");
  CFRelease(surf);

  printf(fails ? "FAILED: %d\n" : "PASSED\n", fails);
  return fails ? 1 : 0; } }

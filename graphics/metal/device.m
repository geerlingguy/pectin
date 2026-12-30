/* Metal device and encoders for the Raspberry Pi 5 VideoCore VII GPU.
 * WindowServer and applications share the device and resource implementations.
 * Application shaders enter through the AIR compiler.
 */
#include <math.h>
#include <stddef.h>
#include <stdint.h>

typedef signed char BOOL;
#define YES ((BOOL)1)
#define NO  ((BOOL)0)
#ifndef nil
#define nil ((id)0)
#endif
typedef unsigned long NSUInteger;
typedef long NSInteger;
typedef int kern_return_t;
typedef uint32_t mach_port_t;
typedef uint64_t mach_vm_address_t;
typedef uint64_t mach_vm_size_t;

typedef struct { NSUInteger x, y, z; } MTLOrigin;
typedef struct { NSUInteger width, height, depth; } MTLSize;
typedef struct { MTLOrigin origin; MTLSize size; } MTLRegion;
typedef struct { uint32_t viewportArrayIndexOffset; uint32_t renderTargetArrayIndexOffset; } MTLVertexAmplificationViewMapping;
typedef struct { NSUInteger location, length; } NSRange;
typedef struct { NSUInteger size, align; } MTLSizeAndAlign;
typedef struct { double red, green, blue, alpha; } MTLClearColor;
typedef struct { float x, y; } MTLSamplePosition;
typedef struct { double originX, originY, width, height, znear, zfar; } MTLViewport;
typedef struct { NSUInteger x, y, width, height; } MTLScissorRect;

#define KERN_SUCCESS 0
#define kIOMapAnywhere 0x00000001u

extern mach_port_t mach_task_self_;
extern uintptr_t vm_page_size;
#define mach_task_self() mach_task_self_
extern const char *getprogname(void);
extern char *getenv(const char *name);
extern int strcmp(const char *a, const char *b);
static inline int pectin_has_prefix(const char *s, const char *p) {
    if (!s || !p) return 0;
    while (*p) { if (*s++ != *p++) return 0; }
    return 1;
}
extern void *malloc(size_t n);
extern void *calloc(size_t n, size_t sz);
extern void free(void *p);
extern void *realloc(void *p, size_t n);
extern void *memcpy(void *dst, const void *src, size_t n);
extern void *memmove(void *dst, const void *src, size_t n);
extern void *memset(void *dst, int c, size_t n);
extern int memcmp(const void *a, const void *b, size_t n);
extern int printf(const char *fmt, ...);

typedef uint32_t pectin_unfair_lock;
#define PECTIN_UNFAIR_LOCK_INIT 0u
extern void os_unfair_lock_lock(void *lock);
extern void os_unfair_lock_unlock(void *lock);
extern int os_sync_wait_on_address(void *addr, uint64_t value, size_t size, uint32_t flags);
extern int os_sync_wait_on_address_with_timeout(void *addr, uint64_t value, size_t size, uint32_t flags, uint32_t clockid, uint64_t timeout_ns);
extern int os_sync_wake_by_address_all(void *addr, size_t size, uint32_t flags);
#define PECTIN_SYNC_WAIT_NONE   0u
#define PECTIN_SYNC_WAIT_SHARED 1u
#define PECTIN_SYNC_WAKE_NONE   0u
#define PECTIN_SYNC_WAKE_SHARED 1u
#define PECTIN_CLOCK_MACH_ABS   32u

extern kern_return_t IOServiceOpen(mach_port_t svc, mach_port_t task, uint32_t type, mach_port_t *conn);
extern kern_return_t IOServiceClose(mach_port_t conn);
extern void *IOServiceMatching(const char *name);
extern mach_port_t IOServiceGetMatchingService(mach_port_t mainPort, void *matching);
extern kern_return_t IORegistryEntryGetRegistryEntryID(mach_port_t entry, uint64_t *entryID);
extern void *IORegistryEntryCreateCFProperty(mach_port_t entry, void *key, void *allocator, uint32_t options);
extern uint64_t mach_absolute_time(void);
extern kern_return_t IOConnectCallMethod(mach_port_t conn, uint32_t sel,
    const uint64_t *in, uint32_t inCnt, const void *inStruct, size_t inStructCnt,
    uint64_t *out, uint32_t *outCnt, void *outStruct, size_t *outStructCnt);
extern kern_return_t IOConnectCallStructMethod(mach_port_t conn, uint32_t sel,
    const void *inStruct, size_t inStructCnt, void *outStruct, size_t *outStructCnt);
extern kern_return_t IOConnectCallScalarMethod(mach_port_t conn, uint32_t sel,
    const uint64_t *in, uint32_t inCnt, uint64_t *out, uint32_t *outCnt);
extern kern_return_t IOConnectMapMemory64(mach_port_t conn, uint32_t memType,
    mach_port_t task, mach_vm_address_t *addr, mach_vm_size_t *sz, uint32_t opts);
extern kern_return_t IOConnectUnmapMemory64(mach_port_t conn, uint32_t memType, mach_port_t intoTask,
                                             mach_vm_address_t atAddress);
extern kern_return_t mach_vm_deallocate(mach_port_t task, mach_vm_address_t addr, mach_vm_size_t size);
extern kern_return_t mach_vm_remap(mach_port_t task, mach_vm_address_t *addr, mach_vm_size_t size, mach_vm_address_t mask,
                                   int flags, mach_port_t from, mach_vm_address_t at, int copy, int *now, int *most,
                                   unsigned inheritance);
extern uint32_t IOSurfaceGetID(void *surface);
extern void *IOSurfaceLookup(uint32_t surface);
extern uint32_t IOSurfaceGetSeed(void *surface);
extern void IOSurfaceIncrementUseCount(void *surface);
extern void IOSurfaceDecrementUseCount(void *surface);
extern kern_return_t IOSurfaceLock(void *surface, uint32_t options, uint32_t *seed);
extern kern_return_t IOSurfaceUnlock(void *surface, uint32_t options, uint32_t *seed);
extern void *IOSurfaceGetBaseAddress(void *surface);
extern size_t IOSurfaceGetWidth(void *surface);
extern size_t IOSurfaceGetHeight(void *surface);
extern size_t IOSurfaceGetBytesPerRow(void *surface);
extern size_t IOSurfaceGetAllocSize(void *surface);
extern size_t IOSurfaceGetPlaneCount(void *surface);
extern void *IOSurfaceGetBaseAddressOfPlane(void *surface, size_t planeIndex);
extern size_t IOSurfaceGetWidthOfPlane(void *surface, size_t planeIndex);
extern size_t IOSurfaceGetHeightOfPlane(void *surface, size_t planeIndex);
extern size_t IOSurfaceGetBytesPerRowOfPlane(void *surface, size_t planeIndex);
extern size_t IOSurfaceGetBytesPerElementOfPlane(void *surface, size_t planeIndex);
extern void *CFRetain(void *cf);
extern void CFRelease(void *cf);
extern void *IOSurfaceCopyValue(void *buffer, void *key);
extern uint32_t IOSurfaceGetPixelFormat(void *buffer);

#include "desktop_gpu.h"
#include "renderer/compute.h"
#include "renderer/texture.h"
#include "renderer/display.h"
#include "renderer/films.h"
#include "texture_choice.h"
#include "desktop.h"
#include "../../kernel/runtime/addon_slot.h"
#include "raster.h"
#include "arguments.h"
#include "transfer.h"
#include "bc67.h"
#include "integral.h"

@class NSString, NSArray, NSError, Protocol, NSMethodSignature, NSInvocation;
extern const char *protocol_getName(Protocol *p);
struct objc_method_description { SEL name; char *types; };
extern id objc_getClass(const char *name);
extern const char *sel_getName(SEL sel);
extern const char *object_getClassName(id obj);
extern void *class_getInstanceMethod(id cls, SEL sel);
extern int sysctlbyname(const char *name, void *oldp, size_t *oldlenp, void *newp, size_t newlen);
extern void *method_getImplementation(void *m);
extern void *method_setImplementation(void *m, void *imp);
#include "mfcs.h"   /* Metal compute pipelines from AIR on V3D (CSD) */
#include "air_stitch.h"   /* AIR reflection ([[stitchable]] functions, function constants) */
extern void *_os_log_default_sym __asm__("__os_log_default");
extern void _os_log_impl(void *dso, void *log, uint8_t type, const char *format, uint8_t *buf, uint32_t size);
extern char __dso_handle[];
extern int snprintf(char *str, size_t size, const char *fmt, ...);
extern int open(const char *path, int oflag, ...);
extern long write(int fd, const void *buf, size_t count);
extern int close(int fd);
extern int access(const char *path, int mode);
extern int getpid(void);
extern uint64_t clock_gettime_nsec_np(int clock_id);
#define RV_CLOCK_UPTIME_RAW 8
extern size_t strlen(const char *s);

typedef struct {
    const char *dli_fname;
    void *dli_fbase;
    const char *dli_sname;
    void *dli_saddr;
} PectinDlInfo;
extern int dladdr(const void *addr, PectinDlInfo *info);

/* A plug-in must not install process-wide fatal signal handlers. Darwin
 * may leave SIGILL caught across SA_RESETHAND. Returning to the faulting
 * instruction would loop indefinitely. Keep the host's own dispositions. */

static int gIsWindowServer = 0;
#include "diagnostics.h"
#include "heap_cache.h"

static void pectin_public_log(const char *msg) {
    struct __attribute__((packed)) {
        uint8_t flags;
        uint8_t count;
        uint8_t arg_desc;
        uint8_t arg_size;
        const char *str;
    } buf = { 0x02, 0x01, 0x22, 0x08, msg };
    _os_log_impl(&__dso_handle, &_os_log_default_sym, 0x00, "[pectin:metal] %{public}s", (uint8_t *)&buf, sizeof(buf));
    if (gIsWindowServer) pectin_record(&compositor_log, msg);
}

static int gPectinTraceCount = 0;
#define PECTIN_TRACE(fmt, ...) do { \
    if (gPectinTraceCount < 180) { \
        ++gPectinTraceCount; \
        char _tb[224]; \
        snprintf(_tb, sizeof(_tb), "#%d " fmt, gPectinTraceCount, ##__VA_ARGS__); \
        pectin_public_log(_tb); \
    } \
} while (0)

@interface NSObject {
    Class isa;
}
+ (instancetype)alloc;
- (id)methodSignatureForSelector:(SEL)sel;
- (void)forwardInvocation:(id)inv;
- (instancetype)init;
- (void)dealloc;
- (instancetype)retain;
- (oneway void)release;
- (instancetype)autorelease;
- (id)copy;
- (id)performSelector:(SEL)aSelector;
- (BOOL)conformsToProtocol:(Protocol *)aProtocol;
- (BOOL)respondsToSelector:(SEL)aSelector;
@end

@interface NSString : NSObject
+ (instancetype)stringWithUTF8String:(const char *)cstr;
- (const char *)UTF8String;
@end

@interface NSMethodSignature : NSObject
+ (id)signatureWithObjCTypes:(const char *)types;
- (NSUInteger)methodReturnLength;
@end

@interface NSInvocation : NSObject
- (SEL)selector;
- (id)methodSignature;
- (void)setReturnValue:(void *)retLoc;
@end
/* recording encoders (deferred command buffer execution) */
@interface NSMethodSignature (PectinRec)
- (NSUInteger)numberOfArguments;
- (const char *)getArgumentTypeAtIndex:(NSUInteger)idx;
@end
@interface NSInvocation (PectinRec)
- (void)retainArguments;
- (void)getArgument:(void *)loc atIndex:(NSInteger)idx;
- (void)setArgument:(void *)loc atIndex:(NSInteger)idx;
- (void)invokeWithTarget:(id)target;
@end
@interface NSObject (PectinRecClass)
+ (id)instanceMethodSignatureForSelector:(SEL)sel;
+ (BOOL)instancesRespondToSelector:(SEL)sel;
@end

struct pectin_block_literal {
    void *isa;
    int flags;
    int reserved;
    void *invoke;
    void *descriptor;
};

static inline void pectin_invoke_block1(id blk, id a1) {
    if (!blk) return;
    struct pectin_block_literal *b = (struct pectin_block_literal *)blk;
    uintptr_t fn = (uintptr_t)b->invoke & 0x00007FFFFFFFFFFFULL;
    if (fn) ((void (*)(void *, id))fn)(b, a1);
}

static inline void pectin_invoke_block2(id blk, id a1, id a2) {
    if (!blk) return;
    struct pectin_block_literal *b = (struct pectin_block_literal *)blk;
    uintptr_t fn = (uintptr_t)b->invoke & 0x00007FFFFFFFFFFFULL;
    if (fn) ((void (*)(void *, id, id))fn)(b, a1, a2);
}
static inline void pectin_invoke_block3(id blk, id a1, id a2, id a3) {
    if (!blk) return;
    struct pectin_block_literal *b = (struct pectin_block_literal *)blk;
    uintptr_t fn = (uintptr_t)b->invoke & 0x00007FFFFFFFFFFFULL;
    if (fn) ((void (*)(void *, id, id, id))fn)(b, a1, a2, a3);
}

static int gPectinStubLogCount = 0;

/* Y'CbCr description of a 4:2:2 texture (see the PectinV3DTexture ivars).
 * Order from the Metal pixel format: GBGR422 (240) and YCBCR8_422_1P (501) are Y'0 Cb Y'1 Cr,
 * BGRG422 (241) and YCBCR8_422_1P_REV (562) Cb Y'0 Cr Y'1 (QuartzCore makes 562 from '2vuy' and 501
 * from 'yuvs'/'yuvf' IOSurfaces on a device answering Apple GPU families, as WindowServer's does).
 * For the YCBCR8 formats Apple GPUs take the matrix from the IOSurface's "IOSurfaceYCbCrMatrix"
 * value (BT.601 when absent) and the range from the surface's pixel format ('yuvf' = full range);
 * both measured on the M5 Max (host-verify/ycc_oracle). */
static void rv_ycc_describe(id tex);
static id pectin_stub_signature(SEL sel) {
    const char *name = sel ? sel_getName(sel) : "";
    char enc[32];
    enc[0] = 'q'; enc[1] = '@'; enc[2] = ':';
    int n = 3;
    if (name) {
        for (const char *p = name; *p && n < 30; ++p) {
            if (*p == ':') enc[n++] = 'Q';
        }
    }
    enc[n] = '\0';
    id cls = objc_getClass("NSMethodSignature");
    return cls ? [cls signatureWithObjCTypes:enc] : nil;
}

#define PECTIN_RESOLVE_FALLBACK \
- (uint64_t)globalTraceObjectID { return (uint64_t)(uintptr_t)self; } \
- (id)methodSignatureForSelector:(SEL)sel { \
    id sig = [super methodSignatureForSelector:sel]; \
    return sig ? sig : pectin_stub_signature(sel); \
} \
- (void)forwardInvocation:(id)inv { \
    if (inv) { \
        id sig = [inv methodSignature]; \
        NSUInteger rlen = sig ? [sig methodReturnLength] : 8; \
        if (rlen > 0 && rlen <= 256) { \
            uint8_t zero[256]; \
            memset(zero, 0, rlen); \
            [inv setReturnValue:zero]; \
        } \
    } \
    if (gPectinStubLogCount < 96 && inv) { \
        ++gPectinStubLogCount; \
        SEL s = (SEL)[inv selector]; \
        char tmp[192]; \
        snprintf(tmp, sizeof(tmp), "STUB -[%s %s]", \
                 object_getClassName(self), s ? sel_getName(s) : "?"); \
        pectin_public_log(tmp); \
        pectin_record(&stub_log, tmp); \
    } \
}

/* Unsupported application selectors fail the command buffer. Use the Metal protocol
 * signature to preserve the calling convention for structure arguments and results.
 * WindowServer retains the default selector handling. */
extern void *dlopen(const char *path, int mode);
extern void *dlsym(void *handle, const char *sym);
static id rv_app_signature(SEL sel) {
    /* libobjc's protocol lookups, found at run time (the plug-in links against a fixed export list) */
    static Protocol *(*getProto)(const char *);
    static struct objc_method_description (*getDesc)(Protocol *, SEL, BOOL, BOOL);
    if (!getProto || !getDesc) {
        getProto = (Protocol * (*)(const char *))dlsym((void *)-2 /* RTLD_DEFAULT */, "objc_getProtocol");
        getDesc = (struct objc_method_description (*)(Protocol *, SEL, BOOL, BOOL))dlsym((void *)-2, "protocol_getMethodDescription");
        if (!getProto || !getDesc) return nil;
    }
    static const char *const kProtos[] = {
        "MTLRenderCommandEncoder", "MTLComputeCommandEncoder", "MTLBlitCommandEncoder", "MTLParallelRenderCommandEncoder",
        "MTLCommandBuffer", "MTLCommandEncoder", "MTLRenderCommandEncoderSPI", "MTLComputeCommandEncoderSPI",
        "MTLBlitCommandEncoderSPI", "MTLCommandBufferSPI", "MTLCommandEncoderSPI",
    };
    for (size_t i = 0; sel && i < sizeof(kProtos) / sizeof(kProtos[0]); ++i) {
        Protocol *p = getProto(kProtos[i]);
        if (!p) continue;
        for (int req = 1; req >= 0; --req) {
            struct objc_method_description d = getDesc(p, sel, req ? YES : NO, YES);
            if (d.types) {
                id cls = objc_getClass("NSMethodSignature");
                return cls ? [cls signatureWithObjCTypes:d.types] : nil;
            }
        }
    }
    return nil;
}
static void pectin_ws_stub_forward(id self, id inv) {
    if (!inv) return;
    id sig = [inv methodSignature];
    NSUInteger rlen = sig ? [sig methodReturnLength] : 8;
    if (rlen > 0 && rlen <= 256) {
        uint8_t zero[256];
        memset(zero, 0, rlen);
        [inv setReturnValue:zero];
    }
    if (gPectinStubLogCount < 96) {
        ++gPectinStubLogCount;
        SEL s = (SEL)[inv selector];
        char tmp[192];
        snprintf(tmp, sizeof(tmp), "STUB -[%s %s]", object_getClassName(self), s ? sel_getName(s) : "?");
        pectin_public_log(tmp);
        pectin_record(&stub_log, tmp);
    }
}
/* the message for an application's unimplemented selector (returns zeros); 0: nothing to report */
static int rv_app_unsupported_msg(id inv, const char *kind, char *m, size_t mlen) {
    if (!inv) return 0;
    id sig = [inv methodSignature];
    const NSUInteger rlen = sig ? [sig methodReturnLength] : 0;
    if (rlen > 0 && rlen <= 256) {
        uint8_t zero[256];
        memset(zero, 0, rlen);
        [inv setReturnValue:zero];
    }
    SEL s = (SEL)[inv selector];
    snprintf(m, mlen, "%s -%s is not supported on V3D", kind, s ? sel_getName(s) : "?");
    return 1;
}
#define PECTIN_APP_FALLBACK(KIND) \
- (uint64_t)globalTraceObjectID { return (uint64_t)(uintptr_t)self; } \
- (id)methodSignatureForSelector:(SEL)sel { \
    id sig = [super methodSignatureForSelector:sel]; \
    if (!sig && !gIsWindowServer) sig = rv_app_signature(sel); \
    return sig ? sig : pectin_stub_signature(sel); \
} \
- (void)forwardInvocation:(id)inv { \
    if (gIsWindowServer) { pectin_ws_stub_forward(self, inv); return; } \
    char m[300]; \
    if (rv_app_unsupported_msg(inv, KIND, m, sizeof(m))) [self rvUnsupported:m]; \
}

@interface _MTLDevice : NSObject
- (void)_setDeviceWrapper:(id)wrapper;
- (id)_deviceWrapper;
@end

/* Apple Metal descriptor selector signatures (Duck-typed from real Metal.framework objects) */
/* MTLIndexedConstantValue / MTLNamedConstantValue (Metal SPI) */
@interface NSObject (PectinMTLConstHints)
- (NSUInteger)dataType;
- (const void *)data;
- (NSUInteger)index;
- (id)newIndexedConstantArray;
- (id)newNamedConstantArray;
- (id)constantValues;
- (NSUInteger)count;
@end
@interface NSObject (PectinMTLDescHints)
- (NSUInteger)width;
- (NSUInteger)height;
- (NSUInteger)pixelFormat;
- (id)colorAttachments;
- (id)objectAtIndexedSubscript:(NSUInteger)idx;
- (id)texture;
- (NSUInteger)loadAction;
- (MTLClearColor)clearColor;
- (id)vertexFunction;
- (id)fragmentFunction;
- (NSString *)name;
- (unsigned int)unsignedIntValue;
/* MTLRenderPipelineDescriptor / MTLVertexDescriptor / colour attachment / sampler descriptor */
- (id)vertexDescriptor;
- (id)attributes;
- (id)layouts;
- (NSUInteger)format;
- (NSUInteger)offset;
- (NSUInteger)bufferIndex;
- (NSUInteger)stride;
- (NSUInteger)stepFunction;
- (BOOL)isBlendingEnabled;
- (NSUInteger)sourceRGBBlendFactor;
- (NSUInteger)destinationRGBBlendFactor;
- (NSUInteger)rgbBlendOperation;
- (NSUInteger)sourceAlphaBlendFactor;
- (NSUInteger)destinationAlphaBlendFactor;
- (NSUInteger)alphaBlendOperation;
- (NSUInteger)writeMask;
- (BOOL)normalizedCoordinates;
- (NSUInteger)minFilter;
- (NSUInteger)magFilter;
- (BOOL)isDrawable;
@end
/* compute pipelines from AIR: Apple's MTLFunction / NSData / NSError / sampler descriptor */
@interface NSObject (PectinMTLComputeHints)
+ (id)errorWithDomain:(NSString *)domain code:(NSInteger)code userInfo:(id)dict;
+ (id)dictionaryWithObject:(id)obj forKey:(id)key;
- (id)bitcodeData;
- (const void *)bytes;
- (NSUInteger)length;
- (NSUInteger)sAddressMode;
- (NSUInteger)tAddressMode;
- (NSUInteger)borderColor;
- (id)computeFunction;
@end

/* MTLDrawable (CAMetalDrawable) */
@interface NSObject (PectinMTLDrawableHints)
- (void)present;
- (void)presentAtTime:(double)t;
- (void)presentAfterMinimumDuration:(double)d;
@end

_Static_assert(sizeof(PectinVertex) == offsetof(PectinMeshVertex, u), "Compact vertex must end at UV");

@class PectinV3DDevice;

/* =========================================================================
 * Buffers, Textures, Library, Functions, Pipelines, States
 * ========================================================================= */
@class PectinV3DHeap;
@interface PectinV3DBuffer : NSObject {
@public
    PectinV3DDevice *_device;
    mach_port_t _conn;
    uint32_t _boHandle;
    uint32_t _gpuVa;
    NSUInteger _length;
    void *_contents;
    BOOL _isNoCopy;
    id _deallocator;
    /* newBufferWithBytesNoCopy in WindowServer: the caller's address. _contents is in the driver's own mapping of
     * the same memory (rv_map_client_memory). */
    void *_clientBytes;
    mach_vm_address_t _clientMap;
    mach_vm_size_t _clientMapSize;
    NSString *_label;
    /* GPU mirror of a buffer without a BO of its own (see rv_buf_gpu) */
    uint32_t _mirHandle, _mirVa;
    void *_mirMap;
    mach_vm_size_t _mirMapLen;
    /* newBufferWithIOSurface: the surface's memory (locked while the buffer lives); _boHandle /
     * _gpuVa are its V3D import (IMPORT_IOSURFACE) when the kernel could map it */
    void *_iosurface;
    uint32_t _ioLockOpts;
    mach_vm_address_t _ownedBoMap;   /* only successful IOConnectMapMemory64 of our own BO */
    /* a buffer in a heap uses a range of the heap's BO; _noMap: a BO of its own the CPU has not
     * asked for (private storage). Both get _contents from rv_buf_cpu, when something needs it: memory the
     * CPU never maps needs no cache maintenance around every GPU job. */
    PectinV3DHeap *_rvHeap;
    NSUInteger _rvHeapOff;
    BOOL _rvNoMap, _rvAliasable;
}
- (instancetype)initWithDevice:(PectinV3DDevice *)dev conn:(mach_port_t)conn length:(NSUInteger)len;
- (instancetype)initWithDevice:(PectinV3DDevice *)dev conn:(mach_port_t)conn length:(NSUInteger)len noMap:(BOOL)noMap;
- (instancetype)initNoCopyWithDevice:(PectinV3DDevice *)dev bytes:(void *)ptr length:(NSUInteger)len deallocator:(id)dealloc;
- (void *)contents;
- (NSUInteger)length;
- (uint64_t)gpuAddress;
- (uint32_t)boHandle;
- (void)didModifyRange:(NSRange)range;
- (id)device;
- (NSString *)label;
- (void)setLabel:(NSString *)label;
@end

#define RV_MAX_LEVELS 15 /* = MFCS_MAX_LEVELS */
@interface PectinV3DTexture : NSObject {
@public
    PectinV3DDevice *_device;
    mach_port_t _conn;
    uint32_t _boHandle;
    uint32_t _gpuVa;
    uint32_t _uifBoHandle;
    uint32_t _uifGpuVa;
    uint32_t _uifLevel0Off;
    uint32_t _uifMaxLevel;
    int _uifDirty;
    uint32_t _resSlot;
    uint64_t _resId;
    uint32_t _ioLockOpts;
    NSUInteger _width, _height, _pitch, _pixelFormat, _bytesLen;
    void *_contents;
    void *_alphaContents;
    NSUInteger _alphaPitch, _alphaLen;
    void *_iosurface;
    int _rvSurfKind;      /* IOSurface name: 0 not looked up, 1 CA framebuffer, 2 known offscreen, 3 unnamed, 4 other name */
    int _rvSurfTries;     /* name look-ups so far (QuartzCore may name a surface after creating it) */
    char _rvSurfName[40];
    PectinV3DBuffer *_parentBuf;
    NSUInteger _parentBufOff;
    int _srcKind;
    float _offX, _offY;
    BOOL _hasOffOrigin;
    float *_depthBuf;
    /* WindowServer: GPU copy of a host-memory texture (no BO, IOSurface or buffer) bound to an
     * AIR compute kernel - CoreImage's small intermediates (see rv_cs_tex_mirror) */
    uint32_t _csMirH, _csMirVa;
    void *_csMirMap;
    NSUInteger _csMirLen;
    uint64_t _csMirGen;   /* the contents it holds (rv_tex_gen) */
    /* texture view (newTextureViewWithPixelFormat:...): the texture whose storage
     * this one reads under another pixel format; retained. Storage ivars are
     * copies of the root's, never owned (see -dealloc, -rvViewWithPixelFormat:...). */
    PectinV3DTexture *_viewOf;
    NSString *_label;
    /* mipmapped texture (descriptor mipmapLevelCount > 1) or mip-range view: levels 1.._rvLevels-1
     * are raster in the same memory after level 0, at byte offset _rvLvlOff[l] from _contents,
     * _rvLvlPitch[l] bytes per row (see pectin_tex_level). _rvBaseLevel / _rvViewBaseOff record a
     * view's starting mip level and byte offset within the root texture's BO. */
    NSUInteger _rvLevels, _rvBaseLevel, _rvViewBaseOff;
    NSUInteger _allocationBytes; // complete mip chain for owned textures
    NSUInteger _rvLvlOff[RV_MAX_LEVELS], _rvLvlPitch[RV_MAX_LEVELS];
    /* GPU-to-GPU dirty tracking & persistent UIF shadow cache generation (always on root) */
    float _hdrWhite; // nits of 1.0 in an HDR display's buffer (BGR10A2)
    const struct mfws_tint *_tint; // while a picture is converted for a display: its colors, NULL without any
    uint8_t _cpuDirty;
    uint8_t _gpuNeedsCpuSync;
    uint32_t _lastIosurfSeed;
    uint64_t _contentGen;
    /* 8-bit Y'CbCr storage (pixel formats 240/241/501/562 and 500/502/503, see rv_ycc_describe):
     * _rvYccOrder 0 = not Y'CbCr, 1 = Cb Y'0 Cr Y'1 ('2vuy'), 2 = Y'0 Cb Y'1 Cr ('yuvs'),
     * 3 = two planes (Y' plane, then Cb Cr plane: _alphaContents / _alphaPitch / _alphaLen with
     * _rvCw x _rvCh chroma samples);
     * _rvYccRaw: GBGR422/BGRG422 sample the raw components (R = Cr, G = Y', B = Cb);
     * else RGB through the kr/kb matrix in video or full range (the YCBCR8 formats). */
    uint8_t _rvYccOrder, _rvYccRaw, _rvYccFull;
    PectinFilm _rvFilm;   /* WindowServer: over a film's IOSurface, on the root */
    float _rvYccKr, _rvYccKb;
    NSUInteger _rvCw, _rvCh;
    /* Pack descriptor or view swizzles in RGBA byte order, with zero for identity.
     * Only shader reads and samples use the swizzle. */
    uint32_t _rvSwizzle;
    BOOL _rvDrawable;   /* on the root: made for a CAMetalLayer */
    /* Mip levels store array slices consecutively. Cube textures use six slices per cube.
     * 3D depth halves at each level. Four-sample textures store each pixel as a 2×2 block
     * with sample offset (s & 1, s >> 1). */
    uint8_t _rvKind;
    NSUInteger _rvImgs, _rvDepth, _rvBaseSlice;
    NSUInteger _ioPlane;   /* retained IOSurface root owns the selected plane */
    mach_vm_address_t _ownedBoMap;   /* never set on texture views, imports or scanout wrappers */
    PectinV3DHeap *_rvHeap;          /* retained: gets the memory back on release (WindowServer) */
    uint64_t _rvHeapBytes;           /* allocated for it, at least _allocationBytes */
    uint32_t _rvHeapBefore;          /* the heap's memory given out before it */
    /* BC6H and BC7: the same texture as RGBA16F or RGBA8, which shaders read. Every copy into the blocks updates it.
     * Unlike Apple: V3D's texture unit has only BC1 to BC3. */
    PectinV3DTexture *_rvDecoded;
    /* PVRTC, ETC, EAC and ASTC: the texels, from the first shader on that the texture unit cannot give them to
     * (rv_tex_texels). _rvStale: the root's images, level by level, whose blocks are newer. */
    PectinV3DTexture *_rvTexels;
    uint8_t *_rvStale;
}
- (NSUInteger)width;
- (NSUInteger)height;
- (NSUInteger)depth;
- (NSUInteger)mipmapLevelCount;
- (NSUInteger)sampleCount;
- (NSUInteger)arrayLength;
- (NSUInteger)pixelFormat;
- (NSUInteger)textureType;
- (void *)contents;
- (uint32_t)gpuVa;
- (uint32_t)boHandle;
- (uint64_t)gpuResourceID;
- (void)didModifyData;
- (id)device;
- (NSString *)label;
- (void)setLabel:(NSString *)label;
- (void)replaceRegion:(MTLRegion)region
          mipmapLevel:(NSUInteger)level withBytes:(const void *)bytes bytesPerRow:(NSUInteger)bpr;
- (void)getBytes:(void *)dst bytesPerRow:(NSUInteger)bpr
      fromRegion:(MTLRegion)region mipmapLevel:(NSUInteger)level;
@end

static _Atomic uint64_t gPectinTexGen = 0;

/* stagedamage: what changed in each scanout surface since its last conversion */
typedef unsigned int rv_sd_lock_t;   /* os_unfair_lock: one 32-bit word, 0 = unlocked */
extern void os_unfair_lock_lock(void *lock);
extern void os_unfair_lock_unlock(void *lock);
#define os_unfair_lock rv_sd_lock_t
#define OS_UNFAIR_LOCK_INIT 0u
#include "stage_damage.inc"
#undef os_unfair_lock
#undef OS_UNFAIR_LOCK_INIT
/* texture 't' is written in a way the record cannot place: its surface is converted in full next time */
static inline void rv_tex_damage_all(PectinV3DTexture *t) {
    PectinV3DTexture *r = (t && t->_viewOf) ? t->_viewOf : t;
    if (gIsWindowServer && r && r->_iosurface) rv_sd_break(IOSurfaceGetID(r->_iosurface));
}

/* MTLTextureSwizzleChannels: four MTLTextureSwizzle (0 zero, 1 one, 2..5 red..alpha) */
typedef struct { uint8_t red, green, blue, alpha; } RvSwizzleChannels;
#define RV_SWIZZLE_IDENTITY 0x05040302u
/* packed (red | green << 8 | ...) -> 0 for the identity, 0xffffffff for a value above 5 */
static uint32_t rv_swz_norm(uint32_t sw) {
    if (sw == RV_SWIZZLE_IDENTITY || !sw) return 0;
    for (int c = 0; c < 4; ++c) if (((sw >> (8 * c)) & 0xffu) > 5u) return 0xffffffffu;
    return sw;
}
extern void objc_msgSend(void);
/* the descriptor's swizzle, packed (the identity when it has none) */
static uint32_t rv_desc_swizzle(id desc) {
    if (!desc || ![desc respondsToSelector:@selector(swizzle)]) return RV_SWIZZLE_IDENTITY;
    const RvSwizzleChannels c = ((RvSwizzleChannels (*)(id, SEL))objc_msgSend)(desc, @selector(swizzle));
    return (uint32_t)c.red | (uint32_t)c.green << 8 | (uint32_t)c.blue << 16 | (uint32_t)c.alpha << 24;
}
/* Apply the validated descriptor swizzle and keep QuartzCore's mark for textures of a CAMetalLayer. */
static id rv_tex_swizzled(id tex, id desc) {
    if (!tex) return tex;
    const uint32_t sw = rv_swz_norm(rv_desc_swizzle(desc));
    ((PectinV3DTexture *)tex)->_rvSwizzle = sw == 0xffffffffu ? 0 : sw;
    ((PectinV3DTexture *)tex)->_rvDrawable = [desc respondsToSelector:@selector(isDrawable)] && [desc isDrawable];
    return tex;
}

static void rv_ycc_describe(id texObj) {
    PectinV3DTexture *t = (PectinV3DTexture *)texObj;
    if (!t) return;
    const NSUInteger pf = t->_pixelFormat;
    t->_rvYccOrder = 0; t->_rvYccRaw = 0; t->_rvYccFull = 0;
    t->_rvYccKr = 0.299f; t->_rvYccKb = 0.114f;
    if (pf == 240u || pf == 501u) t->_rvYccOrder = 2;
    else if (pf == 241u || pf == 562u) t->_rvYccOrder = 1;
    else if ((pf == 505u || pf == 543u) && t->_iosurface && IOSurfaceGetPixelFormat(t->_iosurface) == 0x78343230u) /* x420 */
        t->_rvYccOrder = 3;
    else if (pf == 500u || pf == 502u || pf == 503u) t->_rvYccOrder = 3;
    else return;
    if (pf == 240u || pf == 241u || pf == 543u) { t->_rvYccRaw = 1; return; }
    if (!t->_iosurface) return;  /* no surface: BT.601 video range */
    const uint32_t fcc = IOSurfaceGetPixelFormat(t->_iosurface);
    /* full range: 'yuvf' and the 2-plane '420f' / '422f' / '444f' (QuartzCore makes 500 from both
     * '420v' and '420f': the range is the surface's) */
    t->_rvYccFull = (fcc == 0x79757666u /* 'yuvf' */ || fcc == 0x34323066u /* '420f' */ ||
                     fcc == 0x34323266u /* '422f' */ || fcc == 0x34343466u /* '444f' */) ? 1 : 0;
    id v = (id)IOSurfaceCopyValue(t->_iosurface, (void *)@"IOSurfaceYCbCrMatrix");
    const char *m = (v && [v isKindOfClass:[NSString class]]) ? [(NSString *)v UTF8String] : NULL;
    if (m && !strcmp(m, "ITU_R_709_2")) { t->_rvYccKr = 0.2126f; t->_rvYccKb = 0.0722f; }
    else if (m && !strcmp(m, "SMPTE_240M_1995")) { t->_rvYccKr = 0.212f; t->_rvYccKb = 0.087f; }
    else if (m && !strcmp(m, "ITU_R_2020")) { t->_rvYccKr = 0.2627f; t->_rvYccKb = 0.0593f; }
    else if (m && strcmp(m, "ITU_R_601_4") != 0) {
        /* a matrix this driver does not know: draw with BT.601 (Apple's default) and say so */
        static int sLogs = 0;
        if (sLogs < 8) {
            ++sLogs;
            char b[160];
            snprintf(b, sizeof(b), "Y'CbCr surface with unknown IOSurfaceYCbCrMatrix \"%.60s\": using BT.601", m);
            pectin_public_log(b);
        }
    }
    if (v) CFRelease((void *)v);
}
static inline uint64_t rv_uptime_ns(void) {
    return clock_gettime_nsec_np(RV_CLOCK_UPTIME_RAW);
}
static inline PectinV3DTexture *rv_tex_root(PectinV3DTexture *t) {
    return (t && t->_viewOf) ? t->_viewOf : t;
}
static inline void *rv_tex_surface(PectinV3DTexture *t) {
    PectinV3DTexture *root = rv_tex_root(t);
    return !root ? NULL : root->_parentBuf ? root->_parentBuf->_iosurface : root->_iosurface;
}
static inline uint32_t rv_ws_surface_id(PectinV3DTexture *t) {
    if (!gIsWindowServer) return 0;
    void *surface = rv_tex_surface(t);
    return surface ? IOSurfaceGetID(surface) : 0;
}
static inline void rv_tex_refresh_iosurf(PectinV3DTexture *t) {
    PectinV3DTexture *r = rv_tex_root(t);
    if (!r || !r->_iosurface) return;
    uint32_t seed = IOSurfaceGetSeed(r->_iosurface);
    if (seed != r->_lastIosurfSeed) {
        r->_lastIosurfSeed = seed;
        r->_cpuDirty = 1;
        r->_gpuNeedsCpuSync = 0;
        r->_contentGen = ++gPectinTexGen;
    }
}
/* Metal has written the surface under r. Other processes, such as the iOS Simulator's display, look for new contents
 * by its seed, and a write lock raises that. Unlike Apple: not in WindowServer, which copies the whole
 * picture to the display when the seed of its own surface has changed (rv_sd_take). */
static void rv_tex_raise_seed(PectinV3DTexture *r) {
    void *surface = rv_tex_surface(r);
    const uint32_t options = 2u; /* kIOSurfaceLockAvoidSync */
    if (surface && !gIsWindowServer && IOSurfaceLock(surface, options, NULL) == KERN_SUCCESS)
        IOSurfaceUnlock(surface, options, NULL);
}
static inline void rv_tex_mark_cpu_wrote(PectinV3DTexture *t) {
    PectinV3DTexture *r = rv_tex_root(t);
    if (!r) return;
    rv_tex_raise_seed(r);
    r->_cpuDirty = 1;
    r->_gpuNeedsCpuSync = 0;
    r->_uifDirty = 1;
    if (t != r) t->_uifDirty = 1;
    if (r->_iosurface) r->_lastIosurfSeed = IOSurfaceGetSeed(r->_iosurface);
    r->_contentGen = ++gPectinTexGen;
    rv_tex_damage_all(r);
}
/* The 2D path draws next: copies made of the contents so far are out of date. */
static inline void rv_tex_new_contents(PectinV3DTexture *t) {
    PectinV3DTexture *r = rv_tex_root(t);
    if (r) r->_contentGen = ++gPectinTexGen;
}
/* a draw whose rectangles the caller reports to rv_sd_draw() */
static inline void rv_tex_finish_gpu_draw(PectinV3DTexture *t, int skippedPostSync, uint64_t gen) {
    PectinV3DTexture *r = rv_tex_root(t);
    if (!r) return;
    rv_tex_raise_seed(r);
    r->_cpuDirty = 0;
    r->_gpuNeedsCpuSync = skippedPostSync ? 1 : 0;
    r->_uifDirty = 1;
    if (t != r) t->_uifDirty = 1;
    if (r->_iosurface) r->_lastIosurfSeed = IOSurfaceGetSeed(r->_iosurface);
    r->_contentGen = gen;
}
static inline void rv_tex_mark_gpu_drew(PectinV3DTexture *t, int skippedPostSync) {
    rv_tex_finish_gpu_draw(t, skippedPostSync, ++gPectinTexGen);
}
static inline void rv_tex_mark_gpu_wrote(PectinV3DTexture *t, int skippedPostSync) {
    rv_tex_mark_gpu_drew(t, skippedPostSync);
    rv_tex_damage_all(t);
}
static inline void rv_tex_sync_for_cpu(PectinV3DTexture *t) {
    PectinV3DTexture *r = rv_tex_root(t);
    if (!r) return;
    if (gIsWindowServer && r->_iosurface) mfrp_desktop_barrier();
    mfrp_wait_resource(r->_boHandle);
    if (r->_gpuNeedsCpuSync && r->_boHandle && r->_conn) {
        uint64_t t0 = rv_uptime_ns();
        uint64_t sh = r->_boHandle;
        IOConnectCallScalarMethod(r->_conn, 7 /* CACHE_SYNC */, &sh, 1, NULL, NULL);
        mfcs_perf_add_sync(rv_uptime_ns() - t0, (uint64_t)r->_bytesLen, 0, 1, 0);
        r->_gpuNeedsCpuSync = 0;
    }
}
static inline int rv_tex_is_gpu_clean(PectinV3DTexture *t) {
    if (!gIsWindowServer || !t) return 0;
    PectinV3DTexture *r = rv_tex_root(t);
    if (!r || r->_parentBuf) return 0;
    rv_tex_refresh_iosurf(r);
    return r->_cpuDirty == 0;
}
static inline uint64_t rv_tex_gen(PectinV3DTexture *t) {
    if (!t) return 0;
    PectinV3DTexture *r = rv_tex_root(t);
    if (!r || r->_parentBuf) return 0;
    rv_tex_refresh_iosurf(r);
    if (!r->_contentGen) r->_contentGen = ++gPectinTexGen;
    return r->_contentGen;
}

@interface PectinV3DArgumentEncoder : NSObject {
@public
    PectinV3DDevice *_device;
    PectinV3DBuffer *_argBuf;
    NSUInteger _argOff;
    NSString *_label;
    id _type;   // the shader's struct (MTLStructType), or nil for the fixed record
    NSUInteger _size, _align;
    uint8_t _scratch[256];
}
- (id)device;
- (NSUInteger)encodedLength;
- (NSUInteger)alignment;
- (void)setArgumentBuffer:(id)buf offset:(NSUInteger)off;
- (void)setArgumentBuffer:(id)buf startOffset:(NSUInteger)off arrayElement:(NSUInteger)el;
- (void)setBuffer:(id)buf offset:(NSUInteger)off atIndex:(NSUInteger)idx;
- (void)setBuffers:(const id *)bufs offsets:(const NSUInteger *)offs withRange:(NSRange)r;
- (void)setTexture:(id)tex atIndex:(NSUInteger)idx;
- (void)setTextures:(const id *)texs withRange:(NSRange)r;
- (void)setSamplerState:(id)s atIndex:(NSUInteger)idx;
- (void)setSamplerStates:(const id *)s withRange:(NSRange)r;
- (void *)constantDataAtIndex:(NSUInteger)idx;
- (NSString *)label;
- (void)setLabel:(NSString *)label;
@end

/* one MTLFunctionConstantValues entry as given: by name (name[0] != 0) or index, its
 * MTLDataType and raw bytes (vectors packed) */
struct RvFcVal { char name[64]; int index; unsigned dt; unsigned size; uint8_t bytes[16]; };
@interface PectinV3DFunction : NSObject {
@public
    NSString *_name;
    PectinV3DDevice *_device;
    /* the indexed MTLFunctionConstantValues it was specialised with (raw first 4 bytes per value;
     * diagnostics - named ones get their index from the AIR, see _fcVals) */
    uint64_t _fcSet[2];
    uint32_t _fc[128];
    int _fcCount;
    /* the library function it was made from, when a MTLFunctionDescriptor gave it another name
     * (specializedName): Core Animation's backdrop capture kernels "Kbds*" are QuartzCore's
     * backdrop_capture_compute_tile_l* specialised with function constants */
    NSString *_airName;
    /* every constant value it was specialised with, resolved against the AIR's own
     * declarations (!air.function_constants) when a pipeline is made from it */
    struct RvFcVal *_fcVals;
    int _fcValCount;
    /* the Apple library its library was loaded from (RV_LIB_*; 0: not one of them): where
     * WindowServer's pipelines take the function's AIR from */
    int _rvSrc;
}
- (NSString *)name;
- (id)device;
- (NSUInteger)functionType;
@end

@interface PectinV3DLibrary : NSObject {
@public
    PectinV3DDevice *_device;
    NSString *_label;
    int _rvSrc;   /* RV_LIB_*: the Apple library (metallib) WindowServer loaded it from, 0: another */
}
- (id)newFunctionWithName:(NSString *)name;
- (id)newFunctionWithName:(NSString *)name constantValues:(id)vals error:(NSError **)err;
- (id)device;
- (NSString *)label;
- (void)setLabel:(NSString *)label;
@end

@interface PectinV3DComputePipelineState : NSObject {
@public
    PectinV3DDevice *_device;
    NSString *_fnName;
    void *_mfcs;              /* struct mfcs_pipeline: kernel translated from the function's AIR */
    NSString *_rvLabel;
    NSUInteger _rvMaxThreads; /* the descriptor's maxTotalThreadsPerThreadgroup, 0 = none */
}
- (id)device;
- (NSUInteger)maxTotalThreadsPerThreadgroup;
- (NSUInteger)threadExecutionWidth;
- (NSUInteger)staticThreadgroupMemoryLength;
@end

@interface PectinV3DRenderPipelineState : NSObject {
@public
    PectinV3DDevice *_device;
    NSString *_label;
    NSString *_vertName;
    NSString *_fragName;
    /* Exact CPU composition (rv_*): vertex layout, blend state and shader classification */
    int _rvVs, _rvFs;
    int _rvVdValid;
    BOOL _packedVertexColor;
    uint8_t _rvAttrFmt[8], _rvAttrBuf[8];
    uint16_t _rvAttrOff[8];
    uint32_t _rvStride[8];
    uint8_t _rvStep[8];
    int _rvBlend;
    uint8_t _rvSrcRGB, _rvDstRGB, _rvOpRGB, _rvSrcA, _rvDstA, _rvOpA, _rvWriteMask;
    NSUInteger _rvColorPf;
    int _rvTexMatrix;     /* QuartzCore texture matrix at vertex buffer 3 */
    int _rvQcOp, _rvQcIn0, _rvQcIn1;
    int _rvGlassTint;     /* 1 fixed tint, 2 analytic shape, 3 texture-backed shape */
    int _rvPlusD;         /* "Bpld" in the fragment name: plus-darker blend done in the shader */
    int _rvTexFn;         /* RV_TF_*: extra texture-stage function ("Tmpc" luminance curve, ...) */
    int _rvBlendFn;       /* RV_BF_*: in-shader blend ("Bvcm" vibrant colour matrix of the destination) */
    int _rvFloatOut;      /* "Xhfcu": raw float output (SDF passes) */
    int _rvUnbounded;     /* output stage "X...u" (UberShader unbounded_range): RGB not clamped to [0, 1] */
    int _rvIgnoreColor;   /* "Timg" (tfn=1) / "Tc33" (tfn=18): stage ignores vertex colour */
    int _rvBlurTaps;      /* != 0: QuartzCore blur/downsample fragment pass (tap layout in _rvBlurKind) */
    int _rvBlurKind;      /* RV_BLUR_*: how the real shader reads DownsampleBlurUniforms / NarrowBlurUniforms */
    int _rvLogged;
    uint64_t _fcSet[2];   /* fragment function constants, for the log (WindowServer: resolved against the AIR) */
    uint32_t _fc[128];
    void *_mfrp;          /* struct mfrp_pipeline: application pipeline translated from AIR */
    BOOL _fragmentConfig; /* application pipeline of QuartzCore's generic shader: mfrp_pipeline_desc.fs_config */
    void *_rvAir;         /* WindowServer: RvWsAir, a QuartzCore pass run from its AIR (rv_ws_air_draw) */
    int _rvAirState;      /* 0 none, 1 AIR found, 2 mfrp pipeline made, -1 failed (hand path, logged) */
    /* tile render pipeline (MTLTileRenderPipelineDescriptor): its tile function as an mfcs kernel
     * (PectinV3DComputePipelineState), the render targets of its tile memory and their formats */
    id _rvTileCs;
    uint32_t _rvTileRts;
    NSUInteger _rvTilePf[8];
    BOOL _rvTileTgMatch;
}
- (id)device;
- (NSString *)label;
@end

@interface PectinV3DDepthStencilState : NSObject {
@public
    PectinV3DDevice *_device;
    BOOL _depthWrite;
    /* MTLDepthStencilDescriptor (application render pipelines) */
    uint8_t _depthCompare;          /* MTLCompareFunction */
    uint8_t _stencilEnabled;
    uint8_t _st[2][6];              /* front, back: compare, fail, depth fail, pass, read mask, write mask */
}
- (id)device;
@end

@interface PectinV3DSamplerState : NSObject {
@public
    PectinV3DDevice *_device;
    int _rvValid, _rvNormalized, _rvLinear;
    /* full descriptor (compute kernels sample through mfcs): MTLSamplerMinMagFilter,
     * MTLSamplerAddressMode, MTLSamplerBorderColor, MTLSamplerMipFilter */
    uint8_t _rvMinLinear, _rvMagLinear, _rvAddrS, _rvAddrT, _rvBorder, _rvMip;
    /* MTLSamplerAddressMode of r (3D textures), MTLCompareFunction (sample_compare) */
    uint8_t _rvAddrR, _rvCompare;

    float _rvLodMin, _rvLodMax;
    uint8_t _rvAniso;
}
- (id)device;
- (uint64_t)gpuResourceID;
@end

@interface PectinV3DHeap : NSObject {
@public
    PectinV3DDevice *_device;
    NSUInteger _size;
    NSUInteger _usedSize;
    NSUInteger _storageMode;
    NSUInteger _cpuCacheMode;
    NSUInteger _hazardTrackingMode;
    NSUInteger _type;                 /* MTLHeapType: 0 automatic, 1 placement */
    NSString *_label;
    /* the heap's memory, made with its first buffer (applications) */
    PectinV3DBuffer *_back;
    BOOL _backTried;
    pectin_unfair_lock _lock;
    struct rv_span { NSUInteger off, len; } *_used;   /* automatic heaps: ranges in use, by offset */
    NSUInteger _nUsed, _capUsed;
    struct rv_heap_cache _kept;       /* WindowServer: memory of released textures */
}
- (id)device;
- (NSUInteger)size;
- (NSUInteger)usedSize;
- (NSUInteger)currentAllocatedSize;
- (NSUInteger)maxAvailableSizeWithAlignment:(NSUInteger)alignment;
- (NSUInteger)storageMode;
- (NSUInteger)cpuCacheMode;
- (NSUInteger)hazardTrackingMode;
- (NSUInteger)type;
- (NSString *)label;
- (void)setLabel:(NSString *)label;
- (id)newBufferWithLength:(NSUInteger)length options:(NSUInteger)options;
- (id)newBufferWithLength:(NSUInteger)length options:(NSUInteger)options offset:(NSUInteger)offset;
- (id)newTextureWithDescriptor:(id)desc;
- (id)newTextureWithDescriptor:(id)desc offset:(NSUInteger)offset;
- (NSUInteger)setPurgeableState:(NSUInteger)state;
@end

@interface PectinV3DFence : NSObject {
@public
    PectinV3DDevice *_device;
    NSString *_label;
}
- (id)device;
- (NSString *)label;
- (void)setLabel:(NSString *)label;
@end

@interface PectinV3DEvent : NSObject {
@public
    PectinV3DDevice *_device;
    uint64_t _signaledValue;   /* the value of an MTLEvent (newEvent) */
    NSString *_label;
    /* MTLSharedEvent: the value lives in a page that a mach memory entry (_entry, the handle's
     * eventPort) shares with other processes; _val points at it (or at _signaledValue) */
    volatile uint64_t *_val;
    void *_page;
    mach_port_t _entry;
    BOOL _shared;
    BOOL _watching;
}
- (id)device;
- (uint64_t)signaledValue;
- (void)setSignaledValue:(uint64_t)val;
- (NSString *)label;
- (void)setLabel:(NSString *)label;
@end
static void rv_event_signal(PectinV3DEvent *e, uint64_t v, BOOL onlyRaise);
static inline uint64_t rv_event_value(PectinV3DEvent *e) {
    return __atomic_load_n(e->_val ? e->_val : &e->_signaledValue, __ATOMIC_ACQUIRE);
}

/* =========================================================================
 * Encoders, CommandBuffer, CommandQueue
 * ========================================================================= */
struct rv_cb_op {
    int kind;       /* RV_OP_ENCODER (obj: PectinV3DRecEncoder), RV_OP_WAIT, RV_OP_SIGNAL (obj: event) */
    id obj;         /* retained */
    uint64_t value;
};
enum { RV_OP_ENCODER = 1, RV_OP_WAIT = 2, RV_OP_SIGNAL = 3 };
/* Handlers of a command buffer, in the order they were added. None may be lost: QuartzCore releases
 * the surfaces of a frame in completed handlers, one for each. */
struct rv_handlers { id *list; int n, cap; };
static void rv_handlers_add(struct rv_handlers *h, id block) {
    if (h->n == h->cap) {
        h->cap = h->cap ? 2 * h->cap : 32;
        h->list = realloc(h->list, (size_t)h->cap * sizeof(id));
        if (!h->list) __builtin_trap();
    }
    h->list[h->n++] = [block copy];
}
static struct rv_handlers rv_handlers_take(struct rv_handlers *h) {
    const struct rv_handlers taken = *h;
    memset(h, 0, sizeof(*h));
    return taken;
}
static void rv_handlers_free(struct rv_handlers h) {
    for (int i = 0; i < h.n; ++i) [h.list[i] release];
    free(h.list);
}
static void rv_handlers_run(struct rv_handlers h, id cb) {
    for (int i = 0; i < h.n; ++i) pectin_invoke_block1(h.list[i], cb);
    rv_handlers_free(h);
}
@class PectinV3DCommandBuffer;
@interface PectinV3DCommandBuffer : NSObject {
@public
    PectinV3DDevice *_device;
    id _queue;
    mach_port_t _conn;
    NSUInteger _status;
    double _gpuDurationSec;
    NSString *_label;
    struct rv_handlers _scheduled, _completed;
    /* encodeSignalEvent: values become visible when the command buffer completes, not at encode */
    id _sigEv[16];
    uint64_t _sigVal[16];
    int _sigCount;
    PectinV3DTexture *_presentTex;
    int _presentRank; /* pectin_present_rank() of _presentTex: 2 = exact FB size, 1 = same-aspect >= FB */
    BOOL _cpuWrotePresent;
    id _userDict;
    struct rv_handlers _committed;
    struct mfrp_ticket _renderTicket;
    char _rvErr[256];          /* first GPU work failure: status Error, -error describes it */
    long _rvErrCode;           /* its MTLCommandBufferError code; 0 means Internal */
    double _gpuStart, _gpuEnd; /* host seconds (mach_absolute_time base) */
    /* presentDrawable: (applications): presented when the command buffer is scheduled */
    struct rv_drawable { id drawable; double time; int mode; } *_rvDrawables;   /* 0 present, 1 at time, 2 after minimum duration */
    int _rvDrawableCount, _rvDrawableCap;
    /* deferred execution (applications): from an encodeWaitForEvent: whose value has not been
     * reached on, the command buffer records its work (rv_cb_op) and runs it after -commit, in
     * queue order, once the waits are satisfied (rv_q_run) */
    BOOL _rvDefer, _rvDeferCounted;
    BOOL _rvQueued, _rvReady;   /* it has its place in the queue; it is committed */
    void *_rvScheduledGroup, *_rvCompletedGroup;
    int _rvOverlap;   /* 1: committed, its last GPU job still runs (rv_overlap_finish) */
    /* WindowServer's encoders that another thread runs (PectinV3DAheadEncoder). What that thread keeps in this object
     * is off limits to the encoding one until mf_stream_drain(). */
    BOOL _aheadUsed, _aheadLeft;   /* it has such encoders; and work that ran at once */
    uint32_t _aheadSurface;        /* the display surface they draw to */
    BOOL _aheadGoesOn;             /* its picture is not shown: WindowServer draws on before it swaps */
    PectinV3DTexture *_rvCapture;  /* the picture of a window or screen that it draws */
    void **_rvHeld;                /* IOSurfaces its recorded work uses, in use until it completes */
    int _rvHeldCount, _rvHeldCap;
    struct rv_cb_op *_rvOps;
    int _rvNops, _rvCapOps, _rvPc;
    PectinV3DCommandBuffer *_rvNext;
    NSUInteger _rvProtection, _rvErrorOptions;   /* what the application set */
}
- (id)blitCommandEncoder;
- (id)computeCommandEncoder;
- (id)renderCommandEncoderWithDescriptor:(id)desc;
- (void)commit;
- (void)waitUntilCompleted;
- (void)waitUntilScheduled;
- (void)addScheduledHandler:(void (^)(id))block;
- (void)addCompletedHandler:(void (^)(id))block;
- (NSUInteger)status;
- (double)GPUStartTime;
- (double)GPUEndTime;
- (id)device;
- (NSString *)label;
- (void)setLabel:(NSString *)label;
- (NSError *)error;
@end

@interface PectinV3DBlitCommandEncoder : NSObject {
@public
    PectinV3DCommandBuffer *_cb;
    NSString *_label;
}
- (void)copyFromBuffer:(PectinV3DBuffer *)src sourceOffset:(NSUInteger)srcOff
              toBuffer:(PectinV3DBuffer *)dst destinationOffset:(NSUInteger)dstOff
                  size:(NSUInteger)size;
- (void)copyFromTexture:(PectinV3DTexture *)src sourceSlice:(NSUInteger)ss sourceLevel:(NSUInteger)sl
           sourceOrigin:(MTLOrigin)so sourceSize:(MTLSize)sz
              toTexture:(PectinV3DTexture *)dst destinationSlice:(NSUInteger)ds destinationLevel:(NSUInteger)dl
      destinationOrigin:(MTLOrigin)do_;
- (void)synchronizeResource:(id)res;
- (void)endEncoding;
@end

/* The buffers useResource: and useHeap: name. A function reaches them by addresses it reads from an argument
 * buffer, so a job is told of them (they are in GPU memory anyway) to keep the CPU's and GPU's caches in step. */
struct rv_used_set {
    struct mfcs_buffer *gpu;
    PectinV3DBuffer **b;   /* retained */
    uint32_t n, cap;
};

@interface PectinV3DComputeCommandEncoder : NSObject {
@public
    PectinV3DCommandBuffer *_cb;
    PectinV3DComputePipelineState *_pso;
    PectinV3DBuffer *_boundBufs[31];
    PectinV3DTexture *_boundTexs[16];
    uint8_t _inlineBytes[12][256];
    NSUInteger _inlineLens[12];
    NSUInteger _boundOffs[31];
    id _boundSamps[16];
    /* Per-binding LOD clamps override the sampler defaults. */
    uint8_t _sampLodSet[16];
    float _sampLodMin[16], _sampLodMax[16];
    /* setBytes data of any size and slot (compute kernels from AIR) */
    uint8_t *_csBytes[31];
    NSUInteger _csBytesLen[31], _csBytesCap[31];
    /* explicit compute imageblock dimensions (setImageblockWidth:height:) */
    NSUInteger _ibWidth, _ibHeight;
    /* [[threadgroup(n)]] buffer lengths (setThreadgroupMemoryLength:atIndex:) */
    NSUInteger _tgLen[31];
    NSString *_label;
    NSUInteger _dispatchType;   /* MTLDispatchType the encoder was made with */
    BOOL _usesIndirect;         /* useResource / useHeap: kernels may reach more than the bound resources */
    struct rv_used_set _used;   /* the buffers among those */
}
- (void)setComputePipelineState:(PectinV3DComputePipelineState *)pso;
- (void)setBuffer:(PectinV3DBuffer *)buf offset:(NSUInteger)offset atIndex:(NSUInteger)idx;
- (void)setBytes:(const void *)bytes length:(NSUInteger)len atIndex:(NSUInteger)idx;
- (void)setTexture:(PectinV3DTexture *)tex atIndex:(NSUInteger)idx;
- (void)setSamplerState:(id)s atIndex:(NSUInteger)idx;
- (void)setThreadgroupMemoryLength:(NSUInteger)len atIndex:(NSUInteger)idx;
- (void)dispatchThreadgroups:(MTLSize)grid threadsPerThreadgroup:(MTLSize)tg;
- (void)dispatchThreads:(MTLSize)threads threadsPerThreadgroup:(MTLSize)tg;
- (void)endEncoding;
@end

#include "encoder/textures.h"
#include "encoder/inline_data.h"
#include "encoder/geometry.h"

struct rv_mirror_set;
@interface PectinV3DRenderCommandEncoder : NSObject {
@public
    PectinV3DCommandBuffer *_cb;
    PectinV3DTexture *_colorTex;
    PectinV3DRenderPipelineState *_pso;
    PectinV3DDepthStencilState *_dss;
    PectinV3DBuffer *_vbufs[16];
    NSUInteger _voffs[16];
    PectinV3DBuffer *_fbufs[16];
    NSUInteger _foffs[16];
    PectinEncoderTextures _textures;
    PectinInlineData _vertexData[8], _fragmentData[12];
    MTLViewport _vp;
    BOOL _hasVp;
    MTLScissorRect _scissor;
    BOOL _hasScissor;
    BOOL _cullBack;
    BOOL _hwPassActive;
    BOOL _wsHwPassActive;
    BOOL _cpuWrote;
    PectinV3DSamplerState *_fragSamp[16];
    /* tile render pipelines (-dispatchThreadsPerTile:): bound pipeline, the tile function's
     * bindings, the pass's tile size (0: 32) */
    PectinV3DRenderPipelineState *_tilePso;
    PectinV3DComputeCommandEncoder *_tileCE;
    uint32_t _tileW, _tileH;
    /* WindowServer draws from AIR: the open mfrp pass (struct mfrp_pass *), its target, the
     * buffers it reads and its draws so far (rv_ws_air_pass_end) */
    void *_airPass;
    PectinV3DTexture *_airDst;
    struct rv_mirror_set *_airMir;
    uint32_t _airDraws;
    void *_airShare;   /* the target as struct mfws_surface when the pass can join the compositor's job */
}
- (void)setRenderPipelineState:(id)pso;
- (void)setDepthStencilState:(id)dss;
- (void)setViewport:(MTLViewport)vp;
- (void)setScissorRect:(MTLScissorRect)rc;
- (void)setCullMode:(NSUInteger)mode;
- (void)setFrontFacingWinding:(NSUInteger)winding;
- (void)setVertexBuffer:(PectinV3DBuffer *)buf offset:(NSUInteger)off atIndex:(NSUInteger)idx;
- (void)setVertexBytes:(const void *)bytes length:(NSUInteger)len atIndex:(NSUInteger)idx;
- (void)setFragmentBuffer:(PectinV3DBuffer *)buf offset:(NSUInteger)off atIndex:(NSUInteger)idx;
- (void)setFragmentBytes:(const void *)bytes length:(NSUInteger)len atIndex:(NSUInteger)idx;
- (void)setFragmentTexture:(id)tex atIndex:(NSUInteger)idx;
- (void)setFragmentSamplerState:(id)s atIndex:(NSUInteger)idx;
- (void)setFragmentTexture:(id)tex atTextureIndex:(NSUInteger)ti samplerState:(id)s atSamplerIndex:(NSUInteger)si;
- (void)drawPrimitives:(NSUInteger)primType vertexStart:(NSUInteger)vstart vertexCount:(NSUInteger)vcount;
- (void)drawPrimitives:(NSUInteger)primType vertexStart:(NSUInteger)vstart vertexCount:(NSUInteger)vcount instanceCount:(NSUInteger)icount;
- (void)endEncoding;
@end

@interface PectinV3DCommandQueue : NSObject {
@public
    PectinV3DDevice *_device;
    mach_port_t _conn;
    NSString *_label;
    /* the enqueued command buffers that have not run yet, in the order they run */
    PectinV3DCommandBuffer *_rvHead, *_rvTail;
    int _rvDeferring;          /* command buffers of this queue that defer and have not run yet */
    pectin_unfair_lock _rvLock;
    int _rvRunning, _rvKick, _rvPosted;
    void *_rvSlots;
    NSUInteger _rvLimit;
}
- (id)commandBuffer;
- (id)commandBufferWithUnretainedReferences;
- (id)device;
- (NSString *)label;
- (void)setLabel:(NSString *)label;
@end

static struct {
    mach_port_t accelPort;
    mach_port_t conn;
    mach_port_t waitConn;   /* WindowServer, only for tint.h */
    id accelService;
    uint64_t registryID;
    uint32_t ver, iprev, totalQpus;
    uint64_t allocatedBytes;
    PectinClearState clear;
    int isWindowServer;
    int displayDirectedSwaps;
    int useHwBo;
    uint64_t flips;
    PectinRenderer hwCtx;
} gDev;
static PectinDisplay gDisplay;
static PectinDisplay gSecondDisplay = {.index = 1};   /* only drawn to directly, see rv_direct_target */
/* A display shows HDR: WindowServer composites for it in BT.2020 half-float, with values above white */
static inline bool rv_hdr_desktop(void) { return gDisplay.mode.white || gSecondDisplay.mode.white; }

/* CoreMedia's color space for a BT.709 film is not the one that QuartzCore knows as BT.709, so
 * without ICC support a display takes no film on a layer of its own. QuartzCore's own setting skips that check. */
static void rv_films_on_their_own_layer(bool on) {
    const char *(*option)(unsigned) = (const char *(*)(unsigned))dlsym((void *)-2, "CAGetDebugOptionEnvVariableName");
    void (*setOption)(unsigned, unsigned) = (void (*)(unsigned, unsigned))dlsym((void *)-2, "CASetDebugOption");
    const unsigned any = 115;
    const char *name = option && setOption ? option(any) : NULL;
    if (!name || strcmp(name, "CA_DETACH_ANY_PRIMARIES")) {
        static int logged;
        if (!__atomic_exchange_n(&logged, 1, __ATOMIC_RELAXED)) pectin_public_log("QuartzCore has no setting for films on their own layer");
        return;
    }
    setOption(any, on);
    pectin_public_log(on ? "Films may have a layer of their own" : "Films stay on the GPU");
}

/* films.h. Only while rv_tint_main() hears of films that the display refuses. */
static struct {
    rv_sd_lock_t lock;
    bool follows, on;
    PectinFilms films;
} gFilms;

static bool rv_film_tag(void *surface, NSString *key, const char *a, const char *b, bool missing) {
    id value = (id)IOSurfaceCopyValue(surface, (void *)key);
    const char *name = value && [value isKindOfClass:[NSString class]] ? [(NSString *)value UTF8String] : NULL;
    const bool ok = value ? name && (!strcmp(name, a) || (b && !strcmp(name, b))) : missing;
    if (value) CFRelease((void *)value);
    return ok;
}
/* `colors` as in the driver's film::Colors. */
static PectinFilm rv_film(void *surface) {
    const uint32_t code = IOSurfaceGetPixelFormat(surface);
    if (!pectin_film_code(code)) return (PectinFilm){0};
    return (PectinFilm){code, (uint32_t)IOSurfaceGetWidth(surface), (uint32_t)IOSurfaceGetHeight(surface),
        rv_film_tag(surface, @"IOSurfaceYCbCrMatrix", "ITU_R_709_2", "ITU_R_601_4", true) &&
        rv_film_tag(surface, @"IOSurfaceColorPrimaries", "ITU_R_709_2", NULL, true) &&
        !rv_film_tag(surface, @"IOSurfaceTransferFunction", "SMPTE_ST_2084_PQ", "ITU_R_2100_HLG", false)};
}
typedef void *PectinDispatchQueue;
extern PectinDispatchQueue dispatch_get_global_queue(long identifier, unsigned long flags);
extern void dispatch_async_f(PectinDispatchQueue queue, void *context, void (*work)(void *));
/* QuartzCore waits for WindowServer's lock when the setting changes, and WindowServer can hold it while it draws.
 * So never from a thread that draws, nor with gFilms.lock, which such a thread takes. */
static void rv_films_set(void *unused) {
    (void)unused;
    static rv_sd_lock_t one;
    static bool set;
    os_unfair_lock_lock(&one);
    os_unfair_lock_lock(&gFilms.lock);
    const bool on = gFilms.on;
    os_unfair_lock_unlock(&gFilms.lock);
    if (on != set) rv_films_on_their_own_layer(set = on);
    os_unfair_lock_unlock(&one);
}
static void rv_films_apply_locked(void) {
    const bool on = gFilms.follows && gFilms.films.on;
    if (on == gFilms.on) return;
    gFilms.on = on;
    dispatch_async_f(dispatch_get_global_queue(0, 0), NULL, rv_films_set);
}
static void rv_films_follow(bool follows) {
    os_unfair_lock_lock(&gFilms.lock);
    gFilms.follows = follows;
    rv_films_apply_locked();
    os_unfair_lock_unlock(&gFilms.lock);
}
/* WindowServer binds a texture to draw with it. */
static void rv_film_bound(id object) {
    PectinV3DTexture *t = gIsWindowServer ? rv_tex_root(pectin_as_texture(object)) : nil;
    if (!t || !t->_rvFilm.code) return;
    os_unfair_lock_lock(&gFilms.lock);
    (void)pectin_film_drawn(&gFilms.films, t->_rvFilm, rv_hdr_desktop(), rv_uptime_ns());
    rv_films_apply_locked();
    os_unfair_lock_unlock(&gFilms.lock);
}
static void rv_film_refused(uint32_t sid) {
    void *surface = IOSurfaceLookup(sid);
    const PectinFilm film = surface ? rv_film(surface) : (PectinFilm){0};
    if (surface) CFRelease(surface);
    os_unfair_lock_lock(&gFilms.lock);
    pectin_film_refused(&gFilms.films, film, rv_uptime_ns());
    rv_films_apply_locked();
    os_unfair_lock_unlock(&gFilms.lock);
}

/* Present diagnostics -> /private/tmp/pectin_present.log (WindowServer only, capped). */
static int gPresentLogFd = -1;
static int gPresentLogLines = 0;
#define PECTIN_PRESENT_LOG(fmt, ...) do { \
    if (gIsWindowServer && gPresentLogLines < 200) { \
        if (gPresentLogFd < 0) gPresentLogFd = open("/private/tmp/pectin_present.log", 0x0601, 0644); \
        if (gPresentLogFd >= 0) { \
            char _plb[240]; \
            int _pn = snprintf(_plb, sizeof(_plb), fmt "\n", ##__VA_ARGS__); \
            if (_pn > 0) { \
                if ((size_t)_pn > sizeof(_plb) - 1) _pn = (int)(sizeof(_plb) - 1); \
                ++gPresentLogLines; \
                (void)write(gPresentLogFd, _plb, (size_t)_pn); \
            } \
        } \
    } \
} while (0)

/* Query active logical display size (DisplayWidth/DisplayHeight and canvas-width/canvas-height)
 * published by PectinMobileFramebuffer (AppleCLCD2) so live System Settings -> Displays switches
 * (1280x720, 1440x900, 1600x900, 1024x768, 800x600, 640x480, HiDPI scaled canvases, ...) are
 * accepted immediately by pectin_present_rank() and scaled onto the physical HDMI framebuffer. */
static mach_port_t gPectinMfbSvc = 0;
static uint32_t gPectinDispW = 0, gPectinDispH = 0;
static uint32_t gPectinCanvasW = 0, gPectinCanvasH = 0;
static uint32_t gPectinSwapW = 0, gPectinSwapH = 0;
static uint64_t gPectinDispLastTick = 0;
static int gPectinMfbTried = 0;

static inline uint32_t pectin_ioreg_read_u32(mach_port_t svc, NSString *key) {
    if (!svc || !key) return 0u;
    void *v = IORegistryEntryCreateCFProperty(svc, (void *)key, NULL, 0u);
    if (!v) return 0u;
    uint32_t out = 0u;
    if ([(id)v respondsToSelector:@selector(unsignedIntValue)])
        out = [(id)v unsignedIntValue];
    CFRelease(v);
    return out;
}

static void pectin_refresh_display_size(int force) {
    if (!gIsWindowServer) return;
    uint64_t now = mach_absolute_time();
    /* Throttle: ~250ms periodic refresh, ~20ms when force-probed on an unrecognized IOSurface size. */
    uint64_t minInterval = force ? 1080000ULL : 13500000ULL;
    if (gPectinDispLastTick && (now - gPectinDispLastTick) < minInterval) return;
    gPectinDispLastTick = now;
    if (!gPectinMfbSvc) {
        if (gPectinMfbTried >= 8) return;
        ++gPectinMfbTried;
        void *m = IOServiceMatching("PectinMobileFramebuffer");
        if (m) gPectinMfbSvc = IOServiceGetMatchingService(0u, m);
        if (!gPectinMfbSvc) {
            m = IOServiceMatching("IOMobileFramebuffer");
            if (m) gPectinMfbSvc = IOServiceGetMatchingService(0u, m);
        }
        if (!gPectinMfbSvc) return;
    }
    uint32_t dw = pectin_ioreg_read_u32(gPectinMfbSvc, @"DisplayWidth");
    uint32_t dh = pectin_ioreg_read_u32(gPectinMfbSvc, @"DisplayHeight");
    uint32_t cw = pectin_ioreg_read_u32(gPectinMfbSvc, @"canvas-width");
    uint32_t ch = pectin_ioreg_read_u32(gPectinMfbSvc, @"canvas-height");
    uint32_t sw = pectin_ioreg_read_u32(gPectinMfbSvc, @"SwapSrcWidth");
    uint32_t sh = pectin_ioreg_read_u32(gPectinMfbSvc, @"SwapSrcHeight");
    if (dw != gPectinDispW || dh != gPectinDispH || cw != gPectinCanvasW || ch != gPectinCanvasH ||
        sw != gPectinSwapW || sh != gPectinSwapH) {
        gPectinDispW = dw; gPectinDispH = dh;
        gPectinCanvasW = cw; gPectinCanvasH = ch;
        gPectinSwapW = sw; gPectinSwapH = sh;
        PECTIN_PRESENT_LOG("display mode updated: disp=%ux%u canvas=%ux%u swap=%ux%u (phys fb=%ux%u)",
                          dw, dh, cw, ch, sw, sh, gDisplay.mode.width, gDisplay.mode.height);
    }
}

static inline int pectin_matches_logical_display(PectinV3DTexture *t) {
    if (gPectinSwapW && gPectinSwapH &&
        (gPectinSwapW != gDisplay.mode.width || gPectinSwapH != gDisplay.mode.height) &&
        t->_width == gPectinSwapW && t->_height == gPectinSwapH)
        return 1;
    if (gPectinCanvasW && gPectinCanvasH &&
        (gPectinCanvasW != gDisplay.mode.width || gPectinCanvasH != gDisplay.mode.height) &&
        t->_width == gPectinCanvasW && t->_height == gPectinCanvasH)
        return 1;
    if (gPectinDispW && gPectinDispH &&
        (gPectinDispW != gDisplay.mode.width || gPectinDispH != gDisplay.mode.height) &&
        t->_width == gPectinDispW && t->_height == gPectinDispH)
        return 1;
    return 0;
}

/* Known standard macOS display & scaled logical resolutions (exact 1x or 2x HiDPI).
 * macOS scaled modes keep AppleCLCD2 DisplayWidth/canvas-width at physical 1920x1080 while
 * WindowServer renders its double-buffered swapchain IOSurfaces at the scaled size (e.g. 1280x720)
 * expecting IOMFB SwapSubmit scaling. Arbitrary app window sizes (e.g. 740x625) are excluded. */
static inline int pectin_is_std_display_mode(NSUInteger w, NSUInteger h) {
    static const uint16_t kModes[][2] = {
        { 3840, 2160 }, { 3440, 1440 }, { 3360, 1890 }, { 3200, 1800 },
        { 3008, 1692 }, { 2880, 1620 }, { 2560, 1600 }, { 2560, 1440 },
        { 2560, 1080 }, { 2304, 1296 }, { 2048, 1536 }, { 2048, 1152 },
        { 1920, 1200 }, { 1920, 1080 }, { 1680, 1050 }, { 1600, 1200 },
        { 1600,  900 }, { 1536,  864 }, { 1440,  900 }, { 1440,  810 },
        { 1400, 1050 }, { 1366,  768 }, { 1360,  768 }, { 1344, 1008 },
        { 1344,  756 }, { 1280, 1024 }, { 1280,  960 }, { 1280,  800 },
        { 1280,  720 }, { 1152,  870 }, { 1152,  864 }, { 1152,  648 },
        { 1024,  768 }, { 1024,  640 }, { 1024,  576 }, {  960,  600 },
        {  960,  540 }, {  840,  525 }, {  800,  600 }, {  720,  480 },
        {  640,  480 }
    };
    const size_t n = sizeof(kModes) / sizeof(kModes[0]);
    for (size_t i = 0; i < n; ++i) {
        NSUInteger mw = kModes[i][0], mh = kModes[i][1];
        if ((w == mw && h == mh) || (w == (mw << 1) && h == (mh << 1)))
            return 1;
    }
    return 0;
}

/* Is this render/blit target the WindowServer display surface that should be scanned out?
 * Only the full-screen display surface may be presented. Window backing stores, glass/backdrop
 * and shadow intermediates and other offscreen IOSurfaces (anything that is not screen-sized)
 * are rejected.
 *   4/3: active logical/canvas/swap display size from AppleCLCD2 when != physical fb (4=BGRA8, 3=other)
 *   3/2: exact physical framebuffer size (3=BGRA8, 2=other like RGBA16F)
 *   1:   standard macOS display mode (scaled swapchain like 1280x720) or same-aspect >= fb HiDPI;
 *        only wins when no Rank >= 2 exact framebuffer target was drawn in the command buffer
 *   0:   never present */
/* QuartzCore names the IOSurfaces it allocates (kIOSurfaceName): the display swap chain that
 * WindowServer hands to IOMobileFramebuffer is "CA Framebuffer" ("CA Transient Framebuffer" while a
 * display reconfigures); full-screen intermediates have their own names ("CA Snapshot",
 * "CA Flipbook Frame", "CA Assembly Buffer", "CA Clone Surface", "CA Backdrops", ...). Only a
 * framebuffer may be scanned out: presenting a screen-sized intermediate at its commit put a frame
 * that WindowServer never swapped on the screen. */
static int gRvSeenCaFramebuffer = 0;
static int pectin_surface_kind(PectinV3DTexture *t) {
    if (!t || !t->_iosurface) return 3;
    if (t->_rvSurfKind == 1 || t->_rvSurfKind == 2 || t->_rvSurfKind == 4) return t->_rvSurfKind;
    if (t->_rvSurfKind == 3 && (t->_rvSurfTries > 64 || (++t->_rvSurfTries & 7) != 0)) return 3;
    t->_rvSurfName[0] = 0;
    id v = (id)IOSurfaceCopyValue(t->_iosurface, (void *)@"IOSurfaceName");
    const char *n = (v && [v isKindOfClass:[NSString class]]) ? [(NSString *)v UTF8String] : NULL;
    if (n && n[0]) {
        size_t k = 0;
        for (; n[k] && k < sizeof(t->_rvSurfName) - 1; ++k) t->_rvSurfName[k] = n[k];
        t->_rvSurfName[k] = 0;
        /* "CA Framebuffer" / "CA Transient Framebuffer": scanout. Known QuartzCore intermediates
         * (deny list, names from QuartzCore): never scanout. Any other name keeps the size ranking,
         * so an unexpected swap-chain name can never turn the screen off. */
        static const char *const kIntermediates[] = {
            "CA Snapshot", "CA Flipbook Intermediate Clone Frame", "CA Assembly Buffer", "CA Clone Surface",
            "CA Cloning Terminator Surface", "CA Backdrops", "CA Estimate Surface", "CA PSE Surface",
            "CA Virtual Surface", "CA Virtual IOSurface", "CA Image Slot", "CA Layer", "CA Test Framebuffer",
        };
        int kind = 4;
        if (strcmp(n, "CA Framebuffer") == 0 || strcmp(n, "CA Transient Framebuffer") == 0) kind = 1;
        for (size_t i = 0; kind == 4 && i < sizeof(kIntermediates) / sizeof(kIntermediates[0]); ++i)
            if (strcmp(n, kIntermediates[i]) == 0) kind = 2;
        /* SkyLight names screen-capture targets with the SL.<decimal>:CaptureSurface format.
         * Their BGRA8 size rank can exceed that of the actual CA framebuffer. */
        if (kind == 4 && n[0] == 'S' && n[1] == 'L' && n[2] == '.') {
            const char *suffix = n + 3;
            while (*suffix >= '0' && *suffix <= '9') ++suffix;
            if (suffix != n + 3 && strcmp(suffix, ":CaptureSurface") == 0) kind = 2;
        }
        t->_rvSurfKind = kind;
        if (t->_rvSurfKind == 1) gRvSeenCaFramebuffer = 1;
        if (gIsWindowServer)
            PECTIN_PRESENT_LOG("surface sid=%u %lux%lu pf=%lu name=\"%s\" -> %s", (unsigned)IOSurfaceGetID(t->_iosurface),
                              (unsigned long)t->_width, (unsigned long)t->_height, (unsigned long)t->_pixelFormat,
                              t->_rvSurfName, t->_rvSurfKind == 1 ? "scanout" : t->_rvSurfKind == 2 ? "intermediate" : "unknown name, size rank kept");
    } else {
        t->_rvSurfKind = 3;
        ++t->_rvSurfTries;
    }
    if (v) CFRelease((void *)v);
    return t->_rvSurfKind;
}

/* The picture that WindowServer takes of a window or a screen for another process. */
static BOOL rv_tex_is_capture(PectinV3DTexture *t) {
    return gIsWindowServer && pectin_surface_kind(t) == 2 && t->_rvSurfName[0] == 'S';
}

static int pectin_present_rank_size(PectinV3DTexture *t);
static int pectin_present_rank(PectinV3DTexture *t) {
    int r = pectin_present_rank_size(t);
    if (!gIsWindowServer) return r;
    if (!t || !t->_iosurface || !t->_contents || t->_width < 640 || t->_height < 400) return r;
    const int kind = pectin_surface_kind(t);
    /* Always accept WindowServer's real "CA Framebuffer" swapchain surfaces — even at
     * macOS-synthesized scaled/HiDPI sizes like 1920x810 or 3072x1296. */
    if (kind == 1) {
        NSUInteger bpp = pectin_bpp(t->_pixelFormat);
        if (bpp == 4 || bpp == 8) return (r > 0) ? r : 2;
    }
    if (r <= 0) return r;
    /* A known offscreen surface is never the screen; once the swap chain has been identified
     * by name, unnamed screen-sized surfaces are not either */
    if (kind == 2 || (kind == 3 && gRvSeenCaFramebuffer)) {
        static int sNotFbLogs = 0;
        if (sNotFbLogs < 32) {
            ++sNotFbLogs;
            PECTIN_PRESENT_LOG("not presented: sid=%u %lux%lu pf=%lu name=\"%s\" (size rank %d) is not a CA framebuffer",
                              (unsigned)IOSurfaceGetID(t->_iosurface), (unsigned long)t->_width,
                              (unsigned long)t->_height, (unsigned long)t->_pixelFormat,
                              kind == 2 ? t->_rvSurfName : "", r);
        }
        return 0;
    }
    return r;
}

static int pectin_present_rank_size(PectinV3DTexture *t) {
    if (!t || !t->_iosurface || !t->_contents || !t->_width || !t->_height) return 0;
    NSUInteger bpp = pectin_bpp(t->_pixelFormat);
    if (bpp != 4 && bpp != 8) return 0;
    if (!gDisplay.mode.width || !gDisplay.mode.height) {
        /* Live FB not mapped (non-WindowServer process): keep the old size gate; commit
         * does not present without gDisplay.cpu[0] anyway. */
        return (t->_width >= 640 && t->_height >= 400) ? 1 : 0;
    }
    pectin_refresh_display_size(0);
    if (pectin_matches_logical_display(t)) {
        return (t->_pixelFormat == 80u || t->_pixelFormat == 81u) ? 4 : 3;
    }
    if (t->_width == gDisplay.mode.width && t->_height == gDisplay.mode.height) {
        /* WindowServer's display surfaces are BGRA8/RGBA16F; BGRA8 wins over other formats. */
        return (t->_pixelFormat == 80u || t->_pixelFormat == 81u) ? 3 : 2;
    }
    if (t->_width >= 640 && t->_height >= 400) {
        /* Immediate probe on first frame after a live resolution switch in System Settings. */
        pectin_refresh_display_size(1);
        if (pectin_matches_logical_display(t)) {
            return (t->_pixelFormat == 80u || t->_pixelFormat == 81u) ? 4 : 3;
        }
    }
    if (t->_width >= gDisplay.mode.width && t->_height >= gDisplay.mode.height &&
        (uint64_t)t->_width * gDisplay.mode.height == (uint64_t)t->_height * gDisplay.mode.width) return 1;
    NSUInteger pf = t->_pixelFormat;
    if ((pf == 115u || pf == 80u || pf == 81u || pf == 554u || pf == 555u || pf == 70u || pf == 71u) &&
        pectin_is_std_display_mode(t->_width, t->_height))
        return 1;
    return 0;
}

static int gPresentRejectLogs = 0;
static void pectin_note_present_reject(PectinV3DTexture *t, const char *where) {
    if (!gIsWindowServer || !t || !t->_iosurface || t->_width < 640 || t->_height < 400) return;
    if (gPresentRejectLogs >= 48) return;
    ++gPresentRejectLogs;
    PECTIN_PRESENT_LOG("reject %s target %lux%lu pf=%lu sid=%u (fb %ux%u) - not presented",
                      where, (unsigned long)t->_width, (unsigned long)t->_height,
                      (unsigned long)t->_pixelFormat, (unsigned)IOSurfaceGetID(t->_iosurface),
                      gDisplay.mode.width, gDisplay.mode.height);
}

static inline uint32_t pectin_tex_ensure_gpu_va(PectinV3DTexture *tex) {
    if (!tex) return 0u;
    if (tex->_gpuVa) return tex->_gpuVa;
    if (tex->_viewOf) {
        tex->_gpuVa = pectin_tex_ensure_gpu_va(tex->_viewOf);
        tex->_boHandle = tex->_viewOf->_boHandle;
        return tex->_gpuVa;
    }
    if (tex->_iosurface && gDev.conn) {
        uint32_t sid = IOSurfaceGetID(tex->_iosurface);
        uint32_t h = 0, va = 0;
        if (sid && pectin_import(gDev.conn, sid, &h, &va)) {
            tex->_boHandle = h;
            tex->_gpuVa = va;
            return va;
        }
    }
    return 0u;
}

/* Raster storage of mip level 'level' of a texture (level 0: _contents/_pitch). NO for a
 * level the texture does not have. */
static BOOL pectin_tex_level(PectinV3DTexture *t, NSUInteger level, uint8_t **p, NSUInteger *pitch,
                            NSUInteger *w, NSUInteger *h) {
    if (!t || !t->_contents) return NO;
    if (level == 0) { *p = (uint8_t *)t->_contents; *pitch = t->_pitch; *w = t->_width; *h = t->_height; return YES; }
    if (level >= t->_rvLevels || level >= RV_MAX_LEVELS) return NO;
    *p = (uint8_t *)t->_contents + t->_rvLvlOff[level];
    *pitch = t->_rvLvlPitch[level];
    *w = t->_width >> level ? t->_width >> level : 1;
    *h = t->_height >> level ? t->_height >> level : 1;
    return YES;
}
/* Keep texture type values in sync with MFCS_TEX_*. */
enum { RV_TEX_2D = 0, RV_TEX_1D = 1, RV_TEX_1D_ARRAY = 2, RV_TEX_2D_ARRAY = 3, RV_TEX_3D = 4, RV_TEX_CUBE = 5,
       RV_TEX_2D_MS = 6 /* 4x */, RV_TEX_CUBE_ARRAY = 7 /* 6 images per cube */ };
static const char *rv_kind_name(uint8_t k) {
    static const char *n[8] = { "2D", "1D", "1D array", "2D array", "3D", "cube", "2D multisample", "cube array" };
    return k < 8 ? n[k] : "unknown";
}
static NSUInteger rv_kind_mtl(uint8_t k) {
    static const NSUInteger m[8] = { 2u, 0u, 1u, 3u, 7u, 5u, 4u, 6u };   /* MTLTextureType */
    return k < 8 ? m[k] : 2u;
}
/* A Stencil8 texture the driver allocated holds UIF S8 images (mfrp_s8_pitch), not rows. So does the
 * stencil of a Depth32Float_Stencil8 texture (rv_tex_zs_part). */
static BOOL rv_tex_s8_uif(PectinV3DTexture *t) {
    PectinV3DTexture *root = rv_tex_root(t);
    return root && (root->_pixelFormat == 253 || (root->_pixelFormat == 260 && t->_pixelFormat == 253)) &&
           !root->_parentBuf && !root->_iosurface;
}
/* Depth32Float_Stencil8, or its X32_Stencil8 view: each image is depth in rows, then UIF S8 (mfrp_zs_pitch) */
static BOOL rv_tex_zs(PectinV3DTexture *t) {
    PectinV3DTexture *root = rv_tex_root(t);
    return root && root->_pixelFormat == 260 && (t->_pixelFormat == 260 || t->_pixelFormat == 261) &&
           !root->_parentBuf && !root->_iosurface;
}
/* The depth or the stencil of one image of such a texture, as a Depth32Float or Stencil8 texture for copies */
static PectinV3DTexture *rv_tex_zs_part(PectinV3DTexture *t, BOOL stencil, NSUInteger level, NSUInteger slice) {
    PectinV3DTexture *root = rv_tex_root(t);
    uint8_t *p = NULL;
    NSUInteger pitch = 0, w = 0, h = 0;
    if (!pectin_tex_level(t, level, &p, &pitch, &w, &h)) return nil;
    const NSUInteger bytes = pitch * h * (t->_rvKind == RV_TEX_2D_MS ? 2 : 1);
    PectinV3DTexture *v = [[PectinV3DTexture alloc] init];
    v->_viewOf = [root retain];
    v->_device = root->_device; v->_conn = root->_conn;
    v->_boHandle = root->_boHandle; v->_gpuVa = root->_gpuVa;
    v->_width = w; v->_height = h; v->_pitch = pitch / 2; v->_bytesLen = bytes / 2;
    v->_contents = p + slice * bytes + (stencil ? bytes / 2 : 0);
    v->_rvViewBaseOff = (NSUInteger)((uint8_t *)v->_contents - (uint8_t *)root->_contents);
    v->_pixelFormat = stencil ? 253 : 252;
    v->_rvKind = t->_rvKind == RV_TEX_2D_MS ? RV_TEX_2D_MS : RV_TEX_2D;
    v->_rvLevels = v->_rvImgs = v->_rvDepth = 1;
    return v;
}
/* What a shader reads of a depth and stencil texture: the depth, or the stencil through a view as X32_Stencil8 (261) */
static void rv_bind_zs_plane(struct mfcs_texture *mt, PectinV3DTexture *t) {
    const BOOL combined = rv_tex_root(t)->_pixelFormat == 260;
    if (mt->pixel_format == 260 && combined) mfcs_bind_depth_plane(mt);
    else if (mt->pixel_format == 261 && combined) mfcs_bind_stencil_plane(mt, 1);
    else if (rv_tex_s8_uif(t)) mfcs_bind_stencil_plane(mt, 0);
    else if (mt->pixel_format == 253) mt->pixel_format = 13;   /* stencil in rows */
}
/* Copy samples of such a texture to (load) or from linear rows. 'y' counts through the level's
 * images, as in rv_tex_mem. */
static void rv_tex_s8_move(PectinV3DTexture *t, NSUInteger level, NSUInteger x, NSUInteger y, NSUInteger w, NSUInteger h,
                           void *rows, NSUInteger pitch, BOOL load) {
    uint8_t *p = NULL;
    NSUInteger lp = 0, lw = 0, lh = 0;
    if (!pectin_tex_level(t, level, &p, &lp, &lw, &lh)) return;
    if (t->_rvKind == RV_TEX_2D_MS) { lw *= 2; lh *= 2; }
    mfrp_s8_move(p + y / lh * lh * lp, (uint32_t)lw, (uint32_t)lh, (uint32_t)x, (uint32_t)(y % lh), (uint32_t)w, (uint32_t)h,
                 rows, (uint32_t)pitch, load);
}
/* whether PVRTC, ETC, EAC and ASTC textures can be of this kind */
static BOOL rv_blocks_kind(NSUInteger pf, int kind) {
    return kind == RV_TEX_2D || kind == RV_TEX_CUBE || (!pectin_pvrtc(pf) && (kind == RV_TEX_2D_ARRAY || kind == RV_TEX_CUBE_ARRAY));
}
/* RV_TEX_* of a MTLTextureType; -1: multisample array, texture buffer or unknown */
static int rv_mtl_kind(NSUInteger tt) {
    switch (tt) {
        case 0: return RV_TEX_1D;
        case 1: return RV_TEX_1D_ARRAY;
        case 2: return RV_TEX_2D;
        case 3: return RV_TEX_2D_ARRAY;
        case 4: return RV_TEX_2D_MS;
        case 5: return RV_TEX_CUBE;
        case 6: return RV_TEX_CUBE_ARRAY;
        case 7: return RV_TEX_3D;
        default: return -1;
    }
}
/* images of mip level 'level': the array length, 6 per cube (of a cube array too: image 6 * index
 * + face, Metal's slice numbering), a 3D texture's depth at that level */
static NSUInteger rv_tex_imgs(PectinV3DTexture *t, NSUInteger level) {
    if (t->_rvKind == RV_TEX_3D) {
        const NSUInteger d = (t->_rvDepth ? t->_rvDepth : 1) >> level;
        return d ? d : 1;
    }
    return t->_rvImgs ? t->_rvImgs : 1;
}
/* image k of a copy region: the 3D texture's depth plane o.z + k, else the array slice / face */
static NSUInteger rv_img_of(PectinV3DTexture *t, NSUInteger slice, MTLOrigin o, NSUInteger k) {
    return t->_rvKind == RV_TEX_3D ? o.z + k : slice;
}
/* a copy region in the first image only (the 2D fast paths address image 0) */
static BOOL rv_img0(PectinV3DTexture *t, NSUInteger slice, MTLOrigin o, MTLSize sz) {
    return slice == 0 && o.z == 0 && sz.depth <= 1 && (void *)t != NULL;
}
static NSUInteger rv_lvl_h(PectinV3DTexture *t, NSUInteger level) {
    return t->_height >> level ? t->_height >> level : 1;
}
static PectinV3DTexture *rv_tex_texels(PectinV3DCommandBuffer *cb, PectinV3DTexture *t, char *why, size_t whyLen);
/* whether a shader reads the texels of 't' and not its blocks. 'unsampled': not in a way the texture unit takes */
static BOOL rv_needs_texels(PectinV3DTexture *t, uint32_t unsampled) {
    return unsampled || pectin_pvrtc(t->_pixelFormat);
}
/* An image has new blocks: its texels are out of date. */
static void rv_tex_blocks_wrote(PectinV3DTexture *t, NSUInteger level, NSUInteger img) {
    PectinV3DTexture *root = rv_tex_root(t);
    if (root->_rvStale) root->_rvStale[(t->_rvBaseLevel + level) * rv_tex_imgs(root, 0) + t->_rvBaseSlice + img] = 1;
}
static void rv_tex_io_refused(PectinV3DTexture *t, const char *what, MTLRegion r, NSUInteger level, NSUInteger slice) {
    static int sLogs = 0;
    if (sLogs >= 16) return;
    ++sLogs;
    char b[300];
    snprintf(b, sizeof(b), "%s of a %lux%lu %s texture (%lu images): region (%lu,%lu,%lu)+%lux%lux%lu, level %lu, "
             "slice %lu has invalid bounds or strides: nothing copied", what, (unsigned long)t->_width, (unsigned long)t->_height,
             rv_kind_name(t->_rvKind), (unsigned long)rv_tex_imgs(t, 0), (unsigned long)r.origin.x,
             (unsigned long)r.origin.y, (unsigned long)r.origin.z, (unsigned long)r.size.width,
             (unsigned long)r.size.height, (unsigned long)r.size.depth, (unsigned long)level, (unsigned long)slice);
    pectin_public_log(b);
}
/* Metal has no CPU access to multisample textures (replaceRegion / getBytes): nothing copied */
static void rv_tex_ms_cpu_refused(PectinV3DTexture *t, const char *what) {
    static int sLogs = 0;
    if (sLogs >= 8) return;
    ++sLogs;
    char b[200];
    snprintf(b, sizeof(b), "%s of a %lux%lu 4x texture: multisample textures have no CPU access in Metal: nothing copied",
             what, (unsigned long)t->_width, (unsigned long)t->_height);
    pectin_public_log(b);
}
static inline uint32_t pectin_tex_ensure_uif_va(PectinV3DTexture *tex) {
    if (!tex || !gDev.conn || (tex->_pixelFormat != 80u && tex->_pixelFormat != 81u)) return 0u;
    if (tex->_viewOf) return 0u; /* a view's own sampling copy would miss writes through the root */
    if (tex->_width < 64 || tex->_height < 64 || (tex->_width & 15u) != 0 || (tex->_height & 7u) != 0) return 0u;
    uint32_t linVa = pectin_tex_ensure_gpu_va(tex);
    if (!linVa) return 0u;
    if (!tex->_uifGpuVa) {
        static int sNoMips = -1;
        if (__atomic_load_n(&sNoMips, __ATOMIC_RELAXED) < 0)
            __atomic_store_n(&sNoMips, getenv("PECTIN_NO_MIPS") != NULL, __ATOMIC_RELAXED);
        uint32_t w = (uint32_t)tex->_width, h = (uint32_t)tex->_height;
        const uint32_t maxLevel = __atomic_load_n(&sNoMips, __ATOMIC_RELAXED) ? 0 : pectin_mip_count(w, h);
        const PectinSurface surface = pectin_surface(pectin_texture(w, h, maxLevel));
        uint64_t ubytes = surface.bytes;
        uint64_t out3[3] = {0, 0, 0}; uint32_t oc = 3;
        if (IOConnectCallScalarMethod(gDev.conn, 2 /* CREATE_BO */, &ubytes, 1, out3, &oc) != KERN_SUCCESS)
            return 0u;
        tex->_uifBoHandle = (uint32_t)out3[0];
        tex->_uifGpuVa = (uint32_t)out3[1];
        tex->_uifLevel0Off = surface.base;
        tex->_uifMaxLevel = maxLevel;
        tex->_uifDirty = 1;
    }
    if (tex->_uifDirty) {
        if (tex->_boHandle) {
            uint64_t sh = tex->_boHandle;
            IOConnectCallScalarMethod(gDev.conn, 7 /* CACHE_SYNC */, &sh, 1, NULL, NULL);
        }
        const PectinTexture image = pectin_texture((uint32_t)tex->_width, (uint32_t)tex->_height, tex->_uifMaxLevel);
        if (pectin_upload_texture(gDev.conn, image, linVa, tex->_uifGpuVa + tex->_uifLevel0Off,
                                  (uint32_t)(tex->_pitch >> 2))) {
            tex->_uifDirty = 0;
        } else {
            return 0u;
        }
    }
    return tex->_uifGpuVa + tex->_uifLevel0Off;
}

@interface PectinV3DArchitecture : NSObject
- (NSString *)name;
@end

@implementation PectinV3DArchitecture
PECTIN_RESOLVE_FALLBACK
/* Metal uses architecture names to select binary archive slices. V3D has its own archive format. */
- (NSString *)name {
    return [NSString stringWithUTF8String:"broadcom_v3d71"];
}
@end

@interface PectinV3DDevice : _MTLDevice {
    __weak id _wrapper;
}
- (instancetype)initWithAcceleratorPort:(mach_port_t)port;
- (instancetype)initWithAcceleratorPort:(mach_port_t)port options:(uint64_t)opts;
- (void)_setAcceleratorService:(id)svc;
- (id)_acceleratorService;
- (mach_port_t)acceleratorPort;
- (void)_purgeDevice;
- (NSString *)name;
- (uint64_t)registryID;
- (BOOL)hasUnifiedMemory;
- (BOOL)isLowPower;
- (BOOL)isHeadless;
- (BOOL)isRemovable;
- (uint64_t)recommendedMaxWorkingSetSize;
- (NSUInteger)maxBufferLength;
- (NSUInteger)maxThreadgroupMemoryLength;
- (NSUInteger)maxArgumentBufferSamplerCount;
- (NSUInteger)currentAllocatedSize;
- (MTLSize)maxThreadsPerThreadgroup;
- (BOOL)supportsFamily:(NSInteger)family;
- (BOOL)supportsFeatureSet:(NSUInteger)fs;
- (BOOL)supportsTextureSampleCount:(NSUInteger)count;
- (BOOL)supportsVertexAmplificationCount:(NSUInteger)count;
- (id)newCommandQueue;
- (id)newCommandQueueWithMaxCommandBufferCount:(NSUInteger)maxCount;
- (id)newBufferWithLength:(NSUInteger)length options:(NSUInteger)options;
- (id)newBufferWithBytes:(const void *)ptr length:(NSUInteger)length options:(NSUInteger)options;
- (id)newBufferWithBytesNoCopy:(void *)ptr length:(NSUInteger)length options:(NSUInteger)options deallocator:(id)dealloc;
- (id)newTextureWithDescriptor:(id)desc;
- (id)newTextureWithDescriptor:(id)desc iosurface:(void *)iosurface plane:(NSUInteger)plane;
- (id)rvNewTexture:(id)desc heap:(PectinV3DHeap *)heap;
- (id)newDefaultLibrary;
- (id)newLibraryWithSource:(NSString *)src options:(id)opts error:(NSError **)err;
- (id)newLibraryWithData:(id)data error:(NSError **)err;
- (id)newComputePipelineStateWithFunction:(id)fn error:(NSError **)err;
- (id)newRenderPipelineStateWithDescriptor:(id)desc error:(NSError **)err;
- (id)newDepthStencilStateWithDescriptor:(id)desc;
- (id)newSamplerStateWithDescriptor:(id)desc;
@end

static BOOL v3d_hw_rcl_clear_bgra(mach_port_t conn, PectinV3DTexture *tex, uint32_t bgra, double *outSec) {
    return tex && pectin_clear(&gDev.clear, conn, (PectinRenderTarget){
        .address = tex->_gpuVa, .handle = tex->_boHandle, .width = tex->_width,
        .height = tex->_height, .pitch = tex->_pitch, .clear = bgra,
    }, outSec);
}

/* =========================================================================
 * Metal 3 Texture ResourceID Table + Multi-Format Pixel Helpers
 * ========================================================================= */
static PectinTextureTable textures;
static pectin_unfair_lock gTexLock = PECTIN_UNFAIR_LOCK_INIT;

static inline void pectin_tex_lock(void) {
    os_unfair_lock_lock(&gTexLock);
}
static inline void pectin_tex_unlock(void) {
    os_unfair_lock_unlock(&gTexLock);
}

static inline BOOL pectin_is_cls(id obj, const char *clsName) {
    if (!obj) return NO;
    const char *cn = object_getClassName(obj);
    return cn && strcmp(cn, clsName) == 0;
}

/* Typed messages to Metal descriptor objects (duck-typed: the selector may be missing) */
extern void objc_msgSend(void);
#ifdef __x86_64__
extern void objc_msgSend_stret(void);
#endif
static NSUInteger rv_msg_u(id o, SEL sel, NSUInteger dflt) {
    if (!o || ![o respondsToSelector:sel]) return dflt;
    return ((NSUInteger (*)(id, SEL))objc_msgSend)(o, sel);
}
static id rv_msg_o(id o, SEL sel) {
    if (!o || ![o respondsToSelector:sel]) return nil;
    return ((id (*)(id, SEL))objc_msgSend)(o, sel);
}
static double rv_msg_d(id o, SEL sel, double dflt) {
    if (!o || ![o respondsToSelector:sel]) return dflt;
    return ((double (*)(id, SEL))objc_msgSend)(o, sel);
}
static float rv_msg_fl(id o, SEL sel, float dflt) {
    if (!o || ![o respondsToSelector:sel]) return dflt;
    return ((float (*)(id, SEL))objc_msgSend)(o, sel);
}
#define RV_FLT_MAX 3.40282347e38f   /* lodMaxClamp's default */
#define RV_NSU_MAX ((NSUInteger)~(NSUInteger)0)   /* MTLBufferLayoutStrideDynamic, MTLAttributeStrideStatic */
static MTLClearColor rv_msg_cc(id o, SEL sel) {
    MTLClearColor z = { 0, 0, 0, 0 };
    if (!o || ![o respondsToSelector:sel]) return z;
#ifdef __x86_64__
    return ((MTLClearColor (*)(id, SEL))objc_msgSend_stret)(o, sel);
#else
    return ((MTLClearColor (*)(id, SEL))objc_msgSend)(o, sel);
#endif
}

/* host time in seconds on the mach_absolute_time clock (what CACurrentMediaTime and
 * MTLCommandBuffer GPUStartTime/GPUEndTime use) */
struct PectinTimebase { uint32_t numer, denom; };
extern int mach_timebase_info(struct PectinTimebase *info);
static double rv_host_seconds(void) {
    static double scale = 0.0;
    if (scale == 0.0) {
        struct PectinTimebase tb = { 0, 0 };
        mach_timebase_info(&tb);
        scale = (tb.numer && tb.denom) ? (double)tb.numer / (double)tb.denom * 1e-9 : 1e-9;
    }
    return (double)mach_absolute_time() * scale;
}
static inline void pectin_assign_retained(id *slot, id obj, const char *clsName) {
    id valid = (obj && (!clsName || pectin_is_cls(obj, clsName))) ? [obj retain] : nil;
    id old = *slot;
    *slot = valid;
    if (old) [old release];
}

static uint64_t texture_resource_id(PectinV3DTexture *texture) {
    if (!texture) return 0;
    pectin_tex_lock();
    if (!texture->_resId) {
        texture->_resId = pectin_publish_texture(&textures, texture);
        texture->_resSlot = pectin_texture_slot(texture->_resId);
    }
    const uint64_t result = texture->_resId;
    pectin_tex_unlock();
    return result;
}

static void retire_texture(PectinV3DTexture *texture) {
    if (!texture) return;
    pectin_tex_lock();
    pectin_retire_texture(&textures, texture->_resId, texture);
    texture->_resId = texture->_resSlot = 0;
    pectin_tex_unlock();
}

static PectinV3DTexture *retain_texture(uint64_t token) {
    // Most words in an argument buffer are not texture handles.
    if ((token >> 32) != (pectin_texture_tag >> 32) || !pectin_texture_slot(token)) return nil;
    pectin_tex_lock();
    PectinV3DTexture *texture = pectin_find_texture(&textures, token);
    PectinV3DTexture *result = texture && texture->_contents ? [texture retain] : nil;
    pectin_tex_unlock();
    return result;
}

static PectinBitmap texture_bitmap(PectinV3DTexture *tex) {
    return (PectinBitmap){tex->_contents, tex->_pitch, tex->_bytesLen,
                          tex->_width, tex->_height, tex->_pixelFormat};
}

static PectinCoverage texture_coverage(PectinV3DTexture *tex) {
    return (PectinCoverage){tex->_alphaContents, tex->_alphaPitch, tex->_alphaLen};
}

static NSUInteger pectin_sample_nz(PectinV3DTexture *tex) {
    return tex ? pectin_sample_content(texture_bitmap(tex), texture_coverage(tex)) : 0;
}

static void composite_texture(PectinBitmap target, PectinV3DTexture *texture,
                              PectinLayer layer, PectinClip bounds, bool blend) {
    pectin_blit(target, texture_bitmap(texture), texture_coverage(texture), layer, bounds, blend);
}

static void dump_texture_rgb(const char *path, PectinV3DTexture *texture, uint32_t width, uint32_t height) {
    if (!path || !texture || !width || !height) return;
    PectinBitmap source = texture_bitmap(texture);
    if (!pectin_bitmap_bounds(&source)) return;
    const PectinCoverage alpha = texture_coverage(texture);
    if (width > 1920) width = 1920;
    if (height > 1080) height = 1080;
    const int fd = open(path, 0x0601, 0644);
    if (fd < 0) return;
    char header[48];
    int bytes = snprintf(header, sizeof header, "P6\n%u %u\n255\n", width, height);
    if (bytes > 0) (void)write(fd, header, (size_t)bytes);
    uint8_t rgb[1920 * 3];
    for (unsigned y = 0; y < height; ++y) {
        pectin_rgb_row(rgb, source, alpha, width, height, y);
        (void)write(fd, rgb, 3 * width);
    }
    close(fd);
}

static void fill_texture(PectinV3DTexture *dst, NSUInteger x, NSUInteger y, NSUInteger w, NSUInteger h,
                         uint32_t bgra, BOOL blend) {
    if (!dst || dst->_ioLockOpts == 1) return;
    pectin_fill(texture_bitmap(dst), (PectinLayer){x, y, w, h}, bgra, blend);
}

/* =========================================================================
 * Exact CPU execution of WindowServer composition draws (QuartzCore CA::OGL + SkyLight)
 *
 * WindowServer composites every frame with ordinary Metal draws: QuartzCore's
 * fixed_vert_* vertex shaders (float4 position in pixels, float2 texcoord0/1, half4
 * premultiplied colour; float4x4 MVP at vertex buffer 2, optional texture matrix at
 * buffer 3; image at fragment texture 3, mask at texture 4) and SkyLight's Simple*
 * shaders (float2 pos/tex, MVP at vertex buffer 1, image at fragment texture 0).
 * Instead of guessing a destination rectangle per draw, each draw is executed: the
 * vertices are fetched through the pipeline's MTLVertexDescriptor, transformed by the
 * bound MVP and the viewport, and every triangle is rasterised (top-left fill rule,
 * scissor) with the bound texture sampled at the interpolated texcoords, modulated by
 * the vertex colour and blended with the pipeline's real blend state, in draw order.
 * ========================================================================= */

enum {
    RV_VS_UNKNOWN = 0,   /* not understood: legacy heuristic path */
    RV_VS_QC_SPC = 1,    /* QuartzCore fixed_vert_*_spc: stage_in via MTLVertexDescriptor */
    RV_VS_QC_GEN = 2,    /* QuartzCore fixed_vert_*_gen: vertex pulling from buffer 1, config at buffer 0 */
    RV_VS_SL_TEX = 3,    /* SkyLight SimpleVertex & co: attr0 = float2 pos, attr1 = float2 tex */
    RV_VS_SL_COLOR = 4,  /* SkyLight SimpleColorVertex: attr0 = float4 colour, attr1 = float2 pos */
    RV_VS_VD_GENERIC = 5,/* unknown vertex shader but a vertex descriptor: attr0 = position */
    RV_VS_SKIP = 6       /* known shader that draws nothing we can reproduce (stencil/path helpers) */
};
enum {
    RV_FS_SKIP = 0,        /* effect we cannot reproduce (glass, blur, rim, backdrop): draw nothing */
    RV_FS_COLOR = 1,       /* vertex colour */
    RV_FS_TEX = 2,         /* texture0 * vertex colour */
    RV_FS_TEX_ALPHA = 3,   /* texture0.a * vertex colour (A8 glyphs, "_Ialp") */
    RV_FS_TEX_MASK = 4,    /* texture0 * texture1.a * vertex colour ("Tmua") */
    RV_FS_SHADOW_ALPHA = 5,/* (0,0,0,texture0.a) (SkyLight AlphaTextureFragment) */
    RV_FS_GENERIC = 6,     /* QuartzCore generic uber shader: texture0 if a real one is bound, else colour */
    RV_FS_QC = 7,          /* QuartzCore texture stage: op(input0[, input1]) * colour, evaluated per pixel */
    RV_FS_GLASS = 8,       /* Liquid Glass fallback: rounded-rect SDF (shape coords in tc0) filled with a tint */
    RV_FS_VBLUR = 9,       /* variable_blur_frag: material blur with a per-pixel radius (see rv_vblur_*) */
    RV_FS_BLUR = 10,       /* downsample_N_frag_lph / single_pass_blur_3_lph multi-tap blur */
    RV_FS_GLASS_TEX = 11,  /* Liquid Glass with SDF texture (t1) + blurred backdrop (t0), e.g. glass_background_cr_lph */
};
/* QuartzCore texture-stage ops ("T<op>") and inputs ("_I<in>") */
/* RV_OP_PNC "pnc" (14): colour * in0.a * (1 - in1.a)          (window shadow outside the window shape)
 * RV_OP_BDS "bds" (15): mix(in1, dest, in0.a)                   (keep the destination inside the shape)
 * RV_OP_BVC "bvc" (52): vibrant_color_matrix(in0, in1)          (matrix recolours in1, weighted by in0.a)
 * RV_OP_LRP "lrp" (7):  mix(in1, in0, colour.a)
 * RV_OP_ADD "add" (10): in1 + in0 */
enum { RV_OP_IMG = 1, RV_OP_MUA = 2, RV_OP_M1A = 3, RV_OP_VCM = 4 /* vibrant colour matrix of the destination */,
       RV_OP_PNC = 5, RV_OP_BDS = 6, RV_OP_BVC = 7, RV_OP_LRP = 8, RV_OP_ADD = 9 };
/* ops whose second input is a real stage (not only a mask alpha) */
#define RV_OP_TWO_IN(op) ((op) == RV_OP_MUA || (op) == RV_OP_M1A || (op) == RV_OP_PNC || (op) == RV_OP_BDS || \
                          (op) == RV_OP_BVC || (op) == RV_OP_LRP || (op) == RV_OP_ADD)
/* UberShader texture functions beyond img/cim/mua/m1a (generic codes: 57, 20, 104) */
enum { RV_TF_NONE = 0, RV_TF_LUMC = 1 /* luminance_curve ("crv", 57) */, RV_TF_CM3 = 2 /* color_matrix_3x3_bias ("c3s", 20) */,
       RV_TF_SDRN = 3 /* sdr_normalize ("sdr", generic 104) */,
       RV_TF_MIX = 4 /* "mpc" (56): mix(in0, in1 or dest, k) per component, k = Uniform union half4 */,
       RV_TF_DKF = 5 /* "dkf" (generic 68): sdf_diffuse_kf_highlight - glass rim highlight from an SDF */,
       RV_TF_GAIN = 6 /* "sdr" (generic 103): rgb *= union.x, alpha unchanged */,
       RV_TF_RIM = 7 /* "rim" (generic 91): sdf_rim - anti-aliased band 0..w of a distance field, times colour */,
       RV_TF_CMA = 8 /* "cma" (generic 13): vertex colour premultiplied by its alpha (no image) */,
       RV_TF_SPL = 9 /* "spl" (generic 11): vertex colour * in0.a */,
       RV_TF_S1A = 10 /* (generic 12): vertex colour * (1 - in0.a) */,
       RV_TF_CM3NB = 11 /* "c33" (generic 18): color_matrix_3x3 without bias or vertex alpha */,
       RV_TF_CM4 = 13, /* premultiplied RGBA with bias */
       RV_TF_DFF = 12 /* "dff" (generic 60): ShaderUtils::sdf_fill - antialiased SDF solid fill */ };
#include "fragment_blend.h"
#include "fragment_inputs.h"
#include "image_inputs.h"
/* QuartzCore blur/downsample fragment shaders (DownsampleBlurUniforms {float2 off[8]; half4 w[2]} /
 * NarrowBlurUniforms {float2 off[8]; half4 w[2]; half divide_alpha}), tap layouts read from their AIR:
 *   DS4    sum_k w[k] S(uv + off[k]), k < 4
 *   NARROW3  w[0] sum_k S(uv + off[k]), k < 4; optional divide by alpha
 *   DS6    sum_k w[k] (S(uv + off[k]) + S(uv - off[k])), k < 3
 *   DS8    1/16 sum_k S(uv + (+-off[k].x, +-off[k].y)), k < 4 (16 taps, no weights)
 *   DSB2   w[0] S(uv) + sum_k w[k+1] (S(uv + off[k]) + S(uv - off[k])), k < 3
 *   DSB4   w[0] S(uv) + sum_k w[k+1] (S(uv + off[k]) + S(uv - off[k])), k < 6 */
enum { RV_BLUR_DS4 = 0, RV_BLUR_NARROW3, RV_BLUR_DS6, RV_BLUR_DS8, RV_BLUR_DSB2, RV_BLUR_DSB4 };

typedef struct {
    float x, y;            /* window coordinates (pixels, y down) */
    float u0, v0, u1, v1;  /* texcoords after the texture matrix */
    float r, g, b, a;      /* premultiplied colour */
} RvVert;

typedef struct {
    const uint8_t *base;
    size_t pitch, len;
    int w, h;
    NSUInteger pf;
    const uint8_t *alpha;  /* plane 1 of 2-plane RGB10A8 surfaces */
    size_t alphaPitch, alphaLen;
    int normalized;        /* texcoords are 0..1 (else texels) */
    int linear;            /* bilinear filtering */
    int level;             /* mip level that base, pitch, w and h describe */
    float nextLevel;       /* how much of the level after it to take */
    int alphaOnly;         /* use only .a, broadcast */
} RvTex;

typedef struct {
    uint8_t *dst;
    size_t dstPitch, dstLen;
    int dstW, dstH;
    NSUInteger dstPf;
    uint8_t *dstAlpha;
    size_t dstAlphaPitch, dstAlphaLen;
    int clipX0, clipY0, clipX1, clipY1;
    int fs;
    int qcOp, qcIn0, qcIn1;
    RvTex t0, t1;
    int hasT0, hasT1;
    int blendOn;
    uint8_t sRGB, dRGB, sA, dA, opRGB, opA, wmask;
    uint8_t plusD;
    float vcm[20], vcmP0, vcmP1; int vcmValid;
    int texFn, blendFn, needDst;
    float tfArg[12];       /* RV_TF_* parameters (Uniform union @208, halfs) */
    float bvcm[20], bvcmP0, bvcmP1; int bvcmValid; /* RV_BF_VCM matrix (Uniform blend_arg @96, halfs) */
    float hk[28];          /* Uniform union @208 as half4[7] (RV_TF_DKF parameters) */
    int tfArgOk;           /* tfArg came from the uniform (else a per-function identity) */
    float sdfK;            /* Uniform blend_arg[0].x (RV_BF_SDFU smoothing width) */
    int sdfPath;           /* 1 = float SDF path: stage 0 yields (distance, nx, ny, 1) in float */
    int floatOut;          /* SDF path writes raw half4 values into an RGBA16Float target ("Xhfcu") */
    int hdr;               /* unbounded pipeline while a display shows HDR: images are not clamped either */
    int unbounded;         /* pipeline output stage has unbounded_range ("X...u"): in-shader blends keep RGB unclamped */
    float vb[14];          /* VariableBlurUniforms (fragment buffer 1): max_blur, noise, divide, offset, dx, dy,
                            * fade_mul, fade_add, fill_radius, fill_darken/lighten/normal_opacity, high_quality */
    float vbEdr;           /* edr_scale (fragment buffer 6, half) */
    float *sat;            /* summed-area table of t0 (RGBA float, (w+1) x (h+1)) for RV_FS_VBLUR */
    int satW, satH;
    float glassHx, glassHy, glassR; int glassOk; /* RV_FS_GLASS shape: half extents + corner radius */ /* Uniform filter union: 5 x float4 colour matrix @272, two params @352 */         /* in-shader "Bpld" (plus-darker) blend replaces the fixed-function blend */
    uint32_t cprog[2];     /* videocolor: QuartzCore colour program of stage image 0, 1: 5 bits per opcode, first in bits 0-4 */
    const float *cparams[2]; /* ... its numbers (fragment buffer 4, 7 float4 per opcode), used during the draw */
    int cclamp;            /* ... fc_clamp_color: saturate after it */
    float stArg[2][12];    /* per-stage image parameters: Uniform.image_arg[3*stage .. 3*stage+2] */
    float blurOff[16];     /* RV_FS_BLUR: float2 off[8] (DownsampleBlurUniforms / NarrowBlurUniforms @0) */
    float blurW[8];        /* RV_FS_BLUR: half4 w[2] (@64) */
    float blurEdr;         /* RV_FS_BLUR: edr_scale (fragment buffer 6, half) */
    int blurTaps;          /* RV_FS_BLUR: number of taps (4, 6, 8) */
    int blurDivA;          /* RV_FS_BLUR: single_pass_blur_3 divide_alpha (@80) */
    int blurUniformW;      /* RV_FS_BLUR: 1 = all taps share blurW[0] (single_pass_blur_3) */
    int blurSym;           /* RV_FS_BLUR: 0 = taps as listed, 1 = each tap also at -offset, 2 = all four (+-du, +-dv) */
    float glassCm[12];     /* RV_FS_GLASS_TEX: GlassBackgroundUniforms face_cm0..2 @80..103 (3 x float4) */
    float glassOp;         /* RV_FS_GLASS_TEX: GlassBackgroundUniforms face_opacity @182 (0..1) */
    float glassMlc;        /* RV_FS_GLASS_TEX: GlassBackgroundUniformsExt face_color_matrix_max_luma_complement @16 */
    int glassCmOk;         /* RV_FS_GLASS_TEX: 1 if glassCm/glassOp decoded validly */
    uint64_t pixels;
} RvRaster;

static inline int rv_source_over(const RvRaster *r) {
    return fragment_source_over(r->sRGB, r->dRGB, r->opRGB, r->sA, r->dA, r->opA);
}

static inline float rv_floorf(float v) { return __builtin_floorf(v); }
static inline float rv_ceilf(float v) { return __builtin_ceilf(v); }
static inline int rv_isfinite(float v) { return (v == v) && v < 3.0e38f && v > -3.0e38f; }

static inline float rv_half_to_float(uint16_t h) {
    uint32_t sign = ((uint32_t)h & 0x8000u) << 16;
    uint32_t exp = (h >> 10) & 0x1fu;
    uint32_t mant = h & 0x3ffu;
    union { uint32_t u; float f; } r;
    if (exp == 0u) {
        float v = (float)mant * (1.0f / 16777216.0f);
        return sign ? -v : v;
    }
    if (exp == 31u) { r.u = sign | 0x7f800000u | (mant << 13); return r.f; }
    r.u = sign | ((exp + 112u) << 23) | (mant << 13);
    return r.f;
}

/* Fetch one vertex attribute as float4 (missing components default to 0,0,0,1). */
static int rv_fetch_attr(const uint8_t *p, const uint8_t *end, NSUInteger fmt, float out[4]) {
    out[0] = 0.0f; out[1] = 0.0f; out[2] = 0.0f; out[3] = 1.0f;
    if (!p) return 0;
    switch (fmt) {
        case 28: case 29: case 30: case 31: { /* Float, Float2, Float3, Float4 */
            int n = (int)(fmt - 27);
            if (p + 4 * n > end) return 0;
            for (int i = 0; i < n; ++i) { float f; memcpy(&f, p + 4 * i, 4); out[i] = f; }
            return 1;
        }
        case 25: case 26: case 27: case 53: { /* Half2, Half3, Half4, Half */
            int n = (fmt == 53) ? 1 : (int)(fmt - 23);
            if (p + 2 * n > end) return 0;
            for (int i = 0; i < n; ++i) { uint16_t h; memcpy(&h, p + 2 * i, 2); out[i] = rv_half_to_float(h); }
            return 1;
        }
        case 9: case 42: { /* UChar4Normalized, UChar4Normalized_BGRA */
            if (p + 4 > end) return 0;
            for (int i = 0; i < 4; ++i) out[i] = (float)p[i] * (1.0f / 255.0f);
            if (fmt == 42) { float t = out[0]; out[0] = out[2]; out[2] = t; }
            return 1;
        }
        case 3: { /* UChar4 */
            if (p + 4 > end) return 0;
            for (int i = 0; i < 4; ++i) out[i] = (float)p[i];
            return 1;
        }
        case 16: case 22: { /* Short2, Short2Normalized */
            if (p + 4 > end) return 0;
            int16_t s[2]; memcpy(s, p, 4);
            out[0] = (fmt == 22) ? (float)s[0] / 32767.0f : (float)s[0];
            out[1] = (fmt == 22) ? (float)s[1] / 32767.0f : (float)s[1];
            return 1;
        }
        case 13: case 19: { /* UShort2, UShort2Normalized */
            if (p + 4 > end) return 0;
            uint16_t s[2]; memcpy(s, p, 4);
            out[0] = (fmt == 19) ? (float)s[0] / 65535.0f : (float)s[0];
            out[1] = (fmt == 19) ? (float)s[1] / 65535.0f : (float)s[1];
            return 1;
        }
        default:
            return 0;
    }
}

/* Read one texel as BGRA8 (premultiplied as stored), clamp-to-edge. */
static inline uint32_t rv_texel(const RvTex *t, int x, int y) {
    if (x < 0) x = 0; else if (x >= t->w) x = t->w - 1;
    if (y < 0) y = 0; else if (y >= t->h) y = t->h - 1;
    size_t off = (size_t)y * t->pitch;
    NSUInteger bpp = pectin_bpp(t->pf);
    if (off + (size_t)(x + 1) * bpp > t->len) return 0u;
    const uint8_t *row = t->base + off;
    if (t->pf == 80u || t->pf == 81u) return ((const uint32_t *)row)[x];
    const uint8_t *aRow = NULL;
    if (t->alpha) {
        size_t aoff = (size_t)y * t->alphaPitch;
        if (aoff + (size_t)x + 1 <= t->alphaLen) aRow = t->alpha + aoff;
    }
    return pectin_read_alpha(row, aRow, (NSUInteger)x, t->pf);
}

static inline uint32_t rv_lerp_swar(uint32_t a, uint32_t b, uint32_t f) {
    /* f in 0..256; two 8-bit lanes per 32-bit word, no lane overflow (255*256 < 65536) */
    uint32_t nf = 256u - f;
    uint32_t rb = (((a & 0x00ff00ffu) * nf + (b & 0x00ff00ffu) * f) >> 8) & 0x00ff00ffu;
    uint32_t ag = ((((a >> 8) & 0x00ff00ffu) * nf + ((b >> 8) & 0x00ff00ffu) * f) >> 8) & 0x00ff00ffu;
    return rb | (ag << 8);
}
static inline uint32_t rv_bilerp_swar(uint32_t c00, uint32_t c10, uint32_t c01, uint32_t c11, uint32_t fx, uint32_t fy) {
    return rv_lerp_swar(rv_lerp_swar(c00, c10, fx), rv_lerp_swar(c01, c11, fx), fy);
}
static inline uint32_t rv_sample(const RvTex *t, float s, float tt) {
    if (t->normalized) { s *= (float)t->w; tt *= (float)t->h; }
    uint32_t c;
    if (!t->linear) {
        c = rv_texel(t, (int)rv_floorf(s), (int)rv_floorf(tt));
    } else {
        s -= 0.5f; tt -= 0.5f;
        float fx0 = rv_floorf(s), fy0 = rv_floorf(tt);
        int x0 = (int)fx0, y0 = (int)fy0;
        uint32_t fx = (uint32_t)((s - fx0) * 256.0f + 0.5f);
        uint32_t fy = (uint32_t)((tt - fy0) * 256.0f + 0.5f);
        if (fx > 256u) fx = 256u;
        if (fy > 256u) fy = 256u;
        if (fx == 0u && fy == 0u) {
            c = rv_texel(t, x0, y0);
        } else if ((t->pf == 80u || t->pf == 81u) && x0 >= 0 && y0 >= 0 && x0 + 1 < t->w && y0 + 1 < t->h &&
                   (size_t)(y0 + 1) * t->pitch + (size_t)(x0 + 2) * 4u <= t->len) {
            const uint32_t *r0 = (const uint32_t *)(t->base + (size_t)y0 * t->pitch) + x0;
            const uint32_t *r1 = (const uint32_t *)((const uint8_t *)r0 + t->pitch);
            c = rv_bilerp_swar(r0[0], r0[1], r1[0], r1[1], fx, fy);
        } else {
            c = pectin_bilerp(rv_texel(t, x0, y0), rv_texel(t, x0 + 1, y0),
                                  rv_texel(t, x0, y0 + 1), rv_texel(t, x0 + 1, y0 + 1), fx, fy);
        }
    }
    if (t->alphaOnly) { uint32_t a = c >> 24; c = (a << 24) | (a << 16) | (a << 8) | a; }
    return c;
}

static inline uint32_t rv_blend_factor(int f, uint32_t sc, uint32_t dc, uint32_t sa, uint32_t da) {
    switch (f) {
        case 0: return 0u;
        case 1: return 255u;
        case 2: return sc;
        case 3: return 255u - sc;
        case 4: return sa;
        case 5: return 255u - sa;
        case 6: return dc;
        case 7: return 255u - dc;
        case 8: return da;
        case 9: return 255u - da;
        case 10: { uint32_t m = 255u - da; return sa < m ? sa : m; }
        default: return 255u;
    }
}

static inline uint32_t rv_blend_op(int op, uint32_t s, uint32_t d) {
    int v;
    switch (op) {
        case 1: v = (int)s - (int)d; break;
        case 2: v = (int)d - (int)s; break;
        case 3: v = (int)(s < d ? s : d); break;
        case 4: v = (int)(s > d ? s : d); break;
        default: v = (int)(s + d); break;
    }
    if (v < 0) v = 0;
    if (v > 255 * 255) v = 255 * 255;
    return (uint32_t)v;
}

/* Blend premultiplied BGRA src over dst using the pipeline blend state. */
static inline uint32_t rv_blend(const RvRaster *R, uint32_t src, uint32_t dst) {
    if (!R->blendOn) return src;
    uint32_t sb = src & 0xffu, sg = (src >> 8) & 0xffu, sr = (src >> 16) & 0xffu, sa = src >> 24;
    if (rv_source_over(R)) {
        if (sa == 255u) return src;
        if (src == 0u) return dst;
        uint32_t ia = 255u - sa;
        uint32_t b = sb + (((dst & 0xffu) * ia + 127u) / 255u);
        uint32_t g = sg + ((((dst >> 8) & 0xffu) * ia + 127u) / 255u);
        uint32_t r = sr + ((((dst >> 16) & 0xffu) * ia + 127u) / 255u);
        uint32_t a = sa + (((dst >> 24) * ia + 127u) / 255u);
        if (b > 255u) b = 255u; if (g > 255u) g = 255u; if (r > 255u) r = 255u; if (a > 255u) a = 255u;
        return (a << 24) | (r << 16) | (g << 8) | b;
    }
    uint32_t db = dst & 0xffu, dg = (dst >> 8) & 0xffu, dr = (dst >> 16) & 0xffu, da = dst >> 24;
    uint32_t ob = rv_blend_op(R->opRGB, sb * rv_blend_factor(R->sRGB, sb, db, sa, da), db * rv_blend_factor(R->dRGB, sb, db, sa, da));
    uint32_t og = rv_blend_op(R->opRGB, sg * rv_blend_factor(R->sRGB, sg, dg, sa, da), dg * rv_blend_factor(R->dRGB, sg, dg, sa, da));
    uint32_t orr = rv_blend_op(R->opRGB, sr * rv_blend_factor(R->sRGB, sr, dr, sa, da), dr * rv_blend_factor(R->dRGB, sr, dr, sa, da));
    uint32_t oa = rv_blend_op(R->opA, sa * rv_blend_factor(R->sA, sa, da, sa, da), da * rv_blend_factor(R->dA, sa, da, sa, da));
    ob = (ob + 127u) / 255u; og = (og + 127u) / 255u; orr = (orr + 127u) / 255u; oa = (oa + 127u) / 255u;
    return (oa << 24) | (orr << 16) | (og << 8) | ob;
}

static inline float rv_satf(float x) { return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x); }
static inline uint32_t rv_pack_f4(float b, float g, float r, float a) {
    a = rv_satf(a); b = rv_satf(b); g = rv_satf(g); r = rv_satf(r);
    return (uint32_t)(b * 255.0f + 0.5f) | ((uint32_t)(g * 255.0f + 0.5f) << 8) |
           ((uint32_t)(r * 255.0f + 0.5f) << 16) | ((uint32_t)(a * 255.0f + 0.5f) << 24);
}
/* kCGBlendModePlusDarker, premultiplied: out = D*(1-Sa) + max(0, S - Sa + Sa*D) per colour channel. */
/* QuartzCore UberShader::vibrant_color_matrix: unpremultiply, 4x5 matrix (column float4 per input
 * channel + bias), saturate alpha, premultiply, scale by the colour's alpha, optional luma clamp. */
static uint32_t rv_vcm_m(const float *M, float P0, float P1, uint32_t s, uint32_t ma256) {
    float a = (float)(s >> 24) * (1.0f / 255.0f);
    float ia = 1.0f / (a > 1e-6f ? a : 1e-6f);
    float c[3] = { (float)((s >> 16) & 255u) * (1.0f / 255.0f) * ia,
                   (float)((s >> 8) & 255u) * (1.0f / 255.0f) * ia,
                   (float)(s & 255u) * (1.0f / 255.0f) * ia };
    float o[4];
    for (int k = 0; k < 4; ++k) o[k] = M[k] * c[0] + M[4 + k] * c[1] + M[8 + k] * c[2] + M[12 + k] * a + M[16 + k];
    float oa = o[3] < 0.0f ? 0.0f : (o[3] > 1.0f ? 1.0f : o[3]);
    float k2 = (float)ma256 * (1.0f / 256.0f);
    float fa = oa * k2;
    float rgb[3] = { o[0] * fa, o[1] * fa, o[2] * fa };
    if (P0 > 0.0f) {
        float d = fa > 1e-6f ? fa : 1e-6f;
        float u[3] = { rgb[0] / d, rgb[1] / d, rgb[2] / d };
        if (P1 > 0.0f) {
            float m = u[0] > u[1] ? u[0] : u[1]; if (u[2] > m) m = u[2];
            if (m > P0) { float sc = P0 / m; u[0] *= sc; u[1] *= sc; u[2] *= sc; }
        } else {
            for (int k = 0; k < 3; ++k) { if (u[k] < -0.75f) u[k] = -0.75f; if (u[k] > P0) u[k] = P0; }
        }
        for (int k = 0; k < 3; ++k) rgb[k] = u[k] * fa;
    }
    uint32_t q[4];
    float vv[4] = { rgb[2], rgb[1], rgb[0], fa };
    for (int k = 0; k < 4; ++k) {
        float x = vv[k]; if (x < 0.0f) x = 0.0f; if (x > fa && k < 3) x = fa; if (x > 1.0f) x = 1.0f;
        q[k] = (uint32_t)(x * 255.0f + 0.5f);
    }
    return q[0] | (q[1] << 8) | (q[2] << 16) | (q[3] << 24);
}
static inline uint32_t rv_vcm(const RvRaster *R, uint32_t s, uint32_t ma256) {
    return rv_vcm_m(R->vcm, R->vcmP0, R->vcmP1, s, ma256);
}

/* Texture functions applied to the stage input (premultiplied BGRA), from the UberShader IR:
 *   luminance_curve(c, k, t): l = sat(dot(unpremul(c).rgb, Rec.709)); y = sat(((l*k0 + k1)*l + k2)*l + k3);
 *                             rgb = mix(unpremul(c).rgb, y, t) * c.a   (t = vertex colour alpha)
 *   color_matrix_3x3_bias:    rgb = M0*c.r + M1*c.g + M2*c.b + M3*c.a, then * colour alpha
 *   sdr_normalize(c, p, q):   keeps colours within the SDR range p */
static uint32_t rv_texfn(const RvRaster *R, uint32_t s, uint32_t ma256, uint32_t other) {
    float a = (float)(s >> 24) * (1.0f / 255.0f);
    float c[3] = { (float)((s >> 16) & 255u) * (1.0f / 255.0f), (float)((s >> 8) & 255u) * (1.0f / 255.0f),
                   (float)(s & 255u) * (1.0f / 255.0f) };
    float t = (float)(ma256 > 256u ? 256u : ma256) * (1.0f / 256.0f);
    const float *k = R->tfArg;
    switch (R->texFn) {
        case RV_TF_LUMC: {
            float ia = 1.0f / (a > 1e-4f ? a : 1e-4f);
            float u[3] = { c[0] * ia, c[1] * ia, c[2] * ia };
            float l = rv_satf(u[0] * 0.2126f + u[1] * 0.7152f + u[2] * 0.0722f);
            float y = rv_satf(((l * k[0] + k[1]) * l + k[2]) * l + k[3]);
            float o[3];
            for (int i = 0; i < 3; ++i) o[i] = (u[i] + (y - u[i]) * t) * a;
            return rv_pack_f4(o[2], o[1], o[0], a);
        }
        case RV_TF_CM4: {
            float out[4];
            transform_rgba(R->hk, (float[]){c[0], c[1], c[2], a}, out);
            return rv_pack_f4(out[2], out[1], out[0], out[3]);
        }
        case RV_TF_CM3: {
            float o[3];
            for (int i = 0; i < 3; ++i) o[i] = (k[i] * c[0] + k[3 + i] * c[1] + k[6 + i] * c[2] + k[9 + i] * a) * t;
            return rv_pack_f4(o[2], o[1], o[0], a * t);
        }
        case RV_TF_CM3NB: {
            float o[3];
            for (int i = 0; i < 3; ++i) o[i] = k[i] * c[0] + k[3 + i] * c[1] + k[6 + i] * c[2];
            return rv_pack_f4(o[2], o[1], o[0], a);
        }
        case RV_TF_SDRN: {
            float p = k[0], q = k[1];
            if (q > 0.0f) {
                if (p == 1.0f) {
                    float m = c[0] > c[1] ? c[0] : c[1]; if (c[2] > m) m = c[2]; if (a > m) m = a;
                    float sc = a / (m > 1e-4f ? m : 1e-4f);
                    return rv_pack_f4(c[2] * sc, c[1] * sc, c[0] * sc, a);
                }
                float ia = 1.0f / (a > 1e-4f ? a : 1e-4f);
                float u[3] = { c[0] * ia, c[1] * ia, c[2] * ia };
                float m = u[0] > u[1] ? u[0] : u[1]; if (u[2] > m) m = u[2];
                float sc = (m > p && m > 0.0f) ? p / m : 1.0f;
                return rv_pack_f4(u[2] * sc * a, u[1] * sc * a, u[0] * sc * a, a);
            }
            return s; /* clamp(-0.75, p): already within 0..1 in 8-bit */
        }
        case RV_TF_GAIN: {
            /* rgb * k (k = union half x); alpha kept, rgb clamped to alpha (premultiplied) */
            uint32_t a = s >> 24, o = s & 0xff000000u;
            float g = !R->tfArgOk ? 1.0f : (k[0] < 0.0f ? 0.0f : k[0]);
            for (int i = 0; i < 3; ++i) {
                float x = (float)((s >> (8 * i)) & 255u) * g + 0.5f;
                uint32_t q = x >= (float)a ? a : (uint32_t)x;
                o |= q << (8 * i);
            }
            return o;
        }
        case RV_TF_MIX: {
            /* per-component mix(in0, other, k), k = (r, g, b, a) */
            float kb = k[2], kg = k[1], kr = k[0], ka = k[3];
            float kk[4] = { kb, kg, kr, ka };
            uint32_t o = 0u;
            for (int i = 0; i < 4; ++i) {
                float x = (float)((s >> (8 * i)) & 255u), y = (float)((other >> (8 * i)) & 255u);
                float m = x + (y - x) * rv_satf(kk[i]);
                o |= (uint32_t)(m + 0.5f) << (8 * i);
            }
            return o;
        }
        default: return s;
    }
}

/* UberShader vibrant_color_matrix_sover(src, dst): v = vibrant_color_matrix(src.a, dst) using the
 * blend_arg matrix, out = v + (1 - v.a) * dst. Replaces the fixed-function blend ("Bvcm", generic 43). */
static uint32_t rv_vcm_sover(const RvRaster *R, uint32_t s, uint32_t d) {
    if (!R->bvcmValid) return d;
    uint32_t sa = s >> 24;
    uint32_t v = rv_vcm_m(R->bvcm, R->bvcmP0, R->bvcmP1, d, sa + (sa >> 7));
    uint32_t inv = 255u - (v >> 24);
    uint32_t out = 0u;
    for (int sh = 0; sh < 32; sh += 8) {
        uint32_t x = ((v >> sh) & 255u) + (((d >> sh) & 255u) * inv + 127u) / 255u;
        out |= (x > 255u ? 255u : x) << sh;
    }
    return out;
}

static inline uint32_t rv_blend_plusd(uint32_t src, uint32_t dst) {
    uint32_t sa = src >> 24;
    if (sa == 0u) return dst;
    uint32_t out = 0u;
    for (int sh = 0; sh < 24; sh += 8) {
        int sc = (int)((src >> sh) & 0xffu), dc = (int)((dst >> sh) & 0xffu);
        int t = sc - (int)sa + (int)((sa * (uint32_t)dc + 127u) / 255u);
        if (t < 0) t = 0;
        int o = dc - (int)((sa * (uint32_t)dc + 127u) / 255u) + t;
        if (o > 255) o = 255;
        out |= (uint32_t)o << sh;
    }
    uint32_t da = dst >> 24;
    uint32_t oa = sa + da - (sa * da + 127u) / 255u;
    return out | ((oa > 255u ? 255u : oa) << 24);
}

/* QuartzCore UberShader ColorDodge (blend_function 32, "Bcdg"), premultiplied:
 *   base = d * (1 - sa) + s * (1 - da);  b = min(sa, sa^2 * d / max(sa - s, 1e-4));
 *   out.rgb = base.rgb + b;  out.a = base.a + sa * da. */
static uint32_t rv_blend_cdg(uint32_t s, uint32_t d) {
    float sa = (float)(s >> 24) * (1.0f / 255.0f);
    float da = (float)(d >> 24) * (1.0f / 255.0f);
    float sc[3] = { (float)((s >> 16) & 255u) * (1.0f / 255.0f),
                    (float)((s >> 8) & 255u) * (1.0f / 255.0f),
                    (float)(s & 255u) * (1.0f / 255.0f) };
    float dc[3] = { (float)((d >> 16) & 255u) * (1.0f / 255.0f),
                    (float)((d >> 8) & 255u) * (1.0f / 255.0f),
                    (float)(d & 255u) * (1.0f / 255.0f) };
    float invS = 1.0f - sa, invD = 1.0f - da, sa2 = sa * sa;
    float o[3];
    for (int i = 0; i < 3; ++i) {
        float base = dc[i] * invS + sc[i] * invD;
        float den = sa - sc[i];
        if (den < 1e-4f) den = 1e-4f;
        float b = (sa2 * dc[i]) / den;
        if (b > sa) b = sa;
        o[i] = base + b;
    }
    float oa = da * invS + sa * invD + sa * da;
    return rv_pack_f4(o[2], o[1], o[0], oa);
}

/* QuartzCore UberShader Darken (blend_function 30, "Bdrk"), premultiplied:
 *   out.rgb = min(s.rgb * da, d.rgb * sa) + s.rgb * (1 - da) + d.rgb * (1 - sa);
 *   out.a   = sa + da - sa * da. */
static uint32_t rv_blend_drk(uint32_t s, uint32_t d) {
    uint32_t sa = s >> 24, da = d >> 24;
    if (sa == 0u) return d;
    if (da == 0u) return s;
    uint32_t invS = 255u - sa, invD = 255u - da;
    uint32_t out = 0u;
    for (int sh = 0; sh < 24; sh += 8) {
        uint32_t sc = (s >> sh) & 255u, dc = (d >> sh) & 255u;
        uint32_t a = sc * da, b = dc * sa;
        uint32_t m = (a < b ? a : b) + sc * invD + dc * invS;
        uint32_t v = (m + 127u) / 255u;
        out |= (v > 255u ? 255u : v) << sh;
    }
    uint32_t oa = sa + da - (sa * da + 127u) / 255u;
    return out | ((oa > 255u ? 255u : oa) << 24);
}

static inline uint32_t rv_apply_wmask(uint8_t wm, uint32_t out, uint32_t dst) {
    if ((wm & 15u) == 15u) return out;
    uint32_t keep = 0u;
    if (!(wm & 8u)) keep |= 0x00ff0000u; /* red */
    if (!(wm & 4u)) keep |= 0x0000ff00u; /* green */
    if (!(wm & 2u)) keep |= 0x000000ffu; /* blue */
    if (!(wm & 1u)) keep |= 0xff000000u; /* alpha */
    return (out & ~keep) | (dst & keep);
}

static inline uint32_t rv_mod_color(uint32_t c, uint32_t mr, uint32_t mg, uint32_t mb, uint32_t ma) {
    /* m* in 0..256 */
    uint32_t b = ((c & 0xffu) * mb + 128u) >> 8;
    uint32_t g = (((c >> 8) & 0xffu) * mg + 128u) >> 8;
    uint32_t r = (((c >> 16) & 0xffu) * mr + 128u) >> 8;
    uint32_t a = ((c >> 24) * ma + 128u) >> 8;
    return (a << 24) | (r << 16) | (g << 8) | b;
}

static inline uint32_t rv_q256(float v) {
    if (!(v > 0.0f)) return 0u;
    if (v >= 1.0f) return 256u;
    return (uint32_t)(v * 256.0f + 0.5f);
}

static inline uint32_t rv_color_bgra(float r, float g, float b, float a) {
    uint32_t R = rv_q256(r), G = rv_q256(g), B = rv_q256(b), A = rv_q256(a);
    if (R > 255u) R = 255u; if (G > 255u) G = 255u; if (B > 255u) B = 255u; if (A > 255u) A = 255u;
    return (A << 24) | (R << 16) | (G << 8) | B;
}

static inline uint32_t rv_dst_read(const RvRaster *R, uint8_t *row, int x, int y) {
    if (R->dstPf == 80u || R->dstPf == 81u) return ((uint32_t *)row)[x];
    const uint8_t *aRow = NULL;
    if (R->dstAlpha) {
        size_t aoff = (size_t)y * R->dstAlphaPitch;
        if (aoff + (size_t)x + 1 <= R->dstAlphaLen) aRow = R->dstAlpha + aoff;
    }
    return pectin_read_alpha(row, aRow, (NSUInteger)x, R->dstPf);
}

static inline void rv_dst_write(const RvRaster *R, uint8_t *row, int x, int y, uint32_t c) {
    if (R->dstPf == 80u || R->dstPf == 81u) { ((uint32_t *)row)[x] = c; return; }
    if (R->dstAlpha) {
        size_t aoff = (size_t)y * R->dstAlphaPitch;
        if (aoff + (size_t)x + 1 <= R->dstAlphaLen) R->dstAlpha[aoff + (size_t)x] = (uint8_t)(c >> 24);
        if ((R->dstPf == 550u || R->dstPf == 551u) && (c >> 24) == 0u) {
            ((uint32_t *)row)[x] = (384u << 20) | (384u << 10) | 384u;
            return;
        }
    }
    pectin_write(row, (NSUInteger)x, R->dstPf, c);
}

static inline uint32_t rv_cov_bgra(float c) {
    uint32_t v = (c >= 1.0f) ? 255u : (c > 0.0f ? (uint32_t)(c * 255.0f + 0.5f) : 0u);
    return (v << 24) | (v << 16) | (v << 8) | v;
}
static inline float rv_edge_cov(float d, float px) {
    /* signed distance d (in texcoord units, >0 inside) over a pixel footprint px */
    float c = (px > 1e-9f) ? (d / px + 0.5f) : (d >= 0.0f ? 1.0f : 0.0f);
    return c < 0.0f ? 0.0f : (c > 1.0f ? 1.0f : c);
}
/* ---- Signed distance fields (float path) -------------------------------------------------------
 * QuartzCore draws Liquid Glass shapes as SDFs: a pass writes (distance, normal.x, normal.y, 1) as
 * raw floats into an RGBA16Float texture ("Xhfcu" = unclamped float output), several shapes merged
 * with the smooth union blend ("Bdfu"); a later pass turns the SDF into rim highlights ("Tdkf").
 * Distances are in texcoord units (QuartzCore passes pixel-sized texcoords), negative inside. */

/* Rectangle half extents and normal roundness in A0, normal transform in A1.
 * Output (distance, transformed normal.xy, 1). */
static void rv_sdf_image(float u, float v, const float *A, float o[4]) {
    float ax = u < 0.0f ? -u : u, ay = v < 0.0f ? -v : v;
    float sx = u >= 0.0f ? 1.0f : -1.0f, sy = v >= 0.0f ? 1.0f : -1.0f;
    float r[3];
    float qx = ax - A[0], qy = ay - A[1];
    r[0] = qx > qy ? qx : qy;
    r[1] = qx > qy ? 1.0f : 0.0f; r[2] = qx > qy ? 0.0f : 1.0f;
    float n1x = r[1] * sx, n1y = r[2] * sy;
    float n2x = u, n2y = A[1] != 0.0f ? A[0] * v / A[1] : v;
    float l2 = n2x * n2x + n2y * n2y;
    if (l2 > 0.0f) { l2 = 1.0f / __builtin_sqrtf(l2); n2x *= l2; n2y *= l2; }
    float nx = n1x + (n2x - n1x) * A[3], ny = n1y + (n2y - n1y) * A[3];
    float ln = nx * nx + ny * ny;
    if (ln > 0.0f) { ln = 1.0f / __builtin_sqrtf(ln); nx *= ln; ny *= ln; }
    o[0] = r[0];
    o[1] = A[4] * nx + A[5] * ny;
    o[2] = A[6] * nx + A[7] * ny;
    o[3] = 1.0f;
}

static float rv_rect_field(float u, float v) {
    return __builtin_fmaxf(__builtin_fabsf(u), __builtin_fabsf(v)) - 1.0f;
}

/* UberShader::sdf_rim(field d, colour, w = union.x, soft = union.y != 0): coverage of the band 0 <= d <= w,
 * anti-aliased with fw = fwidth(d); soft rims fade across the band with the erf polynomial of
 * rv_rr_gaussian. Returns the coverage that multiplies the (premultiplied) colour. */
static float rv_sdf_rim(float d, float fw, float w, int soft) {
    if (fw < 1e-4f) fw = 1e-4f;
    float a = rv_satf((w - d) / fw + 0.5f) * rv_satf(d / fw + 0.5f);
    if (soft) {
        float t = w != 0.0f ? rv_satf((d - fw * 0.25f) / w) : 0.0f;
        float e = rv_satf(t * 0.5f + 0.5f) * 4.0f - 2.0f, e2 = e * e;
        float q = ((0.0029545f * e2 - 0.0344543f) * e2 + 0.1682129f) * e2 - 0.5605469f;
        a = a * 2.0f * (q * e + 0.5f);
    }
    return a < 0.0f ? 0.0f : (a > 1.0f ? 1.0f : a);
}

/* ShaderUtils::sdf_union(src, dst, k): smooth minimum of two SDF samples (an empty dst, a == 0, counts
 * as "far away"); the blend used by "Bdfu" when several shapes share one SDF texture. */
static void rv_sdf_union(const float *s, const float *d0, float k, float o[4]) {
    float d[4] = { d0[0], d0[1], d0[2], d0[3] };
    if (d[3] == 0.0f) { d[0] = 10000.0f; d[1] = 0.0f; d[2] = 0.0f; }
    float kk = rv_satf(0.5f - 0.5f * (s[1] * d[1] + s[2] * d[2])) * k;
    float h = kk > 0.0f ? rv_satf((d[0] - s[0]) * 0.5f / kk + 0.5f) : (s[0] < d[0] ? 1.0f : 0.0f);
    o[0] = d[0] + (s[0] - d[0]) * h - kk * h * (1.0f - h);
    o[1] = d[1] + (s[1] - d[1]) * h;
    o[2] = d[2] + (s[2] - d[2]) * h;
    o[3] = 1.0f;
}

/* One band of sdf_diffuse_kf_highlight: a rim of width W at depth L (inside distance, anti-aliased with
 * fw), lit where the surface normal faces the light: sat((lit - T) / (1 - T)). soft selects a linear
 * fall-off across the band (1) or a hard band (0). */
static inline float rv_dkf_band(float L, float fw, float W, float lit, float T, float soft) {
    float t = W != 0.0f ? rv_satf(L / W) : 1.0f;
    float f = (t < 1.0f ? 1.0f : 0.0f);
    f = f + ((1.0f - t) - f) * soft;
    float aa = rv_satf(L / fw + 0.5f) * f * rv_satf((W - L) / fw + 0.5f);
    float den = 1.0f - T; if (den < 1e-4f) den = 1e-4f;
    return aa * rv_satf((lit - T) / den);
}

/* UberShader::sdf_diffuse_kf_highlight (texture function 68, "dkf"): key-light + fill-light rim
 * highlights of a glass shape. sdf = (distance, normal.xy); U = Uniform union @208 as half4[7]:
 *   U0 = (W0, T0, k0, light.x)  U1 = (light.y, W1, T1, k1)  U2 = (-, -, soft, offset)
 *   U3 = (W2, T2, k2, W3)       U4 = (T3, k3, normalScale, -) U5 = key colour  U6 = fill colour
 * L = (-distance - offset) * (U4.z ? 1/|n| : 1); lit = dot(light, n/|n|).
 * Bands 0/2 face the light, 1/3 face away; each band value h is shaped h / (1 + k - k h).
 * Returns 0 (discard) when no band contributes or L < -5. Output premultiplied colour:
 *   (g0 + g2) * U5 + (g1 + g3) * U6. */
static int rv_dkf(const float *U, const float *sdf, float fwScale, float o[4]) {
    float nx = sdf[1], ny = sdf[2];
    float nl = __builtin_sqrtf(nx * nx + ny * ny);
    float inv = nl > 1e-6f ? 1.0f / nl : 0.0f;
    float L = (-sdf[0] - U[11]) * (U[18] != 0.0f ? inv : 1.0f);
    float lit = U[3] * nx * inv + U[4] * ny * inv;
    float fw = fwScale * (U[18] != 0.0f ? inv : 1.0f);
    if (fw < 1e-4f) fw = 1e-4f;
    float h0 = rv_dkf_band(L, fw, U[0], lit, U[1], U[10]);
    float h1 = rv_dkf_band(L, fw, U[5], -lit, U[6], U[10]);
    float h2 = rv_dkf_band(L, fw, U[12], lit, U[13], 1.0f);
    float h3 = rv_dkf_band(L, fw, U[15], -lit, U[16], 1.0f);
    if (h0 + h1 + h2 + h3 < 1e-4f || L < -5.0f) return 0;
    #define RV_DKF_G(h, k) ({ float _d = 1.0f + (k) - (k) * (h); (h) / (_d > 1e-4f ? _d : 1e-4f); })
    float gk = RV_DKF_G(h0, U[2]) + RV_DKF_G(h2, U[14]);
    float gf = RV_DKF_G(h1, U[7]) + RV_DKF_G(h3, U[17]);
    #undef RV_DKF_G
    for (int c = 0; c < 4; ++c) o[c] = gk * U[20 + c] + gf * U[24 + c];
    return 1;
}

static void rv_sample_h4(const RvTex *T, float u, float v, float o[4]);
static inline uint32_t rv_sample(const RvTex *t, float u, float v);
/* Stage-0 SDF sample for the float path: analytic rectangle SDF, a raw RGBA16Float SDF texture,
 * or a texture-encoded SDF decoded with Uniform.image_arg[0] (dfr: from rgb, dfa: distance from alpha). */
static void rv_sdf_sample(const RvRaster *R, float u, float v, float sd[4]) {
    if (R->qcIn0 == RV_IN_RSD) { rv_sdf_image(u, v, R->stArg[0], sd); return; }
    float t[4];
    if (R->t0.pf == 115u || R->t0.pf == 113u || R->t0.pf == 114u) rv_sample_h4(&R->t0, u, v, t);
    else {
        uint32_t p = rv_sample(&R->t0, u, v);
        t[0] = (float)((p >> 16) & 255u) * (1.0f / 255.0f); t[1] = (float)((p >> 8) & 255u) * (1.0f / 255.0f);
        t[2] = (float)(p & 255u) * (1.0f / 255.0f); t[3] = (float)(p >> 24) * (1.0f / 255.0f);
    }
    const float *A = R->stArg[0];
    if (R->qcIn0 == RV_IN_DFR) {
        sd[0] = A[0] * t[0] + A[1]; sd[1] = A[2] * t[1] + A[3]; sd[2] = A[2] * t[2] + A[3]; sd[3] = 1.0f;
    } else if (R->qcIn0 == RV_IN_DFA) {
        sd[0] = A[0] * t[3] + A[1]; sd[1] = t[1]; sd[2] = t[2]; sd[3] = 1.0f;
    } else {
        sd[0] = t[0]; sd[1] = t[1]; sd[2] = t[2]; sd[3] = t[3];
    }
}

/* Bilinear fetch of an RGBA16Float texel quad as raw floats (SDF textures). */
static void rv_sample_h4(const RvTex *T, float u, float v, float o[4]) {
    o[0] = o[1] = o[2] = o[3] = 0.0f;
    if (!T->base || (T->pf != 115u && T->pf != 113u && T->pf != 114u) || T->w <= 0 || T->h <= 0) return;
    float s = (T->normalized ? u * (float)T->w : u) - 0.5f, t = (T->normalized ? v * (float)T->h : v) - 0.5f;
    int x0 = (int)rv_floorf(s), y0 = (int)rv_floorf(t);
    float fx = s - (float)x0, fy = t - (float)y0;
    if (!T->linear) { fx = fy = 0.0f; x0 = (int)rv_floorf(s + 0.5f); y0 = (int)rv_floorf(t + 0.5f); }
    for (int j = 0; j < 2; ++j) for (int i = 0; i < 2; ++i) {
        float w = (i ? fx : 1.0f - fx) * (j ? fy : 1.0f - fy);
        if (w == 0.0f) continue;
        int x = x0 + i, y = y0 + j;
        x = x < 0 ? 0 : (x >= T->w ? T->w - 1 : x); y = y < 0 ? 0 : (y >= T->h ? T->h - 1 : y);
        size_t off = (size_t)y * T->pitch + (size_t)x * 8u;
        if (off + 8u > T->len) continue;
        const uint16_t *p = (const uint16_t *)(T->base + off);
        for (int c = 0; c < 4; ++c) o[c] += w * rv_half_to_float(p[c]);
    }
}

static inline uint16_t rv_float_to_half(float f) {
    union { float f; uint32_t u; } x = { f };
    uint32_t sign = (x.u >> 16) & 0x8000u;
    int32_t e = (int32_t)((x.u >> 23) & 0xffu) - 112;
    uint32_t m = x.u & 0x7fffffu;
    if (((x.u >> 23) & 0xffu) == 0xffu) return (uint16_t)(sign | 0x7c00u | (m ? 0x200u : 0u));
    if (e <= 0) {
        if (e < -10) return (uint16_t)sign;
        m |= 0x800000u;
        uint32_t sh = (uint32_t)(14 - e);
        uint32_t hm = (m + (1u << (sh - 1))) >> sh;
        return (uint16_t)(sign | hm);
    }
    if (e >= 31) return (uint16_t)(sign | 0x7bffu); /* clamp to max finite */
    uint32_t h = sign | ((uint32_t)e << 10) | (m >> 13);
    if (m & 0x1000u) h += 1u; /* round */
    return (uint16_t)h;
}

static inline uint32_t rv_pack_premul(const float *c) {
    uint32_t a = (uint32_t)(rv_satf(c[3]) * 255.0f + 0.5f);
    uint32_t r = (uint32_t)(rv_satf(c[0]) * 255.0f + 0.5f), g = (uint32_t)(rv_satf(c[1]) * 255.0f + 0.5f);
    uint32_t b = (uint32_t)(rv_satf(c[2]) * 255.0f + 0.5f);
    if (r > a) r = a; if (g > a) g = a; if (b > a) b = a;
    return (a << 24) | (r << 16) | (g << 8) | b;
}

/* ---- variable_blur_frag (material blur) -----------------------------------------------------------
 * QuartzCore keeps the captured backdrop in a mipmapped texture and samples it with a bicubic B-spline
 * at LOD log2(r') (r' = r < 2 ? r / 2 + 1 : r), r = max_blur * mask. Our textures have one level, so the
 * mip sample is modelled as a box average of half-width 1.5 r' texels (about the same variance), read
 * from a summed-area table of level 0. Per pixel (IR of variable_blur_frag_lph):
 *   m = sat(fill ? mask.rg : mask.aa);  r = max_blur * m.x;  c = B(tc0, r)
 *   divide == 2: c /= max(B(tc0 + (0, offset), r).a, 0.001);  divide == 1: c = (c.rgb / max(c.a, .001), 1)
 *   fill: f = B(tc0, fill_radius); u = c.rgb / c.a; lo = min(u, f), hi = max(u, f);
 *         x = lo * darken * m.y + hi * lighten * m.y + (1 - (darken + lighten) * m.y) * u;
 *         c.rgb = mix(x, f, normal * m.y) * c.a
 *   c *= sat(fade_mul * r + fade_add);  c.rgb *= edr_scale       (the dither noise is not reproduced) */
static void rv_vblur_box(const RvRaster *R, float u, float v, float r, float o[4]) {
    o[0] = o[1] = o[2] = o[3] = 0.0f;
    if (!R->sat) return;
    int W = R->satW, H = R->satH;
    float x = R->t0.normalized ? u * (float)W : u, y = R->t0.normalized ? v * (float)H : v;
    float rp = r < 2.0f ? r * 0.5f + 1.0f : r;
    float hw = rp <= 1.0f ? 0.5f : 1.5f * rp;
    int x0 = (int)__builtin_floorf(x - hw + 0.5f), x1 = (int)__builtin_floorf(x + hw - 0.5f);
    int y0 = (int)__builtin_floorf(y - hw + 0.5f), y1 = (int)__builtin_floorf(y + hw - 0.5f);
    if (x1 < x0) x1 = x0;
    if (y1 < y0) y1 = y0;
    x0 = x0 < 0 ? 0 : (x0 >= W ? W - 1 : x0); x1 = x1 < 0 ? 0 : (x1 >= W ? W - 1 : x1);
    y0 = y0 < 0 ? 0 : (y0 >= H ? H - 1 : y0); y1 = y1 < 0 ? 0 : (y1 >= H ? H - 1 : y1);
    size_t pw = (size_t)W + 1;
    const float *a = R->sat + ((size_t)y0 * pw + (size_t)x0) * 4, *b = R->sat + ((size_t)y0 * pw + (size_t)x1 + 1) * 4;
    const float *c = R->sat + ((size_t)(y1 + 1) * pw + (size_t)x0) * 4, *d = R->sat + ((size_t)(y1 + 1) * pw + (size_t)x1 + 1) * 4;
    float inv = 1.0f / (float)((x1 - x0 + 1) * (y1 - y0 + 1));
    for (int k = 0; k < 4; ++k) o[k] = (d[k] - b[k] - c[k] + a[k]) * inv;
}
static uint32_t rv_vblur_pixel(const RvRaster *R, float u0, float v0, float u1, float v1) {
    const float *U = R->vb;
    int fill = U[9] > 0.0f || U[10] > 0.0f || U[11] > 0.0f;
    float mx = 1.0f, my = 1.0f;
    if (R->hasT1) {
        uint32_t m = rv_sample(&R->t1, u1, v1);
        float mr = (float)((m >> 16) & 255u) * (1.0f / 255.0f), mg = (float)((m >> 8) & 255u) * (1.0f / 255.0f);
        float ma = (float)(m >> 24) * (1.0f / 255.0f);
        mx = fill ? mr : ma; my = fill ? mg : ma;
    }
    float r = U[0] * rv_satf(mx), wy = rv_satf(my);
    float c[4];
    rv_vblur_box(R, u0, v0, r, c);
    if (U[2] == 2.0f) {
        float n[4];
        rv_vblur_box(R, u0, v0 + U[3], r, n);
        float k = 1.0f / (n[3] > 0.001f ? n[3] : 0.001f);
        for (int i = 0; i < 4; ++i) c[i] *= k;
    } else if (U[2] == 1.0f) {
        float k = 1.0f / (c[3] > 0.001f ? c[3] : 0.001f);
        c[0] *= k; c[1] *= k; c[2] *= k; c[3] = 1.0f;
    }
    if (fill) {
        float f[4];
        rv_vblur_box(R, u0, v0, U[8], f);
        // The wider fill window has its own coverage. Compare straight
        // colors, then restore only the main window's opacity.
        const float coverage = f[3] > 1e-4f ? f[3] : 1e-4f;
        for (int i = 0; i < 3; ++i) f[i] /= coverage;
        float ia = 1.0f / (c[3] > 1e-4f ? c[3] : 1e-4f);
        float dk = U[9] * wy, lt = U[10] * wy, nm = U[11] * wy;
        for (int i = 0; i < 3; ++i) {
            float un = c[i] * ia, lo = un < f[i] ? un : f[i], hi = un < f[i] ? f[i] : un;
            float x = lo * dk + hi * lt + (1.0f - (dk + lt)) * un;
            x = x + (f[i] - x) * rv_satf(nm);
            c[i] = x * c[3];
        }
    }
    float fade = rv_satf(U[6] * r + U[7]);
    float e = R->vbEdr;
    return rv_pack_f4(c[2] * fade * e, c[1] * fade * e, c[0] * fade * e, c[3] * fade);
}

/* downsample_{4,6,8}_frag_lph / single_pass_blur_3_lph: multi-tap bilinear weighted average
 * (normalized tc0 + off[k]), optional divide-by-alpha (single_pass_blur_3), then rgb *= edr_scale. */
static uint32_t rv_blur_pixel(const RvRaster *R, float u0, float v0) {
    float c[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    int taps = R->blurTaps;
    if (taps > 8) taps = 8;
    int isH4 = (R->t0.pf == 115u || R->t0.pf == 113u || R->t0.pf == 114u);
    const int nsg = R->blurSym == 2 ? 4 : R->blurSym == 1 ? 2 : 1;
    for (int k = 0; k < taps * nsg; ++k) {
        const int tk = k / nsg, sg = k % nsg;
        float w = R->blurUniformW ? R->blurW[0] : R->blurW[tk];
        if (w == 0.0f) continue;
        /* sign pattern of the mirrored taps: sym 1 -> (+,+), (-,-); sym 2 -> (+,+), (+,-), (-,+), (-,-) */
        float sx = (R->blurSym == 1 ? sg == 1 : sg >= 2) ? -1.0f : 1.0f;
        float sy = (R->blurSym == 1 ? sg == 1 : (sg & 1)) ? -1.0f : 1.0f;
        float su = u0 + sx * R->blurOff[2 * tk], sv = v0 + sy * R->blurOff[2 * tk + 1];
        if (isH4) {
            float t[4];
            rv_sample_h4(&R->t0, su, sv, t);
            for (int ch = 0; ch < 4; ++ch) c[ch] += w * t[ch];
        } else {
            uint32_t p = rv_sample(&R->t0, su, sv);
            c[0] += w * ((float)((p >> 16) & 255u) * (1.0f / 255.0f));
            c[1] += w * ((float)((p >> 8) & 255u) * (1.0f / 255.0f));
            c[2] += w * ((float)(p & 255u) * (1.0f / 255.0f));
            c[3] += w * ((float)(p >> 24) * (1.0f / 255.0f));
        }
    }
    if (R->blurDivA) {
        float inv = 1.0f / (c[3] > 0.001f ? c[3] : 0.001f);
        for (int ch = 0; ch < 4; ++ch) c[ch] *= inv;
    }
    float e = R->blurEdr;
    return rv_pack_f4(c[2] * e, c[1] * e, c[0] * e, c[3]);
}

/* UberShader::rr_gaussian_image (image function 14, "rrg"): coverage of a Gaussian-blurred rounded
 * rect, evaluated analytically. p = texcoord (shape space, 1 = edge), K = 7 coefficients from
 * Uniform.image_arg[3*stage], [3*stage+1].xyz:
 *   r = |p|, t = sat(min(p)/max(p)), poly = (((K0 t + K1) t + K2) t + K3) t + K4
 *   d = (r - 1 - r t^2 poly) * (K5 + K6 * smoothstep(t))      (signed distance in blur units)
 *   e = 4 * sat(d/4 + 1/2) - 2;  cov = 1/2 + e * P(e^2)        (odd polynomial ~ -erf/2) */
static float rv_rr_gaussian(float x, float y, const float *K) {
    x = x < 0.0f ? -x : x; y = y < 0.0f ? -y : y;
    float r = __builtin_sqrtf(x * x + y * y);
    float mn = x < y ? x : y, mx = x < y ? y : x;
    float t = mx > 1e-12f ? mn / mx : 0.0f;
    t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
    float t2 = t * t;
    float poly = (((K[0] * t + K[1]) * t + K[2]) * t + K[3]) * t + K[4];
    float d = (r - 1.0f - r * t2 * poly) * ((3.0f - 2.0f * t) * t2 * K[6] + K[5]);
    float h = d * 0.25f + 0.5f; h = h < 0.0f ? 0.0f : (h > 1.0f ? 1.0f : h);
    float e = h * 4.0f - 2.0f, e2 = e * e;
    float q = ((0.0029545f * e2 - 0.0344543f) * e2 + 0.1682129f) * e2 - 0.5605469f;
    float c = q * e + 0.5f;
    return c < 0.0f ? 0.0f : (c > 1.0f ? 1.0f : c);
}

/* The second channel of a sample. Two-channel pixels are read as gray and alpha, with this channel in the alpha. */
static inline uint32_t rv_green(const RvTex *t, int hasT, uint32_t c) {
    return hasT && (t->pf == 30u || t->pf == 31u) ? c >> 24 : (c >> 8) & 0xffu;
}
static inline uint32_t rv_qc_input(const RvRaster *R, int in, const RvTex *t, int hasT, float u, float v, float pu, float pv,
                                   int stage, uint32_t dpx) {
    switch (in) {
        case RV_IN_DST: return dpx;
        case RV_IN_ZERO: return 0u;
        case RV_IN_RRG: return rv_cov_bgra(rv_rr_gaussian(u, v, R->stArg[stage & 1]));
        case RV_IN_REF: return rv_cov_bgra(rv_satf(0.5f - rv_rect_field(u, v) / (pu > pv ? (pu > 1e-4f ? pu : 1e-4f) : (pv > 1e-4f ? pv : 1e-4f))));
        case RV_IN_DFR:
        case RV_IN_DFA: return t && hasT ? rv_sample(t, u, v) : 0u;
        case RV_IN_RSD: { float o[4]; rv_sdf_image(u, v, R->stArg[stage & 1], o); return rv_cov_bgra(rv_satf(0.5f - o[0])); }
        case RV_IN_RRRG: {
            /* two-channel (luminance, alpha) texture: .rrrg */
            uint32_t c = hasT ? rv_sample(t, u, v) : 0xffffffffu;
            uint32_t r = (c >> 16) & 0xffu, g = rv_green(t, hasT, c);
            return (g << 24) | (r << 16) | (r << 8) | r;
        }
        case RV_IN_SRC:
            return hasT ? rv_sample(t, u, v) : 0xffffffffu;
        case RV_IN_XRG: {
            uint32_t c = hasT ? rv_sample(t, u, v) : 0xffffffffu;
            return c | 0xff000000u;
        }
        case RV_IN_SAR: {
            uint32_t c = hasT ? rv_sample(t, u, v) : 0xffffffffu;
            return (c << 24) | (rv_green(t, hasT, c) << 16) | ((c >> 8) & 0xff00u) | (c >> 24);
        }
        case RV_IN_ARA:
        case RV_IN_ARX: {
            uint32_t c = hasT ? rv_sample(t, u, v) : 0xffffffffu;
            uint32_t a = in == RV_IN_ARX ? 0xff000000u : (c << 8) & 0xff000000u;
            return a | ((c >> 8) & 0xff0000u) | ((c & 0xffu) << 8) | rv_green(t, hasT, c);
        }
        case RV_IN_SXR: {
            uint32_t c = hasT ? rv_sample(t, u, v) : 0xffffffffu;
            return 0xff000000u | (rv_green(t, hasT, c) << 16) | ((c >> 8) & 0xff00u) | (c >> 24);
        }
        case RV_IN_ALP: {
            uint32_t a = hasT ? (rv_sample(t, u, v) >> 24) : 255u;
            return (a << 24) | (a << 16) | (a << 8) | a;
        }
        case RV_IN_RED: {
            uint32_t r = hasT ? ((rv_sample(t, u, v) >> 16) & 0xffu) : 255u;
            return (r << 24) | (r << 16) | (r << 8) | r;
        }
        case RV_IN_GRN: {
            uint32_t g = hasT ? rv_green(t, hasT, rv_sample(t, u, v)) : 255u;
            return (g << 24) | (g << 16) | (g << 8) | g;
        }
        case RV_IN_BLU: {
            uint32_t b = hasT ? (rv_sample(t, u, v) & 0xffu) : 255u;
            return (b << 24) | (b << 16) | (b << 8) | b;
        }
        case RV_IN_INV: {
            uint32_t c = hasT ? rv_sample(t, u, v) : 0xffffffffu;
            return ~c;
        }
        case RV_IN_AAA1: {
            uint32_t a = hasT ? (rv_sample(t, u, v) >> 24) : 255u;
            return 0xff000000u | (a << 16) | (a << 8) | a;
        }
        case RV_IN_RRR1: {
            uint32_t r = hasT ? ((rv_sample(t, u, v) >> 16) & 0xffu) : 255u;
            return 0xff000000u | (r << 16) | (r << 8) | r;
        }
        case RV_IN_CIR: {
            float r = __builtin_sqrtf(u * u + v * v);
            float p = 0.5f * (pu + pv);
            return rv_cov_bgra(rv_edge_cov(1.0f - r, p));
        }
        case RV_IN_SQR: {
            float au = u < 0.0f ? -u : u, av = v < 0.0f ? -v : v;
            return rv_cov_bgra(rv_edge_cov(1.0f - au, pu) * rv_edge_cov(1.0f - av, pv));
        }
        case RV_IN_BLK: return 0xff000000u;
        default: return 0xffffffffu;
    }
}

/* Keep half-float masks and extended colours out of the byte raster path. */
static void fragment_input(const RvRaster *r, int slot, float u, float v,
                           float pu, float pv, const __fp16 dst[4], float out[4]) {
    const RvTex *t = slot ? &r->t1 : &r->t0;
    int present = slot ? r->hasT1 : r->hasT0;
    int input = slot ? r->qcIn1 : r->qcIn0;
    if (input == RV_IN_DST) {
        for (int i = 0; i < 4; ++i) out[i] = dst[i];
    } else if (present && t->pf == 115u &&
               (input == RV_IN_SRC || input == RV_IN_ALP)) {
        rv_sample_h4(t, u, v, out);
        if (input != RV_IN_SRC) out[0] = out[1] = out[2] = out[3];
    } else {
        uint32_t c = rv_qc_input(r, input, t, present, u, v, pu, pv, slot, 0);
        out[0] = ((c >> 16) & 255) / 255.0f;
        out[1] = ((c >> 8) & 255) / 255.0f;
        out[2] = (c & 255) / 255.0f;
        out[3] = (c >> 24) / 255.0f;
    }
}

/* Rasterise one triangle (window coordinates) into R->dst. */
static void rv_raster_tri(RvRaster *R, const RvVert *a, const RvVert *b, const RvVert *c) {
    float area = (b->x - a->x) * (c->y - a->y) - (c->x - a->x) * (b->y - a->y);
    if (!(area > 1e-6f || area < -1e-6f) || !rv_isfinite(area)) return;
    if (area < 0.0f) { const RvVert *t = b; b = c; c = t; area = -area; }
    /* Attribute gradients: A(x,y) = A_a + dAdx*(x - a.x) + dAdy*(y - a.y) */
    float e1x = b->x - a->x, e1y = b->y - a->y, e2x = c->x - a->x, e2y = c->y - a->y;
    float inv = 1.0f / area;
#define RV_GRAD(F, DX, DY) \
    float DX = ((b->F - a->F) * e2y - (c->F - a->F) * e1y) * inv; \
    float DY = ((c->F - a->F) * e1x - (b->F - a->F) * e2x) * inv;
    RV_GRAD(u0, du0x, du0y)
    RV_GRAD(v0, dv0x, dv0y)
    RV_GRAD(u1, du1x, du1y)
    RV_GRAD(v1, dv1x, dv1y)
#undef RV_GRAD
    float pu0 = __builtin_sqrtf(du0x * du0x + du0y * du0y), pv0 = __builtin_sqrtf(dv0x * dv0x + dv0y * dv0y);
    float pu1 = __builtin_sqrtf(du1x * du1x + du1y * du1y), pv1 = __builtin_sqrtf(dv1x * dv1x + dv1y * dv1y);
    int constColor = (a->r == b->r && a->r == c->r && a->g == b->g && a->g == c->g &&
                      a->b == b->b && a->b == c->b && a->a == b->a && a->a == c->a);
    float drx = 0, dry = 0, dgx = 0, dgy = 0, dbx = 0, dby = 0, dax = 0, day = 0;
    if (!constColor) {
        drx = ((b->r - a->r) * e2y - (c->r - a->r) * e1y) * inv; dry = ((c->r - a->r) * e1x - (b->r - a->r) * e2x) * inv;
        dgx = ((b->g - a->g) * e2y - (c->g - a->g) * e1y) * inv; dgy = ((c->g - a->g) * e1x - (b->g - a->g) * e2x) * inv;
        dbx = ((b->b - a->b) * e2y - (c->b - a->b) * e1y) * inv; dby = ((c->b - a->b) * e1x - (b->b - a->b) * e2x) * inv;
        dax = ((b->a - a->a) * e2y - (c->a - a->a) * e1y) * inv; day = ((c->a - a->a) * e1x - (b->a - a->a) * e2x) * inv;
    }
    uint32_t cmr = rv_q256(a->r), cmg = rv_q256(a->g), cmb = rv_q256(a->b), cma = rv_q256(a->a);
    int whiteColor = constColor && cmr == 256u && cmg == 256u && cmb == 256u && cma == 256u;
    uint32_t solid = rv_color_bgra(a->r, a->g, a->b, a->a);

    float minY = a->y, maxY = a->y;
    if (b->y < minY) minY = b->y; if (b->y > maxY) maxY = b->y;
    if (c->y < minY) minY = c->y; if (c->y > maxY) maxY = c->y;
    int y0 = (int)rv_ceilf(minY - 0.5f), y1 = (int)rv_floorf(maxY - 0.5f);
    if (y0 < R->clipY0) y0 = R->clipY0;
    if (y1 > R->clipY1 - 1) y1 = R->clipY1 - 1;
    if (y0 > y1) return;

    const RvVert *V[3] = { a, b, c };
    /* Texture mapping that is exactly one texel per pixel, texel-aligned: sample without filtering. */
    int t0Fast = 0;
    if (R->hasT0 && (R->fs == RV_FS_TEX) && !R->t0.alphaOnly) {
        /* one texel per pixel along x and no shear: each span reads one texel row */
        float stepX = R->t0.normalized ? du0x * (float)R->t0.w : du0x;
        float shear = R->t0.normalized ? dv0x * (float)R->t0.h : dv0x;
        if (stepX > 0.999f && stepX < 1.001f && shear > -0.001f && shear < 0.001f) t0Fast = 1;
    }

    for (int py = y0; py <= y1; ++py) {
        float yc = (float)py + 0.5f;
        float xl = -1e30f, xr = 1e30f;
        int lInc = 1, rInc = 0, empty = 0;
        for (int k = 0; k < 3; ++k) {
            const RvVert *p = V[k], *q = V[(k + 1) % 3];
            float dx = q->x - p->x, dy = q->y - p->y;
            /* inside: E = dx*(yc - p.y) - dy*(x - p.x) >= 0 */
            float Ac = -dy, Cc = dx * (yc - p->y) + dy * p->x;
            int topLeft = (dy < 0.0f) || (dy == 0.0f && dx > 0.0f);
            if (Ac == 0.0f) {
                if (Cc < 0.0f || (Cc == 0.0f && !topLeft)) { empty = 1; break; }
            } else {
                float t = -Cc / Ac;
                if (Ac > 0.0f) { if (t > xl) { xl = t; lInc = topLeft; } }
                else { if (t < xr) { xr = t; rInc = topLeft; } }
            }
        }
        if (empty) continue;
        int px0, px1;
        if (xl < -1e29f) px0 = R->clipX0;
        else {
            float f = xl - 0.5f;
            px0 = lInc ? (int)rv_ceilf(f) : (int)rv_floorf(f) + 1;
        }
        if (xr > 1e29f) px1 = R->clipX1 - 1;
        else {
            float f = xr - 0.5f;
            px1 = rInc ? (int)rv_floorf(f) : (int)rv_ceilf(f) - 1;
        }
        if (px0 < R->clipX0) px0 = R->clipX0;
        if (px1 > R->clipX1 - 1) px1 = R->clipX1 - 1;
        if (px0 > px1) continue;
        size_t rowOff = (size_t)py * R->dstPitch;
        NSUInteger dbpp = pectin_bpp(R->dstPf);
        if (rowOff + (size_t)(px1 + 1) * dbpp > R->dstLen) continue;
        uint8_t *row = R->dst + rowOff;
        int n = px1 - px0 + 1;
        R->pixels += (uint64_t)n;
        float fx = (float)px0 + 0.5f - a->x, fy = yc - a->y;
        float u0 = a->u0 + du0x * fx + du0y * fy, v0 = a->v0 + dv0x * fx + dv0y * fy;
        float u1 = a->u1 + du1x * fx + du1y * fy, v1 = a->v1 + dv1x * fx + dv1y * fy;
        float cr = a->r, cg = a->g, cb = a->b, ca = a->a;
        if (!constColor) {
            cr += drx * fx + dry * fy; cg += dgx * fx + dgy * fy; cb += dbx * fx + dby * fy; ca += dax * fx + day * fy;
        }
        int fastBgra = (R->dstPf == 80u || R->dstPf == 81u) && R->wmask == 15u && !R->plusD && !R->needDst && !R->blendFn;

        if (R->texFn == RV_TF_CM4 && R->unbounded && R->dstPf == 115u &&
            !R->blendOn && R->blendFn == RV_BF_NONE && !R->plusD) {
            for (int i = 0; i < n; ++i) {
                uint8_t *pixel = row + (size_t)(px0 + i) * 8;
                __fp16 d[4];
                float src[4], out[4];
                memcpy(d, pixel, sizeof(d));
                fragment_input(R, 0, u0 + i * du0x, v0 + i * dv0x, pu0, pv0, d, src);
                transform_rgba(R->hk, src, out);
                for (int c = 0; c < 4; ++c)
                    if (R->wmask & (8u >> c)) d[c] = out[c];
                memcpy(pixel, d, sizeof(d));
            }
            continue;
        }
        if (R->blendFn == RV_BF_ADC && R->unbounded && R->dstPf == 115u &&
            R->texFn == RV_TF_NONE && (R->fs == RV_FS_COLOR || (R->fs == RV_FS_QC &&
            (R->qcOp == RV_OP_IMG || R->qcOp == RV_OP_MUA || R->qcOp == RV_OP_M1A)))) {
            for (int i = 0; i < n; ++i) {
                __fp16 d[4];
                uint8_t *pixel = row + (size_t)(px0 + i) * sizeof(d);
                memcpy(d, pixel, sizeof(d));
                float src[4] = {1, 1, 1, 1};
                float tint[] = {cr + i * drx, cg + i * dgx, cb + i * dbx, ca + i * dax};
                float weight = 1;
                if (R->fs == RV_FS_QC) {
                    fragment_input(R, 0, u0 + i * du0x, v0 + i * dv0x, pu0, pv0, d, src);
                    if (R->qcOp != RV_OP_IMG) {
                        float mask[4];
                        fragment_input(R, 1, u1 + i * du1x, v1 + i * dv1x, pu1, pv1, d, mask);
                        weight = R->qcOp == RV_OP_MUA ? mask[3] : 1 - mask[3];
                    }
                }
                for (int c = 0; c < 4; ++c) src[c] = (__fp16)(src[c] * tint[c]) * weight;
                add_extended(d, src, R->wmask);
                memcpy(pixel, d, sizeof(d));
            }
            continue;
        }
        if (R->sdfPath) {
            /* float SDF path (spec: rv_sdf_image, rv_sample_h4, rv_sdf_union, rv_dkf) */
            float sw = 1.0f, sh = 1.0f;
            if (R->qcIn0 == RV_IN_SRC && R->t0.normalized) { sw = (float)R->t0.w; sh = (float)R->t0.h; }
            /* fwidth of the distance (unit-gradient field): half the L1 texcoord step per pixel */
            float fwS = 0.5f * (__builtin_fabsf(du0x) * sw + __builtin_fabsf(dv0x) * sh +
                                __builtin_fabsf(du0y) * sw + __builtin_fabsf(dv0y) * sh);
            for (int i = 0; i < n; ++i, u0 += du0x, v0 += dv0x) {
                int px = px0 + i;
                float sd[4];
                if (R->texFn == RV_TF_RIM && R->qcIn0 == RV_IN_REF) {
                    /* fwidth by forward differences along the pixel axes */
                    float d = rv_rect_field(u0, v0);
                    float dx = rv_rect_field(u0 + du0x, v0 + dv0x) - d;
                    float dy = rv_rect_field(u0 + du0y, v0 + dv0y) - d;
                    float cov = rv_sdf_rim(d, __builtin_fabsf(dx) + __builtin_fabsf(dy), R->hk[0], R->hk[1] != 0.0f);
                    if (cov <= 0.0f) continue;
                    float fi = (float)i;
                    uint32_t col = constColor ? solid : rv_color_bgra(cr + drx * fi, cg + dgx * fi, cb + dbx * fi, ca + dax * fi);
                    uint32_t k = (uint32_t)(cov * 256.0f + 0.5f);
                    uint32_t src = rv_mod_color(col, k, k, k, k);
                    uint32_t dpx = rv_dst_read(R, row, px, py);
                    uint32_t out = rv_blend(R, src, dpx);
                    if (R->wmask != 15u) out = rv_apply_wmask(R->wmask, out, dpx);
                    rv_dst_write(R, row, px, py, out);
                    continue;
                }
                rv_sdf_sample(R, u0, v0, sd);
                if (R->texFn == RV_TF_RIM) {
                    float fw = fwS; /* distance in texcoord units: unit gradient */
                    float cov = rv_sdf_rim(sd[0], fw, R->hk[0], R->hk[1] != 0.0f);
                    if (cov <= 0.0f) continue;
                    float fi = (float)i;
                    uint32_t col = constColor ? solid : rv_color_bgra(cr + drx * fi, cg + dgx * fi, cb + dbx * fi, ca + dax * fi);
                    uint32_t k = (uint32_t)(cov * 256.0f + 0.5f);
                    uint32_t src = rv_mod_color(col, k, k, k, k);
                    uint32_t dpx = rv_dst_read(R, row, px, py);
                    uint32_t out = rv_blend(R, src, dpx);
                    if (R->wmask != 15u) out = rv_apply_wmask(R->wmask, out, dpx);
                    rv_dst_write(R, row, px, py, out);
                    continue;
                }
                if (R->texFn == RV_TF_DFF) {
                    /* ShaderUtils::sdf_fill (generic 60, "Tdff"): u0 = hk[0..3], u1 (fill RGBA) = hk[4..7] */
                    float d = sd[0] + R->hk[0];
                    if (d > 1.0f) continue;
                    float fw = fwS < 1e-4f ? 1e-4f : (fwS > 1.0f ? 1.0f : fwS);
                    float cov = rv_satf(sd[3]) * rv_satf(-d / fw + 0.5f);
                    if (cov <= 0.0f) continue;
                    float c4[4] = { R->hk[4] * cov, R->hk[5] * cov, R->hk[6] * cov, R->hk[7] * cov };
                    uint32_t src = rv_pack_premul(c4);
                    uint32_t dpx = rv_dst_read(R, row, px, py);
                    uint32_t out = R->blendFn == RV_BF_VCM ? rv_vcm_sover(R, src, dpx)
                                 : R->blendFn == RV_BF_ADC ? add_channels(src, dpx)
                                 : R->blendFn == RV_BF_DRK ? rv_blend_drk(src, dpx) : rv_blend(R, src, dpx);
                    if (R->wmask != 15u) out = rv_apply_wmask(R->wmask, out, dpx);
                    rv_dst_write(R, row, px, py, out);
                    continue;
                }
                if (R->floatOut) {
                    uint16_t *hp = (uint16_t *)(row + (size_t)px * 8u);
                    float o[4] = { sd[0], sd[1], sd[2], sd[3] };
                    if (R->blendFn == RV_BF_SDFU) {
                        float d[4];
                        for (int c = 0; c < 4; ++c) d[c] = rv_half_to_float(hp[c]);
                        rv_sdf_union(sd, d, R->sdfK, o);
                    }
                    for (int c = 0; c < 4; ++c)
                        if (R->wmask & (8u >> c)) hp[c] = rv_float_to_half(o[c]);
                    continue;
                }
                float c4[4];
                if (!rv_dkf(R->hk, sd, fwS, c4)) continue; /* discard_fragment */
                uint32_t src = rv_pack_premul(c4);
                uint32_t dpx = rv_dst_read(R, row, px, py);
                uint32_t out = R->blendFn == RV_BF_VCM ? rv_vcm_sover(R, src, dpx) : rv_blend(R, src, dpx);
                if (R->wmask != 15u) out = rv_apply_wmask(R->wmask, out, dpx);
                rv_dst_write(R, row, px, py, out);
            }
            continue;
        }

        if (R->fs == RV_FS_COLOR && constColor && fastBgra) {
            uint32_t *d = (uint32_t *)row + px0;
            if (!R->blendOn || (solid >> 24) == 255u) {
                for (int i = 0; i < n; ++i) d[i] = solid;
            } else {
                for (int i = 0; i < n; ++i) d[i] = rv_blend(R, solid, d[i]);
            }
            continue;
        }
        if (t0Fast && whiteColor && fastBgra && (R->t0.pf == 80u || R->t0.pf == 81u)) {
            float s = R->t0.normalized ? u0 * (float)R->t0.w : u0;
            float t = R->t0.normalized ? v0 * (float)R->t0.h : v0;
            float fs = s - rv_floorf(s), ft = t - rv_floorf(t);
            int aligned = !R->t0.linear || (fs > 0.49f && fs < 0.51f && ft > 0.49f && ft < 0.51f);
            int tsx = (int)rv_floorf(s), tsy = (int)rv_floorf(t);
            if (aligned && tsy >= 0 && tsy < R->t0.h && tsx >= 0 && tsx + n <= R->t0.w &&
                (size_t)tsy * R->t0.pitch + (size_t)(tsx + n) * 4u <= R->t0.len) {
                const uint32_t *srow = (const uint32_t *)(R->t0.base + (size_t)tsy * R->t0.pitch) + tsx;
                uint32_t *d = (uint32_t *)row + px0;
                if (!R->blendOn) {
                    memcpy(d, srow, (size_t)n * 4u);
                } else if (rv_source_over(R)) {
                    for (int i = 0; i < n; ++i) {
                        uint32_t sp = srow[i];
                        if ((sp >> 24) == 255u) d[i] = sp;
                        else if (sp != 0u) d[i] = rv_blend(R, sp, d[i]);
                    }
                } else {
                    for (int i = 0; i < n; ++i) d[i] = rv_blend(R, srow[i], d[i]);
                }
                continue;
            }
        }
        for (int i = 0; i < n; ++i) {
            int px = px0 + i;
            uint32_t mr, mg, mb, ma;
            if (constColor) { mr = cmr; mg = cmg; mb = cmb; ma = cma; }
            else { mr = rv_q256(cr); mg = rv_q256(cg); mb = rv_q256(cb); ma = rv_q256(ca); }
            uint32_t src;
            uint32_t dpx = (R->blendOn || R->wmask != 15u || R->plusD || R->needDst) ? rv_dst_read(R, row, px, py) : 0u;
            switch (R->fs) {
                case RV_FS_COLOR:
                    src = constColor ? solid : rv_color_bgra(cr, cg, cb, ca);
                    break;
                case RV_FS_TEX:
                case RV_FS_TEX_ALPHA:
                    src = R->hasT0 ? rv_sample(&R->t0, u0, v0) : 0xffffffffu;
                    if (!(mr == 256u && mg == 256u && mb == 256u && ma == 256u)) src = rv_mod_color(src, mr, mg, mb, ma);
                    break;
                case RV_FS_TEX_MASK: {
                    src = R->hasT0 ? rv_sample(&R->t0, u0, v0) : 0xffffffffu;
                    uint32_t m = R->hasT1 ? (rv_sample(&R->t1, u1, v1) >> 24) : 255u;
                    uint32_t mm = m + (m >> 7); /* 0..256 */
                    src = rv_mod_color(src, (mr * mm) >> 8, (mg * mm) >> 8, (mb * mm) >> 8, (ma * mm) >> 8);
                    break;
                }
                case RV_FS_QC: {
                    if (R->texFn == RV_TF_CMA) {
                        /* UberShader "cma": (rgb * a, a) of the vertex colour */
                        src = rv_mod_color(0xffffffffu, (mr * ma) >> 8, (mg * ma) >> 8, (mb * ma) >> 8, ma);
                        break;
                    }
                    src = rv_qc_input(R, R->qcIn0, &R->t0, R->hasT0, u0, v0, pu0, pv0, 0, dpx);
                    if (R->texFn == RV_TF_SPL || R->texFn == RV_TF_S1A) {
                        /* UberShader tfn=11 ("spl") / 12: vertex colour * in0.a (or 1 - in0.a) */
                        uint32_t a0 = src >> 24;
                        if (R->texFn == RV_TF_S1A) a0 = 255u - a0;
                        uint32_t k = a0 + (a0 >> 7);
                        src = rv_mod_color(0xffffffffu, (mr * k) >> 8, (mg * k) >> 8, (mb * k) >> 8, (ma * k) >> 8);
                        break;
                    }
                    if (R->qcOp == RV_OP_LRP || R->qcOp == RV_OP_ADD) {
                        uint32_t s1 = rv_qc_input(R, R->qcIn1, &R->t1, R->hasT1, u1, v1, pu1, pv1, 1, dpx);
                        uint32_t o = 0u;
                        if (R->qcOp == RV_OP_LRP) {
                            /* UberShader tfn=7 ("lrp"): mix(in1, in0, colour.a) */
                            uint32_t w = ma > 256u ? 256u : ma, iw = 256u - w;
                            for (int sh = 0; sh < 32; sh += 8) {
                                uint32_t x = ((((s1 >> sh) & 255u) * iw + ((src >> sh) & 255u) * w + 128u) >> 8);
                                o |= (x > 255u ? 255u : x) << sh;
                            }
                        } else {
                            for (int sh = 0; sh < 32; sh += 8) {
                                uint32_t x = ((s1 >> sh) & 255u) + ((src >> sh) & 255u);
                                o |= (x > 255u ? 255u : x) << sh;
                            }
                        }
                        src = o;
                    } else if (R->qcOp == RV_OP_PNC || R->qcOp == RV_OP_BDS || R->qcOp == RV_OP_BVC) {
                        uint32_t s1 = rv_qc_input(R, R->qcIn1, &R->t1, R->hasT1, u1, v1, pu1, pv1, 1, dpx);
                        uint32_t a0 = src >> 24;
                        if (R->qcOp == RV_OP_PNC) {
                            /* colour * in0.a * (1 - in1.a) */
                            uint32_t k = (a0 * (255u - (s1 >> 24)) + 127u) / 255u, kk = k + (k >> 7);
                            src = rv_mod_color(0xffffffffu, (mr * kk) >> 8, (mg * kk) >> 8, (mb * kk) >> 8, (ma * kk) >> 8);
                        } else if (R->qcOp == RV_OP_BDS) {
                            /* mix(in1, dest, in0.a) */
                            uint32_t o = 0u;
                            for (int sh = 0; sh < 32; sh += 8) {
                                uint32_t x = (((s1 >> sh) & 255u) * (255u - a0) + ((dpx >> sh) & 255u) * a0 + 127u) / 255u;
                                o |= x << sh;
                            }
                            src = o;
                        } else {
                            /* vibrant_color_matrix(in0, in1): recolour in1, weighted by in0.a * colour.a */
                            uint32_t w = (a0 * (ma > 256u ? 256u : ma)) >> 8;
                            src = R->vcmValid ? rv_vcm(R, s1, w + (w >> 7)) : rv_mod_color(s1, 51u, 51u, 51u, 51u);
                        }
                    } else if (R->qcOp == RV_OP_MUA || R->qcOp == RV_OP_M1A) {
                        uint32_t m = rv_qc_input(R, R->qcIn1, &R->t1, R->hasT1, u1, v1, pu1, pv1, 1, dpx) >> 24;
                        if (R->qcOp == RV_OP_M1A) m = 255u - m;
                        uint32_t mm = m + (m >> 7);
                        src = rv_mod_color(src, (mr * mm) >> 8, (mg * mm) >> 8, (mb * mm) >> 8, (ma * mm) >> 8);
                    } else if (R->qcOp == RV_OP_VCM) {
                        /* UberShader vibrant_color_matrix(image, dest): the matrix recolours the destination
                         * (backdrop), weighted by the stage alpha; no usable matrix: faint source instead */
                        if (R->vcmValid) {
                            uint32_t sa = ((src >> 24) * (ma > 256u ? 256u : ma)) >> 8;
                            src = rv_vcm(R, dpx, sa + (sa >> 7));
                        } else src = rv_mod_color(src, 51u, 51u, 51u, 51u);
                    } else if (R->texFn) {
                        /* second operand of mpc: the stage-1 image; with a single image the IR
                         * passes the (absent) stage-1 result, i.e. 0 - so mpc fades in0 per component */
                        uint32_t other = (R->texFn == RV_TF_MIX && R->qcIn1 != RV_IN_NONE)
                            ? rv_qc_input(R, R->qcIn1, &R->t1, R->hasT1, u1, v1, pu1, pv1, 1, dpx) : 0u;
                        src = rv_texfn(R, src, ma, other);
                    } else if (!(mr == 256u && mg == 256u && mb == 256u && ma == 256u)) {
                        src = rv_mod_color(src, mr, mg, mb, ma);
                    }
                    break;
                }
                case RV_FS_SHADOW_ALPHA:
                    src = R->hasT0 ? (rv_sample(&R->t0, u0, v0) & 0xff000000u) : 0xff000000u;
                    break;
                case RV_FS_VBLUR:
                    src = rv_vblur_pixel(R, u0, v0, u1, v1);
                    break;
                case RV_FS_BLUR:
                    src = rv_blur_pixel(R, u0, v0);
                    break;
                case RV_FS_GLASS: {
                    /* frosted platter: light tint inside the rounded rect, brighter 1px rim */
                    float cov = 1.0f, rim = 0.0f;
                    if (R->glassOk) {
                        float ax = u0 < 0 ? -u0 : u0, ay = v0 < 0 ? -v0 : v0;
                        float qx = ax - (R->glassHx - R->glassR), qy = ay - (R->glassHy - R->glassR);
                        float ox = qx > 0 ? qx : 0, oy = qy > 0 ? qy : 0;
                        float in = qx > qy ? qx : qy; if (in > 0) in = 0;
                        float d = __builtin_sqrtf(ox * ox + oy * oy) + in - R->glassR;
                        float aa = pu0 > pv0 ? pu0 : pv0; if (aa < 1e-3f) aa = 1e-3f;
                        cov = 0.5f - d / aa; cov = cov < 0 ? 0 : (cov > 1 ? 1 : cov);
                        float e = (d / aa + 1.0f); e = e < 0 ? -e : e;
                        rim = 1.0f - e; rim = rim < 0 ? 0 : rim;
                    }
                    float a = (0.16f + 0.30f * rim) * cov;
                    uint32_t q = (uint32_t)(a * 255.0f + 0.5f);
                    src = q | (q << 8) | (q << 16) | (q << 24);
                    break;
                }
                case RV_FS_GLASS_TEX: {
                    /* Texture-backed Liquid Glass (glass_background_* with variable_blur_vert_lph):
                     * t1 = RGBA16F SDF texture (.r = signed distance, .a = mask), t0 = blurred backdrop.
                     * Applies GlassBackgroundUniforms face_cm0..2 (@80..103), face_opacity (@182), and
                     * optional GlassBackgroundUniformsExt max_luma_complement (@16) per AIR IR. */
                    float sd[4] = { 100.0f, 0.0f, 0.0f, 0.0f };
                    if (R->hasT1) {
                        if (R->t1.pf == 115u || R->t1.pf == 113u || R->t1.pf == 114u) rv_sample_h4(&R->t1, u1, v1, sd);
                        else {
                            uint32_t p = rv_sample(&R->t1, u1, v1);
                            sd[0] = (float)((p >> 16) & 255u) * (1.0f / 255.0f);
                            sd[3] = (float)(p >> 24) * (1.0f / 255.0f);
                        }
                    }
                    float sx = pu1 * (float)R->t1.w, sy = pv1 * (float)R->t1.h;
                    float aa = sx > sy ? sx : sy; if (aa < 0.5f) aa = 0.5f;
                    float cov = rv_satf(0.5f - sd[0] / aa) * rv_satf(sd[3]);
                    if (cov <= 0.0f) { src = 0u; break; }
                    float e = sd[0] / aa + 1.0f; if (e < 0.0f) e = -e;
                    float rim = rv_satf(1.0f - e);
                    if (R->hasT0 && R->t0.w > 0 && R->t0.h > 0) {
                        float du = 1.5f / (float)R->t0.w, dv = 1.5f / (float)R->t0.h;
                        uint32_t c0 = rv_sample(&R->t0, u0, v0);
                        uint32_t c1 = rv_sample(&R->t0, u0 - du, v0 - dv);
                        uint32_t c2 = rv_sample(&R->t0, u0 + du, v0 - dv);
                        uint32_t c3 = rv_sample(&R->t0, u0 - du, v0 + dv);
                        uint32_t c4 = rv_sample(&R->t0, u0 + du, v0 + dv);
                        float r = (0.4f * ((c0 >> 16) & 255u) + 0.15f * (((c1 >> 16) & 255u) + ((c2 >> 16) & 255u) + ((c3 >> 16) & 255u) + ((c4 >> 16) & 255u))) * (1.0f / 255.0f);
                        float g = (0.4f * ((c0 >>  8) & 255u) + 0.15f * (((c1 >>  8) & 255u) + ((c2 >>  8) & 255u) + ((c3 >>  8) & 255u) + ((c4 >>  8) & 255u))) * (1.0f / 255.0f);
                        float b = (0.4f * ( c0        & 255u) + 0.15f * (( c1        & 255u) + ( c2        & 255u) + ( c3        & 255u) + ( c4        & 255u))) * (1.0f / 255.0f);
                        float a0 = (0.4f * (c0 >> 24) + 0.15f * ((c1 >> 24) + (c2 >> 24) + (c3 >> 24) + (c4 >> 24))) * (1.0f / 255.0f);
                        if (a0 > 1e-4f && a0 < 0.999f) { float inv = 1.0f / a0; r *= inv; g *= inv; b *= inv; }
                        if (R->glassCmOk) {
                            float cr = r, cg = g, cb = b;
                            if (R->glassMlc > 0.0f) {
                                float luma = 0.212646f * r + 0.715332f * g + 0.0722046f * b;
                                float s = rv_satf(1.0f - luma * R->glassMlc);
                                float k = 1.0f + 0.300049f * (1.0f - s);
                                float sl = s * luma;
                                cr = sl + (s * r - sl) * k;
                                cg = sl + (s * g - sl) * k;
                                cb = sl + (s * b - sl) * k;
                            }
                            if (R->glassOp > 0.0f) {
                                const float *cm = R->glassCm;
                                float mr = cm[0] * cr + cm[1] * cg + cm[2] * cb + cm[3];
                                float mg = cm[4] * cr + cm[5] * cg + cm[6] * cb + cm[7];
                                float mb = cm[8] * cr + cm[9] * cg + cm[10] * cb + cm[11];
                                r += (mr - r) * R->glassOp;
                                g += (mg - g) * R->glassOp;
                                b += (mb - b) * R->glassOp;
                            }
                            float rimLift = 0.22f * rim;
                            float out[4] = {
                                rv_satf(r + (1.0f - r) * rimLift) * cov,
                                rv_satf(g + (1.0f - g) * rimLift) * cov,
                                rv_satf(b + (1.0f - b) * rimLift) * cov,
                                cov
                            };
                            src = rv_pack_premul(out);
                        } else {
                            float frost = 0.12f + 0.25f * rim;
                            float out[4] = { (r + (1.0f - r) * frost) * cov, (g + (1.0f - g) * frost) * cov, (b + (1.0f - b) * frost) * cov, cov };
                            src = rv_pack_premul(out);
                        }
                    } else if (R->glassCmOk && R->glassOp > 0.0f) {
                        float r = rv_satf(R->glassCm[3]), g = rv_satf(R->glassCm[7]), b = rv_satf(R->glassCm[11]);
                        float rimLift = 0.25f * rim;
                        float a = cov * (R->glassOp > 0.35f ? R->glassOp : 0.35f);
                        float out[4] = {
                            rv_satf(r + (1.0f - r) * rimLift) * a,
                            rv_satf(g + (1.0f - g) * rimLift) * a,
                            rv_satf(b + (1.0f - b) * rimLift) * a,
                            a
                        };
                        src = rv_pack_premul(out);
                    } else {
                        float a = (0.16f + 0.30f * rim) * cov;
                        uint32_t q = (uint32_t)(a * 255.0f + 0.5f);
                        src = q | (q << 8) | (q << 16) | (q << 24);
                    }
                    break;
                }
                default:
                    src = 0u;
                    break;
            }
            uint32_t out = R->blendFn == RV_BF_VCM ? rv_vcm_sover(R, src, dpx)
                         : R->blendFn == RV_BF_CDG ? rv_blend_cdg(src, dpx)
                         : R->blendFn == RV_BF_DRK ? rv_blend_drk(src, dpx)
                         : R->blendFn == RV_BF_ADC ? add_channels(src, dpx)
                         : R->plusD ? rv_blend_plusd(src, dpx) : rv_blend(R, src, dpx);
            if (R->wmask != 15u) out = rv_apply_wmask(R->wmask, out, dpx);
            rv_dst_write(R, row, px, py, out);
            u0 += du0x; v0 += dv0x; u1 += du1x; v1 += dv1x;
            if (!constColor) { cr += drx; cg += dgx; cb += dbx; ca += dax; }
        }
    }
}

/* ---- rv_* diagnostics: /private/tmp/pectin_composite.log (WindowServer only, capped) ---- */
extern uint64_t mach_absolute_time(void);
/* struct PectinTimebase, mach_timebase_info: declared with rv_host_seconds() */
static int gRvLogFd = -1;
static int gRvLogLines = 0;
/* Tracing: env PECTIN_COMPOSITE_TRACE, or the file /private/tmp/pectin_trace (re-checked every 64 calls,
 * so it can be toggled while WindowServer runs). */
/* Live A/B switches in diagnostic builds, read from /private/tmp/pectin_off.
 * Each named feature falls back to its old behaviour (skip the draw / do not run the kernel). */
extern long read(int, void *, unsigned long);
static int rv_contains(const char *s, const char *sub);
/* Refresh at most twice a second, independent of draw frequency. */
static const char *rv_off_buf(void) {
    if (!PECTIN_GRAPHICS_DIAGNOSTICS) return "";
    static char sBuf[256]; static uint64_t sNext = 0;
    const uint64_t now = rv_uptime_ns();
    if (now >= sNext) {
        sNext = now + 500000000ull;
        char b[256];
        memset(b, 0, sizeof(b));   /* NUL past the words: a draw reading sBuf mid-copy stays inside it */
        int fd = open("/private/tmp/pectin_off", 0);
        if (fd >= 0) { long n = read(fd, b, sizeof(b) - 1); b[n > 0 ? n : 0] = 0; close(fd); }
        memcpy(sBuf, b, sizeof(sBuf));
    }
    return sBuf;
}
static int rv_off(const char *word) {
    const char *b = rv_off_buf();
    return b[0] && rv_contains(b, word);
}
/* Match whole words so wsairall does not also enable wsair. */
static int rv_off_word(const char *word) {
    const char *b = rv_off_buf();
    const size_t n = strlen(word);
    for (const char *q = b; *q; ++q) {
        if (q != b && q[-1] != ' ' && q[-1] != '\t' && q[-1] != '\n' && q[-1] != ',') continue;
        size_t i = 0;
        while (i < n && q[i] == word[i]) ++i;
        if (i < n) continue;
        const char e = q[n];
        if (!e || e == ' ' || e == '\t' || e == '\n' || e == '\r' || e == ',') return 1;
    }
    return 0;
}
static int gRvCsLogs = 0, gRvCsU = 0;   /* compute log caps (reset when tracing is switched on) */
static int gRvCsBackdropLogs = 0;
extern int ftruncate(int, long long);
extern long long lseek(int, long long, int);
static int traceBlur, traceShapes;
static uint64_t lastBlurTarget;
static int rv_trace_on(void) {
    static int sEnv = -1, sFile = 0;
    static unsigned sTick;
    if (sEnv < 0) sEnv = getenv("PECTIN_COMPOSITE_TRACE") ? 1 : 0;
    if (sEnv) return 1;
    if (!PECTIN_GRAPHICS_DIAGNOSTICS) return 0;
    if ((sTick++ & 511) == 0) {
        int fd = open("/private/tmp/pectin_trace", 4 /* O_NONBLOCK */);
        int was = sFile;
        int wasBlur = traceBlur, wasShapes = traceShapes;
        sFile = fd >= 0;
        traceBlur = traceShapes = 0;
        if (fd >= 0) {
            char mode[7];
            long length = read(fd, mode, sizeof(mode));
            traceBlur = pectin_blur_request(mode, length);
            traceShapes = pectin_shape_request(mode, length);
            close(fd);
        }
        if (wasBlur != traceBlur) lastBlurTarget = 0;
        if (sFile && (!was || wasBlur != traceBlur || wasShapes != traceShapes) && gRvLogFd >= 0) {
            (void)ftruncate(gRvLogFd, 0); (void)lseek(gRvLogFd, 0, 0); gRvLogLines = 0;
            gRvCsLogs = 0; gRvCsU = 0; gRvCsBackdropLogs = 0;
        }
    }
    return sFile && !traceBlur && !traceShapes;
}
#define RV_LOG(fmt, ...) do { \
    if (gIsWindowServer && gRvLogLines < 2500) { \
        if (gRvLogFd < 0) gRvLogFd = open("/private/tmp/pectin_composite.log", 0x0601, 0644); \
        if (gRvLogFd >= 0) { \
            char _rvb[640]; \
            int _rvn = snprintf(_rvb, sizeof(_rvb), fmt "\n", ##__VA_ARGS__); \
            if (_rvn > 0) { \
                if ((size_t)_rvn > sizeof(_rvb) - 1) _rvn = (int)(sizeof(_rvb) - 1); \
                ++gRvLogLines; \
                (void)write(gRvLogFd, _rvb, (size_t)_rvn); \
            } \
        } \
    } \
} while (0)
static int gRvForceLegacy = -1; /* -1 = not decided yet (env), 1 = legacy heuristic compositor */
/* Texture memory last written by a QuartzCore compute kernel we do not execute (keyed by contents
 * pointer, so texture views of the same storage match). */
static const void *gRvCsDirty[24];
static int rv_cs_dirty(const void *p) {
    if (!p) return 0;
    for (int i = 0; i < 24; ++i) if (gRvCsDirty[i] == p) return 1;
    return 0;
}
static void rv_cs_mark(const void *p, int dirty) {
    if (!p) return;
    int freeSlot = -1;
    for (int i = 0; i < 24; ++i) {
        if (gRvCsDirty[i] == p) { if (!dirty) gRvCsDirty[i] = NULL; return; }
        if (!gRvCsDirty[i] && freeSlot < 0) freeSlot = i;
    }
    if (dirty) {
        if (freeSlot < 0) { for (int i = 0; i < 23; ++i) gRvCsDirty[i] = gRvCsDirty[i + 1]; freeSlot = 23; }
        gRvCsDirty[freeSlot] = p;
    }
}
static uint32_t gRvStatDraws = 0, gRvStatSkips = 0, gRvStatLegacy = 0, gRvStatTris = 0;
static uint64_t gRvStatPixels = 0, gRvStatTicks = 0;
/* Per-present histogram of skipped pipelines (diagnostics: which effects are missing on screen). */
typedef struct { const void *pso; char name[40]; uint32_t n; uint16_t w, h; } RvSkipEnt;
static RvSkipEnt gRvSkipTab[12];
static int gRvSkipCount = 0;
static void rv_note_skip(const void *pso, const char *name, NSUInteger w, NSUInteger h) {
    for (int i = 0; i < gRvSkipCount; ++i)
        if (gRvSkipTab[i].pso == pso) { ++gRvSkipTab[i].n; return; }
    if (gRvSkipCount >= 12) return;
    RvSkipEnt *e = &gRvSkipTab[gRvSkipCount++];
    e->pso = pso; e->n = 1; e->w = (uint16_t)w; e->h = (uint16_t)h;
    size_t k = 0;
    if (name) for (; name[k] && k < sizeof(e->name) - 1; ++k) e->name[k] = name[k];
    e->name[k] = 0;
}

static int rv_contains(const char *s, const char *sub) {
    if (!s || !sub) return 0;
    size_t n = strlen(sub);
    for (; *s; ++s) {
        size_t i = 0;
        while (i < n && s[i] && s[i] == sub[i]) ++i;
        if (i == n) return 1;
    }
    return 0;
}
static int rv_ends_with(const char *s, const char *suf) {
    size_t a = strlen(s), b = strlen(suf);
    return a >= b && strcmp(s + a - b, suf) == 0;
}

static const char *rv_vs_name(int vs) {
    switch (vs) {
        case RV_VS_QC_SPC: return "qc-spc"; case RV_VS_QC_GEN: return "qc-gen"; case RV_VS_SL_TEX: return "sl-tex";
        case RV_VS_SL_COLOR: return "sl-color"; case RV_VS_VD_GENERIC: return "vd"; case RV_VS_SKIP: return "skip";
        default: return "legacy";
    }
}
static const char *rv_fs_name(int fs) {
    switch (fs) {
        case RV_FS_COLOR: return "color"; case RV_FS_TEX: return "tex"; case RV_FS_TEX_ALPHA: return "tex-alpha";
        case RV_FS_TEX_MASK: return "tex-mask"; case RV_FS_SHADOW_ALPHA: return "shadow-alpha"; case RV_FS_GENERIC: return "generic";
        case RV_FS_QC: return "qc-stage"; case RV_FS_GLASS: return "glass"; case RV_FS_GLASS_TEX: return "glass-tex"; case RV_FS_VBLUR: return "vblur";
        case RV_FS_BLUR: return "blur";
        default: return "skip";
    }
}

/* QuartzCore fragment names are a sequence of capitalised tokens before the first '_' (the inputs):
 *   T<op>   texture stage (must be first), A<n> / S<n> modifiers, X<flags> terminal output stage
 *   ("Xhfc", "Xhfcn", "Xhfcx", "Xghfc" = generic uber shader).
 *   B<mode> selects one framebuffer operation.
 * Returns 0 for an unknown stage, 1 for specialized and 2 for generic. */
static int rv_qc_frag_grammar(const char *fn, int *hasT, int *blend) {
    *hasT = 0;
    *blend = RV_BF_NONE;
    if (!fn || fn[0] < 'A' || fn[0] > 'Z') return 0;
    const char *q = fn;
    int first = 1, sawX = 0, generic = 0;
    while (*q && *q != '_') {
        if (*q < 'A' || *q > 'Z') return 0;
        const char *t = q + 1;
        while (*t && *t != '_' && !(*t >= 'A' && *t <= 'Z')) ++t;
        size_t len = (size_t)(t - q);
        if (sawX) return 0; /* nothing may follow the output stage */
        if (q[0] == 'T' && first && len == 4) {
            *hasT = 1;
        } else if ((q[0] == 'A' || q[0] == 'S') && len == 2 && q[1] >= '0' && q[1] <= '9') {
            /* modifiers */
        } else if (q[0] == 'L' && len == 3 && q[1] >= 'a' && q[1] <= 'z' && q[2] >= 'a' && q[2] <= 'z') {
            /* vertex-layout modifier (e.g. "Lln" in "TcmaLlnXhfc") */
        } else if (q[0] == 'B' && len == 4 && !*blend) {
            *blend = fragment_blend_token(q);
            if (!*blend || (first && *blend == RV_BF_SDFU)) return 0;
        } else if (q[0] == 'X' && len >= 2) {
            sawX = 1;
            if (q[1] == 'g') generic = 1;
        } else {
            return 0;
        }
        first = 0;
        q = t;
    }
    if (!sawX) return 0;
    return generic ? 2 : 1;
}

/* Classify a pipeline from its (specialised) shader names. QuartzCore fragment names encode the
 * uber-shader configuration: "T<op>" texture stage (img = image, cim = colour*image, mua = image *
 * mask alpha), "_I<in>" texture inputs ("alp" = alpha-only), "Xg..." = generic (config-buffer) shader,
 * no "T" = vertex colour only. Effects we cannot reproduce (glass, backdrop blur, rims) are skipped. */
static void pectin_rv_classify(PectinV3DRenderPipelineState *pso) {
    const char *vn = pso->_vertName ? [pso->_vertName UTF8String] : NULL;
    const char *fn = pso->_fragName ? [pso->_fragName UTF8String] : NULL;
    if (!vn) vn = "";
    if (!fn) fn = "";
    static int sNoGlass = -1, sNoBvcm = -1, sVcmAsImg = -1;
    if (sNoGlass < 0) {
        sNoGlass = getenv("PECTIN_NO_GLASS_TINT") ? 1 : 0;
        sNoBvcm = getenv("PECTIN_NO_BVCM") ? 1 : 0;
        sVcmAsImg = getenv("PECTIN_VCM_AS_IMG") ? 1 : 0;
    }
    int vs = RV_VS_UNKNOWN, fs = RV_FS_SKIP;
    int qc = 0, qcHasT = 0, qcBlend = RV_BF_NONE;
    int fragment = rv_qc_frag_grammar(fn, &qcHasT, &qcBlend);
    if (pectin_has_prefix(vn, "Vfx") || pectin_has_prefix(vn, "fixed_vert_")) {
        vs = pso->_rvVdValid ? RV_VS_QC_SPC : RV_VS_QC_GEN;
        qc = 1;
        pso->_rvTexMatrix = (vn[0] == 'V' && vn[3] == 'U') ? 1 : 0;
    } else if (strcmp(vn, "SimpleColorVertex") == 0) {
        vs = pso->_rvVdValid ? RV_VS_SL_COLOR : RV_VS_UNKNOWN;
    } else if ((pectin_has_prefix(vn, "Simple") || pectin_has_prefix(vn, "Uber") || pectin_has_prefix(vn, "Blur") ||
                pectin_has_prefix(vn, "StyledDebug")) && rv_ends_with(vn, "Vertex")) {
        vs = pso->_rvVdValid ? RV_VS_SL_TEX : RV_VS_UNKNOWN;
    } else if (strcmp(vn, "variable_blur_vert_lph") == 0 && strcmp(fn, "variable_blur_frag_lph") == 0 && pso->_rvVdValid) {
        /* material blur: tc0 = source (mip texture, slot 3), tc1 = blur-radius mask (slot 4);
         * variable_blur_vert_lph transforms BOTH tc0 and tc1 by float4 texmat[2] at buffer(3). */
        vs = RV_VS_QC_SPC;
        qc = 1;
        pso->_rvTexMatrix = 1;
    } else if ((strcmp(vn, "downsample_blur_vert_lph") == 0 || strcmp(vn, "downsample_blur_vert_lpf") == 0) && pso->_rvVdValid &&
               (strcmp(fn, "downsample_4_frag_lph") == 0 || strcmp(fn, "downsample_6_frag_lph") == 0 ||
                strcmp(fn, "downsample_8_frag_lph") == 0 || strcmp(fn, "single_pass_blur_3_lph") == 0 ||
                strcmp(fn, "downsample_blur_2_frag_lph") == 0 || strcmp(fn, "downsample_blur_4_frag_lph") == 0)) {
        /* multi-tap blur / downsample fragment pass: MVP @2, texmat0 @3, DownsampleBlurUniforms/NarrowBlurUniforms @1 */
        vs = RV_VS_QC_SPC;
        qc = 1;
        pso->_rvTexMatrix = 1;
        /* tap layouts of the real shaders (QuartzCore AIR): see RV_BLUR_* */
        pso->_rvBlurTaps = 1;
        if (strcmp(fn, "single_pass_blur_3_lph") == 0) pso->_rvBlurKind = RV_BLUR_NARROW3;
        else if (strcmp(fn, "downsample_6_frag_lph") == 0) pso->_rvBlurKind = RV_BLUR_DS6;
        else if (strcmp(fn, "downsample_8_frag_lph") == 0) pso->_rvBlurKind = RV_BLUR_DS8;
        else if (strcmp(fn, "downsample_blur_2_frag_lph") == 0) pso->_rvBlurKind = RV_BLUR_DSB2;
        else if (strcmp(fn, "downsample_blur_4_frag_lph") == 0) pso->_rvBlurKind = RV_BLUR_DSB4;
        else pso->_rvBlurKind = RV_BLUR_DS4;
    } else if ((strcmp(vn, "sdf_filter_vert_lph") == 0 || strcmp(vn, "variable_blur_vert_lph") == 0) &&
               pectin_has_prefix(fn, "glass_background") && pso->_rvVdValid && !sNoGlass) {
        /* Liquid Glass platter (Dock, tooltips, menu bar, popovers):
         * - sdf_filter_vert_lph + glass_background_sdf_*: analytic rounded-rect SDF (tc0 = shape coords, tm=0).
         * - variable_blur_vert_lph + glass_background_*: texture-backed SDF in t1 + backdrop in t0 (tm=1). */
        int isSdfVert = (strcmp(vn, "sdf_filter_vert_lph") == 0);
        vs = RV_VS_QC_SPC;
        qc = 1;
        pso->_rvTexMatrix = isSdfVert ? 0 : 1;
        pso->_rvGlassTint = isSdfVert ? 2 : 3;
    } else if (rv_contains(vn, "_vert") || pectin_has_prefix(vn, "read_surf")) {
        /* No built-in renderer. WindowServer runs the installed functions via AIR. */
        vs = RV_VS_SKIP;
        qc = 1;
    } else if (pso->_rvVdValid) {
        vs = RV_VS_VD_GENERIC;
    }
    if (vs == RV_VS_UNKNOWN || vs == RV_VS_SKIP) {
        fs = RV_FS_SKIP;
    } else if (qc) {
        if (pso->_rvBlurTaps != 0) {
            fs = RV_FS_BLUR;
        } else if (strcmp(fn, "variable_blur_frag_lph") == 0) {
            fs = RV_FS_VBLUR;
        } else if (pectin_has_prefix(fn, "glass_") && rv_contains(fn, "background") && !sNoGlass) {
            /* Analytic SDF glass -> RV_FS_GLASS; texture-backed SDF glass -> RV_FS_GLASS_TEX. */
            fs = (pso->_rvGlassTint == 3) ? RV_FS_GLASS_TEX : (pso->_rvGlassTint == 2) ? RV_FS_GLASS : RV_FS_COLOR;
            if (!pso->_rvGlassTint) pso->_rvGlassTint = 1;
        } else if (pectin_has_prefix(fn, "glass_") || fn[0] == 'K') {
            fs = RV_FS_SKIP;
        } else if (!pectin_has_prefix(fn, "fixed_frag_") && !fragment) {
            fs = RV_FS_SKIP;
        } else if (fn[0] == 'T' && fn[1] && fn[2] && fn[3]) {
            char op[4] = { fn[1], fn[2], fn[3], 0 };
            int nIn = 0, bad = 0, ins[2] = { RV_IN_NONE, RV_IN_NONE };
            for (const char *q = fn; *q; ++q) {
                if (q[0] == '_' && q[1] == 'I') {
                    const char *r = q + 2;
                    size_t k = 0;
                    while (r[k] && r[k] != '_') ++k;
                    int code = RV_IN_NONE;
                    /* "<in>" or "<in><modifiers>" (e.g. "srcM1", "srcCcl" = clamp to the source rect):
                     * modifiers start upper-case; most only refine sampling and are ignored. "N3O..." is the
                     * image's colour program: _rvDraw takes it from the function constants (videocolor) */
                    int modOk = (k >= 3) && (k == 3 || (r[3] >= 'A' && r[3] <= 'Z'));
                    if (modOk) code = rv_input_for_name(r);
                    if (code == RV_IN_NONE) bad = 1;
                    if (nIn < 2) ins[nIn] = code;
                    ++nIn;
                }
            }
            int qop = 0;
            if (!strcmp(op, "img")) { qop = RV_OP_IMG; pso->_rvIgnoreColor = 1; }
            else if (!strcmp(op, "cim")) qop = RV_OP_IMG;
            /* "vcm" = vibrant colour matrix of the source: approximated by the source itself */
            else if (!strcmp(op, "vcm")) qop = sVcmAsImg ? RV_OP_IMG : RV_OP_VCM;
            else if (!strcmp(op, "mua")) qop = RV_OP_MUA;
            else if (!strcmp(op, "m1a")) qop = RV_OP_M1A;
            else if (!strcmp(op, "lrp")) qop = RV_OP_LRP;
            else if (!strcmp(op, "add")) qop = RV_OP_ADD;
            else if (!strcmp(op, "mpc")) { qop = RV_OP_IMG; pso->_rvTexFn = RV_TF_MIX; }  /* per-component mix */
            else if (!strcmp(op, "crv")) { qop = RV_OP_IMG; pso->_rvTexFn = RV_TF_LUMC; } /* luminance curve */
            else if (!strcmp(op, "c4p")) { qop = RV_OP_IMG; pso->_rvTexFn = RV_TF_CM4; pso->_rvIgnoreColor = 1; }
            else if (!strcmp(op, "c3s")) { qop = RV_OP_IMG; pso->_rvTexFn = RV_TF_CM3; }  /* 3x3 colour matrix + bias */
            else if (!strcmp(op, "c33")) { qop = RV_OP_IMG; pso->_rvTexFn = RV_TF_CM3NB; pso->_rvIgnoreColor = 1; } /* 3x3 colour matrix, no bias */
            else if (!strcmp(op, "sdr")) { qop = RV_OP_IMG; pso->_rvTexFn = RV_TF_GAIN; } /* rgb gain (IR 103) */
            else if (!strcmp(op, "pnc")) qop = RV_OP_PNC;
            else if (!strcmp(op, "bds")) qop = RV_OP_BDS;
            else if (!strcmp(op, "bvc")) qop = RV_OP_BVC;
            else if (!strcmp(op, "dkf")) { qop = RV_OP_IMG; pso->_rvTexFn = RV_TF_DKF; } /* glass rim highlight */
            else if (!strcmp(op, "dff")) { qop = RV_OP_IMG; pso->_rvTexFn = RV_TF_DFF; } /* sdf_fill solid fill */
            else if (!strcmp(op, "rim")) { qop = RV_OP_IMG; pso->_rvTexFn = RV_TF_RIM; } /* sdf_rim band */
            else if (!strcmp(op, "cma")) { qop = RV_OP_IMG; pso->_rvTexFn = RV_TF_CMA; } /* premultiplied colour */
            else if (!strcmp(op, "spl")) { qop = RV_OP_IMG; pso->_rvTexFn = RV_TF_SPL; } /* colour * in0.a */
            if (pso->_rvTexFn == RV_TF_CMA && nIn == 0 && !bad) { nIn = 1; ins[0] = RV_IN_WHT; }
            if (nIn == 0 || bad || !qop || nIn > 2 || (qop != RV_OP_IMG && qop != RV_OP_VCM && nIn != 2)) {
                fs = RV_FS_SKIP; /* procedural/effect stage we do not reproduce */
            } else {
                pso->_rvQcOp = qop; pso->_rvQcIn0 = ins[0]; pso->_rvQcIn1 = ins[1];
                pso->_rvPlusD = qcBlend == RV_BF_PLUSD;
                pso->_rvBlendFn = pso->_rvPlusD ? RV_BF_NONE : qcBlend;
                /* "...Xhfcu": unclamped float output (SDF textures) */
                pso->_rvFloatOut = rv_contains(fn, "Xhfcu") ? 1 : 0;
                if (qcBlend) fs = RV_FS_QC;
                else if (qop == RV_OP_VCM) fs = RV_FS_QC;
                else if (pso->_rvTexFn) fs = RV_FS_QC;
                else if (qop == RV_OP_IMG && nIn == 1 && ins[0] == RV_IN_SRC) fs = RV_FS_TEX;
                else if (qop == RV_OP_IMG && nIn == 1 && ins[0] == RV_IN_ALP) fs = RV_FS_TEX_ALPHA;
                else fs = RV_FS_QC;
            }
        } else if (pectin_has_prefix(fn, "fixed_frag_") || fragment == 2) {
            fs = RV_FS_GENERIC;
        } else if (!qcHasT && !(qcBlend == RV_BF_VCM && sNoBvcm)) {
            pso->_rvPlusD = qcBlend == RV_BF_PLUSD;
            pso->_rvBlendFn = pso->_rvPlusD ? RV_BF_NONE : qcBlend;
            fs = RV_FS_COLOR;
            if (qcBlend && qcBlend != RV_BF_VCM) {
                fs = RV_FS_QC;
                pso->_rvQcOp = RV_OP_IMG;
                pso->_rvQcIn0 = RV_IN_WHT;
            }
        } else {
            fs = RV_FS_SKIP;
        }
    } else {
        if (strcmp(fn, "SimpleColorFragment") == 0) fs = RV_FS_COLOR;
        else if (strcmp(fn, "AlphaTextureFragment") == 0) fs = RV_FS_SHADOW_ALPHA;
        else if (rv_contains(fn, "Shadow") || rv_contains(fn, "Blur") || rv_contains(fn, "Ripple") ||
                 pectin_has_prefix(fn, "InPlace") || rv_contains(fn, "YCbCr") || rv_contains(fn, "Debug") ||
                 rv_contains(fn, "Lanczos") || rv_contains(fn, "Lighting")) fs = RV_FS_SKIP;
        else if (rv_contains(fn, "Texture") || rv_contains(fn, "Composite") || rv_contains(fn, "Grayscale")) fs = RV_FS_TEX;
        else fs = (vs == RV_VS_SL_COLOR) ? RV_FS_COLOR : RV_FS_SKIP;
    }
    pso->_rvVs = vs;
    pso->_rvFs = fs;
    /* QuartzCore specialised fragment names: the output-stage token "X<flags>" carries 'u' when the
     * pipeline was built with unbounded_range (function constant 39; every RGBA16Float WindowServer target) */
    pso->_rvUnbounded = 0;
    for (const char *q = fn; *q && *q != '_'; ++q) {
        if (q[0] != 'X' || !(q[1] >= 'a' && q[1] <= 'z')) continue;
        for (const char *t = q + 1; *t >= 'a' && *t <= 'z'; ++t) if (*t == 'u') pso->_rvUnbounded = 1;
        break;
    }
}

static void pectin_rv_read_pipeline(PectinV3DRenderPipelineState *pso, id desc) {
    pso->_rvWriteMask = 15u;
    pso->_rvSrcRGB = 1u; pso->_rvDstRGB = 0u; pso->_rvSrcA = 1u; pso->_rvDstA = 0u;
    if (!desc) { pectin_rv_classify(pso); return; }
    if ([desc respondsToSelector:@selector(colorAttachments)]) {
        id atts = [desc colorAttachments];
        id a0 = atts ? [atts objectAtIndexedSubscript:0] : nil;
        if (a0) {
            if ([a0 respondsToSelector:@selector(isBlendingEnabled)]) pso->_rvBlend = [a0 isBlendingEnabled] ? 1 : 0;
            if ([a0 respondsToSelector:@selector(sourceRGBBlendFactor)]) pso->_rvSrcRGB = (uint8_t)[a0 sourceRGBBlendFactor];
            if ([a0 respondsToSelector:@selector(destinationRGBBlendFactor)]) pso->_rvDstRGB = (uint8_t)[a0 destinationRGBBlendFactor];
            if ([a0 respondsToSelector:@selector(rgbBlendOperation)]) pso->_rvOpRGB = (uint8_t)[a0 rgbBlendOperation];
            if ([a0 respondsToSelector:@selector(sourceAlphaBlendFactor)]) pso->_rvSrcA = (uint8_t)[a0 sourceAlphaBlendFactor];
            if ([a0 respondsToSelector:@selector(destinationAlphaBlendFactor)]) pso->_rvDstA = (uint8_t)[a0 destinationAlphaBlendFactor];
            if ([a0 respondsToSelector:@selector(alphaBlendOperation)]) pso->_rvOpA = (uint8_t)[a0 alphaBlendOperation];
            if ([a0 respondsToSelector:@selector(writeMask)]) pso->_rvWriteMask = (uint8_t)([a0 writeMask] & 15u);
            if ([a0 respondsToSelector:@selector(pixelFormat)]) pso->_rvColorPf = [a0 pixelFormat];
        }
    }
    if ([desc respondsToSelector:@selector(vertexDescriptor)]) {
        id vd = [desc vertexDescriptor];
        if (vd && [vd respondsToSelector:@selector(attributes)] && [vd respondsToSelector:@selector(layouts)]) {
            id attrs = [vd attributes];
            id lays = [vd layouts];
            int any = 0;
            for (int i = 0; i < 8 && attrs; ++i) {
                id a = [attrs objectAtIndexedSubscript:(NSUInteger)i];
                if (!a || ![a respondsToSelector:@selector(format)]) continue;
                NSUInteger f = [a format];
                NSUInteger b = [a bufferIndex];
                if (!f || f > 255u || b >= 16u) continue;
                pso->_rvAttrFmt[i] = (uint8_t)f;
                pso->_rvAttrBuf[i] = (uint8_t)b;
                pso->_rvAttrOff[i] = (uint16_t)([a offset] & 0xffffu);
                any = 1;
            }
            for (int i = 0; i < 8 && lays; ++i) {
                id l = [lays objectAtIndexedSubscript:(NSUInteger)i];
                if (!l || ![l respondsToSelector:@selector(stride)]) continue;
                pso->_rvStride[i] = (uint32_t)[l stride];
                pso->_rvStep[i] = (uint8_t)[l stepFunction];
            }
            pso->_rvVdValid = any;
        }
    }
    pectin_rv_classify(pso);
}

static void pectin_rv_log_pso(PectinV3DRenderPipelineState *pso) {
    if (!gIsWindowServer || pso->_rvLogged) return;
    pso->_rvLogged = 1;
    char vdTxt[160];
    int o = 0;
    vdTxt[0] = 0;
    for (int i = 0; i < 8 && o < (int)sizeof(vdTxt) - 24; ++i) {
        if (!pso->_rvAttrFmt[i]) continue;
        int n = snprintf(vdTxt + o, sizeof(vdTxt) - (size_t)o, " a%d=f%u@%u+%u", i, pso->_rvAttrFmt[i],
                         pso->_rvAttrBuf[i], pso->_rvAttrOff[i]);
        if (n > 0) o += n;
    }
    for (int i = 0; i < 8 && o < (int)sizeof(vdTxt) - 16; ++i) {
        if (!pso->_rvStride[i]) continue;
        int n = snprintf(vdTxt + o, sizeof(vdTxt) - (size_t)o, " L%d=%u", i, pso->_rvStride[i]);
        if (n > 0) o += n;
    }
    RV_LOG("pso %s/%s%s vf=%.40s ff=%.48s blend=%d(%u,%u,%u|%u,%u,%u) wm=%u pf=%lu tm=%d vd=[%s ]",
           rv_vs_name(pso->_rvVs), rv_fs_name(pso->_rvFs), pso->_rvGlassTint == 1 ? "(fixed-tint)" : "",
           pso->_vertName ? [pso->_vertName UTF8String] : "-", pso->_fragName ? [pso->_fragName UTF8String] : "-",
           pso->_rvBlend, pso->_rvSrcRGB, pso->_rvDstRGB, pso->_rvOpRGB, pso->_rvSrcA, pso->_rvDstA, pso->_rvOpA,
           pso->_rvWriteMask, (unsigned long)pso->_rvColorPf, pso->_rvTexMatrix, vdTxt);
    if (pso->_fcSet[0] | pso->_fcSet[1]) {
        char fcTxt[600];
        int q = 0;
        fcTxt[0] = 0;
        for (int i = 0; i < 128 && q < (int)sizeof(fcTxt) - 16; ++i) {
            if (!(pso->_fcSet[i >> 6] & (1ull << (i & 63)))) continue;
            int n = snprintf(fcTxt + q, sizeof(fcTxt) - (size_t)q, " %d=%u", i, pso->_fc[i]);
            if (n > 0) q += n;
        }
        RV_LOG("  fc%s", fcTxt);
    }
}

/* Asynchronous pipeline creation. Real Metal runs completion handlers later on its own thread;
 * QuartzCore relies on that (it falls back to a generic pipeline for the current draw and must
 * not be re-entered while it is encoding). Running the handler inline in the middle of
 * QuartzCore's draw setup corrupted its vertex-buffer state for the rest of the frame
 * (offline harness: MVP region overwritten, every later draw garbage). */
/* Freestanding equivalents of the SDK dispatch group and semaphore ABI. */
extern void *dispatch_semaphore_create(intptr_t);
extern long dispatch_semaphore_signal(void *);
extern long dispatch_semaphore_wait(void *, uint64_t);
extern void *dispatch_group_create(void);
extern long dispatch_group_wait(void *, uint64_t);
extern void dispatch_group_enter(void *);
extern void dispatch_group_leave(void *);
extern void dispatch_release(void *);
struct PectinAsyncPso { id dev; id desc; id handler; int kind; };
static void pectin_rv_async_pso_work(void *ctx) {
    struct PectinAsyncPso *a = (struct PectinAsyncPso *)ctx;
    NSError *err = nil;
    id pso = [a->dev newRenderPipelineStateWithDescriptor:a->desc error:&err];
    if (a->kind == 2) {
        pectin_invoke_block2(a->handler, pso, err);
    } else {
        pectin_invoke_block3(a->handler, pso, nil, err);
    }
    if (pso) [pso release];
    [a->handler release];
    [a->desc release];
    [a->dev release];
    free(a);
}
static int pectin_rv_async_pso(id dev, id desc, id handler, int kind) {
    /* Opt-in (PECTIN_ASYNC_PSO=1): the default stays synchronous, as before this change. */
    if (!gIsWindowServer || !getenv("PECTIN_ASYNC_PSO")) return 0;
    struct PectinAsyncPso *a = (struct PectinAsyncPso *)malloc(sizeof(*a));
    if (!a) return 0;
    a->dev = [dev retain];
    a->desc = desc ? [desc copy] : nil; /* the caller may mutate its descriptor after returning */
    a->handler = [handler copy];
    a->kind = kind;
    dispatch_async_f(dispatch_get_global_queue(0, 0), a, pectin_rv_async_pso_work);
    return 1;
}

static int rv_tex_from(RvTex *t, PectinV3DTexture *tex, PectinV3DSamplerState *samp) {
    memset(t, 0, sizeof(*t));
    if (!tex || !tex->_contents || !tex->_width || !tex->_height || !tex->_pitch || !tex->_bytesLen) return 0;
    NSUInteger bpp = pectin_bpp(tex->_pixelFormat);
    if (bpp != 1 && bpp != 2 && bpp != 4 && bpp != 8) return 0;
    t->base = (const uint8_t *)tex->_contents;
    t->pitch = tex->_pitch;
    t->len = tex->_bytesLen;
    t->w = (int)tex->_width;
    t->h = (int)tex->_height;
    t->pf = tex->_pixelFormat;
    t->alpha = (const uint8_t *)tex->_alphaContents;
    t->alphaPitch = tex->_alphaPitch;
    t->alphaLen = tex->_alphaLen;
    t->normalized = (samp && samp->_rvValid) ? samp->_rvNormalized : -1; /* -1: decide from texcoord range */
    t->linear = samp ? samp->_rvLinear : 1;
    return 1;
}

/* log2 of the texels per pixel along the denser axis of the screen, from the largest triangle: QuartzCore's and
 * SkyLight's images have one scale. */
static float rv_draw_lod(const RvTex *t, const RvVert *verts, const uint8_t *vok, NSUInteger cnt, NSUInteger pt, int second) {
    const float tw = t->normalized ? (float)t->w : 1.0f, th = t->normalized ? (float)t->h : 1.0f;
    float most = 0.0f, rho2 = 1.0f;
    for (NSUInteger k = 0; k + 2 < cnt; k += pt == 3u ? 3 : 1) {
        if (!vok[k] || !vok[k + 1] || !vok[k + 2]) continue;
        const RvVert *a = &verts[k], *b = a + 1, *c = a + 2;
        const float x1 = b->x - a->x, y1 = b->y - a->y, x2 = c->x - a->x, y2 = c->y - a->y;
        const float area = x1 * y2 - x2 * y1, size = area < 0.0f ? -area : area;
        if (!(size > most)) continue;
        const float u1 = tw * (second ? b->u1 - a->u1 : b->u0 - a->u0), v1 = th * (second ? b->v1 - a->v1 : b->v0 - a->v0);
        const float u2 = tw * (second ? c->u1 - a->u1 : c->u0 - a->u0), v2 = th * (second ? c->v1 - a->v1 : c->v0 - a->v0);
        const float ux = (u1 * y2 - u2 * y1) / area, vx = (v1 * y2 - v2 * y1) / area;
        const float uy = (u2 * x1 - u1 * x2) / area, vy = (v2 * x1 - v1 * x2) / area;
        const float dx = ux * ux + vx * vx, dy = uy * uy + vy * vy;
        most = size;
        rho2 = dx > dy ? dx : dy;
    }
    return rho2 > 0.0f && rv_isfinite(rho2) ? 0.5f * __builtin_log2f(rho2) : 0.0f;
}

/* The sampler's filter for the scale of this draw: minification or magnification, and the mip levels. */
static void rv_tex_filter(RvTex *t, PectinV3DTexture *tex, PectinV3DSamplerState *samp, const RvVert *verts,
                          const uint8_t *vok, NSUInteger cnt, NSUInteger pt, int second) {
    if (!samp || !samp->_rvValid) return;
    const BOOL mips = samp->_rvMip && tex->_rvLevels > 1 && t->normalized && !tex->_alphaContents;
    if (!mips && samp->_rvMinLinear == samp->_rvMagLinear) return;
    float lod = rv_draw_lod(t, verts, vok, cnt, pt, second);
    if (lod < samp->_rvLodMin) lod = samp->_rvLodMin;
    if (lod > samp->_rvLodMax) lod = samp->_rvLodMax;
    t->linear = lod > 0.0f ? samp->_rvMinLinear : samp->_rvMagLinear;
    if (!mips || !(lod > 0.0f)) return;
    const float last = (float)(tex->_rvLevels - 1);
    if (lod > last) lod = last;
    int level = samp->_rvMip == 1 ? (int)(lod + 0.5f) : (int)lod;
    float next = samp->_rvMip == 1 ? 0.0f : lod - (float)level;
    if (next < 1.0f / 256.0f || !t->linear) next = 0.0f;
    uint8_t *p = NULL;
    NSUInteger pitch = 0, w = 0, h = 0;
    if (!pectin_tex_level(tex, (NSUInteger)level, &p, &pitch, &w, &h)) return;
    t->base = p;
    t->pitch = pitch;
    t->len = pitch * h;
    t->w = (int)w;
    t->h = (int)h;
    t->level = level;
    t->nextLevel = next;
}

/* =========================================================================
 * Objective-C Implementations
 * ========================================================================= */
/* FREE_BO drops the kernel handle but cannot remove the user's IOKit
 * mapping. Unmap with the original memory type and address first. */
extern void mfws_flush(void);
/* The kernel frees a buffer when the last submitted job that uses it ends. */
static void rv_release_bo(mach_port_t conn, uint32_t handle) {
    uint64_t h = handle;
    IOConnectCallScalarMethod(conn, 3, &h, 1, NULL, NULL);
}
static void rv_unmap_owned_bo(mach_port_t conn, uint32_t handle, mach_vm_address_t addr) {
    kern_return_t kr = IOConnectUnmapMemory64(conn, handle, mach_task_self(), addr);
    if (kr != KERN_SUCCESS) {
        char msg[128];
        snprintf(msg, sizeof(msg), "V3D unmap failed for BO %u (0x%x)", handle, (unsigned)kr);
        pectin_public_log(msg);
    }
}
/* currentAllocatedSize: up when a buffer gets its memory, down when it gives it back */
static void rv_note_alloc(int64_t bytes) { __atomic_add_fetch(&gDev.allocatedBytes, (uint64_t)bytes, __ATOMIC_RELAXED); }
static inline void rv_heap_lock(pectin_unfair_lock *l) { os_unfair_lock_lock(l); }
static inline void rv_heap_unlock(pectin_unfair_lock *l) { os_unfair_lock_unlock(l); }
static pectin_unfair_lock gRvMapLock = PECTIN_UNFAIR_LOCK_INIT;
static void rv_heap_release_range(PectinV3DHeap *h, NSUInteger off);
static BOOL rv_heap_keep_texture(PectinV3DHeap *h, PectinV3DTexture *t);
static BOOL rv_owned_buffer(PectinV3DBuffer *b);
static BOOL rv_buf_gpu(PectinV3DBuffer *b, uint32_t *handle, uint32_t *va);
/* The CPU's view of a buffer, mapped when first asked for; NULL if there is none. */
static void *rv_buf_cpu(PectinV3DBuffer *b) {
    if (gIsWindowServer && b && b->_iosurface) mfrp_desktop_barrier();
    /* WindowServer fills the free part of a buffer while passes still read the rest, as Metal allows. */
    if (gIsWindowServer && rv_owned_buffer(b)) mfrp_wait_writes(b->_boHandle, b->_gpuVa);
    else if (b) mfrp_wait_resource(b->_boHandle);
    if (!b || b->_contents || (!b->_rvNoMap && !b->_rvHeap)) return b ? b->_contents : NULL;
    if (b->_rvHeap) {
        uint8_t *base = (uint8_t *)rv_buf_cpu(b->_rvHeap->_back);
        if (base) b->_contents = base + b->_rvHeapOff;
        return b->_contents;
    }
    rv_heap_lock(&gRvMapLock);
    if (!b->_contents) {
        mach_vm_address_t addr = 0; mach_vm_size_t sz = 0;
        if (IOConnectMapMemory64(b->_conn, b->_boHandle, mach_task_self(), &addr, &sz, kIOMapAnywhere | 0x300u) == KERN_SUCCESS && addr) {
            /* jobs before this one ran without cache maintenance: start from memory */
            uint64_t sh = b->_boHandle; IOConnectCallScalarMethod(b->_conn, 7, &sh, 1, NULL, NULL);
            b->_ownedBoMap = addr;
            __atomic_store_n(&b->_contents, (void *)(uintptr_t)addr, __ATOMIC_RELEASE);
        } else {
            pectin_public_log("V3D: a private buffer could not be mapped for the CPU");
        }
    }
    rv_heap_unlock(&gRvMapLock);
    return b->_contents;
}
/* SkyLight wraps the memory of a window in a buffer and unmaps it without waiting for the draws that use it. An Apple
 * GPU has the pages mapped itself. Here the CPU reads them, on another thread and later than the call, so the buffer
 * needs a mapping of its own. */
static BOOL rv_map_client_memory(PectinV3DBuffer *b) {
    const mach_vm_address_t page = 16384u, at = (mach_vm_address_t)(uintptr_t)b->_clientBytes;
    const mach_vm_address_t start = at & ~(page - 1u);
    const mach_vm_size_t size = (at - start + b->_length + page - 1u) & ~(page - 1u);
    mach_vm_address_t map = 0;
    int now = 0, most = 0;
    const kern_return_t kr = mach_vm_remap(mach_task_self(), &map, size, 0, 1 /* VM_FLAGS_ANYWHERE */, mach_task_self(),
                                           start, 0 /* share */, &now, &most, 2 /* VM_INHERIT_NONE */);
    if (kr != KERN_SUCCESS) {
        static int logs;
        if (logs < 8) {
            ++logs;
            char m[128];
            snprintf(m, sizeof(m), "newBufferWithBytesNoCopy: %lu bytes cannot be mapped (0x%x)", (unsigned long)b->_length, (unsigned)kr);
            pectin_public_log(m);
        }
        return NO;
    }
    b->_clientMap = map;
    b->_clientMapSize = size;
    b->_contents = (void *)(uintptr_t)(map + (at - start));
    return YES;
}
@implementation PectinV3DBuffer
PECTIN_RESOLVE_FALLBACK
- (instancetype)initWithDevice:(PectinV3DDevice *)dev conn:(mach_port_t)conn length:(NSUInteger)len {
    return [self initWithDevice:dev conn:conn length:len noMap:NO];
}
- (instancetype)initWithDevice:(PectinV3DDevice *)dev conn:(mach_port_t)conn length:(NSUInteger)len noMap:(BOOL)noMap {
    self = [super init];
    if (!self) return nil;
    _device = dev; _conn = conn; _length = len ? len : 4096;
    if ((gDev.useHwBo || gDev.isWindowServer) && _conn) {
        uint64_t in1 = _length, out3[3] = {0, 0, 0};
        uint32_t oc = 3;
        if (IOConnectCallScalarMethod(_conn, 2, &in1, 1, out3, &oc) == KERN_SUCCESS) {
            _boHandle = (uint32_t)out3[0]; _gpuVa = (uint32_t)out3[1];
            if (noMap && _boHandle && _gpuVa) {
                _rvNoMap = YES;
                rv_note_alloc((int64_t)_length);
                return self;
            }
            mach_vm_address_t addr = 0; mach_vm_size_t sz = 0;
            if (IOConnectMapMemory64(_conn, _boHandle, mach_task_self(), &addr, &sz, kIOMapAnywhere | 0x300u) == KERN_SUCCESS && addr) {
                _ownedBoMap = addr;
                _contents = (void *)(uintptr_t)addr;
                rv_note_alloc((int64_t)_length);
                return self;
            }
            rv_release_bo(_conn, _boHandle);
            _boHandle = 0; _gpuVa = 0;
        }
    }
    /* Fast cacheable host-coherent RAM (safe for unaligned SIMD/CoreAnimation access) */
    _contents = calloc(1, _length);
    if (!_contents) { [self release]; return nil; }
    rv_note_alloc((int64_t)_length);
    return self;
}
- (instancetype)initNoCopyWithDevice:(PectinV3DDevice *)dev bytes:(void *)ptr length:(NSUInteger)len deallocator:(id)dealloc {
    self = [super init];
    if (!self) return nil;
    _device = dev; _conn = 0; _length = len; _contents = _clientBytes = ptr; _isNoCopy = YES;
    _deallocator = dealloc ? [dealloc copy] : nil;
    return self;
}
- (void)dealloc {
    if (_rvHeap) {
        if (!_rvAliasable) rv_heap_release_range(_rvHeap, _rvHeapOff);
        [_rvHeap release]; _rvHeap = nil;
        _contents = NULL; _boHandle = 0; _gpuVa = 0;
        if (_label) [_label release];
        [super dealloc];
        return;
    }
    if (!_isNoCopy && !_iosurface && (_boHandle || _contents)) rv_note_alloc(-(int64_t)_length);
    if (_mirHandle) {
        mfrp_wait_resource(_mirHandle);
        if (_mirMap) IOConnectUnmapMemory64(gDev.conn, _mirHandle, mach_task_self(), (mach_vm_address_t)(uintptr_t)_mirMap);
        rv_release_bo(gDev.conn, _mirHandle);
        _mirHandle = 0; _mirVa = 0; _mirMap = NULL;
    }
    if (_iosurface) {
        /* the surface's memory: drop the V3D import, unlock, release; nothing to free */
        if (_boHandle && _conn) {
            mfcs_invalidate_bo(_boHandle);
            rv_release_bo(_conn, _boHandle);
        }
        _boHandle = 0; _gpuVa = 0; _contents = NULL;
        IOSurfaceUnlock(_iosurface, _ioLockOpts, NULL);
        CFRelease(_iosurface);
        _iosurface = NULL;
        if (_label) [_label release];
        [super dealloc];
        return;
    }
    if (_isNoCopy) {
        if (_deallocator) {
            struct pectin_block_literal *b = (struct pectin_block_literal *)_deallocator;
            uintptr_t fn = (uintptr_t)b->invoke & 0x00007FFFFFFFFFFFULL;
            if (fn) ((void (*)(void *, void *, NSUInteger))fn)(b, _clientBytes, _length);
            [_deallocator release];
            _deallocator = nil;
        }
        _contents = NULL;
        if (_clientMap) mach_vm_deallocate(mach_task_self(), _clientMap, _clientMapSize);
    } else if (_boHandle && _conn) {
        mfrp_wait_resource(_boHandle);
        if (_ownedBoMap) rv_unmap_owned_bo(_conn, _boHandle, _ownedBoMap);
        rv_release_bo(_conn, _boHandle);
    } else if (_contents) {
        free(_contents); _contents = NULL;
    }
    if (_label) [_label release];
    [super dealloc];
}
- (void *)contents {
    void *cpu = rv_buf_cpu(self);
    return _clientMap ? _clientBytes : cpu;
}
- (NSUInteger)length { return _length; }
/* an application's shaders follow it (argument buffers): without a BO, the address of the mirror */
- (uint64_t)gpuAddress {
    uint32_t bh = 0, bva = 0;
    if (_gpuVa) return _gpuVa;
    if (!gIsWindowServer && rv_buf_gpu(self, &bh, &bva)) return bva;
    return (uint64_t)(uintptr_t)_contents;
}
- (uint32_t)boHandle { return _boHandle; }
- (void)didModifyRange:(NSRange)range {
    (void)range;
    if (_boHandle && _conn) { uint64_t sh = _boHandle; IOConnectCallScalarMethod(_conn, 7, &sh, 1, NULL, NULL); }
}
- (id)device { return _device; }
- (BOOL)conformsToProtocol:(Protocol *)aProtocol {
    const char *pn = aProtocol ? protocol_getName(aProtocol) : "";
    if (pn && (strcmp(pn, "MTLBuffer") == 0 || strcmp(pn, "MTLResource") == 0 || strcmp(pn, "MTLBufferSPI") == 0)) return YES;
    return [super conformsToProtocol:aProtocol];
}
- (id)heap { return _rvHeap; }
- (NSUInteger)heapOffset { return _rvHeap && _rvHeap->_type ? _rvHeapOff : 0; }   /* placement heaps only, as Apple */
- (BOOL)isAliasable { return _rvAliasable; }
- (void)makeAliasable {
    if (!_rvHeap || _rvAliasable || _rvHeap->_type) return;
    _rvAliasable = YES;
    rv_heap_release_range(_rvHeap, _rvHeapOff);
}
- (NSUInteger)allocatedSize { return _length; }
- (NSUInteger)storageMode { return 0; }
- (NSUInteger)cpuCacheMode { return 0; }
- (NSUInteger)protectionOptions { return 0; }
- (void)setResponsibleProcess:(int)pid { (void)pid; }
- (NSUInteger)setPurgeableState:(NSUInteger)s { return s; }
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label { if (_label) [_label release]; _label = label ? [label retain] : nil; }
- (id)newLinearTextureWithDescriptor:(id)desc offset:(NSUInteger)off bytesPerRow:(NSUInteger)bpr bytesPerImage:(NSUInteger)bpi {
    (void)bpi;
    return [self newTextureWithDescriptor:desc offset:off bytesPerRow:bpr];
}
- (id)newTextureWithDescriptor:(id)desc offset:(NSUInteger)off bytesPerRow:(NSUInteger)bpr {
    NSUInteger w = desc ? [desc width] : 64;
    NSUInteger h = desc ? [desc height] : 64;
    NSUInteger pf = desc ? [desc pixelFormat] : 80;
    if (!w) w = 1; if (!h) h = 1;
    NSUInteger bpp = pectin_bpp(pf);
    if (pectin_compressed(pf)) return nil; // no linear Metal buffer view
    NSUInteger pitch = bpr ? bpr : ((w * bpp + 63) & ~63UL);
    rv_buf_cpu(self);
    PectinV3DTexture *tex = [[PectinV3DTexture alloc] init];
    tex->_device = _device; tex->_conn = _conn;
    tex->_width = w; tex->_height = h; tex->_pitch = pitch; tex->_pixelFormat = pf;
    tex->_bytesLen = (off < _length) ? (_length - off) : 0;
    if (_contents && off < _length && pitch * h <= tex->_bytesLen) {
        tex->_parentBuf = [self retain];
        tex->_parentBufOff = off;
        tex->_contents = (uint8_t *)_contents + off;
        tex->_bytesLen = pitch * h;
    } else {
        tex->_contents = calloc(1, pitch * h ? pitch * h : 4096);
        tex->_bytesLen = pitch * h;
    }
    texture_resource_id(tex);
    return rv_tex_swizzled(tex, desc);
}
@end

extern void mfws_flush(void);
extern void mfws_submit(void);
extern void mfws_flush_for(const uint32_t *handles, unsigned n);
extern int mfws_submit_async(void);
extern uint64_t mfws_submit_nowait(void);
extern void mf_perf_trace(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
extern int mfws_wait_job(uint64_t seq, uint32_t *fault);
static BOOL rv_gpu_clear(PectinV3DTexture *dstTex, float r, float g, float b, float a);
static BOOL rv_gpu_take_clear(PectinV3DTexture *t);
static BOOL rv_gpu_blit_tex(PectinV3DTexture *src, NSUInteger sx, NSUInteger sy, NSUInteger w, NSUInteger h,
                            PectinV3DTexture *dst, NSUInteger dx, NSUInteger dy);
static int rv_gpu_cs_copy_base_mip(PectinV3DTexture *src, PectinV3DTexture *dst, const uint8_t *u, NSUInteger ul);
static int rv_gpu_cs_capture_ex(PectinV3DTexture *src, PectinV3DTexture *dst, const uint8_t *u, NSUInteger ul, int blendOver);
static int rv_gpu_cs_capture_ds(PectinV3DTexture *src, PectinV3DTexture *dst,
                                const uint8_t *u, NSUInteger ul, const uint8_t *u9, NSUInteger ul9);
static int rv_gpu_hdr_backdrop_quarter(PectinV3DTexture *src, PectinV3DTexture *dst,
                                      const uint8_t *u, NSUInteger ul, const uint8_t *u9, NSUInteger ul9,
                                      MTLSize grid, MTLSize group);
static int rv_gpu_cs_run_blur(const char *fn, PectinV3DTexture *src, PectinV3DTexture *dst,
                              const uint8_t *u, NSUInteger ul);

/* GPU memory of a buffer. A buffer normally is a BO. One without (newBufferWithBytesNoCopy:
 * wraps memory the application owns, e.g. a constant table in a framework's binary; or a
 * host allocation when no BO could be made) gets a mirror BO: the contents are copied into it
 * before every GPU job that uses the buffer (rv_buf_upload) and what the job changed is copied
 * back after it (rv_buf_writeback). Returns NO when the buffer has no GPU memory. */
static pectin_unfair_lock gMirLock = PECTIN_UNFAIR_LOCK_INIT;
static inline void rv_mir_lock(void) { os_unfair_lock_lock(&gMirLock); }
static inline void rv_mir_unlock(void) { os_unfair_lock_unlock(&gMirLock); }
// Shared GPU reads need one stable allocation identity. Imported
// surfaces can have multiple handles and a mirror upload is a CPU write.
static BOOL rv_owned_buffer(PectinV3DBuffer *b) {
    return b && b->_boHandle && b->_gpuVa && !b->_isNoCopy && !b->_iosurface && !b->_rvHeap;
}
static BOOL rv_owned_texture(PectinV3DTexture *t) {
    PectinV3DTexture *root = rv_tex_root(t);
    return root && root->_ownedBoMap && root->_boHandle && root->_boHandle == t->_boHandle &&
           !root->_iosurface && !root->_parentBuf;
}
static BOOL rv_buf_gpu(PectinV3DBuffer *b, uint32_t *handle, uint32_t *va) {
    *handle = 0; *va = 0;
    if (!b) return NO;
    if (b->_boHandle && b->_gpuVa) { *handle = b->_boHandle; *va = b->_gpuVa; return YES; }
    if (!b->_contents || !b->_length) return NO;
    rv_mir_lock();
    {
        if (!b->_mirHandle && (gDev.useHwBo || gDev.isWindowServer) && gDev.conn) {
            uint64_t in1 = b->_length, out3[3] = {0, 0, 0};
            uint32_t oc = 3;
            if (IOConnectCallScalarMethod(gDev.conn, 2, &in1, 1, out3, &oc) == KERN_SUCCESS && out3[0]) {
                mach_vm_address_t addr = 0; mach_vm_size_t sz = 0;
                if (IOConnectMapMemory64(gDev.conn, (uint32_t)out3[0], mach_task_self(), &addr, &sz,
                                         kIOMapAnywhere | 0x300u) == KERN_SUCCESS && addr && sz >= b->_length) {
                    b->_mirHandle = (uint32_t)out3[0];
                    b->_mirVa = (uint32_t)out3[1];
                    b->_mirMap = (void *)(uintptr_t)addr;
                    b->_mirMapLen = sz;
                    if (gDev.isWindowServer) {
                        static int sLogs = 0;
                        if (sLogs < 24) { ++sLogs; char m[160]; snprintf(m, sizeof(m), "GPU mirror for a %lu-byte host buffer", (unsigned long)b->_length); pectin_public_log(m); }
                    }
                } else {
                    if (addr) IOConnectUnmapMemory64(gDev.conn, (uint32_t)out3[0], mach_task_self(), addr);
                    uint64_t fh = out3[0]; IOConnectCallScalarMethod(gDev.conn, 3, &fh, 1, NULL, NULL);
                }
            }
        }
        *handle = b->_mirHandle; *va = b->_mirVa;
    }
    rv_mir_unlock();
    return *handle != 0;
}
static void rv_buf_upload(PectinV3DBuffer *b) {
    if (!b || !b->_mirHandle || (b->_boHandle && b->_gpuVa)) return;
    rv_mir_lock();
    memcpy(b->_mirMap, b->_contents, b->_length);
    rv_mir_unlock();
    uint64_t sh = b->_mirHandle; IOConnectCallScalarMethod(gDev.conn, 7, &sh, 1, NULL, NULL);
}
static void rv_buf_writeback(PectinV3DBuffer *b) {
    if (!b || !b->_mirHandle || (b->_boHandle && b->_gpuVa)) return;
    /* only what differs: the application's memory may be read-only (a constant table) */
    rv_mir_lock();
    const uint8_t *g = (const uint8_t *)b->_mirMap;
    uint8_t *c = (uint8_t *)b->_contents;
    const NSUInteger n = b->_length, chunk = 4096;
    for (NSUInteger o = 0; o < n; o += chunk) {
        const NSUInteger l = n - o < chunk ? n - o : chunk;
        if (memcmp(c + o, g + o, l)) memcpy(c + o, g + o, l);
    }
    rv_mir_unlock();
}
/* a set of mirrored buffers a GPU job uses */
struct rv_mirror_set { PectinV3DBuffer **b; NSUInteger n, cap, uploaded; };
static void rv_mirror_note(struct rv_mirror_set *ms, PectinV3DBuffer *b) {
    /* WindowServer also keeps buffers that need no mirror: rv_ws_air_uploaded reads their vertices. */
    if (!b || !(b->_boHandle && b->_gpuVa ? gIsWindowServer && rv_owned_buffer(b) : b->_mirHandle != 0)) return;
    for (NSUInteger i = 0; i < ms->n; ++i) if (ms->b[i] == b) return;
    if (ms->n == ms->cap) {
        NSUInteger cap = ms->cap ? ms->cap * 2 : 8;
        PectinV3DBuffer **nb = realloc(ms->b, cap * sizeof(*nb));
        if (!nb) return;
        ms->b = nb; ms->cap = cap;
    }
    ms->b[ms->n++] = [b retain];
}
static void rv_mirror_upload(struct rv_mirror_set *ms) {
    for (NSUInteger i = 0; i < ms->n; ++i) rv_buf_upload(ms->b[i]);
}
/* Render passes can submit during a draw as well as at barriers. Prepare only
 * newly retained mirrors: uploading again could overwrite a prior GPU store.
 * Also called under the backend lock. rv_buf_upload only uses the mirror
 * lock and the kernel cache-sync selector, never the Metal backend. */
static void rv_mirror_prepare_render(void *ctx) {
    struct rv_mirror_set *ms = ctx;
    for (; ms->uploaded < ms->n; ++ms->uploaded) rv_buf_upload(ms->b[ms->uploaded]);
}
static void rv_mirror_writeback(struct rv_mirror_set *ms) {
    for (NSUInteger i = 0; i < ms->n; ++i) rv_buf_writeback(ms->b[i]);
}
/* Where a texture starts in its GPU memory: a view, or a plane of an IOSurface, starts past the base. */
static NSUInteger rv_tex_gpu_offset(PectinV3DTexture *t) {
    if (t->_iosurface && IOSurfaceGetBaseAddress(t->_iosurface))
        return (NSUInteger)((uint8_t *)t->_contents - (uint8_t *)IOSurfaceGetBaseAddress(t->_iosurface));
    return t->_rvViewBaseOff;
}
/* An attachment made from a buffer lives in that buffer's mirror. */
static void rv_attachment_writeback(PectinV3DTexture *t) {
    PectinV3DTexture *root = rv_tex_root(t);
    if (root && root->_parentBuf) rv_buf_writeback(root->_parentBuf);
}
static void rv_mirror_free(struct rv_mirror_set *ms) {
    for (NSUInteger i = 0; i < ms->n; ++i) [ms->b[i] release];
    free(ms->b);
    memset(ms, 0, sizeof(*ms));
}
/* Adds a resource's buffer to the set; returns it when it was not in it yet. */
static PectinV3DBuffer *rv_used_note(struct rv_used_set *us, id res) {
    PectinV3DBuffer *b = nil;
    if (pectin_is_cls(res, "PectinV3DBuffer")) b = (PectinV3DBuffer *)res;
    else if (pectin_is_cls(res, "PectinV3DHeap")) b = ((PectinV3DHeap *)res)->_back;
    uint32_t bh = 0, bva = 0;
    if (!rv_buf_gpu(b, &bh, &bva)) return nil;
    for (uint32_t i = 0; i < us->n; ++i) if (us->gpu[i].handle == bh) return nil;   /* a heap's buffers share one */
    if (us->n == us->cap) {
        const uint32_t cap = us->cap ? us->cap * 2 : 16;
        struct mfcs_buffer *gpu = realloc(us->gpu, cap * sizeof(*gpu));
        if (gpu) us->gpu = gpu;
        PectinV3DBuffer **nb = gpu ? realloc(us->b, cap * sizeof(*nb)) : NULL;
        if (!nb) return nil;
        us->b = nb;
        us->cap = cap;
    }
    us->gpu[us->n] = (struct mfcs_buffer){ .handle = bh, .va = bva, .owned_bo = rv_owned_buffer(b) };
    us->b[us->n++] = [b retain];
    return b;
}
static void rv_used_free(struct rv_used_set *us) {
    for (uint32_t i = 0; i < us->n; ++i) [us->b[i] release];
    free(us->b);
    free(us->gpu);
    memset(us, 0, sizeof(*us));
}
/* The word at a place in an argument buffer: the ID the application, or its argument encoder, put there. */
static uint64_t rv_arg_word(const struct mfcs_arg_resource *r, PectinV3DBuffer *buf, NSUInteger off, const uint8_t *bytes,
                            NSUInteger len) {
    if (!bytes) {
        bytes = buf ? (const uint8_t *)rv_buf_cpu(buf) : NULL;
        len = bytes ? buf->_length : 0;
        off += r->offset;
    } else {
        off = r->offset;
    }
    uint64_t word = 0;
    if (bytes && len >= sizeof(word) && off <= len - sizeof(word)) memcpy(&word, bytes + off, sizeof(word));
    return word;
}
static void rv_arg_sampler(struct mfcs_sampler *ms, uint64_t id) {
    PectinSampler s;
    memset(ms, 0, sizeof(*ms));
    if (!pectin_find_sampler(id, &s)) return;
    *ms = (struct mfcs_sampler){
        .valid = 1, .min_linear = s.min_linear, .mag_linear = s.mag_linear, .addr_s = s.addr_s, .addr_t = s.addr_t,
        .addr_r = s.addr_r, .normalized = s.normalized, .border = s.border, .mip = s.mip, .compare = s.compare,
        .lod_clamp = 1, .lod_min = s.lod_min, .lod_max = s.lod_max, .max_aniso = s.aniso,
    };
}

#include "stream.h"
#include "reflection.h"
@implementation PectinV3DTexture
PECTIN_RESOLVE_FALLBACK
- (void)dealloc {
    [_rvDecoded release];
    [_rvTexels release];
    free(_rvStale);
    if (_viewOf) {
        /* a view owns only its registration, label and kernel mirror; the storage is the root's */
        retire_texture(self);
        if (_csMirH && _conn) {
            if (_csMirMap) IOConnectUnmapMemory64(_conn, _csMirH, mach_task_self(), (mach_vm_address_t)(uintptr_t)_csMirMap);
            rv_release_bo(_conn, _csMirH);
        }
        [_viewOf release];
        if (_label) [_label release];
        [super dealloc];
        return;
    }
    if (_rvHeap) {
        retire_texture(self);   /* first: the next texture may get the memory at once */
        if (rv_heap_keep_texture(_rvHeap, self)) { _boHandle = 0; _gpuVa = 0; _ownedBoMap = 0; _contents = NULL; }
        [_rvHeap release]; _rvHeap = nil;
    }
    if (_boHandle) {
        mfrp_wait_resource(_boHandle);
        mfws_flush();
    }
    retire_texture(self);
    if (_depthBuf) { free(_depthBuf); _depthBuf = NULL; }
    int hadBo = (_boHandle != 0);
    if (_uifBoHandle && _conn) { rv_release_bo(_conn, _uifBoHandle); _uifBoHandle = 0; _uifGpuVa = 0; }
    if (_csMirH && _conn) {
        mfrp_wait_resource(_csMirH);
        if (_csMirMap) IOConnectUnmapMemory64(_conn, _csMirH, mach_task_self(), (mach_vm_address_t)(uintptr_t)_csMirMap);
        rv_release_bo(_conn, _csMirH); _csMirH = 0; _csMirVa = 0; _csMirMap = NULL;
    }
    if (_boHandle && _conn) {
        mfcs_invalidate_bo(_boHandle);
        /* mfws_flush above has retired draws using this texture. */
        if (_ownedBoMap) rv_unmap_owned_bo(_conn, _boHandle, _ownedBoMap);
        rv_release_bo(_conn, _boHandle); _boHandle = 0; _gpuVa = 0;
    }
    /* the surface may die with its last texture and its ID be used again */
    rv_tex_damage_all(self);
    if (_iosurface) { IOSurfaceUnlock(_iosurface, _ioLockOpts, NULL); CFRelease(_iosurface); _iosurface = NULL; }
    else if (_parentBuf) { [_parentBuf release]; _parentBuf = nil; _contents = NULL; }
    else if (_contents && !hadBo) { free(_contents); _contents = NULL; }
    if (_label) [_label release];
    [super dealloc];
}
- (uint64_t)gpuResourceID { return texture_resource_id(self); }
- (void)didModifyData { }
- (void *)iosurface { return _iosurface; }
- (NSUInteger)iosurfacePlane { return rv_tex_root(self)->_ioPlane; }
- (NSUInteger)storageMode { return 0; /* MTLStorageModeShared */ }
- (NSUInteger)cpuCacheMode { return 0; }
- (NSUInteger)usage { return 0x1F; }
- (BOOL)isFramebufferOnly { return NO; }
/* Core Image asks this and draws upside down into a CAMetalLayer that says no, as in Photo Booth. */
- (BOOL)isDrawable { return rv_tex_root(self)->_rvDrawable; }
- (BOOL)isAliasable { return NO; }
- (void)makeAliasable { }
- (BOOL)isShareable { return _iosurface != NULL; }
- (id)parentTexture { return _viewOf; }
- (id)buffer { return _parentBuf; }
- (NSUInteger)bufferOffset { return _parentBufOff; }
- (NSUInteger)bufferBytesPerRow { return _pitch; }
- (id)rootResource { return self; }
- (id)heap { return nil; }
- (NSUInteger)heapOffset { return 0; }
- (NSUInteger)allocatedSize { return _bytesLen; }
- (NSUInteger)bytesPerRow { return _pitch; }
- (NSUInteger)protectionOptions { return 0; }
- (void)setResponsibleProcess:(int)pid { (void)pid; }
- (NSUInteger)setPurgeableState:(NSUInteger)s { return s; }
/* Whether the GPU is done with it: AppleMetalOpenGLRenderer then writes with replaceRegion:, else through a buffer */
- (BOOL)isComplete { return mfrp_resource_idle(_boHandle); }
- (BOOL)isWriteComplete { return mfrp_resource_idle(_boHandle); }
- (void)waitUntilComplete { mfrp_wait_resource(_boHandle); }
- (RvSwizzleChannels)swizzle {
    const uint32_t sw = _rvSwizzle ? _rvSwizzle : RV_SWIZZLE_IDENTITY;
    const RvSwizzleChannels c = { (uint8_t)sw, (uint8_t)(sw >> 8), (uint8_t)(sw >> 16), (uint8_t)(sw >> 24) };
    return c;
}
/* Texture views. A view reads the same memory under another pixel format of the
 * same size per pixel (RenderBox samples its R8 masks through an A8Unorm view,
 * which must read (0,0,0,r) and not the R8 (r,0,0,1)), with a channel swizzle: the one it is
 * made with replaces the texture's (the forms without one keep the texture's - as on Apple's
 * GPUs, tests/graphics/mfcs/swz_capture.m). A range of its levels and of its array slices / cube faces, as
 * a texture of a type Metal allows for the texture's (2D <-> 2D array, cube / cube array / 2D
 * array -> 2D / 2D array / cube of 6 slices / cube array of 6k slices, 1D <-> 1D array,
 * 3D -> 3D); anything else is refused with a
 * log line and nil instead of handing back the texture itself. */
- (id)rvViewWithPixelFormat:(NSUInteger)pf textureType:(NSUInteger)tt levels:(NSRange)lv slices:(NSRange)sl swizzle:(uint32_t)sw {
    PectinV3DTexture *root = _viewOf ? _viewOf : self;
    const NSUInteger selfLevels = _rvLevels > 1 ? _rvLevels : 1;
    const NSUInteger rootLevels = root->_rvLevels > 1 ? root->_rvLevels : 1;
    const NSUInteger absBase = _rvBaseLevel + lv.location;
    const int vk = rv_mtl_kind(tt);
    const NSUInteger selfSlices = _rvKind == RV_TEX_3D ? 1 : rv_tex_imgs(self, 0);
    const char *why = NULL;
    if (vk < 0) why = "texture type not supported (multisample array or texture buffer)";
    else if (!(vk == _rvKind ||
               (_rvKind == RV_TEX_2D && vk == RV_TEX_2D_ARRAY) ||
               ((_rvKind == RV_TEX_2D_ARRAY || _rvKind == RV_TEX_CUBE || _rvKind == RV_TEX_CUBE_ARRAY) &&
                (vk == RV_TEX_2D || vk == RV_TEX_2D_ARRAY || vk == RV_TEX_CUBE || vk == RV_TEX_CUBE_ARRAY)) ||
               (_rvKind == RV_TEX_1D && vk == RV_TEX_1D_ARRAY) || (_rvKind == RV_TEX_1D_ARRAY && vk == RV_TEX_1D)))
        why = "texture type the texture's type has no views of";
    else if (lv.length == 0 || lv.location + lv.length > selfLevels || absBase + lv.length > rootLevels)
        why = "mipmap level range out of bounds";
    else if (sl.length == 0 || sl.location + sl.length > selfSlices) why = "slice range out of bounds";
    else if ((vk == RV_TEX_2D || vk == RV_TEX_1D || vk == RV_TEX_3D) && sl.length != 1)
        why = "more than one slice for a texture type without slices";
    else if (vk == RV_TEX_CUBE && sl.length != 6) why = "a cube view of other than 6 slices";
    else if (vk == RV_TEX_CUBE_ARRAY && sl.length % 6u) why = "a cube array view of slices not a multiple of 6";
    else if (rv_swz_norm(sw) == 0xffffffffu) why = "swizzle channel value above 5 (not a MTLTextureSwizzle)";
    else if (!pectin_same_block(pf, root->_pixelFormat) ||
             (pectin_texel_format(pf) && !rv_blocks_kind(pf, vk))) why = "incompatible compressed texture view";
    else if (pectin_bpp(pf) != pectin_bpp(root->_pixelFormat) && !(pf == 261 && root->_pixelFormat == 260))
        why = "pixel format of another size";
    if (why) {
        static int sLogs = 0;
        if (sLogs < 40) {
            ++sLogs;
            char b[256];
            snprintf(b, sizeof(b), "texture view of a %lux%lu format %lu texture as format %lu (type %lu, levels %lu+%lu, slices %lu+%lu, swizzle %08x) refused: %s",
                     (unsigned long)_width, (unsigned long)_height, (unsigned long)_pixelFormat, (unsigned long)pf,
                     (unsigned long)tt, (unsigned long)lv.location, (unsigned long)lv.length,
                     (unsigned long)sl.location, (unsigned long)sl.length, sw, why);
            pectin_public_log(b);
        }
        return nil;
    }
    if (pf == _pixelFormat && lv.location == 0 && lv.length == selfLevels && rv_swz_norm(sw) == _rvSwizzle &&
        vk == _rvKind && sl.location == 0 && sl.length == selfSlices)
        return [self retain];
    uint8_t *basePtr = NULL; NSUInteger basePitch = 0, baseW = 0, baseH = 0;
    if (!pectin_tex_level(root, absBase, &basePtr, &basePitch, &baseW, &baseH)) return nil;
    if (gIsWindowServer) mf_stream_lock();
    (void)pectin_tex_ensure_gpu_va(root); /* an IOSurface root is imported once, by the root */
    if (gIsWindowServer) mf_stream_unlock();
    /* the view's first slice in the root; its images follow on every level as in the root */
    const NSUInteger absSlice = _rvKind == RV_TEX_3D ? 0 : _rvBaseSlice + sl.location;
    const NSUInteger side = pectin_block(pf).height, baseRows = pectin_blocks(baseH, side);
    basePtr += absSlice * basePitch * baseRows;
    const NSUInteger baseOff = (absBase == 0 ? 0 : root->_rvLvlOff[absBase]) + absSlice * basePitch * baseRows;
    PectinV3DTexture *v = [[PectinV3DTexture alloc] init];
    v->_viewOf = [root retain];
    v->_device = root->_device; v->_conn = root->_conn;
    v->_boHandle = root->_boHandle; v->_gpuVa = root->_gpuVa;
    v->_width = baseW; v->_height = baseH; v->_pitch = basePitch;
    v->_bytesLen = basePitch * baseRows; v->_contents = basePtr;
    v->_iosurface = root->_iosurface; v->_ioLockOpts = root->_ioLockOpts;
    v->_rvSurfKind = root->_rvSurfKind; v->_rvSurfTries = root->_rvSurfTries;
    memcpy(v->_rvSurfName, root->_rvSurfName, sizeof(v->_rvSurfName));
    v->_parentBuf = root->_parentBuf; v->_parentBufOff = root->_parentBufOff;
    v->_srcKind = root->_srcKind;
    v->_offX = root->_offX; v->_offY = root->_offY; v->_hasOffOrigin = root->_hasOffOrigin;
    v->_pixelFormat = pf;
    v->_rvSwizzle = rv_swz_norm(sw);
    rv_ycc_describe(v);
    v->_rvBaseLevel = absBase;
    v->_rvViewBaseOff = baseOff;
    v->_rvLevels = lv.length > 1 ? lv.length : 1;
    v->_rvLvlOff[0] = 0;
    v->_rvLvlPitch[0] = basePitch;
    for (NSUInteger l = 1; l < lv.length && l < RV_MAX_LEVELS; ++l) {
        const NSUInteger rl = absBase + l, rh = root->_height >> rl ? root->_height >> rl : 1;
        v->_rvLvlOff[l] = root->_rvLvlOff[rl] + absSlice * root->_rvLvlPitch[rl] * pectin_blocks(rh, side) - baseOff;
        v->_rvLvlPitch[l] = root->_rvLvlPitch[rl];
    }
    v->_rvKind = (uint8_t)vk;
    v->_rvImgs = vk == RV_TEX_CUBE ? 6 : vk == RV_TEX_3D ? 1 : sl.length;   /* cube array: 6 per cube */
    v->_rvDepth = vk == RV_TEX_3D ? ((root->_rvDepth ? root->_rvDepth : 1) >> absBase ? (root->_rvDepth ? root->_rvDepth : 1) >> absBase : 1) : 1;
    v->_rvBaseSlice = absSlice;
    if (root->_rvDecoded)
        v->_rvDecoded = [root->_rvDecoded rvViewWithPixelFormat:pectin_decoded_format(pf) textureType:tt
                                                         levels:(NSRange){ absBase, lv.length }
                                                         slices:(NSRange){ absSlice, sl.length } swizzle:sw];
    texture_resource_id(v);
    return v;
}
- (id)newTextureViewWithPixelFormat:(NSUInteger)pf {
    return [self rvViewWithPixelFormat:pf textureType:rv_kind_mtl(_rvKind) levels:(NSRange){ 0, _rvLevels > 1 ? _rvLevels : 1 }
                                slices:(NSRange){ 0, _rvKind == RV_TEX_3D ? 1 : rv_tex_imgs(self, 0) }
                               swizzle:_rvSwizzle ? _rvSwizzle : RV_SWIZZLE_IDENTITY];
}
- (id)newTextureViewWithPixelFormat:(NSUInteger)pf textureType:(NSUInteger)tt levels:(NSRange)lv slices:(NSRange)sl {
    return [self rvViewWithPixelFormat:pf textureType:tt levels:lv slices:sl
                               swizzle:_rvSwizzle ? _rvSwizzle : RV_SWIZZLE_IDENTITY];
}
- (id)newTextureViewWithPixelFormat:(NSUInteger)pf textureType:(NSUInteger)tt levels:(NSRange)lv slices:(NSRange)sl
                           swizzle:(RvSwizzleChannels)c {
    const uint32_t sw = (uint32_t)c.red | (uint32_t)c.green << 8 | (uint32_t)c.blue << 16 | (uint32_t)c.alpha << 24;
    return [self rvViewWithPixelFormat:pf textureType:tt levels:lv slices:sl swizzle:sw];
}
- (NSUInteger)width { return _width; }
- (NSUInteger)height { return _height; }
- (NSUInteger)depth { return _rvKind == RV_TEX_3D && _rvDepth ? _rvDepth : 1; }
- (NSUInteger)mipmapLevelCount { return _rvLevels > 1 ? _rvLevels : 1; }
- (NSUInteger)parentRelativeLevel { return _rvBaseLevel; }
- (NSUInteger)sampleCount { return _rvKind == RV_TEX_2D_MS ? 4u : 1u; }
- (NSUInteger)arrayLength {
    if (_rvKind == RV_TEX_CUBE_ARRAY) return _rvImgs >= 6 ? _rvImgs / 6 : 1;   /* cubes */
    return (_rvKind == RV_TEX_1D_ARRAY || _rvKind == RV_TEX_2D_ARRAY) && _rvImgs ? _rvImgs : 1;
}
- (NSUInteger)pixelFormat { return _pixelFormat; }
- (NSUInteger)textureType { return rv_kind_mtl(_rvKind); }
- (void *)contents { return _contents; }
- (uint32_t)gpuVa { return _gpuVa; }
- (uint32_t)boHandle { return _boHandle; }
- (id)device { return _device; }
- (BOOL)conformsToProtocol:(Protocol *)aProtocol {
    const char *pn = aProtocol ? protocol_getName(aProtocol) : "";
    if (pn && (strcmp(pn, "MTLTexture") == 0 || strcmp(pn, "MTLResource") == 0 || strcmp(pn, "MTLTextureSPI") == 0)) return YES;
    return [super conformsToProtocol:aProtocol];
}
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label { if (_label) [_label release]; _label = label ? [label retain] : nil; }
/* the images of 'box' in a UIF Stencil8 texture, one 'host' plane each */
static void rv_tex_s8_transfer(PectinV3DTexture *t, NSUInteger level, PectinBox box, PectinStrides host, void *rows,
                               BOOL load) {
    const NSUInteger lh = (t->_height >> level) ?: 1;
    for (NSUInteger z = 0; z < box.depth; ++z)
        rv_tex_s8_move(t, level, box.x, (box.z + z) * lh + box.y, box.width, box.height,
                       (uint8_t *)rows + z * host.plane, host.row, load);
}
/* The same for blocks the CPU wrote */
static void rv_tex_decode(PectinV3DTexture *t, MTLRegion region, NSUInteger level, NSUInteger slice, PectinStrides stride,
                          const uint8_t *blocks) {
    PectinV3DTexture *texels = t->_rvDecoded;
    const uint32_t kind = t->_pixelFormat == 151 ? 1u : t->_pixelFormat == 150 ? 2u : 0u;
    const NSUInteger w = region.size.width, h = region.size.height, words = kind ? 2 : 1;
    uint32_t *rows = malloc(w * h * words * 4u);
    if (!rows) return;
    for (NSUInteger z = 0; z < region.size.depth; ++z) {
        for (NSUInteger y = 0; y < h; y += 4)
            for (NSUInteger x = 0; x < w; x += 4) {
                uint32_t b[4], v[2];
                BcBlock o;
                memcpy(b, blocks + z * stride.plane + y / 4 * stride.row + x * 4u, sizeof(b));
                if (kind) bc6_open(b, kind - 1u, &o);
                else bc7_open(b, &o);
                for (uint32_t i = 0; i < 16; ++i) {
                    const NSUInteger tx = x + (i & 3u), ty = y + (i >> 2);
                    if (tx >= w || ty >= h) continue;
                    bc_texel(b, &o, i, kind, v);
                    memcpy(rows + (ty * w + tx) * words, v, words * 4u);
                }
            }
        MTLRegion part = region;
        part.size.depth = 1;
        part.origin.z += z;
        [texels replaceRegion:part mipmapLevel:level slice:slice withBytes:rows bytesPerRow:w * words * 4u bytesPerImage:0];
    }
    free(rows);
}
static void transfer_texture(PectinV3DTexture *t, MTLRegion region, NSUInteger level,
                             NSUInteger slice, PectinStrides stride, const void *input, void *output) {
    const char *operation = input ? "replaceRegion" : "getBytes";
    if (t->_rvKind == RV_TEX_2D_MS) {
        rv_tex_ms_cpu_refused(t, operation);
        return;
    }
    PectinV3DTexture *root = rv_tex_root(t);
    if (!root->_contents || (!input && !output)) return;
    const BOOL volume = t->_rvKind == RV_TEX_3D;
    if (level >= RV_MAX_LEVELS || (level && level >= t->_rvLevels) ||
        (volume ? slice != 0 : (region.origin.z || region.size.depth > 1))) {
        rv_tex_io_refused(t, operation, region, level, slice);
        return;
    }
    if (rv_tex_zs(t) && slice < rv_tex_imgs(t, level)) {   /* as Apple: the depth, or a stencil view's stencil */
        PectinV3DTexture *part = rv_tex_zs_part(t, t->_pixelFormat == 261, level, slice);
        transfer_texture(part, region, 0, 0, stride, input, output);
        [part release];
        return;
    }

    PectinLevel layout = {
        .capacity = root->_allocationBytes ? root->_allocationBytes : root->_bytesLen,
        .pitch = level ? t->_rvLvlPitch[level] : t->_pitch,
        .pixelBytes = pectin_bpp(t->_pixelFormat),
        .width = (t->_width >> level) ?: 1,
        .height = (t->_height >> level) ?: 1,
        .planes = rv_tex_imgs(t, level),
    };
    PectinBox box = {region.origin.x, region.origin.y, volume ? region.origin.z : slice,
                     region.size.width, region.size.height, volume ? region.size.depth : 1};
    PectinTransfer plan;
    if ((pectin_compressed(t->_pixelFormat) &&
         !pectin_block_region(&layout, &box, pectin_block(t->_pixelFormat))) ||
        __builtin_add_overflow(t->_rvViewBaseOff, level ? t->_rvLvlOff[level] : 0, &layout.offset) ||
        !pectin_transfer_plan(layout, box, stride, &plan)) {
        rv_tex_io_refused(t, operation, region, level, slice);
        return;
    }

    if (gIsWindowServer) {
        mf_stream_drain();   /* recorded draws come first */
        mfrp_desktop_barrier();
    }
    mfws_flush();
    uint8_t *pixels = (uint8_t *)root->_contents + plan.offset;
    const BOOL uif = rv_tex_s8_uif(t);
    if (input) {
        rv_tex_sync_for_cpu(t);
        if (uif) rv_tex_s8_transfer(t, level, box, plan.host, (void *)input, NO);
        else pectin_copy_rows(plan, pixels, plan.texture, input, plan.host);
        if (!level && !box.z && box.depth == 1) t->_srcKind |= 1;
        rv_tex_mark_cpu_wrote(t);
    }
    // A CPU read consumes GPU writes. A CPU upload publishes its own writes.
    if (root->_boHandle && root->_conn) {
        const uint64_t start = rv_uptime_ns(), handle = root->_boHandle;
        IOConnectCallScalarMethod(root->_conn, 7, &handle, 1, NULL, NULL);
        mfcs_perf_add_sync(rv_uptime_ns() - start, layout.capacity, 0, 1, 0);
        root->_gpuNeedsCpuSync = 0;
    }
    if (input && t->_rvDecoded) rv_tex_decode(t, region, level, slice, stride, input);
    if (input) rv_tex_blocks_wrote(t, level, slice);
    if (output && uif) rv_tex_s8_transfer(t, level, box, plan.host, output, YES);
    else if (output) pectin_copy_rows(plan, output, plan.host, pixels, plan.texture);
}

- (void)replaceRegion:(MTLRegion)region mipmapLevel:(NSUInteger)level slice:(NSUInteger)slice
            withBytes:(const void *)src bytesPerRow:(NSUInteger)row bytesPerImage:(NSUInteger)image {
    transfer_texture(self, region, level, slice, (PectinStrides){row, image}, src, NULL);
}
- (void)replaceRegion:(MTLRegion)region mipmapLevel:(NSUInteger)level
            withBytes:(const void *)src bytesPerRow:(NSUInteger)row {
    transfer_texture(self, region, level, 0, (PectinStrides){row, 0}, src, NULL);
}
- (void)getBytes:(void *)dst bytesPerRow:(NSUInteger)row bytesPerImage:(NSUInteger)image
      fromRegion:(MTLRegion)region mipmapLevel:(NSUInteger)level slice:(NSUInteger)slice {
    transfer_texture(self, region, level, slice, (PectinStrides){row, image}, NULL, dst);
}
- (void)getBytes:(void *)dst bytesPerRow:(NSUInteger)row fromRegion:(MTLRegion)region mipmapLevel:(NSUInteger)level {
    transfer_texture(self, region, level, 0, (PectinStrides){row, 0}, NULL, dst);
}
@end

@implementation PectinV3DFunction
PECTIN_RESOLVE_FALLBACK
- (void)dealloc { if (_name) [_name release]; if (_airName) [_airName release]; free(_fcVals); [super dealloc]; }
- (NSString *)name { return _name; }
- (NSString *)label { return _name; }
- (void)setLabel:(NSString *)label { (void)label; }
- (id)device { return _device; }
- (NSUInteger)functionType {
    const char *s = _name ? [_name UTF8String] : NULL;
    if (s) {
        for (const char *p = s; *p; ++p) {
            if (p[0] == 'v' && p[1] == 'e' && p[2] == 'r' && p[3] == 't') return 1; /* Vertex */
            if (p[0] == 'f' && p[1] == 'r' && p[2] == 'a' && p[3] == 'g') return 2; /* Fragment */
        }
    }
    return 3; /* Kernel */
}
- (NSUInteger)patchType { return 0; }
- (NSInteger)patchControlPointCount { return -1; }
- (NSUInteger)options { return 0; }
- (id)vertexAttributes { id c = objc_getClass("NSArray"); return c ? [c performSelector:@selector(array)] : nil; }
- (id)stageInputAttributes { id c = objc_getClass("NSArray"); return c ? [c performSelector:@selector(array)] : nil; }
- (id)functionConstantsDictionary { id c = objc_getClass("NSDictionary"); return c ? [c performSelector:@selector(dictionary)] : nil; }
- (id)newArgumentEncoderWithBufferIndex:(NSUInteger)idx {
    (void)idx;
    PectinV3DArgumentEncoder *ae = [[PectinV3DArgumentEncoder alloc] init];
    ae->_device = _device;
    return ae;
}
- (const void *)bitCodeHash {
    /* Fixed marker shared by functions in the built-in library. */
    static const uint8_t h[32] = { 'P', 'E', 'C', 'T', 'I', 'N', 0, 1 };
    return h;
}
@end

/* bytes of a function constant value of MTLDataType 'type' (vectors packed); 0: not a type a
 * function constant can have */
static unsigned pectin_fc_size(NSUInteger type) {
    static const struct { unsigned dt, esz; } k[] = { {3, 4}, {16, 2}, {29, 4}, {33, 4}, {37, 2}, {41, 2},
                                                       {45, 1}, {49, 1}, {53, 1}, {81, 8}, {85, 8}, {121, 2} };
    for (size_t i = 0; i < sizeof(k) / sizeof(k[0]); ++i)
        if (type >= k[i].dt && type < k[i].dt + 4u) return k[i].esz * (unsigned)(type - k[i].dt + 1u);
    return 0;
}
static uint32_t pectin_fc_raw(const void *data, NSUInteger type) {
    uint32_t v = 0;
    if (!data) return 0;
    unsigned n = pectin_fc_size(type);
    memcpy(&v, data, n && n < 4u ? n : 4u);   /* the first 4 bytes, never past the value */
    return v;
}
static void pectin_fn_keep_value(PectinV3DFunction *fn, const char *name, int idx, NSUInteger type, const void *data) {
    const unsigned n = pectin_fc_size(type);
    if (!data || (!name && idx < 0)) return;
    if (!(fn->_fcValCount & 15)) {
        struct RvFcVal *nv = (struct RvFcVal *)realloc(fn->_fcVals, sizeof(struct RvFcVal) * (size_t)(fn->_fcValCount + 16));
        if (!nv) return;
        fn->_fcVals = nv;
    }
    struct RvFcVal *v = &fn->_fcVals[fn->_fcValCount++];
    memset(v, 0, sizeof(*v));
    if (name) snprintf(v->name, sizeof(v->name), "%s", name);
    v->index = idx;
    v->dt = (unsigned)type;
    v->size = n;
    if (n && n <= sizeof(v->bytes)) memcpy(v->bytes, data, n);
}
static void pectin_fn_capture_constants(PectinV3DFunction *fn, id vals) {
    if (!fn || !vals) return;
    for (int pass = 0; pass < 2; ++pass) {
        SEL sel = pass ? @selector(newNamedConstantArray) : @selector(newIndexedConstantArray);
        if (![vals respondsToSelector:sel]) continue;
        id arr = pass ? [vals newNamedConstantArray] : [vals newIndexedConstantArray];
        if (!arr) continue;
        NSUInteger n = [arr count];
        for (NSUInteger i = 0; i < n; ++i) {
            id e = [arr objectAtIndexedSubscript:i];
            if (!e || ![e respondsToSelector:@selector(dataType)] || ![e respondsToSelector:@selector(data)]) continue;
            NSUInteger type = [e dataType];
            const void *data = [e data];
            int idx = -1;
            if (!pass) {
                if ([e respondsToSelector:@selector(index)]) idx = (int)[e index];
                pectin_fn_keep_value(fn, NULL, idx, type, data);
            } else if ([e respondsToSelector:@selector(name)]) {
                NSString *nm = [e performSelector:@selector(name)];
                const char *c = nm ? [nm UTF8String] : NULL;
                pectin_fn_keep_value(fn, c, -1, type, data);
                /* its index is the AIR's declaration of that name: resolved when a pipeline is
                 * made from the function (mf_air_resolve_constants) */
            }
            if (idx < 0 || idx >= 128) continue;
            fn->_fc[idx] = pectin_fc_raw(data, type);
            fn->_fcSet[idx >> 6] |= 1ull << (idx & 63);
            ++fn->_fcCount;
        }
        [arr release];
    }
}
static id pectin_lib_new_fn_fc(PectinV3DLibrary *lib, NSString *name, id vals) {
    PectinV3DFunction *fn = [lib newFunctionWithName:name];
    if (fn && pectin_is_cls(fn, "PectinV3DFunction")) pectin_fn_capture_constants(fn, vals);
    return fn;
}

@implementation PectinV3DLibrary
PECTIN_RESOLVE_FALLBACK
- (void)dealloc { if (_label) [_label release]; [super dealloc]; }
- (id)newFunctionWithName:(NSString *)name {
    PectinV3DFunction *fn = [[PectinV3DFunction alloc] init];
    fn->_device = _device;
    fn->_rvSrc = _rvSrc;
    fn->_name = name ? [name retain] : [[NSString stringWithUTF8String:"kernel_main"] retain];
    return fn;
}
- (id)newFunctionWithName:(NSString *)name constantValues:(id)vals error:(NSError **)err {
    if (err) *err = nil; return pectin_lib_new_fn_fc(self, name, vals);
}
- (void)newFunctionWithName:(NSString *)name constantValues:(id)vals completionHandler:(void (^)(id, NSError *))handler {
    id fn = pectin_lib_new_fn_fc(self, name, vals);
    if (handler) pectin_invoke_block2((id)handler, fn, nil);
    if (fn) [fn release];
}
- (id)newFunctionWithName:(NSString *)name constantValues:(id)vals pipelineLibrary:(id)pl error:(NSError **)err {
    (void)pl; if (err) *err = nil; return pectin_lib_new_fn_fc(self, name, vals);
}
- (void)newFunctionWithName:(NSString *)name constantValues:(id)vals pipelineLibrary:(id)pl completionHandler:(void (^)(id, NSError *))handler {
    (void)pl;
    id fn = pectin_lib_new_fn_fc(self, name, vals);
    if (handler) pectin_invoke_block2((id)handler, fn, nil);
    if (fn) [fn release];
}
/* a function named 'name' made from library function 'base' (a specialised name) */
static id pectin_lib_new_fn_named(PectinV3DLibrary *lib, NSString *name, NSString *base, id vals) {
    PectinV3DFunction *fn = pectin_lib_new_fn_fc(lib, name ? name : base, vals);
    const char *n8 = name ? [name UTF8String] : NULL, *b8 = base ? [base UTF8String] : NULL;
    if (fn && n8 && b8 && strcmp(n8, b8) && pectin_is_cls(fn, "PectinV3DFunction")) fn->_airName = [base retain];
    return fn;
}
- (id)newFunctionWithName:(NSString *)name constantValues:(id)vals functionCache:(id)fc specializedName:(NSString *)sname error:(NSError **)err {
    (void)fc; if (err) *err = nil;
    return pectin_lib_new_fn_named(self, sname, name, vals);
}
- (id)newFunctionWithName:(NSString *)name constantValues:(id)vals options:(NSUInteger)opts error:(NSError **)err {
    (void)opts; if (err) *err = nil; return pectin_lib_new_fn_fc(self, name, vals);
}
- (id)newFunctionWithDescriptor:(id)desc error:(NSError **)err {
    if (err) *err = nil;
    NSString *nm = nil, *base = nil;
    if (desc && [desc respondsToSelector:@selector(specializedName)]) nm = [desc performSelector:@selector(specializedName)];
    if (desc && [desc respondsToSelector:@selector(name)]) base = [desc performSelector:@selector(name)];
    id vals = (desc && [desc respondsToSelector:@selector(constantValues)]) ? [desc performSelector:@selector(constantValues)] : nil;
    return pectin_lib_new_fn_named(self, nm, base, vals);
}
- (void)newFunctionWithDescriptor:(id)desc completionHandler:(void (^)(id, NSError *))handler {
    NSError *err = nil;
    id fn = [self newFunctionWithDescriptor:desc error:&err];
    if (handler) pectin_invoke_block2((id)handler, fn, err);
    if (fn) [fn release];
}
- (id)newIntersectionFunctionWithDescriptor:(id)desc error:(NSError **)err {
    return [self newFunctionWithDescriptor:desc error:err];
}
- (void)newIntersectionFunctionWithDescriptor:(id)desc completionHandler:(void (^)(id, NSError *))handler {
    [self newFunctionWithDescriptor:desc completionHandler:handler];
}
- (id)newExternFunctionWithName:(NSString *)name { return [self newFunctionWithName:name]; }
- (id)functionNames { id c = objc_getClass("NSArray"); return c ? [c performSelector:@selector(array)] : nil; }
- (NSInteger)type { return 0; }
- (NSString *)installName { return nil; }
- (BOOL)shaderValidationEnabled { return NO; }
- (id)device { return _device; }
- (BOOL)conformsToProtocol:(Protocol *)aProtocol {
    const char *pn = aProtocol ? protocol_getName(aProtocol) : "";
    if (pn && (strcmp(pn, "MTLLibrary") == 0 || strcmp(pn, "MTLLibrarySPI") == 0)) return YES;
    return [super conformsToProtocol:aProtocol];
}
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label { if (_label) [_label release]; _label = label ? [label retain] : nil; }
@end

@interface PectinV3DBinaryArchive : NSObject { @public PectinV3DDevice *_device; NSString *_label; BOOL _filled; } @end
@implementation PectinV3DBinaryArchive
PECTIN_RESOLVE_FALLBACK
- (void)dealloc { if (_label) [_label release]; [super dealloc]; }
- (id)device { return _device; }
- (BOOL)conformsToProtocol:(Protocol *)aProtocol {
    const char *pn = aProtocol ? protocol_getName(aProtocol) : "";
    if (pn && (strcmp(pn, "MTLBinaryArchive") == 0 || strcmp(pn, "MTLBinaryArchiveSPI") == 0)) return YES;
    return [super conformsToProtocol:aProtocol];
}
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label { if (_label) [_label release]; _label = label ? [label retain] : nil; }
- (BOOL)addRenderPipelineFunctionsWithDescriptor:(id)d error:(NSError **)e { (void)d; _filled = YES; if (e) *e = nil; return YES; }
- (BOOL)addComputePipelineFunctionsWithDescriptor:(id)d error:(NSError **)e { (void)d; _filled = YES; if (e) *e = nil; return YES; }
- (BOOL)addTileRenderPipelineFunctionsWithDescriptor:(id)d error:(NSError **)e { (void)d; _filled = YES; if (e) *e = nil; return YES; }
- (BOOL)addFunctionWithDescriptor:(id)d library:(id)l error:(NSError **)e { (void)d; (void)l; _filled = YES; if (e) *e = nil; return YES; }
- (BOOL)serializeToURL:(id)u error:(NSError **)e { (void)u; if (e) *e = nil; return YES; }
@end

@interface PectinV3DPipelineLibrary : NSObject { @public PectinV3DDevice *_device; NSString *_label; } @end
@implementation PectinV3DPipelineLibrary
PECTIN_RESOLVE_FALLBACK
- (void)dealloc { if (_label) [_label release]; [super dealloc]; }
- (id)device { return _device; }
- (BOOL)conformsToProtocol:(Protocol *)aProtocol {
    const char *pn = aProtocol ? protocol_getName(aProtocol) : "";
    if (pn && (strcmp(pn, "MTLPipelineLibrary") == 0 || strcmp(pn, "MTLPipelineLibrarySPI") == 0)) return YES;
    return [super conformsToProtocol:aProtocol];
}
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label { if (_label) [_label release]; _label = label ? [label retain] : nil; }
- (id)pipelineNames { id c = objc_getClass("NSArray"); return c ? [c performSelector:@selector(array)] : nil; }
- (BOOL)disableRunTimeCompilation { return NO; }
- (void)setDisableRunTimeCompilation:(BOOL)v { (void)v; }
- (id)newRenderPipelineStateWithName:(NSString *)n options:(NSUInteger)o reflection:(id *)r error:(NSError **)e {
    (void)n; (void)o; if (r) *r = nil; if (e) *e = nil;
    PectinV3DRenderPipelineState *pso = [[PectinV3DRenderPipelineState alloc] init];
    pso->_device = _device;
    return pso;
}
- (id)newComputePipelineStateWithName:(NSString *)n options:(NSUInteger)o reflection:(id *)r error:(NSError **)e {
    (void)n; (void)o; if (r) *r = nil; if (e) *e = nil;
    PectinV3DComputePipelineState *pso = [[PectinV3DComputePipelineState alloc] init];
    pso->_device = _device;
    return pso;
}
- (id)newRenderPipelineDescriptorWithName:(NSString *)n error:(NSError **)e {
    (void)n; if (e) *e = nil;
    id c = objc_getClass("MTLRenderPipelineDescriptor");
    return c ? [[c alloc] init] : nil;
}
- (id)newComputePipelineDescriptorWithName:(NSString *)n error:(NSError **)e {
    (void)n; if (e) *e = nil;
    id c = objc_getClass("MTLComputePipelineDescriptor");
    return c ? [[c alloc] init] : nil;
}
@end

/* the built-in library's self-test kernels: their own QPU code, dispatched by name */
static int rv_cs_selftest(const char *fn) {
    return fn && (!strcmp(fn, "cs_saxpy_f32") || !strcmp(fn, "pectin_cs_saxpy") || !strcmp(fn, "saxpy") ||
                  !strcmp(fn, "cs_fill_u32") || !strcmp(fn, "pectin_cs_fill") || !strcmp(fn, "fill_u32"));
}
@implementation PectinV3DComputePipelineState
PECTIN_RESOLVE_FALLBACK
- (void)dealloc {
    if (_rvLabel) [_rvLabel release];
    if (_mfcs) mfcs_pipeline_destroy((struct mfcs_pipeline *)_mfcs);
    if (_fnName) [_fnName release];
    [super dealloc];
}
- (id)device { return _device; }
/* AIR kernels: V3D runs 16-wide QPUs and workgroups of <= 256 invocations; a kernel that
 * only uses thread_position_in_grid takes any threadgroup up to 1024 (re-tiled by mfcs). */
/* a descriptor's maxTotalThreadsPerThreadgroup lowers it (Apple reports that value, e.g. 64 or 1000;
 * requiredThreadsPerThreadgroup leaves it alone - measured) */
- (NSUInteger)maxTotalThreadsPerThreadgroup {
    /* an app that names its limit gets it whenever such a group can run at all (MPSGraph: 512) */
    const NSUInteger own = _mfcs ? mfcs_pipeline_max_threads((struct mfcs_pipeline *)_mfcs) : 1024;
    const NSUInteger most = _mfcs ? mfcs_pipeline_most_threads((struct mfcs_pipeline *)_mfcs) : 1024;
    return !_rvMaxThreads ? own : _rvMaxThreads < most ? _rvMaxThreads : most;
}
- (NSUInteger)threadExecutionWidth { return _mfcs ? 16 : 32; }
- (NSUInteger)staticThreadgroupMemoryLength {
    return _mfcs ? mfcs_pipeline_static_shared((struct mfcs_pipeline *)_mfcs) : 0;
}
- (NSUInteger)imageblockMemoryLengthForDimensions:(MTLSize)dims {
    if (_mfcs) {
        uint32_t pb = mfcs_pipeline_imageblock_pixel_bytes((struct mfcs_pipeline *)_mfcs);
        return pb ? ((dims.width * dims.height * (NSUInteger)pb + 15u) & ~15u) : 0;
    }
    return dims.width * dims.height * 8u;
}
- (NSString *)label { return _rvLabel ? _rvLabel : _fnName; }
- (BOOL)supportIndirectCommandBuffers { return NO; }
- (BOOL)conformsToProtocol:(Protocol *)aProtocol {
    const char *pn = aProtocol ? protocol_getName(aProtocol) : "";
    if (pn && strcmp(pn, "MTLComputePipelineState") == 0) return YES;
    return [super conformsToProtocol:aProtocol];
}
@end

@interface NSObject (PectinMTLTypeHints)
- (id)members;
- (id)structType;
- (id)arrayType;
- (id)elementStructType;
- (id)elementArrayType;
- (NSUInteger)argumentIndex;
- (id)bufferStructType;
- (NSUInteger)bufferDataSize;
- (NSUInteger)bufferAlignment;
@end

/* How many argument ids a struct or an array takes. */
static NSUInteger argument_array_ids(id array);
static NSUInteger argument_struct_ids(id type) {
    NSUInteger ids = 1;
    id members = [type members];
    for (NSUInteger i = 0; i < [members count]; ++i) {
        id m = [members objectAtIndexedSubscript:i];
        const NSUInteger n = [m structType] ? argument_struct_ids([m structType]) : [m arrayType] ? argument_array_ids([m arrayType]) : 1;
        if ([m argumentIndex] + n > ids) ids = [m argumentIndex] + n;
    }
    return ids;
}
static NSUInteger argument_element_ids(id array) {
    return [array elementStructType] ? argument_struct_ids([array elementStructType])
         : [array elementArrayType] ? argument_array_ids([array elementArrayType]) : 1;
}
static NSUInteger argument_array_ids(id array) { return [array arrayLength] * argument_element_ids(array); }

/* The byte offset of an [[id(n)]] in a struct, or SIZE_MAX. */
static NSUInteger argument_type_offset(id type, NSUInteger index) {
    NSUInteger offset = 0;
    while (type) {
        id members = [type members], member = nil;
        for (NSUInteger i = 0; i < [members count]; ++i) {
            id m = [members objectAtIndexedSubscript:i];
            if ([m argumentIndex] <= index && (!member || [m argumentIndex] >= [member argumentIndex])) member = m;
        }
        if (!member) break;
        index -= [member argumentIndex];
        offset += [member offset];
        type = [member structType];
        for (id array = [member arrayType]; array; array = [array elementArrayType]) {
            const NSUInteger ids = argument_element_ids(array), element = ids ? index / ids : SIZE_MAX;
            if (element >= [array arrayLength]) return SIZE_MAX;
            index %= ids;
            offset += element * ([array stride] ? [array stride] : sizeof(uint64_t));   /* Metal gives resources no stride */
            type = [array elementStructType];
        }
        if (!type) return index ? SIZE_MAX : offset;
    }
    return SIZE_MAX;
}

static uint8_t *argument_field(PectinV3DArgumentEncoder *encoder, NSUInteger index, size_t size) {
    PectinV3DBuffer *buffer = encoder->_argBuf;
    if (buffer && encoder->_type)
        return pectin_argument_at(buffer->_contents, buffer->_length, encoder->_argOff,
                                  argument_type_offset(encoder->_type, index), size);
    return buffer ? pectin_argument_slot(buffer->_contents, buffer->_length, encoder->_argOff, index) : NULL;
}

@implementation PectinV3DArgumentEncoder
PECTIN_RESOLVE_FALLBACK
- (void)dealloc {
    if (_argBuf) [_argBuf release];
    if (_label) [_label release];
    [_type release];
    [super dealloc];
}
- (id)device { return _device; }
- (NSUInteger)encodedLength { return _type ? _size : PECTIN_ARGUMENT_BYTES; }
- (NSUInteger)alignment { return _type ? _align : PECTIN_ARGUMENT_ALIGN; }
- (void)setArgumentBuffer:(id)buf offset:(NSUInteger)off {
    pectin_assign_retained((id *)&_argBuf, buf, "PectinV3DBuffer");
    if (_argBuf) rv_buf_cpu(_argBuf);
    _argOff = off;
}
- (void)setArgumentBuffer:(id)buf startOffset:(NSUInteger)off arrayElement:(NSUInteger)el {
    [self setArgumentBuffer:buf offset:_type ? off + el * _size : pectin_argument_offset(off, el)];
}
- (void)setBuffer:(id)buf offset:(NSUInteger)off atIndex:(NSUInteger)idx {
    uint8_t *field = argument_field(self, idx, sizeof(uint64_t));
    if (field) pectin_encode(field, buf ? [(PectinV3DBuffer *)buf gpuAddress] + off : 0);
}
- (void)setBuffers:(const id *)bufs offsets:(const NSUInteger *)offs withRange:(NSRange)r {
    for (NSUInteger i = 0; i < r.length; ++i)
        [self setBuffer:(bufs ? bufs[i] : nil) offset:(offs ? offs[i] : 0) atIndex:r.location + i];
}
- (void)setTexture:(id)tex atIndex:(NSUInteger)idx {
    uint8_t *field = argument_field(self, idx, sizeof(uint64_t));
    if (field) pectin_encode(field, tex ? [(PectinV3DTexture *)tex gpuResourceID] : 0);
}
- (void)setTextures:(const id *)texs withRange:(NSRange)r {
    for (NSUInteger i = 0; i < r.length; ++i)
        [self setTexture:(texs ? texs[i] : nil) atIndex:r.location + i];
}
- (void)setSamplerState:(id)s atIndex:(NSUInteger)idx {
    uint8_t *field = argument_field(self, idx, sizeof(uint64_t));
    if (field) pectin_encode(field, s ? [(PectinV3DSamplerState *)s gpuResourceID] : 0);
}
- (void)setSamplerStates:(const id *)s withRange:(NSRange)r {
    for (NSUInteger i = 0; i < r.length; ++i)
        [self setSamplerState:(s ? s[i] : nil) atIndex:r.location + i];
}
- (void *)constantDataAtIndex:(NSUInteger)idx {
    uint8_t *field = argument_field(self, idx, 1);
    return field ? field : _scratch;
}
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label { if (_label) [_label release]; _label = label ? [label retain] : nil; }
@end

@implementation PectinV3DRenderPipelineState
PECTIN_RESOLVE_FALLBACK
- (void)dealloc {
    if (_label) [_label release];
    if (_vertName) [_vertName release];
    if (_fragName) [_fragName release];
    if (_mfrp) mfrp_pipeline_destroy((struct mfrp_pipeline *)_mfrp);
    free(_rvAir);
    if (_rvTileCs) [_rvTileCs release];
    [super dealloc];
}
- (id)device { return _device; }
/* tile render pipelines: the tile function's limits (0 for other pipelines, which have none) */
- (NSUInteger)maxTotalThreadsPerThreadgroup {
    return _rvTileCs ? [(PectinV3DComputePipelineState *)_rvTileCs maxTotalThreadsPerThreadgroup] : 0;
}
- (BOOL)threadgroupSizeMatchesTileSize { return _rvTileTgMatch; }
- (BOOL)conformsToProtocol:(Protocol *)aProtocol {
    const char *pn = aProtocol ? protocol_getName(aProtocol) : "";
    if (pn && (strcmp(pn, "MTLRenderPipelineState") == 0 || strcmp(pn, "MTLRenderPipelineStateSPI") == 0)) return YES;
    return [super conformsToProtocol:aProtocol];
}
- (NSString *)label { return _label; }
@end

@implementation PectinV3DDepthStencilState
PECTIN_RESOLVE_FALLBACK
- (id)device { return _device; }
@end

@implementation PectinV3DSamplerState
PECTIN_RESOLVE_FALLBACK
- (id)device { return _device; }
- (uint64_t)gpuResourceID {
    const PectinSampler s = {
        .normalized = _rvNormalized != 0, .min_linear = _rvMinLinear, .mag_linear = _rvMagLinear, .mip = _rvMip,
        .addr_s = _rvAddrS, .addr_t = _rvAddrT, .addr_r = _rvAddrR, .border = _rvBorder, .compare = _rvCompare,
        .aniso = _rvAniso, .lod_min = _rvLodMin, .lod_max = _rvLodMax,
    };
    return pectin_sampler_id(&s);
}
@end

/* a heap is one BO and its buffers are ranges of it, as on Apple's GPUs. Before, every buffer of a
 * heap had memory of its own: MetalPerformanceShaders places all of a graph's intermediate results in a few
 * heaps, again for every run, so a running network used up the kernel's BO table. WindowServer keeps
 * separate buffers (its compositor reads them on the CPU). A buffer that does not fit gets memory of its own. */
#define RV_HEAP_ALIGN 256u
static PectinV3DBuffer *rv_heap_back(PectinV3DHeap *h) {   /* locked */
    if (!h->_backTried) {
        h->_backTried = YES;
        if (!gIsWindowServer && gDev.useHwBo && h->_size) {
            h->_back = [[PectinV3DBuffer alloc] initWithDevice:h->_device conn:gDev.conn length:h->_size noMap:YES];
            if (h->_back && !h->_back->_rvNoMap) { [h->_back release]; h->_back = nil; }
        }
    }
    return h->_back;
}
static void rv_heap_release_range(PectinV3DHeap *h, NSUInteger off) {
    if (h->_type) return;
    rv_heap_lock(&h->_lock);
    for (NSUInteger i = 0; i < h->_nUsed; ++i)
        if (h->_used[i].off == off) {
            h->_usedSize -= h->_used[i].len;
            memmove(&h->_used[i], &h->_used[i + 1], (h->_nUsed - i - 1) * sizeof(h->_used[0]));
            --h->_nUsed;
            break;
        }
    rv_heap_unlock(&h->_lock);
}
/* the first gap of 'len' bytes (locked); *largest: the largest gap */
static BOOL rv_heap_gap(PectinV3DHeap *h, NSUInteger len, NSUInteger align, NSUInteger *off, NSUInteger *at, NSUInteger *largest) {
    NSUInteger pos = 0, big = 0;
    BOOL found = NO;
    for (NSUInteger i = 0; i <= h->_nUsed; ++i) {
        const NSUInteger a = (pos + align - 1) / align * align, end = i < h->_nUsed ? h->_used[i].off : h->_size;
        if (end > a && end - a > big) big = end - a;
        if (!found && end >= a && end - a >= len) { found = YES; *off = a; *at = i; }
        if (i < h->_nUsed) pos = h->_used[i].off + h->_used[i].len;
    }
    if (largest) *largest = big;
    return found;
}
/* QuartzCore takes every blur and shadow surface from a heap and releases it after use. The heap
 * keeps that memory (rv_heap_cache_limit) because a new BO is zeroed and mapped by the kernel.
 * The contents of a new heap texture are undefined in Metal, so nothing has to be cleared.
 * GPU work that still uses the memory needs no wait here. The queues order work by BO handle,
 * as for a texture that is drawn again, and the BO stays mapped. */
static void rv_heap_free_mem(const struct rv_heap_mem *m) {
    mfws_submit();   /* the open job may use it */
    mfcs_invalidate_bo(m->handle);
    rv_unmap_owned_bo(gDev.conn, m->handle, m->map);
    rv_release_bo(gDev.conn, m->handle);
}
static void rv_heap_drop_kept(PectinV3DHeap *h) {
    struct rv_heap_cache old;
    rv_heap_lock(&h->_lock);
    old = h->_kept;
    h->_kept.count = 0; h->_kept.bytes = 0; h->_kept.peak = h->_kept.used;
    rv_heap_unlock(&h->_lock);
    for (uint32_t i = 0; i < old.count; ++i) rv_heap_free_mem(&old.entry[i]);
}
static BOOL rv_heap_keep_texture(PectinV3DHeap *h, PectinV3DTexture *t) {
    rv_heap_lock(&h->_lock);
    h->_kept.used -= t->_rvHeapBytes;
    rv_heap_unlock(&h->_lock);
    if (!t->_boHandle || !t->_ownedBoMap || t->_uifBoHandle || t->_csMirH) return NO;
    const struct rv_heap_mem m = { .bytes = t->_rvHeapBytes, .map = t->_ownedBoMap,
        .handle = t->_boHandle, .va = t->_gpuVa,
        .cpu_dirty = t->_cpuDirty, .needs_cpu_sync = t->_gpuNeedsCpuSync,
        .width = (uint32_t)t->_width, .height = (uint32_t)t->_height, .format = (uint32_t)t->_pixelFormat,
        .gen = t->_contentGen, .before = t->_rvHeapBefore };
    struct rv_heap_mem old;
    for (;;) {
        rv_heap_lock(&h->_lock);
        const uint64_t limit = rv_heap_cache_limit(&h->_kept, h->_size);
        const BOOL full = rv_heap_cache_evict(&h->_kept, &m, limit, &old);
        const BOOL kept = !full && rv_heap_cache_keep(&h->_kept, &m, limit);
        rv_heap_unlock(&h->_lock);
        if (!full) return kept;
        rv_heap_free_mem(&old);
    }
}
static BOOL rv_heap_reuse(PectinV3DHeap *h, PectinV3DTexture *t) {
    struct rv_heap_mem m;
    rv_heap_lock(&h->_lock);
    const BOOL found = rv_heap_cache_take(&h->_kept, t->_allocationBytes, (uint32_t)t->_width, (uint32_t)t->_height,
                                          (uint32_t)t->_pixelFormat, &m);
    if (found) {
        rv_heap_cache_use(&h->_kept, m.bytes);
        t->_rvHeapBefore = h->_kept.last;
        h->_kept.last = m.handle;
    }
    rv_heap_unlock(&h->_lock);
    if (!found) return NO;
    t->_boHandle = m.handle; t->_gpuVa = m.va; t->_rvHeapBytes = m.bytes;
    t->_ownedBoMap = m.map; t->_contents = (void *)(uintptr_t)m.map;
    t->_cpuDirty = m.cpu_dirty; t->_gpuNeedsCpuSync = m.needs_cpu_sync;
    /* the old picture is still there */
    if (m.width == t->_width && m.height == t->_height && m.format == t->_pixelFormat && t->_rvLevels == 1 && m.gen)
        t->_contentGen = m.gen;
    return YES;
}
static id rv_heap_buffer(PectinV3DHeap *h, NSUInteger length, BOOL placed, NSUInteger off) {
    const NSUInteger len = ((length ? length : 4) + RV_HEAP_ALIGN - 1) & ~(NSUInteger)(RV_HEAP_ALIGN - 1);
    PectinV3DBuffer *b = nil;
    rv_heap_lock(&h->_lock);
    PectinV3DBuffer *back = rv_heap_back(h);
    BOOL ok = NO;
    if (back && placed) {
        ok = off <= h->_size && length <= h->_size - off;
    } else if (back) {
        NSUInteger at = 0;
        ok = rv_heap_gap(h, len, RV_HEAP_ALIGN, &off, &at, NULL);
        if (ok && h->_nUsed == h->_capUsed) {
            const NSUInteger nc = h->_capUsed ? 2 * h->_capUsed : 16;
            struct rv_span *ns = realloc(h->_used, nc * sizeof(*ns));
            if (ns) { h->_used = ns; h->_capUsed = nc; } else ok = NO;
        }
        if (ok) {
            memmove(&h->_used[at + 1], &h->_used[at], (h->_nUsed - at) * sizeof(h->_used[0]));
            h->_used[at].off = off; h->_used[at].len = len;
            ++h->_nUsed;
            h->_usedSize += len;
        }
    }
    if (ok) {
        b = [[PectinV3DBuffer alloc] init];
        b->_device = h->_device; b->_conn = back->_conn; b->_length = length ? length : 4;
        b->_boHandle = back->_boHandle; b->_gpuVa = back->_gpuVa + (uint32_t)off;
        b->_rvHeap = [h retain]; b->_rvHeapOff = off;
        /* a new BO is zero; memory of a heap holds whatever was there, as Metal says */
    }
    rv_heap_unlock(&h->_lock);
    return b;
}

@implementation PectinV3DHeap
PECTIN_RESOLVE_FALLBACK
- (void)dealloc { rv_heap_drop_kept(self); if (_label) [_label release]; if (_back) [_back release]; free(_used); [super dealloc]; }
- (id)device { return _device; }
- (NSUInteger)size { return _size ? _size : (64UL * 1024UL * 1024UL); }
- (NSUInteger)usedSize { return _usedSize; }
- (NSUInteger)currentAllocatedSize { return _size ? _size : _usedSize; }
- (NSUInteger)maxAvailableSizeWithAlignment:(NSUInteger)alignment {
    if (_type) return 0;
    if (gIsWindowServer || !_size) return (_size > _usedSize) ? (_size - _usedSize) : (16UL * 1024UL * 1024UL);
    NSUInteger off = 0, at = 0, big = 0;
    rv_heap_lock(&_lock);
    rv_heap_gap(self, 1, alignment > RV_HEAP_ALIGN ? alignment : RV_HEAP_ALIGN, &off, &at, &big);
    rv_heap_unlock(&_lock);
    return big & ~(NSUInteger)(RV_HEAP_ALIGN - 1);
}
- (NSUInteger)storageMode { return _storageMode; }
- (NSUInteger)cpuCacheMode { return _cpuCacheMode; }
- (NSUInteger)hazardTrackingMode { return _hazardTrackingMode; }
- (NSUInteger)protectionOptions { return 0; }
- (NSUInteger)type { return _type; }
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label { if (_label) [_label release]; _label = label ? [label retain] : nil; }
- (id)newBufferWithLength:(NSUInteger)length options:(NSUInteger)options {
    id b = _type ? nil : rv_heap_buffer(self, length, NO, 0);
    return b ? b : [_device newBufferWithLength:length options:options];
}
- (id)newBufferWithLength:(NSUInteger)length options:(NSUInteger)options offset:(NSUInteger)offset {
    id b = _type ? rv_heap_buffer(self, length, YES, offset) : nil;
    return b ? b : [_device newBufferWithLength:length options:options];
}
- (id)newTextureWithDescriptor:(id)desc { return [_device rvNewTexture:desc heap:gIsWindowServer && !_type ? self : nil]; }
- (id)newTextureWithDescriptor:(id)desc offset:(NSUInteger)offset { (void)offset; return [_device newTextureWithDescriptor:desc]; }
- (NSUInteger)setPurgeableState:(NSUInteger)state {
    if (state == 3 || state == 4) rv_heap_drop_kept(self);   /* volatile, empty */
    return state;
}
@end

@implementation PectinV3DFence
PECTIN_RESOLVE_FALLBACK
- (void)dealloc { if (_label) [_label release]; [super dealloc]; }
- (id)device { return _device; }
- (BOOL)conformsToProtocol:(Protocol *)aProtocol {
    const char *pn = aProtocol ? protocol_getName(aProtocol) : "";
    if (pn && (strcmp(pn, "MTLFence") == 0 || strcmp(pn, "MTLFenceSPI") == 0)) return YES;
    return [super conformsToProtocol:aProtocol];
}
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label { if (_label) [_label release]; _label = label ? [label retain] : nil; }
@end

/* MTLEvent / MTLSharedEvent.
 * - The value is read and written atomically; a shared event keeps it in a 16 KiB page made
 *   shareable by a mach memory entry. -newSharedEventHandle wraps that entry in Metal's own
 *   MTLSharedEventHandle (its -initWithSharedEvent: asks for -eventPort, -label, -labelTraceID:
 *   host-verify/handle_probe), so a handle passed over XPC reaches another process, whose
 *   -newSharedEventWithHandle: maps the same page.
 * - -notifyListener:atValue:block: runs the block on the listener's dispatch queue once the value
 *   reaches atValue: at once if it already has, when this process signals it, or - for a shared
 *   event, which another process can signal - when a poller (0.5 ms) sees the page change.
 * - -waitUntilSignaledValue:timeoutMS: waits for the value. */
extern kern_return_t mach_vm_allocate(mach_port_t task, mach_vm_address_t *addr, mach_vm_size_t size, int flags);
extern kern_return_t mach_make_memory_entry_64(mach_port_t task, uint64_t *size, uint64_t offset, int permission,
                                               mach_port_t *object_handle, mach_port_t parent_entry);
extern kern_return_t mach_vm_map(mach_port_t task, mach_vm_address_t *addr, mach_vm_size_t size, mach_vm_address_t mask,
                                 int flags, mach_port_t object, uint64_t offset, int copy, int cur_prot, int max_prot,
                                 unsigned inheritance);
extern kern_return_t mach_port_deallocate(mach_port_t task, mach_port_t name);
extern kern_return_t mach_port_mod_refs(mach_port_t task, mach_port_t name, uint32_t right, int32_t delta);
extern int usleep(uint32_t usec);
#define RV_EVENT_PAGE 16384u
@interface NSObject (PectinMTLEventHints)
- (id)dispatchQueue;
- (mach_port_t)eventPort;
- (id)initWithSharedEvent:(id)ev;
@end
struct rv_ev_listen {
    PectinV3DEvent *ev; /* retained */
    uint64_t at;
    id queue;             /* retained dispatch queue */
    id block;             /* copied void (^)(id<MTLSharedEvent>, uint64_t) */
    void (*fn)(void *, uint64_t); /* or a C callback (deferred command buffers) */
    void *ctx;
    struct rv_ev_listen *next;
};
struct rv_ev_note { PectinV3DEvent *ev; id block; id queue; uint64_t value; void (*fn)(void *, uint64_t); void *ctx; };
static struct rv_ev_listen *gEvListen = NULL;
static pectin_unfair_lock gEvLock = PECTIN_UNFAIR_LOCK_INIT;
static inline void rv_ev_lock(void) { os_unfair_lock_lock(&gEvLock); }
static inline void rv_ev_unlock(void) { os_unfair_lock_unlock(&gEvLock); }
static void rv_ev_note_work(void *ctx) {
    struct rv_ev_note *n = (struct rv_ev_note *)ctx;
    if (n->fn) {
        n->fn(n->ctx, n->value);
    } else {
        struct pectin_block_literal *b = (struct pectin_block_literal *)n->block;
        uintptr_t fn = (uintptr_t)b->invoke & 0x00007FFFFFFFFFFFULL;
        if (fn) ((void (*)(void *, id, uint64_t))fn)(b, n->ev, n->value);
        [n->block release];
    }
    [n->queue release];
    [n->ev release];
    free(n);
}
static void rv_ev_post(struct rv_ev_listen *l, uint64_t value) {
    struct rv_ev_note *n = (struct rv_ev_note *)calloc(1, sizeof(*n));
    if (!n) return;
    n->ev = l->ev; n->block = l->block; n->queue = l->queue; n->value = value; n->fn = l->fn; n->ctx = l->ctx;
    dispatch_async_f(l->queue ? (PectinDispatchQueue)l->queue : dispatch_get_global_queue(0, 0), n, rv_ev_note_work);
    free(l);
}
/* Posts the listeners whose value has been reached; ev NULL: those of every shared event (poller).
 * Returns the number of shared-event listeners still waiting. */
static int rv_ev_fire(PectinV3DEvent *ev) {
    struct rv_ev_listen *due = NULL;
    int sharedLeft = 0;
    rv_ev_lock();
    for (struct rv_ev_listen **pp = &gEvListen; *pp;) {
        struct rv_ev_listen *l = *pp;
        if ((ev ? l->ev == ev : l->ev->_shared) && rv_event_value(l->ev) >= l->at) {
            *pp = l->next;
            l->next = due;
            due = l;
            continue;
        }
        if (l->ev->_shared) ++sharedLeft;
        pp = &l->next;
    }
    rv_ev_unlock();
    while (due) {
        struct rv_ev_listen *n = due->next;
        rv_ev_post(due, rv_event_value(due->ev));
        due = n;
    }
    return sharedLeft;
}
static void rv_ev_watch_shared(void *ctx) {
    PectinV3DEvent *e = (PectinV3DEvent *)ctx;
    for (;;) {
        rv_ev_fire(e);
        uint64_t cur = rv_event_value(e);
        rv_ev_lock();
        int left = 0, due = 0;
        for (struct rv_ev_listen *l = gEvListen; l; l = l->next) {
            if (l->ev == e) {
                left = 1;
                if (cur >= l->at) { due = 1; break; }
            }
        }
        if (!left) e->_watching = NO;
        rv_ev_unlock();
        if (!left) { [e release]; return; }
        if (due) continue;
        os_sync_wait_on_address((void *)e->_val, cur, sizeof(uint64_t), PECTIN_SYNC_WAIT_SHARED);
    }
}
static void rv_event_signal(PectinV3DEvent *e, uint64_t v, BOOL onlyRaise) {
    if (!e) return;
    volatile uint64_t *p = e->_val ? e->_val : &e->_signaledValue;
    if (onlyRaise) {
        uint64_t cur = __atomic_load_n(p, __ATOMIC_ACQUIRE);
        while (v > cur && !__atomic_compare_exchange_n(p, &cur, v, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) { }
    } else {
        __atomic_store_n(p, v, __ATOMIC_RELEASE);
    }
    os_sync_wake_by_address_all((void *)p, sizeof(uint64_t), e->_shared ? PECTIN_SYNC_WAKE_SHARED : PECTIN_SYNC_WAKE_NONE);
    if (gEvListen) rv_ev_fire(e);
}
/* A shared event over a page: a new one (port 0) or the page of another process's event */
static BOOL rv_event_make_shared(PectinV3DEvent *e, mach_port_t port) {
    mach_vm_address_t a = 0;
    if (port) {
        if (mach_vm_map(mach_task_self_, &a, RV_EVENT_PAGE, 0, 1 /* VM_FLAGS_ANYWHERE */, port, 0, 0,
                        3, 3 /* read | write */, 2 /* VM_INHERIT_NONE */) != KERN_SUCCESS || !a)
            return NO;
        mach_port_mod_refs(mach_task_self_, port, 0 /* MACH_PORT_RIGHT_SEND */, 1);
        e->_entry = port;
    } else {
        if (mach_vm_allocate(mach_task_self_, &a, RV_EVENT_PAGE, 1) != KERN_SUCCESS || !a) return NO;
        uint64_t sz = RV_EVENT_PAGE;
        mach_port_t me = 0;
        if (mach_make_memory_entry_64(mach_task_self_, &sz, a, 3, &me, 0) != KERN_SUCCESS || !me) {
            mach_vm_deallocate(mach_task_self_, a, RV_EVENT_PAGE);
            return NO;
        }
        e->_entry = me;
    }
    e->_page = (void *)(uintptr_t)a;
    e->_val = (volatile uint64_t *)e->_page;
    e->_shared = YES;
    return YES;
}

/* fn(ctx, value) runs on a global dispatch queue once e reaches at (at once if it has); shared
 * events changed by another process are seen by the poller, as for notifyListener: */
static void rv_event_when(PectinV3DEvent *e, uint64_t at, void (*fn)(void *, uint64_t), void *ctx) {
    struct rv_ev_listen *l = (struct rv_ev_listen *)calloc(1, sizeof(*l));
    if (!l) { fn(ctx, rv_event_value(e)); return; }
    l->ev = [e retain];
    l->at = at;
    l->fn = fn;
    l->ctx = ctx;
    if (rv_event_value(e) >= at) { rv_ev_post(l, rv_event_value(e)); return; }
    BOOL watch = NO;
    rv_ev_lock();
    l->next = gEvListen;
    gEvListen = l;
    if (e->_shared && !e->_watching) { e->_watching = YES; [e retain]; watch = YES; }
    rv_ev_unlock();
    if (watch) dispatch_async_f(dispatch_get_global_queue(0, 0), e, rv_ev_watch_shared);
    rv_ev_fire(e); /* signalled between the check and the insert */
}

@implementation PectinV3DEvent
PECTIN_RESOLVE_FALLBACK
- (void)dealloc {
    if (_page) mach_vm_deallocate(mach_task_self_, (mach_vm_address_t)(uintptr_t)_page, RV_EVENT_PAGE);
    if (_entry) mach_port_deallocate(mach_task_self_, _entry);
    if (_label) [_label release];
    [super dealloc];
}
- (BOOL)conformsToProtocol:(Protocol *)aProtocol {
    const char *pn = aProtocol ? protocol_getName(aProtocol) : "";
    if (pn && (strcmp(pn, "MTLEvent") == 0 || (_shared && strcmp(pn, "MTLSharedEvent") == 0))) return YES;
    return [super conformsToProtocol:aProtocol];
}
- (id)device { return _device; }
- (uint64_t)signaledValue { return rv_event_value(self); }
- (void)setSignaledValue:(uint64_t)val { rv_event_signal(self, val, NO); }
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label { if (_label) [_label release]; _label = label ? [label retain] : nil; }
- (uint64_t)labelTraceID { return 0; }
- (mach_port_t)eventPort { return _entry; }
- (id)newSharedEventHandle {
    if (!_shared || !_entry) return nil;
    id cls = objc_getClass("MTLSharedEventHandle");
    return cls ? [[cls alloc] initWithSharedEvent:self] : nil;
}
- (void)notifyListener:(id)listener atValue:(uint64_t)value block:(id)block {
    if (!block) return;
    struct rv_ev_listen *l = (struct rv_ev_listen *)calloc(1, sizeof(*l));
    if (!l) return;
    l->ev = [self retain];
    l->at = value;
    id q = listener && [listener respondsToSelector:@selector(dispatchQueue)] ? [listener dispatchQueue] : nil;
    l->queue = q ? [q retain] : nil;
    l->block = [block copy];
    if (rv_event_value(self) >= value) { rv_ev_post(l, rv_event_value(self)); return; }
    BOOL watch = NO;
    rv_ev_lock();
    l->next = gEvListen;
    gEvListen = l;
    if (_shared && !_watching) { _watching = YES; [self retain]; watch = YES; }
    rv_ev_unlock();
    if (watch) dispatch_async_f(dispatch_get_global_queue(0, 0), self, rv_ev_watch_shared);
    rv_ev_fire(self); /* signalled between the check and the insert */
}
- (BOOL)waitUntilSignaledValue:(uint64_t)value timeoutMS:(uint64_t)ms {
    volatile uint64_t *p = _val ? _val : &_signaledValue;
    const uint32_t flags = _shared ? PECTIN_SYNC_WAIT_SHARED : PECTIN_SYNC_WAIT_NONE;
    const double end = ms == ~0ull ? 0.0 : rv_host_seconds() + (double)ms * 1e-3;
    for (;;) {
        uint64_t cur = __atomic_load_n(p, __ATOMIC_ACQUIRE);
        if (cur >= value) return YES;
        if (ms == ~0ull) {
            os_sync_wait_on_address((void *)p, cur, sizeof(uint64_t), flags);
        } else {
            double rem = end - rv_host_seconds();
            if (rem <= 0.0) return NO;
            uint64_t ns = (uint64_t)(rem * 1e9);
            if (!ns) ns = 1u;
            os_sync_wait_on_address_with_timeout((void *)p, cur, sizeof(uint64_t), flags, PECTIN_CLOCK_MACH_ABS, ns);
        }
    }
}
@end

/* the blit copies' GPU work (defined with the built-in kernels, PectinBuiltinKernels) */
static void rv_blit_fail(PectinV3DCommandBuffer *cb, const char *what, const char *why);
static void rv_app_sampler(struct mfcs_sampler *ms, id so);
static void rv_app_sampler_lod(struct mfcs_sampler *ms, id so, float lo, float hi);
static int rv_tex_region_why(PectinV3DTexture *t, NSUInteger slice, NSUInteger level, MTLOrigin o, MTLSize sz,
                             const char *side, char *why, size_t whyLen);
static PectinV3DBuffer *rv_tex_mem(PectinV3DTexture *t, NSUInteger level, NSUInteger x, NSUInteger y, NSUInteger rowBytes,
                                     NSUInteger rows, BOOL writes, NSUInteger *off, NSUInteger *pitch, int *host,
                                     char *why, size_t whyLen);
static void rv_tex_s8_store(PectinV3DTexture *t, NSUInteger level, NSUInteger x, NSUInteger y, NSUInteger rowBytes,
                            NSUInteger rows, PectinV3DBuffer *b, NSUInteger pitch);
static void rv_blit_tex_wrote(PectinV3DTexture *t, int host, BOOL done);
static BOOL rv_blit_decode(PectinV3DCommandBuffer *cb, PectinV3DTexture *t, NSUInteger level, NSUInteger img, MTLOrigin o,
                           NSUInteger w, NSUInteger h, char *why, size_t whyLen);
static BOOL rv_blit_copy_rows(PectinV3DCommandBuffer *cb, PectinV3DBuffer *dst, NSUInteger dOff, NSUInteger dPitch,
                              PectinV3DBuffer *src, NSUInteger sOff, NSUInteger sPitch, NSUInteger rowBytes,
                              NSUInteger rows, char *why, size_t whyLen);
static BOOL rv_submit_tfu_v2(uint32_t conn, const PectinTfuJob *tfu,
                             uint32_t srcBo, uint32_t dstBo, uint64_t *outUs) {
    if (!conn || !tfu) return NO;
    PectinQueuedTfu req;
    memset(&req, 0, sizeof(req));
    req.tfu = *tfu;
    req.flags = PECTIN_JOB_CACHE_SYNC;
    if (srcBo) req.bo_handles[req.bo_count++] = srcBo;
    if (dstBo && dstBo != srcBo) req.bo_handles[req.bo_count++] = dstBo;
    uint64_t seq = 0;
    uint32_t oc = 1;
    const double t0 = rv_host_seconds();
    if (IOConnectCallMethod(conn, PECTIN_SUBMIT_TFU2, NULL, 0, &req, sizeof(req),
                            &seq, &oc, NULL, NULL) == KERN_SUCCESS && seq != 0) {
        const uint64_t in[2] = { seq, 2000000ULL };
        uint64_t st[PECTIN_QUEUE_WORDS];
        uint32_t stc = PECTIN_QUEUE_WORDS;
        if (IOConnectCallScalarMethod(conn, PECTIN_WAIT_SEQNO, in, 2, st, &stc) == KERN_SUCCESS) {
            if (outUs) *outUs = (uint64_t)((rv_host_seconds() - t0) * 1e6);
            return YES;
        }
    }
    return NO;
}
@implementation PectinV3DBlitCommandEncoder
PECTIN_APP_FALLBACK("blit command encoder")
- (void)rvUnsupported:(const char *)m { rv_blit_fail(_cb, m, "(the command buffer fails)"); }
- (void)dealloc { if (_label) [_label release]; [super dealloc]; }
- (id)device { return _cb ? (id)_cb->_device : nil; }
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)l { if (l) [l retain]; if (_label) [_label release]; _label = l; }
- (void)pushDebugGroup:(NSString *)s { (void)s; }
- (void)popDebugGroup { }
- (void)insertDebugSignpost:(NSString *)s { (void)s; }
/* Fences and queue barriers order this encoder's work after earlier encoders'; every encoder here
 * runs to completion, in order, before the next one starts (copies and fills are synchronous, a
 * render pass runs at its -endEncoding, each compute dispatch is one CSD job waited for): nothing
 * to wait for. */
- (void)updateFence:(id)f { (void)f; }
- (void)waitForFence:(id)f { (void)f; }
- (void)barrierAfterQueueStages:(NSUInteger)a beforeStages:(NSUInteger)b { (void)a; (void)b; }
/* Layout hints: a texture here has one layout (raster rows in shared memory) for the CPU and the
 * GPU alike, so there is nothing to convert. */
- (void)optimizeContentsForGPUAccess:(id)t { (void)t; }
- (void)optimizeContentsForGPUAccess:(id)t slice:(NSUInteger)s level:(NSUInteger)l { (void)t; (void)s; (void)l; }
- (void)optimizeContentsForCPUAccess:(id)t { (void)t; }
- (void)optimizeContentsForCPUAccess:(id)t slice:(NSUInteger)s level:(NSUInteger)l { (void)t; (void)s; (void)l; }
/* a texture's GPU writes are in its shared memory when the job that made them has finished (the
 * caches are synchronised at the end of each job), as -synchronizeResource: */
- (void)synchronizeTexture:(id)t slice:(NSUInteger)s level:(NSUInteger)l { (void)t; (void)s; (void)l; }
/* The copies run on the GPU (rv_blit_copy_rows: kernel pectin_copy_bytes on V3D, see the
 * PectinBuiltinKernels category - the plug-in's textures are raster memory, so each copy is rows
 * of bytes, a copy of the bits whatever the pixel format); WindowServer's compositor copy
 * (rv_gpu_blit_tex) and the TFU's copies of large aligned blocks stay first where they apply.
 * In order and synchronous, like the other blit commands. What Metal does not allow - a region
 * outside a texture level or buffer, another slice of a 2D texture, pixel formats of another
 * size - and what cannot run fail the command buffer with the reason; nothing is copied on the
 * CPU. */
- (void)copyFromBuffer:(PectinV3DBuffer *)src sourceOffset:(NSUInteger)srcOff
              toBuffer:(PectinV3DBuffer *)dst destinationOffset:(NSUInteger)dstOff
                  size:(NSUInteger)size {
    if (!_cb || !size) return;
    char why[300];
    why[0] = 0;
    if (!pectin_is_cls(src, "PectinV3DBuffer") || !pectin_is_cls(dst, "PectinV3DBuffer")) {
        snprintf(why, sizeof(why), "the %s is not a V3D buffer", pectin_is_cls(src, "PectinV3DBuffer") ? "destination" : "source");
    } else if (srcOff > src->_length || size > src->_length - srcOff) {
        snprintf(why, sizeof(why), "source range %lu+%lu is outside the %lu-byte buffer", (unsigned long)srcOff,
                 (unsigned long)size, (unsigned long)src->_length);
    } else if (dstOff > dst->_length || size > dst->_length - dstOff) {
        snprintf(why, sizeof(why), "destination range %lu+%lu is outside the %lu-byte buffer", (unsigned long)dstOff,
                 (unsigned long)size, (unsigned long)dst->_length);
    } else {
        mfws_flush();
        if (src->_boHandle && dst->_boHandle && src->_gpuVa && dst->_gpuVa) {
            if ((srcOff & 3u) == 0 && (dstOff & 3u) == 0 && (size & 3u) == 0 && size >= 1024) {
                uint32_t pixels = (uint32_t)(size >> 2);
                uint32_t w = (pixels >= 1024 && (pixels % 1024) == 0) ? 1024u :
                             (pixels >= 256  && (pixels % 256)  == 0) ? 256u : 64u;
                uint32_t h = pixels / w;
                if (h > 0 && h <= 16384 && (uint64_t)w * h == pixels) {
                    PectinTfuJob tfu;
                    memset(&tfu, 0, sizeof(tfu));
                    tfu.iia  = src->_gpuVa + (uint32_t)srcOff;
                    tfu.iis  = w;
                    tfu.ioa  = dst->_gpuVa + (uint32_t)dstOff;
                    tfu.ios  = (h << 16) | w;
                    tfu.ioc  = (w << 16);
                    tfu.icfg = (101u << 16);
                    uint64_t dtUs = 0;
                    if (rv_submit_tfu_v2(_cb->_conn, &tfu, src->_boHandle, dst->_boHandle, &dtUs)) {
                        _cb->_gpuDurationSec += (double)dtUs / 1e6;
                        return;
                    }
                }
            }
        }
        (void)rv_blit_copy_rows(_cb, dst, dstOff, 0, src, srcOff, 0, size, 1, why, sizeof(why));
    }
    if (why[0]) rv_blit_fail(_cb, "copyFromBuffer:sourceOffset:toBuffer:destinationOffset:size:", why);
}
- (void)copyFromTexture:(PectinV3DTexture *)src sourceSlice:(NSUInteger)ss sourceLevel:(NSUInteger)sl
           sourceOrigin:(MTLOrigin)so sourceSize:(MTLSize)sz
              toTexture:(PectinV3DTexture *)dst destinationSlice:(NSUInteger)ds destinationLevel:(NSUInteger)dl
      destinationOrigin:(MTLOrigin)do_ {
    if (gIsWindowServer && src && dst) {
        static int sBlitLogs = 0;
        if (sBlitLogs < 40) {
            ++sBlitLogs;
            RV_LOG("blit copyTex %lux%lu/%lu (%lu,%lu)+%lux%lu -> %lux%lu/%lu (%lu,%lu) lvl %lu->%lu",
                   (unsigned long)src->_width, (unsigned long)src->_height, (unsigned long)src->_pixelFormat,
                   (unsigned long)so.x, (unsigned long)so.y, (unsigned long)sz.width, (unsigned long)sz.height,
                   (unsigned long)dst->_width, (unsigned long)dst->_height, (unsigned long)dst->_pixelFormat,
                   (unsigned long)do_.x, (unsigned long)do_.y, (unsigned long)sl, (unsigned long)dl);
        }
    }
    if (!_cb) return;
    char why[300];
    why[0] = 0;
    if (!pectin_is_cls(src, "PectinV3DTexture") || !pectin_is_cls(dst, "PectinV3DTexture")) {
        snprintf(why, sizeof(why), "the %s is not a V3D texture", pectin_is_cls(src, "PectinV3DTexture") ? "destination" : "source");
    } else if (!sz.width || !sz.height || !sz.depth) {
        return;   /* an empty region: nothing to copy */
    } else if (rv_tex_zs(src) != rv_tex_zs(dst)) {
        snprintf(why, sizeof(why), "pixel formats %lu and %lu: a texture with depth and stencil is only copied to another one",
                 (unsigned long)src->_pixelFormat, (unsigned long)dst->_pixelFormat);
    } else if (!rv_tex_zs(src) && (!pectin_same_block(src->_pixelFormat, dst->_pixelFormat) ||
                                   pectin_bpp(src->_pixelFormat) != pectin_bpp(dst->_pixelFormat))) {
        snprintf(why, sizeof(why), "pixel formats %lu and %lu have pixels of another size", (unsigned long)src->_pixelFormat,
                 (unsigned long)dst->_pixelFormat);
    } else if ((src->_rvKind == RV_TEX_2D_MS) != (dst->_rvKind == RV_TEX_2D_MS)) {
        snprintf(why, sizeof(why), "a copy between a 4x and a single-sampled texture (Metal copies between textures of the "
                 "same sample count)");
    } else if (rv_tex_region_why(src, ss, sl, so, sz, "source", why, sizeof(why)) ||
               rv_tex_region_why(dst, ds, dl, do_, sz, "destination", why, sizeof(why))) {
        /* why says */
    } else if (rv_tex_zs(src)) {   /* as Apple: only the stencil if one side is a stencil view */
        for (int stencil = src->_pixelFormat == 261 || dst->_pixelFormat == 261; stencil < 2 && !_cb->_rvErr[0]; ++stencil) {
            PectinV3DTexture *from = rv_tex_zs_part(src, stencil, sl, ss), *to = rv_tex_zs_part(dst, stencil, dl, ds);
            [self copyFromTexture:from sourceSlice:0 sourceLevel:0 sourceOrigin:so sourceSize:sz
                        toTexture:to destinationSlice:0 destinationLevel:0 destinationOrigin:do_];
            [from release];
            [to release];
        }
    } else if (src->_rvKind == RV_TEX_2D_MS) {
        /* 4x to 4x: a pixel's samples are a 2x2 block of the stored rows (_rvKind), so the
         * region's samples are the rows of the region scaled by 2 */
        const NSUInteger bpp = pectin_bpp(dst->_pixelFormat), w2 = 2 * sz.width, h2 = 2 * sz.height;
        mfws_flush();
        NSUInteger sOff = 0, sPitch = 0, dOff = 0, dPitch = 0;
        int sHost = 0, dHost = 0;
        PectinV3DBuffer *sm = rv_tex_mem(src, 0, 2 * so.x, 2 * so.y, w2 * bpp, h2, NO, &sOff, &sPitch, &sHost, why,
                                           sizeof(why));
        PectinV3DBuffer *dm = sm ? rv_tex_mem(dst, 0, 2 * do_.x, 2 * do_.y, w2 * bpp, h2, YES, &dOff, &dPitch, &dHost,
                                                why, sizeof(why)) : nil;
        if (dm) {
            const BOOL done = rv_blit_copy_rows(_cb, dm, dOff, dPitch, sm, sOff, sPitch, w2 * bpp, h2, why, sizeof(why));
            if (done) rv_tex_s8_store(dst, 0, 2 * do_.x, 2 * do_.y, w2 * bpp, h2, dm, dPitch);
            rv_blit_tex_wrote(dst, dHost, done);
        }
        [sm release];
        [dm release];
    } else if (sl == 0 && dl == 0 && rv_img0(src, ss, so, sz) && rv_img0(dst, ds, do_, sz) && gIsWindowServer &&
               rv_gpu_blit_tex(src, so.x, so.y, sz.width, sz.height, dst, do_.x, do_.y)) {
        dst->_srcKind |= 4;
        rv_cs_mark(dst->_contents, 0);
        int rank = pectin_present_rank(dst);
        if (rank > _cb->_presentRank) {
            if (_cb->_presentTex) [_cb->_presentTex release];
            _cb->_presentTex = [dst retain];
            _cb->_presentRank = rank;
        } else if (rank == 0) {
            pectin_note_present_reject(dst, "blit");
        }
        return;
    } else {
        const PectinBlock block = pectin_block(dst->_pixelFormat);
        const NSUInteger w = pectin_blocks(sz.width, block.width), h = pectin_blocks(sz.height, block.height);
        const NSUInteger bpp = pectin_bpp(dst->_pixelFormat);
        BOOL done = NO;
        mfws_flush();
        // The TFU takes 64-byte aligned addresses. Other starts take the copy below.
        const uint64_t sVa = (uint64_t)src->_gpuVa + rv_tex_gpu_offset(src);
        const uint64_t dVa = (uint64_t)dst->_gpuVa + rv_tex_gpu_offset(dst);
        if (sl == 0 && dl == 0 && rv_img0(src, ss, so, sz) && rv_img0(dst, ds, do_, sz) && src->_boHandle && dst->_boHandle &&
            src->_gpuVa && dst->_gpuVa && so.x == 0 && so.y == 0 && do_.x == 0 && do_.y == 0 && bpp == 4 &&
            !((sVa | dVa) & 63u) && sVa <= UINT32_MAX && dVa <= UINT32_MAX) {
            PectinTfuJob tfu;
            memset(&tfu, 0, sizeof(tfu));
            tfu.iia = (uint32_t)sVa; tfu.iis = (uint32_t)(src->_pitch >> 2);
            tfu.ioa = (uint32_t)dVa; tfu.ios = ((uint32_t)h << 16) | (uint32_t)w;
            tfu.ioc = ((uint32_t)(dst->_pitch >> 2)) << 16;
            tfu.icfg = (101u << 16);
            uint64_t dtUs = 0;
            if (rv_submit_tfu_v2(_cb->_conn, &tfu, src->_boHandle, dst->_boHandle, &dtUs)) {
                _cb->_gpuDurationSec += (double)dtUs / 1e6;
                rv_tex_mark_gpu_wrote(dst, 0);
                return;
            }
        }
        /* image by image (array slice / cube face, or depth planes of 3D textures): the rows of
         * image k of a level are rows k * height.. of that level */
        done = YES;
        for (NSUInteger k = 0; k < sz.depth && done; ++k) {
            const NSUInteger si = rv_img_of(src, ss, so, k), di = rv_img_of(dst, ds, do_, k);
            NSUInteger sOff = 0, sPitch = 0, dOff = 0, dPitch = 0;
            int sHost = 0, dHost = 0;
            PectinV3DBuffer *sm = rv_tex_mem(src, sl, so.x, si * rv_lvl_h(src, sl) + so.y, w * bpp, h, NO, &sOff, &sPitch,
                                               &sHost, why, sizeof(why));
            PectinV3DBuffer *dm = sm ? rv_tex_mem(dst, dl, do_.x, di * rv_lvl_h(dst, dl) + do_.y, w * bpp, h, YES, &dOff,
                                                    &dPitch, &dHost, why, sizeof(why)) : nil;
            done = NO;
            if (dm) {
                done = rv_blit_copy_rows(_cb, dm, dOff, dPitch, sm, sOff, sPitch, w * bpp, h, why, sizeof(why));
                if (done) rv_tex_s8_store(dst, dl, do_.x, di * rv_lvl_h(dst, dl) + do_.y, w * bpp, h, dm, dPitch);
                rv_blit_tex_wrote(dst, dHost, done);
                rv_tex_blocks_wrote(dst, dl, di);
                if (done && dst->_rvDecoded) {
                    const NSUInteger right = rv_lvl_w(dst, dl) - do_.x, below = rv_lvl_h(dst, dl) - do_.y;
                    done = rv_blit_decode(_cb, dst, dl, di, do_, w * 4u < right ? w * 4u : right,
                                          h * 4u < below ? h * 4u : below, why, sizeof(why));
                }
            }
            [sm release];
            [dm release];
        }
        if (done && dl == 0) {
            dst->_srcKind |= 4;
            int rank = pectin_present_rank(dst);
            if (rank > _cb->_presentRank) {
                if (_cb->_presentTex) [_cb->_presentTex release];
                _cb->_presentTex = [dst retain];
                _cb->_presentRank = rank;
            } else if (rank == 0) {
                pectin_note_present_reject(dst, "blit");
            }
            if (gIsWindowServer) {
                PECTIN_TRACE("blitTex %lux%lu(pf=%lu,nz=%lu) -> %lux%lu(pf=%lu,io=%p)",
                            (unsigned long)src->_width, (unsigned long)src->_height, (unsigned long)src->_pixelFormat,
                            (unsigned long)pectin_sample_nz(src),
                            (unsigned long)dst->_width, (unsigned long)dst->_height, (unsigned long)dst->_pixelFormat,
                            dst->_iosurface);
            }
        }
    }
    if (why[0]) rv_blit_fail(_cb, "copyFromTexture:...toTexture:", why);
}
- (void)copyFromBuffer:(PectinV3DBuffer *)src sourceOffset:(NSUInteger)srcOff
     sourceBytesPerRow:(NSUInteger)sbpr sourceBytesPerImage:(NSUInteger)sbpi
            sourceSize:(MTLSize)sz toTexture:(PectinV3DTexture *)dst
      destinationSlice:(NSUInteger)ds destinationLevel:(NSUInteger)dl
     destinationOrigin:(MTLOrigin)do_ {
    [self copyFromBuffer:src sourceOffset:srcOff sourceBytesPerRow:sbpr sourceBytesPerImage:sbpi
              sourceSize:sz toTexture:dst destinationSlice:ds destinationLevel:dl destinationOrigin:do_ options:0];
}
/* MTLBlitOption picks the depth (1) or the stencil (2) of a texture with both. As Apple: the depth without it. */
- (void)copyFromBuffer:(PectinV3DBuffer *)src sourceOffset:(NSUInteger)srcOff
     sourceBytesPerRow:(NSUInteger)sbpr sourceBytesPerImage:(NSUInteger)sbpi
            sourceSize:(MTLSize)sz toTexture:(PectinV3DTexture *)dst
      destinationSlice:(NSUInteger)ds destinationLevel:(NSUInteger)dl
     destinationOrigin:(MTLOrigin)do_ options:(NSUInteger)opts {
    if (!_cb) return;
    char why[300];
    why[0] = 0;
    if (!pectin_is_cls(src, "PectinV3DBuffer") || !pectin_is_cls(dst, "PectinV3DTexture")) {
        snprintf(why, sizeof(why), "the %s is not a V3D %s", pectin_is_cls(src, "PectinV3DBuffer") ? "destination" : "source",
                 pectin_is_cls(src, "PectinV3DBuffer") ? "texture" : "buffer");
    } else if (!sz.width || !sz.height || !sz.depth) {
        return;
    } else if (dst->_rvKind == RV_TEX_2D_MS) {
        snprintf(why, sizeof(why), "a copy from a buffer to a 4x texture (Metal has none)");
    } else if (rv_tex_region_why(dst, ds, dl, do_, sz, "destination", why, sizeof(why))) {
        /* why says */
    } else if (rv_tex_zs(dst)) {
        PectinV3DTexture *part = rv_tex_zs_part(dst, dst->_pixelFormat == 261 || (opts & 2u), dl, ds);
        [self copyFromBuffer:src sourceOffset:srcOff sourceBytesPerRow:sbpr sourceBytesPerImage:sbpi sourceSize:sz
                   toTexture:part destinationSlice:0 destinationLevel:0 destinationOrigin:do_ options:0];
        [part release];
    } else {
        const PectinBlock block = pectin_block(dst->_pixelFormat);
        const NSUInteger rowBytes = pectin_blocks(sz.width, block.width) * pectin_bpp(dst->_pixelFormat);
        const NSUInteger rows = pectin_blocks(sz.height, block.height);
        const NSUInteger pitch = sbpr ? sbpr : rowBytes;
        if (pitch < rowBytes) {
            snprintf(why, sizeof(why), "source bytes per row %lu is less than a row of %lu pixels (%lu bytes)",
                     (unsigned long)pitch, (unsigned long)sz.width, (unsigned long)rowBytes);
        } else if (sz.depth > 1 && sbpi < (rows - 1) * pitch + rowBytes) {
            snprintf(why, sizeof(why), "source bytes per image %lu is less than an image of %lu rows (%lu bytes apart)",
                     (unsigned long)sbpi, (unsigned long)rows, (unsigned long)pitch);
        } else if (srcOff > src->_length ||
                   (sz.depth - 1) * sbpi + (rows - 1) * pitch + rowBytes > src->_length - srcOff) {
            snprintf(why, sizeof(why), "source rows %lu+%lux%lu (%lu bytes apart, %lu images) are outside the %lu-byte buffer",
                     (unsigned long)srcOff, (unsigned long)rows, (unsigned long)rowBytes, (unsigned long)pitch,
                     (unsigned long)sz.depth, (unsigned long)src->_length);
        } else {
            for (NSUInteger k = 0; k < sz.depth && !why[0]; ++k) {
                const NSUInteger di = rv_img_of(dst, ds, do_, k);
                NSUInteger dOff = 0, dPitch = 0;
                int dHost = 0;
                PectinV3DBuffer *dm = rv_tex_mem(dst, dl, do_.x, di * rv_lvl_h(dst, dl) + do_.y, rowBytes, rows, YES,
                                                   &dOff, &dPitch, &dHost, why, sizeof(why));
                if (dm) {
                    const BOOL done = rv_blit_copy_rows(_cb, dm, dOff, dPitch, src, srcOff + k * sbpi, pitch, rowBytes,
                                                        rows, why, sizeof(why));
                    if (done) rv_tex_s8_store(dst, dl, do_.x, di * rv_lvl_h(dst, dl) + do_.y, rowBytes, rows, dm, dPitch);
                    rv_blit_tex_wrote(dst, dHost, done);
                    rv_tex_blocks_wrote(dst, dl, di);
                    if (done) (void)rv_blit_decode(_cb, dst, dl, di, do_, sz.width, sz.height, why, sizeof(why));
                    if (done && dl == 0) dst->_srcKind |= 2;
                    [dm release];
                }
            }
        }
    }
    if (why[0]) rv_blit_fail(_cb, "copyFromBuffer:...toTexture:", why);
}
- (void)copyFromTexture:(PectinV3DTexture *)src sourceSlice:(NSUInteger)ss sourceLevel:(NSUInteger)sl
           sourceOrigin:(MTLOrigin)so sourceSize:(MTLSize)sz
               toBuffer:(PectinV3DBuffer *)dst destinationOffset:(NSUInteger)dstOff
 destinationBytesPerRow:(NSUInteger)dbpr destinationBytesPerImage:(NSUInteger)dbpi {
    [self copyFromTexture:src sourceSlice:ss sourceLevel:sl sourceOrigin:so sourceSize:sz toBuffer:dst
        destinationOffset:dstOff destinationBytesPerRow:dbpr destinationBytesPerImage:dbpi options:0];
}
- (void)copyFromTexture:(PectinV3DTexture *)src sourceSlice:(NSUInteger)ss sourceLevel:(NSUInteger)sl
           sourceOrigin:(MTLOrigin)so sourceSize:(MTLSize)sz
               toBuffer:(PectinV3DBuffer *)dst destinationOffset:(NSUInteger)dstOff
 destinationBytesPerRow:(NSUInteger)dbpr destinationBytesPerImage:(NSUInteger)dbpi options:(NSUInteger)opts {
    if (!_cb) return;
    char why[300];
    why[0] = 0;
    if (!pectin_is_cls(src, "PectinV3DTexture") || !pectin_is_cls(dst, "PectinV3DBuffer")) {
        snprintf(why, sizeof(why), "the %s is not a V3D %s", pectin_is_cls(src, "PectinV3DTexture") ? "destination" : "source",
                 pectin_is_cls(src, "PectinV3DTexture") ? "buffer" : "texture");
    } else if (!sz.width || !sz.height || !sz.depth) {
        return;
    } else if (src->_rvKind == RV_TEX_2D_MS) {
        snprintf(why, sizeof(why), "a copy from a 4x texture to a buffer (Metal has none)");
    } else if (rv_tex_region_why(src, ss, sl, so, sz, "source", why, sizeof(why))) {
        /* why says */
    } else if (rv_tex_zs(src)) {
        PectinV3DTexture *part = rv_tex_zs_part(src, src->_pixelFormat == 261 || (opts & 2u), sl, ss);
        [self copyFromTexture:part sourceSlice:0 sourceLevel:0 sourceOrigin:so sourceSize:sz toBuffer:dst
            destinationOffset:dstOff destinationBytesPerRow:dbpr destinationBytesPerImage:dbpi options:0];
        [part release];
    } else {
        const PectinBlock block = pectin_block(src->_pixelFormat);
        const NSUInteger rowBytes = pectin_blocks(sz.width, block.width) * pectin_bpp(src->_pixelFormat);
        const NSUInteger rows = pectin_blocks(sz.height, block.height);
        const NSUInteger pitch = dbpr ? dbpr : rowBytes;
        if (pitch < rowBytes) {
            snprintf(why, sizeof(why), "destination bytes per row %lu is less than a row of %lu pixels (%lu bytes)",
                     (unsigned long)pitch, (unsigned long)sz.width, (unsigned long)rowBytes);
        } else if (sz.depth > 1 && dbpi < (rows - 1) * pitch + rowBytes) {
            snprintf(why, sizeof(why), "destination bytes per image %lu is less than an image of %lu rows (%lu bytes apart)",
                     (unsigned long)dbpi, (unsigned long)rows, (unsigned long)pitch);
        } else if (dstOff > dst->_length ||
                   (sz.depth - 1) * dbpi + (rows - 1) * pitch + rowBytes > dst->_length - dstOff) {
            snprintf(why, sizeof(why), "destination rows %lu+%lux%lu (%lu bytes apart, %lu images) are outside the %lu-byte buffer",
                     (unsigned long)dstOff, (unsigned long)rows, (unsigned long)rowBytes, (unsigned long)pitch,
                     (unsigned long)sz.depth, (unsigned long)dst->_length);
        } else {
            for (NSUInteger k = 0; k < sz.depth && !why[0]; ++k) {
                const NSUInteger si = rv_img_of(src, ss, so, k);
                NSUInteger sOff = 0, sPitch = 0;
                int sHost = 0;
                PectinV3DBuffer *sm = rv_tex_mem(src, sl, so.x, si * rv_lvl_h(src, sl) + so.y, rowBytes, rows, NO,
                                                   &sOff, &sPitch, &sHost, why, sizeof(why));
                if (sm) {
                    (void)rv_blit_copy_rows(_cb, dst, dstOff + k * dbpi, pitch, sm, sOff, sPitch, rowBytes, rows, why,
                                            sizeof(why));
                    [sm release];
                }
            }
        }
    }
    if (why[0]) rv_blit_fail(_cb, "copyFromTexture:...toBuffer:", why);
}
/* Copy all images of each level, including every depth plane for 3D textures.
 * Match levels by dimensions when the source and destination sizes differ. */
static NSUInteger rv_lvl_w(PectinV3DTexture *t, NSUInteger level) {
    return t->_width >> level ? t->_width >> level : 1;
}
- (void)rvCopyTexture:(PectinV3DTexture *)src slice:(NSUInteger)ss level:(NSUInteger)sl toTexture:(PectinV3DTexture *)dst
                slice:(NSUInteger)ds level:(NSUInteger)dl slices:(NSUInteger)nsl levels:(NSUInteger)nlv what:(const char *)what {
    if (!_cb) return;
    if (!pectin_is_cls(src, "PectinV3DTexture") || !pectin_is_cls(dst, "PectinV3DTexture")) {
        rv_blit_fail(_cb, what, pectin_is_cls(src, "PectinV3DTexture") ? "the destination is not a V3D texture"
                                                                      : "the source is not a V3D texture");
        return;
    }
    const BOOL is3d = src->_rvKind == RV_TEX_3D;
    /* the whole run is checked before anything is copied: Metal does all of it or none */
    char why[200];
    why[0] = 0;
    if (nlv && (sl + nlv > src.mipmapLevelCount || dl + nlv > dst.mipmapLevelCount))
        snprintf(why, sizeof(why), "levels %lu-%lu of the source (%lu levels) or %lu-%lu of the destination (%lu levels) do not exist",
                 (unsigned long)sl, (unsigned long)(sl + nlv - 1), (unsigned long)src.mipmapLevelCount, (unsigned long)dl,
                 (unsigned long)(dl + nlv - 1), (unsigned long)dst.mipmapLevelCount);
    else if (nsl && !is3d && (ss + nsl > rv_tex_imgs(src, 0) || ds + nsl > rv_tex_imgs(dst, 0)))
        snprintf(why, sizeof(why), "slices %lu-%lu of the source (%lu) or %lu-%lu of the destination (%lu) do not exist",
                 (unsigned long)ss, (unsigned long)(ss + nsl - 1), (unsigned long)rv_tex_imgs(src, 0), (unsigned long)ds,
                 (unsigned long)(ds + nsl - 1), (unsigned long)rv_tex_imgs(dst, 0));
    else if (nsl && is3d && (ss || ds || nsl != 1))
        snprintf(why, sizeof(why), "a 3D texture has one slice (slices %lu and %lu, count %lu)", (unsigned long)ss,
                 (unsigned long)ds, (unsigned long)nsl);
    if (why[0]) {
        rv_blit_fail(_cb, what, why);
        return;
    }
    if (!nsl) return;
    for (NSUInteger l = 0; l < nlv; ++l) {
        const NSUInteger a = sl + l, b = dl + l;
        const MTLSize sz = { rv_lvl_w(src, a), rv_lvl_h(src, a), is3d ? rv_tex_imgs(src, a) : 1 };
        for (NSUInteger k = 0; k < (is3d ? 1 : nsl); ++k)
            [self copyFromTexture:src sourceSlice:ss + k sourceLevel:a sourceOrigin:(MTLOrigin){ 0, 0, 0 } sourceSize:sz
                        toTexture:dst destinationSlice:ds + k destinationLevel:b destinationOrigin:(MTLOrigin){ 0, 0, 0 }];
        if (_cb->_rvErr[0]) return;
    }
}
- (void)copyFromTexture:(id)src sourceSlice:(NSUInteger)ss sourceLevel:(NSUInteger)sl toTexture:(id)dst
       destinationSlice:(NSUInteger)ds destinationLevel:(NSUInteger)dl sliceCount:(NSUInteger)nsl levelCount:(NSUInteger)nlv {
    [self rvCopyTexture:src slice:ss level:sl toTexture:dst slice:ds level:dl slices:nsl levels:nlv
                   what:"copyFromTexture:sourceSlice:sourceLevel:toTexture:destinationSlice:destinationLevel:sliceCount:levelCount:"];
}
- (void)copyFromTexture:(id)src toTexture:(id)dst {
    const char *what = "copyFromTexture:toTexture:";
    if (!pectin_is_cls(src, "PectinV3DTexture") || !pectin_is_cls(dst, "PectinV3DTexture")) {
        [self rvCopyTexture:src slice:0 level:0 toTexture:dst slice:0 level:0 slices:0 levels:0 what:what];
        return;
    }
    PectinV3DTexture *s = (PectinV3DTexture *)src, *d = (PectinV3DTexture *)dst;
    /* the levels of equal size: the larger texture's level that has the other's level-0 size */
    NSUInteger sl = 0, dl = 0;
    while (sl + 1 < s.mipmapLevelCount && rv_lvl_w(s, sl) > d->_width) ++sl;
    while (dl + 1 < d.mipmapLevelCount && rv_lvl_w(d, dl) > s->_width) ++dl;
    if (rv_lvl_w(s, sl) != rv_lvl_w(d, dl) || rv_lvl_h(s, sl) != rv_lvl_h(d, dl)) {
        char why[160];
        snprintf(why, sizeof(why), "%lux%lu and %lux%lu textures have no level of the same size", (unsigned long)s->_width,
                 (unsigned long)s->_height, (unsigned long)d->_width, (unsigned long)d->_height);
        rv_blit_fail(_cb, what, why);
        return;
    }
    const NSUInteger sn = s.mipmapLevelCount - sl, dn = d.mipmapLevelCount - dl;
    const NSUInteger si = rv_tex_imgs(s, 0), di = rv_tex_imgs(d, 0);
    const NSUInteger nlv = sn < dn ? sn : dn, nsl = s->_rvKind == RV_TEX_3D ? 1 : si < di ? si : di;
    [self rvCopyTexture:s slice:0 level:sl toTexture:d slice:0 level:dl slices:nsl levels:nlv what:what];
}
- (void)synchronizeResource:(id)res {
    if ([res respondsToSelector:@selector(didModifyRange:)]) {
        NSRange r = {0, 0}; [res didModifyRange:r];
    }
}
- (void)endEncoding { mfws_submit_async(); }
@end

/* ---- QuartzCore blur compute kernels: uniforms of the GPU hand paths ---------------------------------------------------
 * (used when a kernel's AIR pipeline cannot be made). All take t0 = source, t1 = destination and buffer 0 = ComputeBlurUniforms:
 *   @0   float2 off[8]      tap offsets (source pixels)
 *   @64  float  w[8]        tap weights (each used for the +off and -off tap)
 *   @96  int4   rect        x0, y0, x1, y1 (destination pixels; outside -> see @176)
 *   @116 half   unpremul    (non-zero: blur in unpremultiplied space; not seen yet, ignored)
 *   @118 half   rgbScale    multiplies rgb of the result
 *   @120 float2 f6, @128 float2 f7, @144 float4 f8, @160 float2 f9:
 *        source position (pixels) c = (((p + 0.5) * f6 + f7) * f8.xy + f8.zw) * f9
 *   @176 int8   outside     0: pixels outside rect are cleared, else they copy the source sample
 * narrow_blur_N_compute: out = sum_k w[k] * (S(c - off[k]) + S(c + off[k])), k < (N + 1) / 4
 * downsample_N_compute:  out = mean of the N x N source block centred on c
 * compute_clear:         t0 = 0
 * S() is a bilinear fetch with zero outside the source texture. */
/* Kbds_TimgXh_Isrc / Kbds_TimgXhu_Isrc / Kbds_TimgBsovXh_Isrc (backdrop_capture_compute_tile_lph):
 * buffer(0): int32 dstOff[2] @0, int32 flags[2] @8, BackdropQuadParams @16 { float x0, y0, dx, dy;
 * float4 clamp_rc @32; int32 dst_x0, dst_y0, dst_x1, dst_y1 @48 }.
 * Kbdsd_TimgXh_Isrc (with downsample): buffer(9): BackdropDownsampleParams { float2 off[4] @0,
 * float4 w @32, int32 mode @48 } (normalized coords).
 * These kernels run from QuartzCore's AIR (rv_ws_air_cs_make, the function's library name and
 * constants); a compute kernel is never executed on the CPU. */

/* A texture an AIR compute kernel binds that lives in host memory only (no BO, IOSurface or
 * buffer behind it - WindowServer keeps textures under 64x64 there, which includes CoreImage's
 * small blur intermediates): a GPU mirror BO kept on the texture, refreshed from the contents
 * before the dispatch and copied back after it (the kernel may write it). */
static BOOL rv_cs_tex_mirror(struct mfcs_texture *mt, PectinV3DTexture *t) {
    if (!t || !t->_contents || t->_iosurface || t->_parentBuf || t->_boHandle || !gDev.conn) return NO;
    if (rv_tex_imgs(t, 0) > 1) return NO;   /* textures of several images always have a BO */
    const NSUInteger len = t->_pitch * pectin_blocks(t->_height, pectin_block(t->_pixelFormat).height);
    if (!len || len > t->_bytesLen) return NO;
    if (!t->_csMirH) {
        uint64_t in1 = len, out3[3] = {0, 0, 0};
        uint32_t oc = 3;
        if (IOConnectCallScalarMethod(gDev.conn, 2 /* CREATE_BO */, &in1, 1, out3, &oc) != KERN_SUCCESS || !out3[0]) return NO;
        mach_vm_address_t addr = 0; mach_vm_size_t sz = 0;
        if (IOConnectMapMemory64(gDev.conn, (uint32_t)out3[0], mach_task_self(), &addr, &sz, kIOMapAnywhere | 0x300u) !=
                KERN_SUCCESS || !addr || sz < len) {
            if (addr) IOConnectUnmapMemory64(gDev.conn, (uint32_t)out3[0], mach_task_self(), addr);
            uint64_t fh = out3[0]; IOConnectCallScalarMethod(gDev.conn, 3, &fh, 1, NULL, NULL);
            return NO;
        }
        t->_csMirH = (uint32_t)out3[0];
        t->_csMirVa = (uint32_t)out3[1];
        t->_csMirMap = (void *)(uintptr_t)addr;
        t->_csMirLen = len;
    }
    mfrp_wait_resource(t->_csMirH);
    memcpy(t->_csMirMap, t->_contents, len);
    uint64_t sh = t->_csMirH; IOConnectCallScalarMethod(gDev.conn, 7 /* sync for the GPU */, &sh, 1, NULL, NULL);
    t->_csMirGen = rv_tex_gen(t);
    mt->handle = t->_csMirH;
    mt->va = t->_csMirVa;
    mt->offset = 0;
    return YES;
}
/* For a pass that only reads the texture: the mirror as it is, if the texture has not changed since.
 * Only an upload or a compute dispatch writes it, and both wait for the passes that read it. */
static BOOL rv_cs_tex_mirrored(struct mfcs_texture *mt, PectinV3DTexture *t) {
    if (!t->_csMirH || t->_csMirGen != rv_tex_gen(t)) return NO;
    mt->handle = t->_csMirH;
    mt->va = t->_csMirVa;
    mt->offset = 0;
    mt->gen = t->_csMirGen;
    mt->gpu_clean = mt->owned_bo = mt->no_post_sync = 1;
    return YES;
}
static void rv_cs_tex_writeback(PectinV3DTexture *t) {
    if (!t || !t->_csMirMap || !t->_contents) return;
    memcpy(t->_contents, t->_csMirMap, t->_csMirLen);
}

@implementation PectinV3DComputeCommandEncoder
PECTIN_APP_FALLBACK("compute command encoder")
- (void)rvUnsupported:(const char *)m {
    if (!_cb->_rvErr[0]) snprintf(_cb->_rvErr, sizeof(_cb->_rvErr), "%s", m);
    static int sLogs = 0;
    if (sLogs < 20) { ++sLogs; pectin_public_log(m); }
}
- (id)device { return _cb ? (id)_cb->_device : nil; }
/* Dispatches run one after the other whatever the type (each is one CSD job, finished before the
 * next starts), which MTLDispatchTypeConcurrent allows; the type is what the encoder was made with */
- (NSUInteger)dispatchType { return _dispatchType; }
/* see the blit encoder's: nothing to wait for */
- (void)updateFence:(id)f { (void)f; }
- (void)waitForFence:(id)f { (void)f; }
- (void)barrierAfterQueueStages:(NSUInteger)a beforeStages:(NSUInteger)b { (void)a; (void)b; }
/* residency: every buffer, texture and heap of this device is in GPU memory while it exists */
- (void)rvUse:(id)r { _usesIndirect = YES; (void)rv_used_note(&_used, r); }
- (void)useHeaps:(const id *)h count:(NSUInteger)c { for (NSUInteger i = 0; h && i < c; ++i) [self rvUse:h[i]]; }
/* the stage-in region feeds a pipeline's stage_in inputs; pipelines with a stageInputDescriptor are
 * refused when they are made, and for any other pipeline Metal ignores the region */
- (void)setStageInRegion:(MTLRegion)r { (void)r; }
- (void)setStageInRegionWithIndirectBuffer:(id)b indirectBufferOffset:(NSUInteger)o { (void)b; (void)o; }
- (void)dealloc {
    if (_label) [_label release];
    if (_pso) [_pso release];
    for (int i = 0; i < 31; ++i) {
        if (_boundBufs[i]) [_boundBufs[i] release];
        if (_csBytes[i]) free(_csBytes[i]);
    }
    for (int i = 0; i < 16; ++i) {
        if (_boundTexs[i]) [_boundTexs[i] release];
        if (_boundSamps[i]) [_boundSamps[i] release];
    }
    rv_used_free(&_used);
    [super dealloc];
}
- (void)setComputePipelineState:(PectinV3DComputePipelineState *)pso {
    pectin_assign_retained((id *)&_pso, pso, "PectinV3DComputePipelineState");
}
- (void)setBuffer:(PectinV3DBuffer *)buf offset:(NSUInteger)offset atIndex:(NSUInteger)idx {
    if (idx < 31) { pectin_assign_retained((id *)&_boundBufs[idx], buf, "PectinV3DBuffer"); _boundOffs[idx] = offset; }
    if (idx < 12) _inlineLens[idx] = 0; /* the latest binding wins */
    if (idx < 31) _csBytesLen[idx] = 0;
}
- (void)setBufferOffset:(NSUInteger)offset atIndex:(NSUInteger)idx { if (idx < 31) _boundOffs[idx] = offset; }
- (void)setBuffers:(const id *)b offsets:(const NSUInteger *)o withRange:(NSRange)r {
    for (NSUInteger i = 0; i < r.length; ++i)
        [self setBuffer:(b ? b[i] : nil) offset:(o ? o[i] : 0) atIndex:r.location + i];
}
/* attributeStride: forms. The stride only matters to a kernel's [[stage_in]] read through a
 * stageInputDescriptor with a MTLBufferLayoutStrideDynamic layout; compute pipelines with stage
 * input attributes are refused when they are made, so the binding is the buffer's. */
- (void)setBuffer:(id)buf offset:(NSUInteger)off attributeStride:(NSUInteger)st atIndex:(NSUInteger)idx {
    (void)st; [self setBuffer:buf offset:off atIndex:idx];
}
- (void)setBuffers:(const id *)b offsets:(const NSUInteger *)o attributeStrides:(const NSUInteger *)st withRange:(NSRange)r {
    (void)st; [self setBuffers:b offsets:o withRange:r];
}
- (void)setBufferOffset:(NSUInteger)off attributeStride:(NSUInteger)st atIndex:(NSUInteger)idx {
    (void)st; [self setBufferOffset:off atIndex:idx];
}
- (void)setBytes:(const void *)p length:(NSUInteger)n attributeStride:(NSUInteger)st atIndex:(NSUInteger)idx {
    (void)st; [self setBytes:p length:n atIndex:idx];
}
- (void)setBytes:(const void *)bytes length:(NSUInteger)len atIndex:(NSUInteger)idx {
    if (idx < 12 && bytes && len <= 256) { memcpy(_inlineBytes[idx], bytes, len); _inlineLens[idx] = len; }
    if (idx < 31 && bytes && len) {
        /* any size, any slot: what an AIR kernel's constant buffer reads (in WindowServer too:
         * CoreImage's kernels run there for a layer's CIFilter) */
        if (_csBytesCap[idx] < len) {
            void *nb = malloc(len);
            if (!nb) return;
            if (_csBytes[idx]) free(_csBytes[idx]);
            _csBytes[idx] = nb;
            _csBytesCap[idx] = len;
        }
        memcpy(_csBytes[idx], bytes, len);
        _csBytesLen[idx] = len;
        /* the latest binding wins (rvDispatchAir reads _csBytes first); WindowServer's built-in
         * kernels keep the buffer they had */
        if (_boundBufs[idx] && !gIsWindowServer) { [_boundBufs[idx] release]; _boundBufs[idx] = nil; }
    }
}
- (void)setTexture:(PectinV3DTexture *)tex atIndex:(NSUInteger)idx {
    rv_film_bound(tex);
    if (idx < 16) pectin_assign_retained((id *)&_boundTexs[idx], tex, "PectinV3DTexture");
}
- (void)setTextures:(const id *)t withRange:(NSRange)r {
    for (NSUInteger i = 0; i < r.length; ++i)
        [self setTexture:(t ? t[i] : nil) atIndex:r.location + i];
}
- (void)setSamplerState:(id)s atIndex:(NSUInteger)idx {
    if (idx >= 16) return;
    pectin_assign_retained(&_boundSamps[idx], s, "PectinV3DSamplerState");
    _sampLodSet[idx] = 0;
}
- (void)setSamplerStates:(const id *)s withRange:(NSRange)r {
    for (NSUInteger i = 0; i < r.length; ++i) [self setSamplerState:(s ? s[i] : nil) atIndex:r.location + i];
}
- (void)setSamplerState:(id)s lodMinClamp:(float)lo lodMaxClamp:(float)hi atIndex:(NSUInteger)idx {
    if (idx >= 16) return;
    [self setSamplerState:s atIndex:idx];
    _sampLodSet[idx] = 1; _sampLodMin[idx] = lo; _sampLodMax[idx] = hi;
}
- (void)setSamplerStates:(const id *)s lodMinClamps:(const float *)lo lodMaxClamps:(const float *)hi withRange:(NSRange)r {
    for (NSUInteger i = 0; i < r.length; ++i)
        [self setSamplerState:(s ? s[i] : nil) lodMinClamp:(lo ? lo[i] : 0.0f) lodMaxClamp:(hi ? hi[i] : RV_FLT_MAX)
                      atIndex:r.location + i];
}
- (void)setThreadgroupMemoryLength:(NSUInteger)len atIndex:(NSUInteger)idx { if (idx < 31) _tgLen[idx] = len; }
- (void)setImageblockWidth:(NSUInteger)w height:(NSUInteger)h { _ibWidth = w; _ibHeight = h; }
- (void)useResource:(id)r usage:(NSUInteger)u { (void)u; [self rvUse:r]; }
- (void)useResources:(const id *)r count:(NSUInteger)c usage:(NSUInteger)u {
    (void)u; for (NSUInteger i = 0; r && i < c; ++i) [self rvUse:r[i]];
}
- (void)useHeap:(id)h { [self rvUse:h]; }
- (void)memoryBarrierWithScope:(NSUInteger)s { (void)s; }
- (void)memoryBarrierWithResources:(const id *)r count:(NSUInteger)c { (void)r; (void)c; }
- (void)pushDebugGroup:(NSString *)s { (void)s; }
- (void)popDebugGroup { }
- (void)insertDebugSignpost:(NSString *)s { (void)s; }
- (void)setLabel:(NSString *)l { if (l) [l retain]; if (_label) [_label release]; _label = l; }
- (NSString *)label { return _label; }
/* clearkeep: the compositor's queued GPU work lands before a kernel runs. QuartzCore clears a window's
 * layer, blurs the backdrop in compute, then draws the layer: the clear stays held for that draw when the kernel
 * provably cannot touch its target, so every bound resource must be private GPU memory known by its handle. An
 * IOSurface can be imported under a second handle, and memory without a handle is read on the CPU. */
- (void)rvFlushForDispatch {
    if (gIsWindowServer) mfrp_desktop_barrier();
    uint32_t h[47];
    unsigned n = 0;
    BOOL known = !_usesIndirect;
    for (int i = 0; i < 16 && known; ++i) {
        PectinV3DTexture *t = _boundTexs[i];
        if (!t) continue;
        PectinV3DTexture *r = rv_tex_root(t);
        if (r->_iosurface || r->_parentBuf || !r->_boHandle) known = NO;
        else h[n++] = r->_boHandle;
    }
    for (int i = 0; i < 31 && known; ++i) {
        PectinV3DBuffer *b = _csBytesLen[i] ? nil : _boundBufs[i];
        if (!b) continue;
        if (b->_isNoCopy) known = NO;
        else if (b->_boHandle) h[n++] = b->_boHandle;
    }
    if (known) mfws_flush_for(h, n);
    else mfws_flush();
}
/* Run an AIR kernel (mfcs): resolve the bound resources to GPU memory and dispatch on the
 * CSD; the job has finished and the caches are synchronised when this returns. */
- (void)rvDispatchAir:(MTLSize)grid threadsPerThreadgroup:(MTLSize)tg threads:(const MTLSize *)threads {
    struct mfcs_bindings *b = calloc(1, sizeof(*b));
    struct rv_mirror_set mir = { 0 };
    uint32_t texMir = 0;   /* bit i: texture i runs from its host-memory mirror */
    PectinV3DTexture *texs[16], *argTexs[16] = { nil };   /* bound, and read from argument buffers (retained) */
    memcpy(texs, _boundTexs, sizeof(texs));
    char emsg[320];
    emsg[0] = 0;
    if (!b) { snprintf(emsg, sizeof(emsg), "out of memory"); goto fail; }
    if (_pso->_rvMaxThreads && tg.width * tg.height * tg.depth > [_pso maxTotalThreadsPerThreadgroup]) {
        snprintf(emsg, sizeof(emsg), "threadgroup %lux%lux%lu: more than the %lu threads of the pipeline's "
                 "maxTotalThreadsPerThreadgroup", (unsigned long)tg.width, (unsigned long)tg.height, (unsigned long)tg.depth,
                 (unsigned long)[_pso maxTotalThreadsPerThreadgroup]);
        goto fail;
    }
    /* WindowServer: what the compositor's batched GPU work (mfws) still has to write lands
     * before the kernel reads it */
    if (gIsWindowServer) [self rvFlushForDispatch];
    for (int i = 0; i < 31; ++i) {
        if (_csBytesLen[i]) {
            b->buffers[i].bytes = _csBytes[i];
            b->buffers[i].bytes_len = (uint32_t)_csBytesLen[i];
        } else if (_boundBufs[i]) {
            PectinV3DBuffer *bb = _boundBufs[i];
            uint32_t bh = 0, bva = 0;
            if (!rv_buf_gpu(bb, &bh, &bva)) {
                snprintf(emsg, sizeof(emsg), "buffer %d (%lu bytes) has no GPU memory", i, (unsigned long)bb->_length);
                goto fail;
            }
            rv_mirror_note(&mir, bb);
            b->buffers[i].handle = bh;
            b->buffers[i].owned_bo = rv_owned_buffer(bb);
            b->buffers[i].va = bva;
            b->buffers[i].offset = (uint32_t)_boundOffs[i];
            b->buffers[i].size = _boundOffs[i] < bb->_length ? (uint32_t)(bb->_length - _boundOffs[i]) : 0;
        }
    }
    struct mfcs_arg_resource r;
    for (uint32_t i = 0; mfcs_pipeline_arg_resource((struct mfcs_pipeline *)_pso->_mfcs, i, &r); ++i)
        if (!r.sampler)
            texs[r.slot] = argTexs[r.slot] = retain_texture(rv_arg_word(&r, _boundBufs[r.buffer], _boundOffs[r.buffer],
                                                                      b->buffers[r.buffer].bytes, b->buffers[r.buffer].bytes_len));
    for (int i = 0; i < 16; ++i) {
        PectinV3DTexture *t = texs[i];
        if (!t) continue;
        if (t->_rvDecoded) t = t->_rvDecoded;
        if (pectin_texel_format(t->_pixelFormat) &&
            rv_needs_texels(t, mfcs_pipeline_unsampled_textures((struct mfcs_pipeline *)_pso->_mfcs) & (1u << i))) {
            t = rv_tex_texels(_cb, t, emsg, sizeof(emsg));
            if (!t) goto fail;
        }
        struct mfcs_texture *mt = &b->textures[i];
        if (t->_parentBuf) {
            uint32_t bh = 0, bva = 0;
            if (rv_buf_gpu(t->_parentBuf, &bh, &bva)) rv_mirror_note(&mir, t->_parentBuf);
            mt->handle = bh;
            mt->va = bva;
            mt->offset = (uint32_t)(t->_parentBufOff + t->_rvViewBaseOff);
        } else {
            (void)pectin_tex_ensure_gpu_va(t); /* IOSurface: imported into the GPU address space */
            mt->handle = t->_boHandle;
            mt->va = t->_gpuVa;
            mt->offset = (uint32_t)rv_tex_gpu_offset(t);
        }
        if (!mt->va) mt->handle = 0;
        if (!mt->va && rv_cs_tex_mirror(mt, t)) texMir |= 1u << i;
        if (!mt->va) {
            snprintf(emsg, sizeof(emsg), "texture %d (%lux%lu pf %lu) has no GPU memory", i, (unsigned long)t->_width,
                     (unsigned long)t->_height, (unsigned long)t->_pixelFormat);
            goto fail;
        }
        mt->width = (uint32_t)t->_width;
        mt->height = (uint32_t)t->_height;
        mt->pitch = (uint32_t)t->_pitch;
        mt->pixel_format = (uint32_t)t->_pixelFormat;
        mt->surface_id = rv_ws_surface_id(t);  /* compute and render share the tiled texture cache */
        mt->swizzle = t->_rvSwizzle;   /* what the kernel's reads and samples return */
        mt->kind = t->_rvKind;         /* RV_TEX_* = MFCS_TEX_* */
        mt->layers = (uint32_t)rv_tex_imgs(t, 0);
        if (!(texMir & (1u << i)) && !t->_parentBuf) {
            mt->gen = rv_tex_gen(t);
            mt->owned_bo = rv_owned_texture(t);
            mt->gpu_clean = (uint8_t)rv_tex_is_gpu_clean(t);
            mt->no_post_sync = gIsWindowServer ? 1 : 0;
        }
        if (t->_rvLevels > 1 && !(texMir & (1u << i))) {
            mt->levels = (uint32_t)t->_rvLevels;
            mt->level_offset[0] = mt->offset;
            mt->level_pitch[0] = mt->pitch;
            for (NSUInteger l = 1; l < t->_rvLevels && l < RV_MAX_LEVELS; ++l) {
                mt->level_offset[l] = mt->offset + (uint32_t)t->_rvLvlOff[l];
                mt->level_pitch[l] = (uint32_t)t->_rvLvlPitch[l];
            }
        }
        if (t->_pixelFormat == 543u) {
            if (!t->_alphaContents) {
                snprintf(emsg, sizeof(emsg), "texture %d (pf 543) is not over an x420 surface", i);
                goto fail;
            }
            mt->levels = 2;
            mt->level_offset[1] = mt->offset + (uint32_t)((const uint8_t *)t->_alphaContents - (const uint8_t *)t->_contents);
            mt->level_pitch[1] = (uint32_t)t->_alphaPitch;
        }
        rv_bind_zs_plane(mt, t);
    }
    if (mfcs_pipeline_reads_addresses((struct mfcs_pipeline *)_pso->_mfcs)) {
        for (uint32_t i = 0; i < _used.n; ++i) rv_mirror_note(&mir, _used.b[i]);
        b->used = _used.gpu;
        b->used_count = _used.n;
    }
    b->imageblock_width = (uint32_t)_ibWidth;
    b->imageblock_height = (uint32_t)_ibHeight;
    for (int i = 0; i < MFCS_MAX_TG_BUFFERS; ++i)
        b->threadgroup_length[i] = _tgLen[i] > 0xffffffffu ? 0xffffffffu : (uint32_t)_tgLen[i];
    for (int i = 0; i < 16; ++i) {
        if (_sampLodSet[i]) rv_app_sampler_lod(&b->samplers[i], _boundSamps[i], _sampLodMin[i], _sampLodMax[i]);
        else rv_app_sampler(&b->samplers[i], _boundSamps[i]);
    }
    for (uint32_t i = 0; mfcs_pipeline_arg_resource((struct mfcs_pipeline *)_pso->_mfcs, i, &r); ++i)
        if (r.sampler)
            rv_arg_sampler(&b->samplers[r.slot], rv_arg_word(&r, _boundBufs[r.buffer], _boundOffs[r.buffer],
                                                             b->buffers[r.buffer].bytes, b->buffers[r.buffer].bytes_len));
    {
        const uint32_t tgs[3] = { (uint32_t)grid.width, (uint32_t)grid.height, (uint32_t)grid.depth };
        const uint32_t tpg[3] = { (uint32_t)(tg.width ? tg.width : 1), (uint32_t)(tg.height ? tg.height : 1),
                                  (uint32_t)(tg.depth ? tg.depth : 1) };
        uint32_t gthreads[3] = { 0, 0, 0 };
        if (threads) {
            gthreads[0] = (uint32_t)threads->width; gthreads[1] = (uint32_t)threads->height; gthreads[2] = (uint32_t)threads->depth;
        }
        rv_mirror_upload(&mir);
        const double t0 = rv_host_seconds();
        int ok = mfcs_dispatch((struct mfcs_pipeline *)_pso->_mfcs, b, tgs, tpg, threads ? gthreads : NULL,
                               emsg, sizeof(emsg));
        const double t1 = rv_host_seconds();
        if (ok) {
            static int firstCompute;
            if (!gIsWindowServer && tgs[0] && tgs[1] && tgs[2] &&
                !__atomic_exchange_n(&firstCompute, 1, __ATOMIC_RELAXED))
                pectin_public_log("V3D app compute dispatch completed");
            rv_mirror_writeback(&mir);
            rv_mirror_free(&mir);
            const uint32_t wmask = mfcs_pipeline_tex_write_mask((struct mfcs_pipeline *)_pso->_mfcs);
            for (int i = 0; i < 16; ++i) {
                PectinV3DTexture *t = texs[i];
                if (!t) continue;
                if (wmask & (1u << i)) {
                    if (texMir & (1u << i)) {
                        rv_cs_tex_writeback(t);
                        rv_tex_mark_cpu_wrote(t);
                    } else {
                        rv_tex_mark_gpu_wrote(t, gIsWindowServer ? 1 : 0);
                    }
                    if (gIsWindowServer && t->_contents) rv_cs_mark(t->_contents, 0);
                    if (gIsWindowServer && t->_viewOf && t->_viewOf->_contents) rv_cs_mark(t->_viewOf->_contents, 0);
                } else if (gIsWindowServer && !(texMir & (1u << i)) && !t->_parentBuf) {
                    /* Synchronous dispatch pre-synced this read-only texture; mark CPU-clean if seed unchanged. */
                    PectinV3DTexture *r = rv_tex_root(t);
                    if (r && (!r->_iosurface || IOSurfaceGetSeed(r->_iosurface) == r->_lastIosurfSeed))
                        r->_cpuDirty = 0;
                }
            }
            if (_cb->_gpuStart == 0.0) _cb->_gpuStart = t0;
            _cb->_gpuEnd = t1;
            _cb->_gpuDurationSec += t1 - t0;
            for (int i = 0; i < 16; ++i) [argTexs[i] release];
            free(b);
            return;
        }
    }
fail:
    rv_mirror_free(&mir);
    free(b);
    mfcs_log_failure(emsg);
    if (!_cb->_rvErr[0]) snprintf(_cb->_rvErr, sizeof(_cb->_rvErr), "%s", emsg);
    if (gIsWindowServer) {
        /* the kernel did not run: its outputs hold stale data, so mark them as a kernel we
         * cannot run does (draws that sample them are skipped instead of showing stale data) */
        const uint32_t wmask = mfcs_pipeline_tex_write_mask((struct mfcs_pipeline *)_pso->_mfcs);
        for (int i = 0; i < 16; ++i) {
            PectinV3DTexture *t = texs[i];
            if (t && (wmask & (1u << i)) && t->_contents) rv_cs_mark(t->_contents, 1);
        }
    }
    for (int i = 0; i < 16; ++i) [argTexs[i] release];
    {
        static int sLogs = 0;
        if (sLogs < 20) { ++sLogs; char m[360]; snprintf(m, sizeof(m), "compute dispatch failed: %s", emsg); pectin_public_log(m); }
    }
}
- (void)dispatchThreadgroups:(MTLSize)grid threadsPerThreadgroup:(MTLSize)tg {
    if (!_cb || !_pso) return;
    if (_pso->_mfcs) { [self rvDispatchAir:grid threadsPerThreadgroup:tg threads:NULL]; return; }
    for (int i = 0; i < 31; ++i)
        if (_boundBufs[i]) rv_buf_cpu(_boundBufs[i]);
    if (gIsWindowServer) {
        if (gRvCsLogs < 40) {
            ++gRvCsLogs;
            char tb[160]; int tl = 0; tb[0] = 0;
            for (int i = 0; i < 8 && tl < 140; ++i) {
                PectinV3DTexture *t = _boundTexs[i];
                if (t) tl += snprintf(tb + tl, sizeof(tb) - (size_t)tl, " t%d=%lux%lu/%lu", i, (unsigned long)t->_width,
                                      (unsigned long)t->_height, (unsigned long)t->_pixelFormat);
            }
            RV_LOG("compute fn=%.40s grid=%lux%lu tg=%lux%lu%s", _pso->_fnName ? [_pso->_fnName UTF8String] : "-",
                   (unsigned long)grid.width, (unsigned long)grid.height, (unsigned long)tg.width, (unsigned long)tg.height, tb);
        }
    }
    if (gIsWindowServer && rv_trace_on()) {
        const char *traceFn = _pso->_fnName ? [_pso->_fnName UTF8String] : NULL;
        if (gRvCsBackdropLogs < 12 && traceFn &&
            (!strcmp(traceFn, "Kbdsd_TimgXhu_Isrc") || !strcmp(traceFn, "Kbdsd_TimgBsovXhu_Isrc"))) {
            const int capture = ++gRvCsBackdropLogs;
            RV_LOG("HDR backdrop %d %s grid=%lux%lu tg=%lux%lu", capture, traceFn,
                   (unsigned long)grid.width, (unsigned long)grid.height,
                   (unsigned long)tg.width, (unsigned long)tg.height);
            /* Buffer 0's header and first quad, and buffer 9's offsets, weights and mode.
             * Preserve the exact float bits and leave out padding. */
            static const char digits[] = "0123456789abcdef";
            for (int bi = 0; bi <= 9; bi += 9) {
                const uint8_t *u = _csBytes[bi];
                NSUInteger ul = _csBytesLen[bi];
                if (!ul && _boundBufs[bi] && _boundBufs[bi]->_contents &&
                    _boundOffs[bi] < _boundBufs[bi]->_length) {
                    u = (const uint8_t *)_boundBufs[bi]->_contents + _boundOffs[bi];
                    ul = _boundBufs[bi]->_length - _boundOffs[bi];
                }
                const NSUInteger limit = bi == 0 ? 84 : 52;
                const NSUInteger count = ul < limit ? ul : limit;
                char hex[84 * 2 + 1];
                for (NSUInteger i = 0; i < count; ++i) {
                    hex[i * 2] = digits[u[i] >> 4];
                    hex[i * 2 + 1] = digits[u[i] & 15];
                }
                hex[count * 2] = '\0';
                RV_LOG("  HDR backdrop %d b%d len=%lu hex=%s", capture, bi, (unsigned long)ul, hex);
            }
        }
        for (int bi = 0; bi < 3 && gRvCsU < 60; ++bi) {
            const uint8_t *u = NULL; NSUInteger ul = 0;
            if (_inlineLens[bi]) { u = _inlineBytes[bi]; ul = _inlineLens[bi]; }
            else if (_boundBufs[bi] && _boundBufs[bi]->_contents && _boundOffs[bi] < _boundBufs[bi]->_length) {
                u = (const uint8_t *)_boundBufs[bi]->_contents + _boundOffs[bi]; ul = _boundBufs[bi]->_length - _boundOffs[bi];
            }
            if (!u) continue;
            ++gRvCsU;
            for (NSUInteger o = 0; o < ul && o < 192; o += 32) {
                const float *f = (const float *)(u + o); const int32_t *iv = (const int32_t *)(u + o);
                RV_LOG("  csu b%d+%lu f=[%g %g %g %g %g %g %g %g] i=[%d %d %d %d %d %d %d %d]", bi, (unsigned long)o,
                       f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7], iv[0], iv[1], iv[2], iv[3], iv[4], iv[5], iv[6], iv[7]);
            }
        }
    }
    /* Real V3D 7.1.7 16-QPU Hardware Compute Dispatch (CSD Selector 6) for Mesa-compiled CS kernels! */
    if (gDev.hwCtx.initialized && _pso->_fnName) {
        const char *fn = [_pso->_fnName UTF8String];
        int isSaxpy = fn && (!strcmp(fn, "cs_saxpy_f32") || !strcmp(fn, "pectin_cs_saxpy") || !strcmp(fn, "saxpy"));
        int isFill  = fn && (!strcmp(fn, "cs_fill_u32") || !strcmp(fn, "pectin_cs_fill") || !strcmp(fn, "fill_u32"));
        if (isSaxpy || isFill) {
            PectinV3DBuffer *b0 = _boundBufs[0];
            PectinV3DBuffer *b1 = _boundBufs[1];
            PectinV3DBuffer *b2 = _boundBufs[2];
            if (b0 && b0->_gpuVa && (!isSaxpy || (b1 && b1->_gpuVa && b2 && b2->_gpuVa))) {
                uint32_t ubo[4] = {0, 0, 0, 0};
                if (_inlineLens[3] >= 8) memcpy(ubo, _inlineBytes[3], _inlineLens[3] < 16 ? _inlineLens[3] : 16);
                else if (_inlineLens[1] >= 8 && !isSaxpy) memcpy(ubo, _inlineBytes[1], _inlineLens[1] < 16 ? _inlineLens[1] : 16);
                else if (_inlineLens[0] >= 8) memcpy(ubo, _inlineBytes[0], _inlineLens[0] < 16 ? _inlineLens[0] : 16);
                uint32_t numWgs = (uint32_t)(grid.width ? grid.width : 1);
                if (ubo[0] > 0) {
                    uint32_t needWgs = (ubo[0] + 63u) / 64u;
                    if (needWgs > numWgs) numWgs = needWgs;
                }
                uint32_t pre[3] = { b0->_boHandle, isSaxpy ? b1->_boHandle : 0u, isSaxpy ? b2->_boHandle : 0u };
                uint64_t dtUs = 0;
                const PectinBindings bindings = {
                    ubo, { b0->_gpuVa, isSaxpy ? b1->_gpuVa : 0u, isSaxpy ? b2->_gpuVa : 0u },
                };
                if (pectin_compute(&gDev.hwCtx, isSaxpy, bindings, numWgs, pre, &dtUs)) {
                    _cb->_gpuDurationSec += (double)dtUs / 1e6;
                    return;
                }
            }
        }
    }
    /* WindowServer: QuartzCore's compute kernels without an AIR pipeline (backdrop capture,
     * downsample, blur) are not executed. Their outputs are marked so draws that sample them are
     * skipped - the unblurred backdrop then shows through the material's tint instead of garbage. */
    if (gIsWindowServer) {
        static int sNoCsCpu = -1;
        if (__atomic_load_n(&sNoCsCpu, __ATOMIC_RELAXED) < 0)
            __atomic_store_n(&sNoCsCpu, getenv("PECTIN_NO_CS_CPU") != NULL, __ATOMIC_RELAXED);
        const char *cfn = _pso->_fnName ? [_pso->_fnName UTF8String] : NULL;
        if (cfn && !__atomic_load_n(&sNoCsCpu, __ATOMIC_RELAXED) && !rv_off("cscpu")) {
            const uint8_t *u = NULL; NSUInteger ul = 0;
            if (_inlineLens[0]) { u = _inlineBytes[0]; ul = _inlineLens[0]; }
            else if (_boundBufs[0] && _boundBufs[0]->_contents && _boundOffs[0] < _boundBufs[0]->_length) {
                u = (const uint8_t *)_boundBufs[0]->_contents + _boundOffs[0]; ul = _boundBufs[0]->_length - _boundOffs[0];
            }
            PectinV3DTexture *t0 = _boundTexs[0], *t1 = _boundTexs[1];
            int done = 0;
            if (!strcmp(cfn, "compute_clear") && t0 && t0->_contents) {
                /* no GPU clear: t0 holds stale data, marked like the output of any kernel not run */
                rv_cs_mark(t0->_contents, rv_gpu_clear(t0, 0.0f, 0.0f, 0.0f, 0.0f) ? 0 : 1);
                return;
            }
            /* a dirty source (from a kernel we could not run) keeps the output dirty; the hand
             * kernels read stored channels, so a swizzled source is not run by them (logged) */
            if (t0 && (t0->_rvSwizzle || t0->_rvKind != RV_TEX_2D || (t1 && t1->_rvKind != RV_TEX_2D))) {
                static int sSwzCs = 0;
                if (sSwzCs++ < 4) pectin_public_log("WindowServer compute kernel on a swizzled or not 2D texture without its "
                                                   "AIR pipeline: not run (the hand kernels read 2D stored channels)");
            } else if (t0 && !rv_cs_dirty(t0->_contents)) {
                if (pectin_has_prefix(cfn, "variable_blur_downsample_compute") ||
                    !strcmp(cfn, "variable_blur_copy_base_mip_compute")) {
                    /* Variable-blur pyramid kernels run natively on V3D via _pso->_mfcs above;
                     * never silently no-op or fall back to CPU blur if AIR compute is disabled. */
                    done = 0;
                } else if (!strcmp(cfn, "Kbds_TimgXh_Isrc") || !strcmp(cfn, "Kbds_TimgXhu_Isrc")) {
                    done = rv_gpu_cs_capture_ex(t0, t1, u, ul, 0);
                } else if (!strcmp(cfn, "Kbds_TimgBsovXh_Isrc")) {
                    done = rv_gpu_cs_capture_ex(t0, t1, u, ul, 1);
                } else if (!strcmp(cfn, "Kbdsd_TimgXhu_Isrc") || pectin_has_prefix(cfn, "Kbdsd_TimgXh_Isrc")) {
                    const uint8_t *u9 = NULL; NSUInteger ul9 = 0;
                    if (_inlineLens[9]) { u9 = _inlineBytes[9]; ul9 = _inlineLens[9]; }
                    else if (_boundBufs[9] && _boundBufs[9]->_contents && _boundOffs[9] < _boundBufs[9]->_length) {
                        u9 = (const uint8_t *)_boundBufs[9]->_contents + _boundOffs[9]; ul9 = _boundBufs[9]->_length - _boundOffs[9];
                    }
                    if (!strcmp(cfn, "Kbdsd_TimgXhu_Isrc")) {
                        done = rv_gpu_hdr_backdrop_quarter(t0, t1, u, ul, u9, ul9, grid, tg);
                    } else {
                        done = rv_gpu_cs_capture_ds(t0, t1, u, ul, u9, ul9);
                    }
                } else {
                    done = rv_gpu_cs_run_blur(cfn, t0, t1, u, ul);
                }
            }
            if (done) { rv_cs_mark(t1->_contents, 0); return; }
        }
        int first = 1;
        for (int i = 0; i < 16; ++i) {
            PectinV3DTexture *t = _boundTexs[i];
            if (!t) continue;
            if (first && !rv_cs_dirty(t->_contents)) { first = 0; continue; } /* the kernel's source */
            first = 0;
            rv_cs_mark(t->_contents, 1);
            rv_tex_mark_cpu_wrote(t);
        }
        return;
    }
    /* No V3D implementation of this kernel (a built-in-library function other than the
     * self-test kernels above, or those without the hardware context): it is not run and the
     * command buffer fails with the reason, as Metal reports GPU work that did not execute. */
    {
        char m[256];
        snprintf(m, sizeof(m), "compute kernel %s has no V3D implementation: not run",
                 _pso->_fnName ? [_pso->_fnName UTF8String] : "(unnamed)");
        if (!_cb->_rvErr[0]) snprintf(_cb->_rvErr, sizeof(_cb->_rvErr), "%s", m);
        static int sLogs = 0;
        if (sLogs < 20) { ++sLogs; pectin_public_log(m); }
    }
}
- (void)dispatchThreads:(MTLSize)threads threadsPerThreadgroup:(MTLSize)tg {
    MTLSize grid = {
        (threads.width  + (tg.width  ? tg.width  : 1) - 1) / (tg.width  ? tg.width  : 1),
        (threads.height + (tg.height ? tg.height : 1) - 1) / (tg.height ? tg.height : 1),
        (threads.depth  + (tg.depth  ? tg.depth  : 1) - 1) / (tg.depth  ? tg.depth  : 1)
    };
    /* non-uniform threadgroups: the threads past the grid do not run */
    if (_cb && _pso && _pso->_mfcs) { [self rvDispatchAir:grid threadsPerThreadgroup:tg threads:&threads]; return; }
    [self dispatchThreadgroups:grid threadsPerThreadgroup:tg];
}
/* MTLDispatchThreadgroupsIndirectArguments (3 x uint32): V3D's CSD takes the threadgroup counts
 * from its registers, so they are read when the dispatch runs (after the work before it), as
 * Mesa's v3dv does for vkCmdDispatchIndirect */
- (void)dispatchThreadgroupsWithIndirectBuffer:(id)b indirectBufferOffset:(NSUInteger)o
                         threadsPerThreadgroup:(MTLSize)tg {
    if (!_cb) return;
    PectinV3DBuffer *buf = (b && pectin_is_cls(b, "PectinV3DBuffer")) ? (PectinV3DBuffer *)b : nil;
    if (!buf || (o & 3u) || o + 12u > buf->_length || !rv_buf_cpu(buf)) {
        char m[160];
        snprintf(m, sizeof(m), "indirect dispatch: no 12-byte arguments at offset %lu of the buffer", (unsigned long)o);
        if (!_cb->_rvErr[0]) snprintf(_cb->_rvErr, sizeof(_cb->_rvErr), "%s", m);
        pectin_public_log(m);
        return;
    }
    const uint32_t *a = (const uint32_t *)((const uint8_t *)buf->_contents + o);
    MTLSize grid = { a[0], a[1], a[2] };
    if (!grid.width || !grid.height || !grid.depth) return; /* an empty grid does nothing */
    [self dispatchThreadgroups:grid threadsPerThreadgroup:tg];
}
- (void)endEncoding { mfws_submit_async(); }
@end

/* -[MTLBlitCommandEncoder generateMipmapsForTexture:] on the GPU. Level l is made from level
 * l - 1 by kernel pectin_generate_mip (graphics/compiler/mfcs_mip.metal: each texel the bilinear
 * sample of the level above at its normalised centre, sRGB formats filtered in linear space -
 * bit-exact with what Apple's GPUs compute, tests/graphics/mfcs/mip_capture.m). Its AIR is built in
 * (mfcs_mip_air.h) and mfcs translates it like any application kernel; each level is one
 * dispatch through the compute encoder (views of the two levels, a linear clamp-to-edge
 * sampler), in order, synchronously, like the other blit commands. What cannot run - a texture
 * that is not ours, a level view or format mfcs refuses - fails the command buffer with the
 * reason (status Error), as Metal reports GPU work that did not execute. 3D textures: kernel
 * pectin_generate_mip3d, the trilinear sample at each texel's centre (a 2x2x2 box), one dispatch
 * per level from 3D views - bit-exact with Apple's on Apple's GPU (mip_capture's 3d_* cases). */
#include "mfcs_mip_air.h"
#include "mfcs_mip3d_air.h"
#include "mfcs_fill_buffer_air.h"
#include "mfcs_copy_bytes_air.h"
#include "mfcs_decode_bc_air.h"
#include "mfcs_resolve_air.h"
#include "mfcs_texels_air.h"
#include "mfcs_pvrtc_air.h"
/* The plug-in's built-in kernels (graphics/compiler/mfcs_*.metal, AIR built in): translated once
 * by mfcs and run through the compute encoder like an application kernel. */
enum { RV_BUILTIN_MIP = 0, RV_BUILTIN_FILL = 1, RV_BUILTIN_COPY = 2, RV_BUILTIN_MIP3D = 3, RV_BUILTIN_DECODE_BC = 4,
       RV_BUILTIN_RESOLVE = 5, RV_BUILTIN_TEXELS = 6, RV_BUILTIN_PVRTC = 7,
       RV_BUILTIN_COUNT };
static const struct { const unsigned char *air; size_t size; const char *name; } kRvBuiltin[RV_BUILTIN_COUNT] = {
    { kMfcsMipAir, sizeof(kMfcsMipAir), MFCS_MIP_KERNEL },
    { kMfcsFillAir, sizeof(kMfcsFillAir), MFCS_FILL_KERNEL },
    { kMfcsCopyAir, sizeof(kMfcsCopyAir), MFCS_COPY_KERNEL },
    { kMfcsMip3DAir, sizeof(kMfcsMip3DAir), MFCS_MIP3D_KERNEL },
    { kMfcsDecodeAir, sizeof(kMfcsDecodeAir), MFCS_DECODE_KERNEL },
    { kMfcsResolveAir, sizeof(kMfcsResolveAir), MFCS_RESOLVE_KERNEL },
    { kMfcsTexelsAir, sizeof(kMfcsTexelsAir), MFCS_TEXELS_KERNEL },
    { kMfcsPvrtcAir, sizeof(kMfcsPvrtcAir), MFCS_PVRTC_KERNEL },
};
static pectin_unfair_lock gRvBuiltinLock = PECTIN_UNFAIR_LOCK_INIT;
static PectinV3DComputePipelineState *gRvBuiltinPso[RV_BUILTIN_COUNT];
static char gRvBuiltinErr[RV_BUILTIN_COUNT][256];   /* the translation failed: why (the AIR does not change) */
static PectinV3DSamplerState *gRvMipSampler;      /* linear, clamp to edge, normalised (the mip kernels') */
static PectinV3DComputePipelineState *rv_builtin_pipeline(int k, PectinV3DDevice *dev, char *why, size_t whyLen) {
    os_unfair_lock_lock(&gRvBuiltinLock);
    if (!gRvBuiltinPso[k] && !gRvBuiltinErr[k][0]) {
        char emsg[320];
        emsg[0] = 0;
        struct mfcs_pipeline *mp = NULL;
        if (!gDev.conn || !mfcs_init(gDev.conn))
            snprintf(emsg, sizeof(emsg), "V3D compute back end unavailable");
        else
            mp = mfcs_pipeline_create(kRvBuiltin[k].air, kRvBuiltin[k].size, kRvBuiltin[k].name, NULL, emsg, sizeof(emsg));
        if (mp && k == RV_BUILTIN_MIP)
            /* each level is made from the one above, so the source is read at full precision
             * (RGB10A2 / 16-bit float: in the shader, not through the TMU's fp16 result) */
            mfcs_pipeline_set_exact_sampling(mp, 1u << 0);
        if (mp) {
            PectinV3DComputePipelineState *pso = [[PectinV3DComputePipelineState alloc] init];
            pso->_device = dev;
            pso->_fnName = [[NSString stringWithUTF8String:kRvBuiltin[k].name] retain];
            pso->_mfcs = mp;
            if ((k == RV_BUILTIN_MIP || k == RV_BUILTIN_MIP3D) && !gRvMipSampler) {
                PectinV3DSamplerState *s = [[PectinV3DSamplerState alloc] init];
                s->_device = dev;
                s->_rvValid = 1;
                s->_rvNormalized = 1;
                s->_rvLinear = 1;
                s->_rvMinLinear = 1;
                s->_rvMagLinear = 1;
                s->_rvAddrS = s->_rvAddrT = s->_rvAddrR = 0;   /* MTLSamplerAddressModeClampToEdge */
                s->_rvMip = 0;
                gRvMipSampler = s;
            }
            __sync_synchronize();
            gRvBuiltinPso[k] = pso;
        } else {
            snprintf(gRvBuiltinErr[k], sizeof(gRvBuiltinErr[k]), "%s", emsg[0] ? emsg : "translation failed");
        }
    }
    PectinV3DComputePipelineState *pso = gRvBuiltinPso[k];
    if (!pso) snprintf(why, whyLen, "kernel %s: %s", kRvBuiltin[k].name, gRvBuiltinErr[k]);
    os_unfair_lock_unlock(&gRvBuiltinLock);
    return pso;
}

static void rv_blit_fail(PectinV3DCommandBuffer *cb, const char *what, const char *why) {
    char m[360];
    snprintf(m, sizeof(m), "%s %s", what, why);
    if (!cb->_rvErr[0]) snprintf(cb->_rvErr, sizeof(cb->_rvErr), "%s", m);
    static int sLogs = 0;
    if (sLogs < 20) { ++sLogs; pectin_public_log(m); }
}
/* why a copy region of 't' is not one Metal allows (1, why written), else 0: an array slice / cube
 * face 'slice', or a 3D texture's depth planes o.z..o.z+sz.depth-1 */
static int rv_tex_region_why(PectinV3DTexture *t, NSUInteger slice, NSUInteger level, MTLOrigin o, MTLSize sz,
                             const char *side, char *why, size_t whyLen) {
    uint8_t *p = NULL;
    NSUInteger pitch = 0, w = 0, h = 0;
    const NSUInteger imgs = rv_tex_imgs(t, level);
    if (t->_rvKind == RV_TEX_3D ? slice != 0 : slice >= imgs) {
        snprintf(why, whyLen, "%s slice %lu: the %s texture has %lu slice(s)", side, (unsigned long)slice,
                 rv_kind_name(t->_rvKind), (unsigned long)(t->_rvKind == RV_TEX_3D ? 1 : imgs));
    } else if (t->_rvKind == RV_TEX_3D ? (o.z >= imgs || sz.depth > imgs - o.z) : (o.z || sz.depth != 1)) {
        snprintf(why, whyLen, "%s depth %lu+%lu: the %s texture is %lu deep at level %lu", side, (unsigned long)o.z,
                 (unsigned long)sz.depth, rv_kind_name(t->_rvKind),
                 (unsigned long)(t->_rvKind == RV_TEX_3D ? imgs : 1), (unsigned long)level);
    } else if (t->_rvYccOrder == 3) {
        snprintf(why, whyLen, "%s: copies of two-plane Y'CbCr textures (format %lu) are not supported", side,
                 (unsigned long)t->_pixelFormat);
    } else if (!pectin_tex_level(t, level, &p, &pitch, &w, &h)) {
        snprintf(why, whyLen, "the %s %lux%lu texture has no level %lu", side, (unsigned long)t->_width,
                 (unsigned long)t->_height, (unsigned long)level);
    } else if (pectin_compressed(t->_pixelFormat) &&
               (!pectin_block_range(o.x, sz.width, w, pectin_block(t->_pixelFormat).width) ||
                !pectin_block_range(o.y, sz.height, h, pectin_block(t->_pixelFormat).height))) {
        snprintf(why, whyLen, "%s region (%lu,%lu)+%lux%lu must cover whole compressed blocks or end at the edge of level %lu "
                 "(%lux%lu)", side, (unsigned long)o.x, (unsigned long)o.y, (unsigned long)sz.width, (unsigned long)sz.height,
                 (unsigned long)level, (unsigned long)w, (unsigned long)h);
    } else if (o.x > w || sz.width > w - o.x || o.y > h || sz.height > h - o.y) {
        snprintf(why, whyLen, "%s region (%lu,%lu)+%lux%lu is outside level %lu (%lux%lu)", side, (unsigned long)o.x,
                 (unsigned long)o.y, (unsigned long)sz.width, (unsigned long)sz.height, (unsigned long)level,
                 (unsigned long)w, (unsigned long)h);
    } else {
        return 0;
    }
    return 1;
}
/* The GPU memory of 't' as a buffer for pectin_copy_bytes (retained; nil + why): the rows of level
 * 'level' from pixel (x, y), at *off, *pitch bytes apart. A texture made from a buffer is that
 * buffer; a texture in a BO (its own, an IOSurface's V3D import) a buffer over the BO; one in host
 * memory a buffer over its rows, which the dispatch runs from a GPU mirror like any host-memory
 * binding (*host = 1: what the GPU wrote is copied back into the texture's memory). A UIF
 * Stencil8 texture gives a linear copy of the region, which rv_tex_s8_store puts back. */
static PectinV3DBuffer *rv_tex_mem(PectinV3DTexture *t, NSUInteger level, NSUInteger x, NSUInteger y, NSUInteger rowBytes,
                                     NSUInteger rows, BOOL writes, NSUInteger *off, NSUInteger *pitch, int *host,
                                     char *why, size_t whyLen) {
    uint8_t *p = NULL;
    NSUInteger lp = 0, lw = 0, lh = 0;
    *host = 0;
    if (!t->_contents || !pectin_tex_level(t, level, &p, &lp, &lw, &lh)) {
        snprintf(why, whyLen, "the %lux%lu texture has no memory for level %lu", (unsigned long)t->_width,
                 (unsigned long)t->_height, (unsigned long)level);
        return nil;
    }
    const PectinBlock block = pectin_block(t->_pixelFormat);
    const NSUInteger at = (NSUInteger)(p - (uint8_t *)t->_contents) +
                          (y / lh * pectin_blocks(lh, block.height) + y % lh / block.height) * lp + (x / block.width) * pectin_bpp(t->_pixelFormat);
    const NSUInteger extent = (rows - 1) * lp + rowBytes;
    if (rv_tex_s8_uif(t)) {
        *host = 1;
        *off = 0;
        *pitch = (rowBytes + 63) & ~63UL;
        PectinV3DBuffer *b = [[PectinV3DBuffer alloc] initWithDevice:t->_device conn:gDev.conn length:*pitch * rows];
        if (!b) {
            snprintf(why, whyLen, "no memory for a %lux%lu stencil copy", (unsigned long)rowBytes, (unsigned long)rows);
            return nil;
        }
        if (!writes) {
            mfws_flush();
            rv_tex_sync_for_cpu(t);
            rv_tex_s8_move(t, level, x, y, rowBytes, rows, b->_contents, *pitch, YES);
            [b didModifyRange:(NSRange){ 0, b->_length }];
        }
        return b;
    }
    *pitch = lp;
    if (t->_parentBuf) {
        *off = t->_parentBufOff + t->_rvViewBaseOff + at;
        return [t->_parentBuf retain];
    }
    (void)pectin_tex_ensure_gpu_va(t);   /* IOSurface: imported into the GPU address space */
    if (t->_boHandle && t->_gpuVa) {
        NSUInteger base = t->_rvViewBaseOff;   /* t->_contents in the BO */
        if (t->_iosurface && IOSurfaceGetBaseAddress(t->_iosurface))
            base = (NSUInteger)((uint8_t *)t->_contents - (uint8_t *)IOSurfaceGetBaseAddress(t->_iosurface));
        PectinV3DBuffer *b = [[PectinV3DBuffer alloc] initNoCopyWithDevice:t->_device bytes:(uint8_t *)t->_contents - base
                                                                        length:base + at + extent deallocator:nil];
        b->_boHandle = t->_boHandle;   /* not owned: _isNoCopy, no _conn */
        b->_gpuVa = t->_gpuVa;
        *off = base + at;
        return b;
    }
    if (writes && t->_iosurface && t->_ioLockOpts == 1u) {
        snprintf(why, whyLen, "the destination IOSurface is mapped read-only and has no V3D import");
        return nil;
    }
    *host = 1;
    *off = 0;
    return [[PectinV3DBuffer alloc] initNoCopyWithDevice:t->_device bytes:(uint8_t *)t->_contents + at
                                                    length:extent deallocator:nil];
}
/* pectin_copy_bytes wrote the linear copy 'b' of a UIF Stencil8 region (rv_tex_mem): put it back */
static void rv_tex_s8_store(PectinV3DTexture *t, NSUInteger level, NSUInteger x, NSUInteger y, NSUInteger rowBytes,
                            NSUInteger rows, PectinV3DBuffer *b, NSUInteger pitch) {
    if (!rv_tex_s8_uif(t)) return;
    void *linear = rv_buf_cpu(b);
    if (!linear) return;
    mfws_flush();
    rv_tex_sync_for_cpu(t);
    rv_tex_s8_move(t, level, x, y, rowBytes, rows, linear, pitch, NO);
    PectinV3DTexture *root = rv_tex_root(t);
    if (root->_boHandle && root->_conn) {
        const uint64_t handle = root->_boHandle;
        IOConnectCallScalarMethod(root->_conn, 7, &handle, 1, NULL, NULL);
    }
}
/* after pectin_copy_bytes wrote texture 't' (done) or failed to (WindowServer: its contents are stale) */
static void rv_blit_tex_wrote(PectinV3DTexture *t, int host, BOOL done) {
    if (!done) {
        if (gIsWindowServer && t->_contents) rv_cs_mark(t->_contents, 1);
        return;
    }
    if (host) rv_tex_mark_cpu_wrote(t);
    else rv_tex_mark_gpu_wrote(t, 0);
    if (gIsWindowServer && t->_contents) rv_cs_mark(t->_contents, 0);
    if (gIsWindowServer && t->_viewOf && t->_viewOf->_contents) rv_cs_mark(t->_viewOf->_contents, 0);
}
/* 'rows' rows of 'rowBytes' bytes from src+sOff (sPitch apart) to dst+dOff (dPitch apart) by
 * kernel pectin_copy_bytes (graphics/compiler/mfcs_copy_bytes.metal; on Apple's GPU it writes the same
 * bytes as Apple's blits, tests/graphics/mfcs/copy_check.m): each side bound at the word of its first byte,
 * one thread per destination word, dispatches of at most 65535 threadgroups per dimension (the
 * CSD's limit) and 2 GiB of rows. YES if it ran; NO with why, or with the command buffer's error. */
static BOOL rv_blit_copy_rows(PectinV3DCommandBuffer *cb, PectinV3DBuffer *dst, NSUInteger dOff, NSUInteger dPitch,
                              PectinV3DBuffer *src, NSUInteger sOff, NSUInteger sPitch, NSUInteger rowBytes,
                              NSUInteger rows, char *why, size_t whyLen) {
    if (!rows || !rowBytes) return YES;
    PectinV3DComputePipelineState *pso = rv_builtin_pipeline(RV_BUILTIN_COPY, dst->_device, why, whyLen);
    if (!pso) return NO;
    PectinV3DComputeCommandEncoder *ce = [[PectinV3DComputeCommandEncoder alloc] init];
    ce->_cb = cb;
    [ce setComputePipelineState:pso];
    const int hadErr = cb->_rvErr[0] != 0;
    const NSUInteger maxBytes = (16u << 20) - 1024u;   /* (3 + maxBytes + 3) / 4 words <= 65535 groups of 64 */
    const NSUInteger maxPitch = dPitch > sPitch ? dPitch : sPitch;
    NSUInteger maxRows = 65535u;
    if (maxPitch && maxRows > ((NSUInteger)1u << 31) / maxPitch) maxRows = ((NSUInteger)1u << 31) / maxPitch;
    if (!maxRows) maxRows = 1;
    BOOL ok = YES;
    for (NSUInteger r0 = 0; r0 < rows && ok; r0 += maxRows) {
        for (NSUInteger c0 = 0; c0 < rowBytes && ok; c0 += maxBytes) {
            const NSUInteger nr = rows - r0 < maxRows ? rows - r0 : maxRows;
            const NSUInteger nb = rowBytes - c0 < maxBytes ? rowBytes - c0 : maxBytes;
            const NSUInteger d = dOff + r0 * dPitch + c0, s = sOff + r0 * sPitch + c0;
            const NSUInteger words = (3u + nb + 3u) / 4u;
            const uint32_t prm[8] = { (uint32_t)(d & 3u), (uint32_t)(s & 3u), (uint32_t)nb, (uint32_t)nr,
                                      (uint32_t)dPitch, (uint32_t)sPitch, (uint32_t)words, 0 };
            [ce setBuffer:dst offset:d & ~(NSUInteger)3u atIndex:0];
            [ce setBuffer:src offset:s & ~(NSUInteger)3u atIndex:1];
            [ce setBytes:prm length:sizeof(prm) atIndex:2];
            const MTLSize threads = { words, nr, 1 }, tg = { 64, 1, 1 };
            [ce dispatchThreads:threads threadsPerThreadgroup:tg];
            if (cb->_rvErr[0] && !hadErr) ok = NO;   /* the dispatch failed: its reason is recorded */
        }
    }
    [ce setBuffer:nil offset:0 atIndex:0];
    [ce setBuffer:nil offset:0 atIndex:1];
    [ce release];
    return ok;
}

/* The texels of the blocks that a copy wrote to 't': see _rvDecoded. */
static BOOL rv_blit_decode(PectinV3DCommandBuffer *cb, PectinV3DTexture *t, NSUInteger level, NSUInteger img, MTLOrigin o,
                           NSUInteger w, NSUInteger h, char *why, size_t whyLen) {
    PectinV3DTexture *texels = t->_rvDecoded;
    if (!texels) return YES;
    const NSUInteger y = img * rv_lvl_h(t, level) + o.y, bpp = pectin_bpp(texels->_pixelFormat);
    NSUInteger sOff = 0, sPitch = 0, dOff = 0, dPitch = 0;
    int sHost = 0, dHost = 0;
    PectinV3DComputePipelineState *pso = rv_builtin_pipeline(RV_BUILTIN_DECODE_BC, t->_device, why, whyLen);
    PectinV3DBuffer *sm = pso ? rv_tex_mem(t, level, o.x, y, pectin_blocks(w, 4) * 16u, pectin_blocks(h, 4), NO, &sOff,
                                           &sPitch, &sHost, why, whyLen) : nil;
    PectinV3DBuffer *dm = sm ? rv_tex_mem(texels, level, o.x, y, w * bpp, h, YES, &dOff, &dPitch, &dHost, why, whyLen) : nil;
    BOOL done = NO;
    if (dm) {
        const uint32_t kind = t->_pixelFormat == 151 ? 1u : t->_pixelFormat == 150 ? 2u : 0u;
        const uint32_t prm[8] = { 0, 0, (uint32_t)(dPitch >> 2), (uint32_t)(sPitch >> 2), (uint32_t)w, (uint32_t)h, kind, 0 };
        const int hadErr = cb->_rvErr[0] != 0;
        PectinV3DComputeCommandEncoder *ce = [[PectinV3DComputeCommandEncoder alloc] init];
        ce->_cb = cb;
        [ce setComputePipelineState:pso];
        [ce setBuffer:dm offset:dOff atIndex:0];
        [ce setBuffer:sm offset:sOff atIndex:1];
        [ce setBytes:prm length:sizeof(prm) atIndex:2];
        [ce dispatchThreads:(MTLSize){ pectin_blocks(w, 4), pectin_blocks(h, 4), 1 }
            threadsPerThreadgroup:(MTLSize){ 16, 1, 1 }];
        [ce release];
        done = hadErr || !cb->_rvErr[0];
        rv_blit_tex_wrote(texels, dHost, done);
    }
    [sm release];
    [dm release];
    return done;
}

static pectin_unfair_lock gRvTexelsLock = PECTIN_UNFAIR_LOCK_INIT;
/* one image of 'root' from its blocks */
static BOOL rv_make_texels(PectinV3DCommandBuffer *cb, PectinV3DTexture *root, NSUInteger level, NSUInteger img, char *why,
                           size_t whyLen) {
    const NSUInteger pf = root->_pixelFormat, w = root->_width >> level ?: 1, h = rv_lvl_h(root, level);
    const BOOL pvrtc = pectin_pvrtc(pf);
    const NSRange levels = { level, 1 }, slices = { img, 1 };
    const NSUInteger to = pectin_texel_format(pf);
    PectinV3DComputePipelineState *pso = rv_builtin_pipeline(pvrtc ? RV_BUILTIN_PVRTC : RV_BUILTIN_TEXELS, root->_device, why, whyLen);
    PectinV3DTexture *texels = pso ? [root->_rvTexels rvViewWithPixelFormat:to == 71 ? 70 : to textureType:2 levels:levels
                                                                     slices:slices swizzle:RV_SWIZZLE_IDENTITY] : nil;
    PectinV3DTexture *blocks = nil;
    PectinV3DBuffer *mem = nil;
    NSUInteger off = 0, pitch = 0;
    int host = 0;
    if (texels && pvrtc)
        mem = rv_tex_mem(root, level, 0, img * h, pectin_blocks(w, pectin_block(pf).width) * 8u, pectin_blocks(h, 4), NO, &off,
                         &pitch, &host, why, whyLen);
    else if (texels)
        blocks = [root rvViewWithPixelFormat:pf textureType:2 levels:levels slices:slices swizzle:RV_SWIZZLE_IDENTITY];
    BOOL done = NO;
    if (mem || blocks) {
        const int hadErr = cb->_rvErr[0] != 0;
        PectinV3DComputeCommandEncoder *ce = [[PectinV3DComputeCommandEncoder alloc] init];
        ce->_cb = cb;
        [ce setComputePipelineState:pso];
        if (pvrtc) {
            const PectinBlock block = pectin_block(pf);
            const uint32_t m[4] = { (uint32_t)pectin_blocks(w, block.width), (uint32_t)pectin_blocks(h, block.height),
                                    (uint32_t)(pitch >> 2), block.width == 8 };
            const uint32_t opaque = pf < 164;
            [ce setBuffer:mem offset:off atIndex:0];
            [ce setTexture:texels atIndex:0];
            [ce setBytes:m length:sizeof(m) atIndex:1];
            [ce setBytes:&opaque length:sizeof(opaque) atIndex:2];
        } else {
            const uint32_t encoded = to == 71;
            [ce setTexture:blocks atIndex:0];
            [ce setTexture:texels atIndex:1];
            [ce setBytes:&encoded length:sizeof(encoded) atIndex:0];
        }
        [ce dispatchThreads:(MTLSize){ w, h, 1 } threadsPerThreadgroup:(MTLSize){ 8, 8, 1 }];
        [ce release];
        done = hadErr || !cb->_rvErr[0];
    }
    if (!done && !why[0]) snprintf(why, whyLen, "%s", cb->_rvErr[0] ? cb->_rvErr : "no memory for the texels");
    [blocks release];
    [mem release];
    [texels release];
    return done;
}
/* The texels of 't', which it keeps: for shaders that the texture unit cannot read the blocks for. The first use and
 * every write of an image make its texels again.
 * Unlike Apple: V3D reads the blocks of ETC and ASTC only in 2D, and PVRTC not at all. */
static PectinV3DTexture *rv_tex_texels(PectinV3DCommandBuffer *cb, PectinV3DTexture *t, char *why, size_t whyLen) {
    PectinV3DTexture *root = rv_tex_root(t);
    const NSUInteger levels = root->_rvLevels > 1 ? root->_rvLevels : 1, imgs = rv_tex_imgs(root, 0);
    PectinV3DTexture *texels = nil;
    why[0] = 0;
    os_unfair_lock_lock(&gRvTexelsLock);
    if (!root->_rvTexels) {
        id desc = [[objc_getClass("MTLTextureDescriptor") alloc] init];
        [desc setTextureType:rv_kind_mtl(root->_rvKind)];
        [desc setPixelFormat:pectin_texel_format(root->_pixelFormat)];
        [desc setWidth:root->_width];
        [desc setHeight:root->_height];
        [desc setMipmapLevelCount:levels];
        [desc setArrayLength:[root arrayLength]];
        [desc setUsage:3];   /* read and write in shaders */
        root->_rvStale = malloc(levels * imgs);
        if (root->_rvStale) {
            memset(root->_rvStale, 1, levels * imgs);
            root->_rvTexels = [root->_device newTextureWithDescriptor:desc];
        }
        [desc release];
        if (!root->_rvTexels) {
            free(root->_rvStale);
            root->_rvStale = NULL;
            snprintf(why, whyLen, "no memory for the texels of a %lux%lu format %lu texture", (unsigned long)root->_width,
                     (unsigned long)root->_height, (unsigned long)root->_pixelFormat);
        }
    }
    const NSUInteger own = t->_rvLevels > 1 ? t->_rvLevels : 1;
    for (NSUInteger l = t->_rvBaseLevel; l < t->_rvBaseLevel + own && !why[0]; ++l)
        for (NSUInteger i = t->_rvBaseSlice; i < t->_rvBaseSlice + rv_tex_imgs(t, 0) && !why[0]; ++i) {
            uint8_t *stale = &root->_rvStale[l * imgs + i];
            if (*stale && rv_make_texels(cb, root, l, i, why, whyLen)) *stale = 0;
        }
    if (!why[0] && t != root && !t->_rvTexels)
        t->_rvTexels = [root->_rvTexels rvViewWithPixelFormat:pectin_texel_format(t->_pixelFormat) textureType:rv_kind_mtl(t->_rvKind)
                                                       levels:(NSRange){ t->_rvBaseLevel, own }
                                                       slices:(NSRange){ t->_rvBaseSlice, rv_tex_imgs(t, 0) }
                                                      swizzle:t->_rvSwizzle ? t->_rvSwizzle : RV_SWIZZLE_IDENTITY];
    if (!why[0]) texels = t->_rvTexels;
    os_unfair_lock_unlock(&gRvTexelsLock);
    if (!texels && !why[0]) snprintf(why, whyLen, "no view of the texels");
    return texels;
}

@implementation PectinV3DBlitCommandEncoder (PectinBuiltinKernels)
- (void)generateMipmapsForTexture:(id)texture {
    if (!_cb || !texture) return;
    char why[300];
    why[0] = 0;
    if (!pectin_is_cls(texture, "PectinV3DTexture")) {
        snprintf(why, sizeof(why), "the texture is not a V3D texture");
    } else {
        PectinV3DTexture *tex = (PectinV3DTexture *)texture;
        const NSUInteger levels = tex->_rvLevels > 1 ? tex->_rvLevels : 1;
        if (levels < 2) return;   /* one level: nothing to generate */
        const BOOL is3d = tex->_rvKind == RV_TEX_3D;   /* one 3D view per level, kernel pectin_generate_mip3d */
        const NSUInteger slices = is3d ? 1u : rv_tex_imgs(tex, 0);
        const NSUInteger vtype = is3d ? 7u : tex->_rvKind == RV_TEX_1D || tex->_rvKind == RV_TEX_1D_ARRAY ? 0u : 2u;
        PectinV3DComputePipelineState *pso = rv_builtin_pipeline(is3d ? RV_BUILTIN_MIP3D : RV_BUILTIN_MIP, tex->_device, why, sizeof(why));
        PectinV3DSamplerState *ss = gRvMipSampler;
        if (pso) {
            PectinV3DComputeCommandEncoder *ce = [[PectinV3DComputeCommandEncoder alloc] init];
            ce->_cb = _cb;
            [ce setComputePipelineState:pso];
            [ce setSamplerState:ss atIndex:0];
            const int hadErr = _cb->_rvErr[0] != 0;
            for (NSUInteger q = 0; q < levels * slices && !(!hadErr && _cb->_rvErr[0]); ++q) {
                const NSUInteger l = 1 + q / slices;
                if (l >= levels) break;
                const NSRange src = { l - 1, 1 }, dst = { l, 1 }, slice = { q % slices, 1 };
                PectinV3DTexture *sv = [tex rvViewWithPixelFormat:tex->_pixelFormat textureType:vtype levels:src
                                                             slices:slice swizzle:0x05040302u];
                PectinV3DTexture *dv = [tex rvViewWithPixelFormat:tex->_pixelFormat textureType:vtype levels:dst
                                                             slices:slice swizzle:0x05040302u];
                if (!sv || !dv) {
                    snprintf(why, sizeof(why), "level %lu of the %lux%lu format %lu texture has no view",
                             (unsigned long)(sv ? l : l - 1), (unsigned long)tex->_width,
                             (unsigned long)tex->_height, (unsigned long)tex->_pixelFormat);
                    [sv release];
                    [dv release];
                    break;
                }
                [ce setTexture:sv atIndex:0];
                [ce setTexture:dv atIndex:1];
                const MTLSize threads = { dv->_width, dv->_height, is3d ? rv_tex_imgs(dv, 0) : 1u };
                const MTLSize tg = is3d ? (MTLSize){ 4, 4, 4 } : (MTLSize){ 8, 8, 1 };
                [ce dispatchThreads:threads threadsPerThreadgroup:tg];
                [sv release];
                [dv release];
                if (!hadErr && _cb->_rvErr[0]) break;   /* the dispatch failed: its reason is recorded */
            }
            [ce setTexture:nil atIndex:0];
            [ce setTexture:nil atIndex:1];
            [ce release];
        }
    }
    if (why[0]) {
        char m[340];
        snprintf(m, sizeof(m), "generateMipmapsForTexture: %s", why);
        if (!_cb->_rvErr[0]) snprintf(_cb->_rvErr, sizeof(_cb->_rvErr), "%s", m);
        static int sLogs = 0;
        if (sLogs < 20) { ++sLogs; pectin_public_log(m); }
    }
}
/* -fillBuffer:range:value: on V3D: kernel pectin_fill_buffer (graphics/compiler/mfcs_fill_buffer.metal;
 * on Apple's GPU it writes the same bytes as Apple's fillBuffer, tests/graphics/mfcs/fill_check.m). The
 * buffer is bound at the word holding the range's first byte; one thread per 4-byte word, the
 * partly covered first and last words written only in the range's bytes. A host-memory buffer
 * runs through its GPU mirror like any compute binding. In order and synchronous, like the
 * other blit commands; what cannot run fails the command buffer with the reason. */
- (void)fillBuffer:(PectinV3DBuffer *)buffer range:(NSRange)range value:(uint8_t)value {
    if (!_cb || !buffer || !range.length) return;
    char why[300];
    why[0] = 0;
    if (!pectin_is_cls(buffer, "PectinV3DBuffer")) {
        snprintf(why, sizeof(why), "the buffer is not a V3D buffer");
    } else {
        PectinV3DBuffer *buf = (PectinV3DBuffer *)buffer;
        if (range.location > buf->_length || range.length > buf->_length - range.location) {
            snprintf(why, sizeof(why), "range %lu+%lu is outside the %lu-byte buffer", (unsigned long)range.location,
                     (unsigned long)range.length, (unsigned long)buf->_length);
        } else {
            PectinV3DComputePipelineState *pso = rv_builtin_pipeline(RV_BUILTIN_FILL, buf->_device, why, sizeof(why));
            if (pso) {
                PectinV3DComputeCommandEncoder *ce = [[PectinV3DComputeCommandEncoder alloc] init];
                ce->_cb = _cb;
                [ce setComputePipelineState:pso];
                const int hadErr = _cb->_rvErr[0] != 0;
                /* at most 65535 threadgroups of 64 words per dispatch (the CSD's limit) */
                const NSUInteger chunkWords = 65535u * 64u;
                NSUInteger word = range.location & ~(NSUInteger)3u;      /* byte offset of the bound word */
                NSUInteger head = range.location & 3u, left = range.length;
                while (left) {
                    const NSUInteger words = (head + left + 3u) / 4u;
                    const NSUInteger runWords = words < chunkWords ? words : chunkWords;
                    const NSUInteger runBytes = runWords * 4u - head < left ? runWords * 4u - head : left;
                    const uint32_t prm[4] = { (uint32_t)head, (uint32_t)runBytes, value * 0x01010101u, 0 };
                    [ce setBuffer:buf offset:word atIndex:0];
                    [ce setBytes:prm length:sizeof(prm) atIndex:1];
                    const MTLSize threads = { runWords, 1, 1 }, tg = { 64, 1, 1 };
                    [ce dispatchThreads:threads threadsPerThreadgroup:tg];
                    if (!hadErr && _cb->_rvErr[0]) break;   /* the dispatch failed: its reason is recorded */
                    word += runWords * 4u;
                    left -= runBytes;
                    head = 0;
                }
                [ce setBuffer:nil offset:0 atIndex:0];
                [ce release];
            }
        }
    }
    if (why[0]) {
        char m[340];
        snprintf(m, sizeof(m), "fillBuffer:range:value: %s", why);
        if (!_cb->_rvErr[0]) snprintf(_cb->_rvErr, sizeof(_cb->_rvErr), "%s", m);
        static int sLogs = 0;
        if (sLogs < 20) { ++sLogs; pectin_public_log(m); }
    }
}
@end

#include "mfws_glue.inc"   /* V3D back end: rv_gpu_try(), mfws_flush() (PECTIN_WS_GPU=0: off) */
static void rv_ws_air_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
/* the tile functions' bindings (-setTile*:) live on an internal compute encoder of the
 * command buffer; -dispatchThreadsPerTile: runs the tile render pipeline's kernel there. */
static PectinV3DComputeCommandEncoder *rv_tile_ce(PectinV3DComputeCommandEncoder **slot, PectinV3DCommandBuffer *cb) {
    if (!*slot) {
        *slot = [[PectinV3DComputeCommandEncoder alloc] init];
        (*slot)->_cb = cb;
    }
    return *slot;
}
/* -dispatchThreadsPerTile: once the pass's draws so far are in the attachments' memory: one
 * threadgroup of 'tpt' threads per tw x th tile of the w x h render area, the attachments of the
 * tile memory's render targets at MFCS_TILE_RT_SLOT (rts[i] = colour attachment i, of mipmap level
 * lvls[i]). YES if it ran; NO with why (empty: the command buffer's error says why). */
static BOOL rv_tile_dispatch(PectinV3DComputeCommandEncoder *ce, PectinV3DRenderPipelineState *pso,
                             PectinV3DTexture *const *rts, const NSUInteger *lvls, const NSUInteger *imgs, unsigned nrts, uint32_t w,
                             uint32_t h, uint32_t tw, uint32_t th, MTLSize tpt, char *why, size_t whyLen) {
    why[0] = 0;
    PectinV3DComputePipelineState *cs = (PectinV3DComputePipelineState *)pso->_rvTileCs;
    struct mfcs_pipeline *mp = cs ? (struct mfcs_pipeline *)cs->_mfcs : NULL;
    if (!mp) { snprintf(why, whyLen, "dispatchThreadsPerTile: the pipeline state is not a tile render pipeline"); return NO; }
    const char *fn = cs->_fnName ? [cs->_fnName UTF8String] : "?";
    const uint32_t mask = mfcs_pipeline_tile_rt_mask(mp);
    const NSUInteger maxT = mfcs_pipeline_max_threads(mp);
    if (!w || !h) { snprintf(why, whyLen, "dispatchThreadsPerTile %s: the pass has no render area", fn); return NO; }
    if (!tpt.width || !tpt.height || tpt.depth != 1 || tpt.width > tw || tpt.height > th || tpt.width * tpt.height > maxT) {
        snprintf(why, whyLen, "dispatchThreadsPerTile %s: %lux%lux%lu threads for a %ux%u tile (at most %lu threads)", fn,
                 (unsigned long)tpt.width, (unsigned long)tpt.height, (unsigned long)tpt.depth, tw, th, (unsigned long)maxT);
        return NO;
    }
    if ((tpt.width & 1u) || (tpt.height & 1u) || tpt.width > 32u || tpt.height > 32u) {
        /* the kernel runs its threads in the order Apple's GPUs do (air2nir tile_thread), which
         * they define for even sizes up to 32 */
        snprintf(why, whyLen, "dispatchThreadsPerTile %s: %lux%lu threads per tile (V3D runs tile functions with an even "
                 "number of threads up to 32 in each direction, in Apple's 2x2-quad order)", fn,
                 (unsigned long)tpt.width, (unsigned long)tpt.height);
        return NO;
    }
    if (pso->_rvTileTgMatch && (tpt.width != tw || tpt.height != th)) {
        snprintf(why, whyLen, "dispatchThreadsPerTile %s: threadgroupSizeMatchesTileSize, but %lux%lu threads for a %ux%u tile",
                 fn, (unsigned long)tpt.width, (unsigned long)tpt.height, tw, th);
        return NO;
    }
    for (unsigned i = 0; i < MFRP_MAX_RTS; ++i) {
        if (!(mask >> i & 1u)) continue;
        PectinV3DTexture *t = i < nrts ? rts[i] : nil;
        if (!t) {
            snprintf(why, whyLen, "dispatchThreadsPerTile %s: render target %u of its tile memory is not a colour attachment of "
                     "the pass%s", fn, i, nrts == 1 ? " (this render encoder keeps colour attachment 0 only)" : "");
            return NO;
        }
        if (lvls && lvls[i]) {
            snprintf(why, whyLen, "dispatchThreadsPerTile %s: colour attachment %u is mipmap level %lu (tile memory of level 0 only)",
                     fn, i, (unsigned long)lvls[i]);
            return NO;
        }
        if (imgs && imgs[i]) {
            snprintf(why, whyLen, "dispatchThreadsPerTile %s: colour attachment %u is slice / depth plane %lu (tile memory of "
                     "the first image only)", fn, i, (unsigned long)imgs[i]);
            return NO;
        }
        if (t->_pixelFormat != pso->_rvTilePf[i]) {
            snprintf(why, whyLen, "dispatchThreadsPerTile %s: colour attachment %u has pixel format %lu, the tile pipeline %lu",
                     fn, i, (unsigned long)t->_pixelFormat, (unsigned long)pso->_rvTilePf[i]);
            return NO;
        }
    }
    PectinV3DTexture *saved[MFRP_MAX_RTS] = { nil };
    for (unsigned i = 0; i < MFRP_MAX_RTS; ++i) {
        if (!(mask >> i & 1u)) continue;
        saved[i] = ce->_boundTexs[MFCS_TILE_RT_SLOT(i)];
        if (saved[i]) [saved[i] retain];
        [ce setTexture:rts[i] atIndex:MFCS_TILE_RT_SLOT(i)];
    }
    [ce setComputePipelineState:cs];
    [ce setImageblockWidth:tw height:th];
    PectinV3DCommandBuffer *cb = ce->_cb;
    const int hadErr = cb && cb->_rvErr[0];
    const MTLSize groups = { (w + tw - 1u) / tw, (h + th - 1u) / th, 1 };
    [ce dispatchThreadgroups:groups threadsPerThreadgroup:tpt];
    for (unsigned i = 0; i < MFRP_MAX_RTS; ++i) {
        if (!(mask >> i & 1u)) continue;
        [ce setTexture:saved[i] atIndex:MFCS_TILE_RT_SLOT(i)];
        if (saved[i]) [saved[i] release];
    }
    return !(cb && cb->_rvErr[0] && !hadErr);
}
#define RV_TILE_SETTERS \
- (PectinV3DComputeCommandEncoder *)rvTileCE { return rv_tile_ce(&_tileCE, _cb); } \
- (void)setTileBytes:(const void *)b length:(NSUInteger)n atIndex:(NSUInteger)i { [[self rvTileCE] setBytes:b length:n atIndex:i]; } \
- (void)setTileBuffer:(id)b offset:(NSUInteger)o atIndex:(NSUInteger)i { [[self rvTileCE] setBuffer:b offset:o atIndex:i]; } \
- (void)setTileBufferOffset:(NSUInteger)o atIndex:(NSUInteger)i { [[self rvTileCE] setBufferOffset:o atIndex:i]; } \
- (void)setTileBuffers:(const id *)b offsets:(const NSUInteger *)o withRange:(NSRange)r { \
    [[self rvTileCE] setBuffers:b offsets:o withRange:r]; \
} \
- (void)setTileTexture:(id)t atIndex:(NSUInteger)i { [[self rvTileCE] setTexture:t atIndex:i]; } \
- (void)setTileTextures:(const id *)t withRange:(NSRange)r { [[self rvTileCE] setTextures:t withRange:r]; } \
- (void)setTileSamplerState:(id)s atIndex:(NSUInteger)i { [[self rvTileCE] setSamplerState:s atIndex:i]; } \
- (void)setTileSamplerStates:(const id *)s withRange:(NSRange)r { [[self rvTileCE] setSamplerStates:s withRange:r]; } \
- (void)setTileSamplerState:(id)s lodMinClamp:(float)lo lodMaxClamp:(float)hi atIndex:(NSUInteger)i { \
    [[self rvTileCE] setSamplerState:s lodMinClamp:lo lodMaxClamp:hi atIndex:i]; \
} \
- (void)setTileSamplerStates:(const id *)s lodMinClamps:(const float *)lo lodMaxClamps:(const float *)hi withRange:(NSRange)r { \
    for (NSUInteger k = 0; k < r.length; ++k) \
        [[self rvTileCE] setSamplerState:(s ? s[k] : nil) lodMinClamp:(lo ? lo[k] : 0.0f) lodMaxClamp:(hi ? hi[k] : 3.4e38f) \
                                 atIndex:r.location + k]; \
} \
- (void)setThreadgroupMemoryLength:(NSUInteger)len offset:(NSUInteger)off atIndex:(NSUInteger)i { \
    (void)off; [[self rvTileCE] setThreadgroupMemoryLength:len atIndex:i]; \
} \
- (NSUInteger)tileWidth { return _tileW ? _tileW : 32u; } \
- (NSUInteger)tileHeight { return _tileH ? _tileH : 32u; }
static BOOL rv_ws_air_draw(PectinV3DRenderCommandEncoder *e, PectinV3DRenderPipelineState *pso, NSUInteger pt,
                           NSUInteger vstart, NSUInteger cnt, BOOL indexed, id ibObj, NSUInteger ibo,
                           NSUInteger it, NSInteger bv, BOOL dynamicShader, const uint8_t *config, NSUInteger configLength);
static int rv_ws_air_allows(PectinV3DRenderCommandEncoder *e, PectinV3DRenderPipelineState *pso, BOOL dynamicShader);
static void rv_ws_air_pass_end(PectinV3DRenderCommandEncoder *e);
@implementation PectinV3DRenderCommandEncoder
static inline const uint8_t *rv_enc_vbuf(PectinV3DRenderCommandEncoder *e, NSUInteger idx, NSUInteger *len) {
    *len = 0;
    if (idx < 8 && e->_vertexData[idx].length) { *len = e->_vertexData[idx].length; return pectin_inline_bytes(&e->_vertexData[idx]); }
    if (idx < 16 && e->_vbufs[idx] && e->_vbufs[idx]->_contents && e->_voffs[idx] < e->_vbufs[idx]->_length) {
        *len = e->_vbufs[idx]->_length - e->_voffs[idx];
        return (const uint8_t *)e->_vbufs[idx]->_contents + e->_voffs[idx];
    }
    return NULL;
}

/* Execute one WindowServer draw exactly on the CPU. Returns NO only when the pipeline is not
 * understood at all (then the legacy heuristic compositor handles it). */
- (BOOL)_rvDraw:(NSUInteger)pt start:(NSUInteger)vstart count:(NSUInteger)cnt indexed:(BOOL)indexed
       indexBuf:(id)ibObj indexOffset:(NSUInteger)ibo indexType:(NSUInteger)it baseVertex:(NSInteger)bv {
    PectinV3DRenderPipelineState *pso = _pso;
    if (gRvForceLegacy < 0) gRvForceLegacy = getenv("PECTIN_WS_LEGACY_COMPOSITE") ? 1 : 0;
    /* Generic pipelines share a descriptor. Resolve their image functions per draw,
     * before choosing a renderer. The specialized path already rejects unknown inputs. */
    const uint8_t *fc = NULL;
    NSUInteger fcl = 0;
    if (pso && pso->_rvFs == RV_FS_GENERIC) {
        if (_fragmentData[0].length) {
            fc = pectin_inline_bytes(&_fragmentData[0]);
            fcl = _fragmentData[0].length;
        } else if (_fbufs[0] && _fbufs[0]->_contents && _foffs[0] < _fbufs[0]->_length) {
            fc = (const uint8_t *)_fbufs[0]->_contents + _foffs[0];
            fcl = _fbufs[0]->_length - _foffs[0];
        }
    }
    const BOOL dynamicShader = fragment_requires_air(fc, fcl);
    const BOOL air = pso && pso->_rvAirState > 0 && gRvForceLegacy != 1 && pt <= 4u && rv_ws_air_allows(self, pso, dynamicShader);
    if (!air) rv_ws_air_pass_end(self);
    if (!pso || (pso->_rvVs == RV_VS_UNKNOWN && !air) || gRvForceLegacy == 1) {
        mfrp_desktop_barrier();
        ++gRvStatLegacy;
        if (pso && !pso->_rvLogged) pectin_rv_log_pso(pso);
        rv_tex_damage_all(_colorTex);
        rv_tex_new_contents(_colorTex);
        mfws_flush();
        return NO;
    }
    pectin_rv_log_pso(pso);
    if (!_colorTex || !_colorTex->_contents || !cnt) return YES;
    if (traceShapes && pt <= 2u) {
        NSUInteger length;
        rv_enc_vbuf(self, 1, &length);
        RV_LOG("shape begin t=%llu dst=%llu size=%lux%lu ff=%.32s pt=%lu start=%lu count=%lu inline=%lu available=%lu",
               (unsigned long long)mach_absolute_time(), (unsigned long long)rv_tex_root(_colorTex)->_resId,
               _colorTex->_width, _colorTex->_height, pso->_fragName ? [pso->_fragName UTF8String] : "-",
               pt, vstart, cnt, _vertexData[1].length, length);
    }
    if (air) {
        /* the pipeline's own shaders from its AIR: see rv_ws_air_draw */
        if (_wsHwPassActive && gDev.hwCtx.pass.active) {
            uint64_t fUs = 0;
            if (pectin_end_pass(&gDev.hwCtx, &fUs) && _cb) _cb->_gpuDurationSec += (double)fUs / 1e6;
            _wsHwPassActive = NO;
        }
        if (rv_ws_air_draw(self, pso, pt, vstart, cnt, indexed, ibObj, ibo, it, bv, dynamicShader, fc, fcl)) { ++gRvStatDraws; return YES; }
        /* declined (logged) or still compiling: the hand path draws it, after the pass's draws */
        rv_ws_air_pass_end(self);
        if (pso->_rvVs == RV_VS_UNKNOWN) {
            mfrp_desktop_barrier();
            ++gRvStatLegacy;
            rv_tex_damage_all(_colorTex);
            rv_tex_new_contents(_colorTex);
            mfws_flush();
            return NO;
        }
    }
    if (pso->_rvVs == RV_VS_SKIP || pso->_rvFs == RV_FS_SKIP || (pso->_rvWriteMask & 15u) == 0u || pt > 4u) {
        ++gRvStatSkips;
        rv_note_skip(pso, pso->_fragName ? [pso->_fragName UTF8String] : "-", _colorTex->_width, _colorTex->_height);
        return YES;
    }
    NSUInteger dbpp = pectin_bpp(_colorTex->_pixelFormat);
    if (dbpp != 1 && dbpp != 2 && dbpp != 4 && dbpp != 8) { ++gRvStatSkips; return YES; }
    if (cnt > 65536u) cnt = 65536u;
    uint64_t t0Ticks = mach_absolute_time();

    /* Keep ordering with any open hardware pass of the legacy path. */
    if (_wsHwPassActive && gDev.hwCtx.pass.active) {
        uint64_t fUs = 0;
        if (pectin_end_pass(&gDev.hwCtx, &fUs) && _cb) _cb->_gpuDurationSec += (double)fUs / 1e6;
        _wsHwPassActive = NO;
    }

    /* ---- index source ---- */
    const uint8_t *ip = NULL;
    NSUInteger ipLen = 0;
    if (indexed) {
        if (!pectin_is_cls(ibObj, "PectinV3DBuffer")) { ++gRvStatSkips; return YES; }
        PectinV3DBuffer *ib = (PectinV3DBuffer *)ibObj;
        if (!ib->_contents || ibo >= ib->_length) { ++gRvStatSkips; return YES; }
        ip = (const uint8_t *)ib->_contents + ibo;
        ipLen = ib->_length - ibo;
        NSUInteger isz = (it == 1u) ? 4u : 2u;
        if (cnt * isz > ipLen) cnt = ipLen / isz;
    }

    /* ---- vertex attribute sources ---- */
    int vs = pso->_rvVs;
    int aPos = -1, aTc0 = -1, aTc1 = -1, aCol = -1;
    if (vs == RV_VS_QC_SPC) { aPos = 0; aTc0 = 1; aTc1 = 2; aCol = 3; }
    else if (vs == RV_VS_SL_TEX) { aPos = 0; aTc0 = 1; }
    else if (vs == RV_VS_SL_COLOR) { aCol = 0; aPos = 1; }
    else if (vs == RV_VS_VD_GENERIC) {
        aPos = 0;
        for (int i = 1; i < 8; ++i) {
            NSUInteger f = pso->_rvAttrFmt[i];
            if (!f) continue;
            if (aTc0 < 0 && (f == 29u || f == 25u)) aTc0 = i;
            else if (aCol < 0 && (f == 31u || f == 27u || f == 9u || f == 42u)) aCol = i;
        }
    }
    NSUInteger genLen = 0;
    const uint8_t *genBuf = NULL;
    PectinGeometry geometry = {0};
    int genTm0 = 0, genTm1 = 0;
    if (vs == RV_VS_QC_GEN) {
        NSUInteger cfgLen = 0;
        const uint8_t *cfg = rv_enc_vbuf(self, 0, &cfgLen);
        if (rv_trace_on() && cfg && cfgLen >= 16)
            RV_LOG("  vcfg n=%lu %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x", (unsigned long)cnt,
                   cfg[0], cfg[1], cfg[2], cfg[3], cfg[4], cfg[5], cfg[6], cfg[7], cfg[8], cfg[9], cfg[10], cfg[11], cfg[12], cfg[13], cfg[14], cfg[15]);
        /* VertexShaderConfig: byte0/byte1 = texture unit 0/1 uses a texture matrix (vertex buffer 3),
         * like the VfxU10/VfxU11 specialised vertex shaders. */
        if (cfg && cfgLen >= 2 && (cfg[0] > 1u || cfg[1] > 1u)) { ++gRvStatSkips; return YES; }
        genTm0 = (cfg && cfgLen >= 1) ? cfg[0] : 0;
        genTm1 = (cfg && cfgLen >= 2) ? cfg[1] : 0;
        genBuf = rv_enc_vbuf(self, 1, &genLen);
        geometry = pectin_geometry(cfg, cfgLen, pso->_packedVertexColor);
        if (traceShapes && pt <= 2u)
            RV_LOG("shape layout kind=%u stride=%u packed=%d", geometry.kind, geometry.stride, geometry.packed);
        if (!genBuf || !geometry.stride || genLen < geometry.stride) { ++gRvStatSkips; return YES; }
    } else {
        if (aPos < 0 || !pso->_rvAttrFmt[aPos]) { ++gRvStatSkips; return YES; }
    }

    /* ---- transforms: MVP, viewport, texture matrix ---- */
    float M[16];
    int mvpSlot = (vs == RV_VS_QC_SPC || vs == RV_VS_QC_GEN) ? 2 : 1;
    if (vs == RV_VS_VD_GENERIC) {
        int used1 = 0;
        for (int i = 0; i < 8; ++i) if (pso->_rvAttrFmt[i] && pso->_rvAttrBuf[i] == 1u) used1 = 1;
        mvpSlot = used1 ? 2 : 1;
    }
    {
        NSUInteger ml = 0;
        const uint8_t *mp = rv_enc_vbuf(self, (NSUInteger)mvpSlot, &ml);
        int ok = 0;
        if (mp && ml >= 64) {
            memcpy(M, mp, 64);
            ok = 1;
            int nz = 0;
            for (int i = 0; i < 16; ++i) { if (!rv_isfinite(M[i])) ok = 0; if (M[i] != 0.0f) ++nz; }
            if (nz < 2) ok = 0;
        }
        if (!ok) {
            static int sNoMvpLogs = 0;
            if (sNoMvpLogs < 16) {
                ++sNoMvpLogs;
                RV_LOG("skip: no usable MVP at vertex buffer %d (vf=%.40s ff=%.40s)", mvpSlot,
                       pso->_vertName ? [pso->_vertName UTF8String] : "-", pso->_fragName ? [pso->_fragName UTF8String] : "-");
            }
            ++gRvStatSkips;
            return YES;
        }
    }
    float tm[8] = { 1.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f };
    if (vs == RV_VS_QC_GEN && (genTm0 || genTm1)) {
        NSUInteger tl = 0;
        const uint8_t *tp = rv_enc_vbuf(self, 3, &tl);
        float t8[8];
        int need = (genTm0 && genTm1) ? 32 : 16;
        if (tp && tl >= (NSUInteger)need) {
            memcpy(t8, tp, (size_t)need);
            int ok = 1;
            for (int i = 0; i < need / 4; ++i) if (!rv_isfinite(t8[i])) ok = 0;
            if (ok) {
                if (genTm0) { for (int i = 0; i < 4; ++i) tm[i] = t8[i]; }
                if (genTm1) { for (int i = 0; i < 4; ++i) tm[4 + i] = t8[genTm0 ? 4 + i : i]; }
            }
        }
    } else if (pso->_rvTexMatrix) {
        NSUInteger tl = 0;
        const uint8_t *tp = rv_enc_vbuf(self, 3, &tl);
        if (tp && tl >= 16) {
            float t8[8];
            memcpy(t8, tp, tl >= 32 ? 32 : 16);
            int ok = 1;
            for (int i = 0; i < (tl >= 32 ? 8 : 4); ++i) if (!rv_isfinite(t8[i])) ok = 0;
            if (ok) { for (int i = 0; i < (tl >= 32 ? 8 : 4); ++i) tm[i] = t8[i]; }
        }
    }
    double vpX = 0.0, vpY = 0.0, vpW = (double)_colorTex->_width, vpH = (double)_colorTex->_height;
    if (_hasVp && _vp.width > 0.5 && _vp.height > 0.5) { vpX = _vp.originX; vpY = _vp.originY; vpW = _vp.width; vpH = _vp.height; }

    /* ---- fetch + transform vertices (in draw order) ---- */
    RvVert stackVerts[96];
    RvVert *verts = stackVerts;
    if (cnt > 96u) {
        verts = (RvVert *)malloc(cnt * sizeof(RvVert));
        if (!verts) { ++gRvStatSkips; return YES; }
    }
    uint8_t stackOk[96];
    uint8_t *vok = stackOk;
    if (cnt > 96u) {
        vok = (uint8_t *)malloc(cnt);
        if (!vok) { free(verts); ++gRvStatSkips; return YES; }
    }
    float tcMax = 0.0f;
    for (NSUInteger k = 0; k < cnt; ++k) {
        int64_t vid;
        if (indexed) vid = (int64_t)((it == 1u) ? ((const uint32_t *)ip)[k] : (uint32_t)((const uint16_t *)ip)[k]) + bv;
        else vid = (int64_t)(vstart + k);
        vok[k] = 0;
        if (vid < 0) continue;
        float pos[4], tc0[4], tc1[4], col[4];
        tc0[0] = tc0[1] = tc1[0] = tc1[1] = 0.0f;
        col[0] = col[1] = col[2] = col[3] = 1.0f;
        if (vs == RV_VS_QC_GEN) {
            if (!pectin_vertex(geometry, genBuf, genLen, (size_t)vid, pos, tc0, tc1, col)) continue;
        } else {
            int okPos = 0;
            int attrs[4] = { aPos, aTc0, aTc1, aCol };
            float *outs[4] = { pos, tc0, tc1, col };
            for (int q = 0; q < 4; ++q) {
                int ai = attrs[q];
                if (ai < 0 || !pso->_rvAttrFmt[ai]) continue;
                NSUInteger b = pso->_rvAttrBuf[ai];
                NSUInteger bl = 0;
                const uint8_t *bp = rv_enc_vbuf(self, b, &bl);
                if (!bp) continue;
                uint32_t stride = (b < 8) ? pso->_rvStride[b] : 0u;
                uint8_t step = (b < 8) ? pso->_rvStep[b] : 1u;
                int64_t elem = (step == 1u) ? vid : 0;
                const uint8_t *ap = bp + (size_t)elem * stride + pso->_rvAttrOff[ai];
                if (ap < bp) continue;
                int got = rv_fetch_attr(ap, bp + bl, pso->_rvAttrFmt[ai], outs[q]);
                if (q == 0) okPos = got;
            }
            if (!okPos) continue;
        }
        float cx = M[0] * pos[0] + M[4] * pos[1] + M[8] * pos[2] + M[12] * pos[3];
        float cy = M[1] * pos[0] + M[5] * pos[1] + M[9] * pos[2] + M[13] * pos[3];
        float cw = M[3] * pos[0] + M[7] * pos[1] + M[11] * pos[2] + M[15] * pos[3];
        if (!(cw > 1e-6f) || !rv_isfinite(cx) || !rv_isfinite(cy)) continue;
        RvVert *v = &verts[k];
        v->x = (float)(vpX + ((double)(cx / cw) + 1.0) * 0.5 * vpW);
        v->y = (float)(vpY + (1.0 - (double)(cy / cw)) * 0.5 * vpH);
        v->u0 = tc0[0] * tm[0] + tm[2];
        v->v0 = tc0[1] * tm[1] + tm[3];
        v->u1 = tc1[0] * tm[4] + tm[6];
        v->v1 = tc1[1] * tm[5] + tm[7];
        v->r = col[0]; v->g = col[1]; v->b = col[2]; v->a = col[3];
        if (pso->_rvGlassTint == 1) { v->r = v->g = v->b = v->a = 0.22f; }
        if (!rv_isfinite(v->u0) || !rv_isfinite(v->v0)) { v->u0 = 0.0f; v->v0 = 0.0f; }
        if (!rv_isfinite(v->u1) || !rv_isfinite(v->v1)) { v->u1 = 0.0f; v->v1 = 0.0f; }
        float au = v->u0 < 0 ? -v->u0 : v->u0, av = v->v0 < 0 ? -v->v0 : v->v0;
        if (au > tcMax) tcMax = au;
        if (av > tcMax) tcMax = av;
        vok[k] = 1;
    }

    /* ---- point / line primitives -> exact triangle coverage ----
     * QuartzCore's CPU shape filler (CA::OGL::Shape::Lines::flush, used by render_shape for CAShapeLayer
     * fills such as the checkbox checkmark) emits interior spans as lines and edge samples as points.
     * Metal rasterises a 1-pixel line with
     * the diamond-exit rule (start pixel in, end pixel out) and a point as a size x size square around the
     * vertex; both are reproduced as quads under the triangle top-left rule. */
    NSUInteger ptIn = pt;
    if (pt <= 2u) {
        NSUInteger nPrim = (pt == 0u) ? cnt : (pt == 1u) ? cnt / 2u : (cnt >= 2u ? cnt - 1u : 0u);
        RvVert *tv = nPrim ? (RvVert *)malloc(nPrim * 6u * sizeof(RvVert)) : NULL;
        uint8_t *tok = nPrim ? (uint8_t *)malloc(nPrim * 6u) : NULL;
        NSUInteger o = 0;
        if (tv && tok) {
            for (NSUInteger p = 0; p < nPrim; ++p) {
                RvVert q[4];
                if (pt == 0u) {
                    if (!vok[p]) continue;
                    for (int i = 0; i < 4; ++i) q[i] = verts[p];
                    float cx = verts[p].x, cy = verts[p].y;
                    float radius = 0.5f;
                    if (geometry.kind == PECTIN_POINT_VERTEX) {
                        const size_t index = indexed ? (size_t)(bv + (int64_t)(it == 1u ?
                            ((const uint32_t *)ip)[p] : ((const uint16_t *)ip)[p])) : vstart + p;
                        radius *= pectin_point_size(geometry, genBuf, genLen, index);
                        if (!rv_isfinite(radius) || radius <= 0) continue;
                    }
                    q[0].x = cx - radius; q[0].y = cy - radius; q[1].x = cx + radius; q[1].y = cy - radius;
                    q[2].x = cx + radius; q[2].y = cy + radius; q[3].x = cx - radius; q[3].y = cy + radius;
                } else {
                    NSUInteger ia = (pt == 1u) ? 2u * p : p, ib = ia + 1u;
                    if (!vok[ia] || !vok[ib]) continue;
                    const RvVert *a = &verts[ia], *b = &verts[ib];
                    float dx = b->x - a->x, dy = b->y - a->y;
                    float adx = dx < 0.0f ? -dx : dx, ady = dy < 0.0f ? -dy : dy;
                    if (adx == 0.0f && ady == 0.0f) continue;
                    q[0] = *a; q[1] = *b; q[2] = *b; q[3] = *a;
                    /* diamond exit: the start pixel is in, the end pixel is out. Shifting the quad by 1/1024
                     * against the line direction keeps both ends off pixel centres (no tie-breaking rule needed,
                     * so the CPU raster and the V3D rasteriser agree). */
                    if (adx >= ady) {
                        float e = dx < 0.0f ? 1.0f / 1024.0f : -1.0f / 1024.0f;
                        q[0].x += e; q[1].x += e; q[2].x += e; q[3].x += e;
                        q[0].y -= 0.5f; q[1].y -= 0.5f; q[2].y += 0.5f; q[3].y += 0.5f;
                    } else {
                        float e = dy < 0.0f ? 1.0f / 1024.0f : -1.0f / 1024.0f;
                        q[0].y += e; q[1].y += e; q[2].y += e; q[3].y += e;
                        q[0].x -= 0.5f; q[1].x -= 0.5f; q[2].x += 0.5f; q[3].x += 0.5f;
                    }
                }
                tv[o + 0] = q[0]; tv[o + 1] = q[1]; tv[o + 2] = q[2];
                tv[o + 3] = q[0]; tv[o + 4] = q[2]; tv[o + 5] = q[3];
                o += 6u;
            }
        }
        if (verts != stackVerts) free(verts);
        if (vok != stackOk) free(vok);
        if (traceShapes)
            RV_LOG("shape expansion dst=%llu primitives=%lu emitted=%lu", (unsigned long long)rv_tex_root(_colorTex)->_resId,
                   nPrim, o / 6u);
        if (!o) { free(tv); free(tok); ++gRvStatDraws; gRvStatTicks += mach_absolute_time() - t0Ticks; return YES; }
        for (NSUInteger k = 0; k < o; ++k) tok[k] = 1;
        verts = tv; vok = tok; cnt = o; pt = 3u;
    }

    int sRvDbgAll = rv_trace_on();
    if (sRvDbgAll) {
        PectinV3DTexture *lt = _textures.fragment[(vs == RV_VS_QC_SPC || vs == RV_VS_QC_GEN) ? 3 : 0];
        RV_LOG("D ff=%.24s pt=%lu b=%d(%u,%u|%u,%u)wm%u fc[tf%u bf%u df%u if%u/%u ci%u/%u pm%u] n=%lu dst=%lux%lu tex=%lux%lu M=(%g,%g,%g,%g) v0=(%.1f,%.1f|%.3f,%.3f|a%.2f ok%d) v2=(%.1f,%.1f|%.3f,%.3f)",
               pso->_fragName ? [pso->_fragName UTF8String] : "-", (unsigned long)ptIn,
               pso->_rvBlend, pso->_rvSrcRGB, pso->_rvDstRGB, pso->_rvSrcA, pso->_rvDstA, pso->_rvWriteMask,
               pso->_fc[28], pso->_fc[29], pso->_fc[31], pso->_fc[47], pso->_fc[48], pso->_fc[57], pso->_fc[58], pso->_fc[41],
               (unsigned long)cnt,
               (unsigned long)_colorTex->_width, (unsigned long)_colorTex->_height,
               lt ? (unsigned long)lt->_width : 0ul, lt ? (unsigned long)lt->_height : 0ul, M[0], M[5], M[12], M[13],
               verts[0].x, verts[0].y, verts[0].u0, verts[0].v0, verts[0].a, vok[0],
               cnt > 2 ? verts[2].x : 0.0f, cnt > 2 ? verts[2].y : 0.0f, cnt > 2 ? verts[2].u0 : 0.0f, cnt > 2 ? verts[2].v0 : 0.0f);
    }
    if (pso->_rvLogged == 1) {
        /* First draw that reached this path. AIR may have handled earlier draws. */
        pso->_rvLogged = 2;
        if (pso->_rvGlassTint)
            RV_LOG("  glass geometry mode=%d target=%lux%lu", pso->_rvGlassTint,
                   (unsigned long)_colorTex->_width, (unsigned long)_colorTex->_height);
        PectinV3DTexture *lt = _textures.fragment[(vs == RV_VS_QC_SPC || vs == RV_VS_QC_GEN) ? 3 : 0];
        if (vs == RV_VS_QC_GEN) {
            NSUInteger cl = 0; const uint8_t *cf = rv_enc_vbuf(self, 0, &cl);
            RV_LOG("  gen cfg=%02x %02x vbuf1 off=%lu M=[%g %g %g %g | w %g %g %g %g]",
                   cf && cl > 0 ? cf[0] : 0, cf && cl > 1 ? cf[1] : 0, (unsigned long)_voffs[1],
                   M[0], M[5], M[12], M[13], M[3], M[7], M[11], M[15]);
        }
        RV_LOG("  draw pt=%lu n=%lu idx=%d tex=%lux%lu pf=%lu nz=%lu samp=%d/%d tm=[%g %g %g %g|%g %g %g %g]",
               (unsigned long)pt, (unsigned long)cnt, (int)indexed, lt ? (unsigned long)lt->_width : 0ul,
               lt ? (unsigned long)lt->_height : 0ul, lt ? (unsigned long)lt->_pixelFormat : 0ul,
               lt ? (unsigned long)pectin_sample_nz(lt) : 0ul,
               _fragSamp[0] ? _fragSamp[0]->_rvNormalized : -1, _fragSamp[0] ? _fragSamp[0]->_rvLinear : -1,
               tm[0], tm[1], tm[2], tm[3], tm[4], tm[5], tm[6], tm[7]);
        for (NSUInteger k = 0; k < cnt && k < 6; ++k) {
            const RvVert *v = &verts[k];
            RV_LOG("   v%lu ok=%d xy=(%.1f,%.1f) t0=(%.4f,%.4f) t1=(%.4f,%.4f) c=(%.3f,%.3f,%.3f,%.3f)", (unsigned long)k, vok[k],
                   v->x, v->y, v->u0, v->v0, v->u1, v->v1, v->r, v->g, v->b, v->a);
        }
    }

    /* ---- raster state ---- */
    RvRaster R;
    memset(&R, 0, sizeof(R));
    R.dst = (uint8_t *)_colorTex->_contents;
    R.dstPitch = _colorTex->_pitch;
    R.dstLen = _colorTex->_bytesLen;
    R.dstW = (int)_colorTex->_width;
    R.dstH = (int)_colorTex->_height;
    R.dstPf = _colorTex->_pixelFormat;
    R.unbounded = pso->_rvUnbounded && R.dstPf == 115u;
    R.dstAlpha = (uint8_t *)_colorTex->_alphaContents;
    R.dstAlphaPitch = _colorTex->_alphaPitch;
    R.dstAlphaLen = _colorTex->_alphaLen;
    {
        NSUInteger rows = R.dstPitch ? (R.dstLen / R.dstPitch) : 0;
        if ((NSUInteger)R.dstH > rows) R.dstH = (int)rows;
        NSUInteger cols = R.dstPitch / dbpp;
        if ((NSUInteger)R.dstW > cols) R.dstW = (int)cols;
    }
    double cx0 = vpX, cy0 = vpY, cx1 = vpX + vpW, cy1 = vpY + vpH;
    if (cx0 < 0.0) cx0 = 0.0;
    if (cy0 < 0.0) cy0 = 0.0;
    R.clipX0 = (int)cx0; R.clipY0 = (int)cy0;
    R.clipX1 = (cx1 > (double)R.dstW) ? R.dstW : (int)(cx1 + 0.5);
    R.clipY1 = (cy1 > (double)R.dstH) ? R.dstH : (int)(cy1 + 0.5);
    if (_hasScissor) {
        int sx0 = (int)_scissor.x, sy0 = (int)_scissor.y;
        int sx1 = (int)(_scissor.x + _scissor.width), sy1 = (int)(_scissor.y + _scissor.height);
        if (sx0 > R.clipX0) R.clipX0 = sx0;
        if (sy0 > R.clipY0) R.clipY0 = sy0;
        if (sx1 < R.clipX1) R.clipX1 = sx1;
        if (sy1 < R.clipY1) R.clipY1 = sy1;
    }
    if (sRvDbgAll && _hasScissor)
        RV_LOG("  clip=[%d,%d..%d,%d)", R.clipX0, R.clipY0, R.clipX1, R.clipY1);
    R.blendOn = pso->_rvBlend;
    R.sRGB = pso->_rvSrcRGB; R.dRGB = pso->_rvDstRGB; R.opRGB = pso->_rvOpRGB;
    R.sA = pso->_rvSrcA; R.dA = pso->_rvDstA; R.opA = pso->_rvOpA;
    if (pso->_rvGlassTint) {
        R.blendOn = 1; R.sRGB = 1; R.dRGB = 5; R.opRGB = 0; R.sA = 1; R.dA = 5; R.opA = 0;
    }
    R.wmask = pso->_rvWriteMask;
    R.plusD = (uint8_t)(pso->_rvPlusD ? 1 : 0);
    int matrixAvailable = 0;
    {
        /* Only unpack Uniform fields needed by this pipeline (saves ~44 half->float unpacks per draw on plain Timg/Tcim). */
        int isGen = (pso->_rvFs == RV_FS_GENERIC);
        int needStArg = isGen ||
            (pso->_rvFs == RV_FS_QC && (RV_IN_HAS_ARG(pso->_rvQcIn0) || RV_IN_HAS_ARG(pso->_rvQcIn1)));
        int needVcm = isGen || (pso->_rvQcOp == RV_OP_VCM || pso->_rvQcOp == RV_OP_BVC);
        int needBvcm = isGen || (pso->_rvBlendFn == RV_BF_VCM);
        int needTf = isGen || (pso->_rvTexFn != RV_TF_NONE);
        int needSdfK = isGen || (pso->_rvBlendFn == RV_BF_SDFU);
        int needGlassSdf = (pso->_rvGlassTint == 2);
        const uint8_t *fu = NULL; NSUInteger fl = 0;
        if (needStArg || needVcm || needBvcm || needTf || needSdfK || needGlassSdf) {
            if (_fragmentData[1].length) { fu = pectin_inline_bytes(&_fragmentData[1]); fl = _fragmentData[1].length; }
            else if (_fbufs[1] && _fbufs[1]->_contents && _foffs[1] < _fbufs[1]->_length) {
                fu = (const uint8_t *)_fbufs[1]->_contents + _foffs[1]; fl = _fbufs[1]->_length - _foffs[1];
            }
        }
        /* image_arg float4[6]: stage s owns image_arg[3*s .. 3*s+2] (UberShader IR: stage 1 reads [3]) */
        if (needStArg && fu) {
            for (int st = 0; st < 2; ++st) {
                float pa[12];
                for (int c = 0; c < 12; ++c) pa[c] = 0.0f;
                if (fl > (NSUInteger)(st * 48)) {
                    NSUInteger avail = fl - (NSUInteger)(st * 48);
                    memcpy(pa, fu + st * 48, avail >= 48 ? 48 : (avail & ~(NSUInteger)3));
                }
                for (int c = 0; c < 12; ++c) R.stArg[st][c] = rv_isfinite(pa[c]) ? pa[c] : 0.0f;
            }
        }
        R.glassOk = 0;
        if (needGlassSdf && fu && fl >= 48) {
            /* glass_background_sdf uniforms: [0],[1] = half extents, [10] = corner radius */
            const float *g = (const float *)fu;
            float hx = g[0], hy = g[1], rr = g[10];
            if (rv_isfinite(hx) && rv_isfinite(hy) && rv_isfinite(rr) && hx > 0.5f && hy > 0.5f && hx < 16384.0f && hy < 16384.0f) {
                float mn = hx < hy ? hx : hy;
                if (!(rr >= 0.0f)) rr = 0.0f;
                if (rr > mn) rr = mn;
                R.glassHx = hx; R.glassHy = hy; R.glassR = rr; R.glassOk = 1;
            }
            if (sRvDbgAll) RV_LOG("  glass u=[%g %g %g %g | %g %g %g %g | %g %g %g %g] ok=%d", g[0], g[1], g[2], g[3], g[4], g[5], g[6], g[7], g[8], g[9], g[10], g[11], R.glassOk);
        }
        /* Uniform layout: the "_lph" pipelines (all of WindowServer's) use the 272-byte half Uniform:
         * image_arg float4[6] @0, blend_arg half4[6] @96, ..., union @208 (half4 colour matrix x5 @208,
         * params @248/@250). The all-float (lpf) Uniform is >= 384 bytes: blend_arg @96, union @272. */
        int uFloat = (_fragmentData[1].length && fl >= 384);
        R.texFn = pso->_rvTexFn; R.blendFn = pso->_rvBlendFn;
        float t[22], bt[22];
        int tOk = 0, bOk = 0;
        if (needVcm) {
            for (int k = 0; k < 20; ++k) R.vcm[k] = (k < 16 && (k % 5) == 0) ? 1.0f : 0.0f;
            if (fu && !uFloat && fl >= 252) {
                for (int k = 0; k < 20; ++k) { uint16_t h; memcpy(&h, fu + 208 + 2 * k, 2); t[k] = rv_half_to_float(h); }
                uint16_t h0, h1; memcpy(&h0, fu + 248, 2); memcpy(&h1, fu + 250, 2);
                t[20] = rv_half_to_float(h0); t[21] = rv_half_to_float(h1);
                tOk = 1;
            } else if (fu && uFloat) {
                memcpy(t, fu + 272, sizeof(t));
                tOk = 1;
            }
            for (int k = 0; k < 22 && tOk; ++k) if (!rv_isfinite(t[k]) || t[k] > 8.0f || t[k] < -8.0f) tOk = 0;
            R.vcmValid = tOk;
            if (tOk) { for (int k = 0; k < 20; ++k) R.vcm[k] = t[k]; R.vcmP0 = t[20]; R.vcmP1 = t[21]; }
        }
        if (needBvcm) {
            if (fu && !uFloat && fl >= 140) {
                for (int k = 0; k < 20; ++k) { uint16_t h; memcpy(&h, fu + 96 + 2 * k, 2); bt[k] = rv_half_to_float(h); }
                uint16_t h0, h1; memcpy(&h0, fu + 136, 2); memcpy(&h1, fu + 138, 2);
                bt[20] = rv_half_to_float(h0); bt[21] = rv_half_to_float(h1);
                bOk = 1;
            } else if (fu && uFloat) {
                memcpy(bt, fu + 96, 80); memcpy(bt + 20, fu + 176, 8);
                bOk = 1;
            }
            for (int k = 0; k < 22 && bOk; ++k) if (!rv_isfinite(bt[k]) || bt[k] > 8.0f || bt[k] < -8.0f) bOk = 0;
            R.bvcmValid = bOk;
            if (bOk) { for (int k = 0; k < 20; ++k) R.bvcm[k] = bt[k]; R.bvcmP0 = bt[20]; R.bvcmP1 = bt[21]; }
        }
        if (needTf) {
            int aOk = 0;
            float ta[12];
            if (fu && !uFloat && fl >= 232) {
                aOk = 1;
                for (int k = 0; k < 12; ++k) { uint16_t h; memcpy(&h, fu + 208 + 2 * k, 2); ta[k] = rv_half_to_float(h); }
            } else if (fu && uFloat && fl >= 320) {
                aOk = 1; memcpy(ta, fu + 272, sizeof(ta));
            }
            for (int k = 0; k < 12 && aOk; ++k) if (!rv_isfinite(ta[k]) || ta[k] > 64.0f || ta[k] < -64.0f) aOk = 0;
            if (aOk) for (int k = 0; k < 12; ++k) R.tfArg[k] = ta[k];
            else if (pso->_rvTexFn == RV_TF_CM3 || pso->_rvTexFn == RV_TF_CM3NB) {
                for (int k = 0; k < 12; ++k) R.tfArg[k] = 0.0f;
                R.tfArg[0] = R.tfArg[4] = R.tfArg[8] = 1.0f;
            } else { R.tfArg[0] = 0; R.tfArg[1] = 0; R.tfArg[2] = 1; R.tfArg[3] = 0; }
            R.tfArgOk = aOk;
            if (fu && !uFloat && fl >= 248) {
                matrixAvailable = 1;
                int count = fl >= 264 ? 28 : 20;
                for (int k = 0; k < count; ++k) {
                    uint16_t h;
                    memcpy(&h, fu + 208 + 2 * k, 2);
                    float value = rv_half_to_float(h);
                    if (k < 20 && !rv_isfinite(value)) matrixAvailable = 0;
                    R.hk[k] = rv_isfinite(value) ? value : 0;
                }
            }
        }
        if (needSdfK && fu && fl >= 98) {
            uint16_t h; memcpy(&h, fu + 96, 2);
            float f = uFloat ? 0.0f : rv_half_to_float(h);
            if (uFloat) memcpy(&f, fu + 96, 4);
            R.sdfK = (rv_isfinite(f) && f > 0.0f && f < 1e4f) ? f : 0.0f;
        }
        if (sRvDbgAll && (pso->_rvQcOp == RV_OP_VCM || R.texFn || R.blendFn))
            RV_LOG("  ufn tf=%d bf=%d op=%d ul=%lu%s tOk=%d bOk=%d",
                   R.texFn, R.blendFn, pso->_rvQcOp, (unsigned long)fl, _fragmentData[1].length ? "x" : "b", tOk, bOk);
    }
    int qcFs = (vs == RV_VS_QC_SPC || vs == RV_VS_QC_GEN);
    int t0Slot = qcFs ? 3 : 0, t1Slot = qcFs ? 4 : 1;
    int s0Slot = 0, s1Slot = 1;
    PectinV3DTexture *tex0 = _textures.fragment[t0Slot], *tex1 = _textures.fragment[t1Slot];
    if (tex0 == _colorTex) tex0 = NULL;
    if (tex1 == _colorTex) tex1 = NULL;
    if ((tex0 && (tex0->_rvSwizzle || tex0->_rvKind != RV_TEX_2D)) || (tex1 && (tex1->_rvSwizzle || tex1->_rvKind != RV_TEX_2D))) {
        /* the hand-written approximations read the stored channels of 2D textures: a texture with a
         * channel swizzle or of another type is drawn only from the pipeline's AIR (rv_ws_air_draw,
         * which declined it) */
        static int sSwzLogs = 0;
        if (sSwzLogs < 8) {
            ++sSwzLogs;
            char m[200];
            const PectinV3DTexture *bt = (tex0 && (tex0->_rvSwizzle || tex0->_rvKind != RV_TEX_2D)) ? tex0 : tex1;
            snprintf(m, sizeof(m), "WindowServer draw with a %s texture (swizzle %08x, type %lu) declined by the AIR path: "
                     "not drawn (the hand path reads 2D stored channels)", bt->_rvSwizzle ? "swizzled" : "not 2D",
                     bt->_rvSwizzle, (unsigned long)rv_kind_mtl(bt->_rvKind));
            pectin_public_log(m);
        }
        if (verts != stackVerts) free(verts);
        if (vok != stackOk) free(vok);
        ++gRvStatSkips;
        rv_note_skip(pso, "(swizzled-or-not-2D-texture)", _colorTex->_width, _colorTex->_height);
        return YES;
    }
    R.fs = pso->_rvFs;
    int ignoreColor = pso->_rvIgnoreColor;
    uint8_t cops[2][6];    /* videocolor: the opcodes, from the function constants or the generic shader's config */
    for (int k = 0; k < 2; ++k) {
        const uint32_t lo = pso->_fc[59 + k], hi = pso->_fc[61 + k];
        for (int i = 0; i < 4; ++i) cops[k][i] = (uint8_t)(lo >> (8 * i));
        cops[k][4] = (uint8_t)hi; cops[k][5] = (uint8_t)(hi >> 8);
    }
    R.cclamp = (pso->_fc[37] & 1u) != 0;
    if (R.fs == RV_FS_GENERIC) {
        int gfs = -1;
        if (fc && fcl >= 40) {
            int tfn = fc[33], bfn = fc[34], nimg = fc[36];
            int blend = fragment_blend_code(bfn);
            int okBlend = bfn <= 11 || bfn == 0x3f || blend != RV_BF_NONE;
            for (int k = 0; k < 2; ++k) memcpy(cops[k], fc + 16 * k + 4, 6);
            if (fcl > 41) R.cclamp = fc[41] & 1u;
            if (fcl > 43 && R.dstPf == 115u) R.unbounded = fc[43] & 1u;
            R.plusD = blend == RV_BF_PLUSD;
            R.blendFn = R.plusD ? RV_BF_NONE : blend;
            int in0 = -1, in1 = -1;
            for (int k = 0; k < 2; ++k) {
                const int input = rv_input_for_function(fc[k * 16]), m = input == RV_IN_NONE ? -1 : input;
                if (k == 0) in0 = m; else in1 = m;
            }
            if (sRvDbgAll) RV_LOG("  gcfg tfn=%d bfn=%d n=%d i0=%d i1=%d pbl=%d", tfn, bfn, nimg, fc[0], fc[16], pso->_rvBlend);
            if (bfn >= 1 && bfn <= 11 && !pso->_rvBlend) {
                /* uber shader Porter-Duff blend via framebuffer fetch -> fixed-function factors */
                static const uint8_t kPdS[12] = { 0, 1, 0, 1, 8, 9, 8, 9, 0, 0, 9, 9 };
                static const uint8_t kPdD[12] = { 0, 0, 1, 5, 0, 0, 5, 1, 4, 5, 4, 5 };
                if (bfn == 1) { R.blendOn = 0; }
                else {
                    R.blendOn = 1; R.sRGB = kPdS[bfn]; R.dRGB = kPdD[bfn]; R.opRGB = 0;
                    R.sA = kPdS[bfn]; R.dA = kPdD[bfn]; R.opA = 0;
                }
            }
            if (!okBlend) gfs = RV_FS_SKIP;
            else if (tfn == 0 || nimg == 0) gfs = (tfn == 13) ? RV_FS_QC : RV_FS_COLOR;
            else if ((tfn == 1 || tfn == 3) && nimg == 1 && in0 >= 0) {
                gfs = RV_FS_QC; R.qcOp = RV_OP_IMG; R.qcIn0 = in0;
                if (tfn == 1) ignoreColor = 1;
            }
            else if (tfn == 22 && nimg == 1 && in0 >= 0) {
                gfs = RV_FS_QC; R.qcOp = RV_OP_IMG; R.qcIn0 = in0;
                R.texFn = RV_TF_CM4; ignoreColor = 1;
            }
            else if ((tfn == 18 || tfn == 19) && nimg == 1 && in0 >= 0) {
                gfs = RV_FS_QC; R.qcOp = RV_OP_IMG; R.qcIn0 = in0;
                R.texFn = (tfn == 18) ? RV_TF_CM3NB : RV_TF_CM3;
                ignoreColor = 1;
            }
            else if ((tfn == 11 || tfn == 12) && nimg == 1 && in0 >= 0) {
                gfs = RV_FS_QC; R.qcOp = RV_OP_IMG; R.qcIn0 = in0;
                R.texFn = (tfn == 11) ? RV_TF_SPL : RV_TF_S1A;
            }
            else if ((tfn == 7 || tfn == 10) && nimg == 2 && in0 >= 0 && in1 >= 0) {
                gfs = RV_FS_QC; R.qcOp = (tfn == 7) ? RV_OP_LRP : RV_OP_ADD; R.qcIn0 = in0; R.qcIn1 = in1;
            }
            else if ((tfn == 57 || tfn == 20 || tfn == 104 || tfn == 56) && (nimg == 1 || (nimg == 2 && tfn == 56 && in1 >= 0)) && in0 >= 0) {
                gfs = RV_FS_QC; R.qcOp = RV_OP_IMG; R.qcIn0 = in0; R.qcIn1 = (nimg == 2) ? in1 : RV_IN_NONE;
                R.texFn = (tfn == 57) ? RV_TF_LUMC : (tfn == 20) ? RV_TF_CM3 : (tfn == 56) ? RV_TF_MIX : RV_TF_SDRN;
            }
            else if (tfn == 91 && nimg == 1 && in0 >= 0) { gfs = RV_FS_QC; R.qcOp = RV_OP_IMG; R.qcIn0 = in0; R.texFn = RV_TF_RIM; }
            else if (tfn == 103 && nimg == 1 && in0 >= 0) { gfs = RV_FS_QC; R.qcOp = RV_OP_IMG; R.qcIn0 = in0; R.texFn = RV_TF_GAIN; }
            else if (tfn == 68 && nimg == 1 && in0 >= 0) { gfs = RV_FS_QC; R.qcOp = RV_OP_IMG; R.qcIn0 = in0; R.texFn = RV_TF_DKF; }
            else if (tfn == 60 && nimg == 1 && in0 >= 0) { gfs = RV_FS_QC; R.qcOp = RV_OP_IMG; R.qcIn0 = in0; R.texFn = RV_TF_DFF; }
            else if (tfn == 53 && nimg == 1 && in0 >= 0) { gfs = RV_FS_QC; R.qcOp = RV_OP_VCM; R.qcIn0 = in0; }
            else if ((tfn == 14 || tfn == 15 || tfn == 52) && nimg == 2 && in0 >= 0 && in1 >= 0) {
                gfs = RV_FS_QC; R.qcIn0 = in0; R.qcIn1 = in1;
                R.qcOp = (tfn == 14) ? RV_OP_PNC : (tfn == 15) ? RV_OP_BDS : RV_OP_BVC;
            }
            else if ((tfn == 5 || tfn == 6) && nimg == 2 && in0 >= 0 && in1 >= 0) {
                gfs = RV_FS_QC; R.qcOp = (tfn == 5) ? RV_OP_MUA : RV_OP_M1A; R.qcIn0 = in0; R.qcIn1 = in1;
            } else gfs = RV_FS_SKIP;
            if (gfs == RV_FS_QC && tfn == 13 && nimg == 0) { R.qcOp = RV_OP_IMG; R.qcIn0 = RV_IN_WHT; R.texFn = RV_TF_CMA; }
            if (gfs == RV_FS_SKIP) {
                static int sCfgLogs = 0;
                if (sCfgLogs < 48) {
                    ++sCfgLogs;
                    RV_LOG("generic-cfg skip %lux%lu tfn=%d bfn=%d n=%d img0=%02x %02x %02x %02x img1=%02x %02x %02x %02x b32..47=%02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x",
                           (unsigned long)_colorTex->_width, (unsigned long)_colorTex->_height, tfn, bfn, nimg,
                           fc[0], fc[1], fc[2], fc[3], fc[16], fc[17], fc[18], fc[19],
                           fc[32], fc[33], fc[34], fc[35], fc[36], fc[37], fc[38], fc[39],
                           fcl > 40 ? fc[40] : 0, fcl > 41 ? fc[41] : 0, fcl > 42 ? fc[42] : 0, fcl > 43 ? fc[43] : 0,
                           fcl > 44 ? fc[44] : 0, fcl > 45 ? fc[45] : 0, fcl > 46 ? fc[46] : 0, fcl > 47 ? fc[47] : 0);
                }
            }
        }
        if (gfs == RV_FS_SKIP) {
            if (verts != stackVerts) free(verts);
            if (vok != stackOk) free(vok);
            ++gRvStatSkips;
            rv_note_skip(pso, "(generic-cfg)", _colorTex->_width, _colorTex->_height);
            return YES;
        }
        if (gfs < 0) gfs = (tex0 && tex0->_contents && (tex0->_width > 1 || tex0->_height > 1)) ? RV_FS_TEX : RV_FS_COLOR;
        R.fs = gfs;
    } else if (R.fs == RV_FS_QC) {
        R.qcOp = pso->_rvQcOp; R.qcIn0 = pso->_rvQcIn0; R.qcIn1 = pso->_rvQcIn1;
    }
    if (R.texFn == RV_TF_CM4 && !matrixAvailable) {
        if (verts != stackVerts) free(verts);
        if (vok != stackOk) free(vok);
        ++gRvStatSkips;
        return YES;
    }
    /* videocolor: a Y'CbCr surface is converted to the display's colour space by the image's colour program, and so
     * is the ramp of a gradient, which SwiftUI interpolates in a perceptual colour space. Images and windows have
     * such programs too; for an SDR display they are drawn without, for an HDR one the colours need them.
     * "videocolor" in pectin_off: off. */
    R.hdr = R.unbounded && rv_hdr_desktop();
    if (pso->_rvVs == RV_VS_QC_SPC || pso->_rvVs == RV_VS_QC_GEN) {
        const uint8_t *cp = NULL; NSUInteger cl = 0;
        for (int k = 0; k < 2; ++k) {
            PectinV3DTexture *ct = k ? tex1 : tex0;
            if (!ct || !(ct->_rvYccOrder ? !ct->_rvYccRaw : R.hdr || (ct->_pixelFormat == 115u && ct->_height == 1)) || !(cops[k][0] | cops[k][1] | cops[k][2] | cops[k][3] | cops[k][4] | cops[k][5]) ||
                rv_off_word("videocolor")) continue;
            if (!cp && _fbufs[4] && _fbufs[4]->_contents && _foffs[4] < _fbufs[4]->_length && !(_foffs[4] & 3u)) {
                cp = (const uint8_t *)_fbufs[4]->_contents + _foffs[4]; cl = _fbufs[4]->_length - _foffs[4];
            }
            if (cp && (NSUInteger)(k + 1) * 672u <= cl && (R.cprog[k] = rv_cprog_pack(cops[k])))
                R.cparams[k] = (const float *)(cp + 672 * k);
        }
    }
    R.needDst = (R.blendFn != RV_BF_NONE) ||
                (R.fs == RV_FS_QC && (R.qcOp == RV_OP_VCM || R.qcOp == RV_OP_BDS || R.qcIn0 == RV_IN_DST ||
                                      ((R.qcOp != RV_OP_IMG || R.texFn == RV_TF_MIX) && R.qcIn1 == RV_IN_DST)));
    /* Float SDF path: stage 0 yields an SDF sample (analytic rsd, or a sampled RGBA16Float SDF
     * texture) that is either written raw into an RGBA16Float target (SDF build passes, optionally
     * merged with sdf_union) or turned into glass rim highlights (dkf). */
    if (R.fs == RV_FS_QC && R.qcOp == RV_OP_IMG) {
        int sdfIn = (R.qcIn0 == RV_IN_RSD || R.qcIn0 == RV_IN_DFR || R.qcIn0 == RV_IN_DFA);
        int srcF = (R.qcIn0 == RV_IN_SRC && tex0 && tex0->_pixelFormat == 115u);
        if ((R.texFn == RV_TF_DKF || R.texFn == RV_TF_DFF) && (sdfIn || srcF)) {
            R.sdfPath = 1;
        } else if (R.texFn == RV_TF_RIM && (R.qcIn0 == RV_IN_REF || sdfIn || srcF)) {
            R.sdfPath = 1;
        } else if (R.texFn == RV_TF_NONE && R.dstPf == 115u && (sdfIn || (srcF && pso->_rvFloatOut)) &&
                   !R.plusD && fragment_sdf_output(R.blendFn, R.blendOn, rv_source_over(&R),
                                                   R.unbounded, sdfIn && ignoreColor)) {
            R.sdfPath = 1; R.floatOut = 1;
        }
    }
    if (R.blendFn == RV_BF_SDFU && !R.floatOut) R.blendFn = RV_BF_NONE; /* union only defined on SDF targets */
    if (R.sdfPath && rv_trace_on())
        RV_LOG("  sdf in=%d tf=%d bf=%d fo=%d k=%g A=[%g %g %g %g|%g %g %g %g|%g %g %g %g] U=[%g %g %g %g|%g %g %g %g|%g %g %g %g|%g %g %g %g|%g %g %g %g|%g %g %g %g|%g %g %g %g]",
               R.qcIn0, R.texFn, R.blendFn, R.floatOut, R.sdfK,
               R.stArg[0][0], R.stArg[0][1], R.stArg[0][2], R.stArg[0][3], R.stArg[0][4], R.stArg[0][5], R.stArg[0][6], R.stArg[0][7],
               R.stArg[0][8], R.stArg[0][9], R.stArg[0][10], R.stArg[0][11],
               R.hk[0], R.hk[1], R.hk[2], R.hk[3], R.hk[4], R.hk[5], R.hk[6], R.hk[7], R.hk[8], R.hk[9], R.hk[10], R.hk[11], R.hk[12], R.hk[13],
               R.hk[14], R.hk[15], R.hk[16], R.hk[17], R.hk[18], R.hk[19], R.hk[20], R.hk[21], R.hk[22], R.hk[23], R.hk[24], R.hk[25], R.hk[26], R.hk[27]);
    {
        /* skip draws that sample storage last written by a compute kernel we did not run */
        int d0 = tex0 && rv_cs_dirty(tex0->_contents), d1 = tex1 && rv_cs_dirty(tex1->_contents);
        int uses0 = (R.fs == RV_FS_TEX || R.fs == RV_FS_TEX_ALPHA || R.fs == RV_FS_TEX_MASK || R.fs == RV_FS_SHADOW_ALPHA ||
                     R.fs == RV_FS_VBLUR || R.fs == RV_FS_BLUR ||
                     (R.fs == RV_FS_QC && RV_IN_TEXTURED(R.qcIn0)));
        int uses1 = (R.fs == RV_FS_TEX_MASK || R.fs == RV_FS_GLASS_TEX ||
                     (R.fs == RV_FS_QC && (R.qcOp != RV_OP_IMG || R.texFn == RV_TF_MIX) && RV_IN_TEXTURED(R.qcIn1)));
        /* a draw that reads the destination must not post-process storage we never filled (e.g. a
         * colour matrix over an un-run blur): it would mark the garbage as valid */
        int dd = R.needDst && rv_cs_dirty(_colorTex->_contents) && !rv_off("dd");
        /* live A/B switches for the newer stages (see rv_off) */
        int ab = (R.texFn == RV_TF_DKF && rv_off("dkf")) || (R.floatOut && rv_off("sdf")) ||
                 (R.fs == RV_FS_QC && R.qcOp == RV_OP_PNC && rv_off("pnc")) ||
                 (R.fs == RV_FS_QC && R.qcOp == RV_OP_BDS && rv_off("bds")) ||
                 (R.fs == RV_FS_QC && R.qcOp == RV_OP_BVC && rv_off("bvc")) ||
                 (R.texFn == RV_TF_MIX && rv_off("mix")) || (R.texFn == RV_TF_GAIN && rv_off("gain")) ||
                 (R.texFn == RV_TF_CM3 && rv_off("c3s")) || (R.blendFn == RV_BF_VCM && rv_off("bvcm")) ||
                 (R.texFn == RV_TF_RIM && rv_off("rim")) || (R.texFn == RV_TF_CMA && rv_off("cma")) ||
                 ((R.qcIn0 == RV_IN_DFR || R.qcIn0 == RV_IN_DFA) && rv_off("dfr"));
        if ((uses0 && d0) || (uses1 && d1) || dd || ab) {
            if (verts != stackVerts) free(verts);
            if (vok != stackOk) free(vok);
            ++gRvStatSkips;
            rv_note_skip(pso, "(compute-src)", _colorTex->_width, _colorTex->_height);
            return YES;
        }
    }
    if (R.fs == RV_FS_QC) {
        int need0 = RV_IN_TEXTURED(R.qcIn0);
        int need1 = (R.qcOp != RV_OP_IMG || R.texFn == RV_TF_MIX) && RV_IN_TEXTURED(R.qcIn1);
        if (need0) {
            R.hasT0 = rv_tex_from(&R.t0, tex0, _fragSamp[s0Slot]);
            if (R.hasT0 && R.t0.normalized < 0) R.t0.normalized = (tcMax <= 1.5f) ? 1 : 0;
        }
        if (need1) {
            R.hasT1 = rv_tex_from(&R.t1, tex1, _fragSamp[s1Slot]);
            if (R.hasT1 && R.t1.normalized < 0) R.t1.normalized = 1;
        }
        if ((need0 && !R.hasT0) || (need1 && !R.hasT1)) {
            static int sNoQcTexLogs = 0;
            if (sNoQcTexLogs < 16) {
                ++sNoQcTexLogs;
                RV_LOG("skip: missing texture for ff=%.48s", pso->_fragName ? [pso->_fragName UTF8String] : "-");
            }
            if (verts != stackVerts) free(verts);
            if (vok != stackOk) free(vok);
            ++gRvStatSkips;
            return YES;
        }
    } else if (R.fs == RV_FS_TEX || R.fs == RV_FS_TEX_ALPHA || R.fs == RV_FS_TEX_MASK || R.fs == RV_FS_SHADOW_ALPHA) {
        R.hasT0 = rv_tex_from(&R.t0, tex0, _fragSamp[s0Slot]);
        if (!R.hasT0) {
            static int sNoTexLogs = 0;
            if (sNoTexLogs < 16) {
                ++sNoTexLogs;
                RV_LOG("skip: no texture at slot %d for ff=%.48s", t0Slot, pso->_fragName ? [pso->_fragName UTF8String] : "-");
            }
            if (verts != stackVerts) free(verts);
            if (vok != stackOk) free(vok);
            ++gRvStatSkips;
            return YES;
        }
        if (R.t0.normalized < 0) R.t0.normalized = (tcMax <= 1.5f) ? 1 : 0;
        R.t0.alphaOnly = (R.fs == RV_FS_TEX_ALPHA);
        if (R.fs == RV_FS_TEX_MASK) {
            R.hasT1 = rv_tex_from(&R.t1, tex1, _fragSamp[s1Slot]);
            if (R.hasT1 && R.t1.normalized < 0) R.t1.normalized = 1;
        }
    } else if (R.fs == RV_FS_VBLUR) {
        R.hasT0 = rv_tex_from(&R.t0, tex0, _fragSamp[s0Slot]);
        R.hasT1 = rv_tex_from(&R.t1, tex1, _fragSamp[s1Slot]);
        if (R.hasT0) R.t0.normalized = 1;
        if (R.hasT1) R.t1.normalized = 1;
        const uint8_t *vu = NULL; NSUInteger vl = 0;
        if (_fragmentData[1].length) { vu = pectin_inline_bytes(&_fragmentData[1]); vl = _fragmentData[1].length; }
        else if (_fbufs[1] && _fbufs[1]->_contents && _foffs[1] < _fbufs[1]->_length) {
            vu = (const uint8_t *)_fbufs[1]->_contents + _foffs[1]; vl = _fbufs[1]->_length - _foffs[1];
        }
        int vbOk = R.hasT0 && vu && vl >= 52 && !rv_off("vblur");
        if (vbOk) {
            memcpy(R.vb, vu, 52);
            for (int k = 0; k < 13; ++k) if (!rv_isfinite(R.vb[k])) vbOk = 0;
        }
        R.vbEdr = 1.0f;
        {
            const uint8_t *eu = NULL;
            if (_fragmentData[6].length >= 2) eu = pectin_inline_bytes(&_fragmentData[6]);
            else if (_fbufs[6] && _fbufs[6]->_contents && _foffs[6] + 2 <= _fbufs[6]->_length) eu = (const uint8_t *)_fbufs[6]->_contents + _foffs[6];
            if (eu) { uint16_t h; memcpy(&h, eu, 2); float e = rv_half_to_float(h); if (rv_isfinite(e) && e > 0.0f && e < 16.0f) R.vbEdr = e; }
        }
        if (vbOk) {
            mfws_flush();
            // Even the GPU draw uses a table built by the CPU. Synchronize its
            // source here, before the first read, including for texture views.
            if (sRvDbgAll || traceBlur) {
                PectinV3DTexture *root = rv_tex_root(tex0);
                if (traceBlur) {
                    lastBlurTarget = rv_tex_root(_colorTex)->_resId;
                    RV_LOG("blur target=%llu dst=%dx%d src=%dx%d fill=%.2f",
                           (unsigned long long)lastBlurTarget, R.dstW, R.dstH, R.t0.w, R.t0.h, R.vb[8]);
                }
                RV_LOG("  backdrop clip=[%d,%d..%d,%d) syncPending=%d mask=%dx%d/%lu",
                       R.clipX0, R.clipY0, R.clipX1, R.clipY1, (int)root->_gpuNeedsCpuSync,
                       R.t1.w, R.t1.h, (unsigned long)R.t1.pf);
            }
            rv_tex_sync_for_cpu(tex0);
            /* summed-area table of the source level 0 (premultiplied RGBA as floats) */
            int W = R.t0.w, H = R.t0.h;
            R.sat = (W > 0 && H > 0 && (size_t)W * (size_t)H <= (size_t)4096 * 2048)
                  ? (float *)malloc((size_t)(W + 1) * (size_t)(H + 1) * 4u * sizeof(float)) : NULL;
            if (R.sat) {
                R.satW = W; R.satH = H;
                size_t pw = (size_t)W + 1;
                pectin_integral(R.sat, R.t0.base, R.t0.len, R.t0.pitch, W, H, R.t0.pf == 115u);
                if (sRvDbgAll || traceBlur) {
                    // Report aggregate coverage without logging pixel values.
                    const float *last = R.sat + (size_t)H * pw * 4;
                    int lo = W, hi = 0;
                    for (int x = 0; x < W; ++x) {
                        if (last[(x + 1) * 4 + 3] > last[x * 4 + 3]) {
                            if (x < lo) lo = x;
                            hi = x + 1;
                        }
                    }
                    RV_LOG("  backdrop alpha columns=[%d,%d)", hi ? lo : 0, hi);
                }
            } else vbOk = 0;
        }
        if (rv_trace_on())
            RV_LOG("  vblur ok=%d src=%dx%d/%lu mask=%d u=[%g %g %g %g %g %g %g %g %g %g %g %g %g] edr=%g", vbOk, R.t0.w, R.t0.h,
                   (unsigned long)R.t0.pf, R.hasT1, R.vb[0], R.vb[1], R.vb[2], R.vb[3], R.vb[4], R.vb[5], R.vb[6], R.vb[7], R.vb[8],
                   R.vb[9], R.vb[10], R.vb[11], R.vb[12], R.vbEdr);
        if (!vbOk) {
            if (verts != stackVerts) free(verts);
            if (vok != stackOk) free(vok);
            ++gRvStatSkips;
            rv_note_skip(pso, "(vblur)", _colorTex->_width, _colorTex->_height);
            return YES;
        }
    } else if (R.fs == RV_FS_BLUR) {
        R.hasT0 = rv_tex_from(&R.t0, tex0, _fragSamp[s0Slot]);
        if (R.hasT0) R.t0.normalized = 1;
        const uint8_t *bu = NULL; NSUInteger bl = 0;
        if (_fragmentData[1].length) { bu = pectin_inline_bytes(&_fragmentData[1]); bl = _fragmentData[1].length; }
        else if (_fbufs[1] && _fbufs[1]->_contents && _foffs[1] < _fbufs[1]->_length) {
            bu = (const uint8_t *)_fbufs[1]->_contents + _foffs[1]; bl = _fbufs[1]->_length - _foffs[1];
        }
        const int kind = pso->_rvBlurKind;
        /* DownsampleBlurUniforms: off @0, w @64 (80 bytes); NarrowBlurUniforms adds divide_alpha @80 (88 bytes) */
        int bOk = R.hasT0 && bu && bl >= (kind == RV_BLUR_NARROW3 ? 82u : 80u) && !rv_off_word("blur");
        if (bOk) {
            /* read only the fields the real shader reads (unused offsets/weights are often uninitialised) */
            float off[16], w[8];
            const int nOff = kind == RV_BLUR_DS6 || kind == RV_BLUR_DSB2 ? 3 : kind == RV_BLUR_DSB4 ? 6 : 4;
            const int wOff = 64;
            const int nW = kind == RV_BLUR_DS8 ? 0 : kind == RV_BLUR_NARROW3 ? 1 : kind == RV_BLUR_DS6 ? 3 :
                           kind == RV_BLUR_DSB2 ? 4 : kind == RV_BLUR_DSB4 ? 7 : 4;
            memcpy(off, bu, (size_t)nOff * 8);
            for (int k = 0; k < nW; ++k) { uint16_t h; memcpy(&h, bu + wOff + 2 * k, 2); w[k] = rv_half_to_float(h); }
            for (int k = 0; k < nOff * 2; ++k) if (!rv_isfinite(off[k])) bOk = 0;
            for (int k = 0; k < nW; ++k) if (!rv_isfinite(w[k])) bOk = 0;
            R.blurUniformW = 0;
            R.blurDivA = 0;
            R.blurSym = 0;
            memset(R.blurOff, 0, sizeof(R.blurOff));
            memset(R.blurW, 0, sizeof(R.blurW));
            if (kind == RV_BLUR_DSB2 || kind == RV_BLUR_DSB4) {
                /* centre tap as a mirrored pair at offset 0 with half its weight */
                R.blurSym = 1; R.blurTaps = nOff + 1;
                R.blurW[0] = 0.5f * w[0];
                for (int k = 0; k < nOff; ++k) {
                    R.blurOff[2 * k + 2] = off[2 * k]; R.blurOff[2 * k + 3] = off[2 * k + 1]; R.blurW[k + 1] = w[k + 1];
                }
            } else {
                R.blurTaps = nOff;
                R.blurSym = kind == RV_BLUR_DS6 ? 1 : kind == RV_BLUR_DS8 ? 2 : 0;
                memcpy(R.blurOff, off, (size_t)nOff * 8);
                for (int k = 0; k < nOff; ++k)
                    R.blurW[k] = kind == RV_BLUR_DS8 ? 0.0625f : kind == RV_BLUR_NARROW3 ? w[0] : w[k];
                if (kind == RV_BLUR_NARROW3) { uint16_t h; memcpy(&h, bu + 80, 2); R.blurDivA = (rv_half_to_float(h) != 0.0f); }
            }
        }
        R.blurEdr = 1.0f;
        {
            const uint8_t *eu = NULL;
            if (_fragmentData[6].length >= 2) eu = pectin_inline_bytes(&_fragmentData[6]);
            else if (_fbufs[6] && _fbufs[6]->_contents && _foffs[6] + 2 <= _fbufs[6]->_length) eu = (const uint8_t *)_fbufs[6]->_contents + _foffs[6];
            if (eu) { uint16_t h; memcpy(&h, eu, 2); float e = rv_half_to_float(h); if (rv_isfinite(e) && e > 0.0f && e < 16.0f) R.blurEdr = e; }
        }
        if (!bOk) {
            if (verts != stackVerts) free(verts);
            if (vok != stackOk) free(vok);
            ++gRvStatSkips;
            rv_note_skip(pso, "(blur)", _colorTex->_width, _colorTex->_height);
            return YES;
        }
    } else if (R.fs == RV_FS_GLASS_TEX) {
        R.hasT1 = rv_tex_from(&R.t1, tex1, _fragSamp[s1Slot]);
        if (!R.hasT1) {
            if (verts != stackVerts) free(verts);
            if (vok != stackOk) free(vok);
            ++gRvStatSkips;
            rv_note_skip(pso, "(glass-tex)", _colorTex->_width, _colorTex->_height);
            return YES;
        }
        R.t1.normalized = 1; R.t1.linear = 1;
        if (tex0 && !rv_cs_dirty(tex0->_contents)) {
            R.hasT0 = rv_tex_from(&R.t0, tex0, _fragSamp[s0Slot]);
            if (R.hasT0) { R.t0.normalized = 1; R.t0.linear = 1; }
        }
        /* Decode GlassBackgroundUniforms (fragment buffer 1, 240B):
         * face_cm0..2 = 3 x half4 @80..103, face_opacity = half @182;
         * GlassBackgroundUniformsExt (fragment buffer 9, 28B): max_luma_complement = float @16. */
        const uint8_t *gu = NULL; NSUInteger gl = 0;
        if (_fragmentData[1].length) { gu = pectin_inline_bytes(&_fragmentData[1]); gl = _fragmentData[1].length; }
        else if (_fbufs[1] && _fbufs[1]->_contents && _foffs[1] < _fbufs[1]->_length) {
            gu = (const uint8_t *)_fbufs[1]->_contents + _foffs[1]; gl = _fbufs[1]->_length - _foffs[1];
        }
        if (gu && gl >= 184) {
            int ok = 1;
            for (int k = 0; k < 12; ++k) {
                uint16_t h; memcpy(&h, gu + 80 + 2 * k, 2);
                R.glassCm[k] = rv_half_to_float(h);
                if (!rv_isfinite(R.glassCm[k]) || R.glassCm[k] > 8.0f || R.glassCm[k] < -8.0f) ok = 0;
            }
            uint16_t ho; memcpy(&ho, gu + 182, 2);
            R.glassOp = rv_half_to_float(ho);
            if (!rv_isfinite(R.glassOp) || R.glassOp < 0.0f || R.glassOp > 1.0f) ok = 0;
            R.glassCmOk = ok;
        }
        const uint8_t *ge = NULL; NSUInteger gel = 0;
        if (_fragmentData[9].length) { ge = pectin_inline_bytes(&_fragmentData[9]); gel = _fragmentData[9].length; }
        else if (_fbufs[9] && _fbufs[9]->_contents && _foffs[9] < _fbufs[9]->_length) {
            ge = (const uint8_t *)_fbufs[9]->_contents + _foffs[9]; gel = _fbufs[9]->_length - _foffs[9];
        }
        if (ge && gel >= 20) {
            float mlc = 0.0f; memcpy(&mlc, ge + 16, 4);
            if (rv_isfinite(mlc) && mlc > 0.0f && mlc < 16.0f) R.glassMlc = mlc;
        }
        if (rv_trace_on())
            RV_LOG("  glass-tex cmOk=%d op=%g mlc=%g cm=[%g %g %g %g|%g %g %g %g|%g %g %g %g]",
                   R.glassCmOk, R.glassOp, R.glassMlc,
                   R.glassCm[0], R.glassCm[1], R.glassCm[2], R.glassCm[3],
                   R.glassCm[4], R.glassCm[5], R.glassCm[6], R.glassCm[7],
                   R.glassCm[8], R.glassCm[9], R.glassCm[10], R.glassCm[11]);
    }

    /* Timg (tfn=1) and Tc33 (tfn=18) ignore vertex colour in QuartzCore's UberShader (only Tcim multiplies
     * by vertex colour). Normalise verts to white before rv_gpu_try so BOTH GPU (mfws) and CPU match. */
    if (ignoreColor) {
        for (NSUInteger k = 0; k < cnt; ++k) {
            verts[k].r = 1.0f; verts[k].g = 1.0f; verts[k].b = 1.0f; verts[k].a = 1.0f;
        }
    }

    if (traceBlur && R.fs != RV_FS_VBLUR &&
        pectin_blur_consumer(lastBlurTarget, R.hasT0 && tex0 ? rv_tex_root(tex0)->_resId : 0,
                             R.hasT1 && tex1 ? rv_tex_root(tex1)->_resId : 0)) {
        RV_LOG("blur sample=%llu ff=%.32s dst=%dx%d clip=[%d,%d..%d,%d)",
               (unsigned long long)lastBlurTarget, pso->_fragName ? [pso->_fragName UTF8String] : "-",
               R.dstW, R.dstH, R.clipX0, R.clipY0, R.clipX1, R.clipY1);
    }

    if (R.fs == RV_FS_QC || R.fs == RV_FS_TEX || R.fs == RV_FS_TEX_ALPHA || R.fs == RV_FS_TEX_MASK || R.fs == RV_FS_SHADOW_ALPHA) {
        if (R.hasT0) rv_tex_filter(&R.t0, tex0, _fragSamp[s0Slot], verts, vok, cnt, pt, 0);
        if (R.hasT1) rv_tex_filter(&R.t1, tex1, _fragSamp[s1Slot], verts, vok, cnt, pt, 1);
    }

    /* ---- GPU (mfws), else rasterise on the CPU ---- */
    const int gpuDraw = rv_gpu_try(_colorTex, &R, verts, vok, cnt, pt, tex0, tex1);
    if (traceShapes && (ptIn <= 2u || (R.fs == RV_FS_QC && R.qcOp == RV_OP_VCM))) {
        RV_LOG("shape route dst=%llu src=%llu ff=%.32s clip=%d,%d..%d,%d gpu=%d vertices=%lu",
               (unsigned long long)rv_tex_root(_colorTex)->_resId,
               (unsigned long long)(R.hasT0 && tex0 ? rv_tex_root(tex0)->_resId : 0),
               pso->_fragName ? [pso->_fragName UTF8String] : "-", R.clipX0, R.clipY0, R.clipX1, R.clipY1,
               gpuDraw, cnt);
    }
    if (gpuDraw) {
        if (verts != stackVerts) free(verts);
        if (vok != stackOk) free(vok);
        if (R.sat) free(R.sat);
        gRvStatTicks += mach_absolute_time() - t0Ticks;
        return YES;
    }
    if ((tex0 && tex0->_rvYccOrder) || (tex1 && tex1->_rvYccOrder)) {
        /* Y'CbCr textures are sampled only by the V3D (mfws fetch_ycc / fetch_ycc2p); the CPU
         * rasteriser would read them as BGRA: skip and count the draw (see /private/tmp/mfws.log for
         * why the GPU declined) */
        if (verts != stackVerts) free(verts);
        if (vok != stackOk) free(vok);
        if (R.sat) free(R.sat);
        ++gRvStatSkips;
        rv_note_skip(pso, "(ycc-gpu-declined)", _colorTex->_width, _colorTex->_height);
        return YES;
    }
    {
        /* The CPU rasteriser decodes only the formats pectin_read_alpha / rv_sample_h4 know; any
         * other texture would be read as BGRA (a 1-byte-per-pixel plane came out as four side-by-side
         * copies): skip and count the draw instead of guessing a layout */
        const NSUInteger badPf = (R.hasT0 && !pectin_can_read(R.t0.pf)) ? R.t0.pf
                               : (R.hasT1 && !pectin_can_read(R.t1.pf)) ? R.t1.pf : 0u;
        if (badPf) {
            static NSUInteger sLogged[8];
            static int sN = 0;
            int seen = 0;
            for (int i = 0; i < sN; ++i) if (sLogged[i] == badPf) seen = 1;
            if (!seen && sN < 8) {
                sLogged[sN++] = badPf;
                char b[160];
                snprintf(b, sizeof(b), "CPU rasteriser: texture pixel format %lu is not decoded on the CPU: draws skipped",
                         (unsigned long)badPf);
                pectin_public_log(b);
            }
            if (verts != stackVerts) free(verts);
            if (vok != stackOk) free(vok);
            if (R.sat) free(R.sat);
            ++gRvStatSkips;
            rv_note_skip(pso, "(cpu-tex-format)", _colorTex->_width, _colorTex->_height);
            return YES;
        }
    }
    mfrp_desktop_barrier();   /* rv_gpu_try has flushed the compositor's draws */
    rv_tex_sync_for_cpu(_colorTex);
    rv_tex_sync_for_cpu(tex0);
    rv_tex_sync_for_cpu(tex1);
    uint32_t tris = 0;
    if (R.clipX0 < R.clipX1 && R.clipY0 < R.clipY1) {
        if (pt == 3u) {
            for (NSUInteger k = 0; k + 2 < cnt; k += 3) {
                if (!vok[k] || !vok[k + 1] || !vok[k + 2]) continue;
                rv_raster_tri(&R, &verts[k], &verts[k + 1], &verts[k + 2]);
                ++tris;
            }
        } else {
            for (NSUInteger k = 0; k + 2 < cnt; ++k) {
                if (!vok[k] || !vok[k + 1] || !vok[k + 2]) continue;
                rv_raster_tri(&R, &verts[k], &verts[k + 1], &verts[k + 2]);
                ++tris;
            }
        }
    }
    if (verts != stackVerts) free(verts);
    if (vok != stackOk) free(vok);
    if (R.sat) free(R.sat);
    if (tris && R.pixels) {
        rv_cs_mark(_colorTex->_contents, 0); /* now holds content we produced */
        rv_tex_mark_cpu_wrote(_colorTex);
        _cpuWrote = YES;
        if (_cb && _colorTex == _cb->_presentTex) _cb->_cpuWrotePresent = YES;
    }
    ++gRvStatDraws;
    gRvStatTris += tris;
    gRvStatPixels += R.pixels;
    gRvStatTicks += mach_absolute_time() - t0Ticks;
    return YES;
}

PECTIN_RESOLVE_FALLBACK
- (void)dealloc {
    if (_colorTex) [_colorTex release];
    if (_pso) [_pso release];
    if (_dss) [_dss release];
    for (int i = 0; i < 16; ++i) {
        if (_vbufs[i]) [_vbufs[i] release];
        if (i < 8) free(_vertexData[i].large);
        if (_fbufs[i]) [_fbufs[i] release];
        if (i < 12) free(_fragmentData[i].large);
    }
    pectin_release_textures(&_textures);
    for (int i = 0; i < 16; ++i) if (_fragSamp[i]) [_fragSamp[i] release];
    if (_tilePso) [_tilePso release];
    if (_tileCE) [_tileCE release];
    /* released without -endEncoding (an error in Metal): its AIR draws are dropped */
    if (_airPass) mfrp_pass_abort((struct mfrp_pass *)_airPass);
    free(_airShare);
    if (_airMir) { rv_mirror_free(_airMir); free(_airMir); }
    if (_airDst) [_airDst release];
    [super dealloc];
}
- (void)setRenderPipelineState:(id)pso {
    if (pso && pectin_is_cls(pso, "PectinV3DRenderPipelineState") && ((PectinV3DRenderPipelineState *)pso)->_rvTileCs) {
        pectin_assign_retained((id *)&_tilePso, pso, "PectinV3DRenderPipelineState");
        return;
    }
    pectin_assign_retained((id *)&_pso, pso, "PectinV3DRenderPipelineState");
}
RV_TILE_SETTERS
/* the tile function on colour attachment 0 once what the encoder drew so far is in its memory */
- (void)dispatchThreadsPerTile:(MTLSize)tpt {
    char why[400];
    why[0] = 0;
    if (!_cb) return;
    if (!_tilePso) {
        snprintf(why, sizeof(why), "dispatchThreadsPerTile: without a tile render pipeline state");
    } else if (!_colorTex) {
        snprintf(why, sizeof(why), "dispatchThreadsPerTile: the pass has no colour attachment");
    } else {
        rv_ws_air_pass_end(self);   /* the AIR draws so far */
        mfrp_desktop_barrier();
        mfws_flush();               /* and the hand paths' queued draws */
        if ((_hwPassActive || _wsHwPassActive) && gDev.hwCtx.pass.active) {
            mfws_flush();
            uint64_t hwUs = 0;
            if (pectin_end_pass(&gDev.hwCtx, &hwUs)) _cb->_gpuDurationSec += (double)hwUs / 1e6;
            _hwPassActive = NO;
            _wsHwPassActive = NO;
        }
        if (_cpuWrote && _colorTex->_boHandle) {
            uint64_t sh = _colorTex->_boHandle;
            IOConnectCallScalarMethod(_cb->_conn, 7, &sh, 1, NULL, NULL);
        }
        PectinV3DTexture *rt0[1] = { _colorTex };
        rv_tex_damage_all(_colorTex);
        if (rv_tile_dispatch([self rvTileCE], _tilePso, rt0, NULL, NULL, 1, (uint32_t)_colorTex->_width,
                             (uint32_t)_colorTex->_height, _tileW ? _tileW : 32u, _tileH ? _tileH : 32u, tpt, why, sizeof(why))) {
            static int sLogs = 0;
            if (sLogs < 8) {
                ++sLogs;
                rv_ws_air_log("tile dispatch %s on %lux%lu pf=%lu: %lux%lu threads per %ux%u tile",
                              _tilePso->_fragName ? [_tilePso->_fragName UTF8String] : "?", (unsigned long)_colorTex->_width,
                              (unsigned long)_colorTex->_height, (unsigned long)_colorTex->_pixelFormat,
                              (unsigned long)tpt.width, (unsigned long)tpt.height, _tileW ? _tileW : 32u, _tileH ? _tileH : 32u);
            }
            return;
        }
    }
    if (!why[0]) return;   /* the dispatch failed: the command buffer has the reason */
    rv_ws_air_log("%s", why);
    pectin_public_log(why);
    if (!_cb->_rvErr[0]) snprintf(_cb->_rvErr, sizeof(_cb->_rvErr), "%s", why);
}
- (void)setDepthStencilState:(id)dss { pectin_assign_retained((id *)&_dss, dss, "PectinV3DDepthStencilState"); }
- (void)setViewport:(MTLViewport)vp { _vp = vp; _hasVp = YES; }
- (void)setScissorRect:(MTLScissorRect)rc {
    _scissor = rc; _hasScissor = YES;
    if (_hwPassActive && gDev.hwCtx.pass.active) {
        pectin_clip(&gDev.hwCtx, (uint32_t)rc.x, (uint32_t)rc.y, (uint32_t)rc.width, (uint32_t)rc.height);
    }
}
- (void)setCullMode:(NSUInteger)mode { _cullBack = (mode == 2); }
- (void)setFrontFacingWinding:(NSUInteger)winding { (void)winding; }
- (void)setVertexBuffer:(PectinV3DBuffer *)buf offset:(NSUInteger)off atIndex:(NSUInteger)idx {
    if (idx < 16) {
        pectin_assign_retained((id *)&_vbufs[idx], buf, "PectinV3DBuffer");
        if (_vbufs[idx]) rv_buf_cpu(_vbufs[idx]);   /* this encoder reads vertices on the CPU */
        _voffs[idx] = off;
        if (idx < 8) _vertexData[idx].length = 0;
    }
}
- (void)setVertexBufferOffset:(NSUInteger)off atIndex:(NSUInteger)idx {
    if (idx < 16) _voffs[idx] = off;
}
- (void)setVertexBytes:(const void *)bytes length:(NSUInteger)len atIndex:(NSUInteger)idx {
    if (idx < 8 && bytes && len) {
        pectin_inline_copy(&_vertexData[idx], bytes, len);
        pectin_assign_retained((id *)&_vbufs[idx], nil, NULL);
    }
}
- (void)setFragmentBuffer:(PectinV3DBuffer *)buf offset:(NSUInteger)off atIndex:(NSUInteger)idx {
    if (idx < 16) {
        pectin_assign_retained((id *)&_fbufs[idx], buf, "PectinV3DBuffer");
        if (_fbufs[idx]) rv_buf_cpu(_fbufs[idx]);
        _foffs[idx] = off;
        if (idx < 12) _fragmentData[idx].length = 0;
    }
}
- (void)setFragmentBufferOffset:(NSUInteger)off atIndex:(NSUInteger)idx {
    if (idx < 16) _foffs[idx] = off;
}
- (void)setFragmentBytes:(const void *)bytes length:(NSUInteger)len atIndex:(NSUInteger)idx {
    if (idx < 12 && bytes && len) {
        pectin_inline_copy(&_fragmentData[idx], bytes, len);
        pectin_assign_retained((id *)&_fbufs[idx], nil, NULL);
    }
}
- (void)setFragmentTexture:(id)texture atIndex:(NSUInteger)slot {
    rv_film_bound(texture);
    pectin_set_textures(&_textures, PECTIN_BIND_FRAGMENT, slot, 1, &texture);
}
- (void)setFragmentTextures:(const id *)textures withRange:(NSRange)range {
    for (NSUInteger i = 0; textures && i < range.length; ++i) rv_film_bound(textures[i]);
    pectin_set_textures(&_textures, PECTIN_BIND_FRAGMENT, range.location, range.length, textures);
}
- (void)setVertexTexture:(id)texture atIndex:(NSUInteger)slot {
    pectin_set_textures(&_textures, PECTIN_BIND_VERTEX, slot, 1, &texture);
}
- (void)setVertexTextures:(const id *)textures withRange:(NSRange)range {
    pectin_set_textures(&_textures, PECTIN_BIND_VERTEX, range.location, range.length, textures);
}
- (void)useResource:(id)resource usage:(NSUInteger)usage {
    pectin_use_textures(&_textures, &resource, 1);
}
- (void)useResource:(id)resource usage:(NSUInteger)usage stages:(NSUInteger)stages {
    pectin_use_textures(&_textures, &resource, 1);
}
- (void)useResources:(const id *)resources count:(NSUInteger)count usage:(NSUInteger)usage {
    pectin_use_textures(&_textures, resources, count);
}
- (void)useResources:(const id *)resources count:(NSUInteger)count usage:(NSUInteger)usage stages:(NSUInteger)stages {
    pectin_use_textures(&_textures, resources, count);
}
- (void)setFragmentSamplerState:(id)s atIndex:(NSUInteger)idx {
    if (idx < 16) pectin_assign_retained((id *)&_fragSamp[idx], s, "PectinV3DSamplerState");
}
- (void)setFragmentSamplerState:(id)s lodMinClamp:(float)lmin lodMaxClamp:(float)lmax atIndex:(NSUInteger)idx {
    (void)lmin; (void)lmax; [self setFragmentSamplerState:s atIndex:idx];
}
/* Metal SPI (QuartzCore binds Y'CbCr textures with it): a texture and the sampler that goes with it,
 * at their own indices - the same as the two separate calls (MTLToolsRenderCommandEncoder forwards
 * all four arguments; AGX stores the texture at textureIndex and the sampler at samplerIndex). */
- (void)setFragmentTexture:(id)tex atTextureIndex:(NSUInteger)ti samplerState:(id)s atSamplerIndex:(NSUInteger)si {
    [self setFragmentTexture:tex atIndex:ti];
    [self setFragmentSamplerState:s atIndex:si];
}

static void consider_textures(PectinChoice *best, PectinBindingKind kind,
                              PectinV3DTexture *target, PectinV3DTexture *const *textures, int count) {
    for (int i = 0; i < count; ++i) {
        PectinV3DTexture *t = textures[i];
        if (!t || t == target || !t->_contents) continue;
        const bool shared = t->_iosurface != NULL;
        if (!pectin_layer_candidate(kind, t->_width, t->_height, t->_pixelFormat, shared)) continue;
        if (pectin_consider(best, kind, t, pectin_sample_nz(t), t->_width * t->_height, shared)) return;
    }
}

static PectinBytes pectin_bound_bytes(PectinV3DBuffer *buffer, NSUInteger offset) {
    if (!buffer || !buffer->_contents || offset >= buffer->_length) return (PectinBytes){0};
    return (PectinBytes){(const uint8_t *)buffer->_contents + offset, buffer->_length - offset};
}

typedef struct {
    PectinMeshInput input;
    uint32_t image, sampler;
    uint32_t linear, handle;
} PectinMeshSource;

// Both array and indexed meshes read the same vertex constants and source.
// Preserve the current distinction between a sampled image and a linear
// buffer. Only the latter contributes an explicit buffer dependency.
static PectinMeshSource pectin_mesh_source(PectinV3DRenderCommandEncoder *encoder) {
    const PectinBytes bytes = encoder->_vertexData[1].length
        ? (PectinBytes){pectin_inline_bytes(&encoder->_vertexData[1]), encoder->_vertexData[1].length}
        : pectin_bound_bytes(encoder->_vbufs[1], encoder->_voffs[1]);
    PectinMeshSource source = {.input = pectin_mesh_input(bytes.base, bytes.bytes)};
    PectinV3DTexture *texture = encoder->_textures.fragment[0];
    if (!texture) return source;

    static int sNoTmu = -1;
    if (__atomic_load_n(&sNoTmu, __ATOMIC_RELAXED) < 0)
        __atomic_store_n(&sNoTmu, getenv("PECTIN_NO_TMU") != NULL, __ATOMIC_RELAXED);
    if (!__atomic_load_n(&sNoTmu, __ATOMIC_RELAXED)) {
        const uint32_t address = pectin_tex_ensure_uif_va(texture);
        const PectinTexture layout = pectin_texture(texture->_width, texture->_height, texture->_uifMaxLevel);
        if (address && pectin_sampler(&gDev.hwCtx, layout, address, true, true, false,
                                      &source.image, &source.sampler)) return source;
    }
    source.linear = pectin_tex_ensure_gpu_va(texture);
    if (source.linear) {
        source.handle = texture->_boHandle;
        source.input.constants.texW = (uint32_t)texture->_width;
        source.input.constants.texH = (uint32_t)texture->_height;
        source.input.constants.texPitchU32 = (uint32_t)(texture->_pitch >> 2);
    }
    return source;
}

// A resource ID lookup returns a retained object. Only the selected
// texture stays retained until the end of the composite operation.
static bool consider_handles(PectinChoice *best, PectinV3DTexture *target,
                             PectinBytes bytes, const char *label) {
    const size_t limit = bytes.bytes < 4096 ? bytes.bytes : 4096;
    for (size_t offset = 0; offset + sizeof(uint64_t) <= limit; offset += sizeof(uint64_t)) {
        uint64_t handle;
        memcpy(&handle, bytes.base + offset, sizeof handle);
        PectinV3DTexture *t = retain_texture(handle);
        if (!t) continue;
        if (t != target && t->_width >= 2 && t->_height >= 2) {
            const NSUInteger lit = pectin_sample_nz(t);
            if (lit) {
                best->chosen = t;
                best->samples = lit;
                best->label = label;
                return true;
            }
        }
        [t release];
    }
    return false;
}

static PectinChoice choose_texture(PectinV3DRenderCommandEncoder *encoder, bool *retained) {
    PectinV3DTexture *target = encoder->_colorTex;
    PectinChoice choice = {.label = "none"};
    consider_textures(&choice, PECTIN_PRIMARY, target, encoder->_textures.fragment + 3, 1);
    if (!choice.chosen)
        consider_textures(&choice, PECTIN_FRAGMENT, target, encoder->_textures.fragment, PECTIN_FRAGMENT_TEXTURES);
    if (choice.chosen) return choice;

    // Handles search inline and buffer bindings independently, including
    // buffers shadowed by inline data in the argument masks.
    for (unsigned i = 0; i < 24; ++i) {
        PectinBytes bytes;
        if (i < 8) {
            if (!encoder->_fragmentData[i].length) continue;
            bytes = (PectinBytes){pectin_inline_bytes(&encoder->_fragmentData[i]), encoder->_fragmentData[i].length};
        } else {
            bytes = pectin_bound_bytes(encoder->_fbufs[i - 8], encoder->_foffs[i - 8]);
        }
        if (consider_handles(&choice, target, bytes, i < 8 ? "fbytes" : "fbuf")) {
            *retained = true;
            return choice;
        }
    }
    consider_textures(&choice, PECTIN_REFERENCED, target, encoder->_textures.indirect, encoder->_textures.indirect_count);
    if (!choice.chosen)
        consider_textures(&choice, PECTIN_VERTEX, target, encoder->_textures.vertex, PECTIN_VERTEX_TEXTURES);
    if (!choice.chosen && choice.empty) {
        choice.chosen = choice.empty;
        choice.label = "blk";
    }
    return choice;
}

/* Last-frame desktop draw recorder (flushed to /private/tmp/pectin_ws_desk.log on desktop FB_PRESENT) */
static int gPectinPresentSeq = 0;

- (void)_pectinComposite2D:(BOOL)isIndexed count:(NSUInteger)cnt {
    if (!_colorTex || !_colorTex->_contents || _colorTex->_ioLockOpts == 1u) return;
    bool srcRetained = false;
    const PectinChoice chosen = choose_texture(self, &srcRetained);
    PectinV3DTexture *src = chosen.chosen;
    const NSUInteger srcNz = chosen.samples;
    const char *via = chosen.label;
    const uint32_t ftexMask = _textures.fragment_mask;

    PectinArguments vertex = {0}, fragment = {0};
    for (unsigned i = 0; i < 16; ++i) {
        const bool vi = i < 8 && _vertexData[i].length, fi = i < 8 && _fragmentData[i].length;
        pectin_argument(&vertex, i, vi ? (PectinBytes){pectin_inline_bytes(&_vertexData[i]), _vertexData[i].length} :
                        pectin_bound_bytes(_vbufs[i], _voffs[i]), vi);
        pectin_argument(&fragment, i, fi ? (PectinBytes){pectin_inline_bytes(&_fragmentData[i]), _fragmentData[i].length} :
                        pectin_bound_bytes(_fbufs[i], _foffs[i]), fi);
    }
    const uint32_t vbm = vertex.mask, fbm = fragment.mask;
    /* Compute clip rect from _scissor (NEVER use _scissor as the layer destination rect!) */
    NSUInteger clipX0 = 0, clipY0 = 0, clipX1 = _colorTex->_width, clipY1 = _colorTex->_height;
    if (_hasScissor && _scissor.width > 0 && _scissor.height > 0) {
        if (_scissor.x > clipX0) clipX0 = _scissor.x;
        if (_scissor.y > clipY0) clipY0 = _scissor.y;
        if (_scissor.x + _scissor.width  < clipX1) clipX1 = _scissor.x + _scissor.width;
        if (_scissor.y + _scissor.height < clipY1) clipY1 = _scissor.y + _scissor.height;
    }

    NSUInteger dx = 0, dy = 0, dw = _colorTex->_width, dh = _colorTex->_height;
    if (_hasVp && _vp.width > 0.5 && _vp.height > 0.5) {
        dx = (NSUInteger)_vp.originX; dy = (NSUInteger)_vp.originY;
        dw = (NSUInteger)_vp.width;   dh = (NSUInteger)_vp.height;
    }

    const NSUInteger canvasWidth = _colorTex->_width, canvasHeight = _colorTex->_height;
    PectinLayer quad = {0};
    BOOL gotQuad = NO;
    if (!src || src->_width != canvasWidth || src->_height != canvasHeight) {
        // Slot 1 typically carries an origin. Scan it after the other inline slots.
        static const uint8_t order[] = {0, 2, 3, 4, 5, 6, 7, 1, 8, 9, 10, 11, 12, 13, 14, 15};
        for (unsigned k = 0; !gotQuad && k < sizeof order; ++k)
            gotQuad = pectin_layer_quad(vertex.slots[order[k]], canvasWidth, canvasHeight, &quad);
        if (src && src->_width <= 64 && src->_height <= 64 &&
            (quad.width > 3 * src->_width || quad.height > 3 * src->_height)) gotQuad = NO;
    }
    const char *fn = (_pso && _pso->_fragName) ? [_pso->_fragName UTF8String] : "-";
    const bool isOffscreen = !pectin_desktop_size(texture_bitmap(_colorTex));
    BOOL gotOrigin = NO;
    NSUInteger origX = 0, origY = 0;
    PectinPoint point;
    if (pectin_layer_origin(vertex.slots[1], &point)) {
        // An offscreen backing store records the window origin on its clear pass.
        if (isOffscreen && !src && pectin_fill_shader(fn)) {
            _colorTex->_offX = point.x;
            _colorTex->_offY = point.y;
            _colorTex->_hasOffOrigin = YES;
            fill_texture(_colorTex, 0, 0, canvasWidth, canvasHeight, 0, NO);
        }
        if (isOffscreen && _colorTex->_hasOffOrigin) {
            point.x -= _colorTex->_offX;
            point.y -= _colorTex->_offY;
        }
        if (point.x >= -4 && point.y >= -4 && point.x <= (float)canvasWidth + 4 &&
            point.y <= (float)canvasHeight + 4) {
            origX = point.x < 0 ? 0 : (NSUInteger)point.x;
            origY = point.y < 0 ? 0 : (NSUInteger)point.y;
            gotOrigin = YES;
        }
    }

    PectinLayer destination = {dx, dy, dw, dh};
    if (gotQuad) destination = quad;
    else if (src) {
        PectinSource source = {src->_width, src->_height, src->_pixelFormat, origX, origY, gotOrigin,
                               isOffscreen, _hasScissor || _hasVp};
        destination = pectin_place_layer(source, canvasWidth, canvasHeight, destination);
    }
    dx = destination.x;
    dy = destination.y;
    dw = destination.width;
    dh = destination.height;

    PECTIN_SHELL_LOG("draw fn=%.18s dst=%lux%lu(p%lu,io=%p) src=%lux%lu(p%lu,nz=%lu,%s) r=(%lu,%lu,%lu,%lu)",
                   fn ? fn : "-", (unsigned long)_colorTex->_width, (unsigned long)_colorTex->_height,
                   (unsigned long)_colorTex->_pixelFormat, _colorTex->_iosurface,
                   src ? (unsigned long)src->_width : 0UL, src ? (unsigned long)src->_height : 0UL,
                   src ? (unsigned long)src->_pixelFormat : 0UL, (unsigned long)srcNz, via,
                   (unsigned long)dx, (unsigned long)dy, (unsigned long)dw, (unsigned long)dh);
    if (gIsWindowServer) {
        PECTIN_TRACE("%s c=%lu fn=%.18s dst=%lux%lu src=%lux%lu(p%lu,nz=%lu,%s) m=0x%x vb=0x%x fb=0x%x r=(%lu,%lu,%lu,%lu) q=%u o=%u",
                    isIndexed ? "drawIdx" : "drawPri", (unsigned long)cnt, fn ? fn : "-",
                    (unsigned long)_colorTex->_width, (unsigned long)_colorTex->_height,
                    src ? (unsigned long)src->_width : 0UL, src ? (unsigned long)src->_height : 0UL,
                    src ? (unsigned long)src->_pixelFormat : 0UL, (unsigned long)srcNz, via,
                    ftexMask, vbm, fbm,
                    (unsigned long)dx, (unsigned long)dy, (unsigned long)dw, (unsigned long)dh,
                    gotQuad ? 1u : 0u, gotOrigin ? 1u : 0u);
        PECTIN_FRAME_APPEND("frame=%d fn=%.24s dst=%lux%lu src=%lux%lu rect=(%lu,%lu,%lu,%lu) clip=[%lu,%lu..%lu,%lu)\n",
                            gPectinPresentSeq + 1, fn, (unsigned long)canvasWidth, (unsigned long)canvasHeight,
                            src ? (unsigned long)src->_width : 0UL, src ? (unsigned long)src->_height : 0UL,
                            (unsigned long)dx, (unsigned long)dy, (unsigned long)dw, (unsigned long)dh,
                            (unsigned long)clipX0, (unsigned long)clipY0, (unsigned long)clipX1, (unsigned long)clipY1);
    }

    const PectinDesktopLayer layer = {
        .target = texture_bitmap(_colorTex), .source = src ? texture_bitmap(src) : (PectinBitmap){0},
        .area = destination, .x = origX, .y = origY, .samples = srcNz, .bound = src != nil,
        .surface = src && src->_iosurface, .origin = gotOrigin, .quad = gotQuad, .shader = fn,
    };
    const PectinLayerAction action = pectin_desktop_action(layer);
    if (action == PECTIN_IMAGE_LAYER) {
        const PectinBitmap target = layer.target;
        const PectinClip clip = {clipX0, clipY0, clipX1, clipY1};
        PectinDesktopPass batch = {&gDev.hwCtx, _wsHwPassActive, 0};
        PectinDesktopInput input;
        bool queued = false;
        static int sWsNoHw = -1;
        if (__atomic_load_n(&sWsNoHw, __ATOMIC_RELAXED) < 0)
            __atomic_store_n(&sWsNoHw, getenv("PECTIN_WS_NO_HW") != NULL, __ATOMIC_RELAXED);
        if (batch.engine->initialized && !__atomic_load_n(&sWsNoHw, __ATOMIC_RELAXED) &&
            pectin_desktop_input(&input, layer.source, texture_coverage(src), target, destination)) {
            const uint32_t targetAddress = pectin_tex_ensure_gpu_va(_colorTex);
            const uint32_t sourceAddress = pectin_tex_ensure_gpu_va(src);
            queued = pectin_desktop_draw(&batch, target, targetAddress, _colorTex->_boHandle,
                                          &input, sourceAddress, src->_boHandle, destination, clip);
        }
        // Finish queued work before a CPU write to the same surface.
        if (!queued) pectin_desktop_flush(&batch);
        _wsHwPassActive = batch.active;
        if (_cb) _cb->_gpuDurationSec += batch.elapsed / 1e6;
        if (!queued) composite_texture(target, src, destination, clip, true);
    } else if (action == PECTIN_FILL_LAYER) {
        uint32_t fillBgra = 0xFF000000u;
        if (fragment.first.base && fragment.first.bytes >= 16) (void)pectin_layer_color(fragment.first, &fillBgra);
        NSUInteger fx0 = dx > clipX0 ? dx : clipX0;
        NSUInteger fy0 = dy > clipY0 ? dy : clipY0;
        NSUInteger fx1 = (dx + dw) < clipX1 ? (dx + dw) : clipX1;
        NSUInteger fy1 = (dy + dh) < clipY1 ? (dy + dh) : clipY1;
        if (fx0 < fx1 && fy0 < fy1) {
            if (_wsHwPassActive && gDev.hwCtx.pass.active) {
                float fr = (float)((fillBgra >> 16) & 0xffu) / 255.0f;
                float fg = (float)((fillBgra >> 8) & 0xffu) / 255.0f;
                float fb = (float)(fillBgra & 0xffu) / 255.0f;
                float fa = (float)((fillBgra >> 24) & 0xffu) / 255.0f;
                pectin_clip(&gDev.hwCtx, (uint32_t)fx0, (uint32_t)fy0,
                                     (uint32_t)(fx1 - fx0), (uint32_t)(fy1 - fy0));
                const PectinQuad quad = {fx0, fy0, fx1 - fx0, fy1 - fy0, 0, 0, 1, 1, fr, fg, fb, fa};
                pectin_draw_quad(&gDev.hwCtx, PECTIN_QUAD_SOLID, quad, (PectinBindings){0}, 0, 0);
            } else {
                fill_texture(_colorTex, fx0, fy0, fx1 - fx0, fy1 - fy0, fillBgra, NO);
            }
        }
    }
    if (srcRetained && src) [src release];
}

- (void)drawPrimitives:(NSUInteger)primType vertexStart:(NSUInteger)vstart vertexCount:(NSUInteger)vcount {
    if (!_colorTex || !_colorTex->_contents) return;
    if (gIsWindowServer && [self _rvDraw:primType start:vstart count:vcount indexed:NO indexBuf:nil indexOffset:0 indexType:0 baseVertex:0]) return;
    int W = (int)_colorTex->_width, H = (int)_colorTex->_height;
    int stridePx = (int)(_colorTex->_pitch >> 2);
    uint32_t *fb = (uint32_t *)_colorTex->_contents;

    /* =========================================================================
     * REAL HARDWARE VIDEOCORE VII (V3D 7.1.7) 16-QPU RENDERING PATH
     * ========================================================================= */
    if (!gIsWindowServer && _hwPassActive && gDev.hwCtx.pass.active) {
        if (!_vbufs[0] || !_vbufs[0]->_contents || vcount < 3) return;

        const PectinMeshSource mesh = pectin_mesh_source(self);
        if (mesh.input.has_uv && _vbufs[0]->_gpuVa) {
            /* Zero-copy VBO directly from MTLBuffer GPU VA! */
            if (mesh.image) {
                if (_vbufs[0]->_boHandle) pectin_reference(&gDev.hwCtx, _vbufs[0]->_boHandle);
                pectin_draw(&gDev.hwCtx, (PectinDraw){
                    .pipe = PECTIN_MESH_SAMPLER, .layout = &pectin_mesh,
                    .vertex = _vbufs[0]->_gpuVa + (uint32_t)_voffs[0],
                    .first = (uint32_t)vstart, .count = (uint32_t)vcount, .limit = (uint32_t)(vstart + vcount),
                    .bindings = { (const uint32_t *)&mesh.input.constants, { mesh.image, mesh.sampler } },
                    .cull = !!_cullBack, .depth = true, .write_depth = true,
                });
            } else {
                pectin_reference(&gDev.hwCtx, _vbufs[0]->_boHandle);
                pectin_draw_mesh(&gDev.hwCtx, _vbufs[0]->_gpuVa + (uint32_t)_voffs[0],
                                 (uint32_t)vstart, (uint32_t)vcount, &mesh.input.constants, mesh.linear, mesh.handle, !!_cullBack);
            }
            return;
        }
        const PectinSpan vertices = { _vbufs[0]->_contents, _vbufs[0]->_length, _voffs[0] };
        uint32_t address;
        const PectinStage stage = pectin_stage_mesh(&gDev.hwCtx, vertices, mesh.input.has_uv, vstart, vcount, (PectinSpan){0}, 0, &address);
        if (stage == PECTIN_INVALID_MESH) return;
        if (stage == PECTIN_STAGED) {
            pectin_draw_mesh(&gDev.hwCtx, address, 0, (uint32_t)vcount, &mesh.input.constants, mesh.linear, mesh.handle, !!_cullBack);
            return;
        }
    }

    /* WindowServer / CoreAnimation / UI 2D compositor path */
    if (gIsWindowServer || !gDev.useHwBo) {
        [self _pectinComposite2D:NO count:vcount];
        return;
    }

    if (!_vbufs[0] || !_vbufs[0]->_contents) return;
    if (!_colorTex->_depthBuf) {
        _colorTex->_depthBuf = (float *)malloc((size_t)W * (size_t)H * sizeof(float));
        if (!_colorTex->_depthBuf) return;
        for (int i = 0; i < W * H; ++i) _colorTex->_depthBuf[i] = 1e9f;
    }

    const PectinLighting *u = _vertexData[1].length ? (const PectinLighting *)pectin_inline_bytes(&_vertexData[1]) :
        (_vbufs[1] ? (const PectinLighting *)((const uint8_t *)_vbufs[1]->_contents + _voffs[1]) : NULL);
    PectinLighting ident;
    if (!u) {
        memset(&ident, 0, sizeof(ident));
        ident.mvp[0] = ident.mvp[5] = ident.mvp[10] = ident.mvp[15] = 1.0f;
        ident.lightDir[1] = 1.0f; ident.lightDir[3] = 0.35f;
        u = &ident;
    }

    const PectinVertex *verts = (const PectinVertex *)((const uint8_t *)_vbufs[0]->_contents + _voffs[0]);
    for (NSUInteger i = vstart; i + 2 < vstart + vcount; i += 3) {
        pectin_triangle((PectinCanvas){fb, _colorTex->_depthBuf, W, H, stridePx}, verts + i, u, _cullBack);
    }
}
- (void)drawPrimitives:(NSUInteger)primType vertexStart:(NSUInteger)vstart vertexCount:(NSUInteger)vcount instanceCount:(NSUInteger)icount {
    (void)icount; [self drawPrimitives:primType vertexStart:vstart vertexCount:vcount];
}
- (void)drawPrimitives:(NSUInteger)primType vertexStart:(NSUInteger)vstart vertexCount:(NSUInteger)vcount instanceCount:(NSUInteger)icount baseInstance:(NSUInteger)bi {
    (void)icount; (void)bi; [self drawPrimitives:primType vertexStart:vstart vertexCount:vcount];
}
- (void)drawIndexedPrimitives:(NSUInteger)pt indexCount:(NSUInteger)ic indexType:(NSUInteger)it indexBuffer:(id)ib indexBufferOffset:(NSUInteger)ibo {
    if (gIsWindowServer && [self _rvDraw:pt start:0 count:ic indexed:YES indexBuf:ib indexOffset:ibo indexType:it baseVertex:0]) return;
    if (!gIsWindowServer && _hwPassActive && gDev.hwCtx.pass.active && _vbufs[0] && _vbufs[0]->_contents &&
        pectin_is_cls(ib, "PectinV3DBuffer") && ic >= 3) {
        PectinV3DBuffer *idxBuf = (PectinV3DBuffer *)ib;
        if (rv_buf_cpu(idxBuf) && ibo < idxBuf->_length) {
            const PectinMeshSource mesh = pectin_mesh_source(self);
            /* Zero-copy Hardware INDEX_BUFFER_SETUP + INDEXED_PRIM_LIST with VCM post-transform vertex cache! */
            if (mesh.input.has_uv && _vbufs[0]->_gpuVa && idxBuf->_gpuVa) {
                if (_vbufs[0]->_boHandle) pectin_reference(&gDev.hwCtx, _vbufs[0]->_boHandle);
                if (idxBuf->_boHandle) pectin_reference(&gDev.hwCtx, idxBuf->_boHandle);
                if (mesh.handle) pectin_reference(&gDev.hwCtx, mesh.handle);
                uint32_t vRem = (_vbufs[0]->_length > _voffs[0]) ? (uint32_t)(_vbufs[0]->_length - _voffs[0]) : 0u;
                uint32_t maxIdx = vRem / (uint32_t)sizeof(PectinMeshVertex);
                if (!maxIdx) maxIdx = 65535u;
                int pipeId = mesh.image ? PECTIN_MESH_SAMPLER : (mesh.linear ? PECTIN_MESH_TEXTURE : PECTIN_MESH_LIT);
                uint32_t ssbo0 = mesh.image ? mesh.image : mesh.linear;
                uint32_t ssbo1 = mesh.image ? mesh.sampler : 0u;
                pectin_draw(&gDev.hwCtx, (PectinDraw){
                    .pipe = pipeId, .layout = &pectin_mesh,
                    .vertex = _vbufs[0]->_gpuVa + (uint32_t)_voffs[0], .limit = maxIdx,
                    .index = idxBuf->_gpuVa + (uint32_t)ibo, .index_bytes = (uint32_t)(idxBuf->_length - ibo),
                    .index_width = it == 1 ? 4u : 2u, .count = (uint32_t)ic,
                    .bindings = { (const uint32_t *)&mesh.input.constants, { ssbo0, ssbo1 } },
                    .cull = !!_cullBack, .depth = true, .write_depth = true,
                });
                return;
            }
            const PectinSpan vertices = { _vbufs[0]->_contents, _vbufs[0]->_length, _voffs[0] };
            const PectinSpan indices = { idxBuf->_contents, idxBuf->_length, ibo };
            uint32_t address;
            const PectinStage stage = pectin_stage_mesh(&gDev.hwCtx, vertices, mesh.input.has_uv, 0, ic, indices, it == 1 ? 4 : 2, &address);
            if (stage == PECTIN_INVALID_MESH) return;
            if (stage == PECTIN_STAGED) {
                pectin_draw_mesh(&gDev.hwCtx, address, 0, (uint32_t)ic, &mesh.input.constants, mesh.linear, mesh.handle, !!_cullBack);
                return;
            }
        }
    }
    [self _pectinComposite2D:YES count:ic];
}
- (void)drawIndexedPrimitives:(NSUInteger)pt indexCount:(NSUInteger)ic indexType:(NSUInteger)it indexBuffer:(id)ib indexBufferOffset:(NSUInteger)ibo instanceCount:(NSUInteger)inst {
    (void)inst;
    if (gIsWindowServer && [self _rvDraw:pt start:0 count:ic indexed:YES indexBuf:ib indexOffset:ibo indexType:it baseVertex:0]) return;
    if (!gIsWindowServer && _hwPassActive && gDev.hwCtx.pass.active) {
        [self drawIndexedPrimitives:pt indexCount:ic indexType:it indexBuffer:ib indexBufferOffset:ibo];
        return;
    }
    [self _pectinComposite2D:YES count:ic];
}
- (void)drawIndexedPrimitives:(NSUInteger)pt indexCount:(NSUInteger)ic indexType:(NSUInteger)it indexBuffer:(id)ib indexBufferOffset:(NSUInteger)ibo instanceCount:(NSUInteger)inst baseVertex:(NSInteger)bv baseInstance:(NSUInteger)bi {
    (void)inst; (void)bi;
    if (gIsWindowServer && [self _rvDraw:pt start:0 count:ic indexed:YES indexBuf:ib indexOffset:ibo indexType:it baseVertex:bv]) return;
    if (!gIsWindowServer && _hwPassActive && gDev.hwCtx.pass.active) {
        [self drawIndexedPrimitives:pt indexCount:ic indexType:it indexBuffer:ib indexBufferOffset:ibo];
        return;
    }
    [self _pectinComposite2D:YES count:ic];
}
- (void)setLabel:(NSString *)lbl { (void)lbl; }
- (NSString *)label { return nil; }
- (void)setScissorRects:(const MTLScissorRect *)r count:(NSUInteger)c { if (r && c) { _scissor = r[0]; _hasScissor = YES; } }
- (void)setViewports:(const MTLViewport *)v count:(NSUInteger)c { if (v && c) { _vp = v[0]; _hasVp = YES; } }
- (void)setBlendColorRed:(float)r green:(float)g blue:(float)b alpha:(float)a { (void)r; (void)g; (void)b; (void)a; }
- (void)setDepthBias:(float)db slopeScale:(float)ss clamp:(float)cl { (void)db; (void)ss; (void)cl; }
- (void)setTriangleFillMode:(NSUInteger)m { (void)m; }
- (void)setDepthClipMode:(NSUInteger)m { (void)m; }
- (void)setStencilReferenceValue:(uint32_t)v { (void)v; }
- (void)setStencilFrontReferenceValue:(uint32_t)f backReferenceValue:(uint32_t)b { (void)f; (void)b; }
- (void)setVertexBuffers:(const id *)b offsets:(const NSUInteger *)o withRange:(NSRange)r {
    for (NSUInteger i = 0; i < r.length; ++i) [self setVertexBuffer:(b ? b[i] : nil) offset:(o ? o[i] : 0) atIndex:r.location + i];
}
- (void)setFragmentBuffers:(const id *)b offsets:(const NSUInteger *)o withRange:(NSRange)r {
    for (NSUInteger i = 0; i < r.length; ++i) [self setFragmentBuffer:(b ? b[i] : nil) offset:(o ? o[i] : 0) atIndex:r.location + i];
}
- (void)setFragmentSamplerStates:(const id *)s withRange:(NSRange)r {
    for (NSUInteger i = 0; i < r.length; ++i) [self setFragmentSamplerState:(s ? s[i] : nil) atIndex:r.location + i];
}
- (void)setVertexSamplerState:(id)s atIndex:(NSUInteger)idx { (void)s; (void)idx; }
- (void)setVertexSamplerStates:(const id *)s withRange:(NSRange)r { (void)s; (void)r; }
- (void)useHeap:(id)h { (void)h; }
- (void)useHeap:(id)h stages:(NSUInteger)st { (void)h; (void)st; }
- (void)pushDebugGroup:(NSString *)s { (void)s; }
- (void)popDebugGroup { }
- (void)insertDebugSignpost:(NSString *)s { (void)s; }
- (void)endEncoding {
    rv_ws_air_pass_end(self);   /* WindowServer's AIR draws */
    /* Only kick async early for offscreen passes; leave display-surface passes open so consecutive
     * load=1 encoders targeting the 1920x1080 display surface merge into ONE V3D tile pass! */
    int isDisplay = (_colorTex && pectin_present_rank_size(_colorTex) > 0);
    int mfwsPending = isDisplay ? 1 : mfws_submit_async();
    PECTIN_TRACE("endEnc tex=%p bo=%u hw=%d wsHw=%d", _colorTex, _colorTex ? _colorTex->_boHandle : 0u, (int)_hwPassActive, (int)_wsHwPassActive);
    if ((_hwPassActive || _wsHwPassActive) && gDev.hwCtx.pass.active) {
        mfws_flush();
        uint64_t hwUs = 0;
        if (pectin_end_pass(&gDev.hwCtx, &hwUs) && _cb) {
            _cb->_gpuDurationSec += (double)hwUs / 1e6;
        }
        _hwPassActive = NO;
        _wsHwPassActive = NO;
        return;
    }
    if (!mfwsPending && _cpuWrote && _colorTex && _cb && _colorTex->_boHandle) {
        uint64_t sh = _colorTex->_boHandle;
        IOConnectCallScalarMethod(_cb->_conn, 7, &sh, 1, NULL, NULL);
    }
}
@end

/* ------------------------------------------------------------------------------------------
 * Application render encoder: draws with AIR render pipelines (mfrp). The pass is one V3D
 * render job unless a barrier or capacity limit splits it. Draws are encoded
 * as they come and the job runs at endEncoding, in encoding order with the command buffer's
 * compute and blit work (which also runs as it is encoded).
 * ------------------------------------------------------------------------------------------ */
@interface PectinV3DAppRenderEncoder : NSObject {
@public
    PectinV3DCommandBuffer *_cb;
    PectinV3DDevice *_device;
    struct mfrp_pass *_pass;
    struct mfrp_draw_state _st;
    BOOL _fragmentConfig;
    uint32_t _blocks[2];   /* bit i: _blockTexs[stage][i] is set and its blocks are bound */
    uint8_t *_bytes[2][MFCS_MAX_BUFFERS];
    NSUInteger _bytesCap[2][MFCS_MAX_BUFFERS];
    id *_keep;
    NSUInteger _nkeep, _capKeep;
    uint32_t _rtW, _rtH;
    PectinV3DBuffer *_visBuf;   /* visibilityResultBuffer (kept by rvKeep:) */
    uint32_t _draws;
    BOOL _failed, _ended;
    NSString *_label;
    struct rv_mirror_set _mir; /* mirrored buffers the pass uses */
    struct rv_used_set _used;
    PectinV3DBuffer *_bufs[2][MFCS_MAX_BUFFERS];   /* the bound buffers (kept by rvKeep:) */
    PectinV3DTexture *_blockTexs[2][MFCS_MAX_TEXTURES];   /* bound with their blocks (kept by rvKeep:), see rvTexels */
    PectinV3DTexture *_colorTexs[MFRP_MAX_RTS];
    PectinV3DTexture *_zsTexs[2];
    PectinV3DTexture *_resolveTexs[MFRP_MAX_RTS];   /* 4x: the resolve textures (kept by rvKeep:) */
    /* the attachments whose format the tile buffer cannot average: kernel pectin_resolve does it after the pass */
    uint8_t _shaderResolvable, _shaderResolve;
    NSUInteger _resolveLvl[MFRP_MAX_RTS], _resolveImg[MFRP_MAX_RTS];
    /* tile render pipelines: the pass (continued after -dispatchThreadsPerTile:), its colour
     * attachments' mipmap levels, tile size (0: 32), bound tile pipeline (kept by rvKeep:) and
     * the tile function's bindings */
    struct mfrp_pass_desc _pd;
    NSUInteger _colorLvl[MFRP_MAX_RTS];
    NSUInteger _colorImg[MFRP_MAX_RTS];   /* attachment slice / depth plane */
    uint32_t _tileW, _tileH;
    PectinV3DRenderPipelineState *_tilePso;
    PectinV3DComputeCommandEncoder *_tileCE;
}
- (void)rvResetDrawState;
@end

static void rv_app_tex(struct mfcs_texture *mt, id obj, struct rv_mirror_set *mir) {
    memset(mt, 0, sizeof(*mt));
    if (!obj || !pectin_is_cls(obj, "PectinV3DTexture")) return;
    PectinV3DTexture *t = (PectinV3DTexture *)obj;
    if (t->_rvDecoded) t = t->_rvDecoded;
    if (t->_parentBuf) {
        uint32_t bh = 0, bva = 0;
        if (rv_buf_gpu(t->_parentBuf, &bh, &bva)) rv_mirror_note(mir, t->_parentBuf);
        mt->handle = bh;
        mt->va = bva;
        mt->offset = (uint32_t)(t->_parentBufOff + t->_rvViewBaseOff);
    } else {
        (void)pectin_tex_ensure_gpu_va(t); /* IOSurface: imported into the GPU address space */
        mt->handle = t->_boHandle;
        mt->va = t->_gpuVa;
        if (t->_iosurface && IOSurfaceGetBaseAddress(t->_iosurface))
            mt->offset = (uint32_t)((uint8_t *)t->_contents - (uint8_t *)IOSurfaceGetBaseAddress(t->_iosurface));
        else
            mt->offset = (uint32_t)t->_rvViewBaseOff;
    }
    if (!mt->va) mt->handle = 0;
    mt->width = (uint32_t)t->_width;
    mt->height = (uint32_t)t->_height;
    mt->pitch = (uint32_t)t->_pitch;
    mt->pixel_format = (uint32_t)t->_pixelFormat;
    mt->surface_id = rv_ws_surface_id(t);
    mt->swizzle = t->_rvSwizzle;   /* reads and samples only (mfcs); attachments ignore it */
    mt->kind = t->_rvKind;         /* RV_TEX_* = MFCS_TEX_* */
    mt->layers = (uint32_t)rv_tex_imgs(t, 0);
    if (!t->_parentBuf) {
        mt->gen = rv_tex_gen(t);
        mt->owned_bo = rv_owned_texture(t);
        mt->gpu_clean = (uint8_t)rv_tex_is_gpu_clean(t);
        mt->no_post_sync = gIsWindowServer ? 1 : 0;
    }
    /* a mipmapped texture's levels live in its own BO after level 0 */
    if (t->_rvLevels > 1 && !t->_parentBuf && !t->_iosurface && t->_boHandle) {
        mt->levels = (uint32_t)t->_rvLevels;
        mt->level_offset[0] = mt->offset;
        mt->level_pitch[0] = mt->pitch;
        for (NSUInteger l = 1; l < t->_rvLevels && l < RV_MAX_LEVELS; ++l) {
            mt->level_offset[l] = mt->offset + (uint32_t)t->_rvLvlOff[l];
            mt->level_pitch[l] = (uint32_t)t->_rvLvlPitch[l];
        }
    }
}

/* Attachment setup needs the full image pitch for locating stencil. */
static void rv_app_shader_tex(struct mfcs_texture *mt, id obj, struct rv_mirror_set *mir) {
    rv_app_tex(mt, obj, mir);
    if (mt->handle) rv_bind_zs_plane(mt, (PectinV3DTexture *)obj);
}

/* Only an owned 2D allocation has a complete write history. Both Metal
 * encoders snapshot its previous layout before the store and publish the
 * reserved version only after submission succeeds. The pass checks that
 * a single level was actually stored before retaining other levels. */
static int rv_end_color_pass(struct mfrp_pass *pass, PectinV3DTexture *root,
                             uint64_t *stored, uint64_t *us, char *err, size_t errSize) {
    struct mfcs_texture chain;
    const BOOL mip = root && root->_rvLevels > 1 && root->_rvKind == RV_TEX_2D &&
                     !root->_iosurface && !root->_parentBuf && root->_boHandle;
    if (mip) rv_app_tex(&chain, root, NULL);
    *stored = root ? ++gPectinTexGen : 0;
    return mfrp_pass_end_mip(pass, mip ? &chain : NULL, *stored, us, err, errSize);
}

static void rv_app_sampler(struct mfcs_sampler *ms, id so) {
    memset(ms, 0, sizeof(*ms));
    if (!so || !pectin_is_cls(so, "PectinV3DSamplerState")) return;
    PectinV3DSamplerState *ss = (PectinV3DSamplerState *)so;
    ms->valid = 1;
    ms->min_linear = ss->_rvMinLinear;
    ms->mag_linear = ss->_rvMagLinear;
    ms->addr_s = ss->_rvAddrS;
    ms->addr_t = ss->_rvAddrT;
    ms->normalized = (uint8_t)ss->_rvNormalized;
    ms->border = ss->_rvBorder;
    ms->mip = ss->_rvMip;
    ms->addr_r = ss->_rvAddrR;
    ms->compare = ss->_rvCompare;
    ms->lod_clamp = 1;
    ms->lod_min = ss->_rvLodMin;
    ms->lod_max = ss->_rvLodMax;
    ms->max_aniso = ss->_rvAniso;
}
/* the encoders' lodMinClamp:lodMaxClamp: setters replace the sampler's clamps (Apple's GPU,
 * r2u/lod.m: a 1.5-2.5 sampler bound with 0.25-1.25 samples LODs 0.25-1.25) */
static void rv_app_sampler_lod(struct mfcs_sampler *ms, id so, float lo, float hi) {
    rv_app_sampler(ms, so);
    if (!ms->valid) return;
    ms->lod_min = lo;
    ms->lod_max = hi;
}

/* the memory of image 'aimg' (array slice / cube face / 3D depth plane) of level 'lvl' of 't' as
 * an attachment: mt (rv_app_tex) with that image's offset, size and pitch. NULL, else why not */
static const char *rv_app_att_image(struct mfcs_texture *mt, PectinV3DTexture *t, NSUInteger lvl, NSUInteger aslice,
                                    NSUInteger aplane, const char *what, struct rv_mirror_set *mir) {
    static char sWhy[120];
    /* an array slice / cube face, or a 3D texture's depth plane: that image of the level */
    if (t->_rvKind == RV_TEX_3D ? aslice != 0 : aplane != 0) {
        snprintf(sWhy, sizeof(sWhy), "%s %s", what, t->_rvKind == RV_TEX_3D ? "slice of a 3D texture"
                                                                              : "depth plane of a texture that is not 3D");
        return sWhy;
    }
    const NSUInteger aimg = t->_rvKind == RV_TEX_3D ? aplane : aslice;
    if (aimg >= rv_tex_imgs(t, lvl)) {
        snprintf(sWhy, sizeof(sWhy), "%s slice/depth plane out of range", what);
        return sWhy;
    }
    rv_app_tex(mt, t, mir);
    if (lvl > 0) {
        uint8_t *lp = NULL; NSUInteger lpitch = 0, lw = 0, lh = 0;
        if (!pectin_tex_level(t, lvl, &lp, &lpitch, &lw, &lh)) {
            snprintf(sWhy, sizeof(sWhy), "%s mipmap level out of range", what);
            return sWhy;
        }
        mt->offset += (uint32_t)t->_rvLvlOff[lvl];
        mt->width = (uint32_t)lw;
        mt->height = (uint32_t)lh;
        mt->pitch = (uint32_t)lpitch;
    }
    mt->offset += (uint32_t)(aimg * mt->pitch * mt->height);
    return NULL;
}
/* colour / depth / stencil attachment of a render pass descriptor; *samples: its texture's
 * sample count (0: no texture). layers > 1: a layered pass (renderTargetArrayLength) - the
 * attachment's slices (cube faces, 3D depth planes) from its slice on, one per layer */
static const char *rv_app_attachment(struct mfrp_attachment *ma, id att, BOOL color, struct rv_mirror_set *mir,
                                     uint32_t *samples, NSUInteger layers) {
    memset(ma, 0, sizeof(*ma));
    *samples = 0;
    id tex = rv_msg_o(att, @selector(texture));
    if (!tex) return NULL;
    if (!pectin_is_cls(tex, "PectinV3DTexture")) return "attachment texture is not a V3D texture";
    const NSUInteger lvl = rv_msg_u(att, @selector(level), 0);
    const NSUInteger aslice = rv_msg_u(att, @selector(slice), 0), aplane = rv_msg_u(att, @selector(depthPlane), 0);
    PectinV3DTexture *t = (PectinV3DTexture *)tex;
    const BOOL ms = t->_rvKind == RV_TEX_2D_MS;
    *samples = ms ? 4u : 1u;
    id rtex = rv_msg_o(att, @selector(resolveTexture));
    const NSUInteger store = rv_msg_u(att, @selector(storeAction), 1);
    if (rtex && !color)
        return "depth/stencil multisample resolve is unsupported";
    if (rtex && !ms) return "a resolve texture for a single-sampled attachment";
    if (rtex) {
        /* MTLStoreActionMultisampleResolve / StoreAndMultisampleResolve, or Unknown (set later) */
        if (!pectin_is_cls(rtex, "PectinV3DTexture")) return "resolve texture is not a V3D texture";
        PectinV3DTexture *r = (PectinV3DTexture *)rtex;
        if (r->_rvKind == RV_TEX_2D_MS) return "a 4x resolve texture";
        if (r->_pixelFormat != t->_pixelFormat) return "a resolve texture of another pixel format";
        struct mfcs_texture rt;
        const char *why = rv_app_att_image(&rt, r, rv_msg_u(att, @selector(resolveLevel), 0),
                                           rv_msg_u(att, @selector(resolveSlice), 0),
                                           rv_msg_u(att, @selector(resolveDepthPlane), 0), "resolve", mir);
        if (why) return why;
        if (rt.width < t->_width || rt.height < t->_height) return "resolve texture level smaller than the attachment";
        ma->resolve_handle = rt.handle;
        ma->resolve_va = rt.va;
        ma->resolve_offset = rt.offset;
        ma->resolve_pitch = rt.pitch;
        ma->resolve_gpu_clean = rt.gpu_clean;
        ma->resolve_no_post_sync = rt.no_post_sync;
        ma->resolve = (store == 2 || store == 3 || store == 4) ? 1 : 0;
    } else if (store == 2 || store == 3) {
        return "multisample resolve store action without a resolve texture";
    }
    struct mfcs_texture mt;
    const char *why = rv_app_att_image(&mt, t, lvl, aslice, aplane, "attachment", mir);
    if (why) return why;
    if (layers > 1) {
        /* the level's images follow each other (rv_app_att_image) */
        const NSUInteger aimg = t->_rvKind == RV_TEX_3D ? aplane : aslice;
        if (aimg + layers > rv_tex_imgs(t, lvl))
            return "renderTargetArrayLength runs past the attachment texture's slices";
        ma->layer_stride = mt.pitch * mt.height;
    }
    ma->pixel_format = (uint32_t)t->_pixelFormat;
    ma->handle = mt.handle;
    ma->va = mt.va;
    ma->offset = mt.offset;
    ma->width = mt.width;
    ma->height = mt.height;
    ma->pitch = mt.pitch;
    ma->gpu_clean = mt.gpu_clean;
    ma->no_post_sync = mt.no_post_sync;
    ma->load = (uint8_t)rv_msg_u(att, @selector(loadAction), 0);
    if (color) {
        /* storing is a valid "don't care"; only memoryless targets have nowhere to go. 4x: the
         * samples are stored for Store / StoreAndMultisampleResolve / Unknown (until
         * setColorStoreAction:atIndex: says) - not for a resolve only or don't care, four times
         * the memory traffic of the pixels */
        ma->store = ms ? (store == 1 || store == 3 || store == 4 ? 1 : 0) : 1;
        MTLClearColor cc = rv_msg_cc(att, @selector(clearColor));
        ma->clear[0] = cc.red; ma->clear[1] = cc.green; ma->clear[2] = cc.blue; ma->clear[3] = cc.alpha;
    } else {
        /* Unknown reserves backing now so the encoder can request Store later. */
        ma->store = store == 1 || store == 4;
        /* UIF S8 stencil needs a texture the driver allocated */
        if ((ma->pixel_format == 260 || ma->pixel_format == 253) && (ma->load == 1 || ma->store)) {
            PectinV3DTexture *root = rv_tex_root(t);
            if (root->_parentBuf || root->_iosurface || root->_pixelFormat != ma->pixel_format)
                return ma->pixel_format == 260 ? "combined depth/stencil requires a native texture allocation"
                                               : "a loaded or stored Stencil8 attachment requires a native "
                                                 "texture allocation";
        }
        ma->clear[0] = rv_msg_d(att, @selector(clearDepth), 1.0);
        ma->clear[1] = (double)rv_msg_u(att, @selector(clearStencil), 0);
    }
    return NULL;
}

@implementation PectinV3DAppRenderEncoder
PECTIN_APP_FALLBACK("render command encoder")
- (void)rvUnsupported:(const char *)m { [self rvFail:m]; }
- (void)rvFail:(const char *)m {
    if (!_cb->_rvErr[0]) snprintf(_cb->_rvErr, sizeof(_cb->_rvErr), "%s", m);
    _failed = YES;
    static int sLogs = 0;
    if (sLogs < 40) { ++sLogs; char b[420]; snprintf(b, sizeof(b), "render encoder: %s", m); pectin_public_log(b); }
}
- (void)rvKeep:(id)o {
    if (!o) return;
    if (_nkeep == _capKeep) {
        NSUInteger cap = _capKeep ? _capKeep * 2 : 64;
        id *k = realloc(_keep, cap * sizeof(id));
        if (!k) return;
        _keep = k; _capKeep = cap;
    }
    _keep[_nkeep++] = [o retain];
}
- (instancetype)initWithCommandBuffer:(PectinV3DCommandBuffer *)cb device:(PectinV3DDevice *)dev
                           descriptor:(id)desc {
    if (!(self = [super init])) return nil;
    _cb = cb;
    _device = dev;
    _st.depth_compare = 7;
    _st.flip_point_coord = rv_msg_u(desc, @selector(pointCoordYFlipEnabled), 0) ? 1 : 0;   /* OpenGL */
    for (int f = 0; f < 2; ++f) {
        struct mfrp_stencil_face *sf = f ? &_st.stencil_back : &_st.stencil_front;
        sf->compare = 7; sf->read_mask = 0xff; sf->write_mask = 0xff;
    }
    struct mfrp_pass_desc pd;
    memset(&pd, 0, sizeof(pd));
    const char *bad = NULL;
    id atts = rv_msg_o(desc, @selector(colorAttachments));
    uint32_t w = 0, h = 0;
    /* the attachments' sample count (Metal: all the same): 4 - V3D's 4x tile buffer */
    uint32_t samples = 0, asamples = 0;
    /* layered rendering: the vertex function's [[render_target_array_index]] picks one of
     * 'layers' slices of every attachment (a geometry shader hands the layer to V3D's binner,
     * which keeps tile lists per layer) */
    const NSUInteger layers = rv_msg_u(desc, @selector(renderTargetArrayLength), 0);
    pd.layers = layers > 1 ? (uint32_t)layers : 0;
    for (unsigned i = 0; i < MFRP_MAX_RTS && atts && !bad; ++i) {
        id a = [atts objectAtIndexedSubscript:i];
        if (!a) continue;
        bad = rv_app_attachment(&pd.color[i], a, YES, &_mir, &asamples, layers);
        if (!bad && asamples && samples && asamples != samples) bad = "attachments of different sample counts";
        if (asamples) samples = asamples;
        if (!bad && pd.color[i].resolve_handle) {
            id rt = rv_msg_o(a, @selector(resolveTexture));
            [self rvKeep:rt];
            _resolveTexs[i] = (PectinV3DTexture *)rt;
            if (!mfrp_format_resolves(pd.color[i].pixel_format)) {
                _shaderResolvable |= 1u << i;
                _shaderResolve |= pd.color[i].resolve << i;
                _resolveLvl[i] = rv_msg_u(a, @selector(resolveLevel), 0);
                _resolveImg[i] = rv_msg_u(a, @selector(resolveSlice), 0);
                if (_shaderResolve && (layers > 1 || rv_msg_u(a, @selector(resolveDepthPlane), 0)))
                    bad = "a layered or 3D resolve of this pixel format is not supported";
                pd.color[i].resolve_handle = pd.color[i].resolve = 0;
                pd.color[i].store = 1;
            }
        }
        if (pd.color[i].pixel_format) {
            if (!w || pd.color[i].width < w) w = pd.color[i].width;
            if (!h || pd.color[i].height < h) h = pd.color[i].height;
            id ctex = rv_msg_o(a, @selector(texture));
            [self rvKeep:ctex];
            if (ctex && pectin_is_cls(ctex, "PectinV3DTexture"))
                _colorTexs[i] = (PectinV3DTexture *)ctex;
            _colorLvl[i] = rv_msg_u(a, @selector(level), 0);
            _colorImg[i] = rv_msg_u(a, @selector(slice), 0) + rv_msg_u(a, @selector(depthPlane), 0);
        }
    }
    id da = rv_msg_o(desc, @selector(depthAttachment)), sa = rv_msg_o(desc, @selector(stencilAttachment));
    for (int z = 0; z < 2 && !bad; ++z) {
        id za = z ? sa : da;
        if (!za) continue;
        bad = rv_app_attachment(z ? &pd.stencil : &pd.depth, za, NO, &_mir, &asamples, layers);
        if (!bad && asamples) {
            _zsTexs[z] = (PectinV3DTexture *)rv_msg_o(za, @selector(texture));
            [self rvKeep:_zsTexs[z]];
        }
        if (!bad && asamples && samples && asamples != samples) bad = "attachments of different sample counts";
        if (asamples) samples = asamples;
    }
    /* no attachments: the pass's raster sample count */
    if (!samples) samples = (uint32_t)rv_msg_u(desc, @selector(defaultRasterSampleCount), 1);
    pd.samples = samples > 1 ? samples : 1;
    for (int z = 0; z < 2 && !bad; ++z) {
        const struct mfrp_attachment *ma = z ? &pd.stencil : &pd.depth;
        if (!ma->pixel_format) continue;
        if (!w || ma->width < w) w = ma->width;
        if (!h || ma->height < h) h = ma->height;
    }
    id vis = bad ? nil : rv_msg_o(desc, @selector(visibilityResultBuffer));
    if (vis && pectin_is_cls(vis, "PectinV3DBuffer")) {
        _visBuf = (PectinV3DBuffer *)vis;
        [self rvKeep:vis];
    }
    /* what the pass descriptor asks for that V3D cannot do - a rasterization rate map (variable
     * rasterization rate), custom sample positions (areProgrammableSamplePositionsSupported NO: V3D's
     * 4x positions are fixed), counter sample buffers (the device has no counter sets) */
    if (!bad && rv_msg_o(desc, @selector(rasterizationRateMap)))
        bad = "rasterizationRateMap: variable rasterization rate is not supported on V3D";
    if (!bad && [desc respondsToSelector:@selector(getSamplePositions:count:)]) {
        NSUInteger (*get)(id, SEL, void *, NSUInteger) = (NSUInteger (*)(id, SEL, void *, NSUInteger))objc_msgSend;
        static const float fixed[4][2] = { { .375f, .125f }, { .875f, .375f }, { .125f, .625f }, { .625f, .875f } };
        float asked[4][2];
        const NSUInteger n = get(desc, @selector(getSamplePositions:count:), NULL, 0);
        if (n && (n != 4 || get(desc, @selector(getSamplePositions:count:), asked, 4) != 4 || memcmp(asked, fixed, sizeof(fixed))))
            bad = "setSamplePositions:count: custom sample positions are not supported on V3D (programmable sample positions: NO)";
    }
    {
        id sba = bad ? nil : rv_msg_o(desc, @selector(sampleBufferAttachments));
        for (NSUInteger i = 0; sba && i < 4 && !bad; ++i) {
            id a = [sba objectAtIndexedSubscript:i];
            if (a && rv_msg_o(a, @selector(sampleBuffer))) bad = "sampleBufferAttachments: counter sampling is not supported on V3D";
        }
    }
    const NSUInteger rw = rv_msg_u(desc, @selector(renderTargetWidth), 0);
    const NSUInteger rh = rv_msg_u(desc, @selector(renderTargetHeight), 0);
    if (!w && rw) w = (uint32_t)rw;
    if (!h && rh) h = (uint32_t)rh;
    pd.width = w;
    pd.height = h;
    _rtW = w; _rtH = h;
    _pd = pd;
    _tileW = (uint32_t)rv_msg_u(desc, @selector(tileWidth), 0);
    _tileH = (uint32_t)rv_msg_u(desc, @selector(tileHeight), 0);
    char err[360];
    if (bad) {
        snprintf(err, sizeof(err), "render pass: %s", bad);
        [self rvFail:err];
    } else if (!w || !h) {
        [self rvFail:"render pass without attachments or size"];
    } else if (!mfcs_init(gDev.conn)) {
        [self rvFail:"render pass: V3D back end unavailable"];
    } else {
        _pass = mfrp_pass_begin(&pd, err, sizeof(err));
        if (_pass) mfrp_pass_set_prepare_split(_pass, rv_mirror_prepare_render, &_mir);
        if (_pass && _visBuf) mfrp_pass_set_visibility(_pass, rv_buf_cpu(_visBuf), _visBuf->_length,
                                                            rv_msg_u(desc, @selector(visibilityResultType), 0) == 1 /* accumulate */);
        if (!_pass) {
            char m[400];
            snprintf(m, sizeof(m), "render pass: %s", err);
            [self rvFail:m];
        }
    }
    _st.viewport[2] = w; _st.viewport[3] = h; _st.viewport[5] = 1.0;
    return self;
}
/* Each parallel sub-encoder starts with fresh draw state but shares the attachments. */
- (void)rvResetDrawState {
    const uint8_t flip = _st.flip_point_coord;
    memset(&_st, 0, sizeof(_st));
    _st.used = _used.gpu;
    _st.used_count = _used.n;
    _st.depth_compare = 7;
    _st.flip_point_coord = flip;
    for (int f = 0; f < 2; ++f) {
        struct mfrp_stencil_face *sf = f ? &_st.stencil_back : &_st.stencil_front;
        sf->compare = 7; sf->read_mask = 0xff; sf->write_mask = 0xff;
    }
    _st.viewport[2] = _rtW; _st.viewport[3] = _rtH; _st.viewport[5] = 1.0;
    _tilePso = nil;   /* (kept by rvKeep:) */
    if (_tileCE) { [_tileCE release]; _tileCE = nil; }
}
- (void)dealloc {
    if (_pass) { mfrp_pass_abort(_pass); _pass = NULL; }
    if (_tileCE) [_tileCE release];
    for (int s = 0; s < 2; ++s)
        for (int i = 0; i < MFCS_MAX_BUFFERS; ++i) free(_bytes[s][i]);
    for (NSUInteger i = 0; i < _nkeep; ++i) [_keep[i] release];
    free(_keep);
    rv_used_free(&_used);
    rv_mirror_free(&_mir);
    if (_label) [_label release];
    [super dealloc];
}
- (id)device { return _device; }
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)l { if (l) [l retain]; if (_label) [_label release]; _label = l; }
- (BOOL)conformsToProtocol:(Protocol *)aProtocol {
    const char *pn = aProtocol ? protocol_getName(aProtocol) : "";
    if (pn && (strcmp(pn, "MTLRenderCommandEncoder") == 0 || strcmp(pn, "MTLCommandEncoder") == 0)) return YES;
    return [super conformsToProtocol:aProtocol];
}
/* ---- state ---- */
- (void)setRenderPipelineState:(id)pso {
    if (!pso) { _st.pipeline = NULL; return; }
    if (pectin_is_cls(pso, "PectinV3DRenderPipelineState") && ((PectinV3DRenderPipelineState *)pso)->_rvTileCs) {
        [self rvKeep:pso];
        _tilePso = (PectinV3DRenderPipelineState *)pso;
        return;
    }
    if (!pectin_is_cls(pso, "PectinV3DRenderPipelineState") || !((PectinV3DRenderPipelineState *)pso)->_mfrp) {
        _st.pipeline = NULL;
        [self rvFail:"render pipeline state is not an application (AIR) pipeline"];
        return;
    }
    [self rvKeep:pso];
    _st.pipeline = (struct mfrp_pipeline *)((PectinV3DRenderPipelineState *)pso)->_mfrp;
    _fragmentConfig = ((PectinV3DRenderPipelineState *)pso)->_fragmentConfig;
}
- (void)setDepthStencilState:(id)dss {
    _st.depth_compare = 7; _st.depth_write = 0; _st.stencil_enabled = 0;
    if (!dss || !pectin_is_cls(dss, "PectinV3DDepthStencilState")) return;
    PectinV3DDepthStencilState *d = (PectinV3DDepthStencilState *)dss;
    _st.depth_compare = d->_depthCompare;
    _st.depth_write = d->_depthWrite ? 1 : 0;
    _st.stencil_enabled = d->_stencilEnabled;
    for (int f = 0; f < 2; ++f) {
        struct mfrp_stencil_face *sf = f ? &_st.stencil_back : &_st.stencil_front;
        sf->compare = d->_st[f][0]; sf->fail = d->_st[f][1]; sf->depth_fail = d->_st[f][2];
        sf->pass = d->_st[f][3]; sf->read_mask = d->_st[f][4]; sf->write_mask = d->_st[f][5];
    }
}
- (void)setViewport:(MTLViewport)vp {
    _st.viewport[0] = vp.originX; _st.viewport[1] = vp.originY; _st.viewport[2] = vp.width;
    _st.viewport[3] = vp.height; _st.viewport[4] = vp.znear; _st.viewport[5] = vp.zfar;
}
- (void)setViewports:(const MTLViewport *)v count:(NSUInteger)c { if (v && c) [self setViewport:v[0]]; }
- (void)setScissorRect:(MTLScissorRect)rc {
    _st.has_scissor = 1;
    _st.scissor[0] = (uint32_t)rc.x; _st.scissor[1] = (uint32_t)rc.y;
    _st.scissor[2] = (uint32_t)rc.width; _st.scissor[3] = (uint32_t)rc.height;
}
- (void)setScissorRects:(const MTLScissorRect *)r count:(NSUInteger)c { if (r && c) [self setScissorRect:r[0]]; }
- (void)setCullMode:(NSUInteger)mode { _st.cull_mode = (uint8_t)mode; }
- (void)setFrontFacingWinding:(NSUInteger)w { _st.winding = (uint8_t)w; }
- (void)setTriangleFillMode:(NSUInteger)m { _st.fill_mode = (uint8_t)m; }
/* OpenGL's settings (AppleMetalOpenGLRenderer) */
- (void)setLineWidth:(float)w { _st.line_width = w; }
- (void)setPointSize:(float)s { _st.point_size = s; }
- (void)setProvokingVertexMode:(NSUInteger)m { _st.provoking_last = m == 1; }
- (void)setPrimitiveRestartEnabled:(BOOL)on index:(NSUInteger)index {
    /* V3D restarts at the largest index of the type only */
    if (on && index != 0xffff && index != 0xffffffff) [self rvFail:"setPrimitiveRestartEnabled:index: an index other than the largest"];
    _st.restart = on ? 2 : 1;
}
- (void)setDepthClipMode:(NSUInteger)m { _st.depth_clamp = m == 1 ? 1 : 0; }
- (void)setDepthBias:(float)db slopeScale:(float)ss clamp:(float)cl {
    _st.depth_bias = db; _st.depth_slope = ss; _st.depth_bias_clamp = cl;
}
- (void)setBlendColorRed:(float)r green:(float)g blue:(float)b alpha:(float)a {
    _st.has_blend_color = 1;
    _st.blend_color[0] = r; _st.blend_color[1] = g; _st.blend_color[2] = b; _st.blend_color[3] = a;
}
- (void)setStencilReferenceValue:(uint32_t)v { _st.stencil_ref_front = _st.stencil_ref_back = v; }
- (void)setStencilFrontReferenceValue:(uint32_t)f backReferenceValue:(uint32_t)b {
    _st.stencil_ref_front = f; _st.stencil_ref_back = b;
}
- (void)setVisibilityResultMode:(NSUInteger)mode offset:(NSUInteger)off {
    _st.visibility = 0;
    if (_failed || _ended || !_pass || !mode) return;
    char err[360] = "setVisibilityResultMode: the offset is too large";
    if (off >= UINT32_MAX || !mfrp_pass_count_at(_pass, (uint32_t)off, mode == 1 /* boolean */, err, sizeof(err))) { [self rvFail:err]; return; }
    _st.visibility = (uint32_t)off + 1u;
}
/* ---- resources ---- */
static struct mfrp_stage_bindings *rv_stage(PectinV3DAppRenderEncoder *e, int s) {
    return s ? &e->_st.fs : &e->_st.vs;
}
- (void)rvSetBuffer:(id)buf offset:(NSUInteger)off index:(NSUInteger)idx stage:(int)s {
    if (idx >= MFCS_MAX_BUFFERS) return;
    struct mfcs_buffer *mb = &rv_stage(self, s)->buffers[idx];
    memset(mb, 0, sizeof(*mb));
    _bufs[s][idx] = nil;
    if (!buf || !pectin_is_cls(buf, "PectinV3DBuffer")) return;
    PectinV3DBuffer *b = (PectinV3DBuffer *)buf;
    [self rvKeep:buf];
    uint32_t bh = 0, bva = 0;
    if (!rv_buf_gpu(b, &bh, &bva)) {
        char m[160];
        snprintf(m, sizeof(m), "buffer %lu (%lu bytes) has no GPU memory", (unsigned long)idx, (unsigned long)b->_length);
        [self rvFail:m];
        return;
    }
    rv_mirror_note(&_mir, b);
    _bufs[s][idx] = b;
    mb->handle = bh;
    mb->owned_bo = rv_owned_buffer(b);
    mb->va = bva;
    mb->offset = (uint32_t)off;
    mb->size = off < b->_length ? (uint32_t)(b->_length - off) : 0;
}
/* attributeStride: of a binding; MTLAttributeStrideStatic (RV_NSU_MAX) is none: 0, as the
 * plain setters leave it (Apple's GPU, scratchpad r2w/dyn4.m) */
- (void)rvSetStride:(NSUInteger)st index:(NSUInteger)idx stage:(int)s {
    if (idx >= MFCS_MAX_BUFFERS) return;
    rv_stage(self, s)->buffers[idx].attr_stride = st == RV_NSU_MAX ? 0u : st > 0xfffffffeu ? 0xfffffffeu : (uint32_t)st;
}
- (void)rvSetOffset:(NSUInteger)off index:(NSUInteger)idx stage:(int)s {
    if (idx >= MFCS_MAX_BUFFERS) return;
    struct mfcs_buffer *mb = &rv_stage(self, s)->buffers[idx];
    mb->attr_stride = 0;
    if (!mb->handle) return;
    const uint32_t end = mb->offset + mb->size;
    mb->offset = (uint32_t)off;
    mb->size = off < end ? end - (uint32_t)off : 0;
}
- (void)rvSetBytes:(const void *)bytes length:(NSUInteger)len index:(NSUInteger)idx stage:(int)s {
    if (idx >= MFCS_MAX_BUFFERS) return;
    struct mfcs_buffer *mb = &rv_stage(self, s)->buffers[idx];
    memset(mb, 0, sizeof(*mb));
    _bufs[s][idx] = nil;
    if (!bytes || !len) return;
    if (_bytesCap[s][idx] < len) {
        uint8_t *p = realloc(_bytes[s][idx], len);
        if (!p) return;
        _bytes[s][idx] = p; _bytesCap[s][idx] = len;
    }
    /* the encoder owns the copy until the draw has uploaded it */
    memcpy(_bytes[s][idx], bytes, len);
    mb->bytes = _bytes[s][idx];
    mb->bytes_len = (uint32_t)len;
}
- (void)rvSetTexture:(id)t index:(NSUInteger)idx stage:(int)s {
    if (idx >= MFCS_MAX_TEXTURES) return;
    if (t) [self rvKeep:t];
    rv_app_shader_tex(&rv_stage(self, s)->textures[idx], t, &_mir);
    const BOOL blocks = t && pectin_is_cls(t, "PectinV3DTexture") && pectin_texel_format(((PectinV3DTexture *)t)->_pixelFormat);
    _blockTexs[s][idx] = blocks ? t : nil;
    _blocks[s] = (_blocks[s] & ~(1u << idx)) | (uint32_t)blocks << idx;
}
/* Bind the texels of the compressed textures that the pipeline reads in ways the texture unit does not take. */
- (BOOL)rvTexels {
    for (int s = 0; s < 2; ++s) {
        if (!_blocks[s]) continue;
        const uint32_t unsampled = mfrp_pipeline_unsampled_textures(_st.pipeline, s);
        for (uint32_t left = _blocks[s]; left; left &= left - 1) {
            const uint32_t bit = left & -left;
            const int i = __builtin_ctz(left);
            if (!rv_needs_texels(_blockTexs[s][i], unsampled & bit)) continue;
            char why[300];
            PectinV3DTexture *texels = rv_tex_texels(_cb, _blockTexs[s][i], why, sizeof(why));
            if (!texels) { [self rvFail:why]; return NO; }
            rv_app_shader_tex(&rv_stage(self, s)->textures[i], texels, &_mir);
            _blocks[s] &= ~bit;
        }
    }
    return YES;
}
- (void)rvSetSampler:(id)so index:(NSUInteger)idx stage:(int)s {
    if (idx >= MFCS_MAX_SAMPLERS) return;
    rv_app_sampler(&rv_stage(self, s)->samplers[idx], so);
}
- (void)rvSetSampler:(id)so lodMin:(float)lo lodMax:(float)hi index:(NSUInteger)idx stage:(int)s {
    if (idx >= MFCS_MAX_SAMPLERS) return;
    rv_app_sampler_lod(&rv_stage(self, s)->samplers[idx], so, lo, hi);
}
- (void)setVertexBuffer:(id)b offset:(NSUInteger)o atIndex:(NSUInteger)i { [self rvSetBuffer:b offset:o index:i stage:0]; }
- (void)setFragmentBuffer:(id)b offset:(NSUInteger)o atIndex:(NSUInteger)i { [self rvSetBuffer:b offset:o index:i stage:1]; }
- (void)setVertexBufferOffset:(NSUInteger)o atIndex:(NSUInteger)i { [self rvSetOffset:o index:i stage:0]; }
- (void)setFragmentBufferOffset:(NSUInteger)o atIndex:(NSUInteger)i { [self rvSetOffset:o index:i stage:1]; }
- (void)setVertexBytes:(const void *)p length:(NSUInteger)n atIndex:(NSUInteger)i { [self rvSetBytes:p length:n index:i stage:0]; }
- (void)setFragmentBytes:(const void *)p length:(NSUInteger)n atIndex:(NSUInteger)i { [self rvSetBytes:p length:n index:i stage:1]; }
- (void)setVertexBuffers:(const id *)b offsets:(const NSUInteger *)o withRange:(NSRange)r {
    for (NSUInteger k = 0; k < r.length; ++k) [self rvSetBuffer:b ? b[k] : nil offset:o ? o[k] : 0 index:r.location + k stage:0];
}
/* attributeStride: forms: the stride of a MTLBufferLayoutStrideDynamic layout */
- (void)setVertexBuffer:(id)b offset:(NSUInteger)o attributeStride:(NSUInteger)st atIndex:(NSUInteger)i {
    [self rvSetBuffer:b offset:o index:i stage:0];
    [self rvSetStride:st index:i stage:0];
}
- (void)setVertexBuffers:(const id *)b offsets:(const NSUInteger *)o attributeStrides:(const NSUInteger *)st withRange:(NSRange)r {
    for (NSUInteger k = 0; k < r.length; ++k) {
        [self rvSetBuffer:b ? b[k] : nil offset:o ? o[k] : 0 index:r.location + k stage:0];
        [self rvSetStride:st ? st[k] : RV_NSU_MAX index:r.location + k stage:0];
    }
}
- (void)setVertexBufferOffset:(NSUInteger)o attributeStride:(NSUInteger)st atIndex:(NSUInteger)i {
    [self rvSetOffset:o index:i stage:0];
    [self rvSetStride:st index:i stage:0];
}
- (void)setVertexBytes:(const void *)p length:(NSUInteger)n attributeStride:(NSUInteger)st atIndex:(NSUInteger)i {
    [self rvSetBytes:p length:n index:i stage:0];
    [self rvSetStride:st index:i stage:0];
}
- (void)setFragmentBuffers:(const id *)b offsets:(const NSUInteger *)o withRange:(NSRange)r {
    for (NSUInteger k = 0; k < r.length; ++k) [self rvSetBuffer:b ? b[k] : nil offset:o ? o[k] : 0 index:r.location + k stage:1];
}
- (void)setVertexTexture:(id)t atIndex:(NSUInteger)i { [self rvSetTexture:t index:i stage:0]; }
- (void)setFragmentTexture:(id)t atIndex:(NSUInteger)i { [self rvSetTexture:t index:i stage:1]; }
- (void)setVertexTextures:(const id *)t withRange:(NSRange)r {
    for (NSUInteger k = 0; k < r.length; ++k) [self rvSetTexture:t ? t[k] : nil index:r.location + k stage:0];
}
- (void)setFragmentTextures:(const id *)t withRange:(NSRange)r {
    for (NSUInteger k = 0; k < r.length; ++k) [self rvSetTexture:t ? t[k] : nil index:r.location + k stage:1];
}
- (void)setVertexSamplerState:(id)s atIndex:(NSUInteger)i { [self rvSetSampler:s index:i stage:0]; }
- (void)setFragmentSamplerState:(id)s atIndex:(NSUInteger)i { [self rvSetSampler:s index:i stage:1]; }
/* Metal SPI: texture + its sampler in one call (see PectinV3DRenderCommandEncoder) */
- (void)setFragmentTexture:(id)t atTextureIndex:(NSUInteger)ti samplerState:(id)s atSamplerIndex:(NSUInteger)si {
    [self rvSetTexture:t index:ti stage:1];
    [self rvSetSampler:s index:si stage:1];
}
- (void)setVertexSamplerState:(id)s lodMinClamp:(float)a lodMaxClamp:(float)b atIndex:(NSUInteger)i {
    [self rvSetSampler:s lodMin:a lodMax:b index:i stage:0];
}
- (void)setFragmentSamplerState:(id)s lodMinClamp:(float)a lodMaxClamp:(float)b atIndex:(NSUInteger)i {
    [self rvSetSampler:s lodMin:a lodMax:b index:i stage:1];
}
- (void)setVertexSamplerStates:(const id *)s lodMinClamps:(const float *)a lodMaxClamps:(const float *)b withRange:(NSRange)r {
    for (NSUInteger k = 0; k < r.length; ++k)
        [self rvSetSampler:s ? s[k] : nil lodMin:a ? a[k] : 0.0f lodMax:b ? b[k] : RV_FLT_MAX index:r.location + k stage:0];
}
- (void)setFragmentSamplerStates:(const id *)s lodMinClamps:(const float *)a lodMaxClamps:(const float *)b withRange:(NSRange)r {
    for (NSUInteger k = 0; k < r.length; ++k)
        [self rvSetSampler:s ? s[k] : nil lodMin:a ? a[k] : 0.0f lodMax:b ? b[k] : RV_FLT_MAX index:r.location + k stage:1];
}
- (void)setVertexSamplerStates:(const id *)s withRange:(NSRange)r {
    for (NSUInteger k = 0; k < r.length; ++k) [self rvSetSampler:s ? s[k] : nil index:r.location + k stage:0];
}
- (void)setFragmentSamplerStates:(const id *)s withRange:(NSRange)r {
    for (NSUInteger k = 0; k < r.length; ++k) [self rvSetSampler:s ? s[k] : nil index:r.location + k stage:1];
}
/* every resource is in the one GPU address space and work runs in encoding order */
- (void)rvUse:(id)res {
    [self rvKeep:res];
    PectinV3DBuffer *b = rv_used_note(&_used, res);
    if (b) rv_mirror_note(&_mir, b);
    _st.used = _used.gpu;
    _st.used_count = _used.n;
}
- (void)useResource:(id)res usage:(NSUInteger)u { (void)u; [self rvUse:res]; }
- (void)useResource:(id)res usage:(NSUInteger)u stages:(NSUInteger)st { (void)u; (void)st; [self rvUse:res]; }
- (void)useResources:(const id *)res count:(NSUInteger)c usage:(NSUInteger)u {
    (void)u; for (NSUInteger i = 0; res && i < c; ++i) [self rvUse:res[i]];
}
- (void)useResources:(const id *)res count:(NSUInteger)c usage:(NSUInteger)u stages:(NSUInteger)st {
    (void)u; (void)st; for (NSUInteger i = 0; res && i < c; ++i) [self rvUse:res[i]];
}
- (void)useHeap:(id)h { [self rvUse:h]; }
- (void)useHeap:(id)h stages:(NSUInteger)st { (void)st; [self rvUse:h]; }
- (void)useHeaps:(const id *)h count:(NSUInteger)c { for (NSUInteger i = 0; h && i < c; ++i) [self rvUse:h[i]]; }
- (void)useHeaps:(const id *)h count:(NSUInteger)c stages:(NSUInteger)st {
    (void)st; for (NSUInteger i = 0; h && i < c; ++i) [self rvUse:h[i]];
}
/* Render pass barriers. What a pass's functions write here is its attachments
 * (fragment and tile stages): vertex and fragment functions' buffer stores and texture writes are
 * refused when the pipeline is made. A barrier after the fragment or tile stage over textures or
 * render targets - a later draw reads an attachment as a texture; the deprecated -textureBarrier -
 * needs those writes in memory, while V3D keeps a job's attachments in the tile buffer until the job
 * ends: the pass's job ends there and the pass goes on in a new job that loads them
 * (mfrp_pass_barrier). Barriers after the vertex, object or mesh stage, or over buffers only, order
 * writes these stages cannot make here: nothing to do. (Apple's GPUs have no fragment-stage barriers
 * at all; Metal's validation layer refuses them on the host Mac.) */
enum { RV_SCOPE_BUFFERS = 1, RV_SCOPE_TEXTURES = 2, RV_SCOPE_RTS = 4 };
enum { RV_STAGE_FRAGMENT = 2, RV_STAGE_TILE = 4 };
- (void)rvBarrier:(const char *)what {
    if (_failed || _ended || !_pass) return;
    char err[360];
    if (!mfrp_pass_barrier(_pass, err, sizeof(err))) {
        char m[420];
        snprintf(m, sizeof(m), "%s: %s", what, err);
        [self rvFail:m];
    }
}
- (void)textureBarrier { [self rvBarrier:"textureBarrier"]; }
- (void)memoryBarrierWithScope:(NSUInteger)s afterStages:(NSUInteger)a beforeStages:(NSUInteger)b {
    if ((s & (RV_SCOPE_TEXTURES | RV_SCOPE_RTS)) && (a & (RV_STAGE_FRAGMENT | RV_STAGE_TILE)) && b)
        [self rvBarrier:"memoryBarrierWithScope:afterStages:beforeStages:"];
}
- (void)memoryBarrierWithResources:(const id *)r count:(NSUInteger)c afterStages:(NSUInteger)a beforeStages:(NSUInteger)b {
    if (!(a & (RV_STAGE_FRAGMENT | RV_STAGE_TILE)) || !b) return;
    for (NSUInteger i = 0; r && i < c; ++i)
        if (r[i] && pectin_is_cls(r[i], "PectinV3DTexture")) {
            [self rvBarrier:"memoryBarrierWithResources:count:afterStages:beforeStages:"];
            return;
        }
}
/* see the blit encoder's: nothing to wait for. (The pass's own draws are ordered by the render
 * pass barriers above.) */
- (void)updateFence:(id)f afterStages:(NSUInteger)s { (void)f; (void)s; }
- (void)waitForFence:(id)f beforeStages:(NSUInteger)s { (void)f; (void)s; }
- (void)barrierAfterQueueStages:(NSUInteger)a beforeStages:(NSUInteger)b { (void)a; (void)b; }
- (void)pushDebugGroup:(NSString *)s { (void)s; }
- (void)popDebugGroup { }
- (void)insertDebugSignpost:(NSString *)s { (void)s; }
/* The depth bounds test: fragments are kept where the depth already in the depth attachment is
 * in [min, max] (V3D 7.1's depth bounds test, as the host Mac's GPU: dbt_capture). Metal turns it off
 * for [0, 1] (its default) and requires 0 <= min <= max <= 1. */
- (void)setDepthTestMinBound:(float)mn maxBound:(float)mx {
    if (_failed || _ended) return;
    if (!(mn >= 0.0f && mx <= 1.0f && mn <= mx)) {
        char m[160];
        snprintf(m, sizeof(m), "setDepthTestMinBound:%g maxBound:%g: Metal requires 0 <= min <= max <= 1", mn, mx);
        [self rvFail:m];
        return;
    }
    _st.depth_bounds = !(mn == 0.0f && mx == 1.0f);
    _st.depth_bounds_min = mn;
    _st.depth_bounds_max = mx;
}
/* Logical to physical colour attachment remapping: the identity (no map, or each logical index i
 * to physical i) is what draws do; another mapping is refused - the pipeline's colour
 * outputs are bound to the attachment of the same index. */
- (void)setColorAttachmentMap:(id)map {
    if (_failed || _ended || !map || ![map respondsToSelector:@selector(getPhysicalIndexForLogicalIndex:)]) return;
    for (NSUInteger i = 0; i < 8; ++i) {
        const NSUInteger ph = ((NSUInteger (*)(id, SEL, NSUInteger))objc_msgSend)(map, @selector(getPhysicalIndexForLogicalIndex:), i);
        if (ph != i) {
            char m[200];
            snprintf(m, sizeof(m), "setColorAttachmentMap: logical colour output %lu to attachment %lu: only the identity mapping is supported",
                     (unsigned long)i, (unsigned long)ph);
            [self rvFail:m];
            return;
        }
    }
}
/* Vertex amplification: one view (count 1, no offsets) is a plain draw; more views are refused -
 * V3D has no multiview, and pipelines with maxVertexAmplificationCount > 1 are refused as well. */
- (void)setVertexAmplificationCount:(NSUInteger)count viewMappings:(const MTLVertexAmplificationViewMapping *)vm {
    if (_failed || _ended) return;
    if (count <= 1 && (!vm || count == 0 || (vm[0].viewportArrayIndexOffset == 0 && vm[0].renderTargetArrayIndexOffset == 0)))
        return;
    char m[200];
    if (count > 1)
        snprintf(m, sizeof(m), "setVertexAmplificationCount:%lu: vertex amplification is not supported", (unsigned long)count);
    else
        snprintf(m, sizeof(m), "setVertexAmplificationCount:1 with view mapping offsets (viewport %u, render target %u) is not supported",
                 vm[0].viewportArrayIndexOffset, vm[0].renderTargetArrayIndexOffset);
    [self rvFail:m];
}
/* ---- draws ---- */
/* The draw state, or a copy with the textures and samplers that the functions read from argument buffers. */
- (const struct mfrp_draw_state *)rvArgumentResources:(struct mfrp_draw_state *)copy {
    const struct mfrp_draw_state *st = &_st;
    struct mfcs_arg_resource r;
    for (int s = 0; s < 2; ++s) {
        for (uint32_t i = 0; mfrp_pipeline_arg_resource(_st.pipeline, s, i, &r); ++i) {
            if (st != copy) { *copy = _st; st = copy; }
            struct mfrp_stage_bindings *b = s ? &copy->fs : &copy->vs;
            const struct mfcs_buffer *mb = &b->buffers[r.buffer];
            const uint64_t word = rv_arg_word(&r, _bufs[s][r.buffer], mb->offset, mb->bytes, mb->bytes_len);
            if (r.sampler) { rv_arg_sampler(&b->samplers[r.slot], word); continue; }
            PectinV3DTexture *t = retain_texture(word);
            if (t) [self rvKeep:t];
            PectinV3DTexture *read = t;
            if (t && pectin_texel_format(t->_pixelFormat) &&
                rv_needs_texels(t, mfrp_pipeline_unsampled_textures(_st.pipeline, s) & (1u << r.slot))) {
                char why[300];
                read = rv_tex_texels(_cb, t, why, sizeof(why));
                if (!read) [self rvFail:why];
            }
            rv_app_shader_tex(&b->textures[r.slot], read, &_mir);
            [t release];
        }
    }
    return st;
}
- (void)rvDraw:(struct mfrp_draw *)dr {
    if (_failed || _ended) return;
    if (!_pass) { [self rvFail:"draw in a render pass that could not be set up"]; return; }
    if (!_st.pipeline) { [self rvFail:"draw without an application render pipeline"]; return; }
    if ((_blocks[0] | _blocks[1]) && ![self rvTexels]) return;
    _st.fs_config_size = 0;
    if (_fragmentConfig) {
        const struct mfcs_buffer *mb = &_st.fs.buffers[0];
        const PectinV3DBuffer *b = _bufs[1][0];
        const uint8_t *config = mb->bytes ? mb->bytes : b && b->_contents ? (const uint8_t *)b->_contents + mb->offset : NULL;
        const uint32_t length = mb->bytes ? mb->bytes_len : mb->size;
        if (config) {
            _st.fs_config_size = (uint8_t)(length < FRAGMENT_CONFIG_SIZE ? length : FRAGMENT_CONFIG_SIZE);
            memcpy(_st.fs_config, config, _st.fs_config_size);
        }
    }
    char err[360];
    struct mfrp_draw_state args;
    if (!mfrp_draw(_pass, [self rvArgumentResources:&args], dr, err, sizeof(err))) { [self rvFail:err]; return; }
    ++_draws;
}
- (void)drawPrimitives:(NSUInteger)pt vertexStart:(NSUInteger)vs vertexCount:(NSUInteger)vc
         instanceCount:(NSUInteger)ic baseInstance:(NSUInteger)bi {
    struct mfrp_draw dr;
    memset(&dr, 0, sizeof(dr));
    dr.primitive = (uint8_t)pt; dr.vertex_start = (uint32_t)vs; dr.vertex_count = (uint32_t)vc;
    dr.instance_count = (uint32_t)ic; dr.base_instance = (uint32_t)bi;
    [self rvDraw:&dr];
}
- (void)drawPrimitives:(NSUInteger)pt vertexStart:(NSUInteger)vs vertexCount:(NSUInteger)vc instanceCount:(NSUInteger)ic {
    [self drawPrimitives:pt vertexStart:vs vertexCount:vc instanceCount:ic baseInstance:0];
}
- (void)drawPrimitives:(NSUInteger)pt vertexStart:(NSUInteger)vs vertexCount:(NSUInteger)vc {
    [self drawPrimitives:pt vertexStart:vs vertexCount:vc instanceCount:1 baseInstance:0];
}
- (void)drawIndexedPrimitives:(NSUInteger)pt indexCount:(NSUInteger)ic indexType:(NSUInteger)it indexBuffer:(id)ib
            indexBufferOffset:(NSUInteger)ibo instanceCount:(NSUInteger)inst baseVertex:(NSInteger)bv
                 baseInstance:(NSUInteger)bi {
    struct mfrp_draw dr;
    memset(&dr, 0, sizeof(dr));
    dr.primitive = (uint8_t)pt; dr.vertex_count = (uint32_t)ic; dr.instance_count = (uint32_t)inst;
    dr.base_instance = (uint32_t)bi; dr.base_vertex = (int32_t)bv; dr.indexed = 1; dr.index_type = (uint8_t)it;
    if (ib && pectin_is_cls(ib, "PectinV3DBuffer")) {
        PectinV3DBuffer *b = (PectinV3DBuffer *)ib;
        [self rvKeep:ib];
        uint32_t bh = 0, bva = 0;
        if (rv_buf_gpu(b, &bh, &bva)) rv_mirror_note(&_mir, b);
        dr.index.handle = bh;
        dr.index.owned_bo = rv_owned_buffer(b);
        dr.index.va = bva;
        dr.index.offset = (uint32_t)ibo;
        dr.index.size = ibo < b->_length ? (uint32_t)(b->_length - ibo) : 0;
    }
    [self rvDraw:&dr];
}
- (void)drawIndexedPrimitives:(NSUInteger)pt indexCount:(NSUInteger)ic indexType:(NSUInteger)it indexBuffer:(id)ib
            indexBufferOffset:(NSUInteger)ibo instanceCount:(NSUInteger)inst {
    [self drawIndexedPrimitives:pt indexCount:ic indexType:it indexBuffer:ib indexBufferOffset:ibo instanceCount:inst
                     baseVertex:0 baseInstance:0];
}
- (void)drawIndexedPrimitives:(NSUInteger)pt indexCount:(NSUInteger)ic indexType:(NSUInteger)it indexBuffer:(id)ib
            indexBufferOffset:(NSUInteger)ibo {
    [self drawIndexedPrimitives:pt indexCount:ic indexType:it indexBuffer:ib indexBufferOffset:ibo instanceCount:1
                     baseVertex:0 baseInstance:0];
}
/* Indirect draws: the arguments are read from the buffer when the draw is built, which is when it
 * runs here - after all earlier work of this command buffer and of the command buffers before it
 * (deferred execution included), the GPU work they depend on. The draw itself runs on V3D as a
 * direct one. V3D's indirect packets cannot carry Metal's baseVertex / baseInstance (base vertex
 * reaches the shaders as a uniform here), so the arguments are read the way Mesa's v3dv reads
 * indirect compute dispatch arguments: by the CPU at execution time. */
static const void *rv_indirect_args(PectinV3DAppRenderEncoder *e, id b, NSUInteger o, NSUInteger len) {
    if (!b || !pectin_is_cls(b, "PectinV3DBuffer")) { [e rvFail:"indirect draw: the indirect buffer is not a V3D buffer"]; return NULL; }
    PectinV3DBuffer *buf = (PectinV3DBuffer *)b;
    if ((o & 3u) || o + len > buf->_length || !rv_buf_cpu(buf)) {
        char m[160];
        snprintf(m, sizeof(m), "indirect draw: arguments at offset %lu of a %lu-byte buffer", (unsigned long)o,
                 (unsigned long)buf->_length);
        [e rvFail:m];
        return NULL;
    }
    return (const uint8_t *)buf->_contents + o;
}
- (void)drawPrimitives:(NSUInteger)pt indirectBuffer:(id)b indirectBufferOffset:(NSUInteger)o {
    /* MTLDrawPrimitivesIndirectArguments: vertexCount, instanceCount, vertexStart, baseInstance */
    const uint32_t *a = (const uint32_t *)rv_indirect_args(self, b, o, 16);
    if (!a) return;
    [self drawPrimitives:pt vertexStart:a[2] vertexCount:a[0] instanceCount:a[1] baseInstance:a[3]];
}
- (void)drawIndexedPrimitives:(NSUInteger)pt indexType:(NSUInteger)it indexBuffer:(id)ib indexBufferOffset:(NSUInteger)ibo
               indirectBuffer:(id)b indirectBufferOffset:(NSUInteger)o {
    /* MTLDrawIndexedPrimitivesIndirectArguments: indexCount, instanceCount, indexStart, baseVertex
     * (int32), baseInstance */
    const uint32_t *a = (const uint32_t *)rv_indirect_args(self, b, o, 20);
    if (!a) return;
    const NSUInteger isz = it == 1 ? 4u : 2u;
    [self drawIndexedPrimitives:pt indexCount:a[0] indexType:it indexBuffer:ib indexBufferOffset:ibo + (NSUInteger)a[2] * isz
                  instanceCount:a[1] baseVertex:(NSInteger)(int32_t)a[3] baseInstance:a[4]];
}
/* Store actions set after the pass began (MTLStoreActionUnknown in the descriptor, or any): colour
 * - the samples of a 4x attachment are stored for Store / StoreAndMultisampleResolve, the resolve
 * texture written for MultisampleResolve / StoreAndMultisampleResolve; single-sampled attachments
 * are stored whatever the action (a valid don't care). */
- (void)setColorStoreAction:(NSUInteger)sa atIndex:(NSUInteger)i {
    if (_failed || _ended) return;
    if (i >= MFRP_MAX_RTS || !_pd.color[i].pixel_format) {
        if (sa == 2 || sa == 3) [self rvFail:"setColorStoreAction:atIndex: resolve for a colour attachment the pass does not have"];
        return;
    }
    struct mfrp_attachment *a = &_pd.color[i];
    if (_pd.samples != 4) {
        if (sa == 2 || sa == 3) [self rvFail:"setColorStoreAction:atIndex: multisample resolve of a single-sampled attachment"];
        return;
    }
    a->store = (sa == 1 || sa == 3 || sa == 4) ? 1 : 0;
    a->resolve = (sa == 2 || sa == 3) ? 1 : 0;
    if (_shaderResolvable & (1u << i)) {
        _shaderResolve = (_shaderResolve & ~(1u << i)) | (a->resolve << i);
        a->store |= a->resolve;
        a->resolve = 0;
    }
    char err[200];
    if (_pass && !mfrp_pass_set_color_store(_pass, (unsigned)i, a->store, a->resolve, err, sizeof(err))) {
        char m[260];
        snprintf(m, sizeof(m), "setColorStoreAction:atIndex: %s", err);
        [self rvFail:m];
    }
}
- (void)setColorStoreActionOptions:(NSUInteger)o atIndex:(NSUInteger)i { (void)o; (void)i; /* custom sample positions: none */ }
- (void)rvZsStoreAction:(NSUInteger)sa stencil:(BOOL)stencil {
    if (_failed || _ended) return;
    if (sa == 2 || sa == 3) {
        [self rvFail:"depth/stencil multisample resolve is unsupported"];
        return;
    }
    struct mfrp_attachment *a = stencil ? &_pd.stencil : &_pd.depth;
    if (!a->pixel_format || sa == 4) return;
    if (!mfrp_pass_set_zs_store(_pass, stencil, sa == 1)) {
        [self rvFail:"depth/stencil store requires backing storage"];
        return;
    }
    a->store = sa == 1;
}
- (void)setDepthStoreAction:(NSUInteger)sa { [self rvZsStoreAction:sa stencil:NO]; }
- (void)setStencilStoreAction:(NSUInteger)sa { [self rvZsStoreAction:sa stencil:YES]; }
- (void)setDepthStoreActionOptions:(NSUInteger)o { (void)o; }
- (void)setStencilStoreActionOptions:(NSUInteger)o { (void)o; }
- (void)endEncoding {
    if (_ended) return;
    _ended = YES;
    (void)[self rvRunPass];
    if (_tileCE) { [_tileCE release]; _tileCE = nil; }
}
RV_TILE_SETTERS
/* The tile function runs on the attachments in memory: the pass so far is run (its draws land),
 * then the kernel (rv_tile_dispatch), then the pass continues on what is there (load actions
 * Load). The tile kernel only binds colour attachments. */
- (void)dispatchThreadsPerTile:(MTLSize)tpt {
    if (_failed || _ended) return;
    if (!_tilePso) { [self rvFail:"dispatchThreadsPerTile: without a tile render pipeline state"]; return; }
    if (_pd.depth.pixel_format || _pd.stencil.pixel_format) {
        [self rvFail:"dispatchThreadsPerTile: depth/stencil attachments are unsupported"];
        return;
    }
    if (_pd.samples == 4) {
        [self rvFail:"dispatchThreadsPerTile: in a 4x pass (tile functions see one sample per pixel here)"];
        return;
    }
    if (_pd.layers > 1) {
        [self rvFail:"dispatchThreadsPerTile: in a layered pass (the tile function runs on one slice of each "
                     "attachment here)"];
        return;
    }
    if (![self rvRunPass]) return;
    char why[400];
    for (unsigned i = 0; i < MFRP_MAX_RTS; ++i) rv_tex_damage_all(_colorTexs[i]);
    if (!rv_tile_dispatch([self rvTileCE], _tilePso, _colorTexs, _colorLvl, _colorImg, MFRP_MAX_RTS, _rtW, _rtH,
                          _tileW ? _tileW : 32u, _tileH ? _tileH : 32u, tpt, why, sizeof(why))) {
        if (why[0]) [self rvFail:why];
        else _failed = YES;   /* the command buffer has the reason */
        return;
    }
    struct mfrp_pass_desc pd = _pd;
    for (unsigned i = 0; i < MFRP_MAX_RTS; ++i)
        if (pd.color[i].pixel_format) pd.color[i].load = 1;   /* MTLLoadActionLoad */
    char err[360];
    _pass = mfrp_pass_begin(&pd, err, sizeof(err));
    if (_pass) mfrp_pass_set_prepare_split(_pass, rv_mirror_prepare_render, &_mir);
    if (!_pass) {
        char m[420];
        snprintf(m, sizeof(m), "render pass after the tile dispatch: %s", err);
        [self rvFail:m];
    }
}
- (void)rvShaderResolve:(unsigned)i {
    char why[300];
    PectinV3DTexture *d = _resolveTexs[i];
    PectinV3DComputePipelineState *pso = rv_builtin_pipeline(RV_BUILTIN_RESOLVE, _device, why, sizeof(why));
    PectinV3DTexture *view = pso ? [d rvViewWithPixelFormat:d->_pixelFormat textureType:2 levels:(NSRange){ _resolveLvl[i], 1 }
                                                     slices:(NSRange){ _resolveImg[i], 1 } swizzle:0x05040302u] : nil;
    if (!view) {
        char m[400];
        snprintf(m, sizeof(m), "multisample resolve: %s", pso ? "the resolve texture has no view" : why);
        [self rvFail:m];
        return;
    }
    PectinV3DComputeCommandEncoder *ce = [[PectinV3DComputeCommandEncoder alloc] init];
    ce->_cb = _cb;
    [ce setComputePipelineState:pso];
    [ce setTexture:_colorTexs[i] atIndex:0];
    [ce setTexture:view atIndex:1];
    [ce dispatchThreads:(MTLSize){ _colorTexs[i]->_width, _colorTexs[i]->_height, 1 } threadsPerThreadgroup:(MTLSize){ 8, 8, 1 }];
    [ce endEncoding];
    [ce release];
    [view release];
}
/* run the pass recorded so far (NO: it failed, with the reason recorded) */
- (BOOL)rvRunPass {
    struct mfrp_pass *p = _pass;
    _pass = NULL;
    if (!p) return !_failed;
    if (_failed) { mfrp_pass_abort(p); return NO; }
    char err[360];
    uint64_t us = 0;
    /* the results are written when the pass ends: earlier work that uses the buffer has to be done */
    if (_visBuf) (void)rv_buf_cpu(_visBuf);
    rv_mirror_prepare_render(&_mir);
    _mir.uploaded = 0;
    const double t0 = rv_host_seconds();
    // Mirrors require CPU writeback now. A private target can keep the
    // tile lists, constants and texture copies alive until its last use.
    PectinV3DTexture *root = rv_tex_root(_colorTexs[0]);
    BOOL surface = NO;   // its readers are told below, so the GPU must be done
    for (unsigned i = 1; i < MFRP_MAX_RTS; ++i) surface |= rv_tex_surface(_colorTexs[i]) != NULL;
    if (!_mir.n && !surface && !_visBuf && !mfrp_pass_writes_memory(p) && _cb && root && !root->_parentBuf && !root->_iosurface &&
        !_resolveTexs[0] && _pd.color[0].store)
        mfrp_enqueue(p, &_cb->_renderTicket);
    uint64_t stored;
    const BOOL writes = mfrp_pass_writes_memory(p) != 0;
    const int ok = rv_end_color_pass(p, root, &stored, &us, err, sizeof(err));
    const double t1 = rv_host_seconds();
    if (ok) {
        // The copy back cannot tell a GPU store from a newer CPU write. Without
        // stores only the attachments changed, so leave the other mirrors alone.
        if (writes) {
            rv_mirror_writeback(&_mir);
        } else {
            for (unsigned i = 0; i < MFRP_MAX_RTS; ++i) {
                if (_pd.color[i].store) rv_attachment_writeback(_colorTexs[i]);
                if (_pd.color[i].resolve) rv_attachment_writeback(_resolveTexs[i]);
            }
            if (_pd.depth.store) rv_attachment_writeback(_zsTexs[0]);
            if (_pd.stencil.store && _zsTexs[1] != _zsTexs[0]) rv_attachment_writeback(_zsTexs[1]);
        }
        if (_pd.depth.store)
            rv_tex_mark_gpu_wrote(_zsTexs[0], gIsWindowServer ? 1 : 0);
        if (_pd.stencil.store && (!_pd.depth.store || _zsTexs[1] != _zsTexs[0]))
            rv_tex_mark_gpu_wrote(_zsTexs[1], gIsWindowServer ? 1 : 0);
        for (unsigned i = 0; i < MFRP_MAX_RTS; ++i) {
            if (_colorTexs[i]) {
                rv_tex_finish_gpu_draw(_colorTexs[i], gIsWindowServer ? 1 : 0, i ? ++gPectinTexGen : stored);
                rv_tex_damage_all(_colorTexs[i]);
            }
            if (_resolveTexs[i] && _pd.color[i].resolve)
                rv_tex_mark_gpu_wrote(_resolveTexs[i], gIsWindowServer ? 1 : 0);
        }
    }
    if (!ok) {
        char m[400];
        snprintf(m, sizeof(m), "render pass (%u draws): %s", _draws, err);
        [self rvFail:m];
        return NO;
    }
    static int firstRender;
    if (!gIsWindowServer && _draws && us && !__atomic_exchange_n(&firstRender, 1, __ATOMIC_RELAXED))
        pectin_public_log("V3D app render pass completed");
    if (_cb->_gpuStart == 0.0) _cb->_gpuStart = t0;
    _cb->_gpuEnd = t1;
    _cb->_gpuDurationSec += us ? (double)us * 1e-6 : t1 - t0;
    for (unsigned i = 0; i < MFRP_MAX_RTS; ++i)
        if (_shaderResolve & (1u << i)) [self rvShaderResolve:i];
    return !_failed;
}
@end

/* =========================================================================
 * Deferred command buffer execution (applications)
 *
 * The work of an application command buffer normally runs while it is encoded (each encoder at
 * -endEncoding: synchronous V3D jobs). That cannot honour -encodeWaitForEvent:value: for a value
 * the event has not reached yet: the work after the wait may only start once the event gets there,
 * which is usually after -commit (the CPU or another command buffer signals it). From such a wait
 * on, the command buffer records its work instead: every encoder it hands out is a
 * PectinV3DRecEncoder, which keeps each call as an NSInvocation (with copies of the arrays and
 * bytes its pointer arguments point to), and waits and signals become ops in encoding order. After
 * -commit the queue runs the recorded command buffers in commit order (rv_q_run): a wait that is
 * not satisfied yet parks the queue until the event reaches the value (rv_event_when), each
 * recorded encoder is replayed on a real encoder, then the command buffer is scheduled and
 * completed (handlers, presentDrawable:, status) as one that ran at -commit. Command buffers of a
 * queue with such pending work record too, so queue order holds. WindowServer never defers.
 * ========================================================================= */
@interface PectinV3DRecEncoder : NSObject {
@public
    PectinV3DCommandBuffer *_cb; /* not retained: the command buffer's ops hold the recorder */
    int _kind;                     /* 0 blit, 1 compute, 2 render */
    id _desc;                      /* render: a copy of the pass descriptor */
    id *_inv;
    NSUInteger _ninv, _capInv;
    void **_mem;                   /* copies of what pointer arguments point to */
    NSUInteger _nmem, _capMem;
    id *_ids;                      /* retained objects of id-array arguments */
    NSUInteger _nids, _capIds;
    NSString *_label;
    char _err[240];
    BOOL _ended;
    /* a parallel render encoder's sub-encoders one after the other: the invocation indices
     * where the next sub-encoder starts - the draw state goes back to a new encoder's there */
    NSUInteger *_segs;
    NSUInteger _nsegs;
    NSUInteger _dispType;          /* compute: the MTLDispatchType it was made with */
}
@end
static void rv_rec_set_dispatch_type(id r, NSUInteger dt) {
    if (r && pectin_is_cls(r, "PectinV3DRecEncoder")) ((PectinV3DRecEncoder *)r)->_dispType = dt;
}

static Class rv_rec_real_class(int kind) {
    const char *n = kind == 0 ? "PectinV3DBlitCommandEncoder" : kind == 1 ? "PectinV3DComputeCommandEncoder"
                                                                 : "PectinV3DAppRenderEncoder";
    return (Class)objc_getClass(n);
}
static BOOL rv_rec_grow(void ***arr, NSUInteger *n, NSUInteger *cap) {
    if (*n < *cap) return YES;
    NSUInteger c = *cap ? *cap * 2 : 32;
    void **a = (void **)realloc(*arr, c * sizeof(void *));
    if (!a) return NO;
    *arr = a; *cap = c;
    return YES;
}
static const char *rv_chr(const char *s, char c) {
    for (; s && *s; ++s) if (*s == c) return s;
    return NULL;
}
static int rv_has_suffix(const char *s, size_t n, const char *suf) {
    const size_t m = strlen(suf);
    return n >= m && memcmp(s + n - m, suf, m) == 0;
}
/* Element size and count of the array a pointer argument (index idx) of a recorded encoder call
 * points to. Metal names them regularly: "...Bytes:length:", "...Buffers:offsets:(attributeStrides:)
 * withRange:", "...Textures:withRange:", "...SamplerStates:(lodMinClamps:lodMaxClamps:)withRange:",
 * "setViewports:count:", "setScissorRects:count:", "useResources:count:...", "useHeaps:count:...",
 * "memoryBarrierWithResources:count:...". Anything else is not recorded (reported). */
static BOOL rv_rec_ptr_arg(id inv, SEL sel, NSUInteger idx, NSUInteger nargs, size_t *elem, size_t *count, BOOL *ids) {
    const char *name = sel ? sel_getName(sel) : "";
    const char *pc[16];
    size_t pl[16];
    NSUInteger np = 0;
    for (const char *p = name; *p && np < 16;) {
        const char *c = rv_chr(p, ':');
        if (!c) break;
        pc[np] = p; pl[np] = (size_t)(c - p); ++np;
        p = c + 1;
    }
    if (idx < 2 || idx - 2 >= np || np + 2 != nargs) return NO;
    const char *s = pc[idx - 2];
    const size_t n = pl[idx - 2];
    *ids = NO; *elem = 0; *count = 0;
    if (rv_has_suffix(s, n, "Bytes") || rv_has_suffix(s, n, "bytes")) {
        if (idx - 1 >= np || pl[idx - 1] != 6 || memcmp(pc[idx - 1], "length", 6) != 0) return NO;
        NSUInteger len = 0;
        [inv getArgument:&len atIndex:(NSInteger)idx + 1];
        *elem = 1; *count = len;
        return YES;
    }
    if (rv_has_suffix(s, n, "Buffers") || rv_has_suffix(s, n, "Textures") || rv_has_suffix(s, n, "SamplerStates") ||
        rv_has_suffix(s, n, "Resources") || rv_has_suffix(s, n, "resources") || rv_has_suffix(s, n, "Heaps") ||
        rv_has_suffix(s, n, "heaps")) {
        *elem = sizeof(id); *ids = YES;
    } else if (rv_has_suffix(s, n, "offsets") || rv_has_suffix(s, n, "Strides")) {
        *elem = sizeof(NSUInteger);
    } else if (rv_has_suffix(s, n, "Clamps")) {
        *elem = sizeof(float);
    } else if (rv_has_suffix(s, n, "Viewports")) {
        *elem = sizeof(MTLViewport);
    } else if (rv_has_suffix(s, n, "ScissorRects")) {
        *elem = sizeof(MTLScissorRect);
    } else {
        return NO;
    }
    for (NSUInteger k = 0; k < np; ++k) {
        if (pl[k] == 9 && memcmp(pc[k], "withRange", 9) == 0) {
            NSRange r = {0, 0};
            [inv getArgument:&r atIndex:(NSInteger)k + 2];
            *count = r.length;
            return YES;
        }
        if (pl[k] == 5 && memcmp(pc[k], "count", 5) == 0) {
            NSUInteger c = 0;
            [inv getArgument:&c atIndex:(NSInteger)k + 2];
            *count = c;
            return YES;
        }
    }
    return NO;
}

@implementation PectinV3DRecEncoder
- (void)dealloc {
    for (NSUInteger i = 0; i < _ninv; ++i) [_inv[i] release];
    for (NSUInteger i = 0; i < _nids; ++i) [_ids[i] release];
    for (NSUInteger i = 0; i < _nmem; ++i) free(_mem[i]);
    free(_inv); free(_ids); free(_mem); free(_segs);
    if (_desc) [_desc release];
    if (_label) [_label release];
    [super dealloc];
}
- (uint64_t)globalTraceObjectID { return (uint64_t)(uintptr_t)self; }
- (id)device { return _cb ? (id)_cb->_device : nil; }
- (NSUInteger)dispatchType { return _dispType; }
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)l { if (l) [l retain]; if (_label) [_label release]; _label = l; }
- (BOOL)conformsToProtocol:(Protocol *)aProtocol {
    const char *pn = aProtocol ? protocol_getName(aProtocol) : "";
    const char *mine = _kind == 0 ? "MTLBlitCommandEncoder" : _kind == 1 ? "MTLComputeCommandEncoder"
                                                                         : "MTLRenderCommandEncoder";
    if (pn && (strcmp(pn, mine) == 0 || strcmp(pn, "MTLCommandEncoder") == 0)) return YES;
    return [super conformsToProtocol:aProtocol];
}
- (BOOL)respondsToSelector:(SEL)sel {
    if ([super respondsToSelector:sel]) return YES;
    Class c = rv_rec_real_class(_kind);
    return c ? [(id)c instancesRespondToSelector:sel] : NO;
}
- (id)methodSignatureForSelector:(SEL)sel {
    Class c = rv_rec_real_class(_kind);
    id sig = c ? [(id)c instanceMethodSignatureForSelector:sel] : nil;
    if (!sig) sig = [super methodSignatureForSelector:sel];
    if (!sig) sig = rv_app_signature(sel);   /* recorded as the caller passed it; fails at replay */
    return sig ? sig : pectin_stub_signature(sel);
}
- (void)rvRecFail:(const char *)m {
    if (!_err[0]) snprintf(_err, sizeof(_err), "%s", m);
    static int sLogs = 0;
    if (sLogs < 16) { ++sLogs; pectin_public_log(m); }
}
- (void)forwardInvocation:(id)inv {
    if (!inv) return;
    id sig = [inv methodSignature];
    const NSUInteger rlen = sig ? [sig methodReturnLength] : 0;
    if (rlen > 0 && rlen <= 256) {
        uint8_t zero[256];
        memset(zero, 0, rlen);
        [inv setReturnValue:zero];
    }
    SEL sel = (SEL)[inv selector];
    char m[240];
    if (_ended) {
        snprintf(m, sizeof(m), "deferred command buffer: -%s after -endEncoding is ignored", sel_getName(sel));
        [self rvRecFail:m];
        return;
    }
    const NSUInteger n = sig ? [sig numberOfArguments] : 2;
    for (NSUInteger i = 2; i < n; ++i) {
        const char *ty = [sig getArgumentTypeAtIndex:i];
        while (ty && *ty && rv_chr("rnNoORV", *ty)) ++ty;
        if (!ty || *ty != '^') continue;
        void *p = NULL;
        [inv getArgument:&p atIndex:(NSInteger)i];
        if (!p) continue;
        size_t el = 0, cnt = 0;
        BOOL ids = NO;
        if (!rv_rec_ptr_arg(inv, sel, i, n, &el, &cnt, &ids)) {
            snprintf(m, sizeof(m), "deferred command buffer: -%s (pointer argument %lu) cannot be recorded",
                     sel_getName(sel), (unsigned long)(i - 2));
            [self rvRecFail:m];
            return;
        }
        if (el && cnt > (size_t)-1 / el) {
            [self rvRecFail:"deferred command buffer: argument too large"];
            return;
        }
        const size_t bytes = el * cnt;
        void *cp = malloc(bytes ? bytes : 1);
        if (!cp || !rv_rec_grow(&_mem, &_nmem, &_capMem)) {
            free(cp);
            [self rvRecFail:"deferred command buffer: out of memory"];
            return;
        }
        memcpy(cp, p, bytes);
        _mem[_nmem++] = cp;
        for (size_t k = 0; ids && k < cnt; ++k) {
            id o = ((id *)cp)[k];
            if (!o) continue;
            if (!rv_rec_grow((void ***)&_ids, &_nids, &_capIds)) { [self rvRecFail:"deferred command buffer: out of memory"]; return; }
            _ids[_nids++] = [o retain];
        }
        [inv setArgument:&cp atIndex:(NSInteger)i];
    }
    [inv setTarget:nil];   /* it would keep this recorder, which keeps the invocation */
    [inv retainArguments];
    if (!rv_rec_grow((void ***)&_inv, &_ninv, &_capInv)) { [self rvRecFail:"deferred command buffer: out of memory"]; return; }
    _inv[_ninv++] = [inv retain];
}
- (void)endEncoding { _ended = YES; }
@end

/* the recorded encoder runs on a real one, as it would have at -endEncoding */
static void rv_rec_replay(PectinV3DRecEncoder *r, PectinV3DCommandBuffer *cb) {
    if (r->_err[0]) {
        if (!cb->_rvErr[0]) snprintf(cb->_rvErr, sizeof(cb->_rvErr), "%s", r->_err);
        return;
    }
    id real = nil;
    if (r->_kind == 0) {
        PectinV3DBlitCommandEncoder *e = [[PectinV3DBlitCommandEncoder alloc] init];
        e->_cb = cb;
        real = e;
    } else if (r->_kind == 1) {
        PectinV3DComputeCommandEncoder *e = [[PectinV3DComputeCommandEncoder alloc] init];
        e->_cb = cb;
        real = e;
    }
    else {
        real = [[PectinV3DAppRenderEncoder alloc] initWithCommandBuffer:cb device:cb->_device descriptor:r->_desc];
    }
    if (!real) {
        if (!cb->_rvErr[0]) snprintf(cb->_rvErr, sizeof(cb->_rvErr), "deferred command buffer: no encoder to run on");
        return;
    }
    NSUInteger seg = 0;
    for (NSUInteger i = 0; i < r->_ninv; ++i) {
        while (seg < r->_nsegs && r->_segs[seg] <= i) {
            if (r->_segs[seg] > 0 && r->_kind == 2) [(PectinV3DAppRenderEncoder *)real rvResetDrawState];
            ++seg;
        }
        [r->_inv[i] invokeWithTarget:real];
    }
    [real endEncoding];
    [real release];
}

static inline void rv_q_lock(PectinV3DCommandQueue *q) { os_unfair_lock_lock(&q->_rvLock); }
static inline void rv_q_unlock(PectinV3DCommandQueue *q) { os_unfair_lock_unlock(&q->_rvLock); }
static int gRvDeferLogs = 0;
/* From now on cb records its work (it runs after -commit, in queue order) */
static void rv_cb_set_defer(PectinV3DCommandBuffer *cb) {
    if (cb->_rvDefer) return;
    PectinV3DCommandQueue *q = (PectinV3DCommandQueue *)cb->_queue;
    if (!q) return;
    cb->_rvDefer = YES;
    cb->_rvDeferCounted = YES;
    [q retain];
    rv_q_lock(q);
    ++q->_rvDeferring;
    rv_q_unlock(q);
}
static void rv_cb_undefer_count(PectinV3DCommandBuffer *cb) {
    if (!cb->_rvDeferCounted) return;
    cb->_rvDeferCounted = NO;
    PectinV3DCommandQueue *q = (PectinV3DCommandQueue *)cb->_queue;
    rv_q_lock(q);
    --q->_rvDeferring;
    rv_q_unlock(q);
    [q release];
}
/* Does cb record its work? Yes once it has waited for an unreached value, and while others of its
 * queue must run first: those enqueued before it, or, when it has no place yet, all enqueued or
 * recording ones. Applications only.
 * Unlike Apple: the work of a command buffer without a place runs before that of one committed earlier
 * if it was encoded earlier. Metal records everything and runs it in the order of enqueue or commit. */
static BOOL rv_cb_defers(PectinV3DCommandBuffer *cb) {
    if (gIsWindowServer || !cb) return NO;
    if (cb->_rvDefer) return YES;
    PectinV3DCommandQueue *q = (PectinV3DCommandQueue *)cb->_queue;
    if (!q) return NO;
    rv_q_lock(q);
    const BOOL first = cb->_rvQueued ? q->_rvHead == cb : !q->_rvHead && q->_rvDeferring <= 0;
    rv_q_unlock(q);
    if (first) return NO;
    rv_cb_set_defer(cb);
    return cb->_rvDefer;
}
static BOOL rv_cb_add_op(PectinV3DCommandBuffer *cb, int kind, id obj, uint64_t value) {
    if (cb->_rvNops == cb->_rvCapOps) {
        const int c = cb->_rvCapOps ? cb->_rvCapOps * 2 : 16;
        struct rv_cb_op *o = (struct rv_cb_op *)realloc(cb->_rvOps, (size_t)c * sizeof(*o));
        if (!o) {
            if (!cb->_rvErr[0]) snprintf(cb->_rvErr, sizeof(cb->_rvErr), "deferred command buffer: out of memory");
            return NO;
        }
        cb->_rvOps = o;
        cb->_rvCapOps = c;
    }
    struct rv_cb_op *op = &cb->_rvOps[cb->_rvNops++];
    op->kind = kind;
    op->obj = obj ? [obj retain] : nil;
    op->value = value;
    return YES;
}
static id rv_rec_make(PectinV3DCommandBuffer *cb, int kind, id desc) {
    PectinV3DRecEncoder *r = [[PectinV3DRecEncoder alloc] init];
    r->_cb = cb;
    r->_kind = kind;
    if (desc) r->_desc = [desc copy]; /* Metal copies the pass descriptor when the encoder is made */
    rv_cb_add_op(cb, RV_OP_ENCODER, r, 0);
    return [r autorelease];
}
/* Each thread records its own encoder. Replay in creation order on a single V3D
 * control list so the pass loads and stores its attachments only once. */
@interface PectinV3DParallelRenderEncoder : NSObject {
@public
    PectinV3DCommandBuffer *_cb;   /* not retained, as the other encoders */
    id _desc;                        /* a copy of the pass descriptor */
    PectinV3DRecEncoder **_subs;   /* retained, in creation order */
    NSUInteger _nsub, _capSub;
    PectinV3DRecEncoder *_tail;    /* the parallel encoder's store actions */
    pectin_unfair_lock _lock;
    NSString *_label;
    char _err[240];
    BOOL _ended;
}
@end
@implementation PectinV3DParallelRenderEncoder
- (void)dealloc {
    for (NSUInteger i = 0; i < _nsub; ++i) [_subs[i] release];
    free(_subs);
    if (_tail) [_tail release];
    if (_desc) [_desc release];
    if (_label) [_label release];
    [super dealloc];
}
- (uint64_t)globalTraceObjectID { return (uint64_t)(uintptr_t)self; }
- (id)device { return _cb ? (id)_cb->_device : nil; }
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)l { if (l) [l retain]; if (_label) [_label release]; _label = l; }
- (BOOL)conformsToProtocol:(Protocol *)aProtocol {
    const char *pn = aProtocol ? protocol_getName(aProtocol) : "";
    if (pn && (strcmp(pn, "MTLParallelRenderCommandEncoder") == 0 || strcmp(pn, "MTLCommandEncoder") == 0)) return YES;
    return [super conformsToProtocol:aProtocol];
}
- (void)rvFail:(const char *)m {
    if (!_err[0]) snprintf(_err, sizeof(_err), "%s", m);
    static int sLogs = 0;
    if (sLogs < 16) { ++sLogs; pectin_public_log(m); }
}
- (id)renderCommandEncoder {
    PectinV3DRecEncoder *r = [[PectinV3DRecEncoder alloc] init];
    r->_cb = _cb;
    r->_kind = 2;
    os_unfair_lock_lock(&_lock);
    BOOL ok = !_ended && rv_rec_grow((void ***)&_subs, &_nsub, &_capSub);
    if (ok) _subs[_nsub++] = r;
    os_unfair_lock_unlock(&_lock);
    if (!ok) {
        [self rvFail:_ended ? "parallel render encoder: -renderCommandEncoder after -endEncoding"
                            : "parallel render encoder: out of memory"];
        [r release];
        return nil;
    }
    return [[r retain] autorelease];
}
/* store actions of the pass (MTLParallelRenderCommandEncoder): after every sub-encoder */
- (void)setColorStoreAction:(NSUInteger)sa atIndex:(NSUInteger)i {
    ((void (*)(id, SEL, NSUInteger, NSUInteger))objc_msgSend)(_tail, @selector(setColorStoreAction:atIndex:), sa, i);
}
- (void)setColorStoreActionOptions:(NSUInteger)o atIndex:(NSUInteger)i {
    ((void (*)(id, SEL, NSUInteger, NSUInteger))objc_msgSend)(_tail, @selector(setColorStoreActionOptions:atIndex:), o, i);
}
- (void)setDepthStoreAction:(NSUInteger)sa {
    ((void (*)(id, SEL, NSUInteger))objc_msgSend)(_tail, @selector(setDepthStoreAction:), sa);
}
- (void)setStencilStoreAction:(NSUInteger)sa {
    ((void (*)(id, SEL, NSUInteger))objc_msgSend)(_tail, @selector(setStencilStoreAction:), sa);
}
- (void)setDepthStoreActionOptions:(NSUInteger)o {
    ((void (*)(id, SEL, NSUInteger))objc_msgSend)(_tail, @selector(setDepthStoreActionOptions:), o);
}
- (void)setStencilStoreActionOptions:(NSUInteger)o {
    ((void (*)(id, SEL, NSUInteger))objc_msgSend)(_tail, @selector(setStencilStoreActionOptions:), o);
}
/* debug markers: nothing to do on V3D */
- (void)insertDebugSignpost:(NSString *)s { (void)s; }
- (void)pushDebugGroup:(NSString *)s { (void)s; }
- (void)popDebugGroup { }
/* see the blit encoder's: earlier encoders have finished */
- (void)barrierAfterQueueStages:(NSUInteger)a beforeStages:(NSUInteger)b { (void)a; (void)b; }
- (id)methodSignatureForSelector:(SEL)sel {
    id sig = [super methodSignatureForSelector:sel];
    if (!sig) sig = rv_app_signature(sel);   /* as the caller passed it */
    return sig ? sig : pectin_stub_signature(sel);
}
/* anything else is not done: the command buffer fails naming it */
- (void)forwardInvocation:(id)inv {
    if (!inv) return;
    id sig = [inv methodSignature];
    const NSUInteger rlen = sig ? [sig methodReturnLength] : 0;
    if (rlen > 0 && rlen <= 256) {
        uint8_t zero[256];
        memset(zero, 0, rlen);
        [inv setReturnValue:zero];
    }
    char m[200];
    snprintf(m, sizeof(m), "parallel render encoder: -%s is not supported", sel_getName((SEL)[inv selector]));
    [self rvFail:m];
}
- (void)endEncoding {
    os_unfair_lock_lock(&_lock);
    const BOOL again = _ended;
    _ended = YES;
    os_unfair_lock_unlock(&_lock);
    if (again) return;
    /* one recorded render encoder for the whole pass: the sub-encoders' calls in order */
    PectinV3DRecEncoder *m = [[PectinV3DRecEncoder alloc] init];
    m->_cb = _cb;
    m->_kind = 2;
    m->_desc = _desc ? [_desc retain] : nil;
    m->_ended = YES;
    if (_err[0]) [m rvRecFail:_err];
    m->_segs = (NSUInteger *)calloc(_nsub ? _nsub : 1, sizeof(NSUInteger));
    if (!m->_segs) [m rvRecFail:"parallel render encoder: out of memory"];
    for (NSUInteger k = 0; k <= _nsub && !m->_err[0]; ++k) {
        PectinV3DRecEncoder *r = k < _nsub ? _subs[k] : _tail;
        if (!r) continue;
        if (r->_err[0]) { [m rvRecFail:r->_err]; break; }
        if (k < _nsub && !r->_ended) {
            char e[120];
            snprintf(e, sizeof(e), "parallel render encoder: sub-encoder %lu was not ended", (unsigned long)k);
            [m rvRecFail:e];
            break;
        }
        if (k < _nsub) m->_segs[m->_nsegs++] = m->_ninv;
        /* the sub-encoder keeps its argument copies: the merged one keeps the sub-encoder */
        if (!rv_rec_grow((void ***)&m->_ids, &m->_nids, &m->_capIds)) { [m rvRecFail:"parallel render encoder: out of memory"]; break; }
        m->_ids[m->_nids++] = [r retain];
        for (NSUInteger i = 0; i < r->_ninv; ++i) {
            if (!rv_rec_grow((void ***)&m->_inv, &m->_ninv, &m->_capInv)) { [m rvRecFail:"parallel render encoder: out of memory"]; break; }
            m->_inv[m->_ninv++] = [r->_inv[i] retain];
        }
    }
    if (rv_cb_defers(_cb)) rv_cb_add_op(_cb, RV_OP_ENCODER, m, 0);
    else rv_rec_replay(m, _cb);
    [m release];
}
@end

static void rv_q_run(PectinV3DCommandQueue *q);
/* A single posted or running consumer per async queue. A parked event never
 * holds a thread. Wakeups only request another scan of the FIFO. */
static void rv_q_worker(void *ctx) {
    PectinV3DCommandQueue *q = ctx;
    @autoreleasepool { rv_q_run(q); }
    [q release];
}
static void rv_q_request(PectinV3DCommandQueue *q) {
    if (!q->_rvSlots) { rv_q_run(q); return; }
    rv_q_lock(q);
    int post = !q->_rvPosted && !q->_rvRunning;
    if (post) q->_rvPosted = 1;
    else q->_rvKick = 1;
    rv_q_unlock(q);
    if (post) dispatch_async_f(dispatch_get_global_queue(0, 0), [q retain], rv_q_worker);
}
static void rv_q_wake(void *ctx, uint64_t v) {
    (void)v;
    PectinV3DCommandQueue *q = (PectinV3DCommandQueue *)ctx;
    rv_q_request(q);
    [q release];
}
/* Runs cb's ops from where it stopped; NO when a wait is not satisfied yet (the queue runs again
 * when the event gets there). */
static void rv_render_barrier(PectinV3DCommandBuffer *cb) {
    if (!mfrp_finish(&cb->_renderTicket) && !cb->_rvErr[0]) {
        const char *why = "";
        cb->_rvErrCode = mfrp_metal_error(cb->_renderTicket.fault, &why);
        snprintf(cb->_rvErr, sizeof(cb->_rvErr), "V3D render pass failed: %s", why);
    }
}

static BOOL rv_cb_step(PectinV3DCommandBuffer *cb, PectinV3DCommandQueue *q) {
    while (cb->_rvPc < cb->_rvNops) {
        struct rv_cb_op *op = &cb->_rvOps[cb->_rvPc];
        if (op->kind != RV_OP_ENCODER || ((PectinV3DRecEncoder *)op->obj)->_kind == 0)
            rv_render_barrier(cb);
        if (op->kind == RV_OP_WAIT) {
            PectinV3DEvent *ev = (PectinV3DEvent *)op->obj;
            if (rv_event_value(ev) < op->value) {
                rv_event_when(ev, op->value, rv_q_wake, [q retain]);
                return NO;
            }
        } else if (op->kind == RV_OP_SIGNAL) {
            rv_event_signal((PectinV3DEvent *)op->obj, op->value, YES);
        } else {
            const double t0 = rv_host_seconds();
            rv_rec_replay((PectinV3DRecEncoder *)op->obj, cb);
            if (cb->_gpuStart == 0.0) cb->_gpuStart = t0;
        }
        [op->obj release];
        op->obj = nil;
        ++cb->_rvPc;
    }
    return YES;
}
@interface PectinV3DCommandBuffer (PectinDefer)
- (void)rvFinishDeferred;
@end
/* Takes cb, the first of its queue, off the list. The list's references to cb and q are the caller's now. */
static void rv_q_pop(PectinV3DCommandQueue *q, PectinV3DCommandBuffer *cb) {
    rv_q_lock(q);
    q->_rvHead = cb->_rvNext;
    if (!q->_rvHead) q->_rvTail = nil;
    cb->_rvNext = nil;
    cb->_rvQueued = NO;
    rv_q_unlock(q);
}
/* Runs the queue's recorded command buffers in order until one waits or is not committed yet (or none is
 * left). One runner at a time; a wake-up while it runs makes it look again. */
static void rv_q_run(PectinV3DCommandQueue *q) {
    rv_q_lock(q);
    if (q->_rvRunning) { q->_rvKick = 1; rv_q_unlock(q); return; }
    [q retain];
    q->_rvPosted = 0;
    q->_rvRunning = 1;
    rv_q_unlock(q);
    for (;;) {
        rv_q_lock(q);
        q->_rvKick = 0;
        PectinV3DCommandBuffer *cb = q->_rvHead;
        if (cb && !cb->_rvReady) cb = nil;
        rv_q_unlock(q);
        /* Bound autorelease lifetime even when producers never let the queue
         * go idle. Recorded ops themselves retain every live argument. */
        BOOL finished = NO;
        if (cb) { @autoreleasepool { finished = rv_cb_step(cb, q); } }
        if (finished) {
            rv_q_pop(q, cb);
            [cb rvFinishDeferred];
            [cb release];
            [q release];
            continue;
        }
        rv_q_lock(q);
        if (q->_rvKick) { rv_q_unlock(q); continue; }
        q->_rvRunning = 0;
        rv_q_unlock(q);
        [q release];
        return;
    }
}

/* ------------------------------------------------------------------------------------------
 * WindowServer's render encoders run ahead of their work
 *
 * WindowServer encodes the desktop on its main thread and has to finish each update before the next refresh. Its
 * render encoders therefore only record their calls. The stream's thread makes the real encoder and repeats them on
 * it, in the order of all encoders and commits. Everything else that WindowServer asks of the driver and that depends
 * on this order first waits for the stream: blits, compute, CPU access to textures.
 *
 * As Metal demands of every client, buffers keep their contents until the command buffer completes. setBytes data and
 * the pass descriptor are copied. Recorded objects are retained until their call has run.
 *
 * A commit is recorded too. WindowServer submits the swap right after it, so the kernel gets to know the picture
 * first (PECTIN_DIRECT_SCANOUT 4) and holds the swap until the picture is in place (5).
 *
 * WindowServer often draws one update in two command buffers. Only the picture after the second one is swapped, so
 * only that one is copied to the display's buffer. The commit waits until it is clear which one it is: either the swap
 * comes, or the same thread begins another encoder.
 * Word "ahead" in pectin_off: everything runs at once. */
struct rv_pass_start {
    PectinV3DTexture *target;   /* retained */
    NSUInteger level, load;
    MTLClearColor clear;
    uint32_t tileW, tileH;
};
static struct rv_pass_start rv_pass_start(id desc) {
    struct rv_pass_start s = { .load = 2, .clear = {0.05, 0.08, 0.16, 1.0} };
    s.tileW = (uint32_t)rv_msg_u(desc, @selector(tileWidth), 0);
    s.tileH = (uint32_t)rv_msg_u(desc, @selector(tileHeight), 0);
    if (!desc || ![desc respondsToSelector:@selector(colorAttachments)]) return s;
    id atts = [desc colorAttachments];
    id att0 = atts ? [atts objectAtIndexedSubscript:0] : nil;
    if (!att0 || ![att0 respondsToSelector:@selector(texture)]) return s;
    pectin_assign_retained((id *)&s.target, [att0 texture], "PectinV3DTexture");
    s.level = rv_msg_u(att0, @selector(level), 0);
    if ([att0 respondsToSelector:@selector(loadAction)]) s.load = [att0 loadAction];
    if ([att0 respondsToSelector:@selector(clearColor)]) s.clear = [att0 clearColor];
    return s;
}
@interface PectinV3DCommandBuffer (PectinAhead)
- (PectinV3DRenderCommandEncoder *)rvEncoder:(const struct rv_pass_start *)start;
- (void)rvCommit;
@end

enum {
    RV_AHEAD_BEGIN = 1, RV_AHEAD_FREE, RV_AHEAD_COMMIT, RV_AHEAD_END, RV_AHEAD_PIPELINE, RV_AHEAD_DEPTH, RV_AHEAD_VIEWPORT,
    RV_AHEAD_SCISSOR, RV_AHEAD_CULL, RV_AHEAD_VBUF, RV_AHEAD_VOFF, RV_AHEAD_VBYTES, RV_AHEAD_FBUF, RV_AHEAD_FOFF,
    RV_AHEAD_FBYTES, RV_AHEAD_FTEX, RV_AHEAD_VTEX, RV_AHEAD_USE, RV_AHEAD_FSAMP, RV_AHEAD_DRAW, RV_AHEAD_INDEXED,
    RV_AHEAD_INSTANCED,
};
/* One recorded encoder. Only the stream's thread uses 'real' while the stream has work. */
struct rv_ahead { PectinV3DCommandBuffer *cb; PectinV3DRenderCommandEncoder *real; void *thread; };
struct rv_ahead_arg { id object; NSUInteger a, b, c, d; NSInteger e; };
struct rv_ahead_bytes { NSUInteger length, index; uint8_t bytes[]; };
struct rv_ahead_picture { uint32_t surface, ticket; void *thread; };   /* thread: that recorded it */
extern void *pthread_self(void);

static void rv_ahead_put(uint32_t kind, struct rv_ahead *h, struct rv_ahead_arg arg, BOOL wake) {
    struct rv_ahead_arg *p = mf_stream_begin(kind, h, sizeof(*p));
    [arg.object retain];
    *p = arg;
    mf_stream_end(wake);
}

static kern_return_t rv_direct_call(uint64_t op, uint32_t sid, uint64_t a, uint64_t b, uint64_t c, uint64_t *out);
static int gAheadRefuse;   /* a held swap failed: this many commits let WindowServer see the result itself */

/* Will the picture of this commit be shown? 1 yes, 0 no, -1 not known yet. */
static int rv_ahead_shown(const struct mf_stream_op *op, const struct rv_ahead_picture *pic) {
    static const struct mf_stream_op *asked;
    static double since;
    /* Looked up first: WindowServer swaps before it begins the next update. */
    const struct mf_stream_op *next = op;
    while ((next = mf_stream_next(next))) {
        if (next->kind == RV_AHEAD_BEGIN && ((const struct rv_ahead *)next->object)->thread == pic->thread) break;
        if (next->kind == RV_AHEAD_COMMIT && ((const struct rv_ahead_picture *)next->data)->thread == pic->thread) break;
    }
    uint64_t out[4] = {0};
    if (rv_direct_call(6, pic->surface, pic->ticket, 0, 0, out) != KERN_SUCCESS || out[0]) { asked = NULL; return 1; }
    if (next) { asked = NULL; return 0; }
    const double now = rv_host_seconds();
    if (asked != op) { asked = op; since = now; }
    /* No swap, no further drawing: show it if the swap still comes. */
    if (!mf_stream_awaited() && now - since < 0.004) return -1;
    asked = NULL;
    return 1;
}

static bool rv_ahead_do(const struct mf_stream_op *op) {
    struct rv_ahead *h = op->object;
    if (op->kind == RV_AHEAD_BEGIN) {
        @autoreleasepool { h->real = [h->cb rvEncoder:(const struct rv_pass_start *)op->data]; }
        return true;
    }
    if (op->kind == RV_AHEAD_FREE) {
        @autoreleasepool { [h->real release]; [h->cb release]; }
        free(h);
        return true;
    }
    if (op->kind == RV_AHEAD_COMMIT) {
        PectinV3DCommandBuffer *cb = op->object;
        const struct rv_ahead_picture pic = *(const struct rv_ahead_picture *)op->data;
        if (pic.ticket && !rv_off_word("firstcopy")) {
            const int shown = rv_ahead_shown(op, &pic);
            if (shown < 0) return false;
            cb->_aheadGoesOn = !shown;
        }
        @autoreleasepool { [cb rvCommit]; [cb release]; }
        if (pic.ticket) {
            const kern_return_t kr = rv_direct_call(5, pic.surface, pic.ticket, 0, 0, NULL);
            if (kr != KERN_SUCCESS) {
                __atomic_store_n(&gAheadRefuse, 60, __ATOMIC_RELAXED);
                PECTIN_PRESENT_LOG("held swap of surface %u failed: 0x%x", pic.surface, kr);
            }
        }
        return true;
    }
    PectinV3DRenderCommandEncoder *e = h->real;
    const struct rv_ahead_arg *p = (const void *)op->data;
    const struct rv_ahead_bytes *v = (const void *)op->data;
    switch (op->kind) {
    case RV_AHEAD_END: @autoreleasepool { [e endEncoding]; } return true;
    case RV_AHEAD_VIEWPORT: [e setViewport:*(const MTLViewport *)op->data]; return true;
    case RV_AHEAD_SCISSOR: [e setScissorRect:*(const MTLScissorRect *)op->data]; return true;
    case RV_AHEAD_VBYTES: [e setVertexBytes:v->bytes length:v->length atIndex:v->index]; return true;
    case RV_AHEAD_FBYTES: [e setFragmentBytes:v->bytes length:v->length atIndex:v->index]; return true;
    case RV_AHEAD_CULL: [e setCullMode:p->a]; return true;
    case RV_AHEAD_VOFF: [e setVertexBufferOffset:p->a atIndex:p->b]; return true;
    case RV_AHEAD_FOFF: [e setFragmentBufferOffset:p->a atIndex:p->b]; return true;
    case RV_AHEAD_DRAW:
        @autoreleasepool { [e drawPrimitives:p->a vertexStart:p->b vertexCount:p->c]; }
        return true;
    case RV_AHEAD_PIPELINE: [e setRenderPipelineState:p->object]; break;
    case RV_AHEAD_DEPTH: [e setDepthStencilState:p->object]; break;
    case RV_AHEAD_VBUF: [e setVertexBuffer:(PectinV3DBuffer *)p->object offset:p->a atIndex:p->b]; break;
    case RV_AHEAD_FBUF: [e setFragmentBuffer:(PectinV3DBuffer *)p->object offset:p->a atIndex:p->b]; break;
    case RV_AHEAD_FTEX: [e setFragmentTexture:p->object atIndex:p->a]; break;
    case RV_AHEAD_VTEX: [e setVertexTexture:p->object atIndex:p->a]; break;
    case RV_AHEAD_USE: [e useResource:p->object usage:p->a]; break;
    case RV_AHEAD_FSAMP: [e setFragmentSamplerState:p->object atIndex:p->a]; break;
    case RV_AHEAD_INDEXED:
        @autoreleasepool {
            [e drawIndexedPrimitives:p->a indexCount:p->b indexType:p->c indexBuffer:p->object indexBufferOffset:p->d];
        }
        break;
    case RV_AHEAD_INSTANCED:
        @autoreleasepool {
            [e drawIndexedPrimitives:p->a indexCount:p->b indexType:p->c indexBuffer:p->object indexBufferOffset:p->d
                       instanceCount:1 baseVertex:p->e baseInstance:0];
        }
        break;
    }
    [p->object release];
    return true;
}

static bool rv_ahead_run(const struct mf_stream_op *op) {
    const double start = PECTIN_GRAPHICS_DIAGNOSTICS ? rv_host_seconds() : 0;
    const uint32_t kind = op->kind;
    const bool done = rv_ahead_do(op);
    if (PECTIN_GRAPHICS_DIAGNOSTICS && rv_host_seconds() - start > 0.1) {
        static int logs;
        if (logs < 60) { ++logs; PECTIN_PRESENT_LOG("recorded call %u took %.0f ms", kind, (rv_host_seconds() - start) * 1e3); }
    }
    return done;
}

/* The IOSurfaces that a command buffer's GPU work reads or writes count as in use until the command buffer
 * completes, as IOGPU's fences keep them (IOGPU::createIOFence, IOSurface::createFenceWithTransaction). WindowServer's
 * recorded work runs after its commit, so a pool must not hand such a surface back to its producer before that. */
static void *rv_object_surface(id o) {
    if (o && pectin_is_cls(o, "PectinV3DTexture")) return rv_tex_surface((PectinV3DTexture *)o);
    if (o && pectin_is_cls(o, "PectinV3DBuffer")) return ((PectinV3DBuffer *)o)->_iosurface;
    return NULL;
}
static void rv_cb_hold(PectinV3DCommandBuffer *cb, id o) {
    void *surface = rv_object_surface(o);
    if (!surface) return;
    for (int i = 0; i < cb->_rvHeldCount; ++i) if (cb->_rvHeld[i] == surface) return;
    if (cb->_rvHeldCount == cb->_rvHeldCap) {
        const int cap = cb->_rvHeldCap ? 2 * cb->_rvHeldCap : 8;
        void **held = realloc(cb->_rvHeld, (size_t)cap * sizeof(*held));
        if (!held) __builtin_trap();
        cb->_rvHeld = held;
        cb->_rvHeldCap = cap;
    }
    CFRetain(surface);
    IOSurfaceIncrementUseCount(surface);
    cb->_rvHeld[cb->_rvHeldCount++] = surface;
}
static void rv_cb_release_held(PectinV3DCommandBuffer *cb) {
    for (int i = 0; i < cb->_rvHeldCount; ++i) {
        IOSurfaceDecrementUseCount(cb->_rvHeld[i]);
        CFRelease(cb->_rvHeld[i]);
    }
    free(cb->_rvHeld);
    cb->_rvHeld = NULL;
    cb->_rvHeldCount = cb->_rvHeldCap = 0;
}

@interface PectinV3DAheadEncoder : NSObject {
@public
    struct rv_ahead *_h;
    NSString *_label;
}
- (instancetype)initWithCommandBuffer:(PectinV3DCommandBuffer *)cb start:(const struct rv_pass_start *)start;
@end
@implementation PectinV3DAheadEncoder
/* Takes over the target's reference. nil: calls cannot be recorded. */
- (instancetype)initWithCommandBuffer:(PectinV3DCommandBuffer *)cb start:(const struct rv_pass_start *)start {
    self = [super init];
    if (!self || !mf_stream_start(rv_ahead_run) || !(_h = calloc(1, sizeof(*_h)))) {
        [self release];
        return nil;
    }
    _h->cb = [cb retain];
    _h->thread = pthread_self();
    cb->_aheadUsed = YES;
    rv_cb_hold(cb, start->target);
    PectinV3DTexture *t = start->target;
    if (t && t->_iosurface && pectin_surface_kind(t) == 1) cb->_aheadSurface = IOSurfaceGetID(t->_iosurface);
    if (!cb->_rvCapture && rv_tex_is_capture(t)) cb->_rvCapture = [t retain];
    *(struct rv_pass_start *)mf_stream_begin(RV_AHEAD_BEGIN, _h, sizeof(*start)) = *start;
    mf_stream_end(YES);
    return self;
}
- (void)dealloc {
    if (_h) {
        (void)mf_stream_begin(RV_AHEAD_FREE, _h, 0);
        mf_stream_end(NO);
    }
    [_label release];
    [super dealloc];
}
/* Calls without a recorded form run on the real encoder, after everything recorded so far. */
- (id)rvReal {
    mf_stream_drain();
    return _h->real;
}
- (id)forwardingTargetForSelector:(SEL)sel {
    static int logs;
    if (logs < 16) { ++logs; PECTIN_PRESENT_LOG("encoder call not recorded: %s", sel_getName(sel)); }
    return [self rvReal];
}
- (BOOL)respondsToSelector:(SEL)sel {
    if ([super respondsToSelector:sel]) return YES;
    id c = objc_getClass("PectinV3DRenderCommandEncoder");
    return [c instancesRespondToSelector:sel];
}
- (BOOL)conformsToProtocol:(Protocol *)aProtocol {
    const char *pn = aProtocol ? protocol_getName(aProtocol) : "";
    if (pn && (strcmp(pn, "MTLRenderCommandEncoder") == 0 || strcmp(pn, "MTLCommandEncoder") == 0)) return YES;
    return [super conformsToProtocol:aProtocol];
}
- (uint64_t)globalTraceObjectID { return (uint64_t)(uintptr_t)self; }
- (id)device { return _h->cb->_device; }
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)l { [l retain]; [_label release]; _label = l; }
- (void)setRenderPipelineState:(id)pso { rv_ahead_put(RV_AHEAD_PIPELINE, _h, (struct rv_ahead_arg){ .object = pso }, NO); }
- (void)setDepthStencilState:(id)dss { rv_ahead_put(RV_AHEAD_DEPTH, _h, (struct rv_ahead_arg){ .object = dss }, NO); }
- (void)setViewport:(MTLViewport)vp {
    *(MTLViewport *)mf_stream_begin(RV_AHEAD_VIEWPORT, _h, sizeof(vp)) = vp;
    mf_stream_end(NO);
}
- (void)setViewports:(const MTLViewport *)v count:(NSUInteger)c { if (v && c) [self setViewport:v[0]]; }
- (void)setScissorRect:(MTLScissorRect)rc {
    *(MTLScissorRect *)mf_stream_begin(RV_AHEAD_SCISSOR, _h, sizeof(rc)) = rc;
    mf_stream_end(NO);
}
- (void)setScissorRects:(const MTLScissorRect *)r count:(NSUInteger)c { if (r && c) [self setScissorRect:r[0]]; }
- (void)setCullMode:(NSUInteger)mode { rv_ahead_put(RV_AHEAD_CULL, _h, (struct rv_ahead_arg){ .a = mode }, NO); }
static BOOL rv_ahead_bytes(uint32_t kind, struct rv_ahead *h, const void *bytes, NSUInteger len, NSUInteger idx) {
    if (!bytes || !len) return YES;   /* the encoder ignores them */
    struct rv_ahead_bytes *p = len > UINT32_MAX ? NULL : mf_stream_begin(kind, h, sizeof(*p) + len);
    if (!p) return NO;
    p->length = len;
    p->index = idx;
    memcpy(p->bytes, bytes, len);
    mf_stream_end(NO);
    return YES;
}
- (void)setVertexBytes:(const void *)bytes length:(NSUInteger)len atIndex:(NSUInteger)idx {
    if (!rv_ahead_bytes(RV_AHEAD_VBYTES, _h, bytes, len, idx)) [[self rvReal] setVertexBytes:bytes length:len atIndex:idx];
}
- (void)setFragmentBytes:(const void *)bytes length:(NSUInteger)len atIndex:(NSUInteger)idx {
    if (!rv_ahead_bytes(RV_AHEAD_FBYTES, _h, bytes, len, idx)) [[self rvReal] setFragmentBytes:bytes length:len atIndex:idx];
}
- (void)setVertexBuffer:(id)buf offset:(NSUInteger)off atIndex:(NSUInteger)idx {
    rv_cb_hold(_h->cb, buf);
    rv_ahead_put(RV_AHEAD_VBUF, _h, (struct rv_ahead_arg){ .object = buf, .a = off, .b = idx }, NO);
}
- (void)setVertexBufferOffset:(NSUInteger)off atIndex:(NSUInteger)idx {
    rv_ahead_put(RV_AHEAD_VOFF, _h, (struct rv_ahead_arg){ .a = off, .b = idx }, NO);
}
- (void)setVertexBuffers:(const id *)b offsets:(const NSUInteger *)o withRange:(NSRange)r {
    for (NSUInteger i = 0; i < r.length; ++i) [self setVertexBuffer:(b ? b[i] : nil) offset:(o ? o[i] : 0) atIndex:r.location + i];
}
- (void)setFragmentBuffer:(id)buf offset:(NSUInteger)off atIndex:(NSUInteger)idx {
    rv_cb_hold(_h->cb, buf);
    rv_ahead_put(RV_AHEAD_FBUF, _h, (struct rv_ahead_arg){ .object = buf, .a = off, .b = idx }, NO);
}
- (void)setFragmentBufferOffset:(NSUInteger)off atIndex:(NSUInteger)idx {
    rv_ahead_put(RV_AHEAD_FOFF, _h, (struct rv_ahead_arg){ .a = off, .b = idx }, NO);
}
- (void)setFragmentBuffers:(const id *)b offsets:(const NSUInteger *)o withRange:(NSRange)r {
    for (NSUInteger i = 0; i < r.length; ++i) [self setFragmentBuffer:(b ? b[i] : nil) offset:(o ? o[i] : 0) atIndex:r.location + i];
}
- (void)setFragmentTexture:(id)t atIndex:(NSUInteger)i {
    rv_cb_hold(_h->cb, t);
    rv_ahead_put(RV_AHEAD_FTEX, _h, (struct rv_ahead_arg){ .object = t, .a = i }, NO);
}
- (void)setFragmentTextures:(const id *)t withRange:(NSRange)r {
    for (NSUInteger i = 0; i < r.length && r.location + i < PECTIN_FRAGMENT_TEXTURES; ++i)
        [self setFragmentTexture:(t ? t[i] : nil) atIndex:r.location + i];
}
- (void)setVertexTexture:(id)t atIndex:(NSUInteger)i {
    rv_cb_hold(_h->cb, t);
    rv_ahead_put(RV_AHEAD_VTEX, _h, (struct rv_ahead_arg){ .object = t, .a = i }, NO);
}
- (void)setVertexTextures:(const id *)t withRange:(NSRange)r {
    for (NSUInteger i = 0; i < r.length && r.location + i < PECTIN_VERTEX_TEXTURES; ++i)
        [self setVertexTexture:(t ? t[i] : nil) atIndex:r.location + i];
}
- (void)useResource:(id)o usage:(NSUInteger)u {
    rv_cb_hold(_h->cb, o);
    if (o) rv_ahead_put(RV_AHEAD_USE, _h, (struct rv_ahead_arg){ .object = o, .a = u }, NO);
}
- (void)useResource:(id)o usage:(NSUInteger)u stages:(NSUInteger)st { (void)st; [self useResource:o usage:u]; }
- (void)useResources:(const id *)o count:(NSUInteger)c usage:(NSUInteger)u {
    for (NSUInteger i = 0; o && i < c; ++i) [self useResource:o[i] usage:u];
}
- (void)useResources:(const id *)o count:(NSUInteger)c usage:(NSUInteger)u stages:(NSUInteger)st {
    (void)st; [self useResources:o count:c usage:u];
}
- (void)setFragmentSamplerState:(id)s atIndex:(NSUInteger)i {
    rv_ahead_put(RV_AHEAD_FSAMP, _h, (struct rv_ahead_arg){ .object = s, .a = i }, NO);
}
- (void)setFragmentSamplerState:(id)s lodMinClamp:(float)lmin lodMaxClamp:(float)lmax atIndex:(NSUInteger)i {
    (void)lmin; (void)lmax; [self setFragmentSamplerState:s atIndex:i];
}
- (void)setFragmentSamplerStates:(const id *)s withRange:(NSRange)r {
    for (NSUInteger i = 0; i < r.length; ++i) [self setFragmentSamplerState:(s ? s[i] : nil) atIndex:r.location + i];
}
- (void)setFragmentTexture:(id)tex atTextureIndex:(NSUInteger)ti samplerState:(id)s atSamplerIndex:(NSUInteger)si {
    [self setFragmentTexture:tex atIndex:ti];
    [self setFragmentSamplerState:s atIndex:si];
}
/* Instance counts mean nothing to WindowServer's encoder. */
- (void)drawPrimitives:(NSUInteger)pt vertexStart:(NSUInteger)vs vertexCount:(NSUInteger)vc {
    rv_ahead_put(RV_AHEAD_DRAW, _h, (struct rv_ahead_arg){ .a = pt, .b = vs, .c = vc }, YES);
}
- (void)drawPrimitives:(NSUInteger)pt vertexStart:(NSUInteger)vs vertexCount:(NSUInteger)vc instanceCount:(NSUInteger)ic {
    (void)ic; [self drawPrimitives:pt vertexStart:vs vertexCount:vc];
}
- (void)drawPrimitives:(NSUInteger)pt vertexStart:(NSUInteger)vs vertexCount:(NSUInteger)vc instanceCount:(NSUInteger)ic
          baseInstance:(NSUInteger)bi {
    (void)ic; (void)bi; [self drawPrimitives:pt vertexStart:vs vertexCount:vc];
}
- (void)drawIndexedPrimitives:(NSUInteger)pt indexCount:(NSUInteger)ic indexType:(NSUInteger)it indexBuffer:(id)ib
            indexBufferOffset:(NSUInteger)ibo {
    rv_ahead_put(RV_AHEAD_INDEXED, _h, (struct rv_ahead_arg){ .object = ib, .a = pt, .b = ic, .c = it, .d = ibo }, YES);
}
- (void)drawIndexedPrimitives:(NSUInteger)pt indexCount:(NSUInteger)ic indexType:(NSUInteger)it indexBuffer:(id)ib
            indexBufferOffset:(NSUInteger)ibo instanceCount:(NSUInteger)n {
    (void)n; [self drawIndexedPrimitives:pt indexCount:ic indexType:it indexBuffer:ib indexBufferOffset:ibo];
}
- (void)drawIndexedPrimitives:(NSUInteger)pt indexCount:(NSUInteger)ic indexType:(NSUInteger)it indexBuffer:(id)ib
            indexBufferOffset:(NSUInteger)ibo instanceCount:(NSUInteger)n baseVertex:(NSInteger)bv
                 baseInstance:(NSUInteger)bi {
    (void)n; (void)bi;
    rv_ahead_put(RV_AHEAD_INSTANCED, _h, (struct rv_ahead_arg){ .object = ib, .a = pt, .b = ic, .c = it, .d = ibo, .e = bv }, YES);
}
/* WindowServer's encoder ignores these */
- (void)setFrontFacingWinding:(NSUInteger)w { (void)w; }
- (void)setBlendColorRed:(float)r green:(float)g blue:(float)b alpha:(float)a { (void)r; (void)g; (void)b; (void)a; }
- (void)setDepthBias:(float)db slopeScale:(float)ss clamp:(float)cl { (void)db; (void)ss; (void)cl; }
- (void)setTriangleFillMode:(NSUInteger)m { (void)m; }
- (void)setDepthClipMode:(NSUInteger)m { (void)m; }
- (void)setStencilReferenceValue:(uint32_t)v { (void)v; }
- (void)setStencilFrontReferenceValue:(uint32_t)f backReferenceValue:(uint32_t)b { (void)f; (void)b; }
- (void)setVertexSamplerState:(id)s atIndex:(NSUInteger)i { (void)s; (void)i; }
- (void)setVertexSamplerStates:(const id *)s withRange:(NSRange)r { (void)s; (void)r; }
- (void)useHeap:(id)h { (void)h; }
- (void)useHeap:(id)h stages:(NSUInteger)st { (void)h; (void)st; }
- (void)pushDebugGroup:(NSString *)s { (void)s; }
- (void)popDebugGroup { }
- (void)insertDebugSignpost:(NSString *)s { (void)s; }
- (void)endEncoding {
    (void)mf_stream_begin(RV_AHEAD_END, _h, 0);
    mf_stream_end(YES);
}
@end

static BOOL rv_ahead_on(void) { return gIsWindowServer && gDev.displayDirectedSwaps && !rv_off_word("ahead"); }
/* WindowServer may be this many commits ahead. An update of the desktop has one or two. */
#define RV_AHEAD_COMMITS 3u
static void rv_ahead_commit(PectinV3DCommandBuffer *cb) {
    static uint64_t sent[RV_AHEAD_COMMITS];
    static uint32_t n;
    static uint32_t lock;
    struct rv_ahead_picture pic = { .surface = cb->_aheadSurface, .thread = pthread_self() };
    if (pic.surface && __atomic_load_n(&gAheadRefuse, __ATOMIC_RELAXED) > 0) {
        __atomic_fetch_sub(&gAheadRefuse, 1, __ATOMIC_RELAXED);
    } else if (pic.surface) {
        uint64_t out[4] = {0};
        if (rv_direct_call(4, pic.surface, 0, 0, 0, out) == KERN_SUCCESS) pic.ticket = (uint32_t)out[0];
    }
    __atomic_store_n(&cb->_status, (NSUInteger)2, __ATOMIC_RELEASE);
    __atomic_store_n(&cb->_rvOverlap, 1, __ATOMIC_RELEASE);
    *(struct rv_ahead_picture *)mf_stream_begin(RV_AHEAD_COMMIT, [cb retain], sizeof(pic)) = pic;
    mf_stream_end(YES);
    /* Without a ticket the swap that follows needs the picture itself. */
    if (pic.surface && !pic.ticket) { mf_stream_drain(); return; }
    os_unfair_lock_lock(&lock);
    const uint64_t oldest = sent[n % RV_AHEAD_COMMITS];
    sent[n++ % RV_AHEAD_COMMITS] = mf_stream_position();
    os_unfair_lock_unlock(&lock);
    mf_stream_wait(oldest);
}

@implementation PectinV3DCommandBuffer
PECTIN_APP_FALLBACK("command buffer")
- (void)rvUnsupported:(const char *)m {
    if (_status < 2 && !_rvErr[0]) snprintf(_rvErr, sizeof(_rvErr), "%s", m);
    static int sLogs = 0;
    if (sLogs < 20) { ++sLogs; pectin_public_log(m); }
}
- (void)dealloc {
    mfrp_finish(&_renderTicket);
    rv_handlers_free(_scheduled);
    rv_handlers_free(_completed);
    rv_handlers_free(_committed);
    for (int i = 0; i < _sigCount; ++i) if (_sigEv[i]) [_sigEv[i] release];
    if (_label) [_label release];
    if (_presentTex) { [_presentTex release]; _presentTex = nil; }
    if (_userDict) { [_userDict release]; _userDict = nil; }
    for (int i = 0; i < _rvDrawableCount; ++i) [_rvDrawables[i].drawable release];
    free(_rvDrawables);
    for (int i = 0; i < _rvNops; ++i) if (_rvOps[i].obj) [_rvOps[i].obj release];
    free(_rvOps);
    [_rvCapture release];
    rv_cb_undefer_count(self); /* recorded but never committed */
    rv_cb_release_held(self);
    if (_rvCompletedGroup) {
        dispatch_release(_rvScheduledGroup);
        dispatch_release(_rvCompletedGroup);
        [_queue release];
    }
    [super dealloc];
}
- (id)userDictionary {
    if (!_userDict) {
        id cls = objc_getClass("NSMutableDictionary");
        if (cls) _userDict = [[cls alloc] init];
    }
    return _userDict;
}
/* MTLCommandBufferErrorOptionEncoderExecutionStatus asks for per-encoder detail in -error; the
 * error here names the failing command itself */
- (NSUInteger)errorOptions { return _rvErrorOptions; }
- (void)setErrorOptions:(NSUInteger)o { _rvErrorOptions = o; }
- (void)pushDebugGroup:(NSString *)s { (void)s; }
- (void)popDebugGroup { }
/* residency sets: every allocation of this device is in GPU memory while it exists (and the device
 * makes no residency sets: -newResidencySetWithDescriptor:error: is not implemented) */
- (void)useResidencySet:(id)r { (void)r; }
- (void)useResidencySets:(const id *)r count:(NSUInteger)c { (void)r; (void)c; }
/* shader logging (os_log in a function) is not translated, so no command buffer has logs: an empty
 * container (it enumerates nothing) */
- (id)logs {
    id cls = objc_getClass("NSArray");
    return cls ? ((id (*)(id, SEL))objc_msgSend)(cls, @selector(array)) : nil;
}
- (id)blitCommandEncoder {
    if (gIsWindowServer) {
        mf_stream_drain();
        _aheadLeft = YES;
        mfrp_desktop_barrier();
    }
    rv_render_barrier(self);
    PECTIN_TRACE("blitEnc");
    if (rv_cb_defers(self)) return rv_rec_make(self, 0, nil);
    PectinV3DBlitCommandEncoder *e = [[PectinV3DBlitCommandEncoder alloc] init];
    e->_cb = self;
    return [e autorelease];
}
- (id)blitCommandEncoderWithDescriptor:(id)desc { (void)desc; return [self blitCommandEncoder]; }
- (id)computeCommandEncoder {
    if (gIsWindowServer) {
        mf_stream_drain();
        _aheadLeft = YES;
    }
    if (rv_cb_defers(self)) return rv_rec_make(self, 1, nil);
    PectinV3DComputeCommandEncoder *e = [[PectinV3DComputeCommandEncoder alloc] init];
    e->_cb = self;
    return [e autorelease];
}
- (id)computeCommandEncoderWithDispatchType:(NSUInteger)dt {
    id e = [self computeCommandEncoder];
    if (e && pectin_is_cls(e, "PectinV3DComputeCommandEncoder")) ((PectinV3DComputeCommandEncoder *)e)->_dispatchType = dt;
    else if (e) rv_rec_set_dispatch_type(e, dt);
    return e;
}
/* the descriptor's dispatch type; its counter sample buffer attachments cannot be set (the device
 * has no counter sets) */
- (id)computeCommandEncoderWithDescriptor:(id)desc {
    const NSUInteger dt = desc && [desc respondsToSelector:@selector(dispatchType)]
                              ? ((NSUInteger (*)(id, SEL))objc_msgSend)(desc, @selector(dispatchType)) : 0;
    return [self computeCommandEncoderWithDispatchType:dt];
}
static int gPectinCommitLog = 0;
- (id)parallelRenderCommandEncoderWithDescriptor:(id)desc {
    if (!gDev.isWindowServer) {
        PectinV3DParallelRenderEncoder *p = [[PectinV3DParallelRenderEncoder alloc] init];
        p->_cb = self;
        p->_desc = desc ? [desc copy] : nil; /* Metal copies the pass descriptor */
        p->_tail = [[PectinV3DRecEncoder alloc] init];
        p->_tail->_cb = self;
        p->_tail->_kind = 2;
        return [p autorelease];
    }
    /* WindowServer: as before (no parallel encoders there) */
    (void)desc;
    if (gPectinStubLogCount < 96) {
        ++gPectinStubLogCount;
        pectin_public_log("STUB -[PectinV3DCommandBuffer parallelRenderCommandEncoderWithDescriptor:]");
        pectin_record(&stub_log, "STUB -[PectinV3DCommandBuffer parallelRenderCommandEncoderWithDescriptor:]");
    }
    return nil;
}
- (id)renderCommandEncoderWithDescriptor:(id)desc {
    /* applications draw with their own (AIR) render pipelines */
    if (!gDev.isWindowServer) {
        if (rv_cb_defers(self)) return rv_rec_make(self, 2, desc);
        return [[[PectinV3DAppRenderEncoder alloc] initWithCommandBuffer:self device:_device descriptor:desc] autorelease];
    }
    struct rv_pass_start start = rv_pass_start(desc);
    if (rv_ahead_on()) {
        id e = [[PectinV3DAheadEncoder alloc] initWithCommandBuffer:self start:&start];
        if (e) return [e autorelease];
    }
    mf_stream_drain();
    _aheadLeft = YES;
    return [[self rvEncoder:&start] autorelease];
}
/* The encoder of a pass. Takes over the target's reference. */
- (PectinV3DRenderCommandEncoder *)rvEncoder:(const struct rv_pass_start *)start {
    PectinV3DRenderCommandEncoder *e = [[PectinV3DRenderCommandEncoder alloc] init];
    e->_cb = self;
    e->_tileW = start->tileW;
    e->_tileH = start->tileH;
    if (!_aheadUsed && !_rvCapture && rv_tex_is_capture(start->target)) _rvCapture = [start->target retain];
    {
        {
            PectinV3DTexture *tex = e->_colorTex = start->target;
            /* Metal selects a single image of the attachment. Use the same
             * level view for clears, bounds, alias checks and render output.
             * A blur pyramid reads one level while drawing the next. */
            const NSUInteger level = start->level;
            if (tex && level && tex->_rvKind == RV_TEX_2D) {
                PectinV3DTexture *image = [tex rvViewWithPixelFormat:tex->_pixelFormat
                    textureType:rv_kind_mtl(tex->_rvKind) levels:(NSRange){level, 1}
                    slices:(NSRange){0, 1} swizzle:RV_SWIZZLE_IDENTITY];
                if (!image) {
                    if (!_rvErr[0]) snprintf(_rvErr, sizeof(_rvErr), "Invalid render target level %lu", (unsigned long)level);
                    [e release];
                    return nil;
                }
                [tex release];
                tex = e->_colorTex = image;
            }
            const int presentRank = pectin_present_rank(tex);
            if (pectin_frame_trace() && tex && tex->_iosurface) {
                NSUInteger la0 = start->load;
                PECTIN_FRAME_APPEND("RT %lux%lu pf=%lu sid=%u load=%lu rank=%d\n",
                                   (unsigned long)tex->_width, (unsigned long)tex->_height,
                                   (unsigned long)tex->_pixelFormat, (unsigned)IOSurfaceGetID(tex->_iosurface),
                                   (unsigned long)la0, presentRank);
            }
            if (presentRank == 0) pectin_note_present_reject(tex, "render");
            /* Last display-sized target of the command buffer wins (WindowServer finishes a frame
             * on the display surface); a lower-ranked candidate never replaces a better one. */
            if (presentRank > 0 && presentRank >= _presentRank) {
                if (_presentTex) [_presentTex release];
                _presentTex = [tex retain];
                _presentRank = presentRank;
            }
            PECTIN_TRACE("renderEnc tex=%p %lux%lu pf=%lu p=%lu len=%lu io=%p",
                        tex, tex ? (unsigned long)tex->_width : 0UL, tex ? (unsigned long)tex->_height : 0UL,
                        tex ? (unsigned long)tex->_pixelFormat : 0UL, tex ? (unsigned long)tex->_pitch : 0UL,
                        tex ? (unsigned long)tex->_bytesLen : 0UL, tex ? tex->_iosurface : NULL);
            if (tex && tex->_contents && tex->_pitch && tex->_bytesLen) {
                tex->_srcKind |= 8;
                NSUInteger loadAct = start->load;
                MTLClearColor cc = start->clear;
                uint32_t bgra = ((uint32_t)(clamp01((float)cc.alpha) * 255.0f) << 24) |
                                ((uint32_t)(clamp01((float)cc.red)   * 255.0f) << 16) |
                                ((uint32_t)(clamp01((float)cc.green) * 255.0f) << 8)  |
                                ((uint32_t)(clamp01((float)cc.blue)  * 255.0f));
                NSUInteger bpp = pectin_bpp(tex->_pixelFormat);
                /* Client 3D Metal apps (PECTIN_METAL_APP): open a real batched Hardware V3D 7.1.7 3D pass! */
                static int sMetalApp = -1;
                if (__atomic_load_n(&sMetalApp, __ATOMIC_RELAXED) < 0)
                    __atomic_store_n(&sMetalApp, getenv("PECTIN_METAL_APP") != NULL, __ATOMIC_RELAXED);
                if (!gIsWindowServer && __atomic_load_n(&sMetalApp, __ATOMIC_RELAXED) &&
                    gDev.hwCtx.initialized && bpp == 4 && (tex->_pitch & 3u) == 0) {
                    uint32_t dstVa = pectin_tex_ensure_gpu_va(tex);
                    const PectinRenderTarget target = {
                        .address = dstVa, .handle = tex->_boHandle, .width = tex->_width,
                        .height = tex->_height, .pitch = tex->_pitch, .clear = bgra,
                        .load = loadAct == 1, .depth = true,
                    };
                    if (pectin_begin_pass(&gDev.hwCtx, target)) {
                        e->_hwPassActive = YES;
                    }
                }
                if (!e->_hwPassActive && loadAct == 2 /* MTLLoadActionClear */) {
                    PECTIN_TRACE("renderEnc clear bpp=%lu bgra=0x%x", (unsigned long)bpp, bgra);
                    PECTIN_SHELL_LOG("renderEnc clear %lux%lu(p%lu,io=%p) bgra=0x%08x",
                                   (unsigned long)tex->_width, (unsigned long)tex->_height,
                                   (unsigned long)tex->_pixelFormat, tex->_iosurface, bgra);
                    if (gIsWindowServer && rv_gpu_clear(tex, (float)cc.red, (float)cc.green, (float)cc.blue, (float)cc.alpha)) {
                        rv_cs_mark(tex->_contents, 0);
                    } else {
                        mfrp_desktop_barrier();
                        mfws_flush();
                        if (bpp == 4 && (!gDev.useHwBo || !v3d_hw_rcl_clear_bgra(_conn, tex, bgra, &_gpuDurationSec))) {
                            rv_tex_sync_for_cpu(tex);
                            fill_texture(tex, 0, 0, tex->_width, tex->_height, bgra, NO);
                            rv_tex_mark_cpu_wrote(tex);
                            e->_cpuWrote = YES;
                            if (tex == _presentTex) _cpuWrotePresent = YES;
                        } else if (bpp == 8) {
                            rv_tex_sync_for_cpu(tex);
                            fill_texture(tex, 0, 0, tex->_width, tex->_height, bgra, NO);
                            rv_tex_mark_cpu_wrote(tex);
                            e->_cpuWrote = YES;
                            if (tex == _presentTex) _cpuWrotePresent = YES;
                        } else if (bpp != 4) {
                            rv_tex_sync_for_cpu(tex);
                            NSUInteger clen = tex->_height * tex->_pitch;
                            if (clen > tex->_bytesLen) clen = tex->_bytesLen;
                            memset(tex->_contents, 0, clen);
                            rv_tex_mark_cpu_wrote(tex);
                            e->_cpuWrote = YES;
                            if (tex == _presentTex) _cpuWrotePresent = YES;
                        }
                    }
                    PECTIN_TRACE("renderEnc clear OK");
                }
            }
        }
    }
    return e;
}
- (void)enqueue {
    PECTIN_TRACE("cb enqueue");
    if (_status >= 1) return;
    PectinV3DCommandQueue *q = (PectinV3DCommandQueue *)_queue;
    if (!gIsWindowServer && q) {
        if (_rvCompletedGroup) dispatch_semaphore_wait(q->_rvSlots, ~(uint64_t)0);
        [self retain];
        [q retain];
        rv_q_lock(q);
        _rvQueued = YES;
        if (q->_rvTail) q->_rvTail->_rvNext = self; else q->_rvHead = self;
        q->_rvTail = self;
        rv_q_unlock(q);
    }
    _status = 1;
}
- (void)addScheduledHandler:(void (^)(id))block {
    PECTIN_TRACE("cb addSched blk=%p st=%lu", block, (unsigned long)_status);
    if (!block) return;
    if (_status >= 3) { pectin_invoke_block1((id)block, self); return; }
    rv_handlers_add(&_scheduled, (id)block);
}
- (void)addCompletedHandler:(void (^)(id))block {
    PECTIN_TRACE("cb addDone blk=%p st=%lu", block, (unsigned long)_status);
    if (!block) return;
    while (__atomic_load_n(&_rvOverlap, __ATOMIC_ACQUIRE))
        os_sync_wait_on_address(&_rvOverlap, 1, sizeof(_rvOverlap), PECTIN_SYNC_WAIT_NONE);   /* committed, its GPU job still runs */
    if (_status >= 4) { pectin_invoke_block1((id)block, self); return; }
    rv_handlers_add(&_completed, (id)block);
}
- (void)addCommittedHandler:(void (^)(id))block {
    if (!block) return;
    if (gIsWindowServer) { [self addCompletedHandler:block]; return; }
    /* applications: runs when the command buffer is committed (status Committed) */
    if (_status >= 2) { pectin_invoke_block1((id)block, self); return; }
    rv_handlers_add(&_committed, (id)block);
}
- (void)encodeSignalEvent:(id)ev value:(uint64_t)val {
    if (gIsWindowServer) {
        mf_stream_drain();
        _aheadLeft = YES;
    }
    rv_render_barrier(self);
    PECTIN_TRACE("cb sigEv ev=%p val=%llu", ev, (unsigned long long)val);
    if (ev && strcmp(object_getClassName(ev), "PectinV3DEvent") == 0 && _status < 2 && rv_cb_defers(self)) {
        /* in order with the recorded work (it may be waited for later in this command buffer) */
        rv_cb_add_op(self, RV_OP_SIGNAL, ev, val);
        return;
    }
    if (ev && strcmp(object_getClassName(ev), "PectinV3DEvent") == 0) {
        /* Clients (QuartzCore's buffer pools) recycle memory once the event reaches the value; it
         * must not be signalled before this command buffer has executed (commit). */
        if (_status >= 2 || _sigCount >= 16) {
            rv_event_signal((PectinV3DEvent *)ev, val, NO);
        } else {
            _sigEv[_sigCount] = [ev retain];
            _sigVal[_sigCount] = val;
            ++_sigCount;
        }
    }
}
/* The work of a command buffer runs while it is encoded (each encoder at -endEncoding), so a wait
 * whose value has been reached costs nothing. An application's wait for a value not reached yet
 * makes the command buffer record the rest of its work, which runs after -commit once the event
 * gets there (deferred execution, see PectinV3DRecEncoder); blocking here instead would
 * dead-lock the common pattern "encode wait, commit, signal from the CPU later". WindowServer
 * never defers (its compositor presents at -commit): an unreached wait is reported there. */
- (void)encodeWaitForEvent:(id)ev value:(uint64_t)val {
    rv_render_barrier(self);
    PECTIN_TRACE("cb waitEv ev=%p val=%llu", ev, (unsigned long long)val);
    if (!ev || strcmp(object_getClassName(ev), "PectinV3DEvent") != 0) return;
    const uint64_t cur = rv_event_value((PectinV3DEvent *)ev);
    if (!gIsWindowServer && _status < 2 && (cur < val || rv_cb_defers(self))) {
        if (cur < val) rv_cb_set_defer(self);
        if (_rvDefer) {
            if (cur < val && gRvDeferLogs < 16) {
                ++gRvDeferLogs;
                char b[200];
                snprintf(b, sizeof(b), "encodeWaitForEvent: value %llu not reached (event at %llu): the work after it "
                         "runs after -commit, once the event gets there", (unsigned long long)val, (unsigned long long)cur);
                pectin_public_log(b);
            }
            rv_cb_add_op(self, RV_OP_WAIT, ev, val);
            return;
        }
    }
    if (cur >= val) return;
    static int sLogs = 0;
    if (sLogs < 16) {
        ++sLogs;
        char b[200];
        snprintf(b, sizeof(b), "encodeWaitForEvent: value %llu not reached (event at %llu): the work after it "
                 "runs without waiting (encoders execute as they are encoded)", (unsigned long long)val,
                 (unsigned long long)cur);
        pectin_public_log(b);
    }
}
/* -presentDrawable: and variants. Apple's command buffer presents the drawable (CAMetalDrawable
 * -presentWithOptions:, which calls -present) once the command buffer is scheduled (host check:
 * host-verify/present_probe). Here the work of an application command buffer has run when it is
 * committed, so the drawables are presented at commit, after status Scheduled, through the public
 * MTLDrawable methods (-present, -presentAtTime:, -presentAfterMinimumDuration:).
 * WindowServer presents its framebuffer itself (_presentTex); its behaviour is unchanged. */
static void rv_present_drawable(id d, int mode, double t) {
    SEL sel = mode == 1 ? @selector(presentAtTime:) : mode == 2 ? @selector(presentAfterMinimumDuration:)
                                                    : @selector(present);
    if (!d || ![d respondsToSelector:sel]) {
        static int sLogs = 0;
        if (sLogs < 8) {
            ++sLogs;
            char b[160];
            snprintf(b, sizeof(b), "presentDrawable: %s does not respond to %s: not presented",
                     d ? object_getClassName(d) : "nil", sel_getName(sel));
            pectin_public_log(b);
        }
        return;
    }
    if (mode == 1) [d presentAtTime:t];
    else if (mode == 2) [d presentAfterMinimumDuration:t];
    else [d present];
}
static void rv_cb_add_drawable(PectinV3DCommandBuffer *cb, id d, int mode, double t) {
    PECTIN_TRACE("cb present d=%p mode=%d", d, mode);
    if (gIsWindowServer || !d) return;
    if (cb->_status >= 3) { rv_present_drawable(d, mode, t); return; } /* already scheduled */
    if (cb->_rvDrawableCount == cb->_rvDrawableCap) {
        cb->_rvDrawableCap = cb->_rvDrawableCap ? 2 * cb->_rvDrawableCap : 4;
        cb->_rvDrawables = realloc(cb->_rvDrawables, (size_t)cb->_rvDrawableCap * sizeof(*cb->_rvDrawables));
        if (!cb->_rvDrawables) __builtin_trap();
    }
    cb->_rvDrawables[cb->_rvDrawableCount++] = (struct rv_drawable){[d retain], t, mode};
}
/* The command buffer is scheduled. The drawables are presented even if its work failed, as Apple's presents
 * them before it knows. */
static void rv_cb_present(PectinV3DCommandBuffer *cb) {
    const int n = cb->_rvDrawableCount;
    cb->_rvDrawableCount = 0;
    for (int i = 0; i < n; ++i) {
        rv_present_drawable(cb->_rvDrawables[i].drawable, cb->_rvDrawables[i].mode, cb->_rvDrawables[i].time);
        [cb->_rvDrawables[i].drawable release];
    }
}
- (void)presentDrawable:(id)drawable { rv_cb_add_drawable(self, drawable, 0, 0.0); }
- (void)presentDrawable:(id)drawable atTime:(double)t { rv_cb_add_drawable(self, drawable, 1, t); }
- (void)presentDrawable:(id)drawable afterMinimumDuration:(double)d { rv_cb_add_drawable(self, drawable, 2, d); }
- (void)commitAndWaitUntilSubmitted { [self commit]; }
#define RV_DEFER_MAX 256
static id gDeferCb[RV_DEFER_MAX], gDeferBlk[RV_DEFER_MAX];
static int gDeferN = 0;
static void pectin_defer_done(id cb, id blk) {
    if (gDeferN >= RV_DEFER_MAX) { pectin_invoke_block1(blk, cb); [blk release]; return; }
    gDeferCb[gDeferN] = [cb retain]; gDeferBlk[gDeferN] = blk; ++gDeferN;
}
static void pectin_flush_deferred_done(void) {
    int n = gDeferN;
    id cbs[RV_DEFER_MAX], blks[RV_DEFER_MAX];
    for (int i = 0; i < n; ++i) { cbs[i] = gDeferCb[i]; blks[i] = gDeferBlk[i]; }
    gDeferN = 0;
    for (int i = 0; i < n; ++i) { pectin_invoke_block1(blks[i], cbs[i]); [blks[i] release]; [cbs[i] release]; }
}
static PectinV3DTexture *pectin_create_present_stage(PectinV3DDevice *dev, uint32_t w, uint32_t h) {
    if (!gDev.conn || !w || !h) return nil;
    NSUInteger pitch = (((NSUInteger)w * 4u) + 63u) & ~63UL;
    NSUInteger bytes = pitch * (NSUInteger)h;
    uint64_t in1 = bytes, out3[3] = {0, 0, 0}; uint32_t oc = 3;
    if (IOConnectCallScalarMethod(gDev.conn, 2, &in1, 1, out3, &oc) != KERN_SUCCESS || !out3[0] || !out3[1])
        return nil;
    mach_vm_address_t addr = 0; mach_vm_size_t sz = 0;
    if (IOConnectMapMemory64(gDev.conn, (uint32_t)out3[0], mach_task_self(), &addr, &sz, kIOMapAnywhere | 0x300u) != KERN_SUCCESS || !addr) {
        uint64_t fh = out3[0];
        IOConnectCallScalarMethod(gDev.conn, 3, &fh, 1, NULL, NULL);
        return nil;
    }
    PectinV3DTexture *tex = [[PectinV3DTexture alloc] init];
    tex->_device = dev; tex->_conn = gDev.conn;
    tex->_width = w; tex->_height = h; tex->_pitch = pitch;
    tex->_pixelFormat = 80u; tex->_bytesLen = bytes;
    tex->_boHandle = (uint32_t)out3[0]; tex->_gpuVa = (uint32_t)out3[1];
    tex->_ownedBoMap = addr;
    tex->_contents = (void *)(uintptr_t)addr;
    return tex;
}

static PectinV3DTexture *pectin_present_stage_bo(PectinV3DDevice *dev, uint32_t w, uint32_t h) {
    static PectinV3DTexture *gStage = nil;
    if (gStage && gStage->_width == w && gStage->_height == h && gStage->_boHandle && gStage->_gpuVa)
        return gStage;
    [gStage release];
    gStage = pectin_create_present_stage(dev, w, h);
    return gStage;
}

// Storage for the actual CA swap surfaces. Each display may have several
// surfaces in flight, including during a reconfiguration.
extern void os_unfair_lock_lock(void *lock);
extern void os_unfair_lock_unlock(void *lock);
static uint32_t gScanoutStagesLock;

/* The conversion goes straight into the back buffer of the surface's display (V3D user-client selector 21)
 * and the swap only flips to it, instead of into a stage that the swap then copies (8 MB, 5.7 ms per frame at
 * 1080p). The display hardware scales a surface of another size. nil: use the stage, for a surface whose display is
 * not known yet or that both displays show, one that is larger than the display's frame, or the word "directdisplay"
 * in /private/tmp/pectin_off. */
static void pectin_follow(PectinDisplay *display, BOOL sizeMismatch);
static kern_return_t rv_direct_call(uint64_t op, uint32_t sid, uint64_t a, uint64_t b, uint64_t c, uint64_t *out) {
    const uint64_t in[5] = {op, sid, a, b, c};
    uint32_t n = out ? 4u : 0u;
    return IOConnectCallScalarMethod(gDev.conn, PECTIN_DIRECT_SCANOUT, in, 5u, out, out ? &n : NULL);
}
/* The colors macOS wants on a display, and the kernel's number for them, 0 for none. */
struct rv_tint { uint32_t id; struct mfws_tint colors; };
static struct rv_tint rv_tint_read(uint64_t id, const uint64_t from[10]) {   /* the matrix and the tone */
    struct rv_tint tint = {.id = (uint32_t)id};
    for (int i = 0; i < 9; ++i) tint.colors.matrix[i] = (float)((double)(int64_t)from[i] / 4294967296.0);
    tint.colors.contrast = (float)(from[9] & 0x7fffffffu) / 65536.0f;
    tint.colors.inverted = (from[9] >> 31) & 1;
    return tint;
}
static struct rv_tint rv_tint_of(unsigned which) {
    const uint64_t in[5] = {10, 0, 0, 0, which};
    uint64_t out[12] = {0};
    uint32_t n = 12;
    if (IOConnectCallScalarMethod(gDev.conn, PECTIN_DIRECT_SCANOUT, in, 5u, out, &n) != KERN_SUCCESS) return (struct rv_tint){0};
    return rv_tint_read(out[0], out + 2);
}
struct rv_direct { PectinV3DTexture *texture; PectinDisplay *display; int buffer, lost, busy; unsigned which; uint32_t white; struct rv_tint tint; };
/* again: the display whose picture is drawn once more (rv_tint_main), -1 for a new picture. */
static struct rv_direct rv_direct_target(PectinV3DDevice *dev, uint32_t sid, uint32_t w, uint32_t h, int again) {
    static PectinV3DTexture *textures[2][2][2];
    static double retry[2];
    struct rv_direct none = {.white = (again > 0 ? &gSecondDisplay : &gDisplay)->mode.white, .which = again > 0};
    uint64_t out[15] = {0};
    if (rv_off_word("directdisplay")) return none;
    if (again >= 0) out[0] = (uint64_t)again;
    else if (rv_direct_call(7, sid, 0, 0, 0, out) != KERN_SUCCESS || out[0] > 1u) return none;
    const unsigned which = none.which = (unsigned)out[0];
    PectinDisplay *display = which ? &gSecondDisplay : &gDisplay;
    pectin_follow(display, w != display->mode.width || h != display->mode.height);
    const PectinDisplayMode mode = display->mode;
    none.white = mode.white;
    const double now = rv_host_seconds();
    const BOOL native = w == mode.width && h == mode.height;
    const uint32_t pitch = native ? mode.pitch : (w * 4u + 63u) & ~63u;   /* Raster::for_copy */
    const uint64_t bytes = (uint64_t)mode.pitch * mode.height;
    if (now < retry[which] || (pitch & 3u) || pitch < w * 4u || (uint64_t)pitch * h > bytes || !display->cpu[0]) return none;
    const uint64_t in[6] = {again >= 0 ? 9 : 0, sid, w, h, pitch, which};
    uint32_t n = 15;
    const kern_return_t kr = IOConnectCallScalarMethod(gDev.conn, PECTIN_DIRECT_SCANOUT, in, 6u, out, &n);
    if (kr != KERN_SUCCESS) {
        none.busy = kr == (kern_return_t)0xe00002d5;   /* kIOReturnBusy: only this frame */
        if (!none.busy) retry[which] = now + 1.0;
        return none;
    }
    const int lost = (out[0] & 0x100u) != 0;   /* a job failed: no telling what the buffers hold */
    const uint32_t white = display->mode.white = none.white = (uint32_t)(out[0] >> 16);
    out[0] &= 0xffu;
    const int i = out[0] ? 1 : 0;
    if (i) pectin_display_back(display, gDev.conn);
    uint8_t *cpu = display->cpu[i];
    /* Another drawing of the shown picture runs beside the thread that owns the compositor's job. */
    PectinV3DTexture **slot = &textures[again >= 0][which][i];
    if (!*slot) *slot = [[PectinV3DTexture alloc] init];
    PectinV3DTexture *t = *slot;
    if (out[0] > 1u || out[2] != bytes || !out[1] || !out[3] || !cpu || !t) {
        rv_direct_call(2, sid, out[0], 0, which, NULL);
        retry[which] = now + 1.0;
        none.lost = lost;
        return none;
    }
    const NSUInteger format = white ? 94u : 80u;
    if (again < 0 && t->_boHandle && (t->_boHandle != (uint32_t)out[3] || t->_pixelFormat != format || t->_width != w || t->_height != h || t->_pitch != pitch))
        mfws_onepass_forget(t->_boHandle);
    t->_device = dev; t->_conn = gDev.conn;
    t->_width = w; t->_height = h; t->_pitch = pitch;
    t->_pixelFormat = format; t->_hdrWhite = (float)white; t->_bytesLen = (NSUInteger)pitch * h;
    t->_boHandle = (uint32_t)out[3]; t->_gpuVa = (uint32_t)out[1];
    t->_contents = cpu; t->_iosurface = NULL; t->_parentBuf = nil;
    t->_cpuDirty = 0; t->_gpuNeedsCpuSync = 0;
    return (struct rv_direct){.texture = t, .display = display, .buffer = i, .lost = lost, .which = which, .white = white,
                              .tint = rv_tint_read(out[4], out + 5)};
}

/* overlap: the commit that draws a finished desktop picture does not wait for the GPU. The kernel flips to
 * the picture when its job is done, and this queue then completes the command buffer (status, completed handlers), so
 * WindowServer gives a window's or video's picture back no earlier than before. Word "overlap" in pectin_off: waits. */
extern PectinDispatchQueue dispatch_queue_create(const char *label, void *attr);
struct rv_overlap { PectinV3DCommandBuffer *cb; uint64_t seq; struct rv_handlers scheduled, done; };
static void rv_overlap_finish(void *ctx) {
    struct rv_overlap *o = ctx;
    rv_handlers_run(o->scheduled, o->cb);
    uint32_t fault = 0;
    const int ok = !o->seq || mfws_wait_job(o->seq, &fault);
    @autoreleasepool {
        PectinV3DCommandBuffer *cb = o->cb;
        rv_render_barrier(cb);   /* its passes ran before that job: only collect their result */
        static int sBad = 0;
        if (!ok) {
            if (!cb->_rvErr[0]) {
                const char *why = "";
                cb->_rvErrCode = mfrp_metal_error(fault, &why);
                snprintf(cb->_rvErr, sizeof(cb->_rvErr), "Display job %llu failed: %s",
                         (unsigned long long)o->seq, why);
            }
            if (sBad < 8) { ++sBad; PECTIN_PRESENT_LOG("overlap: GPU job %llu failed", (unsigned long long)o->seq); }
        }
        __atomic_store_n(&cb->_status, (NSUInteger)(cb->_rvErr[0] ? 5 : 4), __ATOMIC_RELEASE);
        os_sync_wake_by_address_all(&cb->_status, sizeof(cb->_status), PECTIN_SYNC_WAKE_NONE);
        __atomic_store_n(&cb->_rvOverlap, 0, __ATOMIC_RELEASE);
        os_sync_wake_by_address_all(&cb->_rvOverlap, sizeof(cb->_rvOverlap), PECTIN_SYNC_WAKE_NONE);
        rv_cb_release_held(cb);
        rv_handlers_run(o->done, cb);
        [cb release];
    }
    free(o);
}
static PectinDispatchQueue rv_overlap_queue(void) {
    static PectinDispatchQueue q;   /* only the committing thread gets here, under gScanoutStagesLock */
    if (!q) q = dispatch_queue_create("io.github.cosmo.pectin.overlap", NULL);
    return q;
}

struct Stage {
    uint32_t sid;
    uint64_t lastUse;
    PectinV3DTexture *texture;
    uint32_t tint;
};
struct Conversion {
    PectinDisplayMode mode;
    uint32_t sid, handle, va, width, height, white, tint;
};
static struct Conversion gConversions[2][2];   /* what each display's buffers hold, under gScanoutStagesLock */

#include "renderer/tint.h"
/* ---- A still desktop during a fade ----
 * macOS changes a display's color matrix, for Night Shift every few moments, and draws nothing: on Apple hardware the
 * display applies it. Here the matrix is part of the conversion, so this thread converts the picture on the screen
 * again. The kernel says when (PECTIN_DIRECT_SCANOUT 8) and lets every picture of macOS go first. */
static struct Stage gAgain[2];   /* for a display that has no direct target, under gScanoutStagesLock */
/* Without the flush of -dealloc, which would send the job that the compositor is still recording. */
static void rv_again_release(struct Stage *s) {
    PectinV3DTexture *t = s->texture;
    *s = (struct Stage){0};
    if (!t) return;
    rv_unmap_owned_bo(t->_conn, t->_boHandle, t->_ownedBoMap);
    rv_release_bo(t->_conn, t->_boHandle);   /* the kernel keeps it for a job that uses it */
    t->_boHandle = t->_gpuVa = 0;
    t->_ownedBoMap = 0;
    t->_contents = NULL;
    [t release];
}
static enum rv_again rv_tint_convert_locked(PectinV3DDevice *dev, PectinV3DTexture *source, unsigned which, uint32_t sid) {
    const uint32_t w = (uint32_t)source->_width, h = (uint32_t)source->_height;
    uint64_t seq = 0;
    const struct rv_direct target = rv_direct_target(dev, sid, w, h, (int)which);
    if (target.lost) memset(gConversions, 0, sizeof(gConversions));
    if (target.busy) return RV_AGAIN_LATER;
    if (target.texture) {
        target.texture->_tint = target.tint.id ? &target.tint.colors : NULL;
        const int drawn = rv_gpu_copy_alone(source, target.texture, &seq);
        target.texture->_tint = NULL;
        /* rv_sd_take is left to the next picture of macOS. */
        return pectin_end_tint(gDev.conn, drawn, sid, (uint32_t)target.buffer, seq, which, &gConversions[which][target.buffer].sid);
    }
    /* The surface has no direct way to this display: the kernel copies it, or its conversion. */
    const struct rv_tint tint = rv_tint_of(which);
    uint64_t in[6] = {11, sid, 0, 0, tint.id, which};
    if (tint.id || target.white || source->_pixelFormat == 115u) {
        struct Stage *own = &gAgain[which];
        if (!own->texture || own->texture->_width != w || own->texture->_height != h ||
            own->texture->_hdrWhite != (float)target.white) {
            rv_again_release(own);
            own->texture = pectin_create_present_stage(dev, w, h);
            if (!own->texture) return RV_AGAIN_FAILED;
            if (target.white) own->texture->_pixelFormat = 94u;
            own->texture->_hdrWhite = (float)target.white;
        }
        own->sid = sid;
        own->texture->_tint = tint.id ? &tint.colors : NULL;
        const int drawn = rv_gpu_copy_alone(source, own->texture, &seq);
        own->texture->_tint = NULL;
        if (drawn != 1) return drawn == MFWS_OPEN ? RV_AGAIN_LATER : RV_AGAIN_FAILED;
        if (seq && !mfws_wait_job(seq, NULL)) return RV_AGAIN_FAILED;
        in[2] = own->texture->_boHandle;
        in[3] = own->texture->_pitch;
    }
    const kern_return_t kr = IOConnectCallScalarMethod(gDev.conn, PECTIN_DIRECT_SCANOUT, in, 6u, NULL, NULL);
    return kr == KERN_SUCCESS ? RV_AGAIN_DONE : kr == (kern_return_t)0xe00002d5 ? RV_AGAIN_LATER : RV_AGAIN_FAILED;
}
static enum rv_again rv_tint_convert(PectinV3DDevice *dev, unsigned which, uint32_t sid) {
    void *surface = IOSurfaceLookup(sid);
    if (!surface) return RV_AGAIN_FAILED;
    enum rv_again result = RV_AGAIN_FAILED;
    const uint32_t kind = IOSurfaceGetPixelFormat(surface);
    uint32_t handle = 0, va = 0;
    if ((kind == 0x42475241u || kind == 0x52476841u) && IOSurfaceLock(surface, 1u, NULL) == KERN_SUCCESS) {
        /* An import of its own, so that WindowServer can release its texture meanwhile. */
        if (pectin_import(gDev.conn, sid, &handle, &va)) {
            PectinV3DTexture *source = [[PectinV3DTexture alloc] init];
            source->_device = dev; source->_conn = gDev.conn;
            source->_pixelFormat = kind == 0x42475241u ? 80u : 115u;
            source->_width = IOSurfaceGetWidth(surface); source->_height = IOSurfaceGetHeight(surface);
            source->_pitch = IOSurfaceGetBytesPerRow(surface);
            source->_bytesLen = IOSurfaceGetAllocSize(surface);
            source->_contents = IOSurfaceGetBaseAddress(surface);
            source->_iosurface = surface;
            source->_lastIosurfSeed = IOSurfaceGetSeed(surface);
            source->_cpuDirty = 1;
            source->_boHandle = handle; source->_gpuVa = va;
            if (source->_width <= 4096u && source->_height <= 2160u) {
                os_unfair_lock_lock(&gScanoutStagesLock);
                result = rv_tint_convert_locked(dev, source, which, sid);
                os_unfair_lock_unlock(&gScanoutStagesLock);
            }
            rv_release_bo(gDev.conn, handle);   /* as above, and it holds the surface */
            source->_iosurface = NULL; source->_contents = NULL;
            source->_boHandle = source->_gpuVa = 0;
            [source release];
        }
        IOSurfaceUnlock(surface, 1u, NULL);
    }
    CFRelease(surface);
    return result;
}
static enum rv_again rv_tint_draw(void *device, unsigned which, uint32_t sid) {
    enum rv_again result;
    @autoreleasepool { result = rv_tint_convert((PectinV3DDevice *)device, which, sid); }
    if (result == RV_AGAIN_FAILED) PECTIN_PRESENT_LOG("display %u: surface %u not drawn again for new colors", which, (unsigned)sid);
    return result;
}
static void *rv_tint_main(void *device) {
    rv_films_follow(true);
    const kern_return_t kr = pectin_follow_tints(gDev.waitConn, rv_tint_draw, device, rv_film_refused);
    rv_films_follow(false);
    PECTIN_PRESENT_LOG("a still desktop keeps its colors from now on: 0x%x", (unsigned)kr);
    (void)kr;
    IOServiceClose(gDev.waitConn);
    return NULL;
}
/* From the thread that draws the desktop. */
static void rv_tint_start(PectinV3DDevice *device) {
    static BOOL started;
    if (started || !gDev.waitConn) return;
    started = YES;
    if (!mf_thread_start("pectin.graphics.tint", rv_tint_main, [device retain])) [device release];
}

/* shown: no, the surface gets another picture before its swap. What changed stays on record for the next copy. */
static void pectin_stage_dual_scanout(PectinV3DDevice *device, PectinV3DTexture *source, BOOL shown, BOOL mayOverlap, uint64_t *job) {
    const BOOL bgra = source && (source->_pixelFormat == 80u || source->_pixelFormat == 81u);
    if (!source || !source->_iosurface ||
        (source->_pixelFormat != 115u && !bgra) ||
        source->_width > 4096u || source->_height > 2160u || pectin_surface_kind(source) != 1) return;
    const uint32_t sid = IOSurfaceGetID(source->_iosurface);
    const uint32_t width = (uint32_t)source->_width, height = (uint32_t)source->_height;
    if (!sid || !width || !height) return;
    if (!shown) {
        if (mayOverlap) *job = mfws_submit_nowait();
        rv_direct_call(3, sid, 0, 0, 0, NULL);
        return;
    }
    // Write the display's back buffer directly when there is one. Otherwise
    // convert RGhA at surface size. The framebuffer that receives the swap
    // owns the output timing and scaling, and copies BGRA surfaces itself on
    // an SDR display. An HDR one needs every surface converted, and so does
    // one with a color matrix. The surface itself stays as macOS drew it.
    rv_tint_start(device);
    os_unfair_lock_lock(&gScanoutStagesLock);
    static struct Stage stages[12];
    static uint64_t sequence;
    struct Stage *slot = &stages[0];
    int fresh = 0;   /* the stage does not hold the surface's previous conversion */
    static uint32_t lastSource; // diagnostic comparison only, under gScanoutStagesLock
    int otherSlot = 0, remapped = 0;
    struct Conversion next = {0};
    const uint64_t acquireStart = rv_uptime_ns();
    const struct rv_direct target = rv_direct_target(device, sid, width, height, -1);
    PectinV3DTexture *direct = target.texture;
    const int directIndex = direct ? target.buffer : -1, lost = target.lost;
    const unsigned which = direct ? target.display->index : 0;
    struct Conversion *held = direct ? &gConversions[which][directIndex] : NULL;
    const uint64_t acquireTime = rv_uptime_ns() - acquireStart;
    if (lost || !direct) memset(gConversions, 0, sizeof(gConversions));
    const struct rv_tint tint = direct ? target.tint : rv_tint_of(target.which);
    const BOOL plain = !target.white && !tint.id;
    if (bgra && !direct && plain) {
        rv_direct_call(3, sid, 0, 0, 0, NULL);
        os_unfair_lock_unlock(&gScanoutStagesLock);
        return;
    }
    if (direct) {
        next = (struct Conversion){target.display->mode, sid, direct->_boHandle, direct->_gpuVa, width, height, target.white, tint.id};
        const struct Conversion prev = *held;
        otherSlot = gConversions[which][1 - directIndex].sid == sid;
        remapped = prev.handle != next.handle || prev.va != next.va || prev.width != width || prev.height != height ||
                   prev.white != target.white || prev.tint != tint.id || !pectin_same_mode(prev.mode, next.mode);
        fresh = prev.sid != sid || remapped;
        // Consume both the selected buffer and the old location of this surface, on either display.
        // Only a successful handoff can establish the next reusable conversion.
        held->sid = 0;
        for (unsigned i = 0; i < 4; ++i)
            if (gConversions[i / 2][i % 2].sid == sid) gConversions[i / 2][i % 2].sid = 0;
    }
    for (unsigned i = 0; i < 2; ++i)
        if (gAgain[i].sid == sid) rv_again_release(&gAgain[i]);   /* the surface has a new picture */
    if (direct) {
        for (unsigned i = 0; i < sizeof(stages) / sizeof(stages[0]); ++i) {
            if (stages[i].sid != sid || !stages[i].texture) continue;
            mfws_onepass_forget(stages[i].texture->_boHandle);
            [stages[i].texture release];
            stages[i] = (struct Stage){0};
        }
    } else {
        for (unsigned i = 0; i < sizeof(stages) / sizeof(stages[0]); ++i) {
            if (stages[i].sid == sid) { slot = &stages[i]; break; }
            if (stages[i].lastUse < slot->lastUse) slot = &stages[i];
        }
        if (slot->sid != sid || !slot->texture || slot->texture->_width != width ||
            slot->texture->_height != height || slot->texture->_hdrWhite != (float)target.white) {
            if (slot->texture) mfws_onepass_forget(slot->texture->_boHandle);
            [slot->texture release];
            slot->texture = pectin_create_present_stage(device, width, height);
            if (slot->texture && target.white) {
                slot->texture->_pixelFormat = 94u;
                slot->texture->_hdrWhite = (float)target.white;
            }
            slot->sid = sid;
            fresh = 1;
        }
        if (slot->tint != tint.id) fresh = 1;
        slot->tint = tint.id;
        slot->lastUse = ++sequence;
    }
    PectinV3DTexture *stage = direct ? direct : slot->texture;
    if (stage) {
        stage->_tint = tint.id ? &tint.colors : NULL;
        int rects[RV_SD_MAX_RECTS][4];
        int nrects = rv_sd_take(sid, width, height, IOSurfaceGetSeed(source->_iosurface), fresh, rects);
        if (rv_off_word("stagedamage")) nrects = -1;
        int converted;
        /* onepass: in the job that is still open, or (0) as its own job */
        const bool fused = !fresh && plain && rv_gpu_onepass(source, stage, rects, nrects);
        mfcs_perf_scanout(acquireTime, direct ? directIndex : -1, fresh, nrects < 0, fused,
                          lastSource == sid, otherSlot, lost, remapped);
        lastSource = sid;
        if (fused) {
            converted = 1;
        } else if (mfws_submit(), nrects >= 0) {
            converted = (plain && rv_gpu_copy_tiles(source, stage, rects, nrects)) ||
                        rv_gpu_copy_rects(source, stage, rects, nrects);
        } else {
            const float rect[4] = {0, 0, (float)(width - 1), (float)(height - 1)};
            (void)rv_gpu_clear(stage, 0.0f, 0.0f, 0.0f, 1.0f);
            converted = rv_gpu_copy_quad(source, stage, 0, 0, (int)width, (int)height,
                                         0.0f, 0.0f, (float)width, (float)height, rect, 1);
        }
        stage->_tint = NULL;
        if (converted) {
            const uint64_t seq = direct && mayOverlap && !rv_off_word("overlap") && rv_overlap_queue() ? mfws_submit_nowait() : 0;
            if (!seq) mfws_flush();
            if (plain) rv_gpu_onepass_pair(source, stage);
            if (direct) {
                const kern_return_t rc = rv_direct_call(1, sid, (uint64_t)directIndex, seq, which, NULL);
                if (seq && rc != KERN_SUCCESS) mfws_flush();
                else *job = seq;
                if (bgra && rc != KERN_SUCCESS) rv_direct_call(3, sid, 0, 0, 0, NULL);
                if (rc == KERN_SUCCESS) *held = next;
                static uint32_t sDirect = 0;
                if (rc != KERN_SUCCESS || sDirect < 4u) {
                    if (sDirect < 40u) ++sDirect;
                    if (sDirect < 40u) PECTIN_PRESENT_LOG("direct to display %u: surface=%u buffer=%d %ux%u whole=%d job=%llu rc=0x%x", which, sid, directIndex, width, height, fresh, (unsigned long long)seq, rc);
                }
                os_unfair_lock_unlock(&gScanoutStagesLock);
                return;
            }
            const uint64_t args[4] = {sid, stage->_boHandle, stage->_pitch, tint.id};
            const kern_return_t rc = IOConnectCallScalarMethod(gDev.conn, PECTIN_REGISTER_SCANOUT_CONVERSION, args, 4u, NULL, NULL);
            static uint32_t sLogW = 0, sLogH = 0;
            if (rc != KERN_SUCCESS || sequence <= 8u || width != sLogW || height != sLogH) {
                sLogW = width; sLogH = height;
                PECTIN_PRESENT_LOG("dual scanout %ux%u surface=%u -> BO=%u pitch=%u rc=0x%x",
                                  width, height, sid, stage->_boHandle, stage->_pitch, rc);
            }
        } else {
            mfws_onepass_forget(stage->_boHandle);
            if (direct) rv_direct_call(2, sid, (uint64_t)directIndex, 0, which, NULL);
            else [slot->texture release];
            if (bgra) rv_direct_call(3, sid, 0, 0, 0, NULL);
            if (!direct) *slot = (struct Stage){0};   /* the next conversion finds a fresh stage */
            PECTIN_PRESENT_LOG("dual scanout GPU conversion failed for surface=%u (%ux%u)", sid, width, height);
        }
    }
    os_unfair_lock_unlock(&gScanoutStagesLock);
}

/* Persistent non-owning texture wrappers around the two kernel HVS scanout buffers
 * (0xFB00 / 0xFB01). Never released with a live _boHandle so PectinV3DTexture -dealloc
 * never calls DESTROY_BO on the kernel-owned scanout BOs. */
static PectinV3DTexture *pectin_scanout_texture(PectinV3DDevice *dev, int idx,
                                                 uint32_t va, uint32_t handle, uint8_t *cpu) {
    static PectinV3DTexture *gScanTex[2];
    if (idx < 0 || idx > 1 || !va || !handle || !cpu || !gDev.conn ||
        !gDisplay.mode.width || !gDisplay.mode.height || (gDisplay.mode.pitch & 3u) != 0 ||
        gDisplay.mode.pitch < gDisplay.mode.width * 4u) return nil;
    NSUInteger bytes = (NSUInteger)gDisplay.mode.pitch * (NSUInteger)gDisplay.mode.height;
    if (gDisplay.mode.size && bytes > gDisplay.mode.size) return nil;
    PectinV3DTexture *tex = gScanTex[idx];
    if (!tex) {
        tex = [[PectinV3DTexture alloc] init];
        if (!tex) return nil;
        gScanTex[idx] = tex;
    }
    tex->_device = dev;
    tex->_conn = gDev.conn;
    tex->_width = gDisplay.mode.width;
    tex->_height = gDisplay.mode.height;
    tex->_pitch = gDisplay.mode.pitch;
    tex->_pixelFormat = 80u;
    tex->_bytesLen = bytes;
    tex->_boHandle = handle;
    tex->_gpuVa = va;
    tex->_contents = cpu;
    tex->_iosurface = NULL;
    tex->_parentBuf = nil;
    tex->_cpuDirty = 0;
    tex->_gpuNeedsCpuSync = 0;
    return tex;
}
/* Tear-free scanout. The kernel display driver keeps two framebuffers and flips between them on
 * the HVS6 display list at the start of a frame (V3D user-client selectors 16 SCANOUT_ACQUIRE and
 * 17 SCANOUT_FLIP). A present renders the whole frame into the buffer that is not scanned out and
 * then flips to it; SCANOUT_ACQUIRE waits until the previous flip has been taken over by the
 * display, so the buffer being written is never on screen. Without the kernel support (or with
 * /private/tmp/pectin_off containing "flip") the single framebuffer is written in place as before. */
static int pectin_scanout_acquire(uint32_t *outVa, uint8_t **outCpu, uint32_t *outHandle) {
    if (outHandle) *outHandle = 0u;
    if (gDisplay.flipState < 0 || !gDev.conn || !gDisplay.gpuVa) return -1;
    if (rv_off("flip")) return -1;
    uint64_t in = 50000; /* us: a flip is normally taken over within one frame */
    uint64_t out[5] = {0, 0, 0, 0, 0}; uint32_t oc = 5;
    kern_return_t kr = IOConnectCallScalarMethod(gDev.conn, PECTIN_ACQUIRE_SCANOUT, &in, 1, out, &oc);
    if (kr != KERN_SUCCESS || oc < 4 || out[0] > 1u || !out[1] ||
        out[2] < (uint64_t)gDisplay.mode.pitch * gDisplay.mode.height) {
        PECTIN_PRESENT_LOG("two-buffer scanout %s (kr=0x%x idx=%llu va=0x%llx size=%llu): single framebuffer",
                          gDisplay.flipState == 1 ? "stopped" : "not available", (unsigned)kr,
                          (unsigned long long)out[0], (unsigned long long)out[1], (unsigned long long)out[2]);
        gDisplay.flipState = -1;
        return -1;
    }
    pectin_display_back(&gDisplay, gDev.conn);
    const uint32_t handle = (oc >= 5 && out[4]) ? (uint32_t)out[4]
                          : (out[0] == 0u ? gDisplay.handle : 0u);
    if (gDisplay.flipState == 0)
        PECTIN_PRESENT_LOG("two-buffer scanout on: back=%llu front=%llu va=0x%llx h=%u cpu1=%p",
                          (unsigned long long)out[0], (unsigned long long)out[3],
                          (unsigned long long)out[1], handle, gDisplay.cpu[1]);
    gDisplay.flipState = 1;
    *outVa = (uint32_t)out[1];
    *outCpu = out[0] ? gDisplay.cpu[1] : gDisplay.cpu[0];
    if (outHandle) *outHandle = handle;
    return (int)out[0];
}

// Only WindowServer tracks live HDMI changes. A size mismatch shortens the polling interval.
static void pectin_follow(PectinDisplay *display, BOOL sizeMismatch) {
    if (!gDev.isWindowServer || !gDev.conn) return;
    const double now = rv_host_seconds();
    if (now < display->nextCheck) return;
    display->nextCheck = now + (sizeMismatch ? 0.25 : 1.0);
    const PectinDisplayMode before = display->mode;
    switch (pectin_refresh_display(display, gDev.conn)) {
        case PectinDisplayCurrent: break;
        case PectinDisplayRetry:
            PECTIN_PRESENT_LOG("Display mapping unavailable or changing, will retry");
            break;
        case PectinDisplayReplaced:
            PECTIN_PRESENT_LOG("Display %ux%u -> %ux%u, generation %llu, pitch=%u gpuVa=0x%x",
                              before.width, before.height, display->mode.width, display->mode.height,
                              (unsigned long long)display->mode.generation, display->mode.pitch, display->gpuVa);
            break;
    }
}
static void pectin_fb_follow(BOOL sizeMismatch) { pectin_follow(&gDisplay, sizeMismatch); }

static int64_t pectin_scanout_flip(int idx) {
    uint64_t in = (uint64_t)idx, out[1] = {0}; uint32_t oc = 1;
    kern_return_t kr = IOConnectCallScalarMethod(gDev.conn, PECTIN_FLIP_SCANOUT, &in, 1, out, &oc);
    if (kr == KERN_SUCCESS) {
        if (++gDev.flips <= 3) PECTIN_PRESENT_LOG("flip #%llu -> buffer %d (frame %llu)", (unsigned long long)gDev.flips, idx, (unsigned long long)out[0]);
        return oc ? (int64_t)out[0] : -1;
    } else if (kr == (kern_return_t)0xe00002c7) { /* kIOReturnUnsupported: the kernel went back to one buffer */
        PECTIN_PRESENT_LOG("flip to buffer %d refused (unsupported): single framebuffer", idx);
        gDisplay.flipState = -1;
    } else {
        static int sFlipErrs = 0;
        if (sFlipErrs++ < 8) PECTIN_PRESENT_LOG("flip to buffer %d failed kr=0x%x (frame dropped)", idx, (unsigned)kr);
    }
    return -1;
}

static inline void pectin_present_fit_rect(NSUInteger srcW, NSUInteger srcH, uint32_t fbW, uint32_t fbH,
                                          uint32_t *outX, uint32_t *outY, uint32_t *outW, uint32_t *outH) {
    uint32_t dx = 0u, dy = 0u, dw = fbW, dh = fbH;
    if (srcW && srcH && fbW && fbH) {
        uint64_t lhs = (uint64_t)srcW * (uint64_t)fbH;
        uint64_t rhs = (uint64_t)srcH * (uint64_t)fbW;
        if (lhs < rhs) {
            /* Narrower than physical FB (e.g. 4:3, 5:4, 16:10 on 16:9): centered pillarbox */
            dw = (uint32_t)((lhs + (uint64_t)(srcH >> 1)) / (uint64_t)srcH);
            if (dw < 1u) dw = 1u;
            if (dw > fbW) dw = fbW;
            dx = (fbW - dw) >> 1;
        } else if (lhs > rhs) {
            /* Wider than physical FB: centered letterbox */
            dh = (uint32_t)((rhs + (uint64_t)(srcW >> 1)) / (uint64_t)srcW);
            if (dh < 1u) dh = 1u;
            if (dh > fbH) dh = fbH;
            dy = (fbH - dh) >> 1;
        }
    }
    *outX = dx; *outY = dy; *outW = dw; *outH = dh;
}
/* Sample the opt-in flag between presents, with an independent budget for each capture. */
static int pectin_present_timing_fd(void) {
    if (!PECTIN_GRAPHICS_DIAGNOSTICS) return -1;
    static unsigned polls, lines;
    static int logFd = -1;
    if ((polls++ & 15u) == 0) {
        int flagFd = open("/private/tmp/pectin_present_timing", 0);
        if (flagFd >= 0) {
            close(flagFd);
            if (logFd < 0) {
                logFd = open("/private/tmp/pectin_present_timing.log", 0x0209, 0644);
                lines = 0;
            }
        } else if (logFd >= 0) {
            close(logFd);
            logFd = -1;
        }
    }
    if (logFd < 0 || lines >= 1024) return -1;
    ++lines;
    return logFd;
}

- (void)commit {
    PectinV3DTexture *capture = _rvCapture;
    if (capture) [self retain];
    if (_aheadUsed && !_aheadLeft) {
        rv_ahead_commit(self);
    } else {
        if (gIsWindowServer) mf_stream_drain();
        [self rvCommit];
    }
    if (!capture) return;
    /* The other process reads the picture as soon as WindowServer answers. Unlike Apple: there IOSurfaceLock waits
     * for the GPU, which has no fence for the surface here. */
    mf_stream_drain();   /* not until the handlers ran: they may wait for this thread */
    rv_tex_sync_for_cpu(capture);
    [self release];
}
- (void)rvCommit {
    /* The job that draws the display's picture is queued behind the passes it depends on. Wait for them
     * here only if the CPU touches the picture, or if no such job is expected. */
    const BOOL ordered = gIsWindowServer && gDev.displayDirectedSwaps && _presentTex && !_cpuWrotePresent;
    if (!ordered) {
        if (gIsWindowServer) mfrp_desktop_barrier();
        rv_render_barrier(self);
    }
    if (!gIsWindowServer && rv_cb_defers(self)) { [self rvCommitDeferred]; return; }
    if (gDev.displayDirectedSwaps && _cpuWrotePresent && _presentTex) {
        mfws_flush();
        (void)pectin_tex_ensure_gpu_va(_presentTex);
        if (_presentTex->_boHandle) {
            uint64_t handle = _presentTex->_boHandle;
            IOConnectCallScalarMethod(gDev.conn, 7u, &handle, 1u, NULL, NULL);
        }
    }
    if (gDev.isWindowServer && !gDev.displayDirectedSwaps)
        pectin_fb_follow(_presentTex && (_presentTex->_width != gDisplay.mode.width || _presentTex->_height != gDisplay.mode.height));
    // With two outputs, IOMobileFramebuffer SwapSubmit carries the
    // authoritative IOSurface and display ID and performs the hardware flip.
    BOOL doPresent = (!gDev.displayDirectedSwaps && gDisplay.cpu[0] && _presentTex && _presentTex->_contents &&
                      _presentTex->_width && _presentTex->_height);
    if (doPresent) {
        static uint64_t gLastHighRankTick = 0;
        static NSUInteger gPendR1W = 0, gPendR1H = 0;
        static int gPendR1Count = 0;
        uint64_t nowTick = mach_absolute_time();
        if (_presentRank >= 2) {
            gLastHighRankTick = nowTick;
            gPendR1Count = 0;
        } else {
            /* Standard-mode fallback (Rank 1): require 2 consecutive frames of the same mode
             * (or >50ms since the last Rank >= 2 native frame) so a stray 1-frame offscreen CB
             * during native 1920x1080 compositing can never flash over the screen. */
            if (_presentTex->_width == gPendR1W && _presentTex->_height == gPendR1H) {
                if (gPendR1Count < 4) ++gPendR1Count;
            } else {
                gPendR1W = _presentTex->_width;
                gPendR1H = _presentTex->_height;
                gPendR1Count = 1;
            }
            if (gPendR1Count < 2 && gLastHighRankTick && (nowTick - gLastHighRankTick) <= 2700000ULL)
                doPresent = NO;
        }
    }
    const int timingFd = gIsWindowServer && doPresent ? pectin_present_timing_fd() : -1;
    uint32_t fitX = 0u, fitY = 0u, fitW = gDisplay.mode.width, fitH = gDisplay.mode.height;
    if (doPresent)
        pectin_present_fit_rect(_presentTex->_width, _presentTex->_height, gDisplay.mode.width, gDisplay.mode.height,
                               &fitX, &fitY, &fitW, &fitH);
    /* Acquire the tear-free scanout backbuffer before encoding the format-conversion/scale pass
     * so we can render directly into the HVS backbuffer and eliminate the 5.7 ms scanout TFU copy. */
    uint32_t scanVa = gDisplay.gpuVa;
    uint8_t *scanCpu = gDisplay.cpu[0];
    uint32_t scanHandle = gDisplay.handle;
    const double timingAcquire = timingFd >= 0 ? rv_host_seconds() : 0.0;
    const int scanIdx = (doPresent && gIsWindowServer) ? pectin_scanout_acquire(&scanVa, &scanCpu, &scanHandle) : -1;
    const double timingAcquired = timingFd >= 0 ? rv_host_seconds() : 0.0;
    int directPresented = 0;
    PectinV3DTexture *gpuStage = nil;
    if (doPresent && gDisplay.gpuVa && mfws_enabled() && (gDisplay.mode.pitch & 3u) == 0) {
        NSUInteger ppf = _presentTex->_pixelFormat;
        BOOL sameSize = (_presentTex->_width == gDisplay.mode.width && _presentTex->_height == gDisplay.mode.height);
        BOOL canGpuSrc = (ppf == 80u || ppf == 81u || ppf == 115u || ppf == 70u || ppf == 71u ||
                          ppf == 554u || ppf == 555u || ppf == 550u || ppf == 551u);
        if (canGpuSrc && (!sameSize || (ppf != 80u && ppf != 81u))) {
            if (_cpuWrotePresent) {
                mfws_flush();
                (void)pectin_tex_ensure_gpu_va(_presentTex);
                if (_presentTex->_boHandle) {
                    uint64_t sh = _presentTex->_boHandle;
                    IOConnectCallScalarMethod(gDev.conn, 7, &sh, 1, NULL, NULL);
                }
            }
            PectinV3DTexture *directTex = (scanIdx >= 0 && !rv_off("directscanout"))
                ? pectin_scanout_texture(_device, scanIdx, scanVa, scanHandle, scanCpu)
                : nil;
            PectinV3DTexture *dst = directTex ? directTex : pectin_present_stage_bo(_device, gDisplay.mode.width, gDisplay.mode.height);
            if (dst) {
                /* Unconditional free V3D TLB hardware clear (MF_LOAD_CLEAR): avoids loading 8.3 MB of
                 * stale backbuffer pixels from DRAM and clears letterbox/pillarbox bars in the same pass. */
                (void)rv_gpu_clear(dst, 0.0f, 0.0f, 0.0f, 1.0f);
                float rc[4];
                int copyEdge;
                if (sameSize) {
                    rc[0] = 0.0f; rc[1] = 0.0f;
                    rc[2] = (float)(_presentTex->_width - 1u);
                    rc[3] = (float)(_presentTex->_height - 1u);
                    copyEdge = 1; /* exact 1:1 integer texel copy */
                } else {
                    /* V3D hardware bilinear scaling (mode 4): clamp to valid texel centers [0.5, dim-0.5] */
                    rc[0] = 0.5f; rc[1] = 0.5f;
                    rc[2] = (float)_presentTex->_width - 0.5f;
                    rc[3] = (float)_presentTex->_height - 0.5f;
                    copyEdge = 4;
                }
                if (rv_gpu_copy_quad(_presentTex, dst, (int)fitX, (int)fitY, (int)fitW, (int)fitH,
                                     0.0f, 0.0f, (float)_presentTex->_width, (float)_presentTex->_height,
                                     rc, copyEdge)) {
                    if (dst == directTex) directPresented = 1;
                    else gpuStage = dst;
                }
            }
        }
    }
    const double timingBeforeFinalFlush = timingFd >= 0 ? rv_host_seconds() : 0.0;
    /* the conversion may join the open job (onepass), so it comes before the flush */
    uint64_t overlapJob = 0;
    if (gDev.displayDirectedSwaps)
        pectin_stage_dual_scanout(_device, _presentTex, !_aheadGoesOn, gIsWindowServer && !_sigCount && !_rvDrawableCount && timingFd < 0, &overlapJob);
    if (!overlapJob) {
        mfws_flush();
        if (ordered) {
            mfrp_desktop_barrier();
            rv_render_barrier(self);
        }
    }
    if (gDev.displayDirectedSwaps) {
        /* The IOMFB route bypasses doPresent. Count one CA framebuffer
         * per staging commit, excluding captures and offscreen work. */
        if (gIsWindowServer && _presentTex && _presentTex->_iosurface && pectin_surface_kind(_presentTex) == 1)
            mfcs_perf_take(NULL);
    }
    const double timingFlushed = timingFd >= 0 ? rv_host_seconds() : 0.0;
    [self retain];
    if (!gIsWindowServer) {
        /* applications: MTLCommandBufferStatusCommitted, then the committed handlers. The work
         * itself ran in encode order on the encoders (synchronous V3D jobs), so the command
         * buffer then goes Scheduled -> Completed (or Error) below. */
        if (_status < 2) _status = 2;
        rv_handlers_run(rv_handlers_take(&_committed), self);
        if (_gpuStart == 0.0) _gpuStart = _gpuEnd = rv_host_seconds();
    }
    int logIdx = (gPectinCommitLog < 8) ? ++gPectinCommitLog : 0;
    const struct rv_handlers scheduled = rv_handlers_take(&_scheduled), completed = rv_handlers_take(&_completed);
    if (logIdx) {
        char tmp[128];
        snprintf(tmp, sizeof(tmp), "commit #%d start sched=%d done=%d", logIdx, scheduled.n, completed.n);
        pectin_public_log(tmp);
    }
    static NSUInteger gLastPresentNz = (NSUInteger)-1;
    static int gPresentLogs = 0;
    if (doPresent) {
        ++gPectinPresentSeq;
        const uint64_t presT0Ns = PECTIN_GRAPHICS_DIAGNOSTICS && gIsWindowServer ? rv_uptime_ns() : 0ULL;
        int tfuPresented = 0;
        bool tfuAttempted = false;
        uint64_t tfuDurationUs = 0;
        uint32_t tfuOutputCount = 1;
        PectinV3DTexture *tfuSrc = NULL;
        const double timingCopyStart = timingFd >= 0 ? rv_host_seconds() : 0.0;
        if (!directPresented) {
            if (gpuStage) tfuSrc = gpuStage;
            if (!tfuSrc && (_presentTex->_pixelFormat == 80u || _presentTex->_pixelFormat == 81u))
                tfuSrc = _presentTex;
            if (gDisplay.gpuVa && tfuSrc &&
                tfuSrc->_width == gDisplay.mode.width && tfuSrc->_height == gDisplay.mode.height &&
                (tfuSrc->_pitch & 3u) == 0 && (gDisplay.mode.pitch & 3u) == 0) {
                uint32_t srcVa = pectin_tex_ensure_gpu_va(tfuSrc);
                if (srcVa) {
                    /* Skip 8.3 MB CPU DCache clean+invalidate when 100% of draws ran on V3D GPU (mfws_flush already synced). */
                    if (tfuSrc == _presentTex && _cpuWrotePresent && tfuSrc->_boHandle) {
                        uint64_t sh = tfuSrc->_boHandle;
                        IOConnectCallScalarMethod(gDev.conn, 7, &sh, 1, NULL, NULL);
                    }
                    PectinTfuJob tfu;
                    memset(&tfu, 0, sizeof(tfu));
                    tfu.iia  = srcVa;
                    tfu.iis  = (uint32_t)(tfuSrc->_pitch >> 2);
                    tfu.ioa  = scanVa;
                    tfu.ios  = (gDisplay.mode.height << 16) | gDisplay.mode.width;
                    tfu.ioc  = (gDisplay.mode.pitch >> 2) << 16;
                    tfu.icfg = (101u << 16);
                    tfuAttempted = true;
                    if (IOConnectCallMethod(gDev.conn, 4, NULL, 0, &tfu, sizeof(tfu),
                                            &tfuDurationUs, &tfuOutputCount, NULL, NULL) == KERN_SUCCESS) {
                        _gpuDurationSec += (double)tfuDurationUs / 1e6;
                        tfuPresented = (tfuSrc != _presentTex) ? 2 : 1;
                    }
                }
            }
        }
        int cpuPresented = 0;
        if (!directPresented && !tfuPresented && scanCpu) {
            /* letterbox bars are cleared once per buffer and fit rectangle */
            static uint32_t gCpuFit[2][4];
            uint32_t *cf = gCpuFit[scanIdx > 0 ? 1 : 0];
            if ((fitX != 0u || fitY != 0u || fitW != gDisplay.mode.width || fitH != gDisplay.mode.height) &&
                (fitX != cf[0] || fitY != cf[1] || fitW != cf[2] || fitH != cf[3])) {
                size_t clrLen = (size_t)gDisplay.mode.height * (size_t)gDisplay.mode.pitch;
                if (clrLen > gDisplay.mode.size) clrLen = gDisplay.mode.size;
                memset(scanCpu, 0, clrLen);
            }
            cf[0] = fitX; cf[1] = fitY; cf[2] = fitW; cf[3] = fitH;
            cpuPresented = 1;
            rv_tex_sync_for_cpu(_presentTex);
            const PectinBitmap target = {scanCpu, gDisplay.mode.pitch, gDisplay.mode.size, gDisplay.mode.width, gDisplay.mode.height, 80};
            composite_texture(target, _presentTex, (PectinLayer){fitX, fitY, fitW, fitH},
                              (PectinClip){0, 0, gDisplay.mode.width, gDisplay.mode.height}, false);
        }
        /* Direct RCL / TFU job has completed (mfws_flush / SUBMIT_TFU is synchronous) or CPU stores are issued:
         * show the new frame from the next display frame start on */
        const double timingCopied = timingFd >= 0 ? rv_host_seconds() : 0.0;
        int64_t flipFrame = -1;
        if (scanIdx >= 0 && (directPresented || tfuPresented || cpuPresented)) {
            __sync_synchronize();
            flipFrame = pectin_scanout_flip(scanIdx);
        }
        if (gIsWindowServer && !PECTIN_GRAPHICS_DIAGNOSTICS) mfcs_perf_take(NULL);
        if (gIsWindowServer && PECTIN_GRAPHICS_DIAGNOSTICS) {
            const uint64_t presUs = presT0Ns ? (rv_uptime_ns() - presT0Ns) / 1000ULL : 0ULL;
            struct mfcs_perf_frame pf;
            mfcs_perf_take(&pf);
            const uint64_t totalUs = pf.csd_us + pf.shadow_tfu_us + pf.mfrp_us + pf.mfws_us + presUs;
            static int gPerfFd = -1;
            static size_t gPerfBytes = 0;
            static unsigned gPerfPolls = 0;
            static int gPerfResetArmed = 1;
            if ((gPerfPolls++ & 15u) == 0u) {
                int rfd = open("/private/tmp/pectin_perf_reset", 0);
                if (rfd >= 0) {
                    close(rfd);
                    if (gPerfResetArmed) {
                        if (gPerfFd >= 0) { close(gPerfFd); gPerfFd = -1; }
                        gPerfBytes = 0;
                        gPerfResetArmed = 0;
                    }
                } else {
                    gPerfResetArmed = 1;
                }
            }
            if (totalUs > 15000ULL || (gPectinPresentSeq % 120) == 0) {
                if (gPerfBytes < 65536u) {
                    if (gPerfFd < 0) gPerfFd = open("/private/tmp/pectin_perf.log", 0x0601, 0644);
                    if (gPerfFd >= 0) {
                        char pl[384];
                        int pn = snprintf(pl, sizeof(pl),
                            "f#%d tot=%llu csd=%llu(%u top=%s:%llu) sh=%llu(h=%u m=%u) mfrp=%llu(%u) mfws=%llu(%u) sync=%llu(b=%llu sk=%llu) pres=%llu\n",
                            gPectinPresentSeq, (unsigned long long)totalUs,
                            (unsigned long long)pf.csd_us, pf.csd_count,
                            pf.csd_top_name[0] ? pf.csd_top_name : "-", (unsigned long long)pf.csd_top_us,
                            (unsigned long long)pf.shadow_tfu_us, pf.shadow_hits, pf.shadow_misses,
                            (unsigned long long)pf.mfrp_us, pf.mfrp_passes,
                            (unsigned long long)pf.mfws_us, pf.mfws_flushes,
                            (unsigned long long)pf.sync_us, (unsigned long long)pf.sync_bytes,
                            (unsigned long long)pf.sync_skipped_bytes,
                            (unsigned long long)presUs);
                        if (pn > 0 && (size_t)pn < sizeof(pl) && gPerfBytes + (size_t)pn <= 65536u) {
                            (void)write(gPerfFd, pl, (size_t)pn);
                            gPerfBytes += (size_t)pn;
                        } else {
                            gPerfBytes = 65536u;
                        }
                    }
                }
            }
        }
        if (timingFd >= 0) {
            const double timingFlipped = rv_host_seconds();
            const unsigned sid = _presentTex->_iosurface ? IOSurfaceGetID(_presentTex->_iosurface) : 0u;
            const bool hasTfuDuration = tfuPresented != 0 && tfuOutputCount != 0;
            const char *tfuStatus = !tfuAttempted ? "unused" : !tfuPresented ? "failed" :
                                    hasTfuDuration ? "ok" : "unreported";
            const char *pathName = directPresented ? "direct"
                                 : tfuPresented == 2 ? "gpu+tfu"
                                 : tfuPresented ? "tfu"
                                 : cpuPresented ? "cpu" : "none";
            char line[384];
            int n = snprintf(line, sizeof(line),
                "present=%d sid=%u draws=%u buffer=%d hvs=%lld path=%s flush_us=%.0f acquire_us=%.0f copy_us=%.0f flip_us=%.0f"
                " stage_us=%.0f final_flush_us=%.0f tfu=%s tfu_us=%llu arm_ack_us=%.0f\n",
                gPectinPresentSeq, sid, gRvStatDraws, scanIdx, (long long)flipFrame,
                pathName,
                (timingFlushed - timingAcquired) * 1e6, (timingAcquired - timingAcquire) * 1e6,
                (timingCopied - timingCopyStart) * 1e6, (timingFlipped - timingCopied) * 1e6,
                (timingBeforeFinalFlush - timingAcquired) * 1e6, (timingFlushed - timingBeforeFinalFlush) * 1e6,
                tfuStatus, hasTfuDuration ? (unsigned long long)tfuDurationUs : 0ULL,
                flipFrame >= 0 ? timingFlipped * 1e6 : -1.0);
            if (n > 0 && (size_t)n < sizeof(line)) (void)write(timingFd, line, (size_t)n);
        }
        NSUInteger pNz = 0;
        int sampledNz = 0;
        {
            static uint32_t gSeenPresSid[16];
            static int gSeenPresCount = 0;
            static NSUInteger gLastPresW = 0, gLastPresH = 0;
            uint32_t sid = _presentTex->_iosurface ? IOSurfaceGetID(_presentTex->_iosurface) : 0u;
            int isNew = 1;
            for (int k = 0; k < gSeenPresCount; ++k) if (gSeenPresSid[k] == sid) { isNew = 0; break; }
            if (isNew && gSeenPresCount < 16) gSeenPresSid[gSeenPresCount++] = sid;
            int sizeChanged = (_presentTex->_width != gLastPresW || _presentTex->_height != gLastPresH);
            gLastPresW = _presentTex->_width; gLastPresH = _presentTex->_height;
            if (gPectinPresentSeq <= 8 || (gPectinPresentSeq % 600) == 0 || isNew || sizeChanged) {
                rv_tex_sync_for_cpu(_presentTex);
                pNz = pectin_sample_nz(_presentTex); sampledNz = 1;
                PECTIN_PRESENT_LOG("present #%d %lux%lu pf=%lu sid=%u%s rank=%d via=%s fit=%u,%u+%ux%u nz=%lu -> fb %ux%u",
                                  gPectinPresentSeq, (unsigned long)_presentTex->_width,
                                  (unsigned long)_presentTex->_height, (unsigned long)_presentTex->_pixelFormat,
                                  (unsigned)sid, isNew ? "(new)" : "", _presentRank,
                                  directPresented ? "direct" : (tfuPresented == 2 ? "gpu+tfu" : (tfuPresented == 1 ? "tfu" : "cpu")),
                                  fitX, fitY, fitW, fitH, (unsigned long)pNz, gDisplay.mode.width, gDisplay.mode.height);
            }
        }
        if (pectin_frame_trace() && frame_log.length) {
            int fd = open("/private/tmp/pectin_ws_desk.log", PECTIN_LOG_REPLACE, 0644);
            if (fd >= 0) {
                (void)write(fd, frame_log.text, frame_log.length);
                close(fd);
            }
            frame_log.length = 0;
        }
        if (gIsWindowServer) {
            /* Exact-composition statistics since the previous present. */
            static uint32_t sRvStatSeq = 0;
            static int sBusyLogs = 0;
            ++sRvStatSeq;
            int busy = (gRvStatDraws > 4 || gRvSkipCount > 0) && sBusyLogs < 300;
            if (busy && sRvStatSeq > 20) ++sBusyLogs;
            if (sRvStatSeq <= 20 || (sRvStatSeq % 120) == 0 || busy || rv_trace_on()) {
                static struct PectinTimebase sTb;
                if (!sTb.denom) { mach_timebase_info(&sTb); if (!sTb.denom) { sTb.numer = 1; sTb.denom = 1; } }
                double ms = (double)gRvStatTicks * (double)sTb.numer / (double)sTb.denom / 1e6;
                static uint64_t sPrevPresentTick = 0;
                const uint64_t nowTick = mach_absolute_time();
                double gapMs = sPrevPresentTick ? (double)(nowTick - sPrevPresentTick) * (double)sTb.numer / (double)sTb.denom / 1e6 : 0.0;
                RV_LOG("frame present#%d sid=%u(%s) rank=%d gap=%.1fms draws=%u tris=%u px=%llu skipped=%u legacy=%u cpu=%.2fms",
                       gPectinPresentSeq, _presentTex->_iosurface ? (unsigned)IOSurfaceGetID(_presentTex->_iosurface) : 0u,
                       _presentTex->_rvSurfKind == 1 || _presentTex->_rvSurfKind == 4 ? _presentTex->_rvSurfName : "-",
                       _presentRank, gapMs, gRvStatDraws, gRvStatTris, (unsigned long long)gRvStatPixels, gRvStatSkips, gRvStatLegacy, ms);
                sPrevPresentTick = nowTick;
                for (int i = 0; i < gRvSkipCount; ++i)
                    RV_LOG("  skipped %s x%u on %ux%u", gRvSkipTab[i].name, gRvSkipTab[i].n,
                           (unsigned)gRvSkipTab[i].w, (unsigned)gRvSkipTab[i].h);
            }
            gRvSkipCount = 0;
            /* Startup-only safety net (first 60 frames): avoids 144 DRAM cache-line readbacks per frame forever. */
            static int sFlatRun = 0;
            if (gPectinPresentSeq <= 60 && gRvForceLegacy != 1 && gRvStatDraws > 0 && _presentTex->_contents &&
                _presentTex->_pixelFormat == 80u && _presentTex->_width >= 64 && _presentTex->_height >= 64) {
                uint32_t first = 0; int flat = 1;
                for (int gy = 0; gy < 9 && flat; ++gy) {
                    NSUInteger py = (NSUInteger)((gy * 2 + 1) * _presentTex->_height / 18);
                    const uint32_t *row = (const uint32_t *)((const uint8_t *)_presentTex->_contents + py * _presentTex->_pitch);
                    for (int gx = 0; gx < 16; ++gx) {
                        uint32_t px = row[(gx * 2 + 1) * _presentTex->_width / 32] & 0x00ffffffu;
                        if (gx == 0 && gy == 0) first = px; else if (px != first) { flat = 0; break; }
                    }
                }
                int r = (int)((first >> 16) & 0xffu), g = (int)((first >> 8) & 0xffu), b = (int)(first & 0xffu);
                int mx = r > g ? (r > b ? r : b) : (g > b ? g : b), mn = r < g ? (r < b ? r : b) : (g < b ? g : b);
                if (flat && mx - mn >= 96) ++sFlatRun; else sFlatRun = 0;
                if (sFlatRun >= 12) {
                    gRvForceLegacy = 1;
                    RV_LOG("AUTO-FALLBACK: %d presents in a row were flat #%06x - switching WindowServer to the legacy compositor",
                           sFlatRun, (unsigned)first);
                }
            }
            gRvStatDraws = gRvStatTris = gRvStatSkips = gRvStatLegacy = 0;
            gRvStatPixels = gRvStatTicks = 0;
        }
        static int sDumpPpm = -1;
        if (sDumpPpm < 0) sDumpPpm = getenv("PECTIN_DUMP_PPM") ? 1 : 0;
        if (sDumpPpm && gIsWindowServer && (gPectinPresentSeq == 30 || gPectinPresentSeq == 120 ||
                           (gPectinPresentSeq >= 300 && (gPectinPresentSeq % 300) == 0))) {
            /* Capture exact 16:9 1280x720 bilinear-filtered screenshot from native 1920x1080 _presentTex */
            uint32_t outW = (_presentTex->_width >= 1280) ? 1280u : (uint32_t)_presentTex->_width;
            uint32_t outH = (_presentTex->_height >= 720) ? 720u  : (uint32_t)_presentTex->_height;
            dump_texture_rgb("/private/tmp/pectin_fb.ppm", _presentTex, outW, outH);
        }
        if (gPresentLogs < 24) {
            if (!sampledNz) { pNz = pectin_sample_nz(_presentTex); sampledNz = 1; }
            if (logIdx || pNz != gLastPresentNz) {
                gLastPresentNz = pNz;
                ++gPresentLogs;
                char tmp[144];
                snprintf(tmp, sizeof(tmp), "FB_PRESENT #%d %lux%lu(pf=%lu,nz=%lu) -> %ux%u",
                         gPresentLogs, (unsigned long)_presentTex->_width, (unsigned long)_presentTex->_height,
                         (unsigned long)_presentTex->_pixelFormat, (unsigned long)pNz,
                         gDisplay.mode.width, gDisplay.mode.height);
                pectin_public_log(tmp);
            }
        }
    }
    for (int i = 0; i < _sigCount; ++i) {
        if (_sigEv[i]) {
            PectinV3DEvent *ev = (PectinV3DEvent *)_sigEv[i];
            rv_event_signal(ev, _sigVal[i], YES);
            [ev release];
            _sigEv[i] = nil;
        }
    }
    _sigCount = 0;
    /* It had its place in the queue and ran while it was encoded: those behind it are next. */
    PectinV3DCommandQueue *queued = _rvQueued ? (PectinV3DCommandQueue *)_queue : nil;
    if (queued) rv_q_pop(queued, self);
    __atomic_store_n(&_status, (NSUInteger)3, __ATOMIC_RELEASE);
    os_sync_wake_by_address_all(&_status, sizeof(_status), PECTIN_SYNC_WAKE_NONE);
    rv_cb_present(self);   /* the work has run: see rv_cb_add_drawable */
    /* WindowServer's handlers do not run on the stream's thread: they may wait for a thread that waits for it. */
    const BOOL ahead = mf_stream_here();
    if (!ahead) rv_handlers_run(scheduled, self);
    static int sDefer = -1;
    if (sDefer < 0) sDefer = getenv("PECTIN_DEFER_DONE") ? 1 : 0;
    if (overlapJob || ahead) {
        struct rv_overlap *o = calloc(1, sizeof(*o));
        if (!o && ahead) __builtin_trap();
        if (o) {
            o->cb = [self retain];
            o->seq = overlapJob;
            if (ahead) o->scheduled = scheduled;
            o->done = completed;
            __atomic_store_n(&_rvOverlap, 1, __ATOMIC_RELEASE);
            dispatch_async_f(rv_overlap_queue(), o, rv_overlap_finish);
            [self release];
            return;
        }
        mfws_flush();
        rv_render_barrier(self);
    }
    if (sDefer) {
        /* experiment: completion handlers of this command buffer run after the NEXT commit */
        pectin_flush_deferred_done();
        rv_cb_release_held(self);
        for (int i = 0; i < completed.n; ++i) pectin_defer_done(self, completed.list[i]);
        free(completed.list);
        __atomic_store_n(&_status, (NSUInteger)4, __ATOMIC_RELEASE);
        os_sync_wake_by_address_all(&_status, sizeof(_status), PECTIN_SYNC_WAKE_NONE);
    } else {
    __atomic_store_n(&_status, (NSUInteger)(_rvErr[0] ? 5 /* MTLCommandBufferStatusError */ : 4), __ATOMIC_RELEASE);
    os_sync_wake_by_address_all(&_status, sizeof(_status), PECTIN_SYNC_WAKE_NONE);
    rv_cb_release_held(self);
    rv_handlers_run(completed, self);
    }
    if (queued) {
        rv_q_run(queued);
        [queued release];   /* the list's references */
        [self release];
    }
    if (logIdx) {
        char tmp[96];
        snprintf(tmp, sizeof(tmp), "commit #%d OK", logIdx);
        pectin_public_log(tmp);
    }
    [self release];
}
/* MTLCommandBufferStatusCommitted (2) until a recorded command buffer has run */
- (void)waitUntilScheduled {
    if (_rvScheduledGroup) { dispatch_group_wait(_rvScheduledGroup, ~(uint64_t)0); return; }
    while (_rvDefer && __atomic_load_n(&_status, __ATOMIC_ACQUIRE) == 2)
        os_sync_wait_on_address(&_status, 2, sizeof(_status), PECTIN_SYNC_WAIT_NONE);
}
- (void)waitUntilCompleted {
    if (_rvCompletedGroup) { dispatch_group_wait(_rvCompletedGroup, ~(uint64_t)0); return; }
    while (__atomic_load_n(&_rvOverlap, __ATOMIC_ACQUIRE))
        os_sync_wait_on_address(&_rvOverlap, 1, sizeof(_rvOverlap), PECTIN_SYNC_WAIT_NONE);
    for (NSUInteger st; _rvDefer && (st = __atomic_load_n(&_status, __ATOMIC_ACQUIRE)) >= 2 && st < 4;)
        os_sync_wait_on_address(&_status, st, sizeof(_status), PECTIN_SYNC_WAIT_NONE);
    pectin_flush_deferred_done();
}
/* Swift's "await commandBuffer.scheduled()" and "await commandBuffer.completed()" */
struct rv_cb_waiter { PectinV3DCommandBuffer *cb; id block; BOOL completed; };
static void rv_cb_wait_work(void *arg) {
    struct rv_cb_waiter *w = arg;
    if (w->completed) [w->cb waitUntilCompleted];
    else [w->cb waitUntilScheduled];
    pectin_invoke_block1(w->block, w->cb);
    [w->block release];
    [w->cb release];
    free(w);
}
static void rv_cb_wait_async(PectinV3DCommandBuffer *cb, id block, BOOL completed) {
    if (!block) return;
    const NSUInteger status = [cb status];
    if (status < 2) {
        if (completed) [cb addCompletedHandler:block];
        else [cb addScheduledHandler:block];
        return;
    }
    struct rv_cb_waiter *w = malloc(sizeof(*w));
    if (!w) __builtin_trap();
    *w = (struct rv_cb_waiter){[cb retain], [block copy], completed};
    dispatch_async_f(dispatch_get_global_queue(0, 0), w, rv_cb_wait_work);
}
- (void)__waitUntilScheduledAsync:(void (^)(id))block { rv_cb_wait_async(self, (id)block, NO); }
- (void)__waitUntilCompletedAsync:(void (^)(id))block { rv_cb_wait_async(self, (id)block, YES); }
/* -commit of a command buffer that recorded its work: Committed now (committed handlers, and the
 * signals encoded before the recording started, whose work has run), then it runs when its place in
 * the queue comes up (rv_q_run) */
- (void)rvCommitDeferred {
    if (_status >= 2) return;
    [self enqueue];
    if (_rvCompletedGroup) {
        dispatch_group_enter(_rvScheduledGroup);
        dispatch_group_enter(_rvCompletedGroup);
    }
    __atomic_store_n(&_status, (NSUInteger)2, __ATOMIC_RELEASE);
    rv_handlers_run(rv_handlers_take(&_committed), self);
    for (int i = 0; i < _sigCount; ++i) {
        if (_sigEv[i]) {
            rv_event_signal((PectinV3DEvent *)_sigEv[i], _sigVal[i], YES);
            [_sigEv[i] release];
            _sigEv[i] = nil;
        }
    }
    _sigCount = 0;
    PectinV3DCommandQueue *q = [(PectinV3DCommandQueue *)_queue retain];
    rv_q_lock(q);
    _rvReady = YES;
    rv_q_unlock(q);
    rv_q_request(q);
    [q release];
}
/* the recorded work has run: Scheduled (drawables presented, scheduled handlers), then Completed
 * or Error (completed handlers), as at the end of -commit */
- (void)rvFinishDeferred {
    rv_render_barrier(self);
    rv_cb_undefer_count(self);
    if (_gpuStart == 0.0) _gpuStart = _gpuEnd = rv_host_seconds();
    __atomic_store_n(&_status, (NSUInteger)3, __ATOMIC_RELEASE);
    os_sync_wake_by_address_all(&_status, sizeof(_status), PECTIN_SYNC_WAKE_NONE);
    if (_rvScheduledGroup) dispatch_group_leave(_rvScheduledGroup);
    rv_cb_present(self);
    rv_handlers_run(rv_handlers_take(&_scheduled), self);
    const struct rv_handlers completed = rv_handlers_take(&_completed);
    __atomic_store_n(&_status, (NSUInteger)(_rvErr[0] ? 5 : 4), __ATOMIC_RELEASE);
    os_sync_wake_by_address_all(&_status, sizeof(_status), PECTIN_SYNC_WAKE_NONE);
    if (_rvCompletedGroup) dispatch_semaphore_signal(((PectinV3DCommandQueue *)_queue)->_rvSlots);
    rv_handlers_run(completed, self);
    if (_rvCompletedGroup) dispatch_group_leave(_rvCompletedGroup);
}
- (NSUInteger)status { return __atomic_load_n(&_status, __ATOMIC_ACQUIRE); }
/* MTLGPUProtection options the caller set; content protection itself (which keeps the output from
 * unprotected readers) is not something V3D can enforce: only stored and reported back */
- (NSUInteger)protectionOptions { return _rvProtection; }
- (void)setProtectionOptions:(NSUInteger)o { _rvProtection = o; }
- (void)setResponsibleProcess:(int)pid { (void)pid; }
- (double)kernelStartTime { return 0.0; }
- (double)kernelEndTime { return _gpuDurationSec; }
- (double)GPUStartTime { return gIsWindowServer ? 0.0 : _gpuStart; }
- (double)GPUEndTime { return gIsWindowServer ? _gpuDurationSec : _gpuEnd; }
- (id)device { return _device; }
- (BOOL)conformsToProtocol:(Protocol *)aProtocol {
    const char *pn = aProtocol ? protocol_getName(aProtocol) : "";
    if (pn && (strcmp(pn, "MTLCommandBuffer") == 0 || strcmp(pn, "MTLCommandBufferSPI") == 0)) return YES;
    return [super conformsToProtocol:aProtocol];
}
- (id)commandQueue { return _queue; }
- (BOOL)retainedReferences { return YES; }
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label { if (_label) [_label release]; _label = label ? [label retain] : nil; }
- (NSError *)error {
    if (!_rvErr[0]) return nil;
    /* MTLCommandBufferErrorDomain, with the GPU's reason or MTLCommandBufferErrorInternal (1) */
    id strCls = objc_getClass("NSString"), dictCls = objc_getClass("NSDictionary"), errCls = objc_getClass("NSError");
    if (!strCls || !dictCls || !errCls) return nil;
    id dict = [dictCls dictionaryWithObject:[strCls stringWithUTF8String:_rvErr]
                                     forKey:[strCls stringWithUTF8String:"NSLocalizedDescription"]];
    return [errCls errorWithDomain:[strCls stringWithUTF8String:"MTLCommandBufferErrorDomain"]
                              code:_rvErrCode ? _rvErrCode : 1 userInfo:dict];
}
@end

@implementation PectinV3DCommandQueue
PECTIN_RESOLVE_FALLBACK
- (void)dealloc { if (_rvSlots) dispatch_release(_rvSlots); if (_label) [_label release]; [super dealloc]; }
/* residency sets: every allocation of this device is in GPU memory while it exists */
- (void)addResidencySet:(id)r { (void)r; }
- (void)addResidencySets:(const id *)r count:(NSUInteger)c { (void)r; (void)c; }
- (void)removeResidencySet:(id)r { (void)r; }
- (void)removeResidencySets:(const id *)r count:(NSUInteger)c { (void)r; (void)c; }
/* GPU frame capture is not offered: there is no capture to bound */
- (void)insertDebugCaptureBoundary { }
- (id)commandBuffer {
    PectinV3DCommandBuffer *cb = [[PectinV3DCommandBuffer alloc] init];
    cb->_device = _device; cb->_queue = self; cb->_conn = _conn; cb->_status = 0;
    if (_rvSlots) {
        cb->_rvScheduledGroup = dispatch_group_create();
        cb->_rvCompletedGroup = dispatch_group_create();
        [self retain]; /* commandQueue remains valid after completion */
        rv_cb_set_defer(cb);
    }
    return [cb autorelease];
}
- (id)commandBufferWithDescriptor:(id)desc { (void)desc; return [self commandBuffer]; }
- (id)commandBufferWithUnretainedReferences { return [self commandBuffer]; }
- (BOOL)setGPUPriority:(NSUInteger)p { (void)p; return YES; }
- (BOOL)setGPUPriority:(NSUInteger)p offset:(unsigned short)off { (void)p; (void)off; return YES; }
- (NSUInteger)getGPUPriority { return 2; }
- (BOOL)setBackgroundGPUPriority:(NSUInteger)p { (void)p; return YES; }
- (BOOL)setBackgroundGPUPriority:(NSUInteger)p offset:(unsigned short)off { (void)p; (void)off; return YES; }
- (NSUInteger)getBackgroundGPUPriority { return 2; }
- (void)setSubmissionQueue:(id)q { (void)q; }
- (void)setCompletionQueue:(id)q { (void)q; }
- (void)setSkipRender:(BOOL)s { (void)s; }
- (BOOL)skipRender { return NO; }
- (void)finish { }
- (NSUInteger)maxCommandBufferCount { return _rvSlots ? _rvLimit : 64; }
- (id)device { return _device; }
- (BOOL)conformsToProtocol:(Protocol *)aProtocol {
    const char *pn = aProtocol ? protocol_getName(aProtocol) : "";
    if (pn && (strcmp(pn, "MTLCommandQueue") == 0 || strcmp(pn, "MTLCommandQueueSPI") == 0)) return YES;
    return [super conformsToProtocol:aProtocol];
}
- (NSString *)label { return _label; }
- (void)setLabel:(NSString *)label { if (_label) [_label release]; _label = label ? [label retain] : nil; }
@end

/* The device's compiler (-[_MTLDevice compiler]).
 *
 * Metal reflects a [[stitchable]] function (-[MTLFunction arguments] / -returnType, which
 * Core Image's CIKernelReflection reads for every CIKL and Metal Core Image kernel) by asking
 * the device's compiler: -reflectionWithFunction:options:0x20000000 sync:completionHandler:.
 * Apple's GPU drivers hand out an MTLCompiler that runs their back end in MTLCompilerService;
 * _MTLDevice's own -compiler is nil, so on V3D the request went to nil, the completion handler
 * never ran, and every stitchable function had no arguments and no return type (Core Image
 * then classifies the kernel wrongly and crashes in CIKernelReflection::consolidate).
 *
 * This compiler answers the stitchable reflection from the function's AIR
 * (mf_air_stitching_reflection: the !air.stitching_info metadata, serialised in the format
 * Metal's MTLStitchingReflectionDeserializer reads; byte-identical to Apple's compiler output in
 * test_air_stitch). It has no back end: other reflection requests complete with an
 * error, and the remaining MTLCompiler requests (pipeline compilation for binary archives,
 * dynamic libraries, visible functions, shader cache statistics) behave as they did with the nil
 * compiler - no result - and are logged once per selector. */
extern id dispatch_data_create(const void *buffer, size_t size, id queue, id destructor);
@interface NSObject (PectinCompilerSig)
+ (id)instanceMethodSignatureForSelector:(SEL)sel;
@end
@interface PectinV3DCompiler : NSObject {
@public
    id _device;
}
@end
#define RV_STITCHING_REFLECTION 0x20000000u   /* the reflection option -[_MTLFunctionInternal arguments] sends */
@implementation PectinV3DCompiler
- (id)device { return _device; }
- (uint64_t)compilerFlags { return 0; }
- (void)reflectionWithFunction:(id)fn options:(NSUInteger)opts sync:(BOOL)sync
             completionHandler:(void (^)(NSUInteger, id, id))handler {
    (void)sync;   /* answered synchronously either way */
    char err[360];
    err[0] = '\0';
    void *blob = NULL;
    size_t n = 0;
    NSString *nm = fn && [fn respondsToSelector:@selector(name)] ? [fn name] : nil;
    const char *name = nm ? [nm UTF8String] : NULL;
    if (!(opts & RV_STITCHING_REFLECTION)) {
        snprintf(err, sizeof(err), "reflection of %s (options 0x%lx): V3D has no Metal back-end compiler; "
                 "only stitchable-function reflection is available", name ? name : "?", (unsigned long)opts);
    } else {
        id bc = fn && [fn respondsToSelector:@selector(bitcodeData)] ? [fn bitcodeData] : nil;
        const void *bytes = bc ? [bc bytes] : NULL;
        const NSUInteger len = bc ? [bc length] : 0;
        if (!bytes || !len)
            snprintf(err, sizeof(err), "stitching reflection of %s: the function has no AIR", name ? name : "?");
        else if (mf_air_stitching_reflection(bytes, len, name, &blob, &n, err, sizeof(err)) != 0)
            blob = NULL;
    }
    id data = blob ? dispatch_data_create(blob, n, nil, nil /* DISPATCH_DATA_DESTRUCTOR_DEFAULT: copies */) : nil;
    free(blob);
    if (!data) {
        static int sLogs = 0;
        if (sLogs < 24) { ++sLogs; pectin_public_log(err[0] ? err : "stitching reflection: out of memory"); }
    }
    if (handler)
        handler(data ? 0 : 1, data, data ? nil : [NSString stringWithUTF8String:err[0] ? err : "out of memory"]);
    if (data) [data release];
}
- (id)methodSignatureForSelector:(SEL)sel {
    id real = objc_getClass("MTLCompiler");
    id sig = real ? [real instanceMethodSignatureForSelector:sel] : nil;
    if (!sig) sig = [super methodSignatureForSelector:sel];
    return sig ? sig : pectin_stub_signature(sel);
}
- (void)forwardInvocation:(id)inv {
    if (!inv) return;
    id sig = [inv methodSignature];
    const NSUInteger rlen = sig ? [sig methodReturnLength] : 0;
    if (rlen > 0 && rlen <= 256) {
        uint8_t zero[256];
        memset(zero, 0, rlen);
        [inv setReturnValue:zero];
    }
    static SEL sLogged[32];
    static int sN = 0;
    SEL sel = (SEL)[inv selector];
    for (int i = 0; i < sN; ++i)
        if (sLogged[i] == sel) return;
    if (sN < 32) {
        sLogged[sN++] = sel;
        char m[240];
        snprintf(m, sizeof(m), "-[MTLCompiler %s]: V3D has no Metal back-end compiler (no result, as with no compiler)",
                 sel ? sel_getName(sel) : "?");
        pectin_public_log(m);
    }
}
@end

/* An add-on's device for WindowServer or an app (kernel hook: addon_slot.h). Nil without one, or when it declines. */
static id rv_addon_device(const char *symbol, mach_port_t port) {
    void *bundle = dlopen(ADDON_DESKTOP_BUNDLE, 5 /* RTLD_LAZY | RTLD_LOCAL */);
    id (*make)(uint32_t) = bundle ? (id (*)(uint32_t))dlsym(bundle, symbol) : NULL;
    return make ? make(port) : nil;
}

/* The kernel announces a scaler that processes HDR, without which QuartzCore offers no HDR modes, but nothing
 * can use it. QuartzCore's own settings make it adapt HDR videos, and copy a mirrored display's picture, on the GPU:
 * WindowServer aborts when it opens the scaler for mirroring. With an add-on the kernel announces none. */
static void rv_scale_on_gpu(void) {
    static int done;
    if (__atomic_exchange_n(&done, 1, __ATOMIC_ACQ_REL)) return;
    const char *(*option)(unsigned) = (const char *(*)(unsigned))dlsym((void *)-2, "CAGetDebugOptionEnvVariableName");
    const char *(*value)(unsigned) = (const char *(*)(unsigned))dlsym((void *)-2, "CAGetDebugValueEnvVariableName");
    void (*setOption)(unsigned, unsigned) = (void (*)(unsigned, unsigned))dlsym((void *)-2, "CASetDebugOption");
    void (*setValue)(unsigned, unsigned) = (void (*)(unsigned, unsigned))dlsym((void *)-2, "CASetDebugValue");
    if (!option || !value || !setOption || !setValue) return;
    const unsigned copies = 183;
    const char *c = option(copies);
    if (c && !strcmp(c, "CA_FORCE_COPY_SURFACE_GPU")) setOption(copies, 1);
    else pectin_public_log("QuartzCore has no setting for mirroring on the GPU");
    /* QuartzCore uses only the scaler for mirroring if this says yes */
    void *(*string)(const void *, const char *, unsigned) = (void *(*)(const void *, const char *, unsigned))dlsym((void *)-2, "CFStringCreateWithCString");
    unsigned char (*answer)(void *) = (unsigned char (*)(void *))dlsym((void *)-2, "MGGetBoolAnswer");
    const char *prog = getprogname();
    if (string && answer && prog && !strcmp(prog, "WindowServer")) {
        void *key = string(NULL, "IsVirtualDevice", 0x08000100 /* UTF-8 */);
        pectin_public_log(answer(key) ? "MobileGestalt: a virtual device" : "MobileGestalt: not a virtual device");
    }
    const unsigned forced = 62, which = 65, gpu = 2;
    const char *a = option(forced), *b = value(which);
    if (!a || strcmp(a, "CA_FORCE_PREFERRED_TONEMAP_ACCELERATOR") || !b || strcmp(b, "CA_PREFERRED_TONEMAP_ACCELERATOR")) {
        pectin_public_log("QuartzCore has no setting for HDR videos on the GPU");
        return;
    }
    setValue(which, gpu);
    setOption(forced, 1);
}

@implementation PectinV3DDevice
PECTIN_RESOLVE_FALLBACK
- (instancetype)initWithAcceleratorPort:(mach_port_t)port { return [self initWithAcceleratorPort:port options:0]; }
- (instancetype)initWithAcceleratorPort:(mach_port_t)port options:(uint64_t)opts {
    (void)opts;
    rv_scale_on_gpu();
    const char *prog = getprogname();
    if (prog && strcmp(prog, "WindowServer") == 0) {
        if (getenv("PECTIN_NO_METAL_WS")) { return nil; }
        id addon = rv_addon_device(ADDON_DESKTOP_SYMBOL, port);
        if (addon) return addon;
        gDev.isWindowServer = 1;
        gIsWindowServer = 1;
        /* One pipeline compile can use three cores. Leave time for WindowServer to render. */
        mfrp_set_compile_threads(1);
        /* These threads draw. They must not wait for the disk to keep a shader. */
        mfcs_write_cache_behind();
    } else {
        /* Apps can opt out with PECTIN_NO_METAL_APP.
         * Do NOT call [self release] before [super init], as -[_MTLDevice dealloc] calls dispatch_release() on NULL ivars. */
        if (getenv("PECTIN_NO_METAL_APP")) return nil;
        id addon = access(ADDON_APPS_LIST, 0 /* F_OK */) == 0 ? rv_addon_device(ADDON_APP_SYMBOL, port) : nil;
        if (addon) return addon;
    }
    gDev.useHwBo = (!gDev.isWindowServer && !getenv("PECTIN_CPU_ONLY")) ? 1 : 0;
    self = [super init];
    if (!self) return nil;
    gDev.accelPort = port;
    if (!gDev.conn) {
        if (IOServiceOpen(port, mach_task_self(), 0, &gDev.conn) != KERN_SUCCESS) { [self release]; return nil; }
    }
    IORegistryEntryGetRegistryEntryID(port, &gDev.registryID);
    PectinGpuInfo info;
    size_t sz = sizeof(info);
    memset(&info, 0, sz);
    if (IOConnectCallStructMethod(gDev.conn, PECTIN_GPU_INFO, NULL, 0, &info, &sz) == KERN_SUCCESS && info.iprev) {
        gDev.ver = info.ver; gDev.iprev = info.iprev; gDev.totalQpus = info.total_qpus;
    } else {
        gDev.ver = gDev.iprev = gDev.totalQpus = 0;
    }
    /* The 3D/2D engine context (about 10 MB of GPU buffers) serves WindowServer's compositor and
     * the experimental application render passes (PECTIN_METAL_APP); application compute
     * pipelines use mfcs, which allocates on first use. */
    if (!gDev.hwCtx.initialized && !getenv("PECTIN_CPU_ONLY") &&
        (gDev.isWindowServer || getenv("PECTIN_METAL_APP"))) {
        if (gDev.iprev && pectin_initialize(&gDev.hwCtx, gDev.conn, &info)) {
            char msg[96];
            snprintf(msg, sizeof(msg), "V3D %u.%u.%u HW %u-QPU 3D/2D ENGINE ONLINE!",
                     gDev.ver / 10, gDev.ver % 10, gDev.iprev, gDev.totalQpus);
            pectin_public_log(msg);
        }
    }
    if (gDev.isWindowServer && !gDev.displayDirectedSwaps && gDev.conn &&
        !getenv("PECTIN_CPU_ONLY")) {
        uint64_t version = 2u, outputs = 0u;
        uint32_t count = 1u;
        if (IOConnectCallScalarMethod(gDev.conn, PECTIN_ENABLE_DISPLAY_SWAPS, &version, 1u, &outputs, &count) == KERN_SUCCESS &&
            count == 1u && outputs == 2u) {
            gDev.displayDirectedSwaps = 1;
            PECTIN_TRACE("IOMFB display-directed hardware swaps enabled");
            if (IOServiceOpen(port, mach_task_self(), 0, &gDev.waitConn) != KERN_SUCCESS) gDev.waitConn = 0;   /* tint.h */
        }
    }
    if (gDev.isWindowServer && gDev.conn && !gDisplay.cpu[0] &&
        pectin_refresh_display(&gDisplay, gDev.conn) == PectinDisplayReplaced) {
        PECTIN_TRACE("Mapped display %ux%u pitch=%u size=%u gpuVa=0x%x", gDisplay.mode.width,
                    gDisplay.mode.height, gDisplay.mode.pitch, gDisplay.mode.size, gDisplay.gpuVa);
    }
    return self;
}
/* MTLCopyDeviceForRegistryID asks the accelerator for the outermost device. */
- (void)_setDeviceWrapper:(id)wrapper { _wrapper = wrapper; }
- (id)_deviceWrapper {
    id wrapper = _wrapper;
    return wrapper ? [wrapper _deviceWrapper] : self;
}
- (void)_setAcceleratorService:(id)svc { gDev.accelService = svc; }
- (id)_acceleratorService { return gDev.accelService; }
- (mach_port_t)acceleratorPort { return gDev.accelPort; }
- (void)_purgeDevice { }
- (id)compiler {
    static PectinV3DCompiler *sCompiler = nil;
    if (!sCompiler) {
        PectinV3DCompiler *c = [[PectinV3DCompiler alloc] init];
        c->_device = self;
        if (!__sync_bool_compare_and_swap(&sCompiler, nil, c)) [c release];
    }
    return sCompiler;
}
/* Metal uses this frozen feature profile to select the compiler and AIR slice
 * without identifying V3D as an Apple GPU. */
- (NSUInteger)featureProfile { return 10001; }
- (void)initFeatureQueries { }
- (id)architecture {
    static PectinV3DArchitecture *sArch = nil;
    if (!sArch) sArch = [[PectinV3DArchitecture alloc] init];
    return sArch;
}
- (NSString *)vendorName { return [NSString stringWithUTF8String:"Broadcom"]; }
- (NSString *)familyName { return [NSString stringWithUTF8String:"VideoCore VII"]; }
- (NSString *)productName {
    if (!gDev.ver) return [NSString stringWithUTF8String:"Broadcom VideoCore VII"];
    char name[80];
    snprintf(name, sizeof(name), "Broadcom VideoCore VII (V3D %u.%u.%u)",
             gDev.ver / 10, gDev.ver % 10, gDev.iprev);
    return [NSString stringWithUTF8String:name];
}
/* NO as on every Apple GPU: V3D loads and stores no packed 24-bit depth here */
- (BOOL)isDepth24Stencil8PixelFormatSupported { return NO; }
- (NSUInteger)readWriteTextureSupport { return 1; }
- (NSUInteger)argumentBuffersSupport { return 0; /* Tier 1 */ }
/* V3D backs threadgroup memory with a GPU buffer. The limit covers all bindings combined. */
- (NSUInteger)maxThreadgroupMemoryLength { return MFCS_MAX_THREADGROUP_MEMORY; }
- (NSUInteger)maxArgumentBufferSamplerCount { return 96; }
- (BOOL)areRasterOrderGroupsSupported { return NO; }
- (BOOL)areProgrammableSamplePositionsSupported { return NO; }
- (BOOL)areBarycentricCoordsSupported { return NO; }
- (BOOL)isBCTextureCompressionSupported { return YES; }
- (BOOL)supportsBCTextureCompression { return YES; }
- (NSUInteger)location { return 0; }
- (NSUInteger)locationNumber { return 0; }
- (uint64_t)maxTransferRate { return 0; }
- (uint64_t)peerGroupID { return 0; }
- (uint32_t)peerCount { return 0; }
- (uint32_t)peerIndex { return 0; }
- (id)counterSets { return nil; }
- (BOOL)supportsCounterSampling:(NSUInteger)pt { (void)pt; return NO; }
/* the V3D TMU cannot filter 32-bit float (Mesa v3dvx_formats.c); no multisample textures (C11) */
- (BOOL)supports32BitFloatFiltering { return NO; }
- (BOOL)supports32BitMSAA { return YES; }
- (BOOL)supportsQueryTextureLOD { return YES; }
- (BOOL)supportsNonUniformThreadgroupSize { return YES; }
- (BOOL)supportsFunctionPointersFromRender { return NO; }
- (BOOL)supportsPullModelInterpolation { return NO; }
- (BOOL)supportsShaderBarycentricCoordinates { return NO; }
- (BOOL)supportsFunctionPointers { return NO; }
- (BOOL)supportsDynamicLibraries { return NO; }
- (BOOL)supportsRaytracing { return NO; }
- (BOOL)supportsPrimitiveMotionBlur { return NO; }
/* Use the same uptime clock for both timestamps and command buffer execution times. */
- (void)sampleTimestamps:(uint64_t *)cpu gpuTimestamp:(uint64_t *)gpu {
    static struct PectinTimebase tb = { 0, 0 };
    if (!tb.denom) mach_timebase_info(&tb);
    const uint64_t t = mach_absolute_time();
    const uint64_t ns = tb.numer && tb.denom ? (uint64_t)(((unsigned __int128)t * tb.numer) / tb.denom) : t;
    if (cpu) *cpu = ns;
    if (gpu) *gpu = ns;
}
- (void)dealloc { [super dealloc]; }
- (BOOL)conformsToProtocol:(Protocol *)aProtocol {
    const char *pn = aProtocol ? protocol_getName(aProtocol) : "";
    if (pn && (strcmp(pn, "MTLDevice") == 0 || strcmp(pn, "MTLDeviceSPI") == 0)) return YES;
    return [super conformsToProtocol:aProtocol];
}
- (NSString *)name { return [self productName]; }
- (uint64_t)registryID { return gDev.registryID ? gDev.registryID : 0x27127107ULL; }
- (BOOL)hasUnifiedMemory { return YES; }
- (BOOL)isLowPower { return NO; }
- (BOOL)isHeadless { return NO; }
- (BOOL)isRemovable { return NO; }
- (uint64_t)recommendedMaxWorkingSetSize { return [self sharedMemorySize]; }
/* an eighth of the memory: 1 GB (the kernel's limit) with 8 GB, 512 MB with 4 GB */
- (NSUInteger)maxBufferLength {
    extern int sysctlbyname(const char *, void *, size_t *, void *, size_t);
    uint64_t m = 0; size_t n = sizeof(m);
    return sysctlbyname("hw.memsize", &m, &n, NULL, 0) == 0 && m > (6ULL << 30) ? 1024UL * 1024UL * 1024UL : 512UL * 1024UL * 1024UL;
}
- (NSUInteger)currentAllocatedSize { return (NSUInteger)gDev.allocatedBytes; }
- (MTLSize)maxThreadsPerThreadgroup { MTLSize s = {1024, 1024, 1024}; return s; }
/* Memory the GPU works in: system RAM (no VRAM), bounded by V3D's 32-bit MMU address space;
 * 3/4 of RAM is left to the GPU like on other unified-memory Macs. */
- (uint64_t)sharedMemorySize {
    uint64_t mem = 0; size_t len = sizeof(mem);
    if (sysctlbyname("hw.memsize", &mem, &len, NULL, 0) != 0 || !mem) mem = 4ULL << 30;
    uint64_t gpu = mem / 4 * 3;
    return gpu < (4ULL << 30) ? gpu : (4ULL << 30);
}
- (uint64_t)dedicatedMemorySize { return 0; }
/* compute binding limits of the AIR kernel path (mfcs.h) */
- (NSUInteger)maxComputeBuffers { return 31; }
- (NSUInteger)maxComputeTextures { return 16; }
- (NSUInteger)maxComputeSamplers { return 16; }
- (NSUInteger)maxComputeThreadgroupMemory { return MFCS_MAX_THREADGROUP_MEMORY; }
/* whether 'address' is in a library, and there in a function whose name contains 'function' (NULL: any) */
static BOOL rv_called_by(const void *address, const char *library, const char *function) {
    PectinDlInfo info;
    if (!dladdr(address, &info) || !info.dli_fname) return NO;
    const char *name = info.dli_fname;
    for (const char *c = name; *c; ++c) if (*c == '/') name = c + 1;
    if (strcmp(name, library)) return NO;
    if (!function) return YES;
    const size_t n = strlen(function);
    for (const char *c = info.dli_sname; c && *c; ++c) if (!strncmp(c, function, n)) return YES;
    return NO;
}
/* Finding the name of a function takes tens of microseconds, and Core Animation asks with every surface it draws to.
 * Only few places ask, so their answers stay: the address of the code with the answer in the lowest bit. */
typedef struct { _Atomic uintptr_t places[16]; } PectinCallers;
static BOOL rv_known_caller(PectinCallers *callers, const void *address, BOOL (*check)(const void *)) {
    const uintptr_t place = (uintptr_t)address & ~(uintptr_t)1;
    for (size_t i = 0; i < 16; ++i) {
        _Atomic uintptr_t *slot = &callers->places[(place / 4 + i) % 16];
        const uintptr_t known = __c11_atomic_load(slot, __ATOMIC_RELAXED);
        if (known && (known & ~(uintptr_t)1) == place) return known & 1;
        if (!known) {
            const BOOL answer = check(address);
            uintptr_t empty = 0;
            __c11_atomic_compare_exchange_strong(slot, &empty, place | (answer ? 1 : 0), __ATOMIC_RELAXED, __ATOMIC_RELAXED);
            return answer;
        }
    }
    return check(address);
}
static BOOL rv_called_by_opengl(const void *address) { return rv_called_by(address, "AppleMetalOpenGLRenderer", NULL); }
static BOOL rv_called_for_formats(const void *address) {
    return rv_called_by(address, "Metal", "MTLPixelFormatGetInfo") || rv_called_by(address, "libANGLE-shared.dylib", NULL);
}
- (BOOL)supportsFamily:(NSInteger)family {
    /* Mac1/Mac2, Common2 and Common3 imply more than this device has (indirect
     * command buffers): applications get Common1 only. Indirect draws and
     * dispatches themselves work (read at execution time).
     * WebKit starts WebGL only on Mac2.
     * Unlike Apple: WebGL then offers textures of 16384 texels, and creating one larger than
     * RV_MAX_TEX_DIM_2D fails with a WebGL error. */
    if (family == 2002) {
        const char *prog = getprogname();
        return prog && !strcmp(prog, "com.apple.WebKit.GPU");
    }
    /* AppleMetalOpenGLRenderer takes the limits of one of Apple's GPUs from this.
     * Unlike Apple: only that caller gets the answer, as the device has not all of Apple7's features. */
    static PectinCallers opengl, formats;
    if (family == 1007) return rv_known_caller(&opengl, __builtin_return_address(0), rv_called_by_opengl);
    /* Metal's table of pixel formats has the 16-bit and compressed ones only for these families, and so has WebGL. */
    if (family == 1001 || family == 1002) return rv_known_caller(&formats, __builtin_return_address(0), rv_called_for_formats);
    return family == 3001 ? YES : NO;
}
/* the MTLFeatureSet values (iOS, tvOS, macOS GPU families 1/2): all of them imply features this
 * device lacks (indirect command buffers) */
- (BOOL)supportsFeatureSet:(NSUInteger)fs { (void)fs; return NO; }
/* V3D's tile buffer holds 1 or 4 samples per pixel (TILE_RENDERING_MODE_CFG multisample_mode_4x);
 * 4x textures, render passes, resolves, sample masks, per-sample shading and texture2d_ms reads */
- (BOOL)supportsTextureSampleCount:(NSUInteger)count { return count == 1 || count == 4; }
/* The encoder and pipeline accept one view. V3D has no multiview support. */
- (BOOL)supportsVertexAmplificationCount:(NSUInteger)count { return count == 1; }
/* V3D's 4x sample positions (fixed: no programmable positions; Mesa v3d_get_sample_position for
 * V3D 4.2+: x = 0.5 + {-1, 3, -3, 1}[i] / 8, y = 1/8 + i / 4), in the same order as the host Mac's GPU
 * reports and renders its own (ms_capture): (0.375, 0.125), (0.875, 0.375), (0.125, 0.625),
 * (0.625, 0.875) */
- (void)getDefaultSamplePositions:(MTLSamplePosition *)pos count:(NSUInteger)count {
    static const float p4[4][2] = { { 0.375f, 0.125f }, { 0.875f, 0.375f }, { 0.125f, 0.625f }, { 0.625f, 0.875f } };
    for (NSUInteger i = 0; pos && i < count; ++i) {
        pos[i].x = count == 4 ? p4[i][0] : 0.5f;
        pos[i].y = count == 4 ? p4[i][1] : 0.5f;
    }
}
- (id)newCommandQueue { return [self newCommandQueueWithMaxCommandBufferCount:64]; }
- (id)newCommandQueueWithMaxCommandBufferCount:(NSUInteger)maxCount {
    PectinV3DCommandQueue *q = [[PectinV3DCommandQueue alloc] init];
    static int sAsyncCb = -1;
    if (__atomic_load_n(&sAsyncCb, __ATOMIC_RELAXED) < 0) {
        const char *a = getenv("PECTIN_ASYNC_CB");
        __atomic_store_n(&sAsyncCb, a && !strcmp(a, "1"), __ATOMIC_RELAXED);
    }
    if (!gIsWindowServer && __atomic_load_n(&sAsyncCb, __ATOMIC_RELAXED)) {
        q->_rvLimit = maxCount ? maxCount : 64;
        if (q->_rvLimit > ((NSUInteger)-1 >> 1) ||
            !(q->_rvSlots = dispatch_semaphore_create((intptr_t)q->_rvLimit))) {
            [q release]; return nil;
        }
    }
    q->_device = self; q->_conn = gDev.conn;
    return q;
}
- (id)newBufferWithLength:(NSUInteger)length options:(NSUInteger)options {
    /* private storage (2 << 4): the app gets no pointer, so the CPU maps it only if the driver needs to */
    return [[PectinV3DBuffer alloc] initWithDevice:self conn:gDev.conn length:length
                                               noMap:!gIsWindowServer && (options & 0xF0u) == 0x20u];
}
- (id)newBufferWithBytes:(const void *)ptr length:(NSUInteger)length options:(NSUInteger)options {
    PectinV3DBuffer *b = [self newBufferWithLength:length options:options];
    if (b && ptr && length) {
        if (rv_buf_cpu(b)) memcpy(b->_contents, ptr, length);
        NSRange r = {0, length}; [b didModifyRange:r];
    }
    return b;
}
- (id)newBufferWithBytesNoCopy:(void *)ptr length:(NSUInteger)length options:(NSUInteger)options deallocator:(id)dealloc {
    (void)options;
    if (!ptr || !length) return [self newBufferWithLength:(length ? length : 4096) options:options];
    PectinV3DBuffer *b = [[PectinV3DBuffer alloc] initNoCopyWithDevice:self bytes:ptr length:length deallocator:dealloc];
    if (b && gIsWindowServer && !rv_map_client_memory(b)) {
        [b->_deallocator release];   /* the memory stays the caller's */
        b->_deallocator = nil;
        [b release];
        return nil;
    }
    return b;
}
/* Keep IOSurface failures visible to every client, including WindowServer. */
static void rv_iosurface_refused(uint32_t sid, const char *why) {
    static int sLogs = 0;
    if (sLogs >= 16) return;
    ++sLogs;
    char b[160];
    snprintf(b, sizeof(b), "IOSurface texture (surface %u) refused: %s", sid, why);
    pectin_public_log(b);
}
static BOOL rv_pf_known(NSUInteger pf, BOOL iosurface) {
    /* 2-plane formats: only over an IOSurface, whose planes they read */
    if (pectin_compressed(pf)) return !iosurface;
    if (pf == 505u) return iosurface && gIsWindowServer;
    if (pf == 543u) return iosurface;   /* 'x420', the raw values: for compute (HDRProcessing) */
    if (pf == 500u || pf == 502u || pf == 503u || pf == 550u || pf == 551u) return iosurface;
    switch (pf) {
        case 1: case 10: case 11: case 12: case 13: case 14:                         /* 8-bit */
        case 20: case 22: case 23: case 24: case 25: case 30: case 31: case 32: case 33: case 34:
        case 40: case 41: case 42: case 43: case 240: case 241: case 501: case 562:  /* 16-bit */
        case 53: case 54: case 55: case 60: case 62: case 63: case 64: case 65:
        case 70: case 71: case 72: case 73: case 74: case 75: case 80: case 81:
        case 84: case 90: case 91: case 92: case 93: case 94: case 554: case 555:             /* 32-bit */
        case 250: case 252: case 253: case 255: case 260:                            /* depth / stencil */
        case 103: case 104: case 105: case 110: case 112: case 113: case 114: case 115:
        case 552: case 553: case 123: case 124: case 125:                            /* 64/128-bit */
            return YES;
        default:
            return NO;
    }
}
static const char *rv_tex_desc_refusal(id desc, BOOL iosurface, char *buf, size_t n) {
    if (!desc) return NULL;
    const NSUInteger tt = [desc respondsToSelector:@selector(textureType)] ? [desc textureType] : 2u;
    const NSUInteger d = [desc respondsToSelector:@selector(depth)] ? [desc depth] : 1u;
    const NSUInteger al = [desc respondsToSelector:@selector(arrayLength)] ? [desc arrayLength] : 1u;
    const NSUInteger sc = [desc respondsToSelector:@selector(sampleCount)] ? [desc sampleCount] : 1u;
    const NSUInteger pf = [desc pixelFormat];
    const int kind = rv_mtl_kind(tt);
    const NSUInteger lv = [desc respondsToSelector:@selector(mipmapLevelCount)] ? [desc mipmapLevelCount] : 1u;
    if (tt == 8u) snprintf(buf, n, "texture type 8: multisample arrays are not supported");
    else if ((tt == 4u || sc > 1u) && gDev.isWindowServer)
        snprintf(buf, n, "texture type %lu, sample count %lu: WindowServer's compositor renders single-sampled (4x "
                 "render passes are the application encoder's)", (unsigned long)tt, (unsigned long)sc);
    else if (tt == 4u && sc != 4u)
        snprintf(buf, n, "sample count %lu: V3D's tile buffer holds 1 or 4 samples per pixel (supportsTextureSampleCount)",
                 (unsigned long)sc);
    else if (tt != 4u && sc > 1u)
        snprintf(buf, n, "sample count %lu for a type %lu texture", (unsigned long)sc, (unsigned long)tt);
    else if (tt == 4u && lv > 1u) snprintf(buf, n, "a 4x texture with %lu mipmap levels", (unsigned long)lv);
    else if (pectin_texel_format(pf) && !rv_blocks_kind(pf, kind))
        snprintf(buf, n, "format %lu for a type %lu texture", (unsigned long)pf, (unsigned long)tt);
    else if (pectin_pvrtc(pf) && ([desc width] != [desc height] || ([desc width] & ([desc width] - 1))))
        snprintf(buf, n, "PVRTC of %lux%lu (a square with a power of two on each side)", (unsigned long)[desc width],
                 (unsigned long)[desc height]);
    else if (kind < 0) snprintf(buf, n, "texture type %lu is not supported", (unsigned long)tt);
    else if (iosurface && kind != RV_TEX_2D) snprintf(buf, n, "texture type %lu over an IOSurface (2D only)", (unsigned long)tt);
    else if (d > 1u && kind != RV_TEX_3D) snprintf(buf, n, "depth %lu for a type %lu texture", (unsigned long)d, (unsigned long)tt);
    else if (al > 1u && kind != RV_TEX_1D_ARRAY && kind != RV_TEX_2D_ARRAY && kind != RV_TEX_CUBE_ARRAY)
        snprintf(buf, n, "array length %lu for a type %lu texture", (unsigned long)al, (unsigned long)tt);
    else if (rv_swz_norm(rv_desc_swizzle(desc)) == 0xffffffffu)
        snprintf(buf, n, "swizzle %08x (a channel value above 5 is not a MTLTextureSwizzle)", rv_desc_swizzle(desc));
    else if (!rv_pf_known(pf, iosurface))
        snprintf(buf, n, "pixel format %lu (%s)", (unsigned long)pf,
                 pf >= 500u && pf <= 551u ? "2-plane: only over an IOSurface" : "compressed or not supported");
    else return NULL;
    return buf;
}
/* Mesa limits V3D texture dimensions to avoid GPU hangs (broadcom/common/v3d_limits.h). */
#define RV_MAX_TEX_DIM 4096u
/* Single-sample 2D textures use Mesa’s larger v3d_nonmsaa_texture_size_limit.
 * MetalPerformanceShaders may retry refused temporary allocations indefinitely. */
#define RV_MAX_TEX_DIM_2D 7680u
#define RV_MAX_TEX_DIM_3D 2048u
#define RV_MAX_TEX_LAYERS 2048u
static const char *rv_tex_size_refusal(id desc, char *buf, size_t n) {
    const NSUInteger tt = [desc respondsToSelector:@selector(textureType)] ? [desc textureType] : 2u;
    const NSUInteger w = [desc width], h = [desc height];
    const NSUInteger d = [desc respondsToSelector:@selector(depth)] ? [desc depth] : 1u;
    const NSUInteger al = [desc respondsToSelector:@selector(arrayLength)] ? [desc arrayLength] : 1u;
    const NSUInteger lim = rv_mtl_kind(tt) == RV_TEX_3D ? RV_MAX_TEX_DIM_3D : tt == 2u || tt == 3u ? RV_MAX_TEX_DIM_2D : RV_MAX_TEX_DIM;
    if (w > lim || h > lim || (rv_mtl_kind(tt) == RV_TEX_3D && d > lim))
        snprintf(buf, n, "above %lu texels per dimension (the largest texture V3D is known to handle)", (unsigned long)lim);
    else if (al > RV_MAX_TEX_LAYERS) snprintf(buf, n, "array length %lu above %u", (unsigned long)al, RV_MAX_TEX_LAYERS);
    else return NULL;
    return buf;
}
/* Apply the same descriptor contract to every Metal client. */
static BOOL rv_tex_desc_ok(id desc, BOOL iosurface, const char *what) {
    char why[96];
    if (!rv_tex_desc_refusal(desc, iosurface, why, sizeof(why)) &&
        !rv_tex_size_refusal(desc, why, sizeof(why))) return YES;
    static int logged = 0;
    if (logged < 24) {
        ++logged;
        char message[220];
        snprintf(message, sizeof(message), "%s %lux%lu refused (%s)", what,
                 (unsigned long)[desc width], (unsigned long)[desc height], why);
        pectin_public_log(message);
    }
    return NO;
}
- (id)newTextureWithDescriptor:(id)desc { return [self rvNewTexture:desc heap:nil]; }
- (id)rvNewTexture:(id)desc heap:(PectinV3DHeap *)heap {
    NSUInteger w = 256, h = 256, pf = 80;
    if (desc && !rv_tex_desc_ok(desc, NO, "newTextureWithDescriptor:")) return nil;
    if (desc) { w = [desc width]; h = [desc height]; pf = [desc pixelFormat]; }
    if (!w) w = 1; if (!h) h = 1;
    /* the texture's type and images (a descriptor still refused - kept as 2D in a verified
     * process, rv_tex_desc_ok - is one 2D image) */
    uint8_t kind = RV_TEX_2D;
    NSUInteger imgs = 1, dep = 1;
    char kwhy[160];
    if (desc && !rv_tex_desc_refusal(desc, NO, kwhy, sizeof(kwhy)) && [desc respondsToSelector:@selector(textureType)]) {
        const int k = rv_mtl_kind([desc textureType]);
        kind = k >= 0 ? (uint8_t)k : RV_TEX_2D;
        if (kind == RV_TEX_3D && [desc respondsToSelector:@selector(depth)]) dep = [desc depth] ? [desc depth] : 1;
        else if (kind == RV_TEX_CUBE) imgs = 6;
        else if ((kind == RV_TEX_1D_ARRAY || kind == RV_TEX_2D_ARRAY) && [desc respondsToSelector:@selector(arrayLength)])
            imgs = [desc arrayLength] ? [desc arrayLength] : 1;
        else if (kind == RV_TEX_CUBE_ARRAY)   /* 6 images per cube, slice 6 * index + face */
            imgs = 6u * ([desc respondsToSelector:@selector(arrayLength)] && [desc arrayLength] ? [desc arrayLength] : 1u);
        if (kind == RV_TEX_1D || kind == RV_TEX_1D_ARRAY) h = 1;
    }
    const NSUInteger imgs0 = kind == RV_TEX_3D ? dep : imgs;
    NSUInteger bpp = pectin_bpp(pf);
    /* 4x: the samples, rows of 2 x width pixels, 2 x height of them (_rvKind) */
    const NSUInteger msf = kind == RV_TEX_2D_MS ? 2u : 1u;
    const PectinBlock block = pectin_block(pf);
    /* Depth32Float_Stencil8 and Stencil8 hold UIF S8 (mfrp_zs_pitch, mfrp_s8_pitch) */
    NSUInteger pitch = pf == 260   ? mfrp_zs_pitch(w * msf, h * msf)
                       : pf == 253 ? mfrp_s8_pitch(w * msf, h * msf)
                                   : ((msf * pectin_blocks(w, block.width) * bpp) + 63) & ~63UL;
    NSUInteger bytes = pitch * pectin_blocks(h, block.height) * msf;
    PECTIN_TRACE("newTex %lux%lu pf=%lu bpp=%lu", (unsigned long)w, (unsigned long)h, (unsigned long)pf, (unsigned long)bpp);
    PectinV3DTexture *tex = [[PectinV3DTexture alloc] init];
    tex->_device = self; tex->_conn = gDev.conn;
    tex->_width = w; tex->_height = h; tex->_pitch = pitch; tex->_pixelFormat = pf; tex->_bytesLen = bytes;
    rv_ycc_describe(tex);
    tex->_cpuDirty = 1;
    tex->_contentGen = ++gPectinTexGen;
    tex->_rvKind = kind;
    tex->_rvImgs = imgs;
    tex->_rvDepth = dep;
    /* mip levels (e.g. QuartzCore variable-blur pyramids): raster after level 0 in the same BO;
     * each level holds its images one after the other */
    NSUInteger levels = desc && [desc respondsToSelector:@selector(mipmapLevelCount)] ? [desc mipmapLevelCount] : 1;
    NSUInteger total = bytes * imgs0;
    if (levels > 1) {
        NSUInteger full = 1;
        NSUInteger m0 = w > h ? w : h;
        if (kind == RV_TEX_3D && dep > m0) m0 = dep;
        for (NSUInteger m = m0; m > 1; m >>= 1) ++full;
        if (levels > full) levels = full;
        if (levels > RV_MAX_LEVELS) levels = RV_MAX_LEVELS;
        tex->_rvLvlOff[0] = 0;
        tex->_rvLvlPitch[0] = pitch;
        for (NSUInteger l = 1; l < levels; ++l) {
            NSUInteger lw = w >> l ? w >> l : 1, lh = h >> l ? h >> l : 1;
            tex->_rvLvlOff[l] = total;
            tex->_rvLvlPitch[l] = pf == 260   ? mfrp_zs_pitch(lw, lh)
                                  : pf == 253 ? mfrp_s8_pitch(lw, lh)
                                              : ((pectin_blocks(lw, block.width) * bpp) + 63) & ~63UL;
            total += tex->_rvLvlPitch[l] * pectin_blocks(lh, block.height) * rv_tex_imgs(tex, l);
        }
    }
    tex->_rvLevels = levels > 1 ? levels : 1;
    tex->_allocationBytes = total;
    if (desc && pectin_decoded_format(pf)) {
        id plain = [desc copy];
        [plain setPixelFormat:pectin_decoded_format(pf)];
        id texels = [self newTextureWithDescriptor:plain];
        [plain release];
        if (!texels) { [tex release]; return nil; }
        tex->_rvDecoded = [rv_tex_root(texels) retain];
        [texels release];
    }
    bytes = total; /* _bytesLen describes a single level-zero image */
    /* MTLTextureUsageRenderTarget: GPU memory at any size, or every pass on it waits for the CPU */
    const BOOL target = (rv_msg_u(desc, @selector(usage), 0) & 4u) != 0;
    int wantHwBo = gDev.useHwBo || pectin_compressed(pf) || (imgs0 > 1 && bytes <= 64u * 1024u * 1024u) ||
        (gIsWindowServer &&
         (((levels > 1 || target) && bytes <= 40u * 1024u * 1024u) ||
          ((pf == 80u || pf == 81u || pf == 70u || pf == 71u || pf == 554u || pf == 555u || pf == 115u) &&
           w >= 64 && h >= 64 && bytes <= 40u * 1024u * 1024u) ||
          (pf == 63u /* RG16Uint render targets */ && w >= 8 && h >= 8 && bytes <= 16u * 1024u * 1024u) ||
          ((pf == 1u || pf == 10u || pf == 11u) && w >= 8 && h >= 8 && bytes <= 4u * 1024u * 1024u)));
    if (wantHwBo && gDev.conn) {
        if (heap) {
            tex->_rvHeap = [heap retain];
            const BOOL reused = rv_heap_reuse(heap, tex);
            if (PECTIN_GRAPHICS_DIAGNOSTICS)
                mf_perf_trace("H%lux%lu/f%lu/%c/k%u/m%lu", (unsigned long)w, (unsigned long)h, (unsigned long)pf,
                              reused ? 'r' : 'n', heap->_kept.count, (unsigned long)(heap->_size >> 20));
            if (reused) {
                texture_resource_id(tex);
                return rv_tex_swizzled(tex, desc);
            }
        }
        uint64_t in1 = heap ? rv_heap_alloc_bytes(bytes) : bytes, out3[3] = {0, 0, 0}; uint32_t oc = 3;
        if (IOConnectCallScalarMethod(gDev.conn, 2, &in1, 1, out3, &oc) == KERN_SUCCESS) {
            if (heap) {
                tex->_rvHeapBytes = in1;
                rv_heap_lock(&heap->_lock);
                rv_heap_cache_use(&heap->_kept, in1);
                tex->_rvHeapBefore = heap->_kept.last;
                heap->_kept.last = (uint32_t)out3[0];
                rv_heap_unlock(&heap->_lock);
            }
            tex->_boHandle = (uint32_t)out3[0]; tex->_gpuVa = (uint32_t)out3[1];
            mach_vm_address_t addr = 0; mach_vm_size_t sz = 0;
            if (IOConnectMapMemory64(gDev.conn, tex->_boHandle, mach_task_self(), &addr, &sz, kIOMapAnywhere | 0x300u) == KERN_SUCCESS && addr) {
                tex->_ownedBoMap = addr;
                tex->_contents = (void *)(uintptr_t)addr;
                texture_resource_id(tex);
                return rv_tex_swizzled(tex, desc);
            }
            uint64_t fh = tex->_boHandle; IOConnectCallScalarMethod(gDev.conn, 3, &fh, 1, NULL, NULL);
            tex->_boHandle = 0; tex->_gpuVa = 0;
        }
    }
    tex->_contents = calloc(1, bytes ? bytes : 4096);
    if (!tex->_contents) { [tex release]; return nil; }
    texture_resource_id(tex);
    return rv_tex_swizzled(tex, desc);
}
/* CVPixelBuffer x420 public plane views use R16Unorm and RG16Unorm.
 * AIR uses a 32-bit byte offset into the entire IOSurface BO, and fetches
 * aligned 32-bit words even for a single luma value. Check the full raster
 * including padding, independently of any smaller descriptor crop. */
static BOOL rv_x420_layout(uintptr_t root, uintptr_t base, size_t alloc, size_t w, size_t h,
                           size_t stride, size_t element, size_t bpp, size_t dw, size_t dh) {
    if (!root || base < root || !dw || !dh || dw > w || dh > h || element != bpp ||
        !stride || (stride & 3u) || w > stride / bpp || alloc > 0xffffffffu) return NO;
    const size_t off = base - root;
    return !(off & 3u) && off < alloc && h <= (alloc - off) / stride;
}
- (id)newTextureWithDescriptor:(id)desc iosurface:(void *)iosurface plane:(NSUInteger)plane {
    if (!iosurface) return nil;
    const int x420 = desc && [desc pixelFormat] == 505u && plane == 0 &&
                     IOSurfaceGetPixelFormat(iosurface) == 0x78343230u && IOSurfaceGetPlaneCount(iosurface) == 2;
    if (desc && !rv_tex_desc_ok(desc, YES, "IOSurface texture")) return nil;
    if (x420 && gIsWindowServer) {
        static int logged;
        if (!__atomic_exchange_n(&logged, 1, __ATOMIC_RELAXED))
            pectin_public_log("WindowServer x420 pf505 IOSurface received");
    }
    uint32_t sid = IOSurfaceGetID(iosurface);
    const NSUInteger pf = desc ? [desc pixelFormat] : 0;
    const BOOL raw420 = (pf == 20u || pf == 60u) && IOSurfaceGetPixelFormat(iosurface) == 0x78343230u;
    if (raw420 && (IOSurfaceGetPlaneCount(iosurface) != 2 || plane != (pf == 60u ? 1u : 0u) ||
                   rv_msg_u(desc, @selector(mipmapLevelCount), 1) != 1)) {
        rv_iosurface_refused(sid, "x420 needs R16Unorm luma or RG16Unorm chroma at level zero");
        return nil;
    }
    /* Direct zero-copy userspace IOSurface mapping (plus lazy V3D MMU import via Selector 8
     * in pectin_tex_ensure_gpu_va) so both CPU and VideoCore VII share physical RAM zero-copy! */
    CFRetain(iosurface);
    uint32_t lockOpts = 0u;
    kern_return_t lkr = IOSurfaceLock(iosurface, 0u, NULL);
    if (lkr != KERN_SUCCESS) {
        lockOpts = 1u; /* kIOSurfaceLockReadOnly */
        lkr = IOSurfaceLock(iosurface, lockOpts, NULL);
    }
    if (lkr != KERN_SUCCESS) {
        CFRelease(iosurface);
        rv_iosurface_refused(sid, "could not be locked");
        return nil;
    }
    size_t pCnt = IOSurfaceGetPlaneCount(iosurface);
    void *base = NULL;
    size_t sw = 0, sh = 0, sp = 0;
    size_t slen = IOSurfaceGetAllocSize(iosurface);
    if (pCnt > 0 && plane < pCnt) {
        base = IOSurfaceGetBaseAddressOfPlane(iosurface, plane);
        sw = IOSurfaceGetWidthOfPlane(iosurface, plane);
        sh = IOSurfaceGetHeightOfPlane(iosurface, plane);
        sp = IOSurfaceGetBytesPerRowOfPlane(iosurface, plane);
    } else {
        base = IOSurfaceGetBaseAddress(iosurface);
        sw = IOSurfaceGetWidth(iosurface);
        sh = IOSurfaceGetHeight(iosurface);
        sp = IOSurfaceGetBytesPerRow(iosurface);
    }
    if (raw420 && !rv_x420_layout((uintptr_t)IOSurfaceGetBaseAddress(iosurface), (uintptr_t)base,
                                  slen, sw, sh, sp, IOSurfaceGetBytesPerElementOfPlane(iosurface, plane),
                                  pectin_bpp(pf), [desc width], [desc height])) {
        IOSurfaceUnlock(iosurface, lockOpts, NULL);
        CFRelease(iosurface);
        rv_iosurface_refused(sid, "invalid x420 plane layout or extent");
        return nil;
    }
    if (!base || !sw || !sh) {
        IOSurfaceUnlock(iosurface, lockOpts, NULL);
        CFRelease(iosurface);
        rv_iosurface_refused(sid, "has no memory for that plane");
        return nil;
    }
    PectinV3DTexture *tex = [[PectinV3DTexture alloc] init];
    tex->_device = self; tex->_conn = gDev.conn;
    tex->_iosurface = iosurface;
    tex->_ioPlane = plane < pCnt ? plane : 0;
    tex->_ioLockOpts = lockOpts;
    tex->_contents = base;
    tex->_cpuDirty = 1;
    tex->_lastIosurfSeed = IOSurfaceGetSeed(iosurface);
    tex->_contentGen = ++gPectinTexGen;
    tex->_srcKind |= 16;
    tex->_pixelFormat = desc ? [desc pixelFormat] : 80;
    NSUInteger bpp = pectin_bpp(tex->_pixelFormat);
    rv_ycc_describe(tex);
    if (gIsWindowServer) tex->_rvFilm = rv_film(iosurface);
    tex->_width = sw; tex->_height = sh; tex->_pitch = sp ? sp : sw * bpp;
    tex->_bytesLen = (pCnt > 1) ? (tex->_pitch * sh) : (slen ? slen : tex->_pitch * sh);
    {
        /* A Metal texture over an IOSurface has the descriptor's size, which may be smaller
         * than the surface: CoreImage and WebKit render into pooled IOSurfaces and rely on
         * normalized UVs and clamp-to-edge matching the descriptor's dimensions while keeping
         * the backing IOSurface row stride (_pitch). */
        NSUInteger dw = desc ? [desc width] : 0, dh = desc ? [desc height] : 0;
        if (dw && dh && dw <= sw && dh <= sh && (dw != sw || dh != sh)) {
            tex->_width = dw; tex->_height = dh;
        }
    }
    /* 2-plane Y'CbCr (pf 500/502/503, '420v'/'420f'/'422v'/'444v'): the Cb Cr plane, 2 bytes per
     * sample (read by mfws fetch_ycc2p only). A texture smaller than the surface covers the same
     * share of the chroma plane. */
    if (pCnt >= 2 && plane == 0 && tex->_rvYccOrder == 3) {
        void *cBase = IOSurfaceGetBaseAddressOfPlane(iosurface, 1);
        size_t cW = IOSurfaceGetWidthOfPlane(iosurface, 1);
        size_t cH = IOSurfaceGetHeightOfPlane(iosurface, 1);
        size_t cP = IOSurfaceGetBytesPerRowOfPlane(iosurface, 1);
        if (cBase && cW && cH && cW <= sw && cH <= sh && cP >= cW * (tex->_pixelFormat == 505u || tex->_pixelFormat == 543u ? 4u : 2u)) {
            tex->_alphaContents = cBase;
            tex->_alphaPitch = cP;
            tex->_alphaLen = cP * cH;
            tex->_rvCw = (tex->_width * cW + sw - 1u) / sw;
            tex->_rvCh = (tex->_height * cH + sh - 1u) / sh;
        }
    }
    /* Map real Plane-1 8-bit alpha channel for 2-plane RGB10A8_2P_XR10 (pf=550/551) IOSurfaces */
    if (pCnt >= 2 && plane == 0 && (tex->_pixelFormat == 550u || tex->_pixelFormat == 551u)) {
        void *aBase = IOSurfaceGetBaseAddressOfPlane(iosurface, 1);
        size_t aW = IOSurfaceGetWidthOfPlane(iosurface, 1);
        size_t aH = IOSurfaceGetHeightOfPlane(iosurface, 1);
        size_t aP = IOSurfaceGetBytesPerRowOfPlane(iosurface, 1);
        if (aBase && aW == sw && aH == sh && aP >= sw) {
            tex->_alphaContents = aBase;
            tex->_alphaPitch = aP;
            tex->_alphaLen = aP * aH;
        }
    }
    texture_resource_id(tex);
    if (gIsWindowServer && compositor_log.remaining) {
        PECTIN_TRACE("newTexIO sid=%u %lux%lu pf=%lu p=%lu ro=%u",
                    sid, (unsigned long)sw, (unsigned long)sh, (unsigned long)tex->_pixelFormat,
                    (unsigned long)tex->_pitch, lockOpts);
    }
    return rv_tex_swizzled(tex, desc);
}
- (id)newTextureWithDescriptor:(id)desc iosurface:(void *)iosurface plane:(NSUInteger)plane slice:(NSUInteger)slice {
    if (slice != 0) { rv_iosurface_refused(iosurface ? IOSurfaceGetID(iosurface) : 0, "slice > 0 (only slice 0)"); return nil; }
    (void)slice;
    return [self newTextureWithDescriptor:desc iosurface:iosurface plane:plane];
}
- (id)newSharedTextureWithDescriptor:(id)desc { return [self newTextureWithDescriptor:desc]; }
/* Sharing a texture by handle requires cross-process import support. */
- (id)newSharedTextureWithHandle:(id)h {
    (void)h;
    return nil;
}
/* Applications (not WindowServer): libraries come from Apple's Metal front end in the base
 * class (_MTLDevice) - real MTLLibrary / MTLFunction objects for metallibs, stitched
 * libraries and source, with each function's AIR - and compute pipelines are built from that
 * AIR by mfcs (air2nir + the V3D compiler). WindowServer keeps the built-in library below,
 * whose functions carry only names for its exact compositor. */
static void *rv_base_imp(SEL sel) {
    static id base = nil;
    if (!base) base = objc_getClass("_MTLDevice");
    void *m = base ? class_getInstanceMethod(base, sel) : NULL;
    return m ? method_getImplementation(m) : NULL;
}
#define RV_APP_LIBS (!gDev.isWindowServer)
static NSError *rv_make_error(NSInteger code, const char *msg) {
    id strCls = objc_getClass("NSString"), dictCls = objc_getClass("NSDictionary"), errCls = objc_getClass("NSError");
    if (!strCls || !dictCls || !errCls) return nil;
    id dict = [dictCls dictionaryWithObject:[strCls stringWithUTF8String:msg ? msg : "error"]
                                     forKey:[strCls stringWithUTF8String:"NSLocalizedDescription"]];
    return [errCls errorWithDomain:[strCls stringWithUTF8String:"MTLLibraryErrorDomain"] code:code userInfo:dict];
}
/* MTLPipelineOptionFailOnBinaryArchiveMiss: a descriptor that brings archives gets its pipeline only from them,
 * without archives the option does nothing. RenderBox asks for its general shaders this way and builds small ones
 * on nil. Apple's archives have no V3D code, so only one the client added functions to can hold the pipeline.
 * Unlike Apple: such an archive counts as holding every pipeline, because it does not keep what was added.
 * Unlike Apple: WindowServer always gets the pipeline. On nil QuartzCore builds it on another thread and draws
 * with a general shader until then. */
static BOOL rv_archive_miss(id desc, NSUInteger opts, NSError **err) {
    enum { FAIL_ON_MISS = 1 << 2 };
    if (!(opts & FAIL_ON_MISS) || gDev.isWindowServer) return NO;
    NSArray *archives = rv_msg_o(desc, @selector(binaryArchives));
    const NSUInteger n = [archives count];
    if (!n) return NO;
    for (NSUInteger i = 0; i < n; ++i) {
        id a = [archives objectAtIndexedSubscript:i];
        if (pectin_is_cls(a, "PectinV3DBinaryArchive") && ((PectinV3DBinaryArchive *)a)->_filled) return NO;
    }
    if (err) *err = rv_make_error(3, "Unable to find the pipeline's functions in binary archives.");
    return YES;
}
/* Descriptor state of a render pipeline (everything but the functions) for mfrp. */
static void rv_rp_desc_state(struct mfrp_pipeline_desc *d, id desc) {
    d->rasterization_enabled = [desc respondsToSelector:@selector(isRasterizationEnabled)]
                                  ? (rv_msg_u(desc, @selector(isRasterizationEnabled), 1) ? 1 : 0) : 1;
    d->sample_count = (uint32_t)rv_msg_u(desc, @selector(rasterSampleCount), 1);
    d->alpha_to_coverage = rv_msg_u(desc, @selector(isAlphaToCoverageEnabled), 0) ? 1 : 0;
    d->alpha_to_one = rv_msg_u(desc, @selector(isAlphaToOneEnabled), 0) ? 1 : 0;
    if (rv_msg_u(desc, @selector(openGLModeEnabled), 0)) {
        d->opengl = 1;
        if (rv_msg_u(desc, @selector(isLogicOperationEnabled), 0))
            d->logic_op = (uint8_t)(1 + (rv_msg_u(desc, @selector(logicOperation), 2) & 15));
        d->has_sample_mask = 1;
        d->sample_mask = (uint8_t)(rv_msg_u(desc, @selector(sampleMask), 15) & 15);
        d->sample_coverage = [desc sampleCoverage];
        if (rv_msg_u(desc, @selector(sampleCoverageInvert), 0)) d->sample_coverage = 1.0f - d->sample_coverage;
    }
    d->depth_format = (uint32_t)rv_msg_u(desc, @selector(depthAttachmentPixelFormat), 0);
    d->stencil_format = (uint32_t)rv_msg_u(desc, @selector(stencilAttachmentPixelFormat), 0);
    d->topology_class = (uint8_t)rv_msg_u(desc, @selector(inputPrimitiveTopology), 0);
    id atts = rv_msg_o(desc, @selector(colorAttachments));
    for (unsigned i = 0; i < MFRP_MAX_RTS && atts; ++i) {
        id a = [atts objectAtIndexedSubscript:i];
        if (!a) continue;
        struct mfrp_color_desc *c = &d->color[i];
        c->pixel_format = (uint32_t)rv_msg_u(a, @selector(pixelFormat), 0);
        c->blend = rv_msg_u(a, @selector(isBlendingEnabled), 0) ? 1 : 0;
        c->src_rgb = (uint8_t)rv_msg_u(a, @selector(sourceRGBBlendFactor), 1);
        c->dst_rgb = (uint8_t)rv_msg_u(a, @selector(destinationRGBBlendFactor), 0);
        c->op_rgb = (uint8_t)rv_msg_u(a, @selector(rgbBlendOperation), 0);
        c->src_a = (uint8_t)rv_msg_u(a, @selector(sourceAlphaBlendFactor), 1);
        c->dst_a = (uint8_t)rv_msg_u(a, @selector(destinationAlphaBlendFactor), 0);
        c->op_a = (uint8_t)rv_msg_u(a, @selector(alphaBlendOperation), 0);
        c->write_mask = (uint8_t)(rv_msg_u(a, @selector(writeMask), 15) & 15u);
    }
    id vd = rv_msg_o(desc, @selector(vertexDescriptor));
    if (vd) {
        id attrs = rv_msg_o(vd, @selector(attributes)), lays = rv_msg_o(vd, @selector(layouts));
        for (unsigned i = 0; i < MFRP_MAX_ATTRS && attrs; ++i) {
            id a = [attrs objectAtIndexedSubscript:i];
            NSUInteger f = a ? rv_msg_u(a, @selector(format), 0) : 0;
            if (!f) continue;
            d->attr[i].format = (uint8_t)(f < 256 ? f : 255);
            d->attr[i].buffer = (uint8_t)rv_msg_u(a, @selector(bufferIndex), 0);
            d->attr[i].offset = (uint32_t)rv_msg_u(a, @selector(offset), 0);
            d->has_vertex_desc = 1;
        }
        for (unsigned i = 0; i < MFCS_MAX_BUFFERS && lays && d->has_vertex_desc; ++i) {
            id l = [lays objectAtIndexedSubscript:i];
            if (!l) continue;
            const NSUInteger lst = rv_msg_u(l, @selector(stride), 0);
            if (lst == RV_NSU_MAX) d->layout[i].stride = MFRP_STRIDE_DYNAMIC;  /* MTLBufferLayoutStrideDynamic */
            else d->layout[i].stride = lst > 0xfffffffeu ? 0xfffffffeu : (uint32_t)lst;
            d->layout[i].step_function = (uint8_t)rv_msg_u(l, @selector(stepFunction), 1);
            d->layout[i].step_rate = (uint32_t)rv_msg_u(l, @selector(stepRate), 1);
        }
    }
}

/* An application render pipeline: vertex + fragment AIR (specialised by Apple's front end) and
 * the descriptor state, translated by mfrp (air2nir + the V3D compiler). Anything the back end
 * cannot do yet is refused with an error naming it. */
/* The visible functions a render pipeline links statically for one stage
 * (MTLRenderPipelineDescriptor vertex/fragmentLinkedFunctions): .functions and
 * .privateFunctions, with their AIR. RenderBox builds its custom-effect
 * pipelines this way when the device has no function pointers: the effect is a
 * specialised visible function ("custom_fn" / "custom_blend") the fragment
 * function calls; air2nir links and inlines it. Binary functions (compiled for
 * another GPU, called through function pointers) cannot run on the V3D: those
 * pipelines are refused with the reason. Groups only describe which functions
 * an indirect call site may reach; indirect calls are refused by the
 * translator. Returns 0 with 'why' set when the stage cannot be linked. */
#define RV_MAX_LINKED 16
static const char *rv_desc_dylibs(id desc, SEL which, const char *what, char *why, size_t whyLen);
static int rv_rp_linked(id desc, SEL which, const char *stage, struct mfrp_linked_function *out,
                        unsigned *count, char *why, size_t why_size) {
    *count = 0;
    if (![desc respondsToSelector:which]) return 1;
    id lf = rv_msg_o(desc, which);
    if (!lf) return 1;
    NSArray *bin = [lf respondsToSelector:@selector(binaryFunctions)] ? rv_msg_o(lf, @selector(binaryFunctions)) : nil;
    if ([bin count]) {
        snprintf(why, why_size, "%s stage links %lu binary function(s) (function pointers), which the V3D cannot call",
                 stage, (unsigned long)[bin count]);
        return 0;
    }
    const SEL kinds[2] = { @selector(functions), @selector(privateFunctions) };
    for (int k = 0; k < 2; k++) {
        NSArray *fns = [lf respondsToSelector:kinds[k]] ? rv_msg_o(lf, kinds[k]) : nil;
        const NSUInteger nf = [fns count];
        for (NSUInteger i = 0; i < nf; i++) {
            id f = [fns objectAtIndex:i];
            NSString *nm = rv_msg_o(f, @selector(name));
            id bc = [f respondsToSelector:@selector(bitcodeData)] ? rv_msg_o(f, @selector(bitcodeData)) : nil;
            if (!nm || ![bc length]) {
                snprintf(why, why_size, "%s linked function %s has no AIR bitcode", stage, nm ? [nm UTF8String] : "-");
                return 0;
            }
            if (*count >= RV_MAX_LINKED) {
                snprintf(why, why_size, "%s stage links more than %d functions", stage, RV_MAX_LINKED);
                return 0;
            }
            out[*count].name = [nm UTF8String];
            out[*count].bitcode = [bc bytes];
            out[*count].size = [bc length];
            (*count)++;
        }
    }
    return 1;
}

static id rv_new_air_render_pipeline(PectinV3DDevice *dev, id desc, NSError **err) {
    char msg[480];
    msg[0] = 0;
    struct mfrp_pipeline_desc d;
    memset(&d, 0, sizeof(d));
    struct mfrp_linked_function vs_linked[RV_MAX_LINKED], fs_linked[RV_MAX_LINKED];
    char why[200];
    why[0] = 0;
    id vf = rv_msg_o(desc, @selector(vertexFunction));
    id ff = rv_msg_o(desc, @selector(fragmentFunction));
    NSString *vn = vf ? rv_msg_o(vf, @selector(name)) : nil, *fn = ff ? rv_msg_o(ff, @selector(name)) : nil;
    d.vs_name = vn ? [vn UTF8String] : "-";
    d.fs_name = fn ? [fn UTF8String] : "-";
    id vbc = vf ? rv_function_air(vf) : nil;
    id fbc = ff ? rv_function_air(ff) : nil;
    d.vs_bitcode = vbc ? [vbc bytes] : NULL;
    d.vs_size = vbc ? [vbc length] : 0;
    d.fs_bitcode = fbc ? [fbc bytes] : NULL;
    d.fs_size = fbc ? [fbc length] : 0;
    rv_rp_desc_state(&d, desc);
    /* Core Animation in an application draws with the same generic shader as WindowServer. Compiled as a whole it takes
     * longer than Safari waits for its GPU process. */
    int texture, blend;
    d.fs_config = pectin_has_prefix(d.vs_name, "Vfx") && rv_qc_frag_grammar(d.fs_name, &texture, &blend) == 2;
    const int linked_ok =
        rv_rp_linked(desc, @selector(vertexLinkedFunctions), "vertex", vs_linked, &d.vs_linked_count, why, sizeof(why)) &&
        rv_rp_linked(desc, @selector(fragmentLinkedFunctions), "fragment", fs_linked, &d.fs_linked_count, why, sizeof(why));
    d.vs_linked = vs_linked;
    d.fs_linked = fs_linked;
    /* what the descriptor asks for that V3D cannot do, before anything is translated - a
     * post-tessellation vertex function ([[patch]]: Apple reports its patchType, 1 triangle /
     * 2 quad), vertex amplification (no multiview), dynamic libraries */
    const NSUInteger patch = vf ? rv_msg_u(vf, @selector(patchType), 0) : 0;
    const NSUInteger ampl = rv_msg_u(desc, @selector(maxVertexAmplificationCount), 1);
    char dwhy[160];
    const char *dyl = rv_desc_dylibs(desc, @selector(vertexPreloadedLibraries), "vertexPreloadedLibraries", dwhy, sizeof(dwhy));
    if (!dyl) dyl = rv_desc_dylibs(desc, @selector(fragmentPreloadedLibraries), "fragmentPreloadedLibraries", dwhy, sizeof(dwhy));
    if (!vf || !d.vs_bitcode || !d.vs_size || (ff && (!d.fs_bitcode || !d.fs_size))) {
        snprintf(msg, sizeof(msg), "render pipeline (%s, %s): function without AIR bitcode", d.vs_name, d.fs_name);
    } else if (patch) {
        snprintf(msg, sizeof(msg), "render pipeline (%s, %s): a post-tessellation vertex function (%s patches): "
                 "tessellation is not supported on V3D", d.vs_name, d.fs_name, patch == 1 ? "triangle" : patch == 2 ? "quad" : "other");
    } else if (ampl > 1) {
        snprintf(msg, sizeof(msg), "render pipeline (%s, %s): maxVertexAmplificationCount %lu: vertex amplification is "
                 "not supported on V3D", d.vs_name, d.fs_name, (unsigned long)ampl);
    } else if (dyl) {
        snprintf(msg, sizeof(msg), "render pipeline (%s, %s): %s", d.vs_name, d.fs_name, dyl);
    } else if (!linked_ok) {
        snprintf(msg, sizeof(msg), "render pipeline (%s, %s): %s", d.vs_name, d.fs_name, why);
    } else if (!mfcs_init(gDev.conn)) {
        snprintf(msg, sizeof(msg), "render pipeline (%s, %s): V3D back end unavailable", d.vs_name, d.fs_name);
    } else {
        char emsg[360];
        struct mfrp_pipeline *mp = mfrp_pipeline_create(&d, emsg, sizeof(emsg));
        if (mp) {
            PectinV3DRenderPipelineState *pso = [[PectinV3DRenderPipelineState alloc] init];
            pso->_device = dev;
            pso->_mfrp = mp;
            pso->_fragmentConfig = d.fs_config != 0;
            if (vn) pso->_vertName = [vn retain];
            if (fn) pso->_fragName = [fn retain];
            NSString *lbl = rv_msg_o(desc, @selector(label));
            if (lbl) pso->_label = [lbl retain];
            return pso;
        }
        snprintf(msg, sizeof(msg), "render pipeline (%s, %s): %s", d.vs_name, d.fs_name, emsg);
    }
    static int sLogs = 0;
    if (sLogs < 40) { ++sLogs; pectin_public_log(msg); }
    if (err) *err = rv_make_error(2 /* MTLLibraryErrorCompileFailure */, msg);
    return nil;
}

/* ------------------------------------------------------------------------------------------
 * WindowServer: QuartzCore's own Liquid Glass passes on the V3D.
 *
 * The WindowServer library carries only function names; QuartzCore's real functions live in
 * its default.metallib (a fat file whose generic slice is an MTLB archive of AIR bitcode).
 * glass_background_*, glass_foreground*, displacement_map, chromatic_aberration, simple_rim and
 * rim_outline (and their vertex functions sdf_filter_vert / variable_blur_vert) declare no
 * function constants, so their AIR goes through mfrp (air2nir + the V3D compiler) as is, with
 * the pipeline's descriptor state, and each draw runs as one V3D render job with WindowServer's
 * own bindings: Apple's shader, not an approximation. Draws that cannot be bound (a format mfrp
 * does not handle, a translation failure) fall back to the earlier hand paths and are logged as
 * declined in /private/tmp/mfws.log. PECTIN_WS_AIR=0 turns the AIR path off.
 * ------------------------------------------------------------------------------------------ */
extern void *mmap(void *addr, size_t len, int prot, int flags, int fd, long long off);
#define RV_QC_METALLIB "/System/Library/Frameworks/QuartzCore.framework/Versions/A/Resources/default.metallib"
#define RV_SL_METALLIB "/System/Library/PrivateFrameworks/SkyLight.framework/Versions/A/Resources/SkyLightShaders.air64.metallib"
#define RV_LIB_QUARTZCORE 1   /* PectinV3DLibrary / PectinV3DFunction _rvSrc */
#define RV_LIB_SKYLIGHT 2
static const uint8_t *gQcMtlb, *gSlMtlb;
static size_t gQcMtlbLen, gSlMtlbLen;
static int gQcMtlbTried, gSlMtlbTried;
static uint32_t rv_be32(const uint8_t *p) { return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3]; }
static uint64_t rv_le64(const uint8_t *p) { uint64_t v; memcpy(&v, p, 8); return v; }
/* WindowServer AIR modes: 0 disables AIR, 1 enables compute, glass and passes without a
 * built-in renderer, and 2 enables every render pipeline. Select mode 2 with PECTIN_WS_AIR=2m
 * or, in diagnostic builds, the word "2m" in RV_WS_AIR_OPTIN.
 * The wsair and wsairall switches cap the mode at 0 and 1.
 * Lowering the mode cancels queued background work. */
#define RV_WS_AIR_OPTIN "/Users/Shared/Pectin/ws_air"
static int rv_ws_air_mode(void) {
    static int sEnv = -1, sOpt = 0, sLast = -1;
    static uint64_t sNext = 0;
    if (sEnv < 0) {
        const char *e = getenv("PECTIN_WS_AIR");
        sEnv = !e ? 1 : e[0] == '0' ? 0 : rv_contains(e, "2m") ? 2 : 1;
    }
    const uint64_t now = rv_uptime_ns();
    if (PECTIN_GRAPHICS_DIAGNOSTICS && now >= sNext) {
        sNext = now + 500000000ull;
        char b[128];
        b[0] = 0;
        int fd = open(RV_WS_AIR_OPTIN, 0);
        if (fd >= 0) { long n = read(fd, b, sizeof(b) - 1); b[n > 0 ? n : 0] = 0; close(fd); }
        sOpt = rv_contains(b, "2m");
    }
    int m = sEnv;
    if (m == 1 && sOpt) m = 2;
    if (m > 1 && rv_off_word("wsairall")) m = 1;
    if (rv_off_word("wsair")) m = 0;
    if (m != sLast) {
        if (sLast >= 0) {
            unsigned dropped = 0;
            if (m < sLast) dropped = mfrp_cancel_background();
            char c[64];
            c[0] = 0;
            if (m < sLast) snprintf(c, sizeof(c), "; %u queued translations / compiles cancelled", dropped);
            rv_ws_air_log("AIR level %d -> %d (%s)%s", sLast, m,
                          m == 2 ? "2m: every render pipeline" : m == 1 ? "compute kernels and Liquid Glass passes"
                                                                       : "hand paths only", c);
        } else {
            rv_ws_air_log("AIR level %d (%s; opt in to 2m with \"2m\" in " RV_WS_AIR_OPTIN ")", m,
                          m == 2 ? "2m: every render pipeline" : m == 1 ? "compute kernels and Liquid Glass passes"
                                                                       : "hand paths only");
        }
        sLast = m;
    }
    return m;
}
static int rv_ws_air_on(void) { return rv_ws_air_mode() > 0; }
/* The MTLB archive of the metallib at 'path' (mapped read-only), or nothing. */
static void rv_mtlb_open(const char *path, const uint8_t **mtlb, size_t *mtlbLen) {
    {
        int fd = open(path, 0 /* O_RDONLY */);
        if (fd >= 0) {
            long long n = lseek(fd, 0, 2 /* SEEK_END */);
            void *m = n > 0x58 ? mmap(NULL, (size_t)n, 1 /* PROT_READ */, 2 /* MAP_PRIVATE */, fd, 0) : (void *)-1;
            close(fd);
            if (m != (void *)-1) {
                const uint8_t *b = (const uint8_t *)m;
                if (!memcmp(b, "MTLB", 4)) { *mtlb = b; *mtlbLen = (size_t)n; }
                else if (rv_be32(b) == 0xcafebabeu) {
                    /* fat file: the AIR archive is the slice that starts with 'MTLB' */
                    uint32_t nf = rv_be32(b + 4);
                    for (uint32_t i = 0; i < nf && 8 + 20 * (i + 1) <= (uint64_t)n; ++i) {
                        uint64_t off = rv_be32(b + 8 + 20 * i + 8), sz = rv_be32(b + 8 + 20 * i + 12);
                        if (off + sz <= (uint64_t)n && sz > 0x58 && !memcmp(b + off, "MTLB", 4)) {
                            *mtlb = b + off; *mtlbLen = (size_t)sz; break;
                        }
                    }
                }
            }
        }
    }
}
/* QuartzCore's and SkyLight's MTLB archives (each mapped once), or NULL */
static const uint8_t *rv_qc_mtlb(size_t *len) {
    if (!gQcMtlbTried) { gQcMtlbTried = 1; rv_mtlb_open(RV_QC_METALLIB, &gQcMtlb, &gQcMtlbLen); }
    if (len) *len = gQcMtlbLen;
    return gQcMtlb;
}
static const uint8_t *rv_sl_mtlb(size_t *len) {
    if (!gSlMtlbTried) { gSlMtlbTried = 1; rv_mtlb_open(RV_SL_METALLIB, &gSlMtlb, &gSlMtlbLen); }
    if (len) *len = gSlMtlbLen;
    return gSlMtlb;
}
/* AIR bitcode of function 'name' in an MTLB archive (function list: tagged entries NAME,
 * MDSZ = bitcode size, OFFT = public / private metadata / bitcode offsets). */
static const void *rv_mtlb_air(const uint8_t *b, size_t n, const char *name, size_t *size) {
    *size = 0;
    if (!b || !name) return NULL;
    const uint64_t flOff = rv_le64(b + 0x18), bcOff = rv_le64(b + 0x48), bcSize = rv_le64(b + 0x50);
    if (flOff + 4 > n || bcOff + bcSize > n) return NULL;
    uint32_t count; memcpy(&count, b + flOff, 4);
    uint64_t pos = flOff + 4;
    for (uint32_t f = 0; f < count && pos + 4 <= n; ++f) {
        uint32_t esz; memcpy(&esz, b + pos, 4);
        const uint64_t end = pos + esz;
        if (esz < 4 || end > n) return NULL;
        uint64_t p = pos + 4, mdsz = 0, bco = ~0ull;
        int match = 0;
        while (p + 6 <= end && memcmp(b + p, "ENDT", 4)) {
            uint16_t ln; memcpy(&ln, b + p + 4, 2);
            const uint8_t *pl = b + p + 6;
            if (p + 6 + ln > end) break;
            if (!memcmp(b + p, "NAME", 4)) {
                const size_t nl = strlen(name);
                match = ln > nl && !memcmp(pl, name, nl) && pl[nl] == 0;
            }
            else if (!memcmp(b + p, "MDSZ", 4) && ln >= 8) mdsz = rv_le64(pl);
            else if (!memcmp(b + p, "OFFT", 4) && ln >= 24) bco = rv_le64(pl + 16);
            p += 6 + (uint64_t)ln;
        }
        if (match) {
            if (bco == ~0ull || !mdsz || bco + mdsz > bcSize) return NULL;
            *size = (size_t)mdsz;
            return b + bcOff + bco;
        }
        pos = end;
    }
    return NULL;
}
static const void *rv_qc_air(const char *name, size_t *size) {
    size_t n = 0;
    const uint8_t *b = rv_qc_mtlb(&n);
    return rv_mtlb_air(b, n, name, size);
}
static const void *rv_sl_air(const char *name, size_t *size) {
    size_t n = 0;
    const uint8_t *b = rv_sl_mtlb(&n);
    return rv_mtlb_air(b, n, name, size);
}
/* The AIR of WindowServer function 'f' (library function 'name'): from the library its library
 * was loaded from. 'from' names it; for a library whose origin was not seen (made another way
 * than from QuartzCore's bundle or a QuartzCore / SkyLight path) the function is looked up by
 * name in QuartzCore's, then SkyLight's metallib, and 'from' says so. */
static const void *rv_ws_fn_air(id f, const char *name, size_t *size, const char **from) {
    const int src = f && pectin_is_cls(f, "PectinV3DFunction") ? ((PectinV3DFunction *)f)->_rvSrc : 0;
    *size = 0;
    if (src == RV_LIB_QUARTZCORE) { *from = "QuartzCore"; return rv_qc_air(name, size); }
    if (src == RV_LIB_SKYLIGHT) { *from = "SkyLight"; return rv_sl_air(name, size); }
    const void *b = rv_qc_air(name, size);
    if (b) { *from = "QuartzCore (by name: library origin not seen)"; return b; }
    b = rv_sl_air(name, size);
    *from = b ? "SkyLight (by name: library origin not seen)" : "QuartzCore or SkyLight";
    return b;
}
/* ws-air log: /private/tmp/pectin_ws_air.log (appended; mfws.log only exists once mfws has drawn) */
extern int vsnprintf(char *str, size_t size, const char *fmt, __builtin_va_list ap);
static void rv_ws_air_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void rv_ws_air_log(const char *fmt, ...) {
    static int fd = -2;
    if (fd == -2) fd = open("/private/tmp/pectin_ws_air.log", 0x0209 /* O_WRONLY | O_CREAT | O_APPEND */, 0644);
    if (fd < 0) return;
    char b[512];
    int n = snprintf(b, sizeof(b), "[%d] ", getpid());
    __builtin_va_list ap;
    __builtin_va_start(ap, fmt);
    int m = vsnprintf(b + n, sizeof(b) - (size_t)n - 1, fmt, ap);
    __builtin_va_end(ap);
    if (m < 0) return;
    n += m < (int)(sizeof(b) - (size_t)n - 1) ? m : (int)(sizeof(b) - (size_t)n - 2);
    b[n++] = '\n';
    (void)write(fd, b, (size_t)n);
}
typedef struct {
    struct mfrp_pipeline_desc d;
    char vn[96], fn[96];
    char from[120];           /* the metallib(s) the AIR came from */
    char why[200];            /* why the pipeline could not be made (state -1) */
    uint8_t loggedCompiling;  /* "compiling" logged */
    bool glass;
    bool needsShader;         /* no compositor implementation of this draw */
    char spec[96];            /* the fragment function's specialised name (QuartzCore's variant) */
    struct mfcs_constants vc, fc;   /* the vertex / fragment function's constants (d.vs_/fs_constants) */
} RvWsAir;
static int rv_ws_air_fs(const char *fn) {
    static const char *const k[] = { "glass_background_", "glass_foreground_", "displacement_map_l",
                                     "chromatic_aberration_l", "chromatic_aberration_map_l", "simple_rim_l",
                                     "rim_outline_l", "variable_blur_frag_l" };
    for (size_t i = 0; i < sizeof(k) / sizeof(k[0]); ++i) if (pectin_has_prefix(fn, k[i])) return 1;
    return 0;
}
/* QuartzCore compute kernels executed natively on V3D 7.1 CSD from their AIR bitcode
 * (variable-blur mip pyramid, explicit imageblock blurs/downsamples, backdrop capture, APL). */
static int rv_ws_air_cs(const char *fn) {
    if (!fn) return 0;
    static const char *const k[] = {
        "variable_blur_copy_base_mip_compute",
        "variable_blur_downsample_compute",
        "blur_copy_compute",
        "compute_clear",
        "compute_apl_fast",
        "narrow_blur_",
        "downsample_",
        "backdrop_capture_compute_tile_",
    };
    for (size_t i = 0; i < sizeof(k) / sizeof(k[0]); ++i) {
        if (pectin_has_prefix(fn, k[i])) {
            /* Exclude fragment/vertex shaders that share narrow_blur_/downsample_ prefix */
            if (rv_contains(fn, "_frag") || rv_contains(fn, "_vert")) return 0;
            return 1;
        }
    }
    return 0;
}
/* The self-test kernels WindowServer runs through a hand path by name: not from AIR. */
static int rv_ws_cs_hand(const char *fn) { return rv_cs_selftest(fn); }
/* The function constants of 'fn' as mfcs takes them: every value it was given, resolved against
 * the function's AIR declarations by mf_air_resolve_constants (as Metal specialises: by the
 * declared name or index; values for constants the function does not declare are ignored; a
 * value of another type, or a required constant without one, is an error). 0 with the reason
 * in 'why' on error. */
static int rv_ws_air_fc(PectinV3DFunction *fn, const void *bc, size_t bcSize, uint64_t set[2], uint8_t (*bytes)[16],
                        char *why, size_t whyLen) {
    set[0] = set[1] = 0;
    if (!fn->_fcValCount) return 1;   /* not specialised: as before */
    struct mf_air_fc_value *v = (struct mf_air_fc_value *)malloc(sizeof(*v) * (size_t)fn->_fcValCount);
    if (!v) { snprintf(why, whyLen, "out of memory"); return 0; }
    for (int i = 0; i < fn->_fcValCount; ++i) {
        const struct RvFcVal *f = &fn->_fcVals[i];
        v[i] = (struct mf_air_fc_value){ f->name[0] ? f->name : NULL, f->index, f->dt, f->size, f->bytes };
    }
    const int rc = mf_air_resolve_constants(bc, bcSize, v, fn->_fcValCount, set, bytes, why, whyLen);
    free(v);
    return rc == 0;
}
static id rv_ws_air_cs_make(PectinV3DDevice *dev, PectinV3DFunction *fn) {
    if (!rv_ws_air_on() || !fn || !fn->_name) return nil;
    /* the library function's AIR (a specialised function: the one it was made from) */
    const char *name = [(fn->_airName ? fn->_airName : fn->_name) UTF8String];
    if (!name) return nil;
    /* A5/A4: the kernels on the list above were verified live; every other QuartzCore kernel
     * without a hand path is run from its AIR as well (it used to get the placeholder pipeline,
     * whose dispatch only marks the outputs unusable, so draws that sample them were skipped).
     * A kernel QuartzCore renames or adds in an update is then translated, not silently lost. */
    const int listed = rv_ws_air_cs(name);
    if (!listed && rv_ws_cs_hand(name)) return nil;
    size_t bcSize = 0;
    const void *bc = rv_qc_air(name, &bcSize);
    if (!bc || !bcSize) {
        /* not a QuartzCore kernel (e.g. one Core Animation generates at run time): the
         * built-in library's emulation by name, as before */
        if (listed) rv_ws_air_log("compute declined %s: no AIR in " RV_QC_METALLIB, name);
        return nil;
    }
    if (!mfcs_init(gDev.conn)) {
        rv_ws_air_log("compute declined %s: V3D compute back end unavailable", name);
        return nil;
    }
    char emsg[320];
    uint64_t fcSet[2];
    uint8_t fcBytes[128][16];
    struct mfcs_pipeline *mp = NULL;
    if (rv_ws_air_fc(fn, bc, bcSize, fcSet, fcBytes, emsg, sizeof(emsg)))
        mp = mfcs_pipeline_create_raw(bc, bcSize, name, fcSet, (const uint8_t (*)[16])fcBytes, emsg, sizeof(emsg));
    if (!mp) {
        rv_ws_air_log("compute declined %s: %s", name, emsg);
        if (!listed) {
            char m[400];
            snprintf(m, sizeof(m), "WindowServer kernel %s cannot be translated (%s): its outputs are marked unusable", name, emsg);
            pectin_public_log(m);
        }
        return nil;
    }
    if (mfcs_pipeline_tile_rt_mask(mp)) {
        /* as on Apple's GPUs: a tile function runs in a tile render pipeline only */
        mfcs_pipeline_destroy(mp);
        rv_ws_air_log("compute pipeline from tile function %s refused: it runs in a tile render pipeline", name);
        return nil;
    }
    PectinV3DComputePipelineState *pso = [[PectinV3DComputePipelineState alloc] init];
    pso->_device = dev;
    pso->_fnName = [fn->_name retain];
    pso->_mfcs = mp;
    rv_ws_air_log("compute %s%s%s%s from QuartzCore AIR (max_t=%u ib_pb=%u sh=%u)", [fn->_name UTF8String],
                  fn->_airName ? " = " : "", fn->_airName ? name : "", listed ? "" : " (unlisted)",
                  mfcs_pipeline_max_threads(mp), mfcs_pipeline_imageblock_pixel_bytes(mp),
                  mfcs_pipeline_static_shared(mp));
    return pso;
}
static void rv_ws_air_decline(PectinV3DRenderPipelineState *pso, const char *why);
/* The mfrp pipeline of a prepared pass (state 1 -> 2, or -1 with the reason logged). mfrp starts
 * compiling the likely variant in the background, so this runs at pipeline creation. */
static void rv_ws_air_make(PectinV3DRenderPipelineState *pso) {
    RvWsAir *w = (RvWsAir *)pso->_rvAir;
    char err[360];
    if (!mfcs_init(gDev.conn)) {
        snprintf(w->why, sizeof(w->why), "V3D back end unavailable");
        pso->_rvAirState = -1;
    } else {
        /* Defer AIR translation to keep pipeline creation off the WindowServer render thread. */
        w->d.defer_translation = 1;
        struct mfrp_pipeline *mp = mfrp_pipeline_create(&w->d, err, sizeof(err));
        if (mp) {
            pso->_mfrp = mp;
            pso->_rvAirState = 2;
            rv_ws_air_log("%s + %s (%s) from %s AIR: translation queued", w->vn, w->fn, w->spec, w->from);
        } else { snprintf(w->why, sizeof(w->why), "%s", err); pso->_rvAirState = -1; }
    }
    if (pso->_rvAirState < 0) rv_ws_air_decline(pso, w->why);
}
/* Recheck the AIR mode at each draw so changes apply to existing pipelines. */
static int rv_ws_air_allows(PectinV3DRenderCommandEncoder *e, PectinV3DRenderPipelineState *pso, BOOL dynamicShader) {
    const int m = rv_ws_air_mode();
    const RvWsAir *w = (const RvWsAir *)pso->_rvAir;
    if (m == 2) return 1;
    if (m != 1 || !w) return 0;
    if (w->glass || w->needsShader || dynamicShader) return 1;

    /* A solid fill or procedural rim between two translated draws can
     * stay in tile memory. Don't start a new pass, copy a texture, or
     * compile synchronously for this optimization. */
    if (!e->_airPass || e->_airDst != e->_colorTex || e->_airDraws >= 16 ||
        pso->_rvVs != RV_VS_QC_SPC ||
        !(pso->_rvFs == RV_FS_COLOR ||
          (pso->_rvFs == RV_FS_QC && pso->_rvTexFn == RV_TF_RIM && pso->_rvQcIn0 == RV_IN_REF)))
        return 0;
    if (pso->_rvAirState == 1) rv_ws_air_make(pso);
    return pso->_rvAirState == 2 && mfrp_can_join(pso->_mfrp);
}
/* WindowServer pipeline creation: the QuartzCore AIR + descriptor state of a pass the AIR path
 * runs, and its mfrp pipeline (compiled in the background from here on). */
/* the name of 'f' in QuartzCore's metallib: the library function a specialised one was made from */
static NSString *rv_ws_fn_air_name(id f, NSString *fallback) {
    if (f && pectin_is_cls(f, "PectinV3DFunction")) {
        PectinV3DFunction *rf = (PectinV3DFunction *)f;
        return rf->_airName ? rf->_airName : rf->_name;
    }
    return fallback;
}
/* 'f's constants resolved against its AIR into 'c' (nothing set: not specialised); 0 + why */
static int rv_ws_fn_constants(id f, const void *bc, size_t size, struct mfcs_constants *c, char *why, size_t whyLen) {
    memset(c, 0, sizeof(*c));
    if (!f || !pectin_is_cls(f, "PectinV3DFunction")) return 1;
    return rv_ws_air_fc((PectinV3DFunction *)f, bc, size, c->set, c->bytes, why, whyLen);
}
/* WindowServer specializes QuartzCore and SkyLight AIR with function constants.
 * Use the built-in renderer if translation or binding fails, compilation is pending,
 * or the current AIR mode excludes the pipeline. */
static void rv_ws_air_prepare(PectinV3DRenderPipelineState *pso, id desc) {
    if (!rv_ws_air_on() || !desc || !pso->_vertName || !pso->_fragName) return;
    const int level = rv_ws_air_mode();
    id vfn = [desc respondsToSelector:@selector(vertexFunction)] ? [desc vertexFunction] : nil;
    id ffn = [desc respondsToSelector:@selector(fragmentFunction)] ? [desc fragmentFunction] : nil;
    const char *vn = [rv_ws_fn_air_name(vfn, pso->_vertName) UTF8String];
    const char *fn = [rv_ws_fn_air_name(ffn, pso->_fragName) UTF8String];
    if (!vn || !fn || strlen(vn) >= 96 || strlen(fn) >= 96) return;
    RvWsAir *w = (RvWsAir *)calloc(1, sizeof(RvWsAir));
    if (!w) return;
    snprintf(w->vn, sizeof(w->vn), "%s", vn);
    snprintf(w->fn, sizeof(w->fn), "%s", fn);
    snprintf(w->spec, sizeof(w->spec), "%s", [pso->_fragName UTF8String] ? [pso->_fragName UTF8String] : fn);
    w->glass = rv_ws_air_fs(fn);
    w->needsShader = pso->_rvFs == RV_FS_SKIP;
    rv_rp_desc_state(&w->d, desc);
    w->d.vs_name = w->vn;
    w->d.fs_name = w->fn;
    const char *vfrom = "", *ffrom = "";
    w->d.vs_bitcode = rv_ws_fn_air(vfn, vn, &w->d.vs_size, &vfrom);
    w->d.fs_bitcode = rv_ws_fn_air(ffn, fn, &w->d.fs_size, &ffrom);
    if (!strcmp(vfrom, ffrom)) snprintf(w->from, sizeof(w->from), "%s", vfrom);
    else snprintf(w->from, sizeof(w->from), "%s + %s", vfrom, ffrom);
    pso->_rvAir = w;
    pso->_rvAirState = 1;
    if (!w->d.vs_bitcode || !w->d.fs_bitcode) {
        snprintf(w->why, sizeof(w->why), "no AIR for %s in %s", w->d.vs_bitcode ? fn : vn, w->d.vs_bitcode ? ffrom : vfrom);
        pso->_rvAirState = -1;
        rv_ws_air_decline(pso, w->why);
        return;
    }
    char cwhy[200];
    if (!rv_ws_fn_constants(vfn, w->d.vs_bitcode, w->d.vs_size, &w->vc, cwhy, sizeof(cwhy)) ||
        !rv_ws_fn_constants(ffn, w->d.fs_bitcode, w->d.fs_size, &w->fc, cwhy, sizeof(cwhy))) {
        snprintf(w->why, sizeof(w->why), "function constants: %s", cwhy);
        pso->_rvAirState = -1;
        rv_ws_air_decline(pso, w->why);
        return;
    }
    w->d.vs_constants = (w->vc.set[0] | w->vc.set[1]) ? &w->vc : NULL;
    w->d.fs_constants = (w->fc.set[0] | w->fc.set[1]) ? &w->fc : NULL;
    /* With fc_generic (function constant 0) QuartzCore's uber shader reads what to do from its FragmentShaderConfig.
     * Compiled as a whole it is over 55,000 instructions. */
    w->d.fs_config = pso->_rvFs == RV_FS_GENERIC && pectin_has_prefix(fn, "fixed_frag_") && (w->fc.set[0] & 1u) && w->fc.bytes[0][0];
    /* made now if the current level runs it, else at its first draw under a level that does
     * (state 1: rv_ws_air_draw) */
    if (level == 2 || (level == 1 && (w->glass || w->needsShader))) rv_ws_air_make(pso);
}
static struct { uint64_t draws, passes, compiling, declined, lost; } gRvAirStat;
static void rv_ws_air_decline(PectinV3DRenderPipelineState *pso, const char *why) {
    static int sLogs = 0;
    RvWsAir *w = (RvWsAir *)pso->_rvAir;
    ++gRvAirStat.declined;
    if (sLogs < 256) {
        ++sLogs;
        rv_ws_air_log("declined %s (%s): %s; %s", w ? w->fn : "-", w ? w->vn : "-", why,
                      w && w->needsShader ? "no built-in draw" : "using built-in renderer");
    }
}
/* The variant a draw needs is still compiling: the hand path draws it meanwhile (logged once per
 * pipeline, counted). */
static void rv_ws_air_compiling(PectinV3DRenderPipelineState *pso) {
    RvWsAir *w = (RvWsAir *)pso->_rvAir;
    ++gRvAirStat.compiling;
    if (w && !w->loggedCompiling) {
        w->loggedCompiling = 1;
        rv_ws_air_log("%s (%s): compiling; hand approximation used until it is ready", w->fn, w->vn);
    }
}
/* WindowServer's AIR draws to a target collect in one mfrp pass - one V3D render job, as mfws
 * batches the hand paths' draws. The pass runs when the encoder ends, before anything else draws
 * into the target (a hand-path draw, a tile dispatch), when the target changes and after
 * RV_AIR_PASS_DRAWS draws. Its buffers are GPU memory; one without is uploaded to its mirror when the
 * pass runs. setBytes data is copied at the draw. */
#define RV_AIR_PASS_DRAWS 256u
static const void *rv_ws_air_uploaded(void *ctx, uint32_t handle, uint32_t va, size_t *size) {
    const struct rv_mirror_set *ms = ctx;
    for (NSUInteger i = 0; ms && i < ms->uploaded; ++i) {
        PectinV3DBuffer *b = ms->b[i];
        if (b->_boHandle == handle && b->_gpuVa == va && b->_contents) {
            *size = b->_length;
            return b->_contents;
        }
        if (b->_mirHandle == handle && b->_mirVa == va && b->_mirMap && b->_mirMapLen >= b->_length) {
            *size = b->_length;
            return b->_mirMap;
        }
    }
    return NULL;
}
static void rv_ws_air_pass_end(PectinV3DRenderCommandEncoder *e) {
    if (!e->_airPass) return;
    struct mfrp_pass *pass = (struct mfrp_pass *)e->_airPass;
    e->_airPass = NULL;
    PectinV3DTexture *dst = e->_airDst;
    e->_airDst = nil;
    const uint32_t n = e->_airDraws;
    e->_airDraws = 0;
    if (dst && dst->_viewOf) rv_tex_damage_all(dst);
    char err[360];
    uint64_t us = 0;
    if (e->_airMir) {
        /* A mirror upload is a CPU write, even for read-only shader inputs. */
        for (NSUInteger i = e->_airMir->uploaded; i < e->_airMir->n; ++i) {
            PectinV3DBuffer *b = e->_airMir->b[i];
            if (b->_iosurface) mfrp_desktop_barrier();
            mfrp_wait_resource(b->_mirHandle);
        }
        rv_mirror_prepare_render(e->_airMir);
    }
    if (gIsWindowServer && dst && dst->_width >= 1280 && dst->_height >= 720 && !rv_off_word("airbbox"))
        mfrp_ws_bound_draws(pass, rv_ws_air_uploaded, e->_airMir);
    PectinV3DTexture *root = rv_tex_root(dst);
    uint64_t stored;
    /* Only a complete, tracked IOSurface can defer its damage notification.
     * The kernel pins every binding. Mirror reuse waits on the same receipt. */
    const BOOL trackedSurface = gIsWindowServer && root && root == dst && root->_iosurface &&
                                root->_boHandle && IOSurfaceGetID(root->_iosurface);
    if (root && e->_cb && !root->_parentBuf &&
        (trackedSurface || (!root->_iosurface && (gIsWindowServer || !e->_airMir || !e->_airMir->n))))
        mfrp_enqueue(pass, &e->_cb->_renderTicket);
    const int ok = rv_end_color_pass(pass, root, &stored, &us, err, sizeof(err));
    free(e->_airShare);
    e->_airShare = NULL;
    if (e->_airMir) {
        if (ok && !gIsWindowServer) rv_mirror_writeback(e->_airMir);
        rv_mirror_free(e->_airMir);
    }
    ++gRvAirStat.passes;
    if (!ok) {
        rv_tex_damage_all(dst);
        gRvAirStat.lost += n;
        rv_ws_air_log("pass of %u draws on %ux%u failed: %s", n, dst ? (unsigned)dst->_width : 0u,
                      dst ? (unsigned)dst->_height : 0u, err);
        char m[440];
        snprintf(m, sizeof(m), "WindowServer AIR render pass of %u draws failed: %s", n, err);
        pectin_public_log(m);
    } else {
        if (dst) {
            rv_cs_mark(dst->_contents, 0);
            rv_tex_finish_gpu_draw(dst, 1, stored);
            if (dst->_viewOf) rv_tex_damage_all(dst);
        }
        if (e->_cb) e->_cb->_gpuDurationSec += (double)us / 1e6;
    }
    if (dst) [dst release];
    static uint64_t sNext = 1;
    if (gRvAirStat.passes >= sNext) {
        sNext = sNext < 4096 ? sNext * 4 : sNext + 4096;
        uint64_t nTr = 0, nCo = 0;
        uint32_t nQ = 0, nTh = 0;
        mfrp_debug_counts(&nTr, &nCo, &nQ, &nTh);
        rv_ws_air_log("AIR: %llu draws in %llu passes (last: %u draws, %llu us); hand path: %llu draws while their "
                      "variant compiled, %llu declined; %llu lost in failed passes; mfrp: %llu translations, %llu "
                      "variant compiles, %u queued, %u compile thread(s)",
                      (unsigned long long)gRvAirStat.draws, (unsigned long long)gRvAirStat.passes, n,
                      (unsigned long long)us, (unsigned long long)gRvAirStat.compiling,
                      (unsigned long long)gRvAirStat.declined, (unsigned long long)gRvAirStat.lost,
                      (unsigned long long)nTr, (unsigned long long)nCo, nQ, nTh);
    }
}
/* Whether a draw to 'dst' can become part of the compositor's open job on it. That job writes only 'dst', so the
 * draw must not read 'dst'. Word "sharedjob" in pectin_off: a job of its own again. */
static BOOL rv_ws_air_shares(struct mfws_surface *s, PectinV3DTexture *dst, const struct mfcs_texture *mt,
                             const struct mfrp_draw_state *st) {
    if (!gIsWindowServer || dst->_viewOf || dst->_parentBuf || !mt->gpu_clean || !mt->no_post_sync ||
        rv_off_word("sharedjob")) return NO;
    for (int k = 0; k < 2; ++k) {
        const struct mfrp_stage_bindings *sb = k ? &st->fs : &st->vs;
        for (int i = 0; i < MFCS_MAX_TEXTURES; ++i)
            if (sb->textures[i].handle && (sb->textures[i].handle == mt->handle ||
                (mt->surface_id && sb->textures[i].surface_id == mt->surface_id))) return NO;
        for (int i = 0; i < 16; ++i)
            if (sb->buffers[i].handle == mt->handle || (mt->surface_id && sb->buffers[i].surface_id == mt->surface_id))
                return NO;
    }
    return rv_gpu_surface(s, dst, 1, NULL) && s->handle == mt->handle && s->gpu_clean;
}
/* The compositor's work so far goes to the GPU, except an open job that the draw does not depend on. */
static void rv_ws_air_submit_before(const struct mfcs_texture *mt, const struct mfrp_draw_state *st) {
    struct mfws_ref reads[2 * (MFCS_MAX_TEXTURES + MFCS_MAX_BUFFERS)];
    unsigned n = 0;
    if (mfrp_pipeline_writes_memory(st->pipeline)) {
        mfws_submit();
        return;
    }
    for (int k = 0; k < 2; ++k) {
        const struct mfrp_stage_bindings *sb = k ? &st->fs : &st->vs;
        for (int i = 0; i < MFCS_MAX_TEXTURES; ++i)
            if (sb->textures[i].handle) reads[n++] = (struct mfws_ref){sb->textures[i].handle, sb->textures[i].surface_id};
        for (int i = 0; i < MFCS_MAX_BUFFERS; ++i)
            if (sb->buffers[i].handle) reads[n++] = (struct mfws_ref){sb->buffers[i].handle, sb->buffers[i].surface_id};
    }
    mfws_submit_before((struct mfws_ref){mt->handle, mt->surface_id}, (uint64_t)mt->width * mt->height, reads, n);
}
/* One WindowServer draw with the pipeline's AIR, into the encoder's AIR pass: returns NO (with
 * nothing drawn) when it cannot be bound or its variant is not compiled yet. */
static BOOL rv_ws_air_draw(PectinV3DRenderCommandEncoder *e, PectinV3DRenderPipelineState *pso, NSUInteger pt,
                           NSUInteger vstart, NSUInteger cnt, BOOL indexed, id ibObj, NSUInteger ibo,
                           NSUInteger it, NSInteger bv, BOOL dynamicShader, const uint8_t *config, NSUInteger configLength) {
    RvWsAir *w = (RvWsAir *)pso->_rvAir;
    char err[360];
    if (pso->_rvAirState == 1) rv_ws_air_make(pso);
    if (pso->_rvAirState != 2) return NO;
    PectinV3DTexture *dst = e->_colorTex;
    struct rv_mirror_set mir;   /* this draw's mirrored buffers (the pass keeps them) */
    memset(&mir, 0, sizeof(mir));
    struct mfcs_texture mt;
    rv_app_tex(&mt, dst, &mir);
    if (!mt.handle) { rv_mirror_free(&mir); rv_ws_air_decline(pso, "target has no GPU memory"); return NO; }
    /* A view can point into an imported output under another handle.
     * Only whole IOSurface stores have a tracked damage record. */
    if (mt.surface_id && (dst->_viewOf || dst->_parentBuf)) mfrp_desktop_barrier();
    struct mfrp_draw_state st;
    memset(&st, 0, sizeof(st));
    st.pipeline = (struct mfrp_pipeline *)pso->_mfrp;
    const char *bad = NULL;
    uint32_t texMirrors = 0; /* vertex bindings in bits 0–15, fragment bindings in 16–31 */
    for (int s = 0; s < 2 && !bad; ++s) {
        struct mfrp_stage_bindings *sb = s ? &st.fs : &st.vs;
        for (int i = 0; i < 16 && !bad; ++i) {
            const PectinInlineData *slot = s ? (i < 12 ? &e->_fragmentData[i] : NULL)
                                             : (i < 8 ? &e->_vertexData[i] : NULL);
            PectinV3DBuffer *b = s ? e->_fbufs[i] : e->_vbufs[i];
            if (slot && slot->length) {
                sb->buffers[i].bytes = pectin_inline_bytes(slot);
                sb->buffers[i].bytes_len = (uint32_t)slot->length;
            } else if (b) {
                uint32_t bh = 0, bva = 0;
                const NSUInteger off = s ? e->_foffs[i] : e->_voffs[i];
                if (!rv_buf_gpu(b, &bh, &bva)) { bad = "buffer without GPU memory"; break; }
                rv_mirror_note(&mir, b);
                sb->buffers[i].handle = bh; sb->buffers[i].va = bva;
                sb->buffers[i].owned_bo = rv_owned_buffer(b);
                if (b->_iosurface) sb->buffers[i].surface_id = IOSurfaceGetID(b->_iosurface);
                sb->buffers[i].offset = (uint32_t)off;
                sb->buffers[i].size = off < b->_length ? (uint32_t)(b->_length - off) : 0;
                if (s && b->_contents && off < b->_length) sb->buffers[i].contents = (const uint8_t *)b->_contents + off;
            }
            PectinV3DTexture *t = s ? e->_textures.fragment[i] : e->_textures.vertex[i];
            if (t) {
                if (t == dst || t->_contents == dst->_contents) {
                    snprintf(err, sizeof(err), "texture %d aliases render target %lux%lu at mip %lu",
                             i, dst->_width, dst->_height, dst->_rvBaseLevel);
                    bad = err;
                    break;
                }
                rv_app_shader_tex(&sb->textures[i], t, &mir);
                if (!sb->textures[i].handle) {
                    if (!t->_contents || t->_iosurface || t->_parentBuf || t->_boHandle) {
                        bad = "texture without GPU memory";
                        break;
                    }
                    if (!rv_cs_tex_mirrored(&sb->textures[i], t)) texMirrors |= 1u << (s * 16 + i);
                }
            }
            if (s) rv_app_sampler(&sb->samplers[i], e->_fragSamp[i]);
        }
    }
    if (bad) { rv_mirror_free(&mir); rv_ws_air_decline(pso, bad); return NO; }
    if (e->_hasVp) {
        st.viewport[0] = e->_vp.originX; st.viewport[1] = e->_vp.originY;
        st.viewport[2] = e->_vp.width; st.viewport[3] = e->_vp.height;
        st.viewport[4] = e->_vp.znear; st.viewport[5] = e->_vp.zfar;
    } else {
        st.viewport[2] = mt.width; st.viewport[3] = mt.height; st.viewport[5] = 1.0;
    }
    if (e->_hasScissor) {
        st.has_scissor = 1;
        st.scissor[0] = (uint32_t)e->_scissor.x; st.scissor[1] = (uint32_t)e->_scissor.y;
        st.scissor[2] = (uint32_t)e->_scissor.width; st.scissor[3] = (uint32_t)e->_scissor.height;
    }
    st.cull_mode = e->_cullBack ? 2 : 0;   /* MTLCullModeBack, Metal's default (clockwise) winding */
    st.depth_compare = 7;                  /* no depth attachment */
    st.fs_values = !rv_off_word("values");
    if (w->d.fs_config && config) {
        st.fs_config_size = (uint8_t)(configLength < FRAGMENT_CONFIG_SIZE ? configLength : FRAGMENT_CONFIG_SIZE);
        memcpy(st.fs_config, config, st.fs_config_size);
    }
    struct mfrp_draw dr;
    memset(&dr, 0, sizeof(dr));
    dr.primitive = (uint8_t)pt;
    dr.vertex_start = (uint32_t)vstart;
    dr.vertex_count = (uint32_t)cnt;
    dr.instance_count = 1;
    if (indexed) {
        uint32_t bh = 0, bva = 0;
        if (!pectin_is_cls(ibObj, "PectinV3DBuffer") || !rv_buf_gpu((PectinV3DBuffer *)ibObj, &bh, &bva)) {
            rv_mirror_free(&mir); rv_ws_air_decline(pso, "index buffer without GPU memory"); return NO;
        }
        rv_mirror_note(&mir, (PectinV3DBuffer *)ibObj);
        dr.indexed = 1;
        dr.index_type = (uint8_t)(it == 1u ? 1 : 0);
        dr.index.handle = bh; dr.index.va = bva; dr.index.offset = (uint32_t)ibo;
        dr.index.owned_bo = rv_owned_buffer((PectinV3DBuffer *)ibObj);
        void *surface = ((PectinV3DBuffer *)ibObj)->_iosurface;
        if (surface) dr.index.surface_id = IOSurfaceGetID(surface);
        dr.base_vertex = (int32_t)bv;
    }
    /* Avoid a full-screen UIF copy per small backdrop. Keep a live A/B
     * switch. Both variants execute QuartzCore AIR on V3D. Its argument
     * named texture0 is at air.location_index 3 (RV_VS_QC_SPC). */
    if (!strcmp(w->fn, "downsample_8_frag_lph") && mt.width <= 64 && mt.height <= 64 &&
        st.fs.textures[3].width >= 1920 && st.fs.textures[3].height >= 1080 && !rv_off_word("ds8raw"))
        st.raster_fragment_mask = 1u << 3;
    /* The 26B131 SkyLight pixel-coordinate copy spends more time
     * rebuilding its changing UIF shadow than drawing. The AIR shader
     * can fetch raster texels directly. Keep filtered draws on the TMU. */
    const struct mfcs_texture *src0 = &st.fs.textures[0];
    const struct mfcs_sampler *sm0 = &st.fs.samplers[0];
    if (gIsWindowServer && src0->handle && src0->kind == MFCS_TEX_2D &&
        src0->pixel_format == 115 && src0->width == 1920 && src0->height == 1080 &&
        src0->levels <= 1 && src0->layers <= 1 &&
        (!src0->swizzle || src0->swizzle == MFCS_SWIZZLE_IDENTITY) &&
        mt.pixel_format == 115 && mt.width == 1920 && mt.height == 1080 &&
        sm0->valid && e->_fragSamp[0] && e->_fragSamp[0]->_rvValid &&
        !sm0->normalized && !sm0->min_linear && !sm0->mag_linear &&
        !sm0->mip && sm0->max_aniso <= 1 && sm0->addr_s == sm0->addr_t &&
        (sm0->addr_s == MFCS_ADDR_CLAMP_EDGE || sm0->addr_s == MFCS_ADDR_CLAMP_ZERO) &&
        !strcmp(w->vn, "SimpleVertex") && !strcmp(w->fn, "SimpleTextureFragment") &&
        !rv_off_word("skyraw"))
        st.raster_fragment_mask |= 1u;
    /* Diagnostic A/B for full-size half-float sources. The other slots
     * still use the TMU, including small masks and lookup textures. */
    if (gIsWindowServer && rv_off_word("bigtmu")) {
        for (unsigned i = 0; i < MFCS_MAX_TEXTURES; ++i) {
            const struct mfcs_texture *tex = &st.fs.textures[i];
            if (tex->handle && tex->kind == MFCS_TEX_2D && tex->pixel_format == 115 &&
                tex->levels <= 1 && tex->width >= 1920 && tex->height >= 1080)
                st.raster_fragment_mask |= 1u << i;
        }
    }
    /* mfrp_draw takes over a pending translation or waits for the compiler.
     * A draw without a built-in renderer must not disappear on a cold cache. */
    const int ready = (w->needsShader || dynamicShader) ? 1 : mfrp_draw_ready(&st, err, sizeof(err));
    if (ready < 0) { rv_mirror_free(&mir); rv_ws_air_decline(pso, err); return NO; }
    if (ready == 0) { rv_mirror_free(&mir); rv_ws_air_compiling(pso); return NO; }
    /* The compositor's draws run before this pass (this target, the textures it samples). Wait for them
     * only if the CPU has to read or sync the memory. The wait by buffer handle does not cover an
     * IOSurface that was drawn under another handle. */
    BOOL settle = texMirrors != 0 || (mt.surface_id && !mt.gpu_clean);
    for (int i = 0; i < MFCS_MAX_TEXTURES && !settle; ++i) {
        const struct mfcs_texture *v = &st.vs.textures[i], *f = &st.fs.textures[i];
        settle = (v->handle && v->surface_id && !v->gpu_clean) || (f->handle && f->surface_id && !f->gpu_clean);
    }
    if (e->_airPass && (e->_airDst != dst || e->_airDraws >= RV_AIR_PASS_DRAWS)) rv_ws_air_pass_end(e);
    const BOOL cleared = !e->_airPass && rv_gpu_take_clear(dst);
    struct mfws_surface share;
    BOOL shared = !settle && !cleared && (!e->_airPass || e->_airShare) && rv_ws_air_shares(&share, dst, &mt, &st);
    if (e->_airShare && !shared) rv_ws_air_pass_end(e);   /* its draws come before this one's inputs are settled */
    if (PECTIN_GRAPHICS_DIAGNOSTICS && settle)
        mf_perf_trace("W%x/%ux%u/%s", texMirrors, mt.width, mt.height, w->fn);
    if (PECTIN_GRAPHICS_DIAGNOSTICS)
        mf_perf_trace("S%s", w->spec);
    if (settle) mfws_flush();
    else if (shared) mfws_submit_others(&share);
    else rv_ws_air_submit_before(&mt, &st);
    /* The AIR render pass samples these textures without writing to them. Upload after
     * flushing so the mirror sees the results of any earlier compositor work. */
    if (texMirrors) {
        for (int s = 0; s < 2; ++s) {
            struct mfrp_stage_bindings *sb = s ? &st.fs : &st.vs;
            for (int i = 0; i < 16; ++i) {
                if (!(texMirrors & (1u << (s * 16 + i)))) continue;
                PectinV3DTexture *t = s ? e->_textures.fragment[i] : e->_textures.vertex[i];
                if (!rv_cs_tex_mirror(&sb->textures[i], t)) {
                    if (cleared) rv_gpu_clear(dst, 0, 0, 0, 0);
                    rv_mirror_free(&mir);
                    rv_ws_air_decline(pso, "could not mirror host texture for sampling");
                    return NO;
                }
                (void)rv_cs_tex_mirrored(&sb->textures[i], t);
            }
        }
    }
    if (!e->_airPass) {
        struct mfrp_pass_desc pd;
        memset(&pd, 0, sizeof(pd));
        struct mfrp_attachment *ca = &pd.color[0];
        ca->pixel_format = (uint32_t)dst->_pixelFormat;
        ca->handle = mt.handle; ca->va = mt.va; ca->offset = mt.offset;
        ca->width = mt.width; ca->height = mt.height; ca->pitch = mt.pitch;
        ca->gpu_clean = mt.gpu_clean;
        ca->no_post_sync = mt.no_post_sync;
        ca->load = cleared ? 2 : 1;   /* MTLLoadActionClear, else load what earlier draws left */
        ca->store = 1;
        pd.width = mt.width; pd.height = mt.height;
        e->_airPass = mfrp_pass_begin(&pd, err, sizeof(err));
        if (!e->_airPass && cleared) rv_gpu_clear(dst, 0, 0, 0, 0);
        if (!e->_airPass) { rv_mirror_free(&mir); rv_ws_air_decline(pso, err); return NO; }
        e->_airDst = [dst retain];
        if (shared && !(e->_airShare = malloc(sizeof(share)))) mfws_submit();
        if (e->_airShare) {
            memcpy(e->_airShare, &share, sizeof(share));
            static int sHooks;
            if (!__atomic_exchange_n(&sHooks, 1, __ATOMIC_ACQ_REL))
                mfrp_set_shared_jobs((int (*)(const void *, struct mf_job *, uint64_t *))mfws_call, mfws_submit);
            mfrp_pass_share((struct mfrp_pass *)e->_airPass, e->_airShare);
        }
        if (gIsWindowServer && dst->_iosurface && !dst->_viewOf) {
            mfrp_track_output(e->_airPass, (struct mfrp_output){
                IOSurfaceGetID(dst->_iosurface), dst->_boHandle, (uint32_t)dst->_width,
                (uint32_t)dst->_height, (uint32_t)dst->_pitch, rv_sd_region});
        }
        if (!e->_airMir) e->_airMir = (struct rv_mirror_set *)calloc(1, sizeof(struct rv_mirror_set));
        if (e->_airMir) mfrp_pass_set_prepare_split(e->_airPass, rv_mirror_prepare_render, e->_airMir);
    }
    if (!mfrp_draw((struct mfrp_pass *)e->_airPass, &st, &dr, err, sizeof(err))) {
        /* not recorded; the pass's earlier draws stand */
        rv_mirror_free(&mir);
        rv_ws_air_decline(pso, err);
        return NO;
    }
    for (NSUInteger i = 0; i < mir.n; ++i) {
        if (e->_airMir) rv_mirror_note(e->_airMir, mir.b[i]);
        else {
            mfrp_desktop_barrier();
            rv_buf_upload(mir.b[i]);
        }
    }
    rv_mirror_free(&mir);
    ++e->_airDraws;
    static uint32_t sDraws = 0;
    ++gRvAirStat.draws;
    if (++sDraws <= 8)
        rv_ws_air_log("draw %u %s + %s on %ux%u pf=%u (pass draw %u)", sDraws, w->vn, w->fn, mt.width, mt.height,
                      (unsigned)dst->_pixelFormat, e->_airDraws);
    return YES;
}
/* a compute pipeline of Apple's OpenCL (AppleMetalOpenGLRenderer) */
static BOOL rv_opencl(id desc) { return rv_msg_u(desc, @selector(openCLModeEnabled), 0) != 0; }
/* 'desc' (nil from -newComputePipelineStateWithFunction:): its linkedFunctions are linked in,
 * its label and maxTotalThreadsPerThreadgroup kept */
static id rv_new_air_compute_pipeline(PectinV3DDevice *dev, id fn, id desc, NSError **err) {
    char msg[384];
    NSString *nm = [fn respondsToSelector:@selector(name)] ? [fn name] : nil;
    const char *name = nm ? [nm UTF8String] : NULL;
    id bc = [fn respondsToSelector:@selector(bitcodeData)] ? [fn bitcodeData] : nil;
    const void *bytes = bc ? [bc bytes] : NULL;
    NSUInteger len = bc ? [bc length] : 0;
    struct mfrp_linked_function linked[RV_MAX_LINKED];
    unsigned nlinked = 0;
    char lwhy[200];
    lwhy[0] = 0;
    const int linked_ok = !desc || rv_rp_linked(desc, @selector(linkedFunctions), "kernel", linked, &nlinked, lwhy, sizeof(lwhy));
    if (!name || !bytes || !len) {
        snprintf(msg, sizeof(msg), "compute pipeline: function %s (%s) has no AIR bitcode",
                 name ? name : "?", object_getClassName(fn));
    } else if (!linked_ok) {
        snprintf(msg, sizeof(msg), "compute pipeline %s: %s", name, lwhy);
    } else if (!mfcs_init(gDev.conn)) {
        snprintf(msg, sizeof(msg), "compute pipeline %s: V3D compute back end unavailable", name);
    } else {
        char emsg[320];
        struct mfcs_pipeline *mp = !nlinked || rv_opencl(desc)
            ? mfcs_pipeline_create_shared(bytes, len, name, rv_opencl(desc), emsg, sizeof(emsg))
            : mfcs_pipeline_create_linked(bytes, len, name, NULL, linked, nlinked, emsg, sizeof(emsg));
        if (mp && mfcs_pipeline_tile_rt_mask(mp)) {
            mfcs_pipeline_destroy(mp);
            mp = NULL;
            snprintf(emsg, sizeof(emsg), "a tile function (tile memory) runs in a tile render pipeline only "
                     "(newRenderPipelineStateWithTileDescriptor:)");
        }
        if (mp) {
            PectinV3DComputePipelineState *pso = [[PectinV3DComputePipelineState alloc] init];
            pso->_device = dev;
            pso->_fnName = [nm retain];
            pso->_mfcs = mp;
            if (desc) {
                NSString *lbl = rv_msg_o(desc, @selector(label));
                if (lbl) pso->_rvLabel = [lbl retain];
                pso->_rvMaxThreads = rv_msg_u(desc, @selector(maxTotalThreadsPerThreadgroup), 0);
            }
            return pso;
        }
        snprintf(msg, sizeof(msg), "compute pipeline %s: %s", name, emsg);
    }
    pectin_public_log(msg);
    if (err) *err = rv_make_error(2 /* MTLLibraryErrorCompileFailure */, msg);
    return nil;
}
typedef id (*rv_lib1_fn)(id, SEL, id, NSError **);
typedef id (*rv_lib2_fn)(id, SEL, id, id, NSError **);
typedef void (*rv_libasync1_fn)(id, SEL, id, id);
typedef void (*rv_libasync2_fn)(id, SEL, id, id, id);
/* explicit selectors, not _cmd: the base method is looked up by its own name even when a
 * caller reaches ours through a renamed or forwarded selector */
#define RV_BASE_LIB1(sel_, arg) do { if (RV_APP_LIBS) { rv_lib1_fn f_ = (rv_lib1_fn)rv_base_imp(@selector(sel_)); \
        if (f_) return f_(self, @selector(sel_), (arg), err); } } while (0)
/* WindowServer runs CoreImage for a layer's CIFilter inside QuartzCore's render server
 * (CA::OGL::MetalContext::create_cicontext / render_ciimage, on this device). CoreImage's
 * metallibs (and MetalPerformanceShaders', which it uses for blurs) and the kernels it stitches
 * from them are not the compositor's: they come from Apple's front end as in an application and
 * run from their AIR (mfcs). So do HDRProcessing's, which adapt HDR videos to an SDR display.
 * The compositor's own libraries stay the built-in one. */
static int rv_ws_foreign_path(const char *p) {
    static const char *const kDirs[] = {
        "/System/Library/Frameworks/CoreImage.framework/",
        "/System/Library/Frameworks/MetalPerformanceShaders.framework/",
        "/System/Library/PrivateFrameworks/HDRProcessing.framework/",
    };
    if (!p) return 0;
    for (unsigned i = 0; i < sizeof(kDirs) / sizeof(kDirs[0]); ++i)
    {
        const char *d = kDirs[i], *q = p;
        while (*d && *q == *d) { ++d; ++q; }
        if (!*d) return 1;
    }
    return 0;
}
static int rv_ws_foreign_lib(id pathOrURL) {
    if (!gDev.isWindowServer || !pathOrURL) return 0;
    id s = [pathOrURL respondsToSelector:@selector(path)] ? [pathOrURL path] : pathOrURL;
    if (!s || ![s respondsToSelector:@selector(UTF8String)]) return 0;
    const int r = rv_ws_foreign_path([s UTF8String]);
    if (r) {
        static int sLogs = 0;
        if (sLogs < 16) { ++sLogs; char m[300]; snprintf(m, sizeof(m), "library %s from Apple's front end (AIR kernels)", [s UTF8String]); pectin_public_log(m); }
    }
    return r;
}
/* Which Apple library a WindowServer library was loaded from: QuartzCore's default.metallib
 * or SkyLight's shaders (RV_LIB_*). Pipelines made of its functions take the functions' AIR from there. */
static id rv_lib_tag(id lib, id src) {
    if (!lib || !src || !pectin_is_cls(lib, "PectinV3DLibrary")) return lib;
    id s = [src respondsToSelector:@selector(bundlePath)] ? rv_msg_o(src, @selector(bundlePath))
         : [src respondsToSelector:@selector(path)] ? rv_msg_o(src, @selector(path)) : src;
    const char *p = s && [s respondsToSelector:@selector(UTF8String)] ? [s UTF8String] : NULL;
    if (!p) return lib;
    if (rv_contains(p, "/QuartzCore.framework"))
        ((PectinV3DLibrary *)lib)->_rvSrc = RV_LIB_QUARTZCORE;
    else if (rv_contains(p, "/SkyLight.framework"))
        ((PectinV3DLibrary *)lib)->_rvSrc = RV_LIB_SKYLIGHT;
    return lib;
}
/* a stitched library of functions from such libraries (none of them built-in) */
static int rv_ws_foreign_stitched(id desc) {
    if (!gDev.isWindowServer || !desc || ![desc respondsToSelector:@selector(functions)]) return 0;
    id fns = [desc functions];
    NSUInteger n = fns ? [fns count] : 0;
    if (!n) return 0;
    for (NSUInteger i = 0; i < n; ++i)
        if (pectin_is_cls([fns objectAtIndex:i], "PectinV3DFunction")) return 0;
    return 1;
}
#define RV_BASE_LIB_IF(sel_, arg, cond_) do { if (RV_APP_LIBS || (cond_)) { rv_lib1_fn f_ = (rv_lib1_fn)rv_base_imp(@selector(sel_)); \
        if (f_) return f_(self, @selector(sel_), (arg), err); } } while (0)
- (id)newDefaultLibrary {
    if (RV_APP_LIBS) {
        id (*f)(id, SEL) = (id (*)(id, SEL))rv_base_imp(@selector(newDefaultLibrary));
        if (f) return f(self, @selector(newDefaultLibrary));
    }
    PectinV3DLibrary *lib = [[PectinV3DLibrary alloc] init];
    lib->_device = self;
    return lib;
}
/* KNOWN LIMITATION: there is no MSL/metallib compiler in this plugin yet. Every library is
 * the built-in one, whatever source or data the caller passes, and compute pipelines made
 * from it run the built-in kernels selected by function name. WindowServer depends on this
 * returning a library, so it still does, but it says so in the log instead of pretending. */
static void pectin_warn_stub_library(void) {
    static int warned = 0;
    if (!warned) {
        warned = 1;
        pectin_public_log(
            "newLibraryWith*: caller's shader code ignored; using the built-in V3D library");
    }
}
- (id)newLibraryWithSource:(NSString *)src options:(id)opts error:(NSError **)err {
    if (RV_APP_LIBS) {
        rv_lib2_fn f = (rv_lib2_fn)rv_base_imp(@selector(newLibraryWithSource:options:error:));
        if (f) return f(self, @selector(newLibraryWithSource:options:error:), src, opts, err);
    }
    (void)src;
    (void)opts;
    if (err) *err = nil;
    pectin_warn_stub_library();
    return [self newDefaultLibrary];
}
- (id)newLibraryWithData:(id)data error:(NSError **)err {
    RV_BASE_LIB1(newLibraryWithData:error:, data);
    (void)data;
    if (err) *err = nil;
    pectin_warn_stub_library();
    return [self newDefaultLibrary];
}
- (id)newComputePipelineStateWithFunction:(id)fn error:(NSError **)err {
    if (err) *err = nil;
    /* a function with AIR (an application's, or CoreImage's in WindowServer - see
     * rv_ws_foreign_lib): an mfcs kernel; the built-in library's functions are WindowServer's
     * compositor kernels, emulated by name below */
    if (fn && !pectin_is_cls(fn, "PectinV3DFunction"))
        return rv_new_air_compute_pipeline(self, fn, nil, err);
    if (gDev.isWindowServer && fn && pectin_is_cls(fn, "PectinV3DFunction")) {
        id airPso = rv_ws_air_cs_make(self, (PectinV3DFunction *)fn);
        if (airPso) return airPso;
    }
    NSString *nm = fn && [fn respondsToSelector:@selector(name)] ? [fn name] : nil;
    /* Outside WindowServer the built-in library only has the self-test kernels (saxpy, fill:
     * QPU code of their own, dispatched by name); any other function has no kernel on V3D, so
     * the pipeline is refused with the reason. WindowServer's compositor kernels are handled by
     * name at dispatch (GPU paths, else their outputs are marked as not produced). */
    if (!gDev.isWindowServer && !(nm && rv_cs_selftest([nm UTF8String]))) {
        char msg[300];
        snprintf(msg, sizeof(msg), "compute pipeline %s: the built-in library has no V3D kernel of that name",
                 nm ? [nm UTF8String] : "(unnamed)");
        pectin_public_log(msg);
        if (err) *err = rv_make_error(2 /* MTLLibraryErrorCompileFailure */, msg);
        return nil;
    }
    PectinV3DComputePipelineState *pso = [[PectinV3DComputePipelineState alloc] init];
    pso->_device = self;
    if (nm) pso->_fnName = [nm retain];
    return pso;
}
- (id)newRenderPipelineStateWithDescriptor:(id)desc error:(NSError **)err {
    if (err) *err = nil;
    if (!gDev.isWindowServer && desc) {
        id vf = [desc respondsToSelector:@selector(vertexFunction)] ? [desc vertexFunction] : nil;
        id ff = [desc respondsToSelector:@selector(fragmentFunction)] ? [desc fragmentFunction] : nil;
        if ((vf && !pectin_is_cls(vf, "PectinV3DFunction")) || (ff && !pectin_is_cls(ff, "PectinV3DFunction")))
            return rv_new_air_render_pipeline(self, desc, err);
    }
    PectinV3DRenderPipelineState *pso = [[PectinV3DRenderPipelineState alloc] init];
    pso->_device = self;
    if (desc) {
        if ([desc respondsToSelector:@selector(label)]) {
            NSString *lbl = [desc performSelector:@selector(label)];
            if (lbl) pso->_label = [lbl retain];
        }
        if ([desc respondsToSelector:@selector(vertexFunction)]) {
            id vf = [desc vertexFunction];
            if (vf && [vf respondsToSelector:@selector(name)]) {
                NSString *vn = [vf name];
                if (vn) pso->_vertName = [vn retain];
                if (pectin_is_cls(vf, "PectinV3DFunction")) {
                    PectinV3DFunction *vertex = (PectinV3DFunction *)vf;
                    for (int i = 0; i < vertex->_fcValCount; ++i) {
                        const struct RvFcVal *value = &vertex->_fcVals[i];
                        if (value->index == 1 || !strcmp(value->name, "fc_base_color"))
                            pso->_packedVertexColor = value->bytes[0] != 0;
                    }
                }
            }
        }
        if ([desc respondsToSelector:@selector(fragmentFunction)]) {
            id ff = [desc fragmentFunction];
            if (ff && [ff respondsToSelector:@selector(name)]) {
                NSString *fn = [ff name];
                if (fn) pso->_fragName = [fn retain];
            }
            if (ff && pectin_is_cls(ff, "PectinV3DFunction")) {
                PectinV3DFunction *rf = (PectinV3DFunction *)ff;
                pso->_fcSet[0] = rf->_fcSet[0]; pso->_fcSet[1] = rf->_fcSet[1];
                memcpy(pso->_fc, rf->_fc, sizeof(pso->_fc));
                /* WindowServer: named values too, at the index the function's AIR declares */
                size_t bcSize = 0;
                const void *bc = gDev.isWindowServer && rf->_fcValCount
                                     ? rv_qc_air([rv_ws_fn_air_name(rf, rf->_name) UTF8String], &bcSize) : NULL;
                struct mfcs_constants *c = bc ? (struct mfcs_constants *)malloc(sizeof(*c)) : NULL;
                char cwhy[200];
                if (c && rv_ws_fn_constants(rf, bc, bcSize, c, cwhy, sizeof(cwhy))) {
                    for (int i = 0; i < 128; ++i) {
                        if (!((c->set[i >> 6] >> (i & 63)) & 1ull)) continue;
                        memcpy(&pso->_fc[i], c->bytes[i], 4);
                        pso->_fcSet[i >> 6] |= 1ull << (i & 63);
                    }
                }
                free(c);
            }
        }
        pectin_rv_read_pipeline(pso, desc);
        if (gDev.isWindowServer) rv_ws_air_prepare(pso, desc);
    }
    return pso;
}
- (id)newDepthStencilStateWithDescriptor:(id)desc {
    PectinV3DDepthStencilState *dss = [[PectinV3DDepthStencilState alloc] init];
    dss->_device = self; dss->_depthWrite = YES;
    dss->_depthCompare = 7; /* always */
    for (int f = 0; f < 2; ++f) {
        dss->_st[f][0] = 7; dss->_st[f][4] = 0xff; dss->_st[f][5] = 0xff;
    }
    if (desc && !gDev.isWindowServer) {
        dss->_depthCompare = (uint8_t)rv_msg_u(desc, @selector(depthCompareFunction), 7);
        dss->_depthWrite = rv_msg_u(desc, @selector(isDepthWriteEnabled), 0) ? YES : NO;
        for (int f = 0; f < 2; ++f) {
            id sd = rv_msg_o(desc, f ? @selector(backFaceStencil) : @selector(frontFaceStencil));
            if (!sd) continue;
            dss->_st[f][0] = (uint8_t)rv_msg_u(sd, @selector(stencilCompareFunction), 7);
            dss->_st[f][1] = (uint8_t)rv_msg_u(sd, @selector(stencilFailureOperation), 0);
            dss->_st[f][2] = (uint8_t)rv_msg_u(sd, @selector(depthFailureOperation), 0);
            dss->_st[f][3] = (uint8_t)rv_msg_u(sd, @selector(depthStencilPassOperation), 0);
            dss->_st[f][4] = (uint8_t)rv_msg_u(sd, @selector(readMask), 0xff);
            dss->_st[f][5] = (uint8_t)rv_msg_u(sd, @selector(writeMask), 0xff);
            if (dss->_st[f][0] != 7 || dss->_st[f][1] || dss->_st[f][2] || dss->_st[f][3])
                dss->_stencilEnabled = 1;
        }
    }
    return dss;
}
- (id)newSamplerStateWithDescriptor:(id)desc {
    PectinV3DSamplerState *s = [[PectinV3DSamplerState alloc] init];
    s->_device = self;
    s->_rvNormalized = 1;
    s->_rvLinear = 0;
    if (desc && [desc respondsToSelector:@selector(normalizedCoordinates)] &&
        [desc respondsToSelector:@selector(magFilter)] && [desc respondsToSelector:@selector(minFilter)]) {
        s->_rvValid = 1;
        s->_rvNormalized = [desc normalizedCoordinates] ? 1 : 0;
        s->_rvLinear = ([desc magFilter] == 1 || [desc minFilter] == 1) ? 1 : 0; /* MTLSamplerMinMagFilterLinear */
        s->_rvMinLinear = [desc minFilter] == 1;
        s->_rvMagLinear = [desc magFilter] == 1;
        if ([desc respondsToSelector:@selector(sAddressMode)]) s->_rvAddrS = (uint8_t)[desc sAddressMode];
        if ([desc respondsToSelector:@selector(tAddressMode)]) s->_rvAddrT = (uint8_t)[desc tAddressMode];
        if ([desc respondsToSelector:@selector(borderColor)]) s->_rvBorder = (uint8_t)[desc borderColor];
        s->_rvMip = (uint8_t)rv_msg_u(desc, @selector(mipFilter), 0);
        s->_rvAddrR = (uint8_t)rv_msg_u(desc, @selector(rAddressMode), 0);
        s->_rvCompare = (uint8_t)rv_msg_u(desc, @selector(compareFunction), 0);
        s->_rvLodMin = rv_msg_fl(desc, @selector(lodMinClamp), 0.0f);
        s->_rvLodMax = rv_msg_fl(desc, @selector(lodMaxClamp), RV_FLT_MAX);
        s->_rvAniso = (uint8_t)rv_msg_u(desc, @selector(maxAnisotropy), 1);
    }
    return s;
}
- (id)newHeapWithDescriptor:(id)desc {
    PectinV3DHeap *h = [[PectinV3DHeap alloc] init];
    h->_device = self;
    if (desc) {
        if ([desc respondsToSelector:@selector(size)]) h->_size = (NSUInteger)[desc performSelector:@selector(size)];
        h->_type = rv_msg_u(desc, @selector(type), 0) == 1;
        if ([desc respondsToSelector:@selector(storageMode)]) h->_storageMode = (NSUInteger)[desc performSelector:@selector(storageMode)];
        if ([desc respondsToSelector:@selector(cpuCacheMode)]) h->_cpuCacheMode = (NSUInteger)[desc performSelector:@selector(cpuCacheMode)];
    }
    return h;
}
- (id)newFence {
    PectinV3DFence *f = [[PectinV3DFence alloc] init];
    f->_device = self;
    return f;
}
- (id)newEvent {
    PectinV3DEvent *e = [[PectinV3DEvent alloc] init];
    e->_device = self;
    return e;
}
- (id)newSharedEvent {
    PectinV3DEvent *e = [self newEvent];
    if (!rv_event_make_shared(e, 0)) {
        pectin_public_log("newSharedEvent: no shareable page: nil");
        [e release];
        return nil;
    }
    return e;
}
/* the shared event behind a handle from -newSharedEventHandle (this or another process). A port
 * that is not such a page (e.g. an event of another Metal driver) cannot be mapped: nil. */
- (id)newSharedEventWithMachPort:(mach_port_t)p {
    PectinV3DEvent *e = [self newEvent];
    if (!p || !rv_event_make_shared(e, p)) {
        char b[128];
        snprintf(b, sizeof(b), "newSharedEventWithHandle: port %u is not a shared event page: nil", p);
        pectin_public_log(b);
        [e release];
        return nil;
    }
    return e;
}
- (id)newSharedEventWithHandle:(id)h {
    if (!h || ![h respondsToSelector:@selector(eventPort)]) return nil;
    PectinV3DEvent *e = [self newSharedEventWithMachPort:[h eventPort]];
    if (e && [h respondsToSelector:@selector(label)]) [e setLabel:[h label]];
    return e;
}
/* macOS 27 WindowServer / SkyLight / CompositorMetal / QuartzCore SPIs */
- (BOOL)supportPriorityBand { return NO; }
- (BOOL)supportDynamicAttributeStride { return NO; }
- (BOOL)supportIndirectCommandBuffers { return NO; }
- (BOOL)supportRayTracing { return NO; }
- (BOOL)supportsBufferWithIOSurface { return YES; }
- (BOOL)supportsSRGBwrites { return YES; }
- (BOOL)supportsBGR10A2 { return YES; }
- (BOOL)supportsP3DisplaySpace { return YES; }
- (BOOL)isFramebufferReadSupported { return YES; }
- (BOOL)isFloat32FilteringSupported { return NO; }
- (BOOL)supportsTextureSwizzle { return YES; }
- (id)deviceWrapper { return self; }
- (id)newCommandQueueWithDescriptor:(id)desc {
    return [self newCommandQueueWithMaxCommandBufferCount:rv_msg_u(desc, @selector(maxCommandBufferCount), 64)];
}
- (NSUInteger)linearTextureAlignmentBytes { return 64; }
/* bytesPerRow alignment an IOSurface needs to be made into a texture. The base class reads it
 * from its own limits table, which this device does not fill (0), and CoreImage then renders
 * nothing. Clients check IOSurfaces sized by IOSurfaceAlignProperty (32-byte rows) against it,
 * so it must not exceed that; the compute path (mfcs) needs only texel alignment. */
- (NSUInteger)iosurfaceTextureAlignmentBytes { return 16; }
- (NSUInteger)iosurfaceReadOnlyTextureAlignmentBytes { return 16; }
/* QuartzCore's MetalBufferPool uses this as the minimum sub-allocation alignment. Returning 0
   (forwarding stub) makes align(cursor, 0) == 0, so a zero-sized arg rewinds the pool cursor and
   later args overwrite earlier MVP/vertex data of the same encoder (garbage first frames). */
- (NSUInteger)minConstantBufferAlignmentBytes { return 16; }
- (NSUInteger)minBufferNoCopyAlignmentBytes { return vm_page_size; }   /* 4096 for Intel apps, like on a Mac */
- (NSUInteger)deviceLinearTextureAlignmentBytes { return 64; }
- (NSUInteger)deviceLinearReadOnlyTextureAlignmentBytes { return 64; }
- (NSUInteger)linearTextureArrayAlignmentBytes { return 64; }
- (NSUInteger)linearTextureArrayAlignmentSlice { return 64; }
- (NSUInteger)minimumLinearTextureAlignmentForPixelFormat:(NSUInteger)pf { (void)pf; return 64; }
- (NSUInteger)minimumTextureBufferAlignmentForPixelFormat:(NSUInteger)pf { (void)pf; return 64; }
/* Keep these limits consistent with rv_tex_size_refusal so Core Animation and Core Image tile correctly. */
- (NSUInteger)maxTextureWidth1D { return RV_MAX_TEX_DIM; }
- (NSUInteger)maxTextureWidth2D { return RV_MAX_TEX_DIM_2D; }
- (NSUInteger)maxTextureHeight2D { return RV_MAX_TEX_DIM_2D; }
- (NSUInteger)maxTextureWidth3D { return RV_MAX_TEX_DIM_3D; }
- (NSUInteger)maxTextureHeight3D { return RV_MAX_TEX_DIM_3D; }
- (NSUInteger)maxTextureDepth3D { return RV_MAX_TEX_DIM_3D; }
- (NSUInteger)maxTextureDimensionCube { return RV_MAX_TEX_DIM; }
- (NSUInteger)maxTextureLayers { return RV_MAX_TEX_LAYERS; }
- (NSUInteger)maxTextureBufferWidth { return 65536; }
/* Core Animation reads these limits when it creates a Metal context. */
- (NSUInteger)maxColorAttachments { return MFRP_MAX_RTS; }
- (NSUInteger)maxFragmentTextures { return MFCS_MAX_TEXTURES; }
- (NSUInteger)maxVertexTextures { return MFCS_MAX_TEXTURES; }
- (NSUInteger)maxFragmentSamplers { return MFCS_MAX_SAMPLERS; }
- (NSUInteger)maxVertexSamplers { return MFCS_MAX_SAMPLERS; }
- (NSUInteger)maxFragmentBuffers { return MFCS_MAX_BUFFERS; }
- (NSUInteger)maxVertexBuffers { return MFCS_MAX_BUFFERS; }
- (NSUInteger)maxVertexAttributes { return MFRP_MAX_ATTRS; }
/* per pixel, all colour attachments: 4 render targets of up to 128 bits (RGBA32) in the tile buffer */
- (NSUInteger)maxFramebufferStorageBits { return MFRP_MAX_RTS * 128u; }
- (NSUInteger)maxViewportCount { return 1; }
/* function constant indices mfcs takes (mfcs_pipeline_create_raw: fc_set[2], fc_bytes[128]) */
- (NSUInteger)maxFunctionConstantIndices { return 128; }
- (NSUInteger)maxTotalComputeThreadsPerThreadgroup { return 1024; }
- (NSUInteger)maxComputeThreadgroupMemoryAlignmentBytes { return 16; }
- (MTLSizeAndAlign)heapTextureSizeAndAlignWithDescriptor:(id)desc {
    NSUInteger w = desc ? [desc width] : 256;
    NSUInteger h = desc ? [desc height] : 256;
    if (!w) w = 1; if (!h) h = 1;
    NSUInteger sz = (((w * 4) + 63) & ~63UL) * h;
    MTLSizeAndAlign r = { sz ? sz : 4096, 64 };
    return r;
}
- (MTLSizeAndAlign)heapBufferSizeAndAlignWithLength:(NSUInteger)len options:(NSUInteger)opts {
    (void)opts;
    MTLSizeAndAlign r = { (len + 255) & ~255UL, 256 };   /* RV_HEAP_ALIGN */
    return r;
}
- (id)newDefaultLibraryWithBundle:(id)b error:(NSError **)err {
    RV_BASE_LIB1(newDefaultLibraryWithBundle:error:, b);
    if (err) *err = nil; return rv_lib_tag([self newDefaultLibrary], b);
}
- (id)newLibraryWithFile:(NSString *)path error:(NSError **)err {
    RV_BASE_LIB_IF(newLibraryWithFile:error:, path, rv_ws_foreign_lib(path));
    if (err) *err = nil; return rv_lib_tag([self newDefaultLibrary], path);
}
- (id)newLibraryWithURL:(id)url error:(NSError **)err {
    RV_BASE_LIB_IF(newLibraryWithURL:error:, url, rv_ws_foreign_lib(url));
    if (err) *err = nil; return rv_lib_tag([self newDefaultLibrary], url);
}
- (id)newLibraryWithStitchedDescriptor:(id)desc error:(NSError **)err {
    RV_BASE_LIB_IF(newLibraryWithStitchedDescriptor:error:, desc, rv_ws_foreign_stitched(desc));
    (void)desc; if (err) *err = nil; return [self newDefaultLibrary];
}
- (id)newRenderPipelineStateWithDescriptor:(id)desc options:(NSUInteger)opts reflection:(id *)refl error:(NSError **)err {
    id pso = rv_archive_miss(desc, opts, err) ? nil : [self newRenderPipelineStateWithDescriptor:desc error:err];
    if (refl) *refl = pso ? reflect_render_pipeline(desc, opts) : nil;
    return pso;
}
- (void)newRenderPipelineStateWithDescriptor:(id)desc completionHandler:(void (^)(id, NSError *))handler {
    if (handler && pectin_rv_async_pso(self, desc, (id)handler, 2)) return;
    NSError *err = nil;
    id pso = [self newRenderPipelineStateWithDescriptor:desc error:&err];
    if (handler) pectin_invoke_block2((id)handler, pso, err);
    if (pso) [pso release];
}
- (id)newComputePipelineStateWithFunction:(id)fn options:(NSUInteger)opts reflection:(id *)refl error:(NSError **)err {
    id pso = [self newComputePipelineStateWithFunction:fn error:err];
    if (refl) *refl = pso ? reflect_compute_pipeline(fn, opts, NO) : nil;
    return pso;
}
/* A buffer over an IOSurface's memory (shared with every process that has the surface): the
 * CPU address is the surface's, locked for the buffer's lifetime like an IOSurface texture's, and
 * the GPU address its V3D import. nil when the surface cannot be locked - never a buffer that
 * merely has the surface's size. */
- (id)newBufferWithIOSurface:(void *)surf {
    if (!surf) return nil;
    const size_t sz = IOSurfaceGetAllocSize(surf);
    if (!sz) return nil;
    CFRetain(surf);
    uint32_t lockOpts = 0u;
    kern_return_t lkr = IOSurfaceLock(surf, 0u, NULL);
    if (lkr != KERN_SUCCESS) {
        lockOpts = 1u; /* kIOSurfaceLockReadOnly */
        lkr = IOSurfaceLock(surf, lockOpts, NULL);
    }
    void *base = lkr == KERN_SUCCESS ? IOSurfaceGetBaseAddress(surf) : NULL;
    if (!base) {
        if (lkr == KERN_SUCCESS) IOSurfaceUnlock(surf, lockOpts, NULL);
        CFRelease(surf);
        char b[128];
        snprintf(b, sizeof(b), "newBufferWithIOSurface: surface %u could not be locked: no buffer", IOSurfaceGetID(surf));
        pectin_public_log(b);
        return nil;
    }
    PectinV3DBuffer *buf = [[PectinV3DBuffer alloc] init];
    buf->_device = self; buf->_conn = gDev.conn;
    buf->_iosurface = surf; buf->_ioLockOpts = lockOpts;
    buf->_contents = base; buf->_length = sz;
    uint32_t h = 0, va = 0;
    if (gDev.conn && pectin_import(gDev.conn, IOSurfaceGetID(surf), &h, &va) && h && va) {
        buf->_boHandle = h; buf->_gpuVa = va;
    } /* else rv_buf_gpu gives GPU jobs a mirror of the surface's memory */
    return buf;
}
- (id)newTextureWithDescriptor:(id)desc iosurface:(void *)iosurface plane:(NSUInteger)plane slice:(NSUInteger)slice options:(NSUInteger)opts {
    (void)opts;
    return [self newTextureWithDescriptor:desc iosurface:iosurface plane:plane slice:slice];
}
/* Complete macOS 27 CoreAnimation / QuartzCore / SkyLight library, archive & pipeline SPIs */
/* CoreImage hands its stitched kernels over as an MTLStitchedLibraryDescriptor through this
 * generic entry point (newLibraryWithStitchedDescriptor: is not what it calls) */
- (id)newLibraryWithDescriptor:(id)desc error:(NSError **)err { RV_BASE_LIB_IF(newLibraryWithDescriptor:error:, desc, rv_ws_foreign_stitched(desc)); (void)desc; if (err) *err = nil; return [self newDefaultLibrary]; }
- (id)newLibraryWithDescriptorSPI:(id)desc error:(NSError **)err { RV_BASE_LIB_IF(newLibraryWithDescriptorSPI:error:, desc, rv_ws_foreign_stitched(desc)); (void)desc; if (err) *err = nil; return [self newDefaultLibrary]; }
- (void)newLibraryWithDescriptor:(id)desc completionHandler:(void (^)(id, NSError *))handler {
    if (RV_APP_LIBS || rv_ws_foreign_stitched(desc)) { SEL s_ = @selector(newLibraryWithDescriptor:completionHandler:); rv_libasync1_fn f = (rv_libasync1_fn)rv_base_imp(s_); if (f) { f(self, s_, desc, (id)handler); return; } }
    (void)desc; id lib = [self newDefaultLibrary];
    if (handler) pectin_invoke_block2((id)handler, lib, nil);
    if (lib) [lib release];
}
- (void)newLibraryWithSource:(NSString *)src options:(id)opts completionHandler:(void (^)(id, NSError *))handler {
    if (RV_APP_LIBS) { SEL s_ = @selector(newLibraryWithSource:options:completionHandler:); rv_libasync2_fn f = (rv_libasync2_fn)rv_base_imp(s_); if (f) { f(self, s_, src, opts, (id)handler); return; } }
    (void)src; (void)opts; id lib = [self newDefaultLibrary];
    if (handler) pectin_invoke_block2((id)handler, lib, nil);
    if (lib) [lib release];
}
- (void)newLibraryWithStitchedDescriptor:(id)desc completionHandler:(void (^)(id, NSError *))handler {
    if (RV_APP_LIBS || rv_ws_foreign_stitched(desc)) { SEL s_ = @selector(newLibraryWithStitchedDescriptor:completionHandler:); rv_libasync1_fn f = (rv_libasync1_fn)rv_base_imp(s_); if (f) { f(self, s_, desc, (id)handler); return; } }
    (void)desc; id lib = [self newDefaultLibrary];
    if (handler) pectin_invoke_block2((id)handler, lib, nil);
    if (lib) [lib release];
}
- (id)newLibraryWithStitchedDescriptorSPI:(id)desc error:(NSError **)err { RV_BASE_LIB_IF(newLibraryWithStitchedDescriptorSPI:error:, desc, rv_ws_foreign_stitched(desc)); (void)desc; if (err) *err = nil; return [self newDefaultLibrary]; }
/* MetalPerformanceShaders uses newLibraryWithDAG: to link kernels. WindowServer uses the built-in library. */
#define RV_BASE_LIB2(sel_, a_, b_) do { if (RV_APP_LIBS) { \
        id (*f_)(id, SEL, id, const void *, NSError **) = (id (*)(id, SEL, id, const void *, NSError **))rv_base_imp(@selector(sel_)); \
        if (f_) return f_(self, @selector(sel_), a_, (const void *)(b_), err); } } while (0)
- (id)newLibraryWithCIFilters:(id)f imageFilterFunctionInfo:(const void *)i error:(NSError **)err { RV_BASE_LIB2(newLibraryWithCIFilters:imageFilterFunctionInfo:error:, f, i); (void)f; (void)i; if (err) *err = nil; return [self newDefaultLibrary]; }
- (id)newLibraryWithCIFiltersForComputePipeline:(id)f imageFilterFunctionInfo:(const void *)i error:(NSError **)err { (void)f; (void)i; if (err) *err = nil; return [self newDefaultLibrary]; }
- (id)newLibraryWithImageFilterFunctionsSPI:(id)f imageFilterFunctionInfo:(const void *)i error:(NSError **)err { RV_BASE_LIB2(newLibraryWithImageFilterFunctionsSPI:imageFilterFunctionInfo:error:, f, i); (void)f; (void)i; if (err) *err = nil; return [self newDefaultLibrary]; }
- (id)newLibraryWithDAG:(id)d functions:(id)f error:(NSError **)err { RV_BASE_LIB2(newLibraryWithDAG:functions:error:, d, f); (void)d; (void)f; if (err) *err = nil; return [self newDefaultLibrary]; }
- (id)newLibraryWithGraphs:(id)g functions:(id)f error:(NSError **)err { (void)g; (void)f; if (err) *err = nil; return [self newDefaultLibrary]; }
- (id)newLibraryWithGraphsSPI:(id)g functions:(id)f error:(NSError **)err { (void)g; (void)f; if (err) *err = nil; return [self newDefaultLibrary]; }
- (id)newLibraryWithMPSGraphPackageURL:(id)u name:(id)n error:(NSError **)err { RV_BASE_LIB2(newLibraryWithMPSGraphPackageURL:name:error:, u, n); (void)u; (void)n; if (err) *err = nil; return [self newDefaultLibrary]; }
- (id)newBinaryArchiveWithDescriptor:(id)desc error:(NSError **)err {
    (void)desc; if (err) *err = nil;
    PectinV3DBinaryArchive *a = [[PectinV3DBinaryArchive alloc] init];
    a->_device = self;
    return a;
}
- (id)newPipelineLibraryWithFilePath:(NSString *)path error:(NSError **)err {
    (void)path; if (err) *err = nil;
    PectinV3DPipelineLibrary *pl = [[PectinV3DPipelineLibrary alloc] init];
    pl->_device = self;
    return pl;
}
- (id)newDynamicLibrary:(id)lib error:(NSError **)err { (void)lib; if (err) *err = nil; return [self newDefaultLibrary]; }
- (id)newDynamicLibrary:(id)lib computeDescriptor:(id)d error:(NSError **)err { (void)lib; (void)d; if (err) *err = nil; return [self newDefaultLibrary]; }
- (id)newDynamicLibraryWithURL:(id)u error:(NSError **)err { (void)u; if (err) *err = nil; return [self newDefaultLibrary]; }
- (id)newDynamicLibraryWithURL:(id)u options:(NSUInteger)o error:(NSError **)err { (void)u; (void)o; if (err) *err = nil; return [self newDefaultLibrary]; }
- (id)newDynamicLibraryFromURL:(id)u error:(NSError **)err { (void)u; if (err) *err = nil; return [self newDefaultLibrary]; }
- (id)newDynamicLibraryWithDescriptor:(id)d error:(NSError **)err { (void)d; if (err) *err = nil; return [self newDefaultLibrary]; }
- (void)newRenderPipelineStateWithDescriptor:(id)desc options:(NSUInteger)opts completionHandler:(void (^)(id, id, NSError *))handler {
    if (handler && pectin_rv_async_pso(self, desc, (id)handler, 3)) return;
    NSError *err = nil;
    id refl = nil, pso = [self newRenderPipelineStateWithDescriptor:desc options:opts reflection:&refl error:&err];
    if (handler) pectin_invoke_block3((id)handler, pso, refl, err);
    if (pso) [pso release];
}
/* a tile render pipeline (MTLTileRenderPipelineDescriptor). Its tile function is a kernel on
 * the render pass's tile memory, which V3D has no programmable form of: mfcs runs it as a compute
 * kernel with the tile memory in memory - render target n is the colour attachment's texture, bound
 * at texture slot MFCS_TILE_RT_SLOT(n), read and written at the threadgroup's tile - and the render
 * encoder runs it after the draws before -dispatchThreadsPerTile: have landed (rv_tile_dispatch).
 * An explicit imageblock (data kept in tile memory across the pass, for fragment functions too)
 * has no memory between V3D's tile passes and is refused with the reason. */
static id rv_new_tile_pipeline(PectinV3DDevice *dev, id desc, NSError **err) {
    char msg[440], emsg[320];
    msg[0] = emsg[0] = 0;
    id fn = desc ? rv_msg_o(desc, @selector(tileFunction)) : nil;
    NSString *nm = fn && [fn respondsToSelector:@selector(name)] ? [fn name] : nil;
    const char *name = nm ? [nm UTF8String] : NULL;
    struct mfcs_pipeline *mp = NULL;
    if (!fn || !name) {
        snprintf(msg, sizeof(msg), "tile render pipeline: no tile function");
    } else if (!mfcs_init(gDev.conn)) {
        snprintf(msg, sizeof(msg), "tile render pipeline %s: V3D compute back end unavailable", name);
    } else if (pectin_is_cls(fn, "PectinV3DFunction")) {
        /* WindowServer's built-in library: QuartzCore's tile function (tile_*), from its AIR */
        PectinV3DFunction *rf = (PectinV3DFunction *)fn;
        const char *an = rf->_airName ? [rf->_airName UTF8String] : name;
        size_t n = 0;
        const void *bc = an ? rv_qc_air(an, &n) : NULL;
        uint64_t fcSet[2];
        uint8_t fcBytes[128][16];
        if (!an) an = name;
        if (!bc || !n)
            snprintf(msg, sizeof(msg), "tile render pipeline %s: no AIR in " RV_QC_METALLIB, an);
        else if (!rv_ws_air_fc(rf, bc, n, fcSet, fcBytes, emsg, sizeof(emsg)) ||
                 !(mp = mfcs_pipeline_create_raw(bc, n, an, fcSet, (const uint8_t (*)[16])fcBytes, emsg, sizeof(emsg))))
            snprintf(msg, sizeof(msg), "tile render pipeline %s: %s", an, emsg);
    } else {
        id bc = [fn respondsToSelector:@selector(bitcodeData)] ? [fn bitcodeData] : nil;
        const void *bytes = bc ? [bc bytes] : NULL;
        const NSUInteger len = bc ? [bc length] : 0;
        if (!bytes || !len)
            snprintf(msg, sizeof(msg), "tile render pipeline %s: function (%s) has no AIR bitcode", name, object_getClassName(fn));
        else if (!(mp = mfcs_pipeline_create(bytes, len, name, NULL, emsg, sizeof(emsg))))
            snprintf(msg, sizeof(msg), "tile render pipeline %s: %s", name, emsg);
    }
    NSUInteger pf[8] = { 0 };
    const uint32_t rts = mp ? mfcs_pipeline_tile_rt_mask(mp) : 0;
    if (mp && mfcs_pipeline_imageblock_pixel_bytes(mp))
        snprintf(msg, sizeof(msg), "tile render pipeline %s: an explicit imageblock (tile memory kept across the render "
                 "pass) has no equivalent between V3D's tile passes", name);
    else if (mp && (rts >> MFRP_MAX_RTS))
        snprintf(msg, sizeof(msg), "tile render pipeline %s: tile memory render target above %u", name, MFRP_MAX_RTS - 1);
    id cas = mp && !msg[0] ? rv_msg_o(desc, @selector(colorAttachments)) : nil;
    for (unsigned i = 0; mp && !msg[0] && i < MFRP_MAX_RTS; ++i) {
        id ca = cas ? [cas objectAtIndexedSubscript:i] : nil;
        pf[i] = ca ? rv_msg_u(ca, @selector(pixelFormat), 0) : 0;
        if ((rts >> i & 1u) && !pf[i])
            snprintf(msg, sizeof(msg), "tile render pipeline %s: render target %u of its tile memory has no pixel format",
                     name, i);
    }
    if (msg[0]) {
        if (mp) mfcs_pipeline_destroy(mp);
        if (gDev.isWindowServer) rv_ws_air_log("%s", msg);
        pectin_public_log(msg);
        if (err) *err = rv_make_error(2 /* MTLLibraryErrorCompileFailure */, msg);
        return nil;
    }
    PectinV3DComputePipelineState *cs = [[PectinV3DComputePipelineState alloc] init];
    cs->_device = dev;
    cs->_fnName = [nm retain];
    cs->_mfcs = mp;
    PectinV3DRenderPipelineState *pso = [[PectinV3DRenderPipelineState alloc] init];
    pso->_device = dev;
    id lbl = rv_msg_o(desc, @selector(label));
    if (lbl) pso->_label = [lbl retain];
    pso->_fragName = [nm retain];
    pso->_rvTileCs = cs;
    pso->_rvTileRts = rts;
    for (unsigned i = 0; i < 8; ++i) pso->_rvTilePf[i] = pf[i];
    pso->_rvTileTgMatch = rv_msg_u(desc, @selector(threadgroupSizeMatchesTileSize), 0) ? YES : NO;
    if (gDev.isWindowServer)
        rv_ws_air_log("tile pipeline %s from %s AIR (render targets 0x%x, max_t=%u)", name,
                      pectin_is_cls(fn, "PectinV3DFunction") ? "QuartzCore" : "its", rts, mfcs_pipeline_max_threads(mp));
    return pso;
}
- (id)newRenderPipelineStateWithTileDescriptor:(id)desc error:(NSError **)err {
    return [self newRenderPipelineStateWithTileDescriptor:desc options:0 reflection:NULL error:err];
}
- (id)newRenderPipelineStateWithTileDescriptor:(id)desc options:(NSUInteger)opts reflection:(id *)refl error:(NSError **)err {
    if (refl) *refl = nil;
    if (err) *err = nil;
    if (rv_archive_miss(desc, opts, err)) return nil;
    return rv_new_tile_pipeline(self, desc, err);
}
- (void)newRenderPipelineStateWithTileDescriptor:(id)desc completionHandler:(void (^)(id, NSError *))handler {
    NSError *err = nil;
    id pso = [self newRenderPipelineStateWithTileDescriptor:desc options:0 reflection:NULL error:&err];
    if (handler) pectin_invoke_block2((id)handler, pso, err);
    if (pso) [pso release];
}
- (void)newRenderPipelineStateWithTileDescriptor:(id)desc options:(NSUInteger)opts completionHandler:(void (^)(id, id, NSError *))handler {
    NSError *err = nil;
    id pso = [self newRenderPipelineStateWithTileDescriptor:desc options:opts reflection:NULL error:&err];
    if (handler) {
        pectin_invoke_block3((id)handler, pso, nil, err);
    }
    if (pso) [pso release];
}
/* V3D lacks mesh shading. Report the unsupported descriptor before looking for vertex AIR. */
- (id)rvMeshRefusal:(id)desc error:(NSError **)err {
    id mf = rv_msg_o(desc, @selector(meshFunction)), of = rv_msg_o(desc, @selector(objectFunction));
    NSString *mn = mf ? rv_msg_o(mf, @selector(name)) : nil, *on = of ? rv_msg_o(of, @selector(name)) : nil;
    char msg[300];
    snprintf(msg, sizeof(msg), "render pipeline (object %s, mesh %s): mesh render pipelines are not supported on V3D",
             on ? [on UTF8String] : "-", mn ? [mn UTF8String] : "-");
    static int sLogs = 0;
    if (sLogs < 20) { ++sLogs; pectin_public_log(msg); }
    if (err) *err = rv_make_error(2 /* MTLLibraryErrorCompileFailure */, msg);
    return nil;
}
- (id)newRenderPipelineStateWithMeshDescriptor:(id)desc error:(NSError **)err {
    if (!gDev.isWindowServer) return [self rvMeshRefusal:desc error:err];
    return [self newRenderPipelineStateWithDescriptor:desc error:err];
}
- (id)newRenderPipelineStateWithMeshDescriptor:(id)desc options:(NSUInteger)opts reflection:(id *)refl error:(NSError **)err {
    (void)opts; if (refl) *refl = nil;
    if (!gDev.isWindowServer) return [self rvMeshRefusal:desc error:err];
    return [self newRenderPipelineStateWithDescriptor:desc error:err];
}
- (id)newRenderPipelineWithDescriptor:(id)desc vertexVariant:(void *)vv fragmentVariant:(void *)fv errorMessage:(id *)em {
    (void)vv; (void)fv; if (em) *em = nil; return [self newRenderPipelineStateWithDescriptor:desc error:NULL];
}
- (id)newRenderPipelineWithTileDescriptor:(id)desc tileVariant:(void *)tv errorMessage:(id *)em {
    (void)tv;
    NSError *e = nil;
    id pso = [self newRenderPipelineStateWithTileDescriptor:desc options:0 reflection:NULL error:&e];
    if (em) *em = pso || !e ? nil : rv_msg_o(e, @selector(localizedDescription));
    return pso;
}
static id pectin_cs_desc_fn(id desc) {
    /* keep the kernel's name (QuartzCore builds compute pipelines from descriptors) */
    if (desc && [desc respondsToSelector:@selector(computeFunction)]) return [desc performSelector:@selector(computeFunction)];
    return nil;
}
/* Dynamic libraries a pipeline descriptor brings (preloadedLibraries / insertLibraries, or a render
 * stage's): the device has none (supportsDynamicLibraries NO), so a function that calls into one
 * cannot be translated - refused with the reason. NULL: none. */
static const char *rv_desc_dylibs(id desc, SEL which, const char *what, char *why, size_t whyLen) {
    NSArray *libs = [desc respondsToSelector:which] ? rv_msg_o(desc, which) : nil;
    if (![libs count]) return NULL;
    snprintf(why, whyLen, "%s: %lu dynamic librar%s (supportsDynamicLibraries is NO on V3D)", what,
             (unsigned long)[libs count], [libs count] == 1 ? "y" : "ies");
    return why;
}
/* What a compute pipeline descriptor asks for beyond its function that V3D does not do: NULL,
 * else the reason (stage input attributes - a kernel's [[stage_in]] fetched through
 * stageInputDescriptor; mfcs has no vertex fetch for compute. dynamic libraries.) Read and
 * honoured elsewhere: label, maxTotalThreadsPerThreadgroup, linkedFunctions (rv_new_air_compute_pipeline),
 * binaryArchives (rv_archive_miss).
 * Hints that change nothing here: threadGroupSizeIsMultipleOfThreadExecutionWidth,
 * requiredThreadsPerThreadgroup (Apple keeps maxTotalThreadsPerThreadgroup), buffers' mutability,
 * shaderValidation, supportIndirectCommandBuffers (the pipeline answers NO: no
 * indirect command buffers), supportAddingBinaryFunctions / maxCallStackDepth (no function pointers). */
static const char *rv_cs_desc_refusal(id desc) {
    static char why[160];
    if (rv_desc_dylibs(desc, @selector(preloadedLibraries), "compute pipeline: preloadedLibraries", why, sizeof(why)) ||
        rv_desc_dylibs(desc, @selector(insertLibraries), "compute pipeline: insertLibraries", why, sizeof(why)))
        return why;
    id sid = rv_msg_o(desc, @selector(stageInputDescriptor));
    id attrs = rv_msg_o(sid, @selector(attributes));
    for (NSUInteger i = 0; attrs && i < 31; ++i) {
        id a = [attrs objectAtIndexedSubscript:i];
        if (a && rv_msg_u(a, @selector(format), 0)) {
            snprintf(why, sizeof(why), "compute pipeline: stageInputDescriptor attribute %lu ([[stage_in]] kernel input "
                     "fetched from buffers) is not supported", (unsigned long)i);
            return why;
        }
    }
    return NULL;
}
- (id)rvNewCSWithDescriptor:(id)desc error:(NSError **)err {
    const char *why = rv_cs_desc_refusal(desc);
    if (why) {
        if (err) *err = rv_make_error(2, why);
        return nil;
    }
    id fn = pectin_cs_desc_fn(desc);
    if (fn && !pectin_is_cls(fn, "PectinV3DFunction")) return rv_new_air_compute_pipeline(self, fn, desc, err);
    return [self newComputePipelineStateWithFunction:fn error:err];
}
- (id)newComputePipelineStateWithDescriptor:(id)desc error:(NSError **)err {
    return [self rvNewCSWithDescriptor:desc error:err];
}
- (id)newComputePipelineStateWithDescriptor:(id)desc options:(NSUInteger)opts reflection:(id *)refl error:(NSError **)err {
    id pso = rv_archive_miss(desc, opts, err) ? nil : [self rvNewCSWithDescriptor:desc error:err];
    if (refl) *refl = pso ? reflect_compute_pipeline(pectin_cs_desc_fn(desc), opts, rv_opencl(desc)) : nil;
    return pso;
}
- (void)newComputePipelineStateWithDescriptor:(id)desc completionHandler:(void (^)(id, NSError *))handler {
    NSError *err = nil;
    id pso = [self rvNewCSWithDescriptor:desc error:&err];
    if (handler) pectin_invoke_block2((id)handler, pso, err);
    if (pso) [pso release];
}
- (void)newComputePipelineStateWithDescriptor:(id)desc options:(NSUInteger)opts completionHandler:(void (^)(id, id, NSError *))handler {
    NSError *err = nil;
    id refl = nil, pso = [self newComputePipelineStateWithDescriptor:desc options:opts reflection:&refl error:&err];
    if (handler) pectin_invoke_block3((id)handler, pso, refl, err);
    if (pso) [pso release];
}
- (void)newComputePipelineStateWithFunction:(id)fn completionHandler:(void (^)(id, NSError *))handler {
    NSError *err = nil;
    id pso = [self newComputePipelineStateWithFunction:fn error:&err];
    if (handler) pectin_invoke_block2((id)handler, pso, err);
    if (pso) [pso release];
}
- (void)newComputePipelineStateWithFunction:(id)fn options:(NSUInteger)opts completionHandler:(void (^)(id, id, NSError *))handler {
    NSError *err = nil;
    id refl = nil, pso = [self newComputePipelineStateWithFunction:fn options:opts reflection:&refl error:&err];
    if (handler) pectin_invoke_block3((id)handler, pso, refl, err);
    if (pso) [pso release];
}
- (id)newComputePipelineWithDescriptor:(id)desc variant:(void *)v errorMessage:(id *)em {
    (void)desc; (void)v; if (em) *em = nil; return [self newComputePipelineStateWithFunction:nil error:NULL];
}
- (id)newArgumentEncoderWithArguments:(id)args {
    (void)args;
    PectinV3DArgumentEncoder *ae = [[PectinV3DArgumentEncoder alloc] init];
    ae->_device = self;
    return ae;
}
- (id)newArgumentEncoderWithBufferBinding:(id)binding {
    id type = [binding respondsToSelector:@selector(bufferStructType)] ? [binding bufferStructType] : nil;
    if (!type) return nil;
    PectinV3DArgumentEncoder *ae = [self newArgumentEncoderWithArguments:nil];
    ae->_type = [type retain];
    ae->_size = [binding bufferDataSize];
    ae->_align = [binding bufferAlignment];
    return ae;
}
/* -[MTLFunction newArgumentEncoderWithBufferIndex:] of Apple's functions needs their reflection from a Metal
 * back-end compiler, which V3D has not (PectinV3DCompiler), and stops the application without it. For functions
 * of this device it comes from their AIR, as for pipelines. */
typedef id (*rv_function_encoder_fn)(id, SEL, NSUInteger, id *, id);
static rv_function_encoder_fn rv_function_encoder;
static id rv_new_function_encoder(id fn, SEL cmd, NSUInteger index, id *reflection, id archives) {
    if ([[fn device] isKindOfClass:[PectinV3DDevice class]]) {
        id list = [objc_getClass("NSMutableArray") array];
        reflect_function(fn, nil, list, 0);
        for (NSUInteger i = 0; i < [list count]; ++i) {
            id binding = [list objectAtIndexedSubscript:i];
            if ([binding type] || [binding index] != index || ![binding bufferStructType]) continue;
            if (reflection) *reflection = [[binding retain] autorelease];
            return [[fn device] newArgumentEncoderWithBufferBinding:binding];
        }
    }
    return rv_function_encoder(fn, cmd, index, reflection, archives);
}
/* -[MTLFunction reflectionWithOptions:], for the same reason */
typedef id (*rv_function_reflection_fn)(id, SEL, NSUInteger);
static rv_function_reflection_fn rv_function_reflection;
static id rv_reflect_function(id fn, SEL cmd, NSUInteger options) {
    id reflection = (options & RV_STITCHING_REFLECTION) || ![[fn device] isKindOfClass:[PectinV3DDevice class]]
        ? nil : reflect_arguments(fn);
    return reflection ? reflection : rv_function_reflection(fn, cmd, options);
}
+ (void)initialize {
    if (self != [PectinV3DDevice class]) return;
    void *m = class_getInstanceMethod(objc_getClass("_MTLFunction"), @selector(newArgumentEncoderWithBufferIndex:reflection:binaryArchives:));
    if (m) rv_function_encoder = (rv_function_encoder_fn)method_setImplementation(m, (void *)rv_new_function_encoder);
    m = class_getInstanceMethod(objc_getClass("_MTLFunction"), @selector(reflectionWithOptions:));
    if (m) rv_function_reflection = (rv_function_reflection_fn)method_setImplementation(m, (void *)rv_reflect_function);
}
- (id)newFunctionWithIR:(void *)ir { (void)ir; return [[self newDefaultLibrary] newFunctionWithName:nil]; }
@end

// On a Pi: decodes a film as the plug-in does and compares every picture that
// the camera processor converted with what sand.c makes of the same frame.
//   converted film.mov [pictures]
#import <AVFoundation/AVFoundation.h>
#include <IOSurface/IOSurfaceRef.h>
#include <pthread.h>
#include <time.h>
#include "sand.h"
#include "../../drivers/video/hevcfe.h"
#define mhk_create kernel_create
#define mhk_convert kernel_convert
#define mhk_open kernel_open
#include "../../media/hevc/src/kern_v3d.c"
#undef mhk_create
#undef mhk_convert
#undef mhk_open
#include "../../media/hevc/src/engine.h"

static struct mhk_buffer frames[MH_MAX_FRAMES * 2 + MH_MAX_BITSTREAMS * 2];
static struct mh_open now;
static struct hfe_sizes sizes;
static pthread_mutex_t comparing = PTHREAD_MUTEX_INITIALIZER;    // two conversions can end at once
static unsigned long compared, different, refused;
static double call_ms, thread_ms, cpu_ms;

static double ms(clockid_t c) { return (double)clock_gettime_nsec_np(c) / 1e6; }
// The plug-in never maps the frames. Here the CPU has to read them too.
bool mhk_create(const struct mhk *k, size_t bytes, bool map, struct mhk_buffer *b) {
    (void)map;
    if (!kernel_create(k, bytes, true, b)) return false;
    for (size_t i = 0; i < sizeof frames / sizeof *frames; i++) if (!frames[i].handle || frames[i].handle == b->handle) { frames[i] = *b; return true; }
    memmove(frames, frames + 1, sizeof frames - sizeof *frames);
    frames[sizeof frames / sizeof *frames - 1] = *b;
    return true;
}
bool mhk_open(const struct mhk *k, const struct mh_open *open, uint32_t *session) {
    now = *open;
    return !hfe_sizes(open->width, open->height, open->depth, &sizes) && kernel_open(k, open, session);
}
static void compare(const struct mhk *k, const struct mh_convert *c) {
    const struct mhk_buffer *f = 0;
    for (size_t i = 0; i < sizeof frames / sizeof *frames; i++) if (frames[i].handle == now.frame_bo[c->frame]) f = &frames[i];
    if (!f || !mhk_sync(k, f)) { puts("no frame to compare with"); exit(1); }
    const struct sand_picture p = {.base = f->map, .bytes = sizes.output, .pitch = sizes.luma_pitch, .chroma = sizes.chroma_offset,
        .depth = now.depth, .x = c->x, .y = c->y, .width = c->width, .height = c->height};
    const size_t line = c->width * (now.depth == 8 ? 1 : 2);
    uint8_t *mine = malloc(line * c->height * 3 / 2);
    const struct sand_planes o = {{mine, mine + line * c->height}, {line, line}};
    const double before = ms(CLOCK_THREAD_CPUTIME_ID);
    if (!sand_convert(&p, &o, 0, c->height)) { puts("sand.c refused the frame"); exit(1); }
    cpu_ms += ms(CLOCK_THREAD_CPUTIME_ID) - before;
    IOSurfaceRef memory = IOSurfaceLookup(c->surface);
    CVPixelBufferRef made = 0;
    if (!memory || CVPixelBufferCreateWithIOSurface(0, memory, 0, &made)) { puts("no picture to compare with"); exit(1); }
    CVPixelBufferLockBaseAddress(made, kCVPixelBufferLock_ReadOnly);
    bool same = true;
    for (int plane = 0; plane < 2 && same; plane++) for (uint32_t y = 0; y < c->height >> plane && same; y++) {
        const uint8_t *a = o.plane[plane] + y * line;
        const uint8_t *b = (const uint8_t *)CVPixelBufferGetBaseAddressOfPlane(made, plane) + y * CVPixelBufferGetBytesPerRowOfPlane(made, plane);
        if (!memcmp(a, b, line)) continue;
        same = false;
        size_t x = 0;
        while (a[x] == b[x]) x++;
        if (different < 10) printf("picture %lu differs: plane %d, row %u, byte %zu is %02x instead of %02x\n", compared, plane, y, x, b[x], a[x]);
    }
    CVPixelBufferUnlockBaseAddress(made, kCVPixelBufferLock_ReadOnly);
    CFRelease(made);
    CFRelease(memory);
    free(mine);
    compared++;
    different += !same;
}
enum mhk_result mhk_convert(const struct mhk *k, const struct mh_convert *c) {
    const double wall = ms(CLOCK_UPTIME_RAW), cpu = ms(CLOCK_THREAD_CPUTIME_ID);
    const enum mhk_result r = kernel_convert(k, c);
    const double call = ms(CLOCK_UPTIME_RAW) - wall, thread = ms(CLOCK_THREAD_CPUTIME_ID) - cpu;
    pthread_mutex_lock(&comparing);
    if (r == MHK_OK) {
        call_ms += call;
        thread_ms += thread;
        compare(k, c);
    } else { printf("the kernel refused a conversion of %ux%u\n", c->width, c->height); refused++; }
    pthread_mutex_unlock(&comparing);
    return r;
}

static void *make(void *context, const struct mhe_info *i, struct mhe_surface *s) {
    (void)context;
    CVPixelBufferRef b = 0;
    const OSType f = i->depth == 8 ? kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange : kCVPixelFormatType_420YpCbCr10BiPlanarVideoRange;
    if (CVPixelBufferCreate(0, i->width, i->height, f, (__bridge CFDictionaryRef)@{(id)kCVPixelBufferIOSurfacePropertiesKey: @{}}, &b)) return 0;
    IOSurfaceRef memory = CVPixelBufferGetIOSurface(b);
    CVPixelBufferLockBaseAddress(b, 0);
    s->id = IOSurfaceGetID(memory);
    for (int p = 0; p < 2; p++) {
        s->offset[p] = (uint32_t)((uint8_t *)CVPixelBufferGetBaseAddressOfPlane(b, p) - (uint8_t *)IOSurfaceGetBaseAddress(memory));
        s->stride[p] = (uint32_t)CVPixelBufferGetBytesPerRowOfPlane(b, p);
        // Old contents that are still in the CPU's caches must not come back.
        memset(CVPixelBufferGetBaseAddressOfPlane(b, p), 0xa5, s->stride[p] * CVPixelBufferGetHeightOfPlane(b, p));
    }
    CVPixelBufferUnlockBaseAddress(b, 0);
    return b;
}
static void drop(void *p) { CFRelease(p); }
static void emit(void *context, void *token, enum mhe_status status, void *taken, bool asynchronous) {
    (void)context; (void)token; (void)asynchronous;
    if (status > MHE_LEADING) printf("a sample ended with status %d\n", (int)status);
    if (taken) CFRelease(taken);
}
static void *software_open(void *context, const struct kept *first) { (void)context; (void)first; return 0; }
static void note(const char *what, int value) { printf("decoder: %s %d\n", what, value); }

int main(int count, char **arguments) { @autoreleasepool {
    if (count < 2) { puts("converted film.mov [pictures]"); return 2; }
    const unsigned long limit = count > 2 ? strtoul(arguments[2], 0, 10) : 300;
    AVURLAsset *film = [AVURLAsset assetWithURL:[NSURL fileURLWithPath:@(arguments[1])]];
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
    AVAssetTrack *track = [film tracksWithMediaType:AVMediaTypeVideo].firstObject;
#pragma clang diagnostic pop
    CMFormatDescriptionRef format = (__bridge CMFormatDescriptionRef)track.formatDescriptions.firstObject;
    NSDictionary *atoms = format ? (__bridge NSDictionary *)CMFormatDescriptionGetExtension(format, kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms) : nil;
    NSData *sets = atoms[@"hvcC"];
    if (![sets isKindOfClass:NSData.class]) { puts("no HEVC in that film"); return 2; }
    const struct mhe_client client = {.make = make, .drop = drop, .emit = emit, .software_open = software_open, .note = note};
    struct mhe *e = 0;
    const enum mhe_status opened = mhe_create(sets.bytes, sets.length, &client, &e);
    if (opened) { printf("the decoder refused the film: %d\n", (int)opened); return 1; }
    AVAssetReader *reader = [AVAssetReader assetReaderWithAsset:film error:0];
    AVAssetReaderTrackOutput *samples = [AVAssetReaderTrackOutput assetReaderTrackOutputWithTrack:track outputSettings:nil];
    [reader addOutput:samples];
    if (![reader startReading]) { puts("cannot read the film"); return 2; }
    const double began = ms(CLOCK_UPTIME_RAW);
    unsigned long given = 0;
    for (CMSampleBufferRef s; given < limit && (s = [samples copyNextSampleBuffer]); CFRelease(s)) {
        CMBlockBufferRef b = CMSampleBufferGetDataBuffer(s);
        if (!b) continue;
        const size_t size = CMBlockBufferGetDataLength(b);
        void *data = malloc(size);
        if (!CMBlockBufferCopyDataBytes(b, 0, size, data) && !mhe_decode(e, data, size, 0, MHE_NO_TIME, MHE_ASYNCHRONOUS)) given++;
        free(data);
    }
    mhe_finish(e);
    const double took = ms(CLOCK_UPTIME_RAW) - began;
    mhe_destroy(e);
    printf("%lu samples, %lu pictures compared, %lu different, %lu refused\n", given, compared, different, refused);
    if (!compared) return 1;
    printf("per picture: %.2f ms for the call, of which %.2f ms on the CPU. sand.c needs %.2f ms on the CPU. All of it: %.2f ms\n",
        call_ms / compared, thread_ms / compared, cpu_ms / compared, took / compared);
    return different || refused;
} }

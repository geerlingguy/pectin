/* rx_scanout.h - the RX 580's HDMI shows WindowServer's desktop straight from VRAM (step 4)
 *
 * With /private/tmp/pectin_ws_rx_scanout (on top of pectin_ws_rx and pectin_ws_rx_air), WindowServer's Metal
 * plug-in converts each finished desktop picture (an RGBA16F "CA Framebuffer") from the card's VRAM copy into one
 * of three BGRA scanout buffers in VRAM (polaris_rx.inc rx_scanout), and the mirror
 * (tools/graphics/amdgpu `desktop --scanout`, root) points the card's display at it at the next vertical blank.
 * No pixel crosses PCIe; the Pi's own display is left as it was (frozen) while this runs.
 *
 * Two small shared files, one per writer, all little-endian:
 *   RV_RXS_PATH      written by WindowServer: the buffers and a ring of finished frames.
 *   RV_RXS_ACK_PATH  written by the mirror: which frame the display has taken, and a heartbeat.
 * Frame N goes into buffer N % RV_RXS_BUFFERS. WindowServer writes it only once the mirror has taken frame N - 2
 * or later (so the buffer holds neither the picture on screen nor one waiting for vertical blank), and only while
 * the mirror's heartbeat is fresh; otherwise the Pi's display path runs as before. A frame is ready when the
 * card's ring has passed its fence (the accelerator's WAIT, selector 2). */
#ifndef PECTIN_RX_SCANOUT_H
#define PECTIN_RX_SCANOUT_H
#include <stdint.h>

#define RV_RXS_PATH "/private/tmp/pectin_rx_scanout"
#define RV_RXS_ACK_PATH "/private/tmp/pectin_rx_scanout_ack"
#define RV_RXS_MAGIC 0x53585250u     /* "PRXS" */
#define RV_RXS_ACK_MAGIC 0x4b585250u /* "PRXK" */
#define RV_RXS_VERSION 1u
#define RV_RXS_BUFFERS 3u
#define RV_RXS_RING 16u
#define RV_RXS_FILE_BYTES 4096u
/* a mirror heartbeat older than this (mach_absolute_time ticks, the Pi 5's 54 MHz timebase: 250 ms): nobody
 * shows the card's frames, the Pi's display path runs */
#define RV_RXS_BEAT_TICKS 13500000ull

typedef struct {
    uint64_t seq;     /* frame number, 1, 2, 3...; 0 while being written */
    uint32_t index;   /* scanout buffer */
    uint32_t fence;   /* the card's ring fence after the conversion (0: already done) */
} RvRxsFrame;

typedef struct {
    uint32_t magic, version;
    uint64_t generation;   /* changes whenever WindowServer starts over (new buffers) */
    int32_t pid;           /* WindowServer */
    uint32_t active;       /* 0: stopped, the mirror goes back to copying the Pi's display */
    uint32_t width, height, pitch, format; /* format: 0 = BGRA8 (ARGB8888 for the display) */
    uint64_t mc[RV_RXS_BUFFERS]; /* the buffers' MC addresses (256-byte aligned) */
    uint64_t head;         /* seq of the newest complete frame */
    uint64_t reserved[4];
    RvRxsFrame ring[RV_RXS_RING];
} RvRxsFile;

typedef struct {
    uint32_t magic, version;
    uint64_t generation;   /* the WindowServer generation the fields below follow (0: none yet) */
    uint64_t taken;        /* the newest frame whose flip the display has latched */
    uint64_t beat;         /* mach_absolute_time() at the mirror's last poll */
    uint64_t reserved[4];
} RvRxsAck;

_Static_assert(sizeof(RvRxsFile) <= RV_RXS_FILE_BYTES, "rx scanout file layout too large");
_Static_assert(sizeof(RvRxsAck) <= RV_RXS_FILE_BYTES, "rx scanout ack layout too large");
#endif

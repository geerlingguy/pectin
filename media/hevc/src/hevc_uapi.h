// Interface contract between the Metal plug-in (client) and the kernel HEVC service.
// Selectors on the existing IOAccelV3DUserClient. Plain C11/C++, arm64 LE.
#ifndef PECTIN_HEVC_UAPI_H
#define PECTIN_HEVC_UAPI_H
#include <stdint.h>
#ifdef __cplusplus
#define MH_ASSERT static_assert
extern "C" {
#else
#define MH_ASSERT _Static_assert
#endif
enum {
    MH_VERSION = 3,
    MH_SEL_QUERY = 32,   // in: -                    out: struct mh_caps
    MH_SEL_OPEN = 33,    // in: struct mh_open       out: scalar[0] session id
    MH_SEL_SUBMIT = 34,  // in: struct mh_job + fifo out: scalar[0] serial
    MH_SEL_WAIT = 35,    // in: scalar session, serial, timeout_us  out: scalar[0] state, [1] us
    MH_SEL_CLOSE = 36,   // in: scalar session
    MH_SEL_CONVERT = 38, // in: struct mh_convert    out: scalar[0] us in the camera processor. Returns when done.
    MH_MAX_FRAMES = 20, MH_MAX_BITSTREAMS = 4, MH_MAX_REFS = 16,
    MH_MAX_CONVERSIONS = 2,      // calls at once per session. The hardware takes them one by one, in order of arrival.
    MH_MAX_FIFO = 8192,          // entries. Larger pictures are refused.
    MH_BITSTREAM_BASE = 0x10000  // base the client's FIFO positions assume
};
enum mh_state { MH_PENDING = 0, MH_DONE = 1, MH_ERROR = 2, MH_TIMEOUT = 3, MH_DEAD = 4 };
struct mh_caps {
    uint32_t version;
    uint32_t available;          // 1 only when a decode can be accepted now. 0 after quarantine.
    uint32_t max_width, max_height, max_luma, max_depth;
    uint32_t max_sessions, reserved;
};
// Frames and bitstream buffers are V3D BOs that this same client created with
// CREATE_BO. The kernel checks owner and size, pins them and holds them until
// CLOSE and the end of the last job. Scratch, motion vectors, the FIFO copy and
// page tables are kernel memory that is never mapped into a client.
struct mh_open {
    uint32_t version, width, height, depth;      // coded size, depth 8 or 10
    uint32_t frames, bitstreams;                 // counts in use below
    uint32_t frame_bo[MH_MAX_FRAMES];
    uint32_t bitstream_bo[MH_MAX_BITSTREAMS];
};
// Same facts as struct hfe_picture, without any address or register value.
struct mh_job {
    uint32_t version, session;
    uint32_t bitstream, bitstream_bytes;         // index into bitstream_bo, bytes used
    uint32_t fifo_entries;                       // uint64_t entries follow this struct
    int32_t poc;
    uint32_t config2, segments;
    uint32_t ref_long;                           // bit per reference
    uint8_t frame, write_motion, has_collocated, collocated;
    uint8_t ref_count, log2_ctb, reserved[2];
    uint8_t ref_frame[MH_MAX_REFS];
    int32_t ref_poc[MH_MAX_REFS];
};
// The visible part of a finished frame goes to an IOSurface as two linear planes,
// luma and interleaved chroma: 420v for 8 bits, x420 (high bits of 16) for 10.
// The caller must not submit a job that writes the frame, or touch the surface,
// before this returns. One call more than MH_MAX_CONVERSIONS is busy.
struct mh_convert {
    uint32_t version, session;
    uint32_t frame, surface;                     // surface is its global id
    uint32_t x, y, width, height;                // all even, at least 16x16
    uint32_t offset[2], stride[2];               // bytes in the surface's memory, multiples of 16
};
MH_ASSERT(sizeof(struct mh_caps) == 32, "caps layout");
MH_ASSERT(sizeof(struct mh_open) == 120, "open layout");
MH_ASSERT(sizeof(struct mh_job) == 124, "job layout");
MH_ASSERT(sizeof(struct mh_convert) == 48, "convert layout");
#ifdef __cplusplus
}
#endif
#endif

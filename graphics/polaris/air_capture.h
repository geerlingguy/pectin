/* air_capture.h - one WindowServer AIR draw (a QuartzCore render pipeline drawn by mfrp on the V3D), for
 * replaying on the RX 580 (graphics/polaris/air_polaris.c: polaris-metal-test --air-replay DIR).
 *
 * PectinMetal (graphics/metal/device.m) writes /private/tmp/air_cap/draw-NNNNN.bin while
 * /private/tmp/pectin_ws_aircap holds "COUNT [STRIDE]": the next COUNT AIR draws (every STRIDE-th) into
 * targets of the formats air_polaris takes. Each capture ends the open pass and waits for the V3D before
 * and after its draw (WindowServer slows down while capturing); the flag file is removed when COUNT
 * draws are written.
 *
 * File: struct aircap_head, then the vertex and fragment functions' AIR (vs_bc_bytes, fs_bc_bytes), the
 * vertex then fragment buffers (vs_buf_bytes[i], fs_buf_bytes[i] each, slots in order; a binding's bytes
 * from its offset), the index list (index_bytes, from the draw's first index), the fragment textures
 * (tex_bytes[t] from pixel 0, 0; fs_tex[t] describes them as stored: offset 0, level offsets relative),
 * then the destination rectangle rect before and after the draw (rows of (x1 - x0) * dst_bpp bytes).
 * The structs are PectinMetal's (graphics/compiler/mfcs.h) as bytes, pointers zeroed: writer and reader
 * are both arm64 builds of the same headers (the sizes are checked). */
#ifndef PECTIN_AIR_CAPTURE_H
#define PECTIN_AIR_CAPTURE_H

#include <stdint.h>
#include "../compiler/mfcs.h"

#define AIRCAP_MAGIC 0x50414341u /* "ACAP" */
#define AIRCAP_VERSION 1u

struct aircap_head {
   uint32_t magic, version, seq, head_bytes;
   uint32_t desc_bytes, state_bytes, draw_bytes, tex_bytes_each;   /* sizeof checks */
   char vs_name[96], fs_name[96], spec[96];
   uint32_t vs_bc_bytes, fs_bc_bytes;
   uint8_t has_vc, has_fc, pad0[2];
   struct mfrp_pipeline_desc desc;   /* pointers zeroed */
   struct mfcs_constants vc, fc;
   struct mfrp_draw_state state;     /* pipeline and binding memory zeroed; fs.textures as stored; samplers kept */
   struct mfrp_draw draw;            /* index binding zeroed */
   uint32_t vs_buf_bytes[MFCS_MAX_BUFFERS], fs_buf_bytes[MFCS_MAX_BUFFERS];
   uint32_t vs_buf_size[MFCS_MAX_BUFFERS], fs_buf_size[MFCS_MAX_BUFFERS];   /* the binding's size (may be more) */
   uint32_t index_bytes;
   uint32_t tex_bytes[MFCS_MAX_TEXTURES];
   uint32_t dst_format, dst_width, dst_height, dst_bpp;
   int32_t rect[4];                  /* x0, y0, x1, y1 of the stored destination rectangle */
   uint32_t pad1[4];
};

#endif

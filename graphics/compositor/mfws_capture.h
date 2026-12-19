/* mfws_capture.h - one WindowServer draw as V3D drew it, for replaying elsewhere (the RX 580 compositor
 * kernels: polaris-metal-test --replay).
 *
 * mfws.c writes /private/tmp/mfws_cap/draw-NNNNN.bin while /private/tmp/pectin_ws_capture holds "COUNT
 * [STRIDE]": the next COUNT draws (every STRIDE-th) the GPU path takes. Each capture flushes and waits
 * for the V3D before and after its draw, so WindowServer slows down while capturing. When COUNT draws are
 * written the flag file is ignored until it changes (touch or rewrite it to capture again; rm is fine too).
 *
 * File: struct mfws_cap_head, then param_bytes of draw parameters (mfws's struct draw_params, the texture
 * pitches and plane offsets rewritten for the textures as stored here), 3 * ntri vertices of
 * MFWS_CAP_VERTEX_FLOATS floats (x, y in destination pixels, u0, v0, u1, v1, r, g, b, a), the used
 * textures' bytes (tex[t].bytes each; plane 1, if any, at tex[t].plane1_off), then the destination
 * rectangle rect before the draw and after it (rows of (x1 - x0) * dst_bpp bytes, packed). */
#ifndef PECTIN_MFWS_CAPTURE_H
#define PECTIN_MFWS_CAPTURE_H

#include <stdint.h>

#define MFWS_CAP_MAGIC 0x5043464du /* "MFCP" */
#define MFWS_CAP_VERSION 1u
#define MFWS_CAP_VERTEX_FLOATS 10

struct mfws_cap_tex {
   int32_t used, fmt, width, height, pitch;
   uint32_t bytes, plane1_off, plane1_pitch;
};

struct mfws_cap_head {
   uint32_t magic, version;
   uint64_t key;         /* the V3D pipeline key (mfws_key.h), with colour program, unbounded and tiled bits */
   int32_t op, blend;    /* MFWS_OP_*, MFWS_BLEND_* as drawn */
   int32_t write_mask;   /* Metal R 8, G 4, B 2, A 1 (15 = all) */
   int32_t dst_fmt, dst_width, dst_height, dst_bpp;
   int32_t rect[4];      /* stored destination rectangle x0, y0, x1, y1 (the draw's clip) */
   int32_t scissor[4];   /* what V3D was told to touch (inside rect) */
   uint32_t ntri, param_bytes;
   struct mfws_cap_tex tex[2];
   uint32_t seq;         /* capture number */
   uint32_t pad[3];
};

#endif

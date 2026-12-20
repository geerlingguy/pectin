/* mfws.h - GPU back end for the Metal stand-in's WindowServer compositor
 * (graphics/metal/device.m, _rvDraw).
 *
 * The stand-in decodes every WindowServer draw itself (pipeline class,
 * vertices in window pixels, textures, blend state, clip) and rasterises it
 * on the CPU. mfws takes the same decoded draw and runs it on the V3D
 * instead: draws to one target are batched into one binning/render job,
 * which is submitted when the target changes, when a draw has to go to the
 * CPU, or at the end of the render encoder.
 *
 * Header kept free of system includes beyond <stdint.h>: it is included by
 * the stand-in, which builds with -nostdinc and its own minimal headers. */
#ifndef MFWS_H
#define MFWS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Fragment kinds; the values equal the stand-in's RV_FS_*. Shorthands for
 * the stage model below (mfws_draw.fs != 0 selects them). */
enum {
   MFWS_FS_COLOR = 1,         /* vertex colour */
   MFWS_FS_TEX = 2,           /* texture0 * colour */
   MFWS_FS_TEX_ALPHA = 3,     /* texture0.a (broadcast) * colour */
   MFWS_FS_TEX_MASK = 4,      /* texture0 * texture1.a * colour */
   MFWS_FS_SHADOW_ALPHA = 5,  /* (0, 0, 0, texture0.a) */
};

/* Stage model (QuartzCore texture stages, the stand-in's RV_FS_QC):
 *   COLOR   colour
 *   IMG     in0 * colour
 *   MUA     in0 * colour * in1.a
 *   M1A     in0 * colour * (1 - in1.a)
 *   SHADOW  (0, 0, 0, in0.a)
 * Stage s reads texture s at texcoords (u_s, v_s). */
enum {
   MFWS_OP_COLOR = 0, MFWS_OP_IMG = 1, MFWS_OP_MUA = 2, MFWS_OP_M1A = 3, MFWS_OP_SHADOW = 4,
   MFWS_OP_PNC = 5,           /* colour * in0.a * (1 - in1.a) */
   MFWS_OP_BDS = 6,           /* mix(in1, destination, in0.a) */
   MFWS_OP_GLASS = 7,         /* the stand-in's Liquid Glass fallback (RV_FS_GLASS), shape in glass[] */
   MFWS_OP_BVC = 8,           /* vibrant_color_matrix(in0, in1): vcm of in1 weighted by in0.a * colour.a */
   MFWS_OP_VCM = 9,           /* vcm of the destination weighted by in0.a * colour.a */
   MFWS_OP_LRP = 10,          /* mix(in1, in0, colour.a) */
   MFWS_OP_ADD = 11,          /* in1 + in0 */
   MFWS_OP_SPL = 12,          /* colour * in0.a */
   MFWS_OP_S1A = 13,          /* colour * (1 - in0.a) */
   MFWS_OP_BLUR = 14,         /* multi-tap blur on tex[0]: blur_off/blur_w/blur_edr/blur_taps/blur_div_a */
   MFWS_OP_VBLUR = 15,        /* variable_blur_frag using summed-area table in tex[0], optional mask in tex[1] */
   MFWS_OP_SDF_OUT = 16,      /* float SDF pass: write raw (d, nx, ny, 1) to RGBA16F (+ optional MFWS_BLEND_SDFU) */
   MFWS_OP_SDF_RIM = 17,      /* sdf_rim (RV_TF_RIM): anti-aliased band 0..hk[0] of field/SDF * colour */
   MFWS_OP_SDF_DKF = 18,      /* sdf_diffuse_kf_highlight (RV_TF_DKF): 4-band glass rim highlight (hk[28]) */
   MFWS_OP_COPY_CLAMP = 19,   /* raw copy / blit / clamped or mirrored backdrop capture from tex[0] */
   MFWS_OP_GLASS_TEX = 20,    /* texture-backed Liquid Glass (RV_FS_GLASS_TEX): tex[1]=SDF, optional tex[0]=backdrop */
   MFWS_OP_CS_CAP_DS = 21,    /* Kbdsd_TimgXh_Isrc downsampled backdrop capture (1 / 4 / 16 zero-OOB bilinear taps) */
   MFWS_OP_CS_BLUR = 22,      /* QuartzCore compute blur/copy/downsample (blur_copy, narrow_blur_N, downsample_N) */
   MFWS_OP_HDR_BACKDROP_QUARTER = 23, /* RGBA16F capture with four ordered quarter-weight taps */
   MFWS_OP_COUNT
};
/* Stage inputs; t = the texel as the stand-in decodes it (premultiplied RGBA) */
enum {
   MFWS_IN_TEX = 0,   /* t */
   MFWS_IN_XRG,       /* (t.rgb, 1) */
   MFWS_IN_AAAA,      /* t.aaaa */
   MFWS_IN_RRRR,      /* t.rrrr */
   MFWS_IN_RRRG,      /* t.rrrg */
   MFWS_IN_BLK,       /* (0, 0, 0, 1) */
   MFWS_IN_WHT,       /* (1, 1, 1, 1) (also: textured input with no texture) */
   MFWS_IN_ZERO,      /* (0, 0, 0, 0) */
   MFWS_IN_CIR,       /* anti-aliased unit disc coverage at (u, v) */
   MFWS_IN_SQR,       /* anti-aliased [-1,1]^2 square coverage */
   MFWS_IN_DST,       /* the destination pixel (framebuffer fetch) */
   MFWS_IN_RRG,       /* rr_gaussian_image coverage, params st[s][0..6] */
   MFWS_IN_RSD,       /* rect_sdf_image coverage, params st[s][0..1] */
   MFWS_IN_GGGG,      /* t.gggg */
   MFWS_IN_BBBB,      /* t.bbbb */
   MFWS_IN_INV,       /* 1 - t */
   MFWS_IN_AAA1,      /* (t.aaa, 1) */
   MFWS_IN_RRR1,      /* (t.rrr, 1) */
   MFWS_IN_REF,       /* rect_field_image coverage */
   MFWS_IN_DFR,       /* texture-encoded SDF from RGB, params st[s][0..3] */
   MFWS_IN_DFA,       /* texture-encoded SDF from Alpha, params st[s][0..1] */
   MFWS_IN_SXR,       /* (t.gra, 1) */
   MFWS_IN_COUNT
};
/* Surface formats, decoded like the stand-in's pectin_read_px_bgra_a */
enum {
   MFWS_FMT_BGRA8 = 0,        /* MTLPixelFormatBGRA8Unorm(_sRGB) 80/81 */
   MFWS_FMT_RGBA8 = 1,        /* RGBA8Unorm(_sRGB) 70/71 */
   MFWS_FMT_R8 = 2,           /* A8 (1), R8 (10/11): (v, v, v, v); textures only */
   MFWS_FMT_RG8 = 3,          /* RG8 (30/31): (r, r, r, g); textures only */
   MFWS_FMT_XR10 = 4,         /* BGR10_XR(_sRGB) 554/555: 10:10:10 extended range, no alpha */
   MFWS_FMT_RGBA16F = 5,      /* RGBA16Float 115, linear -> sRGB 8-bit; textures only */
   MFWS_FMT_RGBA16F_RAW = 6,  /* RGBA16Float 115, raw linear fp16 (rv_sample_h4 / blur); textures only */
   MFWS_FMT_RGBA32F = 7,      /* RGBA32Float (16 bpp): summed-area table for MFWS_OP_VBLUR; textures only */
   MFWS_FMT_XR10_2P = 8,      /* RGB10A8_2P_XR10 (550/551) with plane-1 A8 alpha at alpha_off/alpha_pitch */
   MFWS_FMT_XR10_1P = 9,      /* RGB10A8_2P_XR10 (550/551) without plane-1 alpha (black -> transparent) */
   MFWS_FMT_RGBA16U = 10,     /* RGBA16Unorm (110, 8 bpp): high byte of each 16-bit channel; textures only */
   MFWS_FMT_RG16U = 11,       /* RG16Uint (63, 4 bpp): zero clears for AIR targets */
   /* 8-bit 4:2:2 Y'CbCr, one plane, 2 bytes per pixel, one 32-bit word per pixel pair; textures only.
    * Each texel is converted first - its own Y', chroma interpolated at the texel centre between the
    * pair centres, RGB = sat(ycc * (Y', Cb, Cr, 1)) (struct mfws_surface.ycc), alpha 1 - and the
    * filter then runs on RGB (mfws.c fetch_ycc; matches Apple GPUs, host-verify/ycc_oracle). */
   MFWS_FMT_YCC422 = 12,      /* Cb Y'0 Cr Y'1: '2vuy', BGRG422 (241), YCBCR8_422_1P_REV (562) */
   MFWS_FMT_YCC422_YF = 13,   /* Y'0 Cb Y'1 Cr: 'yuvs'/'yuvf', GBGR422 (240), YCBCR8_422_1P (501) */
   /* 8-bit Y'CbCr, two planes (QuartzCore's textures of '420v'/'420f' = YCBCR8_420_2P (500), '422v' =
    * YCBCR8_422_2P (502), '444v' = YCBCR8_444_2P (503) surfaces); textures only. Plane 0: Y', 1 byte per
    * pixel at pitch. Plane 1: Cb Cr byte pairs, c_width x c_height samples, at alpha_off / alpha_pitch
    * in the same memory. Each texel is converted first - its own Y', chroma bilinear on plane 1 at the
    * texel centre ((x + 0.5) * c_width / width - 0.5, the same vertically), clamped to the edge - then
    * the filter runs on RGB (mfws.c fetch_ycc2p; host-verify/ycc2p_oracle vs M5 Max). */
   MFWS_FMT_YCC_2P = 14,
   MFWS_FMT_X420 = 15, /* 10-bit video range in high bits of little-endian 16-bit words */
};
static inline int mfws_fmt_ycc_planes(int fmt)
{
   return fmt == MFWS_FMT_YCC_2P || fmt == MFWS_FMT_X420;
}
static inline int mfws_fmt_is_ycc(int fmt)
{
   return fmt == MFWS_FMT_YCC422 || fmt == MFWS_FMT_YCC422_YF || mfws_fmt_ycc_planes(fmt);
}
/* formats with a second plane (struct mfws_surface alpha_off / alpha_pitch / alpha_cpu) */
static inline int mfws_fmt_has_plane1(int fmt)
{
   return fmt == MFWS_FMT_XR10_2P || mfws_fmt_ycc_planes(fmt);
}
/* struct mfws_surface.ycc for an 8-bit Y'CbCr texture.
 * raw: the Metal 4:2:2 formats GBGR422 / BGRG422 (no conversion: R = Cr, G = Y', B = Cb).
 * Else the conversion Apple GPUs apply to the YCBCR8 formats: luma/chroma coefficients kr, kb
 * (BT.601 0.299/0.114, BT.709 0.2126/0.0722, SMPTE 240M 0.212/0.087, BT.2020 0.2627/0.0593) and
 * video range (Y' 16..235, C 16..240 around 128) or full range (Y' 0..255, C around 128). */
static inline void mfws_ycc_matrix(float m[12], int raw, double kr, double kb, int full)
{
   if (raw) {
      static const float id[12] = { 0, 0, 1, 0, 1, 0, 0, 0, 0, 1, 0, 0 };
      for (int i = 0; i < 12; i++) m[i] = id[i];
      return;
   }
   const double kg = 1.0 - kr - kb;
   /* Y' = ys * Y + yo, C' = cs * C + co with Y, C the stored byte / 255 */
   const double ys = full ? 1.0 : 255.0 / 219.0, yo = full ? 0.0 : -16.0 / 219.0;
   const double cs = full ? 1.0 : 255.0 / 224.0, co = full ? -128.0 / 255.0 : -128.0 / 224.0;
   const double rcr = 2.0 * (1.0 - kr), bcb = 2.0 * (1.0 - kb);
   const double gcb = -2.0 * kb * (1.0 - kb) / kg, gcr = -2.0 * kr * (1.0 - kr) / kg;
   const double row[3][2] = { { 0.0, rcr }, { gcb, gcr }, { bcb, 0.0 } }; /* (cb, cr) per output */
   for (int r = 0; r < 3; r++) {
      const double a = row[r][0], c = row[r][1];
      m[r * 4 + 0] = (float)ys;
      m[r * 4 + 1] = (float)(a * cs);
      m[r * 4 + 2] = (float)(c * cs);
      m[r * 4 + 3] = (float)(yo + (a + c) * co);
   }
}
/* Texture functions on stage 0 (op IMG only; the stand-in's RV_TF_*) */
enum { MFWS_TF_NONE = 0, MFWS_TF_LUMC = 1, MFWS_TF_CM3 = 2, MFWS_TF_SDRN = 3, MFWS_TF_MIX = 4,
       MFWS_TF_GAIN = 5, MFWS_TF_CMA = 6, MFWS_TF_CM3NB = 7, MFWS_TF_CM4 = 8 };
/* Blend modes (mfws_draw.blend) */
enum { MFWS_BLEND_NONE = 0, MFWS_BLEND_SOVER = 1, MFWS_BLEND_STATE = 2, MFWS_BLEND_PLUS_DARKER = 3,
       MFWS_BLEND_VCM = 4 /* vibrant_color_matrix_sover of the destination ("Bvcm") */,
       MFWS_BLEND_CDG = 5 /* ColorDodge premultiplied ("Bcdg") */,
       MFWS_BLEND_SDFU = 6 /* ShaderUtils::sdf_union smooth min ("Bdfu", MFWS_OP_SDF_OUT only) */,
       MFWS_BLEND_DRK = 7 /* UberShader Darken premultiplied ("Bdrk", blend_function 30) */,
       MFWS_BLEND_ADC = 8 /* peak-limited addition ("Badc", blend_function 61) */ };

/* Same layout as the stand-in's RvVert. */
struct mfws_vertex {
   float x, y;                /* window pixels, y down */
   float u0, v0, u1, v1;
   float r, g, b, a;          /* premultiplied */
};

struct mfws_surface {
   uint32_t handle;           /* kernel BO handle on the shared connection (0 = CPU-only staging upload) */
   uint32_t va;               /* GPU address of BO byte 0 */
   uint32_t bo_offset;        /* byte offset within the BO (e.g. buffer-backed texture) */
   uint32_t width, height, pitch, len;
   uint32_t bpp;              /* 1, 2, 4 or 8 (1 with fmt BGRA8 means R8: old callers) */
   int fmt;                   /* MFWS_FMT_* */
   int normalized;            /* textures: texcoords 0..1 (else texels) */
   int linear;                /* textures: bilinear */
   const void *cpu;           /* textures: CPU pointer for staging upload when handle == 0 */
   uint32_t alpha_off;        /* MFWS_FMT_XR10_2P / YCC_2P: plane-1 byte offset from plane 0 (in same BO) */
   uint32_t alpha_pitch;      /* MFWS_FMT_XR10_2P / YCC_2P: plane-1 row pitch in bytes */
   const void *alpha_cpu;     /* MFWS_FMT_XR10_2P / YCC_2P: plane-1 CPU pointer when handle == 0 */
   uint32_t c_width, c_height; /* MFWS_FMT_YCC_2P: plane-1 size in chroma samples (2 bytes each) */
   float ycc[12];             /* MFWS_FMT_YCC422* / YCC_2P: rows R, G, B of the 3x4 affine map from (Y', Cb, Cr, 1),
                               * each component as stored / 255 (range offsets and matrix folded in) */
   /* QuartzCore's colour program for this image (CA::ColorProgram, "N3Oc3mtc4..." in the pipeline name), applied
    * to the filtered RGB: up to six opcodes of 5 bits, the first in bits 0-4; 0 = none. Only for Y'CbCr.
    * cparams: 7 float4 per opcode, valid during the call. cclamp: saturate afterwards (fc_clamp_color). */
   uint32_t cprog;
   const float *cparams;
   uint8_t cclamp;
   uint8_t gpu_clean;         /* 1 = no CPU writes since last V3D write/sync (skip pre-sync) */
   uint8_t no_post_sync;      /* 1 = WindowServer will not read on CPU next (skip post-sync) */
   uint64_t gen;              /* textures: content generation (changes on every CPU or GPU write; 0 = unknown).
                               * 2z22b: once a submit has cache-synced the BO at this generation, later jobs
                               * treat it as GPU-clean until the generation changes */   const void *map;           /* the stand-in's CPU view of pixel (0, 0) (also with a handle): draw capture only */
   const void *alpha_map;     /* the same for plane 1 */
};

/* Blend factors/operations use Metal's MTLBlendFactor / MTLBlendOperation values */
struct mfws_draw {
   struct mfws_surface dst;   /* BGRA8 or RGBA8 raster */
   int fs;                    /* MFWS_FS_*, or 0: use op/in */
   int op;                    /* MFWS_OP_* */
   int in[2];                 /* MFWS_IN_* per stage */
   struct mfws_surface tex[2];
   int blend;                 /* MFWS_BLEND_* */
   uint8_t blend_state[6];    /* src rgb, dst rgb, op rgb, src a, dst a, op a (Metal enums) */
   float st[2][12];           /* per-stage image parameters (MFWS_IN_RRG / RSD) */
   float glass[3];            /* MFWS_OP_GLASS: half extents x, y, corner radius */
   int glass_ok;
   float glass_cm[12];        /* MFWS_OP_GLASS_TEX: GlassBackgroundUniforms face_cm0..2 (3x4 rows) */
   float glass_op, glass_mlc; /* MFWS_OP_GLASS_TEX: face_opacity, max_luma_complement */
   int glass_cm_ok;           /* MFWS_OP_GLASS_TEX: face_cm valid */
   int texfn;                 /* MFWS_TF_* (op IMG) */
   float tf[12];              /* texture function parameters */
   int vcm_ok;                /* op BVC / VCM matrix (4x5, column per input channel + bias) */
   float vcm[20], vcm_p[2];
   int bvcm_ok;               /* blend MFWS_BLEND_VCM matrix */
   float bvcm[20], bvcm_p[2];
   float blur_off[16];        /* MFWS_OP_BLUR: up to 8 (du, dv) tap offsets */
   float blur_w[8];           /* MFWS_OP_BLUR: per-tap weights */
   float blur_edr;            /* MFWS_OP_BLUR: RGB EDR scale */
   int blur_taps;             /* MFWS_OP_BLUR: 1..8 */
   int blur_div_a;            /* MFWS_OP_BLUR: divide RGBA by max(a, 0.001) before edr */
   int blur_sym;              /* MFWS_OP_BLUR: 0 = taps as given; 1 = each tap also at -offset;
                               * 2 = each tap at all four (+-du, +-dv) (QuartzCore downsample_8) */
   float vb[14];              /* MFWS_OP_VBLUR: VariableBlurUniforms */
   float vb_edr;              /* MFWS_OP_VBLUR: edr_scale */
   float hk[28];              /* Uniform union @208, SDF parameters or 4 RGBA columns + bias */
   float sdf_k;               /* MFWS_BLEND_SDFU smoothing width */
   float copy_rc[4];          /* MFWS_OP_COPY_CLAMP / CS_BLUR: clamp or inside rect (x0, y0, x1, y1) */
   int copy_edge;             /* COPY_CLAMP: 0=transp, 1=int-clamp, 2=mirror, 3=fclamp-nn, 4=fclamp-bilin; CS_BLUR: outside!=0 */
   uint8_t write_mask;        /* MTLColorWriteMask (R 8, G 4, B 2, A 1); 0 = all */
   int unbounded;             /* RGBA16F target of an unbounded-range ("Xhfcu") QuartzCore pipeline: the
                               * destination is read and written without clamping RGB to [0, 1] */
   int clip_x0, clip_y0, clip_x1, clip_y1;
   const struct mfws_vertex *verts;
   const uint8_t *vok;        /* per-vertex "valid" flags (may be NULL) */
   uint32_t count;
   int strip;                 /* 0 = triangle list, 1 = triangle strip */
};

#define MFWS_CPROG_OPS 6
/* Can mfws run this colour program? The opcodes that read curves or cubes from textures are not done. */
static inline int mfws_cprog_ok(uint32_t prog)
{
   for (int k = 0; k < MFWS_CPROG_OPS; k++) {
      const unsigned op = (prog >> (5 * k)) & 31u;
      if (!(op <= 6 || (op >= 13 && op <= 17) || op == 20))
         return 0;
   }
   return 1;
}

/* Would a stage input read texture s? */
static inline int mfws_in_textured(int in)
{
   return in == MFWS_IN_TEX || in == MFWS_IN_XRG || in == MFWS_IN_SXR || in == MFWS_IN_AAAA || in == MFWS_IN_RRRR ||
          in == MFWS_IN_RRRG || in == MFWS_IN_GGGG || in == MFWS_IN_BBBB || in == MFWS_IN_INV ||
          in == MFWS_IN_AAA1 || in == MFWS_IN_RRR1 || in == MFWS_IN_DFR || in == MFWS_IN_DFA;
}

/* Is the GPU path on? (env PECTIN_WS_GPU=0 turns it off; a GPU failure turns
 * it off for the rest of the process.) */
int mfws_enabled(void);

/* Queue one draw. 1 = queued (the caller must not draw it); 0 = declined:
 * pending GPU work has been flushed, so the caller can draw on the CPU.
 * 'conn' is the stand-in's io_connect_t to the V3D user client. */
int mfws_draw(uint32_t conn, const struct mfws_draw *d);
/* onepass: every RGBA16F display surface is also converted to a BGRA8 one of the same size. With the pair
 * known, a batch on 'src' carries 'bgra' as a second render target, and mfws_onepass converts in the open batch, from
 * the tile buffer, instead of a second job that reads the whole surface back.
 * mfws_onepass_pair: remember the pair. mfws_onepass_forget: before the memory of a BGRA copy goes.
 * mfws_onepass: the rectangles {x0, y0, x1, y1} that changed, converted when the batch is flushed. 0: not done, nothing
 * has happened, convert the old way. */
void mfws_onepass_pair(const struct mfws_surface *src, const struct mfws_surface *bgra);
void mfws_onepass_forget(uint32_t bgra_handle);
int mfws_onepass(const struct mfws_surface *src, uint32_t bgra_handle, int (*rects)[4], int n);

/* Queue one fullscreen clear (fuses with following draws on the same target).
 * 1 = queued; 0 = declined (pending GPU work has been flushed). */
int mfws_clear(uint32_t conn, const struct mfws_surface *dst, const float rgba[4]);

/* Submit any active batch asynchronously (uAPI v2) without draining inflight slots.
 * Returns 1 if GPU work remains pending asynchronously, 0 if GPU is idle. */
int mfws_submit_async(void);

/* Submit pending GPU work and wait for it. The caller may then read or write any surface, so the RX 580's
 * VRAM copies are written back and forgotten (MFWS_RX_SYNC as a writer). */
void mfws_flush(void);
/* mfws_flush for a caller that only touches these surfaces (BO handles): reads[0..nr) are read (VRAM copies are
 * written back and stay valid; nr == MFWS_RW_ALL: every surface), writes[0..nw) are changed (copies written back
 * and forgotten). The RX 580's copies of any other surface stay in VRAM as they are. */
#define MFWS_RW_ALL (~0u)
/* as MFWS_RW_ALL, but when nothing had to be written back the hook leaves waiting for the card's queued work to
 * the caller (polaris_rx.inc rx_take_deferred: present completes the command buffer once the card is done) */
#define MFWS_RW_ALL_DEFER (~1u)
void mfws_flush_rw(const uint32_t *reads, unsigned nr, const uint32_t *writes, unsigned nw);
/* mfws_flush for surfaces (BO handles) that go away: the RX 580's copies of them are written back and dropped,
 * no other copy is touched (a plain mfws_flush forgets every copy) */
void mfws_flush_drop(const uint32_t *handles, unsigned n);

/* RX 580 compositing (Pi 5 + a Polaris card, opt-in: /private/tmp/pectin_ws_rx exists). A draw whose
 * textures are all GPU surfaces can run on the RX 580 instead of the V3D: mfws drains the V3D, then calls
 * the hook (graphics/metal/polaris_rx.inc), which runs graphics/polaris/mfws_polaris.c's kernel for it.
 * The hook keeps VRAM copies of the destinations it draws into (uploaded on first use, written back to Pi
 * RAM only when mfws asks: MFWS_RX_SYNC); textures with no VRAM copy are read in place by V3D address.
 * rec is struct mfwsp_header (same layout as mfws_rx_header) followed by 3 * ntri vertices of 10 floats in
 * destination pixels. */
struct mfws_rx_header {
   int32_t ox, oy, clip[4], ntri, dst_pitch, write_mask;
   uint32_t va[3], size[3];
   int32_t pad;
};
enum {
   MFWS_RX_CHECK,  /* is there a kernel for (key, dst_fmt)? nothing is drained yet */
   MFWS_RX_DRAW,   /* queue the draw (the V3D is idle); 0 = not drawn, nothing changed */
   MFWS_RX_SYNC,   /* write back VRAM copies of handles[0..nhandles) (all if nhandles == 0) and wait for the
                    * RX 580; drop: also forget them */
   MFWS_RX_NOTE,   /* the destination handle[2] the RX 580 just drew is now at content generation gen[2] */
   MFWS_RX_AIR_CHECK, /* can the AIR draw 'air' run on the card now? nothing is drained (mfws_rx_air) */
   MFWS_RX_AIR,       /* queue the AIR draw 'air' (the V3D is idle); 0 = not drawn, nothing changed */
   MFWS_RX_SCANOUT,   /* show the desktop picture 'air' (struct mfws_rx_scanout) on the card's display; 0 = not shown */
   MFWS_RX_OWNS,      /* does the card hold changes to handle[2] (va[2] in rec-less form: 'key') not yet in Pi RAM? */
};
struct mfws_rx_draw {
   int op;
   uint64_t key;
   int dst_fmt;
   const struct mfws_rx_header *rec;
   uint32_t rec_bytes;
   const void *params;
   uint32_t param_bytes;
   uint32_t groups_x, groups_y;
   uint32_t handle[3];      /* DRAW: BO handles of texture 0, texture 1, destination (0 = unused) */
   uint32_t dst_rows;       /* DRAW: destination height (its V3D copy is va[2], dst_pitch * dst_rows bytes) */
   uint64_t gen[3];         /* DRAW: content generations (mfws_surface.gen; 0 = unknown) before the draw. A VRAM
                             * copy is current while its generation is the surface's */
   const uint32_t *handles; /* SYNC */
   unsigned nhandles;
   int drop;
   int reads;               /* SYNC: the caller only reads these surfaces (the VRAM copies stay valid) */
   const char *why;         /* SYNC: who asks (statistics) */
   const void *air;         /* AIR_CHECK, AIR: the hook's record of the draw (graphics/metal/polaris_rx.inc) */
   const void *stage[2];    /* DRAW: a staged (CPU) texture's bytes, for the hook to copy with the draw instead of
                             * the card reading the upload BO in place (NULL: as handle / va say) */
   uint32_t stage_bytes[2];
};
void mfws_set_rx(int (*fn)(const struct mfws_rx_draw *));
/* Runs before each draw while RX compositing is on, without mfws's lock: finishes V3D work queued outside
 * mfws, which the V3D's in-order queue would order but the RX 580 does not. */
void mfws_set_rx_drain(void (*fn)(void));
/* A QuartzCore AIR draw on the RX 580 (opt-in on top of RX compositing: /private/tmp/pectin_ws_rx_air): the hook
 * checks 'air' first (MFWS_RX_AIR_CHECK); if it can draw it, before(ctx) runs (the caller submits V3D work it
 * still holds), mfws drains the V3D, makes CPU writes to the BOs in
 * handles[0..n) visible to the card, and has the hook queue it (MFWS_RX_AIR). 1 = drawn on the card (the caller
 * then marks the destination's new generation), 0 = draw it elsewhere (nothing changed). */
int mfws_rx_air_on(void);
int mfws_rx_air(const void *air, const uint32_t *handles, unsigned n, void (*before)(void *), void *ctx);
/* VRAM scanout (graphics/compositor/rx_scanout.h; opt-in on top of AIR draws: /private/tmp/pectin_ws_rx_scanout):
 * a finished RGBA16F desktop picture is converted on the card from its VRAM copy into a scanout buffer that the
 * card's display shows, instead of going to the Pi's display. mfws drains the V3D and makes CPU writes to the
 * surface visible first. 1 = queued for the card's display; 0 = nothing changed, use the Pi's display path. */
struct mfws_rx_scanout {
   uint32_t handle, va, pitch, rows; /* the surface: BO, V3D address, bytes per row, rows */
   uint32_t width, height;           /* pixels */
   uint64_t gen;                     /* its content generation (0 = unknown) */
   uint32_t sid;                     /* its IOSurface ID (trace only) */
   uint32_t transient;               /* "CA Transient Framebuffer" (trace only) */
   uint32_t pi;                      /* page number of the Pi display buffer its swap flips to (0: unknown) */
};
int mfws_rx_scanout_on(void);
/* For the hook, under mfws's lock: CPU writes to BO 'handle' reach RAM before the card reads it in place or copies
 * it to VRAM (the kernel's cache sync of the whole BO). AIR draws ask only for what the card reads in Pi RAM. */
void mfws_rx_cache_sync(uint32_t handle);
int mfws_rx_scanout(const struct mfws_rx_scanout *s);
/* The caller marked a destination mfws_draw just drew with a new content generation (MFWS_RX_NOTE). */
void mfws_rx_note_gen(uint32_t handle, uint64_t gen);
/* Runs first in every mfws_flush and mfws_flush_for, for work queued outside mfws; NULL clears. */
void mfws_set_pre_flush(void (*fn)(void));
/* clearkeep: submit and wait for everything, like mfws_flush, except a held clear (clearfold) whose
 * target is none of 'handles': the caller runs GPU work that uses exactly these BOs. */
void mfws_flush_for(const uint32_t *handles, unsigned n);

/* Census of draw kinds (on while /private/tmp/pectin_ws_census exists; see mfws.c). The AIR path
 * reports its draws here, with the pixels they can touch. */
void mfws_census_air(uint64_t px);

/* One-line statistics (static buffer). */
const char *mfws_stats(void);

#ifdef __cplusplus
}
#endif

#endif

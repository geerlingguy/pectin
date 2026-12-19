/* mfws_key.h - the compositor's 64-bit pipeline key (mfws_shaders.inc builds a shader per key).
 * Shared by mfws.c, the RX 580 kernels (graphics/polaris/mfws_polaris.c) and their tests. */
#ifndef PECTIN_MFWS_KEY_H
#define PECTIN_MFWS_KEY_H

/* Shader-side blend (SB_HW: the TLB blends, or nothing) */
enum { SB_HW = 0, SB_REPLACE, SB_SOVER, SB_STATE, SB_PLUSD, SB_VCM, SB_CDG, SB_SDFU, SB_DRK, SB_ADC };

/* 64-bit pipeline key:
 *   op 5 | in0 5 | in1 5 | fmt0 4 | lin0 1 | fmt1 4 | lin1 1 | hw blend 1 | xr10 target 1 |
 *   shader blend 4 | texture function 4 | extra 5 (blur/vblur/copy_edge) | f16 target 1 | xr2p 1 | xr1p 1 */
#define KEY(op, in0, in1, f0, l0, f1, l1, hw, xr, sb, tf, ex, f16, xr2p, xr1p)                                \
   ((uint64_t)(op) | (uint64_t)(in0) << 5 | (uint64_t)(in1) << 10 | (uint64_t)(f0) << 15 |                    \
    (uint64_t)(l0) << 19 | (uint64_t)(f1) << 20 | (uint64_t)(l1) << 24 | (uint64_t)(hw) << 25 |               \
    (uint64_t)(xr) << 26 | (uint64_t)(sb) << 27 | (uint64_t)(tf) << 31 | (uint64_t)(ex) << 35 |               \
    (uint64_t)(f16) << 40 | (uint64_t)(xr2p) << 41 | (uint64_t)(xr1p) << 42)
#define KEY_OP(k) ((unsigned)((k) & 31u))
#define KEY_IN(k, s) ((unsigned)(((k) >> ((s) ? 10 : 5)) & 31u))
#define KEY_FMT(k, s) ((unsigned)(((k) >> ((s) ? 20 : 15)) & 15u))
#define KEY_LIN(k, s) ((unsigned)(((k) >> ((s) ? 24 : 19)) & 1u))
#define KEY_BLEND(k) ((unsigned)(((k) >> 25) & 1u))
#define KEY_XR10(k) ((unsigned)(((k) >> 26) & 1u))
#define KEY_SB(k) ((unsigned)(((k) >> 27) & 15u))
#define KEY_TF(k) ((unsigned)(((k) >> 31) & 15u))
#define KEY_EXTRA(k) ((unsigned)(((k) >> 35) & 31u))
#define KEY_F16(k) ((unsigned)(((k) >> 40) & 1u))
#define KEY_XR2P(k) ((unsigned)(((k) >> 41) & 1u))
#define KEY_XR1P(k) ((unsigned)(((k) >> 42) & 1u))
/* unbounded-range RGBA16F target (QuartzCore "Xhfcu"): no [0, 1] clamp of the destination read / output */
#define KEY_UNB(k) ((unsigned)(((k) >> 44) & 1u))
#define KEY_BLUR_TMU(k) ((unsigned)(((k) >> 46) & 1u))
/* bits 47-51, 52-56: colour program of texture 0, 1 (index + 1 into g_cprogs); 57, 58: saturate after it */
#define KEY_CPROG(k, s) ((unsigned)(((k) >> ((s) ? 52 : 47)) & 31u))
#define KEY_CCLAMP(k, s) ((unsigned)(((k) >> ((s) ? 58 : 57)) & 1u))
/* bit 59: "videofilter" off, or a picture too small for it: every texel of a 2-plane film fetches its own chroma */
#define KEY_YCC_TEXELS(k) ((unsigned)(((k) >> 59) & 1u))

#endif

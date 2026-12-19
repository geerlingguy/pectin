/* mfws_shaders.inc - the WindowServer compositor's shaders as NIR (mfws.c's draw kinds).
 *
 * Included by mfws.c (V3D, through Mesa's broadcom compiler) and by the RX 580 compositor
 * (graphics/polaris/mfws_polaris.c, through ACO). The includer defines MFWS_NIR_OPTIONS (the
 * nir_shader_compiler_options for the target) and PARAM_STRIDE, and includes nir_builder.h and
 * mfws.h first. The fragment shaders read textures and their parameters as UBOs (1: per-draw
 * parameters, 2 + t: texture t's memory) and the destination through nir_load_tlb_color_brcm. */
/* ---- shaders ---------------------------------------------------------------- */

/* VS: attr0 = NDC xy, attr1 = (u0 v0 u1 v1), attr2 = colour. */
static nir_shader *
build_vs(void)
{
   nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_VERTEX, MFWS_NIR_OPTIONS, "mfws_vs");
   nir_variable *ip = nir_variable_create(b.shader, nir_var_shader_in, glsl_vec_type(2), "pos");
   ip->data.location = VERT_ATTRIB_GENERIC0;
   nir_variable *iu = nir_variable_create(b.shader, nir_var_shader_in, glsl_vec4_type(), "uv");
   iu->data.location = VERT_ATTRIB_GENERIC1;
   nir_variable *ic = nir_variable_create(b.shader, nir_var_shader_in, glsl_vec4_type(), "col");
   ic->data.location = VERT_ATTRIB_GENERIC2;
   nir_variable *op = nir_variable_create(b.shader, nir_var_shader_out, glsl_vec4_type(), "position");
   op->data.location = VARYING_SLOT_POS;
   nir_variable *ou = nir_variable_create(b.shader, nir_var_shader_out, glsl_vec4_type(), "v_uv");
   ou->data.location = VARYING_SLOT_VAR0;
   nir_variable *oc = nir_variable_create(b.shader, nir_var_shader_out, glsl_vec4_type(), "v_col");
   oc->data.location = VARYING_SLOT_VAR1;
   nir_def *p = nir_load_var(&b, ip);
   nir_store_var(&b, op, nir_vec4(&b, nir_channel(&b, p, 0), nir_channel(&b, p, 1), nir_imm_float(&b, 0.0f),
                                  nir_imm_float(&b, 1.0f)), 0xf);
   nir_store_var(&b, ou, nir_load_var(&b, iu), 0xf);
   nir_store_var(&b, oc, nir_load_var(&b, ic), 0xf);
   return b.shader;
}

static nir_def *
ubo_load(nir_builder *b, unsigned ncomp, unsigned index, nir_def *off)
{
   return nir_load_ubo(b, ncomp, 32, nir_imm_int(b, (int)index), off, .align_mul = 4, .align_offset = 0,
                       .range_base = 0, .range = ~0u);
}

/* Per-draw parameter block (UBO 1, PARAM_STRIDE bytes per draw).
 * Texture t's memory is UBO 2+t. */
struct tex_params {
   float sx, sy, fw, fh;
   int32_t w, h, pitch;
   int32_t last2;             /* 2-plane Y'CbCr: the row offset of the last two words that hold luma */
};
struct draw_params {
   struct tex_params tex[2];
   int32_t blend[8];          /* Metal src rgb, dst rgb, op rgb, src a, dst a, op a, write mask (R8 G4 B2 A1) */
   float vcm[20], vcm_p[2];   /* op BVC / VCM */
   int32_t vcm_ok, pad0;
   float bvcm[20], bvcm_p[2]; /* blend VCM */
   int32_t bvcm_ok, pad1;
   float tf[12];              /* texture function */
   float st[2][12];           /* MFWS_IN_RRG / RSD per stage */
   float glass[3];
   int32_t glass_ok;
   float blur_crop[4];  /* pixel origin and inverse extent of tiled source */
   float blur_off[16];        /* MFWS_OP_BLUR: up to 8 (du, dv) tap offsets */
   float blur_w[8];           /* MFWS_OP_BLUR: per-tap weights */
   float blur_edr;            /* MFWS_OP_BLUR / CS_BLUR: RGB EDR scale */
   int32_t cs_outside;        /* MFWS_OP_CS_BLUR: outside != 0 */
   int32_t cs_n;              /* MFWS_OP_CS_CAP_DS / CS_BLUR: loop trip count */
   float cs_inv_n2;           /* MFWS_OP_CS_BLUR: 1 / (n*n) or 1 / (m*m) */
   int32_t alpha_off[2];      /* MFWS_FMT_XR10_2P / YCC_2P: plane-1 byte offset in UBO 2+t */
   int32_t alpha_pitch[2];    /* MFWS_FMT_XR10_2P / YCC_2P: plane-1 row pitch in bytes */
   float vb[14];              /* MFWS_OP_VBLUR: VariableBlurUniforms */
   float vb_edr;              /* MFWS_OP_VBLUR: edr_scale */
   float pad_vb;
   float hk[28];              /* MFWS_OP_SDF_DKF / SDF_RIM parameters */
   float sdf_k;               /* MFWS_BLEND_SDFU smoothing width */
   float pad_sdf[3];
   float copy_rc[4];          /* MFWS_OP_COPY_CLAMP: inclusive clamp rect (x0, y0, x1, y1) */
   float glass_cm[12];        /* MFWS_OP_GLASS_TEX: face_cm0..2 (3x4 rows) */
   float glass_op, glass_mlc; /* MFWS_OP_GLASS_TEX: face_opacity, max_luma_complement */
   int32_t glass_cm_ok, pad_gcm;
   float ycc[2][12];          /* MFWS_FMT_YCC422* / YCC_2P: per texture 3x4 map (Y', Cb, Cr, 1) -> RGB, rows R, G, B */
   float ycc2p[2][4];         /* MFWS_FMT_YCC_2P: c_width / width, c_height / height, c_width - 1, c_height - 1 */
};
#define POFF(f) ((int)offsetof(struct draw_params, f))
/* The colour program of texture t: one more block of PARAM_STRIDE bytes per textured stage that has one */
#define CPROG_BYTES (MFWS_CPROG_OPS * 7 * 16)
_Static_assert(CPROG_BYTES <= PARAM_STRIDE, "PARAM_STRIDE too small for a colour program");
_Static_assert(sizeof(struct draw_params) <= PARAM_STRIDE, "PARAM_STRIDE too small");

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
static uint32_t g_cprogs[31], g_ncprogs; /* opcode lists seen, under g_lock */
static unsigned
cprog_id(uint32_t prog)
{
   if (!prog || !mfws_cprog_ok(prog))
      return 0;
   for (uint32_t i = 0; i < g_ncprogs; i++)
      if (g_cprogs[i] == prog)
         return i + 1;
   if (g_ncprogs == sizeof(g_cprogs) / sizeof(g_cprogs[0]))
      return 0;
   g_cprogs[g_ncprogs++] = prog;
   return g_ncprogs;
}

/* BGR10_XR channel at bit sh -> the stand-in's 8-bit value ((c - 384) * 255 / 510 = (c - 384) / 2), as int */
static nir_def *
xr10_u8(nir_builder *b, nir_def *w, unsigned sh)
{
   nir_def *c = nir_iand_imm(b, nir_ushr_imm(b, w, sh), 0x3ff);
   nir_def *v = nir_ushr_imm(b, nir_imax(b, nir_iadd_imm(b, c, -384), nir_imm_int(b, 0)), 1);
   return nir_umin(b, v, nir_imm_int(b, 255));
}

static nir_def *
xr10_decode(nir_builder *b, nir_def *w)
{
   const double k = 1.0 / 255.0;
   return nir_vec4(b, nir_fmul_imm(b, nir_u2f32(b, xr10_u8(b, w, 20)), k),
                   nir_fmul_imm(b, nir_u2f32(b, xr10_u8(b, w, 10)), k),
                   nir_fmul_imm(b, nir_u2f32(b, xr10_u8(b, w, 0)), k), nir_imm_float(b, 1.0f));
}

/* (uint)(sat(v) * 255 + 0.5) */
static nir_def *
to_u8(nir_builder *b, nir_def *v)
{
   return nir_f2u32(b, nir_fadd_imm(b, nir_fmul_imm(b, nir_fsat(b, v), 255.0), 0.5));
}

static nir_def *
q8(nir_builder *b, nir_def *v)
{
   return nir_fmul_imm(b, nir_u2f32(b, to_u8(b, v)), 1.0 / 255.0);
}

/* pectin_fp16_linear_to_srgb_u8 (its nested-sqrt pow(1/2.4)), as a float of the 8-bit result */
static nir_def *
lin_to_srgb8(nir_builder *b, nir_def *v)
{
   v = nir_fsat(b, v);
   nir_def *q4 = nir_fsqrt(b, nir_fsqrt(b, v));
   nir_def *q8_ = nir_fsqrt(b, q4);
   nir_def *q16 = nir_fsqrt(b, q8_);
   nir_def *hi = nir_fadd_imm(b, nir_fmul_imm(b, nir_fmul(b, nir_fmul(b, q4, q8_), nir_fadd(b, q16, nir_fsqrt(b, q16))),
                                              0.5 * 1.055),
                              -0.055);
   nir_def *lo = nir_fmul_imm(b, v, 12.92);
   return q8(b, nir_bcsel(b, nir_fge(b, nir_imm_float(b, 0.0031308f), v), lo, hi));
}

/* MFWS_FMT_YCC422*: texel (x, y) (already clamped) of a 4:2:2 Y'CbCr texture as RGBA, the way Apple GPUs
 * reconstruct one: its own luma, chroma linearly interpolated at the texel centre between the pixel-pair
 * sites (pair centres; an even column takes 3/4 of its pair and 1/4 of the left one, an odd column 1/4 of
 * the right one, clamped at the edges), the per-texture affine map to RGB (draw_params.ycc), saturated
 * (unorm), alpha 1. Texture filtering then runs on these RGB texels (host oracle: ycc_oracle vs M5 Max). */
static nir_def *
fetch_ycc(nir_builder *b, unsigned t, unsigned fmt, nir_def *x, nir_def *row, nir_def *w)
{
   const unsigned y_lo = fmt == MFWS_FMT_YCC422 ? 1u : 0u;   /* Cb Y0 Cr Y1 : Y0 Cb Y1 Cr */
   const unsigned cb_byte = fmt == MFWS_FMT_YCC422 ? 0u : 1u;
   nir_def *k = nir_ushr_imm(b, x, 1);
   nir_def *odd = nir_iand_imm(b, x, 1);
   nir_def *cw1 = nir_iadd_imm(b, nir_ushr_imm(b, nir_iadd_imm(b, w, 1), 1), -1);
   nir_def *kn = nir_imin(b, nir_imax(b, nir_bcsel(b, nir_ine_imm(b, odd, 0), nir_iadd_imm(b, k, 1),
                                                    nir_iadd_imm(b, k, -1)), nir_imm_int(b, 0)), cw1);
   nir_def *word = ubo_load(b, 1, 2 + t, nir_iadd(b, row, nir_ishl_imm(b, k, 2)));
   nir_def *wn = ubo_load(b, 1, 2 + t, nir_iadd(b, row, nir_ishl_imm(b, kn, 2)));
   nir_def *ysh = nir_iadd_imm(b, nir_ishl_imm(b, odd, 4), (int)(y_lo * 8));
   const double k8 = 1.0 / 255.0;
   nir_def *luma = nir_fmul_imm(b, nir_u2f32(b, nir_iand_imm(b, nir_ushr(b, word, ysh), 0xff)), k8);
   nir_def *cb = nir_u2f32(b, nir_iand_imm(b, nir_ushr_imm(b, word, cb_byte * 8), 0xff));
   nir_def *cr = nir_u2f32(b, nir_iand_imm(b, nir_ushr_imm(b, word, (cb_byte + 2) * 8), 0xff));
   nir_def *cbn = nir_u2f32(b, nir_iand_imm(b, nir_ushr_imm(b, wn, cb_byte * 8), 0xff));
   nir_def *crn = nir_u2f32(b, nir_iand_imm(b, nir_ushr_imm(b, wn, (cb_byte + 2) * 8), 0xff));
   cb = nir_fmul_imm(b, nir_flrp(b, cb, cbn, nir_imm_float(b, 0.25f)), k8);
   cr = nir_fmul_imm(b, nir_flrp(b, cr, crn, nir_imm_float(b, 0.25f)), k8);
   nir_def *v = nir_vec4(b, luma, cb, cr, nir_imm_float(b, 1.0f));
   nir_def *rgb[3];
   for (unsigned r = 0; r < 3; r++) {
      nir_def *m = ubo_load(b, 4, 1, nir_imm_int(b, POFF(ycc) + (int)(t * 48 + r * 16)));
      rgb[r] = nir_fsat(b, nir_fdot4(b, m, v));
   }
   return nir_vec4(b, rgb[0], rgb[1], rgb[2], nir_imm_float(b, 1.0f));
}

/* MFWS_FMT_YCC_2P: texel (x, y) (already clamped; row = y * pitch) of a 2-plane Y'CbCr texture as RGBA,
 * the way Apple GPUs reconstruct one: its own Y' (plane 0), chroma bilinear on plane 1 at the texel
 * centre - (x + 0.5) * c_width / width - 0.5 horizontally, the same vertically, each chroma sample
 * clamped to the edge (4:2:0 and 4:2:2 chroma sites at the centres of their luma blocks) - the
 * per-texture affine map to RGB, saturated, alpha 1. Filtering then runs on RGB (ycc2p_oracle). */
static nir_def *
ycc2p_chroma(nir_builder *b, unsigned t, bool ten, nir_def *aoff, nir_def *apitch, nir_def *cx, nir_def *cy)
{
   nir_def *off = nir_iadd(b, nir_iadd(b, aoff, nir_imul(b, cy, apitch)), nir_ishl_imm(b, cx, ten ? 2 : 1));
   nir_def *w = ubo_load(b, 1, 2 + t, nir_iand_imm(b, off, ~3));
   if (ten)
      return nir_vec2(b, nir_u2f32(b, nir_iand_imm(b, nir_ushr_imm(b, w, 6), 1023)),
                      nir_u2f32(b, nir_ushr_imm(b, w, 22)));
   nir_def *v = nir_ushr(b, w, nir_ishl_imm(b, nir_iand_imm(b, off, 3), 3));
   return nir_vec2(b, nir_u2f32(b, nir_iand_imm(b, v, 0xff)), nir_u2f32(b, nir_iand_imm(b, nir_ushr_imm(b, v, 8), 0xff)));
}

static nir_def *
fetch_ycc2p(nir_builder *b, unsigned t, bool ten, nir_def *x, nir_def *y, nir_def *row)
{
   /* Video range: 64..940 and 64..960 centred on 512, exactly
    * four times the codes consumed by the existing video matrix. */
   const double unit = 1.0 / (ten ? 1020.0 : 255.0);
   nir_def *loff = nir_iadd(b, row, ten ? nir_ishl_imm(b, x, 1) : x);
   nir_def *lw = ubo_load(b, 1, 2 + t, nir_iand_imm(b, loff, ~3));
   nir_def *word = nir_ushr(b, lw, nir_ishl_imm(b, nir_iand_imm(b, loff, 3), 3));
   nir_def *code = ten ? nir_iand_imm(b, nir_ushr_imm(b, word, 6), 1023) : nir_iand_imm(b, word, 255);
   nir_def *luma = nir_fmul_imm(b, nir_u2f32(b, code), unit);
   nir_def *aoff = ubo_load(b, 1, 1, nir_imm_int(b, POFF(alpha_off) + (int)t * 4));
   nir_def *apitch = ubo_load(b, 1, 1, nir_imm_int(b, POFF(alpha_pitch) + (int)t * 4));
   nir_def *cp = ubo_load(b, 4, 1, nir_imm_int(b, POFF(ycc2p) + (int)t * 16));
   nir_def *cx = nir_fadd_imm(b, nir_fmul(b, nir_fadd_imm(b, nir_u2f32(b, x), 0.5), nir_channel(b, cp, 0)), -0.5);
   nir_def *cy = nir_fadd_imm(b, nir_fmul(b, nir_fadd_imm(b, nir_u2f32(b, y), 0.5), nir_channel(b, cp, 1)), -0.5);
   nir_def *fx0 = nir_ffloor(b, cx), *fy0 = nir_ffloor(b, cy);
   nir_def *fx = nir_fsub(b, cx, fx0), *fy = nir_fsub(b, cy, fy0);
   nir_def *cmx = nir_f2i32(b, nir_channel(b, cp, 2)), *cmy = nir_f2i32(b, nir_channel(b, cp, 3));
   nir_def *x0 = nir_f2i32(b, fx0), *y0 = nir_f2i32(b, fy0);
   nir_def *zero = nir_imm_int(b, 0);
   nir_def *xa = nir_imin(b, nir_imax(b, x0, zero), cmx), *xb = nir_imin(b, nir_imax(b, nir_iadd_imm(b, x0, 1), zero), cmx);
   nir_def *ya = nir_imin(b, nir_imax(b, y0, zero), cmy), *yb = nir_imin(b, nir_imax(b, nir_iadd_imm(b, y0, 1), zero), cmy);
   nir_def *c00 = ycc2p_chroma(b, t, ten, aoff, apitch, xa, ya), *c10 = ycc2p_chroma(b, t, ten, aoff, apitch, xb, ya);
   nir_def *c01 = ycc2p_chroma(b, t, ten, aoff, apitch, xa, yb), *c11 = ycc2p_chroma(b, t, ten, aoff, apitch, xb, yb);
   nir_def *c = nir_fmul_imm(b, nir_flrp(b, nir_flrp(b, c00, c10, fx), nir_flrp(b, c01, c11, fx), fy), unit);
   nir_def *v = nir_vec4(b, luma, nir_channel(b, c, 0), nir_channel(b, c, 1), nir_imm_float(b, 1.0f));
   nir_def *rgb[3];
   for (unsigned r = 0; r < 3; r++) {
      nir_def *m = ubo_load(b, 4, 1, nir_imm_int(b, POFF(ycc) + (int)(t * 48 + r * 16)));
      rgb[r] = nir_fsat(b, nir_fdot4(b, m, v));
   }
   return nir_vec4(b, rgb[0], rgb[1], rgb[2], nir_imm_float(b, 1.0f));
}

/* a + (b - a) * u + (c - b) * v, per channel */
static nir_def *
lerp3(nir_builder *b, nir_def *const c[3], nir_def *u, nir_def *v)
{
   return nir_fadd(b, nir_fadd(b, c[0], nir_fmul(b, nir_fsub(b, c[1], c[0]), u)), nir_fmul(b, nir_fsub(b, c[2], c[1]), v));
}

/* One axis of sample_ycc2p. 's': sample position in luma texels less 0.5. Out: the first of the two luma texels
 * (both exist), the weight of the second, the first of three chroma samples (all exist), and for either texel the
 * weights of the steps from chroma sample 0 to 1 and from 1 to 2. */
static void
ycc2p_axis(nir_builder *b, nir_def *s, nir_def *size, nir_def *ratio, nir_def *cmax, nir_def **l0, nir_def **w,
           nir_def **c0, nir_def *u[2], nir_def *v[2])
{
   nir_def *zero = nir_imm_float(b, 0.0f);
   /* both texels clamp to the edge: the same as the position clamped to [0, size - 1] */
   s = nir_fmin(b, nir_fmax(b, s, zero), nir_fadd_imm(b, size, -1.0));
   nir_def *f0 = nir_fmin(b, nir_ffloor(b, s), nir_fadd_imm(b, size, -2.0));
   *w = nir_fsub(b, s, f0);
   *l0 = nir_f2i32(b, f0);
   nir_def *pa = nir_fadd_imm(b, nir_fmul(b, nir_fadd_imm(b, f0, 0.5), ratio), -0.5);
   nir_def *p[2] = { pa, nir_fadd(b, pa, ratio) };
   nir_def *cf = nir_fmax(b, nir_fmin(b, nir_ffloor(b, pa), nir_fadd_imm(b, cmax, -2.0)), zero);
   *c0 = nir_f2i32(b, cf);
   for (int k = 0; k < 2; k++) {
      nir_def *q = nir_fsub(b, nir_fmin(b, nir_fmax(b, p[k], zero), cmax), cf);   /* 0 .. 2 */
      u[k] = nir_fmin(b, q, nir_imm_float(b, 1.0f));
      v[k] = nir_fmax(b, nir_fadd_imm(b, q, -1.0), zero);
   }
}

/* A bilinear sample of a 2-plane Y'CbCr texture: exactly sample() over fetch_ycc2p() - four RGB texels, each with
 * its own luma and its own interpolated chroma, saturated, then filtered - but the four texels share their reads.
 * They need 2 x 2 luma and 3 x 3 chroma samples: five reads of two words (three at 10 bit) instead of twenty. */
static nir_def *
sample_ycc2p(nir_builder *b, unsigned t, bool ten, nir_def *s, nir_def *tt, nir_def *pf, nir_def *pi)
{
   nir_def *cp = ubo_load(b, 4, 1, nir_imm_int(b, POFF(ycc2p) + (int)t * 16));
   nir_def *aoff = ubo_load(b, 1, 1, nir_imm_int(b, POFF(alpha_off) + (int)t * 4));
   nir_def *apitch = ubo_load(b, 1, 1, nir_imm_int(b, POFF(alpha_pitch) + (int)t * 4));
   nir_def *pitch = nir_channel(b, pi, 2), *last2 = nir_channel(b, pi, 3);
   nir_def *lx, *ly, *fx, *fy, *cx, *cy, *ux[2], *vx[2], *uy[2], *vy[2];
   ycc2p_axis(b, s, nir_channel(b, pf, 2), nir_channel(b, cp, 0), nir_channel(b, cp, 2), &lx, &fx, &cx, ux, vx);
   ycc2p_axis(b, tt, nir_channel(b, pf, 3), nir_channel(b, cp, 1), nir_channel(b, cp, 3), &ly, &fy, &cy, uy, vy);

   /* the map from codes, not from 0 .. 1, to RGB: one luma factor for all three, no Cb in R, no Cr in B (ycc2p_plain) */
   nir_def *m[3];
   for (unsigned r = 0; r < 3; r++)
      m[r] = ubo_load(b, 4, 1, nir_imm_int(b, POFF(ycc) + (int)(t * 48 + r * 16)));
   const double unit = 1.0 / (ten ? 1020.0 : 255.0);
   nir_def *my = nir_fmul_imm(b, nir_channel(b, m[0], 0), unit), *mrv = nir_fmul_imm(b, nir_channel(b, m[0], 2), unit);
   nir_def *mgu = nir_fmul_imm(b, nir_channel(b, m[1], 1), unit), *mgv = nir_fmul_imm(b, nir_channel(b, m[1], 2), unit);
   nir_def *mbu = nir_fmul_imm(b, nir_channel(b, m[2], 1), unit);

   /* luma[row][column] */
   nir_def *luma[2][2];
   nir_def *lb = ten ? nir_ishl_imm(b, lx, 1) : lx;
   nir_def *lw = nir_imin(b, nir_iand_imm(b, lb, ~3), last2);
   nir_def *k0 = nir_isub(b, lb, lw), *k1 = nir_iadd_imm(b, k0, ten ? 2 : 1);
   nir_def *row = nir_iadd(b, nir_imul(b, ly, pitch), lw);
   for (int r = 0; r < 2; r++) {
      nir_def *w = ubo_load(b, 2, 2 + t, r ? nir_iadd(b, row, pitch) : row);
      for (int c = 0; c < 2; c++) {
         nir_def *k = c ? k1 : k0;
         nir_def *x = nir_bcsel(b, nir_ilt_imm(b, k, 4), nir_channel(b, w, 0), nir_channel(b, w, 1));
         x = nir_ushr(b, x, nir_iand_imm(b, nir_ishl_imm(b, k, 3), 31));
         x = ten ? nir_iand_imm(b, nir_ushr_imm(b, x, 6), 1023) : nir_iand_imm(b, x, 255);
         luma[r][c] = nir_fmul(b, nir_u2f32(b, x), my);
      }
   }

   /* chroma: three rows, each brought to the two texel columns, then to the two texel rows */
   nir_def *h[2][3];
   nir_def *cb = nir_iadd(b, nir_iadd(b, aoff, nir_imul(b, cy, apitch)), nir_ishl_imm(b, cx, ten ? 2 : 1));
   nir_def *odd = ten ? NULL : nir_ine_imm(b, nir_iand_imm(b, cb, 2), 0);
   nir_def *cw = ten ? cb : nir_iand_imm(b, cb, ~3);
   for (int r = 0; r < 3; r++) {
      nir_def *c[3];
      nir_def *w = ubo_load(b, ten ? 3 : 2, 2 + t, cw);
      if (r < 2)
         cw = nir_iadd(b, cw, apitch);
      if (ten) {
         for (int k = 0; k < 3; k++) {
            nir_def *x = nir_channel(b, w, k);
            c[k] = nir_vec2(b, nir_u2f32(b, nir_iand_imm(b, nir_ushr_imm(b, x, 6), 1023)), nir_u2f32(b, nir_ushr_imm(b, x, 22)));
         }
      } else {
         nir_def *w0 = nir_channel(b, w, 0), *w1 = nir_channel(b, w, 1);
         nir_def *lo0 = nir_iand_imm(b, w0, 0xffff), *hi0 = nir_ushr_imm(b, w0, 16);
         nir_def *lo1 = nir_iand_imm(b, w1, 0xffff), *hi1 = nir_ushr_imm(b, w1, 16);
         nir_def *x[3] = { nir_bcsel(b, odd, hi0, lo0), nir_bcsel(b, odd, lo1, hi0), nir_bcsel(b, odd, hi1, lo1) };
         for (int k = 0; k < 3; k++)
            c[k] = nir_vec2(b, nir_u2f32(b, nir_iand_imm(b, x[k], 0xff)), nir_u2f32(b, nir_ushr_imm(b, x[k], 8)));
      }
      for (int k = 0; k < 2; k++)
         h[k][r] = lerp3(b, c, ux[k], vx[k]);
   }
   nir_def *line[2];
   for (int r = 0; r < 2; r++) {
      nir_def *px[2];
      for (int k = 0; k < 2; k++) {
         nir_def *c = lerp3(b, h[k], uy[r], vy[r]), *cbv = nir_channel(b, c, 0), *crv = nir_channel(b, c, 1), *rgb[3];
         rgb[0] = nir_fadd(b, nir_fmul(b, crv, mrv), nir_channel(b, m[0], 3));
         rgb[1] = nir_fadd(b, nir_fadd(b, nir_fmul(b, cbv, mgu), nir_channel(b, m[1], 3)),
                           nir_fmul(b, crv, mgv));
         rgb[2] = nir_fadd(b, nir_fmul(b, cbv, mbu), nir_channel(b, m[2], 3));
         for (unsigned i = 0; i < 3; i++)
            rgb[i] = nir_fsat(b, nir_fadd(b, rgb[i], luma[r][k]));
         px[k] = nir_vec3(b, rgb[0], rgb[1], rgb[2]);
      }
      line[r] = nir_flrp(b, px[0], px[1], fx);
   }
   nir_def *o = nir_flrp(b, line[0], line[1], fy);
   return nir_vec4(b, nir_channel(b, o, 0), nir_channel(b, o, 1), nir_channel(b, o, 2), nir_imm_float(b, 1.0f));
}

/* One texel of texture t at integer (x, y), clamped to the edge, as RGBA. */
static nir_def *
fetch(nir_builder *b, unsigned t, unsigned fmt, nir_def *x, nir_def *y, nir_def *w, nir_def *h, nir_def *pitch)
{
   x = nir_imin(b, nir_imax(b, x, nir_imm_int(b, 0)), nir_iadd_imm(b, w, -1));
   y = nir_imin(b, nir_imax(b, y, nir_imm_int(b, 0)), nir_iadd_imm(b, h, -1));
   nir_def *row = nir_imul(b, y, pitch);
   if (mfws_fmt_ycc_planes(fmt))
      return fetch_ycc2p(b, t, fmt == MFWS_FMT_X420, x, y, row);
   if (mfws_fmt_is_ycc((int)fmt))
      return fetch_ycc(b, t, fmt, x, row, w);
   if (fmt == MFWS_FMT_BGRA8 || fmt == MFWS_FMT_RGBA8) {
      nir_def *c = nir_unpack_unorm_4x8(b, ubo_load(b, 1, 2 + t, nir_iadd(b, row, nir_ishl_imm(b, x, 2))));
      if (fmt == MFWS_FMT_RGBA8)
         return c;
      /* memory is B G R A */
      return nir_vec4(b, nir_channel(b, c, 2), nir_channel(b, c, 1), nir_channel(b, c, 0), nir_channel(b, c, 3));
   }
   if (fmt == MFWS_FMT_XR10)
      return xr10_decode(b, ubo_load(b, 1, 2 + t, nir_iadd(b, row, nir_ishl_imm(b, x, 2))));
   if (fmt == MFWS_FMT_XR10_2P) {
      nir_def *w = ubo_load(b, 1, 2 + t, nir_iadd(b, row, nir_ishl_imm(b, x, 2)));
      nir_def *aoff = ubo_load(b, 1, 1, nir_imm_int(b, POFF(alpha_off) + (int)t * 4));
      nir_def *apitch = ubo_load(b, 1, 1, nir_imm_int(b, POFF(alpha_pitch) + (int)t * 4));
      nir_def *boff = nir_iadd(b, nir_iadd(b, aoff, nir_imul(b, y, apitch)), x);
      nir_def *aw = ubo_load(b, 1, 2 + t, nir_iand_imm(b, boff, ~3));
      nir_def *a8 = nir_iand_imm(b, nir_ushr(b, aw, nir_ishl_imm(b, nir_iand_imm(b, boff, 3), 3)), 0xff);
      const double k = 1.0 / 255.0;
      nir_def *col = nir_vec4(b, nir_fmul_imm(b, nir_u2f32(b, xr10_u8(b, w, 20)), k),
                              nir_fmul_imm(b, nir_u2f32(b, xr10_u8(b, w, 10)), k),
                              nir_fmul_imm(b, nir_u2f32(b, xr10_u8(b, w, 0)), k),
                              nir_fmul_imm(b, nir_u2f32(b, a8), k));
      return nir_bcsel(b, nir_ieq_imm(b, a8, 0), nir_imm_vec4(b, 0.0f, 0.0f, 0.0f, 0.0f), col);
   }
   if (fmt == MFWS_FMT_XR10_1P) {
      nir_def *w = ubo_load(b, 1, 2 + t, nir_iadd(b, row, nir_ishl_imm(b, x, 2)));
      nir_def *r8 = xr10_u8(b, w, 20), *g8 = xr10_u8(b, w, 10), *b8 = xr10_u8(b, w, 0);
      nir_def *blk = nir_iand(b, nir_iand(b, nir_ult(b, r8, nir_imm_int(b, 4)), nir_ult(b, g8, nir_imm_int(b, 4))),
                              nir_ult(b, b8, nir_imm_int(b, 4)));
      nir_def *trans = nir_ior(b, nir_ieq_imm(b, w, 0), blk);
      const double k = 1.0 / 255.0;
      nir_def *col = nir_vec4(b, nir_fmul_imm(b, nir_u2f32(b, r8), k), nir_fmul_imm(b, nir_u2f32(b, g8), k),
                              nir_fmul_imm(b, nir_u2f32(b, b8), k), nir_imm_float(b, 1.0f));
      return nir_bcsel(b, trans, nir_imm_vec4(b, 0.0f, 0.0f, 0.0f, 0.0f), col);
   }
   if (fmt == MFWS_FMT_RGBA16U) {
      nir_def *off = nir_iadd(b, row, nir_ishl_imm(b, x, 3));
      nir_def *w0 = ubo_load(b, 1, 2 + t, off);
      nir_def *w1 = ubo_load(b, 1, 2 + t, nir_iadd_imm(b, off, 4));
      const double k = 1.0 / 255.0;
      return nir_vec4(b, nir_fmul_imm(b, nir_u2f32(b, nir_iand_imm(b, nir_ushr_imm(b, w0, 8), 0xff)), k),
                      nir_fmul_imm(b, nir_u2f32(b, nir_iand_imm(b, nir_ushr_imm(b, w0, 24), 0xff)), k),
                      nir_fmul_imm(b, nir_u2f32(b, nir_iand_imm(b, nir_ushr_imm(b, w1, 8), 0xff)), k),
                      nir_fmul_imm(b, nir_u2f32(b, nir_iand_imm(b, nir_ushr_imm(b, w1, 24), 0xff)), k));
   }
   if (fmt == MFWS_FMT_RGBA16F || fmt == MFWS_FMT_RGBA16F_RAW) {
      nir_def *off = nir_iadd(b, row, nir_ishl_imm(b, x, 3));
      nir_def *lo = nir_unpack_half_2x16(b, ubo_load(b, 1, 2 + t, off));
      nir_def *hi = nir_unpack_half_2x16(b, ubo_load(b, 1, 2 + t, nir_iadd_imm(b, off, 4)));
      if (fmt == MFWS_FMT_RGBA16F_RAW)
         return nir_vec4(b, nir_channel(b, lo, 0), nir_channel(b, lo, 1),
                         nir_channel(b, hi, 0), nir_channel(b, hi, 1));
      /* WindowServer stores extended sRGB (already gamma-encoded) in RGBA16F;
       * clamp straight to [0,1] without applying lin_to_srgb8 (which caused a
       * compounding v^(1/2.4) washout feedback loop on pf=115 swapchains). */
      return nir_vec4(b, nir_fsat(b, nir_channel(b, lo, 0)), nir_fsat(b, nir_channel(b, lo, 1)),
                      nir_fsat(b, nir_channel(b, hi, 0)), nir_fsat(b, nir_channel(b, hi, 1)));
   }
   const unsigned bpp = fmt == MFWS_FMT_RG8 ? 2 : 1;
   nir_def *off = nir_iadd(b, row, bpp == 2 ? nir_ishl_imm(b, x, 1) : x);
   nir_def *word = ubo_load(b, 1, 2 + t, nir_iand_imm(b, off, ~3));
   nir_def *sh = nir_ishl_imm(b, nir_iand_imm(b, off, 3), 3);
   nir_def *bits = nir_ushr(b, word, sh);
   nir_def *v = nir_fmul_imm(b, nir_u2f32(b, nir_iand_imm(b, bits, 0xff)), 1.0 / 255.0);
   if (bpp == 1)
      return nir_vec4(b, v, v, v, v);
   nir_def *a = nir_fmul_imm(b, nir_u2f32(b, nir_iand_imm(b, nir_ushr_imm(b, bits, 8), 0xff)), 1.0 / 255.0);
   return nir_vec4(b, v, v, v, a);
}

#define KEY_ONEPASS (1ull << 60) /* the whole key of the pipeline that copies RT0 to RT1 */
static bool g_ycc_texels; /* KEY_YCC_TEXELS of the shader being built (build_fs, under g_lock) */
static nir_def *
sample(nir_builder *b, unsigned t, unsigned fmt, bool linear, nir_def *uv)
{
   nir_def *pf = ubo_load(b, 4, 1, nir_imm_int(b, (int)(t * 32)));
   nir_def *pi = ubo_load(b, 4, 1, nir_imm_int(b, (int)(t * 32 + 16)));
   nir_def *w = nir_channel(b, pi, 0), *h = nir_channel(b, pi, 1), *pitch = nir_channel(b, pi, 2);
   nir_def *s = nir_fmul(b, nir_channel(b, uv, 0), nir_channel(b, pf, 0));
   nir_def *tt = nir_fmul(b, nir_channel(b, uv, 1), nir_channel(b, pf, 1));
   if (!linear)
      return fetch(b, t, fmt, nir_f2i32(b, nir_ffloor(b, s)), nir_f2i32(b, nir_ffloor(b, tt)), w, h, pitch);
   s = nir_fadd_imm(b, s, -0.5);
   tt = nir_fadd_imm(b, tt, -0.5);
   if (mfws_fmt_ycc_planes(fmt) && !g_ycc_texels)
      return sample_ycc2p(b, t, fmt == MFWS_FMT_X420, s, tt, pf, pi);
   nir_def *fs0 = nir_ffloor(b, s), *ft0 = nir_ffloor(b, tt);
   nir_def *fx = nir_fsub(b, s, fs0), *fy = nir_fsub(b, tt, ft0);
   nir_def *x0 = nir_f2i32(b, fs0), *y0 = nir_f2i32(b, ft0);
   nir_def *x1 = nir_iadd_imm(b, x0, 1), *y1 = nir_iadd_imm(b, y0, 1);
   nir_def *c00 = fetch(b, t, fmt, x0, y0, w, h, pitch);
   nir_def *c10 = fetch(b, t, fmt, x1, y0, w, h, pitch);
   nir_def *c01 = fetch(b, t, fmt, x0, y1, w, h, pitch);
   nir_def *c11 = fetch(b, t, fmt, x1, y1, w, h, pitch);
   nir_def *top = nir_flrp(b, c00, c10, fx);
   nir_def *bot = nir_flrp(b, c01, c11, fx);
   return nir_flrp(b, top, bot, fy);
}

/* V3D samples tiled 2D textures. Convert coordinates to the copied
 * subrectangle before sampling. The 1/512 texel shift gives the same
 * subtexel rounding as the AIR sampler in mfcs.c. */
static nir_def *
blur_sample(nir_builder *b, uint64_t key, nir_def *uv)
{
   if (!KEY_BLUR_TMU(key))
      return sample(b, 0, KEY_FMT(key, 0), KEY_LIN(key, 0), uv);
   nir_def *scale = ubo_load(b, 2, 1, nir_imm_int(b, 0));
   nir_def *crop = ubo_load(b, 4, 1, nir_imm_int(b, POFF(blur_crop)));
   nir_def *xy = nir_fsub(b, nir_fmul(b, uv, scale), nir_channels(b, crop, 3));
   xy = nir_fmul(b, nir_fadd_imm(b, xy, 1.0 / 512.0), nir_channels(b, crop, 12));
   nir_tex_instr *t = nir_tex_instr_create(b->shader, 2);
   t->op = nir_texop_txl;
   t->sampler_dim = GLSL_SAMPLER_DIM_2D;
   t->coord_components = 2;
   t->dest_type = nir_type_float32;
   t->src[0] = nir_tex_src_for_ssa(nir_tex_src_coord, xy);
   t->src[1] = nir_tex_src_for_ssa(nir_tex_src_lod, nir_imm_float(b, 0));
   nir_def_init(&t->instr, &t->def, 4, 32);
   nir_builder_instr_insert(b, &t->instr);
   return &t->def;
}

static nir_def *
fetch_zero(nir_builder *b, unsigned t, unsigned fmt, nir_def *x, nir_def *y, nir_def *w, nir_def *h, nir_def *pitch)
{
   nir_def *oob = nir_ior(b, nir_ior(b, nir_ilt_imm(b, x, 0), nir_ige(b, x, w)),
                          nir_ior(b, nir_ilt_imm(b, y, 0), nir_ige(b, y, h)));
   return nir_bcsel(b, oob, nir_imm_vec4(b, 0.0f, 0.0f, 0.0f, 0.0f), fetch(b, t, fmt, x, y, w, h, pitch));
}

/* rv_cs_bilinear: zero-outside bilinear fetch at unnormalized texel coordinates (s, tt) */
static nir_def *
cs_bilinear(nir_builder *b, unsigned t, unsigned fmt, nir_def *s, nir_def *tt, nir_def *w, nir_def *h, nir_def *pitch)
{
   s = nir_fadd_imm(b, s, -0.5);
   tt = nir_fadd_imm(b, tt, -0.5);
   nir_def *fs0 = nir_ffloor(b, s), *ft0 = nir_ffloor(b, tt);
   nir_def *fx = nir_fsub(b, s, fs0), *fy = nir_fsub(b, tt, ft0);
   nir_def *x0 = nir_f2i32(b, fs0), *y0 = nir_f2i32(b, ft0);
   nir_def *x1 = nir_iadd_imm(b, x0, 1), *y1 = nir_iadd_imm(b, y0, 1);
   nir_def *c00 = fetch_zero(b, t, fmt, x0, y0, w, h, pitch);
   nir_def *c10 = fetch_zero(b, t, fmt, x1, y0, w, h, pitch);
   nir_def *c01 = fetch_zero(b, t, fmt, x0, y1, w, h, pitch);
   nir_def *c11 = fetch_zero(b, t, fmt, x1, y1, w, h, pitch);
   nir_def *top = nir_flrp(b, c00, c10, fx);
   nir_def *bot = nir_flrp(b, c01, c11, fx);
   return nir_flrp(b, top, bot, fy);
}

static nir_def *
splat(nir_builder *b, nir_def *v)
{
   return nir_vec4(b, v, v, v, v);
}

/* rv_edge_cov: clamp(d / px + 0.5) (a hard edge when px ~ 0) */
static nir_def *
edge_cov(nir_builder *b, nir_def *d, nir_def *px)
{
   nir_def *soft = nir_fsat(b, nir_fadd_imm(b, nir_fdiv(b, d, nir_fmax(b, px, nir_imm_float(b, 1e-9f))), 0.5));
   nir_def *hard = nir_bcsel(b, nir_fge_imm(b, d, 0.0), nir_imm_float(b, 1.0f), nir_imm_float(b, 0.0f));
   return nir_bcsel(b, nir_flt_imm(b, px, 1e-9), hard, soft);
}

/* pixel footprint of texcoord a: length(ddx(a), ddy(a)) (the stand-in's pu/pv) */
static nir_def *
footprint(nir_builder *b, nir_def *a)
{
   nir_def *dx = nir_ddx(b, a), *dy = nir_ddy(b, a);
   return nir_fsqrt(b, nir_fadd(b, nir_fmul(b, dx, dx), nir_fmul(b, dy, dy)));
}

/* rv_rr_gaussian: analytic rounded-rect shadow coverage, K = st[s][0..6] */
static nir_def *
rr_gaussian(nir_builder *b, nir_def *u, nir_def *v, unsigned s)
{
   nir_def *k0 = ubo_load(b, 4, 1, nir_imm_int(b, POFF(st) + (int)s * 48));
   nir_def *k1 = ubo_load(b, 4, 1, nir_imm_int(b, POFF(st) + (int)s * 48 + 16));
   nir_def *x = nir_fabs(b, u), *y = nir_fabs(b, v);
   nir_def *r = nir_fsqrt(b, nir_fadd(b, nir_fmul(b, x, x), nir_fmul(b, y, y)));
   nir_def *mn = nir_fmin(b, x, y), *mx = nir_fmax(b, x, y);
   nir_def *t = nir_bcsel(b, nir_flt_imm(b, mx, 1e-12), nir_imm_float(b, 0.0f), nir_fdiv(b, mn, mx));
   t = nir_fsat(b, t);
   nir_def *t2 = nir_fmul(b, t, t);
   nir_def *poly = nir_fadd(b, nir_fmul(b, nir_channel(b, k0, 0), t), nir_channel(b, k0, 1));
   poly = nir_fadd(b, nir_fmul(b, poly, t), nir_channel(b, k0, 2));
   poly = nir_fadd(b, nir_fmul(b, poly, t), nir_channel(b, k0, 3));
   poly = nir_fadd(b, nir_fmul(b, poly, t), nir_channel(b, k1, 0));
   nir_def *d = nir_fsub(b, nir_fadd_imm(b, r, -1.0), nir_fmul(b, nir_fmul(b, r, t2), poly));
   nir_def *g = nir_fadd(b, nir_fmul(b, nir_fmul(b, nir_fsub(b, nir_imm_float(b, 3.0f), nir_fmul_imm(b, t, 2.0)), t2),
                                     nir_channel(b, k1, 2)),
                         nir_channel(b, k1, 1));
   d = nir_fmul(b, d, g);
   nir_def *h = nir_fsat(b, nir_fadd_imm(b, nir_fmul_imm(b, d, 0.25), 0.5));
   nir_def *e = nir_fadd_imm(b, nir_fmul_imm(b, h, 4.0), -2.0), *e2 = nir_fmul(b, e, e);
   nir_def *q = nir_fadd_imm(b, nir_fmul_imm(b, e2, 0.0029545), -0.0344543);
   q = nir_fadd_imm(b, nir_fmul(b, q, e2), 0.1682129);
   q = nir_fadd_imm(b, nir_fmul(b, q, e2), -0.5605469);
   return nir_fsat(b, nir_fadd_imm(b, nir_fmul(b, q, e), 0.5));
}

/* Signed distance and normal for a rectangular input. */
static nir_def *
sdf_image(nir_builder *b, nir_def *u, nir_def *v)
{
   nir_def *a0 = ubo_load(b, 4, 1, nir_imm_int(b, POFF(st)));
   nir_def *a1 = ubo_load(b, 4, 1, nir_imm_int(b, POFF(st) + 16));
   nir_def *zero = nir_imm_float(b, 0.0f), *one = nir_imm_float(b, 1.0f);
   nir_def *ax = nir_fabs(b, u), *ay = nir_fabs(b, v);
   nir_def *sx = nir_bcsel(b, nir_fge_imm(b, u, 0.0), one, nir_imm_float(b, -1.0f));
   nir_def *sy = nir_bcsel(b, nir_fge_imm(b, v, 0.0), one, nir_imm_float(b, -1.0f));
   nir_def *r0, *r1, *r2;
   nir_def *qx = nir_fsub(b, ax, nir_channel(b, a0, 0));
   nir_def *qy = nir_fsub(b, ay, nir_channel(b, a0, 1));
   nir_def *qgt = nir_flt(b, qy, qx);
   r0 = nir_fmax(b, qx, qy);
   r1 = nir_bcsel(b, qgt, one, zero);
   r2 = nir_bcsel(b, qgt, zero, one);
   nir_def *n1x = nir_fmul(b, r1, sx), *n1y = nir_fmul(b, r2, sy);
   nir_def *a0y = nir_channel(b, a0, 1);
   nir_def *n2x = u;
   nir_def *n2y = nir_bcsel(b, nir_fneu(b, a0y, zero), nir_fdiv(b, nir_fmul(b, nir_channel(b, a0, 0), v), a0y), v);
   nir_def *l2 = nir_fadd(b, nir_fmul(b, n2x, n2x), nir_fmul(b, n2y, n2y));
   nir_def *il2 = nir_bcsel(b, nir_fgt_imm(b, l2, 0.0), nir_fdiv(b, one, nir_fsqrt(b, l2)), one);
   n2x = nir_fmul(b, n2x, il2); n2y = nir_fmul(b, n2y, il2);
   nir_def *rnd = nir_channel(b, a0, 3);
   nir_def *nx = nir_flrp(b, n1x, n2x, rnd), *ny = nir_flrp(b, n1y, n2y, rnd);
   nir_def *ln = nir_fadd(b, nir_fmul(b, nx, nx), nir_fmul(b, ny, ny));
   nir_def *iln = nir_bcsel(b, nir_fgt_imm(b, ln, 0.0), nir_fdiv(b, one, nir_fsqrt(b, ln)), one);
   nx = nir_fmul(b, nx, iln); ny = nir_fmul(b, ny, iln);
   nir_def *ox = nir_fadd(b, nir_fmul(b, nir_channel(b, a1, 0), nx), nir_fmul(b, nir_channel(b, a1, 1), ny));
   nir_def *oy = nir_fadd(b, nir_fmul(b, nir_channel(b, a1, 2), nx), nir_fmul(b, nir_channel(b, a1, 3), ny));
   return nir_vec4(b, r0, ox, oy, one);
}

/* rv_sdf_sample: stage-0 SDF sample -> vec4(d, nx, ny, a) */
static nir_def *
sdf_sample(nir_builder *b, uint64_t key, nir_def *uv0)
{
   const unsigned in = KEY_IN(key, 0);
   if (in == MFWS_IN_RSD)
      return sdf_image(b, nir_channel(b, uv0, 0), nir_channel(b, uv0, 1));
   nir_def *t = sample(b, 0, KEY_FMT(key, 0), KEY_LIN(key, 0), uv0);
   if (in == MFWS_IN_DFR) {
      nir_def *a = ubo_load(b, 4, 1, nir_imm_int(b, POFF(st)));
      return nir_vec4(b, nir_fadd(b, nir_fmul(b, nir_channel(b, a, 0), nir_channel(b, t, 0)), nir_channel(b, a, 1)),
                      nir_fadd(b, nir_fmul(b, nir_channel(b, a, 2), nir_channel(b, t, 1)), nir_channel(b, a, 3)),
                      nir_fadd(b, nir_fmul(b, nir_channel(b, a, 2), nir_channel(b, t, 2)), nir_channel(b, a, 3)),
                      nir_imm_float(b, 1.0f));
   }
   if (in == MFWS_IN_DFA) {
      nir_def *a = ubo_load(b, 2, 1, nir_imm_int(b, POFF(st)));
      return nir_vec4(b, nir_fadd(b, nir_fmul(b, nir_channel(b, a, 0), nir_channel(b, t, 3)), nir_channel(b, a, 1)),
                      nir_channel(b, t, 1), nir_channel(b, t, 2), nir_imm_float(b, 1.0f));
   }
   return t;
}

static nir_def *
sdf_rim_cov(nir_builder *b, nir_def *d, nir_def *fw, nir_def *w, nir_def *soft)
{
   nir_def *zero = nir_imm_float(b, 0.0f);
   fw = nir_fmax(b, fw, nir_imm_float(b, 1e-4f));
   nir_def *a = nir_fmul(b, nir_fsat(b, nir_fadd_imm(b, nir_fdiv(b, nir_fsub(b, w, d), fw), 0.5)),
                         nir_fsat(b, nir_fadd_imm(b, nir_fdiv(b, d, fw), 0.5)));
   nir_def *t = nir_bcsel(b, nir_fneu(b, w, zero),
                          nir_fsat(b, nir_fdiv(b, nir_fsub(b, d, nir_fmul_imm(b, fw, 0.25)), w)), zero);
   nir_def *e = nir_fadd_imm(b, nir_fmul_imm(b, nir_fsat(b, nir_fadd_imm(b, nir_fmul_imm(b, t, 0.5), 0.5)), 4.0), -2.0);
   nir_def *e2 = nir_fmul(b, e, e);
   nir_def *q = nir_fadd_imm(b, nir_fmul_imm(b, e2, 0.0029545), -0.0344543);
   q = nir_fadd_imm(b, nir_fmul(b, q, e2), 0.1682129);
   q = nir_fadd_imm(b, nir_fmul(b, q, e2), -0.5605469);
   nir_def *asoft = nir_fsat(b, nir_fmul(b, nir_fmul_imm(b, a, 2.0), nir_fadd_imm(b, nir_fmul(b, q, e), 0.5)));
   return nir_bcsel(b, nir_fneu(b, soft, zero), asoft, nir_fsat(b, a));
}

static nir_def *
dkf_band(nir_builder *b, nir_def *L, nir_def *fw, nir_def *W, nir_def *lit, nir_def *T, nir_def *soft)
{
   nir_def *zero = nir_imm_float(b, 0.0f), *one = nir_imm_float(b, 1.0f);
   nir_def *t = nir_bcsel(b, nir_fneu(b, W, zero), nir_fsat(b, nir_fdiv(b, L, W)), one);
   nir_def *f0 = nir_bcsel(b, nir_flt(b, t, one), one, zero);
   nir_def *f = nir_flrp(b, f0, nir_fsub(b, one, t), soft);
   nir_def *aa = nir_fmul(b, nir_fmul(b, nir_fsat(b, nir_fadd_imm(b, nir_fdiv(b, L, fw), 0.5)), f),
                          nir_fsat(b, nir_fadd_imm(b, nir_fdiv(b, nir_fsub(b, W, L), fw), 0.5)));
   nir_def *den = nir_fmax(b, nir_fsub(b, one, T), nir_imm_float(b, 1e-4f));
   return nir_fmul(b, aa, nir_fsat(b, nir_fdiv(b, nir_fsub(b, lit, T), den)));
}

static nir_def *
max3(nir_builder *b, nir_def *v)
{
   return nir_fmax(b, nir_fmax(b, nir_channel(b, v, 0), nir_channel(b, v, 1)), nir_channel(b, v, 2));
}

static nir_def *
with_alpha(nir_builder *b, nir_def *rgb, nir_def *a)
{
   return nir_vec4(b, nir_channel(b, rgb, 0), nir_channel(b, rgb, 1), nir_channel(b, rgb, 2), a);
}

/* ---- QuartzCore colour programs (UberShader::apply_color_opcode, fixed_frag_lph_cpf) ----
 * A video surface carries its primaries and transfer curve; QuartzCore converts it to the display's colour space
 * in the fragment shader, after Y'CbCr -> RGB and filtering: typically curve to linear (5), 3x3 matrix (1), curve
 * from linear (6). Curves work on |x| and give the sign back. p[] = 7 float4 per opcode. */
static nir_def *
cp_pow(nir_builder *b, nir_def *x, nir_def *y)
{
   /* log2 of 0 is never asked for; 2^-64 to any exponent used here is 0 in 10 bits */
   return nir_fpow(b, nir_fmax(b, x, nir_imm_float(b, 0x1p-64f)), y);
}

static nir_def *
cp_pow_imm(nir_builder *b, nir_def *x, float y)
{
   return cp_pow(b, x, nir_imm_floatN_t(b, y, 32));
}

static nir_def *
cp_sign(nir_builder *b, nir_def *x, nir_def *y) /* y with the sign of x */
{
   return nir_bcsel(b, nir_flt_imm(b, x, 0.0), nir_fneg(b, y), y);
}

static nir_def *
color_opcode(nir_builder *b, unsigned op, nir_def *c, int off)
{
#define P3(i) ubo_load(b, 3, 1, nir_imm_int(b, off + (i) * 16))
#define P4(i) ubo_load(b, 4, 1, nir_imm_int(b, off + (i) * 16))
#define PX() ubo_load(b, 1, 1, nir_imm_int(b, off))
   nir_def *x = nir_fabs(b, c);
   nir_def *zero = nir_imm_float(b, 0.0f);
   switch (op) {
   case 1: /* 3x3 matrix, columns, and bias */
      return nir_fadd(b, nir_fadd(b, nir_fmul(b, P3(0), nir_channel(b, c, 0)), nir_fmul(b, P3(1), nir_channel(b, c, 1))),
                      nir_fadd(b, nir_fmul(b, P3(2), nir_channel(b, c, 2)), P3(3)));
   case 2: return cp_sign(b, c, cp_pow(b, x, P3(0)));
   case 3:
   case 4: {
      nir_def *a = P3(1), *d = P3(2);
      nir_def *v = cp_pow(b, nir_fadd(b, nir_fmul(b, a, x), d), P3(0));
      nir_def *low = nir_flt(b, x, nir_fneg(b, nir_fdiv(b, d, a)));
      if (op == 3)
         return cp_sign(b, c, nir_bcsel(b, low, zero, v));
      nir_def *e = P3(3);
      return cp_sign(b, c, nir_bcsel(b, low, e, nir_fadd(b, v, e)));
   }
   case 5: {
      nir_def *v = cp_pow(b, nir_fadd(b, nir_fmul(b, P3(1), x), P3(2)), P3(0));
      return cp_sign(b, c, nir_bcsel(b, nir_flt(b, x, P3(4)), nir_fmul(b, P3(3), x), v));
   }
   case 6: {
      nir_def *v = cp_pow(b, nir_fadd(b, nir_fmul(b, P3(1), x), P3(2)), P3(0));
      return cp_sign(b, c, nir_bcsel(b, nir_flt(b, x, P3(4)), nir_fadd(b, nir_fmul(b, P3(3), x), P3(6)),
                                     nir_fadd(b, v, P3(5))));
   }
   case 13: { /* HLG signal -> scene linear, * p0.x */
      nir_def *hi = nir_fexp2(b, nir_fmul_imm(b, nir_fadd_imm(b, x, -0.5599107146263123), 5.5918164253234863 * M_LOG2E));
      hi = nir_fmul_imm(b, nir_fadd_imm(b, hi, 0.2846689224243164), 1.0 / 12.0);
      nir_def *lo = nir_fmul_imm(b, nir_fmul(b, x, x), 1.0 / 3.0);
      nir_def *v = nir_bcsel(b, nir_fgt_imm(b, x, 0.5), hi, lo);
      return nir_fmul(b, cp_sign(b, c, v), PX());
   }
   case 14: { /* p0.x * linear -> HLG signal */
      nir_def *v = nir_fmul(b, x, PX());
      nir_def *lo = nir_fsqrt(b, nir_fmul_imm(b, v, 3.0));
      nir_def *hi = nir_flog2(b, nir_fmax(b, nir_fadd_imm(b, nir_fmul_imm(b, v, 12.0), -0.2846689224243164),
                                          nir_imm_float(b, 0x1p-64f)));
      hi = nir_fadd_imm(b, nir_fmul_imm(b, hi, 0.17883276939392090 * M_LN2), 0.5599107146263123);
      return cp_sign(b, c, nir_bcsel(b, nir_fgt_imm(b, v, 1.0 / 12.0), hi, lo));
   }
   case 15: { /* PQ signal -> linear (1 = 10000 nits), * p0.x */
      nir_def *e = cp_pow_imm(b, x, 0x1.9f9b58p-7f /* 1/78.84 */);
      nir_def *q = nir_fdiv(b, nir_fadd_imm(b, e, -0.8359375),
                            nir_fadd_imm(b, nir_fmul_imm(b, e, -18.6875), 18.8515625));
      nir_def *v = nir_bcsel(b, nir_fgt_imm(b, q, 0.0), cp_pow_imm(b, q, 0x1.91c0aep+2f /* 1/0.1593 */), zero);
      v = nir_bcsel(b, nir_fge_imm(b, x, 1.0), nir_imm_float(b, 1.0f), v);
      return nir_fmul(b, cp_sign(b, c, v), PX());
   }
   case 16: { /* p0.x * linear -> PQ signal */
      nir_def *e = cp_pow_imm(b, nir_fmul(b, x, PX()), 0.1593020f);
      nir_def *q = nir_fdiv(b, nir_fadd_imm(b, nir_fmul_imm(b, e, 18.8515625), 0.8359375),
                            nir_fadd_imm(b, nir_fmul_imm(b, e, 18.6875), 1.0));
      return cp_sign(b, c, cp_pow_imm(b, q, 78.84375f));
   }
   case 17: { /* luminance scaling (HLG system gamma): c * p0.x * |dot((r, g, b, max), p1)|^p0.y */
      nir_def *p0 = P4(0), *p1 = P4(1);
      nir_def *l = nir_fadd(b, nir_fdot3(b, c, nir_channels(b, p1, 0x7)), nir_fmul(b, nir_channel(b, p1, 3), max3(b, c)));
      nir_def *f = cp_pow(b, nir_fmax(b, nir_fabs(b, l), nir_imm_float(b, 1e-4f)), nir_channel(b, p0, 1));
      return nir_fmul(b, c, nir_fmul(b, f, nir_channel(b, p0, 0)));
   }
   case 20: { /* tone curve on the largest channel: straight, quadratic Bezier, straight; then a power */
      nir_def *p0 = P4(0), *p1 = P4(1), *p2 = P4(2), *p3 = P4(3);
      nir_def *v = nir_fmul(b, c, nir_channel(b, p0, 0));
      nir_def *m = nir_fmax(b, max3(b, v), nir_imm_float(b, 1e-3f));
      nir_def *u = nir_fadd(b, nir_fmul(b, m, nir_channel(b, p0, 3)), nir_channel(b, p1, 0));
      u = nir_fmul(b, nir_fadd(b, nir_fsqrt(b, nir_fmax(b, u, zero)), nir_channel(b, p1, 1)), nir_channel(b, p1, 2));
      nir_def *w = nir_fsub(b, nir_imm_float(b, 1.0f), u);
      nir_def *mid = nir_fadd(b, nir_fmul(b, w, nir_channel(b, p2, 1)),
                              nir_fmul(b, nir_fmul_imm(b, nir_channel(b, p2, 2), 2.0), u));
      mid = nir_fadd(b, nir_fmul(b, mid, w), nir_fmul(b, nir_fmul(b, u, u), nir_channel(b, p2, 3)));
      nir_def *top = nir_fadd(b, nir_fmul(b, m, nir_channel(b, p3, 2)), nir_channel(b, p3, 1));
      nir_def *t = nir_bcsel(b, nir_flt(b, nir_channel(b, p0, 1), m), top, mid);
      t = nir_bcsel(b, nir_flt(b, m, nir_channel(b, p2, 0)), nir_fmul(b, m, nir_channel(b, p3, 0)), t);
      t = cp_pow(b, nir_fmul(b, t, nir_channel(b, p1, 3)), nir_channel(b, p3, 3));
      nir_def *lim = nir_channel(b, p0, 2);
      return nir_fmin(b, nir_fmul(b, v, nir_fdiv(b, nir_fmul(b, t, lim), m)), lim);
   }
   default: return c;
   }
#undef P3
#undef P4
#undef PX
}

/* Y'CbCr has alpha 1, so nothing has to be divided by it */
static nir_def *
color_program(nir_builder *b, uint64_t key, unsigned s, nir_def *t)
{
   const unsigned id = KEY_CPROG(key, s);
   if (!id)
      return t;
   const uint32_t prog = g_cprogs[id - 1];
   const int block = (int)PARAM_STRIDE * (s && KEY_CPROG(key, 0) ? 2 : 1);
   nir_def *c = nir_channels(b, t, 0x7);
   for (int k = 0; k < MFWS_CPROG_OPS; k++)
      c = color_opcode(b, (prog >> (5 * k)) & 31u, c, block + k * 7 * 16);
   if (KEY_CCLAMP(key, s))
      c = nir_fsat(b, c);
   return with_alpha(b, c, nir_channel(b, t, 3));
}

static nir_def *
stage_input(nir_builder *b, uint64_t key, unsigned s, nir_def *uv, nir_def *dst)
{
   const unsigned in = KEY_IN(key, s);
   nir_def *one = nir_imm_float(b, 1.0f), *zero = nir_imm_float(b, 0.0f);
   if (mfws_in_textured((int)in)) {
      nir_def *t = color_program(b, key, s, sample(b, s, KEY_FMT(key, s), KEY_LIN(key, s), uv));
      switch (in) {
      case MFWS_IN_XRG: return nir_vec4(b, nir_channel(b, t, 0), nir_channel(b, t, 1), nir_channel(b, t, 2), one);
      case MFWS_IN_AAAA: return splat(b, nir_channel(b, t, 3));
      case MFWS_IN_RRRR: return splat(b, nir_channel(b, t, 0));
      case MFWS_IN_GGGG: return splat(b, nir_channel(b, t, 1));
      case MFWS_IN_BBBB: return splat(b, nir_channel(b, t, 2));
      case MFWS_IN_INV: return nir_fsub(b, splat(b, one), t);
      case MFWS_IN_AAA1: {
         nir_def *a = nir_channel(b, t, 3);
         return nir_vec4(b, a, a, a, one);
      }
      case MFWS_IN_RRR1: {
         nir_def *r = nir_channel(b, t, 0);
         return nir_vec4(b, r, r, r, one);
      }
      case MFWS_IN_RRRG: {
         nir_def *r = nir_channel(b, t, 0);
         return nir_vec4(b, r, r, r, nir_channel(b, t, 1));
      }
      default: return t;
      }
   }
   nir_def *u = nir_channel(b, uv, 0), *v = nir_channel(b, uv, 1);
   switch (in) {
   case MFWS_IN_BLK: return nir_vec4(b, zero, zero, zero, one);
   case MFWS_IN_ZERO: return splat(b, zero);
   case MFWS_IN_DST: return dst;
   case MFWS_IN_CIR: {
      nir_def *r = nir_fsqrt(b, nir_fadd(b, nir_fmul(b, u, u), nir_fmul(b, v, v)));
      nir_def *p = nir_fmul_imm(b, nir_fadd(b, footprint(b, u), footprint(b, v)), 0.5);
      return splat(b, edge_cov(b, nir_fsub(b, one, r), p));
   }
   case MFWS_IN_SQR: {
      nir_def *cu = edge_cov(b, nir_fsub(b, one, nir_fabs(b, u)), footprint(b, u));
      nir_def *cv = edge_cov(b, nir_fsub(b, one, nir_fabs(b, v)), footprint(b, v));
      return splat(b, nir_fmul(b, cu, cv));
   }
   case MFWS_IN_RRG: return splat(b, rr_gaussian(b, u, v, s));
   case MFWS_IN_RSD: {
      /* rect_sdf_image distance, coverage sat(0.5 - d) */
      nir_def *a = ubo_load(b, 2, 1, nir_imm_int(b, POFF(st) + (int)s * 48));
      nir_def *d = nir_fmax(b, nir_fsub(b, nir_fabs(b, u), nir_channel(b, a, 0)),
                            nir_fsub(b, nir_fabs(b, v), nir_channel(b, a, 1)));
      return splat(b, nir_fsat(b, nir_fsub(b, nir_imm_float(b, 0.5f), d)));
   }
   case MFWS_IN_REF: {
      nir_def *fw = nir_fmax(b, nir_fmax(b, footprint(b, u), footprint(b, v)), nir_imm_float(b, 1e-4f));
      nir_def *d = nir_fsub(b, nir_fmax(b, nir_fabs(b, u), nir_fabs(b, v)), one);
      return splat(b, nir_fsat(b, nir_fsub(b, nir_imm_float(b, 0.5f), nir_fdiv(b, d, fw))));
   }
   default: return splat(b, one); /* WHT */
   }
}

/* rv_vcm_m: QuartzCore vibrant_color_matrix of premultiplied s, scaled by k2. Matrix at param offset off:
 * 5 float4 columns (input r, g, b, a, bias), then (P0, P1). */
static nir_def *
vcm(nir_builder *b, int off, nir_def *s, nir_def *k2, bool clamp_rgb)
{
   nir_def *a = nir_channel(b, s, 3);
   nir_def *ia = nir_frcp(b, nir_fmax(b, a, nir_imm_float(b, 1e-6f)));
   nir_def *o = ubo_load(b, 4, 1, nir_imm_int(b, off + 64));
   for (int i = 0; i < 4; i++) {
      nir_def *x = i == 3 ? a : nir_fmul(b, nir_channel(b, s, i), ia);
      o = nir_fadd(b, o, nir_fmul(b, ubo_load(b, 4, 1, nir_imm_int(b, off + i * 16)), x));
   }
   nir_def *fa = nir_fmul(b, nir_fsat(b, nir_channel(b, o, 3)), k2);
   nir_def *rgb = nir_fmul(b, nir_channels(b, o, 0x7), fa);
   nir_def *p = ubo_load(b, 2, 1, nir_imm_int(b, off + 80));
   nir_def *p0 = nir_channel(b, p, 0), *p1 = nir_channel(b, p, 1);
   nir_def *u = nir_fdiv(b, rgb, nir_fmax(b, fa, nir_imm_float(b, 1e-6f)));
   nir_def *m = max3(b, u);
   nir_def *scaled = nir_bcsel(b, nir_flt(b, p0, m), nir_fmul(b, u, nir_fdiv(b, p0, m)), u);
   nir_def *clamped = nir_fmin(b, nir_fmax(b, u, nir_imm_float(b, -0.75f)), p0);
   u = nir_bcsel(b, nir_fgt_imm(b, p1, 0.0), scaled, clamped);
   rgb = nir_bcsel(b, nir_fgt_imm(b, p0, 0.0), nir_fmul(b, u, fa), rgb);
   /* UberShader::vibrant_color_matrix_sover clamps only through (P0, P1); on unbounded-range targets
    * RGB may leave [0, a] (down to -0.75 a with P0 > 0, unlimited with P0 <= 0) */
   if (clamp_rgb) {
      rgb = nir_fmin(b, nir_fmax(b, rgb, nir_imm_float(b, 0.0f)), nir_fmin(b, fa, nir_imm_float(b, 1.0f)));
      return with_alpha(b, rgb, nir_fsat(b, fa));
   }
   /* vibrant_color_matrix_sover: v = (rgb a', a') * k2 with k2 (the stage result, e.g. a dkf highlight sum)
    * not clamped - k2 > 1 extrapolates past the matrix colour in the following sover */
   return with_alpha(b, rgb, fa);
}

static nir_def *round_rgba(nir_builder *b, nir_def *v);

/* rv_texfn (op IMG): c = stage 0, t = min(colour.a, 1), other = stage 1 or the destination (MIX) */
static nir_def *
texfn(nir_builder *b, unsigned tf, nir_def *c, nir_def *t, nir_def *other)
{
   nir_def *k0 = ubo_load(b, 4, 1, nir_imm_int(b, POFF(tf)));
   nir_def *a = nir_channel(b, c, 3);
   switch (tf) {
   case MFWS_TF_LUMC: {
      nir_def *ia = nir_frcp(b, nir_fmax(b, a, nir_imm_float(b, 1e-4f)));
      nir_def *u = nir_fmul(b, nir_channels(b, c, 0x7), ia);
      nir_def *l = nir_fsat(b, nir_fdot3(b, u, nir_imm_vec3(b, 0.2126f, 0.7152f, 0.0722f)));
      nir_def *y = nir_fadd(b, nir_fmul(b, nir_channel(b, k0, 0), l), nir_channel(b, k0, 1));
      y = nir_fadd(b, nir_fmul(b, y, l), nir_channel(b, k0, 2));
      y = nir_fsat(b, nir_fadd(b, nir_fmul(b, y, l), nir_channel(b, k0, 3)));
      nir_def *o = nir_fmul(b, nir_flrp(b, u, nir_vec3(b, y, y, y), t), a);
      return with_alpha(b, o, a);
   }
   case MFWS_TF_CM4: {
      /* The input already contains premultiplied RGBA. Alpha can contribute
       * to any output component, and the final column is a constant bias. */
      nir_def *sum = NULL;
      for (int i = 0; i < 4; ++i) {
         nir_def *column = ubo_load(b, 4, 1, nir_imm_int(b, POFF(hk) + i * 16));
         nir_def *term = round_rgba(b, nir_fmul(b, column, nir_channel(b, c, i)));
         sum = i ? round_rgba(b, nir_fadd(b, sum, term)) : term;
      }
      nir_def *bias = ubo_load(b, 4, 1, nir_imm_int(b, POFF(hk) + 64));
      sum = round_rgba(b, nir_fadd(b, sum, bias));
      return with_alpha(b, nir_channels(b, sum, 7), nir_fsat(b, nir_channel(b, sum, 3)));
   }
   case MFWS_TF_CM3: {
      nir_def *k1 = ubo_load(b, 4, 1, nir_imm_int(b, POFF(tf) + 16));
      nir_def *k2 = ubo_load(b, 4, 1, nir_imm_int(b, POFF(tf) + 32));
      /* o[i] = k[i] r + k[3+i] g + k[6+i] b + k[9+i] a */
      nir_def *cr = nir_vec3(b, nir_channel(b, k0, 0), nir_channel(b, k0, 1), nir_channel(b, k0, 2));
      nir_def *cg = nir_vec3(b, nir_channel(b, k0, 3), nir_channel(b, k1, 0), nir_channel(b, k1, 1));
      nir_def *cb = nir_vec3(b, nir_channel(b, k1, 2), nir_channel(b, k1, 3), nir_channel(b, k2, 0));
      nir_def *ca = nir_vec3(b, nir_channel(b, k2, 1), nir_channel(b, k2, 2), nir_channel(b, k2, 3));
      nir_def *o = nir_fmul(b, cr, nir_channel(b, c, 0));
      o = nir_fadd(b, o, nir_fmul(b, cg, nir_channel(b, c, 1)));
      o = nir_fadd(b, o, nir_fmul(b, cb, nir_channel(b, c, 2)));
      o = nir_fadd(b, o, nir_fmul(b, ca, a));
      return with_alpha(b, nir_fmul(b, o, t), nir_fmul(b, a, t));
   }
   case MFWS_TF_SDRN: {
      nir_def *p = nir_channel(b, k0, 0), *q = nir_channel(b, k0, 1);
      nir_def *rgb = nir_channels(b, c, 0x7);
      nir_def *m1 = nir_fmax(b, max3(b, rgb), a);
      nir_def *o1 = nir_fmul(b, rgb, nir_fdiv(b, a, nir_fmax(b, m1, nir_imm_float(b, 1e-4f))));
      nir_def *u = nir_fmul(b, rgb, nir_frcp(b, nir_fmax(b, a, nir_imm_float(b, 1e-4f))));
      nir_def *m = max3(b, u);
      nir_def *sc = nir_bcsel(b, nir_iand(b, nir_flt(b, p, m), nir_fgt_imm(b, m, 0.0)), nir_fdiv(b, p, m),
                              nir_imm_float(b, 1.0f));
      nir_def *o2 = nir_fmul(b, nir_fmul(b, u, sc), a);
      nir_def *o = nir_bcsel(b, nir_feq_imm(b, p, 1.0), o1, o2);
      return with_alpha(b, nir_bcsel(b, nir_fgt_imm(b, q, 0.0), o, rgb), a);
   }
   case MFWS_TF_MIX:
      return nir_flrp(b, c, other, nir_fsat(b, k0));
   case MFWS_TF_GAIN: {
      nir_def *g = nir_fmax(b, nir_channel(b, k0, 0), nir_imm_float(b, 0.0f));
      nir_def *rgb = nir_fmin(b, nir_fmul(b, nir_channels(b, c, 0x7), g), a);
      return with_alpha(b, rgb, a);
   }
   case MFWS_TF_CM3NB: {
      nir_def *k1 = ubo_load(b, 4, 1, nir_imm_int(b, POFF(tf) + 16));
      nir_def *k2 = ubo_load(b, 4, 1, nir_imm_int(b, POFF(tf) + 32));
      nir_def *cr = nir_vec3(b, nir_channel(b, k0, 0), nir_channel(b, k0, 1), nir_channel(b, k0, 2));
      nir_def *cg = nir_vec3(b, nir_channel(b, k0, 3), nir_channel(b, k1, 0), nir_channel(b, k1, 1));
      nir_def *cb = nir_vec3(b, nir_channel(b, k1, 2), nir_channel(b, k1, 3), nir_channel(b, k2, 0));
      nir_def *o = nir_fmul(b, cr, nir_channel(b, c, 0));
      o = nir_fadd(b, o, nir_fmul(b, cg, nir_channel(b, c, 1)));
      o = nir_fadd(b, o, nir_fmul(b, cb, nir_channel(b, c, 2)));
      return with_alpha(b, o, a);
   }
   default:
      return c;
   }
}

/* rv_blend_factor (Metal enums), f a uniform int */
static nir_def *
blend_factor(nir_builder *b, nir_def *f, nir_def *sc, nir_def *dc, nir_def *sa, nir_def *da)
{
   nir_def *one = nir_imm_float(b, 1.0f);
   nir_def *v[11] = { nir_imm_float(b, 0.0f), one, sc, nir_fsub(b, one, sc), sa, nir_fsub(b, one, sa), dc,
                      nir_fsub(b, one, dc), da, nir_fsub(b, one, da), nir_fmin(b, sa, nir_fsub(b, one, da)) };
   nir_def *r = one;
   for (int i = 10; i >= 0; i--)
      r = nir_bcsel(b, nir_ieq_imm(b, f, i), v[i], r);
   return r;
}

static nir_def *
blend_op(nir_builder *b, nir_def *op, nir_def *s, nir_def *d)
{
   nir_def *r = nir_fadd(b, s, d);
   r = nir_bcsel(b, nir_ieq_imm(b, op, 1), nir_fsub(b, s, d), r);
   r = nir_bcsel(b, nir_ieq_imm(b, op, 2), nir_fsub(b, d, s), r);
   r = nir_bcsel(b, nir_ieq_imm(b, op, 3), nir_fmin(b, s, d), r);
   r = nir_bcsel(b, nir_ieq_imm(b, op, 4), nir_fmax(b, s, d), r);
   return nir_fsat(b, r);
}

/* f32 -> f16 -> f32 */
static nir_def *
round_half(nir_builder *b, nir_def *v)
{
   return nir_channel(b, nir_unpack_half_2x16(b, nir_pack_half_2x16_split(b, v, nir_imm_float(b, 0.0f))), 0);
}

static nir_def *
round_rgba(nir_builder *b, nir_def *v)
{
   nir_def *lo = nir_unpack_half_2x16(b, nir_pack_half_2x16(b, nir_channels(b, v, 3)));
   nir_def *hi = nir_unpack_half_2x16(b, nir_pack_half_2x16(b, nir_channels(b, v, 12)));
   return nir_vec4(b, nir_channel(b, lo, 0), nir_channel(b, lo, 1),
                   nir_channel(b, hi, 0), nir_channel(b, hi, 1));
}

/* The final blend in the shader. */
static nir_def *
shader_blend(nir_builder *b, unsigned sb, nir_def *s, nir_def *d, bool raw_out)
{
   nir_def *one = nir_imm_float(b, 1.0f);
   nir_def *sa = nir_channel(b, s, 3), *da = nir_channel(b, d, 3);
   switch (sb) {
   case SB_SOVER: {
      nir_def *r = nir_fadd(b, s, nir_fmul(b, d, nir_fsub(b, one, nir_fsat(b, sa))));
      return raw_out ? r : nir_fsat(b, r);
   }
   case SB_STATE: {
      nir_def *st0 = ubo_load(b, 4, 1, nir_imm_int(b, POFF(blend)));
      nir_def *st1 = ubo_load(b, 2, 1, nir_imm_int(b, POFF(blend) + 16));
      nir_def *ch[4];
      for (int i = 0; i < 4; i++) {
         nir_def *sc = nir_channel(b, s, i), *dc = nir_channel(b, d, i);
         nir_def *fs = blend_factor(b, i == 3 ? nir_channel(b, st0, 3) : nir_channel(b, st0, 0), sc, dc, sa, da);
         nir_def *fd = blend_factor(b, i == 3 ? nir_channel(b, st1, 0) : nir_channel(b, st0, 1), sc, dc, sa, da);
         ch[i] = blend_op(b, i == 3 ? nir_channel(b, st1, 1) : nir_channel(b, st0, 2), nir_fmul(b, sc, fs),
                          nir_fmul(b, dc, fd));
      }
      return nir_vec4(b, ch[0], ch[1], ch[2], ch[3]);
   }
   case SB_PLUSD: {
      /* out = D (1 - Sa) + max(0, S - Sa + Sa D); a = Sa + Da - Sa Da */
      nir_def *sad = nir_fmul(b, d, sa);
      nir_def *t = nir_fmax(b, nir_fadd(b, nir_fsub(b, s, splat(b, sa)), sad), nir_imm_float(b, 0.0f));
      nir_def *o = nir_fmin(b, nir_fadd(b, nir_fsub(b, d, sad), t), one);
      nir_def *oa = nir_fsat(b, nir_fsub(b, nir_fadd(b, sa, da), nir_fmul(b, sa, da)));
      return nir_bcsel(b, nir_feq_imm(b, sa, 0.0), d, with_alpha(b, o, oa));
   }
   case SB_VCM: {
      nir_def *ok = ubo_load(b, 1, 1, nir_imm_int(b, POFF(bvcm_ok)));
      nir_def *v = vcm(b, POFF(bvcm), d, sa, false);
      nir_def *o = nir_fadd(b, v, nir_fmul(b, d, nir_fsub(b, one, nir_channel(b, v, 3))));
      /* the uber shader saturates only alpha after the sover */
      o = raw_out ? with_alpha(b, nir_channels(b, o, 0x7), nir_fsat(b, nir_channel(b, o, 3))) : nir_fsat(b, o);
      /* (8-bit targets: the store clamps, as the unorm attachment does for the uber shader) */
      return nir_bcsel(b, nir_ine_imm(b, ok, 0), o, d);
   }
   case SB_CDG: {
      /* rv_blend_cdg: ColorDodge premultiplied ("Bcdg") */
      nir_def *inv_s = nir_fsub(b, one, sa), *inv_d = nir_fsub(b, one, da);
      nir_def *sa2 = nir_fmul(b, sa, sa);
      nir_def *srgb = nir_channels(b, s, 0x7), *drgb = nir_channels(b, d, 0x7);
      nir_def *base = nir_fadd(b, nir_fmul(b, drgb, inv_s), nir_fmul(b, srgb, inv_d));
      nir_def *den = nir_fmax(b, nir_fsub(b, nir_vec3(b, sa, sa, sa), srgb), nir_imm_float(b, 1e-4f));
      nir_def *bb = nir_fmin(b, nir_fdiv(b, nir_fmul(b, drgb, sa2), den), sa);
      nir_def *oa = nir_fadd(b, nir_fadd(b, nir_fmul(b, da, inv_s), nir_fmul(b, sa, inv_d)), nir_fmul(b, sa, da));
      return nir_fsat(b, with_alpha(b, nir_fadd(b, base, bb), oa));
   }
   case SB_ADC: {
      nir_def *sum = round_rgba(b, nir_fadd(b, round_rgba(b, s), d));
      if (!raw_out)
         return nir_fsat(b, sum);
      /* All three channels share the headroom of the brightest destination component. */
      nir_def *peak = nir_fmax(b, nir_channel(b, d, 0),
                               nir_fmax(b, nir_channel(b, d, 1), nir_channel(b, d, 2)));
      nir_def *limit = nir_fmax(b, nir_imm_float(b, 1.1591796875f),
                                round_half(b, nir_fadd_imm(b, peak, 0.1590576171875f)));
      return with_alpha(b, nir_fmin(b, nir_channels(b, sum, 7), limit),
                        nir_fsat(b, nir_channel(b, sum, 3)));
   }
   case SB_DRK: {
      /* UberShader Darken (blend_function 30, "Bdrk"), premultiplied:
       * rgb = min(s Da, d Sa) + s (1 - Da) + d (1 - Sa); a = sat(Sa + Da - Sa Da) */
      nir_def *srgb = nir_channels(b, s, 0x7), *drgb = nir_channels(b, d, 0x7);
      nir_def *m = nir_fmin(b, nir_fmul(b, srgb, nir_vec3(b, da, da, da)), nir_fmul(b, drgb, nir_vec3(b, sa, sa, sa)));
      nir_def *rgb = nir_fadd(b, m, nir_fadd(b, nir_fmul(b, srgb, nir_fsub(b, one, da)),
                                                nir_fmul(b, drgb, nir_fsub(b, one, sa))));
      nir_def *oa = nir_fsat(b, nir_fsub(b, nir_fadd(b, sa, da), nir_fmul(b, sa, da)));
      return with_alpha(b, raw_out ? rgb : nir_fsat(b, rgb), oa);
   }
   case SB_SDFU: {
      /* rv_sdf_union(src, dst, sdf_k) */
      nir_def *k = ubo_load(b, 1, 1, nir_imm_int(b, POFF(sdf_k)));
      nir_def *empty = nir_feq_imm(b, da, 0.0);
      nir_def *d0 = nir_bcsel(b, empty, nir_imm_float(b, 10000.0f), nir_channel(b, d, 0));
      nir_def *d1 = nir_bcsel(b, empty, nir_imm_float(b, 0.0f), nir_channel(b, d, 1));
      nir_def *d2 = nir_bcsel(b, empty, nir_imm_float(b, 0.0f), nir_channel(b, d, 2));
      nir_def *s0 = nir_channel(b, s, 0), *s1 = nir_channel(b, s, 1), *s2 = nir_channel(b, s, 2);
      nir_def *dot = nir_fadd(b, nir_fmul(b, s1, d1), nir_fmul(b, s2, d2));
      nir_def *kk = nir_fmul(b, nir_fsat(b, nir_fsub(b, nir_imm_float(b, 0.5f), nir_fmul_imm(b, dot, 0.5))), k);
      nir_def *h_sm = nir_fsat(b, nir_fadd_imm(b, nir_fdiv(b, nir_fmul_imm(b, nir_fsub(b, d0, s0), 0.5),
                                                           nir_fmax(b, kk, nir_imm_float(b, 1e-9f))), 0.5));
      nir_def *h_hd = nir_bcsel(b, nir_flt(b, s0, d0), one, nir_imm_float(b, 0.0f));
      nir_def *h = nir_bcsel(b, nir_fgt_imm(b, kk, 0.0), h_sm, h_hd);
      nir_def *o0 = nir_fsub(b, nir_flrp(b, d0, s0, h), nir_fmul(b, kk, nir_fmul(b, h, nir_fsub(b, one, h))));
      return nir_vec4(b, o0, nir_flrp(b, d1, s1, h), nir_flrp(b, d2, s2, h), one);
   }
   default:
      return s;
   }
}

static nir_def *
tlb_dst(nir_builder *b, bool xr10, bool f16, bool xr2p, bool xr1p, bool raw_out)
{
   if (xr2p) {
      nir_def *w = nir_load_tlb_color_brcm(b, 1, 32, nir_imm_int(b, 0), .base = 0, .component = 0);
      nir_def *a8 = nir_iand_imm(b, nir_load_tlb_color_brcm(b, 1, 32, nir_imm_int(b, 1), .base = 0, .component = 0),
                                 0xff);
      const double k = 1.0 / 255.0;
      nir_def *col = nir_vec4(b, nir_fmul_imm(b, nir_u2f32(b, xr10_u8(b, w, 20)), k),
                              nir_fmul_imm(b, nir_u2f32(b, xr10_u8(b, w, 10)), k),
                              nir_fmul_imm(b, nir_u2f32(b, xr10_u8(b, w, 0)), k),
                              nir_fmul_imm(b, nir_u2f32(b, a8), k));
      return nir_bcsel(b, nir_ieq_imm(b, a8, 0), nir_imm_vec4(b, 0.0f, 0.0f, 0.0f, 0.0f), col);
   }
   if (xr1p) {
      nir_def *w = nir_load_tlb_color_brcm(b, 1, 32, nir_imm_int(b, 0), .base = 0, .component = 0);
      nir_def *r8 = xr10_u8(b, w, 20), *g8 = xr10_u8(b, w, 10), *b8 = xr10_u8(b, w, 0);
      nir_def *dark = nir_ior(b, nir_ieq_imm(b, w, 0),
                              nir_iand(b, nir_iand(b, nir_ult_imm(b, r8, 4), nir_ult_imm(b, g8, 4)),
                                       nir_ult_imm(b, b8, 4)));
      const double k = 1.0 / 255.0;
      nir_def *col = nir_vec4(b, nir_fmul_imm(b, nir_u2f32(b, r8), k),
                              nir_fmul_imm(b, nir_u2f32(b, g8), k),
                              nir_fmul_imm(b, nir_u2f32(b, b8), k), nir_imm_float(b, 1.0f));
      return nir_bcsel(b, dark, nir_imm_vec4(b, 0.0f, 0.0f, 0.0f, 0.0f), col);
   }
   if (xr10)
      return xr10_decode(b, nir_load_tlb_color_brcm(b, 1, 32, nir_imm_int(b, 0), .base = 0, .component = 0));
   nir_def *c[4];
   for (int i = 0; i < 4; i++)
      c[i] = nir_load_tlb_color_brcm(b, 1, 32, nir_imm_int(b, 0), .base = 0, .component = i);
   if (f16 && !raw_out)
      return nir_vec4(b, nir_fsat(b, c[0]), nir_fsat(b, c[1]), nir_fsat(b, c[2]), nir_fsat(b, c[3]));
   return nir_vec(b, c, 4);
}

static bool
key_reads_dst(uint64_t key)
{
   const unsigned op = KEY_OP(key);
   if (KEY_XR10(key) || KEY_SB(key) != SB_HW || op == MFWS_OP_BDS || op == MFWS_OP_VCM)
      return true;
   const bool st1 = op == MFWS_OP_MUA || op == MFWS_OP_M1A || op == MFWS_OP_PNC || op == MFWS_OP_BDS ||
                    op == MFWS_OP_BVC || op == MFWS_OP_LRP || op == MFWS_OP_ADD ||
                    (op == MFWS_OP_IMG && KEY_TF(key) == MFWS_TF_MIX);
   const bool st0 = op != MFWS_OP_COLOR && op != MFWS_OP_GLASS && op != MFWS_OP_BLUR && op != MFWS_OP_VBLUR &&
                    !(op == MFWS_OP_IMG && KEY_TF(key) == MFWS_TF_CMA);
   return (st0 && KEY_IN(key, 0) == MFWS_IN_DST) || (st1 && KEY_IN(key, 1) == MFWS_IN_DST);
}

/* rv_vblur_box: box average from the RGBA32F summed-area table in UBO 2 (tex[0]).
 * dp->tex[0].w/h hold satW/satH; dp->tex[0].pitch is (satW + 1) * 16. */
static nir_def *
vblur_box(nir_builder *b, nir_def *u, nir_def *v, nir_def *r)
{
   nir_def *pf = ubo_load(b, 4, 1, nir_imm_int(b, 0));
   nir_def *pi = ubo_load(b, 4, 1, nir_imm_int(b, 16));
   nir_def *w = nir_channel(b, pi, 0), *h = nir_channel(b, pi, 1), *pitch = nir_channel(b, pi, 2);
   nir_def *x = nir_fmul(b, u, nir_channel(b, pf, 0));
   nir_def *y = nir_fmul(b, v, nir_channel(b, pf, 1));
   nir_def *rp = nir_bcsel(b, nir_flt_imm(b, r, 2.0), nir_fadd_imm(b, nir_fmul_imm(b, r, 0.5), 1.0), r);
   nir_def *hw = nir_bcsel(b, nir_fge(b, nir_imm_float(b, 1.0f), rp), nir_imm_float(b, 0.5f),
                           nir_fmul_imm(b, rp, 1.5));
   nir_def *x0 = nir_f2i32(b, nir_ffloor(b, nir_fadd_imm(b, nir_fsub(b, x, hw), 0.5)));
   nir_def *x1 = nir_imax(b, x0, nir_f2i32(b, nir_ffloor(b, nir_fadd_imm(b, nir_fadd(b, x, hw), -0.5))));
   nir_def *y0 = nir_f2i32(b, nir_ffloor(b, nir_fadd_imm(b, nir_fsub(b, y, hw), 0.5)));
   nir_def *y1 = nir_imax(b, y0, nir_f2i32(b, nir_ffloor(b, nir_fadd_imm(b, nir_fadd(b, y, hw), -0.5))));
   nir_def *wm1 = nir_iadd_imm(b, w, -1), *hm1 = nir_iadd_imm(b, h, -1), *z = nir_imm_int(b, 0);
   x0 = nir_imin(b, nir_imax(b, x0, z), wm1);
   x1 = nir_imin(b, nir_imax(b, x1, z), wm1);
   y0 = nir_imin(b, nir_imax(b, y0, z), hm1);
   y1 = nir_imin(b, nir_imax(b, y1, z), hm1);
   nir_def *row0 = nir_imul(b, y0, pitch);
   nir_def *row1 = nir_imul(b, nir_iadd_imm(b, y1, 1), pitch);
   nir_def *col0 = nir_ishl_imm(b, x0, 4);
   nir_def *col1 = nir_ishl_imm(b, nir_iadd_imm(b, x1, 1), 4);
   nir_def *sa = ubo_load(b, 4, 2, nir_iadd(b, row0, col0));
   nir_def *sb = ubo_load(b, 4, 2, nir_iadd(b, row0, col1));
   nir_def *sc = ubo_load(b, 4, 2, nir_iadd(b, row1, col0));
   nir_def *sd = ubo_load(b, 4, 2, nir_iadd(b, row1, col1));
   nir_def *cnt = nir_imul(b, nir_iadd_imm(b, nir_isub(b, x1, x0), 1), nir_iadd_imm(b, nir_isub(b, y1, y0), 1));
   nir_def *sum = nir_fadd(b, nir_fsub(b, nir_fsub(b, sd, sb), sc), sa);
   return nir_fdiv(b, sum, nir_i2f32(b, cnt));
}

#include "mfws_hdr_backdrop.inc"

static nir_shader *
build_fs(uint64_t key)
{
   nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT, MFWS_NIR_OPTIONS, "mfws_fs");
   if (key == KEY_ONEPASS) {
      /* RT0 as it is in the tile buffer, to RT1: the same 16-bit floats a copy job reads from memory */
      nir_variable *c = nir_variable_create(b.shader, nir_var_shader_out, glsl_vec4_type(), "copy");
      c->data.location = FRAG_RESULT_DATA1;
      nir_store_var(&b, c, tlb_dst(&b, false, true, false, false, true), 0xf);
      return b.shader;
   }
   g_ycc_texels = KEY_YCC_TEXELS(key);
   const bool xr = KEY_XR10(key);
   const bool xr2p = KEY_XR2P(key);
   const bool xr1p = KEY_XR1P(key);
   const bool f16 = KEY_F16(key);
   /* QuartzCore's downsample / narrow / separable blur passes (MFWS_OP_BLUR) store their weighted tap
    * sum unclamped: the weights need not sum to 1 and the RGBA16F source may hold extended-range
    * values, so an RGBA16F target keeps values outside [0, 1] (downsample_blur_4 replay: 1.2 vs 1.0) */
   const bool raw_out = KEY_OP(key) == MFWS_OP_SDF_OUT || KEY_OP(key) == MFWS_OP_COPY_CLAMP ||
                        KEY_OP(key) == MFWS_OP_CS_CAP_DS || KEY_OP(key) == MFWS_OP_CS_BLUR ||
                        KEY_OP(key) == MFWS_OP_BLUR || KEY_OP(key) == MFWS_OP_HDR_BACKDROP_QUARTER ||
                        (f16 && KEY_UNB(key));
   nir_variable *iu = nir_variable_create(b.shader, nir_var_shader_in, glsl_vec4_type(), "v_uv");
   iu->data.location = VARYING_SLOT_VAR0;
   iu->data.interpolation = INTERP_MODE_SMOOTH;
   nir_variable *ic = nir_variable_create(b.shader, nir_var_shader_in, glsl_vec4_type(), "v_col");
   ic->data.location = VARYING_SLOT_VAR1;
   ic->data.interpolation = INTERP_MODE_SMOOTH;
   nir_variable *o = nir_variable_create(b.shader, nir_var_shader_out,
                                         xr ? glsl_uint_type() : glsl_vec4_type(),
                                         "color");
   o->data.location = FRAG_RESULT_DATA0;
   nir_variable *o1 = NULL;
   if (xr2p) {
      o1 = nir_variable_create(b.shader, nir_var_shader_out, glsl_uint_type(), "alpha");
      o1->data.location = FRAG_RESULT_DATA1;
   }
   nir_def *uv = nir_load_var(&b, iu);
   nir_def *col = nir_load_var(&b, ic);
   nir_def *uv0 = nir_channels(&b, uv, 0x3);
   nir_def *uv1 = nir_vec2(&b, nir_channel(&b, uv, 2), nir_channel(&b, uv, 3));
   nir_def *one = nir_imm_float(&b, 1.0f);
   nir_def *dst = key_reads_dst(key) ? tlb_dst(&b, xr, f16, xr2p, xr1p, raw_out) : NULL;
   nir_def *ma = nir_fmin(&b, nir_channel(&b, col, 3), one);
   nir_def *out;
   switch (KEY_OP(key)) {
   case MFWS_OP_IMG: {
      if (KEY_TF(key) == MFWS_TF_CMA) {
         nir_def *cs = nir_fsat(&b, col);
         nir_def *ca = nir_channel(&b, cs, 3);
         out = with_alpha(&b, nir_fmul(&b, nir_channels(&b, cs, 0x7), ca), ca);
         break;
      }
      nir_def *c = stage_input(&b, key, 0, uv0, dst);
      if (KEY_TF(key) == MFWS_TF_NONE)
         out = nir_fmul(&b, c, col);
      else
         out = texfn(&b, KEY_TF(key), c, nir_fmax(&b, ma, nir_imm_float(&b, 0.0f)),
                     KEY_TF(key) == MFWS_TF_MIX ? stage_input(&b, key, 1, uv1, dst) : NULL);
      break;
   }
   case MFWS_OP_MUA:
   case MFWS_OP_M1A: {
      nir_def *m = nir_channel(&b, stage_input(&b, key, 1, uv1, dst), 3);
      if (KEY_OP(key) == MFWS_OP_M1A)
         m = nir_fsub(&b, one, m);
      nir_def *tinted = nir_fmul(&b, stage_input(&b, key, 0, uv0, dst), col);
      out = nir_fmul(&b, KEY_SB(key) == SB_ADC ? round_rgba(&b, tinted) : tinted, splat(&b, m));
      break;
   }
   case MFWS_OP_SHADOW: {
      nir_def *z = nir_imm_float(&b, 0.0f);
      out = nir_vec4(&b, z, z, z, nir_channel(&b, stage_input(&b, key, 0, uv0, dst), 3));
      break;
   }
   case MFWS_OP_PNC: {
      nir_def *a0 = nir_channel(&b, stage_input(&b, key, 0, uv0, dst), 3);
      nir_def *a1 = nir_channel(&b, stage_input(&b, key, 1, uv1, dst), 3);
      out = nir_fmul(&b, col, splat(&b, nir_fmul(&b, a0, nir_fsub(&b, one, a1))));
      break;
   }
   case MFWS_OP_BDS: {
      nir_def *a0 = nir_channel(&b, stage_input(&b, key, 0, uv0, dst), 3);
      out = nir_flrp(&b, stage_input(&b, key, 1, uv1, dst), dst, a0);
      break;
   }
   case MFWS_OP_BVC:
   case MFWS_OP_VCM: {
      nir_def *c0 = stage_input(&b, key, 0, uv0, dst);
      nir_def *w = nir_fmul(&b, nir_channel(&b, c0, 3), nir_fmax(&b, ma, nir_imm_float(&b, 0.0f)));
      nir_def *x = KEY_OP(key) == MFWS_OP_BVC ? stage_input(&b, key, 1, uv1, dst) : dst;
      nir_def *ok = ubo_load(&b, 1, 1, nir_imm_int(&b, POFF(vcm_ok)));
      nir_def *faint = nir_fmul_imm(&b, KEY_OP(key) == MFWS_OP_BVC ? x : c0, 51.0 / 256.0);
      out = nir_bcsel(&b, nir_ine_imm(&b, ok, 0), vcm(&b, POFF(vcm), x, w, true), faint);
      break;
   }
   case MFWS_OP_GLASS: {
      /* frosted platter: light tint inside the rounded rect, brighter 1px rim */
      nir_def *g = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(glass)));
      nir_def *u = nir_channel(&b, uv0, 0), *v = nir_channel(&b, uv0, 1);
      nir_def *gr = nir_channel(&b, g, 2);
      nir_def *qx = nir_fsub(&b, nir_fabs(&b, u), nir_fsub(&b, nir_channel(&b, g, 0), gr));
      nir_def *qy = nir_fsub(&b, nir_fabs(&b, v), nir_fsub(&b, nir_channel(&b, g, 1), gr));
      nir_def *z = nir_imm_float(&b, 0.0f);
      nir_def *ox = nir_fmax(&b, qx, z), *oy = nir_fmax(&b, qy, z);
      nir_def *in = nir_fmin(&b, nir_fmax(&b, qx, qy), z);
      nir_def *d = nir_fsub(&b, nir_fadd(&b, nir_fsqrt(&b, nir_fadd(&b, nir_fmul(&b, ox, ox), nir_fmul(&b, oy, oy))), in),
                            gr);
      nir_def *aa = nir_fmax(&b, nir_fmax(&b, footprint(&b, u), footprint(&b, v)), nir_imm_float(&b, 1e-3f));
      nir_def *cov = nir_fsat(&b, nir_fsub(&b, nir_imm_float(&b, 0.5f), nir_fdiv(&b, d, aa)));
      nir_def *rim = nir_fmax(&b, nir_fsub(&b, one, nir_fabs(&b, nir_fadd_imm(&b, nir_fdiv(&b, d, aa), 1.0))), z);
      nir_def *okg = nir_ine_imm(&b, nir_channel(&b, g, 3), 0);
      cov = nir_bcsel(&b, okg, cov, one);
      rim = nir_bcsel(&b, okg, rim, z);
      nir_def *a = nir_fmul(&b, nir_fadd_imm(&b, nir_fmul_imm(&b, rim, 0.30), 0.16), cov);
      out = splat(&b, q8(&b, a));
      break;
   }
   case MFWS_OP_LRP: {
      nir_def *s0 = stage_input(&b, key, 0, uv0, dst);
      nir_def *s1 = stage_input(&b, key, 1, uv1, dst);
      out = nir_flrp(&b, s1, s0, nir_fsat(&b, nir_channel(&b, col, 3)));
      break;
   }
   case MFWS_OP_ADD: {
      nir_def *s0 = stage_input(&b, key, 0, uv0, dst);
      nir_def *s1 = stage_input(&b, key, 1, uv1, dst);
      out = nir_fsat(&b, nir_fadd(&b, s1, s0));
      break;
   }
   case MFWS_OP_SPL:
   case MFWS_OP_S1A: {
      nir_def *a0 = nir_channel(&b, stage_input(&b, key, 0, uv0, dst), 3);
      if (KEY_OP(key) == MFWS_OP_S1A)
         a0 = nir_fsub(&b, one, a0);
      out = nir_fmul(&b, col, splat(&b, a0));
      break;
   }
   case MFWS_OP_BLUR: {
      /* Looped multi-tap blur (1..8 taps via dp->cs_n; 1 pipeline for all tap counts, ~3 ms compile).
       * sym 1: every tap is also sampled at -offset; sym 2: at all four (+-du, +-dv) (same weight). */
      const bool div_a = (KEY_EXTRA(key) & 1u) != 0u;
      const unsigned sym = (KEY_EXTRA(key) >> 1) & 3u;
      nir_def *cnt = ubo_load(&b, 1, 1, nir_imm_int(&b, POFF(cs_n)));
      nir_variable *vk = nir_local_variable_create(b.impl, glsl_int_type(), "bl_k");
      nir_variable *vacc = nir_local_variable_create(b.impl, glsl_vec4_type(), "bl_acc");
      nir_store_var(&b, vk, nir_imm_int(&b, 0), 0x1);
      nir_store_var(&b, vacc, nir_imm_vec4(&b, 0.0f, 0.0f, 0.0f, 0.0f), 0xf);
      nir_loop *lp = nir_push_loop(&b);
      nir_def *k = nir_load_var(&b, vk);
      nir_break_if(&b, nir_ige(&b, k, cnt));
      nir_def *off = ubo_load(&b, 2, 1, nir_iadd_imm(&b, nir_ishl_imm(&b, k, 3), POFF(blur_off)));
      nir_def *wk = ubo_load(&b, 1, 1, nir_iadd_imm(&b, nir_ishl_imm(&b, k, 2), POFF(blur_w)));
      nir_def *c = blur_sample(&b, key, nir_fadd(&b, uv0, off));
      if (sym == 1u) {
         c = nir_fadd(&b, c, blur_sample(&b, key, nir_fsub(&b, uv0, off)));
      } else if (sym == 2u) {
         nir_def *ox = nir_channel(&b, off, 0), *oy = nir_channel(&b, off, 1);
         c = nir_fadd(&b, c, blur_sample(&b, key, nir_fadd(&b, uv0, nir_vec2(&b, ox, nir_fneg(&b, oy)))));
         c = nir_fadd(&b, c, blur_sample(&b, key, nir_fadd(&b, uv0, nir_vec2(&b, nir_fneg(&b, ox), oy))));
         c = nir_fadd(&b, c, blur_sample(&b, key, nir_fsub(&b, uv0, off)));
      }
      nir_store_var(&b, vacc, nir_fadd(&b, nir_load_var(&b, vacc), nir_fmul(&b, c, wk)), 0xf);
      nir_store_var(&b, vk, nir_iadd_imm(&b, k, 1), 0x1);
      nir_pop_loop(&b, lp);
      nir_def *acc = nir_load_var(&b, vacc);
      if (div_a) {
         nir_def *inv = nir_fdiv(&b, one, nir_fmax(&b, nir_channel(&b, acc, 3), nir_imm_float(&b, 0.001f)));
         acc = nir_fmul(&b, acc, inv);
      }
      nir_def *edr = ubo_load(&b, 1, 1, nir_imm_int(&b, POFF(blur_edr)));
      out = with_alpha(&b, nir_fmul(&b, nir_channels(&b, acc, 0x7), edr), nir_channel(&b, acc, 3));
      break;
   }
   case MFWS_OP_VBLUR: {
      const unsigned ex = KEY_EXTRA(key);
      const unsigned div = ex & 3u;
      const bool fill = (ex >> 2) & 1u;
      nir_def *u0 = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(vb)));
      nir_def *u1 = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(vb) + 16));
      nir_def *u2 = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(vb) + 32));
      nir_def *edr = ubo_load(&b, 1, 1, nir_imm_int(&b, POFF(vb_edr)));
      nir_def *mx = one, *my = one;
      if (KEY_IN(key, 1) == MFWS_IN_TEX) {
         nir_def *m = sample(&b, 1, KEY_FMT(key, 1), KEY_LIN(key, 1), uv1);
         mx = fill ? nir_channel(&b, m, 0) : nir_channel(&b, m, 3);
         my = fill ? nir_channel(&b, m, 1) : nir_channel(&b, m, 3);
      }
      nir_def *r = nir_fmul(&b, nir_channel(&b, u0, 0), nir_fsat(&b, mx));
      nir_def *wy = nir_fsat(&b, my);
      nir_def *su = nir_channel(&b, uv0, 0), *sv = nir_channel(&b, uv0, 1);
      nir_def *c = vblur_box(&b, su, sv, r);
      if (div == 2u) {
         nir_def *n = vblur_box(&b, su, nir_fadd(&b, sv, nir_channel(&b, u0, 3)), r);
         nir_def *k = nir_fdiv(&b, one, nir_fmax(&b, nir_channel(&b, n, 3), nir_imm_float(&b, 0.001f)));
         c = nir_fmul(&b, c, k);
      } else if (div == 1u) {
         nir_def *k = nir_fdiv(&b, one, nir_fmax(&b, nir_channel(&b, c, 3), nir_imm_float(&b, 0.001f)));
         c = with_alpha(&b, nir_fmul(&b, nir_channels(&b, c, 0x7), k), one);
      }
      if (fill) {
         nir_def *f = vblur_box(&b, su, sv, nir_channel(&b, u2, 0));
         nir_def *ca = nir_channel(&b, c, 3);
         nir_def *ia = nir_fdiv(&b, one, nir_fmax(&b, ca, nir_imm_float(&b, 1e-4f)));
         nir_def *dk = nir_fmul(&b, nir_channel(&b, u2, 1), wy);
         nir_def *lt = nir_fmul(&b, nir_channel(&b, u2, 2), wy);
         nir_def *nm = nir_fsat(&b, nir_fmul(&b, nir_channel(&b, u2, 3), wy));
         nir_def *un = nir_fmul(&b, nir_channels(&b, c, 0x7), ia);
         // Recover straight color from the fill sample independently of
         // the smaller window. Its padding contributes zero coverage.
         nir_def *fa = nir_fmax(&b, nir_channel(&b, f, 3), nir_imm_float(&b, 1e-4f));
         nir_def *frgb = nir_fdiv(&b, nir_channels(&b, f, 0x7), fa);
         nir_def *lo = nir_fmin(&b, un, frgb);
         nir_def *hi = nir_fmax(&b, un, frgb);
         nir_def *wun = nir_fsub(&b, one, nir_fadd(&b, dk, lt));
         nir_def *x = nir_fadd(&b, nir_fadd(&b, nir_fmul(&b, lo, dk), nir_fmul(&b, hi, lt)), nir_fmul(&b, un, wun));
         x = nir_flrp(&b, x, frgb, nm);
         c = with_alpha(&b, nir_fmul(&b, x, ca), ca);
      }
      nir_def *fade = nir_fsat(&b, nir_fadd(&b, nir_fmul(&b, nir_channel(&b, u1, 2), r), nir_channel(&b, u1, 3)));
      out = with_alpha(&b, nir_fmul(&b, nir_channels(&b, c, 0x7), nir_fmul(&b, fade, edr)),
                       nir_fmul(&b, nir_channel(&b, c, 3), fade));
      break;
   }
   case MFWS_OP_SDF_OUT:
      out = sdf_sample(&b, key, uv0);
      break;
   case MFWS_OP_SDF_RIM: {
      nir_def *hk0 = ubo_load(&b, 2, 1, nir_imm_int(&b, POFF(hk)));
      const unsigned in0 = KEY_IN(key, 0);
      nir_def *u = nir_channel(&b, uv0, 0), *v = nir_channel(&b, uv0, 1);
      nir_def *d, *fw;
      if (in0 == MFWS_IN_REF) {
         d = nir_fsub(&b, nir_fmax(&b, nir_fabs(&b, u), nir_fabs(&b, v)), one);
         fw = nir_fadd(&b, nir_fabs(&b, nir_ddx(&b, d)), nir_fabs(&b, nir_ddy(&b, d)));
      } else {
         nir_def *sd = sdf_sample(&b, key, uv0);
         nir_def *su = u, *sv = v;
         if (in0 == MFWS_IN_TEX) {
            nir_def *pf = ubo_load(&b, 2, 1, nir_imm_int(&b, 0));
            su = nir_fmul(&b, u, nir_channel(&b, pf, 0));
            sv = nir_fmul(&b, v, nir_channel(&b, pf, 1));
         }
         fw = nir_fmul_imm(&b, nir_fadd(&b, nir_fadd(&b, nir_fabs(&b, nir_ddx(&b, su)), nir_fabs(&b, nir_ddy(&b, su))),
                                        nir_fadd(&b, nir_fabs(&b, nir_ddx(&b, sv)), nir_fabs(&b, nir_ddy(&b, sv)))),
                           0.5);
         d = nir_channel(&b, sd, 0);
      }
      nir_def *cov = sdf_rim_cov(&b, d, fw, nir_channel(&b, hk0, 0), nir_channel(&b, hk0, 1));
      nir_demote_if(&b, nir_fge(&b, nir_imm_float(&b, 0.0f), cov));
      out = nir_fmul(&b, col, splat(&b, cov));
      break;
   }
   case MFWS_OP_SDF_DKF: {
      nir_def *sd = sdf_sample(&b, key, uv0);
      nir_def *U0 = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(hk) + 0));
      nir_def *U1 = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(hk) + 16));
      nir_def *U2 = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(hk) + 32));
      nir_def *U3 = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(hk) + 48));
      nir_def *U4 = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(hk) + 64));
      nir_def *U5 = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(hk) + 80));
      nir_def *U6 = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(hk) + 96));
      nir_def *zero = nir_imm_float(&b, 0.0f);
      nir_def *nx = nir_channel(&b, sd, 1), *ny = nir_channel(&b, sd, 2);
      nir_def *nl = nir_fsqrt(&b, nir_fadd(&b, nir_fmul(&b, nx, nx), nir_fmul(&b, ny, ny)));
      nir_def *inv = nir_bcsel(&b, nir_fgt_imm(&b, nl, 1e-6), nir_fdiv(&b, one, nl), zero);
      nir_def *nsc = nir_bcsel(&b, nir_fneu(&b, nir_channel(&b, U4, 2), zero), inv, one);
      nir_def *L = nir_fmul(&b, nir_fsub(&b, nir_fneg(&b, nir_channel(&b, sd, 0)), nir_channel(&b, U2, 3)), nsc);
      nir_def *lit = nir_fmul(&b, nir_fadd(&b, nir_fmul(&b, nir_channel(&b, U0, 3), nx),
                                           nir_fmul(&b, nir_channel(&b, U1, 0), ny)), inv);
      /* sdf_diffuse_kf_highlight: band anti-aliasing width = fwidth(L) of the (normalised) distance */
      nir_def *fw = nir_fmax(&b, nir_fadd(&b, nir_fabs(&b, nir_ddx(&b, L)), nir_fabs(&b, nir_ddy(&b, L))),
                             nir_imm_float(&b, 1e-4f));
      nir_def *soft = nir_channel(&b, U2, 2);
      nir_def *h0 = dkf_band(&b, L, fw, nir_channel(&b, U0, 0), lit, nir_channel(&b, U0, 1), soft);
      nir_def *h1 = dkf_band(&b, L, fw, nir_channel(&b, U1, 1), nir_fneg(&b, lit), nir_channel(&b, U1, 2), soft);
      nir_def *h2 = dkf_band(&b, L, fw, nir_channel(&b, U3, 0), lit, nir_channel(&b, U3, 1), one);
      nir_def *h3 = dkf_band(&b, L, fw, nir_channel(&b, U3, 3), nir_fneg(&b, lit), nir_channel(&b, U4, 0), one);
      nir_def *hsum = nir_fadd(&b, nir_fadd(&b, h0, h1), nir_fadd(&b, h2, h3));
      nir_demote_if(&b, nir_ior(&b, nir_flt_imm(&b, hsum, 1e-4), nir_flt_imm(&b, L, -5.0)));
      nir_def *g0 = nir_fdiv(&b, h0, nir_fmax(&b, nir_fsub(&b, nir_fadd(&b, one, nir_channel(&b, U0, 2)),
                                                           nir_fmul(&b, nir_channel(&b, U0, 2), h0)),
                                              nir_imm_float(&b, 1e-4f)));
      nir_def *g1 = nir_fdiv(&b, h1, nir_fmax(&b, nir_fsub(&b, nir_fadd(&b, one, nir_channel(&b, U1, 3)),
                                                           nir_fmul(&b, nir_channel(&b, U1, 3), h1)),
                                              nir_imm_float(&b, 1e-4f)));
      nir_def *g2 = nir_fdiv(&b, h2, nir_fmax(&b, nir_fsub(&b, nir_fadd(&b, one, nir_channel(&b, U3, 2)),
                                                           nir_fmul(&b, nir_channel(&b, U3, 2), h2)),
                                              nir_imm_float(&b, 1e-4f)));
      nir_def *g3 = nir_fdiv(&b, h3, nir_fmax(&b, nir_fsub(&b, nir_fadd(&b, one, nir_channel(&b, U4, 1)),
                                                           nir_fmul(&b, nir_channel(&b, U4, 1), h3)),
                                              nir_imm_float(&b, 1e-4f)));
      nir_def *gk = nir_fadd(&b, g0, g2), *gf = nir_fadd(&b, g1, g3);
      out = nir_fadd(&b, nir_fmul(&b, U5, gk), nir_fmul(&b, U6, gf));
      break;
   }
   case MFWS_OP_COPY_CLAMP: {
      const unsigned mode = KEY_EXTRA(key) & 7u; /* 5 = mode 1 with a full-texture rect */
      nir_def *pi = ubo_load(&b, 4, 1, nir_imm_int(&b, 16));
      nir_def *w = nir_channel(&b, pi, 0), *h = nir_channel(&b, pi, 1), *pitch = nir_channel(&b, pi, 2);
      nir_def *rc = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(copy_rc)));
      nir_def *u = nir_channel(&b, uv0, 0), *v = nir_channel(&b, uv0, 1);
      if (mode == 5u) {
         /* fetch already clamps both integer coordinates to the texture.
          * A second, identical clamp and an outside test cannot affect it. */
         out = fetch(&b, 0, KEY_FMT(key, 0), nir_f2i32(&b, nir_ffloor(&b, u)),
                     nir_f2i32(&b, nir_ffloor(&b, v)), w, h, pitch);
         break;
      }
      if (mode == 4u) {
         u = nir_fmin(&b, nir_fmax(&b, u, nir_channel(&b, rc, 0)), nir_channel(&b, rc, 2));
         v = nir_fmin(&b, nir_fmax(&b, v, nir_channel(&b, rc, 1)), nir_channel(&b, rc, 3));
         out = cs_bilinear(&b, 0, KEY_FMT(key, 0), u, v, w, h, pitch);
         break;
      }
      nir_def *ix, *iy;
      nir_def *miss = nir_imm_false(&b);
      if (mode == 3u) {
         u = nir_fmin(&b, nir_fmax(&b, u, nir_channel(&b, rc, 0)), nir_channel(&b, rc, 2));
         v = nir_fmin(&b, nir_fmax(&b, v, nir_channel(&b, rc, 1)), nir_channel(&b, rc, 3));
         ix = nir_f2i32(&b, nir_ffloor(&b, u));
         iy = nir_f2i32(&b, nir_ffloor(&b, v));
      } else {
         ix = nir_f2i32(&b, nir_ffloor(&b, u));
         iy = nir_f2i32(&b, nir_ffloor(&b, v));
         nir_def *rx0 = nir_f2i32(&b, nir_channel(&b, rc, 0));
         nir_def *ry0 = nir_f2i32(&b, nir_channel(&b, rc, 1));
         nir_def *rx1 = nir_f2i32(&b, nir_channel(&b, rc, 2));
         nir_def *ry1 = nir_f2i32(&b, nir_channel(&b, rc, 3));
         if (mode == 0u) {
            miss = nir_ior(&b, nir_ior(&b, nir_ilt(&b, ix, rx0), nir_ilt(&b, rx1, ix)),
                           nir_ior(&b, nir_ilt(&b, iy, ry0), nir_ilt(&b, ry1, iy)));
         } else {
            if (mode == 2u) {
               nir_def *in_rc = nir_iand(&b, nir_iand(&b, nir_ige(&b, ix, rx0), nir_ige(&b, rx1, ix)),
                                         nir_iand(&b, nir_ige(&b, iy, ry0), nir_ige(&b, ry1, iy)));
               nir_def *mx = nir_bcsel(&b, nir_ilt(&b, ix, rx0), nir_isub(&b, nir_ishl_imm(&b, rx0, 1), ix), ix);
               mx = nir_bcsel(&b, nir_ilt(&b, rx1, mx), nir_isub(&b, nir_ishl_imm(&b, rx1, 1), mx), mx);
               nir_def *my = nir_bcsel(&b, nir_ilt(&b, iy, ry0), nir_isub(&b, nir_ishl_imm(&b, ry0, 1), iy), iy);
               my = nir_bcsel(&b, nir_ilt(&b, ry1, my), nir_isub(&b, nir_ishl_imm(&b, ry1, 1), my), my);
               ix = nir_bcsel(&b, in_rc, ix, mx);
               iy = nir_bcsel(&b, in_rc, iy, my);
            }
            ix = nir_imin(&b, nir_imax(&b, ix, rx0), rx1);
            iy = nir_imin(&b, nir_imax(&b, iy, ry0), ry1);
         }
      }
      nir_def *c = fetch_zero(&b, 0, KEY_FMT(key, 0), ix, iy, w, h, pitch);
      out = nir_bcsel(&b, miss, nir_imm_vec4(&b, 0.0f, 0.0f, 0.0f, 0.0f), c);
      break;
   }
   case MFWS_OP_GLASS_TEX: {
      /* Texture-backed Liquid Glass (RV_FS_GLASS_TEX): tex[1] = SDF, optional tex[0] = backdrop,
       * optional GlassBackgroundUniforms face_cm0..2 / face_opacity / max_luma_complement. */
      const bool has_t0 = (KEY_EXTRA(key) & 1u) != 0u;
      const bool cm_ok = (KEY_EXTRA(key) & 2u) != 0u;
      const bool has_mlc = (KEY_EXTRA(key) & 4u) != 0u;
      nir_def *sd = sample(&b, 1, KEY_FMT(key, 1), KEY_LIN(key, 1), uv1);
      nir_def *pf1 = ubo_load(&b, 4, 1, nir_imm_int(&b, 32));
      nir_def *sx = nir_fmul(&b, footprint(&b, nir_channel(&b, uv1, 0)), nir_channel(&b, pf1, 2));
      nir_def *sy = nir_fmul(&b, footprint(&b, nir_channel(&b, uv1, 1)), nir_channel(&b, pf1, 3));
      nir_def *aa = nir_fmax(&b, nir_fmax(&b, sx, sy), nir_imm_float(&b, 0.5f));
      nir_def *d_aa = nir_fdiv(&b, nir_channel(&b, sd, 0), aa);
      nir_def *cov = nir_fmul(&b, nir_fsat(&b, nir_fsub(&b, nir_imm_float(&b, 0.5f), d_aa)),
                              nir_fsat(&b, nir_channel(&b, sd, 3)));
      nir_def *rim = nir_fsat(&b, nir_fsub(&b, one, nir_fabs(&b, nir_fadd(&b, d_aa, one))));
      nir_def *one3 = nir_imm_vec3(&b, 1.0f, 1.0f, 1.0f);
      if (has_t0) {
         nir_if *nif = nir_push_if(&b, nir_fgt_imm(&b, cov, 0.0));
         nir_def *pf0 = ubo_load(&b, 4, 1, nir_imm_int(&b, 0));
         nir_def *du = nir_fdiv(&b, nir_imm_float(&b, 1.5f), nir_channel(&b, pf0, 2));
         nir_def *dv = nir_fdiv(&b, nir_imm_float(&b, 1.5f), nir_channel(&b, pf0, 3));
         nir_def *u0 = nir_channel(&b, uv0, 0), *v0 = nir_channel(&b, uv0, 1);
         const unsigned f0 = KEY_FMT(key, 0);
         const bool l0 = KEY_LIN(key, 0);
         nir_def *cnt4 = ubo_load(&b, 1, 1, nir_imm_int(&b, POFF(cs_n)));
         nir_def *c0 = sample(&b, 0, f0, l0, uv0);
         /* Loop the 4 diagonal taps (±du, ±dv) to keep QPU size & compile time small */
         nir_variable *vk = nir_local_variable_create(b.impl, glsl_int_type(), "gt_k");
         nir_variable *vs4 = nir_local_variable_create(b.impl, glsl_vec4_type(), "gt_s4");
         nir_store_var(&b, vk, nir_imm_int(&b, 0), 0x1);
         nir_store_var(&b, vs4, nir_imm_vec4(&b, 0.0f, 0.0f, 0.0f, 0.0f), 0xf);
         nir_loop *lp = nir_push_loop(&b);
         nir_def *k = nir_load_var(&b, vk);
         nir_break_if(&b, nir_ige(&b, k, cnt4));
         nir_def *su = nir_bcsel(&b, nir_ine_imm(&b, nir_iand_imm(&b, k, 1), 0),
                                 nir_fadd(&b, u0, du), nir_fsub(&b, u0, du));
         nir_def *sv = nir_bcsel(&b, nir_ine_imm(&b, nir_iand_imm(&b, k, 2), 0),
                                 nir_fadd(&b, v0, dv), nir_fsub(&b, v0, dv));
         nir_def *ck = sample(&b, 0, f0, l0, nir_vec2(&b, su, sv));
         nir_store_var(&b, vs4, nir_fadd(&b, nir_load_var(&b, vs4), ck), 0xf);
         nir_store_var(&b, vk, nir_iadd_imm(&b, k, 1), 0x1);
         nir_pop_loop(&b, lp);
         nir_def *bg4 = nir_fadd(&b, nir_fmul_imm(&b, c0, 0.4), nir_fmul_imm(&b, nir_load_var(&b, vs4), 0.15));
         nir_def *a0 = nir_channel(&b, bg4, 3);
         nir_def *unpre = nir_iand(&b, nir_fgt_imm(&b, a0, 1e-4), nir_flt_imm(&b, a0, 0.999));
         nir_def *rgb0 = nir_channels(&b, bg4, 0x7);
         nir_def *rgb = nir_bcsel(&b, unpre,
                                  nir_fdiv(&b, rgb0, nir_fmax(&b, a0, nir_imm_float(&b, 1e-4f))), rgb0);
         nir_def *in_col;
         if (cm_ok) {
            nir_def *cm0 = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(glass_cm) + 0));
            nir_def *cm1 = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(glass_cm) + 16));
            nir_def *cm2 = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(glass_cm) + 32));
            nir_def *gp = ubo_load(&b, 2, 1, nir_imm_int(&b, POFF(glass_op)));
            nir_def *gop = nir_fmax(&b, nir_channel(&b, gp, 0), nir_imm_float(&b, 0.0f));
            nir_def *c = rgb;
            if (has_mlc) {
               nir_def *mlc = nir_channel(&b, gp, 1);
               nir_def *luma = nir_fadd(&b, nir_fadd(&b, nir_fmul_imm(&b, nir_channel(&b, rgb, 0), 0.212646),
                                                     nir_fmul_imm(&b, nir_channel(&b, rgb, 1), 0.715332)),
                                        nir_fmul_imm(&b, nir_channel(&b, rgb, 2), 0.0722046));
               nir_def *s = nir_fsat(&b, nir_fsub(&b, one, nir_fmul(&b, luma, mlc)));
               nir_def *k2 = nir_fadd(&b, one, nir_fmul_imm(&b, nir_fsub(&b, one, s), 0.300049));
               nir_def *sl = nir_fmul(&b, s, luma);
               nir_def *sl3 = nir_vec3(&b, sl, sl, sl);
               c = nir_fadd(&b, sl3, nir_fmul(&b, nir_fsub(&b, nir_fmul(&b, rgb, s), sl3), k2));
            }
            nir_def *mr = nir_fadd(&b, nir_fdot3(&b, nir_channels(&b, cm0, 0x7), c), nir_channel(&b, cm0, 3));
            nir_def *mg = nir_fadd(&b, nir_fdot3(&b, nir_channels(&b, cm1, 0x7), c), nir_channel(&b, cm1, 3));
            nir_def *mb = nir_fadd(&b, nir_fdot3(&b, nir_channels(&b, cm2, 0x7), c), nir_channel(&b, cm2, 3));
            nir_def *m = nir_vec3(&b, mr, mg, mb);
            rgb = nir_fadd(&b, rgb, nir_fmul(&b, nir_fsub(&b, m, rgb), gop));
            nir_def *rim_lift = nir_fmul_imm(&b, rim, 0.22);
            nir_def *frgb = nir_fmul(&b, nir_fsat(&b, nir_fadd(&b, rgb, nir_fmul(&b, nir_fsub(&b, one3, rgb), rim_lift))),
                                     cov);
            in_col = with_alpha(&b, frgb, cov);
         } else {
            nir_def *frost = nir_fadd_imm(&b, nir_fmul_imm(&b, rim, 0.25), 0.12);
            nir_def *frgb = nir_fmul(&b, nir_fsat(&b, nir_fadd(&b, rgb, nir_fmul(&b, nir_fsub(&b, one3, rgb), frost))),
                                     cov);
            in_col = with_alpha(&b, frgb, cov);
         }
         nir_push_else(&b, nif);
         nir_def *zc = nir_imm_vec4(&b, 0.0f, 0.0f, 0.0f, 0.0f);
         nir_pop_if(&b, nif);
         out = nir_if_phi(&b, in_col, zc);
      } else if (cm_ok) {
         nir_def *cm0 = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(glass_cm) + 0));
         nir_def *cm1 = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(glass_cm) + 16));
         nir_def *cm2 = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(glass_cm) + 32));
         nir_def *gop = ubo_load(&b, 1, 1, nir_imm_int(&b, POFF(glass_op)));
         nir_def *bias = nir_fsat(&b, nir_vec3(&b, nir_channel(&b, cm0, 3), nir_channel(&b, cm1, 3),
                                               nir_channel(&b, cm2, 3)));
         nir_def *rim_lift = nir_fmul_imm(&b, rim, 0.25);
         nir_def *a1 = nir_fmul(&b, cov, nir_fmax(&b, gop, nir_imm_float(&b, 0.35f)));
         nir_def *c1 = with_alpha(&b, nir_fmul(&b, nir_fsat(&b, nir_fadd(&b, bias,
                                                                         nir_fmul(&b, nir_fsub(&b, one3, bias), rim_lift))),
                                               a1), a1);
         nir_def *a2 = q8(&b, nir_fmul(&b, nir_fadd_imm(&b, nir_fmul_imm(&b, rim, 0.30), 0.16), cov));
         out = nir_bcsel(&b, nir_fgt_imm(&b, gop, 0.0), c1, splat(&b, a2));
      } else {
         nir_def *a = nir_fmul(&b, nir_fadd_imm(&b, nir_fmul_imm(&b, rim, 0.30), 0.16), cov);
         out = splat(&b, q8(&b, a));
      }
      break;
   }
   case MFWS_OP_HDR_BACKDROP_QUARTER:
      if (KEY_EXTRA(key)) {
         nir_def *rc = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(copy_rc)));
         nir_def *pos = nir_ffloor(&b, nir_fadd_imm(&b, uv1, 0.5));
         nir_def *lo = nir_fge(&b, pos, nir_channels(&b, rc, 3));
         nir_def *hi = nir_flt(&b, pos, nir_channels(&b, rc, 12));
         nir_def *pass = nir_iand(&b, lo, hi);
         nir_if *inside = nir_push_if(&b, nir_iand(&b, nir_channel(&b, pass, 0), nir_channel(&b, pass, 1)));
         nir_def *color = hdr_backdrop_quarter(&b, uv0);
         nir_push_else(&b, inside);
         nir_def *zero = nir_imm_vec4(&b, 0, 0, 0, 0);
         nir_pop_if(&b, inside);
         out = nir_if_phi(&b, color, zero);
      } else {
         out = hdr_backdrop_quarter(&b, uv0);
      }
      break;
   case MFWS_OP_CS_CAP_DS: {
      /* Kbdsd_TimgXh_Isrc: 0=1-tap, 1=4-tap weighted (loop), 2=16-tap symmetric (loop) */
      const unsigned mode = KEY_EXTRA(key) & 3u;
      const unsigned f0 = KEY_FMT(key, 0);
      nir_def *pi = ubo_load(&b, 4, 1, nir_imm_int(&b, 16));
      nir_def *w = nir_channel(&b, pi, 0), *h = nir_channel(&b, pi, 1), *pitch = nir_channel(&b, pi, 2);
      nir_def *u = nir_channel(&b, uv0, 0), *v = nir_channel(&b, uv0, 1);
      if (mode == 0u) {
         out = cs_bilinear(&b, 0, f0, u, v, w, h, pitch);
      } else {
         nir_def *cnt = ubo_load(&b, 1, 1, nir_imm_int(&b, POFF(cs_n)));
         nir_variable *vk = nir_local_variable_create(b.impl, glsl_int_type(), "cap_k");
         nir_variable *vacc = nir_local_variable_create(b.impl, glsl_vec4_type(), "cap_acc");
         nir_store_var(&b, vk, nir_imm_int(&b, 0), 0x1);
         nir_store_var(&b, vacc, nir_imm_vec4(&b, 0.0f, 0.0f, 0.0f, 0.0f), 0xf);
         nir_loop *lp = nir_push_loop(&b);
         nir_def *k = nir_load_var(&b, vk);
         nir_break_if(&b, nir_ige(&b, k, cnt));
         if (mode == 1u) {
            nir_def *ov = ubo_load(&b, 2, 1, nir_iadd_imm(&b, nir_ishl_imm(&b, k, 3), POFF(blur_off)));
            nir_def *wk = ubo_load(&b, 1, 1, nir_iadd_imm(&b, nir_ishl_imm(&b, k, 2), POFF(blur_w)));
            nir_def *t = cs_bilinear(&b, 0, f0, nir_fadd(&b, u, nir_channel(&b, ov, 0)),
                                     nir_fadd(&b, v, nir_channel(&b, ov, 1)), w, h, pitch);
            nir_store_var(&b, vacc, nir_fadd(&b, nir_load_var(&b, vacc), nir_fmul(&b, t, wk)), 0xf);
         } else {
            nir_def *sub = nir_iand_imm(&b, k, 3);
            nir_def *qx = nir_iand_imm(&b, nir_ushr_imm(&b, k, 2), 1);
            nir_def *qy = nir_iand_imm(&b, nir_ushr_imm(&b, k, 3), 1);
            nir_def *ov = ubo_load(&b, 2, 1, nir_iadd_imm(&b, nir_ishl_imm(&b, sub, 3), POFF(blur_off)));
            nir_def *dx = nir_channel(&b, ov, 0), *dy = nir_channel(&b, ov, 1);
            nir_def *sx = nir_bcsel(&b, nir_ine_imm(&b, qx, 0), nir_fsub(&b, u, dx), nir_fadd(&b, u, dx));
            nir_def *sy = nir_bcsel(&b, nir_ine_imm(&b, qy, 0), nir_fsub(&b, v, dy), nir_fadd(&b, v, dy));
            nir_def *t = cs_bilinear(&b, 0, f0, sx, sy, w, h, pitch);
            nir_store_var(&b, vacc, nir_fadd(&b, nir_load_var(&b, vacc), t), 0xf);
         }
         nir_store_var(&b, vk, nir_iadd_imm(&b, k, 1), 0x1);
         nir_pop_loop(&b, lp);
         nir_def *acc = nir_load_var(&b, vacc);
         out = mode == 1u ? acc : nir_fmul_imm(&b, acc, 0.0625);
      }
      break;
   }
   case MFWS_OP_CS_BLUR: {
      /* QuartzCore compute blur/copy/downsample (looped):
       * mode 0=copy, 1=narrow_blur (any pairs 1..8), 2=downsample odd n, 3=downsample even n (2m x 2m via bilinear) */
      const unsigned mode = KEY_EXTRA(key) & 3u;
      const bool div_a = (KEY_EXTRA(key) & 4u) != 0u;
      const unsigned f0 = KEY_FMT(key, 0);
      nir_def *pi = ubo_load(&b, 4, 1, nir_imm_int(&b, 16));
      nir_def *w = nir_channel(&b, pi, 0), *h = nir_channel(&b, pi, 1), *pitch = nir_channel(&b, pi, 2);
      nir_def *rc = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(copy_rc)));
      nir_def *cs_p = ubo_load(&b, 4, 1, nir_imm_int(&b, POFF(blur_edr)));
      nir_def *edr = nir_channel(&b, cs_p, 0);
      nir_def *outside = nir_ine_imm(&b, nir_channel(&b, cs_p, 1), 0);
      nir_def *cs_n = nir_channel(&b, cs_p, 2);
      nir_def *inv_n2 = nir_channel(&b, cs_p, 3);
      nir_def *cx = nir_channel(&b, uv0, 0), *cy = nir_channel(&b, uv0, 1);
      nir_def *px = nir_f2i32(&b, nir_ffloor(&b, nir_channel(&b, uv1, 0)));
      nir_def *py = nir_f2i32(&b, nir_ffloor(&b, nir_channel(&b, uv1, 1)));
      nir_def *rx0 = nir_f2i32(&b, nir_channel(&b, rc, 0)), *ry0 = nir_f2i32(&b, nir_channel(&b, rc, 1));
      nir_def *rx1 = nir_f2i32(&b, nir_channel(&b, rc, 2)), *ry1 = nir_f2i32(&b, nir_channel(&b, rc, 3));
      nir_def *inside = nir_iand(&b, nir_iand(&b, nir_ige(&b, px, rx0), nir_ilt(&b, px, rx1)),
                                 nir_iand(&b, nir_ige(&b, py, ry0), nir_ilt(&b, py, ry1)));
      if (mode == 0u) {
         nir_if *nif = nir_push_if(&b, nir_ior(&b, inside, outside));
         nir_def *sc = cs_bilinear(&b, 0, f0, cx, cy, w, h, pitch);
         nir_push_else(&b, nif);
         nir_def *zc = nir_imm_vec4(&b, 0.0f, 0.0f, 0.0f, 0.0f);
         nir_pop_if(&b, nif);
         out = nir_if_phi(&b, sc, zc);
      } else {
         nir_if *nif = nir_push_if(&b, inside);
         nir_def *in_col;
         if (mode == 1u) {
            /* narrow_blur: single loop k = 0 .. 2*pairs - 1 (even=c-off, odd=c+off) */
            nir_variable *vk = nir_local_variable_create(b.impl, glsl_int_type(), "nb_k");
            nir_variable *vacc = nir_local_variable_create(b.impl, glsl_vec4_type(), "nb_acc");
            nir_store_var(&b, vk, nir_imm_int(&b, 0), 0x1);
            nir_store_var(&b, vacc, nir_imm_vec4(&b, 0.0f, 0.0f, 0.0f, 0.0f), 0xf);
            nir_loop *lp = nir_push_loop(&b);
            nir_def *k = nir_load_var(&b, vk);
            nir_break_if(&b, nir_ige(&b, k, cs_n));
            nir_def *pidx = nir_ushr_imm(&b, k, 1);
            nir_def *pos = nir_ine_imm(&b, nir_iand_imm(&b, k, 1), 0);
            nir_def *ov = ubo_load(&b, 2, 1, nir_iadd_imm(&b, nir_ishl_imm(&b, pidx, 3), POFF(blur_off)));
            nir_def *wk = ubo_load(&b, 1, 1, nir_iadd_imm(&b, nir_ishl_imm(&b, pidx, 2), POFF(blur_w)));
            nir_def *ox = nir_channel(&b, ov, 0), *oy = nir_channel(&b, ov, 1);
            nir_def *sx = nir_bcsel(&b, pos, nir_fadd(&b, cx, ox), nir_fsub(&b, cx, ox));
            nir_def *sy = nir_bcsel(&b, pos, nir_fadd(&b, cy, oy), nir_fsub(&b, cy, oy));
            nir_def *t = cs_bilinear(&b, 0, f0, sx, sy, w, h, pitch);
            nir_store_var(&b, vacc, nir_fadd(&b, nir_load_var(&b, vacc), nir_fmul(&b, t, wk)), 0xf);
            nir_store_var(&b, vk, nir_iadd_imm(&b, k, 1), 0x1);
            nir_pop_loop(&b, lp);
            nir_def *acc = nir_load_var(&b, vacc);
            if (div_a) {
               nir_def *inv = nir_fdiv(&b, one, nir_fmax(&b, nir_channel(&b, acc, 3), nir_imm_float(&b, 0.001f)));
               acc = nir_fmul(&b, acc, inv);
            }
            in_col = with_alpha(&b, nir_fmul(&b, nir_channels(&b, acc, 0x7), edr), nir_channel(&b, acc, 3));
         } else if (mode == 2u) {
            /* downsample odd n: nested j=0..n-1, i=0..n-1 calling fetch_zero */
            nir_def *hoff = nir_fsub(&b, nir_imm_float(&b, 0.5f), nir_fmul_imm(&b, nir_i2f32(&b, cs_n), 0.5));
            nir_def *x0 = nir_f2i32(&b, nir_ffloor(&b, nir_fadd(&b, cx, hoff)));
            nir_def *y0 = nir_f2i32(&b, nir_ffloor(&b, nir_fadd(&b, cy, hoff)));
            nir_variable *vj = nir_local_variable_create(b.impl, glsl_int_type(), "do_j");
            nir_variable *vi = nir_local_variable_create(b.impl, glsl_int_type(), "do_i");
            nir_variable *vacc = nir_local_variable_create(b.impl, glsl_vec4_type(), "do_acc");
            nir_store_var(&b, vj, nir_imm_int(&b, 0), 0x1);
            nir_store_var(&b, vacc, nir_imm_vec4(&b, 0.0f, 0.0f, 0.0f, 0.0f), 0xf);
            nir_loop *lj = nir_push_loop(&b);
            nir_def *j = nir_load_var(&b, vj);
            nir_break_if(&b, nir_ige(&b, j, cs_n));
            nir_store_var(&b, vi, nir_imm_int(&b, 0), 0x1);
            nir_loop *li = nir_push_loop(&b);
            nir_def *i = nir_load_var(&b, vi);
            nir_break_if(&b, nir_ige(&b, i, cs_n));
            nir_def *t = fetch_zero(&b, 0, f0, nir_iadd(&b, x0, i), nir_iadd(&b, y0, j), w, h, pitch);
            nir_store_var(&b, vacc, nir_fadd(&b, nir_load_var(&b, vacc), t), 0xf);
            nir_store_var(&b, vi, nir_iadd_imm(&b, i, 1), 0x1);
            nir_pop_loop(&b, li);
            nir_store_var(&b, vj, nir_iadd_imm(&b, j, 1), 0x1);
            nir_pop_loop(&b, lj);
            in_col = nir_fmul(&b, nir_load_var(&b, vacc), inv_n2);
         } else {
            /* downsample even n=2*m: nested j=0..m-1, i=0..m-1 calling 2x2 cs_bilinear */
            nir_def *hoff = nir_fsub(&b, nir_imm_float(&b, 0.5f), nir_i2f32(&b, cs_n));
            nir_def *x0 = nir_ffloor(&b, nir_fadd(&b, cx, hoff));
            nir_def *y0 = nir_ffloor(&b, nir_fadd(&b, cy, hoff));
            nir_variable *vj = nir_local_variable_create(b.impl, glsl_int_type(), "de_j");
            nir_variable *vi = nir_local_variable_create(b.impl, glsl_int_type(), "de_i");
            nir_variable *vacc = nir_local_variable_create(b.impl, glsl_vec4_type(), "de_acc");
            nir_store_var(&b, vj, nir_imm_int(&b, 0), 0x1);
            nir_store_var(&b, vacc, nir_imm_vec4(&b, 0.0f, 0.0f, 0.0f, 0.0f), 0xf);
            nir_loop *lj = nir_push_loop(&b);
            nir_def *j = nir_load_var(&b, vj);
            nir_break_if(&b, nir_ige(&b, j, cs_n));
            nir_def *sy = nir_fadd(&b, y0, nir_i2f32(&b, nir_iadd_imm(&b, nir_ishl_imm(&b, j, 1), 1)));
            nir_store_var(&b, vi, nir_imm_int(&b, 0), 0x1);
            nir_loop *li = nir_push_loop(&b);
            nir_def *i = nir_load_var(&b, vi);
            nir_break_if(&b, nir_ige(&b, i, cs_n));
            nir_def *sx = nir_fadd(&b, x0, nir_i2f32(&b, nir_iadd_imm(&b, nir_ishl_imm(&b, i, 1), 1)));
            nir_def *t = cs_bilinear(&b, 0, f0, sx, sy, w, h, pitch);
            nir_store_var(&b, vacc, nir_fadd(&b, nir_load_var(&b, vacc), t), 0xf);
            nir_store_var(&b, vi, nir_iadd_imm(&b, i, 1), 0x1);
            nir_pop_loop(&b, li);
            nir_store_var(&b, vj, nir_iadd_imm(&b, j, 1), 0x1);
            nir_pop_loop(&b, lj);
            in_col = nir_fmul(&b, nir_load_var(&b, vacc), inv_n2);
         }
         nir_push_else(&b, nif);
         nir_if *nof = nir_push_if(&b, outside);
         nir_def *oc = cs_bilinear(&b, 0, f0, cx, cy, w, h, pitch);
         nir_push_else(&b, nof);
         nir_def *zc = nir_imm_vec4(&b, 0.0f, 0.0f, 0.0f, 0.0f);
         nir_pop_if(&b, nof);
         nir_def *out_col = nir_if_phi(&b, oc, zc);
         nir_pop_if(&b, nif);
         out = nir_if_phi(&b, in_col, out_col);
      }
      break;
   }
   default:
      out = col;
      break;
   }
   if (KEY_SB(key) != SB_HW || xr)
      /* the uber shader feeds Bvcm the unclamped stage result (its alpha is the blend weight) */
      out = shader_blend(&b, KEY_SB(key), (raw_out || KEY_SB(key) == SB_VCM) ? out : nir_fsat(&b, out), dst, raw_out);
   if (xr) {
      /* write mask (Metal R8 G4 B2 A1) on the decoded values, as rv_apply_wmask; encode 384 + 2 * c8 */
      nir_def *wm = ubo_load(&b, 1, 1, nir_imm_int(&b, POFF(blend) + 24));
      nir_def *ch[3];
      for (int i = 0; i < 3; i++) {
         nir_def *keep = nir_ieq_imm(&b, nir_iand_imm(&b, wm, 8 >> i), 0);
         ch[i] = nir_iadd_imm(&b, nir_ishl_imm(&b, to_u8(&b, nir_bcsel(&b, keep, nir_channel(&b, dst, i),
                                                                        nir_channel(&b, out, i))), 1), 384);
      }
      nir_def *pk = nir_ior(&b, nir_ior(&b, nir_ishl_imm(&b, ch[0], 20), nir_ishl_imm(&b, ch[1], 10)), ch[2]);
      if (xr2p) {
         nir_def *keep_a = nir_ieq_imm(&b, nir_iand_imm(&b, wm, 1), 0);
         nir_def *a8 = to_u8(&b, nir_bcsel(&b, keep_a, nir_channel(&b, dst, 3), nir_channel(&b, out, 3)));
         nir_def *zpk = nir_imm_int(&b, (384u << 20) | (384u << 10) | 384u);
         nir_store_var(&b, o, nir_bcsel(&b, nir_ieq_imm(&b, a8, 0), zpk, pk), 0x1);
         nir_store_var(&b, o1, a8, 0x1);
      } else if (xr1p) {
         nir_def *keep_a = nir_ieq_imm(&b, nir_iand_imm(&b, wm, 1), 0);
         nir_def *a8 = to_u8(&b, nir_bcsel(&b, keep_a, nir_channel(&b, dst, 3), nir_channel(&b, out, 3)));
         nir_store_var(&b, o, nir_bcsel(&b, nir_ieq_imm(&b, a8, 0), nir_imm_int(&b, 0), pk), 0x1);
      } else {
         nir_store_var(&b, o, pk, 0x1);
      }
   } else {
      nir_store_var(&b, o, (f16 && !raw_out) ? nir_fsat(&b, out) : out, 0xf);
   }
   return b.shader;
}


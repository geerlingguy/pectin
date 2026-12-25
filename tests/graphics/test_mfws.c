/* test_mfws.c - stand-alone test of the WindowServer GPU back end (mfws).
 *
 *   test_mfws            offline: compile every pipeline variant and encode a
 *                        batch with the offline backend
 *   test_mfws --hw       on the Pi: draw through mfws into the tool's own BOs
 *                        and compare every pixel with a CPU reference
 *
 * The draws mirror what the stand-in sends: window-pixel vertices, BGRA8
 * raster targets and textures, A8 masks, premultiplied colours, clip rects. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "mfv3d.h"
#include "mfv3d_iokit.h"
#include "mfv3d_offline.h"
#include "mfws.h"

int mfws_init_backend(const struct mf_backend_ops *ops, void *backend, const char *log_path, const char *cache_dir);

#define W 640
#define H 480
#define TW 64
#define TH 64

static struct mf_device g_dev;   /* only for BO allocation in the test */
static int g_fail;

static uint32_t
tex_texel(int x, int y)
{
   /* B = 4x, G = 4y, R = (x^y)*4, A = 255 (opaque, so premultiplication is moot) */
   return 0xff000000u | (uint32_t)(((x ^ y) * 4) & 0xff) << 16 | (uint32_t)((y * 4) & 0xff) << 8 |
          (uint32_t)((x * 4) & 0xff);
}

static uint8_t
mask_texel(int x, int y)
{
   return (uint8_t)((x * 4 + y) & 0xff);
}

static struct mfws_surface
surf(const struct mf_bo *bo, uint32_t w, uint32_t h, uint32_t pitch, uint32_t bpp)
{
   struct mfws_surface s;
   memset(&s, 0, sizeof(s));
   s.handle = bo->handle;
   s.va = bo->offset;
   s.width = w;
   s.height = h;
   s.pitch = pitch;
   s.len = pitch * h;
   s.bpp = bpp;
   return s;
}

/* axis-aligned rectangle [x0,x1) x [y0,y1) as a 4-vertex strip */
static void
rect(struct mfws_vertex v[4], float x0, float y0, float x1, float y1, float u0, float v0, float u1, float v1,
     const float c[4])
{
   const float xs[4] = { x0, x1, x0, x1 }, ys[4] = { y0, y0, y1, y1 };
   const float us[4] = { u0, u1, u0, u1 }, vs[4] = { v0, v0, v1, v1 };
   for (int i = 0; i < 4; i++) {
      v[i] = (struct mfws_vertex){ xs[i], ys[i], us[i], vs[i], us[i], vs[i], c[0], c[1], c[2], c[3] };
   }
}

static uint32_t
pack(float r, float g, float b, float a)
{
   float c[4] = { b, g, r, a };
   uint32_t o = 0;
   for (int i = 0; i < 4; i++) {
      float f = c[i] < 0 ? 0 : c[i] > 1 ? 1 : c[i];
      o |= (uint32_t)lrintf(f * 255.0f) << (8 * i);
   }
   return o;
}

static void
unpack(uint32_t p, float *r, float *g, float *b, float *a)
{
   *b = (p & 0xff) / 255.0f;
   *g = (p >> 8 & 0xff) / 255.0f;
   *r = (p >> 16 & 0xff) / 255.0f;
   *a = (p >> 24) / 255.0f;
}

static int
close_px(uint32_t a, uint32_t b, int tol)
{
   for (int i = 0; i < 4; i++) {
      int d = (int)(a >> (8 * i) & 0xff) - (int)(b >> (8 * i) & 0xff);
      if (d < -tol || d > tol)
         return 0;
   }
   return 1;
}

/* ---- stage-model reference (mirrors graphics/metal/device.m rv_* in float) ---- */
/* pectin_xr10_to_u8 / pectin_u8_to_xr10 */
static float
xr10_u8(uint32_t c)
{
   int v = ((int)(c & 0x3ff) - 384) * 255 / 510;
   return (float)(v < 0 ? 0 : v > 255 ? 255 : v);
}

static uint32_t
u8_to_xr10(float f)
{
   float x = f < 0 ? 0 : f > 1 ? 1 : f;
   uint32_t c8 = (uint32_t)(x * 255.0f + 0.5f);
   return 384u + (c8 * 510u) / 255u;
}

/* pectin_fp16_linear_to_srgb_u8 */
static float
srgb_u8(float v)
{
   if (!(v > 0.0f)) return 0;
   if (v >= 1.0f) return 255;
   float s;
   if (v <= 0.0031308f) {
      s = v * 12.92f;
   } else {
      float q4 = sqrtf(sqrtf(v)), q8 = sqrtf(q4), q16 = sqrtf(q8);
      s = 1.055f * (0.5f * q4 * q8 * (q16 + sqrtf(q16))) - 0.055f;
   }
   if (s <= 0.0f) return 0;
   if (s >= 1.0f) return 255;
   return (float)(uint32_t)(s * 255.0f + 0.5f);
}

struct rtex {
   const uint8_t *base;
   int w, h, pitch, fmt, normalized, linear;
   const uint8_t *alpha_base;
   int alpha_pitch;
   const float *ycc;          /* MFWS_FMT_YCC422* / YCC_2P: struct mfws_surface.ycc */
   int c_w, c_h;              /* MFWS_FMT_YCC_2P: chroma plane (Cb Cr pairs at alpha_base / alpha_pitch) */
};

static void
ref_texel(const struct rtex *t, int x, int y, float c[4])
{
   if (x < 0) x = 0; if (x >= t->w) x = t->w - 1;
   if (y < 0) y = 0; if (y >= t->h) y = t->h - 1;
   const uint8_t *p = t->base + (size_t)y * t->pitch;
   if (mfws_fmt_ycc_planes(t->fmt)) {
      const bool ten = t->fmt == MFWS_FMT_X420;
      /* fetch_ycc2p: own Y'; chroma bilinear at the texel centre on the chroma plane, clamped */
      float cx = (x + 0.5f) * (float)t->c_w / (float)t->w - 0.5f, cy = (y + 0.5f) * (float)t->c_h / (float)t->h - 0.5f;
      float fx0 = floorf(cx), fy0 = floorf(cy), fx = cx - fx0, fy = cy - fy0, C[2];
      int xs[2] = { (int)fx0, (int)fx0 + 1 }, ys[2] = { (int)fy0, (int)fy0 + 1 };
      for (int i = 0; i < 2; i++) {
         xs[i] = xs[i] < 0 ? 0 : xs[i] > t->c_w - 1 ? t->c_w - 1 : xs[i];
         ys[i] = ys[i] < 0 ? 0 : ys[i] > t->c_h - 1 ? t->c_h - 1 : ys[i];
      }
      for (int k = 0; k < 2; k++) {
         float q[4];
         for (int j = 0; j < 4; j++)
            q[j] = ten ? (((const uint16_t *)(t->alpha_base + (size_t)ys[j >> 1] * t->alpha_pitch))[xs[j & 1]*2+k] >> 6) * .25f
                       : t->alpha_base[(size_t)ys[j >> 1] * t->alpha_pitch + xs[j & 1] * 2 + k];
         C[k] = ((q[0] + (q[1] - q[0]) * fx) * (1 - fy) + (q[2] + (q[3] - q[2]) * fx) * fy) / 255.0f;
      }
      float L = ten ? (((const uint16_t *)p)[x] >> 6) / 1020.0f : p[x] / 255.0f;
      for (int r = 0; r < 3; r++) {
         float v = t->ycc[r * 4] * L + t->ycc[r * 4 + 1] * C[0] + t->ycc[r * 4 + 2] * C[1] + t->ycc[r * 4 + 3];
         c[r] = v < 0 ? 0 : v > 1 ? 1 : v;
      }
      c[3] = 1.0f;
      return;
   }
   if (mfws_fmt_is_ycc(t->fmt)) {
      /* fetch_ycc: own luma; chroma 3:1 from the own pair and the left (even x) / right (odd x) pair */
      const int cb = t->fmt == MFWS_FMT_YCC422 ? 0 : 1, ylo = 1 - cb, cw = (t->w + 1) / 2;
      int k = x >> 1, kn = (x & 1) ? k + 1 : k - 1;
      if (kn < 0) kn = 0; if (kn > cw - 1) kn = cw - 1;
      float L = p[k * 4 + ylo + (x & 1) * 2] / 255.0f;
      float Cb = (0.75f * p[k * 4 + cb] + 0.25f * p[kn * 4 + cb]) / 255.0f;
      float Cr = (0.75f * p[k * 4 + cb + 2] + 0.25f * p[kn * 4 + cb + 2]) / 255.0f;
      for (int r = 0; r < 3; r++) {
         float v = t->ycc[r * 4] * L + t->ycc[r * 4 + 1] * Cb + t->ycc[r * 4 + 2] * Cr + t->ycc[r * 4 + 3];
         c[r] = v < 0 ? 0 : v > 1 ? 1 : v;
      }
      c[3] = 1.0f;
      return;
   }
   switch (t->fmt) {
   case MFWS_FMT_BGRA8: p += x * 4; c[0] = p[2]; c[1] = p[1]; c[2] = p[0]; c[3] = p[3]; break;
   case MFWS_FMT_RGBA8: p += x * 4; c[0] = p[0]; c[1] = p[1]; c[2] = p[2]; c[3] = p[3]; break;
   case MFWS_FMT_R8: c[0] = c[1] = c[2] = c[3] = p[x]; break;
   case MFWS_FMT_XR10: {
      uint32_t w = ((const uint32_t *)p)[x];
      c[0] = xr10_u8(w >> 20); c[1] = xr10_u8(w >> 10); c[2] = xr10_u8(w); c[3] = 255;
      break;
   }
   case MFWS_FMT_XR10_2P: {
      uint32_t a = t->alpha_base[(size_t)y * t->alpha_pitch + x];
      if (!a) { c[0] = c[1] = c[2] = c[3] = 0; return; }
      uint32_t w = ((const uint32_t *)p)[x];
      c[0] = xr10_u8(w >> 20); c[1] = xr10_u8(w >> 10); c[2] = xr10_u8(w); c[3] = (float)a;
      break;
   }
   case MFWS_FMT_XR10_1P: {
      uint32_t w = ((const uint32_t *)p)[x];
      if (!w) { c[0] = c[1] = c[2] = c[3] = 0; return; }
      float r = xr10_u8(w >> 20), g = xr10_u8(w >> 10), b = xr10_u8(w);
      if (r < 4.0f && g < 4.0f && b < 4.0f) { c[0] = c[1] = c[2] = c[3] = 0; return; }
      c[0] = r; c[1] = g; c[2] = b; c[3] = 255;
      break;
   }
   case MFWS_FMT_RGBA16U: {
      const uint16_t *u = (const uint16_t *)(p + x * 8);
      for (int i = 0; i < 4; i++) c[i] = (float)(u[i] >> 8);
      break;
   }
   case MFWS_FMT_RGBA16F: {
      const __fp16 *h = (const __fp16 *)(p + x * 8);
      for (int i = 0; i < 4; i++) {
         float v = (float)h[i];
         c[i] = v <= 0.0f ? 0.0f : v >= 1.0f ? 1.0f : v;
      }
      return;
   }
   case MFWS_FMT_RGBA16F_RAW: {
      const __fp16 *h = (const __fp16 *)(p + x * 8);
      for (int i = 0; i < 4; i++) c[i] = (float)h[i];
      return;
   }
   default: p += x * 2; c[0] = c[1] = c[2] = p[0]; c[3] = p[1]; break;
   }
   for (int i = 0; i < 4; i++)
      c[i] /= 255.0f;
}

static void
ref_sample(const struct rtex *t, float s, float tt, float c[4])
{
   if (t->normalized) { s *= t->w; tt *= t->h; }
   if (!t->linear) {
      ref_texel(t, (int)floorf(s), (int)floorf(tt), c);
      return;
   }
   s -= 0.5f; tt -= 0.5f;
   float fx0 = floorf(s), fy0 = floorf(tt), fx = s - fx0, fy = tt - fy0;
   float a[4], b[4], d[4], e[4];
   ref_texel(t, (int)fx0, (int)fy0, a); ref_texel(t, (int)fx0 + 1, (int)fy0, b);
   ref_texel(t, (int)fx0, (int)fy0 + 1, d); ref_texel(t, (int)fx0 + 1, (int)fy0 + 1, e);
   for (int i = 0; i < 4; i++)
      c[i] = (a[i] + (b[i] - a[i]) * fx) * (1 - fy) + (d[i] + (e[i] - d[i]) * fx) * fy;
}

static float
ref_edge(float d, float px)
{
   float c = (px > 1e-9f) ? (d / px + 0.5f) : (d >= 0.0f ? 1.0f : 0.0f);
   return c < 0.0f ? 0.0f : (c > 1.0f ? 1.0f : c);
}

static float
ref_satf(float x)
{
   return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x);
}

static float
ref_rrg(float x, float y, const float *K)
{
   x = fabsf(x); y = fabsf(y);
   float r = sqrtf(x * x + y * y);
   float mn = x < y ? x : y, mx = x < y ? y : x;
   float t = mx > 1e-12f ? mn / mx : 0.0f;
   t = ref_satf(t);
   float t2 = t * t;
   float poly = (((K[0] * t + K[1]) * t + K[2]) * t + K[3]) * t + K[4];
   float d = (r - 1.0f - r * t2 * poly) * ((3.0f - 2.0f * t) * t2 * K[6] + K[5]);
   float h = ref_satf(d * 0.25f + 0.5f);
   float e = h * 4.0f - 2.0f, e2 = e * e;
   float q = ((0.0029545f * e2 - 0.0344543f) * e2 + 0.1682129f) * e2 - 0.5605469f;
   return ref_satf(q * e + 0.5f);
}

static const float *g_ref_dst; /* the destination pixel for MFWS_IN_DST */
static const float *g_ref_st;  /* stage image parameters for RRG / RSD */

static void
ref_input(int in, const struct rtex *t, float u, float v, float pu, float pv, float c[4])
{
   float s[4] = { 1, 1, 1, 1 };
   if (mfws_in_textured(in) && t)
      ref_sample(t, u, v, s);
   const float green = t && t->fmt == MFWS_FMT_RG8 ? s[3] : s[1];
   float k;
   switch (in) {
   case MFWS_IN_TEX: memcpy(c, s, 16); return;
   case MFWS_IN_SXR: c[0] = green; c[1] = s[0]; c[2] = s[3]; c[3] = 1; return;
   case MFWS_IN_SAR: c[0] = green; c[1] = s[0]; c[2] = s[3]; c[3] = s[2]; return;
   case MFWS_IN_ARA: c[0] = s[3]; c[1] = s[2]; c[2] = green; c[3] = s[0]; return;
   case MFWS_IN_ARX: c[0] = s[3]; c[1] = s[2]; c[2] = green; c[3] = 1; return;
   case MFWS_IN_XRG: c[0] = s[0]; c[1] = s[1]; c[2] = s[2]; c[3] = 1; return;
   case MFWS_IN_AAAA: c[0] = c[1] = c[2] = c[3] = s[3]; return;
   case MFWS_IN_RRRR: c[0] = c[1] = c[2] = c[3] = s[0]; return;
   case MFWS_IN_GGGG: c[0] = c[1] = c[2] = c[3] = green; return;
   case MFWS_IN_BBBB: c[0] = c[1] = c[2] = c[3] = s[2]; return;
   case MFWS_IN_INV: for (int i = 0; i < 4; i++) c[i] = 1.0f - s[i]; return;
   case MFWS_IN_AAA1: c[0] = c[1] = c[2] = s[3]; c[3] = 1.0f; return;
   case MFWS_IN_RRR1: c[0] = c[1] = c[2] = s[0]; c[3] = 1.0f; return;
   case MFWS_IN_RRRG: c[0] = c[1] = c[2] = s[0]; c[3] = green; return;
   case MFWS_IN_BLK: c[0] = c[1] = c[2] = 0; c[3] = 1; return;
   case MFWS_IN_ZERO: c[0] = c[1] = c[2] = c[3] = 0; return;
   case MFWS_IN_CIR: k = ref_edge(1.0f - sqrtf(u * u + v * v), 0.5f * (pu + pv)); break;
   case MFWS_IN_SQR: k = ref_edge(1.0f - fabsf(u), pu) * ref_edge(1.0f - fabsf(v), pv); break;
   case MFWS_IN_DST: memcpy(c, g_ref_dst, 16); return;
   case MFWS_IN_RRG: k = ref_rrg(u, v, g_ref_st); break;
   case MFWS_IN_RSD: {
      float a = fabsf(u) - g_ref_st[0], b = fabsf(v) - g_ref_st[1];
      k = ref_satf(0.5f - (a > b ? a : b));
      break;
   }
   case MFWS_IN_REF: {
      float fw = pu > pv ? pu : pv;
      if (fw < 1e-4f) fw = 1e-4f;
      float d = fmaxf(fabsf(u), fabsf(v)) - 1.0f;
      k = ref_satf(0.5f - d / fw);
      break;
   }
   default: k = 1; break;
   }
   c[0] = c[1] = c[2] = c[3] = k;
}

static float
ref_factor(int f, int ch, const float s[4], const float d[4])
{
   switch (f) {
   case 0: return 0; case 1: return 1;
   case 2: return s[ch]; case 3: return 1 - s[ch];
   case 4: return s[3]; case 5: return 1 - s[3];
   case 6: return d[ch]; case 7: return 1 - d[ch];
   case 8: return d[3]; case 9: return 1 - d[3];
   default: return ch == 3 ? 1 : fminf(s[3], 1 - d[3]);
   }
}

/* Axis-aligned rect, stage texcoords (a0..a1) per stage, pixel-centre sampling. */
struct rdraw {
   int x0, y0, x1, y1;
   float uv[2][4];            /* per stage: u at x0, v at y0, u at x1, v at y1 */
   float col[4];
   int op, in[2];
   const struct rtex *t[2];
   int blend;                 /* 0 none, 1 src-over, 2 state */
   uint8_t bs[6];
   uint8_t wm;
   int texfn;
   float tf[12];
   int vcm_ok;
   float vcm[20], vcm_p[2];
   int bvcm_ok;
   float bvcm[20], bvcm_p[2];
   int unbounded;
   float st[2][12];
   float glass[3];
   int glass_ok;
   float blur_off[16];
   float blur_w[8];
   float blur_edr;
   int blur_taps;
   int blur_div_a;
   int blur_sym;
   float vb[14];
   float vb_edr;
   float hk[28];
   float sdf_k;
};

static void
ref_sdf_image(float u, float v, const float *A, float o[4])
{
   float ax = fabsf(u), ay = fabsf(v);
   float sx = u >= 0.0f ? 1.0f : -1.0f, sy = v >= 0.0f ? 1.0f : -1.0f;
   float r[3];
   float qx = ax - A[0], qy = ay - A[1];
   r[0] = qx > qy ? qx : qy;
   r[1] = qx > qy ? 1.0f : 0.0f; r[2] = qx > qy ? 0.0f : 1.0f;
   float n1x = r[1] * sx, n1y = r[2] * sy;
   float n2x = u, n2y = A[1] != 0.0f ? A[0] * v / A[1] : v;
   float l2 = n2x * n2x + n2y * n2y;
   if (l2 > 0.0f) { l2 = 1.0f / sqrtf(l2); n2x *= l2; n2y *= l2; }
   float nx = n1x + (n2x - n1x) * A[3], ny = n1y + (n2y - n1y) * A[3];
   float ln = nx * nx + ny * ny;
   if (ln > 0.0f) { ln = 1.0f / sqrtf(ln); nx *= ln; ny *= ln; }
   o[0] = r[0]; o[1] = A[4] * nx + A[5] * ny; o[2] = A[6] * nx + A[7] * ny; o[3] = 1.0f;
}

static float
ref_sdf_rim(float d, float fw, float w, int soft)
{
   if (fw < 1e-4f) fw = 1e-4f;
   float a = ref_satf((w - d) / fw + 0.5f) * ref_satf(d / fw + 0.5f);
   if (soft) {
      float t = w != 0.0f ? ref_satf((d - fw * 0.25f) / w) : 0.0f;
      float e = ref_satf(t * 0.5f + 0.5f) * 4.0f - 2.0f, e2 = e * e;
      float q = ((0.0029545f * e2 - 0.0344543f) * e2 + 0.1682129f) * e2 - 0.5605469f;
      a = a * 2.0f * (q * e + 0.5f);
   }
   return ref_satf(a);
}

static float
ref_dkf_band(float L, float fw, float bw, float lit, float T, float soft)
{
   float t = bw != 0.0f ? ref_satf(L / bw) : 1.0f;
   float f = (t < 1.0f ? 1.0f : 0.0f);
   f = f + ((1.0f - t) - f) * soft;
   float aa = ref_satf(L / fw + 0.5f) * f * ref_satf((bw - L) / fw + 0.5f);
   float den = 1.0f - T; if (den < 1e-4f) den = 1e-4f;
   return aa * ref_satf((lit - T) / den);
}

/* fwidth is evaluated on the normalized distance, including the curvature
 * of the SDF. Differences are between adjacent lanes of a 2x2 quad. */
static float
ref_dkf_distance(const struct rdraw *r, float u, float v, float sd[4])
{
   if (r->in[0] == MFWS_IN_RSD)
      ref_sdf_image(u, v, r->st[0], sd);
   else
      ref_sample(r->t[0], u, v, sd);
   float n = sqrtf(sd[1] * sd[1] + sd[2] * sd[2]);
   float scale = r->hk[18] != 0.0f ? (n > 1e-6f ? 1.0f / n : 0.0f) : 1.0f;
   return (-sd[0] - r->hk[11]) * scale;
}

static int
ref_dkf(const float *U, const float *sdf, float L, float fw, float o[4])
{
   float nx = sdf[1], ny = sdf[2], nl = sqrtf(nx * nx + ny * ny);
   float inv = nl > 1e-6f ? 1.0f / nl : 0.0f;
   float lit = U[3] * nx * inv + U[4] * ny * inv;
   if (fw < 1e-4f) fw = 1e-4f;
   float h0 = ref_dkf_band(L, fw, U[0], lit, U[1], U[10]);
   float h1 = ref_dkf_band(L, fw, U[5], -lit, U[6], U[10]);
   float h2 = ref_dkf_band(L, fw, U[12], lit, U[13], 1.0f);
   float h3 = ref_dkf_band(L, fw, U[15], -lit, U[16], 1.0f);
   if (h0 + h1 + h2 + h3 < 1e-4f || L < -5.0f) return 0;
   float d0 = 1.0f + U[2] - U[2] * h0; if (d0 < 1e-4f) d0 = 1e-4f;
   float d1 = 1.0f + U[7] - U[7] * h1; if (d1 < 1e-4f) d1 = 1e-4f;
   float d2 = 1.0f + U[14] - U[14] * h2; if (d2 < 1e-4f) d2 = 1e-4f;
   float d3 = 1.0f + U[17] - U[17] * h3; if (d3 < 1e-4f) d3 = 1e-4f;
   float gk = h0 / d0 + h2 / d2, gf = h1 / d1 + h3 / d3;
   for (int c = 0; c < 4; ++c) o[c] = gk * U[20 + c] + gf * U[24 + c];
   return 1;
}

static void
ref_vblur_box(const struct rtex *sat, float u, float v, float r, float o[4])
{
   int sw = sat->w - 1, sh = sat->h - 1;
   float x = sat->normalized ? u * (float)sw : u, y = sat->normalized ? v * (float)sh : v;
   float rp = r < 2.0f ? r * 0.5f + 1.0f : r;
   float hw = rp <= 1.0f ? 0.5f : 1.5f * rp;
   int x0 = (int)floorf(x - hw + 0.5f), x1 = (int)floorf(x + hw - 0.5f);
   int y0 = (int)floorf(y - hw + 0.5f), y1 = (int)floorf(y + hw - 0.5f);
   if (x1 < x0) x1 = x0;
   if (y1 < y0) y1 = y0;
   x0 = x0 < 0 ? 0 : (x0 >= sw ? sw - 1 : x0); x1 = x1 < 0 ? 0 : (x1 >= sw ? sw - 1 : x1);
   y0 = y0 < 0 ? 0 : (y0 >= sh ? sh - 1 : y0); y1 = y1 < 0 ? 0 : (y1 >= sh ? sh - 1 : y1);
   size_t pw = (size_t)sw + 1;
   const float *base = (const float *)sat->base;
   const float *a = base + ((size_t)y0 * pw + (size_t)x0) * 4;
   const float *b = base + ((size_t)y0 * pw + (size_t)x1 + 1) * 4;
   const float *c = base + ((size_t)(y1 + 1) * pw + (size_t)x0) * 4;
   const float *dd = base + ((size_t)(y1 + 1) * pw + (size_t)x1 + 1) * 4;
   float inv = 1.0f / (float)((x1 - x0 + 1) * (y1 - y0 + 1));
   for (int k = 0; k < 4; ++k) o[k] = (dd[k] - b[k] - c[k] + a[k]) * inv;
}

/* rv_vcm_m on premultiplied RGBA s, scale k2 */
static void
ref_vcm(const float *M, const float *P, const float s[4], float k2, float out[4], int clamp_rgb)
{
   float a = s[3], ia = 1.0f / (a > 1e-6f ? a : 1e-6f);
   float c[3] = { s[0] * ia, s[1] * ia, s[2] * ia };
   float o[4];
   for (int k = 0; k < 4; ++k) o[k] = M[k] * c[0] + M[4 + k] * c[1] + M[8 + k] * c[2] + M[12 + k] * a + M[16 + k];
   float fa = ref_satf(o[3]) * k2;
   float rgb[3] = { o[0] * fa, o[1] * fa, o[2] * fa };
   if (P[0] > 0.0f) {
      float d = fa > 1e-6f ? fa : 1e-6f;
      float u[3] = { rgb[0] / d, rgb[1] / d, rgb[2] / d };
      if (P[1] > 0.0f) {
         float m = fmaxf(fmaxf(u[0], u[1]), u[2]);
         if (m > P[0]) { float sc = P[0] / m; u[0] *= sc; u[1] *= sc; u[2] *= sc; }
      } else {
         for (int k = 0; k < 3; ++k) u[k] = fminf(fmaxf(u[k], -0.75f), P[0]);
      }
      for (int k = 0; k < 3; ++k) rgb[k] = u[k] * fa;
   }
   for (int k = 0; k < 3; ++k) out[k] = clamp_rgb ? fminf(fmaxf(rgb[k], 0.0f), fminf(fa, 1.0f)) : rgb[k];
   out[3] = ref_satf(fa);
}

/* rv_texfn */
static void
ref_texfn(const struct rdraw *r, const float c[4], float t, const float other[4], float o[4])
{
   const float *k = r->tf;
   const float a = c[3];
   switch (r->texfn) {
   case MFWS_TF_LUMC: {
      float ia = 1.0f / (a > 1e-4f ? a : 1e-4f);
      float u[3] = { c[0] * ia, c[1] * ia, c[2] * ia };
      float l = ref_satf(u[0] * 0.2126f + u[1] * 0.7152f + u[2] * 0.0722f);
      float y = ref_satf(((l * k[0] + k[1]) * l + k[2]) * l + k[3]);
      for (int i = 0; i < 3; ++i) o[i] = (u[i] + (y - u[i]) * t) * a;
      o[3] = a;
      return;
   }
   case MFWS_TF_CM4:
      for (int i = 0; i < 4; ++i) {
         o[i] = r->hk[16+i];
         for (int j = 0; j < 4; ++j) o[i] += r->hk[4*j+i] * c[j];
      }
      o[3] = ref_satf(o[3]);
      return;
   case MFWS_TF_CM3:
      for (int i = 0; i < 3; ++i) o[i] = (k[i] * c[0] + k[3 + i] * c[1] + k[6 + i] * c[2] + k[9 + i] * a) * t;
      o[3] = a * t;
      return;
   case MFWS_TF_SDRN: {
      memcpy(o, c, 16);
      if (k[1] > 0.0f) {
         if (k[0] == 1.0f) {
            float m = fmaxf(fmaxf(fmaxf(c[0], c[1]), c[2]), a);
            float sc = a / (m > 1e-4f ? m : 1e-4f);
            for (int i = 0; i < 3; ++i) o[i] = c[i] * sc;
         } else {
            float ia = 1.0f / (a > 1e-4f ? a : 1e-4f);
            float u[3] = { c[0] * ia, c[1] * ia, c[2] * ia };
            float m = fmaxf(fmaxf(u[0], u[1]), u[2]);
            float sc = (m > k[0] && m > 0.0f) ? k[0] / m : 1.0f;
            for (int i = 0; i < 3; ++i) o[i] = u[i] * sc * a;
         }
      }
      return;
   }
   case MFWS_TF_GAIN: {
      float g = k[0] < 0.0f ? 0.0f : k[0];
      for (int i = 0; i < 3; ++i) o[i] = fminf(c[i] * g, a);
      o[3] = a;
      return;
   }
   case MFWS_TF_CM3NB:
      for (int i = 0; i < 3; ++i) o[i] = k[i] * c[0] + k[3 + i] * c[1] + k[6 + i] * c[2];
      o[3] = a;
      return;
   default:
      for (int i = 0; i < 4; ++i) o[i] = c[i] + (other[i] - c[i]) * ref_satf(k[i]);
      return;
   }
}

/* fmt: 0 BGRA8, 1 RGBA8, 2 BGR10_XR */
static void
ref_draw(uint32_t *img, int pitch_px, int fmt, const struct rdraw *r)
{
   for (int y = r->y0; y < r->y1; y++)
      for (int x = r->x0; x < r->x1; x++) {
         uint32_t *px = &img[y * pitch_px + x];
         float d[4];
         if (fmt == 2) {
            d[0] = xr10_u8(*px >> 20) / 255.0f; d[1] = xr10_u8(*px >> 10) / 255.0f;
            d[2] = xr10_u8(*px) / 255.0f; d[3] = 1.0f;
         } else {
            unpack(*px, &d[0], &d[1], &d[2], &d[3]);
            if (fmt == 1) { float t0 = d[0]; d[0] = d[2]; d[2] = t0; }
         }
         g_ref_dst = d;
         float in[2][4];
         float pu0 = 0, pv0 = 0, uv0[2] = { 0, 0 }, uv1[2] = { 0, 0 };
         for (int s = 0; s < 2; s++) {
            const float *q = r->uv[s];
            float du = (q[2] - q[0]) / (r->x1 - r->x0), dv = (q[3] - q[1]) / (r->y1 - r->y0);
            float u = q[0] + (x + 0.5f - r->x0) * du, v = q[1] + (y + 0.5f - r->y0) * dv;
            if (!s) { pu0 = fabsf(du); pv0 = fabsf(dv); uv0[0] = u; uv0[1] = v; }
            else { uv1[0] = u; uv1[1] = v; }
            g_ref_st = r->st[s];
            if (!(r->op == MFWS_OP_VBLUR && s == 0))
               ref_input(r->in[s], r->t[s], u, v, fabsf(du), fabsf(dv), in[s]);
         }
         const float ma = fminf(fmaxf(r->col[3], 0.0f), 1.0f);
         float src[4];
         switch (r->op) {
         case MFWS_OP_PNC:
            for (int i = 0; i < 4; i++) src[i] = r->col[i] * in[0][3] * (1 - in[1][3]);
            break;
         case MFWS_OP_BDS:
            for (int i = 0; i < 4; i++) src[i] = in[1][i] * (1 - in[0][3]) + d[i] * in[0][3];
            break;
         case MFWS_OP_BVC:
         case MFWS_OP_VCM: {
            const float *x0 = r->op == MFWS_OP_BVC ? in[1] : d;
            if (r->vcm_ok)
               ref_vcm(r->vcm, r->vcm_p, x0, in[0][3] * ma, src, 1);
            else
               for (int i = 0; i < 4; i++) src[i] = (r->op == MFWS_OP_BVC ? in[1][i] : in[0][i]) * (51.0f / 256.0f);
            break;
         }
         case MFWS_OP_GLASS: {
            float cov = 1.0f, rim = 0.0f;
            if (r->glass_ok) {
               float ax = fabsf(uv0[0]), ay = fabsf(uv0[1]);
               float qx = ax - (r->glass[0] - r->glass[2]), qy = ay - (r->glass[1] - r->glass[2]);
               float ox = qx > 0 ? qx : 0, oy = qy > 0 ? qy : 0;
               float inn = qx > qy ? qx : qy; if (inn > 0) inn = 0;
               float dd = sqrtf(ox * ox + oy * oy) + inn - r->glass[2];
               float aa = pu0 > pv0 ? pu0 : pv0; if (aa < 1e-3f) aa = 1e-3f;
               cov = ref_satf(0.5f - dd / aa);
               float e = fabsf(dd / aa + 1.0f);
               rim = 1.0f - e; rim = rim < 0 ? 0 : rim;
            }
            float a = (0.16f + 0.30f * rim) * cov;
            float q = (float)(uint32_t)(a * 255.0f + 0.5f) / 255.0f;
            src[0] = src[1] = src[2] = src[3] = q;
            break;
         }
         case MFWS_OP_LRP:
            for (int i = 0; i < 4; i++) src[i] = in[1][i] + (in[0][i] - in[1][i]) * ma;
            break;
         case MFWS_OP_ADD:
            for (int i = 0; i < 4; i++) src[i] = in[1][i] + in[0][i];
            break;
         case MFWS_OP_SPL:
            for (int i = 0; i < 4; i++) src[i] = r->col[i] * in[0][3];
            break;
         case MFWS_OP_S1A:
            for (int i = 0; i < 4; i++) src[i] = r->col[i] * (1.0f - in[0][3]);
            break;
         case MFWS_OP_BLUR: {
            float acc[4] = { 0, 0, 0, 0 };
            const int nsg = r->blur_sym == 2 ? 4 : r->blur_sym == 1 ? 2 : 1;
            for (int k = 0; k < r->blur_taps; k++)
               for (int g = 0; g < nsg; g++) {
                  /* sym 1: +o, -o; sym 2: (+x,+y), (+x,-y), (-x,+y), (-x,-y) */
                  float sx = (r->blur_sym == 1 ? g == 1 : g >= 2) ? -1.0f : 1.0f;
                  float sy = (r->blur_sym == 1 ? g == 1 : (g & 1)) ? -1.0f : 1.0f;
                  float tc[4];
                  ref_sample(r->t[0], uv0[0] + sx * r->blur_off[2 * k], uv0[1] + sy * r->blur_off[2 * k + 1], tc);
                  for (int i = 0; i < 4; i++) acc[i] += r->blur_w[k] * tc[i];
               }
            if (r->blur_div_a) {
               float inv = 1.0f / (acc[3] > 0.001f ? acc[3] : 0.001f);
               for (int i = 0; i < 4; i++) acc[i] *= inv;
            }
            src[0] = acc[0] * r->blur_edr; src[1] = acc[1] * r->blur_edr; src[2] = acc[2] * r->blur_edr;
            src[3] = acc[3];
            break;
         }
         case MFWS_OP_VBLUR: {
            const float *U = r->vb;
            int fill = U[9] > 0.0f || U[10] > 0.0f || U[11] > 0.0f;
            float mx = 1.0f, my = 1.0f;
            if (r->in[1] == MFWS_IN_TEX && r->t[1]) {
               float m[4];
               ref_sample(r->t[1], uv1[0], uv1[1], m);
               mx = fill ? m[0] : m[3];
               my = fill ? m[1] : m[3];
            }
            float rad = U[0] * ref_satf(mx), wy = ref_satf(my);
            float c[4];
            ref_vblur_box(r->t[0], uv0[0], uv0[1], rad, c);
            if (U[2] == 2.0f) {
               float nn[4];
               ref_vblur_box(r->t[0], uv0[0], uv0[1] + U[3], rad, nn);
               float k = 1.0f / (nn[3] > 0.001f ? nn[3] : 0.001f);
               for (int i = 0; i < 4; ++i) c[i] *= k;
            } else if (U[2] == 1.0f) {
               float k = 1.0f / (c[3] > 0.001f ? c[3] : 0.001f);
               c[0] *= k; c[1] *= k; c[2] *= k; c[3] = 1.0f;
            }
            if (fill) {
               float f[4];
               ref_vblur_box(r->t[0], uv0[0], uv0[1], U[8], f);
               for (int channel = 0; channel < 3; ++channel)
                  f[channel] /= fmaxf(f[3], 1e-4f);
               float ia = 1.0f / (c[3] > 1e-4f ? c[3] : 1e-4f);
               float dk = U[9] * wy, lt = U[10] * wy, nm = ref_satf(U[11] * wy);
               for (int i = 0; i < 3; ++i) {
                  float un = c[i] * ia, lo = un < f[i] ? un : f[i], hi = un < f[i] ? f[i] : un;
                  float xv = lo * dk + hi * lt + (1.0f - (dk + lt)) * un;
                  xv = xv + (f[i] - xv) * nm;
                  c[i] = xv * c[3];
               }
            }
            float fade = ref_satf(U[6] * rad + U[7]);
            src[0] = c[0] * fade * r->vb_edr; src[1] = c[1] * fade * r->vb_edr;
            src[2] = c[2] * fade * r->vb_edr; src[3] = c[3] * fade;
            break;
         }
         case MFWS_OP_SDF_RIM: {
            float dd, fw;
            if (r->in[0] == MFWS_IN_REF) {
               dd = fmaxf(fabsf(uv0[0]), fabsf(uv0[1])) - 1.0f;
               float dx = fmaxf(fabsf(uv0[0] + pu0), fabsf(uv0[1])) - 1.0f - dd;
               float dy = fmaxf(fabsf(uv0[0]), fabsf(uv0[1] + pv0)) - 1.0f - dd;
               fw = fabsf(dx) + fabsf(dy);
            } else {
               float sd[4];
               if (r->in[0] == MFWS_IN_RSD)
                  ref_sdf_image(uv0[0], uv0[1], r->st[0], sd);
               else
                  ref_sample(r->t[0], uv0[0], uv0[1], sd);
               float sw = (r->in[0] == MFWS_IN_TEX && r->t[0]->normalized) ? (float)r->t[0]->w : 1.0f;
               float sh = (r->in[0] == MFWS_IN_TEX && r->t[0]->normalized) ? (float)r->t[0]->h : 1.0f;
               fw = 0.5f * (pu0 * sw + pv0 * sh);
               dd = sd[0];
            }
            float cov = ref_sdf_rim(dd, fw, r->hk[0], r->hk[1] != 0.0f);
            if (cov <= 0.0f) continue;
            for (int i = 0; i < 4; i++) src[i] = r->col[i] * cov;
            break;
         }
         case MFWS_OP_SDF_DKF: {
            float sd[4], peer[4];
            float du = (r->uv[0][2] - r->uv[0][0]) / (r->x1 - r->x0);
            float dv = (r->uv[0][3] - r->uv[0][1]) / (r->y1 - r->y0);
            float L = ref_dkf_distance(r, uv0[0], uv0[1], sd);
            float lx = ref_dkf_distance(r, uv0[0] + ((x & 1) ? -du : du), uv0[1], peer);
            float ly = ref_dkf_distance(r, uv0[0], uv0[1] + ((y & 1) ? -dv : dv), peer);
            if (!ref_dkf(r->hk, sd, L, fabsf(lx - L) + fabsf(ly - L), src)) continue;
            break;
         }
         case MFWS_OP_IMG:
            if (r->texfn == MFWS_TF_CMA) {
               float ca = ref_satf(r->col[3]);
               for (int i = 0; i < 3; i++) src[i] = ref_satf(r->col[i]) * ca;
               src[3] = ca;
               break;
            }
            if (r->texfn) {
               ref_texfn(r, in[0], ma, in[1], src);
               break;
            }
            /* fall through */
         default:
            for (int i = 0; i < 4; i++) {
               switch (r->op) {
               case MFWS_OP_COLOR: src[i] = r->col[i]; break;
               case MFWS_OP_IMG: src[i] = in[0][i] * r->col[i]; break;
               case MFWS_OP_MUA: src[i] = in[0][i] * r->col[i] * in[1][3]; break;
               case MFWS_OP_M1A: src[i] = in[0][i] * r->col[i] * (1 - in[1][3]); break;
               default: src[i] = i == 3 ? in[0][3] : 0; break;
               }
            }
            break;
         }
         const float src_a_raw = src[3]; /* Bvcm weighs with the unclamped stage alpha */
         for (int i = 0; i < 4; i++) src[i] = ref_satf(src[i]);
         float o[4];
         if (r->blend == MFWS_BLEND_PLUS_DARKER) {
            const float sa = src[3];
            if (sa == 0.0f) {
               memcpy(o, d, 16);
            } else {
               for (int i = 0; i < 3; i++) o[i] = fminf(d[i] - sa * d[i] + fmaxf(src[i] - sa + sa * d[i], 0.0f), 1.0f);
               o[3] = sa + d[3] - sa * d[3];
            }
         } else if (r->blend == MFWS_BLEND_VCM) {
            if (!r->bvcm_ok) {
               memcpy(o, d, 16);
            } else {
               float v[4];
               ref_vcm(r->bvcm, r->bvcm_p, d, src_a_raw, v, 0);
               for (int i = 0; i < 4; i++) o[i] = ref_satf(v[i] + d[i] * (1 - v[3]));
            }
         } else if (r->blend == MFWS_BLEND_ADC) {
            for (int i = 0; i < 4; i++) o[i] = ref_satf((__fp16)((__fp16)src[i] + d[i]));
         } else if (r->blend == MFWS_BLEND_DRK) {
            /* UberShader Darken: min(s Da, d Sa) + s (1 - Da) + d (1 - Sa); a = Sa + Da - Sa Da */
            const float sa = src[3], da = d[3];
            for (int i = 0; i < 3; i++)
               o[i] = ref_satf(fminf(src[i] * da, d[i] * sa) + src[i] * (1.0f - da) + d[i] * (1.0f - sa));
            o[3] = ref_satf(sa + da - sa * da);
         } else if (r->blend == MFWS_BLEND_CDG) {
            const float sa = src[3], da = d[3], invS = 1.0f - sa, invD = 1.0f - da, sa2 = sa * sa;
            for (int i = 0; i < 3; i++) {
               float base = d[i] * invS + src[i] * invD;
               float den = sa - src[i]; if (den < 1e-4f) den = 1e-4f;
               float bb = (sa2 * d[i]) / den; if (bb > sa) bb = sa;
               o[i] = ref_satf(base + bb);
            }
            o[3] = ref_satf(da * invS + sa * invD + sa * da);
         } else {
            for (int i = 0; i < 4; i++) {
               if (r->blend == 0) o[i] = src[i];
               else if (r->blend == 1) o[i] = src[i] + d[i] * (1 - src[3]);
               else {
                  const int a = i == 3;
                  float sf = ref_factor(r->bs[a ? 3 : 0], i, src, d), df = ref_factor(r->bs[a ? 4 : 1], i, src, d);
                  int op = r->bs[a ? 5 : 2];
                  float sv = src[i] * sf, dv = d[i] * df;
                  o[i] = op == 1 ? sv - dv : op == 2 ? dv - sv : op == 3 ? fminf(sv, dv) : op == 4 ? fmaxf(sv, dv) : sv + dv;
               }
            }
         }
         const uint8_t wm = r->wm ? r->wm : 15;
         if (!(wm & 8)) o[0] = d[0];
         if (!(wm & 4)) o[1] = d[1];
         if (!(wm & 2)) o[2] = d[2];
         if (!(wm & 1)) o[3] = d[3];
         if (fmt == 2)
            *px = u8_to_xr10(o[0]) << 20 | u8_to_xr10(o[1]) << 10 | u8_to_xr10(o[2]);
         else
            *px = fmt == 1 ? pack(o[2], o[1], o[0], o[3]) : pack(o[0], o[1], o[2], o[3]);
      }
}

static int
gpu_rdraw(uint32_t conn, struct mfws_surface dst, const struct rdraw *r, const struct mfws_surface *ts)
{
   struct mfws_vertex v[4];
   const float xs[4] = { r->x0, r->x1, r->x0, r->x1 }, ys[4] = { r->y0, r->y0, r->y1, r->y1 };
   for (int i = 0; i < 4; i++) {
      const int ix = (i & 1), iy = (i >> 1);
      v[i] = (struct mfws_vertex){ xs[i], ys[i], r->uv[0][ix ? 2 : 0], r->uv[0][iy ? 3 : 1],
                                   r->uv[1][ix ? 2 : 0], r->uv[1][iy ? 3 : 1],
                                   r->col[0], r->col[1], r->col[2], r->col[3] };
   }
   struct mfws_draw d;
   memset(&d, 0, sizeof(d));
   d.dst = dst;
   d.op = r->op; d.in[0] = r->in[0]; d.in[1] = r->in[1];
   for (int s = 0; s < 2; s++)
      if (r->t[s])
         d.tex[s] = ts[s];
   d.blend = r->blend;
   memcpy(d.blend_state, r->bs, 6);
   d.write_mask = r->wm;
   d.texfn = r->texfn;
   memcpy(d.tf, r->tf, sizeof(d.tf));
   d.vcm_ok = r->vcm_ok; memcpy(d.vcm, r->vcm, sizeof(d.vcm)); memcpy(d.vcm_p, r->vcm_p, sizeof(d.vcm_p));
   d.bvcm_ok = r->bvcm_ok; memcpy(d.bvcm, r->bvcm, sizeof(d.bvcm)); memcpy(d.bvcm_p, r->bvcm_p, sizeof(d.bvcm_p));
   d.unbounded = r->unbounded;
   memcpy(d.st, r->st, sizeof(d.st));
   memcpy(d.glass, r->glass, sizeof(d.glass));
   d.glass_ok = r->glass_ok;
   memcpy(d.blur_off, r->blur_off, sizeof(d.blur_off));
   memcpy(d.blur_w, r->blur_w, sizeof(d.blur_w));
   d.blur_edr = r->blur_edr;
   d.blur_taps = r->blur_taps;
   d.blur_div_a = r->blur_div_a;
   d.blur_sym = r->blur_sym;
   memcpy(d.vb, r->vb, sizeof(d.vb));
   d.vb_edr = r->vb_edr;
   memcpy(d.hk, r->hk, sizeof(d.hk));
   d.sdf_k = r->sdf_k;
   d.clip_x1 = (int)dst.width; d.clip_y1 = (int)dst.height;
   d.verts = v; d.count = 4; d.strip = 1;
   return mfws_draw(conn, &d);
}

static int
compare_region(const char *name, const uint32_t *fb, const uint32_t *ref, int pitch_px, int x0, int y0, int x1,
               int y1, int tol)
{
   int n = 0, rb = 0;
   uint32_t g0 = 0, w0 = 0;
   int fx = 0, fy = 0;
   for (int y = y0; y < y1; y++)
      for (int x = x0; x < x1; x++) {
         n++;
         if (!close_px(fb[y * pitch_px + x], ref[y * pitch_px + x], tol)) {
            if (!rb) { g0 = fb[y * pitch_px + x]; w0 = ref[y * pitch_px + x]; fx = x; fy = y; }
            rb++;
         }
      }
   printf("  %-22s %5d of %5d wrong", name, rb, n);
   if (rb)
      printf(" (first (%d,%d): got 0x%08x want 0x%08x)", fx, fy, g0, w0);
   printf("\n");
   return rb;
}

static void
ref_cs_get_bgra(const uint32_t *px, int sw, int sh, int x, int y, float o[4])
{
   o[0] = o[1] = o[2] = o[3] = 0.0f;
   if (x < 0 || y < 0 || x >= sw || y >= sh)
      return;
   uint32_t p = px[y * sw + x];
   o[0] = (float)((p >> 16) & 255u) / 255.0f;
   o[1] = (float)((p >> 8) & 255u) / 255.0f;
   o[2] = (float)(p & 255u) / 255.0f;
   o[3] = (float)(p >> 24) / 255.0f;
}

static void
ref_cs_bilin_bgra(const uint32_t *px, int sw, int sh, float x, float y, float o[4])
{
   x -= 0.5f; y -= 0.5f;
   int x0 = (int)floorf(x), y0 = (int)floorf(y);
   float fx = x - (float)x0, fy = y - (float)y0;
   float a[4], b[4], c[4], d[4];
   ref_cs_get_bgra(px, sw, sh, x0, y0, a);
   ref_cs_get_bgra(px, sw, sh, x0 + 1, y0, b);
   ref_cs_get_bgra(px, sw, sh, x0, y0 + 1, c);
   ref_cs_get_bgra(px, sw, sh, x0 + 1, y0 + 1, d);
   for (int k = 0; k < 4; k++)
      o[k] = (a[k] * (1.0f - fx) + b[k] * fx) * (1.0f - fy) + (c[k] * (1.0f - fx) + d[k] * fx) * fy;
}

static uint32_t
ref_pack_bgra(const float c[4])
{
   uint32_t r = (uint32_t)(ref_satf(c[0]) * 255.0f + 0.5f);
   uint32_t g = (uint32_t)(ref_satf(c[1]) * 255.0f + 0.5f);
   uint32_t b = (uint32_t)(ref_satf(c[2]) * 255.0f + 0.5f);
   uint32_t a = (uint32_t)(ref_satf(c[3]) * 255.0f + 0.5f);
   return (a << 24) | (r << 16) | (g << 8) | b;
}

/* a clear-only job becomes the next pass's clear on its target, unless something samples the
 * target first; a CPU-written texture is cache-synced once per content generation, not once per job */
static bool
cl_has_handle(const struct mf_submit_cl *c, uint32_t h, int *idx)
{
   for (uint32_t i = 0; i < c->bo_handle_count; i++)
      if (c->bo_handles[i] == h) {
         if (idx)
            *idx = (int)i;
         return true;
      }
   return false;
}

static void
test_clearfold_synctrack(uint32_t conn, struct mf_offline *off)
{
   struct mf_bo *ba = mf_bo_create(&g_dev, 64 * 4 * 64, "fold_a");
   struct mf_bo *bb = mf_bo_create(&g_dev, 64 * 4 * 64, "fold_b");
   struct mf_bo *bt = mf_bo_create(&g_dev, 64 * 4 * 64, "fold_t");
   if (!ba || !bb || !bt) {
      printf("FAIL clearfold BOs\n");
      g_fail++;
      return;
   }
   const struct mfws_surface sa = surf(ba, 64, 64, 256, 4), sb = surf(bb, 64, 64, 256, 4);
   const float z4[4] = { 0, 0, 0, 0 }, c[4] = { 1, 0, 0, 1 };
   struct mfws_vertex v[4];
   struct mfws_draw d;
   rect(v, 8, 8, 40, 40, 0, 0, 64, 64, c);
   uint32_t n0 = off->cl_count;
   int fails = 0;

   /* clear A, draw B, draw A: two jobs, the clear rides on A's pass */
   mfws_clear(conn, &sa, z4);
   memset(&d, 0, sizeof(d));
   d.dst = sb; d.fs = MFWS_FS_COLOR; d.clip_x1 = 64; d.clip_y1 = 64; d.verts = v; d.count = 4; d.strip = 1;
   mfws_draw(conn, &d);
   d.dst = sa;
   mfws_draw(conn, &d);
   mfws_flush();
   const uint32_t n1 = off->cl_count;
   if (n1 - n0 != 2) {
      printf("FAIL clearfold: clear A, draw B, draw A gave %u jobs (want 2)\n", n1 - n0);
      fails++;
   }

   /* clear A, then B samples A: the clear goes first, on its own */
   mfws_clear(conn, &sa, z4);
   memset(&d, 0, sizeof(d));
   d.dst = sb; d.fs = MFWS_FS_TEX; d.blend = 1; d.clip_x1 = 64; d.clip_y1 = 64; d.verts = v; d.count = 4; d.strip = 1;
   d.tex[0] = sa; d.tex[0].normalized = 0; d.tex[0].linear = 0;
   mfws_draw(conn, &d);
   mfws_flush();
   const uint32_t n2 = off->cl_count;
   if (n2 - n1 != 2 || cl_has_handle(&off->cl[n1], bb->handle, NULL) || !cl_has_handle(&off->cl[n1 + 1], bb->handle, NULL)) {
      printf("FAIL clearfold: a sampled cleared target must be cleared first (%u jobs)\n", n2 - n1);
      fails++;
   }

   /* a held clear alone is submitted by the flush */
   mfws_clear(conn, &sa, z4);
   mfws_flush();
   const uint32_t n3 = off->cl_count;
   if (n3 - n2 != 1) {
      printf("FAIL clearfold: a held clear was not flushed (%u jobs)\n", n3 - n2);
      fails++;
   }

   /* another renderer takes over the clear of A, held or still open; B's draw is submitted as usual */
   for (int held = 0; held < 2; held++) {
      const uint32_t before = off->cl_count;
      mfws_clear(conn, &sa, z4);
      if (held) {
         memset(&d, 0, sizeof(d));
         d.dst = sb; d.fs = MFWS_FS_COLOR; d.clip_x1 = 64; d.clip_y1 = 64; d.verts = v; d.count = 4; d.strip = 1;
         mfws_draw(conn, &d);
      }
      const bool other = mfws_take_clear(&sb), first = mfws_take_clear(&sa), second = mfws_take_clear(&sa);
      mfws_flush();
      if (other || !first || second || off->cl_count - before != (uint32_t)held) {
         printf("FAIL clearfold: taken clear (%d): %d %d %d, %u jobs\n", held, other, first, second, off->cl_count - before);
         fails++;
      }
   }
   /* a coloured clear stays with the compositor */
   mfws_clear(conn, &sa, c);
   if (mfws_take_clear(&sa)) {
      printf("FAIL clearfold: a coloured clear was handed over\n");
      fails++;
   }
   mfws_flush();

   /* synctrack: T (CPU-written, gen 77) is synced by the first job only; gen 78 is synced again */
   struct mfws_surface st = surf(bt, 64, 64, 256, 4);
   st.gpu_clean = 0;
   uint32_t mask_bit[3] = { 0, 0, 0 };
   const uint64_t gens[3] = { 77, 77, 78 };
   for (int k = 0; k < 3; k++) {
      st.gen = gens[k];
      memset(&d, 0, sizeof(d));
      d.dst = sb; d.fs = MFWS_FS_TEX; d.blend = 1; d.clip_x1 = 64; d.clip_y1 = 64; d.verts = v; d.count = 4;
      d.strip = 1; d.tex[0] = st; d.tex[0].normalized = 0; d.tex[0].linear = 0;
      const uint32_t nb = off->cl_count;
      mfws_draw(conn, &d);
      mfws_flush();
      int idx = -1;
      if (off->cl_count != nb + 1 || !cl_has_handle(&off->cl[nb], bt->handle, &idx) || idx >= 64) {
         printf("FAIL synctrack: job %d not encoded\n", k);
         fails++;
         continue;
      }
      mask_bit[k] = (uint32_t)((off->cl[nb].bo_nosync_mask >> idx) & 1u);
   }
   if (mask_bit[0] != 0 || mask_bit[1] != 1 || mask_bit[2] != 0) {
      printf("FAIL synctrack: no-sync bits %u %u %u (want 0 1 0)\n", mask_bit[0], mask_bit[1], mask_bit[2]);
      fails++;
   }
   printf("clearfold/synctrack: %s\n", fails ? "FAILED" : "6 clear-fold + 3 sync cases checked");
   g_fail += fails;
}

/* A picture drawn between two of its mip levels reads both of them, and nothing outside its buffer. */
static void
test_mip_levels(uint32_t conn, struct mf_offline *off)
{
   /* 64 x 64, then 32 x 32, then 16 x 16 */
   struct mf_bo *target = mf_bo_create(&g_dev, 64 * 4 * 64, "mip_target");
   struct mf_bo *chain = mf_bo_create(&g_dev, 256 * 64 + 128 * 32 + 64 * 16, "mip_chain");
   if (!target || !chain) {
      printf("FAIL mip level BOs\n");
      g_fail++;
      return;
   }
   const float c[4] = { 1, 1, 1, 1 };
   struct mfws_vertex v[4];
   rect(v, 0, 0, 24, 24, 0, 0, 1, 1, c);
   struct mfws_draw d;
   memset(&d, 0, sizeof(d));
   d.dst = surf(target, 64, 64, 256, 4);
   d.fs = MFWS_FS_TEX; d.blend = 1; d.clip_x1 = 64; d.clip_y1 = 64; d.verts = v; d.count = 4; d.strip = 1;
   d.tex[0] = surf(chain, 32, 32, 128, 4);
   d.tex[0].len = 256 * 64 + 128 * 32 + 64 * 16;
   d.tex[0].bo_offset = 256 * 64;
   d.tex[0].normalized = 1; d.tex[0].linear = 1;
   d.tex[0].next_width = 16; d.tex[0].next_height = 16; d.tex[0].next_pitch = 64; d.tex[0].next_offset = 128 * 32;
   d.tex[0].next_mix = 0.4f;
   int fails = 0;
   const uint32_t jobs = off->cl_count;
   if (mfws_draw(conn, &d) != 1) fails++;
   mfws_flush();
   if (off->cl_count != jobs + 1) fails++;
   d.tex[0].next_offset += 4;      /* the last row ends after the buffer */
   if (mfws_draw(conn, &d)) fails++;
   d.tex[0].next_offset -= 4;
   d.tex[0].next_pitch = 60;       /* rows overlap */
   if (mfws_draw(conn, &d)) fails++;
   d.tex[0].next_pitch = 64;
   d.tex[0].normalized = 0;        /* texel coordinates belong to one level */
   if (mfws_draw(conn, &d)) fails++;
   mfws_flush();
   printf("%s pictures between two mip levels\n", fails ? "FAIL" : "PASS");
   g_fail += fails;
}

/* A BGRA8 display surface and its scanout buffer are written by the same job: one load at most, two stores. */
static void
test_scanout_copy(uint32_t conn, struct mf_offline *off)
{
   enum { SW = 1920, SH = 1080, PITCH = SW * 4, SCAN_PITCH = PITCH + 64 };
   struct mf_bo *fb = mf_bo_create(&g_dev, PITCH * SH, "display surface");
   struct mf_bo *back = mf_bo_create(&g_dev, SCAN_PITCH * SH, "scanout");
   if (!fb || !back) {
      printf("FAIL scanout copy BOs\n");
      g_fail++;
      return;
   }
   const struct mfws_surface src = surf(fb, SW, SH, PITCH, 4), scan = surf(back, SW, SH, SCAN_PITCH, 4);
   const float white[4] = { 1, 1, 1, 1 }, black[4] = { 0, 0, 0, 1 };
   int none[1][4] = { { 10, 10, 20, 20 } };
   int far[2][4] = { { 10, 10, 20, 20 }, { 1900, 1000, 1920, 1080 } };
   struct mfws_vertex v[4];
   struct mfws_draw d;
   memset(&d, 0, sizeof(d));
   d.dst = src; d.fs = MFWS_FS_COLOR; d.clip_x1 = SW; d.clip_y1 = SH; d.verts = v; d.count = 4; d.strip = 1;
   int fails = 0;
#define EXPECT(c) do { if (!(c)) { printf("FAIL scanout copy line %d: %s\n", __LINE__, #c); fails++; } } while (0)
   struct mf_cl_stats st;
   uint32_t at = off->cl_count;
   /* exactly one more job, still in its command buffers */
#define NEXT() do { \
      EXPECT(off->cl_count == ++at); \
      memset(&st, 0, sizeof(st)); \
      EXPECT(!mf_validate_submit(&g_dev, &off->cl[at - 1], off->bos, off->bo_count, &st, stdout)); \
   } while (0)

   /* unpaired, or nothing queued: the caller copies */
   rect(v, 8, 8, 40, 40, 0, 0, 1, 1, white);
   EXPECT(mfws_draw(conn, &d) && !mfws_onepass(&src, scan.handle, none, 1));
   mfws_flush();
   NEXT();
   EXPECT(st.stores == 1 && !cl_has_handle(&off->cl[at - 1], scan.handle, NULL));
   const uint32_t one = st.supertiles;
   mfws_onepass_pair(&src, &scan);
   EXPECT(!mfws_onepass(&src, scan.handle, none, 1));

   /* damage inside the drawn tiles adds a store and nothing else */
   mfws_draw(conn, &d);
   EXPECT(!mfws_onepass(&src, scan.handle + 1000, none, 1) && !mfws_onepass(&src, scan.handle, none, 0));
   EXPECT(mfws_onepass(&src, scan.handle, none, 1) && !mfws_onepass(&src, scan.handle, none, 1));
   mfws_flush();
   NEXT();
   EXPECT(st.loads == 1 && st.load_addr[0] == src.va);
   EXPECT(st.stores == 2 && st.store_addr[0] == src.va && st.store_addr[1] == scan.va && st.supertiles == one);

   /* a later draw belongs to the next picture */
   mfws_draw(conn, &d);
   EXPECT(mfws_onepass(&src, scan.handle, none, 1));
   mfws_draw(conn, &d);
   mfws_flush();
   at++;
   NEXT();
   EXPECT(st.stores == 1 && !cl_has_handle(&off->cl[at - 1], scan.handle, NULL));

   /* earlier damage elsewhere: its tiles are loaded and stored without a draw */
   mfws_draw(conn, &d);
   EXPECT(mfws_onepass(&src, scan.handle, far, 2));
   mfws_flush();
   NEXT();
   EXPECT(st.stores == 2 && st.supertiles > one && st.supertiles < 8 && st.draws == 1);

   /* tiles an opaque draw replaces are not loaded */
   rect(v, 0, 0, SW, SH, 0, 0, 1, 1, white);
   mfws_draw(conn, &d);
   EXPECT(mfws_onepass(&src, scan.handle, far, 2));
   mfws_flush();
   NEXT();
   EXPECT(st.loads == 0 && st.stores == 2);

   /* a clear covers the whole surface */
   rect(v, 8, 8, 40, 40, 0, 0, 1, 1, white);
   mfws_clear(conn, &src, black);
   mfws_draw(conn, &d);
   EXPECT(mfws_onepass(&src, scan.handle, none, 1));
   mfws_flush();
   NEXT();
   EXPECT(st.loads == 0 && st.stores == 2 && st.supertiles > 100);

   mfws_onepass_forget(scan.handle);
   mfws_draw(conn, &d);
   EXPECT(!mfws_onepass(&src, scan.handle, none, 1));
   mfws_flush();
   NEXT();
   EXPECT(st.stores == 1);

   /* with the batch gone, a job of its own loads the surface and stores the scanout buffer, only where needed */
   EXPECT(mfws_copy_tiles(&src, &scan, far, 2));
   mfws_flush();
   NEXT();
   EXPECT(st.loads == 1 && st.load_addr[0] == src.va && st.draws == 0);
   EXPECT(st.stores == 1 && st.store_addr[0] == scan.va && st.supertiles > one && st.supertiles < 8);

   /* it comes after the drawing that is still open, and a later draw does not join it */
   mfws_draw(conn, &d);
   EXPECT(mfws_copy_tiles(&src, &scan, none, 1));
   mfws_flush();
   at++;
   NEXT();
   EXPECT(st.draws == 0 && st.stores == 1 && st.store_addr[0] == scan.va);
   EXPECT(mfws_copy_tiles(&src, &scan, none, 1));
   mfws_draw(conn, &d);
   mfws_flush();
   at++;
   NEXT();
   EXPECT(st.draws == 1 && st.stores == 1 && st.store_addr[0] == src.va);

   /* surfaces that differ are drawn, and nothing is queued for them */
   struct mfws_surface other = scan;
   other.height--;
   EXPECT(!mfws_copy_tiles(&src, &other, none, 1) && !mfws_copy_tiles(&src, &src, none, 1) &&
          !mfws_copy_tiles(&src, &scan, none, 0));
   mfws_flush();
   EXPECT(off->cl_count == at);
#undef NEXT
#undef EXPECT
   printf("scanout copy: %s\n", fails ? "FAILED" : "stores, loads and damage checked");
   g_fail += fails;
}

/* 64x64 output on a subregion of a 1080p half-float composite.
 * Measure end-to-end including TFU, after warming the four slots. */
static int
blur_bench(uint32_t conn)
{
   enum { sw = 1920, sh = 1080, n = 64 };
   struct mf_bo *src = mf_bo_create(&g_dev, sw * sh * 8, "composite");
   struct mf_bo *dst = mf_bo_create(&g_dev, n * n * 4, "blur_dst");
   if (!src || !dst)
      return 2;
   __fp16 *pixels = src->map;
   for (unsigned i = 0; i < sw * sh * 4; i++)
      pixels[i] = (__fp16)(((i * 197u ^ (i >> 7)) & 255) / 255.0f);
   if (!g_dev.ops->bo_sync(g_dev.backend, src))
      return 2;
   struct mfws_surface t = surf(src, sw, sh, sw*8, 8);
   t.fmt = MFWS_FMT_RGBA16F_RAW;
   t.normalized = t.linear = t.gpu_clean = 1;
   struct mfws_surface target = surf(dst, n, n, n*4, 4);
   const struct rtex rt = {src->map, sw, sh, sw*8, MFWS_FMT_RGBA16F_RAW, 1, 1};
   struct rdraw d = { .x1 = n, .y1 = n, .col = {1,1,1,1}, .op = MFWS_OP_BLUR,
      .in = {MFWS_IN_TEX}, .t = {&rt}, .blur_taps = 4, .blur_sym = 2, .blur_edr = 1 };
   for (int i = 0; i < 4; i++) {
      d.blur_off[2*i] = (i + 0.375f) / sw;
      d.blur_off[2*i+1] = (3.125f - i) / sh;
      d.blur_w[i] = 0.0625f;
   }
   int bad = 0;
   for (int scale = 1; scale <= 4; scale *= 2)
   for (int edge = 0; edge < 2; edge++) {
      float u = edge ? -5 : 761, v = edge ? sh - n*scale + 8 : 523;
      d.uv[0][0] = u/sw; d.uv[0][1] = v/sh;
      d.uv[0][2] = (u+n*scale)/sw; d.uv[0][3] = (v+n*scale)/sh;
      uint32_t ref[n*n] = {0};
      ref_draw(ref, n, 0, &d);
      uint64_t dt[101];
      struct mf_perf_counters c;
      for (int i = -8; i < 101; i++) {
         if (!i) mf_perf_take_reset(NULL);
         uint64_t a = mf_perf_now_ns();
         if (!gpu_rdraw(conn, target, &d, &t))
            return 2;
         mfws_flush();
         if (i >= 0) dt[i] = mf_perf_now_ns() - a;
      }
      mf_perf_take_reset(&c);
      for (unsigned i = 1; i < 101; i++)
         for (unsigned j = i; j && dt[j] < dt[j-1]; j--) {
            uint64_t a = dt[j]; dt[j] = dt[j-1]; dt[j-1] = a;
         }
      printf("blur %dx %d: p50 %.1f us, p95 %.1f us, %u TFUs (avg %.1f us)\n", scale, edge, dt[50]/1e3, dt[95]/1e3, c.k_tfus, c.k_tfu_ns/101000.);
      bad += compare_region("cropped half blur", dst->map, ref, n, 0, 0, n, n, 2);
   }
   return bad != 0;
}

// A white strip over transparent black has unit straight RGB for every
// box with nonzero coverage. Moving the right edge must not tint the strip.
static int
coverage_grid(uint32_t conn, int hardware, unsigned width, unsigned height)
{
   enum { N = 64 };
   const unsigned P = width + 1, Q = height + 1;
   struct mf_bo *dst = mf_bo_create(&g_dev, N*N*4, "coverage");
   if (!dst) return 2;
   struct mfws_surface target = surf(dst, N, N, N*4, 4);
   int failures = 0;
   for (unsigned end = 57; end >= 33; end -= 12) {
      float *sum = calloc(P*Q*4, sizeof(float));
      if (!sum) return 2;
      for (unsigned y = 0; y < Q; ++y) {
         const unsigned rows = y < 19 ? 0 : (y > 46 ? 27 : y - 19);
         for (unsigned x = 0; x < P; ++x) {
            unsigned cols = x < 8 ? 0 : (x > end ? end : x) - 8;
            for (int c = 0; c < 4; ++c) sum[4*(y*P+x)+c] = rows * cols;
         }
      }
      const struct rtex table = { (const uint8_t *)sum, P, Q, P*16, MFWS_FMT_RGBA32F, 1, 0 };
      struct mfws_surface src = { .width = P, .height = Q, .pitch = P*16, .len = P*Q*16,
         .bpp = 16, .fmt = MFWS_FMT_RGBA32F, .normalized = 1, .cpu = sum };
      struct rdraw d = { .x1 = N, .y1 = N, .uv = {{0,0,(float)N/width,(float)N/height}}, .col = {1,1,1,1},
         .op = MFWS_OP_VBLUR, .in = {MFWS_IN_TEX, MFWS_IN_WHT}, .t = {&table},
         .vb = {1.6f,1,1,0,1.f/width,1.f/height,1,2,12.8f,.4f,.6f,.25f}, .vb_edr = 1 };
      const int trials = hardware && width != N ? 9 : 1;
      uint64_t times[9];
      struct mf_perf_counters metrics;
      for (int i = 0; i < trials; ++i) {
         if (hardware) mf_perf_take_reset(NULL);
         const uint64_t before = mf_perf_now_ns();
         if (!gpu_rdraw(conn, target, &d, &src)) return 2;
         mfws_flush();
         times[i] = mf_perf_now_ns() - before;
         if (hardware) mf_perf_take_reset(&metrics);
         for (int j = i; j > 0 && times[j] < times[j-1]; --j) {
            uint64_t tmp = times[j]; times[j] = times[j-1]; times[j-1] = tmp;
         }
      }
      if (trials > 1)
         printf("coverage %ux%u median %.1f us sync %llu KiB\n", width, height,
                times[trials/2] / 1000., (unsigned long long)(metrics.sync_bytes / 1024));
      uint32_t ref[N*N] = {0};
      ref_draw(ref, N, 0, &d);
      const unsigned index = 32*N + 32;
      uint32_t expected = ref[index];
      uint32_t measured = hardware ? ((uint32_t *)dst->map)[index] : expected;
      printf("coverage edge %u reference %08x %s %08x\n", end, expected,
             hardware ? "GPU" : "offline", measured);
      failures += expected != 0xffffffffu || measured != 0xffffffffu;
      free(sum);
   }
   mf_bo_destroy(&g_dev, dst);
   return failures;
}

static int
coverage_test(uint32_t conn, int hardware)
{
   return coverage_grid(conn, hardware, 64, 64) || coverage_grid(conn, hardware, 448, 128);
}

/* SwiftUI interpolates its gradients in a perceptual colour space. The colour program of the ramp turns them into the
 * target's colours, without the alpha that the ramp is multiplied with. */
static int
gradient_program(uint32_t conn, int hardware)
{
   enum { n = 64, ramp = 256 };
   struct mf_bo *src = mf_bo_create(&g_dev, 4096, "gradient ramp"), *dst = mf_bo_create(&g_dev, n * n * 4, "gradient");
   if (!src || !dst) return 2;
   /* cubes, a matrix whose rows add up to 1, the sRGB curve; 7 float4 per step */
   static const float matrix[3][3] = { { 4.0f, -3.25f, 0.25f }, { -1.25f, 2.5f, -0.25f }, { 0.0f, -0.75f, 1.75f } };
   float params[MFWS_CPROG_OPS][7][4] = { { { 3, 3, 3 } } };
   for (int c = 0; c < 3; ++c) {
      for (int k = 0; k < 3; ++k) params[1][k][c] = matrix[c][k];
      const float curve[7] = { 1 / 2.4f, 1.13711902f, 0, 12.92f, 0.0031308f, -0.055f, 0 };
      for (int k = 0; k < 7; ++k) params[2][k][c] = curve[k];
   }
   const float from[4] = { 0.95f, 0.85f, 0.8f, 1.0f }, to[4] = { 0.5f, 0.45f, 0.4f, 0.25f };
   __fp16 *texel = src->map;
   uint32_t ref[n * n];
   for (int x = 0; x < ramp; ++x) {
      const float t = (x + 0.5f) / ramp, a = from[3] + (to[3] - from[3]) * t;
      for (int c = 0; c < 4; ++c) texel[4 * x + c] = (__fp16)((from[c] + (to[c] - from[c]) * t) * (c < 3 ? a : 1));
   }
   for (int x = 0; x < n; ++x) {
      const float t = (x + 0.5f) / n, a = from[3] + (to[3] - from[3]) * t;
      float linear[3], out[4] = { 0, 0, 0, a };
      for (int c = 0; c < 3; ++c) { const float v = from[c] + (to[c] - from[c]) * t; linear[c] = v * v * v; }
      for (int c = 0; c < 3; ++c) {
         const float v = matrix[c][0] * linear[0] + matrix[c][1] * linear[1] + matrix[c][2] * linear[2], m = fabsf(v);
         const float s = m < 0.0031308f ? 12.92f * m : 1.055f * powf(m, 1 / 2.4f) - 0.055f;
         out[c] = fminf(fmaxf(copysignf(s, v), 0), 1) * a;
      }
      uint32_t p = 0;
      for (int c = 0; c < 4; ++c) p |= (uint32_t)(out[c] * 255 + 0.5f) << (c < 3 ? 16 - 8 * c : 24);
      for (int y = 0; y < n; ++y) ref[y * n + x] = p;
   }
   if (hardware && !g_dev.ops->bo_sync(g_dev.backend, src)) return 2;
   struct mfws_surface t = surf(src, ramp, 1, ramp * 8, 8);
   t.fmt = MFWS_FMT_RGBA16F_RAW;
   t.normalized = t.linear = 1;
   t.cprog = 2 | 1 << 5 | 6 << 10;
   t.cparams = &params[0][0][0];
   t.cclamp = 1;
   const struct rtex image = { src->map, ramp, 1, ramp * 8, MFWS_FMT_RGBA16F_RAW, 1, 1 };
   const struct rdraw draw = { .x1 = n, .y1 = n, .uv = { { 0, 0, 1, 1 } }, .col = { 1, 1, 1, 1 }, .op = MFWS_OP_IMG,
      .in = { MFWS_IN_TEX }, .t = { &image } };
   if (!gpu_rdraw(conn, surf(dst, n, n, n * 4, 4), &draw, &t)) return 2;
   mfws_flush();
   const int bad = hardware && compare_region("gradient with a colour program", dst->map, ref, n, 0, 0, n, n, 2) > 0;
   mf_bo_destroy(&g_dev, src);
   mf_bo_destroy(&g_dev, dst);
   if (!bad) puts("PASS gradient with a colour program");
   return bad;
}

/* Jobs with a large CPU texture take turns with a few upload buffers, each with the bytes of its draw. */
/* the bytes that the last job names for one of its buffers */
static uint32_t
last_upload(const struct mf_offline *gpu, const char *name)
{
   const struct mf_submit_cl *last = &gpu->cl[gpu->cl_count - 1];
   for (unsigned b = 0; b < last->bo_handle_count; ++b)
      for (unsigned i = 0; i < gpu->bo_count; ++i)
         if (gpu->bos[i] && gpu->bos[i]->handle == last->bo_handles[b] && !strcmp(gpu->bos[i]->name, name))
            return last->bo_upload_bytes[b];
   return 0;
}

static int
large_uploads(uint32_t conn, const struct mf_offline *gpu)
{
   enum { width = 1024, height = 512, buffers = 8, draws = 3 * buffers };
   struct mf_bo *dst[2] = { mf_bo_create(&g_dev, 64 * 64 * 4, "large upload destination"),
                            mf_bo_create(&g_dev, 64 * 64 * 4, "large upload destination") };
   uint32_t *pixels = calloc(width * height, 4);
   if (!dst[0] || !dst[1] || !pixels) return 2;
   const struct rtex src = { (const uint8_t *)pixels, width, height, width * 4, MFWS_FMT_BGRA8, 1, 0 };
   const struct mfws_surface cpu = { .width = width, .height = height, .pitch = width * 4, .len = width * height * 4,
      .bpp = 4, .fmt = MFWS_FMT_BGRA8, .cpu = pixels, .normalized = 1 };
   const struct rdraw draw = { .x1 = 64, .y1 = 64, .col = {1,1,1,1},
      .uv = {{0,0,1,1}}, .op = MFWS_OP_IMG, .in = {MFWS_IN_TEX}, .t = {&src} };
   for (unsigned i = 0; i < draws; ++i) {
      pixels[0] = i + 1;
      if (!gpu_rdraw(conn, surf(dst[i % 2], 64, 64, 64 * 4, 4), &draw, &cpu)) return 2;
   }
   mfws_flush();
   /* the job names the bytes the CPU wrote in each upload buffer, and nothing for the target */
   const struct mf_submit_cl *last = &gpu->cl[gpu->cl_count - 1];
   unsigned uploads = 0;
   for (unsigned b = 0; b < last->bo_handle_count; ++b)
      for (unsigned i = 0; i < gpu->bo_count; ++i) {
         const struct mf_bo *bo = gpu->bos[i];
         if (!bo || bo->handle != last->bo_handles[b]) continue;
         const uint32_t bytes = last->bo_upload_bytes[b];
         if (!strcmp(bo->name, "mfws_upload_lg")) {
            if (bytes < width * height * 4 || bytes >= width * height * 4 + 65536) return 1;
            ++uploads;
         } else if (!strcmp(bo->name, "BCL") || !strcmp(bo->name, "RCL") || !strcmp(bo->name, "indirect")) {
            if (!bytes || bytes >= bo->size / 2) return 1;
            ++uploads;
         } else if (!strcmp(bo->name, "large upload destination") && bytes) return 1;
      }
   if (uploads != 4) return 1;
   unsigned found = 0, seen = 0;
   for (unsigned i = 0; i < gpu->bo_count; ++i) {
      const struct mf_bo *bo = gpu->bos[i];
      if (!bo || strcmp(bo->name, "mfws_upload_lg")) continue;
      const uint32_t first = *(const uint32_t *)bo->map;
      if (first <= draws - buffers || first > draws) return 1;
      ++found;
      seen |= 1u << (draws - first);
   }
   if (found != buffers || seen != (1u << buffers) - 1) return 1;
   /* the page that small streams share: vertices, parameters from 2 KiB on, small uploads from 6 KiB on */
   enum { COMPACT_PARAMS = 2048, COMPACT_UPLOAD = 6144, COMPACT_BYTES = 16384 };
   const uint32_t streams = last_upload(gpu, "draw_streams");
   if (streams <= COMPACT_PARAMS || streams > COMPACT_UPLOAD) return 1;
   struct mfws_surface small = cpu;
   small.width = small.height = 16;
   small.len = small.pitch * 16;
   const struct rtex part = { (const uint8_t *)pixels, 16, 16, width * 4, MFWS_FMT_BGRA8, 1, 0 };
   struct rdraw one = draw;
   one.t[0] = &part;
   if (!gpu_rdraw(conn, surf(dst[0], 64, 64, 64 * 4, 4), &one, &small)) return 2;
   mfws_flush();
   const uint32_t packed = last_upload(gpu, "draw_streams");
   if (packed < COMPACT_UPLOAD + 16 * 16 * 4 || packed > COMPACT_BYTES) return 1;
   for (unsigned i = 0; i < 2; ++i) mf_bo_destroy(&g_dev, dst[i]);
   free(pixels);
   puts("PASS large uploads take turns with their buffers");
   return 0;
}

// A stream of small independent redraws, followed by a single larger pass.
// Change the CPU source in place so every draw must retain its own bytes.
static int
short_draws(uint32_t conn, int hardware)
{
   enum { width = 64, height = 16, columns = 16, slots = 8, draws = 64 };
   struct mf_bo *dst[slots];
   for (unsigned i = 0; i < slots; ++i) {
      dst[i] = mf_bo_create(&g_dev, width * height * 4, "short draw destination");
      if (!dst[i]) return 2;
   }
   uint32_t pixels[32 * height];
   const struct rtex src = { (const uint8_t *)pixels, 32, height, 128, MFWS_FMT_BGRA8, 1, 0 };
   const struct mfws_surface cpu = { .width = 32, .height = height, .pitch = 128, .len = sizeof pixels,
      .bpp = 4, .fmt = MFWS_FMT_BGRA8, .cpu = pixels, .normalized = 1 };
   struct rdraw draw = { .x1 = width, .y1 = height, .col = {1,1,1,1},
      .uv = {{0,0,1,1}}, .op = MFWS_OP_IMG, .in = {MFWS_IN_TEX}, .t = {&src} };
   for (int pass = -1; pass < (hardware ? 9 : 1); ++pass) {
      mf_perf_take_reset(NULL);
      uint64_t start = mf_perf_now_ns();
      for (unsigned i = 0; i < draws; ++i) {
         struct mfws_surface target = surf(dst[i % slots], width, height, width * 4, 4);
         for (unsigned j = 0; j < 32 * height; ++j) pixels[j] = 0xff230000 | (i + 1);
         if (!gpu_rdraw(conn, target, &draw, &cpu)) return 2;
      }
      mfws_flush();
      const uint64_t elapsed = mf_perf_now_ns() - start;
      struct mf_perf_counters metrics;
      mf_perf_take_reset(&metrics);
      if (pass >= 0)
         printf("short draws %u sync_KiB %llu elapsed_us %llu\n", metrics.jobs,
                (unsigned long long)(metrics.sync_bytes / 1024), (unsigned long long)(elapsed / 1000));
      if (metrics.jobs != draws) return 1;
      if (hardware)
         for (unsigned i = 0; i < slots; ++i)
            for (unsigned j = 0; j < width * height; ++j)
               if (((uint32_t *)dst[i]->map)[j] != (0xff230000 | (draws - slots + i + 1))) return 1;
   }

   const struct mfws_surface target = surf(dst[0], width, height, width * 4, 4);
   for (unsigned col = 0; col < columns; ++col) {
      draw.x0 = col * (width / columns);
      draw.x1 = draw.x0 + width / columns;
      for (unsigned j = 0; j < 32 * height; ++j) pixels[j] = 0xff780000 | (col + 1);
      if (!gpu_rdraw(conn, target, &draw, &cpu)) return 2;
   }
   mfws_flush();
   if (hardware)
      for (unsigned i = 0; i < width * height; ++i)
         if (((uint32_t *)dst[0]->map)[i] != (0xff780000 | (i % width / (width / columns) + 1))) return 1;
   for (unsigned i = 0; i < slots; ++i) mf_bo_destroy(&g_dev, dst[i]);
   puts("PASS short draws and mixed stream boundaries");
   return 0;
}

static bool
check_draw_dependencies(void)
{
   struct mf_bo produced = { .handle = 37 };
   struct mf_submit_cl next = { .bo_handles = { 12, 37 }, .bo_handle_count = 2,
                                .prefer_userspace_sync = true, .bo_nosync_mask = 2 };
   if (!mf_render_needs_wait(&next, &produced, true)) return false;
   if (mf_render_needs_wait(&next, &produced, false)) return false;
   produced.no_post_sync = true;
   if (mf_render_needs_wait(&next, &produced, true)) return false;
   /* Any CPU-visible alias wins, even after an exempt entry. */
   next.bo_handles[next.bo_handle_count++] = 37;
   if (!mf_render_needs_wait(&next, &produced, true)) return false;
   next.prefer_userspace_sync = false;
   if (mf_render_needs_wait(&next, &produced, true)) return false;
   return mf_skip_pre_sync(1ull << 63, 63) && !mf_skip_pre_sync(~0ull, 64);
}

int
main(int argc, char **argv)
{
   if (!check_draw_dependencies()) {
      fprintf(stderr, "FAIL desktop draw dependencies\n");
      return 1;
   }
   const int hw = argc > 1 && !strcmp(argv[1], "--hw");
   if (!hw && argc != 1 && !(argc == 3 && (!strcmp(argv[1], "--cold") || !strcmp(argv[1], "--warm"))))
      return 2;
   struct mf_offline off;
   struct mf_iokit kio;
   uint32_t conn = 0;
   if (hw) {
      if (!mf_iokit_open(&kio, stdout) || !mf_device_init(&g_dev, &mf_iokit_ops, &kio)) {
         printf("FAIL setup\n");
         return 2;
      }
      conn = kio.conn;
      if (argc > 2 && !strcmp(argv[2], "--blur"))
         return blur_bench(conn);
   } else {
      mf_offline_init(&off);
      if (!mf_device_init(&g_dev, &mf_offline_ops, &off) ||
          !mfws_init_backend(&mf_offline_ops, &off, "out/test/mfws.log", argc == 3 ? argv[2] : NULL)) {
         printf("FAIL setup\n");
         return 2;
      }
   }
   if (hw && argc > 2 && !strcmp(argv[2], "--coverage")) return coverage_test(conn, 1);
   if (hw && argc > 2 && !strcmp(argv[2], "--short")) return short_draws(conn, 1);
   if (hw && argc > 2 && !strcmp(argv[2], "--gradient")) return gradient_program(conn, 1);
   if (!hw && (coverage_test(conn, 0) || gradient_program(conn, 0))) return 1;
   struct mf_bo *target = mf_bo_create(&g_dev, W * 4 * H, "target");
   struct mf_bo *tex = mf_bo_create(&g_dev, TW * 4 * TH, "tex");
   struct mf_bo *mask = mf_bo_create(&g_dev, TW * TH, "mask");
   if (!target || !tex || !mask) {
      printf("FAIL BO allocation\n");
      return 2;
   }
   uint32_t *tp = tex->map;
   uint8_t *mp = mask->map;
   for (int y = 0; y < TH; y++)
      for (int x = 0; x < TW; x++) {
         tp[y * TW + x] = tex_texel(x, y);
         mp[y * TW + x] = mask_texel(x, y);
      }
   const uint32_t bg = 0xff203040u;
   uint32_t *fb = target->map;
   for (int i = 0; i < W * H; i++)
      fb[i] = bg;
   /* CPU reference */
   uint32_t *ref = malloc(W * H * 4);
   for (int i = 0; i < W * H; i++)
      ref[i] = bg;

   struct mfws_surface dst = surf(target, W, H, W * 4, 4);
   if (getenv("MFWS_PROBE")) {
      /* COLOR draws at several places, optionally one job each */
      const int ox[4] = { 0, 200, 400, 500 }, oy[4] = { 0, 200, 300, 40 };
      for (int k = 0; k < 4; k++) {
         struct mfws_vertex pv[4];
         const float xs[4] = { 0, 64, 0, 64 }, ys[4] = { 0, 0, 64, 64 };
         for (int i = 0; i < 4; i++)
            pv[i] = (struct mfws_vertex){ xs[i] + ox[k], ys[i] + oy[k], 0.125f, 0.25f, 0.375f, 0.5f,
                                          0.625f, 0.75f, 0.875f, 1.0f };
         struct mfws_draw pd;
         memset(&pd, 0, sizeof(pd));
         pd.dst = dst; pd.fs = MFWS_FS_COLOR; pd.blend = k == 3;
         pd.clip_x1 = W; pd.clip_y1 = H;
         pd.verts = pv; pd.count = 4; pd.strip = 1;
         mfws_draw(conn, &pd);
         if (getenv("FLUSH_EACH"))
            mfws_flush();
      }
      mfws_flush();
      for (int k = 0; k < 4; k++) {
         int n = 0;
         for (int y = oy[k]; y < oy[k] + 64; y++)
            for (int x = ox[k]; x < ox[k] + 64; x++)
               n += close_px(fb[y * W + x], 0xffa0bfdfu, 2);
         printf("probe %d at (%d,%d): %d of 4096 drawn, centre 0x%08x\n", k, ox[k], oy[k], n,
                fb[(oy[k] + 32) * W + ox[k] + 32]);
      }
      printf("%s\n", mfws_stats());
      return 0;
   }
   struct mfws_vertex v[4];
   struct mfws_draw d;
   int queued = 0;

   /* 1 COLOR, opaque, replace: red at (16,16)-(116,66) */
   {
      const float c[4] = { 1, 0, 0, 1 };
      rect(v, 16, 16, 116, 66, 0, 0, 0, 0, c);
      memset(&d, 0, sizeof(d));
      d.dst = dst; d.fs = MFWS_FS_COLOR; d.blend = 0;
      d.clip_x0 = 0; d.clip_y0 = 0; d.clip_x1 = W; d.clip_y1 = H;
      d.verts = v; d.count = 4; d.strip = 1;
      queued += mfws_draw(conn, &d); if (getenv("FLUSH_EACH")) mfws_flush();
      for (int y = 16; y < 66; y++) for (int x = 16; x < 116; x++) ref[y * W + x] = pack(1, 0, 0, 1);
   }
   /* 2 COLOR, premultiplied 50% white, src-over, clipped to x < 180 */
   {
      const float c[4] = { 0.5f, 0.5f, 0.5f, 0.5f };
      rect(v, 100, 40, 220, 100, 0, 0, 0, 0, c);
      memset(&d, 0, sizeof(d));
      d.dst = dst; d.fs = MFWS_FS_COLOR; d.blend = 1;
      d.clip_x0 = 0; d.clip_y0 = 0; d.clip_x1 = 180; d.clip_y1 = H;
      d.verts = v; d.count = 4; d.strip = 1;
      queued += mfws_draw(conn, &d); if (getenv("FLUSH_EACH")) mfws_flush();
      for (int y = 40; y < 100; y++)
         for (int x = 100; x < 180; x++) {
            float r, g, b, a;
            unpack(ref[y * W + x], &r, &g, &b, &a);
            ref[y * W + x] = pack(0.5f + r * 0.5f, 0.5f + g * 0.5f, 0.5f + b * 0.5f, 0.5f + a * 0.5f);
         }
   }
   /* 3 TEX, nearest, texel coordinates, 1:1 at (300,20) */
   {
      const float c[4] = { 1, 1, 1, 1 };
      rect(v, 300, 20, 300 + TW, 20 + TH, 0, 0, TW, TH, c);
      memset(&d, 0, sizeof(d));
      d.dst = dst; d.fs = MFWS_FS_TEX; d.blend = 1;
      d.tex[0] = surf(tex, TW, TH, TW * 4, 4); d.tex[0].normalized = 0; d.tex[0].linear = 0;
      d.clip_x0 = 0; d.clip_y0 = 0; d.clip_x1 = W; d.clip_y1 = H;
      d.verts = v; d.count = 4; d.strip = 1;
      queued += mfws_draw(conn, &d); if (getenv("FLUSH_EACH")) mfws_flush();
      for (int y = 0; y < TH; y++) for (int x = 0; x < TW; x++) ref[(20 + y) * W + 300 + x] = tex_texel(x, y);
   }
   /* 4 TEX, normalized coordinates, linear, 1:1 texel-centred (exact) at (400,20), tinted 50% */
   {
      const float c[4] = { 0.5f, 0.5f, 0.5f, 0.5f };
      rect(v, 400, 20, 400 + TW, 20 + TH, 0, 0, 1, 1, c);
      memset(&d, 0, sizeof(d));
      d.dst = dst; d.fs = MFWS_FS_TEX; d.blend = 0;
      d.tex[0] = surf(tex, TW, TH, TW * 4, 4); d.tex[0].normalized = 1; d.tex[0].linear = 1;
      d.clip_x0 = 0; d.clip_y0 = 0; d.clip_x1 = W; d.clip_y1 = H;
      d.verts = v; d.count = 4; d.strip = 1;
      queued += mfws_draw(conn, &d); if (getenv("FLUSH_EACH")) mfws_flush();
      for (int y = 0; y < TH; y++)
         for (int x = 0; x < TW; x++) {
            float r, g, b, a;
            unpack(tex_texel(x, y), &r, &g, &b, &a);
            ref[(20 + y) * W + 400 + x] = pack(r * 0.5f, g * 0.5f, b * 0.5f, a * 0.5f);
         }
   }
   /* 5 TEX_ALPHA with an A8 texture (glyph style), colour = premultiplied green, src-over, triangle list */
   {
      const float c[4] = { 0, 1, 0, 1 };
      struct mfws_vertex q[6];
      rect(v, 20, 200, 20 + TW, 200 + TH, 0, 0, TW, TH, c);
      q[0] = v[0]; q[1] = v[1]; q[2] = v[2]; q[3] = v[2]; q[4] = v[1]; q[5] = v[3];
      memset(&d, 0, sizeof(d));
      d.dst = dst; d.fs = MFWS_FS_TEX_ALPHA; d.blend = 1;
      d.tex[0] = surf(mask, TW, TH, TW, 1); d.tex[0].normalized = 0; d.tex[0].linear = 0;
      d.clip_x0 = 0; d.clip_y0 = 0; d.clip_x1 = W; d.clip_y1 = H;
      d.verts = q; d.count = 6; d.strip = 0;
      queued += mfws_draw(conn, &d); if (getenv("FLUSH_EACH")) mfws_flush();
      for (int y = 0; y < TH; y++)
         for (int x = 0; x < TW; x++) {
            float m = mask_texel(x, y) / 255.0f, r, g, b, a;
            unpack(ref[(200 + y) * W + 20 + x], &r, &g, &b, &a);
            ref[(200 + y) * W + 20 + x] = pack(r * (1 - m), m + g * (1 - m), b * (1 - m), m + a * (1 - m));
         }
   }
   /* 6 TEX_MASK: image * mask.a, src-over */
   {
      const float c[4] = { 1, 1, 1, 1 };
      rect(v, 120, 200, 120 + TW, 200 + TH, 0, 0, 1, 1, c);
      memset(&d, 0, sizeof(d));
      d.dst = dst; d.fs = MFWS_FS_TEX_MASK; d.blend = 1;
      d.tex[0] = surf(tex, TW, TH, TW * 4, 4); d.tex[0].normalized = 1; d.tex[0].linear = 0;
      d.tex[1] = surf(mask, TW, TH, TW, 1); d.tex[1].normalized = 1; d.tex[1].linear = 0;
      d.clip_x0 = 0; d.clip_y0 = 0; d.clip_x1 = W; d.clip_y1 = H;
      d.verts = v; d.count = 4; d.strip = 1;
      queued += mfws_draw(conn, &d); if (getenv("FLUSH_EACH")) mfws_flush();
      for (int y = 0; y < TH; y++)
         for (int x = 0; x < TW; x++) {
            float m = mask_texel(x, y) / 255.0f, r, g, b, a, tr, tg, tb, ta;
            unpack(tex_texel(x, y), &tr, &tg, &tb, &ta);
            unpack(ref[(200 + y) * W + 120 + x], &r, &g, &b, &a);
            ref[(200 + y) * W + 120 + x] =
               pack(tr * m + r * (1 - m), tg * m + g * (1 - m), tb * m + b * (1 - m), ta * m + a * (1 - m));
         }
   }
   /* 7 SHADOW_ALPHA */
   {
      const float c[4] = { 1, 1, 1, 1 };
      rect(v, 220, 200, 220 + TW, 200 + TH, 0, 0, TW, TH, c);
      memset(&d, 0, sizeof(d));
      d.dst = dst; d.fs = MFWS_FS_SHADOW_ALPHA; d.blend = 1;
      d.tex[0] = surf(mask, TW, TH, TW, 1); d.tex[0].normalized = 0; d.tex[0].linear = 0;
      d.clip_x0 = 0; d.clip_y0 = 0; d.clip_x1 = W; d.clip_y1 = H;
      d.verts = v; d.count = 4; d.strip = 1;
      queued += mfws_draw(conn, &d); if (getenv("FLUSH_EACH")) mfws_flush();
      for (int y = 0; y < TH; y++)
         for (int x = 0; x < TW; x++) {
            float m = mask_texel(x, y) / 255.0f, r, g, b, a;
            unpack(ref[(200 + y) * W + 220 + x], &r, &g, &b, &a);
            ref[(200 + y) * W + 220 + x] = pack(r * (1 - m), g * (1 - m), b * (1 - m), m + a * (1 - m));
         }
   }
   /* ---- stage model (QuartzCore stages, formats, blend state, write mask) ---- */
   struct mf_bo *rgba = mf_bo_create(&g_dev, TW * 4 * TH, "rgba");
   struct mf_bo *rg = mf_bo_create(&g_dev, TW * 2 * TH, "rg");
   struct mf_bo *t2 = mf_bo_create(&g_dev, 64 * 4 * 64, "rgba_target");
   if (!rgba || !rg || !t2) {
      printf("FAIL BO allocation\n");
      return 2;
   }
   for (int y = 0; y < TH; y++)
      for (int x = 0; x < TW; x++) {
         uint8_t *p = (uint8_t *)rgba->map + (y * TW + x) * 4;
         p[0] = (uint8_t)(x * 4); p[1] = (uint8_t)(y * 4); p[2] = 128; p[3] = (uint8_t)(255 - x * 2);
         uint8_t *q = (uint8_t *)rg->map + (y * TW + x) * 2;
         q[0] = (uint8_t)(x * 4); q[1] = (uint8_t)(255 - y * 3);
      }
   const struct rtex rt_bgra = { tex->map, TW, TH, TW * 4, MFWS_FMT_BGRA8, 0, 0 };
   const struct rtex rt_rgba = { rgba->map, TW, TH, TW * 4, MFWS_FMT_RGBA8, 0, 0 };
   const struct rtex rt_rg = { rg->map, TW, TH, TW * 2, MFWS_FMT_RG8, 1, 1 };
   const struct rtex rt_r8 = { mask->map, TW, TH, TW, MFWS_FMT_R8, 0, 0 };
   struct mfws_surface s_bgra = surf(tex, TW, TH, TW * 4, 4), s_bgra_n = s_bgra;
   s_bgra_n.normalized = 1;
   struct mfws_surface s_rgba = surf(rgba, TW, TH, TW * 4, 4);
   s_rgba.fmt = MFWS_FMT_RGBA8;
   struct mfws_surface s_rg = surf(rg, TW, TH, TW * 2, 2);
   s_rg.fmt = MFWS_FMT_RG8; s_rg.normalized = 1; s_rg.linear = 1;
   struct mfws_surface s_r8 = surf(mask, TW, TH, TW, 1);
   s_r8.fmt = MFWS_FMT_R8;
   struct stage_case {
      const char *name;
      struct rdraw r;
      struct mfws_surface ts[2];
   } cases[] = {
      { "XRG rgba8", { 20, 300, 84, 364, { { 0, 0, TW, TH }, { 0 } }, { .8f, .8f, .8f, .8f }, MFWS_OP_IMG,
                       { MFWS_IN_XRG, 0 }, { &rt_rgba, NULL }, 1 }, { s_rgba } },
      { "SXR rgba8", { 340, 390, 404, 454, { { 0, 0, TW, TH }, { 0 } }, { 1, 1, 1, 1 }, MFWS_OP_IMG,
                       { MFWS_IN_SXR, 0 }, { &rt_rgba, NULL }, 0 }, { s_rgba } },
      { "SAR bgra8", { 420, 390, 484, 454, { { 0, 0, TW, TH }, { 0 } }, { 1, 1, 1, 1 }, MFWS_OP_IMG,
                       { MFWS_IN_SAR, 0 }, { &rt_bgra, NULL }, 0 }, { s_bgra } },
      { "ARA rgba8", { 420, 200, 484, 264, { { 0, 0, TW, TH }, { 0 } }, { 1, 1, 1, 1 }, MFWS_OP_IMG,
                       { MFWS_IN_ARA, 0 }, { &rt_rgba, NULL }, 0 }, { s_rgba } },
      { "ARX rgba8", { 340, 200, 404, 264, { { 0, 0, TW, TH }, { 0 } }, { 1, 1, 1, 1 }, MFWS_OP_IMG,
                       { MFWS_IN_ARX, 0 }, { &rt_rgba, NULL }, 0 }, { s_rgba } },
      { "RRRG rg8 linear", { 100, 300, 164, 364, { { 0, 0, 1, 1 }, { 0 } }, { 1, 1, 1, 1 }, MFWS_OP_IMG,
                             { MFWS_IN_RRRG, 0 }, { &rt_rg, NULL }, 1 }, { s_rg } },
      { "GGGG rg8 linear", { 420, 300, 484, 364, { { 0, 0, 1, 1 }, { 0 } }, { 1, .5f, .25f, 1 }, MFWS_OP_IMG,
                             { MFWS_IN_GGGG, 0 }, { &rt_rg, NULL }, 1 }, { s_rg } },
      { "RRRR r8 replace", { 180, 300, 244, 364, { { 0, 0, TW, TH }, { 0 } }, { 1, .5f, .25f, 1 }, MFWS_OP_IMG,
                             { MFWS_IN_RRRR, 0 }, { &rt_r8, NULL }, 0 }, { s_r8 } },
      { "CIR", { 260, 300, 324, 364, { { -1, -1, 1, 1 }, { 0 } }, { 0, 0, 1, 1 }, MFWS_OP_IMG,
                 { MFWS_IN_CIR, 0 }, { NULL, NULL }, 1 }, { { 0 } } },
      { "SQR", { 340, 300, 404, 364, { { -1.2f, -1.2f, 1.2f, 1.2f }, { 0 } }, { 1, 1, 1, 1 }, MFWS_OP_IMG,
                 { MFWS_IN_SQR, 0 }, { NULL, NULL }, 1 }, { { 0 } } },
      { "blend dst*src.a", { 20, 390, 84, 454, { { 0 } }, { 0, 0, 0, .5f }, MFWS_OP_COLOR, { 0 }, { NULL },
                             2, { 0, 4, 0, 0, 4, 0 } }, { { 0 } } },
      { "write mask R|A", { 100, 390, 164, 454, { { 0 } }, { .2f, .9f, .4f, 1 }, MFWS_OP_COLOR, { 0 }, { NULL },
                            0, { 0 }, 8 | 1 }, { { 0 } } },
      { "MUA alp/SQR", { 180, 390, 244, 454, { { 0, 0, TW, TH }, { -1.1f, -1.1f, 1.1f, 1.1f } }, { 0, 1, 0, 1 },
                         MFWS_OP_MUA, { MFWS_IN_AAAA, MFWS_IN_SQR }, { &rt_r8, NULL }, 1 }, { s_r8 } },
      { "SHADOW bgra", { 260, 390, 324, 454, { { 0, 0, TW, TH }, { 0 } }, { 1, 1, 1, 1 }, MFWS_OP_SHADOW,
                         { MFWS_IN_TEX, 0 }, { &rt_bgra, NULL }, 1 }, { s_bgra } },
   };
   const int ncases = (int)(sizeof(cases) / sizeof(cases[0]));
   int squeued = 0;
   for (int i = 0; i < ncases; i++) {
      squeued += gpu_rdraw(conn, dst, &cases[i].r, cases[i].ts);
      if (getenv("FLUSH_EACH"))
         mfws_flush();
      ref_draw(ref, W, 0, &cases[i].r);
   }
   /* RGBA8 target */
   uint32_t *t2p = t2->map;
   uint32_t ref2[64 * 64];
   for (int i = 0; i < 64 * 64; i++)
      t2p[i] = ref2[i] = 0xff402010u; /* R 0x10 G 0x20 B 0x40 in RGBA byte order */
   struct mfws_surface dst2 = surf(t2, 64, 64, 256, 4);
   dst2.fmt = MFWS_FMT_RGBA8;
   const struct rdraw r2a = { 0, 0, 32, 64, { { 0 } }, { 1, 0, 0, 1 }, MFWS_OP_COLOR, { 0 }, { NULL }, 0 };
   const struct rdraw r2b = { 32, 0, 64, 64, { { 0, 0, 32, 64 }, { 0 } }, { 1, 1, 1, 1 }, MFWS_OP_IMG,
                              { MFWS_IN_TEX, 0 }, { &rt_bgra, NULL }, 1 };
   const struct mfws_surface ts2[2] = { s_bgra };
   squeued += gpu_rdraw(conn, dst2, &r2a, ts2);
   squeued += gpu_rdraw(conn, dst2, &r2b, ts2);
   ref_draw(ref2, 64, 1, &r2a);
   ref_draw(ref2, 64, 1, &r2b);

   /* ---- framebuffer fetch, shader blends, texture functions, new inputs and formats ---- */
   struct mf_bo *xrt = mf_bo_create(&g_dev, TW * 4 * TH, "xr10_tex");
   struct mf_bo *f16 = mf_bo_create(&g_dev, TW * 8 * TH, "fp16_tex");
   struct mf_bo *xrd = mf_bo_create(&g_dev, 64 * 4 * 64, "xr10_target");
   struct mf_bo *pbo = mf_bo_create(&g_dev, 4096 + TW * 4 * TH, "parent_buf");
   if (!xrt || !f16 || !xrd || !pbo) {
      printf("FAIL BO allocation\n");
      return 2;
   }
   const uint32_t cpu_pitch = TW * 4 + 32;
   uint8_t *cpu_tex = malloc((size_t)cpu_pitch * TH);
   if (!cpu_tex) {
      printf("FAIL cpu_tex allocation\n");
      return 2;
   }
   for (int y = 0; y < TH; y++) {
      uint32_t *cp = (uint32_t *)(cpu_tex + (size_t)y * cpu_pitch);
      uint32_t *pp = (uint32_t *)((uint8_t *)pbo->map + 4096 + (size_t)y * TW * 4);
      for (int x = 0; x < TW; x++) {
         cp[x] = 0xff000000u | (uint32_t)(((x * 3 + y) & 0xff)) << 16 | (uint32_t)((x * 4) & 0xff) << 8 |
                 (uint32_t)((255 - y * 4) & 0xff);
         pp[x] = tex_texel(TW - 1 - x, y);
      }
   }
   for (int y = 0; y < TH; y++)
      for (int x = 0; x < TW; x++) {
         ((uint32_t *)xrt->map)[y * TW + x] = (uint32_t)(384 + (x * 13) % 520) << 20 |
                                              (uint32_t)(384 + (y * 11) % 520) << 10 | (uint32_t)(300 + (x * y) % 700);
         __fp16 *h = (__fp16 *)((uint8_t *)f16->map + (y * TW + x) * 8);
         h[0] = (__fp16)(x / 40.0f); h[1] = (__fp16)(y / 64.0f); h[2] = (__fp16)(-0.1f + (x + y) / 128.0f);
         h[3] = (__fp16)((x + y) / 126.0f);
      }
   const struct rtex rt_rgba_n = { rgba->map, TW, TH, TW * 4, MFWS_FMT_RGBA8, 1, 0 };
   const struct rtex rt_xr = { xrt->map, TW, TH, TW * 4, MFWS_FMT_XR10, 0, 0 };
   const struct rtex rt_f16 = { f16->map, TW, TH, TW * 8, MFWS_FMT_RGBA16F, 0, 0 };
   const struct rtex rt_cpu = { cpu_tex, TW, TH, (int)cpu_pitch, MFWS_FMT_BGRA8, 1, 1 };
   const struct rtex rt_pbo = { (const uint8_t *)pbo->map + 4096, TW, TH, TW * 4, MFWS_FMT_BGRA8, 0, 0 };
   struct mfws_surface s_rgba_n = s_rgba;
   s_rgba_n.normalized = 1;
   struct mfws_surface s_xr = surf(xrt, TW, TH, TW * 4, 4);
   s_xr.fmt = MFWS_FMT_XR10;
   struct mfws_surface s_f16 = surf(f16, TW, TH, TW * 8, 8);
   s_f16.fmt = MFWS_FMT_RGBA16F;
   struct mfws_surface s_cpu;
   memset(&s_cpu, 0, sizeof(s_cpu));
   s_cpu.width = TW; s_cpu.height = TH; s_cpu.pitch = cpu_pitch; s_cpu.len = cpu_pitch * TH;
   s_cpu.bpp = 4; s_cpu.fmt = MFWS_FMT_BGRA8; s_cpu.normalized = 1; s_cpu.linear = 1; s_cpu.cpu = cpu_tex;
   struct mfws_surface s_pbo = surf(pbo, TW, TH, TW * 4, 4);
   s_pbo.bo_offset = 4096; s_pbo.len = 4096 + TW * 4 * TH;
#define RECT(X, Y, WW, HH) .x0 = (X), .y0 = (Y), .x1 = (X) + (WW), .y1 = (Y) + (HH)
#define VCMM { .8f, .1f, .1f, 0, .1f, .8f, .1f, 0, .1f, .1f, .8f, 0, 0, 0, 0, 1, .05f, .05f, .05f, 0 }
   struct stage_case xc[] = {
      { "bg (rgba replace)", { RECT(300, 110, 320, 128), .uv = { { 0, 0, 1, 1 } }, .col = { 1, 1, 1, 1 },
                               .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_rgba_n } }, { s_rgba_n } },
      { "PNC sqr/cir", { RECT(300, 110, 64, 64), .uv = { { -1.2f, -1.2f, 1.2f, 1.2f }, { -1, -1, 1, 1 } },
                         .col = { .2f, .1f, 0, .6f }, .op = MFWS_OP_PNC, .in = { MFWS_IN_SQR, MFWS_IN_CIR }, .blend = 1 } },
      { "BDS cir/tex", { RECT(380, 110, 64, 64), .uv = { { -1, -1, 1, 1 }, { 0, 0, TW, TH } }, .col = { 1, 1, 1, 1 },
                         .op = MFWS_OP_BDS, .in = { MFWS_IN_CIR, MFWS_IN_TEX }, .t = { NULL, &rt_bgra }, .blend = 1 },
        { { 0 }, s_bgra } },
      { "IMG dst*col", { RECT(460, 110, 64, 64), .col = { .5f, 1, .25f, .75f }, .op = MFWS_OP_IMG,
                         .in = { MFWS_IN_DST }, .blend = 1 } },
      { "VCM sqr", { RECT(540, 110, 64, 64), .uv = { { -1.2f, -1.2f, 1.2f, 1.2f } }, .col = { 1, 1, 1, .9f },
                     .op = MFWS_OP_VCM, .in = { MFWS_IN_SQR }, .blend = 1, .vcm_ok = 1, .vcm = VCMM } },
      { "BVC cir/tex", { RECT(300, 174, 64, 64), .uv = { { -1, -1, 1, 1 }, { 0, 0, TW, TH } }, .col = { 1, 1, 1, 1 },
                         .op = MFWS_OP_BVC, .in = { MFWS_IN_CIR, MFWS_IN_TEX }, .t = { NULL, &rt_bgra }, .blend = 1,
                         .vcm_ok = 1, .vcm = VCMM, .vcm_p = { .9f, 1 } },
        { { 0 }, s_bgra } },
      { "plus-darker", { RECT(380, 174, 64, 64), .uv = { { 0, 0, TW, TH } }, .col = { .8f, .8f, .8f, .8f },
                         .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_bgra }, .blend = MFWS_BLEND_PLUS_DARKER },
        { s_bgra } },
      { "Bvcm", { RECT(460, 174, 64, 64), .col = { .5f, .5f, .5f, .5f }, .op = MFWS_OP_COLOR,
                  .blend = MFWS_BLEND_VCM, .bvcm_ok = 1, .bvcm = VCMM, .bvcm_p = { .8f, 0 } } },
      { "blend max/min", { RECT(540, 174, 64, 64), .uv = { { 0, 0, TW, TH } }, .col = { 1, 1, 1, 1 },
                           .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_bgra }, .blend = 2,
                           .bs = { 1, 1, 4, 1, 1, 3 } },
        { s_bgra } },
      { "LUMC", { RECT(480, 20, 64, 64), .uv = { { 0, 0, TW, TH } }, .col = { 1, 1, 1, .7f }, .op = MFWS_OP_IMG,
                  .in = { MFWS_IN_TEX }, .t = { &rt_rgba }, .blend = 1, .texfn = MFWS_TF_LUMC,
                  .tf = { .5f, -.2f, .6f, .05f } },
        { s_rgba } },
      { "CM3", { RECT(560, 20, 64, 64), .uv = { { 0, 0, TW, TH } }, .col = { 1, 1, 1, .8f }, .op = MFWS_OP_IMG,
                 .in = { MFWS_IN_TEX }, .t = { &rt_bgra }, .blend = 1, .texfn = MFWS_TF_CM3,
                 .tf = { .5f, .2f, .1f, .2f, .6f, .1f, .1f, .1f, .7f, .05f, 0, .02f } },
        { s_bgra } },
      { "MIX tex/dst", { RECT(340, 390, 64, 64), .uv = { { 0, 0, TW, TH } }, .col = { 1, 1, 1, 1 },
                         .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX, MFWS_IN_DST }, .t = { &rt_bgra }, .blend = 1,
                         .texfn = MFWS_TF_MIX, .tf = { .25f, .5f, .75f, .5f } },
        { s_bgra } },
      { "SDRN", { RECT(420, 390, 64, 64), .uv = { { 0, 0, TW, TH } }, .col = { 1, 1, 1, 1 }, .op = MFWS_OP_IMG,
                  .in = { MFWS_IN_TEX }, .t = { &rt_rgba }, .blend = 1, .texfn = MFWS_TF_SDRN, .tf = { .6f, 1 } },
        { s_rgba } },
      { "GLASS", { RECT(500, 390, 64, 64), .uv = { { -40, -40, 40, 40 } }, .col = { 1, 1, 1, 1 },
                   .op = MFWS_OP_GLASS, .blend = 1, .glass = { 30, 25, 8 }, .glass_ok = 1 } },
      { "RRG", { RECT(570, 390, 64, 64), .uv = { { -1.5f, -1.5f, 1.5f, 1.5f } }, .col = { 0, 0, 0, .8f },
                 .op = MFWS_OP_IMG, .in = { MFWS_IN_RRG }, .blend = 1,
                 .st = { { .1f, -.2f, .3f, -.1f, .05f, 1.2f, .3f } } } },
      { "MUA wht/RSD", { RECT(300, 240, 64, 48), .uv = { { 0, 0, 1, 1 }, { -1.2f, -1.2f, 1.2f, 1.2f } },
                         .col = { 1, .5f, 0, 1 }, .op = MFWS_OP_MUA, .in = { MFWS_IN_WHT, MFWS_IN_RSD }, .blend = 1,
                         .st = { { 0 }, { .8f, .5f } } } },
      { "fp16 tex", { RECT(380, 240, 64, 48), .uv = { { 0, 0, TW, 48 } }, .col = { 1, 1, 1, 1 }, .op = MFWS_OP_IMG,
                      .in = { MFWS_IN_TEX }, .t = { &rt_f16 } },
        { s_f16 } },
      { "XR10 tex", { RECT(460, 240, 64, 48), .uv = { { 0, 0, TW, 48 } }, .col = { 1, 1, 1, 1 }, .op = MFWS_OP_IMG,
                      .in = { MFWS_IN_XRG }, .t = { &rt_xr } },
        { s_xr } },
      { "GAIN", { RECT(20, 120, 64, 64), .uv = { { 0, 0, TW, TH } }, .col = { 1, 1, 1, 1 }, .op = MFWS_OP_IMG,
                  .in = { MFWS_IN_TEX }, .t = { &rt_rgba }, .blend = 1, .texfn = MFWS_TF_GAIN, .tf = { 1.4f } },
        { s_rgba } },
      { "CMA", { RECT(100, 120, 64, 64), .col = { .8f, .4f, .2f, .5f }, .op = MFWS_OP_IMG,
                 .blend = 1, .texfn = MFWS_TF_CMA } },
      { "staged cpu tex", { RECT(180, 120, 64, 64), .uv = { { 0, 0, 1, 1 } }, .col = { 1, 1, 1, 1 }, .op = MFWS_OP_IMG,
                            .in = { MFWS_IN_TEX }, .t = { &rt_cpu }, .blend = 0 },
        { s_cpu } },
      { "bo_offset tex", { RECT(540, 240, 64, 48), .uv = { { 0, 0, TW, 48 } }, .col = { 1, 1, 1, 1 }, .op = MFWS_OP_IMG,
                           .in = { MFWS_IN_TEX }, .t = { &rt_pbo }, .blend = 0 },
        { s_pbo } },
   };
   const int nxc = (int)(sizeof(xc) / sizeof(xc[0]));
   for (int i = 0; i < nxc; i++) {
      squeued += gpu_rdraw(conn, dst, &xc[i].r, xc[i].ts);
      if (getenv("FLUSH_EACH"))
         mfws_flush();
      ref_draw(ref, W, 0, &xc[i].r);
   }
   /* BGR10_XR target (R32UI render target, everything blended in the shader) */
   uint32_t *xrp = xrd->map;
   uint32_t refx[64 * 64];
   for (int y = 0; y < 64; y++)
      for (int x = 0; x < 64; x++)
         xrp[y * 64 + x] = refx[y * 64 + x] = (uint32_t)(384 + (x * 16) % 511) << 20 | (uint32_t)(384 + y * 8) << 10 |
                                              (uint32_t)(200 + x * 10);
   struct mfws_surface dstx = surf(xrd, 64, 64, 256, 4);
   dstx.fmt = MFWS_FMT_XR10;
   struct stage_case xx[] = {
      { "xr10 colour sover", { RECT(0, 0, 32, 32), .col = { .2f, .4f, .6f, .5f }, .op = MFWS_OP_COLOR, .blend = 1 } },
      { "xr10 tex state", { RECT(32, 0, 32, 32), .uv = { { 0, 0, TW, TH } }, .col = { 1, 1, 1, 1 },
                            .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_rgba }, .blend = 2,
                            .bs = { 4, 5, 0, 1, 5, 0 } },
        { s_rgba } },
      { "xr10 wmask R|B", { RECT(0, 32, 32, 32), .col = { 1, 0, .5f, 1 }, .op = MFWS_OP_COLOR, .wm = 8 | 2 } },
      { "xr10 plus-darker", { RECT(32, 32, 32, 32), .uv = { { 0, 0, TW, TH } }, .col = { .9f, .9f, .9f, .9f },
                              .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_bgra },
                              .blend = MFWS_BLEND_PLUS_DARKER },
        { s_bgra } },
   };
   const int nxx = (int)(sizeof(xx) / sizeof(xx[0]));
   for (int i = 0; i < nxx; i++) {
      squeued += gpu_rdraw(conn, dstx, &xx[i].r, xx[i].ts);
      if (getenv("FLUSH_EACH"))
         mfws_flush();
      ref_draw(refx, 64, 2, &xx[i].r);
   }
   /* Wave-2 ops: LRP, ADD, SPL, S1A, CM3NB, Bcdg, GGGG/INV/AAA1, BLUR (BGRA8 + RGBA16F_RAW) */
   enum { wave_height = 96 + 64 }; // matrix+bias covers y in [96,160)
   struct mf_bo *t3 = mf_bo_create(&g_dev, 256 * 4 * wave_height, "wave2_target");
   if (!t3) {
      printf("FAIL BO allocation\n");
      return 2;
   }
   uint32_t *t3p = t3->map;
   uint32_t ref3[256 * wave_height];
   for (int i = 0; i < 256 * wave_height; i++)
      t3p[i] = ref3[i] = 0xff304860u;
   struct mfws_surface dst3 = surf(t3, 256, wave_height, 256 * 4, 4);
   const struct rtex rt_f16_raw = { f16->map, TW, TH, TW * 8, MFWS_FMT_RGBA16F_RAW, 1, 1 };
   struct mfws_surface s_f16_raw = s_f16;
   s_f16_raw.fmt = MFWS_FMT_RGBA16F_RAW; s_f16_raw.normalized = 1; s_f16_raw.linear = 1;
   const struct rtex rt_bgra_lin = { tex->map, TW, TH, TW * 4, MFWS_FMT_BGRA8, 1, 1 };
   struct mfws_surface s_bgra_lin = s_bgra_n; s_bgra_lin.linear = 1;
   struct stage_case w2[] = {
      { "LRP rgba/bgra", { RECT(0, 0, 64, 64), .uv = { { 0, 0, TW, TH }, { 0, 0, TW, TH } },
                           .col = { 1, 1, 1, .4f }, .op = MFWS_OP_LRP, .in = { MFWS_IN_TEX, MFWS_IN_TEX },
                           .t = { &rt_rgba, &rt_bgra }, .blend = 0 }, { s_rgba, s_bgra } },
      { "ADD gggg/inv", { RECT(64, 0, 64, 64), .uv = { { 0, 0, TW, TH }, { 0, 0, TW, TH } },
                          .col = { 1, 1, 1, 1 }, .op = MFWS_OP_ADD, .in = { MFWS_IN_GGGG, MFWS_IN_INV },
                          .t = { &rt_rgba, &rt_bgra }, .blend = 0 }, { s_rgba, s_bgra } },
      { "SPL cir", { RECT(128, 0, 64, 64), .uv = { { -1, -1, 1, 1 } }, .col = { .2f, .8f, .4f, .9f },
                     .op = MFWS_OP_SPL, .in = { MFWS_IN_CIR }, .blend = 1 } },
      { "S1A sqr", { RECT(192, 0, 64, 64), .uv = { { -1.2f, -1.2f, 1.2f, 1.2f } }, .col = { .9f, .3f, .1f, .7f },
                     .op = MFWS_OP_S1A, .in = { MFWS_IN_SQR }, .blend = 1 } },
      { "CM3NB aaa1", { RECT(0, 64, 64, 64), .uv = { { 0, 0, TW, TH } }, .col = { 1, 1, 1, 1 },
                        .op = MFWS_OP_IMG, .in = { MFWS_IN_AAA1 }, .t = { &rt_rgba }, .blend = 0,
                        .texfn = MFWS_TF_CM3NB, .tf = { .7f, .1f, .2f, .1f, .8f, .1f, .2f, .1f, .6f } },
        { s_rgba } },
      { "Bcdg", { RECT(64, 64, 64, 64), .uv = { { 0, 0, TW, TH } }, .col = { .7f, .7f, .7f, .7f },
                  .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_rgba }, .blend = MFWS_BLEND_CDG },
        { s_rgba } },
      { "BLUR 4-tap bgra", { RECT(128, 64, 64, 64), .uv = { { 0, 0, 1, 1 } }, .col = { 1, 1, 1, 1 },
                             .op = MFWS_OP_BLUR, .in = { MFWS_IN_TEX }, .t = { &rt_bgra_lin }, .blend = 0,
                             .blur_off = { -.02f, -.02f, .02f, -.02f, -.02f, .02f, .02f, .02f },
                             .blur_w = { .25f, .25f, .25f, .25f }, .blur_edr = 1.0f, .blur_taps = 4, .blur_div_a = 1 },
        { s_bgra_lin } },
      { "BLUR 6-tap f16", { RECT(192, 64, 64, 64), .uv = { { 0, 0, 1, 1 } }, .col = { 1, 1, 1, 1 },
                            .op = MFWS_OP_BLUR, .in = { MFWS_IN_TEX }, .t = { &rt_f16_raw }, .blend = 0,
                            .blur_off = { -.03f, 0, .03f, 0, 0, -.03f, 0, .03f, -.02f, -.02f, .02f, .02f },
                            .blur_w = { .2f, .2f, .15f, .15f, .15f, .15f }, .blur_edr = 0.9f, .blur_taps = 6 },
        { s_f16_raw } },
      { "BLUR ds8 (16 taps, 4 signs)", { RECT(96, 48, 64, 64), .uv = { { 0, 0, 1, 1 } }, .col = { 1, 1, 1, 1 },
                                         .op = MFWS_OP_BLUR, .in = { MFWS_IN_TEX }, .t = { &rt_bgra_lin }, .blend = 0,
                                         .blur_off = { .01f, .02f, .03f, .01f, .02f, .04f, .05f, .03f },
                                         .blur_w = { .0625f, .0625f, .0625f, .0625f }, .blur_edr = 1.0f,
                                         .blur_taps = 4, .blur_sym = 2 },
        { s_bgra_lin } },
      { "BLUR dsb2 (centre + 3 pairs)", { RECT(32, 32, 64, 64), .uv = { { 0, 0, 1, 1 } }, .col = { 1, 1, 1, 1 },
                                          .op = MFWS_OP_BLUR, .in = { MFWS_IN_TEX }, .t = { &rt_f16_raw }, .blend = 0,
                                          .blur_off = { 0, 0, .02f, 0, 0, .02f, .03f, .03f },
                                          .blur_w = { .1f, .15f, .15f, .1f }, .blur_edr = 1.0f, .blur_taps = 4,
                                          .blur_sym = 1 },
        { s_f16_raw } },
      { "RGBA matrix + bias", { RECT(32, 96, 64, 64), .uv = { {0, 0, 1, 1} }, .col = { .5f, .25f, 1, .5f },
                               .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_bgra }, .texfn = MFWS_TF_CM4,
                               .hk = {0,0,1,0, 0,0,0,1, 0,1,0,0, 1,0,0,0, -.5f,.25f,.5f,.75f} }, { s_bgra } },
      { "Badc colour", { RECT(96, 32, 64, 64), .col = { .15f, .9f, .3f, .6f }, .op = MFWS_OP_IMG,
                         .in = { MFWS_IN_WHT }, .blend = MFWS_BLEND_ADC } },
      { "Bdrk colour", { RECT(160, 32, 64, 64), .col = { .3f, .5f, .1f, .6f }, .op = MFWS_OP_IMG,
                         .in = { MFWS_IN_WHT }, .blend = MFWS_BLEND_DRK } },
   };
   const int nw2 = (int)(sizeof(w2) / sizeof(w2[0]));
   for (int i = 0; i < nw2; i++) {
      squeued += gpu_rdraw(conn, dst3, &w2[i].r, w2[i].ts);
      if (getenv("FLUSH_EACH"))
         mfws_flush();
      ref_draw(ref3, 256, 0, &w2[i].r);
   }

   /* RGBA16F target (64x64, 8 bpp): replace, src-over (TLB read with linear->sRGB), plus-darker */
   struct mf_bo *f16d = mf_bo_create(&g_dev, 64 * 8 * 64, "f16_target");
   if (!f16d) {
      printf("FAIL BO allocation\n");
      return 2;
   }
   __fp16 *f16p = f16d->map;
   __fp16 reff[64 * 64 * 4];
   for (int y = 0; y < 64; y++)
      for (int x = 0; x < 64; x++) {
         __fp16 *p = &f16p[(y * 64 + x) * 4];
         __fp16 *q = &reff[(y * 64 + x) * 4];
         p[0] = q[0] = (__fp16)(x / 63.0f * 0.5f);
         p[1] = q[1] = (__fp16)(y / 63.0f * 0.5f);
         p[2] = q[2] = (__fp16)0.25f;
         p[3] = q[3] = (__fp16)1.0f;
      }
   struct mfws_surface dstf = surf(f16d, 64, 64, 64 * 8, 8);
   dstf.fmt = MFWS_FMT_RGBA16F;
   struct stage_case xf[] = {
      { "f16 replace", { RECT(0, 0, 32, 32), .col = { .2f, .4f, .8f, 1.0f }, .op = MFWS_OP_COLOR, .blend = 0 } },
      { "f16 sover", { RECT(32, 0, 32, 32), .col = { .5f, .25f, .1f, .5f }, .op = MFWS_OP_COLOR, .blend = 1 } },
      { "f16 tex replace", { RECT(0, 32, 32, 32), .uv = { { 0, 0, TW, TH } }, .col = { 1, 1, 1, 1 },
                             .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_bgra }, .blend = 0 }, { s_bgra } },
      { "f16 plus-darker", { RECT(32, 32, 32, 32), .col = { .6f, .5f, .4f, .8f }, .op = MFWS_OP_COLOR,
                             .blend = MFWS_BLEND_PLUS_DARKER } },
   };
   const int nxf = (int)(sizeof(xf) / sizeof(xf[0]));
   for (int i = 0; i < nxf; i++) {
      squeued += gpu_rdraw(conn, dstf, &xf[i].r, xf[i].ts);
      if (getenv("FLUSH_EACH"))
         mfws_flush();
      /* CPU reference on RGBA16F target: straight clamped sRGB [0,1] (no lin_to_srgb8), blend, write float */
      uint32_t tmp[64 * 64];
      for (int p = 0; p < 64 * 64; p++) {
         const __fp16 *h = &reff[p * 4];
         uint32_t ch[4];
         for (int k = 0; k < 4; k++) {
            float v = (float)h[k];
            ch[k] = v <= 0.0f ? 0u : v >= 1.0f ? 255u : (uint32_t)(v * 255.0f + 0.5f);
         }
         tmp[p] = (ch[3] << 24) | (ch[0] << 16) | (ch[1] << 8) | ch[2];
      }
      ref_draw(tmp, 64, 0, &xf[i].r);
      for (int y = xf[i].r.y0; y < xf[i].r.y1; y++)
         for (int x = xf[i].r.x0; x < xf[i].r.x1; x++) {
            uint32_t px = tmp[y * 64 + x];
            __fp16 *h = &reff[(y * 64 + x) * 4];
            h[0] = (__fp16)(((px >> 16) & 0xff) / 255.0f);
            h[1] = (__fp16)(((px >> 8) & 0xff) / 255.0f);
            h[2] = (__fp16)((px & 0xff) / 255.0f);
            h[3] = (__fp16)((px >> 24) / 255.0f);
         }
   }

   /* Unbounded-range RGBA16F ("Xhfcu") in-shader vibrant_color_matrix_sover: RGB leaves [0, 1] (bias +0.6 and
    * -0.9, P0 <= 0 = no clamp), only alpha is saturated; reference computed in float */
   {
      static const float UM[20] = { 1.1f, 0, 0, 0,  0, 1.0f, 0, 0,  0, 0, 1.2f, 0,  0, 0, 0, 1,  0.6f, -0.9f, 0.3f, 0 };
      struct rdraw ru = { RECT(16, 16, 32, 32), .col = { 1, 1, 1, .75f }, .op = MFWS_OP_COLOR,
                          .blend = MFWS_BLEND_VCM, .bvcm_ok = 1, .bvcm = { 0 }, .bvcm_p = { 0, 0 }, .unbounded = 1 };
      memcpy(ru.bvcm, UM, sizeof(UM));
      struct mfws_surface no_t[2];
      memset(no_t, 0, sizeof(no_t));
      squeued += gpu_rdraw(conn, dstf, &ru, no_t);
      for (int y = ru.y0; y < ru.y1; y++)
         for (int x = ru.x0; x < ru.x1; x++) {
            __fp16 *h = &reff[(y * 64 + x) * 4];
            float d[4] = { h[0], h[1], h[2], h[3] }, v[4];
            ref_vcm(UM, ru.bvcm_p, d, ru.col[3], v, 0);
            for (int k = 0; k < 3; k++) h[k] = (__fp16)(v[k] + d[k] * (1.0f - v[3]));
            h[3] = (__fp16)ref_satf(v[3] + d[3] * (1.0f - v[3]));
         }
   }

   /* Wave 3 target (256x192 BGRA8): XR10_2P (BO + staged), XR10_1P, RGBA16U, VBLUR, chained DST, big_cache */
   struct mf_bo *t4 = mf_bo_create(&g_dev, 256 * 4 * 192, "wave3_target");
   struct mf_bo *xr2p_bo = mf_bo_create(&g_dev, TW * 4 * TH + TW * TH + 64, "xr10_2p");
   if (!t4 || !xr2p_bo) {
      printf("FAIL BO allocation\n");
      return 2;
   }
   uint32_t *t4p = t4->map;
   uint32_t *ref4 = malloc(256 * 192 * 4);
   for (int i = 0; i < 256 * 192; i++)
      t4p[i] = ref4[i] = 0xff304050u;
   /* 2-plane RGB10A8_2P_XR10 in one BO: plane 0 at 0, plane 1 at TW*4*TH */
   uint32_t *xr2p_c = xr2p_bo->map;
   uint8_t *xr2p_a = (uint8_t *)xr2p_bo->map + TW * 4 * TH;
   for (int y = 0; y < TH; y++)
      for (int x = 0; x < TW; x++) {
         uint32_t r = u8_to_xr10(x / 63.0f), g = u8_to_xr10(y / 63.0f), bb = u8_to_xr10(((x ^ y) & 63) / 63.0f);
         xr2p_c[y * TW + x] = (r << 20) | (g << 10) | bb;
         xr2p_a[y * TW + x] = ((x + y) % 7 == 0) ? 0u : (uint8_t)(40 + ((x * 3 + y * 2) & 215));
      }
   /* 1-plane XR10_1P with zero words & dark (<4) pixels */
   uint32_t xr1p_cpu[TW * TH];
   for (int y = 0; y < TH; y++)
      for (int x = 0; x < TW; x++) {
         if ((x + y) % 5 == 0) xr1p_cpu[y * TW + x] = 0u;
         else if ((x + y) % 5 == 1) xr1p_cpu[y * TW + x] = (386u << 20) | (386u << 10) | 386u; /* r,g,b=1 < 4 -> 0 */
         else xr1p_cpu[y * TW + x] = (u8_to_xr10(x / 63.0f) << 20) | (u8_to_xr10(y / 63.0f) << 10) | u8_to_xr10(0.6f);
      }
   /* RGBA16Unorm (pf=110, 8 bpp) */
   uint16_t u16_cpu[TW * TH * 4];
   for (int y = 0; y < TH; y++)
      for (int x = 0; x < TW; x++) {
         uint16_t *q = &u16_cpu[(y * TW + x) * 4];
         q[0] = (uint16_t)((x * 4) << 8 | 0x7fu);
         q[1] = (uint16_t)((y * 4) << 8 | 0x33u);
         q[2] = (uint16_t)((((x + y) * 2) & 255) << 8);
         q[3] = (uint16_t)(0xc800u | 0x55u);
      }
   /* Summed-area table (65x65 RGBA32F) of tex[] for VBLUR */
   float *sat_cpu = calloc((size_t)(TW + 1) * (size_t)(TH + 1) * 4u, sizeof(float));
   for (int y = 0; y < TH; y++) {
      float run[4] = { 0, 0, 0, 0 };
      for (int x = 0; x < TW; x++) {
         uint32_t px = tp[y * TW + x];
         float c[4] = { ((px >> 16) & 255) / 255.0f, ((px >> 8) & 255) / 255.0f, (px & 255) / 255.0f,
                        (px >> 24) / 255.0f };
         float *o = sat_cpu + ((size_t)(y + 1) * (TW + 1) + (size_t)(x + 1)) * 4;
         const float *up = sat_cpu + ((size_t)y * (TW + 1) + (size_t)(x + 1)) * 4;
         for (int ch = 0; ch < 4; ch++) { run[ch] += c[ch]; o[ch] = up[ch] + run[ch]; }
      }
   }
   struct mfws_surface s_xr2p_bo = surf(xr2p_bo, TW, TH, TW * 4, 4);
   s_xr2p_bo.len = TW * 4 * TH + TW * TH + 64;
   s_xr2p_bo.fmt = MFWS_FMT_XR10_2P;
   s_xr2p_bo.alpha_off = TW * 4 * TH;
   s_xr2p_bo.alpha_pitch = TW;
   struct mfws_surface s_xr2p_cpu = { .width = TW, .height = TH, .pitch = TW * 4, .len = TW * 4 * TH, .bpp = 4,
                                      .fmt = MFWS_FMT_XR10_2P, .linear = 1, .cpu = xr2p_c,
                                      .alpha_cpu = xr2p_a, .alpha_pitch = TW };
   struct mfws_surface s_xr1p = { .width = TW, .height = TH, .pitch = TW * 4, .len = TW * 4 * TH, .bpp = 4,
                                  .fmt = MFWS_FMT_XR10_1P, .cpu = xr1p_cpu };
   struct mfws_surface s_u16 = { .width = TW, .height = TH, .pitch = TW * 8, .len = TW * 8 * TH, .bpp = 8,
                                 .fmt = MFWS_FMT_RGBA16U, .cpu = u16_cpu };
   struct mfws_surface s_sat = { .width = TW + 1, .height = TH + 1, .pitch = (TW + 1) * 16,
                                 .len = (TW + 1) * (TH + 1) * 16, .bpp = 16, .fmt = MFWS_FMT_RGBA32F,
                                 .normalized = 1, .cpu = sat_cpu };
   struct mfws_surface s_m8n = s_r8;
   s_m8n.normalized = 1;
   struct mfws_surface s_bgran = s_bgra;
   s_bgran.normalized = 1;
   const struct rtex rt_xr2p = { (const uint8_t *)xr2p_c, TW, TH, TW * 4, MFWS_FMT_XR10_2P, 0, 0, xr2p_a, TW };
   const struct rtex rt_xr2p_lin = { (const uint8_t *)xr2p_c, TW, TH, TW * 4, MFWS_FMT_XR10_2P, 0, 1, xr2p_a, TW };
   const struct rtex rt_xr1p = { (const uint8_t *)xr1p_cpu, TW, TH, TW * 4, MFWS_FMT_XR10_1P, 0, 0, NULL, 0 };
   const struct rtex rt_u16 = { (const uint8_t *)u16_cpu, TW, TH, TW * 8, MFWS_FMT_RGBA16U, 0, 0, NULL, 0 };
   const struct rtex rt_sat = { (const uint8_t *)sat_cpu, TW + 1, TH + 1, (TW + 1) * 16, MFWS_FMT_RGBA32F, 1, 0, NULL, 0 };
   const struct rtex rt_m8n = { mp, TW, TH, TW, MFWS_FMT_R8, 1, 0, NULL, 0 };
   const struct rtex rt_bgran = { (const uint8_t *)tp, TW, TH, TW * 4, MFWS_FMT_BGRA8, 1, 0, NULL, 0 };
   struct mfws_surface dst4 = surf(t4, 256, 192, 256 * 4, 4);
   struct stage_case w3[] = {
      { "xr10_2p bo", { RECT(0, 0, 64, 64), .uv = { { 0, 0, TW, TH } }, .col = { 1, 1, 1, 1 },
                        .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_xr2p }, .blend = 1 }, { s_xr2p_bo } },
      { "xr10_2p staged", { RECT(64, 0, 64, 64), .uv = { { 0, 0, TW, TH } }, .col = { 1, 1, 1, 1 },
                            .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_xr2p_lin }, .blend = 1 },
        { s_xr2p_cpu } },
      { "xr10_1p", { RECT(128, 0, 64, 64), .uv = { { 0, 0, TW, TH } }, .col = { 1, 1, 1, 1 },
                     .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_xr1p }, .blend = 1 }, { s_xr1p } },
      { "rgba16u", { RECT(192, 0, 64, 64), .uv = { { 0, 0, TW, TH } }, .col = { 1, 1, 1, 1 },
                     .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_u16 }, .blend = 1 }, { s_u16 } },
      { "vblur basic", { RECT(0, 64, 64, 64), .uv = { { 0, 0, 1, 1 }, { 0, 0, 1, 1 } }, .col = { 1, 1, 1, 1 },
                         .op = MFWS_OP_VBLUR, .in = { MFWS_IN_TEX, MFWS_IN_TEX }, .t = { &rt_sat, &rt_m8n },
                         .vb = { 6.0f, 0, 0, 0, 0, 0, 0, 1.0f, 0, 0, 0, 0, 0, 0 }, .vb_edr = 1.0f, .blend = 0 },
        { s_sat, s_m8n } },
      { "vblur div2+fill", { RECT(64, 64, 64, 64), .uv = { { 0, 0, 1, 1 }, { 0, 0, 1, 1 } }, .col = { 1, 1, 1, 1 },
                             .op = MFWS_OP_VBLUR, .in = { MFWS_IN_TEX, MFWS_IN_TEX }, .t = { &rt_sat, &rt_bgran },
                             .vb = { 5.137f, 0, 2.0f, 0.05f, 0, 0, 0.1f, 0.7f, 4.23f, 0.3f, 0.2f, 0.25f, 0, 0 },
                             .vb_edr = 0.9f, .blend = 0 },
        { s_sat, s_bgran } },
      /* chained same-batch in0=DST (LUMC -> CM3 -> GAIN -> SDRN) */
      { "chain dst seed", { RECT(128, 64, 64, 64), .uv = { { 0, 0, TW, TH } }, .col = { 1, 1, 1, 1 },
                            .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_bgra }, .blend = 0 }, { s_bgra } },
      { "chain dst lumc", { RECT(128, 64, 64, 64), .col = { 1, 1, 1, 0.6f }, .op = MFWS_OP_IMG,
                            .in = { MFWS_IN_DST }, .texfn = MFWS_TF_LUMC, .tf = { 0.1f, -0.2f, 0.9f, 0.05f },
                            .blend = 0 } },
      { "chain dst gain", { RECT(128, 64, 64, 64), .col = { 1, 1, 1, 1 }, .op = MFWS_OP_IMG,
                            .in = { MFWS_IN_DST }, .texfn = MFWS_TF_GAIN, .tf = { 0.85f }, .blend = 0 } },
      { "chain dst sdrn", { RECT(128, 64, 64, 64), .col = { 1, 1, 1, 1 }, .op = MFWS_OP_IMG,
                            .in = { MFWS_IN_DST }, .texfn = MFWS_TF_SDRN, .tf = { 0.8f, 1.0f }, .blend = 0 } },
   };
   const int nw3 = (int)(sizeof(w3) / sizeof(w3[0]));
   for (int i = 0; i < nw3; i++) {
      squeued += gpu_rdraw(conn, dst4, &w3[i].r, w3[i].ts);
      if (getenv("FLUSH_EACH"))
         mfws_flush();
      ref_draw(ref4, 256, 0, &w3[i].r);
   }
   /* big_cache (> 10 MiB CPU-only texture): upload once, flush, hit cache on 2nd batch, then mutate & re-upload */
   const uint32_t BW = 2048, BH = 1408; /* 11.53 MiB > UPLOAD_LG_SIZE */
   uint32_t *big_cpu = malloc((size_t)BW * BH * 4);
   for (uint32_t y = 0; y < BH; y++)
      for (uint32_t x = 0; x < BW; x++)
         big_cpu[y * BW + x] = 0xff000000u | (((x >> 3) & 255u) << 16) | (((y >> 3) & 255u) << 8) |
                               (((x + y) >> 4) & 255u);
   struct mfws_surface s_big = { .width = BW, .height = BH, .pitch = BW * 4, .len = BW * BH * 4, .bpp = 4,
                                 .fmt = MFWS_FMT_BGRA8, .normalized = 1, .linear = 1, .cpu = big_cpu };
   const struct rtex rt_big = { (const uint8_t *)big_cpu, (int)BW, (int)BH, (int)(BW * 4), MFWS_FMT_BGRA8, 1, 1,
                                NULL, 0 };
   struct stage_case big_c[3] = {
      { "big_cache upload", { RECT(0, 128, 64, 64), .uv = { { 0, 0, 1, 1 } }, .col = { 1, 1, 1, 1 },
                              .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_big }, .blend = 0 }, { s_big } },
      { "big_cache hit", { RECT(64, 128, 64, 64), .uv = { { 0.25f, 0.25f, 0.75f, 0.75f } }, .col = { 1, 1, 1, 1 },
                           .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_big }, .blend = 0 }, { s_big } },
      { "big_cache mutate", { RECT(128, 128, 64, 64), .uv = { { 0, 0, 1, 1 } }, .col = { 1, 1, 1, 1 },
                              .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_big }, .blend = 0 }, { s_big } },
   };
   squeued += gpu_rdraw(conn, dst4, &big_c[0].r, big_c[0].ts);
   ref_draw(ref4, 256, 0, &big_c[0].r);
   mfws_flush(); /* force 2nd draw into a new batch to test cross-batch big_cache hit */
   squeued += gpu_rdraw(conn, dst4, &big_c[1].r, big_c[1].ts);
   ref_draw(ref4, 256, 0, &big_c[1].r);
   // Change a small region between the old sparse fingerprint samples.
   // The preceding draw must retain its snapshot until submitted.
   const unsigned before_edit = hw ? 0 : off.cl_count;
   for (unsigned y = 704; y < 726; ++y)
      for (unsigned x = 1024; x < 1056; ++x)
         big_cpu[y * BW + x] ^= 0x00402010u;
   squeued += gpu_rdraw(conn, dst4, &big_c[2].r, big_c[2].ts);
   ref_draw(ref4, 256, 0, &big_c[2].r);
   if (!hw) {
      bool current = false;
      for (unsigned i = 0; i < off.bo_count; ++i) {
         const struct mf_bo *bo = off.bos[i];
         if (bo && !strcmp(bo->name, "mfws_big_cache") && bo->map && bo->size >= s_big.len)
            current = !memcmp(bo->map, big_cpu, s_big.len);
      }
      if (!current || off.cl_count != before_edit + 1) {
         printf("FAIL sparse texture edit (snapshot %d prior submissions %u)\n", current, off.cl_count - before_edit);
         g_fail++;
      }
   }

   /* 2-plane RGB10A8_2P_XR10 MRT target (64x64: RT0=R32_UINT plane 0, RT1=R8_UINT plane 1) */
   struct mf_bo *xr2d = mf_bo_create(&g_dev, 64 * 4 * 64 + 64 * 64 + 64, "xr10_2p_dst");
   if (!xr2d) {
      printf("FAIL BO allocation\n");
      return 2;
   }
   uint32_t *xr2_c = xr2d->map;
   uint8_t *xr2_a = (uint8_t *)xr2d->map + 64 * 4 * 64;
   uint32_t ref_xr2_bgra[64 * 64];
   for (int y = 0; y < 64; y++)
      for (int x = 0; x < 64; x++) {
         uint8_t a8 = ((x + y) & 15) == 0 ? 0u : 180u;
         if (!a8) {
            xr2_c[y * 64 + x] = (384u << 20) | (384u << 10) | 384u;
            xr2_a[y * 64 + x] = 0u;
            ref_xr2_bgra[y * 64 + x] = 0u;
         } else {
            uint32_t r8 = (uint32_t)(x * 4), g8 = (uint32_t)(y * 4), b8 = 100u;
            xr2_c[y * 64 + x] = (u8_to_xr10(r8 / 255.0f) << 20) | (u8_to_xr10(g8 / 255.0f) << 10) |
                                u8_to_xr10(b8 / 255.0f);
            xr2_a[y * 64 + x] = a8;
            ref_xr2_bgra[y * 64 + x] = ((uint32_t)a8 << 24) | (r8 << 16) | (g8 << 8) | b8;
         }
      }
   struct mfws_surface dst_xr2 = surf(xr2d, 64, 64, 64 * 4, 4);
   dst_xr2.len = 64 * 4 * 64 + 64 * 64 + 64;
   dst_xr2.fmt = MFWS_FMT_XR10_2P;
   dst_xr2.alpha_off = 64 * 4 * 64;
   dst_xr2.alpha_pitch = 64;
   struct stage_case x2[] = {
      { "xr2p dst replace", { RECT(0, 0, 32, 32), .col = { .6f, .3f, .2f, .8f }, .op = MFWS_OP_COLOR, .blend = 0 } },
      { "xr2p dst zero a", { RECT(32, 0, 32, 32), .col = { .5f, .5f, .5f, 0.0f }, .op = MFWS_OP_COLOR, .blend = 0 } },
      { "xr2p dst sover", { RECT(0, 32, 32, 32), .col = { .4f, .2f, .5f, .5f }, .op = MFWS_OP_COLOR, .blend = 1 } },
      { "xr2p dst tex wm", { RECT(32, 32, 32, 32), .uv = { { 0, 0, TW, TH } }, .col = { 1, 1, 1, 1 },
                             .op = MFWS_OP_IMG, .in = { MFWS_IN_TEX }, .t = { &rt_bgra }, .blend = 1, .wm = 9 },
        { s_bgra } },
   };
   const int nx2 = (int)(sizeof(x2) / sizeof(x2[0]));
   for (int i = 0; i < nx2; i++) {
      squeued += gpu_rdraw(conn, dst_xr2, &x2[i].r, x2[i].ts);
      if (getenv("FLUSH_EACH"))
         mfws_flush();
      ref_draw(ref_xr2_bgra, 64, 0, &x2[i].r);
      for (int p = 0; p < 64 * 64; p++)
         if ((ref_xr2_bgra[p] >> 24) == 0u)
            ref_xr2_bgra[p] = 0u;
   }

   /* Wave 4B float SDF pipeline: SDF_OUT (RSD) -> SDF_OUT + SDFU (RSD) into RGBA16F, then SDF_RIM + SDF_DKF */
   struct mf_bo *sdf_bo = mf_bo_create(&g_dev, 64 * 8 * 64, "sdf_f16");
   if (!sdf_bo) {
      printf("FAIL BO allocation\n");
      return 2;
   }
   __fp16 *sdf_p = sdf_bo->map;
   __fp16 ref_sdf[64 * 64 * 4];
   memset(sdf_p, 0, 64 * 8 * 64);
   memset(ref_sdf, 0, sizeof(ref_sdf));
   struct mfws_surface dst_sdf = surf(sdf_bo, 64, 64, 64 * 8, 8);
   dst_sdf.fmt = MFWS_FMT_RGBA16F;
   struct rdraw sdf_r0 = {
      RECT(0, 0, 64, 64), .uv = { { -32, -32, 32, 32 } }, .col = { 1, 1, 1, 1 },
      .op = MFWS_OP_SDF_OUT, .in = { MFWS_IN_RSD }, .blend = MFWS_BLEND_NONE,
      .st = { { 20.0f, 18.0f, 0, 0.25f, 1, 0, 0, 1 } },
   };
   struct rdraw sdf_r1 = {
      RECT(0, 0, 64, 64), .uv = { { -22, -26, 42, 38 } }, .col = { 1, 1, 1, 1 },
      .op = MFWS_OP_SDF_OUT, .in = { MFWS_IN_RSD }, .blend = MFWS_BLEND_SDFU, .sdf_k = 6.0f,
      .st = { { 12.0f, 10.0f, 0, 0.0f, 1, 0, 0, 1, 0, 0, 0, 0 } },
   };
   squeued += gpu_rdraw(conn, dst_sdf, &sdf_r0, NULL);
   squeued += gpu_rdraw(conn, dst_sdf, &sdf_r1, NULL);
   for (int y = 0; y < 64; y++)
      for (int x = 0; x < 64; x++) {
         float s0[4], s1[4], d0[4], o[4];
         ref_sdf_image(-32.0f + (x + 0.5f), -32.0f + (y + 0.5f), sdf_r0.st[0], s0);
         for (int c = 0; c < 4; c++) d0[c] = (float)((__fp16)s0[c]);
         ref_sdf_image(-22.0f + (x + 0.5f), -26.0f + (y + 0.5f), sdf_r1.st[0], s1);
         float kk = ref_satf(0.5f - 0.5f * (s1[1] * d0[1] + s1[2] * d0[2])) * sdf_r1.sdf_k;
         float h = kk > 0.0f ? ref_satf((d0[0] - s1[0]) * 0.5f / kk + 0.5f) : (s1[0] < d0[0] ? 1.0f : 0.0f);
         o[0] = d0[0] + (s1[0] - d0[0]) * h - kk * h * (1.0f - h);
         o[1] = d0[1] + (s1[1] - d0[1]) * h;
         o[2] = d0[2] + (s1[2] - d0[2]) * h;
         o[3] = 1.0f;
         for (int c = 0; c < 4; c++) ref_sdf[(y * 64 + x) * 4 + c] = (__fp16)o[c];
      }
   struct mfws_surface s_sdf_raw = surf(sdf_bo, 64, 64, 64 * 8, 8);
   s_sdf_raw.fmt = MFWS_FMT_RGBA16F_RAW;
   s_sdf_raw.normalized = 1;
   s_sdf_raw.linear = 1;
   const struct rtex rt_sdf_raw = { (const uint8_t *)ref_sdf, 64, 64, 64 * 8, MFWS_FMT_RGBA16F_RAW, 1, 1, NULL, 0 };
   struct stage_case sdf_c[2] = {
      { "sdf_rim rect", { RECT(192, 64, 64, 64), .uv = { { -1.2f, -1.2f, 1.2f, 1.2f } }, .col = { .9f, .8f, .3f, .9f },
                         .op = MFWS_OP_SDF_RIM, .in = { MFWS_IN_REF },
                         .hk = { 0.25f, 1.0f }, .blend = 1 } },
      { "sdf_dkf glass", { RECT(192, 128, 64, 64), .uv = { { 0, 0, 1, 1 } }, .col = { 1, 1, 1, 1 },
                           .op = MFWS_OP_SDF_DKF, .in = { MFWS_IN_TEX }, .t = { &rt_sdf_raw },
                           .hk = { 6.0f, 0.1f, 0.5f, 0.707f, -0.707f, 5.0f, 0.15f, 0.4f, 0, 0, 1.0f, 0.0f,
                                   3.0f, 0.2f, 0.3f, 2.5f, 0.2f, 0.3f, 1.0f, 0,
                                   0.9f, 0.95f, 1.0f, 0.9f, 0.4f, 0.5f, 0.7f, 0.6f },
                           .blend = 1 }, { s_sdf_raw } },
   };
   for (int i = 0; i < 2; i++) {
      squeued += gpu_rdraw(conn, dst4, &sdf_c[i].r, sdf_c[i].ts);
      ref_draw(ref4, 256, 0, &sdf_c[i].r);
   }

   /* Wave 5A: 1-plane RGB10A8_2P_XR10 target (pf=550 without alpha plane) */
   struct mf_bo *xr1d = mf_bo_create(&g_dev, 64 * 4 * 64, "xr10_1p_dst");
   /* Wave 5B: 4 async-pipelined targets testing mfws_clear, MFWS_OP_COPY_CLAMP (modes 0/1/2/3, raw f16), NSUB=4 */
   struct mf_bo *p5_bo[4] = {
      mf_bo_create(&g_dev, 64 * 4 * 64, "p5_blit_bgra"),
      mf_bo_create(&g_dev, 64 * 4 * 64, "p5_mip_bgra"),
      mf_bo_create(&g_dev, 64 * 8 * 64, "p5_blit_f16"),
      mf_bo_create(&g_dev, 64 * 4 * 64, "p5_cap_bgra"),
   };
   if (!xr1d || !p5_bo[0] || !p5_bo[1] || !p5_bo[2] || !p5_bo[3]) {
      printf("FAIL BO allocation\n");
      return 2;
   }
   uint32_t *xr1_c = xr1d->map;
   uint32_t ref_xr1_bgra[64 * 64];
   for (int y = 0; y < 64; y++)
      for (int x = 0; x < 64; x++) {
         if (((x + y) & 7) == 0) {
            xr1_c[y * 64 + x] = 0u;
            ref_xr1_bgra[y * 64 + x] = 0u;
         } else if (((x + y) & 7) == 1) {
            xr1_c[y * 64 + x] = (384u << 20) | (384u << 10) | 384u;
            ref_xr1_bgra[y * 64 + x] = 0u;
         } else {
            uint32_t r8 = (uint32_t)(x * 4), g8 = (uint32_t)(y * 4), b8 = 120u;
            xr1_c[y * 64 + x] = (u8_to_xr10(r8 / 255.0f) << 20) | (u8_to_xr10(g8 / 255.0f) << 10) |
                                u8_to_xr10(b8 / 255.0f);
            ref_xr1_bgra[y * 64 + x] = 0xff000000u | (r8 << 16) | (g8 << 8) | b8;
         }
      }
   struct mfws_surface dst_xr1 = surf(xr1d, 64, 64, 64 * 4, 4);
   dst_xr1.fmt = MFWS_FMT_XR10_1P;
   struct stage_case x1c[] = {
      { "xr1p dst replace", { RECT(0, 0, 32, 32), .col = { .7f, .3f, .2f, 1.0f }, .op = MFWS_OP_COLOR, .blend = 0 } },
      { "xr1p dst zero a", { RECT(32, 0, 32, 32), .col = { .5f, .5f, .5f, 0.0f }, .op = MFWS_OP_COLOR, .blend = 0 } },
      { "xr1p dst sover", { RECT(0, 32, 64, 32), .col = { .4f, .2f, .5f, .5f }, .op = MFWS_OP_COLOR, .blend = 1 } },
   };
   const int nx1 = (int)(sizeof(x1c) / sizeof(x1c[0]));
   for (int i = 0; i < nx1; i++) {
      squeued += gpu_rdraw(conn, dst_xr1, &x1c[i].r, x1c[i].ts);
      ref_draw(ref_xr1_bgra, 64, 0, &x1c[i].r);
      for (int p = 0; p < 64 * 64; p++) {
         uint32_t v = ref_xr1_bgra[p];
         if ((v >> 24) == 0u || (((v >> 16) & 255u) < 4u && ((v >> 8) & 255u) < 4u && (v & 255u) < 4u))
            ref_xr1_bgra[p] = 0u;
         else
            ref_xr1_bgra[p] = 0xff000000u | (v & 0x00ffffffu);
      }
   }
   mfws_submit_async();

   /* Wave 5B: 4 back-to-back async passes across 4 distinct BOs (slot 0..3) */
   struct mfws_surface dst_p5[4] = {
      surf(p5_bo[0], 64, 64, 64 * 4, 4),
      surf(p5_bo[1], 64, 64, 64 * 4, 4),
      surf(p5_bo[2], 64, 64, 64 * 8, 8),
      surf(p5_bo[3], 64, 64, 64 * 4, 4),
   };
   dst_p5[2].fmt = MFWS_FMT_RGBA16F;
   uint32_t ref_p5_0[64 * 64], ref_p5_1[64 * 64], ref_p5_3[64 * 64];
   __fp16 ref_p5_2[64 * 64 * 4];
   memset(p5_bo[0]->map, 0xaa, 64 * 4 * 64);
   memset(p5_bo[1]->map, 0x55, 64 * 4 * 64);
   memset(p5_bo[2]->map, 0x33, 64 * 8 * 64);
   memset(p5_bo[3]->map, 0x77, 64 * 4 * 64);

   /* Pass 0: mfws_clear + sub-rect BGRA8 blit (edge=1) */
   const float clr0[4] = { 0.2f, 0.4f, 0.6f, 0.8f };
   squeued += mfws_clear(conn, &dst_p5[0], clr0);
   {
      const uint32_t c0 = ((uint32_t)(clr0[3] * 255.0f + 0.5f) << 24) | ((uint32_t)(clr0[0] * 255.0f + 0.5f) << 16) |
                          ((uint32_t)(clr0[1] * 255.0f + 0.5f) << 8) | (uint32_t)(clr0[2] * 255.0f + 0.5f);
      for (int i = 0; i < 64 * 64; i++) ref_p5_0[i] = c0;
      const struct mfws_vertex v[6] = {
         { 10, 12,  8,  6, 0, 0, 1, 1, 1, 1 }, { 42, 12, 40,  6, 0, 0, 1, 1, 1, 1 },
         { 10, 40,  8, 34, 0, 0, 1, 1, 1, 1 }, { 42, 12, 40,  6, 0, 0, 1, 1, 1, 1 },
         { 42, 40, 40, 34, 0, 0, 1, 1, 1, 1 }, { 10, 40,  8, 34, 0, 0, 1, 1, 1, 1 },
      };
      struct mfws_draw cd = { .dst = dst_p5[0], .op = MFWS_OP_COPY_CLAMP, .in = { MFWS_IN_TEX },
                              .tex = { s_bgra }, .blend = MFWS_BLEND_NONE, .write_mask = 15,
                              .copy_rc = { 0, 0, TW - 1, TH - 1 }, .copy_edge = 1,
                              .clip_x0 = 10, .clip_y0 = 12, .clip_x1 = 42, .clip_y1 = 40, .verts = v, .count = 6 };
      cd.tex[0].normalized = 0; cd.tex[0].linear = 0;
      squeued += mfws_draw(conn, &cd);
      const uint32_t *sb = tex->map;
      for (int y = 0; y < 28; y++)
         for (int x = 0; x < 32; x++)
            ref_p5_0[(12 + y) * 64 + (10 + x)] = sb[(6 + y) * TW + (8 + x)];
   }
   mfws_submit_async();

   /* Pass 1: copy_base_mip transparent (edge=0) on top half + mirror (edge=2) on bottom half */
   const float clr1[4] = { 0.1f, 0.1f, 0.1f, 1.0f };
   squeued += mfws_clear(conn, &dst_p5[1], clr1);
   {
      const uint32_t *sb = tex->map;
      /* top half [0..64) x [0..32): edge=0 transparent, org=(-8,-6), rc=(4,4,40,22) */
      const struct mfws_vertex v0[6] = {
         { 0,  0, -8, -6, 0, 0, 1, 1, 1, 1 }, { 64,  0, 56, -6, 0, 0, 1, 1, 1, 1 },
         { 0, 32, -8, 26, 0, 0, 1, 1, 1, 1 }, { 64,  0, 56, -6, 0, 0, 1, 1, 1, 1 },
         { 64, 32, 56, 26, 0, 0, 1, 1, 1, 1 }, { 0, 32, -8, 26, 0, 0, 1, 1, 1, 1 },
      };
      struct mfws_draw cd0 = { .dst = dst_p5[1], .op = MFWS_OP_COPY_CLAMP, .in = { MFWS_IN_TEX },
                               .tex = { s_bgra }, .blend = MFWS_BLEND_NONE, .write_mask = 15,
                               .copy_rc = { 4, 4, 40, 22 }, .copy_edge = 0,
                               .clip_x0 = 0, .clip_y0 = 0, .clip_x1 = 64, .clip_y1 = 32, .verts = v0, .count = 6 };
      cd0.tex[0].normalized = 0; cd0.tex[0].linear = 0;
      squeued += mfws_draw(conn, &cd0);
      for (int py = 0; py < 32; py++)
         for (int px = 0; px < 64; px++) {
            int sx = px - 8, sy = py - 6;
            ref_p5_1[py * 64 + px] = (sx >= 4 && sx <= 40 && sy >= 4 && sy <= 22) ? sb[sy * TW + sx] : 0u;
         }
      /* bottom half [0..64) x [32..64): edge=2 mirror, org=(-10,-38), rc=(6,6,34,26) */
      const struct mfws_vertex v1[6] = {
         { 0, 32, -10, -6, 0, 0, 1, 1, 1, 1 }, { 64, 32, 54, -6, 0, 0, 1, 1, 1, 1 },
         { 0, 64, -10, 26, 0, 0, 1, 1, 1, 1 }, { 64, 32, 54, -6, 0, 0, 1, 1, 1, 1 },
         { 64, 64, 54, 26, 0, 0, 1, 1, 1, 1 }, { 0, 64, -10, 26, 0, 0, 1, 1, 1, 1 },
      };
      struct mfws_draw cd1 = { .dst = dst_p5[1], .op = MFWS_OP_COPY_CLAMP, .in = { MFWS_IN_TEX },
                               .tex = { s_bgra }, .blend = MFWS_BLEND_NONE, .write_mask = 15,
                               .copy_rc = { 6, 6, 34, 26 }, .copy_edge = 2,
                               .clip_x0 = 0, .clip_y0 = 32, .clip_x1 = 64, .clip_y1 = 64, .verts = v1, .count = 6 };
      cd1.tex[0].normalized = 0; cd1.tex[0].linear = 0;
      squeued += mfws_draw(conn, &cd1);
      for (int py = 32; py < 64; py++)
         for (int px = 0; px < 64; px++) {
            int sx = px - 10, sy = (py - 32) - 6;
            if (!(sx >= 6 && sx <= 34 && sy >= 6 && sy <= 26)) {
               if (sx < 6) sx = 12 - sx;
               if (sx > 34) sx = 68 - sx;
               if (sy < 6) sy = 12 - sy;
               if (sy > 26) sy = 52 - sy;
            }
            if (sx < 6) sx = 6; if (sx > 34) sx = 34;
            if (sy < 6) sy = 6; if (sy > 26) sy = 26;
            ref_p5_1[py * 64 + px] = sb[sy * TW + sx];
         }
   }
   mfws_submit_async();

   /* Pass 2: mfws_clear + raw unclamped RGBA16F -> RGBA16F blit of sdf_bo (sub-rect 40x40) */
   const float clr2[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
   squeued += mfws_clear(conn, &dst_p5[2], clr2);
   {
      memset(ref_p5_2, 0, sizeof(ref_p5_2));
      const struct mfws_vertex v[6] = {
         { 12,  8,  4, 10, 0, 0, 1, 1, 1, 1 }, { 52,  8, 44, 10, 0, 0, 1, 1, 1, 1 },
         { 12, 48,  4, 50, 0, 0, 1, 1, 1, 1 }, { 52,  8, 44, 10, 0, 0, 1, 1, 1, 1 },
         { 52, 48, 44, 50, 0, 0, 1, 1, 1, 1 }, { 12, 48,  4, 50, 0, 0, 1, 1, 1, 1 },
      };
      struct mfws_draw cd = { .dst = dst_p5[2], .op = MFWS_OP_COPY_CLAMP, .in = { MFWS_IN_TEX },
                              .tex = { s_sdf_raw }, .blend = MFWS_BLEND_NONE, .write_mask = 15,
                              .copy_rc = { 0, 0, 63, 63 }, .copy_edge = 1,
                              .clip_x0 = 12, .clip_y0 = 8, .clip_x1 = 52, .clip_y1 = 48, .verts = v, .count = 6 };
      cd.tex[0].normalized = 0; cd.tex[0].linear = 0;
      squeued += mfws_draw(conn, &cd);
      for (int y = 0; y < 40; y++)
         for (int x = 0; x < 40; x++)
            for (int c = 0; c < 4; c++)
               ref_p5_2[((8 + y) * 64 + (12 + x)) * 4 + c] = ref_sdf[((10 + y) * 64 + (4 + x)) * 4 + c];
   }
   mfws_submit_async();

   /* Pass 3: float-clamp capture (edge=3) reading p5_bo[0] (GPU->GPU dependency across async slots!) */
   {
      struct mfws_surface s_p5_0 = surf(p5_bo[0], 64, 64, 64 * 4, 4);
      const float offx = -4.25f, offy = -3.75f;
      const float rcx0 = 2.5f, rcy0 = 1.5f, rcx1 = 48.5f, rcy1 = 44.5f;
      const struct mfws_vertex v[6] = {
         { 0,  0, offx,      offy,      0, 0, 1, 1, 1, 1 }, { 64,  0, offx + 64, offy,      0, 0, 1, 1, 1, 1 },
         { 0, 64, offx,      offy + 64, 0, 0, 1, 1, 1, 1 }, { 64,  0, offx + 64, offy,      0, 0, 1, 1, 1, 1 },
         { 64, 64, offx + 64, offy + 64, 0, 0, 1, 1, 1, 1 }, { 0, 64, offx,      offy + 64, 0, 0, 1, 1, 1, 1 },
      };
      struct mfws_draw cd = { .dst = dst_p5[3], .op = MFWS_OP_COPY_CLAMP, .in = { MFWS_IN_TEX },
                              .tex = { s_p5_0 }, .blend = MFWS_BLEND_NONE, .write_mask = 15,
                              .copy_rc = { rcx0, rcy0, rcx1, rcy1 }, .copy_edge = 3,
                              .clip_x0 = 0, .clip_y0 = 0, .clip_x1 = 64, .clip_y1 = 64, .verts = v, .count = 6 };
      squeued += mfws_draw(conn, &cd);
      for (int py = 0; py < 64; py++)
         for (int px = 0; px < 64; px++) {
            float sx = (float)px + 0.5f + offx, sy = (float)py + 0.5f + offy;
            if (sx < rcx0) sx = rcx0; if (sx > rcx1) sx = rcx1;
            if (sy < rcy0) sy = rcy0; if (sy > rcy1) sy = rcy1;
            int ix = (int)floorf(sx), iy = (int)floorf(sy);
            ref_p5_3[py * 64 + px] = (ix >= 0 && ix < 64 && iy >= 0 && iy < 64) ? ref_p5_0[iy * 64 + ix] : 0u;
         }
   }
   mfws_submit_async();

   /* Wave 6: RV_FS_GLASS_TEX, generalized Kbds_TimgXhu/Bsov, Kbdsd_TimgXh_Isrc, rv_cs_run_blur */
   struct mf_bo *p6_bo[4] = {
      mf_bo_create(&g_dev, 128 * 4 * 64, "p6_glass_xhu"),
      mf_bo_create(&g_dev, 128 * 4 * 64, "p6_cap_ds"),
      mf_bo_create(&g_dev, 128 * 8 * 64, "p6_f16_sover"),
      mf_bo_create(&g_dev, 128 * 4 * 64, "p6_cs_ds"),
   };
   if (!p6_bo[0] || !p6_bo[1] || !p6_bo[2] || !p6_bo[3]) {
      printf("FAIL BO allocation\n");
      return 2;
   }
   struct mfws_surface dst_p6[4] = {
      surf(p6_bo[0], 128, 64, 128 * 4, 4),
      surf(p6_bo[1], 128, 64, 128 * 4, 4),
      surf(p6_bo[2], 128, 64, 128 * 8, 8),
      surf(p6_bo[3], 128, 64, 128 * 4, 4),
   };
   dst_p6[2].fmt = MFWS_FMT_RGBA16F;
   uint32_t ref_p6_0[128 * 64], ref_p6_1[128 * 64], ref_p6_3[128 * 64];
   __fp16 ref_p6_2[128 * 64 * 4];
   const uint32_t *tbg = tex->map;

   /* p6_bo[0]: left 64x64 = glass_tex+bg, middle/right top 64x32 = glass_tex not0, right bottom 64x32 = cap_xhu 2x Y-flip */
   {
      const float bgc[4] = { 0.15f, 0.25f, 0.35f, 1.0f };
      squeued += mfws_clear(conn, &dst_p6[0], bgc);
      uint32_t bg32 = ref_pack_bgra(bgc);
      for (int i = 0; i < 128 * 64; i++) ref_p6_0[i] = bg32;
      /* 1. MFWS_OP_GLASS_TEX with t0 backdrop + t1 RGBA16F SDF + face_cm + glassMlc on [0..64) x [0..64) */
      const float gcm[12] = {
         0.55f, 0.05f, 0.00f, 0.42f,
         0.02f, 0.52f, 0.04f, 0.45f,
         0.00f, 0.03f, 0.56f, 0.48f,
      };
      const float gop = 0.85f, gmlc = 0.65f;
      const struct mfws_vertex vg0[6] = {
         {  0,  0, 0, 0, 0, 0, 1, 1, 1, 1 }, { 64,  0, 1, 0, 1, 0, 1, 1, 1, 1 },
         {  0, 64, 0, 1, 0, 1, 1, 1, 1, 1 }, { 64,  0, 1, 0, 1, 0, 1, 1, 1, 1 },
         { 64, 64, 1, 1, 1, 1, 1, 1, 1, 1 }, {  0, 64, 0, 1, 0, 1, 1, 1, 1, 1 },
      };
      struct mfws_draw dg0 = { .dst = dst_p6[0], .op = MFWS_OP_GLASS_TEX, .in = { MFWS_IN_TEX, MFWS_IN_TEX },
                               .tex = { s_bgra_lin, s_sdf_raw }, .blend = MFWS_BLEND_SOVER, .write_mask = 15,
                               .glass_op = gop, .glass_mlc = gmlc, .glass_cm_ok = 1,
                               .clip_x0 = 0, .clip_y0 = 0, .clip_x1 = 64, .clip_y1 = 64, .verts = vg0, .count = 6 };
      memcpy(dg0.glass_cm, gcm, sizeof(gcm));
      squeued += mfws_draw(conn, &dg0);
      for (int py = 0; py < 64; py++)
         for (int px = 0; px < 64; px++) {
            float u = ((float)px + 0.5f) / 64.0f, v = ((float)py + 0.5f) / 64.0f;
            float sd[4]; ref_sample(&rt_sdf_raw, u, v, sd);
            float aa = 1.0f; /* (1/64)*64 = 1.0 */
            float cov = ref_satf(0.5f - sd[0] / aa) * ref_satf(sd[3]);
            if (cov <= 0.0f) continue;
            float rim = ref_satf(1.0f - fabsf(sd[0] / aa + 1.0f));
            float du = 1.5f / (float)TW, dv = 1.5f / (float)TH;
            float c0[4], c1[4], c2[4], c3[4], c4[4];
            ref_sample(&rt_bgra_lin, u, v, c0);
            ref_sample(&rt_bgra_lin, u - du, v - dv, c1);
            ref_sample(&rt_bgra_lin, u + du, v - dv, c2);
            ref_sample(&rt_bgra_lin, u - du, v + dv, c3);
            ref_sample(&rt_bgra_lin, u + du, v + dv, c4);
            float r = 0.4f * c0[0] + 0.15f * (c1[0] + c2[0] + c3[0] + c4[0]);
            float g = 0.4f * c0[1] + 0.15f * (c1[1] + c2[1] + c3[1] + c4[1]);
            float b = 0.4f * c0[2] + 0.15f * (c1[2] + c2[2] + c3[2] + c4[2]);
            float a0 = 0.4f * c0[3] + 0.15f * (c1[3] + c2[3] + c3[3] + c4[3]);
            if (a0 > 1e-4f && a0 < 0.999f) { r /= a0; g /= a0; b /= a0; }
            float luma = 0.212646f * r + 0.715332f * g + 0.0722046f * b;
            float sv = ref_satf(1.0f - luma * gmlc);
            float kv = 1.0f + 0.300049f * (1.0f - sv);
            float sl = sv * luma;
            float cr = sl + (sv * r - sl) * kv, cg = sl + (sv * g - sl) * kv, cb = sl + (sv * b - sl) * kv;
            float mr = gcm[0] * cr + gcm[1] * cg + gcm[2] * cb + gcm[3];
            float mg = gcm[4] * cr + gcm[5] * cg + gcm[6] * cb + gcm[7];
            float mb = gcm[8] * cr + gcm[9] * cg + gcm[10] * cb + gcm[11];
            r += (mr - r) * gop; g += (mg - g) * gop; b += (mb - b) * gop;
            float rl = 0.22f * rim;
            float s[4] = { ref_satf(r + (1.0f - r) * rl) * cov, ref_satf(g + (1.0f - g) * rl) * cov,
                           ref_satf(b + (1.0f - b) * rl) * cov, cov };
            float d0[4]; ref_cs_get_bgra(ref_p6_0, 128, 64, px, py, d0);
            float o[4]; for (int k = 0; k < 4; k++) o[k] = s[k] + d0[k] * (1.0f - s[3]);
            ref_p6_0[py * 128 + px] = ref_pack_bgra(o);
         }
      /* 2. MFWS_OP_GLASS_TEX without t0 + face_cm bias on [64..128) x [0..32) */
      const struct mfws_vertex vg1[6] = {
         {  64,  0, 0, 0, 0, 0, 1, 1, 1, 1 }, { 128,  0, 0, 0, 1, 0, 1, 1, 1, 1 },
         {  64, 32, 0, 0, 0, 1, 1, 1, 1, 1 }, { 128,  0, 0, 0, 1, 0, 1, 1, 1, 1 },
         { 128, 32, 0, 0, 1, 1, 1, 1, 1, 1 }, {  64, 32, 0, 0, 0, 1, 1, 1, 1, 1 },
      };
      struct mfws_draw dg1 = { .dst = dst_p6[0], .op = MFWS_OP_GLASS_TEX, .in = { MFWS_IN_WHT, MFWS_IN_TEX },
                               .tex = { { 0 }, s_sdf_raw }, .blend = MFWS_BLEND_SOVER, .write_mask = 15,
                               .glass_op = 0.70f, .glass_cm_ok = 1,
                               .clip_x0 = 64, .clip_y0 = 0, .clip_x1 = 128, .clip_y1 = 32, .verts = vg1, .count = 6 };
      memcpy(dg1.glass_cm, gcm, sizeof(gcm));
      squeued += mfws_draw(conn, &dg1);
      for (int py = 0; py < 32; py++)
         for (int px = 64; px < 128; px++) {
            float u = ((float)(px - 64) + 0.5f) / 64.0f, v = ((float)py + 0.5f) / 32.0f;
            float sd[4]; ref_sample(&rt_sdf_raw, u, v, sd);
            float aa = 2.0f; /* max((1/64)*64, (1/32)*64) = 2.0 */
            float cov = ref_satf(0.5f - sd[0] / aa) * ref_satf(sd[3]);
            if (cov <= 0.0f) continue;
            float rim = ref_satf(1.0f - fabsf(sd[0] / aa + 1.0f));
            float rl = 0.25f * rim;
            float a = cov * 0.70f;
            float s[4] = { ref_satf(gcm[3] + (1.0f - gcm[3]) * rl) * a,
                           ref_satf(gcm[7] + (1.0f - gcm[7]) * rl) * a,
                           ref_satf(gcm[11] + (1.0f - gcm[11]) * rl) * a, a };
            float d0[4]; ref_cs_get_bgra(ref_p6_0, 128, 64, px, py, d0);
            float o[4]; for (int k = 0; k < 4; k++) o[k] = s[k] + d0[k] * (1.0f - s[3]);
            ref_p6_0[py * 128 + px] = ref_pack_bgra(o);
         }
      /* 3. Kbds_TimgXhu_Isrc: COPY_CLAMP mode 4 (2x downsample + Y-flip, dx=+2, dy=-2, dstOff=(4,2)) on [64..128)x[32..64) */
      const float qx0 = -124.0f, qy0 = 120.0f, qdx = 2.0f, qdy = -2.0f;
      const int dox = 4, doy = 2;
      const float rcx0 = 2.0f, rcy0 = 2.0f, rcx1 = 60.0f, rcy1 = 60.0f;
      float cu0 = qx0 + qdx * ((float)(64 + dox) - 0.5f), cu1 = qx0 + qdx * ((float)(128 + dox) - 0.5f);
      float cv0 = qy0 + qdy * ((float)(32 + doy) - 0.5f), cv1 = qy0 + qdy * ((float)(64 + doy) - 0.5f);
      const struct mfws_vertex vxhu[6] = {
         {  64, 32, cu0, cv0, 0, 0, 1, 1, 1, 1 }, { 128, 32, cu1, cv0, 0, 0, 1, 1, 1, 1 },
         {  64, 64, cu0, cv1, 0, 0, 1, 1, 1, 1 }, { 128, 32, cu1, cv0, 0, 0, 1, 1, 1, 1 },
         { 128, 64, cu1, cv1, 0, 0, 1, 1, 1, 1 }, {  64, 64, cu0, cv1, 0, 0, 1, 1, 1, 1 },
      };
      struct mfws_draw dxhu = { .dst = dst_p6[0], .op = MFWS_OP_COPY_CLAMP, .in = { MFWS_IN_TEX },
                                .tex = { s_bgra }, .blend = MFWS_BLEND_NONE, .write_mask = 15,
                                .copy_rc = { rcx0, rcy0, rcx1, rcy1 }, .copy_edge = 4,
                                .clip_x0 = 64, .clip_y0 = 32, .clip_x1 = 128, .clip_y1 = 64, .verts = vxhu, .count = 6 };
      dxhu.tex[0].normalized = 0; dxhu.tex[0].linear = 0;
      squeued += mfws_draw(conn, &dxhu);
      for (int py = 32; py < 64; py++)
         for (int px = 64; px < 128; px++) {
            float sx = qx0 + qdx * (float)(px + dox), sy = qy0 + qdy * (float)(py + doy);
            if (sx < rcx0) sx = rcx0; if (sx > rcx1) sx = rcx1;
            if (sy < rcy0) sy = rcy0; if (sy > rcy1) sy = rcy1;
            float o[4]; ref_cs_bilin_bgra(tbg, TW, TH, sx, sy, o);
            ref_p6_0[py * 128 + px] = ref_pack_bgra(o);
         }
   }
   mfws_submit_async();

   /* p6_bo[1]: left 64x64 = Kbdsd_TimgXh_Isrc 4-tap (mode=1), right 64x64 = 16-tap symmetric (mode=2) */
   {
      const float off4[8] = { -1.5f, -0.5f, 1.5f, -0.5f, -1.5f, 0.5f, 1.5f, 0.5f };
      const float w4[4] = { 0.20f, 0.30f, 0.30f, 0.20f };
      const struct mfws_vertex v0[6] = {
         {  0,  0, -2.0f, -2.0f, 0, 0, 1, 1, 1, 1 }, { 64,  0, 62.0f, -2.0f, 0, 0, 1, 1, 1, 1 },
         {  0, 64, -2.0f, 62.0f, 0, 0, 1, 1, 1, 1 }, { 64,  0, 62.0f, -2.0f, 0, 0, 1, 1, 1, 1 },
         { 64, 64, 62.0f, 62.0f, 0, 0, 1, 1, 1, 1 }, {  0, 64, -2.0f, 62.0f, 0, 0, 1, 1, 1, 1 },
      };
      struct mfws_draw d0 = { .dst = dst_p6[1], .op = MFWS_OP_CS_CAP_DS, .in = { MFWS_IN_TEX },
                              .tex = { s_bgra }, .blend = MFWS_BLEND_NONE, .write_mask = 15,
                              .copy_edge = 1, .clip_x0 = 0, .clip_y0 = 0, .clip_x1 = 64, .clip_y1 = 64,
                              .verts = v0, .count = 6 };
      memcpy(d0.blur_off, off4, sizeof(off4)); memcpy(d0.blur_w, w4, sizeof(w4));
      d0.tex[0].normalized = 0; d0.tex[0].linear = 0;
      squeued += mfws_draw(conn, &d0);
      for (int py = 0; py < 64; py++)
         for (int px = 0; px < 64; px++) {
            float u = -2.0f + (float)px + 0.5f, v = -2.0f + (float)py + 0.5f;
            float o[4] = { 0 };
            for (int k = 0; k < 4; k++) {
               float t[4]; ref_cs_bilin_bgra(tbg, TW, TH, u + off4[2 * k], v + off4[2 * k + 1], t);
               for (int c = 0; c < 4; c++) o[c] += w4[k] * t[c];
            }
            ref_p6_1[py * 128 + px] = ref_pack_bgra(o);
         }
      const struct mfws_vertex v1[6] = {
         {  64,  0, 0.0f, 0.0f, 0, 0, 1, 1, 1, 1 }, { 128,  0, 64.0f, 0.0f, 0, 0, 1, 1, 1, 1 },
         {  64, 64, 0.0f, 64.0f, 0, 0, 1, 1, 1, 1 }, { 128,  0, 64.0f, 0.0f, 0, 0, 1, 1, 1, 1 },
         { 128, 64, 64.0f, 64.0f, 0, 0, 1, 1, 1, 1 }, {  64, 64, 0.0f, 64.0f, 0, 0, 1, 1, 1, 1 },
      };
      struct mfws_draw d1 = { .dst = dst_p6[1], .op = MFWS_OP_CS_CAP_DS, .in = { MFWS_IN_TEX },
                              .tex = { s_bgra }, .blend = MFWS_BLEND_NONE, .write_mask = 15,
                              .copy_edge = 2, .clip_x0 = 64, .clip_y0 = 0, .clip_x1 = 128, .clip_y1 = 64,
                              .verts = v1, .count = 6 };
      memcpy(d1.blur_off, off4, sizeof(off4));
      d1.tex[0].normalized = 0; d1.tex[0].linear = 0;
      squeued += mfws_draw(conn, &d1);
      for (int py = 0; py < 64; py++)
         for (int px = 64; px < 128; px++) {
            float u = (float)(px - 64) + 0.5f, v = (float)py + 0.5f;
            float o[4] = { 0 };
            for (int qy = 0; qy < 2; qy++)
               for (int qx = 0; qx < 2; qx++)
                  for (int k = 0; k < 4; k++) {
                     float sx = qx ? -1.0f : 1.0f, sy = qy ? -1.0f : 1.0f;
                     float t[4]; ref_cs_bilin_bgra(tbg, TW, TH, u + sx * off4[2 * k], v + sy * off4[2 * k + 1], t);
                     for (int c = 0; c < 4; c++) o[c] += 0.0625f * t[c];
                  }
            ref_p6_1[py * 128 + px] = ref_pack_bgra(o);
         }
   }
   mfws_submit_async();

   /* p6_bo[2] (RGBA16F): left 64x64 = Kbds_TimgBsovXh_Isrc SOVER over HDR dst, right 64x64 = narrow_blur_12 + div_a + edr + SOVER + outside */
   {
      __fp16 *p2 = p6_bo[2]->map;
      for (int i = 0; i < 128 * 64; i++) {
         p2[i * 4 + 0] = ref_p6_2[i * 4 + 0] = (__fp16)1.25f;
         p2[i * 4 + 1] = ref_p6_2[i * 4 + 1] = (__fp16)0.50f;
         p2[i * 4 + 2] = ref_p6_2[i * 4 + 2] = (__fp16)0.25f;
         p2[i * 4 + 3] = ref_p6_2[i * 4 + 3] = (__fp16)1.00f;
      }
      /* left half: COPY_CLAMP mode 4 + SOVER reading s_rgba (semi-transparent) */
      struct mfws_surface s_rgba_cs = s_rgba; s_rgba_cs.normalized = 0; s_rgba_cs.linear = 0;
      const struct mfws_vertex vb[6] = {
         {  0,  0, 0.0f, 0.0f, 0, 0, 1, 1, 1, 1 }, { 64,  0, 64.0f, 0.0f, 0, 0, 1, 1, 1, 1 },
         {  0, 64, 0.0f, 64.0f, 0, 0, 1, 1, 1, 1 }, { 64,  0, 64.0f, 0.0f, 0, 0, 1, 1, 1, 1 },
         { 64, 64, 64.0f, 64.0f, 0, 0, 1, 1, 1, 1 }, {  0, 64, 0.0f, 64.0f, 0, 0, 1, 1, 1, 1 },
      };
      struct mfws_draw db = { .dst = dst_p6[2], .op = MFWS_OP_COPY_CLAMP, .in = { MFWS_IN_TEX },
                              .tex = { s_rgba_cs }, .blend = MFWS_BLEND_SOVER, .write_mask = 15,
                              .copy_rc = { 4.0f, 4.0f, 58.0f, 58.0f }, .copy_edge = 4,
                              .clip_x0 = 0, .clip_y0 = 0, .clip_x1 = 64, .clip_y1 = 64, .verts = vb, .count = 6 };
      squeued += mfws_draw(conn, &db);
      const uint32_t *tr = rgba->map;
      for (int py = 0; py < 64; py++)
         for (int px = 0; px < 64; px++) {
            float sx = (float)px + 0.5f, sy = (float)py + 0.5f;
            if (sx < 4.0f) sx = 4.0f; if (sx > 58.0f) sx = 58.0f;
            if (sy < 4.0f) sy = 4.0f; if (sy > 58.0f) sy = 58.0f;
            float x = sx - 0.5f, y = sy - 0.5f;
            int x0 = (int)floorf(x), y0 = (int)floorf(y);
            float fx = x - x0, fy = y - y0;
            float c4[4][4] = { { 0 } };
            const int xs[4] = { x0, x0 + 1, x0, x0 + 1 }, ys[4] = { y0, y0, y0 + 1, y0 + 1 };
            for (int q = 0; q < 4; q++) {
               if (xs[q] >= 0 && xs[q] < TW && ys[q] >= 0 && ys[q] < TH) {
                  uint32_t p = tr[ys[q] * TW + xs[q]]; /* RGBA8 */
                  c4[q][0] = (p & 255u) / 255.0f; c4[q][1] = ((p >> 8) & 255u) / 255.0f;
                  c4[q][2] = ((p >> 16) & 255u) / 255.0f; c4[q][3] = (p >> 24) / 255.0f;
               }
            }
            float o[4];
            for (int k = 0; k < 4; k++) {
               o[k] = (c4[0][k] * (1.0f - fx) + c4[1][k] * fx) * (1.0f - fy) +
                      (c4[2][k] * (1.0f - fx) + c4[3][k] * fx) * fy;
            }
            float ia = 1.0f - ref_satf(o[3]);
            for (int k = 0; k < 4; k++)
               ref_p6_2[(py * 128 + px) * 4 + k] = (__fp16)(o[k] + (float)ref_p6_2[(py * 128 + px) * 4 + k] * ia);
         }
      /* right half: MFWS_OP_CS_BLUR narrow_blur (pairs=3, div_a=1, edr=1.15, outside=1, SOVER, rc=[72,8,120,56)) */
      const float boff[6] = { 0.5f, 0.0f, 1.5f, 0.0f, 3.0f, 0.0f };
      const float bw[3] = { 0.25f, 0.15f, 0.10f };
      const struct mfws_vertex vnb[6] = {
         {  64,  0, 0.0f, 0.0f,  64,  0, 1, 1, 1, 1 }, { 128,  0, 64.0f, 0.0f, 128,  0, 1, 1, 1, 1 },
         {  64, 64, 0.0f, 64.0f, 64, 64, 1, 1, 1, 1 }, { 128,  0, 64.0f, 0.0f, 128,  0, 1, 1, 1, 1 },
         { 128, 64, 64.0f, 64.0f, 128, 64, 1, 1, 1, 1 }, { 64, 64, 0.0f, 64.0f, 64, 64, 1, 1, 1, 1 },
      };
      struct mfws_draw dnb = { .dst = dst_p6[2], .op = MFWS_OP_CS_BLUR, .in = { MFWS_IN_TEX },
                               .tex = { s_bgra }, .blend = MFWS_BLEND_SOVER, .write_mask = 15,
                               .blur_taps = 3, .blur_div_a = 1, .blur_edr = 1.15f,
                               .copy_rc = { 72, 8, 120, 56 }, .copy_edge = 1,
                               .clip_x0 = 64, .clip_y0 = 0, .clip_x1 = 128, .clip_y1 = 64, .verts = vnb, .count = 6 };
      memcpy(dnb.blur_off, boff, sizeof(boff)); memcpy(dnb.blur_w, bw, sizeof(bw));
      dnb.tex[0].normalized = 0; dnb.tex[0].linear = 0;
      squeued += mfws_draw(conn, &dnb);
      for (int py = 0; py < 64; py++)
         for (int px = 64; px < 128; px++) {
            float cx = (float)(px - 64) + 0.5f, cy = (float)py + 0.5f;
            float o[4] = { 0 };
            if (px >= 72 && py >= 8 && px < 120 && py < 56) {
               for (int k = 0; k < 3; k++) {
                  float a[4], b[4];
                  ref_cs_bilin_bgra(tbg, TW, TH, cx - boff[2 * k], cy - boff[2 * k + 1], a);
                  ref_cs_bilin_bgra(tbg, TW, TH, cx + boff[2 * k], cy + boff[2 * k + 1], b);
                  for (int c = 0; c < 4; c++) o[c] += bw[k] * (a[c] + b[c]);
               }
               float inv = 1.0f / (o[3] > 0.001f ? o[3] : 0.001f);
               for (int c = 0; c < 4; c++) o[c] *= inv;
               for (int c = 0; c < 3; c++) o[c] *= 1.15f;
            } else {
               ref_cs_bilin_bgra(tbg, TW, TH, cx, cy, o);
            }
            float ia = 1.0f - ref_satf(o[3]);
            for (int k = 0; k < 4; k++)
               ref_p6_2[(py * 128 + px) * 4 + k] = (__fp16)(o[k] + (float)ref_p6_2[(py * 128 + px) * 4 + k] * ia);
         }
   }
   mfws_submit_async();

   /* p6_bo[3] (BGRA8): 4 quadrants testing CS_BLUR copy(0), ds3(10), ds4(11), ds8(13) */
   {
      const struct { int x0, y0, x1, y1, mode, n; float scale; } qs[4] = {
         {  0,  0,  64, 32,   0, 1, 1.0f }, /* blur_copy_compute (outside=0, rc=[4,4,60,28)) */
         { 64,  0, 128, 32, 103, 3, 2.0f }, /* downsample_3 */
         {  0, 32,  64, 64, 104, 4, 2.0f }, /* downsample_4 */
         { 64, 32, 128, 64, 108, 8, 2.0f }, /* downsample_8 */
      };
      for (int q = 0; q < 4; q++) {
         float fx0 = (float)qs[q].x0, fy0 = (float)qs[q].y0, fx1 = (float)qs[q].x1, fy1 = (float)qs[q].y1;
         float u1 = (fx1 - fx0) * qs[q].scale, v1 = (fy1 - fy0) * qs[q].scale;
         const struct mfws_vertex vq[6] = {
            { fx0, fy0, 0,  0, fx0, fy0, 1, 1, 1, 1 }, { fx1, fy0, u1, 0, fx1, fy0, 1, 1, 1, 1 },
            { fx0, fy1, 0, v1, fx0, fy1, 1, 1, 1, 1 }, { fx1, fy0, u1, 0, fx1, fy0, 1, 1, 1, 1 },
            { fx1, fy1, u1, v1, fx1, fy1, 1, 1, 1, 1 }, { fx0, fy1, 0, v1, fx0, fy1, 1, 1, 1, 1 },
         };
         int r0 = q == 0 ? 4 : qs[q].x0, r1 = q == 0 ? 4 : qs[q].y0;
         int r2 = q == 0 ? 60 : qs[q].x1, r3 = q == 0 ? 28 : qs[q].y1;
         struct mfws_draw dq = { .dst = dst_p6[3], .op = MFWS_OP_CS_BLUR, .in = { MFWS_IN_TEX },
                                 .tex = { s_bgra }, .blend = MFWS_BLEND_NONE, .write_mask = 15,
                                 .blur_taps = qs[q].mode, .blur_edr = 1.0f,
                                 .copy_rc = { (float)r0, (float)r1, (float)r2, (float)r3 }, .copy_edge = 0,
                                 .clip_x0 = qs[q].x0, .clip_y0 = qs[q].y0, .clip_x1 = qs[q].x1, .clip_y1 = qs[q].y1,
                                 .verts = vq, .count = 6 };
         dq.tex[0].normalized = 0; dq.tex[0].linear = 0;
         squeued += mfws_draw(conn, &dq);
         for (int py = qs[q].y0; py < qs[q].y1; py++)
            for (int px = qs[q].x0; px < qs[q].x1; px++) {
               float cx = ((float)(px - qs[q].x0) + 0.5f) * qs[q].scale;
               float cy = ((float)(py - qs[q].y0) + 0.5f) * qs[q].scale;
               float o[4] = { 0 };
               if (px >= r0 && py >= r1 && px < r2 && py < r3) {
                  if (qs[q].mode == 0) {
                     ref_cs_bilin_bgra(tbg, TW, TH, cx, cy, o);
                  } else {
                     int n = qs[q].n;
                     int ix0 = (int)floorf(cx - 0.5f * (float)n + 0.5f);
                     int iy0 = (int)floorf(cy - 0.5f * (float)n + 0.5f);
                     for (int j = 0; j < n; j++)
                        for (int i = 0; i < n; i++) {
                           float t[4]; ref_cs_get_bgra(tbg, TW, TH, ix0 + i, iy0 + j, t);
                           for (int c = 0; c < 4; c++) o[c] += t[c];
                        }
                     float inv = 1.0f / (float)(n * n);
                     for (int c = 0; c < 4; c++) o[c] *= inv;
                  }
               }
               ref_p6_3[py * 128 + px] = ref_pack_bgra(o);
            }
      }
   }
   /* ---- wave 8: 8-bit 4:2:2 Y'CbCr textures (QuartzCore video layers: '2vuy' / 'yuvs' / 'yuvf' as
    * YCBCR8_422_1P(_REV), GBGR422) drawn with op IMG / input XRG into a BGRA8 target ---- */
#define Y8_W 128
#define Y8_H 64
#define Y8_SW 32
#define Y8_SH 16
   struct mf_bo *y8_dst = mf_bo_create(&g_dev, Y8_W * Y8_H * 4, "y8_dst");
   struct mf_bo *y8_src[2] = { mf_bo_create(&g_dev, Y8_SW * 2 * Y8_SH, "y8_2vuy"),
                               mf_bo_create(&g_dev, Y8_SW * 2 * Y8_SH, "y8_yuvs") };
   if (!y8_dst || !y8_src[0] || !y8_src[1]) {
      printf("FAIL BO allocation (wave 8)\n");
      return 2;
   }
   uint32_t *ref_y8 = malloc(Y8_W * Y8_H * 4);
   for (int i = 0; i < Y8_W * Y8_H; i++)
      ((uint32_t *)y8_dst->map)[i] = ref_y8[i] = 0xff102030u;
   srand(49);
   for (int k = 0; k < 2; k++)
      for (int i = 0; i < Y8_SW * 2 * Y8_SH; i++)
         ((uint8_t *)y8_src[k]->map)[i] = (uint8_t)(rand() & 0xff);
   int y8_q = 0, y8_declined = 0;
   {
      struct { int src, fmt, raw, full, linear, normalized; double kr, kb; int x0, y0, w, h; } yc[4] = {
         { 0, MFWS_FMT_YCC422, 0, 0, 1, 1, 0.2126, 0.0722, 0, 0, 64, 32 },      /* 2vuy BT.709, 2x, linear */
         { 1, MFWS_FMT_YCC422_YF, 0, 0, 0, 0, 0.299, 0.114, 64, 0, 32, 16 },    /* yuvs BT.601, 1:1, nearest */
         { 1, MFWS_FMT_YCC422_YF, 0, 1, 1, 1, 0.299, 0.114, 0, 32, 64, 32 },    /* yuvf full range, 2x */
         { 1, MFWS_FMT_YCC422_YF, 1, 0, 1, 1, 0.299, 0.114, 64, 32, 64, 32 },   /* GBGR422 raw, 2x */
      };
      for (int c = 0; c < 4; c++) {
         struct mfws_vertex yv[4];
         const float wc[4] = { 1, 1, 1, 1 };
         const float u1 = yc[c].normalized ? 1.0f : (float)Y8_SW, v1 = yc[c].normalized ? 1.0f : (float)Y8_SH;
         rect(yv, (float)yc[c].x0, (float)yc[c].y0, (float)(yc[c].x0 + yc[c].w), (float)(yc[c].y0 + yc[c].h),
              0, 0, u1, v1, wc);
         memset(&d, 0, sizeof(d));
         d.dst = surf(y8_dst, Y8_W, Y8_H, Y8_W * 4, 4);
         d.op = MFWS_OP_IMG; d.in[0] = MFWS_IN_XRG; d.in[1] = MFWS_IN_WHT; d.blend = MFWS_BLEND_NONE;
         d.tex[0] = surf(y8_src[yc[c].src], Y8_SW, Y8_SH, Y8_SW * 2, 2);
         d.tex[0].fmt = yc[c].fmt; d.tex[0].normalized = yc[c].normalized; d.tex[0].linear = yc[c].linear;
         mfws_ycc_matrix(d.tex[0].ycc, yc[c].raw, yc[c].kr, yc[c].kb, yc[c].full);
         d.clip_x1 = Y8_W; d.clip_y1 = Y8_H;
         d.verts = yv; d.count = 4; d.strip = 1;
         y8_q += mfws_draw(conn, &d); if (getenv("FLUSH_EACH")) mfws_flush();
         struct rtex rt = { y8_src[yc[c].src]->map, Y8_SW, Y8_SH, Y8_SW * 2, yc[c].fmt, 0, yc[c].linear, NULL, 0,
                            d.tex[0].ycc };
         for (int y = yc[c].y0; y < yc[c].y0 + yc[c].h; y++)
            for (int x = yc[c].x0; x < yc[c].x0 + yc[c].w; x++) {
               float sx = (x - yc[c].x0 + 0.5f) * (float)Y8_SW / (float)yc[c].w;
               float sy = (y - yc[c].y0 + 0.5f) * (float)Y8_SH / (float)yc[c].h;
               float o[4];
               ref_sample(&rt, sx, sy, o);
               ref_y8[y * Y8_W + x] = pack(o[0], o[1], o[2], 1.0f);
            }
      }
      /* raw-texel passes (here a blur) must refuse Y'CbCr sources */
      struct mfws_vertex yv[4];
      const float wc[4] = { 1, 1, 1, 1 };
      rect(yv, 0, 0, 8, 8, 0, 0, 1, 1, wc);
      memset(&d, 0, sizeof(d));
      d.dst = surf(y8_dst, Y8_W, Y8_H, Y8_W * 4, 4);
      d.op = MFWS_OP_BLUR; d.in[0] = MFWS_IN_TEX; d.blur_taps = 1; d.blur_w[0] = 1.0f;
      d.tex[0] = surf(y8_src[0], Y8_SW, Y8_SH, Y8_SW * 2, 2);
      d.tex[0].fmt = MFWS_FMT_YCC422; d.tex[0].normalized = 1; d.tex[0].linear = 1;
      mfws_ycc_matrix(d.tex[0].ycc, 0, 0.299, 0.114, 0);
      d.clip_x1 = Y8_W; d.clip_y1 = Y8_H;
      d.verts = yv; d.count = 4; d.strip = 1;
      y8_declined = !mfws_draw(conn, &d);
   }
   printf("w8 ycc: %d of 4 Y'CbCr draws queued, raw-texel blur of a Y'CbCr source %s\n", y8_q,
          y8_declined ? "declined" : "ACCEPTED");
   if (y8_q != 4 || !y8_declined)
      g_fail++;
   mfws_submit_async();

   /* ---- wave 9: 8-bit 2-plane Y'CbCr textures (QuartzCore video layers from '420v'/'420f', '422v',
    * '444v' surfaces as YCBCR8_420_2P / 422_2P / 444_2P: Y' plane + Cb Cr plane in one surface) ---- */
#define Y9_W 128
#define Y9_H 64
#define Y9_SW 32
#define Y9_SH 16
   struct mf_bo *y9_dst = mf_bo_create(&g_dev, Y9_W * Y9_H * 4, "y9_dst");
   /* one surface per chroma layout: Y' plane (pitch 64), chroma plane at offset 2048 (pitch 128) */
   struct mf_bo *y9_src[3] = { mf_bo_create(&g_dev, 8192, "y9_420"), mf_bo_create(&g_dev, 8192, "y9_422"),
                               mf_bo_create(&g_dev, 8192, "y9_444") };
   if (!y9_dst || !y9_src[0] || !y9_src[1] || !y9_src[2]) {
      printf("FAIL BO allocation (wave 9)\n");
      return 2;
   }
   uint32_t *ref_y9 = malloc(Y9_W * Y9_H * 4);
   for (int i = 0; i < Y9_W * Y9_H; i++)
      ((uint32_t *)y9_dst->map)[i] = ref_y9[i] = 0xff302010u;
   srand(4902);
   for (int k = 0; k < 3; k++)
      for (int i = 0; i < 8192; i++)
         ((uint8_t *)y9_src[k]->map)[i] = (uint8_t)(rand() & 0xff);
   int y9_q = 0, y9_declined = 0;
   {
      const int cdim[3][2] = { { Y9_SW / 2, Y9_SH / 2 }, { Y9_SW / 2, Y9_SH }, { Y9_SW, Y9_SH } };
      struct { int src, full, linear, normalized, staged; double kr, kb; int x0, y0, w, h; } yc[4] = {
         { 0, 0, 1, 1, 0, 0.2126, 0.0722, 0, 0, 64, 32 },   /* 420v BT.709, 2x, linear */
         { 0, 1, 0, 0, 0, 0.299, 0.114, 64, 0, 32, 16 },    /* 420f BT.601 full, 1:1, nearest */
         { 1, 0, 1, 1, 0, 0.299, 0.114, 0, 32, 64, 32 },    /* 422v, 2x */
         { 2, 0, 1, 1, 1, 0.2126, 0.0722, 64, 32, 64, 32 }, /* 444v, 2x, CPU-staged planes */
      };
      for (int c = 0; c < 4; c++) {
         struct mfws_vertex yv[4];
         const float wc[4] = { 1, 1, 1, 1 };
         const float u1 = yc[c].normalized ? 1.0f : (float)Y9_SW, v1 = yc[c].normalized ? 1.0f : (float)Y9_SH;
         rect(yv, (float)yc[c].x0, (float)yc[c].y0, (float)(yc[c].x0 + yc[c].w), (float)(yc[c].y0 + yc[c].h),
              0, 0, u1, v1, wc);
         memset(&d, 0, sizeof(d));
         d.dst = surf(y9_dst, Y9_W, Y9_H, Y9_W * 4, 4);
         d.op = MFWS_OP_IMG; d.in[0] = MFWS_IN_XRG; d.in[1] = MFWS_IN_WHT; d.blend = MFWS_BLEND_NONE;
         struct mf_bo *sb = y9_src[yc[c].src];
         d.tex[0] = surf(sb, Y9_SW, Y9_SH, 64, 1);
         d.tex[0].len = 8192;
         d.tex[0].fmt = MFWS_FMT_YCC_2P; d.tex[0].normalized = yc[c].normalized; d.tex[0].linear = yc[c].linear;
         d.tex[0].alpha_off = 2048; d.tex[0].alpha_pitch = 128;
         d.tex[0].c_width = (uint32_t)cdim[yc[c].src][0]; d.tex[0].c_height = (uint32_t)cdim[yc[c].src][1];
         if (yc[c].staged) {
            d.tex[0].handle = 0; d.tex[0].va = 0; d.tex[0].len = 64 * Y9_SH;
            d.tex[0].cpu = sb->map; d.tex[0].alpha_cpu = (const uint8_t *)sb->map + 2048; d.tex[0].alpha_off = 0;
         }
         mfws_ycc_matrix(d.tex[0].ycc, 0, yc[c].kr, yc[c].kb, yc[c].full);
         d.clip_x1 = Y9_W; d.clip_y1 = Y9_H;
         d.verts = yv; d.count = 4; d.strip = 1;
         y9_q += mfws_draw(conn, &d); if (getenv("FLUSH_EACH")) mfws_flush();
         struct rtex rt = { sb->map, Y9_SW, Y9_SH, 64, MFWS_FMT_YCC_2P, 0, yc[c].linear,
                            (const uint8_t *)sb->map + 2048, 128, d.tex[0].ycc, cdim[yc[c].src][0], cdim[yc[c].src][1] };
         for (int y = yc[c].y0; y < yc[c].y0 + yc[c].h; y++)
            for (int x = yc[c].x0; x < yc[c].x0 + yc[c].w; x++) {
               float sx = (x - yc[c].x0 + 0.5f) * (float)Y9_SW / (float)yc[c].w;
               float sy = (y - yc[c].y0 + 0.5f) * (float)Y9_SH / (float)yc[c].h;
               float o[4];
               ref_sample(&rt, sx, sy, o);
               ref_y9[y * Y9_W + x] = pack(o[0], o[1], o[2], 1.0f);
            }
      }
      /* x420 on independent luma/chroma pitches with low padding bits set.
       * Exercise centered chroma, both halfwords, and a misaligned CbCr plane. */
      {
         struct mfws_vertex quad[4];
         const float white[4] = {1,1,1,1};
         rect(quad, 96, 0, 128, 16, 0, 0, 1, 1, white);
         memset(&d, 0, sizeof(d));
         d.dst = surf(y9_dst, Y9_W, Y9_H, Y9_W*4, 4);
         d.op = MFWS_OP_IMG; d.in[0] = MFWS_IN_XRG; d.in[1] = MFWS_IN_WHT;
         d.clip_x1 = Y9_W; d.clip_y1 = Y9_H;
         d.verts = quad; d.count = 4; d.strip = 1;
         struct mfws_surface *t = &d.tex[0];
         *t = surf(y9_src[0], Y9_SW, Y9_SH, 64, 2);
         t->len = 8192; t->fmt = MFWS_FMT_X420; t->normalized = t->linear = 1;
         t->alpha_off = 2048; t->alpha_pitch = 128;
         t->c_width = Y9_SW/2; t->c_height = Y9_SH/2;
         mfws_ycc_matrix(t->ycc, 0, .2126, .0722, 0);
         if (!mfws_draw(conn, &d)) return 1;
         struct rtex rt = { y9_src[0]->map,Y9_SW,Y9_SH,64,MFWS_FMT_X420,0,1,
                            (const uint8_t *)y9_src[0]->map+2048,128,t->ycc,Y9_SW/2,Y9_SH/2 };
         for (int y=0;y<16;y++) for (int x=0;x<32;x++) {
            float o[4];
            ref_sample(&rt,x+.5f,y+.5f,o);
            ref_y9[y*Y9_W+x+96] = pack(o[0],o[1],o[2],1.0f);
         }
         t->alpha_off += 2;
         if (mfws_draw(conn, &d)) return 1;
      }
      /* must decline: a chroma plane at an odd offset (pairs would straddle words), one past the BO,
       * and a raw-texel pass (blur) on a 2-plane source */
      for (int k = 0; k < 3; k++) {
         struct mfws_vertex yv[4];
         const float wc[4] = { 1, 1, 1, 1 };
         rect(yv, 0, 0, 8, 8, 0, 0, 1, 1, wc);
         memset(&d, 0, sizeof(d));
         d.dst = surf(y9_dst, Y9_W, Y9_H, Y9_W * 4, 4);
         d.op = k == 2 ? MFWS_OP_BLUR : MFWS_OP_IMG; d.in[0] = k == 2 ? MFWS_IN_TEX : MFWS_IN_XRG; d.in[1] = MFWS_IN_WHT;
         if (k == 2) { d.blur_taps = 1; d.blur_w[0] = 1.0f; }
         d.tex[0] = surf(y9_src[0], Y9_SW, Y9_SH, 64, 1);
         d.tex[0].len = 8192;
         d.tex[0].fmt = MFWS_FMT_YCC_2P; d.tex[0].normalized = 1; d.tex[0].linear = 1;
         d.tex[0].alpha_off = k == 0 ? 2049 : k == 1 ? 8192 - 128 * 4 : 2048; d.tex[0].alpha_pitch = 128;
         d.tex[0].c_width = Y9_SW / 2; d.tex[0].c_height = Y9_SH / 2;
         mfws_ycc_matrix(d.tex[0].ycc, 0, 0.299, 0.114, 0);
         d.clip_x1 = Y9_W; d.clip_y1 = Y9_H;
         d.verts = yv; d.count = 4; d.strip = 1;
         y9_declined += !mfws_draw(conn, &d);
      }
   }
   printf("w9 ycc 2-plane: %d of 4 draws queued, %d of 3 bad draws (odd chroma offset, chroma past the BO, "
          "blur) declined\n", y9_q, y9_declined);
   if (y9_q != 4 || y9_declined != 3)
      g_fail++;
   mfws_submit_async();

   mfws_flush();
   printf("%s\n", mfws_stats());
   const int expect_sq = ncases + 2 + nxc + nxx + nw2 + nxf + 1 /* unbounded Bvcm */ + nw3 + 3 + nx2 + 4 + nx1 + 8 + 12;
   if (queued != 7 || squeued != expect_sq) {
      printf("FAIL only %d of 7 + %d of %d draws were taken by the GPU path\n", queued, squeued, expect_sq);
      g_fail++;
   }
   if (hw) {
      int sb = 0;
      for (int i = 0; i < ncases; i++)
         sb += compare_region(cases[i].name, fb, ref, W, cases[i].r.x0, cases[i].r.y0, cases[i].r.x1,
                              cases[i].r.y1, 2) > 0;
      sb += compare_region("rgba8 target", t2p, ref2, 64, 0, 0, 64, 64, 2) > 0;
      for (int i = 0; i < nxc; i++)
         sb += compare_region(xc[i].name, fb, ref, W, xc[i].r.x0, xc[i].r.y0, xc[i].r.x1, xc[i].r.y1, 2) > 0;
      for (int i = 0; i < nw2; i++)
         sb += compare_region(w2[i].name, t3p, ref3, 256, w2[i].r.x0, w2[i].r.y0, w2[i].r.x1, w2[i].r.y1, 2) > 0;
      for (int i = 0; i < nw3; i++) {
         if (i >= 6 && i < 9) continue; /* intermediate passes of chained DST */
         sb += compare_region(w3[i].name, t4p, ref4, 256, w3[i].r.x0, w3[i].r.y0, w3[i].r.x1, w3[i].r.y1, 2) > 0;
      }
      for (int i = 0; i < 3; i++)
         sb += compare_region(big_c[i].name, t4p, ref4, 256, big_c[i].r.x0, big_c[i].r.y0, big_c[i].r.x1,
                              big_c[i].r.y1, 2) > 0;
      {
         int n = 0, rb = 0;
         float g0[4] = { 0 }, w0[4] = { 0 };
         for (int p = 0; p < 64 * 64; p++) {
            const __fp16 *g = &sdf_p[p * 4], *w = &ref_sdf[p * 4];
            int bad = 0;
            for (int c = 0; c < 4; c++) {
               float dd = fabsf((float)g[c] - (float)w[c]);
               if (dd > (c == 0 ? 0.1f : 0.02f)) bad = 1;
            }
            n++;
            if (bad) {
               if (!rb) for (int c = 0; c < 4; c++) { g0[c] = (float)g[c]; w0[c] = (float)w[c]; }
               rb++;
            }
         }
         printf("  %-22s %5d of %5d wrong", "sdf_out+union f16", rb, n);
         if (rb)
            printf(" (first: got %.3f,%.3f,%.3f,%.3f want %.3f,%.3f,%.3f,%.3f)",
                   g0[0], g0[1], g0[2], g0[3], w0[0], w0[1], w0[2], w0[3]);
         printf("\n");
         sb += rb > 0;
      }
      for (int i = 0; i < 2; i++)
         sb += compare_region(sdf_c[i].name, t4p, ref4, 256, sdf_c[i].r.x0, sdf_c[i].r.y0, sdf_c[i].r.x1,
                              sdf_c[i].r.y1, i == 0 ? 4 : 2) > 0;
      for (int i = 0; i < nx2; i++) {
         int n = 0, rb = 0;
         uint32_t g0 = 0, w0 = 0;
         for (int y = x2[i].r.y0; y < x2[i].r.y1; y++)
            for (int x = x2[i].r.x0; x < x2[i].r.x1; x++) {
               uint32_t gw = xr2_c[y * 64 + x];
               uint8_t ga = xr2_a[y * 64 + x];
               uint32_t got = ga ? (((uint32_t)ga << 24) | ((uint32_t)xr10_u8(gw >> 20) << 16) |
                                    ((uint32_t)xr10_u8(gw >> 10) << 8) | (uint32_t)xr10_u8(gw)) : 0u;
               uint32_t want = ref_xr2_bgra[y * 64 + x];
               int bad = !close_px(got, want, 2);
               if (!ga && gw != ((384u << 20) | (384u << 10) | 384u)) bad = 1;
               if ((gw >> 30) != 0) bad = 1;
               n++;
               if (bad) {
                  if (!rb) { g0 = got; w0 = want; }
                  rb++;
               }
            }
         printf("  %-22s %5d of %5d wrong", x2[i].name, rb, n);
         if (rb)
            printf(" (first: got 0x%08x want 0x%08x)", g0, w0);
         printf("\n");
         sb += rb > 0;
      }
      for (int i = 0; i < nxx; i++) {
         /* compare the decoded 8-bit channels */
         int n = 0, rb = 0;
         uint32_t g0 = 0, w0 = 0;
         for (int y = xx[i].r.y0; y < xx[i].r.y1; y++)
            for (int x = xx[i].r.x0; x < xx[i].r.x1; x++) {
               const uint32_t g = xrp[y * 64 + x], w = refx[y * 64 + x];
               int bad = 0;
               for (int sh = 0; sh < 30; sh += 10) {
                  float dd = xr10_u8(g >> sh) - xr10_u8(w >> sh);
                  bad |= dd > 2 || dd < -2;
               }
               bad |= (g >> 30) != 0;
               n++;
               if (bad) {
                  if (!rb) { g0 = g; w0 = w; }
                  rb++;
               }
            }
         printf("  %-22s %5d of %5d wrong", xx[i].name, rb, n);
         if (rb)
            printf(" (first: got 0x%08x want 0x%08x)", g0, w0);
         printf("\n");
         sb += rb > 0;
      }
      for (int i = 0; i < nxf; i++) {
         int n = 0, rb = 0;
         float g0[4] = { 0 }, w0[4] = { 0 };
         for (int y = xf[i].r.y0; y < xf[i].r.y1; y++)
            for (int x = xf[i].r.x0; x < xf[i].r.x1; x++) {
               const __fp16 *g = &f16p[(y * 64 + x) * 4], *w = &reff[(y * 64 + x) * 4];
               int bad = 0;
               for (int c = 0; c < 4; c++) {
                  float dd = (float)g[c] - (float)w[c];
                  if (dd > 0.015f || dd < -0.015f) bad = 1;
               }
               n++;
               if (bad) {
                  if (!rb) for (int c = 0; c < 4; c++) { g0[c] = (float)g[c]; w0[c] = (float)w[c]; }
                  rb++;
               }
            }
         printf("  %-22s %5d of %5d wrong", xf[i].name, rb, n);
         if (rb)
            printf(" (first: got %.3f,%.3f,%.3f,%.3f want %.3f,%.3f,%.3f,%.3f)",
                   g0[0], g0[1], g0[2], g0[3], w0[0], w0[1], w0[2], w0[3]);
         printf("\n");
         sb += rb > 0;
      }
      for (int i = 0; i < nx1; i++) {
         int n = 0, rb = 0;
         uint32_t g0 = 0, w0 = 0;
         for (int y = x1c[i].r.y0; y < x1c[i].r.y1; y++)
            for (int x = x1c[i].r.x0; x < x1c[i].r.x1; x++) {
               uint32_t gw = xr1_c[y * 64 + x];
               uint32_t r8 = (uint32_t)xr10_u8(gw >> 20), g8 = (uint32_t)xr10_u8(gw >> 10), b8 = (uint32_t)xr10_u8(gw);
               uint32_t got = (gw == 0u || (r8 < 4u && g8 < 4u && b8 < 4u)) ? 0u : (0xff000000u | (r8 << 16) | (g8 << 8) | b8);
               uint32_t want = ref_xr1_bgra[y * 64 + x];
               int bad = !close_px(got, want, 2);
               if (want == 0u && gw != 0u) bad = 1;
               if ((gw >> 30) != 0) bad = 1;
               n++;
               if (bad) {
                  if (!rb) { g0 = gw; w0 = want; }
                  rb++;
               }
            }
         printf("  %-22s %5d of %5d wrong", x1c[i].name, rb, n);
         if (rb)
            printf(" (first: got 0x%08x want 0x%08x)", g0, w0);
         printf("\n");
         sb += rb > 0;
      }
      sb += compare_region("p5 clear+blit bgra", p5_bo[0]->map, ref_p5_0, 64, 0, 0, 64, 64, 1) > 0;
      sb += compare_region("p5 mip zero+mirror", p5_bo[1]->map, ref_p5_1, 64, 0, 0, 64, 64, 1) > 0;
      {
         const __fp16 *gp = p5_bo[2]->map;
         int n = 0, rb = 0;
         float g0[4] = { 0 }, w0[4] = { 0 };
         for (int p = 0; p < 64 * 64; p++) {
            int bad = 0;
            for (int c = 0; c < 4; c++) {
               float dd = fabsf((float)gp[p * 4 + c] - (float)ref_p5_2[p * 4 + c]);
               if (dd > 0.1f) bad = 1;
            }
            n++;
            if (bad) {
               if (!rb) for (int c = 0; c < 4; c++) { g0[c] = (float)gp[p * 4 + c]; w0[c] = (float)ref_p5_2[p * 4 + c]; }
               rb++;
            }
         }
         printf("  %-22s %5d of %5d wrong", "p5 clear+blit f16raw", rb, n);
         if (rb)
            printf(" (first: got %.3f,%.3f,%.3f,%.3f want %.3f,%.3f,%.3f,%.3f)",
                   g0[0], g0[1], g0[2], g0[3], w0[0], w0[1], w0[2], w0[3]);
         printf("\n");
         sb += rb > 0;
      }
      sb += compare_region("p5 cap async chain", p5_bo[3]->map, ref_p5_3, 64, 0, 0, 64, 64, 1) > 0;
      sb += compare_region("w6 glass_tex+bg", p6_bo[0]->map, ref_p6_0, 128, 0, 0, 64, 64, 2) > 0;
      sb += compare_region("w6 glass_tex not0", p6_bo[0]->map, ref_p6_0, 128, 64, 0, 128, 32, 2) > 0;
      sb += compare_region("w6 cap_xhu 2x flip", p6_bo[0]->map, ref_p6_0, 128, 64, 32, 128, 64, 2) > 0;
      sb += compare_region("w6 cap_ds 4-tap", p6_bo[1]->map, ref_p6_1, 128, 0, 0, 64, 64, 2) > 0;
      sb += compare_region("w6 cap_ds 16-tap", p6_bo[1]->map, ref_p6_1, 128, 64, 0, 128, 64, 2) > 0;
      {
         const __fp16 *gp = p6_bo[2]->map;
         for (int h = 0; h < 2; h++) {
            int n = 0, rb = 0;
            float g0[4] = { 0 }, w0[4] = { 0 };
            for (int py = 0; py < 64; py++)
               for (int px = h * 64; px < (h + 1) * 64; px++) {
                  int p = py * 128 + px;
                  int bad = 0;
                  for (int c = 0; c < 4; c++) {
                     float dd = fabsf((float)gp[p * 4 + c] - (float)ref_p6_2[p * 4 + c]);
                     if (dd > 0.02f) bad = 1;
                  }
                  n++;
                  if (bad) {
                     if (!rb) for (int c = 0; c < 4; c++) { g0[c] = (float)gp[p * 4 + c]; w0[c] = (float)ref_p6_2[p * 4 + c]; }
                     rb++;
                  }
               }
            printf("  %-22s %5d of %5d wrong", h == 0 ? "w6 cap_bsov f16" : "w6 cs_narrow3+sover", rb, n);
            if (rb)
               printf(" (first: got %.3f,%.3f,%.3f,%.3f want %.3f,%.3f,%.3f,%.3f)",
                      g0[0], g0[1], g0[2], g0[3], w0[0], w0[1], w0[2], w0[3]);
            printf("\n");
            sb += rb > 0;
         }
      }
      sb += compare_region("w6 cs_blur copy", p6_bo[3]->map, ref_p6_3, 128, 0, 0, 64, 32, 2) > 0;
      sb += compare_region("w6 cs_ds3", p6_bo[3]->map, ref_p6_3, 128, 64, 0, 128, 32, 2) > 0;
      sb += compare_region("w6 cs_ds4", p6_bo[3]->map, ref_p6_3, 128, 0, 32, 64, 64, 2) > 0;
      sb += compare_region("w6 cs_ds8", p6_bo[3]->map, ref_p6_3, 128, 64, 32, 128, 64, 2) > 0;
      sb += compare_region("w8 ycc 2vuy 709 2x lin", y8_dst->map, ref_y8, Y8_W, 0, 0, 64, 32, 2) > 0;
      sb += compare_region("w8 ycc yuvs 601 1:1 nn", y8_dst->map, ref_y8, Y8_W, 64, 0, 96, 16, 2) > 0;
      sb += compare_region("w8 ycc yuvf full 2x", y8_dst->map, ref_y8, Y8_W, 0, 32, 64, 64, 2) > 0;
      sb += compare_region("w8 gbgr422 raw 2x", y8_dst->map, ref_y8, Y8_W, 64, 32, 128, 64, 2) > 0;
      sb += compare_region("x420 709 10-bit", y9_dst->map, ref_y9, Y9_W, 96, 0, 128, 16, 2) > 0;
      sb += compare_region("w9 420v 709 2x lin", y9_dst->map, ref_y9, Y9_W, 0, 0, 64, 32, 2) > 0;
      sb += compare_region("w9 420f 601 1:1 nn", y9_dst->map, ref_y9, Y9_W, 64, 0, 96, 16, 2) > 0;
      sb += compare_region("w9 422v 601 2x lin", y9_dst->map, ref_y9, Y9_W, 0, 32, 64, 64, 2) > 0;
      sb += compare_region("w9 444v 709 2x staged", y9_dst->map, ref_y9, Y9_W, 64, 32, 128, 64, 2) > 0;
      if (sb)
         g_fail++;
   }
   if (!hw) {
      printf("offline: %u CL submit(s) encoded\n", off.cl_count);
      if (off.cl_count < 20 || off.cl_count > 36) {
         printf("FAIL expected batched jobs across Wave 1-6 targets\n");
         g_fail++;
      }
      test_clearfold_synctrack(conn, &off);
      test_mip_levels(conn, &off);
      test_scanout_copy(conn, &off);
      if (argc == 3) {
         struct mf_perf_counters c;
         mf_perf_take_reset(&c);
         printf("compositor shaders built %u, stored %u, read from disk %u\n", c.builds, c.stored, c.disk_hits);
         if (!strcmp(argv[1], "--cold")) {
            if (!c.builds || c.builds != c.stored || c.disk_hits) g_fail++;
         } else if (!strcmp(argv[1], "--warm")) {
            if (c.builds || c.stored || !c.disk_hits) g_fail++;
         } else return 2;
      }
      if (short_draws(conn, 0)) return 1;
      if (large_uploads(conn, &off)) return 1;
      printf(g_fail ? "FAILED\n" : "PASSED (offline: compile + encode)\n");
      return g_fail ? 1 : 0;
   }
   static const int regions[7][4] = { { 16, 16, 116, 66 }, { 100, 40, 180, 100 }, { 300, 20, 364, 84 },
                                      { 400, 20, 464, 84 }, { 20, 200, 84, 264 }, { 120, 200, 184, 264 },
                                      { 220, 200, 284, 264 } };
   for (int r = 0; r < 7; r++) {
      int n = 0, rb = 0;
      uint32_t g0 = 0, w0 = 0;
      for (int y = regions[r][1]; y < regions[r][3]; y++)
         for (int x = regions[r][0]; x < regions[r][2]; x++) {
            n++;
            if (!close_px(fb[y * W + x], ref[y * W + x], 2)) {
               if (!rb) { g0 = fb[y * W + x]; w0 = ref[y * W + x]; }
               rb++;
            }
         }
      printf("  draw %d: %d of %d wrong%s", r + 1, rb, n, rb ? "" : "\n");
      if (rb)
         printf(" (first: got 0x%08x want 0x%08x)\n", g0, w0);
   }
   int bad = 0;
   for (int y = 0; y < H; y++)
      for (int x = 0; x < W; x++) {
         uint32_t got = fb[y * W + x], want = ref[y * W + x];
         if (!close_px(got, want, 2)) {
            if (bad < 12)
               printf("  mismatch (%d,%d): got 0x%08x want 0x%08x\n", x, y, got, want);
            bad++;
         }
      }
   printf("%s: %d of %d pixels differ by more than 2\n", bad ? "FAIL" : "PASS", bad, W * H);
   FILE *f = fopen("mfws-test.bgra", "wb");
   if (f) {
      fwrite(fb, 4, W * H, f);
      fclose(f);
   }
   return (bad || g_fail) ? 1 : 0;
}

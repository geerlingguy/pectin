/* mfv3d_job.c - render pass encoder for V3D 7.1: binning control list (BCL),
 * rendering control list (RCL), the generic per-tile list, shader state
 * records, uniform streams and texture/sampler state.
 *
 * The packet sequences follow Mesa (MIT): src/gallium/drivers/v3d/v3dx_rcl.c,
 * v3dx_draw.c, v3dx_job.c and src/broadcom/vulkan/v3dvx_cmd_buffer.c, with
 * the V3D 7.1 branches only. One color render target, no depth, no MSAA in
 * stage 1. */
#include "mfv3d_cl.h"
#include "grid.h"

#include <math.h>
#include <stdlib.h>

#include "broadcom/common/v3d_csd.h"
#include "broadcom/common/v3d_device_info.h"
#include "broadcom/common/v3d_tfu.h"
#include "broadcom/common/v3d_tiling.h"
#include "broadcom/common/v3d_util.h"
#include "broadcom/compiler/v3d_compiler.h"

#define DIV_ROUND_UP_U(a, b) (((a) + (b) - 1) / (b))
#define ALIGN_U(a, b) (((a) + (b) - 1) / (b) * (b))

/* ------------------------------------------------------------------------ */
/* CL helpers                                                                */
/* ------------------------------------------------------------------------ */

static uint8_t g_scratch[4096];

uint8_t *
mf_cl_reserve(struct mf_cl *cl, uint32_t bytes)
{
   if (mf_cl_offset(cl) + bytes > cl->size || bytes > sizeof(g_scratch)) {
      if (cl->job)
         cl->job->failed = true;
      return g_scratch;
   }
   uint8_t *p = cl->next;
   cl->next += bytes;
   return p;
}

void
mf_job_add_bo(struct mf_job *job, struct mf_bo *bo)
{
   for (uint32_t i = 0; i < job->bo_count; i++)
      if (job->bos[i] == bo || (bo->handle && job->bos[i]->handle == bo->handle))
         return;
   if (job->bo_count >= MF_MAX_JOB_BOS) {
      job->failed = true;
      return;
   }
   job->bos[job->bo_count++] = bo;
}

static void
cl_init(struct mf_cl *cl, struct mf_job *job, struct mf_bo *bo, uint32_t readahead)
{
   cl->job = job;
   cl->bo = bo;
   cl->base = cl->next = bo->map;
   /* The CLE prefetches 'cle_readahead' bytes past what it executes; keep
    * them inside the BO (Mesa: v3d_device_info.cle_readahead). */
   cl->size = bo->size > readahead ? bo->size - readahead : 0;
   mf_job_add_bo(job, bo);
}

/* ------------------------------------------------------------------------ */
/* Surfaces                                                                  */
/* ------------------------------------------------------------------------ */

/* From v3dv_limits.h: tunables shared by all V3D implementations. */
#define V3D_UIFCFG_BANKS 8
#define V3D_UIFCFG_PAGE_SIZE 4096
#define V3D_PAGE_CACHE_SIZE (V3D_UIFCFG_PAGE_SIZE * V3D_UIFCFG_BANKS)
#define V3D_UBLOCK_SIZE 64
#define V3D_UIFBLOCK_SIZE (4 * V3D_UBLOCK_SIZE)
#define V3D_UIFBLOCK_ROW_SIZE (4 * V3D_UIFBLOCK_SIZE)
#define PAGE_UB_ROWS (V3D_UIFCFG_PAGE_SIZE / V3D_UIFBLOCK_ROW_SIZE)
#define PAGE_UB_ROWS_TIMES_1_5 ((PAGE_UB_ROWS * 3) >> 1)
#define PAGE_CACHE_UB_ROWS (V3D_PAGE_CACHE_SIZE / V3D_UIFBLOCK_ROW_SIZE)
#define PAGE_CACHE_MINUS_1_5_UB_ROWS (PAGE_CACHE_UB_ROWS - PAGE_UB_ROWS_TIMES_1_5)

/* v3dv_image.c: v3d_get_ub_pad() */
static uint32_t
uif_ub_pad(uint32_t height_px, uint32_t uif_block_h)
{
   uint32_t height_ub = height_px / uif_block_h;
   uint32_t off = height_ub % PAGE_CACHE_UB_ROWS;
   if (off == 0)
      return 0;
   if (off < PAGE_UB_ROWS_TIMES_1_5)
      return height_ub < PAGE_CACHE_UB_ROWS ? 0 : PAGE_UB_ROWS_TIMES_1_5 - off;
   if (off > PAGE_CACHE_MINUS_1_5_UB_ROWS)
      return PAGE_CACHE_UB_ROWS - off;
   return 0;
}

/* V3D keeps RGBA in the tile buffer. Both texture sampling and tile
 * transfers exchange red and blue at the memory boundary. */
static bool
swap_rb(enum mf_format f)
{
   return f == MF_FORMAT_BGRA8_UNORM || f == MF_FORMAT_BGRA8_SRGB || f == MF_FORMAT_BGR10A2_UNORM;
}

static bool
is_astc(enum mf_format fmt)
{
   return fmt >= MF_FORMAT_ASTC_4X4 && fmt <= MF_FORMAT_ASTC_12X12_SRGB;
}

static uint32_t
format_cpp(enum mf_format fmt)
{
   switch (fmt) {
   case MF_FORMAT_R8_UINT:
   case MF_FORMAT_S8:
   case MF_FORMAT_R8_UNORM:  return 1;
   case MF_FORMAT_D16:
   case MF_FORMAT_R16F:
   case MF_FORMAT_RG8_UNORM: return 2;
   case MF_FORMAT_RGBA16F:
   case MF_FORMAT_RG32F:     return 8;
   case MF_FORMAT_ASTC_4X4 ... MF_FORMAT_ASTC_12X12_SRGB:
   case MF_FORMAT_RGBA32F:   return 16;
   default:                  return 4;
   }
}

uint32_t
mf_format_cpp(enum mf_format fmt)
{
   return format_cpp(fmt);
}

/* Tile-buffer representation of a colour format (v3dvx_formats.c
 * get_internal_type_bpp_for_output_format): internal type, bpp class and
 * size in bytes. sRGB and 10-bit formats live at 16F in the tile buffer. */
static void
rt_internal(enum mf_format f, uint32_t *type, uint32_t *bpp, uint32_t *bytes)
{
   switch (f) {
   case MF_FORMAT_RGBA16F:
   case MF_FORMAT_BGR10A2_UNORM:
   case MF_FORMAT_RGB10A2_UNORM:
   case MF_FORMAT_RG11B10F:
   case MF_FORMAT_RGBA8_SRGB:
   case MF_FORMAT_BGRA8_SRGB:
      *type = V3D_INTERNAL_TYPE_16F; *bpp = V3D_INTERNAL_BPP_64; *bytes = 8; return;
   case MF_FORMAT_RG16F:
   case MF_FORMAT_R16F:
      *type = V3D_INTERNAL_TYPE_16F; *bpp = V3D_INTERNAL_BPP_32; *bytes = 4; return;
   case MF_FORMAT_RGBA32F:
      *type = V3D_INTERNAL_TYPE_32F; *bpp = V3D_INTERNAL_BPP_128; *bytes = 16; return;
   case MF_FORMAT_RG32F:
      *type = V3D_INTERNAL_TYPE_32F; *bpp = V3D_INTERNAL_BPP_64; *bytes = 8; return;
   case MF_FORMAT_R32F:
      *type = V3D_INTERNAL_TYPE_32F; *bpp = V3D_INTERNAL_BPP_32; *bytes = 4; return;
   case MF_FORMAT_RG16_UINT:
      *type = V3D_INTERNAL_TYPE_16UI; *bpp = V3D_INTERNAL_BPP_32; *bytes = 4; return;
   case MF_FORMAT_BGR10_XR:
   case MF_FORMAT_R32_UINT:
      *type = V3D_INTERNAL_TYPE_32UI; *bpp = V3D_INTERNAL_BPP_32; *bytes = 4; return;
   case MF_FORMAT_R8_UINT:
      *type = V3D_INTERNAL_TYPE_8UI; *bpp = V3D_INTERNAL_BPP_32; *bytes = 4; return;
   default:
      *type = V3D_INTERNAL_TYPE_8; *bpp = V3D_INTERNAL_BPP_32; *bytes = 4; return;
   }
}

/* the tile buffer resolves (DECIMATE_MODE_4X, the average of the samples) 8-bit and 16-bit float
 * formats only (v3dvx_formats.c format_supports_tlb_resolve: internal types 8 and 16F) */
bool
mf_format_tlb_resolvable(enum mf_format f)
{
   uint32_t type, bpp, bytes;
   rt_internal(f, &type, &bpp, &bytes);
   return type == V3D_INTERNAL_TYPE_8 || type == V3D_INTERNAL_TYPE_16F;
}

static uint16_t
f32_to_f16(float f)
{
   uint32_t x;
   memcpy(&x, &f, 4);
   const uint32_t sign = (x >> 16) & 0x8000u;
   int32_t e = (int32_t)((x >> 23) & 0xff) - 127 + 15;
   uint32_t m = x & 0x7fffffu;
   if (((x >> 23) & 0xff) == 0xff)
      return (uint16_t)(sign | 0x7c00u | (m ? 0x200u : 0));
   if (e >= 31)
      return (uint16_t)(sign | 0x7c00u);
   if (e <= 0) {
      if (e < -10)
         return (uint16_t)sign;
      m |= 0x800000u;
      const uint32_t shift = (uint32_t)(14 - e);
      uint32_t h = m >> shift;
      const uint32_t rem = m & ((1u << shift) - 1), half = 1u << (shift - 1);
      if (rem > half || (rem == half && (h & 1)))
         h++;
      return (uint16_t)(sign | h);
   }
   uint32_t h = ((uint32_t)e << 10) | (m >> 13);
   const uint32_t rem = m & 0x1fffu;
   if (rem > 0x1000u || (rem == 0x1000u && (h & 1)))
      h++;
   return (uint16_t)(sign | h);
}

/* Round the scaled value once. A float32 intermediate can turn 0.3f × 255 into a tie. */
static uint32_t
unorm8_clear(float v)
{
   return (uint32_t)floor((double)v * 255.0 + 0.5);
}

/* Clear colour words as the tile buffer holds them (v3dvx_device.c
 * get_hw_clear_color). BGRA targets are swapped by the load/store
 * packets, so the tile buffer is RGBA for them too. */
static void
rt_clear_words(enum mf_format f, const float c[4], uint32_t w[4])
{
   uint32_t type, bpp, bytes;
   rt_internal(f, &type, &bpp, &bytes);
   memset(w, 0, 4 * sizeof(uint32_t));
   if (f == MF_FORMAT_BGR10_XR) {
      /* A clear uses round-half-up and has no alpha. Keep the 30-bit word
       * integral throughout, as a float cannot carry every packed value. */
      for (unsigned i = 0; i < 3; i++) {
         const double code = (double)c[i] * 510.0 + 384.0;
         const uint32_t v = !(code > 0) ? 0 : code >= 1023 ? 1023 : (uint32_t)(code + 0.5);
         w[0] |= v << (20 - i * 10);
      }
      return;
   }
   switch (type) {
   case V3D_INTERNAL_TYPE_16F:
      w[0] = f32_to_f16(c[0]) | (uint32_t)f32_to_f16(c[1]) << 16;
      w[1] = f32_to_f16(c[2]) | (uint32_t)f32_to_f16(c[3]) << 16;
      break;
   case V3D_INTERNAL_TYPE_32F:
      memcpy(w, c, bytes);
      break;
   case V3D_INTERNAL_TYPE_16UI:
      for (int i = 0; i < 2; i++) {
         uint32_t v = !(c[i] > 0) ? 0u : c[i] >= 65535 ? 65535u : (uint32_t)c[i];
         w[0] |= v << (16 * i);
      }
      break;
   case V3D_INTERNAL_TYPE_32UI:
   case V3D_INTERNAL_TYPE_8UI:
      for (int i = 0; i < 4; i++)
         w[i] = (uint32_t)c[i];
      if (type == V3D_INTERNAL_TYPE_8UI)
         w[0] = (w[0] & 0xff) | (w[1] & 0xff) << 8 | (w[2] & 0xff) << 16 | (w[3] & 0xff) << 24;
      break;
   default:
      for (int i = 0; i < 4; i++) {
         const float v = c[i] < 0.0f ? 0.0f : (c[i] > 1.0f ? 1.0f : c[i]);
         w[0] |= unorm8_clear(v) << (8 * i);
      }
      break;
   }
}

/* The TMU addresses texels. The TFU and the tiled image layout address
 * whole blocks, including the last partial block of each mip. */
void
mf_format_block(enum mf_format fmt, uint32_t *width, uint32_t *height)
{
   static const uint8_t astc[][2] = {
      { 4, 4 }, { 5, 4 }, { 5, 5 }, { 6, 5 }, { 6, 6 }, { 8, 5 }, { 8, 6 },
      { 8, 8 }, { 10, 5 }, { 10, 6 }, { 10, 8 }, { 10, 10 }, { 12, 10 }, { 12, 12 },
   };
   *width = *height = 1;
   if (is_astc(fmt)) {
      const uint8_t *block = astc[(fmt - MF_FORMAT_ASTC_4X4) % 14];
      *width = block[0];
      *height = block[1];
   }
}

static void
storage_extent(uint32_t *width, uint32_t *height, enum mf_format fmt)
{
   uint32_t bw, bh;
   mf_format_block(fmt, &bw, &bh);
   *width = DIV_ROUND_UP(*width, bw);
   *height = DIV_ROUND_UP(*height, bh);
}

static void
uif_layout(uint32_t width, uint32_t height, enum mf_format fmt, uint32_t *stride, uint32_t *padded_h,
               uint32_t *ub_pad, bool *xor_mode)
{
   const uint32_t cpp = format_cpp(fmt);
   storage_extent(&width, &height, fmt);
   const uint32_t uif_block_w = v3d_utile_width(cpp) * 2;
   const uint32_t uif_block_h = v3d_utile_height(cpp) * 2;
   uint32_t w = ALIGN_U(width, 4 * uif_block_w);
   uint32_t h = ALIGN_U(height, uif_block_h);
   uint32_t pad = uif_ub_pad(h, uif_block_h);
   h += pad * uif_block_h;
   *stride = w * cpp;
   *padded_h = h;
   *ub_pad = pad;
   *xor_mode = ((h / uif_block_h) % (V3D_PAGE_CACHE_SIZE / V3D_UIFBLOCK_ROW_SIZE)) == 0;
}

uint32_t
mf_surface_uif_size_fmt(uint32_t width, uint32_t height, enum mf_format fmt)
{
   uint32_t stride, ph, pad;
   bool x;
   uif_layout(width, height, fmt, &stride, &ph, &pad, &x);
   return stride * ph;
}

uint32_t
mf_surface_uif_size(uint32_t width, uint32_t height)
{
   return mf_surface_uif_size_fmt(width, height, MF_FORMAT_RGBA8_UNORM);
}

void
mf_surface_init_uif(struct mf_surface *s, struct mf_bo *bo, uint32_t offset,
                    uint32_t width, uint32_t height, enum mf_format fmt)
{
   uint32_t stride, ph, pad;
   bool x;
   const uint32_t cpp = format_cpp(fmt);
   uif_layout(width, height, fmt, &stride, &ph, &pad, &x);
   memset(s, 0, sizeof(*s));
   s->bo = bo;
   s->offset = offset;
   s->width = width;
   s->height = height;
   s->stride = stride;
   s->padded_height_ub = ph / (v3d_utile_height(cpp) * 2);
   s->tiling = x ? MF_TILING_UIF_XOR : MF_TILING_UIF_NO_XOR;
   s->format = fmt;
}

void
mf_surface_init_raster(struct mf_surface *s, struct mf_bo *bo, uint32_t offset,
                       uint32_t width, uint32_t height, uint32_t stride, enum mf_format fmt)
{
   memset(s, 0, sizeof(*s));
   s->bo = bo;
   s->offset = offset;
   s->width = width;
   s->height = height;
   s->stride = stride;
   s->tiling = MF_TILING_RASTER;
   s->format = fmt;
}

static uint32_t
mem_format(enum mf_tiling t)
{
   switch (t) {
   case MF_TILING_UIF_NO_XOR: return V3D_MEMORY_FORMAT_UIF_NO_XOR;
   case MF_TILING_UIF_XOR:    return V3D_MEMORY_FORMAT_UIF_XOR;
   default:                   return V3D_MEMORY_FORMAT_RASTER;
   }
}

static enum v3d_tiling_mode
mesa_tiling(enum mf_tiling t)
{
   switch (t) {
   case MF_TILING_UIF_NO_XOR: return V3D_TILING_UIF_NO_XOR;
   case MF_TILING_UIF_XOR:    return V3D_TILING_UIF_XOR;
   case MF_TILING_LINEARTILE: return V3D_TILING_LINEARTILE;
   case MF_TILING_UBLINEAR_1: return V3D_TILING_UBLINEAR_1_COLUMN;
   case MF_TILING_UBLINEAR_2: return V3D_TILING_UBLINEAR_2_COLUMN;
   default:                   return V3D_TILING_RASTER;
   }
}

static uint32_t
minify(uint32_t v, uint32_t level)
{
   v >>= level;
   return v ? v : 1;
}

static uint32_t
next_pot(uint32_t v)
{
   uint32_t p = 1;
   while (p < v)
      p <<= 1;
   return p;
}

/* v3dv_image.c: v3d_setup_plane_slices() for a 2D, single-sample, single-layer tiled
 * image, then the 4096-byte alignment of level 0. */
bool
mf_miptree_layout(struct mf_miptree *mt, uint32_t width, uint32_t height, enum mf_format fmt, uint32_t levels)
{
   memset(mt, 0, sizeof(*mt));
   if (!width || !height || !levels || levels > MF_MAX_LEVELS)
      return false;
   const uint32_t cpp = format_cpp(fmt);
   const uint32_t utile_w = v3d_utile_width(cpp), utile_h = v3d_utile_height(cpp);
   const uint32_t uif_block_w = utile_w * 2, uif_block_h = utile_h * 2;
   /* Round level 1 up to a power of two in blocks, then minify in texels. */
   uint32_t block_w, block_h, pot_width = minify(width, 1), pot_height = minify(height, 1);
   mf_format_block(fmt, &block_w, &block_h);
   storage_extent(&pot_width, &pot_height, fmt);
   pot_width = 2 * block_w * next_pot(pot_width);
   pot_height = 2 * block_h * next_pot(pot_height);
   uint32_t offset = 0;
   mt->levels = levels;
   for (int i = (int)levels - 1; i >= 0; i--) {
      uint32_t lw, lh;
      mt->slice[i].width = minify(width, (uint32_t)i);
      mt->slice[i].height = minify(height, (uint32_t)i);
      if (i < 2) {
         lw = mt->slice[i].width;
         lh = mt->slice[i].height;
      } else {
         lw = minify(pot_width, (uint32_t)i);
         lh = minify(pot_height, (uint32_t)i);
      }
      storage_extent(&lw, &lh, fmt);
      enum mf_tiling t;
      if (lw <= utile_w || lh <= utile_h) {
         t = MF_TILING_LINEARTILE;
         lw = ALIGN_U(lw, utile_w);
         lh = ALIGN_U(lh, utile_h);
      } else if (lw <= uif_block_w) {
         t = MF_TILING_UBLINEAR_1;
         lw = ALIGN_U(lw, uif_block_w);
         lh = ALIGN_U(lh, uif_block_h);
      } else if (lw <= 2 * uif_block_w) {
         t = MF_TILING_UBLINEAR_2;
         lw = ALIGN_U(lw, 2 * uif_block_w);
         lh = ALIGN_U(lh, uif_block_h);
      } else {
         lw = ALIGN_U(lw, 4 * uif_block_w);
         lh = ALIGN_U(lh, uif_block_h);
         lh += uif_ub_pad(lh, uif_block_h) * uif_block_h;
         t = ((lh / uif_block_h) % (V3D_PAGE_CACHE_SIZE / V3D_UIFBLOCK_ROW_SIZE)) == 0 ? MF_TILING_UIF_XOR
                                                                                     : MF_TILING_UIF_NO_XOR;
      }
      mt->slice[i].tiling = t;
      mt->slice[i].offset = offset;
      mt->slice[i].stride = lw * cpp;
      mt->slice[i].padded_height = lh;
      uint32_t size = lh * lw * cpp;
      /* the HW aligns level 1's base to a page if level 1 or below could be UIF XOR */
      if (i == 1 && lw > 4 * uif_block_w && lh > PAGE_CACHE_MINUS_1_5_UB_ROWS * uif_block_h)
         size = ALIGN_U(size, V3D_UIFCFG_PAGE_SIZE);
      offset += size;
   }
   const uint32_t shift = ALIGN_U(mt->slice[0].offset, 4096u) - mt->slice[0].offset;
   for (uint32_t i = 0; i < levels; i++)
      mt->slice[i].offset += shift;
   mt->size = offset + shift;
   return true;
}

void
mf_surface_init_miptree_level(struct mf_surface *s, struct mf_bo *bo, uint32_t base,
                              const struct mf_miptree *mt, uint32_t level, enum mf_format fmt)
{
   const uint32_t cpp = format_cpp(fmt);
   memset(s, 0, sizeof(*s));
   s->bo = bo;
   s->offset = base + mt->slice[level].offset;
   s->width = mt->slice[level].width;
   s->height = mt->slice[level].height;
   s->stride = mt->slice[level].stride;
   s->tiling = mt->slice[level].tiling;
   if (s->tiling == MF_TILING_UIF_NO_XOR || s->tiling == MF_TILING_UIF_XOR)
      s->padded_height_ub = mt->slice[level].padded_height / (v3d_utile_height(cpp) * 2);
   s->format = fmt;
   s->levels = level == 0 ? mt->levels : 1;
}

static uint32_t
surface_ub_pad(const struct mf_surface *s)
{
   uint32_t stride, ph, pad;
   bool x;
   uif_layout(s->width, s->height, s->format, &stride, &ph, &pad, &x);
   return pad;
}

bool
mf_tfu_raster_to_uif(struct mf_device *dev, const struct mf_surface *src,
                     const struct mf_surface *dst, struct mf_submit_tfu *tfu)
{
   (void)dev;
   if (src->tiling != MF_TILING_RASTER || dst->tiling == MF_TILING_RASTER ||
       src->width != dst->width || src->height != dst->height)
      return false;
   /* the TFU copies texels: any format of the same size (v3dv_get_compatible_tfu_format) */
   const uint32_t cpp = format_cpp(src->format);
   uint32_t otype;
   switch (cpp) {
   case 1:  otype = TEXTURE_DATA_FORMAT_R8; break;
   case 2:  otype = TEXTURE_DATA_FORMAT_R16F; break;
   case 4:  otype = TEXTURE_DATA_FORMAT_RGBA8; break;
   case 8:  otype = TEXTURE_DATA_FORMAT_RGBA16F; break;
   case 16: otype = TEXTURE_DATA_FORMAT_RGBA32F; break;
   default: return false;
   }
   if (format_cpp(dst->format) != cpp || src->stride % cpp)
      return false;
   memset(tfu, 0, sizeof(*tfu));
   /* v3dvx_meta_common.c: v3dX(meta_emit_tfu_job), V3D 7.1 branch */
   uint32_t blocks_w = dst->width, blocks_h = dst->height;
   storage_extent(&blocks_w, &blocks_h, dst->format);
   tfu->ios = (blocks_h << 16) | blocks_w;
   tfu->bo_handles[0] = dst->bo->handle;
   tfu->bo_handles[1] = src->bo != dst->bo ? src->bo->handle : 0;
   if (dst->bo->no_sync) {
      tfu->bo_pre_nosync_mask |= (1u << 0);
      tfu->bo_post_nosync_mask |= (1u << 0);
   } else if (dst->bo->no_post_sync) {
      tfu->bo_post_nosync_mask |= (1u << 0);
   }
   if (src->bo != dst->bo) {
      if (src->bo->no_sync)
         tfu->bo_pre_nosync_mask |= (1u << 1);
      /* TFU only reads src->bo: never needs post-sync. */
      tfu->bo_post_nosync_mask |= (1u << 1);
   }
   {
      uint64_t sb = 0, skb = 0;
      const uint64_t dsz = (dst->bo->size && dst->bo->size != ~0u) ? (uint64_t)dst->bo->size : 0;
      const uint64_t ssz = (src->bo->size && src->bo->size != ~0u) ? (uint64_t)src->bo->size : 0;
      if (dst->bo->map || dst->bo->client_mapped) {
         if (tfu->bo_pre_nosync_mask & (1u << 0)) skb += dsz; else sb += dsz;
         if (tfu->bo_post_nosync_mask & (1u << 0)) skb += dsz; else sb += dsz;
      }
      if (src->bo != dst->bo && (src->bo->map || src->bo->client_mapped)) {
         if (tfu->bo_pre_nosync_mask & (1u << 1)) skb += ssz; else sb += ssz;
         skb += ssz;
      }
      if (sb || skb)
         mf_perf_record_sync(0, sb, skb, 0, 0);
   }
   tfu->iia = src->bo->offset + src->offset;
   tfu->icfg = (V3D71_TFU_ICFG_FORMAT_RASTER << V3D71_TFU_ICFG_IFORMAT_SHIFT) |
               (otype << V3D71_TFU_ICFG_OTYPE_SHIFT);
   tfu->ioa = dst->bo->offset + dst->offset;
   tfu->v71_ioc = (uint32_t)(V3D71_TFU_IOC_FORMAT_LINEARTILE +
                             (mesa_tiling(dst->tiling) - V3D_TILING_LINEARTILE))
                  << V3D71_TFU_IOC_FORMAT_SHIFT;
   /* padded height in UIF blocks */
   tfu->v71_ioc |= dst->padded_height_ub << V3D71_TFU_IOC_STRIDE_SHIFT;
   tfu->iis = src->stride / cpp;
   return true;
}

/* ------------------------------------------------------------------------ */
/* Job begin: BCL prolog                                                     */
/* ------------------------------------------------------------------------ */

static bool job_begin_cfg(struct mf_device *dev, struct mf_job *job, struct mf_job_pool *job_pool_arg,
                          const struct mf_surface *color, const struct mf_surface *color1,
                          const struct mf_surface *zs_only, enum mf_load_action load,
                          const float clear_color[4], const uint32_t *tile_cfg, uint32_t layers);

static bool
job_begin(struct mf_device *dev, struct mf_job *job, struct mf_job_pool *job_pool_arg,
          const struct mf_surface *color, const struct mf_surface *color1,
          const struct mf_surface *zs_only, enum mf_load_action load,
          const float clear_color[4])
{
   return job_begin_cfg(dev, job, job_pool_arg, color, color1, zs_only, load, clear_color, NULL, 1);
}

bool
mf_job_begin(struct mf_device *dev, struct mf_job *job, const struct mf_surface *color,
             enum mf_load_action load, const float clear_color[4])
{
   return job_begin(dev, job, NULL, color, NULL, NULL, load, clear_color);
}

bool
mf_job_begin_pooled(struct mf_device *dev, struct mf_job *job, struct mf_job_pool *pool,
                    const struct mf_surface *color, enum mf_load_action load,
                    const float clear_color[4])
{
   return job_begin(dev, job, pool, color, NULL, NULL, load, clear_color);
}

bool
mf_job_begin_pooled_mrt(struct mf_device *dev, struct mf_job *job, struct mf_job_pool *pool,
                        const struct mf_surface *color0, const struct mf_surface *color1,
                        enum mf_load_action load, const float clear_color[4])
{
   return job_begin(dev, job, pool, color0, color1, NULL, load, clear_color);
}

bool
mf_job_begin_depth_only(struct mf_device *dev, struct mf_job *job, struct mf_job_pool *pool,
                        const struct mf_surface *zs, enum mf_load_action zs_load,
                        bool zs_store, float clear_depth, uint8_t clear_stencil)
{
   if (!zs)
      return false;
   if (!job_begin(dev, job, pool, NULL, NULL, zs, MF_LOAD_DONT_CARE, NULL))
      return false;
   mf_job_set_zs(job, zs, zs->format, zs_load, zs_store, clear_depth, clear_stencil);
   return !job->failed;
}

bool
mf_job_begin_targets(struct mf_device *dev, struct mf_job *job, struct mf_job_pool *pool,
                     const struct mf_rt_target *rts, uint32_t nrt, uint32_t width, uint32_t height,
                     uint32_t samples)
{
   return mf_job_begin_targets_layers(dev, job, pool, rts, nrt, width, height, samples, 1);
}

bool
mf_job_begin_targets_layers(struct mf_device *dev, struct mf_job *job, struct mf_job_pool *pool,
                            const struct mf_rt_target *rts, uint32_t nrt, uint32_t width, uint32_t height,
                            uint32_t samples, uint32_t layers)
{
   if (nrt > MF_MAX_RTS || !width || !height || (samples != 1 && samples != 4))
      return false;
   if (!layers)
      layers = 1;
   if (layers > MF_MAX_LAYERS || (layers > 1 && samples != 1))
      return false;
   const bool msaa = samples == 4;
   /* a dimensions-only surface for the common set-up; targets come after */
   struct mf_surface dim;
   memset(&dim, 0, sizeof(dim));
   dim.width = width;
   dim.height = height;
   dim.format = MF_FORMAT_RGBA8_UNORM;
   uint32_t max_bpp = V3D_INTERNAL_BPP_32, total = 0, used = 0;
   for (uint32_t i = 0; i < nrt; i++) {
      if (!rts[i].surf.bo)
         continue;
      uint32_t type, bpp, bytes;
      rt_internal(rts[i].surf.format, &type, &bpp, &bytes);
      if (bpp > max_bpp)
         max_bpp = bpp;
      total += bytes;
      used = i + 1;
   }
   /* 4x: the tile buffer holds four samples per pixel - smaller tiles (v3d_choose_tile_size) */
   const uint32_t tile_cfg[4] = { used ? used : 1, max_bpp, total ? total : 4, msaa };
   if (!job_begin_cfg(dev, job, pool, NULL, NULL, &dim, MF_LOAD_DONT_CARE, NULL, tile_cfg, layers))
      return false;
   job->general = true;
   job->msaa = msaa;
   job->nrt = used;
   for (uint32_t i = 0; i < used; i++) {
      job->rt[i] = rts[i];
      if (rts[i].surf.bo)
         mf_job_add_bo(job, rts[i].surf.bo);
      if (!msaa || !rts[i].surf.bo)
         memset(&job->rt[i].resolve, 0, sizeof(job->rt[i].resolve));
      else if (rts[i].resolve.bo && !mf_format_tlb_resolvable(rts[i].surf.format))
         job->failed = true;
      else if (rts[i].resolve.bo)
         mf_job_add_bo(job, rts[i].resolve.bo);
   }
   return !job->failed;
}

void
mf_job_set_zs(struct mf_job *job, const struct mf_surface *zs, enum mf_format zs_format,
              enum mf_load_action zs_load, bool zs_store,
              float clear_depth, uint8_t clear_stencil)
{
   struct mf_zs_target targets[2] = {0};
   if (zs) {
      targets[0].surf = *zs;
      targets[0].load = zs_load == MF_LOAD_LOAD;
      targets[0].store = zs_store;
   }
   mf_job_set_zs_targets(job, targets, zs ? zs->format : zs_format, clear_depth, clear_stencil);
}

void
mf_job_set_zs_targets(struct mf_job *job, const struct mf_zs_target targets[2],
                      enum mf_format depth_format, float clear_depth, uint8_t clear_stencil)
{
   job->has_zs = true;
   job->zs_format = depth_format;
   job->clear_depth = clear_depth;
   job->clear_stencil = clear_stencil;
   for (unsigned i = 0; i < 2; ++i) {
      job->zs[i] = targets[i];
      if (targets[i].surf.bo)
         mf_job_add_bo(job, targets[i].surf.bo);
   }
}

void
mf_job_pool_finish(struct mf_device *dev, struct mf_job_pool *pool)
{
   mf_bo_destroy(dev, pool->bcl);
   mf_bo_destroy(dev, pool->rcl);
   mf_bo_destroy(dev, pool->indirect);
   mf_bo_destroy(dev, pool->tile_alloc);
   mf_bo_destroy(dev, pool->tile_state);
   memset(pool, 0, sizeof(*pool));
}

bool
mf_job_has_room(const struct mf_job *job, uint32_t bcl_bytes, uint32_t indirect_bytes)
{
   return !job->failed && mf_cl_offset(&job->bcl) + bcl_bytes < job->bcl.size &&
          mf_cl_offset(&job->indirect) + indirect_bytes < job->indirect.size;
}

/* tile_cfg (general passes): { render targets, max internal bpp, total bytes per pixel, 4x MSAA } */
static bool
job_begin_cfg(struct mf_device *dev, struct mf_job *job, struct mf_job_pool *job_pool_arg,
              const struct mf_surface *color, const struct mf_surface *color1,
              const struct mf_surface *zs_only, enum mf_load_action load,
              const float clear_color[4], const uint32_t *tile_cfg, uint32_t layers)
{
   memset(job, 0, sizeof(*job));
   job->dev = dev;
   job->layers = layers ? layers : 1;
   if (color) {
      job->color = *color;
      job->has_color = true;
   }
   if (color1) {
      job->color1 = *color1;
      job->has_color1 = true;
   }
   const struct mf_surface *dim_s = color ? color : zs_only;
   if (!dim_s)
      return false;
   job->load = load;
   job->clear_depth = 1.0f;
   if (clear_color)
      memcpy(job->clear_color, clear_color, sizeof(job->clear_color));
   job->width = dim_s->width;
   job->height = dim_s->height;

   /* 32bpp or 64bpp (RGBA16F) color, 1 or 2 RTs, no MSAA, no double buffer */
   const bool is_f16 = color && color->format == MF_FORMAT_RGBA16F;
   const uint32_t nrt = color1 ? 2u : 1u;
   const uint32_t max_bpp = is_f16 ? V3D_INTERNAL_BPP_64 : V3D_INTERNAL_BPP_32;
   const uint32_t total_bpp = (is_f16 ? 8u : 4u) + (color1 ? 4u : 0u);
   if (tile_cfg)
      v3d_choose_tile_size(dev->devinfo, tile_cfg[0], tile_cfg[1], tile_cfg[2], tile_cfg[3] != 0, false,
                           &job->tile_w, &job->tile_h);
   else
      v3d_choose_tile_size(dev->devinfo, nrt, max_bpp, total_bpp, false, false, &job->tile_w, &job->tile_h);
   job->draw_tiles_x = DIV_ROUND_UP_U(job->width, job->tile_w);
   job->draw_tiles_y = DIV_ROUND_UP_U(job->height, job->tile_h);

   const uint32_t ra = dev->devinfo->cle_readahead;
   /* tile lists and tile state for every layer (v3dv_cmd_buffer.c job_allocate_tile_state) */
   const uint32_t tiles = job->draw_tiles_x * job->draw_tiles_y * job->layers;
   /* each further layer: its tile list base, generic tile list pointer and up to 256 supertiles */
   const uint32_t rcl_size = 64 * 1024 + (job->layers - 1) * 1024;
   struct mf_job_pool *pool = job_pool_arg;
   if (pool) {
      job->pooled = true;
      if (pool->rcl && pool->rcl->size < rcl_size + ra) {
         mf_bo_destroy(dev, pool->rcl);
         pool->rcl = mf_bo_create(dev, rcl_size + ra, "RCL");
      }
      if (!pool->bcl) {
         pool->bcl = mf_bo_create(dev, (pool->bcl_size ? pool->bcl_size : 64 * 1024) + ra, "BCL");
         pool->rcl = mf_bo_create(dev, rcl_size + ra, "RCL");
         pool->indirect = mf_bo_create(dev, (pool->indirect_size ? pool->indirect_size : 256 * 1024) + ra,
                                       "indirect");
      }
      if (pool->tiles < tiles || !pool->tile_alloc || !pool->tile_state) {
         mf_bo_destroy(dev, pool->tile_alloc);
         mf_bo_destroy(dev, pool->tile_state);
         uint32_t ta = ALIGN_U(tiles * 64, 4096) + 8192 + 512 * 1024;
         pool->tile_alloc = mf_bo_create_ex(dev, ta, "tile_alloc", false);
         pool->tile_state = mf_bo_create_ex(dev, tiles * 256, "TSDA", false);
         pool->tiles = tiles;
      }
      job->bcl_bo = pool->bcl;
      job->rcl_bo = pool->rcl;
      job->indirect_bo = pool->indirect;
      job->tile_alloc = pool->tile_alloc;
      job->tile_state = pool->tile_state;
   } else {
      job->bcl_bo = mf_bo_create(dev, 64 * 1024 + ra, "BCL");
      job->rcl_bo = mf_bo_create(dev, rcl_size + ra, "RCL");
      job->indirect_bo = mf_bo_create(dev, 256 * 1024 + ra, "indirect");
      /* v3d_job.c: alloc_tile_state() */
      uint32_t tile_alloc_size = tiles * 64;
      tile_alloc_size = ALIGN_U(tile_alloc_size, 4096) + 8192 + 512 * 1024;
      job->tile_alloc = mf_bo_create_ex(dev, tile_alloc_size, "tile_alloc", false);
      job->tile_state = mf_bo_create_ex(dev, tiles * 256, "TSDA", false);
   }
   if (!job->bcl_bo || !job->rcl_bo || !job->indirect_bo || !job->tile_alloc || !job->tile_state)
      return false;

   cl_init(&job->bcl, job, job->bcl_bo, ra);
   cl_init(&job->rcl, job, job->rcl_bo, ra);
   cl_init(&job->indirect, job, job->indirect_bo, ra);
   mf_job_add_bo(job, job->tile_alloc);
   mf_job_add_bo(job, job->tile_state);
   if (color)
      mf_job_add_bo(job, color->bo);
   if (color1)
      mf_job_add_bo(job, color1->bo);

   /* v3dvx_cmd_buffer.c: job_emit_binning_prolog() */
   mf_cl_emit(&job->bcl, NUMBER_OF_LAYERS, cfg) {
      cfg.number_of_layers = job->layers;
   }
   mf_cl_emit(&job->bcl, TILE_BINNING_MODE_CFG, cfg) {
      cfg.width_in_pixels = job->width;
      cfg.height_in_pixels = job->height;
      cfg.log2_tile_width = log2_tile_size(job->tile_w);
      cfg.log2_tile_height = log2_tile_size(job->tile_h);
   }
   /* There's definitely nothing in the VCD cache we want. */
   mf_cl_emit(&job->bcl, FLUSH_VCD_CACHE, bin);
   /* Disable any leftover OQ state from another job. */
   mf_cl_emit(&job->bcl, OCCLUSION_QUERY_COUNTER, counter);
   /* "Binning mode lists must have a Start Tile Binning item (6) after any
    *  prefix state data before the binning list proper starts." */
   mf_cl_emit(&job->bcl, START_TILE_BINNING, bin);
   job->draws_at = mf_cl_offset(&job->bcl);
   return !job->failed;
}

/* ------------------------------------------------------------------------ */
/* Uniform streams                                                           */
/* ------------------------------------------------------------------------ */

struct draw_ctx {
   struct mf_job *job;
   const struct mf_draw *draw;
   float vp_scale[3], vp_translate[3];
   struct mf_addr tex_state[MF_MAX_DRAW_TEXTURES], sampler_state[MF_MAX_DRAW_TEXTURES];
};

static void
emit_reloc_u32(struct mf_cl *cl, struct mf_bo *bo, uint32_t offset)
{
   struct mf_addr a = mf_addr(bo, offset);
   mf_cl_pack_emit_reloc(cl, &a);
   mf_cl_u32(cl, __gen_address_offset(&a));
}

struct new_bos {
   const struct mf_job *job;
   const struct mf_bo *seen[160];
   uint32_t nseen, fresh;
};

static void
note_bo(struct new_bos *nb, const struct mf_bo *bo)
{
   if (!bo)
      return;
   /* the same identity mf_job_add_bo uses */
   for (uint32_t i = 0; i < nb->job->bo_count; i++)
      if (nb->job->bos[i] == bo || (bo->handle && nb->job->bos[i]->handle == bo->handle))
         return;
   for (uint32_t i = 0; i < nb->nseen; i++)
      if (nb->seen[i] == bo || (bo->handle && nb->seen[i]->handle == bo->handle))
         return;
   if (nb->nseen < sizeof(nb->seen) / sizeof(nb->seen[0]))
      nb->seen[nb->nseen++] = bo;
   nb->fresh++;
}

uint32_t
mf_job_draw_new_bos(const struct mf_job *job, const struct mf_draw *draw)
{
   struct new_bos nb;
   nb.job = job;
   nb.nseen = nb.fresh = 0;
   const struct mf_render_pipeline *p = draw->pipeline;
   const struct mf_shader *shaders[5] = { &p->cs, &p->vs, &p->fs, &p->gs_bin, &p->gs };
   for (int s = 0; s < (p->has_gs ? 5 : 3); s++) {
      const struct mf_shader *sh = shaders[s];
      note_bo(&nb, sh->bo);
      if (!sh->prog_data)
         continue;
      /* as write_uniforms */
      const struct v3d_uniform_list *u = &sh->prog_data->uniforms;
      for (uint32_t i = 0; i < u->count; i++) {
         const uint32_t unit = u->data[i] >> 24;
         switch (u->contents[i]) {
         case QUNIFORM_UBO_ADDR:
            if (unit == 0)
               break;
            if (draw->ubo_count)
               note_bo(&nb, unit - 1 < draw->ubo_count ? draw->ubos[unit - 1] : NULL);
            else
               note_bo(&nb, unit - 1 < 8 ? draw->ubo_bo[unit - 1] : NULL);
            break;
         case QUNIFORM_SPILL_OFFSET:
            note_bo(&nb, p->spill_bo);
            break;
         default:
            break;
         }
      }
   }
   for (uint32_t t = 0; t < draw->num_textures; t++)
      if (draw->textures[t].surface)
         note_bo(&nb, draw->textures[t].surface->bo);
   for (uint32_t i = 0; i < p->num_vattrs; i++) {
      const uint8_t vbslot = draw->attr_vb[i];
      note_bo(&nb, (vbslot >= 1 && vbslot <= 4) ? draw->extra_vbs[vbslot - 1].bo : draw->vb.bo);
   }
   note_bo(&nb, draw->vb.bo);
   note_bo(&nb, draw->index_bo);
   for (uint32_t i = 0; i < draw->used_count; i++)
      note_bo(&nb, draw->used[i]);
   note_bo(&nb, draw->counter_bo);
   return nb.fresh;
}

static bool
write_uniforms(struct draw_ctx *dc, const struct mf_shader *sh, struct mf_addr *out)
{
   struct mf_cl *cl = &dc->job->indirect;
   const struct v3d_uniform_list *u = &sh->prog_data->uniforms;
   const float granularity = dc->job->dev->devinfo->clipper_xy_granularity;

   mf_cl_align(cl, 4);
   *out = mf_cl_address(cl);
   for (uint32_t i = 0; i < u->count; i++) {
      const uint32_t data = u->data[i];
      const uint32_t unit = data >> 24, off = data & 0xffffff;
      float f;
      switch (u->contents[i]) {
      case QUNIFORM_CONSTANT:
         mf_cl_u32(cl, data);
         break;
      case QUNIFORM_VIEWPORT_X_SCALE:
         f = dc->vp_scale[0] * granularity;
         mf_cl_u32(cl, *(uint32_t *)&f);
         break;
      case QUNIFORM_VIEWPORT_Y_SCALE:
         f = dc->vp_scale[1] * granularity;
         mf_cl_u32(cl, *(uint32_t *)&f);
         break;
      case QUNIFORM_VIEWPORT_Z_OFFSET:
         mf_cl_u32(cl, *(uint32_t *)&dc->vp_translate[2]);
         break;
      case QUNIFORM_VIEWPORT_Z_SCALE:
         mf_cl_u32(cl, *(uint32_t *)&dc->vp_scale[2]);
         break;
      case QUNIFORM_UBO_ADDR:
         /* unit 0 = push constants (unused by Metal), unit n = UBO n-1 */
         if (dc->draw->ubo_count) {
            if (unit == 0 || unit - 1 >= dc->draw->ubo_count || !dc->draw->ubos[unit - 1]) {
               fprintf(stderr, "mfv3d: shader reads unbound constant buffer %u\n", unit - 1);
               return false;
            }
            emit_reloc_u32(cl, dc->draw->ubos[unit - 1], dc->draw->ubo_offsets[unit - 1] + off);
            break;
         }
         if (unit == 0 || unit - 1 >= 8 || !dc->draw->ubo_bo[unit - 1]) {
            fprintf(stderr, "mfv3d: shader reads unbound constant buffer %u\n", unit - 1);
            return false;
         }
         emit_reloc_u32(cl, dc->draw->ubo_bo[unit - 1], dc->draw->ubo_offset[unit - 1] + off);
         break;
      case QUNIFORM_TMU_CONFIG_P0: {
         if (unit >= dc->draw->num_textures)
            return false;
         /* texture state address | P0 config bits from the compiler */
         struct mf_addr a = dc->tex_state[unit];
         a.offset |= off;
         mf_cl_pack_emit_reloc(cl, &a);
         mf_cl_u32(cl, __gen_address_offset(&a));
         mf_job_add_bo(dc->job, dc->draw->textures[unit].surface->bo);
         break;
      }
      case QUNIFORM_TMU_CONFIG_P1: {
         if (unit >= dc->draw->num_textures)
            return false;
         struct mf_addr a = dc->sampler_state[unit];
         a.offset |= off;
         mf_cl_pack_emit_reloc(cl, &a);
         mf_cl_u32(cl, __gen_address_offset(&a));
         break;
      }
      case QUNIFORM_TEXTURE_WIDTH:
         mf_cl_u32(cl, dc->draw->textures[unit].surface->width);
         break;
      case QUNIFORM_TEXTURE_HEIGHT:
         mf_cl_u32(cl, dc->draw->textures[unit].surface->height);
         break;
      case QUNIFORM_TEXTURE_DEPTH:
      case QUNIFORM_TEXTURE_ARRAY_SIZE:
      case QUNIFORM_TEXTURE_LEVELS:
      case QUNIFORM_TEXTURE_SAMPLES:
         mf_cl_u32(cl, 1);
         break;
      case QUNIFORM_TEXTURE_FIRST_LEVEL:
         mf_cl_u32(cl, 0);
         break;
      case QUNIFORM_LINE_WIDTH:
      case QUNIFORM_AA_LINE_WIDTH:
         f = 1.0f;
         mf_cl_u32(cl, *(uint32_t *)&f);
         break;
      case QUNIFORM_FB_LAYERS:
         /* the layer geometry shader puts a layer past the pass's at 0 (v3d_nir_lower_io) */
         mf_cl_u32(cl, dc->job->layers ? dc->job->layers : 1);
         break;
      case QUNIFORM_SPILL_OFFSET:
         if (!dc->draw->pipeline->spill_bo)
            return false;
         emit_reloc_u32(cl, dc->draw->pipeline->spill_bo, 0);
         break;
      case QUNIFORM_SPILL_SIZE_PER_THREAD:
         mf_cl_u32(cl, dc->draw->pipeline->spill_size_per_thread);
         break;
      default:
         fprintf(stderr, "mfv3d: unsupported uniform type %u (data 0x%x)\n",
                 (unsigned)u->contents[i], data);
         return false;
      }
   }
   return !dc->job->failed;
}

/* ------------------------------------------------------------------------ */
/* Draw                                                                      */
/* ------------------------------------------------------------------------ */

static void
emit_texture_state(struct draw_ctx *dc, uint32_t unit)
{
   struct mf_cl *cl = &dc->job->indirect;
   const struct mf_texture_binding *tb = &dc->draw->textures[unit];
   const struct mf_surface *s = tb->surface;
   const uint32_t base = s->bo->offset + s->offset;

   /* v3dvx_image.c: pack_texture_shader_state_helper(), V3D 7.1 branch */
   mf_cl_align(cl, 32);
   dc->tex_state[unit] = mf_cl_address(cl);
   mf_cl_emit_struct(cl, TEXTURE_SHADER_STATE, tex) {
      tex.level_0_is_strictly_uif = s->tiling == MF_TILING_UIF_NO_XOR || s->tiling == MF_TILING_UIF_XOR;
      tex.level_0_xor_enable = s->tiling == MF_TILING_UIF_XOR;
      if (tex.level_0_is_strictly_uif)
         tex.level_0_ub_pad = surface_ub_pad(s);
      tex.uif_xor_disable = false;
      tex.extended = tex.level_0_is_strictly_uif;
      tex.base_level = 0;
      /* a mip chain (mf_miptree_layout): the TMU finds levels 1.. below level 0. A sampler
       * without mipmapping (MTLSamplerMipFilterNotMipmapped) reads level 0 whatever the LOD. */
      tex.max_level = s->levels > 1 && (!tb->sampler_explicit || tb->mip_filter) ? s->levels - 1 : 0;
      bool is_depth = s->format == MF_FORMAT_D32F || s->format == MF_FORMAT_D24S8 ||
                      s->format == MF_FORMAT_D16;
      tex.swizzle_r = SWIZZLE_RED;
      tex.swizzle_g = is_depth ? SWIZZLE_ZERO : SWIZZLE_GREEN;
      tex.swizzle_b = is_depth ? SWIZZLE_ZERO : SWIZZLE_BLUE;
      tex.swizzle_a = is_depth ? SWIZZLE_ONE  : SWIZZLE_ALPHA;
      if (tb->swizzle_explicit) {
         tex.swizzle_r = tb->swizzle[0];
         tex.swizzle_g = tb->swizzle[1];
         tex.swizzle_b = tb->swizzle[2];
         tex.swizzle_a = tb->swizzle[3];
      }
      switch (s->format) {
      case MF_FORMAT_RGBA16F:  tex.texture_type = TEXTURE_DATA_FORMAT_RGBA16F; break;
      case MF_FORMAT_RG16F:    tex.texture_type = TEXTURE_DATA_FORMAT_RG16F; break;
      case MF_FORMAT_R16F:     tex.texture_type = TEXTURE_DATA_FORMAT_R16F; break;
      case MF_FORMAT_ASTC_4X4 ... MF_FORMAT_ASTC_12X12_SRGB:
         tex.texture_type = TEXTURE_DATA_FORMAT_ASTC_4X4 + (s->format - MF_FORMAT_ASTC_4X4) % 14; break;
      case MF_FORMAT_RGBA32F:  tex.texture_type = TEXTURE_DATA_FORMAT_RGBA32F; break;
      case MF_FORMAT_RG32F:    tex.texture_type = TEXTURE_DATA_FORMAT_RG32F; break;
      case MF_FORMAT_R32F:     tex.texture_type = TEXTURE_DATA_FORMAT_R32F; break;
      case MF_FORMAT_R8_UNORM: tex.texture_type = TEXTURE_DATA_FORMAT_R8; break;
      case MF_FORMAT_RG8_UNORM: tex.texture_type = TEXTURE_DATA_FORMAT_RG8; break;
      case MF_FORMAT_BGR10A2_UNORM:
      case MF_FORMAT_RGB10A2_UNORM: tex.texture_type = TEXTURE_DATA_FORMAT_RGB10_A2; break;
      case MF_FORMAT_RG11B10F: tex.texture_type = TEXTURE_DATA_FORMAT_R11F_G11F_B10F; break;
      case MF_FORMAT_R32_UINT: tex.texture_type = TEXTURE_DATA_FORMAT_R32UI; break;
      case MF_FORMAT_R8_UINT:  tex.texture_type = TEXTURE_DATA_FORMAT_R8UI; break;
      case MF_FORMAT_D32F:     tex.texture_type = TEXTURE_DATA_FORMAT_DEPTH_COMP32F; break;
      case MF_FORMAT_D24S8:    tex.texture_type = TEXTURE_DATA_FORMAT_DEPTH24_X8; break;
      case MF_FORMAT_D16:      tex.texture_type = TEXTURE_DATA_FORMAT_DEPTH_COMP16; break;
      default:                 tex.texture_type = TEXTURE_DATA_FORMAT_RGBA8; break;
      }
      tex.image_depth = 1;
      tex.image_width = s->width;
      tex.image_height = s->height;
      tex.texture_base_pointer = mf_addr(s->bo, s->offset);
      tex.transfer_func = (s->format == MF_FORMAT_RGBA8_SRGB || s->format == MF_FORMAT_BGRA8_SRGB ||
                           (s->format >= MF_FORMAT_ASTC_4X4_SRGB && s->format <= MF_FORMAT_ASTC_12X12_SRGB))
                             ? TRANSFER_FUNC_SRGB : TRANSFER_FUNC_NONE;
      tex.reverse = false;
      tex.r_b_swap = swap_rb(s->format);
      tex.chroma_offset_x = 1;
      tex.chroma_offset_y = 1;
      tex.texture_base_pointer_cb = base >> 6;
      tex.texture_base_pointer_cr = base >> 6;
   }

   /* v3dvx_device.c: pack_sampler_state() */
   mf_cl_align(cl, 32);
   dc->sampler_state[unit] = mf_cl_address(cl);
   mf_cl_emit_struct(cl, SAMPLER_STATE, sampler) {
      sampler.border_color_mode = V3D_BORDER_COLOR_0000;
      sampler.min_filter_nearest = !tb->linear_filter;
      sampler.mag_filter_nearest = !tb->linear_filter;
      sampler.mip_filter_nearest = true;
      sampler.min_level_of_detail = 0.0f;
      sampler.max_level_of_detail = 15.0f;
      sampler.wrap_s = tb->clamp_to_edge ? V3D_WRAP_MODE_CLAMP : V3D_WRAP_MODE_REPEAT;
      sampler.wrap_t = tb->clamp_to_edge ? V3D_WRAP_MODE_CLAMP : V3D_WRAP_MODE_REPEAT;
      sampler.wrap_r = V3D_WRAP_MODE_CLAMP;
      if (tb->sampler_explicit) {
         sampler.border_color_mode = tb->border;
         sampler.min_filter_nearest = !tb->min_linear;
         sampler.mag_filter_nearest = !tb->mag_linear;
         sampler.wrap_s = tb->wrap_s;
         sampler.wrap_t = tb->wrap_t;
         sampler.mip_filter_nearest = tb->mip_filter != 2;
         /* lodMinClamp / lodMaxClamp and maxAnisotropy (v3dvx_device.c pack_sampler_state) */
         sampler.min_level_of_detail = tb->min_lod / 256.0f;
         sampler.max_level_of_detail = tb->max_lod / 256.0f;
         if (tb->max_aniso > 1) {
            sampler.anisotropy_enable = true;
            sampler.maximum_anisotropy = tb->max_aniso > 8 ? 3 : tb->max_aniso > 4 ? 2 : tb->max_aniso > 2 ? 1 : 0;
         }
      }
   }
   mf_job_add_bo(dc->job, s->bo);
}

/* Fields shared by GL_SHADER_STATE_RECORD and its 7.1.10+ DRAW_INDEX twin. */
#define FILL_SHADER_RECORD(rec, p, csu, vsu, fsu)                                         \
   do {                                                                                   \
      const struct v3d_vs_prog_data *_cs = (const void *)(p)->cs.prog_data;               \
      const struct v3d_vs_prog_data *_vs = (const void *)(p)->vs.prog_data;               \
      const struct v3d_fs_prog_data *_fs = (const void *)(p)->fs.prog_data;               \
      rec.enable_clipping = true;                                                         \
      rec.fragment_shader_does_z_writes = _fs->writes_z;                                  \
      rec.turn_off_early_z_test = _fs->disable_ez;                                        \
      rec.fragment_shader_uses_real_pixel_centre_w_in_addition_to_centroid_w2 =           \
         _fs->uses_center_w;                                                              \
      /* the layer GS of a triangle strip reads the primitive ID (MF_GS_PRIM_TRIANGLE_STRIP) */ \
      rec.any_shader_reads_hardware_written_primitive_id = _fs->uses_pid ||               \
         ((p)->has_gs && (((const struct v3d_gs_prog_data *)(p)->gs.prog_data)->uses_pid || \
                          ((const struct v3d_gs_prog_data *)(p)->gs_bin.prog_data)->uses_pid)); \
      rec.insert_primitive_id_as_first_varying_to_fragment_shader = _fs->uses_pid && !(p)->has_gs; \
      rec.do_scoreboard_wait_on_first_thread_switch = _fs->lock_scoreboard_on_first_thrsw;\
      rec.disable_implicit_point_line_varyings = !_fs->uses_implicit_point_line_varyings; \
      /* [[point_size]]: from the last geometry stage's VPM output, else POINT_SIZE */ \
      rec.point_size_in_shaded_vertex_data = (p)->has_gs                                  \
         ? ((const struct v3d_gs_prog_data *)(p)->gs.prog_data)->writes_psiz : _vs->writes_psiz; \
      rec.enable_sample_rate_shading = (p)->sample_rate;                                  \
      rec.number_of_varyings_in_fragment_shader = _fs->num_inputs;                        \
      rec.coordinate_shader_code_address = mf_addr((p)->cs.bo, (p)->cs.code_offset);      \
      rec.vertex_shader_code_address = mf_addr((p)->vs.bo, (p)->vs.code_offset);          \
      rec.fragment_shader_code_address = mf_addr((p)->fs.bo, (p)->fs.code_offset);        \
      rec.coordinate_shader_input_vpm_segment_size = _cs->vpm_input_size;                 \
      rec.vertex_shader_input_vpm_segment_size = _vs->vpm_input_size;                     \
      rec.coordinate_shader_output_vpm_segment_size = _cs->vpm_output_size;               \
      rec.vertex_shader_output_vpm_segment_size = _vs->vpm_output_size;                   \
      rec.coordinate_shader_uniforms_address = csu;                                       \
      rec.vertex_shader_uniforms_address = vsu;                                           \
      rec.fragment_shader_uniforms_address = fsu;                                         \
      rec.min_coord_shader_input_segments_required_in_play = (p)->vpm_bin_As;             \
      rec.min_vertex_shader_input_segments_required_in_play = (p)->vpm_As;                \
      rec.min_coord_shader_output_segments_required_in_play_in_addition_to_vcm_cache_size = \
         (p)->vpm_bin_Ve;                                                                 \
      rec.min_vertex_shader_output_segments_required_in_play_in_addition_to_vcm_cache_size = \
         (p)->vpm_Ve;                                                                     \
      rec.coordinate_shader_4_way_threadable = _cs->base.threads == 4;                    \
      rec.vertex_shader_4_way_threadable = _vs->base.threads == 4;                        \
      rec.fragment_shader_4_way_threadable = _fs->base.threads == 4;                      \
      rec.coordinate_shader_start_in_final_thread_section = _cs->base.single_seg;         \
      rec.vertex_shader_start_in_final_thread_section = _vs->base.single_seg;             \
      rec.fragment_shader_start_in_final_thread_section = _fs->base.single_seg;           \
      rec.vertex_id_read_by_coordinate_shader = _cs->uses_vid;                            \
      rec.instance_id_read_by_coordinate_shader = _cs->uses_iid;                          \
      rec.vertex_id_read_by_vertex_shader = _vs->uses_vid;                                \
      rec.instance_id_read_by_vertex_shader = _vs->uses_iid;                              \
      rec.base_instance_id_read_by_coordinate_shader = _cs->uses_biid;                    \
      rec.base_instance_id_read_by_vertex_shader = _vs->uses_biid;                        \
   } while (0)

static enum V3D71_Primitive
hw_prim_mode(uint8_t p)
{
   switch (p) {
   case MF_PRIM_TRIANGLE_STRIP: return V3D_PRIM_TRIANGLE_STRIP;
   case MF_PRIM_TRIANGLE_FAN:   return V3D_PRIM_TRIANGLE_FAN;
   case MF_PRIM_LINES:          return V3D_PRIM_LINES;
   case MF_PRIM_LINE_STRIP:     return V3D_PRIM_LINE_STRIP;
   case MF_PRIM_POINTS:         return V3D_PRIM_POINTS;
   default:                     return V3D_PRIM_TRIANGLES;
   }
}

static void
emit_flat_cb(struct mf_cl *bcl, int off, uint32_t v, enum V3D71_Varying_Flags_Action lo,
             enum V3D71_Varying_Flags_Action hi)
{
   mf_cl_emit(bcl, FLAT_SHADE_FLAGS, f) {
      f.varying_offset_v0 = off;
      f.flat_shade_flags_for_varyings_v024 = v;
      f.action_for_flat_shade_flags_of_lower_numbered_varyings = lo;
      f.action_for_flat_shade_flags_of_higher_numbered_varyings = hi;
   }
}

static void
emit_nopersp_cb(struct mf_cl *bcl, int off, uint32_t v, enum V3D71_Varying_Flags_Action lo,
                enum V3D71_Varying_Flags_Action hi)
{
   mf_cl_emit(bcl, NON_PERSPECTIVE_FLAGS, f) {
      f.varying_offset_v0 = off;
      f.non_perspective_flags_for_varyings_v024 = v;
      f.action_for_non_perspective_flags_of_lower_numbered_varyings = lo;
      f.action_for_non_perspective_flags_of_higher_numbered_varyings = hi;
   }
}

static void
emit_centroid_cb(struct mf_cl *bcl, int off, uint32_t v, enum V3D71_Varying_Flags_Action lo,
                 enum V3D71_Varying_Flags_Action hi)
{
   mf_cl_emit(bcl, CENTROID_FLAGS, f) {
      f.varying_offset_v0 = off;
      f.centroid_flags_for_varyings_v024 = v;
      f.action_for_centroid_flags_of_lower_numbered_varyings = lo;
      f.action_for_centroid_flags_of_higher_numbered_varyings = hi;
   }
}

static bool
emit_var_flags(struct mf_cl *bcl, uint32_t n, const uint32_t *flags,
               void (*cb)(struct mf_cl *, int, uint32_t, enum V3D71_Varying_Flags_Action,
                          enum V3D71_Varying_Flags_Action))
{
   bool any = false;
   for (uint32_t i = 0; i < n; i++) {
      if (!flags[i])
         continue;
      if (any)
         cb(bcl, (int)i, flags[i], V3D_VARYING_FLAGS_ACTION_UNCHANGED,
            V3D_VARYING_FLAGS_ACTION_UNCHANGED);
      else if (i == 0)
         cb(bcl, (int)i, flags[i], V3D_VARYING_FLAGS_ACTION_UNCHANGED,
            V3D_VARYING_FLAGS_ACTION_ZEROED);
      else
         cb(bcl, (int)i, flags[i], V3D_VARYING_FLAGS_ACTION_ZEROED,
            V3D_VARYING_FLAGS_ACTION_ZEROED);
      any = true;
   }
   return any;
}

bool
mf_job_draw(struct mf_job *job, const struct mf_draw *draw)
{
   const struct mf_render_pipeline *p = draw->pipeline;
   struct draw_ctx dc = { .job = job, .draw = draw };
   /* a fragment stage compiled for the other sample count would write the wrong TLB samples */
   if (p->msaa != job->msaa) {
      job->failed = true;
      return false;
   }
   /* the layer geometry shader takes in one class of primitives (points, lines, triangles) */
   if (p->has_gs) {
      const uint8_t pt = draw->prim_type;
      const uint8_t cls = pt == MF_PRIM_POINTS ? MF_GS_PRIM_POINTS
                          : pt == MF_PRIM_LINES || pt == MF_PRIM_LINE_STRIP ? MF_GS_PRIM_LINES
                          : pt == MF_PRIM_TRIANGLE_STRIP                     ? MF_GS_PRIM_TRIANGLE_STRIP
                                                                             : MF_GS_PRIM_TRIANGLES;
      if (cls != p->gs_prim) {
         job->failed = true;
         return false;
      }
   }

   /* the record's "point size in shaded vertex data" is one bit for the binning and the
    * rendering VPM layouts: both stages must have the size there, or neither */
   {
      const bool bin_psiz = p->has_gs ? ((const struct v3d_gs_prog_data *)p->gs_bin.prog_data)->writes_psiz
                                      : ((const struct v3d_vs_prog_data *)p->cs.prog_data)->writes_psiz;
      const bool ren_psiz = p->has_gs ? ((const struct v3d_gs_prog_data *)p->gs.prog_data)->writes_psiz
                                      : ((const struct v3d_vs_prog_data *)p->vs.prog_data)->writes_psiz;
      if (bin_psiz != ren_psiz) {
         job->failed = true;
         return false;
      }
   }

   /* Metal viewport: origin top-left, NDC +Y up, depth [zmin,zmax] (default [0,1]).
    * Window y grows downwards in V3D's framebuffer as well, so flip Y. */
   float zmin = draw->vp_zmin, zmax = draw->vp_zmax;
   if (zmin == 0.0f && zmax == 0.0f) {
      zmin = 0.0f;
      zmax = 1.0f;
   }
   dc.vp_scale[0] = draw->vp_w * 0.5f;
   dc.vp_scale[1] = -draw->vp_h * 0.5f;
   dc.vp_scale[2] = zmax - zmin;
   dc.vp_translate[0] = draw->vp_x + draw->vp_w * 0.5f;
   dc.vp_translate[1] = draw->vp_y + draw->vp_h * 0.5f;
   dc.vp_translate[2] = zmin;

   for (uint32_t t = 0; t < draw->num_textures; t++)
      emit_texture_state(&dc, t);

   struct mf_addr fsu, vsu, csu, gsu, gsbu;
   if (!write_uniforms(&dc, &p->fs, &fsu) || !write_uniforms(&dc, &p->vs, &vsu) ||
       !write_uniforms(&dc, &p->cs, &csu))
      return false;
   if (p->has_gs && (!write_uniforms(&dc, &p->gs, &gsu) || !write_uniforms(&dc, &p->gs_bin, &gsbu)))
      return false;

   /* Shader state record + attribute records, 32-byte aligned; a layered pipeline's
    * starts with the geometry shader's record and parameters (v3dvx_cmd_buffer.c
    * cmd_buffer_emit_gl_shader_state: GL_SHADER_STATE_INCLUDING_GS points at them) */
   struct mf_cl *ind = &job->indirect;
   mf_cl_align(ind, 32);
   struct mf_addr rec_addr = mf_cl_address(ind);
   if (p->has_gs) {
      const struct v3d_gs_prog_data *gbd = (const void *)p->gs_bin.prog_data, *grd = (const void *)p->gs.prog_data;
      mf_job_add_bo(job, p->gs_bin.bo);
      mf_job_add_bo(job, p->gs.bo);
      mf_cl_emit_struct(ind, GEOMETRY_SHADER_STATE_RECORD, g) {
         g.geometry_bin_mode_shader_code_address = mf_addr(p->gs_bin.bo, p->gs_bin.code_offset);
         g.geometry_bin_mode_shader_4_way_threadable = gbd->base.threads == 4;
         g.geometry_bin_mode_shader_start_in_final_thread_section = gbd->base.single_seg;
         g.geometry_bin_mode_shader_uniforms_address = gsbu;
         g.geometry_render_mode_shader_code_address = mf_addr(p->gs.bo, p->gs.code_offset);
         g.geometry_render_mode_shader_4_way_threadable = grd->base.threads == 4;
         g.geometry_render_mode_shader_start_in_final_thread_section = grd->base.single_seg;
         g.geometry_render_mode_shader_uniforms_address = gsu;
      }
      mf_cl_emit_struct(ind, TESSELLATION_GEOMETRY_COMMON_PARAMS, c) {
         c.tessellation_type = TESSELLATION_TYPE_TRIANGLE;
         c.tessellation_point_mode = false;
         c.tessellation_edge_spacing = TESSELLATION_EDGE_SPACING_EVEN;
         c.tessellation_clockwise = true;
         c.tessellation_invocations = 1;
         c.geometry_shader_output_format = p->gs_prim == MF_GS_PRIM_POINTS ? GEOMETRY_SHADER_POINTS
                                           : p->gs_prim == MF_GS_PRIM_LINES ? GEOMETRY_SHADER_LINE_STRIP
                                                                            : GEOMETRY_SHADER_TRI_STRIP;
         c.geometry_shader_instances = grd->num_invocations & 0x1f;
      }
      for (int k = 0; k < 2; k++) {   /* bin, then render */
         const uint32_t simd = k ? p->vpm_gs_width : p->vpm_bin_gs_width;
         mf_cl_emit_struct(ind, TESSELLATION_GEOMETRY_SHADER_PARAMS, t) {
            t.tcs_batch_flush_mode = V3D_TCS_FLUSH_MODE_FULLY_PACKED;
            t.per_patch_data_column_depth = 1;
            t.tcs_output_segment_size_in_sectors = 1;
            t.tcs_output_segment_pack_mode = V3D_PACK_MODE_16_WAY;
            t.tes_output_segment_size_in_sectors = 1;
            t.tes_output_segment_pack_mode = V3D_PACK_MODE_16_WAY;
            t.gs_output_segment_size_in_sectors = k ? p->vpm_Gd : p->vpm_bin_Gd;
            t.gs_output_segment_pack_mode = simd == 16 ? V3D_PACK_MODE_16_WAY : simd == 8 ? V3D_PACK_MODE_8_WAY
                                            : simd == 4 ? V3D_PACK_MODE_4_WAY : V3D_PACK_MODE_1_WAY;
            t.tbg_max_patches_per_tcs_batch = 1;
            t.tbg_max_extra_vertex_segs_for_patches_after_first = 0;
            t.tbg_min_tcs_output_segments_required_in_play = 1;
            t.tbg_min_per_patch_data_segments_required_in_play = 1;
            t.tpg_max_patches_per_tes_batch = 1;
            t.tpg_max_vertex_segments_per_tes_batch = 0;
            t.tpg_max_tcs_output_segments_per_tes_batch = 1;
            t.tpg_min_tes_output_segments_required_in_play = 1;
            t.gbg_max_tes_output_vertex_segments_per_gs_batch = k ? p->vpm_Gv : p->vpm_bin_Gv;
            t.gbg_min_gs_output_segments_required_in_play = 1;
         }
      }
   }
   if (job->dev->has_draw_index_record) {
      mf_cl_emit_struct(ind, GL_SHADER_STATE_RECORD_DRAW_INDEX, rec) {
         FILL_SHADER_RECORD(rec, p, csu, vsu, fsu);
      }
   } else {
      mf_cl_emit_struct(ind, GL_SHADER_STATE_RECORD, rec) {
         FILL_SHADER_RECORD(rec, p, csu, vsu, fsu);
      }
   }

   const struct v3d_vs_prog_data *csd = (const void *)p->cs.prog_data;
   const struct v3d_vs_prog_data *vsd = (const void *)p->vs.prog_data;
   const struct v3d_fs_prog_data *fsd = (const void *)p->fs.prog_data;
   const bool cs_uses_builtins = csd->uses_iid || csd->uses_biid || csd->uses_vid;
   bool cs_loaded_any = false;
   uint32_t num_attrs = 0;
   for (uint32_t i = 0; i < p->num_vattrs; i++) {
      const uint8_t vbslot = draw->attr_vb[i];
      const struct mf_vertex_buffer *vb =
         (vbslot >= 1 && vbslot <= 4) ? &draw->extra_vbs[vbslot - 1] : &draw->vb;
      if (vb->bo)
         mf_job_add_bo(job, vb->bo);
      mf_cl_emit_struct(ind, GL_SHADER_STATE_ATTRIBUTE_RECORD, attr) {
         attr.address = mf_addr(vb->bo, vb->offset + draw->attr_offsets[i]);
         attr.vec_size = p->vattr_components[i] & 3;   /* 0 encodes 4 */
         switch (draw->attr_type[i]) {
         case MF_ATTR_HALF:
            attr.type = ATTRIBUTE_HALF_FLOAT;
            break;
         case MF_ATTR_UBYTE:
         case MF_ATTR_UBYTE_SCALED:
         case MF_ATTR_UBYTE_NORM:
            attr.type = ATTRIBUTE_BYTE;
            attr.read_as_int_uint = draw->attr_type[i] == MF_ATTR_UBYTE;
            attr.normalized_int_type = draw->attr_type[i] == MF_ATTR_UBYTE_NORM;
            break;
         case MF_ATTR_BYTE_NORM:
            attr.type = ATTRIBUTE_BYTE;
            attr.signed_int_type = true;
            attr.normalized_int_type = true;
            break;
         case MF_ATTR_USHORT:
            attr.type = ATTRIBUTE_SHORT;
            attr.read_as_int_uint = true;
            break;
         case MF_ATTR_USHORT_NORM:
            attr.type = ATTRIBUTE_SHORT;
            attr.normalized_int_type = true;
            break;
         case MF_ATTR_SHORT_NORM:
            attr.type = ATTRIBUTE_SHORT;
            attr.signed_int_type = true;
            attr.normalized_int_type = true;
            break;
         case MF_ATTR_UINT:
            attr.type = ATTRIBUTE_INT;
            attr.read_as_int_uint = true;
            break;
         case MF_ATTR_INT:
            attr.type = ATTRIBUTE_INT;
            attr.signed_int_type = true;
            attr.read_as_int_uint = true;
            break;
         default:
            attr.type = ATTRIBUTE_FLOAT;
            break;
         }
         attr.stride = vb->stride;
         attr.instance_divisor = draw->attr_divisor[i];
         attr.maximum_index = 0xffffff;
         attr.number_of_values_read_by_coordinate_shader = csd->vattr_sizes[i];
         attr.number_of_values_read_by_vertex_shader = vsd->vattr_sizes[i];
         /* GFXH-930 / GFXH-1602 workarounds, as in v3dx_draw.c */
         if (csd->vattr_sizes[i])
            cs_loaded_any = true;
         if (i == 0 && cs_uses_builtins && !cs_loaded_any) {
            attr.number_of_values_read_by_coordinate_shader = 1;
            cs_loaded_any = true;
         } else if (i == p->num_vattrs - 1 && !cs_loaded_any) {
            attr.number_of_values_read_by_coordinate_shader = 1;
            cs_loaded_any = true;
         }
      }
      num_attrs++;
   }
   if (num_attrs == 0) {
      mf_cl_emit_struct(ind, GL_SHADER_STATE_ATTRIBUTE_RECORD, attr) {
         attr.address = mf_addr(job->indirect_bo, 0);
         attr.type = ATTRIBUTE_FLOAT;
         attr.vec_size = 1;
         attr.number_of_values_read_by_coordinate_shader = 1;
         attr.number_of_values_read_by_vertex_shader = 1;
      }
      num_attrs = 1;
   }
   if (draw->vb.bo)
      mf_job_add_bo(job, draw->vb.bo);
   for (uint32_t i = 0; i < draw->used_count; i++)
      mf_job_add_bo(job, draw->used[i]);

   /* Per-draw binning state (v3dvx_cmd_buffer.c / v3dx_emit.c subsets). */
   struct mf_cl *bcl = &job->bcl;
   mf_cl_emit(bcl, CFG_BITS, cfg) {
      cfg.enable_forward_facing_primitive = draw->cull_mode != MF_CULL_FRONT;
      cfg.enable_reverse_facing_primitive = draw->cull_mode != MF_CULL_BACK;
      /* V3D evaluates winding in bottom-left (+Y up) space while Metal/Vulkan use
       * top-left (+Y down), so the bit is inverted (same as v3dvx_cmd_buffer.c). */
      cfg.clockwise_primitives = draw->front_ccw;
      cfg.direct3d_provoking_vertex = draw->provoking_first;
      cfg.z_clipping_mode = V3D_Z_CLIP_MODE_ZERO_TO_ONE;
      cfg.z_clamp_mode = draw->depth_clamp;
      cfg.enable_depth_offset = draw->depth_bias_enable;
      cfg.depth_test_function = draw->depth_enable ? (enum V3D71_Compare_Function)draw->depth_func
                                                   : V3D_COMPARE_FUNC_ALWAYS;
      cfg.z_updates_enable = draw->depth_enable && draw->depth_write;
      cfg.depth_bounds_test_enable = draw->depth_bounds_enable;
      cfg.stencil_enable = draw->stencil_enable;
      /* 4x passes rasterise at the sample positions; oversampling needs the perpendicular
       * end-cap line rule (v3dvx_pipeline.c pack_cfg_bits: diamond-exit does not support it) */
      cfg.rasterizer_oversample_mode = job->msaa ? 1 : 0;
      if (job->msaa)
         cfg.line_rasterization = V3D_LINE_RASTERIZATION_PERP_END_CAPS;
      cfg.blend_enable = p->blend_enable;
      if (draw->rt) {
         cfg.blend_enable = false;
         for (uint32_t i = 0; i < job->nrt; i++)
            cfg.blend_enable |= draw->rt[i].blend;
      }
   }
   if (draw->stencil_enable) {
      const int passes = draw->stencil_two_sided ? 2 : 1;
      for (int s = 0; s < passes; s++) {
         const struct mf_stencil_face *sf = s == 0 ? &draw->stencil_front : &draw->stencil_back;
         mf_cl_emit(bcl, STENCIL_CFG, st) {
            st.front_config = !draw->stencil_two_sided || s == 0;
            st.back_config = !draw->stencil_two_sided || s == 1;
            st.stencil_test_function = (enum V3D71_Compare_Function)sf->func;
            st.stencil_test_fail_op = (enum V3D71_Stencil_Op)sf->fail_op;
            st.depth_test_fail_op = (enum V3D71_Stencil_Op)sf->depth_fail_op;
            st.stencil_pass_op = (enum V3D71_Stencil_Op)sf->pass_op;
            st.stencil_test_mask = sf->compare_mask;
            st.stencil_write_mask = sf->write_mask;
            st.stencil_ref_value = sf->ref;
         }
      }
   }
   if (draw->rt) {
      /* general pass: per target write masks and blend state */
      uint32_t disable = 0, blend_mask = 0;
      for (uint32_t i = 0; i < job->nrt; i++) {
         disable |= (uint32_t)(~draw->rt[i].write_mask & 0xf) << (4 * i);
         if (draw->rt[i].blend)
            blend_mask |= 1u << i;
      }
      mf_cl_emit(bcl, COLOR_WRITE_MASKS, mask) {
         mask.mask = disable;
      }
      mf_cl_emit(bcl, BLEND_ENABLES, en) {
         en.mask = blend_mask;
      }
      for (uint32_t i = 0; i < job->nrt; i++) {
         if (!draw->rt[i].blend)
            continue;
         const struct mf_draw_rt *r = &draw->rt[i];
         mf_cl_emit(bcl, BLEND_CFG, b) {
            b.render_target_mask = 1u << i;
            b.color_blend_mode = r->mode_rgb;
            b.color_blend_src_factor = r->src_rgb;
            b.color_blend_dst_factor = r->dst_rgb;
            b.alpha_blend_mode = r->mode_a;
            b.alpha_blend_src_factor = r->src_a;
            b.alpha_blend_dst_factor = r->dst_a;
         }
      }
      if (blend_mask && draw->has_blend_color) {
         mf_cl_emit(bcl, BLEND_CONSTANT_COLOR, color) {
            color.red_f16 = f32_to_f16(draw->blend_color[0]);
            color.green_f16 = f32_to_f16(draw->blend_color[1]);
            color.blue_f16 = f32_to_f16(draw->blend_color[2]);
            color.alpha_f16 = f32_to_f16(draw->blend_color[3]);
         }
      }
   } else {
   mf_cl_emit(bcl, COLOR_WRITE_MASKS, mask) {
      mask.mask = draw->write_disable & 0xf;   /* bits disable writes */
   }
   mf_cl_emit(bcl, BLEND_ENABLES, en) {
      en.mask = p->blend_enable ? 0x1 : 0x0;
   }
   if (p->blend_enable && draw->blend_custom) {
      mf_cl_emit(bcl, BLEND_CFG, b) {
         b.render_target_mask = 0x1;
         b.color_blend_mode = draw->blend_mode_rgb;
         b.color_blend_src_factor = draw->blend_src_rgb;
         b.color_blend_dst_factor = draw->blend_dst_rgb;
         b.alpha_blend_mode = draw->blend_mode_a;
         b.alpha_blend_src_factor = draw->blend_src_a;
         b.alpha_blend_dst_factor = draw->blend_dst_a;
      }
   } else if (p->blend_enable) {
      /* premultiplied source-over, the WindowServer compositing default */
      mf_cl_emit(bcl, BLEND_CFG, b) {
         b.render_target_mask = 0x1;
         b.color_blend_mode = V3D_BLEND_MODE_ADD;
         b.color_blend_src_factor = V3D_BLEND_FACTOR_ONE;
         b.color_blend_dst_factor = V3D_BLEND_FACTOR_INV_SRC_ALPHA;
         b.alpha_blend_mode = V3D_BLEND_MODE_ADD;
         b.alpha_blend_src_factor = V3D_BLEND_FACTOR_ONE;
         b.alpha_blend_dst_factor = V3D_BLEND_FACTOR_INV_SRC_ALPHA;
      }
   }
   }
   if (draw->counter_bo || job->counting) {
      if (draw->counter_bo) {
         mf_job_add_bo(job, draw->counter_bo);
         job->counted = true;
      }
      mf_cl_emit(bcl, OCCLUSION_QUERY_COUNTER, counter) {
         if (draw->counter_bo)
            counter.address = mf_addr(draw->counter_bo, draw->counter_offset);
      }
      job->counting = draw->counter_bo != NULL;
   }
   /* Sample coverage mask: the hardware does not reset it to "all samples",
    * so without this packet every fragment is masked out (v3dvx_cmd_buffer.c
    * cmd_buffer_emit_sample_state, v3dx_emit.c: mask 0xf when not MSAA). */
   mf_cl_emit(bcl, SAMPLE_STATE, ss) {
      ss.coverage = 1.0f;
      ss.mask = 0xf;
   }
   if (draw->depth_bounds_enable) {
      mf_cl_emit(bcl, DEPTH_BOUNDS_TEST_LIMITS, b) {
         b.lower_test_limit = draw->depth_bounds_min;
         b.upper_test_limit = draw->depth_bounds_max;
      }
   }
   mf_cl_emit(bcl, DEPTH_OFFSET, d) {
      d.depth_offset_factor = draw->depth_bias_enable ? draw->depth_bias_factor : 0.0f;
      d.depth_offset_units = draw->depth_bias_enable ? draw->depth_bias_units : 0.0f;
      d.limit = draw->depth_bias_enable ? draw->depth_bias_limit : 0.0f;
   }
   if (!emit_var_flags(bcl, ARRAY_SIZE(fsd->flat_shade_flags), fsd->flat_shade_flags, emit_flat_cb))
      mf_cl_emit(bcl, ZERO_ALL_FLAT_SHADE_FLAGS, f);
   if (!emit_var_flags(bcl, ARRAY_SIZE(fsd->noperspective_flags), fsd->noperspective_flags, emit_nopersp_cb))
      mf_cl_emit(bcl, ZERO_ALL_NON_PERSPECTIVE_FLAGS, f);
   if (!emit_var_flags(bcl, ARRAY_SIZE(fsd->centroid_flags), fsd->centroid_flags, emit_centroid_cb))
      mf_cl_emit(bcl, ZERO_ALL_CENTROID_FLAGS, f);

   /* scissor = viewport clamped to the framebuffer, and to the draw's scissor */
   uint32_t x0 = draw->vp_x > 0 ? (uint32_t)draw->vp_x : 0;
   uint32_t y0 = draw->vp_y > 0 ? (uint32_t)draw->vp_y : 0;
   const float fx1 = fminf(draw->vp_x + draw->vp_w, (float)job->width);
   const float fy1 = fminf(draw->vp_y + draw->vp_h, (float)job->height);
   uint32_t x1 = fx1 > 0.0f ? (uint32_t)fx1 : 0;
   uint32_t y1 = fy1 > 0.0f ? (uint32_t)fy1 : 0;
   if (draw->has_scissor) {
      if (draw->sc_x0 > x0) x0 = draw->sc_x0;
      if (draw->sc_y0 > y0) y0 = draw->sc_y0;
      if (draw->sc_x1 < x1) x1 = draw->sc_x1;
      if (draw->sc_y1 < y1) y1 = draw->sc_y1;
   }
   if (x1 > x0 && y1 > y0) {
      if (job->bb_x1 <= job->bb_x0 || job->bb_y1 <= job->bb_y0) {
         job->bb_x0 = x0; job->bb_y0 = y0; job->bb_x1 = x1; job->bb_y1 = y1;
      } else {
         if (x0 < job->bb_x0) job->bb_x0 = x0;
         if (y0 < job->bb_y0) job->bb_y0 = y0;
         if (x1 > job->bb_x1) job->bb_x1 = x1;
         if (y1 > job->bb_y1) job->bb_y1 = y1;
      }
   }
   mf_cl_emit(bcl, CLIP_WINDOW, clip) {
      clip.clip_window_left_pixel_coordinate = x0;
      clip.clip_window_bottom_pixel_coordinate = y0;
      clip.clip_window_width_in_pixels = x1 > x0 ? x1 - x0 : 0;
      clip.clip_window_height_in_pixels = y1 > y0 ? y1 - y0 : 0;
   }
   mf_cl_emit(bcl, CLIPPER_XY_SCALING, clip) {
      clip.viewport_half_width_in_1_64th_of_pixel = dc.vp_scale[0] * 64.0f;
      clip.viewport_half_height_in_1_64th_of_pixel = dc.vp_scale[1] * 64.0f;
   }
   mf_cl_emit(bcl, CLIPPER_Z_SCALE_AND_OFFSET, clip) {
      clip.viewport_z_offset_zc_to_zs = dc.vp_translate[2];
      clip.viewport_z_scale_zc_to_zs = dc.vp_scale[2];
   }
   mf_cl_emit(bcl, CLIPPER_Z_MIN_MAX_CLIPPING_PLANES, clip) {
      clip.minimum_zw = fminf(zmin, zmax);
      clip.maximum_zw = fmaxf(zmin, zmax);
   }
   mf_cl_emit(bcl, VIEWPORT_OFFSET, vp) {
      float fx = dc.vp_translate[0], fy = dc.vp_translate[1];
      int32_t cx = 0, cy = 0;
      if (fx < 0) { int32_t b = (int32_t)ceilf(-fx / 64.0f); fx += 64.0f * b; cx -= b; }
      if (fy < 0) { int32_t b = (int32_t)ceilf(-fy / 64.0f); fy += 64.0f * b; cy -= b; }
      vp.fine_x = fx; vp.fine_y = fy; vp.coarse_x = cx; vp.coarse_y = cy;
   }
   mf_cl_emit(bcl, POINT_SIZE, ps) {
      ps.point_size = draw->point_size > 0.0f ? draw->point_size : 1.0f;
   }
   mf_cl_emit(bcl, LINE_WIDTH, lw) {
      lw.line_width = draw->line_width > 0.0f ? draw->line_width : 1.0f;
   }
   mf_cl_emit(bcl, VCM_CACHE_SIZE, vcm) {
      vcm.number_of_16_vertex_batches_for_binning = p->vpm_bin_Vc;
      vcm.number_of_16_vertex_batches_for_rendering = p->vpm_Vc;
   }
   if (p->has_gs) {
      mf_cl_emit(bcl, GL_SHADER_STATE_INCLUDING_GS, state) {
         state.address = rec_addr;
         state.number_of_attribute_arrays = num_attrs;
      }
   } else {
      mf_cl_emit(bcl, GL_SHADER_STATE, state) {
         state.address = rec_addr;
         state.number_of_attribute_arrays = num_attrs;
      }
   }
   const enum V3D71_Primitive prim_mode = hw_prim_mode(draw->prim_type);
   const uint32_t ninst = draw->instance_count > 1 ? draw->instance_count : 1;
   if (draw->base_vertex != 0 || draw->first_instance != 0) {
      mf_cl_emit(bcl, BASE_VERTEX_BASE_INSTANCE, bv) {
         bv.base_vertex = (uint32_t)draw->base_vertex;
         bv.base_instance = draw->first_instance;
      }
   }
   if (draw->index_bo) {
      mf_job_add_bo(job, draw->index_bo);
      const uint32_t ib_size = draw->index_buffer_size
         ? draw->index_buffer_size
         : (draw->index_bo->size > draw->index_offset ? draw->index_bo->size - draw->index_offset : 0);
      mf_cl_emit(bcl, INDEX_BUFFER_SETUP, ib) {
         ib.address = mf_addr(draw->index_bo, draw->index_offset);
         ib.size = ib_size;
      }
      const uint32_t idx_bytes = draw->index_type == MF_INDEX_U32 ? 4u
                               : (draw->index_type == MF_INDEX_U8 ? 1u : 2u);
      const uint32_t hw_idx_type = draw->index_type == MF_INDEX_U32 ? INDEX_TYPE_32_BIT
                                 : (draw->index_type == MF_INDEX_U8 ? INDEX_TYPE_8_BIT : INDEX_TYPE_16_BIT);
      if (ninst > 1) {
         mf_cl_emit(bcl, INDEXED_INSTANCED_PRIM_LIST, prim) {
            prim.mode = prim_mode;
            prim.index_type = hw_idx_type;
            prim.index_offset = draw->first_vertex * idx_bytes;
            prim.instance_length = draw->vertex_count;
            prim.number_of_instances = ninst;
            prim.enable_primitive_restarts = draw->primitive_restart;
         }
      } else {
         mf_cl_emit(bcl, INDEXED_PRIM_LIST, prim) {
            prim.mode = prim_mode;
            prim.index_type = hw_idx_type;
            prim.index_offset = draw->first_vertex * idx_bytes;
            prim.length = draw->vertex_count;
            prim.enable_primitive_restarts = draw->primitive_restart;
         }
      }
   } else if (ninst > 1) {
      mf_cl_emit(bcl, VERTEX_ARRAY_INSTANCED_PRIMS, prim) {
         prim.mode = prim_mode;
         prim.index_of_first_vertex = draw->first_vertex;
         prim.instance_length = draw->vertex_count;
         prim.number_of_instances = ninst;
      }
   } else {
      mf_cl_emit(bcl, VERTEX_ARRAY_PRIMS, prim) {
         prim.mode = prim_mode;
         prim.index_of_first_vertex = draw->first_vertex;
         prim.length = draw->vertex_count;
      }
   }
   job->draw_count++;
   return !job->failed;
}

/* ------------------------------------------------------------------------ */
/* Job end: BCL epilogue, generic tile list, RCL                             */
/* ------------------------------------------------------------------------ */

static void
pack_clear_color_rgba8(const float c[4], uint32_t *out)
{
   uint32_t v = 0;
   for (int i = 0; i < 4; i++) {
      float f = c[i] < 0.0f ? 0.0f : (c[i] > 1.0f ? 1.0f : c[i]);
      v |= unorm8_clear(f) << (8 * i);
   }
   *out = v;   /* TLB holds RGBA; BGRA swaps on load/store (r_b_swap) */
}

static uint32_t
rt_img_format(enum mf_format f)
{
   switch (f) {
   case MF_FORMAT_RG16F:         return V3D_OUTPUT_IMAGE_FORMAT_RG16F;
   case MF_FORMAT_R16F:          return V3D_OUTPUT_IMAGE_FORMAT_R16F;
   case MF_FORMAT_RGBA32F:       return V3D_OUTPUT_IMAGE_FORMAT_RGBA32F;
   case MF_FORMAT_RG32F:         return V3D_OUTPUT_IMAGE_FORMAT_RG32F;
   case MF_FORMAT_R32F:          return V3D_OUTPUT_IMAGE_FORMAT_R32F;
   case MF_FORMAT_R8_UNORM:      return V3D_OUTPUT_IMAGE_FORMAT_R8;
   case MF_FORMAT_RG8_UNORM:     return V3D_OUTPUT_IMAGE_FORMAT_RG8;
   case MF_FORMAT_BGR10A2_UNORM:
   case MF_FORMAT_RGB10A2_UNORM: return V3D_OUTPUT_IMAGE_FORMAT_RGB10_A2;
   case MF_FORMAT_RG11B10F:      return V3D_OUTPUT_IMAGE_FORMAT_R11F_G11F_B10F;
   case MF_FORMAT_RGBA8_SRGB:
   case MF_FORMAT_BGRA8_SRGB:    return V3D_OUTPUT_IMAGE_FORMAT_SRGB8_ALPHA8;
   case MF_FORMAT_RG16_UINT: return V3D_OUTPUT_IMAGE_FORMAT_RG16UI;
   case MF_FORMAT_BGR10_XR:
   case MF_FORMAT_R32_UINT: return V3D_OUTPUT_IMAGE_FORMAT_R32UI;
   case MF_FORMAT_R8_UINT:  return V3D_OUTPUT_IMAGE_FORMAT_R8UI;
   case MF_FORMAT_RGBA16F:  return V3D_OUTPUT_IMAGE_FORMAT_RGBA16F;
   case MF_FORMAT_S8:       return V3D_OUTPUT_IMAGE_FORMAT_S8;
   case MF_FORMAT_D32F:     return V3D_OUTPUT_IMAGE_FORMAT_D32F;
   case MF_FORMAT_D24S8:    return V3D_OUTPUT_IMAGE_FORMAT_D24S8;
   case MF_FORMAT_D16:      return V3D_OUTPUT_IMAGE_FORMAT_D16;
   default:                 return V3D_OUTPUT_IMAGE_FORMAT_RGBA8;
   }
}

static enum V3D71_Internal_Depth_Type
internal_depth_type(enum mf_format f)
{
   switch (f) {
   case MF_FORMAT_D24S8: return V3D_INTERNAL_TYPE_DEPTH_24;
   case MF_FORMAT_D16:   return V3D_INTERNAL_TYPE_DEPTH_16;
   default:              return V3D_INTERNAL_TYPE_DEPTH_32F;
   }
}

static uint32_t
zs_buffer_id(enum mf_format f)
{
   return f == MF_FORMAT_S8 ? STENCIL : f == MF_FORMAT_D24S8 ? ZSTENCIL : Z;
}

static void
emit_zs_loads(struct mf_job *job, struct mf_cl *cl, uint32_t layer)
{
   for (unsigned i = 0; i < 2; ++i) {
      const struct mf_zs_target *t = &job->zs[i];
      const struct mf_surface *zs = &t->surf;
      if (!zs->bo || !t->load) continue;
      mf_cl_emit(cl, LOAD_TILE_BUFFER_GENERAL, load) {
         load.buffer_to_load = zs_buffer_id(zs->format);
         load.address = mf_addr(zs->bo, zs->offset + layer * t->layer_stride);
         load.memory_format = mem_format(zs->tiling);
         load.input_image_format = rt_img_format(zs->format);
         load.height_in_ub_or_stride = zs->tiling == MF_TILING_RASTER ? zs->stride : zs->padded_height_ub;
         load.decimate_mode = job->msaa ? V3D_DECIMATE_MODE_ALL_SAMPLES : V3D_DECIMATE_MODE_SAMPLE_0;
      }
   }
}

static bool
emit_zs_stores(struct mf_job *job, struct mf_cl *cl, uint32_t layer)
{
   bool has_store = false;
   for (unsigned i = 0; i < 2; ++i) {
      const struct mf_zs_target *t = &job->zs[i];
      const struct mf_surface *zs = &t->surf;
      if (!zs->bo || !t->store) continue;
      mf_cl_emit(cl, STORE_TILE_BUFFER_GENERAL, store) {
         store.buffer_to_store = zs_buffer_id(zs->format);
         store.address = mf_addr(zs->bo, zs->offset + layer * t->layer_stride);
         store.clear_buffer_being_stored = false;
         store.output_image_format = rt_img_format(zs->format);
         store.memory_format = mem_format(zs->tiling);
         store.height_in_ub_or_stride = zs->tiling == MF_TILING_RASTER ? zs->stride : zs->padded_height_ub;
         store.decimate_mode = job->msaa ? V3D_DECIMATE_MODE_ALL_SAMPLES : V3D_DECIMATE_MODE_SAMPLE_0;
      }
      has_store = true;
   }
   return has_store;
}

/* Early clear is shared by depth and stencil. When disabled, explicitly
 * reset any aspect that will not be reloaded for the next tile. */
static bool
zs_needs_tile_clear(const struct mf_job *job)
{
   const struct mf_zs_target *z = &job->zs[0], *s = &job->zs[1];
   return (z->load != s->load) || (!z->load && (z->store || s->store));
}

/* Generic tile list of a general pass: per target load / store; of layer 'layer' of a layered
 * pass (each target's memory layer_stride bytes per layer further on) */
static void
emit_general_tile_list(struct mf_job *job, uint32_t layer)
{
   struct mf_cl *cl = &job->indirect;
   mf_cl_align(cl, 32);
   struct mf_addr start = mf_cl_address(cl);
   mf_cl_emit(cl, TILE_COORDINATES_IMPLICIT, coords);
   bool any_unloaded = false;
   for (uint32_t i = 0; i < job->nrt; i++) {
      const struct mf_rt_target *rt = &job->rt[i];
      if (!rt->surf.bo)
         continue;
      if (rt->load != MF_LOAD_LOAD) {
         any_unloaded = true;
         continue;
      }
      const struct mf_surface *s = &rt->surf;
      mf_cl_emit(cl, LOAD_TILE_BUFFER_GENERAL, load) {
         load.buffer_to_load = RENDER_TARGET_0 + i;
         load.address = mf_addr(s->bo, s->offset + layer * rt->layer_stride);
         load.memory_format = mem_format(s->tiling);
         load.input_image_format = rt_img_format(s->format);
         load.r_b_swap = swap_rb(s->format);
         load.height_in_ub_or_stride = s->tiling == MF_TILING_RASTER ? s->stride : s->padded_height_ub;
         /* 4x: all four samples of each pixel (a 2x2 block of the 2x surface) */
         load.decimate_mode = job->msaa ? V3D_DECIMATE_MODE_ALL_SAMPLES : V3D_DECIMATE_MODE_SAMPLE_0;
      }
   }
   emit_zs_loads(job, cl, layer);
   mf_cl_emit(cl, END_OF_LOADS, end);
   if (job->draw_count > 0) {
      mf_cl_emit(cl, PRIM_LIST_FORMAT, fmt) {
         fmt.primitive_type = LIST_TRIANGLES;
      }
      mf_cl_emit(cl, SET_INSTANCEID, set) {
         set.instance_id = 0;
      }
      mf_cl_emit(cl, BRANCH_TO_IMPLICIT_TILE_LIST, branch);
      if (job->counted)
         mf_cl_emit(cl, OCCLUSION_QUERY_COUNTER, counter);
   }
   bool has_store = emit_zs_stores(job, cl, layer);
   for (uint32_t i = 0; i < job->nrt; i++) {
      const struct mf_rt_target *rt = &job->rt[i];
      if (!rt->surf.bo)
         continue;
      /* 4x: the samples (ALL_SAMPLES), and / or the resolve - the average of the four
       * (DECIMATE_MODE_4X), as v3dv stores a subpass's resolve attachments from the same
       * tile buffer (v3dvx_cmd_buffer.c cmd_buffer_render_pass_emit_store) */
      for (int k = 0; k < 2; k++) {
         const struct mf_surface *s = k ? &rt->resolve : &rt->surf;
         if (k ? !job->msaa || !s->bo : !rt->store)
            continue;
         mf_cl_emit(cl, STORE_TILE_BUFFER_GENERAL, store) {
            store.buffer_to_store = RENDER_TARGET_0 + i;
            store.address = mf_addr(s->bo, s->offset + (k ? 0 : layer * rt->layer_stride));
            store.clear_buffer_being_stored = false;
            store.output_image_format = rt_img_format(s->format);
            store.r_b_swap = swap_rb(s->format);
            store.memory_format = mem_format(s->tiling);
            store.height_in_ub_or_stride = s->tiling == MF_TILING_RASTER ? s->stride : s->padded_height_ub;
            store.decimate_mode = k ? V3D_DECIMATE_MODE_4X
                                    : job->msaa ? V3D_DECIMATE_MODE_ALL_SAMPLES : V3D_DECIMATE_MODE_SAMPLE_0;
         }
         has_store = true;
      }
   }
   if (!has_store) {
      mf_cl_emit(cl, STORE_TILE_BUFFER_GENERAL, store) {
         store.buffer_to_store = NONE;
      }
   }
   /* reset the tile buffer to the clear colours for the next tile */
   if (any_unloaded || zs_needs_tile_clear(job))
      mf_cl_emit(cl, CLEAR_RENDER_TARGETS, clear);
   mf_cl_emit(cl, END_OF_TILE_MARKER, end);
   mf_cl_emit(cl, RETURN_FROM_SUB_LIST, ret);

   mf_cl_emit(&job->rcl, START_ADDRESS_OF_GENERIC_TILE_LIST, branch) {
      branch.start = start;
      branch.end = mf_cl_address(cl);
   }
}

static void
emit_generic_tile_list(struct mf_job *job, bool covered)
{
   if (job->general) {
      emit_general_tile_list(job, 0);
      return;
   }
   struct mf_cl *cl = &job->indirect;
   const struct mf_surface *s = &job->color;
   const bool swap = job->has_color && swap_rb(s->format);
   const uint32_t stride_or_ub = job->has_color
      ? (s->tiling == MF_TILING_RASTER ? s->stride : s->padded_height_ub) : 0;

   mf_cl_align(cl, 32);
   struct mf_addr start = mf_cl_address(cl);

   /* V3D 4.x/7.x only need one TILE_COORDINATES_IMPLICIT; END_OF_LOADS
    * switches from loading to rendering. */
   mf_cl_emit(cl, TILE_COORDINATES_IMPLICIT, coords);
   const uint32_t img_fmt = job->has_color ? rt_img_format(s->format) : V3D_OUTPUT_IMAGE_FORMAT_RGBA8;
   if (job->has_color && job->load == MF_LOAD_LOAD && !covered) {
      mf_cl_emit(cl, LOAD_TILE_BUFFER_GENERAL, load) {
         load.buffer_to_load = RENDER_TARGET_0;
         load.address = mf_addr(s->bo, s->offset);
         load.memory_format = mem_format(s->tiling);
         load.input_image_format = img_fmt;
         load.r_b_swap = swap;
         load.height_in_ub_or_stride = stride_or_ub;
         load.decimate_mode = V3D_DECIMATE_MODE_SAMPLE_0;
      }
      if (job->has_color1 && !job->color1_out) {
         const struct mf_surface *s1 = &job->color1;
         mf_cl_emit(cl, LOAD_TILE_BUFFER_GENERAL, load) {
            load.buffer_to_load = RENDER_TARGET_1;
            load.address = mf_addr(s1->bo, s1->offset);
            load.memory_format = mem_format(s1->tiling);
            load.input_image_format = rt_img_format(s1->format);
            load.r_b_swap = false;
            load.height_in_ub_or_stride = s1->tiling == MF_TILING_RASTER ? s1->stride : s1->padded_height_ub;
            load.decimate_mode = V3D_DECIMATE_MODE_SAMPLE_0;
         }
      }
   }
   emit_zs_loads(job, cl, 0);
   mf_cl_emit(cl, END_OF_LOADS, end);

   if (job->draw_count > 0) {
      /* The binner starts out writing tiles assuming triangles. */
      mf_cl_emit(cl, PRIM_LIST_FORMAT, fmt) {
         fmt.primitive_type = LIST_TRIANGLES;
      }
      /* PTB assumes that value to be 0, but hw will not set it. */
      mf_cl_emit(cl, SET_INSTANCEID, set) {
         set.instance_id = 0;
      }
      mf_cl_emit(cl, BRANCH_TO_IMPLICIT_TILE_LIST, branch);
      if (job->counted)
         mf_cl_emit(cl, OCCLUSION_QUERY_COUNTER, counter);
   }

   bool has_store = emit_zs_stores(job, cl, 0);
   if (job->has_color) {
      if (!job->copy_only) {
         mf_cl_emit(cl, STORE_TILE_BUFFER_GENERAL, store) {
            store.buffer_to_store = RENDER_TARGET_0;
            store.address = mf_addr(s->bo, s->offset);
            store.clear_buffer_being_stored = false;
            store.output_image_format = img_fmt;
            store.r_b_swap = swap;
            store.memory_format = mem_format(s->tiling);
            store.height_in_ub_or_stride = stride_or_ub;
            store.decimate_mode = V3D_DECIMATE_MODE_SAMPLE_0;
         }
      }
      has_store = true;
      if (job->has_copy) {
         const struct mf_surface *c = &job->copy;
         mf_cl_emit(cl, STORE_TILE_BUFFER_GENERAL, store) {
            store.buffer_to_store = RENDER_TARGET_0;
            store.address = mf_addr(c->bo, c->offset);
            store.clear_buffer_being_stored = false;
            store.output_image_format = img_fmt;
            store.r_b_swap = swap;
            store.memory_format = mem_format(c->tiling);
            store.height_in_ub_or_stride = c->tiling == MF_TILING_RASTER ? c->stride : c->padded_height_ub;
            store.decimate_mode = V3D_DECIMATE_MODE_SAMPLE_0;
         }
      }
      if (job->has_color1 && (!job->color1_out || job->color1_store)) {
         const struct mf_surface *s1 = &job->color1;
         mf_cl_emit(cl, STORE_TILE_BUFFER_GENERAL, store) {
            store.buffer_to_store = RENDER_TARGET_1;
            store.address = mf_addr(s1->bo, s1->offset);
            store.clear_buffer_being_stored = false;
            store.output_image_format = rt_img_format(s1->format);
            store.r_b_swap = swap_rb(s1->format);
            store.memory_format = mem_format(s1->tiling);
            store.height_in_ub_or_stride = s1->tiling == MF_TILING_RASTER ? s1->stride : s1->padded_height_ub;
            store.decimate_mode = V3D_DECIMATE_MODE_SAMPLE_0;
         }
      }
   }
   if (!has_store) {
      mf_cl_emit(cl, STORE_TILE_BUFFER_GENERAL, store) {
         store.buffer_to_store = NONE;
      }
   }
   if ((job->has_color && job->load != MF_LOAD_LOAD) || zs_needs_tile_clear(job))
      mf_cl_emit(cl, CLEAR_RENDER_TARGETS, clear);
   mf_cl_emit(cl, END_OF_TILE_MARKER, end);
   mf_cl_emit(cl, RETURN_FROM_SUB_LIST, ret);

   mf_cl_emit(&job->rcl, START_ADDRESS_OF_GENERIC_TILE_LIST, branch) {
      branch.start = start;
      branch.end = mf_cl_address(cl);
   }
}

/* the frame in supertiles: at most 255 of them, each st_w x st_h tiles */
static void
supertile_grid(const struct mf_job *job, uint32_t *st_w, uint32_t *st_h, uint32_t *fw, uint32_t *fh)
{
   const PectinGrid grid = pectin_grid(job->draw_tiles_x, job->draw_tiles_y, 255);
   *st_w = grid.width;
   *st_h = grid.height;
   *fw = grid.columns;
   *fh = grid.rows;
}

static bool
cover_usable(const struct mf_job *job)
{
   return job->tile_cover && job->render_bbox_only && !job->general && !job->has_zs && job->has_color &&
          job->load == MF_LOAD_LOAD && (job->draw_count > 0 || job->copy_only) &&
          job->cover_draws == job->draw_count;
}

static bool
rect_clip(const struct mf_job *job, const struct mf_rect *r, struct mf_rect *o)
{
   o->x0 = r->x0 > 0 ? r->x0 : 0;
   o->y0 = r->y0 > 0 ? r->y0 : 0;
   o->x1 = r->x1 < (int)job->width ? r->x1 : (int)job->width;
   o->y1 = r->y1 < (int)job->height ? r->y1 : (int)job->height;
   return o->x0 < o->x1 && o->y0 < o->y1;
}

bool
mf_job_touches(const struct mf_job *job, const struct mf_rect *rect)
{
   struct mf_rect r;
   if (!cover_usable(job))
      return true;
   if (!rect_clip(job, rect, &r))
      return false;
   uint32_t st_w, st_h, fw, fh;
   supertile_grid(job, &st_w, &st_h, &fw, &fh);
   const int sw = (int)(st_w * job->tile_w), sh = (int)(st_h * job->tile_h);
   for (int y = r.y0 / sh; y <= (r.y1 - 1) / sh; y++)
      for (int x = r.x0 / sw; x <= (r.x1 - 1) / sw; x++) {
         const uint32_t b = (uint32_t)y * fw + (uint32_t)x;
         if (job->cover_touch[b / 32] & (1u << (b % 32)))
            return true;
      }
   return false;
}

static void
touch_supertiles(struct mf_job *job, const struct mf_rect *touch, uint32_t ntouch)
{
   uint32_t st_w, st_h, fw, fh;
   supertile_grid(job, &st_w, &st_h, &fw, &fh);
   const int sw = (int)(st_w * job->tile_w), sh = (int)(st_h * job->tile_h);
   struct mf_rect r;
   for (uint32_t i = 0; i < ntouch; i++) {
      if (!rect_clip(job, &touch[i], &r))
         continue;
      for (int y = r.y0 / sh; y <= (r.y1 - 1) / sh; y++)
         for (int x = r.x0 / sw; x <= (r.x1 - 1) / sw; x++) {
            const uint32_t b = (uint32_t)y * fw + (uint32_t)x;
            job->cover_touch[b / 32] |= 1u << (b % 32);
         }
   }
}

static bool
job_copy(struct mf_job *job, const struct mf_surface *copy, const struct mf_rect *rects, uint32_t n)
{
   if (job->failed || job->general || job->has_zs || job->has_color1 || job->has_copy || !job->has_color ||
       job->bo_count >= MF_MAX_JOB_BOS || copy->format != job->color.format ||
       copy->width != job->width || copy->height != job->height || copy->bo->handle == job->color.bo->handle)
      return false;
   mf_job_add_bo(job, copy->bo);
   job->copy = *copy;
   job->has_copy = true;
   /* The bounding box selects the tiles when some draw did not report its rectangles. */
   for (uint32_t i = 0; i < n; i++) {
      struct mf_rect r;
      if (!rect_clip(job, &rects[i], &r))
         continue;
      const bool empty = job->bb_x1 <= job->bb_x0 || job->bb_y1 <= job->bb_y0;
      if (empty || (uint32_t)r.x0 < job->bb_x0) job->bb_x0 = (uint32_t)r.x0;
      if (empty || (uint32_t)r.y0 < job->bb_y0) job->bb_y0 = (uint32_t)r.y0;
      if (empty || (uint32_t)r.x1 > job->bb_x1) job->bb_x1 = (uint32_t)r.x1;
      if (empty || (uint32_t)r.y1 > job->bb_y1) job->bb_y1 = (uint32_t)r.y1;
   }
   if (job->tile_cover)
      touch_supertiles(job, rects, n);
   return true;
}

bool
mf_job_copy(struct mf_job *job, const struct mf_surface *copy, const struct mf_rect *rects, uint32_t n)
{
   return job->draw_count && job_copy(job, copy, rects, n);
}

bool
mf_job_copy_only(struct mf_job *job, const struct mf_surface *copy, const struct mf_rect *rects, uint32_t n)
{
   if (job->draw_count || job->load != MF_LOAD_LOAD || !job_copy(job, copy, rects, n))
      return false;
   job->copy_only = true;
   return true;
}

static bool
part_memory(const struct mf_job *part, const struct mf_bo *bo)
{
   return bo == part->rcl_bo || bo == part->tile_alloc || bo == part->tile_state;
}

bool
mf_job_call(struct mf_job *job, struct mf_job *part)
{
   const struct mf_rt_target *rt = &part->rt[0];
   const struct mf_surface *a = &job->color, *b = &rt->surf;
   if (job->failed || job->general || !job->has_color || job->has_color1 || job->has_copy || job->has_zs ||
       part->failed || !part->general || part->nrt != 1 || part->layers != 1 || part->msaa || part->has_zs ||
       !part->draw_count || !part->render_bbox_only || rt->load != MF_LOAD_LOAD || !rt->store || rt->resolve.bo ||
       !b->bo || a->bo->handle != b->bo->handle || a->format != b->format ||
       (a->format != MF_FORMAT_RGBA8_UNORM && a->format != MF_FORMAT_BGRA8_UNORM && a->format != MF_FORMAT_RGBA16F) ||
       a->offset != b->offset || a->stride != b->stride || a->tiling != b->tiling ||
       job->width != part->width || job->height != part->height || job->tile_w != part->tile_w ||
       job->tile_h != part->tile_h || part->bb_x1 <= part->bb_x0 || part->bb_y1 <= part->bb_y0 ||
       !mf_job_has_room(job, 1024, 4096) || !mf_job_has_room(part, 64, 0))
      return false;
   uint32_t fresh = 0;
   for (uint32_t i = 0; i < part->bo_count; i++) {
      bool known = part_memory(part, part->bos[i]);
      for (uint32_t k = 0; k < job->bo_count && !known; k++)
         known = job->bos[k] == part->bos[i] || (part->bos[i]->handle && job->bos[k]->handle == part->bos[i]->handle);
      fresh += !known;
   }
   if (job->bo_count + fresh > MF_MAX_JOB_BOS)
      return false;
   for (uint32_t i = 0; i < part->bo_count; i++) {
      struct mf_bo *bo = part->bos[i];
      if (part_memory(part, bo))
         continue;
      for (uint32_t k = 0; k < job->bo_count; k++)
         if (job->bos[k]->handle == bo->handle && !bo->no_sync)
            job->bos[k]->no_sync = false;
      mf_job_add_bo(job, bo);
   }
   mf_cl_emit(&part->bcl, RETURN_FROM_SUB_LIST, ret);
   mf_bo_wrote(part->bcl_bo, mf_cl_offset(&part->bcl));
   mf_bo_wrote(part->indirect_bo, mf_cl_offset(&part->indirect));
   mf_cl_emit(&job->bcl, BRANCH_TO_SUB_LIST, branch) {
      branch.address = mf_addr(part->bcl_bo, part->draws_at);
   }

   uint32_t st_w, st_h, fw, fh;
   supertile_grid(job, &st_w, &st_h, &fw, &fh);
   const uint32_t sw = st_w * job->tile_w, sh = st_h * job->tile_h;
   struct mf_rect s = { (int)(part->bb_x0 / sw), (int)(part->bb_y0 / sh), (int)((part->bb_x1 - 1) / sw + 1),
                        (int)((part->bb_y1 - 1) / sh + 1) };
   if (part->tile_cover && part->cover_draws == part->draw_count) {
      struct mf_rect t = { (int)fw, (int)fh, 0, 0 };
      for (uint32_t i = 0; i < 8; i++)
         job->cover_touch[i] |= part->cover_touch[i];
      for (int y = s.y0; y < s.y1; y++)
         for (int x = s.x0; x < s.x1; x++) {
            const uint32_t bit = (uint32_t)y * fw + (uint32_t)x;
            if (!(part->cover_touch[bit / 32] & (1u << (bit % 32))))
               continue;
            t = (struct mf_rect){ x < t.x0 ? x : t.x0, y < t.y0 ? y : t.y0,
                                  x + 1 > t.x1 ? x + 1 : t.x1, y + 1 > t.y1 ? y + 1 : t.y1 };
         }
      if (t.x0 < t.x1)
         s = t;
      job->cover_draws += part->cover_draws;
   } else {
      const struct mf_rect box = { (int)part->bb_x0, (int)part->bb_y0, (int)part->bb_x1, (int)part->bb_y1 };
      touch_supertiles(job, &box, 1);
      job->cover_draws += part->draw_count;
   }
   s = (struct mf_rect){ s.x0 * (int)sw, s.y0 * (int)sh, s.x1 * (int)sw, s.y1 * (int)sh };
   rect_clip(job, &s, &part->store_bounds);

   const bool empty = job->bb_x1 <= job->bb_x0 || job->bb_y1 <= job->bb_y0;
   if (empty || part->bb_x0 < job->bb_x0) job->bb_x0 = part->bb_x0;
   if (empty || part->bb_y0 < job->bb_y0) job->bb_y0 = part->bb_y0;
   if (empty || part->bb_x1 > job->bb_x1) job->bb_x1 = part->bb_x1;
   if (empty || part->bb_y1 > job->bb_y1) job->bb_y1 = part->bb_y1;
   job->draw_count += part->draw_count;
   return !job->failed;
}

void
mf_job_cover(struct mf_job *job, const struct mf_rect *touch, uint32_t ntouch,
             const struct mf_rect *full, uint32_t nfull)
{
   if (!job->tile_cover)
      return;
   uint32_t st_w, st_h, fw, fh;
   supertile_grid(job, &st_w, &st_h, &fw, &fh);
   const int sw = (int)(st_w * job->tile_w), sh = (int)(st_h * job->tile_h);
   job->cover_draws++;
   struct mf_rect r;
   touch_supertiles(job, touch, ntouch);
   if (!nfull)
      return;
   /* Rectangles of one region do not overlap, so their areas within a supertile add up. Without
    * that property only a single rectangle can prove a supertile covered. */
   bool disjoint = nfull <= 64;
   for (uint32_t i = 0; i < nfull && disjoint; i++)
      for (uint32_t k = i + 1; k < nfull; k++)
         if (full[i].x0 < full[k].x1 && full[k].x0 < full[i].x1 &&
             full[i].y0 < full[k].y1 && full[k].y0 < full[i].y1) {
            disjoint = false;
            break;
         }
   uint32_t area[256];
   memset(area, 0, sizeof(area));
   for (uint32_t i = 0; i < nfull; i++) {
      if (!rect_clip(job, &full[i], &r))
         continue;
      for (int y = r.y0 / sh; y <= (r.y1 - 1) / sh; y++)
         for (int x = r.x0 / sw; x <= (r.x1 - 1) / sw; x++) {
            const uint32_t b = (uint32_t)y * fw + (uint32_t)x;
            const int ex = (x + 1) * sw < (int)job->width ? (x + 1) * sw : (int)job->width;
            const int ey = (y + 1) * sh < (int)job->height ? (y + 1) * sh : (int)job->height;
            const int ax = (r.x1 < ex ? r.x1 : ex) - (r.x0 > x * sw ? r.x0 : x * sw);
            const int ay = (r.y1 < ey ? r.y1 : ey) - (r.y0 > y * sh ? r.y0 : y * sh);
            area[b] = disjoint ? area[b] + (uint32_t)(ax * ay) : (uint32_t)(ax * ay);
            if (area[b] == (uint32_t)((ex - x * sw) * (ey - y * sh)))
               job->cover_full[b / 32] |= 1u << (b % 32);
         }
   }
}

uint64_t
mf_job_render_px(const struct mf_job *job)
{
   if (!job->render_bbox_only || job->load != MF_LOAD_LOAD)
      return (uint64_t)job->width * job->height;
   if (job->bb_x1 <= job->bb_x0 || job->bb_y1 <= job->bb_y0)
      return 0;
   if (!cover_usable(job))
      return (uint64_t)(job->bb_x1 - job->bb_x0) * (job->bb_y1 - job->bb_y0);
   uint32_t st_w, st_h, fw, fh;
   supertile_grid(job, &st_w, &st_h, &fw, &fh);
   const uint32_t sw = st_w * job->tile_w, sh = st_h * job->tile_h;
   uint64_t px = 0;
   for (uint32_t b = 0; b < fw * fh; b++)
      if (job->cover_touch[b / 32] & (1u << (b % 32))) {
         const uint32_t x = b % fw * sw, y = b / fw * sh;
         px += (uint64_t)(x + sw < job->width ? sw : job->width - x) * (y + sh < job->height ? sh : job->height - y);
      }
   return px;
}

bool
mf_job_end(struct mf_job *job, struct mf_submit_cl *submit)
{
   struct mf_device *dev = job->dev;
   memset(submit, 0, sizeof(*submit));

   /* BCL epilogue: FLUSH caps the bin lists with a return. */
   uint32_t bcl_start = job->bcl_bo->offset;
   uint32_t bcl_end = bcl_start;
   if (job->draw_count > 0) {
      mf_cl_emit(&job->bcl, FLUSH, flush);
      bcl_end = bcl_start + mf_cl_offset(&job->bcl);
   }

   struct mf_cl *rcl = &job->rcl;
   /* Common config must be the first TILE_RENDERING_MODE_CFG and
    * ZS_CLEAR_VALUES the last. */
   const bool zs_needs_load = job->zs[0].load || job->zs[1].load;
   const bool zs_needs_store = job->zs[0].store || job->zs[1].store;
   mf_cl_emit(rcl, TILE_RENDERING_MODE_CFG_COMMON, config) {
      config.early_z_disable = true;
      config.depth_buffer_disable = false;
      if (job->has_zs) {
         config.internal_depth_type = internal_depth_type(job->zs_format);
         config.early_depth_stencil_clear = !zs_needs_load && !zs_needs_store;
      } else {
         config.early_depth_stencil_clear = false;
      }
      config.image_width_pixels = job->width;
      config.image_height_pixels = job->height;
      config.number_of_render_targets = job->general ? (job->nrt ? job->nrt : 1) : (job->has_color1 ? 2 : 1);
      config.multisample_mode_4x = job->msaa;
      config.double_buffer_in_non_ms_mode = false;
      config.log2_tile_width = log2_tile_size(job->tile_w);
      config.log2_tile_height = log2_tile_size(job->tile_h);
   }
   if (job->general) {
      /* every target slot gets a configuration (empty slots a minimal one)
       * so FS output n always lands in tile-buffer target n */
      uint32_t base = 0;
      const uint32_t n = job->nrt ? job->nrt : 1;
      for (uint32_t i = 0; i < n; i++) {
         const struct mf_rt_target *t = i < job->nrt ? &job->rt[i] : NULL;
         const enum mf_format f = t && t->surf.bo ? t->surf.format : MF_FORMAT_RGBA8_UNORM;
         uint32_t type, bpp, bytes, w[4];
         rt_internal(f, &type, &bpp, &bytes);
         rt_clear_words(f, t ? t->clear : (const float[4]){ 0, 0, 0, 0 }, w);
         const uint32_t stride = v3d_compute_rt_row_row_stride_128_bits(job->tile_w, v3d_internal_bpp_words(bpp));
         mf_cl_emit(rcl, TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART1, rt) {
            rt.clear_color_low_bits = w[0];
            rt.internal_bpp = bpp;
            rt.internal_type_and_clamping = type == V3D_INTERNAL_TYPE_16F ? V3D_RENDER_TARGET_TYPE_CLAMP_16F
                                          : type == V3D_INTERNAL_TYPE_32F ? V3D_RENDER_TARGET_TYPE_CLAMP_32F
                                          : type == V3D_INTERNAL_TYPE_16UI ? V3D_RENDER_TARGET_TYPE_CLAMP_16UI
                                          : type == V3D_INTERNAL_TYPE_32UI ? V3D_RENDER_TARGET_TYPE_CLAMP_32UI
                                          : type == V3D_INTERNAL_TYPE_8UI ? V3D_RENDER_TARGET_TYPE_CLAMP_8UI
                                                                          : V3D_RENDER_TARGET_TYPE_CLAMP_8;
            rt.stride = stride;
            rt.base_address = base;
            rt.render_target_number = i;
         }
         base += (job->tile_h * stride) / 8;
         if (bpp >= V3D_INTERNAL_BPP_64) {
            mf_cl_emit(rcl, TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART2, rt) {
               rt.clear_color_mid_bits = ((uint64_t)w[1]) | (((uint64_t)(w[2] & 0xff)) << 32);
               rt.render_target_number = i;
            }
         }
         if (bpp >= V3D_INTERNAL_BPP_128) {
            mf_cl_emit(rcl, TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART3, rt) {
               rt.clear_color_top_bits = (((uint64_t)(w[2] & 0xffffff00)) >> 8) | (((uint64_t)w[3]) << 24);
               rt.render_target_number = i;
            }
         }
      }
   }
   if (!job->general) {
      uint32_t clear_word = 0;
      pack_clear_color_rgba8(job->clear_color, &clear_word);
      const bool is_f16 = job->has_color && job->color.format == MF_FORMAT_RGBA16F;
      const uint32_t bpp0 = is_f16 ? V3D_INTERNAL_BPP_64 : V3D_INTERNAL_BPP_32;
      const uint32_t stride0 = v3d_compute_rt_row_row_stride_128_bits(job->tile_w, v3d_internal_bpp_words(bpp0));
      mf_cl_emit(rcl, TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART1, rt) {
         rt.clear_color_low_bits = is_f16 ? 0 : clear_word;
         rt.internal_bpp = bpp0;
         rt.internal_type_and_clamping = (job->has_color && job->color.format == MF_FORMAT_R32_UINT)
                                            ? V3D_RENDER_TARGET_TYPE_CLAMP_32UI
                                        : is_f16 ? V3D_RENDER_TARGET_TYPE_CLAMP_16F
                                                 : V3D_RENDER_TARGET_TYPE_CLAMP_8;
         rt.stride = stride0;
         rt.base_address = 0;
         rt.render_target_number = 0;
      }
      if (is_f16) {
         mf_cl_emit(rcl, TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART2, rt) {
            rt.clear_color_mid_bits = 0;
            rt.render_target_number = 0;
         }
      }
      if (job->has_color1) {
         const uint32_t bpp1 = V3D_INTERNAL_BPP_32;
         const uint32_t stride1 = v3d_compute_rt_row_row_stride_128_bits(job->tile_w, v3d_internal_bpp_words(bpp1));
         mf_cl_emit(rcl, TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART1, rt) {
            rt.clear_color_low_bits = 0;
            rt.internal_bpp = bpp1;
            rt.internal_type_and_clamping = job->color1.format == MF_FORMAT_R8_UINT ? V3D_RENDER_TARGET_TYPE_CLAMP_8UI
                                                                                     : V3D_RENDER_TARGET_TYPE_CLAMP_8;
            rt.stride = stride1;
            rt.base_address = (job->tile_h * stride0) / 8;
            rt.render_target_number = 1;
         }
      }
   }
   mf_cl_emit(rcl, TILE_RENDERING_MODE_CFG_ZS_CLEAR_VALUES, clear) {
      clear.z_clear_value = job->has_zs ? job->clear_depth : 1.0f;
      clear.stencil_clear_value = job->has_zs ? job->clear_stencil : 0;
   }
   /* Must match TILE_BINNING_MODE_CFG's initial block size (default 64B). */
   mf_cl_emit(rcl, TILE_LIST_INITIAL_BLOCK_SIZE, init) {
      init.use_auto_chained_tile_lists = true;
      init.size_of_first_block_in_chained_tile_lists = TILE_ALLOCATION_BLOCK_SIZE_64B;
   }

   /* emit_render_layer(), layer 0 */
   mf_cl_emit(rcl, MULTICORE_RENDERING_TILE_LIST_SET_BASE, list) {
      list.address = mf_addr(job->tile_alloc, 0);
   }
   uint32_t st_w, st_h, fw, fh;
   supertile_grid(job, &st_w, &st_h, &fw, &fh);
   mf_cl_emit(rcl, MULTICORE_RENDERING_SUPERTILE_CFG, config) {
      config.number_of_bin_tile_lists = 1;
      config.total_frame_width_in_tiles = job->draw_tiles_x;
      config.total_frame_height_in_tiles = job->draw_tiles_y;
      config.supertile_width_in_tiles = st_w;
      config.supertile_height_in_tiles = st_h;
      config.total_frame_width_in_supertiles = fw;
      config.total_frame_height_in_supertiles = fh;
   }

   /* Initial tile-buffer clear + GFXH-1742 workaround (two dummy stores). */
   mf_cl_emit(rcl, TILE_COORDINATES, coords) {
      coords.tile_column_number = 0;
      coords.tile_row_number = 0;
   }
   for (int i = 0; i < 2; i++) {
      if (i > 0)
         mf_cl_emit(rcl, TILE_COORDINATES, coords);
      mf_cl_emit(rcl, END_OF_LOADS, end);
      mf_cl_emit(rcl, STORE_TILE_BUFFER_GENERAL, store) {
         store.buffer_to_store = NONE;
      }
      if (i == 0)
         mf_cl_emit(rcl, CLEAR_RENDER_TARGETS, clear);
      mf_cl_emit(rcl, END_OF_TILE_MARKER, end);
   }
   mf_cl_emit(rcl, FLUSH_VCD_CACHE, flush);

   const bool cover = cover_usable(job);
   if (!cover)
      emit_generic_tile_list(job, false);

   /* supertile range: everything, or only what the draws can touch */
   uint32_t sx0 = 0, sy0 = 0, sx1 = fw, sy1 = fh;
   bool all_load = false;
   if (job->general) {
      all_load = true;
      for (uint32_t i = 0; i < job->nrt; i++) {
         /* a resolve covers the whole target, drawn on or not */
         if (job->rt[i].surf.bo && (job->rt[i].load != MF_LOAD_LOAD || (job->msaa && job->rt[i].resolve.bo))) {
            all_load = false;
            break;
         }
      }
   } else {
      all_load = (job->load == MF_LOAD_LOAD);
   }
   /* Depth/stencil allows bbox clipping when absent, transient (not stored to memory),
    * or loaded from memory (MF_LOAD_LOAD). */
   const bool zs_ok = (!job->zs[0].store || job->zs[0].load) && (!job->zs[1].store || job->zs[1].load);
   if (job->render_bbox_only && all_load && zs_ok) {
      if (job->bb_x1 > job->bb_x0 && job->bb_y1 > job->bb_y0) {
         const uint32_t spw = st_w * job->tile_w, sph = st_h * job->tile_h;
         sx0 = job->bb_x0 / spw;
         sy0 = job->bb_y0 / sph;
         sx1 = DIV_ROUND_UP_U(job->bb_x1, spw);
         sy1 = DIV_ROUND_UP_U(job->bb_y1, sph);
         if (sx1 > fw) sx1 = fw;
         if (sy1 > fh) sy1 = fh;
      } else {
         sx1 = sx0 + 1; /* nothing drawn: one supertile keeps the RCL well-formed */
         sy1 = sy0 + 1;
      }
   }
   /* layer 0's tile list was set up above; a layered pass renders each further layer from
    * its own tile lists (64 bytes per tile and layer: v3dvx_cmd_buffer.c
    * cmd_buffer_emit_render_pass_layer_rcl) with its own generic tile list */
   const uint32_t nlayers = job->general && job->layers > 1 ? job->layers : 1;
   uint32_t ncover = 0;
   /* tilecover: the touched supertiles, first the ones that need their old contents, then the
    * overwritten ones with a tile list that does not load. Each group gets its own tile list base and
    * generic list, the sequence a layered pass already uses. */
   for (int covered = 0; cover && covered < 2; covered++) {
      bool first = true;
      for (uint32_t b = 0; b < fw * fh; b++) {
         const uint32_t bit = 1u << (b % 32);
         if (!(job->cover_touch[b / 32] & bit) || !!(job->cover_full[b / 32] & bit) != covered)
            continue;
         if (first) {
            if (ncover)
               mf_cl_emit(rcl, MULTICORE_RENDERING_TILE_LIST_SET_BASE, list) {
                  list.address = mf_addr(job->tile_alloc, 0);
               }
            emit_generic_tile_list(job, covered);
            first = false;
         }
         mf_cl_emit(rcl, SUPERTILE_COORDINATES, coords) {
            coords.column_number_in_supertiles = b % fw;
            coords.row_number_in_supertiles = b / fw;
         }
         ncover++;
      }
   }
   if (cover && !ncover)
      emit_generic_tile_list(job, false); /* nothing to draw: the single supertile below */
   /* General passes keep their normal load/store list. Only skip coordinates
    * when every draw supplied a conservative mask for the same attachment. */
   const bool sparse = job->general && job->tile_cover && job->render_bbox_only && all_load &&
                       !job->has_zs && !job->msaa && nlayers == 1 && job->nrt == 1 &&
                       job->draw_count && job->cover_draws == job->draw_count;
   uint32_t emitted = 0, left = fw, top = fh, right = 0, bottom = 0;
   for (uint32_t l = 0; l < nlayers && !ncover; l++) {
      if (l) {
         mf_cl_emit(rcl, MULTICORE_RENDERING_TILE_LIST_SET_BASE, list) {
            list.address = mf_addr(job->tile_alloc, 64 * l * job->draw_tiles_x * job->draw_tiles_y);
         }
         emit_general_tile_list(job, l);
      }
      for (uint32_t y = sy0; y < sy1; y++) {
         for (uint32_t x = sx0; x < sx1; x++) {
            if (sparse) {
               const uint32_t b = y * fw + x;
               if (!(job->cover_touch[b / 32] & (1u << (b % 32))))
                  continue;
               if (x < left) left = x;
               if (y < top) top = y;
               if (x + 1 > right) right = x + 1;
               if (y + 1 > bottom) bottom = y + 1;
               ++emitted;
            }
            mf_cl_emit(rcl, SUPERTILE_COORDINATES, coords) {
               coords.column_number_in_supertiles = x;
               coords.row_number_in_supertiles = y;
            }
         }
      }
   }
   if (sparse) {
      if (emitted) {
         sx0 = left; sy0 = top; sx1 = right; sy1 = bottom;
      } else {
         /* Even a fully clipped job needs one coordinate. */
         mf_cl_emit(rcl, SUPERTILE_COORDINATES, coords) {
            coords.column_number_in_supertiles = sx0;
            coords.row_number_in_supertiles = sy0;
         }
         sx1 = sx0 + 1; sy1 = sy0 + 1;
      }
   }
   mf_cl_emit(rcl, END_OF_RENDERING, end);

   if (job->failed)
      return false;

   job->store_bounds = (struct mf_rect){0};
   if (job->general && job->render_bbox_only && all_load && !cover && nlayers == 1 &&
       sx0 < sx1 && sy0 < sy1) {
      const uint32_t w = st_w * job->tile_w, h = st_h * job->tile_h;
      job->store_bounds = (struct mf_rect){
         sx0 * w, sy0 * h,
         sx1 * w < job->width ? sx1 * w : job->width,
         sy1 * h < job->height ? sy1 * h : job->height,
      };
   }
   job->perf_st_emit = ncover ? ncover : emitted ? emitted : (sx1 - sx0) * (sy1 - sy0) * nlayers;
   job->perf_st_grid = fw * fh * nlayers;
   submit->bcl_start = bcl_start;
   submit->bcl_end = bcl_end;
   submit->rcl_start = job->rcl_bo->offset;
   submit->rcl_end = job->rcl_bo->offset + mf_cl_offset(rcl);
   submit->qma = job->tile_alloc->offset;
   submit->qms = job->tile_alloc->size;
   submit->qts = job->tile_state->offset;
   mf_bo_wrote(job->bcl_bo, mf_cl_offset(&job->bcl));
   mf_bo_wrote(job->rcl_bo, mf_cl_offset(rcl));
   mf_bo_wrote(job->indirect_bo, mf_cl_offset(&job->indirect));
   uint64_t cl_sync_bytes = 0, cl_skip_bytes = 0;
   for (uint32_t i = 0; i < job->bo_count; i++) {
      struct mf_bo *b = job->bos[i];
      submit->bo_handles[i] = b->handle;
      submit->bo_upload_bytes[i] = b->upload_bytes;
      const uint64_t bsz = b->upload_bytes ? b->upload_bytes : (b->size && b->size != ~0u) ? (uint64_t)b->size : 0;
      const bool mapped = b->map != NULL || b->client_mapped;
      if (b->no_sync && i < 64) {
         submit->bo_nosync_mask |= 1ull << i;
         if (mapped)
            cl_skip_bytes += bsz;
         /* Only large CPU-mapped buffers benefit from userspace sync. The kernel skips unmapped buffers. */
         if (mapped && b->size >= 65536u && b->size != ~0u)
            submit->prefer_userspace_sync = true;
      } else if (mapped) {
         cl_sync_bytes += bsz;
      }
   }
   if (cl_sync_bytes || cl_skip_bytes)
      mf_perf_record_sync(0, cl_sync_bytes, cl_skip_bytes, 0, 0);
   job->perf_sync_bytes = cl_sync_bytes;
   job->perf_skip_bytes = cl_skip_bytes;
   submit->bo_handle_count = job->bo_count;
   (void)dev;
   return true;
}

void
mf_job_destroy(struct mf_job *job)
{
   struct mf_device *dev = job->dev;
   if (job->pooled) {
      job->bcl_bo = job->rcl_bo = job->indirect_bo = job->tile_alloc = job->tile_state = NULL;
      return;
   }
   mf_bo_destroy(dev, job->bcl_bo);
   mf_bo_destroy(dev, job->rcl_bo);
   mf_bo_destroy(dev, job->indirect_bo);
   mf_bo_destroy(dev, job->tile_alloc);
   mf_bo_destroy(dev, job->tile_state);
   job->bcl_bo = job->rcl_bo = job->indirect_bo = job->tile_alloc = job->tile_state = NULL;
}

/* ------------------------------------------------------------------------ */
/* Compute shader dispatch (V3D 7.1 CSD)                                    */
/* ------------------------------------------------------------------------ */

static void
csd_add_bo(struct mf_submit_csd *sub, struct mf_bo *bo, bool writable,
           struct mf_bo **bo_ptrs)
{
   if (!bo)
      return;
   for (uint32_t i = 0; i < sub->bo_handle_count; i++) {
      if (sub->bo_handles[i] == bo->handle) {
         if (i < 64) {
            if (!bo->no_sync)
               sub->bo_pre_nosync_mask &= ~(1ull << i);
            if (writable && !bo->no_sync && !bo->no_post_sync)
               sub->bo_post_nosync_mask &= ~(1ull << i);
         }
         if (bo_ptrs && bo_ptrs[i] && bo->size != ~0u &&
             (bo_ptrs[i]->size == ~0u || bo->size > bo_ptrs[i]->size))
            bo_ptrs[i] = bo;
         return;
      }
   }
   if (sub->bo_handle_count < MF_MAX_JOB_BOS) {
      const uint32_t idx = sub->bo_handle_count++;
      sub->bo_handles[idx] = bo->handle;
      if (bo_ptrs)
         bo_ptrs[idx] = bo;
      if (idx < 64) {
         if (bo->no_sync) {
            sub->bo_pre_nosync_mask |= 1ull << idx;
            sub->bo_post_nosync_mask |= 1ull << idx;
         } else if (!writable || bo->no_post_sync) {
            sub->bo_post_nosync_mask |= 1ull << idx;
         }
      }
   }
}

bool
mf_compute_run(struct mf_device *dev, const struct mf_compute_dispatch *disp)
{
   if (!dev || !dev->ops->submit_csd || !disp || !disp->pipeline || !disp->pipeline->cs.bo)
      return false;
   if (disp->wg_x == 0 || disp->wg_y == 0 || disp->wg_z == 0)
      return true;

   const struct mf_compute_pipeline *p = disp->pipeline;
   const struct v3d_compute_prog_data *cpd = (const void *)p->cs.prog_data;
   const uint32_t num_wgs = disp->wg_x * disp->wg_y * disp->wg_z;
   const uint32_t wg_size = cpd->local_size[0] * cpd->local_size[1] * cpd->local_size[2];
   if (wg_size == 0)
      return false;

   /* uniform stream, then the texture / sampler states: sized for the program (long kernels -
    * CoreImage's 13-tap blurs with their weights inline - need more than 2 KiB of uniforms).
    * Reuse grow-only scratch BOs on dev to avoid per-dispatch kernel BO alloc/civac/MMU-map churn. */
   const uint32_t unif_bytes = ALIGN_U(p->cs.prog_data->uniforms.count * 4u, 256u);
   const uint32_t state_bytes = 2048;
   const uint32_t unif_need = unif_bytes + state_bytes;
   if (!dev->csd_unif_bo || dev->csd_unif_bo->size < unif_need) {
      struct mf_bo *nb = mf_bo_create(dev, unif_need, "csd_unif");
      if (!nb) {
         fprintf(stderr, "mfv3d csd: no uniform buffer (%u bytes)\n", unif_need);
         return false;
      }
      if (dev->csd_unif_bo)
         mf_bo_destroy(dev, dev->csd_unif_bo);
      dev->csd_unif_bo = nb;
   }
   struct mf_bo *unif_bo = dev->csd_unif_bo;
   if (unif_bo && unif_bo->map)
      memset(unif_bo->map, 0, unif_need);

   struct mf_bo *shared_bo = NULL;
   if (cpd->shared_size > 0) {
      /* V3D 7.1 ISA (Mesa nir_to_vir.c): wg_in_mem is masked to (16 - local_bits)
       * bits when wg_size > 1 (local_bits = log2_ceil(max(wg_size, 64)) in 6..8,
       * so at most 1024/512/256 concurrent slots), or 16 bits for wg_size == 1.
       * GPU-side zero-init runs at shader entry, so shared_bo stays unmapped. */
      uint32_t max_slots;
      if (wg_size == 1u) {
         max_slots = 1u << 16;
      } else {
         uint32_t pow2 = 64u;
         while (pow2 < wg_size && pow2 < 256u)
            pow2 <<= 1;
         const uint32_t local_bits = (uint32_t)__builtin_ctz(pow2);
         max_slots = 1u << (16u - local_bits);
      }
      const uint32_t sh_wgs = num_wgs < max_slots ? num_wgs : max_slots;
      const uint32_t sh_sz = ALIGN_U(cpd->shared_size * sh_wgs, 4096u);
      if (!dev->csd_shared_bo || dev->csd_shared_bo->size < sh_sz) {
         struct mf_bo *nb = mf_bo_create_ex(dev, sh_sz, "csd_shared", false);
         if (!nb) {
            fprintf(stderr, "mfv3d csd: no threadgroup memory buffer (%u bytes x %u workgroups)\n",
                    cpd->shared_size, sh_wgs);
            return false;
         }
         if (dev->csd_shared_bo)
            mf_bo_destroy(dev, dev->csd_shared_bo);
         dev->csd_shared_bo = nb;
      }
      shared_bo = dev->csd_shared_bo;
   }

   struct mf_submit_csd sub;
   memset(&sub, 0, sizeof(sub));
   struct mf_bo *csd_bos[MF_MAX_JOB_BOS];
   memset(csd_bos, 0, sizeof(csd_bos));
   csd_add_bo(&sub, p->cs.bo, false, csd_bos);
   csd_add_bo(&sub, unif_bo, false, csd_bos);
   if (shared_bo)
      csd_add_bo(&sub, shared_bo, false, csd_bos);
   if (p->spill_bo)
      csd_add_bo(&sub, p->spill_bo, false, csd_bos);

   /* Emit optional texture/sampler states into the tail of unif_bo (after the uniforms). */
   struct mf_cl state_cl = {
      .job = NULL, .bo = unif_bo,
      .base = (uint8_t *)unif_bo->map + unif_bytes,
      .next = (uint8_t *)unif_bo->map + unif_bytes,
      .size = state_bytes,
   };
   uint32_t tex_state_va[MF_CS_MAX_TEXTURES] = { 0 }, samp_state_va[MF_CS_MAX_TEXTURES] = { 0 };
   for (uint32_t t = 0; t < disp->num_textures && t < MF_CS_MAX_TEXTURES; t++) {
      const struct mf_texture_binding *tb = &disp->textures[t];
      const struct mf_surface *s = tb->surface;
      const uint32_t base = s->bo->offset + s->offset;
      mf_cl_align(&state_cl, 32);
      tex_state_va[t] = unif_bo->offset + unif_bytes + (uint32_t)(state_cl.next - state_cl.base);
      mf_cl_emit_struct(&state_cl, TEXTURE_SHADER_STATE, tex) {
         tex.level_0_is_strictly_uif = s->tiling == MF_TILING_UIF_NO_XOR || s->tiling == MF_TILING_UIF_XOR;
         tex.level_0_xor_enable = s->tiling == MF_TILING_UIF_XOR;
         if (tex.level_0_is_strictly_uif)
            tex.level_0_ub_pad = surface_ub_pad(s);
         tex.uif_xor_disable = false;
         tex.extended = tex.level_0_is_strictly_uif;
         tex.base_level = 0;
         tex.max_level = s->levels > 1 && (!tb->sampler_explicit || tb->mip_filter) ? s->levels - 1 : 0;
         bool is_depth = s->format == MF_FORMAT_D32F || s->format == MF_FORMAT_D24S8 ||
                         s->format == MF_FORMAT_D16;
         tex.swizzle_r = SWIZZLE_RED;
         tex.swizzle_g = is_depth ? SWIZZLE_ZERO : SWIZZLE_GREEN;
         tex.swizzle_b = is_depth ? SWIZZLE_ZERO : SWIZZLE_BLUE;
         tex.swizzle_a = is_depth ? SWIZZLE_ONE  : SWIZZLE_ALPHA;
         if (tb->swizzle_explicit) {
            tex.swizzle_r = tb->swizzle[0];
            tex.swizzle_g = tb->swizzle[1];
            tex.swizzle_b = tb->swizzle[2];
            tex.swizzle_a = tb->swizzle[3];
         }
         switch (s->format) {
         case MF_FORMAT_RGBA16F:  tex.texture_type = TEXTURE_DATA_FORMAT_RGBA16F; break;
         case MF_FORMAT_RG16F:    tex.texture_type = TEXTURE_DATA_FORMAT_RG16F; break;
         case MF_FORMAT_R16F:     tex.texture_type = TEXTURE_DATA_FORMAT_R16F; break;
         case MF_FORMAT_ASTC_4X4 ... MF_FORMAT_ASTC_12X12_SRGB:
            tex.texture_type = TEXTURE_DATA_FORMAT_ASTC_4X4 + (s->format - MF_FORMAT_ASTC_4X4) % 14; break;
         case MF_FORMAT_RGBA32F:  tex.texture_type = TEXTURE_DATA_FORMAT_RGBA32F; break;
         case MF_FORMAT_RG32F:    tex.texture_type = TEXTURE_DATA_FORMAT_RG32F; break;
         case MF_FORMAT_R32F:     tex.texture_type = TEXTURE_DATA_FORMAT_R32F; break;
         case MF_FORMAT_R8_UNORM: tex.texture_type = TEXTURE_DATA_FORMAT_R8; break;
         case MF_FORMAT_RG8_UNORM: tex.texture_type = TEXTURE_DATA_FORMAT_RG8; break;
         case MF_FORMAT_BGR10A2_UNORM:
         case MF_FORMAT_RGB10A2_UNORM: tex.texture_type = TEXTURE_DATA_FORMAT_RGB10_A2; break;
         case MF_FORMAT_RG11B10F: tex.texture_type = TEXTURE_DATA_FORMAT_R11F_G11F_B10F; break;
         case MF_FORMAT_R32_UINT: tex.texture_type = TEXTURE_DATA_FORMAT_R32UI; break;
         case MF_FORMAT_R8_UINT:  tex.texture_type = TEXTURE_DATA_FORMAT_R8UI; break;
         case MF_FORMAT_D32F:     tex.texture_type = TEXTURE_DATA_FORMAT_DEPTH_COMP32F; break;
         case MF_FORMAT_D24S8:    tex.texture_type = TEXTURE_DATA_FORMAT_DEPTH24_X8; break;
         case MF_FORMAT_D16:      tex.texture_type = TEXTURE_DATA_FORMAT_DEPTH_COMP16; break;
         default:                 tex.texture_type = TEXTURE_DATA_FORMAT_RGBA8; break;
         }
         tex.image_depth = 1;
         tex.image_width = s->width;
         tex.image_height = s->height;
         tex.texture_base_pointer = mf_addr(s->bo, s->offset);
         tex.transfer_func = (s->format == MF_FORMAT_RGBA8_SRGB || s->format == MF_FORMAT_BGRA8_SRGB ||
                           (s->format >= MF_FORMAT_ASTC_4X4_SRGB && s->format <= MF_FORMAT_ASTC_12X12_SRGB))
                                ? TRANSFER_FUNC_SRGB : TRANSFER_FUNC_NONE;
         tex.reverse = false;
         tex.r_b_swap = swap_rb(s->format);
         tex.chroma_offset_x = 1;
         tex.chroma_offset_y = 1;
         tex.texture_base_pointer_cb = base >> 6;
         tex.texture_base_pointer_cr = base >> 6;
      }
      mf_cl_align(&state_cl, 32);
      samp_state_va[t] = unif_bo->offset + unif_bytes + (uint32_t)(state_cl.next - state_cl.base);
      mf_cl_emit_struct(&state_cl, SAMPLER_STATE, sampler) {
         sampler.border_color_mode = V3D_BORDER_COLOR_0000;
         sampler.min_filter_nearest = !tb->linear_filter;
         sampler.mag_filter_nearest = !tb->linear_filter;
         sampler.mip_filter_nearest = true;
         sampler.min_level_of_detail = 0.0f;
         sampler.max_level_of_detail = 15.0f;
         sampler.wrap_s = tb->clamp_to_edge ? V3D_WRAP_MODE_CLAMP : V3D_WRAP_MODE_REPEAT;
         sampler.wrap_t = tb->clamp_to_edge ? V3D_WRAP_MODE_CLAMP : V3D_WRAP_MODE_REPEAT;
         sampler.wrap_r = V3D_WRAP_MODE_CLAMP;
         if (tb->sampler_explicit) {
            sampler.border_color_mode = tb->border;
            sampler.min_filter_nearest = !tb->min_linear;
            sampler.mag_filter_nearest = !tb->mag_linear;
            sampler.wrap_s = tb->wrap_s;
            sampler.wrap_t = tb->wrap_t;
            sampler.mip_filter_nearest = tb->mip_filter != 2;
            /* lodMinClamp / lodMaxClamp and maxAnisotropy (v3dvx_device.c pack_sampler_state) */
            sampler.min_level_of_detail = tb->min_lod / 256.0f;
            sampler.max_level_of_detail = tb->max_lod / 256.0f;
            if (tb->max_aniso > 1) {
               sampler.anisotropy_enable = true;
               sampler.maximum_anisotropy = tb->max_aniso > 8 ? 3 : tb->max_aniso > 4 ? 2 : tb->max_aniso > 2 ? 1 : 0;
            }
         }
      }
      csd_add_bo(&sub, s->bo, false, csd_bos);
   }

   /* Write compute uniform stream at offset 0 of unif_bo. */
   const struct v3d_uniform_list *u = &p->cs.prog_data->uniforms;
   uint32_t *uw = (uint32_t *)unif_bo->map;
   const uint32_t wg_counts[3] = { disp->all_x ? disp->all_x : disp->wg_x, disp->all_y ? disp->all_y : disp->wg_y,
                                   disp->all_z ? disp->all_z : disp->wg_z };
   const uint32_t wg_bases[3] = { disp->base_x, disp->base_y, disp->base_z };
   bool ok = u->count * 4 <= unif_bytes;
   if (!ok)
      fprintf(stderr, "mfv3d csd: %u uniforms do not fit %u bytes\n", u->count, unif_bytes);
   for (uint32_t i = 0; ok && i < u->count; i++) {
      const uint32_t data = u->data[i];
      const uint32_t unit = data >> 24, off = data & 0xffffff;
      switch (u->contents[i]) {
      case QUNIFORM_CONSTANT:
         uw[i] = data;
         break;
      case QUNIFORM_UBO_ADDR:
         if (unit == 0 || unit - 1 >= MF_CS_MAX_UBOS || !disp->ubo_bo[unit - 1]) {
            fprintf(stderr, "mfv3d csd: unbound UBO %u\n", unit ? unit - 1 : 0);
            ok = false;
         } else {
            struct mf_bo *bo = disp->ubo_bo[unit - 1];
            csd_add_bo(&sub, bo, false, csd_bos);
            uw[i] = bo->offset + disp->ubo_offset[unit - 1] + off;
         }
         break;
      case QUNIFORM_GET_UBO_SIZE:
         if (data == 0 || data - 1 >= MF_CS_MAX_UBOS || !disp->ubo_bo[data - 1]) {
            fprintf(stderr, "mfv3d csd: size of unbound UBO %u\n", data ? data - 1 : 0);
            ok = false;
         } else {
            uint32_t sz = disp->ubo_size[data - 1];
            uw[i] = sz ? sz : disp->ubo_bo[data - 1]->size - disp->ubo_offset[data - 1];
         }
         break;
      case QUNIFORM_SSBO_OFFSET:
         if (data >= MF_CS_MAX_SSBOS || !disp->ssbo_bo[data]) {
            fprintf(stderr, "mfv3d csd: unbound SSBO %u\n", data);
            ok = false;
         } else {
            struct mf_bo *bo = disp->ssbo_bo[data];
            const bool writable = (data >= 64) || !(disp->ssbo_readonly_mask & (1ull << data));
            csd_add_bo(&sub, bo, writable, csd_bos);
            uw[i] = bo->offset + disp->ssbo_offset[data];
         }
         break;
      case QUNIFORM_GET_SSBO_SIZE:
         if (data >= MF_CS_MAX_SSBOS || !disp->ssbo_bo[data]) {
            fprintf(stderr, "mfv3d csd: size of unbound SSBO %u\n", data);
            ok = false;
         } else {
            uint32_t sz = disp->ssbo_size[data];
            uw[i] = sz ? sz : disp->ssbo_bo[data]->size - disp->ssbo_offset[data];
         }
         break;
      case QUNIFORM_NUM_WORK_GROUPS:
         uw[i] = data < 3 ? wg_counts[data] : 1;
         break;
      case QUNIFORM_WORK_GROUP_BASE:
         uw[i] = data < 3 ? wg_bases[data] : 0;
         break;
      case QUNIFORM_SHARED_OFFSET:
         if (!shared_bo) {
            fprintf(stderr, "mfv3d csd: shared memory used but the program declares none\n");
            ok = false;
         } else {
            uw[i] = shared_bo->offset;
         }
         break;
      case QUNIFORM_SPILL_OFFSET:
         if (!p->spill_bo) {
            fprintf(stderr, "mfv3d csd: spill offset without a spill buffer\n");
            ok = false;
         }
         else
            uw[i] = p->spill_bo->offset;
         break;
      case QUNIFORM_SPILL_SIZE_PER_THREAD:
         uw[i] = p->spill_size_per_thread;
         break;
      case QUNIFORM_TMU_CONFIG_P0:
         if (unit >= disp->num_textures)
            ok = false;
         else
            uw[i] = tex_state_va[unit] | off;
         break;
      case QUNIFORM_TMU_CONFIG_P1:
         if (unit >= disp->num_textures)
            ok = false;
         else
            uw[i] = samp_state_va[unit] | off;
         break;
      case QUNIFORM_TEXTURE_WIDTH:
         uw[i] = unit < disp->num_textures ? disp->textures[unit].surface->width : 1;
         break;
      case QUNIFORM_TEXTURE_HEIGHT:
         uw[i] = unit < disp->num_textures ? disp->textures[unit].surface->height : 1;
         break;
      case QUNIFORM_TEXTURE_DEPTH:
      case QUNIFORM_TEXTURE_ARRAY_SIZE:
      case QUNIFORM_TEXTURE_SAMPLES:
         uw[i] = 1;
         break;
      case QUNIFORM_TEXTURE_LEVELS:
         uw[i] = (unit < disp->num_textures && disp->textures[unit].surface->levels > 1)
                    ? disp->textures[unit].surface->levels : 1;
         break;
      case QUNIFORM_TEXTURE_FIRST_LEVEL:
         uw[i] = 0;
         break;
      default:
         fprintf(stderr, "mfv3d csd: unsupported uniform type %u (data 0x%x)\n",
                 (unsigned)u->contents[i], data);
         ok = false;
         break;
      }
   }

   for (uint32_t i = 0; ok && i < disp->used_count; i++) {
      csd_add_bo(&sub, disp->used[i], disp->used_written, csd_bos);
      ok = false;
      for (uint32_t k = 0; k < sub.bo_handle_count && !ok; k++)
         ok = sub.bo_handles[k] == disp->used[i]->handle;
      if (!ok)
         fprintf(stderr, "mfv3d csd: more than %u buffers\n", MF_MAX_JOB_BOS);
   }

   if (ok) {
      /* Pack V3D 7.1 CSD registers (v3dv_cmd_buffer.c: cmd_buffer_create_csd_job). */
      const uint32_t wgs_per_sg = v3d_csd_choose_workgroups_per_supergroup(
         dev->devinfo, cpd->can_use_supergroups, cpd->base.has_control_barrier, cpd->base.threads,
         num_wgs, wg_size);
      const uint32_t batches_per_sg = DIV_ROUND_UP_U(wgs_per_sg * wg_size, 16);
      const uint32_t whole_sgs = num_wgs / wgs_per_sg;
      const uint32_t rem_wgs = num_wgs - whole_sgs * wgs_per_sg;
      const uint32_t num_batches = batches_per_sg * whole_sgs + DIV_ROUND_UP_U(rem_wgs * wg_size, 16);

      sub.cfg[0] = disp->wg_x << V3D_CSD_CFG012_WG_COUNT_SHIFT;   /* the base: add_group_base() */
      sub.cfg[1] = disp->wg_y << V3D_CSD_CFG012_WG_COUNT_SHIFT;
      sub.cfg[2] = disp->wg_z << V3D_CSD_CFG012_WG_COUNT_SHIFT;
      sub.cfg[3] = ((wgs_per_sg & 0xfu) << V3D_CSD_CFG3_WGS_PER_SG_SHIFT) |
                   ((batches_per_sg - 1u) << V3D_CSD_CFG3_BATCHES_PER_SG_M1_SHIFT) |
                   ((wg_size & 0xffu) << V3D_CSD_CFG3_WG_SIZE_SHIFT) |
                   /* how many supergroups may run at once, less one. 0 (what Mesa leaves here) runs them one
                    * after the other: measured on the Pi 5 (7.1.7), 16x1 groups 46.6 -> 4.6 ms, 16x16 6.6 -> 4.7 */
                   (0x3fu << V3D_CSD_CFG3_MAX_SG_ID_SHIFT);
      /* V3D 7.1.6+ takes exact num_batches (earlier revs took num_batches - 1). */
      sub.cfg[4] = (dev->devinfo->ver > 71 || (dev->devinfo->ver == 71 && dev->devinfo->rev >= 6))
                      ? num_batches : (num_batches - 1u);
      sub.cfg[5] = (p->cs.bo->offset + p->cs.code_offset) |
                   (cpd->base.single_seg ? V3D_CSD_CFG5_SINGLE_SEG : 0u) |
                   (cpd->base.threads == 4 ? V3D_CSD_CFG5_THREADING : 0u);
      sub.cfg[6] = unif_bo->offset;
      sub.cfg7 = 0;

      for (uint32_t i = 0; (disp->not_first || disp->not_last) && i < sub.bo_handle_count && i < 64; i++) {
         if (!csd_bos[i] || !csd_bos[i]->client_mapped)
            continue;
         if (disp->not_first)
            sub.bo_pre_nosync_mask |= 1ull << i;
         if (disp->not_last)
            sub.bo_post_nosync_mask |= 1ull << i;
      }
      {
         uint64_t sb = 0, skb = 0;
         for (uint32_t i = 0; i < sub.bo_handle_count && i < 64; i++) {
            const struct mf_bo *b = csd_bos[i];
            if (!b || (!b->map && !b->client_mapped))
               continue;
            const uint64_t bsz = (b->size && b->size != ~0u) ? (uint64_t)b->size : 0;
            if (sub.bo_pre_nosync_mask & (1ull << i)) skb += bsz; else sb += bsz;
            if (sub.bo_post_nosync_mask & (1ull << i)) skb += bsz; else sb += bsz;
         }
         if (sb || skb)
            mf_perf_record_sync(0, sb, skb, 0, 0);
      }

      ok = dev->ops->submit_csd(dev->backend, &sub);
      if (!ok)
         fprintf(stderr, "mfv3d csd: the kernel refused or failed the job (%u workgroups of %u, %u shared bytes, %u BOs)\n",
                 num_wgs, wg_size, cpd->shared_size, sub.bo_handle_count);
   }

   return ok;
}

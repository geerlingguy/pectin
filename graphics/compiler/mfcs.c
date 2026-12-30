/* mfcs.c - Metal compute pipelines from AIR on V3D 7.1 (CSD). See mfcs.h. */
#include "mfcs.h"
#include "texture_access.h"

#include <pthread.h>
#include <pthread/qos.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>
#include <stdarg.h>
#include <sys/sysctl.h>
#include <time.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "air2nir.h"
#include "mfv3d.h"
#include "mfv3d_iokit.h"

#include "broadcom/common/v3d_tiling.h"
#include "compiler/nir/nir.h"
#include "texel_fetch.h"
#include "compiler/nir/nir_serialize.h"
#include "compiler/nir/nir_builder.h"
#include "compiler/nir/nir_builtin_builder.h"
#include "compiler/nir/nir_control_flow.h"
#include "compiler/nir/nir_format_convert.h"
#include "util/blend.h"
#include "util/box.h"
#include "util/hash_table.h"
#include "util/mesa-blake3.h"
#include "air_bc.h"
#include "util/half_float.h"

#define MFCS_PARAM_UBO 31          /* NIR UBO index of mfcs' parameter block */
#define MFCS_TEX_SSBO_BASE 32      /* NIR SSBO index of texture slot 0's memory */
#define PARAM_GRID 0               /* uvec3 threads per grid, = MF_AIR_GRID_PARAM_OFF */
#define PARAM_TEX 16               /* per texture slot: width, height, pitch, max_level */
#define PARAM_BYTES (PARAM_TEX + 16 * MFCS_MAX_TEXTURES)
#define CS_PARAM_IB PARAM_BYTES    /* uvec2(imageblock_w, imageblock_h), = MF_AIR_IB_PARAM_OFF */
#define CS_PARAM_TEX_MIP (CS_PARAM_IB + 16) /* per slot t, level l: w, h, pitch, rel_off */
#define CS_PARAM_TEX_LAYERS (CS_PARAM_TEX_MIP + 16 * MFCS_MAX_TEXTURES * MFCS_MAX_LEVELS) /* per slot: images */
#define CS_PARAM_TG (CS_PARAM_TEX_LAYERS + 16 * MFCS_MAX_TEXTURES) /* per [[threadgroup(n)]]: offset */
#define CS_PARAM_BYTES (CS_PARAM_TG + 4 * MFCS_MAX_TG_BUFFERS + 4)
/* render stages: images per level in the 4th word of the PARAM_TEX slot (level 0 only) */
#define CS_ZERO_BYTES (4u << 10)    /* zeroes for declared buffers that are not bound */
#define SCRATCH_SIZE (64u << 10)   /* parameter block + setBytes data, per dispatch */
#define V3D_MAX_WG 256u
#define MFCS_MAX_COARSEN_WG 1024u

_Static_assert(CS_PARAM_TG == MF_AIR_TG_PARAM_OFF && MFCS_MAX_TG_BUFFERS == MF_AIR_MAX_TG_BUFFERS,
               "threadgroup buffer offsets: air2nir and mfcs disagree");
_Static_assert(MFCS_PARAM_UBO == MF_AIR_IB_PARAM_UBO && CS_PARAM_IB == MF_AIR_IB_PARAM_OFF,
               "imageblock param UBO layout must match air2nir.h");
_Static_assert(PARAM_GRID == MF_AIR_GRID_PARAM_OFF, "threads per grid: air2nir and mfcs disagree");

/* ---- state -------------------------------------------------------------- */

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
/* AIR -> NIR translation (LLVM) of pipeline creation, kept out of g_lock so
 * running passes are not held up by it */
static pthread_mutex_t g_front_lock = PTHREAD_MUTEX_INITIALIZER;
static struct mf_iokit g_kio;
/* Read errors and timings from the active IOKit backend, which may be supplied by the caller. */
static struct mf_iokit *g_kio_used;
static void rp_drain_locked(void);
static void rp_wait_handle_locked(uint32_t handle);
static void rp_wait_access_locked(uint32_t handle, uint32_t va, bool shared_read);
static inline uint32_t rp_last_kr(void) { return g_kio_used ? (uint32_t)g_kio_used->last_kr : 0u; }
static inline uint64_t rp_last_job_us(void) { return g_kio_used ? g_kio_used->last_job_us : 0u; }
static struct mf_device g_dev;
static bool g_inited, g_ok;
static struct mf_bo *g_scratch;
static FILE *g_log;

static void
logf_(const char *fmt, ...)
{
   if (!g_log)
      return;
   va_list ap;
   va_start(ap, fmt);
   vfprintf(g_log, fmt, ap);
   va_end(ap);
   fputc('\n', g_log);
   fflush(g_log);
}

static bool
finish_init_locked(void)
{
   g_scratch = mf_bo_create(&g_dev, SCRATCH_SIZE, "mfcs_scratch");
   if (!g_scratch || !g_scratch->map) {
      logf_("mfcs: scratch BO allocation failed");
      return false;
   }
   return true;
}

int
mfcs_set_shader_cache_dir(const char *dir)
{
   pthread_mutex_lock(&g_lock);
   const int ok = g_ok && mf_device_set_shader_cache_dir(&g_dev, dir);
   pthread_mutex_unlock(&g_lock);
   return ok;
}

void
mfcs_write_cache_behind(void)
{
   mf_shader_cache_write_behind();
}

int
mfcs_init(uint32_t conn)
{
   pthread_mutex_lock(&g_lock);
   if (!g_inited) {
      g_inited = true;
      if (!g_log && getenv("MFCS_LOG"))
         g_log = fopen(getenv("MFCS_LOG"), "a");
      g_kio_used = &g_kio;
      g_ok = mf_iokit_attach(&g_kio, conn, g_log) && mf_device_init(&g_dev, &mf_iokit_ops, &g_kio) &&
             finish_init_locked();
      logf_("mfcs: init conn 0x%x -> %s", conn, g_ok ? "ready" : "failed");
      if (g_ok)
         logf_("mfcs: disk cache %s", mf_device_use_user_cache(&g_dev) ? "enabled" : "unavailable");
   }
   int ok = g_ok;
   pthread_mutex_unlock(&g_lock);
   return ok;
}

static void shadow_cache_clear_locked(void);
static void cs_share_trim(unsigned keep);

int
mfcs_init_backend(const struct mf_backend_ops *ops, void *backend)
{
   cs_share_trim(0);
   pthread_mutex_lock(&g_lock);
   rp_drain_locked();
   shadow_cache_clear_locked();
   g_inited = true;
   if (!g_log && getenv("MFCS_LOG"))
      g_log = fopen(getenv("MFCS_LOG"), "a");
   g_kio_used = ops == &mf_iokit_ops ? (struct mf_iokit *)backend : NULL;
   g_ok = mf_device_init(&g_dev, ops, backend) && finish_init_locked();
   int ok = g_ok;
   pthread_mutex_unlock(&g_lock);
   return ok;
}

/* ---- formats -------------------------------------------------------------- */

enum fmt_id {
   F_NONE = 0, F_RGBA8, F_BGRA8, F_R8, F_A8, F_RG8, F_RGBA16F, F_RG16F, F_R16F, F_RGBA32F,
   F_RG32F, F_R32F, F_RGBA16UN, F_RG16UN, F_R16UN, F_RGB10A2,
   F_GBGR422,   /* MTLPixelFormatGBGR422 (240): bytes Y'0 Cb Y'1 Cr ('yuvs'); read-only */
   F_BGRG422,   /* MTLPixelFormatBGRG422 (241): bytes Cb Y'0 Cr Y'1 ('2vuy'); read-only */
   F_X420,      /* MTLPixelFormatRGB10_420_2P (543): the raw values of an 'x420' picture, whose Cb Cr plane is bound
                 * as level 1; read-only */
   F_R32UI,     /* MTLPixelFormatR32Uint (53): written (VideoToolbox packs 4 Y' or 2 CbCr per texel) */
   F_D32F,      /* MTLPixelFormatDepth32Float (252): read and sampled as (d, d, d, 1) */
   F_D16,       /* MTLPixelFormatDepth16Unorm (250) */
   F_RG16UI,    /* RG16Uint jump-flood coordinates */
   F_RGB10A2UI,
   F_S8,        /* stencil in V3D's UIF layout; the pitch parameter holds uif_param */
   F_INT,       /* every other integer format: fmt_desc.nc channels of .bits bits, .sgn signed */
   F_ASTC,      /* 16 bytes per block, TMU only */
   F_ETC,       /* ETC2 and EAC, 'bpp' bytes per block of 4 x 4, TMU only. fmt_desc.nc: from MF_FORMAT_ETC2_RGB8 */
   F_RG11B10F,
   F_RGB9E5,
   F_SNORM,     /* fmt_desc.nc channels of .bits bits */
   F_PACKED16,  /* B5G6R5, A1BGR5, ABGR4 and BGR5A1 */
   F_BC,        /* BC1 to BC5 (fmt_desc.nc): bpp bytes per block of 4 x 4 */
   F_COUNT
};

struct fmt_desc {
   uint32_t mtl;
   uint8_t id, bpp, srgb, has_alpha;
   uint8_t nc, bits, sgn;   /* F_INT, F_SNORM, F_BC, F_ETC */
};

static const struct fmt_desc k_formats[] = {
   { 1, F_A8, 1, 0, 1 },       { 10, F_R8, 1, 0, 0 },     { 11, F_R8, 1, 1, 0 },
   { 20, F_R16UN, 2, 0, 0 },   { 25, F_R16F, 2, 0, 0 },   { 30, F_RG8, 2, 0, 0 },
   { 31, F_RG8, 2, 1, 0 },     { 55, F_R32F, 4, 0, 0 },   { 60, F_RG16UN, 4, 0, 0 },
   { 63, F_RG16UI, 4, 0, 0 },
   { 194, F_ASTC, 16, 1, 1 },  { 212, F_ASTC, 16, 0, 1 },
   { 65, F_RG16F, 4, 0, 0 },   { 70, F_RGBA8, 4, 0, 1 },  { 71, F_RGBA8, 4, 1, 1 },
   { 80, F_BGRA8, 4, 0, 1 },   { 81, F_BGRA8, 4, 1, 1 },  { 90, F_RGB10A2, 4, 0, 1 },
   { 105, F_RG32F, 8, 0, 0 },  { 110, F_RGBA16UN, 8, 0, 1 }, { 115, F_RGBA16F, 8, 0, 1 },
   { 125, F_RGBA32F, 16, 0, 1 },
   { 240, F_GBGR422, 2, 0, 0 }, { 241, F_BGRG422, 2, 0, 0 }, { 53, F_R32UI, 4, 0, 0 },
   { 252, F_D32F, 4, 0, 0 },   { 250, F_D16, 2, 0, 0 },
   /* Append formats here to keep indices in existing variant keys stable. */
   { 13, F_INT, 1, 0, 0, 1, 8, 0 },    { 14, F_INT, 1, 0, 0, 1, 8, 1 },
   { 23, F_INT, 2, 0, 0, 1, 16, 0 },   { 24, F_INT, 2, 0, 0, 1, 16, 1 },
   { 33, F_INT, 2, 0, 0, 2, 8, 0 },    { 34, F_INT, 2, 0, 0, 2, 8, 1 },
   { 54, F_INT, 4, 0, 0, 1, 32, 1 },   { 64, F_INT, 4, 0, 0, 2, 16, 1 },
   { 73, F_INT, 4, 0, 1, 4, 8, 0 },    { 74, F_INT, 4, 0, 1, 4, 8, 1 },
   { 103, F_INT, 8, 0, 0, 2, 32, 0 },  { 104, F_INT, 8, 0, 0, 2, 32, 1 },
   { 113, F_INT, 8, 0, 1, 4, 16, 0 },  { 114, F_INT, 8, 0, 1, 4, 16, 1 },
   { 123, F_INT, 16, 0, 1, 4, 32, 0 }, { 124, F_INT, 16, 0, 1, 4, 32, 1 },
   { 94, F_RGB10A2, 4, 0, 1 },         { 92, F_RG11B10F, 4, 0, 0 },
   { 186, F_ASTC, 16, 1, 1 }, { 187, F_ASTC, 16, 1, 1 }, { 188, F_ASTC, 16, 1, 1 }, { 189, F_ASTC, 16, 1, 1 },
   { 190, F_ASTC, 16, 1, 1 }, { 192, F_ASTC, 16, 1, 1 }, { 193, F_ASTC, 16, 1, 1 }, { 195, F_ASTC, 16, 1, 1 },
   { 196, F_ASTC, 16, 1, 1 }, { 197, F_ASTC, 16, 1, 1 }, { 198, F_ASTC, 16, 1, 1 }, { 199, F_ASTC, 16, 1, 1 },
   { 200, F_ASTC, 16, 1, 1 }, { 204, F_ASTC, 16, 0, 1 }, { 205, F_ASTC, 16, 0, 1 }, { 206, F_ASTC, 16, 0, 1 },
   { 207, F_ASTC, 16, 0, 1 }, { 208, F_ASTC, 16, 0, 1 }, { 210, F_ASTC, 16, 0, 1 }, { 211, F_ASTC, 16, 0, 1 },
   { 213, F_ASTC, 16, 0, 1 }, { 214, F_ASTC, 16, 0, 1 }, { 215, F_ASTC, 16, 0, 1 }, { 216, F_ASTC, 16, 0, 1 },
   { 217, F_ASTC, 16, 0, 1 }, { 218, F_ASTC, 16, 0, 1 },
   { 12, F_SNORM, 1, 0, 0, 1, 8 },     { 32, F_SNORM, 2, 0, 0, 2, 8 },   { 72, F_SNORM, 4, 0, 1, 4, 8 },
   { 22, F_SNORM, 2, 0, 0, 1, 16 },    { 62, F_SNORM, 4, 0, 0, 2, 16 },  { 112, F_SNORM, 8, 0, 1, 4, 16 },
   { 93, F_RGB9E5, 4, 0, 0 },
   { 40, F_PACKED16, 2, 0, 0 }, { 41, F_PACKED16, 2, 0, 1 }, { 42, F_PACKED16, 2, 0, 1 }, { 43, F_PACKED16, 2, 0, 1 },
   { 130, F_BC, 8, 0, 1, 1 },   { 131, F_BC, 8, 1, 1, 1 },  { 132, F_BC, 16, 0, 1, 2 },  { 133, F_BC, 16, 1, 1, 2 },
   { 134, F_BC, 16, 0, 1, 3 },  { 135, F_BC, 16, 1, 1, 3 }, { 140, F_BC, 8, 0, 0, 4 },   { 141, F_BC, 8, 0, 0, 4, 0, 1 },
   { 142, F_BC, 16, 0, 0, 5 },  { 143, F_BC, 16, 0, 0, 5, 0, 1 },
   { 91, F_RGB10A2UI, 4, 0, 1 },         { 253, F_S8, 1, 0, 0 },
   { 170, F_ETC, 8, 0, 0, 6 },  { 172, F_ETC, 8, 0, 0, 7 },  { 174, F_ETC, 16, 0, 0, 8 }, { 176, F_ETC, 16, 0, 0, 9 },
   { 178, F_ETC, 16, 0, 1, 4 }, { 179, F_ETC, 16, 1, 1, 5 }, { 180, F_ETC, 8, 0, 0, 0 },  { 181, F_ETC, 8, 1, 0, 1 },
   { 182, F_ETC, 8, 0, 1, 2 },  { 183, F_ETC, 8, 1, 1, 3 },
   { 543, F_X420, 2, 0, 0 },
};

static bool
fmt_is_subsampled(const struct fmt_desc *f)
{
   return f && (f->id == F_GBGR422 || f->id == F_BGRG422 || f->id == F_X420);
}

static bool
fmt_is_int(const struct fmt_desc *f)
{
   return f && (f->id == F_INT || f->id == F_RG16UI || f->id == F_R32UI || f->id == F_RGB10A2UI || f->id == F_S8);
}

/* its blocks are only read by the TMU, in 2D textures */
static bool
fmt_is_tmu_only(const struct fmt_desc *f)
{
   return f && (f->id == F_ASTC || f->id == F_ETC);
}

static const struct fmt_desc *
fmt_lookup(uint32_t mtl)
{
   for (unsigned i = 0; i < sizeof(k_formats) / sizeof(k_formats[0]); i++)
      if (k_formats[i].mtl == mtl)
         return &k_formats[i];
   return NULL;
}

/* MTLPixelFormatASTC_4x4_sRGB (186) .. 12x12_sRGB and ASTC_4x4_LDR (204) .. 12x12_LDR list the
 * block sizes in V3D's order, with one number left out after 6x6. */
static enum mf_format
astc_format(const struct fmt_desc *f)
{
   const unsigned i = f->mtl - (f->srgb ? 186 : 204);
   return (f->srgb ? MF_FORMAT_ASTC_4X4_SRGB : MF_FORMAT_ASTC_4X4) + i - (i > 5);
}

/* The bits of F_PACKED16's red, green, blue and alpha: each one's first bit and their number */
static const uint8_t (*
packed16_bits(const struct fmt_desc *f))[2]
{
   static const uint8_t bits[4][4][2] = {
      { { 11, 5 }, { 5, 6 }, { 0, 5 }, { 0, 0 } }, { { 11, 5 }, { 6, 5 }, { 1, 5 }, { 0, 1 } },
      { { 12, 4 }, { 8, 4 }, { 4, 4 }, { 0, 4 } }, { { 10, 5 }, { 5, 5 }, { 0, 5 }, { 15, 1 } },
   };
   return bits[f->mtl - 40];
}

/* ---- pipelines and variants ------------------------------------------------ */

struct sampler_key {
   uint8_t used, min_linear, mag_linear, addr_s, addr_t, normalized, border, mip;
   uint8_t addr_r, compare;   /* r address mode (3D); MTLCompareFunction (sample_compare) */
   uint8_t aniso;             /* maxAnisotropy (0, 1: none) */
   uint8_t pad_;
   /* LOD clamps in u4.8 (V3D's SAMPLER_STATE precision): lod_min, and lod_max as 0xfff minus it
    * so that a zeroed key is Metal's default 0 .. no limit; lod_min <= max */
   uint16_t lod_min, lod_max_c;
};

#define SMP_LOD_ONE 256u
#define SMP_LOD_TOP 0xfffu   /* 15.996: V3D's largest; textures have at most 15 levels */
static uint16_t
smp_lod_q(float l)
{
   if (!(l > 0.0f))
      return 0;   /* negative and NaN: 0 (LODs below 0 select level 0 like 0 does) */
   const float q = l * SMP_LOD_ONE + 0.5f;
   return q >= (float)SMP_LOD_TOP ? SMP_LOD_TOP : (uint16_t)q;
}
/* clamps [lo, hi] into a key; Apple applies the minimum then the maximum, so hi wins over a
 * larger lo (r2u/lod.m: lodMinClamp 3, lodMaxClamp 1 samples level 1) */
static void
smp_key_lod(struct sampler_key *k, float lo, float hi, unsigned aniso)
{
   const uint16_t qh = smp_lod_q(hi), ql = smp_lod_q(lo);
   k->lod_min = ql < qh ? ql : qh;
   k->lod_max_c = (uint16_t)(SMP_LOD_TOP - qh);
   k->aniso = (uint8_t)(aniso > 16 ? 16 : aniso > 1 ? aniso : 0);
}
static void
smp_key_from(struct sampler_key *k, const struct mfcs_sampler *bs)
{
   if (bs->lod_clamp)
      smp_key_lod(k, bs->lod_min, bs->lod_max, bs->max_aniso);
   else
      smp_key_lod(k, 0.0f, 1e9f, bs->max_aniso);
}
static float smp_lod_min_f(const struct sampler_key *k) { return k->lod_min / (float)SMP_LOD_ONE; }
static float smp_lod_max_f(const struct sampler_key *k) { return (SMP_LOD_TOP - k->lod_max_c) / (float)SMP_LOD_ONE; }

struct rp_unit {
   uint8_t tex;   /* texture slot */
   uint8_t smp;   /* sampler key index (argument samplers, then inline), 0xff = none (read) */
};

struct variant_key {
   uint32_t raster_reads;
   uint32_t local[3];
   uint32_t whole[3];             /* of a whole group; local is smaller for a partial one (cs_boxes) */
   uint8_t bounded;               /* dispatchThreads: guard against the thread count */
   uint8_t coarsened;             /* virtual threadgroup > 256 coarsened onto 256x1x1 HW WG */
   uint16_t ib_w, ib_h;           /* explicit compute imageblock dimensions (0 = none) */
   uint16_t tg_len[MFCS_MAX_TG_BUFFERS]; /* [[threadgroup(n)]] buffer bytes (16-aligned, 0 = unused) */
   uint8_t tex_fmt[MFCS_MAX_TEXTURES];   /* index into k_formats + 1, 0 = unused */
   uint32_t tex_swz[MFCS_MAX_TEXTURES];  /* channel swizzle of reads (swz_norm), 0 = none */
   struct sampler_key smp[MFCS_MAX_SAMPLERS + MF_AIR_MAX_INLINE_SAMPLERS];   /* + inline samplers */
};

struct variant {
   float us_per_wg;      /* measured GPU time of one workgroup, the highest of late; 0 = not run yet */
   float peak_us;        /* the highest ever */
   bool uneven;          /* has a loop that runs a different number of times per thread */
   struct variant_key key;
   struct mf_compute_pipeline cp;
   struct rp_unit units[MF_CS_MAX_TEXTURES];
   struct compute_fetches fetches;
   uint32_t nunits;
   bool ok;
   struct variant *next;
};

struct mfcs_pipeline {
   nir_shader *tmpl;
   struct mf_air_info info;
   char name[128];
   bool retile_ok;
   bool coarsen_ok;
   bool has_subgroup, has_barrier, bar_in_loop, bar_if_phi;
   uint32_t buf_used_mask, buf_write_mask;   /* buffers the code touches / writes (declared ones may be neither) */
   uint32_t tex_read_mask, tex_write_mask, tex_query_mask, smp_mask;
   uint32_t exact_tex_mask;   /* mfcs_pipeline_set_exact_sampling */
   pthread_mutex_t compile_lock;   /* looking up and compiling variants; never held with g_lock */
   struct variant *variants;       /* stay until the pipeline goes */
   uint32_t nvariants;
   /* mfcs_pipeline_create_shared, under g_cs_share_lock */
   bool shared;
   uint32_t users;
   uint8_t digest[32];
   struct mfcs_pipeline *share_next;
};

static bool
is_ib_flush(const nir_instr *instr)
{
   if (instr->type != nir_instr_type_intrinsic)
      return false;
   const nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
   return in->intrinsic == nir_intrinsic_image_store &&
          nir_intrinsic_image_dim(in) == GLSL_SAMPLER_DIM_SUBPASS;
}

static bool
is_parallel_ib_flush(const nir_instr *instr)
{
   if (!is_ib_flush(instr))
      return false;
   return (nir_intrinsic_access(nir_instr_as_intrinsic(instr)) & ACCESS_COHERENT) != 0;
}

static bool
cf_list_has_wg_barrier(struct exec_list *list, bool *in_loop, bool inside_loop, bool *if_bad_jump)
{
   bool found = false;
   foreach_list_typed(nir_cf_node, node, node, list) {
      switch (node->type) {
      case nir_cf_node_block: {
         nir_block *b = nir_cf_node_as_block(node);
         nir_foreach_instr(instr, b) {
            if (instr->type != nir_instr_type_intrinsic)
               continue;
            nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
            const bool is_bar = in->intrinsic == nir_intrinsic_barrier &&
                                nir_intrinsic_execution_scope(in) != SCOPE_NONE;
            if (is_bar || is_parallel_ib_flush(instr)) {
               found = true;
               if (inside_loop && in_loop)
                  *in_loop = true;
            }
         }
         break;
      }
      case nir_cf_node_if: {
         nir_if *nif = nir_cf_node_as_if(node);
         bool tb = cf_list_has_wg_barrier(&nif->then_list, in_loop, inside_loop, if_bad_jump);
         bool eb = cf_list_has_wg_barrier(&nif->else_list, in_loop, inside_loop, if_bad_jump);
         if (tb || eb) {
            found = true;
            if (if_bad_jump) {
               nir_block *tl = nir_if_last_then_block(nif);
               nir_block *el = nir_if_last_else_block(nif);
               if (nir_block_ends_in_jump(tl) || nir_block_ends_in_jump(el))
                  *if_bad_jump = true;
            }
         }
         break;
      }
      case nir_cf_node_loop: {
         nir_loop *loop = nir_cf_node_as_loop(node);
         if (cf_list_has_wg_barrier(&loop->body, in_loop, true, if_bad_jump))
            found = true;
         break;
      }
      default:
         break;
      }
   }
   return found;
}

/* What the kernel uses: textures read / written / queried, samplers, and
 * whether it depends on the threadgroup shape (re-tileable vs coarsenable). */
static void
scan_template(struct mfcs_pipeline *p)
{
   bool shape = p->tmpl->info.shared_size > 0 || p->info.tg_buffer_mask;
   bool has_subgroup = false;
   bool has_barrier = false, bar_in_loop = false, bar_if_phi = false;
   nir_foreach_function_impl(impl, p->tmpl) {
      has_barrier |= cf_list_has_wg_barrier(&impl->body, &bar_in_loop, false, &bar_if_phi);
      nir_foreach_block(block, impl) {
         nir_foreach_instr(instr, block) {
            if (instr->type == nir_instr_type_tex) {
               nir_tex_instr *t = nir_instr_as_tex(instr);
               if (t->op == nir_texop_txs || t->op == nir_texop_query_levels) {
                  p->tex_query_mask |= 1u << (t->texture_index & 31);
               } else {
                  p->tex_read_mask |= 1u << (t->texture_index & 31);
                  if (t->op != nir_texop_txf && t->op != nir_texop_txf_ms)
                     p->smp_mask |= 1u << (t->sampler_index & 31);
               }
               continue;
            }
            if (instr->type != nir_instr_type_intrinsic)
               continue;
            nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
            switch (in->intrinsic) {
            case nir_intrinsic_load_ubo:
            case nir_intrinsic_load_ssbo:
            case nir_intrinsic_get_ssbo_size:
               p->buf_used_mask |= nir_src_is_const(in->src[0]) ? 1u << (nir_src_as_uint(in->src[0]) & 31) : ~0u;
               break;
            case nir_intrinsic_store_ssbo:
            case nir_intrinsic_ssbo_atomic:
            case nir_intrinsic_ssbo_atomic_swap: {
               const nir_src *bi = &in->src[in->intrinsic == nir_intrinsic_store_ssbo ? 1 : 0];
               p->buf_write_mask |= nir_src_is_const(*bi) ? 1u << (nir_src_as_uint(*bi) & 31) : ~0u;
               break;
            }
            case nir_intrinsic_image_store:
               if (nir_src_is_const(in->src[0]))
                  p->tex_write_mask |= 1u << (nir_src_as_uint(in->src[0]) & 31);
               break;
            case nir_intrinsic_load_local_invocation_id:
            case nir_intrinsic_load_local_invocation_index:
            case nir_intrinsic_load_workgroup_id:
            case nir_intrinsic_load_num_workgroups:
            case nir_intrinsic_load_workgroup_size:
            case nir_intrinsic_barrier:
            case nir_intrinsic_load_shared:
            case nir_intrinsic_store_shared:
               shape = true;
               break;
            case nir_intrinsic_load_subgroup_id:
            case nir_intrinsic_load_num_subgroups:
            case nir_intrinsic_load_subgroup_invocation:
            case nir_intrinsic_load_subgroup_size:
               shape = true;
               has_subgroup = true;
               break;
            default:
               if (nir_intrinsic_infos[in->intrinsic].name) {
                  const char *nm = nir_intrinsic_infos[in->intrinsic].name;
                  if (strstr(nm, "shared"))
                     shape = true;
                  if (strstr(nm, "subgroup") || strstr(nm, "quad") ||
                      strstr(nm, "shuffle") || strstr(nm, "ballot") || strstr(nm, "vote")) {
                     shape = true;
                     has_subgroup = true;
                  }
               }
               break;
            }
         }
      }
   }
   p->buf_used_mask |= p->buf_write_mask;
   p->retile_ok = !shape;
   /* SIMD-group operations are fine: a hardware thread keeps its lane for every virtual thread
    * (vidx = k * 256 + hardware index), so one round of the k loop is whole virtual SIMD-groups */
   p->coarsen_ok = !bar_if_phi;
   p->has_subgroup = has_subgroup;
   p->has_barrier = has_barrier;
   p->bar_in_loop = bar_in_loop;
   p->bar_if_phi = bar_if_phi;
}

struct mfcs_pipeline *
mfcs_pipeline_create(const void *bitcode, size_t size, const char *name,
                     const struct mf_air_constants *constants, char *err, size_t err_size)
{
   return mfcs_pipeline_create_linked(bitcode, size, name, constants, NULL, 0, err, err_size);
}

static struct mfcs_pipeline *
pipeline_create(const void *bitcode, size_t size, const char *name, const struct mf_air_constants *constants,
                const struct mfrp_linked_function *linked, unsigned linked_count, bool opencl, char *err, size_t err_size)
{
   err[0] = 0;
   if (!g_ok) {
      snprintf(err, err_size, "mfcs: GPU back end not initialised");
      return NULL;
   }
   /* diagnosis: MFCS_DUMP=<folder> keeps each kernel's bitcode for a translation off the board */
   const char *dump = getenv("MFCS_DUMP");
   if (dump && !strchr(name, '/')) {
      static int serial;
      char path[512];
      snprintf(path, sizeof(path), "%s/%03d-%s.bc", dump, __atomic_fetch_add(&serial, 1, __ATOMIC_RELAXED), name);
      FILE *f = fopen(path, "wx");
      if (f) {
         fwrite(bitcode, 1, size, f);
         fclose(f);
      }
   }
   struct mfcs_pipeline *p = calloc(1, sizeof(*p));
   if (!p) {
      snprintf(err, err_size, "out of memory");
      return NULL;
   }
   struct mf_air_varyings vary;
   memset(&vary, 0, sizeof(vary));
   pthread_mutex_lock(&g_front_lock);
   const uint64_t translate_start = mf_perf_now_ns();
   p->tmpl = mf_air_to_nir_linked(&g_dev, bitcode, size, name, constants, (const struct mf_air_linked_function *)linked,
                                  linked_count, opencl, &vary, &p->info, err, err_size);
   mf_perf_record_setup(mf_perf_now_ns() - translate_start, 0);
   pthread_mutex_unlock(&g_front_lock);
   if (!p->tmpl) {
      free(p);
      return NULL;
   }
   if (p->info.stage != MESA_SHADER_COMPUTE) {
      snprintf(err, err_size, "%s is not a kernel function", name);
      ralloc_free(p->tmpl);
      free(p);
      return NULL;
   }
   snprintf(p->name, sizeof(p->name), "%s", name);
   pthread_mutex_init(&p->compile_lock, NULL);
   scan_template(p);
   if (p->bar_in_loop && g_log && getenv("MFCS_LOG_NIR"))
      nir_print_shader(p->tmpl, g_log);
   logf_("mfcs: pipeline %s: %u LLVM instructions, buffers 0x%x textures r 0x%x w 0x%x q 0x%x, "
         "samplers 0x%x (+%u inline), %s", name, p->info.instructions, p->info.buffer_mask,
         p->tex_read_mask, p->tex_write_mask, p->tex_query_mask, p->smp_mask,
         p->info.inline_sampler_count, p->retile_ok ? "re-tileable" : "fixed threadgroup shape");
   return p;
}

struct mfcs_pipeline *
mfcs_pipeline_create_linked(const void *bitcode, size_t size, const char *name,
                            const struct mf_air_constants *constants, const struct mfrp_linked_function *linked,
                            unsigned linked_count, char *err, size_t err_size)
{
   return pipeline_create(bitcode, size, name, constants, linked, linked_count, false, err, err_size);
}

struct mfcs_pipeline *
mfcs_pipeline_create_fc(const void *bitcode, size_t size, const char *name,
                        const uint64_t fc_set[2], const uint32_t fc_val[128],
                        char *err, size_t err_size)
{
   if (!fc_set || !(fc_set[0] | fc_set[1]))
      return mfcs_pipeline_create(bitcode, size, name, NULL, err, err_size);
   struct mf_air_constants c;
   memset(&c, 0, sizeof(c));
   for (unsigned i = 0; i < 128; i++)
      if ((fc_set[i >> 6] >> (i & 63)) & 1ull)
         mf_air_constant_set(&c, i, &fc_val[i], sizeof(uint32_t));
   return mfcs_pipeline_create(bitcode, size, name, &c, err, err_size);
}

struct mfcs_pipeline *
mfcs_pipeline_create_raw(const void *bitcode, size_t size, const char *name,
                         const uint64_t fc_set[2], const uint8_t fc_bytes[128][16],
                         char *err, size_t err_size)
{
   _Static_assert(MF_AIR_MAX_FUNCTION_CONSTANTS == 128 && MF_AIR_FC_BYTES == 16, "fc layout");
   if (!fc_set || !fc_bytes || !(fc_set[0] | fc_set[1]))
      return mfcs_pipeline_create(bitcode, size, name, NULL, err, err_size);
   struct mf_air_constants c;
   memset(&c, 0, sizeof(c));
   for (unsigned i = 0; i < 128; i++)
      if ((fc_set[i >> 6] >> (i & 63)) & 1ull)
         mf_air_constant_set(&c, i, fc_bytes[i], 16);
   return mfcs_pipeline_create(bitcode, size, name, &c, err, err_size);
}

static void
pipeline_free(struct mfcs_pipeline *p)
{
   pthread_mutex_lock(&g_lock);
   for (struct variant *v = p->variants, *n; v; v = n) {
      n = v->next;
      if (v->ok)
         mf_compute_destroy(&g_dev, &v->cp);
      free(v);
   }
   pthread_mutex_unlock(&g_lock);
   pthread_mutex_destroy(&p->compile_lock);
   ralloc_free(p->tmpl);
   free(p);
}

/* Shared pipelines, the last one used first, with at most CS_KEEP that nobody uses. Never held with g_lock. */
#define CS_KEEP 16
static pthread_mutex_t g_cs_share_lock = PTHREAD_MUTEX_INITIALIZER;
static struct mfcs_pipeline *g_cs_share;

static struct mfcs_pipeline *
cs_share_take_locked(const uint8_t digest[32])
{
   for (struct mfcs_pipeline **at = &g_cs_share, *p; (p = *at); at = &p->share_next) {
      if (memcmp(p->digest, digest, sizeof(p->digest)))
         continue;
      *at = p->share_next;
      p->share_next = g_cs_share;
      g_cs_share = p;
      p->users++;
      return p;
   }
   return NULL;
}

static void
cs_share_trim(unsigned keep)
{
   struct mfcs_pipeline *gone = NULL;
   pthread_mutex_lock(&g_cs_share_lock);
   unsigned unused = 0;
   for (struct mfcs_pipeline **at = &g_cs_share, *p; (p = *at);) {
      if (p->users || ++unused <= keep) {
         at = &p->share_next;
         continue;
      }
      *at = p->share_next;
      p->share_next = gone;
      gone = p;
   }
   pthread_mutex_unlock(&g_cs_share_lock);
   for (struct mfcs_pipeline *next; gone; gone = next) {
      next = gone->share_next;
      pipeline_free(gone);
   }
}

struct mfcs_pipeline *
mfcs_pipeline_create_shared(const void *bitcode, size_t size, const char *name, int opencl, char *err, size_t err_size)
{
   uint8_t digest[32];
   struct mesa_blake3 h;
   const uint8_t language = opencl != 0;
   _mesa_blake3_init(&h);
   _mesa_blake3_update(&h, &language, 1);
   _mesa_blake3_update(&h, name, strlen(name) + 1);
   _mesa_blake3_update(&h, bitcode, size);
   _mesa_blake3_final(&h, digest);
   err[0] = 0;
   pthread_mutex_lock(&g_cs_share_lock);
   struct mfcs_pipeline *p = cs_share_take_locked(digest);
   pthread_mutex_unlock(&g_cs_share_lock);
   if (p)
      return p;
   struct mfcs_pipeline *made = pipeline_create(bitcode, size, name, NULL, NULL, 0, opencl, err, err_size);
   if (!made)
      return NULL;
   /* another thread may have made the same one meanwhile */
   pthread_mutex_lock(&g_cs_share_lock);
   p = cs_share_take_locked(digest);
   if (!p) {
      made->shared = true;
      made->users = 1;
      memcpy(made->digest, digest, sizeof(digest));
      made->share_next = g_cs_share;
      g_cs_share = made;
   }
   pthread_mutex_unlock(&g_cs_share_lock);
   if (!p)
      return made;
   pipeline_free(made);
   return p;
}

void
mfcs_pipeline_destroy(struct mfcs_pipeline *p)
{
   if (!p)
      return;
   if (!p->shared) {
      pipeline_free(p);
      return;
   }
   pthread_mutex_lock(&g_cs_share_lock);
   p->users--;
   pthread_mutex_unlock(&g_cs_share_lock);
   cs_share_trim(CS_KEEP);
}

uint32_t
mfcs_pipeline_max_threads(const struct mfcs_pipeline *p)
{
   /* with SIMD-group operations larger groups work (MetalPerformanceShaders dispatches 2 x 256 without
    * asking), but an app that asks gets the size the hardware runs in one go */
   return p && (p->retile_ok || (p->coarsen_ok && !p->has_subgroup)) ? MFCS_MAX_COARSEN_WG : V3D_MAX_WG;
}

uint32_t
mfcs_pipeline_most_threads(const struct mfcs_pipeline *p)
{
   return p && (p->retile_ok || p->coarsen_ok) ? MFCS_MAX_COARSEN_WG : V3D_MAX_WG;
}

uint32_t
mfcs_pipeline_static_shared(const struct mfcs_pipeline *p)
{
   return p ? p->tmpl->info.shared_size : 0;
}

uint32_t
mfcs_pipeline_tg_buffer_mask(const struct mfcs_pipeline *p)
{
   return p ? p->info.tg_buffer_mask : 0;
}

uint32_t
mfcs_pipeline_tg_buffer_size(const struct mfcs_pipeline *p, unsigned n)
{
   return p && n < MFCS_MAX_TG_BUFFERS ? p->info.tg_buffer_size[n] : 0;
}

uint32_t
mfcs_pipeline_imageblock_pixel_bytes(const struct mfcs_pipeline *p)
{
   return p ? p->info.imageblock_pixel_bytes : 0;
}

uint32_t
mfcs_pipeline_tile_rt_mask(const struct mfcs_pipeline *p)
{
   return p ? p->info.tile_rt_mask : 0;
}

uint32_t
mfcs_pipeline_tex_write_mask(const struct mfcs_pipeline *p)
{
   return p ? p->tex_write_mask : 0;
}

int
mfcs_pipeline_reads_addresses(const struct mfcs_pipeline *p)
{
   return p && p->info.reads_addresses;
}

static int
arg_resource(const struct mf_air_info *info, uint32_t i, struct mfcs_arg_resource *out)
{
   if (i >= info->arg_resource_count)
      return 0;
   const struct mf_air_arg_resource *r = &info->arg_resources[i];
   *out = (struct mfcs_arg_resource){ .offset = r->offset, .buffer = r->buffer, .slot = r->slot, .sampler = r->sampler };
   return 1;
}

int
mfcs_pipeline_arg_resource(const struct mfcs_pipeline *p, uint32_t i, struct mfcs_arg_resource *out)
{
   return arg_resource(&p->info, i, out);
}

void
mfcs_pipeline_set_exact_sampling(struct mfcs_pipeline *p, uint32_t tex_mask)
{
   if (p)
      p->exact_tex_mask = tex_mask;
}

/* The TMU filters RGB10A2 and 16-bit float textures at half precision even with
 * a 32-bit result. Use the memory path when rounding would propagate through mip levels. */
static bool
tmu_inexact_format(const struct fmt_desc *f)
{
   return f && (f->id == F_RGB10A2 || f->id == F_RGBA16F || f->id == F_RG16F || f->id == F_R16F ||
                f->id == F_RG11B10F);
}

/* ---- texture lowering (raw memory) -------------------------------------- */

struct lower_ctx {
   const uint8_t *tex_fmt;            /* per texture slot: index into k_formats + 1 */
   /* per texture slot: channel swizzle of what memory-path reads and samples return (swz_norm;
    * 0 = none). TMU reads get it in the texture state (swz_compose) instead. */
   const uint32_t *tex_swz;
   /* the sample_compare / gather_compare being lowered: reference value and MTLCompareFunction
    * applied to every texel before filtering (Apple GPUs filter the comparison results) */
   nir_def *cmp_ref;
   uint8_t cmp_func;
   const struct sampler_key *smp;     /* MFCS_MAX_SAMPLERS + inline samplers */
   /* render stages read texture memory as UBOs (TMU loads) at tex_mem_base + t
    * and find their sizes at parameter slot tex_param_base + t; compute
    * kernels use SSBOs MFCS_TEX_SSBO_BASE + t (they may also write) */
   bool ubo;
   /* render stages: a texture slot without a texture reads as zero (Metal leaves reads of
    * unbound textures undefined; uber shaders declare textures they only use on some paths) */
   bool unbound_zero;
   /* fragment / compute functions: read-only sampling goes to the TMU where the format allows;
    * each (texture, sampler) pair becomes one combined V3D texture unit */
   struct rp_unit *units;
   struct compute_fetches *fetches;
   uint32_t *nunits, *tex32;
   uint32_t tmu_forbidden_mask;       /* bit t = slot t must stay on raw memory (e.g. written in CS) */
   uint32_t max_units;                /* 0 = MF_MAX_DRAW_TEXTURES */
   unsigned tex_mem_base, tex_param_base;
   /* render stages: levels past 0 of texture slot t come from mip table slot
    * mip_slot_base + t of the parameter block (RP_MIP_TABLE); *mip_used gets its bit */
   uint32_t *mip_used;
   unsigned mip_slot_base;
   uint32_t ib_w, ib_h; /* compute explicit imageblock size (0 = none) */
   uint32_t local[3];   /* compute logical workgroup size (0 = unspecified) */
   bool has_ib_flush;   /* shader contains deferred imageblock slice flush(es) */
   char *err;
   size_t err_size;
   bool failed;
};

static nir_def *
tex_mem_load(nir_builder *b, const struct lower_ctx *lc, unsigned ncomp, unsigned t, nir_def *addr,
             unsigned align)
{
   if (lc->ubo)
      return nir_load_ubo(b, ncomp, 32, nir_imm_int(b, (int)(lc->tex_mem_base + t)), addr, .align_mul = align,
                          .align_offset = 0, .range_base = 0, .range = ~0u);
   return nir_load_ssbo(b, ncomp, 32, nir_imm_int(b, MFCS_TEX_SSBO_BASE + (int)t), addr, .align_mul = align,
                        .align_offset = 0);
}

static nir_def *
param(nir_builder *b, unsigned byte_off, unsigned ncomp)
{
   return nir_load_ubo(b, ncomp, 32, nir_imm_int(b, MFCS_PARAM_UBO), nir_imm_int(b, (int)byte_off),
                       .align_mul = 16, .align_offset = byte_off % 16, .range_base = 0, .range = ~0u);
}

static const struct fmt_desc *
slot_fmt(const struct lower_ctx *lc, unsigned t)
{
   if (t >= MFCS_MAX_TEXTURES || !lc->tex_fmt[t])
      return NULL;
   return &k_formats[lc->tex_fmt[t] - 1];
}

static nir_def *
unorm8(nir_builder *b, nir_def *w, unsigned byte)
{
   return nir_fmul_imm(b, nir_u2f32(b, nir_ubitfield_extract_imm(b, w, byte * 8, 8)), 1.0 / 255.0);
}

static bool
def_is_const_zero(const nir_def *d)
{
   if (!d || nir_def_instr(d)->type != nir_instr_type_load_const)
      return false;
   return nir_instr_as_load_const(nir_def_instr(d))->value[0].u32 == 0;
}

/* Per-mip-level parameters (width, height, pitch, rel_byte_off) for texture slot 't'.
 * Level 0 (or render-stage UBO path) reads the fixed PARAM_TEX slot with offset 0. */
/* Render stages' mip table: after the parameter slots, per table slot (rp_mip_slot) 16
 * entries of 16 bytes - levels 0..14 as kernels have them (width, height, pitch, offset from
 * level 0; levels past the texture's last repeat it) and in entry 15 the last level. Filled by
 * mfrp_draw for the slots a variant uses. */
#define RP_MIP_TABLE 768
#define RP_MIP_SLOT_BYTES 256
static unsigned
rp_mip_slot(const struct lower_ctx *lc, unsigned t)
{
   const unsigned slot = lc->mip_slot_base + t;
   *lc->mip_used |= 1u << slot;
   return RP_MIP_TABLE + slot * RP_MIP_SLOT_BYTES;
}

static nir_def *
mip_param(nir_builder *b, const struct lower_ctx *lc, unsigned t, nir_def *lod)
{
   if (lc->ubo && lc->mip_used && lod && !def_is_const_zero(lod) && t < MFCS_MAX_TEXTURES) {
      nir_def *cl = nir_umin(b, lod, nir_imm_int(b, MFCS_MAX_LEVELS - 1));
      nir_def *off = nir_iadd_imm(b, nir_ishl_imm(b, cl, 4), (int)rp_mip_slot(lc, t));
      return nir_load_ubo(b, 4, 32, nir_imm_int(b, MFCS_PARAM_UBO), off, .align_mul = 16, .align_offset = 0,
                          .range_base = 0, .range = ~0u);
   }
   if (lc->ubo || !lod || def_is_const_zero(lod)) {
      nir_def *p3 = param(b, PARAM_TEX + 16 * (lc->tex_param_base + t), 3);
      return nir_vec4(b, nir_channel(b, p3, 0), nir_channel(b, p3, 1), nir_channel(b, p3, 2), nir_imm_int(b, 0));
   }
   nir_def *cl = nir_umin(b, lod, nir_imm_int(b, MFCS_MAX_LEVELS - 1));
   nir_def *off = nir_iadd_imm(b, nir_ishl_imm(b, cl, 4), (int)(CS_PARAM_TEX_MIP + t * MFCS_MAX_LEVELS * 16));
   return nir_load_ubo(b, 4, 32, nir_imm_int(b, MFCS_PARAM_UBO), off, .align_mul = 16, .align_offset = 0,
                       .range_base = 0, .range = ~0u);
}

/* One texel (integer coordinates already inside the texture) as vec4 float. */
static nir_def *fetch_at(nir_builder *b, const struct lower_ctx *lc, const struct fmt_desc *f, unsigned t,
                         nir_def *x, nir_def *y, nir_def *w, nir_def *pitch, nir_def *base_off);

/* GBGR422 / BGRG422 texel (x, y) as Metal returns it (measured on Apple GPUs, r2/host/g422_probe):
 * (Cr, Y', Cb, 1), Y' of the pixel, chroma reconstructed linearly at chroma coordinate
 * (x + 0.5) / 2 - 0.5 clamped to the edge pairs: 3/4 of the pixel's pair + 1/4 of the left
 * (even x) or right (odd x) pair. No colour conversion (the shader does it). */
static nir_def *
fetch_422(nir_builder *b, const struct lower_ctx *lc, const struct fmt_desc *f, unsigned t, nir_def *x, nir_def *y,
          nir_def *w, nir_def *pitch, nir_def *base_off)
{
   nir_def *row = nir_imul(b, y, pitch);
   if (base_off && !def_is_const_zero(base_off))
      row = nir_iadd(b, base_off, row);
   nir_def *pair = nir_ushr_imm(b, x, 1);
   nir_def *odd = nir_ieq_imm(b, nir_iand_imm(b, x, 1), 1);
   nir_def *last = nir_ushr_imm(b, nir_iadd_imm(b, w, -1), 1);   /* last pair (w >= 1) */
   nir_def *npair = nir_bcsel(b, odd, nir_umin(b, nir_iadd_imm(b, pair, 1), last),
                              nir_bcsel(b, nir_ieq_imm(b, pair, 0), pair, nir_iadd_imm(b, pair, -1)));
   nir_def *w0 = tex_mem_load(b, lc, 1, t, nir_iadd(b, row, nir_ishl_imm(b, pair, 2)), 4);
   nir_def *w1 = tex_mem_load(b, lc, 1, t, nir_iadd(b, row, nir_ishl_imm(b, npair, 2)), 4);
   const bool g = f->id == F_GBGR422;
   const unsigned ycb = g ? 1 : 0, ycr = g ? 3 : 2, y0 = g ? 0 : 1, y1 = g ? 2 : 3;
   nir_def *yv = nir_bcsel(b, odd, unorm8(b, w0, y1), unorm8(b, w0, y0));
   nir_def *cb = nir_flrp(b, unorm8(b, w0, ycb), unorm8(b, w1, ycb), nir_imm_float(b, 0.25f));
   nir_def *cr = nir_flrp(b, unorm8(b, w0, ycr), unorm8(b, w1, ycr), nir_imm_float(b, 0.25f));
   return nir_vec4(b, cr, yv, cb, nir_imm_float(b, 1.0f));
}

/* RGB10_420_2P texel (x, y) as Metal returns it (measured on an Apple GPU): (Cr, Y', Cb, 1), the upper 10 bits of
 * each 16, chroma linear at ((x, y) + 0.5) / 2 - 0.5 clamped to the edge. */
static nir_def *
fetch_x420(nir_builder *b, const struct lower_ctx *lc, unsigned t, nir_def *x, nir_def *y, nir_def *pitch)
{
   nir_def *addr = nir_iadd(b, nir_imul(b, y, pitch), nir_ishl_imm(b, x, 1));
   nir_def *luma = nir_ushr(b, tex_mem_load(b, lc, 1, t, nir_iand_imm(b, addr, ~3), 4),
                            nir_ishl_imm(b, nir_iand_imm(b, addr, 2), 3));
   nir_def *plane = mip_param(b, lc, t, nir_imm_int(b, 1));
   nir_def *at[2][2];   /* column, row: the sample over the pixel, its neighbour on the pixel's side */
   for (int i = 0; i < 2; i++) {
      nir_def *p = i ? y : x, *c = nir_ushr_imm(b, p, 1);
      nir_def *next = nir_iadd(b, c, nir_iadd_imm(b, nir_ishl_imm(b, nir_iand_imm(b, p, 1), 1), -1));
      nir_def *last = nir_iadd_imm(b, nir_channel(b, plane, i), -1);
      at[i][0] = nir_imin(b, c, last);
      at[i][1] = nir_imax(b, nir_imin(b, next, last), nir_imm_int(b, 0));
   }
   nir_def *sum[2] = { nir_imm_int(b, 0), nir_imm_int(b, 0) };
   for (int j = 0; j < 2; j++) {
      nir_def *row = nir_iadd(b, nir_channel(b, plane, 3), nir_imul(b, at[1][j], nir_channel(b, plane, 2)));
      for (int i = 0; i < 2; i++) {
         nir_def *w = tex_mem_load(b, lc, 1, t, nir_iadd(b, row, nir_ishl_imm(b, at[0][i], 2)), 4);
         for (int k = 0; k < 2; k++)
            sum[k] = nir_iadd(b, sum[k], nir_imul_imm(b, nir_ubitfield_extract_imm(b, w, 16 * k + 6, 10), (i ? 1 : 3) * (j ? 1 : 3)));
      }
   }
   return nir_vec4(b, nir_fmul_imm(b, nir_u2f32(b, sum[1]), 1.0 / (16 * 1023)),
                   nir_fmul_imm(b, nir_u2f32(b, nir_ubitfield_extract_imm(b, luma, 6, 10)), 1.0 / 1023),
                   nir_fmul_imm(b, nir_u2f32(b, sum[0]), 1.0 / (16 * 1023)), nir_imm_float(b, 1.0f));
}

/* Byte offset of pixel (x, y) in a UIF image with one byte per pixel (v3d_get_uif_pixel_offset in Mesa's v3d_tiling.c) */
static nir_def *
uif_s8_offset(nir_builder *b, nir_def *x, nir_def *y, nir_def *layout)
{
   nir_def *rows = nir_iand_imm(b, layout, 0x7fffffff), *xor = nir_ushr_imm(b, layout, 31);
   nir_def *bx = nir_ushr_imm(b, x, 4), *by = nir_ushr_imm(b, y, 4), *column = nir_ushr_imm(b, bx, 2);
   by = nir_ixor(b, by, nir_ishl_imm(b, nir_iand(b, nir_iand_imm(b, column, 1), xor), 4));
   nir_def *block = nir_iadd(b, nir_imul(b, column, nir_ishl_imm(b, nir_iadd_imm(b, rows, -1), 2)),
                             nir_iadd(b, bx, nir_ishl_imm(b, by, 2)));
   nir_def *utile = nir_ior(b, nir_ishl_imm(b, nir_iand_imm(b, y, 8), 4), nir_ishl_imm(b, nir_iand_imm(b, x, 8), 3));
   nir_def *in_utile = nir_ior(b, nir_ishl_imm(b, nir_iand_imm(b, y, 7), 3), nir_iand_imm(b, x, 7));
   return nir_iadd(b, nir_ishl_imm(b, block, 8), nir_ior(b, utile, in_utile));
}

static uint32_t
uif_param(const struct mfcs_texture *t)
{
   if (t->pixel_format != 253)
      return t->pitch;
   const uint32_t f = t->kind == MFCS_TEX_2D_MS ? 2 : 1;
   struct mf_surface s;
   mf_surface_init_uif(&s, NULL, 0, t->width * f, t->height * f, MF_FORMAT_S8);
   return s.padded_height_ub | (s.tiling == MF_TILING_UIF_XOR ? 1u << 31 : 0);
}

static nir_def *
fetch_at(nir_builder *b, const struct lower_ctx *lc, const struct fmt_desc *f, unsigned t, nir_def *x, nir_def *y,
         nir_def *w_tex, nir_def *pitch, nir_def *base_off)
{
   if (f->id == F_X420)
      return fetch_x420(b, lc, t, x, y, pitch);
   if (fmt_is_subsampled(f))
      return fetch_422(b, lc, f, t, x, y, w_tex, pitch, base_off);
   const bool bc = f->id == F_BC;
   nir_def *tx = nir_iand_imm(b, x, 3), *ty = nir_iand_imm(b, y, 3);
   if (bc) {
      x = nir_ushr_imm(b, x, 2);
      y = nir_ushr_imm(b, y, 2);
   }
   nir_def *addr = f->id == F_S8 ? uif_s8_offset(b, x, y, pitch)
                                 : nir_iadd(b, nir_imul(b, y, pitch), nir_imul_imm(b, x, f->bpp));
   if (base_off && !def_is_const_zero(base_off))
      addr = nir_iadd(b, base_off, addr);
   nir_def *zero = nir_imm_float(b, 0.0f), *one = nir_imm_float(b, 1.0f);
   nir_def *w = NULL, *v2 = NULL, *v4 = NULL;
   if (f->bpp <= 4) {
      nir_def *aligned = f->bpp == 4 ? addr : nir_iand_imm(b, addr, ~3);
      w = tex_mem_load(b, lc, 1, t, aligned, 4);
      if (f->bpp < 4)
         w = nir_ushr(b, w, nir_imul_imm(b, nir_iand_imm(b, addr, 3), 8));
   } else if (f->bpp == 8) {
      v2 = tex_mem_load(b, lc, 2, t, addr, 8);
   } else {
      v4 = tex_mem_load(b, lc, 4, t, addr, 16);
   }
   nir_def *r;
   switch (f->id) {
   case F_RGBA8:
      r = nir_unpack_unorm_4x8(b, w);
      break;
   case F_BGRA8: {
      nir_def *c = nir_unpack_unorm_4x8(b, w);
      r = nir_vec4(b, nir_channel(b, c, 2), nir_channel(b, c, 1), nir_channel(b, c, 0), nir_channel(b, c, 3));
      break;
   }
   case F_R8:
      r = nir_vec4(b, unorm8(b, w, 0), zero, zero, one);
      break;
   case F_A8:
      r = nir_vec4(b, zero, zero, zero, unorm8(b, w, 0));
      break;
   case F_RG8:
      r = nir_vec4(b, unorm8(b, w, 0), unorm8(b, w, 1), zero, one);
      break;
   case F_RGBA16F: {
      nir_def *lo = nir_unpack_half_2x16(b, nir_channel(b, v2, 0));
      nir_def *hi = nir_unpack_half_2x16(b, nir_channel(b, v2, 1));
      r = nir_vec4(b, nir_channel(b, lo, 0), nir_channel(b, lo, 1), nir_channel(b, hi, 0), nir_channel(b, hi, 1));
      break;
   }
   case F_RG16UI:
      r = nir_vec4(b, nir_iand_imm(b, w, 65535), nir_ushr_imm(b, w, 16),
                   nir_imm_int(b, 0), nir_imm_int(b, 1));
      break;
   case F_R32UI:
      r = nir_vec4(b, w, nir_imm_int(b, 0), nir_imm_int(b, 0), nir_imm_int(b, 1));
      break;
   case F_S8:
      r = nir_vec4(b, nir_iand_imm(b, w, 255), nir_imm_int(b, 0), nir_imm_int(b, 0), nir_imm_int(b, 1));
      break;
   case F_RGB10A2UI:
      r = nir_vec4(b, nir_ubitfield_extract_imm(b, w, 0, 10), nir_ubitfield_extract_imm(b, w, 10, 10),
                   nir_ubitfield_extract_imm(b, w, 20, 10), nir_ushr_imm(b, w, 30));
      break;
   case F_INT: {
      nir_def *c[4] = { nir_imm_int(b, 0), nir_imm_int(b, 0), nir_imm_int(b, 0), nir_imm_int(b, 1) };
      for (unsigned i = 0; i < f->nc; i++) {
         nir_def *word = v4 ? nir_channel(b, v4, i * f->bits / 32) : v2 ? nir_channel(b, v2, i * f->bits / 32) : w;
         const unsigned at = i * f->bits % 32;
         c[i] = f->bits == 32 ? word
              : f->sgn ? nir_ibitfield_extract(b, word, nir_imm_int(b, at), nir_imm_int(b, f->bits)) : nir_ubitfield_extract_imm(b, word, at, f->bits);
      }
      r = nir_vec(b, c, 4);
      break;
   }
   case F_RG16F: {
      nir_def *c = nir_unpack_half_2x16(b, w);
      r = nir_vec4(b, nir_channel(b, c, 0), nir_channel(b, c, 1), zero, one);
      break;
   }
   case F_R16F:
      r = nir_vec4(b, nir_channel(b, nir_unpack_half_2x16(b, w), 0), zero, zero, one);
      break;
   case F_RGBA32F:
      r = v4;
      break;
   case F_RG32F:
      r = nir_vec4(b, nir_channel(b, v2, 0), nir_channel(b, v2, 1), zero, one);
      break;
   case F_R32F:
      r = nir_vec4(b, w, zero, zero, one);
      break;
   case F_RGBA16UN: {
      nir_def *lo = nir_unpack_unorm_2x16(b, nir_channel(b, v2, 0));
      nir_def *hi = nir_unpack_unorm_2x16(b, nir_channel(b, v2, 1));
      r = nir_vec4(b, nir_channel(b, lo, 0), nir_channel(b, lo, 1), nir_channel(b, hi, 0), nir_channel(b, hi, 1));
      break;
   }
   case F_RG16UN: {
      nir_def *c = nir_unpack_unorm_2x16(b, w);
      r = nir_vec4(b, nir_channel(b, c, 0), nir_channel(b, c, 1), zero, one);
      break;
   }
   case F_R16UN:
      r = nir_vec4(b, nir_channel(b, nir_unpack_unorm_2x16(b, w), 0), zero, zero, one);
      break;
   case F_D32F:   /* depth textures read as (d, d, d, 1) (Apple GPUs; depth2d takes d) */
      r = nir_vec4(b, w, w, w, one);
      break;
   case F_D16: {
      nir_def *d = nir_channel(b, nir_unpack_unorm_2x16(b, w), 0);
      r = nir_vec4(b, d, d, d, one);
      break;
   }
   case F_RGB10A2: {
      nir_def *c[4];
      for (unsigned i = 0; i < 3; i++)
         c[f->mtl == 94 ? 2 - i : i] =
            nir_fmul_imm(b, nir_u2f32(b, nir_ubitfield_extract_imm(b, w, i * 10, 10)), 1.0 / 1023.0);
      c[3] = nir_fmul_imm(b, nir_u2f32(b, nir_ubitfield_extract_imm(b, w, 30, 2)), 1.0 / 3.0);
      r = nir_vec(b, c, 4);
      break;
   }
   case F_SNORM: {
      nir_def *c[4] = { zero, zero, zero, one };
      const int max = (1 << (f->bits - 1)) - 1;
      for (unsigned i = 0; i < f->nc; i++) {
         nir_def *word = v2 ? nir_channel(b, v2, i * f->bits / 32) : w;
         c[i] = nir_ibitfield_extract(b, word, nir_imm_int(b, i * f->bits % 32), nir_imm_int(b, f->bits));
         c[i] = nir_fmul_imm(b, nir_i2f32(b, nir_imax(b, c[i], nir_imm_int(b, -max))), 1.0 / max);
      }
      r = nir_vec(b, c, 4);
      break;
   }
   case F_PACKED16: {
      nir_def *c[4] = { zero, zero, zero, one };
      for (unsigned i = 0; i < 4; i++) {
         const uint8_t *at = packed16_bits(f)[i];
         if (at[1])
            c[i] = nir_fmul_imm(b, nir_u2f32(b, nir_ubitfield_extract_imm(b, w, at[0], at[1])), 1.0 / ((1 << at[1]) - 1));
      }
      r = nir_vec(b, c, 4);
      break;
   }
   case F_BC:
      r = mf_bc_texel(b, f->nc, f->sgn, v4 ? v4 : v2, tx, ty);
      break;
   case F_RGB9E5: {
      nir_def *c = nir_format_unpack_r9g9b9e5(b, w);
      r = nir_vec4(b, nir_channel(b, c, 0), nir_channel(b, c, 1), nir_channel(b, c, 2), one);
      break;
   }
   case F_RG11B10F: {
      nir_def *c = nir_format_unpack_11f11f10f(b, w);
      r = nir_vec4(b, nir_channel(b, c, 0), nir_channel(b, c, 1), nir_channel(b, c, 2), one);
      break;
   }
   default:
      r = nir_imm_vec4(b, 0, 0, 0, 0);
      break;
   }
   if (f->srgb) {
      nir_def *rgb = nir_format_srgb_to_linear(b, nir_trim_vector(b, r, 3));
      r = nir_vec4(b, nir_channel(b, rgb, 0), nir_channel(b, rgb, 1), nir_channel(b, rgb, 2), nir_channel(b, r, 3));
   }
   return r;
}

/* Integer texel coordinate under an address mode: the coordinate to read
 * (always inside 0..n-1) and whether the texel is inside (else border). */
static nir_def *
address(nir_builder *b, nir_def *i, nir_def *n, unsigned mode, nir_def **inside)
{
   nir_def *nm1 = nir_iadd_imm(b, n, -1);
   *inside = nir_imm_true(b);
   switch (mode) {
   case MFCS_ADDR_REPEAT: {
      nir_def *r = nir_irem(b, i, n);
      return nir_bcsel(b, nir_ilt_imm(b, r, 0), nir_iadd(b, r, n), r);
   }
   case MFCS_ADDR_MIRROR_REPEAT: {
      nir_def *n2 = nir_ishl_imm(b, n, 1);
      nir_def *r = nir_irem(b, i, n2);
      r = nir_bcsel(b, nir_ilt_imm(b, r, 0), nir_iadd(b, r, n2), r);
      return nir_bcsel(b, nir_ige(b, r, n), nir_isub(b, nir_iadd_imm(b, n2, -1), r), r);
   }
   case MFCS_ADDR_MIRROR_CLAMP_EDGE:
      i = nir_bcsel(b, nir_ilt_imm(b, i, 0), nir_isub(b, nir_imm_int(b, -1), i), i);
      return nir_imin(b, nir_imax(b, i, nir_imm_int(b, 0)), nm1);
   case MFCS_ADDR_CLAMP_ZERO:
   case MFCS_ADDR_CLAMP_BORDER:
      *inside = nir_iand(b, nir_ige_imm(b, i, 0), nir_ilt(b, i, n));
      return nir_imin(b, nir_imax(b, i, nir_imm_int(b, 0)), nm1);
   default:   /* clamp to edge */
      return nir_imin(b, nir_imax(b, i, nir_imm_int(b, 0)), nm1);
   }
}

static nir_def *
border_color(nir_builder *b, const struct fmt_desc *f, const struct sampler_key *s)
{
   if (fmt_is_int(f)) {
      const bool bc = s->addr_s == MFCS_ADDR_CLAMP_BORDER || s->addr_t == MFCS_ADDR_CLAMP_BORDER;
      const int rgb = bc && s->border == MFCS_BORDER_OPAQUE_WHITE;
      return nir_imm_ivec4(b, rgb, rgb, rgb, rgb || (bc && s->border == MFCS_BORDER_OPAQUE_BLACK) || !f->has_alpha);
   }
   if (s->addr_s == MFCS_ADDR_CLAMP_BORDER || s->addr_t == MFCS_ADDR_CLAMP_BORDER) {
      if (s->border == MFCS_BORDER_OPAQUE_WHITE)
         return nir_imm_vec4(b, 1, 1, 1, 1);
      if (s->border == MFCS_BORDER_OPAQUE_BLACK)
         return nir_imm_vec4(b, 0, 0, 0, 1);
   }
   /* transparent black; formats without alpha read alpha 1 (Metal) */
   return nir_imm_vec4(b, 0, 0, 0, f->has_alpha ? 0.0f : 1.0f);
}

/* sample_compare: 1.0 where "reference <func> texel" holds, else 0.0 (in every channel's place;
 * the instruction returns the first) */
static nir_def *
tex_compare(nir_builder *b, const struct lower_ctx *lc, nir_def *v)
{
   if (!lc->cmp_ref)
      return v;
   nir_def *r = lc->cmp_ref, *d = nir_channel(b, v, 0), *c;
   switch (lc->cmp_func) {
   case 1: c = nir_flt(b, r, d); break;
   case 2: c = nir_feq(b, r, d); break;
   case 3: c = nir_fge(b, d, r); break;
   case 4: c = nir_flt(b, d, r); break;
   case 5: c = nir_fneu(b, r, d); break;
   case 6: c = nir_fge(b, r, d); break;
   case 7: c = nir_imm_true(b); break;
   default: c = nir_imm_false(b); break;
   }
   nir_def *one = nir_b2f32(b, c);
   return nir_vec4(b, one, one, one, nir_imm_float(b, 1.0f));
}

/* Images of texture slot 't': at level 0 (params) and at level 'lod' (a 3D texture halves its
 * depth per level, arrays and cubes keep their count). Render stages: from the mip table. */
static nir_def *
tex_layers(nir_builder *b, const struct lower_ctx *lc, unsigned t, bool is_3d, nir_def *lod)
{
   nir_def *n = lc->ubo ? nir_channel(b, param(b, PARAM_TEX + 16 * (lc->tex_param_base + t), 4), 3)
                        : param(b, CS_PARAM_TEX_LAYERS + 16 * t, 1);
   n = nir_umax(b, n, nir_imm_int(b, 1));
   if (is_3d && lod && lc->ubo && lc->mip_used && !def_is_const_zero(lod) && t < MFCS_MAX_TEXTURES) {
      nir_def *maxl = param(b, rp_mip_slot(lc, t) + 15 * 16, 1);
      nir_def *cl = nir_umin(b, nir_umin(b, lod, maxl), nir_imm_int(b, MFCS_MAX_LEVELS - 1));
      n = nir_umax(b, nir_ushr(b, n, cl), nir_imm_int(b, 1));
   } else if (is_3d && lod && !lc->ubo && !def_is_const_zero(lod)) {
      /* the level mip_param reads: lod clamped to the texture's last level */
      nir_def *maxl = nir_channel(b, param(b, PARAM_TEX + 16 * t, 4), 3);
      nir_def *cl = nir_umin(b, nir_umin(b, lod, maxl), nir_imm_int(b, MFCS_MAX_LEVELS - 1));
      n = nir_umax(b, nir_ushr(b, n, cl), nir_imm_int(b, 1));
   }
   return n;
}

/* byte offset of image 'layer' of a level (h rows of 'pitch' bytes each) */
static nir_def *
layer_off(nir_builder *b, const struct fmt_desc *f, nir_def *base_off, nir_def *layer, nir_def *h, nir_def *pitch)
{
   if (!layer)
      return base_off;
   if (f->id == F_BC)
      h = nir_ushr_imm(b, nir_iadd_imm(b, h, 3), 2);
   return nir_iadd(b, base_off, nir_imul(b, layer, nir_imul(b, h, pitch)));
}

static nir_def *
texel_at(nir_builder *b, const struct lower_ctx *lc, const struct fmt_desc *f, unsigned t,
         const struct sampler_key *s, nir_def *ix, nir_def *iy, nir_def *w, nir_def *h, nir_def *pitch,
         nir_def *base_off)
{
   nir_def *in_x, *in_y;
   /* Apple GPUs clamp the 4:2:2 formats to the edge under clamp_to_zero / clamp_to_border
    * (measured: r2/host/g422_oracle) */
   const unsigned as = fmt_is_subsampled(f) && (s->addr_s == MFCS_ADDR_CLAMP_ZERO || s->addr_s == MFCS_ADDR_CLAMP_BORDER)
                          ? MFCS_ADDR_CLAMP_EDGE : s->addr_s;
   const unsigned at = fmt_is_subsampled(f) && (s->addr_t == MFCS_ADDR_CLAMP_ZERO || s->addr_t == MFCS_ADDR_CLAMP_BORDER)
                          ? MFCS_ADDR_CLAMP_EDGE : s->addr_t;
   nir_def *x = address(b, ix, w, as, &in_x);
   nir_def *y = address(b, iy, h, at, &in_y);
   nir_def *v = fetch_at(b, lc, f, t, x, y, w, pitch, base_off);
   return tex_compare(b, lc, nir_bcsel(b, nir_iand(b, in_x, in_y), v, border_color(b, f, s)));
}

static nir_def *
sample_level(nir_builder *b, const struct lower_ctx *lc, const struct fmt_desc *f, unsigned t,
             const struct sampler_key *s, nir_def *coord, bool is_1d, bool linear, nir_def *lod_i, nir_def *off,
             nir_def *layer)
{
   nir_def *mp = mip_param(b, lc, t, lod_i);
   nir_def *w = nir_channel(b, mp, 0), *h = is_1d ? nir_imm_int(b, 1) : nir_channel(b, mp, 1);
   nir_def *pitch = nir_channel(b, mp, 2), *base_off = nir_channel(b, mp, 3);
   base_off = layer_off(b, f, base_off, layer, nir_channel(b, mp, 1), pitch);
   nir_def *u = nir_channel(b, coord, 0);
   nir_def *v = is_1d ? nir_imm_float(b, 0.5f) : nir_channel(b, coord, 1);
   if (s->normalized) {
      u = nir_fmul(b, u, nir_u2f32(b, w));
      if (!is_1d)
         v = nir_fmul(b, v, nir_u2f32(b, h));
   }
   if (off) {
      /* Metal's sample(s, coord, offset): an integer texel offset, applied in texels of the level
       * that is read, before filtering and address modes */
      u = nir_fadd(b, u, nir_i2f32(b, nir_channel(b, off, 0)));
      if (!is_1d && off->num_components > 1)
         v = nir_fadd(b, v, nir_i2f32(b, nir_channel(b, off, 1)));
   }
   /* keep the float->int conversion defined for huge or NaN coordinates */
   u = nir_fmin(b, nir_fmax(b, u, nir_imm_float(b, -1e7f)), nir_imm_float(b, 1e7f));
   v = nir_fmin(b, nir_fmax(b, v, nir_imm_float(b, -1e7f)), nir_imm_float(b, 1e7f));
   if (!linear)
      return texel_at(b, lc, f, t, s, nir_f2i32(b, nir_ffloor(b, u)), nir_f2i32(b, nir_ffloor(b, v)),
                      w, h, pitch, base_off);
   u = nir_fadd_imm(b, u, -0.5);
   v = nir_fadd_imm(b, v, -0.5);
   nir_def *fu = nir_ffloor(b, u), *fv = nir_ffloor(b, v);
   nir_def *au = nir_fsub(b, u, fu), *av = nir_fsub(b, v, fv);
   nir_def *x0 = nir_f2i32(b, fu), *y0 = nir_f2i32(b, fv);
   nir_def *x1 = nir_iadd_imm(b, x0, 1), *y1 = nir_iadd_imm(b, y0, 1);
   if (is_1d) {
      nir_def *t0 = texel_at(b, lc, f, t, s, x0, nir_imm_int(b, 0), w, h, pitch, base_off);
      nir_def *t1 = texel_at(b, lc, f, t, s, x1, nir_imm_int(b, 0), w, h, pitch, base_off);
      return nir_flrp(b, t0, t1, au);
   }
   nir_def *t00 = texel_at(b, lc, f, t, s, x0, y0, w, h, pitch, base_off);
   nir_def *t10 = texel_at(b, lc, f, t, s, x1, y0, w, h, pitch, base_off);
   nir_def *t01 = texel_at(b, lc, f, t, s, x0, y1, w, h, pitch, base_off);
   nir_def *t11 = texel_at(b, lc, f, t, s, x1, y1, w, h, pitch, base_off);
   return nir_flrp(b, nir_flrp(b, t00, t10, au), nir_flrp(b, t01, t11, au), av);
}

/* 3D: the two images around r = coord.z * depth (nearest: the one it falls in) under the sampler's
 * r address mode, each filtered in x and y like a 2D level; outside under clamp to zero / border:
 * the border colour */
static nir_def *
sample_3d(nir_builder *b, const struct lower_ctx *lc, const struct fmt_desc *f, unsigned t,
          const struct sampler_key *s, nir_def *coord, bool linear, nir_def *lod_i, nir_def *off)
{
   nir_def *d = tex_layers(b, lc, t, true, lod_i);
   struct sampler_key sr = *s;   /* outside in r: the border colour of r's address mode */
   if (s->addr_r == MFCS_ADDR_CLAMP_BORDER)
      sr.addr_s = MFCS_ADDR_CLAMP_BORDER;
   nir_def *r = nir_channel(b, coord, 2);
   if (s->normalized)
      r = nir_fmul(b, r, nir_u2f32(b, d));
   if (off && off->num_components > 2)
      r = nir_fadd(b, r, nir_i2f32(b, nir_channel(b, off, 2)));
   r = nir_fmin(b, nir_fmax(b, r, nir_imm_float(b, -1e7f)), nir_imm_float(b, 1e7f));
   nir_def *in0, *in1;
   if (!linear) {
      nir_def *z = address(b, nir_f2i32(b, nir_ffloor(b, r)), d, s->addr_r, &in0);
      return nir_bcsel(b, in0, sample_level(b, lc, f, t, s, coord, false, false, lod_i, off, z),
                       tex_compare(b, lc, border_color(b, f, &sr)));
   }
   r = nir_fadd_imm(b, r, -0.5);
   nir_def *fr = nir_ffloor(b, r), *a = nir_fsub(b, r, fr);
   nir_def *z0i = nir_f2i32(b, fr);
   nir_def *z0 = address(b, z0i, d, s->addr_r, &in0), *z1 = address(b, nir_iadd_imm(b, z0i, 1), d, s->addr_r, &in1);
   nir_def *bc = tex_compare(b, lc, border_color(b, f, &sr));
   nir_def *v0 = nir_bcsel(b, in0, sample_level(b, lc, f, t, s, coord, false, true, lod_i, off, z0), bc);
   nir_def *v1 = nir_bcsel(b, in1, sample_level(b, lc, f, t, s, coord, false, true, lod_i, off, z1), bc);
   return nir_flrp(b, v0, v1, a);
}

/* Cube face of direction r (Apple GPUs, measured: tests/mfcs/tex_capture.m): the major axis,
 * X before Y before Z on ties, and the face's (s, t) in [0, 1] - the OpenGL / D3D face table
 * with t down. */
static void
cube_face(nir_builder *b, nir_def *x, nir_def *y, nir_def *z, nir_def **face, nir_def **s, nir_def **t)
{
   nir_def *ax = nir_fabs(b, x), *ay = nir_fabs(b, y), *az = nir_fabs(b, z);
   nir_def *xm = nir_iand(b, nir_fge(b, ax, ay), nir_fge(b, ax, az));
   nir_def *ym = nir_iand(b, nir_inot(b, xm), nir_fge(b, ay, az));
   nir_def *px = nir_fge_imm(b, x, 0.0), *py = nir_fge_imm(b, y, 0.0), *pz = nir_fge_imm(b, z, 0.0);
   *face = nir_bcsel(b, xm, nir_bcsel(b, px, nir_imm_int(b, 0), nir_imm_int(b, 1)),
                     nir_bcsel(b, ym, nir_bcsel(b, py, nir_imm_int(b, 2), nir_imm_int(b, 3)),
                               nir_bcsel(b, pz, nir_imm_int(b, 4), nir_imm_int(b, 5))));
   nir_def *sc = nir_bcsel(b, xm, nir_bcsel(b, px, nir_fneg(b, z), z),
                           nir_bcsel(b, ym, x, nir_bcsel(b, pz, x, nir_fneg(b, x))));
   nir_def *tc = nir_bcsel(b, xm, nir_fneg(b, y), nir_bcsel(b, ym, nir_bcsel(b, py, z, nir_fneg(b, z)), nir_fneg(b, y)));
   nir_def *ma = nir_bcsel(b, xm, ax, nir_bcsel(b, ym, ay, az));
   ma = nir_fmax(b, ma, nir_imm_float(b, 1e-30f));
   *s = nir_fmul_imm(b, nir_fadd_imm(b, nir_fdiv(b, sc, ma), 1.0), 0.5);
   *t = nir_fmul_imm(b, nir_fadd_imm(b, nir_fdiv(b, tc, ma), 1.0), 0.5);
}

/* texel (x, y), both inside, of face 'face' at a level */
static nir_def *
cube_fetch(nir_builder *b, const struct lower_ctx *lc, const struct fmt_desc *f, unsigned t, nir_def *face,
           nir_def *x, nir_def *y, nir_def *n, nir_def *pitch, nir_def *base_off)
{
   return tex_compare(b, lc, fetch_at(b, lc, f, t, x, y, n, pitch, layer_off(b, f, base_off, face, n, pitch)));
}

/* For seamless cube filtering, map taps beyond one edge to the adjacent face.
 * For float and depth formats, a corner tap uses the X face. */
static nir_def *
cube_tap_x(nir_builder *b, const struct lower_ctx *lc, const struct fmt_desc *f, unsigned t, nir_def *face,
           nir_def *x, nir_def *y, nir_def *n, nir_def *pitch, nir_def *base_off)
{
   nir_def *nm1 = nir_iadd_imm(b, n, -1), *zero = nir_imm_int(b, 0);
   nir_def *inx = nir_iand(b, nir_ige_imm(b, x, 0), nir_ilt(b, x, n));
   nir_def *iny = nir_iand(b, nir_ige_imm(b, y, 0), nir_ilt(b, y, n));
   nir_def *cx = nir_imin(b, nir_imax(b, x, zero), nm1), *cy = nir_imin(b, nir_imax(b, y, zero), nm1);
   nir_def *corner = nir_iand(b, nir_inot(b, inx), nir_inot(b, iny));
   nir_def *own = nir_ior(b, nir_iand(b, inx, iny), nir_iand(b, corner, nir_ult_imm(b, face, 2)));
   /* off an edge (a corner of a Y or Z face: across its x edge, onto the X face) */
   nir_def *ry = nir_bcsel(b, corner, cy, y);
   nir_def *fn = nir_u2f32(b, n);
   nir_def *sc = nir_fadd_imm(b, nir_fdiv(b, nir_fmul_imm(b, nir_fadd_imm(b, nir_i2f32(b, x), 0.5), 2.0), fn), -1.0);
   nir_def *tc = nir_fadd_imm(b, nir_fdiv(b, nir_fmul_imm(b, nir_fadd_imm(b, nir_i2f32(b, ry), 0.5), 2.0), fn), -1.0);
   nir_def *one = nir_imm_float(b, 1.0f), *mone = nir_imm_float(b, -1.0f);
   nir_def *nsc = nir_fneg(b, sc), *ntc = nir_fneg(b, tc);
   /* the face table inverted: direction of face coordinates (sc, tc) */
   nir_def *dx = nir_bcsel(b, nir_ieq_imm(b, face, 0), one, nir_bcsel(b, nir_ieq_imm(b, face, 1), mone,
                 nir_bcsel(b, nir_ieq_imm(b, face, 5), nsc, sc)));
   nir_def *dy = nir_bcsel(b, nir_ieq_imm(b, face, 2), one, nir_bcsel(b, nir_ieq_imm(b, face, 3), mone, ntc));
   nir_def *dz = nir_bcsel(b, nir_ieq_imm(b, face, 0), nsc, nir_bcsel(b, nir_ieq_imm(b, face, 1), sc,
                 nir_bcsel(b, nir_ieq_imm(b, face, 2), tc, nir_bcsel(b, nir_ieq_imm(b, face, 3), ntc,
                 nir_bcsel(b, nir_ieq_imm(b, face, 4), one, mone)))));
   nir_def *f2, *s2, *t2;
   cube_face(b, dx, dy, dz, &f2, &s2, &t2);
   nir_def *x2 = nir_imin(b, nir_imax(b, nir_f2i32(b, nir_ffloor(b, nir_fmul(b, s2, fn))), zero), nm1);
   nir_def *y2 = nir_imin(b, nir_imax(b, nir_f2i32(b, nir_ffloor(b, nir_fmul(b, t2, fn))), zero), nm1);
   return nir_bcsel(b, own, cube_fetch(b, lc, f, t, face, cx, cy, n, pitch, base_off),
                    cube_fetch(b, lc, f, t, f2, x2, y2, n, pitch, base_off));
}

/* For 8-bit normalized textures, average the three corner texels instead. */
static bool
cube_corner_mean(const struct fmt_desc *f)
{
   return f->id == F_RGBA8 || f->id == F_BGRA8 || f->id == F_R8 || f->id == F_RG8 || f->id == F_A8;
}

static nir_def *
cube_tap(nir_builder *b, const struct lower_ctx *lc, const struct fmt_desc *f, unsigned t, nir_def *face,
         nir_def *x, nir_def *y, nir_def *n, nir_def *pitch, nir_def *base_off)
{
   if (!cube_corner_mean(f))
      return cube_tap_x(b, lc, f, t, face, x, y, n, pitch, base_off);
   nir_def *nm1 = nir_iadd_imm(b, n, -1), *zero = nir_imm_int(b, 0);
   nir_def *inx = nir_iand(b, nir_ige_imm(b, x, 0), nir_ilt(b, x, n));
   nir_def *iny = nir_iand(b, nir_ige_imm(b, y, 0), nir_ilt(b, y, n));
   nir_def *corner = nir_iand(b, nir_inot(b, inx), nir_inot(b, iny));
   nir_def *cx = nir_imin(b, nir_imax(b, x, zero), nm1), *cy = nir_imin(b, nir_imax(b, y, zero), nm1);
   nir_def *v = cube_tap_x(b, lc, f, t, face, x, y, n, pitch, base_off);
   nir_def *m = nir_fadd(b, cube_fetch(b, lc, f, t, face, cx, cy, n, pitch, base_off),
                         nir_fadd(b, cube_tap_x(b, lc, f, t, face, x, cy, n, pitch, base_off),
                                  cube_tap_x(b, lc, f, t, face, cx, y, n, pitch, base_off)));
   return nir_bcsel(b, corner, nir_fmul_imm(b, m, 1.0 / 3.0), v);
}

/* Cube gathers and linear filtering use eight fractional bits for texel positions. */
static nir_def *
cube_snap(nir_builder *b, nir_def *u)
{
   return nir_fmul_imm(b, nir_fround_even(b, nir_fmul_imm(b, u, 256.0)), 1.0 / 256.0);
}

/* Cube texture sample at a level: nearest reads the texel the direction falls in, linear filters
 * the four around it across face edges. Address modes do not apply (as on Apple GPUs). */
static nir_def *
sample_cube(nir_builder *b, const struct lower_ctx *lc, const struct fmt_desc *f, unsigned t, nir_def *coord,
            bool linear, nir_def *lod_i, nir_def *first)
{
   nir_def *mp = mip_param(b, lc, t, lod_i);
   nir_def *n = nir_channel(b, mp, 0), *pitch = nir_channel(b, mp, 2);
   /* a cube array's cube: its six faces from image 'first' (6 * index) on */
   nir_def *base_off = layer_off(b, f, nir_channel(b, mp, 3), first, n, pitch);
   nir_def *face, *s, *tt;
   cube_face(b, nir_channel(b, coord, 0), nir_channel(b, coord, 1), nir_channel(b, coord, 2), &face, &s, &tt);
   nir_def *fn = nir_u2f32(b, n), *zero = nir_imm_int(b, 0), *nm1 = nir_iadd_imm(b, n, -1);
   nir_def *u = nir_fmul(b, s, fn), *v = nir_fmul(b, tt, fn);
   if (!linear) {
      nir_def *x = nir_imin(b, nir_imax(b, nir_f2i32(b, nir_ffloor(b, u)), zero), nm1);
      nir_def *y = nir_imin(b, nir_imax(b, nir_f2i32(b, nir_ffloor(b, v)), zero), nm1);
      return cube_fetch(b, lc, f, t, face, x, y, n, pitch, base_off);
   }
   u = cube_snap(b, nir_fadd_imm(b, u, -0.5));
   v = cube_snap(b, nir_fadd_imm(b, v, -0.5));
   nir_def *fu = nir_ffloor(b, u), *fv = nir_ffloor(b, v);
   nir_def *au = nir_fsub(b, u, fu), *av = nir_fsub(b, v, fv);
   nir_def *x0 = nir_f2i32(b, fu), *y0 = nir_f2i32(b, fv), *x1 = nir_iadd_imm(b, x0, 1), *y1 = nir_iadd_imm(b, y0, 1);
   nir_def *t00 = cube_tap(b, lc, f, t, face, x0, y0, n, pitch, base_off);
   nir_def *t10 = cube_tap(b, lc, f, t, face, x1, y0, n, pitch, base_off);
   nir_def *t01 = cube_tap(b, lc, f, t, face, x0, y1, n, pitch, base_off);
   nir_def *t11 = cube_tap(b, lc, f, t, face, x1, y1, n, pitch, base_off);
   return nir_flrp(b, nir_flrp(b, t00, t10, au), nir_flrp(b, t01, t11, au), av);
}

/* Array index of a sample: the coordinate's last component, clamped to the images there are
 * (Apple GPUs clamp; measured) */
static nir_def *
sample_layer(nir_builder *b, const struct lower_ctx *lc, const nir_tex_instr *tex, unsigned t, nir_def *coord)
{
   if (!tex->is_array)
      return NULL;
   nir_def *l = nir_channel(b, coord, tex->coord_components - 1);
   l = nir_f2i32(b, nir_fround_even(b, nir_fmax(b, l, nir_imm_float(b, 0.0f))));
   return nir_umin(b, l, nir_iadd_imm(b, tex_layers(b, lc, t, false, NULL), -1));
}

/* First image of the cube a cube-array sample reads: 6 x the array index (the coordinate's fourth
 * component, rounded and clamped to the cubes there are, as for 2D arrays); NULL for a cube */
static nir_def *
cube_first(nir_builder *b, const struct lower_ctx *lc, const nir_tex_instr *tex, unsigned t, nir_def *coord)
{
   if (!tex->is_array)
      return NULL;
   nir_def *l = nir_channel(b, coord, 3);
   l = nir_f2i32(b, nir_fround_even(b, nir_fmax(b, l, nir_imm_float(b, 0.0f))));
   nir_def *cubes = nir_umax(b, nir_udiv_imm(b, tex_layers(b, lc, t, false, NULL), 6), nir_imm_int(b, 1));
   return nir_imul_imm(b, nir_umin(b, l, nir_iadd_imm(b, cubes, -1)), 6);
}

/* gather from a cube (array): component 'comp' (or the comparison) of the four texels linear
 * filtering reads - across face edges as sample does (cube_tap) - in Apple's gather order
 * (x0, y1), (x1, y1), (x1, y0), (x0, y0) of the face the direction selects; level 0 */
static nir_def *
gather_cube(nir_builder *b, const struct lower_ctx *lc, const nir_tex_instr *tex, const struct fmt_desc *f,
            unsigned t, nir_def *coord)
{
   nir_def *mp = mip_param(b, lc, t, NULL);
   nir_def *n = nir_channel(b, mp, 0), *pitch = nir_channel(b, mp, 2);
   nir_def *base_off = layer_off(b, f, nir_channel(b, mp, 3), cube_first(b, lc, tex, t, coord), n, pitch);
   nir_def *face, *s, *tt;
   cube_face(b, nir_channel(b, coord, 0), nir_channel(b, coord, 1), nir_channel(b, coord, 2), &face, &s, &tt);
   nir_def *fn = nir_u2f32(b, n);
   nir_def *u = cube_snap(b, nir_fadd_imm(b, nir_fmul(b, s, fn), -0.5));
   nir_def *v = cube_snap(b, nir_fadd_imm(b, nir_fmul(b, tt, fn), -0.5));
   nir_def *x0 = nir_f2i32(b, nir_ffloor(b, u)), *y0 = nir_f2i32(b, nir_ffloor(b, v));
   nir_def *x1 = nir_iadd_imm(b, x0, 1), *y1 = nir_iadd_imm(b, y0, 1);
   const unsigned c = lc->cmp_ref ? 0 : tex->component;
   nir_def *g[4] = {
      nir_channel(b, cube_tap(b, lc, f, t, face, x0, y1, n, pitch, base_off), c),
      nir_channel(b, cube_tap(b, lc, f, t, face, x1, y1, n, pitch, base_off), c),
      nir_channel(b, cube_tap(b, lc, f, t, face, x1, y0, n, pitch, base_off), c),
      nir_channel(b, cube_tap(b, lc, f, t, face, x0, y0, n, pitch, base_off), c),
   };
   return nir_vec(b, g, 4);
}

/* One level of any texture type: 1D / 2D (arrays: the image of the array index), 3D, cube (array) */
static nir_def *
sample_any(nir_builder *b, const struct lower_ctx *lc, const nir_tex_instr *tex, const struct fmt_desc *f,
           unsigned t, const struct sampler_key *s, nir_def *coord, bool linear, nir_def *lod_i, nir_def *off)
{
   if (tex->sampler_dim == GLSL_SAMPLER_DIM_3D)
      return sample_3d(b, lc, f, t, s, coord, linear, lod_i, off);
   if (tex->sampler_dim == GLSL_SAMPLER_DIM_CUBE)
      return sample_cube(b, lc, f, t, coord, linear, lod_i, cube_first(b, lc, tex, t, coord));
   return sample_level(b, lc, f, t, s, coord, tex->sampler_dim == GLSL_SAMPLER_DIM_1D, linear, lod_i, off,
                       sample_layer(b, lc, tex, t, coord));
}

/* gather (2D and 2D arrays, level 0): component 'comp' (or the comparison) of the four texels
 * bilinear filtering would use, in the order (x0, y1), (x1, y1), (x1, y0), (x0, y0) (Apple GPUs,
 * measured) */
static nir_def *
gather_2d(nir_builder *b, const struct lower_ctx *lc, const nir_tex_instr *tex, const struct fmt_desc *f,
          unsigned t, const struct sampler_key *s, nir_def *coord, nir_def *off)
{
   nir_def *mp = mip_param(b, lc, t, NULL);
   nir_def *w = nir_channel(b, mp, 0), *h = nir_channel(b, mp, 1), *pitch = nir_channel(b, mp, 2);
   nir_def *base_off = layer_off(b, f, nir_channel(b, mp, 3), sample_layer(b, lc, tex, t, coord), h, pitch);
   nir_def *u = nir_channel(b, coord, 0), *v = nir_channel(b, coord, 1);
   if (s->normalized) {
      u = nir_fmul(b, u, nir_u2f32(b, w));
      v = nir_fmul(b, v, nir_u2f32(b, h));
   }
   if (off) {
      u = nir_fadd(b, u, nir_i2f32(b, nir_channel(b, off, 0)));
      v = nir_fadd(b, v, nir_i2f32(b, nir_channel(b, off, 1)));
   }
   u = nir_fmin(b, nir_fmax(b, nir_fadd_imm(b, u, -0.5), nir_imm_float(b, -1e7f)), nir_imm_float(b, 1e7f));
   v = nir_fmin(b, nir_fmax(b, nir_fadd_imm(b, v, -0.5), nir_imm_float(b, -1e7f)), nir_imm_float(b, 1e7f));
   nir_def *x0 = nir_f2i32(b, nir_ffloor(b, u)), *y0 = nir_f2i32(b, nir_ffloor(b, v));
   nir_def *x1 = nir_iadd_imm(b, x0, 1), *y1 = nir_iadd_imm(b, y0, 1);
   const unsigned c = lc->cmp_ref ? 0 : tex->component;
   nir_def *g[4] = {
      nir_channel(b, texel_at(b, lc, f, t, s, x0, y1, w, h, pitch, base_off), c),
      nir_channel(b, texel_at(b, lc, f, t, s, x1, y1, w, h, pitch, base_off), c),
      nir_channel(b, texel_at(b, lc, f, t, s, x1, y0, w, h, pitch, base_off), c),
      nir_channel(b, texel_at(b, lc, f, t, s, x0, y0, w, h, pitch, base_off), c),
   };
   return nir_vec(b, g, 4);
}

static void
store_texel_at(nir_builder *b, const struct fmt_desc *f, nir_def *idx, nir_def *addr, nir_def *val)
{
   if (f->srgb) {
      nir_def *rgb = nir_format_linear_to_srgb(b, nir_fsat(b, nir_trim_vector(b, val, 3)));
      val = nir_vec4(b, nir_channel(b, rgb, 0), nir_channel(b, rgb, 1), nir_channel(b, rgb, 2), nir_channel(b, val, 3));
   }
   nir_def *c[4] = { nir_channel(b, val, 0), nir_channel(b, val, 1), nir_channel(b, val, 2), nir_channel(b, val, 3) };
   switch (f->id) {
   case F_RGBA8:
      nir_store_ssbo(b, nir_pack_unorm_4x8(b, val), idx, addr, .align_mul = 4, .write_mask = 1);
      break;
   case F_BGRA8:
      nir_store_ssbo(b, nir_pack_unorm_4x8(b, nir_vec4(b, c[2], c[1], c[0], c[3])), idx, addr, .align_mul = 4,
                     .write_mask = 1);
      break;
   case F_RGBA16F:
      nir_store_ssbo(b, nir_vec2(b, nir_pack_half_2x16_split(b, c[0], c[1]), nir_pack_half_2x16_split(b, c[2], c[3])),
                     idx, addr, .align_mul = 8, .write_mask = 3);
      break;
   case F_RG16F:
      nir_store_ssbo(b, nir_pack_half_2x16_split(b, c[0], c[1]), idx, addr, .align_mul = 4, .write_mask = 1);
      break;
   case F_R16F:
      nir_store_ssbo(b, nir_u2u16(b, nir_pack_half_2x16_split(b, c[0], nir_imm_float(b, 0))), idx, addr,
                     .align_mul = 2, .write_mask = 1);
      break;
   case F_RGBA32F:
      nir_store_ssbo(b, val, idx, addr, .align_mul = 16, .write_mask = 0xf);
      break;
   case F_RG32F:
      nir_store_ssbo(b, nir_vec2(b, c[0], c[1]), idx, addr, .align_mul = 8, .write_mask = 3);
      break;
   case F_RGB10A2UI: {
      nir_def *word = nir_ishl_imm(b, nir_umin_imm(b, c[3], 3), 30);
      for (unsigned i = 0; i < 3; i++)
         word = nir_ior(b, word, nir_ishl_imm(b, nir_umin_imm(b, c[i], 1023), 10 * i));
      nir_store_ssbo(b, word, idx, addr, .align_mul = 4, .write_mask = 1);
      break;
   }
   case F_RG16UI: {
      nir_def *rg = nir_ior(b, nir_umin(b, c[0], nir_imm_int(b, 65535)),
                            nir_ishl_imm(b, nir_umin(b, c[1], nir_imm_int(b, 65535)), 16));
      nir_store_ssbo(b, rg, idx, addr, .align_mul = 4, .write_mask = 1);
      break;
   }
   case F_R32F:
   case F_R32UI:   /* the value's bits as they are (write(uint4) to an integer texture) */
      nir_store_ssbo(b, c[0], idx, addr, .align_mul = 4, .write_mask = 1);
      break;
   case F_INT: {   /* values outside the format's range take its nearest value */
      nir_def *wd[4] = { NULL, NULL, NULL, NULL };
      for (unsigned i = 0; i < f->nc; i++) {
         nir_def *q = c[i];
         if (f->bits < 32) {
            const int hi = f->sgn ? (1 << (f->bits - 1)) - 1 : (1 << f->bits) - 1;
            q = f->sgn ? nir_iand_imm(b, nir_imin(b, nir_imax(b, q, nir_imm_int(b, -hi - 1)), nir_imm_int(b, hi)),
                                      (1u << f->bits) - 1)
                       : nir_umin(b, q, nir_imm_int(b, hi));
            q = nir_ishl_imm(b, q, i * f->bits % 32);
         }
         nir_def **d = &wd[i * f->bits / 32];
         *d = *d ? nir_ior(b, *d, q) : q;
      }
      const unsigned n = f->bpp <= 4 ? 1 : f->bpp / 4;
      nir_def *v = nir_vec(b, wd, n);
      nir_store_ssbo(b, f->bpp == 1 ? nir_u2u8(b, v) : f->bpp == 2 ? nir_u2u16(b, v) : v, idx, addr,
                     .align_mul = f->bpp, .write_mask = (1u << n) - 1);
      break;
   }
   case F_R8:
   case F_A8:
      nir_store_ssbo(b, nir_u2u8(b, nir_pack_unorm_4x8(b, nir_vec4(b, f->id == F_A8 ? c[3] : c[0], c[1], c[2], c[3]))),
                     idx, addr, .align_mul = 1, .write_mask = 1);
      break;
   case F_RG8:
      nir_store_ssbo(b, nir_u2u16(b, nir_pack_unorm_4x8(b, val)), idx, addr, .align_mul = 2, .write_mask = 1);
      break;
   case F_RGBA16UN:
      nir_store_ssbo(b, nir_vec2(b, nir_pack_unorm_2x16(b, nir_vec2(b, c[0], c[1])),
                                 nir_pack_unorm_2x16(b, nir_vec2(b, c[2], c[3]))),
                     idx, addr, .align_mul = 8, .write_mask = 3);
      break;
   case F_RG16UN:
      nir_store_ssbo(b, nir_pack_unorm_2x16(b, nir_vec2(b, c[0], c[1])), idx, addr, .align_mul = 4, .write_mask = 1);
      break;
   case F_R16UN:
      nir_store_ssbo(b, nir_u2u16(b, nir_pack_unorm_2x16(b, nir_vec2(b, c[0], c[0]))), idx, addr, .align_mul = 2,
                     .write_mask = 1);
      break;
   case F_RGB10A2: {
      if (f->mtl == 94)
         val = nir_vec4(b, c[2], c[1], c[0], c[3]);
      nir_def *s = nir_fsat(b, val);
      nir_def *q[4];
      for (unsigned i = 0; i < 4; i++)
         q[i] = nir_f2u32(b, nir_fround_even(b, nir_fmul_imm(b, nir_channel(b, s, i), i < 3 ? 1023.0 : 3.0)));
      nir_def *wv = nir_ior(b, nir_ior(b, q[0], nir_ishl_imm(b, q[1], 10)),
                            nir_ior(b, nir_ishl_imm(b, q[2], 20), nir_ishl_imm(b, q[3], 30)));
      nir_store_ssbo(b, wv, idx, addr, .align_mul = 4, .write_mask = 1);
      break;
   }
   case F_SNORM: {
      nir_def *wd[2] = { NULL, NULL };
      const int max = (1 << (f->bits - 1)) - 1;
      for (unsigned i = 0; i < f->nc; i++) {
         nir_def *q = nir_fmin(b, nir_fmax(b, c[i], nir_imm_float(b, -1.0f)), nir_imm_float(b, 1.0f));
         q = nir_iand_imm(b, nir_f2i32(b, nir_fround_even(b, nir_fmul_imm(b, q, max))), (1u << f->bits) - 1);
         q = nir_ishl_imm(b, q, i * f->bits % 32);
         nir_def **d = &wd[i * f->bits / 32];
         *d = *d ? nir_ior(b, *d, q) : q;
      }
      nir_def *v = nir_vec(b, wd, f->bpp == 8 ? 2 : 1);
      nir_store_ssbo(b, f->bpp == 1 ? nir_u2u8(b, v) : f->bpp == 2 ? nir_u2u16(b, v) : v, idx, addr,
                     .align_mul = f->bpp, .write_mask = f->bpp == 8 ? 3 : 1);
      break;
   }
   case F_PACKED16: {
      nir_def *v = nir_imm_int(b, 0);
      for (unsigned i = 0; i < 4; i++) {
         const uint8_t *at = packed16_bits(f)[i];
         nir_def *q = nir_f2u32(b, nir_fround_even(b, nir_fmul_imm(b, nir_fsat(b, c[i]), (1 << at[1]) - 1)));
         v = nir_ior(b, v, nir_ishl_imm(b, q, at[0]));
      }
      nir_store_ssbo(b, nir_u2u16(b, v), idx, addr, .align_mul = 2, .write_mask = 1);
      break;
   }
   case F_RGB9E5:
      nir_store_ssbo(b, nir_format_pack_r9g9b9e5(b, val), idx, addr, .align_mul = 4, .write_mask = 1);
      break;
   case F_D32F:
      nir_store_ssbo(b, c[0], idx, addr, .align_mul = 4, .write_mask = 1);
      break;
   case F_D16:
      nir_store_ssbo(b, nir_u2u16(b, nir_pack_unorm_2x16(b, nir_vec2(b, c[0], c[0]))), idx, addr, .align_mul = 2,
                     .write_mask = 1);
      break;
   case F_RG11B10F:
      nir_store_ssbo(b, nir_format_pack_11f11f10f(b, val), idx, addr, .align_mul = 4, .write_mask = 1);
      break;
   default:
      break;
   }
}

static void
store_texel(nir_builder *b, const struct lower_ctx *lc, const struct fmt_desc *f, unsigned t,
            nir_def *x, nir_def *y, nir_def *lod, nir_def *val, nir_def *layer, bool is_3d)
{
   nir_def *pr = mip_param(b, lc, t, lod);
   nir_def *in = nir_iand(b, nir_ult(b, x, nir_channel(b, pr, 0)), nir_ult(b, y, nir_channel(b, pr, 1)));
   if (layer)
      in = nir_iand(b, in, nir_ult(b, layer, tex_layers(b, lc, t, is_3d, lod)));
   nir_push_if(b, in);
   nir_def *addr = nir_iadd(b, nir_imul(b, y, nir_channel(b, pr, 2)), nir_imul_imm(b, x, f->bpp));
   nir_def *base_off = layer_off(b, f, nir_channel(b, pr, 3), layer, nir_channel(b, pr, 1), nir_channel(b, pr, 2));
   if (!def_is_const_zero(base_off))
      addr = nir_iadd(b, base_off, addr);
   nir_def *idx = nir_imm_int(b, MFCS_TEX_SSBO_BASE + (int)t);
   store_texel_at(b, f, idx, addr, val);
   nir_pop_if(b, NULL);
}

static const struct sampler_key *
smp_key(struct lower_ctx *lc, unsigned s)
{
   unsigned k = s < MFCS_MAX_SAMPLERS ? s
              : (s >= MF_AIR_INLINE_SAMPLER_BASE && s < MF_AIR_INLINE_SAMPLER_BASE + MF_AIR_MAX_INLINE_SAMPLERS)
                 ? MFCS_MAX_SAMPLERS + (s - MF_AIR_INLINE_SAMPLER_BASE) : ~0u;
   if (k == ~0u || !lc->smp[k].used)
      return NULL;
   return &lc->smp[k];
}

static nir_def *
tex_levels(nir_builder *b, const struct lower_ctx *lc, unsigned slot)
{
   if (!lc->ubo)
      return nir_iadd_imm(b, nir_channel(b, param(b, PARAM_TEX + 16 * (lc->tex_param_base + slot), 4), 3), 1);
   return lc->mip_used && slot < MFCS_MAX_TEXTURES
             ? nir_iadd_imm(b, param(b, rp_mip_slot(lc, slot) + 15 * 16, 1), 1) : nir_imm_int(b, 1);
}

/* The implicit LOD of a fragment function's sample: log2 of the larger footprint (texels per
 * pixel along x or y; cubes: on the face the direction selects) */
static nir_def *
implicit_lod(nir_builder *b, const struct lower_ctx *lc, const nir_tex_instr *tex, unsigned t,
             const struct sampler_key *s, nir_def *coord, bool is_1d)
{
   nir_def *size = nir_u2f32(b, param(b, PARAM_TEX + 16 * (lc->tex_param_base + t), 2));
   nir_def *uv, *scale;
   if (tex->sampler_dim == GLSL_SAMPLER_DIM_CUBE) {
      nir_def *face, *fs, *ft;
      cube_face(b, nir_channel(b, coord, 0), nir_channel(b, coord, 1), nir_channel(b, coord, 2), &face, &fs, &ft);
      uv = nir_vec2(b, fs, ft);
      scale = size;
   } else if (tex->sampler_dim == GLSL_SAMPLER_DIM_3D) {
      uv = nir_trim_vector(b, coord, 3);
      nir_def *dd = nir_u2f32(b, tex_layers(b, lc, t, true, NULL));
      scale = s->normalized ? nir_vec3(b, nir_channel(b, size, 0), nir_channel(b, size, 1), dd)
                            : nir_imm_vec3(b, 1.0f, 1.0f, 1.0f);
   } else {
      uv = is_1d ? nir_channel(b, coord, 0) : nir_trim_vector(b, coord, 2);
      scale = s->normalized ? (is_1d ? nir_channel(b, size, 0) : size) : nir_imm_floatN_t(b, 1.0, 32);
   }
   nir_def *dx = nir_fmul(b, nir_ddx(b, uv), scale), *dy = nir_fmul(b, nir_ddy(b, uv), scale);
   nir_def *rho2 = nir_fmax(b, nir_fdot(b, dx, dx), nir_fdot(b, dy, dy));
   return nir_fmul_imm(b, nir_flog2(b, rho2), 0.5);
}

/* level l0 (NULL: 0), or l0 and l1 mixed by frac (linear mip filter) */
static nir_def *
sample_levels(nir_builder *b, const struct lower_ctx *lc, const nir_tex_instr *tex, const struct fmt_desc *f,
              unsigned t, const struct sampler_key *s, nir_def *coord, bool linear, nir_def *l0, nir_def *l1,
              nir_def *frac, nir_def *off)
{
   nir_def *c0 = sample_any(b, lc, tex, f, t, s, coord, linear, l0, off);
   return l1 ? nir_flrp(b, c0, sample_any(b, lc, tex, f, t, s, coord, linear, l1, off), frac) : c0;
}

/* Apply the shader minimum before the sampler clamps. The maximum wins if the bounds cross.
 * For nearest mip filtering, exact half-level ties select the lower level. */
static nir_def *
sample_filtered(nir_builder *b, const struct lower_ctx *lc, const nir_tex_instr *tex, const struct fmt_desc *f,
                unsigned t, const struct sampler_key *s, nir_def *coord, bool is_1d)
{
   const int oi = nir_tex_instr_src_index(tex, nir_tex_src_offset);
   nir_def *off = oi >= 0 ? tex->src[oi].src.ssa : NULL;
   const int li = nir_tex_instr_src_index(tex, nir_tex_src_lod);
   const int bi = nir_tex_instr_src_index(tex, nir_tex_src_bias);
   const int mi = nir_tex_instr_src_index(tex, nir_tex_src_min_lod);
   nir_def *lod = NULL;   /* NULL: LOD 0 */
   if (tex->op == nir_texop_txl && li >= 0)
      lod = tex->src[li].src.ssa;
   else if (b->shader->info.stage == MESA_SHADER_FRAGMENT && (tex->op == nir_texop_tex || tex->op == nir_texop_txb))
      lod = implicit_lod(b, lc, tex, t, s, coord, is_1d);
   if (tex->op == nir_texop_txb && bi >= 0)
      lod = lod ? nir_fadd(b, lod, tex->src[bi].src.ssa) : tex->src[bi].src.ssa;
   if (mi >= 0)
      lod = nir_fmax(b, lod ? lod : nir_imm_float(b, 0.0f), tex->src[mi].src.ssa);
   const float lmin = smp_lod_min_f(s), lmax = smp_lod_max_f(s);
   nir_def *lc_ = lod ? nir_fmin(b, nir_fmax(b, lod, nir_imm_float(b, lmin)), nir_imm_float(b, lmax))
                      : nir_imm_float(b, lmin);
   const bool const_lod = !lod;
   nir_def *l0 = NULL, *l1 = NULL, *frac = NULL;
   if (s->mip == 1) {
      if (!const_lod || lmin >= 0.5f)
         l0 = nir_f2u32(b, nir_fmax(b, nir_fceil(b, nir_fadd_imm(b, lc_, -0.5)), nir_imm_float(b, 0.0f)));
   } else if (s->mip == 2) {
      if (!const_lod || lmin > 0.0f) {
         nir_def *fl = nir_ffloor(b, lc_);
         l0 = nir_f2u32(b, fl);
         l1 = nir_iadd_imm(b, l0, 1);
         frac = nir_fsub(b, lc_, fl);
         /* Quantize explicit mip blends to 1/64. Derivative-based LODs use the full fraction. */
         if (tex->op == nir_texop_txl)
            frac = nir_fmul_imm(b, nir_ffloor(b, nir_fmul_imm(b, frac, 64.0)), 1.0 / 64.0);
      }
   }
   if (s->min_linear == s->mag_linear)
      return sample_levels(b, lc, tex, f, t, s, coord, s->mag_linear, l0, l1, frac, off);
   if (const_lod)
      return sample_levels(b, lc, tex, f, t, s, coord, lmin > 0.0f ? s->min_linear : s->mag_linear, l0, l1, frac, off);
   return nir_bcsel(b, nir_flt(b, nir_imm_float(b, 0.0f), lc_),
                    sample_levels(b, lc, tex, f, t, s, coord, s->min_linear, l0, l1, frac, off),
                    sample_levels(b, lc, tex, f, t, s, coord, s->mag_linear, l0, l1, frac, off));
}

/* TMU texture type for a format: mf_format, channel swizzle (V3D values),
 * 32-bit return (no filtering of 32-bit floats on V3D). 0 = memory path. */
static int
tmu_format(const struct fmt_desc *f, enum mf_format *mf, uint8_t sw[4], bool *is32)
{
   enum { Z = 0, O = 1, R = 2, G = 3, B = 4, A = 5 };
   const uint8_t rgba[4] = { R, G, B, A }, rg[4] = { R, G, Z, O }, r[4] = { R, Z, Z, O }, a8[4] = { Z, Z, Z, R },
                 rgb[4] = { R, G, B, O };
   const uint8_t *s = rgba;
   *is32 = false;
   switch (f->id) {
   case F_ASTC:     *mf = astc_format(f); break;
   case F_ETC:
      *mf = MF_FORMAT_ETC2_RGB8 + f->nc;
      s = f->nc < 2 ? rgb : f->nc < 6 ? rgba : f->nc < 8 ? r : rg;
      break;
   case F_RGBA8:    *mf = f->srgb ? MF_FORMAT_RGBA8_SRGB : MF_FORMAT_RGBA8_UNORM; break;
   case F_BGRA8:    *mf = f->srgb ? MF_FORMAT_BGRA8_SRGB : MF_FORMAT_BGRA8_UNORM; break;
   case F_R8:       if (f->srgb) return 0; *mf = MF_FORMAT_R8_UNORM; s = r; break;
   case F_A8:       *mf = MF_FORMAT_R8_UNORM; s = a8; break;
   case F_RG8:      if (f->srgb) return 0; *mf = MF_FORMAT_RG8_UNORM; s = rg; break;
   case F_RGBA16F:  *mf = MF_FORMAT_RGBA16F; break;
   case F_RG16F:    *mf = MF_FORMAT_RG16F; s = rg; break;
   case F_R16F:     *mf = MF_FORMAT_R16F; s = r; break;
   case F_RGB10A2:  *mf = f->mtl == 94 ? MF_FORMAT_BGR10A2_UNORM : MF_FORMAT_RGB10A2_UNORM; break;
   case F_RG11B10F: *mf = MF_FORMAT_RG11B10F; s = rgb; break;
   case F_RGB9E5:   *mf = MF_FORMAT_RGB9E5; s = rgb; break;
   case F_PACKED16:
      *mf = f->mtl == 40 ? MF_FORMAT_RGB565 : f->mtl == 41 ? MF_FORMAT_RGB5A1
          : f->mtl == 42 ? MF_FORMAT_RGBA4 : MF_FORMAT_BGR5A1;
      s = f->mtl == 40 ? rgb : rgba;
      break;
   case F_BC:
      if (f->nc > 3)
         return 0;
      *mf = MF_FORMAT_BC1 + (f->nc - 1) * 2 + f->srgb;
      break;
   case F_SNORM:
      if (f->bits != 8)
         return 0;
      *mf = f->nc == 1 ? MF_FORMAT_R8_SNORM : f->nc == 2 ? MF_FORMAT_RG8_SNORM : MF_FORMAT_RGBA8_SNORM;
      s = f->nc == 1 ? r : f->nc == 2 ? rg : rgba;
      break;
   case F_RGBA32F:  *mf = MF_FORMAT_RGBA32F; *is32 = true; break;
   case F_RG32F:    *mf = MF_FORMAT_RG32F; *is32 = true; s = rg; break;
   case F_R32F:     *mf = MF_FORMAT_R32F; *is32 = true; s = r; break;
   default:         return 0;
   }
   memcpy(sw, s, 4);
   return 1;
}

/* A texture's MTLTextureSwizzleChannels (mfcs_texture.swizzle) as the variant keys hold it:
 * 0 for none (0 or the identity), 0xffffffff for an invalid one (a channel value above 5). */
/* Is a texture of type 'kind' (MFCS_TEX_*) what a function argument of type 'dim' (MF_AIR_TEX_*)
 * takes? Metal requires the types to match; anything else is refused, not read as something else. */
static bool
tex_kind_ok(uint8_t dim, const struct mfcs_texture *tex, const char **want)
{
   static const char *names[] = { "2D", "1D", "1D array", "2D array", "3D", "cube", "2D multisample", "cube array" };
   uint8_t k;
   switch (dim) {
   case MF_AIR_TEX_2D_MS: case MF_AIR_TEX_2D_MS_DEPTH: k = MFCS_TEX_2D_MS; break;
   case MF_AIR_TEX_1D: k = MFCS_TEX_1D; break;
   case MF_AIR_TEX_1D_ARRAY: k = MFCS_TEX_1D_ARRAY; break;
   case MF_AIR_TEX_2D_ARRAY: case MF_AIR_TEX_2D_ARRAY_DEPTH: k = MFCS_TEX_2D_ARRAY; break;
   case MF_AIR_TEX_3D: k = MFCS_TEX_3D; break;
   case MF_AIR_TEX_CUBE: case MF_AIR_TEX_CUBE_DEPTH: k = MFCS_TEX_CUBE; break;
   case MF_AIR_TEX_CUBE_ARRAY: case MF_AIR_TEX_CUBE_ARRAY_DEPTH: k = MFCS_TEX_CUBE_ARRAY; break;
   default: k = MFCS_TEX_2D; break;
   }
   *want = names[k];
   /* OpenCL's 1D images are 2D textures one row high */
   if (tex->height == 1 && ((k == MFCS_TEX_1D && tex->kind == MFCS_TEX_2D) ||
                            (k == MFCS_TEX_1D_ARRAY && tex->kind == MFCS_TEX_2D_ARRAY)))
      return true;
   return tex->kind == k;
}

static const char *
tex_kind_name(uint8_t kind)
{
   static const char *names[] = { "2D", "1D", "1D array", "2D array", "3D", "cube", "2D multisample", "cube array" };
   return kind < 8 ? names[kind] : "unknown";
}

static uint32_t
swz_norm(uint32_t s)
{
   if (!s || s == MFCS_SWIZZLE_IDENTITY)
      return 0;
   for (int c = 0; c < 4; c++)
      if (((s >> (8 * c)) & 0xffu) > 5u)
         return 0xffffffffu;
   return s;
}

/* The TMU texture state's channel selects (V3D values, which are MTLTextureSwizzle's: 0 zero,
 * 1 one, 2..5 the format's red..alpha) with a texture swizzle 'app' (swz_norm) on top: channel c
 * returns the constant or the format channel the texture's swizzle names - what Metal returns. */
static void
swz_compose(uint8_t sw[4], uint32_t app)
{
   if (!app)
      return;
   uint8_t f[4];
   memcpy(f, sw, 4);
   for (int c = 0; c < 4; c++) {
      const uint8_t s = (uint8_t)(app >> (8 * c));
      sw[c] = s < 2 ? s : f[s - 2];
   }
}

/* The same on a memory-path result (vec4 float of the format's red..alpha). */
static nir_def *
swz_apply(nir_builder *b, nir_def *res, uint32_t app, bool integer)
{
   if (!app || res->bit_size != 32)
      return res;
   nir_def *c[4];
   const unsigned n = res->num_components < 4 ? res->num_components : 4;
   for (unsigned i = 0; i < n; i++) {
      const unsigned s = (app >> (8 * i)) & 0xffu;
      c[i] = s == 0 ? nir_imm_int(b, 0) : s == 1 ? (integer ? nir_imm_int(b, 1) : nir_imm_float(b, 1.0f))
           : s - 2 < res->num_components ? nir_channel(b, res, s - 2)
           : nir_imm_float(b, s == 5 ? 1.0f : 0.0f);
   }
   return nir_vec(b, c, n);
}

/* The opposite, for a value a kernel writes: channel c goes to the format channel the swizzle names.
 * A format channel that no swizzle channel names takes its own channel of the value. */
static nir_def *
swz_store(nir_builder *b, nir_def *val, uint32_t app)
{
   if (!app)
      return val;
   nir_def *c[4] = { NULL };
   for (unsigned i = 0; i < 4 && i < val->num_components; i++) {
      const unsigned s = (app >> (8 * i)) & 0xffu;
      if (s >= 2 && !c[s - 2])
         c[s - 2] = nir_channel(b, val, i);
   }
   for (unsigned i = 0; i < 4; i++)
      if (!c[i])
         c[i] = nir_channel(b, val, i);
   return nir_vec(b, c, 4);
}

static const struct sampler_key *smp_key(struct lower_ctx *lc, unsigned s);

/* V3D truncates linear filter weights to eight fractional bits. Bias by half a step
 * at the sampled level to round to nearest. Nearest sampling must keep exact texel edges. */
/* Clamp before rounding explicit LODs down to a multiple of 1/64. */
static void
tmu_quantise_lod(nir_builder *b, nir_tex_instr *t, const struct sampler_key *s)
{
   const int li = t->op == nir_texop_txl ? nir_tex_instr_src_index(t, nir_tex_src_lod) : -1;
   if (li < 0 || s->mip != 2)
      return;
   b->cursor = nir_before_instr(&t->instr);
   nir_def *lod = t->src[li].src.ssa;
   lod = nir_fmax(b, lod, nir_imm_float(b, smp_lod_min_f(s)));
   lod = nir_fmin(b, lod, nir_imm_float(b, smp_lod_max_f(s)));
   lod = nir_fmul_imm(b, nir_ffloor(b, nir_fmul_imm(b, lod, 64.0)), 1.0 / 64.0);
   nir_src_rewrite(&t->src[li].src, lod);
}

static void
tmu_round_subtexel(nir_builder *b, nir_tex_instr *t, const struct sampler_key *s)
{
   const int ci = nir_tex_instr_src_index(t, nir_tex_src_coord);
   if (ci < 0)
      return;
   nir_def *coord = t->src[ci].src.ssa;
   if (coord->num_components < 2 || coord->bit_size != 32)
      return;
   nir_def *bias;
   if (t->sampler_dim == GLSL_SAMPLER_DIM_RECT) {
      bias = nir_imm_float(b, 1.0f / 512.0f);
   } else {
      nir_def *size = nir_get_texture_size(b, t);   /* ivec2, the base level */
      b->cursor = nir_before_instr(&t->instr);
      const int li = t->op == nir_texop_txl ? nir_tex_instr_src_index(t, nir_tex_src_lod) : -1;
      if (li < 0 && s->mip) {
         /* When the sampler clamps force one mip level, round in texels of that level. */
         const float lmin = fmaxf(smp_lod_min_f(s), 0.0f), lmax = fmaxf(smp_lod_max_f(s), 0.0f);
         int lv0, lv1;
         if (s->mip == 1) {
            lv0 = (int)fmaxf(ceilf(fminf(lmin, lmax) - 0.5f), 0.0f);
            lv1 = (int)fmaxf(ceilf(lmax - 0.5f), 0.0f);
         } else {
            /* one level only for an LOD pinned to a whole number: any fraction blends in the next */
            lv0 = (int)floorf(fminf(lmin, lmax));
            lv1 = fminf(lmin, lmax) == lmax && lmax == floorf(lmax) ? lv0 : -1;
         }
         if (lv0 == lv1 && lv0 > 0)
            size = nir_imax(b, nir_ishr_imm(b, size, lv0 < 15 ? lv0 : 15), nir_imm_int(b, 1));
      }
      if (li >= 0 && s->mip) {
         /* Use the clamped level for nearest sampling and the finer level for a linear blend. */
         nir_def *lod = t->src[li].src.ssa;
         lod = nir_fmax(b, lod, nir_imm_float(b, smp_lod_min_f(s)));
         lod = nir_fmin(b, lod, nir_imm_float(b, smp_lod_max_f(s)));
         lod = nir_fmax(b, lod, nir_imm_float(b, 0.0f));
         if (s->mip == 1)
            lod = nir_fadd_imm(b, lod, 0.5);
         nir_def *lv = nir_imin(b, nir_f2i32(b, nir_ffloor(b, lod)), nir_imm_int(b, 15));
         size = nir_imax(b, nir_ishr(b, size, lv), nir_imm_int(b, 1));
      }
      bias = nir_frcp(b, nir_fmul_imm(b, nir_i2f32(b, nir_trim_vector(b, size, 2)), 512.0));
   }
   nir_def *xy = nir_fadd(b, nir_trim_vector(b, coord, 2), bias);
   nir_def *c[4];
   for (unsigned i = 0; i < coord->num_components; i++)
      c[i] = i < 2 ? nir_channel(b, xy, i) : nir_channel(b, coord, i);
   nir_src_rewrite(&t->src[ci].src, nir_vec(b, c, coord->num_components));
}

/* Hand a texture read to the TMU: assign the combined unit, scale pixel
 * coordinates of unnormalised samplers. false = use the memory path. */
static bool
rp_tmu_try(nir_builder *b, struct lower_ctx *lc, nir_tex_instr *t, const struct fmt_desc *f, unsigned slot)
{
   if (lc->tmu_forbidden_mask & (1u << slot))
      return false;
   enum mf_format mf;
   uint8_t sw[4];
   bool is32;
   if (!tmu_format(f, &mf, sw, &is32))
      return false;
   if (t->is_array || t->is_shadow || t->sampler_dim != GLSL_SAMPLER_DIM_2D || t->dest_type != nir_type_float32)
      return false;
   const bool sampled = t->op == nir_texop_tex || t->op == nir_texop_txb || t->op == nir_texop_txl ||
                        t->op == nir_texop_txd;
   if (!sampled && t->op != nir_texop_txf)
      return false;
   if (nir_tex_instr_src_index(t, nir_tex_src_offset) >= 0)
      return false;
   /* min_lod_clamp: the TMU's minimum LOD is sampler state, this one is per sample - the memory
    * path applies it */
   if (nir_tex_instr_src_index(t, nir_tex_src_min_lod) >= 0)
      return false;
   unsigned skey = 0xff;
   const struct sampler_key *s = NULL;
   if (sampled) {
      s = smp_key(lc, t->sampler_index);
      if (!s)
         return false;
      if (is32 && (s->min_linear || s->mag_linear))
         return false;
      skey = (unsigned)(s - lc->smp);
   }
   unsigned u;
   for (u = 0; u < *lc->nunits; u++)
      if (lc->units[u].tex == slot && lc->units[u].smp == skey)
         break;
   const unsigned max_u = lc->max_units ? lc->max_units : MF_MAX_DRAW_TEXTURES;
   if (u == *lc->nunits) {
      if (u >= max_u)
         return false;
      lc->units[u].tex = (uint8_t)slot;
      lc->units[u].smp = (uint8_t)skey;
      (*lc->nunits)++;
   }
   if (lc->fetches)
      record_fetch(lc->fetches, slot, fetches_base_level(t));
   if (is32)
      *lc->tex32 |= 1u << u;
   if (sampled && !s->normalized) {
      /* Pixel coordinates go to the TMU as they are: a RECT lookup, for which Mesa's V3D
       * compiler sets "unnormalized coordinates" in TMU config parameter 1. Dividing them by
       * the size instead (as before) made coordinate / size * size land just below integer
       * coordinates: nearest picked the texel before a texel boundary and linear lost the exact
       * 0.5 weights there, where Apple GPUs (M5 Max, r2/host/mps_integral_oracle) are exact -
       * MPS samples its integral images at integer pixel coordinates. */
      const int ci = nir_tex_instr_src_index(t, nir_tex_src_coord);
      nir_def *coord = t->src[ci].src.ssa;
      if (coord->num_components > 2)
         nir_src_rewrite(&t->src[ci].src, nir_trim_vector(b, coord, 2));
      t->sampler_dim = GLSL_SAMPLER_DIM_RECT;
      t->coord_components = 2;
   }
   if (b->shader->info.stage == MESA_SHADER_COMPUTE && t->op == nir_texop_tex) {
      nir_tex_instr_add_src(t, nir_tex_src_lod, nir_imm_float(b, 0.0f));
      t->op = nir_texop_txl;
   }
   t->texture_index = u;
   t->sampler_index = u;
   if (t->op == nir_texop_txf)
      t->backend_flags = u;
   if (sampled)
      tmu_quantise_lod(b, t, s);
   if (sampled && s->min_linear && s->mag_linear)
      tmu_round_subtexel(b, t, s);
   return true;
}

static bool
lower_instr(nir_builder *b, nir_instr *instr, void *data)
{
   struct lower_ctx *lc = data;
   if (instr->type == nir_instr_type_tex) {
      nir_tex_instr *t = nir_instr_as_tex(instr);
      const unsigned slot = t->texture_index;
      const struct fmt_desc *f = slot_fmt(lc, slot);
      b->cursor = nir_before_instr(instr);
      if (lc->units && f && rp_tmu_try(b, lc, t, f, slot))
         return true;
      nir_def *res = NULL;
      const bool is_1d = t->sampler_dim == GLSL_SAMPLER_DIM_1D;
      const bool is_3d = t->sampler_dim == GLSL_SAMPLER_DIM_3D, is_cube = t->sampler_dim == GLSL_SAMPLER_DIM_CUBE;
      const bool sampled = t->op == nir_texop_tex || t->op == nir_texop_txb || t->op == nir_texop_txl ||
                           t->op == nir_texop_txd;
      if (t->op == nir_texop_txs) {
         const int li = nir_tex_instr_src_index(t, nir_tex_src_lod);
         nir_def *lod = li >= 0 ? t->src[li].src.ssa : NULL;
         nir_def *size = mip_param(b, lc, slot, lod);
         /* width, height (not 1D), then the depth of a 3D texture at that level or the array
          * length (cubes: 6 images per cube) */
         nir_def *c[3];
         unsigned n = 0;
         c[n++] = nir_channel(b, size, 0);
         if (!is_1d)
            c[n++] = nir_channel(b, size, 1);
         if (is_3d || t->is_array) {
            nir_def *ly = tex_layers(b, lc, slot, is_3d, lod);
            c[n++] = is_cube ? nir_udiv_imm(b, ly, 6) : ly;
         }
         while (n < t->def.num_components && n < 3)
            c[n++] = nir_imm_int(b, 0);
         res = t->def.num_components == 1 ? c[0] : nir_vec(b, c, t->def.num_components < 3 ? t->def.num_components : 3);
      } else if (t->op == nir_texop_query_levels) {
         res = tex_levels(b, lc, slot);
      } else if (t->op == nir_texop_lod) {
         /* clamped to the sampler's range and the texture's levels, and as computed; kernels have no derivatives */
         const struct sampler_key *s = smp_key(lc, t->sampler_index);
         const int ci = nir_tex_instr_src_index(t, nir_tex_src_coord);
         if (!s) {
            snprintf(lc->err, lc->err_size, "sampler %u: no sampler bound", t->sampler_index);
            lc->failed = true;
            return false;
         }
         nir_def *lod = b->shader->info.stage == MESA_SHADER_FRAGMENT
                           ? implicit_lod(b, lc, t, slot, s, t->src[ci].src.ssa, is_1d) : nir_imm_float(b, 0.0f);
         nir_def *in = nir_fmin(b, nir_fmax(b, lod, nir_imm_float(b, smp_lod_min_f(s))), nir_imm_float(b, smp_lod_max_f(s)));
         nir_def *last = nir_i2f32(b, nir_iadd_imm(b, tex_levels(b, lc, slot), -1));
         res = nir_vec2(b, nir_fmin(b, nir_fmax(b, in, nir_imm_float(b, 0.0f)), last), lod);
      } else if (!f && lc->unbound_zero && t->texture_index < MFCS_MAX_TEXTURES) {
         res = nir_imm_zero(b, t->def.num_components, t->def.bit_size);
      } else if (!f) {
         snprintf(lc->err, lc->err_size, "texture %u: no texture bound or unsupported pixel format", slot);
         lc->failed = true;
         return false;
      } else if (fmt_is_tmu_only(f)) {
         snprintf(lc->err, lc->err_size, "texture %u: format %u requires a native 2D TMU read or sample", slot, f->mtl);
         lc->failed = true;
         return false;
      } else if (fmt_is_int(f) ? (t->dest_type != nir_type_uint32 && t->dest_type != nir_type_int32) || t->is_shadow
                               : t->dest_type != nir_type_float32) {
         snprintf(lc->err, lc->err_size, "texture %u: unsupported read type or operation for format %u", slot, f->mtl);
         lc->failed = true;
         return false;
      } else if (t->op == nir_texop_tg4 && (is_3d || is_1d)) {
         /* Metal has no gather for 1D or 3D textures (AIR never asks) */
         snprintf(lc->err, lc->err_size, "texture %u: gather from a %s texture is not supported", slot,
                  is_3d ? "3D" : "1D");
         lc->failed = true;
         return false;
      } else if (t->op != nir_texop_txf && t->op != nir_texop_txf_ms && t->op != nir_texop_tg4 && !sampled) {
         snprintf(lc->err, lc->err_size, "texture %u: texture operation %u is not supported", slot, (unsigned)t->op);
         lc->failed = true;
         return false;
      } else {
         int ci = nir_tex_instr_src_index(t, nir_tex_src_coord);
         nir_def *coord = t->src[ci].src.ssa;
         const int ri = nir_tex_instr_src_index(t, nir_tex_src_comparator);
         lc->cmp_ref = t->is_shadow && ri >= 0 ? t->src[ri].src.ssa : NULL;
         if (t->op == nir_texop_txf_ms) {
            /* sample s of pixel (x, y): texel (2x + (s & 1), 2y + (s >> 1)) of the 2x-wide, 2x-tall
             * rows (V3D's sample layout, v3d_nir_lower_txf_ms.c); outside the texture or a sample
             * above 3: zero, as Metal's out-of-bounds reads */
            lc->cmp_ref = NULL;
            nir_def *mp = mip_param(b, lc, slot, NULL);
            nir_def *w = nir_channel(b, mp, 0), *h = nir_channel(b, mp, 1);
            nir_def *pitch = nir_channel(b, mp, 2), *base_off = nir_channel(b, mp, 3);
            const int si = nir_tex_instr_src_index(t, nir_tex_src_ms_index);
            nir_def *smp = si >= 0 ? t->src[si].src.ssa : nir_imm_int(b, 0);
            nir_def *x = nir_channel(b, coord, 0), *y = nir_channel(b, coord, 1);
            nir_def *in = nir_iand(b, nir_iand(b, nir_ult(b, x, w), nir_ult(b, y, h)), nir_ult_imm(b, smp, 4));
            x = nir_umin(b, x, nir_iadd_imm(b, w, -1));
            y = nir_umin(b, y, nir_iadd_imm(b, h, -1));
            smp = nir_iand_imm(b, smp, 3);
            nir_def *sx = nir_iadd(b, nir_ishl_imm(b, x, 1), nir_iand_imm(b, smp, 1));
            nir_def *sy = nir_iadd(b, nir_ishl_imm(b, y, 1), nir_ushr_imm(b, smp, 1));
            res = nir_bcsel(b, in, fetch_at(b, lc, f, slot, sx, sy, nir_ishl_imm(b, w, 1), pitch, base_off),
                            nir_imm_vec4(b, 0, 0, 0, 0));
         } else if (t->op == nir_texop_txf) {
            lc->cmp_ref = NULL;
            const int li = nir_tex_instr_src_index(t, nir_tex_src_lod);
            nir_def *lod = li >= 0 ? t->src[li].src.ssa : NULL;
            nir_def *mp = mip_param(b, lc, slot, lod);
            nir_def *w = nir_channel(b, mp, 0), *h = nir_channel(b, mp, 1);
            nir_def *pitch = nir_channel(b, mp, 2), *base_off = nir_channel(b, mp, 3);
            /* read(): 1D x | 1D array x, index | 2D x, y | 2D array (and a cube face) x, y, index | 3D x, y, z */
            nir_def *x = nir_channel(b, coord, 0);
            nir_def *y = is_1d ? nir_imm_int(b, 0) : nir_channel(b, coord, 1);
            nir_def *layer = (is_3d || t->is_array) ? nir_channel(b, coord, is_1d ? 1 : 2) : NULL;
            nir_def *in = nir_iand(b, nir_ult(b, x, w), is_1d ? nir_imm_true(b) : nir_ult(b, y, h));
            if (layer)
               in = nir_iand(b, in, nir_ult(b, layer, tex_layers(b, lc, slot, is_3d, lod)));
            x = nir_imin(b, nir_imax(b, x, nir_imm_int(b, 0)), nir_iadd_imm(b, w, -1));
            y = is_1d ? y : nir_imin(b, nir_imax(b, y, nir_imm_int(b, 0)), nir_iadd_imm(b, h, -1));
            if (layer)
               base_off = layer_off(b, f, base_off, nir_umin(b, layer, nir_iadd_imm(b, tex_layers(b, lc, slot, is_3d, lod), -1)),
                                    h, pitch);
            res = nir_bcsel(b, in, fetch_at(b, lc, f, slot, x, y, w, pitch, base_off), nir_imm_vec4(b, 0, 0, 0, 0));
         } else {
            const struct sampler_key *s = smp_key(lc, t->sampler_index);
            if (!s) {
               snprintf(lc->err, lc->err_size, "sampler %u: no sampler bound", t->sampler_index);
               lc->failed = true;
               return false;
            }
            lc->cmp_func = s->compare;
            struct sampler_key near;
            if (fmt_is_int(f)) {   /* integers are never blended: the nearest texel of the nearest level */
               near = *s;
               near.min_linear = near.mag_linear = 0;
               if (near.mip == 2)
                  near.mip = 1;
               s = &near;
            }
            if (t->op == nir_texop_tg4 && is_cube) {
               res = gather_cube(b, lc, t, f, slot, coord);
            } else if (t->op == nir_texop_tg4) {
               const int oi = nir_tex_instr_src_index(t, nir_tex_src_offset);
               res = gather_2d(b, lc, t, f, slot, s, coord, oi >= 0 ? t->src[oi].src.ssa : NULL);
            } else {
               res = sample_filtered(b, lc, t, f, slot, s, coord, is_1d);
            }
         }
         lc->cmp_ref = NULL;
         if (t->is_shadow && t->op != nir_texop_tg4)
            res = nir_channel(b, res, 0);
         else if (lc->tex_swz && slot < MFCS_MAX_TEXTURES)
            res = swz_apply(b, res, lc->tex_swz[slot], fmt_is_int(f));
         if (res->num_components != t->def.num_components)
            res = res->num_components > t->def.num_components ? nir_trim_vector(b, res, t->def.num_components)
                                                               : nir_pad_vector(b, res, t->def.num_components);
      }
      if (res->bit_size != t->def.bit_size)
         res = nir_u2uN(b, res, t->def.bit_size);
      nir_def_rewrite_uses(&t->def, res);
      nir_instr_remove(instr);
      return true;
   }
   if (instr->type != nir_instr_type_intrinsic)
      return false;
   nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
   if (!lc->ubo && lc->ib_w && in->intrinsic == nir_intrinsic_load_ubo &&
       nir_src_is_const(in->src[0]) && nir_src_as_uint(in->src[0]) == MFCS_PARAM_UBO &&
       nir_src_is_const(in->src[1]) && nir_src_as_uint(in->src[1]) == CS_PARAM_IB &&
       in->def.num_components == 2 && in->def.bit_size == 32) {
      b->cursor = nir_before_instr(instr);
      nir_def_replace(&in->def, nir_imm_ivec2(b, (int)lc->ib_w, (int)lc->ib_h));
      return true;
   }
   if (!lc->ubo && lc->local[0] && in->intrinsic == nir_intrinsic_load_workgroup_size &&
       in->def.num_components == 3 && in->def.bit_size == 32) {
      b->cursor = nir_before_instr(instr);
      nir_def_replace(&in->def, nir_imm_ivec3(b, (int)lc->local[0], (int)lc->local[1], (int)lc->local[2]));
      return true;
   }
   if (in->intrinsic != nir_intrinsic_image_store)
      return false;
   if (lc->ubo) {
      snprintf(lc->err, lc->err_size, "texture writes from vertex/fragment functions are not supported");
      lc->failed = true;
      return false;
   }
   if (nir_intrinsic_image_dim(in) == GLSL_SAMPLER_DIM_SUBPASS) {
      /* Deferred imageblock-slice flush: lowered after workgroup coarsening. */
      lc->has_ib_flush = true;
      return false;
   }
   const unsigned slot = nir_src_as_uint(in->src[0]);
   const struct fmt_desc *f = slot_fmt(lc, slot);
   if (!f) {
      snprintf(lc->err, lc->err_size, "texture %u (write): no texture bound or unsupported pixel format", slot);
      lc->failed = true;
      return false;
   }
   b->cursor = nir_before_instr(instr);
   nir_def *coord = in->src[1].ssa, *val = in->src[3].ssa, *lod = in->src[4].ssa;
   const nir_alu_type st = nir_intrinsic_src_type(in);
   const bool int_val = nir_alu_type_get_base_type(st) == nir_type_uint || nir_alu_type_get_base_type(st) == nir_type_int;
   const bool int_fmt = fmt_is_int(f);
   if (int_fmt != int_val) {
      /* Metal pairs integer textures with integer writes; anything else has no defined result */
      snprintf(lc->err, lc->err_size, "texture %u (write): %s value for a %s texture", slot,
               int_val ? "integer" : "float", int_fmt ? "integer" : "float");
      lc->failed = true;
      return false;
   }
   if (val->bit_size != 32)
      val = int_val ? nir_u2u32(b, val) : nir_f2f32(b, val);
   const enum glsl_sampler_dim idim = nir_intrinsic_image_dim(in);
   const bool iarr = nir_intrinsic_image_array(in), i1d = idim == GLSL_SAMPLER_DIM_1D;
   const bool i3d = idim == GLSL_SAMPLER_DIM_3D, icube = idim == GLSL_SAMPLER_DIM_CUBE;
   /* write(): 1D x | 1D array x, index | 2D x, y | 2D array / cube x, y, index (face) | cube array
    * x, y, 6 * index + face (air2nir) | 3D x, y, z */
   nir_def *wy = i1d ? nir_imm_int(b, 0) : nir_channel(b, coord, 1);
   nir_def *wl = (i3d || iarr || icube) ? nir_channel(b, coord, i1d ? 1 : 2) : NULL;
   if (lc->tex_swz && slot < MFCS_MAX_TEXTURES)
      val = swz_store(b, val, lc->tex_swz[slot]);
   store_texel(b, lc, f, slot, nir_channel(b, coord, 0), wy, lod, val, wl, i3d);
   nir_instr_remove(instr);
   return true;
}

/* ---- Barrier-aware workgroup thread coarsening (virtual WG > 256 on V3D) ----
 * V3D 7.1 CSD supports at most 256 invocations per hardware workgroup, while
 * Metal kernels such as QuartzCore's variable_blur_copy_base_mip_compute (20x20
 * = 400) and backdrop/blur tiles (32x32 = 1024) dispatch larger threadgroups
 * with shared memory and workgroup barriers.
 *
 * Each 256-thread hardware workgroup emulates one full logical Metal threadgroup
 * of size L = (Lx, Ly, Lz) (N = Lx*Ly*Lz <= 1024) by splitting the CFG at every
 * workgroup barrier (and barrier-containing uniform `if`) into barrier-free
 * segments, running each segment in a loop k = 0..ceil(N/256)-1 for virtual
 * invocation vidx = k*256 + hw_tid (guarded by vidx < N when N % 256 != 0), and
 * carrying any cross-segment live SSA values in K per-virtual-thread scalar/vec
 * temp variables (lowered back to pure SSA registers by nir_lower_vars_to_ssa). */

#define COARSEN_MAX_K (MFCS_MAX_COARSEN_WG / V3D_MAX_WG)

struct coarsen_demote {
   nir_def *def;
   uint32_t def_seg;
   bool is_uniform;
   bool pack16;
   nir_variable *slots[COARSEN_MAX_K];
};

struct coarsen_phi_var {
   nir_variable *tmp;
   nir_variable *slots[COARSEN_MAX_K];
   unsigned ncomp, bit_size;
};

struct coarsen_ctx {
   nir_shader *s;
   nir_function_impl *impl;
   uint32_t L[3], N, K;
   struct hash_table *instr_seg;   /* nir_instr * -> (void *)(uintptr_t)seg_id */
   struct hash_table *if_seg;      /* nir_if * / nir_loop * -> (void *)(uintptr_t)seg_id (0 = has barrier) */
   struct hash_table *demote_map;  /* nir_def *   -> struct coarsen_demote * */
   struct hash_table *phi_map;     /* nir_variable * -> struct coarsen_phi_var * */
   struct coarsen_demote *demotes;
   uint32_t ndemotes, cap_demotes;
   struct coarsen_phi_var *phi_vars;
   uint32_t nphi_vars, cap_phi_vars;
   uint32_t nsegs;
   nir_variable *k_var;
   bool failed;
};

static const struct glsl_type *
coarsen_var_type(unsigned ncomp, unsigned bit_size)
{
   enum glsl_base_type bt;
   switch (bit_size) {
   case 1:  bt = GLSL_TYPE_BOOL; break;
   case 8:  bt = GLSL_TYPE_UINT8; break;
   case 16: bt = GLSL_TYPE_UINT16; break;
   case 64: bt = GLSL_TYPE_UINT64; break;
   default: bt = GLSL_TYPE_UINT; break;
   }
   return glsl_vector_type(bt, ncomp);
}

static bool
is_coarsen_hoistable(const nir_instr *instr)
{
   if (instr->type == nir_instr_type_load_const || instr->type == nir_instr_type_undef)
      return true;
   if (instr->type == nir_instr_type_intrinsic) {
      nir_intrinsic_op op = nir_instr_as_intrinsic(instr)->intrinsic;
      return op == nir_intrinsic_load_workgroup_id || op == nir_intrinsic_load_num_workgroups;
   }
   return false;
}

static uint32_t
lookup_seg(struct hash_table *ht, const void *key)
{
   struct hash_entry *e = _mesa_hash_table_search(ht, key);
   return e ? (uint32_t)(uintptr_t)e->data : 0;
}

static bool
is_wg_barrier(const nir_instr *instr)
{
   if (instr->type != nir_instr_type_intrinsic)
      return false;
   const nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
   return in->intrinsic == nir_intrinsic_barrier &&
          nir_intrinsic_execution_scope(in) != SCOPE_NONE;
}

static bool
is_wg_collective(const nir_instr *instr)
{
   return is_wg_barrier(instr) || is_parallel_ib_flush(instr);
}

static bool
coarsen_src_seg0_cb(nir_src *src, void *data)
{
   struct coarsen_ctx *cc = data;
   if (lookup_seg(cc->instr_seg, nir_def_instr(src->ssa)) != 0)
      return false;
   return true;
}

static bool
is_coarsen_uniform_seg0(struct coarsen_ctx *cc, nir_instr *instr)
{
   if (instr->type == nir_instr_type_alu)
      return nir_foreach_src(instr, coarsen_src_seg0_cb, cc);
   if (instr->type == nir_instr_type_intrinsic) {
      nir_intrinsic_op op = nir_instr_as_intrinsic(instr)->intrinsic;
      if (op == nir_intrinsic_load_ubo || op == nir_intrinsic_load_workgroup_size)
         return nir_foreach_src(instr, coarsen_src_seg0_cb, cc);
   }
   return false;
}

/* A `break` / `continue` in the list that belongs to the loop around it (not to one inside). */
static bool
coarsen_list_has_jump(struct exec_list *list)
{
   foreach_list_typed(nir_cf_node, node, node, list) {
      if (node->type == nir_cf_node_block && nir_block_ends_in_jump(nir_cf_node_as_block(node)))
         return true;
      if (node->type == nir_cf_node_if) {
         nir_if *nif = nir_cf_node_as_if(node);
         if (coarsen_list_has_jump(&nif->then_list) || coarsen_list_has_jump(&nif->else_list))
            return true;
      }
   }
   return false;
}

static bool
coarsen_list_has_barrier(struct exec_list *list)
{
   bool in_loop = false, bad_jump = false;
   return cf_list_has_wg_barrier(list, &in_loop, false, &bad_jump);
}

static void
coarsen_tag_subtree(struct coarsen_ctx *cc, struct exec_list *list, uint32_t seg)
{
   foreach_list_typed(nir_cf_node, node, node, list) {
      switch (node->type) {
      case nir_cf_node_block: {
         nir_block *b = nir_cf_node_as_block(node);
         nir_foreach_instr(instr, b)
            _mesa_hash_table_insert(cc->instr_seg, instr, (void *)(uintptr_t)seg);
         break;
      }
      case nir_cf_node_if: {
         nir_if *nif = nir_cf_node_as_if(node);
         _mesa_hash_table_insert(cc->if_seg, nif, (void *)(uintptr_t)seg);
         coarsen_tag_subtree(cc, &nif->then_list, seg);
         coarsen_tag_subtree(cc, &nif->else_list, seg);
         break;
      }
      case nir_cf_node_loop: {
         nir_loop *loop = nir_cf_node_as_loop(node);
         coarsen_tag_subtree(cc, &loop->body, seg);
         break;
      }
      default:
         break;
      }
   }
}

static void
coarsen_assign_segs(struct coarsen_ctx *cc, struct exec_list *list, bool in_bar_loop)
{
   uint32_t cur = 0;
   foreach_list_typed(nir_cf_node, node, node, list) {
      switch (node->type) {
      case nir_cf_node_block: {
         nir_block *b = nir_cf_node_as_block(node);
         nir_foreach_instr(instr, b) {
            if (is_coarsen_hoistable(instr)) {
               _mesa_hash_table_insert(cc->instr_seg, instr, (void *)(uintptr_t)0);
               continue;
            }
            if (is_wg_collective(instr) || instr->type == nir_instr_type_jump) {
               _mesa_hash_table_insert(cc->instr_seg, instr, (void *)(uintptr_t)0);
               cur = 0;
            } else if (!cur && is_coarsen_uniform_seg0(cc, instr)) {
               _mesa_hash_table_insert(cc->instr_seg, instr, (void *)(uintptr_t)0);
            } else {
               if (!cur)
                  cur = ++cc->nsegs;
               _mesa_hash_table_insert(cc->instr_seg, instr, (void *)(uintptr_t)cur);
            }
         }
         break;
      }
      case nir_cf_node_if: {
         nir_if *nif = nir_cf_node_as_if(node);
         /* leaving a loop that holds a barrier: every thread of the group leaves in the same round
          * (else they would wait at different barriers), so thread 0's answer is everyone's */
         bool hb = coarsen_list_has_barrier(&nif->then_list) || coarsen_list_has_barrier(&nif->else_list) ||
                   (in_bar_loop && (coarsen_list_has_jump(&nif->then_list) || coarsen_list_has_jump(&nif->else_list)));
         if (hb) {
            cur = 0;
            _mesa_hash_table_insert(cc->if_seg, nif, (void *)(uintptr_t)0);
            coarsen_assign_segs(cc, &nif->then_list, in_bar_loop);
            coarsen_assign_segs(cc, &nif->else_list, in_bar_loop);
         } else {
            if (!cur)
               cur = ++cc->nsegs;
            _mesa_hash_table_insert(cc->if_seg, nif, (void *)(uintptr_t)cur);
            coarsen_tag_subtree(cc, &nif->then_list, cur);
            coarsen_tag_subtree(cc, &nif->else_list, cur);
         }
         break;
      }
      case nir_cf_node_loop: {
         nir_loop *loop = nir_cf_node_as_loop(node);
         if (coarsen_list_has_barrier(&loop->body)) {
            cur = 0;
            _mesa_hash_table_insert(cc->if_seg, loop, (void *)(uintptr_t)0);
            coarsen_assign_segs(cc, &loop->body, true);
            break;
         }
         if (!cur)
            cur = ++cc->nsegs;
         _mesa_hash_table_insert(cc->if_seg, loop, (void *)(uintptr_t)cur);
         coarsen_tag_subtree(cc, &loop->body, cur);
         break;
      }
      default:
         break;
      }
   }
}

static bool is_uniform_ssa(nir_def *d, int depth);

static nir_def *
coarsen_pack_val(nir_builder *b, const struct coarsen_demote *d, nir_def *val)
{
   if (!d->pack16)
      return val;
   nir_def *w0 = nir_pack_32_2x16_split(b, nir_channel(b, val, 0), nir_channel(b, val, 1));
   if (val->num_components == 2)
      return w0;
   nir_def *w1 = nir_pack_32_2x16_split(b, nir_channel(b, val, 2), nir_channel(b, val, 3));
   return nir_vec2(b, w0, w1);
}

static nir_def *
coarsen_unpack_val(nir_builder *b, const struct coarsen_demote *d, nir_def *raw)
{
   if (!d->pack16)
      return raw;
   nir_def *w0 = nir_channel(b, raw, 0);
   nir_def *c0 = nir_unpack_32_2x16_split_x(b, w0);
   nir_def *c1 = nir_unpack_32_2x16_split_y(b, w0);
   if (d->def->num_components == 2)
      return nir_vec2(b, c0, c1);
   nir_def *w1 = nir_channel(b, raw, 1);
   nir_def *c2 = nir_unpack_32_2x16_split_x(b, w1);
   nir_def *c3 = nir_unpack_32_2x16_split_y(b, w1);
   return nir_vec4(b, c0, c1, c2, c3);
}

static struct coarsen_demote *
coarsen_add_demote(struct coarsen_ctx *cc, nir_def *def, uint32_t def_seg)
{
   struct hash_entry *e = _mesa_hash_table_search(cc->demote_map, def);
   if (e)
      return e->data;
   if (cc->ndemotes == cc->cap_demotes) {
      uint32_t nc = cc->cap_demotes ? cc->cap_demotes * 2 : 32;
      struct coarsen_demote *nd = realloc(cc->demotes, nc * sizeof(*nd));
      if (!nd) {
         cc->failed = true;
         return NULL;
      }
      cc->demotes = nd;
      cc->cap_demotes = nc;
      /* rebuild pointers in demote_map after realloc */
      _mesa_hash_table_clear(cc->demote_map, NULL);
      for (uint32_t i = 0; i < cc->ndemotes; i++)
         _mesa_hash_table_insert(cc->demote_map, cc->demotes[i].def, &cc->demotes[i]);
   }
   struct coarsen_demote *d = &cc->demotes[cc->ndemotes++];
   memset(d, 0, sizeof(*d));
   d->def = def;
   d->def_seg = def_seg;
   d->is_uniform = is_uniform_ssa(def, 0);
   d->pack16 = (def->bit_size == 16 && (def->num_components == 2 || def->num_components == 4));
   const unsigned s_comp = d->pack16 ? (def->num_components / 2u) : def->num_components;
   const unsigned s_bits = d->pack16 ? 32u : def->bit_size;
   const struct glsl_type *ty = coarsen_var_type(s_comp, s_bits);
   const uint32_t nslots = d->is_uniform ? 1u : cc->K;
   for (uint32_t k = 0; k < nslots; k++)
      d->slots[k] = nir_local_variable_create(cc->impl, ty, "cs_slot");
   _mesa_hash_table_insert(cc->demote_map, def, d);
   return d;
}

static nir_def *
coarsen_load_k(nir_builder *b, nir_variable *const slots[], uint32_t K, nir_def *k)
{
   nir_def *res = nir_load_var(b, slots[K - 1]);
   for (int i = (int)K - 2; i >= 0; i--)
      res = nir_bcsel(b, nir_ieq_imm(b, k, i), nir_load_var(b, slots[i]), res);
   return res;
}

static void
coarsen_store_k(nir_builder *b, nir_variable *const slots[], uint32_t K, nir_def *k, nir_def *val)
{
   const unsigned mask = (1u << val->num_components) - 1u;
   for (uint32_t i = 0; i < K; i++) {
      nir_def *old = nir_load_var(b, slots[i]);
      nir_def *sel = nir_bcsel(b, nir_ieq_imm(b, k, (int)i), val, old);
      nir_store_var(b, slots[i], sel, mask);
   }
}

static struct coarsen_phi_var *
coarsen_add_phi_var(struct coarsen_ctx *cc, unsigned ncomp, unsigned bit_size)
{
   if (cc->nphi_vars == cc->cap_phi_vars) {
      uint32_t nc = cc->cap_phi_vars ? cc->cap_phi_vars * 2 : 16;
      struct coarsen_phi_var *np = realloc(cc->phi_vars, nc * sizeof(*np));
      if (!np) {
         cc->failed = true;
         return NULL;
      }
      cc->phi_vars = np;
      cc->cap_phi_vars = nc;
      _mesa_hash_table_clear(cc->phi_map, NULL);
      for (uint32_t i = 0; i < cc->nphi_vars; i++)
         _mesa_hash_table_insert(cc->phi_map, cc->phi_vars[i].tmp, &cc->phi_vars[i]);
   }
   struct coarsen_phi_var *pv = &cc->phi_vars[cc->nphi_vars++];
   memset(pv, 0, sizeof(*pv));
   pv->ncomp = ncomp;
   pv->bit_size = bit_size;
   const struct glsl_type *ty = coarsen_var_type(ncomp, bit_size);
   pv->tmp = nir_local_variable_create(cc->impl, ty, "cs_phi");
   for (uint32_t k = 0; k < cc->K; k++)
      pv->slots[k] = nir_local_variable_create(cc->impl, ty, "cs_phi_slot");
   _mesa_hash_table_insert(cc->phi_map, pv->tmp, pv);
   return pv;
}

/* Turn the block's phis into per-slot variables: stored at the end of each predecessor, loaded at
 * the top of the block (every load comes before any store of the next round, so no lost copies). */
static void
coarsen_lower_block_phis(struct coarsen_ctx *cc, nir_block *mb)
{
   nir_builder lb = nir_builder_at(nir_after_phis(mb));
   nir_foreach_phi_safe(phi, mb) {
      struct coarsen_phi_var *pv = coarsen_add_phi_var(cc, phi->def.num_components, phi->def.bit_size);
      if (!pv)
         return;
      nir_variable *tmp = pv->tmp;
      const unsigned mask = (1u << phi->def.num_components) - 1u;
      nir_foreach_phi_src(src, phi) {
         nir_builder sb = nir_builder_at(nir_after_block_before_jump(src->pred));
         nir_store_var(&sb, tmp, src->src.ssa, mask);
      }
      nir_def *ld = nir_load_var(&lb, tmp);
      nir_def_rewrite_uses(&phi->def, ld);
      nir_instr_remove(&phi->instr);
   }
}

/* Lower the phis around everything that holds a barrier - the block after an `if`, a loop's first
 * block and the block after it - so the parts can be coarsened in loops while preserving the
 * per-virtual-thread values. Inside a loop with a barrier, an `if` that leaves the loop counts too. */
static void
coarsen_lower_bar_phis(struct coarsen_ctx *cc, struct exec_list *list, bool in_bar_loop)
{
   foreach_list_typed(nir_cf_node, node, node, list) {
      if (cc->failed)
         return;
      if (node->type == nir_cf_node_if) {
         nir_if *nif = nir_cf_node_as_if(node);
         if (!coarsen_list_has_barrier(&nif->then_list) && !coarsen_list_has_barrier(&nif->else_list) &&
             !(in_bar_loop && (coarsen_list_has_jump(&nif->then_list) || coarsen_list_has_jump(&nif->else_list))))
            continue;
         coarsen_lower_bar_phis(cc, &nif->then_list, in_bar_loop);
         coarsen_lower_bar_phis(cc, &nif->else_list, in_bar_loop);
      } else if (node->type == nir_cf_node_loop) {
         nir_loop *loop = nir_cf_node_as_loop(node);
         if (!coarsen_list_has_barrier(&loop->body))
            continue;
         coarsen_lower_bar_phis(cc, &loop->body, true);
         coarsen_lower_block_phis(cc, nir_loop_first_block(loop));
      } else {
         continue;
      }
      nir_cf_node *next = nir_cf_node_next(node);
      if (next && next->type == nir_cf_node_block)
         coarsen_lower_block_phis(cc, nir_cf_node_as_block(next));
   }
}

static void
coarsen_rewrite_sysvals(struct coarsen_ctx *cc, struct exec_list *list, uint32_t seg_id,
                        nir_def *k, nir_def *vidx, nir_def **vlid_p, nir_def **vgid_p, nir_builder *top_b)
{
   foreach_list_typed(nir_cf_node, node, node, list) {
      switch (node->type) {
      case nir_cf_node_block: {
         nir_block *blk = nir_cf_node_as_block(node);
         nir_foreach_instr_safe(instr, blk) {
            if (instr->type != nir_instr_type_intrinsic)
               continue;
            if (lookup_seg(cc->instr_seg, instr) != seg_id)
               continue;
            nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
            if (in->intrinsic == nir_intrinsic_load_deref) {
               nir_deref_instr *dr = nir_src_as_deref(in->src[0]);
               if (dr && dr->deref_type == nir_deref_type_var) {
                  struct hash_entry *pe = _mesa_hash_table_search(cc->phi_map, dr->var);
                  if (pe) {
                     struct coarsen_phi_var *pv = pe->data;
                     nir_builder lb = nir_builder_at(nir_before_instr(instr));
                     nir_def *rep = coarsen_load_k(&lb, pv->slots, cc->K, k);
                     struct hash_entry *de = _mesa_hash_table_search(cc->demote_map, &in->def);
                     if (de) {
                        struct coarsen_demote *d = de->data;
                        _mesa_hash_table_remove(cc->demote_map, de);
                        d->def = rep;
                        _mesa_hash_table_insert(cc->demote_map, rep, d);
                     }
                     nir_def_replace(&in->def, rep);
                     continue;
                  }
               }
            } else if (in->intrinsic == nir_intrinsic_store_deref) {
               nir_deref_instr *dr = nir_src_as_deref(in->src[0]);
               if (dr && dr->deref_type == nir_deref_type_var) {
                  struct hash_entry *pe = _mesa_hash_table_search(cc->phi_map, dr->var);
                  if (pe) {
                     struct coarsen_phi_var *pv = pe->data;
                     nir_builder sb = nir_builder_at(nir_before_instr(instr));
                     coarsen_store_k(&sb, pv->slots, cc->K, k, in->src[1].ssa);
                     nir_instr_remove(instr);
                     continue;
                  }
               }
            }
            nir_def *rep = NULL;
            switch (in->intrinsic) {
            case nir_intrinsic_load_local_invocation_index:
               rep = nir_mov(top_b, vidx);
               break;
            case nir_intrinsic_load_subgroup_id:
               rep = nir_ushr_imm(top_b, vidx, 4);
               break;
            case nir_intrinsic_load_num_subgroups:
               rep = nir_imm_int(top_b, (int)((cc->N + 15) / 16));
               break;
            case nir_intrinsic_load_workgroup_size:
               rep = nir_imm_ivec3(top_b, (int)cc->L[0], (int)cc->L[1], (int)cc->L[2]);
               break;
            case nir_intrinsic_load_local_invocation_id:
            case nir_intrinsic_load_global_invocation_id: {
               if (!*vlid_p) {
                  nir_def *vx = nir_umod_imm(top_b, vidx, cc->L[0]);
                  nir_def *q1 = nir_udiv_imm(top_b, vidx, cc->L[0]);
                  nir_def *vy = cc->L[1] > 1 ? nir_umod_imm(top_b, q1, cc->L[1]) : nir_imm_int(top_b, 0);
                  nir_def *vz = cc->L[2] > 1 ? nir_udiv_imm(top_b, q1, cc->L[1]) : nir_imm_int(top_b, 0);
                  *vlid_p = nir_vec3(top_b, vx, vy, vz);
               }
               if (in->intrinsic == nir_intrinsic_load_local_invocation_id) {
                  rep = *vlid_p;
               } else {
                  if (!*vgid_p) {
                     nir_def *wg = nir_load_workgroup_id(top_b);
                     nir_def *lsz = nir_imm_ivec3(top_b, (int)cc->L[0], (int)cc->L[1], (int)cc->L[2]);
                     *vgid_p = nir_iadd(top_b, nir_imul(top_b, wg, lsz), *vlid_p);
                  }
                  rep = *vgid_p;
               }
               break;
            }
            default:
               break;
            }
            if (rep) {
               if (rep->bit_size != in->def.bit_size) {
                  nir_builder rb = nir_builder_at(nir_before_instr(instr));
                  rep = nir_u2uN(&rb, rep, in->def.bit_size);
               }
               struct hash_entry *de = _mesa_hash_table_search(cc->demote_map, &in->def);
               if (de) {
                  struct coarsen_demote *d = de->data;
                  _mesa_hash_table_remove(cc->demote_map, de);
                  d->def = rep;
                  _mesa_hash_table_insert(cc->demote_map, rep, d);
               }
               nir_def_replace(&in->def, rep);
            }
         }
         break;
      }
      case nir_cf_node_if: {
         nir_if *nif = nir_cf_node_as_if(node);
         coarsen_rewrite_sysvals(cc, &nif->then_list, seg_id, k, vidx, vlid_p, vgid_p, top_b);
         coarsen_rewrite_sysvals(cc, &nif->else_list, seg_id, k, vidx, vlid_p, vgid_p, top_b);
         break;
      }
      case nir_cf_node_loop: {
         nir_loop *loop = nir_cf_node_as_loop(node);
         coarsen_rewrite_sysvals(cc, &loop->body, seg_id, k, vidx, vlid_p, vgid_p, top_b);
         break;
      }
      default:
         break;
      }
   }
}

struct cf_piece {
   bool is_if;
   bool is_collective;
   uint32_t seg_id;
   nir_if *nif;
   nir_loop *loop;   /* a loop that holds a barrier */
   bool first_is_node, last_is_node;
   nir_instr *first_instr, *last_instr;
   nir_cf_node *first_node, *last_node;
};

static void
coarsen_wrap_list(struct coarsen_ctx *cc, struct exec_list *list)
{
   struct cf_piece *pieces = NULL;
   uint32_t np = 0, cap = 0;
   struct cf_piece cur;
   memset(&cur, 0, sizeof(cur));
   bool have_cur = false;

#define PUSH_PIECE(p_) do { \
   if (np == cap) { \
      cap = cap ? cap * 2 : 16; \
      pieces = realloc(pieces, cap * sizeof(*pieces)); \
   } \
   pieces[np++] = (p_); \
} while (0)

   foreach_list_typed(nir_cf_node, node, node, list) {
      switch (node->type) {
      case nir_cf_node_block: {
         nir_block *b = nir_cf_node_as_block(node);
         nir_foreach_instr(instr, b) {
            if (is_coarsen_hoistable(instr))
               continue;
            if (is_wg_collective(instr)) {
               if (have_cur) {
                  PUSH_PIECE(cur);
                  have_cur = false;
               }
               if (is_parallel_ib_flush(instr)) {
                  struct cf_piece fp;
                  memset(&fp, 0, sizeof(fp));
                  fp.is_collective = true;
                  fp.first_instr = instr;
                  PUSH_PIECE(fp);
               }
            } else if (lookup_seg(cc->instr_seg, instr) == 0) {
               if (have_cur) {
                  PUSH_PIECE(cur);
                  have_cur = false;
               }
            } else {
               uint32_t sid = lookup_seg(cc->instr_seg, instr);
               if (!have_cur) {
                  memset(&cur, 0, sizeof(cur));
                  cur.seg_id = sid;
                  cur.first_is_node = false;
                  cur.first_instr = instr;
                  have_cur = true;
               }
               cur.last_is_node = false;
               cur.last_instr = instr;
            }
         }
         break;
      }
      case nir_cf_node_if: {
         nir_if *nif = nir_cf_node_as_if(node);
         uint32_t sid = lookup_seg(cc->if_seg, nif);
         if (sid == 0) {
            if (have_cur) {
               PUSH_PIECE(cur);
               have_cur = false;
            }
            struct cf_piece ip;
            memset(&ip, 0, sizeof(ip));
            ip.is_if = true;
            ip.nif = nif;
            PUSH_PIECE(ip);
         } else {
            if (!have_cur) {
               memset(&cur, 0, sizeof(cur));
               cur.seg_id = sid;
               cur.first_is_node = true;
               cur.first_node = node;
               have_cur = true;
            }
            cur.last_is_node = true;
            cur.last_node = node;
         }
         break;
      }
      case nir_cf_node_loop: {
         nir_loop *loop = nir_cf_node_as_loop(node);
         uint32_t sid = lookup_seg(cc->if_seg, loop);
         if (sid == 0) {
            if (have_cur) {
               PUSH_PIECE(cur);
               have_cur = false;
            }
            struct cf_piece lp;
            memset(&lp, 0, sizeof(lp));
            lp.loop = loop;
            PUSH_PIECE(lp);
            break;
         }
         if (!have_cur) {
            memset(&cur, 0, sizeof(cur));
            cur.seg_id = sid;
            cur.first_is_node = true;
            cur.first_node = node;
            have_cur = true;
         }
         cur.last_is_node = true;
         cur.last_node = node;
         break;
      }
      default:
         break;
      }
   }
   if (have_cur)
      PUSH_PIECE(cur);
#undef PUSH_PIECE

   for (uint32_t pi = 0; pi < np; pi++) {
      struct cf_piece *pc = &pieces[pi];
      if (pc->is_collective) {
         nir_intrinsic_instr *in = nir_instr_as_intrinsic(pc->first_instr);
         const unsigned nsrc = nir_intrinsic_infos[in->intrinsic].num_srcs;
         for (unsigned si = 0; si < nsrc; si++) {
            struct hash_entry *e = _mesa_hash_table_search(cc->demote_map, in->src[si].ssa);
            if (e) {
               struct coarsen_demote *d = e->data;
               nir_builder cb = nir_builder_at(nir_before_instr(&in->instr));
               nir_def *v0 = coarsen_unpack_val(&cb, d, nir_load_var(&cb, d->slots[0]));
               nir_src_rewrite(&in->src[si], v0);
            }
         }
         continue;
      }
      if (pc->loop) {
         coarsen_wrap_list(cc, &pc->loop->body);
         continue;
      }
      if (pc->is_if) {
         nir_if *nif = pc->nif;
         struct hash_entry *e = _mesa_hash_table_search(cc->demote_map, nif->condition.ssa);
         if (e) {
            struct coarsen_demote *d = e->data;
            nir_builder cb = nir_builder_at(nir_before_cf_node(&nif->cf_node));
            nir_def *c0 = coarsen_unpack_val(&cb, d, nir_load_var(&cb, d->slots[0]));
            nir_src_rewrite(&nif->condition, c0);
         }
         coarsen_wrap_list(cc, &nif->then_list);
         coarsen_wrap_list(cc, &nif->else_list);
         continue;
      }
      const uint32_t sid = pc->seg_id;
      nir_cursor begin = pc->first_is_node ? nir_before_cf_node(pc->first_node) : nir_before_instr(pc->first_instr);
      nir_cursor end = pc->last_is_node ? nir_after_cf_node(pc->last_node) : nir_after_instr(pc->last_instr);
      nir_cf_list seg_cf;
      nir_cursor pos = nir_cf_extract(&seg_cf, begin, end);

      nir_builder b = nir_builder_at(pos);
      /* Initialize per-segment demoted slots immediately before their defining
       * segment loop so their live ranges do not span earlier barriers. */
      for (uint32_t di = 0; di < cc->ndemotes; di++) {
         struct coarsen_demote *d = &cc->demotes[di];
         if (d->def_seg != sid)
            continue;
         const unsigned s_comp = d->pack16 ? (d->def->num_components / 2u) : d->def->num_components;
         const unsigned s_bits = d->pack16 ? 32u : d->def->bit_size;
         nir_def *u = nir_undef(&b, s_comp, s_bits);
         unsigned mask = (1u << s_comp) - 1u;
         const uint32_t nslots = d->is_uniform ? 1u : cc->K;
         for (uint32_t si = 0; si < nslots; si++)
            nir_store_var(&b, d->slots[si], u, mask);
      }
      nir_store_var(&b, cc->k_var, nir_imm_int(&b, 0), 1);
      nir_loop *lp = nir_push_loop(&b);
      nir_def *k = nir_load_var(&b, cc->k_var);
      nir_push_if(&b, nir_uge_imm(&b, k, cc->K));
      nir_jump(&b, nir_jump_break);
      nir_pop_if(&b, NULL);

      nir_def *hw_tid = nir_load_local_invocation_index(&b);
      nir_def *vidx = nir_iadd(&b, nir_imul_imm(&b, k, V3D_MAX_WG), hw_tid);
      const bool guard = (cc->N % V3D_MAX_WG) != 0;
      nir_if *guard_if = NULL;
      if (guard)
         guard_if = nir_push_if(&b, nir_ult_imm(&b, vidx, cc->N));

      /* Load any cross-segment inputs needed by instructions or barrier-free ifs in this segment. */
      for (uint32_t di = 0; di < cc->ndemotes; di++) {
         struct coarsen_demote *d = &cc->demotes[di];
         if (d->def_seg == sid)
            continue;
         bool used_here = false;
         nir_foreach_use_including_if(src, d->def) {
            uint32_t useg = nir_src_is_if(src) ? lookup_seg(cc->if_seg, nir_src_use_if(src))
                                               : lookup_seg(cc->instr_seg, nir_src_use_instr(src));
            if (useg == sid) {
               used_here = true;
               break;
            }
         }
         if (!used_here)
            continue;
         nir_def *raw = d->is_uniform ? nir_load_var(&b, d->slots[0])
                                      : coarsen_load_k(&b, d->slots, cc->K, k);
         nir_def *loaded = coarsen_unpack_val(&b, d, raw);
         nir_foreach_use_including_if_safe(src, d->def) {
            uint32_t useg = nir_src_is_if(src) ? lookup_seg(cc->if_seg, nir_src_use_if(src))
                                               : lookup_seg(cc->instr_seg, nir_src_use_instr(src));
            if (useg == sid)
               nir_src_rewrite(src, loaded);
         }
      }

      /* Reinsert segment CF and rewrite compute sysvals inside it. */
      nir_def *vlid = NULL, *vgid = NULL;
      nir_cf_reinsert(&seg_cf, b.cursor);
      struct exec_list *seg_parent = guard ? &guard_if->then_list : &lp->body;
      nir_builder top_b = nir_builder_at(guard ? nir_before_cf_list(&guard_if->then_list)
                                               : nir_after_instr(nir_def_instr(vidx)));
      coarsen_rewrite_sysvals(cc, seg_parent, sid, k, vidx, &vlid, &vgid, &top_b);

      /* Store any cross-segment outputs defined inside this segment into slots[k]. */
      for (uint32_t di = 0; di < cc->ndemotes; di++) {
         struct coarsen_demote *d = &cc->demotes[di];
         if (d->def_seg != sid)
            continue;
         nir_instr *pi_def = nir_def_instr(d->def);
         nir_builder sb = nir_builder_at(pi_def->type == nir_instr_type_phi
                                            ? nir_after_phis(pi_def->block)
                                            : nir_after_instr(pi_def));
         nir_def *pv = coarsen_pack_val(&sb, d, d->def);
         if (d->is_uniform)
            nir_store_var(&sb, d->slots[0], pv, (1u << pv->num_components) - 1u);
         else
            coarsen_store_k(&sb, d->slots, cc->K, k, pv);
      }

      if (guard)
         nir_pop_if(&b, guard_if);
      nir_store_var(&b, cc->k_var, nir_iadd_imm(&b, k, 1), 1);
      nir_pop_loop(&b, lp);
   }
   free(pieces);
}

static bool
coarsen_cf_node_has_jump(nir_cf_node *node)
{
   switch (node->type) {
   case nir_cf_node_block:
      return nir_block_ends_in_jump(nir_cf_node_as_block(node));
   case nir_cf_node_if: {
      nir_if *nif = nir_cf_node_as_if(node);
      foreach_list_typed(nir_cf_node, c, node, &nif->then_list)
         if (coarsen_cf_node_has_jump(c)) return true;
      foreach_list_typed(nir_cf_node, c, node, &nif->else_list)
         if (coarsen_cf_node_has_jump(c)) return true;
      return false;
   }
   case nir_cf_node_loop:
      return false; /* break/continue inside loop stays inside loop */
   default:
      return true;
   }
}

static bool cf_list_is_empty_blocks(struct exec_list *list);

static void
coarsen_collect_prefix(struct hash_table *instrs, struct hash_table *ifs, nir_cf_node *node)
{
   switch (node->type) {
   case nir_cf_node_block: {
      nir_block *b = nir_cf_node_as_block(node);
      nir_foreach_instr(instr, b)
         _mesa_hash_table_insert(instrs, instr, instr);
      break;
   }
   case nir_cf_node_if: {
      nir_if *nif = nir_cf_node_as_if(node);
      _mesa_hash_table_insert(ifs, nif, nif);
      foreach_list_typed(nir_cf_node, c, node, &nif->then_list)
         coarsen_collect_prefix(instrs, ifs, c);
      foreach_list_typed(nir_cf_node, c, node, &nif->else_list)
         coarsen_collect_prefix(instrs, ifs, c);
      break;
   }
   case nir_cf_node_loop: {
      nir_loop *lp = nir_cf_node_as_loop(node);
      foreach_list_typed(nir_cf_node, c, node, &lp->body)
         coarsen_collect_prefix(instrs, ifs, c);
      break;
   }
   default:
      break;
   }
}

/* Split any barrier-free prefix out of a one-sided barrier-containing `if`:
 *   if (C) { A_no_bar; barrier; B; }  ==>  if (C) { A_no_bar; } if (C) { barrier; B; }
 * so `A_no_bar` merges into the preceding coarsening segment instead of
 * demoting all SSA values produced before `if (C)` and consumed by `A_no_bar`
 * (e.g. variable_blur_copy_base_mip_compute's 4 half4 pixels -> 32 regs saved!). */
static void
coarsen_split_leading_bar_free_ifs(struct exec_list *list)
{
   foreach_list_typed_safe(nir_cf_node, node, node, list) {
      if (node->type != nir_cf_node_if)
         continue;
      nir_if *nif = nir_cf_node_as_if(node);
      coarsen_split_leading_bar_free_ifs(&nif->then_list);
      coarsen_split_leading_bar_free_ifs(&nif->else_list);
      if (!cf_list_is_empty_blocks(&nif->else_list))
         continue;
      bool in_loop = false, bad_jump = false;
      if (!cf_list_has_wg_barrier(&nif->then_list, &in_loop, false, &bad_jump))
         continue;

      /* Find the maximal prefix in nif->then_list strictly before the first collective. */
      nir_cf_node *stop_node = NULL;
      nir_instr *stop_instr = NULL;
      bool has_work = false;
      bool unsafe = false;
      foreach_list_typed(nir_cf_node, cn, node, &nif->then_list) {
         if (cn->type == nir_cf_node_block) {
            nir_block *b = nir_cf_node_as_block(cn);
            nir_foreach_instr(instr, b) {
               if (is_wg_collective(instr)) {
                  stop_instr = instr;
                  break;
               }
               if (instr->type == nir_instr_type_jump || instr->type == nir_instr_type_phi) {
                  unsafe = true;
                  break;
               }
               has_work = true;
            }
            if (stop_instr || unsafe)
               break;
         } else if (cn->type == nir_cf_node_if) {
            nir_if *sub = nir_cf_node_as_if(cn);
            bool il = false, bj = false;
            if (cf_list_has_wg_barrier(&sub->then_list, &il, false, &bj) ||
                cf_list_has_wg_barrier(&sub->else_list, &il, false, &bj)) {
               stop_node = cn;
               break;
            }
            if (coarsen_cf_node_has_jump(cn)) {
               unsafe = true;
               break;
            }
            has_work = true;
         } else if (cn->type == nir_cf_node_loop) {
            nir_loop *lp = nir_cf_node_as_loop(cn);
            bool il = false, bj = false;
            if (cf_list_has_wg_barrier(&lp->body, &il, true, &bj)) {
               stop_node = cn;
               break;
            }
            has_work = true;
         }
      }
      if (!has_work || unsafe || (!stop_instr && !stop_node))
         continue;

      /* Verify no SSA def inside the prefix escapes into the remainder of the shader. */
      struct hash_table *pfx_instrs = _mesa_pointer_hash_table_create(NULL);
      struct hash_table *pfx_ifs = _mesa_pointer_hash_table_create(NULL);
      foreach_list_typed(nir_cf_node, cn, node, &nif->then_list) {
         if (cn == stop_node)
            break;
         if (stop_instr && cn->type == nir_cf_node_block && nir_cf_node_as_block(cn) == stop_instr->block) {
            nir_foreach_instr(instr, stop_instr->block) {
               if (instr == stop_instr)
                  break;
               _mesa_hash_table_insert(pfx_instrs, instr, instr);
            }
            break;
         }
         coarsen_collect_prefix(pfx_instrs, pfx_ifs, cn);
      }
      bool escapes = false;
      hash_table_foreach(pfx_instrs, he) {
         nir_instr *pi = he->data;
         nir_def *def = nir_instr_def(pi);
         if (!def)
            continue;
         nir_foreach_use_including_if(src, def) {
            bool inside = nir_src_is_if(src)
               ? (_mesa_hash_table_search(pfx_ifs, nir_src_use_if(src)) != NULL)
               : (_mesa_hash_table_search(pfx_instrs, nir_src_use_instr(src)) != NULL);
            if (!inside) {
               escapes = true;
               break;
            }
         }
         if (escapes)
            break;
      }
      _mesa_hash_table_destroy(pfx_instrs, NULL);
      _mesa_hash_table_destroy(pfx_ifs, NULL);
      if (escapes)
         continue;

      nir_cf_list pfx_cf;
      nir_cursor end_c = stop_instr ? nir_before_instr(stop_instr) : nir_before_cf_node(stop_node);
      nir_cf_extract(&pfx_cf, nir_before_cf_list(&nif->then_list), end_c);
      nir_builder b = nir_builder_at(nir_before_cf_node(&nif->cf_node));
      nir_push_if(&b, nif->condition.ssa);
      nir_cf_reinsert(&pfx_cf, b.cursor);
      nir_pop_if(&b, NULL);
   }
}

static bool
coarsen_workgroup(nir_shader *s, const uint32_t logical[3])
{
   const uint32_t N = logical[0] * logical[1] * logical[2];
   if (N <= V3D_MAX_WG || N > MFCS_MAX_COARSEN_WG)
      return false;
   NIR_PASS(_, s, nir_lower_vars_to_ssa);
   NIR_PASS(_, s, nir_remove_dead_variables, nir_var_function_temp, NULL);
   nir_function_impl *impl = nir_shader_get_entrypoint(s);
   if (!exec_list_is_empty(&impl->locals))
      return false;

   struct coarsen_ctx cc;
   memset(&cc, 0, sizeof(cc));
   cc.s = s;
   cc.impl = impl;
   cc.L[0] = logical[0];
   cc.L[1] = logical[1];
   cc.L[2] = logical[2];
   cc.N = N;
   cc.K = (N + V3D_MAX_WG - 1u) / V3D_MAX_WG;
   cc.instr_seg = _mesa_pointer_hash_table_create(NULL);
   cc.if_seg = _mesa_pointer_hash_table_create(NULL);
   cc.demote_map = _mesa_pointer_hash_table_create(NULL);
   cc.phi_map = _mesa_pointer_hash_table_create(NULL);
   cc.k_var = nir_local_variable_create(impl, glsl_uint_type(), "coarsen_k");

   /* Lower any phis around barrier-containing ifs and loops into per-slot temps. */
   coarsen_lower_bar_phis(&cc, &impl->body, false);
   if (!cc.failed)
      coarsen_split_leading_bar_free_ifs(&impl->body);

   /* Hoist constants, undefs, and uniform workgroup-id/num-workgroups loads to
    * the entry block so they dominate every coarsened segment with zero spilling. */
   if (!cc.failed) {
      nir_block *entry = nir_start_block(impl);
      nir_foreach_block(blk, impl) {
         nir_foreach_instr_safe(instr, blk) {
            if (is_coarsen_hoistable(instr))
               nir_instr_move(nir_before_block(entry), instr);
         }
      }
      coarsen_assign_segs(&cc, &impl->body, false);
   }

   /* Find all SSA defs used in a different segment or in a barrier-containing if's condition. */
   if (!cc.failed) {
      nir_foreach_block(blk, impl) {
         nir_foreach_instr(instr, blk) {
            nir_def *def = nir_instr_def(instr);
            if (!def)
               continue;
            uint32_t dseg = lookup_seg(cc.instr_seg, instr);
            if (!dseg)
               continue;
            bool cross = false;
            nir_foreach_use_including_if(src, def) {
               uint32_t useg = nir_src_is_if(src) ? lookup_seg(cc.if_seg, nir_src_use_if(src))
                                                  : lookup_seg(cc.instr_seg, nir_src_use_instr(src));
               if (useg != dseg) {
                  cross = true;
                  break;
               }
            }
            if (cross)
               coarsen_add_demote(&cc, def, dseg);
         }
      }
   }

   if (!cc.failed) {
      coarsen_wrap_list(&cc, &impl->body);
      /* Initialise phi slot variables to undef at shader entry; per-segment demote
       * slots are initialized right before their defining segment loop above. */
      nir_builder eb = nir_builder_at(nir_before_impl(impl));
      for (uint32_t pi = 0; pi < cc.nphi_vars; pi++) {
         struct coarsen_phi_var *pv = &cc.phi_vars[pi];
         nir_def *u = nir_undef(&eb, pv->ncomp, pv->bit_size);
         unsigned mask = (1u << pv->ncomp) - 1u;
         for (uint32_t k = 0; k < cc.K; k++)
            nir_store_var(&eb, pv->slots[k], u, mask);
      }
      nir_progress(true, impl, nir_metadata_none);
      NIR_PASS(_, s, nir_opt_dce);
      NIR_PASS(_, s, nir_remove_dead_variables, nir_var_function_temp, NULL);
      NIR_PASS(_, s, nir_lower_vars_to_ssa);
      NIR_PASS(_, s, nir_opt_dce);
      NIR_PASS(_, s, nir_remove_dead_variables, nir_var_function_temp, NULL);
   }

   _mesa_hash_table_destroy(cc.instr_seg, NULL);
   _mesa_hash_table_destroy(cc.if_seg, NULL);
   _mesa_hash_table_destroy(cc.demote_map, NULL);
   _mesa_hash_table_destroy(cc.phi_map, NULL);
   free(cc.demotes);
   free(cc.phi_vars);
   return !cc.failed;
}

/* dispatchThreads: threads past the requested count must not run. */
static void
guard_grid(nir_shader *s)
{
   nir_function_impl *impl = nir_shader_get_entrypoint(s);
   nir_cf_list body;
   nir_cf_extract(&body, nir_before_impl(impl), nir_after_impl(impl));
   nir_builder b = nir_builder_at(nir_before_impl(impl));
   nir_def *gid = nir_load_global_invocation_id(&b, 32);
   nir_def *lim = param(&b, PARAM_GRID, 3);
   nir_def *in = nir_iand(&b, nir_iand(&b, nir_ult(&b, nir_channel(&b, gid, 0), nir_channel(&b, lim, 0)),
                                       nir_ult(&b, nir_channel(&b, gid, 1), nir_channel(&b, lim, 1))),
                          nir_ult(&b, nir_channel(&b, gid, 2), nir_channel(&b, lim, 2)));
   nir_push_if(&b, in);
   nir_cf_reinsert(&body, b.cursor);
   nir_pop_if(&b, NULL);
   nir_progress(true, impl, nir_metadata_none);
}

/* ---- Parallel workgroup imageblock slice flush ----------------------------
 * Apple QuartzCore AIR calls air.write_imageblock_slice_to_texture_2d inside a
 * single-thread `if (tid == 0)` guard (on Apple silicon that is a 1-instruction
 * tile DMA). Lowering it serially on thread 0 leaves 255/256 V3D threads idle
 * while 1 thread issues 1,024+ sequential shared-memory reads and DRAM writes.
 *
 * Instead:
 *   1. hoist_imageblock_flushes() runs BEFORE coarsen_workgroup (when !bounded)
 *      to lift each deferred flush (image_store with GLSL_SAMPLER_DIM_SUBPASS)
 *      out of its workgroup-uniform `if (tid == 0)` guard (directly unwrapping
 *      pure thread-0 guards with zero shared-memory overhead, or falling back
 *      to a 48-byte shared mailbox for general guarded flushes) and brackets it
 *      with workgroup barriers whenever not already present.
 *   2. coarsen_workgroup() treats marked flushes (ACCESS_COHERENT) as workgroup-
 *      collective operations outside any virtual-thread `k` loop.
 *   3. lower_imageblock_flushes() runs AFTER coarsen_workgroup with the exact
 *      physical hardware workgroup size (e.g. 256), emitting a flat parallel
 *      loop over `hw_tid = 0..phys_wg_size-1` (or zero-loop 1-pixel-per-thread
 *      when sx*sy <= phys_wg_size), hoisting mip_param once, using zero-division
 *      bitops for power-of-2 widths, and raw 64/128-bit shared->SSBO copies when
 *      imageblock and texture formats match bit-for-bit. */

static bool
extract_const_u32(nir_def *d, unsigned comp, uint32_t *out, int depth)
{
   if (!d || depth > 12 || comp >= d->num_components)
      return false;
   nir_instr *in = nir_def_instr(d);
   if (in->type == nir_instr_type_load_const) {
      nir_load_const_instr *lc = nir_instr_as_load_const(in);
      switch (lc->def.bit_size) {
      case 1:  *out = lc->value[comp].b ? 1u : 0u; return true;
      case 8:  *out = lc->value[comp].u8; return true;
      case 16: *out = lc->value[comp].u16; return true;
      case 32: *out = lc->value[comp].u32; return true;
      default: return false;
      }
   }
   if (in->type != nir_instr_type_alu)
      return false;
   nir_alu_instr *alu = nir_instr_as_alu(in);
   switch (alu->op) {
   case nir_op_mov:
   case nir_op_u2u8:
   case nir_op_u2u16:
   case nir_op_u2u32:
   case nir_op_i2i8:
   case nir_op_i2i16:
   case nir_op_i2i32:
      return extract_const_u32(alu->src[0].src.ssa, alu->src[0].swizzle[comp], out, depth + 1);
   case nir_op_vec2:
   case nir_op_vec3:
   case nir_op_vec4:
      return extract_const_u32(alu->src[comp].src.ssa, alu->src[comp].swizzle[0], out, depth + 1);
   default:
      return false;
   }
}

static bool
is_pure_nonshared_instr(const nir_instr *instr)
{
   switch (instr->type) {
   case nir_instr_type_load_const:
   case nir_instr_type_undef:
   case nir_instr_type_alu:
      return true;
   case nir_instr_type_intrinsic: {
      nir_intrinsic_op op = nir_instr_as_intrinsic(instr)->intrinsic;
      return op == nir_intrinsic_load_ubo || op == nir_intrinsic_load_workgroup_id ||
             op == nir_intrinsic_load_num_workgroups || op == nir_intrinsic_load_workgroup_size ||
             op == nir_intrinsic_nop;
   }
   default:
      return false;
   }
}

static bool
is_uniform_ssa(nir_def *d, int depth)
{
   if (!d || depth > 16)
      return false;
   nir_instr *in = nir_def_instr(d);
   if (in->type == nir_instr_type_load_const || in->type == nir_instr_type_undef)
      return true;
   if (in->type == nir_instr_type_intrinsic) {
      nir_intrinsic_instr *intr = nir_instr_as_intrinsic(in);
      switch (intr->intrinsic) {
      case nir_intrinsic_load_workgroup_id:
      case nir_intrinsic_load_num_workgroups:
      case nir_intrinsic_load_workgroup_size:
         return true;
      case nir_intrinsic_load_ubo:
         return is_uniform_ssa(intr->src[0].ssa, depth + 1) && is_uniform_ssa(intr->src[1].ssa, depth + 1);
      default:
         return false;
      }
   }
   if (in->type == nir_instr_type_alu) {
      nir_alu_instr *alu = nir_instr_as_alu(in);
      const unsigned nsrc = nir_op_infos[alu->op].num_inputs;
      for (unsigned i = 0; i < nsrc; i++)
         if (!is_uniform_ssa(alu->src[i].src.ssa, depth + 1))
            return false;
      return true;
   }
   return false;
}

/* Match scalar component of local_invocation_id (returns 0..2) or
 * local_invocation_index (returns 3), or -1 if not a local-id leaf. */
static int
match_lid_leaf(nir_def *d, unsigned swiz, int depth)
{
   if (!d || depth > 12 || swiz >= d->num_components)
      return -1;
   nir_instr *in = nir_def_instr(d);
   if (in->type == nir_instr_type_intrinsic) {
      nir_intrinsic_op op = nir_instr_as_intrinsic(in)->intrinsic;
      if (op == nir_intrinsic_load_local_invocation_id)
         return (int)swiz;
      if (op == nir_intrinsic_load_local_invocation_index)
         return 3;
      return -1;
   }
   if (in->type != nir_instr_type_alu)
      return -1;
   nir_alu_instr *alu = nir_instr_as_alu(in);
   switch (alu->op) {
   case nir_op_mov:
   case nir_op_u2u8:
   case nir_op_u2u16:
   case nir_op_u2u32:
   case nir_op_i2i8:
   case nir_op_i2i16:
   case nir_op_i2i32:
      return match_lid_leaf(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], depth + 1);
   case nir_op_vec2:
   case nir_op_vec3:
   case nir_op_vec4:
      return match_lid_leaf(alu->src[swiz].src.ssa, alu->src[swiz].swizzle[0], depth + 1);
   default:
      return -1;
   }
}

/* Match a scaled lid.y term: (lid.y * C) with 1 <= C <= 64, or (lid.y << S) with 0 <= S <= 6. */
static bool
match_scaled_lid_y(nir_def *d, unsigned swiz, int depth)
{
   if (!d || depth > 12 || swiz >= d->num_components)
      return false;
   nir_instr *in = nir_def_instr(d);
   if (in->type != nir_instr_type_alu)
      return false;
   nir_alu_instr *alu = nir_instr_as_alu(in);
   switch (alu->op) {
   case nir_op_mov:
   case nir_op_u2u16:
   case nir_op_u2u32:
   case nir_op_i2i16:
   case nir_op_i2i32:
      return match_scaled_lid_y(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], depth + 1);
   case nir_op_imul: {
      uint32_t c = 0;
      if (match_lid_leaf(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], depth + 1) == 1 &&
          extract_const_u32(alu->src[1].src.ssa, alu->src[1].swizzle[swiz], &c, depth + 1) && c >= 1 && c <= 64)
         return true;
      if (match_lid_leaf(alu->src[1].src.ssa, alu->src[1].swizzle[swiz], depth + 1) == 1 &&
          extract_const_u32(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], &c, depth + 1) && c >= 1 && c <= 64)
         return true;
      return false;
   }
   case nir_op_ishl: {
      uint32_t s = 0;
      return match_lid_leaf(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], depth + 1) == 1 &&
             extract_const_u32(alu->src[1].src.ssa, alu->src[1].swizzle[swiz], &s, depth + 1) && s <= 6;
   }
   default:
      return false;
   }
}

/* Match an expression that equals 0 iff local_id == (0, 0) (for 2D/1D workgroups, local[2] == 1). */
static bool
match_tid_zero_expr(nir_def *d, unsigned swiz, const uint32_t local[3], int depth)
{
   if (!d || depth > 12 || swiz >= d->num_components)
      return false;
   int leaf = match_lid_leaf(d, swiz, depth);
   if (leaf == 3)
      return true;
   if (leaf == 0 && local[1] == 1 && local[2] == 1)
      return true;
   if (nir_def_instr(d)->type != nir_instr_type_alu)
      return false;
   nir_alu_instr *alu = nir_instr_as_alu(nir_def_instr(d));
   switch (alu->op) {
   case nir_op_mov:
   case nir_op_u2u16:
   case nir_op_u2u32:
   case nir_op_i2i16:
   case nir_op_i2i32:
      return match_tid_zero_expr(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], local, depth + 1);
   case nir_op_ior: {
      int a = match_lid_leaf(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], depth + 1);
      int b = match_lid_leaf(alu->src[1].src.ssa, alu->src[1].swizzle[swiz], depth + 1);
      if (local[2] == 1 && ((a == 0 && b == 1) || (a == 1 && b == 0)))
         return true;
      /* 3D: or(or(x, y), z) */
      if (b == 2 && match_tid_zero_expr(alu->src[0].src.ssa, alu->src[0].swizzle[swiz],
                                        (const uint32_t[3]){ local[0], local[1], 1 }, depth + 1))
         return true;
      if (a == 2 && match_tid_zero_expr(alu->src[1].src.ssa, alu->src[1].swizzle[swiz],
                                        (const uint32_t[3]){ local[0], local[1], 1 }, depth + 1))
         return true;
      return false;
   }
   case nir_op_iadd: {
      if (local[2] != 1)
         return false;
      int a = match_lid_leaf(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], depth + 1);
      int b = match_lid_leaf(alu->src[1].src.ssa, alu->src[1].swizzle[swiz], depth + 1);
      if (a == 0 && match_scaled_lid_y(alu->src[1].src.ssa, alu->src[1].swizzle[swiz], depth + 1))
         return true;
      if (b == 0 && match_scaled_lid_y(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], depth + 1))
         return true;
      return false;
   }
   default:
      return false;
   }
}

static bool
match_lid_comp_cmp_zero(nir_def *d, unsigned swiz, bool eq, int *comp_out, int depth)
{
   if (!d || depth > 12 || nir_def_instr(d)->type != nir_instr_type_alu)
      return false;
   nir_alu_instr *alu = nir_instr_as_alu(nir_def_instr(d));
   if (alu->op == nir_op_mov)
      return match_lid_comp_cmp_zero(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], eq, comp_out, depth + 1);
   if (alu->op == nir_op_inot)
      return match_lid_comp_cmp_zero(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], !eq, comp_out, depth + 1);
   if (alu->op != (eq ? nir_op_ieq : nir_op_ine))
      return false;
   uint32_t c = 1;
   if (extract_const_u32(alu->src[1].src.ssa, alu->src[1].swizzle[swiz], &c, depth + 1) && c == 0) {
      int l = match_lid_leaf(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], depth + 1);
      if (l >= 0 && l <= 2) { *comp_out = l; return true; }
   }
   if (extract_const_u32(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], &c, depth + 1) && c == 0) {
      int l = match_lid_leaf(alu->src[1].src.ssa, alu->src[1].swizzle[swiz], depth + 1);
      if (l >= 0 && l <= 2) { *comp_out = l; return true; }
   }
   return false;
}

static bool
is_tid_zero_cond(nir_def *d, unsigned swiz, bool want_true, const uint32_t local[3], int depth)
{
   if (!d || depth > 12 || nir_def_instr(d)->type != nir_instr_type_alu)
      return false;
   nir_alu_instr *alu = nir_instr_as_alu(nir_def_instr(d));
   if (alu->op == nir_op_mov)
      return is_tid_zero_cond(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], want_true, local, depth + 1);
   if (alu->op == nir_op_inot)
      return is_tid_zero_cond(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], !want_true, local, depth + 1);
   if (alu->op == (want_true ? nir_op_ieq : nir_op_ine)) {
      uint32_t c = 1;
      if (extract_const_u32(alu->src[1].src.ssa, alu->src[1].swizzle[swiz], &c, depth + 1) && c == 0 &&
          match_tid_zero_expr(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], local, depth + 1))
         return true;
      if (extract_const_u32(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], &c, depth + 1) && c == 0 &&
          match_tid_zero_expr(alu->src[1].src.ssa, alu->src[1].swizzle[swiz], local, depth + 1))
         return true;
   }
   if (local[2] == 1 && ((want_true && alu->op == nir_op_iand) || (!want_true && alu->op == nir_op_ior))) {
      int c0 = -1, c1 = -1;
      if (match_lid_comp_cmp_zero(alu->src[0].src.ssa, alu->src[0].swizzle[swiz], want_true, &c0, depth + 1) &&
          match_lid_comp_cmp_zero(alu->src[1].src.ssa, alu->src[1].swizzle[swiz], want_true, &c1, depth + 1) &&
          ((c0 == 0 && c1 == 1) || (c0 == 1 && c1 == 0)))
         return true;
   }
   return false;
}

static void
emit_wg_shared_barrier(nir_builder *b)
{
   nir_barrier(b, .execution_scope = SCOPE_WORKGROUP, .memory_scope = SCOPE_WORKGROUP,
               .memory_semantics = NIR_MEMORY_ACQ_REL, .memory_modes = nir_var_mem_shared);
}

static bool
has_preceding_wg_barrier(nir_instr *instr)
{
   for (nir_instr *p = nir_instr_prev(instr); p; p = nir_instr_prev(p)) {
      if (is_wg_barrier(p))
         return true;
      if (!is_pure_nonshared_instr(p))
         return false;
   }
   return false;
}

/* Check if any non-trivial instruction executes after `instr` before either a
 * workgroup barrier or the end of the shader. Returns false when safe to omit
 * a trailing post-flush barrier. */
static bool
needs_post_flush_barrier(nir_instr *instr)
{
   for (nir_instr *n = nir_instr_next(instr); n; n = nir_instr_next(n)) {
      if (is_wg_barrier(n))
         return false;
      if (n->type == nir_instr_type_jump)
         return nir_instr_as_jump(n)->type != nir_jump_return;
      if (!is_pure_nonshared_instr(n))
         return true;
   }
   for (nir_cf_node *cur = &instr->block->cf_node; cur->parent; cur = cur->parent) {
      if (cur->parent->type == nir_cf_node_loop)
         return true;
      for (nir_cf_node *sib = nir_cf_node_next(cur); sib; sib = nir_cf_node_next(sib)) {
         if (sib->type == nir_cf_node_block) {
            nir_block *b = nir_cf_node_as_block(sib);
            nir_foreach_instr(n, b) {
               if (is_wg_barrier(n))
                  return false;
               if (n->type == nir_instr_type_jump)
                  return nir_instr_as_jump(n)->type != nir_jump_return;
               if (!is_pure_nonshared_instr(n))
                  return true;
            }
         } else {
            return true;
         }
      }
      if (cur->parent->type == nir_cf_node_function)
         break;
   }
   return false;
}

static bool
cf_list_is_empty_blocks(struct exec_list *list)
{
   foreach_list_typed(nir_cf_node, node, node, list) {
      if (node->type != nir_cf_node_block)
         return false;
      if (!exec_list_is_empty(&nir_cf_node_as_block(node)->instr_list))
         return false;
   }
   return true;
}

static uint32_t
cf_list_count_ib_flushes(struct exec_list *list, nir_intrinsic_instr **single_out)
{
   uint32_t cnt = 0;
   foreach_list_typed(nir_cf_node, node, node, list) {
      switch (node->type) {
      case nir_cf_node_block: {
         nir_block *b = nir_cf_node_as_block(node);
         nir_foreach_instr(instr, b) {
            if (is_ib_flush(instr)) {
               cnt++;
               if (single_out && cnt == 1)
                  *single_out = nir_instr_as_intrinsic(instr);
            }
         }
         break;
      }
      case nir_cf_node_if: {
         nir_if *nif = nir_cf_node_as_if(node);
         cnt += cf_list_count_ib_flushes(&nif->then_list, single_out);
         cnt += cf_list_count_ib_flushes(&nif->else_list, single_out);
         break;
      }
      case nir_cf_node_loop:
         cnt += cf_list_count_ib_flushes(&nir_cf_node_as_loop(node)->body, single_out);
         break;
      default:
         break;
      }
   }
   return cnt;
}

/* Check if `branch` is a single flat block with 1 imageblock flush, all other
 * instructions pure & uniform, and no SSA def escaping the block. */
static nir_intrinsic_instr *
check_pure_flush_branch(struct exec_list *branch)
{
   nir_block *only = NULL;
   foreach_list_typed(nir_cf_node, node, node, branch) {
      if (node->type != nir_cf_node_block)
         return NULL;
      if (only)
         return NULL;
      only = nir_cf_node_as_block(node);
   }
   if (!only)
      return NULL;
   nir_intrinsic_instr *flush = NULL;
   nir_foreach_instr(instr, only) {
      if (is_ib_flush(instr)) {
         if (flush)
            return NULL;
         flush = nir_instr_as_intrinsic(instr);
         continue;
      }
      if (!is_pure_nonshared_instr(instr))
         return NULL;
      nir_def *def = nir_instr_def(instr);
      if (def) {
         nir_foreach_use_including_if(src, def) {
            if (nir_src_is_if(src) || nir_src_use_instr(src)->block != only)
               return NULL;
         }
      }
   }
   return flush;
}

struct ib_hoist_ctx {
   nir_shader *s;
   uint32_t local[3];
   bool have_mailbox;
   uint32_t mailbox_base;
};

static uint32_t
ib_hoist_alloc_mailbox(struct ib_hoist_ctx *hc)
{
   if (!hc->have_mailbox) {
      hc->mailbox_base = (hc->s->info.shared_size + 15u) & ~15u;
      hc->s->info.shared_size = hc->mailbox_base + 48u;
      hc->have_mailbox = true;
   }
   return hc->mailbox_base;
}

static void
hoist_ib_flushes_list(struct ib_hoist_ctx *hc, struct exec_list *list, bool uniform_cf)
{
   if (!uniform_cf)
      return;
   foreach_list_typed_safe(nir_cf_node, node, node, list) {
      if (node->type == nir_cf_node_block) {
         nir_block *blk = nir_cf_node_as_block(node);
         nir_foreach_instr_safe(instr, blk) {
            if (!is_ib_flush(instr) || is_parallel_ib_flush(instr))
               continue;
            nir_intrinsic_instr *fl = nir_instr_as_intrinsic(instr);
            if (!has_preceding_wg_barrier(instr)) {
               nir_builder b = nir_builder_at(nir_before_instr(instr));
               emit_wg_shared_barrier(&b);
            }
            nir_intrinsic_set_access(fl, nir_intrinsic_access(fl) | ACCESS_COHERENT);
            if (needs_post_flush_barrier(instr)) {
               nir_builder b = nir_builder_at(nir_after_instr(instr));
               emit_wg_shared_barrier(&b);
            }
         }
      } else if (node->type == nir_cf_node_if) {
         nir_if *nif = nir_cf_node_as_if(node);
         bool in_loop = false, bad_jump = false;
         const bool has_bar = cf_list_has_wg_barrier(&nif->then_list, &in_loop, false, &bad_jump) ||
                              cf_list_has_wg_barrier(&nif->else_list, &in_loop, false, &bad_jump);
         if (has_bar || is_uniform_ssa(nif->condition.ssa, 0)) {
            /* Uniform outer `if`: recurse into both branches. */
            hoist_ib_flushes_list(hc, &nif->then_list, true);
            hoist_ib_flushes_list(hc, &nif->else_list, true);
            continue;
         }
         /* Barrier-free non-uniform `if` in uniform CF: check if it guards an imageblock flush. */
         nir_intrinsic_instr *fl = NULL;
         uint32_t nfl = cf_list_count_ib_flushes(&nif->then_list, &fl) +
                        cf_list_count_ib_flushes(&nif->else_list, &fl);
         if (nfl != 1 || !fl)
            continue;

         /* Fast path (Sub-case 2A): pure `if (tid == 0) { uniform prep; flush; }` with empty
          * other branch -> unwrap directly with ZERO shared-memory mailbox overhead. */
         bool unwrapped = false;
         bool flush_in_then = cf_list_is_empty_blocks(&nif->else_list);
         bool flush_in_else = !flush_in_then && cf_list_is_empty_blocks(&nif->then_list);
         if ((flush_in_then || flush_in_else) &&
             is_tid_zero_cond(nif->condition.ssa, 0, flush_in_then, hc->local, 0)) {
            struct exec_list *branch = flush_in_then ? &nif->then_list : &nif->else_list;
            nir_intrinsic_instr *pure_fl = check_pure_flush_branch(branch);
            if (pure_fl) {
               nir_block *src_blk = pure_fl->instr.block;
               nir_cursor before_if = nir_before_cf_node(&nif->cf_node);
               nir_foreach_instr_safe(bi, src_blk)
                  nir_instr_move(before_if, bi);
               nir_cf_node_remove(&nif->cf_node);
               if (!has_preceding_wg_barrier(&pure_fl->instr)) {
                  nir_builder b = nir_builder_at(nir_before_instr(&pure_fl->instr));
                  emit_wg_shared_barrier(&b);
               }
               nir_intrinsic_set_access(pure_fl, nir_intrinsic_access(pure_fl) | ACCESS_COHERENT);
               if (needs_post_flush_barrier(&pure_fl->instr)) {
                  nir_builder b = nir_builder_at(nir_after_instr(&pure_fl->instr));
                  emit_wg_shared_barrier(&b);
               }
               unwrapped = true;
            }
         }
         if (unwrapped)
            continue;

         /* General fallback (Sub-case 2B): mailbox hoist out of arbitrary uniform-CF `if`.
          * Only hoist when the flush has constant texture slot. */
         if (!nir_src_is_const(fl->src[0]))
            continue;
         const uint32_t slot = nir_src_as_uint(fl->src[0]);
         const enum pipe_format fmt = nir_intrinsic_format(fl);
         const uint32_t mb = ib_hoist_alloc_mailbox(hc);

         /* Before `if`: thread 0 zeroes active flag + barrier so any thread can safely set it. */
         {
            nir_builder pb = nir_builder_at(nir_before_cf_node(&nif->cf_node));
            nir_push_if(&pb, nir_ieq_imm(&pb, nir_load_local_invocation_index(&pb), 0));
            nir_store_shared(&pb, nir_imm_int(&pb, 0), nir_imm_int(&pb, (int)mb),
                             .align_mul = 16, .align_offset = 0, .write_mask = 1);
            nir_pop_if(&pb, NULL);
            emit_wg_shared_barrier(&pb);
         }
         /* Inside `if`: replace flush with storing descriptor into shared mailbox.
          * Layout (48 B, 16-byte aligned):
          *   +0  : active (u32 = 1)
          *   +16 : dst_sz (uvec4: dx, dy, sx, sy)
          *   +32 : uvec4(ox, oy, member_off, lod) */
         {
            nir_builder ib = nir_builder_at(nir_before_instr(&fl->instr));
            nir_def *dst_sz = fl->src[1].ssa;
            nir_def *member_off = fl->src[2].ssa;
            nir_def *orig = fl->src[3].ssa;
            nir_def *lod = fl->src[4].ssa;
            nir_def *meta = nir_vec4(&ib, nir_channel(&ib, orig, 0), nir_channel(&ib, orig, 1), member_off, lod);
            nir_store_shared(&ib, nir_imm_int(&ib, 1), nir_imm_int(&ib, (int)mb),
                             .align_mul = 16, .align_offset = 0, .write_mask = 1);
            nir_store_shared(&ib, dst_sz, nir_imm_int(&ib, (int)(mb + 16u)),
                             .align_mul = 16, .align_offset = 0, .write_mask = 0xf);
            nir_store_shared(&ib, meta, nir_imm_int(&ib, (int)(mb + 32u)),
                             .align_mul = 16, .align_offset = 0, .write_mask = 0xf);
            nir_instr_remove(&fl->instr);
         }
         /* Immediately after `if`: barrier, uniform `if (active != 0)` running parallel flush, post-barrier. */
         {
            nir_builder ab = nir_builder_at(nir_after_cf_node(&nif->cf_node));
            emit_wg_shared_barrier(&ab);
            nir_def *act = nir_load_shared(&ab, 1, 32, nir_imm_int(&ab, (int)mb),
                                           .align_mul = 16, .align_offset = 0);
            nir_push_if(&ab, nir_ine_imm(&ab, act, 0));
            nir_def *dst_sz = nir_load_shared(&ab, 4, 32, nir_imm_int(&ab, (int)(mb + 16u)),
                                              .align_mul = 16, .align_offset = 0);
            nir_def *meta = nir_load_shared(&ab, 4, 32, nir_imm_int(&ab, (int)(mb + 32u)),
                                            .align_mul = 16, .align_offset = 0);
            nir_def *orig = nir_vec4(&ab, nir_channel(&ab, meta, 0), nir_channel(&ab, meta, 1),
                                     nir_imm_int(&ab, 0), nir_imm_int(&ab, 0));
            nir_image_store(&ab, nir_imm_int(&ab, (int)slot), dst_sz, nir_channel(&ab, meta, 2),
                            orig, nir_channel(&ab, meta, 3),
                            .image_dim = GLSL_SAMPLER_DIM_SUBPASS,
                            .format = fmt,
                            .src_type = nir_type_uint32,
                            .access = ACCESS_COHERENT);
            nir_pop_if(&ab, NULL);
            emit_wg_shared_barrier(&ab);
         }
      }
      /* Loops are intentionally not entered: never hoist a workgroup barrier out of a loop. */
   }
}

static void
hoist_imageblock_flushes(nir_shader *s, const uint32_t local[3])
{
   nir_function_impl *impl = nir_shader_get_entrypoint(s);
   struct ib_hoist_ctx hc = {
      .s = s,
      .local = { local[0], local[1], local[2] },
      .have_mailbox = false,
      .mailbox_base = 0,
   };
   hoist_ib_flushes_list(&hc, &impl->body, true);
   nir_progress(true, impl, nir_metadata_none);
   NIR_PASS(_, s, nir_opt_dce);
}

static bool
decode_ib_flush_fmt(enum pipe_format fmt, unsigned *count, unsigned *bits, bool *is_float)
{
   switch (fmt) {
   case PIPE_FORMAT_R16_UINT:          *count = 1; *bits = 16; *is_float = false; return true;
   case PIPE_FORMAT_R16G16_UINT:       *count = 2; *bits = 16; *is_float = false; return true;
   case PIPE_FORMAT_R16G16B16_UINT:    *count = 3; *bits = 16; *is_float = false; return true;
   case PIPE_FORMAT_R16G16B16A16_UINT: *count = 4; *bits = 16; *is_float = false; return true;
   case PIPE_FORMAT_R32_UINT:          *count = 1; *bits = 32; *is_float = false; return true;
   case PIPE_FORMAT_R32G32_UINT:       *count = 2; *bits = 32; *is_float = false; return true;
   case PIPE_FORMAT_R32G32B32_UINT:    *count = 3; *bits = 32; *is_float = false; return true;
   case PIPE_FORMAT_R32G32B32A32_UINT: *count = 4; *bits = 32; *is_float = false; return true;
   case PIPE_FORMAT_R16_FLOAT:          *count = 1; *bits = 16; *is_float = true; return true;
   case PIPE_FORMAT_R16G16_FLOAT:       *count = 2; *bits = 16; *is_float = true; return true;
   case PIPE_FORMAT_R16G16B16_FLOAT:    *count = 3; *bits = 16; *is_float = true; return true;
   case PIPE_FORMAT_R16G16B16A16_FLOAT: *count = 4; *bits = 16; *is_float = true; return true;
   case PIPE_FORMAT_R32_FLOAT:          *count = 1; *bits = 32; *is_float = true; return true;
   case PIPE_FORMAT_R32G32_FLOAT:       *count = 2; *bits = 32; *is_float = true; return true;
   case PIPE_FORMAT_R32G32B32_FLOAT:    *count = 3; *bits = 32; *is_float = true; return true;
   case PIPE_FORMAT_R32G32B32A32_FLOAT: *count = 4; *bits = 32; *is_float = true; return true;
   default: return false;
   }
}

static void
emit_ib_pixel_copy(nir_builder *b, const struct fmt_desc *f, unsigned slot,
                   unsigned count, unsigned bits, bool is_float,
                   uint32_t ib_w, uint32_t ib_shared_base, uint32_t ib_pixel_bytes,
                   nir_def *tex_w, nir_def *tex_h, nir_def *tex_pitch, nir_def *tex_base, bool have_base,
                   nir_def *ox, nir_def *oy, bool ox_zero, bool oy_zero,
                   nir_def *dx, nir_def *dy, nir_def *member_off, bool member_zero,
                   nir_def *x, nir_def *y, nir_def *linear_i, bool linear_ib_match)
{
   nir_def *tx = nir_iadd(b, dx, x);
   nir_def *ty = nir_iadd(b, dy, y);
   nir_def *in = nir_iand(b, nir_ult(b, tx, tex_w), nir_ult(b, ty, tex_h));
   nir_push_if(b, in);
   {
      nir_def *ib_idx;
      if (linear_ib_match && linear_i) {
         ib_idx = linear_i;
      } else {
         nir_def *ix = ox_zero ? x : nir_iadd(b, ox, x);
         nir_def *iy = oy_zero ? y : nir_iadd(b, oy, y);
         ib_idx = nir_iadd(b, nir_imul_imm(b, iy, (int)ib_w), ix);
      }
      nir_def *off = nir_iadd_imm(b, nir_imul_imm(b, ib_idx, (int)ib_pixel_bytes), (int)ib_shared_base);
      if (!member_zero)
         off = nir_iadd(b, off, member_off);

      nir_def *addr = nir_iadd(b, nir_imul(b, ty, tex_pitch), nir_imul_imm(b, tx, f->bpp));
      if (have_base)
         addr = nir_iadd(b, tex_base, addr);
      nir_def *ssbo_idx = nir_imm_int(b, MFCS_TEX_SSBO_BASE + (int)slot);

      /* Raw bit-exact copy fast paths (zero f16<->f32 conversion round-trip). */
      if (count == 4 && bits == 16 && is_float && f->id == F_RGBA16F) {
         nir_def *raw = nir_load_shared(b, 2, 32, off, .align_mul = 8, .align_offset = 0);
         nir_store_ssbo(b, raw, ssbo_idx, addr, .align_mul = 8, .write_mask = 3);
      } else if (count == 4 && bits == 32 && is_float && f->id == F_RGBA32F) {
         nir_def *raw = nir_load_shared(b, 4, 32, off, .align_mul = 8, .align_offset = 0);
         nir_store_ssbo(b, raw, ssbo_idx, addr, .align_mul = 16, .write_mask = 0xf);
      } else if (count == 2 && bits == 16 && is_float && f->id == F_RG16F) {
         nir_def *raw = nir_load_shared(b, 1, 32, off, .align_mul = 4, .align_offset = 0);
         nir_store_ssbo(b, raw, ssbo_idx, addr, .align_mul = 4, .write_mask = 1);
      } else {
         const unsigned align = (count * (bits / 8)) >= 8 ? 8 : 4;
         nir_def *v = nir_load_shared(b, count, bits, off, .align_mul = align, .align_offset = 0);
         if (bits == 16)
            v = is_float ? nir_f2f32(b, v) : nir_u2u32(b, v);
         store_texel_at(b, f, ssbo_idx, addr, nir_pad_vec4(b, v));
      }
   }
   nir_pop_if(b, NULL);
}

static bool
lower_imageblock_flushes(nir_shader *s, struct lower_ctx *lc, uint32_t phys_wg_size,
                         uint32_t ib_shared_base, uint32_t ib_pixel_bytes)
{
   NIR_PASS(_, s, nir_opt_constant_folding);
   NIR_PASS(_, s, nir_opt_algebraic);

   nir_function_impl *impl = nir_shader_get_entrypoint(s);
   nir_intrinsic_instr **flushes = NULL;
   uint32_t nfl = 0, cap = 0;
   nir_foreach_block(blk, impl) {
      nir_foreach_instr(instr, blk) {
         if (is_ib_flush(instr)) {
            if (nfl == cap) {
               cap = cap ? cap * 2 : 8;
               flushes = realloc(flushes, cap * sizeof(*flushes));
            }
            flushes[nfl++] = nir_instr_as_intrinsic(instr);
         }
      }
   }
   if (!nfl) {
      free(flushes);
      return true;
   }

   const uint32_t ib_w = lc->ib_w ? lc->ib_w : 1u;
   for (uint32_t fi = 0; fi < nfl; fi++) {
      nir_intrinsic_instr *in = flushes[fi];
      const unsigned slot = nir_src_as_uint(in->src[0]);
      const struct fmt_desc *f = slot_fmt(lc, slot);
      if (!f) {
         snprintf(lc->err, lc->err_size, "texture %u (write): no texture bound or unsupported pixel format", slot);
         lc->failed = true;
         free(flushes);
         return false;
      }
      unsigned count = 4, bits = 16;
      bool is_float = true;
      if (!decode_ib_flush_fmt(nir_intrinsic_format(in), &count, &bits, &is_float)) {
         snprintf(lc->err, lc->err_size, "imageblock flush: unsupported slice format");
         lc->failed = true;
         free(flushes);
         return false;
      }

      const bool parallel = is_parallel_ib_flush(&in->instr) && phys_wg_size > 1u;
      nir_builder b = nir_builder_at(nir_before_instr(&in->instr));

      nir_def *dst_sz = in->src[1].ssa;
      nir_def *member_off = in->src[2].ssa;
      nir_def *orig = in->src[3].ssa;
      nir_def *lod = in->src[4].ssa;

      nir_def *dx = nir_channel(&b, dst_sz, 0), *dy = nir_channel(&b, dst_sz, 1);
      nir_def *sx = nir_channel(&b, dst_sz, 2), *sy = nir_channel(&b, dst_sz, 3);
      nir_def *ox = nir_channel(&b, orig, 0), *oy = nir_channel(&b, orig, 1);

      uint32_t sx_c = 0, sy_c = 0, ox_c = 0, oy_c = 0, mo_c = 0;
      const bool sx_const = extract_const_u32(dst_sz, 2, &sx_c, 0);
      const bool sy_const = extract_const_u32(dst_sz, 3, &sy_c, 0);
      const bool ox_zero = extract_const_u32(orig, 0, &ox_c, 0) && ox_c == 0;
      const bool oy_zero = extract_const_u32(orig, 1, &oy_c, 0) && oy_c == 0;
      const bool mo_zero = extract_const_u32(member_off, 0, &mo_c, 0) && mo_c == 0;
      const bool sx_pow2 = sx_const && sx_c > 0 && (sx_c & (sx_c - 1u)) == 0;
      const unsigned sx_shift = sx_pow2 ? (unsigned)__builtin_ctz(sx_c) : 0u;
      const bool linear_ib_match = ox_zero && oy_zero && sx_const && sx_c == ib_w;

      /* Hoist loop-invariant texture mip parameters once before the flush loop. */
      nir_def *pr = mip_param(&b, lc, slot, lod);
      nir_def *tex_w = nir_channel(&b, pr, 0);
      nir_def *tex_h = nir_channel(&b, pr, 1);
      nir_def *tex_pitch = nir_channel(&b, pr, 2);
      nir_def *tex_base = nir_channel(&b, pr, 3);
      const bool have_base = !def_is_const_zero(tex_base);

      if (parallel && sx_const && sy_const && (uint64_t)sx_c * sy_c <= phys_wg_size) {
         /* Fast path: every physical thread copies at most 1 pixel (zero loop overhead). */
         const uint32_t total_c = sx_c * sy_c;
         if (total_c > 0) {
            nir_def *tid = nir_load_local_invocation_index(&b);
            nir_if *guard = NULL;
            if (total_c < phys_wg_size)
               guard = nir_push_if(&b, nir_ult_imm(&b, tid, total_c));
            nir_def *x, *y;
            if (sx_pow2) {
               x = nir_iand_imm(&b, tid, (int)(sx_c - 1u));
               y = nir_ushr_imm(&b, tid, (int)sx_shift);
            } else {
               y = nir_udiv_imm(&b, tid, sx_c);
               x = nir_isub(&b, tid, nir_imul_imm(&b, y, (int)sx_c));
            }
            emit_ib_pixel_copy(&b, f, slot, count, bits, is_float, ib_w, ib_shared_base, ib_pixel_bytes,
                               tex_w, tex_h, tex_pitch, tex_base, have_base,
                               ox, oy, ox_zero, oy_zero, dx, dy, member_off, mo_zero,
                               x, y, tid, linear_ib_match);
            if (guard)
               nir_pop_if(&b, guard);
         }
      } else {
         /* Flat parallel loop (stride = phys_wg_size) or serial fallback (stride = 1). */
         nir_def *total = (sx_const && sy_const) ? nir_imm_int(&b, (int)(sx_c * sy_c)) : nir_imul(&b, sx, sy);
         nir_def *start = parallel ? nir_load_local_invocation_index(&b) : nir_imm_int(&b, 0);
         const uint32_t step = parallel ? phys_wg_size : 1u;

         nir_variable *ri = nir_local_variable_create(impl, glsl_uint_type(), "ib_i");
         nir_store_var(&b, ri, start, 1);
         nir_push_loop(&b);
         {
            nir_def *i = nir_load_var(&b, ri);
            nir_push_if(&b, nir_uge(&b, i, total));
            nir_jump(&b, nir_jump_break);
            nir_pop_if(&b, NULL);
            nir_def *x, *y;
            if (sx_pow2) {
               x = nir_iand_imm(&b, i, (int)(sx_c - 1u));
               y = nir_ushr_imm(&b, i, (int)sx_shift);
            } else if (sx_const && sx_c > 0) {
               y = nir_udiv_imm(&b, i, sx_c);
               x = nir_isub(&b, i, nir_imul_imm(&b, y, (int)sx_c));
            } else {
               y = nir_udiv(&b, i, sx);
               x = nir_isub(&b, i, nir_imul(&b, y, sx));
            }
            emit_ib_pixel_copy(&b, f, slot, count, bits, is_float, ib_w, ib_shared_base, ib_pixel_bytes,
                               tex_w, tex_h, tex_pitch, tex_base, have_base,
                               ox, oy, ox_zero, oy_zero, dx, dy, member_off, mo_zero,
                               x, y, i, linear_ib_match);
            nir_store_var(&b, ri, nir_iadd_imm(&b, i, (int)step), 1);
         }
         nir_pop_loop(&b, NULL);
      }

      nir_instr_remove(&in->instr);
   }

   free(flushes);
   nir_progress(true, impl, nir_metadata_none);
   NIR_PASS(_, s, nir_lower_vars_to_ssa);
   NIR_PASS(_, s, nir_opt_dce);
   NIR_PASS(_, s, nir_remove_dead_variables, nir_var_function_temp, NULL);
   return true;
}

/* Pack 4-byte-aligned 2x16-bit and 4x16-bit shared-memory loads/stores into
 * native 32-bit/64-bit V3D TMU transactions (1 load/store instead of 2 or 4
 * scalar 16-bit TMU round-trips, cutting TMU traffic and address register
 * pressure by 4x on half4 shared caches and imageblocks). */
static bool
pack_16bit_shared_io(nir_builder *b, nir_instr *instr, void *data)
{
   (void)data;
   if (instr->type != nir_instr_type_intrinsic)
      return false;
   nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
   if (in->intrinsic == nir_intrinsic_load_shared) {
      if (in->def.bit_size != 16 || (in->def.num_components != 2 && in->def.num_components != 4))
         return false;
      const unsigned align_mul = nir_intrinsic_align_mul(in);
      const unsigned align_off = nir_intrinsic_align_offset(in);
      const unsigned base = nir_intrinsic_base(in);
      if (align_mul < 4u || ((base + align_off) & 3u) != 0u)
         return false;
      const unsigned n32 = in->def.num_components / 2u;
      b->cursor = nir_before_instr(instr);
      nir_def *w = nir_load_shared(b, n32, 32, in->src[0].ssa, .base = base,
                                   .align_mul = align_mul, .align_offset = align_off);
      nir_def *c[4];
      nir_def *w0 = nir_channel(b, w, 0);
      c[0] = nir_unpack_32_2x16_split_x(b, w0);
      c[1] = nir_unpack_32_2x16_split_y(b, w0);
      if (n32 == 2) {
         nir_def *w1 = nir_channel(b, w, 1);
         c[2] = nir_unpack_32_2x16_split_x(b, w1);
         c[3] = nir_unpack_32_2x16_split_y(b, w1);
      }
      nir_def_replace(&in->def, nir_vec(b, c, in->def.num_components));
      return true;
   }
   if (in->intrinsic == nir_intrinsic_store_shared) {
      nir_def *val = in->src[0].ssa;
      if (val->bit_size != 16 || (val->num_components != 2 && val->num_components != 4))
         return false;
      if (nir_intrinsic_write_mask(in) != nir_component_mask(val->num_components))
         return false;
      const unsigned align_mul = nir_intrinsic_align_mul(in);
      const unsigned align_off = nir_intrinsic_align_offset(in);
      const unsigned base = nir_intrinsic_base(in);
      if (align_mul < 4u || ((base + align_off) & 3u) != 0u)
         return false;
      const unsigned n32 = val->num_components / 2u;
      b->cursor = nir_before_instr(instr);
      nir_def *w0 = nir_pack_32_2x16_split(b, nir_channel(b, val, 0), nir_channel(b, val, 1));
      nir_def *packed = n32 == 2
         ? nir_vec2(b, w0, nir_pack_32_2x16_split(b, nir_channel(b, val, 2), nir_channel(b, val, 3)))
         : w0;
      nir_store_shared(b, packed, in->src[1].ssa, .base = base,
                       .write_mask = nir_component_mask(n32),
                       .align_mul = align_mul, .align_offset = align_off);
      nir_instr_remove(instr);
      return true;
   }
   return false;
}

/* The shared-memory offsets of the [[threadgroup(n)]] buffer arguments (air2nir reads them from
 * the parameter block at MF_AIR_TG_PARAM_OFF): constants of the variant. */
struct tg_place {
   uint32_t base;
   uint32_t off[MFCS_MAX_TG_BUFFERS];
   unsigned left;
};

static bool
place_tg_buffers(nir_builder *b, nir_instr *instr, void *data)
{
   struct tg_place *tp = data;
   if (instr->type != nir_instr_type_intrinsic)
      return false;
   nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
   if (in->intrinsic != nir_intrinsic_load_ubo || in->def.bit_size != 32 || !nir_src_is_const(in->src[0]) ||
       nir_src_as_uint(in->src[0]) != MFCS_PARAM_UBO)
      return false;
   /* (the only other reads of the parameter block are mfcs's own texture parameters) */
   if (!nir_src_is_const(in->src[1]))
      return false;
   const uint64_t o = nir_src_as_uint(in->src[1]);
   if (o + 4u * in->def.num_components <= CS_PARAM_TG || o >= CS_PARAM_TG + 4u * MFCS_MAX_TG_BUFFERS)
      return false;
   if (o < CS_PARAM_TG || (o - CS_PARAM_TG) % 4u || o + 4u * in->def.num_components > CS_PARAM_TG + 4u * MFCS_MAX_TG_BUFFERS) {
      tp->left++;
      return false;
   }
   b->cursor = nir_before_instr(instr);
   nir_def *c[4];
   for (unsigned i = 0; i < in->def.num_components; i++)
      c[i] = nir_imm_int(b, (int)tp->off[(o - CS_PARAM_TG) / 4u + i]);
   nir_def_replace(&in->def, nir_vec(b, c, in->def.num_components));
   return true;
}

/* does a loop run for a different number of rounds from thread to thread? */
static bool
cf_has_uneven_loop(struct exec_list *list)   /* (nir_has_divergent_loop looks at the outermost level only) */
{
   foreach_list_typed(nir_cf_node, node, node, list) {
      if (node->type == nir_cf_node_loop) {
         nir_loop *l = nir_cf_node_as_loop(node);
         if (l->divergent_break || cf_has_uneven_loop(&l->body))
            return true;
      } else if (node->type == nir_cf_node_if) {
         nir_if *f = nir_cf_node_as_if(node);
         if (cf_has_uneven_loop(&f->then_list) || cf_has_uneven_loop(&f->else_list))
            return true;
      }
   }
   return false;
}

static bool
cs_has_uneven_loop(const nir_shader *tmpl)
{
   nir_shader *c = nir_shader_clone(NULL, tmpl);
   NIR_PASS(_, c, nir_lower_vars_to_ssa);
   bool progress;
   do {
      progress = false;
      NIR_PASS(progress, c, nir_opt_copy_prop);
      NIR_PASS(progress, c, nir_opt_remove_phis);
      NIR_PASS(progress, c, nir_opt_constant_folding);
      NIR_PASS(progress, c, nir_opt_dead_cf);
      NIR_PASS(progress, c, nir_opt_dce);
   } while (progress);
   nir_convert_to_lcssa(c, true, true);
   nir_divergence_analysis(c);
   bool yes = false;
   nir_foreach_function_impl(impl, c)
      yes = yes || cf_has_uneven_loop(&impl->body);
   ralloc_free(c);
   return yes;
}

/* A partial group's variant answers in whole groups, like a guarded one: they set how far apart the groups
 * are, and the thread's index matches threads_per_threadgroup.
 * Unlike Apple: its GPUs give threads_per_threadgroup and the index by the partial group's own size. */
static bool
lower_partial_group(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
   const uint32_t *whole = data;
   const bool index = in->intrinsic == nir_intrinsic_load_local_invocation_index;
   if (!index && in->intrinsic != nir_intrinsic_load_global_invocation_id)
      return false;
   b->cursor = nir_before_instr(&in->instr);
   nir_def *id = nir_load_local_invocation_id(b);
   if (index) {
      nir_def *row = nir_iadd(b, nir_imul_imm(b, nir_channel(b, id, 2), whole[1]), nir_channel(b, id, 1));
      id = nir_iadd(b, nir_imul_imm(b, row, whole[0]), nir_channel(b, id, 0));
   } else {
      nir_def *size = nir_imm_ivec3(b, (int)whole[0], (int)whole[1], (int)whole[2]);
      id = nir_iadd(b, nir_imul(b, nir_load_workgroup_id(b), size), id);
   }
   nir_def_replace(&in->def, nir_u2uN(b, id, in->def.bit_size));
   return true;
}

#define CS_SLICE_US 20000.0f
/* p->compile_lock held */
static struct variant *
get_variant(struct mfcs_pipeline *p, const struct variant_key *key, char *err, size_t err_size)
{
   for (struct variant *v = p->variants; v; v = v->next)
      if (!memcmp(&v->key, key, sizeof(*key))) {
         if (!v->ok)
            snprintf(err, err_size, "%s: this binding/threadgroup combination failed to compile earlier", p->name);
         return v->ok ? v : NULL;
      }
   const uint64_t lower_start = mf_perf_now_ns();
   struct variant *v = calloc(1, sizeof(*v));
   if (!v)
      return NULL;
   v->key = *key;
   v->next = p->variants;
   p->variants = v;
   p->nvariants++;

   nir_shader *s = nir_shader_clone(NULL, p->tmpl);
   NIR_PASS(_, s, nir_lower_returns);
   uint32_t tex32 = 0, exact_mem = 0;
   for (unsigned t = 0; t < MFCS_MAX_TEXTURES && t < 32; t++)
      if ((p->exact_tex_mask & (1u << t)) && key->tex_fmt[t] && tmu_inexact_format(&k_formats[key->tex_fmt[t] - 1]))
         exact_mem |= 1u << t;
   struct lower_ctx lc = {
      .tex_fmt = key->tex_fmt,
      .tex_swz = key->tex_swz,
      .smp = key->smp,
      .units = v->units,
      .fetches = &v->fetches,
      .nunits = &v->nunits,
      .tex32 = &tex32,
      .tmu_forbidden_mask = p->tex_write_mask | exact_mem | key->raster_reads,
      .max_units = MF_CS_MAX_TEXTURES,
      .ib_w = key->ib_w,
      .ib_h = key->ib_h,
      .local = { key->whole[0], key->whole[1], key->whole[2] },
      .err = err,
      .err_size = err_size,
   };
   NIR_PASS(_, s, nir_shader_instructions_pass, lower_instr, nir_metadata_none, &lc);
   if (lc.failed) {
      ralloc_free(s);
      logf_("mfcs: %s: %s", p->name, err);
      return NULL;
   }
   if (memcmp(key->local, key->whole, sizeof(key->local)))
      NIR_PASS(_, s, nir_shader_intrinsics_pass, lower_partial_group, nir_metadata_control_flow,
               (void *)key->whole);
   if (p->info.imageblock_pixel_bytes && key->ib_w && key->ib_h) {
      uint32_t ib_bytes = ((uint32_t)key->ib_w * key->ib_h * p->info.imageblock_pixel_bytes + 15u) & ~15u;
      s->info.shared_size = p->info.imageblock_shared_base + ib_bytes;
   }
   if (lc.has_ib_flush && !key->bounded) {
      /* Clean up trivial path_conditional phis and dead derefs left by
       * nir_lower_goto_ifs so uniform `if (tid == 0)` guards expose cleanly. */
      bool progress;
      do {
         progress = false;
         NIR_PASS(progress, s, nir_opt_remove_phis);
         NIR_PASS(progress, s, nir_opt_constant_folding);
         NIR_PASS(progress, s, nir_opt_dead_cf);
         NIR_PASS(progress, s, nir_opt_dce);
      } while (progress);
      NIR_PASS(_, s, nir_remove_dead_variables, nir_var_function_temp, NULL);
      hoist_imageblock_flushes(s, key->local);
   }
   if (key->bounded && !key->coarsened)
      guard_grid(s);
   if (key->coarsened) {
      if (!coarsen_workgroup(s, key->local)) {
         snprintf(err, err_size, "%s: workgroup coarsening failed (local %ux%ux%u)", p->name,
                  key->local[0], key->local[1], key->local[2]);
         ralloc_free(s);
         logf_("mfcs: %s", err);
         return NULL;
      }
      s->info.workgroup_size[0] = V3D_MAX_WG;
      s->info.workgroup_size[1] = 1;
      s->info.workgroup_size[2] = 1;
   } else {
      s->info.workgroup_size[0] = key->local[0];
      s->info.workgroup_size[1] = key->local[1];
      s->info.workgroup_size[2] = key->local[2];
   }
   if (lc.has_ib_flush) {
      const uint32_t phys_wg = s->info.workgroup_size[0] * s->info.workgroup_size[1] * s->info.workgroup_size[2];
      if (!lower_imageblock_flushes(s, &lc, phys_wg, p->info.imageblock_shared_base, p->info.imageblock_pixel_bytes)) {
         ralloc_free(s);
         logf_("mfcs: %s: %s", p->name, err);
         return NULL;
      }
   }
   if (p->info.tg_buffer_mask) {
      /* [[threadgroup(n)]] buffers: after all of the kernel's own threadgroup memory (globals,
       * imageblock, flush mailbox), in index order, at the lengths this variant is for */
      struct tg_place tp = { .base = (s->info.shared_size + 15u) & ~15u };
      uint32_t off = tp.base;
      for (unsigned n = 0; n < MFCS_MAX_TG_BUFFERS; n++) {
         tp.off[n] = off;
         off += key->tg_len[n];
      }
      s->info.shared_size = off;
      s->info.shared_memory_explicit_layout = true;
      NIR_PASS(_, s, nir_shader_instructions_pass, place_tg_buffers, nir_metadata_control_flow, &tp);
      if (tp.left) {
         snprintf(err, err_size, "%s: a threadgroup buffer offset was not resolved", p->name);
         ralloc_free(s);
         logf_("mfcs: %s", err);
         return NULL;
      }
   }
   if (s->info.shared_size > 0)
      NIR_PASS(_, s, nir_shader_instructions_pass, pack_16bit_shared_io, nir_metadata_control_flow, NULL);
   s->info.num_textures = v->nunits;
   s->info.num_images = 0;
   s->info.workgroup_size_variable = false;
   nir_validate_shader(s, "mfcs");
   v->uneven = cs_has_uneven_loop(p->tmpl);
   mf_perf_record_setup(0, mf_perf_now_ns() - lower_start);
   v->ok = mf_compute_compile(&g_dev, s, tex32, &v->cp, g_log);
   if (!v->ok) {
      snprintf(err, err_size, "%s: V3D compile failed (local %ux%ux%u)", p->name, key->local[0], key->local[1],
               key->local[2]);
      logf_("mfcs: %s", err);
      return NULL;
   }
   logf_("mfcs: %s variant #%u: local %ux%ux%u%s%s (ib %ux%u, shared %u B, tmu %u) -> %u QPU instructions%s",
         p->name, p->nvariants, key->local[0], key->local[1], key->local[2],
         key->bounded ? " bounded" : "", key->coarsened ? " coarsened" : "",
         key->ib_w, key->ib_h, v->cp.shared_size, v->nunits, v->cp.cs.qpu_count, v->uneven ? ", uneven loops" : "");
   return v;
}

/* AIR constexpr sampler bits (as the Metal compiler packs them). */
static void
decode_inline_sampler(uint64_t bits, struct sampler_key *k)
{
   static const uint8_t addr[8] = { MFCS_ADDR_CLAMP_ZERO, MFCS_ADDR_CLAMP_EDGE, MFCS_ADDR_REPEAT,
                                    MFCS_ADDR_MIRROR_REPEAT, MFCS_ADDR_CLAMP_BORDER, MFCS_ADDR_MIRROR_CLAMP_EDGE,
                                    MFCS_ADDR_CLAMP_EDGE, MFCS_ADDR_CLAMP_EDGE };
   k->used = 1;
   k->addr_s = addr[bits & 7];
   k->addr_t = addr[(bits >> 3) & 7];
   k->mag_linear = (bits >> 9) & 1;
   k->min_linear = (bits >> 11) & 1;
   k->normalized = !((bits >> 15) & 1);
   k->border = (bits >> 56) & 3;
   k->addr_r = addr[(bits >> 6) & 7];
   /* compare_func (bits 16-19, measured with the host Mac's Metal compiler: 1 less, 2 less_equal,
    * 3 greater, 4 greater_equal, 5 equal, 6 not_equal, 7 always, 8 never = the default) as
    * MTLCompareFunction (0 never, 1 less, 2 equal, 3 less_equal, 4 greater, 5 not_equal,
    * 6 greater_equal, 7 always) */
   static const uint8_t cmp[16] = { 0, 1, 3, 4, 6, 2, 5, 7, 0 };
   k->compare = cmp[(bits >> 16) & 15];
   /* MTLSamplerMipFilter: QuartzCore's variable_blur_downsample (explicit integer LOD) has 1,
    * glass_background_* (LOD log2 of the blur radius) 2 */
   k->mip = (bits >> 13) & 3;
   /* max_anisotropy(n) is n - 1 in bits 20-23, lod_clamp(min, max) half floats in bits 24-39 and
    * 40-55 (measured with the host Mac's Metal compiler: defaults 1, 0 and 65504) */
   smp_key_lod(k, _mesa_half_to_float((uint16_t)(bits >> 24)), _mesa_half_to_float((uint16_t)(bits >> 40)),
               (unsigned)((bits >> 20) & 15) + 1);
}

/* Split or coarsen the Metal threadgroup to fit V3D's 256-thread hardware workgroup limit. */
static bool
choose_local(const struct mfcs_pipeline *p, const uint32_t tpg[3], uint32_t local[3], uint8_t *coarsened)
{
   const uint32_t total = tpg[0] * tpg[1] * tpg[2];
   *coarsened = 0;
   if (total <= V3D_MAX_WG) {
      for (int i = 0; i < 3; i++)
         local[i] = tpg[i];
      return true;
   }
   if (p->retile_ok) {
      uint32_t budget = V3D_MAX_WG;
      for (int i = 0; i < 3; i++) {
         uint32_t best = 1;
         for (uint32_t d = 1; d <= tpg[i] && d <= budget; d++)
            if (tpg[i] % d == 0)
               best = d;
         local[i] = best;
         budget /= best;
      }
      return true;
   }
   if (p->coarsen_ok && total <= MFCS_MAX_COARSEN_WG) {
      for (int i = 0; i < 3; i++)
         local[i] = tpg[i];
      *coarsened = 1;
      return true;
   }
   return false;
}

/* Groups of one size: 'groups' of them from 'first' on, run by variant v. */
struct cs_box {
   uint32_t first[3], groups[3];
   struct variant *v;
};

/* The boxes of a dispatch of wg workgroups; 0: a variant failed. It is one box, except where a grid of
 * threads cuts groups that have a barrier. V3D's barrier waits for every hardware thread of the group, and
 * one whose 16 threads are all past the grid would skip it behind guard_grid(): the others wait until the
 * GPU is reset. So these run without the guard: along each axis the whole groups, then the partial one at
 * its own size. All variants are compiled before the first box runs. Groups of more than 256 threads too,
 * with a barrier or without: coarsen_workgroup() does not leave out the threads past the grid. */
static unsigned
cs_boxes(struct mfcs_pipeline *p, const struct variant_key *key, const uint32_t wg[3], const uint32_t *grid,
         struct cs_box box[8], char *err, size_t err_size)
{
   const uint32_t *tpg = key->whole;
   if (!grid || !(p->has_barrier || key->coarsened) ||
       !(grid[0] % tpg[0] || grid[1] % tpg[1] || grid[2] % tpg[2])) {
      box[0] = (struct cs_box){ .groups = { wg[0], wg[1], wg[2] }, .v = get_variant(p, key, err, err_size) };
      return box[0].v ? 1 : 0;
   }
   unsigned n = 0;
   for (unsigned partial = 0; partial < 8; partial++) {   /* bit i: the last group along axis i */
      struct variant_key k = *key;
      struct cs_box *b = &box[n];
      bool empty = false;
      k.bounded = 0;
      for (unsigned i = 0; i < 3; i++) {
         const bool last = partial >> i & 1;
         b->first[i] = last ? grid[i] / tpg[i] : 0;
         b->groups[i] = last ? 1 : grid[i] / tpg[i];
         if (last)
            k.local[i] = grid[i] % tpg[i];
         empty |= !b->groups[i] || !k.local[i];
      }
      if (empty)
         continue;
      k.coarsened = k.local[0] * k.local[1] * k.local[2] > V3D_MAX_WG;
      b->v = get_variant(p, &k, err, err_size);
      if (!b->v)
         return 0;
      n++;
   }
   return n;
}

struct shadow_cache_ent;
struct cs_shadow_ref {
   struct shadow_cache_ent *cache_ent;
   struct mf_bo *uncached_bo;
   struct mf_surface dst;
   uint32_t handle, offset, pitch, width, height, levels;
   enum mf_format format;
};

static uint32_t
tex_byte_span(const struct mfcs_texture *bt)
{
   const struct fmt_desc *fmt = fmt_lookup(bt->pixel_format);
   const uint32_t side = !fmt ? 1 : fmt->id == F_BC || fmt->id == F_ETC ? 4 : fmt->id == F_ASTC ? mf_format_block(astc_format(fmt)).height : 1;
   const uint32_t ly0 = bt->layers > 1 ? bt->layers : 1;
   /* a 4x multisample texture has twice as many rows as pixels (V3D's sample layout) */
   uint32_t span = bt->pitch * ((bt->height + side - 1) / side) * ly0 * (bt->kind == MFCS_TEX_2D_MS ? 2 : 1);
   const uint32_t lvls = bt->levels > 1 ? (bt->levels < MFCS_MAX_LEVELS ? bt->levels : MFCS_MAX_LEVELS) : 1;
   for (uint32_t l = 1; l < lvls; l++) {
      const uint32_t lh = bt->height >> l ? bt->height >> l : 1;
      const uint32_t ly = bt->kind == MFCS_TEX_3D ? (ly0 >> l ? ly0 >> l : 1) : ly0;
      if (bt->level_offset[l] >= bt->offset) {
         uint32_t end = (bt->level_offset[l] - bt->offset) + bt->level_pitch[l] * ((lh + side - 1) / side) * ly;
         if (end > span)
            span = end;
      }
   }
   return span;
}

static int shadow_acquire_and_copy_locked(const struct mfcs_texture *bt, enum mf_format mf,
                                          struct cs_shadow_ref *out, char *err, size_t err_size);
static void shadow_ref_release_locked(struct cs_shadow_ref *ref);
static void shadow_cache_invalidate_locked(uint32_t handle, uint32_t sid);
static void rp_sampler_state(struct mf_texture_binding *tb, const struct sampler_key *k);

static struct mf_bo *
wrap_bo_ex(struct mf_bo *bo, uint32_t handle, uint32_t va, uint32_t size, bool no_sync, bool no_post_sync)
{
   memset(bo, 0, sizeof(*bo));
   bo->handle = handle;
   bo->offset = va;
   bo->size = size ? size : ~0u;
   bo->no_sync = no_sync;
   bo->no_post_sync = no_post_sync;
   bo->client_mapped = handle != 0;
   return bo;
}

static struct mf_bo *
wrap_bo(struct mf_bo *bo, uint32_t handle, uint32_t va)
{
   return wrap_bo_ex(bo, handle, va, ~0u, false, false);
}

/* Split long dispatches to keep the shared compute queue responsive and avoid the
 * 500 ms GPU watchdog. For data-dependent loops, bound slice size using the peak
 * workgroup cost because an earlier slice may have done much less work. */
#define CS_SAFE_US 200000.0f
#define CS_UNEVEN_THREADS (256u * 1024u)
static bool
cs_run_sliced(const struct cs_box *box, struct mf_compute_dispatch *d, uint64_t *us, unsigned *slices)
{
   struct variant *v = box->v;
   const uint32_t nx = box->groups[0], ny = box->groups[1], nz = box->groups[2];
   const uint64_t all = (uint64_t)nx * ny * nz;
   d->pipeline = &v->cp;
   uint64_t done = 0, last = 0;
   float top = 0;   /* peak time per workgroup */
   while (done < all) {
      uint64_t want = v->us_per_wg > 0 ? (uint64_t)(CS_SLICE_US / v->us_per_wg) : all <= 4 ? all : (all + 63) / 64;
      if (last && want > last * 8)
         want = last * 8;
      if (v->uneven && all * d->pipeline->local_size[0] * d->pipeline->local_size[1] * d->pipeline->local_size[2] >= CS_UNEVEN_THREADS) {
         const uint64_t most = last ? (all + 7) / 8 : (all + 63) / 64;
         if (want > most)
            want = most;
      }
      if (v->uneven && v->peak_us > 0 && want > (uint64_t)(CS_SAFE_US / v->peak_us))
         want = (uint64_t)(CS_SAFE_US / v->peak_us);
      if (want < 1)
         want = 1;
      if (want > 1u << 22)
         want = 1u << 22;
      /* Each axis is limited to 65,535 groups. Split at row and layer boundaries. */
      const uint32_t x = (uint32_t)(done % nx), y = (uint32_t)(done / nx % ny), z = (uint32_t)(done / nx / ny);
      d->base_x = box->first[0] + x;
      d->base_y = box->first[1] + y;
      d->base_z = box->first[2] + z;
      d->wg_x = nx - x;
      d->wg_y = d->wg_z = 1;
      if (x || want < nx || nx > 65535) {
         if (want < d->wg_x)
            d->wg_x = (uint32_t)want;
         if (d->wg_x > 65535)
            d->wg_x = 65535;
      } else if (y || want < (uint64_t)nx * ny || ny > 65535) {
         d->wg_y = want / nx < ny - y ? (uint32_t)(want / nx) : ny - y;
         if (d->wg_y > 65535)
            d->wg_y = 65535;
      } else {
         const uint64_t layers = want / nx / ny;
         d->wg_y = ny;
         d->wg_z = layers < nz - z ? (uint32_t)layers : nz - z;
         if (d->wg_z > 65535)
            d->wg_z = 65535;
      }
      const uint64_t n = (uint64_t)d->wg_x * d->wg_y * d->wg_z;
      d->not_first = done != 0;
      d->not_last = done + n < all;
      ++*slices;
      if (!mf_compute_run(&g_dev, d)) {
         v->us_per_wg = v->us_per_wg > 0 ? v->us_per_wg * 8 : CS_SLICE_US;
         return false;
      }
      const uint64_t t = rp_last_job_us();
      const float per = (float)(t > 81 ? t - 80 : 1) / (float)n;   /* (submitting takes about 80 us) */
      /* Raise the cost estimate immediately, but lower it only after the entire dispatch. */
      if (per > v->us_per_wg)
         v->us_per_wg = per;
      if (per > top)
         top = per;
      if (per > v->peak_us)
         v->peak_us = per;
      *us += t;
      done += n;
      last = n;
   }
   if (top < v->us_per_wg)
      v->us_per_wg += (top - v->us_per_wg) * 0.1f;
   return true;
}

void
mfcs_log_failure(const char *what)
{
   logf_("mfcs: FAILED: %s", what);
}

int
mfcs_dispatch(struct mfcs_pipeline *p, const struct mfcs_bindings *bind, const uint32_t tgs[3],
              const uint32_t tpg[3], const uint32_t *grid, char *err, size_t err_size)
{
   err[0] = 0;
   if (!p || !g_ok) {
      snprintf(err, err_size, "mfcs: not initialised");
      return 0;
   }
   if (!tgs[0] || !tgs[1] || !tgs[2])
      return 1;
   struct variant_key key;
   memset(&key, 0, sizeof(key));
   if (!choose_local(p, tpg, key.local, &key.coarsened)) {
      snprintf(err, err_size, "%s: threadgroup %ux%ux%u exceeds 256 threads and the kernel cannot be "
               "re-tiled or coarsened%s%s", p->name, tpg[0], tpg[1], tpg[2], p->bar_in_loop ? ", barrier in a loop" : "",
               p->bar_if_phi ? ", barrier in an unsupported if" : "");
      return 0;
   }
   memcpy(key.whole, key.local, sizeof(key.whole));
   key.bounded = grid != NULL;
   if (p->info.tile_rt_mask && (!bind->imageblock_width || !bind->imageblock_height)) {
      snprintf(err, err_size, "%s: a tile function needs the tile size (imageblock_width/height)", p->name);
      return 0;
   }
   if (p->info.imageblock_pixel_bytes || p->info.tile_rt_mask) {
      uint32_t ibw = bind->imageblock_width ? bind->imageblock_width : tpg[0];
      uint32_t ibh = bind->imageblock_height ? bind->imageblock_height : tpg[1];
      if (p->info.imageblock_min_w > ibw)
         ibw = p->info.imageblock_min_w;
      if (p->info.imageblock_min_h > ibh)
         ibh = p->info.imageblock_min_h;
      if (!ibw || !ibh || ibw > 1024 || ibh > 1024) {
         snprintf(err, err_size, "%s: invalid imageblock dimensions %ux%u", p->name, ibw, ibh);
         return 0;
      }
      key.ib_w = (uint16_t)ibw;
      key.ib_h = (uint16_t)ibh;
   }
   if (p->info.tg_buffer_mask) {
      /* threadgroup buffers: the lengths bound (setThreadgroupMemoryLength:atIndex:, rounded up to
       * 16 bytes as Metal requires), at least what the argument's type needs; all of the
       * dispatch's threadgroup memory within maxThreadgroupMemoryLength */
      uint32_t own = p->tmpl->info.shared_size;
      if (p->info.imageblock_pixel_bytes && key.ib_w && key.ib_h)
         own = p->info.imageblock_shared_base +
               (((uint32_t)key.ib_w * key.ib_h * p->info.imageblock_pixel_bytes + 15u) & ~15u);
      uint32_t total = (own + 15u) & ~15u;
      for (unsigned n = 0; n < MFCS_MAX_TG_BUFFERS; n++) {
         if (!(p->info.tg_buffer_mask & (1u << n)))
            continue;
         uint32_t len = bind->threadgroup_length[n];
         if (len < p->info.tg_buffer_size[n])
            len = p->info.tg_buffer_size[n];
         if (!len) {
            snprintf(err, err_size, "%s: threadgroup buffer %u has no length (setThreadgroupMemoryLength:atIndex:%u)",
                     p->name, n, n);
            return 0;
         }
         len = (len + 15u) & ~15u;
         total += len;
         if (len > MFCS_MAX_THREADGROUP_MEMORY || total > MFCS_MAX_THREADGROUP_MEMORY) {
            snprintf(err, err_size, "%s: %u bytes of threadgroup memory (threadgroup buffer %u: %u) exceed the "
                     "device's %u (maxThreadgroupMemoryLength)", p->name, total, n, len, MFCS_MAX_THREADGROUP_MEMORY);
            return 0;
         }
         key.tg_len[n] = (uint16_t)len;
      }
   }
   const uint32_t used_tex = p->tex_read_mask | p->tex_write_mask | p->tex_query_mask;
   for (unsigned t = 0; t < MFCS_MAX_TEXTURES; t++) {
      if (!(used_tex & (1u << t)))
         continue;
      const struct mfcs_texture *bt = &bind->textures[t];
      if (!bt->handle) {
         snprintf(err, err_size, "%s: texture %u is not bound or has no GPU memory", p->name, t);
         return 0;
      }
      const struct fmt_desc *f = fmt_lookup(bt->pixel_format);
      if (!f && ((p->tex_read_mask | p->tex_write_mask) & (1u << t))) {
         snprintf(err, err_size, "%s: texture %u pixel format %u is not supported", p->name, t, bt->pixel_format);
         return 0;
      }
      if (fmt_is_tmu_only(f) && (p->tex_write_mask & (1u << t))) {
         snprintf(err, err_size, "%s: texture %u (compressed) cannot be written", p->name, t);
         return 0;
      }
      if (fmt_is_subsampled(f) && (p->tex_write_mask & (1u << t))) {
         /* as on Metal: these formats can only be read and sampled */
         snprintf(err, err_size, "%s: texture %u pixel format %u (4:2:x) cannot be written", p->name, t,
                  bt->pixel_format);
         return 0;
      }
      const uint32_t align = f ? (f->bpp > 4 ? 8 : fmt_is_subsampled(f) ? 4 : f->bpp) : 1;
      if (f && (bt->offset % align || bt->pitch % align)) {
         snprintf(err, err_size, "%s: texture %u is misaligned (offset %u, pitch %u)", p->name, t, bt->offset,
                  bt->pitch);
         return 0;
      }
      if (f && bt->levels > 1) {
         const uint32_t lvls = bt->levels < MFCS_MAX_LEVELS ? bt->levels : MFCS_MAX_LEVELS;
         for (uint32_t l = 1; l < lvls; l++) {
            if (bt->level_offset[l] < bt->offset || bt->level_offset[l] % align || bt->level_pitch[l] % align) {
               snprintf(err, err_size, "%s: texture %u mip %u is misaligned (offset %u, pitch %u)", p->name, t, l,
                        bt->level_offset[l], bt->level_pitch[l]);
               return 0;
            }
         }
      }
      const char *want = NULL;
      if (!tex_kind_ok(p->info.texture_dim[t], bt, &want)) {
         snprintf(err, err_size, "%s: texture %u is a %s texture, the kernel takes a %s texture", p->name, t,
                  tex_kind_name(bt->kind), want);
         return 0;
      }
      if (f && f->id == F_RGBA16F && ((p->tex_read_mask & ~p->tex_write_mask) & (1u << t)) &&
          prefer_raster_reads(bt, tgs, tpg, grid))
         key.raster_reads |= 1u << t;
      key.tex_fmt[t] = f ? (uint8_t)(f - k_formats + 1) : 0;
      key.tex_swz[t] = ((p->tex_read_mask | p->tex_write_mask) & (1u << t)) ? swz_norm(bt->swizzle) : 0;
      if (key.tex_swz[t] == 0xffffffffu) {
         snprintf(err, err_size, "%s: texture %u swizzle %08x is not a MTLTextureSwizzleChannels", p->name, t,
                  bt->swizzle);
         return 0;
      }
   }
   for (unsigned s = 0; s < MFCS_MAX_SAMPLERS; s++) {
      if (!(p->smp_mask & (1u << s)))
         continue;
      const struct mfcs_sampler *bs = &bind->samplers[s];
      if (!bs->valid) {
         snprintf(err, err_size, "%s: sampler %u is not bound", p->name, s);
         return 0;
      }
      struct sampler_key *k = &key.smp[s];
      k->used = 1;
      k->min_linear = bs->min_linear;
      k->mag_linear = bs->mag_linear;
      k->addr_s = bs->addr_s;
      k->addr_t = bs->addr_t;
      k->normalized = bs->normalized;
      k->border = bs->border;
      k->mip = bs->mip;
      k->addr_r = bs->addr_r;
      k->compare = bs->compare;
      smp_key_from(k, bs);
   }
   for (unsigned i = 0; i < p->info.inline_sampler_count && i < MF_AIR_MAX_INLINE_SAMPLERS; i++)
      decode_inline_sampler(p->info.inline_sampler_bits[i], &key.smp[MFCS_MAX_SAMPLERS + i]);

   uint32_t wg[3];
   for (unsigned i = 0; i < 3; i++)
      wg[i] = tgs[i] * (key.coarsened ? 1 : tpg[i] / key.local[i]);
   struct cs_box box[8];
   /* Compiling can take seconds. Other threads draw and dispatch meanwhile. */
   pthread_mutex_lock(&p->compile_lock);
   const unsigned nboxes = cs_boxes(p, &key, wg, grid, box, err, err_size);
   pthread_mutex_unlock(&p->compile_lock);
   if (!nboxes) {
      if (!err[0])
         snprintf(err, err_size, "%s: out of memory", p->name);
      return 0;
   }

   pthread_mutex_lock(&g_lock);
   // Check before pre-syncing inputs, copying textures or updating scratch.
   // Shared reads can queue without a CPU wait. The kernel still restricts
   // joint render/compute dispatch to disjoint sets of pinned allocations.
   if (g_kio_used && g_kio_used->render_pending) {
      if (!g_kio_used->queued_compute) rp_drain_locked();
      for (unsigned i = 0; i < MFCS_MAX_BUFFERS; ++i) {
         const struct mfcs_buffer *b = &bind->buffers[i];
         rp_wait_access_locked(b->handle, b->va, b->owned_bo &&
                               (p->buf_used_mask & ~p->buf_write_mask & (1u << i)));
      }
      for (unsigned i = 0; i < MFCS_MAX_TEXTURES; ++i) {
         const struct mfcs_texture *t = &bind->textures[i];
         rp_wait_access_locked(t->handle, t->va, t->owned_bo &&
                               (p->tex_read_mask & ~p->tex_write_mask & (1u << i)));
      }
   }
   struct variant *v = box[0].v;   /* (every box has the same texture units) */

   /* parameter block + setBytes data in the scratch BO */
   uint8_t *sc = g_scratch->map;
   memset(sc, 0, CS_PARAM_BYTES);
   uint32_t *pw = (uint32_t *)sc;
   for (int i = 0; i < 3; i++)
      pw[PARAM_GRID / 4 + i] = grid ? grid[i] : tgs[i] * tpg[i];
   pw[CS_PARAM_IB / 4 + 0] = key.ib_w;
   pw[CS_PARAM_IB / 4 + 1] = key.ib_h;
   for (unsigned t = 0; t < MFCS_MAX_TEXTURES; t++) {
      if (!(used_tex & (1u << t)))
         continue;
      const struct mfcs_texture *bt = &bind->textures[t];
      const uint32_t lvls = bt->levels > 1 ? (bt->levels < MFCS_MAX_LEVELS ? bt->levels : MFCS_MAX_LEVELS) : 1;
      pw[(PARAM_TEX + 16 * t) / 4 + 0] = bt->width;
      pw[(PARAM_TEX + 16 * t) / 4 + 1] = bt->height;
      pw[(PARAM_TEX + 16 * t) / 4 + 2] = uif_param(bt);
      pw[(PARAM_TEX + 16 * t) / 4 + 3] = bt->pixel_format == 543 ? 0 : lvls - 1u;
      pw[(CS_PARAM_TEX_LAYERS + 16 * t) / 4] = bt->layers > 1 ? bt->layers : 1;
      for (uint32_t l = 0; l < MFCS_MAX_LEVELS; l++) {
         const uint32_t cl = l < lvls ? l : lvls - 1u;
         const uint32_t lw = bt->width >> cl ? bt->width >> cl : 1;
         const uint32_t lh = bt->height >> cl ? bt->height >> cl : 1;
         const uint32_t lp = cl == 0 ? bt->pitch : bt->level_pitch[cl];
         const uint32_t lo = cl == 0 ? 0 : (bt->level_offset[cl] >= bt->offset ? bt->level_offset[cl] - bt->offset : 0);
         uint32_t *mp = &pw[(CS_PARAM_TEX_MIP + (t * MFCS_MAX_LEVELS + l) * 16) / 4];
         mp[0] = lw;
         mp[1] = lh;
         mp[2] = lp;
         mp[3] = lo;
      }
   }
   uint32_t sc_off = (CS_PARAM_BYTES + 255u) & ~255u;

   static struct mf_bo bos[MFCS_MAX_BUFFERS + MFCS_MAX_TEXTURES];
   struct mf_compute_dispatch d;
   memset(&d, 0, sizeof(d));
   d.ubo_bo[MFCS_PARAM_UBO] = g_scratch;
   d.ubo_offset[MFCS_PARAM_UBO] = 0;
   d.ubo_size[MFCS_PARAM_UBO] = CS_PARAM_BYTES;
   uint32_t zero_off = 0;   /* (0 is the parameter block) */
   int ok = 1;
   for (unsigned i = 0; i < MFCS_MAX_BUFFERS && ok; i++) {
      if (!(p->info.buffer_mask & (1u << i)))
         continue;
      const struct mfcs_buffer *bb = &bind->buffers[i];
      struct mf_bo *bo;
      uint32_t off, sz;
      if (bb->bytes && bb->bytes_len) {
         if (sc_off + bb->bytes_len > SCRATCH_SIZE) {
            snprintf(err, err_size, "%s: setBytes data too large (%u bytes)", p->name, bb->bytes_len);
            ok = 0;
            break;
         }
         memcpy(sc + sc_off, bb->bytes, bb->bytes_len);
         bo = g_scratch;
         off = sc_off;
         sz = bb->bytes_len;
         sc_off = (sc_off + bb->bytes_len + 255u) & ~255u;
      } else if (bb->handle) {
         bo = wrap_bo_ex(&bos[i], bb->handle, bb->va, bb->size, false, false);
         off = bb->offset;
         sz = bb->size;
      } else if (!(p->buf_write_mask & (1u << i)) && (!(p->buf_used_mask & (1u << i)) || zero_off ||
                                                      sc_off + CS_ZERO_BYTES <= SCRATCH_SIZE)) {
         /* declared but not bound (MetalPerformanceShaders does not bind what a variant leaves
          * unused): zeroes if the code has a path that reads it, as for draws */
         if ((p->buf_used_mask & (1u << i)) && !zero_off) {
            memset(sc + sc_off, 0, CS_ZERO_BYTES);
            zero_off = sc_off;
            sc_off += CS_ZERO_BYTES;
         }
         bo = g_scratch;
         off = zero_off;
         sz = CS_ZERO_BYTES;
      } else {
         snprintf(err, err_size, "%s: buffer %u is not bound", p->name, i);
         ok = 0;
         break;
      }
      /* constant buffers are UBOs, device buffers SSBOs: bind both */
      d.ubo_bo[i] = bo;
      d.ubo_offset[i] = off;
      d.ubo_size[i] = sz;
      d.ssbo_bo[i] = bo;
      d.ssbo_offset[i] = off;
      d.ssbo_size[i] = sz;
      if (bo == g_scratch && i < 64)
         d.ssbo_readonly_mask |= 1ull << i;
   }
   for (unsigned t = 0; t < MFCS_MAX_TEXTURES && ok; t++) {
      if (!((p->tex_read_mask | p->tex_write_mask) & (1u << t)))
         continue;
      const struct mfcs_texture *bt = &bind->textures[t];
      uint32_t span = tex_byte_span(bt);
      d.ssbo_bo[MFCS_TEX_SSBO_BASE + t] = wrap_bo_ex(&bos[MFCS_MAX_BUFFERS + t], bt->handle, bt->va, span,
                                                     bt->gpu_clean != 0, bt->no_post_sync != 0);
      d.ssbo_offset[MFCS_TEX_SSBO_BASE + t] = bt->offset;
      d.ssbo_size[MFCS_TEX_SSBO_BASE + t] = span;
      if (!(p->tex_write_mask & (1u << t)) && (MFCS_TEX_SSBO_BASE + t) < 64)
         d.ssbo_readonly_mask |= 1ull << (MFCS_TEX_SSBO_BASE + t);
   }
   struct mf_bo *used_wraps = NULL, **used = NULL;
   if (ok && p->info.reads_addresses && bind->used_count) {
      used_wraps = calloc(bind->used_count, sizeof(*used_wraps));
      used = calloc(bind->used_count, sizeof(*used));
      if (!used_wraps || !used) {
         snprintf(err, err_size, "out of memory");
         ok = 0;
      }
      for (uint32_t i = 0; ok && i < bind->used_count; i++)
         used[i] = wrap_bo_ex(&used_wraps[i], bind->used[i].handle, bind->used[i].va, ~0u, false, false);
      d.used = used;
      d.used_count = ok ? bind->used_count : 0;
      d.used_written = p->info.writes_addresses;
   }
   struct cs_shadow_ref cs_sh[MF_CS_MAX_TEXTURES];
   uint32_t ncs_sh = 0;
   memset(cs_sh, 0, sizeof(cs_sh));
   for (uint32_t u = 0; u < v->nunits && ok; u++) {
      const struct rp_unit *un = &v->units[u];
      const struct mfcs_texture *bt = &bind->textures[un->tex];
      const struct fmt_desc *f = fmt_lookup(bt->pixel_format);
      enum mf_format mf;
      uint8_t sw[4];
      bool is32;
      if (!bt->handle || !f || !tmu_format(f, &mf, sw, &is32)) {
         snprintf(err, err_size, "%s: texture %u format unsupported for TMU", p->name, un->tex);
         ok = 0;
         break;
      }
      const struct sampler_key *sk = un->smp == 0xff ? NULL : &key.smp[un->smp];
      const bool need_mips = sk ? sk->mip != 0 :
         !base_copy_only(v->fetches, un->tex, bind, used_tex, p->buf_write_mask);
      struct mfcs_texture bt_eff = *bt;
      if (!need_mips && bt_eff.levels > 1)
         bt_eff.levels = 1;
      const uint32_t lvls = bt_eff.levels > 1 ? bt_eff.levels : 1;
      const struct mf_surface *surf = NULL;
      for (uint32_t k = 0; k < ncs_sh; k++) {
         if (cs_sh[k].handle == bt_eff.handle && cs_sh[k].offset == bt_eff.offset && cs_sh[k].pitch == bt_eff.pitch &&
             cs_sh[k].width == bt_eff.width && cs_sh[k].height == bt_eff.height && cs_sh[k].format == mf &&
             cs_sh[k].levels == lvls) {
            surf = &cs_sh[k].dst;
            break;
         }
      }
      if (!surf) {
         if (!shadow_acquire_and_copy_locked(&bt_eff, mf, &cs_sh[ncs_sh], err, err_size)) {
            ok = 0;
            break;
         }
         surf = &cs_sh[ncs_sh++].dst;
      }
      struct mf_texture_binding *tb = &d.textures[u];
      tb->surface = surf;
      rp_sampler_state(tb, sk);
      tb->swizzle_explicit = true;
      swz_compose(sw, key.tex_swz[un->tex]);
      memcpy(tb->swizzle, sw, 4);
   }
   d.num_textures = ok ? v->nunits : 0;
   d.all_x = wg[0];
   d.all_y = wg[1];
   d.all_z = wg[2];
   uint64_t job_us = 0;
   unsigned slices = 0;
   if (ok) {
      const uint64_t t0 = mf_perf_now_ns();
      for (unsigned i = 0; i < nboxes && ok; i++) {
         v = box[i].v;
         ok = cs_run_sliced(&box[i], &d, &job_us, &slices);
      }
      if (!ok) {
         snprintf(err, err_size, "%s: CSD submit failed (kr 0x%x) in slice %u, %ux%ux%u x local %ux%ux%u, %.0f us per group",
                  p->name, rp_last_kr(), slices, d.all_x, d.all_y, d.all_z, key.local[0], key.local[1], key.local[2],
                  v->us_per_wg);
      }
      mf_perf_record_csd(mf_perf_now_ns() - t0, p->name);
   }
   for (uint32_t k = 0; k < ncs_sh; k++)
      shadow_ref_release_locked(&cs_sh[k]);
   free(used_wraps);
   free(used);
   if (ok && p->tex_write_mask) {
      for (unsigned t = 0; t < MFCS_MAX_TEXTURES; t++)
         if ((p->tex_write_mask & (1u << t)) && bind->textures[t].handle)
            shadow_cache_invalidate_locked(bind->textures[t].handle, bind->textures[t].surface_id);
   }
   if (ok && g_log) {
      logf_("mfcs: %s dispatched %ux%ux%u x local %ux%ux%u (%llu us)%s", p->name, d.all_x, d.all_y, d.all_z,
            key.local[0], key.local[1], key.local[2], (unsigned long long)job_us, slices > nboxes ? " sliced" : "");
      for (unsigned t = 0; t < MFCS_MAX_TEXTURES; t++)
         if (used_tex & (1u << t))
            logf_("mfcs:   texture %u: BO %u va 0x%x+%u %ux%u pitch %u format %u", t, bind->textures[t].handle,
                  bind->textures[t].va, bind->textures[t].offset, bind->textures[t].width, bind->textures[t].height,
                  bind->textures[t].pitch, bind->textures[t].pixel_format);
   }
   else
      logf_("mfcs: %s", err);
   pthread_mutex_unlock(&g_lock);
   return ok;
}

/* ======================================================================== *
 * Render pipelines (mfrp). See mfcs.h.
 *
 * NIR UBO index layout of a render variant (both stages share the table the
 * draw binds; QUNIFORM_UBO_ADDR unit = index + 1):
 *    0..30  vertex function [[buffer(n)]]
 *    31     parameter block: texture sizes (vertex slot t, fragment 16 + t)
 *    32..47 vertex function texture memory
 *    48..78 fragment function [[buffer(n)]]
 *    80..95 fragment function texture memory
 * ======================================================================== */

#define RP_UBO_VS_TEX 32
#define RP_UBO_FS_BUF 48
#define RP_UBO_FS_TEX 80
#define RP_NUM_UBOS 96
#define RP_PARAM_BYTES (PARAM_TEX + 16 * 2 * MFCS_MAX_TEXTURES)
_Static_assert(RP_PARAM_BYTES <= RP_MIP_TABLE, "render mip table overlaps the parameter slots");
#define RP_PARAM_BASE_VERTEX PARAM_GRID   /* render stages have no grid: int baseVertex of the draw */

/* V3D has no base-vertex system value: read the draw's baseVertex from the parameter block */
static bool
rp_lower_base_vertex(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
   (void)data;
   if (in->intrinsic != nir_intrinsic_load_base_vertex)
      return false;
   b->cursor = nir_before_instr(&in->instr);
   nir_def_replace(&in->def, param(b, RP_PARAM_BASE_VERTEX, 1));
   return true;
}

/* [[point_size]] in a point draw, as Apple's GPUs draw it (tests/mfcs/pt_capture.m): sizes
 * from 511 up, +inf and NaN make 511-pixel points; sizes below 1/16 (0 and negative ones) make
 * none. V3D takes the size from the VPM as it is, after the compiler's clamp to at least 1
 * (vir.c: nir_lower_point_size(1, 0)), so the clamp at the top is made here and a point too
 * small to cover anything is moved out of the clip volume: at x = -4w a 1-pixel point lies
 * 1.5 viewport widths left of the viewport, which bounds the clip window (mf_job_draw). Sizes
 * from 1/16 to 1 draw 1-pixel points on V3D; Apple's cover the pixel centres they enclose
 * (none, or one). Negative sizes: Apple draws a malformed square below and right of the
 * vertex; not reproduced. */
static void
rp_lower_point_size(nir_shader *vs)
{
   nir_variable *ps = nir_find_variable_with_location(vs, nir_var_shader_out, VARYING_SLOT_PSIZ);
   nir_variable *pos = nir_find_variable_with_location(vs, nir_var_shader_out, VARYING_SLOT_POS);
   if (!ps || !pos || !glsl_type_is_scalar(ps->type) || glsl_get_vector_elements(pos->type) != 4 ||
       glsl_get_bit_size(pos->type) != 32)
      return;
   nir_function_impl *impl = nir_shader_get_entrypoint(vs);
   nir_builder b = nir_builder_at(nir_after_impl(impl));
   nir_def *sz = nir_load_var(&b, ps);
   const unsigned bits = sz->bit_size;
   if (bits != 32)
      sz = nir_f2f32(&b, sz);
   sz = nir_bcsel(&b, nir_fneu(&b, sz, sz), nir_imm_float(&b, 511.0f), nir_fmin(&b, sz, nir_imm_float(&b, 511.0f)));
   nir_def *none = nir_flt_imm(&b, sz, 1.0f / 16.0f);
   nir_store_var(&b, ps, bits != 32 ? nir_f2fN(&b, sz, bits) : sz, 0x1);
   nir_def *p = nir_load_var(&b, pos);
   nir_store_var(&b, pos, nir_bcsel(&b, none, nir_imm_vec4(&b, -4.0f, -4.0f, 0.5f, 1.0f), p), 0xf);
   nir_progress(true, impl, nir_metadata_control_flow);
}

/* V3D's fragment shaders cannot write stencil. The draw is made in steps: step 0 draws everything else and
 * clears the stencil, step 1 + n draws only where bit n of the returned value is set, and sets that bit. */
static void
rp_lower_stencil(nir_shader *fs, unsigned step)
{
   nir_function_impl *impl = nir_shader_get_entrypoint(fs);
   nir_variable *var = nir_find_variable_with_location(fs, nir_var_shader_out, FRAG_RESULT_STENCIL);
   if (step && var) {
      nir_builder b = nir_builder_at(nir_after_impl(impl));
      nir_demote_if(&b, nir_ieq_imm(&b, nir_iand_imm(&b, nir_load_var(&b, var), 1u << (step - 1)), 0));
      fs->info.fs.uses_discard = true;
   }
   nir_foreach_shader_out_variable_safe(out, fs) {
      if (out != var && !step)
         continue;
      out->data.mode = nir_var_shader_temp;
      if (out->data.location != FRAG_RESULT_SAMPLE_MASK)
         fs->info.outputs_written &= ~BITFIELD64_BIT(out->data.location);
   }
   nir_progress(true, impl, nir_metadata_control_flow);
   nir_fixup_deref_modes(fs);
   NIR_PASS(_, fs, nir_lower_global_vars_to_local);
   NIR_PASS(_, fs, nir_lower_vars_to_ssa);
}

/* [[point_coord]] with its origin at the lower left corner (the render pass's pointCoordYFlipEnabled) */
static bool
rp_flip_point_coord(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
   if (in->intrinsic != nir_intrinsic_load_deref)
      return false;
   const nir_variable *var = nir_intrinsic_get_var(in, 0);
   if (!var || var->data.mode != nir_var_shader_in || var->data.location != VARYING_SLOT_PNTC || in->def.num_components != 2)
      return false;
   b->cursor = nir_after_instr(&in->instr);
   nir_def *flipped = nir_vec2(b, nir_channel(b, &in->def, 0), nir_fsub_imm(b, 1.0, nir_channel(b, &in->def, 1)));
   nir_def_rewrite_uses_after(&in->def, flipped);
   return true;
}

#define RP_ARENA_SIZE (256u << 10)
#define RP_NUM_SMP (MFCS_MAX_SAMPLERS + MF_AIR_MAX_INLINE_SAMPLERS)
#define RP_ZERO_BYTES (16u << 10)
#define RP_MAX_SHADOWS 32

static enum mf_format
rp_rt_format(uint32_t mtl, bool *ok)
{
   *ok = true;
   switch (mtl) {
   case 70:  return MF_FORMAT_RGBA8_UNORM;
   case 71:  return MF_FORMAT_RGBA8_SRGB;
   case 80:  return MF_FORMAT_BGRA8_UNORM;
   case 81:  return MF_FORMAT_BGRA8_SRGB;
   case 115: return MF_FORMAT_RGBA16F;
   case 554: return MF_FORMAT_BGR10_XR;
   case 63:  return MF_FORMAT_RG16_UINT;
   case 65:  return MF_FORMAT_RG16F;
   case 25:  return MF_FORMAT_R16F;
   case 125: return MF_FORMAT_RGBA32F;
   case 105: return MF_FORMAT_RG32F;
   case 55:  return MF_FORMAT_R32F;
   case 10:  return MF_FORMAT_R8_UNORM;
   case 30:  return MF_FORMAT_RG8_UNORM;
   case 90:  return MF_FORMAT_RGB10A2_UNORM;
   case 94:  return MF_FORMAT_BGR10A2_UNORM;
   case 92:  return MF_FORMAT_RG11B10F;
   case 93:  return MF_FORMAT_RGB9E5;
   case 40:  return MF_FORMAT_RGB565;
   case 41:  return MF_FORMAT_RGB5A1;
   case 42:  return MF_FORMAT_RGBA4;
   case 43:  return MF_FORMAT_BGR5A1;
   case 53:  return MF_FORMAT_R32_UINT;
   case 13:  return MF_FORMAT_R8_UINT;
   case 14:  return MF_FORMAT_R8_SINT;
   case 23:  return MF_FORMAT_R16_UINT;
   case 24:  return MF_FORMAT_R16_SINT;
   case 33:  return MF_FORMAT_RG8_UINT;
   case 34:  return MF_FORMAT_RG8_SINT;
   case 54:  return MF_FORMAT_R32_SINT;
   case 64:  return MF_FORMAT_RG16_SINT;
   case 73:  return MF_FORMAT_RGBA8_UINT;
   case 74:  return MF_FORMAT_RGBA8_SINT;
   case 91:  return MF_FORMAT_RGB10A2_UINT;
   case 103: return MF_FORMAT_RG32_UINT;
   case 104: return MF_FORMAT_RG32_SINT;
   case 113: return MF_FORMAT_RGBA16_UINT;
   case 114: return MF_FORMAT_RGBA16_SINT;
   case 123: return MF_FORMAT_RGBA32_UINT;
   case 124: return MF_FORMAT_RGBA32_SINT;
   case 20:  return MF_FORMAT_R16_UNORM;
   case 60:  return MF_FORMAT_RG16_UNORM;
   case 110: return MF_FORMAT_RGBA16_UNORM;
   case 12:  return MF_FORMAT_R8_SNORM;
   case 32:  return MF_FORMAT_RG8_SNORM;
   case 72:  return MF_FORMAT_RGBA8_SNORM;
   case 22:  return MF_FORMAT_R16_SNORM;
   case 62:  return MF_FORMAT_RG16_SNORM;
   case 112: return MF_FORMAT_RGBA16_SNORM;
   default:  *ok = false; return MF_FORMAT_RGBA8_UNORM;
   }
}

/* MTLVertexFormat -> attribute type and component count (0 = unsupported) */
static unsigned
rp_vertex_format(uint8_t f, uint8_t *type)
{
   switch (f) {
   case 28: *type = MF_ATTR_FLOAT; return 1;
   case 29: *type = MF_ATTR_FLOAT; return 2;
   case 30: *type = MF_ATTR_FLOAT; return 3;
   case 31: *type = MF_ATTR_FLOAT; return 4;
   case 53: *type = MF_ATTR_HALF; return 1;
   case 25: *type = MF_ATTR_HALF; return 2;
   case 26: *type = MF_ATTR_HALF; return 3;
   case 27: *type = MF_ATTR_HALF; return 4;
   case 45: *type = MF_ATTR_UBYTE; return 1;
   case 1:  *type = MF_ATTR_UBYTE; return 2;
   case 2:  *type = MF_ATTR_UBYTE; return 3;
   case 3:  *type = MF_ATTR_UBYTE; return 4;
   case 46: *type = MF_ATTR_BYTE; return 1;
   case 4:  *type = MF_ATTR_BYTE; return 2;
   case 5:  *type = MF_ATTR_BYTE; return 3;
   case 6:  *type = MF_ATTR_BYTE; return 4;
   case 47: *type = MF_ATTR_UBYTE_NORM; return 1;
   case 7:  *type = MF_ATTR_UBYTE_NORM; return 2;
   case 8:  *type = MF_ATTR_UBYTE_NORM; return 3;
   case 9:  *type = MF_ATTR_UBYTE_NORM; return 4;
   case 48: *type = MF_ATTR_BYTE_NORM; return 1;
   case 10: *type = MF_ATTR_BYTE_NORM; return 2;
   case 11: *type = MF_ATTR_BYTE_NORM; return 3;
   case 12: *type = MF_ATTR_BYTE_NORM; return 4;
   case 49: *type = MF_ATTR_USHORT; return 1;
   case 13: *type = MF_ATTR_USHORT; return 2;
   case 14: *type = MF_ATTR_USHORT; return 3;
   case 15: *type = MF_ATTR_USHORT; return 4;
   case 50: *type = MF_ATTR_SHORT; return 1;
   case 16: *type = MF_ATTR_SHORT; return 2;
   case 17: *type = MF_ATTR_SHORT; return 3;
   case 18: *type = MF_ATTR_SHORT; return 4;
   case 51: *type = MF_ATTR_USHORT_NORM; return 1;
   case 19: *type = MF_ATTR_USHORT_NORM; return 2;
   case 20: *type = MF_ATTR_USHORT_NORM; return 3;
   case 21: *type = MF_ATTR_USHORT_NORM; return 4;
   case 52: *type = MF_ATTR_SHORT_NORM; return 1;
   case 22: *type = MF_ATTR_SHORT_NORM; return 2;
   case 23: *type = MF_ATTR_SHORT_NORM; return 3;
   case 24: *type = MF_ATTR_SHORT_NORM; return 4;
   case 40: *type = MF_ATTR_INT2101010_NORM; return 4;
   case 41: *type = MF_ATTR_UINT2101010_NORM; return 4;
   case 36: *type = MF_ATTR_UINT; return 1;
   case 37: *type = MF_ATTR_UINT; return 2;
   case 38: *type = MF_ATTR_UINT; return 3;
   case 39: *type = MF_ATTR_UINT; return 4;
   case 32: *type = MF_ATTR_INT; return 1;
   case 33: *type = MF_ATTR_INT; return 2;
   case 34: *type = MF_ATTR_INT; return 3;
   case 35: *type = MF_ATTR_INT; return 4;
   default: return 0;
   }
}

/* MTLBlendFactor -> V3D_BLEND_FACTOR_* (0xff = no V3D equivalent) */
static uint8_t
rp_blend_factor(uint8_t f)
{
   static const uint8_t map[15] = {
      0 /* zero */, 1 /* one */, 2 /* src colour */, 3, 6 /* src alpha */, 7, 4 /* dst colour */, 5,
      8 /* dst alpha */, 9, 14 /* src alpha saturated */, 10 /* blend colour */, 11, 12 /* blend alpha */, 13,
   };
   return f < 15 ? map[f] : 0xff;
}

/* MTLBlendFactor -> PIPE_BLENDFACTOR_*, for blending in the shader */
static uint8_t
rp_software_blend_factor(uint8_t f)
{
   static const uint8_t map[19] = {
      PIPE_BLENDFACTOR_ZERO, PIPE_BLENDFACTOR_ONE, PIPE_BLENDFACTOR_SRC_COLOR, PIPE_BLENDFACTOR_INV_SRC_COLOR,
      PIPE_BLENDFACTOR_SRC_ALPHA, PIPE_BLENDFACTOR_INV_SRC_ALPHA, PIPE_BLENDFACTOR_DST_COLOR,
      PIPE_BLENDFACTOR_INV_DST_COLOR, PIPE_BLENDFACTOR_DST_ALPHA, PIPE_BLENDFACTOR_INV_DST_ALPHA,
      PIPE_BLENDFACTOR_SRC_ALPHA_SATURATE, PIPE_BLENDFACTOR_CONST_COLOR, PIPE_BLENDFACTOR_INV_CONST_COLOR,
      PIPE_BLENDFACTOR_CONST_ALPHA, PIPE_BLENDFACTOR_INV_CONST_ALPHA, PIPE_BLENDFACTOR_SRC1_COLOR,
      PIPE_BLENDFACTOR_INV_SRC1_COLOR, PIPE_BLENDFACTOR_SRC1_ALPHA, PIPE_BLENDFACTOR_INV_SRC1_ALPHA,
   };
   return f < 19 ? map[f] : PIPE_BLENDFACTOR_ONE;
}

/* The tile buffer keeps an alpha for some formats that have none: blending reads 1. */
static uint8_t
rp_target_blend_factor(enum mf_format format, uint8_t f)
{
   if ((format == MF_FORMAT_RG11B10F || format == MF_FORMAT_RGB565 || format == MF_FORMAT_R8_UNORM ||
        format == MF_FORMAT_RG8_UNORM) && f >= 8 && f <= 10)
      f = f == 8;
   return rp_blend_factor(f);
}

/* MTLStencilOperation -> V3D (Keep and Zero are swapped) */
static uint8_t
rp_stencil_op(uint8_t op)
{
   return op == 0 ? MF_STENCIL_KEEP : op == 1 ? MF_STENCIL_ZERO : op;
}

struct rp_stage {
   bool read_only;
   nir_shader *tmpl;
   struct blob packed;
   const struct nir_shader_compiler_options *options;
   struct mf_air_info info;
   uint32_t tex_mask, smp_mask;
   /* fragment: texture slots every access of which can go to the TMU, and the
    * argument samplers used only with such slots (their state is not compiled in) */
   uint32_t tmu_tex_mask, tmu_smp_mask;
   /* fragment: the argument samplers each such slot is sampled with (rp_canonical_key) */
   uint32_t tmu_tex_smp[MFCS_MAX_TEXTURES];
};

// Full set of resource bindings baked into the vertex shader. Both the
// speculative and final reuse decisions compare this single key.
struct vertex_bindings {
   uint8_t format[MFCS_MAX_TEXTURES];
   uint32_t swizzle[MFCS_MAX_TEXTURES];
   struct sampler_key sampler[RP_NUM_SMP];
};

/* What is known of a value that a fragment function reads from a buffer. */
enum rp_value { RP_ANY, RP_ZERO, RP_ONE_FLOAT, RP_ONE_INT };
#define RP_MAX_FIELDS 128
struct rp_field {
   uint16_t offset;
   uint8_t buffer, bytes;
};

struct rp_key {
   /* a vertex function writing [[render_target_array_index]]: 1 + the MF_GS_PRIM_* class of
    * the draw's primitives, which the layer geometry shader takes in; 0: no geometry shader */
   uint8_t layer_prim;
   /* a point draw whose vertex function writes [[point_size]] or whose fragment function reads
    * [[point_coord]]: rp_lower_point_size, FS compiled with is_points; 2 with rp_flip_point_coord */
   uint8_t points;
   uint8_t stencil_step;   /* mfrp_draw_state.stencil_step */
   uint32_t raster_fragment_mask;
   struct vertex_bindings vertex;
   uint8_t fs_tex[MFCS_MAX_TEXTURES];
   uint32_t fs_swz[MFCS_MAX_TEXTURES];   /* swz_norm; 0 = none */
   struct sampler_key fs_smp[RP_NUM_SMP];
   uint8_t fs_config_size;
   uint8_t fs_config[MFRP_MAX_CONFIG];   /* mfrp_draw_state.fs_config */
   uint8_t fs_values[RP_MAX_FIELDS / 4];   /* two bits for each mfrp_pipeline.field: enum rp_value */
};

/* A variant is compiled once, by whichever thread gets to it first: a
 * background compile thread (variants predicted at pipeline creation) or a
 * draw that needs it. Others wait for it (mfrp_pipeline.cond). */
enum rp_variant_state {
   RP_V_QUEUED,      /* waiting for a compile thread; a draw may take it over */
   RP_V_COMPILING,
   RP_V_DONE,        /* ok says whether it compiled */
};

struct rp_variant {
   struct rp_key key;
   struct mf_render_pipeline rp;
   struct rp_unit units[MF_MAX_DRAW_TEXTURES];   /* fragment TMU units */
   uint32_t nunits, tex32;
   uint32_t mip_used;   /* mip table slots the stages read (RP_MIP_TABLE): fragment t, vertex 16 + t */
   uint32_t serial;
   enum rp_variant_state state;
   pthread_t runner;   /* who compiles it (RP_V_COMPILING) */
   bool ok;
   char err[256];    /* why it failed */
   struct rp_variant *next;
};

struct mfrp_pipeline {
   char name[160];
   bool qc_fixed_position;
   bool vertex_only;   /* rasterizationEnabled NO */
   struct rp_stage vs, fs;
   bool cacheable;
   uint8_t digest[32];   /* names the translated pair on disk (rp_disk_key), if cacheable */
   struct mfrp_color_desc color[MFRP_MAX_RTS];
   enum mf_format rt_fmt[MFRP_MAX_RTS];
   uint32_t nrt;
   /* rasterSampleCount (1 or 4) and its alpha to coverage / alpha to one (struct mf_fs_ms) */
   uint32_t samples;
   struct mf_fs_ms ms;
   bool opengl, has_sample_mask;
   uint8_t sample_mask;
   float sample_coverage;
   uint8_t topology_class;       /* mfrp_pipeline_desc.topology_class */
   /* vertex attribute records, in attribute-location order */
   uint32_t nattrs;
   uint8_t attr_loc[MFRP_MAX_ATTRS], attr_type[MFRP_MAX_ATTRS], attr_comps[MFRP_MAX_ATTRS];
   uint8_t attr_buf[MFRP_MAX_ATTRS];
   uint32_t attr_off[MFRP_MAX_ATTRS];
   struct mfrp_vertex_layout layout[MFCS_MAX_BUFFERS];
   /* variants, their states and refs: under lock */
   pthread_mutex_t lock;
   pthread_cond_t cond;          /* a variant's compile finished */
   struct rp_variant *variants;
   uint32_t nvariants;
   /* mfrp_draw_state.fs_values: the places a large fragment function reads (written before RP_X_DONE), and under lock
    * the number of versions made for their values and how often draws had values without a version */
   struct rp_field field[RP_MAX_FIELDS];
   uint32_t nfields, nvalue_variants;
   struct {
      uint8_t values[RP_MAX_FIELDS / 4];
      uint32_t draws;
   } wanted[8];
   uint32_t refs;                /* the application's + one per queued compile */
   bool destroyed;               /* the application released it */
   /* defer_translation: the AIR is translated on a compile thread (xlate under lock; the
    * stages, attributes and texture masks are read only once it is RP_X_DONE). ddesc is the
    * description kept for it, with its own copies of the names and constants. Such pipelines
    * with the same description are shared (share_key, app_refs: the creators still holding it). */
   int xlate;                    /* enum rp_xlate */
   pthread_t runner;             /* who translates it (RP_X_RUNNING) */
   struct mfrp_pipeline_desc *ddesc;
   struct mfcs_constants dconst[2];
   char dname[2][128];
   char xlate_err[256];
   void *share_key;
   size_t share_key_size;
   uint32_t app_refs;
   struct mfrp_pipeline *share_next;
};

enum rp_xlate {
   RP_X_DONE = 0,     /* translated (every pipeline made without defer_translation) */
   RP_X_PENDING,      /* not translated, not queued (made, or its queued job was cancelled) */
   RP_X_QUEUED,       /* waiting for a compile thread; mfrp_draw may take it over */
   RP_X_RUNNING,
   RP_X_FAILED,       /* xlate_err says why */
};

static void
rp_scan_textures(nir_shader *s, uint32_t *tex_mask, uint32_t *smp_mask)
{
   nir_foreach_function_impl(impl, s) {
      nir_foreach_block(block, impl) {
         nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_tex)
               continue;
            nir_tex_instr *t = nir_instr_as_tex(instr);
            *tex_mask |= 1u << (t->texture_index & 31);
            if (t->op != nir_texop_txf && t->op != nir_texop_txf_ms && t->op != nir_texop_txs &&
                t->op != nir_texop_query_levels)
               *smp_mask |= 1u << (t->sampler_index & 31);
         }
      }
   }
}

/* Which fragment texture slots are only ever sampled/read in ways the TMU path
 * takes (rp_tmu_try), and which argument samplers are only used with them. */
static void
rp_scan_tmu(nir_shader *s, unsigned units, uint32_t *tex_ok, uint32_t *smp_ok, uint32_t tex_smp[MFCS_MAX_TEXTURES])
{
   uint32_t tex_bad = 0, smp_bad = 0, tex_seen = 0, smp_seen = 0;
   memset(tex_smp, 0, MFCS_MAX_TEXTURES * sizeof(tex_smp[0]));
   nir_foreach_function_impl(impl, s) {
      nir_foreach_block(block, impl) {
         nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_tex)
               continue;
            nir_tex_instr *t = nir_instr_as_tex(instr);
            const uint32_t tb = 1u << (t->texture_index & 31);
            tex_seen |= tb;
            const bool sampled = t->op == nir_texop_tex || t->op == nir_texop_txb || t->op == nir_texop_txl ||
                                 t->op == nir_texop_txd, lod = t->op == nir_texop_lod;
            if (sampled || lod) {
               smp_seen |= 1u << (t->sampler_index & 31);
               if ((t->texture_index & 31) < MFCS_MAX_TEXTURES)
                  tex_smp[t->texture_index & 31] |= 1u << (t->sampler_index & 31);
            }
            if (t->op == nir_texop_txs)
               continue;   /* size queries read the parameter block */
            const bool ok = (sampled || t->op == nir_texop_txf) && !t->is_array && !t->is_shadow &&
                            t->sampler_dim == GLSL_SAMPLER_DIM_2D && t->dest_type == nir_type_float32 &&
                            nir_tex_instr_src_index(t, nir_tex_src_offset) < 0 &&
                            nir_tex_instr_src_index(t, nir_tex_src_min_lod) < 0;
            if (!ok) {
               tex_bad |= tb;
               if (sampled || lod)
                  smp_bad |= 1u << (t->sampler_index & 31);
            }
         }
      }
   }
   /* a sampler shared with a memory-path slot keeps its full key */
   nir_foreach_function_impl(impl, s) {
      nir_foreach_block(block, impl) {
         nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_tex)
               continue;
            nir_tex_instr *t = nir_instr_as_tex(instr);
            if (tex_bad & (1u << (t->texture_index & 31)))
               smp_bad |= 1u << (t->sampler_index & 31);
         }
      }
   }
   *tex_ok = tex_seen & ~tex_bad;
   *smp_ok = smp_seen & ~smp_bad;
   /* if the units could run out, some reads would fall back to the memory
    * path, which needs the exact format: keep full keys then */
   uint32_t pairs[MF_MAX_DRAW_TEXTURES + 1], npairs = 0;
   nir_foreach_function_impl(impl, s) {
      nir_foreach_block(block, impl) {
         nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_tex || npairs > MF_MAX_DRAW_TEXTURES)
               continue;
            nir_tex_instr *t = nir_instr_as_tex(instr);
            if (!(*tex_ok & (1u << (t->texture_index & 31))) || t->op == nir_texop_txs)
               continue;
            const uint32_t pr = (t->texture_index << 8) | (t->op == nir_texop_txf ? 0xff : t->sampler_index);
            uint32_t i;
            for (i = 0; i < npairs && pairs[i] != pr; i++)
               ;
            if (i == npairs)
               pairs[npairs++] = pr;
         }
      }
   }
   if (npairs > units)
      *tex_ok = *smp_ok = 0;
}

uint32_t
mfcs_pipeline_unsampled_textures(const struct mfcs_pipeline *p)
{
   uint32_t tmu, smp, tex_smp[MFCS_MAX_TEXTURES];
   rp_scan_tmu(p->tmpl, MF_CS_MAX_TEXTURES, &tmu, &smp, tex_smp);
   return p->tex_read_mask & ~tmu;
}

/* Applications and WindowServer keep many specialized PSOs. Retain their
 * immutable translation in Mesa's compact form between variant builds.
 * Pack before publishing RP_X_DONE. Each compiler gets a private reader. */
static bool
rp_pack_template(struct rp_stage *stage)
{
   stage->options = stage->tmpl->options;
   blob_init(&stage->packed);
   nir_serialize(&stage->packed, stage->tmpl, false);
   if (stage->packed.out_of_memory)
      return false;
   ralloc_free(stage->tmpl);
   stage->tmpl = NULL;
   return true;
}

static nir_shader *
rp_clone_template(const struct rp_stage *stage)
{
   struct blob_reader reader;
   blob_reader_init(&reader, stage->packed.data, stage->packed.size);
   return nir_deserialize(NULL, stage->options, &reader);
}

int
mfrp_pipeline_arg_resource(const struct mfrp_pipeline *p, int stage, uint32_t i, struct mfcs_arg_resource *out)
{
   return arg_resource(stage ? &p->fs.info : &p->vs.info, i, out);
}

static void
rp_destroy_locked(struct mfrp_pipeline *p)
{
   if (p->variants) rp_drain_locked();
   for (struct rp_variant *v = p->variants, *n; v; v = n) {
      n = v->next;
      if (v->ok)
         mf_pipeline_destroy(&g_dev, &v->rp);
      free(v);
   }
   ralloc_free(p->vs.tmpl);
   ralloc_free(p->fs.tmpl);
   blob_finish(&p->vs.packed);
   blob_finish(&p->fs.packed);
   free(p->ddesc);
   free(p->share_key);
   pthread_cond_destroy(&p->cond);
   pthread_mutex_destroy(&p->lock);
   free(p);
}

static uint64_t
rp_now_us(void)
{
   struct timespec ts;
   clock_gettime(CLOCK_MONOTONIC, &ts);
   return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

/* drops a reference; the last one frees the pipeline */
static void
rp_unref(struct mfrp_pipeline *p)
{
   pthread_mutex_lock(&p->lock);
   const bool last = --p->refs == 0;
   pthread_mutex_unlock(&p->lock);
   if (!last)
      return;
   pthread_mutex_lock(&g_lock);
   rp_destroy_locked(p);
   pthread_mutex_unlock(&g_lock);
}

static bool rp_predict_key(const struct mfrp_pipeline *p, struct rp_key *key);
static int rp_stage_key(const struct mfrp_pipeline *p, const struct rp_stage *st, const struct mfrp_stage_bindings *b,
                        uint8_t *tex_key, uint32_t *swz_key, struct sampler_key *smp_key, const char *what, char *err,
                        size_t err_size);
static void rp_canonical_key(const struct mfrp_pipeline *p, struct rp_key *key);
static void rp_queue_compile(struct mfrp_pipeline *p, const struct rp_key *key);

_Static_assert(sizeof(struct mfrp_linked_function) == sizeof(struct mf_air_linked_function) &&
                  offsetof(struct mfrp_linked_function, bitcode) == offsetof(struct mf_air_linked_function, bitcode) &&
                  offsetof(struct mfrp_linked_function, size) == offsetof(struct mf_air_linked_function, size),
               "mfrp_linked_function mirrors mf_air_linked_function");

static const struct mf_air_constants *
rp_constants(const struct mfcs_constants *in, struct mf_air_constants *out)
{
   _Static_assert(MF_AIR_MAX_FUNCTION_CONSTANTS == 128 && MF_AIR_FC_BYTES == 16, "fc layout");
   if (!in || !(in->set[0] | in->set[1]))
      return NULL;
   memset(out, 0, sizeof(*out));
   for (unsigned i = 0; i < 128; i++)
      if ((in->set[i >> 6] >> (i & 63)) & 1ull)
         mf_air_constant_set(out, i, in->bytes[i], 16);
   return out;
}

/* deferred pipelines with the same description (mfrp_pipeline_desc.defer_translation) */
static pthread_mutex_t g_rp_share_lock = PTHREAD_MUTEX_INITIALIZER;
static struct mfrp_pipeline *g_rp_share;
/* counters (mfrp_debug_counts) and the compile thread limit (mfrp_set_compile_threads) */
static uint64_t g_rp_ntranslations, g_rp_ncompiles;
static unsigned g_rp_thread_limit;

/* The AIR of both stages translated into the pipeline's NIR templates, and what the draws need
 * from them (attributes, texture masks); false + err if it does not translate or does not fit the
 * pipeline. Runs in mfrp_pipeline_create, or on a compile thread for defer_translation. */
/* One entry per linked pair of QuartzCore stages. Never store pointers,
 * Metal resources or unresolved descriptor addresses. Only the deferred
 * (WS) path uses this cache. All sizes covered by the payload checksum. */
struct rp_disk_pair {
   uint32_t vs_size, fs_size, varying_count;
   struct mf_air_info vs, fs;
};

static bool
rp_disk_key(const struct mfrp_pipeline_desc *d, uint8_t digest[32]);

static bool
rp_disk_read(struct mfrp_pipeline *p, const uint8_t digest[32], struct mf_air_varyings *vary)
{
   size_t n = 0;
   struct rp_disk_pair *pair = mf_air_cache_read(&g_dev, digest, &n);
   if (!pair)
      return false;
   if (n <= sizeof(*pair) || !pair->vs_size || !pair->fs_size ||
       sizeof(*pair) + (size_t)pair->vs_size + pair->fs_size != n ||
       pair->vs.stage != MESA_SHADER_VERTEX || pair->fs.stage != MESA_SHADER_FRAGMENT ||
       pair->varying_count > MF_AIR_MAX_VARYINGS) {
      free(pair);
      return false;
   }
   const uint8_t *bytes = (const uint8_t *)(pair + 1);
   blob_init(&p->vs.packed);
   blob_init(&p->fs.packed);
   blob_write_bytes(&p->vs.packed, bytes, pair->vs_size);
   blob_write_bytes(&p->fs.packed, bytes + pair->vs_size, pair->fs_size);
   bool ok = !p->vs.packed.out_of_memory && !p->fs.packed.out_of_memory;
   if (ok) {
      p->vs.info = pair->vs;
      p->fs.info = pair->fs;
      vary->count = pair->varying_count;
      p->vs.options = p->fs.options = mf_nir_options(&g_dev);
      p->vs.tmpl = rp_clone_template(&p->vs);
      p->fs.tmpl = rp_clone_template(&p->fs);
      ok = p->vs.tmpl && p->fs.tmpl;
   }
   if (!ok) {
      ralloc_free(p->vs.tmpl);
      ralloc_free(p->fs.tmpl);
      memset(&p->vs.info, 0, sizeof(p->vs.info));
      memset(&p->fs.info, 0, sizeof(p->fs.info));
      p->vs.tmpl = p->fs.tmpl = NULL;
      vary->count = 0;
      blob_finish(&p->vs.packed);
      blob_finish(&p->fs.packed);
      blob_init(&p->vs.packed);
      blob_init(&p->fs.packed);
   }
   free(pair);
   return ok;
}

static void
rp_disk_write(const struct mfrp_pipeline *p, const uint8_t digest[32], uint32_t count)
{
   if (p->vs.packed.size + p->fs.packed.size > (8u << 20))
      return;
   struct rp_disk_pair pair = { .vs_size = p->vs.packed.size, .fs_size = p->fs.packed.size,
                                .varying_count = count, .vs = p->vs.info, .fs = p->fs.info };
   struct blob data;
   blob_init(&data);
   blob_write_bytes(&data, &pair, sizeof(pair));
   blob_write_bytes(&data, p->vs.packed.data, pair.vs_size);
   blob_write_bytes(&data, p->fs.packed.data, pair.fs_size);
   if (!data.out_of_memory)
      mf_air_cache_write(&g_dev, digest, data.data, data.size);
   blob_finish(&data);
}

/* A Metal render pipeline without a fragment function still tests and writes
 * depth and stencil and leaves the colour attachments alone. V3D always runs a
 * fragment shader, so it gets one that writes nothing, as v3dv does. */
static nir_shader *
rp_null_fs(struct mf_air_info *info)
{
   nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT, mf_nir_options(&g_dev), "null_fragment");
   memset(info, 0, sizeof(*info));
   info->stage = MESA_SHADER_FRAGMENT;
   return b.shader;
}

/* rasterizationEnabled NO: the vertex function runs for what it writes to buffers. Every vertex is
 * put outside the view volume, so the binner drops the primitives. */
static void
rp_outside_view(nir_shader *vs)
{
   nir_function_impl *impl = nir_shader_get_entrypoint(vs);
   nir_variable *pos = nir_find_variable_with_location(vs, nir_var_shader_out, VARYING_SLOT_POS);
   if (!pos) {
      pos = nir_variable_create(vs, nir_var_shader_out, glsl_vec4_type(), "air.position");
      pos->data.location = VARYING_SLOT_POS;
      vs->info.outputs_written |= VARYING_BIT_POS;
   }
   nir_builder b = nir_builder_at(nir_after_impl(impl));
   nir_store_var(&b, pos, nir_imm_vec4(&b, -3.0f, -3.0f, -3.0f, 1.0f), 0xf);
   nir_progress(true, impl, nir_metadata_control_flow);
}

static bool
rp_translate(struct mfrp_pipeline *p, const struct mfrp_pipeline_desc *d, char *err, size_t err_size)
{
   __atomic_fetch_add(&g_rp_ntranslations, 1, __ATOMIC_RELAXED);
   struct mf_air_varyings vary;
   memset(&vary, 0, sizeof(vary));
   /* the stages' function constants (struct mfcs_constants -> mf_air_constants) */
   struct mf_air_constants fcs[2];
   const struct mf_air_constants *vs_fc = rp_constants(d->vs_constants, &fcs[0]);
   const struct mf_air_constants *fs_fc = rp_constants(d->fs_constants, &fcs[1]);
   const uint64_t t0 = rp_now_us();
   /* Both application and deferred pipelines translate the same AIR.
    * Linked functions remain excluded by rp_disk_key. */
   p->cacheable = rp_disk_key(d, p->digest);
   const bool hit = p->cacheable && rp_disk_read(p, p->digest, &vary);
   if (!hit) {
      pthread_mutex_lock(&g_front_lock);
      p->vs.tmpl = mf_air_to_nir_linked(&g_dev, d->vs_bitcode, d->vs_size, d->vs_name, vs_fc,
                                        (const struct mf_air_linked_function *)d->vs_linked, d->vs_linked_count, false,
                                        &vary, &p->vs.info, err, err_size);
      if (p->vs.tmpl && !d->fs_bitcode)
         p->fs.tmpl = rp_null_fs(&p->fs.info);
      else if (p->vs.tmpl)
         p->fs.tmpl = mf_air_to_nir_linked(&g_dev, d->fs_bitcode, d->fs_size, d->fs_name, fs_fc,
                                           (const struct mf_air_linked_function *)d->fs_linked, d->fs_linked_count, false,
                                           &vary, &p->fs.info, err, err_size);
      pthread_mutex_unlock(&g_front_lock);
   } else {
      logf_("mfrp: AIR disk hit %s", p->name);
   }
   const uint64_t t_air = rp_now_us() - t0;
   if (!p->vs.tmpl || !p->fs.tmpl)
      return false;
   p->vertex_only = !d->rasterization_enabled;
   if (p->vertex_only)
      rp_outside_view(p->vs.tmpl);
   if (p->vs.info.stage != MESA_SHADER_VERTEX || p->fs.info.stage != MESA_SHADER_FRAGMENT) {
      snprintf(err, err_size, "%s / %s are not a vertex and a fragment function", d->vs_name, d->fs_name);
      return false;
   }
   if (d->defer_translation && (p->vs.info.arg_resource_count || p->fs.info.arg_resource_count ||
                                p->vs.info.reads_addresses || p->fs.info.reads_addresses)) {
      /* the compositor's draws do not look the textures up or list the buffers in their job */
      snprintf(err, err_size, "%s: textures or addresses in an argument buffer", p->name);
      return false;
   }
   for (unsigned i = 0; i < 8; i++) {
      if ((p->fs.info.fb_fetch_mask & (1u << i)) && (i >= MFRP_MAX_RTS || !d->color[i].pixel_format)) {
         snprintf(err, err_size, "%s reads colour attachment %u, which the pipeline does not have", d->fs_name, i);
         return false;
      }
   }
   if (p->ms.alpha_to_coverage && p->ms.alpha_to_one && (p->fs.info.render_target_mask & ~1u)) {
      /* Metal: coverage from output 0's alpha, then that alpha written as 1, the other outputs'
       * alpha kept; V3D's alpha to one is every output's or (lowered in the shader) before the
       * coverage is taken */
      snprintf(err, err_size, "%s: alpha to coverage with alpha to one and more than one colour output is not "
               "supported", d->fs_name);
      return false;
   }
   if (p->samples == 4 && p->fs.info.fb_fetch_mask) {
      /* the TLB read of a 4x tile buffer returns the four samples; which one a fragment should
       * see (and whether it runs per sample) is not worked out for Metal's programmable blending */
      snprintf(err, err_size, "%s reads colour attachments (framebuffer fetch) in a 4x multisampled pipeline, "
               "which is not supported", d->fs_name);
      return false;
   }
   if (p->vs.info.vertex_input_mask) {
      if (!d->has_vertex_desc) {
         snprintf(err, err_size, "%s has [[stage_in]] attributes but the pipeline has no vertex descriptor",
                  d->vs_name);
         return false;
      }
      for (unsigned loc = 0; loc < MFRP_MAX_ATTRS; loc++) {
         if (!(p->vs.info.vertex_input_mask & (1u << loc)))
            continue;
         const struct mfrp_vertex_attr *a = &d->attr[loc];
         uint8_t type = 0;
         const unsigned comps = rp_vertex_format(a->format, &type);
         if (!comps || a->buffer >= MFCS_MAX_BUFFERS) {
            snprintf(err, err_size, "vertex attribute %u: format %u is not supported", loc, a->format);
            return false;
         }
         if (d->layout[a->buffer].step_function == 0) {
            snprintf(err, err_size, "vertex attribute %u: constant step function is not supported", loc);
            return false;
         }
         const unsigned n = p->nattrs++;
         p->attr_loc[n] = (uint8_t)loc;
         /* The integer formats can feed either integer or floating-point shader inputs.
          * The latter need numeric conversion without normalization. */
         static const uint8_t scaled[] = {
            [MF_ATTR_UBYTE] = MF_ATTR_UBYTE_SCALED,   [MF_ATTR_BYTE] = MF_ATTR_BYTE_SCALED,
            [MF_ATTR_USHORT] = MF_ATTR_USHORT_SCALED, [MF_ATTR_SHORT] = MF_ATTR_SHORT_SCALED,
            [MF_ATTR_UINT] = MF_ATTR_UINT_SCALED,     [MF_ATTR_INT] = MF_ATTR_INT_SCALED,
         };
         if (type < ARRAY_SIZE(scaled) && scaled[type]) {
            nir_variable *input = nir_find_variable_with_location(p->vs.tmpl, nir_var_shader_in,
                                                                   VERT_ATTRIB_GENERIC0 + loc);
            if (input && glsl_get_base_type(input->type) == GLSL_TYPE_FLOAT)
               type = scaled[type];
         }
         p->attr_type[n] = type;
         p->attr_comps[n] = (uint8_t)comps;
         p->attr_buf[n] = a->buffer;
         p->attr_off[n] = a->offset;
      }
   }
   /* These 26B131 vertex shaders always return buffer(2)'s float4x4 times
    * attribute(0) as position. Only trust the inspected AIR, never a shader
    * name or a guessed layout. */
   static const struct {
      const char *name;
      uint32_t size;
      uint8_t digest[32];
   } fixed_position[] = {
      { "fixed_vert_lph_spc", 11536, {
         0x2f, 0x96, 0xbd, 0xab, 0x73, 0xe9, 0x05, 0x34, 0x35, 0x7d, 0x2b, 0xdd, 0x96, 0x98, 0x9d, 0xd4,
         0x06, 0xd5, 0x0d, 0x1d, 0xe3, 0x59, 0xe9, 0x54, 0x48, 0x33, 0xbd, 0x01, 0xc7, 0x0e, 0xcc, 0xb6 } },
      { "variable_blur_vert_lph", 3952, {
         0x58, 0x45, 0xf0, 0x5c, 0x46, 0x83, 0xa0, 0x10, 0xe5, 0x1d, 0x05, 0xdf, 0xdb, 0xc2, 0x03, 0xdd,
         0x43, 0x2c, 0x21, 0xa3, 0x8f, 0x3f, 0x43, 0xb7, 0x19, 0xf1, 0xe0, 0x0a, 0x1f, 0x24, 0xb2, 0x3d } },
   };
   if (d->vs_bitcode && !d->vs_linked_count && d->vs_name &&
       p->nattrs && p->attr_loc[0] == 0 && d->attr[0].format == 31 && d->attr[0].buffer == 1 &&
       d->attr[0].offset == 0 && d->layout[1].stride == 48 && d->layout[1].step_function == 1 &&
       d->layout[1].step_rate == 1 && (p->vs.info.buffer_mask & 4)) {
      for (unsigned i = 0; i < ARRAY_SIZE(fixed_position); i++) {
         if (d->vs_size != fixed_position[i].size || strcmp(d->vs_name, fixed_position[i].name))
            continue;
         struct mesa_blake3 hash;
         uint8_t digest[32];
         _mesa_blake3_init(&hash);
         _mesa_blake3_update(&hash, d->vs_bitcode, d->vs_size);
         _mesa_blake3_final(&hash, digest);
         p->qc_fixed_position = !memcmp(digest, fixed_position[i].digest, sizeof(digest));
      }
   }
   // Capture before the translated templates are released on either
   // a cache hit or a fresh translation. Stores and atomics set this flag.
   p->vs.read_only = !p->vs.tmpl->info.writes_memory;
   p->fs.read_only = !p->fs.tmpl->info.writes_memory;
   rp_scan_textures(p->vs.tmpl, &p->vs.tex_mask, &p->vs.smp_mask);
   rp_scan_textures(p->fs.tmpl, &p->fs.tex_mask, &p->fs.smp_mask);
   rp_scan_tmu(p->fs.tmpl, MF_MAX_DRAW_TEXTURES, &p->fs.tmu_tex_mask, &p->fs.tmu_smp_mask, p->fs.tmu_tex_smp);
   logf_("mfrp: pipeline %s: VS %u / FS %u LLVM instructions, %u varyings, RTs %u, buffers vs 0x%x fs 0x%x, "
         "textures vs 0x%x fs 0x%x, fb fetch 0x%x, attributes %u (AIR translated in %llu ms)", p->name,
         p->vs.info.instructions, p->fs.info.instructions, vary.count, p->nrt, p->vs.info.buffer_mask,
         p->fs.info.buffer_mask, p->vs.tex_mask, p->fs.tex_mask, p->fs.info.fb_fetch_mask, p->nattrs,
         (unsigned long long)(t_air / 1000));
   if (hit) {
      ralloc_free(p->vs.tmpl);
      ralloc_free(p->fs.tmpl);
      p->vs.tmpl = p->fs.tmpl = NULL;
      return true;
   }
   if (!rp_pack_template(&p->vs) || !rp_pack_template(&p->fs)) {
      snprintf(err, err_size, "out of memory storing translated shader");
      return false;
   }
   if (p->cacheable)
      rp_disk_write(p, p->digest, vary.count);
   return true;
}

static struct mfrp_pipeline *rp_deferred_create(struct mfrp_pipeline *p, const struct mfrp_pipeline_desc *d, char *err,
                                                size_t err_size);

struct mfrp_pipeline *
mfrp_pipeline_create(const struct mfrp_pipeline_desc *d, char *err, size_t err_size)
{
   err[0] = 0;
   if (!g_ok) {
      snprintf(err, err_size, "GPU back end not initialised");
      return NULL;
   }
   struct mfrp_pipeline_desc vertex_only;
   if (!d->rasterization_enabled && d->fs_bitcode) {
      vertex_only = *d;
      vertex_only.fs_bitcode = NULL;
      d = &vertex_only;
   }
   if (d->sample_count > 1 && d->sample_count != 4) {
      snprintf(err, err_size, "%u samples per pixel: V3D rasterises 1 or 4 (rasterSampleCount)", d->sample_count);
      return NULL;
   }
   struct mfrp_pipeline *p = calloc(1, sizeof(*p));
   if (!p) {
      snprintf(err, err_size, "out of memory");
      return NULL;
   }
   snprintf(p->name, sizeof(p->name), "%s+%s", d->vs_name, d->fs_bitcode ? d->fs_name : "-");
   pthread_mutex_init(&p->lock, NULL);
   pthread_cond_init(&p->cond, NULL);
   p->refs = 1;
   p->samples = d->sample_count == 4 ? 4 : 1;
   p->ms.msaa = p->samples == 4;
   p->topology_class = d->topology_class;
   p->ms.alpha_to_coverage = p->ms.msaa && d->alpha_to_coverage;
   p->ms.alpha_to_one = d->alpha_to_one != 0;
   p->ms.logic_op = d->logic_op;
   p->opengl = d->opengl;
   p->has_sample_mask = p->ms.msaa && d->has_sample_mask;
   p->sample_mask = d->sample_mask;
   p->sample_coverage = d->sample_coverage;
   for (unsigned i = 0; i < MFRP_MAX_RTS; i++) {
      p->color[i] = d->color[i];
      if (!d->fs_bitcode)
         p->color[i].blend = p->color[i].write_mask = 0;
      if (!d->color[i].pixel_format)
         continue;
      bool ok;
      p->rt_fmt[i] = rp_rt_format(d->color[i].pixel_format, &ok);
      if (!ok) {
         snprintf(err, err_size, "colour attachment %u: pixel format %u is not supported as a render target", i,
                  d->color[i].pixel_format);
         free(p);
         return NULL;
      }
      if (p->rt_fmt[i] == MF_FORMAT_BGR10_XR &&
          (i || p->samples != 1 || d->color[i].blend || p->ms.alpha_to_one)) {
         snprintf(err, err_size, "BGR10_XR requires single-sample colour 0 without fixed blending or alpha-to-one");
         free(p);
         return NULL;
      }
      const struct mfrp_color_desc *c = &d->color[i];
      if (c->blend && (c->src_rgb > 18 || c->dst_rgb > 18 || c->src_a > 18 || c->dst_a > 18 || c->op_rgb > 4 ||
                       c->op_a > 4)) {
         snprintf(err, err_size, "colour attachment %u: unknown blend factor or operation", i);
         free(p);
         return NULL;
      }
      /* a tile with one or two half floats does not get the source alpha either */
      const bool no_alpha = (p->rt_fmt[i] == MF_FORMAT_R16F || p->rt_fmt[i] == MF_FORMAT_RG16F) &&
                            (c->src_rgb == 4 || c->src_rgb == 5 || c->dst_rgb == 4 || c->dst_rgb == 5);
      p->ms.software_blend |= p->color[i].blend && (!mf_format_blends(p->rt_fmt[i]) || no_alpha || c->src_rgb > 14 ||
                                                    c->dst_rgb > 14 || c->src_a > 14 || c->dst_a > 14);
      p->nrt = i + 1;
   }
   for (unsigned i = 0; p->ms.software_blend && i < p->nrt; i++) {
      const struct mfrp_color_desc *c = &p->color[i];
      const bool on = c->blend;
      p->ms.blend[i].src_rgb = on ? rp_software_blend_factor(c->src_rgb) : PIPE_BLENDFACTOR_ONE;
      p->ms.blend[i].dst_rgb = on ? rp_software_blend_factor(c->dst_rgb) : PIPE_BLENDFACTOR_ZERO;
      p->ms.blend[i].op_rgb = on ? c->op_rgb : PIPE_BLEND_ADD;   /* MTLBlendOperation has the same order */
      p->ms.blend[i].src_a = on ? rp_software_blend_factor(c->src_a) : PIPE_BLENDFACTOR_ONE;
      p->ms.blend[i].dst_a = on ? rp_software_blend_factor(c->dst_a) : PIPE_BLENDFACTOR_ZERO;
      p->ms.blend[i].op_a = on ? c->op_a : PIPE_BLEND_ADD;
   }
   memcpy(p->layout, d->layout, sizeof(p->layout));

   if (d->defer_translation && d->fs_bitcode) {
      /* translated on a compile thread (mfrp_draw_ready queues it again if it is cancelled) */
      if (d->vs_linked_count || d->fs_linked_count) {
         snprintf(err, err_size, "linked functions are not taken with deferred translation");
         free(p);
         return NULL;
      }
      return rp_deferred_create(p, d, err, err_size);
   }
   if (!rp_translate(p, d, err, err_size))
      goto fail;
   /* Applications can create entire libraries of unused PSOs at login.
    * Validate AIR now, but build only variants requested by draw_ready
    * or rp_get_variant. WindowServer retains its deferred worker. */
   return p;

fail:
   logf_("mfrp: pipeline %s refused: %s", p->name, err);
   pthread_mutex_lock(&g_lock);
   rp_destroy_locked(p);
   pthread_mutex_unlock(&g_lock);
   return NULL;
}

void
mfrp_pipeline_destroy(struct mfrp_pipeline *p)
{
   if (!p)
      return;
   if (p->share_key) {
      /* a shared deferred pipeline: released when its last creator releases it */
      pthread_mutex_lock(&g_rp_share_lock);
      pthread_mutex_lock(&p->lock);
      const bool last = --p->app_refs == 0;
      if (last)
         p->destroyed = true;   /* queued compiles of it are dropped */
      pthread_mutex_unlock(&p->lock);
      if (last) {
         for (struct mfrp_pipeline **pp = &g_rp_share; *pp; pp = &(*pp)->share_next)
            if (*pp == p) {
               *pp = p->share_next;
               break;
            }
      }
      pthread_mutex_unlock(&g_rp_share_lock);
      rp_unref(p);
      return;
   }
   pthread_mutex_lock(&p->lock);
   p->destroyed = true;   /* queued compiles of it are dropped */
   pthread_mutex_unlock(&p->lock);
   rp_unref(p);
}

/* Loads from the configuration in fragment buffer 0 become its values. */
static bool
rp_config_instr(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
   const struct rp_key *key = data;
   if (in->intrinsic != nir_intrinsic_load_ubo || !nir_src_is_const(in->src[0]) || nir_src_as_uint(in->src[0]) != 0 ||
       !nir_src_is_const(in->src[1]))
      return false;
   const unsigned bytes = in->def.bit_size / 8, n = in->def.num_components;
   const uint64_t at = nir_src_as_uint(in->src[1]);
   if (!bytes || at + (uint64_t)bytes * n > key->fs_config_size)
      return false;
   nir_const_value v[NIR_MAX_VEC_COMPONENTS];
   memset(v, 0, sizeof(v));
   for (unsigned c = 0; c < n; c++)
      memcpy(&v[c], key->fs_config + at + c * bytes, bytes);
   b->cursor = nir_before_instr(&in->instr);
   nir_def_replace(&in->def, nir_build_imm(b, n, in->def.bit_size, v));
   return true;
}

static int
rp_find_field(const struct mfrp_pipeline *p, uint64_t buffer, uint64_t offset, unsigned bytes)
{
   for (uint32_t i = 0; i < p->nfields; i++)
      if (p->field[i].buffer == buffer && p->field[i].offset == offset && p->field[i].bytes == bytes)
         return (int)i;
   return -1;
}

struct rp_values {
   const struct mfrp_pipeline *p;
   const struct rp_key *key;
};

static enum rp_value
rp_known_value(const struct rp_values *k, const nir_intrinsic_instr *in, unsigned c)
{
   const unsigned bytes = in->def.bit_size / 8;
   const int i = rp_find_field(k->p, nir_src_as_uint(in->src[0]), nir_src_as_uint(in->src[1]) + c * bytes, bytes);
   return i < 0 ? RP_ANY : (enum rp_value)(k->key->fs_values[i / 4] >> i % 4 * 2 & 3);
}

/* Loads of known values become these values. */
static bool
rp_values_instr(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
   const struct rp_values *k = data;
   if (in->intrinsic != nir_intrinsic_load_ubo || !nir_src_is_const(in->src[0]) || !nir_src_is_const(in->src[1]))
      return false;
   const unsigned n = in->def.num_components, bits = in->def.bit_size;
   unsigned known = 0;
   for (unsigned c = 0; c < n; c++)
      known += rp_known_value(k, in, c) != RP_ANY;
   if (!known)
      return false;
   b->cursor = nir_before_instr(&in->instr);
   nir_def *v[NIR_MAX_VEC_COMPONENTS];
   for (unsigned c = 0; c < n; c++) {
      const enum rp_value x = rp_known_value(k, in, c);
      if (x == RP_ANY)
         v[c] = nir_load_ubo(b, 1, bits, in->src[0].ssa, nir_iadd_imm(b, in->src[1].ssa, c * (bits / 8)),
                             .access = nir_intrinsic_access(in), .align_mul = bits / 8, .align_offset = 0,
                             .range_base = nir_intrinsic_range_base(in), .range = nir_intrinsic_range(in));
      else
         v[c] = x == RP_ONE_FLOAT ? nir_imm_floatN_t(b, 1.0, bits) : nir_imm_intN_t(b, x == RP_ONE_INT, bits);
   }
   nir_def_replace(&in->def, nir_vec(b, v, n));
   return true;
}

static void
rp_fold(nir_shader *s)
{
   bool progress;
   do {
      progress = false;
      NIR_PASS(progress, s, nir_opt_constant_folding);
      NIR_PASS(progress, s, nir_opt_dead_cf);
      NIR_PASS(progress, s, nir_opt_remove_phis);
      NIR_PASS(progress, s, nir_opt_copy_prop);
      /* Folding leaves what it replaced, and would fold it again. */
      NIR_PASS(progress, s, nir_opt_dce);
   } while (progress);
}

/* What the configuration and the known values decide is decided here, so that the other cases never reach the
 * compiler. Deciding one branch or loop can make the address of another load constant. The passes that are slow on a
 * large shader run once the dead cases are gone. */
static void
rp_apply_config(const struct mfrp_pipeline *p, nir_shader *s, const struct rp_key *key)
{
   struct rp_values values = { p, key };
   bool known = false;
   for (unsigned i = 0; i < sizeof(key->fs_values); i++)
      known |= key->fs_values[i] != 0;
   if (!key->fs_config_size && !known)
      return;
   bool more;
   do {
      bool loads;
      do {
         loads = false;
         if (key->fs_config_size)
            NIR_PASS(loads, s, nir_shader_intrinsics_pass, rp_config_instr, nir_metadata_control_flow, (void *)key);
         if (known)
            NIR_PASS(loads, s, nir_shader_intrinsics_pass, rp_values_instr, nir_metadata_control_flow, &values);
         rp_fold(s);
      } while (loads);
      more = false;
      NIR_PASS(more, s, nir_opt_algebraic);
      NIR_PASS(more, s, nir_opt_cse);
   } while (more);
}

#ifndef RP_LARGE_FUNCTION
#define RP_LARGE_FUNCTION 250   /* LLVM instructions */
#endif

/* Notes the places in its buffers that a large fragment function reads at fixed addresses. */
static void
rp_find_fields(struct mfrp_pipeline *p)
{
   if (p->fs.info.instructions < RP_LARGE_FUNCTION)
      return;
   nir_shader *s = rp_clone_template(&p->fs);
   NIR_PASS(_, s, nir_lower_returns);
   rp_fold(s);
   nir_foreach_function_impl(impl, s) {
      nir_foreach_block(block, impl) {
         nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_intrinsic)
               continue;
            const nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
            if (in->intrinsic != nir_intrinsic_load_ubo || !nir_src_is_const(in->src[0]) ||
                !nir_src_is_const(in->src[1]))
               continue;
            const uint64_t buffer = nir_src_as_uint(in->src[0]), at = nir_src_as_uint(in->src[1]);
            const unsigned bytes = in->def.bit_size / 8;
            for (unsigned c = 0; c < in->def.num_components; c++) {
               const uint64_t offset = at + c * bytes;
               if (buffer < MFCS_MAX_BUFFERS && offset < 4096 && bytes && bytes <= 4 && p->nfields < RP_MAX_FIELDS &&
                   rp_find_field(p, buffer, offset, bytes) < 0)
                  p->field[p->nfields++] = (struct rp_field){ (uint16_t)offset, (uint8_t)buffer, (uint8_t)bytes };
            }
         }
      }
   }
   ralloc_free(s);
}

/* The fragment shader of p for the configuration in key. The result is kept on disk. The compiled programs are
 * found by the shader they were made from, so without it a known program would still need the whole template. */
static nir_shader *
rp_fragment_shader(const struct mfrp_pipeline *p, const struct rp_key *key)
{
   const bool stored = key->fs_config_size && p->cacheable;
   uint8_t digest[32];
   if (stored) {
      struct mesa_blake3 h;
      _mesa_blake3_init(&h);
      _mesa_blake3_update(&h, "configuration", 13);
      _mesa_blake3_update(&h, p->digest, sizeof(p->digest));
      _mesa_blake3_update(&h, key->fs_config, key->fs_config_size);
      _mesa_blake3_final(&h, digest);
      size_t n = 0;
      void *data = mf_air_cache_read(&g_dev, digest, &n);
      if (data) {
         struct blob_reader reader;
         blob_reader_init(&reader, data, n);
         nir_shader *s = nir_deserialize(NULL, p->fs.options, &reader);
         free(data);
         return s;
      }
   }
   nir_shader *s = rp_clone_template(&p->fs);
   NIR_PASS(_, s, nir_lower_returns);
   rp_apply_config(p, s, key);
   if (stored) {
      struct rp_stage small = { .tmpl = s };
      if (rp_pack_template(&small)) {
         mf_air_cache_write(&g_dev, digest, small.packed.data, small.packed.size);
         /* the same form as when it is read back, so that both find the same program */
         s = rp_clone_template(&small);
      }
      blob_finish(&small.packed);
   }
   return s;
}

/* fragment [[buffer(n)]] -> UBO RP_UBO_FS_BUF + n */
static void
rp_remap_fs_buffers(nir_shader *s)
{
   nir_foreach_function_impl(impl, s) {
      nir_builder b = nir_builder_create(impl);
      nir_foreach_block(block, impl) {
         nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_intrinsic)
               continue;
            nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
            if (in->intrinsic != nir_intrinsic_load_ubo || !nir_src_is_const(in->src[0]))
               continue;
            const unsigned idx = nir_src_as_uint(in->src[0]);
            if (idx >= MFCS_MAX_BUFFERS)
               continue;
            b.cursor = nir_before_instr(instr);
            nir_src_rewrite(&in->src[0], nir_imm_int(&b, (int)(RP_UBO_FS_BUF + idx)));
         }
      }
      nir_progress(true, impl, nir_metadata_control_flow);
   }
}

/* coordinate shader compiled on a thread of its own, alongside the FS */
struct rp_cs_job {
   nir_shader *vs_bin;
   struct mf_shader cs;
   bool ok;
   uint64_t us;
};

static void *
rp_cs_thread(void *data)
{
   struct rp_cs_job *j = data;
   const uint64_t t0 = rp_now_us();
   j->ok = mf_pipeline_compile_cs(&g_dev, j->vs_bin, &j->cs, g_log);
   j->us = rp_now_us() - t0;
   return NULL;
}

/* render VS compiled on a thread of its own alongside the FS, against the FS
 * input slots worked out before the FS compile (mf_pipeline_compile_fs_targets_cb) */
struct rp_vs_job {
   struct mfrp_pipeline *p;
   const struct rp_variant *v;
   const nir_shader *vs; /* prepared VS, cloned */
   nir_shader *clone;
   struct mf_fs_inputs in;
   pthread_t t;
   bool started;
   bool ok;
   struct mf_shader out;
   uint64_t us;
};

static void *
rp_vs_thread(void *data)
{
   struct rp_vs_job *j = data;
   const uint64_t t0 = rp_now_us();
   j->ok = mf_vs_compile_for_inputs(&g_dev, j->clone, &j->in, &j->out, g_log);
   j->clone = NULL;
   j->us = rp_now_us() - t0;
   return NULL;
}

static bool rp_thread_start(pthread_t *t, void *(*fn)(void *), void *arg, bool detached);

/* The borrowable vertex stage of another compiled variant of p whose FS reads
 * the given varyings (in), or NULL. */
static const struct rp_variant *
rp_vs_lender(struct mfrp_pipeline *p, const struct rp_variant *v, const struct mf_render_pipeline *fs_only,
             const struct mf_fs_inputs *in)
{
   const struct rp_variant *lender = NULL;
   pthread_mutex_lock(&p->lock);
   for (const struct rp_variant *o = p->variants; o && !lender; o = o->next)
      if (o != v && o->state == RP_V_DONE && o->ok && !o->key.layer_prim && !v->key.layer_prim &&
          o->key.points == v->key.points &&
          !memcmp(&o->key.vertex, &v->key.vertex, sizeof(v->key.vertex)) &&
          (fs_only ? mf_pipeline_vs_compatible(&o->rp, fs_only)
                   : (o->rp.vs.prog_data && !o->rp.vs_borrowed && mf_pipeline_fs_inputs_equal(&o->rp, in))))
         lender = o;
   pthread_mutex_unlock(&p->lock);
   return lender;
}

/* Called on the FS compiling thread once its input slots are known: start the
 * render VS unless another variant's vertex stage will be borrowed. */
static void
rp_fs_inputs_known(void *ctx, const struct mf_fs_inputs *in)
{
   struct rp_vs_job *j = ctx;
   /* MFRP_VS_ALONGSIDE=0: compile the VS after the FS (for measurements) */
   if (getenv("MFRP_VS_ALONGSIDE") && atoi(getenv("MFRP_VS_ALONGSIDE")) == 0)
      return;
   if (!in->valid || rp_vs_lender(j->p, j->v, NULL, in))
      return;
   j->in = *in;
   j->clone = nir_shader_clone(NULL, j->vs);
   if (!rp_thread_start(&j->t, rp_vs_thread, j, false)) {
      ralloc_free(j->clone);
      j->clone = NULL;
      return;
   }
   j->started = true;
}

/* 8 MiB: the compiler recurses over the shader's control flow (as
 * v3d_compile's own strategy threads) */
static bool
rp_thread_start(pthread_t *t, void *(*fn)(void *), void *arg, bool detached)
{
   pthread_attr_t attr;
   if (pthread_attr_init(&attr) != 0)
      return false;
   pthread_attr_setstacksize(&attr, 8u << 20);
   /* background compiles of predicted variants use idle CPU only: a draw
    * that needs another variant compiles it on its own thread, at its own
    * QoS, ahead of them */
   if (detached)
      pthread_attr_set_qos_class_np(&attr, QOS_CLASS_UTILITY, 0);
   else
      /* Inherit the compile thread’s QoS so helpers cannot outrank WindowServer. */
      pthread_attr_set_qos_class_np(&attr, qos_class_self(), 0);
   if (detached)
      pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
   const bool ok = pthread_create(t, &attr, fn, arg) == 0;
   pthread_attr_destroy(&attr);
   return ok;
}

/* Metal BGR10_XR uses B:G:R in bits 0:10:20 and has no alpha.
 * Use a single uint tile word. The AIR template stays format-independent
 * for disk caching. Specialize its clone before V3D lowers shader I/O. */
struct rp_xr_lower {
   nir_variable *packed;
   unsigned mask;
   bool invalid;
};

static nir_def *
rp_xr_half(nir_builder *b, nir_def *v)
{
   return nir_channel(b, nir_unpack_half_2x16(b, nir_pack_half_2x16_split(b, v, nir_imm_float(b, 0))), 0);
}

static bool
rp_xr_instr(nir_builder *b, nir_intrinsic_instr *in, void *arg)
{
   struct rp_xr_lower *x = arg;
   if (in->intrinsic == nir_intrinsic_load_tlb_color_brcm) {
      if (!nir_src_is_const(in->src[0]) || nir_src_as_uint(in->src[0]) != 0)
         return false;
      b->cursor = nir_before_instr(&in->instr);
      unsigned i = nir_intrinsic_component(in);
      nir_def *v = nir_imm_float(b, 1);
      if (i < 3) {
         nir_def *word = nir_load_tlb_color_brcm(b, 1, 32, nir_imm_int(b, 0), .base = 0, .component = 0);
         nir_def *n = nir_iand_imm(b, nir_ushr_imm(b, word, 20 - i * 10), 1023);
         /* Exhaustive M5 Max tile reads map codes 1022 and 1023
          * to the same maximum, +1.2509765625 after fp16 conversion. */
         n = nir_umin(b, n, nir_imm_int(b, 1022));
         v = rp_xr_half(b, nir_fmul_imm(b, nir_i2f32(b, nir_iadd_imm(b, n, -384)), 1.0f / 510.0f));
      }
      nir_def_rewrite_uses(&in->def, v);
      nir_instr_remove(&in->instr);
      return true;
   }
   if (in->intrinsic != nir_intrinsic_store_deref)
      return false;
   nir_variable *var = nir_intrinsic_get_var(in, 0);
   if (!var || var->data.mode != nir_var_shader_out || var->data.location != FRAG_RESULT_DATA0)
      return false;
   nir_def *rgba = in->src[1].ssa;
   if (glsl_get_base_type(var->type) != GLSL_TYPE_FLOAT || rgba->num_components < 3 ||
       rgba->bit_size != 32 || (nir_intrinsic_write_mask(in) & 7) != 7) {
      x->invalid = true;
      return false;
   }
   b->cursor = nir_before_instr(&in->instr);
   if (!x->packed) {
      x->packed = nir_variable_create(b->shader, nir_var_shader_out, glsl_uint_type(), "xr_word");
      x->packed->data.location = FRAG_RESULT_DATA0;
   }
   nir_def *word = nir_imm_int(b, 0);
   unsigned keep = 0;
   for (unsigned i = 0; i < 3; i++) {
      const unsigned sh = 20 - 10 * i;
      if (!(x->mask & (8u >> i))) {
         keep |= 1023u << sh;
         continue;
      }
      nir_def *c = rp_xr_half(b, nir_channel(b, rgba, i));
      nir_def *code = nir_fadd_imm(b, nir_fmul_imm(b, c, 510.0f), 384.0f);
      code = nir_fmin(b, nir_fmax(b, code, nir_imm_float(b, 0)), nir_imm_float(b, 1023));
      word = nir_ior(b, word, nir_ishl_imm(b, nir_f2u32(b, nir_fround_even(b, code)), sh));
   }
   if (keep) {
      nir_def *dst = nir_load_tlb_color_brcm(b, 1, 32, nir_imm_int(b, 0), .base = 0, .component = 0);
      word = nir_ior(b, word, nir_iand_imm(b, dst, keep));
   }
   nir_store_var(b, x->packed, word, 1);
   nir_instr_remove(&in->instr);
   return true;
}

/* Compiles variant v (state RP_V_COMPILING, owned by the caller) without any
 * global lock: the fragment shader on this thread, the coordinate shader on
 * another and the render vertex shader, which needs the FS's inputs, on a
 * third as soon as those are known (before the FS compile proper), unless
 * an earlier variant whose FS reads the same varyings lends its vertex
 * stage. */
static bool
rp_compile_variant(struct mfrp_pipeline *p, struct rp_variant *v)
{
   __atomic_fetch_add(&g_rp_ncompiles, 1, __ATOMIC_RELAXED);
   char *err = v->err;
   const size_t err_size = sizeof(v->err);
   const struct rp_key *key = &v->key;
   const uint64_t t0 = rp_now_us();

   nir_shader *fs = rp_fragment_shader(p, key);
   rp_remap_fs_buffers(fs);
   if (p->nrt && p->rt_fmt[0] == MF_FORMAT_BGR10_XR) {
      struct rp_xr_lower x = { .mask = p->color[0].write_mask };
      NIR_PASS(_, fs, nir_shader_intrinsics_pass, rp_xr_instr, nir_metadata_control_flow, &x);
      if (x.invalid || (!x.packed && (p->fs.info.render_target_mask & 1))) {
         snprintf(err, err_size, "BGR10_XR requires a floating RGB or RGBA colour");
         ralloc_free(fs);
         return false;
      }
      NIR_PASS(_, fs, nir_opt_dce);
      NIR_PASS(_, fs, nir_remove_dead_variables, nir_var_shader_out, NULL);
   }
   struct lower_ctx lf = { .tex_fmt = key->fs_tex, .tex_swz = key->fs_swz, .smp = key->fs_smp, .ubo = true, .unbound_zero = true,
                           .units = v->units, .nunits = &v->nunits, .tex32 = &v->tex32,
                           .mip_used = &v->mip_used, .mip_slot_base = 0,
                           .tmu_forbidden_mask = key->raster_fragment_mask,
                           .tex_mem_base = RP_UBO_FS_TEX,
                           .tex_param_base = MFCS_MAX_TEXTURES, .err = err, .err_size = err_size };
   NIR_PASS(_, fs, nir_shader_instructions_pass, lower_instr, nir_metadata_none, &lf);
   if (lf.failed) {
      ralloc_free(fs);
      logf_("mfrp: %s: %s", p->name, err);
      return false;
   }
   fs->info.num_textures = 0;
   fs->info.num_images = 0;
   nir_validate_shader(fs, "mfrp fs");

   if (p->fs.info.writes_stencil)
      rp_lower_stencil(fs, key->stencil_step);
   if (key->points == 2)
      NIR_PASS(_, fs, nir_shader_intrinsics_pass, rp_flip_point_coord, nir_metadata_control_flow, NULL);

   nir_shader *vs = rp_clone_template(&p->vs);
   NIR_PASS(_, vs, nir_lower_returns);
   NIR_PASS(_, vs, nir_shader_intrinsics_pass, rp_lower_base_vertex, nir_metadata_control_flow, NULL);
   if (key->points)
      rp_lower_point_size(vs);
   struct lower_ctx lv = { .tex_fmt = key->vertex.format, .tex_swz = key->vertex.swizzle, .smp = key->vertex.sampler, .ubo = true, .unbound_zero = true,
                           .mip_used = &v->mip_used, .mip_slot_base = MFCS_MAX_TEXTURES,
                           .tex_mem_base = RP_UBO_VS_TEX,
                           .tex_param_base = 0, .err = err, .err_size = err_size };
   NIR_PASS(_, vs, nir_shader_instructions_pass, lower_instr, nir_metadata_none, &lv);
   if (lv.failed) {
      ralloc_free(vs);
      ralloc_free(fs);
      logf_("mfrp: %s: %s", p->name, err);
      return false;
   }
   vs->info.num_textures = 0;
   vs->info.num_images = 0;
   nir_validate_shader(vs, "mfrp vs");
   mf_vs_prepare(&g_dev, vs);
   struct mf_fs_ms ms = p->ms;
   ms.points = key->points;
   ms.clip_distances = vs->info.clip_distance_array_size;

   if (key->layer_prim) {
      /* layered: the coordinate and vertex shaders are compiled for the layer geometry
       * shader that is made from the vertex outputs and the FS's inputs, after the FS */
      const uint64_t tf = rp_now_us();
      if (!mf_pipeline_compile_fs_targets_cb(&g_dev, fs, p->nattrs, p->attr_comps, p->rt_fmt, p->nrt, v->tex32, &ms,
                                             NULL, NULL, &v->rp, g_log)) {
         ralloc_free(vs);
         snprintf(err, err_size, "%s: V3D compile failed", p->name);
         logf_("mfrp: %s", err);
         return false;
      }
      const uint64_t fs_us = rp_now_us() - tf;
      if (!mf_pipeline_compile_layered_vertex(&g_dev, vs, key->layer_prim - 1, &v->rp, g_log)) {
         snprintf(err, err_size, "%s: V3D compile of the layered vertex stage failed", p->name);
         logf_("mfrp: %s", err);
         return false;
      }
      logf_("mfrp: %s variant #%u%s: VS %u, layer GS %u (%s), FS %u QPU instructions (%llu ms: FS %llu)", p->name,
            v->serial, key->points ? " (points)" : "", v->rp.vs.qpu_count, v->rp.gs.qpu_count,
            key->layer_prim == 1 ? "points" : key->layer_prim == 2 ? "lines" : "triangles", v->rp.fs.qpu_count,
            (unsigned long long)((rp_now_us() - t0) / 1000), (unsigned long long)(fs_us / 1000));
      return true;
   }

   struct rp_cs_job cj = { .vs_bin = nir_shader_clone(NULL, vs) };
   pthread_t cst;
   const bool cs_threaded = rp_thread_start(&cst, rp_cs_thread, &cj, false);

   uint8_t comps[MFRP_MAX_ATTRS];
   for (unsigned i = 0; i < p->nattrs; i++)
      comps[i] = p->attr_comps[i];
   struct rp_vs_job vj = { .p = p, .v = v, .vs = vs };
   const uint64_t tf = rp_now_us();
   const bool fs_ok = mf_pipeline_compile_fs_targets_cb(&g_dev, fs, p->nattrs, comps, p->rt_fmt, p->nrt, v->tex32,
                                                        &ms, rp_fs_inputs_known, &vj, &v->rp, g_log);
   const uint64_t fs_us = rp_now_us() - tf;
   if (cs_threaded)
      pthread_join(cst, NULL);
   else
      rp_cs_thread(&cj);
   if (vj.started)
      pthread_join(vj.t, NULL);
   /* the VS compiled alongside is used only if the compiled FS has the inputs
    * it was compiled for */
   const bool vs_alongside = vj.started && vj.ok && fs_ok && mf_pipeline_fs_inputs_equal(&v->rp, &vj.in);
   if (vj.started && !vs_alongside) {
      mf_shader_destroy(&g_dev, &vj.out);
      if (fs_ok && vj.ok)
         logf_("mfrp: %s variant #%u: FS inputs differ from the predicted ones, VS compiled again",
               p->name, v->serial);
   }
   if (!fs_ok || !cj.ok) {
      if (vs_alongside)
         mf_shader_destroy(&g_dev, &vj.out);
      mf_shader_destroy(&g_dev, &cj.cs);
      ralloc_free(vs);
      if (fs_ok)
         mf_pipeline_destroy(&g_dev, &v->rp);
      snprintf(err, err_size, "%s: V3D compile failed", p->name);
      logf_("mfrp: %s", err);
      return false;
   }

   const struct rp_variant *lender = rp_vs_lender(p, v, &v->rp, NULL);
   bool ok;
   const uint64_t tv = rp_now_us();
   if (lender) {
      if (vs_alongside)
         mf_shader_destroy(&g_dev, &vj.out);
      mf_shader_destroy(&g_dev, &cj.cs);
      ralloc_free(vs);
      ok = mf_pipeline_borrow_vs(&g_dev, &v->rp, &lender->rp, g_log);
   } else if (vs_alongside) {
      ralloc_free(vs);
      ok = mf_pipeline_finish_vertex(&g_dev, &cj.cs, &vj.out, &v->rp, g_log);
   } else {
      ok = mf_pipeline_compile_vs_with_cs(&g_dev, vs, &cj.cs, &v->rp, g_log);
   }
   const uint64_t vs_us = rp_now_us() - tv;
   if (!ok) {
      snprintf(err, err_size, "%s: V3D compile failed", p->name);
      logf_("mfrp: %s", err);
      return false;
   }
   logf_("mfrp: %s variant #%u%s: VS %u%s, FS %u QPU instructions, spill %u bytes/thread, %u TMU units "
         "(%llu ms: FS %llu, CS %llu alongside, VS %llu%s)", p->name, v->serial, key->points ? " (points)" : "",
         v->rp.vs.qpu_count,
         lender ? " (shared)" : "", v->rp.fs.qpu_count, v->rp.spill_size_per_thread, v->nunits,
         (unsigned long long)((rp_now_us() - t0) / 1000), (unsigned long long)(fs_us / 1000),
         (unsigned long long)(cj.us / 1000),
         (unsigned long long)((vs_alongside && !lender ? vj.us : vs_us) / 1000),
         vs_alongside && !lender ? " alongside" : "");
   return true;
}

static void
rp_translating_locked(struct mfrp_pipeline *p)
{
   p->xlate = RP_X_RUNNING;
   p->runner = pthread_self();
}

/* Waits until something about p changes. The runner may be a compile thread, which gives way to all other work,
 * so it gets the caller's priority for that long. A thread without a QoS class has a fixed one that no class
 * reaches: WindowServer's drawing threads. */
static void
rp_wait_locked(struct mfrp_pipeline *p, pthread_t runner)
{
   const qos_class_t own = qos_class_self();
   pthread_override_t raised = pthread_override_qos_class_start_np(
      runner, own == QOS_CLASS_UNSPECIFIED ? QOS_CLASS_USER_INTERACTIVE : own, 0);
   pthread_cond_wait(&p->cond, &p->lock);
   if (raised)
      pthread_override_qos_class_end_np(raised);
}

/* Compile v, which the caller has just moved to RP_V_COMPILING, and publish
 * the result. */
static void
rp_run_variant(struct mfrp_pipeline *p, struct rp_variant *v)
{
   const bool ok = rp_compile_variant(p, v);
   pthread_mutex_lock(&p->lock);
   v->ok = ok;
   v->state = RP_V_DONE;
   pthread_cond_broadcast(&p->cond);
   pthread_mutex_unlock(&p->lock);
}

static struct rp_variant *
rp_new_variant_locked(struct mfrp_pipeline *p, const struct rp_key *key, enum rp_variant_state state)
{
   struct rp_variant *v = calloc(1, sizeof(*v));
   if (!v)
      return NULL;
   v->key = *key;
   v->state = state;
   v->runner = pthread_self();
   v->next = p->variants;
   p->variants = v;
   v->serial = ++p->nvariants;
   return v;
}

/* The variant for 'key': compiled now on this thread if nobody has started
 * it (a queued background compile is taken over), else waited for. Holds no
 * global lock: other passes and compiles go on meanwhile. */
static struct rp_variant *
rp_get_variant(struct mfrp_pipeline *p, const struct rp_key *key, char *err, size_t err_size)
{
   pthread_mutex_lock(&p->lock);
   struct rp_variant *v = p->variants;
   while (v && memcmp(&v->key, key, sizeof(*key)))
      v = v->next;
   if (!v) {
      v = rp_new_variant_locked(p, key, RP_V_COMPILING);
      if (!v) {
         pthread_mutex_unlock(&p->lock);
         snprintf(err, err_size, "out of memory");
         return NULL;
      }
      pthread_mutex_unlock(&p->lock);
      rp_run_variant(p, v);
      pthread_mutex_lock(&p->lock);
   } else if (v->state == RP_V_QUEUED) {
      v->state = RP_V_COMPILING;
      v->runner = pthread_self();
      pthread_mutex_unlock(&p->lock);
      rp_run_variant(p, v);
      pthread_mutex_lock(&p->lock);
   } else if (v->state == RP_V_COMPILING) {
      const uint64_t t0 = rp_now_us();
      while (v->state != RP_V_DONE)
         rp_wait_locked(p, v->runner);
      logf_("mfrp: %s: waited %llu ms for its compile", p->name, (unsigned long long)((rp_now_us() - t0) / 1000));
   }
   const bool ok = v->ok;
   if (!ok)
      snprintf(err, err_size, "%s", v->err[0] ? v->err : "variant failed to compile");
   pthread_mutex_unlock(&p->lock);
   return ok ? v : NULL;
}

/* ---- background compiles ---------------------------------------------------- */

struct rp_job {
   struct rp_job *next;
   struct mfrp_pipeline *p;
   struct rp_variant *v;
};

static pthread_mutex_t g_rpq_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_rpq_cond = PTHREAD_COND_INITIALIZER;
static struct rp_job *g_rpq_head, *g_rpq_tail;
static unsigned g_rpq_threads, g_rpq_idle;

static unsigned
rp_compile_threads(void)
{
   const char *e = getenv("MFRP_COMPILE_THREADS");
   if (e && *e) {
      const int n = atoi(e);
      if (n >= 1 && n <= 16)
         return (unsigned)n;
   }
   if (g_rp_thread_limit)
      return g_rp_thread_limit;
   int ncpu = 0;
   size_t len = sizeof(ncpu);
   if (sysctlbyname("hw.activecpu", &ncpu, &len, NULL, 0) != 0 || ncpu < 1)
      ncpu = 2;
   return ncpu > 4 ? 4u : (unsigned)ncpu;
}

static void rp_run_translate(struct mfrp_pipeline *p);

static void *
rp_compile_worker(void *arg)
{
   (void)arg;
   pthread_mutex_lock(&g_rpq_lock);
   for (;;) {
      while (!g_rpq_head) {
         g_rpq_idle++;
         pthread_cond_wait(&g_rpq_cond, &g_rpq_lock);
         g_rpq_idle--;
      }
      struct rp_job *j = g_rpq_head;
      g_rpq_head = j->next;
      if (!g_rpq_head)
         g_rpq_tail = NULL;
      pthread_mutex_unlock(&g_rpq_lock);

      struct mfrp_pipeline *p = j->p;
      struct rp_variant *v = j->v;
      free(j);
      if (!v) {
         /* a deferred pipeline's translation */
         pthread_mutex_lock(&p->lock);
         const bool tmine = p->xlate == RP_X_QUEUED && !p->destroyed;
         if (tmine)
            rp_translating_locked(p);
         else if (p->xlate == RP_X_QUEUED)
            p->xlate = RP_X_PENDING;
         pthread_mutex_unlock(&p->lock);
         if (tmine)
            rp_run_translate(p);
         rp_unref(p);
         pthread_mutex_lock(&g_rpq_lock);
         continue;
      }
      pthread_mutex_lock(&p->lock);
      const bool mine = v->state == RP_V_QUEUED && !p->destroyed;
      if (mine) {
         v->state = RP_V_COMPILING;
      v->runner = pthread_self();
      } else if (v->state == RP_V_QUEUED) {
         /* the pipeline was released before its compile started */
         v->state = RP_V_DONE;
         v->ok = false;
         snprintf(v->err, sizeof(v->err), "%s: released before it was compiled", p->name);
      }
      pthread_mutex_unlock(&p->lock);
      if (mine)
         rp_run_variant(p, v);
      rp_unref(p);
      pthread_mutex_lock(&g_rpq_lock);
   }
   return NULL;
}

/* Queues the compile of p's variant for 'key' on the compile threads. */
static void
rp_queue_compile(struct mfrp_pipeline *p, const struct rp_key *key)
{
   struct rp_job *j = calloc(1, sizeof(*j));
   if (!j)
      return;
   pthread_mutex_lock(&p->lock);
   struct rp_variant *v = rp_new_variant_locked(p, key, RP_V_QUEUED);
   if (v)
      p->refs++;
   pthread_mutex_unlock(&p->lock);
   if (!v) {
      free(j);
      return;
   }
   j->p = p;
   j->v = v;
   pthread_mutex_lock(&g_rpq_lock);
   if (g_rpq_tail)
      g_rpq_tail->next = j;
   else
      g_rpq_head = j;
   g_rpq_tail = j;
   if (!g_rpq_idle && g_rpq_threads < rp_compile_threads()) {
      pthread_t t;
      if (rp_thread_start(&t, rp_compile_worker, NULL, true))
         g_rpq_threads++;
   }
   const bool no_thread = g_rpq_threads == 0;
   pthread_cond_signal(&g_rpq_cond);
   pthread_mutex_unlock(&g_rpq_lock);
   if (no_thread)
      logf_("mfrp: %s: no compile thread, compiled at its first draw", p->name);
}

/* ---- deferred translation ------------------------------------------------ */

/* Queues the translation of deferred pipeline p (RP_X_PENDING) on the compile threads. */
static void
rp_queue_translate(struct mfrp_pipeline *p)
{
   struct rp_job *j = calloc(1, sizeof(*j));
   if (!j)
      return;
   pthread_mutex_lock(&p->lock);
   const bool go = p->xlate == RP_X_PENDING && !p->destroyed;
   if (go) {
      p->xlate = RP_X_QUEUED;
      p->refs++;
   }
   pthread_mutex_unlock(&p->lock);
   if (!go) {
      free(j);
      return;
   }
   j->p = p;
   pthread_mutex_lock(&g_rpq_lock);
   if (g_rpq_tail)
      g_rpq_tail->next = j;
   else
      g_rpq_head = j;
   g_rpq_tail = j;
   if (!g_rpq_idle && g_rpq_threads < rp_compile_threads()) {
      pthread_t t;
      if (rp_thread_start(&t, rp_compile_worker, NULL, true))
         g_rpq_threads++;
   }
   const bool no_thread = g_rpq_threads == 0;
   pthread_cond_signal(&g_rpq_cond);
   pthread_mutex_unlock(&g_rpq_lock);
   if (no_thread)
      logf_("mfrp: %s: no compile thread, translated at its first draw", p->name);
}

/* Translates deferred pipeline p (the caller moved it to RP_X_RUNNING), publishes the result and
 * compiles the variant its draws will most likely need right away, on this thread. */
static void
rp_run_translate(struct mfrp_pipeline *p)
{
   char err[256];
   err[0] = 0;
   bool ok = rp_translate(p, p->ddesc, err, sizeof(err));
   if (!ok) {
      logf_("mfrp: pipeline %s refused: %s", p->name, err);
      ralloc_free(p->vs.tmpl);
      ralloc_free(p->fs.tmpl);
      p->vs.tmpl = p->fs.tmpl = NULL;
   } else if (!p->ddesc->fs_config) {
      rp_find_fields(p);
   }
   pthread_mutex_lock(&p->lock);
   p->xlate = ok ? RP_X_DONE : RP_X_FAILED;
   if (!ok)
      snprintf(p->xlate_err, sizeof(p->xlate_err), "%s", err[0] ? err : "the AIR does not translate");
   pthread_cond_broadcast(&p->cond);
   pthread_mutex_unlock(&p->lock);
   if (!ok)
      return;
   struct rp_key pk;
   /* a configuration is known only at a draw */
   if (p->ddesc->fs_config || !rp_predict_key(p, &pk))
      return;
   pthread_mutex_lock(&p->lock);
   struct rp_variant *v = p->variants;
   while (v && memcmp(&v->key, &pk, sizeof(pk)))
      v = v->next;
   struct rp_variant *mine = NULL;
   if (!v)
      mine = rp_new_variant_locked(p, &pk, RP_V_COMPILING);
   else if (v->state == RP_V_QUEUED) {
      v->state = RP_V_COMPILING;
      v->runner = pthread_self();
      mine = v;
   }
   pthread_mutex_unlock(&p->lock);
   if (mine)
      rp_run_variant(p, mine);
}

/* mfrp_draw on a deferred pipeline: translated first (taken over if it is waiting, waited for if
 * a compile thread is at it). */
static bool
rp_ensure_translated(struct mfrp_pipeline *p, char *err, size_t err_size)
{
   pthread_mutex_lock(&p->lock);
   for (;;) {
      if (p->xlate == RP_X_DONE)
         break;
      if (p->xlate == RP_X_FAILED) {
         snprintf(err, err_size, "%s", p->xlate_err);
         pthread_mutex_unlock(&p->lock);
         return false;
      }
      if (p->xlate == RP_X_PENDING || p->xlate == RP_X_QUEUED) {
         rp_translating_locked(p);
         pthread_mutex_unlock(&p->lock);
         rp_run_translate(p);
         pthread_mutex_lock(&p->lock);
         continue;
      }
      rp_wait_locked(p, p->runner);
   }
   pthread_mutex_unlock(&p->lock);
   return true;
}

uint32_t
mfrp_pipeline_unsampled_textures(struct mfrp_pipeline *p, int stage)
{
   char err[256];
   if (!rp_ensure_translated(p, err, sizeof(err)))
      return 0;
   return stage ? p->fs.tex_mask & ~p->fs.tmu_tex_mask : p->vs.tex_mask;
}

/* the bytes that make two deferred pipeline descriptions the same pipeline */
struct rp_keybuf {
   uint8_t *b;
   size_t n, cap;
   bool oom;
};

static void
rp_kb_put(struct rp_keybuf *k, const void *p, size_t n)
{
   if (k->oom)
      return;
   if (k->n + n > k->cap) {
      size_t cap = k->cap ? k->cap * 2 : 1024;
      while (cap < k->n + n)
         cap *= 2;
      uint8_t *b = realloc(k->b, cap);
      if (!b) {
         k->oom = true;
         return;
      }
      k->b = b;
      k->cap = cap;
   }
   memcpy(k->b + k->n, p, n);
   k->n += n;
}

#define RP_KB(k, v) rp_kb_put((k), &(v), sizeof(v))

static void
rp_share_key(const struct mfrp_pipeline_desc *d, struct rp_keybuf *k)
{
   RP_KB(k, d->vs_bitcode);
   RP_KB(k, d->vs_size);
   RP_KB(k, d->fs_bitcode);
   RP_KB(k, d->fs_size);
   rp_kb_put(k, d->vs_name ? d->vs_name : "", strlen(d->vs_name ? d->vs_name : "") + 1);
   rp_kb_put(k, d->fs_name ? d->fs_name : "", strlen(d->fs_name ? d->fs_name : "") + 1);
   for (unsigned i = 0; i < MFRP_MAX_RTS; i++) {
      const struct mfrp_color_desc *c = &d->color[i];
      const uint8_t b[8] = { c->blend, c->src_rgb, c->dst_rgb, c->op_rgb, c->src_a, c->dst_a, c->op_a, c->write_mask };
      RP_KB(k, c->pixel_format);
      RP_KB(k, b);
   }
   RP_KB(k, d->depth_format);
   RP_KB(k, d->stencil_format);
   RP_KB(k, d->sample_count);
   const uint8_t f[10] = { d->alpha_to_coverage, d->alpha_to_one, d->rasterization_enabled, d->has_vertex_desc,
                          d->topology_class, d->fs_config, d->opengl, d->logic_op, d->has_sample_mask, d->sample_mask };
   RP_KB(k, f);
   RP_KB(k, d->sample_coverage);
   for (unsigned i = 0; i < MFRP_MAX_ATTRS; i++) {
      RP_KB(k, d->attr[i].format);
      RP_KB(k, d->attr[i].buffer);
      RP_KB(k, d->attr[i].offset);
   }
   for (unsigned i = 0; i < MFCS_MAX_BUFFERS; i++) {
      RP_KB(k, d->layout[i].stride);
      RP_KB(k, d->layout[i].step_function);
      RP_KB(k, d->layout[i].step_rate);
   }
   for (unsigned s = 0; s < 2; s++) {
      const struct mfcs_constants *c = s ? d->fs_constants : d->vs_constants;
      const uint64_t none[2] = { 0, 0 };
      rp_kb_put(k, c ? c->set : none, sizeof(none));
      for (unsigned i = 0; c && i < 128; i++)
         if ((c->set[i >> 6] >> (i & 63)) & 1u)
            rp_kb_put(k, c->bytes[i], 16);
   }
}

/* mfrp_pipeline_create for defer_translation, after the checks that need no AIR: the pipeline
 * with the same description if there is one (p is dropped), else p with its own copy of the
 * description, translation queued. */
static bool
rp_disk_key(const struct mfrp_pipeline_desc *d, uint8_t digest[32])
{
   if (!d->vs_bitcode || !d->fs_bitcode || d->vs_linked_count || d->fs_linked_count)
      return false;
   /* The process-local key includes two bitcode addresses. Replace them
    * with nulls, retain the lengths and hash the actual modules instead. */
   struct mfrp_pipeline_desc stable = *d;
   stable.vs_bitcode = stable.fs_bitcode = NULL;
   struct rp_keybuf k = {0};
   rp_share_key(&stable, &k);
   if (k.oom) {
      free(k.b);
      return false;
   }
   struct mesa_blake3 b;
   _mesa_blake3_init(&b);
   _mesa_blake3_update(&b, k.b, k.n);
   _mesa_blake3_update(&b, d->vs_bitcode, d->vs_size);
   _mesa_blake3_update(&b, d->fs_bitcode, d->fs_size);
   _mesa_blake3_final(&b, digest);
   free(k.b);
   return true;
}

static struct mfrp_pipeline *
rp_deferred_create(struct mfrp_pipeline *p, const struct mfrp_pipeline_desc *d, char *err, size_t err_size)
{
   struct rp_keybuf k = { 0 };
   rp_share_key(d, &k);
   if (k.oom || strlen(d->vs_name) >= sizeof(p->dname[0]) || strlen(d->fs_name) >= sizeof(p->dname[1]) ||
       !(p->ddesc = malloc(sizeof(*p->ddesc)))) {
      snprintf(err, err_size, k.oom || p->ddesc == NULL ? "out of memory" : "function name too long");
      free(k.b);
      pthread_mutex_lock(&g_lock);
      rp_destroy_locked(p);
      pthread_mutex_unlock(&g_lock);
      return NULL;
   }
   pthread_mutex_lock(&g_rp_share_lock);
   struct mfrp_pipeline *q = g_rp_share;
   while (q && (q->share_key_size != k.n || memcmp(q->share_key, k.b, k.n)))
      q = q->share_next;
   if (q) {
      pthread_mutex_lock(&q->lock);
      q->app_refs++;
      q->refs++;
      pthread_mutex_unlock(&q->lock);
      pthread_mutex_unlock(&g_rp_share_lock);
      free(k.b);
      pthread_mutex_lock(&g_lock);
      rp_destroy_locked(p);
      pthread_mutex_unlock(&g_lock);
      return q;
   }
   *p->ddesc = *d;
   snprintf(p->dname[0], sizeof(p->dname[0]), "%s", d->vs_name);
   snprintf(p->dname[1], sizeof(p->dname[1]), "%s", d->fs_name);
   p->ddesc->vs_name = p->dname[0];
   p->ddesc->fs_name = p->dname[1];
   p->ddesc->vs_linked = p->ddesc->fs_linked = NULL;
   p->ddesc->vs_linked_count = p->ddesc->fs_linked_count = 0;
   if (d->vs_constants) {
      p->dconst[0] = *d->vs_constants;
      p->ddesc->vs_constants = &p->dconst[0];
   }
   if (d->fs_constants) {
      p->dconst[1] = *d->fs_constants;
      p->ddesc->fs_constants = &p->dconst[1];
   }
   p->share_key = k.b;
   p->share_key_size = k.n;
   p->app_refs = 1;
   p->xlate = RP_X_PENDING;
   p->share_next = g_rp_share;
   g_rp_share = p;
   pthread_mutex_unlock(&g_rp_share_lock);
   rp_queue_translate(p);
   return p;
}

void
mfrp_set_compile_threads(unsigned n)
{
   g_rp_thread_limit = n > 16 ? 16 : n;
}

unsigned
mfrp_cancel_background(void)
{
   pthread_mutex_lock(&g_rpq_lock);
   struct rp_job *j = g_rpq_head;
   g_rpq_head = g_rpq_tail = NULL;
   pthread_mutex_unlock(&g_rpq_lock);
   unsigned n = 0;
   while (j) {
      struct rp_job *next = j->next;
      struct mfrp_pipeline *p = j->p;
      pthread_mutex_lock(&p->lock);
      if (!j->v) {
         if (p->xlate == RP_X_QUEUED) {
            p->xlate = RP_X_PENDING;
            n++;
         }
      } else if (j->v->state == RP_V_QUEUED) {
         /* not started: forgotten (a later draw asks for it again) */
         for (struct rp_variant **pv = &p->variants; *pv; pv = &(*pv)->next)
            if (*pv == j->v) {
               *pv = j->v->next;
               break;
            }
         free(j->v);
         n++;
      }
      pthread_mutex_unlock(&p->lock);
      rp_unref(p);
      free(j);
      j = next;
   }
   if (n)
      logf_("mfrp: %u background translations / compiles cancelled", n);
   return n;
}

uint32_t
mfrp_debug_pipeline_state(struct mfrp_pipeline *p, int *translated)
{
   uint32_t n = 0;
   pthread_mutex_lock(&p->lock);
   for (const struct rp_variant *v = p->variants; v; v = v->next)
      n += v->state == RP_V_DONE;
   if (translated)
      *translated = p->xlate == RP_X_DONE ? 1 : p->xlate == RP_X_FAILED ? -1 : 0;
   pthread_mutex_unlock(&p->lock);
   return n;
}

void
mfrp_debug_counts(uint64_t *translations, uint64_t *compiles, uint32_t *queued, uint32_t *threads)
{
   if (translations)
      *translations = __atomic_load_n(&g_rp_ntranslations, __ATOMIC_RELAXED);
   if (compiles)
      *compiles = __atomic_load_n(&g_rp_ncompiles, __ATOMIC_RELAXED);
   if (queued) {
      uint32_t n = 0;
      pthread_mutex_lock(&g_rpq_lock);
      for (const struct rp_job *j = g_rpq_head; j; j = j->next)
         n++;
      pthread_mutex_unlock(&g_rpq_lock);
      *queued = n;
   }
   if (threads) {
      pthread_mutex_lock(&g_rpq_lock);
      *threads = g_rpq_threads;
      pthread_mutex_unlock(&g_rpq_lock);
   }
}

/* The primitive class of a pipeline's draws where it matters to the variant (layer geometry
 * shader, points: rp_key), as far as the pipeline tells: points when its functions use
 * [[point_size]] or [[point_coord]] (AGX refuses a vertex function writing [[point_size]] in a
 * pipeline whose inputPrimitiveTopology is the triangle class), triangles otherwise. */
static void
rp_predict_prim(const struct mfrp_pipeline *p, struct rp_key *key)
{
   /* Use the declared topology. QuartzCore triangle shaders can also access point attributes. */
   const bool points = p->topology_class == 1;
   /* as mfrp_draw keys a draw of that primitive */
   key->points = points && (p->vs.info.writes_point_size || p->fs.info.reads_point_coord);
   key->layer_prim = p->vs.info.writes_layer ? 1 + (points ? MF_GS_PRIM_POINTS
                                                     : p->topology_class == 2 ? MF_GS_PRIM_LINES : MF_GS_PRIM_TRIANGLES)
                                             : 0;
}

int
mfrp_can_join(struct mfrp_pipeline *p)
{
   pthread_mutex_lock(&p->lock);
   const bool ok = p->xlate == RP_X_DONE && p->qc_fixed_position &&
                   p->vs.read_only && p->fs.read_only && !p->vs.tex_mask && !p->fs.tex_mask;
   pthread_mutex_unlock(&p->lock);
   return ok;
}

static void
rp_config_key(const struct mfrp_draw_state *st, struct rp_key *key)
{
   key->fs_config_size = MIN2(st->fs_config_size, MFRP_MAX_CONFIG);
   memcpy(key->fs_config, st->fs_config, key->fs_config_size);
   key->stencil_step = st->stencil_step;
}

/* Which of the values that the fragment function reads are 0 or 1 in this draw. */
static bool
rp_values_key(const struct mfrp_pipeline *p, const struct mfrp_draw_state *st, struct rp_key *key)
{
   bool any = false;
   for (uint32_t i = 0; i < p->nfields; i++) {
      const struct rp_field *f = &p->field[i];
      const struct mfcs_buffer *b = &st->fs.buffers[f->buffer];
      const uint8_t *data = b->bytes ? b->bytes : b->contents;
      if (!data || (uint32_t)f->offset + f->bytes > (b->bytes ? b->bytes_len : b->size))
         continue;
      uint32_t v = 0;
      memcpy(&v, data + f->offset, f->bytes);
      const enum rp_value x = !v                                                               ? RP_ZERO
                              : (f->bytes == 4 && v == 0x3f800000) || (f->bytes == 2 && v == 0x3c00) ? RP_ONE_FLOAT
                              : v == 1                                                         ? RP_ONE_INT
                                                                                               : RP_ANY;
      key->fs_values[i / 4] |= (uint8_t)(x << i % 4 * 2);
      any |= x != RP_ANY;
   }
   return any;
}

/* Whether to make a version for these values: not for ones that appear once and are gone. */
static bool
rp_want_values_locked(struct mfrp_pipeline *p, const uint8_t values[RP_MAX_FIELDS / 4])
{
   enum { ENOUGH_DRAWS = 8, MAX_VERSIONS = 16 };
   if (p->nvalue_variants >= MAX_VERSIONS)
      return false;
   unsigned at = 0;
   for (unsigned i = 0; i < ARRAY_SIZE(p->wanted); i++) {
      if (p->wanted[i].draws && !memcmp(p->wanted[i].values, values, sizeof(p->wanted[i].values))) {
         if (++p->wanted[i].draws < ENOUGH_DRAWS)
            return false;
         p->wanted[i].draws = 0;
         p->nvalue_variants++;
         return true;
      }
      if (p->wanted[i].draws < p->wanted[at].draws)
         at = i;
   }
   memcpy(p->wanted[at].values, values, sizeof(p->wanted[at].values));
   p->wanted[at].draws = 1;
   return false;
}

/* The version of the fragment function for the values of this draw, if it is compiled. 'key' is the general one's. */
static struct rp_variant *
rp_values_variant(struct mfrp_pipeline *p, const struct mfrp_draw_state *st, const struct rp_key *key)
{
   struct rp_key k = *key;
   if (!st->fs_values || !p->nfields || !rp_values_key(p, st, &k))
      return NULL;
   pthread_mutex_lock(&p->lock);
   struct rp_variant *v = p->variants;
   while (v && memcmp(&v->key, &k, sizeof(k)))
      v = v->next;
   const bool order = !v && rp_want_values_locked(p, k.fs_values);
   if (v && (v->state != RP_V_DONE || !v->ok))
      v = NULL;
   pthread_mutex_unlock(&p->lock);
   if (order)
      rp_queue_compile(p, &k);
   return v;
}

/* Whether the variant a draw with 'st' needs is compiled (1), still being or
 * waiting to be compiled (0: its compile is queued now if nobody started it),
 * or failed to compile (-1, the reason in err). A caller that must not wait
 * (WindowServer's frame) asks before mfrp_draw, which would compile it on the
 * spot or wait for it. With no compile thread a queued variant is compiled
 * at its draw: 1. */
int
mfrp_draw_ready(const struct mfrp_draw_state *st, char *err, size_t err_size)
{
   err[0] = 0;
   struct mfrp_pipeline *p = st->pipeline;
   if (!p) {
      snprintf(err, err_size, "draw without a pipeline");
      return -1;
   }
   /* a deferred pipeline: translated on a compile thread first */
   pthread_mutex_lock(&p->lock);
   const int xs = p->xlate;
   if (xs == RP_X_FAILED)
      snprintf(err, err_size, "%s", p->xlate_err);
   pthread_mutex_unlock(&p->lock);
   if (xs == RP_X_FAILED)
      return -1;
   if (xs != RP_X_DONE) {
      if (xs == RP_X_PENDING)
         rp_queue_translate(p);
      pthread_mutex_lock(&g_rpq_lock);
      const bool none = g_rpq_threads == 0;
      pthread_mutex_unlock(&g_rpq_lock);
      return none ? 1 : 0;
   }
   struct rp_key key;
   memset(&key, 0, sizeof(key));
   key.raster_fragment_mask = st->raster_fragment_mask & p->fs.tex_mask;
   if (!rp_stage_key(p, &p->vs, &st->vs, key.vertex.format, key.vertex.swizzle, key.vertex.sampler, "vertex", err, err_size) ||
       !rp_stage_key(p, &p->fs, &st->fs, key.fs_tex, key.fs_swz, key.fs_smp, "fragment", err, err_size))
      return -1;
   rp_predict_prim(p, &key);
   rp_config_key(st, &key);
   rp_canonical_key(p, &key);
   pthread_mutex_lock(&p->lock);
   struct rp_variant *v = p->variants;
   while (v && memcmp(&v->key, &key, sizeof(key)))
      v = v->next;
   int r;
   if (!v)
      r = 2;
   else if (v->state != RP_V_DONE)
      r = 0;
   else if (v->ok)
      r = 1;
   else {
      snprintf(err, err_size, "%s", v->err[0] ? v->err : "variant failed to compile");
      r = -1;
   }
   pthread_mutex_unlock(&p->lock);
   if (r != 2)
      return r;
   /* not asked for yet: queue it, unless another caller just did */
   pthread_mutex_lock(&p->lock);
   v = p->variants;
   while (v && memcmp(&v->key, &key, sizeof(key)))
      v = v->next;
   pthread_mutex_unlock(&p->lock);
   if (!v)
      rp_queue_compile(p, &key);
   pthread_mutex_lock(&g_rpq_lock);
   const bool no_thread = g_rpq_threads == 0;
   pthread_mutex_unlock(&g_rpq_lock);
   return no_thread ? 1 : 0;
}

/* The key of the variant a pipeline's draws will most likely use, if it can
 * be told without the draw's bindings: fragment textures all sampled through
 * the TMU (keyed by class only: rp_canonical_key), with their argument
 * samplers in the default (normalised) coordinate mode, and no vertex-stage
 * textures (keyed by their exact formats). A draw with other bindings simply
 * compiles its own variant. */
static bool
rp_predict_key(const struct mfrp_pipeline *p, struct rp_key *key)
{
   if (p->vs.tex_mask || p->vs.smp_mask || (p->fs.tex_mask & ~p->fs.tmu_tex_mask) ||
       (p->fs.smp_mask & ~p->fs.tmu_smp_mask))
      return false;
   struct mfrp_stage_bindings *vb = calloc(2, sizeof(*vb));
   if (!vb)
      return false;
   struct mfrp_stage_bindings *fb = vb + 1;
   for (unsigned t = 0; t < MFCS_MAX_TEXTURES; t++) {
      if (!(p->fs.tex_mask & (1u << t)))
         continue;
      fb->textures[t].handle = 1;
      fb->textures[t].pixel_format = 115;   /* MTLPixelFormatRGBA16Float: the class of every non-32-bit format */
      fb->textures[t].width = fb->textures[t].height = 1;
      fb->textures[t].pitch = 8;
   }
   char err[64];
   memset(key, 0, sizeof(*key));
   const bool ok = rp_stage_key(p, &p->vs, vb, key->vertex.format, key->vertex.swizzle, key->vertex.sampler, "vertex", err, sizeof(err)) &&
                   rp_stage_key(p, &p->fs, fb, key->fs_tex, key->fs_swz, key->fs_smp, "fragment", err, sizeof(err));
   free(vb);
   rp_predict_prim(p, key);
   if (ok)
      rp_canonical_key(p, key);
   return ok;
}

/* ---- passes ---------------------------------------------------------------- */

struct rp_chunk {
   struct rp_chunk *next;
   uint32_t used, cap;
   struct mf_bo bo[];
};

/* A desktop pass with more draws than this renders the whole bounding box of its draws. */
#define RP_BOUND_DRAWS 64
/* Apple's largest offset of a visibility result is 262,136 bytes. */
#define RP_MAX_COUNTERS 32768u
#define RP_BO_COUNTERS 1024u

struct mfrp_pass {
   struct mfrp_output output;
   bool writes_memory;             /* a draw used a pipeline that stores to buffers or textures */
   struct mfrp_ticket *ticket;
   struct mf_submit_cl submitted;
   uint64_t receipt;               /* 0 while a shared pass waits in the compositor's job */
   const void *share;              /* the compositor's surface it can join, until the pass ends */
   bool shared;                    /* it has joined */
   bool post_sync;
   struct mf_job job;
   struct mf_job_pool *pool;
   struct mf_bo *arena[64];        /* upload BOs: parameter blocks, setBytes data */
   uint32_t narena, arena_used;
   struct rp_chunk *wraps;         /* struct mf_bo wrappers of client BOs (the job points at them) */
   uint32_t width, height;
   bool has_depth, has_stencil;
   struct mf_bo *zero_bo;          /* zeroed memory for declared-but-unbound buffers */
   uint32_t zero_off;
   /* textures the TMU samples: UIF copies made by the TFU right before the job runs */
   struct rp_shadow {
      uint32_t handle, offset, pitch, width, height, mtl;
      struct mf_surface src, dst;
      /* a mipmapped texture: its raster levels (src) go into the mip chain 'mt' (dst level 0) */
      uint32_t levels;
      uint32_t level_offset[MFCS_MAX_LEVELS], level_pitch[MFCS_MAX_LEVELS];
      struct mf_miptree mt;
      struct shadow_cache_ent *cache_ent;
      bool needs_copy;
      uint64_t receipts[MFCS_MAX_LEVELS]; /* queued copies, one per level, checked once the pass has run */
   } shadow[RP_MAX_SHADOWS];
   uint32_t nshadow;
   uint32_t nshadow_copied;        /* shadows the TFU has filled (before an earlier job) */
   bool failed;
   /* A pass whose draws do not fit one V3D job (MF_MAX_JOB_BOS buffers, control
    * list space) runs as several jobs in order: each one after the first loads
    * the previous job's attachments. Transient aspects need scratch only on split. */
   struct mf_rt_target rts[MFRP_MAX_RTS];
   uint32_t nrt;
   uint32_t samples;               /* 1, or 4: 4x tile buffer (mf_job.msaa), attachments in V3D's sample layout */
   uint32_t layers;                /* layered pass: 1, or renderTargetArrayLength */
   struct mf_surface resolve_surf[MFRP_MAX_RTS];   /* resolve textures (bo NULL: none) */
   bool zs_on;
   enum mf_format zs_fmt;
   float zs_clear_depth;
   uint8_t zs_clear_stencil;
   struct mf_zs_target zs[2];   /* depth and stencil, independently loaded and stored */
   struct mf_bo *zs_scratch[2];
   uint8_t *vis_results;
   size_t vis_size;
   bool vis_add;                   /* add to what the buffer holds */
   uint8_t *vis_mode;              /* of each result: 0 not used, 1 boolean, 2 counting */
   struct mf_bo *vis_bo[RP_MAX_COUNTERS / RP_BO_COUNTERS];   /* the GPU's counters */
   uint32_t njobs, draws_done;
   uint32_t barriers;              /* jobs ended by mfrp_pass_barrier */
   void (*prepare_split)(void *);
   void *prepare_ctx;
   /* These refer to pass-owned arena uploads or client BO wrappers, never
    * caller setBytes pointers. The mirrors themselves are resolved at submit. */
   struct rp_qc_bounds {
      const struct mf_bo *vertex, *matrix, *index;
      uint32_t voff, moff, ioff, n, index_bytes, vertex_bytes;
      struct mf_rect clip;
      bool strip;
   } qc[RP_BOUND_DRAWS];
   uint64_t gpu_us;
};

/* job pools (control lists, tile state) reused across passes */
#define RP_MAX_POOLS 16
#define RP_APP_POOLS 4   /* an application's pools can hold the large lists */
/* A pass has a pool from mfrp_pass_begin until it retires. An application that encodes on several threads can have
 * many passes open, so only its submitted passes stay below RP_APP_POOLS. One pool is left for building the next pass.
 * Submitted passes retain their job, tile memory, uploads, pinned images and BO wrappers. */
static struct mfrp_pass *in_flight[RP_MAX_POOLS - 1];
static _Atomic unsigned in_flight_count;
static void rp_retire_locked(void);
static struct mf_job_pool *g_rp_pools[RP_MAX_POOLS];
static bool g_rp_pool_busy[RP_MAX_POOLS];

static bool
rp_window_server(void)
{
   static int known = -1;
   if (known < 0) {
      const char *prog = getprogname();
      known = prog && !strcmp(prog, "WindowServer");
   }
   return known;
}

static unsigned
rp_in_flight_limit(void)
{
   return (rp_window_server() ? RP_MAX_POOLS : RP_APP_POOLS) - 1;
}

/* A capacity break stores the current attachment and reloads it. Keep
 * layered, MSAA, depth/stencil and multiple-target apps on the large
 * lists to minimize intermediate stores. */
static bool
rp_compact(const struct mfrp_pass_desc *d, uint32_t nrt)
{
   if (rp_window_server())
      return true;
   const char *test = getenv("MFRP_COMPACT_TEST");
   if (test && !strcmp(test, "0"))
      return false;
   return nrt == 1 && d->samples <= 1 && d->layers <= 1 &&
          !d->depth.pixel_format && !d->stencil.pixel_format;
}

static struct mf_job_pool *
rp_pool_get(bool compact)
{
   /* Reuse a matching idle pool first. Resize an idle one rather than
    * have more pools than passes in flight need. */
   unsigned empty = RP_MAX_POOLS, idle = RP_MAX_POOLS, pick = RP_MAX_POOLS, pools = 0;
   for (unsigned i = 0; i < RP_MAX_POOLS; i++) {
      pools += g_rp_pools[i] != NULL;
      if (g_rp_pool_busy[i])
         continue;
      if (!g_rp_pools[i]) {
         if (empty == RP_MAX_POOLS)
            empty = i;
      } else if ((g_rp_pools[i]->bcl_size == 0) == compact) {
         pick = i;
         break;
      } else {
         idle = i;
      }
   }
   if (pick == RP_MAX_POOLS) {
      pick = empty != RP_MAX_POOLS && (idle == RP_MAX_POOLS || pools <= rp_in_flight_limit()) ? empty : idle;
      if (pick == RP_MAX_POOLS)
         return NULL;
      if (g_rp_pools[pick]) {
         mf_job_pool_finish(&g_dev, g_rp_pools[pick]);
      } else {
         g_rp_pools[pick] = calloc(1, sizeof(struct mf_job_pool));
         if (!g_rp_pools[pick])
            return NULL;
      }
      if (!compact) {
         g_rp_pools[pick]->bcl_size = 1u << 20;
         g_rp_pools[pick]->indirect_size = 8u << 20;
      }
   }
   g_rp_pool_busy[pick] = true;
   return g_rp_pools[pick];
}

static void
rp_pool_put(struct mf_job_pool *pool)
{
   for (unsigned i = 0; i < RP_MAX_POOLS; i++)
      if (g_rp_pools[i] == pool)
         g_rp_pool_busy[i] = false;
}

/* Reusable BO pool for mfrp transient buffers (mfrp_tex shadows, mfrp_upload arenas, mfrp_zs)
 * to eliminate per-pass kernel BO alloc / zero-fill / dc civac / V3D MMU map+unmap churn.
 * Always called with g_lock held. */
#define RP_BO_POOL_MAX      24u
#define RP_BO_POOL_MAX_BYTES (64u * 1024u * 1024u)
static struct mf_bo *g_rp_bo_pool[RP_BO_POOL_MAX];
static uint32_t g_rp_bo_pool_n = 0;
static uint64_t g_rp_bo_pool_bytes = 0;

static struct mf_bo *
rp_bo_take_locked(uint32_t size, bool need_map, const char *tag)
{
   uint32_t best = RP_BO_POOL_MAX;
   uint32_t best_sz = ~0u;
   for (uint32_t i = 0; i < g_rp_bo_pool_n; i++) {
      struct mf_bo *b = g_rp_bo_pool[i];
      if (!b || b->size < size)
         continue;
      /* Keep GPU-only buffers unmapped so the kernel can skip cache maintenance. */
      if ((b->map != NULL) != need_map)
         continue;
      /* Accept exact match or up to 2x requested size to avoid memory bloat */
      if (b->size > size * 2u && b->size > 256u * 1024u)
         continue;
      if (b->size < best_sz) {
         best_sz = b->size;
         best = i;
         if (b->size == size)
            break;
      }
   }
   if (best < g_rp_bo_pool_n) {
      struct mf_bo *b = g_rp_bo_pool[best];
      g_rp_bo_pool_bytes -= b->size;
      for (uint32_t i = best + 1u; i < g_rp_bo_pool_n; i++)
         g_rp_bo_pool[i - 1u] = g_rp_bo_pool[i];
      g_rp_bo_pool[--g_rp_bo_pool_n] = NULL;
      b->upload_bytes = 0;
      return b;
   }
   return mf_bo_create_ex(&g_dev, size, tag, need_map);
}

static void
rp_bo_give_locked(struct mf_bo *bo)
{
   if (!bo)
      return;
   if (bo->size > RP_BO_POOL_MAX_BYTES / 2u) {
      mf_bo_destroy(&g_dev, bo);
      return;
   }
   while (g_rp_bo_pool_n >= RP_BO_POOL_MAX ||
          (g_rp_bo_pool_n > 0 && g_rp_bo_pool_bytes + bo->size > RP_BO_POOL_MAX_BYTES)) {
      struct mf_bo *ev = g_rp_bo_pool[0];
      g_rp_bo_pool_bytes -= ev->size;
      for (uint32_t i = 1u; i < g_rp_bo_pool_n; i++)
         g_rp_bo_pool[i - 1u] = g_rp_bo_pool[i];
      g_rp_bo_pool[--g_rp_bo_pool_n] = NULL;
      mf_bo_destroy(&g_dev, ev);
   }
   g_rp_bo_pool[g_rp_bo_pool_n++] = bo;
   g_rp_bo_pool_bytes += bo->size;
}

/* ------------------------------------------------------------------------ *
 * Persistent LRU UIF shadow cache (shared by mfrp and CSD TMU).
 *
 * Keyed by (handle, offset, width, height, pitch, format, levels, gen) where
 * gen != 0 is a monotonic texture-content generation counter maintained by
 * the caller (bumped on every CPU or GPU write, IOSurfaceGetSeed change, or
 * BO free). Unmapped GPU-only BOs (need_map=false, no_sync=true) are reused
 * across passes and frames with 0 TFU copies and 0 dc civac on cache hit.
 * Always called with g_lock held.
 * ------------------------------------------------------------------------ */
/* Keep enough shadows for reuse across WindowServer frames. Eviction forces another TFU copy. */
#define RP_SHADOW_CACHE_MAX       64u
#define RP_SHADOW_CACHE_MAX_BYTES (128u * 1024u * 1024u)

struct shadow_cache_ent {
   uint32_t handle, offset, width, height, pitch, surface_id;
   enum mf_format format;
   uint32_t levels;
   uint32_t level_offset[MFCS_MAX_LEVELS], level_pitch[MFCS_MAX_LEVELS];
   uint64_t gen;
   struct mf_miptree mt;
   struct mf_surface dst;
   uint32_t dirty_levels; /* valid layout, these images need a TFU refresh before sampling */
   bool valid;
   bool evicted;
   uint32_t pins;
   uint64_t lru_tick;
};

static struct shadow_cache_ent *g_shadow_cache[RP_SHADOW_CACHE_MAX];
static uint32_t g_shadow_cache_n = 0;
static uint64_t g_shadow_cache_bytes = 0;
static uint64_t g_shadow_lru = 0;

static void
shadow_cache_remove_at_locked(uint32_t idx)
{
   struct shadow_cache_ent *ent = g_shadow_cache[idx];
   g_shadow_cache_bytes -= ent->dst.bo ? ent->dst.bo->size : 0;
   for (uint32_t i = idx + 1u; i < g_shadow_cache_n; i++)
      g_shadow_cache[i - 1u] = g_shadow_cache[i];
   g_shadow_cache[--g_shadow_cache_n] = NULL;
   ent->evicted = true;
   if (ent->pins == 0) {
      rp_bo_give_locked(ent->dst.bo);
      free(ent);
   }
}

static void
shadow_cache_clear_locked(void)
{
   for (uint32_t i = 0; i < g_shadow_cache_n; i++) {
      struct shadow_cache_ent *ent = g_shadow_cache[i];
      if (!ent) continue;
      ent->evicted = true;
      if (ent->pins == 0) {
         if (ent->dst.bo && g_ok)
            mf_bo_destroy(&g_dev, ent->dst.bo);
         free(ent);
      }
      g_shadow_cache[i] = NULL;
   }
   g_shadow_cache_n = 0;
   g_shadow_cache_bytes = 0;
   for (uint32_t i = 0; i < g_rp_bo_pool_n; i++) {
      if (g_rp_bo_pool[i] && g_ok)
         mf_bo_destroy(&g_dev, g_rp_bo_pool[i]);
      g_rp_bo_pool[i] = NULL;
   }
   g_rp_bo_pool_n = 0;
   g_rp_bo_pool_bytes = 0;
}

static void
shadow_cache_invalidate_locked(uint32_t handle, uint32_t sid)
{
   if (!handle && !sid)
      return;
   for (uint32_t i = 0; i < g_shadow_cache_n; ) {
      if (g_shadow_cache[i]->handle == handle || (sid && g_shadow_cache[i]->surface_id == sid))
         shadow_cache_remove_at_locked(i);
      else
         i++;
   }
}

static bool
shadow_cache_matches(const struct shadow_cache_ent *ent, const struct mfcs_texture *bt, enum mf_format mf,
                     uint32_t lvls)
{
   if (ent->handle != bt->handle || ent->offset != bt->offset || ent->width != bt->width ||
       ent->height != bt->height || ent->pitch != bt->pitch || ent->format != mf ||
       (lvls != 1 && ent->levels != lvls) || ent->gen != bt->gen)
      return false;
   for (uint32_t l = 1; l < lvls; l++)
      if (ent->level_offset[l] != bt->level_offset[l] || ent->level_pitch[l] != bt->level_pitch[l])
         return false;
   return true;
}

/* A base-only binding can share the level-zero address of a complete
 * tiled chain. Restrict its advertised LOD and refresh only that image.
 * A full-chain reader still needs every layout field to agree. */
static uint32_t
shadow_dirty_for_view(const struct shadow_cache_ent *ent, uint32_t levels)
{
   return levels == 1 ? ent->dirty_levels & 1u : ent->dirty_levels;
}

/* A private raster mip chain can be sampled and then updated one image at
 * a time. Keep only the exact old layout. Never reuse a view, a different
 * generation, or an entry whose transfer did not complete. */
static void
shadow_cache_store_mip_locked(const struct mf_surface *rt, const struct mfcs_texture *root, uint64_t next_gen)
{
   for (uint32_t i = 0; i < g_shadow_cache_n; ) {
      struct shadow_cache_ent *e = g_shadow_cache[i];
      if (e->handle != rt->bo->handle) {
         i++;
         continue;
      }
      uint32_t changed = 0;
      if (root && root->gen && next_gen && root->gen != next_gen && e->valid &&
          root->kind == MFCS_TEX_2D && root->layers <= 1 && root->levels > 1 &&
          root->levels <= MFCS_MAX_LEVELS && rt->tiling == MF_TILING_RASTER &&
          shadow_cache_matches(e, root, rt->format, root->levels)) {
         for (uint32_t l = 0; l < e->levels; ++l)
            if (e->level_offset[l] == rt->offset && e->level_pitch[l] == rt->stride &&
                e->mt.slice[l].width == rt->width && e->mt.slice[l].height == rt->height)
               changed |= 1u << l;
      }
      if (!changed) {
         shadow_cache_remove_at_locked(i);
         continue;
      }
      e->dirty_levels |= changed;
      e->gen = next_gen;
      i++;
   }
}

static void
shadow_cache_evict_for_locked(uint32_t need_bytes, uint32_t handle, uint32_t offset)
{
   /* First drop any unpinned stale entry for the exact same (handle, offset). */
   for (uint32_t i = 0; i < g_shadow_cache_n; ) {
      struct shadow_cache_ent *e = g_shadow_cache[i];
      if (e->pins == 0 && e->handle == handle && e->offset == offset)
         shadow_cache_remove_at_locked(i);
      else
         i++;
   }
   while (g_shadow_cache_n >= RP_SHADOW_CACHE_MAX ||
          (g_shadow_cache_n > 0 && g_shadow_cache_bytes + need_bytes > RP_SHADOW_CACHE_MAX_BYTES)) {
      uint32_t victim = RP_SHADOW_CACHE_MAX;
      uint64_t best_lru = ~0ull;
      for (uint32_t i = 0; i < g_shadow_cache_n; i++) {
         if (g_shadow_cache[i]->pins == 0 && g_shadow_cache[i]->lru_tick < best_lru) {
            best_lru = g_shadow_cache[i]->lru_tick;
            victim = i;
         }
      }
      if (victim >= g_shadow_cache_n)
         break;
      shadow_cache_remove_at_locked(victim);
   }
}

static void
shadow_cache_unpin_locked(struct shadow_cache_ent *ent)
{
   if (!ent)
      return;
   if (ent->pins > 0)
      ent->pins--;
   if (ent->pins == 0 && (ent->evicted || !ent->valid)) {
      if (!ent->evicted) {
         for (uint32_t i = 0; i < g_shadow_cache_n; i++) {
            if (g_shadow_cache[i] == ent) {
               shadow_cache_remove_at_locked(i);
               return;
            }
         }
      }
      rp_bo_give_locked(ent->dst.bo);
      free(ent);
   }
}

static int
tfu_fill_shadow_locked(const struct mf_surface *src_l0, const struct mf_surface *dst_l0,
                       uint32_t levels, uint32_t copy_mask, const uint32_t level_offset[MFCS_MAX_LEVELS],
                       const uint32_t level_pitch[MFCS_MAX_LEVELS], const struct mf_miptree *mt,
                       uint32_t width, uint32_t height, uint32_t mtl, uint64_t *receipts, char *err, size_t err_size)
{
   if (mf_perf_tracing() && width >= 1280 && height >= 720)
      mf_perf_trace("S%u.%u/f%u/%ux%u/l%u/c%u", src_l0->bo->handle, src_l0->offset, mtl, width, height,
                    levels, (unsigned)src_l0->bo->no_sync);
   const uint64_t t0 = mf_perf_now_ns();
   struct mf_submit_tfu tfu;
   if (levels > 1) {
      /* Sync the source raster BO once before the mip loop instead of
       * re-syncing on every level (dst is an unmapped UIF shadow with no_sync=true). */
      if (!src_l0->bo->no_sync && g_dev.ops->bo_sync &&
          !g_dev.ops->bo_sync(g_dev.backend, src_l0->bo)) {
         snprintf(err, err_size, "mip chain source cache sync failed (%ux%u, format %u)", width, height, mtl);
         mf_perf_record_shadow_tfu(mf_perf_now_ns() - t0);
         return 0;
      }
      for (uint32_t l = 0; l < levels; l++) {
         if (!(copy_mask & (1u << l)))
            continue;
         struct mf_surface src, dst;
         mf_surface_init_miptree_level(&dst, dst_l0->bo, 0, mt, l, dst_l0->format);
         mf_surface_init_raster(&src, src_l0->bo, level_offset[l], dst.width, dst.height, level_pitch[l],
                                src_l0->format);
         if (!mf_tfu_raster_to_uif(&g_dev, &src, &dst, &tfu)) {
            snprintf(err, err_size, "mip level %u copy for sampling failed (%ux%u, format %u)", l, dst.width,
                     dst.height, mtl);
            mf_perf_record_shadow_tfu(mf_perf_now_ns() - t0);
            return 0;
         }
         if (tfu.bo_handles[1])
            tfu.bo_pre_nosync_mask |= (1u << 1);
         if (receipts ? !(receipts[l] = mf_iokit_submit_tfu_async(g_kio_used, &tfu))
                      : !g_dev.ops->submit_tfu(g_dev.backend, &tfu)) {
            snprintf(err, err_size, "mip level %u copy for sampling failed (%ux%u, format %u)", l, dst.width,
                     dst.height, mtl);
            mf_perf_record_shadow_tfu(mf_perf_now_ns() - t0);
            return 0;
         }
      }
      mf_perf_record_shadow_tfu(mf_perf_now_ns() - t0);
      return 1;
   }
   bool ok = mf_tfu_raster_to_uif(&g_dev, src_l0, dst_l0, &tfu);
   if (ok && receipts)
      ok = (receipts[0] = mf_iokit_submit_tfu_async(g_kio_used, &tfu)) != 0;
   else if (ok)
      ok = g_dev.ops->submit_tfu(g_dev.backend, &tfu);
   if (!ok) {
      snprintf(err, err_size, "texture copy for sampling failed (%ux%u, format %u)", width, height, mtl);
      mf_perf_record_shadow_tfu(mf_perf_now_ns() - t0);
      return 0;
   }
   mf_perf_record_shadow_tfu(mf_perf_now_ns() - t0);
   return 1;
}

static int
shadow_acquire_and_copy_locked(const struct mfcs_texture *bt, enum mf_format mf,
                               struct cs_shadow_ref *out, char *err, size_t err_size)
{
   memset(out, 0, sizeof(*out));
   const uint32_t lvls = bt->levels > 1 ? bt->levels : 1;
   out->handle = bt->handle;
   out->offset = bt->offset;
   out->pitch = bt->pitch;
   out->width = bt->width;
   out->height = bt->height;
   out->levels = lvls;
   out->format = mf;

   if (bt->gen != 0) {
      for (uint32_t i = 0; i < g_shadow_cache_n; i++) {
         struct shadow_cache_ent *ent = g_shadow_cache[i];
         if (ent->valid && shadow_cache_matches(ent, bt, mf, lvls)) {
            const uint32_t dirty = shadow_dirty_for_view(ent, lvls);
            if (dirty) {
               if (ent->pins) continue;
               struct mf_bo raster;
               struct mf_surface src;
               wrap_bo_ex(&raster, bt->handle, bt->va, tex_byte_span(bt), bt->gpu_clean != 0, true);
               mf_surface_init_raster(&src, &raster, bt->offset, bt->width, bt->height, bt->pitch, mf);
               if (!tfu_fill_shadow_locked(&src, &ent->dst, lvls, dirty, ent->level_offset,
                                           ent->level_pitch, &ent->mt, bt->width, bt->height,
                                           bt->pixel_format, NULL, err, err_size)) {
                  ent->valid = false;
                  return 0;
               }
               ent->dirty_levels &= ~dirty;
            }
            ent->lru_tick = ++g_shadow_lru;
            ent->pins++;
            mf_perf_record_shadow_hit();
            out->cache_ent = ent;
            out->dst = ent->dst;
            out->dst.levels = lvls;
            return 1;
         }
      }
   }
   mf_perf_record_shadow_miss();

   struct mf_miptree mt;
   const bool mipped = lvls > 1;
   if (mipped && (lvls > MFCS_MAX_LEVELS || !mf_miptree_layout(&mt, bt->width, bt->height, mf, lvls))) {
      snprintf(err, err_size, "%ux%u texture with %u mip levels", bt->width, bt->height, lvls);
      return 0;
   }
   const uint32_t need = mipped ? mt.size : mf_surface_uif_size_fmt(bt->width, bt->height, mf);
   const bool cacheable = bt->gen != 0 && need <= RP_SHADOW_CACHE_MAX_BYTES / 2u;
   if (cacheable)
      shadow_cache_evict_for_locked(need, bt->handle, bt->offset);

   struct mf_bo *dst_bo = rp_bo_take_locked(need, false, "mfrp_tex");
   if (!dst_bo) {
      snprintf(err, err_size, "out of GPU memory for a %ux%u texture copy", bt->width, bt->height);
      return 0;
   }
   struct mf_surface dst_surf;
   if (mipped)
      mf_surface_init_miptree_level(&dst_surf, dst_bo, 0, &mt, 0, mf);
   else
      mf_surface_init_uif(&dst_surf, dst_bo, 0, bt->width, bt->height, mf);

   struct mf_bo src_bo;
   wrap_bo_ex(&src_bo, bt->handle, bt->va, tex_byte_span(bt), bt->gpu_clean != 0, true);
   struct mf_surface src_surf;
   mf_surface_init_raster(&src_surf, &src_bo, bt->offset, bt->width, bt->height, bt->pitch, mf);
   uint32_t loff[MFCS_MAX_LEVELS], lpit[MFCS_MAX_LEVELS];
   loff[0] = bt->offset;
   lpit[0] = bt->pitch;
   for (uint32_t l = 1; l < lvls; l++) {
      loff[l] = bt->level_offset[l];
      lpit[l] = bt->level_pitch[l];
   }
   if (!tfu_fill_shadow_locked(&src_surf, &dst_surf, lvls, UINT32_MAX, loff, lpit, &mt,
                               bt->width, bt->height, bt->pixel_format, NULL, err, err_size)) {
      rp_bo_give_locked(dst_bo);
      return 0;
   }

   if (cacheable && g_shadow_cache_n < RP_SHADOW_CACHE_MAX &&
       g_shadow_cache_bytes + dst_bo->size <= RP_SHADOW_CACHE_MAX_BYTES) {
      struct shadow_cache_ent *ent = calloc(1, sizeof(*ent));
      if (ent) {
         ent->handle = bt->handle;
         ent->surface_id = bt->surface_id;
         ent->offset = bt->offset;
         ent->width = bt->width;
         ent->height = bt->height;
         ent->pitch = bt->pitch;
         ent->format = mf;
         ent->levels = lvls;
         ent->gen = bt->gen;
         for (uint32_t l = 0; l < lvls; l++) {
            ent->level_offset[l] = loff[l];
            ent->level_pitch[l] = lpit[l];
         }
         if (mipped)
            ent->mt = mt;
         ent->dst = dst_surf;
         ent->valid = true;
         ent->pins = 1;
         ent->lru_tick = ++g_shadow_lru;
         g_shadow_cache[g_shadow_cache_n++] = ent;
         g_shadow_cache_bytes += dst_bo->size;
         out->cache_ent = ent;
         out->dst = ent->dst;
         return 1;
      }
   }
   out->uncached_bo = dst_bo;
   out->dst = dst_surf;
   return 1;
}

static void
shadow_ref_release_locked(struct cs_shadow_ref *ref)
{
   if (ref->cache_ent) {
      shadow_cache_unpin_locked(ref->cache_ent);
      ref->cache_ent = NULL;
   } else if (ref->uncached_bo) {
      rp_bo_give_locked(ref->uncached_bo);
      ref->uncached_bo = NULL;
   }
}

void
mfcs_invalidate_bo(uint32_t handle)
{
   if (!handle)
      return;
   pthread_mutex_lock(&g_lock);
   shadow_cache_invalidate_locked(handle, 0);
   pthread_mutex_unlock(&g_lock);
}

/* Per-frame breakdown log for measurement runs, off unless the flag file exists: WindowServer polls
 * /private/tmp/pectin_perf_frames every 16 frames; while it exists, every frame appends one line to
 * /private/tmp/pectin_perf_frames.log (truncated when the flag appears, so each run starts empty;
 * at most PERF_FRAMES_MAX lines per run). Times in microseconds. */
#define PERF_FRAMES_FLAG "/private/tmp/pectin_perf_frames"
#define PERF_FRAMES_LOG  "/private/tmp/pectin_perf_frames.log"
#define PERF_FRAMES_MAX  20000u

static void
perf_frames_log(const struct mf_perf_counters *c)
{
   static unsigned polls, lines;
   static int fd = -1;
   static uint64_t last_t, last_thr, last_u, last_s;
   static pthread_t last_thread;
   if ((polls++ & 15u) == 0) {
      struct stat st;
      if (stat(PERF_FRAMES_FLAG, &st) == 0) {
         if (fd < 0) {
            fd = open(PERF_FRAMES_LOG, O_WRONLY | O_CREAT | O_TRUNC | O_APPEND | O_CLOEXEC, 0644);
            lines = 0;
            last_t = 0;
            if (fd >= 0) {
               Dl_info di;
               char hdr[256];
               int n = snprintf(hdr, sizeof(hdr), "# perf_frames pid=%d image=%s base=%p (us; k: n/us(gpu us))\n",
                                (int)getpid(), dladdr((void *)perf_frames_log, &di) && di.dli_fname ? di.dli_fname : "?",
                                dladdr((void *)perf_frames_log, &di) ? di.dli_fbase : NULL);
               if (n > 0 && (size_t)n < sizeof(hdr))
                  (void)write(fd, hdr, (size_t)n);
            }
         }
      } else if (fd >= 0) {
         close(fd);
         fd = -1;
      }
   }
   const bool traced = mf_perf_tracing();
   if (fd < 0 || lines >= PERF_FRAMES_MAX) {
      if (traced) {
         char sink[8];
         mf_perf_set_tracing(false);
         (void)mf_perf_trace_take(sink, sizeof(sink));
      }
      return;
   }
   const uint64_t t = mf_perf_now_ns() / 1000u;
   const uint64_t thr = clock_gettime_nsec_np(CLOCK_THREAD_CPUTIME_ID) / 1000u;
   struct rusage ru;
   getrusage(RUSAGE_SELF, &ru);
   const uint64_t u = (uint64_t)ru.ru_utime.tv_sec * 1000000u + (uint64_t)ru.ru_utime.tv_usec;
   const uint64_t sy = (uint64_t)ru.ru_stime.tv_sec * 1000000u + (uint64_t)ru.ru_stime.tv_usec;
   const bool same_thread = last_t && pthread_equal(last_thread, pthread_self());
   char top[200] = "";
   size_t tl = 0;
   for (unsigned i = 0; i < sizeof(c->flush_top) / sizeof(c->flush_top[0]) && c->flush_top[i].ra; i++) {
      Dl_info di;
      const uintptr_t off = dladdr((void *)c->flush_top[i].ra, &di) && di.dli_fbase
                               ? c->flush_top[i].ra - (uintptr_t)di.dli_fbase : c->flush_top[i].ra;
      int n = snprintf(top + tl, sizeof(top) - tl, "%s+0x%lx:%u:%llu", i ? "," : "", (unsigned long)off,
                       c->flush_top[i].n, (unsigned long long)(c->flush_top[i].ns / 1000u));
      if (n <= 0 || (size_t)n >= sizeof(top) - tl)
         break;
      tl += (size_t)n;
   }
   char line[1536];
   int n = snprintf(line, sizeof(line),
      "t=%llu dt=%lld thr=%lld pu=%lld ps=%lld csd=%llu/%u sh=%llu/%u/%u mfrp=%llu/%u queued=%u/%u/%u mfws=%llu/%u "
      "sync=%llu/%u/%llu cl2=%u/%llu wait=%u/%llu lat=%u/%llu clsync=%u/%llu tfu=%u/%llu(%llu) "
      "kcsd=%u/%llu(%llu) busy=%u fl=%u/%u/%llu jobs=%u/%u/%u/%llu/%llu "
      "rpcl=%u/%u/%u rps=%u/%u/%u rpst=%u/%u/%u "
      "setup=%llu/%llu/%llu/%llu cache=%u/%u/%u/%u/%u scan=%llu/%u/%u/%u/%u/%u route=%u/%u/%u/%u/%u %s top=%s\n",
      (unsigned long long)t, last_t ? (long long)(t - last_t) : -1LL,
      same_thread ? (long long)(thr - last_thr) : -1LL, last_t ? (long long)(u - last_u) : -1LL,
      last_t ? (long long)(sy - last_s) : -1LL,
      (unsigned long long)(c->csd_ns / 1000u), c->csd_count,
      (unsigned long long)(c->shadow_tfu_ns / 1000u), c->shadow_hits, c->shadow_misses,
      (unsigned long long)(c->mfrp_ns / 1000u), c->mfrp_passes, c->queued_passes, c->queued_surfaces, c->queued_behind,
      (unsigned long long)(c->mfws_ns / 1000u), c->mfws_flushes,
      (unsigned long long)(c->sync_ns / 1000u), c->sync_calls, (unsigned long long)c->sync_bytes,
      c->k_cl_submits, (unsigned long long)(c->k_cl_submit_ns / 1000u),
      c->k_waits, (unsigned long long)(c->k_wait_ns / 1000u),
      c->job_lats, (unsigned long long)(c->job_lat_ns / 1000u),
      c->k_cl_syncs, (unsigned long long)(c->k_cl_sync_ns / 1000u),
      c->k_tfus, (unsigned long long)(c->k_tfu_ns / 1000u), (unsigned long long)c->k_tfu_gpu_us,
      c->k_csds, (unsigned long long)(c->k_csd_ns / 1000u), (unsigned long long)c->k_csd_gpu_us,
      c->k_busy, c->flush_calls, c->flush_work, (unsigned long long)(c->flush_ns / 1000u),
      c->jobs, c->jobs_load, c->jobs_clear, (unsigned long long)c->jobs_target_px, (unsigned long long)c->jobs_render_px,
      c->rp_bcl_peak, c->rp_indirect_peak, c->rp_rcl_peak,
      c->rp_cl_splits, c->rp_resource_splits, c->rp_barriers,
      c->rp_st_emit, c->rp_st_grid, c->rp_st_full,
      (unsigned long long)(c->air_ns / 1000), (unsigned long long)(c->variant_ns / 1000),
      (unsigned long long)(c->compiler_ns / 1000), (unsigned long long)(c->cache_ns / 1000),
      c->mem_hits, c->disk_hits, c->builds, c->disk_attempts, c->stored,
      (unsigned long long)(c->acquire_ns / 1000), c->direct, c->staged, c->fresh, c->full, c->fused,
      c->first_slot, c->same_source, c->other_slot, c->lost, c->remapped,
      traced ? " traced" : "", tl ? top : "-");
   if (n > 0 && (size_t)n < sizeof(line)) {
      (void)write(fd, line, (size_t)n);
      lines++;
   }
   if (traced) {
      /* the events of the traced frame, in order: J<w>x<h>/h<target handle>/d<draws>/L<load>/r<rendered px>:<us>
       * (render job, waited alone), C<kernel>:<us> (compute), T<us> (shadow TFU), F<us> (a wait for mfws work),
       * H<w>x<h>/f<pixel format>/<r: reused, n: new>/k<kept textures>/m<heap MiB> (heap texture),
       * W<textures>/<w>x<h>/<shader> (a wait because the CPU needs the memory), N<shaders>/i<QPU instructions>
       * (a shader pass's draw), G<w>x<h>/c<copies us>:<us> (that pass, run alone) */
      static char tb[8192 + 16];
      size_t tn = mf_perf_trace_take(tb + 6, sizeof(tb) - 7);
      memcpy(tb, "trace ", 6);
      tb[6 + tn] = '\n';
      (void)write(fd, tb, 7 + tn);
   }
   /* Alternate parity so a pair of different commits cannot hide one phase. */
   mf_perf_set_tracing(lines % 61u == 32u);
   last_t = t;
   last_thr = thr;
   last_thread = pthread_self();
   last_u = u;
   last_s = sy;
}

void
mfcs_perf_take(struct mfcs_perf_frame *out)
{
   struct mf_perf_counters c;
   mf_perf_take_reset(&c);
   if (PECTIN_GRAPHICS_DIAGNOSTICS)
      perf_frames_log(&c);
   if (!out)
      return;
   memset(out, 0, sizeof(*out));
   out->csd_us = c.csd_ns / 1000u;
   out->csd_count = c.csd_count;
   out->csd_top_us = c.csd_top_ns / 1000u;
   memcpy(out->csd_top_name, c.csd_top_name, sizeof(out->csd_top_name));
   out->shadow_tfu_us = c.shadow_tfu_ns / 1000u;
   out->shadow_hits = c.shadow_hits;
   out->shadow_misses = c.shadow_misses;
   out->mfrp_us = c.mfrp_ns / 1000u;
   out->mfrp_passes = c.mfrp_passes;
   out->mfws_us = c.mfws_ns / 1000u;
   out->mfws_flushes = c.mfws_flushes;
   out->sync_us = c.sync_ns / 1000u;
   out->sync_bytes = c.sync_bytes;
   out->sync_skipped_bytes = c.sync_skipped_bytes;
   out->sync_calls = c.sync_calls;
   out->sync_skipped = c.sync_skipped;
}

void
mfcs_perf_add_sync(uint64_t ns, uint64_t synced_bytes, uint64_t skipped_bytes,
                   uint32_t calls, uint32_t skipped)
{
   mf_perf_record_sync(ns, synced_bytes, skipped_bytes, calls, skipped);
}

static struct mf_bo *
rp_wrap_ex(struct mfrp_pass *ps, uint32_t handle, uint32_t va, uint32_t size, bool no_sync,
           bool no_post_sync, bool shared_read)
{
   if (!ps->wraps || ps->wraps->used == ps->wraps->cap) {
      const uint32_t cap = 128;
      struct rp_chunk *c = calloc(1, sizeof(*c) + cap * sizeof(struct mf_bo));
      if (!c)
         return NULL;
      c->cap = cap;
      c->next = ps->wraps;
      ps->wraps = c;
   }
   /* one wrapper per client BO: the job's BO list stays short */
   for (struct rp_chunk *c = ps->wraps; c; c = c->next)
      for (uint32_t i = 0; i < c->used; i++)
         if (c->bo[i].handle == handle && c->bo[i].offset == va) {   /* (buffers of a heap share its handle) */
            // A target or any unclassified binding wins in either order.
            c->bo[i].shared_read &= shared_read;
            if (!no_sync)
               c->bo[i].no_sync = false;
            if (!no_post_sync)
               c->bo[i].no_post_sync = false;
            if (size && size != ~0u && (c->bo[i].size == ~0u || size > c->bo[i].size))
               c->bo[i].size = size;
            return &c->bo[i];
         }
   struct mf_bo *bo = wrap_bo_ex(&ps->wraps->bo[ps->wraps->used++], handle, va, size, no_sync, no_post_sync);
   bo->shared_read = shared_read;
   return bo;
}

static struct mf_bo *
rp_wrap_buffer(struct mfrp_pass *ps, const struct mfcs_buffer *b, bool read_only)
{
   struct mf_bo *bo = rp_wrap_ex(ps, b->handle, b->va, ~0u, false, false, b->owned_bo && read_only);
   if (bo) bo->binning = true;
   if (bo && b->surface_id) bo->surface_id = b->surface_id;
   return bo;
}

/* 'size' bytes of upload memory: BO + offset + CPU pointer */
static void *
rp_alloc(struct mfrp_pass *ps, uint32_t size, struct mf_bo **bo, uint32_t *off)
{
   size = (size + 255u) & ~255u;
   if (!ps->narena || ps->arena_used + size > ps->arena[ps->narena - 1]->size) {
      if (ps->narena >= 64)
         return NULL;
      const uint32_t sz = size > RP_ARENA_SIZE ? size : RP_ARENA_SIZE;
      struct mf_bo *b = rp_bo_take_locked(sz, true, "mfrp_upload");
      if (!b || !b->map)
         return NULL;
      ps->arena[ps->narena++] = b;
      ps->arena_used = 0;
   }
   *bo = ps->arena[ps->narena - 1];
   *off = ps->arena_used;
   ps->arena_used += size;
   mf_bo_wrote(*bo, ps->arena_used);
   void *p = (uint8_t *)(*bo)->map + *off;
   memset(p, 0, size);
   return p;
}

static void
rp_release_shadows_locked(struct mfrp_pass *ps)
{
   for (uint32_t i = 0; i < ps->nshadow; i++) {
      if (ps->shadow[i].cache_ent) {
         shadow_cache_unpin_locked(ps->shadow[i].cache_ent);
         ps->shadow[i].cache_ent = NULL;
      } else {
         rp_bo_give_locked(ps->shadow[i].dst.bo);
      }
   }
   ps->nshadow = ps->nshadow_copied = 0;
}

/* The hardware takes 16 counters in a row, each row at a multiple of 1024 bytes (Mesa v3dv_query.c). */
static uint32_t
rp_counter_offset(uint32_t i)
{
   return i / 16 * 1024 + i % 16 * 4;
}

static void
rp_pass_free_locked(struct mfrp_pass *ps)
{
   mf_job_destroy(&ps->job);
   for (unsigned i = 0; i < ARRAY_SIZE(ps->vis_bo); ++i)
      if (ps->vis_bo[i])
         mf_bo_destroy(&g_dev, ps->vis_bo[i]);
   free(ps->vis_mode);
   for (unsigned i = 0; i < 2; ++i)
      if (ps->zs_scratch[i])
         rp_bo_give_locked(ps->zs_scratch[i]);
   rp_release_shadows_locked(ps);
   if (ps->pool)
      rp_pool_put(ps->pool);
   for (uint32_t i = 0; i < ps->narena; i++)
      rp_bo_give_locked(ps->arena[i]);
   for (struct rp_chunk *c = ps->wraps, *n; c; c = n) {
      n = c->next;
      free(c);
   }
   free(ps);
}

/* Damage brackets the actual GPU write, including a queued job's lifetime.
 * A failed store invalidates the region even if a different thread has
 * already consumed the first mark. */
static void
rp_mark_store(const struct mfrp_pass *ps, bool ok)
{
   const struct mfrp_output *out = &ps->output;
   if (!out->mark) return;
   const struct mf_rt_target *rt = &ps->job.rt[0];
   const struct mf_surface *s = &rt->surf;
   struct mf_rect r = {0};
   if (ok && !ps->failed && ps->njobs == 1 && ps->nrt == 1 && ps->samples == 1 &&
       ps->layers == 1 && !ps->zs_on && rt->store && rt->load == MF_LOAD_LOAD &&
       !rt->resolve.bo && s->bo && s->bo->handle == out->handle && !s->offset &&
       s->tiling == MF_TILING_RASTER && s->stride == out->pitch &&
       s->width == out->width && s->height == out->height &&
       ps->width == out->width && ps->height == out->height)
      r = ps->job.store_bounds;
   out->mark(out->sid, out->width, out->height, r.x0, r.y0, r.x1, r.y1);
}

/* The outcome of the pass's queued texture copies. They ran before its render job. */
static bool
rp_copies_ok(struct mfrp_pass *ps)
{
   bool ok = true;
   for (uint32_t i = 0; i < ps->nshadow_copied; i++) {
      struct rp_shadow *sh = &ps->shadow[i];
      for (uint32_t l = 0; l < sh->levels; l++) {
         if (sh->receipts[l] && !mf_iokit_wait_seqno(g_kio_used, sh->receipts[l])) {
            shadow_cache_invalidate_locked(sh->handle, 0);
            ok = false;
         }
         sh->receipts[l] = 0;
      }
   }
   return ok;
}

static int (*g_call_job)(const void *surface, struct mf_job *part, uint64_t *receipt);
static void (*g_submit_jobs)(void);

void
mfrp_set_shared_jobs(int (*call)(const void *surface, struct mf_job *part, uint64_t *receipt), void (*submit)(void))
{
   pthread_mutex_lock(&g_lock);
   g_call_job = call;
   g_submit_jobs = submit;
   pthread_mutex_unlock(&g_lock);
}

void
mfrp_pass_share(struct mfrp_pass *ps, const void *surface)
{
   ps->share = surface;
}

/* The queue number of a submitted pass. A shared one is sent off now if that has not happened. */
static uint64_t
rp_receipt(struct mfrp_pass *ps)
{
   uint64_t receipt = __atomic_load_n(&ps->receipt, __ATOMIC_ACQUIRE);
   if (!receipt) {
      g_submit_jobs();
      receipt = __atomic_load_n(&ps->receipt, __ATOMIC_ACQUIRE);
   }
   return receipt ? receipt : MF_PART_FAILED;
}

static void
rp_retire_locked(void)
{
   struct mfrp_pass *ps = in_flight[0];
   g_kio_used->last_fault = PECTIN_FAULT_NONE;
   bool ok = rp_copies_ok(ps);
   const uint64_t receipt = rp_receipt(ps);
   ok &= receipt != MF_PART_FAILED && mf_iokit_finish_cl(g_kio_used, &ps->submitted, receipt, ps->post_sync);
   rp_mark_store(ps, ok);
   if (!ok) {
      for (uint32_t i = 0; i < ps->nrt; i++)
         if (ps->rts[i].surf.bo) shadow_cache_invalidate_locked(ps->rts[i].surf.bo->handle, ps->output.sid);
      uint32_t none = PECTIN_FAULT_NONE;
      const uint32_t fault = g_kio_used->last_fault ? g_kio_used->last_fault : PECTIN_FAULT_OTHER;
      __atomic_compare_exchange_n(&ps->ticket->fault, &none, fault, false, __ATOMIC_RELAXED, __ATOMIC_RELAXED);
      __atomic_store_n(&ps->ticket->failed, 1, __ATOMIC_RELEASE);
   }
   --in_flight_count;
   memmove(in_flight, in_flight + 1, in_flight_count * sizeof(in_flight[0]));
   --g_kio_used->render_pending;
   __atomic_sub_fetch(&ps->ticket->outstanding, 1u, __ATOMIC_RELEASE);
   rp_pass_free_locked(ps);
}

static void
rp_drain_locked(void)
{
   while (in_flight_count) rp_retire_locked();
}

void
mfrp_desktop_barrier(void)
{
   if (!in_flight_count) return;
   pthread_mutex_lock(&g_lock);
   rp_drain_locked();
   pthread_mutex_unlock(&g_lock);
}

/* Search newest first, including earlier aliases after a matching read.
 * Only two reads of one owned allocation may pass each other. CPU access,
 * destruction and unknown bindings require exclusive access. */
static void
rp_wait_storage_locked(uint32_t handle, uint32_t va, bool shared_read, uint32_t sid)
{
   if (!handle && !sid) return;
   for (unsigned i = in_flight_count; i; --i) {
      const struct mfrp_pass *ps = in_flight[i - 1];
      if (sid && sid == ps->output.sid) {
         while (i--) rp_retire_locked();
         return;
      }
      for (const struct rp_chunk *c = ps->wraps; c; c = c->next) {
         for (uint32_t b = 0; b < c->used; ++b) {
            const struct mf_bo *prior = &c->bo[b];
            if (prior->handle != handle && !(sid && sid == prior->surface_id)) continue;
            if (!sid && shared_read && prior->shared_read && va && prior->offset == va)
               continue;
            while (i--) rp_retire_locked();
            return;
         }
      }
   }
}

static void
rp_wait_access_locked(uint32_t handle, uint32_t va, bool shared_read)
{
   rp_wait_storage_locked(handle, va, shared_read, 0);
}

static void
rp_wait_handle_locked(uint32_t handle)
{
   rp_wait_access_locked(handle, 0, false);
}

void
mfrp_wait_resource(uint32_t handle)
{
   if (!handle || !in_flight_count) return;
   pthread_mutex_lock(&g_lock);
   rp_wait_handle_locked(handle);
   pthread_mutex_unlock(&g_lock);
}

int
mfrp_format_resolves(uint32_t pixel_format)
{
   bool ok;
   const enum mf_format f = rp_rt_format(pixel_format, &ok);
   return ok && mf_format_tlb_resolvable(f);
}

int
mfrp_resource_idle(uint32_t handle)
{
   if (!handle || !in_flight_count) return true;
   bool idle = true;
   pthread_mutex_lock(&g_lock);
   for (unsigned i = 0; idle && i < in_flight_count; ++i) {
      for (const struct rp_chunk *c = in_flight[i]->wraps; idle && c; c = c->next)
         for (uint32_t b = 0; idle && b < c->used; ++b)
            idle = c->bo[b].handle != handle;
   }
   pthread_mutex_unlock(&g_lock);
   return idle;
}

void
mfrp_wait_surface(uint32_t handle, uint32_t sid)
{
   if (!in_flight_count) return;
   pthread_mutex_lock(&g_lock);
   rp_wait_storage_locked(handle, 0, false, sid);
   pthread_mutex_unlock(&g_lock);
}

void
mfrp_wait_writes(uint32_t handle, uint32_t va)
{
   if (!handle || !in_flight_count) return;
   pthread_mutex_lock(&g_lock);
   rp_wait_access_locked(handle, va, true);
   pthread_mutex_unlock(&g_lock);
}

void
mfrp_enqueue(struct mfrp_pass *pass, struct mfrp_ticket *ticket)
{
   pass->ticket = ticket;
}

/* MTLCommandBufferError: Internal 1, Timeout 2, PageFault 3, OutOfMemory 8. */
long
mfrp_metal_error(uint32_t fault, const char **why)
{
   switch (fault) {
   case PECTIN_FAULT_TIMEOUT: *why = "the GPU did not finish the work in time"; return 2;
   case PECTIN_FAULT_PAGE: *why = "the GPU accessed memory that is not mapped"; return 3;
   case PECTIN_FAULT_MEMORY: *why = "the GPU ran out of memory for binning"; return 8;
   default: *why = "the GPU reported an error"; return 1;
   }
}

int
mfrp_finish(struct mfrp_ticket *ticket)
{
   if (__atomic_load_n(&ticket->outstanding, __ATOMIC_ACQUIRE)) {
      pthread_mutex_lock(&g_lock);
      while (in_flight_count && __atomic_load_n(&ticket->outstanding, __ATOMIC_RELAXED))
         rp_retire_locked();
      pthread_mutex_unlock(&g_lock);
   }
   return !__atomic_load_n(&ticket->failed, __ATOMIC_ACQUIRE);
}

static enum mf_format
rp_zs_format(uint32_t depth_fmt, uint32_t stencil_fmt)
{
   if (depth_fmt == 250)
      return MF_FORMAT_D16;
   if (depth_fmt == 252 || depth_fmt == 260)
      return MF_FORMAT_D32F;
   (void)stencil_fmt;
   return MF_FORMAT_D24S8;   /* Depth24Unorm_Stencil8, Stencil8 */
}

/* Depth32Float_Stencil8 has no packed V3D load/store format. Within
 * each driver-owned image the first half holds D32F rows and the second
 * holds UIF S8. Raster S8 loads can stall on a narrow final tile. Keep
 * both halves 64-byte aligned and fit a full UIF block row even at 1x1. */
uint32_t
mfrp_zs_pitch(uint32_t width, uint32_t height)
{
   if (!width || !height)
      return 0;
   const uint32_t size = mf_surface_uif_size_fmt(width, height, MF_FORMAT_S8);
   const uint32_t row = (size + height - 1) / height;
   return 2 * (((row > width * 4 ? row : width * 4) + 63) & ~63u);
}

/* Raster S8 loads and stores fail in passes with a narrow last tile: wrong
 * pixels or a render-list timeout. Stencil8 is UIF S8 as well. The pitch is
 * wide enough that 'height' rows hold the padded image. */
uint32_t
mfrp_s8_pitch(uint32_t width, uint32_t height)
{
   if (!width || !height)
      return 0;
   const uint32_t size = mf_surface_uif_size_fmt(width, height, MF_FORMAT_S8);
   const uint32_t row = (size + height - 1) / height;
   return ((row > width ? row : width) + 63) & ~63u;
}

void
mfrp_s8_move(void *image, uint32_t width, uint32_t height, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
             void *rows, uint32_t pitch, int load)
{
   struct mf_surface s;
   mf_surface_init_uif(&s, NULL, 0, width, height, MF_FORMAT_S8);
   const enum v3d_tiling_mode tiling = s.tiling == MF_TILING_UIF_XOR ? V3D_TILING_UIF_XOR : V3D_TILING_UIF_NO_XOR;
   const uint32_t padded = s.padded_height_ub * 2 * v3d_utile_height(1);
   const struct pipe_box box = { .x = x, .y = y, .width = w, .height = h, .depth = 1 };
   if (load)
      v3d_load_tiled_image(rows, pitch, image, s.stride, tiling, 1, padded, &box);
   else
      v3d_store_tiled_image(image, s.stride, rows, pitch, tiling, 1, padded, &box);
}

void
mfcs_bind_depth_plane(struct mfcs_texture *tex)
{
   /* Each mip starts with D32F. Preserve its offset past all preceding
    * planes. Array slices need a separate image stride to skip stencil. */
   if (tex->pixel_format != 260 || !tex->owned_bo || tex->kind != MFCS_TEX_2D || tex->layers > 1 ||
       tex->levels > MFCS_MAX_LEVELS)
      return;
   tex->pixel_format = 252;
   tex->pitch /= 2;
   for (unsigned l = 0; l < tex->levels; ++l)
      tex->level_pitch[l] /= 2;
}

void
mfcs_bind_stencil_plane(struct mfcs_texture *tex, int combined)
{
   if (tex->kind != MFCS_TEX_2D && tex->kind != MFCS_TEX_2D_MS) {
      tex->handle = 0;
      return;
   }
   if (combined)
      tex->offset += tex->pitch * tex->height * (tex->kind == MFCS_TEX_2D_MS ? 2 : 1) / 2;
   tex->pixel_format = 253;
   tex->levels = 1;
}

static bool
rp_zs_attachment(struct mfrp_pass *ps, const struct mfrp_attachment *a, bool stencil,
                 char *err, size_t err_size)
{
   if (!a->pixel_format || (a->load != 1 && !a->store))
      return true;
   const char *name = stencil ? "stencil" : "depth";
   const bool combined = a->pixel_format == 260;
   const enum mf_format fmt = stencil ? MF_FORMAT_S8 : a->pixel_format == 250 ? MF_FORMAT_D16 : MF_FORMAT_D32F;
   if (!combined && a->pixel_format != (stencil ? 253 : fmt == MF_FORMAT_D16 ? 250 : 252)) {
      snprintf(err, err_size, "%s attachment format %u does not support load/store", name, a->pixel_format);
      return false;
   }
   const unsigned f = ps->samples == 4 ? 2 : 1;
   const uint32_t pitch = combined ? a->pitch / 2 : a->pitch;
   const uint64_t image = (uint64_t)a->pitch * a->height * f;
   const uint64_t end = a->offset + image + (uint64_t)(ps->layers - 1) * a->layer_stride;
   if (!a->handle || !a->va || a->width < ps->width || a->height < ps->height ||
       a->offset % 16 || pitch % 16 ||
       (combined && (a->pitch % 128 || a->offset % 64 || a->layer_stride % 64 ||
                     a->pitch < mfrp_zs_pitch(a->width * f, a->height * f))) ||
       (stencil && !combined &&
        (a->offset % 64 || a->layer_stride % 64 || a->pitch < mfrp_s8_pitch(a->width * f, a->height * f))) ||
       pitch < (uint64_t)f * a->width * mf_format_cpp(combined ? MF_FORMAT_D32F : fmt) ||
       end > UINT32_MAX || end > (uint64_t)UINT32_MAX + 1 - a->va ||
       (ps->layers > 1 && (a->layer_stride % 16 || a->layer_stride < image))) {
      snprintf(err, err_size, "%s attachment has invalid GPU memory or layout", name);
      return false;
   }
   struct mf_bo *bo = rp_wrap_ex(ps, a->handle, a->va, (uint32_t)end, a->gpu_clean, a->no_post_sync, false);
   if (!bo) {
      snprintf(err, err_size, "out of memory");
      return false;
   }
   struct mf_zs_target *t = &ps->zs[stencil];
   if (stencil)
      mf_surface_init_uif(&t->surf, bo, a->offset + (combined ? image / 2 : 0), a->width * f, a->height * f, fmt);
   else
      mf_surface_init_raster(&t->surf, bo, a->offset, a->width, a->height, pitch, fmt);
   t->load = a->load == 1;
   t->store = a->store != 0;
   t->layer_stride = a->layer_stride;
   return true;
}

static void
rp_zs_invalidate(const struct mfrp_pass *ps)
{
   for (unsigned i = 0; i < 2; ++i)
      if (ps->job.zs[i].store && !ps->zs_scratch[i] &&
          (!i || !ps->job.zs[0].store || ps->job.zs[0].surf.bo != ps->job.zs[i].surf.bo))
         shadow_cache_invalidate_locked(ps->job.zs[i].surf.bo->handle, 0);
}

/* indirect-list space a draw needs left over: its records, and at the job's end the generic
 * tile list of every layer (a layered pass: one per layer, under 256 bytes each) */
static uint32_t
rp_indirect_room(const struct mfrp_pass *ps)
{
   return 64 * 1024 + (ps->layers > 1 ? ps->layers * 256u : 0u);
}

/* Start the pass's next V3D job. The first job applies the pass's load
 * actions; later ones continue from what the previous job stored. */
static bool
rp_job_begin(struct mfrp_pass *ps)
{
   struct mf_rt_target rts[MFRP_MAX_RTS];
   memcpy(rts, ps->rts, sizeof(rts));
   if (ps->njobs)
      for (uint32_t i = 0; i < ps->nrt; i++)
         if (rts[i].surf.bo)
            rts[i].load = MF_LOAD_LOAD;
   if (!mf_job_begin_targets_layers(&g_dev, &ps->job, ps->pool, rts, ps->nrt, ps->width, ps->height, ps->samples,
                                    ps->layers))
      return false;
   bool all_load = true;
   for (uint32_t i = 0; i < ps->nrt; i++)
      if (rts[i].surf.bo && rts[i].load != MF_LOAD_LOAD)
         all_load = false;
   ps->job.render_bbox_only = all_load;
   if (ps->zs_on)
      mf_job_set_zs_targets(&ps->job, ps->zs, ps->zs_fmt, ps->zs_clear_depth, ps->zs_clear_stencil);
   ps->njobs++;
   return !ps->job.failed;
}

/* The pass's jobs and copies can go into the kernel's queue without waiting for them. */
static bool
rp_queues(const struct mfrp_pass *ps)
{
   return ps->ticket && g_kio_used && g_kio_used->queued_compute;
}

/* Fill the shadow copies the job about to run samples (TFU, raster -> UIF). */
static int
rp_copy_shadows(struct mfrp_pass *ps, char *err, size_t err_size)
{
   for (; ps->nshadow_copied < ps->nshadow; ps->nshadow_copied++) {
      struct rp_shadow *sh = &ps->shadow[ps->nshadow_copied];
      if (!sh->needs_copy)
         continue;
      /* A shared pass that still waits for its submission must sample the copy as it is now. */
      for (unsigned i = 0; i < in_flight_count; ++i) {
         struct mfrp_pass *prior = in_flight[i];
         if (__atomic_load_n(&prior->receipt, __ATOMIC_ACQUIRE))
            continue;
         for (uint32_t k = 0; k < prior->nshadow; ++k)
            if (prior->shadow[k].dst.bo->handle == sh->dst.bo->handle) {
               (void)rp_receipt(prior);
               break;
            }
      }
      /* A queued copy runs after the jobs submitted before it. A direct one, and a sync by the CPU, wait. */
      const bool queued = rp_queues(ps) && sh->dst.bo->no_sync;
      if (!queued || !sh->src.bo->no_sync)
         rp_wait_storage_locked(sh->handle, sh->src.bo->offset, sh->src.bo->shared_read, sh->src.bo->surface_id);
      const uint32_t dirty = sh->cache_ent ? shadow_dirty_for_view(sh->cache_ent, sh->levels) : 0;
      if (!tfu_fill_shadow_locked(&sh->src, &sh->dst, sh->levels, dirty ? dirty : UINT32_MAX,
                                  sh->level_offset, sh->level_pitch,
                                  &sh->mt, sh->width, sh->height, sh->mtl, queued ? sh->receipts : NULL,
                                  err, err_size))
         return 0;
      sh->needs_copy = false;
      if (sh->cache_ent) {
         sh->cache_ent->dirty_levels &= ~dirty;
         sh->cache_ent->valid = true;
      }
   }
   return 1;
}

/* BOs the draw's texture copies would add to the current job: one per unit
 * whose texture has no copy in the job yet. */
static uint32_t
rp_new_shadow_bos(const struct mfrp_pass *ps, const struct mfrp_draw_state *st, const struct rp_variant *v)
{
   uint32_t n = 0;
   for (uint32_t u = 0; u < v->nunits; u++) {
      const struct mfcs_texture *bt = &st->fs.textures[v->units[u].tex];
      bool have = false;
      for (uint32_t i = 0; i < ps->nshadow && !have; i++) {
         const struct rp_shadow *sh = &ps->shadow[i];
         have = sh->handle == bt->handle && sh->offset == bt->offset && sh->pitch == bt->pitch &&
                sh->width == bt->width && sh->height == bt->height && sh->levels == (bt->levels > 1 ? bt->levels : 1);
      }
      n += !have;
   }
   return n;
}

void
mfrp_track_output(struct mfrp_pass *ps, struct mfrp_output output)
{
   ps->output = output;
   if (ps->nrt && ps->rts[0].surf.bo && ps->rts[0].surf.bo->handle == output.handle)
      ps->rts[0].surf.bo->surface_id = output.sid;
}

/* The pass can submit intermediate jobs while recording a draw. Every store
 * needs to participate, even if the encoder is discarded before pass_end. */
static bool
rp_wait_inputs(const struct mfrp_pass *ps)
{
   // All client allocations are in wraps. Recheck here because another
   // encoder can submit between two draws. Job-private allocations remain
   // in the pool and are never handed out until the receipt is complete.
   // The kernel renders in submission order, but it can start this job's
   // geometry step while the previous job still renders. Wait for memory
   // that step may access, and for memory the CPU syncs before the job.
   for (const struct rp_chunk *c = ps->wraps; c && g_kio_used; c = c->next)
      for (uint32_t b = 0; b < c->used; ++b) {
         const struct mf_bo *bo = &c->bo[b];
         if (bo->binning || !bo->no_sync)
            rp_wait_storage_locked(bo->handle, bo->offset, bo->shared_read, bo->surface_id);
         if (bo->binning && !mf_iokit_wait_writer(g_kio_used, bo->handle))
            return false;
      }
   return true;
}

/* Whether the pass can be on its way while the CPU goes on. */
static bool
rp_can_queue(const struct mfrp_pass *ps)
{
   const struct mf_bo *target = ps->job.rt[0].surf.bo;
   const bool tracked = !ps->output.mark || (target && ps->output.sid &&
      ps->output.sid == target->surface_id && ps->output.handle == target->handle);
   return rp_queues(ps) && tracked && ps->nrt == 1 && !ps->zs_on && ps->samples == 1 && ps->layers == 1 &&
          ps->njobs == 1;
}

static void
rp_in_flight(struct mfrp_pass *ps)
{
   __atomic_add_fetch(&ps->ticket->outstanding, 1u, __ATOMIC_RELEASE);
   in_flight[in_flight_count] = ps;
   ++in_flight_count;
   ++g_kio_used->render_pending;
}

/* The pass's draws become part of the compositor's job on the same surface. */
static bool
rp_share(struct mfrp_pass *ps)
{
   if (!ps->share || !g_call_job || ps->writes_memory || ps->failed || !rp_can_queue(ps) || !rp_wait_inputs(ps))
      return false;
   if (in_flight_count == rp_in_flight_limit()) rp_retire_locked();
   if (!g_call_job(ps->share, &ps->job, &ps->receipt))
      return false;
   ps->shared = true;
   rp_mark_store(ps, true);
   rp_in_flight(ps);
   return true;
}

static bool
rp_submit_render(struct mfrp_pass *ps, struct mf_submit_cl *sub)
{
   if (ps->share && g_submit_jobs)
      g_submit_jobs();   /* earlier draws to the same surface */
   if (!rp_wait_inputs(ps))
      return false;
   rp_mark_store(ps, true);
   if (rp_can_queue(ps)) {
      if (in_flight_count == rp_in_flight_limit()) rp_retire_locked();
#if PECTIN_GRAPHICS_DIAGNOSTICS
      /* A traced pass runs alone, so that its copies and its job can be timed apart. */
      const bool traced = mf_perf_tracing();
      uint64_t start = mf_perf_now_ns(), copies = 0;
      if (traced) {
         rp_drain_locked();
         start = mf_perf_now_ns();
         if (!rp_copies_ok(ps)) __atomic_store_n(&ps->ticket->failed, 1, __ATOMIC_RELEASE);
         copies = mf_perf_now_ns() - start;
         start += copies;
      }
#endif
      ps->receipt = mf_iokit_submit_cl_async(g_kio_used, sub, &ps->post_sync);
      if (!ps->receipt) {
         rp_mark_store(ps, false);
         return false;
      }
      for (const struct rp_chunk *c = ps->wraps; c; c = c->next)
         for (uint32_t b = 0; b < c->used; ++b)
            if (!c->bo[b].shared_read) mf_iokit_note_write(c->bo[b].handle, ps->receipt);
      ps->submitted = *sub;
      rp_in_flight(ps);
#if PECTIN_GRAPHICS_DIAGNOSTICS
      if (g_log) logf_("mfrp: submitted with %u pending renders", (unsigned)in_flight_count);
#endif
#if PECTIN_GRAPHICS_DIAGNOSTICS
      if (traced) {
         mf_iokit_wait_seqno(g_kio_used, ps->receipt);
         mf_perf_trace("G%ux%u/c%llu:%llu", ps->width, ps->height, (unsigned long long)(copies / 1000u),
                       (unsigned long long)((mf_perf_now_ns() - start) / 1000u));
      }
#endif
      return true;
   }
   bool ok = g_dev.ops->submit_cl(g_dev.backend, sub);
   ok &= rp_copies_ok(ps);
   rp_mark_store(ps, ok);
   return ok;
}

void
mfrp_pass_set_prepare_split(struct mfrp_pass *ps, void (*prepare)(void *), void *ctx)
{
   ps->prepare_split = prepare;
   ps->prepare_ctx = ctx;
}

/* Preserve colour, depth and stencil across jobs in the same pass.
 * Called with g_lock held, before the next draw makes its texture copies. */
static int
rp_split(struct mfrp_pass *ps, enum mf_rp_end reason, char *err, size_t err_size)
{
   if (ps->zs_on) {
      struct mf_zs_target intermediate[2] = {0};
      for (unsigned i = 0; i < 2; ++i) {
         if (!(i ? ps->has_stencil : ps->has_depth))
            continue;
         /* Packed D24S8 scratch already carries both aspects. */
         if (i && ps->has_depth && ps->zs_fmt == MF_FORMAT_D24S8)
            continue;
         struct mf_zs_target *t = &ps->zs[i];
         if (!t->surf.bo) {
            const unsigned f = ps->samples == 4 ? 2 : 1;
            const enum mf_format fmt = i ? MF_FORMAT_S8 : ps->zs_fmt;
            const uint32_t size = (mf_surface_uif_size_fmt(f * ps->width, f * ps->height, fmt) + 4095u) & ~4095u;
            if (!size || ps->layers > UINT32_MAX / size ||
                !(ps->zs_scratch[i] = rp_bo_take_locked(size * ps->layers, false, "mfrp_zs"))) {
               snprintf(err, err_size, "out of GPU memory for depth/stencil between jobs (%ux%u)", ps->width, ps->height);
               return 0;
            }
            t->layer_stride = ps->layers > 1 ? size : 0;
            mf_surface_init_uif(&t->surf, ps->zs_scratch[i], 0, f * ps->width, f * ps->height, fmt);
         }
         intermediate[i] = *t;
         intermediate[i].store = true;
         t->load = true;
      }
      mf_job_set_zs_targets(&ps->job, intermediate, ps->zs_fmt, ps->zs_clear_depth, ps->zs_clear_stencil);
   }
   /* the samples go on to the next job; the resolve is the last job's */
   for (uint32_t i = 0; i < ps->job.nrt; i++) {
      if (ps->job.rt[i].surf.bo)
         ps->job.rt[i].store = true;
      memset(&ps->job.rt[i].resolve, 0, sizeof(ps->job.rt[i].resolve));
   }
   struct mf_submit_cl sub;
   const uint32_t draws = ps->job.draw_count, bos = ps->job.bo_count;
   /* A capacity split can execute inside mfrp_draw, before endEncoding.
    * A texture's source may itself be a mirror, so prepare before TFU. */
   if (ps->prepare_split) {
      /* A split can upload host mirrors before the usual end-of-pass
       * dependency check. This callback runs with the backend locked. */
      rp_drain_locked();
      ps->prepare_split(ps->prepare_ctx);
   }
   if (!rp_copy_shadows(ps, err, err_size))
      return 0;
   const uint64_t t0 = mf_perf_now_ns();
   if (ps->job.failed || !mf_job_end(&ps->job, &sub)) {
      snprintf(err, err_size, "render job encoding failed (%u BOs)", bos);
      return 0;
   }
   if (!rp_submit_render(ps, &sub)) {
      snprintf(err, err_size, "render job submit failed (kr 0x%x)", rp_last_kr());
      return 0;
   }
   mf_perf_record_mfrp(mf_perf_now_ns() - t0, &ps->job, reason, 0);
   ps->gpu_us += rp_last_job_us();
   ps->draws_done += draws;
   /* Splitting a pass stores all targets, even those discarded at the end of the pass. */
   for (uint32_t i = 0; i < ps->nrt; i++)
      if (ps->rts[i].surf.bo)
         shadow_cache_invalidate_locked(ps->rts[i].surf.bo->handle, ps->output.sid);
   rp_zs_invalidate(ps);
   /* the job has finished (submissions are synchronous): release shadow pins / uncached BOs */
   rp_release_shadows_locked(ps);
   logf_("mfrp: pass %ux%u split: job %u ran %u draws, %u BOs", ps->width, ps->height, ps->njobs, draws, bos);
   mf_job_destroy(&ps->job);
   if (!rp_job_begin(ps)) {
      snprintf(err, err_size, "render job set-up failed (%ux%u, %u targets)", ps->width, ps->height, ps->nrt);
      return 0;
   }
   return 1;
}

struct mfrp_pass *
mfrp_pass_begin(const struct mfrp_pass_desc *d, char *err, size_t err_size)
{
   err[0] = 0;
   if (!g_ok) {
      snprintf(err, err_size, "GPU back end not initialised");
      return NULL;
   }
   if (d->samples > 1 && d->samples != 4) {
      snprintf(err, err_size, "attachments with %u samples: V3D's tile buffer holds 1 or 4", d->samples);
      return NULL;
   }
   const uint32_t samples = d->samples == 4 ? 4 : 1, sf = samples == 4 ? 2 : 1;
   const uint32_t layers = d->layers > 1 ? d->layers : 1;
   if (layers > MF_MAX_LAYERS || (layers > 1 && samples != 1)) {
      snprintf(err, err_size, layers > MF_MAX_LAYERS ? "%u layers: V3D's binner takes at most %u"
                                                     : "%u layers of multisampled attachments (no 2D multisample "
                                                       "array textures)", layers, MF_MAX_LAYERS);
      return NULL;
   }
   struct mfrp_pass *ps = calloc(1, sizeof(*ps));
   if (!ps) {
      snprintf(err, err_size, "out of memory");
      return NULL;
   }
   ps->samples = samples;
   ps->layers = layers;
   struct mf_rt_target rts[MFRP_MAX_RTS];
   memset(rts, 0, sizeof(rts));
   uint32_t nrt = 0;
   pthread_mutex_lock(&g_lock);
   if (in_flight_count == rp_in_flight_limit()) rp_retire_locked();
   for (unsigned i = 0; i < MFRP_MAX_RTS; i++) {
      const struct mfrp_attachment *a = &d->color[i];
      if (!a->pixel_format)
         continue;
      bool ok;
      const enum mf_format f = rp_rt_format(a->pixel_format, &ok);
      if (f == MF_FORMAT_BGR10_XR && (i || samples != 1)) {
         snprintf(err, err_size, "BGR10_XR requires single-sample colour 0");
         goto fail;
      }
      if (!ok || !a->handle || !a->va) {
         snprintf(err, err_size, ok ? "colour attachment %u has no GPU memory"
                                    : "colour attachment %u: pixel format %u is not supported", i, a->pixel_format);
         goto fail;
      }
      const uint32_t cpp = mf_format_cpp(f);
      if (a->pitch % 16 || a->offset % 16 || a->pitch < sf * a->width * cpp) {
         snprintf(err, err_size, "colour attachment %u is misaligned for the tile buffer (offset %u, pitch %u)", i,
                  a->offset, a->pitch);
         goto fail;
      }
      if (layers > 1 && (a->layer_stride % 16 || a->layer_stride < a->pitch * a->height)) {
         snprintf(err, err_size, "colour attachment %u: slices %u bytes apart, misaligned for the tile buffer", i,
                  a->layer_stride);
         goto fail;
      }
      /* 4x: the samples, twice as many rows of twice the pixels (struct mf_rt_target) */
      struct mf_bo *bo = rp_wrap_ex(ps, a->handle, a->va,
                                    a->pitch * a->height * sf + (layers - 1) * (layers > 1 ? a->layer_stride : 0),
                                    a->gpu_clean != 0, a->no_post_sync != 0, false);
      if (!bo) {
         snprintf(err, err_size, "out of memory");
         goto fail;
      }
      mf_surface_init_raster(&rts[i].surf, bo, a->offset, a->width, a->height, a->pitch, f);
      rts[i].layer_stride = layers > 1 ? a->layer_stride : 0;
      if (a->resolve_handle) {
         if (samples != 4) {
            snprintf(err, err_size, "colour attachment %u: a resolve texture for a single-sampled attachment", i);
            goto fail;
         }
         if (!mf_format_tlb_resolvable(f)) {
            snprintf(err, err_size, "colour attachment %u: pixel format %u cannot be resolved (V3D's tile buffer "
                     "averages 8-bit and 16-bit float formats only)", i, a->pixel_format);
            goto fail;
         }
         if (!a->resolve_va || a->resolve_pitch % 16 || a->resolve_offset % 16 || a->resolve_pitch < a->width * cpp) {
            snprintf(err, err_size, "colour attachment %u: resolve texture misaligned for the tile buffer (offset %u, "
                     "pitch %u)", i, a->resolve_offset, a->resolve_pitch);
            goto fail;
         }
         struct mf_bo *rbo = rp_wrap_ex(ps, a->resolve_handle, a->resolve_va, a->resolve_pitch * a->height,
                                        a->resolve_gpu_clean != 0, a->resolve_no_post_sync != 0, false);
         if (!rbo) {
            snprintf(err, err_size, "out of memory");
            goto fail;
         }
         mf_surface_init_raster(&ps->resolve_surf[i], rbo, a->resolve_offset, a->width, a->height, a->resolve_pitch, f);
         if (a->resolve)
            rts[i].resolve = ps->resolve_surf[i];
      } else if (a->resolve) {
         snprintf(err, err_size, "colour attachment %u: multisample resolve without a resolve texture", i);
         goto fail;
      }
      rts[i].load = a->load == 1 ? MF_LOAD_LOAD : a->load == 2 ? MF_LOAD_CLEAR : MF_LOAD_DONT_CARE;
      rts[i].store = a->store != 0;
      for (int c = 0; c < 4; c++)
         rts[i].clear[c] = a->clear[c];
      nrt = i + 1;
   }
   ps->width = d->width;
   ps->height = d->height;
   ps->pool = rp_pool_get(rp_compact(d, nrt));
   while (!ps->pool && in_flight_count) {
      rp_retire_locked();
      ps->pool = rp_pool_get(rp_compact(d, nrt));
   }
   if (!ps->pool) {
      snprintf(err, err_size, "too many render passes in flight");
      goto fail;
   }
   memcpy(ps->rts, rts, sizeof(rts));
   ps->nrt = nrt;
   ps->has_depth = d->depth.pixel_format && d->depth.pixel_format != 253;
   ps->has_stencil = d->stencil.pixel_format != 0;
   if (d->depth.pixel_format || d->stencil.pixel_format) {
      ps->zs_on = true;
      ps->zs_fmt = rp_zs_format(d->depth.pixel_format, d->stencil.pixel_format);
      ps->zs_clear_depth = d->depth.pixel_format ? (float)d->depth.clear[0] : 1.0f;
      ps->zs_clear_stencil = d->stencil.pixel_format ? (uint8_t)d->stencil.clear[1] : 0;
      if (!rp_zs_attachment(ps, &d->depth, false, err, err_size) ||
          !rp_zs_attachment(ps, &d->stencil, true, err, err_size))
         goto fail;
   }
   if (!rp_job_begin(ps)) {
      snprintf(err, err_size, "render job set-up failed (%ux%u, %u targets)", d->width, d->height, nrt);
      goto fail;
   }
   pthread_mutex_unlock(&g_lock);
   return ps;

fail:
   rp_pass_free_locked(ps);
   pthread_mutex_unlock(&g_lock);
   logf_("mfrp: pass refused: %s", err);
   return NULL;
}

int
mfrp_pipeline_writes_memory(const struct mfrp_pipeline *p)
{
   return !p->vs.read_only || !p->fs.read_only;
}

int
mfrp_pass_writes_memory(const struct mfrp_pass *ps)
{
   return ps->writes_memory;
}

void
mfrp_pass_abort(struct mfrp_pass *ps)
{
   if (!ps)
      return;
   pthread_mutex_lock(&g_lock);
   rp_pass_free_locked(ps);
   pthread_mutex_unlock(&g_lock);
}

static int
rp_stage_key(const struct mfrp_pipeline *p, const struct rp_stage *st, const struct mfrp_stage_bindings *b,
             uint8_t *tex_key, uint32_t *swz_key, struct sampler_key *smp_key, const char *what, char *err,
             size_t err_size)
{
   for (unsigned t = 0; t < MFCS_MAX_TEXTURES; t++) {
      if (!(st->tex_mask & (1u << t)))
         continue;
      const struct mfcs_texture *bt = &b->textures[t];
      if (!bt->handle)
         continue;   /* reads as zero (see unbound_zero) */
      const struct fmt_desc *f = fmt_lookup(bt->pixel_format);
      if (!f) {
         snprintf(err, err_size, "%s: %s texture %u pixel format %u is not supported", p->name, what, t,
                  bt->pixel_format);
         return 0;
      }
      const uint32_t align = f->bpp > 4 ? 8 : fmt_is_subsampled(f) ? 4 : f->bpp;
      if (bt->offset % align || bt->pitch % align) {
         snprintf(err, err_size, "%s: %s texture %u is misaligned", p->name, what, t);
         return 0;
      }
      const char *want = NULL;
      if (!tex_kind_ok(st->info.texture_dim[t], bt, &want)) {
         snprintf(err, err_size, "%s: %s texture %u is a %s texture, the function takes a %s texture", p->name, what,
                  t, tex_kind_name(bt->kind), want);
         return 0;
      }
      tex_key[t] = (uint8_t)(f - k_formats + 1);
      swz_key[t] = swz_norm(bt->swizzle);
      if (swz_key[t] == 0xffffffffu) {
         snprintf(err, err_size, "%s: %s texture %u swizzle %08x is not a MTLTextureSwizzleChannels", p->name, what,
                  t, bt->swizzle);
         return 0;
      }
   }
   for (unsigned s = 0; s < MFCS_MAX_SAMPLERS; s++) {
      if (!(st->smp_mask & (1u << s)))
         continue;
      const struct mfcs_sampler *bs = &b->samplers[s];
      struct sampler_key *k = &smp_key[s];
      k->used = 1;
      k->normalized = 1;
      if (!bs->valid)
         continue;   /* undefined in Metal: nearest, clamp to edge, normalised */
      k->normalized = 1;
      k->min_linear = bs->min_linear;
      k->mag_linear = bs->mag_linear;
      k->addr_s = bs->addr_s;
      k->addr_t = bs->addr_t;
      k->normalized = bs->normalized;
      k->border = bs->border;
      k->mip = bs->mip;
      k->addr_r = bs->addr_r;
      k->compare = bs->compare;
      smp_key_from(k, bs);
   }
   for (unsigned i = 0; i < st->info.inline_sampler_count && i < MF_AIR_MAX_INLINE_SAMPLERS; i++)
      decode_inline_sampler(st->info.inline_sampler_bits[i], &smp_key[MFCS_MAX_SAMPLERS + i]);
   return 1;
}

/* Buffers and textures of one stage into the draw's UBO table. */
static int
rp_bind_stage(struct mfrp_pass *ps, const struct mfrp_pipeline *p, const struct rp_stage *st,
              const struct mfrp_stage_bindings *b, unsigned buf_base, unsigned tex_base, struct mf_bo **ubos,
              uint32_t *offs, const char *what, char *err, size_t err_size)
{
   for (unsigned i = 0; i < MFCS_MAX_BUFFERS; i++) {
      if (!(st->info.buffer_mask & (1u << i)))
         continue;
      const struct mfcs_buffer *bb = &b->buffers[i];
      if (bb->bytes && bb->bytes_len) {
         struct mf_bo *bo;
         uint32_t off;
         void *dst = rp_alloc(ps, bb->bytes_len, &bo, &off);
         if (!dst) {
            snprintf(err, err_size, "%s: out of upload memory", p->name);
            return 0;
         }
         memcpy(dst, bb->bytes, bb->bytes_len);
         ubos[buf_base + i] = bo;
         offs[buf_base + i] = off;
      } else if (bb->handle) {
         ubos[buf_base + i] = rp_wrap_buffer(ps, bb, st->read_only);
         offs[buf_base + i] = bb->offset;
         if (!ubos[buf_base + i]) {
            snprintf(err, err_size, "out of memory");
            return 0;
         }
      } else {
         /* declared but not bound: the function does not read it on this draw's paths
          * (unused arguments are declared too); point it at zeroed memory */
         if (!ps->zero_bo) {
            void *z = rp_alloc(ps, RP_ZERO_BYTES, &ps->zero_bo, &ps->zero_off);
            if (!z) {
               snprintf(err, err_size, "%s: out of upload memory", p->name);
               return 0;
            }
            memset(z, 0, RP_ZERO_BYTES);
         }
         ubos[buf_base + i] = ps->zero_bo;
         offs[buf_base + i] = ps->zero_off;
      }
   }
   for (unsigned t = 0; t < MFCS_MAX_TEXTURES; t++) {
      if (!(st->tex_mask & (1u << t)) || !b->textures[t].handle)
         continue;
      const struct mfcs_texture *bt = &b->textures[t];
      /* Sampled textures are read-only. Keep the known producer state
       * when the same BO becomes a TFU source later in the pass.
       * Any CPU-dirty alias still overrides no_sync in rp_wrap_ex. */
      ubos[tex_base + t] = rp_wrap_ex(ps, bt->handle, bt->va, tex_byte_span(bt),
                                     bt->gpu_clean != 0, true, bt->owned_bo && st->read_only);
      if (ubos[tex_base + t] && tex_base == RP_UBO_VS_TEX) ubos[tex_base + t]->binning = true;
      if (ubos[tex_base + t] && bt->surface_id) ubos[tex_base + t]->surface_id = bt->surface_id;
      offs[tex_base + t] = bt->offset;
      if (!ubos[tex_base + t]) {
         snprintf(err, err_size, "out of memory");
         return 0;
      }
   }
   return 1;
}

static const struct mf_surface *
rp_shadow(struct mfrp_pass *ps, const struct mfcs_texture *bt, enum mf_format mf, char *err, size_t err_size)
{
   const uint32_t lvls = bt->levels > 1 ? bt->levels : 1;
   for (uint32_t i = 0; i < ps->nshadow; i++) {
      const struct rp_shadow *sh = &ps->shadow[i];
      if (sh->handle == bt->handle && sh->offset == bt->offset && sh->pitch == bt->pitch &&
          sh->width == bt->width && sh->height == bt->height && sh->dst.format == mf &&
          sh->levels == lvls)
         return &sh->dst;
   }
   if (ps->nshadow >= RP_MAX_SHADOWS) {
      snprintf(err, err_size, "more than %u sampled textures in one render pass", RP_MAX_SHADOWS);
      return NULL;
   }
   /* A complete hit is read-only. Only refresh a tiled copy with no other readers. */
   if (bt->gen != 0) {
      for (uint32_t i = 0; i < g_shadow_cache_n; i++) {
         struct shadow_cache_ent *ent = g_shadow_cache[i];
         if (ent->valid && shadow_cache_matches(ent, bt, mf, lvls)) {
            const uint32_t dirty = shadow_dirty_for_view(ent, lvls);
            if (dirty && ent->pins)
               continue;
            struct mf_bo *src = NULL;
            if (dirty) {
               src = rp_wrap_ex(ps, bt->handle, bt->va, tex_byte_span(bt),
                                bt->gpu_clean != 0, true, bt->owned_bo);
               if (src && bt->surface_id) src->surface_id = bt->surface_id;
               if (!src) {
                  snprintf(err, err_size, "could not bind raster mip chain");
                  return NULL;
               }
            }
            ent->lru_tick = ++g_shadow_lru;
            ent->pins++;
            struct rp_shadow *sh = &ps->shadow[ps->nshadow++];
            memset(sh, 0, sizeof(*sh));
            sh->handle = bt->handle;
            sh->offset = bt->offset;
            sh->pitch = bt->pitch;
            sh->width = bt->width;
            sh->height = bt->height;
            sh->mtl = bt->pixel_format;
            sh->levels = lvls;
            sh->dst = ent->dst;
            sh->dst.levels = lvls;
            sh->cache_ent = ent;
            if (src) {
               mf_perf_record_shadow_miss();
               mf_surface_init_raster(&sh->src, src, bt->offset, bt->width, bt->height, bt->pitch, mf);
               sh->mt = ent->mt;
               memcpy(sh->level_offset, ent->level_offset, sizeof(sh->level_offset));
               memcpy(sh->level_pitch, ent->level_pitch, sizeof(sh->level_pitch));
               sh->needs_copy = true;
               ent->valid = false; /* stays invalid on abort or a failed transfer */
            } else {
               mf_perf_record_shadow_hit();
            }
            return &sh->dst;
         }
      }
   }
   mf_perf_record_shadow_miss();

   struct mf_miptree mt;
   const bool mipped = lvls > 1;
   if (mipped && (lvls > MFCS_MAX_LEVELS || !mf_miptree_layout(&mt, bt->width, bt->height, mf, lvls))) {
      snprintf(err, err_size, "%ux%u texture with %u mip levels", bt->width, bt->height, lvls);
      return NULL;
   }
   struct mf_bo *src = rp_wrap_ex(ps, bt->handle, bt->va, tex_byte_span(bt),
                                  bt->gpu_clean != 0, true, bt->owned_bo);
   if (src && bt->surface_id) src->surface_id = bt->surface_id;
   const uint32_t need = mipped ? mt.size : mf_surface_uif_size_fmt(bt->width, bt->height, mf);
   const bool cacheable = bt->gen != 0 && need <= RP_SHADOW_CACHE_MAX_BYTES / 2u;
   if (cacheable)
      shadow_cache_evict_for_locked(need, bt->handle, bt->offset);
   struct mf_bo *dst = src ? rp_bo_take_locked(need, false, "mfrp_tex") : NULL;
   if (!dst) {
      snprintf(err, err_size, "out of GPU memory for a %ux%u texture copy", bt->width, bt->height);
      return NULL;
   }
   struct rp_shadow *sh = &ps->shadow[ps->nshadow++];
   memset(sh, 0, sizeof(*sh));
   sh->handle = bt->handle;
   sh->offset = bt->offset;
   sh->pitch = bt->pitch;
   sh->width = bt->width;
   sh->height = bt->height;
   sh->mtl = bt->pixel_format;
   mf_surface_init_raster(&sh->src, src, bt->offset, bt->width, bt->height, bt->pitch, mf);
   sh->levels = lvls;
   sh->level_offset[0] = bt->offset;
   sh->level_pitch[0] = bt->pitch;
   if (mipped) {
      sh->mt = mt;
      for (uint32_t l = 1; l < lvls; l++) {
         sh->level_offset[l] = bt->level_offset[l];
         sh->level_pitch[l] = bt->level_pitch[l];
      }
      mf_surface_init_miptree_level(&sh->dst, dst, 0, &mt, 0, mf);
   } else {
      mf_surface_init_uif(&sh->dst, dst, 0, bt->width, bt->height, mf);
   }
   sh->needs_copy = true;
   if (cacheable && g_shadow_cache_n < RP_SHADOW_CACHE_MAX &&
       g_shadow_cache_bytes + dst->size <= RP_SHADOW_CACHE_MAX_BYTES) {
      struct shadow_cache_ent *ent = calloc(1, sizeof(*ent));
      if (ent) {
         ent->handle = bt->handle;
         ent->surface_id = bt->surface_id;
         ent->offset = bt->offset;
         ent->width = bt->width;
         ent->height = bt->height;
         ent->pitch = bt->pitch;
         ent->format = mf;
         ent->levels = lvls;
         ent->gen = bt->gen;
         for (uint32_t l = 0; l < lvls; l++) {
            ent->level_offset[l] = sh->level_offset[l];
            ent->level_pitch[l] = sh->level_pitch[l];
         }
         if (mipped)
            ent->mt = mt;
         ent->dst = sh->dst;
         ent->valid = false; /* becomes true once rp_copy_shadows completes TFU */
         ent->pins = 1;
         ent->lru_tick = ++g_shadow_lru;
         g_shadow_cache[g_shadow_cache_n++] = ent;
         g_shadow_cache_bytes += dst->size;
         sh->cache_ent = ent;
      }
   }
   return &sh->dst;
}

/* V3D 7.1 SAMPLER_STATE values (v3d_packet.xml: Wrap Mode, Border Color Mode) */
enum { RP_WRAP_REPEAT = 0, RP_WRAP_CLAMP = 1, RP_WRAP_MIRROR = 2, RP_WRAP_BORDER = 3, RP_WRAP_MIRROR_ONCE = 4 };
enum { RP_BORDER_0000 = 0, RP_BORDER_0001 = 1, RP_BORDER_1111 = 2 };

static uint32_t g_last_vb_stride;
uint32_t
mfrp_debug_last_vb_stride(void)
{
   return g_last_vb_stride;
}

/* Metal sampler -> V3D sampler state of a texture binding */
static void
rp_sampler_state(struct mf_texture_binding *tb, const struct sampler_key *k)
{
   static const uint8_t wrap[6] = { RP_WRAP_CLAMP, RP_WRAP_MIRROR_ONCE, RP_WRAP_REPEAT,
                                    RP_WRAP_MIRROR, RP_WRAP_BORDER, RP_WRAP_BORDER };
   static const uint8_t border[3] = { RP_BORDER_0000, RP_BORDER_0001, RP_BORDER_1111 };
   tb->sampler_explicit = true;
   tb->min_linear = k ? k->min_linear : 0;
   tb->mag_linear = k ? k->mag_linear : 0;
   tb->wrap_s = k && k->addr_s < 6 ? wrap[k->addr_s] : RP_WRAP_CLAMP;
   tb->wrap_t = k && k->addr_t < 6 ? wrap[k->addr_t] : RP_WRAP_CLAMP;
   tb->border = k && (k->addr_s == MFCS_ADDR_CLAMP_BORDER || k->addr_t == MFCS_ADDR_CLAMP_BORDER) && k->border < 3
                   ? border[k->border] : RP_BORDER_0000;
   tb->mip_filter = k ? (k->mip < 3 ? k->mip : 0) : 1;
   tb->min_lod = k ? k->lod_min : 0;
   tb->max_lod = (uint16_t)(k ? SMP_LOD_TOP - k->lod_max_c : SMP_LOD_TOP);
   tb->max_aniso = k ? k->aniso : 0;
}

/* Fragment textures the TMU samples only need their return size in the shader:
 * the format, swizzle and filtering are texture/sampler state. Key them by
 * class so one compiled variant serves every such format and sampler. */
static void
rp_canonical_key(const struct mfrp_pipeline *p, struct rp_key *key)
{
   const struct fmt_desc *rgba16f = fmt_lookup(115);
   /* Memory sampling compiles the format, swizzle and sampler into the shader.
    * Retain full keys for these bindings, including unsupported TMU formats and linear float32 reads. */
   uint32_t mem_tex = 0, mem_smp = 0;
   for (unsigned t = 0; t < MFCS_MAX_TEXTURES; t++) {
      if (!(p->fs.tmu_tex_mask & (1u << t)) || !key->fs_tex[t])
         continue;
      enum mf_format mf;
      uint8_t sw[4];
      bool is32, linear = false;
      for (unsigned s = 0; s < MFCS_MAX_SAMPLERS; s++)
         if ((p->fs.tmu_tex_smp[t] & (1u << s)) && (key->fs_smp[s].min_linear || key->fs_smp[s].mag_linear))
            linear = true;
      /* Retain exact format, swizzle and any shared sampler for raster reads. */
      if ((key->raster_fragment_mask & (1u << t)) ||
          !tmu_format(&k_formats[key->fs_tex[t] - 1], &mf, sw, &is32) || (is32 && linear)) {
         mem_tex |= 1u << t;
         mem_smp |= p->fs.tmu_tex_smp[t];
      }
   }
   for (unsigned t = 0; t < MFCS_MAX_TEXTURES; t++) {
      if (!(p->fs.tmu_tex_mask & (1u << t)) || !key->fs_tex[t] || (mem_tex & (1u << t)))
         continue;
      const struct fmt_desc *f = &k_formats[key->fs_tex[t] - 1];
      enum mf_format mf;
      uint8_t sw[4];
      bool is32;
      if (tmu_format(f, &mf, sw, &is32))
         key->fs_swz[t] = 0;   /* every access goes to the TMU: the swizzle is texture state (swz_compose) */
      if (tmu_format(f, &mf, sw, &is32) && !is32)
         key->fs_tex[t] = (uint8_t)(rgba16f - k_formats + 1);
   }
   for (unsigned s = 0; s < MFCS_MAX_SAMPLERS; s++) {
      if (!(p->fs.tmu_smp_mask & (1u << s)) || (mem_smp & (1u << s)))
         continue;
      /* 32-bit float textures are refused linear filtering at compile time */
      bool used_32 = false;
      for (unsigned t = 0; t < MFCS_MAX_TEXTURES; t++)
         if (key->fs_tex[t] && k_formats[key->fs_tex[t] - 1].bpp >= 4 && (p->fs.tmu_tex_mask & (1u << t))) {
            enum mf_format mf;
            uint8_t sw[4];
            bool is32;
            if (tmu_format(&k_formats[key->fs_tex[t] - 1], &mf, sw, &is32) && is32)
               used_32 = true;
         }
      struct sampler_key *k = &key->fs_smp[s];
      /* The filter controls subtexel rounding. Explicit LODs also need the mip filter
       * and clamps to determine the texel size at the sampled level. */
      (void)used_32;
      const struct sampler_key c = { .used = k->used, .normalized = k->normalized,
                                     .min_linear = k->min_linear, .mag_linear = k->mag_linear,
                                     .mip = k->mip, .lod_min = k->lod_min, .lod_max_c = k->lod_max_c };
      *k = c;
   }
}

static uint8_t
rp_prim(uint8_t mtl, bool *ok)
{
   *ok = true;
   switch (mtl) {
   case 0: return MF_PRIM_POINTS;
   case 1: return MF_PRIM_LINES;
   case 2: return MF_PRIM_LINE_STRIP;
   case 3: return MF_PRIM_TRIANGLES;
   case 4: return MF_PRIM_TRIANGLE_STRIP;
   default: *ok = false; return 0;
   }
}

/* The hardware clip window intersects this scissor with the viewport.
 * A draw whose vertex transform we don't know can cover at most this area. */
static void
rp_record_clip(const struct mfrp_pass *ps, struct rp_qc_bounds *q, const struct mf_draw *d)
{
   if (d->has_scissor && d->sc_x0 < d->sc_x1 && d->sc_y0 < d->sc_y1 &&
       d->sc_x1 <= ps->width && d->sc_y1 <= ps->height &&
       (d->sc_x0 || d->sc_y0 || d->sc_x1 < ps->width || d->sc_y1 < ps->height))
      q->clip = (struct mf_rect){d->sc_x0, d->sc_y0, d->sc_x1, d->sc_y1};
}

void
mfrp_pass_set_visibility(struct mfrp_pass *ps, void *results, size_t size, int add)
{
   ps->vis_results = results;
   ps->vis_size = size;
   ps->vis_add = add;
}

/* The counter for the result at an offset, or NULL with a reason. */
static struct mf_bo *
rp_counter_locked(struct mfrp_pass *ps, uint32_t offset, uint32_t *at, char *err, size_t err_size)
{
   const uint32_t i = offset / 8;
   if (!ps->vis_results || offset % 8 || offset > ps->vis_size || ps->vis_size - offset < 8 || i >= RP_MAX_COUNTERS) {
      snprintf(err, err_size, "visibility result at offset %u: no 8 bytes for it in the pass's result buffer", offset);
      return NULL;
   }
   if (!ps->vis_mode)
      ps->vis_mode = calloc(RP_MAX_COUNTERS, 1);
   struct mf_bo **bo = &ps->vis_bo[i / RP_BO_COUNTERS];
   if (ps->vis_mode && !*bo) {
      const uint32_t size = rp_counter_offset(RP_BO_COUNTERS);
      *bo = mf_bo_create(&g_dev, size, "mfrp_counters");
      if (*bo && (*bo)->map)
         memset((*bo)->map, 0, size);
   }
   if (!ps->vis_mode || !*bo || !(*bo)->map) {
      snprintf(err, err_size, "out of GPU memory for visibility results");
      return NULL;
   }
   *at = rp_counter_offset(i % RP_BO_COUNTERS);
   return *bo;
}

int
mfrp_pass_count_at(struct mfrp_pass *ps, uint32_t offset, int boolean, char *err, size_t err_size)
{
   uint32_t at;
   pthread_mutex_lock(&g_lock);
   const bool ok = rp_counter_locked(ps, offset, &at, err, err_size) != NULL;
   if (ok)
      ps->vis_mode[offset / 8] = boolean ? 1 : 2;
   pthread_mutex_unlock(&g_lock);
   return ok;
}

/* The last job has run: hand its counts over. */
static bool
rp_write_visibility_locked(struct mfrp_pass *ps)
{
   for (uint32_t b = 0; b < ARRAY_SIZE(ps->vis_bo); b++) {
      if (!ps->vis_bo[b])
         continue;
      if (g_dev.ops->bo_sync && !g_dev.ops->bo_sync(g_dev.backend, ps->vis_bo[b]))
         return false;
      for (uint32_t i = 0; i < RP_BO_COUNTERS; i++) {
         const uint32_t slot = b * RP_BO_COUNTERS + i;
         if (!ps->vis_mode[slot])
            continue;
         uint32_t count;
         memcpy(&count, (const uint8_t *)ps->vis_bo[b]->map + rp_counter_offset(i), sizeof(count));
         uint64_t result = 0;
         if (ps->vis_add)
            memcpy(&result, ps->vis_results + slot * 8, sizeof(result));
         if (ps->vis_mode[slot] == 1)
            result |= count != 0;
         else
            result += count;
         memcpy(ps->vis_results + slot * 8, &result, sizeof(result));
      }
   }
   return true;
}

static int rp_draw(struct mfrp_pass *ps, const struct mfrp_draw_state *st, const struct mfrp_draw *dr, char *err,
                   size_t err_size);

int
mfrp_draw(struct mfrp_pass *ps, const struct mfrp_draw_state *st, const struct mfrp_draw *dr, char *err,
          size_t err_size)
{
   err[0] = 0;
   struct mfrp_pipeline *p = st->pipeline;
   if (!ps || !p) {
      snprintf(err, err_size, "draw without a pass or pipeline");
      return 0;
   }
   if (!rp_ensure_translated(p, err, err_size))
      return 0;
   if (!p->fs.info.writes_stencil || !st->stencil_enabled)
      return rp_draw(ps, st, dr, err, err_size);
   struct mfrp_draw_state step = *st;
   struct mfrp_stencil_face *face[2] = { &step.stencil_front, &step.stencil_back };
   const uint8_t mask[2] = { st->stencil_front.write_mask, st->stencil_back.write_mask };
   for (unsigned i = 0; i < 2; i++)
      if (face[i]->compare != 7 || face[i]->pass != 2 || st->depth_compare != 7 || st->depth_bounds) {
         snprintf(err, err_size, "%s: [[stencil]] is supported with passing tests and the operation replace only", p->name);
         return 0;
      }
   for (unsigned n = 0; n <= 8; n++) {
      step.stencil_step = (uint8_t)n;
      step.stencil_ref_front = step.stencil_ref_back = n ? 255 : 0;
      step.depth_write = !n && st->depth_write;
      for (unsigned i = 0; i < 2; i++)
         face[i]->write_mask = n ? mask[i] & (1u << (n - 1)) : mask[i];
      if ((!n || (mask[0] | mask[1]) & (1u << (n - 1))) && !rp_draw(ps, &step, dr, err, err_size))
         return 0;
   }
   return 1;
}

static int
rp_draw(struct mfrp_pass *ps, const struct mfrp_draw_state *st, const struct mfrp_draw *dr, char *err, size_t err_size)
{
   struct mfrp_pipeline *p = st->pipeline;
   if (ps->nrt && ps->rts[0].surf.bo && p->nrt &&
       ((p->rt_fmt[0] == MF_FORMAT_BGR10_XR) != (ps->rts[0].surf.format == MF_FORMAT_BGR10_XR))) {
      snprintf(err, err_size, "BGR10_XR pipeline and render pass formats must match");
      return 0;
   }
   if (p->samples != ps->samples) {
      /* Metal requires rasterSampleCount to match the attachments' sampleCount */
      snprintf(err, err_size, "%s: pipeline rasterises %u sample%s per pixel, the pass's attachments have %u", p->name,
               p->samples, p->samples == 1 ? "" : "s", ps->samples);
      return 0;
   }
   if (!dr->vertex_count || (dr->instance_count == 0))
      return 1;
   if (!rp_ensure_translated(p, err, err_size))
      return 0;
   bool ok;
   /* (points: every vertex runs, also those of an incomplete primitive) */
   const uint8_t prim = rp_prim(p->vertex_only ? 0 : dr->primitive, &ok);
   if (!ok) {
      snprintf(err, err_size, "primitive type %u is not supported", dr->primitive);
      return 0;
   }
   struct rp_key key;
   memset(&key, 0, sizeof(key));
   key.raster_fragment_mask = st->raster_fragment_mask & p->fs.tex_mask;
   if (!rp_stage_key(p, &p->vs, &st->vs, key.vertex.format, key.vertex.swizzle, key.vertex.sampler, "vertex", err, err_size) ||
       !rp_stage_key(p, &p->fs, &st->fs, key.fs_tex, key.fs_swz, key.fs_smp, "fragment", err, err_size))
      return 0;
   if (p->vs.info.writes_layer)
      key.layer_prim = 1 + (prim == MF_PRIM_POINTS ? MF_GS_PRIM_POINTS
                            : prim == MF_PRIM_LINES || prim == MF_PRIM_LINE_STRIP ? MF_GS_PRIM_LINES
                            : prim == MF_PRIM_TRIANGLE_STRIP                     ? MF_GS_PRIM_TRIANGLE_STRIP
                                                                                  : MF_GS_PRIM_TRIANGLES);
   key.points = (prim == MF_PRIM_POINTS || st->fill_mode == 2) && (p->vs.info.writes_point_size || p->fs.info.reads_point_coord)
                   ? 1 + (st->flip_point_coord && p->fs.info.reads_point_coord) : 0;
   /* the draw's own sampler state (TMU units take it from here) */
   struct sampler_key fs_smp_full[RP_NUM_SMP];
   memcpy(fs_smp_full, key.fs_smp, sizeof(fs_smp_full));
   rp_config_key(st, &key);
   rp_canonical_key(p, &key);

   int ret = 0;
   struct rp_variant *v = rp_values_variant(p, st, &key);
   if (!v)
      v = rp_get_variant(p, &key, err, err_size);
   pthread_mutex_lock(&g_lock);
   if (!v)
      goto out;

   if (mf_perf_tracing()) {
      if (ps->width >= 1280 && ps->height >= 720) {
         const unsigned b = p->nattrs ? p->attr_buf[0] : 0;
         mf_perf_trace("V%u/i%u/p%u/f%u/a%u,%u,%u,%u/%s/q%u", dr->vertex_count, dr->indexed, dr->primitive,
                       (unsigned)p->qc_fixed_position, b, p->attr_off[0], p->layout[b].stride, p->attr_comps[0],
                       p->name, v->rp.fs.qpu_count);
      }
      else
         mf_perf_trace("N%s/i%u", p->name, v->rp.fs.qpu_count);
      for (unsigned t = 0; t < MFCS_MAX_TEXTURES; ++t) {
         const struct mfcs_texture *bt = &st->fs.textures[t];
         if (!(p->fs.tex_mask & (1u << t)) || !bt->handle || bt->width < 1280 || bt->height < 720)
            continue;
         mf_perf_trace("B%u.%u/g%llu/f%u/%ux%u/s%u/%c/h%u/%s", bt->handle, bt->offset,
                       (unsigned long long)bt->gen, bt->pixel_format, bt->width, bt->height, t,
                       (key.raster_fragment_mask & (1u << t)) ? 'R' : 'A',
                       ps->rts[0].surf.bo ? ps->rts[0].surf.bo->handle : 0u, p->name);
      }
   }

   struct mf_bo **ubos = NULL, **used = NULL;
   uint32_t *offs = NULL;
   {
      struct mf_bo *tb;
      uint32_t toff;
      /* the job keeps pointers to the table until it is encoded (now), so a
       * stack table would do; the upload arena keeps it simple */
      ubos = calloc(RP_NUM_UBOS, sizeof(*ubos));
      offs = calloc(RP_NUM_UBOS, sizeof(*offs));
      /* the mip table up to the last slot the variant reads */
      const uint32_t nslots = v->mip_used ? 32u - (uint32_t)__builtin_clz(v->mip_used) : 0;
      const uint32_t pbytes = nslots ? RP_MIP_TABLE + nslots * RP_MIP_SLOT_BYTES : RP_PARAM_BYTES;
      uint8_t *pb = rp_alloc(ps, pbytes, &tb, &toff);
      if (!ubos || !offs || !pb) {
         snprintf(err, err_size, "%s: out of memory", p->name);
         goto out_free;
      }
      memset(pb, 0, pbytes);
      uint32_t *pw = (uint32_t *)pb;
      pw[RP_PARAM_BASE_VERTEX / 4] = (uint32_t)dr->base_vertex;
      for (unsigned t = 0; t < MFCS_MAX_TEXTURES; t++) {
         const struct mfcs_texture *vt = &st->vs.textures[t], *ft = &st->fs.textures[t];
         pw[(PARAM_TEX + 16 * t) / 4 + 0] = vt->width;
         pw[(PARAM_TEX + 16 * t) / 4 + 1] = vt->height;
         pw[(PARAM_TEX + 16 * t) / 4 + 2] = uif_param(vt);
         pw[(PARAM_TEX + 16 * t) / 4 + 3] = vt->layers > 1 ? vt->layers : 1;
         pw[(PARAM_TEX + 16 * (MFCS_MAX_TEXTURES + t)) / 4 + 0] = ft->width;
         pw[(PARAM_TEX + 16 * (MFCS_MAX_TEXTURES + t)) / 4 + 1] = ft->height;
         pw[(PARAM_TEX + 16 * (MFCS_MAX_TEXTURES + t)) / 4 + 2] = uif_param(ft);
         pw[(PARAM_TEX + 16 * (MFCS_MAX_TEXTURES + t)) / 4 + 3] = ft->layers > 1 ? ft->layers : 1;
      }
      for (uint32_t sl = 0; sl < nslots; sl++) {
         if (!(v->mip_used & (1u << sl)))
            continue;
         const struct mfcs_texture *bt = sl < MFCS_MAX_TEXTURES ? &st->fs.textures[sl]
                                                                : &st->vs.textures[sl - MFCS_MAX_TEXTURES];
         if (!bt->handle)
            continue;   /* unbound: zeros (reads of it are zero) */
         const uint32_t lvls = bt->levels > 1 ? (bt->levels < MFCS_MAX_LEVELS ? bt->levels : MFCS_MAX_LEVELS) : 1;
         uint32_t *mt = &pw[(RP_MIP_TABLE + sl * RP_MIP_SLOT_BYTES) / 4];
         for (uint32_t l = 0; l < MFCS_MAX_LEVELS; l++) {
            const uint32_t cl = l < lvls ? l : lvls - 1u;
            mt[l * 4 + 0] = bt->width >> cl ? bt->width >> cl : 1;
            mt[l * 4 + 1] = bt->height >> cl ? bt->height >> cl : 1;
            mt[l * 4 + 2] = cl == 0 ? uif_param(bt) : bt->level_pitch[cl];
            mt[l * 4 + 3] = cl == 0 ? 0 : (bt->level_offset[cl] >= bt->offset ? bt->level_offset[cl] - bt->offset : 0);
         }
         mt[15 * 4] = lvls - 1u;
      }
      ubos[MFCS_PARAM_UBO] = tb;
      offs[MFCS_PARAM_UBO] = toff;
   }
   if (!rp_bind_stage(ps, p, &p->vs, &st->vs, 0, RP_UBO_VS_TEX, ubos, offs, "vertex", err, err_size) ||
       !rp_bind_stage(ps, p, &p->fs, &st->fs, RP_UBO_FS_BUF, RP_UBO_FS_TEX, ubos, offs, "fragment", err, err_size))
      goto out_free;

   struct mf_draw d;
   memset(&d, 0, sizeof(d));
   d.pipeline = &v->rp;
   d.ubos = ubos;
   d.ubo_offsets = offs;
   d.ubo_count = RP_NUM_UBOS;
   if ((p->vs.info.reads_addresses || p->fs.info.reads_addresses) && st->used_count) {
      used = calloc(st->used_count, sizeof(*used));
      for (uint32_t i = 0; used && i < st->used_count; i++)
         if (!(used[i] = rp_wrap_buffer(ps, &st->used[i], p->vs.read_only && p->fs.read_only)))
            break;
      if (!used || !used[st->used_count - 1]) {
         snprintf(err, err_size, "out of memory");
         goto out_free;
      }
      d.used = used;
      d.used_count = st->used_count;
   }
   if (g_log) {
      char tl[256];
      size_t n = 0;
      tl[0] = 0;
      for (unsigned t = 0; t < MFCS_MAX_TEXTURES && n < sizeof(tl) - 48; t++)
         if (p->fs.tex_mask & (1u << t))
            n += (size_t)snprintf(tl + n, sizeof(tl) - n, " t%u:%u/%ux%u", t, st->fs.textures[t].pixel_format,
                                  st->fs.textures[t].width, st->fs.textures[t].height);
      logf_("mfrp:  draw %s v%u (%u vertices, %u instances) fs textures%s", p->name, v->serial,
            dr->vertex_count, dr->instance_count, tl);
   }
   struct mf_draw_rt rts[MF_MAX_RTS];
   memset(rts, 0, sizeof(rts));
   for (unsigned i = 0; i < p->nrt; i++) {
      const struct mfrp_color_desc *c = &p->color[i];
      if (!c->pixel_format)
         continue;
      rts[i].write_mask = (uint8_t)(((c->write_mask >> 3) & 1) | ((c->write_mask >> 1) & 2) |
                                    ((c->write_mask << 1) & 4) | ((c->write_mask << 3) & 8));
      if (p->rt_fmt[i] == MF_FORMAT_BGR10_XR)
         rts[i].write_mask = (c->write_mask & 14u) ? 1 : 0;
      rts[i].blend = c->blend != 0 && !p->ms.software_blend;
      rts[i].src_rgb = rp_target_blend_factor(p->rt_fmt[i], c->src_rgb);
      rts[i].dst_rgb = rp_target_blend_factor(p->rt_fmt[i], c->dst_rgb);
      rts[i].mode_rgb = c->op_rgb;
      rts[i].src_a = rp_target_blend_factor(p->rt_fmt[i], c->src_a);
      rts[i].dst_a = rp_target_blend_factor(p->rt_fmt[i], c->dst_a);
      rts[i].mode_a = c->op_a;
   }
   if (ps->job.nrt < p->nrt) {
      snprintf(err, err_size, "%s: pipeline has %u colour attachments, the pass %u", p->name, p->nrt, ps->job.nrt);
      goto out_free;
   }
   d.rt = rts;
   d.has_blend_color = st->has_blend_color;
   memcpy(d.blend_color, st->blend_color, sizeof(d.blend_color));
   d.vp_x = (float)st->viewport[0];
   d.vp_y = (float)st->viewport[1];
   d.vp_w = (float)st->viewport[2];
   d.vp_h = (float)st->viewport[3];
   d.vp_zmin = (float)st->viewport[4];
   d.vp_zmax = (float)st->viewport[5];
   if (st->has_scissor && (!st->scissor[2] || !st->scissor[3])) {
      ret = 1;   /* empty scissor rectangle: the draw covers no pixels */
      goto out_free;
   }
   if (st->has_scissor) {
      d.has_scissor = true;
      d.sc_x0 = st->scissor[0];
      d.sc_y0 = st->scissor[1];
      d.sc_x1 = st->scissor[0] + st->scissor[2];
      d.sc_y1 = st->scissor[1] + st->scissor[3];
   }
   d.cull_mode = st->cull_mode == 1 ? MF_CULL_FRONT : st->cull_mode == 2 ? MF_CULL_BACK : MF_CULL_NONE;
   d.front_ccw = st->winding == 1;
   if (ps->job.has_zs) {
      /* without a depth (stencil) attachment Metal does no depth (stencil) test */
      d.depth_enable = ps->has_depth && (st->depth_compare != 7 || st->depth_write);
      d.depth_write = d.depth_enable && st->depth_write;
      d.depth_func = st->depth_compare;
      d.depth_clamp = st->depth_clamp;
      d.depth_bias_enable = st->depth_bias != 0.0f || st->depth_slope != 0.0f;
      d.depth_bias_units = st->depth_bias;
      d.depth_bias_factor = st->depth_slope;
      d.depth_bias_limit = st->depth_bias_clamp;
      /* the bounds apply to the depth attachment's contents: none without one (as the depth test) */
      d.depth_bounds_enable = ps->has_depth && st->depth_bounds;
      d.depth_bounds_min = st->depth_bounds_min;
      d.depth_bounds_max = st->depth_bounds_max;
      d.stencil_enable = ps->has_stencil && st->stencil_enabled;
      if (d.stencil_enable) {
         const struct mfrp_stencil_face *sf[2] = { &st->stencil_front, &st->stencil_back };
         struct mf_stencil_face *df[2] = { &d.stencil_front, &d.stencil_back };
         const uint32_t ref[2] = { st->stencil_ref_front, st->stencil_ref_back };
         for (int i = 0; i < 2; i++) {
            df[i]->func = sf[i]->compare;
            df[i]->fail_op = rp_stencil_op(sf[i]->fail);
            df[i]->depth_fail_op = rp_stencil_op(sf[i]->depth_fail);
            df[i]->pass_op = rp_stencil_op(sf[i]->pass);
            df[i]->compare_mask = sf[i]->read_mask;
            df[i]->write_mask = sf[i]->write_mask;
            df[i]->ref = (uint8_t)ref[i];
         }
         d.stencil_two_sided = memcmp(df[0], df[1], sizeof(*df[0])) != 0;
      }
   }
   if (st->visibility) {
      d.counter_bo = rp_counter_locked(ps, st->visibility - 1, &d.counter_offset, err, err_size);
      if (!d.counter_bo)
         goto out_free;
   }
   d.prim_type = prim;
   d.first_vertex = dr->vertex_start;
   d.vertex_count = dr->vertex_count;
   d.instance_count = dr->instance_count;
   d.first_instance = dr->base_instance;
   d.base_vertex = dr->base_vertex;
   d.provoking_first = !st->provoking_last;   /* Metal: the first vertex of a primitive provides [[flat]] values */
   d.wireframe = st->fill_mode != 0;
   d.wirepoints = st->fill_mode == 2;
   d.opengl_depth = p->opengl;
   d.line_width = st->line_width;
   d.point_size = st->point_size;
   d.has_sample_mask = p->has_sample_mask;
   d.sample_mask = p->sample_mask;
   d.sample_coverage = p->sample_coverage;
   if (dr->indexed) {
      if (!dr->index.handle) {
         snprintf(err, err_size, "%s: index buffer has no GPU memory", p->name);
         goto out_free;
      }
      d.index_bo = rp_wrap_buffer(ps, &dr->index, true);
      d.index_offset = dr->index.offset;
      d.index_buffer_size = dr->index.size;
      d.index_type = dr->index_type == 1 ? MF_INDEX_U32 : MF_INDEX_U16;
      /* Metal restarts line and triangle strips at index 0xFFFF / 0xFFFFFFFF */
      d.primitive_restart = st->restart ? st->restart == 2 : dr->primitive == 2 || dr->primitive == 4;
   }
   /* vertex attributes: Metal buffer slot -> vertex buffer slot (main + 4 extra) */
   {
      int slot_buf[5] = { -1, -1, -1, -1, -1 };
      for (unsigned i = 0; i < p->nattrs; i++) {
         const unsigned bi = p->attr_buf[i];
         int s = -1;
         for (int k = 0; k < 5; k++)
            if (slot_buf[k] == (int)bi || slot_buf[k] < 0) {
               s = k;
               break;
            }
         if (s < 0) {
            snprintf(err, err_size, "%s: attributes from more than 5 vertex buffers", p->name);
            goto out_free;
         }
         const struct mfcs_buffer *bb = &st->vs.buffers[bi];
         struct mf_vertex_buffer *vb = s == 0 ? &d.vb : &d.extra_vbs[s - 1];
         if (slot_buf[s] < 0) {
            slot_buf[s] = (int)bi;
            if (bb->bytes && bb->bytes_len) {
               struct mf_bo *bo;
               uint32_t off;
               void *dst = rp_alloc(ps, bb->bytes_len, &bo, &off);
               if (!dst) {
                  snprintf(err, err_size, "%s: out of upload memory", p->name);
                  goto out_free;
               }
               memcpy(dst, bb->bytes, bb->bytes_len);
               vb->bo = bo;
               vb->offset = off;
            } else if (bb->handle) {
               vb->bo = rp_wrap_buffer(ps, bb, true);
               vb->offset = bb->offset;
            } else {
               snprintf(err, err_size, "%s: vertex buffer %u is not bound", p->name, bi);
               goto out_free;
            }
            /* Resolve dynamic strides from the binding before emitting the attribute record. */
            vb->stride = p->layout[bi].stride == MFRP_STRIDE_DYNAMIC ? bb->attr_stride : p->layout[bi].stride;
            if (s == 0)
               g_last_vb_stride = vb->stride;
         }
         d.attr_vb[i] = (uint8_t)s;
         d.attr_offsets[i] = p->attr_off[i];
         d.attr_type[i] = p->attr_type[i];
         d.attr_divisor[i] = p->layout[bi].step_function == 2 ? (p->layout[bi].step_rate ? p->layout[bi].step_rate : 1)
                                                               : 0;
      }
   }
   /* A draw that would not fit the current job (buffer list, control list
    * space, sampled-texture copies) goes to the next job. Reserve one BO
    * per transient aspect for storage across a split. The draw's
    * texture copies are counted before they are made: a split frees the
    * finished job's copies. */
   {
      const uint32_t budget = MF_MAX_JOB_BOS - (ps->has_depth && !ps->zs[0].surf.bo)
                                            - (ps->has_stencil && !ps->zs[1].surf.bo);
      if (ps->job.draw_count) {
         const bool resources = ps->job.bo_count + mf_job_draw_new_bos(&ps->job, &d) +
                                   rp_new_shadow_bos(ps, st, v) > budget ||
                                ps->nshadow + v->nunits > RP_MAX_SHADOWS;
         if ((resources || !mf_job_has_room(&ps->job, 8192, rp_indirect_room(ps))) &&
             !rp_split(ps, resources ? MF_RP_RESOURCE : MF_RP_LIST, err, err_size))
            goto out_free;
      }
   }
   for (uint32_t u = 0; u < v->nunits; u++) {
      const struct rp_unit *un = &v->units[u];
      const struct mfcs_texture *bt = &st->fs.textures[un->tex];
      const struct fmt_desc *f = fmt_lookup(bt->pixel_format);
      enum mf_format mf;
      uint8_t sw[4];
      bool is32;
      if (!bt->handle || !f || !tmu_format(f, &mf, sw, &is32)) {
         snprintf(err, err_size, "%s: texture %u changed format", p->name, un->tex);
         goto out_free;
      }
      struct mf_texture_binding *tb = &d.textures[u];
      const struct sampler_key *sk = un->smp == 0xff ? NULL : &fs_smp_full[un->smp];
      if (g_log) {
         logf_("mfrp:   unit %u: tex %u fmt %u %ux%u pitch %u off %u handle %u, smp %d min %d mag %d addr %d/%d norm %d",
               u, un->tex, bt->pixel_format, bt->width, bt->height, bt->pitch, bt->offset, bt->handle,
               un->smp == 0xff ? -1 : un->smp, sk ? sk->min_linear : -1, sk ? sk->mag_linear : -1,
               sk ? sk->addr_s : -1, sk ? sk->addr_t : -1, sk ? sk->normalized : -1);
      }
      struct mfcs_texture bt_eff = *bt;
      if (!p->fs.read_only) bt_eff.owned_bo = 0;
      if (un->smp != 0xff && (!sk || sk->mip == 0) && bt_eff.levels > 1)
         bt_eff.levels = 1;
      tb->surface = rp_shadow(ps, &bt_eff, mf, err, err_size);
      if (!tb->surface)
         goto out_free;
      rp_sampler_state(tb, sk);
      tb->swizzle_explicit = true;
      swz_compose(sw, swz_norm(bt->swizzle));
      memcpy(tb->swizzle, sw, 4);
   }
   d.num_textures = v->nunits;
   if (!mf_job_has_room(&ps->job, 8192, rp_indirect_room(ps))) {
      snprintf(err, err_size, "%s: draw too large for one GPU job", p->name);
      goto out_free;
   }
   if (ps->job.bo_count + mf_job_draw_new_bos(&ps->job, &d) > MF_MAX_JOB_BOS) {
      snprintf(err, err_size, "%s: one draw references %u buffers; a V3D job takes at most %u", p->name,
               ps->job.bo_count + mf_job_draw_new_bos(&ps->job, &d), MF_MAX_JOB_BOS);
      goto out_free;
   }
   if (!mf_job_draw(&ps->job, &d)) {
      snprintf(err, err_size, "%s: draw encoding failed", p->name);
      goto out_free;
   }
   if (!p->vs.read_only || !p->fs.read_only)
      ps->writes_memory = true;
   if (p->qc_fixed_position && ps->job.draw_count <= ARRAY_SIZE(ps->qc) && ps->njobs == 1 &&
       (dr->primitive == 3 || dr->primitive == 4) && !dr->vertex_start && !dr->base_vertex &&
       !dr->base_instance && dr->instance_count == 1 && dr->vertex_count >= 3 && dr->vertex_count <= 192 &&
       (!dr->indexed || dr->index_type <= 1) && d.vb.stride == 48 && d.vp_x == 0 && d.vp_y == 0 &&
       d.vp_w == ps->width && d.vp_h == ps->height && ubos[2] && ubos[2] != ps->zero_bo &&
       (!st->vs.buffers[2].bytes || st->vs.buffers[2].bytes_len >= 64)) {
      ps->qc[ps->job.draw_count - 1] = (struct rp_qc_bounds){
         .strip = dr->primitive == 4,
         .vertex = d.vb.bo, .matrix = ubos[2], .index = d.index_bo,
         .voff = d.vb.offset, .moff = offs[2], .ioff = d.index_offset, .n = dr->vertex_count,
         .index_bytes = dr->indexed ? (dr->index_type ? 4u : 2u) : 0,
         .vertex_bytes = st->vs.buffers[1].bytes ? st->vs.buffers[1].bytes_len : st->vs.buffers[1].size
      };
   } else if (ps->njobs == 1 && ps->job.draw_count && ps->job.draw_count <= ARRAY_SIZE(ps->qc) &&
              p->vs.read_only && p->fs.read_only) {
      rp_record_clip(ps, &ps->qc[ps->job.draw_count - 1], &d);
   }
   ret = 1;
out_free:
   free(ubos);
   free(used);
   free(offs);
out:
   if (!ret) {
      ps->failed = true;
      logf_("mfrp: draw failed: %s", err);
   }
   pthread_mutex_unlock(&g_lock);
   return ret;
}

/* Consult exactly the bytes the GPU reads: arena uploads for setBytes,
 * otherwise a retained, uploaded WS mirror. Never inspect a live host binding. */
static const uint8_t *
rp_qc_input(const struct mf_bo *bo, uint32_t off, uint32_t need, mfrp_ws_lookup lookup, void *ctx)
{
   if (!bo)
      return NULL;
   size_t n = bo->size;
   const uint8_t *map = bo->map ? bo->map : lookup(ctx, bo->handle, bo->offset, &n);
   return map && off <= n && need <= n - off ? map + off : NULL;
}

/* Keep a separate extent for each triangle in a list. A strip uses one
 * conservative extent. Coordinates refer to uploaded data, including indices. */
static bool
rp_cover_draw(struct mfrp_pass *ps, const struct rp_qc_bounds *q, mfrp_ws_lookup lookup, void *ctx)
{
   if (q->clip.x1) {
      mf_job_cover(&ps->job, &q->clip, 1, NULL, 0);
      return true;
   }
   if (!q->n)
      return false;
   const uint8_t *vp = rp_qc_input(q->vertex, q->voff, q->vertex_bytes, lookup, ctx);
   const uint8_t *mp = rp_qc_input(q->matrix, q->moff, 64, lookup, ctx);
   const uint8_t *ip = rp_qc_input(q->index, q->ioff, q->index_bytes * q->n, lookup, ctx);
   if (!vp || !mp || (q->index_bytes && !ip))
      return false;
   float m[16];
   memcpy(m, mp, sizeof(m));
   /* Require an affine 2D transform with exactly unit w. No perspective
    * division or positional displacement by z. */
   if (m[3] != 0 || m[7] != 0 || m[11] != 0 || m[15] != 1 || m[8] != 0 || m[9] != 0)
      return false;
   for (unsigned j = 0; j < 16; ++j)
      if (!(m[j] >= -8 && m[j] <= 8))
         return false;
   struct mf_rect rects[64];
   unsigned count = 0;
   double lo[2] = {0}, hi[2] = {0};
   for (unsigned i = 0; i < q->n; ++i) {
      uint32_t ix = i;
      if (ip) {
         ix = 0;
         memcpy(&ix, ip + i * q->index_bytes, q->index_bytes);
         if (ix == (q->index_bytes == 2 ? 0xffffu : 0xffffffffu))
            return false;
      }
      const uint64_t off = 48ull * ix;
      if (off + 16 > q->vertex_bytes)
         return false;
      float v[4];
      memcpy(v, vp + off, sizeof(v));
      /* Bound source magnitudes as well as products. Flush-to-zero of
       * tiny scales cannot move a vertex by a pixel in this domain. */
      if (v[3] != 1 || !(v[0] >= -65536 && v[0] <= 65536 && v[1] >= -65536 && v[1] <= 65536 &&
                         v[2] >= -8192 && v[2] <= 8192))
         return false;
      for (unsigned j = 0; j < 2; ++j) {
         const double a = (double)m[j] * v[0], b = (double)m[j + 4] * v[1];
         if (!(a >= -8 && a <= 8 && b >= -8 && b <= 8))
            return false;
         const double clip = a + b + m[j + 12];
         if (!(clip >= -2 && clip <= 2))
            return false;
         const double pos = j ? (1 - clip) * 0.5 * ps->height : (1 + clip) * 0.5 * ps->width;
         if (i == 0 || (!q->strip && i % 3 == 0)) {
            lo[j] = hi[j] = pos;
         } else {
            if (pos < lo[j]) lo[j] = pos;
            if (pos > hi[j]) hi[j] = pos;
         }
      }
      if (q->strip ? i + 1 == q->n : i % 3 == 2) {
         /* Absolute terms sum to at most 24, hence float rounding is
          * below 24*4*2^-23*4096 < 0.05 pixels. Round outward and pad
          * for viewport conversion and subpixel rasterization. */
         rects[count++] = (struct mf_rect){
            (int)(lo[0] - 2), (int)(lo[1] - 2), (int)(hi[0] + 3), (int)(hi[1] + 3)
         };
      }
   }
   mf_job_cover(&ps->job, rects, count, NULL, 0);
   return true;
}

void
mfrp_ws_bound_draws(struct mfrp_pass *ps, mfrp_ws_lookup lookup, void *ctx)
{
   if (!ps || !lookup || ps->failed || ps->njobs != 1 || !ps->job.draw_count ||
       ps->job.draw_count > ARRAY_SIZE(ps->qc) || ps->nrt != 1 || ps->samples != 1 ||
       ps->layers != 1 || ps->zs_on || !ps->job.render_bbox_only ||
       ps->width > 8192 || ps->height > 8192)
      return;
   struct mf_job *job = &ps->job;
   job->tile_cover = true;
   for (unsigned i = 0; i < job->draw_count; ++i) {
      if (!rp_cover_draw(ps, &ps->qc[i], lookup, ctx)) {
         job->tile_cover = false;
         return;
      }
   }
   if (mf_perf_tracing())
      mf_perf_trace("Q%u/b%u,%u,%u,%u", job->draw_count, job->bb_x0, job->bb_y0, job->bb_x1, job->bb_y1);
}

uint32_t
mfrp_debug_pass_barriers(const struct mfrp_pass *ps)
{
   return ps ? ps->barriers : 0;
}

int
mfrp_pass_barrier(struct mfrp_pass *ps, char *err, size_t err_size)
{
   err[0] = 0;
   if (!ps) {
      snprintf(err, err_size, "barrier outside a render pass");
      return 0;
   }
   pthread_mutex_lock(&g_lock);
   int ok = !ps->failed;
   if (!ok)
      snprintf(err, err_size, "barrier in a render pass that has failed");
   /* nothing drawn in this job since the last one: nothing to make visible */
   else if (ps->job.draw_count) {
      ok = rp_split(ps, MF_RP_BARRIER, err, err_size);
      if (ok)
         ps->barriers++;
      else
         ps->failed = true;
   }
   pthread_mutex_unlock(&g_lock);
   return ok;
}

int
mfrp_pass_set_zs_store(struct mfrp_pass *ps, uint8_t stencil, uint8_t store)
{
   if (!ps || stencil > 1 || (store && (!ps->zs[stencil].surf.bo || ps->zs_scratch[stencil])))
      return 0;
   ps->zs[stencil].store = ps->job.zs[stencil].store = store != 0;
   return 1;
}

int
mfrp_pass_set_color_store(struct mfrp_pass *ps, unsigned index, uint8_t store, uint8_t resolve, char *err,
                          size_t err_size)
{
   err[0] = 0;
   if (!ps || index >= ps->nrt || !ps->rts[index].surf.bo) {
      snprintf(err, err_size, "store action for colour attachment %u, which the pass does not have", index);
      return 0;
   }
   if (resolve && !ps->resolve_surf[index].bo) {
      snprintf(err, err_size, "colour attachment %u: multisample resolve without a resolve texture", index);
      return 0;
   }
   pthread_mutex_lock(&g_lock);
   /* the pass's targets (later jobs) and its current job (stores are emitted at mf_job_end) */
   ps->rts[index].store = store != 0;
   if (resolve)
      ps->rts[index].resolve = ps->resolve_surf[index];
   else
      memset(&ps->rts[index].resolve, 0, sizeof(ps->rts[index].resolve));
   if (index < ps->job.nrt) {
      ps->job.rt[index].store = store != 0;
      /* (its BO joins the job's list when the store packet is emitted, mfv3d_cl.h) */
      ps->job.rt[index].resolve = ps->rts[index].resolve;
   }
   pthread_mutex_unlock(&g_lock);
   return 1;
}

int
mfrp_pass_end(struct mfrp_pass *ps, uint64_t *gpu_us, char *err, size_t err_size)
{
   return mfrp_pass_end_mip(ps, NULL, 0, gpu_us, err, err_size);
}

int
mfrp_pass_end_mip(struct mfrp_pass *ps, const struct mfcs_texture *root, uint64_t next_gen,
                  uint64_t *gpu_us, char *err, size_t err_size)
{
   err[0] = 0;
   if (gpu_us)
      *gpu_us = 0;
   if (!ps)
      return 0;
   pthread_mutex_lock(&g_lock);
   int ok = 1;
   struct mf_submit_cl sub;
   if (!rp_copy_shadows(ps, err, err_size))
      ok = 0;
   if (ok) {
      const uint64_t t0 = mf_perf_now_ns();
      const bool shared = !root && rp_share(ps);
      if (!shared && !mf_job_end(&ps->job, &sub)) {
         snprintf(err, err_size, "render job encoding failed (%u BOs)", ps->job.bo_count);
         ok = 0;
      } else if (!shared && !rp_submit_render(ps, &sub)) {
         snprintf(err, err_size, "render job submit failed (kr 0x%x)", rp_last_kr());
         ok = 0;
      } else if (!rp_write_visibility_locked(ps)) {
         snprintf(err, err_size, "visibility results could not be read back");
         ok = 0;
      } else {
         rp_zs_invalidate(ps);
         if (!ps->receipt && !ps->shared) ps->gpu_us += rp_last_job_us();
         if (gpu_us)
            *gpu_us = ps->gpu_us;
         for (uint32_t i = 0; i < ps->nrt; i++) {
            const struct mf_rt_target *rt = &ps->rts[i];
            if (!rt->surf.bo || !rt->store)
               continue;
            if (root && !ps->failed && ps->njobs == 1 && ps->nrt == 1 && ps->samples == 1 &&
                ps->layers == 1 && !ps->zs_on && !rt->resolve.bo)
               shadow_cache_store_mip_locked(&rt->surf, root, next_gen);
            else
               shadow_cache_invalidate_locked(rt->surf.bo->handle, ps->output.sid);
         }
      }
      const uint64_t ns = mf_perf_now_ns() - t0;
      mf_perf_record_mfrp(ns, ok ? &ps->job : NULL, MF_RP_FINAL, ps->receipt || ps->shared ? in_flight_count : 0);
      if (mf_perf_tracing() && ps->rts[0].surf.bo) {
         mf_perf_trace("P%ux%u/h%u/d%u:%llu", ps->width, ps->height, ps->rts[0].surf.bo->handle,
                       ps->draws_done + ps->job.draw_count, (unsigned long long)(ns / 1000));
         /* The final job of this pass: RT0 load action, clip union, emitted/grid supertiles. */
         if (ok)
            mf_perf_trace("R%u/b%u,%u,%u,%u/s%u,%u", ps->job.rt[0].load,
                          ps->job.bb_x0, ps->job.bb_y0, ps->job.bb_x1, ps->job.bb_y1,
                          ps->job.perf_st_emit, ps->job.perf_st_grid);
      }
   }
   const bool queued = ps->shared || ps->receipt;
   logf_("mfrp: pass %ux%u, %u draws in %u job(s), %u BOs in the last: %s (%llu us)", ps->width, ps->height,
         ps->draws_done + ps->job.draw_count, ps->njobs, ps->job.bo_count, ok ? "done" : err,
         (unsigned long long)ps->gpu_us);
   if (!queued) rp_pass_free_locked(ps);
   pthread_mutex_unlock(&g_lock);
   return ok;
}

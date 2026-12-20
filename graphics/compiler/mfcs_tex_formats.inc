/* mfcs_tex_formats.inc - texture formats and sampler keys of the memory-path texture lowering.
 * Included by mfcs.c (V3D) and graphics/polaris/air_polaris.c (RX 580 AIR draws). */

/* ---- formats -------------------------------------------------------------- */

enum fmt_id {
   F_NONE = 0, F_RGBA8, F_BGRA8, F_R8, F_A8, F_RG8, F_RGBA16F, F_RG16F, F_R16F, F_RGBA32F,
   F_RG32F, F_R32F, F_RGBA16UN, F_RG16UN, F_R16UN, F_RGB10A2,
   F_GBGR422,   /* MTLPixelFormatGBGR422 (240): bytes Y'0 Cb Y'1 Cr ('yuvs'); read-only */
   F_BGRG422,   /* MTLPixelFormatBGRG422 (241): bytes Cb Y'0 Cr Y'1 ('2vuy'); read-only */
   F_R32UI,     /* MTLPixelFormatR32Uint (53): written (VideoToolbox packs 4 Y' or 2 CbCr per texel) */
   F_D32F,      /* MTLPixelFormatDepth32Float (252): read and sampled as (d, d, d, 1); not written */
   F_D16,       /* MTLPixelFormatDepth16Unorm (250) */
   F_RG16UI,    /* RG16Uint jump-flood coordinates */
   F_INT,       /* every other integer format: fmt_desc.nc channels of .bits bits, .sgn signed */
   F_ASTC_8X8,  /* 16 bytes per block, TMU only */
   F_COUNT
};

struct fmt_desc {
   uint32_t mtl;
   uint8_t id, bpp, srgb, has_alpha;
   uint8_t nc, bits, sgn;   /* F_INT */
};

static const struct fmt_desc k_formats[] = {
   { 1, F_A8, 1, 0, 1 },       { 10, F_R8, 1, 0, 0 },     { 11, F_R8, 1, 1, 0 },
   { 20, F_R16UN, 2, 0, 0 },   { 25, F_R16F, 2, 0, 0 },   { 30, F_RG8, 2, 0, 0 },
   { 31, F_RG8, 2, 1, 0 },     { 55, F_R32F, 4, 0, 0 },   { 60, F_RG16UN, 4, 0, 0 },
   { 63, F_RG16UI, 4, 0, 0 },
   { 194, F_ASTC_8X8, 16, 1, 1 }, { 212, F_ASTC_8X8, 16, 0, 1 },
   { 65, F_RG16F, 4, 0, 0 },   { 70, F_RGBA8, 4, 0, 1 },  { 71, F_RGBA8, 4, 1, 1 },
   { 80, F_BGRA8, 4, 0, 1 },   { 81, F_BGRA8, 4, 1, 1 },  { 90, F_RGB10A2, 4, 0, 1 },
   { 105, F_RG32F, 8, 0, 0 },  { 110, F_RGBA16UN, 8, 0, 1 }, { 115, F_RGBA16F, 8, 0, 1 },
   { 125, F_RGBA32F, 16, 0, 1 },
   { 240, F_GBGR422, 2, 0, 0 }, { 241, F_BGRG422, 2, 0, 0 }, { 53, F_R32UI, 4, 0, 0 },
   { 252, F_D32F, 4, 0, 0 },   { 250, F_D16, 2, 0, 0 },
   /* (at the end: variant keys hold the index) Geekbench's Path Tracer samples an RGBA8Uint sky */
   { 13, F_INT, 1, 0, 0, 1, 8, 0 },    { 14, F_INT, 1, 0, 0, 1, 8, 1 },
   { 23, F_INT, 2, 0, 0, 1, 16, 0 },   { 24, F_INT, 2, 0, 0, 1, 16, 1 },
   { 33, F_INT, 2, 0, 0, 2, 8, 0 },    { 34, F_INT, 2, 0, 0, 2, 8, 1 },
   { 54, F_INT, 4, 0, 0, 1, 32, 1 },   { 64, F_INT, 4, 0, 0, 2, 16, 1 },
   { 73, F_INT, 4, 0, 1, 4, 8, 0 },    { 74, F_INT, 4, 0, 1, 4, 8, 1 },
   { 103, F_INT, 8, 0, 0, 2, 32, 0 },  { 104, F_INT, 8, 0, 0, 2, 32, 1 },
   { 113, F_INT, 8, 0, 1, 4, 16, 0 },  { 114, F_INT, 8, 0, 1, 4, 16, 1 },
   { 123, F_INT, 16, 0, 1, 4, 32, 0 }, { 124, F_INT, 16, 0, 1, 4, 32, 1 },
   { 94, F_RGB10A2, 4, 0, 1 },
};

static bool
fmt_is_422(const struct fmt_desc *f)
{
   return f && (f->id == F_GBGR422 || f->id == F_BGRG422);
}

static bool
fmt_is_int(const struct fmt_desc *f)
{
   return f && (f->id == F_INT || f->id == F_RG16UI || f->id == F_R32UI);
}

static const struct fmt_desc *
fmt_lookup(uint32_t mtl)
{
   for (unsigned i = 0; i < sizeof(k_formats) / sizeof(k_formats[0]); i++)
      if (k_formats[i].mtl == mtl)
         return &k_formats[i];
   return NULL;
}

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

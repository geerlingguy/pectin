/*
 * air_polaris: Metal render pipelines (an AIR vertex + fragment function, as WindowServer's QuartzCore
 * pipelines) as two compute kernels for Polaris GPUs (the RX 580), so that WindowServer's own shader
 * draws can run on the card that holds its surfaces.
 *
 *   - The vertex kernel runs the vertex function once per vertex of the draw (64 per workgroup): the
 *     vertex id from the index list or the first vertex, the [[stage_in]] attributes fetched from their
 *     buffers by the pipeline's vertex descriptor, and the outputs stored to the vertex-out buffer: the
 *     position in window coordinates (x, y, viewport z, 1/w), then one 16-byte slot per varying, and
 *     the pixel bounds of each 32 vertices (so the buffer needs no initialisation: it can be private).
 *   - The fragment kernel shades the draw's box in 8x8 tiles of 2x2 quads (as graphics/polaris/
 *     mfws_polaris.c): every pixel walks the draw's triangles in order; where one covers it (consistent
 *     tie rule), the fragment function runs with its inputs interpolated (perspective-correct, no
 *     perspective or flat) and its colour, blended by the pipeline's blend state in the shader, becomes
 *     the pixel's value. The pixel is stored once. A tile outside the vertex kernel's bounds exits.
 *   - Textures are sampled in software (graphics/compiler/mfcs_tex_lower.inc, as mfcs does for V3D
 *     kernels): their memory and parameters are buffers.
 *
 * Bindings (Metal buffer slots of the compute pipelines; the binding table has 31):
 *   vertex kernel: the vertex function's buffers at their own slots (< AIRP_SLOT_PARAM), the header,
 *     the vertex-out buffer, the index list (u16 / u32 as the key says, starting at the draw's first);
 *   fragment kernel: the fragment function's buffers at their own slots (< AIRP_SLOT_TEX0), texture t's
 *     memory (level 0 pixel 0, 0) at AIRP_SLOT_TEX0 + t, its parameters and mip table in the parameter block, the header, the
 *     vertex-out buffer, the destination (pixel 0, 0).
 * A slot whose bit is in the key's in_place mask is not bound: its memory is V3D memory read in place
 * through the V3D's page table (the header's va / size for that slot), as mfws_polaris does.
 */
#ifndef PECTIN_AIR_POLARIS_H
#define PECTIN_AIR_POLARIS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
   AIRP_LOCAL = 64,
   AIRP_SLOT_TEX0 = 12,  /* fragment textures 0 .. 14 */
   AIRP_MAX_TEX = 15,
   AIRP_SLOT_PARAM = 27, /* texture parameters (mfcs layout: 16 + 16 t: width, height, pitch, last level) */
   AIRP_SLOT_HDR = 28,
   AIRP_SLOT_VOUT = 29,
   AIRP_SLOT_INDEX = 30, /* vertex kernel */
   AIRP_SLOT_DST = 30,   /* fragment kernel */
   /* vertex-out: per 32 vertices int32 bounds x0, y0, x1, y1 (inclusive pixels, a vertex behind the eye: all),
    * then the vertices from here */
   AIRP_VOUT_BASE = 2048,
   /* parameter block: texture t at 16 + 16 t (width, height, pitch, images), then from AIRP_MIP_TABLE per
    * texture t AIRP_MIP_SLOT_BYTES: levels 0..14 (width, height, pitch, byte offset from level 0; levels past
    * the texture's last repeat it) and in entry 15 the last level (as mfrp's render stages have it) */
   AIRP_MIP_TABLE = 768,
   AIRP_MIP_SLOT_BYTES = 256,
   AIRP_PARAM_BYTES = AIRP_MIP_TABLE + 16 * AIRP_MIP_SLOT_BYTES,
};

/* Slot AIRP_SLOT_HDR (both kernels). */
struct airp_header {
   int32_t ox, oy;          /* fragment grid origin, pixels */
   int32_t clip[4];         /* x0, y0, x1, y1 (exclusive): scissor and target */
   uint32_t nvert;          /* vertices the vertex kernel runs (index list entries, or vertex count) */
   uint32_t ntri;           /* triangles of the draw */
   uint32_t vertex_start;   /* not indexed: the first vertex */
   int32_t base_vertex;     /* indexed: added to each index */
   uint32_t dst_pitch;      /* bytes */
   uint32_t flags;          /* AIRP_F_* */
   float vp[6];             /* viewport: origin x, y, width, height, znear, zfar */
   float blend_color[4];
   uint32_t pad[10];
   uint32_t va[32];         /* in-place slots: V3D virtual address of the binding */
   uint32_t size[32];       /* and its bytes */
   uint32_t vbias[32];      /* vertex kernel: bytes subtracted from attribute fetches of a slot (its copy starts there) */
};
#define AIRP_F_CULL_FRONT 1u
#define AIRP_F_CULL_BACK 2u
#define AIRP_F_CCW 4u        /* front faces wind counter-clockwise */
#define AIRP_HEADER_BYTES 512u

/* What a variant is compiled for (zero what is unused; compared as bytes). */
struct airp_key {
   uint8_t primitive;       /* MTLPrimitiveType: 3 triangle, 4 triangle strip */
   uint8_t index_type;      /* 0 not indexed, 1 uint16, 2 uint32 */
   uint8_t pad0[2];
   uint32_t dst_format;     /* MTLPixelFormat of colour attachment 0: 115 RGBA16Float, 80 BGRA8Unorm, 70 RGBA8Unorm */
   uint32_t in_place;       /* bit per slot: V3D memory read in place (vertex buffers | textures, by kernel slot) */
   uint32_t tex_format[AIRP_MAX_TEX + 1];   /* fragment textures: MTLPixelFormat (0: unbound, reads 0) */
   uint32_t tex_swizzle[AIRP_MAX_TEX + 1];  /* MTLTextureSwizzleChannels (0: none) */
   uint8_t tex_kind[AIRP_MAX_TEX + 1];      /* MFCS_TEX_*: only 2D is taken */
   /* fragment argument samplers as struct mfcs_sampler's fields */
   struct {
      uint8_t valid, min_linear, mag_linear, addr_s, addr_t, normalized, border, mip, addr_r, compare, lod_clamp,
         max_aniso;
      float lod_min, lod_max;
   } smp[16];
};

struct airp_pipeline;
struct mfrp_pipeline_desc;

/* Translates the pipeline's vertex and fragment functions (air2nir; seconds for QuartzCore's uber shader on
 * the Pi: call it off the drawing thread). NULL + reason if it can't run as compute kernels here. */
struct airp_pipeline *airp_create(const struct mfrp_pipeline_desc *d, char *err, size_t errlen);
void airp_destroy(struct airp_pipeline *p);

/* What the caller needs to bind a draw (fixed for a pipeline). */
struct airp_info {
   uint32_t vs_buffers;     /* the vertex function's buffer slots (constant buffers and [[stage_in]] sources) */
   uint32_t fs_buffers;
   uint32_t vs_buffer_size[31], fs_buffer_size[31]; /* AIR's size of each (0 unknown: a pointer into an array) */
   uint32_t attr_buffers;   /* slots [[stage_in]] attributes read: copies may start late (header vbias) */
   uint32_t fs_textures;    /* fragment texture slots the function declares */
   uint32_t fs_samplers;
   uint32_t varyings;       /* vertex-out stride = (1 + varyings) * 16 */
   bool reads_dst;          /* blending or [[color(0)]]: the destination is read */
   uint32_t vs_buffer_elem[31]; /* AIR's element size of each vertex buffer pointer (0 unknown); last: older
                                 * bundles' info is shorter */
};
const struct airp_info *airp_info(const struct airp_pipeline *p);

/* Compiles the variant for 'key' into a vertex and a fragment kernel (AIRP_LOCAL x 1 x 1 threads each). False
 * with a reason when a draw of this kind can't run on the card (the caller draws it elsewhere). */
struct paco_kernel;
bool airp_compile(struct airp_pipeline *p, const struct airp_key *key, bool print_nir, struct paco_kernel *vs,
                  struct paco_kernel *fs, char *err, size_t errlen);

/* pectin-aco --airp: compiles a hand-built QuartzCore-like pipeline for common keys; returns the failures */
int airp_selftest(bool print_nir);

#ifdef __cplusplus
}
#endif

#endif

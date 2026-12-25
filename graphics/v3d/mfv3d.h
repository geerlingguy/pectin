/* mfv3d.h - V3D 7.1 back end.
 *
 * This is the hardware layer a real Metal driver sits on: buffer objects in the
 * V3D's GPU address space, control-list (CL) encoding for binning/rendering
 * jobs, TFU jobs, shader compilation through Mesa's broadcom compiler and the
 * uniform streams those shaders read.
 *
 * Everything here is backend-neutral. A backend supplies BO allocation and job
 * submission:
 *   - the offline backend (mfv3d_offline.c) allocates host memory with fake GPU
 *     addresses and "submits" by recording/decoding the job (used by the tests
 *     on the host Mac);
 *   - the IOKit backend (stage 2) maps these calls onto IOAccelV3DUserClient
 *     selectors (see DESIGN.md "Command submission").
 */
#ifndef MFV3D_H
#define MFV3D_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

struct nir_shader;
struct mf_job_pool;
struct v3d_compiler;
struct v3d_device_info;
struct v3d_prog_data;

/* ------------------------------------------------------------------------ */
/* Buffer objects                                                           */
/* ------------------------------------------------------------------------ */

struct mf_bo {
   uint32_t handle;   /* kernel handle (offline: index) */
   uint32_t offset;   /* GPU virtual address */
   uint32_t size;     /* bytes, page aligned */
   void *map;         /* CPU mapping */
   bool no_sync;      /* pre-synced / GPU-clean BO (skips pre and post cache sync) */
   bool no_post_sync; /* skip post-job cache sync (GPU->GPU handoff; pre-sync still runs if !no_sync) */
   bool client_mapped;/* wrapped client BO that is CPU-mapped in the kernel (for prefer_userspace_sync) */
   bool shared_read;  /* render wrapper only, all bindings proven read-only on an owned BO */
   bool binning;      /* render wrapper only, the geometry step may access it */
   uint32_t upload_bytes; /* the driver's own upload memory, which the GPU only reads: the CPU has written
                           * this many bytes from its start. 0: any other buffer, synced as a whole */
   char name[32];
   uint32_t surface_id; /* IOSurface aliases can have distinct GPU handles. */
};

static inline void
mf_bo_wrote(struct mf_bo *bo, uint32_t bytes)
{
   if (bo)
      bo->upload_bytes = bytes ? bytes : 1;
}

/* Mirrors struct drm_v3d_submit_cl (Linux include/uapi/drm/v3d_drm.h) so the
 * kernel interface can follow the Linux uAPI one-to-one. */
#define MF_MAX_JOB_BOS 64
struct mf_submit_cl {
   uint32_t bcl_start, bcl_end;   /* bcl_start == bcl_end: no binning job */
   uint32_t rcl_start, rcl_end;
   uint32_t qma, qms, qts;        /* tile alloc base/size, tile state base */
   uint32_t flags;
   uint32_t bo_handles[MF_MAX_JOB_BOS];
   uint32_t bo_handle_count;
   uint64_t bo_nosync_mask;
   uint32_t bo_upload_bytes[MF_MAX_JOB_BOS]; /* mf_bo.upload_bytes */
   bool prefer_userspace_sync;    /* v2: bypass K_V2_FLAG_CACHE_SYNC for large mapped no_sync BOs */
};

static inline bool
mf_skip_pre_sync(uint64_t mask, uint32_t index)
{
   return index < 64 && (mask & (1ull << index));
}

/* Fixed desktop draws use slot-local vertex streams. Shared surfaces
 * are only accessed by the ordered render lists. Wait before submission
 * when the CPU must service either side of a shared buffer. */
static inline bool
mf_render_needs_wait(const struct mf_submit_cl *next, const struct mf_bo *written,
                     bool userspace_post)
{
   if (!next->prefer_userspace_sync)
      return false;
   for (uint32_t i = 0; i < next->bo_handle_count; ++i) {
      if (next->bo_handles[i] != written->handle)
         continue;
      if ((userspace_post && !written->no_post_sync) ||
          !mf_skip_pre_sync(next->bo_nosync_mask, i))
         return true;
   }
   return false;
}

/* Mirrors struct drm_v3d_submit_tfu (v71 layout). */
struct mf_submit_tfu {
   uint32_t icfg, iia, iis, ica, iua, ioa, ios, coef[4];
   uint32_t v71_ioc;
   uint32_t bo_handles[4];
   uint32_t bo_pre_nosync_mask;
   uint32_t bo_post_nosync_mask;
};

/* Mirrors v3d::CsdJobReq / struct drm_v3d_submit_csd (V3D 7.1 CSD dispatch). */
struct mf_submit_csd {
   uint32_t cfg[7];
   uint32_t cfg7;
   uint32_t bo_handles[MF_MAX_JOB_BOS];
   uint32_t bo_handle_count;
   uint64_t bo_pre_nosync_mask;
   uint64_t bo_post_nosync_mask;
};

struct mf_backend_ops {
   bool (*bo_alloc)(void *ctx, uint32_t size, const char *name, struct mf_bo *out);
   bool (*bo_alloc_ex)(void *ctx, uint32_t size, const char *name, bool need_map, struct mf_bo *out);
   void (*bo_free)(void *ctx, struct mf_bo *bo);
   bool (*bo_sync)(void *ctx, const struct mf_bo *bo);
   bool (*submit_cl)(void *ctx, const struct mf_submit_cl *submit);
   bool (*submit_tfu)(void *ctx, const struct mf_submit_tfu *submit);
   bool (*submit_csd)(void *ctx, const struct mf_submit_csd *submit);
   bool (*wait_idle)(void *ctx);
   /* GET_PARAM; returns false if unsupported. 'param' is DRM_V3D_PARAM_*. */
   bool (*get_param)(void *ctx, uint32_t param, uint64_t *value);
};

/* ------------------------------------------------------------------------ */
/* Device                                                                   */
/* ------------------------------------------------------------------------ */

struct mf_device {
   struct v3d_device_info *devinfo;
   const struct v3d_compiler *compiler;
   const struct mf_backend_ops *ops;
   void *backend;
   bool has_draw_index_record;    /* 2712D0 / V3D 7.1.10+ shader record layout */
   struct mf_shader_cache *shader_cache; /* compiled programs (mfv3d_shader.c) */
   struct mf_bo *csd_unif_bo;     /* reusable grow-only CSD uniform/state scratch BO */
   struct mf_bo *csd_shared_bo;   /* reusable grow-only CSD shared-memory scratch BO */
};

bool mf_device_init(struct mf_device *dev, const struct mf_backend_ops *ops, void *backend);
void mf_device_finish(struct mf_device *dev);
/* Extra threads that may compile one large shader (default 0). Set it before the first compile. */
void mf_device_set_strategy_threads(struct mf_device *dev, unsigned n);
/* Keep compiled QPU programs in a private directory (created if needed) and in
 * memory, so the same shader is compiled once rather than in every process.
 * Programs are only reused for the same input, compiler build and GPU. */
bool mf_device_use_user_cache(struct mf_device *dev);
bool mf_device_set_shader_cache_dir(struct mf_device *dev, const char *dir);
/* From now on this process writes cache entries on a background queue, so that no caller waits for the disk. Entries
 * still queued when the process ends are lost. */
void mf_shader_cache_write_behind(void);
void *mf_air_cache_read(struct mf_device *dev, const uint8_t digest[32], size_t *n);
void mf_air_cache_write(struct mf_device *dev, const uint8_t digest[32], const void *data, size_t n);
void mf_shader_cache_free(struct mf_device *dev);

struct mf_bo *mf_bo_create(struct mf_device *dev, uint32_t size, const char *name);
struct mf_bo *mf_bo_create_ex(struct mf_device *dev, uint32_t size, const char *name, bool need_map);
void mf_bo_destroy(struct mf_device *dev, struct mf_bo *bo);

/* ------------------------------------------------------------------------ */
/* Shaders                                                                  */
/* ------------------------------------------------------------------------ */

/* One compiled QPU program and everything the encoder needs from prog_data. */
struct mf_shader {
   int stage;                     /* mesa_shader_stage */
   bool is_coord;                 /* vertex shader compiled as the binning (coordinate) shader */
   struct mf_bo *bo;              /* QPU code (+ prefetch padding) */
   uint32_t code_offset;
   uint32_t qpu_count;
   struct v3d_prog_data *prog_data;
};

/* A render pipeline = coordinate shader + vertex shader + fragment shader. */
struct mf_render_pipeline {
   struct mf_shader cs, vs, fs;
   uint32_t num_vattrs;           /* vertex attribute slots used */
   uint8_t vattr_components[16];  /* component count of each attribute in memory */
   bool blend_enable;             /* premultiplied src-over when true */
   bool rt_uint;                  /* FS writes a uint to an R32_UINT target */
   bool vs_borrowed;              /* cs/vs belong to another pipeline (mf_pipeline_borrow_vs) */
   /* register spilling: per-thread scratch the shaders address through
    * QUNIFORM_SPILL_* (v3dv_pipeline.c pipeline_check_spill_size) */
   struct mf_bo *spill_bo;
   uint32_t spill_size_per_thread;
   /* compiled for 4x multisampled passes (mf_fs_ms): TLB writes, sample masks, alpha to coverage;
    * sample_rate: the FS runs once per sample (it reads [[sample_id]] or per-sample inputs) */
   bool msaa, sample_rate;
   uint32_t vpm_bin_As, vpm_bin_Vc, vpm_bin_Ve;
   uint32_t vpm_As, vpm_Vc, vpm_Ve;
   /* layered rendering: the vertex function writes [[render_target_array_index]]. V3D's
    * binner sorts a primitive into a layer's tile lists only by a geometry shader's vertex
    * header, so a pass-through GS (as v3dv adds for multiview) hands every primitive on with the
    * layer of its first vertex (Apple's provoking vertex); gs_prim: MF_GS_PRIM_* it takes in.
    * cs / vs then feed gs_bin / gs instead of the binner / the FS. */
   bool has_gs;
   uint8_t gs_prim;
   struct mf_shader gs_bin, gs;
   uint32_t vpm_bin_gs_width, vpm_bin_Gd, vpm_bin_Gv;
   uint32_t vpm_gs_width, vpm_Gd, vpm_Gv;
};

/* On odd strip triangles, V3D presents vertices as (i + 1, i, i + 2).
 * Read the layer from input 1 to select vertex i as Metal requires. */
enum { MF_GS_PRIM_POINTS = 0, MF_GS_PRIM_LINES = 1, MF_GS_PRIM_TRIANGLES = 2, MF_GS_PRIM_TRIANGLE_STRIP = 3 };

/* The vertex stage of a layered pipeline, after the FS of 'out' is compiled: 'vs' (gone
 * through mf_vs_prepare, consumed) writes VARYING_SLOT_LAYER; a pass-through geometry shader
 * for 'gs_prim' primitives is made from its outputs and the coordinate, vertex, GS bin and GS
 * render programs compiled and linked; the pipeline is finished (VPM configuration). */
bool mf_pipeline_compile_layered_vertex(struct mf_device *dev, struct nir_shader *vs, uint8_t gs_prim,
                                        struct mf_render_pipeline *out, FILE *log);

/* Compile a VS/FS pair. Both NIR shaders are consumed (ralloc-freed).
 * The VS is compiled twice: once as coordinate shader, once as render VS.
 * 'swap_rb' asks the FS to write BGRA render targets. */
bool mf_pipeline_compile(struct mf_device *dev, struct nir_shader *vs, struct nir_shader *fs,
                         uint32_t num_vattrs, const uint8_t *vattr_components,
                         bool swap_rb, bool blend, struct mf_render_pipeline *out,
                         FILE *log);
/* Same, for an R32_UINT render target (FS output: one uint; framebuffer
 * fetch with load_tlb_color_brcm returns the raw 32 bits). */
bool mf_pipeline_compile_uint(struct mf_device *dev, struct nir_shader *vs, struct nir_shader *fs,
                              uint32_t num_vattrs, const uint8_t *vattr_components,
                              struct mf_render_pipeline *out, FILE *log);
/* Same, for a 2-plane MRT target: RT0 = R32_UINT, RT1 = R8_UINT (RGB10A8_2P_XR10). */
bool mf_pipeline_compile_xr10_2p(struct mf_device *dev, struct nir_shader *vs, struct nir_shader *fs,
                                 uint32_t num_vattrs, const uint8_t *vattr_components,
                                 struct mf_render_pipeline *out, FILE *log);
/* General 3D pipeline compilation: supports depth-only passes (no color write),
 * 32-bit TMU returns (required for D32F/D24S8/D16/R32F/R32UI sampling via bitmask),
 * and RGBA16F/RGBA8/BGRA8 targets. */
bool mf_pipeline_compile_3d(struct mf_device *dev, struct nir_shader *vs, struct nir_shader *fs,
                            uint32_t num_vattrs, const uint8_t *vattr_components,
                            bool swap_rb, bool blend, bool depth_only, uint32_t tex_32bit_mask,
                            struct mf_render_pipeline *out, FILE *log);
void mf_pipeline_destroy(struct mf_device *dev, struct mf_render_pipeline *p);

/* Compute pipeline (V3D 7.1 CSD). */
struct mf_compute_pipeline {
   struct mf_shader cs;
   uint32_t local_size[3];
   uint32_t shared_size;
   /* register spilling (QUNIFORM_SPILL_*): TMU scratch, as for render pipelines */
   struct mf_bo *spill_bo;
   uint32_t spill_size_per_thread;
};

/* Compile a MESA_SHADER_COMPUTE NIR shader (consumed / ralloc-freed). */
bool mf_compute_compile(struct mf_device *dev, struct nir_shader *cs, uint32_t tex_32bit_mask,
                        struct mf_compute_pipeline *out, FILE *log);
void mf_compute_destroy(struct mf_device *dev, struct mf_compute_pipeline *p);

/* NIR options the V3D back end expects (same as v3dv). */
struct nir_shader_compiler_options;
const struct nir_shader_compiler_options *mf_nir_options(struct mf_device *dev);

/* Disassemble a compiled shader. */
void mf_shader_disasm(struct mf_device *dev, const struct mf_shader *sh, FILE *out);

/* ------------------------------------------------------------------------ */
/* Textures / render targets                                                */
/* ------------------------------------------------------------------------ */

enum mf_tiling { MF_TILING_RASTER, MF_TILING_UIF_NO_XOR, MF_TILING_UIF_XOR,
                 /* smaller mip levels (v3d_setup_plane_slices): sampled only, never render targets */
                 MF_TILING_LINEARTILE, MF_TILING_UBLINEAR_1, MF_TILING_UBLINEAR_2 };

/* Only what stage 1 needs: 32bpp BGRA8/RGBA8 surfaces. */
/* R32_UINT: raw 32-bit pixels; the FS reads (framebuffer fetch) and writes them
 * itself, e.g. to blend in the shader or to encode formats the TLB lacks. */
enum mf_format {
   MF_FORMAT_BGRA8_UNORM,
   MF_FORMAT_RGBA8_UNORM,
   MF_FORMAT_R32_UINT,
   MF_FORMAT_RGBA16F,
   MF_FORMAT_R8_UINT,
   MF_FORMAT_D32F,
   MF_FORMAT_D24S8,
   MF_FORMAT_D16,
   /* general render targets (mf_job_begin_targets) */
   MF_FORMAT_RG16F,
   MF_FORMAT_R16F,
   MF_FORMAT_RGBA32F,
   MF_FORMAT_RG32F,
   MF_FORMAT_R32F,
   MF_FORMAT_R8_UNORM,
   MF_FORMAT_RG8_UNORM,
   MF_FORMAT_RGB10A2_UNORM,
   MF_FORMAT_RGBA8_SRGB,
   MF_FORMAT_BGRA8_SRGB,
   MF_FORMAT_RG16_UINT,
   MF_FORMAT_BGR10_XR,  /* linear XR, packed by the fragment shader */
   MF_FORMAT_BGR10A2_UNORM,
   MF_FORMAT_S8,
   /* ASTC in the order of V3D's texture data formats, then the same with sRGB decoding */
   MF_FORMAT_ASTC_4X4, MF_FORMAT_ASTC_5X4, MF_FORMAT_ASTC_5X5, MF_FORMAT_ASTC_6X5,
   MF_FORMAT_ASTC_6X6, MF_FORMAT_ASTC_8X5, MF_FORMAT_ASTC_8X6, MF_FORMAT_ASTC_8X8,
   MF_FORMAT_ASTC_10X5, MF_FORMAT_ASTC_10X6, MF_FORMAT_ASTC_10X8, MF_FORMAT_ASTC_10X10,
   MF_FORMAT_ASTC_12X10, MF_FORMAT_ASTC_12X12,
   MF_FORMAT_ASTC_4X4_SRGB, MF_FORMAT_ASTC_5X4_SRGB, MF_FORMAT_ASTC_5X5_SRGB, MF_FORMAT_ASTC_6X5_SRGB,
   MF_FORMAT_ASTC_6X6_SRGB, MF_FORMAT_ASTC_8X5_SRGB, MF_FORMAT_ASTC_8X6_SRGB, MF_FORMAT_ASTC_8X8_SRGB,
   MF_FORMAT_ASTC_10X5_SRGB, MF_FORMAT_ASTC_10X6_SRGB, MF_FORMAT_ASTC_10X8_SRGB, MF_FORMAT_ASTC_10X10_SRGB,
   MF_FORMAT_ASTC_12X10_SRGB, MF_FORMAT_ASTC_12X12_SRGB,
   MF_FORMAT_RG11B10F,
};

/* Bytes per stored element (one block for compressed textures). */
uint32_t mf_format_cpp(enum mf_format fmt);
/* Texels per block: 1x1 unless the format is compressed. */
void mf_format_block(enum mf_format fmt, uint32_t *width, uint32_t *height);
/* whether the tile buffer can resolve a 4x target of this format (8-bit and 16-bit float) */
bool mf_format_tlb_resolvable(enum mf_format fmt);

/* Compare functions (match V3D_COMPARE_FUNC_* 0..7). */
enum mf_compare_func {
   MF_COMPARE_NEVER    = 0,
   MF_COMPARE_LESS     = 1,
   MF_COMPARE_EQUAL    = 2,
   MF_COMPARE_LEQUAL   = 3,
   MF_COMPARE_GREATER  = 4,
   MF_COMPARE_NOTEQUAL = 5,
   MF_COMPARE_GEQUAL   = 6,
   MF_COMPARE_ALWAYS   = 7,
};

/* Stencil operations (match V3D_STENCIL_OP_* 0..7). */
enum mf_stencil_op {
   MF_STENCIL_ZERO    = 0,
   MF_STENCIL_KEEP    = 1,
   MF_STENCIL_REPLACE = 2,
   MF_STENCIL_INCR    = 3,
   MF_STENCIL_DECR    = 4,
   MF_STENCIL_INVERT  = 5,
   MF_STENCIL_INCWRAP = 6,
   MF_STENCIL_DECWRAP = 7,
};

enum mf_cull_mode {
   MF_CULL_NONE  = 0,
   MF_CULL_FRONT = 1,
   MF_CULL_BACK  = 2,
};

enum mf_prim_type {
   MF_PRIM_TRIANGLES      = 0,
   MF_PRIM_TRIANGLE_STRIP = 1,
   MF_PRIM_TRIANGLE_FAN   = 2,
   MF_PRIM_LINES          = 3,
   MF_PRIM_LINE_STRIP     = 4,
   MF_PRIM_POINTS         = 5,
};

enum mf_index_type {
   MF_INDEX_U16 = 0,
   MF_INDEX_U32 = 1,
   MF_INDEX_U8  = 2,
};

/* Vertex attribute element encoding (0 = float32, backward-compatible default). */
enum mf_attr_type {
   MF_ATTR_FLOAT       = 0,
   MF_ATTR_HALF        = 1,
   MF_ATTR_UBYTE_NORM  = 2,
   MF_ATTR_BYTE_NORM   = 3,
   MF_ATTR_USHORT_NORM = 4,
   MF_ATTR_SHORT_NORM  = 5,
   MF_ATTR_UINT        = 6,
   MF_ATTR_INT         = 7,
   MF_ATTR_USHORT      = 8,
   MF_ATTR_UBYTE       = 9,
   MF_ATTR_UBYTE_SCALED = 10, /* unsigned byte converted to float, 0..255 */
};

struct mf_stencil_face {
   uint8_t func;          /* enum mf_compare_func */
   uint8_t fail_op;       /* enum mf_stencil_op */
   uint8_t depth_fail_op; /* enum mf_stencil_op */
   uint8_t pass_op;       /* enum mf_stencil_op */
   uint8_t compare_mask;
   uint8_t write_mask;
   uint8_t ref;
};

struct mf_surface {
   struct mf_bo *bo;
   uint32_t offset;               /* byte offset of level 0 in bo */
   uint32_t width, height;
   uint32_t stride;               /* bytes per row for raster */
   uint32_t padded_height_ub;     /* UIF: padded height in UIF blocks */
   enum mf_tiling tiling;
   enum mf_format format;
   uint32_t levels;               /* mip levels the TMU may sample (0 or 1: level 0 only); the
                                   * smaller levels sit below level 0 as mf_miptree_layout puts them */
};

/* A sampled mip chain laid out as the TMU walks it from level 0 (v3dv_image.c:
 * v3d_setup_plane_slices for a 2D single-sample tiled image): the smallest level at
 * offset 0, level 0 last. */
#define MF_MAX_LEVELS 15
struct mf_miptree {
   uint32_t levels, size;
   struct {
      uint32_t offset, width, height;
      uint32_t stride;            /* bytes per row of the padded level */
      uint32_t padded_height;     /* rows of the padded level */
      enum mf_tiling tiling;
   } slice[MF_MAX_LEVELS];
};
bool mf_miptree_layout(struct mf_miptree *mt, uint32_t width, uint32_t height, enum mf_format fmt, uint32_t levels);
/* Surface of one level of a mip chain in 'bo' at 'base' (the chain's offset 0); for level 0
 * the surface also carries the level count, so a texture binding of it samples the chain. */
void mf_surface_init_miptree_level(struct mf_surface *s, struct mf_bo *bo, uint32_t base,
                                   const struct mf_miptree *mt, uint32_t level, enum mf_format fmt);

/* Lay out a single-level UIF texture in 'bo' (allocated by the caller with
 * mf_surface_uif_size / mf_surface_uif_size_fmt bytes). */
uint32_t mf_surface_uif_size(uint32_t width, uint32_t height);
uint32_t mf_surface_uif_size_fmt(uint32_t width, uint32_t height, enum mf_format fmt);
void mf_surface_init_uif(struct mf_surface *s, struct mf_bo *bo, uint32_t offset,
                         uint32_t width, uint32_t height, enum mf_format fmt);
void mf_surface_init_raster(struct mf_surface *s, struct mf_bo *bo, uint32_t offset,
                            uint32_t width, uint32_t height, uint32_t stride, enum mf_format fmt);

/* TFU: convert a raster surface into a UIF surface (what IOSurface-backed
 * textures need before the TMU can sample them). */
bool mf_tfu_raster_to_uif(struct mf_device *dev, const struct mf_surface *src,
                          const struct mf_surface *dst, struct mf_submit_tfu *out);

/* ------------------------------------------------------------------------ */
/* Render pass encoder                                                      */
/* ------------------------------------------------------------------------ */

struct mf_cl {
   struct mf_job *job;
   struct mf_bo *bo;
   uint8_t *base, *next;
   uint32_t size;                 /* usable size (excludes CLE read-ahead pad) */
};

enum mf_load_action { MF_LOAD_DONT_CARE, MF_LOAD_LOAD, MF_LOAD_CLEAR };

#define MF_MAX_RTS 4
/* One colour target of a general render pass. */
struct mf_rt_target {
   struct mf_surface surf;        /* surf.bo == NULL: no target in this slot */
   enum mf_load_action load;
   bool store;
   float clear[4];
   /* 4x multisampled passes (mf_job_begin_targets samples 4): 'surf' holds the samples, as V3D
    * lays them out (v3d_nir_lower_txf_ms.c): an image twice as wide and as tall, sample s of
    * pixel (x, y) at (2x + (s & 1), 2y + (s >> 1)) - surf.width / height are the pixels', the
    * stride the 2x-wide rows'. With resolve.bo the tile buffer is also stored averaged (the
    * TLB's 4x decimation, a box filter of the four samples) into 'resolve' (pixel size) */
   struct mf_surface resolve;
   /* layered passes (mf_job_begin_targets_layers): bytes from one layer of 'surf' to the next */
   uint32_t layer_stride;
};

struct mf_rect { int x0, y0, x1, y1; };

struct mf_zs_target {
   struct mf_surface surf;
   uint32_t layer_stride;
   bool load, store;
};

struct mf_job {
   /* Half-open pixel extent of contiguous loaded tiles stored by the RCL.
    * Empty when callers cannot assume preservation outside a rectangle. */
   struct mf_rect store_bounds;
   struct mf_device *dev;
   struct mf_cl bcl, rcl, indirect;
   struct mf_bo *bcl_bo, *rcl_bo, *indirect_bo, *tile_alloc, *tile_state;
   struct mf_bo *bos[MF_MAX_JOB_BOS];
   uint32_t bo_count;

   struct mf_surface color;       /* RT0 */
   struct mf_surface color1;      /* optional RT1 (when has_color1) */
   bool has_color;                /* false for depth-only passes */
   bool has_color1;
   /* onepass: RT1 is written by the job's last draw only. It is never loaded, and stored only with
    * color1_store - then every tile the job renders must get that draw. */
   bool color1_out, color1_store;
   /* mf_job_copy: a surface of RT0's format that receives every tile RT0 stores */
   struct mf_surface copy;
   bool has_copy, copy_only;   /* copy_only: RT0 itself is only read */
   uint32_t draws_at;             /* where the draws begin in the binning list */
   /* Depth (or packed D24S8) and optional separate stencil. */
   struct mf_zs_target zs[2];
   bool has_zs;
   enum mf_format zs_format;
   float clear_depth;
   uint8_t clear_stencil;
   enum mf_load_action load;
   float clear_color[4];
   uint32_t width, height;
   uint32_t tile_w, tile_h, draw_tiles_x, draw_tiles_y;
   uint32_t draw_count;
   bool failed;
   bool pooled;                   /* per-job BOs belong to a struct mf_job_pool */
   /* union of the draws' clip windows; with 'render_bbox_only' the RCL only
    * covers supertiles touching it (the rest of the target is not loaded or
    * stored, so it keeps its memory contents - right for MF_LOAD_LOAD) */
   bool render_bbox_only;
   /* set by mf_job_end (perf): bytes of CPU-mapped BOs the submit cache-syncs, and skips */
   uint64_t perf_sync_bytes, perf_skip_bytes;
   /* SUPERTILE_COORDINATES packets emitted vs the complete grid, all layers. */
   uint32_t perf_st_emit, perf_st_grid;
   uint32_t bb_x0, bb_y0, bb_x1, bb_y1;
   /* tilecover: with 'tile_cover', mf_job_cover reports each draw's rectangles, and mf_job_end
    * leaves out the supertiles no draw touches and does not load the ones a draw overwrites entirely.
    * One bit per supertile, row by row. Used only when every draw was reported. */
   bool tile_cover;
   uint32_t cover_draws;
   uint32_t cover_touch[8], cover_full[8];
   /* general pass (mf_job_begin_targets): up to MF_MAX_RTS targets of any
    * supported format, each with its own load/store/clear */
   bool general;
   uint32_t nrt;                  /* slots 0..nrt-1 (some may be empty) */
   struct mf_rt_target rt[MF_MAX_RTS];
   /* 4x multisampled tile buffer (general passes): rasterises the four standard sample
    * positions (Metal's: (0.375, 0.125), (0.875, 0.375), (0.125, 0.625), (0.625, 0.875)), keeps
    * every sample of every target and of depth/stencil; loads and stores move all samples
    * (struct mf_rt_target), a depth/stencil surface is 2x as wide and tall as the pass */
   bool counting;                 /* the last draw had an occlusion counter */
   bool counted;                  /* Some draw had one. Each tile then ends by turning it off: the renderer
                                   * keeps the address, and later jobs would write to it after it is freed. */
   bool msaa;
   /* layered pass: 'layers' layers rendered from per-layer tile lists (the binner sorts
    * primitives by their geometry shader's layer); each target's layer k at k * layer_stride,
    * depth/stencil's at k * zs[i].layer_stride. 0 or 1: one layer. */
   uint32_t layers;
};

/* General render pass: colour targets 'rts[0..nrt-1]' (empty slots allowed)
 * of 'width' x 'height', 'samples' (1 or 4) per pixel. Depth/stencil via mf_job_set_zs. */
bool mf_job_begin_targets(struct mf_device *dev, struct mf_job *job, struct mf_job_pool *pool,
                          const struct mf_rt_target *rts, uint32_t nrt, uint32_t width, uint32_t height,
                          uint32_t samples);
/* Same, 'layers' layers (1 .. MF_MAX_LAYERS; single-sampled): tile lists and tile state for
 * each, every target's layer k at k * its layer_stride (mf_job.zs[i].layer_stride for depth/stencil) */
#define MF_MAX_LAYERS 256
bool mf_job_begin_targets_layers(struct mf_device *dev, struct mf_job *job, struct mf_job_pool *pool,
                                 const struct mf_rt_target *rts, uint32_t nrt, uint32_t width, uint32_t height,
                                 uint32_t samples, uint32_t layers);

bool mf_job_begin(struct mf_device *dev, struct mf_job *job, const struct mf_surface *color,
                  enum mf_load_action load, const float clear_color[4]);
/* After the last draw: store RT0 to 'copy' too, which has the same format and size. 'copy' receives the
 * tiles the draws touch and those in 'rects'. False: not possible for this job, nothing has changed. */
bool mf_job_copy(struct mf_job *job, const struct mf_surface *copy, const struct mf_rect *rects, uint32_t n);
/* The same for a job without draws that loads RT0. It leaves RT0 as it is and writes only the copy. */
bool mf_job_copy_only(struct mf_job *job, const struct mf_surface *copy, const struct mf_rect *rects, uint32_t n);
/* Runs the draws of 'part' after those of 'job', which renders to the same surface. 'part' is a general job that
 * loads and stores its only target. It must not be ended or submitted itself, and its memory must stay until 'job'
 * is done. Its store_bounds receive what its draws can change. False: not possible, nothing has changed. */
bool mf_job_call(struct mf_job *job, struct mf_job *part);
/* What a job's submission tells the owner of a part: 0 not submitted yet, a queue number, or one of these. */
#define MF_PART_DONE 1ull
#define MF_PART_FAILED UINT64_MAX
/* pixel rectangles (x1, y1 exclusive) of the draw just encoded. 'touch' holds every pixel the draw can
 * write; each 'full' rectangle is written completely, with every channel, whatever was there before. */
/* Whether the draws so far can have changed a pixel of 'r' (a supertile around it, or true when unknown) */
bool mf_job_touches(const struct mf_job *job, const struct mf_rect *r);
void mf_job_cover(struct mf_job *job, const struct mf_rect *touch, uint32_t ntouch,
                  const struct mf_rect *full, uint32_t nfull);
/* pixels of the target the job will load or store, as encoded so far */
uint64_t mf_job_render_px(const struct mf_job *job);
/* Attach depth and stencil after mf_job_begin* and before mf_job_end.
 * Targets are depth (or packed depth/stencil), then separate stencil.
 * Transient aspects have no backing, load or store. */
void mf_job_set_zs_targets(struct mf_job *job, const struct mf_zs_target targets[2],
                           enum mf_format depth_format, float clear_depth, uint8_t clear_stencil);
void mf_job_set_zs(struct mf_job *job, const struct mf_surface *zs, enum mf_format zs_format,
                   enum mf_load_action zs_load, bool zs_store,
                   float clear_depth, uint8_t clear_stencil);

/* Reusable per-job BOs (CLs, tile alloc/state), for clients that submit many
 * jobs: allocated on first use, grown when a larger target needs it, and freed
 * by mf_job_pool_finish. A pooled job must be finished (submitted and waited
 * for) before the pool is used for the next one. */
struct mf_job_pool {
   struct mf_bo *bcl, *rcl, *indirect, *tile_alloc, *tile_state;
   uint32_t tiles;                /* tile count the tile BOs are sized for */
   uint32_t bcl_size, indirect_size;   /* control-list sizes (0 = 64 KiB / 256 KiB) */
};
bool mf_job_begin_pooled(struct mf_device *dev, struct mf_job *job, struct mf_job_pool *pool,
                         const struct mf_surface *color, enum mf_load_action load,
                         const float clear_color[4]);
bool mf_job_begin_pooled_mrt(struct mf_device *dev, struct mf_job *job, struct mf_job_pool *pool,
                             const struct mf_surface *color0, const struct mf_surface *color1,
                             enum mf_load_action load, const float clear_color[4]);
/* Depth-only pass (no color target; e.g. shadow map). */
bool mf_job_begin_depth_only(struct mf_device *dev, struct mf_job *job, struct mf_job_pool *pool,
                             const struct mf_surface *zs, enum mf_load_action zs_load,
                             bool zs_store, float clear_depth, uint8_t clear_stencil);
void mf_job_pool_finish(struct mf_device *dev, struct mf_job_pool *pool);
/* Room left in the job's control lists, to decide when to split a batch. */
bool mf_job_has_room(const struct mf_job *job, uint32_t bcl_bytes, uint32_t indirect_bytes);

struct mf_vertex_buffer {
   struct mf_bo *bo;
   uint32_t offset;
   uint32_t stride;
};

struct mf_texture_binding {
   const struct mf_surface *surface; /* must be UIF */
   bool linear_filter;
   bool clamp_to_edge;
   /* explicit sampler state (application samplers) instead of the two flags */
   bool sampler_explicit;
   uint8_t min_linear, mag_linear;
   uint8_t wrap_s, wrap_t;           /* V3D_WRAP_MODE_* */
   uint8_t border;                   /* V3D_BORDER_COLOR_* */
   /* explicit channel swizzle (V3D swizzle values: 0 zero, 1 one, 2..5 R..A) */
   bool swizzle_explicit;
   uint8_t swizzle[4];
   /* with sampler_explicit: MTLSamplerMipFilter (0 not mipmapped: level 0 only, 1 nearest, 2 linear) */
   uint8_t mip_filter;
   /* with sampler_explicit: LOD clamps in u4.8 (min <= max) and maxAnisotropy (0, 1: none) */
   uint16_t min_lod, max_lod;
   uint8_t max_aniso;
};
#define MF_MAX_DRAW_TEXTURES 24

struct mf_draw {
   const struct mf_render_pipeline *pipeline;
   struct mf_vertex_buffer vb;    /* all attributes interleaved in one buffer */
   uint32_t attr_offsets[16];
   uint32_t first_vertex, vertex_count;
   /* Metal buffer index -> buffer for constant ('UBO') loads. index 0 is free. */
   struct mf_bo *ubo_bo[8];
   uint32_t ubo_offset[8];
   struct mf_texture_binding textures[MF_MAX_DRAW_TEXTURES];
   uint32_t num_textures;
   /* viewport in framebuffer pixels (Metal convention: origin top-left) */
   float vp_x, vp_y, vp_w, vp_h;
   /* optional scissor in pixels [x0,x1) x [y0,y1), intersected with the viewport */
   bool has_scissor;
   uint32_t sc_x0, sc_y0, sc_x1, sc_y1;
   /* with a blending pipeline: explicit factors/modes (V3D_BLEND_FACTOR_* /
    * V3D_BLEND_MODE_*) instead of premultiplied source-over */
   bool blend_custom;
   uint8_t blend_src_rgb, blend_dst_rgb, blend_mode_rgb, blend_src_a, blend_dst_a, blend_mode_a;
   /* render target 0 channels NOT written (bit 0 = shader .r ... bit 3 = .a) */
   uint8_t write_disable;
   /* --- Wave 7A: General 3D raster / depth / stencil / indexed / instanced ---
    * Every field below defaults to 0 == exact legacy 2D compositor behavior. */
   bool depth_enable;             /* false: ALWAYS, no depth write */
   bool depth_write;
   uint8_t depth_func;            /* enum mf_compare_func */
   bool depth_clamp;
   bool depth_bias_enable;
   float depth_bias_factor, depth_bias_units;
   float depth_bias_limit;        /* DEPTH_OFFSET Limit (Vulkan depthBiasClamp: 0 = none) */
   /* depth bounds test (V3D 7.1 CFG_BITS Depth Bounds Test Enable + DEPTH_BOUNDS_TEST_LIMITS, as
    * v3dv's VK depthBounds): the depth stored in the tile buffer must be in [min, max] */
   bool depth_bounds_enable;
   float depth_bounds_min, depth_bounds_max;
   float vp_zmin, vp_zmax;        /* both 0 -> [0.0, 1.0] */
   bool stencil_enable;
   bool stencil_two_sided;
   struct mf_stencil_face stencil_front, stencil_back;
   uint8_t cull_mode;             /* enum mf_cull_mode (0 = NONE) */
   bool front_ccw;                /* false = CW (Metal default), true = CCW */
   uint8_t prim_type;             /* enum mf_prim_type (0 = TRIANGLES) */
   float point_size, line_width;  /* <= 0 -> 1.0 */
   /* indexed draw: when index_bo != NULL, first_vertex = firstIndex, vertex_count = indexCount */
   struct mf_bo *index_bo;
   uint32_t index_offset;         /* byte offset of index buffer start in index_bo */
   uint32_t index_buffer_size;    /* 0 -> index_bo->size - index_offset */
   uint8_t index_type;            /* enum mf_index_type (0 = U16, 1 = U32, 2 = U8) */
   bool primitive_restart;        /* all-ones index restarts the strip (Metal: always on for strips) */
   bool provoking_first;          /* [[flat]] values come from the first vertex (Metal) instead of the last */
   int32_t base_vertex;
   uint32_t instance_count;       /* 0 or 1 -> single instance; > 1 -> instanced */
   uint32_t first_instance;
   /* optional multi-VB / typed attributes / instanced divisors (0 = vb[0], FLOAT, divisor 0) */
   struct mf_vertex_buffer extra_vbs[4]; /* vb slots 1..4 */
   uint8_t attr_vb[16];           /* 0 = draw->vb, 1..4 = extra_vbs[slot-1] */
   uint8_t attr_type[16];         /* enum mf_attr_type (0 = FLOAT) */
   uint32_t attr_divisor[16];     /* 0 = per-vertex, >0 = per-instance divisor */
   /* --- general passes ---
    * rt: per target blend / write mask (job->nrt entries; NULL = legacy RT0 state)
    * ubos: NIR UBO index n -> buffer (replaces ubo_bo[] when ubo_count > 0)
    * blend_color: constant colour for the CONSTANT_* blend factors */
   const struct mf_draw_rt *rt;
   struct mf_bo *const *ubos;
   const uint32_t *ubo_offsets;
   uint32_t ubo_count;
   bool has_blend_color;
   float blend_color[4];
   /* buffers the shaders reach by address (argument buffers): in the job's BO list only */
   struct mf_bo *const *used;
   uint32_t used_count;
   /* occlusion query: the GPU adds the samples that pass to this 32-bit counter (NULL: not counted) */
   struct mf_bo *counter_bo;
   uint32_t counter_offset;
};

/* General pipeline for mf_job_begin_targets passes: 'nrt' colour targets of
 * the given formats (FS output n -> target n; framebuffer fetch reads them).
 * Blending and write masks are per-draw state (struct mf_draw_rt). */
bool mf_pipeline_compile_targets(struct mf_device *dev, struct nir_shader *vs, struct nir_shader *fs,
                                 uint32_t num_vattrs, const uint8_t *vattr_components,
                                 const enum mf_format *rt_formats, uint32_t nrt, uint32_t tex_32bit_mask,
                                 struct mf_render_pipeline *out, FILE *log);
/* The same in steps, for variants that differ only in their fragment stage:
 * compile the FS (consumes fs), then either compile the vertex stage against
 * it (consumes vs) or borrow the coordinate/vertex shaders of an earlier
 * variant whose FS reads the same varyings. The lender must outlive the
 * borrower. On failure the pipeline is destroyed. */
bool mf_pipeline_compile_fs_targets(struct mf_device *dev, struct nir_shader *fs,
                                    uint32_t num_vattrs, const uint8_t *vattr_components,
                                    const enum mf_format *rt_formats, uint32_t nrt, uint32_t tex_32bit_mask,
                                    struct mf_render_pipeline *out, FILE *log);
bool mf_pipeline_compile_vs_stage(struct mf_device *dev, struct nir_shader *vs, struct mf_render_pipeline *out,
                                  FILE *log);
/* The vertex stage in two parts, so the coordinate shader (which does not
 * depend on the FS) can be compiled on another thread while the FS compiles:
 * mf_vs_prepare() a VS, compile a clone of it with mf_pipeline_compile_cs()
 * (consumed; any time), and once the FS is compiled into 'out' compile the
 * render VS with mf_pipeline_compile_vs_with_cs() (consumes vs, takes over
 * cs, finishes the pipeline; on failure the pipeline is destroyed). The
 * result is the same as mf_pipeline_compile_vs_stage(). */
void mf_vs_prepare(struct nir_shader *vs);
bool mf_pipeline_compile_cs(struct mf_device *dev, struct nir_shader *vs_bin, struct mf_shader *cs, FILE *log);
bool mf_pipeline_compile_vs_with_cs(struct mf_device *dev, struct nir_shader *vs, struct mf_shader *cs,
                                    struct mf_render_pipeline *out, FILE *log);
void mf_shader_destroy(struct mf_device *dev, struct mf_shader *sh);
/* The render VS can also be compiled alongside the FS: the FS input slots
 * (what the VS key needs) are worked out from the prepared FS before its
 * compile starts and handed to inputs_cb on the compiling thread. Compile a
 * prepared VS against them with mf_vs_compile_for_inputs() (consumes vs),
 * and once the FS is compiled, if mf_pipeline_fs_inputs_equal(), install it
 * with the coordinate shader by mf_pipeline_finish_vertex() (takes over cs
 * and vs, finishes the pipeline; on failure the pipeline is destroyed);
 * otherwise compile the VS with mf_pipeline_compile_vs_with_cs(). */
struct mf_fs_inputs {
   bool valid;
   uint32_t n;
   uint8_t slots[64]; /* v3d_varying_slot.slot_and_component, V3D_MAX_FS_INPUTS */
};
typedef void (*mf_fs_inputs_cb)(void *ctx, const struct mf_fs_inputs *in);
/* Multisampling state of a fragment stage (NULL: single-sampled, no alpha to one): msaa:
 * compiled for 4x passes (struct mf_job.msaa), with alpha to coverage (alpha of output 0 ANDs
 * the coverage mask); alpha to one (output 0's alpha written as 1, the other outputs' kept)
 * applies to both. */
struct mf_fs_ms {
   bool msaa;
   bool alpha_to_coverage, alpha_to_one;
   /* the FS rasterises points: [[point_coord]] comes from V3D's implicit point varyings
    * (v3d_fs_key.is_points) */
   bool points;
   uint8_t clip_distances;
};
bool mf_pipeline_compile_fs_targets_cb(struct mf_device *dev, struct nir_shader *fs,
                                       uint32_t num_vattrs, const uint8_t *vattr_components,
                                       const enum mf_format *rt_formats, uint32_t nrt, uint32_t tex_32bit_mask,
                                       const struct mf_fs_ms *ms, mf_fs_inputs_cb inputs_cb, void *cb_ctx,
                                       struct mf_render_pipeline *out, FILE *log);
bool mf_vs_compile_for_inputs(struct mf_device *dev, struct nir_shader *vs, const struct mf_fs_inputs *in,
                              struct mf_shader *vs_out, FILE *log);
bool mf_pipeline_fs_inputs_equal(const struct mf_render_pipeline *fs_only, const struct mf_fs_inputs *in);
bool mf_pipeline_finish_vertex(struct mf_device *dev, struct mf_shader *cs, struct mf_shader *vs,
                               struct mf_render_pipeline *out, FILE *log);
bool mf_pipeline_vs_compatible(const struct mf_render_pipeline *lender, const struct mf_render_pipeline *fs_only);
bool mf_pipeline_borrow_vs(struct mf_device *dev, struct mf_render_pipeline *out,
                           const struct mf_render_pipeline *lender, FILE *log);

/* Per render target state of a draw in a general pass. */
struct mf_draw_rt {
   bool blend;
   uint8_t src_rgb, dst_rgb, mode_rgb, src_a, dst_a, mode_a;   /* V3D_BLEND_FACTOR_* / _MODE_* */
   uint8_t write_mask;            /* bit 0 = r ... bit 3 = a (written channels) */
};

bool mf_job_draw(struct mf_job *job, const struct mf_draw *draw);
/* Number of BOs mf_job_draw(job, draw) would add to the job's list (at most
 * MF_MAX_JOB_BOS per job): the shader code, the constant buffers and textures
 * the shaders' uniform streams reference, spill memory, vertex and index
 * buffers that are not in the list yet. */
uint32_t mf_job_draw_new_bos(const struct mf_job *job, const struct mf_draw *draw);

/* Finish BCL + RCL and fill the submit descriptor (does not submit). */
bool mf_job_end(struct mf_job *job, struct mf_submit_cl *submit);
/* Free the per-job BOs. */
void mf_job_destroy(struct mf_job *job);

/* ------------------------------------------------------------------------ */
/* Compute shader dispatch (V3D 7.1 CSD)                                    */
/* ------------------------------------------------------------------------ */

/* UBO / SSBO slots of a dispatch: NIR load_ubo / load_ssbo index n reads
 * ubo_bo[n] / ssbo_bo[n] (Metal kernels: [[buffer(n)]] = n; mfcs puts its
 * own parameter block and the raw texture memory above the Metal range). */
#define MF_CS_MAX_UBOS 32
#define MF_CS_MAX_SSBOS 64
#define MF_CS_MAX_TEXTURES 16
struct mf_compute_dispatch {
   const struct mf_compute_pipeline *pipeline;
   uint32_t wg_x, wg_y, wg_z;
   uint32_t base_x, base_y, base_z;
   struct mf_bo *ubo_bo[MF_CS_MAX_UBOS];
   uint32_t ubo_offset[MF_CS_MAX_UBOS];
   uint32_t ubo_size[MF_CS_MAX_UBOS];
   struct mf_bo *ssbo_bo[MF_CS_MAX_SSBOS];
   uint32_t ssbo_offset[MF_CS_MAX_SSBOS];
   uint32_t ssbo_size[MF_CS_MAX_SSBOS];
   uint64_t ssbo_readonly_mask;   /* optional: bit i = SSBO i is read-only (skips post-sync) */
   struct mf_texture_binding textures[MF_CS_MAX_TEXTURES];
   uint32_t num_textures;
   /* this job is a slice of a larger dispatch: its whole size (0 = wg_x/y/z), and which side of the
    * application's buffers need no cache maintenance because an earlier / later slice does it */
   uint32_t all_x, all_y, all_z;
   bool not_first, not_last;
   /* as mf_draw.used; used_written: the program also stores through addresses */
   struct mf_bo *const *used;
   uint32_t used_count;
   bool used_written;
};

/* Encode uniforms/state/shared memory and submit a V3D 7.1 CSD dispatch. */
bool mf_compute_run(struct mf_device *dev, const struct mf_compute_dispatch *disp);

/* ------------------------------------------------------------------------ */
/* Debug / validation                                                       */
/* ------------------------------------------------------------------------ */

/* Decode a submitted job with Mesa's CLIF dumper (the format Broadcom's
 * simulator and Mesa's V3D_DEBUG=cl use). 'bos' lists every BO the job may
 * reference. */
void mf_clif_dump(struct mf_device *dev, const struct mf_submit_cl *submit,
                  struct mf_bo *const *bos, uint32_t bo_count, FILE *out, bool pretty);

/* Structural validation: walks the BCL, the RCL and the generic tile list
 * using the packet spec (lengths from v3d_packet.xml), checks ordering rules
 * from Mesa's emitters and returns the number of problems found. */
struct mf_cl_stats {
   uint32_t bcl_packets, rcl_packets, gtl_packets;
   uint32_t draws, supertiles, shader_records, gs_records;
   uint64_t called;   /* bit n: draw n comes from a list the binning list calls */
   uint32_t errors;
   /* the last SAMPLER_STATE a shader's TMU config P1 points at */
   uint32_t samplers;
   float sampler_min_lod, sampler_max_lod;
   bool sampler_aniso;
   uint32_t sampler_max_aniso;
   /* draws binned with CFG_BITS' depth bounds test on, and the last DEPTH_BOUNDS_TEST_LIMITS */
   uint32_t depth_bounds_draws;
   float depth_bounds_min, depth_bounds_max;
   /* addresses the generic tile lists load from and store to, in order */
   uint32_t loads, stores;
   uint32_t load_addr[8], store_addr[8];
};
uint32_t mf_validate_submit(struct mf_device *dev, const struct mf_submit_cl *submit,
                            struct mf_bo *const *bos, uint32_t bo_count,
                            struct mf_cl_stats *stats, FILE *log);

/* ------------------------------------------------------------------------ */
/* Lightweight per-frame phase timing counters (WindowServer / diagnostics) */
/* ------------------------------------------------------------------------ */

struct mf_perf_counters {
   uint64_t air_ns, variant_ns, compiler_ns, cache_ns, acquire_ns;
   uint32_t mem_hits, disk_hits, builds, stored, disk_attempts;
   uint32_t direct, staged, fresh, full, fused;
   uint32_t first_slot, same_source, other_slot, lost, remapped;
   uint64_t csd_ns;
   uint32_t csd_count;
   uint64_t csd_top_ns;
   char csd_top_name[64];

   uint64_t shadow_tfu_ns;
   uint32_t shadow_hits;
   uint32_t shadow_misses;

   uint64_t mfrp_ns;
   uint32_t mfrp_passes;
   uint32_t queued_passes, queued_surfaces, queued_behind;
   /* General jobs: peak encoded bytes per list, reason for extra jobs, and actual RCL coverage. */
   uint32_t rp_bcl_peak, rp_indirect_peak, rp_rcl_peak;
   uint32_t rp_cl_splits, rp_resource_splits, rp_barriers;
   uint32_t rp_st_emit, rp_st_grid, rp_st_full;

   uint64_t mfws_ns;
   uint32_t mfws_flushes;

   uint64_t sync_ns;
   uint64_t sync_bytes;
   uint64_t sync_skipped_bytes;
   uint32_t sync_calls;
   uint32_t sync_skipped;

   /* kernel calls (mfv3d_iokit.c), wall time in the call; gpu_us as the kernel reports it
    * (synchronous v1 submits only). The synchronous CL path of the v2 uAPI is also counted
    * in k_cl_submit and k_wait. */
   uint64_t k_cl_submit_ns;   uint32_t k_cl_submits;   /* SUBMIT_CL2 (asynchronous) */
   uint64_t k_wait_ns;        uint32_t k_waits;        /* WAIT_SEQNO (blocked until a job retired) */
   uint64_t k_cl_sync_ns, k_cl_sync_gpu_us; uint32_t k_cl_syncs;   /* submit_cl(): submit + wait */
   uint64_t k_tfu_ns, k_tfu_gpu_us;         uint32_t k_tfus;       /* SUBMIT_TFU (synchronous) */
   uint64_t k_csd_ns, k_csd_gpu_us;         uint32_t k_csds;       /* SUBMIT_CSD (synchronous) */
   uint32_t k_busy;                                     /* SUBMIT_CL2 queue full: waited, resubmitted */
   uint64_t job_lat_ns;       uint32_t job_lats;       /* mfws job: SUBMIT_CL2 -> seen retired */

   /* mfws_flush(): every call, the calls that had GPU work to submit or wait for, and the
    * callers (return address) that spent the most time in it */
   uint32_t flush_calls, flush_work;
   uint64_t flush_ns;
   struct { uintptr_t ra; uint32_t n; uint64_t ns; } flush_top[6];

   /* mfws render jobs: target and rendered (supertile bbox) pixels, by load action */
   uint32_t jobs, jobs_load, jobs_clear;
   uint64_t jobs_target_px, jobs_render_px;
};

void mf_perf_record_job(uint64_t target_px, uint64_t render_px, int load_action);

/* Frame trace (measurement runs only, see mfcs.c perf_frames_log): while tracing is on, the
 * recorders append one short event each, and mfws waits for each render job right after
 * submitting it so that the wait is the job's GPU time. */
bool mf_perf_tracing(void);
void mf_perf_set_tracing(bool on);
void mf_perf_trace(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
size_t mf_perf_trace_take(char *out, size_t cap);

enum mf_perf_kcall { MF_PERF_K_CL_SUBMIT, MF_PERF_K_WAIT, MF_PERF_K_CL_SYNC, MF_PERF_K_TFU, MF_PERF_K_CSD,
                     MF_PERF_K_BUSY };
void mf_perf_record_kcall(enum mf_perf_kcall kind, uint64_t ns, uint64_t gpu_us);
void mf_perf_record_job_latency(uint64_t ns);
void mf_perf_record_flush(uintptr_t caller, uint64_t ns, bool had_work);

uint64_t mf_perf_now_ns(void);
void mf_perf_record_setup(uint64_t air_ns, uint64_t variant_ns);
void mf_perf_record_compile(uint64_t compiler_ns, uint64_t total_ns, bool cached, bool disk_hit,
                            bool disk_attempt, bool stored);
void mf_perf_record_csd(uint64_t ns, const char *name);
void mf_perf_record_shadow_tfu(uint64_t ns);
void mf_perf_record_shadow_hit(void);
void mf_perf_record_shadow_miss(void);
enum mf_rp_end { MF_RP_FINAL, MF_RP_LIST, MF_RP_RESOURCE, MF_RP_BARRIER };
void mf_perf_record_mfrp(uint64_t ns, const struct mf_job *job, enum mf_rp_end reason, unsigned pending);
void mf_perf_record_mfws(uint64_t ns);
void mf_perf_record_sync(uint64_t ns, uint64_t synced_bytes, uint64_t skipped_bytes,
                         uint32_t calls, uint32_t skipped);
void mf_perf_take_reset(struct mf_perf_counters *out);

#ifdef __cplusplus
}
#endif

#endif

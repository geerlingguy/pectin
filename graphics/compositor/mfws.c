/* mfws.c - see mfws.h. */
#include "mfws.h"

#include <math.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "mfv3d.h"
#include "mfv3d_iokit.h"

#include "compiler/nir/nir.h"
#include "compiler/nir/nir_builder.h"

#define VB_SIZE (512u << 10)        /* vertex ring per batch (13k verts; keeps cache sync small) */
#define PARAM_SIZE (148u << 10)     /* per-draw texture parameters (148 draws/batch) */
#define PARAM_STRIDE 1024u
#define UPLOAD_SM_SIZE (1u << 20)   /* whole small draws or individual small inputs */
#define UPLOAD_SM_CUTOFF (256u << 10)
#define UPLOAD_LG_SIZE (10u << 20)  /* staging ring for large CPU-only textures (<= 10 MiB) */
#define BIG_CACHE_MAX (64u << 20)   /* persistent cached BO for >10 MiB CPU textures (4K wallpaper / SAT) */
#define MAX_UPLOADS 32
#define VERTEX_STRIDE 40u           /* pos2 + uv4 + colour4 floats */
#define MAX_PARTS 12                /* recorded passes per batch (mfws_call) */
#define MAX_FOREIGN 40              /* textures + target per batch (job limit is 64 BOs) */
#define MAX_PIPES 1024
#define NSUB 24                     /* submission slots: jobs the GPU may be behind before the CPU waits.
                                     * With the passes of mfcs.c they fit the kernel's job queue. */
#define NLARGE 8                    /* large upload buffers, shared by the slots */

/* ---- state ------------------------------------------------------------------ */

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static int g_env = -1;              /* PECTIN_WS_GPU */
static bool g_inited, g_dead;
/* The kernel resets the GPU after a failed job and goes on, so one failure costs one job. Several in a row turn the
 * GPU path off for a while, longer each time, until jobs work again.
 * Unlike Apple: the CPU draws meanwhile. Apple's window server only redraws the screen after a failed job. */
#define FAILURES_IN_A_ROW 4
#define FAILURE_MEMORY_NS 10000000000ull   /* working this long forgets the failures before */
#define PAUSE_MIN_NS 1000000000ull
#define PAUSE_MAX_NS 60000000000ull
static uint64_t g_failed_ns, g_pause_ns = PAUSE_MIN_NS, g_resume_ns;   /* g_resume_ns: end of the pause, 0 = not paused */
static unsigned g_failures;
static FILE *g_log;
static struct mf_iokit g_kio;
static struct mf_device g_dev;

struct pipe_slot {
   bool tried, ok;
   uint64_t key;
   struct mf_render_pipeline p;
};
static struct pipe_slot g_pipes[MAX_PIPES];

struct upload_ent {
   uint32_t second_width, second_rows;
   const void *cpu;
   const void *alpha_cpu;
   uint32_t width, height, src_pitch, alpha_src_pitch;
   int fmt;
   struct mf_bo *bo;
   uint32_t off, dst_pitch, alpha_off, alpha_dst_pitch;
};

struct batch {
   bool active;
   struct mfws_surface dst;
   struct mf_bo dst_bo;
   struct mf_surface surf;
   struct mf_bo twin_bo;                /* onepass: the BGRA copy of dst, RT1 or a second store of RT0 */
   struct mf_job job;
   struct mf_bo foreign[MAX_FOREIGN];
   uint64_t foreign_gen[MAX_FOREIGN];   /* synctrack: content generation sampled (0 = unknown/mixed) */
   uint32_t nforeign;
   uint32_t vb_used, param_used;
   uint32_t upload_sm_used, upload_lg_used;
   struct upload_ent uploads[MAX_UPLOADS];
   uint32_t nuploads;
   uint32_t draws;
   uint32_t ops;   /* perf: bit MFWS_OP_* of each kind of draw in the batch */
   char blur[80];  /* perf: the batch's first MFWS_OP_BLUR draw (taps, sym, source, area, reach) */
   uint64_t *receipts[MAX_PARTS];       /* mfws_call: who waits for the batch's queue number */
   uint32_t nparts;
   /* same picture: a hash of everything drawn (0: something is not covered), and the target's content generation
    * before the batch and after its last draw */
   uint64_t hash, gen_before, gen_after;
};
static struct batch g_batch;
/* The large target's batch while the desktop draws small pictures on the side: they are submitted first, and the
 * large one goes on afterwards instead of loading and storing its tiles again. Active only while it is set aside.
 * Its job points into g_batch, so it must move back there before it is used. */
static struct batch g_parked;
/* What the compositor last drew into a small image. QuartzCore renders its labels and icons again for every picture,
 * mostly with the same result. An identical batch is dropped while nobody else has written the image. */
static struct drawn { uint32_t handle; uint64_t hash, gen; } g_drawn[256];

struct sub_slot {
   struct mf_job_pool pool;
   struct mf_bo *blur_uif;  /* reused only after wait_slot_locked */
   struct mf_bo *compact, *vb, *params, *upload_sm, *upload_lg;
   bool upload_sm_tried;
   bool pending;
   uint64_t seqno;
   bool need_post_sync;
   struct mf_bo dst_bo;
   bool used_big_cache;
   uint32_t draws, w, h, ops, ntex;
   uint64_t submit_ns;   /* perf: when SUBMIT_CL2 returned */
   uint32_t tex_kb;      /* perf: size of the BOs the job samples (KiB) */
   uint32_t upl_kb;      /* perf: texels the CPU copied into upload buffers for it (KiB) */
   uint32_t sync_kb;     /* perf: CPU-mapped BOs it cache-syncs (KiB); by userspace or the kernel */
   bool user_sync;
};
static struct sub_slot g_slots[NSUB];
static int g_cur_slot, g_next_slot, g_last_slot;   /* of g_batch or the next batch, of the one after it, last submitted */
static int g_parked_slot = -1;
static struct { struct mf_bo *bo; int slot; } g_large[NLARGE];   /* and the slot that used it last */
static uint32_t g_large_next;

// Cache maintenance operates on whole buffer objects. Pack the beginning
// of each stream into one page owned by the submission slot. Later records
// keep their logical offsets in the full-size buffers, so previously encoded
// commands keep pointing at immutable data until the slot retires.
enum {
   COMPACT_PARAMS = 2 * 1024,
   COMPACT_UPLOAD = COMPACT_PARAMS + 4 * PARAM_STRIDE,
   COMPACT_BYTES = 16 * 1024,
   DRAW_MAX_BUFFERS = 7, // three shader programs, two sources, vertices and parameters
};

struct draw_streams {
   struct mf_bo *vertex, *params;
   uint32_t param_offset;
};

static struct draw_streams
draw_streams(uint32_t vertex_bytes, uint32_t param_bytes)
{
   const struct sub_slot *slot = &g_slots[g_cur_slot];
   const bool vertices = g_batch.vb_used + vertex_bytes <= COMPACT_PARAMS;
   const bool params = g_batch.param_used + param_bytes <= COMPACT_UPLOAD - COMPACT_PARAMS;
   return (struct draw_streams){
      .vertex = vertices ? slot->compact : slot->vb,
      .params = params ? slot->compact : slot->params,
      .param_offset = g_batch.param_used + (params ? COMPACT_PARAMS : 0),
   };
}

/* The bytes from the start of the shared page that the batch can have written. A stream that moved to its
 * own buffer may count too much here, never too little. */
static uint32_t
compact_used(void)
{
   if (g_batch.upload_sm_used)
      return MIN2(COMPACT_UPLOAD + g_batch.upload_sm_used, COMPACT_BYTES);
   if (g_batch.param_used)
      return MIN2(COMPACT_PARAMS + g_batch.param_used, COMPACT_UPLOAD);
   return MIN2(g_batch.vb_used, COMPACT_PARAMS);
}

// Switching from a shared page to dedicated storage can add up to two
// handles. Count those only near the submission limit.
static bool
draw_fits(uint32_t vertex_bytes, uint32_t param_bytes)
{
   const struct mf_job *job = &g_batch.job;
   if (job->bo_count + DRAW_MAX_BUFFERS <= MF_MAX_JOB_BOS) return true;
   const struct draw_streams streams = draw_streams(vertex_bytes, param_bytes);
   bool vertex = true, params = streams.params != streams.vertex;
   for (unsigned i = 0; i < job->bo_count; ++i) {
      if (job->bos[i] == streams.vertex) vertex = false;
      if (job->bos[i] == streams.params) params = false;
   }
   return job->bo_count + 5 + vertex + params <= MF_MAX_JOB_BOS;
}

static struct {
   struct mf_bo *bo;
   uint32_t cap;
   struct upload_ent snapshot;
   bool used_in_batch;
} g_big_cache;

static uint32_t g_decline_logged;

static struct {
   uint64_t draws, declined, batches, failures, tris;
   uint64_t submit_us, sub_us, wait_us, fused_encs, hw_clears;
} g_stats;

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

/* for the stand-in glue (statistics) */
void mfws_log(const char *fmt, ...);
void
mfws_log(const char *fmt, ...)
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

static uint64_t
now_us(void)
{
   struct timespec ts;
   clock_gettime(CLOCK_MONOTONIC, &ts);
   return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

int
mfws_enabled(void)
{
   if (g_env < 0) {
      const char *e = getenv("PECTIN_WS_GPU");
      g_env = (e && e[0] == '0') ? 0 : 1;
   }
   if (!g_env)
      return 0;
   const uint64_t resume = __atomic_load_n(&g_resume_ns, __ATOMIC_ACQUIRE);
   if (resume && mf_perf_now_ns() >= resume) {
      pthread_mutex_lock(&g_lock);
      if (g_resume_ns && mf_perf_now_ns() >= g_resume_ns) {
         g_failed_ns = g_resume_ns;
         __atomic_store_n(&g_resume_ns, 0, __ATOMIC_RELEASE);
         g_dead = false;
         logf_("mfws: GPU path on again");
      }
      pthread_mutex_unlock(&g_lock);
   }
   return !g_dead;
}

static bool
init_slots(void)
{
   for (int i = 0; i < NSUB; i++) {
      g_slots[i].compact = mf_bo_create(&g_dev, COMPACT_BYTES, "draw_streams");
      g_slots[i].vb = mf_bo_create(&g_dev, VB_SIZE, "mfws_vb");
      g_slots[i].params = mf_bo_create(&g_dev, PARAM_SIZE, "mfws_params");
      if (!g_slots[i].compact || !g_slots[i].vb || !g_slots[i].params)
         return false;
   }
   g_cur_slot = 0;
   g_next_slot = 1;
   return true;
}

static bool
init_locked(uint32_t conn)
{
   if (g_inited)
      return !g_dead;
   g_inited = true;
   g_log = fopen("/private/tmp/mfws.log", "a");
   logf_("mfws: init (conn 0x%x)", conn);
   if (!mf_iokit_attach(&g_kio, conn, g_log) || !mf_device_init(&g_dev, &mf_iokit_ops, &g_kio)) {
      logf_("mfws: device init failed - GPU path off");
      g_dead = true;
      return false;
   }
   logf_("mfws: disk cache %s", mf_device_use_user_cache(&g_dev) ? "enabled" : "unavailable");
   if (!init_slots()) {
      logf_("mfws: BO allocation failed - GPU path off");
      g_dead = true;
      return false;
   }
   logf_("mfws: ready, V3D %u.%u, %u QPUs, uAPI %s", g_kio.info.ver / 10, g_kio.info.ver % 10,
         g_kio.info.total_qpus, g_kio.has_v2 ? "v2-async" : "v1-sync");
   return true;
}

/* Tests: use any libmfv3d backend instead of attaching to a connection. */
int mfws_init_backend(const struct mf_backend_ops *ops, void *backend, const char *log_path, const char *cache_dir);
int
mfws_init_backend(const struct mf_backend_ops *ops, void *backend, const char *log_path, const char *cache_dir)
{
   pthread_mutex_lock(&g_lock);
   g_inited = true;
   g_env = 1;
   g_log = log_path ? fopen(log_path, "w") : NULL;
   bool ok = mf_device_init(&g_dev, ops, backend);
   if (ok && cache_dir)
      ok = mf_device_set_shader_cache_dir(&g_dev, cache_dir);
   if (ok)
      ok = init_slots();
   g_dead = !ok;
   pthread_mutex_unlock(&g_lock);
   return ok;
}

/* Runtime switches: whole words in /private/tmp/pectin_off (the file the plug-in's own switches
 * use), read again at most every half second. Each word turns one optimization off:
 *   tilecover  a pass that loads its target loads and stores its draws' whole bounding box again
 *   videofilter  a film's texels each read their own luma and chroma again
 *   onepass    the display's BGRA copy is made by a second job again
 *   tilecopy   that second job draws the copy with a shader again
 *   clearfold  a clear-only job is submitted on its own again instead of becoming the next pass's clear
 *   synctrack  a CPU-written texture is cache-synced for every job that samples it again */
static bool
mfws_off(const char *word)
{
   if (!PECTIN_GRAPHICS_DIAGNOSTICS) return false;
   static char s_buf[256];
   static uint64_t s_next;
   const uint64_t now = mf_perf_now_ns();
   if (now >= s_next) {
      s_next = now + 500000000ull;
      char b[256];
      memset(b, 0, sizeof(b));
      FILE *f = fopen("/private/tmp/pectin_off", "r");
      if (f) {
         size_t n = fread(b, 1, sizeof(b) - 1, f);
         b[n] = 0;
         fclose(f);
      }
      memcpy(s_buf, b, sizeof(s_buf));
   }
   const size_t wl = strlen(word);
   for (const char *q = s_buf; (q = strstr(q, word)) != NULL; q += wl) {
      const bool lb = q == s_buf || q[-1] == ' ' || q[-1] == ',' || q[-1] == '\n' || q[-1] == '\t';
      const char e = q[wl];
      if (lb && (e == 0 || e == ' ' || e == ',' || e == '\n' || e == '\t' || e == '\r'))
         return true;
   }
   return false;
}

static void
parts_submitted(struct batch *b, uint64_t receipt)
{
   for (uint32_t i = 0; i < b->nparts; i++)
      __atomic_store_n(b->receipts[i], receipt, __ATOMIC_RELEASE);
   b->nparts = 0;
}

static void drop_held_clear(void);

static void
go_dead(const char *why)
{
   memset(g_drawn, 0, sizeof(g_drawn));   /* a lost job has not drawn its picture */
   /* The owners free the memory of their parts now, so the batch cannot run any more. */
   if (g_batch.nparts) {
      parts_submitted(&g_batch, MF_PART_FAILED);
      g_batch.active = false;
   }
   if (g_parked.nparts) {
      parts_submitted(&g_parked, MF_PART_FAILED);
      g_parked.active = false;
      g_parked_slot = -1;
   }
   g_stats.failures++;
   const uint64_t now = mf_perf_now_ns();
   if (now - g_failed_ns > FAILURE_MEMORY_NS) {
      g_failures = 0;
      g_pause_ns = PAUSE_MIN_NS;
   }
   g_failed_ns = now;
   if (++g_failures < FAILURES_IN_A_ROW) {
      logf_("mfws: %s (failure #%llu, continuing after GPU reset)", why,
            (unsigned long long)g_stats.failures);
      return;
   }
   /* The first failure after the pause starts the next one. */
   g_failures = FAILURES_IN_A_ROW - 1;
   drop_held_clear();
   g_dead = true;
   __atomic_store_n(&g_resume_ns, now + g_pause_ns, __ATOMIC_RELEASE);
   logf_("mfws: %s (failure #%llu) - GPU path off for %llu s", why, (unsigned long long)g_stats.failures,
         (unsigned long long)(g_pause_ns / 1000000000ull));
   g_pause_ns = MIN2(g_pause_ns * 2, PAUSE_MAX_NS);
}

/* ---- shaders ---------------------------------------------------------------- */

/* VS: attr0 = NDC xy, attr1 = (u0 v0 u1 v1), attr2 = colour. */
static nir_shader *
build_vs(void)
{
   nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_VERTEX, mf_nir_options(&g_dev), "mfws_vs");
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
/* The next smaller mip level of a texture. */
struct level_params {
   int32_t w, h, pitch, offset; /* offset: bytes after the level that tex_params describes */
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
   float next_mix[2];         /* how much of the next mip level to take */
   float pad_sdf;
   float copy_rc[4];          /* MFWS_OP_COPY_CLAMP: inclusive clamp rect (x0, y0, x1, y1) */
   float glass_cm[12];        /* MFWS_OP_GLASS_TEX: face_cm0..2 (3x4 rows) */
   float glass_op, glass_mlc; /* MFWS_OP_GLASS_TEX: face_opacity, max_luma_complement */
   int32_t glass_cm_ok, pad_gcm;
   float ycc[2][12];          /* MFWS_FMT_YCC422* / YCC_2P: per texture 3x4 map (Y', Cb, Cr, 1) -> RGB, rows R, G, B */
   float ycc2p[2][4];         /* MFWS_FMT_YCC_2P: c_width / width, c_height / height, c_width - 1, c_height - 1 */
   struct level_params next[2];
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
/* bits 61, 62: texture 0, 1 also reads its next mip level */
#define KEY_NEXT(k, s) ((unsigned)(((k) >> ((s) ? 62 : 61)) & 1u))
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

/* One texel of texture t at integer (x, y), clamped to the edge, as RGBA. base: byte offset of the image, or NULL. */
static nir_def *
fetch_at(nir_builder *b, unsigned t, unsigned fmt, nir_def *base, nir_def *x, nir_def *y, nir_def *w, nir_def *h,
         nir_def *pitch)
{
   x = nir_imin(b, nir_imax(b, x, nir_imm_int(b, 0)), nir_iadd_imm(b, w, -1));
   y = nir_imin(b, nir_imax(b, y, nir_imm_int(b, 0)), nir_iadd_imm(b, h, -1));
   nir_def *row = nir_imul(b, y, pitch);
   if (base)
      row = nir_iadd(b, row, base);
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

static nir_def *
fetch(nir_builder *b, unsigned t, unsigned fmt, nir_def *x, nir_def *y, nir_def *w, nir_def *h, nir_def *pitch)
{
   return fetch_at(b, t, fmt, NULL, x, y, w, h, pitch);
}

/* The bilinear sample around texel position (s, tt) */
static nir_def *
bilinear(nir_builder *b, unsigned t, unsigned fmt, nir_def *base, nir_def *s, nir_def *tt, nir_def *w, nir_def *h,
         nir_def *pitch)
{
   nir_def *fs0 = nir_ffloor(b, s), *ft0 = nir_ffloor(b, tt);
   nir_def *fx = nir_fsub(b, s, fs0), *fy = nir_fsub(b, tt, ft0);
   nir_def *x0 = nir_f2i32(b, fs0), *y0 = nir_f2i32(b, ft0);
   nir_def *x1 = nir_iadd_imm(b, x0, 1), *y1 = nir_iadd_imm(b, y0, 1);
   nir_def *c00 = fetch_at(b, t, fmt, base, x0, y0, w, h, pitch);
   nir_def *c10 = fetch_at(b, t, fmt, base, x1, y0, w, h, pitch);
   nir_def *c01 = fetch_at(b, t, fmt, base, x0, y1, w, h, pitch);
   nir_def *c11 = fetch_at(b, t, fmt, base, x1, y1, w, h, pitch);
   nir_def *top = nir_flrp(b, c00, c10, fx);
   nir_def *bot = nir_flrp(b, c01, c11, fx);
   return nir_flrp(b, top, bot, fy);
}

#define KEY_ONEPASS (1ull << 60) /* the whole key of the pipeline that copies RT0 to RT1 */
static bool g_ycc_texels; /* KEY_YCC_TEXELS of the shader being built (build_fs, under g_lock) */
static bool g_next[2];    /* KEY_NEXT of it */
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
   nir_def *c = bilinear(b, t, fmt, NULL, s, tt, w, h, pitch);
   if (!g_next[t])
      return c;
   /* trilinear: its texture coordinates are normalized, so they fit every level */
   nir_def *next = ubo_load(b, 4, 1, nir_imm_int(b, POFF(next) + (int)t * 16));
   nir_def *mix = ubo_load(b, 1, 1, nir_imm_int(b, POFF(next_mix) + (int)t * 4));
   nir_def *nw = nir_channel(b, next, 0), *nh = nir_channel(b, next, 1);
   nir_def *ns = nir_fadd_imm(b, nir_fmul(b, nir_channel(b, uv, 0), nir_i2f32(b, nw)), -0.5);
   nir_def *nt = nir_fadd_imm(b, nir_fmul(b, nir_channel(b, uv, 1), nir_i2f32(b, nh)), -0.5);
   return nir_flrp(b, c, bilinear(b, t, fmt, nir_channel(b, next, 3), ns, nt, nw, nh, nir_channel(b, next, 2)), mix);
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

/* A program works on the colour without its alpha. Y'CbCr has alpha 1, so nothing has to be divided by it. */
static nir_def *
color_program(nir_builder *b, uint64_t key, unsigned s, nir_def *t)
{
   const unsigned id = KEY_CPROG(key, s);
   if (!id)
      return t;
   const uint32_t prog = g_cprogs[id - 1];
   const int block = (int)PARAM_STRIDE * (s && KEY_CPROG(key, 0) ? 2 : 1);
   nir_def *c = nir_channels(b, t, 0x7), *a = nir_channel(b, t, 3);
   const bool premultiplied = !mfws_fmt_is_ycc((int)KEY_FMT(key, s));
   if (premultiplied)
      c = nir_fmul(b, c, nir_frcp(b, nir_fmax(b, a, nir_imm_float(b, 1e-4f))));
   for (int k = 0; k < MFWS_CPROG_OPS; k++)
      c = color_opcode(b, (prog >> (5 * k)) & 31u, c, block + k * 7 * 16);
   if (KEY_CCLAMP(key, s))
      c = nir_fsat(b, c);
   if (premultiplied)
      c = nir_fmul(b, c, a);
   return with_alpha(b, c, a);
}

static nir_def *
stage_input(nir_builder *b, uint64_t key, unsigned s, nir_def *uv, nir_def *dst)
{
   const unsigned in = KEY_IN(key, s);
   nir_def *one = nir_imm_float(b, 1.0f), *zero = nir_imm_float(b, 0.0f);
   if (mfws_in_textured((int)in)) {
      nir_def *t = color_program(b, key, s, sample(b, s, KEY_FMT(key, s), KEY_LIN(key, s), uv));
      nir_def *green = nir_channel(b, t, KEY_FMT(key, s) == MFWS_FMT_RG8 ? 3 : 1);
      switch (in) {
      case MFWS_IN_XRG: return nir_vec4(b, nir_channel(b, t, 0), nir_channel(b, t, 1), nir_channel(b, t, 2), one);
      case MFWS_IN_SXR: return nir_vec4(b, green, nir_channel(b, t, 0), nir_channel(b, t, 3), one);
      case MFWS_IN_SAR: return nir_vec4(b, green, nir_channel(b, t, 0), nir_channel(b, t, 3), nir_channel(b, t, 2));
      case MFWS_IN_ARA: return nir_vec4(b, nir_channel(b, t, 3), nir_channel(b, t, 2), green, nir_channel(b, t, 0));
      case MFWS_IN_ARX: return nir_vec4(b, nir_channel(b, t, 3), nir_channel(b, t, 2), green, one);
      case MFWS_IN_AAAA: return splat(b, nir_channel(b, t, 3));
      case MFWS_IN_RRRR: return splat(b, nir_channel(b, t, 0));
      case MFWS_IN_GGGG: return splat(b, green);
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
         return nir_vec4(b, r, r, r, green);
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
   nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT, mf_nir_options(&g_dev), "mfws_fs");
   if (key == KEY_ONEPASS) {
      /* RT0 as it is in the tile buffer, to RT1: the same 16-bit floats a copy job reads from memory */
      nir_variable *c = nir_variable_create(b.shader, nir_var_shader_out, glsl_vec4_type(), "copy");
      c->data.location = FRAG_RESULT_DATA1;
      nir_store_var(&b, c, tlb_dst(&b, false, true, false, false, true), 0xf);
      return b.shader;
   }
   g_ycc_texels = KEY_YCC_TEXELS(key);
   g_next[0] = KEY_NEXT(key, 0);
   g_next[1] = KEY_NEXT(key, 1);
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

/* Pipelines: open-addressed hash on the key */
static const struct mf_render_pipeline *
get_pipe(uint64_t key)
{
   uint32_t h = (uint32_t)((key * 11400714819323198485ull) >> 54);
   struct pipe_slot *s = NULL;
   for (uint32_t i = 0; i < MAX_PIPES; i++) {
      struct pipe_slot *c = &g_pipes[(h + i) & (MAX_PIPES - 1)];
      if (!c->tried || c->key == key) {
         s = c;
         break;
      }
   }
   if (!s)
      return NULL;
   if (!s->tried) {
      s->tried = true;
      s->key = key;
      static const uint8_t comps[3] = { 2, 4, 4 };
      uint64_t t0 = now_us();
      /* RT1 as RGBA16F: the shader then writes 16-bit floats, as the copy job's does; the tile buffer makes them 8 bit */
      static const enum mf_format both[2] = { MF_FORMAT_RGBA16F, MF_FORMAT_RGBA16F };
      s->ok = key == KEY_ONEPASS ? mf_pipeline_compile_targets(&g_dev, build_vs(), build_fs(key), 3, comps, both, 2, 0, &s->p, NULL)
            : KEY_XR2P(key) ? mf_pipeline_compile_xr10_2p(&g_dev, build_vs(), build_fs(key), 3, comps, &s->p, NULL)
            : KEY_XR10(key) ? mf_pipeline_compile_uint(&g_dev, build_vs(), build_fs(key), 3, comps, &s->p, NULL)
                            : mf_pipeline_compile(&g_dev, build_vs(), build_fs(key), 3, comps, false,
                                                  KEY_BLEND(key), &s->p, NULL);
      logf_("mfws: pipeline 0x%010llx %s (%llu us, fs %u QPU instructions)", (unsigned long long)key,
            s->ok ? "compiled" : "FAILED", (unsigned long long)(now_us() - t0), s->ok ? s->p.fs.qpu_count : 0);
   }
   return s->ok ? &s->p : NULL;
}

/* ---- batches ---------------------------------------------------------------- */

static inline bool
has_async_v2(void)
{
   return g_dev.ops == &mf_iokit_ops && ((struct mf_iokit *)g_dev.backend)->has_v2;
}

static void
wait_slot_locked(int idx)
{
   struct sub_slot *sl = &g_slots[idx];
   if (!sl->pending)
      return;
   sl->pending = false;
   sl->used_big_cache = false;
   struct mf_iokit *kio = (struct mf_iokit *)g_dev.backend;
   uint64_t t0 = now_us();
   bool ok = mf_iokit_wait_seqno(kio, sl->seqno);
   if (ok && sl->submit_ns)
      mf_perf_record_job_latency(mf_perf_now_ns() - sl->submit_ns);
   if (ok && sl->need_post_sync) {
      if (sl->dst_bo.no_post_sync)
         mf_perf_record_sync(0, 0, sl->dst_bo.size, 0, 1);
      else
         ok = mf_iokit_cache_sync(kio, &sl->dst_bo);
   }
   uint64_t dt = now_us() - t0;
   g_stats.submit_us += dt;
   g_stats.wait_us += dt;
   if (!ok) {
      char why[96];
      snprintf(why, sizeof(why), "WAIT_SEQNO failed (kr 0x%x, %u draws, target %ux%u)", kio->last_kr,
               sl->draws, sl->w, sl->h);
      go_dead(why);
   }
}

static void
wait_all_locked(void)
{
   /* g_cur_slot holds the oldest inflight job (if any); wait in FIFO submission order */
   for (int k = 0; k < NSUB; k++)
      wait_slot_locked((g_cur_slot + k) % NSUB);
}

/* ---- clearfold: a clear-only job becomes the clear of the next pass on its target ----
 * WindowServer clears an offscreen target, renders something else, then draws into the cleared target
 * (load). Submitted as is, the clear is a job of its own (~0.3 ms each, 3 per frame under load). Clear
 * then draws is what a pass with load action CLEAR does, so the clear is held back and the next pass
 * on the same surface begins with it. It is submitted on its own before anything else can see the
 * target: a draw that samples the BO or targets another part of it, a flush (every CPU access, compute
 * dispatch, present and texture release goes through mfws_flush), or a second held clear. */
static struct {
   bool active;
   struct mfws_surface dst;
   float color[4];
   uint64_t gen;   /* the target's content generation before the clear */
} g_pclear;

/* A clear held when the GPU path goes off must not land on what the CPU has drawn since. */
static void
drop_held_clear(void)
{
   g_pclear.active = false;
}
static bool g_pclear_submitting;

static bool submit_batch_locked(bool wait_all);
static bool same_surface(const struct mfws_surface *a, const struct mfws_surface *b);
static void synced_record_locked(void);
static bool begin_locked(const struct mfws_surface *dst, enum mf_load_action load, const float clear_rgba[4]);

static void
pclear_submit_locked(void)
{
   if (!g_pclear.active || g_dead)
      return;
   g_pclear.active = false;
   const struct mfws_surface dst = g_pclear.dst;
   float c[4];
   memcpy(c, g_pclear.color, sizeof(c));
   g_pclear_submitting = true; /* neither job below may be held back in turn */
   if (g_batch.active)
      submit_batch_locked(false);
   if (!g_dead && begin_locked(&dst, MF_LOAD_CLEAR, c))
      submit_batch_locked(false);
   g_pclear_submitting = false;
}

/* the held clear must land before a draw to 'dst' that samples tex[0..ntex) */
static void
pclear_check_draw_locked(const struct mfws_surface *dst, const struct mfws_surface *tex, int ntex)
{
   if (!g_pclear.active)
      return;
   const uint32_t h = g_pclear.dst.handle;
   bool hit = dst->handle == h && !same_surface(dst, &g_pclear.dst);
   for (int t = 0; t < ntex && !hit; t++)
      hit = tex[t].handle == h;
   if (hit)
      pclear_submit_locked();
}

static void
next_slot_locked(void)
{
   g_cur_slot = g_next_slot;
   do
      g_next_slot = (g_next_slot + 1) % NSUB;
   while (g_next_slot == g_parked_slot);
}

static struct mfws_ref
ref_of(const struct mfws_surface *s)
{
   return (struct mfws_ref){ s->handle, s->surface_id };
}

static bool
same_memory(struct mfws_ref a, struct mfws_ref b)
{
   return a.handle == b.handle || (a.surface_id && a.surface_id == b.surface_id);
}

/* Whether the recorded draws of 'b' read the buffer */
static bool
batch_reads(const struct batch *b, struct mfws_ref r)
{
   const uintptr_t home = (uintptr_t)&g_batch;
   for (uint32_t i = 0; i < b->job.bo_count; i++) {
      const uintptr_t at = (uintptr_t)b->job.bos[i];
      const struct mf_bo *bo = at - home < sizeof(g_batch) ? (const struct mf_bo *)((uintptr_t)b + (at - home))
                                                           : b->job.bos[i];
      if (bo->handle != b->dst.handle && same_memory((struct mfws_ref){ bo->handle, bo->surface_id }, r))
         return true;
   }
   return false;
}

/* The pixels of an image that a draw reads. Unknown: the whole image. */
struct read_area {
   const struct mfws_surface *of;
   struct mf_rect rect;
};

static bool
area_untouched(const struct batch *b, const struct read_area *a)
{
   const struct mfws_surface *t = &b->dst;
   return a && a->of && a->of->handle == t->handle && a->of->va == t->va && a->of->bo_offset == t->bo_offset &&
          a->of->width == t->width && a->of->height == t->height && a->of->pitch == t->pitch &&
          !mf_job_touches(&b->job, &a->rect);
}

/* Whether GPU work that writes 'dst' and reads 'reads' ('area': of reads[0]) can run before 'b' although it was
 * recorded later */
static bool
batch_lets_pass(const struct batch *b, struct mfws_ref dst, const struct mfws_ref *reads, uint32_t nreads,
                const struct read_area *area)
{
   const struct mfws_ref target = ref_of(&b->dst);
   if (mf_perf_tracing())
      mf_perf_trace("B%u/w%d/r%d/a%d", dst.handle, batch_reads(b, dst),
                    (nreads > 0 && same_memory(reads[0], target)) || (nreads > 1 && same_memory(reads[1], target)),
                    area_untouched(b, area));
   if (!dst.handle || same_memory(dst, target) || dst.handle == b->twin_bo.handle || batch_reads(b, dst))
      return false;
   for (uint32_t i = 0; i < nreads; i++)
      if (same_memory(reads[i], target) && (i || !area_untouched(b, area)))
         return false;
   return true;
}

/* Sets the open batch aside for work on the smaller 'dst' (width * height pixels) if the order does not matter. */
static bool
park_locked(struct mfws_ref dst, uint64_t pixels, const struct mfws_ref *reads, uint32_t nreads,
            const struct read_area *area)
{
   const uint64_t mine = (uint64_t)g_batch.dst.width * g_batch.dst.height;
   if (g_parked.active || !g_batch.active || !g_batch.draws || g_batch.job.failed || mine < 512 * 1024 ||
       pixels > mine / 4 || g_batch.job.color1_store || g_batch.job.has_copy || g_big_cache.used_in_batch ||
       g_batch.upload_lg_used || !has_async_v2() || !batch_lets_pass(&g_batch, dst, reads, nreads, area) || mfws_off("park"))
      return false;
   g_parked = g_batch;
   g_parked_slot = g_cur_slot;
   g_batch.active = false;
   g_batch.nparts = 0;
   next_slot_locked();
   return true;
}

/* The small batch goes out, and the one that was set aside is open again. */
static void
unpark_locked(void)
{
   if (!g_parked.active)
      return;
   if (g_batch.active)
      submit_batch_locked(false);
   if (!g_parked.active)
      return;   /* a failure has dropped it */
   g_batch = g_parked;
   g_parked.active = false;
   g_parked.nparts = 0;
   g_next_slot = g_cur_slot;
   g_cur_slot = g_parked_slot;
   g_parked_slot = -1;
}

/* Before a draw or clear on 'dst': the open batch is one on 'dst' afterwards, or there is none. */
static void
switch_target_locked(const struct mfws_surface *dst, const struct mfws_surface *tex, int ntex,
                     const struct read_area *area)
{
   struct mfws_ref reads[2];
   uint32_t n = 0;
   for (int t = 0; t < ntex; t++)
      reads[n++] = ref_of(&tex[t]);
   if (g_parked.active) {
      if (same_surface(&g_parked.dst, dst)) {
         unpark_locked();
      } else if (!batch_lets_pass(&g_parked, ref_of(dst), reads, n, area)) {
         unpark_locked();
         submit_batch_locked(false);
      }
   }
   if (g_batch.active && !same_surface(&g_batch.dst, dst) &&
       !park_locked(ref_of(dst), (uint64_t)dst->width * dst->height, reads, n, area))
      submit_batch_locked(false);
}

static uint64_t
hash_bytes(uint64_t h, const void *data, size_t n)
{
   const uint8_t *p = data;
   while (n) {
      uint64_t w = 0;
      const size_t take = n < 8 ? n : 8;
      memcpy(&w, p, take);
      const unsigned __int128 m = (unsigned __int128)(h ^ w ^ 0x9e3779b97f4a7c15u) * 0xd6e8feb86659fd93u;
      h = (uint64_t)m ^ (uint64_t)(m >> 64) ^ (h << 23 | h >> 41);
      p += take;
      n -= take;
   }
   return h ? h : 1;
}

/* Whether the target already shows what the closing batch draws. Otherwise notes that it will. */
static bool
same_picture_locked(void)
{
   if (!g_batch.hash || g_batch.job.load != MF_LOAD_CLEAR || g_batch.nparts || g_batch.job.failed ||
       !g_batch.gen_before || !g_batch.gen_after || mfws_off("samepic"))
      return false;
   const struct mfws_surface *t = &g_batch.dst;
   const uint32_t shape[] = { t->va, t->bo_offset, t->width, t->height, t->pitch, (uint32_t)t->fmt, t->alpha_off,
                              t->alpha_pitch, g_batch.draws };
   uint64_t h = hash_bytes(g_batch.hash, shape, sizeof(shape));
   h = hash_bytes(h, g_batch.job.clear_color, sizeof(g_batch.job.clear_color));
   struct drawn *e = &g_drawn[t->handle % (sizeof(g_drawn) / sizeof(g_drawn[0]))];
   const bool same = e->handle == t->handle && e->hash == h && e->gen == g_batch.gen_before;
   *e = (struct drawn){ t->handle, h, g_batch.gen_after };
   if (mf_perf_tracing())
      mf_perf_trace("%c%ux%u/h%u/d%u", same ? 'E' : 'e', t->width, t->height, t->handle, g_batch.draws);
   return same;
}

static bool
submit_batch_locked(bool wait_all)
{
   if (wait_all)
      unpark_locked();
   if (!wait_all && g_batch.active && g_batch.draws == 0 && g_batch.job.load == MF_LOAD_CLEAR &&
       !g_pclear.active && !g_pclear_submitting && g_batch.dst.handle && !mfws_off("clearfold")) {
      g_pclear.active = true;
      g_pclear.dst = g_batch.dst;
      g_pclear.gen = g_batch.gen_before;
      memcpy(g_pclear.color, g_batch.job.clear_color, sizeof(g_pclear.color));
      g_batch.active = false;
      g_big_cache.used_in_batch = false;
      mf_job_destroy(&g_batch.job);
      return false;
   }
   if (wait_all && g_pclear.active)
      pclear_submit_locked(); /* flushes: the held clear goes first, then everything is waited for */
   bool had_work = g_batch.active;
   if (!had_work && wait_all) {
      for (int k = 0; k < NSUB; k++)
         if (g_slots[k].pending) { had_work = true; break; }
   }
   const uint64_t perf_t0 = had_work ? mf_perf_now_ns() : 0;
   if (g_batch.active) {
      g_batch.active = false;
      const bool used_big = g_big_cache.used_in_batch;
      g_big_cache.used_in_batch = false;
      if ((g_batch.draws == 0 && g_batch.job.load != MF_LOAD_CLEAR) || same_picture_locked()) {
         mf_job_destroy(&g_batch.job);
      } else {
         struct mf_submit_cl sub;
         const struct mf_job *jb = &g_batch.job;
         const uint64_t target_px = (uint64_t)jb->width * jb->height;
         const uint64_t render_px = mf_job_render_px(jb);
         const int job_load = (int)jb->load;
         mf_perf_record_job(target_px, render_px, job_load);
         const struct sub_slot *const own = &g_slots[g_cur_slot];
         mf_bo_wrote(own->compact, compact_used());
         mf_bo_wrote(own->vb, g_batch.vb_used);
         mf_bo_wrote(own->params, g_batch.param_used);
         mf_bo_wrote(own->upload_sm, g_batch.upload_sm_used);
         mf_bo_wrote(own->upload_lg, g_batch.upload_lg_used);
         if (!mf_job_end(&g_batch.job, &sub)) {
            mf_job_destroy(&g_batch.job);
            go_dead("job encoding overflowed");
         } else {
            mf_job_destroy(&g_batch.job);
            if (has_async_v2()) {
               struct mf_iokit *kio = (struct mf_iokit *)g_dev.backend;
               const uint32_t nparts = g_batch.nparts;
               /* Keep GPU-only producers pending until slot reuse or flush. */
               for (int k = 0; k < NSUB; k++) {
                  const int idx = (g_cur_slot + k) % NSUB;
                  const struct sub_slot *slot = &g_slots[idx];
                  if (slot->pending && mf_render_needs_wait(&sub, &slot->dst_bo, slot->need_post_sync))
                     wait_slot_locked(idx);
               }
               if (!g_dead && g_batch.nparts == nparts) {   /* a failed wait gives the parts back */
                  uint64_t t0 = now_us();
                  bool need_post = false;
                  uint64_t seq = mf_iokit_submit_cl_async(kio, &sub, &need_post);
                  uint64_t dt = now_us() - t0;
                  g_stats.submit_us += dt;
                  g_stats.sub_us += dt;
                  g_stats.batches++;
                  if (!seq) {
                     char why[96];
                     snprintf(why, sizeof(why), "SUBMIT_CL2 failed (kr 0x%x, %u draws, target %ux%u)", kio->last_kr,
                              g_batch.draws, g_batch.dst.width, g_batch.dst.height);
                     go_dead(why);
                  } else {
                     parts_submitted(&g_batch, seq);
                     synced_record_locked();
                     if (!g_batch.job.copy_only)
                        mf_iokit_note_write(g_batch.dst_bo.handle, seq);
                     if (g_batch.twin_bo.handle)
                        mf_iokit_note_write(g_batch.twin_bo.handle, seq);
                     struct sub_slot *sl = &g_slots[g_cur_slot];
                     sl->pending = true;
                     sl->seqno = seq;
                     sl->need_post_sync = need_post;
                     sl->dst_bo = g_batch.dst_bo;
                     sl->used_big_cache = used_big;
                     sl->draws = g_batch.draws;
                     sl->w = g_batch.dst.width;
                     sl->h = g_batch.dst.height;
                     sl->submit_ns = mf_perf_now_ns();
                     sl->ops = g_batch.ops;
                     sl->ntex = g_batch.nforeign;
                     sl->upl_kb = (g_batch.upload_sm_used + g_batch.upload_lg_used) / 1024u;
                     sl->sync_kb = (uint32_t)(g_batch.job.perf_sync_bytes / 1024u);
                     sl->user_sync = sub.prefer_userspace_sync;
                     sl->tex_kb = 0;
                     for (uint32_t i = 0; i < g_batch.nforeign; i++)
                        if (g_batch.foreign[i].handle != g_batch.dst_bo.handle && g_batch.foreign[i].size != ~0u)
                           sl->tex_kb += g_batch.foreign[i].size / 1024u;
                     const int idx = g_last_slot = g_cur_slot;
                     next_slot_locked();
                     if (mf_perf_tracing()) {
                        /* traced frame: the job runs alone, so the wait is its GPU time */
                        for (int k = 1; k <= NSUB; k++)
                           wait_slot_locked((idx + k) % NSUB);
                        const uint64_t tw = mf_perf_now_ns();
                        mf_perf_trace("J%ux%u/h%u/d%u/L%d/r%llu/o%x/t%u/k%u/u%u%s/s%u%c%s:%llu", sl->w, sl->h,
                                      sl->dst_bo.handle, sl->draws, job_load, (unsigned long long)render_px, sl->ops,
                                      sl->ntex, sl->tex_kb, sl->upl_kb, used_big ? "B" : "", sl->sync_kb,
                                      sl->user_sync ? 'U' : 'K', g_batch.blur,
                                      (unsigned long long)((tw - sl->submit_ns) / 1000u));
                     }
                  }
               }
            } else {
               uint64_t t0 = now_us();
               bool ok = g_dev.ops->submit_cl(g_dev.backend, &sub);
               uint64_t dt = now_us() - t0;
               g_stats.submit_us += dt;
               g_stats.sub_us += dt;
               g_stats.batches++;
               if (!ok) {
                  char why[96];
                  snprintf(why, sizeof(why), "SUBMIT_CL failed (kr 0x%x, %u draws, target %ux%u)", g_kio.last_kr,
                           g_batch.draws, g_batch.dst.width, g_batch.dst.height);
                  go_dead(why);
               } else {
                  parts_submitted(&g_batch, MF_PART_DONE);
                  synced_record_locked();
               }
            }
         }
      }
   }
   if (wait_all)
      wait_all_locked();
   if (had_work)
      mf_perf_record_mfws(mf_perf_now_ns() - perf_t0);
   return had_work;
}

static bool
flush_locked(void)
{
   return submit_batch_locked(true);
}

static struct { struct mfws_surface src, bgra; } g_twins[12]; /* onepass, under g_lock */
static uint32_t g_twin_next;

static const struct mfws_surface *
twin_of(const struct mfws_surface *dst)
{
   if (!dst->handle || mfws_off("onepass"))
      return NULL;
   for (uint32_t i = 0; i < sizeof(g_twins) / sizeof(g_twins[0]); i++)
      if (g_twins[i].bgra.handle && same_surface(&g_twins[i].src, dst))
         return &g_twins[i].bgra;
   return NULL;
}

static void
twin_surface_locked(const struct mfws_surface *twin, struct mf_surface *surface)
{
   memset(&g_batch.twin_bo, 0, sizeof(g_batch.twin_bo));
   g_batch.twin_bo.handle = twin->handle;
   g_batch.twin_bo.offset = twin->va;
   g_batch.twin_bo.size = twin->len;
   g_batch.twin_bo.no_sync = twin->gpu_clean != 0;
   g_batch.twin_bo.no_post_sync = twin->no_post_sync != 0;
   g_batch.twin_bo.client_mapped = true;
   snprintf(g_batch.twin_bo.name, sizeof(g_batch.twin_bo.name), "ws_bgra");
   mf_surface_init_raster(surface, &g_batch.twin_bo, twin->bo_offset, twin->width, twin->height, twin->pitch,
                          MF_FORMAT_BGRA8_UNORM);
}

static bool
begin_locked(const struct mfws_surface *dst, enum mf_load_action load, const float clear_rgba[4])
{
   /* clearfold: a pass on the held clear's surface starts with that clear (a load becomes it,
    * a new clear replaces it); a pass on another part of its BO lets it go first */
   float held[4];
   uint64_t held_gen = 0;
   if (g_pclear.active && same_surface(dst, &g_pclear.dst)) {
      g_pclear.active = false;
      held_gen = g_pclear.gen;
      if (load == MF_LOAD_LOAD) {
         memcpy(held, g_pclear.color, sizeof(held));
         load = MF_LOAD_CLEAR;
         clear_rgba = held;
      }
   } else if (g_pclear.active && dst->handle == g_pclear.dst.handle) {
      pclear_submit_locked();
   }
   wait_slot_locked(g_cur_slot);
   if (g_dead)
      return false;
   memset(&g_batch.dst_bo, 0, sizeof(g_batch.dst_bo));
   memset(&g_batch.twin_bo, 0, sizeof(g_batch.twin_bo));
   g_batch.dst = *dst;
   g_batch.dst_bo.handle = dst->handle;
   g_batch.dst_bo.offset = dst->va;
   g_batch.dst_bo.size = dst->len;
   g_batch.dst_bo.no_sync = dst->gpu_clean != 0;
   g_batch.dst_bo.no_post_sync = dst->no_post_sync != 0;
   g_batch.dst_bo.client_mapped = dst->handle != 0;
   snprintf(g_batch.dst_bo.name, sizeof(g_batch.dst_bo.name), "ws_target");
   const bool xr2p = dst->fmt == MFWS_FMT_XR10_2P;
   const bool xr_u32 = dst->fmt == MFWS_FMT_XR10 || dst->fmt == MFWS_FMT_XR10_1P || xr2p ||
                       dst->fmt == MFWS_FMT_RG16U;
   mf_surface_init_raster(&g_batch.surf, &g_batch.dst_bo, dst->bo_offset, dst->width, dst->height, dst->pitch,
                          dst->fmt == MFWS_FMT_RGBA8     ? MF_FORMAT_RGBA8_UNORM
                          : xr_u32                       ? MF_FORMAT_R32_UINT
                          : dst->fmt == MFWS_FMT_RGBA16F ? MF_FORMAT_RGBA16F
                                                         : MF_FORMAT_BGRA8_UNORM);
   struct mf_surface surf1;
   /* A BGRA8 target needs no second render target: copy_locked stores its tiles twice. */
   const struct mfws_surface *twin = dst->fmt == MFWS_FMT_RGBA16F ? twin_of(dst) : NULL;
   if (twin)
      twin_surface_locked(twin, &surf1);
   if (xr2p)
      mf_surface_init_raster(&surf1, &g_batch.dst_bo, dst->bo_offset + dst->alpha_off, dst->width, dst->height,
                             dst->alpha_pitch, MF_FORMAT_R8_UINT);
   if (!mf_job_begin_pooled_mrt(&g_dev, &g_batch.job, &g_slots[g_cur_slot].pool, &g_batch.surf,
                                xr2p || twin ? &surf1 : NULL, load, clear_rgba)) {
      mf_job_destroy(&g_batch.job);
      go_dead("job begin failed");
      return false;
   }
   g_batch.job.color1_out = twin != NULL;
   g_batch.job.render_bbox_only = (load == MF_LOAD_LOAD);
   g_batch.job.tile_cover = load == MF_LOAD_LOAD && !mfws_off("tilecover");
   g_batch.active = true;
   g_batch.gen_before = held_gen ? held_gen : dst->gen;
   g_batch.gen_after = 0;
   g_batch.hash = dst->surface_id || (uint64_t)dst->width * dst->height > 256 * 1024 ? 0 : 1;
   g_batch.nforeign = 0;
   g_batch.vb_used = g_batch.param_used = 0;
   g_batch.upload_sm_used = g_batch.upload_lg_used = 0;
   g_batch.nuploads = 0;
   g_batch.draws = 0;
   g_batch.ops = 0;
   g_batch.blur[0] = 0;
   return true;
}

/* ---- synctrack: textures already cache-synced at their current content ----
 * A texture the CPU wrote is not GPU-clean (gpu_clean = 0) until the GPU writes it, so every job that
 * samples it cache-synced (cleaned) the whole BO again: the desktop picture, 14-15 MB, once per frame.
 * One clean after the last CPU write is enough. A successful submit cleans each BO it does not mark
 * no_sync (userspace pre-sync, or the kernel's K_V2_FLAG_CACHE_SYNC), so record (handle, va, gen) then;
 * a later sample of the same BO at the same generation needs no sync. Any CPU write or IOSurface seed
 * change gives the texture a new generation (rv_tex_mark_cpu_wrote / rv_tex_refresh_iosurf), and a
 * freshly imported BO has a new handle, so neither can match a stale entry. */
#define SYNCED_MAX 64
static struct { uint32_t handle, va; uint64_t gen; } g_synced[SYNCED_MAX];
static uint32_t g_synced_next;

static bool
synced_at(const struct mfws_surface *s)
{
   if (!s->gen || !s->handle)
      return false;
   for (uint32_t i = 0; i < SYNCED_MAX; i++)
      if (g_synced[i].handle == s->handle && g_synced[i].va == s->va && g_synced[i].gen == s->gen)
         return true;
   return false;
}

static void
synced_record_locked(void)
{
   if (mfws_off("synctrack"))
      return;
   for (uint32_t i = 0; i < g_batch.nforeign; i++) {
      const struct mf_bo *b = &g_batch.foreign[i];
      const uint64_t gen = g_batch.foreign_gen[i];
      if (!gen || !b->handle || b->no_sync || b->handle == g_batch.dst_bo.handle)
         continue;
      uint32_t slot = SYNCED_MAX;
      for (uint32_t k = 0; k < SYNCED_MAX; k++)
         if (g_synced[k].handle == b->handle && g_synced[k].va == b->offset) {
            slot = k;
            break;
         }
      if (slot == SYNCED_MAX) {
         slot = g_synced_next;
         g_synced_next = (g_synced_next + 1) % SYNCED_MAX;
      }
      g_synced[slot].handle = b->handle;
      g_synced[slot].va = b->offset;
      g_synced[slot].gen = gen;
   }
}

/* a sampled texture needs no pre-sync: GPU-clean, or already synced at this content */
static bool
tex_clean(const struct mfws_surface *s)
{
   return s->gpu_clean || (synced_at(s) && !mfws_off("synctrack"));
}

static struct mf_bo *
foreign_bo(const struct mfws_surface *s)
{
   for (uint32_t i = 0; i < g_batch.nforeign; i++)
      if (g_batch.foreign[i].handle == s->handle && g_batch.foreign[i].offset == s->va) {
         if (s->len > g_batch.foreign[i].size)
            g_batch.foreign[i].size = s->len;
         if (!tex_clean(s))
            g_batch.foreign[i].no_sync = false;
         if (g_batch.foreign_gen[i] != s->gen)
            g_batch.foreign_gen[i] = 0; /* sampled at two contents: record neither */
         return &g_batch.foreign[i];
      }
   if (g_batch.nforeign >= MAX_FOREIGN)
      return NULL;
   g_batch.foreign_gen[g_batch.nforeign] = s->gen;
   struct mf_bo *b = &g_batch.foreign[g_batch.nforeign++];
   memset(b, 0, sizeof(*b));
   b->handle = s->handle;
   b->offset = s->va;
   b->size = s->len;
   b->no_sync = tex_clean(s);
   b->no_post_sync = true;
   b->client_mapped = s->handle != 0;
   b->surface_id = s->surface_id;
   snprintf(b->name, sizeof(b->name), "ws_tex");
   return b;
}

static unsigned
fmt_bpp(int fmt)
{
   /* plane 0 (MFWS_FMT_YCC_2P: Y', 1 byte) */
   return (fmt == MFWS_FMT_R8 || fmt == MFWS_FMT_YCC_2P) ? 1u : (fmt == MFWS_FMT_RG8 || mfws_fmt_is_ycc(fmt)) ? 2u
        : (fmt == MFWS_FMT_RGBA16F || fmt == MFWS_FMT_RGBA16F_RAW || fmt == MFWS_FMT_RGBA16U) ? 8u
        : fmt == MFWS_FMT_RGBA32F ? 16u : 4u;
}

static uint32_t
upload_compact_pitch(uint32_t width, int fmt)
{
   return (width * fmt_bpp(fmt) + 3u) & ~3u;
}

/* plane 1 of a mfws_fmt_has_plane1 format: rows and bytes per row (XR10_2P: A8 at the surface's size;
 * YCC_2P: Cb Cr pairs, c_width x c_height) */
static uint32_t
plane1_rows(const struct mfws_surface *s, int fmt)
{
   return mfws_fmt_ycc_planes(fmt) ? s->c_height : s->height;
}
static uint32_t
plane1_row_bytes(const struct mfws_surface *s, int fmt)
{
   return mfws_fmt_ycc_planes(fmt) ? s->c_width * (fmt == MFWS_FMT_X420 ? 4u : 2u) : s->width;
}

static uint64_t
upload_bytes_need(const struct mfws_surface *s, int fmt, uint32_t *out_pitch, uint32_t *out_aoff, uint32_t *out_apitch)
{
   if (s->width > (BIG_CACHE_MAX / fmt_bpp(fmt))) return 0;
   const uint32_t p0_pitch = upload_compact_pitch(s->width, fmt);
   const uint64_t p0_bytes = (uint64_t)p0_pitch * s->height;
   uint32_t aoff = 0, apitch = 0;
   if (p0_bytes > BIG_CACHE_MAX) return 0;
   uint64_t total = p0_bytes;
   if (mfws_fmt_has_plane1(fmt)) {
      aoff = (uint32_t)((p0_bytes + 15u) & ~15u);
      apitch = (plane1_row_bytes(s, fmt) + 3u) & ~3u;
      total = (uint64_t)aoff + (uint64_t)apitch * plane1_rows(s, fmt);
   }
   if (out_pitch) *out_pitch = p0_pitch;
   if (out_aoff) *out_aoff = aoff;
   if (out_apitch) *out_apitch = apitch;
   return total > BIG_CACHE_MAX ? 0 : (total + 15u) & ~15u;
}

static void
copy_surface_planes(uint8_t *dst, const struct mfws_surface *s, int fmt, uint32_t dst_pitch, uint32_t aoff,
                    uint32_t apitch)
{
   const uint32_t row_bytes = s->width * fmt_bpp(fmt);
   const uint8_t *src = (const uint8_t *)s->cpu;
   if (dst_pitch == s->pitch) {
      memcpy(dst, src, (size_t)dst_pitch * s->height);
   } else {
      for (uint32_t y = 0; y < s->height; y++)
         memcpy(dst + (size_t)y * dst_pitch, src + (size_t)y * s->pitch, row_bytes);
   }
   if (mfws_fmt_has_plane1(fmt) && s->alpha_cpu) {
      uint8_t *adst = dst + aoff;
      const uint8_t *asrc = (const uint8_t *)s->alpha_cpu;
      const uint32_t rows = plane1_rows(s, fmt);
      if (apitch == s->alpha_pitch) {
         memcpy(adst, asrc, (size_t)apitch * rows);
      } else {
         for (uint32_t y = 0; y < rows; y++)
            memcpy(adst + (size_t)y * apitch, asrc + (size_t)y * s->alpha_pitch, plane1_row_bytes(s, fmt));
      }
   }
}

// All staged textures are CPU snapshots. The same allocation may have
// different contents even between adjacent draws in one command buffer.
static struct upload_ent
snapshot(const struct mfws_surface *s, int fmt, struct mf_bo *bo, uint32_t off,
         uint32_t pitch, uint32_t aoff, uint32_t apitch)
{
   const bool second = mfws_fmt_has_plane1(fmt);
   return (struct upload_ent){
      .cpu = s->cpu, .alpha_cpu = second ? s->alpha_cpu : NULL,
      .width = s->width, .height = s->height, .src_pitch = s->pitch,
      .alpha_src_pitch = second ? s->alpha_pitch : 0,
      .second_width = second ? plane1_row_bytes(s, fmt) : 0,
      .second_rows = second ? plane1_rows(s, fmt) : 0,
      .fmt = fmt, .bo = bo, .off = off, .dst_pitch = pitch,
      .alpha_off = aoff, .alpha_dst_pitch = apitch,
   };
}

static bool
same_source(const struct upload_ent *e, const struct mfws_surface *s, int fmt)
{
   return e->bo && e->cpu == s->cpu && e->fmt == fmt &&
          e->width == s->width && e->height == s->height && e->src_pitch == s->pitch &&
          (!mfws_fmt_has_plane1(fmt) ||
           (e->alpha_cpu == s->alpha_cpu && e->alpha_src_pitch == s->alpha_pitch &&
            e->second_width == plane1_row_bytes(s, fmt) && e->second_rows == plane1_rows(s, fmt)));
}

static bool
same_rows(const uint8_t *packed, uint32_t stride, const uint8_t *source, uint32_t pitch,
          uint32_t bytes, uint32_t height)
{
   if (stride == bytes && pitch == bytes)
      return !memcmp(packed, source, (size_t)bytes * height);
   for (size_t row = 0; row < height; ++row)
      if (memcmp(packed + row * stride, source + row * pitch, bytes)) return false;
   return true;
}

static bool
unchanged(const struct upload_ent *e, const struct mfws_surface *s)
{
   // Use only current client pointers. Packed storage is owned by this
   // slot, with layout and bounds fixed at allocation, and read-only to V3D.
   const uint8_t *packed = (const uint8_t *)e->bo->map + e->off;
   return same_rows(packed, e->dst_pitch, s->cpu, s->pitch, e->width * fmt_bpp(e->fmt), e->height) &&
          (!e->second_rows || same_rows(packed + e->alpha_off, e->alpha_dst_pitch, s->alpha_cpu,
                                         s->alpha_pitch, e->second_width, e->second_rows));
}

static struct mf_bo *
stage_big_cache(const struct mfws_surface *s, int fmt, bool miss, uint32_t *out_off, uint32_t *out_pitch,
                uint32_t *out_aoff, uint32_t *out_apitch)
{
   if (!miss) {
      g_big_cache.used_in_batch = true;
      *out_off = 0;
      *out_pitch = g_big_cache.snapshot.dst_pitch;
      *out_aoff = g_big_cache.snapshot.alpha_off;
      *out_apitch = g_big_cache.snapshot.alpha_dst_pitch;
      return g_big_cache.bo;
   }
   uint32_t dst_pitch = 0, aoff = 0, apitch = 0;
   const uint64_t need = upload_bytes_need(s, fmt, &dst_pitch, &aoff, &apitch);
   if (need == 0 || need > BIG_CACHE_MAX)
      return NULL;
   g_big_cache.snapshot = (struct upload_ent){0};
   if (!g_big_cache.bo || g_big_cache.cap < need) {
      if (g_big_cache.bo) {
         mf_bo_destroy(&g_dev, g_big_cache.bo);
         g_big_cache.bo = NULL;
         g_big_cache.cap = 0;
      }
      uint32_t alloc_sz = (uint32_t)((need + ((4u << 20) - 1u)) & ~((4u << 20) - 1u));
      if (alloc_sz > BIG_CACHE_MAX)
         alloc_sz = BIG_CACHE_MAX;
      g_big_cache.bo = mf_bo_create(&g_dev, alloc_sz, "mfws_big_cache");
      if (!g_big_cache.bo || !g_big_cache.bo->map) {
         logf_("mfws: big cache BO (%u bytes) alloc failed", alloc_sz);
         if (g_big_cache.bo) {
            mf_bo_destroy(&g_dev, g_big_cache.bo);
            g_big_cache.bo = NULL;
         }
         return NULL;
      }
      g_big_cache.bo->no_sync = true;
      g_big_cache.cap = alloc_sz;
      logf_("mfws: big cache BO allocated (%u MiB)", alloc_sz >> 20);
   }
   copy_surface_planes((uint8_t *)g_big_cache.bo->map, s, fmt, dst_pitch, aoff, apitch);
   if (g_dev.ops == &mf_iokit_ops && !mf_iokit_cache_sync((struct mf_iokit *)g_dev.backend, g_big_cache.bo))
      return NULL;
   g_big_cache.snapshot = snapshot(s, fmt, g_big_cache.bo, 0, dst_pitch, aoff, apitch);
   g_big_cache.used_in_batch = true;
   *out_off = 0;
   *out_pitch = dst_pitch;
   *out_aoff = aoff;
   *out_apitch = apitch;
   return g_big_cache.bo;
}

static const struct upload_ent *
find_upload(const struct mfws_surface *s, int fmt)
{
   for (uint32_t i = g_batch.nuploads; i; --i) {
      const struct upload_ent *e = &g_batch.uploads[i - 1];
      if (same_source(e, s, fmt)) return unchanged(e, s) ? e : NULL;
   }
   return NULL;
}

static struct mf_bo *
ensure_upload_bo(int slot, bool large)
{
   struct sub_slot *sl = &g_slots[slot];
   if (large) {
      if (g_batch.upload_lg_used)
         return sl->upload_lg;
      const uint32_t i = g_large_next;
      if (g_large[i].bo && g_slots[g_large[i].slot].upload_lg == g_large[i].bo) {
         wait_slot_locked(g_large[i].slot);
         g_slots[g_large[i].slot].upload_lg = NULL;
      }
      if (!g_large[i].bo)
         g_large[i].bo = mf_bo_create(&g_dev, UPLOAD_LG_SIZE, "mfws_upload_lg");
      if (!g_large[i].bo) {
         logf_("mfws: large upload BO (%u bytes) alloc failed", UPLOAD_LG_SIZE);
         return NULL;
      }
      g_large[i].slot = slot;
      g_large_next = (i + 1) % NLARGE;
      return sl->upload_lg = g_large[i].bo;
   }
   if (!sl->upload_sm_tried) {
      sl->upload_sm_tried = true;
      sl->upload_sm = mf_bo_create(&g_dev, UPLOAD_SM_SIZE, "mfws_upload_sm");
      if (!sl->upload_sm)
         logf_("mfws: small upload BO (%u bytes) alloc failed", UPLOAD_SM_SIZE);
   }
   return sl->upload_sm;
}

static struct mf_bo *
stage_upload(const struct mfws_surface *s, int fmt, bool pack_small, uint32_t *out_off, uint32_t *out_pitch,
             uint32_t *out_aoff, uint32_t *out_apitch)
{
   const struct upload_ent *hit = find_upload(s, fmt);
   if (hit) {
      *out_off = hit->off;
      *out_pitch = hit->dst_pitch;
      *out_aoff = hit->alpha_off;
      *out_apitch = hit->alpha_dst_pitch;
      return hit->bo;
   }
   uint32_t dst_pitch = 0, aoff = 0, apitch = 0;
   const uint32_t need = (uint32_t)upload_bytes_need(s, fmt, &dst_pitch, &aoff, &apitch);
   const bool large = !pack_small && need > UPLOAD_SM_CUTOFF;
   uint32_t *used = large ? &g_batch.upload_lg_used : &g_batch.upload_sm_used;
   const uint32_t cap = large ? UPLOAD_LG_SIZE : UPLOAD_SM_SIZE;
   if (!need || need > cap - *used)
      return NULL;
   const bool compact = !large && *used + need <= COMPACT_BYTES - COMPACT_UPLOAD;
   struct mf_bo *bo = compact ? g_slots[g_cur_slot].compact : ensure_upload_bo(g_cur_slot, large);
   if (!bo || !bo->map)
      return NULL;
   const uint32_t off = *used + (compact ? COMPACT_UPLOAD : 0);
   copy_surface_planes((uint8_t *)bo->map + off, s, fmt, dst_pitch, aoff, apitch);
   *used += need;
   if (g_batch.nuploads < MAX_UPLOADS) {
      g_batch.uploads[g_batch.nuploads++] = snapshot(s, fmt, bo, off, dst_pitch, aoff, apitch);
   }
   *out_off = off;
   *out_pitch = dst_pitch;
   *out_aoff = aoff;
   *out_apitch = apitch;
   return bo;
}

/* MFWS_FMT_YCC_2P plane 1: a whole chroma plane (1 .. width x 1 .. height samples), byte pairs at even
 * offsets (a pair never straddles a 32-bit word), inside the BO (bo) or present on the CPU */
static bool
ycc2p_plane1_ok(const struct mfws_surface *s, bool bo)
{
   if (s->fmt == MFWS_FMT_X420 && ((s->pitch & 3u) || (s->alpha_pitch & 3u) ||
       (bo && (s->alpha_off & 3u)) || s->c_width > s->alpha_pitch / 4u))
      return false;
   if (!s->c_width || !s->c_height || s->c_width > s->width || s->c_height > s->height ||
       s->alpha_pitch < s->c_width * 2u || (s->alpha_pitch & 1u))
      return false;
   if (!bo)
      return s->alpha_cpu != NULL;
   return (s->alpha_off & 1u) == 0 &&
          (uint64_t)s->bo_offset + (uint64_t)s->alpha_off + (uint64_t)s->alpha_pitch * s->c_height <= s->len;
}

/* what sample_ycc2p takes for granted about the map to RGB; true for every Y'CbCr matrix */
static bool
ycc2p_plain(const float m[12])
{
   return m[0] == m[4] && m[0] == m[8] && m[1] == 0.0f && m[10] == 0.0f;
}

static bool
same_surface(const struct mfws_surface *a, const struct mfws_surface *b)
{
   return a->handle == b->handle && a->va == b->va && a->bo_offset == b->bo_offset && a->width == b->width &&
          a->height == b->height && a->pitch == b->pitch && a->fmt == b->fmt &&
          a->alpha_off == b->alpha_off && a->alpha_pitch == b->alpha_pitch;
}

static int
surface_fmt(const struct mfws_surface *s)
{
   if (s->fmt == MFWS_FMT_BGRA8 && s->bpp == 1)
      return MFWS_FMT_R8; /* old callers: bpp 1 = A8 */
   return s->fmt;
}

/* Metal blend factor / operation -> V3D; -1 = not representable */
static int
v3d_factor(int f)
{
   /* V3D_BLEND_FACTOR_* (v3d_packet.xml): ZERO 0, ONE 1, SRC_COLOR 2, INV_SRC_COLOR 3, DST_COLOR 4,
    * INV_DST_COLOR 5, SRC_ALPHA 6, INV_SRC_ALPHA 7, DST_ALPHA 8, INV_DST_ALPHA 9, SRC_ALPHA_SATURATE 14 */
   static const int8_t map[11] = { 0, 1, 2, 3, 6, 7, 4, 5, 8, 9, 14 };
   return f >= 0 && f <= 10 ? map[f] : -1;
}

static int
v3d_mode(int op)
{
   /* add, subtract, reverse subtract; min/max are left to the CPU (it scales by the factors) */
   return op >= 0 && op <= 2 ? op : -1; /* V3D_BLEND_MODE_ADD 0, SUB 1, RSUB 2 */
}

/* Normalised draw: the stage model */
struct stage_draw {
   int op, in[2];
   int ntex;                  /* texture slots bound: highest used + 1 */
   bool used[2];
   int fmt[2];
};

static bool
normalise(const struct mfws_draw *d, struct stage_draw *n)
{
   memset(n, 0, sizeof(*n));
   switch (d->fs) {
   case 0:
      n->op = d->op;
      n->in[0] = d->in[0];
      n->in[1] = d->in[1];
      break;
   case MFWS_FS_COLOR: n->op = MFWS_OP_COLOR; break;
   case MFWS_FS_TEX: n->op = MFWS_OP_IMG; n->in[0] = MFWS_IN_TEX; break;
   case MFWS_FS_TEX_ALPHA: n->op = MFWS_OP_IMG; n->in[0] = MFWS_IN_AAAA; break;
   case MFWS_FS_TEX_MASK: n->op = MFWS_OP_MUA; n->in[0] = MFWS_IN_TEX; n->in[1] = MFWS_IN_AAAA; break;
   case MFWS_FS_SHADOW_ALPHA: n->op = MFWS_OP_SHADOW; n->in[0] = MFWS_IN_TEX; break;
   default: return false;
   }
   if (n->op < MFWS_OP_COLOR || n->op >= MFWS_OP_COUNT)
      return false;
   if (d->texfn < 0 || d->texfn > MFWS_TF_CM4 || (d->texfn && n->op != MFWS_OP_IMG))
      return false;
   if (n->op == MFWS_OP_BLUR) {
      if (d->blur_taps < 1 || d->blur_taps > 8 || d->blur_sym < 0 || d->blur_sym > 2)
         return false;
      n->in[0] = MFWS_IN_TEX;
   }
   if (n->op == MFWS_OP_VBLUR) {
      n->in[0] = MFWS_IN_TEX;
      if (n->in[1] != MFWS_IN_TEX && n->in[1] != MFWS_IN_WHT)
         return false;
   }
   if (n->op == MFWS_OP_COPY_CLAMP || n->op == MFWS_OP_CS_CAP_DS || n->op == MFWS_OP_CS_BLUR ||
       n->op == MFWS_OP_HDR_BACKDROP_QUARTER)
      n->in[0] = MFWS_IN_TEX;
   if (n->op == MFWS_OP_GLASS_TEX) {
      if (n->in[0] != MFWS_IN_TEX && n->in[0] != MFWS_IN_WHT)
         return false;
      n->in[1] = MFWS_IN_TEX;
   }
   int stages;
   switch (n->op) {
   case MFWS_OP_COLOR:
   case MFWS_OP_GLASS: stages = 0; break;
   case MFWS_OP_MUA:
   case MFWS_OP_M1A:
   case MFWS_OP_PNC:
   case MFWS_OP_BDS:
   case MFWS_OP_BVC:
   case MFWS_OP_LRP:
   case MFWS_OP_ADD:
   case MFWS_OP_VBLUR:
   case MFWS_OP_GLASS_TEX: stages = 2; break;
   default:
      stages = (n->op == MFWS_OP_IMG && d->texfn == MFWS_TF_CMA) ? 0
             : (n->op == MFWS_OP_IMG && d->texfn == MFWS_TF_MIX) ? 2 : 1;
      break;
   }
   for (int s = 0; s < 2; s++) {
      if (s >= stages)
         n->in[s] = 0;
      if (n->in[s] < 0 || n->in[s] >= MFWS_IN_COUNT)
         return false;
      if (s < stages && mfws_in_textured(n->in[s])) {
         n->ntex = s + 1;
         n->used[s] = true;
         n->fmt[s] = surface_fmt(&d->tex[s]);
      }
   }
   /* a second-stage texture with an untextured first stage still binds texture 0 slot */
   return true;
}

static int
decline(const char *why, const struct mfws_draw *d)
{
   if (g_decline_logged < 32) {
      g_decline_logged++;
      logf_("mfws: declined #%u (%s): fs=%d op=%d in=[%d,%d] dst=%ux%u fmt=%d h=%u len=%u "
            "t0=%ux%u fmt=%d h=%u cpu=%d len=%u t1=%ux%u fmt=%d h=%u cpu=%d",
            g_decline_logged, why, d->fs, d->op, d->in[0], d->in[1],
            d->dst.width, d->dst.height, d->dst.fmt, d->dst.handle, d->dst.len,
            d->tex[0].width, d->tex[0].height, d->tex[0].fmt, d->tex[0].handle, d->tex[0].cpu != NULL, d->tex[0].len,
            d->tex[1].width, d->tex[1].height, d->tex[1].fmt, d->tex[1].handle, d->tex[1].cpu != NULL);
   }
   return 0;
}

struct blur_region {
   uint32_t x, y, w, h, size;
};

/* The part of tex[0] that an image draw or a blur reads, with a pixel around it for the bilinear filter */
static void
read_area(const struct mfws_draw *d, bool blur, struct read_area *a)
{
   const struct mfws_surface *s = &d->tex[0];
   float x0 = INFINITY, y0 = INFINITY, x1 = -INFINITY, y1 = -INFINITY, dx = 0, dy = 0;
   if (!s->handle || s->next_mix > 0.0f || !d->count)
      return;
   for (unsigned i = 0; i < d->count; i++) {
      const float u = d->verts[i].u0, v = d->verts[i].v0;
      if (!isfinite(u) || !isfinite(v))
         return;
      x0 = fminf(x0, u); x1 = fmaxf(x1, u);
      y0 = fminf(y0, v); y1 = fmaxf(y1, v);
   }
   for (int k = 0; blur && k < d->blur_taps; k++) {
      dx = fmaxf(dx, fabsf(d->blur_off[2 * k]));
      dy = fmaxf(dy, fabsf(d->blur_off[2 * k + 1]));
   }
   const float w = s->width, h = s->height, sx = s->normalized ? w : 1, sy = s->normalized ? h : 1;
   /* coordinates outside read the nearest edge */
   a->rect = (struct mf_rect){ (int)fminf(w - 1, fmaxf(0, floorf((x0 - dx) * sx) - 1)),
                               (int)fminf(h - 1, fmaxf(0, floorf((y0 - dy) * sy) - 1)),
                               (int)fminf(w, fmaxf(1, ceilf((x1 + dx) * sx) + 1)),
                               (int)fminf(h, fmaxf(1, ceilf((y1 + dy) * sy) + 1)) };
   a->of = s;
}

/* The affine UV extrema are at vertices. Include both signs of every
 * tap and one extra pixel on each side for bilinear filtering. Keep
 * the TFU source aligned to 64 bytes and preserve the original pitch. */
static bool
blur_region(const struct mfws_draw *d, struct blur_region *r)
{
   const struct mfws_surface *s = &d->tex[0];
   if (d->blur_taps != 4 || d->blur_sym != 2 || d->dst.width != 64 || d->dst.height != 64 ||
       !s->handle || !s->gpu_clean || !s->normalized || s->fmt != MFWS_FMT_RGBA16F_RAW || !s->linear ||
       ((s->pitch | s->bo_offset) & 63) || !s->width || !s->height ||
       s->width > 8192 || s->height > 8192 || mfws_off("blurtmu"))
      return false;
   float x0 = INFINITY, y0 = INFINITY, x1 = -INFINITY, y1 = -INFINITY;
   float dx = 0, dy = 0;
   for (unsigned i = 0; i < d->count; i++) {
      if (d->vok && !d->vok[i])
         continue;
      float u = d->verts[i].u0, v = d->verts[i].v0;
      if (!isfinite(u) || !isfinite(v))
         return false;
      x0 = fminf(x0, u); x1 = fmaxf(x1, u);
      y0 = fminf(y0, v); y1 = fmaxf(y1, v);
   }
   for (int k = 0; k < d->blur_taps; k++) {
      dx = fmaxf(dx, fabsf(d->blur_off[2*k]));
      dy = fmaxf(dy, fabsf(d->blur_off[2*k+1]));
   }
   float sx = s->normalized ? s->width : 1, sy = s->normalized ? s->height : 1;
   r->x = (uint32_t)fminf(s->width-1, fmaxf(0, (x0-dx)*sx-1)) & ~7u;
   r->y = (uint32_t)fminf(s->height-1, fmaxf(0, (y0-dy)*sy-1));
   uint32_t endx = (uint32_t)fminf(s->width, fmaxf(1, ceilf((x1+dx)*sx+1)));
   uint32_t endy = (uint32_t)fminf(s->height, fmaxf(1, ceilf((y1+dy)*sy+1)));
   if (endx <= r->x || endy <= r->y)
      return false;
   r->w = endx - r->x;
   r->h = endy - r->y;
   r->size = mf_surface_uif_size_fmt(r->w, r->h, MF_FORMAT_RGBA16F);
   /* 16 bilinear taps on 64x64. Both boards win at 1:1, diverge at 2:1
    * and lose at 4:1. Include the observed +/-3px halo and alignment. */
   return r->w <= 80 && r->h <= 80 && r->size != 0;
}

/* ---- tilecover: which tiles a draw touches, and which it overwrites ----
 * A pass that loads its target used to load and store every tile in the bounding box of its draws. The
 * display pass draws scattered rectangles (three windows and a thin repair copy span 800k pixels and touch
 * 340k), and its first draw, the opaque desktop picture, overwrites what was loaded. Pixel i is written when
 * its centre i + 0.5 lies inside, so a 1/16 pixel margin is far above the rasteriser's 1/256 grid. */
#define COVER_EPS 0.0625f

/* the corner (bit 0: right, bit 1: bottom) vertex v sits on, or -1 */
static int
cover_corner(const struct mfws_vertex *v, const float b[4])
{
   const int x = v->x == b[2] ? 1 : v->x == b[0] ? 0 : -1, y = v->y == b[3] ? 2 : v->y == b[1] ? 0 : -1;
   return x < 0 || y < 0 ? -1 : x + y;
}

static void
cover_locked(const struct mfws_draw *d, uint32_t ntri, bool opaque, int x0, int y0, int x1, int y1)
{
   static struct mf_rect touch[512], full[256];  /* under g_lock */
   uint32_t nt = 0, nf = 0;
   const struct mf_rect all = { x0, y0, x1, y1 };
   if (ntri > 512) {
      mf_job_cover(&g_batch.job, &all, 1, NULL, 0);
      return;
   }
   int prev_miss = -1;        /* the corner the previous triangle leaves out, when it can start a rectangle */
   float pb[4] = { 0 };
   for (uint32_t t = 0; t < ntri; t++) {
      const uint32_t s = d->strip ? t : t * 3;
      if (d->vok && (!d->vok[s] || !d->vok[s + 1] || !d->vok[s + 2])) {
         prev_miss = -1;
         continue;
      }
      const struct mfws_vertex *v = &d->verts[s];
      float b[4] = { v[0].x, v[0].y, v[0].x, v[0].y };
      bool ok = true;
      for (int k = 0; k < 3; k++) {
         ok = ok && fabsf(v[k].x) < 1e6f && fabsf(v[k].y) < 1e6f; /* false for NaN */
         b[0] = fminf(b[0], v[k].x); b[1] = fminf(b[1], v[k].y);
         b[2] = fmaxf(b[2], v[k].x); b[3] = fmaxf(b[3], v[k].y);
      }
      if (!ok) {
         mf_job_cover(&g_batch.job, &all, 1, NULL, 0);
         return;
      }
      struct mf_rect r = { (int)ceilf(b[0] - 0.5f - COVER_EPS), (int)ceilf(b[1] - 0.5f - COVER_EPS),
                           (int)floorf(b[2] - 0.5f + COVER_EPS) + 1, (int)floorf(b[3] - 0.5f + COVER_EPS) + 1 };
      r.x0 = r.x0 > x0 ? r.x0 : x0; r.y0 = r.y0 > y0 ? r.y0 : y0;
      r.x1 = r.x1 < x1 ? r.x1 : x1; r.y1 = r.y1 < y1 ? r.y1 : y1;
      if (r.x0 < r.x1 && r.y0 < r.y1)
         touch[nt++] = r;
      if (!opaque)
         continue;
      /* two triangles on the corners of one box that leave out opposite corners fill the box */
      const int c0 = cover_corner(&v[0], b), c1 = cover_corner(&v[1], b), c2 = cover_corner(&v[2], b);
      int miss = -1;
      if (c0 >= 0 && c1 >= 0 && c2 >= 0 && c0 != c1 && c1 != c2 && c0 != c2 && b[0] < b[2] && b[1] < b[3])
         miss = 6 - c0 - c1 - c2;
      if (miss >= 0 && prev_miss == 3 - miss && !memcmp(b, pb, sizeof(b)) && nf < 256) {
         struct mf_rect f = { (int)ceilf(b[0] - 0.5f + COVER_EPS), (int)ceilf(b[1] - 0.5f + COVER_EPS),
                              (int)floorf(b[2] - 0.5f - COVER_EPS) + 1, (int)floorf(b[3] - 0.5f - COVER_EPS) + 1 };
         f.x0 = f.x0 > x0 ? f.x0 : x0; f.y0 = f.y0 > y0 ? f.y0 : y0;
         f.x1 = f.x1 < x1 ? f.x1 : x1; f.y1 = f.y1 < y1 ? f.y1 : y1;
         if (f.x0 < f.x1 && f.y0 < f.y1)
            full[nf++] = f;
         miss = -1;
      }
      prev_miss = miss;
      memcpy(pb, b, sizeof(pb));
   }
   mf_job_cover(&g_batch.job, touch, nt, full, nf);
}

static int
draw_locked(const struct mfws_draw *d)
{
   struct stage_draw n;
   if (!normalise(d, &n) || d->blend < MFWS_BLEND_NONE || d->blend > MFWS_BLEND_ADC)
      return decline("normalise/blend", d);
   const int ntex = n.ntex;
   const int dfmt = d->dst.fmt;
   const bool xr2p = dfmt == MFWS_FMT_XR10_2P;
   const bool xr1p = dfmt == MFWS_FMT_XR10_1P;
   const bool xr = dfmt == MFWS_FMT_XR10 || xr2p || xr1p;
   const bool f16 = dfmt == MFWS_FMT_RGBA16F;
   for (int t = 0; t < ntex; t++)
      if (n.used[t] && n.fmt[t] == MFWS_FMT_RG16U)
         return decline("uint-tex", d);
   if (n.op == MFWS_OP_COPY_CLAMP &&
       ((d->blend != MFWS_BLEND_NONE && d->blend != MFWS_BLEND_SOVER) || d->copy_edge < 0 || d->copy_edge > 4))
      return decline("copy-clamp-args", d);
   if (n.op == MFWS_OP_CS_CAP_DS && (d->blend != MFWS_BLEND_NONE || d->copy_edge < 0 || d->copy_edge > 2))
      return decline("cs-cap-ds-args", d);
   if (n.op == MFWS_OP_HDR_BACKDROP_QUARTER &&
       (!f16 || n.fmt[0] != MFWS_FMT_RGBA16F_RAW || d->blend != MFWS_BLEND_NONE ||
        (d->copy_edge != 0 && d->copy_edge != 1)))
      return decline("hdr-backdrop-args", d);
   if (n.op == MFWS_OP_CS_BLUR &&
       ((d->blend != MFWS_BLEND_NONE && d->blend != MFWS_BLEND_SOVER) ||
        !(d->blur_taps == 0 || (d->blur_taps >= 1 && d->blur_taps <= 8) ||
          (d->blur_taps >= 102 && d->blur_taps <= 164))))
      return decline("cs-blur-args", d);
   if (n.op == MFWS_OP_SDF_OUT && (!f16 || (d->blend != MFWS_BLEND_NONE && d->blend != MFWS_BLEND_SDFU)))
      return decline("sdf-out-target", d);
   if (d->blend == MFWS_BLEND_SDFU && n.op != MFWS_OP_SDF_OUT)
      return decline("sdfu-op", d);
   const uint32_t dbpp = f16 ? 8u : 4u;
   if (!d->dst.handle || !d->dst.va || (dfmt != MFWS_FMT_BGRA8 && dfmt != MFWS_FMT_RGBA8 && !xr && !f16) ||
       d->dst.bpp == 1 || d->dst.width > 8192 || d->dst.height > 8192 || d->dst.pitch < d->dst.width * dbpp ||
       (d->dst.bo_offset & 3u) != 0 ||
       (uint64_t)d->dst.bo_offset + (uint64_t)d->dst.pitch * d->dst.height > d->dst.len ||
       (xr2p && (d->dst.alpha_pitch < d->dst.width ||
                 (uint64_t)d->dst.bo_offset + (uint64_t)d->dst.alpha_off +
                 (uint64_t)d->dst.alpha_pitch * d->dst.height > d->dst.len)))
      return decline("dst-bounds", d);
   /* first, as the sizes below depend on what the batch has uploaded */
   struct read_area area = { 0 };
   if (n.op == MFWS_OP_IMG || n.op == MFWS_OP_BLUR)
      read_area(d, n.op == MFWS_OP_BLUR, &area);
   switch_target_locked(&d->dst, d->tex, ntex, &area);
   if (g_dead)
      return 0;
   uint32_t need_sm = 0, need_lg = 0, draw_upload = 0;
   bool staged[2] = { false, false };
   bool use_big[2] = { false, false };
   bool big_miss = false;
   int nbig = 0;
   for (int t = 0; t < ntex; t++) {
      if (!n.used[t])
         continue;
      const struct mfws_surface *ts = &d->tex[t];
      if (n.op == MFWS_OP_VBLUR && t == 0) {
         if (n.fmt[t] != MFWS_FMT_RGBA32F || ts->width < 2 || ts->height < 2)
            return decline("vblur-sat", d);
      } else {
         if (n.fmt[t] < MFWS_FMT_BGRA8 || n.fmt[t] > MFWS_FMT_X420 || n.fmt[t] == MFWS_FMT_RGBA32F)
            return decline("tex-fmt", d);
         /* Y'CbCr textures are converted only by sample() (the QuartzCore stage inputs); the blur, copy,
          * SDF and glass passes fetch raw texels and must not see them */
         if (mfws_fmt_is_ycc(n.fmt[t]) &&
             !(n.op == MFWS_OP_IMG || n.op == MFWS_OP_MUA || n.op == MFWS_OP_M1A || n.op == MFWS_OP_SHADOW ||
               n.op == MFWS_OP_PNC || n.op == MFWS_OP_BDS || n.op == MFWS_OP_BVC || n.op == MFWS_OP_VCM ||
               n.op == MFWS_OP_LRP || n.op == MFWS_OP_ADD || n.op == MFWS_OP_SPL || n.op == MFWS_OP_S1A))
            return decline("ycc-op", d);
      }
      if (!ts->width || !ts->height || ts->pitch < ts->width * fmt_bpp(n.fmt[t]))
         return decline("tex-dims", d);
      if (ts->handle) {
         if (!ts->va || (ts->bo_offset & 3u) != 0 ||
             (uint64_t)ts->bo_offset + (uint64_t)ts->pitch * ts->height > ts->len)
            return decline("tex-bo-bounds", d);
         if (n.fmt[t] == MFWS_FMT_XR10_2P) {
            if (ts->alpha_pitch < ts->width ||
                (uint64_t)ts->bo_offset + (uint64_t)ts->alpha_off + (uint64_t)ts->alpha_pitch * ts->height > ts->len)
               return decline("xr10-2p-bo-bounds", d);
         }
         if (mfws_fmt_ycc_planes(n.fmt[t]) && !ycc2p_plane1_ok(ts, true))
            return decline("ycc-2p-bo-bounds", d);
         if (ts->handle == d->dst.handle)
            return decline("tex-alias-dst", d); /* sampling the target being drawn */
         if (ts->next_mix > 0.0f &&
             (!ts->normalized || !ts->linear || mfws_fmt_has_plane1(n.fmt[t]) || !ts->next_width || !ts->next_height ||
              ts->next_pitch < ts->next_width * fmt_bpp(n.fmt[t]) || (ts->next_offset & 3u) != 0 ||
              (uint64_t)ts->bo_offset + ts->next_offset + (uint64_t)ts->next_pitch * ts->next_height > ts->len))
            return decline("tex-level-bounds", d);
      } else {
         if (!ts->cpu || (uint64_t)ts->pitch * ts->height > ts->len || ts->next_mix > 0.0f)
            return decline("tex-cpu-bounds", d);
         if (n.fmt[t] == MFWS_FMT_XR10_2P && (!ts->alpha_cpu || ts->alpha_pitch < ts->width))
            return decline("xr10-2p-cpu", d);
         if (mfws_fmt_ycc_planes(n.fmt[t]) && !ycc2p_plane1_ok(ts, false))
            return decline("ycc-2p-cpu", d);
         const uint64_t need = upload_bytes_need(ts, n.fmt[t], NULL, NULL, NULL);
         if (need == 0 || need > BIG_CACHE_MAX)
            return decline("tex-too-big", d);
         staged[t] = true;
         if (need > UPLOAD_LG_SIZE) {
            if (nbig > 0)
               return decline("two-big-tex", d);
            use_big[t] = true;
            nbig++;
            const struct upload_ent *cached = &g_big_cache.snapshot;
            big_miss = !same_source(cached, ts, n.fmt[t]) || !unchanged(cached, ts);
         } else {
            // Reserve both inputs even if a snapshot might survive. The
            // destination switch below can start a new batch with no hits.
            draw_upload += (uint32_t)need;
            if (g_batch.active && find_upload(ts, n.fmt[t])) continue;
            if (need > UPLOAD_SM_CUTOFF)
               need_lg += (uint32_t)need;
            else
               need_sm += (uint32_t)need;
         }
      }
   }
   if (need_sm > UPLOAD_SM_SIZE || need_lg > UPLOAD_LG_SIZE)
      return decline("upload-ring-cap", d);
   /* blend: the TLB (none / src-over / Metal state with add, sub, rsub), else in the shader */
   struct {
      bool custom;
      int f[6];
   } bl = { false, { 0 } };
   int sb = SB_HW, hw = 0;
   const uint8_t *st = d->blend_state;
   if (d->blend == MFWS_BLEND_STATE)
      for (int k = 0; k < 6; k++)
         if (st[k] > ((k % 3) == 2 ? 4 : 10))
            return 0;
   if (xr || (f16 && d->blend != MFWS_BLEND_NONE)) {
      static const int map[] = { SB_REPLACE, SB_SOVER, SB_STATE, SB_PLUSD, SB_VCM, SB_CDG, SB_SDFU, SB_DRK, SB_ADC };
      sb = map[d->blend];
   } else if (f16) {
      sb = SB_HW;
      hw = 0;
   } else if (d->blend == MFWS_BLEND_PLUS_DARKER) {
      sb = SB_PLUSD;
   } else if (d->blend == MFWS_BLEND_VCM) {
      sb = SB_VCM;
   } else if (d->blend == MFWS_BLEND_CDG) {
      sb = SB_CDG;
   } else if (d->blend == MFWS_BLEND_DRK) {
      sb = SB_DRK;
   } else if (d->blend == MFWS_BLEND_ADC) {
      sb = SB_ADC;
   } else if (d->blend == MFWS_BLEND_STATE) {
      bl.custom = true;
      bl.f[0] = v3d_factor(st[0]); bl.f[1] = v3d_factor(st[1]); bl.f[2] = v3d_mode(st[2]);
      bl.f[3] = v3d_factor(st[3]); bl.f[4] = v3d_factor(st[4]); bl.f[5] = v3d_mode(st[5]);
      for (int k = 0; k < 6; k++)
         if (bl.f[k] < 0)
            bl.custom = false;
      if (bl.custom)
         hw = 1;
      else
         sb = SB_STATE; /* min / max: in the shader */
   } else {
      hw = d->blend == MFWS_BLEND_SOVER;
   }
   /* Metal write mask (R 8, G 4, B 2, A 1) -> V3D per-channel disable bits (shader .r = bit 0);
    * BGR10_XR: the shader keeps masked channels, and alpha does not exist */
   const unsigned wm = d->write_mask ? d->write_mask & 15u : 15u;
   uint8_t wdis = (uint8_t)(((wm & 8u) ? 0 : 1) | ((wm & 4u) ? 0 : 2) | ((wm & 2u) ? 0 : 4) | ((wm & 1u) ? 0 : 8));
   if (xr) {
      if (!(wm & ((xr2p || xr1p) ? 15u : 14u)))
         return 1;
      wdis = 0;
   }
   if (wdis == 15)
      return 1; /* nothing written */

   int x0 = d->clip_x0 < 0 ? 0 : d->clip_x0, y0 = d->clip_y0 < 0 ? 0 : d->clip_y0;
   int x1 = d->clip_x1 > (int)d->dst.width ? (int)d->dst.width : d->clip_x1;
   int y1 = d->clip_y1 > (int)d->dst.height ? (int)d->dst.height : d->clip_y1;
   if (x0 >= x1 || y0 >= y1)
      return 1; /* fully clipped: nothing to draw, same as the CPU path */

   /* triangles */
   uint32_t ntri = 0;
   if (d->count >= 3)
      ntri = d->strip ? d->count - 2 : d->count / 3;
   if (!ntri)
      return 1;
   if (ntri > VB_SIZE / (3 * VERTEX_STRIDE))
      return 0;
   const uint32_t vbytes = ntri * 3 * VERTEX_STRIDE;

   uint32_t extra = 0u;
   if (n.op == MFWS_OP_BLUR) {
      extra = (d->blur_div_a ? 1u : 0u) | ((uint32_t)d->blur_sym << 1);
   } else if (n.op == MFWS_OP_VBLUR) {
      const uint32_t div = d->vb[2] == 2.0f ? 2u : d->vb[2] == 1.0f ? 1u : 0u;
      const uint32_t fill = (d->vb[9] > 0.0f || d->vb[10] > 0.0f || d->vb[11] > 0.0f) ? 4u : 0u;
      extra = div | fill;
   } else if (n.op == MFWS_OP_COPY_CLAMP) {
      extra = (uint32_t)(d->copy_edge & 7);
      if (extra == 1 && n.fmt[0] == MFWS_FMT_RGBA16F_RAW && !mfws_off("copytrim") &&
          d->copy_rc[0] == 0 && d->copy_rc[1] == 0 && d->copy_rc[2] == (float)(d->tex[0].width - 1) &&
          d->copy_rc[3] == (float)(d->tex[0].height - 1))
         extra = 5;
   } else if (n.op == MFWS_OP_GLASS_TEX) {
      extra = ((n.in[0] == MFWS_IN_TEX) ? 1u : 0u) | (d->glass_cm_ok ? 2u : 0u) |
              ((d->glass_cm_ok && d->glass_mlc > 0.0f) ? 4u : 0u);
   } else if (n.op == MFWS_OP_CS_CAP_DS) {
      extra = (uint32_t)(d->copy_edge & 3);
   } else if (n.op == MFWS_OP_HDR_BACKDROP_QUARTER) {
      extra = (uint32_t)d->copy_edge;
   } else if (n.op == MFWS_OP_CS_BLUR) {
      const uint32_t bm = d->blur_taps == 0 ? 0u : d->blur_taps <= 8 ? 1u
                        : (((d->blur_taps - 100) & 1) ? 2u : 3u);
      extra = bm | (d->blur_div_a ? 4u : 0u);
   }
   const uint64_t key = KEY(n.op, n.in[0], n.in[1], n.fmt[0], n.used[0] && d->tex[0].linear ? 1 : 0, n.fmt[1],
                            n.used[1] && d->tex[1].linear ? 1 : 0, hw, xr, sb, d->texfn, extra, f16, xr2p, xr1p);
   struct blur_region crop = {0};
   const bool tiled = n.op == MFWS_OP_BLUR && blur_region(d, &crop) &&
                      !(g_batch.active && same_surface(&g_batch.dst, &d->dst) &&
                        (g_batch.ops & (1u << MFWS_OP_BLUR)));
   uint64_t cp_key = 0;
   uint32_t cp_blocks = 0;
   for (int t = 0; t < ntex; t++) {
      const struct mfws_surface *s = &d->tex[t];
      const unsigned id = n.used[t] && s->cparams ? cprog_id(s->cprog) : 0;
      if (id) {
         cp_key |= (uint64_t)id << (t ? 52 : 47) | (uint64_t)(s->cclamp != 0) << (t ? 58 : 57);
         cp_blocks++;
      }
   }
   for (int t = 0; t < ntex; t++) {
      const struct mfws_surface *s = &d->tex[t];
      if (n.used[t] && s->linear && mfws_fmt_ycc_planes(n.fmt[t]) &&
          (s->width < 8 || s->height < 2 || s->c_width < 3 || s->c_height < 3 || !ycc2p_plain(s->ycc) || (s->pitch & 3u) || mfws_off("videofilter")))
         cp_key |= 1ull << 59;
      if (n.used[t] && s->next_mix > 0.0f)
         cp_key |= 1ull << (61 + t);
   }
   const uint32_t param_need = PARAM_STRIDE * (1 + cp_blocks);
   const struct mf_render_pipeline *p = get_pipe(key | cp_key |
                                                 (uint64_t)((f16 && d->unbounded) ? 1u : 0u) << 44 |
                                                 (uint64_t)tiled << 46);
   if (!p)
      return decline("pipe-compile", d);

   /* batch: drain everything before overwriting big_cache; otherwise pipeline asynchronously on v2 */
   bool big_in_use = g_big_cache.used_in_batch;
   for (int i = 0; i < NSUB; i++)
      big_in_use = big_in_use || g_slots[i].used_big_cache;
   if (big_miss && big_in_use) {
      submit_batch_locked(true);
   } else if (g_batch.active && (g_batch.job.color1_store || g_batch.job.has_copy || g_batch.vb_used + vbytes > VB_SIZE ||
                                 g_batch.param_used + param_need > PARAM_SIZE ||
                                 g_batch.upload_sm_used + need_sm > UPLOAD_SM_SIZE ||
                                 g_batch.upload_lg_used + need_lg > UPLOAD_LG_SIZE ||
                                 g_batch.nforeign + 2 > MAX_FOREIGN ||
                                 !mf_job_has_room(&g_batch.job, 1024, 4096) ||
                                 !draw_fits(vbytes, param_need))) {
      submit_batch_locked(false);
   }
   if (g_dead)
      return 0;
   /* clearfold: after the switch above (which may just have held a clear back) */
   pclear_check_draw_locked(&d->dst, d->tex, ntex);
   if (g_dead)
      return 0;
   if (!g_batch.active) {
      if (!begin_locked(&d->dst, MF_LOAD_LOAD, NULL))
         return decline("begin-batch", d);
      /* the target itself is a foreign BO too, so textures never alias it */
   }

   // An entire draw that fits in the smaller ring never needs the 10 MiB
   // allocation. Otherwise retain the per-source split checked above.
   const bool pack_small = draw_upload <= UPLOAD_SM_SIZE - g_batch.upload_sm_used;
   struct mf_bo *tb[2] = { NULL, NULL };
   uint32_t tb_off[2] = { 0, 0 };
   uint32_t tex_pitch[2] = { 0, 0 };
   uint32_t tex_aoff[2] = { 0, 0 };
   uint32_t tex_apitch[2] = { 0, 0 };
   for (int t = 0; t < ntex; t++) {
      if (!n.used[t])
         continue;
      if (use_big[t]) {
         tb[t] = stage_big_cache(&d->tex[t], n.fmt[t], big_miss, &tb_off[t], &tex_pitch[t], &tex_aoff[t],
                                 &tex_apitch[t]);
      } else if (staged[t]) {
         tb[t] = stage_upload(&d->tex[t], n.fmt[t], pack_small, &tb_off[t], &tex_pitch[t], &tex_aoff[t], &tex_apitch[t]);
      } else {
         tb[t] = foreign_bo(&d->tex[t]);
         tb_off[t] = d->tex[t].bo_offset;
         tex_pitch[t] = d->tex[t].pitch;
         tex_aoff[t] = d->tex[t].alpha_off;
         tex_apitch[t] = d->tex[t].alpha_pitch;
      }
      if (!tb[t]) {
         flush_locked();
         return decline("stage-or-foreign", d);
      }
   }

   /* vertices */
   const struct draw_streams streams = draw_streams(vbytes, param_need);
   struct mf_bo *vb = streams.vertex;
   struct mf_bo *params = streams.params;
   const float sx = 2.0f / (float)d->dst.width, sy = 2.0f / (float)d->dst.height;
   float *vp = (float *)((uint8_t *)vb->map + g_batch.vb_used);
   uint32_t nv = 0;
   for (uint32_t t = 0; t < ntri; t++) {
      uint32_t i0, i1, i2;
      if (d->strip) {
         i0 = t; i1 = t + 1; i2 = t + 2;
      } else {
         i0 = t * 3; i1 = i0 + 1; i2 = i0 + 2;
      }
      if (d->vok && (!d->vok[i0] || !d->vok[i1] || !d->vok[i2]))
         continue;
      const uint32_t idx[3] = { i0, i1, i2 };
      for (int k = 0; k < 3; k++) {
         const struct mfws_vertex *v = &d->verts[idx[k]];
         float *o = vp + nv * (VERTEX_STRIDE / 4);
         o[0] = v->x * sx - 1.0f;
         o[1] = 1.0f - v->y * sy;
         o[2] = v->u0; o[3] = v->v0; o[4] = v->u1; o[5] = v->v1;
         o[6] = v->r; o[7] = v->g; o[8] = v->b; o[9] = v->a;
         nv++;
      }
   }
   if (!nv)
      return 1;
   /* scissor = clip window cut down to the vertices' bounding box (+1 px), so
    * the job only loads/stores the tiles it can touch */
   {
      float bx0 = 1e30f, by0 = 1e30f, bx1 = -1e30f, by1 = -1e30f;
      for (uint32_t i = 0; i < d->count; i++) {
         if (d->vok && !d->vok[i])
            continue;
         const struct mfws_vertex *v = &d->verts[i];
         if (v->x < bx0) bx0 = v->x;
         if (v->y < by0) by0 = v->y;
         if (v->x > bx1) bx1 = v->x;
         if (v->y > by1) by1 = v->y;
      }
      if (bx0 - 1.0f > (float)x0) x0 = (int)(bx0 - 1.0f);
      if (by0 - 1.0f > (float)y0) y0 = (int)(by0 - 1.0f);
      if (bx1 + 2.0f < (float)x1) x1 = (int)(bx1 + 2.0f);
      if (by1 + 2.0f < (float)y1) y1 = (int)(by1 + 2.0f);
      if (x0 >= x1 || y0 >= y1)
         return 1;
   }

   /* texture parameters */
   struct draw_params *dp = (struct draw_params *)((uint8_t *)params->map + streams.param_offset);
   memset(dp, 0, PARAM_STRIDE);
   for (int t = 0; t < ntex; t++) {
      if (!n.used[t])
         continue;
      const struct mfws_surface *s = &d->tex[t];
      struct tex_params *tp = &dp->tex[t];
      const uint32_t tw = (n.op == MFWS_OP_VBLUR && t == 0) ? (s->width - 1u) : s->width;
      const uint32_t th = (n.op == MFWS_OP_VBLUR && t == 0) ? (s->height - 1u) : s->height;
      tp->sx = s->normalized ? (float)tw : 1.0f;
      tp->sy = s->normalized ? (float)th : 1.0f;
      tp->fw = (float)tw;
      tp->fh = (float)th;
      tp->w = (int32_t)tw;
      tp->h = (int32_t)th;
      tp->pitch = (int32_t)tex_pitch[t];
      if (s->next_mix > 0.0f) {
         dp->next[t] = (struct level_params){ (int32_t)s->next_width, (int32_t)s->next_height, (int32_t)s->next_pitch,
                                              (int32_t)s->next_offset };
         dp->next_mix[t] = s->next_mix;
      }
      dp->alpha_off[t] = (int32_t)tex_aoff[t];
      dp->alpha_pitch[t] = (int32_t)tex_apitch[t];
      if (mfws_fmt_is_ycc(n.fmt[t]))
         memcpy(dp->ycc[t], s->ycc, sizeof(dp->ycc[t]));
      if (mfws_fmt_ycc_planes(n.fmt[t])) {
         dp->ycc2p[t][0] = (float)s->c_width / (float)s->width;
         dp->ycc2p[t][1] = (float)s->c_height / (float)s->height;
         dp->ycc2p[t][2] = (float)(s->c_width - 1u);
         dp->ycc2p[t][3] = (float)(s->c_height - 1u);
         tp->last2 = (int32_t)(((s->width - 1u) * (n.fmt[t] == MFWS_FMT_X420 ? 2u : 1u)) & ~3u) - 4;
      }
   }
   for (int t = 0, k = 1; t < ntex; t++)
      if (KEY_CPROG(cp_key, t))
         memcpy((uint8_t *)dp + PARAM_STRIDE * k++, d->tex[t].cparams, CPROG_BYTES);
   for (int k = 0; k < 6; k++)
      dp->blend[k] = st[k];
   dp->blend[6] = (int32_t)wm;
   if (n.op == MFWS_OP_BVC || n.op == MFWS_OP_VCM) {
      memcpy(dp->vcm, d->vcm, sizeof(dp->vcm));
      memcpy(dp->vcm_p, d->vcm_p, sizeof(dp->vcm_p));
      dp->vcm_ok = d->vcm_ok != 0;
   }
   if (sb == SB_VCM) {
      memcpy(dp->bvcm, d->bvcm, sizeof(dp->bvcm));
      memcpy(dp->bvcm_p, d->bvcm_p, sizeof(dp->bvcm_p));
      dp->bvcm_ok = d->bvcm_ok != 0;
   }
   memcpy(dp->tf, d->tf, sizeof(dp->tf));
   memcpy(dp->st, d->st, sizeof(dp->st));
   memcpy(dp->glass, d->glass, sizeof(dp->glass));
   dp->glass_ok = d->glass_ok != 0;
   if (n.op == MFWS_OP_GLASS_TEX) {
      memcpy(dp->glass_cm, d->glass_cm, sizeof(dp->glass_cm));
      dp->glass_op = d->glass_op;
      dp->glass_mlc = d->glass_mlc;
      dp->glass_cm_ok = d->glass_cm_ok != 0;
      dp->cs_n = 4;
   }
   if (n.op == MFWS_OP_BLUR || n.op == MFWS_OP_CS_CAP_DS || n.op == MFWS_OP_CS_BLUR) {
      memcpy(dp->blur_off, d->blur_off, sizeof(dp->blur_off));
      memcpy(dp->blur_w, d->blur_w, sizeof(dp->blur_w));
      dp->blur_edr = d->blur_edr;
      if (n.op == MFWS_OP_BLUR) {
         dp->cs_n = d->blur_taps;
      } else if (n.op == MFWS_OP_CS_CAP_DS) {
         dp->cs_n = d->copy_edge == 1 ? 4 : 16;
      } else if (n.op == MFWS_OP_CS_BLUR) {
         dp->cs_outside = d->copy_edge ? 1 : 0;
         if (d->blur_taps >= 1 && d->blur_taps <= 8) {
            dp->cs_n = d->blur_taps * 2;
         } else if (d->blur_taps >= 102) {
            int dn = d->blur_taps - 100;
            dp->cs_n = (dn & 1) ? dn : (dn / 2);
            dp->cs_inv_n2 = 1.0f / (float)(dp->cs_n * dp->cs_n);
         }
      }
   }
   if (n.op == MFWS_OP_VBLUR) {
      memcpy(dp->vb, d->vb, sizeof(dp->vb));
      dp->vb_edr = d->vb_edr;
   }
   if (d->texfn == MFWS_TF_CM4) {
      memcpy(dp->hk, d->hk, 20 * sizeof(float));
   } else if (n.op == MFWS_OP_SDF_OUT || n.op == MFWS_OP_SDF_RIM || n.op == MFWS_OP_SDF_DKF) {
      memcpy(dp->hk, d->hk, sizeof(dp->hk));
      dp->sdf_k = d->sdf_k;
   }
   if (n.op == MFWS_OP_COPY_CLAMP || n.op == MFWS_OP_CS_BLUR || n.op == MFWS_OP_HDR_BACKDROP_QUARTER)
      memcpy(dp->copy_rc, d->copy_rc, sizeof(dp->copy_rc));

   struct mf_draw md;
   memset(&md, 0, sizeof(md));
   struct mf_surface uif;
   if (tiled) {
      /* v1 TFU is synchronous and independent of the v2 CL queue. Wait
       * only for the producer of this source. begin_locked already retired
       * the preceding user of this slot. */
      for (int i = 0; i < NSUB; i++)
         if (g_slots[i].pending && g_slots[i].dst_bo.handle == tb[0]->handle)
            wait_slot_locked(i);
      if (g_dead)
         return 0;
      struct mf_bo **bo = &g_slots[g_cur_slot].blur_uif;
      if (!*bo || (*bo)->size < crop.size) {
         if (*bo)
            mf_bo_destroy(&g_dev, *bo);
         *bo = mf_bo_create_ex(&g_dev, crop.size, "mfws_blur", false);
         if (!*bo)
            return decline("blur-uif-alloc", d);
         (*bo)->no_sync = true;
      }
      struct mf_surface raster;
      struct mf_submit_tfu tfu;
      uint32_t offset = tb_off[0] + crop.y * tex_pitch[0] + crop.x * 8;
      mf_surface_init_raster(&raster, tb[0], offset, crop.w, crop.h, tex_pitch[0], MF_FORMAT_RGBA16F);
      mf_surface_init_uif(&uif, *bo, 0, crop.w, crop.h, MF_FORMAT_RGBA16F);
      if (!mf_tfu_raster_to_uif(&g_dev, &raster, &uif, &tfu) ||
          !g_dev.ops->submit_tfu(g_dev.backend, &tfu))
         return decline("blur-uif-copy", d);
      dp->blur_crop[0] = crop.x; dp->blur_crop[1] = crop.y;
      dp->blur_crop[2] = 1.0f / crop.w; dp->blur_crop[3] = 1.0f / crop.h;
      md.num_textures = 1;
      md.textures[0] = (struct mf_texture_binding){ .surface = &uif, .linear_filter = true, .clamp_to_edge = true };
   }
   md.pipeline = p;
   md.vb.bo = vb;
   md.vb.offset = 0;
   md.vb.stride = VERTEX_STRIDE;
   md.attr_offsets[0] = 0;
   md.attr_offsets[1] = 8;
   md.attr_offsets[2] = 24;
   md.first_vertex = g_batch.vb_used / VERTEX_STRIDE;
   md.vertex_count = nv;
   /* NIR UBO index i is ubo_bo[i] (the compiler reserves unit 0 for plain uniforms) */
   md.ubo_bo[1] = params;
   md.ubo_offset[1] = streams.param_offset;
   md.ubo_bo[2] = tb[0];
   md.ubo_offset[2] = tb_off[0];
   md.ubo_bo[3] = tb[1];
   md.ubo_offset[3] = tb_off[1];
   md.vp_x = 0.0f;
   md.vp_y = 0.0f;
   md.vp_w = (float)d->dst.width;
   md.vp_h = (float)d->dst.height;
   md.has_scissor = true;
   md.write_disable = wdis;
   if (bl.custom) {
      md.blend_custom = true;
      md.blend_src_rgb = (uint8_t)bl.f[0];
      md.blend_dst_rgb = (uint8_t)bl.f[1];
      md.blend_mode_rgb = (uint8_t)bl.f[2];
      md.blend_src_a = (uint8_t)bl.f[3];
      md.blend_dst_a = (uint8_t)bl.f[4];
      md.blend_mode_a = (uint8_t)bl.f[5];
   }
   md.sc_x0 = (uint32_t)x0;
   md.sc_y0 = (uint32_t)y0;
   md.sc_x1 = (uint32_t)x1;
   md.sc_y1 = (uint32_t)y1;
   if (g_batch.hash) {
      const uint64_t what[] = { key, wdis, (uint64_t)(uint32_t)x0 << 32 | (uint32_t)y0,
                                (uint64_t)(uint32_t)x1 << 32 | (uint32_t)y1, nv, bl.custom };
      uint64_t h = tiled ? 0 : hash_bytes(g_batch.hash, what, sizeof(what));
      if (bl.custom && h)
         h = hash_bytes(h, bl.f, sizeof(bl.f));
      for (int t = 0; t < ntex && h; t++) {
         const struct mfws_surface *s = &d->tex[t];
         if (!n.used[t])
            continue;
         if (use_big[t] || (staged[t] ? mfws_fmt_has_plane1(n.fmt[t]) : !s->gen || !s->gpu_clean)) {
            h = 0;
         } else if (staged[t]) {
            for (uint32_t y = 0; y < s->height; y++)
               h = hash_bytes(h, (const uint8_t *)tb[t]->map + tb_off[t] + (size_t)y * tex_pitch[t],
                              (size_t)s->width * fmt_bpp(n.fmt[t]));
         } else {
            const uint64_t source[] = { s->handle, s->va, s->bo_offset, s->gen };
            h = hash_bytes(h, source, sizeof(source));
         }
      }
      if (h) {
         h = hash_bytes(h, vp, (size_t)nv * VERTEX_STRIDE);
         h = hash_bytes(h, dp, param_need);
      }
      g_batch.hash = h;
   }
   if (!mf_job_draw(&g_batch.job, &md)) {
      go_dead("draw encoding failed");
      g_batch.active = false;
      mf_job_destroy(&g_batch.job);
      return 0; /* this draw goes to the CPU; earlier ones in the batch are lost */
   }
   /* opaque: no blending, every channel written, no fragment dropped, and the shader does not read the target */
   cover_locked(d, ntri, hw == 0 && sb == SB_HW && wdis == 0 && !xr &&
                         (n.op == MFWS_OP_COLOR || n.op == MFWS_OP_IMG || n.op == MFWS_OP_COPY_CLAMP) &&
                         n.in[0] != MFWS_IN_DST && n.in[1] != MFWS_IN_DST, x0, y0, x1, y1);
   g_batch.vb_used += nv * VERTEX_STRIDE;
   g_batch.param_used += param_need;
   g_batch.draws++;
   if (n.op == MFWS_OP_BLUR && !(g_batch.ops & (1u << MFWS_OP_BLUR))) {
      float reach = 0.0f;
      for (int k = 0; k < d->blur_taps && k < 8; k++) {
         const float ox = fabsf(d->blur_off[2 * k]) * (float)d->tex[0].width;
         const float oy = fabsf(d->blur_off[2 * k + 1]) * (float)d->tex[0].height;
         reach = fmaxf(reach, fmaxf(ox, oy));
      }
      snprintf(g_batch.blur, sizeof(g_batch.blur), "/b%dx%d:%ux%u:%dx%d:%d/%c%ux%u-g%u-l%u-f%u", d->blur_taps, d->blur_sym,
               d->tex[0].width, d->tex[0].height, x1 - x0, y1 - y0, (int)(reach + 0.5f),
               tiled ? 'T' : 'R', crop.w, crop.h, (unsigned)d->tex[0].gpu_clean,
               (unsigned)d->tex[0].linear, (unsigned)d->tex[0].fmt);
   }
   g_batch.ops |= 1u << (n.op & 31);
   g_stats.draws++;
   g_stats.tris += nv / 3;
   return 1;
}

int
mfws_draw(uint32_t conn, const struct mfws_draw *d)
{
   if (!mfws_enabled())
      return 0;
   pthread_mutex_lock(&g_lock);
   int r = 0;
   if (init_locked(conn))
      r = draw_locked(d);
   if (!r) {
      g_stats.declined++;
      flush_locked();
   }
   pthread_mutex_unlock(&g_lock);
   return r;
}

void
mfws_wrote(uint32_t handle, uint64_t gen)
{
   pthread_mutex_lock(&g_lock);
   if (g_batch.active && g_batch.dst.handle == handle)
      g_batch.gen_after = gen;
   pthread_mutex_unlock(&g_lock);
}

void
mfws_onepass_pair(const struct mfws_surface *src, const struct mfws_surface *bgra)
{
   pthread_mutex_lock(&g_lock);
   uint32_t at = ~0u;
   for (uint32_t i = 0; i < sizeof(g_twins) / sizeof(g_twins[0]); i++)
      if (g_twins[i].bgra.handle && g_twins[i].src.handle == src->handle && g_twins[i].src.va == src->va)
         at = i;
   const bool ok = bgra->handle && (src->fmt == MFWS_FMT_RGBA16F || src->fmt == MFWS_FMT_BGRA8) && bgra->fmt == MFWS_FMT_BGRA8 && bgra->bpp == 4 &&
                   bgra->width == src->width && bgra->height == src->height && bgra->handle != src->handle &&
                   (uint64_t)bgra->bo_offset + (uint64_t)bgra->pitch * bgra->height <= bgra->len;
   if (ok) {
      if (at == ~0u)
         at = g_twin_next++ % (sizeof(g_twins) / sizeof(g_twins[0]));
      g_twins[at].src = *src;
      g_twins[at].bgra = *bgra;
   }
   pthread_mutex_unlock(&g_lock);
}

void
mfws_onepass_forget(uint32_t bgra_handle)
{
   pthread_mutex_lock(&g_lock);
   if (g_inited)
      unpark_locked();
   if (g_inited && g_batch.active && (g_batch.job.color1_out || g_batch.job.has_copy) &&
       g_batch.twin_bo.handle == bgra_handle)
      flush_locked(); /* its job names the memory that is about to go */
   for (uint32_t i = 0; i < sizeof(g_twins) / sizeof(g_twins[0]); i++)
      if (g_twins[i].bgra.handle == bgra_handle)
         memset(&g_twins[i], 0, sizeof(g_twins[i]));
   pthread_mutex_unlock(&g_lock);
}

/* The BGRA8 tiles in the tile buffer are what the display reads: write them to both surfaces. */
static int
copy_locked(const struct mfws_surface *src, uint32_t bgra_handle, int (*rects)[4], int n)
{
   if (!g_inited || g_dead || !g_batch.active || !g_batch.draws || n <= 0 || n > 96 || !same_surface(&g_batch.dst, src))
      return 0;
   const struct mfws_surface *twin = twin_of(src);
   if (!twin || twin->handle != bgra_handle)
      return 0;
   struct mf_rect touch[96];
   for (int i = 0; i < n; i++)
      touch[i] = (struct mf_rect){ rects[i][0], rects[i][1], rects[i][2], rects[i][3] };
   struct mf_surface copy;
   twin_surface_locked(twin, &copy);
   if (!mf_job_copy(&g_batch.job, &copy, touch, (uint32_t)n))
      return 0;
   g_batch.ops |= 1u << 31;
   return 1;
}

/* 'bgra' gets the tiles around 'rects' from 'src', which holds the whole picture. They only pass through the
 * tile buffer: no shader runs, and the old contents of 'bgra' are not read. */
static int
copy_tiles_locked(const struct mfws_surface *src, const struct mfws_surface *bgra, int (*rects)[4], int n)
{
   if (!g_inited || g_dead || n <= 0 || n > 96 || src->fmt != MFWS_FMT_BGRA8 ||
       bgra->fmt != MFWS_FMT_BGRA8 || src->width != bgra->width || src->height != bgra->height ||
       !src->handle || !bgra->handle || src->handle == bgra->handle || mfws_off("tilecopy"))
      return 0;
   struct mf_rect touch[96];
   for (int i = 0; i < n; i++)
      touch[i] = (struct mf_rect){ rects[i][0], rects[i][1], rects[i][2], rects[i][3] };
   unpark_locked();
   pclear_submit_locked();
   (void)submit_batch_locked(false);
   if (g_dead || g_pclear.active || !begin_locked(src, MF_LOAD_LOAD, NULL))
      return 0;
   struct mf_surface copy;
   twin_surface_locked(bgra, &copy);
   if (!mf_job_copy_only(&g_batch.job, &copy, touch, (uint32_t)n)) {
      g_batch.active = false;
      memset(&g_batch.twin_bo, 0, sizeof(g_batch.twin_bo));
      mf_job_destroy(&g_batch.job);
      return 0;
   }
   g_batch.draws = 1;   /* the batch has work */
   g_batch.ops |= 1u << 31;
   return 1;
}

int
mfws_copy_tiles(const struct mfws_surface *src, const struct mfws_surface *bgra, int (*rects)[4], int n)
{
   pthread_mutex_lock(&g_lock);
   const int r = copy_tiles_locked(src, bgra, rects, n);
   pthread_mutex_unlock(&g_lock);
   return r;
}

static int
onepass_locked(const struct mfws_surface *src, uint32_t bgra_handle, int (*rects)[4], int n)
{
   if (!g_inited || g_dead || !g_batch.active || !g_batch.job.color1_out || g_batch.job.color1_store || n <= 0 || n > 96 ||
       !same_surface(&g_batch.dst, src) || g_batch.twin_bo.handle != bgra_handle || mfws_off("onepass") || g_batch.vb_used + 6 * VERTEX_STRIDE > VB_SIZE ||
       g_batch.param_used + PARAM_STRIDE > PARAM_SIZE || !mf_job_has_room(&g_batch.job, 1024, 4096) ||
       !draw_fits(6 * VERTEX_STRIDE, PARAM_STRIDE))
      return 0;
   const struct mf_render_pipeline *p = get_pipe(KEY_ONEPASS);
   if (!p)
      return 0;
   /* One rectangle over the whole surface: every tile this job renders, for whatever reason, gets the copy. Which
    * tiles that are is decided by the draws before it and by 'rects'. */
   const struct draw_streams streams = draw_streams(6 * VERTEX_STRIDE, PARAM_STRIDE);
   struct mf_bo *vb = streams.vertex;
   float *o = (float *)((uint8_t *)vb->map + g_batch.vb_used);
   memset(o, 0, 6 * VERTEX_STRIDE);
   static const float xy[6][2] = { { -1, 1 }, { 1, 1 }, { -1, -1 }, { 1, 1 }, { 1, -1 }, { -1, -1 } };
   for (int i = 0; i < 6; i++)
      memcpy(o + i * (VERTEX_STRIDE / 4), xy[i], sizeof(xy[i]));
   struct mf_draw md;
   memset(&md, 0, sizeof(md));
   md.pipeline = p;
   md.vb.bo = vb;
   md.vb.stride = VERTEX_STRIDE;
   md.attr_offsets[1] = 8;
   md.attr_offsets[2] = 24;
   md.first_vertex = g_batch.vb_used / VERTEX_STRIDE;
   md.vertex_count = 6;
   md.ubo_bo[1] = streams.params;
   md.ubo_offset[1] = streams.param_offset;
   md.vp_w = (float)src->width;
   md.vp_h = (float)src->height;
   md.has_scissor = true;
   md.sc_x1 = src->width;
   md.sc_y1 = src->height;
   if (!mf_job_draw(&g_batch.job, &md)) {
      go_dead("draw encoding failed");
      g_batch.active = false;
      mf_job_destroy(&g_batch.job);
      return 0;
   }
   struct mf_rect touch[96];
   for (int i = 0; i < n; i++)
      touch[i] = (struct mf_rect){ rects[i][0], rects[i][1], rects[i][2], rects[i][3] };
   mf_job_cover(&g_batch.job, touch, (uint32_t)n, NULL, 0);
   g_batch.job.color1_store = true;
   g_batch.vb_used += 6 * VERTEX_STRIDE;
   g_batch.param_used += PARAM_STRIDE;
   g_batch.draws++;
   g_batch.ops |= 1u << 31;
   g_stats.draws++;
   g_stats.tris += 2;
   return 1;
}

int
mfws_onepass(const struct mfws_surface *src, uint32_t bgra_handle, int (*rects)[4], int n)
{
   pthread_mutex_lock(&g_lock);
   unpark_locked();
   const int r = src->fmt == MFWS_FMT_BGRA8 ? copy_locked(src, bgra_handle, rects, n)
                                             : onepass_locked(src, bgra_handle, rects, n);
   pthread_mutex_unlock(&g_lock);
   return r;
}

int
mfws_clear(uint32_t conn, const struct mfws_surface *dst, const float rgba[4])
{
   if (!mfws_enabled() || !dst || !rgba || !dst->width || !dst->height)
      return 0;
   float c[4];
   for (int i = 0; i < 4; i++)
      c[i] = rgba[i] < 0.0f ? 0.0f : (rgba[i] > 1.0f ? 1.0f : rgba[i]);
   const int dfmt = dst->fmt;
   const bool f16_zero = dfmt == MFWS_FMT_RGBA16F && c[0] == 0.0f && c[1] == 0.0f && c[2] == 0.0f && c[3] == 0.0f;
   const bool all_zero = c[0] == 0.0f && c[1] == 0.0f && c[2] == 0.0f && c[3] == 0.0f;
   if (dfmt == MFWS_FMT_RG16U && !all_zero)
      return 0; /* only zero clears for unsigned integer targets */
   const bool can_hw_clear = dfmt == MFWS_FMT_BGRA8 || dfmt == MFWS_FMT_RGBA8 || f16_zero ||
                             dfmt == MFWS_FMT_RG16U;
   const uint32_t dbpp = dfmt == MFWS_FMT_RGBA16F ? 8u : 4u;
   if (can_hw_clear && dst->handle && dst->va && dst->bpp != 1 && dst->width <= 8192 && dst->height <= 8192 &&
       dst->pitch >= dst->width * dbpp && (dst->bo_offset & 3u) == 0 &&
       (uint64_t)dst->bo_offset + (uint64_t)dst->pitch * dst->height <= dst->len) {
      pthread_mutex_lock(&g_lock);
      if (init_locked(conn)) {
         switch_target_locked(dst, NULL, 0, NULL);
         if (g_batch.active && g_batch.draws > 0)
            submit_batch_locked(false);
         if (!g_dead && !g_batch.active && begin_locked(dst, MF_LOAD_CLEAR, c)) {
            g_stats.draws++;
            g_stats.hw_clears++;
            pthread_mutex_unlock(&g_lock);
            return 1;
         }
         if (!g_dead && g_batch.active && same_surface(&g_batch.dst, dst) && g_batch.draws == 0) {
            g_batch.job.load = MF_LOAD_CLEAR;
            g_batch.job.render_bbox_only = false;
            memcpy(g_batch.job.clear_color, c, sizeof(c));
            g_stats.draws++;
            g_stats.hw_clears++;
            pthread_mutex_unlock(&g_lock);
            return 1;
         }
      }
      pthread_mutex_unlock(&g_lock);
   }
   const float w = (float)dst->width, h = (float)dst->height;
   const struct mfws_vertex v[6] = {
      { 0.0f, 0.0f, 0, 0, 0, 0, c[0], c[1], c[2], c[3] },
      { w,    0.0f, 0, 0, 0, 0, c[0], c[1], c[2], c[3] },
      { 0.0f, h,    0, 0, 0, 0, c[0], c[1], c[2], c[3] },
      { w,    0.0f, 0, 0, 0, 0, c[0], c[1], c[2], c[3] },
      { w,    h,    0, 0, 0, 0, c[0], c[1], c[2], c[3] },
      { 0.0f, h,    0, 0, 0, 0, c[0], c[1], c[2], c[3] },
   };
   struct mfws_draw d;
   memset(&d, 0, sizeof(d));
   d.dst = *dst;
   d.op = MFWS_OP_COLOR;
   d.blend = MFWS_BLEND_NONE;
   d.write_mask = 15;
   d.clip_x0 = 0;
   d.clip_y0 = 0;
   d.clip_x1 = (int)dst->width;
   d.clip_y1 = (int)dst->height;
   d.verts = v;
   d.count = 6;
   return mfws_draw(conn, &d);
}

static bool
zero_color(const float c[4])
{
   return c[0] == 0.0f && c[1] == 0.0f && c[2] == 0.0f && c[3] == 0.0f;
}

int
mfws_take_clear(const struct mfws_surface *dst)
{
   if (!g_inited || !dst || !dst->handle)
      return 0;
   bool taken = false;
   pthread_mutex_lock(&g_lock);
   if (g_dead) {
      /* nothing is held */
   } else if (g_pclear.active && same_surface(dst, &g_pclear.dst) && zero_color(g_pclear.color)) {
      g_pclear.active = false;
      taken = true;
   } else if (g_batch.active && g_batch.draws == 0 && g_batch.job.load == MF_LOAD_CLEAR &&
              same_surface(dst, &g_batch.dst) && zero_color(g_batch.job.clear_color)) {
      g_batch.active = false;
      g_big_cache.used_in_batch = false;
      mf_job_destroy(&g_batch.job);
      taken = true;
   }
   pthread_mutex_unlock(&g_lock);
   return taken;
}

int
mfws_submit_async(void)
{
   if (!g_inited)
      return 0;
   pthread_mutex_lock(&g_lock);
   /* Keep g_batch open across endEncoding so consecutive encoders targeting the same surface
    * (e.g. WindowServer's 6-12 back-to-back load=1 passes on the 1920x1080 display surface)
    * fuse into one V3D tile-binning job. Target switches still submit asynchronously inside
    * draw_locked(), and CPU accesses / commit call mfws_flush(). */
   int pending = 0;
   if (!g_dead) {
      if (g_batch.active || g_parked.active) {
         g_stats.fused_encs++;
         pending = 1;
      } else if (g_pclear.active) {
         pending = 1;
      } else {
         for (int i = 0; i < NSUB; i++)
            if (g_slots[i].pending)
               pending = 1;
      }
   }
   pthread_mutex_unlock(&g_lock);
   return pending;
}

/* overlap: hand everything drawn so far to the GPU without waiting. Returns the number of the last job
 * (0: it has to be waited for with mfws_flush). Its slot stays pending, so every later flush still waits for it. */
uint64_t
mfws_submit_nowait(void)
{
   if (!g_inited)
      return 0;
   uint64_t seq = 0;
   pthread_mutex_lock(&g_lock);
   unpark_locked();
   if (!g_dead && has_async_v2() && g_batch.active && !g_pclear.active) {
      submit_batch_locked(false);
      const struct sub_slot *sl = &g_slots[g_last_slot];
      if (!g_dead && !g_pclear.active && sl->pending)
         seq = sl->seqno;
   }
   pthread_mutex_unlock(&g_lock);
   return seq;
}

/* Waits for a job without holding up other threads that draw. On failure *fault (optional)
 * says why, as a PectinJobFault. */
int
mfws_wait_job(uint64_t seq, uint32_t *fault)
{
   struct mf_iokit *k = (struct mf_iokit *)g_dev.backend;
   const int ok = mf_iokit_wait_seqno(k, seq);
   if (fault)
      *fault = ok ? PECTIN_FAULT_NONE : k->last_fault;
   return ok;
}

void
mfws_flush(void)
{
   if (!g_inited)
      return;
   const uint64_t t0 = mf_perf_now_ns();
   pthread_mutex_lock(&g_lock);
   const bool had_work = flush_locked();
   pthread_mutex_unlock(&g_lock);
   mf_perf_record_flush((uintptr_t)__builtin_extract_return_addr(__builtin_return_address(0)),
                        mf_perf_now_ns() - t0, had_work);
}

static void
submit_open_locked(void)
{
   if (!has_async_v2()) {
      flush_locked();
   } else {
      pclear_submit_locked();
      g_pclear_submitting = true;   /* a clear that is still open goes out too */
      submit_batch_locked(false);
      g_pclear_submitting = false;
   }
}

static void
submit_locked(void)
{
   unpark_locked();
   submit_open_locked();
}

void
mfws_submit(void)
{
   if (!g_inited)
      return;
   pthread_mutex_lock(&g_lock);
   submit_locked();
   pthread_mutex_unlock(&g_lock);
}

void
mfws_submit_others(const struct mfws_surface *dst)
{
   if (!g_inited)
      return;
   pthread_mutex_lock(&g_lock);
   unpark_locked();
   if (g_pclear.active || !g_batch.active || !same_surface(&g_batch.dst, dst))
      submit_locked();
   pthread_mutex_unlock(&g_lock);
}

void
mfws_submit_before(struct mfws_ref dst, uint64_t pixels, const struct mfws_ref *reads, unsigned n)
{
   if (!g_inited)
      return;
   pthread_mutex_lock(&g_lock);
   if (g_parked.active ? batch_lets_pass(&g_parked, dst, reads, n, NULL) : park_locked(dst, pixels, reads, n, NULL))
      submit_open_locked();
   else
      submit_locked();
   pthread_mutex_unlock(&g_lock);
}

static int
call_locked(const struct mfws_surface *dst, struct mf_job *part, uint64_t *receipt)
{
   if (!g_inited || g_dead)
      return 0;
   unpark_locked();
   if (g_pclear.active || !g_batch.active || !same_surface(&g_batch.dst, dst) || g_batch.nparts == MAX_PARTS ||
       !mf_job_call(&g_batch.job, part)) {
      submit_locked();
      if (g_dead || !begin_locked(dst, MF_LOAD_LOAD, NULL))
         return 0;
      if (!mf_job_call(&g_batch.job, part)) {
         g_batch.active = false;
         mf_job_destroy(&g_batch.job);
         return 0;
      }
   }
   g_batch.receipts[g_batch.nparts++] = receipt;
   g_batch.draws += part->draw_count;
   g_batch.ops |= 1u << 30;
   return 1;
}

int
mfws_call(const struct mfws_surface *dst, struct mf_job *part, uint64_t *receipt)
{
   pthread_mutex_lock(&g_lock);
   const int r = call_locked(dst, part, receipt);
   pthread_mutex_unlock(&g_lock);
   return r;
}

/* Switch word in pectin_off: "clearkeep" makes this an ordinary mfws_flush again. */
void
mfws_flush_for(const uint32_t *handles, unsigned n)
{
   if (!g_inited)
      return;
   if (mfws_off("clearkeep")) {
      mfws_flush();
      return;
   }
   const uint64_t t0 = mf_perf_now_ns();
   pthread_mutex_lock(&g_lock);
   unpark_locked();
   bool had_work = submit_batch_locked(false); /* a batch that only clears becomes the held clear */
   bool hit = false;
   for (unsigned i = 0; i < n && g_pclear.active; i++)
      hit = hit || handles[i] == g_pclear.dst.handle;
   if (hit) {
      pclear_submit_locked();
      had_work = true;
   }
   for (int k = 0; k < NSUB; k++)
      had_work = had_work || g_slots[k].pending;
   wait_all_locked();
   pthread_mutex_unlock(&g_lock);
   mf_perf_record_flush((uintptr_t)__builtin_extract_return_addr(__builtin_return_address(0)),
                        mf_perf_now_ns() - t0, had_work);
}

const char *
mfws_stats(void)
{
   static char buf[256];
   snprintf(buf, sizeof(buf), "mfws %s: %llu GPU draws (%llu tris, %llu hwclr) in %llu jobs (%llu fused), "
            "%llu declined, %llu failures, submit %llu us (sub %llu + wait %llu)",
            g_dead ? "OFF" : "on", (unsigned long long)g_stats.draws, (unsigned long long)g_stats.tris,
            (unsigned long long)g_stats.hw_clears, (unsigned long long)g_stats.batches,
            (unsigned long long)g_stats.fused_encs, (unsigned long long)g_stats.declined,
            (unsigned long long)g_stats.failures, (unsigned long long)g_stats.submit_us,
            (unsigned long long)g_stats.sub_us, (unsigned long long)g_stats.wait_us);
   return buf;
}

/* mfws.c - see mfws.h. */
#include "mfws.h"

#include <math.h>
#include <pthread.h>
#include <dlfcn.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/stat.h>

#include "mfv3d.h"
#include "mfv3d_iokit.h"
#include "mfws_capture.h"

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
#define MAX_FOREIGN 40              /* textures + target per batch (job limit is 64 BOs) */
#define MAX_PIPES 1024
#define NSUB 4                      /* quad-buffered submission slots for uAPI v2 cross-encoder async pipelining */

/* ---- state ------------------------------------------------------------------ */

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static int g_env = -1;              /* PECTIN_WS_GPU */
static bool g_inited, g_dead;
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

static struct {
   bool active;
   struct mfws_surface dst;
   struct mf_bo dst_bo;
   struct mf_surface surf;
   struct mf_bo twin_bo;                /* onepass: the BGRA copy of dst, RT1 */
   struct mf_job job;
   struct mf_bo foreign[MAX_FOREIGN];
   uint64_t foreign_gen[MAX_FOREIGN];   /* 2z22b synctrack: content generation sampled (0 = unknown/mixed) */
   uint32_t nforeign;
   uint32_t vb_used, param_used;
   uint32_t upload_sm_used, upload_lg_used;
   struct upload_ent uploads[MAX_UPLOADS];
   uint32_t nuploads;
   uint32_t draws;
   uint32_t ops;   /* perf: bit MFWS_OP_* of each kind of draw in the batch */
   char blur[80];  /* perf: the batch's first MFWS_OP_BLUR draw (taps, sym, source, area, reach) */
} g_batch;

struct sub_slot {
   struct mf_job_pool pool;
   struct mf_bo *blur_uif;  /* reused only after wait_slot_locked */
   struct mf_bo *compact, *vb, *params, *upload_sm, *upload_lg;
   bool upload_sm_tried, upload_lg_tried;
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
static int g_cur_slot;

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
   return g_env && !g_dead;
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

/* 2z22b live A/B switches: whole words in /private/tmp/pectin_off (the file the plug-in's own switches
 * use), read again at most every half second. Each word turns one 2z22 change off:
 *   tilecover  a pass that loads its target loads and stores its draws' whole bounding box again
 *   videofilter  a film's texels each read their own luma and chroma again
 *   onepass    the display's BGRA copy is made by a second job again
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
go_dead(const char *why)
{
   g_stats.failures++;
   if (g_stats.failures >= 4) {
      g_dead = true;
      logf_("mfws: %s (failure #%llu) - GPU path disabled for this process", why,
            (unsigned long long)g_stats.failures);
   } else {
      logf_("mfws: %s (failure #%llu, continuing after GPU reset)", why,
            (unsigned long long)g_stats.failures);
   }
}

#define MFWS_NIR_OPTIONS mf_nir_options(&g_dev)
#include "mfws_shaders.inc"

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

/* ---- 2z22b clearfold: a clear-only job becomes the clear of the next pass on its target ----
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
} g_pclear;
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

static bool
submit_batch_locked(bool wait_all)
{
   if (!wait_all && g_batch.active && g_batch.draws == 0 && g_batch.job.load == MF_LOAD_CLEAR &&
       !g_pclear.active && !g_pclear_submitting && g_batch.dst.handle && !mfws_off("clearfold")) {
      g_pclear.active = true;
      g_pclear.dst = g_batch.dst;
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
      if (g_batch.draws == 0 && g_batch.job.load != MF_LOAD_CLEAR) {
         mf_job_destroy(&g_batch.job);
      } else {
         struct mf_submit_cl sub;
         const struct mf_job *jb = &g_batch.job;
         const uint64_t target_px = (uint64_t)jb->width * jb->height;
         const uint64_t render_px = mf_job_render_px(jb);
         const int job_load = (int)jb->load;
         mf_perf_record_job(target_px, render_px, job_load);
         if (!mf_job_end(&g_batch.job, &sub)) {
            mf_job_destroy(&g_batch.job);
            go_dead("job encoding overflowed");
         } else {
            mf_job_destroy(&g_batch.job);
            if (has_async_v2()) {
               struct mf_iokit *kio = (struct mf_iokit *)g_dev.backend;
               /* Keep GPU-only producers pending until slot reuse or flush. */
               for (int k = 0; k < NSUB; k++) {
                  const int idx = (g_cur_slot + k) % NSUB;
                  const struct sub_slot *slot = &g_slots[idx];
                  if (slot->pending && mf_render_needs_wait(&sub, &slot->dst_bo, slot->need_post_sync))
                     wait_slot_locked(idx);
               }
               if (!g_dead) {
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
                     synced_record_locked();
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
                     const int idx = g_cur_slot;
                     g_cur_slot = (g_cur_slot + 1) % NSUB;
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
   if (dst->fmt != MFWS_FMT_RGBA16F || !dst->handle || mfws_off("onepass"))
      return NULL;
   for (uint32_t i = 0; i < sizeof(g_twins) / sizeof(g_twins[0]); i++)
      if (g_twins[i].bgra.handle && same_surface(&g_twins[i].src, dst))
         return &g_twins[i].bgra;
   return NULL;
}

static bool
begin_locked(const struct mfws_surface *dst, enum mf_load_action load, const float clear_rgba[4])
{
   /* 2z22b clearfold: a pass on the held clear's surface starts with that clear (a load becomes it,
    * a new clear replaces it); a pass on another part of its BO lets it go first */
   float held[4];
   if (g_pclear.active && same_surface(dst, &g_pclear.dst)) {
      g_pclear.active = false;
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
   const struct mfws_surface *twin = twin_of(dst);
   if (twin) {
      memset(&g_batch.twin_bo, 0, sizeof(g_batch.twin_bo));
      g_batch.twin_bo.handle = twin->handle;
      g_batch.twin_bo.offset = twin->va;
      g_batch.twin_bo.size = twin->len;
      g_batch.twin_bo.no_sync = twin->gpu_clean != 0;
      g_batch.twin_bo.no_post_sync = twin->no_post_sync != 0;
      g_batch.twin_bo.client_mapped = true;
      snprintf(g_batch.twin_bo.name, sizeof(g_batch.twin_bo.name), "ws_bgra");
      mf_surface_init_raster(&surf1, &g_batch.twin_bo, twin->bo_offset, twin->width, twin->height, twin->pitch,
                             MF_FORMAT_BGRA8_UNORM);
   }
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
   g_batch.nforeign = 0;
   g_batch.vb_used = g_batch.param_used = 0;
   g_batch.upload_sm_used = g_batch.upload_lg_used = 0;
   g_batch.nuploads = 0;
   g_batch.draws = 0;
   g_batch.ops = 0;
   g_batch.blur[0] = 0;
   return true;
}

/* ---- 2z22b synctrack: textures already cache-synced at their current content ----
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

/* a sampled texture needs no pre-sync: GPU-clean, or already synced at this content (2z22b) */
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
      if (!sl->upload_lg_tried) {
         sl->upload_lg_tried = true;
         sl->upload_lg = mf_bo_create(&g_dev, UPLOAD_LG_SIZE, "mfws_upload_lg");
         if (!sl->upload_lg)
            logf_("mfws: large upload BO (%u bytes) alloc failed", UPLOAD_LG_SIZE);
      }
      return sl->upload_lg;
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

/* ---- draw capture (mfws_capture.h) ---------------------------------------------- */
static struct {
   bool armed, have;          /* draw_locked records the draw it queues while armed */
   uint64_t key;
   struct stage_draw n;
   uint32_t param_bytes;
   uint8_t params[3 * PARAM_STRIDE];
   int sc[4];
   unsigned wm;
   uint32_t ntri, verts_cap;
   float *verts;
   int left, stride, count;   /* draws still to write, every stride-th, draws seen */
   uint32_t seq;
   uint64_t check_us;
   struct stat done_st; /* the trigger file as it was when its capture finished (rename is not allowed: sticky /tmp) */
} g_cap; /* under g_lock */

static void
cap_record_locked(uint64_t key, const struct stage_draw *n, const void *dp, uint32_t param_bytes, const struct mfws_draw *d,
                  uint32_t ntri, int x0, int y0, int x1, int y1, unsigned wm)
{
   const uint32_t need = ntri * 3 * MFWS_CAP_VERTEX_FLOATS;
   if (need > g_cap.verts_cap) {
      float *v = realloc(g_cap.verts, need * sizeof(float));
      if (!v)
         return;
      g_cap.verts = v;
      g_cap.verts_cap = need;
   }
   g_cap.key = key;
   g_cap.n = *n;
   g_cap.param_bytes = param_bytes < sizeof(g_cap.params) ? param_bytes : (uint32_t)sizeof(g_cap.params);
   memcpy(g_cap.params, dp, g_cap.param_bytes);
   g_cap.sc[0] = x0; g_cap.sc[1] = y0; g_cap.sc[2] = x1; g_cap.sc[3] = y1;
   g_cap.wm = wm;
   g_cap.ntri = 0;
   for (uint32_t t = 0; t < ntri; t++) {
      const uint32_t i0 = d->strip ? t : t * 3;
      const uint32_t idx[3] = { i0, i0 + 1, i0 + 2 };
      if (d->vok && (!d->vok[idx[0]] || !d->vok[idx[1]] || !d->vok[idx[2]]))
         continue;
      for (int k = 0; k < 3; k++) {
         const struct mfws_vertex *v = &d->verts[idx[k]];
         float *o = g_cap.verts + (g_cap.ntri * 3 + k) * MFWS_CAP_VERTEX_FLOATS;
         o[0] = v->x; o[1] = v->y; o[2] = v->u0; o[3] = v->v0; o[4] = v->u1; o[5] = v->v1;
         o[6] = v->r; o[7] = v->g; o[8] = v->b; o[9] = v->a;
      }
      g_cap.ntri++;
   }
   g_cap.have = true;
}

/* RX 580 compositing (mfws.h). */
static void cap_sync_locked(uint32_t handle);
static int (*g_rx_fn)(const struct mfws_rx_draw *);
static struct {
   bool on, any; /* any: the RX 580 may hold VRAM copies (or pending work) */
   bool bypass;  /* draw_locked again on the V3D after the RX 580 refused a draw it had accepted */
   bool allsync; /* /private/tmp/pectin_ws_rx_allsync: mfws_flush_rw syncs every copy as a writer (A/B) */
   bool air;     /* /private/tmp/pectin_ws_rx_air: QuartzCore AIR draws on the card too (mfws_rx_air) */
   bool scanout; /* /private/tmp/pectin_ws_rx_scanout: the desktop goes to the card's display (mfws_rx_scanout) */
   uint64_t scan_frames, scan_declined, scan_us;
   uint64_t air_draws, air_declined, air_us;
   uint64_t check_us, last_log_us;
   uint64_t draws, declined, failed, us, drain_us, px, syncs, sync_us;
   float *rec;
   uint32_t rec_cap; /* floats */
   const char *no_why; /* why rx_draw_locked left the last draw to the V3D (the "rx lost by" log) */
   uint64_t staged;    /* draws that read a staged (CPU) texture in place and waited for the card */
   uint64_t clears_on_card;     /* clears of surfaces the card held the latest pixels of, drawn there */
   uint64_t staged_copied, staged_bytes; /* staged textures copied with their draw instead */
} g_rx; /* under g_lock */
/* /private/tmp/pectin_ws_rx_stage_inplace: staged textures are read in place again (A/B) */
static bool g_rx_stage_inplace;
static bool g_rx_clear_v3d; /* /private/tmp/pectin_ws_rx_clear_v3d: clears always on the V3D (A/B) */
/* /private/tmp/pectin_ws_rx_syncall: every BO of an AIR draw is cache-synced before it (A/B) */
static bool g_rx_syncall;

/* Clean CPU cache lines to RAM: the RX 580 reads Pi RAM over PCIe without snooping them */
static void
cpu_clean_range(const void *p, uint32_t len)
{
#if defined(__aarch64__)
   for (uintptr_t a = (uintptr_t)p & ~(uintptr_t)63, end = (uintptr_t)p + len; a < end; a += 64)
      __asm__ volatile("dc cvac, %0" ::"r"(a) : "memory");
   __asm__ volatile("dsb sy" ::: "memory");
#else
   (void)p;
   (void)len;
#endif
}

/* "what +0xOFFSET": a writer sync's reason with its caller (offset in the caller's image, for atos -l 0), interned */
static const char *
rx_why_at(const char *what, const void *ra)
{
   static struct { const char *what; uintptr_t off; char s[64]; } t[48];
   Dl_info di;
   uintptr_t off = (uintptr_t)ra;
   if (dladdr(ra, &di) && di.dli_fbase)
      off -= (uintptr_t)di.dli_fbase;
   for (unsigned i = 0; i < 48; i++) {
      if (!t[i].what) {
         t[i].what = what;
         t[i].off = off;
         snprintf(t[i].s, sizeof(t[i].s), "%s +0x%lx", what, (unsigned long)off);
         return t[i].s;
      }
      if (t[i].what == what && t[i].off == off)
         return t[i].s;
   }
   return what;
}

void
mfws_rx_note_gen(uint32_t handle, uint64_t gen)
{
   pthread_mutex_lock(&g_lock);
   if (g_rx.any && g_rx_fn && handle) {
      struct mfws_rx_draw r = { .op = MFWS_RX_NOTE };
      r.handle[2] = handle;
      r.gen[2] = gen;
      g_rx_fn(&r);
   }
   pthread_mutex_unlock(&g_lock);
}

/* polaris_rx.inc's log lines, into mfws's log (any thread) */
int
mfws_rx_logf(const char *fmt, ...)
{
   if (!g_log)
      return 0;
   va_list ap;
   va_start(ap, fmt);
   vfprintf(g_log, fmt, ap);
   va_end(ap);
   fputc('\n', g_log);
   fflush(g_log);
   return 1;
}

static void (*volatile g_rx_drain)(void);

void
mfws_set_rx_drain(void (*fn)(void))
{
   g_rx_drain = fn;
}

void
mfws_set_rx(int (*fn)(const struct mfws_rx_draw *))
{
   pthread_mutex_lock(&g_lock);
   g_rx_fn = fn;
   pthread_mutex_unlock(&g_lock);
}

/* Before anything but the RX 580 touches these surfaces (all if n == 0): its VRAM copies go back to Pi
 * RAM, it stops reading them there, and with drop the copies are forgotten. Unless the caller only reads
 * them (reads), the copies' contents are forgotten too: the writer changes Pi RAM before the surface's
 * generation changes. */
static void
rx_sync_locked(const uint32_t *handles, unsigned n, bool drop, int reads, const char *why)
{
   if (!g_rx.any || !g_rx_fn)
      return;
   struct mfws_rx_draw r = { .op = MFWS_RX_SYNC, .handles = handles, .nhandles = n, .drop = drop, .reads = reads,
                             .why = why };
   const uint64_t t0 = now_us();
   g_rx_fn(&r);
   g_rx.sync_us += now_us() - t0;
   g_rx.syncs++;
   if (!n && drop)
      g_rx.any = false;
}

static bool
rx_poll_locked(void)
{
   const uint64_t now = now_us();
   if (!g_rx.check_us || now - g_rx.check_us > 500000u) {
      g_rx.check_us = now;
      struct stat st;
      const bool on = g_rx_fn && stat("/private/tmp/pectin_ws_rx", &st) == 0;
      if (on != g_rx.on)
         logf_("mfws: RX 580 compositing %s", on ? "on" : "off");
      g_rx.on = on;
      const bool all = on && stat("/private/tmp/pectin_ws_rx_allsync", &st) == 0;
      if (all != g_rx.allsync)
         logf_("mfws: RX flushes by intent %s", all ? "off (every flush is a writer)" : "on");
      g_rx.allsync = all;
      const bool air = on && stat("/private/tmp/pectin_ws_rx_air", &st) == 0;
      if (air != g_rx.air)
         logf_("mfws: RX 580 AIR draws %s", air ? "on" : "off");
      g_rx.air = air;
      const bool scan = air && stat("/private/tmp/pectin_ws_rx_scanout", &st) == 0;
      if (scan != g_rx.scanout)
         logf_("mfws: RX 580 VRAM scanout %s", scan ? "on" : "off");
      g_rx.scanout = scan;
      g_rx_stage_inplace = on && stat("/private/tmp/pectin_ws_rx_stage_inplace", &st) == 0;
      g_rx_clear_v3d = on && stat("/private/tmp/pectin_ws_rx_clear_v3d", &st) == 0;
      g_rx_syncall = on && stat("/private/tmp/pectin_ws_rx_syncall", &st) == 0;
      if (!on)
         rx_sync_locked(NULL, 0, true, false, "off");
   }
   if (g_rx.on && now - g_rx.last_log_us > 5000000u) {
      if (g_rx.last_log_us)
         logf_("rx: %llu draws (%llu Mpx) on the RX 580, %llu declined, %llu failed, %.1f ms queue + %.1f ms V3D drain, "
               "%llu syncs %.1f ms, %llu with staged textures",
               (unsigned long long)g_rx.draws, (unsigned long long)(g_rx.px >> 20), (unsigned long long)g_rx.declined,
               (unsigned long long)g_rx.failed, g_rx.us / 1e3, g_rx.drain_us / 1e3, (unsigned long long)g_rx.syncs,
               g_rx.sync_us / 1e3, (unsigned long long)g_rx.staged);
      if (g_rx.clears_on_card)
         logf_("rx: %llu clears drawn on the RX 580 (it held the latest pixels)", (unsigned long long)g_rx.clears_on_card);
      if (g_rx.staged_copied)
         logf_("rx: %llu staged textures copied with their draw (%.1f MB)", (unsigned long long)g_rx.staged_copied,
               g_rx.staged_bytes / 1e6);
      if (g_rx.air)
         logf_("rx: %llu AIR draws on the RX 580 (%.1f ms), %llu left to the V3D", (unsigned long long)g_rx.air_draws,
               g_rx.air_us / 1e3, (unsigned long long)g_rx.air_declined);
      if (g_rx.scanout)
         logf_("rx: %llu desktop frames to the RX 580's display (%.1f ms), %llu to the Pi's",
               (unsigned long long)g_rx.scan_frames, g_rx.scan_us / 1e3, (unsigned long long)g_rx.scan_declined);
      g_rx.last_log_us = now;
   }
   return g_rx.on;
}

/* AIR draws go to the RX 580 (flags polled by mfws; a racy read is fine: a hint) */
int
mfws_rx_air_on(void)
{
   return g_inited && g_rx_fn && g_rx.on && g_rx.air && !g_dead;
}

int
mfws_rx_air(const void *air, const uint32_t *handles, unsigned n, void (*before)(void *), void *ctx)
{
   if (!g_inited || !g_rx_fn)
      return 0;
   pthread_mutex_lock(&g_lock);
   const bool on = rx_poll_locked() && g_rx.air && !g_dead;
   struct mfws_rx_draw r = { .op = MFWS_RX_AIR_CHECK, .air = air };
   if (!on || !g_rx_fn(&r)) {
      g_rx.air_declined += on;
      pthread_mutex_unlock(&g_lock);
      return 0;
   }
   pthread_mutex_unlock(&g_lock);
   if (before)
      before(ctx);
   /* AIR passes in flight (outside mfws) finish first, without mfws's lock, as for mfws draws */
   void (*drain)(void) = g_rx_drain;
   if (drain)
      drain();
   pthread_mutex_lock(&g_lock);
   const uint64_t t0 = now_us();
   flush_locked();
   if (g_pclear.active)
      pclear_submit_locked();
   wait_all_locked();
   int ok = 0;
   if (!g_dead) {
      /* the hook syncs what the card reads in Pi RAM (mfws_rx_cache_sync); round VS-2: syncing every BO here,
       * the whole desktop surface included, was 45% of WindowServer's main thread. syncall: the old way (A/B) */
      if (g_rx_syncall)
         for (unsigned i = 0; i < n; i++)
            cap_sync_locked(handles[i]);
      r.op = MFWS_RX_AIR;
      ok = g_rx_fn(&r) != 0;
      g_rx.any = true;
   }
   g_rx.air_us += now_us() - t0;
   if (ok)
      g_rx.air_draws++;
   else
      g_rx.air_declined++;
   pthread_mutex_unlock(&g_lock);
   return ok;
}

void
mfws_rx_cache_sync(uint32_t handle)
{
   if (!g_rx_syncall)
      cap_sync_locked(handle);
}

int
mfws_rx_scanout_on(void)
{
   return g_inited && g_rx_fn && g_rx.on && g_rx.air && g_rx.scanout && !g_dead;
}

int
mfws_rx_scanout(const struct mfws_rx_scanout *sc)
{
   if (!g_inited || !g_rx_fn)
      return 0;
   if (!sc) { /* stopped: the hook lets go of the card's display */
      pthread_mutex_lock(&g_lock);
      struct mfws_rx_draw r = { .op = MFWS_RX_SCANOUT, .air = NULL };
      g_rx_fn(&r); /* also after RX compositing went off with it (round VS-2: the card kept a frozen frame) */
      pthread_mutex_unlock(&g_lock);
      return 0;
   }
   void (*drain)(void) = g_rx_drain;
   if (drain)
      drain();
   pthread_mutex_lock(&g_lock);
   const uint64_t t0 = now_us();
   int ok = 0;
   if (rx_poll_locked() && g_rx.air && g_rx.scanout && !g_dead) {
      /* the picture's V3D draws land in Pi RAM before the card copies what its VRAM copy lacks */
      flush_locked();
      if (g_pclear.active)
         pclear_submit_locked();
      wait_all_locked();
      if (!g_dead) {
         struct mfws_rx_draw r = { .op = MFWS_RX_SCANOUT, .air = sc }; /* the hook syncs if it uploads */
         ok = g_rx_fn(&r) != 0;
         g_rx.any = true;
      }
   }
   g_rx.scan_us += now_us() - t0;
   if (ok)
      g_rx.scan_frames++;
   else
      g_rx.scan_declined++;
   pthread_mutex_unlock(&g_lock);
   return ok;
}

/* The draw on the RX 580: 1 done, 0 not taken (nothing drained), -1 refused after the V3D was drained
 * (the caller starts the draw over on the V3D). */
static int
rx_draw_locked(uint64_t key, const struct mfws_draw *d, const struct stage_draw *n, const void *dp,
               uint32_t param_bytes, struct mf_bo *const tb[2], const uint32_t tb_off[2], const bool foreign[2],
               uint32_t ntri, int x0, int y0, int x1, int y1, unsigned wm)
{
   const int fmt = d->dst.fmt;
   g_rx.no_why = "v3d draw dst (format)";
   if (fmt != MFWS_FMT_BGRA8 && fmt != MFWS_FMT_RGBA8 && fmt != MFWS_FMT_XR10 && fmt != MFWS_FMT_RGBA16F)
      return 0;
   g_rx.no_why = "v3d draw dst (no BO)";
   const uint32_t bpp = fmt == MFWS_FMT_RGBA16F ? 8u : 4u;
   if (!d->dst.handle || !d->dst.va || (uint64_t)d->dst.pitch * d->dst.height > d->dst.len - (uint64_t)d->dst.bo_offset)
      return 0;
   g_rx.no_why = "v3d draw dst (staged texture)";
   /* CPU-only textures were staged into an upload BO in Pi RAM for the V3D: the card reads that copy in
    * place, and the draw waits for the card before the upload space can be used again (round AIR-6: leaving
    * these draws to the V3D sent ~1 GB of desktop surface back and forth in 90 s) */
   uint32_t staged_bytes[2] = { 0, 0 };
   for (int t = 0; t < 2; t++) {
      if (!n->used[t])
         continue;
      if (!tb[t] || !tb[t]->offset)
         return 0;
      if (foreign[t])
         continue;
      if (!tb[t]->map || n->fmt[t] == MFWS_FMT_XR10_2P || mfws_fmt_ycc_planes(n->fmt[t]))
         return 0;
      const uint64_t need = upload_bytes_need(&d->tex[t], n->fmt[t], NULL, NULL, NULL);
      if (!need || tb_off[t] >= tb[t]->size || need > tb[t]->size - tb_off[t])
         return 0;
      staged_bytes[t] = (uint32_t)need;
   }
   g_rx.no_why = "v3d draw dst (declined)";
   /* the V3D's fixed-function blend: in the shader instead */
   if (KEY_BLEND(key)) {
      key &= ~((1ull << 25) | (15ull << 27));
      key |= (uint64_t)(d->blend == MFWS_BLEND_SOVER ? SB_SOVER : SB_STATE) << 27;
   }
   struct mfws_rx_draw r = { .op = MFWS_RX_CHECK, .key = key, .dst_fmt = fmt };
   if (!g_rx_fn(&r)) {
      g_rx.declined++;
      return 0;
   }
   const uint32_t need = 16 + ntri * 3 * 10;
   if (need > g_rx.rec_cap) {
      float *v = realloc(g_rx.rec, need * sizeof(float));
      g_rx.no_why = "v3d draw dst (memory)";
      if (!v)
         return 0;
      g_rx.rec = v;
      g_rx.rec_cap = need;
   }
   struct mfws_rx_header *h = (struct mfws_rx_header *)g_rx.rec;
   float *o = g_rx.rec + 16;
   uint32_t nt = 0;
   float bx0 = 1e30f, by0 = 1e30f, bx1 = -1e30f, by1 = -1e30f;
   for (uint32_t t = 0; t < ntri; t++) {
      const uint32_t i0 = d->strip ? t : t * 3;
      const uint32_t idx[3] = { i0, i0 + 1, i0 + 2 };
      if (d->vok && (!d->vok[idx[0]] || !d->vok[idx[1]] || !d->vok[idx[2]]))
         continue;
      for (int k = 0; k < 3; k++) {
         const struct mfws_vertex *v = &d->verts[idx[k]];
         float *q = o + (nt * 3 + k) * 10;
         q[0] = v->x; q[1] = v->y; q[2] = v->u0; q[3] = v->v0; q[4] = v->u1; q[5] = v->v1;
         q[6] = v->r; q[7] = v->g; q[8] = v->b; q[9] = v->a;
         bx0 = fminf(bx0, v->x); by0 = fminf(by0, v->y); bx1 = fmaxf(bx1, v->x); by1 = fmaxf(by1, v->y);
      }
      nt++;
   }
   if (x0 < 0) x0 = 0;
   if (y0 < 0) y0 = 0;
   if (x1 > (int)d->dst.width) x1 = (int)d->dst.width;
   if (y1 > (int)d->dst.height) y1 = (int)d->dst.height;
   int ox = (int)floorf(bx0), oy = (int)floorf(by0), ex = (int)ceilf(bx1) + 1, ey = (int)ceilf(by1) + 1;
   if (ox < x0) ox = x0;
   if (oy < y0) oy = y0;
   if (ex > x1) ex = x1;
   if (ey > y1) ey = y1;
   if (!nt || ex <= ox || ey <= oy)
      return 1; /* nothing to draw */
   memset(h, 0, sizeof(*h));
   h->ox = ox; h->oy = oy;
   h->clip[0] = x0; h->clip[1] = y0; h->clip[2] = x1; h->clip[3] = y1;
   h->ntri = (int32_t)nt;
   h->dst_pitch = (int32_t)d->dst.pitch;
   h->write_mask = wm == 15 ? 0 : (int32_t)wm;
   /* small staged textures travel with the draw (copied now): no wait for the card before the upload space is
    * used again (round VS-1: 5440 such waits in one bench) */
   bool copied[2] = { false, false };
   for (int t = 0; t < 2; t++)
      copied[t] = staged_bytes[t] && staged_bytes[t] <= (4u << 20) && !g_rx_stage_inplace;
   for (int t = 0; t < 2; t++)
      if (n->used[t]) {
         h->va[t] = tb[t]->offset + tb_off[t];
         h->size[t] = copied[t] ? staged_bytes[t] : tb[t]->size - tb_off[t];
      }
   h->va[2] = d->dst.va + d->dst.bo_offset;
   h->size[2] = d->dst.pitch * d->dst.height;
   (void)bpp;
   r.op = MFWS_RX_DRAW;
   for (int t = 0; t < 2; t++)
      r.handle[t] = n->used[t] ? tb[t]->handle : 0;
   r.handle[2] = d->dst.handle;
   r.dst_rows = d->dst.height;
   for (int t = 0; t < 2; t++)
      r.gen[t] = n->used[t] && !staged_bytes[t] ? d->tex[t].gen : 0; /* 0: no VRAM copy of an upload BO */
   r.gen[2] = d->dst.gen;
   for (int t = 0; t < 2; t++)
      if (copied[t]) {
         r.stage[t] = (const uint8_t *)tb[t]->map + tb_off[t];
         r.stage_bytes[t] = staged_bytes[t];
      }
   r.rec = h;
   r.rec_bytes = (16 + nt * 3 * 10) * sizeof(float);
   r.params = dp;
   r.param_bytes = param_bytes;
   r.groups_x = (uint32_t)(ex - ox + 7) / 8;
   r.groups_y = (uint32_t)(ey - oy + 7) / 8;
   /* the V3D finishes what it has queued for these surfaces, and CPU writes reach RAM */
   const uint64_t t0 = now_us();
   flush_locked();
   if (g_pclear.active)
      pclear_submit_locked();
   wait_all_locked();
   if (g_dead)
      return -1;
   for (int t = 0; t < 2; t++)
      if (n->used[t])
         cap_sync_locked(tb[t]->handle); /* read in place unless the RX 580 has its own copy */
   for (int t = 0; t < 2; t++)
      if (staged_bytes[t] && !copied[t])
         cpu_clean_range((const uint8_t *)tb[t]->map + tb_off[t], staged_bytes[t]); /* the CPU's copy reaches RAM */
   const uint64_t t1 = now_us();
   const bool ok = g_rx_fn(&r) != 0;
   const uint64_t t2 = now_us();
   g_rx.drain_us += t1 - t0;
   g_rx.us += t2 - t1;
   g_rx.any = true;
   if (!ok) {
      g_rx.failed++;
      return -1;
   }
   g_rx.draws++;
   g_rx.px += (uint64_t)(ex - ox) * (uint64_t)(ey - oy);
   for (int t = 0; t < 2; t++)
      if (staged_bytes[t] && !copied[t]) {
         rx_sync_locked(&tb[t]->handle, 1, false, true, "staged texture"); /* waits: the card reads it in place */
         g_rx.staged++;
      } else if (copied[t]) {
         g_rx.staged_copied++;
         g_rx.staged_bytes += staged_bytes[t];
      }
   return 1;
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
      } else {
         if (!ts->cpu || (uint64_t)ts->pitch * ts->height > ts->len)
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
      const unsigned id = n.used[t] && s->cparams && mfws_fmt_is_ycc(n.fmt[t]) ? cprog_id(s->cprog) : 0;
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
   } else if (g_batch.active && (!same_surface(&g_batch.dst, &d->dst) || g_batch.job.color1_store || g_batch.vb_used + vbytes > VB_SIZE ||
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
   /* 2z22b clearfold: after the switch above (which may just have held a clear back) */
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

   const char *vwhy = g_cap.armed ? "v3d draw dst (capture)" : tiled ? "v3d draw dst (tiled)"
                      : cp_key ? "v3d draw dst (copy key)" : g_rx.bypass ? "v3d draw dst (refused)" : "v3d draw dst";
   if (!g_cap.armed && !tiled && !cp_key && !g_rx.bypass && rx_poll_locked()) {
      g_rx.no_why = "v3d draw dst (other)";
      const bool foreign[2] = { !use_big[0] && !staged[0], !use_big[1] && !staged[1] };
      const int rx = rx_draw_locked(key | (uint64_t)((f16 && d->unbounded) ? 1u : 0u) << 44, d, &n, dp, param_need, tb,
                                    tb_off, foreign, ntri, x0, y0, x1, y1, wm);
      if (rx > 0)
         return 1;
      vwhy = g_rx.no_why;
      if (rx < 0) { /* the batch was flushed: start over, on the V3D */
         g_rx.bypass = true;
         const int ret = draw_locked(d);
         g_rx.bypass = false;
         return ret;
      }
   }
   if (g_rx.any) { /* the V3D reads these and writes the destination: the RX 580's copies go back first */
      const uint32_t th[2] = { n.used[0] ? d->tex[0].handle : 0, n.used[1] ? d->tex[1].handle : 0 };
      if (th[0] || th[1])
         rx_sync_locked(th, 2, false, true, "v3d draw tex");
      rx_sync_locked(&d->dst.handle, 1, false, false, vwhy); /* the V3D's write changes its generation */
   }
   if (g_cap.armed)
      cap_record_locked(key | cp_key | (uint64_t)((f16 && d->unbounded) ? 1u : 0u) << 44 | (uint64_t)tiled << 46, &n, dp,
                        param_need, d, ntri, x0, y0, x1, y1, wm);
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

/* ---- census: what a desktop frame is made of (for the RX 580 compositor plan) ----
 * On while /private/tmp/pectin_ws_census exists. Every ~5 s mfws.log gets the draw kinds by pixels,
 * the texture content that changed (bytes of each new (surface, generation) pair: what a GPU with its
 * own memory would have to upload), the targets, and the draws that went to the AIR path. */
#define CENSUS_KEYS 48
#define CENSUS_TEX 512
static struct {
   int on;
   uint64_t check_us, start_us;
   struct { uint64_t key, px, draws; } k[CENSUS_KEYS];
   uint64_t other_px, other_draws, draws, px, air_draws, air_px;
   struct { uint32_t handle, va; uint64_t gen; } tex[CENSUS_TEX];
   uint32_t ntex;
   uint64_t tex_new_bytes, tex_unknown_bytes, tex_new, tex_unknown, tex_overflow;
   uint32_t dst[32], ndst;
} g_census;
static pthread_mutex_t g_census_lock = PTHREAD_MUTEX_INITIALIZER;

static void census_report_locked(uint64_t now)
{
   const double s = (now - g_census.start_us) / 1e6;
   mfws_log("census %.1f s: %llu draws %.1f Mpx (%.1f Mpx/s), AIR %llu draws %.1f Mpx, %u targets", s,
            (unsigned long long)g_census.draws, g_census.px / 1e6, g_census.px / 1e6 / s,
            (unsigned long long)g_census.air_draws, g_census.air_px / 1e6, g_census.ndst);
   mfws_log("census tex: %u surfaces seen, %llu new contents %.1f MB, %llu without generation %.1f MB%s",
            g_census.ntex, (unsigned long long)g_census.tex_new, g_census.tex_new_bytes / 1e6,
            (unsigned long long)g_census.tex_unknown, g_census.tex_unknown_bytes / 1e6,
            g_census.tex_overflow ? " (table full)" : "");
   for (int pass = 0; pass < CENSUS_KEYS; pass++) { /* largest first */
      int best = -1;
      for (int i = 0; i < CENSUS_KEYS; i++)
         if (g_census.k[i].draws && (best < 0 || g_census.k[i].px > g_census.k[best].px))
            best = i;
      if (best < 0)
         break;
      const uint64_t k = g_census.k[best].key;
      mfws_log("  op %2u in %2u,%2u blend %u dst %2u tex %2u,%2u lin %u: %7llu draws %8.2f Mpx",
               (unsigned)(k & 0xff), (unsigned)(k >> 8 & 0xff), (unsigned)(k >> 16 & 0xff), (unsigned)(k >> 24 & 0xf),
               (unsigned)(k >> 28 & 0xff), (unsigned)(k >> 36 & 0xff), (unsigned)(k >> 44 & 0xff),
               (unsigned)(k >> 52 & 1), (unsigned long long)g_census.k[best].draws, g_census.k[best].px / 1e6);
      g_census.k[best].draws = 0;
   }
   if (g_census.other_draws)
      mfws_log("  (other kinds: %llu draws %.2f Mpx)", (unsigned long long)g_census.other_draws,
               g_census.other_px / 1e6);
   const int on = g_census.on;
   memset(&g_census, 0, sizeof(g_census));
   g_census.on = on;
   g_census.start_us = now;
   g_census.check_us = now;
}

static int census_on(uint64_t now)
{
   if (now - g_census.check_us > 500000u || !g_census.check_us) {
      FILE *f = fopen("/private/tmp/pectin_ws_census", "r");
      const int on = f != NULL;
      if (f)
         fclose(f);
      if (on && !g_census.on) {
         memset(&g_census, 0, sizeof(g_census));
         g_census.start_us = now;
      }
      g_census.on = on;
      g_census.check_us = now;
   }
   return g_census.on;
}

static void census_tex_locked(const struct mfws_surface *t)
{
   if (!t->handle && !t->cpu)
      return;
   const uint64_t bytes = (uint64_t)t->pitch * t->height;
   if (!t->gen) {
      g_census.tex_unknown++;
      g_census.tex_unknown_bytes += bytes;
      return;
   }
   for (uint32_t i = 0; i < g_census.ntex; i++)
      if (g_census.tex[i].handle == t->handle && g_census.tex[i].va == t->va) {
         if (g_census.tex[i].gen != t->gen) {
            g_census.tex[i].gen = t->gen;
            g_census.tex_new++;
            g_census.tex_new_bytes += bytes;
         }
         return;
      }
   if (g_census.ntex == CENSUS_TEX) {
      g_census.tex_overflow++;
      return;
   }
   g_census.tex[g_census.ntex].handle = t->handle;
   g_census.tex[g_census.ntex].va = t->va;
   g_census.tex[g_census.ntex].gen = t->gen;
   g_census.ntex++;
   g_census.tex_new++;
   g_census.tex_new_bytes += bytes;
}

static uint64_t census_area(const struct mfws_draw *d)
{
   float x0 = 1e30f, y0 = 1e30f, x1 = -1e30f, y1 = -1e30f;
   for (uint32_t i = 0; i < d->count; i++) {
      if (d->vok && !d->vok[i])
         continue;
      const struct mfws_vertex *v = &d->verts[i];
      if (v->x < x0) x0 = v->x;
      if (v->x > x1) x1 = v->x;
      if (v->y < y0) y0 = v->y;
      if (v->y > y1) y1 = v->y;
   }
   if (x0 < d->clip_x0) x0 = (float)d->clip_x0;
   if (y0 < d->clip_y0) y0 = (float)d->clip_y0;
   if (x1 > d->clip_x1) x1 = (float)d->clip_x1;
   if (y1 > d->clip_y1) y1 = (float)d->clip_y1;
   return x1 > x0 && y1 > y0 ? (uint64_t)((x1 - x0) * (y1 - y0)) : 0;
}

static void census_draw(const struct mfws_draw *d)
{
   const uint64_t now = now_us();
   pthread_mutex_lock(&g_census_lock);
   if (!census_on(now)) {
      pthread_mutex_unlock(&g_census_lock);
      return;
   }
   const uint64_t px = census_area(d);
   const unsigned op = d->fs ? 0x80u | (unsigned)d->fs : (unsigned)d->op;
   const uint64_t key = (uint64_t)(op & 0xff) | (uint64_t)(d->in[0] & 0xff) << 8 | (uint64_t)(d->in[1] & 0xff) << 16 |
                        (uint64_t)(d->blend & 0xf) << 24 | (uint64_t)(d->dst.fmt & 0xff) << 28 |
                        (uint64_t)(d->tex[0].fmt & 0xff) << 36 | (uint64_t)(d->tex[1].fmt & 0xff) << 44 |
                        (uint64_t)(d->tex[0].linear & 1) << 52;
   int slot = -1;
   for (int i = 0; i < CENSUS_KEYS; i++)
      if (g_census.k[i].draws && g_census.k[i].key == key) { slot = i; break; }
   if (slot < 0)
      for (int i = 0; i < CENSUS_KEYS; i++)
         if (!g_census.k[i].draws) { slot = i; g_census.k[i].key = key; break; }
   if (slot >= 0) {
      g_census.k[slot].draws++;
      g_census.k[slot].px += px;
   } else {
      g_census.other_draws++;
      g_census.other_px += px;
   }
   g_census.draws++;
   g_census.px += px;
   for (int s = 0; s < 2; s++)
      if (d->tex[s].handle || d->tex[s].cpu)
         census_tex_locked(&d->tex[s]);
   uint32_t i = 0;
   while (i < g_census.ndst && g_census.dst[i] != d->dst.handle) i++;
   if (i == g_census.ndst && g_census.ndst < 32)
      g_census.dst[g_census.ndst++] = d->dst.handle;
   if (now - g_census.start_us >= 5000000u)
      census_report_locked(now);
   pthread_mutex_unlock(&g_census_lock);
}

void mfws_census_air(uint64_t px)
{
   const uint64_t now = now_us();
   pthread_mutex_lock(&g_census_lock);
   if (census_on(now)) {
      g_census.air_draws++;
      g_census.air_px += px;
   }
   pthread_mutex_unlock(&g_census_lock);
}

static bool
cap_poll_locked(void)
{
   const uint64_t now = now_us();
   if (g_cap.left <= 0 && (now - g_cap.check_us > 500000u || !g_cap.check_us)) {
      g_cap.check_us = now;
      struct stat st;
      FILE *f = NULL;
      if (stat("/private/tmp/pectin_ws_capture", &st) == 0 &&
          (st.st_ino != g_cap.done_st.st_ino || st.st_mtimespec.tv_sec != g_cap.done_st.st_mtimespec.tv_sec ||
           st.st_mtimespec.tv_nsec != g_cap.done_st.st_mtimespec.tv_nsec || st.st_size != g_cap.done_st.st_size))
         f = fopen("/private/tmp/pectin_ws_capture", "r");
      if (f) {
         int count = 0, stride = 1;
         const int got = fscanf(f, "%d %d", &count, &stride);
         fclose(f);
         if (got >= 1 && count > 0) {
            g_cap.left = count;
            g_cap.stride = stride > 0 ? stride : 1;
            g_cap.count = 0;
            mkdir("/private/tmp/mfws_cap", 0777);
            chmod("/private/tmp/mfws_cap", 0777);
            logf_("mfws: capturing %d draws (every %d) to /private/tmp/mfws_cap", count, g_cap.stride);
         } else {
            g_cap.done_st = st; /* not a request: ignore it until it changes */
         }
      }
   }
   return g_cap.left > 0;
}

static void
cap_sync_locked(uint32_t handle)
{
   if (!handle || g_dev.ops != &mf_iokit_ops)
      return;
   struct mf_bo b;
   memset(&b, 0, sizeof(b));
   b.handle = handle;
   mf_iokit_cache_sync((struct mf_iokit *)g_dev.backend, &b);
}

static bool
cap_rect(const struct mfws_draw *d, int r[4])
{
   r[0] = d->clip_x0 < 0 ? 0 : d->clip_x0;
   r[1] = d->clip_y0 < 0 ? 0 : d->clip_y0;
   r[2] = d->clip_x1 > (int)d->dst.width ? (int)d->dst.width : d->clip_x1;
   r[3] = d->clip_y1 > (int)d->dst.height ? (int)d->dst.height : d->clip_y1;
   return r[2] > r[0] && r[3] > r[1];
}

static uint8_t *
cap_copy_rect(const struct mfws_draw *d, const int r[4], uint32_t bpp)
{
   const size_t row = (size_t)(r[2] - r[0]) * bpp;
   uint8_t *out = malloc(row * (size_t)(r[3] - r[1]));
   if (!out)
      return NULL;
   for (int y = r[1]; y < r[3]; y++)
      memcpy(out + (size_t)(y - r[1]) * row, (const uint8_t *)d->dst.map + (size_t)y * d->dst.pitch + (size_t)r[0] * bpp,
             row);
   return out;
}

/* V3D idle, nothing held back, and the CPU's view of the destination and textures current */
static void
cap_settle_locked(const struct mfws_draw *d)
{
   flush_locked();
   if (g_pclear.active)
      pclear_submit_locked();
   wait_all_locked();
   cap_sync_locked(d->dst.handle);
   for (int t = 0; t < 2; t++)
      cap_sync_locked(d->tex[t].handle);
}

/* One draw, captured: settled before it, then the draw alone, settled again. */
static int
cap_draw_locked(const struct mfws_draw *d)
{
   const int fmt = d->dst.fmt;
   const uint32_t bpp = fmt == MFWS_FMT_RGBA16F ? 8u : 4u;
   int r[4];
   if (!d->dst.map || (fmt != MFWS_FMT_BGRA8 && fmt != MFWS_FMT_RGBA8 && fmt != MFWS_FMT_XR10 && fmt != MFWS_FMT_RGBA16F) ||
       !cap_rect(d, r) || (uint64_t)(r[2] - r[0]) * (uint64_t)(r[3] - r[1]) * bpp > (16u << 20))
      return draw_locked(d);
   cap_settle_locked(d);
   if (g_dead)
      return 0;
   uint8_t *before = cap_copy_rect(d, r, bpp);
   g_cap.armed = true;
   g_cap.have = false;
   const int ret = draw_locked(d);
   g_cap.armed = false;
   if (!ret || !g_cap.have || !before || g_dead) {
      free(before);
      return ret;
   }
   cap_settle_locked(d);
   uint8_t *after = cap_copy_rect(d, r, bpp);
   struct mfws_cap_head h;
   memset(&h, 0, sizeof(h));
   uint8_t *tex[2] = { NULL, NULL };
   struct draw_params *dp = (struct draw_params *)g_cap.params;
   bool ok = after != NULL;
   for (int t = 0; t < 2 && ok; t++) {
      if (!g_cap.n.used[t])
         continue;
      struct mfws_surface ts = d->tex[t];
      ts.cpu = ts.map;
      ts.alpha_cpu = ts.alpha_map;
      uint32_t pitch = 0, aoff = 0, apitch = 0;
      const uint64_t need = ts.cpu ? upload_bytes_need(&ts, g_cap.n.fmt[t], &pitch, &aoff, &apitch) : 0;
      if (!need || need > (32u << 20) || !(tex[t] = malloc(need))) {
         ok = false;
         break;
      }
      copy_surface_planes(tex[t], &ts, g_cap.n.fmt[t], pitch, aoff, apitch);
      dp->tex[t].pitch = (int32_t)pitch;
      dp->alpha_off[t] = (int32_t)aoff;
      dp->alpha_pitch[t] = (int32_t)apitch;
      h.tex[t] = (struct mfws_cap_tex){ 1, g_cap.n.fmt[t], (int32_t)ts.width, (int32_t)ts.height, (int32_t)pitch,
                                        (uint32_t)need, aoff, apitch };
   }
   if (ok) {
      h.magic = MFWS_CAP_MAGIC;
      h.version = MFWS_CAP_VERSION;
      h.key = g_cap.key;
      h.op = g_cap.n.op;
      h.blend = d->blend;
      h.write_mask = (int32_t)g_cap.wm;
      h.dst_fmt = fmt;
      h.dst_width = (int32_t)d->dst.width;
      h.dst_height = (int32_t)d->dst.height;
      h.dst_bpp = (int32_t)bpp;
      memcpy(h.rect, r, sizeof(h.rect));
      memcpy(h.scissor, g_cap.sc, sizeof(h.scissor));
      h.ntri = g_cap.ntri;
      h.param_bytes = g_cap.param_bytes;
      h.seq = g_cap.seq;
      char path[64];
      snprintf(path, sizeof(path), "/private/tmp/mfws_cap/draw-%05u.bin", g_cap.seq++);
      FILE *f = fopen(path, "wb");
      const size_t rect_bytes = (size_t)(r[2] - r[0]) * (size_t)(r[3] - r[1]) * bpp;
      if (f) {
         fchmod(fileno(f), 0644);
         fwrite(&h, sizeof(h), 1, f);
         fwrite(g_cap.params, 1, g_cap.param_bytes, f);
         fwrite(g_cap.verts, sizeof(float), (size_t)g_cap.ntri * 3 * MFWS_CAP_VERTEX_FLOATS, f);
         for (int t = 0; t < 2; t++)
            if (tex[t])
               fwrite(tex[t], 1, h.tex[t].bytes, f);
         fwrite(before, 1, rect_bytes, f);
         fwrite(after, 1, rect_bytes, f);
         fclose(f);
      }
      if (--g_cap.left <= 0) {
         if (stat("/private/tmp/pectin_ws_capture", &g_cap.done_st) != 0)
            memset(&g_cap.done_st, 0, sizeof(g_cap.done_st)); /* rewrite or touch the file to capture again */
         logf_("mfws: capture done (%u files)", g_cap.seq);
      }
   }
   free(tex[0]);
   free(tex[1]);
   free(before);
   free(after);
   return ret;
}

int
mfws_draw(uint32_t conn, const struct mfws_draw *d)
{
   if (!mfws_enabled())
      return 0;
   census_draw(d);
   /* V3D work queued outside mfws (AIR passes) lands before the RX 580 reads or writes Pi RAM: the V3D
    * runs its jobs in order, the card does not wait for them. Outside g_lock (it takes its own). */
   void (*drain)(void) = g_rx_drain;
   if (g_rx.on && drain)
      drain();
   pthread_mutex_lock(&g_lock);
   int r = 0;
   if (init_locked(conn))
      r = cap_poll_locked() && (g_cap.count++ % g_cap.stride) == 0 ? cap_draw_locked(d) : draw_locked(d);
   if (!r) {
      g_stats.declined++;
      flush_locked();
   }
   pthread_mutex_unlock(&g_lock);
   return r;
}

void
mfws_onepass_pair(const struct mfws_surface *src, const struct mfws_surface *bgra)
{
   pthread_mutex_lock(&g_lock);
   uint32_t at = ~0u;
   for (uint32_t i = 0; i < sizeof(g_twins) / sizeof(g_twins[0]); i++)
      if (g_twins[i].bgra.handle && g_twins[i].src.handle == src->handle && g_twins[i].src.va == src->va)
         at = i;
   const bool ok = bgra->handle && src->fmt == MFWS_FMT_RGBA16F && bgra->fmt == MFWS_FMT_BGRA8 && bgra->bpp == 4 &&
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
   if (g_inited && g_batch.active && g_batch.job.color1_out && g_batch.twin_bo.handle == bgra_handle)
      flush_locked(); /* its job names the memory that is about to go */
   for (uint32_t i = 0; i < sizeof(g_twins) / sizeof(g_twins[0]); i++)
      if (g_twins[i].bgra.handle == bgra_handle)
         memset(&g_twins[i], 0, sizeof(g_twins[i]));
   pthread_mutex_unlock(&g_lock);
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
   const int r = onepass_locked(src, bgra_handle, rects, n);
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
      /* the card holds the latest pixels (no V3D write since): clear its copy with a draw there instead of
       * writing them back, waiting and uploading again (VS-11: clears lost 0.5 GB of copies, 0.66 s of waits) */
      bool on_card = false;
      if (g_rx.any && g_rx_fn && !g_rx.bypass && !g_rx_clear_v3d) {
         struct mfws_rx_draw q = { .op = MFWS_RX_OWNS, .key = dst->va + dst->bo_offset };
         q.handle[2] = dst->handle;
         on_card = g_rx_fn(&q) == 1;
      }
      if (on_card) {
         g_rx.clears_on_card++; /* the draw below (mfws_draw) goes to the card */
      } else if (init_locked(conn)) {
         rx_sync_locked(&dst->handle, 1, false, false, "clear"); /* the clear changes its generation */
         if (g_batch.active && (!same_surface(&g_batch.dst, dst) || g_batch.draws > 0))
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
      if (g_batch.active) {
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
   if (!g_dead && has_async_v2() && g_batch.active && !g_pclear.active) {
      submit_batch_locked(false);
      const struct sub_slot *sl = &g_slots[(g_cur_slot + NSUB - 1) % NSUB];
      if (!g_dead && !g_pclear.active && sl->pending)
         seq = sl->seqno;
   }
   pthread_mutex_unlock(&g_lock);
   return seq;
}

/* Waits for a job without holding up other threads that draw. */
int
mfws_wait_job(uint64_t seq)
{
   return mf_iokit_wait_seqno((struct mf_iokit *)g_dev.backend, seq);
}

static void (*volatile g_pre_flush)(void);

void
mfws_set_pre_flush(void (*fn)(void))
{
   g_pre_flush = fn;
}

void
mfws_flush(void)
{
   if (g_pre_flush)
      g_pre_flush();
   if (!g_inited)
      return;
   const uint64_t t0 = mf_perf_now_ns();
   pthread_mutex_lock(&g_lock);
   const bool had_work = flush_locked();
   if (g_rx.any) /* the caller may use any surface (later writes change its generation) */
      rx_sync_locked(NULL, 0, false, false,
                     rx_why_at("flush", __builtin_extract_return_addr(__builtin_return_address(0))));
   pthread_mutex_unlock(&g_lock);
   mf_perf_record_flush((uintptr_t)__builtin_extract_return_addr(__builtin_return_address(0)),
                        mf_perf_now_ns() - t0, had_work);
}

/* mfws_flush, for a caller that says which surfaces it reads and writes (mfws.h). While
 * /private/tmp/pectin_ws_rx_allsync exists this is an ordinary mfws_flush again (A/B). */
void
mfws_flush_rw(const uint32_t *reads, unsigned nr, const uint32_t *writes, unsigned nw)
{
   if (g_pre_flush)
      g_pre_flush();
   if (!g_inited)
      return;
   const uint64_t t0 = mf_perf_now_ns();
   pthread_mutex_lock(&g_lock);
   const bool had_work = flush_locked();
   if (g_rx.allsync) {
      rx_sync_locked(NULL, 0, false, false, "flush_rw allsync");
   } else {
      if (nr == MFWS_RW_ALL || nr == MFWS_RW_ALL_DEFER)
         rx_sync_locked(NULL, 0, false, nr == MFWS_RW_ALL_DEFER ? 2 : 1, "flush_rw read all");
      else if (nr)
         rx_sync_locked(reads, nr, false, true,
                        rx_why_at("flush_rw read", __builtin_extract_return_addr(__builtin_return_address(0))));
      if (nw)
         rx_sync_locked(writes, nw, false, false,
                        rx_why_at("flush_rw write", __builtin_extract_return_addr(__builtin_return_address(0))));
   }
   pthread_mutex_unlock(&g_lock);
   mf_perf_record_flush((uintptr_t)__builtin_extract_return_addr(__builtin_return_address(0)),
                        mf_perf_now_ns() - t0, had_work);
}

/* mfws_flush for a surface that goes away (mfws.h): only its RX 580 copies go back and are dropped. */
void
mfws_flush_drop(const uint32_t *handles, unsigned n)
{
   if (g_pre_flush)
      g_pre_flush();
   if (!g_inited)
      return;
   const uint64_t t0 = mf_perf_now_ns();
   pthread_mutex_lock(&g_lock);
   const bool had_work = flush_locked();
   if (g_rx.allsync)
      rx_sync_locked(NULL, 0, false, false, "drop allsync");
   else if (n)
      rx_sync_locked(handles, n, true, true, "drop");
   pthread_mutex_unlock(&g_lock);
   mf_perf_record_flush((uintptr_t)__builtin_extract_return_addr(__builtin_return_address(0)),
                        mf_perf_now_ns() - t0, had_work);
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
   if (g_pre_flush)
      g_pre_flush();
   const uint64_t t0 = mf_perf_now_ns();
   pthread_mutex_lock(&g_lock);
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
   rx_sync_locked(handles, n, false, false, "flush_for");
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

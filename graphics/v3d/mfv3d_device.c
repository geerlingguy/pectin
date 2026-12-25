/* mfv3d_device.c - device bring-up: identify the V3D through GET_PARAM (the
 * same queries Mesa's v3d_get_device_info() makes on Linux), create the
 * compiler, and manage buffer objects through the backend. */
#include "mfv3d.h"

#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "broadcom/common/v3d_device_info.h"
#include "broadcom/compiler/v3d_compiler.h"
#include "compiler/glsl_types.h"
#include "drm-uapi/v3d_drm.h"

/* v3d_get_device_info() takes a bare ioctl function, so route it through the
 * device being initialised. Device init is single-threaded. */
static struct mf_device *g_init_dev;

static int
mf_devinfo_ioctl(int fd, unsigned long request, void *arg)
{
   (void)fd;
   if (request != DRM_IOCTL_V3D_GET_PARAM || !g_init_dev || !g_init_dev->ops->get_param) {
      errno = ENOTTY;
      return -1;
   }
   struct drm_v3d_get_param *p = arg;
   uint64_t v = 0;
   if (!g_init_dev->ops->get_param(g_init_dev->backend, p->param, &v)) {
      errno = EINVAL;
      return -1;
   }
   p->value = v;
   return 0;
}

/* Referenced by compat/include/xf86drm.h. The IOKit DRM shim replaces this. */
int
pectin_drm_ioctl(int fd, unsigned long request, void *arg)
{
   return mf_devinfo_ioctl(fd, request, arg);
}

bool
mf_device_init(struct mf_device *dev, const struct mf_backend_ops *ops, void *backend)
{
   memset(dev, 0, sizeof(*dev));
   dev->ops = ops;
   dev->backend = backend;
   dev->devinfo = calloc(1, sizeof(*dev->devinfo));
   if (!dev->devinfo)
      return false;

   g_init_dev = dev;
   bool ok = v3d_get_device_info(-1, dev->devinfo, mf_devinfo_ioctl);
   g_init_dev = NULL;
   if (!ok || dev->devinfo->ver != 71) {
      free(dev->devinfo);
      dev->devinfo = NULL;
      return false;
   }
   dev->has_draw_index_record = v3d_device_has_draw_index(dev->devinfo);

   glsl_type_singleton_init_or_ref();
   /* No inline uniform buffers: Metal constant buffers are real UBOs. */
   dev->compiler = v3d_compiler_init(dev->devinfo, 0);
   return dev->compiler != NULL;
}

void
mf_device_set_strategy_threads(struct mf_device *dev, unsigned n)
{
   ((struct v3d_compiler *)dev->compiler)->strategy_threads = n;
}

void
mf_device_finish(struct mf_device *dev)
{
   if (dev->csd_shared_bo)
      mf_bo_destroy(dev, dev->csd_shared_bo);
   if (dev->csd_unif_bo)
      mf_bo_destroy(dev, dev->csd_unif_bo);
   mf_shader_cache_free(dev);
   if (dev->compiler)
      v3d_compiler_free(dev->compiler);
   glsl_type_singleton_decref();
   free(dev->devinfo);
   memset(dev, 0, sizeof(*dev));
}

/* Shaders are compiled (and their code uploaded) on several threads at once,
 * outside the callers' locks: the back ends' allocation bookkeeping is
 * serialised here. */
static pthread_mutex_t g_bo_lock = PTHREAD_MUTEX_INITIALIZER;

struct mf_bo *
mf_bo_create_ex(struct mf_device *dev, uint32_t size, const char *name, bool need_map)
{
   struct mf_bo *bo = calloc(1, sizeof(*bo));
   if (!bo)
      return NULL;
   size = (size + 4095u) & ~4095u;
   pthread_mutex_lock(&g_bo_lock);
   const bool ok = dev->ops->bo_alloc_ex
                      ? dev->ops->bo_alloc_ex(dev->backend, size, name, need_map, bo)
                      : dev->ops->bo_alloc(dev->backend, size, name, bo);
   pthread_mutex_unlock(&g_bo_lock);
   if (!ok) {
      free(bo);
      return NULL;
   }
   if (name)
      strlcpy(bo->name, name, sizeof(bo->name));
   return bo;
}

struct mf_bo *
mf_bo_create(struct mf_device *dev, uint32_t size, const char *name)
{
   return mf_bo_create_ex(dev, size, name, true);
}

void
mf_bo_destroy(struct mf_device *dev, struct mf_bo *bo)
{
   if (!bo)
      return;
   pthread_mutex_lock(&g_bo_lock);
   dev->ops->bo_free(dev->backend, bo);
   pthread_mutex_unlock(&g_bo_lock);
   free(bo);
}

/* ------------------------------------------------------------------------ */
/* Lightweight per-frame phase timing counters                              */
/* ------------------------------------------------------------------------ */

static pthread_mutex_t g_perf_lock = PTHREAD_MUTEX_INITIALIZER;
static struct mf_perf_counters g_perf;

uint64_t
mf_perf_now_ns(void)
{
#ifdef CLOCK_UPTIME_RAW
   return clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
#else
   struct timespec ts;
   clock_gettime(CLOCK_MONOTONIC, &ts);
   return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
#endif
}

void
mf_perf_record_setup(uint64_t air_ns, uint64_t variant_ns)
{
   pthread_mutex_lock(&g_perf_lock);
   g_perf.air_ns += air_ns;
   g_perf.variant_ns += variant_ns;
   pthread_mutex_unlock(&g_perf_lock);
}

void
mf_perf_record_compile(uint64_t compiler_ns, uint64_t total_ns, bool cached, bool disk_hit,
                       bool disk_attempt, bool stored)
{
   pthread_mutex_lock(&g_perf_lock);
   g_perf.compiler_ns += compiler_ns;
   g_perf.cache_ns += total_ns - compiler_ns;
   g_perf.mem_hits += cached && !disk_hit;
   g_perf.disk_hits += disk_hit;
   g_perf.builds += !cached;
   g_perf.disk_attempts += disk_attempt;
   g_perf.stored += stored;
   pthread_mutex_unlock(&g_perf_lock);
}

void mfcs_perf_scanout(uint64_t acquire_ns, int slot, int fresh, int full, int fused,
                       int same_source, int other_slot, int lost, int remapped)
{
   pthread_mutex_lock(&g_perf_lock);
   g_perf.acquire_ns += acquire_ns;
   g_perf.direct += slot >= 0;
   g_perf.staged += slot < 0;
   g_perf.first_slot += slot == 0;
   g_perf.same_source += !!same_source;
   g_perf.other_slot += !!other_slot;
   g_perf.lost += !!lost;
   g_perf.remapped += !!remapped;
   g_perf.fresh += !!fresh;
   g_perf.full += !!full;
   g_perf.fused += !!fused;
   pthread_mutex_unlock(&g_perf_lock);
}

void
mf_perf_record_csd(uint64_t ns, const char *name)
{
   mf_perf_trace("C%s:%llu", name ? name : "?", (unsigned long long)(ns / 1000u));
   pthread_mutex_lock(&g_perf_lock);
   g_perf.csd_ns += ns;
   g_perf.csd_count++;
   if (ns >= g_perf.csd_top_ns) {
      g_perf.csd_top_ns = ns;
      if (name)
         strlcpy(g_perf.csd_top_name, name, sizeof(g_perf.csd_top_name));
   }
   pthread_mutex_unlock(&g_perf_lock);
}

void
mf_perf_record_shadow_tfu(uint64_t ns)
{
   mf_perf_trace("T%llu", (unsigned long long)(ns / 1000u));
   pthread_mutex_lock(&g_perf_lock);
   g_perf.shadow_tfu_ns += ns;
   pthread_mutex_unlock(&g_perf_lock);
}

void
mf_perf_record_shadow_hit(void)
{
   pthread_mutex_lock(&g_perf_lock);
   g_perf.shadow_hits++;
   pthread_mutex_unlock(&g_perf_lock);
}

void
mf_perf_record_shadow_miss(void)
{
   pthread_mutex_lock(&g_perf_lock);
   g_perf.shadow_misses++;
   pthread_mutex_unlock(&g_perf_lock);
}

void
mf_perf_record_mfrp(uint64_t ns, const struct mf_job *job, enum mf_rp_end reason, unsigned pending)
{
   pthread_mutex_lock(&g_perf_lock);
   g_perf.mfrp_ns += ns;
   g_perf.mfrp_passes++;
   if (pending) {
      ++g_perf.queued_passes;
      if (pending > 1) ++g_perf.queued_behind;
      if (job && job->rt[0].surf.bo && job->rt[0].surf.bo->surface_id) ++g_perf.queued_surfaces;
   }
   if (job && !job->failed) {
      const uint32_t bcl = job->bcl.next - job->bcl.base;
      const uint32_t indirect = job->indirect.next - job->indirect.base;
      const uint32_t rcl = job->rcl.next - job->rcl.base;
      if (bcl > g_perf.rp_bcl_peak) g_perf.rp_bcl_peak = bcl;
      if (indirect > g_perf.rp_indirect_peak) g_perf.rp_indirect_peak = indirect;
      if (rcl > g_perf.rp_rcl_peak) g_perf.rp_rcl_peak = rcl;
      g_perf.rp_cl_splits += reason == MF_RP_LIST;
      g_perf.rp_resource_splits += reason == MF_RP_RESOURCE;
      g_perf.rp_barriers += reason == MF_RP_BARRIER;
      g_perf.rp_st_emit += job->perf_st_emit;
      g_perf.rp_st_grid += job->perf_st_grid;
      g_perf.rp_st_full += job->perf_st_emit == job->perf_st_grid;
   }
   pthread_mutex_unlock(&g_perf_lock);
}

void
mf_perf_record_mfws(uint64_t ns)
{
   pthread_mutex_lock(&g_perf_lock);
   g_perf.mfws_ns += ns;
   g_perf.mfws_flushes++;
   pthread_mutex_unlock(&g_perf_lock);
}

void
mf_perf_record_sync(uint64_t ns, uint64_t synced_bytes, uint64_t skipped_bytes,
                    uint32_t calls, uint32_t skipped)
{
   pthread_mutex_lock(&g_perf_lock);
   g_perf.sync_ns += ns;
   g_perf.sync_bytes += synced_bytes;
   g_perf.sync_skipped_bytes += skipped_bytes;
   g_perf.sync_calls += calls;
   g_perf.sync_skipped += skipped;
   pthread_mutex_unlock(&g_perf_lock);
}

void
mf_perf_record_kcall(enum mf_perf_kcall kind, uint64_t ns, uint64_t gpu_us)
{
   pthread_mutex_lock(&g_perf_lock);
   switch (kind) {
   case MF_PERF_K_CL_SUBMIT: g_perf.k_cl_submit_ns += ns; g_perf.k_cl_submits++; break;
   case MF_PERF_K_WAIT:      g_perf.k_wait_ns += ns; g_perf.k_waits++; break;
   case MF_PERF_K_CL_SYNC:   g_perf.k_cl_sync_ns += ns; g_perf.k_cl_sync_gpu_us += gpu_us; g_perf.k_cl_syncs++; break;
   case MF_PERF_K_TFU:       g_perf.k_tfu_ns += ns; g_perf.k_tfu_gpu_us += gpu_us; g_perf.k_tfus++; break;
   case MF_PERF_K_CSD:       g_perf.k_csd_ns += ns; g_perf.k_csd_gpu_us += gpu_us; g_perf.k_csds++; break;
   case MF_PERF_K_BUSY:      g_perf.k_busy++; break;
   }
   pthread_mutex_unlock(&g_perf_lock);
}

void
mf_perf_record_job_latency(uint64_t ns)
{
   pthread_mutex_lock(&g_perf_lock);
   g_perf.job_lat_ns += ns;
   g_perf.job_lats++;
   pthread_mutex_unlock(&g_perf_lock);
}

void
mf_perf_record_flush(uintptr_t caller, uint64_t ns, bool had_work)
{
   const unsigned nt = sizeof(g_perf.flush_top) / sizeof(g_perf.flush_top[0]);
   pthread_mutex_lock(&g_perf_lock);
   g_perf.flush_calls++;
   g_perf.flush_ns += ns;
   if (had_work) {
      pthread_mutex_unlock(&g_perf_lock);
      mf_perf_trace("F%llu", (unsigned long long)(ns / 1000u));
      pthread_mutex_lock(&g_perf_lock);
      g_perf.flush_work++;
      /* per caller; a full table keeps the callers already in it (first come) */
      for (unsigned i = 0; i < nt; i++) {
         if (g_perf.flush_top[i].ra == caller || !g_perf.flush_top[i].ra) {
            g_perf.flush_top[i].ra = caller;
            g_perf.flush_top[i].n++;
            g_perf.flush_top[i].ns += ns;
            break;
         }
      }
   }
   pthread_mutex_unlock(&g_perf_lock);
}

void
mf_perf_record_job(uint64_t target_px, uint64_t render_px, int load_action)
{
   pthread_mutex_lock(&g_perf_lock);
   g_perf.jobs++;
   g_perf.jobs_target_px += target_px;
   g_perf.jobs_render_px += render_px;
   if (load_action == MF_LOAD_LOAD)
      g_perf.jobs_load++;
   else if (load_action == MF_LOAD_CLEAR)
      g_perf.jobs_clear++;
   pthread_mutex_unlock(&g_perf_lock);
}

static volatile bool g_trace_on;
static char g_trace_buf[8192];
static size_t g_trace_len;

bool
mf_perf_tracing(void)
{
   return __atomic_load_n(&g_trace_on, __ATOMIC_RELAXED);
}

void
mf_perf_set_tracing(bool on)
{
   __atomic_store_n(&g_trace_on, on, __ATOMIC_RELAXED);
}

void
mf_perf_trace(const char *fmt, ...)
{
   if (!mf_perf_tracing())
      return;
   char ev[160];
   va_list ap;
   va_start(ap, fmt);
   int n = vsnprintf(ev, sizeof(ev), fmt, ap);
   va_end(ap);
   if (n <= 0)
      return;
   if ((size_t)n >= sizeof(ev))
      n = (int)sizeof(ev) - 1;
   pthread_mutex_lock(&g_perf_lock);
   if (g_trace_len + (size_t)n + 2 < sizeof(g_trace_buf)) {
      memcpy(g_trace_buf + g_trace_len, ev, (size_t)n);
      g_trace_len += (size_t)n;
      g_trace_buf[g_trace_len++] = ' ';
      g_trace_buf[g_trace_len] = 0;
   }
   pthread_mutex_unlock(&g_perf_lock);
}

size_t
mf_perf_trace_take(char *out, size_t cap)
{
   pthread_mutex_lock(&g_perf_lock);
   size_t n = g_trace_len < cap ? g_trace_len : (cap ? cap - 1 : 0);
   if (cap) {
      memcpy(out, g_trace_buf, n);
      out[n] = 0;
   }
   g_trace_len = 0;
   g_trace_buf[0] = 0;
   pthread_mutex_unlock(&g_perf_lock);
   return n;
}

void
mf_perf_take_reset(struct mf_perf_counters *out)
{
   pthread_mutex_lock(&g_perf_lock);
   if (out)
      *out = g_perf;
   memset(&g_perf, 0, sizeof(g_perf));
   pthread_mutex_unlock(&g_perf_lock);
}

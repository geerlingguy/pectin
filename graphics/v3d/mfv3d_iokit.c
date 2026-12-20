/* mfv3d_iokit.c - libmfv3d backend over IOAccelV3DUserClient (see mfv3d_iokit.h). */
#include "mfv3d_iokit.h"

#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <IOKit/IOKitLib.h>
#include <mach/mach.h>

#include "drm-uapi/v3d_drm.h"


static bool iokit_probe(struct mf_iokit *k, FILE *log);

bool
mf_iokit_open(struct mf_iokit *k, FILE *log)
{
   memset(k, 0, sizeof(*k));
   io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault,
                                                  IOServiceMatching("PectinV3DAccelerator"));
   if (!svc)
      svc = IOServiceGetMatchingService(kIOMainPortDefault,
                                        IOServiceNameMatching("PectinV3DAccelerator"));
   if (!svc) {
      if (log)
         fprintf(log, "iokit: PectinV3DAccelerator service unavailable\n");
      return false;
   }
   io_connect_t conn = 0;
   kern_return_t kr = IOServiceOpen(svc, mach_task_self(), 0, &conn);
   if (kr != KERN_SUCCESS) {
      if (log)
         fprintf(log, "iokit: IOServiceOpen failed: 0x%x\n", kr);
      IOObjectRelease(svc);
      return false;
   }
   k->service = svc;
   k->conn = conn;
   return iokit_probe(k, log);
}

bool
mf_iokit_attach(struct mf_iokit *k, uint32_t conn, FILE *log)
{
   memset(k, 0, sizeof(*k));
   k->conn = conn;
   k->borrowed = true;
   return iokit_probe(k, log);
}

static bool
iokit_probe(struct mf_iokit *k, FILE *log)
{
   const io_connect_t conn = k->conn;
   kern_return_t kr;
   size_t sz = sizeof(k->info);
   kr = IOConnectCallStructMethod(conn, PECTIN_GPU_INFO, NULL, 0, &k->info, &sz);
   if (kr != KERN_SUCCESS || sz < offsetof(PectinGpuInfo, ver)) {
      if (log)
         fprintf(log, "iokit: GET_INFO failed: 0x%x (size %zu)\n", kr, sz);
      mf_iokit_close(k);
      return false;
   }
   /* uAPI v2 probe: v1 kernels answer kIOReturnUnsupported for selector 15.
    * Enabled by default when present (the kernel uses IOLockSleep/Wakeup);
    * set MFV3D_UAPI=1 in the environment to force synchronous v1. */
   uint64_t qs[PECTIN_QUEUE_WORDS];
   uint32_t nq = PECTIN_QUEUE_WORDS;
   const char *force = getenv("MFV3D_UAPI");
   k->has_v2 = (!force || force[0] != '1') &&
               IOConnectCallScalarMethod(conn, PECTIN_QUERY_QUEUE, NULL, 0, qs, &nq) == KERN_SUCCESS;
   k->queued_compute = k->has_v2 && nq == PECTIN_QUEUE_WORDS;
   k->wait_timeout_us = 2000000;
   if (log)
      fprintf(log, "iokit: kernel uAPI %s\n", k->has_v2 ? "v2 (async queue, seqnos, kernel cache sync)" : "v1 (synchronous)");
   return true;
}

/* v2: wait for a seqno; true if it retired and did not fail on the GPU. */
static bool
v2_wait(struct mf_iokit *k, uint64_t seqno)
{
   uint64_t in[3] = { seqno, k->wait_timeout_us, PECTIN_WAIT_RELEASE }, out[5] = { 0 };
   uint32_t no = 5;
   const uint64_t t0 = mf_perf_now_ns();
   kern_return_t kr = IOConnectCallScalarMethod(k->conn, PECTIN_WAIT_SEQNO, in, k->queued_compute ? 3 : 2, out, &no);
   mf_perf_record_kcall(MF_PERF_K_WAIT, mf_perf_now_ns() - t0, 0);
   if (kr != KERN_SUCCESS) {
      k->last_kr = kr;
      return false;
   }
   if (out[2] == seqno) {   /* last_failed */
      k->last_kr = 0xe00002ca; /* kIOReturnIOError, as v1 reports a GPU failure */
      return false;
   }
   return true;
}

void
mf_iokit_close(struct mf_iokit *k)
{
   if (k->conn && !k->borrowed)
      IOServiceClose(k->conn);
   if (k->service)
      IOObjectRelease(k->service);
   k->conn = k->service = 0;
}

bool
mf_iokit_cache_sync(struct mf_iokit *k, const struct mf_bo *bo)
{
   const uint64_t t0 = mf_perf_now_ns();
   uint64_t h = bo->handle;
   kern_return_t kr = IOConnectCallScalarMethod(k->conn, PECTIN_SYNC_BUFFER, &h, 1, NULL, NULL);
   mf_perf_record_sync(mf_perf_now_ns() - t0, (bo->size && bo->size != ~0u) ? (uint64_t)bo->size : 0, 0, 1, 0);
   if (kr != KERN_SUCCESS)
      k->last_kr = kr;
   return kr == KERN_SUCCESS;
}

static bool
io_bo_alloc_ex(void *ctx, uint32_t size, const char *name, bool need_map, struct mf_bo *out)
{
   struct mf_iokit *k = ctx;
   (void)name;
   uint64_t in = size, o[3] = { 0 };
   uint32_t oc = 3;
   kern_return_t kr = IOConnectCallScalarMethod(k->conn, PECTIN_CREATE_BUFFER, &in, 1, o, &oc);
   if (kr != KERN_SUCCESS || oc < 3 || !o[0] || o[1] > 0xffffffffull) {
      k->last_kr = kr;
      return false;
   }
   out->handle = (uint32_t)o[0];
   out->offset = (uint32_t)o[1];
   /* Our size, not the kernel's rounded one: everything we encode (e.g. QMS)
    * stays inside what we asked for. */
   out->size = size;
   if (need_map) {
      mach_vm_address_t addr = 0;
      mach_vm_size_t msize = 0;
      /* The cache mode MUST be passed here: IOUserClient::mapClientMemory64
       * replaces the cache bits chosen by clientMemoryForType (the kext picks
       * kIOMapCopybackCache) with the caller's. Without it the BO is mapped as
       * Device/uncached memory and memset/memcpy (DC ZVA, unaligned or SIMD
       * stores) take alignment faults - the first Pi run died in __bzero here.
       * The stand-in maps its BOs the same way (metal/renderer/resources.h). */
      kr = IOConnectMapMemory64(k->conn, (uint32_t)o[0], mach_task_self(), &addr, &msize,
                                kIOMapAnywhere | kIOMapCopybackCache);
      if (kr != KERN_SUCCESS || !addr || msize < size) {
         k->last_kr = kr;
         uint64_t h = o[0];
         IOConnectCallScalarMethod(k->conn, PECTIN_RELEASE_BUFFER, &h, 1, NULL, NULL);
         return false;
      }
      out->map = (void *)(uintptr_t)addr;
      out->no_sync = false;
      memset(out->map, 0, size);
   } else {
      /* GPU-only BO: never CPU-mapped, so the kext leaves cpu_mapped=false (D4
       * skips it automatically) and already zeroed+cleaned its pages on creation. */
      out->map = NULL;
      out->no_sync = true;
   }
   k->live_bos++;
   return true;
}

static bool
io_bo_alloc(void *ctx, uint32_t size, const char *name, struct mf_bo *out)
{
   return io_bo_alloc_ex(ctx, size, name, true, out);
}

static bool
io_bo_sync(void *ctx, const struct mf_bo *bo)
{
   return mf_iokit_cache_sync((struct mf_iokit *)ctx, bo);
}

static void
io_bo_free(void *ctx, struct mf_bo *bo)
{
   struct mf_iokit *k = ctx;
   if (bo->map)
      IOConnectUnmapMemory64(k->conn, bo->handle, mach_task_self(), (mach_vm_address_t)(uintptr_t)bo->map);
   uint64_t h = bo->handle;
   IOConnectCallScalarMethod(k->conn, PECTIN_RELEASE_BUFFER, &h, 1, NULL, NULL);
   bo->map = NULL;
   k->live_bos--;
}

/* CPU caches: BOs are mapped cacheable (the kernel picks kIOMapCopybackCache).
 * Before a job: clean+invalidate every BO the job references, so the GPU sees
 * CPU writes and no dirty line can later overwrite GPU output. After: the same
 * again, so CPU reads see GPU writes (lines are clean, so clean is a no-op). */
static bool
sync_handles(struct mf_iokit *k, const uint32_t *handles, uint32_t n, uint64_t nosync_mask)
{
   bool ok = true;
   uint64_t sync_ns = 0;
   uint32_t calls = 0, skipped = 0;
   for (uint32_t i = 0; i < n; i++) {
      if (!handles[i])
         continue;
      if (mf_skip_pre_sync(nosync_mask, i)) {
         skipped++;
         continue;
      }
      const uint64_t t0 = mf_perf_now_ns();
      uint64_t h = handles[i];
      kern_return_t kr = IOConnectCallScalarMethod(k->conn, PECTIN_SYNC_BUFFER, &h, 1, NULL, NULL);
      sync_ns += mf_perf_now_ns() - t0;
      calls++;
      if (kr != KERN_SUCCESS) {
         k->last_kr = kr;
         ok = false;
      }
   }
   if (calls || skipped)
      mf_perf_record_sync(sync_ns, 0, 0, calls, skipped);
   return ok;
}

void (*volatile mf_iokit_job_hook)(const uint32_t *handles, uint32_t n, int kind);
static inline void
job_hook(const uint32_t *handles, uint32_t n, int kind)
{
   void (*fn)(const uint32_t *, uint32_t, int) = mf_iokit_job_hook;
   if (fn)
      fn(handles, n, kind);
}

uint64_t
mf_iokit_submit_cl_async(struct mf_iokit *k, const struct mf_submit_cl *s, bool *out_need_post_sync)
{
   job_hook(s->bo_handles, s->bo_handle_count, 0);
   if (out_need_post_sync)
      *out_need_post_sync = false;
   if (!k->has_v2 || s->bo_handle_count > PECTIN_JOB_BUFFERS)
      return 0;
   PectinQueuedCl r2;
   memset(&r2, 0, sizeof(r2));
   r2.cl = (PectinClJob){ .bcl_start = s->bcl_start, .bcl_end = s->bcl_end,
                              .rcl_start = s->rcl_start, .rcl_end = s->rcl_end,
                              .qma = s->qma, .qms = s->qms, .qts = s->qts };
   if (s->prefer_userspace_sync) {
      /* Pre-sync only the non-nosync BOs (skipping pre-synced large textures like big_cache);
       * still pass the full bo_handles[] list so the kernel pins every BO during execution. */
      if (!sync_handles(k, s->bo_handles, s->bo_handle_count, s->bo_nosync_mask))
         return 0;
      r2.flags = 0;
      if (out_need_post_sync)
         *out_need_post_sync = true;
   } else {
      r2.flags = PECTIN_JOB_CACHE_SYNC;
   }
   r2.bo_count = s->bo_handle_count;
   memcpy(r2.bo_handles, s->bo_handles, s->bo_handle_count * sizeof(uint32_t));
   uint64_t seq = 0;
   uint32_t oc = 1;
   uint64_t t0 = mf_perf_now_ns();
   kern_return_t kr = IOConnectCallMethod(k->conn, PECTIN_SUBMIT_CL2, NULL, 0, &r2, sizeof(r2),
                                          &seq, &oc, NULL, NULL);
   mf_perf_record_kcall(MF_PERF_K_CL_SUBMIT, mf_perf_now_ns() - t0, 0);
   if (kr == kIOReturnBusy && k->last_seqno) {
      mf_perf_record_kcall(MF_PERF_K_BUSY, 0, 0);
      /* the kernel caps an application's queued jobs (WindowServer keeps reserved slots):
       * wait for this client's last job, then submit once more */
      (void)v2_wait(k, k->last_seqno);
      oc = 1;
      seq = 0;
      t0 = mf_perf_now_ns();
      kr = IOConnectCallMethod(k->conn, PECTIN_SUBMIT_CL2, NULL, 0, &r2, sizeof(r2), &seq, &oc, NULL, NULL);
      mf_perf_record_kcall(MF_PERF_K_CL_SUBMIT, mf_perf_now_ns() - t0, 0);
   }
   if (kr != KERN_SUCCESS || !seq) {
      k->last_kr = kr;
      return 0;
   }
   k->last_seqno = seq;
   return seq;
}

bool
mf_iokit_wait_seqno(struct mf_iokit *k, uint64_t seqno)
{
   return v2_wait(k, seqno);
}

bool
mf_iokit_finish_cl(struct mf_iokit *k, const struct mf_submit_cl *s, uint64_t seqno, bool post)
{
   if (!mf_iokit_wait_seqno(k, seqno)) return false;
   return !post || sync_handles(k, s->bo_handles, s->bo_handle_count, s->bo_nosync_mask);
}

static bool
io_submit_cl(void *ctx, const struct mf_submit_cl *s)
{
   struct mf_iokit *k = ctx;
   if (k->has_v2 && s->bo_handle_count <= PECTIN_JOB_BUFFERS) {
      struct timespec t0, t1;
      clock_gettime(CLOCK_MONOTONIC, &t0);
      bool need_post = false;
      uint64_t seq = mf_iokit_submit_cl_async(k, s, &need_post);
      if (!seq)
         return false;
      bool ok = mf_iokit_finish_cl(k, s, seq, need_post);
      clock_gettime(CLOCK_MONOTONIC, &t1);
      k->last_job_us = (uint64_t)(t1.tv_sec - t0.tv_sec) * 1000000u + (t1.tv_nsec - t0.tv_nsec) / 1000;
      mf_perf_record_kcall(MF_PERF_K_CL_SYNC, k->last_job_us * 1000u, 0);
      return ok;
   }
   job_hook(s->bo_handles, s->bo_handle_count, 0);
   if (!sync_handles(k, s->bo_handles, s->bo_handle_count, s->bo_nosync_mask))
      return false;
   PectinClJob req = {
      .bcl_start = s->bcl_start, .bcl_end = s->bcl_end,
      .rcl_start = s->rcl_start, .rcl_end = s->rcl_end,
      .qma = s->qma, .qms = s->qms, .qts = s->qts,
   };
   uint64_t us = 0;
   uint32_t oc = 1;
   const uint64_t t0 = mf_perf_now_ns();
   kern_return_t kr = IOConnectCallMethod(k->conn, PECTIN_SUBMIT_CL, NULL, 0, &req, sizeof(req),
                                          &us, &oc, NULL, NULL);
   mf_perf_record_kcall(MF_PERF_K_CL_SYNC, mf_perf_now_ns() - t0, kr == KERN_SUCCESS ? us : 0);
   k->last_job_us = us;
   if (kr != KERN_SUCCESS) {
      k->last_kr = kr;
      return false;
   }
   return sync_handles(k, s->bo_handles, s->bo_handle_count, s->bo_nosync_mask);
}

static bool
io_submit_tfu(void *ctx, const struct mf_submit_tfu *s)
{
   struct mf_iokit *k = ctx;
   job_hook(s->bo_handles, 4, 1);
   if (!sync_handles(k, s->bo_handles, 4, s->bo_pre_nosync_mask))
      return false;
   PectinTfuJob req = {
      .icfg = s->icfg, .iia = s->iia, .iis = s->iis, .ica = s->ica, .iua = s->iua,
      .ioa = s->ioa, .ios = s->ios, .ioc = s->v71_ioc,
      .coef = { s->coef[0], s->coef[1], s->coef[2], s->coef[3] },
   };
   uint64_t us = 0;
   uint32_t oc = 1;
   const uint64_t t0 = mf_perf_now_ns();
   kern_return_t kr = IOConnectCallMethod(k->conn, PECTIN_SUBMIT_TFU, NULL, 0, &req, sizeof(req),
                                          &us, &oc, NULL, NULL);
   mf_perf_record_kcall(MF_PERF_K_TFU, mf_perf_now_ns() - t0, kr == KERN_SUCCESS ? us : 0);
   k->last_job_us = us;
   if (kr != KERN_SUCCESS) {
      k->last_kr = kr;
      return false;
   }
   return sync_handles(k, s->bo_handles, 4, s->bo_post_nosync_mask);
}

static bool
io_submit_csd(void *ctx, const struct mf_submit_csd *s)
{
   struct mf_iokit *k = ctx;
   job_hook(s->bo_handles, s->bo_handle_count, 2);
   if (!sync_handles(k, s->bo_handles, s->bo_handle_count, s->bo_pre_nosync_mask))
      return false;
   PectinCsdJob req;
   memcpy(req.cfg, s->cfg, sizeof(req.cfg));
   req.cfg7 = s->cfg7;
   uint64_t us = 0;
   uint32_t oc = 1;
   const uint64_t t0 = mf_perf_now_ns();
   kern_return_t kr;
   if (k->render_pending && k->queued_compute) {
      // The CSD scratch arena is reused between slices. The first slice can
      // run beside an independent render, then must retire before reuse.
      PectinQueuedCsd q = { .csd = req, .bo_count = s->bo_handle_count };
      if (!q.bo_count || q.bo_count > PECTIN_JOB_BUFFERS) return false;
      memcpy(q.bo_handles, s->bo_handles, q.bo_count * sizeof(q.bo_handles[0]));
      uint64_t seq = 0;
      kr = IOConnectCallMethod(k->conn, PECTIN_SUBMIT_CSD2, NULL, 0, &q, sizeof(q), &seq, &oc, NULL, NULL);
      if (kr == KERN_SUCCESS) {
         if (!seq || !mf_iokit_wait_seqno(k, seq)) return false;
         k->last_seqno = seq;
         us = (mf_perf_now_ns() - t0) / 1000;
      }
   } else {
      kr = IOConnectCallMethod(k->conn, PECTIN_SUBMIT_CSD, NULL, 0, &req, sizeof(req),
                               &us, &oc, NULL, NULL);
   }
   mf_perf_record_kcall(MF_PERF_K_CSD, mf_perf_now_ns() - t0, kr == KERN_SUCCESS ? us : 0);
   k->last_job_us = us;
   if (kr != KERN_SUCCESS) {
      k->last_kr = kr;
      return false;
   }
   return sync_handles(k, s->bo_handles, s->bo_handle_count, s->bo_post_nosync_mask);
}

static bool
io_wait_idle(void *ctx)
{
   (void)ctx;   /* submits are synchronous */
   return true;
}

static bool
io_get_param(void *ctx, uint32_t param, uint64_t *value)
{
   struct mf_iokit *k = ctx;
   switch (param) {
   case DRM_V3D_PARAM_V3D_UIFCFG:       return false;
   case DRM_V3D_PARAM_V3D_HUB_IDENT1:   *value = k->info.hub_ident1;  return true;
   case DRM_V3D_PARAM_V3D_HUB_IDENT2:   *value = k->info.hub_ident2;  return true;
   case DRM_V3D_PARAM_V3D_HUB_IDENT3:   *value = k->info.hub_ident3;  return true;
   case DRM_V3D_PARAM_V3D_CORE0_IDENT0: *value = k->info.core_ident0; return true;
   case DRM_V3D_PARAM_V3D_CORE0_IDENT1: *value = k->info.core_ident1; return true;
   case DRM_V3D_PARAM_V3D_CORE0_IDENT2: *value = k->info.core_ident2; return true;
   case DRM_V3D_PARAM_SUPPORTS_TFU:
   case DRM_V3D_PARAM_SUPPORTS_CSD:
   case DRM_V3D_PARAM_SUPPORTS_CACHE_FLUSH:
      *value = 1;
      return true;
   default:
      return false;
   }
}

const struct mf_backend_ops mf_iokit_ops = {
   .bo_alloc = io_bo_alloc,
   .bo_alloc_ex = io_bo_alloc_ex,
   .bo_free = io_bo_free,
   .bo_sync = io_bo_sync,
   .submit_cl = io_submit_cl,
   .submit_tfu = io_submit_tfu,
   .submit_csd = io_submit_csd,
   .wait_idle = io_wait_idle,
   .get_param = io_get_param,
};

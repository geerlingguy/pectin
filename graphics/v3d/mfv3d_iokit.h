/* mfv3d_iokit.h - libmfv3d backend over the Pectin kernel's IOAccelV3DUserClient
 * (drivers/gpu/v3d_service.cpp), using only the existing selectors:
 *   0 GET_INFO, 2 CREATE_BO, 3 FREE_BO, 4 SUBMIT_TFU, 5 SUBMIT_CL, 7 CACHE_SYNC
 * and clientMemoryForType(type = BO handle) for CPU mappings.
 *
 * Queued CL and compute submissions use completion sequence numbers.
 * CPU access and release are ordered after the last resource use. */
#ifndef MFV3D_IOKIT_H
#define MFV3D_IOKIT_H

#include "mfv3d.h"
#include "../../drivers/gpu/jobs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct mf_iokit {
   uint32_t service;      /* io_service_t */
   uint32_t conn;         /* io_connect_t */
   PectinGpuInfo info;
   uint64_t last_job_us;  /* kernel-measured duration of the last submit */
   uint32_t last_kr;      /* kern_return_t of the last failing call */
   uint32_t live_bos;
   /* uAPI v2: async submit + seqnos, found by
    * probing QUERY_QUEUE at open. Set MFV3D_UAPI=1 in the environment to force v1. */
   bool has_v2;
   bool queued_compute;       /* extended queue statistics and CSD2 */
   unsigned render_pending;   /* retained AIR passes on this connection */
   bool borrowed;              /* conn belongs to someone else (mf_iokit_attach) */
   uint64_t last_seqno;
   uint32_t wait_timeout_us;   /* WAIT_SEQNO timeout for synchronous submits (default 2 s) */
};

extern const struct mf_backend_ops mf_iokit_ops;

/* Use a user client someone else opened (e.g. the Metal stand-in's), so BO
 * handles are shared with it; close does not close the connection. */
bool mf_iokit_attach(struct mf_iokit *k, uint32_t conn, FILE *log);

/* Find PectinV3DAccelerator, open a user client and read GET_INFO. */
bool mf_iokit_open(struct mf_iokit *k, FILE *log);
/* Close the user client; the kernel frees any BO this client still owns. */
void mf_iokit_close(struct mf_iokit *k);
/* CACHE_SYNC (clean + invalidate the CPU cache lines of a BO). */
bool mf_iokit_cache_sync(struct mf_iokit *k, const struct mf_bo *bo);
/* Called before every V3D submission (CL, TFU, CSD) when set: the RX 580 compositing path waits there for
 * writebacks into Pi RAM it left running (graphics/metal/polaris_rx.inc, lazy present). */
extern void (*volatile mf_iokit_pre_gpu)(void);
/* uAPI v2 async CL submit: returns seqno (> 0) on success, 0 on failure.
 * When s->bo_nosync_mask != 0, skips kernel-wide cache sync (pre-syncs only
 * non-nosync BOs) and sets *out_need_post_sync = true so the caller syncs
 * the target BO after mf_iokit_wait_seqno(). */
uint64_t mf_iokit_submit_cl_async(struct mf_iokit *k, const struct mf_submit_cl *s, bool *out_need_post_sync);
/* Complete cache maintenance after an asynchronous render receipt. */
bool mf_iokit_finish_cl(struct mf_iokit *k, const struct mf_submit_cl *s, uint64_t seqno, bool post);
/* uAPI v2 wait for a submitted seqno; false on timeout or GPU failure. */
bool mf_iokit_wait_seqno(struct mf_iokit *k, uint64_t seqno);

#ifdef __cplusplus
}
#endif

#endif

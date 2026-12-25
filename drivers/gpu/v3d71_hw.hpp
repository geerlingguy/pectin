#pragma once
/* Broadcom VideoCore VII (V3D 7.1.7) Hardware Abstraction Layer.
 *
 * Implements power-on/reset (PM_GRAFX_2712 + V3D_SMS), 4 GiB flat 1-level MMU,
 * Buffer Object (BO) lifecycle, TFU 2D blit engine, CLE 3D binning/rendering
 * with dynamic OOM overflow pool, and CSD 12/16-QPU SIMD16 compute engine.
 */

#include <stddef.h>
#include <stdint.h>

#include "vma2_kpi.hpp"
#include "jobs.h"
#include "completion.hpp"
#include "../display/transfer.hpp"

namespace pectin::v3d {

using TfuJobReq = PectinTfuJob;
using ClJobReq = PectinClJob;
using ClBatchReq = PectinClBatch;
using CsdJobReq = PectinCsdJob;

using DeviceInfo = PectinGpuInfo;

struct BoCreateResult {
    uint32_t handle;
    uint32_t gpu_va;
    uint64_t aligned_size;
};

bool init() noexcept;
bool is_online() noexcept;

struct PerfStats {
    uint64_t cl_us;
    uint64_t csd_us;
    uint64_t tfu_us;
    uint64_t alloc_bytes;
    uint64_t recoveries;
    uint64_t failed_resets;
    uint64_t address_bytes, address_holes, address_lost_bytes; // GPU address space
    uint64_t deadline_extensions; // control-list jobs given more time while still advancing
    uint64_t timeouts, page_faults, out_of_memory; // queued jobs that failed, by reason
};

void query_info(DeviceInfo &out) noexcept;
void query_perf_stats(PerfStats &out) noexcept;
/* The last page fault of a queued job: its number, the address, start and size of the buffer there, whether the
 * job listed it (bit 0; older faults in the higher bits). Then pairs of a high and a low half: the unit that asked
 * and the MMU control register; status, then position, of the binning and the rendering list. Then the milliseconds
 * since a buffer at the address was freed (all ones: never), start and size of the buffer in the 64 KiB before it,
 * and last the page table entry with the job's type, whether it was the desktop's (bit 8) and listed that buffer
 * before (bit 16). */
extern uint64_t last_fault[11];
/* The last binning timeout: list start and current address (high and low half), hub interrupt status and page table
 * entry of the start, the physical address that entry should have, and the list's first eight bytes for the CPU. */
extern uint64_t last_stall[4];
/* BO ownership: every user-client BO records an opaque owner id (the user client's address).
 * Free, map and cache-sync only succeed for the owner; release_owner frees everything a client
 * left behind when it closes. Driver-internal BOs (OOM overflow, scanout FB) use kKernelOwner
 * and can never be freed from user space. Note: all clients still share one GPU address space,
 * so a submitted control list can reach any mapped GPU VA; this is not a security boundary. */
inline constexpr uintptr_t kKernelOwner = 0u;
bool create_bo(size_t req_size, uintptr_t owner, BoCreateResult &out) noexcept;
bool import_iosurface(uint32_t surface_id, task_t task, uintptr_t owner, BoCreateResult &out) noexcept;
/* one of the two buffers of a display */
bool map_screen_buffer(uint32_t display, uint32_t index, uint64_t phys_addr, size_t size_bytes,
                       BoCreateResult &out) noexcept;
/* Associate a WindowServer-owned BGRA conversion BO with the source IOSurface.
 * Present uses the swap's IOSurface identity and the kernel's destination. */
bool register_scanout_conversion(uint32_t surface_id, task_t task, uintptr_t owner,
                                 uint32_t handle, uint32_t pitch) noexcept;
bool missing_conversion(uint32_t surface_id, task_t task, uintptr_t owner,
                        display::CopyTiming &waits) noexcept;
display::CopyResult present_iosurface_on_scanout(uint32_t surface_id, task_t task, uintptr_t owner, uint32_t port,
                                 uint32_t buffer, uint64_t phys, uint32_t capacity,
                                 display::Raster output, display::Raster &layout,
                                 display::CopyTiming &waits) noexcept;
bool destroy_bo(uint32_t handle, uintptr_t owner) noexcept;
uint32_t release_owner(uintptr_t owner) noexcept;
IOMemoryDescriptor *retain_bo_memory(uint32_t handle, uintptr_t owner) noexcept;
bool cache_sync_bo(uint32_t handle, uintptr_t owner) noexcept;
/* A buffer held for the HEVC decoder. It can be in one decoder session only and cannot be
 * freed until codec_unpin. With abandon it stays allocated until reboot, owned by nobody. */
struct CodecPin {
    uint32_t handle;
    IOMemoryDescriptor *md;
    void *cpu;
    size_t bytes;
    const volatile bool *mapped;    /* a client has or had a CPU mapping */
};
[[nodiscard]] bool codec_pin(uint32_t handle, uintptr_t owner, size_t need, CodecPin &out) noexcept;
void codec_unpin(CodecPin &pin, bool abandon) noexcept;

bool submit_tfu(const TfuJobReq &req, uintptr_t owner, uint64_t *elapsed_us) noexcept;
bool submit_cl(const ClJobReq &req, uintptr_t owner, uint64_t *elapsed_us) noexcept;
bool submit_cl_batch(const ClBatchReq &req, uintptr_t owner, uint64_t *elapsed_us) noexcept;
bool submit_csd(const CsdJobReq &req, uintptr_t owner, uint64_t *elapsed_us) noexcept;

/* ---- uAPI v2: asynchronous submission with seqnos (selectors 12-15) ----------------
 *
 * Jobs go into one kernel FIFO, run by a kernel worker thread in submission
 * order, and complete with a monotonically increasing 64-bit seqno. The v1
 * synchronous selectors keep working and are serialised with the worker
 * through the same V3D lock, so the stand-in and v2 clients can share the GPU.
 *
 * Every v2 job carries the list of BO handles it uses. They are validated
 * (caller-owned or the scanout FB) and pinned until the job retires: FREE_BO
 * of a pinned BO fails, and a closing client's queued jobs are cancelled and
 * its running job waited for before its BOs are freed. With kV2FlagCacheSync
 * the kernel does the CPU cache maintenance (clean+invalidate) of all listed
 * BOs before the job and invalidate after it, replacing one CACHE_SYNC call
 * per BO per job. */
inline constexpr uint32_t kV2MaxJobBos = PECTIN_JOB_BUFFERS;
inline constexpr uint32_t kV2FlagCacheSync = PECTIN_JOB_CACHE_SYNC;
using ClJobReqV2 = PectinQueuedCl;
using TfuJobReqV2 = PectinQueuedTfu;

struct QueueStatus {
    uint64_t submitted;    /* last seqno handed out */
    uint64_t completed;    /* every job <= this has retired (ok, failed or cancelled) */
    uint64_t last_failed;  /* seqno of the most recent job that failed on the GPU, 0 if none */
    uint64_t failed_jobs;
    uint32_t queued;
    uint64_t paired;
    JobOutcome outcome;    // For the requested sequence only. Separate from queue statistics.
    JobFault fault;        // Why job last_failed failed, while the history still holds it.
};

enum class V2Result : uint32_t { kOk = 0, kBadArgs, kRejected, kQueueFull, kOffline };

/* Queue a job; on kOk *seqno is its completion seqno. */
V2Result submit_cl_v2(const ClJobReqV2 &req, uintptr_t owner, uint64_t *seqno) noexcept;
V2Result submit_csd_v2(const PectinQueuedCsd &req, uintptr_t owner, uint64_t *seqno) noexcept;
V2Result submit_tfu_v2(const TfuJobReqV2 &req, uintptr_t owner, uint64_t *seqno) noexcept;
/* Wait until job 'seqno' has retired, or timeout_us has passed (0 = just poll).
 * Returns true when retired; 'st' is filled either way. */
bool wait_seqno(uint64_t seqno, uint64_t timeout_us, QueueStatus &st, uintptr_t release_owner = 0) noexcept;
void query_queue(QueueStatus &st) noexcept;
/* Cancel the owner's queued v2 jobs and wait for its running one (client close). */
void quiesce_owner(uintptr_t owner) noexcept;

}  // namespace pectin::v3d

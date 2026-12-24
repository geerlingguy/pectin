/* Broadcom VideoCore VII (V3D 7.1.7) hardware driver implementation. */

#include "v3d71_hw.hpp"
#include "diagnostics.hpp"
#include "display_mapping.hpp"
#include "conversion.hpp"
#include "address_index.hpp"
#include "buffer_use.hpp"
#include "recovery.hpp"
#include "platform.hpp"
#include "vc_mailbox.hpp"
#include "uart_log.hpp"

namespace pectin::display {
void direct_job_done(uint64_t seqno, bool ok) noexcept;
bool owns_dual_presentation(uintptr_t owner) noexcept;
}
namespace pectin::v3d_svc {
void account_gpu_time(uintptr_t owner, uint64_t busy_us) noexcept;
}

namespace pectin::v3d {

namespace {

/* Verified BCM2712 V3D 7.1.7 physical hardware map */
inline constexpr uint64_t kPmBasePhys     = 0x107d200000ULL;
inline constexpr uint64_t kV3dHubPhys     = 0x1002000000ULL;
inline constexpr uint64_t kV3dCore0Phys   = 0x1002008000ULL;
inline constexpr uint64_t kV3dSmsPhys     = 0x1002030800ULL;

/* Low-RAM V3D MMU arenas (below 0x08000000 initramfs and 0x40000000 XNU RAM) */
inline constexpr uint64_t kV3dScratchPhys = 0x06001000ULL;  /* 4 KiB illegal-addr scratch */
inline constexpr uint64_t kV3dPtPhys      = 0x06400000ULL;  /* 4 MiB flat 1-level PT */
inline constexpr uint32_t kV3dPtBytes     = 4u * 1024u * 1024u;
inline constexpr uint32_t kV3dPtEntries   = kV3dPtBytes / 4u;  /* 1M x 4 KiB = 4 GiB VA */

/* PM_GRAFX_2712 */
inline constexpr uint32_t kPmPassword  = 0x5a000000u;
inline constexpr uint32_t kPmGrafx2712 = 0x304u;
inline constexpr uint32_t kPmV3dRstn   = (1u << 6);

/* V3D 7.1 HUB registers */
inline constexpr uint32_t kHubIdent0    = 0x00008u;
inline constexpr uint32_t kHubIdent1    = 0x0000cu;
inline constexpr uint32_t kHubIdent2    = 0x00010u;
inline constexpr uint32_t kHubIdent3    = 0x00014u;
inline constexpr uint32_t kHubIntSts    = 0x00050u;
inline constexpr uint32_t kHubIntClr    = 0x00058u;
inline constexpr uint32_t kHubIntMskSet = 0x00060u;
inline constexpr uint32_t kHubIntMskClr = 0x00064u;
inline constexpr uint32_t kHubIntTfuC   = (1u << 1);
inline constexpr uint32_t kHubIntMmuCap = (1u << 3);
inline constexpr uint32_t kHubIntMmuPti = (1u << 4);
inline constexpr uint32_t kHubIntMmuWrv = (1u << 5);
inline constexpr uint32_t kHubIntMmuErr = kHubIntMmuWrv | kHubIntMmuPti | kHubIntMmuCap;
inline constexpr uint32_t kHubIrqMask   = kHubIntTfuC | kHubIntMmuErr;

/* BCM2712 V3D 7.1 GIC-400 SPIs (bcm2712-rpi-5-b.dtb + Linux drivers/gpu/drm/v3d/v3d_irq.c):
 *   source 0: HUB   (TFU + MMU) = GIC_SPI 250 -> GIC INTID 282
 *   source 1: CORE0 (CL + CSD)  = GIC_SPI 249 -> GIC INTID 281 */
inline constexpr uint32_t kV3dHubIntId   = 282u;
inline constexpr uint32_t kV3dCore0IntId = 281u;
inline constexpr uint32_t kDefaultIrqFastSpinUs = 200u;
inline constexpr uint32_t kDefaultQueueSpinUs   = 60u;
inline constexpr uint32_t kDefaultWaitSpinUs    = 50u;

/* V3D 7.1 TFU registers (HUB offsets) */
inline constexpr uint32_t kTfuCs      = 0x00700u;
inline constexpr uint32_t kTfuIcfg    = 0x00708u;
inline constexpr uint32_t kTfuIia     = 0x0070cu;
inline constexpr uint32_t kTfuIca     = 0x00710u;
inline constexpr uint32_t kTfuIis     = 0x00714u;
inline constexpr uint32_t kTfuIua     = 0x00718u;
inline constexpr uint32_t kTfuIoc     = 0x0071cu;
inline constexpr uint32_t kTfuIoa     = 0x00720u;
inline constexpr uint32_t kTfuIos     = 0x00724u;
inline constexpr uint32_t kTfuCoef0   = 0x00728u;
inline constexpr uint32_t kTfuCoef1   = 0x0072cu;
inline constexpr uint32_t kTfuCoef2   = 0x00730u;
inline constexpr uint32_t kTfuCoef3   = 0x00734u;
inline constexpr uint32_t kTfuIcfgIoc = (1u << 0);

/* V3D 7.1 MMU registers (HUB offsets) */
inline constexpr uint32_t kMmucControl       = 0x01000u;
inline constexpr uint32_t kMmucEnable        = (1u << 0);
inline constexpr uint32_t kMmucFlush         = (1u << 1);
inline constexpr uint32_t kMmucFlushing      = (1u << 2);
inline constexpr uint32_t kMmuCtl            = 0x01200u;
inline constexpr uint32_t kMmuCtlEnable      = (1u << 0);
inline constexpr uint32_t kMmuCtlTlbClear    = (1u << 2);
inline constexpr uint32_t kMmuCtlTlbClearing = (1u << 7);
inline constexpr uint32_t kMmuCtlWrvInt      = (1u << 10);
inline constexpr uint32_t kMmuCtlWrvAbort    = (1u << 11);
inline constexpr uint32_t kMmuCtlPtiEnable   = (1u << 16);
inline constexpr uint32_t kMmuCtlPtiInt      = (1u << 18);
inline constexpr uint32_t kMmuCtlPtiAbort    = (1u << 19);
inline constexpr uint32_t kMmuCtlCapInt      = (1u << 25);
inline constexpr uint32_t kMmuCtlCapAbort    = (1u << 26);
inline constexpr uint32_t kMmuPtPaBase       = 0x01204u;
inline constexpr uint32_t kMmuIllegalAddr    = 0x01230u;
inline constexpr uint32_t kMmuIllegalEnable  = (1u << 31);
inline constexpr uint32_t kMmuVioId          = 0x0122cu;   /* which unit asked for the address */
inline constexpr uint32_t kMmuVioAddr        = 0x01234u;
inline constexpr uint32_t kMmuDebugInfo      = 0x01238u;

/* V3D 7.1 CORE0 registers */
inline constexpr uint32_t kCtlIdent0    = 0x00000u;
inline constexpr uint32_t kCtlIdent1    = 0x00004u;
inline constexpr uint32_t kCtlIdent2    = 0x00008u;
inline constexpr uint32_t kCtlSlcaCtl   = 0x00024u;
inline constexpr uint32_t kCtlL2tcaCtl  = 0x00030u;
inline constexpr uint32_t kCtlL2tFlSta  = 0x00034u;
inline constexpr uint32_t kCtlL2tFlEnd  = 0x00038u;
inline constexpr uint32_t kCtlIntSts    = 0x00050u;
inline constexpr uint32_t kCtlIntClr    = 0x00058u;
inline constexpr uint32_t kCtlIntMskSet = 0x00060u;
inline constexpr uint32_t kCtlIntMskClr = 0x00064u;
inline constexpr uint32_t kIntFrDone    = (1u << 0);
inline constexpr uint32_t kIntFlDone    = (1u << 1);
inline constexpr uint32_t kIntOutOMem   = (1u << 2);
inline constexpr uint32_t kIntCsdDoneV7 = (1u << 6);
inline constexpr uint32_t kCoreIrqMask  = kIntFrDone | kIntFlDone | kIntOutOMem | kIntCsdDoneV7;

/* V3D 7.1 CLE registers (CORE0 offsets) */
inline constexpr uint32_t kCleCt0Cs  = 0x00100u;
inline constexpr uint32_t kCleCt1Cs  = 0x00104u;
inline constexpr uint32_t kCleCt0Ea  = 0x00108u;
inline constexpr uint32_t kCleCt0Ca  = 0x00110u;
inline constexpr uint32_t kCleCt0Ra  = 0x00118u;  /* CT1CA and CT1RA follow at +4 */
inline constexpr uint32_t kCleCt0Qts = 0x0015cu;
inline constexpr uint32_t kCleCt0Qba = 0x00160u;
inline constexpr uint32_t kCleCt1Qba = 0x00164u;
inline constexpr uint32_t kCleCt0Qea = 0x00168u;
inline constexpr uint32_t kCleCt1Qea = 0x0016cu;
inline constexpr uint32_t kCleCt0Qma = 0x00170u;
inline constexpr uint32_t kCleCt0Qms = 0x00174u;
inline constexpr uint32_t kPtbBpca   = 0x00300u;
inline constexpr uint32_t kPtbBpcs   = 0x00304u;
inline constexpr uint32_t kPtbBpoa   = 0x00308u;
inline constexpr uint32_t kPtbBpos   = 0x0030cu;

/* V3D 7.1 CSD registers (CORE0 offsets) */
inline constexpr uint32_t kCsdStatus     = 0x00900u;
inline constexpr uint32_t kCsdQueuedCfg0 = 0x00930u;
inline constexpr uint32_t kCsdQueuedCfg7 = 0x0094cu;

inline constexpr uint32_t kMaxBos = 8192u;
// Every hole ends where a live buffer starts, so there are never more holes than buffers.
inline constexpr uint32_t kMaxFreeSpans = kMaxBos;
inline constexpr size_t kMaxBoBytes = 1024u * 1024u * 1024u;

enum BoKind : uint8_t {
    kBoKindAlloc = 0,
    kBoKindIOSurface = 1,
    kBoKindPhys = 2,
};

using BufferPages = PageArena<kV3dPtEntries, kMaxFreeSpans>;
using BufferIndex = AddressIndex<BufferPages, kMaxBos>;
static_assert(BufferIndex::extent == kV3dPtEntries * PageTable::unit);

struct BoEntry {
    bool used;
    uint8_t kind;
    bool prepared;
    BufferUse use;  /* uAPI v2: queued/running jobs that reference this BO */
    bool cpu_mapped;           /* Mapped through IOSurface or IOConnectMapMemory. */
    bool tile_scratch_cleaned; /* Initial cache clean completed for GPU-only tile scratch. */
    uint32_t handle;
    uint32_t gpu_va;
    uint32_t num_pages_4k;
    uint32_t va_alloc_pages;
    size_t size_bytes;
    IOBufferMemoryDescriptor *mem;
    IOSurface *iosurf;
    IOMemoryDescriptor *ext_md;
    IOMemoryMap *iomap;
    void *kvaddr;
    uintptr_t owner; /* opaque user-client id; kKernelOwner for driver-internal BOs */
    IOSurface *scanout_source;
    uint32_t scanout_pitch;
    bool codec;             /* pinned by codec_pin */
};

struct IrqState {
    bool enabled;           /* both HUB (282) and CORE0 (281) IRQs registered and active */
    bool relay_armed;       /* EL2 SPI relay HVC accepted for INTIDs 281 & 282 */
    uint32_t fast_spin_us;  /* bounded masked-IRQ spin before sleeping (default 400 us) */
    IOService *nub;         /* retained /arm-io/v3d AppleARMIODevice */
    IOSimpleLock *lock;     /* spinlock synchronizing ISR & waiter (always taken with IRQs masked) */
    uint32_t pending_hub;   /* latched HUB INT_STS bits */
    uint32_t pending_core;  /* latched CORE0 INT_STS bits */
    uint32_t wait_hub_mask; /* HUB bits current waiter is blocked on */
    uint32_t wait_core_mask;/* CORE0 bits current waiter is blocked on */
    uint32_t armed_hub_mask;/* HUB bits ISR is currently allowed to consume */
    uint32_t armed_core_mask;/* CORE0 bits ISR is currently allowed to consume */
    bool waiting;           /* true while waiter is armed on wait_event */
    uint32_t wait_event;    /* XNU wait_event_t address */
    uint64_t hub_irqs;
    uint64_t core_irqs;
    uint64_t wakes;
    uint64_t fast_hits;
    uint64_t irq_waits;
    uint64_t timeouts;
    uint64_t extensions;    /* control-list deadlines extended because the CLE moved */
};

struct State {
    bool online;
    JobFault fault;                 /* first failure of the running job (worker, hw_lock) */
    uint64_t fault_address;         /* of its page fault */
    uint64_t faults[5];             /* failed jobs by JobFault */
    Recovery recovery;
    TileReserve tiles;
    uintptr_t direct_owner;   /* client whose direct (v1) job is running, 0 if none (lock) */
    MappingChanges mappings;
    IOLock *lock;     /* protects BO table, VA allocator, pins (never held across HW execution) */
    IOLock *hw_lock;  /* serializes ALL V3D hardware registers (lock order: hw_lock > lock) */
    MmioRegion pm;
    MmioRegion sms;
    MmioRegion hub;
    MmioRegion core0;
    MmioRegion pt_map;
    MmioRegion scratch_map;
    volatile uint32_t *pt;

    uint32_t hub_ident0, hub_ident1, hub_ident2, hub_ident3;
    uint32_t core_ident0, core_ident1, core_ident2;
    uint32_t mmu_debug;
    uint32_t ver, iprev, ncores, nslc, qups, total_qpus, va_width, pa_width;

    BufferPages pages;
    BufferIndex *addresses;
    uint32_t next_handle;
    BoEntry *bos;
    int16_t *handle_hint;   /* direct-mapped (handle & (kMaxBos-1)) -> slot hint */
    uint32_t bo_active_end; /* exclusive upper bound of used slots in bos[] */
    IOSurfaceRoot *surface_root;
    DisplayMapping screens[2][2];   /* display, buffer */
    /* Scanout telemetry: TFU jobs whose output is the HDMI framebuffer BO, i.e. the
     * WindowServer present path (Metal commit -> TFU -> FB). */
    uint64_t fb_presents;
    uint64_t fb_last_present_us;
    uint32_t fb_last_ios;

    uint64_t tfu_jobs, cl_jobs, csd_jobs;
    uint32_t self_test_pass, self_test_mbps;
    uint32_t csd_self_test_pass, csd_gflops_x10;
    IrqState irq;
    bool d4_opt_enabled;
    bool pipe_enabled;
    uint32_t qspin_us;
    uint32_t wspin_us;
    uint64_t pipe_hits;
    uint64_t d4_skipped_syncs;
    uint64_t d4_skipped_bytes;
    uint64_t busy_cl_us;
    uint64_t busy_csd_us;
    uint64_t busy_tfu_us;
    uint64_t bo_alloc_bytes;
};

State g{};

// Sample time before status so a descheduled thread still observes completion.
bool await_clear(MmioRegion &bank, uint32_t reg, uint32_t mask) noexcept {
    const auto start = now_usec();
    do {
        const auto elapsed = now_usec() - start;
        if (!(bank.rd32(reg) & mask)) return true;
        if (elapsed >= 50000u) return false;
        __asm__ volatile("yield" ::: "memory");
    } while (true);
}

bool mmu_flush_all() noexcept {
    g.hub.wr32(kMmucControl, kMmucFlush | kMmucEnable);
    if (!await_clear(g.hub, kMmucControl, kMmucFlushing)) {
        vlog("[pectin:gpu] MMUC flush timeout (ctrl=0x%08x)\n", g.hub.rd32(kMmucControl));
        return false;
    }
    const uint32_t ctl = g.hub.rd32(kMmuCtl);
    g.hub.wr32(kMmuCtl, ctl | kMmuCtlTlbClear);
    if (!await_clear(g.hub, kMmuCtl, kMmuCtlTlbClearing)) {
        vlog("[pectin:gpu] MMU TLB clear timeout (ctl=0x%08x)\n", g.hub.rd32(kMmuCtl));
        return false;
    }
    return true;
}

void invalidate_gpu_caches() noexcept {
    g.core0.wr32(kCtlL2tcaCtl, (1u << 0));
    g.core0.wr32(kCtlSlcaCtl, (0xfu << 24) | (0xfu << 16) | (0xfu << 8) | 0xfu);
}

bool clean_gpu_caches() noexcept {
    return finish_writes([](uint32_t command, uint32_t busy) {
        g.core0.wr32(kCtlL2tcaCtl, command);
        if (await_clear(g.core0, kCtlL2tcaCtl, busy)) return true;
        vlog("[pectin:gpu] cache command 0x%x timed out\n", command);
        return false;
    });
}

inline int64_t el2_spi_relay_set(uint32_t intid, bool enable) noexcept {
    register uint64_t x0 __asm__("x0") = 0x77770008ULL;
    register uint64_t x1 __asm__("x1") = intid;
    register uint64_t x2 __asm__("x2") = enable ? 1ULL : 0ULL;
    __asm__ volatile("hvc #0" : "+r"(x0) : "r"(x1), "r"(x2) : "memory");
    return static_cast<int64_t>(x0);
}

inline uint64_t make_deadline_us(uint64_t timeout_us) noexcept {
    uint64_t now = 0, delta = 0;
    kpi_clock_get_uptime(&now);
    kpi_nanoseconds_to_absolutetime(timeout_us * 1000ULL, &delta);
    return now + delta;
}

void v3d_hub_isr(OSObject *, void *, IOService *, int) noexcept {
    if (!g.irq.lock) return;
    kpi_IOSimpleLockLock(g.irq.lock);
    const uint32_t armed = g.irq.armed_hub_mask;
    const uint32_t sts = armed ? (g.hub.rd32(kHubIntSts) & armed) : 0u;
    bool wake = false;
    if (sts != 0u) {
        g.hub.wr32(kHubIntClr, sts);
        g.irq.hub_irqs++;
        g.irq.pending_hub |= sts;
        if (g.irq.waiting && (g.irq.pending_hub & g.irq.wait_hub_mask) != 0u) {
            g.irq.waiting = false;
            g.core0.wr32(kCtlIntMskSet, kCoreIrqMask);
            g.hub.wr32(kHubIntMskSet, kHubIrqMask);
            g.irq.wakes++;
            wake = true;
        }
    }
    kpi_IOSimpleLockUnlock(g.irq.lock);
    if (wake) {
        (void)kpi_thread_wakeup_prim(&g.irq.wait_event, /*oneThread=*/true, kThreadAwakened);
    }
}

void v3d_core_isr(OSObject *, void *, IOService *, int) noexcept {
    if (!g.irq.lock) return;
    kpi_IOSimpleLockLock(g.irq.lock);
    const uint32_t armed = g.irq.armed_core_mask;
    const uint32_t sts = armed ? (g.core0.rd32(kCtlIntSts) & armed) : 0u;
    bool wake = false;
    if (sts != 0u) {
        g.core0.wr32(kCtlIntClr, sts);
        g.irq.core_irqs++;
        g.irq.pending_core |= sts;
        if (g.irq.waiting && (g.irq.pending_core & g.irq.wait_core_mask) != 0u) {
            g.irq.waiting = false;
            g.core0.wr32(kCtlIntMskSet, kCoreIrqMask);
            g.hub.wr32(kHubIntMskSet, kHubIrqMask);
            g.irq.wakes++;
            wake = true;
        }
    }
    kpi_IOSimpleLockUnlock(g.irq.lock);
    if (wake) {
        (void)kpi_thread_wakeup_prim(&g.irq.wait_event, /*oneThread=*/true, kThreadAwakened);
    }
}

/* Keep V3D interrupt lines masked by default; wait_v3d_events unmasks them only if a job
 * outlasts the bounded fast-spin window and needs to sleep. */
void apply_v3d_irq_masks() noexcept {
    if (g.irq.enabled && g.irq.lock) {
        const bool prev = kpi_ml_set_interrupts_enabled(false);
        kpi_IOSimpleLockLock(g.irq.lock);
        g.hub.wr32(kHubIntMskSet, 0xffffffffu);
        g.core0.wr32(kCtlIntMskSet, 0xffffffffu);
        g.hub.wr32(kHubIntClr, 0xffffffffu);
        g.core0.wr32(kCtlIntClr, 0xffffffffu);
        g.irq.pending_hub = 0u;
        g.irq.pending_core = 0u;
        g.irq.wait_hub_mask = 0u;
        g.irq.wait_core_mask = 0u;
        g.irq.armed_hub_mask = 0u;
        g.irq.armed_core_mask = 0u;
        g.irq.waiting = false;
        kpi_IOSimpleLockUnlock(g.irq.lock);
        kpi_ml_set_interrupts_enabled(prev);
    } else {
        g.hub.wr32(kHubIntMskSet, 0xffffffffu);
        g.core0.wr32(kCtlIntMskSet, 0xffffffffu);
        g.hub.wr32(kHubIntClr, 0xffffffffu);
        g.core0.wr32(kCtlIntClr, 0xffffffffu);
    }
}

void clear_irq_state(uint32_t core_mask, uint32_t hub_mask) noexcept {
    /* V3D IRQs are masked and armed_*_mask == 0 whenever we are outside wait_v3d_events sleep,
     * and g.hw_lock serializes all HW register writes, so no ISR can race here. */
    if (core_mask) {
        g.core0.wr32(kCtlIntClr, core_mask);
        g.irq.pending_core &= ~core_mask;
    }
    if (hub_mask) {
        g.hub.wr32(kHubIntClr, hub_mask);
        g.irq.pending_hub &= ~hub_mask;
    }
}

/* Wait for any bit in core_mask (CORE0) or hub_mask (HUB).
 * With hardware IRQs registered: keeps V3D IRQs masked during a bounded tight spin
 * (default 400 us) so short BCL/TFU/CSD/RCL phases complete with zero GIC/EL2 traps and
 * sub-microsecond latency. If the job exceeds fast_spin_us, unmasks only the waited bits
 * under g.irq.lock and sleeps cleanly until v3d_core_isr / v3d_hub_isr wakes us or
 * deadline_abs expires, then re-masks before returning. */
bool wait_v3d_events_raw(uint32_t core_mask, uint32_t hub_mask, uint64_t deadline_abs,
                         uint32_t poll_timeout_us, uint32_t &out_core, uint32_t &out_hub) noexcept {
    out_core = 0u;
    out_hub = 0u;

    if (!g.irq.enabled || !g.irq.lock) {
        const uint64_t start = now_usec();
        for (;;) {
            const uint64_t now = now_usec();   /* before the status, as below */
            const uint32_t h = hub_mask ? (g.hub.rd32(kHubIntSts) & hub_mask) : 0u;
            const uint32_t c = core_mask ? (g.core0.rd32(kCtlIntSts) & core_mask) : 0u;
            if ((c | h) != 0u) {
                if (c) g.core0.wr32(kCtlIntClr, c);
                if (h) g.hub.wr32(kHubIntClr, h);
                out_core = c;
                out_hub = h;
                return true;
            }
            if ((now - start) >= poll_timeout_us) return false;
            __asm__ volatile("yield" ::: "memory");
        }
    }

    const uint32_t spin_us = g.irq.fast_spin_us;
    const uint64_t spin_start = now_usec();
    for (;;) {
        const uint32_t c = core_mask ? (g.core0.rd32(kCtlIntSts) & core_mask) : 0u;
        const uint32_t h = hub_mask ? (g.hub.rd32(kHubIntSts) & hub_mask) : 0u;
        if ((c | h) != 0u) {
            if (c) g.core0.wr32(kCtlIntClr, c);
            if (h) g.hub.wr32(kHubIntClr, h);
            out_core = c;
            out_hub = h;
            g.irq.fast_hits++;
            return true;
        }
        if (spin_us == 0u || (now_usec() - spin_start) >= spin_us) break;
        __asm__ volatile("yield" ::: "memory");
    }

    auto consume_locked = [&]() noexcept -> bool {
        if (core_mask) {
            const uint32_t hw = g.core0.rd32(kCtlIntSts) & core_mask;
            if (hw) {
                g.core0.wr32(kCtlIntClr, hw);
                g.irq.pending_core |= hw;
            }
        }
        if (hub_mask) {
            const uint32_t hw = g.hub.rd32(kHubIntSts) & hub_mask;
            if (hw) {
                g.hub.wr32(kHubIntClr, hw);
                g.irq.pending_hub |= hw;
            }
        }
        const uint32_t c = g.irq.pending_core & core_mask;
        const uint32_t h = g.irq.pending_hub & hub_mask;
        if ((c | h) != 0u) {
            g.irq.pending_core &= ~c;
            g.irq.pending_hub &= ~h;
            out_core = c;
            out_hub = h;
            return true;
        }
        return false;
    };

    auto disarm_locked = [&]() noexcept {
        g.irq.waiting = false;
        g.irq.wait_core_mask = 0u;
        g.irq.wait_hub_mask = 0u;
        g.irq.armed_core_mask = 0u;
        g.irq.armed_hub_mask = 0u;
        g.core0.wr32(kCtlIntMskSet, kCoreIrqMask);
        g.hub.wr32(kHubIntMskSet, kHubIrqMask);
    };

    g.irq.irq_waits++;
    for (;;) {
        const bool prev = kpi_ml_set_interrupts_enabled(false);
        kpi_IOSimpleLockLock(g.irq.lock);
        uint64_t now_abs = 0;   /* before the status: a job that finished by then is never called late */
        kpi_clock_get_uptime(&now_abs);
        if (consume_locked()) {
            disarm_locked();
            kpi_IOSimpleLockUnlock(g.irq.lock);
            kpi_ml_set_interrupts_enabled(prev);
            return true;
        }
        if (now_abs >= deadline_abs) {
            disarm_locked();
            g.irq.timeouts++;
            kpi_IOSimpleLockUnlock(g.irq.lock);
            kpi_ml_set_interrupts_enabled(prev);
            return false;
        }
        g.irq.wait_core_mask = core_mask;
        g.irq.wait_hub_mask = hub_mask;
        g.irq.armed_core_mask = core_mask;
        g.irq.armed_hub_mask = hub_mask;
        g.irq.waiting = true;
        const int wr = kpi_assert_wait_deadline(&g.irq.wait_event, kThreadUnint, deadline_abs);
        if (core_mask) g.core0.wr32(kCtlIntMskClr, core_mask);
        if (hub_mask) g.hub.wr32(kHubIntMskClr, hub_mask);
        kpi_IOSimpleLockUnlock(g.irq.lock);
        kpi_ml_set_interrupts_enabled(prev);

        if (wr == kThreadWaiting) {
            (void)kpi_thread_block(nullptr);
        }
    }
}

/* The first reason the running job failed: a wait that ran out is a timeout and an MMU
 * error is a page fault. The worker clears it before each job. */
uint32_t now_ms() noexcept { return static_cast<uint32_t>(now_usec() / 1000u); }

uint64_t pack(uint32_t high, uint32_t low) noexcept { return uint64_t{high} << 32 | low; }

[[gnu::cold, clang::minsize]] void note_fault(JobFault fault) noexcept {
    if (g.fault != JobFault::None) return;
    g.fault = fault;
    if (fault != JobFault::PageFault) return;
    /* The register has the top 32 bits of the address. Read it, and what was running, before the reset. */
    g.fault_address = uint64_t{g.hub.rd32(kMmuVioAddr)} << (g.va_width > 32u ? g.va_width - 32u : 0u);
    last_fault[5] = pack(g.hub.rd32(kMmuVioId), g.hub.rd32(kMmuCtl));
    last_fault[6] = pack(g.core0.rd32(kCleCt0Cs), g.core0.rd32(kCleCt1Cs));
    last_fault[7] = pack(g.core0.rd32(kCleCt0Ca), g.core0.rd32(kCleCt0Ca + 4u));
    last_fault[8] = now_ms();
}

bool wait_v3d_events(uint32_t core_mask, uint32_t hub_mask, uint64_t deadline_abs,
                     uint32_t poll_timeout_us, uint32_t &out_core, uint32_t &out_hub) noexcept {
    const bool got = wait_v3d_events_raw(core_mask, hub_mask, deadline_abs, poll_timeout_us, out_core, out_hub);
    if (!got) note_fault(JobFault::Timeout);
    else if (out_hub & kHubIntMmuErr) note_fault(JobFault::PageFault);
    return got;
}

void setup_irqs() noexcept {
    int irq_arg = 1;
    (void)kpi_PE_parse_boot_argn("pi5_v3d_irq", &irq_arg, sizeof(irq_arg));
    if (irq_arg == 0) {
        klog("[pectin:gpu] IRQ mode disabled by pi5_v3d_irq=0 (polling fallback)\n");
        return;
    }

    int spin_arg = static_cast<int>(kDefaultIrqFastSpinUs);
    (void)kpi_PE_parse_boot_argn("pi5_v3d_irq_spin", &spin_arg, sizeof(spin_arg));
    if (spin_arg < 0) spin_arg = 0;
    if (spin_arg > 2000) spin_arg = 2000;
    g.irq.fast_spin_us = static_cast<uint32_t>(spin_arg);

    g.irq.lock = kpi_IOSimpleLockAlloc();
    if (!g.irq.lock) {
        klog("[pectin:gpu] IRQ setup: IOSimpleLockAlloc failed (polling fallback)\n");
        return;
    }

    IORegistryEntry *entry = kpi_IOBSDRegistryEntryForDeviceTree("/arm-io/v3d");
    IOService *nub = entry ? static_cast<IOService *>(kpi_OSMetaClassBase_metaCast(entry, "IOService")) : nullptr;
    if (!nub) {
        if (entry) kpi_OSObject_release(reinterpret_cast<const OSObject *>(entry));
        klog("[pectin:gpu] IRQ setup: /arm-io/v3d DT node missing (polling fallback)\n");
        return;
    }

    /* Keep V3D interrupt lines masked while registering & enabling GIC SPIs. */
    g.hub.wr32(kHubIntMskSet, 0xffffffffu);
    g.core0.wr32(kCtlIntMskSet, 0xffffffffu);
    g.hub.wr32(kHubIntClr, 0xffffffffu);
    g.core0.wr32(kCtlIntClr, 0xffffffffu);

    auto *target = reinterpret_cast<OSObject *>(nub);
    const IOReturn rc_hub = kpi_IOService_registerInterrupt(nub, 0, target, v3d_hub_isr, nullptr);
    const IOReturn rc_core =
        (rc_hub == kIOReturnSuccess) ? kpi_IOService_registerInterrupt(nub, 1, target, v3d_core_isr, nullptr)
                                     : rc_hub;
    if (rc_hub != kIOReturnSuccess || rc_core != kIOReturnSuccess) {
        klog("[pectin:gpu] IRQ setup: registerInterrupt failed hub=0x%x core=0x%x (polling fallback)\n",
             rc_hub, rc_core);
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(entry));
        return;
    }

    const IOReturn en_hub = kpi_IOService_enableInterrupt(nub, 0);
    const IOReturn en_core =
        (en_hub == kIOReturnSuccess) ? kpi_IOService_enableInterrupt(nub, 1) : en_hub;
    if (en_hub != kIOReturnSuccess || en_core != kIOReturnSuccess) {
        klog("[pectin:gpu] IRQ setup: enableInterrupt failed hub=0x%x core=0x%x (polling fallback)\n",
             en_hub, en_core);
        (void)kpi_IOService_disableInterrupt(nub, 0);
        (void)kpi_IOService_disableInterrupt(nub, 1);
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(entry));
        return;
    }

    const int64_t rel_hub = el2_spi_relay_set(kV3dHubIntId, true);
    const int64_t rel_core = el2_spi_relay_set(kV3dCore0IntId, true);
    if (rel_hub != 0 || rel_core != 0) {
        klog("[pectin:gpu] IRQ setup: EL2 SPI relay unsupported (hub=%lld core=%lld) -> polling fallback\n",
             static_cast<long long>(rel_hub), static_cast<long long>(rel_core));
        (void)kpi_IOService_disableInterrupt(nub, 0);
        (void)kpi_IOService_disableInterrupt(nub, 1);
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(entry));
        return;
    }

    g.irq.nub = nub; /* retains 'entry' reference for driver lifetime */
    g.irq.relay_armed = true;
    g.irq.enabled = true;
    apply_v3d_irq_masks();
    klog("[pectin:gpu] Interrupt-driven completion ACTIVE (HUB=INTID %u/SPI %u, CORE0=INTID %u/SPI %u, spin=%uus qspin=%uus wspin=%uus pipe=%u)\n",
         kV3dHubIntId, kV3dHubIntId - 32u, kV3dCore0IntId, kV3dCore0IntId - 32u,
         g.irq.fast_spin_us, g.qspin_us, g.wspin_us, g.pipe_enabled ? 1u : 0u);
}

/* Program the hub/core interrupt state and the GPU MMU. The page table itself lives in RAM
 * and survives a V3D reset, so this is all that recovery needs to redo. */
bool program_mmu_and_irqs() noexcept {
    g.core0.wr32(kCtlL2tFlSta, 0u);
    g.core0.wr32(kCtlL2tFlEnd, 0xffffffffu);
    apply_v3d_irq_masks();

    g.hub.wr32(kMmuPtPaBase, static_cast<uint32_t>(kV3dPtPhys >> 12));
    g.hub.wr32(kMmuCtl, kMmuCtlEnable | kMmuCtlPtiEnable | kMmuCtlPtiAbort | kMmuCtlPtiInt | kMmuCtlWrvAbort |
                            kMmuCtlWrvInt | kMmuCtlCapAbort | kMmuCtlCapInt);
    g.hub.wr32(kMmuIllegalAddr, static_cast<uint32_t>(kV3dScratchPhys >> 12) | kMmuIllegalEnable);
    g.hub.wr32(kMmucControl, kMmucEnable);
    return g.mappings.synchronize(mmu_flush_all, true);
}

bool reset_after_fault_locked() noexcept {
    const bool ok = g.recovery.attempt([] { return transition(g.sms, Transition::Reset, udelay); },
                                       program_mmu_and_irqs, now_usec);
    vlog("[pectin:gpu] recovery %s\n", ok ? "complete" : "blocked");
    return ok;
}

inline bool hw_usable_locked() noexcept {
    return g.recovery.ready(now_usec, reset_after_fault_locked);
}

// Only flush between jobs or at a tile allocation stall. Flushing a
// running binning job can wedge it. Recovery prepares the next submission.
bool begin_job_locked() noexcept {
    if (!g.online || !hw_usable_locked()) return false;
    if (g.mappings.synchronize(mmu_flush_all)) return true;
    reset_after_fault_locked();
    return false;
}

inline void register_bo_slot_locked(int slot, uint32_t handle) noexcept {
    if (g.handle_hint) g.handle_hint[handle & (kMaxBos - 1u)] = static_cast<int16_t>(slot);
    if (static_cast<uint32_t>(slot) + 1u > g.bo_active_end) {
        g.bo_active_end = static_cast<uint32_t>(slot) + 1u;
    }
}

BoEntry *find_bo_locked(uint32_t handle) noexcept {
    if (!handle || !g.bos) return nullptr;
    if (g.handle_hint) {
        const int16_t h = g.handle_hint[handle & (kMaxBos - 1u)];
        if (h >= 0 && static_cast<uint32_t>(h) < kMaxBos && g.bos[h].used && g.bos[h].handle == handle) {
            return &g.bos[h];
        }
    }
    const uint32_t end = g.bo_active_end;
    for (uint32_t i = 0; i < end; ++i) {
        if (g.bos[i].used && g.bos[i].handle == handle) {
            if (g.handle_hint) g.handle_hint[handle & (kMaxBos - 1u)] = static_cast<int16_t>(i);
            return &g.bos[i];
        }
    }
    return nullptr;
}

int alloc_bo_slot_locked() noexcept {
    if (!g.bos) return -1;
    for (uint32_t i = 0; i < kMaxBos; ++i) {
        if (!g.bos[i].used) return static_cast<int>(i);
    }
    return -1;
}

/* Zeroed, wired memory for a BO. Needs no lock: clearing a large one takes a good part of a second. */
IOBufferMemoryDescriptor *alloc_bo_memory(size_t req_size, void **out_kv) noexcept {
    if (req_size == 0u || req_size > kMaxBoBytes) return nullptr;
    const size_t size = (req_size + kHostPageSize - 1u) & ~(kHostPageSize - 1u);
    auto *mem = kpi_IOBufferMemoryDescriptor_withOptions(
        kIOMemoryKernelUserShared | kIODirectionInOut, size, kHostPageSize);
    if (!mem) return nullptr;
    auto *md = reinterpret_cast<IOMemoryDescriptor *>(mem);
    if (kpi_IOGeneralMemoryDescriptor_prepare(md, kIODirectionInOut) != kIOReturnSuccess) {
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(mem));
        return nullptr;
    }
    void *kv = kpi_IOBufferMemoryDescriptor_getBytesNoCopy(mem);
    if (!kv) {
        kpi_IOGeneralMemoryDescriptor_complete(md, kIODirectionInOut);
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(mem));
        return nullptr;
    }
    mem_zero(kv, size);
    cpu_cache_clean_inv(kv, size);
    *out_kv = kv;
    return mem;
}

void free_bo_memory(IOBufferMemoryDescriptor *mem) noexcept {
    kpi_IOGeneralMemoryDescriptor_complete(reinterpret_cast<IOMemoryDescriptor *>(mem), kIODirectionInOut);
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(mem));
}

void publish_page_edits() noexcept {
    __asm__ volatile("dsb sy" ::: "memory");
    g.mappings.publish();
}

// The caller owns the backing until all page entries have been installed.
// Under g.lock, a failed mapping leaves neither a handle nor a VA reservation.
template<class Runs>
BoEntry *install_buffer_locked(BoKind kind, size_t bytes, Runs runs) noexcept {
    if (!g.online || !bytes || bytes > kV3dPtEntries * PageTable::unit) return nullptr;
    const int slot = alloc_bo_slot_locked();
    if (slot < 0) return nullptr;
    const auto pages = static_cast<uint32_t>(1 + (bytes - 1) / PageTable::unit);
    const auto range = g.pages.take(pages + 1);
    if (!range.first) return nullptr;
    const bool ready = PageTable{g.pt}.populate(range, bytes, runs);
    if (ready) PageTable{g.pt}.guard(range.first + pages, kV3dScratchPhys);
    publish_page_edits();
    if (!ready) {
        g.pages.give(range);
        return nullptr;
    }

    auto &entry = g.bos[slot];
    mem_zero(&entry, sizeof(entry));
    entry.used = true;
    entry.kind = kind;
    entry.handle = g.next_handle++;
    entry.gpu_va = range.first << 12;
    entry.num_pages_4k = pages;
    entry.va_alloc_pages = range.count();
    entry.size_bytes = bytes;
    register_bo_slot_locked(slot, entry.handle);
    g.addresses->assign(range, slot);
    return &entry;
}

BoEntry *map_descriptor_locked(BoKind kind, IOMemoryDescriptor *md, size_t bytes) noexcept {
    return install_buffer_locked(kind, bytes, [md](uint64_t offset) {
        IOByteCount length = 0;
        const auto address = kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(md, offset, &length, 0u);
        return PhysicalRun{address, length};
    });
}

BoEntry *map_bo_memory_locked(size_t req_size, IOBufferMemoryDescriptor *mem, void *kv) noexcept {
    const auto size = (req_size + kHostPageSize - 1u) & ~(kHostPageSize - 1u);
    auto *bo = map_descriptor_locked(kBoKindAlloc, reinterpret_cast<IOMemoryDescriptor *>(mem), size);
    if (!bo) return nullptr;
    bo->prepared = true;
    bo->mem = mem;
    bo->kvaddr = kv;
    __atomic_add_fetch(&g.bo_alloc_bytes, static_cast<uint64_t>(size), __ATOMIC_RELAXED);
    return bo;
}

BoEntry *create_bo_locked(size_t req_size) noexcept {
    void *kv = nullptr;
    IOBufferMemoryDescriptor *mem = alloc_bo_memory(req_size, &kv);
    if (!mem) return nullptr;
    BoEntry *bo = map_bo_memory_locked(req_size, mem, kv);
    if (!bo) free_bo_memory(mem);
    return bo;
}

IOSurfaceRoot *get_surface_root_locked() noexcept {
    if (g.surface_root) return g.surface_root;
    OSDictionary *match = kpi_IOService_serviceMatching("IOSurfaceRoot", nullptr);
    if (!match) return nullptr;
    IOService *svc = kpi_IOService_copyMatchingService(match);
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(match));
    if (svc) g.surface_root = reinterpret_cast<IOSurfaceRoot *>(svc);
    return g.surface_root;
}

// Consumes the caller's IOSurface reference, including on failure.
BoEntry *map_iosurface_locked(IOSurface *surf) noexcept {
    IOMemoryDescriptor *md = kpi_IOSurface_getMemoryDescriptor(surf);
    if (!md) {
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(surf));
        return nullptr;
    }

    const size_t raw_len = static_cast<size_t>(kpi_IOMemoryDescriptor_getLength(md));
    if (raw_len == 0u || raw_len > (256u * 1024u * 1024u)) {
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(surf));
        return nullptr;
    }
    const bool prepared = kpi_IOGeneralMemoryDescriptor_prepare(md, kIODirectionInOut) == kIOReturnSuccess;
    auto *bo = map_descriptor_locked(kBoKindIOSurface, md, raw_len);
    if (!bo) {
        if (prepared) kpi_IOGeneralMemoryDescriptor_complete(md, kIODirectionInOut);
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(surf));
        return nullptr;
    }
    bo->prepared = prepared;
    bo->cpu_mapped = true; // Clients can write directly through IOSurfaceLock.
    bo->iosurf = surf;
    bo->ext_md = md;
    bo->iomap = kpi_IOMemoryDescriptor_map(md, 0u);
    if (bo->iomap) {
        bo->kvaddr = reinterpret_cast<void *>(kpi_IOMemoryMap_getVirtualAddress(bo->iomap));
        if (bo->kvaddr) cpu_cache_clean_inv(bo->kvaddr, raw_len);
    }
    return bo;
}

BoEntry *import_iosurface_locked(uint32_t surface_id, task_t task) noexcept {
    if (!g.online || !g.bos || !surface_id) return nullptr;
    IOSurfaceRoot *root = get_surface_root_locked();
    if (!root) return nullptr;

    IOSurface *surf = kpi_IOSurfaceRoot_lookupSurface(root, surface_id, task);
    if (!surf) return nullptr;

    return map_iosurface_locked(surf);
}

BoEntry *map_phys_bo_locked(uint64_t phys_addr, size_t size_bytes) noexcept {
    if (!size_bytes || size_bytes > kV3dPtEntries * PageTable::unit) return nullptr;
    const auto bytes = (size_bytes + PageTable::unit - 1) & ~(PageTable::unit - 1);
    return install_buffer_locked(kBoKindPhys, bytes, [=](uint64_t) {
        return PhysicalRun{phys_addr, bytes};
    });
}

bool destroy_bo_locked(uint32_t handle) noexcept {
    BoEntry *bo = find_bo_locked(handle);
    if (!bo) return false;

    const uint32_t start_page = bo->gpu_va >> 12;
    PageTable{g.pt}.clear(start_page, bo->num_pages_4k + 1);
    publish_page_edits();
    const PageRange reservation{start_page, start_page + bo->va_alloc_pages};
    g.addresses->retire(reservation, now_ms());
    g.pages.give(reservation);

    if (bo->kind == kBoKindAlloc) {
        const uint64_t sz = static_cast<uint64_t>(bo->size_bytes);
        uint64_t cur = __atomic_load_n(&g.bo_alloc_bytes, __ATOMIC_RELAXED);
        __atomic_store_n(&g.bo_alloc_bytes, (cur > sz) ? (cur - sz) : 0ULL, __ATOMIC_RELAXED);
        if (bo->mem) {
            auto *md = reinterpret_cast<IOMemoryDescriptor *>(bo->mem);
            if (bo->prepared) kpi_IOGeneralMemoryDescriptor_complete(md, kIODirectionInOut);
            kpi_OSObject_release(reinterpret_cast<const OSObject *>(bo->mem));
        }
    } else if (bo->kind == kBoKindIOSurface) {
        if (bo->iomap) kpi_OSObject_release(reinterpret_cast<const OSObject *>(bo->iomap));
        if (bo->prepared && bo->ext_md) {
            kpi_IOGeneralMemoryDescriptor_complete(bo->ext_md, kIODirectionInOut);
        }
        if (bo->iosurf) kpi_OSObject_release(reinterpret_cast<const OSObject *>(bo->iosurf));
    }
    if (bo->scanout_source) kpi_OSObject_release(reinterpret_cast<const OSObject *>(bo->scanout_source));
    const uint32_t slot = static_cast<uint32_t>(bo - g.bos);
    if (g.handle_hint && g.handle_hint[handle & (kMaxBos - 1u)] == static_cast<int16_t>(slot)) {
        g.handle_hint[handle & (kMaxBos - 1u)] = -1;
    }
    mem_zero(bo, sizeof(BoEntry));
    while (g.bo_active_end > 0u && !g.bos[g.bo_active_end - 1u].used) {
        --g.bo_active_end;
    }
    return true;
}

/* Ends one use of the buffer, which may free it. A blocked reset leaves the memory to the GPU. */
void unpin_bo_locked(BoEntry &bo) noexcept {
    if (bo.use.unpin() && !g.recovery.blocked()) (void)destroy_bo_locked(bo.handle);
}

/* The client's buffer, unless the client has released it. */
BoEntry *owned_bo_locked(uint32_t handle, uintptr_t owner) noexcept {
    BoEntry *bo = find_bo_locked(handle);
    return bo && bo->owner == owner && !bo->use.released() ? bo : nullptr;
}

bool submit_tfu_locked(const TfuJobReq &req, uint64_t *elapsed_us) noexcept {
    if (!begin_job_locked()) return false;
    clear_irq_state(0u, kHubIntTfuC | kHubIntMmuErr);

    const uint64_t t0 = now_usec();
    g.hub.wr32(kTfuIia, req.iia);
    g.hub.wr32(kTfuIis, req.iis);
    g.hub.wr32(kTfuIca, req.ica);
    g.hub.wr32(kTfuIua, req.iua);
    g.hub.wr32(kTfuIoa, req.ioa);
    g.hub.wr32(kTfuIoc, req.ioc);
    g.hub.wr32(kTfuIos, req.ios);
    g.hub.wr32(kTfuCoef0, req.coef[0]);
    g.hub.wr32(kTfuCoef1, req.coef[1]);
    g.hub.wr32(kTfuCoef2, req.coef[2]);
    g.hub.wr32(kTfuCoef3, req.coef[3]);
    g.hub.wr32(kTfuIcfg, req.icfg | kTfuIcfgIoc);
    const uint64_t deadline = g.irq.enabled ? make_deadline_us(200000ULL) : 0ULL;

    uint32_t csts = 0u, sts = 0u;
    const bool done = wait_v3d_events(0u, kHubIntTfuC | kHubIntMmuErr, deadline, 200000u, csts, sts);
    const uint64_t dt = now_usec() - t0;

    if (!done || (sts & kHubIntMmuErr) != 0u) {
        vlog("[pectin:gpu] TFU FAIL done=%d sts=0x%08x vio=0x%08x cs=0x%08x\n",
                  done ? 1 : 0, sts, g.hub.rd32(kMmuVioAddr), g.hub.rd32(kTfuCs));
        (void)reset_after_fault_locked();   /* it may still run: stop it before the next job and before its memory goes */
        return false;
    }
    g.tfu_jobs++;
    __atomic_add_fetch(&g.busy_tfu_us, dt, __ATOMIC_RELAXED);
    if (elapsed_us) *elapsed_us = dt;
    return true;
}

static void start_compute(const CsdJobReq &req) noexcept {
    for (uint32_t i = 1u; i <= 6u; ++i) {
        g.core0.wr32(kCsdQueuedCfg0 + 4u * i, req.cfg[i]);
    }
    g.core0.wr32(kCsdQueuedCfg7, req.cfg7);
    g.core0.wr32(kCsdQueuedCfg0, req.cfg[0]);
}

bool submit_csd_locked(const CsdJobReq &req, uint64_t *elapsed_us) noexcept {
    if (!begin_job_locked()) return false;
    invalidate_gpu_caches();
    clear_irq_state(kIntCsdDoneV7, kHubIntMmuErr);
    const uint64_t t0 = now_usec();
    start_compute(req);
    const uint64_t deadline = g.irq.enabled ? make_deadline_us(500000ULL) : 0ULL;

    uint32_t csts = 0u, hsts = 0u;
    const bool done = wait_v3d_events(kIntCsdDoneV7, kHubIntMmuErr, deadline, 500000u, csts, hsts);
    const bool clean = clean_gpu_caches();
    const uint64_t dt = now_usec() - t0;

    if (!clean || !done || (csts & kIntCsdDoneV7) == 0u || (hsts & kHubIntMmuErr) != 0u) {
        vlog("[pectin:gpu] CSD FAIL done=%d csts=0x%08x hsts=0x%08x vio=0x%08x csd=0x%08x\n",
                  done ? 1 : 0, csts, hsts, g.hub.rd32(kMmuVioAddr), g.core0.rd32(kCsdStatus));
        (void)reset_after_fault_locked();   /* as for the TFU */
        return false;
    }
    g.csd_jobs++;
    __atomic_add_fetch(&g.busy_csd_us, dt, __ATOMIC_RELAXED);
    if (elapsed_us) *elapsed_us = dt;
    return true;
}

// Durations are dispatch to observed completion, excluding queue and cache work.
constexpr uint64_t bcl_tail_us(uint64_t start, uint64_t end, uint64_t covered_until) noexcept {
    const uint64_t from = start > covered_until ? start : covered_until;
    return end > from ? end - from : 0;
}

struct BclExecState {
    TileOverflow overflow;
    bool active;
    bool done;
    bool ok;
    bool deferred_dyn_oom;
    uint64_t t0;
    uint64_t busy_us;
    uint64_t deadline;
    JobFault fault;             /* why it failed while it ran ahead of its job */
    uint64_t fault_address;
};

bool use_tile_reserve(BclExecState &job) noexcept {
    if (!job.overflow.borrow(g.tiles)) return false;
    g.core0.wr32(kPtbBpoa, g.tiles.address);
    g.core0.wr32(kPtbBpos, g.tiles.bytes);
    return true;
}

void start_bcl_hw_regs(const ClJobReq &req, BclExecState &st) noexcept {
    st.t0 = now_usec();
    st.active = true;
    st.done = false;
    st.ok = true;
    st.deferred_dyn_oom = false;
    g.core0.wr32(kPtbBpos, 0u);
    if (req.qma) {
        g.core0.wr32(kCleCt0Qma, req.qma);
        g.core0.wr32(kCleCt0Qms, req.qms);
    }
    if (req.qts) {
        g.core0.wr32(kCleCt0Qts, (1u << 1) | req.qts);
    }
    g.core0.wr32(kCleCt0Qba, req.bcl_start);
    g.core0.wr32(kCleCt0Qea, req.bcl_end);
    st.deadline = g.irq.enabled ? make_deadline_us(500000ULL) : 0ULL;
}

bool alloc_dyn_oom_for_bcl(BclExecState &st) noexcept {
    kpi_IOLockLock(g.lock);
    auto &spill = st.overflow;
    BoEntry *bo = spill.count < TileOverflow::limit ? create_bo_locked(TileOverflow::chunk) : nullptr;
    if (!bo) {
        kpi_IOLockUnlock(g.lock);
        vlog("[pectin:gpu] no more tile storage after %u allocations\n", spill.count);
        return false;
    }
    spill.handles[spill.count++] = bo->handle;
    const auto oom_va = bo->gpu_va;
    const auto oom_sz = static_cast<uint32_t>(bo->size_bytes);
    kpi_IOLockUnlock(g.lock);
    if (!g.mappings.synchronize(mmu_flush_all)) return false;
    g.core0.wr32(kPtbBpoa, oom_va);
    g.core0.wr32(kPtbBpos, oom_sz);
    return true;
}

/* The v3d driver of Raspberry Pi OS gives a bin or render job 500 ms and, when that runs out,
 * another 500 ms whenever the control-list pointers of its CLE thread moved since the last
 * look. threads: bit 0 binning (CT0), bit 1 rendering (CT1). The record starts at zero. */
struct ClProgress {
    uint32_t current[2], ret[2];
};

bool cl_advanced(ClProgress &p, unsigned threads) noexcept {
    bool moved = false;
    for (unsigned t = 0; t < 2; ++t) {
        if (!(threads & (1u << t))) continue;
        const uint32_t ca = g.core0.rd32(kCleCt0Ca + 4 * t), ra = g.core0.rd32(kCleCt0Ra + 4 * t);
        moved = moved || ca != p.current[t] || ra != p.ret[t];
        p.current[t] = ca;
        p.ret[t] = ra;
    }
    return moved;
}

bool wait_cl_events(unsigned threads, uint32_t core_mask, uint32_t hub_mask, uint64_t &deadline_abs,
                    uint32_t poll_timeout_us, ClProgress &progress, uint32_t &out_core, uint32_t &out_hub) noexcept {
    for (;;) {
        if (wait_v3d_events_raw(core_mask, hub_mask, deadline_abs, poll_timeout_us, out_core, out_hub)) {
            if (out_hub & kHubIntMmuErr) note_fault(JobFault::PageFault);
            return true;
        }
        if (!cl_advanced(progress, threads)) {
            note_fault(JobFault::Timeout);
            return false;
        }
        g.irq.extensions++;
        deadline_abs = g.irq.enabled ? make_deadline_us(500000ULL) : 0ULL;
        poll_timeout_us = 500000u;
    }
}

/* Publish what the GPU and the CPU have at the start of a list that the binner stopped in. A page table entry that is
 * not the buffer's page, or a first word of zero (Halt), says why. */
[[gnu::cold, clang::minsize]] void report_stall(const ClJobReq &req) noexcept {
    kpi_IOLockLock(g.lock);
    const auto *bo = g.addresses->holder(g.bos, req.bcl_start);
    last_stall[0] = uint64_t{req.bcl_start} << 32 | g.core0.rd32(kCleCt0Ca);
    last_stall[1] = uint64_t{g.hub.rd32(kHubIntSts)} << 32 | g.pt[req.bcl_start >> 12];
    last_stall[2] = last_stall[3] = 0u;
    if (bo && bo->mem && bo->kvaddr) {
        const uint32_t offset = req.bcl_start - bo->gpu_va;
        IOByteCount length = 0;
        last_stall[2] = kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(reinterpret_cast<IOMemoryDescriptor *>(bo->mem),
                                                                         offset, &length, 0u);
        last_stall[3] = *reinterpret_cast<const uint64_t *>((reinterpret_cast<uintptr_t>(bo->kvaddr) + offset) & ~7ULL);
    }
    kpi_IOLockUnlock(g.lock);
}

bool finish_bcl_hw(const ClJobReq &req, BclExecState &st) noexcept {
    uint32_t poll_rem_us = 500000u;
    ClProgress progress{};
    for (;;) {
        uint32_t csts = 0u, hsts = 0u;
        const bool got = wait_cl_events(1u, kIntFlDone | kIntOutOMem, kHubIntMmuErr, st.deadline,
                                        poll_rem_us, progress, csts, hsts);
        if (!got) break;
        if ((hsts & kHubIntMmuErr) != 0u) {
            vlog("[pectin:gpu] BCL MMU FAULT hsts=0x%08x vio=0x%08x ct0cs=0x%08x\n",
                 hsts, g.hub.rd32(kMmuVioAddr), g.core0.rd32(kCleCt0Cs));
            st.ok = false;
            st.active = false;
            return false;
        }
        if ((csts & kIntOutOMem) != 0u) {
            if (!use_tile_reserve(st) && !alloc_dyn_oom_for_bcl(st)) {
                note_fault(JobFault::OutOfMemory);
                st.ok = false;
                st.active = false;
                return false;
            }
        }
        if ((csts & kIntFlDone) != 0u) {
            st.busy_us = now_usec() - st.t0;
            st.done = true;
            st.active = false;
            return true;
        }
        if (!g.irq.enabled) {
            const uint64_t elapsed = now_usec() - st.t0;
            poll_rem_us = elapsed >= 500000ULL ? 0u : static_cast<uint32_t>(500000ULL - elapsed);
        }
    }
    vlog("[pectin:gpu] BCL timeout ct0cs=0x%08x sts=0x%08x ct0ca=0x%08x ct0ea=0x%08x bpca=0x%08x bpcs=0x%08x bcl=0x%08x..0x%08x qms=0x%x oom=%u\n",
         g.core0.rd32(kCleCt0Cs), g.core0.rd32(kCtlIntSts),
         g.core0.rd32(kCleCt0Ca), g.core0.rd32(kCleCt0Ea),
         g.core0.rd32(kPtbBpca), g.core0.rd32(kPtbBpcs),
         req.bcl_start, req.bcl_end, req.qms,
         st.overflow.regions());
    report_stall(req);
    st.ok = false;
    st.active = false;
    return false;
}

void retire_tiles(BclExecState &job, bool idle) noexcept {
    const auto retained = job.overflow.retire(g.tiles, idle, [](const uint32_t *handles, unsigned n) {
        kpi_IOLockLock(g.lock);
        for (unsigned i = 0; i < n; ++i) destroy_bo_locked(handles[i]);
        kpi_IOLockUnlock(g.lock);
    });
    if (retained) vlog("[pectin:gpu] retained %u tile allocations after failed reset\n", retained);
}

bool submit_cl_locked(const ClJobReq &req, uint64_t *elapsed_us) noexcept {
    if (!begin_job_locked()) return false;
    const uint64_t t0 = now_usec();

    uint64_t render_us = 0;
    BclExecState bcl{};
    bcl.ok = true;
    bool ok = true;

    if (req.bcl_start && req.bcl_end > req.bcl_start) {
        invalidate_gpu_caches();
        clear_irq_state(kIntFlDone | kIntOutOMem, kHubIntMmuErr);
        start_bcl_hw_regs(req, bcl);
        ok = finish_bcl_hw(req, bcl);
    }

    if (ok && req.rcl_start && req.rcl_end > req.rcl_start) {
        invalidate_gpu_caches();
        clear_irq_state(kIntFrDone, kHubIntMmuErr);
        const uint64_t start = now_usec();
        g.core0.wr32(kCleCt1Qba, req.rcl_start);
        g.core0.wr32(kCleCt1Qea, req.rcl_end);
        uint64_t rcl_deadline = g.irq.enabled ? make_deadline_us(500000ULL) : 0ULL;

        uint32_t csts = 0u, hsts = 0u;
        ClProgress progress{};
        const bool got = wait_cl_events(2u, kIntFrDone, kHubIntMmuErr, rcl_deadline, 500000u, progress, csts, hsts);
        bool rdone = false;
        if (got) {
            if ((hsts & kHubIntMmuErr) != 0u) {
                vlog("[pectin:gpu] RCL MMU FAULT hsts=0x%08x vio=0x%08x ct1cs=0x%08x\n",
                     hsts, g.hub.rd32(kMmuVioAddr), g.core0.rd32(kCleCt1Cs));
                ok = false;
            } else if ((csts & kIntFrDone) != 0u) {
                render_us = now_usec() - start;
                rdone = true;
            }
        }
        if (!clean_gpu_caches()) ok = false;
        if (ok && !rdone) {
            vlog("[pectin:gpu] RCL timeout ct1cs=0x%08x sts=0x%08x\n",
                      g.core0.rd32(kCleCt1Cs), g.core0.rd32(kCtlIntSts));
            ok = false;
        }
    }

    /* After a fault or timeout the CLE may still be running and using the overflow BOs:
     * reset the core first, and leak them rather than free memory the GPU may still write. */
    const bool idle = ok || reset_after_fault_locked();
    retire_tiles(bcl, idle);
    if (!ok) return false;

    const uint64_t dt = now_usec() - t0;
    g.cl_jobs++;
    __atomic_add_fetch(&g.busy_cl_us, bcl.busy_us + render_us, __ATOMIC_RELAXED);
    if (elapsed_us) *elapsed_us = dt;
    return true;
}

}  // namespace

[[gnu::cold, clang::minsize]] bool init() noexcept {
    if (g.online) return true;

    g.lock = kpi_IOLockAlloc();
    g.hw_lock = kpi_IOLockAlloc();
    g.bos = static_cast<BoEntry *>(kpi_IOMallocData(sizeof(BoEntry) * kMaxBos));
    g.handle_hint = static_cast<int16_t *>(kpi_IOMallocData(sizeof(int16_t) * kMaxBos));
    auto *holes = static_cast<PageRange *>(kpi_IOMallocData(BufferPages::storage_bytes));
    g.addresses = static_cast<BufferIndex *>(kpi_IOMallocData(sizeof(BufferIndex)));
    if (!g.lock || !g.hw_lock || !g.bos || !g.handle_hint || !holes || !g.addresses) return false;
    mem_zero(g.addresses, sizeof(BufferIndex));
    mem_zero(g.bos, sizeof(BoEntry) * kMaxBos);
    for (uint32_t i = 0; i < kMaxBos; ++i) g.handle_hint[i] = -1;
    g.bo_active_end = 0u;
    g.pages.reset(holes);
    g.next_handle = 1u;

    /* 1. Power & clock V3D via VideoCore Mailbox */
    mbox::set_clock_state(mbox::kClkV3d, 1u);
    const uint32_t v3d_actual = mbox::restore_v3d_clock();
    udelay(2000u);

    /* 2. Deassert PM_V3DRSTN */
    if (g.pm.map(kPmBasePhys, 0x1000u)) {
        const uint32_t old = g.pm.rd32(kPmGrafx2712);
        if ((old & kPmV3dRstn) == 0u) {
            udelay(5u);
            g.pm.wr32(kPmGrafx2712, kPmPassword | old | kPmV3dRstn);
            udelay(10u);
        }
    }

    /* 3. Power up & reset V3D 7.1 SMS */
    if (!g.sms.map(kV3dSmsPhys, 0x1000u)) return false;
    const bool sms_up = transition(g.sms, Transition::Power, udelay);
    const bool sms_out = transition(g.sms, Transition::Reset, udelay);
    if (!sms_up || !sms_out) {   /* HUB and CORE0 are off limits while the block is in reset */
        vlog("[pectin:gpu] SMS power-on timeout (powered %d, out of reset %d)\n", sms_up ? 1 : 0, sms_out ? 1 : 0);
        return false;
    }

    /* 4. Map HUB & CORE0 and identify silicon */
    if (!g.hub.map(kV3dHubPhys, 0x4000u) || !g.core0.map(kV3dCore0Phys, 0x6000u)) {
        klog("[pectin:gpu] failed to map HUB/CORE0\n");
        return false;
    }
    g.hub_ident0  = g.hub.rd32(kHubIdent0);
    g.hub_ident1  = g.hub.rd32(kHubIdent1);
    g.hub_ident2  = g.hub.rd32(kHubIdent2);
    g.hub_ident3  = g.hub.rd32(kHubIdent3);
    g.core_ident0 = g.core0.rd32(kCtlIdent0);
    g.core_ident1 = g.core0.rd32(kCtlIdent1);
    g.core_ident2 = g.core0.rd32(kCtlIdent2);
    g.mmu_debug   = g.hub.rd32(kMmuDebugInfo);

    const uint32_t tver = g.hub_ident1 & 0xfu;
    const uint32_t rev  = (g.hub_ident1 >> 4) & 0xfu;
    g.ver        = tver * 10u + rev;
    g.iprev      = (g.hub_ident3 >> 8) & 0xffu;
    g.ncores     = (g.hub_ident1 >> 8) & 0xfu;
    g.nslc       = (g.core_ident1 >> 4) & 0xfu;
    g.qups       = (g.core_ident1 >> 8) & 0xfu;
    g.total_qpus = g.nslc * g.qups;
    g.va_width   = 30u + ((g.mmu_debug >> 4) & 0xfu);
    g.pa_width   = 30u + ((g.mmu_debug >> 8) & 0xfu);

    vlog("[pectin:gpu] HUB_ID0=0x%08x (V3D %u.%u.%u) cores=%u slices=%u "
              "qpus=%u (SIMD16=%u) VA=%ub PA=%ub clk=%uMHz\n",
              g.hub_ident0, tver, rev, g.iprev, g.ncores, g.nslc, g.total_qpus,
              g.total_qpus * 16u, g.va_width, g.pa_width, v3d_actual / 1000000u);

    if (g.hub_ident0 != 0x33443356u && g.ver < 41u) return false;

    /* 5. Map 4 MiB flat 1-level MMU page table + 4 KiB scratch page */
    if (!g.pt_map.map(kV3dPtPhys, kV3dPtBytes) || !g.scratch_map.map(kV3dScratchPhys, 0x1000u)) {
        klog("[pectin:gpu] failed to map MMU page table / scratch\n");
        return false;
    }
    g.pt = reinterpret_cast<volatile uint32_t *>(g.pt_map.raw());
    for (uint32_t i = 0; i < kV3dPtEntries; ++i) g.pt[i] = 0u;
    __asm__ volatile("dsb sy" ::: "memory");

    if (!program_mmu_and_irqs()) return false;

    int d4_arg = 1;
    (void)kpi_PE_parse_boot_argn("pi5_v3d_d4", &d4_arg, sizeof(d4_arg));
    g.d4_opt_enabled = (d4_arg != 0);

    int pipe_arg = 1;
    (void)kpi_PE_parse_boot_argn("pi5_v3d_pipe", &pipe_arg, sizeof(pipe_arg));
    g.pipe_enabled = (pipe_arg != 0);

    int qspin_arg = static_cast<int>(kDefaultQueueSpinUs);
    (void)kpi_PE_parse_boot_argn("pi5_v3d_qspin", &qspin_arg, sizeof(qspin_arg));
    if (qspin_arg < 0) qspin_arg = 0;
    if (qspin_arg > 1000) qspin_arg = 1000;
    g.qspin_us = static_cast<uint32_t>(qspin_arg);

    int wspin_arg = static_cast<int>(kDefaultWaitSpinUs);
    (void)kpi_PE_parse_boot_argn("pi5_v3d_wspin", &wspin_arg, sizeof(wspin_arg));
    if (wspin_arg < 0) wspin_arg = 0;
    if (wspin_arg > 2000) wspin_arg = 2000;
    g.wspin_us = static_cast<uint32_t>(wspin_arg);

    setup_irqs();

    g.online = true;
    klog("[pectin:gpu] 4 MiB MMU active (pt=0x%llx scratch=0x%llx)\n",
              static_cast<unsigned long long>(kV3dPtPhys),
              static_cast<unsigned long long>(kV3dScratchPhys));

    kpi_IOLockLock(g.hw_lock);
    kpi_IOLockLock(g.lock);
    if (auto *bo = create_bo_locked(TileOverflow::chunk)) {
        g.tiles.address = bo->gpu_va;
        g.tiles.bytes = static_cast<uint32_t>(bo->size_bytes);
    }
    kpi_IOLockUnlock(g.lock);
    kpi_IOLockUnlock(g.hw_lock);
    return true;
}

bool is_online() noexcept { return g.online; }
uint64_t last_fault[11];
uint64_t last_stall[4];

void query_info(DeviceInfo &out) noexcept {
    mem_zero(&out, sizeof(out));
    out.hub_ident0 = g.hub_ident0;
    out.hub_ident1 = g.hub_ident1;
    out.hub_ident2 = g.hub_ident2;
    out.hub_ident3 = g.hub_ident3;
    out.core_ident0 = g.core_ident0;
    out.core_ident1 = g.core_ident1;
    out.core_ident2 = g.core_ident2;
    out.ver = g.ver;
    out.iprev = g.iprev;
    out.total_qpus = g.total_qpus;
    out.va_width = g.va_width;
    out.pa_width = g.pa_width;
    out.self_test_pass = g.self_test_pass;
    out.self_test_mbps = g.self_test_mbps;
    out.csd_self_test_pass = g.csd_self_test_pass;
    out.csd_gflops_x10 = g.csd_gflops_x10;
    out.tfu_jobs = g.tfu_jobs;
    out.cl_jobs = g.cl_jobs;
    out.csd_jobs = g.csd_jobs;

    mbox::Telemetry tel{};
    mbox::query_telemetry(tel);
    out.board_rev = tel.board_rev;
    out.arm_cur_hz = tel.arm_cur_hz;
    out.arm_meas_hz = tel.arm_meas_hz;
    out.arm_max_hz = tel.arm_max_hz;
    out.v3d_cur_hz = tel.v3d_cur_hz;
    out.v3d_meas_hz = tel.v3d_meas_hz;
    out.v3d_max_hz = tel.v3d_max_hz;
    out.temp_millic = tel.temp_millic;
    out.throttled = tel.throttled;
}

bool create_bo(size_t req_size, uintptr_t owner, BoCreateResult &out) noexcept {
    if (!g.online || owner == kKernelOwner) return false;
    void *kv = nullptr;
    IOBufferMemoryDescriptor *mem = alloc_bo_memory(req_size, &kv);
    if (!mem) return false;
    kpi_IOLockLock(g.lock);
    BoEntry *bo = map_bo_memory_locked(req_size, mem, kv);
    const bool ok = (bo != nullptr);
    if (ok) {
        bo->owner = owner;
        out.handle = bo->handle;
        out.gpu_va = bo->gpu_va;
        out.aligned_size = bo->size_bytes;
    }
    kpi_IOLockUnlock(g.lock);
    if (!ok) free_bo_memory(mem);
    return ok;
}

bool import_iosurface(uint32_t surface_id, task_t task, uintptr_t owner, BoCreateResult &out) noexcept {
    if (!g.online || owner == kKernelOwner) return false;
    kpi_IOLockLock(g.lock);
    BoEntry *bo = import_iosurface_locked(surface_id, task);
    const bool ok = (bo != nullptr);
    if (ok) {
        bo->owner = owner;
        out.handle = bo->handle;
        out.gpu_va = bo->gpu_va;
        out.aligned_size = bo->size_bytes;
    }
    kpi_IOLockUnlock(g.lock);
    return ok;
}

bool map_screen_buffer(uint32_t display, uint32_t index, uint64_t base, size_t bytes, BoCreateResult &out) noexcept {
    if (!g.online || display > 1u || index > 1u) return false;
    kpi_IOLockLock(g.lock);
    const bool ok = g.screens[display][index].resolve(base, bytes, out, map_phys_bo_locked);
    kpi_IOLockUnlock(g.lock);
    return ok;
}

template<class Match>
static bool any_screen_buffer(Match match) noexcept {
    for (const auto &display : g.screens)
        for (const auto &buffer : display)
            if (match(buffer)) return true;
    return false;
}

bool register_scanout_conversion(uint32_t surface_id, task_t task, uintptr_t owner,
                                 uint32_t handle, uint32_t pitch) noexcept {
    if (!g.online || !task || !owner || !surface_id || !handle || !pitch) return false;
    kpi_IOLockLock(g.lock);
    auto *bo = find_bo_locked(handle);
    if (!bo || bo->owner != owner || bo->kind != kBoKindAlloc) {
        kpi_IOLockUnlock(g.lock);
        return false;
    }
    IOSurfaceRoot *root = get_surface_root_locked();
    IOSurface *surface = root ? kpi_IOSurfaceRoot_lookupSurface(root, surface_id, task) : nullptr;
    const uint32_t width = surface ? kpi_IOSurface_getWidth(surface) : 0u;
    const uint32_t height = surface ? kpi_IOSurface_getHeight(surface) : 0u;
    const uint32_t format = surface ? kpi_IOSurface_getPixelFormat(surface) : 0u;
    const bool valid = needs_conversion(format) &&
                       width >= 640u && width <= 4096u && height >= 400u && height <= 2160u &&
                       pitch >= width * 4u && (pitch & 3u) == 0u && pitch / 4u <= 0xffffu &&
                       static_cast<uint64_t>(pitch) * height <= bo->size_bytes;
    if (valid) {
        if (bo->scanout_source != surface) {
            if (bo->scanout_source) kpi_OSObject_release(reinterpret_cast<const OSObject *>(bo->scanout_source));
            bo->scanout_source = surface;
            surface = nullptr;
        }
        bo->scanout_pitch = pitch;
    }
    if (surface) kpi_OSObject_release(reinterpret_cast<const OSObject *>(surface));
    kpi_IOLockUnlock(g.lock);
    if (!valid) {
        static uint32_t notes = 0u;
        if (__atomic_fetch_add(&notes, 1u, __ATOMIC_RELAXED) < 8u) {
            klog("[pectin:dual-hdmi] scanout conversion rejected: surface=%u format=0x%08x %ux%u pitch=%u\n",
                 surface_id, format, width, height, pitch);
        }
    }
    return valid;
}

bool missing_conversion(uint32_t surface_id, task_t task, uintptr_t owner,
                        display::CopyTiming &waits) noexcept {
    if (!g.online || !task || !owner || !surface_id) return false;
    const auto start = now_usec();
    kpi_IOLockLock(g.lock);
    waits.buffers_us = now_usec() - start;
    auto *root = get_surface_root_locked();
    auto *surface = root ? kpi_IOSurfaceRoot_lookupSurface(root, surface_id, task) : nullptr;
    // BGRA may be imported on demand. Only reject a surface
    // that the copy path itself requires to have been staged.
    bool missing = false;
    if (surface) {
        missing = needs_conversion(kpi_IOSurface_getPixelFormat(surface)) &&
                  !find_conversion(g.bos, g.bo_active_end, surface, owner,
                                   kpi_IOSurface_getWidth(surface), kpi_IOSurface_getHeight(surface));
    }
    if (surface) kpi_OSObject_release(reinterpret_cast<const OSObject *>(surface));
    kpi_IOLockUnlock(g.lock);
    return missing;
}

display::CopyResult present_iosurface_on_scanout(uint32_t surface_id, task_t task, uintptr_t owner, uint32_t port,
                                 uint32_t buffer, uint64_t phys, uint32_t capacity,
                                 display::Raster output, display::Raster &layout,
                                 display::CopyTiming &waits) noexcept {
    using display::CopyResult;
    waits = {};
    // All destination arguments come from the in-kernel display's acquired buffer.
    if (!g.online || !task || port >= 2u || buffer >= 2u ||
        !output.width || output.width > 4096u || !output.height || output.height > 2160u ||
        !phys || (phys & 4095u)) return CopyResult::InvalidTarget;

    struct Target {
        uint64_t phys;
        uint32_t size;
        uint32_t handle;
    };
    static Target targets[2][2]{};
    const uint64_t begin = now_usec();
    kpi_IOLockLock(g.hw_lock);
    const uint64_t hardware = now_usec();
    kpi_IOLockLock(g.lock);
    waits = {hardware - begin, now_usec() - hardware};
    IOSurfaceRoot *root = get_surface_root_locked();
    IOSurface *surf = root ? kpi_IOSurfaceRoot_lookupSurface(root, surface_id, task) : nullptr;
    if (!surf) {
        kpi_IOLockUnlock(g.lock);
        kpi_IOLockUnlock(g.hw_lock);
        return CopyResult::NoSurface;
    }
    const uint32_t format = kpi_IOSurface_getPixelFormat(surf);
    const auto raster = display::Raster::for_copy(kpi_IOSurface_getWidth(surf), kpi_IOSurface_getHeight(surf),
                                                  output, capacity);
    if (!raster.width) {
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(surf));
        kpi_IOLockUnlock(g.lock);
        kpi_IOLockUnlock(g.hw_lock);
        return CopyResult::InvalidTarget;
    }
    const auto [width, height, pitch] = raster;
    const auto bytes = pitch * height;
    layout = raster.scaled(output) ? raster : display::Raster{};
    uint32_t src_pitch = kpi_IOSurface_getBytesPerRow(surf);
    const bool direct = format == kScanoutBgra && src_pitch >= width * 4u &&
                        (src_pitch & 3u) == 0u && src_pitch / 4u <= 0xffffu;
    const bool converted = needs_conversion(format);
    BoEntry *src = nullptr;
    if (converted) {
        src = find_conversion(g.bos, g.bo_active_end, surf, owner, width, height);
        if (src) src_pitch = src->scanout_pitch;
    } else if (direct) {
        for (uint32_t i = 0; i < g.bo_active_end; ++i) {
            if (g.bos[i].used && g.bos[i].iosurf == surf) {
                src = &g.bos[i];
                break;
            }
        }
    }
    const bool temporary = direct && !src;
    if (temporary) {
        src = map_iosurface_locked(surf);
    } else {
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(surf));
    }

    auto &target = targets[port][buffer];
    BoEntry *dst = nullptr;
    if (src && static_cast<uint64_t>(src_pitch) * height <= src->size_bytes && src->use.pin()) {
        if (target.handle != 0u && (target.phys != phys || target.size < bytes)) {
            (void)destroy_bo_locked(target.handle);
            target = {};
        }
        if (target.handle == 0u) {
            dst = map_phys_bo_locked(phys, bytes);
            if (dst) target = {phys, bytes, dst->handle};
        } else {
            dst = find_bo_locked(target.handle);
        }
    }
    if (!src || !dst) {
        if (temporary && src) (void)destroy_bo_locked(src->handle);
        kpi_IOLockUnlock(g.lock);
        kpi_IOLockUnlock(g.hw_lock);
        if (!direct && !converted) return CopyResult::Unsupported;
        if (converted && !src) return CopyResult::NoConversion;
        return CopyResult::Mapping;
    }
    const uint32_t source_handle = src->handle;
    TfuJobReq req{};
    req.iia = src->gpu_va;
    req.iis = src_pitch >> 2;
    req.ioa = dst->gpu_va;
    req.ios = (height << 16) | width;
    req.ioc = (pitch >> 2) << 16;
    req.icfg = 101u << 16; // V3D 7.1 linear 32-bit raster blit, as used by the Metal bundle.
    kpi_IOLockUnlock(g.lock);
    const bool ok = submit_tfu_locked(req, nullptr);
    kpi_IOLockLock(g.lock);
    src = find_bo_locked(source_handle);
    if (src) {
        // A failed copy was stopped by a reset. Keep its source only if that reset did not finish.
        if (ok || !g.recovery.blocked()) {
            unpin_bo_locked(*src);
            if (temporary) (void)destroy_bo_locked(source_handle);
        }
    }
    kpi_IOLockUnlock(g.lock);
    kpi_IOLockUnlock(g.hw_lock);
    return ok ? CopyResult::Done : CopyResult::Fault;
}

/* Take g.lock to release memory of 'owner'. A direct job names no buffers, so if one of this client
 * is running on another thread, wait for it first: hw_lock is then held too, and returned as true. */
static bool lock_for_release(uintptr_t owner) noexcept {
    kpi_IOLockLock(g.lock);
    if (g.direct_owner != owner) return false;
    kpi_IOLockUnlock(g.lock);
    kpi_IOLockLock(g.hw_lock);
    kpi_IOLockLock(g.lock);
    return true;
}

bool destroy_bo(uint32_t handle, uintptr_t owner) noexcept {
    if (!g.online || owner == kKernelOwner) return false;
    const bool hw_held = lock_for_release(owner);
    /* Only the creating client may free a BO; kernel BOs (OOM overflow, FB) never.
     * A BO that a queued or running v2 job uses is freed when the last one retires. */
    BoEntry *bo = owned_bo_locked(handle, owner);
    bool ok = bo && !g.recovery.blocked();
    if (ok && bo->use.release()) ok = destroy_bo_locked(handle);
    kpi_IOLockUnlock(g.lock);
    if (hw_held) kpi_IOLockUnlock(g.hw_lock);
    return ok;
}

uint32_t release_owner(uintptr_t owner) noexcept {
    if (!g.online || owner == kKernelOwner) return 0u;
    quiesce_owner(owner);   /* uAPI v2: no queued/running job may still use these BOs */
    uint32_t freed = 0u;
    const bool hw_held = lock_for_release(owner);
    for (uint32_t i = 0; i < kMaxBos; ++i) {
        if (!g.bos[i].used || g.bos[i].owner != owner) continue;
        if (g.bos[i].use.users() != 0u || g.recovery.blocked()) {
            /* quiesce timed out: the GPU may still use it, so leak rather than free */
            klog("[pectin:gpu] release_owner: BO %u still pinned (%u), leaked\n",
                 g.bos[i].handle, g.bos[i].use.users());
            continue;
        }
        if (destroy_bo_locked(g.bos[i].handle)) ++freed;
    }
    kpi_IOLockUnlock(g.lock);
    if (hw_held) kpi_IOLockUnlock(g.hw_lock);
    return freed;
}

IOMemoryDescriptor *retain_bo_memory(uint32_t handle, uintptr_t owner) noexcept {
    if (!g.online) return nullptr;
    kpi_IOLockLock(g.lock);
    BoEntry *bo = owned_bo_locked(handle, owner);
    IOMemoryDescriptor *md = nullptr;
    if (bo) {
        bo->cpu_mapped = true;
        md = (bo->kind == kBoKindAlloc)
                 ? reinterpret_cast<IOMemoryDescriptor *>(bo->mem)
                 : bo->ext_md;
    }
    if (md) kpi_OSObject_retain(reinterpret_cast<const OSObject *>(md));
    kpi_IOLockUnlock(g.lock);
    return md;
}

bool codec_pin(uint32_t handle, uintptr_t owner, size_t need, CodecPin &out) noexcept {
    if (!g.online || owner == kKernelOwner) return false;
    kpi_IOLockLock(g.lock);
    BoEntry *bo = owned_bo_locked(handle, owner);
    const bool ok = bo && bo->kind == kBoKindAlloc && bo->prepared && bo->mem &&
                    bo->kvaddr && !bo->codec && bo->size_bytes >= need && bo->use.pin();
    if (ok) {
        bo->codec = true;
        out = {handle, reinterpret_cast<IOMemoryDescriptor *>(bo->mem), bo->kvaddr, bo->size_bytes,
               &bo->cpu_mapped};
    }
    kpi_IOLockUnlock(g.lock);
    return ok;
}

void codec_unpin(CodecPin &pin, bool abandon) noexcept {
    kpi_IOLockLock(g.lock);
    BoEntry *bo = find_bo_locked(pin.handle);
    if (bo && bo->codec) {
        if (abandon) {
            bo->owner = kKernelOwner;
        } else {
            bo->codec = false;
            unpin_bo_locked(*bo);
        }
    }
    kpi_IOLockUnlock(g.lock);
    pin.handle = 0u;
}

bool cache_sync_bo(uint32_t handle, uintptr_t owner) noexcept {
    if (!g.online) return false;
    kpi_IOLockLock(g.lock);
    BoEntry *bo = owned_bo_locked(handle, owner);
    const bool ok = (bo != nullptr && bo->kvaddr != nullptr);
    if (!ok) {
        kpi_IOLockUnlock(g.lock);
        return false;
    }
    if (g.d4_opt_enabled && !bo->cpu_mapped) {
        g.d4_skipped_syncs++;
        g.d4_skipped_bytes += bo->size_bytes;
        kpi_IOLockUnlock(g.lock);
        return true;
    }
    void *const kvaddr = bo->kvaddr;
    const size_t size_bytes = bo->size_bytes;
    if (bo->use.pin()) {
        kpi_IOLockUnlock(g.lock);
        cpu_cache_clean_inv(kvaddr, size_bytes);
        kpi_IOLockLock(g.lock);
        BoEntry *bo2 = find_bo_locked(handle);
        if (bo2) unpin_bo_locked(*bo2);
        kpi_IOLockUnlock(g.lock);
    } else {
        cpu_cache_clean_inv(kvaddr, size_bytes);
        kpi_IOLockUnlock(g.lock);
    }
    return true;
}

namespace {

bool owner_can_reference_bo_locked(const BoEntry &bo, uintptr_t owner, bool allow_fb) noexcept {
    if (!bo.used || bo.use.released()) return false;
    if (owner == kKernelOwner) return true;
    if (bo.owner == owner) return true;
    /* Only the shared scanout FB BOs (never internal OOM overflow pool BOs!) may be referenced:
     * the firmware framebuffer and the second scanout buffer of the two-buffer flip. */
    return allow_fb && any_screen_buffer([&](const auto &b) { return b.owns(bo.handle); });
}

// The address index proves containment only. Every path still applies
// the client's access policy before using the handle or submitting work.
const BoEntry *job_buffer(uintptr_t owner, uint64_t address, uint64_t bytes, bool display) noexcept {
    const auto *bo = g.addresses->resolve(g.bos, address, bytes);
    return bo && owner_can_reference_bo_locked(*bo, owner, display) ? bo : nullptr;
}

bool validate_cl_job_locked(const ClJobReq &req, uintptr_t owner) noexcept {
    return command_spans(req, [owner](uint32_t address, uint32_t bytes) {
        return job_buffer(owner, address, bytes, false) != nullptr;
    });
}

} // namespace

/* Call with g.lock held, before the direct job starts; and after it, still under hw_lock. */
static inline void direct_begin_locked(uintptr_t owner) noexcept { g.direct_owner = owner; }
static void direct_end() noexcept {
    kpi_IOLockLock(g.lock);
    g.direct_owner = 0u;
    kpi_IOLockUnlock(g.lock);
}

static uint32_t g_fb_stall_logs = 0u;

bool submit_tfu(const TfuJobReq &req, uintptr_t owner, uint64_t *elapsed_us) noexcept {
    if (!g.online) return false;
    kpi_IOLockLock(g.hw_lock);
    kpi_IOLockLock(g.lock);
    const bool valid = job_buffer(owner, req.iia, 16, true) &&
                       job_buffer(owner, req.ioa, 16, true);
    if (valid) direct_begin_locked(owner);
    kpi_IOLockUnlock(g.lock);
    uint64_t dt = 0;
    const bool ok = valid && submit_tfu_locked(req, &dt);
    if (ok) {
        if (elapsed_us) *elapsed_us = dt;
        v3d_svc::account_gpu_time(owner, dt);
    }
    if (valid) direct_end();
    bool to_fb = false;
    uint64_t presents = 0ULL, gap_us = 0ULL;
    uint32_t prev_ios = 0u;
    if (ok && any_screen_buffer([&](const auto &b) { return b.contains(req.ioa); })) {
        to_fb = true;
        const uint64_t now = now_usec();
        if (g.fb_last_present_us != 0ULL && now > g.fb_last_present_us) gap_us = now - g.fb_last_present_us;
        g.fb_last_present_us = now;
        prev_ios = g.fb_last_ios;
        g.fb_last_ios = req.ios;
        presents = ++g.fb_presents;
    }
    kpi_IOLockUnlock(g.hw_lock);
    if (to_fb) {
        /* Serial-visible proof that WindowServer is still presenting (it does not log to serial):
         * first presents, every 600th, size changes, and (capped) resumption after a >5 s gap.
         * An idle desktop legitimately stops presenting, so a gap alone is not an error. */
        if (presents <= 3ULL || (presents % 600ULL) == 0ULL || req.ios != prev_ios) {
            klog("[pectin:gpu] FB present #%llu via TFU %ux%u gap=%llums\n",
                 static_cast<unsigned long long>(presents), req.ios & 0xffffu, req.ios >> 16,
                 static_cast<unsigned long long>(gap_us / 1000ULL));
            if (g.irq.enabled && (presents == 1ULL || (presents % 600ULL) == 0ULL)) {
                klog("[pectin:gpu] IRQ stats: hub=%llu core=%llu wakes=%llu fast=%llu waits=%llu to=%llu | D4 skip=%llu (%llu KiB)\n",
                     static_cast<unsigned long long>(g.irq.hub_irqs),
                     static_cast<unsigned long long>(g.irq.core_irqs),
                     static_cast<unsigned long long>(g.irq.wakes),
                     static_cast<unsigned long long>(g.irq.fast_hits),
                     static_cast<unsigned long long>(g.irq.irq_waits),
                     static_cast<unsigned long long>(g.irq.timeouts),
                     static_cast<unsigned long long>(g.d4_skipped_syncs),
                     static_cast<unsigned long long>(g.d4_skipped_bytes >> 10));
            }
        } else if (gap_us > 5000000ULL && g_fb_stall_logs < 32u) {
            ++g_fb_stall_logs;
            klog("[pectin:gpu] FB present #%llu resumed after %llums stall\n",
                 static_cast<unsigned long long>(presents), static_cast<unsigned long long>(gap_us / 1000ULL));
        }
    }
    return ok;
}

static uint32_t g_cl_fail_logs = 0u;

bool submit_cl(const ClJobReq &req, uintptr_t owner, uint64_t *elapsed_us) noexcept {
    if (!g.online) return false;
    kpi_IOLockLock(g.hw_lock);
    kpi_IOLockLock(g.lock);
    const bool valid = validate_cl_job_locked(req, owner);
    if (valid) direct_begin_locked(owner);
    kpi_IOLockUnlock(g.lock);
    uint64_t dt = 0;
    const bool ok = valid && submit_cl_locked(req, &dt);
    if (ok) {
        if (elapsed_us) *elapsed_us = dt;
        v3d_svc::account_gpu_time(owner, dt);
    }
    if (valid) direct_end();
    kpi_IOLockUnlock(g.hw_lock);
    /* One line per failed job (first 64), with the job's addresses, so a user-space
     * CLIF dump can be matched to the fault/timeout line printed above it. */
    if (!ok && g_cl_fail_logs < 64u) {
        ++g_cl_fail_logs;
        vlog("[pectin:gpu] SUBMIT_CL %s: owner=%p bcl=0x%08x..0x%08x rcl=0x%08x..0x%08x "
             "qma=0x%08x qms=0x%x qts=0x%08x cl_jobs=%llu\n",
             valid ? "FAILED on the GPU" : "REJECTED (addresses not in caller's BOs)",
             reinterpret_cast<void *>(owner), req.bcl_start, req.bcl_end, req.rcl_start,
             req.rcl_end, req.qma, req.qms, req.qts, g.cl_jobs);
    }
    return ok;
}

bool submit_cl_batch(const ClBatchReq &req, uintptr_t owner, uint64_t *elapsed_us) noexcept {
    if (!g.online || req.pre_sync_count > 32u || req.post_sync_count > 4u) return false;
    kpi_IOLockLock(g.hw_lock);
    kpi_IOLockLock(g.lock);
    if (!validate_cl_job_locked(req.cl, owner)) {
        kpi_IOLockUnlock(g.lock);
        kpi_IOLockUnlock(g.hw_lock);
        return false;
    }
    for (uint32_t i = 0; i < req.pre_sync_count; ++i) {
        BoEntry *bo = find_bo_locked(req.pre_sync_handles[i]);
        if (!bo || !owner_can_reference_bo_locked(*bo, owner, true)) {
            kpi_IOLockUnlock(g.lock);
            kpi_IOLockUnlock(g.hw_lock);
            return false;
        }
        if (bo->kvaddr) {
            if (g.d4_opt_enabled && !bo->cpu_mapped) {
                g.d4_skipped_syncs++;
                g.d4_skipped_bytes += bo->size_bytes;
            } else {
                cpu_cache_clean_inv(bo->kvaddr, bo->size_bytes);
            }
        }
    }
    for (uint32_t i = 0; i < req.post_sync_count; ++i) {
        BoEntry *bo = find_bo_locked(req.post_sync_handles[i]);
        if (!bo || !owner_can_reference_bo_locked(*bo, owner, true)) {
            kpi_IOLockUnlock(g.lock);
            kpi_IOLockUnlock(g.hw_lock);
            return false;
        }
    }
    direct_begin_locked(owner);
    kpi_IOLockUnlock(g.lock);
    uint64_t dt = 0;
    const bool ok = submit_cl_locked(req.cl, &dt);
    if (ok) {
        if (elapsed_us) *elapsed_us = dt;
        v3d_svc::account_gpu_time(owner, dt);
    }
    direct_end();
    if (ok && req.post_sync_count) {
        kpi_IOLockLock(g.lock);
        for (uint32_t i = 0; i < req.post_sync_count; ++i) {
            BoEntry *bo = find_bo_locked(req.post_sync_handles[i]);
            if (bo && bo->kvaddr) {
                if (g.d4_opt_enabled && !bo->cpu_mapped) {
                    g.d4_skipped_syncs++;
                    g.d4_skipped_bytes += bo->size_bytes;
                } else {
                    cpu_cache_clean_inv(bo->kvaddr, bo->size_bytes);
                }
            }
        }
        kpi_IOLockUnlock(g.lock);
    }
    kpi_IOLockUnlock(g.hw_lock);
    return ok;
}

bool submit_csd(const CsdJobReq &req, uintptr_t owner, uint64_t *elapsed_us) noexcept {
    if (!g.online) return false;
    kpi_IOLockLock(g.hw_lock);
    kpi_IOLockLock(g.lock);
    const uint64_t code_va = static_cast<uint64_t>(req.cfg[5]) & ~0x7ULL;
    const uint64_t unif_va = static_cast<uint64_t>(req.cfg[6]);
    bool ok = job_buffer(owner, code_va, 8, false) != nullptr;
    if (ok && unif_va != 0ULL) ok = job_buffer(owner, unif_va, 4, false) != nullptr;
    if (ok) direct_begin_locked(owner);
    kpi_IOLockUnlock(g.lock);
    if (ok) {
        uint64_t dt = 0;
        ok = submit_csd_locked(req, &dt);
        if (ok) {
            if (elapsed_us) *elapsed_us = dt;
            v3d_svc::account_gpu_time(owner, dt);
        }
        direct_end();
    }
    kpi_IOLockUnlock(g.hw_lock);
    return ok;
}

/* =========================================================================
 * uAPI v2: asynchronous job queue (see v3d71_hw.hpp)
 *
 * Locks: g.lock (V3D + BO table) and q.lock (ring + counters) are never held
 * together. The worker pops a job under q.lock, runs it under g.lock exactly
 * like the v1 path (so v1 and v2 jobs are serialised), then retires it under
 * q.lock. Retirement is in FIFO order, so "completed" is a plain counter.
 *
 * Waiting: the worker blocks on &q.count via IOLockSleep while idle and is
 * woken immediately by queue_job() via IOLockWakeup. WAIT_SEQNO and
 * quiesce_owner() block on &q.storage->history.completed via IOLockSleepDeadline and are woken
 * immediately on every job retirement, avoiding IOSleep(1) polling latency.
 * ========================================================================= */
namespace {

constexpr uint32_t kQueueDepth = PECTIN_QUEUE_JOBS;
enum : uint8_t { kJobFree = 0, kJobCl = 1, kJobTfu = 2, kJobCsd = 3 };

struct QueuedJob {
    uint8_t type;
    bool cancelled;
    bool private_memory;
    bool desktop;
    uint32_t flags;
    uint32_t bo_count;
    uint32_t pad2_;
    uintptr_t owner;
    uint64_t seqno;
    union {
        ClJobReq cl;
        TfuJobReq tfu;
        CsdJobReq csd;
    };
    uint32_t bo_handles[kV2MaxJobBos];
};

// mem_copy and mem_zero work byte by byte. These run for every job, also with the queue locked.
using JobWord = uint64_t __attribute__((may_alias));
constexpr uint32_t kJobWords = sizeof(QueuedJob) / sizeof(JobWord);
static_assert(alignof(QueuedJob) == alignof(JobWord) && sizeof(QueuedJob) % sizeof(JobWord) == 0);

void copy_job(QueuedJob &to, const QueuedJob &from) noexcept {
    auto *d = reinterpret_cast<JobWord *>(&to);
    const auto *s = reinterpret_cast<const JobWord *>(&from);
    for (uint32_t i = 0; i < kJobWords; ++i) d[i] = s[i];
}

void clear_job(QueuedJob &job) noexcept {
    auto *d = reinterpret_cast<JobWord *>(&job);
    for (uint32_t i = 0; i < kJobWords; ++i) d[i] = 0;
}

struct QueueStorage {
    QueuedJob ring[kQueueDepth];
    uint64_t paired;
    CompletionHistory<4 * kQueueDepth> history;
};

struct JobQueue {
    IOLock *lock;
    QueueStorage *storage;
    uint32_t head;            /* next job to run */
    uint32_t count;           /* queued, not yet popped */
    uint32_t clients;         /* of those, the jobs of other clients than the desktop */
    volatile uint32_t count_atomic;
    uint64_t submitted;       /* last seqno handed out */
    volatile uint64_t submitted_atomic;
    volatile uint64_t completed_atomic;
    uint64_t last_failed;
    uint64_t failed_jobs;
    uintptr_t running_owner;    /* owner of the job currently executing on CT1/TFU, 0 if none */
    uintptr_t prefetched_owner; /* owner of the next CL job pipelined on CT0, 0 if none */
    bool worker_sleeping;
    uint32_t seqno_waiters;
    bool worker_started;
};

JobQueue q{};

/* Lazily set up on the first v2 submit, so a kernel with this patch boots exactly
 * like one without it until a v2 client appears. Called with no lock held; the
 * first-use race is closed by doing it under g.lock. */
void worker_thread(void *) noexcept;

/* Frees the slot of the next job. With q.lock held. */
void pop_job_locked() noexcept {
    QueuedJob &job = q.storage->ring[q.head];
    if (!job.desktop) --q.clients;
    job.type = kJobFree;
    q.head = (q.head + 1u) % kQueueDepth;
    --q.count;
    __atomic_store_n(&q.count_atomic, q.count, __ATOMIC_RELEASE);
}

bool ensure_queue() noexcept {
    if (q.worker_started) return true;
    kpi_IOLockLock(g.lock);
    bool ok = q.worker_started;
    if (!ok) {
        if (!q.lock) q.lock = kpi_IOLockAlloc();
        if (!q.storage) {
            q.storage = static_cast<QueueStorage *>(kpi_IOMallocData(sizeof(QueueStorage)));
            if (q.storage) mem_zero(q.storage, sizeof(QueueStorage));
        }
        if (q.lock && q.storage && kpi_IOCreateThread(worker_thread, nullptr)) {
            q.worker_started = true;
            ok = true;
            klog("[pectin:gpu] uAPI v2 job queue started (depth %u)\n", kQueueDepth);
        }
    }
    kpi_IOLockUnlock(g.lock);
    return ok;
}

void unpin_locked(const QueuedJob &j) noexcept {
    for (uint32_t i = 0; i < j.bo_count; ++i) {
        BoEntry *bo = find_bo_locked(j.bo_handles[i]);
        if (bo) unpin_bo_locked(*bo);
    }
}

/* Publish which buffer is at the address of a page fault: one that the job does not list, the end of one that it
 * does, or none any more (zeros). */
[[gnu::cold, clang::minsize]] void report_fault_locked(const QueuedJob &job, uint64_t address) noexcept {
    const auto *at = g.addresses->holder(g.bos, address);
    const auto *before = g.addresses->holder(g.bos, address - BufferIndex::stride);
    bool listed = false, before_listed = false;
    last_fault[0] = job.seqno;
    last_fault[1] = address;
    last_fault[2] = last_fault[3] = 0u;
    if (at) {
        for (uint32_t i = 0; i < job.bo_count; ++i) listed |= job.bo_handles[i] == at->handle;
        last_fault[2] = at->gpu_va;
        last_fault[3] = at->size_bytes;
    }
    last_fault[9] = 0u;
    if (before) {
        for (uint32_t i = 0; i < job.bo_count; ++i) before_listed |= job.bo_handles[i] == before->handle;
        last_fault[9] = pack(before->gpu_va, static_cast<uint32_t>(before->size_bytes));
    }
    const bool inside = address < BufferIndex::extent;
    const uint32_t freed = inside ? g.addresses->retired[address / BufferIndex::stride] : 0u;
    last_fault[8] = freed ? static_cast<uint32_t>(last_fault[8]) - freed : ~0ULL;
    last_fault[10] = pack(inside ? g.pt[address >> 12] : 0u, job.type | job.desktop << 8 | before_listed << 16);
    /* A fault while two jobs overlap fails both, and only one of them may list the buffer. */
    last_fault[4] = last_fault[4] << 1 | listed;
}

struct SyncSpan {
    void *kvaddr;
    size_t size;
    bool post_sync;
};

/* Only skip cache maintenance for GPU-private tile scratch that does not overlap command streams. */
inline bool is_pure_tile_scratch(const BoEntry &bo, const QueuedJob &job) noexcept {
    if (job.type != kJobCl || bo.kind != kBoKindAlloc) return false;
    const bool matches_q =
        (job.cl.qma != 0u && bo.gpu_va == job.cl.qma) ||
        (job.cl.qts != 0u && bo.gpu_va == job.cl.qts);
    if (!matches_q) return false;
    const uint64_t bo_start = bo.gpu_va;
    const uint64_t bo_end = bo_start + bo.size_bytes;
    if (job.cl.bcl_start >= bo_start && job.cl.bcl_start < bo_end) return false;
    if (job.cl.rcl_start >= bo_start && job.cl.rcl_start < bo_end) return false;
    return true;
}

// Both engines use the same address space and cache. Dispatch only adjacent
// disjoint jobs. Wait for both completion bits before cleaning or unpinning.
bool run_pair(const ClJobReq &cl, const CsdJobReq &csd, uint64_t &render_us) noexcept {
    clear_irq_state(kIntFrDone | kIntCsdDoneV7, kHubIntMmuErr);
    const uint64_t start = now_usec();
    uint64_t deadline = g.irq.enabled ? make_deadline_us(500000ULL) : 0ULL;
    ClProgress progress{};
    g.core0.wr32(kCleCt1Qba, cl.rcl_start);
    g.core0.wr32(kCleCt1Qea, cl.rcl_end);
    start_compute(csd);
    uint32_t pending = kIntFrDone | kIntCsdDoneV7;
    uint64_t compute_us = 0;
    while (pending) {
        const uint64_t elapsed = now_usec() - start;
        const uint32_t left = elapsed >= 500000 ? 0u : static_cast<uint32_t>(500000 - elapsed);
        uint32_t core = 0, hub = 0;
        const unsigned threads = (pending & kIntFrDone) ? 2u : 0u;
        if (!wait_cl_events(threads, pending, kHubIntMmuErr, deadline, left, progress, core, hub) ||
            (hub & kHubIntMmuErr) || !(core & pending)) return false;
        const uint64_t end = now_usec() - start;
        if (core & kIntFrDone) render_us = end;
        if (core & kIntCsdDoneV7) compute_us = end;
        pending &= ~core;
    }
    if (!clean_gpu_caches()) return false;
    ++g.csd_jobs;
    // Charge just the tail to compute so elapsed busy time is counted once.
    if (compute_us > render_us)
        __atomic_add_fetch(&g.busy_csd_us, compute_us - render_us, __ATOMIC_RELAXED);
    return true;
}

void worker_thread(void *) noexcept {
    QueuedJob job;
    QueuedJob pref;
    BclExecState cur_bcl{};
    BclExecState pref_bcl{};
    bool has_pref = false;
    SyncSpan spans[kV2MaxJobBos];
    uint32_t stats_logs = 0u;

    for (;;) {
        uint32_t nspans = 0u;
        if (has_pref) {
            kpi_IOLockLock(q.lock);
            q.running_owner = pref.owner;
            q.prefetched_owner = 0u;
            kpi_IOLockUnlock(q.lock);
            copy_job(job, pref);
            cur_bcl = pref_bcl;
            has_pref = false;
        } else {
            if (g.qspin_us > 0u && __atomic_load_n(&q.count_atomic, __ATOMIC_ACQUIRE) == 0u) {
                const uint64_t spin_start = now_usec();
                while (__atomic_load_n(&q.count_atomic, __ATOMIC_ACQUIRE) == 0u) {
                    if ((now_usec() - spin_start) >= g.qspin_us) break;
                    __asm__ volatile("yield" ::: "memory");
                }
            }
            kpi_IOLockLock(q.lock);
            while (q.count == 0u) {
                q.worker_sleeping = true;
                kpi_IOLockSleep(q.lock, &q.count, kThreadUnint);
                q.worker_sleeping = false;
            }
            copy_job(job, q.storage->ring[q.head]);
            pop_job_locked();
            q.running_owner = job.owner;
            kpi_IOLockUnlock(q.lock);
            mem_zero(&cur_bcl, sizeof(cur_bcl));
            cur_bcl.ok = true;

            /* Snapshot pinned BO mappings under g.lock (~2 us), then run cache maintenance and V3D
             * hardware execution WITHOUT holding g.lock so SUBMIT_CL2/CREATE_BO never stall on a
             * running GPU job. BOs stay pinned until unpin_locked() below. */
            if (!job.cancelled && g.online && (job.flags & kV2FlagCacheSync)) {
                kpi_IOLockLock(g.lock);
                for (uint32_t i = 0; i < job.bo_count; ++i) {
                    BoEntry *bo = find_bo_locked(job.bo_handles[i]);
                    if (!bo || !bo->kvaddr || !bo->size_bytes) continue;
                    bool dup = false;
                    for (uint32_t j = 0; j < nspans; ++j) {
                        if (spans[j].kvaddr == bo->kvaddr) {
                            dup = true;
                            break;
                        }
                    }
                    if (dup) continue;
                    if (g.d4_opt_enabled) {
                        if (!bo->cpu_mapped) {
                            g.d4_skipped_syncs += 2u;
                            g.d4_skipped_bytes += static_cast<uint64_t>(bo->size_bytes) * 2u;
                            continue;
                        }
                        if (is_pure_tile_scratch(*bo, job)) {
                            if (bo->tile_scratch_cleaned) {
                                g.d4_skipped_syncs += 2u;
                                g.d4_skipped_bytes += static_cast<uint64_t>(bo->size_bytes) * 2u;
                                continue;
                            }
                            bo->tile_scratch_cleaned = true;
                            g.d4_skipped_syncs += 1u;
                            g.d4_skipped_bytes += bo->size_bytes;
                            spans[nspans].kvaddr = bo->kvaddr;
                            spans[nspans].size = bo->size_bytes;
                            spans[nspans].post_sync = false;
                            ++nspans;
                            continue;
                        }
                    }
                    spans[nspans].kvaddr = bo->kvaddr;
                    spans[nspans].size = bo->size_bytes;
                    spans[nspans].post_sync = true;
                    ++nspans;
                }
                kpi_IOLockUnlock(g.lock);
                for (uint32_t i = 0; i < nspans; ++i) {
                    cpu_cache_clean_inv(spans[i].kvaddr, spans[i].size);
                }
            }
        }

        bool paired = false;
        bool ok = !job.cancelled && g.online;
        JobFault fault = JobFault::None;
        uint64_t fault_address = 0;
        if (ok) {
            kpi_IOLockLock(g.hw_lock);
            g.fault = cur_bcl.fault;    /* a direct job may have run in between */
            g.fault_address = cur_bcl.fault_address;
            if (job.type == kJobTfu || job.type == kJobCsd) {
                uint64_t dt = 0;
                ok = job.type == kJobTfu ? submit_tfu_locked(job.tfu, &dt) : submit_csd_locked(job.csd, &dt);
                if (ok) v3d_svc::account_gpu_time(job.owner, dt);
            } else {
                /* a binning that ran ahead and failed was followed by a reset already */
                bool did_reset = !cur_bcl.ok;
                if (!did_reset && !hw_usable_locked()) {
                    did_reset = true;
                    cur_bcl.ok = false;
                }
                bool reset_ok = !g.recovery.blocked();
                const bool cur_has_bcl = (job.cl.bcl_start != 0u && job.cl.bcl_end > job.cl.bcl_start);
                const bool cur_has_rcl = (job.cl.rcl_start != 0u && job.cl.rcl_end > job.cl.rcl_start);

                /* Phase 1: BCL for cur (skipped if already completed during previous job's RCL) */
                if (cur_has_bcl && cur_bcl.ok && !cur_bcl.done) {
                    if (!cur_bcl.active) cur_bcl.ok = g.mappings.synchronize(mmu_flush_all);
                    if (cur_bcl.ok && !cur_bcl.active) {
                        invalidate_gpu_caches();
                        clear_irq_state(kIntFlDone | kIntOutOMem, kHubIntMmuErr);
                        start_bcl_hw_regs(job.cl, cur_bcl);
                    }
                    if (cur_bcl.ok && !finish_bcl_hw(job.cl, cur_bcl)) {
                        cur_bcl.ok = false;
                    }
                }
                ok = cur_bcl.ok;

                uint64_t render_us = 0;
                /* Phase 2: RCL for cur, optionally overlapped with CT0 BCL of the next CL job */
                if (ok && cur_has_rcl) ok = g.mappings.synchronize(mmu_flush_all);
                if (ok && cur_has_rcl) {
                    if (g.pipe_enabled && !cur_bcl.overflow.regions() &&
                        __atomic_load_n(&q.count_atomic, __ATOMIC_ACQUIRE) > 0u) {
                        kpi_IOLockLock(q.lock);
                        if (q.count > 0u) {
                            const QueuedJob &cand = q.storage->ring[q.head];
                            const bool cand_has_bcl = cand.type == kJobCl &&
                                cand.cl.bcl_start != 0u && cand.cl.bcl_end > cand.cl.bcl_start;
                            const bool disjoint_tile =
                                !cur_has_bcl || (cand_has_bcl &&
                                cand.cl.qma != job.cl.qma && cand.cl.qts != job.cl.qts);
                            const bool bin = cand_has_bcl && cand.cl.qma && cand.cl.qts && disjoint_tile;
                            const bool compute = cand.type == kJobCsd && job.private_memory &&
                                cand.private_memory && pectin_disjoint_jobs(job.bo_handles, job.bo_count,
                                                                          cand.bo_handles, cand.bo_count);
                            if ((bin || compute) && !cand.cancelled && cand.owner == job.owner &&
                                (cand.flags & kV2FlagCacheSync) == 0u && g.mappings.idle()) {
                                copy_job(pref, cand);
                                pop_job_locked();
                                q.prefetched_owner = pref.owner;
                                paired = compute;
                                has_pref = bin;
                                mem_zero(&pref_bcl, sizeof(pref_bcl));
                                pref_bcl.ok = true;
                            }
                        }
                        kpi_IOLockUnlock(q.lock);
                    }

                    invalidate_gpu_caches();
                    if (paired) {
                        ok = run_pair(job.cl, pref.csd, render_us);
                    } else if (has_pref) {
                        clear_irq_state(kIntFrDone | kIntFlDone | kIntOutOMem, kHubIntMmuErr);
                        uint64_t bcl_end_us = 0, render_end_us = 0;
                        const uint64_t rcl_t0 = now_usec();
                        g.core0.wr32(kCleCt1Qba, job.cl.rcl_start);
                        g.core0.wr32(kCleCt1Qea, job.cl.rcl_end);
                        start_bcl_hw_regs(pref.cl, pref_bcl);
                        uint64_t rcl_deadline = g.irq.enabled ? make_deadline_us(500000ULL) : 0ULL;
                        g.pipe_hits++;

                        bool rdone = false;
                        uint32_t poll_rem_us = 500000u;
                        ClProgress progress{};
                        while (!rdone || (pref_bcl.active && !pref_bcl.done && pref_bcl.ok)) {
                            if (rdone && pref_bcl.deferred_dyn_oom) {
                                pref_bcl.deferred_dyn_oom = false;
                                if (!alloc_dyn_oom_for_bcl(pref_bcl)) {
                                    note_fault(JobFault::OutOfMemory);
                                    pref_bcl.ok = false;
                                    break;
                                }
                            }
                            uint32_t cmask = 0u;
                            if (!rdone) cmask |= kIntFrDone;
                            if (pref_bcl.active && !pref_bcl.done && pref_bcl.ok && !pref_bcl.deferred_dyn_oom) {
                                cmask |= (kIntFlDone | kIntOutOMem);
                            }
                            if (cmask == 0u) break;

                            uint32_t csts = 0u, hsts = 0u;
                            const unsigned threads = (rdone ? 0u : 2u) | ((cmask & kIntFlDone) ? 1u : 0u);
                            const bool got = wait_cl_events(threads, cmask, kHubIntMmuErr, rcl_deadline,
                                                            poll_rem_us, progress, csts, hsts);
                            if (!got) {
                                if (!rdone) {
                                    vlog("[pectin:gpu] RCL(pipe) timeout ct1cs=0x%08x ct0cs=0x%08x sts=0x%08x\n",
                                         g.core0.rd32(kCleCt1Cs), g.core0.rd32(kCleCt0Cs),
                                         g.core0.rd32(kCtlIntSts));
                                    ok = false;
                                }
                                if (pref_bcl.active && !pref_bcl.done) {
                                    vlog("[pectin:gpu] BCL(pipe) timeout ct0cs=0x%08x sts=0x%08x\n",
                                         g.core0.rd32(kCleCt0Cs), g.core0.rd32(kCtlIntSts));
                                    report_stall(pref.cl);
                                    pref_bcl.ok = false;
                                }
                                break;
                            }
                            if ((hsts & kHubIntMmuErr) != 0u) {
                                vlog("[pectin:gpu] PIPE MMU FAULT hsts=0x%08x vio=0x%08x ct1cs=0x%08x ct0cs=0x%08x\n",
                                     hsts, g.hub.rd32(kMmuVioAddr), g.core0.rd32(kCleCt1Cs),
                                     g.core0.rd32(kCleCt0Cs));
                                if (!rdone) ok = false;
                                if (pref_bcl.active && !pref_bcl.done) pref_bcl.ok = false;
                                break;
                            }
                            if ((csts & kIntFrDone) != 0u) {
                                render_end_us = now_usec();
                                rdone = true;
                            }
                            if ((csts & kIntFlDone) != 0u) {
                                bcl_end_us = rdone && (csts & kIntFrDone) ? render_end_us : now_usec();
                            }
                            if ((csts & kIntOutOMem) && !use_tile_reserve(pref_bcl)) {
                                if (!rdone) pref_bcl.deferred_dyn_oom = true;
                                else if (!alloc_dyn_oom_for_bcl(pref_bcl)) pref_bcl.ok = false;
                            }
                            if ((csts & kIntFlDone) != 0u) {
                                pref_bcl.done = true;
                                pref_bcl.active = false;
                            }
                            if (!g.irq.enabled) {
                                const uint64_t elapsed = now_usec() - rcl_t0;
                                /* past the limit: one last look at the status, not a verdict */
                                poll_rem_us = elapsed >= 500000ULL ? 0u : static_cast<uint32_t>(500000ULL - elapsed);
                            }
                        }
                        // CT1 is launched first. Only the CT0 tail extending beyond
                        // a successful CT1 belongs to the next job. Commit that tail
                        // only when the prefetched job itself succeeds.
                        if (ok && rdone) render_us = render_end_us - rcl_t0;
                        pref_bcl.busy_us = bcl_tail_us(pref_bcl.t0, bcl_end_us, ok ? render_end_us : 0);
                        if (rdone && !clean_gpu_caches()) ok = pref_bcl.ok = false;
                        if (!ok || !pref_bcl.ok) {
                            did_reset = true;
                            reset_ok = reset_after_fault_locked();
                            retire_tiles(cur_bcl, reset_ok);
                            if (pref_bcl.active || !pref_bcl.ok) {
                                pref_bcl.active = false;
                                pref_bcl.ok = false;
                                pref_bcl.fault = g.fault;
                                pref_bcl.fault_address = g.fault_address;
                                retire_tiles(pref_bcl, reset_ok);
                            }
                        }
                    } else {
                        clear_irq_state(kIntFrDone, kHubIntMmuErr);
                        const uint64_t rcl_t0 = now_usec();
                        g.core0.wr32(kCleCt1Qba, job.cl.rcl_start);
                        g.core0.wr32(kCleCt1Qea, job.cl.rcl_end);
                        uint64_t rcl_deadline = g.irq.enabled ? make_deadline_us(500000ULL) : 0ULL;

                        uint32_t csts = 0u, hsts = 0u;
                        ClProgress progress{};
                        const bool got = wait_cl_events(2u, kIntFrDone, kHubIntMmuErr, rcl_deadline,
                                                        500000u, progress, csts, hsts);
                        bool rdone = false;
                        if (got) {
                            if ((hsts & kHubIntMmuErr) != 0u) {
                                vlog("[pectin:gpu] RCL MMU FAULT hsts=0x%08x vio=0x%08x ct1cs=0x%08x\n",
                                     hsts, g.hub.rd32(kMmuVioAddr), g.core0.rd32(kCleCt1Cs));
                                ok = false;
                            } else if ((csts & kIntFrDone) != 0u) {
                                render_us = now_usec() - rcl_t0;
                                rdone = true;
                            }
                        }
                        if (!clean_gpu_caches()) ok = false;
                        if (ok && !rdone) {
                            vlog("[pectin:gpu] RCL timeout ct1cs=0x%08x sts=0x%08x\n",
                                 g.core0.rd32(kCleCt1Cs), g.core0.rd32(kCtlIntSts));
                            ok = false;
                        }
                    }
                }

                const bool idle = ok || (did_reset ? reset_ok : reset_after_fault_locked());
                retire_tiles(cur_bcl, idle);
                if (ok) {
                    g.cl_jobs++;
                    const uint64_t cl_busy = cur_bcl.busy_us + render_us;
                    __atomic_add_fetch(&g.busy_cl_us, cl_busy, __ATOMIC_RELAXED);
                    v3d_svc::account_gpu_time(job.owner, cl_busy);
                    if (stats_logs < 8u && (g.cl_jobs == 512ULL || (g.cl_jobs % 4096ULL) == 0ULL)) {
                        ++stats_logs;
                        klog("[pectin:gpu] stats cl=%llu pipe=%llu fast=%llu waits=%llu core_irq=%llu hub_irq=%llu to=%llu\n",
                             static_cast<unsigned long long>(g.cl_jobs),
                             static_cast<unsigned long long>(g.pipe_hits),
                             static_cast<unsigned long long>(g.irq.fast_hits),
                             static_cast<unsigned long long>(g.irq.irq_waits),
                             static_cast<unsigned long long>(g.irq.core_irqs),
                             static_cast<unsigned long long>(g.irq.hub_irqs),
                             static_cast<unsigned long long>(g.irq.timeouts));
                    }
                }
            }
            fault = g.fault;
            fault_address = g.fault_address;
            kpi_IOLockUnlock(g.hw_lock);
        } else {
            retire_tiles(cur_bcl, true);
        }

        for (uint32_t i = 0; i < nspans; ++i) {
            if (spans[i].post_sync) {
                cpu_cache_clean_inv(spans[i].kvaddr, spans[i].size);
            }
        }
        if (ok) fault = JobFault::None;
        else if (fault == JobFault::None) fault = JobFault::Other;
        kpi_IOLockLock(g.lock);
        if (fault == JobFault::PageFault) report_fault_locked(job, fault_address);
        unpin_locked(job);
        if (paired) unpin_locked(pref);
        kpi_IOLockUnlock(g.lock);

        if (!ok && !job.cancelled) __atomic_add_fetch(&g.faults[unsigned(fault)], paired ? 2 : 1, __ATOMIC_RELAXED);
        kpi_IOLockLock(q.lock);
        q.storage->history.retire(job.seqno, ok, job.cancelled, fault);
        if (paired) {
            q.storage->history.retire(pref.seqno, ok, false, fault);
            if (ok) ++q.storage->paired;
            q.prefetched_owner = 0;
        }
        __atomic_store_n(&q.completed_atomic, paired ? pref.seqno : job.seqno, __ATOMIC_RELEASE);
        q.running_owner = 0u;
        if (!ok && !job.cancelled) {
            q.last_failed = paired ? pref.seqno : job.seqno;
            q.failed_jobs += paired ? 2 : 1;
        }
        if (q.seqno_waiters > 0u) {
            kpi_IOLockWakeup(q.lock, &q.storage->history.completed, /*oneThread=*/false);
        }
        kpi_IOLockUnlock(q.lock);
        display::direct_job_done(job.seqno, ok);
        if (paired) display::direct_job_done(pref.seqno, ok);
        if (!ok && !job.cancelled) {
            klog("[pectin:gpu] v2 job seqno=%llu (%s) failed on the GPU: %s\n", job.seqno,
                 job.type == kJobCl ? "CL" : job.type == kJobCsd ? "CSD" : "TFU",
                 fault == JobFault::Timeout ? "timed out" : fault == JobFault::PageFault ? "page fault"
                 : fault == JobFault::OutOfMemory ? "out of memory" : "error");
        }
    }
}

// Transfer endpoints need references even if the caller omitted them.
// Resolve once per endpoint. Existing explicit references keep their order.
bool include_endpoint(QueuedJob &job, uint32_t address, uint32_t bytes, bool display) noexcept {
    const auto *buffer = job_buffer(job.owner, address, bytes, display);
    if (!buffer) return false;
    for (uint32_t i = 0; i < job.bo_count; ++i)
        if (job.bo_handles[i] == buffer->handle) return true;
    if (job.bo_count == kV2MaxJobBos) return false;
    job.bo_handles[job.bo_count++] = buffer->handle;
    return true;
}

/* written: bytes at the start of each listed buffer that the CPU has written (PectinQueuedCl::sync_bytes) */
V2Result queue_job(QueuedJob &job, uint64_t *seqno, const uint32_t *written = nullptr) noexcept {
    if (!g.online) return V2Result::kOffline;
    if (job.bo_count > kV2MaxJobBos) return V2Result::kBadArgs;
    if (!ensure_queue()) return V2Result::kOffline;
    const uint32_t listed = job.bo_count;

    /* 1. validate addresses + BO list and pin, under the V3D lock */
    BoEntry *pinned[kV2MaxJobBos];   /* includes any implicit transfer endpoints */
    kpi_IOLockLock(g.lock);
    bool valid = false;
    if (job.type == kJobCl) {
        valid = command_spans(job.cl, [&](uint32_t address, uint32_t bytes) {
            return include_endpoint(job, address, bytes, false);
        });
    } else if (job.type == kJobTfu) {
        valid = include_endpoint(job, job.tfu.iia, 16, true) &&
                include_endpoint(job, job.tfu.ioa, 16, true);
    } else if (job.type == kJobCsd) {
        valid = include_endpoint(job, job.csd.cfg[5] & ~7u, 8, false) &&
                (!job.csd.cfg[6] || include_endpoint(job, job.csd.cfg[6], 4, false));
    }
    job.private_memory = job.bo_count != 0;
    uint32_t held = 0u;   /* counted one by one: a handle may be listed more than once */
    for (; valid && held < job.bo_count; ++held) {
        BoEntry *bo = find_bo_locked(job.bo_handles[held]);
        if (!bo || !owner_can_reference_bo_locked(*bo, job.owner, true) || !bo->use.pin()) {
            valid = false;
            break;
        }
        job.private_memory &= bo->kind == kBoKindAlloc && bo->owner == job.owner;
        pinned[held] = bo;
        if (written && held < listed && written[held] && !bo->kvaddr) valid = false;
    }
    if (!valid) {
        while (held) unpin_bo_locked(*pinned[--held]);
    }
    kpi_IOLockUnlock(g.lock);
    if (!valid) return V2Result::kRejected;

    /* The pins keep the buffers and their mappings. */
    for (uint32_t i = 0; written && i < listed; ++i) {
        const BoEntry &bo = *pinned[i];
        if (written[i] && (bo.cpu_mapped || !g.d4_opt_enabled))
            cpu_cache_clean_inv(bo.kvaddr, written[i] < bo.size_bytes ? written[i] : bo.size_bytes);
    }

    /* 2. enqueue */
    job.desktop = display::owns_dual_presentation(job.owner);
    kpi_IOLockLock(q.lock);
    const bool room = pectin_queue_room(q.count, q.clients, job.desktop);
    if (room) {
        if (!job.desktop) ++q.clients;
        job.seqno = ++q.submitted;
        __atomic_store_n(&q.submitted_atomic, job.seqno, __ATOMIC_RELEASE);
        copy_job(q.storage->ring[(q.head + q.count) % kQueueDepth], job);
        ++q.count;
        __atomic_store_n(&q.count_atomic, q.count, __ATOMIC_RELEASE);
        if (q.worker_sleeping) {
            kpi_IOLockWakeup(q.lock, &q.count, /*oneThread=*/true);
        }
    }
    kpi_IOLockUnlock(q.lock);
    if (!room) {
        kpi_IOLockLock(g.lock);
        unpin_locked(job);
        kpi_IOLockUnlock(g.lock);
        return V2Result::kQueueFull;
    }
    *seqno = job.seqno;
    return V2Result::kOk;
}

void snapshot_locked(QueueStatus &st, uint64_t seq) noexcept {
    st.submitted = q.submitted;
    st.completed = q.storage->history.completed;
    st.outcome = q.storage->history.result(seq);
    st.fault = q.storage->history.fault(q.last_failed);
    st.last_failed = q.last_failed;
    st.failed_jobs = q.failed_jobs;
    st.queued = q.count;
    st.paired = q.storage->paired;
}

}  // namespace

V2Result submit_cl_v2(const ClJobReqV2 &req, uintptr_t owner, uint64_t *seqno) noexcept {
    if (owner == kKernelOwner || !seqno) return V2Result::kBadArgs;
    QueuedJob job;
    clear_job(job);
    job.type = kJobCl;
    job.flags = req.flags;
    job.bo_count = req.bo_count;
    job.owner = owner;
    job.cl = req.cl;
    for (uint32_t i = 0; i < req.bo_count && i < kV2MaxJobBos; ++i) job.bo_handles[i] = req.bo_handles[i];
    return queue_job(job, seqno, (req.flags & PECTIN_JOB_SYNC_WRITTEN) ? req.sync_bytes : nullptr);
}

V2Result submit_csd_v2(const PectinQueuedCsd &req, uintptr_t owner, uint64_t *seqno) noexcept {
    if (owner == kKernelOwner || !seqno || !req.bo_count || req.bo_count > kV2MaxJobBos)
        return V2Result::kBadArgs;
    QueuedJob job{};
    job.type = kJobCsd;
    job.bo_count = req.bo_count;
    job.owner = owner;
    job.csd = req.csd;
    mem_copy(job.bo_handles, req.bo_handles, job.bo_count * sizeof(uint32_t));
    return queue_job(job, seqno);
}

V2Result submit_tfu_v2(const TfuJobReqV2 &req, uintptr_t owner, uint64_t *seqno) noexcept {
    if (owner == kKernelOwner || !seqno) return V2Result::kBadArgs;
    QueuedJob job;
    clear_job(job);
    job.type = kJobTfu;
    job.flags = req.flags;
    job.bo_count = req.bo_count;
    job.owner = owner;
    job.tfu = req.tfu;
    for (uint32_t i = 0; i < req.bo_count && i < kV2MaxJobBos; ++i) job.bo_handles[i] = req.bo_handles[i];
    return queue_job(job, seqno);
}

void query_queue(QueueStatus &st) noexcept {
    mem_zero(&st, sizeof(st));
    if (!q.worker_started) return;
    kpi_IOLockLock(q.lock);
    snapshot_locked(st, 0);
    kpi_IOLockUnlock(q.lock);
}

bool wait_seqno(uint64_t seqno, uint64_t timeout_us, QueueStatus &st, uintptr_t release_owner) noexcept {
    mem_zero(&st, sizeof(st));
    if (!q.worker_started) return false;
    if (timeout_us > 0u && g.wspin_us > 0u &&
        __atomic_load_n(&q.completed_atomic, __ATOMIC_ACQUIRE) < seqno &&
        seqno <= __atomic_load_n(&q.submitted_atomic, __ATOMIC_ACQUIRE)) {
        const uint64_t spin_limit = (timeout_us < g.wspin_us) ? timeout_us : g.wspin_us;
        const uint64_t spin_start = now_usec();
        while (__atomic_load_n(&q.completed_atomic, __ATOMIC_ACQUIRE) < seqno) {
            if ((now_usec() - spin_start) >= spin_limit) break;
            __asm__ volatile("yield" ::: "memory");
        }
    }
    uint64_t deadline = 0;
    bool have_deadline = false;
    kpi_IOLockLock(q.lock);
    for (;;) {
        snapshot_locked(st, seqno);
        if (st.completed >= seqno) {
            kpi_IOLockUnlock(q.lock);
            return true;
        }
        if (seqno > st.submitted || timeout_us == 0u) {
            kpi_IOLockUnlock(q.lock);
            return false;
        }
        if (!have_deadline) {
            const uint64_t capped_us = timeout_us > 3600000000ULL ? 3600000000ULL : timeout_us;
            uint64_t now = 0, delta = 0;
            kpi_clock_get_uptime(&now);
            kpi_nanoseconds_to_absolutetime(capped_us * 1000ULL, &delta);
            deadline = now + delta;
            have_deadline = true;
        }
        ++q.seqno_waiters;
        const int wr = kpi_IOLockSleepDeadline(q.lock, &q.storage->history.completed, deadline, kThreadUnint);
        --q.seqno_waiters;
        if (wr == kThreadTimedOut) {
            snapshot_locked(st, seqno);
            if (st.completed < seqno && release_owner) {
                // The worker dequeues and reserves the next job under this
                // same lock. A cancelled slot retains its pins but can never
                // execute or synchronize a buffer reused by the client.
                for (uint32_t i = 0; i < q.count; ++i) {
                    auto &pending = q.storage->ring[(q.head + i) % kQueueDepth];
                    if (pending.seqno != seqno) continue;
                    if (pending.owner == release_owner) pending.cancelled = true;
                    kpi_IOLockUnlock(q.lock);
                    return false;
                }
                // Already dispatched. The hardware watchdog owns recovery.
                // Keep the receipt live until the worker has released its pins.
                while (st.completed < seqno &&
                       (q.running_owner == release_owner || q.prefetched_owner == release_owner)) {
                    ++q.seqno_waiters;
                    kpi_IOLockSleep(q.lock, &q.storage->history.completed, kThreadUnint);
                    --q.seqno_waiters;
                    snapshot_locked(st, seqno);
                }
            }
            kpi_IOLockUnlock(q.lock);
            return st.completed >= seqno;
        }
    }
}

void quiesce_owner(uintptr_t owner) noexcept {
    if (!q.worker_started || owner == kKernelOwner) return;
    uint64_t now = 0, delta = 0;
    kpi_clock_get_uptime(&now);
    kpi_nanoseconds_to_absolutetime(3000000000ULL, &delta);
    const uint64_t deadline = now + delta;
    /* cancel queued jobs: the worker retires them without running (and unpins) */
    kpi_IOLockLock(q.lock);
    for (uint32_t k = 0; k < q.count; ++k) {
        QueuedJob &j = q.storage->ring[(q.head + k) % kQueueDepth];
        if (j.owner == owner) j.cancelled = true;
    }
    for (;;) {
        bool busy = (q.running_owner == owner) || (q.prefetched_owner == owner);
        for (uint32_t k = 0; !busy && k < q.count; ++k)
            busy = q.storage->ring[(q.head + k) % kQueueDepth].owner == owner;
        if (!busy) {
            kpi_IOLockUnlock(q.lock);
            return;
        }
        ++q.seqno_waiters;
        const int wr = kpi_IOLockSleepDeadline(q.lock, &q.storage->history.completed, deadline, kThreadUnint);
        --q.seqno_waiters;
        if (wr == kThreadTimedOut) {
            kpi_IOLockUnlock(q.lock);
            klog("[pectin:gpu] quiesce_owner %p: jobs still pending after 3 s\n",
                 reinterpret_cast<void *>(owner));
            return;
        }
    }
}

void query_perf_stats(PerfStats &out) noexcept {
    out.recoveries = __atomic_load_n(&g.recovery.completed, __ATOMIC_RELAXED);
    out.failed_resets = __atomic_load_n(&g.recovery.failed, __ATOMIC_RELAXED);
    out.cl_us = __atomic_load_n(&g.busy_cl_us, __ATOMIC_RELAXED);
    out.csd_us = __atomic_load_n(&g.busy_csd_us, __ATOMIC_RELAXED);
    out.tfu_us = __atomic_load_n(&g.busy_tfu_us, __ATOMIC_RELAXED);
    out.alloc_bytes = __atomic_load_n(&g.bo_alloc_bytes, __ATOMIC_RELAXED);
    out.address_bytes = uint64_t(__atomic_load_n(&g.pages.frontier, __ATOMIC_RELAXED) - BufferPages::base) << 12;
    out.address_holes = __atomic_load_n(&g.pages.used, __ATOMIC_RELAXED);
    out.address_lost_bytes = uint64_t(__atomic_load_n(&g.pages.lost, __ATOMIC_RELAXED)) << 12;
    out.deadline_extensions = __atomic_load_n(&g.irq.extensions, __ATOMIC_RELAXED);
    out.timeouts = __atomic_load_n(&g.faults[unsigned(JobFault::Timeout)], __ATOMIC_RELAXED);
    out.page_faults = __atomic_load_n(&g.faults[unsigned(JobFault::PageFault)], __ATOMIC_RELAXED);
    out.out_of_memory = __atomic_load_n(&g.faults[unsigned(JobFault::OutOfMemory)], __ATOMIC_RELAXED);
}

}  // namespace pectin::v3d

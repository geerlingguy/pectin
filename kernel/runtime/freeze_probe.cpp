/* Freeze probe: one thread sleeping 100 ms at a time.
 *
 * What it can show before the machine stops:
 *  - LATE: an IOSleep(100) that returned >= 1 s late, i.e. a timer wakeup that was not delivered
 *    on time (the thread itself did nothing else).
 *  - NOIRQ: on the CPU the thread runs on, the GIC CPU interface reports a pending interrupt
 *    (GICC_HPPIR != 1023) while the core sees no IRQ (ISR_EL1.I == 0) on three reads 2 us apart,
 *    taken with IRQs masked so the interrupt cannot simply have been taken in between. The line
 *    carries the registers that decide whether the GIC is withholding the interrupt (running
 *    priority, active priorities, active bits, mask) or claims to signal it.
 *  - TMR: this CPU's virtual timer has been firing (CNTV_CTL enable=1, imask=0, istatus=1) for
 *    more than 20 ms although the thread ran with IRQs unmasked until the sample.
 *  - HB: a summary every 60 s.
 * Once every kernel thread stops, this thread stops too; the last lines are the evidence.
 *
 * The probe is opt-in via pi5_hb=1, independent of console verbosity.
 *
 * GIC-400 on BCM2712: GICD 0x107fff9000, GICC 0x107fffa000 (same addresses as el2.c).
 * Register offsets from the ARM GICv2 architecture specification (IHI 0048B): GICC_CTLR 0x00,
 * PMR 0x04, RPR 0x14, HPPIR 0x18, APR0 0xD0; GICD_ISENABLER0 0x100, ISPENDR0 0x200,
 * ISACTIVER0 0x300. All of them are side-effect free to read. GICC_IAR is never read here.
 */

#include "freeze_probe.hpp"
#include "vma2_kpi.hpp"

namespace pectin::freeze_probe {

namespace {

inline constexpr uint64_t kGicdPhys = 0x107fff9000ULL;
inline constexpr uint64_t kGiccPhys = 0x107fffa000ULL;
inline constexpr uint32_t kSleepMs = 100u;
inline constexpr uint32_t kLateMs = 1000u;
inline constexpr uint32_t kTimerOverdueUs = 20000u;
inline constexpr uint32_t kMaxEventLogs = 40u; /* LATE + NOIRQ + TMR lines in total */
inline constexpr uint64_t kReportPeriodUs = 60000000ULL; /* HB summary, all builds */

MmioRegion g_gicd{};
MmioRegion g_gicc{};

struct Sample {
    uint32_t cpu;
    uint32_t hppir;
    uint32_t isr_i;
    uint32_t rpr;
    uint32_t apr0;
    uint32_t ctlr;
    uint32_t pmr;
    uint32_t active0;
    uint32_t pend0;
    uint32_t enable0;
    uint32_t cntv_ctl;
    uint32_t timer_overdue_us; /* 0 unless the timer is enabled, unmasked and past its deadline */
    bool pending_not_signalled;
};

inline uint64_t rd_isr() noexcept {
    uint64_t v = 0;
    __asm__ volatile("mrs %0, isr_el1" : "=r"(v));
    return v;
}

void sample_this_cpu(Sample &s) noexcept {
    uint64_t daif = 0;
    __asm__ volatile("mrs %0, daif" : "=r"(daif));
    __asm__ volatile("msr daifset, #3" ::: "memory"); /* IRQ + FIQ off: stay on this CPU */

    uint64_t mpidr = 0, ctl = 0, cval = 0, now = 0, freq = 0;
    __asm__ volatile("mrs %0, mpidr_el1" : "=r"(mpidr));
    /* At EL1 this reads VMPIDR_EL2, which el2.c sets to 0x80000000 | cpu_id. */
    s.cpu = static_cast<uint32_t>(mpidr & 0xffu);

    bool stuck = true;
    uint32_t hppir = 1023u;
    uint32_t isr_i = 0u;
    for (uint32_t i = 0; i < 3u; ++i) {
        hppir = g_gicc.rd32(0x018u) & 0x3ffu;
        isr_i = static_cast<uint32_t>((rd_isr() >> 7) & 1u);
        if (hppir == 1023u || isr_i != 0u) {
            stuck = false;
            break;
        }
        udelay(2u);
    }
    s.hppir = hppir;
    s.isr_i = isr_i;
    s.pending_not_signalled = stuck;
    s.rpr = g_gicc.rd32(0x014u);
    s.apr0 = g_gicc.rd32(0x0d0u);
    s.ctlr = g_gicc.rd32(0x000u);
    s.pmr = g_gicc.rd32(0x004u);
    s.active0 = g_gicd.rd32(0x300u);
    s.pend0 = g_gicd.rd32(0x200u);
    s.enable0 = g_gicd.rd32(0x100u);

    __asm__ volatile("mrs %0, cntv_ctl_el0" : "=r"(ctl));
    __asm__ volatile("mrs %0, cntv_cval_el0" : "=r"(cval));
    __asm__ volatile("isb\nmrs %0, cntvct_el0" : "=r"(now));
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(freq));
    if (freq == 0u) freq = 54000000ULL;
    s.cntv_ctl = static_cast<uint32_t>(ctl & 7u);
    s.timer_overdue_us = 0u;
    if ((ctl & 3u) == 1u && now > cval) {
        const uint64_t us = ((now - cval) * 1000000ULL) / freq;
        s.timer_overdue_us = (us > 0xffffffffULL) ? 0xffffffffu : static_cast<uint32_t>(us);
    }

    __asm__ volatile("msr daif, %0" :: "r"(daif) : "memory");
}

void log_event(const char *what, uint32_t n, uint32_t up_s, uint32_t detail, const Sample &s) noexcept {
    klog("[pectin:heartbeat] %s #%u up=%us v=%u cpu=%u hppir=%u isr=%u rpr=%x apr=%x act=%x pend=%x en=%x "
         "ctlr=%x pmr=%x cntv=%x ovd=%uus\n",
         what, n, up_s, detail, s.cpu, s.hppir, s.isr_i, s.rpr, s.apr0, s.active0, s.pend0, s.enable0,
         s.ctlr, s.pmr, s.cntv_ctl, s.timer_overdue_us);
}

void probe_thread(void *) {
    uint32_t loops = 0u, late = 0u, noirq = 0u, tmr = 0u, events = 0u;
    uint32_t win_late_max_ms = 0u, win_ovd_max_us = 0u;
    uint64_t last_report_us = now_usec();
    for (;;) {
        const uint64_t t0 = now_usec();
        kpi_IOSleep(kSleepMs);
        const uint64_t t1 = now_usec();
        const uint64_t slept_ms64 = (t1 - t0) / 1000ULL;
        const uint32_t slept_ms = (slept_ms64 > 0xffffffffULL) ? 0xffffffffu : static_cast<uint32_t>(slept_ms64);
        const uint32_t late_ms = (slept_ms > kSleepMs) ? (slept_ms - kSleepMs) : 0u;
        const uint32_t up_s = static_cast<uint32_t>(t1 / 1000000ULL);
        ++loops;

        Sample s{};
        sample_this_cpu(s);

        if (late_ms > win_late_max_ms) win_late_max_ms = late_ms;
        if (s.timer_overdue_us > win_ovd_max_us) win_ovd_max_us = s.timer_overdue_us;

        if (late_ms >= kLateMs) {
            ++late;
            if (events < kMaxEventLogs) {
                ++events;
                log_event("LATE", late, up_s, slept_ms, s);
            }
        }
        if (s.pending_not_signalled) {
            ++noirq;
            if (events < kMaxEventLogs) {
                ++events;
                log_event("NOIRQ", noirq, up_s, s.hppir, s);
            }
        }
        if (s.timer_overdue_us >= kTimerOverdueUs) {
            ++tmr;
            if (events < kMaxEventLogs) {
                ++events;
                log_event("TMR", tmr, up_s, s.timer_overdue_us / 1000u, s);
            }
        }

        if ((t1 - last_report_us) >= kReportPeriodUs) {
            last_report_us = t1;
            klog("[pectin:heartbeat] HB up=%us n=%u late=%u noirq=%u tmr=%u win_late=%ums win_ovd=%uus cpu=%u "
                 "hppir=%u isr=%u rpr=%x act=%x pend=%x cntv=%x\n",
                 up_s, loops, late, noirq, tmr, win_late_max_ms, win_ovd_max_us, s.cpu, s.hppir, s.isr_i,
                 s.rpr, s.active0, s.pend0, s.cntv_ctl);
            win_late_max_ms = 0u;
            win_ovd_max_us = 0u;
        }
    }
}

}  // namespace

bool start() noexcept {
    uint32_t mode = 0;
    kpi_PE_parse_boot_argn("pi5_hb", &mode, sizeof(mode));
    if (mode == 0u) return false;
    if (!g_gicd.map(kGicdPhys, 0x400u) || !g_gicc.map(kGiccPhys, 0x100u)) {
        klog("[pectin:heartbeat] GIC map failed -> freeze probe not started\n");
        return false;
    }
    Sample s{};
    sample_this_cpu(s);
    log_event("START", 0u, static_cast<uint32_t>(now_usec() / 1000000ULL), 0u, s);
    if (!kpi_IOCreateThread(probe_thread, nullptr)) {
        klog("[pectin:heartbeat] thread create failed\n");
        return false;
    }
    return true;
}

}  // namespace pectin::freeze_probe

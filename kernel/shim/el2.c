// Exception handling, interrupt routing and CPU services for the 26B131 guest.
// Adapted from the credited port. The GIC-400 signals IRQs to EL1 directly.
#include "power.h"
#include "sampling.h"
#include "sleep.h"
#include <stdint.h>
#include "frame.h"

#ifdef TARGET_PI5
#define UART_BASE 0x1c00030000ULL
#define UART10_BASE 0x107d001000ULL
#ifndef GICD_BASE // tests/cpu/sleep.c runs this file on QEMU's virt machine
#define GICD_BASE 0x107fff9000ULL
#define GICC_BASE 0x107fffa000ULL
#define POWER_BASE 0x107d200000ULL
#define CORE_AFFINITY_SHIFT 8 // BCM2712 numbers cores in Aff1
#endif
#else
#define UART_BASE 0x09000000ULL
#endif

#define KERNEL_ENTRY_PA (0x43004000ULL + (0x09ed0480ULL - 0x07004000ULL))
#define BOOT_ARGS_PA    0x48280000ULL
#define MAX_CPUS        4

#define HCR_FMO   (1ULL << 3)
#define HCR_IMO   (1ULL << 4)
#define HCR_TID1  (1ULL << 16)
#define HCR_TSC   (1ULL << 19)
#define HCR_TIDCP (1ULL << 20)
#define HCR_RW    (1ULL << 31)

/* ESR_EL2.ISS without Rt and the direction, for a trapped MRS or MSR */
#define SYSREG_ISS(op0, op1, crn, crm, op2) ((op0) << 20 | (op2) << 17 | (op1) << 14 | (crn) << 10 | (crm) << 1)
#define SYS_AIDR_EL1   SYSREG_ISS(3u, 1u, 0u, 0u, 7u)
#define SYS_REVIDR_EL1 SYSREG_ISS(3u, 0u, 0u, 0u, 6u)

#define PECTIN_HVC_EL0_UNHANDLED   0x77770001ULL
#define PECTIN_HVC_EL0_TIER1       0x77770002ULL
#define PECTIN_HVC_BREADCRUMB      0x77770003ULL
#define PECTIN_HVC_SPI_ROUTE       0x77770008ULL
#define PECTIN_HVC_WAKE_SOURCE     0x77770009ULL
#define PECTIN_HVC_WAKE_TAKE       0x7777000aULL
#define PECTIN_HVC_WAKE_EARLY      0x7777000bULL
#define PECTIN_HVC_CLASS_COUNTS    0x7777000cULL

/* UART writes are synchronous while the trapped CPU waits. Stage 1 only
 * requests the full console for a working transmitter without quiet. */
static uint32_t verbose_uart;

static volatile uint64_t g_cpu_entry[MAX_CPUS];
static volatile uint64_t g_cpu_ctx[MAX_CPUS];

#ifdef TARGET_PI5
#define GIC_PRIO_WORD   0xa0a0a0a0u
#define SPI_LIMIT       512u
#define BOOT_CMDLINE_PA (0x48280000ULL + 0x6cULL)
static volatile uint32_t g_online[MAX_CPUS];
static volatile uint32_t g_gic_if[MAX_CPUS];      /* own GIC CPU interface bit (banked ITARGETSR0) */
static LineSet g_wake_sources;                    /* shared interrupts that end a sleep */
static uint32_t g_woken_by;                       /* the one that ended the last sleep, until taken */
static volatile uint32_t g_early_wake;            /* one that came while macOS fell asleep, or 0 */

static inline uint64_t read_cntpct(void);
static inline uint64_t read_cntfrq(void);
static uintptr_t console_base;
static uint32_t console_stopped;

/* Stage 1 owns setup. Stop on a stuck FIFO without switching ports. */
static inline void pl011_putc(uintptr_t base, uint32_t *stopped, char c) {
    if (__atomic_load_n(stopped, __ATOMIC_RELAXED)) return;
    volatile uint32_t *fr = (volatile uint32_t *)(base + 0x18);
    if (*fr & (1u << 5)) {
        const uint64_t start = read_cntpct(), budget = read_cntfrq() >> 5;
        while (*fr & (1u << 5)) {
            if (read_cntpct() - start >= budget) {
                __atomic_store_n(stopped, 1u, __ATOMIC_RELAXED);
                return;
            }
        }
    }
    *(volatile uint32_t *)base = (unsigned char)c;
}
#endif

static inline void uart_putc(char c) {
#ifdef TARGET_PI5
    if (console_base) pl011_putc(console_base, &console_stopped, c);
#else
    volatile uint32_t *dr = (volatile uint32_t *)(UART_BASE + 0x00);
    volatile uint32_t *fr = (volatile uint32_t *)(UART_BASE + 0x18);
    while (*fr & (1u << 5)) {}
    *dr = (uint32_t)(unsigned char)c;
#endif
}

static void uart_puts(const char *s) {
    while (*s) {
        if (*s == '\n') uart_putc('\r');
        uart_putc(*s++);
    }
}

static void uart_hex(uint64_t v) {
    static const char h[] = "0123456789abcdef";
    uart_puts("0x");
    for (int i = 60; i >= 0; i -= 4) uart_putc(h[(v >> i) & 0xf]);
}

static inline uint64_t el2_current_cpu(void) {
    uint64_t vmpidr = 0;
    __asm__ volatile("mrs %0, vmpidr_el2" : "=r"(vmpidr));
    uint64_t cpu = vmpidr & 0xffULL;
    return (cpu < MAX_CPUS) ? cpu : 0ULL;
}

static int report(enum diagnostic kind) {
    static uint16_t counts[MAX_CPUS][DiagnosticCount];
    return should_report(&counts[el2_current_cpu()][kind]);
}

#ifdef TARGET_PI5
static inline uint64_t read_cntpct(void) {
    uint64_t v = 0;
    __asm__ volatile("isb\nmrs %0, cntpct_el0" : "=r"(v));
    return v;
}

static inline uint64_t read_cntfrq(void) {
    uint64_t v = 0;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v));
    return v;
}

/* EL2 event stream period of at most ~11 us (2^(EVNTI+1) counter ticks, EVNTI=7 at 24 MHz). */
static uint64_t el2_evnti(uint64_t freq) {
    const uint64_t want = freq / 90000ULL;
    uint64_t n = 0ULL;
    while (n < 15ULL && (1ULL << (n + 2ULL)) <= want) ++n;
    return n;
}

/* Stage 1 has cleaned the relocated, immutable EL2 code to PoC. Each PE,
 * including a PSCI secondary, discards local instruction lines before
 * enabling instruction caching. Preserve all other SCTLR_EL2 fields. */
static void el2_enable_icache(void) {
    uint64_t before, after;
    __asm__ volatile("mrs %0, sctlr_el2" : "=r"(before));
    __asm__ volatile("dsb sy\nic iallu\ndsb sy\nisb\n"
                     "msr sctlr_el2, %1\nisb\nmrs %0, sctlr_el2"
                     : "=r"(after) : "r"(before | (1ULL << 12)) : "memory");
    uart_puts(" EL2.I=");
    uart_putc((before & (1ULL << 12)) ? '1' : '0');
    uart_putc('>');
    uart_putc((after & (1ULL << 12)) ? '1' : '0');
}

/* Lab observer. Classify only the exception kind and, for HVC, the public
 * function ID. Do not retain arguments, address or task identity. CPU
 * service classes follow XNU osfmk/arm64/hv_hvc.h. The returned bit
 * selects one duration sample per 64 calls in class 5 on this CPU.
 * Counting runs for 60 minutes from the first PECTIN_HVC_CLASS_COUNTS call. */
typedef struct {
    uint32_t entries, helper5, helper4, other_cpu, sysreg, shim;
    uint64_t ticks;
} EntryClass;
static volatile EntryClass entry_class[MAX_CPUS];
static volatile uint64_t class_until;

static uint32_t entry_sample(uint64_t cpu, uint64_t begin, uint64_t esr, const TrapFrame *tf) {
    if (begin >= class_until) return 0;
    const uint32_t ec = (uint32_t)(esr >> 26) & 0x3fu;
    volatile EntryClass *s = &entry_class[cpu];
    ++s->entries;
    if (ec != 0x16u && ec != 0x18u) return 0;
    if (ec == 0x18u) {
        ++s->sysreg;
        return 0;
    }
    const uint64_t fid = tf->x[0];
    if (fid == 0xc1000005ULL) return (++s->helper5 & 63u) == 0;
    if (fid == 0xc1000004ULL) ++s->helper4;
    else if ((fid >> 16) == 0xc100u) ++s->other_cpu;
    else if (fid == PECTIN_HVC_EL0_TIER1 || fid == PECTIN_HVC_EL0_UNHANDLED ||
             fid == PECTIN_HVC_BREADCRUMB) ++s->shim;
    return 0;
}

static void class_counts(TrapFrame *tf) {
    const uint64_t freq = read_cntfrq();
    if (!class_until) class_until = read_cntpct() + freq * 3600ULL;
    for (unsigned i = 0; i < MAX_CPUS; ++i) {
        const volatile EntryClass *s = &entry_class[i];
        const uint32_t sampled_us = (uint32_t)(s->ticks * 1000000ULL /
                                               (freq ? freq : 54000000ULL));
        const uint32_t values[] = {
            s->entries, s->helper5, s->helper4, s->other_cpu, s->sysreg, s->shim, sampled_us
        };
        for (unsigned j = 0; j < 7u; ++j) {
            const unsigned k = 7u * i + j;
            if (k & 1u) tf->x[k / 2u] |= (uint64_t)values[j] << 32;
            else tf->x[k / 2u] = values[j];
        }
    }
}

/* Where the text behind it starts, or 0 */
static uint32_t el2_cmdline_has(const char *needle) {
    const volatile char *p = (const volatile char *)BOOT_CMDLINE_PA;
    for (uint32_t i = 0; i < 1024u && p[i] != 0; ++i) {
        uint32_t j = 0;
        while (needle[j] != 0 && (i + j) < 1024u && p[i + j] == needle[j]) ++j;
        if (needle[j] == 0) return i + j;
    }
    return 0;
}
#endif /* TARGET_PI5 */

static void el2_setup_cpu(uint64_t cpu_id) {
    uint64_t midr = 0;
    __asm__ volatile("mrs %0, midr_el1" : "=r"(midr));
#ifdef TARGET_PI5
    /* Configure GIC-400 NS Group-1 distributor & CPU interface with Linux-equivalent
     * priorities (0xa0, PMR=0xf0, BPR=0, GICC_CTLR=1, GICD_CTLR=EnableGrp1). */
    volatile uint32_t *gicd = (volatile uint32_t *)GICD_BASE;
    volatile uint32_t *gicc = (volatile uint32_t *)GICC_BASE;
    gicd[0x000 / 4] = 3u;
    gicd[0x080 / 4] = 0xffffffffu;
    for (uint32_t i = 0; i < 8u; ++i) gicd[(0x400 / 4) + i] = GIC_PRIO_WORD;
    if (cpu_id == 0ULL) {
        for (uint32_t i = 8u; i < 80u; ++i) gicd[(0x400 / 4) + i] = GIC_PRIO_WORD;
    }
    gicd[0x100 / 4] = 0x0800ffffu;
    gicc[0x008 / 4] = 0u;
    gicc[0x004 / 4] = 0xf0u;
    __asm__ volatile("dsb sy\nisb" ::: "memory");
    if ((gicc[0x004 / 4] & 0xffu) < 0xf0u) {
        gicc[0x004 / 4] = 0xffu;
        __asm__ volatile("dsb sy\nisb" ::: "memory");
    }
    gicc[0x000 / 4] = (gicc[0x000 / 4] & 0x60u) | 1u;
    __asm__ volatile("dsb sy\nisb" ::: "memory");
#endif
    __asm__ volatile("msr hcr_el2, %0\nisb" :: "r"(HCR_RW | HCR_TIDCP | HCR_TSC | HCR_TID1));
#ifdef TARGET_PI5
    if (cpu_id < MAX_CPUS) {
        g_gic_if[cpu_id] = gicd[0x800 / 4] & 0xffu;
        __asm__ volatile("dmb ish" ::: "memory");
        g_online[cpu_id] = 1u;
    }
    /* EL1PCEN|EL1PCTEN plus the EL2 WFE event stream (EVNTEN|EVNTI).
     * The event stream wakes early-boot IRQ-masked WFE loops (before XNU sets
     * CNTKCTL_EL1) without waking WFI idle cores. */
    const uint64_t freq = read_cntfrq();
    __asm__ volatile("msr cnthctl_el2, %0"
                     :: "r"(3ULL | (1ULL << 2) | (el2_evnti(freq ? freq : 54000000ULL) << 4)));
#else
    __asm__ volatile("msr cnthctl_el2, %0" :: "r"(3ULL));
#endif
    __asm__ volatile("msr cntvoff_el2, %0" :: "r"(0ULL));
    __asm__ volatile("msr cptr_el2, %0" :: "r"(0x33ffULL));
    __asm__ volatile("msr vpidr_el2, %0" :: "r"(midr));
    __asm__ volatile("msr vmpidr_el2, %0" :: "r"(0x80000000ULL | cpu_id));
    uint64_t pfr0 = 0;
    __asm__ volatile("mrs %0, id_aa64pfr0_el1" : "=r"(pfr0));
    if (((pfr0 >> 24) & 0xfULL) != 0ULL) {
        /* GICv3 system register interface present */
        __asm__ volatile("msr S3_4_C12_C9_5, %0" :: "r"(0xfULL)); /* ICC_SRE_EL2 */
        __asm__ volatile("msr S3_4_C12_C11_0, %0" :: "r"(0ULL));  /* ICH_HCR_EL2 */
    }
    __asm__ volatile("msr sctlr_el1, %0" :: "r"(0x30d00800ULL));
    __asm__ volatile("msr cpacr_el1, %0" :: "r"(3ULL << 20));
    __asm__ volatile("isb");
}

#ifdef TARGET_PI5
/* Clean physical address range [pa, pa+len) from CPU0's PIPT L1/L2/L3 caches to PoC
 * so secondary Cortex-A76 cores starting with SCTLR_EL1.M=0 (non-cacheable) see
 * CPU0's ResetHandlerData, CpuDataEntries, cpu_data_t, const_boot_args, and cpu_ttep! */
static void el2_clean_poc_range(uint64_t pa, uint64_t len) {
    uint64_t p = pa & ~63ULL;
    uint64_t end = pa + len;
    while (p < end) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
        p += 64ULL;
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static void el2_flush_xnu_smp_handoff(void) {
    const uint64_t reset_data_pa = 0x43890000ULL;
    const uint64_t boot_args_pa  = 0x438a4c40ULL;
    const uint64_t boot_pt_pa    = 0x438a8000ULL;
    const uint64_t cpu_ttep_pa   = 0x43930000ULL;

    el2_clean_poc_range(reset_data_pa, 0x100ULL);
    el2_clean_poc_range(boot_args_pa,  0x1000ULL);
    el2_clean_poc_range(boot_pt_pa,    0x20000ULL);
    el2_clean_poc_range(cpu_ttep_pa,   0x100ULL);

    uint64_t entries_pa = *(volatile uint64_t *)(reset_data_pa + 8ULL);
    if (entries_pa >= 0x40000000ULL && entries_pa < 0x400000000ULL) {
        el2_clean_poc_range(entries_pa, 0x200ULL);
        for (uint32_t i = 0; i < 32u; ++i) {
            uint64_t cd_pa = *(volatile uint64_t *)(entries_pa + (uint64_t)i * 16ULL);
            if (cd_pa >= 0x40000000ULL && cd_pa < 0x400000000ULL) {
                el2_clean_poc_range(cd_pa, 0x1000ULL);
            }
        }
    }
}
#endif

extern void el2_secondary_trampoline(void);

static inline uint64_t psci_smc4(uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3) {
    register uint64_t x0 __asm__("x0") = a0;
    register uint64_t x1 __asm__("x1") = a1;
    register uint64_t x2 __asm__("x2") = a2;
    register uint64_t x3 __asm__("x3") = a3;
    __asm__ volatile("smc #0" : "+r"(x0) : "r"(x1), "r"(x2), "r"(x3) : "memory");
    return x0;
}

static void el2_handle_sync_body(TrapFrame *tf, uint64_t esr);

void el2_handle_sync(TrapFrame *tf) {
#ifdef TARGET_PI5
    const uint64_t cpu = el2_current_cpu();
    const uint64_t begin = read_cntpct();
#endif
    uint64_t esr;
    __asm__ volatile("mrs %0, esr_el2" : "=r"(esr));
#ifdef TARGET_PI5
    const uint32_t sample = entry_sample(cpu, begin, esr, tf);
    el2_handle_sync_body(tf, esr);
    if (sample) {
        const uint64_t end = read_cntpct();
        entry_class[cpu].ticks += end - begin;
    }
#else
    el2_handle_sync_body(tf, esr);
#endif
}

#ifdef TARGET_PI5
/* A core has told XNU that it is off shortly before it calls CPU_OFF. */
static int wait_until_parked(unsigned cpu) {
    const uint64_t begin = read_cntpct(), budget = read_cntfrq() / 10u;
    while (g_online[cpu])
        if (read_cntpct() - begin > budget) return 0;
    return 1;
}

/* Return from this exception as from a reset: EL1h, all interrupts masked, MMU
 * off. The caller stores the result, the context argument, in x0. */
static uint64_t restart_at(TrapFrame *frame, uint64_t cpu, uint64_t entry, uint64_t context) {
    el2_setup_cpu(cpu);
    for (unsigned i = 0; i < 31u; ++i) frame->x[i] = 0;
    frame->elr = entry;
    frame->spsr = 0xfu << 6 | 5u;
    return context;
}

/* How much a core runs while it should rest. The cycle counter stops in WFE. */
typedef struct { uint64_t control, enabled, filter, cycles, ticks; } Rest;

static uint64_t cycle_count(void) {
    uint64_t v;
    __asm__ volatile("isb\nmrs %0, pmccntr_el0" : "=r"(v));
    return v;
}

static Rest rest_begin(void) {
    Rest r;
    __asm__ volatile("mrs %0, pmcr_el0\nmrs %1, pmcntenset_el0\nmrs %2, pmccfiltr_el0"
                     : "=r"(r.control), "=r"(r.enabled), "=r"(r.filter));
    __asm__ volatile("msr pmccfiltr_el0, %0\nmsr pmcntenset_el0, %1\nmsr pmcr_el0, %2\nisb"
                     :: "r"(1ULL << 27), "r"(1ULL << 31), "r"((r.control & ~0x28ULL) | 0x41ULL));
    r.cycles = cycle_count();
    r.ticks = read_cntpct();
    return r;
}

/* Prints the time in ms, the cycles and the core's clock in MHz, measured over 100 us. */
static void rest_end(const Rest *r, const char *what, uint64_t n) {
    const uint64_t cycles = cycle_count() - r->cycles, freq = read_cntfrq();
    const uint64_t ms = (read_cntpct() - r->ticks) * 1000u / freq;
    const uint64_t from = cycle_count(), begin = read_cntpct();
    while (read_cntpct() - begin < freq / 10000u) {}
    const uint64_t mhz = (cycle_count() - from) / 100u;
    if (!(r->enabled & 1ULL << 31)) __asm__ volatile("msr pmcntenclr_el0, %0" :: "r"(1ULL << 31));
    __asm__ volatile("msr pmccfiltr_el0, %0\nmsr pmcr_el0, %1\nisb" :: "r"(r->filter), "r"(r->control & ~6ULL));
    uart_puts("[EL2 sleep] "); uart_puts(what); uart_hex(n);
    uart_puts(" ms="); uart_hex(ms); uart_puts(" cycles="); uart_hex(cycles);
    uart_puts(" mhz="); uart_hex(mhz); uart_puts("\n");
}

/* CPU_OFF. The core waits here for the next CPU_ON instead of losing power, so
 * its caches stay coherent and firmware still counts it as on. */
static uint64_t park(TrapFrame *frame) {
    const uint64_t cpu = el2_current_cpu();
    if (cpu == 0) return PSCI_DENIED;
    volatile uint32_t *gicd = (volatile uint32_t *)GICD_BASE;
    volatile uint32_t *gicc = (volatile uint32_t *)GICC_BASE;
    gicc[0] &= ~1u;
    drop_software_interrupts(gicd);
    /* Without event streams, only the SEV of wake_secondary ends the WFE. */
    __asm__ volatile("msr cnthctl_el2, %0\nmsr cntkctl_el1, xzr\ndsb sy\nisb" :: "r"(3ULL) : "memory");
    g_cpu_entry[cpu] = 0;
    __asm__ volatile("dmb ish" ::: "memory");
    g_online[cpu] = 0;
    __asm__ volatile("dsb sy" ::: "memory");
    while (g_cpu_entry[cpu] == 0) __asm__ volatile("wfe" ::: "memory");
    __asm__ volatile("dmb ish" ::: "memory");
    return restart_at(frame, cpu, g_cpu_entry[cpu], g_cpu_ctx[cpu]);
}

/* Read at boot, while the arguments are still there: pectin_max_sleep=SECONDS, for tests with nobody at the board. 0: no limit */
static uint64_t g_longest_sleep;                  /* in ticks of the counter */

static uint64_t longest_sleep(void) {
    const uint32_t at = el2_cmdline_has(" pectin_max_sleep=");
    uint64_t seconds = 0;
    if (!at) return 0;
    for (const volatile char *p = (const volatile char *)BOOT_CMDLINE_PA + at; *p >= '0' && *p <= '9' && seconds < 100000; ++p)
        seconds = seconds * 10 + (uint64_t)(*p - '0');
    return seconds * read_cntfrq();
}

/* SYSTEM_SUSPEND. The board keeps its power and memory. This core idles until a
 * wake source interrupts, which the kernel then takes like any other interrupt.
 * Without a wake source nothing could end the sleep, so it ends at once. */
static uint64_t suspend(TrapFrame *frame) {
    const uint64_t cpu = el2_current_cpu();
    const uint64_t entry = frame->x[1], context = frame->x[2];
    if (cpu != 0) return PSCI_DENIED;
    for (unsigned i = 1; i < MAX_CPUS; ++i)
        if (!wait_until_parked(i)) return PSCI_DENIED;

    volatile uint32_t *gicd = (volatile uint32_t *)GICD_BASE;
    volatile uint32_t *power = (volatile uint32_t *)POWER_BASE;
    LineSet enabled;
    uart_puts("[EL2 sleep] suspend\n");
    el2_flush_xnu_smp_handoff();
    quiet_interrupts(gicd, g_wake_sources, enabled);
    /* Interrupts go to EL2, where PSTATE masks them, so they stay pending for the kernel. */
    __asm__ volatile("msr hcr_el2, %0\nisb" :: "r"(HCR_RW | HCR_IMO | HCR_FMO));
    unsigned line = g_early_wake;
    g_early_wake = 0;
    const uint32_t watchdog = pause_watchdog(power);
    /* The timer's event stream ends each WFE after about a millisecond. WFI would need the
     * CPU interface of the interrupt controller to let the wake source through.
     * macOS leaves a far faster stream of its own on, which kept this core running all the time. */
    uint64_t stream;
    __asm__ volatile("mrs %0, cntkctl_el1" : "=r"(stream));
    __asm__ volatile("msr cntkctl_el1, xzr\nmsr cnthctl_el2, %0\nisb" :: "r"(3ULL | 1ULL << 2 | 15ULL << 4));
    const Rest rest = rest_begin();
    uint64_t looks = 0;
    const uint64_t begin = read_cntpct(), limit = g_longest_sleep;
    while (!line && has_lines(g_wake_sources) && !(line = wake_line(gicd, g_wake_sources)) &&
           (!limit || read_cntpct() - begin < limit) && ++looks)
        __asm__ volatile("dsb sy\nwfe" ::: "memory");
    resume_watchdog(power, watchdog);
    rest_end(&rest, "core 0, looks ", looks);
    __asm__ volatile("msr cntkctl_el1, %0" :: "r"(stream));
    restore_interrupts(gicd, enabled);
    g_woken_by = line;
    uart_puts("[EL2 sleep] woken by interrupt "); uart_hex(line); uart_puts("\n");
    return restart_at(frame, cpu, entry, context);
}
#endif

static uint64_t wake_secondary(unsigned cpu, uint64_t start, uint64_t context) {
#ifdef TARGET_PI5
    if (!wait_until_parked(cpu)) return PSCI_ALREADY_ON;
#endif
    // Entry is the release flag for both the parked and firmware-started path.
    g_cpu_ctx[cpu] = context;
    __asm__ volatile("dmb ishst" ::: "memory");
    g_cpu_entry[cpu] = start;
    __asm__ volatile("dsb ishst\ndc civac, %0\ndc civac, %1\ndsb sy"
                     :: "r"(&g_cpu_ctx[cpu]), "r"(&g_cpu_entry[cpu]) : "memory");
    uint64_t affinity = cpu;
#ifdef TARGET_PI5
    el2_flush_xnu_smp_handoff();
    affinity <<= CORE_AFFINITY_SHIFT;
#endif
    uint64_t status = psci_smc4(CPU_ON64, affinity,
                                (uintptr_t)el2_secondary_trampoline, cpu);
    __asm__ volatile("sev" ::: "memory");
    if (status) {
        uart_puts("[EL2 wake] cpu="); uart_hex(cpu);
        uart_puts(" status="); uart_hex(status); uart_puts("\n");
    }
    return wake_result(status);
}

static uint64_t handle_power_call(TrapFrame *frame) {
    struct power_call call = power_request(frame->x[0], frame->x[1], MAX_CPUS);
    switch (call.action) {
    case Wake: return wake_secondary(call.value, frame->x[2], frame->x[3]);
    case PowerDown: return psci_smc4(call.value, 0, 0, 0);
#ifdef TARGET_PI5
    case Park: return park(frame);
    case Suspend: return suspend(frame);
#else
    case Park:
    case Suspend: break;
#endif
    case Unknown:
        if (report(Service)) {
            uart_puts("[EL2 unknown service] "); uart_hex(frame->x[0]);
            uart_puts(" at "); uart_hex(frame->elr); uart_puts("\n");
        }
        break;
    case Reply: break;
    }
    return call.value;
}

static void el2_handle_sync_body(TrapFrame *tf, uint64_t esr) {
    uint64_t far = 0;
    __asm__ volatile("mrs %0, far_el2" : "=r"(far));
    uint32_t ec  = (uint32_t)((esr >> 26) & 0x3f);
    uint32_t iss = (uint32_t)(esr & 0x1ffffff);

    if (ec == 0x18u) {
        uint32_t is_read = iss & 1u;
        uint32_t rt      = (iss >> 5) & 31u;
        /* TID1 traps these two reads. The kernel only starts x86_64 programs (Rosetta 2) when
         * AIDR_EL1 has bits 9, 19, 20 and 23, which stand for features of Apple cores. The EL1
         * shim supplies what Rosetta needs of them. REVIDR_EL1 is passed through. */
        const uint32_t reg = iss & 0x3ffc1eu;
        if (is_read && (reg == SYS_AIDR_EL1 || reg == SYS_REVIDR_EL1)) {
            uint64_t value = 0x980200ULL;
            if (reg == SYS_REVIDR_EL1) __asm__ volatile("mrs %0, revidr_el1" : "=r"(value));
            if (rt < 31) tf->x[rt] = value;
            tf->elr += 4;
            return;
        }
        if (report(RegisterAccess)) {
            uart_puts("[EL2 SYSREG] ");
            uart_puts(is_read ? "MRS " : "MSR ");
            uart_hex(iss); uart_puts(" @ "); uart_hex(tf->elr); uart_puts("\n");
        }
        if (is_read && rt < 31) tf->x[rt] = 0;
        tf->elr += 4;
        return;
    }

    if (ec == 0x16u || ec == 0x17u) {
        uint64_t fid = tf->x[0];
        if (ec == 0x17u) tf->elr += 4; // a trapped SMC, unlike HVC, has not advanced
#ifdef TARGET_PI5
        if (ec == 0x16u && fid == PECTIN_HVC_CLASS_COUNTS) {
            class_counts(tf);
        } else if (fid == PECTIN_HVC_WAKE_SOURCE) {
            const uint32_t intid = (uint32_t)tf->x[1];
            const int valid = intid >= 32u && intid < SPI_LIMIT;
            if (valid) set_line(g_wake_sources, intid, tf->x[2] != 0);
            tf->x[0] = valid ? 0ULL : (uint64_t)-2LL;
        } else if (fid == PECTIN_HVC_WAKE_TAKE) {
            const int woke = g_woken_by && g_woken_by == (uint32_t)tf->x[1];
            if (woke) g_woken_by = 0;
            tf->x[0] = woke;
        } else if (fid == PECTIN_HVC_WAKE_EARLY) {
            g_early_wake = tf->x[2] ? (uint32_t)tf->x[1] : 0;
            tf->x[0] = 0;
        } else
#endif
        if (fid == PECTIN_HVC_SPI_ROUTE) {
#ifdef TARGET_PI5
            const uint32_t intid = (uint32_t)tf->x[1];
            const uint32_t en = (uint32_t)tf->x[2];
            if (intid >= 32u && intid < SPI_LIMIT) {
                if (en) {
                    /* Route this SPI to all online XNU CPUs (GIC-400 1-N model) so any
                     * idle core delivers it immediately without waiting for CPU0. */
                    uint32_t ifmask = 0u;
                    for (uint64_t t = 0; t < MAX_CPUS; ++t) {
                        if (g_online[t]) ifmask |= g_gic_if[t];
                    }
                    if (ifmask == 0u) ifmask = 0x01u;
                    volatile uint32_t *gicd = (volatile uint32_t *)GICD_BASE;
                    const uint32_t reg = (0x800u / 4u) + (intid >> 2);
                    const uint32_t shift = (intid & 3u) * 8u;
                    uint32_t cur = gicd[reg];
                    cur = (cur & ~(0xffu << shift)) | ((ifmask & 0xffu) << shift);
                    gicd[reg] = cur;
                    __asm__ volatile("dsb sy\nisb" ::: "memory");
                }
                tf->x[0] = 0ULL;
            } else {
                tf->x[0] = (uint64_t)-2LL;
            }
#else
            tf->x[0] = 0ULL;
#endif
        } else if (fid == PECTIN_HVC_BREADCRUMB) {
            uart_puts("[BREADCRUMB] id="); uart_hex(tf->x[1]);
            uart_puts(" a0="); uart_hex(tf->x[2]);
            uart_puts(" a1="); uart_hex(tf->x[3]); uart_puts("\n");
            tf->x[0] = 0ULL;
        } else if (fid == PECTIN_HVC_EL0_TIER1) {
            if (verbose_uart && report(Translation)) {
                uart_puts("[EL1-(e) TIER1] pc="); uart_hex(tf->x[1]);
                uart_puts(" insn="); uart_hex(tf->x[2]);
                uart_puts(" page_rewrites="); uart_hex(tf->x[3]); uart_puts("\n");
            }
            tf->x[0] = 0ULL;
        } else if (fid == PECTIN_HVC_EL0_UNHANDLED) {
            if (report(Unhandled)) {
                uart_puts("[EL1-(e) UNHANDLED EL0] pc="); uart_hex(tf->x[1]);
                uart_puts(" insn="); uart_hex(tf->x[2]);
                uart_puts(" pa="); uart_hex(tf->x[3]); uart_puts("\n");
            }
            tf->x[0] = 0ULL;
        } else if ((fid & 0xffff0000ULL) == 0xc1000000ULL) {
            tf->x[0] = 0ULL;
        } else {
            tf->x[0] = handle_power_call(tf);
        }
        return;
    }

    uart_puts("\n[EL2 UNEXPECTED SYNC] EC="); uart_hex(ec);
    uart_puts(" ESR="); uart_hex(esr);
    uart_puts(" ELR="); uart_hex(tf->elr);
    uart_puts(" FAR="); uart_hex(far); uart_puts("\n");
    for (;;) __asm__ volatile("wfe");
}

void el2_handle_unhandled(TrapFrame *tf) {
    uint64_t esr = 0, far = 0;
    __asm__ volatile("mrs %0, esr_el2" : "=r"(esr));
    __asm__ volatile("mrs %0, far_el2" : "=r"(far));
    uart_puts("\n[EL2 UNHANDLED] ESR="); uart_hex(esr);
    uart_puts(" ELR="); uart_hex(tf->elr);
    uart_puts(" FAR="); uart_hex(far); uart_puts("\n");
    for (;;) __asm__ volatile("wfe");
}

extern void enter_el1_kernel(uint64_t entry_pa, uint64_t x0_arg);

void el2_secondary_main(uint64_t cpu_id) {
    if (cpu_id >= MAX_CPUS) { for (;;) __asm__ volatile("wfe"); }
    while (g_cpu_entry[cpu_id] == 0) {
        __asm__ volatile("wfe" ::: "memory");
    }
    __asm__ volatile("dmb ish" ::: "memory");
    uint64_t entry = g_cpu_entry[cpu_id];
    uint64_t ctx   = g_cpu_ctx[cpu_id];
    el2_setup_cpu(cpu_id);
    uart_puts("[EL2 SMP] Secondary CPU online -> EL1 cpu="); uart_hex(cpu_id);
#ifdef TARGET_PI5
    el2_enable_icache();
#endif
    uart_puts("\n");
    enter_el1_kernel(entry, ctx);
}

void el2_main(uintptr_t port) {
#ifdef TARGET_PI5
    if (port == UART_BASE || port == UART10_BASE) console_base = port;
    verbose_uart = console_base && el2_cmdline_has(" serial=3");
    g_longest_sleep = longest_sleep();
#else
    (void)port;
#endif
    for (int i = 0; i < MAX_CPUS; ++i) {
        g_cpu_entry[i] = 0ULL;
        g_cpu_ctx[i]   = 0ULL;
    }

    uart_puts("\n============================================================\n");
    uart_puts("[pectin:el2] Cortex-A76 initialization\n");
    uart_puts("[pectin:el2] Target: Apple macOS 27.2.1 (26B131) vma2\n");

    uint64_t midr = 0, mmfr0 = 0, cntfrq = 0;
    __asm__ volatile("mrs %0, midr_el1" : "=r"(midr));
    __asm__ volatile("mrs %0, id_aa64mmfr0_el1" : "=r"(mmfr0));
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(cntfrq));
    uart_puts("[pectin:el2] MIDR="); uart_hex(midr);
    uart_puts(" MMFR0="); uart_hex(mmfr0);
    uart_puts(" CNTFRQ="); uart_hex(cntfrq); uart_puts("\n");

#ifdef TARGET_PI5
    uart_puts("[pectin:el2] uart="); uart_puts(verbose_uart ? "verbose" : "quiet"); uart_puts("\n");
#endif
    el2_setup_cpu(0);

    uart_puts("[pectin:el2] Entering macOS 27.2.1 (26B131) EL1 @ ");
    uart_hex(KERNEL_ENTRY_PA);
    uart_puts(" boot_args="); uart_hex(BOOT_ARGS_PA);
#ifdef TARGET_PI5
    uart_puts(" cpu=0");
    el2_enable_icache();
#endif
    uart_puts("\n");
    uart_puts("============================================================\n");

    enter_el1_kernel(KERNEL_ENTRY_PA, BOOT_ARGS_PA);
}

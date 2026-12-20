// Exception handling, interrupt relay and CPU services for the 26B131 guest.
// Adapted from the credited port. The Pi can temporarily enable stage 2
// for interrupt delivery and trapping writes to the GIC distributor.
#include "power.h"
#include "sampling.h"
#include <stdint.h>
#include "frame.h"

#ifdef TARGET_PI5
#define UART_BASE 0x1c00030000ULL
#define UART10_BASE 0x107d001000ULL
#define GICD_BASE 0x107fff9000ULL
#define GICC_BASE 0x107fffa000ULL
#else
#define UART_BASE 0x09000000ULL
#endif

#define KERNEL_ENTRY_PA (0x43004000ULL + (0x09ed0480ULL - 0x07004000ULL))
#define BOOT_ARGS_PA    0x48280000ULL
#define MAX_CPUS        4

#define HCR_IMO   (1ULL << 4)
#define HCR_VI    (1ULL << 7)
#define HCR_TWI   (1ULL << 13)
#define HCR_TWE   (1ULL << 14)
#define HCR_TSC   (1ULL << 19)
#define HCR_TIDCP (1ULL << 20)
#define HCR_RW    (1ULL << 31)

#define PECTIN_HVC_EL0_UNHANDLED   0x77770001ULL
#define PECTIN_HVC_EL0_TIER1       0x77770002ULL
#define PECTIN_HVC_BREADCRUMB      0x77770003ULL
#define PECTIN_HVC_TIMER_RELAY_ACK 0x77770007ULL
#define PECTIN_HVC_SPI_RELAY_SET   0x77770008ULL
#define PECTIN_HVC_LATENCY_COUNTS  0x77770009ULL
#define PECTIN_HVC_LATENCY_FAMILY  0x7777000aULL
#define PECTIN_HVC_CLASS_COUNTS    0x7777000cULL

/* UART writes are synchronous while the trapped CPU waits. Stage 1 only
 * requests the full console for a working transmitter without quiet. */
static uint32_t verbose_uart;

static volatile uint64_t g_cpu_entry[MAX_CPUS];
static volatile uint64_t g_cpu_ctx[MAX_CPUS];
static volatile uint64_t g_relay_hcr[MAX_CPUS];
static volatile uint32_t g_relay_active[MAX_CPUS];
static volatile uint64_t g_relay_pulses[MAX_CPUS];

#ifdef TARGET_PI5
/* fix3 (local, not upstream). Two independent switches, read from the XNU boot-args at EL2:
 *   pi5_prio=0  do not rewrite the GIC priorities (see el2_gic_prio)
 *   pi5_kick=0  no stage 2 and no cross-CPU kick (see el2_kick_scan); HCR_EL2.VM stays 0
 * Stage 2 is an identity map, one 4 KiB level-1 table of 1 GiB blocks per CPU (39-bit IPA). */
#define HCR_VM         (1ULL << 0)
#define S2_ENTRIES     512u
#define S2_KICK_GB     8u            /* entries 0..7 = all RAM of an 8 GB Pi 5 */
#define S2_BLOCK_ATTR  0x7fdULL      /* block, MemAttr Normal WB, S2AP RW, SH inner, AF */
#define VTCR_VALUE     0x80020059ULL /* T0SZ 25, SL0 1, 4K granule, PS 40 bit, walks non-cacheable */
#define GIC_PRIO_WORD  0xa0a0a0a0u
#define BOOT_CMDLINE_PA (0x48280000ULL + 0x6cULL)

static uint64_t g_s2_table[MAX_CPUS][S2_ENTRIES] __attribute__((aligned(4096)));
static volatile uint32_t g_kick_on;
static volatile uint32_t g_prio_on;
static volatile uint32_t g_online[MAX_CPUS];
static volatile uint64_t g_seen[MAX_CPUS];       /* CNTPCT of this CPU's last EL2 entry */
static volatile uint64_t g_kick_at[MAX_CPUS];    /* CNTPCT of the last kick sent to this CPU */
static volatile uint64_t g_kicks_sent[MAX_CPUS];
static volatile uint64_t g_kicks_taken[MAX_CPUS];
static volatile uint64_t g_ack_native[MAX_CPUS]; /* sleh_irq entries with no relay pulse active */
static volatile uint64_t g_ack_relay[MAX_CPUS];  /* sleh_irq entries caused by a relay pulse */
static volatile uint64_t g_irq_el2[MAX_CPUS];    /* physical IRQs taken at EL2 */
static volatile uint32_t g_prio_dumped[MAX_CPUS];
static volatile uint32_t g_prio_rb[MAX_CPUS];
static volatile uint64_t g_prio_applies[MAX_CPUS];

/* fix5 (local, not upstream): bounded EL2 entry.
 * fix3 only scanned for silent CPUs from the WFI/WFE trap, with a 25 ms threshold. Under desktop
 * load no core executes WFI/WFE for seconds, so nobody kicks, no timer interrupt is relayed, no
 * thread is preempted and the cores keep running EL0 code: boot13 t=580..614 shows CPU0 with
 * 21 WFx traps and 2 kicks in 34 s and its vtimer 33.9 s overdue. fix5:
 *   - every EL2 entry (WFx, kick fault, HVC, IRQ) scans on its way out, not only WFx;
 *   - an idle core in the WFI wait loop scans every 200 us;
 *   - stale threshold 5 ms instead of 25 ms; one TLBI for all CPUs kicked in one scan;
 *   - a CPU that is inside EL2 is not kicked (it is about to run the relay anyway);
 *   - pi5_wd=1 together with cpus=3: CPU3 never enters macOS, it stays in EL2 and scans every
 *     0.6 ms (EL2 event stream wakes its WFE, no interrupt needed). This is the only variant
 *     with a hard bound (about 5.6 ms) while every macOS core runs EL0 code without WFx.
 *   - boot-time probe of the physical IRQ line (pi5_nirqtest=0 disables it), see el2_nirq_probe.
 * New heartbeat fields: mg = longest EL1 stint (EL2 exit -> next EL2 entry) of this CPU since its
 * last heartbeat, ms; mga = same since boot; e = EL2 entries; pi = WFx traps that saw ISR_EL1.I=1
 * (physical nIRQ asserted); sil = ms since each CPU was last seen in EL2, CPU0/1/2/3. */
#define KICK_STALE_DIV  200ULL                  /* 5 ms */
#define WD_EVNTI        14ULL                   /* EL2 event stream: every 2^15 ticks, 0.61 ms */
#define WD_ENTRY_MAGIC  0x5744205744205744ULL   /* g_cpu_entry value that starts the watchdog */
#define WD_CPU          3ULL
static volatile uint32_t g_in_el2[MAX_CPUS];
static volatile uint64_t g_exit_at[MAX_CPUS];
static volatile uint64_t g_gap_max[MAX_CPUS];
static volatile uint64_t g_gap_max_all[MAX_CPUS];
static volatile uint64_t g_entries[MAX_CPUS];
static volatile uint64_t g_isr_seen[MAX_CPUS];
static volatile uint32_t g_wd_on;
static volatile uint32_t g_nirq_test;
static volatile uint64_t g_wd_loops;
static volatile uint64_t g_wd_sil_max[MAX_CPUS];

/* ipi-bound (local, not upstream): bounded IPI delivery to a core that runs EL0/EL1 code
 * without ever entering EL2. fix5 kicks such a core only after it has been silent for 5 ms, and
 * only if some other core happens to be in EL2 to run the scan; with every core busy and the
 * sender spinning (DebuggerXCallEnter, cpu_xcall) nobody scans and the IPI waits unbounded.
 * The sender's own SGI write is the one event that is always there, so make it enter EL2:
 * stage 2 maps the GICD page read-only (reads stay native, writes fault to EL2), EL2 performs
 * the store, and for GICD_SGIR it kicks the target cores at once (same stage-2 kick as fix5).
 * The target faults on its next RAM access and the existing relay pulses IMO|VI if its GIC
 * interface has the SGI pending and nIRQ is not asserted. A target that is inside EL2 is not
 * kicked: g_sgi_pend makes it run the relay check in el2_leave (store/dsb/load on both sides,
 * so either the sender sees g_in_el2 == 0 and kicks, or the target sees g_sgi_pend).
 * pi5_sgitrap=0 turns it off (needs the stage-2 kick, i.e. not with pi5_kick=0). */
#define S2_TABLE        0x3ULL
#define S2_PAGE_RW      0x7ffULL  /* page, MemAttr Normal WB, S2AP RW, SH inner, AF */
#define S2_PAGE_RO      0x77fULL  /* the same with S2AP RO: EL0/EL1 writes fault to EL2 */
#define GICD_PAGE       (GICD_BASE & ~0xfffULL)
#define GICD_S2_L1      ((GICD_BASE >> 30) & 0x1ffULL)   /* 0x41 */
#define GICD_S2_L2      ((GICD_BASE >> 21) & 0x1ffULL)   /* 0x1ff */
#define GICD_S2_L3      ((GICD_BASE >> 12) & 0x1ffULL)   /* 0x1f9 */
#define GICD_SGIR_OFF   0xf00ULL
static uint64_t g_s2_gic_l2[S2_ENTRIES] __attribute__((aligned(4096)));
static uint64_t g_s2_gic_l3[S2_ENTRIES] __attribute__((aligned(4096)));
static volatile uint32_t g_sgitrap_on;
static volatile uint32_t g_gic_if[MAX_CPUS];      /* own GIC CPU interface bit (banked ITARGETSR0) */
static volatile uint32_t g_sgi_pend[MAX_CPUS];    /* an SGI was sent to this CPU: relay-check it */
static volatile uint64_t g_gicd_traps[MAX_CPUS];  /* GICD writes emulated for this CPU */
static volatile uint64_t g_sgi_kicks[MAX_CPUS];   /* kicks sent by this CPU's SGI writes */
static volatile uint64_t g_sgi_relays[MAX_CPUS];  /* relay pulses from the g_sgi_pend check */
static volatile uint32_t g_gicd_bad_logs;

/* SPI relay for registered BCM2712 peripheral interrupts (e.g. V3D HUB/CORE0 INTIDs
 * 282/281). Physical nIRQ (ISR_EL1.I) is not reliably asserted by GIC-400 under stock Pi 5
 * firmware after early boot; any SPI enabled via PECTIN_HVC_SPI_RELAY_SET(intid, 1) is
 * targeted to all online XNU CPUs (1-N model in GICD_ITARGETSR) and relayed via IMO|VI
 * whenever GICC_HPPIR presents it while ISR_EL1.I == 0. When physical nIRQ fires natively
 * (ISR_EL1.I == 1), el2_gic_needs_relay() returns 0 and EL1 takes the IRQ directly. */
#define SPI_RELAY_WORDS 16u /* INTIDs 0..511 */
static volatile uint32_t g_spi_relay_mask[SPI_RELAY_WORDS];
static volatile uint32_t g_spi_relay_count;
static volatile uint64_t g_spi_relays[MAX_CPUS];
#endif

#ifdef TARGET_PI5
static inline uint64_t read_cntpct(void);
static inline uint64_t read_cntfrq(void);
static uintptr_t console_base;
static uint32_t console_stopped;

/* Stage 1 owns setup. Stop on a stuck FIFO without switching ports. */
static inline void pl011_putc(uintptr_t base, uint32_t *stopped, char c) {
    if (__atomic_load_n(stopped, __ATOMIC_RELAXED)) return;
    volatile uint32_t *fr = (volatile uint32_t *)(base + 0x18);
    if (*fr & (1u << 5)) {
        const uint64_t start = read_cntpct(), budget = read_cntfrq() >> 9;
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

static inline void el2_relay_clear(uint64_t cpu) {
    if (g_relay_active[cpu]) {
        g_relay_active[cpu] = 0u;
        __asm__ volatile("msr hcr_el2, %0\nisb" :: "r"(g_relay_hcr[cpu]) : "memory");
    }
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

static inline uint64_t read_cntv_ctl(void) {
    uint64_t v = 0;
    __asm__ volatile("mrs %0, cntv_ctl_el0" : "=r"(v));
    return v;
}

static inline uint64_t read_isr_el1(void) {
    uint64_t v = 0;
    __asm__ volatile("mrs %0, isr_el1" : "=r"(v));
    return v;
}

static inline int el2_spi_relay_enabled(uint32_t intid) {
    if (intid < 32u || intid >= (SPI_RELAY_WORDS * 32u)) return 0;
    return (g_spi_relay_mask[intid >> 5] & (1u << (intid & 31u))) != 0u;
}

/* Returns 1 when GIC-400 has a genuine pending PPI 27 (vtimer), SGI (0..15),
 * or registered peripheral SPI on this core while physical nIRQ (ISR_EL1.I) is not asserted. */
static inline int el2_gic_needs_relay(void) {
    if ((read_isr_el1() & 0x80ULL) != 0ULL) {
        return 0;
    }
    volatile uint32_t *gicc = (volatile uint32_t *)GICC_BASE;
    uint32_t hppir = gicc[0x018 / 4] & 0x3ffu;
    if (hppir == 27u) {
        return ((read_cntv_ctl() & 7ULL) == 5ULL) ? 1 : 0;
    }
    if (hppir < 16u) {
        return 1;
    }
    if (el2_spi_relay_enabled(hppir)) {
        return 1;
    }
    return 0;
}

static inline void el2_spi_relay_check(uint64_t cpu) {
    if (g_spi_relay_count == 0u || g_relay_active[cpu]) return;
    if ((read_isr_el1() & 0x80ULL) != 0ULL) return;
    volatile uint32_t *gicc = (volatile uint32_t *)GICC_BASE;
    const uint32_t hppir = gicc[0x018 / 4] & 0x3ffu;
    if (el2_spi_relay_enabled(hppir)) {
        g_relay_active[cpu] = 1u;
        g_relay_pulses[cpu]++;
        g_spi_relays[cpu]++;
        __asm__ volatile("msr hcr_el2, %0\nisb"
                         :: "r"(g_relay_hcr[cpu] | HCR_IMO | HCR_VI) : "memory");
    }
}

static volatile uint64_t g_wfx_traps[MAX_CPUS];

#ifdef TARGET_PI5
/* let an idle core really idle. XNU's machine_idle() runs "dsb sy; wfi"
 * with IRQs masked. HCR_EL2.TWI traps it here, and el2_handle_wfx() used to answer with a busy
 * poll ("yield" is a no-op hint on Cortex-A76) for up to 2 ms, return, and get the next WFI
 * trap at once: an idle core never stopped its clock. Each poll needs the CPU only to look at
 * ISR_EL1.I, GICC_HPPIR and CNTV_CTL, so between polls it now waits in WFE, which on the A76
 * gates the core clock like WFI. Wake-ups: the EL2 event stream (CNTHCTL_EL2.EVNTEN, period
 * 2^(EVNTI+1) counter ticks, chosen <= ~11 us: 10.7 us at 24 MHz, 9.5 us at 54 MHz), the SEV in
 * el2_sgi_kick() for an SGI to this core, and any other SEV. The relay and kick logic and the
 * 2 ms bound are unchanged; the added worst-case latency of a relay is one event period.
 * pi5_idle_wfe=0 restores the busy poll. */
static volatile uint32_t g_idle_wfe;
static volatile uint64_t g_idle_evnti;

static uint64_t el2_idle_evnti(uint64_t freq) {
    const uint64_t want = freq / 90000ULL;   /* ticks in ~11 us */
    uint64_t n = 0ULL;
    while (n < 15ULL && (1ULL << (n + 2ULL)) <= want) ++n;
    return n;                                /* largest n with 2^(n+1) <= want (n >= 0) */
}
#endif

/* Local bring-up diagnostic, not upstream: an EL2 heartbeat that keeps reporting after every
 * XNU thread has stopped, as long as a core still executes WFI/WFE. One line per CPU every 5 s
 * (every 30 s after 15 min), printed from the WFx trap. EL2 runs with its MMU off, so there is
 * no lock: CPU n prints only in the first 200 ms of its own quarter of each second, and a line
 * (about 110 characters, 10 ms at 115200 baud) ends inside that slot. Read-only: it changes no
 * GIC, timer or HCR state. Fields: c cpu, t seconds of CNTPCT, w WFx traps, p relay pulses,
 * a relay active, x 0=WFI 1=WFE, h GICC_HPPIR, i ISR_EL1.I, r GICC_RPR, act/pnd
 * GICD_ISACTIVER0/ISPENDR0, tc CNTV_CTL, d ms to the vtimer deadline (- = overdue), s SPSR,
 * pc ELR of the trapped WFx. */
static volatile uint64_t g_hb_next[MAX_CPUS];

static void uart_hexs(uint64_t v) {
    static const char h[] = "0123456789abcdef";
    int started = 0;
    for (int i = 60; i >= 0; i -= 4) {
        uint32_t d = (uint32_t)((v >> i) & 0xfULL);
        if (d != 0u || started || i == 0) {
            uart_putc(h[d]);
            started = 1;
        }
    }
}

static void uart_dec(uint64_t v) {
    char buf[20];
    int n = 0;
    do {
        buf[n++] = (char)('0' + (v % 10ULL));
        v /= 10ULL;
    } while (v != 0ULL && n < 20);
    while (n > 0) uart_putc(buf[--n]);
}

/* boot-speed-2: one line from CPU0 every 60 s (was: every CPU every 5 s, 30 s after 15 min,
 * about 190 characters = 16 ms of busy-wait each). The sil= field already reports how long
 * each of the four CPUs has been out of EL2, so CPU0's line still shows a silent core. */
/* Developer heartbeat: the EL1 exception state, so a guest parked in XNU's early-exception spin
 * (fleh_synchronous_sp1 with no thread context: "wfe; b .") names the instruction that faulted.
 * ESR/FAR/ELR_EL1 are the last exception EL1 took; x1/x2 are XNU's own copy of ESR/FAR in that
 * handler; [SP_EL1] holds the x29/x30 pair the handler pushed. PAR_EL1 is EL1 state: restored. */
/* Read a guest C string through the EL1 stage-1 tables (stage 2 is the identity) and print its
 * printable characters, at most max. PAR_EL1 is EL1 state: restored. */
static void el2_hb_guest_str(uint64_t va, uint32_t max) {
    uint64_t saved = 0, page = ~0ULL, base = 0;
    __asm__ volatile("mrs %0, par_el1" : "=r"(saved));
    for (uint32_t i = 0; i < max; ++i, ++va) {
        if ((va & ~0xfffULL) != page) {
            uint64_t par = 0;
            __asm__ volatile("at s1e1r, %0\nisb" :: "r"(va));
            __asm__ volatile("mrs %0, par_el1" : "=r"(par));
            if ((par & 1ULL) != 0ULL) { uart_puts("<?>"); break; }
            page = va & ~0xfffULL;
            base = par & 0x0000fffffffff000ULL;
        }
        const uint64_t pa = base | (va & 0xfffULL);
        if ((pa & 63ULL) == 0ULL || i == 0u) __asm__ volatile("dc civac, %0\ndsb sy" :: "r"(pa & ~63ULL) : "memory");
        const char c = *(volatile const char *)pa;
        if (c == 0) break;
        if (c == '\n') { uart_puts("\\n"); continue; }
        uart_putc((c >= 0x20 && c < 0x7f) ? c : '.');
    }
    __asm__ volatile("msr par_el1, %0\nisb" :: "r"(saved));
}

static void el2_hb_fault_regs(const TrapFrame *tf) {
    uint64_t esr = 0, far = 0, elr = 0, spsr = 0, sp0 = 0, sp1 = 0, tpidr = 0, vbar = 0;
    __asm__ volatile("mrs %0, esr_el1" : "=r"(esr));
    __asm__ volatile("mrs %0, far_el1" : "=r"(far));
    __asm__ volatile("mrs %0, elr_el1" : "=r"(elr));
    __asm__ volatile("mrs %0, spsr_el1" : "=r"(spsr));
    __asm__ volatile("mrs %0, sp_el0" : "=r"(sp0));
    __asm__ volatile("mrs %0, sp_el1" : "=r"(sp1));
    __asm__ volatile("mrs %0, tpidr_el1" : "=r"(tpidr));
    __asm__ volatile("mrs %0, vbar_el1" : "=r"(vbar));
    uart_puts(" ee="); uart_hexs(esr);
    uart_puts(" fa="); uart_hexs(far);
    uart_puts(" el="); uart_hexs(elr);
    uart_puts(" es="); uart_hexs(spsr);
    uart_puts(" s0="); uart_hexs(sp0);
    uart_puts(" s1="); uart_hexs(sp1);
    uart_puts(" tp="); uart_hexs(tpidr);
    uart_puts(" vb="); uart_hexs(vbar);
    uart_puts(" x0="); uart_hexs(tf->x[0]);
    uart_puts(" x1="); uart_hexs(tf->x[1]);
    uart_puts(" x2="); uart_hexs(tf->x[2]);
    uart_puts(" lr="); uart_hexs(tf->x[30]);
    /* The 16 bytes at SP_EL1 (fp, lr pushed by the handler). Stage 2 is the identity. */
    uint64_t saved = 0, par = 0;
    __asm__ volatile("mrs %0, par_el1" : "=r"(saved));
    __asm__ volatile("at s1e1r, %0\nisb" :: "r"(sp1));
    __asm__ volatile("mrs %0, par_el1" : "=r"(par));
    __asm__ volatile("msr par_el1, %0\nisb" :: "r"(saved));
    uart_puts(" st=");
    if ((par & 1ULL) != 0ULL || (sp1 & 15ULL) != 0ULL) {
        uart_puts("-");
    } else {
        const uint64_t pa = (par & 0x0000fffffffff000ULL) | (sp1 & 0xfffULL);
        __asm__ volatile("dc civac, %0\ndsb sy" :: "r"(pa) : "memory");
        uart_hexs(((volatile uint64_t *)pa)[0]); uart_putc('/');
        uart_hexs(((volatile uint64_t *)pa)[1]);
    }
    /* XNU's early panic path (panic_trap_to_debugger -> "Kernel panicked very early before serial
     * init, spinning forever...") keeps the format string in x19 and vsnprintf()s the message into
     * a 256-byte buffer at sp+0x20 of its frame, which is the frame the guest spins in. */
    uart_puts(" x19="); uart_hexs(tf->x[19]);
    uart_puts(" x20="); uart_hexs(tf->x[20]);
    const uint64_t sp = (tf->spsr & 1ULL) ? sp1 : sp0;
    uart_puts(" fmt=\""); el2_hb_guest_str(tf->x[19], 96u); uart_putc('"');
    uart_puts(" msg=\""); el2_hb_guest_str(sp + 0x20ULL, 256u); uart_putc('"');
}

#define HB_PERIOD_S 60ULL
static void el2_heartbeat(uint64_t cpu, const TrapFrame *tf, uint32_t kind) {
    if (!verbose_uart || cpu != 0ULL) return;
    uint64_t freq = read_cntfrq();
    if (freq == 0ULL) freq = 54000000ULL;
    const uint64_t now = read_cntpct();
    if (now < g_hb_next[cpu]) return;
    const uint64_t in_sec = now % freq;
    const uint64_t slot = freq / 4ULL;
    if ((in_sec / slot) != cpu || (in_sec % slot) > (freq / 5ULL)) return;
    const uint64_t secs = now / freq;
    g_hb_next[cpu] = now + freq * HB_PERIOD_S - (freq / 5ULL);

    volatile uint32_t *gicd = (volatile uint32_t *)GICD_BASE;
    volatile uint32_t *gicc = (volatile uint32_t *)GICC_BASE;
    uint64_t ctl = read_cntv_ctl();
    uint64_t cval = 0;
    __asm__ volatile("mrs %0, cntv_cval_el0" : "=r"(cval));

    uart_puts("[EL2 HB] c="); uart_dec(cpu);
    uart_puts(" t="); uart_dec(secs);
    uart_puts(" w="); uart_hexs(g_wfx_traps[cpu]);
    uart_puts(" p="); uart_hexs(g_relay_pulses[cpu]);
    uart_puts(" a="); uart_dec(g_relay_active[cpu]);
    uart_puts(" x="); uart_dec(kind);
    uart_puts(" h="); uart_dec(gicc[0x018 / 4] & 0x3ffu);
    uart_puts(" i="); uart_dec((read_isr_el1() >> 7) & 1ULL);
    uart_puts(" r="); uart_hexs(gicc[0x014 / 4]);
    uart_puts(" act="); uart_hexs(gicd[0x300 / 4]);
    uart_puts(" pnd="); uart_hexs(gicd[0x200 / 4]);
    uart_puts(" tc="); uart_hexs(ctl & 7ULL);
    uart_puts(" d=");
    if ((ctl & 1ULL) == 0ULL) {
        uart_puts("off");
    } else if (now >= cval) {
        uart_putc('-'); uart_dec(((now - cval) * 1000ULL) / freq);
    } else {
        uart_putc('+'); uart_dec(((cval - now) * 1000ULL) / freq);
    }
    uart_puts(" s="); uart_hexs(tf->spsr);
    uart_puts(" pc="); uart_hexs(tf->elr);
    el2_hb_fault_regs(tf);
    uart_puts(" n="); uart_hexs(g_ack_native[cpu]);
    uart_puts(" v="); uart_hexs(g_ack_relay[cpu]);
    uart_puts(" q="); uart_hexs(g_irq_el2[cpu]);
    uart_puts(" k="); uart_hexs(g_kicks_taken[cpu]);
    uart_puts(" ks="); uart_hexs(g_kicks_sent[cpu]);
    uart_puts(" g="); uart_hexs(g_prio_applies[cpu]);
    uart_puts(" mg="); uart_dec((g_gap_max[cpu] * 1000ULL) / freq);
    g_gap_max[cpu] = 0ULL;
    uart_puts(" mga="); uart_dec((g_gap_max_all[cpu] * 1000ULL) / freq);
    uart_puts(" e="); uart_hexs(g_entries[cpu]);
    uart_puts(" pi="); uart_hexs(g_isr_seen[cpu]);
    uart_puts(" gt="); uart_hexs(g_gicd_traps[cpu]);
    uart_puts(" sk="); uart_hexs(g_sgi_kicks[cpu]);
    uart_puts(" sr="); uart_hexs(g_sgi_relays[cpu]);
    uart_puts(" spi="); uart_hexs(g_spi_relays[cpu]);
    uart_puts(" sil=");
    for (uint64_t t = 0; t < MAX_CPUS; ++t) {
        const uint64_t seen = g_seen[t];
        if (t != 0ULL) uart_putc('/');
        if (!g_online[t]) uart_putc('-');
        else uart_dec((seen < now) ? (((now - seen) * 1000ULL) / freq) : 0ULL);
    }
    uart_puts("\n");
    g_seen[cpu] = read_cntpct(); /* a line takes about 12 ms: do not look silent afterwards */
}

/* fix3: Linux-equivalent GIC priorities. Upstream writes priority 0 everywhere and PMR 0xff.
 * Linux on the same GIC-400 uses priority 0xa0 and PMR 0xf0 and its IRQ line works. GICC_HPPIR
 * does not apply the priority mask, so "pending in HPPIR, nIRQ low" is what a masked interrupt
 * looks like. Called from the WFx trap on every CPU (GICD_IPRIORITYR0..7 are banked). The EL1
 * shim writes 0 again when AppleARMGICv2 starts, so this re-applies whenever the first word no
 * longer reads back what the last apply left. Only the diagnostic waits for a print slot. */
static void el2_gic_prio(uint64_t cpu, uint64_t now, uint64_t freq) {
    if (!g_prio_on) return;
    volatile uint32_t *gicd = (volatile uint32_t *)GICD_BASE;
    volatile uint32_t *gicc = (volatile uint32_t *)GICC_BASE;
    if (g_prio_applies[cpu] == 0ULL || gicd[0x400 / 4] != g_prio_rb[cpu]) {
        for (uint32_t i = 0; i < 8u; ++i) gicd[(0x400 / 4) + i] = GIC_PRIO_WORD;  /* SGIs, PPIs */
        for (uint32_t i = 8; i < 80u; ++i) gicd[(0x400 / 4) + i] = GIC_PRIO_WORD; /* SPIs 32..319 */
        gicc[0x004 / 4] = 0xf0u;
        __asm__ volatile("dsb sy\nisb" ::: "memory");
        if ((gicc[0x004 / 4] & 0xffu) < 0xf0u) {
            gicc[0x004 / 4] = 0xffu;
            __asm__ volatile("dsb sy\nisb" ::: "memory");
        }
        g_prio_rb[cpu] = gicd[0x400 / 4];
        g_prio_applies[cpu]++;
    }
    if (verbose_uart && !g_prio_dumped[cpu]) {
        const uint64_t in_sec = now % freq;
        const uint64_t slot = freq / 4ULL;
        if ((in_sec / slot) != cpu || (in_sec % slot) > (freq / 8ULL)) return;
        g_prio_dumped[cpu] = 1u;
        uart_puts("[EL2 GIC] c="); uart_dec(cpu);
        uart_puts(" prio0="); uart_hexs(g_prio_rb[cpu]);
        uart_puts(" prio6="); uart_hexs(gicd[0x418 / 4]);
        uart_puts(" spi="); uart_hexs(gicd[0x420 / 4]);
        uart_puts(" pmr="); uart_hexs(gicc[0x004 / 4]);
        uart_puts(" ctlr="); uart_hexs(gicc[0x000 / 4]);
        uart_puts("\n");
        g_seen[cpu] = read_cntpct();
    }
}

/* fix3: cross-CPU kick. A core that stops executing WFI/WFE never enters EL2, so the relay
 * never runs for it and it gets no timer interrupt and no IPI. The physical IRQ line is not
 * asserted, so routing IRQs to EL2 would not reach it either. What does reach another core
 * without an interrupt is a broadcast TLB invalidation. Every CPU runs on its own stage-2
 * identity table. A CPU that is in EL2 and sees that another one has not entered EL2 for 25 ms
 * clears that CPU's RAM entries and issues TLBI ALLE1IS. The silent CPU takes a stage-2
 * translation fault on its next instruction, lands in el2_s2_fault below, puts its entries
 * back and runs the same relay check as the WFx trap. Faults are not cached in the TLB, so
 * no invalidation is needed after the entries are restored.
 * fix5: called on the way out of every EL2 entry, from the WFI wait loop and from the watchdog
 * CPU; 5 ms threshold; CPUs that are inside EL2 are skipped; one TLBI per scan. */
static void el2_kick_scan(uint64_t cpu, uint64_t now, uint64_t freq) {
    if (!g_kick_on) return;
    const uint64_t stale = freq / KICK_STALE_DIV;
    const uint32_t wd = g_wd_on;
    uint64_t kicked = 0;
    /* Runs on every EL2 exit and EL2 data accesses are Device (MMU off): the common case
     * (target seen recently) costs one read per CPU. g_seen is 0 until a CPU is set up. */
    for (uint64_t t = 0; t < MAX_CPUS; ++t) {
        if (t == cpu) continue;
        const uint64_t seen = g_seen[t];
        if (seen == 0ULL || seen >= now) continue;
        const uint64_t gap = now - seen;
        if (gap < stale) {
            if (wd && gap > g_wd_sil_max[t]) g_wd_sil_max[t] = gap;
            continue;
        }
        if (!g_online[t] || g_in_el2[t]) continue;
        if (wd && gap > g_wd_sil_max[t]) g_wd_sil_max[t] = gap;
        const uint64_t last = g_kick_at[t];
        if (last >= now || (now - last) < stale) continue;
        g_kick_at[t] = now;
        volatile uint64_t *tbl = g_s2_table[t];
        for (uint32_t i = 0; i < S2_KICK_GB; ++i) tbl[i] = 0ULL;
        kicked++;
    }
    if (kicked == 0ULL) return;
    __asm__ volatile("dsb sy\ntlbi alle1is\ndsb sy\nisb" ::: "memory");
    g_kicks_sent[cpu] += kicked;
}

/* ipi-bound: the SGI that EL2 has just written for CPU `cpu` (GICD_SGIR value `sgir`). Every
 * target gets g_sgi_pend; targets outside EL2 are kicked now, without the fix5 stale threshold. */
static void el2_sgi_kick(uint64_t cpu, uint32_t sgir) {
    const uint32_t filter = (sgir >> 24) & 3u;
    uint32_t ifmask;
    if (filter == 0u) ifmask = (sgir >> 16) & 0xffu;      /* CPUTargetList */
    else if (filter == 1u) ifmask = 0xffu & ~g_gic_if[cpu]; /* all but self */
    else if (filter == 2u) ifmask = g_gic_if[cpu];          /* self */
    else return;
    uint32_t targets = 0u;
    for (uint64_t t = 0; t < MAX_CPUS; ++t) {
        if (!g_online[t] || (g_gic_if[t] & ifmask) == 0u) continue;
        g_sgi_pend[t] = 1u;
        targets |= 1u << t;
    }
    if (targets == 0u) return;
    __asm__ volatile("dsb sy" ::: "memory");
    if (g_idle_wfe) __asm__ volatile("sev" ::: "memory"); /* wake targets idling in WFE */
    const uint64_t now = read_cntpct();
    uint64_t kicked = 0;
    for (uint64_t t = 0; t < MAX_CPUS; ++t) {
        if ((targets & (1u << t)) == 0u || t == cpu || g_in_el2[t]) continue;
        volatile uint64_t *tbl = g_s2_table[t];
        for (uint32_t i = 0; i < S2_KICK_GB; ++i) tbl[i] = 0ULL;
        g_kick_at[t] = now;
        kicked++;
    }
    if (kicked == 0ULL) return;
    __asm__ volatile("dsb sy\ntlbi alle1is\ndsb sy\nisb" ::: "memory");
    g_kicks_sent[cpu] += kicked;
    g_sgi_kicks[cpu] += kicked;
}

/* ipi-bound: on the way back to EL1, relay an SGI that was sent to this CPU while it was in EL2
 * (or that kicked it). The distributor may need a moment to forward the SGI to this CPU
 * interface, so look for up to 2 us; stop at once if nIRQ is asserted (EL1 takes it natively). */
static void el2_sgi_relay_check(uint64_t cpu, uint64_t freq) {
    if (!g_sgi_pend[cpu]) return;
    g_sgi_pend[cpu] = 0u;
    if (g_relay_active[cpu]) return;
    const uint64_t start = read_cntpct();
    do {
        if ((read_isr_el1() & 0x80ULL) != 0ULL) return;
        if (el2_gic_needs_relay()) {
            g_relay_active[cpu] = 1u;
            g_relay_pulses[cpu]++;
            g_sgi_relays[cpu]++;
            __asm__ volatile("msr hcr_el2, %0\nisb"
                             :: "r"(g_relay_hcr[cpu] | HCR_IMO | HCR_VI) : "memory");
            return;
        }
    } while ((read_cntpct() - start) < (freq / 500000ULL));
}

/* fix5: EL2 entry/exit bookkeeping, used by el2_handle_sync and el2_handle_irq. */
static inline void el2_enter(uint64_t cpu, uint64_t now) {
    g_in_el2[cpu] = 1u;
    g_entries[cpu]++;
    const uint64_t out = g_exit_at[cpu];
    if (out != 0ULL && now > out) {
        const uint64_t gap = now - out;
        if (gap > g_gap_max[cpu]) g_gap_max[cpu] = gap;
        if (gap > g_gap_max_all[cpu]) g_gap_max_all[cpu] = gap;
    }
    g_seen[cpu] = now;
}

static inline void el2_leave(uint64_t cpu, uint32_t allow_spi_relay) {
    uint64_t freq = read_cntfrq();
    if (freq == 0ULL) freq = 54000000ULL;
    const uint64_t now = read_cntpct();
    el2_kick_scan(cpu, now, freq);
    g_seen[cpu] = now;
    g_exit_at[cpu] = now;
    g_in_el2[cpu] = 0u;
    if (g_sgitrap_on) {
        __asm__ volatile("dsb sy" ::: "memory"); /* pairs with the dsb in el2_sgi_kick */
        el2_sgi_relay_check(cpu, freq);
    }
    if (allow_spi_relay) {
        el2_spi_relay_check(cpu);
    }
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

/* fix5: dedicated EL2 watchdog (pi5_wd=1 with cpus=3). Never returns. Nothing here depends on
 * an interrupt: the EL2 event stream (CNTHCTL_EL2.EVNTEN) wakes the WFE every 2^(EVNTI+1)
 * counter ticks. One line every 5 s (30 s after 15 min) in this CPU's print slot:
 * l = scans, ks = kicks sent, ms = longest silence of CPU0/1/2 seen since the last line (ms). */
static void el2_watchdog_main(uint64_t cpu) {
    uint64_t freq = read_cntfrq();
    if (freq == 0ULL) freq = 54000000ULL;
    __asm__ volatile("msr cnthctl_el2, %0\nisb" :: "r"(3ULL | (1ULL << 2) | (WD_EVNTI << 4)));
    uart_puts("[EL2 WD] watchdog online cpu="); uart_dec(cpu);
    el2_enable_icache();
    uart_puts(" stale_ms="); uart_dec(1000ULL / KICK_STALE_DIV);
    uart_puts(" evnti="); uart_dec(WD_EVNTI); uart_puts("\n");
    uint64_t next_hb = 0ULL;
    for (;;) {
        const uint64_t now = read_cntpct();
        el2_kick_scan(cpu, now, freq);
        g_wd_loops++;
        if (now >= next_hb) {
            const uint64_t in_sec = now % freq;
            const uint64_t slot = freq / 4ULL;
            if ((in_sec / slot) == cpu && (in_sec % slot) <= (freq / 5ULL)) {
                const uint64_t secs = now / freq;
                next_hb = now + freq * ((secs < 900ULL) ? 5ULL : 30ULL) - (freq / 5ULL);
                uart_puts("[EL2 WD] t="); uart_dec(secs);
                uart_puts(" l="); uart_hexs(g_wd_loops);
                uart_puts(" ks="); uart_hexs(g_kicks_sent[cpu]);
                uart_puts(" ms=");
                for (uint64_t t = 0; t < MAX_CPUS; ++t) {
                    if (t == cpu) continue;
                    if (t != 0ULL) uart_putc('/');
                    uart_dec((g_wd_sil_max[t] * 1000ULL) / freq);
                    g_wd_sil_max[t] = 0ULL;
                }
                uart_puts(" k=");
                for (uint64_t t = 0; t < MAX_CPUS; ++t) {
                    if (t == cpu) continue;
                    if (t != 0ULL) uart_putc('/');
                    uart_hexs(g_kicks_taken[t]);
                }
                uart_puts("\n");
            }
        }
        __asm__ volatile("wfe" ::: "memory");
    }
}

/* fix5: is the physical IRQ line alive? Fires this CPU's virtual timer now and samples
 * GICC_HPPIR and ISR_EL1 for 1 ms from EL2. HCR_EL2.IMO = 0 here, so ISR_EL1.I is the physical
 * nIRQ input and EL2 does not take the interrupt. Phase 0 = this stub's GIC values, phase 1 =
 * the values the iPadOS port used on the same Pi (prio 0xa0, PMR 0xf0, BPR 0, GICC_CTLR 1),
 * after which the stub's values are written back. hp27 > 0 with isrI == 0 means the GIC has the
 * timer pending for this core but does not drive its nIRQ, before XNU has touched anything. */
static void el2_nirq_probe(uint64_t cpu, uint32_t phase, uint64_t freq) {
    volatile uint32_t *gicd = (volatile uint32_t *)GICD_BASE;
    volatile uint32_t *gicc = (volatile uint32_t *)GICC_BASE;
    const uint64_t start = read_cntpct();
    __asm__ volatile("msr cntv_cval_el0, %0\nmsr cntv_ctl_el0, %1\nisb" :: "r"(start), "r"(1ULL));
    uint32_t n = 0, hp27 = 0, isr_i = 0, isr_f = 0;
    while ((read_cntpct() - start) < (freq / 1000ULL)) {
        n++;
        if ((gicc[0x018 / 4] & 0x3ffu) == 27u) hp27++;
        const uint64_t isr = read_isr_el1();
        if ((isr & 0x80ULL) != 0ULL) isr_i++;
        if ((isr & 0x40ULL) != 0ULL) isr_f++;
    }
    const uint32_t ctlr = gicc[0x000 / 4], pmr = gicc[0x004 / 4], rpr = gicc[0x014 / 4];
    const uint32_t pnd = gicd[0x200 / 4], dctlr = gicd[0x000 / 4], itgt = gicd[0x800 / 4] & 0xffu;
    const uint32_t prio6 = gicd[0x418 / 4], en0 = gicd[0x100 / 4];
    __asm__ volatile("msr cntv_ctl_el0, %0\nisb" :: "r"(0ULL));
    uint64_t hcr = 0, daif = 0;
    __asm__ volatile("mrs %0, hcr_el2" : "=r"(hcr));
    __asm__ volatile("mrs %0, daif" : "=r"(daif));
    uart_puts("[EL2 NIRQ] c="); uart_dec(cpu);
    uart_puts(" ph="); uart_dec(phase);
    uart_puts(" n="); uart_dec(n);
    uart_puts(" hp27="); uart_dec(hp27);
    uart_puts(" isrI="); uart_dec(isr_i);
    uart_puts(" isrF="); uart_dec(isr_f);
    uart_puts(" ctlr="); uart_hexs(ctlr);
    uart_puts(" pmr="); uart_hexs(pmr);
    uart_puts(" rpr="); uart_hexs(rpr);
    uart_puts(" pnd0="); uart_hexs(pnd);
    uart_puts(" en0="); uart_hexs(en0);
    uart_puts(" prio6="); uart_hexs(prio6);
    uart_puts(" dctlr="); uart_hexs(dctlr);
    uart_puts(" itgt="); uart_hexs(itgt);
    uart_puts(" hcr="); uart_hexs(hcr);
    uart_puts(" daif="); uart_hexs(daif);
    uart_puts("\n");
}

static void el2_nirq_selftest(uint64_t cpu) {
    if (!g_nirq_test) return;
    volatile uint32_t *gicd = (volatile uint32_t *)GICD_BASE;
    volatile uint32_t *gicc = (volatile uint32_t *)GICC_BASE;
    uint64_t freq = read_cntfrq();
    if (freq == 0ULL) freq = 54000000ULL;
    el2_nirq_probe(cpu, 0u, freq);
    for (uint32_t i = 0; i < 8u; ++i) gicd[(0x400 / 4) + i] = GIC_PRIO_WORD;
    gicc[0x004 / 4] = 0xf0u;
    gicc[0x008 / 4] = 0u;
    gicc[0x000 / 4] = 1u;
    __asm__ volatile("dsb sy\nisb" ::: "memory");
    el2_nirq_probe(cpu, 1u, freq);
    for (uint32_t i = 0; i < 8u; ++i) gicd[(0x400 / 4) + i] = 0u;
    gicc[0x008 / 4] = 3u;
    gicc[0x004 / 4] = 0xffu;
    gicc[0x000 / 4] = 7u;
    __asm__ volatile("dsb sy\nisb" ::: "memory");
}

/* Diagnostic only. Sample existing kicks for the first 60 minutes after
 * registration. Each CPU writes only its own counters. Read-only snapshots
 * may straddle a concurrent increment. Never export PCs, modify the timer,
 * trigger a kick or print to the serial console here. */
typedef struct {
    uint64_t kicks, kernel, driver, masked;
    uint64_t late, late_masked, late_driver, late_relay;
    uint64_t active_timer, active_sgi;
} LatencyCounts;
static volatile LatencyCounts lat[MAX_CPUS];
static volatile uint64_t lat_until;

#include "latency_families.h"

/* Bound the lookup by the static 26B131 kernel code range. LR need not be
 * a return address. Ignore noncanonical and unaligned values, with no
 * attempt to strip tags or access their target. 0 unknown, 1 injected
 * driver, 4095 the verified 4664-byte 26B131 EL1 compatibility shim. */
static uint32_t latency_family(uint64_t at) {
    if (at & 3u) return 0;
    if (at - 0xfffffe0008d80000ULL < 4664u) return 4095;
    if (at - 0xfffffe0008d88000ULL < 0x6f000ULL) return 1;
    const uint64_t offset = at - 0xfffffe0009ec8000ULL;
    if (offset >= FAMILY_CODE_BYTES) return 0;
    uint32_t lo = 0, hi = sizeof(family_delta) / sizeof(family_delta[0]);
    while (lo + 1u < hi) {
        const uint32_t mid = (lo + hi) / 2u;
        if (family_base[mid / 16u] + family_delta[mid] <= offset / 4u) lo = mid;
        else hi = mid;
    }
    return lo + 2u;
}

/* Single writer per CPU. Up to 16 distinct pairs per four-second block,
 * ignoring additional distinct pairs. Each aligned word is self-contained.
 * [63:48] saturating count, [47:24] block, [23:12] LR family, [11:0] PC family. */
#define LAT_BINS 16u
static volatile uint64_t lat_bins[MAX_CPUS][LAT_BINS];
static void latency_pair(uint64_t cpu, const TrapFrame *tf, uint64_t freq) {
    const uint64_t block = (g_seen[cpu] / (freq * 4u)) & 0xffffffu;
    const uint64_t key = (block << 24) | (latency_family(tf->x[30] - 4u) << 12)
                         | latency_family(tf->elr);
    for (unsigned j = 0; j < LAT_BINS; ++j) {
        const uint64_t old = lat_bins[cpu][j];
        if (!old || ((old >> 24) & 0xffffffu) != block) {
            lat_bins[cpu][j] = key | (1ULL << 48);
            return;
        }
        if ((old & 0xffffffffffffULL) == key) {
            if ((old >> 48) != 0xffffu) lat_bins[cpu][j] = old + (1ULL << 48);
            return;
        }
    }
}

static void latency_top(TrapFrame *tf) {
    for (unsigned cpu = 0; cpu < MAX_CPUS; ++cpu) {
        const uint64_t first = lat_bins[cpu][0];
        uint64_t a = first, b = 0;
        for (unsigned j = 1; j < LAT_BINS; ++j) {
            uint64_t v = lat_bins[cpu][j];
            if (!v || ((v ^ first) & 0xffffff000000ULL)) break;
            if (v > a) { b = a; a = v; }
            else if (v > b) b = v;
        }
        tf->x[10 + 2 * cpu] = a;
        tf->x[11 + 2 * cpu] = b;
    }
}

static void latency_kick(uint64_t cpu, const TrapFrame *tf, uint64_t freq) {
    if (g_seen[cpu] >= lat_until) return;
    volatile LatencyCounts *s = &lat[cpu];
    const uint32_t kernel = (tf->spsr & 0xcu) == 4u;
    /* KEXT_RX_VA and KEXT_RX_MAX in kernel/interfaces/build.py */
    const uint32_t driver = kernel && (tf->elr - 0xfffffe0008d88000ULL < 0x6f000ULL);
    const uint32_t masked = (tf->spsr & 0x80u) != 0u;
    ++s->kicks;
    if (kernel) ++s->kernel;
    if (driver) ++s->driver;
    if (masked) {
        ++s->masked;
        /* Banked GICD_ISACTIVER0 is read-only here, as in freeze_probe.
         * Do not read IAR, which would acknowledge a pending interrupt. */
        const uint32_t active = *(volatile uint32_t *)(GICD_BASE + 0x300u);
        if (active & (1u << 27)) ++s->active_timer;
        if (active & 0xffffu) ++s->active_sgi;
    }
    if ((read_cntv_ctl() & 7u) != 5u) return;
    uint64_t deadline, now;
    __asm__ volatile("mrs %0, cntv_cval_el0" : "=r"(deadline));
    __asm__ volatile("mrs %0, cntvct_el0" : "=r"(now));
    if (now <= deadline || now - deadline < freq / 100u) return;
    ++s->late;  /* enabled, unmasked timer at least 10 ms overdue */
    if (masked) ++s->late_masked;
    if (driver) ++s->late_driver;
    if (g_relay_active[cpu]) ++s->late_relay;
    if (masked && (tf->spsr & 0x1eu) == 4u) latency_pair(cpu, tf, freq);
}

static void latency_counts(TrapFrame *tf) {
    if (!lat_until) lat_until = read_cntpct() + read_cntfrq() * 3600ULL;
    for (uint32_t j = 0; j < 10; ++j) tf->x[j] = 0;
    for (uint32_t i = 0; i < MAX_CPUS; ++i) {
        const volatile LatencyCounts *s = &lat[i];
        tf->x[0] += s->kicks;
        tf->x[1] += s->kernel;
        tf->x[2] += s->driver;
        tf->x[3] += s->masked;
        tf->x[4] += s->late;
        tf->x[5] += s->late_masked;
        tf->x[6] += s->late_driver;
        tf->x[7] += s->late_relay;
        tf->x[8] += s->active_timer;
        tf->x[9] += s->active_sgi;
    }
}

/* Lab observer. Classify only the exception kind and, for HVC, the public
 * function ID. Do not retain arguments, address or task identity. CPU
 * service classes follow XNU osfmk/arm64/hv_hvc.h. The returned bit
 * selects one duration sample per 64 calls in class 5 on this CPU. */
typedef struct {
    uint32_t helper5, helper4, other_cpu, sysreg, shim;
    uint64_t ticks;
} EntryClass;
static volatile EntryClass entry_class[MAX_CPUS];

static uint32_t entry_sample(uint64_t cpu, uint64_t begin, uint64_t esr, const TrapFrame *tf) {
    const uint32_t ec = (uint32_t)(esr >> 26) & 0x3fu;
    if (ec != 0x16u && ec != 0x18u) return 0;
    if (begin >= lat_until) return 0;
    volatile EntryClass *s = &entry_class[cpu];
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
    for (unsigned i = 0; i < MAX_CPUS; ++i) {
        const volatile EntryClass *s = &entry_class[i];
        const uint32_t known = (uint32_t)(g_gicd_traps[i] + g_irq_el2[i] + g_kicks_taken[i]
                                           + g_ack_native[i] + g_ack_relay[i]);
        const uint32_t sampled_us = (uint32_t)(s->ticks * 1000000ULL /
                                               (freq ? freq : 54000000ULL));
        const uint32_t values[] = {
            (uint32_t)g_entries[i], (uint32_t)g_wfx_traps[i], known, s->helper5,
            s->helper4, s->other_cpu, s->sysreg, s->shim, sampled_us
        };
        for (unsigned j = 0; j < 9u; ++j) {
            const unsigned k = 9u * i + j;
            if (k & 1u) tf->x[k / 2u] |= (uint64_t)values[j] << 32;
            else tf->x[k / 2u] = values[j];
        }
    }
}

/* Stage-2 abort from EL0/EL1. Returns 1 when it was a kick (entries restored, retry the
 * instruction), 0 when this CPU's table was intact, which nothing here can explain. */
static int el2_s2_fault(TrapFrame *tf) {
    if (!g_kick_on) return 0;
    const uint64_t cpu = el2_current_cpu();
    volatile uint64_t *tbl = g_s2_table[cpu];
    int restored = 0;
    for (uint32_t i = 0; i < S2_KICK_GB; ++i) {
        if ((tbl[i] & 1ULL) == 0ULL) {
            tbl[i] = ((uint64_t)i << 30) | S2_BLOCK_ATTR;
            restored = 1;
        }
    }
    if (!restored) return 0;
    __asm__ volatile("dsb sy\nisb" ::: "memory");
    g_kicks_taken[cpu]++;
    el2_heartbeat(cpu, tf, 2u);
    uint64_t freq = read_cntfrq();
    if (freq == 0ULL) freq = 54000000ULL;
    latency_kick(cpu, tf, freq);
    el2_gic_prio(cpu, read_cntpct(), freq);
    if (!g_relay_active[cpu] && el2_gic_needs_relay()) {
        g_relay_active[cpu] = 1u;
        g_relay_pulses[cpu]++;
        __asm__ volatile("msr hcr_el2, %0\nisb"
                         :: "r"(g_relay_hcr[cpu] | HCR_IMO | HCR_VI) : "memory");
    }
    return 1;
}

/* ipi-bound: build the shared level-2/level-3 stage-2 tables for the 1 GiB that holds the GIC.
 * Identity like the rest of stage 2; only the GICD page is read-only. Called once by CPU0. */
static void el2_s2_gic_tables_init(void) {
    const uint64_t gb = GICD_BASE & ~((1ULL << 30) - 1ULL);
    const uint64_t mb = GICD_BASE & ~((1ULL << 21) - 1ULL);
    for (uint32_t i = 0; i < S2_ENTRIES; ++i) g_s2_gic_l2[i] = (gb + ((uint64_t)i << 21)) | S2_BLOCK_ATTR;
    for (uint32_t i = 0; i < S2_ENTRIES; ++i) g_s2_gic_l3[i] = (mb + ((uint64_t)i << 12)) | S2_PAGE_RW;
    g_s2_gic_l3[GICD_S2_L3] = GICD_PAGE | S2_PAGE_RO;
    g_s2_gic_l2[GICD_S2_L2] = (uint64_t)(uintptr_t)g_s2_gic_l3 | S2_TABLE;
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline uint64_t el2_xreg(const TrapFrame *tf, uint32_t r) {
    return (r == 31u) ? 0ULL : tf->x[r];
}

static void el2_mmio_store(uint64_t pa, uint64_t v, uint32_t bytes) {
    if (bytes == 1u) *(volatile uint8_t *)pa = (uint8_t)v;
    else if (bytes == 2u) *(volatile uint16_t *)pa = (uint16_t)v;
    else if (bytes == 4u) *(volatile uint32_t *)pa = (uint32_t)v;
    else *(volatile uint64_t *)pa = v;
}

/* Stage-1 translation of an EL1 VA (stage 2 is the identity, so the result is the PA).
 * PAR_EL1 belongs to EL1: save and restore it. Returns ~0 on a stage-1 fault. */
static uint64_t el2_el1_va_to_pa(uint64_t va, int write) {
    uint64_t saved = 0, par = 0;
    __asm__ volatile("mrs %0, par_el1" : "=r"(saved));
    if (write) __asm__ volatile("at s1e1w, %0\nisb" :: "r"(va));
    else __asm__ volatile("at s1e1r, %0\nisb" :: "r"(va));
    __asm__ volatile("mrs %0, par_el1" : "=r"(par));
    __asm__ volatile("msr par_el1, %0\nisb" :: "r"(saved));
    if ((par & 1ULL) != 0ULL) return ~0ULL;
    return (par & 0x0000fffffffff000ULL) | (va & 0xfffULL);
}

/* Decode the A64 integer stores a compiler emits for MMIO when ESR_EL2.ISV is 0 (writeback
 * forms, register offset, pairs). Returns 0 for anything else. */
typedef struct { uint64_t va, wb; uint32_t bytes, rt, rt2, rn, pair, has_wb; } El2Store;

static int el2_decode_store(uint32_t insn, const TrapFrame *tf, El2Store *st) {
    st->pair = 0u; st->has_wb = 0u; st->rt2 = 31u;
    st->rt = insn & 31u;
    st->rn = (insn >> 5) & 31u;
    if (st->rn == 31u) return 0; /* SP-based store to MMIO: not expected, not emulated */
    const uint64_t base = tf->x[st->rn];
    if ((insn & 0x3fc00000u) == 0x39000000u) {            /* STR{B,H} (unsigned imm) */
        st->bytes = 1u << (insn >> 30);
        st->va = base + (((uint64_t)((insn >> 10) & 0xfffu)) << (insn >> 30));
        return 1;
    }
    if ((insn & 0x3fe00000u) == 0x38000000u) {            /* STUR, STR post/pre-index, STTR */
        int64_t imm9 = (int64_t)((insn >> 12) & 0x1ffu);
        if (imm9 & 0x100) imm9 -= 0x200;
        const uint32_t mode = (insn >> 10) & 3u;
        st->bytes = 1u << (insn >> 30);
        st->va = (mode == 1u) ? base : base + (uint64_t)imm9;
        if (mode == 1u || mode == 3u) { st->has_wb = 1u; st->wb = base + (uint64_t)imm9; }
        return 1;
    }
    if ((insn & 0x3fe00c00u) == 0x38200800u) {            /* STR{B,H} (register offset) */
        const uint32_t option = (insn >> 13) & 7u;
        uint64_t off = el2_xreg(tf, (insn >> 16) & 31u);
        if (option == 2u) off = (uint32_t)off;
        else if (option == 6u) off = (uint64_t)(int64_t)(int32_t)off;
        else if (option != 3u && option != 7u) return 0;
        st->bytes = 1u << (insn >> 30);
        if ((insn >> 12) & 1u) off <<= (insn >> 30);
        st->va = base + off;
        return 1;
    }
    const uint32_t opc = insn >> 30;
    const uint32_t kind = insn & 0x3fc00000u;
    if ((opc == 0u || opc == 2u) &&
        (kind == 0x28000000u || kind == 0x28800000u || kind == 0x29000000u || kind == 0x29800000u)) {
        int64_t imm7 = (int64_t)((insn >> 15) & 0x7fu);   /* STNP, STP post/offset/pre */
        if (imm7 & 0x40) imm7 -= 0x80;
        st->bytes = (opc == 2u) ? 8u : 4u;
        const uint64_t off = (uint64_t)(imm7 * (int64_t)st->bytes);
        st->pair = 1u;
        st->rt2 = (insn >> 10) & 31u;
        st->va = (kind == 0x28800000u) ? base : base + off;
        if (kind == 0x28800000u || kind == 0x29800000u) { st->has_wb = 1u; st->wb = base + off; }
        return 1;
    }
    return 0;
}

static void el2_gicd_report(const char *why, uint64_t esr, uint64_t elr, uint64_t x) {
    if (g_gicd_bad_logs >= 8u) return;
    g_gicd_bad_logs++;
    uart_puts("[EL2 GICD] cannot emulate EL1 write ("); uart_puts(why);
    uart_puts(") ESR="); uart_hex(esr);
    uart_puts(" ELR="); uart_hex(elr);
    uart_puts(" x="); uart_hex(x); uart_puts("\n");
}

/* Stage-2 permission fault on the read-only GICD page: perform the store from EL2, kick the
 * targets of a GICD_SGIR write, step over the instruction. Returns 0 if this was not a GICD
 * write; the caller then reports it as an unexpected sync exception, as before. */
static int el2_gicd_write(TrapFrame *tf, uint64_t esr, uint64_t far) {
    if (!g_sgitrap_on) return 0;
    const uint32_t iss = (uint32_t)(esr & 0x1ffffffULL);
    if ((iss & 0x3cu) != 0x0cu || (iss & (1u << 6)) == 0u) return 0; /* permission fault, write */
    const uint64_t cpu = el2_current_cpu();
    /* A kick can land while this store is already past instruction fetch: put this CPU's RAM
     * entries back (and run the fix5 relay) before translating anything through stage 2. */
    (void)el2_s2_fault(tf);
    /* ARMv8: HPFAR_EL2 is NOT updated on Stage-2 Permission faults (DFSC 0x0c..0x0f, S1PTW=0).
     * Translate FAR_EL2 through EL1 Stage-1 (AT S1E1W) whenever FAR is valid (FnV=0). */
    uint64_t far_pa = ~0ULL;
    if ((iss & (1u << 10)) == 0u) {
        far_pa = el2_el1_va_to_pa(far, 1);
        if (far_pa == ~0ULL || (far_pa & ~0xfffULL) != GICD_PAGE) return 0;
    }
    if ((iss & (1u << 8)) != 0u) { tf->elr += 4; return 1; } /* DC op on Device: no effect */
    El2Store st;
    uint64_t pa;
    if ((iss & (1u << 24)) != 0u && far_pa != ~0ULL) {           /* ISV=1, FAR valid */
        st.bytes = 1u << ((iss >> 22) & 3u);
        st.rt = (iss >> 16) & 31u;
        st.pair = 0u; st.has_wb = 0u; st.rt2 = 31u; st.rn = 31u;
        pa = far_pa;
    } else {
        const uint64_t ipa = el2_el1_va_to_pa(tf->elr, 0);
        if (ipa == ~0ULL) { el2_gicd_report("insn va", esr, tf->elr, 0ULL); return 0; }
        __asm__ volatile("dc civac, %0\ndsb sy" :: "r"(ipa & ~63ULL) : "memory");
        const uint32_t insn = *(volatile uint32_t *)ipa;
        if (!el2_decode_store(insn, tf, &st)) { el2_gicd_report("insn", esr, tf->elr, insn); return 0; }
        pa = el2_el1_va_to_pa(st.va, 1);
        if (pa == ~0ULL || (pa & ~0xfffULL) != GICD_PAGE) {
            el2_gicd_report("data va", esr, tf->elr, st.va); return 0;
        }
    }
    const uint32_t total = st.bytes * (st.pair ? 2u : 1u);
    if (((pa & 0xfffULL) + total) > 0x1000ULL) { el2_gicd_report("span", esr, tf->elr, pa); return 0; }
    const uint64_t v1 = el2_xreg(tf, st.rt), v2 = el2_xreg(tf, st.rt2);
    __asm__ volatile("dsb sy" ::: "memory");
    el2_mmio_store(pa, v1, st.bytes);
    if (st.pair) el2_mmio_store(pa + st.bytes, v2, st.bytes);
    __asm__ volatile("dsb sy" ::: "memory");
    if (st.has_wb) tf->x[st.rn] = st.wb;
    tf->elr += 4;
    g_gicd_traps[cpu]++;
    const uint64_t off = pa & 0xfffULL;
    if (st.bytes == 4u && off == GICD_SGIR_OFF) el2_sgi_kick(cpu, (uint32_t)v1);
    else if (st.pair && st.bytes == 4u && off + 4ULL == GICD_SGIR_OFF) el2_sgi_kick(cpu, (uint32_t)v2);
    return 1;
}

static int el2_cmdline_has(const char *needle) {
    const volatile char *p = (const volatile char *)BOOT_CMDLINE_PA;
    for (uint32_t i = 0; i < 1024u && p[i] != 0; ++i) {
        uint32_t j = 0;
        while (needle[j] != 0 && (i + j) < 1024u && p[i + j] == needle[j]) ++j;
        if (needle[j] == 0) return 1;
    }
    return 0;
}

static void el2_handle_wfx(TrapFrame *tf, uint32_t iss) {
    uint64_t cpu = el2_current_cpu();
    el2_heartbeat(cpu, tf, iss & 1u); /* before the ELR advance, so pc is the WFx itself */
    tf->elr += 4;
    g_wfx_traps[cpu]++;
    uint64_t freq = read_cntfrq();
    if (freq == 0ULL) freq = 54000000ULL;
    uint64_t start = read_cntpct();
    el2_gic_prio(cpu, start, freq);
    /* fix5: the kick scan runs in el2_leave on the way out of every EL2 entry. */
    if (g_relay_active[cpu]) {
        return;
    }

    const int is_wfe = ((iss & 1u) != 0u);
    const int is_idle_wfe = ((tf->spsr & 0xFu) != 0u) && ((tf->spsr & 0x80u) != 0u);
    /* 0 us for EL0/IRQ-enabled WFE locks, 5 us for EL1 IRQ-masked WFE, 2 ms for WFI */
    uint64_t limit = !is_wfe ? (freq / 500ULL) : (is_idle_wfe ? (freq / 200000ULL) : 0ULL);
    uint64_t next_scan = start + (freq / 5000ULL); /* fix5: an idle core scans every 200 us */

    do {
        if ((read_isr_el1() & 0x80ULL) != 0ULL) {
            g_isr_seen[cpu]++;
            return; /* Real physical IRQ arrived; let EL1 take it natively. */
        }
        if (el2_gic_needs_relay()) {
            volatile uint32_t *gicc = (volatile uint32_t *)GICC_BASE;
            const uint32_t hp = gicc[0x018 / 4] & 0x3ffu;
            if (hp >= 32u && hp < 1020u) g_spi_relays[cpu]++;
            g_relay_active[cpu] = 1u;
            g_relay_pulses[cpu]++;
            __asm__ volatile("msr hcr_el2, %0\nisb"
                             :: "r"(g_relay_hcr[cpu] | HCR_IMO | HCR_VI) : "memory");
            return;
        }
        if (limit == 0ULL) return;
        if (!is_wfe && g_idle_wfe) {
            __asm__ volatile("wfe" ::: "memory");   /* clock-gated until the next event */
        } else {
            __asm__ volatile("yield");
        }
        const uint64_t now = read_cntpct();
        g_seen[cpu] = now;
        if (now >= next_scan) {
            el2_kick_scan(cpu, now, freq);
            next_scan = now + (freq / 5000ULL);
        }
    } while ((read_cntpct() - start) < limit);
}
#endif /* TARGET_PI5 */

static void el2_setup_cpu(uint64_t cpu_id) {
    uint64_t midr = 0;
    __asm__ volatile("mrs %0, midr_el1" : "=r"(midr));
    uint64_t hcr = HCR_RW | HCR_TIDCP | HCR_TSC;
#ifdef TARGET_PI5
    /* Trap WFI & WFE so machine_idle() WFE relays GIC-400 IRQs, while el2_handle_wfx()
     * fast-paths EL0/IRQ-enabled WFE (0 us) and caps EL1 IRQ-masked WFE to 5 us! */
    hcr |= HCR_TWI | HCR_TWE; /* HCR_EL2.VM remains 0 ALWAYS */
#endif
#ifdef TARGET_PI5
    if (g_kick_on && cpu_id < MAX_CPUS) {
        volatile uint64_t *tbl = g_s2_table[cpu_id];
        for (uint32_t i = 0; i < S2_ENTRIES; ++i) tbl[i] = ((uint64_t)i << 30) | S2_BLOCK_ATTR;
        if (g_sgitrap_on) tbl[GICD_S2_L1] = (uint64_t)(uintptr_t)g_s2_gic_l2 | S2_TABLE;
        __asm__ volatile("dsb sy" ::: "memory");
        __asm__ volatile("msr vtcr_el2, %0" :: "r"(VTCR_VALUE));
        __asm__ volatile("msr vttbr_el2, %0" :: "r"((uint64_t)(uintptr_t)g_s2_table[cpu_id]));
        __asm__ volatile("isb");
        hcr |= HCR_VM;
    }
#endif
    if (cpu_id < MAX_CPUS) {
        g_relay_hcr[cpu_id] = hcr;
        g_relay_active[cpu_id] = 0u;
    }
    __asm__ volatile("msr hcr_el2, %0\nisb" :: "r"(hcr));
#ifdef TARGET_PI5
    if (g_kick_on && cpu_id < MAX_CPUS) {
        __asm__ volatile("tlbi alle1\ndsb sy\nisb" ::: "memory");
        g_seen[cpu_id] = read_cntpct();
        g_kick_at[cpu_id] = g_seen[cpu_id];
        g_in_el2[cpu_id] = 1u; /* fix5: cleared by el2_mark_el1_entry */
        g_gic_if[cpu_id] = ((volatile uint32_t *)GICD_BASE)[0x800 / 4] & 0xffu; /* ipi-bound */
        __asm__ volatile("dmb ish" ::: "memory");
        g_online[cpu_id] = 1u;
    }
#endif
#ifdef TARGET_PI5
    /* EL1PCEN|EL1PCTEN as before, plus the EL2 event stream that bounds
     * the WFE wait in el2_handle_wfx(). */
    __asm__ volatile("msr cnthctl_el2, %0"
                     :: "r"(3ULL | (g_idle_wfe ? ((1ULL << 2) | (g_idle_evnti << 4)) : 0ULL)));
#else
    __asm__ volatile("msr cnthctl_el2, %0" :: "r"(3ULL));
#endif
    __asm__ volatile("msr cntvoff_el2, %0" :: "r"(0ULL));
    __asm__ volatile("msr cptr_el2, %0" :: "r"(0x33ffULL));
    __asm__ volatile("msr vpidr_el2, %0" :: "r"(midr));
    __asm__ volatile("msr vmpidr_el2, %0" :: "r"(0x80000000ULL | cpu_id));
#ifdef TARGET_PI5
    /* Enable this core's banked GIC-400 Distributor PPI 27 (vtimer) + SGIs 0..15 & CPU interface
     * so ALL 4 Cortex-A76 cores receive live 54 MHz timer IRQs and IPIs immediately! */
    volatile uint32_t *gicd = (volatile uint32_t *)GICD_BASE;
    volatile uint32_t *gicc = (volatile uint32_t *)GICC_BASE;
    gicd[0x080 / 4] = 0xffffffffu;   /* GICD_IGROUPR0 = Group 1 (NS) */
    for (uint32_t i = 0; i < 8u; ++i) gicd[(0x400 / 4) + i] = 0u;
    gicd[0x100 / 4] = 0x0800ffffu;   /* GICD_ISENABLER0 = SGIs 0..15 + PPI 27 */
    gicc[0x008 / 4] = 3u;            /* GICC_BPR */
    gicc[0x004 / 4] = 0xffu;         /* GICC_PMR */
    gicc[0x000 / 4] = 7u;            /* GICC_CTLR = EnableGrp0 | EnableGrp1 (FIQEn=0) */
    __asm__ volatile("dsb sy\nisb" ::: "memory");
    if (cpu_id < MAX_CPUS) el2_nirq_selftest(cpu_id);
#endif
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
    if (entries_pa >= 0x40000000ULL && entries_pa < 0x200000000ULL) {
        el2_clean_poc_range(entries_pa, 0x200ULL);
        for (uint32_t i = 0; i < 32u; ++i) {
            uint64_t cd_pa = *(volatile uint64_t *)(entries_pa + (uint64_t)i * 16ULL);
            if (cd_pa >= 0x40000000ULL && cd_pa < 0x200000000ULL) {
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

void el2_handle_unhandled(TrapFrame *tf);

void el2_handle_irq(TrapFrame *tf) {
    uint64_t cpu = el2_current_cpu();
#ifdef TARGET_PI5
    g_irq_el2[cpu]++;
    el2_enter(cpu, read_cntpct());
#endif
    if (g_relay_active[cpu]) {
        /* Physical IRQ arrived during the brief IMO|VI handoff window:
         * drop IMO|VI and return to EL1 so hardware delivers the IRQ natively. */
        el2_relay_clear(cpu);
#ifdef TARGET_PI5
        el2_leave(cpu, 0u);
#endif
        return;
    }
    el2_handle_unhandled(tf);
}

static uint32_t el2_handle_sync_body(TrapFrame *tf, uint64_t esr);

/* fix5: every synchronous trap from EL1/EL0 is bracketed by el2_enter/el2_leave, so every EL2
 * entry is also a kick scan and is counted in mg/e. */
void el2_handle_sync(TrapFrame *tf) {
#ifdef TARGET_PI5
    const uint64_t cpu = el2_current_cpu();
    const uint64_t begin = read_cntpct();
    el2_enter(cpu, begin);
#endif
    uint64_t esr;
    __asm__ volatile("mrs %0, esr_el2" : "=r"(esr));
#ifdef TARGET_PI5
    const uint32_t sample = entry_sample(cpu, begin, esr, tf);
    const uint32_t was_relay_ack = el2_handle_sync_body(tf, esr);
    const uint32_t allow_spi_relay = (!was_relay_ack && ((tf->spsr & 0x80ULL) == 0ULL)) ? 1u : 0u;
    el2_leave(cpu, allow_spi_relay);
    if (sample) {
        const uint64_t end = read_cntpct();
        entry_class[cpu].ticks += end - begin;
    }
#else
    (void)el2_handle_sync_body(tf, esr);
#endif
}

static uint64_t wake_secondary(unsigned cpu, uint64_t start, uint64_t context) {
    // Entry is the release flag for both the parked and firmware-started path.
    g_cpu_ctx[cpu] = context;
    __asm__ volatile("dmb ishst" ::: "memory");
    g_cpu_entry[cpu] = start;
    __asm__ volatile("dsb ishst\ndc civac, %0\ndc civac, %1\ndsb sy"
                     :: "r"(&g_cpu_ctx[cpu]), "r"(&g_cpu_entry[cpu]) : "memory");
    uint64_t affinity = cpu;
#ifdef TARGET_PI5
    el2_flush_xnu_smp_handoff();
    affinity <<= 8; // BCM2712 numbers cores in Aff1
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

static uint64_t handle_power_call(const TrapFrame *frame) {
    unsigned reserved = MAX_CPUS;
#ifdef TARGET_PI5
    if (g_wd_on) reserved = WD_CPU;
#endif
    struct power_call call = power_request(frame->x[0], frame->x[1], MAX_CPUS, reserved);
    switch (call.action) {
    case Wake: return wake_secondary(call.value, frame->x[2], frame->x[3]);
    case PowerDown: return psci_smc4(call.value, 0, 0, 0);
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

static uint32_t el2_handle_sync_body(TrapFrame *tf, uint64_t esr) {
    uint64_t far = 0;
    __asm__ volatile("mrs %0, far_el2" : "=r"(far));
    uint32_t ec  = (uint32_t)((esr >> 26) & 0x3f);
    uint32_t iss = (uint32_t)(esr & 0x1ffffff);

#ifdef TARGET_PI5
    if (ec == 0x01u) {
        el2_handle_wfx(tf, iss);
        return 0u;
    }
    if (ec == 0x24u && el2_gicd_write(tf, esr, far)) {
        return 0u; /* ipi-bound: emulated GICD write */
    }
    if ((ec == 0x20u || ec == 0x24u) && el2_s2_fault(tf)) {
        return 0u; /* kick: the instruction is retried */
    }
#endif

    if (ec == 0x18u) {
        uint32_t is_read = iss & 1u;
        uint32_t rt      = (iss >> 5) & 31u;
        if (report(RegisterAccess)) {
            uart_puts("[EL2 SYSREG] ");
            uart_puts(is_read ? "MRS " : "MSR ");
            uart_hex(iss); uart_puts(" @ "); uart_hex(tf->elr); uart_puts("\n");
        }
        if (is_read && rt < 31) tf->x[rt] = 0;
        tf->elr += 4;
        return 0u;
    }

    if (ec == 0x16u || ec == 0x17u) {
        uint64_t fid = tf->x[0];
        uint32_t was_relay_ack = 0u;
        if (fid == PECTIN_HVC_TIMER_RELAY_ACK) {
#ifdef TARGET_PI5
            if (g_relay_active[el2_current_cpu()]) g_ack_relay[el2_current_cpu()]++;
            else g_ack_native[el2_current_cpu()]++;
#endif
            el2_relay_clear(el2_current_cpu());
            tf->x[0] = 0ULL;
            was_relay_ack = 1u;
#ifdef TARGET_PI5
        } else if (ec == 0x16u && (fid == PECTIN_HVC_LATENCY_COUNTS ||
                                  fid == PECTIN_HVC_LATENCY_FAMILY)) {
            latency_counts(tf);
            if (fid == PECTIN_HVC_LATENCY_FAMILY) latency_top(tf);
        } else if (ec == 0x16u && fid == PECTIN_HVC_CLASS_COUNTS) {
            class_counts(tf);
#endif
        } else if (fid == PECTIN_HVC_SPI_RELAY_SET) {
#ifdef TARGET_PI5
            const uint32_t intid = (uint32_t)tf->x[1];
            const uint32_t en = (uint32_t)tf->x[2];
            if (intid >= 32u && intid < (SPI_RELAY_WORDS * 32u)) {
                const uint32_t w = intid >> 5;
                const uint32_t bit = 1u << (intid & 31u);
                if (en) {
                    if ((g_spi_relay_mask[w] & bit) == 0u) {
                        g_spi_relay_mask[w] |= bit;
                        g_spi_relay_count++;
                    }
                    /* Route this SPI to all online XNU CPUs (GIC-400 1-N model) so any
                     * idle core in WFI/EL2 delivers it immediately without waiting for CPU0. */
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
                } else {
                    if ((g_spi_relay_mask[w] & bit) != 0u) {
                        g_spi_relay_mask[w] &= ~bit;
                        if (g_spi_relay_count) g_spi_relay_count--;
                    }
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
        if (ec == 0x17u) tf->elr += 4;
        return was_relay_ack;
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

/* fix5: this CPU leaves EL2 for macOS for the first time: start its silence clock. */
static void el2_mark_el1_entry(uint64_t cpu) {
#ifdef TARGET_PI5
    if (cpu < MAX_CPUS) {
        const uint64_t now = read_cntpct();
        g_seen[cpu] = now;
        g_exit_at[cpu] = now;
        g_in_el2[cpu] = 0u;
    }
#else
    (void)cpu;
#endif
}

#ifdef TARGET_PI5
/* fix5: start the EL2 watchdog on WD_CPU through firmware PSCI, before XNU runs. With cpus=3 XNU
 * never asks for that CPU (and el2_handle_sync refuses it if it does). */
static void el2_start_watchdog(void) {
    const uint64_t t = WD_CPU;
    g_cpu_ctx[t] = 0ULL;
    __asm__ volatile("dmb ishst" ::: "memory");
    g_cpu_entry[t] = WD_ENTRY_MAGIC;
    __asm__ volatile("dc civac, %0\ndc civac, %1\ndsb sy"
                     :: "r"(&g_cpu_ctx[t]), "r"(&g_cpu_entry[t]) : "memory");
    const uint64_t rc = psci_smc4(CPU_ON64, t << 8, (uint64_t)(uintptr_t)el2_secondary_trampoline, t);
    __asm__ volatile("sev" ::: "memory");
    uart_puts("[EL2 WD] PSCI_CPU_ON watchdog cpu="); uart_dec(t);
    uart_puts(" rc="); uart_hex(rc); uart_puts("\n");
    if (rc != 0ULL && rc != (uint64_t)-4LL) g_wd_on = 0u;
}
#endif

void el2_secondary_main(uint64_t cpu_id) {
    if (cpu_id >= MAX_CPUS) { for (;;) __asm__ volatile("wfe"); }
    while (g_cpu_entry[cpu_id] == 0) {
        __asm__ volatile("wfe" ::: "memory");
    }
    __asm__ volatile("dmb ish" ::: "memory");
    uint64_t entry = g_cpu_entry[cpu_id];
    uint64_t ctx   = g_cpu_ctx[cpu_id];
#ifdef TARGET_PI5
    if (entry == WD_ENTRY_MAGIC) {
        el2_watchdog_main(cpu_id); /* never returns */
    }
#endif
    el2_setup_cpu(cpu_id);
    uart_puts("[EL2 SMP] Secondary CPU online -> EL1 cpu="); uart_hex(cpu_id);
#ifdef TARGET_PI5
    el2_enable_icache();
#endif
    uart_puts("\n");
    el2_mark_el1_entry(cpu_id);
    enter_el1_kernel(entry, ctx);
}

void el2_main(uintptr_t port) {
#ifdef TARGET_PI5
    if (port == UART_BASE || port == UART10_BASE) console_base = port;
    verbose_uart = console_base && el2_cmdline_has(" serial=3");
#else
    (void)port;
#endif
    for (int i = 0; i < MAX_CPUS; ++i) {
        g_cpu_entry[i]    = 0ULL;
        g_cpu_ctx[i]      = 0ULL;
        g_relay_hcr[i]    = 0ULL;
        g_relay_active[i] = 0u;
        g_relay_pulses[i] = 0ULL;
#ifdef TARGET_PI5
        g_wfx_traps[i]    = 0ULL;
        g_hb_next[i]      = 0ULL;
#endif
    }
#ifdef TARGET_PI5
    /* .bss is zeroed by _start, so the fix3 counters and tables start at 0. */
    g_kick_on = el2_cmdline_has("pi5_kick=0") ? 0u : 1u;
    g_prio_on = el2_cmdline_has("pi5_prio=0") ? 0u : 1u;
    g_nirq_test = el2_cmdline_has("pi5_nirqtest=1");
    g_wd_on = (g_kick_on && el2_cmdline_has("pi5_wd=1")) ? 1u : 0u;
    g_sgitrap_on = (g_kick_on && !el2_cmdline_has("pi5_sgitrap=0")) ? 1u : 0u;
    if (g_sgitrap_on) el2_s2_gic_tables_init();
    g_idle_wfe = el2_cmdline_has("pi5_idle_wfe=0") ? 0u : 1u;
    {
        uint64_t f = 0ULL;
        __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(f));
        g_idle_evnti = el2_idle_evnti(f ? f : 54000000ULL);
    }
    if (g_wd_on && !el2_cmdline_has("cpus=3")) {
        uart_puts("[pectin:el2] watchdog off (pi5_wd=1 requires cpus=3)\n");
        g_wd_on = 0u;
    }
#endif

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
    uart_puts("[pectin:el2] gic-prio="); uart_puts(g_prio_on ? "on" : "off");
    uart_puts(" stage2-kick="); uart_puts(g_kick_on ? "on" : "off");
    uart_puts(" kick-stale-ms="); uart_dec(1000ULL / KICK_STALE_DIV);
    uart_puts(" wd="); uart_puts(g_wd_on ? "cpu3" : "off");
    uart_puts(" nirqtest="); uart_puts(g_nirq_test ? "on" : "off");
    uart_puts(" sgitrap="); uart_puts(g_sgitrap_on ? "on" : "off");
    uart_puts(" idle-wfe="); uart_puts(g_idle_wfe ? "on" : "off");
    uart_puts(" evnti="); uart_dec(g_idle_evnti);
    uart_puts(" uart="); uart_puts(verbose_uart ? "verbose" : "quiet"); uart_puts("\n");
#endif
    el2_setup_cpu(0);
#ifdef TARGET_PI5
    if (g_wd_on) el2_start_watchdog();
#endif

    uart_puts("[pectin:el2] Entering macOS 27.2.1 (26B131) EL1 @ ");
    uart_hex(KERNEL_ENTRY_PA);
    uart_puts(" boot_args="); uart_hex(BOOT_ARGS_PA);
#ifdef TARGET_PI5
    uart_puts(" cpu=0");
    el2_enable_icache();
#endif
    uart_puts("\n");
    uart_puts("============================================================\n");

    el2_mark_el1_entry(0);
    enter_el1_kernel(KERNEL_ENTRY_PA, BOOT_ARGS_PA);
}

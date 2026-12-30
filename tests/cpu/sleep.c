// A guest for the production EL2 shim on QEMU's virt machine, in the place of
// XNU. It turns cores off and on and suspends until the real-time clock wakes it.
#include "power.h"
#include "sleep.h"
#include <stdint.h>

enum { Cores = 4, WakeLine = 34, OtherLine = 50, Usb0 = 160 + 31, Usb1 = 160 + 36, PowerKey = 276, Cycles = 200 };
#define GIC   ((volatile uint32_t *)0x08000000)
#define CLOCK ((volatile uint32_t *)0x09010000) // PL031: data, match, load, control, mask, raw, masked, clear
#define POWER ((volatile uint32_t *)0x5f000000) // memory in place of the power manager
#define WAKE_SOURCE 0x77770009ULL
#define WAKE_TAKE   0x7777000aULL
#define WAKE_EARLY  0x7777000bULL
#define CONTEXT     0x1122334455667788ULL

// Execution starts here, for every core and after every suspend.
__asm__(".section .entry,\"ax\"\n.global _start\n_start:\n"
        "mrs x1, mpidr_el1\nand x1, x1, #0xff\nadr x2, stacks\nadd x3, x1, #1\n"
        "add x2, x2, x3, lsl #12\nmov sp, x2\nb start\n"
        ".bss\n.balign 16\nstacks: .skip 4 * 4096\n.text\n");
extern void _start(void);

// Each ends one sleep while the clock is off and the others stay silent.
static const unsigned lines[] = {Usb0, Usb1, PowerKey};
enum { Lines = sizeof(lines) / sizeof(*lines) };

static volatile uint32_t arrivals[Cores], stay_on[Cores], suspends;
static volatile uint64_t suspended_at;

static uint64_t hvc(uint64_t id, uint64_t a, uint64_t b, uint64_t c) {
    register uint64_t x0 __asm__("x0") = id;
    register uint64_t x1 __asm__("x1") = a;
    register uint64_t x2 __asm__("x2") = b;
    register uint64_t x3 __asm__("x3") = c;
    __asm__ volatile("hvc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) :: "memory");
    return x0;
}

static uint64_t ticks(void) {
    uint64_t v;
    __asm__ volatile("isb\nmrs %0, cntpct_el0" : "=r"(v));
    return v;
}

static uint64_t frequency(void) {
    uint64_t v;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v));
    return v;
}

static _Noreturn void finish(const char *text, unsigned line) {
    volatile uint32_t *uart = (volatile uint32_t *)0x09000000;
    while (*text) *uart = (uint32_t)*text++;
    if (line) {
        for (unsigned unit = 1000; unit; unit /= 10) *uart = '0' + line / unit % 10;
    }
    *uart = '\n';
    for (;;) __asm__ volatile("wfe");
}
#define CHECK(x) do { if (!(x)) finish("FAIL sleep.c:", __LINE__); } while (0)

static void check_reset_state(uint64_t context, uint64_t expected) {
    uint64_t level, masks, control;
    __asm__ volatile("mrs %0, CurrentEL\nmrs %1, daif\nmrs %2, sctlr_el1" : "=r"(level), "=r"(masks), "=r"(control));
    CHECK(context == expected && level == 4 && masks == 0x3c0 && !(control & 1));
}

static void turn_on(unsigned core) {
    const uint32_t before = arrivals[core];
    CHECK(hvc(CPU_ON64, core, (uintptr_t)_start, CONTEXT + core) == 0);
    const uint64_t begin = ticks();
    while (arrivals[core] == before) CHECK(ticks() - begin < 5 * frequency());
}

static _Noreturn void suspend(void) {
    ++suspends;
    suspended_at = ticks();
    hvc(SYSTEM_SUSPEND64, (uintptr_t)_start, CONTEXT, 0);
    finish("FAIL suspend returned", 0);
}

static void first_boot(void) {
    // The shim calls firmware for the first start of a core and parks it afterwards.
    for (unsigned i = 0; i < Cycles; ++i)
        for (unsigned core = 1; core < Cores; ++core) turn_on(core);
    CHECK(hvc(CPU_OFF, 0, 0, 0) == PSCI_DENIED);
    CHECK(hvc(WAKE_SOURCE, 27, 1, 0) == (uint64_t)-2 && hvc(WAKE_SOURCE, 512, 1, 0) == (uint64_t)-2);
    CHECK(hvc(WAKE_SOURCE, WakeLine, 1, 0) == 0);
    CHECK(hvc(WAKE_TAKE, WakeLine, 0, 0) == 0);

    stay_on[2] = 1;
    turn_on(2);
    CHECK(hvc(SYSTEM_SUSPEND64, (uintptr_t)_start, CONTEXT, 0) == PSCI_DENIED);
    CHECK(hvc(CPU_ON64, 2, (uintptr_t)_start, CONTEXT) == PSCI_ALREADY_ON);
    stay_on[2] = 0;

    // The watchdog stops and starts again in full. One that is off stays off.
    POWER[WatchdogControl] = 0x122;
    CHECK(pause_watchdog(POWER) == 0x20 && POWER[WatchdogControl] == 0x5a000102);
    resume_watchdog(POWER, 0x20);
    CHECK(POWER[WatchdogControl] == 0x5a000122 && POWER[WatchdogCountdown] == 0x5a0f0000);
    POWER[WatchdogControl] = 0x102;
    POWER[WatchdogCountdown] = 1;
    CHECK(pause_watchdog(POWER) == 0);
    resume_watchdog(POWER, 0);
    CHECK(POWER[WatchdogControl] == 0x102 && POWER[WatchdogCountdown] == 1);
    POWER[WatchdogControl] = 0x122;

    // Neither another interrupt nor a leftover software interrupt may wake.
    volatile uint8_t *targets = (volatile uint8_t *)GIC + 0x800;
    targets[WakeLine] = targets[OtherLine] = 1; // core 0, as the kernel routes them
    for (unsigned i = 0; i < Lines; ++i) {
        targets[lines[i]] = 1;
        CHECK(hvc(WAKE_SOURCE, lines[i], 1, 0) == 0);
    }
    GIC[0x100/4 + OtherLine/32] = 1u << (OtherLine % 32);
    GIC[0x200/4 + OtherLine/32] = 1u << (OtherLine % 32);
    GIC[0xf00/4] = 2u << 24 | 3;
    CHECK(!(GIC[0x100/4 + WakeLine/32] & 1u << (WakeLine % 32)));
    CLOCK[1] = CLOCK[0] + 2;
    CLOCK[4] = 1;
    suspend();
}

void start(uint64_t context) {
    uint64_t core;
    __asm__ volatile("mrs %0, mpidr_el1" : "=r"(core));
    core &= 0xff;
    if (core) {
        check_reset_state(context, CONTEXT + core);
        ++arrivals[core];
        while (stay_on[core]) {}
        hvc(CPU_OFF, 0, 0, 0);
        finish("FAIL a core did not turn off", 0);
    }
    if (!suspends) first_boot();

    check_reset_state(context, CONTEXT);
    CHECK(CLOCK[5] == 1); // the clock had reached its alarm
    if (suspends == 1) CHECK(ticks() - suspended_at > frequency() / 2);
    CHECK(POWER[WatchdogControl] == 0x5a000122 && POWER[WatchdogCountdown] == 0x5a0f0000);
    POWER[WatchdogCountdown] = 1;
    CHECK(hvc(WAKE_TAKE, OtherLine, 0, 0) == 0);
    if (suspends >= 2 && suspends < 2 + Lines) {
        const unsigned line = lines[suspends - 2];
        CHECK(hvc(WAKE_TAKE, WakeLine, 0, 0) == 0);
        CHECK(hvc(WAKE_TAKE, line, 0, 0) == 1 && hvc(WAKE_TAKE, line, 0, 0) == 0);
        CHECK(GIC[0x200/4 + line/32] & 1u << (line % 32)); // the event is left for the kernel
        GIC[0x280/4 + line/32] = 1u << (line % 32);
    } else if (suspends == 2 + Lines) { // ended by an early event, with no line pending
        CHECK(hvc(WAKE_TAKE, Usb1, 0, 0) == 1 && hvc(WAKE_TAKE, Usb1, 0, 0) == 0);
    } else {
        CHECK(hvc(WAKE_TAKE, WakeLine, 0, 0) == 1 && hvc(WAKE_TAKE, WakeLine, 0, 0) == 0);
    }
    CHECK(GIC[0x100/4 + OtherLine/32] == 1u << (OtherLine % 32)); // enabled as before
    CHECK(GIC[0x200/4 + OtherLine/32] & 1u << (OtherLine % 32));  // and not lost
    for (unsigned i = 1; i < Cores; ++i) turn_on(i);
    if (suspends <= Lines) {
        const unsigned line = lines[suspends - 1];
        CLOCK[4] = 0;
        GIC[0x200/4 + line/32] = 1u << (line % 32);
        suspend();
    }
    if (suspends == 1 + Lines) {
        CLOCK[4] = 0;
        hvc(WAKE_EARLY, Usb1, 1, 0);
        suspend();
    }
    // One that is taken back, as when macOS cancels a sleep, does not count.
    hvc(WAKE_EARLY, Usb1, 1, 0);
    hvc(WAKE_EARLY, 0, 0, 0);
    CLOCK[4] = 1;
    // The alarm is still pending, so these end at once. They show that no stack is used up.
    if (suspends < Cycles) suspend();
    finish("PASS core off, suspend and wake", 0);
}

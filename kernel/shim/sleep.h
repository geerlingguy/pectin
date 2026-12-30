#pragma once
#include <stdint.h>

// The GIC-400 while the board sleeps, in 32-bit words of its distributor.
// Power stays on, so only the enable bits have to be kept. Word 0 is banked
// for each CPU and holds software and private interrupts. The others are shared.
enum {
    SleepWords = 512 / 32, // the 480 shared interrupts of the BCM2712 at most
    EnableSet = 0x100 / 4, EnableClear = 0x180 / 4, PendingSet = 0x200 / 4,
    SoftwarePendingClear = 0xf10 / 4
};

typedef uint32_t LineSet[SleepWords];

static inline void set_line(LineSet set, unsigned line, int on) {
    const uint32_t bit = 1u << (line % 32);
    if (on) set[line / 32] |= bit;
    else set[line / 32] &= ~bit;
}

static inline int has_lines(const LineSet set) {
    for (unsigned i = 0; i < SleepWords; ++i)
        if (set[i]) return 1;
    return 0;
}

// A real power-off loses these too. Left pending, they would end every WFI.
static inline void drop_software_interrupts(volatile uint32_t *bank) {
    for (unsigned i = 0; i < 4; ++i) bank[SoftwarePendingClear + i] = UINT32_MAX;
}

// Leave only the wake sources enabled. Everything else stays pending for later.
static inline void quiet_interrupts(volatile uint32_t *bank, const LineSet wake, LineSet saved) {
    for (unsigned i = 0; i < SleepWords; ++i) {
        saved[i] = bank[EnableSet + i];
        bank[EnableClear + i] = ~wake[i];
        bank[EnableSet + i] = wake[i];
    }
    drop_software_interrupts(bank);
}

static inline void restore_interrupts(volatile uint32_t *bank, const LineSet saved) {
    for (unsigned i = 0; i < SleepWords; ++i) {
        bank[EnableClear + i] = ~saved[i];
        bank[EnableSet + i] = saved[i];
    }
}

// The power manager's watchdog counts on while no core can refill it. See platform/bcm2712/watchdog.hpp.
enum {
    WatchdogControl = 0x1c / 4, WatchdogCountdown = 0x24 / 4,
    WatchdogPassword = 0x5a000000, WatchdogAction = 0x30, WatchdogLimit = 15 << 16
};

static inline void set_watchdog_action(volatile uint32_t *power, uint32_t action) {
    power[WatchdogControl] = WatchdogPassword | (power[WatchdogControl] & 0xffffff & ~WatchdogAction) | action;
}

// Returns what the watchdog does at zero, or 0 if it is off.
static inline uint32_t pause_watchdog(volatile uint32_t *power) {
    const uint32_t action = power[WatchdogControl] & WatchdogAction;
    if (action) set_watchdog_action(power, 0);
    return action;
}

static inline void resume_watchdog(volatile uint32_t *power, uint32_t action) {
    if (!action) return;
    power[WatchdogCountdown] = WatchdogPassword | WatchdogLimit;
    set_watchdog_action(power, action);
}

// The first pending wake source, or 0.
static inline unsigned wake_line(volatile uint32_t *bank, const LineSet wake) {
    for (unsigned i = 0; i < SleepWords; ++i) {
        const uint32_t pending = bank[PendingSet + i] & wake[i];
        if (pending) return i * 32 + (unsigned)__builtin_ctz(pending);
    }
    return 0;
}

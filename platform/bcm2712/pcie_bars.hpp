#pragma once

#include <stdint.h>

// Base address register sizing and assignment for endpoints behind the
// external PCIe1 root port (PCI Local Bus 3.0 section 6.2.5.1).
namespace pectin::platform::pcie {

struct Bar {
    uint8_t function;
    uint8_t index;    // 0..5, or 6 for an unused slot
    bool wide;        // 64-bit memory BAR (occupies index and index + 1)
    bool prefetch;
    uint64_t size;    // 0 when not implemented
    uint64_t address; // assigned PCI bus address
};

// Decode the value read back after writing all ones. `low` is the low
// dword readback, `high` the upper dword readback for a 64-bit BAR.
// I/O BARs report no size: BCM2712 has no I/O space.
constexpr Bar decode_bar(uint8_t function, uint8_t index, uint32_t original, uint32_t low,
                         uint32_t high) noexcept {
    Bar bar{function, index, false, false, 0, 0};
    if (original & 1) return bar;
    bar.wide = ((original >> 1) & 3) == 2;
    bar.prefetch = (original & 8) != 0;
    const uint64_t mask = (uint64_t(bar.wide ? high : 0xffffffffu) << 32) | (low & ~0xfu);
    if (!(low & ~0xfu) && !(bar.wide && high)) return bar;
    bar.size = ~mask + 1;
    return bar;
}

// Assign memory BARs from [base, limit] in descending size order so every
// BAR stays naturally aligned without gaps between large ones. Returns the
// first address after the last assignment, or 0 when the window is too small.
inline uint64_t assign_bars(Bar *bars, unsigned count, uint64_t base, uint64_t limit) noexcept {
    for (unsigned i = 1; i < count; ++i)
        for (unsigned j = i; j && bars[j - 1].size < bars[j].size; --j) {
            const Bar t = bars[j - 1];
            bars[j - 1] = bars[j];
            bars[j] = t;
        }
    uint64_t next = base;
    for (unsigned i = 0; i < count; ++i) {
        auto &bar = bars[i];
        if (!bar.size) continue;
        const uint64_t aligned = (next + bar.size - 1) & ~(bar.size - 1);
        if (aligned < next || aligned + bar.size - 1 > limit) return 0;
        bar.address = aligned;
        next = aligned + bar.size;
    }
    return next;
}

// Type 1 header Memory Base/Limit (offset 20h) covering [base, limit] at
// 1 MiB granularity.
constexpr uint32_t bridge_memory_window(uint64_t base, uint64_t limit) noexcept {
    return (uint32_t(limit) & 0xfff00000u) | (uint32_t(base >> 16) & 0xfff0u);
}

} // namespace pectin::platform::pcie

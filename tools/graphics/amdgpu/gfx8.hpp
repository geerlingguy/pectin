#pragma once
// Graphics-engine (GFX8 / GCN 4) bring-up for pectin-amdgpu: command processor
// firmware, the GFX ring and its tests. Everything the GPU touches lives in the
// VRAM aperture, so none of this needs bus mastering, a GART or interrupts.
#include <cstdint>

namespace pectin::amdgpu {

struct Bus {
    void *cookie;
    uint32_t (*rd)(void *cookie, uint32_t reg);
    void (*wr)(void *cookie, uint32_t reg, uint32_t value);
    volatile uint8_t *vram; // CPU view of the VRAM BAR, starting at the MC frame-buffer base
    uint64_t vramSize;      // bytes visible through the BAR
};

// Prints the GRBM, CP, RLC and memory-controller state. Reads registers only.
void gfx_status(const Bus &bus);

// Loads RLC, PFP, CE and ME microcode from `fwDir` (files `<chip>_rlc.bin`,
// `<chip>_pfp.bin`, `<chip>_ce.bin`, `<chip>_me.bin` from linux-firmware's
// amdgpu directory), starts the GFX ring in VRAM and runs three tests: a
// scratch-register write, a WRITE_DATA to memory and an end-of-pipe fence.
// Returns 0 when all three pass.
int gfx_ring_test(const Bus &bus, const char *fwDir, const char *chip);

} // namespace pectin::amdgpu

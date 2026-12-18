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
    uint16_t deviceId;      // PCI device and revision IDs: pick the SMC firmware variant
    uint8_t revision;
};

// Prints the GRBM, CP, RLC and memory-controller state. Reads registers only.
void gfx_status(const Bus &bus);

// Loads the graphics microcode from `fwDir` (linux-firmware's amdgpu files:
// `<chip>_rlc.bin`, `_pfp`, `_ce`, `_me`, `_mec` and the SMC image), starts
// the GFX ring in VRAM and runs the ring and shader tests. By default the SMC
// is started and the SMU loads the microcode, as Linux does on Polaris;
// `direct` writes it through the CP's own ports instead (amdgpu 4.14's
// fw_load_type=0). Returns 0 when every test passes.
int gfx_ring_test(const Bus &bus, const char *fwDir, const char *chip, bool direct);

// Brings the GFX ring up as gfx_ring_test does, then runs a kernel compiled by
// pectin-aco (`path`, a PACO file) and checks its results. `check` names the
// kernel's checks; "fill-buffer" runs Pectin's pectin_fill_buffer kernel over
// several byte ranges and compares every byte. Returns 0 when all pass.
int gfx_run_kernel(const Bus &bus, const char *fwDir, const char *chip, bool direct, const char *path,
                   const char *check);

} // namespace pectin::amdgpu

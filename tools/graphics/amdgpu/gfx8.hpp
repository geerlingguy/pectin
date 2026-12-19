#pragma once
// Graphics-engine (GFX8 / GCN 4) bring-up for pectin-amdgpu: command processor
// firmware, the GFX ring and its tests. Everything the GPU touches lives in the
// VRAM aperture, so none of this needs bus mastering, a GART or interrupts.
#include <cstdint>

struct pectin_pm_host;

namespace pectin::amdgpu {

struct Bus {
    void *cookie;
    uint32_t (*rd)(void *cookie, uint32_t reg);
    void (*wr)(void *cookie, uint32_t reg, uint32_t value);
    volatile uint8_t *vram; // CPU view of the VRAM BAR, starting at the MC frame-buffer base
    uint64_t vramSize;      // bytes visible through the BAR
    uint16_t deviceId;      // PCI device and revision IDs: pick the SMC firmware variant
    uint8_t revision;
    // Set for a client of the kernel's PectinPolarisAccelerator, which needs
    // no root: rd and wr are null, and work goes through the kernel's ring.
    uint32_t (*submit)(void *cookie, uint64_t ib, uint32_t dwords) = nullptr; // fence value, 0 on failure
    bool (*wait)(void *cookie, uint32_t fence) = nullptr;
    uint64_t fbMc = 0; // MC address of aperture offset 0
    uint64_t area = 0; // aperture offset of the 4 MiB client area
    // gfx_init: when set, power management (Linux SMU7 powerplay, pm/) is
    // enabled right after the SMU loads the microcode, as amdgpu orders it.
    const pectin_pm_host *pm = nullptr;
};

// Polaris 10/20/30 (RX 470/480/570/580/590): 4 shader engines, 256-bit memory.
// Everything else this tool knows is Polaris 11 (RX 460/560).
inline bool is_polaris10(uint16_t deviceId) { return deviceId == 0x67df || deviceId == 0x6fdf; }
inline const char *firmware_chip(uint16_t deviceId) { return is_polaris10(deviceId) ? "polaris10" : "polaris11"; }

// What gfx_init hands to PectinPolarisAccelerator (its HANDOFF selector).
struct Handoff {
    uint64_t ringOffset, ringDwords, wptr, fenceOffset, fence, fbMc, clientOffset, clientBytes;
    uint64_t gartMc, gartTableOffset, gartPages; // VM context 0 page table (aperture offset)
};

// Prints the GRBM, CP, RLC and memory-controller state. Reads registers only.
void gfx_status(const Bus &bus);
void print_thermal(const Bus &bus);
int gpu_temperature(const Bus &bus); // degrees C, -1 if no valid reading
bool dpm_running(const Bus &bus);    // the SMC runs power management (gfx-init set it up)
int set_fan_percent(const Bus &bus, uint32_t pct);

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

// Brings the GPU up as gfx_ring_test does (without the tests) and fills in
// what the kernel needs to take over the ring. Returns 0 on success.
int gfx_init(const Bus &bus, const char *fwDir, const char *chip, bool direct, Handoff &out);

// Runs a PACO kernel's checks through the kernel's ring as an ordinary
// client (bus.submit set). Returns 0 when all pass.
int gfx_client_run_kernel(const Bus &bus, const char *path, const char *check);

} // namespace pectin::amdgpu

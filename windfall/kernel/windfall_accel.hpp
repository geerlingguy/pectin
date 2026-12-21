// SPDX-License-Identifier: MIT
#pragma once
/* The kernel half of Windfall: PectinPolarisAccelerator, which owns an AMD
 * Polaris (GFX8) card's GFX ring for every process on the host.
 *
 * pectin-amdgpu (as root) posts the card, loads its firmware through the SMU,
 * starts the GFX ring in VRAM and hands the ring to this service. From then
 * on any process can open its user client, map the VRAM aperture and submit
 * indirect buffers it wrote there; the kernel owns the ring and the register
 * BAR. Clients run in VMID 0 with physical VRAM access and can reach the host
 * memory mapped into the GPU's MC space, and any client can hang the GPU:
 * treat the service as root-equivalent (the card is only on test setups).
 *
 * The user-client interface is windfall/include/windfall_abi.h.
 *
 * Each host compiles this file into its own kernel image and provides
 * windfall_host_impl.hpp next to its glue (see windfall_host.hpp for what it
 * must define): the KPI layer, DMA facts, and which optional parts it builds.
 */

#include "windfall_host_impl.hpp"

namespace windfall {

// What the host knows about the card when it publishes the service.
struct Card {
    IOService *nub;          // the GPU's PCI nub; the service attaches under it
    uint64_t vramCpu;        // CPU physical address of the VRAM aperture (BAR0)
    uint64_t vramBytes;      // and its size
    uint64_t regsCpu;        // CPU physical address of the register BAR (BAR5)
    uint32_t regsBytes;
    uint32_t vramMiB;        // CONFIG_MEMSIZE; 0 for a card not posted yet (HANDOFF reads it again)
    uint16_t device;         // PCI device and revision: they pick the model name
    uint8_t revision;
    uint32_t subsystem;      // subsystem vendor | subsystem << 16 (IDS)
    IOMemoryDescriptor *rom; // a copy of the option ROM the service keeps (WF_MAP_ROM), or null
    uint32_t romBytes;
    uint64_t hostPa;         // host RAM reserved for the GPU (WF_CAP_HOST_WINDOW): CPU physical address
    uint64_t hostBytes;      // and size; 0 when there is none
};

void publish(const Card &card) noexcept;

#if WF_HOST_CAPS & WF_CAP_CURSOR_FLIP
// CRTC0's hardware cursor, for a host display that does not copy its screen to the card: the w x h premultiplied
// BGRA pixels at px (stride bytes per row, up to 128 x 128) with their top-left at x, y; px nullptr hides it. ctx is
// the accelerator, as the host's mirror() got it.
void hw_cursor(void *ctx, const uint8_t *px, uint32_t stride, uint32_t w, uint32_t h, int32_t x, int32_t y) noexcept;
// Show scanout buffer SLOT (0 to 2: VRAM +16 MiB + 8 MiB * slot) on CRTC0 from the next vertical blank.
void flip(void *ctx, uint32_t slot) noexcept;
#endif

} // namespace windfall

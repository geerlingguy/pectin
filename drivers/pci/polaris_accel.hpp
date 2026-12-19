#pragma once
/* PectinPolarisAccelerator: the kernel side of Metal compute on an AMD Polaris
 * (GFX8) card behind PCIe1.
 *
 * pectin-amdgpu gfx-init (root, user space) loads the GPU firmware and starts
 * the GFX ring in VRAM, then hands the ring to this service. From then on any
 * process can open PectinPolarisUserClient, map the VRAM aperture and submit
 * indirect buffers (IBs) it wrote there. The kernel owns the ring and the
 * register BAR: apps never map registers. Any client can hang the GPU, and as
 * clients run in VMID 0 with physical VRAM access they could also rewrite the
 * GART table in VRAM and so reach any host memory: treat the accelerator as a
 * root-equivalent device (as the card is only on test setups).
 *
 * externalMethod selectors (scalars only):
 *   0 INFO:    out[0] ring ready, [1] VRAM aperture bytes, [2] VRAM MiB,
 *              [3] MC address of aperture offset 0, [4] client area offset,
 *              [5] client area bytes, [6] last fence value
 *   1 SUBMIT:  in[0] IB MC address, in[1] IB dwords -> out[0] fence value
 *   2 WAIT:    in[0] fence value, in[1] timeout in microseconds -> out[0] last fence
 *              (kIOReturnTimeout when not reached). Invalidates the HDP read
 *              cache, so CPU reads of VRAM afterwards see what the GPU wrote.
 *   3 HANDOFF: root only. in[0] ring aperture offset, [1] ring dwords (power of
 *              two), [2] current write pointer, [3] fence aperture offset,
 *              [4] last fence value, [5] MC address of aperture offset 0,
 *              [6] client area offset, [7] client area bytes; optional
 *              [8] GART MC address, [9] GART table aperture offset, [10] entries
 *   4 ALLOC:   in[0] bytes, optional in[1] flags -> out[0] VRAM offset of a
 *              block (64 KiB granules), the client's until FREE or it closes.
 *              Without flags the block is in the client area (CPU-visible
 *              through the aperture); flag 1 puts it in the VRAM above the
 *              aperture, up to 16 MiB below the top: GPU-only memory
 *   5 FREE:    in[0] VRAM offset ALLOC returned
 *   6 HOSTALLOC: in[0] bytes (up to 32 MiB) -> out[0] GPU (MC) address of
 *              contiguous host memory mapped through the GART, out[1] index.
 *              Needs a HANDOFF with the GART inputs.
 *   7 HOSTFREE: in[0] index
 * A new HANDOFF forgets all VRAM allocations.
 * clientMemoryForType(0): the VRAM aperture, write-combined.
 * clientMemoryForType(index + 1): host memory, write-combined; with 0x100
 * added, cacheable (the client cleans and invalidates around GPU use).
 */

#include "vma2_kpi.hpp"

namespace pectin::pci::polaris {

// Publishes the accelerator under `nub` (the GPU's PCIe1 nub). `vramCpu` and
// `regsCpu` are CPU physical addresses of the VRAM aperture and register BAR;
// device and revision are the GPU's PCI IDs (they pick the model name).
void publish(IOService *nub, uint64_t vramCpu, uint64_t vramBytes, uint64_t regsCpu, uint32_t regsBytes,
             uint32_t vramMiB, uint16_t device, uint8_t revision) noexcept;

} // namespace pectin::pci::polaris

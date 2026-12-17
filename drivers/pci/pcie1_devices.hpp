#pragma once
/* Generic publisher for endpoints behind the external PCIe1 root port.
 *
 * NVMe controllers are claimed by the native block driver. Anything else
 * (GPUs, NICs, USB controllers) gets its memory BARs assigned inside
 * outbound window 0 and an IOPCIDevice nub, so it shows up in ioreg and
 * System Information. No driver is bound and bus mastering stays off.
 */

#include "vma2_kpi.hpp"

namespace pectin::pci {

// Call after the PCIe1 link is up and inbound DMA is configured.
// Returns the number of functions published.
unsigned publish_pcie1(MmioRegion &rc, uint8_t link_gen, uint8_t link_width) noexcept;

} // namespace pectin::pci

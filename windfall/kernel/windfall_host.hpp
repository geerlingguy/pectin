// SPDX-License-Identifier: MIT
#pragma once
/* What a host provides to windfall_accel.cpp, in a header named
 * windfall_host_impl.hpp on its include path. This file only documents it.
 *
 * Macros:
 *   WF_HOST_CAPS        WF_CAP_* bits (windfall_abi.h) this host builds and
 *                       reports in INFO. Code for a bit that is off is not
 *                       compiled, so a tight kernel budget pays only for
 *                       what it uses.
 *   WF_HOST_IOGPU       1: publish as an IOGPU when IOGPUFamily is there
 *                       (Pectin: WindowServer may use the card); 0: always an
 *                       IOAccelerator (Malum: its own IOGPU drives
 *                       WindowServer).
 *   WF_HOST_PROGRAM_AGP 1: HANDOFF points the MC's AGP aperture at the host
 *                       window and opens the system aperture to all 40 bits
 *                       (Altra). 0: pectin-amdgpu gfx-init does it (Pi 5).
 *   WF_HOST_LATE_POST   1: the card may be posted after publish, so HANDOFF
 *                       reads CONFIG_MEMSIZE again.
 *   WF_HOST_LOG         klog prefix, e.g. "[pectin:pci] ".
 *
 * In namespace windfall::host:
 *   uint64_t bus_addr(uint64_t phys)      CPU physical -> PCIe bus address
 *   bool before_register()                run before the classes register
 *                                         (load families they depend on)
 *   struct RegisterGuard                  held while the classes register
 *                                         (a lock the host's loader needs)
 *   With WF_CAP_HOSTALLOC:
 *     struct DmaRegion { IOBufferMemoryDescriptor *desc; uint64_t phys;
 *                        size_t size_bytes; bool alloc(size_t, size_t); }
 *                                         contiguous, zeroed host RAM
 *     void clean_inv(void *p, size_t n)   clean and invalidate CPU caches
 *   With WF_CAP_SCANOUT:
 *     struct ScanoutView, bool scanout_view(ScanoutView &)
 *                                         as pectin::display has them
 *   With WF_CAP_MIRROR:
 *     bool mirror(uint64_t phys, uint32_t w, uint32_t h, uint32_t pitch,
 *                 void (*flush)(void *), void *ctx)
 *                                         copy the host screen to the card
 *
 * And the KPI layer (vma2_kpi.hpp: kpi_* calls, MmioRegion,
 * CustomMetaClass, clone_vtable, set_vslot, install_vptr, mem_zero, klog),
 * reachable unqualified from namespace windfall.
 */

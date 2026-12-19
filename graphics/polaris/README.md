# PectinPolaris

A compute-only Metal device for Polaris GPUs (tested on an RX 460, Polaris 11)
on the Raspberry Pi 5's PCIe1 lane. Work in progress: stage 4c of the RX 460
Metal plan.

| Piece | Where it runs | Privileges |
| --- | --- | --- |
| `PectinPolarisAccelerator` (drivers/pci/polaris_accel.cpp) | kernel | owns the GFX ring and register BAR |
| `pectin-amdgpu gfx-init` (tools/graphics/amdgpu) | Pi, once per boot | root: loads firmware through the SMU, starts the ring, hands it to the kernel |
| `PectinPolaris.bundle` (device.m) | in the app's process | any user: maps VRAM, submits indirect buffers |
| `polaris-metal-test` | Pi | any user: loads the bundle and checks it through the Metal API |

## What works

Buffers (shared and private), command queues, command buffers with completed
and scheduled handlers, and the blit encoder's `fillBuffer:range:value:` and
`copyFromBuffer:sourceOffset:toBuffer:destinationOffset:size:`, and compute:
libraries from Metal source (Apple's front end, through `_MTLDevice`),
compute pipeline states, and the compute encoder's buffers, `setBytes:`,
`dispatchThreadgroups:` and `dispatchThreads:` (partial threadgroups).

Not yet: textures and samplers, threadgroup buffer arguments
(`setThreadgroupMemoryLength:atIndex:`; static `threadgroup` arrays work),
scratch memory (kernels that spill registers or index private arrays),
indirect dispatch, and argument buffers. A kernel that needs one of these
fails at pipeline creation with an error. `threads_per_grid` reads as the
threadgroup count times the threadgroup size, also for `dispatchThreads:`.

## Design notes

- **Host copies of shared buffers.** The VRAM aperture is device memory to the
  CPU: unaligned accesses and the `DC ZVA` that `memset` and `memcpy` use fault
  on it. Apps get a host copy from `-contents` instead. Before a command buffer
  uses a buffer, the copy goes to VRAM with aligned stores if its hash changed
  since the two last matched. After the GPU writes a range, that range is read
  back. Stage 5 (GART, system-memory buffers) removes the copies.
- **All of VRAM, not just the aperture.** The CPU sees only the first
  256 MiB of VRAM through the BAR. Private buffers, host-backed buffers over
  32 MiB and read-only client memory (a mmap'd model file) live in the VRAM
  above it (the kernel's ALLOC with flag 1, up to 16 MiB below the top). Host
  copies of those move through an 8 MiB staging area in the aperture, one GPU
  copy per chunk. `recommendedMaxWorkingSetSize` counts both.
  `PECTIN_POLARIS_HIGH=0` keeps everything in the aperture, for comparisons.
- **Pipelines compile per threadgroup size.** `paco_compile`
  (tools/graphics/amdgpu/aco, linked in as `libpaco.a` with Mesa and a static
  LLVM) turns the function's AIR into gfx803 code through air2nir, NIR and
  ACO for a fixed threadgroup size. A pipeline compiles 64x1x1 when created,
  to report errors and size `maxTotalThreadsPerThreadgroup`, and any other
  size the first time it's dispatched with it.
- **Blits are Metal kernels.** The fill and copy kernels are Pectin's own
  (`graphics/compiler/mfcs_fill_buffer.metal`, `mfcs_copy_bytes.metal`),
  compiled for gfx803 by `pectin-aco` when the bundle is built.
- **One submission per operation.** Every blit is submitted and waited for, so
  `commit` returns with the command buffer complete. That's correct but slow.
  Batching comes once compute works.
- **One process at a time.** VRAM is allocated inside the process. Two
  processes using the device would overlap. Kernel-side allocation is part of
  stage 4d.
- **Found by Metal.** The accelerator names `PectinPolaris` in
  `MetalPluginName`, so `MTLCopyAllDevices` loads
  `/Library/GPUBundles/PectinPolaris.bundle` and lists the device once
  `gfx-init` has run. It is headless and removable, so it's never the system
  default, and WindowServer gets no device. The bundle is universal (arm64,
  and an arm64e slice made as PectinMetal's), and `kernel/build.py` puts its
  CDHashes in the trust cache when `build/polaris-metal` has it, so platform
  processes may load it. Rebuild the kernel after rebuilding the bundle.
- **Model name from the PCI IDs.** The kernel sets `model` (from libdrm's
  `amdgpu.ids` for Polaris 11) and `VRAM,totalMB` on the GPU's PCI nub and the
  accelerator. System Information and the Metal device's `name` show it.
- **Compositor kernels (in progress).** `mfws_polaris.c` turns the WindowServer
  compositor's fragment shaders (`graphics/compositor/mfws_shaders.inc`, the
  ones V3D runs) into compute kernels: an 8x8 pixel tile per 64-thread
  workgroup, arranged as 2x2 quads so derivatives work, every thread walking
  the draw's triangles in order and blending in the shader, then storing the
  pixel once. The device makes them through a private method,
  `-newPectinCompositorPipelineWithKey:format:error:`; `pectin-aco --mfws`
  compiles a set of common draw kinds and reports their size, and
  `polaris-metal-test --compositor` runs some offscreen against a CPU model.
  With `MFWSP_FMT_V3D` the kernels read and write WindowServer's surfaces in
  place: each access finds its page in the V3D's own page table (a flat table
  at physical 0x06400000 on the Pi 5) and reaches Pi RAM over PCIe through the
  AGP aperture. mfws can capture real draws (`/private/tmp/pectin_ws_capture`,
  `graphics/compositor/mfws_capture.h`) for `polaris-metal-test --replay` and
  `--replay-v3d`. In WindowServer, touching `/private/tmp/pectin_ws_rx` sends
  draws whose textures are all GPU surfaces to the RX 580
  (`graphics/metal/polaris_rx.inc`). The card keeps VRAM copies of the
  surfaces it draws into (each draw uploads only the part of its area the copy
  lacks; the changed rectangle goes back to Pi RAM only before the V3D, the
  CPU or the display uses the surface, and a writer other than the card makes
  the copy start over) and reads other textures in place; draws are queued
  without waiting. Its log lines are
  `rx:` and `rx vram:` in `/private/tmp/mfws.log`.

## Build and run

On the Mac, after `tools/graphics/amdgpu/aco/build.sh`:

```
graphics/polaris/build.sh
```

On the Pi, after `sudo ./pectin-amdgpu gfx-init --fw polaris-fw`:

```
./polaris-metal-test PectinPolaris.bundle
```

or, with the bundle installed in `/Library/GPUBundles` and a kernel built
after it, through Metal's own device list:

```
./polaris-metal-test --system
```

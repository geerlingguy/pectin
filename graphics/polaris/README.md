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
- **Not yet found by Metal.** `MTLCreateSystemDefaultDevice` and
  `MTLCopyAllDevices` don't list the device until the kernel publishes
  `MetalPluginName` and the bundle is in the trust cache. `polaris-metal-test`
  loads the bundle directly.

## Build and run

On the Mac, after `tools/graphics/amdgpu/aco/build.sh`:

```
graphics/polaris/build.sh
```

On the Pi, after `sudo ./pectin-amdgpu gfx-init --fw polaris-fw`:

```
./polaris-metal-test PectinPolaris.bundle
```

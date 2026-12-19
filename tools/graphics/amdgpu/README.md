# pectin-amdgpu

An experimental display bring-up tool for an AMD Polaris card (tested target: Radeon RX 460, DCE 11.2) on the Pi 5's external PCIe lane. It runs on the Pi as root and drives the card's own AtomBIOS display tables through the same interpreter the kernel uses to post the card ([drivers/pci/atom_bios.cpp](../../../drivers/pci/atom_bios.cpp)).

Requirements: a kernel with `pcie1_devices.cpp` that posts the card at boot and publishes `PectinPCIe1UserClient`. The user client maps the register BAR (uncached) and the VRAM BAR (write-combined) into the tool. It refuses non-root callers.

## Build

```sh
tools/graphics/amdgpu/build.sh
```

The binary lands in `build/pectin-amdgpu`. Copy it to the Pi.

## Run

| Command | What it does |
| --- | --- |
| `pectin-amdgpu --rom rx460.rom info` | Parses a VBIOS dump on any machine: connectors, encoders, I2C lines, HPD pins. Touches no hardware. |
| `sudo pectin-amdgpu info` | Same, from the attached card, plus hot-plug state and each monitor's EDID. |
| `sudo pectin-amdgpu modeset` | Sets the preferred EDID mode on the first connector with a monitor and shows a test pattern. |
| `sudo pectin-amdgpu pattern` | Redraws the test pattern into the scanout buffer. |
| `sudo pectin-amdgpu play FILE` | Plays raw video frames into the screen `modeset` set up, scaled by a whole number and centred. Only rows that change are rewritten. |
| `sudo pectin-amdgpu desktop` | Adds a virtual display the size of the current mode, so macOS extends the desktop onto it, and copies what WindowServer draws there into VRAM. Runs until Ctrl-C. |
| `sudo pectin-amdgpu off` | Blanks the CRTC and turns the transmitter off. |
| `sudo pectin-amdgpu gfx-status` | Prints the memory-controller, command-processor and RLC registers. Changes nothing. |
| `sudo pectin-amdgpu gfx-test` | Loads the graphics microcode, starts the GFX command ring in VRAM, runs three ring tests and dispatches a compute shader. See [Graphics engine](#graphics-engine). |
| `sudo pectin-amdgpu run-kernel FILE.paco` | Brings the ring up as `gfx-test` does, then runs a Metal kernel compiled by `pectin-aco` and checks its results (`--check fill-buffer`). See [Metal kernels](#metal-kernels). |
| `sudo pectin-amdgpu gfx-init` | Brings the GPU up like `gfx-test`, without the tests, then hands the GFX ring to the kernel's `PectinPolarisAccelerator`. Run it again after `gfx-test` or `run-kernel`, which restart the ring behind the kernel's back. |
| `pectin-amdgpu client-run FILE.paco` | No root needed. After `gfx-init`, runs the same checks as `run-kernel` through `PectinPolarisAccelerator`: the tool maps only VRAM, writes indirect buffers into a 4 MiB client area and submits them to the kernel's ring. |

Options: `--connector N`, `--mode edid|1080p|720p|1024x768`, `--hdmi` (HDMI encoder mode instead of DVI), `-v` (trace every command table).

For `play`, convert a video you have on the Mac with ffmpeg. The default input is 480×360, 1 bit per pixel at 30 fps:

```sh
ffmpeg -i input.mp4 -vf scale=480:360 -pix_fmt monob -f rawvideo video.raw
```

Use `--size WxH`, `--fps N`, and `--gray` (with `-pix_fmt gray`) for other material. `-` reads frames from standard input. There is no audio.

The scanout buffer is linear XRGB8888 at VRAM offset 16 MiB. DisplayPort is not supported yet, because it needs link training.

## Extending the desktop

`desktop` needs no kernel display driver. It creates a virtual display through WindowServer's private `CGVirtualDisplay` interface (the same one Chromium's display tests use), captures that display with ScreenCaptureKit and copies each changed rectangle into the scanout surface. The CPU moves every pixel, so expect a usable desktop rather than smooth video. Run it from Terminal in the Pi's desktop session after `modeset`, and allow Screen & System Audio Recording for Terminal when macOS asks. The display goes away when the tool exits.

`desktop --scanout` mirrors the Pi's own display instead: the card's DMA engine reads the Pi's scanout buffer straight out of Pi RAM (the kernel's accelerator names it) and shows the Pi's cursor as the card's hardware cursor. It needs `gfx-init` first, but no virtual display, no Screen Recording permission and no work from WindowServer. [desk-auto.sh](desk-auto.sh) waits for a display on an HDMI or DVI port, sets its preferred mode and mirrors. To keep it running without a Terminal window, install it as a login item (a LaunchAgent in `~/Library/LaunchAgents`, no admin rights needed):

```
sh desk-agent.sh install ~/pectin-amdgpu
sh desk-agent.sh status
sh desk-agent.sh uninstall
```

The agent waits until `gfx-init` has run after each boot. Its log is `~/Library/Logs/pectin-desk.log`. It calls `sudo pectin-amdgpu`, so that command must not ask for a password.

This is a stopgap. A native display would be an IOMobileFramebuffer service for the card in the kext, with mode setting in the kernel.

## Graphics engine

`gfx-test` is the first step towards acceleration. It loads the RLC, PFP, CE and ME microcode through the command processor's direct upload registers, points VMID 0 at VRAM with no page table, starts the GFX ring and checks four things:

1. A `SET_UCONFIG_REG` packet writes a scratch register (amdgpu's ring test).
2. A `WRITE_DATA` packet writes a dword to VRAM.
3. An `EVENT_WRITE_EOP` fence lands in VRAM after a cache flush.
4. A compute shader runs: 16 workgroups of 64 lanes, dispatched from the GFX ring after the Polaris11 golden registers are applied. Each lane stores `0xC0DE0000 | id` into a VRAM buffer with a buffer instruction (test 4) and `0xF1A70000 | id` into a second buffer with a FLAT store, the kind Mesa's ACO compiler emits (test 5). The shader is hand-assembled GCN 3 code, listed in [gfx8.cpp](gfx8.cpp). If either store fails, the tool searches its VRAM work area for stray stores, then dispatches a shader that spins forever, lists its waves through the SQ debug registers and kills them.

The ring, its write-back slots and the fences sit in the top 1 MiB of the VRAM aperture. The GPU never reaches system memory, so no bus mastering, GART or interrupts are involved, and completion is polled. The display keeps running.

The microcode is loaded the way Linux loads it on Polaris: the tool starts the SMC (the card's power-management microcontroller) on its firmware, unless it is already running, then places the RLC, CE, PFP, ME and MEC images and a table of contents in VRAM and asks the SMU to load them. The first attempt wrote the microcode straight into the command processor, as amdgpu 4.14 could with `amdgpu.fw_load_type=0`, but on the RX 460 tested the microcode RAM did not keep it. `--direct` still selects that path.

The microcode comes from [linux-firmware](https://gitlab.com/kernel-firmware/linux-firmware/-/tree/main/amdgpu) and is not part of pectin. Put the `polaris11_` files `rlc`, `pfp`, `ce`, `me`, `mec`, `smc`, `smc_sk`, `k_smc` and `k2_smc` (each `.bin`) in a directory and pass it with `--fw DIR` (default `./firmware`). The tool picks the SMC image from the card's PCI revision and the SMC's key setting, as amdgpu does. Polaris 10/20/30 cards (RX 470/480/570/580/590, PCI ID 0x67df or 0x6fdf) need the same set of `polaris10_` files instead; the tool picks the prefix from the PCI ID, and `--chip` overrides it. On those cards it also programs the Polaris 10 golden registers and drives all 4 shader engines.

## Metal kernels

`pectin-aco` compiles a Metal kernel for the card: Pectin's own AIR translator ([air2nir.c](../../../graphics/compiler/air2nir.c)) turns the kernel's AIR into NIR, and Mesa's ACO compiler, the back end of the RADV Vulkan driver, turns that into GCN 3 machine code. It runs on the Mac, at build time:

```
tools/graphics/amdgpu/aco/build.sh
build/pectin-aco/pectin-aco --builtin fill_buffer -o fill.paco
```

The build uses the same pinned Mesa archive and patches as [third_party/mesa/build.sh](../../../third_party/mesa/build.sh), plus [amd-compiler.patch](../../../third_party/mesa/patches/amd-compiler.patch), which builds ACO and its support libraries without libdrm. It unpacks and builds them in `build/pectin-aco`, so the Metal plug-in's own Mesa build is untouched. LLVM comes from Homebrew, as for `graphics/build.sh`. `--air FILE --kernel NAME` compiles a kernel from an AIR file instead of the built-in one, `--local X,Y,Z` sets the threadgroup size (default 64,1,1), and `--nir` and `--disasm` print the NIR and the machine code.

The kernel ABI, in [paco.h](paco.h): buffers bound at Metal `[[buffer(n)]]` slots become global memory accesses through a binding table whose VRAM address the kernel receives in its first two user SGPRs, followed by the grid size in threadgroups. Textures, samplers, threadgroup buffers and imageblocks are not supported yet, and the threadgroup size is fixed at compile time.

`run-kernel` loads the result into the work area next to the ring and checks it. The `fill-buffer` check runs Pectin's `pectin_fill_buffer` kernel (what `-[MTLBlitCommandEncoder fillBuffer:range:value:]` uses) over eight byte ranges, from single bytes at odd offsets to 64 KiB, and compares every byte of a 128 KiB window with the expected result, so stray writes outside the range count as failures too.

## Safety

The tool writes display-engine registers and runs VBIOS tables with no kernel driver arbitrating. A bad sequence can hang the card; if that happens, power-cycle the Pi and the GPU dock. It never enables bus mastering. `gfx-test` starts the command processor; a hung CP also needs a power cycle.

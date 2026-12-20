# Building the runtime

Use an Apple silicon Mac to build the startup files and signed Metal plug-in for an existing **macOS 27.2.1 (26B131)** installation. The manual build uses locally supplied Apple software and firmware. It writes to `build/` and leaves the target drive untouched.

See [runtime distribution](#runtime-distribution) for the macOS license restrictions and third-party notices.

For a new drive, use the [guided installer](../tools/prepare/README.md). It selects the board at startup.

## Local prerequisites

- Xcode with the macOS SDK and command-line tools, Python 3.10 or later (`python3 --version`), Git, Meson, Ninja and the device tree compiler (`dtc`).
- Homebrew LLVM and LLD under `/opt/homebrew`, GNU Make as `gmake` and the `aarch64-elf-` GCC and binutils tools.
- Paths without spaces for both the repository and the input directory.

Run commands from the repository root. Place the inputs under `inputs/` or set `PECTIN_INPUTS` to an absolute path. Keep these files outside version control.

| Input path | Required contents |
| --- | --- |
| `apple/` | Unpacked `vma2_raw.img`, `DeviceTree.vma2macosap.bin` and the four 26B131 trust caches named by [the kernel builder](../kernel/build.py) in `CACHES`, each with the suffix `.trustcache` |
| `firmware/` | The [device trees](#device-trees), `bcm4345c0_fw.hpp` and the `brcmfmac43455-sdio` files ending in `.bin`, `.clm_blob` and `.txt` |
| [`mesa-26.3.2.tar.xz`](https://archive.mesa3d.org/mesa-26.3.2.tar.xz) | Original Mesa archive, checked by [the Mesa build](../third_party/mesa/build.sh) |
| `pydeps/` | Python modules for Mako, MarkupSafe, packaging and PyYAML |
| `webkit/` | Unmodified [CMBaseObjectSPI.h](https://raw.githubusercontent.com/WebKit/WebKit/956f84cfdc69442db08021f699979c0f62757b34/Source/ThirdParty/libwebrtc/Source/webrtc/webkit_sdk/WebKit/CMBaseObjectSPI.h) and [VTVideoDecoderSPI.h](https://raw.githubusercontent.com/WebKit/WebKit/956f84cfdc69442db08021f699979c0f62757b34/Source/ThirdParty/libwebrtc/Source/webrtc/webkit_sdk/WebKit/VTVideoDecoderSPI.h) for HEVC. The build checks both [SHA-256 digests](../media/hevc/spi/HEADERS.sha). |
| `tf-a-2.16.0.tar.gz` | Gzipped Git archive of TF-A commit `87cc230066271910096e025cf07376dba6c361d8` with the commit ID preserved and files at the archive root |
| `reference.json` | Matching installation profile with kernel arguments, configuration, signature records and version 1 persistent storage metadata |
| `tests/fisheye_coreimage.ci.metal` | Local shader fixture for the Metal host tests |

Board discovery requires `pectin_pi5=1` in the `arguments` field of `reference.json`. The installation profile also controls dual HDMI (`pectin_dual_hdmi`), HDMI audio (`pectin_hdmi_audio`) and the [camera](../drivers/camera/cam_rp1_csi.hpp) (`pectin_cam`).

### Device trees

Every build uses all five device trees. For a manual build, place them in `firmware/` under `PECTIN_INPUTS`.

- `bcm2712-rpi-5-b.dtb`
- `bcm2712d0-rpi-5-b.dtb`
- `bcm2712-rpi-500.dtb`
- `bcm2712-rpi-cm5-cm5io.dtb`
- `bcm2712-rpi-cm5l-cm5io.dtb`

The external PCIe link runs at up to Gen 2 by default, as on Raspberry Pi OS. Add `dtparam=pciex1_gen=3` to `config.txt` to allow Gen 3. Raspberry Pi does not certify Gen 3, and some adapters and cables fail to train at that speed. When pectin brings up the link itself, it uses the `max-link-speed` that this setting writes into the firmware device tree. When the firmware leaves the link up at startup, pectin keeps the speed the firmware trained.

## Build and verify

Run these commands from the repository root.

```sh
make
make test
```

All boards share one kernel, [config.txt](../config/config.txt) and Metal plug-in in `build/output/`. The Pi firmware selects the device tree and applies the matching settings at startup. External PCIe is enabled on all supported boards. NVMe boot on the CM5 requires a controller that accepts 4 KiB memory pages.

The build is independent of the destination drive. The [installer](../tools/prepare/README.md#boot-settings) creates `cmdline.txt` when it prepares a new drive. **When updating an existing drive, keep its own `BOOT/cmdline.txt`.**

Both `make` and `make test` verify the boot files, Apple platform identity, bundle signature, kernel signature records for both architectures and [bundled notices](#runtime-distribution), then regenerate `SHA256SUMS`. Run `make verify` to repeat these checks without rebuilding.

To check the files against an **existing** manifest before regenerating it, run this from the repository root.

```sh
(cd build/output && shasum -a 256 -c SHA256SUMS)
```

| Output | Destination |
| --- | --- |
| `BOOT/` | Copy the files into the existing BOOT volume. Keep the drive’s `cmdline.txt` and merge any local `config.txt` settings. |
| `Library/GPUBundles/` | `/Library/GPUBundles/` on the macOS Data volume |
| `SHA256SUMS` | Keep with the build for checking installed files |

**Update the kernel and signed `PectinMetal.bundle` together.** The kernel expects the plug-in name, class and signature hashes from the same build. Renaming an older bundle won’t work. A random boot seed makes kernel images differ between builds. Compare a deployed file with its own build manifest.

The [compatibility rules](../kernel/translation/compatibility_26b131.py) adapt Apple’s release-specific image for the BCM2712. See [acknowledgments](../ACKNOWLEDGMENTS.md) for the kernel and driver foundations. Keep AMFI signature enforcement enabled. The [image builder](../kernel/image.py) rejects overrides. An adapted kernel cannot provide the same security guarantees as an Apple hardware installation.

## Runtime distribution

The [MIT license](../LICENSE) covers original pectin code and documentation. A built kernel incorporates Apple software and device firmware supplied separately. The board’s device trees also have their own licensing terms.

- **macOS.** See [Section 2.J of Apple’s macOS agreement](https://www.apple.com/legal/sla/docs/macOSGoldenGate.pdf#page=5) for hardware restrictions.
- **Firmware.** The [Cypress terms](../third_party/licenses/cypress.txt) limit binary distribution to use with Cypress integrated circuits. The [Bluetooth package](https://github.com/RPi-Distro/bluez-firmware/blob/6851250bf9d51ff50e3c5b2cf2111e2419d4335b/debian/copyright#L6-L12) describes permission to distribute firmware with BlueZ. That permission does not establish a right to redistribute the Bluetooth firmware in a pectin image.
- **HEVC.** The [HM reference license](../third_party/licenses/hm.txt) grants no patent rights.

Each signed Metal bundle includes `Contents/Resources/THIRD_PARTY_NOTICES.txt`. It combines pectin’s license and the [third-party notices](../third_party/licenses/). Keep the complete bundle with the runtime. When distributing a component separately, include its applicable notices and comply with its license. A successful build or signature check does not grant permission to redistribute an image.

## Updating an existing installation

Before updating, confirm that `BOOT/cmdline.txt` contains `root=PARTUUID=<UUID>` for the macOS partition on that drive. The universal kernel has no fixed disk number. If the file contains only the root option, add `console=serial0,115200 quiet` on the same line for the default [UART logging](uart.md).

Preserve the working kernel, matching plug-in, configuration and manifest until the replacement reaches the desktop. Keep the disk’s persistent storage. Saved credentials are tied to the board and may be unavailable if you move a system disk to another Pi.

### Maintaining the boot volume

macOS normally leaves the Pi’s FAT32 `BOOT` partition unmounted. It may be hidden in Finder.

**With [pectin-boot](../tools/storage/boot/README.md) installed on the Pi**, run `pectin-boot mount` for the current macOS drive. Open the reported path in Finder with **Go → Go to Folder**. When finished, close open files, run `cd ~`, then `pectin-boot unmount`.

**Without the helper**, use Terminal on the Pi or connect the Pi drive to another Mac.

1. Run `diskutil list physical` on the Pi or `diskutil list external physical` on the other Mac.
2. Find the Pi drive by size and model. Replace `diskNsM` with its BOOT partition identifier. Confirm the volume name and parent disk with `diskutil info diskNsM`.
3. Run `sudo diskutil mount diskNsM` and edit the files on BOOT.
4. Close open files, run `cd ~`, then `sudo diskutil unmount diskNsM`. On another Mac, eject the whole Pi drive before disconnecting it.

### Restarting a test board

1. After an update, unmount and remount `BOOT`. Check the installed files and matching plug-in against the build manifest.
2. Unmount `BOOT` after verification. If you have made no changes and it is already unmounted, leave it that way.
3. **Confirm the correct partition is unmounted immediately before restarting.** If the volume is busy, close open files and leave its directory before retrying. Do not restart after a failed unmount.

After startup, check that Finder loads, the intended system disk is active and the expected graphics driver is in use.

### Checking the boot display

When upgrading an existing BOOT partition, keep `framebuffer_depth=32` and `framebuffer_ignore_alpha=1` from [config.txt](../config/config.txt). These [firmware settings](https://www.raspberrypi.com/documentation/computers/legacy_config_txt.html#framebuffer_depth) double the framebuffer size compared with 16-bit pixels. On a Pi 500+ at 1920×1080, the [mailbox](https://github.com/raspberrypi/firmware/wiki/Mailbox-property-interface) reported 32-bit pixels with only 3840 bytes per row. Stage 1 and the driver check the pitch and allocation before writing.

The first native HDMI mode can change the framebuffer even at the same resolution. The driver copies the live Stage 1 frame once, centered at its original size, so the boot image survives until macOS draws. The [XNU console](https://github.com/apple-oss-distributions/xnu/blob/main/osfmk/console/video_console.c) receives a kernel mapping. [IOBootFramebuffer](https://github.com/apple-oss-distributions/IOGraphics/blob/main/IOGraphicsFamily/IOBootFramebuffer.cpp) uses the physical boot record.

Compare `boot frame` and `Native KMS boot mode active` in the [UART log](uart.md) with the display. HDMI may briefly lose sync. On the Pi 500+ at 1080p60 (26B131), macOS took about 30 seconds to present its first frame after the switch. During that interval the monitor previously showed black. With `copied=1`, it showed the pectin logo until the Apple logo appeared.

## Common build problems

| Symptom | Check |
| --- | --- |
| Missing device tree | Check that `PECTIN_INPUTS/firmware/` contains [all five files](#device-trees). |
| Kernel or archive rejected | Confirm the macOS build and original archive versions. The build checks their identities before proceeding. |
| Signature or plug-in mismatch | Use the kernel and signed plug-in from the same build. Rebuild the pair if either component changed. |
| Unexpected hardware name | `VirtualMac2,1` is the macOS model identifier. System Information also shows the Raspberry Pi product name. A model change can reset the [computer name](https://support.apple.com/guide/mac-help/mchlp2322/mac) and network preferences. |

[Hardware results](status.md) · [40-pin header](header.md) · [Cooling and monitoring](cooling.md)

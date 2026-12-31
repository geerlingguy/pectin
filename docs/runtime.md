# Building the runtime

Use an Apple silicon Mac to build the startup files and signed Metal plug-in for an existing **macOS 27.2.1 (26B131)** installation. The manual build uses locally supplied Apple software and firmware. It writes to `build/` and leaves the target drive untouched.

See [runtime distribution](#runtime-distribution) for the macOS license restrictions and third-party notices.

For a new drive, use the [guided installer](../tools/prepare/README.md). It selects the board at startup.

## Local prerequisites

- Xcode with the macOS SDK and command-line tools, Python 3.10 or later (`python3 --version`), Git, Meson, Ninja, CMake (for Metal in Intel apps) and the device tree compiler (`dtc`).
- Homebrew LLVM and LLD under `/opt/homebrew`, GNU Make as `gmake` and the `aarch64-elf-` GCC and binutils tools.
- Paths without spaces for both the repository and the input directory.

Run commands from the repository root. Place the inputs under `inputs/` or set `PECTIN_INPUTS` to an absolute path. Keep these files outside version control.

| Input path | Required contents |
| --- | --- |
| `apple/` | Unpacked `vma2_raw.img`, `mac_raw.img` (the kernelcache of a Mac17,7, for [USB serial ports](apple-usb.md#serial-ports)), `DeviceTree.vma2macosap.bin` and the four trust caches named by [the kernel builder](../kernel/build.py) in `CACHES`, each with the suffix `.trustcache` |
| [`apple/RosettaUpdateAuto.pkg`](https://swcdn.apple.com/content/downloads/12/32/142-52991-A_BIRZ7O16Y9/8ytqjji028dhsw6906iryimzipi6kkvcam/RosettaUpdateAuto.pkg) | Rosetta 2. Only needed for [Intel apps](rosetta.md) |
| `firmware/` | The [device trees](#device-trees), `bcm4345c0_fw.hpp` and the `brcmfmac43455-sdio` files ending in `.bin`, `.clm_blob` and `.txt` |
| [`mesa-26.3.2.tar.xz`](https://archive.mesa3d.org/mesa-26.3.2.tar.xz) | Original Mesa archive, checked by [the Mesa build](../third_party/mesa/build.sh) |
| [`llvm-project-23.1.7.src.tar.xz`](https://github.com/llvm/llvm-project/releases/download/llvmorg-23.1.7/llvm-project-23.1.7.src.tar.xz) | Original LLVM archive for [Metal in Intel apps](rosetta.md), checked by [the LLVM build](../third_party/llvm/build.sh). Only needed with `apple/RosettaUpdateAuto.pkg` |
| `pydeps/` | Python modules for Mako, MarkupSafe, packaging and PyYAML |
| `webkit/` | Unmodified [CMBaseObjectSPI.h](https://raw.githubusercontent.com/WebKit/WebKit/956f84cfdc69442db08021f699979c0f62757b34/Source/ThirdParty/libwebrtc/Source/webrtc/webkit_sdk/WebKit/CMBaseObjectSPI.h) and [VTVideoDecoderSPI.h](https://raw.githubusercontent.com/WebKit/WebKit/956f84cfdc69442db08021f699979c0f62757b34/Source/ThirdParty/libwebrtc/Source/webrtc/webkit_sdk/WebKit/VTVideoDecoderSPI.h) for HEVC. The build checks both [SHA-256 digests](../media/hevc/spi/HEADERS.sha). |
| `tf-a-2.16.0.tar.gz` | Gzipped Git archive of TF-A commit `87cc230066271910096e025cf07376dba6c361d8` with the commit ID preserved and files at the archive root |
| `reference.json` | Matching installation profile with kernel arguments, configuration, signature records and version 1 persistent storage metadata |
| `tests/fisheye_coreimage.ci.metal` | Local shader fixture for the Metal host tests |

Board discovery requires `pectin_pi5=1` in the `arguments` field of `reference.json`. The installation profile also controls dual HDMI (`pectin_dual_hdmi`), displays for monitors on an add-on's card that also draws them (`pectin_card_displays`, 0 to 4, by default 4), HDMI audio (`pectin_hdmi_audio`) and the [camera](../drivers/camera/cam_rp1_csi.hpp) (`pectin_cam`).

### Device trees

Every build uses all five device trees and both overlays. For a manual build, place them in `firmware/` under `PECTIN_INPUTS`, with the overlays in `firmware/overlays/`.

- `bcm2712-rpi-5-b.dtb`
- `bcm2712d0-rpi-5-b.dtb`
- `bcm2712-rpi-500.dtb`
- `bcm2712-rpi-cm5-cm5io.dtb`
- `bcm2712-rpi-cm5l-cm5io.dtb`
- [`overlays/bcm2712d0.dtbo`](https://github.com/raspberrypi/firmware/blob/65b6a5a78b5b8e9e9f1832ade0bb8749bca72c98/boot/overlays/bcm2712d0.dtbo)
- [`overlays/dwc2.dtbo`](https://github.com/raspberrypi/firmware/blob/65b6a5a78b5b8e9e9f1832ade0bb8749bca72c98/boot/overlays/dwc2.dtbo) for the [USB-C port](usb-c.md)

Newer boards have the D0 revision of the BCM2712. Their firmware can load the same tree as on older boards, such as `bcm2712-rpi-5-b.dtb`, and then [applies `bcm2712d0.dtbo`](https://github.com/raspberrypi/rpi-eeprom/blob/master/firmware-2712/release-notes.md) from `BOOT/overlays/`. It corrects what differs on D0: the DMA requests of HDMI audio and SPI10, the pin controllers and the UART10 interrupt. Without the file, macOS gets the values of the older chip.

The external PCIe link runs at up to Gen 2 by default, as on Raspberry Pi OS. Add `dtparam=pciex1_gen=3` to `config.txt` to allow Gen 3. Raspberry Pi does not certify Gen 3, and some adapters and cables fail to train at that speed. When pectin brings up the link itself, it uses the `max-link-speed` that this setting writes into the firmware device tree. When the firmware leaves the link up at startup, pectin keeps the speed the firmware trained.

An SSD can sit behind a PCIe switch, as on boards with two M.2 slots. macOS then gets one SSD: the one it starts from, or the first one if it starts from another kind of drive.

To charge a rechargeable clock battery, add `dtparam=rtc_bbat_vchg=` with the charging voltage in microvolts to `config.txt`, for example `3000000`. pectin applies it when the clock starts, as Raspberry Pi OS does. Without the setting, or with `0`, the charger stays off. Do not enable it for a battery that is not rechargeable.

The hardware watchdog starts once macOS has found the startup disk. To start it earlier, set [`kernel_watchdog_timeout`](https://www.raspberrypi.com/documentation/computers/config_txt.html#kernel_watchdog_timeout) or `dtparam=watchdog=on` in `config.txt`.

macOS reads the time as a clock that never goes back plus an offset. A Mac keeps the offset next to that clock, where both survive a restart. The clock chip of the Raspberry Pi has no place for it, so Pectin keeps it in the register for the alarm time and leaves the alarm off. The register lasts as long as the time does: both are lost without power, unless a clock battery is connected. Without the offset, a start after a power loss would be followed by one that is years ahead. The startup drive can’t be read yet when the clock starts, so it only holds the offset while a scheduled start needs the register.

To turn the board on at a set time, use `pmset` as on a Mac, for example `sudo pmset schedule poweron "12/31/2026 08:00:00"` or `sudo pmset repeat poweron MTWRF 08:00:00`, and shut down. The board has to stay connected to power. Raspberry Pi 5 also needs [`POWER_OFF_ON_HALT=1`](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#POWER_OFF_ON_HALT) in its EEPROM, which is the default on Compute Module 5, Raspberry Pi 500 and 500+ and which you change [like the memory setting](memory.md).

Raspberry Pi OS uses the same register to turn the board on at a set time, for example with `rtcwake`. Pectin leaves the register alone while such an alarm is on, unless a start is scheduled in macOS, and does not take an old alarm time for its own value. Setting an alarm in Raspberry Pi OS replaces the offset. If the time had been lost before, the next start of macOS can then show a wrong date until it gets the time from the network.

The green ACT LED follows `dtparam=act_led_trigger=` as on Raspberry Pi OS: `mmc0` (the default) lights it while the microSD card is in use, and `heartbeat`, `timer`, `default-on` and `none` work too. `dtparam=act_led_activelow=` is honoured. For any other trigger the LED stays in its `default-state`.

### microSD command queueing

Some A2 microSD cards can work on up to 31 reads and one write at once. `dtparam=sd_cqe` in `config.txt` chooses the cards, with the same values as on Raspberry Pi OS:

| Line in `config.txt` | Cards that queue |
| --- | --- |
| `dtparam=sd_cqe=0` | None |
| `dtparam=sd_cqe=1` (default) | Raspberry Pi’s own A2 cards, made by Longsys from revision 1.0 or by Transcend from revision 2.0 (April 2026). Older ones made by Transcend need `2`. |
| `dtparam=sd_cqe=2` | All A2 cards that aren’t known to be faulty |

To speed up microSD cards marked “A2” from any maker, uncomment `dtparam=sd_cqe=2` in `config.txt`. This may be unstable with some cards.

After a queue error, Pectin repeats the unfinished requests one by one and doesn’t queue again until the next restart, so that a failing card stays usable. Raspberry Pi OS turns queueing back on.

Queueing cards also use their write cache. **Without power, writes from the last moments can be lost.** Pectin empties the cache when macOS asks for data to be saved, and before an eject, a shutdown or a restart. If the card can’t confirm that finished writes are saved, the disk goes offline. macOS stops if it was the startup disk.

### Settings in the startup EEPROM

macOS shows the version of the Raspberry Pi bootloader in System Information. Its current settings are in the `bootloader-config` property of `IODeviceTree:/chosen`, where anyone can read them. Raspberry Pi OS exposes them through its device tree too. Pectin asks the firmware once during startup, because the settings only change with a restart. A program doesn’t get access to the firmware this way. The firmware’s answer ends after 1,023 characters, so don’t use one of 1,000 or more to write settings back.

## Build and verify

Run these commands from the repository root.

```sh
make
make test
```

All boards share one kernel, [config.txt](../config/config.txt) and Metal plug-in in `build/output/`. The Pi firmware selects the device tree and applies the matching settings at startup. External PCIe is enabled on all supported boards. NVMe boot on the CM5 requires a controller that accepts 4 KiB memory pages.

The build is independent of the destination drive. The [installer](../tools/prepare/README.md#boot-settings) creates `cmdline.txt` when it prepares a new drive. **When updating an existing drive, keep its own `BOOT/cmdline.txt` and `BOOT/nvram.bin`.**

Both `make` and `make test` verify the boot files, Apple platform identity, bundle signature, kernel signature records for both architectures and [bundled notices](#runtime-distribution), then regenerate `SHA256SUMS`. Run `make verify` to repeat these checks without rebuilding.

To check the files against an **existing** manifest before regenerating it, run this from the repository root.

```sh
(cd build/output && shasum -a 256 -c SHA256SUMS)
```

| Output | Destination |
| --- | --- |
| `BOOT/` | Copy the files into the existing BOOT volume. Keep the drive’s `cmdline.txt` and `nvram.bin`, and merge any local `config.txt` settings. Add the files in `overlays/` to the drive’s folder instead of replacing it, because it can hold your own overlays. |
| `Library/GPUBundles/` | `/Library/GPUBundles/` on the macOS Data volume |
| `Library/Apple/usr/` | `/Library/Apple/usr/` on the macOS Data volume, for [Intel apps](rosetta.md). Present if the build has `apple/RosettaUpdateAuto.pkg`. |
| `SHA256SUMS` | Keep with the build for checking installed files |

**Update the kernel and signed `PectinMetal.bundle` together.** The kernel expects the plug-in name, class and signature hashes from the same build. Renaming an older bundle won’t work. A random boot seed makes kernel images differ between builds. Compare a deployed file with its own build manifest.

The [compatibility rules](../kernel/translation/compatibility_26b131.py) adapt Apple’s release-specific image for the BCM2712. See [acknowledgments](../ACKNOWLEDGMENTS.md) for the kernel and driver foundations. Keep AMFI signature enforcement enabled. The [image builder](../kernel/image.py) rejects overrides. An adapted kernel cannot provide the same security guarantees as an Apple hardware installation.

## Runtime distribution

The [MIT license](../LICENSE) covers original pectin code and documentation. A built kernel incorporates Apple software and device firmware supplied separately. The board’s device trees also have their own licensing terms.

- **macOS.** See [Section 2.J of Apple’s macOS agreement](https://www.apple.com/legal/sla/docs/macOS27.pdf#page=5) for hardware restrictions. The agreement also covers Rosetta 2.
- **Firmware.** The [Cypress terms](../third_party/licenses/cypress.txt) limit binary distribution to use with Cypress integrated circuits. The [Bluetooth package](https://github.com/RPi-Distro/bluez-firmware/blob/6851250bf9d51ff50e3c5b2cf2111e2419d4335b/debian/copyright#L6-L12) describes permission to distribute firmware with BlueZ. That permission does not establish a right to redistribute the Bluetooth firmware in a pectin image.
- **HEVC.** The [HM reference license](../third_party/licenses/hm.txt) grants no patent rights.

Each signed Metal bundle includes `Contents/Resources/THIRD_PARTY_NOTICES.txt`. It combines pectin’s license and the [third-party notices](../third_party/licenses/). Keep the complete bundle with the runtime. When distributing a component separately, include its applicable notices and comply with its license. A successful build or signature check does not grant permission to redistribute an image.

## Updating an existing installation

> [!NOTE]
> Already using Pectin? After copying the new files, run this on the Pi so that Safari can use the GPU. New installations don’t need it.
>
> ```sh
> old=/Library/GPUBundles/PectinMetal.bundle/Contents/MacOS
> new=/System/Library/CoreServices/CoreTypes.bundle/Contents/Library/PectinMetal.bundle/Contents/MacOS
> sudo mkdir -p $new
> sudo mv $old/PectinMetal $new/
> sudo ln -s $new/PectinMetal $old/PectinMetal
> ```

Before updating, confirm that `BOOT/cmdline.txt` contains `root=PARTUUID=<UUID>` for the macOS partition on that drive. The universal kernel has no fixed disk number. If the file contains only the root option, add `console=serial0,115200 quiet` on the same line for the default [UART logging](uart.md).

Preserve the working kernel, matching plug-in, configuration and manifest until the replacement reaches the desktop. Keep the disk’s persistent storage. Saved credentials are tied to the board and may be unavailable if you move a system disk to another Pi.

Drives prepared before Pectin kept NVRAM need the file once. Mount BOOT as described below, then run this from the repository root with the path of the volume. It never replaces an existing file.

```sh
python3 platform/device-tree/nvram.py /Volumes/BOOT/nvram.bin
```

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

### Verbose startup on HDMI

The default startup shows the pectin wordmark followed by the macOS progress screen.
To request the native macOS text console, add a separate lowercase `-v` to the
single line in the installed `BOOT/cmdline.txt`. Keep the drive’s existing
`root=PARTUUID=…` and the default `quiet`. Unmount BOOT before restarting.
Remove `-v` to restore graphical startup. No rebuild is needed once this kernel
is installed.

| Options alongside the existing root selector | Startup output requested |
| --- | --- |
| `console=serial0,115200 quiet` | Graphics and brief UART messages (default) |
| `console=serial0,115200 quiet -v` | HDMI text and brief UART messages |
| `-v` | HDMI text with UART disabled |
| `console=serial0,115200` | Graphics and [full UART logging](uart.md) |

With `-v`, HDMI takes priority even if you omit `quiet`. An enabled UART
still carries brief startup messages. Stage 1 omits `serial=3` because
[ARM XNU](https://github.com/apple-oss-distributions/xnu/blob/main/osfmk/arm/arm_init.c)
would switch the active console to serial.

Stage 1 still draws the first logo. The firmware option changes the display
flag passed to [XNU’s console initialization](https://github.com/apple-oss-distributions/xnu/blob/main/pexpert/arm/pe_init.c).
The kernel image already contains its own `-v`. When the display driver
replaces the framebuffer, the text starts again on an empty screen. It stops
with WindowServer’s first picture, so the desktop stays clean. Messages from
after that are in the system log. Firmware and early
loader messages remain on UART. On hardware, check for text before and after
the HDMI mode change, then verify the login screen and desktop. Repeat
without `-v` to check the normal progress screen.

### Sound without a monitor

An HDMI output appears when a monitor that takes sound is connected, and disappears when it is unplugged. Both ports work, one at a time: with two monitors, the sound stays with the one that has it and moves to the other when that one is unplugged. For apps that need an output at all times, `snd-dummy` in `BOOT/cmdline.txt` adds one named Dummy, which plays nothing. macOS prefers a monitor over it.

As on Raspberry Pi OS, `snd-dummy` is a module in the `modules-load` list. New installations have it on, and removing it turns Dummy off. On an existing drive, add it to the list:

```text
modules-load=snd-dummy
```

### Checking the boot display

When upgrading an existing BOOT partition, keep `framebuffer_depth=32` and `framebuffer_ignore_alpha=1` from [config.txt](../config/config.txt). These [firmware settings](https://www.raspberrypi.com/documentation/computers/legacy_config_txt.html#framebuffer_depth) double the framebuffer size compared with 16-bit pixels. On a Pi 500+ at 1920×1080, the [mailbox](https://github.com/raspberrypi/firmware/wiki/Mailbox-property-interface) reported 32-bit pixels with only 3840 bytes per row. Stage 1 and the driver check the pitch and allocation before writing.

The first native HDMI mode can change the framebuffer even at the same resolution. The driver copies the live Stage 1 frame once, centered at its original size, so the boot image survives until macOS draws. The [XNU console](https://github.com/apple-oss-distributions/xnu/blob/main/osfmk/console/video_console.c) receives a kernel mapping. [IOBootFramebuffer](https://github.com/apple-oss-distributions/IOGraphics/blob/main/IOGraphicsFamily/IOBootFramebuffer.cpp) uses the physical boot record.

Compare `boot frame` and `Native KMS boot mode active` in the [UART log](uart.md) with the display. HDMI may briefly lose sync. On the Pi 500+ at 1080p60, macOS took about 30 seconds to present its first frame after the switch. During that interval the monitor previously showed black. With `copied=1`, it showed the pectin logo until the Apple logo appeared.

### Desktop compositing

macOS runs here from Apple’s virtual machine kernel. On a virtual display, QuartzCore draws the desktop in 64-bit RGBA16Float. The Pi’s display output reads 32-bit BGRA, so every frame was drawn at twice the size and then converted. The kernel therefore [reports](../kernel/runtime/vmm_identity.hpp) `kern.hv_vmm_present` as 0 to WindowServer, to the brightness service and to the Bluetooth daemon. All other processes still see a virtual machine. WindowServer then draws in BGRA, and the GPU writes finished tiles straight to the display buffer.

This identity changes how the desktop is drawn.

- **Compression.** QuartzCore would allocate surfaces in Apple’s GPU compression format, which V3D cannot read. `CAEnableIOSurfaceCompression` must be false in `/Library/Preferences/com.apple.WindowServer.plist`. The installer sets it on new drives. `PectinMetal` cannot answer this itself, because QuartzCore decides while it sets up the display, before it loads the Metal driver.
- **Framebuffer format.** QuartzCore asks the display driver whether it applies ICC color profiles. Without an answer it assumes so and draws in the 64-bit `w40a` format, which the display driver rejects. The driver applies no profiles and publishes `IOMFBSupportsICC` as false, which keeps the desktop in BGRA.
- **Surface reuse.** QuartzCore takes blur and shadow surfaces from a Metal heap and destroys them after each use. In WindowServer, `PectinMetal` gives every heap texture memory of its own, and a new allocation is cleared and mapped by the kernel. The heap therefore keeps the memory of a released texture and gives it to a later one of similar size. Kept and used memory together stay within the heap's size or the most its textures have used at one time, and it keeps at most 128 textures. The memory is freed with the heap or when the heap is marked volatile or empty.
- **Job order.** The compositor and the passes that run QuartzCore's own shaders submit to one kernel queue, which runs renders and texture copies in order. A job that uses the result of an earlier one is submitted without waiting. The CPU waits only before it reads, writes or syncs the memory itself, and before a pass whose geometry step may read it, because the kernel can start that step while the previous job still renders.
- **Shared buffers.** QuartzCore writes the vertices and constants of successive passes into different parts of the same buffer. WindowServer's buffers are GPU memory, so a pass reads them in place, and the CPU fills the free part while earlier passes are still queued. A buffer that wraps memory the driver did not allocate is copied before each pass that uses it, which has to wait for the earlier ones. Render targets are GPU memory at any size.
- **Scaled modes.** A desktop smaller than the output is drawn straight into the display's back buffer, as one at full size is. The display hardware scales it. A surface larger than the output is still copied.
- **Cursor.** The display driver publishes a dedicated cursor plane, as Apple silicon does, and one layer for the desktop.
- **Color.** The desktop is composited with 8 bits per channel instead of half-float, and extended-range content is clipped when drawn.
- **HDR.** On an HDR10 display, System Settings > Displays offers High Dynamic Range. It is off by default. When it is on, the desktop is drawn in half-float, and the GPU converts it to the 10-bit HDR10 signal. The modes must fit HDMI's 600 MHz at 10 bits, such as 2560x1440 at 60 Hz, but not 4K at 60 Hz.
- **Night Shift and Color Filters.** The color matrices of a display are part of the GPU’s [conversion for it](displays.md#night-shift-and-color-filters).

**Set the compression preference on an existing drive before its first start with a kernel that includes this change.** Run this on the Pi while the old kernel is active. It has no effect there.

```sh
sudo defaults write /Library/Preferences/com.apple.WindowServer CAEnableIOSurfaceCompression -bool false
sudo chmod 644 /Library/Preferences/com.apple.WindowServer.plist
```

Update the kernel and `PectinMetal.bundle` together, as for every build. The old pair also works with the preference set.

### Interrupt delivery

The BCM2712 GIC-400 signals interrupts to each core directly, and macOS takes them without help from the [EL2 code](../kernel/shim/el2.c). EL2 only configures the interrupt controller and routes peripheral interrupts when a driver registers one.

- **No relay.** Earlier builds trapped idle cores in EL2 and passed interrupts on from there, because every core stopped receiving them about 1.4 seconds into startup. The cause was the `iosurface-mapper` in Apple's virtual machine device tree. Its registers fall on unrelated BCM2712 hardware, and its driver wrote there. The [image builder](../kernel/pack.py) detaches that node. Without the relay, the Pi 5 and Pi 500+ stayed up with all four cores and the disk busy. The CM5 is untested. A board that loses interrupts has no fallback.
- **Peripheral interrupts go to every running core.** The first core to respond takes each one, so the others can wake for nothing. Sending them all to one core avoids that, but the one Pi 5 startup tried that way hung while resetting the USB startup disk. The USB devices were also connected differently, so the cause is not isolated.

### NVRAM

macOS keeps a few settings outside its volumes, such as Lockdown Mode and what the `nvram` command sets. A Mac has a flash chip for them. **On the Pi they are in `BOOT/nvram.bin`**, so they stay with the drive when it moves to another board.

macOS reads its variables only once, from memory, before any driver runs. On a Mac, iBoot puts them there. On the Pi, the firmware loads the file (`initramfs` in [config.txt](../config/config.txt)), and [the code before the kernel](../kernel/shim/nvram.cpp) hands it over. The [driver](../drivers/nvram/nvram_controller.cpp) writes changes back. Restoring the values from a driver instead would be too late for settings such as Lockdown Mode.

The file has Apple’s own layout, with two copies written in turn. If the power fails while macOS writes one, the next start uses the other. The [layout and checksums](../drivers/nvram/nvram_bank.hpp) follow Apple’s [xnu](https://github.com/apple-oss-distributions/xnu/blob/xnu-12377.121.6/iokit/Kernel/IONVRAMCHRPHandler.cpp).

- **Without the file**, or if the firmware loaded the one of another drive, macOS starts with empty NVRAM and changes last until the next restart.
- **BOOT isn’t encrypted.** Anyone with the drive can read the values, and so can programs with access to BOOT.
- The driver writes straight to the blocks of the file and never changes the volume’s folders or tables. It stops saving if the file was replaced while macOS runs.
- Boot arguments and the startup disk in NVRAM have no effect. Use `cmdline.txt` and the Pi’s boot order.

To reset NVRAM, delete the file while the drive is connected to another computer and create a new one.

### NVMe

- **Requests don't wait for each other.** Reads and writes return at once, as in Apple's driver, so one program can keep several requests at the drive. It holds up to 32 commands, at most 8 of them from one request, so a large copy leaves room for others.
- **A drive that hangs is reset.** If a command takes 25 seconds, the driver stops the drive and sends all unfinished commands once more. macOS waits as long for an external NVMe drive on a Mac, then removes it. Pectin keeps it, because macOS may be running from it. The driver has to stop the drive before macOS reuses the memory: a Mac's IOMMU blocks late transfers, but nothing on the Pi does. If the reset fails, the drive goes offline. So far only a simulated drive has hung, not a real one.

### Sleep

macOS stops the other cores with PSCI `CPU_OFF` and then suspends the board with `SYSTEM_SUSPEND`. The [EL2 code](../kernel/shim/el2.c) handles both itself, so that more than the power button can wake the Pi. It parks the cores, masks every interrupt except the wake sources and idles the last core. The CPU and GPU run at their lowest clocks meanwhile. Wi-Fi is off and joins its network again after waking. Memory and the other devices keep their power, so this saves less than sleep on a Mac. [Deep sleep](sleep.md) turns those off as well, but only the power button ends it.

- **Waking.** The power button, a USB keyboard and a USB mouse are wake sources. [USB stays on](apple-usb.md#sleep) for that. Ethernet is one too if [Wake on LAN](#wake-on-lan) is on. Scheduled wakes don't wake the Pi yet. A driver registers a wake source with the hypervisor call `0x77770009`. Without one, a sleep ends at once.
- **Automatic sleep.** macOS can now also sleep by itself when idle, as set in System Settings > Energy. A Pi that is used over the network has to be kept awake there, or woken with [Wake on LAN](#wake-on-lan).
- **Watchdog.** The [hardware watchdog](uart.md) is off during sleep, because no core runs to refill it. It starts again with the full 15 seconds before macOS continues. A Pi that hangs while asleep doesn't restart by itself.

#### Wake on LAN

A magic packet wakes a sleeping Pi through its network cable. It follows **Wake for network access** in System Settings > Energy, or `sudo pmset -a womp 1`. Any Wake on LAN program on the same network can send the packet to the Pi’s Ethernet address.

- **What wakes it.** Only a magic packet with the Pi’s own address. Ordinary traffic, such as an SSH connection, doesn’t. In sleep, the [driver](../drivers/ethernet/wake.hpp) leaves only the receiver of the network chip on, and it writes nothing to memory.
- **The screen stays off**, as on a Mac. macOS goes back to sleep after a while unless someone uses the Pi. An active SSH session keeps it awake.
- **Limits.** It works neither over Wi-Fi nor after shutting down. macOS can ask a Bonjour sleep proxy, such as an Apple TV, to send the packet for it. That is untested, and because the Pi doesn’t wake regularly to renew the request, it can run out during a long sleep.

### Add-on drivers

Pectin’s drivers take the place of Xsan in the kernel ([build.py](../kernel/interfaces/build.py)), so a Pi can’t open Xsan volumes.

macOS loads no kernel extensions here, so a driver for external PCIe hardware would need its own pectin build. An empty add-on slot avoids that. An installer fills the slot in an installed `kernel_2712.img`, and can empty it again. [addon_slot.h](../kernel/runtime/addon_slot.h) defines the interface.

- **Driver slot.** 64 KiB next to Pectin’s own drivers. When an installer has set its entry point, pectin calls it once after PCIe starts and before the display does. As built, nothing runs.
- **Trust cache entries.** 32 spare entries match no program. An installer swaps them for the hashes of its own programs. AMFI enforcement stays as it is. Writing to BOOT already requires administrator rights and already decides what the kernel trusts, so this grants nothing new.
- **Desktop.** WindowServer’s Metal driver asks `/Library/GPUBundles/AddonDesktop.bundle` for a device first, if that bundle is installed.
- **Apps.** Other programs’ Metal driver asks the same bundle if `/Library/GPUBundles/addon-apps` exists. The add-on keeps that list of the programs it draws, and declines for all others, which then use the Pi’s GPU.
- **Display sharing.** An add-on can read the primary output’s picture and cursor, for example to show the desktop on another card. It can also draw into the hidden one of the two screen buffers and flip to it. Only one client can flip at a time, WindowServer or an add-on, and it keeps the buffers until it releases them. An add-on never waits. While an add-on reads the primary output, macOS keeps drawing it without a monitor, at 1920 × 1080 when none was plugged in at startup. An add-on can also pass on the EDID of the monitor on its card, and the desktop then takes that size. A monitor plugged in later takes over. The desktop goes away about 30 seconds after the add-on stops reading. A card with two monitors can have a second display as well, without anything in the Pi’s second HDMI port. It exists while the add-on has a monitor for it. When the add-on says that a monitor was unplugged, that display goes away after about 3 seconds, and the other one stays.

Loading a driver from a separate file on BOOT was the alternative. It needs memory, mappings and a loader before the root volume is available. The slot limits an add-on to 64 KiB. A new `kernel_2712.img` has an empty slot, so install the add-on again after each update.

## Common build problems

| Symptom | Check |
| --- | --- |
| Missing device tree | Check that `PECTIN_INPUTS/firmware/` contains [all device trees and overlays](#device-trees). |
| Kernel or archive rejected | Confirm the macOS build and original archive versions. The build checks their identities before proceeding. |
| Signature or plug-in mismatch | Use the kernel and signed plug-in from the same build. Rebuild the pair if either component changed. |
| Unexpected hardware name | `VirtualMac2,1` is the macOS model identifier. System Information also shows the Raspberry Pi product name. A model change can reset the [computer name](https://support.apple.com/guide/mac-help/mchlp2322/mac) and network preferences. |

[Hardware results](status.md) · [40-pin header](header.md) · [Cooling and monitoring](cooling.md)

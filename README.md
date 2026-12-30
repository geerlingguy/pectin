<h1 align="center">
  <a href="assets/pectin.svg#gh-light-mode-only"><img src="assets/pectin-black.svg" alt="pectin" width="216"></a>
  <a href="assets/pectin.svg#gh-dark-mode-only"><img src="assets/pectin-white.svg" alt="pectin" width="216"></a>
</h1>

<p align="center"><b>macOS on a Raspberry Pi.</b><br>The Mac desktop you know, on a computer that fits in your hand.</p>

<p align="center">
  <a href="#getting-started">Get started</a> ·
  <a href="#tested-boards">Tested boards</a> ·
  <a href="#what-doesnt-work">What doesn’t work</a> ·
  <a href="docs/">Docs</a> ·
  <a href="https://github.com/Cam396/ProjectMalum">Project Malum</a> (sister project)
</p>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/readme/overview-dark.webp">
  <img src="assets/readme/overview.webp" alt="Pectin, macOS on a Raspberry Pi: Metal, dual display, Wi-Fi and Bluetooth, up to 120 fps, 40-pin GPIO header, easy to undo, open source">
</picture>

Pectin runs macOS directly on a Raspberry Pi 5, Compute Module 5 or Raspberry Pi 500+. No virtual machine. macOS runs from its own drive, so going back is as easy as unplugging it.

Pectin is experimental. The results below cover **macOS 27.2.1 (26B131)**. [Get started](#getting-started) with a spare drive.

## All your ports

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/readme/io-dark.webp">
  <img src="assets/readme/io.webp" alt="The ports of a Raspberry Pi 5: 40 pins with GPIO, UART, I2C and SPI, PCIe for NVMe SSDs, two HDMI ports, four USB ports, Ethernet, camera, Wi-Fi with Bluetooth, and microSD">
</picture>

The results on this page apply to the Pi 5 unless a row names another board.

| Feature | Status | Notes |
| --- | --- | --- |
| USB | Works | Runs on [Apple’s own USB driver](docs/apple-usb.md). |
| USB-C | Works | [Network connection](docs/usb-c.md) to a Mac over the cable that powers the Pi. Tested on the Pi 500+. [USB devices](docs/usb-c.md#usb-devices) are in testing. |
| GPIO | Works | Inputs, outputs, pull resistors, edge interrupts, PWM and clock outputs. |
| UART, I²C and SPI | Ongoing | UART0, I²C1 and SPI0 are available in macOS, and more I²C and SPI buses on free pins. |
| Camera | Works¹ | Camera Module 2 (IMX219) on CAM0, in QuickTime. |

## Displays

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/readme/displays-dark.webp">
  <img src="assets/readme/displays.webp" alt="Two screens, one Pi: 4K at 60 Hz, 1440p at 144 Hz, ultrawide at 120 Hz, hot-plug any time">
</picture>

| Feature | Status | Notes |
| --- | --- | --- |
| Two displays | Works | For example **4K at 60 Hz and 1440p at 144 Hz**. |
| Display settings | Works | Resolution, refresh rate and scaling in System Settings, including ultrawide at 120 Hz. |
| Hot-plugging | Works | Without a display, macOS uses a virtual 1080p desktop. |
| HDMI audio | Partial | With volume keys and mute. 5.1 and 7.1 are untested. |

## Graphics

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/readme/graphics-dark.webp">
  <img src="assets/readme/graphics.webp" alt="Metal: GPU-accelerated graphics on VideoCore VII, up to 120 fps, HiDPI and Liquid Glass">
</picture>

Up to [120 fps](https://github.com/Cosmo/pectin/commit/890c130) on a high refresh rate display.

| Feature | Status | Notes |
| --- | --- | --- |
| Desktop graphics | Works | GPU-accelerated, with a hardware cursor on both displays. Moving large windows can still stutter. |
| Metal apps | Partial | Rendering and compute on the Pi 5 and CM5. App compatibility varies, and compiling new shaders can cause pauses. |
| Safari | Partial | Some icons can be missing. [Issue 29](https://github.com/Cosmo/pectin/issues/29) has a workaround. |
| HEVC playback | Works | Decoded in hardware. |

## Network

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/readme/network-dark.webp">
  <img src="assets/readme/network.webp" alt="Wi-Fi with WPA3 and WPA2, Gigabit Ethernet, Bluetooth and SSH">
</picture>

| Feature | Status | Notes |
| --- | --- | --- |
| Wi-Fi | Works¹ | WPA2-Personal and WPA3-Personal, from the macOS Wi-Fi menu. |
| Bluetooth | Works | |
| Gigabit Ethernet and SSH | Works | On all three boards. |

## Storage

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/readme/storage-dark.webp">
  <img src="assets/readme/storage.webp" alt="Boot from anywhere: NVMe at over 500 MB/s, USB or microSD. Easy to swap, one drive per system">
</picture>

| Feature | Status | Notes |
| --- | --- | --- |
| USB | Works | Start from an SSD, an NVMe enclosure or an SD card reader. |
| NVMe | Works | Start from an SSD on all three boards. A PCIe HAT on the Pi 5 reads at over 500 MB/s. Health and temperature in Stats. The controller must support 4 KiB memory pages. |
| Built-in microSD reader | Works | Starts macOS, too. |
| eMMC | Testing | On the Compute Module 5. |
| Network boot | Testing | Over Ethernet. |

## Cooling

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/readme/cooling-dark.webp">
  <img src="assets/readme/cooling.webp" alt="Quiet when idle, fast when busy: up to 2.4 GHz, your fan curve from config.txt, and readings in Stats">
</picture>

| Feature | Status | Notes |
| --- | --- | --- |
| Automatic speed | Works | 1.5 to 2.4 GHz, depending on the load. |
| Fan | Works | Automatic, following your Raspberry Pi [fan settings](docs/cooling.md). |
| Monitoring | Works | Temperature, clock and fan speed in Stats. |

## Native on your Pi

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/readme/system-dark.webp">
  <img src="assets/readme/system.webp" alt="System Information on a Raspberry Pi 5: BCM2712 with 4 cores, 8 GB LPDDR4X, RP1 Gigabit Ethernet and CYW43455 Wi-Fi">
</picture>

System Information on a Pi 5 with 8 GB:

| Model | Raspberry Pi 5 |
| --- | --- |
| **Chip** | Broadcom BCM2712, 4 cores |
| **Memory** | 8 GB LPDDR4X |
| **Graphics** | Broadcom BCM2712, Metal supported |
| **Wi-Fi** | Broadcom CYW43455, 802.11 a/b/g/n/ac |
| **Ethernet** | Raspberry Pi RP1, 1 Gb/s |
| **Audio** | HDMI, 2 channels, 48 kHz |
| **Card reader** | Built in SD Card Reader |

¹ Demonstrated on an earlier build. See the [hardware test results](docs/status.md) for measurements and limitations.

## What doesn’t work

- Apple Pay, FairPlay-protected media and other features that need Apple’s [Secure Enclave](docs/keystore.md#security-model-and-tradeoffs)
- The Neural Engine, which the Pi doesn’t have

## Tested boards

| Board | Tested memory | Boot drive |
| --- | --- | --- |
| **Raspberry Pi 5** | 8 GB | USB SSD or microSD card |
| **Compute Module 5** on the CM5 IO Board | 4 GB | PCIe NVMe SSD or USB SSD¹ |
| **Raspberry Pi 500+** | 16 GB | Internal NVMe SSD, SD card in a USB reader or USB SSD |

See [USB startup limitations](docs/apple-usb.md#usb-startup) and the [hardware test results](docs/status.md).

## Getting started

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/readme/start-dark.webp">
  <img src="assets/readme/start.webp" alt="One command: ./pectin-prepare. For Pi 5, 500+ and CM5, and easy to undo">
</picture>

You need a supported board, an Apple silicon Mac and a spare USB drive, NVMe SSD or SD card with at least 32 GB. **Preparation erases the entire drive.** Read the [installer guide](tools/prepare/README.md) first, then run

```sh
./pectin-prepare
```

The installer downloads macOS from Apple, checks it and writes the drive. Connect the drive to the Pi and power it on. The [first startup](tools/prepare/README.md#first-startup) can take a quarter of an hour.

For an existing installation, follow the [runtime build guide](docs/runtime.md).

[40-pin header and pinout](docs/header.md) · [USB-C port](docs/usb-c.md) · [Displays](docs/displays.md) · [Keystore](docs/keystore.md) · [Rosetta 2](docs/rosetta.md) · [UART debugging](docs/uart.md) · [Cooling and fan control](docs/cooling.md) · [Developer tools](tools/README.md)

## Malum and Pectin

*Malum* is Latin for apple. Pectin is what you find inside one.

Three people, two projects, one goal: macOS running directly on a Raspberry Pi.

[Cam396](https://github.com/Cam396) started [Project Malum](https://github.com/Cam396/ProjectMalum), [Cosmo](https://github.com/Cosmo) started [Pectin](https://github.com/Cosmo/pectin), and [Jeff Geerling](https://github.com/geerlingguy) helps build both. Jeff brings deep Raspberry Pi knowledge, plenty of hardware and the crazy experiments, like [an AMD graphics card on a Pi](https://github.com/Cosmo/pectin/issues/13).

We’ve been in touch almost from the start. We share code, ideas and test results, and what works in one project often ends up in the other.

**Which one should I pick?** Both give you the real macOS desktop, and both aim to make it feel like Apple built it for the Pi. Malum gives you more options to tune it your way. Pectin keeps it simple, with defaults picked for you. Each runs from its own drive, so you can try both.

**Why not a single repo?** With two, we can try different ideas at the same time and keep what works best.

## Thanks

Pectin builds on work by **Cam396**, whose [Project Malum](https://github.com/Cam396/ProjectMalum) showed how to adapt an Apple kernelcache for the Raspberry Pi. See the [acknowledgments](ACKNOWLEDGMENTS.md) for everyone else.

## License

The [MIT license](LICENSE) covers original Pectin code and documentation. Third-party components retain their own terms. See the [credits and license notices](ACKNOWLEDGMENTS.md) and [runtime distribution notes](docs/runtime.md#runtime-distribution).

Pectin is an independent project and is not affiliated with Apple or Raspberry Pi. Mac and macOS are trademarks of Apple Inc. Raspberry Pi is a trademark of Raspberry Pi Ltd.

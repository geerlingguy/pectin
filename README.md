<h1 align="center">
  <a href="assets/pectin.svg#gh-light-mode-only"><img src="assets/pectin-black.svg" alt="pectin" width="216"></a>
  <a href="assets/pectin.svg#gh-dark-mode-only"><img src="assets/pectin-white.svg" alt="pectin" width="216"></a>
</h1>

**Run macOS directly on a Raspberry Pi.** Boot from a USB SSD or NVMe drive, use two HDMI displays with a Metal-accelerated desktop, and access the Pi’s 40-pin header from macOS.

pectin is experimental. The hardware results below cover **macOS 27.2.1 (26B131)**.

## Tested boards

| Board | Tested memory | Boot drive |
| --- | --- | --- |
| **Raspberry Pi 5** | 8 GB | USB SSD |
| **Compute Module 5** on the CM5 IO Board | 4 GB | PCIe NVMe SSD or USB SSD¹ |
| **Raspberry Pi 500+** | 16 GB | USB SSD or internal NVMe SSD¹ · Experimental |

The 500+ reached the desktop with the standard installer kernel. [First startup and setup](tools/prepare/README.md#first-startup) took about 13 minutes in one test.

## What works?

These results apply to the Pi 5 unless a row names another board.

### Desktop and media

| Feature | Status | What you can do |
| --- | --- | --- |
| Dual HDMI | Works | Extend the desktop across two monitors, including **1440p at 144 Hz and 1080p at 120 Hz simultaneously**. |
| HiDPI and scaling | Works | Set the resolution, refresh rate and scaling for each display in System Settings. |
| 4K and ultrawide | Works¹ | Run a single display at 4K 60 Hz or 2560 × 1080 at up to 120 Hz. |
| Headless use and HDMI hot-plugging | Works | Boot without a monitor and connect one later. macOS provides a virtual 1080p desktop in the meantime. |
| Desktop graphics | Works | Use a GPU-accelerated desktop with a hardware cursor on both displays. Fast window movement can still stutter. |
| Metal apps | Partial | Run rendering and compute workloads on the Pi 5 and CM5. App compatibility varies, and compiling new shaders can cause pauses. |
| Safari | Works | Browse pages that use JavaScript and HTML Canvas. |
| HEVC playback | Partial | Hardware decoding is limited to the 8 GB Pi 5 revision `d04170`. Playback can drop frames at 1080p60. |
| HDMI audio | Partial | 48 kHz stereo works when the output appears. It can be missing after startup. |
| CSI-2 camera | Works¹ | Capture color video in QuickTime with an IMX219 camera connected to CAM0. |

### Networking and storage

| Feature | Status | What you can do |
| --- | --- | --- |
| Gigabit Ethernet and SSH | Works | Connect over Ethernet and log in remotely on all three boards. |
| Wi-Fi | Works¹ | Find and join WPA2-Personal and WPA3-Personal networks from the macOS Wi-Fi menu. |
| Bluetooth | Partial | Pair a Bluetooth mouse.¹ Turning Bluetooth on can take several attempts. |
| USB peripherals | Works | Use keyboards, mice and external drives alongside a USB startup disk. |
| NVMe on CM5 | Works | Boot directly from an SSD and check its health and temperature in Stats. The controller must support 4 KiB memory pages. |
| Built-in microSD reader | Partial | Read files from a card.¹ By default, the driver allows writes only to a recognized startup card when the Pi boots from SD. |

### Raspberry Pi hardware

| Feature | Status | What you can do |
| --- | --- | --- |
| GPIO | Works | Read and drive pins, configure pull resistors and receive rising and falling edge interrupts. |
| UART | Partial | Open UART0 as a macOS serial port. Internal loopback works at 115200 baud. |
| I²C and SPI | Partial | Access I²C1 and SPI0 through macOS. External peripherals are untested. |
| CPU monitoring | Works | See all four Cortex-A76 cores and the live 1.5–2.4 GHz clock in Stats. |
| Cooling | Works | Monitor chip temperature and fan RPM. Automatic fan control follows the Raspberry Pi firmware settings. |

¹ Demonstrated on an earlier build. See the [hardware test results](docs/status.md) for measurements and limitations.

## Getting started

For a fresh installation, run `./pectin-prepare` on an Apple silicon Mac with a spare external drive or SD card. Read the [guided installer instructions](tools/prepare/README.md) first. The direct-boot layout is experimental. The Mac prepares the volumes before writing the drive.

For an existing installation, follow the [runtime build guide](docs/runtime.md).

[40-pin header and pinout](docs/header.md) · [Cooling and fan control](docs/cooling.md) · [Developer tools](tools/README.md) · [Acknowledgments](ACKNOWLEDGMENTS.md)

## License

The [MIT license](LICENSE) covers original pectin code and documentation. Third-party components retain their own terms. See the [credits and license notices](ACKNOWLEDGMENTS.md) and [runtime distribution notes](docs/runtime.md#runtime-distribution).

# Hardware results and limitations

All three boards reached the desktop with hardware acceleration on **macOS 27.2.1 (26B131)**. These results cover tests through 16 December 2026 and refer to the Pi 5 unless otherwise indicated. Later results give their own date.

## Tested configurations

| Board | Startup disk | Confirmed on this configuration |
| --- | --- | --- |
| Raspberry Pi 5, 8 GB | USB SSD | Four cores, accelerated desktop, dual HDMI, USB input and storage, Ethernet, SSH and the [40-pin header](header.md) |
| Compute Module 5, 4 GB, CM5 IO Board | PCIe NVMe SSD | Four cores, accelerated 1080p desktop, Ethernet, SSH, automatic cooling and [NVMe health reporting](#compute-module-5-with-nvme) |
| Raspberry Pi 500+, 16 GB | USB SSD | Four cores, accelerated 720p desktop, Ethernet and SSH. macOS detected the integrated keyboard and the internal 256 GB NVMe drive. |

On the 500+, two USB boots reached Finder using `bcm2712-rpi-500.dtb` and a GPIO serial console. A separate direct-boot installation on an internal 256 GB NVMe SSD reached the desktop with a diagnostic kernel using the [dedicated UART10 console](uart.md). The firmware handed off with the PCIe link down and the NVMe driver brought it back up. The name and password screen avoided a repeated SecurityAgent crash while rendering account pictures.

A subsequent fresh installation on the 500+ reached the desktop with the standard quiet kernel and the installer’s name and password screen. [First startup](../tools/prepare/README.md#first-startup) took about 13 minutes including interactive setup. The test did not isolate the cause of the earlier boot delay or measure subsequent startups.

System Information shows the Raspberry Pi product name, board-derived serial number and installed memory. The macOS model identifier `VirtualMac2,1` is expected. A 2 GB configuration remains unverified.

## Displays and desktop

On the Pi 5, System Settings extended the desktop across both HDMI outputs. Both monitors ran simultaneously at the following settings.

| HDMI signal | Refresh rate | Desktop |
| --- | ---: | --- |
| 2560 × 1440 | 144 Hz | 1280 × 720 HiDPI |
| 1920 × 1080 | 120 Hz | 1920 × 1080 |

The hardware pointer crossed between displays and stayed aligned through scaling changes. Hot-plugging worked from zero to one to two displays. Starting with both cables disconnected produced a virtual 1920 × 1080 desktop at 60 Hz. Connecting a monitor replaced it.

Fast window movement can stutter even at high HDMI refresh rates. The desktop can also be busy for several minutes after startup, and opening an app for the first time can pause while Metal compiles shaders.

On the 8 GB Pi 5 at 1920 × 1080 and 120 Hz, dragging one Finder window over another produced about **18 confirmed primary buffer changes per second**. The two 12-second trials recorded 182 and 183 changes in the roughly ten seconds of each drag covered by complete counter intervals. Two buffers can contain identical pixels, so this measures buffer changes rather than unique images.

## Graphics and media

| Feature | Hardware result | Limit |
| --- | --- | --- |
| Metal | The Pi 5 and CM5 rendered all nine fixed test scenes. Compute results matched the CPU reference across 5,120 values. | Supported features vary by app. The driver reports a subset of Metal capabilities. |
| Safari | JavaScript ran and Canvas returned all 11 expected gray levels. | The test covers pixel accuracy on a local page. Browser speed was not measured. |
| HEVC | Two warm 1080p60 runs dropped 129 of 1,126 frames and 124 of 1,122 frames at the 20.2-second sample. The first launch stalled, advancing only 3.7 seconds in 23.3 seconds. In a test player on the Pi 500+ with the [faster memory setting](memory.md), the 4K Golden Gate wallpaper showed 30 pictures per second, a 1080p60 10-bit video about 55, and two 4K60 10-bit videos about 24 and 15. With the default setting it was 24 to 29, 41, 11 and 16. | The [hardware decoder](../drivers/video/hevc_engine.cpp) runs on BCM2712 boards with up to 16 GB of memory. It skips pictures it has no time for. |
| HDMI audio | Stereo output at 48 kHz has worked on the Pi 5. | The audio device can be missing after startup. |

The Pi 5 took 481 ms and 2,458 ms to compile and draw two [offscreen test scenes](../tests/pi/pressure.m). Repeating the draws took 0.5 ms and 2.0 ms. Both images matched the Apple silicon reference. Each timing comes from a single draw with no control over the cache state.

### Music

Music 1.7.2 opened on the Pi 500+, created its library and played a local AAC file over HDMI. At every launch it shows “An unknown error occurred (-42408)” because [FairPlay](keystore.md#security-model-and-tradeoffs) is unavailable. Click **OK** to continue. Protected songs don’t play.

The installer turns off `fairplayd`. On the Pi this service exits before it answers, and Music and its library agent wait for it forever. On an existing installation, turn it off once and restart:

```sh
sudo launchctl disable system/com.apple.fairplayd
```

### High CPU usage at the login window

While no one is signed in, `audiomxd` and `configd` keep the CPU busy and at full clock speed ([issue #21](https://github.com/Cosmo/pectin/issues/21)). On the Pi 500+ they used about 80% and 40% of a core after logging out.

Sign in, then lock the screen with **Apple menu → Lock Screen** (Control-Command-Q) instead of logging out. With the screen locked, both processes stay at 0%. A video wallpaper uses more than three cores for about half a minute after locking. Then it stops and the CPU clocks down again.

## Networking and peripherals

- **Ethernet and USB.** All three boards negotiated gigabit Ethernet. On the Pi 5 a USB keyboard, mouse and second drive worked alongside the USB system disk.
- **Wireless.** The Pi 5 Wi-Fi interface turns on and off in macOS. Bluetooth can take several attempts to turn on.
- **microSD.** macOS starts from the built-in slot of a Pi 5 or from a USB reader.
- **Benchmark uploads.** en0 carries `IOPrimaryInterface`, so apps that hash the primary MAC (Geekbench's system ID) find it, and `/chosen` reports `effective-production-status-ap = 1` because the vma2 DeviceTree's 0 marks a dev-fused prototype that the Geekbench Browser drops. The kernel also boots with `-engineering_sample_hide_status`, so `hw.engineering_sample` reads 0; Geekbench checks it too. The boot argument `pectin_devfused=1` keeps the booted production status.
- **40-pin header.** GPIO17 passed input, output and interrupt checks. UART0 passed internal loopback at 115200 baud. I²C1 reported no device on an empty bus and SPI0 completed a four-byte transfer at 1 MHz. Tests did not include external serial, I²C or SPI peripherals.

## Compute Module 5 with NVMe

The CM5 booted from a SanDisk SSD Plus 250 GB A3N on the CM5 IO Board. NVMe controllers must accept 4 KiB memory pages. System Information reported S.M.A.R.T. status as Verified. Stats 3.1.4 displayed temperature, health and lifetime counters. See the [NVMe health check](../tests/pi/nvme_smart.c).

On a Pi 5 with a Phison E13 (PS5013) on a PCIe HAT, sequential 1 GiB writes ran at about 30 MB/s at both Gen 2 and Gen 3 x1. The driver mapped the whole request buffer, up to 64 MiB, before every NVMe command. Mapping it once per request raised writes to 391 MB/s at Gen 3 x1, with file reads at 464 MB/s and raw reads at 590 MB/s. A SHA-256 round trip of 512 MiB of random data matched.

DRAM-less controllers keep part of their mapping tables in a host memory buffer (HMB). The driver offers the size the controller prefers, capped at 128 MiB as Linux does by default, in contiguous chunks of up to 4 MiB. It respects the controller's minimum size, minimum descriptor size and descriptor limit, and offers the same buffer again after a controller reset. `HMBPreferredPages` and `HMBAllocatedPages` on `IONVMeController` show the request and the allocation. The boot argument `pectin_nvme_hmb_mb=<MiB>` changes the cap, and `0` turns the buffer off. The HMB made no measurable difference to sequential `dd` throughput on the E13. Its effect on random I/O has not been measured.

The USB SanDisk Extreme Pro DDE1 reported S.M.A.R.T. as unsupported on both a Pi 5 and a Mac. The two tests used different units. NVMe health reporting does not imply USB passthrough.

## Interrupts under load

On 22 December 2026, the 8 GB Pi 5 ran with [native interrupt delivery](runtime.md#interrupt-delivery) and all four cores busy. The first build counted interrupts and still contained the relay, switched off. The second is the build without the relay.

| Measurement | Counting build, 3 minutes | Without the relay, 70 seconds |
| --- | --- | --- |
| Extra delay on a 5 ms sleep, median | 1.8 ms | 1.4 ms |
| 99th percentile | 11.6 ms | 5.6 ms |
| Longest | 58.7 ms | 20.0 ms |
| USB disk writes | 3 GB at 324 to 338 MB/s | 3 GB at 347 MB/s |
| Uncached USB disk reads | Not tested | 19.4 GB at 383 MB/s |

The counting build relayed no interrupts and lost no USB interrupts. It also received 1.5 GB over Ethernet during the run, and the mouse pointer stayed smooth. The runs used different disk and network loads, so the delays are not a direct comparison.

The build without the relay also completed a three-minute run with 1.5 GB of network traffic. The system clock was corrected forward by 18.8 seconds during that run, which hides its longest delay. The 70-second run used a clock that such corrections do not affect. The counting build was measured with the system clock. A 654 ms delay in one of its shorter runs may have been a similar correction. Native delivery is untested on the CM5 and Pi 500+.

## Monitoring and cooling

The Pi 5 and CM5 followed the firmware fan curve and reported RPM. A privileged Pi 5 test requested 6,000 RPM and settled between 5,952 and 6,013 RPM. Releasing control or closing the connection restored automatic operation. See [cooling and manual control](cooling.md).

### Interpreting hardware readings

- Stats showed four Cortex-A76 cores on the Pi 5. The cores share one clock that varied from 1.5 to 2.4 GHz.
- Multiple temperature labels can refer to the same chip sensor. [Power rail readings](cooling.md#power-readings) cannot establish total board or CPU power.
- GPU renderer and tiler percentages include overlapping work. Adding them double-counts activity.

## Results from earlier builds

A superscript ¹ in the [README](../README.md) refers to the results below.

| Configuration | Demonstrated behavior |
| --- | --- |
| Pi 5, single monitor | 3840 × 2160 at 60 Hz with HiDPI and 2560 × 1080 at up to 120 Hz |
| Pi 5, built-in wireless | Scanning and joining WPA2-Personal and WPA3-Personal networks through macOS, obtaining an IP address and exchanging data |
| Pi 5, Bluetooth | Pairing and using a Bluetooth mouse |
| Pi 5, CSI-2 camera | QuickTime captured color video from an IMX219 on CAM0 |
| CM5, storage | USB startup and APFS TRIM on NVMe |

[Build the runtime](runtime.md)

# Apple USB on RP1

Apple’s `AppleUSBXHCIPCI` driver manages both RP1 USB controllers. Each controller appears as a PCI device. The [interrupt router](../platform/bcm2712/rp1_msi.cpp) combines [all event ring signals](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/include/dt-bindings/mfd/rp1.h#L131-L140) for each controller into one level-triggered MSI-X vector and re-arms RP1 `IACK` after `AppleUSBXHCI::interruptOccurred` drains the event rings.

## USB startup

- Drives from older versions of `pectin-prepare` all have the same APFS container UUID. With two of them connected, macOS can mix them up and stop at startup, so connect only one. Newly prepared drives each have their own.
- When booting from USB, the startup keystore persists in the drive's keystore partition. pectin reads and writes it through Apple's `IOBlockStorageDriver`, below the mounted volumes. A drive without that partition keeps the keystore in memory, and credentials stored there are lost on restart.

## Sleep

USB stays on while the Pi sleeps, and every event of a USB controller ends the sleep. macOS normally stops USB and waits for a wake signal from the keyboard. The [firmware of the Raspberry Pi keyboards](https://github.com/raspberrypi/vial-qmk) leaves that signal out.

- **Power.** The PCI bridge above both controllers gets a [second power parent](../drivers/usb/usb_sleep.hpp) that never turns off, so macOS keeps everything below it on.
- **Repeated reports.** macOS asks some keyboards to repeat their report every few milliseconds. Pectin turns that request into "only on a change" (HID 1.11, section 7.2.4), also while the Pi is awake.
- **Frame counter.** A running controller reports each wrap of its frame counter, about every two seconds. That report is off during sleep.
- **Events while falling asleep.** macOS suspends its keyboard and mouse driver up to 0.06 seconds before the board sleeps, or about 1.5 seconds with a USB disk that it has to switch off. After a report in that time nobody asks the device for the next one, so it could not wake the Pi. Data from an interrupt endpoint in that time therefore ends the sleep at once. Keyboards and mice use such endpoints. Disks use bulk endpoints, so their last transfers don't count.

## Source and credit

pectin adapts [Cam396’s USB bridge for Project Malum](https://github.com/Cam396/ProjectMalum/blob/65bfb7f8b981480df144823606b36a1d17c553d5/docs/APPLE-USB-STACK.md). Copyright (c) 2026 cam396. See [Project Malum’s MIT license and scope note](../third_party/licenses/cam396.txt).

| Project Malum | pectin |
| --- | --- |
| [apple_usb.cpp](https://github.com/Cam396/ProjectMalum/blob/65bfb7f8b981480df144823606b36a1d17c553d5/malum-kext/apple_usb.cpp) | The [PCI bridge](../drivers/usb/apple_usb_bridge.hpp) and [startup hooks](../drivers/usb/apple_usb.cpp) use RP1 discovery and a bounded [controller reset](../drivers/usb/xhci_handoff.hpp). [DMA hooks](../drivers/usb/apple_usb_dma.cpp) use pectin’s PCIe window and [Darwin declarations](../kernel/runtime/darwin_abi.hpp). |
| [apple_usb_patches.py](https://github.com/Cam396/ProjectMalum/blob/65bfb7f8b981480df144823606b36a1d17c553d5/malum-kext/apple_usb_patches.py) and [gen_vma2_kpi.py](https://github.com/Cam396/ProjectMalum/blob/65bfb7f8b981480df144823606b36a1d17c553d5/malum-kext/gen_vma2_kpi.py) | [USB bindings and image checks](../kernel/interfaces/apple_usb.py) use pectin’s [ABI bindings](../kernel/interfaces/bindings.py), [fileset reader](../kernel/fileset.py) and [ARM64 branch encoder](../kernel/translation/el1.py) to preserve the [chained import format](https://github.com/apple-oss-distributions/dyld/blob/main/include/mach-o/fixup-chains.h). |
| [apple_usb_dt.py](https://github.com/Cam396/ProjectMalum/blob/65bfb7f8b981480df144823606b36a1d17c553d5/malum-kext/apple_usb_dt.py) | The [kernel packer](../kernel/pack.py) adds the [PCI bridge properties](../platform/device-tree/usb_bridge.py) to the device tree. |

Hardware references include the [RP1 peripherals manual, section 6.2](https://pip-assets.raspberrypi.com/categories/892-raspberry-pi-5/documents/RP-008370-DS-1-rp1-peripherals.pdf#page=81), Raspberry Pi’s [RP1 USB nodes](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/arch/arm64/boot/dts/broadcom/rp1.dtsi#L1060-L1110), [RP1 trigger modes](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/mfd/rp1.c#L111-L131) and [BCM2712 MIP register layout](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/irqchip/irq-bcm2712-mip.c#L14-L25).

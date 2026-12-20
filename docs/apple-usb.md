# Apple USB on RP1

Apple’s `AppleUSBXHCIPCI` driver manages both RP1 USB controllers. Each controller appears as a PCI device. The [interrupt router](../platform/bcm2712/rp1_msi.cpp) combines [all event ring signals](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/include/dt-bindings/mfd/rp1.h#L131-L140) for each controller into one interrupt for the driver.

## USB startup

- If the USB drive and an internal NVMe drive share APFS identifiers, macOS can fail to mount Preboot. Use one of those drives at a time.
- When booting from USB, the startup keystore persists in the drive's keystore partition. pectin reads and writes it through Apple's `IOBlockStorageDriver`, below the mounted volumes. A drive without that partition keeps the keystore in memory, and credentials stored there are lost on restart.

## Source and credit

pectin adapts [Cam396’s USB bridge for Project Malum](https://github.com/Cam396/ProjectMalum/blob/65bfb7f8b981480df144823606b36a1d17c553d5/docs/APPLE-USB-STACK.md). Copyright (c) 2026 cam396. See [Project Malum’s MIT license and scope note](../third_party/licenses/cam396.txt).

| Project Malum | pectin |
| --- | --- |
| [apple_usb.cpp](https://github.com/Cam396/ProjectMalum/blob/65bfb7f8b981480df144823606b36a1d17c553d5/malum-kext/apple_usb.cpp) | The [PCI bridge](../drivers/usb/apple_usb_bridge.hpp) and [startup hooks](../drivers/usb/apple_usb.cpp) use RP1 discovery and a bounded [controller reset](../drivers/usb/xhci_handoff.hpp). [DMA hooks](../drivers/usb/apple_usb_dma.cpp) use pectin’s PCIe window and [Darwin declarations](../kernel/runtime/darwin_abi.hpp). |
| [apple_usb_patches.py](https://github.com/Cam396/ProjectMalum/blob/65bfb7f8b981480df144823606b36a1d17c553d5/malum-kext/apple_usb_patches.py) and [gen_vma2_kpi.py](https://github.com/Cam396/ProjectMalum/blob/65bfb7f8b981480df144823606b36a1d17c553d5/malum-kext/gen_vma2_kpi.py) | [USB bindings and image checks](../kernel/interfaces/apple_usb.py) use pectin’s [ABI bindings](../kernel/interfaces/bindings.py), [fileset reader](../kernel/fileset.py) and [ARM64 branch encoder](../kernel/translation/el1.py) to preserve the [chained import format](https://github.com/apple-oss-distributions/dyld/blob/main/include/mach-o/fixup-chains.h). |
| [apple_usb_dt.py](https://github.com/Cam396/ProjectMalum/blob/65bfb7f8b981480df144823606b36a1d17c553d5/malum-kext/apple_usb_dt.py) | The [kernel packer](../kernel/pack.py) adds the [PCI bridge properties](../platform/device-tree/usb_bridge.py) to the device tree. |

Hardware references include the [RP1 peripherals manual, section 6.2](https://pip-assets.raspberrypi.com/categories/892-raspberry-pi-5/documents/RP-008370-DS-1-rp1-peripherals.pdf#page=81), Raspberry Pi’s [RP1 USB nodes](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/arch/arm64/boot/dts/broadcom/rp1.dtsi#L1060-L1110), [RP1 trigger modes](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/mfd/rp1.c#L111-L131) and [BCM2712 MIP register layout](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/irqchip/irq-bcm2712-mip.c#L14-L25).

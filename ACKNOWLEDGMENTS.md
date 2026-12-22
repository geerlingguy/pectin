# Acknowledgments

Special thanks to **Cam396** for showing how to adapt an Apple kernelcache for Raspberry Pi in [Project Malum](https://github.com/Cam396/ProjectMalum/tree/a927bb6c66b5605c71ae692988f9a9db268d65f0). Parts of pectin’s kernel translator, drivers and graphics stack build on that work, including the [USB bridge](docs/apple-usb.md#source-and-credit), fixed shader recipes, GPU programs and selected [HDMI settings and register write sequences](drivers/display/hdmi_kms_bcm2712.cpp). [Cam396’s license notice](third_party/licenses/cam396.txt) describes the scope of the MIT license for that work.

Thank you to the ravynOS community and the developers of the open-source projects below.

## Graphics and firmware

- **Mesa** provides the VideoCore VII compiler. The project adapts Mesa’s [V3D submission interface](graphics/v3d/mfv3d.h), [NIR options](graphics/v3d/nir_options.h), [command packing](graphics/v3d/mfv3d_cl.h) and [render jobs](graphics/v3d/mfv3d_job.c). The [Mesa 26.3.2 notices](third_party/licenses/mesa.txt) cover these adaptations from V3D, V3DV and Gallium and the [compiler patches](third_party/mesa/patches/). See also the [Mesa runtime notices](third_party/licenses/mesa-runtime.txt).
- **LLVM** provides the compiler infrastructure for [Metal shader translation](graphics/compiler/). The [LLVM and compiler-rt notices](third_party/licenses/llvm.txt) include the Unicode, OpenBSD, MD5 and xxHash notices for the statically linked LLVM Support library.
- **Trusted Firmware-A** provides the Raspberry Pi startup code used by the [timebase patch](third_party/tf-a/timebase.patch). See the [TF-A 2.16.0 notices](third_party/licenses/tf-a.txt) and [runtime component notices](third_party/licenses/tf-a-runtime.txt).
- **RPi-Distro** packages the [Wi-Fi firmware](https://github.com/RPi-Distro/firmware-nonfree/blob/ebc0604ca8fdb9be70de35de546a665c4b150788/debian/copyright#L597-L599) and [Bluetooth firmware](https://github.com/RPi-Distro/bluez-firmware/blob/6851250bf9d51ff50e3c5b2cf2111e2419d4335b/debian/copyright#L6-L12). See the [Cypress terms](third_party/licenses/cypress.txt) and [Broadcom notice](third_party/licenses/broadcom.txt).

## External GPUs

The [AtomBIOS interpreter](https://github.com/geerlingguy/windfall/blob/master/kernel/atom_bios.cpp) that initializes AMD graphics cards on the external PCIe port is adapted from Linux’s [amdgpu `atom.c`](https://github.com/torvalds/linux/blob/v6.18/drivers/gpu/drm/amd/amdgpu/atom.c), copyright 2008 Advanced Micro Devices, Inc., written by Stanislaw Skowronek, under the MIT license reproduced in that file.

## Camera

The twelve settings in [`imx219_tune`](drivers/camera/cam_rp1_regs.hpp) are adapted from [Zephyr’s IMX219 driver](https://github.com/zephyrproject-rtos/zephyr/blob/b1f715b45efc9d36f757394d7128609842fdc76c/drivers/video/imx219.c#L118-L140), copyright 2022–2023 Circuit Valley and 2024–2025 tinyVision.ai Inc., under the [Apache License 2.0](third_party/licenses/zephyr.txt).

## HEVC

- The decoder uses the [HM-16.22 reference tables](https://vcgit.hhi.fraunhofer.de/jct-vc/HM/-/blob/HM-16.22/source/Lib/TLibCommon/ContextTables.h). Those tables supply the [CABAC initialization values](media/hevc/lib/cabac.h), copyright 2010–2020 ITU/ISO/IEC, under the [HM BSD license](third_party/licenses/hm.txt). The [table generator](tools/hevc/contexts.py) checks the source header’s SHA-256 digest before generating the table.
- **WebKit** provides the two interface headers used to build the VideoToolbox provider. The headers are [external build inputs](docs/runtime.md#local-prerequisites) from a [pinned WebKit revision](media/hevc/spi/WEBKIT.rev), copyright 2020 Apple Inc. See [Apple’s two-clause notice](third_party/licenses/webkit.txt).

## Guided installer

The installer builds [Cam396’s APFS volume helper](https://github.com/Cam396/ProjectMalum/blob/2ef08c9931a2e3b185496e7c0b7191d1db89caf1/malum-xlate/apfs_grow.c) under the [MIT license](third_party/licenses/cam396.txt).

The installer uses [blacktop/ipsw](https://github.com/blacktop/ipsw) to open Apple’s encrypted images. [Raspberry Pi](https://github.com/raspberrypi/firmware) supplies the device trees. RPi-Distro maintains the [wireless](https://github.com/RPi-Distro/firmware-nonfree) and [Bluetooth](https://github.com/RPi-Distro/bluez-firmware) firmware packages.

## Licensing

The [MIT license](LICENSE) covers original pectin code and documentation. Third-party components retain their own terms. The [license directory](third_party/licenses/) contains the notices included in the signed Metal bundle. See [runtime distribution](docs/runtime.md#runtime-distribution) for the scope of those notices and the separate restrictions on Apple software and firmware.

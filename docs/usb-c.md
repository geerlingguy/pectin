# USB-C port

Besides power, the port has two uses: a network connection to a computer, or [USB devices](#usb-devices).

One cable from the Pi’s USB-C port to a computer powers the Pi and makes a network connection between the two. Use it to reach a Pi with no display and no other network, for example with `ssh name@my-pi.local`.

It works between a Pi 500+ and a Mac at about 300 Mbit/s in each direction. Windows and Linux are untested.

## Turning it on

By default, the port takes USB devices on the Compute Module 5 and is for power only on the other boards. For the network connection, change two files:

- At the end of `BOOT/config.txt`, uncomment or add `dtoverlay=dwc2,dr_mode=peripheral`. On a Compute Module 5, also remove `dtoverlay=dwc2,dr_mode=host` under `[cm5]`.
- In `BOOT/cmdline.txt`, add `dwc2,g_ether` to the list of modules: `modules-load=dwc2,g_ether,snd-dummy`. Keep everything on one line.

[Mount BOOT](runtime.md#maintaining-the-boot-volume), edit both, unmount BOOT and restart. If `BOOT/overlays/dwc2.dtbo` is missing, copy it from the [runtime](runtime.md#device-trees). Other USB modules, such as `g_serial`, aren’t supported.

## USB devices

Keyboards, drives, hubs, headsets and webcams can use the port instead. **This mode is in testing.** Use this line in `config.txt`:

```
dtoverlay=dwc2,dr_mode=host
```

`cmdline.txt` can stay as it is. The network connection is off in this mode.

- **Power.** The port is also the Pi’s power input. The Pi needs 5 V and at least 3 A another way, or through a hub that passes that on.
- **Speed.** USB 2.0. The blue ports of a Pi 5 are faster.
- **Sleep.** Only devices that send USB’s own wake signal can wake the Pi from this port. The [Raspberry Pi keyboards](apple-usb.md#sleep) don’t.

## Power

A computer’s port often supplies only 3 A. A Pi 5 then [doesn’t start from a USB drive](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#differences-on-raspberry-pi-5) unless `config.txt` has `usb_max_current_enable=1`.

System Information → Power shows the rating of the power supply.

## How it works

macOS already has the software for connecting one Mac to another over USB. The [driver](../drivers/usb/device/usb_device.cpp) adds what differs on the Pi, the [DWC2 controller](../drivers/usb/device/dwc2.hpp) in the BCM2712. The controller reaches only the first 4 GB of memory, so network data is copied through buffers there. The port uses Raspberry Pi’s USB IDs because a Mac hides the network of a device with Apple’s.

In the mode for USB devices, macOS handles hubs and devices as on its other USB ports. Pectin adds the [host driver](../drivers/usb/host/usb_host.cpp) for the same controller.

# Faster memory

One bootloader setting makes memory up to 70% faster in macOS. It lives in the Pi’s EEPROM, so it applies to every drive you start from and survives reinstalling macOS.

```ini
SDRAM_BANKLOW=3
```

Since December 2024, the Raspberry Pi 5 bootloader arranges memory for kernels that treat it as several NUMA regions, as Raspberry Pi’s Linux kernel does. macOS doesn’t. For kernels without NUMA, [Raspberry Pi suggests](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#SDRAM_BANKLOW) the value 3. **Raspberry Pi OS is fastest with the default**, so restore it if you go back.

## Results

Measured on macOS 27.2.1 (26B131) on 22 and 23 December 2026, before and after the change. Higher is better.

| Test | Pi 5, 8 GB | Pi 500+, 16 GB |
| --- | ---: | ---: |
| Copy memory, one thread | 4.9 → 5.4 GB/s | 3.6 → 5.1 GB/s |
| Copy memory, four threads | 3.4 → 3.4 GB/s | 2.1 → 2.9 GB/s |
| Fill memory, one thread | 7.4 → 11.7 GB/s | 7.2 → 12.4 GB/s |
| Fill memory, four threads | 7.7 → 8.0 GB/s | 6.0 → 8.2 GB/s |
| Image filter, one thread | 21.3 → 19.4 runs/s | 10.8 → 16.9 runs/s |
| File compression, four threads | 89 → 92 runs/s | 72 → 82 runs/s |
| Geekbench 7, single-core / multi-core | 694 / 1649 → 713 / 1722 | Not measured |

The image filter got 9% slower on the Pi 5. The Compute Module 5 hasn’t been tested.

On the Pi 500+, decoding one picture of the 4K Golden Gate wallpaper took 18 ms instead of 28 ms. See the [video results](status.md#graphics-and-media).

## With Raspberry Pi OS

If you have a drive with Raspberry Pi OS, start from it and open the bootloader settings:

```sh
sudo rpi-eeprom-config --edit
```

Add `SDRAM_BANKLOW=3` on its own line, save and restart. All other settings stay as they are. These are Raspberry Pi’s documented steps. The results above were made with a microSD card.

## With a Mac and a microSD card

The Pi’s built-in recovery installs the bootloader from the card. This replaces **all** bootloader settings, so note any you have changed, such as the boot order.

1. In Disk Utility, choose **View → Show All Devices**, select the card itself and erase it with the scheme **Master Boot Record** and the format **MS-DOS (FAT)**. This deletes everything on it.
2. Create the files:

   ```sh
   mkdir pi-memory && cd pi-memory
   source=https://raw.githubusercontent.com/raspberrypi/rpi-eeprom/47a606a66c49b27ab0b2e0eeb94b83af7c2dfb0b
   curl -fLO "$source/firmware-2712/default/pieeprom-2026-12-02.bin"
   curl -fLO "$source/firmware-2712/default/recovery.bin"
   curl -fLO "$source/rpi-eeprom-config"
   python3 rpi-eeprom-config pieeprom-2026-12-02.bin > settings.txt
   echo "SDRAM_BANKLOW=3" >> settings.txt
   ```

3. Add your own settings to `settings.txt`, if you have any. Then build the update:

   ```sh
   python3 rpi-eeprom-config --config settings.txt --out pieeprom.bin pieeprom-2026-12-02.bin
   shasum -a 256 pieeprom.bin | cut -d ' ' -f 1 > pieeprom.sig
   echo "ts: $(date +%s)" >> pieeprom.sig
   ```

4. Copy `recovery.bin`, `pieeprom.bin` and `pieeprom.sig` to the card, not into a folder. Eject it.
5. Shut down the Pi, unplug its power, insert the card and plug the power back in. **Don’t unplug it until the whole screen is green.**
6. Unplug the power, **remove the card** and start the Pi. With the card still inserted, it installs the update again.

This installs the bootloader of 2 December 2026. If your Pi already has a newer one, use the matching file from [Raspberry Pi’s releases](https://github.com/raspberrypi/rpi-eeprom/tree/master/firmware-2712/default) instead. If the Pi no longer starts, install the bootloader from the card again. Compute Modules with eMMC can’t start from a microSD card and need [rpiboot](https://github.com/raspberrypi/usbboot).

## Going back

Follow the same steps without the line `SDRAM_BANKLOW=3`.

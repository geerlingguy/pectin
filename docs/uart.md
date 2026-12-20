# UART debugging

**For a full macOS kernel log, remove only `quiet` from `BOOT/cmdline.txt`.** No rebuild is needed.

## Capture a boot log

1. [Mount BOOT](runtime.md#maintaining-the-boot-volume) on the Pi or, if it won’t start, on another Mac.
2. Edit `cmdline.txt` on one line. **Keep `root=PARTUUID=…` unchanged.** For early [firmware logs](https://www.raspberrypi.com/documentation/computers/config_txt.html#uart_2ndstage), set `uart_2ndstage=1` in `config.txt`.
3. Use the dedicated UART10 debug connector. If it’s inaccessible, [select the 40-pin header](#use-the-40-pin-header) in `config.txt` before unmounting.
4. **Unmount BOOT.** With the Pi off, reconnect the drive if needed and attach a [USB serial probe](https://www.raspberrypi.com/documentation/microcontrollers/debug-probe.html).
5. On the receiving computer, set the serial terminal to **115200 baud, 8N1, no flow control**. Start recording before powering on the Pi.

## Choose how much to log

| macOS logs | Serial options in `cmdline.txt` |
| --- | --- |
| Brief startup messages and errors (default) | `console=serial0,115200 quiet` |
| Verbose | `console=serial0,115200` |
| Off | Remove both options |

Verbose logging can slow startup. After debugging, add `quiet` back and set `uart_2ndstage=0` in `config.txt`. Unmount BOOT before restarting.

## Use the 40-pin header

In your board’s section of `config.txt`, uncomment both lines below. On the standard Pi 5, also comment out `dtparam=uart0=on`.

```ini
enable_rp1_uart=1
dtparam=uart0_console=on
```

With power off, connect **pin 6 (GND)** to ground and **pin 8 (GPIO14, TX)** to RX on a 3.3 V adapter. This reserves GPIO14/15 and disables [UART0 for apps](header.md#uart0-for-apps).

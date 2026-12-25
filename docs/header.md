# The Raspberry Pi 5 header on macOS

Use the 40-pin header for GPIO, UART, I²C and SPI. The [shared configuration](../config/config.txt) enables UART0, I²C1 and SPI0 on the standard Pi 5. For startup logs, see [UART debugging](uart.md).

**GPIO uses 3.3 V logic.** Power down before changing wiring. Match physical positions against the [Raspberry Pi pinout](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#gpio). Software uses GPIO numbers.

| Signal | GPIO numbers | Physical pins |
| --- | --- | --- |
| UART0 TX, RX | 14, 15 | 8, 10 |
| I²C1 SDA, SCL | 2, 3 | 3, 5 |
| SPI0 MOSI, MISO, clock | 10, 9, 11 | 19, 21, 23 |
| SPI0 CE0, CE1 | 8, 7 | 24, 26 |
| GPIO17 example | 17 | 11 |

## Controller discovery

On the Pi, use IORegistry to check which controllers are available. System Information can show an empty SPI section even when the controller is active.

```sh
ioreg -r -c PectinRP1 -w0 -d 2 -l
```

| Controller | IOService class | What to check |
| --- | --- | --- |
| GPIO | `PectinRP1GPIO` | `GPIOPinMask`, `ReservedGPIO`, `ConflictGPIO` and `EdgeInterrupts` |
| UART | `PectinRP1Serial` | Enabled ports and their serial device paths |
| I²C1 | `PectinRP1I2C` | `ClockFrequency` in Hz |
| SPI0 | `PectinRP1SPI` | `ChipSelectMask`, with bit 0 for CE0 and bit 1 for CE1 |

If a controller is missing, check the following settings in the target board’s `config.txt`. A value of `off` disables the interface. Changes take effect at startup. Follow the [boot volume procedure](runtime.md#restarting-a-test-board) before restarting.

```ini
dtparam=uart0=on
dtparam=i2c_arm=on
dtparam=spi=on
```

A controller entry confirms availability of the bus. A `PectinRP1Peripheral` entry describes a device declared by the firmware. Neither establishes that a peripheral is connected or responding. Device-specific protocols still need a client or driver.

## UART0 for apps

Open `/dev/cu.uart0` in your serial app for outgoing connections. The corresponding terminal device is `/dev/tty.uart0`. Match the settings on both ends. We tested 115200 baud, 8 data bits, no parity and 1 stop bit.

If you [route debug output to GPIO14/15](uart.md#use-the-40-pin-header), the console reserves both pins. To use UART0 for apps again, comment out `enable_rp1_uart=1` and `dtparam=uart0_console=on`, enable `dtparam=uart0=on` in your board’s section and restart after unmounting BOOT.

## GPIO, I²C and SPI

Applications use [RP1IO.h](../drivers/gpio/RP1IO.h) and IOKit. Anyone can query controller inventory. Serial ports use ordinary macOS device permissions.

**Pins and buses work without `sudo` for a user who is logged in on the Pi’s desktop.** This includes that user’s SSH sessions. Everyone else needs root. The driver asks macOS with `kIOClientPrivilegeLocalUser` when an app opens the connection, so there is nothing to set up. Every program of a logged-in user can use the pins. We chose this over a managed `gpio` group, as on Raspberry Pi OS, and over running whole apps as root.

1. Match the desired controller with `IOServiceMatching` using `RP1_GPIO_SERVICE`, `RP1_I2C_SERVICE` or `RP1_SPI_SERVICE`.
2. Open connection type 0 with `IOServiceOpen`. Send a zero-initialized `RP1Request` with `version = RP1Version` using `IOConnectCallStructMethod`. Allow space for a full `RP1Reply`.
3. Call `RP1Inventory` before using the controller. Close the connection when finished. The [sample client](../tests/pi/header_io.c) shows complete calls.

### GPIO and interrupts

GPIO0 and GPIO1 are reserved for identification. Enabled interfaces reserve their pins. In a mask, bit *n* represents GPIO *n*.

Claim a pin with `RP1Claim` as an input with an optional pull or an output with its initial level. Claims are exclusive. Use `RP1Read` and `RP1Write` for pin access. `RP1Release` or closing the connection restores the previous configuration.

For a claimed input, call `RP1Watch` with `level = 1` to enable edge interrupts. `RP1Edges` reads and clears the rising and falling counts. Set `timeoutMs` to zero for an immediate read or 1–1000 to wait. Repeated edges can merge before the hardware acknowledges them. Call `RP1Watch` with `level = 0` to stop.

### Bus transfers

| Operation | Addressing and timing | Transfer limits |
| --- | --- | --- |
| `RP1I2CTransfer` | 7-bit addresses `0x08`–`0x77`, 100 or 400 kHz as configured by firmware | Up to 256 bytes each way. A combined write and read uses a repeated start. An address NACK returns `kIOReturnNoDevice`. |
| `RP1SPITransfer` | CE0 or CE1, modes 0–3. Honor the declared device mode and clock limit. | Equal read and write counts of 1–256 bytes. Chip select stays active throughout the transfer. The reply reports the actual clock. |

See [hardware results](status.md#networking-and-peripherals) for the limits of the UART, I²C and SPI tests. The UART test used internal loopback. The I²C and SPI tests ran without external peripherals.

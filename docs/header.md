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
| PWM | 12, 13, 18, 19 | 32, 33, 12, 35 |
| Clock output | 4, 5, 6, 18, 20, 21 | 7, 29, 31, 12, 38, 40 |
| I²C on other pins, SDA and SCL | 4 and 5, 6 and 7, 12 and 13, 22 and 23 | 7 and 29, 31 and 26, 32 and 33, 15 and 16 |
| Second SPI: MISO, MOSI, SCLK | 19, 20, 21 | 35, 38, 40 |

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

### Claim a pin

GPIO0 and GPIO1 are reserved for identification. Enabled interfaces reserve their pins, by default GPIO7 to 11 for SPI0 and GPIO14 and 15 for UART0. In a mask, bit *n* represents GPIO *n*.

Claim a pin with `RP1Claim` as an input with an optional pull or an output with its initial level. Claims are exclusive. Use `RP1Read` and `RP1Write` for pin access. `RP1Release` or closing the connection restores the previous configuration.

A claimed pin can do more than switch:

| Request | Use | Claim | Running pins in `RP1Inventory` | Hardware check |
| --- | --- | --- | --- | --- |
| `RP1Watch`, `RP1Edges` | [Count and time changes](#edges) | Input or output | | [header_edges.c](../tests/pi/header_edges.c) |
| `RP1Pulse` | [PWM](#pwm) | Output | `pulsing` | [header_pwm.c](../tests/pi/header_pwm.c) |
| `RP1Clock` | [Clock output](#clock-output) | Output | `clocking` | [header_clock.c](../tests/pi/header_clock.c) |
| `RP1I2CPins` | [I²C on other pins](#ic-on-other-pins) | 2 inputs | `wired` | [header_i2c.c](../tests/pi/header_i2c.c) |
| `RP1SPIPins` | [SPI on other pins](#spi-on-other-pins) | 1 input, 3 or more outputs | `shifting` | [header_spi.c](../tests/pi/header_spi.c) |

Some pins share a PWM channel, a clock or a bus. Only one of them can use it at a time. The other gets `kIOReturnExclusiveAccess`.

**No `dtoverlay` lines are needed.** On Raspberry Pi OS, overlays such as `pwm`, `i2c2-pi5` and `spi1-1cs` give pins to a function at startup. Here a program does that when it needs the function, without a restart, and other programs can use the pins afterwards.

### See who uses which pin

`RP1Inventory` also works for programs that only show the header. `high` lists the pins that are high right now, including pins that others have claimed. `readable` lists the pins whose input is on. The others always read as low, and most free pins are among them.

The registry entry of each connection lists its claimed pins in `GPIOPinMask` and its program in `IOUserClientCreator`:

```sh
ioreg -rc PectinRP1IOClient
```

### Edges

Call `RP1Watch` with `level = 1` to enable edge interrupts, and with `level = 0` to stop. A pin that runs PWM or a clock can’t be watched, and a watched pin can’t start them.

`RP1Edges` reads and clears the rising and falling counts. Set `timeoutMs` to zero for an immediate read or 1–1000 to wait. Repeated edges can merge before the hardware acknowledges them.

The reply also has the time of each edge, for example to measure the echo of a distance sensor. It is taken when the interrupt arrives, a few microseconds after the edge.

- `times` holds `count` entries in the unit of `mach_absolute_time`. The top bit, `RP1TimeRising`, marks a rising edge.
- One reply has up to 32 times. Read until `count` is zero, even if `edges` is already zero.
- A pin keeps up to 128 times. After that, only the counts go on until you have read all the times, so there is never a gap between two of them.

### PWM

`RP1Pulse` switches an output on and off in hardware, to dim an LED, move a servo or set the speed of a motor. Set `periodNs` to the length of one period, at least 1,000 ns, and `highNs` to the time the pin is high in it. Times are in steps of 20 ns. New values take effect at the end of a period, without a glitch. `RP1Write` returns the pin to a plain output.

| GPIO | PWM0 channel |
| --- | --- |
| 12 | 0 |
| 13 | 1 |
| 14 or 18 | 2 |
| 15 or 19 | 3 |

Each channel has its own period.

### Clock output

`RP1Clock` sends a steady clock to a chip that needs one from outside. Set `hz` to a rate from 1 kHz to 25 MHz. The reply has the exact rate. `RP1Write` returns the pin to a plain output.

| GPIO | Clock |
| --- | --- |
| 4 or 20 | GPCLK0 |
| 5, 18 or 21 | GPCLK1 |
| 6 | GPCLK2 |

The rate comes from the 50 MHz crystal. If it divides 50 MHz evenly, all periods have the same length. Otherwise they differ by up to 20 ns and the average is right.

### I²C on other pins

`RP1I2CPins` sends one transfer over two claimed inputs. Use it for a second device with the same address, or when GPIO2 and 3 are taken. Set `sda` to the GPIO of SDA, `target` to the address and `hz` to 100000 or 400000. SCL is always the next GPIO. Releasing either pin ends the bus.

| SDA, SCL | Bus |
| --- | --- |
| 8, 9 | I2C0 |
| 10, 11 | I2C1, only while the bus on GPIO2 and 3 is off |
| 4, 5 or 12, 13 | I2C2 |
| 6, 7 or 14, 15 or 22, 23 | I2C3 |

The driver turns on the pull-ups of the Raspberry Pi, which are weak. Most modules bring their own. For a bare chip or long wires, add resistors from SDA and SCL to 3.3 V, for example 4.7 kΩ.

### SPI on other pins

`RP1SPIPins` sends one transfer over a second SPI bus, SPI1. All devices on it belong to one program.

1. Claim GPIO19 (MISO) as an input, and GPIO20 (MOSI) and 21 (SCLK) as outputs.
2. Claim one more pin for each device as its chip select, an output with `level = 1`. Do this for all devices before the first transfer, so that none of them listens to the others.
3. Set `target` to the GPIO of chip select, `mode` to 0–3 and `hz` to 100000–50000000.

The driver holds chip select low during a transfer and high otherwise. While the bus runs, its pins refuse `RP1Write`, `RP1Pulse`, `RP1Clock` and new `RP1Watch` requests with `kIOReturnBadArgument`. Releasing a chip select ends the use of one device, releasing GPIO19, 20 or 21 ends the bus.

### Bus transfers

| Operation | Addressing and timing | Transfer limits |
| --- | --- | --- |
| `RP1I2CTransfer` | 7-bit addresses `0x08`–`0x77`, 100 or 400 kHz as configured by firmware | Up to 256 bytes each way. A combined write and read uses a repeated start. An address NACK returns `kIOReturnNoDevice`. |
| `RP1I2CPins` | As above, on two claimed pins. The request chooses 100 or 400 kHz. | As above |
| `RP1SPIPins` | Any pin as chip select, modes 0–3, 100 kHz–50 MHz | As `RP1SPITransfer` |
| `RP1SPITransfer` | CE0 or CE1, modes 0–3. Honor the declared device mode and clock limit. | Equal read and write counts of 1–256 bytes. Chip select stays active throughout the transfer. The reply reports the actual clock. |

See [hardware results](status.md#networking-and-peripherals) for what was tested.

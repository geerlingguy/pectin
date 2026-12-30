# Cooling and monitoring

On a Raspberry Pi 5 or CM5 IO Board with a supported fan, pectin follows the [Raspberry Pi firmware fan curve](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#raspberry-pi-5-fans) automatically. No fan utility is required. **A stopped fan can be normal when the board is cool.**

Firmware checks for a spinning fan during startup. pectin manages the connector only when the firmware enables it and the wiring is recognized. Independently powered fans and other carrier boards may use their own controls.

## Temperature and PWM

The stock curve has four steps. The fan slows down at a lower temperature than the one that raised its speed. For example, after the chip reaches 60 °C, the second step stays active until the temperature drops **below 55 °C**.

| Speed up at | Slow down below | PWM level (0–255) | Approximate duty |
| ---: | ---: | ---: | ---: |
| 50 °C | 45 °C | 75 | 29% |
| 60 °C | 55 °C | 125 | 49% |
| 67.5 °C | 62.5 °C | 175 | 69% |
| 75 °C | 70 °C | 250 | 98% |

The shared boot configuration leaves the firmware curve unchanged. For custom curves, the [firmware settings](https://github.com/raspberrypi/firmware/blob/master/boot/overlays/README) use millidegrees Celsius for `fan_tempN` and `fan_tempN_hyst` and levels from 0 to 255 for `fan_tempN_speed`. Steps are numbered 0–3. Keep temperatures and levels in ascending order.

Apps can tell from `ProcessInfo.thermalState`, as on a Mac, when heat slows the board: it is fair from about 80 °C and serious from 85 °C.

## Monitoring and manual boosts

Run this on the Pi to check fan and chip temperature readings.

```sh
ioreg -r -k Pi5FanRoute -l -w0 -d 1 | grep -E 'Pi5Fan|Pi5SoCTemperature'
```

| Reading | Meaning |
| --- | --- |
| `Pi5SoCTemperatureC` | Chip temperature in °C. Check `Pi5SoCTemperatureValid` before using it. |
| `Pi5FanMode` and `Pi5FanState` | Control mode and current operating state |
| `Pi5FanDutyPercent` | Commanded PWM duty. Actual RPM takes time to settle. |
| `Pi5FanTach` | Measured RPM when `Pi5FanTachValid` is true |
| `Pi5FanControlAvailable` | Whether the controller can accept a manual request |
| `Pi5FanObservedLowRPM` and `Pi5FanObservedHighRPM` | Range learned during this boot |

**Manual control can only increase cooling.** The controller first needs stable measurements at two different automatic speeds. On a cool board it may never observe both. Each restart clears the learned range.

One privileged application at a time can request an RPM within that range. The automatic curve sets the minimum, following the [iStat Menus convention](https://bjango.com/help/istatmenus7/fans/). The fan may run faster than requested. Returning to automatic mode or closing the connection ends the boost.

### Monitoring apps

The [SMC interface](../drivers/sensors/smc_keys.hpp) exposes fan keys as readings and controls become available. The connector supplies no rated RPM limits. Apps that require a fixed minimum or maximum may omit the fan slider.

| Key | Format | Meaning |
| --- | --- | --- |
| `FNum` | `ui8` | Number of managed fans, zero or one |
| `F0Ac` | `flt` | Measured RPM. Present only with a valid tachometer reading. |
| `F0md` | `ui8` | 0 for automatic, 1 for manual. Read-only until manual control is available. |
| `F0Tg` | `flt` | Requested RPM, or zero when idle. Present when manual control is available or active. |

Key names are case-sensitive. RPM values use four-byte little-endian floats. A client must select manual mode and request its target on the same connection.

## Faults and validation

| Symptom | What to check |
| --- | --- |
| No fan listed | Check `Pi5FanRoute`. Zero managed fans can mean a disabled connector, an unrecognized cooling system or an external fan. |
| RPM unavailable | Check the tachometer reading and validity flag. A supported connector without RPM feedback can still follow the automatic curve. |
| Fan runs at full speed | Check chip temperature, `Pi5FanCurveValid` and `Pi5FanState`. Excessive temperature, an invalid curve or failed PWM setup can trigger full cooling on recognized wiring. |
| `feedback lost` | The fan previously reported motion, then had three missing or zero RPM samples while commanded on. Check the fan and its connection. |

A running fan holds its setting through one missed temperature reading. A second miss, or a missing reading while stopped, requests full cooling. The [controller](../drivers/sensors/fan_control.hpp) releases manual control in an emergency. See [hardware results](status.md#monitoring-and-cooling) for the manual boost and automatic return checks.

## Power readings

On the Pi 5, allow the initial 60-second startup period to pass, then check the available power rails.

```sh
ioreg -lw0 | grep '"Pi5PowerRails"'
```

By default, the Pi samples [firmware power rails](https://www.raspberrypi.com/documentation/computers/os.html#pmic_read_adc) every 30 seconds. Each rail can report `Microvolts` and `Microamps`. `Microwatts` appears when both are available from the same sample. Missing readings are omitted.

`EXT5V` reports input voltage and `BATT` reports the RTC battery voltage. Some 5 V loads bypass the monitored rails. Summing the readings cannot give total board power or isolate CPU consumption.

When reading CPU frequency data from `voltage-states5-sram`, the first four bytes of each entry give frequency in Hz. The remaining four bytes are zero because firmware supplies no per-frequency SRAM voltage. Treat this as unavailable data.

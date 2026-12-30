# Prepare a drive for Raspberry Pi

**Experimental.** One installer build per macOS release covers Raspberry Pi 5, Pi 500/500+ and Compute Module 5. The Pi selects its settings at startup. Preparation supports SD, USB and NVMe drives. A fresh installation reached the desktop on a 500+ with the standard kernel. See the [hardware results](../../docs/status.md) for limitations.

**Use a spare drive. Preparation erases the entire selected drive.** Read the [macOS licensing and distribution notes](../../docs/runtime.md#runtime-distribution) before preparing an installation.

On an Apple silicon Mac, install Xcode and [Homebrew](https://brew.sh/). Use a checkout path without spaces or commas. From the project root run

```sh
./pectin-prepare
```

1. Review the required tools. The command offers to install missing Homebrew packages with your permission. It downloads the compiler inputs and installs Python build modules inside the project's ignored build directory.
2. Select a macOS release. Choose a local IPSW or a download directory. The default is Downloads. The command checks the entire archive against Apple's SHA-256 digest. It preserves the IPSW and resumes interrupted downloads using a separate partial file.
3. Choose the external drive or SD card to erase. It needs 512-byte logical sectors and at least 32 GB, or 64 GB to run Intel apps. The Mac’s built-in SD reader is supported. Internal SSDs, the Mac’s startup drive and drives holding the source files are excluded.
4. On drives of at least 64 GB, choose whether to run [Intel apps](../../docs/rosetta.md). They need about 6 GB and use Apple’s Rosetta 2. Then choose Apple's Setup Assistant or create an administrator now. For a pre-created account, choose whether to sign in automatically. You can also enable Remote Login (SSH) on the Pi (and optionally install an SSH public key from `~/.ssh/*.pub` into `authorized_keys`), choose the HDMI startup display (`pectin` logo or verbose `-v` text), choose UART logging (`brief`, `verbose`/`firmware`, or `off`, and the UART connector when debugging is enabled), and optionally select a quieter fan curve. All extra options start off.
5. Enter the new account password if requested. Approve the Mac administrator prompt to install system-owned files into temporary disk images. The Mac creates a macOS volume group and a separate iBoot container, installs the graphics bundle on Data and copies the system libraries, Safari and related services into Preboot. If you chose Intel apps, it also prepares [Rosetta 2](../../docs/rosetta.md) for the Pi. It verifies both containers before offering to erase the destination.
6. Check the drive name, size and partitions. **The entire selected drive will be erased.** Type `ERASE` and press Return, then approve the disk writer. You can retry a typo or press Return on an empty line to cancel. Wait for the ejection message before unplugging the drive.
7. Connect the drive to the Pi and power it on. The firmware loads `kernel_2712.img` directly. New drives have four partitions in order — Pectin Store, BOOT, Pectin System and iBootSystemContainer. There is no installer reboot or setup partition.

Use an APFS checkout for sparse disk images and copy-on-write cloning. Allow roughly 100 GB of free space on the Mac for a new download, extraction and build. Internet access is needed for dependencies and Apple image keys even with a local IPSW. If preparation is interrupted, run the same command again. It checks cached downloads and runtime files and starts drive preparation from scratch.

## First startup

Leave the Pi powered on while macOS prepares the account. The progress bar can pause for several minutes at both 50% and 100%. Even with a pre-created account and automatic login, macOS may show Setup Assistant and then ask you to sign in manually. Use the short account name and password you chose for the Pi.

One Raspberry Pi 500+ took about **13 minutes** to reach the desktop on a fresh installation. These times include answering setup questions and can vary.

| Time since power-on | What appeared |
| --- | --- |
| 0 min | Black screen |
| 2 min | Apple logo with the progress bar halfway across |
| 5 min | Full progress bar and a cursor |
| 7 min | Keyboard Setup Assistant and accessibility options. The controls took a moment to respond. |
| 10 min | Welcome screen, then full-screen wallpaper |
| 11 min | Name and password screen |
| 13 min | Desktop |

This test used **Other Sign-In Options → Sign In Later in Settings → Skip** for the Apple Account and **Not Now → Confirm** for FileVault. It did not test Apple Account sign-in or disk encryption.

## Faster memory

macOS runs faster with a [different memory setting in the bootloader](../../docs/memory.md). You set it once per Pi.

## Sign-in and SSH

To pre-create an administrator named `pectin`, sign in automatically at startup and allow SSH, run

```sh
./pectin-prepare --account pectin --auto-login --ssh
```

The command asks for the new password twice. Use a unique password. The Mac stages a salted password hash in a private temporary directory. **Automatic login also stores a recoverable password on the drive.** Anyone with physical access could sign in as the administrator. The installer removes its temporary directory when it exits normally. Deletion does not securely erase old blocks. Omit `--auto-login` to require manual sign-in.

With `--ssh`, connect from another computer on your trusted network using `ssh pectin@<Pi-address>`. Substitute your account name and the Pi's address. The installer enables macOS Remote Login on the target only. Pass `--ssh-key ~/.ssh/id_ed25519.pub` (or pick a `.pub` key interactively when both an account and SSH are enabled) to install it into `~/.ssh/authorized_keys` (`700`/`600`, owned by `501:20`) for passwordless SSH. With Setup Assistant, create your account on the Pi before signing in remotely.

The installer configures the name and password screen on the Pi. This avoids a crash when macOS draws account pictures on the Pi 5 and 500+.

## Progress and verification

Writing and verification each show the percentage of planned bytes processed, average speed and estimated time remaining for that pass. The installer writes only the prepared ranges. The displayed total can be smaller than the drive’s capacity. Steps without a known total show elapsed time.

By default, the installer reads the written ranges back and compares them with the originals. To skip this check, run `./pectin-prepare --skip-verify` or type `SKIP` and press Return while verification is running. Skipping can leave write errors undetected. Both options keep the IPSW and runtime checks, flush all writes and eject the drive. Wait for ejection even if you skip verification.

## Connecting the prepared drive

Insert the SD card into the Pi, connect the USB drive, or move an NVMe SSD from its USB enclosure into the Pi before powering on. You can also try the SSD over USB first, shut down and then move it to the same Pi’s NVMe slot. The enclosure must expose the same 512-byte logical sectors and disk capacity as the bare SSD.

### Boot settings

- [config.txt](../../config/config.txt) is copied to BOOT unchanged. [Firmware model filters](https://www.raspberrypi.com/documentation/computers/config_txt.html#model-filters) select the board settings. External PCIe is enabled on every board. The standard Pi 5 also enables UART0, I²C1 and SPI0 for apps.
- [cmdline.txt](../../config/cmdline.txt) is a template for new drives. The installer replaces `{root_uuid}` with the GPT partition UUID of the new macOS partition. Keep the installed `root=PARTUUID=…` on the same line when editing this file.
- `nvram.bin` holds the settings that macOS keeps in [NVRAM](../../docs/runtime.md#nvram). It starts out empty.
- `.metadata_never_index` keeps Spotlight from indexing BOOT.

New drives default to the `pectin` logo on HDMI, brief startup errors on UART10 with firmware logging off, and the stock firmware fan curve. You can customize these per drive with `--hdmi-boot logo|verbose`, `--uart-log brief|verbose|firmware|off`, `--uart-console debug|header`, and `--fan-curve quiet` (55/65/72/78 °C) during preparation, or edit `BOOT/cmdline.txt` and `BOOT/config.txt` later per [UART debugging](../../docs/uart.md) and [Cooling and monitoring](../../docs/cooling.md).

With multiple bootable drives connected, the [Pi’s firmware boot order](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#BOOT_ORDER) determines which one starts. Preparation leaves that order alone.

## Other commands

```sh
./pectin-prepare --help
./pectin-prepare releases
./pectin-prepare drives
./pectin-prepare build --ipsw ~/Downloads/UniversalMac_27.2.1_26B131_Restore.ipsw
```

The `build` command verifies the IPSW and creates the universal runtime in `build/output/` without writing a drive. To reuse it, pass `--runtime build/output` during preparation.

Manual builds share this output directory. Running `make` replaces the installer build and clears its receipt. Run `./pectin-prepare build` again before using that directory with `--runtime`.

Use a runtime from a trusted source. The installer checks the format 5 receipt, the startup kernel, the signed graphics bundle, its license notices and the adapted Rosetta files. These checks detect missing or changed files. They cannot identify who produced the build. If the receipt or notices are outdated, rebuild with `./pectin-prepare build`.

The installer preserves the original IPSW and extracts files from it on the preparation Mac. It mounts System and both cryptex images read-only while populating Data and Preboot. To create xART, it sets the APFS volume role in a new, detached iBoot image, checks the resulting volume roles and runs filesystem verification. The separate boot kernel includes pectin’s runtime changes. The [project license](../../LICENSE) grants no rights to Apple software or vendor firmware.

## Reclaim installation space on older five-partition drives

Skip this section for direct-boot installations.

After successfully logging in on the Pi, shut it down and reconnect the drive to the preparation Mac. Leave the Pectin Setup volume mounted and run

```sh
./pectin-prepare remove-installer-volumes
```

The command checks the completion record against the setup partition's unique ID, asks for confirmation, removes the 4 GiB setup partition and grows the adjacent macOS container. It preserves BOOT, the 2 GiB iBoot system container and the original IPSW. This command requires the standard five-partition layout. The first-boot files on BOOT are inactive after installation.

## Development

The Swift package exposes release selection, download, drive discovery and preparation to the CLI. The Python build scripts use the existing runtime compiler and create the volume files. A separate privileged step opens only the confirmed drive or SD card and drops privileges before copying data. By default, the command reads each written range back before ejecting the drive.

Run the host checks without a target disk.

```sh
swift test --package-path tools/prepare
python3 -B tools/prepare/test_prepare.py
```

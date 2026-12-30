"""Produce partition-sized files. The privileged writer only copies and verifies byte ranges."""
import base64
import binascii
import getpass
import hashlib
import json
import os
from pathlib import Path
import plistlib
import re
import shutil
import struct
import subprocess
import sys
import warnings
from uuid import UUID, uuid4
from zlib import crc32

import apfs
import progress

sys.path.append(str(Path(__file__).resolve().parents[1]))
from rosetta import adapt
sys.path.append(str(Path(__file__).resolve().parents[2] / "platform/device-tree"))
from nvram import empty_banks

MIB = 1024 * 1024
SECTOR = 512
BOOT = 1024 * MIB
MIN_DRIVE = 31_000_000_000  # Some drives sold as 32 GB are slightly smaller. Matches minimumBytes in Drive.swift.
ISC_SIZE = 2048 * MIB
ISC = "69646961-6700-11AA-AA11-00306543ECAC"
STORE = "F89ABB7A-0FAE-4FDF-8BE8-25943763B01B"
EFI = "C12A7328-F81F-11D2-BA4B-00A0C93EC93B"
APFS = "7C3457EF-0000-11AA-AA11-00306543ECAC"


def partition_map(size, root):
    if size < MIN_DRIVE or size % SECTOR:
        raise ValueError("A drive of at least 32 GB with 512-byte logical sectors is required")
    last = size // SECTOR - 1
    # Exclude the backup GPT (32 table sectors and its header) before aligning.
    isc_end = (size - 33 * SECTOR) // MIB * MIB
    isc_start = isc_end - ISC_SIZE
    parts = [(STORE, "Pectin Store", MIB, 2 * MIB, uuid4()),
             (EFI, "BOOT", 2 * MIB, 2 * MIB + BOOT, uuid4()),
             (APFS, "Pectin System", 2 * MIB + BOOT, isc_start, root),
             (ISC, "iBootSystemContainer", isc_start, isc_end, uuid4())]
    table = bytearray(128 * 128)
    for i, (kind, name, begin, stop, guid) in enumerate(parts):
        struct.pack_into("<16s16sQQQ72s", table, 128*i, UUID(kind).bytes_le, guid.bytes_le,
                         begin//SECTOR, stop//SECTOR-1, 0, name.encode("utf-16le"))
    disk = uuid4()

    def header(here, other, entries):
        data = bytearray(SECTOR)
        struct.pack_into("<8sIIIIQQQQ16sQIII", data, 0, b"EFI PART", 0x10000, 92, 0, 0,
                         here, other, 34, last-33, disk.bytes_le, entries, 128, 128, crc32(table))
        struct.pack_into("<I", data, 16, crc32(data[:92]))
        return data

    mbr = bytearray(SECTOR)
    struct.pack_into("<8sII", mbr, 446, bytes.fromhex("00000200eeffffff"), 1, min(last, 0xffffffff))
    mbr[510:] = b"\x55\xaa"
    return mbr + header(1, last, 2) + table, table + header(last, 1, last-32), parts


def automatic_login_password(password):
    """Encode the password for macOS loginwindow. This format is reversible."""
    raw = password.encode("utf-8")
    if not raw or b"\0" in raw:
        raise ValueError("Automatic login requires a nonempty password without NUL characters")
    mask = bytes.fromhex("7d895223d2bcddeaa3b91f")
    terminated = raw.ljust((len(raw) // 12 + 1) * 12, b"\0")
    return bytes(byte ^ mask[i % len(mask)] for i, byte in enumerate(terminated))


def account(name, destination, *, auto_login=False):
    if not re.fullmatch("[a-z][a-z0-9_]{0,30}", name) or name in {"root", "daemon", "nobody", "guest"}:
        raise ValueError("Use a new short name starting with a lowercase letter")
    warnings.simplefilter("error", getpass.GetPassWarning)
    secret = getpass.getpass("New administrator password: ")
    if not secret or secret != getpass.getpass("Repeat password: "):
        raise ValueError("Empty or mismatched passwords")
    salt = os.urandom(32)
    iterations = 210000
    shadow = {"salt": salt, "iterations": iterations,
              "entropy": hashlib.pbkdf2_hmac("sha512", secret.encode(), salt, iterations, 128)}
    record = dict(name=[name], realname=[name], uid=["501"], gid=["20"], home=["/Users/" + name],
                  shell=["/bin/zsh"], generateduid=[str(uuid4()).upper()], passwd=["********"],
                  authentication_authority=[";ShadowHash;HASHLIST:<SALTED-SHA512-PBKDF2>"],
                  ShadowHashData=[plistlib.dumps({"SALTED-SHA512-PBKDF2": shadow}, fmt=plistlib.FMT_BINARY)])
    with destination.open("xb") as f:
        os.fchmod(f.fileno(), 0o600)
        plistlib.dump(record, f, fmt=plistlib.FMT_BINARY)
    if auto_login:
        with destination.with_name("kcpassword").open("xb") as f:
            os.fchmod(f.fileno(), 0o600)
            f.write(automatic_login_password(secret))


SSH_KEY_TYPES = {
    "ssh-ed25519",
    "ssh-rsa",
    "ecdsa-sha2-nistp256",
    "ecdsa-sha2-nistp384",
    "ecdsa-sha2-nistp521",
    "sk-ssh-ed25519@openssh.com",
    "sk-ecdsa-sha2-nistp256@openssh.com",
}


def authorized_keys(source, destination):
    """Validate and stage one or more OpenSSH public keys for authorized_keys."""
    path = Path(source)
    raw = path.read_bytes()
    if b"\0" in raw:
        raise ValueError(f"SSH public key must be text: {path}")
    text = raw.decode("utf-8")
    if "PRIVATE KEY" in text:
        raise ValueError(f"Expected an SSH public key (.pub), not a private key: {path}")
    keys = []
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        fields = line.split()
        key_idx = next((i for i, word in enumerate(fields) if word in SSH_KEY_TYPES), None)
        if key_idx is None or key_idx + 1 >= len(fields):
            raise ValueError(f"Unrecognized OpenSSH public key line in {path}")
        try:
            blob = base64.b64decode(fields[key_idx + 1], validate=True)
        except (binascii.Error, ValueError) as exc:
            raise ValueError(f"Invalid base64 key data in {path}") from exc
        if len(blob) < 16:
            raise ValueError(f"Truncated SSH public key in {path}")
        keys.append(line)
    if not keys:
        raise ValueError(f"No OpenSSH public keys found in {path}")
    with destination.open("xb") as f:
        os.fchmod(f.fileno(), 0o600)
        f.write(("\n".join(keys) + "\n").encode("utf-8"))


def volume(source, image, name, filesystem, size):
    with progress.activity(f"Creating {name}"):
        subprocess.run(["/usr/bin/hdiutil", "create", "-quiet", "-layout", "NONE", "-size", f"{size//MIB}m",
                        "-fs", filesystem, "-volname", name, "-srcfolder", source, "-format", "UDTO", image], check=True)
    if image.stat().st_size != size:
        raise ValueError(f"Unexpected {name} volume size")


HDMI_BOOTS = ("logo", "verbose")
UART_LOGS = ("brief", "verbose", "firmware", "off")
UART_CONSOLES = ("debug", "header")
FAN_CURVES = ("default", "quiet")
QUIET_FAN_CURVE = (
    "# Optional quieter fan curve",
    "dtparam=fan_temp0=55000",
    "dtparam=fan_temp0_hyst=5000",
    "dtparam=fan_temp0_speed=75",
    "dtparam=fan_temp1=65000",
    "dtparam=fan_temp1_hyst=5000",
    "dtparam=fan_temp1_speed=110",
    "dtparam=fan_temp2=72000",
    "dtparam=fan_temp2_hyst=5000",
    "dtparam=fan_temp2_speed=160",
    "dtparam=fan_temp3=78000",
    "dtparam=fan_temp3_hyst=5000",
    "dtparam=fan_temp3_speed=255",
)


def boot_command(template, root, *, hdmi_boot="logo", uart_log="brief"):
    """Bind the installer command line to the new system partition."""
    if hdmi_boot not in HDMI_BOOTS:
        raise ValueError(f"Unsupported HDMI boot mode: {hdmi_boot}")
    if uart_log not in UART_LOGS:
        raise ValueError(f"Unsupported UART log mode: {uart_log}")
    if hdmi_boot == "verbose" and uart_log == "verbose":
        raise ValueError("Verbose HDMI (-v) and verbose macOS UART logging cannot be enabled together")
    roots = [word for word in template.split() if word.startswith("root=")]
    if (len(template.splitlines()) != 1 or "\0" in template or
            roots != ["root=PARTUUID={root_uuid}"] or template.count("{root_uuid}") != 1):
        raise ValueError("Expected one line with a single root=PARTUUID={root_uuid} in config/cmdline.txt")
    bound = template.replace("{root_uuid}", str(root).upper())
    if hdmi_boot == "logo" and uart_log == "brief":
        return bound
    words = [word for word in bound.split() if word not in ("console=serial0,115200", "quiet", "-v")]
    root_idx = next(i for i, word in enumerate(words) if word.startswith("root="))
    prefix = []
    if uart_log != "off":
        prefix.append("console=serial0,115200")
    if uart_log in ("brief", "firmware"):
        prefix.append("quiet")
    if hdmi_boot == "verbose":
        prefix.append("-v")
    words[root_idx:root_idx] = prefix
    return " ".join(words) + ("\n" if template.endswith("\n") else "")


def boot_config(template, *, uart_log="brief", uart_console="debug", fan_curve="default"):
    """Apply optional per-drive firmware UART and fan settings to BOOT/config.txt."""
    if uart_log not in UART_LOGS:
        raise ValueError(f"Unsupported UART log mode: {uart_log}")
    if uart_console not in UART_CONSOLES:
        raise ValueError(f"Unsupported UART console connector: {uart_console}")
    if fan_curve not in FAN_CURVES:
        raise ValueError(f"Unsupported fan curve: {fan_curve}")
    if uart_log == "off" and uart_console == "header":
        raise ValueError("--uart-console header requires UART logging to be enabled")
    want_firmware_log = uart_log in ("verbose", "firmware")
    if not want_firmware_log and uart_console == "debug" and fan_curve == "default":
        return template

    lines = template.splitlines(keepends=True)
    section = None
    second_stage = 0
    uart0_disabled = 0
    rp1_enabled = 0
    console_enabled = 0
    out = []
    for raw in lines:
        nl = "\n" if raw.endswith("\n") else ""
        line = raw[:-1] if nl else raw
        stripped = line.strip()
        if stripped.startswith("[") and stripped.endswith("]"):
            section = stripped
        elif want_firmware_log and stripped == "uart_2ndstage=0":
            line = "uart_2ndstage=1"
            second_stage += 1
        elif uart_console == "header":
            if section == "[board-type=0x17]" and stripped == "dtparam=uart0=on":
                line = "#dtparam=uart0=on"
                uart0_disabled += 1
            elif section in ("[board-type=0x17]", "[pi500]", "[cm5]"):
                if stripped == "#enable_rp1_uart=1":
                    line = "enable_rp1_uart=1"
                    rp1_enabled += 1
                elif stripped == "#dtparam=uart0_console=on":
                    line = "dtparam=uart0_console=on"
                    console_enabled += 1
        out.append(line + nl)

    if want_firmware_log and second_stage != 1:
        raise ValueError("Expected a single uart_2ndstage=0 line in config/config.txt")
    if uart_console == "header" and (uart0_disabled != 1 or rp1_enabled != 3 or console_enabled != 3):
        raise ValueError("Expected board UART console lines in config/config.txt")
    result = "".join(out)
    if fan_curve == "quiet":
        if section != "[all]":
            raise ValueError("Expected config/config.txt to end in an [all] section")
        sep = "\n" if result.endswith("\n") else "\n\n"
        result += sep + "\n".join(QUIET_FAN_CURVE) + "\n"
    return result


def rosetta(work, release, usr):
    """Prepare Apple's Rosetta 2 and the Intel system libraries for the Pi."""
    shutil.copytree(usr, work / "rosetta", symlinks=True)
    with (progress.activity("Translating the Intel system libraries"), adapt.mounted(release / "intel.raw") as intel,
          adapt.mounted(release / "system.raw") as system):
        adapt.translate(intel / "System/Library/dyld", system, usr, work / "translations")


def assemble(work, release, runtime, size, user, *, auto_login=False, ssh=False,
             ssh_key=None, hdmi_boot="logo", uart_log="brief", uart_console="debug",
             fan_curve="default", intel=False):
    if ssh_key and (not user or not ssh):
        raise ValueError("--ssh-key requires --account and --ssh")
    root = uuid4()
    primary, secondary, parts = partition_map(size, root)
    boot = work / "boot"
    shutil.copytree(runtime / "BOOT", boot)
    template = Path(__file__).resolve().parents[2] / "config/cmdline.txt"
    (boot / "cmdline.txt").write_text(boot_command(template.read_text(), root,
                                                   hdmi_boot=hdmi_boot, uart_log=uart_log))
    config_path = boot / "config.txt"
    config_path.write_text(boot_config(config_path.read_text(), uart_log=uart_log,
                                       uart_console=uart_console, fan_curve=fan_curve))
    (boot / ".metadata_never_index").touch()
    (boot / "nvram.bin").write_bytes(empty_banks())
    fat = work / "boot.cdr"
    volume(boot, fat, "BOOT", "MS-DOS FAT32", BOOT)
    isc = work / "isc.raw"
    with progress.activity("Preparing and checking the iBoot container"):
        apfs.iboot(isc, ISC_SIZE)
    shutil.copytree(runtime / "Library/GPUBundles/PectinMetal.bundle", work / "PectinMetal.bundle")
    shutil.copytree(Path(__file__).resolve().parents[2] / "platform/PectinTypes.bundle", work / "PectinTypes.bundle",
                    ignore=shutil.ignore_patterns(".DS_Store"))
    if intel:
        rosetta(work, release, runtime / "Library/Apple/usr")
    if user:
        account(user, work / "account.plist", auto_login=auto_login)
    if ssh:
        (work / "enable-ssh").touch()
    if ssh_key:
        authorized_keys(ssh_key, work / "authorized_keys")
    image = apfs.system(work, release, parts[2][3] - parts[2][2])
    # Zero the persistent store even on reused media. Publish the primary GPT last.
    (work / "start").write_bytes(primary.ljust(2*MIB, b"\0"))
    (work / "end").write_bytes(secondary)
    ranges = [*apfs.extents(isc, parts[3][2]), *apfs.extents(image, parts[2][2])]
    for path, target in [(fat, parts[1][2]), (work / "end", size-len(secondary)), (work / "start", 0)]:
        ranges.append(dict(file=str(path.resolve()), offset=target, skip=0, length=path.stat().st_size))
    (work / "writes.json").write_text(json.dumps(ranges))

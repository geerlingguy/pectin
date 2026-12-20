"""Produce partition-sized files. The privileged writer only copies and verifies byte ranges."""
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
import warnings
from uuid import UUID, uuid4
from zlib import crc32

import apfs
import progress

MIB = 1024 * 1024
SECTOR = 512
BOOT = 1024 * MIB
ISC_SIZE = 2048 * MIB
ISC = "69646961-6700-11AA-AA11-00306543ECAC"
STORE = "F89ABB7A-0FAE-4FDF-8BE8-25943763B01B"
EFI = "C12A7328-F81F-11D2-BA4B-00A0C93EC93B"
APFS = "7C3457EF-0000-11AA-AA11-00306543ECAC"


def partition_map(size, root):
    if size < 32_000_000_000 or size % SECTOR:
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


def volume(source, image, name, filesystem, size):
    with progress.activity(f"Creating {name}"):
        subprocess.run(["/usr/bin/hdiutil", "create", "-quiet", "-layout", "NONE", "-size", f"{size//MIB}m",
                        "-fs", filesystem, "-volname", name, "-srcfolder", source, "-format", "UDTO", image], check=True)
    if image.stat().st_size != size:
        raise ValueError(f"Unexpected {name} volume size")


def boot_command(template, root):
    """Bind the installer command line to the new system partition."""
    roots = [word for word in template.split() if word.startswith("root=")]
    if (len(template.splitlines()) != 1 or "\0" in template or
            roots != ["root=PARTUUID={root_uuid}"] or template.count("{root_uuid}") != 1):
        raise ValueError("Expected one line with a single root=PARTUUID={root_uuid} in config/cmdline.txt")
    return template.replace("{root_uuid}", str(root).upper())


def assemble(work, release, runtime, size, user, *, auto_login=False, ssh=False):
    root = uuid4()
    primary, secondary, parts = partition_map(size, root)
    boot = work / "boot"
    shutil.copytree(runtime / "BOOT", boot)
    template = Path(__file__).resolve().parents[2] / "config/cmdline.txt"
    (boot / "cmdline.txt").write_text(boot_command(template.read_text(), root))
    fat = work / "boot.cdr"
    volume(boot, fat, "BOOT", "MS-DOS FAT32", BOOT)
    isc = work / "isc.raw"
    with progress.activity("Preparing and checking the iBoot container"):
        apfs.iboot(isc, ISC_SIZE)
    shutil.copytree(runtime / "Library/GPUBundles/PectinMetal.bundle", work / "PectinMetal.bundle")
    if user:
        account(user, work / "account.plist", auto_login=auto_login)
    if ssh:
        (work / "enable-ssh").touch()
    image = apfs.system(work, release, parts[2][3] - parts[2][2])
    # Zero the persistent store even on reused media. Publish the primary GPT last.
    (work / "start").write_bytes(primary.ljust(2*MIB, b"\0"))
    (work / "end").write_bytes(secondary)
    ranges = [*apfs.extents(isc, parts[3][2]), *apfs.extents(image, parts[2][2])]
    for path, target in [(fat, parts[1][2]), (work / "end", size-len(secondary)), (work / "start", 0)]:
        ranges.append(dict(file=str(path.resolve()), offset=target, skip=0, length=path.stat().st_size))
    (work / "writes.json").write_text(json.dumps(ranges))

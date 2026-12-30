"""Create and check APFS containers in private disk images on the preparation Mac."""
from contextlib import contextmanager, nullcontext
import errno
import mmap
import os
from pathlib import Path
import plistlib
import re
import struct
import subprocess
from uuid import UUID, uuid4

import progress

DISKUTIL = "/usr/sbin/diskutil"


def disk(*args):
    result = subprocess.run([DISKUTIL, *args], stdout=subprocess.PIPE)
    if result.returncode:
        raise ValueError(f"diskutil {' '.join(map(str, args))} failed: {result.stdout.decode(errors='replace')}")
    return result.stdout


@contextmanager
def attached(image, *, readonly=False):
    if not image.is_file() or image.is_symlink():
        raise ValueError(f"Expected a regular image file: {image}")
    result = disk("image", "attach", "--plist", "--noMount", *(["--readOnly"] if readonly else []), image)
    entity = plistlib.loads(result)["system-entities"][0]
    dev = entity["dev-entry"]
    if not re.fullmatch(r"disk[0-9]+", dev):
        raise ValueError(f"Unexpected image device {dev}")
    try:
        info = plistlib.loads(disk("info", "-plist", dev))
        if (info["BusProtocol"] != "Disk Image" or not info["WholeDisk"] or
                info["TotalSize"] != image.stat().st_size or info["DeviceIdentifier"] != dev):
            raise ValueError(f"Unexpected disk image backing {dev}")
        yield dev
    finally:
        disk("eject", dev)


def container(dev):
    ref = plistlib.loads(disk("info", "-plist", dev))["APFSContainerReference"]
    item, = plistlib.loads(disk("apfs", "list", "-plist", ref))["Containers"]
    store, = item["PhysicalStores"]
    if item["ContainerReference"] != ref or store["DeviceIdentifier"] != dev:
        raise ValueError("Unexpected APFS backing store")
    return item


def roles(item, expected):
    volumes = item["Volumes"]
    by_role = {v["Roles"][0]: v["DeviceIdentifier"] for v in volumes if len(v["Roles"]) == 1}
    if len(volumes) != len(expected) or set(by_role) != set(expected):
        raise ValueError(f"Expected APFS roles {expected}, found {[v['Roles'] for v in volumes]}")
    return by_role


def checksum(block):
    # APFS obj_phys_t. The first eight bytes contain the checksum itself.
    mod = 2**32 - 1
    total = weighted = 0
    for word, in struct.iter_unpack("<I", block[8:]):
        total += word
        weighted += total
    low = mod - (total + weighted) % mod
    return struct.pack("<II", low, mod - (total + low) % mod)


@contextmanager
def detached(image):
    """Only for private images that are not attached. Never edit a disk device."""
    if not image.is_file() or image.is_symlink():
        raise ValueError("Expected a regular APFS image file")
    with image.open("r+b") as f, mmap.mmap(f.fileno(), 0) as raw:
        if raw[32:36] != b"NXSB" or struct.unpack_from("<I", raw, 36)[0] != 4096:
            raise ValueError("Unexpected APFS image geometry")
        yield raw


def replace(raw, blocks):
    for start, block in blocks.items():
        block[:8] = checksum(block)
        raw[start:start+4096] = block
    raw.flush()


def assign_container(image):
    """Give a freshly cloned macOS image its own container UUID."""
    # When macOS mounts a volume, its APFS driver looks up the container by UUID. With two drives that share one,
    # it updates the wrong drive's volumes and startup stops. Apple's apfs.util -s needs an administrator.
    # Apple File System Reference, nx_superblock_t and "Mounting an Apple File System Partition":
    # block zero locates the checkpoint descriptor area, which holds the other copies.
    # Check every copy before changing any of them.
    identity = uuid4()
    with detached(image) as raw:
        count, = struct.unpack_from("<I", raw, 0x68)
        base, = struct.unpack_from("<Q", raw, 0x70)
        if count >> 31:
            raise ValueError("The APFS checkpoint descriptor area is not contiguous")
        source = raw[0x48:0x58]
        updates = {}
        for start in (0, *range(base * 4096, (base + count) * 4096, 4096)):
            block = bytearray(raw[start:start+4096])
            if block[32:36] != b"NXSB":
                continue  # A checkpoint mapping block
            if block[:8] != checksum(block) or block[0x48:0x58] != source:
                raise ValueError("Unexpected APFS container superblock")
            block[0x48:0x58] = identity.bytes
            updates[start] = block
        if len(updates) < 2:
            raise ValueError("Missing APFS checkpoint superblock")
        replace(raw, updates)
    return identity


def assign_xart(image, volume_id):
    """Set the xART role in the freshly created iSC."""
    # Apple File System Reference, apfs_superblock_t and APFS_VOL_ROLE_XART.
    # Check every checkpoint copy before changing any of them.
    with detached(image) as raw:
        updates = {}
        pos = raw.find(b"APSB")
        while pos >= 0:
            start = pos - 32
            pos = raw.find(b"APSB", pos + 4)
            if start % 4096:
                continue
            block = bytearray(raw[start:start+4096])
            if block[0xF0:0x100] != volume_id.bytes:
                continue
            if (block[:8] != checksum(block) or block[0x2C0:0x2C5] != b"xART\0" or
                    struct.unpack_from("<H", block, 0x3C4)[0] != 0):
                raise ValueError("Unexpected xART volume superblock")
            struct.pack_into("<H", block, 0x3C4, 4 << 6)
            updates[start] = block
        if not updates:
            raise ValueError("Missing xART superblock")
        replace(raw, updates)


def iboot(image, size):
    with image.open("xb") as f:
        f.truncate(size)
    with attached(image) as dev:
        disk("apfs", "createContainer", dev)
        ref = container(dev)["ContainerReference"]
        disk("apfs", "addVolume", ref, "APFS", "iSCPreboot", "-role", "B", "-nomount")
        disk("apfs", "addVolume", ref, "APFS", "xART", "-nomount")
        disk("apfs", "addVolume", ref, "APFS", "Hardware", "-role", "H", "-nomount")
        vol, = [v for v in container(dev)["Volumes"] if v["Name"] == "xART" and not v["Roles"]]
        identity = UUID(vol["APFSVolumeUUID"])
    assign_xart(image, identity)
    with attached(image, readonly=True) as dev:
        item = container(dev)
        roles(item, {"Preboot", "xART", "Hardware"})
        disk("verifyVolume", item["ContainerReference"])


def extents(image, target):
    """Only copy allocated ranges of sparse, destination-sized APFS images."""
    size = image.stat().st_size
    with image.open("rb") as f:
        first = None
        pos = 0
        while pos < size:
            try:
                begin = os.lseek(f.fileno(), pos, os.SEEK_DATA)
            except OSError as error:
                if error.errno == errno.ENXIO and pos:
                    break
                raise
            end = os.lseek(f.fileno(), begin, os.SEEK_HOLE)
            if not pos <= begin < end <= size or begin % 512 or end % 512 or (not pos and begin):
                raise ValueError("Unexpected sparse APFS extent")
            # Bridge short gaps instead of reopening the file for every small APFS extent.
            if first is None:
                first = begin
            elif begin - pos > (1 << 20):
                yield dict(file=str(image.resolve()), offset=target+first, skip=first, length=pos-first, sourceSize=size)
                first = begin
            pos = end
        if first is None:
            raise ValueError("Empty APFS image")
        yield dict(file=str(image.resolve()), offset=target+first, skip=first, length=pos-first, sourceSize=size)


def check_group(item, size, expected=None):
    if item["CapacityCeiling"] != size:
        raise ValueError("The APFS container does not fill the macOS partition")
    ids = roles(item, {"System", "Data", "Preboot", "VM"})
    ref = item["ContainerReference"]
    # Every installation has the same System UUID, and drives prepared before
    # assign_container also share a container UUID. Check each device by itself.
    by_id = {v["DeviceIdentifier"]: v for v in item["Volumes"]}

    def member(role):
        device = ids[role]
        info = plistlib.loads(disk("info", "-plist", device))
        volume = by_id[device]["APFSVolumeUUID"]
        if (info.get("APFSContainerReference") != ref or info.get("DeviceIdentifier") != device
                or info.get("DiskUUID") != volume):
            raise ValueError(f"{role} device {device} does not match the temporary container {ref}")
        group = info.get("APFSVolumeGroupID")
        if not group or not UUID(group).int:
            raise ValueError(f"{role} device {device} has no APFS volume group")
        return volume, group

    system_id, group = member("System")
    data_id, data_group = member("Data")
    if group != data_group or system_id == data_id:
        raise ValueError(f"System and Data are not paired in {ref} (volume groups {group}, {data_group})")
    identity = (group, system_id, data_id)
    if expected is not None and identity != expected:
        raise ValueError("The macOS volume group or its System and Data members changed after installation")
    return [by_id[ids[k]] for k in ("System", "Data", "Preboot")], identity


@contextmanager
def cryptex(image, name):
    with attached(image, readonly=True) as dev:
        volume, = container(dev)["Volumes"]
        if volume["Name"] != name:
            raise ValueError(f"Expected {name} in {image}")
        yield volume


def populate(work, volumes):
    # Recheck the volume UUIDs after the administrator prompt, before mounting.
    args = []
    for vol in volumes:
        args.extend([vol["DeviceIdentifier"], str(UUID(vol["APFSVolumeUUID"])).upper()])
    print("Administrator access is needed to preserve macOS file ownership in the temporary image.", flush=True)
    subprocess.run(["/usr/bin/sudo", "/bin/sh", Path(__file__).with_name("install.sh").resolve(),
                    *args], cwd=work, check=True)


def system(work, release, size):
    image = work / "macos.raw"
    with progress.activity("Cloning the verified system image"):
        source = release / "system.raw"
        if size < source.stat().st_size:
            raise ValueError("Insufficient space for macOS")
        subprocess.run(["/bin/cp", "-c", source, image], check=True)
        container_id = assign_container(image)
        os.truncate(image, size)
    with attached(image) as dev:
        with progress.activity("Creating the macOS volume group"):
            item = container(dev)
            if UUID(item["APFSContainerUUID"]) != container_id:
                raise ValueError("The macOS container did not get its own UUID")
            ref = item["ContainerReference"]
            system_id = roles(item, {"System"})["System"]
            disk("apfs", "resizeContainer", dev, "0")
            for name, role in [("Preboot", "B"), ("VM", "V"), ("Macintosh HD - Data", "D")]:
                disk("apfs", "addVolume", ref, "APFS", name, "-role", role, "-nomount")
            item = container(dev)
            ids = roles(item, {"System", "Data", "Preboot", "VM"})
            if ids["System"] != system_id:
                raise ValueError("System volume changed")
            indices = [str(int(ids[k].removeprefix(ref + "s")) - 1) for k in ("System", "Data")]
            result = subprocess.run([release / "apfs_grow", "vgadd", system_id, *indices], stdout=subprocess.PIPE)
            if result.returncode:
                raise ValueError(f"Unable to pair System and Data: {result.stdout.decode(errors='replace')}")
            volumes, identity = check_group(container(dev), size)
        with (
            cryptex(release / "cryptex.raw", "FizzB26B131.arm64eSystemCryptex") as libraries,
            cryptex(release / "app.raw", "AppCryptex") as apps,
            cryptex(release / "intel.raw", "FizzB26B131.RosettaSystemCryptex")
            if (work / "rosetta").is_dir() else nullcontext() as intel,
        ):
            populate(work, volumes + [libraries, apps] + ([intel] if intel else []))
    with progress.activity("Verifying macOS volumes"), attached(image, readonly=True) as dev:
        item = container(dev)
        check_group(item, size, identity)
        disk("verifyVolume", item["ContainerReference"])
    return image

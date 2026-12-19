"""Build the BCM2712 runtime for Apple's 26B131 vma2 kernelcache."""
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

from interfaces.bindings import PROFILE as DRIVER_ABI, load_symbols
from fileset import check_translation, map_instructions
from image import output_file
from translation import compatibility_26b131, el1
import patch

KERNEL = Path(__file__).resolve().parent
ROOT = KERNEL.parent
INPUT = Path(os.environ.get("PECTIN_INPUTS", ROOT / "inputs")).resolve()
APPLE = INPUT / "apple"
FIRMWARE = INPUT / "firmware"
OUTPUT = Path(os.environ["PECTIN_OUTPUT"]).resolve()
BOOT = OUTPUT / "BOOT"
WORK = OUTPUT / "work"
BUNDLE = OUTPUT / "Library/GPUBundles/PectinMetal.bundle"
# The RX 460 Metal device (graphics/polaris/build.sh), trusted when it was built.
POLARIS = ROOT / "build/polaris-metal/PectinPolaris.bundle/Contents/MacOS/PectinPolaris"
CACHES = ("022-22150-178.dmg.aea", "141-12228-174.dmg.aea",
          "141-12293-176.dmg.aea", "141-12233-179.dmg")


def run(script, *args):
    subprocess.run([sys.executable, "-IB", KERNEL / script, *args], cwd=WORK, check=True)


def prepare_kernel(source, reference, platform):
    """Produce the two inputs needed by the interface generator from one work copy."""
    image = bytearray(source)
    tool = reference.parent / "a76-host"
    subprocess.run(["xcrun", "clang", "-O2", "-std=c11", "-Wall", "-Wextra", "-Werror",
                    KERNEL / "translation/host.c", "-o", tool], check=True)
    map_instructions(image, lambda span: subprocess.check_output([tool], input=span))
    applied = Counter()
    compatibility_26b131.apply_version_rules(image, applied)
    print(f"26B131 compatibility adjustments: {sum(applied.values())}")
    check_translation(source, image)
    if hashlib.sha256(image).hexdigest() != DRIVER_ABI["translated_sha256"]:
        raise ValueError("Unexpected translation result for 26B131")
    symbols, _ = load_symbols(APPLE / "vma2_raw.img")
    sites = el1.interrupt_sites(symbols)
    el1.check_fresh(image, sites)
    linked = el1.link(reference.parent, sites)
    with output_file(reference) as before, output_file(platform) as after:
        before.write(image)
        linked.bind(image)
        after.write(image)
    return linked


def write_storage_header(fields):
    # The format marker and domain separators must match existing version 1 disks.
    # Reject incompatible data before compiling or opening a device.
    digest = hashlib.sha256(json.dumps(fields, sort_keys=True).encode()).hexdigest()
    if digest != "e9960fb5c6e728612b26fcaf26a2224c99e7c3d440596e216dd72bccdab573b2":
        raise ValueError("Incompatible version 1 keystore metadata")
    lines = ["#pragma once", "namespace pectin::store_v1 {"]
    marker = ", ".join(repr(c) for c in fields["magic"])
    lines.append(f"inline constexpr char magic[8] = {{{marker}}};")
    for key in ("identity", "keycheck", "xart", "xart_noid"):
        lines.append(f"inline constexpr char {key}[] = {json.dumps(fields[key])};")
    lines.append("}")
    directory = WORK / "objects"
    directory.mkdir(exist_ok=True)
    (directory / "keystore_v1.hpp").write_text("\n".join(lines) + "\n")


def main():
    profile = json.loads((INPUT / "reference.json").read_text())
    if "pectin_pi5=1" not in profile["arguments"].split():
        raise ValueError("Board discovery requires pectin_pi5=1 in reference.json arguments")
    board = os.environ["PECTIN_BOARD"]
    installer = os.environ.get("PECTIN_SETUP") == "1"
    if installer:
        if board != "universal":
            raise ValueError("Installer builds require universal firmware settings")
    else:
        if board not in ("pi5-usb", "pi500", "cm5-nvme"):
            raise ValueError(f"Unknown board configuration {board}")
        cmdline = Path(os.environ["PECTIN_CMDLINE"])
        if not cmdline.read_bytes().strip():
            raise ValueError(f"Empty command line for {board}")
    source = (APPLE / "vma2_raw.img").read_bytes()
    if hashlib.sha256(source).hexdigest() != "b9dd1cdf46a499b43fbd2a304ee0da2a2311bfbde5f7bc7bd1cf1e3b9c4b8142":
        raise ValueError("Expected the unpacked 26B131 vma2 kernelcache")
    subprocess.run(["codesign", "--verify", "--strict", "--all-architectures", BUNDLE], check=True)
    WORK.mkdir(parents=True, exist_ok=True)
    BOOT.mkdir(exist_ok=True)
    write_storage_header(profile["store_v1"])
    translated = WORK / "vma2_arm64.img"
    shim = WORK / "vma2_arm64_e_shim.img"
    drivers = WORK / "vma2_arm64_e_kext.img"
    os.environ.update(
        PATH="/opt/homebrew/opt/llvm/bin:/opt/homebrew/opt/lld/bin:/opt/homebrew/bin:" + os.environ["PATH"],
        PECTIN_INPUTS=str(INPUT), PECTIN_DOWNLOADS_DIR=str(APPLE),
        PECTIN_PROBES_DIR=str(ROOT / "platform/device-tree"), PECTIN_WORK_DIR=str(WORK),
        PECTIN_VERBOSE_UART="0", PECTIN_WIFI_NATIVE_RUNTIME="1",
        PYTHONDONTWRITEBYTECODE="1")
    linked = prepare_kernel(source, translated, shim)
    del source
    run("interfaces/build.py", "--kc-ref", translated, "--kc-in", shim,
        "--kc-out", drivers, "--build-dir", WORK / "objects")
    patch.finish(drivers, WORK / "vma2_arm64_e.img", linked)
    records = [] if installer else profile["records"]
    caches = [APPLE / (name + ".trustcache") for name in CACHES]
    common = ["--extra-args", profile["arguments"], "--sip-config", profile["configuration"],
              "--mem-gb", "3", "--product-name", "Raspberry Pi 5", "--soc-name", "Broadcom BCM2712",
              "--pi5-identity", "--wifi-firmware-dir", FIRMWARE, "--splash", ROOT / "platform/bcm2712/pectin.rle"]
    # Prepared disks carry their own GPT selector, independent of discovery order.
    root = [] if installer else ["--root-dev", "disk0s3"]
    run("pack.py", *common, *root,
        "--trustcaches", ",".join(map(str, caches)),
        "--extra-bins", ",".join([str(BUNDLE / "Contents/MacOS/PectinMetal")] + ([str(POLARIS)] if POLARIS.is_file() else [])
                                 + sorted(str(p) for p in (BUNDLE.parent / "previous").glob("PectinMetal-*"))),
        "--extra-cdhashes", ",".join(records), "--out", BOOT / "kernel_2712.img")
    shutil.copyfile(ROOT / "config" / (board + ".txt"), BOOT / "config.txt")
    if not installer:
        shutil.copyfile(cmdline, BOOT / "cmdline.txt")
    shutil.copyfile(ROOT / "build/tf-a/build/rpi5/release/bl31.bin", BOOT / "armstub8-2712.bin")
    for item in FIRMWARE.glob("bcm2712*.dtb"):
        shutil.copyfile(item, BOOT / item.name)


if __name__ == "__main__":
    main()

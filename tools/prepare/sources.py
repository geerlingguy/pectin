"""Materialize checksummed Pi and compiler inputs under build/, outside the checkout sources."""
import hashlib
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import progress

RAW = "https://raw.githubusercontent.com/"
TREES = RAW + "raspberrypi/firmware/65b6a5a78b5b8e9e9f1832ade0bb8749bca72c98/boot/"
RADIO = RAW + "RPi-Distro/firmware-nonfree/ebc0604ca8fdb9be70de35de546a665c4b150788/debian/added-firmware/"


def digest(path, label=None):
    with path.open("rb") as f:
        if not label:
            return hashlib.file_digest(f, "sha256").hexdigest()
        result = hashlib.sha256()
        progress.stream(label, f, path.stat().st_size, result.update)
        return result.hexdigest()


def fetch(out, url, expected):
    if out.is_file() and digest(out) == expected:
        return out
    print("Fetching", out.name, flush=True)
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out.parent) as tmp:
        part = Path(tmp) / out.name
        subprocess.run(["/usr/bin/curl", "-q", "-fSL", "--proto", "=https", "--retry", "2",
                        "--connect-timeout", "20", "-o", part, url], check=True)
        if digest(part) != expected:
            raise ValueError(f"Checksum mismatch for {out.name}")
        part.replace(out)
    return out


def helper(directory):
    source = fetch(directory / "apfs_grow.c",
                   RAW + "Cam396/ProjectMalum/2ef08c9931a2e3b185496e7c0b7191d1db89caf1/malum-xlate/apfs_grow.c",
                   "6989f51e67e71be2b7c33d96a31cf086c08fccb13ab0b6dae35cfc3eefdaca13")
    binary = directory / "apfs_grow"
    subprocess.run(["/usr/bin/xcrun", "clang", "-arch", "arm64", "-Os", source, "-o", binary], check=True)
    subprocess.run(["/usr/bin/codesign", "--verify", "--strict", binary], check=True)
    return binary


def runtime(inputs, *, intel):
    webkit = (RAW + "WebKit/WebKit/956f84cfdc69442db08021f699979c0f62757b34/"
              "Source/ThirdParty/libwebrtc/Source/webrtc/webkit_sdk/WebKit/")
    manifest = Path(__file__).resolve().parents[2] / "media/hevc/spi/HEADERS.sha"
    for line in manifest.read_text().splitlines():
        expected, name = line.split()
        fetch(inputs / "webkit" / name, webkit + name, expected)
    fw = inputs / "firmware"
    for name, sha in {
        "bcm2712-rpi-500.dtb": "8854aa3bd4d56803df588d7164ef9dace390e2e0f7222c40c45a7adc321090fb",
        "bcm2712-rpi-5-b.dtb": "5dc2627ac581eb9f82366bc28011e1e70a7da41a63a10ecca908ab2719766945",
        "bcm2712d0-rpi-5-b.dtb": "5a44e1041339a04a037f4ee60213a586c6105cf23153b20398f880ec7e535d11",
        "bcm2712-rpi-cm5-cm5io.dtb": "a60798b1cbf0ba8ef206d499f10eacb004b63e9f5f181a64681349dd1e36ce83",
        "bcm2712-rpi-cm5l-cm5io.dtb": "ff79a7889a5ede71d177e09caa0b5a0665dfc552eed83a3e93fec179f398874c"
    }.items():
        fetch(fw / name, TREES + name, sha)
    fetch(fw / "brcmfmac43455-sdio.bin", RADIO + "cypress/cyfmac43455-sdio-standard.bin",
          "d608f866582519c0a28d86db43040f4f1b98dd1d153e72e9752586546b4a36c3")
    fetch(fw / "brcmfmac43455-sdio.txt", RADIO + "brcm/brcmfmac43455-sdio.txt",
          "ca709be81a78bdb6932936374f39943acbd7af07fae6151011127599a3ce9e3d")
    fetch(fw / "brcmfmac43455-sdio.clm_blob", RADIO + "cypress/cyfmac43455-sdio.clm_blob",
          "9823842cae9fb9a5dd1e5fb31f595516ec7deee341354bef30bb3026eee29cc1")
    fetch(fw / "BCM4345C0.hcd",
          RAW + "RPi-Distro/bluez-firmware/6851250bf9d51ff50e3c5b2cf2111e2419d4335b/broadcom/BCM4345C0.hcd",
          "51c45e77ddad91a19e96dc8fb75295b2087c279940df2634b23baf71b6dea42c")
    fetch(inputs / "mesa-26.3.2.tar.xz", "https://archive.mesa3d.org/mesa-26.3.2.tar.xz",
          "a517285df253e605b5f5cb3ed600c2b2d44540e32ce46aa118d244bec89b103d")
    # The build supports Intel apps if this package is there.
    package = inputs / "apple/RosettaUpdateAuto.pkg"
    if intel:
        fetch(inputs / "llvm-project-23.1.7.src.tar.xz",
              "https://github.com/llvm/llvm-project/releases/download/llvmorg-23.1.7/llvm-project-23.1.7.src.tar.xz",
              "dad1251bcc0b96000c6dc68097b571b7de9794cb77c30c0adbd35d297de6923c")
        # Rosetta 2 for 26B131, listed in https://swscan.apple.com/content/catalogs/others/index-rosettaupdateauto-1.sucatalog
        fetch(package,
              "https://swcdn.apple.com/content/downloads/12/32/142-52991-A_BIRZ7O16Y9/8ytqjji028dhsw6906iryimzipi6kkvcam/RosettaUpdateAuto.pkg",
              "25f217b7682ee77d47757078a8cac78a8e4e8eb3ef3a04bddf8453cc0d914f6c")
    else:
        package.unlink(missing_ok=True)
    # GitHub's git archive has a top-level prefix. The runtime recipe expects the root tree.
    fetch(inputs / "tf-a-2.16.0.tar.gz",
          "https://codeload.github.com/ARM-software/arm-trusted-firmware/tar.gz/87cc230066271910096e025cf07376dba6c361d8",
          "70d19ea79f677ea87b432b8954a3bbff8316776da927487eacde5e559e009008")
    deps = inputs / "pydeps"
    if not (deps / ".ready").exists():
        with tempfile.TemporaryDirectory(dir=inputs) as tmp:
            subprocess.run([sys.executable, "-m", "pip", "install", "--target", tmp,
                            "--only-binary=:all:", "Mako==1.4.3", "MarkupSafe==3.0.4", "packaging==26.4", "PyYAML==6.0.5"], check=True)
            shutil.copytree(tmp, deps, dirs_exist_ok=True)
            (deps / ".ready").touch()

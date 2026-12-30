"""Verify an assembled Pi runtime. No device access or fixed record count."""
import hashlib
import os
from pathlib import Path
import plistlib
import re
import struct
import subprocess
import sys

project = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(project))
sys.path.insert(0, str(project / "platform/device-tree"))
from appledt import DeviceTree
from kernel.image import BootArguments, DEVICE_TREES, verify_boot_files
from graphics.metal.notices import verify_notices

root = Path(os.environ["PECTIN_OUTPUT"])
boot = root / "BOOT"
verify_boot_files(boot)
plugin = "PectinMetal"
identifier = "io.github.cosmo.pectin.driver.Metal"
principal = "PectinV3DDevice"
bundle = root / "Library/GPUBundles" / (plugin + ".bundle")
subprocess.run(["codesign", "--verify", "--strict", "--all-architectures", bundle], check=True)
verify_notices(bundle)
info = plistlib.loads((bundle / "Contents/Info.plist").read_bytes())
if info["NSPrincipalClass"] != principal:
    raise SystemExit("Incorrect principal class")
if info["CFBundleExecutable"] != plugin or info["CFBundleIdentifier"] != identifier:
    raise SystemExit("Incorrect plug-in identity")
image = (boot / "kernel_2712.img").read_bytes()
wordmark = (project / "platform/bcm2712/pectin.rle").read_bytes()
if not wordmark or wordmark not in image[:0x6000]:
    raise SystemExit("Missing pectin boot wordmark")

# Match the packed tree to the image before comparing the Apple platform
# fields. Board discovery supplies the hardware name separately.
source = Path(os.environ["PECTIN_INPUTS"]) / "apple/DeviceTree.vma2macosap.bin"
original = DeviceTree(source.read_bytes())
tree_bytes = (root / "work/vma2_pi5.dt").read_bytes()
if not tree_bytes or image.count(tree_bytes) != 1:
    raise SystemExit("Cannot identify the assembled device tree")
packed = DeviceTree(tree_bytes)
for node, keys in (
    ("/device-tree", ("model", "compatible", "target-type", "target-sub-type")),
    ("/device-tree/product", ("sub-product-type", "fdr-product-type")),
    ("/device-tree/defaults", ("vmm-present",)),
):
    for key in keys:
        if packed.get(node, key) != original.get(node, key):
            raise SystemExit(f"Changed Apple platform identity at {node}/{key}")

if packed.get("/device-tree/defaults", "sleep-disabled") is not None:
    raise SystemExit("The device tree disables sleep")

# Also reject stale images produced before the packaging check was added.
prefix = b"debug=0x14a "
if image.count(prefix) != 1:
    raise SystemExit("Cannot identify the assembled kernel command line")
start = image.index(prefix)
command, terminator, _ = image[start:start+1024].partition(b"\0")
if not terminator:
    raise SystemExit("Unterminated kernel command line")
BootArguments.check_integrity_options(command)
if any(arg.startswith(b"rd=") for arg in command.split()):
    raise SystemExit("The universal kernel must not select a fixed root device")
if (b"PectinEL2Classes\0" in image) != (os.environ.get("PECTIN_EL2_DIAGNOSTICS", "0") == "1"):
    raise SystemExit("EL2 diagnostic profile mismatch")
if any(name.encode() + b"\0" not in image for name in (plugin, principal)):
    raise SystemExit("Missing plug-in name in kernel image")
if b"IOMobileFramebufferPectinUserClient\0" not in image:
    raise SystemExit("Missing WindowServer-compatible framebuffer user client in kernel image")
executable = (bundle / "Contents/MacOS" / plugin).read_bytes()
for service in ("PectinV3DAccelerator", "PectinMobileFramebuffer"):
    selector = service.encode() + b"\0"
    if selector not in image or selector not in executable:
        raise SystemExit(f"Kernel and Metal plug-in must both use {service}. Rebuild the pair.")


def signature_records():
    for match in re.finditer(re.escape(struct.pack("<III", 1, 8, 2)), image):
        start = match.start() + 32
        count, = struct.unpack_from("<I", image, start - 4)
        end = start + count * 24
        if not count or end > len(image):
            continue
        records = [image[i:i+24] for i in range(start, end, 24)]
        if records == sorted(set(records)):
            yield {record[:20] for record in records}


for records in signature_records():
    if len(records) > 1:
        break
else:
    raise SystemExit("Missing signature records")
intel = (root / "Library/Apple/usr/libexec/oah/libRosettaRuntime").is_file()
arches = ["arm64", "arm64e"] + ["x86_64"] * intel
for arch in arches:
    details = subprocess.check_output(["codesign", "-d", "--arch", arch, "-vvv", bundle],
                                      stderr=subprocess.STDOUT, text=True)
    match = re.search(r"^CDHash=([a-f0-9]{40})$", details, re.M)
    if not match or bytes.fromhex(match[1]) not in records:
        raise SystemExit(f"Kernel and {arch} driver differ")
print(f"Verified {len(arches)} {plugin} slices in {len(records):,} signature records")
files = [boot / name for name in ("config.txt", "kernel_2712.img", "armstub8-2712.bin", *DEVICE_TREES)]
files += sorted(p for p in bundle.rglob("*") if p.is_file())
files += sorted(p for p in (root / "Library/Apple/usr").rglob("*") if p.is_file() and not p.is_symlink())
checksums = []
for path in files:
    if not path.stat().st_size:
        raise SystemExit(f"Empty runtime file {path}")
    checksums.append(f"{hashlib.sha256(path.read_bytes()).hexdigest()}  {path.relative_to(root)}\n")
(root / "SHA256SUMS").write_text("".join(checksums))

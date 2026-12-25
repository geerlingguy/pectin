"""Build the Pi kernel and prepare the files for the Swift disk writer."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
from zipfile import BadZipFile
import re
import shutil
import subprocess
import sys

import layout
import progress
import restore
import sources

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from graphics.metal.notices import verify_notices
from kernel.image import verify_boot_files
from rosetta import adapt


def product_files(runtime):
    for folder in ["BOOT", "Library/GPUBundles/PectinMetal.bundle"]:
        for item in sorted((runtime / folder).rglob("*")):
            if item.is_symlink():
                raise ValueError(f"Unexpected link in runtime: {item}")
            if item.is_file():
                yield item
    yield from adapt.translators(runtime / "Library/Apple/usr")


def receipt(runtime, build):
    return {"format": 5, "build": build,
            "sha256": {str(p.relative_to(runtime)): sources.digest(p) for p in product_files(runtime)}}


def verify(runtime, build):
    with progress.activity("Checking runtime files"):
        result = receipt(runtime, build)
    manifest = runtime / "installer.json"
    if not manifest.is_file() or json.loads(manifest.read_bytes()) != result:
        raise ValueError("Expected an intact universal installer runtime for this macOS build. Rebuild with ./pectin-prepare build")
    boot = runtime / "BOOT"
    verify_boot_files(boot)

    bundle = runtime / "Library/GPUBundles/PectinMetal.bundle"
    verify_notices(bundle)
    subprocess.run(["/usr/bin/codesign", "--verify", "--strict", "--all-architectures", bundle], check=True)

    def fingerprint(path, arch):
        text = subprocess.check_output(["/usr/bin/codesign", "-dvvv", "--arch", arch, path],
                                       stderr=subprocess.STDOUT, text=True)
        return bytes.fromhex(re.search(r"^CDHash=([0-9a-f]{40})$", text, re.M)[1])

    normal = (boot / "kernel_2712.img").read_bytes()
    logo = (ROOT / "platform/bcm2712/pectin.rle").read_bytes()
    if not logo or logo not in normal[:0x6000]:
        raise ValueError("Missing pectin boot wordmark")
    if any((boot / name).exists() for name in ("restore.raw", "setup.img", "setup.txt")):
        raise ValueError("Unexpected first-boot installer files")
    usr = runtime / "Library/Apple/usr"
    for arch in ["arm64", "arm64e"] + ["x86_64"] * bool(adapt.translators(usr)):
        if fingerprint(bundle, arch) not in normal:
            raise ValueError("The kernel and Metal plug-in do not match")
    for path in adapt.translators(usr):
        if fingerprint(path, "arm64") not in normal:
            raise ValueError("The kernel and Rosetta do not match")
    if usr.is_dir() and any(os.readlink(usr / "libexec/oah" / name) != "/usr/libexec/rosetta/" + name for name in adapt.LINKS):
        raise ValueError("Unexpected link in Rosetta")


def source_key(build, intel):
    h = hashlib.sha256(build.encode() + b" with Intel apps" * intel)
    for recipe in [build + ".json", "prepare.py", "sources.py", "restore.py"]:
        h.update(Path(__file__).with_name(recipe).read_bytes())
    # cmdline.txt is rendered separately for each drive, even on a cache hit.
    h.update((ROOT / "config/config.txt").read_bytes())
    for directory in ["third_party", "graphics", "media", "drivers", "platform", "kernel", "tools/rosetta"]:
        for path in sorted(Path(directory).rglob("*")):
            if any(p in ("__pycache__", ".DS_Store") for p in path.parts):
                continue
            if path.is_file():
                h.update(str(path).encode() + b"\0" + path.read_bytes())
    h.update(Path("Makefile").read_bytes())
    h.update((ROOT / "LICENSE").read_bytes())
    return h.hexdigest()


def compile_runtime(directory, build, intel):
    inputs = directory / "inputs"
    runtime = ROOT / "build/output"
    with progress.activity("Checking runtime sources"):
        key = source_key(build, intel)
    stamp = runtime / "sources.sha256"
    if stamp.is_file() and stamp.read_text() == key:
        verify(runtime, build)
        print("Reusing verified installation runtime")
        return runtime
    sources.runtime(inputs, intel=intel)
    shutil.copyfile(ROOT / "tools/prepare" / (build + ".json"), inputs / "reference.json")
    log = directory / "build.log"
    with log.open("w") as stream, progress.activity("Compiling pectin"):
        result = subprocess.run(["/usr/bin/make", "runtime",
                                 "PECTIN_INPUTS=" + str(inputs), "PECTIN_SETUP=1"],
                                stdout=stream, stderr=subprocess.STDOUT)
    if result.returncode:
        raise ValueError(f"Compilation failed. See {log}")
    (runtime / "installer.json").write_text(json.dumps(receipt(runtime, build), indent=2))
    verify(runtime, build)
    stamp.write_text(key)
    return runtime


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--build", required=True)
    parser.add_argument("--ipsw", type=Path, required=True)
    parser.add_argument("--work", type=Path, required=True)
    parser.add_argument("--size", type=int)
    parser.add_argument("--account")
    parser.add_argument("--auto-login", action="store_true")
    parser.add_argument("--ssh", action="store_true")
    parser.add_argument("--ssh-key", type=Path)
    parser.add_argument("--hdmi-boot", choices=layout.HDMI_BOOTS, default="logo")
    parser.add_argument("--uart-log", choices=layout.UART_LOGS, default="brief")
    parser.add_argument("--uart-console", choices=layout.UART_CONSOLES, default="debug")
    parser.add_argument("--fan-curve", choices=layout.FAN_CURVES, default="default")
    parser.add_argument("--intel-apps", action="store_true")
    parser.add_argument("--runtime", type=Path)
    args = parser.parse_args()
    if args.auto_login and not args.account:
        parser.error("--auto-login requires --account NAME")
    if args.ssh_key and (not args.account or not args.ssh):
        parser.error("--ssh-key requires --account NAME and --ssh")
    if args.hdmi_boot == "verbose" and args.uart_log == "verbose":
        parser.error("--hdmi-boot verbose cannot be combined with --uart-log verbose (use firmware, brief, or off)")
    if args.uart_log == "off" and args.uart_console == "header":
        parser.error("--uart-console header requires UART logging to be enabled")
    if args.build != "26B131" or os.geteuid() == 0:
        raise ValueError("Expected a supported release and an unprivileged user")
    if args.intel_apps and args.runtime and not adapt.translators(args.runtime / "Library/Apple/usr"):
        raise ValueError("This runtime does not support Intel apps. Rebuild it with ./pectin-prepare build --intel-apps")
    if sys.version_info < (3, 11):
        raise ValueError("Install Python 3.11 or newer with Homebrew.")
    if args.runtime is None and any(c in str(ROOT) for c in " ,"):
        raise ValueError("Use a checkout path without commas or spaces for the runtime compiler")
    directory = ROOT / "build/prepare" / args.build
    directory.mkdir(exist_ok=True, parents=True)
    with (directory / "building.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        restore.unpack(args.ipsw, args.build, directory, intel=bool(args.size and args.intel_apps))
        if args.runtime:
            runtime = args.runtime.resolve()
            verify(runtime, args.build)
        else:
            runtime = compile_runtime(directory, args.build, args.intel_apps)
        print(f"Verified installer runtime: {runtime}", flush=True)
        if args.size:
            print("Preparing a direct-boot macOS drive image…", flush=True)
            sources.helper(directory)
            layout.assemble(args.work, directory, runtime, args.size, args.account,
                            auto_login=args.auto_login, ssh=args.ssh, ssh_key=args.ssh_key,
                            hdmi_boot=args.hdmi_boot, uart_log=args.uart_log,
                            uart_console=args.uart_console, fan_curve=args.fan_curve, intel=args.intel_apps)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, BadZipFile, subprocess.CalledProcessError) as error:
        sys.exit(f"Preparation failed: {error}")

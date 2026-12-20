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


def product_files(runtime):
    for folder in ["BOOT", "Library/GPUBundles/PectinMetal.bundle"]:
        for item in sorted((runtime / folder).rglob("*")):
            if item.is_symlink():
                raise ValueError(f"Unexpected link in runtime: {item}")
            if item.is_file():
                yield item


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
    for arch in ("arm64", "arm64e"):
        if fingerprint(bundle, arch) not in normal:
            raise ValueError("The kernel and Metal plug-in do not match")


def source_key(build):
    h = hashlib.sha256(build.encode())
    for recipe in [build + ".json", "prepare.py", "sources.py", "restore.py"]:
        h.update(Path(__file__).with_name(recipe).read_bytes())
    # cmdline.txt is rendered separately for each drive, even on a cache hit.
    h.update((ROOT / "config/config.txt").read_bytes())
    for directory in ["third_party", "graphics", "media", "drivers", "platform", "kernel"]:
        for path in sorted(Path(directory).rglob("*")):
            if any(p in ("__pycache__", ".DS_Store") for p in path.parts):
                continue
            if path.is_file():
                h.update(str(path).encode() + b"\0" + path.read_bytes())
    h.update(Path("Makefile").read_bytes())
    h.update((ROOT / "LICENSE").read_bytes())
    return h.hexdigest()


def compile_runtime(directory, build):
    inputs = directory / "inputs"
    runtime = ROOT / "build/output"
    with progress.activity("Checking runtime sources"):
        key = source_key(build)
    stamp = runtime / "sources.sha256"
    if stamp.is_file() and stamp.read_text() == key:
        verify(runtime, build)
        print("Reusing verified installation runtime")
        return runtime
    sources.runtime(inputs)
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
    parser.add_argument("--runtime", type=Path)
    args = parser.parse_args()
    if args.auto_login and not args.account:
        parser.error("--auto-login requires --account NAME")
    if args.build != "26B131" or os.geteuid() == 0:
        raise ValueError("Expected a supported release and an unprivileged user")
    if sys.version_info < (3, 11):
        raise ValueError("Install Python 3.11 or newer with Homebrew.")
    if args.runtime is None and any(c in str(ROOT) for c in " ,"):
        raise ValueError("Use a checkout path without commas or spaces for the runtime compiler")
    directory = ROOT / "build/prepare" / args.build
    directory.mkdir(exist_ok=True, parents=True)
    with (directory / "building.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        restore.unpack(args.ipsw, args.build, directory)
        if args.runtime:
            runtime = args.runtime.resolve()
            verify(runtime, args.build)
        else:
            runtime = compile_runtime(directory, args.build)
        print(f"Verified installer runtime: {runtime}", flush=True)
        if args.size:
            print("Preparing a direct-boot macOS drive image…", flush=True)
            sources.helper(directory)
            layout.assemble(args.work, directory, runtime, args.size, args.account, auto_login=args.auto_login, ssh=args.ssh)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, BadZipFile, subprocess.CalledProcessError) as error:
        sys.exit(f"Preparation failed: {error}")

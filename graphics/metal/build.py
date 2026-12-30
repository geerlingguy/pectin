#!/usr/bin/env python3
"""Build a signed universal Metal plug-in with the HEVC provider.

With --intel it also has a slice for Intel apps in Rosetta 2, without the HEVC provider.
"""
import os
import hashlib
import subprocess
import sys
from pathlib import Path

from notices import RESOURCE, runtime_notices

PROJECT = Path(__file__).resolve().parents[2]
SRC_M = Path(__file__).with_name("device.m")
GRAPHICS = PROJECT / "graphics"
OUT = PROJECT / "build/graphics/out"
NAME = "PectinMetal"
PRINCIPAL = "PectinV3DDevice"
IDENTIFIER = "io.github.cosmo.pectin.driver.Metal"
SCRATCH = Path(os.environ["PECTIN_OUTPUT"]) / "Library/GPUBundles"
WORK = PROJECT / "build/graphics" / NAME
CLANG = os.environ.get("PECTIN_CLANG", "/opt/homebrew/opt/llvm/bin/clang")
LD64_LLD = os.environ.get("PECTIN_LD64_LLD", "/opt/homebrew/opt/lld/bin/ld64.lld")
BUNDLE = SCRATCH / (NAME + ".bundle")
INTEL = "--intel" in sys.argv[1:]
LLVM_CONFIG = os.environ.get("LLVM_CONFIG", "/opt/homebrew/opt/llvm/bin/llvm-config")

INFO_PLIST = f"""<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleDevelopmentRegion</key>
    <string>en</string>
    <key>CFBundleExecutable</key>
    <string>{NAME}</string>
    <key>CFBundleIdentifier</key>
    <string>{IDENTIFIER}</string>
    <key>CFBundleInfoDictionaryVersion</key>
    <string>6.0</string>
    <key>CFBundleName</key>
    <string>{NAME}</string>
    <key>CFBundlePackageType</key>
    <string>BNDL</string>
    <key>CFBundleShortVersionString</key>
    <string>2.0</string>
    <key>CFBundleVersion</key>
    <string>27</string>
    <key>NSPrincipalClass</key>
    <string>{PRINCIPAL}</string>
</dict>
</plist>
"""
INC = WORK / "inc"
TBD = WORK / "tbd"

MATH_H = """#pragma once
static inline float fabsf(float x) { return __builtin_fabsf(x); }
static inline float sqrtf(float x) { return __builtin_sqrtf(x); }
static inline float fminf(float a, float b) { return a < b ? a : b; }
static inline float fmaxf(float a, float b) { return a > b ? a : b; }
"""

TBDS = {
    "libobjc.A.tbd": """--- !tapi-tbd
tbd-version: 4
targets: [ x86_64-macos, arm64-macos, arm64e-macos ]
install-name: '/usr/lib/libobjc.A.dylib'
exports:
  - targets: [ x86_64-macos, arm64-macos, arm64e-macos ]
    symbols:
      - _objc_msgSend
      - _objc_msgSendSuper2
      - _objc_msgSend_stret
      - _objc_getClass
      - _class_getInstanceMethod
      - _method_getImplementation
      - _objc_alloc
      - _objc_alloc_init
      - _objc_retain
      - _objc_release
      - _objc_autorelease
      - _objc_autoreleasePoolPush
      - _objc_autoreleasePoolPop
      - _objc_autoreleaseReturnValue
      - _objc_retainAutoreleasedReturnValue
      - _objc_storeStrong
      - _objc_storeWeak
      - _objc_loadWeak
      - _objc_destroyWeak
      - _protocol_getName
      - _sel_getName
      - _object_getClassName
      - __objc_empty_cache
    objc-classes:
      - NSObject
...
""",
    "CoreFoundation.tbd": """--- !tapi-tbd
tbd-version: 4
targets: [ x86_64-macos, arm64-macos, arm64e-macos ]
install-name: '/System/Library/Frameworks/CoreFoundation.framework/Versions/A/CoreFoundation'
exports:
  - targets: [ x86_64-macos, arm64-macos, arm64e-macos ]
    symbols:
      - _CFRetain
      - _CFRelease
      - _CFEqual
      - _CFDictionaryGetValue
      - ___CFConstantStringClassReference
...
""",
    "Foundation.tbd": """--- !tapi-tbd
tbd-version: 4
targets: [ x86_64-macos, arm64-macos, arm64e-macos ]
install-name: '/System/Library/Frameworks/Foundation.framework/Versions/C/Foundation'
exports:
  - targets: [ x86_64-macos, arm64-macos, arm64e-macos ]
    symbols:
      - _NSLog
    objc-classes:
      - NSString
      - NSArray
      - NSDictionary
      - NSError
      - NSMethodSignature
      - NSInvocation
...
""",
    "IOSurface.tbd": """--- !tapi-tbd
tbd-version: 4
targets: [ x86_64-macos, arm64-macos, arm64e-macos ]
install-name: '/System/Library/Frameworks/IOSurface.framework/Versions/A/IOSurface'
exports:
  - targets: [ x86_64-macos, arm64-macos, arm64e-macos ]
    symbols:
      - _IOSurfaceGetID
      - _IOSurfaceGetSeed
      - _IOSurfaceLookup
      - _IOSurfaceIncrementUseCount
      - _IOSurfaceDecrementUseCount
      - _IOSurfaceCopyValue
      - _IOSurfaceGetPixelFormat
      - _IOSurfaceLock
      - _IOSurfaceUnlock
      - _IOSurfaceGetBaseAddress
      - _IOSurfaceGetWidth
      - _IOSurfaceGetHeight
      - _IOSurfaceGetBytesPerRow
      - _IOSurfaceGetAllocSize
      - _IOSurfaceGetPlaneCount
      - _IOSurfaceGetBaseAddressOfPlane
      - _IOSurfaceGetWidthOfPlane
      - _IOSurfaceGetHeightOfPlane
      - _IOSurfaceGetBytesPerRowOfPlane
      - _IOSurfaceGetBytesPerElementOfPlane
...
""",
    "Metal.tbd": """--- !tapi-tbd
tbd-version: 4
targets: [ x86_64-macos, arm64-macos, arm64e-macos ]
install-name: '/System/Library/Frameworks/Metal.framework/Versions/A/Metal'
exports:
  - targets: [ x86_64-macos, arm64-macos, arm64e-macos ]
    objc-classes:
      - _MTLDevice
      - _MTLObjectWithLabel
      - MTLTextureDescriptor
...
""",
}


def bundle_cdhash(arch: str) -> str:
    report = subprocess.run(
        ["/usr/bin/codesign", "-d", "--arch", arch, "-vvv", str(BUNDLE)],
        stderr=subprocess.PIPE, text=True, check=True).stderr
    hashes = [l[7:] for l in report.splitlines() if l.startswith("CDHash=")]
    if len(hashes) != 1 or len(hashes[0]) != 40 or len(bytes.fromhex(hashes[0])) != 20:
        raise ValueError(f"Invalid final {arch} CDHash")
    return hashes[0]


def build_slices(slices: list, binary: Path) -> None:
    # Each input comes from this build. Only the universal bundle is installed.
    adapter = WORK / "prepare-slice"
    source = SRC_M.parent / "packaging/slice.cpp"
    arm64, arm64e = slices[0], WORK / "device.arm64e"
    subprocess.run(["xcrun", "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                    source, "-o", adapter], check=True)
    subprocess.run([adapter, arm64, arm64e], check=True)
    subprocess.run(["xcrun", "lipo", "-create", *slices, arm64e, "-output", binary], check=True)
    arches = subprocess.check_output(["xcrun", "lipo", "-archs", binary], text=True)
    if sorted(arches.split()) != ["arm64", "arm64e"] + ["x86_64"] * INTEL:
        raise ValueError(f"Unexpected Metal architectures: {arches.strip()}")


def link(arch: str, webkit: Path) -> Path:
    """Build the plug-in for one architecture."""
    hevc = PROJECT / "media/hevc"
    out = OUT if arch == "arm64" else OUT.with_name(arch)
    cpu = ["-mcpu=cortex-a76"] if arch == "arm64" else []
    mfws_libs = [out / "lib/libmfv3d.a", out / "lib/libpectin_mesa.a"]
    res_dir = subprocess.check_output([CLANG, "-print-resource-dir"], text=True).strip()
    res_inc = f"{res_dir}/include"

    obj = WORK / f"device.{arch}.o"
    binary = WORK / f"device.{arch}"

    subprocess.run([
        CLANG, "-target", arch + "-apple-macos15.0", *cpu, "-x", "objective-c",
        "-nostdinc", "-I", str(INC), "-I", str(SRC_M.parent), "-isystem", res_inc,
        "-I", str(SRC_M.parent / "freestanding"),
        "-I", str(OUT / "generated"),
        "-I", str(OUT / "mesa-build/src/broadcom/cle"),
        "-I", str(OUT.parent / "mesa/src"),
        "-O2", "-fno-stack-protector", "-fno-builtin",
        "-DPECTIN_GRAPHICS_DIAGNOSTICS=" + os.environ.get("PECTIN_GRAPHICS_DIAGNOSTICS", "0"),
        "-fobjc-runtime=macosx-15.0", "-fno-objc-arc", "-fobjc-weak",
        # LLVM 22+ emits objc_msgSend$sel / objc_msgSendClass$sel$cls stubs; lld can't
        # synthesize the class variant. Disable both to get plain objc_msgSend calls.
        "-fno-objc-msgsend-selector-stubs", "-fno-objc-msgsend-class-selector-stubs",
        "-I", str(GRAPHICS / "compositor"), "-I", str(GRAPHICS / "compiler"),
        "-c", str(SRC_M), "-o", str(obj),
    ], check=True)
    # Compile the same surface and buffer planner as the kernel driver.
    hevc_objs = []
    sources = [] if arch != "arm64" else [PROJECT / "drivers/video/hevc_layout.c",
              hevc / "plugin" / "hook.c", *(hevc / "src" / (n + ".c") for n in ("provider", "engine", "pace", "kept", "software", "kern_v3d")),
              *(hevc / "lib" / (n + ".c") for n in ("params", "slice", "decoder", "emit"))]
    for c in sources:
        o = WORK / f"hevc_{c.stem}.arm64.o"
        subprocess.run(["xcrun", "clang", "-std=gnu11", "-target", "arm64-apple-macos15.0", "-mcpu=cortex-a76", "-O2",
            "-I", str(webkit),
            "-Wall", "-Wextra", "-Werror", "-fvisibility=hidden", "-fno-stack-protector", "-c", str(c), "-o", str(o)], check=True)
        hevc_objs.append(str(o))
    # Mesa uses the SDK's libSystem and IOKit. Only emit stubs for the other dependencies.
    link_libs = [str(TBD / name) for name in TBDS]
    lib_mtime = mfws_libs[0].stat().st_mtime
    mfws_srcs = [GRAPHICS / "compositor" / name for name in ("mfws.h", "mfws.c", "stream.h", "stream.c")]
    stale = [p for p in mfws_srcs if p.exists() and p.stat().st_mtime > lib_mtime]
    if stale:
        raise RuntimeError(
            "libmfv3d.a is older than "
            + ", ".join(p.name for p in stale)
            + " — run make graphics first to avoid struct mfws_draw ABI mismatch"
        )
    sdk = subprocess.check_output(["xcrun", "--sdk", "macosx", "--show-sdk-path"], text=True).strip()
    rt = Path(subprocess.check_output(["xcrun", "clang", "-print-resource-dir"], text=True).strip())
    llvm_libdir = subprocess.check_output([LLVM_CONFIG, "--libdir"], text=True).strip()
    mfcs_libs = [str(out / "lib/libair2nir.a"), str(out / "obj/mfcs_zstd_stubs.o"), "-L" + llvm_libdir] + (
        out / "llvm-static.libs").read_text().split()
    print(f"[METAL] linking the AIR compute back end (mfcs, static LLVM) for {arch}")
    link_libs = mfcs_libs + [str(p) for p in mfws_libs] + link_libs + [
        "-syslibroot", sdk, "-framework", "IOKit", "-lexpat", "-lz", "-lc++", "-lSystem",
        str(rt / "lib" / "darwin" / "libclang_rt.osx.a")]
    print(f"[METAL] linking the V3D back end from {GRAPHICS}")
    subprocess.run([
        LD64_LLD, "-arch", arch, "-platform_version", "macos", "15.0", "15.0",
        "-fixup_chains", "-bundle", "-adhoc_codesign",
        # Metal only looks up this class. If the C++ symbols were exported as well, dyld would merge the
        # weak ones with those of an app that has its own LLVM, and the two versions would share data.
        "-exported_symbol", f"_OBJC_CLASS_$_{PRINCIPAL}",
        str(obj), *hevc_objs,
        *link_libs, "-framework", "CoreFoundation",
        "-o", str(binary),
    ], check=True)
    return binary


def main() -> None:
    hevc = PROJECT / "media/hevc"
    webkit = Path(os.environ["PECTIN_INPUTS"]) / "webkit"
    for line in (hevc / "spi/HEADERS.sha").read_text().splitlines():
        expected, name = line.split()
        header = webkit / name
        if not header.is_file() or hashlib.sha256(header.read_bytes()).hexdigest() != expected:
            raise SystemExit(f"Missing or mismatched {header}. See docs/runtime.md for the pinned WebKit headers.")

    SCRATCH.mkdir(parents=True, exist_ok=True)
    INC.mkdir(parents=True, exist_ok=True)
    TBD.mkdir(parents=True, exist_ok=True)
    (INC / "math.h").write_text(MATH_H)
    (INC / "string.h").write_text("""#pragma once
#include <stddef.h>
void *memcpy(void *dst, const void *src, size_t n);
void *memset(void *dst, int c, size_t n);
int strcmp(const char *a, const char *b);
int strncmp(const char *a, const char *b, size_t n);
size_t strlen(const char *s);
""")
    (INC / "stdio.h").write_text("#pragma once\n")
    for name, body in TBDS.items():
        (TBD / name).write_text(body)

    binaries = [link(arch, webkit) for arch in ["arm64"] + ["x86_64"] * INTEL]

    # Seal the final universal bundle, including Info.plist. A thin linker
    # signature does not cover bundle metadata. Export only the signed bytes.
    macos_dir = BUNDLE / "Contents" / "MacOS"
    macos_dir.mkdir(parents=True, exist_ok=True)
    (BUNDLE / "Contents" / "Info.plist").write_text(INFO_PLIST)
    notices = BUNDLE / RESOURCE
    notices.parent.mkdir(exist_ok=True)
    notices.write_bytes(runtime_notices())
    exe = macos_dir / NAME
    build_slices(binaries, exe)
    exe.chmod(0o755)
    subprocess.run(["/usr/bin/codesign", "--force", "--sign", "-", "--timestamp=none",
                    str(BUNDLE)], check=True)
    subprocess.run(["/usr/bin/codesign", "--verify", "--strict", "--all-architectures",
                    str(BUNDLE)], check=True)
    hashes = {arch: bundle_cdhash(arch) for arch in ["arm64", "arm64e"] + ["x86_64"] * INTEL}
    raw = exe.read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    (SCRATCH / "CDHASHES.txt").write_text("".join(f"{arch:6} {value}\n" for arch, value in hashes.items()))
    print(f"BUNDLE={BUNDLE}")
    print(f"OUT_SIZE={len(raw)}")
    print(f"OUT_SHA256={sha}")
    for arch, value in hashes.items():
        print(f"CDHASH_{arch.upper()}={value}")


if __name__ == "__main__":
    main()

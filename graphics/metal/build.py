#!/usr/bin/env python3
"""Build a signed universal Metal plug-in with the HEVC provider."""
import os
import hashlib
import subprocess
from pathlib import Path

from notices import RESOURCE, runtime_notices

PROJECT = Path(__file__).resolve().parents[2]
SRC_M = Path(__file__).with_name("device.m")
WINDFALL_M = PROJECT / "windfall/renderer/metal/MalumAltraMetal.m"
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
MFWS_LIBS = [OUT / "lib/libmfv3d.a", OUT / "lib/libpectin_mesa.a"]
MFCS_LIB = OUT / "lib/libair2nir.a"
MFCS_ZSTD = OUT / "obj/mfcs_zstd_stubs.o"
MFCS_LLVM_LIST = OUT / "llvm-static.libs"
LLVM_CONFIG = os.environ.get("LLVM_CONFIG", "/opt/homebrew/opt/llvm/bin/llvm-config")
# Minimum macOS: 26, the version Homebrew's static LLVM libraries are built
# for (with 15 here, ld64.lld warned once per LLVM object file). The code may
# well run on older macOS versions, but it is only tested on macOS 27.
MACOS_MIN = "26.0"
for required in [*MFWS_LIBS, MFCS_LIB, MFCS_ZSTD, MFCS_LLVM_LIST]:
    if not required.is_file():
        raise FileNotFoundError(required)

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
targets: [ arm64-macos, arm64e-macos ]
install-name: '/usr/lib/libobjc.A.dylib'
exports:
  - targets: [ arm64-macos, arm64e-macos ]
    symbols:
      - _objc_msgSend
      - _objc_msgSendSuper2
      - _objc_getClass
      - _class_getInstanceMethod
      - _method_getImplementation
      - _method_setImplementation
      - _sel_registerName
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
targets: [ arm64-macos, arm64e-macos ]
install-name: '/System/Library/Frameworks/CoreFoundation.framework/Versions/A/CoreFoundation'
exports:
  - targets: [ arm64-macos, arm64e-macos ]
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
targets: [ arm64-macos, arm64e-macos ]
install-name: '/System/Library/Frameworks/Foundation.framework/Versions/C/Foundation'
exports:
  - targets: [ arm64-macos, arm64e-macos ]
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
targets: [ arm64-macos, arm64e-macos ]
install-name: '/System/Library/Frameworks/IOSurface.framework/Versions/A/IOSurface'
exports:
  - targets: [ arm64-macos, arm64e-macos ]
    symbols:
      - _IOSurfaceCreate
      - _IOSurfaceSetValue
      - _IOSurfaceRemoveValue
      - _IOSurfaceGetID
      - _IOSurfaceGetSeed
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
targets: [ arm64-macos, arm64e-macos ]
install-name: '/System/Library/Frameworks/Metal.framework/Versions/A/Metal'
exports:
  - targets: [ arm64-macos, arm64e-macos ]
    objc-classes:
      - _MTLDevice
      - _MTLObjectWithLabel
      - MTLTextureDescriptor
...
""",
}


def desktop_renderer(res_inc: str) -> list[str]:
    """Windfall's WindowServer device (the AMD card draws the desktop); used only while it is switched on."""
    source = WINDFALL_M
    if not source.is_file():
        print("[METAL] no windfall submodule: building without the AMD desktop renderer")
        return []
    obj = WORK / "windfall_desktop.arm64.o"
    subprocess.run([
        CLANG, "-target", "arm64-apple-macos" + MACOS_MIN, "-mcpu=cortex-a76", "-x", "objective-c",
        "-nostdinc", "-I", str(INC), "-I", str(source.parent), "-isystem", res_inc,
        "-O2", "-fno-stack-protector", "-fno-builtin", "-fvisibility=hidden", "-w",
        "-DTARGET_ALTRA=1", "-DWINDFALL_HOST_PECTIN=1",
        "-fobjc-runtime=macosx-" + MACOS_MIN, "-fno-objc-arc",
        "-fno-objc-msgsend-selector-stubs", "-fno-objc-msgsend-class-selector-stubs",
        "-c", str(source), "-o", str(obj),
    ], check=True)
    return [str(obj)]


def bundle_cdhash(arch: str) -> str:
    report = subprocess.run(
        ["/usr/bin/codesign", "-d", "--arch", arch, "-vvv", str(BUNDLE)],
        stderr=subprocess.PIPE, text=True, check=True).stderr
    hashes = [l[7:] for l in report.splitlines() if l.startswith("CDHash=")]
    if len(hashes) != 1 or len(hashes[0]) != 40 or len(bytes.fromhex(hashes[0])) != 20:
        raise ValueError(f"Invalid final {arch} CDHash")
    return hashes[0]


def build_slices(arm64: Path, binary: Path) -> None:
    # Each input comes from this build. Only the universal bundle is installed.
    adapter = WORK / "prepare-slice"
    source = SRC_M.parent / "packaging/slice.cpp"
    arm64e = WORK / "device.arm64e"
    subprocess.run(["xcrun", "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                    source, "-o", adapter], check=True)
    subprocess.run([adapter, arm64, arm64e], check=True)
    subprocess.run(["xcrun", "lipo", "-create", arm64, arm64e, "-output", binary], check=True)
    arches = subprocess.check_output(["xcrun", "lipo", "-archs", binary], text=True)
    if sorted(arches.split()) != ["arm64", "arm64e"]:
        raise ValueError(f"Unexpected Metal architectures: {arches.strip()}")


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
size_t strlen(const char *s);
""")
    (INC / "stdio.h").write_text("#pragma once\n")
    for name, body in TBDS.items():
        (TBD / name).write_text(body)

    res_dir = subprocess.check_output([CLANG, "-print-resource-dir"], text=True).strip()
    res_inc = f"{res_dir}/include"

    obj = WORK / "device.arm64.o"
    arm64_bin = WORK / "device.arm64"

    subprocess.run([
        CLANG, "-target", "arm64-apple-macos" + MACOS_MIN, "-mcpu=cortex-a76", "-x", "objective-c",
        "-nostdinc", "-I", str(INC), "-I", str(SRC_M.parent), "-isystem", res_inc,
        "-I", str(SRC_M.parent / "freestanding"),
        "-I", str(OUT / "generated"),
        "-I", str(OUT / "mesa-build/src/broadcom/cle"),
        "-I", str(OUT.parent / "mesa/src"),
        "-O2", "-fno-stack-protector", "-fno-builtin",
        "-DPECTIN_GRAPHICS_DIAGNOSTICS=" + os.environ.get("PECTIN_GRAPHICS_DIAGNOSTICS", "0"),
        f"-DPECTIN_WINDFALL_DESKTOP={int(WINDFALL_M.is_file())}",
        "-fobjc-runtime=macosx-" + MACOS_MIN, "-fno-objc-arc", "-fobjc-weak",
        # LLVM 22+ emits objc_msgSend$sel / objc_msgSendClass$sel$cls stubs; lld can't
        # synthesize the class variant. Disable both to get plain objc_msgSend calls.
        "-fno-objc-msgsend-selector-stubs", "-fno-objc-msgsend-class-selector-stubs",
        "-I", str(GRAPHICS / "compositor"), "-I", str(GRAPHICS / "compiler"),
        "-c", str(SRC_M), "-o", str(obj),
    ], check=True)
    windfall_objs = desktop_renderer(res_inc)
    # Compile the same surface and buffer planner as the kernel driver.
    hevc_objs = []
    for c in [PROJECT / "drivers/video/hevc_layout.c",
              hevc / "plugin" / "hook.c", *(hevc / "src" / (n + ".c") for n in ("provider", "engine", "kept", "software", "sand", "kern_v3d")),
              *(hevc / "lib" / (n + ".c") for n in ("params", "slice", "decoder", "emit"))]:
        o = WORK / f"hevc_{c.stem}.arm64.o"
        subprocess.run(["xcrun", "clang", "-std=gnu11", "-target", "arm64-apple-macos" + MACOS_MIN, "-mcpu=cortex-a76", "-O2",
            "-I", str(webkit),
            "-Wall", "-Wextra", "-Werror", "-fvisibility=hidden", "-fno-stack-protector", "-c", str(c), "-o", str(o)], check=True)
        hevc_objs.append(str(o))
    # Mesa uses the SDK's libSystem and IOKit. Only emit stubs for the other dependencies.
    link_libs = [str(TBD / name) for name in TBDS]
    lib_mtime = MFWS_LIBS[0].stat().st_mtime
    mfws_srcs = [GRAPHICS / "compositor" / "mfws.h", GRAPHICS / "compositor" / "mfws.c",
                 GRAPHICS / "compositor" / "mfws_shaders.inc",
                 GRAPHICS / "compositor" / "mfws_key.h", GRAPHICS / "compositor" / "mfws_capture.h"]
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
    mfcs_libs = [str(MFCS_LIB), str(MFCS_ZSTD), "-L" + llvm_libdir] + MFCS_LLVM_LIST.read_text().split()
    print(f"[METAL] linking the AIR compute back end (mfcs, static LLVM from {llvm_libdir})")
    link_libs = mfcs_libs + [str(p) for p in MFWS_LIBS] + link_libs + [
        "-syslibroot", sdk, "-framework", "IOKit", "-lexpat", "-lz", "-lc++", "-lSystem",
        str(rt / "lib" / "darwin" / "libclang_rt.osx.a")]
    print(f"[METAL] linking the V3D back end from {GRAPHICS}")
    subprocess.run([
        LD64_LLD, "-arch", "arm64", "-platform_version", "macos", MACOS_MIN, MACOS_MIN,
        "-fixup_chains", "-bundle", "-adhoc_codesign",
        str(obj), *windfall_objs, *hevc_objs,
        *link_libs, "-framework", "CoreFoundation",
        "-o", str(arm64_bin),
    ], check=True)

    # Seal the final universal bundle, including Info.plist. A thin linker
    # signature does not cover bundle metadata. Export only the signed bytes.
    macos_dir = BUNDLE / "Contents" / "MacOS"
    macos_dir.mkdir(parents=True, exist_ok=True)
    (BUNDLE / "Contents" / "Info.plist").write_text(INFO_PLIST)
    notices = BUNDLE / RESOURCE
    notices.parent.mkdir(exist_ok=True)
    notices.write_bytes(runtime_notices())
    exe = macos_dir / NAME
    # Keep the binary this build replaces (the one a device may still have
    # installed): kernel/build.py trusts these too, so a kernel rebuilt for
    # another reason doesn't make the installed bundle untrusted (WindowServer
    # refuses an untrusted PectinMetal and aborts at boot).
    if exe.is_file():
        previous = SCRATCH / "previous"
        previous.mkdir(exist_ok=True)
        old = exe.read_bytes()
        (previous / f"{NAME}-{hashlib.sha256(old).hexdigest()[:12]}").write_bytes(old)
        for stale in sorted(previous.glob(NAME + "-*"), key=lambda p: p.stat().st_mtime)[:-3]:
            stale.unlink()
    build_slices(arm64_bin, exe)
    exe.chmod(0o755)
    subprocess.run(["/usr/bin/codesign", "--force", "--sign", "-", "--timestamp=none",
                    str(BUNDLE)], check=True)
    subprocess.run(["/usr/bin/codesign", "--verify", "--strict", "--all-architectures",
                    str(BUNDLE)], check=True)
    cd_arm64 = bundle_cdhash("arm64")
    cd_arm64e = bundle_cdhash("arm64e")
    raw = exe.read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    (SCRATCH / "CDHASHES.txt").write_text(f"arm64  {cd_arm64}\narm64e {cd_arm64e}\n")
    print(f"BUNDLE={BUNDLE}")
    print(f"OUT_SIZE={len(raw)}")
    print(f"OUT_SHA256={sha}")
    print(f"CDHASH_ARM64={cd_arm64}")
    print(f"CDHASH_ARM64E={cd_arm64e}")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Build and inject the C++20 Raspberry Pi 5 (BCM2712) hardware driver
suite (`pi5_kext`) into macOS 27.2.1 `vma2_arm64_e.img`.

Memory placement inside dead FairPlayIOKit cipher regions (zero live symbol overlap):
  - RO (.rodata)        : 0xfffffe0008d00000 .. 0xfffffe0008d7f000 (508 KiB max)
  - RX (.text)          : 0xfffffe0008d88000 .. 0xfffffe0008df7000 (444 KiB max)
  - RW (.data + .bss)   : 0xfffffe000ad1e000 .. 0xfffffe000ad24000 ( 24 KiB max)

Single-instruction hook in bsd_init:
  - 0xfffffe000a474e8c: `bl _IOFindBSDRoot` -> `bl pectin_find_bsd_root`
"""

from __future__ import annotations

import argparse
import importlib.util
import os
import re
import shutil
import struct
import subprocess
from pathlib import Path

VIRT_BASE = 0xfffffe0007004000
KEXT_RO_VA = 0xfffffe0008d00000
KEXT_RO_MAX = 0x7f000
KEXT_RX_VA = 0xfffffe0008d88000
KEXT_RX_MAX = 0x6f000
KEXT_RW_VA = 0xfffffe000ad1e000
KEXT_RW_MAX = 0x6000
HOOK_BL_VA = 0xfffffe000a474e8c
HOOK_EXPECTED_INSN = 0x940d1847  # bl 0xfffffe000a7bafa8 (_IOFindBSDRoot)
VMM_HOOK_VA = 0xfffffe000a58961c
VMM_HOOK_EXPECTED_INSN = 0xd503237f  # pacibsp at sysctl_hv_vmm_present

SOURCES = [
    "vc_mailbox.cpp",
    "cpu_report.cpp",
    "hevc_bus.cpp",
    "hevc_irq_bus.cpp",
    "hevc_engine.cpp",
    "hevc_service.cpp",
    "hevc_check.c",
    "hevc_regs.c",
    "hevc_layout.c",
    "rtc_bcm2712.cpp",
    "sdhci_bcm2712.cpp",
    "nvme_bcm2712.cpp",
    "pcie1_devices.cpp",
    "polaris_accel.cpp",
    "atom_bios.cpp",
    "v3d71_hw.cpp",
    "v3d_service.cpp",
    "display_bcm2712.cpp",
    "hdmi_kms_bcm2712.cpp",
    "hdmi_audio_bcm2712.cpp",
    "hdmi_audio_iokit.cpp",
    "eth_rp1_macb.cpp",
    "registry.cpp",
    "rp1.cpp",
    "cam_rp1_csi.cpp",
    "cam_uvc_bridge.cpp",
    "fan_rp1.cpp",
    "pwrbtn_bcm2712.cpp",
    "smc_pi5.cpp",
    "boot_device.cpp",
    "header.cpp",
    "rp1_msi.cpp",
    "pl011.cpp",
    "nvstore_ean.cpp",
    "freeze_probe.cpp",
    "usb_storage_rp1.cpp",
    "xhci_rp1.cpp",
    "bluetooth_cyw43455.cpp",
    "sdio_bcm2712.cpp",
    "sdio_bcm2712_dat1.cpp",
    "wifi_cyw43455.cpp",
    "cyw43455_firmware.cpp",
    "cyw43455_link.cpp",
    "cyw43455_debug.cpp",
    "aes_accel.cpp",
    "sysinfo_pi5.cpp",
    "iokit.cpp",
    "root_search.cpp",
]

NATIVE_WIFI_SOURCES = (
    "wifi_native_registry.cpp",
    "wifi_native_boot.cpp",
    "wifi_native_wcl_scan.cpp",
    "wifi_native_scan_events.cpp",
    "wifi_native_wcl_kernel.cpp",
    "wifi_native_wcl_join.cpp",
    "wifi_native_join_worker.cpp",
    "wifi_native_skywalk.cpp",
    "wifi_native_skywalk_radio.cpp",
    "wifi_native_wpa2.cpp",
)


# Persistent xART/EAN store (nvstore_ean.cpp): kernelcache functions whose body is replaced by a
# `b <kext function>` at +4 (after `bti c`, in place of `pacibsp`), and data symbols the kext needs.
NVSTORE_REDIRECTS = [
    ("__ZN12AppleNVMeEAN10eanGetSizeEj", "pectin_nv_ean_get_size"),
    ("__ZN12AppleNVMeEAN17eanGetUpdateCountEj", "pectin_nv_ean_get_update_count"),
    ("__ZN12AppleNVMeEAN7eanReadEjPvj", "pectin_nv_ean_read"),
    ("__ZN12AppleNVMeEAN7eanReadEjP18IOMemoryDescriptorj", "pectin_nv_ean_read_md"),
    ("__ZN12AppleNVMeEAN8eanWriteEjPvj", "pectin_nv_ean_write"),
    ("__ZN12AppleNVMeEAN8eanWriteEjP18IOMemoryDescriptorj", "pectin_nv_ean_write_md"),
    ("__ZN12AppleNVMeEAN7eanSwapEjj", "pectin_nv_ean_swap"),
    ("__ZN12AppleNVMeEAN8eanEraseEj", "pectin_nv_ean_erase"),
    ("__ZN24AppleVirtualPlatformXART14initialize_keyEv", "pectin_nv_xart_initialize_key"),
]
NVSTORE_DATA = [
    ("kpi_nv_xart_entropy", "__ZL8_entropy"),
    ("kpi_nv_gMetaClass_AppleNVMeEAN", "__ZN12AppleNVMeEAN10gMetaClassE"),
]
BTI_C = 0xd503245f
PACIBSP = 0xd503237f


def nv_enc_b(pc: int, target: int) -> int:
    delta = (target - pc) >> 2
    if not (-(1 << 25) <= delta < (1 << 25)):
        raise ValueError(f"B target out of range: {pc:#x} -> {target:#x}")
    return 0x14000000 | (delta & 0x3ffffff)


def resolve_nvstore_symbols(kc_ref: Path, synthetic: bool) -> dict[str, int]:
    names = [n for n, _ in NVSTORE_REDIRECTS] + [n for _, n in NVSTORE_DATA]
    if synthetic:
        return {n: 0xfffffe0007100000 + i * 0x100 for i, n in enumerate(names)}
    out = subprocess.check_output(["llvm-nm", "-n", str(kc_ref)], text=True)
    found: dict[str, int] = {}
    wanted = set(names)
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 3 and parts[2] in wanted and parts[2] not in found:
            try:
                found[parts[2]] = int(parts[0], 16)
            except ValueError:
                pass
    missing = wanted - found.keys()
    if missing:
        raise SystemExit(f"ERROR: nvstore symbols missing from {kc_ref}: {sorted(missing)}")
    return found


# Software IOAESAccelerator (aes_accel.cpp): IOCryptoAcceleratorFamily symbols the subclass links
# against, the base vtable slots it overrides (each verified to hold the base method), the special-key
# seed table AppleS8000AESAccelerator::start hands to IOAESAccelerator, and the Pectin UID key.
AES_SYMS = [
    ("kpi_aes_ctor", "__ZN16IOAESAcceleratorC2EPK11OSMetaClass"),
    ("kpi_aes_vtable", "__ZTV16IOAESAccelerator"),
    ("kpi_aes_gMetaClass", "__ZN16IOAESAccelerator10gMetaClassE"),
    ("kpi_aes_start", "__ZN16IOAESAccelerator5startEP9IOService"),
    ("kpi_aes_completeAESQuantum", "__ZN16IOAESAccelerator18completeAESQuantumEP23IOAESAcceleratorCommand"),
]
AES_SLOTS = [
    ("kSlotDtorD1_check", "__ZN16IOAESAcceleratorD1Ev", 0),
    ("kSlotDtorD0_check", "__ZN16IOAESAcceleratorD0Ev", 1),
    ("kSlotGetMetaClass_check", "__ZNK16IOAESAccelerator12getMetaClassEv", 7),
    ("kSlotAesIsKeySupported", "__ZN16IOAESAccelerator14isKeySupportedEj", None),
    ("kSlotAesGetSupportedOptions", "__ZN16IOAESAccelerator19getSupportedOptionsEv", None),
    ("kSlotAesPerformAESQuantum", "__ZN16IOAESAccelerator17performAESQuantumEP23IOAESAcceleratorCommand", None),
    ("kSlotAesPerformImmediateAES", "__ZN16IOAESAccelerator19performImmediateAESEP23IOAESAcceleratorCommand", None),
    ("kSlotAesDisableHardwareKey", "__ZN16IOAESAccelerator18disableHardwareKeyEj", None),
]
AES_LAST_SLOT = "__ZN16IOAESAccelerator12_completeAESEP23IOAESAcceleratorCommand"
AES_S8000_START = "__ZN24AppleS8000AESAccelerator5startEP9IOService"
AES_UID_RE = re.compile(r'uid_key:\s*\n\s*\.ascii\s+"([^"\\]{32})"')


def _load_module(here: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, here / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _load_gen_kpi(here: Path):
    spec = importlib.util.spec_from_file_location("bindings", here / "bindings.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _decode_adrp(insn: int, pc: int) -> int:
    imm = (((insn >> 5) & 0x7FFFF) << 2) | ((insn >> 29) & 3)
    if imm & (1 << 20):
        imm -= 1 << 21
    return (pc & ~0xFFF) + (imm << 12)


def gen_aes_kpi(here: Path, build: Path, kc_ref: Path, synthetic: bool) -> None:
    """Writes aes_kpi_addrs.ld and aes_kpi_slots.hpp for aes_accel.cpp (fails the build on any mismatch)."""
    b26 = (here.parent / "patch.py").read_text()
    m = AES_UID_RE.search(b26)
    if not m:
        raise SystemExit("ERROR: AES: UID key (uid_key .ascii, 32 bytes) not found in patch.py")
    uid = m.group(1).encode()
    if synthetic:
        addrs = {k: 0xfffffe0007200000 + i * 0x100 for i, (k, _) in enumerate(AES_SYMS)}
        addrs["kpi_aes_seed_table"] = 0xfffffe0007300000
        slots = {"kSlotAesIsKeySupported": 275, "kSlotAesGetSupportedOptions": 276,
                 "kSlotAesPerformAESQuantum": 277, "kSlotAesPerformImmediateAES": 279,
                 "kSlotAesDisableHardwareKey": 280}
        nslots, seeds = 285, 13
    else:
        gk = _load_gen_kpi(here)
        syms, addr2sym = gk.load_symbols(kc_ref)
        raw = kc_ref.read_bytes()
        vb = gk.VIRT_BASE
        need = [n for _, n in AES_SYMS] + [n for _, n, _ in AES_SLOTS] + [AES_LAST_SLOT, AES_S8000_START]
        missing = [n for n in need if n not in syms]
        if missing:
            raise SystemExit(f"ERROR: AES symbols missing from {kc_ref}: {missing}")
        addrs = {k: syms[n] for k, n in AES_SYMS}
        vt = gk.vtable_slots(raw, syms["__ZTV16IOAESAccelerator"])
        slots = {}
        for const, name, expect in AES_SLOTS:
            idx = [i for i, v in enumerate(vt) if v == syms[name]]
            if len(idx) != 1 or (expect is not None and idx[0] != expect):
                raise SystemExit(f"ERROR: AES vtable: {name} at slots {idx}, expected {expect}")
            if expect is None:
                slots[const] = idx[0]
        last = [i for i, v in enumerate(vt) if v == syms[AES_LAST_SLOT]]
        if not last or last[0] != len(vt) - 1:
            raise SystemExit(f"ERROR: AES vtable: {AES_LAST_SLOT} is not the last slot ({last}, {len(vt)})")
        nslots = len(vt)
        # Seed table: AppleS8000AESAccelerator::start does `adrp xN; add xN,xN,#lo; str xN,[x20,#152]`
        # and `movi v0.2s,#count; str d0,[x20,#160]` before calling IOAESAccelerator::start.
        st = syms[AES_S8000_START]
        words = [struct.unpack_from("<I", raw, st - vb + 4 * i)[0] for i in range(0x300)]
        table = seeds = None
        for i, w in enumerate(words):
            if (w & 0xFFFFFFE0) == 0xF9004E80 and i >= 2:  # str xN, [x20, #152]
                rn = w & 0x1F
                add, adrp = words[i - 1], words[i - 2]
                if (add & 0xFFC003FF) == (0x91000000 | (rn << 5) | rn) and (adrp & 0x9F00001F) == (0x90000000 | rn):
                    table = _decode_adrp(adrp, st + 4 * (i - 2)) + ((add >> 10) & 0xFFF)
            if w == 0xFD005280 and i >= 1 and (words[i - 1] & 0xFFF8FC1F) == 0x0F000400:  # movi v0.2s; str d0,[x20,#160]
                mv = words[i - 1]
                seeds = (((mv >> 16) & 7) << 5) | ((mv >> 5) & 0x1F)
        if table is None or not seeds:
            raise SystemExit("ERROR: AES: special-key seed table not found in AppleS8000AESAccelerator::start")
        for j in range(seeds):
            h, hw = struct.unpack_from("<II", raw, table - vb + 24 * j)
            if not (0x834 <= h <= 0xBB7 and hw in (0x7D0, 0x3E8, 0x3E9)):
                raise SystemExit(f"ERROR: AES: seed entry {j} looks wrong (handle {h:#x}, hw key {hw:#x})")
        addrs["kpi_aes_seed_table"] = table
        print(f"[pectin:kext] AES: IOAESAccelerator vtable {nslots} slots, overrides "
              + ", ".join(f"{k}={v}" for k, v in slots.items())
              + f"; {seeds} special-key seeds @ {table:#x}")
    (build / "aes_kpi_addrs.ld").write_text("".join(f"{k} = {v:#x};\n" for k, v in addrs.items()))
    (build / "aes_kpi_slots.hpp").write_text(
        "#pragma once\n/* Auto-generated by kernel/interfaces/build.py (gen_aes_kpi) -- DO NOT EDIT */\n"
        "#include <stdint.h>\n\nnamespace pectin::kpi {\n"
        f"inline constexpr uint32_t kVtableSlotsIOAESAccelerator = {nslots}u;\n"
        + "".join(f"inline constexpr uint32_t {k} = {v}u;\n" for k, v in slots.items())
        + f"inline constexpr uint32_t kAesSeedCount = {seeds}u;\n"
        "/* Pectin's device UID key: the AES-256 key of patch_boot26's AppleVPKeyStore _hw_crypt. */\n"
        "inline constexpr uint8_t kAesUidKey[32] = {" + ", ".join(f"0x{b:02x}" for b in uid) + "};\n"
        "}  // namespace pectin::kpi\n")


def enc_bl(pc: int, target: int) -> int:
    delta = (target - pc) >> 2
    if not (-(1 << 25) <= delta < (1 << 25)):
        raise ValueError(f"BL target out of range: {pc:#x} -> {target:#x}")
    return 0x94000000 | (delta & 0x3ffffff)


def enc_b(pc: int, target: int) -> int:
    delta = (target - pc) >> 2
    if not (-(1 << 25) <= delta < (1 << 25)):
        raise ValueError(f"B target out of range: {pc:#x} -> {target:#x}")
    return 0x14000000 | (delta & 0x3ffffff)


def main() -> None:
    here = Path(__file__).resolve().parent
    ap = argparse.ArgumentParser()
    ap.add_argument("--kc-ref", type=Path,
                    default=Path(os.environ.get("PECTIN_KC_REF", "build/work/vma2_arm64.img")))
    ap.add_argument("--kc-in", type=Path,
                    default=Path(os.environ.get("PECTIN_KC_IN", "build/work/vma2_arm64_e.img")))
    ap.add_argument("--kc-out", type=Path,
                    default=Path(os.environ.get("PECTIN_KC_IN", "build/work/vma2_arm64_e.img")))
    ap.add_argument("--build-dir", type=Path,
                    default=Path(os.environ.get("PECTIN_BUILD_DIR", "build/pectin-kext")))
    ap.add_argument("--compile-only", action="store_true",
                    help="Compile and link ELF without modifying kernelcache")
    ap.add_argument("--synthetic-kpi", action="store_true",
                    help="Use synthetic KPI stubs for CI/host -Werror compile checks without Apple kernelcache")
    args = ap.parse_args()
    native_wifi = os.environ.get("PECTIN_WIFI_NATIVE_RUNTIME") == "1"
    if native_wifi and args.synthetic_kpi:
        raise SystemExit("ERROR: native Wi-Fi requires the verified 26B131 kernelcache")

    if args.synthetic_kpi and not args.compile_only:
        raise SystemExit(
            'ERROR: --synthetic-kpi is restricted to --compile-only verification '
            'and cannot patch or emit deployable hardware images.'
        )

    missing_tools = [t for t in ('clang++', 'ld.lld', 'llvm-objcopy', 'llvm-nm') if shutil.which(t) is None]
    if missing_tools:
        raise SystemExit(
            f'ERROR: missing required toolchain binaries in PATH: {", ".join(missing_tools)}'
        )

    build = args.build_dir
    build.mkdir(parents=True, exist_ok=True)

    # 1. Auto-generate KPI linker script and vtable slot header
    kpi_cmd = ["python3", str(here / "bindings.py"), "--out-dir", str(build)]
    kpi_cmd += ["--synthetic"] if args.synthetic_kpi else ["--kc", str(args.kc_ref)]
    subprocess.run(kpi_cmd, check=True)
    nv_syms = resolve_nvstore_symbols(args.kc_ref, args.synthetic_kpi)
    (build / "nvstore_kpi_addrs.ld").write_text(
        "".join(f"{kpi} = {nv_syms[kc]:#x};\n" for kpi, kc in NVSTORE_DATA)
        # Only reached from the kernelcache redirects: keep them alive under --gc-sections.
        + "".join(f"EXTERN({fn})\n" for _, fn in NVSTORE_REDIRECTS)
    )

    gen_aes_kpi(here, build, args.kc_ref, args.synthetic_kpi)
    _load_module(here, "gen_pwrbtn_kpi").generate(here, build, args.kc_ref, args.synthetic_kpi)
    if native_wifi:
        subprocess.run(["python3", str(here / "gen_wifi_native_boot.py"),
                        "--kc", str(args.kc_ref), "--out-dir", str(build),
                        "--wcl-verifier", str(here.parents[1] / "tests/wifi/verify_wifi_native_wcl.py")], check=True)

    # 2. Compile C++20 and the C11 units of the HEVC driver with strict warnings
    objs: list[Path] = []
    root = here.parents[1]
    source_dirs = [here.parent / "runtime", root / "platform/bcm2712",
                   *sorted(d for d in (root / "drivers").rglob("*") if d.is_dir())]
    units = {}
    for directory in source_dirs:
        for unit in directory.iterdir():
            if unit.suffix in (".cpp", ".c"):
                if unit.name in units:
                    raise ValueError(f"Duplicate compilation unit {unit.name}")
                units[unit.name] = unit
    diagnostics = os.environ.get("PECTIN_EL2_DIAGNOSTICS", "0")
    if diagnostics not in ("0", "1"):
        raise ValueError("PECTIN_EL2_DIAGNOSTICS must be 0 or 1")
    cflags = [
        "clang++",
        f"-DPECTIN_EL2_DIAGNOSTICS={diagnostics}",
        "--target=aarch64-none-elf",
        "-std=c++20",
        "-ffreestanding", "-nostdinc++",
        "-nostdlib",
        "-O2", "-fno-unroll-loops",
        "-ffunction-sections", "-fdata-sections",
        "-mcpu=cortex-a76",
        "-mgeneral-regs-only",
        # boot-speed-2: developer build (PECTIN_VERBOSE_UART=1)
        # compiles in the chatty diagnostics (freeze-probe heartbeat, per-frame ETH lines).
        f"-DPECTIN_VERBOSE_UART={1 if os.environ.get('PECTIN_VERBOSE_UART', '0') == '1' else 0}",
        f"-DPECTIN_WIFI_NATIVE_RUNTIME={int(native_wifi)}",
        # x18 is the Darwin platform register: XNU does not preserve it across
        # exceptions, so kext code must never use it (boot 11 panicked with
        # x18 = 0 inside xhci_bulk_xfer once IRQs could arrive mid-function).
        "-ffixed-x18",
        "-fno-pic",
        "-fno-pie",
        "-fno-exceptions",
        "-fno-rtti",
        "-fno-stack-protector",
        "-fno-threadsafe-statics",
        "-fno-use-cxa-atexit",
        "-fno-builtin",
        "-Wall",
        "-Wextra",
        "-Werror",
        f"-I{here}", *[f"-I{d}" for d in source_dirs],
        f"-I{build}",
    ]
    # Fit the drivers in the fixed image budget. Header and discovery code
    # use -Oz, the V3D queue and service use -Os, and block I/O keeps -O2.
    compact = {
        "header.cpp", "rp1.cpp", "registry.cpp", "rp1_msi.cpp", "pl011.cpp", "boot_device.cpp", "cam_rp1_csi.cpp", "cam_uvc_bridge.cpp",
        "vc_mailbox.cpp", "sysinfo_pi5.cpp", "bluetooth_cyw43455.cpp",
        "hdmi_audio_bcm2712.cpp", "hdmi_audio_iokit.cpp", "atom_bios.cpp",
        # Cold paths (boot, mode set, sensors, keystore) also use -Oz so the
        # AtomBIOS interpreter fits in the RX budget.
        "pcie1_devices.cpp", "polaris_accel.cpp", "nvstore_ean.cpp", "smc_pi5.cpp", "hdmi_kms_bcm2712.cpp", "fan_rp1.cpp",
        "rtc_bcm2712.cpp",
    }
    size_opt_sources = {
        "v3d_service.cpp", "v3d71_hw.cpp",
        "cyw43455_firmware.cpp", "cyw43455_link.cpp", "wifi_native_registry.cpp",
        "wifi_native_join_worker.cpp", "wifi_native_wpa2.cpp",
        "hevc_engine.cpp", "hevc_service.cpp", "hevc_check.c", "hevc_regs.c", "hevc_layout.c",
    }
    active_sources = [s for s in SOURCES if not (native_wifi and s == "cyw43455_debug.cpp")]
    for src_name in (*active_sources, *(NATIVE_WIFI_SOURCES if native_wifi else ())):
        obj = build / (Path(src_name).stem + ".o")
        opt = ["-Oz"] if src_name in compact else ["-Os"] if src_name in size_opt_sources else []
        unit_flags = cflags
        if src_name.endswith(".c"):
            cpp_only = {"-std=c++20", "-nostdinc++", "-fno-exceptions", "-fno-rtti",
                        "-fno-threadsafe-statics", "-fno-use-cxa-atexit"}
            unit_flags = [f for f in cflags if f not in cpp_only] + ["-x", "c", "-std=c11"]
        subprocess.run([*unit_flags, *opt, "-c", str(units[src_name]), "-o", str(obj)], check=True)
        objs.append(obj)

    # 3. Link into exact RX (FairPlayIOKit __TEXT_EXEC) and RW (FairPlayIOKit __DATA) addresses
    ld_path = build / "pi5_kext.ld"
    native_link = "".join(
        f'INCLUDE "{build / f"wifi_native_{name}_addrs.ld"}"\n' for name in ("boot", "wcl")
    ) if native_wifi else ""
    ld_path.write_text(f"""
INCLUDE "{build / 'vma2_kpi_addrs.ld'}"
INCLUDE "{build / 'nvstore_kpi_addrs.ld'}"
INCLUDE "{build / 'aes_kpi_addrs.ld'}"
INCLUDE "{build / 'pwrbtn_kpi_addrs.ld'}"
{native_link}
ENTRY(pectin_find_bsd_root)
SECTIONS {{
  . = {KEXT_RO_VA:#x};
  .rodata : ALIGN(16) {{
    *(.rodata*)
  }}
  _ro_end = .;

  . = {KEXT_RX_VA:#x};
  .text : ALIGN(16) {{
    *(.text.startup*)
    *(.text*)
  }}
  _rx_end = .;

  . = {KEXT_RW_VA:#x};
  .data : ALIGN(16) {{
    *(.data*)
  }}
  .bss : ALIGN(16) {{
    *(.bss*)
    *(COMMON)
  }}
  _rw_end = .;

  /DISCARD/ : {{ *(.comment) *(.note*) *(.eh_frame*) *(.ARM*) }}
}}
""")

    elf_name = "pi5_kext_SYNTHETIC_DO_NOT_DEPLOY.elf" if args.synthetic_kpi else "pi5_kext.elf"
    elf_path = build / elf_name
    subprocess.run(
        ["ld.lld", "-T", str(ld_path), "--gc-sections", "-z", "max-page-size=16384",
         "-u", "pectin_hv_vmm_present_hook",
         *[str(o) for o in objs], "-o", str(elf_path)],
        check=True,
    )

    # 4. Extract RO, RX and RW payloads and verify symbol & size invariants
    ro_bin = build / ("pi5_kext_ro.synthetic.tmp" if args.synthetic_kpi else "pi5_kext_ro.bin")
    rx_bin = build / ("pi5_kext_rx.synthetic.tmp" if args.synthetic_kpi else "pi5_kext_rx.bin")
    rw_bin = build / ("pi5_kext_rw.synthetic.tmp" if args.synthetic_kpi else "pi5_kext_rw.bin")
    subprocess.run(
        ["llvm-objcopy", "-O", "binary", "-j", ".rodata", str(elf_path), str(ro_bin)],
        check=True,
    )
    subprocess.run(
        ["llvm-objcopy", "-O", "binary", "-j", ".text", str(elf_path), str(rx_bin)],
        check=True,
    )
    subprocess.run(
        ["llvm-objcopy", "-O", "binary", "-j", ".data", str(elf_path), str(rw_bin)],
        check=True,
    )

    nm_out = subprocess.check_output(["llvm-nm", str(elf_path)], text=True)
    syms: dict[str, int] = {}
    for line in nm_out.splitlines():
        parts = line.split()
        if len(parts) >= 3:
            try:
                syms[parts[2]] = int(parts[0], 16)
            except ValueError:
                pass

    ro_bytes = ro_bin.read_bytes()
    rx_bytes = rx_bin.read_bytes()
    rw_bytes = rw_bin.read_bytes()
    if args.synthetic_kpi:
        ro_bin.unlink(missing_ok=True)
        rx_bin.unlink(missing_ok=True)
        rw_bin.unlink(missing_ok=True)
    ro_span = syms["_ro_end"] - KEXT_RO_VA
    rx_span = syms["_rx_end"] - KEXT_RX_VA
    rw_span = syms["_rw_end"] - KEXT_RW_VA
    entry_va = syms["pectin_find_bsd_root"]
    vmm_hook_va = syms["pectin_hv_vmm_present_hook"]

    assert len(ro_bytes) <= KEXT_RO_MAX and ro_span <= KEXT_RO_MAX, (
        f"RO overflow: {ro_span:#x} > {KEXT_RO_MAX:#x}"
    )
    assert 0 < len(rx_bytes) <= KEXT_RX_MAX and rx_span <= KEXT_RX_MAX, (
        f"RX overflow: {rx_span:#x} > {KEXT_RX_MAX:#x}"
    )
    assert rw_span <= KEXT_RW_MAX, f"RW overflow: {rw_span:#x} > {KEXT_RW_MAX:#x}"

    print(
        f"[pectin:kext] Built clean C++20 suite: RX={len(rx_bytes)}B @ {KEXT_RX_VA:#x} | "
        f"RO={len(ro_bytes)}B @ {KEXT_RO_VA:#x} | "
        f"RW(data+bss)={rw_span}B ({len(rw_bytes)}B init) @ {KEXT_RW_VA:#x} | "
        f"entry={entry_va:#x}"
    )
    if args.compile_only:
        return

    # 5. Inject RO+RX payloads, zero+write RW payload, and patch bsd_init BL -> entry
    kc = bytearray(args.kc_in.read_bytes())

    ro_off = KEXT_RO_VA - VIRT_BASE
    if ro_bytes:
        kc[ro_off : ro_off + len(ro_bytes)] = ro_bytes

    rx_off = KEXT_RX_VA - VIRT_BASE
    kc[rx_off : rx_off + len(rx_bytes)] = rx_bytes

    rw_off = KEXT_RW_VA - VIRT_BASE
    kc[rw_off : rw_off + rw_span] = b"\x00" * rw_span
    if rw_bytes:
        kc[rw_off : rw_off + len(rw_bytes)] = rw_bytes

    # Persistent xART/EAN store: AppleNVMeEAN::ean* and AppleVirtualPlatformXART::initialize_key
    # -> nvstore_ean.cpp. patch_boot26 must no longer `ret` initialize_key (persistent-keystore.patch).
    for kc_name, kext_fn in NVSTORE_REDIRECTS:
        fn_va = nv_syms[kc_name]
        target = syms[kext_fn]
        off = fn_va - VIRT_BASE
        insn0, insn1 = struct.unpack_from("<II", kc, off)
        new_b = nv_enc_b(fn_va + 4, target)
        already = False  # a `b` into the kext region from an earlier injection is fine to replace
        if (insn1 & 0xfc000000) == 0x14000000:
            imm26 = insn1 & 0x3ffffff
            if imm26 & (1 << 25):
                imm26 -= (1 << 26)
            already = KEXT_RX_VA <= fn_va + 4 + (imm26 << 2) < KEXT_RX_VA + KEXT_RX_MAX
        if insn0 != BTI_C or (insn1 != PACIBSP and not already):
            raise RuntimeError(f"Unexpected prologue at {kc_name} {fn_va:#x}: {insn0:#010x} {insn1:#010x}")
        struct.pack_into("<I", kc, off + 4, new_b)
        print(f"[pectin:kext] nvstore redirect {kc_name} @ {fn_va + 4:#x} -> {kext_fn} {target:#x}")

    hook_off = HOOK_BL_VA - VIRT_BASE
    cur_insn = struct.unpack_from("<I", kc, hook_off)[0]
    new_insn = enc_bl(HOOK_BL_VA, entry_va)
    cur_is_kext_bl = False
    if (cur_insn & 0xfc000000) == 0x94000000:
        imm26 = cur_insn & 0x3ffffff
        if imm26 & (1 << 25):
            imm26 -= (1 << 26)
        cur_target = HOOK_BL_VA + (imm26 << 2)
        cur_is_kext_bl = (KEXT_RX_VA <= cur_target < KEXT_RX_VA + KEXT_RX_MAX)
    if cur_insn not in (HOOK_EXPECTED_INSN, new_insn) and not cur_is_kext_bl:
        raise RuntimeError(f"Unexpected instruction at {HOOK_BL_VA:#x}: {cur_insn:#010x}")
    struct.pack_into("<I", kc, hook_off, new_insn)

    vmm_off = VMM_HOOK_VA - VIRT_BASE
    cur_vmm = struct.unpack_from("<I", kc, vmm_off)[0]
    new_vmm = enc_b(VMM_HOOK_VA, vmm_hook_va)
    cur_is_kext_b = False
    if (cur_vmm & 0xfc000000) == 0x14000000:
        imm26 = cur_vmm & 0x3ffffff
        if imm26 & (1 << 25):
            imm26 -= (1 << 26)
        cur_target = VMM_HOOK_VA + (imm26 << 2)
        cur_is_kext_b = (KEXT_RX_VA <= cur_target < KEXT_RX_VA + KEXT_RX_MAX)
    if cur_vmm not in (VMM_HOOK_EXPECTED_INSN, new_vmm) and not cur_is_kext_b:
        raise RuntimeError(f"Unexpected instruction at {VMM_HOOK_VA:#x}: {cur_vmm:#010x}")
    struct.pack_into("<I", kc, vmm_off, new_vmm)

    args.kc_out.write_bytes(kc)
    print(
        f"[pectin:kext] Injected into {args.kc_out} | hook {HOOK_BL_VA:#x} -> {entry_va:#x} | "
        f"vmm_hook {VMM_HOOK_VA:#x} -> {vmm_hook_va:#x}"
    )


if __name__ == "__main__":
    main()

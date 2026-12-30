"""Assemble the 26B131 runtime, device tree and firmware for Pi 5 and CM5."""
import argparse, os, struct, subprocess, sys, tempfile
import hashlib
import re
import zlib
from pathlib import Path

if os.environ.get("PECTIN_PROBES_DIR"): sys.path.insert(0, os.environ["PECTIN_PROBES_DIR"])
sys.path.insert(0, str(Path(__file__).resolve().parent))
from image import BootArguments, ImageLayout, align64, keep_panic_log
from appledt import DeviceTree, Property
from heat_sensor import add_heat_sensor
from usb_bridge import add_usb_bridge
from nvram import NVRAMBootSpec, empty_bank, empty_banks

SRC = Path(__file__).resolve().parent / "shim"
WORK  = Path(os.environ.get("PECTIN_WORK_DIR", "build/work"))
DT_IN = Path(os.environ.get("PECTIN_DOWNLOADS_DIR", "build/downloads/macos27-27.2.1-26B131")) / "DeviceTree.vma2macosap.bin"
KC_IMG = WORK / "vma2_arm64_e.img"
TC_IMG = WORK / "ramdisk.trustcache.ext"
RD_IMG = WORK / "ramdisk_gpt.raw"

STAGE_ADDR      = 0x00080000
MBOX_BUF_PA     = 0x06000000
INITRD_STAGE_PA = 0x08000000  # Firmware load address for restore.raw
RP1_UART0_PA    = 0x1c00030000
BCM_UART10_PA   = 0x107d001000
VC_MBOX_PA      = 0x107c013880

EL2_PA    = 0x40080000
EL2_BYTES = 64 * 1024
PANIC_LOG_PA = 0x42D00000  # copy of the last panic log
WIFI_FW_PA = 0x42E00000
BT_HCD_PA = 0x42EF0000
RADIO_FW_LIMIT = 0x42F00000
PHYS_BASE = 0x42F04000
PANIC_SIZE = 0x100000         # 1 MiB panic region (/pram) at the top of DRAM, below the framebuffer
VIRT_BASE = 0xfffffe0006F04000
MEM_SIZE  = 0xBC000000        # ~2.93 GiB (safe on both 4 GB & 8 GB Pi 5; expandable to 7 GiB)
TC_PA     = 0x42F04000
KC_PA     = 0x43004000
DT_PA     = 0x48200000
BA_PA     = 0x48280000
RD_PA     = 0x48400000

def load_wifi_firmware(directory: Path, require_rpt4: bool) -> tuple[bytes, bytes]:
    # Keep the three original files distinct. The driver validates the handoff before
    # parsing NVRAM or uploading anything to the radio.
    names = ("brcmfmac43455-sdio.bin", "brcmfmac43455-sdio.txt", "brcmfmac43455-sdio.clm_blob")
    rpt4_sha256 = (
        "d608f866582519c0a28d86db43040f4f1b98dd1d153e72e9752586546b4a36c3",
        "ca709be81a78bdb6932936374f39943acbd7af07fae6151011127599a3ce9e3d",
        "9823842cae9fb9a5dd1e5fb31f595516ec7deee341354bef30bb3026eee29cc1",
    )
    capacity = BT_HCD_PA - WIFI_FW_PA
    files = []
    remaining = capacity
    for name, digest in zip(names, rpt4_sha256):
        path = directory / name
        with path.open("rb") as source:
            contents = source.read(remaining + 1)
        if not contents or len(contents) > remaining:
            raise SystemExit(f"Empty or oversized Wi-Fi firmware file: {path}")
        if require_rpt4 and hashlib.sha256(contents).hexdigest() != digest:
            raise SystemExit(f"pi5_wifi_fw=1 requires the pinned Pi 5 firmware set: {path}")
        files.append(contents)
        remaining -= len(contents)
    payload = b"".join(files)
    checksum = zlib.crc32(payload)
    descriptor = struct.pack("<QQIIII", WIFI_FW_PA, len(payload), *map(len, files), checksum)
    return payload, descriptor

def load_bluetooth_hcd() -> tuple[bytes, bytes]:
    firmware = Path(os.environ["PECTIN_INPUTS"]) / "firmware"
    if os.environ.get("PECTIN_SETUP") == "1":
        source = firmware / "BCM4345C0.hcd"
        payload = source.read_bytes()
    else:
        source = firmware / "bcm4345c0_fw.hpp"
        match = re.search(r"kBcm4345C0Hcd\[63806\]\s*= \{([^}]+)\};", source.read_text())
        payload = bytes(int(value, 16) for value in re.findall(r"0x([0-9a-f]{2})u", match[1])) if match else b""
    if (len(payload) != 63806 or align64(len(payload)) > RADIO_FW_LIMIT - BT_HCD_PA or
            hashlib.sha256(payload).hexdigest() != "51c45e77ddad91a19e96dc8fb75295b2087c279940df2634b23baf71b6dea42c"):
        raise SystemExit(f"Unexpected Bluetooth HCD bytes in {source}")
    return payload, struct.pack("<QQII", BT_HCD_PA, len(payload), zlib.crc32(payload), 0)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=WORK / "kernel_2712_macos27.img")
    ap.add_argument("--with-ramdisk", action="store_true", help=f"Stage the restore RAM disk via initramfs at {INITRD_STAGE_PA:#x}")
    ap.add_argument("--cpus", type=int, default=4)
    ap.add_argument("--keep-rtc", action="store_true", default=True, help="Keep pl031-rtc mapped to BCM2712 SYS_TIMER (required by bsd_init)")
    ap.add_argument("--mem-gb", type=int, default=3, choices=[3, 7, 15], help="Fallback managed RAM if dynamic OTP detection is disabled/unavailable: 3 (4 GB), 7 (8 GB), or 15 (16 GB)")
    ap.add_argument("--dynamic-ram", action=argparse.BooleanOptionalAction, default=True, help="Auto-detect 2/4/8/16 GB installed DRAM from OTP board revision in Stage-1 so one kernel image boots all Pi 5 / CM5 RAM sizes")
    ap.add_argument("--wifi-firmware-dir", type=Path, help="Pack the CYW43455 bin, txt and clm_blob in reserved boot data")
    ap.add_argument("--trustcache", type=Path, default=None, help="Single raw or IM4P TrustCache file (default: WORK/ramdisk.trustcache.ext)")
    ap.add_argument("--trustcaches", default="", help="Comma-separated list of raw/IM4P TrustCache files to combine into a multi-module External TrustCache")
    ap.add_argument("--extra-bins", default="", help="Comma-separated list of ad-hoc signed Mach-O binaries whose CDHashes are injected into TrustCache v2 Module 0")
    ap.add_argument("--extra-cdhashes", default="", help="Comma-separated list of raw 40-hex-char SHA-256 CDHashes to inject into TrustCache v2 Module 0")
    ap.add_argument("--extra-args", default="pectin_pi5=1", help="Extra XNU boot-args (default: pectin_pi5=1)")
    ap.add_argument("--sip-config", default="", help="SIP (csr) flags for /chosen/asmb lp-sip0, e.g. 0x6f = csrutil disable; empty = SIP fully on")
    ap.add_argument("--product-name", default="Raspberry Pi 5", help="Board name before hardware discovery. Empty keeps the supplied name.")
    ap.add_argument("--soc-name", default="Broadcom BCM2712", help="Chip name shown in About This Mac / System Information (/product product-soc-name -> machdep.cpu.brand_string); empty = omit")
    ap.add_argument("--splash", type=str, default=str(SRC.parents[1] / "platform/bcm2712/pectin.rle"), help="Path to Stage-1 RLE boot splash logo (empty to disable)")
    ap.add_argument("--pi5-identity", action=argparse.BooleanOptionalAction, default=True, help="Query Pi 5 OTP board serial/rev via VideoCore Mailbox in Stage-1 and patch unique serial-number, mlb-serial-number, unique-chip-id, die-id, chip-id, and board-id into DeviceTree in RAM")
    ap.add_argument("--boot-uuid", default="",
                    help="Opt-in: /chosen boot-uuid (what iBoot sets on a real Mac) = APFS volume group UUID "
                         "of the boot volume; XNU serves it as kern.bootuuid. Empty = not set.")
    args = ap.parse_args()
    if args.boot_uuid:
        import uuid as _uuid
        try:
            args.boot_uuid = str(_uuid.UUID(args.boot_uuid)).upper()
        except ValueError:
            raise SystemExit(f"--boot-uuid {args.boot_uuid!r} is not a UUID")

    mem_size = {3: MEM_SIZE, 7: 0x1BC000000, 15: 0x3BC000000}[args.mem_gb]
    # The framebuffer when no monitor answers. Only an add-on GPU shows it: macOS uses a virtual display.
    fb_width, fb_height, fb_stride, fb_reserve = 1920, 1080, 7680, 8 * 1024 * 1024
    assert fb_stride * fb_height <= fb_reserve
    fb_fallback_pa = PHYS_BASE + mem_size - fb_reserve
    managed_mem = mem_size - fb_reserve
    # Panic region (/pram), laid out the way iBoot does it on a Mac: inside DRAM as XNU sees it
    # (/chosen dram-base..dram-base+dram-size) but outside the kernel-managed range (boot_args
    # memSize, /memory reg). Both conditions matter. pmap_map_bd_with_options()/wimg_to_pte()
    # map VM_WIMG_WCOMB as Normal non-cacheable only when is_dram_addr(pa); outside DRAM they
    # use Device-GRE. check_for_panic_log() bzero()s the region early in PE_create_console(),
    # and DC ZVA on Device memory takes an alignment fault before the console exists (the
    # early boot hang, where the region sat below dram-base). Inside the managed range it would be
    # handed to the VM as free pages. Carve it from the top of the managed range; the
    # framebuffer above it stays outside dram-size, as before. dram-size must equal boot_args
    # memSizeActual (checked by arm_init), so memSizeActual covers the region as well.
    panic_pa = PHYS_BASE + managed_mem - PANIC_SIZE
    managed_mem -= PANIC_SIZE
    dram_size = managed_mem + PANIC_SIZE
    assert panic_pa % 0x4000 == 0 and panic_pa + PANIC_SIZE == fb_fallback_pa
    # The incoming firmware FDT and the splash are below EL2_PA. XNU manages
    # memory from PHYS_BASE. Keep the panic log and the two radio extents strictly disjoint.
    if not (EL2_PA + EL2_BYTES <= PANIC_LOG_PA < PANIC_LOG_PA + PANIC_SIZE <= WIFI_FW_PA < BT_HCD_PA
            < RADIO_FW_LIMIT <= PHYS_BASE <= panic_pa < fb_fallback_pa and RADIO_FW_LIMIT <= DT_PA):
        raise SystemExit("Radio firmware reservation intersects the boot memory layout")
    hcd_payload, hcd_descriptor = load_bluetooth_hcd()
    print(f"[pectin:pack] Bluetooth HCD: PA={BT_HCD_PA:#x}, bytes={len(hcd_payload)}, "
          f"CRC32={zlib.crc32(hcd_payload):08x}")
    wifi_payload, wifi_descriptor = b"", b""
    radio_args = (args.extra_args or "").split()
    wifi_radio = "pi5_wifi_fw=1" in radio_args
    wifi_scan = "pi5_wifi_scan=1" in radio_args
    wifi_irq = "pi5_wifi_irq=1" in radio_args
    if wifi_irq and not wifi_scan:
        raise SystemExit("pi5_wifi_irq=1 requires pi5_wifi_scan=1")
    if wifi_scan and not wifi_radio:
        raise SystemExit("pi5_wifi_scan=1 requires pi5_wifi_fw=1")
    if wifi_radio and (args.wifi_firmware_dir is None or "pi5_wifi=1" not in radio_args):
        raise SystemExit("pi5_wifi_fw=1 requires pi5_wifi=1 and --wifi-firmware-dir")
    if args.wifi_firmware_dir is not None:
        wifi_payload, wifi_descriptor = load_wifi_firmware(args.wifi_firmware_dir, wifi_radio)
        print(f"[pectin:pack] Wi-Fi firmware: PA={WIFI_FW_PA:#x}, bytes={len(wifi_payload)}, "
              f"CRC32={zlib.crc32(wifi_payload):08x}, reserved_end={BT_HCD_PA:#x}")

    # 1. Compile vma2_el2_pi5.bin with -DTARGET_PI5 (RP1 UART0 @ 0x1c00030000 + Aff1 PSCI)
    # PECTIN_EL2_SRC_DIR: build the EL2 stub from another directory (local diagnostic copy).
    el2_src = Path(os.environ.get("PECTIN_EL2_SRC_DIR", str(SRC)))
    ld_script = el2_src / "resident.ld"
    subprocess.run([
        "aarch64-elf-gcc", "-ffreestanding", "-nostdlib", "-Os", "-Wall", "-Wextra", "-Werror", "-mcpu=cortex-a76",
        "-DTARGET_PI5", "-Wl,-T," + str(ld_script),
        f"-Wl,--defsym=resident_base={EL2_PA},--defsym=resident_bytes={EL2_BYTES}",
        str(el2_src / "cpu.S"), str(el2_src / "el2.c"),
        "-o", str(WORK / "vma2_el2_pi5.elf")
    ], check=True)
    subprocess.run([
        "aarch64-elf-objcopy", "-O", "binary",
        str(WORK / "vma2_el2_pi5.elf"), str(WORK / "vma2_el2_pi5.bin")
    ], check=True)
    el2_blob = (WORK / "vma2_el2_pi5.bin").read_bytes()
    print(f"[pectin:pack] Built vma2_el2_pi5.bin: {len(el2_blob)} bytes")

    # 2. Patch Apple DeviceTree.vma2macosap.bin for REAL Raspberry Pi 5 (BCM2712)
    dt = DeviceTree(DT_IN.read_bytes())
    dt.resolve_placeholders()

    def _unwrap_tc(raw_tc: bytes) -> bytes:
        if len(raw_tc) >= 4 and struct.unpack_from("<I", raw_tc, 0)[0] in (1, 2):
            return raw_tc
        if raw_tc[:1] == b"\x30":
            def _tlv(b, o):
                t = b[o]; o += 1; length = b[o]; o += 1
                if length & 0x80:
                    nb = length & 0x7f; length = int.from_bytes(b[o:o+nb], "big"); o += nb
                return t, o, o + length
            _, pos, end = _tlv(raw_tc, 0)
            elems = []
            while pos < end:
                t, vs, ve = _tlv(raw_tc, pos); elems.append((t, raw_tc[vs:ve])); pos = ve
            assert len(elems) >= 4 and elems[0][1] == b"IM4P" and elems[3][0] == 0x04
            return elems[3][1]
        return raw_tc

    def _macho_cdhashes(bin_path: Path) -> list:
        b = bin_path.read_bytes()
        magic = struct.unpack_from("<I", b, 0)[0]
        slices = []
        if magic in (0xBEBAFECA, 0xCAFEBABE):  # FAT_MAGIC (big-endian on disk)
            nfat = struct.unpack_from(">I", b, 4)[0]
            for i in range(nfat):
                _cpu, _sub, soff, ssz, _al = struct.unpack_from(">IIIII", b, 8 + i * 20)
                slices.append(b[soff : soff + ssz])
        elif magic == 0xFEEDFACF:
            slices.append(b)
        else:
            raise AssertionError(f"Not 64-bit LE or Fat Mach-O: {bin_path} (magic={magic:#x})")

        hashes = []
        for sb in slices:
            assert struct.unpack_from("<I", sb, 0)[0] == 0xFEEDFACF, f"Slice not 64-bit LE Mach-O: {bin_path}"
            ncmds = struct.unpack_from("<I", sb, 16)[0]
            off = 32
            cs_off = cs_sz = 0
            for _ in range(ncmds):
                cmd, cmdsz = struct.unpack_from("<II", sb, off)
                if cmd == 0x1D:  # LC_CODE_SIGNATURE
                    cs_off, cs_sz = struct.unpack_from("<II", sb, off + 8)
                    break
                off += cmdsz
            assert cs_off and cs_sz, f"No LC_CODE_SIGNATURE in {bin_path}"
            sb_magic, sb_len, sb_cnt = struct.unpack_from(">III", sb, cs_off)
            assert sb_magic == 0xFADE0CC0, f"Not CSMAGIC_EMBEDDED_SIGNATURE in {bin_path}"
            found = False
            for i in range(sb_cnt):
                btype, boff = struct.unpack_from(">II", sb, cs_off + 12 + i * 8)
                cd_pos = cs_off + boff
                cd_magic, cd_len = struct.unpack_from(">II", sb, cd_pos)
                if cd_magic == 0xFADE0C02:  # CSMAGIC_CODEDIRECTORY
                    hashes.append(hashlib.sha256(sb[cd_pos : cd_pos + cd_len]).digest()[:20])
                    found = True
                    break
            if not found:
                raise RuntimeError(f"No CodeDirectory found in {bin_path}")
        return hashes

    if args.trustcaches:
        mods = [_unwrap_tc(Path(p.strip()).read_bytes()) for p in args.trustcaches.split(",") if p.strip()]
        # Merge all TrustCache v2 entry tables into ONE sorted Module 0 so XNU loads 100%
        # of entries (XNU skips external module indices >= 2 as engineering trustcaches).
        if all(len(m) >= 24 and struct.unpack_from("<I", m, 0)[0] == 2 for m in mods):
            by_hash = {}
            base_uuid = mods[0][4:20]
            for m in mods:
                cnt = struct.unpack_from("<I", m, 20)[0]
                assert len(m) == 24 + cnt * 24, f"Unexpected TCv2 size {len(m)} for {cnt} entries"
                for i in range(cnt):
                    ent = m[24 + i * 24 : 24 + (i + 1) * 24]
                    cdhash = ent[:20]
                    if cdhash not in by_hash:
                        # Clear constraint_category (byte 22) so unsealed Macintosh HD binaries
                        # never hit AMFI Launch Constraint Violations while keeping platform trust.
                        by_hash[cdhash] = ent[:22] + b"\x00\x00"
            if args.extra_bins:
                for bp in [Path(x.strip()) for x in args.extra_bins.split(",") if x.strip()]:
                    for cdh in _macho_cdhashes(bp):
                        # TrustCache v2 entry: 20B cdhash + hash_type(2=SHA256) + flags(0) + constraint(0) + pad(0)
                        by_hash[cdh] = cdh + bytes([2, 0, 0, 0])
                        print(f"[pectin:pack] Added TrustCache CDHash for {bp.name}: {cdh.hex()}")
            if args.extra_cdhashes:
                for hx in [x.strip() for x in args.extra_cdhashes.split(",") if x.strip()]:
                    cdh = bytes.fromhex(hx)
                    assert len(cdh) == 20, f"Invalid 20-byte CDHash hex: {hx}"
                    by_hash[cdh] = cdh + bytes([2, 0, 0, 0])
                    print(f"[pectin:pack] Added raw TrustCache CDHash: {cdh.hex()}")
            # Spare entries that an add-on's installer swaps for its own hashes (addon_slot.h).
            for i in range(32):
                cdh = b"ADDON SPARE HASH" + struct.pack(">I", i)
                by_hash[cdh] = cdh + bytes([2, 0, 0, 0])
            sorted_entries = [by_hash[k] for k in sorted(by_hash.keys())]
            merged = struct.pack("<I", 2) + base_uuid + struct.pack("<I", len(sorted_entries)) + b"".join(sorted_entries)
            tc_blob = struct.pack("<II", 1, 8) + merged
            print(f"[pectin:pack] Merged {len(mods)} TrustCache v2 files -> 1 module ({len(sorted_entries):,} entries, {len(tc_blob):,} B)")
        else:
            hdr_sz = 4 + 4 * len(mods)
            offs = []
            body = bytearray()
            for m in mods:
                while (hdr_sz + len(body)) % 16 != 0:
                    body.append(0)
                offs.append(hdr_sz + len(body))
                body.extend(m)
            tc_blob = struct.pack(f"<I{len(mods)}I", len(mods), *offs) + bytes(body)
            print(f"[pectin:pack] Packed {len(mods)} TrustCache modules ({len(tc_blob):,} B)")
    elif args.trustcache is not None:
        raw_tc = _unwrap_tc(args.trustcache.read_bytes())
        tc_blob = struct.pack("<II", 1, 8) + raw_tc if (len(raw_tc) >= 4 and struct.unpack_from("<I", raw_tc, 0)[0] in (1, 2)) else raw_tc
    else:
        tc_blob = TC_IMG.read_bytes()
    assert len(tc_blob) <= (KC_PA - TC_PA), f"TrustCache too large: {len(tc_blob)}"
    kc_blob = KC_IMG.read_bytes()
    rd_sz = RD_IMG.stat().st_size if args.with_ramdisk else 0
    top_kd = (((RD_PA + rd_sz) if rd_sz else (BA_PA + 0x10000)) + 0x3fffff) & ~0x3fffff

    PI5_FREQ = 54000000  # BCM2712 54 MHz ARM Generic Timer crystal!
    dt.set_u32("/device-tree", "clock-frequency", PI5_FREQ)
    dt.set("/device-tree", "platform-name", b"vma2macos\x00")
    dt.put_u64("/device-tree/chosen", "dram-base", PHYS_BASE)
    dt.put_u64("/device-tree/chosen", "dram-size", dram_size)
    # System Information > Memory reads /chosen "dram-type". Every BCM2712 Pi 5 ships LPDDR4X.
    dt.put("/device-tree/chosen", "dram-type", b"LPDDR4X\x00")
    dt.put("/device-tree/chosen", "random-seed", os.urandom(256))
    dt.put("/device-tree/chosen", "protected-data-access", bytes(4))
    dt.put("/device-tree/chosen", "sepfw-load-at-boot", bytes(4))
    # Machine timeouts: values are u64 picoseconds for MACHINE_TIMEOUT_UNIT_TIMEBASE timeouts like
    # debug-ack (converted with nanoseconds_to_absolutetime), -scale factors are u32. Apple's vma2
    # DT has /machine-timeouts/debug-ack-scale = 0, so debug_ack_timeout resolves to 0 and
    # DebuggerXCallEnter() falls back to 24,000,000 timebase ticks: 1 s on Apple's 24 MHz VM timer
    # but 0.44 s at the Pi's 54 MHz. Restore Apple's 1 s. The /chosen scale replaces the base 0
    # (it is not multiplied with it), so both properties are needed.
    dt.put("/device-tree/chosen/machine-timeouts", "debug-ack", struct.pack("<Q", 1_000_000_000_000))
    dt.put("/device-tree/chosen/machine-timeouts", "debug-ack-scale", struct.pack("<I", 1))
    print("[pectin:pack] DT: /chosen/machine-timeouts debug-ack=1 s (scale 1)")
    if args.sip_config:
        # XNU csr_bootstrap(): csr_config = /chosen/asmb "lp-sip0" (8-byte), like iBoot's LocalPolicy.
        # 0x6f = CSR_DISABLE_FLAGS (what `csrutil disable` sets). lp-sip1 (unauthenticated root) left off.
        sip = int(args.sip_config, 0)
        dt.put_u64("/device-tree/chosen/asmb", "lp-sip0", sip)
        print(f"[pectin:pack] SIP: lp-sip0=0x{sip:x}")
    # Keep the model and platform matching list from Apple's tree. Board
    # discovery refines the product name and description from the revision.
    if args.product_name:
        name = args.product_name.encode() + b"\x00"
        dt.put("/device-tree/product", "product-name", name)
        dt.put("/device-tree/product", "product-description", name)
        print(f"[pectin:pack] product-name={args.product_name!r}")
    if args.soc_name:
        dt.put("/device-tree/product", "product-soc-name", args.soc_name.encode() + b"\x00")
        print(f"[pectin:pack] product-soc-name={args.soc_name!r}")
    # The Pi has no Apple SEP. The normal OS still requires an iBoot container.
    dt.nodes.get("/device-tree/defaults", {}).pop("has-xart", None)
    dt.nodes.get("/device-tree/defaults", {}).pop("force-sep-nonce", None)
    # Apple's virtual machines cannot sleep. The EL2 shim suspends the Pi.
    dt.nodes.get("/device-tree/defaults", {}).pop("sleep-disabled", None)
    dt.nodes.get("/device-tree/filesystems-props", {}).pop("isc_size", None)
    # Stage 1 replaces the empty NVRAM with BOOT/nvram.bin (kernel/shim/nvram.cpp). macOS reads its variables from
    # nvram-proxy-data, and pectin's NVRAM controller starts from all banks.
    nv_spec = NVRAMBootSpec()
    dt.put("/device-tree/chosen", "nvram-proxy-data", empty_bank(nv_spec))
    dt.put("/device-tree/chosen", "pectin-nvram-banks", empty_banks(nv_spec))
    dt.put("/device-tree/chosen", "nvram-bank-size", struct.pack("<I", nv_spec.bank_size))
    dt.put("/device-tree/chosen", "nvram-bank-count", struct.pack("<I", nv_spec.bank_count))
    dt.put("/device-tree/chosen", "nvram-current-bank", struct.pack("<I", 0))
    dt.put("/device-tree/chosen", "nvram-total-size", struct.pack("<I", nv_spec.bank_size * nv_spec.bank_count))
    dt.set("/device-tree/memory", "reg", struct.pack("<QQ", PHYS_BASE, managed_mem))
    # XNU check_for_panic_log() maps /pram reg[0] (u64 PA) for /chosen embedded-panic-log-size
    # (u32) bytes and points gPanicBase/panic_info at it. Apple's vma2 template has /pram reg = 0
    # and no size, so both stay NULL, debug_buf_size is 0 and SavePanicInfo() faults writing the
    # header through panic_info (nested abort, no panic log).
    dt.set("/device-tree/pram", "reg", struct.pack("<QQ", panic_pa, PANIC_SIZE))
    dt.put("/device-tree/chosen", "embedded-panic-log-size", struct.pack("<I", PANIC_SIZE))
    print(f"[pectin:pack] DT: /pram reg={panic_pa:#x}+{PANIC_SIZE:#x} (top of DRAM, unmanaged), "
          f"/chosen embedded-panic-log-size={PANIC_SIZE:#x}, dram-size=memSizeActual={dram_size:#x}, memSize={managed_mem:#x}")
    dt.put("/device-tree/chosen/memory-map", "TrustCache", struct.pack("<QQ", TC_PA, len(tc_blob)))
    dt.put("/device-tree/chosen/memory-map", "Framebuffer", struct.pack("<QQ", fb_fallback_pa, fb_reserve))

    if rd_sz:
        dt.put("/device-tree/chosen", "boot-ramdmg-size", struct.pack("<Q", rd_sz))
        dt.put("/device-tree/chosen", "boot-ramdmg-extents", struct.pack("<QQ", RD_PA, rd_sz))
        dt.put("/device-tree/chosen", "apfs-preboot-uuid", b"D10C5F4D-49C2-499F-96A2-16C7463AC473\x00")

        # APFS and USB/NVMe may register in either order. Match Apple's
        # restore volume directly, before any installation disk is opened.
        dt.put("/device-tree/chosen", "root-matching",
               b"<dict><key>IOProviderClass</key><string>AppleAPFSVolume</string>"
               b"<key>IOPropertyMatch</key><dict><key>UUID</key>"
               b"<string>D10C5F4D-49C2-499F-96A2-16C7463AC473</string></dict></dict>\x00")

    # Four logical CPU IDs are exposed by the monitor, including any parked cores.
    for cpu in tuple(dt.children["/device-tree/cpus"]):
        name = cpu.rsplit("/", 1)[-1]
        if re.fullmatch(r"cpu[0-9]+", name) and int(name[3:]) >= 4:
            dt.detach(cpu)
    for index in range(4):
        cpu = f"/device-tree/cpus/cpu{index}"
        for prop, hz in (("timebase-frequency", PI5_FREQ), ("clock-frequency", 2400000000),
                         ("fixed-frequency", PI5_FREQ)):
            dt.set_u64(cpu, prop, hz)
        dt.set(cpu, "state", (b"waiting" if index else b"running") + bytes(1))

    bus = "/device-tree/arm-io"
    base = 1 << 36
    dt.set(bus, "ranges", struct.pack("<3Q", 0, base, base))
    devices = {
        "uart0": ((BCM_UART10_PA, 4096),),
        "gic": ((0x107fff9000, 4096), (0x107fffa000, 8192)),
    }
    dt.set(bus + "/gic", "compatible", b"ARM,gicv2" + bytes(1))
    if args.keep_rtc:
        devices["pl031-rtc"] = ((0x107c003000, 4096),)
    else:
        dt.detach(bus + "/pl031-rtc")
    for device, regions in devices.items():
        registers = b"".join(struct.pack("<QQ", pa - base, size) for pa, size in regions)
        dt.set(f"{bus}/{device}", "reg", registers)
    # Detach Apple Virtualization devices absent on Pi 5. In particular,
    # iosurface-mapper (reg 0x20210000 -> PA 0x10_2021_0000) writes into
    # unowned BCM2712 SoC address space during boot and silences GIC-400 nIRQ
    # across all four cores.
    for device in ("pcie", "aes", "avp-ctrr", "avp-rtc", "avp-sealed-registers",
                   "gfx", "iosurface-mapper", "pl061-buttons", "pvpanic"):
        dt.detach(f"{bus}/{device}")
    frame = int((WORK / "objects/apple_usb_frame").read_text(), 0)
    frame_pa = frame - VIRT_BASE + PHYS_BASE
    offset = frame_pa - KC_PA
    if offset < 0 or kc_blob[offset:offset + 4096] != struct.pack("<3I", 0, 0, 0x83e80008).ljust(4096, b"\0"):
        raise ValueError("Missing linked Apple USB MSI frame")
    add_usb_bridge(dt, frame_pa)
    add_heat_sensor(dt)
    # /product/util is the Apple Virtual Platform util-storage region map. Only
    # AppleVirtIOUtilStorageDevice consumes it (it matches a VirtIO device the Pi does not have:
    # 0 instances), but AppleNVMe.framework's AppleNVMeDeviceSupportsPanicLogAccess() returns 1
    # as soon as IODeviceTree:/product/util exists. DumpPanic then asks for the NVMe panic-log
    # namespace service, which no driver publishes, and _os_crash()es every launch (KeepAlive
    # Crashed=true -> every 2 min). Without the node it searches IOMedia for a panic-log
    # partition, which panic_log.cpp shows after a panic.
    if dt.detach("/device-tree/product/util"):
        print("[pectin:pack] DT: dropped /product/util (no AVP util storage on Pi 5)")
    if args.boot_uuid:
        # iBoot sets /chosen boot-uuid to the boot volume group's UUID (string + NUL); XNU's
        # kern.bootuuid sysctl and APFS's boot-volume predicate read it.
        dt.put("/device-tree/chosen", "boot-uuid", args.boot_uuid.encode() + b"\x00")
        print(f"[pectin:pack] DT: /chosen boot-uuid={args.boot_uuid}")
    if "/device-tree/port-virtual-1" in dt.children.get("/device-tree", []):
        dt.children["/device-tree"].remove("/device-tree/port-virtual-1")
        del dt.nodes["/device-tree/port-virtual-1"]

    # Register display-subsystem node under /arm-io so IOMobileFramebuffer.framework's
    # getDisplayListNumber() counts the reference framebuffer.
    disp_path = "/device-tree/arm-io/disp0"
    dt.nodes[disp_path] = {
        "name": Property("name", b"disp0\x00"),
        "device_type": Property("device_type", b"display-subsystem\x00"),
        "compatible": Property("compatible", b"pectin,pi5-display\x00"),
    }
    dt.children.setdefault("/device-tree/arm-io", []).append(disp_path)
    dt.children[disp_path] = []

    # Register BCM2712 V3D 7.1 GPU node under /arm-io with its hardware GIC-400 SPIs
    # (verified from bcm2712-rpi-5-b.dtb & Linux drivers/gpu/drm/v3d/v3d_irq.c):
    #   source 0: HUB   (TFU + MMU) = GIC_SPI 250 -> INTID 282, level-high (kIOInterruptTypeLevel=1)
    #   source 1: CORE0 (CL + CSD)  = GIC_SPI 249 -> INTID 281, level-high (kIOInterruptTypeLevel=1)
    v3d_path = "/device-tree/arm-io/v3d"
    gic_phandle = dt.get("/device-tree/arm-io/gic", "AAPL,phandle")
    dt.nodes[v3d_path] = {
        "name": Property("name", b"v3d\x00"),
        "compatible": Property("compatible", b"pectin,pi5-v3d\x00"),
        "reg": Property("reg", struct.pack("<QQQQ", 0x02000000, 0x4000, 0x02008000, 0x6000)),
        "interrupt-parent": Property("interrupt-parent", gic_phandle),
        "interrupts": Property("interrupts", struct.pack("<IIII", 282, 1, 281, 1)),
    }
    dt.children.setdefault("/device-tree/arm-io", []).append(v3d_path)
    dt.children[v3d_path] = []

    # BCM2712 MIP0 translates MSI-X writes to edge-triggered GIC SPIs.
    # Reserve vectors 0..5 for bank 0 and the five header UARTs, 6 for Ethernet,
    # 7..8 for RP1 CSI0/CSI1, 9..10 for header I2C1/SPI0, 11..14 for I2C0..3 and 15 for SPI1 on other header pins.
    mip_path = "/device-tree/arm-io/rp1-msi"
    dt.nodes[mip_path] = {
        "name": Property("name", b"rp1-msi\x00"),
        "compatible": Property("compatible", b"brcm,bcm2712-mip\x00"),
        "reg": Property("reg", struct.pack("<QQ", 0x130000, 0xc0)),
        "interrupt-parent": Property("interrupt-parent", gic_phandle),
        "interrupts": Property("interrupts", b"".join(struct.pack("<II", 160+i, 0) for i in range(16))),
    }
    dt.children["/device-tree/arm-io"].append(mip_path)
    dt.children[mip_path] = []

    # MIP1 turns PCIe1's first MSI vector into GIC SPI 255 for the NVMe driver.
    nvme_msi_path = "/device-tree/arm-io/nvme-msi"
    dt.nodes[nvme_msi_path] = {
        "name": Property("name", b"nvme-msi\x00"),
        "compatible": Property("compatible", b"brcm,bcm2712-mip\x00"),
        "reg": Property("reg", struct.pack("<QQ", 0x131000, 0xc0)),
        "interrupt-parent": Property("interrupt-parent", gic_phandle),
        "interrupts": Property("interrupts", struct.pack("<II", 287, 0)),
    }
    dt.children["/device-tree/arm-io"].append(nvme_msi_path)
    dt.children[nvme_msi_path] = []

    # BCM2712 interrupt providers of the HEVC decoder (GIC SPI 98 = INTID 130) and of the camera processor
    # (SPI 72 = INTID 104), which converts its pictures. Default-on unless pi5_hevc_irq=0.
    if "pi5_hevc_irq=0" not in radio_args:
        for name, reg, intid in (("hevc", (0x800000, 0x10000, 0x840000, 0x1000), 130), ("pisp", (0x880000, 0x4000), 104)):
            path = f"/device-tree/arm-io/{name}"
            if path in dt.nodes:
                raise SystemExit(f"duplicate {name} interrupt provider")
            dt.nodes[path] = {
                "name": Property("name", name.encode() + b"\x00"),
                "compatible": Property("compatible", f"pectin,pi5-{name}".encode() + b"\x00"),
                "reg": Property("reg", struct.pack(f"<{len(reg)}Q", *reg)),
                "interrupt-parent": Property("interrupt-parent", gic_phandle),
                "interrupts": Property("interrupts", struct.pack("<II", intid, 1)),
            }
            dt.children["/device-tree/arm-io"].append(path)
            dt.children[path] = []

    # The power manager's watchdog and the interrupt that refills it: system timer channel 3 (GIC SPI 67).
    watchdog_path = "/device-tree/arm-io/watchdog"
    dt.nodes[watchdog_path] = {
        "name": Property("name", b"watchdog\x00"),
        "compatible": Property("compatible", b"pectin,pi5-watchdog\x00"),
        "reg": Property("reg", struct.pack("<QQQQ", 0x7d200000, 0x1000, 0x7c003000, 0x1000)),
        "interrupt-parent": Property("interrupt-parent", gic_phandle),
        "interrupts": Property("interrupts", struct.pack("<II", 99, 1)),
    }
    dt.children["/device-tree/arm-io"].append(watchdog_path)
    dt.children[watchdog_path] = []

    if wifi_irq or wifi_radio:
        # Dedicated BCM2712 WLAN SDHCI. Both Pi 5 DTBs specify SPI 274, level high.
        wifi_path = "/device-tree/arm-io/sdio2"
        dt.nodes[wifi_path] = {
            "name": Property("name", b"sdio2\x00"),
            "compatible": Property("compatible", b"brcm,bcm2712-sdhci\x00"),
            "reg": Property("reg", struct.pack("<QQ", 0x01100000, 0x600)),
            "interrupt-parent": Property("interrupt-parent", gic_phandle),
            "interrupts": Property("interrupts", struct.pack("<II", 306, 1)),
        }
        dt.children["/device-tree/arm-io"].append(wifi_path)
        dt.children[wifi_path] = []

    # BCM2712 UARTA (onboard CYW43455 Bluetooth). Both Pi 5 DTBs specify SPI 276, level high.
    uarta_path = "/device-tree/arm-io/uarta"
    dt.nodes[uarta_path] = {
        "name": Property("name", b"uarta\x00"),
        "compatible": Property("compatible", b"brcm,bcm7271-uart\x00"),
        "reg": Property("reg", struct.pack("<QQ", 0x7d50c000, 0x20)),
        "interrupt-parent": Property("interrupt-parent", gic_phandle),
        "interrupts": Property("interrupts", struct.pack("<II", 308, 1)),
    }
    dt.children["/device-tree/arm-io"].append(uarta_path)
    dt.children[uarta_path] = []

    # BCM2712 SDHCI (microSD slot). Both Pi 5 DTBs specify SPI 273, level high.
    mmc0_path = "/device-tree/arm-io/mmc0"
    dt.nodes[mmc0_path] = {
        "name": Property("name", b"mmc0\x00"),
        "compatible": Property("compatible", b"brcm,bcm2712-sdhci\x00"),
        "reg": Property("reg", struct.pack("<QQ", 0xfff000, 0x260)),
        "interrupt-parent": Property("interrupt-parent", gic_phandle),
        "interrupts": Property("interrupts", struct.pack("<II", 305, 1)),
    }
    dt.children["/device-tree/arm-io"].append(mmc0_path)
    dt.children[mmc0_path] = []

    # BCM2712 VideoCore Property Mailbox. Both Pi 5 DTBs specify SPI 33, level high.
    mbox_path = "/device-tree/arm-io/mailbox"
    dt.nodes[mbox_path] = {
        "name": Property("name", b"mailbox\x00"),
        "compatible": Property("compatible", b"brcm,bcm2835-mbox\x00"),
        "reg": Property("reg", struct.pack("<QQ", 0x7c013880, 0x40)),
        "interrupt-parent": Property("interrupt-parent", gic_phandle),
        "interrupts": Property("interrupts", struct.pack("<II", 65, 1)),
    }
    dt.children["/device-tree/arm-io"].append(mbox_path)
    dt.children[mbox_path] = []

    # BCM2712 USB-C port. All supported boards' DTBs specify SPI 73, level high.
    usb_c_path = "/device-tree/arm-io/usb-c"
    dt.nodes[usb_c_path] = {
        "name": Property("name", b"usb-c\x00"),
        "compatible": Property("compatible", b"brcm,bcm2835-usb\x00"),
        "reg": Property("reg", struct.pack("<QQ", 0x480000, 0x10000)),
        "interrupt-parent": Property("interrupt-parent", gic_phandle),
        "interrupts": Property("interrupts", struct.pack("<II", 105, 1)),
    }
    dt.children["/device-tree/arm-io"].append(usb_c_path)
    dt.children[usb_c_path] = []

    # BCM2712 main gio L2 interrupt controller (PWR_GPIO). Both Pi 5 DTBs specify SPI 244, level high.
    gio_intc_path = "/device-tree/arm-io/gio-intc"
    dt.nodes[gio_intc_path] = {
        "name": Property("name", b"gio-intc\x00"),
        "compatible": Property("compatible", b"brcm,bcm7271-l2-intc\x00"),
        "reg": Property("reg", struct.pack("<QQ", 0x7d508400, 0x10)),
        "interrupt-parent": Property("interrupt-parent", gic_phandle),
        "interrupts": Property("interrupts", struct.pack("<II", 276, 1)),
    }
    dt.children["/device-tree/arm-io"].append(gio_intc_path)
    dt.children[gio_intc_path] = []

    # BCM2712 DMA40 channel 10 (HDMI audio). Both Pi 5 DTBs specify SPI 90, level high.
    dma10_path = "/device-tree/arm-io/dma10"
    dt.nodes[dma10_path] = {
        "name": Property("name", b"dma10\x00"),
        "compatible": Property("compatible", b"brcm,bcm2712-dma\x00"),
        "reg": Property("reg", struct.pack("<QQ", 0x10600, 0x600)),
        "interrupt-parent": Property("interrupt-parent", gic_phandle),
        "interrupts": Property("interrupts", struct.pack("<II", 122, 1)),
    }
    dt.children["/device-tree/arm-io"].append(dma10_path)
    dt.children[dma10_path] = []

    # BCM2712 HVS6 EOF L2 interrupt controller. Both Pi 5 DTBs specify SPI 97, level high.
    hvs_intc_path = "/device-tree/arm-io/hvs-intc"
    dt.nodes[hvs_intc_path] = {
        "name": Property("name", b"hvs-intc\x00"),
        "compatible": Property("compatible", b"brcm,bcm2711-l2-intc\x00"),
        "reg": Property("reg", struct.pack("<QQ", 0x7c502000, 0x30)),
        "interrupt-parent": Property("interrupt-parent", gic_phandle),
        "interrupts": Property("interrupts", struct.pack("<II", 129, 1)),
    }
    dt.children["/device-tree/arm-io"].append(hvs_intc_path)
    dt.children[hvs_intc_path] = []

    # BCM2712 AON HDMI0/HDMI1 HPD L2 interrupt controller. Both Pi 5 DTBs specify SPI 239, level high.
    hdmi_intc_path = "/device-tree/arm-io/hdmi-intc"
    dt.nodes[hdmi_intc_path] = {
        "name": Property("name", b"hdmi-intc\x00"),
        "compatible": Property("compatible", b"brcm,bcm2711-l2-intc\x00"),
        "reg": Property("reg", struct.pack("<QQ", 0x7d510600, 0x30)),
        "interrupt-parent": Property("interrupt-parent", gic_phandle),
        "interrupts": Property("interrupts", struct.pack("<II", 271, 1)),
    }
    dt.children["/device-tree/arm-io"].append(hdmi_intc_path)
    dt.children[hdmi_intc_path] = []

    # Stage-1 stores the firmware FDT it received in x0 here: <u64 pa, u64 totalsize>, both 0 if
    # x0 held no valid FDT. The kext (boot_device.cpp) reads the firmware's /chosen bootargs
    # (cmdline.txt of the boot partition) and /chosen/bootloader boot-mode from it to find the
    # startup drive.
    dt.put("/device-tree/chosen", "firmware-fdt", bytes(16))
    dt.put("/device-tree/chosen", "pectin-panic-log", bytes(16))
    dt.put("/device-tree/chosen", "pi5-bluetooth-hcd", hcd_descriptor)
    if wifi_descriptor:
        dt.put("/device-tree/chosen", "pi5-wifi-firmware", wifi_descriptor)
    dt_blob, dt_offs = dt.serialize_indexed()
    uart_reg, uart_len = dt_offs["/device-tree/arm-io/uart0/reg"]
    if uart_reg % 4 or uart_len != 16:
        raise ValueError("Invalid PL011 register layout")
    # A property's 32-byte name and its size precede the value.
    serial_value, serial_len = dt_offs["/device-tree/defaults/serial-device"]
    serial_device = serial_value - 36
    if serial_device < 0 or serial_device % 4 or serial_len != 4 or \
            dt_blob[serial_device:serial_device + 14] != b"serial-device\0":
        raise ValueError("Invalid serial-device property layout")
    off_fdt, length = dt_offs["/device-tree/chosen/firmware-fdt"]
    if off_fdt % 4 or dt_blob[off_fdt:off_fdt + length] != bytes(16):
        raise ValueError("Invalid firmware device tree reservation")
    nvram_pa = []
    for name in ("nvram-proxy-data", "pectin-nvram-banks", "nvram-current-bank"):
        offset, _ = dt_offs[f"/device-tree/chosen/{name}"]
        if offset % 4:
            raise ValueError(f"Unaligned {name}")
        nvram_pa.append(DT_PA + offset)
    nvram_asm = f"""
    mov     x0, x17                   /* the firmware FDT says where the file is */
    ldr     x1, ={EL2_PA:#x}
    ldr     x2, ={nvram_pa[0]:#x}
    ldr     x3, ={nvram_pa[1]:#x}
    ldr     x4, ={nvram_pa[2]:#x}
    bl      boot_nvram
    tbz     w0, #0, nvram_done
    adr     x0, msg_nvram
    bl      puts
nvram_done:
"""
    panic_log_asm = keep_panic_log(DT_PA + dt_offs["/device-tree/pram/reg"][0],
                                   DT_PA + dt_offs["/device-tree/chosen/pectin-panic-log"][0], PANIC_LOG_PA, PANIC_SIZE)
    (WORK / "vma2_pi5.dt").write_bytes(dt_blob)
    print(f"[pectin:pack] DT: /chosen/firmware-fdt @+{hex(off_fdt)} (Stage-1 records the firmware FDT from x0)")
    fdt_patch_asm = f"""
    /* The Pi firmware enters kernel_2712.img with x0 = its flattened device tree (Linux arm64
     * boot protocol), saved in x17 at real_start. Record <pa, totalsize> in /chosen/firmware-fdt
     * if it is a valid FDT lying entirely below the EL2 stub (DRAM XNU never manages, which
     * Stage-1 does not overwrite). MMU off: aligned 32-bit accesses only. */
    ldr     x9, ={hex(DT_PA)}
    ldr     x1, ={hex(off_fdt)}
    add     x9, x9, x1
    cbz     x17, fdt_none
    tst     x17, #7
    b.ne    fdt_none
    ldr     x2, ={hex(EL2_PA)}
    cmp     x17, x2
    b.hs    fdt_none
    ldr     w3, [x17, #0]
    ldr     w4, =0xedfe0dd0           /* 0xd00dfeed big-endian */
    cmp     w3, w4
    b.ne    fdt_none
    ldr     w5, [x17, #4]
    rev     w5, w5                    /* totalsize */
    cmp     w5, #0x28
    b.lo    fdt_none
    mov     w6, #0x100000
    cmp     w5, w6
    b.hi    fdt_none
    add     x6, x17, w5, uxtw
    cmp     x6, x2
    b.hi    fdt_none
    str     w17, [x9, #0]
    lsr     x7, x17, #32
    str     w7, [x9, #4]
    str     w5, [x9, #8]
    str     wzr, [x9, #12]
    adr     x0, msg_fdt_ok
    bl      puts
    b       fdt_done
fdt_none:
    adr     x0, msg_fdt_none
    bl      puts
fdt_done:
"""

    # Apple timebase (tfa-rpi5-apple-timebase.patch). Every Apple silicon Mac counts at 24 MHz and
    # macOS depends on it: the Swift concurrency runtime turns sleep deadlines into mach ticks as
    # nsec * 3 / 125, so on a 54 MHz counter every Task.sleep() returns at once. The EL3 armstub
    # (armstub8-2712.bin) sets the BCM2712 counter prescaler for 24 MHz, checks the rate against
    # the 1 MHz system timer and programs CNTFRQ_EL0 with the rate the counter really has. The DT
    # copies CNTFRQ_EL0 here, so it matches the counter with either armstub (stock: 54 MHz).
    tb_props = [("/device-tree/clock-frequency", 4)] + \
        [(f"/device-tree/cpus/cpu{i}/{k}", 8) for i in range(4)
         for k in ("timebase-frequency", "fixed-frequency")]
    tb_stores = []
    for path, size in tb_props:
        off, vlen = dt_offs[path]
        assert vlen == size and off % 4 == 0, (path, vlen, off)
        tb_stores.append(f"    ldr     x1, ={hex(off)}\n    str     w3, [x9, x1]")
        if size == 8:
            tb_stores.append(f"    ldr     x1, ={hex(off + 4)}\n    str     wzr, [x9, x1]")
    tb_patch_asm = f"""
    /* Apple timebase: DT counter frequency = CNTFRQ_EL0 (set by EL3 to the counter's real rate).
     * MMU off: aligned 32-bit stores only. CNTFRQ_EL0 = 0 keeps the packed {PI5_FREQ} Hz. */
    mrs     x3, cntfrq_el0
    mov     w3, w3
    cbz     x3, tb_done
    ldr     x9, ={hex(DT_PA)}
""" + "\n".join(tb_stores) + """
    ldr     w4, =24000000
    cmp     w3, w4
    b.ne    tb_other
    adr     x0, msg_tb_24
    bl      puts
    b       tb_done
tb_other:
    adr     x0, msg_tb_other
    bl      puts
tb_done:
"""
    print(f"[pectin:pack] DT: counter frequency from CNTFRQ_EL0 at boot ({len(tb_props)} properties)")
    id_query_asm = ""
    id_patch_asm = ""
    id_helpers_asm = ""
    memsize_patch_asm = ""
    if args.pi5_identity:
        off_sn, len_sn = dt_offs["/device-tree/serial-number"]
        off_mlb, len_mlb = dt_offs["/device-tree/mlb-serial-number"]
        off_ucid, len_ucid = dt_offs["/device-tree/chosen/unique-chip-id"]
        off_die, len_die = dt_offs["/device-tree/chosen/die-id"]
        off_chip, len_chip = dt_offs["/device-tree/chosen/chip-id"]
        off_board, len_board = dt_offs["/device-tree/chosen/board-id"]
        off_dram_sz, len_dram_sz = dt_offs["/device-tree/chosen/dram-size"]
        off_mem_reg, len_mem_reg = dt_offs["/device-tree/memory/reg"]
        off_pram_reg, len_pram_reg = dt_offs["/device-tree/pram/reg"]
        off_fb_mm, len_fb_mm = dt_offs["/device-tree/chosen/memory-map/Framebuffer"]
        off_rnd, len_rnd = dt_offs["/device-tree/chosen/random-seed"]
        assert (len_sn >= 17 and len_mlb >= 18 and len_ucid == 8 and len_die == 8
                and len_chip == 4 and len_board == 4 and len_dram_sz == 8
                and len_mem_reg == 16 and len_pram_reg == 16 and len_fb_mm == 16
                and len_rnd == 256 and off_rnd % 4 == 0
                and off_dram_sz % 4 == 0 and off_mem_reg % 4 == 0
                and off_pram_reg % 4 == 0 and off_fb_mm % 4 == 0)
        print(f"[pectin:pack] Stage-1 OTP identity: sn@+{hex(off_sn)} mlb@+{hex(off_mlb)} ucid@+{hex(off_ucid)} die@+{hex(off_die)} chip@+{hex(off_chip)} board@+{hex(off_board)} dram-size@+{hex(off_dram_sz)} mem@+{hex(off_mem_reg)} pram@+{hex(off_pram_reg)} fb@+{hex(off_fb_mm)} rnd@+{hex(off_rnd)}")
        id_query_asm = f"""
    /* Query Pi 5 OTP board revision (0x00010002) & 64-bit unique serial (0x00010004)
     * via independent VideoCore Property Mailbox call (works even headless).
     * Results saved in x28 (64-bit serial) and w19 (32-bit board rev). */
    bl      id_mbox_query
"""
        id_patch_asm = f"""
    /* Patch live Pi 5 OTP identity and hardware TRNG seed into DeviceTree in RAM at {hex(DT_PA)} */
    bl      id_patch_dt
    bl      trng_seed_dt
"""
        if args.dynamic_ram:
            memsize_patch_asm = f"""
    /* Dynamic 2/4/8/16 GB RAM auto-detection from OTP board revision (w19):
     *   new-style (bit 23 = 1), MEMSIZE[22:20] in 3..6 -> 256 MiB << n (2 / 4 / 8 / 16 GiB).
     * Computes exact board-matched layout identical to static pack-time builds:
     *   mem_size       = installed_ram - 0x44000000
     *   fb_fallback_pa = PHYS_BASE + mem_size - 0x800000
     *   panic_pa       = fb_fallback_pa - PANIC_SIZE
     *   managed_mem    = panic_pa - PHYS_BASE  (== mem_size - 0x900000)
     * Patches boot_args (memSize, fallback video.v_baseAddr, memSizeActual) and DeviceTree
     * (/memory reg size, /pram reg base, /chosen/memory-map/Framebuffer base, /chosen dram-size)
     * consistently so one kernel_2712.img boots every Pi 5 / CM5 RAM configuration.
     * DT stores use aligned 32-bit writes (MMU is off). Falls back to pack-time layout if w19 invalid. */
    tbz     w19, #23, memsize_skip
    ubfx    w0, w19, #20, #3
    cmp     w0, #3
    b.lo    memsize_skip
    cmp     w0, #6
    b.hi    memsize_skip
    mov     x1, #0x10000000           /* 256 MiB */
    lsl     x1, x1, x0                /* x1 = installed_ram (2/4/8/16 GiB) */
    ldr     x3, =0x44000000
    sub     x6, x1, x3                /* x6 = mem_size = installed_ram - 0x44000000 */
    ldr     x3, ={hex(PHYS_BASE)}
    add     x9, x3, x6
    ldr     x5, ={hex(fb_reserve)}
    sub     x9, x9, x5                /* x9 = fb_fallback_pa = PHYS_BASE + mem_size - 8 MiB */
    ldr     x5, ={hex(PANIC_SIZE)}
    sub     x8, x9, x5                /* x8 = panic_pa = fb_fallback_pa - PANIC_SIZE */
    sub     x7, x8, x3                /* x7 = managed_mem = panic_pa - PHYS_BASE */
    /* Guard: panic_pa must stay strictly above top_kd + 16 MiB */
    ldr     x5, ={hex(top_kd + 0x1000000)}
    cmp     x8, x5
    b.ls    memsize_skip

    /* Patch boot_args @ {hex(BA_PA)} (8-byte aligned fields) */
    ldr     x2, ={hex(BA_PA)}
    str     x7, [x2, #24]             /* boot_args.memSize = managed_mem */
    str     x9, [x2, #40]             /* boot_args.Video.v_baseAddr = fb_fallback_pa (overridden later if HDMI active) */
    str     x1, [x2, #0x478]          /* boot_args.memSizeActual = installed_ram */

    /* Patch DeviceTree @ {hex(DT_PA)} (4-byte aligned 32-bit writes, MMU off) */
    ldr     x4, ={hex(DT_PA)}
    ldr     x5, ={hex(off_dram_sz)}
    add     x10, x4, x5
    lsr     x5, x1, #32
    str     w1, [x10, #0]             /* /chosen dram-size lo */
    str     w5, [x10, #4]             /* /chosen dram-size hi */

    ldr     x5, ={hex(off_mem_reg + 8)}
    add     x10, x4, x5
    lsr     x5, x7, #32
    str     w7, [x10, #0]             /* /memory reg size lo */
    str     w5, [x10, #4]             /* /memory reg size hi */

    ldr     x5, ={hex(off_pram_reg)}
    add     x10, x4, x5
    lsr     x5, x8, #32
    str     w8, [x10, #0]             /* /pram reg base lo */
    str     w5, [x10, #4]             /* /pram reg base hi */

    ldr     x5, ={hex(off_fb_mm)}
    add     x10, x4, x5
    lsr     x5, x9, #32
    str     w9, [x10, #0]             /* /chosen/memory-map/Framebuffer base lo */
    str     w5, [x10, #4]             /* /chosen/memory-map/Framebuffer base hi */

    /* Print detected DRAM size on UART (w0 still holds MEMSIZE 3..6) */
    cmp     w0, #3
    b.eq    memsize_msg_2g
    cmp     w0, #4
    b.eq    memsize_msg_4g
    cmp     w0, #5
    b.eq    memsize_msg_8g
    adr     x0, msg_dram_16g
    b       memsize_print
memsize_msg_2g:
    adr     x0, msg_dram_2g
    b       memsize_print
memsize_msg_4g:
    adr     x0, msg_dram_4g
    b       memsize_print
memsize_msg_8g:
    adr     x0, msg_dram_8g
memsize_print:
    bl      puts
memsize_skip:
"""
        else:
            memsize_patch_asm = f"""
    /* Static-RAM mode (--no-dynamic-ram): only raise memSizeActual + dram-size to installed RAM. */
    tbz     w19, #23, memsize_skip
    ubfx    w0, w19, #20, #3
    cmp     w0, #7
    b.eq    memsize_skip
    mov     x1, #0x10000000
    lsl     x1, x1, x0
    ldr     x2, ={hex(BA_PA)}
    ldr     x3, [x2, #0x478]
    cmp     x1, x3
    b.ls    memsize_skip
    str     x1, [x2, #0x478]
    ldr     x4, ={hex(DT_PA)}
    ldr     x5, ={hex(off_dram_sz)}
    add     x4, x4, x5
    lsr     x5, x1, #32
    str     w1, [x4, #0]
    str     w5, [x4, #4]
memsize_skip:
"""
        id_helpers_asm = f"""
/* Query VideoCore Property Mailbox tags 0x00010002 (board rev) and 0x00010004 (64-bit serial).
 * Output: x28 = 64-bit OTP serial (0 on failure), w19 = 32-bit board rev.
 * Preserves x20..x27. */
id_mbox_query:
    mov     x28, #0
    mov     w19, #0
    ldr     x4, ={hex(MBOX_BUF_PA)}
    ldr     x5, ={hex(VC_MBOX_PA)}
    adr     x6, mbox_id_req
    mov     x7, #0
1:  ldr     w0, [x6, x7]
    str     w0, [x4, x7]
    add     x7, x7, #4
    cmp     x7, #48
    b.lo    1b
    dc      civac, x4
    dsb     sy

    /* Drain any stale RX words before sending */
    mov     w7, #64
2:  ldr     w0, [x5, #0x18]
    tbnz    w0, #30, 3f
    ldr     w1, [x5, #0x00]
    subs    w7, w7, #1
    b.ne    2b

3:  mov     w7, #0x40000
4:  ldr     w0, [x5, #0x18]
    tbz     w0, #31, 5f
    subs    w7, w7, #1
    b.ne    4b
    ret
5:  orr     w0, w4, #0xc0000000       /* uncached VC bus alias */
    orr     w0, w0, #8                /* Property Channel 8 */
    str     w0, [x5, #0x20]
    dsb     sy

    mov     w7, #0x100000
6:  ldr     w0, [x5, #0x18]
    tbnz    w0, #30, 7f
    ldr     w1, [x5, #0x00]
    and     w2, w1, #0xf
    cmp     w2, #8
    b.eq    8f
7:  subs    w7, w7, #1
    b.ne    6b
    ret
8:  dc      ivac, x4
    dsb     sy
    ldr     w0, [x4, #4]
    ldr     w1, =0x80000000
    cmp     w0, w1
    b.ne    9f
    ldr     w19, [x4, #20]            /* tag 0x00010002 board_rev */
    ldr     w0, [x4, #36]             /* tag 0x00010004 serial lo */
    ldr     w1, [x4, #40]             /* tag 0x00010004 serial hi */
    orr     x28, x0, x1, lsl #32
9:  ret

/* SplitMix64(x0) -> x0; clobbers x1 */
id_mix64:
    ldr     x1, =0x9e3779b97f4a7c15
    add     x0, x0, x1
    eor     x0, x0, x0, lsr #30
    ldr     x1, =0xbf58476d1ce4e5b9
    mul     x0, x0, x1
    eor     x0, x0, x0, lsr #27
    ldr     x1, =0x94d049bb133111eb
    mul     x0, x0, x1
    eor     x0, x0, x0, lsr #31
    ret

/* Patch Pi 5 OTP identity (x28=serial64, w19=board_rev) into DeviceTree @ DT_PA.
 * All multi-byte stores use 32-bit accesses (Apple DT properties are 4-byte aligned).
 * Preserves x20..x27. */
id_patch_dt:
    cbz     x28, id_patch_ret
    mov     x12, x30                  /* save return address (no stack needed) */
    ldr     x9, ={hex(DT_PA)}

    /* /chosen/unique-chip-id (8B) and /chosen/die-id (8B) -> XNU computes UUIDv5 + UDID */
    lsr     x3, x28, #32
    ldr     x1, ={hex(off_ucid)}
    add     x0, x9, x1
    str     w28, [x0, #0]
    str     w3,  [x0, #4]
    ldr     x1, ={hex(off_die)}
    add     x0, x9, x1
    str     w28, [x0, #0]
    str     w3,  [x0, #4]

    /* /chosen/chip-id = 0x00002712 (BCM2712) and /chosen/board-id = board_rev */
    ldr     x1, ={hex(off_chip)}
    ldr     w2, =0x00002712
    str     w2, [x9, x1]
    cbz     w19, 1f
    ldr     x1, ={hex(off_board)}
    str     w19, [x9, x1]
1:
    /* Publish the full OTP serial as 16 lowercase hex digits. */
    adr     x14, id_hex
    ldr     x1, ={hex(off_sn)}
    add     x4, x9, x1
    mov     x5, #16
    mov     x6, x28
2:  and     x7, x6, #0xf
    ldrb    w2, [x14, x7]
    sub     x5, x5, #1
    strb    w2, [x4, x5]
    lsr     x6, x6, #4
    cbnz    x5, 2b
    strb    wzr, [x4, #16]

    /* 17-char MLB serial: "P5" + 8 chars from m1 + 7 chars from splitmix64(serial64 ^ (rev<<17)) */
    mov     x0, x28
    bl      id_mix64
    mov     x13, x0
    uxtw    x0, w19
    eor     x0, x28, x0, lsl #17
    bl      id_mix64
    mov     x15, x0                   /* m2 */
    adr     x14, id_alph
    ldr     x1, ={hex(off_mlb)}
    add     x4, x9, x1
    mov     w2, #0x50                 /* P */
    strb    w2, [x4, #0]
    mov     w2, #0x35                 /* 5 */
    strb    w2, [x4, #1]
    mov     x5, #2
    mov     x6, x13
3:  and     x7, x6, #31
    ldrb    w2, [x14, x7]
    strb    w2, [x4, x5]
    lsr     x6, x6, #5
    add     x5, x5, #1
    cmp     x5, #10
    b.lo    3b
    mov     x6, x15
4:  and     x7, x6, #31
    ldrb    w2, [x14, x7]
    strb    w2, [x4, x5]
    lsr     x6, x6, #5
    add     x5, x5, #1
    cmp     x5, #17
    b.lo    4b
    strb    wzr, [x4, #17]

    adr     x0, msg_id_active
    bl      puts
    mov     x30, x12
id_patch_ret:
    ret

/* Seed /device-tree/chosen/random-seed (256B) from BCM2712 iproc-rng200 @ 0x107d208000.
 * XORs 64 hardware-generated 32-bit words into the DT random-seed so each boot receives
 * fresh hardware entropy while preserving the pack-time seed on timeout.
 * Preserves x20..x28. */
trng_seed_dt:
    mov     x12, x30
    ldr     x9, =0x107d208000
    ldr     w0, [x9, #0x00]           /* RNG_CTRL */
    orr     w0, w0, #1                /* RNG_RBGEN enable */
    str     w0, [x9, #0x00]
    dsb     sy
    ldr     x4, ={hex(DT_PA)}
    ldr     x1, ={hex(off_rnd)}
    add     x4, x4, x1                /* dst = DT_PA + off_rnd */
    mov     w5, #64                   /* 64 * 4 = 256 bytes */
    mov     w6, #0                    /* words mixed */
1:  mov     w7, #0x10000              /* bounded poll per word */
2:  ldr     w0, [x9, #0x24]           /* RNG_FIFO_COUNT */
    ands    w0, w0, #0xff
    b.ne    3f
    subs    w7, w7, #1
    b.ne    2b
    b       4f
3:  ldr     w1, [x9, #0x20]           /* RNG_FIFO_DATA */
    ldr     w2, [x4]
    eor     w2, w2, w1
    str     w2, [x4], #4
    add     w6, w6, #1
    subs    w5, w5, #1
    b.ne    1b
4:  cbz     w6, 5f
    adr     x0, msg_trng_ok
    bl      puts
5:  mov     x30, x12
    ret

.balign 16
mbox_id_req:
    .word 48, 0
    .word 0x00010002, 4, 0, 0
    .word 0x00010004, 8, 0, 0, 0
    .word 0

id_hex:      .ascii "0123456789abcdef"
id_alph:     .ascii "0123456789ABCDEFGHJKLMNPQRSTVWXY"
msg_id_active: .ascii "[pectin:boot] factory serial published"
    .byte 13, 10, 0
msg_trng_ok: .ascii "[pectin:boot] iproc-rng200 seeded /chosen/random-seed (256B)"
    .byte 13, 10, 0
.balign 4
"""

    # Preserve the 26B131 kernel profile. The firmware's separate -v token
    # selects boot_args.Video.v_display, not another XNU command-line flag.
    # hw.engineering_sample reads 0 with this stock XNU flag; Geekbench Browser drops results otherwise.
    # debug without DB_NMI (0x4): XNU would wait for a debugger after a panic instead of restarting.
    parts = ["debug=0x14a", "-v", "-noprogressonce", "keepsyms=1", "-vm_compressor_wk_sw",
             "-engineering_sample_hide_status"]
    if args.cpus != 4:
        parts.append(f"cpus={args.cpus}")
    if args.extra_args:
        parts.append(args.extra_args.strip())
    cmdline = " ".join(parts).encode()
    print(f"[pectin:pack] boot-args: {cmdline.decode()}")
    arguments = BootArguments(
        virtual=VIRT_BASE, physical=PHYS_BASE, managed=managed_mem, actual=dram_size,
        reserved_end=top_kd, framebuffer=fb_fallback_pa, stride=fb_stride,
        width=fb_width, height=fb_height, tree=DT_PA, tree_length=len(dt_blob),
        command=cmdline,
    )

    # 4. Pack Stage-1 ARM64 Linux Image header + payloads into kernel_2712.img
    splash_blob = Path(args.splash).read_bytes() if args.splash else b""
    layout = ImageLayout(
        0x6000, MBOX_BUF_PA - STAGE_ADDR,
        el2=el2_blob, records=tc_blob, tree=dt_blob, arguments=arguments.encode(),
        kernel=kc_blob, wifi=wifi_payload, bluetooth=hcd_payload,
    )
    asm = f"""
.section .text.boot, "ax"
.global _start
_start:
    b       real_start
    .word   0
    .quad   0x80000
    .quad   {layout.size:#x}
    .quad   0x0a
    .quad   0, 0, 0
    .ascii  "ARM\\x64"
    .word   0

real_start:
    msr     daifset, #0xf
    mov     x19, x0
    adr     x1, console_stack_top
    mov     sp, x1
    ldr     x1, ={hex(EL2_PA)}
    bl      boot_console
    mov     x25, x1                   /* console::Boot requests, preserved across firmware queries */
    mov     x17, x19
    mov     x20, xzr
    cmp     w0, #2
    b.ne    check_debug
    ldr     x20, ={hex(RP1_UART0_PA)}
    b       check_transmitter
check_debug:
    cmp     w0, #1
    b.ne    uart_banner
    /* TF-A has already configured UART10 at 115200. Keep its clock and FIFO. */
    ldr     x20, ={hex(BCM_UART10_PA)}
check_transmitter:
    ldr     w2, [x20, #0x30]          /* PL011 UARTCR */
    tbz     w2, #0, uart_skip         /* UARTEN */
    tbnz    w2, #8, uart_banner       /* TXE */
uart_skip:
    mov     x20, xzr
uart_banner:
    adr     x0, msg_banner
    bl      puts

    /* Query Pi 5 VideoCore Property Mailbox for the connected monitor's native
     * resolution (0x00040003 Get Physical Display WH, falling back to 1920x1080),
     * allocate a 32-bit BGRA HDMI framebuffer (retrying 1920x1080 if native alloc
     * fails), and draw the centered boot splash before the kernel copy. */
    mov     x26, #0
    mov     x27, #0
    mov     w22, #1920
    mov     w23, #1080
    mov     w28, #0                   /* 0 = first attempt (native), 1 = 1080p fallback */
    ldr     x21, ={hex(MBOX_BUF_PA)}
    ldr     x24, ={hex(VC_MBOX_PA)}

    /* Step 1: Pre-query native physical display width/height via tag 0x00040003 */
    adr     x9, mbox_wh_req
    mov     x10, #0
mbox_wh_cp:
    ldr     w0, [x9, x10]
    str     w0, [x21, x10]
    add     x10, x10, #4
    cmp     x10, #32
    b.lo    mbox_wh_cp
    mov     x0, #32
    bl      mbox_call
    cbz     w0, fb_alloc_try
    ldr     w1, [x21, #20]            /* native physical width */
    ldr     w2, [x21, #24]            /* native physical height */
    cmp     w1, #640
    b.lo    fb_alloc_try
    cmp     w1, #3840
    b.hi    fb_alloc_try
    cmp     w2, #480
    b.lo    fb_alloc_try
    cmp     w2, #2160
    b.hi    fb_alloc_try
    mov     w22, w1
    mov     w23, w2

    /* Step 2: Allocate BGRA32 framebuffer at (w22 x w23); retry 1920x1080 on error */
fb_alloc_try:
    adr     x9, mbox_req
    mov     x10, #0
mbox_cp:
    ldr     w0, [x9, x10]
    str     w0, [x21, x10]
    add     x10, x10, #4
    cmp     x10, #144
    b.lo    mbox_cp
    str     w22, [x21, #20]           /* 0x00048003 physical width */
    str     w23, [x21, #24]           /* 0x00048003 physical height */
    str     w22, [x21, #40]           /* 0x00048004 virtual width */
    str     w23, [x21, #44]           /* 0x00048004 virtual height */
    mov     x0, #144
    bl      mbox_call
    cbz     w0, fb_alloc_retry
    ldr     w26, [x21, #112]
    and     w26, w26, #0x3fffffff
    ldr     w27, [x21, #132]          /* pitch (bytes/row) */
    ldr     w1, [x21, #20]            /* actual physical width */
    ldr     w2, [x21, #24]            /* actual physical height */
    cbz     w26, fb_alloc_retry
    cbz     w1, fb_alloc_retry
    cbz     w2, fb_alloc_retry
    /* The 500+ can report depth 32 with a 16-bit pitch. */
    ldr     w3, [x21, #80]           /* depth */
    cmp     w3, #32
    b.ne    fb_alloc_retry
    tst     w27, #3
    b.ne    fb_alloc_retry
    cmp     x27, x1, lsl #2
    b.lo    fb_alloc_retry
    umull   x0, w2, w27
    ldr     w3, [x21, #116]          /* allocated bytes */
    cmp     x0, x3
    b.hi    fb_alloc_retry
    uxtw    x22, w1
    uxtw    x23, w2
    /* Ensure FB does not collide with EL2 stub @ 0x40080000 */
    add     x0, x26, x0
    ldr     x1, =0x40000000
    cmp     x0, x1
    b.ls    fb_alloc_ok
fb_alloc_retry:
    mov     x26, #0
    cbnz    w28, mbox_done
    mov     w28, #1
    mov     w22, #1920
    mov     w23, #1080
    b       fb_alloc_try
fb_alloc_ok:

    /* Clear full BGRA32 framebuffer to opaque black (0xFF000000) using pitch >> 4
     * so non-multiple-of-4 widths (e.g. 1366x768) clear cleanly without overrun. */
    movz    x3, #0xff00, lsl #16
    movk    x3, #0xff00, lsl #48
    mov     x4, x26
    mov     w5, w23
fb_clr_row:
    mov     x6, x4
    lsr     w7, w27, #4               /* pitch / 16 iterations of 16 bytes */
    cbz     w7, fb_clr_next
fb_clr_col:
    stp     x3, x3, [x6], #16
    subs    w7, w7, #1
    b.ne    fb_clr_col
fb_clr_next:
    add     x4, x4, x27
    subs    w5, w5, #1
    b.ne    fb_clr_row

    /* Blit dead-centered RLE boot splash (if embedded and fits inside FB) */
    adr     x10, splash_rle
    ldrh    w8, [x10, #0]             /* tw */
    cbz     w8, fb_flush
    ldrh    w9, [x10, #2]             /* th */
    cbz     w9, fb_flush
    cmp     w22, w8
    b.lo    fb_flush
    cmp     w23, w9
    b.lo    fb_flush
    ldrh    w11, [x10, #4]            /* n_pal */
    add     x12, x10, #8              /* palette base (n_pal * u32 BGRA) */
    add     x13, x12, x11, lsl #2     /* RLE stream: (cnt, idx)..., cnt==0 ends */
    sub     w0, w22, w8
    lsr     w0, w0, #1                /* ox = (fb_w - tw) / 2 */
    sub     w1, w23, w9
    lsr     w1, w1, #1                /* oy = (fb_h - th) / 2 */
    uxtw    x0, w0
    uxtw    x1, w1
    mul     x15, x1, x27
    add     x15, x15, x26
    add     x15, x15, x0, lsl #2      /* row_ptr = fb + oy*pitch + ox*4 */
    mov     x16, x15                  /* cur_ptr */
    mov     w14, #0                   /* col */
sp_next:
    ldrb    w0, [x13], #1
    cbz     w0, fb_flush
    ldrb    w1, [x13], #1
    ldr     w2, [x12, x1, lsl #2]
sp_run:
    str     w2, [x16], #4
    add     w14, w14, #1
    cmp     w14, w8
    b.lo    sp_same_row
    mov     w14, #0
    add     x15, x15, x27
    mov     x16, x15
sp_same_row:
    subs    w0, w0, #1
    b.ne    sp_run
    b       sp_next

fb_flush:
    mov     x0, x26
    mul     x1, x23, x27
    add     x1, x0, x1
fb_dc:
    dc      cvac, x0
    add     x0, x0, #64
    cmp     x0, x1
    b.lo    fb_dc
    dsb     sy
    adr     x0, msg_fb_ok
    bl      puts
mbox_done:
{id_query_asm}
{layout.transfer("el2", EL2_PA, EL2_PA + EL2_BYTES)}
{layout.transfer("records", TC_PA, KC_PA)}
{layout.transfer("tree", DT_PA, BA_PA)}
    /* XNU uses the same PL011 as the boot console. The reg address is
     * relative to arm-io. A silent route has no usable range, which tells
     * the drivers not to log. XNU itself would still map that empty range
     * and program the UART, even without serial=, and fault before it has a
     * console. It skips the UART if /defaults names no serial-device, so
     * shorten that name to "serial". */
    ldr     x9, ={hex(DT_PA + uart_reg)}
    and     x10, x20, #0xfffffffff
    str     w10, [x9]
    lsr     x10, x10, #32
    str     w10, [x9, #4]
    cbnz    x20, console_recorded
    str     wzr, [x9, #8]
    ldr     x9, ={hex(DT_PA + serial_device)}
    ldr     w10, ={hex(int.from_bytes(b"al", "little"))}
    str     w10, [x9, #4]
console_recorded:
{id_patch_asm}
{fdt_patch_asm}
{nvram_asm}
{tb_patch_asm}
{layout.transfer("arguments", BA_PA, RD_PA)}
    /* Leave the command terminated unless this UART can transmit.
     * Byte stores work before the MMU even at an unaligned command end. */
    cbz     x20, serial_done
    tbz     x25, #0, serial_done      /* verboseUart */
    ldr     x9, ={hex(BA_PA + arguments.serial_slot())}
    adr     x10, serial_suffix
serial_copy:
    ldrb    w11, [x10], #1
    strb    w11, [x9], #1
    cbnz    w11, serial_copy
serial_done:
{memsize_patch_asm}
{panic_log_asm}
    adr     x0, msg_copy_kc
    bl      puts
{layout.transfer("kernel", KC_PA, DT_PA)}
    .if {rd_sz}
    /* puts reads UART status into w2. Load all copy arguments after it. */
    adr     x0, msg_copy_rd
    bl      puts
    ldr     x0, ={hex(INITRD_STAGE_PA)}
    ldr     x1, ={hex(RD_PA)}
    ldr     x2, ={hex(align64(rd_sz))}
    bl      copy64
    .endif

    /* Patch boot_args.Video at {hex(BA_PA)} + 40 with the live VideoCore HDMI FB */
    ldr     x1, ={hex(BA_PA)}
    /* ARM PE_create_console selects text for v_display == 0. Keep the
     * encoded graphics default unless the firmware requested textVideo. */
    tbz     x25, #1, display_selected
    str     xzr, [x1, #48]
display_selected:
    cbz     x26, skip_fb_ba
    str     x26, [x1, #40]
    str     x27, [x1, #56]
    str     x22, [x1, #64]
    str     x23, [x1, #72]
    mov     x2, #32
    str     x2, [x1, #80]
skip_fb_ba:

{layout.transfer("wifi", WIFI_FW_PA, BT_HCD_PA, clean=True)}
{layout.transfer("bluetooth", BT_HCD_PA, RADIO_FW_LIMIT, clean=True)}
    /* Clean D-cache to PoC over EL2 stub + kernel + DT + boot_args */
    adr     x0, msg_jump
    bl      puts
    ldr     x0, ={hex(EL2_PA)}
    ldr     x1, ={hex(EL2_PA + EL2_BYTES)}
fl_el2:
    dc      cvac, x0
    add     x0, x0, #64
    cmp     x0, x1
    b.lo    fl_el2

    ldr     x0, ={hex(PHYS_BASE)}
    ldr     x1, ={hex(top_kd)}
fl_kc:
    dc      cvac, x0
    add     x0, x0, #64
    cmp     x0, x1
    b.lo    fl_kc
    dsb     sy
    ic      iallu
    dsb     sy
    isb

    /* Pass the selected physical transmitter to the monitor. */
    mov     x5, x20
    ldr     x1, ={hex(EL2_PA)}
    br      x1
{id_helpers_asm}
copy64:
    cbz     x2, copy_done
copy_loop:
    ldp     x3, x4, [x0], #16
    ldp     x5, x6, [x0], #16
    stp     x3, x4, [x1], #16
    stp     x5, x6, [x1], #16
    ldp     x3, x4, [x0], #16
    ldp     x5, x6, [x0], #16
    stp     x3, x4, [x1], #16
    stp     x5, x6, [x1], #16
    subs    x2, x2, #64
    b.hi    copy_loop
copy_done:
    ret

/* Bound the single selected transmitter to ~2 ms per byte.
 * Clobbers x0..x4. Never spin indefinitely on a failed transmitter. */
.macro put_port port
    cbz     \\port, 3f
    mrs     x3, cntpct_el0
    mrs     x4, cntfrq_el0
    add     x3, x3, x4, lsr #9
1:  ldr     w2, [\\port, #0x18]
    tbz     w2, #5, 2f
    mrs     x4, cntpct_el0
    cmp     x4, x3
    b.lo    1b
    mov     \\port, xzr
    b       3f
2:  str     w1, [\\port]
3:
.endm
puts:
    ldrb    w1, [x0], #1
    cbz     w1, 4f
    put_port x20
    b       puts
4:  ret

/* Send Property Channel 8 request in [x21, x21 + x0) to VC_MBOX_PA (x24).
 * Returns w0 = 1 if firmware replied 0x80000000, else 0. Preserves x20..x28. */
mbox_call:
    mov     x3, x0                    /* save request byte length */
    mov     x1, x21
    add     x2, x21, x3
1:  dc      civac, x1
    add     x1, x1, #64
    cmp     x1, x2
    b.lo    1b
    dsb     sy

    mov     w4, #0x40000
2:  ldr     w0, [x24, #0x18]
    tbz     w0, #31, 3f
    subs    w4, w4, #1
    b.ne    2b
    mov     w0, #0
    ret
3:  orr     w0, w21, #0xc0000000      /* uncached VC bus alias */
    orr     w0, w0, #8
    str     w0, [x24, #0x20]
    dsb     sy

    mov     w4, #0x100000
4:  ldr     w0, [x24, #0x18]
    tbnz    w0, #30, 5f
    ldr     w1, [x24, #0x00]
    and     w2, w1, #0xf
    cmp     w2, #8
    b.eq    6f
5:  subs    w4, w4, #1
    b.ne    4b
    mov     w0, #0
    ret
6:  mov     x1, x21
    add     x2, x21, x3
7:  dc      ivac, x1
    add     x1, x1, #64
    cmp     x1, x2
    b.lo    7b
    dsb     sy
    ldr     w0, [x21, #4]
    ldr     w1, =0x80000000
    cmp     w0, w1
    cset    w0, eq
    ret

.balign 16
mbox_wh_req:
    .word 32, 0
    .word 0x00040003, 8, 0, 0, 0
    .word 0

.balign 16
mbox_req:
    .word 144, 0
    .word 0x00048003, 8, 8, 1920, 1080
    .word 0x00048004, 8, 8, 1920, 1080
    .word 0x00048009, 8, 8, 0, 0
    .word 0x00048005, 4, 4, 32
    .word 0x00048006, 4, 4, 0
    .word 0x00040001, 8, 4, 4096, 0
    .word 0x00040008, 4, 4, 0
    .word 0, 0

msg_banner:  .asciz "\\r\\n[pectin:boot] BCM2712 startup\\r\\n"
msg_copy_kc: .asciz "[pectin:boot] Loading macOS 27.2.1 (26B131) kernel ({len(kc_blob)} bytes) at {KC_PA:#x}\\r\\n"
msg_copy_rd: .asciz "[pectin:boot] Loading restore disk ({rd_sz} bytes) at {RD_PA:#x}\\r\\n"
msg_fb_ok:   .asciz "[pectin:boot] VideoCore HDMI framebuffer active\\r\\n"
msg_jump:    .asciz "[pectin:boot] Entering EL2 at {EL2_PA:#x}\\r\\n"
msg_fdt_ok:  .asciz "[pectin:boot] Firmware device tree recorded for startup drive selection\\r\\n"
msg_nvram:   .asciz "[pectin:boot] NVRAM loaded from BOOT\\r\\n"
msg_tb_24:   .asciz "[pectin:boot] System counter 24 MHz (Apple timebase)\\r\\n"
msg_tb_other: .asciz "[pectin:boot] System counter is not 24 MHz: DT follows CNTFRQ_EL0 (Swift sleeps need the 24 MHz armstub)\\r\\n"
msg_panic_log: .asciz "[pectin:boot] Kept the panic log for macOS\\r\\n"
msg_fdt_none: .asciz "[pectin:boot] No firmware device tree in x0 (startup drive by rd= order)\\r\\n"
msg_dram_2g:  .asciz "[pectin:boot] Dynamic DRAM: 2 GB configured from OTP board rev\\r\\n"
msg_dram_4g:  .asciz "[pectin:boot] Dynamic DRAM: 4 GB configured from OTP board rev\\r\\n"
msg_dram_8g:  .asciz "[pectin:boot] Dynamic DRAM: 8 GB configured from OTP board rev\\r\\n"
msg_dram_16g: .asciz "[pectin:boot] Dynamic DRAM: 16 GB configured from OTP board rev\\r\\n"

.balign 4
serial_suffix: .asciz "{arguments.serial_suffix.decode()}"
.balign 4
splash_rle:
    .incbin "splash.bin"
    .balign 16
    .space 4096
console_stack_top:
"""
    with tempfile.TemporaryDirectory() as td:
        (Path(td) / "splash.bin").write_bytes(splash_blob or bytes(8))
        s_file = Path(td) / "stage1.S"
        elf_file = Path(td) / "stage1.elf"
        bin_file = Path(td) / "stage1.bin"
        s_file.write_text(asm)
        ld_s1 = Path(td) / "s1.ld"
        ld_s1.write_text("ENTRY(_start) SECTIONS { . = 0x80000; .text : { *(.text.boot) *(.text*) *(.rodata*) } }")
        root = SRC.parents[1]
        helpers = []
        for name in ("console", "nvram"):
            helpers.append(str(Path(td) / f"{name}.o"))
            subprocess.run(["clang++", "--target=aarch64-none-elf", "-std=c++20", "-Oz",
                            "-ffreestanding", "-nostdinc++", "-fno-exceptions", "-fno-rtti",
                            "-mstrict-align", "-mgeneral-regs-only", "-fno-stack-protector",
                            "-I", root / "drivers/wifi", "-I", root / "platform/bcm2712", "-I", root / "drivers/nvram",
                            "-c", SRC / f"{name}.cpp", "-o", helpers[-1]], check=True)
        subprocess.run([
            "aarch64-elf-gcc", "-ffreestanding", "-nostdlib",
            "-Wl,-T," + str(ld_s1), str(s_file), *helpers, "-o", str(elf_file)
        ], cwd=td, check=True)
        subprocess.run(["aarch64-elf-objcopy", "-O", "binary", str(elf_file), str(bin_file)], check=True)
        stage1_blob = bin_file.read_bytes()

    layout.write(args.out, stage1_blob)
    ram_desc = "dynamic 2/4/8/16 GB from OTP at boot" if (args.pi5_identity and args.dynamic_ram) else (
        "installed DRAM from OTP board rev at boot" if args.pi5_identity else "disabled")
    print(f"[pectin:pack] Packed {args.out} ({layout.size / (1024*1024):.2f} MiB) | MEM={managed_mem / (1 << 30):.2f} GiB fallback @ {hex(PHYS_BASE)} ({ram_desc}) | RD={rd_sz >> 20} MiB")

if __name__ == "__main__":
    main()

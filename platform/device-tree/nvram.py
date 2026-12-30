"""Empty NVRAM in Apple's CHRP layout, for /chosen/nvram-proxy-data and BOOT/nvram.bin.

Run it with a path to create the file on an existing drive. It never replaces one.

Layout follows xnu iokit/Kernel/IONVRAMCHRPHandler.cpp:

  0x0000  apple_nvram_header: chrp{sig 0x5a, cksum, len=2, "nvram"|"2nvram"},
          adler32(buf[20:]), generation, pad[8]
  0x0020  CHRP "common"|"2common" partition up to common_end
  common_end  CHRP "system"|"2system" partition up to bank_size
"""
from __future__ import annotations

from pathlib import Path
import struct
import sys
from dataclasses import dataclass


@dataclass
class NVRAMBootSpec:
    format: str = "chrp-v2"
    bank_size: int = 0x4000
    bank_count: int = 2  # as on a Mac, so that a power loss while writing leaves the other one
    common_end: int = 0x2000


def _chrp_cksum(hdr: bytes) -> int:
    s = hdr[0] + sum(hdr[2:16])
    while s > 0xFF:
        s = (s & 0xFF) + (s >> 8)
    return s


def _chrp_header(sig: int, length: int, name: str) -> bytearray:
    assert length % 16 == 0
    h = bytearray(struct.pack("<BBH12s", sig, 0, length // 16, name.encode()))
    h[1] = _chrp_cksum(h)
    return h


def _adler32(buf: bytes) -> int:
    lo, hi = 1, 0
    for b in buf:
        lo = (lo + b) % 65521
        hi = (hi + lo) % 65521
    return (hi << 16) | lo


def empty_bank(spec: NVRAMBootSpec, generation: int = 1) -> bytes:
    v2 = spec.format == "chrp-v2"
    pre = "2" if v2 else ""
    size, cend = spec.bank_size, spec.common_end
    assert 0x20 < cend < size and cend % 16 == 0 and size % 16 == 0
    buf = bytearray(size)
    buf[0:16] = _chrp_header(0x5A, 0x20, pre + "nvram")
    struct.pack_into("<I", buf, 20, generation)
    buf[0x20:0x30] = _chrp_header(0x70, cend - 0x20, pre + "common")
    buf[cend:cend + 16] = _chrp_header(0x70, size - cend, pre + "system")
    struct.pack_into("<I", buf, 16, _adler32(bytes(buf[20:])))
    return bytes(buf)


def empty_banks(spec: NVRAMBootSpec = NVRAMBootSpec()) -> bytes:
    """All banks as they are before macOS writes: one empty, the rest blank."""
    return empty_bank(spec).ljust(spec.bank_size * spec.bank_count, b"\0")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("usage: nvram.py /Volumes/BOOT/nvram.bin")
    with Path(sys.argv[1]).open("xb") as file:
        file.write(empty_banks())

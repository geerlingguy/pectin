"""Compare the code signatures two kernel images trust: trust_diff.py OLD NEW. No device access."""
from pathlib import Path
import re
import struct
import sys


def trusted(path):
    image = Path(path).read_bytes()
    best = set()
    for match in re.finditer(re.escape(struct.pack("<III", 1, 8, 2)), image):
        start = match.start() + 32
        if start > len(image):
            continue
        count, = struct.unpack_from("<I", image, start - 4)
        end = start + count * 24
        if not count or end > len(image):
            continue
        records = [image[i:i + 24] for i in range(start, end, 24)]
        if records == sorted(set(records)) and count > len(best):
            best = {record[:20].hex() for record in records}
    if not best:
        raise SystemExit(f"{path}: no signature records")
    return best


old, new = (trusted(path) for path in sys.argv[1:3])
print(f"old {len(old):,} signatures, new {len(new):,}")
for label, only in (("missing from new", old - new), ("only in new", new - old)):
    print(f"{label}: {len(only)}")
    for cdhash in sorted(only)[:20]:
        print(" ", cdhash)

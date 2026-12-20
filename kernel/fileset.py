"""Mach-O fileset layout and fixed-width instruction processing."""
from struct import Struct

# macOS SDK mach-o/loader.h and mach/machine.h.
HEADER = Struct("<8I")
COMMAND = Struct("<II")
SEGMENT = Struct("<II16sQQQQiiII")
FILESET_ENTRY = Struct("<IIQQII")
SECTION = Struct("<16s16sQQI")
SECTION_SIZE = 80
LC_FILESET_ENTRY = 0x80000035
MH_MAGIC_64, MH_FILESET, LC_SEGMENT_64 = 0xFEEDFACF, 12, 0x19
ARM64, ARM64E, SUBTYPE_FLAGS = 0x0100000C, 2, 0xFF000000
READ_EXECUTE = 5


def load_commands(source, header=0):
    """Walk a Mach-O header and validate the extents of its load commands."""
    if header < 0 or header + HEADER.size > len(source):
        raise ValueError("Truncated Mach-O header")
    magic, _, _, _, count, table_bytes, _, _ = HEADER.unpack_from(source, header)
    if magic != MH_MAGIC_64:
        raise ValueError("Expected a 64-bit Mach-O")
    cursor = header + HEADER.size
    limit = cursor + table_bytes
    if limit > len(source) or count > table_bytes // COMMAND.size:
        raise ValueError("Invalid load command table")
    for _ in range(count):
        if cursor + COMMAND.size > limit:
            raise ValueError("Truncated load command")
        command, length = COMMAND.unpack_from(source, cursor)
        if length < COMMAND.size or length % 8 or cursor + length > limit:
            raise ValueError("Invalid load command length")
        if command == LC_SEGMENT_64:
            if length < SEGMENT.size:
                raise ValueError("Truncated segment command")
            sections = SEGMENT.unpack_from(source, cursor)[-2]
            if length != SEGMENT.size + sections * SECTION_SIZE:
                raise ValueError("Segment section count disagrees with command length")
        yield cursor, command, length
        cursor += length
    if cursor != limit:
        raise ValueError("Incomplete load command table")


def import_slots(source, bundle, base):
    """Read the GOTs of a single fileset member in a linear kernel image."""
    entries = []
    for pos, command, length in load_commands(source):
        if command != LC_FILESET_ENTRY:
            continue
        if length < FILESET_ENTRY.size:
            raise ValueError("Truncated fileset entry")
        _, _, _, offset, name, _ = FILESET_ENTRY.unpack_from(source, pos)
        end = source.find(b"\0", pos + name, pos + length)
        if name < FILESET_ENTRY.size or end < 0:
            raise ValueError("Invalid fileset entry name")
        if source[pos + name:end] == bundle.encode():
            entries.append(offset)
    if len(entries) != 1:
        raise ValueError(f"Expected one fileset entry for {bundle}, found {len(entries)}")
    slots = []
    for pos, command, length in load_commands(source, entries[0]):
        if command != LC_SEGMENT_64:
            continue
        for sec in range(pos + SEGMENT.size, pos + length, SECTION_SIZE):
            name, _, address, size, offset = SECTION.unpack_from(source, sec)
            if name.rstrip(b"\0") not in (b"__got", b"__auth_got"):
                continue
            if address != base + offset or offset % 8 or size % 8 or offset + size > len(source):
                raise ValueError(f"Invalid import section in {bundle}")
            slots.extend(range(address, address + size, 8))
    return slots


def executable_span(source):
    """Return the sole file-backed __TEXT_EXEC range in an arm64e fileset."""
    if len(source) < HEADER.size:
        raise ValueError("Truncated Mach-O header")
    magic, cpu, subtype, kind, _, table_bytes, _, _ = HEADER.unpack_from(source)
    if (magic, cpu, subtype & ~SUBTYPE_FLAGS, kind) != (MH_MAGIC_64, ARM64, ARM64E, MH_FILESET):
        raise ValueError("Expected a little-endian arm64e fileset")
    span = None
    for cursor, command, _ in load_commands(source):
        if command != LC_SEGMENT_64:
            continue
        _, _, name, _, vm_size, start, size, _, protection, _, _ = SEGMENT.unpack_from(source, cursor)
        if name.rstrip(b"\0") != b"__TEXT_EXEC":
            continue
        if span is not None:
            raise ValueError("Duplicate __TEXT_EXEC")
        if protection != READ_EXECUTE or start < HEADER.size + table_bytes or start % 4 or size % 4:
            raise ValueError("Invalid __TEXT_EXEC layout")
        if not 0 < size <= vm_size or start + size > len(source):
            raise ValueError("Invalid __TEXT_EXEC extent")
        span = slice(start, start + size)
    if span is None:
        raise ValueError("Missing __TEXT_EXEC")
    return span


def check_translation(source, result):
    """Bound the translator's writes using only the original image as authority."""
    if len(source) != len(result):
        raise ValueError("Translation changed the kernel file size")
    span = executable_span(source)
    with memoryview(source) as before, memoryview(result) as after:
        if before[:span.start] != after[:span.start] or before[span.stop:] != after[span.stop:]:
            raise ValueError("Translation changed bytes outside __TEXT_EXEC")
        if before[span] == after[span]:
            raise ValueError("Expected instruction changes in the 26B131 kernel")


def map_instructions(image, convert):
    """Supply a single immutable executable range and commit only a full result."""
    region = executable_span(image)
    source = bytes(image[region])
    converted = convert(source)
    if len(converted) != len(source):
        raise ValueError(f"Expected {len(source)} instruction bytes, received {len(converted)}")
    image[region] = converted

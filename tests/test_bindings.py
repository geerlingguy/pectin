"""Small non-linear segments exercise ABI validation without a kernelcache."""
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
import unittest

from kernel.interfaces import bindings as abi


BASE = abi.VIRT_BASE + 0x8000


def image(*methods):
    # Leave readable data after the segment so a scan into the next region
    # would find a false terminator.
    buf = bytearray(160 + 8 * len(methods))
    struct.pack_into("<8I", buf, 0, 0xFEEDFACF, 0x100000C, 0, 12, 1, 72, 0, 0)
    struct.pack_into("<II16s4Q", buf, 32, 0x19, 72, b"__DATA_CONST",
                     BASE, len(buf), 128, 16 + 8 * len(methods))
    struct.pack_into(f"<{len(methods)}Q", buf, 144, *methods)
    return bytes(buf)


class BindingTests(unittest.TestCase):
    def test_primary_table_formats(self):
        raw = image(0x8000000000000020, BASE + 24, 0)
        self.assertEqual(abi.vtable_slots(raw, BASE), [abi.VIRT_BASE + 32, BASE + 24])
        spans = abi.segments_of(raw)
        self.assertEqual(abi.file_offset_for(spans, BASE), 128)
        self.assertIsNone(abi.file_offset_for(spans, BASE + 40))

    def test_segment_boundary_and_prefix(self):
        raw = image(12, 24)
        self.assertEqual(abi.vtable_slots(raw, BASE, 2), [abi.VIRT_BASE + 12, abi.VIRT_BASE + 24])
        with self.assertRaisesRegex(ValueError, "terminator"):
            abi.vtable_slots(raw, BASE)
        for unmapped in (BASE - 8, BASE + 1, BASE + 24):
            with self.assertRaises(ValueError):
                abi.vtable_slots(raw, unmapped)

    def test_large_table(self):
        raw = image(*range(1, 685), 0)
        self.assertEqual(len(abi.vtable_slots(raw, BASE)), 684)

    def test_wrong_overload_and_wrong_count(self):
        spec = {"Table": {"count": 2, "methods": {"start": [1, "startWithOptions"]}}}
        symbols = {"Table": BASE, "start": BASE + 16, "startWithOptions": BASE + 32}
        abi.check_tables(image(BASE + 16, BASE + 32, 0), symbols, spec)
        with self.assertRaisesRegex(ValueError, "startWithOptions"):
            abi.check_tables(image(BASE + 32, BASE + 16, 0), symbols, spec)
        with self.assertRaisesRegex(ValueError, "expected 2"):
            abi.check_tables(image(BASE + 16, 0), symbols, spec)

    def test_trap_is_no_function(self):
        bti, brk, ret = 0xd503245f, 0xd4200020, 0xd65f03c0
        for words, trap in (((bti, brk), True), ((brk, ret), True), ((bti, ret), False), ((ret, brk), False)):
            raw = image(words[0] | words[1] << 32)
            spans = abi.segments_of(raw)
            if trap:
                with self.assertRaisesRegex(ValueError, "D1Ev"):
                    abi.check_code(raw, spans, "D1Ev", BASE + 16)
            else:
                abi.check_code(raw, spans, "D1Ev", BASE + 16)

    def test_invalid_contract(self):
        for name, index in (("bad", -1), ("bad", 1), ("kSlotDtorD0", 0)):
            with self.assertRaises(ValueError):
                abi.constants({"T": {"count": 1, "methods": {name: [index, "x"]}}})

    def test_wrong_image_writes_nothing(self):
        with TemporaryDirectory() as tmp:
            source, out = Path(tmp) / "image", Path(tmp) / "out"
            source.write_bytes(image(12, 0))
            with self.assertRaisesRegex(ValueError, "26B131"):
                abi.emit(out, source)
            self.assertFalse(out.exists())

    def test_compile_only_uses_release_dimensions(self):
        values = abi.constants(abi.PROFILE["tables"])
        self.assertEqual(values["kVtableSlotsIOMobileFramebufferLegacy"], 483)
        self.assertEqual(values["kSlotConfigureReport"], 137)
        self.assertEqual(values["kSlotUpdateReport"], 138)
        self.assertEqual(values["kSlotMdGetLength"], 62)
        self.assertEqual(values["kSlotMdGetPhysicalSegment"], 43)
        self.assertEqual(len(values), 191)
        stubs = abi.link_addresses(None)
        self.assertEqual(len(set(stubs.values())), len(stubs))
        for name, (_, real) in abi.PROFILE["private"].items():
            self.assertNotEqual(stubs[name], int(real, 16))

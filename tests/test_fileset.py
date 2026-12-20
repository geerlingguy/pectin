"""Synthetic filesets exercise the translation boundary without Apple media."""
import struct
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from kernel.fileset import check_translation, executable_span, import_slots, map_instructions
from kernel.translation import el1
from kernel.image import BootArguments, ImageLayout, output_file


def fixture():
    image = bytearray(256)
    # A non-segment command, one segment with a section, then another command.
    struct.pack_into("<8I", image, 0, 0xFEEDFACF, 0x100000C, 0xC0000002, 12, 3, 192, 0, 0)
    struct.pack_into("<II", image, 32, 0x1B, 24)
    struct.pack_into("<II16sQQQQiiII", image, 56, 0x19, 152, b"__TEXT_EXEC",
                     0x100000000, 32, 224, 16, 5, 5, 1, 0)
    struct.pack_into("<IIQ", image, 208, 0x2A, 16, 0)
    return image


class ImportSlots(unittest.TestCase):
    def test_member_and_section_bounds(self):
        image = bytearray(272)
        struct.pack_into("<8I", image, 0, 0xFEEDFACF, 0, 0, 12, 1, 40, 0, 0)
        struct.pack_into("<IIQQII8s", image, 32, 0x80000035, 40, 0x1048, 72, 32, 0, b"driver")
        struct.pack_into("<8I", image, 72, 0xFEEDFACF, 0, 0, 11, 1, 152, 0, 0)
        struct.pack_into("<II16sQQQQiiII", image, 104, 0x19, 152, b"__DATA", 0x1100, 16, 256, 16, 3, 3, 1, 0)
        for name in (b"__got", b"__auth_got"):
            struct.pack_into("<16s16sQQI", image, 176, name, b"__DATA", 0x1100, 16, 256)
            self.assertEqual(import_slots(image, "driver", 0x1000), [0x1100, 0x1108])
        with self.assertRaises(ValueError):
            import_slots(image, "missing", 0x1000)
        for offset, value in ((56, 41), (48, 260), (108, 72), (168, 2), (216, 15), (216, 24), (224, 248)):
            damaged = bytearray(image)
            struct.pack_into("<I", damaged, offset, value)
            with self.subTest(offset=offset, value=value), self.assertRaises(ValueError):
                import_slots(damaged, "driver", 0x1000)


class ControllerBindings(unittest.TestCase):
    def test_require_named_methods_and_retain_their_first_instruction(self):
        symbols = {"__ZN13AppleARMGICv219initSharedInterfaceEv": el1.VIRT_BASE,
                   "__ZN13AppleARMGICv219initBankedInterfaceEv": el1.VIRT_BASE + 12}
        sites = el1.interrupt_sites(symbols)
        self.assertEqual(len(sites), 6)
        pair = tuple(site for site in sites if site.handler.startswith("gic_configure_"))
        self.assertEqual([el1.off(s.address) for s in pair], [4, 16])
        image = struct.pack("<5I", 0xd503245f, 0xb940a808, 0, 0xd503245f, 0x52808008)
        el1.check_fresh(image, pair)
        for site in pair:
            changed = bytearray(image)
            changed[el1.off(site.address)] ^= 1
            with self.assertRaisesRegex(ValueError, site.handler):
                el1.check_fresh(changed, pair)
        for key in symbols:
            with self.assertRaisesRegex(ValueError, "Missing AppleARMGICv2"):
                el1.interrupt_sites({key: symbols[key]})
        with self.assertRaisesRegex(ValueError, "Overlapping"):
            el1.check_fresh(image, (pair[0], pair[0]))


class TranslationBoundary(unittest.TestCase):
    def test_instruction_walk_uses_only_original_segment_coordinates(self):
        image = fixture()
        struct.pack_into("<4I", image, 224, 8, 2, 8, 9)
        original = image.copy()
        def substitute(data):
            self.assertEqual(struct.unpack("<4I", data), (8, 2, 8, 9))
            return struct.pack("<4I", 3, 2, 3, 9)

        map_instructions(image, substitute)
        self.assertEqual(struct.unpack_from("<4I", image, 224), (3, 2, 3, 9))
        check_translation(original, image)

    def test_incomplete_or_expanded_output_never_changes_input(self):
        image = fixture()
        for size in (0, 15, 17, 32):
            with self.assertRaisesRegex(ValueError, "16 instruction bytes"):
                map_instructions(image, lambda data: bytes(size))
            self.assertEqual(image, fixture())

    def test_only_file_bytes_within_the_segment_may_change(self):
        source = fixture()
        self.assertEqual(executable_span(source), slice(224, 240))
        for offset in range(len(source)):
            with self.subTest(offset=offset):
                result = source.copy()
                result[offset] ^= 1
                if 224 <= offset < 240:
                    check_translation(source, result)
                else:
                    with self.assertRaisesRegex(ValueError, "outside"):
                        check_translation(source, result)

    def test_output_must_change_but_keep_its_size(self):
        source = fixture()
        for result in (source, source[:-1], source + b"x"):
            with self.assertRaises(ValueError):
                check_translation(source, result)

    def test_truncation(self):
        for size in range(240):
            with self.subTest(size=size), self.assertRaises(ValueError):
                executable_span(fixture()[:size])

    def test_reject_invalid_header_and_command_fields(self):
        for offset, values in {
            0: [0xCFFAEDFE], 4: [12], 8: [0], 12: [2],
            16: [2, 4, 0xFFFFFFFF], 20: [191, 200],
            36: [0, 23, 192], 60: [8, 144, 168], 64: [0],
            88: [12], 96: [212, 225, 252], 104: [0, 14, 36],
            116: [3, 7], 120: [0, 2], 212: [0, 24],
        }.items():
            for value in values:
                with self.subTest(offset=offset, value=value), self.assertRaises(ValueError):
                    image = fixture()
                    struct.pack_into("<I", image, offset, value)
                    executable_span(image)

    def test_duplicate_executable_segment(self):
        image = fixture()
        # Two sectionless segment commands in place of the original table.
        segment = image[56:128]
        struct.pack_into("<I", segment, 4, 72)
        struct.pack_into("<I", segment, 64, 0)
        struct.pack_into("<II", image, 16, 2, 144)
        image[32:176] = segment * 2
        with self.assertRaisesRegex(ValueError, "Duplicate"):
            executable_span(image)


class RuntimeImage(unittest.TestCase):
    def test_unaligned_and_empty_payloads(self):
        data = bytearray(b"z" * 65)
        layout = ImageLayout(64, 257, first=b"a", empty=b"", second=data)
        data.clear()
        self.assertEqual(layout.offset, {"first": 64, "empty": 128, "second": 128})
        with TemporaryDirectory() as root:
            target = Path(root) / "image"
            layout.write(target, b"start")
            self.assertEqual(target.read_bytes(), b"start".ljust(64, b"\0") +
                             b"a".ljust(64, b"\0") + (b"z" * 65).ljust(128, b"\0"))

    def test_reservations(self):
        for size in (0, 63, 65):
            with self.assertRaises(ValueError):
                ImageLayout(size, 256)
        with self.assertRaisesRegex(ValueError, "mailbox"):
            ImageLayout(64, 128, first=b"b")
        with TemporaryDirectory() as root:
            target = Path(root) / "image"
            for prefix in (b"", b"a" * 65):
                with self.assertRaises(ValueError):
                    ImageLayout(64, 129, first=b"a").write(target, prefix)
                self.assertFalse(target.exists())

    def test_interrupted_output_preserves_previous_file(self):
        with TemporaryDirectory() as root:
            target = Path(root) / "image"
            target.write_bytes(b"before")
            with self.assertRaises(OSError):
                with output_file(target) as stream:
                    stream.write(b"partial")
                    raise OSError("interrupted")
            self.assertEqual(target.read_bytes(), b"before")
            self.assertEqual(list(target.parent.iterdir()), [target])


class ImageAbiTests(unittest.TestCase):
    def boot(self, command):
        return BootArguments(0x10000, 0x2000, 0xa000, 0xb000, 0x3800,
                             0x9000, 4096, 1024, 768, 0x2800, 501, command)

    def arguments(self, command):
        return self.boot(command).encode()

    def test_runtime_serial_slot(self):
        command = b"x" * (1023 - len(b" serial=3"))
        boot = self.boot(command)
        data = bytearray(boot.encode())
        offset = boot.serial_slot()
        self.assertEqual(data[offset], 0)
        data[offset:offset+len(boot.serial_suffix)] = boot.serial_suffix
        self.assertEqual(data[0x6c:0x46c], command + b" serial=3\0")
        for bad in (command + b"x", b"-v serial=3", b"serial=0"):
            with self.assertRaises(ValueError):
                self.boot(bad).serial_slot()

    def test_keep_system_signature_enforcement(self):
        self.arguments(b"-v rd=disk0s3 label=amfi")
        for flag in (b"amfi", b"amfi_get_out_of_my_way=1", b"-amfi_test", b"AMFI=0"):
            with self.subTest(flag=flag), self.assertRaisesRegex(ValueError, "AMFI"):
                self.arguments(b"-v\t" + flag + b" rd=disk0s3")

    def test_argument_offsets(self):
        data = self.arguments(b"x"*1023)
        self.assertEqual(len(data), 4096)
        self.assertEqual(struct.unpack_from("<HHI", data), (2, 2, 0))
        self.assertEqual(struct.unpack_from("<4Q", data, 8), (0x10000, 0x2000, 0xa000, 0x3800))
        self.assertEqual(struct.unpack_from("<6Q", data, 40), (0x9000, 1, 4096, 1024, 768, 32))
        self.assertEqual(struct.unpack_from("<QI", data, 0x60), (0x10800, 501))
        self.assertEqual(data[0x6c:0x470], b"x"*1023 + bytes(5))
        self.assertEqual(struct.unpack_from("<QQ", data, 0x470), (0, 0xb000))
        self.assertFalse(any(data[0x480:]))
        for bad in (b"x"*1024, b"a\0b"):
            with self.assertRaises(ValueError):
                self.arguments(bad)

    def test_transfer_extent(self):
        layout = ImageLayout(64, 256, radio=bytes(65), optional=b"")
        self.assertEqual(layout.transfer("optional", 128, 128, clean=True), "")
        for first, last in ((0, 127), (1, 256), (-64, 128)):
            with self.assertRaises(ValueError):
                layout.transfer("radio", first, last)
        normal = layout.transfer("radio", 64, 192)
        self.assertIn("=0x80", normal)
        self.assertNotIn("cvac", normal)
        self.assertIn("cvac", layout.transfer("radio", 64, 192, clean=True))


if __name__ == "__main__":
    unittest.main()

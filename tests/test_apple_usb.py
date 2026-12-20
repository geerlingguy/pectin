"""Release-independent checks for the Apple USB adapter."""
from pathlib import Path
import struct
import sys
import unittest

from kernel.interfaces import apple_usb as usb

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "platform/device-tree"))
from appledt import DeviceTree
from usb_bridge import add_usb_bridge


class ImportTests(unittest.TestCase):
    def test_authenticated_and_plain_chains(self):
        for tags in (0x80110000, 0x00100000):
            image = bytearray(struct.pack("<4I", 32, tags, 36, tags))
            usb.redirect_import(image, [usb.VIRT_BASE, usb.VIRT_BASE + 8],
                                usb.VIRT_BASE + 32, usb.VIRT_BASE + 64)
            self.assertEqual(struct.unpack("<4I", image), (64, tags, 36, tags))

    def test_reject_ambiguous_missing_or_other_cache(self):
        for value in (32, 36, 1 << 30 | 32):
            image = bytearray(struct.pack("<2Q", value, value))
            before = bytes(image)
            with self.assertRaises(ValueError):
                usb.redirect_import(image, [usb.VIRT_BASE, usb.VIRT_BASE + 8],
                                    usb.VIRT_BASE + 32, usb.VIRT_BASE + 64)
            self.assertEqual(before, image)

    def test_callers_must_agree(self):
        symbols = dict(zip(usb.SET_SPEC_CALLERS, (usb.VIRT_BASE, usb.VIRT_BASE + 4)))
        agree = struct.pack("<II", 0x94000005, 0x94000004)
        self.assertEqual(usb.find_iodmacommand_set_specification(agree, symbols), usb.VIRT_BASE + 20)
        with self.assertRaises(RuntimeError):
            usb.find_iodmacommand_set_specification(agree[:4] * 2, symbols)


class BridgeTests(unittest.TestCase):
    def setUp(self):
        self.bus = "/device-tree/arm-io"
        self.gic = self.bus + "/gic"
        self.pci = self.bus + "/pcie"
        self.dt = DeviceTree(struct.pack("<II32sI12s", 1, 0, b"name", 12, b"device-tree"))
        self.dt.set(self.bus, "ranges", struct.pack("<3Q", 0, 1 << 36, 1 << 36))
        self.dt.set(self.gic, "reg", bytes(32))
        self.dt.set_u32(self.gic, "AAPL,phandle", 17)

    def test_bridge(self):
        add_usb_bridge(self.dt, 0x200000)
        dt = DeviceTree(self.dt.serialize())
        self.assertEqual(dt.get(self.pci, "reg"), dt.get(self.gic, "reg")[32:])
        self.assertEqual(dt.get(self.pci, "device-interrupt-parent"), dt.get(self.gic, "AAPL,phandle"))
        self.assertEqual(struct.unpack("<I3Q", dt.get(self.pci, "ranges")),
                         (0x02000000, 0x40000000, 0xc00200000, 0x200000))
        with self.assertRaises(ValueError):
            add_usb_bridge(self.dt, 0x200000)

    def test_invalid_frame_and_mapping(self):
        for address in (0, 1, 1 << 36):
            with self.assertRaises(ValueError):
                add_usb_bridge(self.dt, address)
        self.dt.set(self.gic, "reg", bytes(48))
        with self.assertRaises(ValueError):
            add_usb_bridge(self.dt, 0x200000)
        self.assertNotIn(self.pci, self.dt.nodes)

"""Device tree entry that starts Apple's AppleSMCSensorDispatcher."""
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "platform/device-tree"))
from appledt import DeviceTree
from heat_sensor import add_heat_sensor


class HeatSensorTests(unittest.TestCase):
    def test_entry(self):
        tree = DeviceTree(struct.pack("<II32sI12s", 1, 0, b"name", 12, b"device-tree"))
        tree.set("/device-tree/arm-io", "ranges", bytes(24))
        add_heat_sensor(tree)
        tree = DeviceTree(tree.serialize())
        node = "/device-tree/arm-io/smc-tempsensor"
        self.assertIn(node, tree.children["/device-tree/arm-io"])
        # The values of a Mac17,7 with 26B131.
        self.assertEqual(tree.get(node, "compatible"), b"smc-tempsensor\0")
        self.assertEqual(tree.get(node, "device_type"), b"smctempsensor\0")
        self.assertEqual(tree.get(node, "sensor"), b"mTPL")
        self.assertEqual(tree.get(node, "timerInterval"), struct.pack("<I", 1000))


if __name__ == "__main__":
    unittest.main()

"""USB bridge for the 26B131 virtual platform.

Adapted from Cam396/ProjectMalum (MIT), copyright (c) 2026 cam396.
See docs/apple-usb.md and third_party/licenses/cam396.txt.
"""
import struct


def add_usb_bridge(tree, frame_pa):
    bus = "/device-tree/arm-io"
    gic = bus + "/gic"
    bridge = bus + "/pcie"
    alias = 1 << 37
    size = 1 << 36
    if not 0 < frame_pa < size or frame_pa % 4096:
        raise ValueError("Invalid USB MSI frame")
    if bridge in tree.nodes:
        raise ValueError("Duplicate USB bridge")
    ranges = tree.get(bus, "ranges")
    reg = tree.get(gic, "reg")
    parent = tree.get(gic, "AAPL,phandle")
    if ranges != struct.pack("<3Q", 0, size, size) or not reg or len(reg) != 32 or not parent:
        raise ValueError("Unexpected RP1 or GIC mapping")
    handle = max(struct.unpack("<I", props["AAPL,phandle"].value)[0]
                 for props in tree.nodes.values() if "AAPL,phandle" in props) + 1

    # Both the unused ECAM and GIC MSI region refer to the read-only
    # descriptor. Only the two RP1 xHCI BARs map actual device registers.
    frame = struct.pack("<QQ", alias + frame_pa, 4096)
    tree.set(bus, "ranges", ranges + struct.pack("<3Q", alias, 0, size))
    tree.set(gic, "reg", reg + frame)
    tree.put(bridge, "compatible", b"pcie,vmapple1\0")
    tree.put(bridge, "device_type", b"pci\0")
    tree.put_u32(bridge, "AAPL,phandle", handle)
    tree.put_u32(bridge, "#address-cells", 3)
    tree.put_u32(bridge, "#size-cells", 2)
    tree.put(bridge, "reg", frame)
    tree.put(bridge, "ranges", struct.pack("<I3Q", 0x02000000, 0x40000000, 0xc00200000, 0x200000))
    tree.put(bridge, "bus-range", struct.pack("<II", 0, 8))
    tree.put(bridge, "dev-range", struct.pack("<II", 0, 255))
    tree.put_u32(bridge, "interrupt-base", 0x40)
    tree.put_u32(bridge, "msi-frame-index", 2)
    tree.put(bridge, "device-interrupt-parent", parent)

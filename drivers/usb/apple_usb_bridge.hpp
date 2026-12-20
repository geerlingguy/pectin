#pragma once
/* Adapted from Cam396/ProjectMalum (MIT), copyright (c) 2026 cam396.
 * See docs/apple-usb.md and third_party/licenses/cam396.txt. */
#include <stdint.h>

namespace pectin::apple_usb {
constexpr uint16_t kVendorRaspberryPi = 0x1de4u;
constexpr uint16_t kDeviceRp1 = 0x0001u;

/* The bridge `ranges` window (platform/device-tree/usb_bridge.py): PCI 0x40000000 + 2 MiB -> RP1
 * 0x1c00200000. */
constexpr uint32_t kPciWindow = 0x40000000u;
constexpr uint32_t kBarSize = 0x100000u;
constexpr uint32_t kFunctions = 2u;

struct ConfigSpace {
    uint8_t b[256];
};

constexpr void put16(ConfigSpace &c, uint32_t off, uint16_t v) {
    c.b[off] = static_cast<uint8_t>(v);
    c.b[off + 1u] = static_cast<uint8_t>(v >> 8);
}

constexpr ConfigSpace make_config() {
    ConfigSpace c{};
    put16(c, 0x00u, kVendorRaspberryPi);
    put16(c, 0x02u, kDeviceRp1);
    c.b[0x09u] = 0x30u; /* xHCI */
    c.b[0x0Au] = 0x03u; /* USB */
    c.b[0x0Bu] = 0x0Cu; /* serial bus */
    put16(c, 0x2Cu, kVendorRaspberryPi);
    put16(c, 0x2Eu, kDeviceRp1);
    c.b[0x3Du] = 1u;    /* INTA */
    c.b[0x60u] = 0x30u; /* SBRN: USB 3.0 */
    c.b[0x61u] = 0x20u; /* FLADJ default */
    return c;
}

constexpr ConfigSpace make_write_mask() {
    ConfigSpace m{};
    m.b[0x04u] = 0x46u; /* memory space, bus master, parity error response */
    m.b[0x05u] = 0x05u; /* SERR, INTx disable */
    m.b[0x0Cu] = 0xFFu;
    m.b[0x0Du] = 0xFFu;
    m.b[0x12u] = 0xF0u; /* BAR0: 32-bit non-prefetchable memory, 1 MiB */
    m.b[0x13u] = 0xFFu;
    m.b[0x3Cu] = 0xFFu;
    m.b[0x61u] = 0x3Fu;
    return m;
}

constexpr ConfigSpace kWriteMask = make_write_mask();
// BAR allocation order is chosen by IOPCIFamily. Resolve the physical
// controller from the assigned address, never from enumeration order.
struct Bridge {
    ConfigSpace functions[kFunctions] = {make_config(), make_config()};

    struct Address {
        uint32_t bus, dev, fn, reg;
    };

    static constexpr Address decode(uint32_t space, uint32_t offset) {
        return {(space >> 16) & 0xFFu, (space >> 11) & 0x1Fu, (space >> 8) & 0x7u,
                ((space >> 16) & 0xF00u) | (offset & 0xFFu)};
    }

    ConfigSpace *function_at(const Address &a) {
        if (a.bus != 0u || a.fn != 0u || a.dev >= kFunctions) return nullptr;
        return &functions[a.dev];
    }

    static uint32_t cfg_get(const ConfigSpace &c, uint32_t reg, uint32_t width) {
        uint32_t v = 0u;
        for (uint32_t i = 0; i < width; ++i) v |= static_cast<uint32_t>(c.b[reg + i]) << (8u * i);
        return v;
    }

    uint32_t read(uint32_t space, uint32_t offset, uint32_t width) {
        const Address a = decode(space, offset);
        const ConfigSpace *c = function_at(a);
        if (!c) return width == 4u ? 0xFFFFFFFFu : ((1u << (8u * width)) - 1u);
        if (a.reg + width > sizeof(c->b)) return 0u; /* no extended capabilities */
        return cfg_get(*c, a.reg, width);
    }

    void write(uint32_t space, uint32_t offset, uint32_t width, uint32_t value) {
        const Address a = decode(space, offset);
        ConfigSpace *c = function_at(a);
        if (!c || a.reg + width > sizeof(c->b)) return;
        for (uint32_t i = 0; i < width; ++i) {
            const uint8_t m = kWriteMask.b[a.reg + i];
            const uint8_t v = static_cast<uint8_t>(value >> (8u * i));
            c->b[a.reg + i] = static_cast<uint8_t>((c->b[a.reg + i] & ~m) | (v & m));
        }
    }

    int controller(unsigned device) const {
        if (device >= kFunctions) return -1;
        const auto bar = cfg_get(functions[device], 0x10, 4);
        if (bar < kPciWindow || bar >= kPciWindow + kFunctions * kBarSize) return -1;
        return static_cast<int>((bar - kPciWindow) / kBarSize);
    }
};

} // namespace pectin::apple_usb

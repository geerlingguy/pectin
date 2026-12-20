#pragma once
#include "pcie.hpp"

namespace pectin {
struct IOLock;
}

namespace pectin::rp1 {

namespace pci {
constexpr uint32_t defaultBuses = 0x10100;
constexpr unsigned commandStatus = 0x04, bar0 = 0x10, bar1 = 0x14, capabilities = 0x34;
constexpr uint32_t barAddress = ~15u, hasCapabilities = 1u << 20;
constexpr unsigned msixId = 0x11, msixTable = 0x04;
constexpr uint32_t msixEnabled = 1u << 31, msixFunctionMask = 1u << 30;
constexpr uint32_t msixSizeMask = 0x7ff;
} // namespace pci

// PCI matching and BSD root discovery can run concurrently. Hold the
// configuration lock during selector changes. Firmware may have left the
// secondary bus unnumbered. Restore both selectors after configuration cycles.
template <class Registers> struct Access {
    Registers &host;
    const uint32_t buses, index;
    explicit Access(Registers &h)
        : host(h), buses(h.rd32(platform::kPcieBusNumbers)), index(h.rd32(platform::kPcieExtCfgIndex)) {
        if (!buses) host.wr32(platform::kPcieBusNumbers, pci::defaultBuses);
        const auto bus = buses ? (buses >> 8) & 255 : 1;
        host.wr32(platform::kPcieExtCfgIndex, bus << 20);
    }
    ~Access() {
        host.wr32(platform::kPcieExtCfgIndex, index);
        if (!buses) host.wr32(platform::kPcieBusNumbers, 0);
    }
    uint32_t read(unsigned off) { return host.rd32(platform::kPcieExtCfgData + off); }
    void write(unsigned off, uint32_t value) { host.wr32(platform::kPcieExtCfgData + off, value); }
    bool ready() { return read(0) == 0x00011de4 && (read(pci::commandStatus) & 6) == 6; }
    unsigned msix() {
        if (!ready() || !(read(pci::commandStatus) & pci::hasCapabilities)) return 0;
        unsigned p = read(pci::capabilities) & 0xfc;
        for (unsigned n = 0; p >= 64 && n < 48; ++n) {
            const auto v = read(p);
            if ((v & 0xff) == pci::msixId) return p;
            p = (v >> 8) & 0xfc;
        }
        return 0;
    }
};

struct Endpoint {
    uint64_t base;
    uint32_t id, classRevision, subsystem;
    uint16_t link;
};

IOLock *configuration_lock() noexcept;
Endpoint acquire() noexcept;

template <class Registers> Endpoint discover(Registers &host) {
    if ((host.rd32(platform::kPcieMiscPcieStatus) & platform::kPcieLinkReady) != platform::kPcieLinkReady)
        return {};
    const auto buses = host.rd32(platform::kPcieBusNumbers);
    const auto secondary = (buses >> 8) & 255;
    if (buses && (!secondary || secondary > ((buses >> 16) & 255))) return {};
    Access device(host);
    if (!device.ready()) return {};

    // WIN0 maps a PCI address range to inclusive CPU megabyte limits.
    // Validate the entire 4 MiB peripheral window before touching any device.
    const auto limits = host.rd32(platform::kPcieWin0BaseLimit);
    const uint64_t first = ((host.rd32(platform::kPcieWin0BaseHi) & 255) << 12) | ((limits >> 4) & 4095);
    const uint64_t last = ((host.rd32(platform::kPcieWin0LimitHi) & 255) << 12) | (limits >> 20);
    const uint64_t pciBase =
        (uint64_t(host.rd32(platform::kPcieWin0PciHi)) << 32) | host.rd32(platform::kPcieWin0PciLo);
    const uint32_t reg = device.read(pci::bar1);
    const uint64_t bar = reg & pci::barAddress;
    if ((reg & 7) || !first || last < first + 3 || bar < pciBase ||
        bar - pciBase > ((last - first - 3) << 20) || ((bar - pciBase) & 0x3fffff))
        return {};
    const auto identity = device.read(8);
    if (identity == UINT32_MAX) return {};
    return {(first << 20) + (bar - pciBase), device.read(0), identity, device.read(0x2c),
            uint16_t(host.rd32(0xbc) >> 16)};
}
} // namespace pectin::rp1

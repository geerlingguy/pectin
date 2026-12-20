#pragma once

#include <stdint.h>

namespace pectin::platform {

// PCIe1 connects the external lane. PCIe2 serves RP1. Their 64 GiB DMA
// windows have the same bus address on Pi 5, Pi 5 D0, CM5 and CM5 Lite.
constexpr uint64_t kPcie1RcBase = 0x10'0011'0000;
constexpr uint64_t kPcie2RcBase = 0x10'0012'0000;
constexpr uint64_t kPcie1MemBase = 0x1b'0000'0000;
constexpr uint32_t kPcieExtCfgData = 0x8000;
constexpr uint32_t kPcieExtCfgIndex = 0x9000;
constexpr uint32_t kPcieMiscCtrl = 0x4008;
constexpr uint32_t kPcieMiscPcieStatus = 0x4068;
constexpr uint32_t kPcieLinkReady = 0x30;
constexpr uint32_t kPcieBusNumbers = 0x18;
constexpr uint32_t kPcieWin0PciLo = 0x400c;
constexpr uint32_t kPcieWin0PciHi = 0x4010;
constexpr uint32_t kPcieWin0BaseLimit = 0x4070;
constexpr uint32_t kPcieWin0BaseHi = 0x4080;
constexpr uint32_t kPcieWin0LimitHi = 0x4084;

namespace pcie {

constexpr uint64_t dma_base = uint64_t{1} << 36;

// Link speed limit for PCIe1, from the firmware device tree. The Pi 5 tree
// sets max-link-speed = <2> on pcie@1000110000, and config.txt changes it
// with dtparam=pciex1_gen=<1..3>. BCM2712 supports up to Gen 3.
constexpr uint32_t default_link_speed = 2;
constexpr uint32_t max_link_speed = 3;

constexpr uint32_t link_speed_limit(const uint8_t *cell, uint32_t size) noexcept {
    if (!cell || size != 4) return default_link_speed;
    const uint32_t value = (uint32_t(cell[0]) << 24) | (uint32_t(cell[1]) << 16) |
                           (uint32_t(cell[2]) << 8) | cell[3];
    return value >= 1 && value <= max_link_speed ? value : default_link_speed;
}

// Encode an inbound window from its bus address, CPU address and size.
// BAR2 predates the extra windows and has only a low remap register.
// BAR4..7 use consecutive 64-bit configuration and remap register pairs.
struct Window {
    unsigned bar;
    uint64_t bus;
    uint64_t host;
    unsigned log2_size;

    constexpr uint32_t config() const noexcept {
        return bar == 2 ? 0x4034 : 0x40d4 + 8 * (bar - 4);
    }
    constexpr uint32_t remap() const noexcept {
        return bar == 2 ? 0x40b4 : 0x410c + 8 * (bar - 4);
    }

    template<class Registers>
    void program(Registers &regs) const noexcept {
        regs.wr32(config(), uint32_t(bus) | (log2_size - 15));
        regs.wr32(config() + 4, uint32_t(bus >> 32));
        if (bar != 2) regs.wr32(remap() + 4, uint32_t(host >> 32));
        // Bit zero makes the mapping live. Write it last.
        regs.wr32(remap(), uint32_t(host) | 1);
    }
};

template<class Registers>
void inbound(Registers &regs) noexcept {
    constexpr uint32_t memory_and_bus_master = 6;
    const auto command = regs.rd32(4);
    if ((command & memory_and_bus_master) != memory_and_bus_master)
        regs.wr32(4, command | memory_and_bus_master);

    // Share the memory controller with firmware. Leave larger SCB0
    // apertures in place and preserve unrelated controller settings.
    constexpr uint32_t access = 1u << 12;
    constexpr uint32_t minimum = 19u << 27;
    const uint32_t control = regs.rd32(kPcieMiscCtrl) | access;
    regs.wr32(kPcieMiscCtrl, control >= minimum ? control : (control & 0x07ffffff) | minimum);

    Window{2, 0, 0, 31}.program(regs);
    Window{4, dma_base, 0, 36}.program(regs);
    Window{5, 0x1'0000'0000, 0x1'0000'0000, 32}.program(regs);
    Window{6, 0xc000'0000, 0xc000'0000, 30}.program(regs);
}

} // namespace pcie

constexpr uint64_t phys_to_bcm2712_dma(uint64_t physical) noexcept {
    return pcie::dma_base | physical;
}

constexpr uint64_t phys_to_rp1_dma(uint64_t physical) noexcept {
    return phys_to_bcm2712_dma(physical);
}

} // namespace pectin::platform

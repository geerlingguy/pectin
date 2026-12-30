#pragma once
#include "pcie.hpp"

namespace pectin::rp1::msi {
constexpr unsigned usb0 = 31, usb1 = 36, usbLines = 4;
// RP1 source of the Ethernet controller, and its vector on /arm-io/rp1-msi.
constexpr unsigned eth = 6, ethVector = 6;
// PCIe1's first MIP1 vector. MIP1 hands vectors 8 to 15 to GIC SPIs 255 to 262
// (msi-ranges base 247 plus brcm,msi-offset 8), and the MSI data is the vector.
constexpr unsigned nvmeVector = 8, nvmeIntid = 32 + 247 + nvmeVector;
constexpr unsigned intid(unsigned vector) { return 160 + vector; }
enum class Trigger { edge, level };

bool prepare(uint64_t base);
bool enabled();
bool route(unsigned line, unsigned vector, Trigger trigger, unsigned lines = 1);
void acknowledge(unsigned line);

// The PCIe inbound window and every MSI-X entry use the same MIP0 address.
// PCIe1 sends the same address to MIP1 through its own window.
constexpr uint64_t messageAddress = 0xff'ffff'f000;
constexpr uint64_t mipBase = 0x10'0013'0000, mip1Base = 0x10'0013'1000;
constexpr uint32_t mipSize = 0xc0;
constexpr unsigned vectorCount = 64;

// BAR7 maps the 4 KiB MSI page. BCM2712 uses a special size code
// for this aperture. Set the enable bit last, after both high words.
template <class IO> bool map_message_window(IO &host, uint64_t mip = mipBase) {
    const platform::pcie::Window page{7, messageAddress, mip, 12};
    const unsigned configLo = page.config(), configHi = configLo + 4;
    const unsigned remapLo = page.remap(), remapHi = remapLo + 4;
    constexpr uint32_t size4K = 0x1c, remapEnable = 1;
    const uint32_t config = uint32_t(page.bus) | size4K;
    const uint32_t remap = uint32_t(page.host) | remapEnable;
    if (host.rd32(configLo) || host.rd32(configHi) || host.rd32(remapLo) || host.rd32(remapHi)) return false;
    host.wr32(configHi, page.bus >> 32);
    host.wr32(configLo, config);
    host.wr32(remapHi, page.host >> 32);
    host.wr32(remapLo, remap);
    return host.rd32(configLo) == config && host.rd32(configHi) == page.bus >> 32 &&
           host.rd32(remapHi) == page.host >> 32 && host.rd32(remapLo) == remap;
}

namespace msix {
constexpr unsigned stride = 16, addressLo = 0, addressHi = 4, data = 8, vectorControl = 12;
constexpr uint32_t masked = 1;
constexpr unsigned control(unsigned line) { return stride * line + vectorControl; }
} // namespace msix

namespace apbs {
constexpr unsigned set = 0x800, clear = 0xc00;
constexpr unsigned config(unsigned line) { return 0x08 + 4 * line; }
constexpr uint32_t enable = 1, iack = 1u << 2, iackEnable = 1u << 3;
} // namespace apbs

namespace mip0 {
constexpr unsigned hostConfig = 0x20, hostMask = 0x40, vpuMask = 0x60;
constexpr unsigned bankStride = 0x10, bankWidth = 32;
} // namespace mip0

// Each controller shares one GIC vector across its event rings. Enable
// RP1 sources only after every MSI-X entry has accepted the new route.
template <class IO>
bool program(IO &table, IO &bridge, IO &mip, unsigned entries, unsigned line, unsigned vector,
             Trigger trigger, unsigned lines = 1) {
    if (!lines || lines > entries || line > entries - lines || vector >= vectorCount) return false;
    for (unsigned i = line; i < line + lines; ++i) {
        if (!(table.rd32(msix::control(i)) & msix::masked) || (bridge.rd32(apbs::config(i)) & apbs::enable))
            return false;
    }
    const unsigned bank = (vector / mip0::bankWidth) * mip0::bankStride;
    const uint32_t mask = 1u << (vector % mip0::bankWidth);
    mip.wr32(mip0::vpuMask + bank, mip.rd32(mip0::vpuMask + bank) | mask);
    mip.wr32(mip0::hostConfig + bank, mip.rd32(mip0::hostConfig + bank) | mask);
    mip.wr32(mip0::hostMask + bank, mip.rd32(mip0::hostMask + bank) & ~mask);

    for (unsigned i = line; i < line + lines; ++i) {
        const unsigned offset = msix::stride * i;
        table.wr32(offset + msix::addressLo, uint32_t(messageAddress));
        table.wr32(offset + msix::addressHi, uint32_t(messageAddress >> 32));
        table.wr32(offset + msix::data, vector);
        if (trigger == Trigger::edge) bridge.wr32(apbs::clear + apbs::config(i), apbs::iackEnable);
        table.wr32(msix::control(i), 0);
        if (table.rd32(msix::control(i)) & msix::masked) {
            for (unsigned j = line; j <= i; ++j) table.wr32(msix::control(j), msix::masked);
            return false;
        }
    }
    const auto flags = apbs::enable | (trigger == Trigger::level ? apbs::iackEnable : 0);
    for (unsigned i = line; i < line + lines; ++i) bridge.wr32(apbs::set + apbs::config(i), flags);
    return true;
}
} // namespace pectin::rp1::msi

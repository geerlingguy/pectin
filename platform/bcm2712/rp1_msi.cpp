#include "header_config.hpp"
#include "platform.hpp"
#include "rp1.hpp"
#include "rp1_endpoint.hpp"
#include "rp1_msi.hpp"

namespace pectin::rp1::msi {
namespace {
constexpr unsigned tableOffset = 0x410000, apbsOffset = 0x108000;
constexpr uint64_t spiRelaySet = 0x77770008;
constinit MmioRegion bridge, table, mip;
unsigned count;
uint64_t active;
uint64_t window;
} // namespace

bool prepare(uint64_t base) {
    auto *lock = configuration_lock();
    if (!base || !lock) return false;
    platform::ScopedIoLock held(lock);
    if (count) return window == base;
    MmioRegion host;
    if (!host.map(platform::kPcie2RcBase, 0x10000) ||
        (host.rd32(platform::kPcieMiscPcieStatus) & platform::kPcieLinkReady) != platform::kPcieLinkReady)
        return false;
    const auto buses = host.rd32(platform::kPcieBusNumbers);
    if (buses && buses != pci::defaultBuses) return false;
    rp1::Access endpoint(host);
    const auto cap = endpoint.msix();
    if (!cap) return false;
    const auto control = endpoint.read(cap);
    if ((control & (pci::msixEnabled | pci::msixFunctionMask)) || endpoint.read(cap + pci::msixTable))
        return false;
    const unsigned entries = ((control >> 16) & pci::msixSizeMask) + 1;
    const auto bar0 = endpoint.read(pci::bar0) & pci::barAddress;
    const auto bar1 = endpoint.read(pci::bar1) & pci::barAddress;
    if (entries <= header::source(5) || entries > vectorCount ||
        bar1 != host.rd32(platform::kPcieWin0PciLo) || host.rd32(platform::kPcieWin0PciHi) ||
        bar0 - bar1 != tableOffset || (host.rd32(platform::kPcieWin0BaseLimit) >> 20) < (tableOffset >> 20) ||
        !table.map(base + tableOffset, 0x1000) || !bridge.map(base + apbsOffset, 0x1000) ||
        !mip.map(mipBase, mipSize))
        return false;
    for (unsigned i = 0; i < entries; ++i)
        if (bridge.rd32(apbs::config(i)) & apbs::enable) return false;
    if (!map_message_window(host)) return false;
    for (unsigned i = 0; i < entries; ++i) table.wr32(msix::control(i), msix::masked);
    if (!(table.rd32(msix::control(0)) & msix::masked)) return false;
    endpoint.write(cap, endpoint.read(cap) | pci::msixEnabled);
    if (!(endpoint.read(cap) & pci::msixEnabled)) return false;
    window = base;
    count = entries;
    if (auto *device = provider()) kpi_IORegistryEntry_setPropBool(device, "IOPCIMSIMode", true);
    return true;
}

bool enabled() {
    auto *lock = configuration_lock();
    if (!lock) return false;
    platform::ScopedIoLock held(lock);
    return count != 0;
}

bool route(unsigned line, unsigned vector, Trigger trigger, unsigned lines) {
    auto *lock = configuration_lock();
    if (!lock) return false;
    platform::ScopedIoLock held(lock);
    if (line >= count || vector >= vectorCount || (active & (1ull << vector))) return false;
    const auto relay = [vector](bool enabled) {
        register uint64_t call __asm__("x0") = spiRelaySet;
        register uint64_t id __asm__("x1") = intid(vector);
        register uint64_t on __asm__("x2") = enabled;
        __asm__ volatile("hvc #0" : "+r"(call) : "r"(id), "r"(on) : "memory");
        return call == 0;
    };
    if (!relay(true)) return false;
    if (!program(table, bridge, mip, count, line, vector, trigger, lines)) {
        relay(false);
        return false;
    }
    active |= 1ull << vector;
    return true;
}

void acknowledge(unsigned line) { bridge.wr32(apbs::set + apbs::config(line), apbs::iack); }
} // namespace pectin::rp1::msi

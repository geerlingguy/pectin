#pragma once
#include <stdint.h>

namespace pectin::xhci::host {

// xHCI 1.1 section 5.3. MaxIntrs limits the RP1 sources to route.
struct Capabilities {
    uint32_t operational, version, synopsys, runtime, interrupters;
    bool valid() const { return operational >= 0x20 && operational <= 0x80 && version && version != 0xffff; }
    bool dwc3() const {
        const auto family = synopsys >> 16;
        return family == 0x5533 || family == 0x3331;
    }
};

template <class IO> Capabilities probe(IO &io) {
    const auto first = io.rd32(0);
    Capabilities caps{};
    caps.operational = first & 255;
    caps.version = first >> 16;
    if (!caps.valid()) return caps;

    // DWC3 global block. Silicon IDs for USB 3.0 and 3.1 share the
    // host direction, burst enables and RP1 AXI pipeline limit.
    caps.synopsys = io.rd32(0xc120);
    if (caps.dwc3()) {
        const auto set = [&](uint32_t reg, uint32_t mask, uint32_t bits) {
            io.wr32(reg, (io.rd32(reg) & ~mask) | bits);
        };
        set(0xc110, 3 << 12, 1 << 12);
        set(0xc100, 255, 0x0e);
        set(0xc104, 15 << 8, 8 << 8);
    }

    caps.runtime = io.rd32(0x18) & ~31u;
    caps.interrupters = (io.rd32(4) >> 8) & 0x7ff;
    return caps;
}

template <class IO, class Delay> struct Controller {
    IO &io;
    const Capabilities &caps;
    Delay delay;

    static constexpr uint32_t run = 1, reset = 2, interrupts = 4;
    static constexpr uint32_t halted = 1, not_ready = 1 << 11;
    // xHCI 5.4.1 requires a halted controller before reset.
    bool prepareHandoff() const {
        const auto cmd = caps.operational;
        const auto previous = io.rd32(cmd);
        if (previous == ~0u || (previous & reset) || (io.rd32(cmd + 4) & not_ready)) return false;
        constexpr unsigned systemErrorEnable = 1u << 3, wrapEventEnable = 1u << 10;
        io.wr32(cmd, previous & ~(run | interrupts | systemErrorEnable | wrapEventEnable));
        if (!wait(200, 100, [&] {
                const auto state = io.rd32(cmd + 4);
                return (state & (not_ready | halted)) == halted;
            }))
            return false;
        io.wr32(cmd, reset);
        return wait(500, 1000, [&] {
            return !(io.rd32(cmd) & reset) && (io.rd32(cmd + 4) & (not_ready | halted)) == halted;
        });
    }

  private:
    template <class Ready> bool wait(unsigned attempts, unsigned interval, Ready ready) const {
        for (unsigned i = 0; i < attempts; ++i) {
            if (ready()) return true;
            delay(interval);
        }
        return false;
    }
};

} // namespace pectin::xhci::host

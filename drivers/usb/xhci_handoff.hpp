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

// Core settings the board's device tree gives each DWC3 host (the
// snps,* binding). Zero or false leaves that field as the core reset it.
struct Tuning {
    uint8_t pipe_limit, tx_burst, tx_packets;
    bool rx_detect_p3_off, nak_fs, park_ss, park_hs, park_fsls;
};

template <class IO> Capabilities probe(IO &io, const Tuning &tuning = {}) {
    const auto first = io.rd32(0);
    Capabilities caps{};
    caps.operational = first & 255;
    caps.version = first >> 16;
    if (!caps.valid()) return caps;

    // DWC3 global block, written before the xHCI reset as the core
    // keeps it across HCRST. USB 3.0 cores (0x5533) and USB 3.1 cores
    // (0x3331) share the registers but not every field.
    caps.synopsys = io.rd32(0xc120);
    if (caps.dwc3()) {
        const auto set = [&](uint32_t reg, uint32_t mask, uint32_t bits) {
            io.wr32(reg, (io.rd32(reg) & ~mask) | bits);
        };
        const bool usb31 = caps.synopsys >> 16 == 0x3331;
        set(0xc110, 3 << 12, 1 << 12);          // GCTL: host port
        set(0xc100, 255, 0x0e);                 // GSBUSCFG0: INCR4/8/16 bursts
        // GSBUSCFG1 holds the number of AXI transfers in flight, minus one.
        if (tuning.pipe_limit && tuning.pipe_limit <= 16)
            set(0xc104, 15 << 8, uint32_t(tuning.pipe_limit - 1) << 8);
        // GUSB3PIPECTL0: no receiver detection while the PHY is in P3.
        if (tuning.rx_detect_p3_off) set(0xc2c0, 1u << 28, 1u << 28);
        // GUCTL1 park mode and FS/LS periodic NAK fields arrived in 2.50a.
        if (usb31 || (caps.synopsys & 0xffff) >= 0x250a) {
            const uint32_t guctl1 = (tuning.nak_fs ? 1u << 19 : 0) | (tuning.park_ss ? 1u << 17 : 0) |
                                    (tuning.park_hs ? 1u << 16 : 0) | (tuning.park_fsls ? 1u << 15 : 0);
            if (guctl1) set(0xc11c, guctl1, guctl1);
        }
        // GTXTHRCFG: start a transmit burst once this many packets are ready.
        if (tuning.tx_burst && tuning.tx_packets) {
            const uint32_t count = usb31 ? 31 : 15, burst = usb31 ? 31 : 255;
            const unsigned select = usb31 ? 26 : 29, packets = usb31 ? 21 : 24;
            if (tuning.tx_packets <= count && tuning.tx_burst <= burst)
                set(0xc108, 1u << select | count << packets | burst << 16,
                    1u << select | uint32_t(tuning.tx_packets) << packets | uint32_t(tuning.tx_burst) << 16);
        }
    }

    caps.runtime = io.rd32(0x18) & ~31u;
    caps.interrupters = (io.rd32(4) >> 8) & 0x7ff;
    return caps;
}

// Whether a device sent data on an interrupt endpoint, as keyboards and mice do. Disks use bulk endpoints.
// Endpoint context: xHCI 1.1 section 6.2.3, transfer event: 6.4.2.1.
inline bool device_report(const volatile uint32_t *context, const volatile uint32_t *event) {
    constexpr uint32_t interruptIn = 7, success = 1, shortPacket = 13;
    const uint32_t code = event[2] >> 24;
    return (context[1] >> 3 & 7) == interruptIn && (code == success || code == shortPacket);
}

// With this on, a running controller reports each wrap of its frame counter, about every two seconds.
template <class IO> void report_wraps(IO &io, uint32_t command, bool on) {
    constexpr uint32_t wrapEventEnable = 1u << 10;
    const auto previous = io.rd32(command);
    if (previous == ~0u) return;
    io.wr32(command, on ? previous | wrapEventEnable : previous & ~wrapEventEnable);
    (void)io.rd32(command);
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

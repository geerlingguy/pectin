#pragma once
#include "queue_memory.hpp"

// Wake on LAN. The steps follow macb_suspend, macb_resume and gem_wol_interrupt in Linux
// (drivers/net/ethernet/cadence/macb_main.c), the register names macb.h.
namespace pectin::eth::gem::wake {

constexpr uint32_t control = 0x00, transmit_status = 0x14, receive_status = 0x20, events = 0x24,
                   enable = 0x28, disable = 0x2c, mask = 0x30, filter = 0xb8;
constexpr uint32_t receiver = 1u << 2, management = 1u << 4;   // control
constexpr uint32_t magic_packet = 1u << 16;                    // filter
constexpr uint32_t matched = 1u << 28;                         // events, enable, disable

// Reads and clears what happened. Linux writes the bits back only on some GEMs. RP1 accepts both.
template<class Device>
uint32_t take_events(Device &port) {
    const uint32_t happened = port.rd32(events);
    if (happened) port.wr32(events, happened);
    return happened;
}

// Both engines are stopped. Only the receiver starts again. It finds no free buffer in the parked
// descriptor and drops each frame, so nothing is written to memory. Only a match interrupts.
template<class Device>
void arm(Device &port, uint64_t parked) {
    port.wr32(disable, ~0u);
    (void)take_events(port);
    port.wr32(rx_base, uint32_t(parked));
    port.wr32(rx_upper, uint32_t(parked >> 32));
    port.wr32(control, management | receiver);
    port.wr32(transmit_status, ~0u);
    port.wr32(receive_status, ~0u);
    port.wr32(enable, matched);
    port.wr32(filter, magic_packet);
    (void)port.rd32(mask);   // the writes have reached RP1
}

// For the interrupt handler. The GEM drops its level request before RP1 re-arms the line.
template<class Device>
bool take_match(Device &port) {
    port.wr32(disable, matched);
    (void)port.rd32(mask);
    return take_events(port) & matched;
}

// Leaves both engines stopped, so that the rings can start again.
template<class Device>
void disarm(Device &port) {
    port.wr32(disable, ~0u);
    port.wr32(filter, 0);
    port.wr32(control, management);
    (void)port.rd32(control);
    (void)take_events(port);
}

} // namespace pectin::eth::gem::wake

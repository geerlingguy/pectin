#pragma once
#include "kernel_modules.hpp"

// What the firmware and the board say about the USB-C port.
namespace pectin::usb::port {

inline constexpr uint64_t base = 0x1000480000, bytes = 0x10000;
inline constexpr uint32_t interrupt = 73 + 32;

// The same two settings as on Raspberry Pi OS. dtoverlay=dwc2 in config.txt switches the controller on, and
// modules-load=dwc2,g_ether in cmdline.txt makes it a network adapter. Without a dr_mode the overlay sets otg,
// either role, which is the device's here. dr_mode=host needs nothing in cmdline.txt.
inline constexpr auto node = "/axi/usb@480000";
inline bool switched_on(firmware::Tree t) noexcept {
    return firmware::text(t.get(node, "compatible"), "brcm,bcm2835-usb") &&
           firmware::cells(t.get(node, "reg"), {uint32_t(base >> 32), uint32_t(base), 0, uint32_t(bytes)}) &&
           firmware::cells(t.get(node, "interrupts"), {0, interrupt - 32, 4}) &&
           firmware::text(t.get(node, "status"), "okay");
}
inline bool host(firmware::Tree t) noexcept {
    return switched_on(t) && firmware::text(t.get(node, "dr_mode"), "host");
}
inline bool enabled(firmware::Tree t) noexcept {
    const auto mode = t.get(node, "dr_mode");
    return switched_on(t) &&
           (firmware::text(mode, "peripheral") || firmware::text(mode, "otg")) &&
           firmware::loads(t.get("/chosen", "bootargs"), "g_ether");
}

// Two locally administered addresses, one for each end of the cable, that stay the same across restarts. They
// come from the board's Ethernet address and differ from it, and from each other, in the first byte. False if
// the board has no address of its own.
inline bool addresses(const uint8_t (&board)[6], uint8_t (&device)[6], uint8_t (&host)[6]) noexcept {
    if ((board[0] & 3) || !(board[0] | board[1] | board[2])) return false;
    for (unsigned i = 0; i < 6; ++i) device[i] = host[i] = board[i];
    device[0] |= 2;
    host[0] = device[0] ^ 0x10;
    return true;
}

// Apple's network function sets the local bit and inverts the last byte of the address it is given.
inline void for_apple(uint8_t (&address)[6]) noexcept { address[5] = static_cast<uint8_t>(~address[5]); }

// "Raspberry Pi 5" from "Raspberry Pi 5 (Model B, Rev 1.1)". Returns the length with the final zero.
template<unsigned N>
unsigned model(char (&out)[N], const char *name, unsigned length) noexcept {
    unsigned n = 0;
    while (n + 1 < N && n < length && name[n] && !(name[n] == ' ' && n + 1 < length && name[n + 1] == '(')) {
        out[n] = name[n];
        ++n;
    }
    out[n] = 0;
    return n + 1;
}
} // namespace pectin::usb::port

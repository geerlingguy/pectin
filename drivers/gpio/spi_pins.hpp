#pragma once
#include "pins.hpp"

// RP1 SPI1 on GPIO19 to 21. Chip select is any other pin, which the driver switches itself.
namespace pectin::header::spipins {
constexpr unsigned function = 0, dataIn = 19, dataOut = 20, clock = 21;
constexpr uint32_t offset = 0x54000, driven = bit(dataOut)|bit(clock), shared = bit(dataIn)|driven;
constexpr uint32_t minimumHz = 100000, maximumHz = 50000000;

constexpr bool select(unsigned gpio) { return bit(gpio) & ~shared; }

template<class IO>
struct Bus {
    IO control;
    uint32_t pins; // the three shared pins and every chip select in use
    bool mapped, woken;

    // Returns the pins that stop working when this one is released.
    uint32_t leave(unsigned gpio) {
        if (!(pins&bit(gpio))) return 0;
        const auto left=bit(gpio)&shared ? pins : bit(gpio);
        pins&=~left;
        return left;
    }
};
} // namespace pectin::header::spipins

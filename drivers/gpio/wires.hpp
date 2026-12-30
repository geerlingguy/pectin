#pragma once
#include "pins.hpp"

// RP1 I2C0..3 on header pins. SCL is always the pin after SDA.
namespace pectin::header::wires {
constexpr unsigned function = 3, buses = 4;

struct Pair { uint8_t bus; bool valid; };
constexpr Pair pair(unsigned sda) {
    switch (sda) {
        case 8: return {0,true};
        case 10: return {1,true};
        case 4: case 12: return {2,true};
        case 6: case 14: case 22: return {3,true};
        default: return {};
    }
}
constexpr uint32_t mask(unsigned sda) { return bit(sda)|bit(sda+1); }
constexpr uint32_t offset(unsigned bus) { return 0x70000+0x4000*bus; }

template<class IO>
struct Buses {
    IO control[buses];
    uint32_t pins[buses]; // both GPIO bits
    bool mapped[buses], woken[buses];

    // One bus can serve only one pair at a time.
    bool join(unsigned sda) {
        const auto p=pair(sda);
        if (!p.valid || (pins[p.bus] && pins[p.bus]!=mask(sda))) return false;
        pins[p.bus]=mask(sda);
        return true;
    }
    // Returns the pins that were on the bus of this one.
    uint32_t leave(unsigned gpio) {
        for (auto &pair : pins)
            if (pair&bit(gpio)) { const auto left=pair; pair=0; return left; }
        return 0;
    }
    uint32_t running() const { return pins[0]|pins[1]|pins[2]|pins[3]; }
};
} // namespace pectin::header::wires

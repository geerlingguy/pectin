#pragma once
#include <stdint.h>

namespace pectin::mbox::clock_policy {

struct Rates {
    uint32_t arm, v3d;
};

struct Range {
    uint32_t low, high;

    constexpr uint32_t from_mhz(uint32_t mhz) const noexcept {
        const uint64_t hz = uint64_t(mhz) * 1000000;
        const uint32_t ceiling = high ? high : UINT32_MAX;
        return hz >= ceiling ? ceiling : hz < low ? low : uint32_t(hz);
    }
};

// A zero boot option requests the firmware maximum. A zero in a later
// request leaves that clock alone and asks for its current rate.
struct Policy {
    Range arm, v3d;
    Rates requested;

    void start(Rates mhz) noexcept {
        requested = {arm.high, v3d.high};
        update(mhz);
    }

    void update(Rates mhz) noexcept {
        if (mhz.arm) requested.arm = arm.from_mhz(mhz.arm);
        if (mhz.v3d) requested.v3d = v3d.from_mhz(mhz.v3d);
    }

    Rates limits(bool hot) const noexcept {
        Rates hz = requested;
        if (hot && hz.arm > 2400000000u) hz.arm = 2400000000u;
        if (hot && hz.v3d > 800000000u) hz.v3d = 800000000u;
        return hz;
    }

    static constexpr bool throttled(bool hot, uint32_t milli_c) noexcept {
        return hot ? milli_c > 72000 : milli_c >= 82000;
    }

    // Zero in the result represents a read. Only the governor may move
    // the ARM PLL while it owns it, even during thermal transitions.
    Rates writes(bool hot, bool governed, bool change_arm, bool change_v3d) const noexcept {
        const Rates cap = limits(hot);
        return {change_arm && !governed ? cap.arm : 0u, change_v3d ? cap.v3d : 0u};
    }
};

// thermalmonitord hands this value on, and apps see it as
// ProcessInfo.thermalState. It turns 2 into fair as well and 4 into critical.
enum class Heat : uint32_t { nominal = 0, fair = 1, serious = 3 };

// The firmware slows the CPU from 80 °C and the GPU too from 85 °C. It also slows
// both when the supply drops below 4.63 V, so its flags mean heat only from 80 °C.
constexpr Heat heat(bool limited, uint32_t throttled, uint32_t milli_c) noexcept {
    constexpr uint32_t arm_capped = 1u << 1, slowed = 1u << 2;
    const bool firmware = (throttled & (arm_capped | slowed)) && milli_c >= 80000;
    if (firmware && milli_c >= 85000) return Heat::serious;
    return limited || firmware ? Heat::fair : Heat::nominal;
}

} // namespace pectin::mbox::clock_policy

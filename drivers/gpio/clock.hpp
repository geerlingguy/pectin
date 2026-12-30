#pragma once
#include "pins.hpp"

// RP1 GPCLK0..2, which header pins can send out.
namespace pectin::header::clockout {
constexpr uint32_t sourceHz = 50000000; // crystal
constexpr uint32_t minimumHz = 1000, maximumHz = sourceHz/2;

struct Output { uint8_t channel, function; bool valid; };
constexpr Output output(unsigned gpio) {
    if (gpio>=4 && gpio<=6) return {uint8_t(gpio-4),0,true};
    if (gpio==18) return {1,8,true};
    if (gpio==20 || gpio==21) return {uint8_t(gpio-20),3,true};
    return {};
}
// 16 whole bits and 16 for the fraction.
constexpr uint32_t divider(uint32_t hz) { return uint32_t(((uint64_t(sourceHz)<<16)+hz/2)/hz); }
constexpr uint32_t rate(uint32_t divider) { return uint32_t(((uint64_t(sourceHz)<<16)+divider/2)/divider); }

struct Generator {
    uint32_t owner[3]; // GPIO bit

    static constexpr uint32_t ctrl(unsigned channel) { return 0x174+16*channel; }
    // Only GPCLK0 can use the crystal itself. The others get it through the PWM0 clock, which has to run at 50 MHz.
    static constexpr uint32_t source(unsigned channel) { return (channel==0 ? 0 : channel==1 ? 12 : 11)<<5; }

    // Whether no other pin and no one else uses the clock of this one.
    template<class Clock> bool available(Clock &clock,unsigned gpio) const {
        const auto o=output(gpio);
        return o.valid && (owner[o.channel] ? owner[o.channel]==bit(gpio) : !(clock.rd32(ctrl(o.channel))&0x800));
    }
    // A running clock changes its rate without stopping.
    template<class Clock> bool run(Clock &clock,unsigned gpio,uint32_t hz) {
        if (!available(clock,gpio)) return false;
        const auto o=output(gpio);
        const auto base=ctrl(o.channel), d=divider(hz);
        clock.wr32(base+4,d>>16);
        clock.wr32(base+8,d<<16);
        if (!owner[o.channel]) {
            const auto settings=(clock.rd32(base)&~0xbe0u)|source(o.channel);
            clock.wr32(base,settings);
            clock.wr32(base,settings|0x800);
            clock.wr32(0,clock.rd32(0)|(1u<<o.channel));
        }
        owner[o.channel]=bit(gpio);
        return true;
    }
    template<class Clock> void stop(Clock &clock,unsigned gpio) {
        const auto o=output(gpio);
        if (!o.valid || owner[o.channel]!=bit(gpio)) return;
        clock.wr32(0,clock.rd32(0)&~(1u<<o.channel));
        clock.wr32(ctrl(o.channel),clock.rd32(ctrl(o.channel))&~0x800u);
        owner[o.channel]=0;
    }
    uint32_t running() const { return owner[0]|owner[1]|owner[2]; }
};
} // namespace pectin::header::clockout

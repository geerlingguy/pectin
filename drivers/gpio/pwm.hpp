#pragma once
#include "pins.hpp"

// RP1 PWM0. Each header channel has its own period, the clock is shared.
namespace pectin::header::pwm {
constexpr uint32_t offset = 0x98000, tickNs = 20; // 50 MHz crystal
constexpr uint32_t minimumPeriodNs = 1000;

struct Output { uint8_t channel, function; bool valid; };
constexpr Output output(unsigned gpio) {
    if (gpio>=12 && gpio<=15) return {uint8_t(gpio-12),0,true};
    if (gpio==18 || gpio==19) return {uint8_t(gpio-16),3,true};
    return {};
}

template<class IO> struct Generator {
    IO control;
    bool mapped, ready;
    uint32_t owner[4]; // GPIO bit

    // Leave the block alone if someone else already runs a channel.
    template<class Clock,class Wait> bool prepare(Clock &clock,Wait wait) {
        if (ready) return true;
        if (!mapped || (control.rd32(0)&15)) return false;
        const auto old=clock.rd32(0x74);
        if (old==UINT32_MAX) return false;
        const uint32_t source=(old&~0xbe0u)|(2u<<5); // crystal
        clock.wr32(0x74,old&~0x800u);
        wait(10);
        clock.wr32(0x78,1);
        clock.wr32(0x7c,0);
        clock.wr32(0x74,source);
        wait(10);
        clock.wr32(0x74,source|0x800u);
        wait(10);
        return ready=true;
    }
    // Whether no other pin uses the channel of this one.
    bool available(unsigned gpio) const {
        const auto o=output(gpio);
        return ready && o.valid && (!owner[o.channel] || owner[o.channel]==bit(gpio));
    }
    // New values take effect together, at the end of a period.
    bool run(unsigned gpio,uint32_t periodNs,uint32_t highNs) {
        if (!available(gpio)) return false;
        const auto o=output(gpio);
        const auto base=0x14+16u*o.channel;
        if (!owner[o.channel]) {
            control.wr32(base,0x101);
            control.wr32(base+8,0);
        }
        control.wr32(base+4,periodNs/tickNs-1); // counts from zero
        control.wr32(base+12,highNs/tickNs);
        control.wr32(0,(control.rd32(0)&15)|(1u<<o.channel)|(1u<<31));
        owner[o.channel]=bit(gpio);
        return true;
    }
    void stop(unsigned gpio) {
        const auto o=output(gpio);
        if (!o.valid || owner[o.channel]!=bit(gpio)) return;
        control.wr32(0,(control.rd32(0)&15&~(1u<<o.channel))|(1u<<31));
        owner[o.channel]=0;
    }
    uint32_t running() const { return owner[0]|owner[1]|owner[2]|owner[3]; }
};
} // namespace pectin::header::pwm

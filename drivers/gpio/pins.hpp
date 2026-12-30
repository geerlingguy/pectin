#pragma once
#include "RP1IO.h"

namespace pectin::header {
constexpr unsigned pinCount = 28;
constexpr uint32_t bit(unsigned n) { return n < pinCount ? 1u << n : 0; }

struct SavedPin {
    uint32_t control, pad;
    bool enabled, high;
};

// RP1 Bank 0 only. RIO SET/CLR aliases keep concurrent writes to other
// pins intact. Gate the output at the pad until the latch and mux agree.
template<class IO>
struct Bank {
    IO control, pads, rio;
    static constexpr uint32_t ctrl(unsigned n) { return 8*n+4; }
    static constexpr uint32_t pad(unsigned n) { return 4*n+4; }
    SavedPin save(unsigned n) const {
        return {control.rd32(ctrl(n)),pads.rd32(pad(n)),bool(rio.rd32(4)&bit(n)),bool(rio.rd32(0)&bit(n))};
    }
    bool available(unsigned n) const {
        const auto s=save(n);
        const auto fn=s.control&31;
        return (fn==31 || fn==5) && !(s.control&0xfff00000) && !s.enabled &&
            !(control.rd32(0x11c)&bit(n));
    }
    void set(unsigned n, bool high) { rio.wr32(high ? 0x2000 : 0x3000,bit(n)); }
    void drive(unsigned n, bool on) { rio.wr32(on ? 0x2004 : 0x3004,bit(n)); }
    // A pin whose input is off at the pad always reads as low.
    bool readable(unsigned n) const { return pads.rd32(pad(n)) & 64; }
    unsigned read(unsigned n) const { return (control.rd32(8*n) >> 17) & 1; }
    void clear(unsigned n) { control.wr32(ctrl(n), control.rd32(ctrl(n)) | (1u<<28)); }
    struct Edges { unsigned kinds; bool high; };
    // The edges since the last clear and the level after them, from one read.
    Edges edges(unsigned n) const {
        const auto status=control.rd32(8*n);
        return {(status>>20)&3, bool((status>>17)&1)};
    }
    void restore(unsigned n, SavedPin s) {
        pads.wr32(pad(n),s.pad | 128);
        drive(n,false);
        set(n,s.high);
        control.wr32(ctrl(n),s.control | (1u<<28));
        drive(n,s.enabled);
        pads.wr32(pad(n),s.pad);
    }
    // Hands a driven pin to another block and back.
    void select(unsigned n, unsigned function) {
        control.wr32(ctrl(n),(control.rd32(ctrl(n)) & 0xfe0u) | function | (1u<<28));
    }
    // Full drive strength and fast edges
    void strengthen(unsigned n) { pads.wr32(pad(n),pads.rd32(pad(n)) | 0x31); }
    void mux(unsigned n, unsigned function, unsigned bias, bool output=false, bool high=false,
             bool fast=false) {
        const auto old = pads.rd32(pad(n));
        pads.wr32(pad(n),old | 128);
        drive(n,false);
        if (output) set(n,high);
        const uint32_t pull = bias == RP1PullUp ? 8 : bias == RP1PullDown ? 4 : 0;
        control.wr32(ctrl(n),(control.rd32(ctrl(n)) & 0xfe0u) | function | (1u<<28));
        if (output) drive(n,true);
        pads.wr32(pad(n),(old & ~0x8cu) | 64 | pull | (fast ? 0x31 : 0));
    }
};

struct Claims {
    uint32_t reserved, used, outputs;
    void *owner[pinCount];
    uint8_t bias[pinCount];
    SavedPin saved[pinCount];

    uint32_t of(const void *client) const {
        uint32_t pins=0;
        for (unsigned n=0;n<pinCount;++n) if (client && owner[n]==client) pins|=bit(n);
        return pins;
    }
    template<class IO>
    bool claim(Bank<IO> &bank, unsigned n, void *client, unsigned pull, bool output, bool high) {
        if (!bit(n) || !client || ((reserved | used) & bit(n))) return false;
        if (!bank.available(n)) return false;
        owner[n]=client;
        bias[n]=uint8_t(pull);
        used |= bit(n);
        saved[n]=bank.save(n);
        if (output) outputs |= bit(n);
        bank.mux(n,5,pull,output,high);
        bank.clear(n);
        return true;
    }
    template<class IO>
    void release(Bank<IO> &bank, unsigned n, void *client) {
        if (!client || n>=pinCount || owner[n]!=client) return;
        bank.restore(n,saved[n]);
        used &= ~bit(n);
        outputs &= ~bit(n);
        owner[n]=nullptr;
    }
};
} // namespace pectin::header

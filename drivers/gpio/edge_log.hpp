#pragma once
#include "RP1IO.h"

namespace pectin::header {
// The changes of one pin since the last look. When it is full, the counts go
// on and the times stop until all of them are read, so that they have no gap.
struct EdgeLog {
    static constexpr unsigned size = 128;
    uint32_t rising, falling;
    uint32_t first, count;
    bool full;
    uint64_t times[size];

    bool empty() const { return !(rising | falling | count); }
    void clear() { rising=falling=first=count=0; full=false; }
    // Both edges can wait in one interrupt. The level tells which came last.
    void add(unsigned edges, bool high, uint64_t now) {
        if ((edges&RP1Rising) && rising!=UINT32_MAX) ++rising;
        if ((edges&RP1Falling) && falling!=UINT32_MAX) ++falling;
        if (edges==(RP1Rising|RP1Falling)) { append(!high,now); append(high,now); }
        else if (edges) append(edges==RP1Rising,now);
    }
    // Moves what fits into the reply, and leaves later times for the next one.
    void take(RP1Reply &out) {
        out.rising=rising;
        out.falling=falling;
        out.edges=(rising ? RP1Rising : 0) | (falling ? RP1Falling : 0);
        rising=falling=0;
        for (;out.count<RP1MaxTimes && count;--count) {
            out.times[out.count++]=times[first];
            first=(first+1)%size;
        }
        if (!count) full=false;
    }
private:
    void append(bool up, uint64_t now) {
        if (count==size) full=true;
        if (!full) times[(first+count++)%size]=now | (up ? RP1TimeRising : 0);
    }
};
} // namespace pectin::header

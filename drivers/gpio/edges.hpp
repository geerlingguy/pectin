#pragma once
#include "controller.hpp"

namespace pectin::header {
// The interrupt handler cannot take an IOLock. Hold this lock only for
// bank event state and the GPIO interrupt registers, never for a bus call.
struct EdgeGuard {
    bool previous;
    EdgeGuard() : previous(kpi_ml_set_interrupts_enabled(false)) { kpi_IOSimpleLockLock(board->edgeLock); }
    ~EdgeGuard() {
        kpi_IOSimpleLockUnlock(board->edgeLock);
        kpi_ml_set_interrupts_enabled(previous);
    }
};
inline void gpioInterrupt(OSObject *,void *,IOService *,int) {
    auto &b=*board;
    uint64_t now;
    kpi_clock_get_uptime(&now);
    kpi_IOSimpleLockLock(b.edgeLock);
    auto pending=b.bank.control.rd32(0x124)&b.watched;
    while (pending) {
        const unsigned n=__builtin_ctz(pending);
        pending &= pending-1;
        auto &record=b.events[n];
        const auto [edges,high]=b.bank.edges(n);
        b.bank.clear(n);
        record.add(edges,high,now);
        if (edges) kpi_thread_wakeup_prim(&record,false,kThreadAwakened);
    }
    b.irq.acknowledge(0);
    kpi_IOSimpleLockUnlock(b.edgeLock);
}
inline void watch(unsigned n, bool enable) {
    auto &b=*board;
    EdgeGuard guard;
    auto &io=b.bank.control;
    auto ctrl=b.bank.ctrl(n);
    auto flags=io.rd32(ctrl)&~(3u<<20);
    if (!enable) {
        io.wr32(0x311c,bit(n));
        b.watched &= ~bit(n);
        kpi_thread_wakeup_prim(&b.events[n],false,kThreadAwakened);
    }
    b.events[n].clear();
    io.wr32(ctrl,flags|(1u<<28)|(enable ? 3u<<20 : 0));
    if (enable) {
        b.watched |= bit(n);
        io.wr32(0x211c,bit(n));
    }
}
// Returns the pin to its plain output level.
inline void stopPulse(unsigned n) {
    auto &b=*board;
    if (!(b.pulses.running()&bit(n))) return;
    b.bank.select(n,5);
    b.pulses.stop(n);
}
inline void stopClock(unsigned n) {
    auto &b=*board;
    if (!(b.outputs.running()&bit(n))) return;
    b.bank.select(n,5);
    b.outputs.stop(b.clocks,n);
}
// Both pins become plain inputs again.
inline void stopWires(unsigned n) {
    auto &b=*board;
    const auto pair=b.wires.leave(n);
    for (unsigned i=0;i<pinCount;++i) if (pair&bit(i)) b.bank.mux(i,5,b.claims.bias[i]);
}
// Without one of the shared pins there is no bus. Its outputs return to their plain level.
inline void stopShifter(unsigned n) {
    auto &b=*board;
    const auto left=b.shifter.leave(n) & spipins::shared;
    for (unsigned i=0;i<pinCount;++i) if (left&bit(i)) b.bank.select(i,5);
}
inline void releasePin(unsigned n,void *client) {
    auto &b=*board;
    if (b.claims.owner[n]!=client) return;
    if (b.watched&bit(n)) watch(n,false);
    stopPulse(n);
    stopClock(n);
    stopWires(n);
    stopShifter(n);
    b.claims.release(b.bank,n,client);
}
} // namespace pectin::header

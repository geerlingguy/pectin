#pragma once
#include <stdint.h>

namespace pectin::spi {
// DW APB SSI. A GPIO chip select stays asserted across FIFO gaps.
constexpr uint32_t divisor(uint32_t source, uint32_t limit) {
    if (!limit || !source) return 0;
    const auto n = ((source - 1) / limit + 2u) & ~1u;
    return n <= 65534 ? n : 0;
}

struct NoWait {
    void operator()(uint32_t, uint64_t) const noexcept {}
};

template<class IO, class Time, class Select, class Wait = NoWait>
bool exchange(IO &io, Time now, Select select, uint32_t source, uint32_t limit,
              unsigned mode, unsigned cs, const uint8_t *tx, uint8_t *rx, unsigned count,
              Wait wait = Wait{}) {
    const auto div = divisor(source,limit);
    if (!div || mode > 3 || cs > 1 || !count || !tx || !rx || (io.rd32(0x28) & 1)) return false;
    io.wr32(8,0);
    io.wr32(0x18,0);
    io.wr32(0x1c,0);
    io.wr32(0x2c,0);
    io.wr32(0x4c,0);
    // Hardware implements either DFS or DFS_32. Check the frame width
    // while disabled and before asserting chip select.
    const uint32_t format = (mode << 6) | 7u | (7u << 16);
    io.wr32(0,format);
    const auto configured = io.rd32(0);
    if (configured != ((mode << 6) | 7u) && configured != ((mode << 6) | (7u << 16))) return false;
    // A threshold that does not fit into the buffer is not stored.
    io.wr32(0x1c,31);
    const unsigned window = io.rd32(0x1c)==31 ? 32 : 4;
    io.wr32(0x1c,0);
    io.wr32(0x14,div);
    io.wr32(0x10,1u << cs);
    (void)io.rd32(0x48);
    io.wr32(8,1);
    // Wait until the clock rests at the level of this mode, before a device looks at it.
    (void)io.rd32(0x28);
    select(true);
    unsigned sent = 0, got = 0;
    const auto end = now() + 10000 + (uint64_t(count)*8000000*div)/source;
    bool ok = false;
    do {
        if (io.rd32(0x34) & 0xe) break;
        if (got == count) {
            const auto sr = io.rd32(0x28);
            if (sr & 0x60) break;
            if (!(sr & 1)) { ok=true; break; }
            continue;
        }
        // Every read takes a trip over PCIe, so ask once how many bytes are there.
        auto ready = io.rd32(0x24);
        const bool idle = !ready;
        for (; ready && got < sent; --ready) rx[got++] = static_cast<uint8_t>(io.rd32(0x60));
        // What is under way always fits into the receive buffer.
        for (; sent < count && sent - got < window; ++sent) io.wr32(0x60,tx[sent]);
        if (!idle) continue;
        const unsigned batch = sent - got < window/2 ? sent - got : window/2;
        const auto tnow = now();
        if (tnow >= end) break;
        // Falling asleep and waking up takes longer than a short batch.
        if (uint64_t(batch)*8000000*div/source < 50) continue;
        io.wr32(0x1c,batch - 1);
        wait(0x1eu, end - tnow); // RXFIM | RXOIM | RXUIM | TXOIM
    } while (now() < end);
    io.wr32(0x2c,0);
    select(false);
    io.wr32(8,0);
    io.wr32(0x10,0);
    return ok;
}
} // namespace pectin::spi

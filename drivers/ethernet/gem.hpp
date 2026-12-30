#pragma once

#include <stdint.h>

namespace pectin::eth::gem {

// GEM in 64-bit address mode, with no extended timestamp words.
struct alignas(16) Descriptor {
    volatile uint32_t low, status, high, reserved;
};
static_assert(sizeof(Descriptor) == 16);

struct Fragment {
    uint64_t address;
    uint32_t bytes;
};

constexpr uint32_t rx_owned = 1, rx_wrap = 2;
constexpr uint32_t tx_owned = 1u << 31, tx_wrap = 1u << 30, final_fragment = 1u << 15;

struct Received {
    uint32_t status;
    bool complete() const noexcept { return (status & 0xc000) == 0xc000; }
    uint32_t bytes() const noexcept { return status & 0x3fff; }
};

template<unsigned Size>
struct Ring {
    static_assert(Size > 1 && (Size & (Size - 1)) == 0);
    static constexpr unsigned mask = Size - 1;

    static constexpr unsigned available(unsigned head, unsigned tail) noexcept {
        return (tail - head - 1) & mask;  // leave a slot between producer and consumer
    }

    static constexpr uint32_t idle(unsigned slot) noexcept {
        return tx_owned | (slot == mask ? tx_wrap : 0);
    }

    // next is the descriptor the idle transmitter reads after its next start.
    static constexpr bool stopped_early(uint32_t next, uint32_t base, unsigned head) noexcept {
        return ((next - base) / sizeof(Descriptor) & mask) != head;
    }

    template<class Fence>
    static void receive(Descriptor *ring, unsigned slot, uint64_t address, Fence store) noexcept {
        auto &d = ring[slot];
        d.status = 0;
        d.high = uint32_t(address >> 32);
        d.reserved = 0;
        store();
        // GEM owns the buffer as soon as the low word clears RX_USED.
        d.low = (uint32_t(address) & ~3u) | (slot == mask ? rx_wrap : 0);
        store();
    }

    template<class Fence>
    static unsigned transmit(Descriptor *ring, unsigned head, const Fragment *fragments,
                             unsigned count, Fence store) noexcept {
        // Queue the last fragment first. Publish the head only once all DMA
        // addresses and the remaining status words are visible to the device.
        for (unsigned remaining = count; remaining; --remaining) {
            const unsigned slot = (head + remaining - 1) & mask;
            const auto &part = fragments[remaining - 1];
            auto &d = ring[slot];
            d.low = uint32_t(part.address);
            d.high = uint32_t(part.address >> 32);
            d.reserved = 0;
            if (remaining == 1) store();
            d.status = (part.bytes & 0x3fff) | (remaining == count ? final_fragment : 0) |
                       (slot == mask ? tx_wrap : 0);
        }
        store();
        return (head + count) & mask;
    }
};

// Clause 22 PHY management. Keep both idle waits inside the MDIO lock.
enum class Operation : uint32_t { write = 1, read = 2 };

constexpr uint32_t maintenance(Operation op, unsigned phy, unsigned reg, uint16_t data) noexcept {
    return (1u << 30) | (uint32_t(op) << 28) | ((phy & 31) << 23) |
           ((reg & 31) << 18) | (2u << 16) | data;
}

template<class Registers, class Delay>
int access(Registers &regs, Delay delay, Operation op, unsigned phy, unsigned reg,
           uint16_t data = 0) noexcept {
    constexpr unsigned status = 0x08, management = 0x34;
    const auto idle = [&]() noexcept {
        for (unsigned attempt = 0; attempt < 10000; attempt++) {
            if (regs.rd32(status) & 4) return true;
            delay(2);
        }
        return false;
    };
    if (!idle()) return -1;
    regs.wr32(management, maintenance(op, phy, reg, data));
    if (!idle()) return -1;
    return op == Operation::read ? int(regs.rd32(management) & 0xffff) : 0;
}

struct Mode {
    uint32_t mbps;
    bool full;
    bool flow = false;
};

// BCM54213PE AUXSTATUS[10:8], and the partner's pause bits in register 5 if this side offered
// pause frames too. Preserve link settings on MDIO read failure.
constexpr Mode negotiated(int aux, int partner, bool pause, Mode previous) noexcept {
    constexpr Mode modes[] = {
        {1000, true}, {10, false}, {10, true}, {100, false},
        {1000, true}, {100, true}, {1000, false}, {1000, true}
    };
    if (aux < 0 || aux == 0xffff) return {previous.mbps ? previous.mbps : 1000, previous.full, previous.flow};
    Mode mode = modes[(aux >> 8) & 7];
    if (partner < 0 || partner == 0xffff) mode.flow = previous.flow;
    else mode.flow = partner & 0x0c00;
    mode.flow = mode.flow && pause && mode.full;
    return mode;
}

constexpr uint32_t mdc_div96 = 5u << 18;

constexpr uint32_t configuration(Mode link, bool promiscuous, bool jumbo = false) noexcept {
    // 128-bit bus, two-byte RX offset, checksum offload, strip FCS,
    // multicast hash, pause frames not copied to memory.
    constexpr auto common = mdc_div96 | (2u << 21) | (2u << 14) | (1u << 24) | (1u << 17) |
                            (1u << 6) | (1u << 23);
    const auto speed = link.mbps == 1000 ? 1u << 10 : uint32_t(link.mbps == 100);
    const auto longest = jumbo ? 1u << 3 : 1u << 8;  // up to the jumbo length register, or 1536 bytes
    return common | speed | longest | (uint32_t(link.full) << 1) | (uint32_t(link.flow) << 13) |
           (uint32_t(promiscuous) << 4);
}

} // namespace pectin::eth::gem

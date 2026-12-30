#pragma once
#include "gem.hpp"

namespace pectin::eth::gem {

constexpr unsigned header_bytes = 14;
constexpr unsigned max_mtu = 9000;        // "Jumbo (9000)" in System Settings
constexpr unsigned max_frame = max_mtu + 22;
constexpr unsigned jumbo_length = 10240;  // the RP1 GEM's limit
constexpr unsigned max_buffers = 6;       // for such a frame, at 2 KiB each

// GEM receive checksum type maps to XNU MBUF_CSUM_DID_IP, IP_GOOD,
// DID_DATA and PSEUDO_HDR. A transport check includes the IPv4 result
// in this driver, with the verified partial sum set to all ones.
struct Checksum {
    unsigned flags, sum;
};

constexpr Checksum checksum(uint32_t status) {
    constexpr unsigned ip = 0x100 | 0x200, data = 0x400 | 0x800;
    switch ((status >> 22) & 3) {
        case 0: return {};
        case 1: return {ip, 0};
        default: return {ip | data, 0xffff};
    }
}

// The next frame in the ring, or no slots while it is still arriving. A frame longer than
// one buffer goes on in the following slots, and only its last one holds the length.
struct Arrival {
    unsigned slots = 0;
    uint32_t status = 0;
    bool whole = false;
};

template<unsigned Size, class Fence>
Arrival ready(const Descriptor *ring, unsigned cursor, Fence acquire) {
    for (unsigned i = 0; i < Size; ++i) {
        const auto &descriptor = ring[(cursor + i) & Ring<Size>::mask];
        if (!(descriptor.low & rx_owned)) return {};
        acquire();
        const uint32_t status = descriptor.status;
        const bool first = status & 0x4000;
        if (i && first) return {i, 0, false};    // the GEM gave up on the frame before
        if (!i && !first) return {1, status, false};
        if (status & 0x8000) return {i + 1, status, true};
    }
    return {Size, 0, false};
}

// Re-arm every consumed slot, even when the frame is malformed or the
// replacement allocation fails. The first buffer starts with an offset.
template<unsigned Size, class Port>
unsigned drain(Descriptor *ring, unsigned &cursor, unsigned budget, unsigned buffer,
               unsigned offset, Port &port) {
    unsigned taken = 0;
    port.acquire();
    while (taken < budget) {
        const auto slot = cursor;
        const auto frame = ready<Size>(ring, slot, [&] { port.acquire(); });
        if (!frame.slots) break;
        cursor = (slot + frame.slots) & Ring<Size>::mask;
        taken += frame.slots;
        const unsigned length = Received{frame.status}.bytes();
        const unsigned needed = (length + offset + buffer - 1) / buffer;
        if (frame.whole && length >= header_bytes && needed == frame.slots && needed <= max_buffers &&
            port.deliver(slot, frame.slots, length, checksum(frame.status))) continue;
        port.recycle(slot, frame.slots, frame.whole);
    }
    return taken;
}

template<unsigned Capacity>
struct Outgoing {
    Fragment parts[Capacity];
    unsigned count = 0;
    bool linear = false;

    // Once an mbuf cannot be mapped, the existing shared linear buffer
    // must carry the entire packet. It stays busy until DMA completes.
    template<class Packet, class Port>
    bool gather(Packet head, Port &port, unsigned available, bool busy) {
        for (auto part = head; part; part = port.next(part)) {
            const auto length = port.length(part);
            if (!length) continue;
            const auto address = count < Capacity ? port.map(part, length) : 0;
            if (!address) {
                linear = true;
                count = 1;
                return !busy && available;
            }
            parts[count++] = {address, uint32_t(length)};
        }
        return count && count <= available;
    }
};

// Only the head carries packet ownership. Retire the entire chain when
// the controller sets its used bit, including across the ring boundary.
template<unsigned Size, class Meta, class Release>
unsigned retire(Descriptor *ring, Meta *records, unsigned &tail, unsigned head,
                bool &linear_busy, Release release) {
    unsigned done = 0;
    while (tail != head && (ring[tail].status & tx_owned)) {
        const auto record = records[tail];
        records[tail] = {};
        if (record.uses_tx_lin) linear_busy = false;
        unsigned remaining = record.desc_count ? record.desc_count : 1;
        while (remaining--) {
            ring[tail].status = Ring<Size>::idle(tail);
            tail = (tail + 1) & Ring<Size>::mask;
        }
        if (record.mbuf) release(record.mbuf);
        ++done;
    }
    return done;
}

} // namespace pectin::eth::gem

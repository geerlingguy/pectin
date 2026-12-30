#pragma once
#include "packets.hpp"
#include <stddef.h>

namespace pectin::eth::iface {

// Darwin 'i' group from sys/sockio.h. Only decode complete supported requests.
// Other commands belong to ether_ioctl.
enum class Operation { Delegate, Flags, Mtu, Address, Acknowledge, Media, Select, Limits };

struct Request {
    Operation operation;
    unsigned pointerOffset = 0, pointerWidth = 0;
};

constexpr Request decode(unsigned long command) noexcept {
    const unsigned long bytes = (command >> 16) & 0x1fff;
    const unsigned long key = command & ~(0x1ffful << 16);
    if (key == 0xc0006938ul || key == 0xc0006948ul) {
        // XNU translates extended queries into ordinary ones before ifnet.
        // Also accept the extended encodings handled by earlier clients.
        if (bytes == 40 && key == 0xc0006938ul) return {Operation::Media, 36, 4};
        if (bytes == 44 || bytes == 48) return {Operation::Media, unsigned(bytes - 8), 8};
    }
    if (bytes == 32) {
        switch (key) {
        case 0x80006910ul: return {Operation::Flags};
        case 0x80006934ul: return {Operation::Mtu};
        case 0x8000693cul: return {Operation::Address};
        case 0xc0006937ul: return {Operation::Select};
        case 0xc0006944ul: return {Operation::Limits};
        case 0x80006931ul: case 0x80006932ul: return {Operation::Acknowledge}; // multicast filtered above the GEM
        }
    }
    return {Operation::Delegate};
}

struct FlagChange {
    bool filter, engine, promiscuous, running;
};

constexpr FlagChange changes(bool running, bool promiscuous, uint16_t flags) noexcept {
    const bool up = flags & 1, all = flags & 0x100;
    return {all != promiscuous, up != running, all, up};
}

constexpr int min_mtu = 68;
constexpr size_t nameBytes = 16;
constexpr size_t addressOffset = nameBytes + 2;  // sockaddr length and family
inline unsigned mtu(const void *payload) noexcept {
    if (!payload) return 0;
    uint32_t value = 0;
    __builtin_memcpy(&value, static_cast<const uint8_t *>(payload) + nameBytes, sizeof value);
    return value >= min_mtu && value <= gem::max_mtu ? value : 0;
}

// struct ifdevmtu. System Settings offers jumbo frames by its maximum.
inline void limits(void *payload, unsigned current) noexcept {
    const int range[] = {int(current), min_mtu, gem::max_mtu};
    __builtin_memcpy(static_cast<uint8_t *>(payload) + nameBytes, range, sizeof range);
}

constexpr int automatic = 0x20, disconnected = 0x22;
constexpr int full = 1 << 20, half = 1 << 21, flow = 1 << 22;
constexpr int copper(unsigned mbps) noexcept {
    return 0x20 | (mbps == 1000 ? 16 : mbps == 100 ? 6 : 3);
}
// The media offered in System Settings.
inline constexpr int capabilities[] = {
    disconnected, automatic,
    copper(10) | half, copper(10) | full, copper(10) | full | flow,
    copper(100) | half, copper(100) | full, copper(100) | full | flow,
    copper(1000) | full, copper(1000) | full | flow
};
constexpr int available = sizeof capabilities / sizeof *capabilities;

// Accept a listed medium, or one whose options differ only where
// they match the current medium. ifconfig leaves those out. Returns 0 for any other.
constexpr int select(int requested, int current) noexcept {
    constexpr unsigned options = 0xfff0ff00;
    for (int medium : capabilities)
        if (medium == requested) return medium;
    const unsigned ignored = options & ~unsigned(requested ^ current);
    for (int i = available; i--;)
        if (!(unsigned(capabilities[i] ^ requested) & ~ignored)) return capabilities[i];
    return 0;
}

inline int medium(const void *payload, int current) noexcept {
    if (!payload) return 0;
    int requested;
    __builtin_memcpy(&requested, static_cast<const uint8_t *>(payload) + nameBytes, sizeof requested);
    return select(requested, current);
}

// PHY registers 4 and 9. A chosen medium stays in autonegotiation and is the only one offered.
// 1000BASE-T needs that, and a forced link would leave the other side at half duplex.
struct Offer {
    uint16_t base, gigabit;
};

constexpr Offer advertise(int medium) noexcept {
    if (medium == automatic) return {0x0de1, 0x0300};
    const bool duplex = medium & full;
    const unsigned base = 1 | (medium & flow ? 0x0c00 : 0);
    if (medium == disconnected) return {1, 0};
    if ((medium & 31) == 16) return {uint16_t(base), 0x0200};
    if ((medium & 31) == 6) return {uint16_t(base | (duplex ? 0x100 : 0x80)), 0};
    return {uint16_t(base | (duplex ? 0x40 : 0x20)), 0};
}

struct Media {
    int selected, mask, status, active, count;
};
static_assert(sizeof(Media) == 20);

template<class Copy>
int report(Request request, void *payload, int chosen, bool up, gem::Mode link, Copy copy) noexcept {
    if (!payload || request.operation != Operation::Media) return 22;
    auto *bytes = static_cast<uint8_t *>(payload);
    int capacity;
    __builtin_memcpy(&capacity, bytes + nameBytes + offsetof(Media, count), sizeof capacity);
    if (capacity < 0) return 22;
    const int negotiated = copper(link.mbps) | (!link.full ? half : link.flow ? full | flow : full);
    const Media media{chosen, 0, up ? 3 : 1, up ? negotiated : disconnected, available};
    __builtin_memcpy(bytes + nameBytes, &media, sizeof media);
    if (!capacity) return 0;

    // The packed public record may place a 64-bit list address at offset 36.
    uint64_t list = 0;
    if (request.pointerWidth == 4) __builtin_memcpy(&list, bytes + request.pointerOffset, 4);
    else __builtin_memcpy(&list, bytes + request.pointerOffset, 8);
    if (list) {
        const int n = capacity < available ? capacity : available;
        const int error = copy(capabilities, list, n * sizeof(int));
        if (error) return error;
    }
    return capacity < available ? 7 : 0; // E2BIG, with the required count already reported
}

} // namespace pectin::eth::iface

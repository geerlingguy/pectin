#pragma once
#include <stdint.h>

namespace pectin::nvme::pci {

// PCI Express Base Specification 7.5: configuration headers and the PCI Express capability.
enum Offset : uint16_t {
    identity = 0x00, command = 0x04, class_revision = 0x08, bar0 = 0x10, bar1 = 0x14, bus_numbers = 0x18,
    io_window = 0x1c, memory_window = 0x20, prefetch_window = 0x24, prefetch_base_high = 0x28,
    prefetch_limit_high = 0x2c, subsystem = 0x2c, capabilities = 0x34
};
constexpr uint32_t bridge_class = 0x060400, nvme_class = 0x010802;
constexpr uint32_t memory_and_bus_master = 6, has_capabilities = 1u << 20;
constexpr uint8_t express = 0x10, msix = 0x11;
constexpr uint32_t switch_upstream_port = 5;
constexpr uint32_t absent = 0xffffffff, not_ready = 0xffff0001;   // the latter while a device still starts
constexpr uint32_t bridge_granule = 1u << 20;

constexpr uint32_t align(uint32_t value, uint32_t step) noexcept { return (value + step - 1) & ~(step - 1); }

struct Location {
    uint8_t bus, device;   // function 0
};

// Finds a capability by its ID. Its offset is 0 if there is none.
template<class Config>
uint16_t capability(Config &config, Location at, uint8_t id) noexcept {
    if (!(config.read(at, command) & has_capabilities)) return 0;
    uint16_t offset = config.read(at, capabilities) & 0xfc;
    for (unsigned hops = 0; offset && hops < 48; ++hops) {
        const uint32_t header = config.read(at, offset);
        if ((header & 0xff) == id) return offset;
        offset = (header >> 8) & 0xfc;
    }
    return 0;
}

// Numbers the buses behind a switch on a freshly reset link, gives each SSD an address and
// opens the bridges in front of it. Other devices stay without an address and switched off.
template<class Config>
struct Tree {
    static constexpr unsigned max_drives = 8;
    static constexpr uint8_t max_bus = 32;
    static constexpr unsigned link_ms = 250, start_ms = 1000;

    Config &config;
    uint32_t memory, memory_end;
    uint8_t last_bus = 1;
    unsigned count = 0;
    Location drives[max_drives]{};
    // One allowance for all empty slots, since their links train at the same time.
    unsigned link_wait = link_ms;

    uint32_t identify(Location at, bool behind_link) noexcept {
        for (unsigned start_wait = start_ms;;) {
            const uint32_t id = config.read(at, identity);
            unsigned *wait = &start_wait;
            if (id != not_ready) {
                if (id != absent && id) return id;
                if (!behind_link) return absent;
                wait = &link_wait;
            }
            if (!*wait) return absent;
            config.sleep(5);
            *wait -= 5;
        }
    }

    void drive(Location at) noexcept {
        if (count == max_drives) return;
        config.write(at, bar0, 0xffffffff);
        const uint32_t size = ~(config.read(at, bar0) & ~15u) + 1;
        // The driver maps the first 64 KiB.
        const uint32_t step = size < 0x10000 ? 0x10000 : size;
        const uint32_t start = align(memory, step);
        if (!size || start < memory || start >= memory_end || memory_end - start < step) return;
        config.write(at, bar0, start);
        config.write(at, bar1, 0);
        memory = start + step;
        drives[count++] = at;
    }

    void bridge(Location at) noexcept {
        if (last_bus == max_bus) return;
        const uint8_t secondary = ++last_bus;
        const uint32_t numbers = at.bus | uint32_t(secondary) << 8;
        config.write(at, bus_numbers, numbers | 0xffu << 16);

        // The ports of a switch are the devices on its internal bus. A link has one device.
        const uint16_t cap = capability(config, at, express);
        const bool internal = cap && ((config.read(at, cap) >> 20) & 15) == switch_upstream_port;
        const uint32_t first = memory = align(memory, bridge_granule);
        for (uint8_t device = 0; device < (internal ? 32 : 1); ++device) scan({secondary, device}, !internal);

        config.write(at, bus_numbers, numbers | uint32_t(last_bus) << 16);
        // A base above the limit closes a window.
        config.write(at, io_window, 0x00f0);
        config.write(at, prefetch_window, 0x0000fff0);
        config.write(at, prefetch_base_high, 0);
        config.write(at, prefetch_limit_high, 0);
        if (memory == first) {
            config.write(at, memory_window, 0x0000fff0);
            return;
        }
        memory = align(memory, bridge_granule);
        config.write(at, memory_window, ((memory - 1) & 0xfff00000) | first >> 16);
        config.write(at, command, (config.read(at, command) & 0xffff) | memory_and_bus_master);
    }

    void scan(Location at, bool behind_link) noexcept {
        if (identify(at, behind_link) == absent) return;
        const uint32_t kind = config.read(at, class_revision) >> 8;
        if (kind == bridge_class) bridge(at);
        else if (kind == nvme_class) drive(at);
    }
};

} // namespace pectin::nvme::pci

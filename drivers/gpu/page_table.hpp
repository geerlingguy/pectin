#pragma once
#include "page_arena.hpp"

namespace pectin::v3d {

struct PhysicalRun {
    uint64_t address, bytes;
};

// The buffer API exposes a page-aligned GPU base. A physical discontinuity
// inside one 4 KiB page cannot be expressed by that page's single entry.
struct PageTable {
    static constexpr uint64_t unit = 4096;
    static constexpr uint64_t limit = uint64_t{1} << 36;
    static constexpr uint32_t valid = 1u << 28;
    static constexpr uint32_t writable = (1u << 29) | valid;
    volatile uint32_t *entries;

    void clear(uint32_t first, uint32_t count) const noexcept {
        while (count) entries[first + --count] = 0;
    }

    // V3D fetches a little more than a shader or copy reads: the uniform
    // stream the next word, the TFU 64 bytes. Behind a buffer that ends with
    // its page that must find a page too. Writes there still fault.
    void guard(uint32_t page, uint64_t address) const noexcept {
        entries[page] = valid | static_cast<uint32_t>(address / unit);
    }

    template<class Next>
    bool populate(PageRange reservation, uint64_t length, Next next) const noexcept {
        if (!length || reservation.first >= reservation.end ||
            length > reservation.count() * unit) return false;

        uint64_t offset = 0, expected = 0;
        uint32_t written = 0;
        while (offset < length) {
            const PhysicalRun run = next(offset);
            const auto left = length - offset;
            const auto bytes = run.bytes < left ? run.bytes : left;
            const auto within = offset % unit;
            if (!bytes || !run.address || run.address >= limit || bytes > limit - run.address ||
                (within ? run.address != expected : run.address % unit != 0)) {
                clear(reservation.first, written);
                return false;
            }
            // The first page may already have an entry from the prior run.
            for (auto delta = within ? unit - within : 0; delta < bytes; delta += unit) {
                const auto frame = static_cast<uint32_t>((run.address + delta) / unit);
                entries[reservation.first + written++] = writable | frame;
            }
            offset += bytes;
            expected = run.address + bytes;
        }
        return true;
    }
};

} // namespace pectin::v3d

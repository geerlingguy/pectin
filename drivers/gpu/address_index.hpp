#pragma once
#include "page_table.hpp"
#include "jobs.h"

namespace pectin::v3d {

// Each reservation starts on a group boundary, even for one page. There
// can only be one candidate buffer for any byte in that group. The buffer
// itself sets the valid byte count, which can end inside the first page.
// Zero denotes a vacant group. Buffer slot zero is encoded as one.
template<class Arena, uint32_t Slots>
struct AddressIndex {
    static_assert(Slots && Slots <= UINT16_MAX);
    static constexpr uint64_t stride = Arena::group * PageTable::unit;
    static constexpr uint64_t extent = uint64_t{1} << 32;
    static_assert(extent % stride == 0 && Arena::base % Arena::group == 0);

    uint16_t entries[extent / stride];
    uint32_t retired[extent / stride]; // when each group was last given back (caller's clock), zero for never

    // Called with the allocator lock, only for reservations returned by
    // Arena::take. Retire the index before returning a range to the arena.
    void assign(PageRange range, uint32_t slot) noexcept {
        fill(range, static_cast<uint16_t>(slot + 1));
    }

    void retire(PageRange range, uint32_t now = 0) noexcept {
        fill(range, 0);
        for (auto i = range.first / Arena::group; i < range.end / Arena::group; ++i) retired[i] = now;
    }

    template<class Buffer>
    Buffer *resolve(Buffer *buffers, uint64_t address, uint64_t bytes) const noexcept {
        if (address < PageTable::unit || address >= extent || !bytes || bytes > extent - address)
            return nullptr;
        const auto token = entries[address / stride];
        if (!token || token > Slots) return nullptr;

        auto &buffer = buffers[token - 1];
        if (!buffer.used || address < buffer.gpu_va || bytes > buffer.size_bytes ||
            address - buffer.gpu_va > buffer.size_bytes - bytes)
            return nullptr;
        return &buffer;
    }

    // The buffer whose reservation holds the address, even past its last byte.
    template<class Buffer>
    const Buffer *holder(const Buffer *buffers, uint64_t address) const noexcept {
        if (address >= extent) return nullptr;
        const auto token = entries[address / stride];
        return token && token <= Slots && buffers[token - 1].used ? &buffers[token - 1] : nullptr;
    }

private:
    void fill(PageRange range, uint16_t value) noexcept {
        for (auto i = range.first / Arena::group; i < range.end / Arena::group; ++i)
            entries[i] = value;
    }
};

// Endpoints are exclusive. A render-only job does not use a tile
// allocation, and an empty stream has no address to look up.
template<class Contains>
bool command_spans(const PectinClJob &commands, Contains contains) noexcept {
    const auto &[bin, bin_end, render, render_end, tiles, bytes, state] = commands;
    if (bin > bin_end || render > render_end) return false;
    if (bin != bin_end) {
        if (!contains(bin, bin_end - bin) || (bytes && !contains(tiles, bytes))) return false;
    } else if (render == render_end) {
        return false;
    }
    return render == render_end || contains(render, render_end - render);
}

} // namespace pectin::v3d

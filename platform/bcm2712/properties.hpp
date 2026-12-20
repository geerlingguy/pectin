#pragma once

#include <stdint.h>
#include "vc_mailbox.hpp"

// VideoCore property channel. Payload capacity is the larger of request
// and reply. The third word initially holds request bytes and is replaced
// with the firmware's response flags and byte count.
namespace pectin::mbox::property {

template<unsigned Capacity>
struct Tag {
    uint32_t id;
    uint32_t status;
    uint32_t data[Capacity];

    template<class... Args>
    constexpr explicit Tag(uint32_t number, Args... arguments) noexcept
        : id(number), status(sizeof...(Args) * 4), data{uint32_t(arguments)...} {
        static_assert(sizeof...(Args) <= Capacity);
    }

    void encode(uint32_t *&cursor) const noexcept {
        *cursor++ = id;
        *cursor++ = sizeof data;
        *cursor++ = status;
        for (auto item : data) *cursor++ = item;
    }

    void decode(uint32_t *&cursor) noexcept {
        cursor += 2;
        status = *cursor++;
        for (auto &item : data) item = *cursor++;
    }

    bool replied() const noexcept { return status == (0x80000000u | sizeof data); }
};

template<unsigned Padding = 0, class Send, unsigned... Sizes>
bool exchange(Send send, uint32_t &response, Tag<Sizes> &...tags) noexcept {
    constexpr unsigned count = 3 + Padding + ((3 + Sizes) + ...);
    static_assert(count <= 1024, "mailbox arena exceeded");
    uint32_t words[count]{sizeof(words)};
    auto *cursor = words + 2;
    (tags.encode(cursor), ...);
    const bool success = send(words, count);
    response = words[1];
    // Preserve partial firmware replies for display diagnostics.
    cursor = words + 2;
    (tags.decode(cursor), ...);
    return success;
}

template<class Send, unsigned N>
bool single(Send send, Tag<N> &tag) noexcept {
    uint32_t unused;
    return exchange(send, unused, tag);
}

template<class Send>
bool framebuffer(Send send, uint32_t width, uint32_t height, uint32_t depth,
                 bool double_buffer, FramebufferInfo &output, FbAllocDiag &diag) noexcept {
    for (unsigned buffers = double_buffer ? 2 : 1; buffers; --buffers) {
        Tag<2> physical(0x48003, width, height);
        Tag<2> surface(0x48004, width, height * buffers);
        Tag<2> offset(0x48009, 0, 0);
        Tag<1> bits(0x48005, depth);
        Tag<1> bgr(0x48006, 0);
        Tag<2> memory(0x40001, 4096);
        // Keep the tested four-byte pitch request and extra trailing word.
        Tag<1> stride(0x40008, 0);
        uint32_t response;
        const bool ok = exchange<1>(send, response, physical, surface, offset, bits, bgr, memory, stride);
        diag = {width, height, buffers - 1, ok, response, physical.status, physical.data[0],
                physical.data[1], memory.status, memory.data[0], memory.data[1], stride.data[0]};
        const uint32_t address = memory.data[0] & 0x3fffffff;
        if (!ok || !address || !memory.data[1] || !stride.data[0]) continue;

        const auto w = physical.data[0] ? physical.data[0] : width;
        const auto h = physical.data[1] ? physical.data[1] : height;
        if (bits.data[0] != depth || (stride.data[0] & 3u) ||
            uint64_t(stride.data[0]) * 8 < uint64_t(w) * depth ||
            uint64_t(stride.data[0]) * h > memory.data[1]) continue;

        output.phys_addr = address;
        output.size = memory.data[1];
        output.pitch = stride.data[0];
        output.width = w;
        output.height = h;
        output.virtual_height = surface.data[1] ? surface.data[1] : output.height;
        output.depth = depth;
        return true;
    }
    return false;
}

template<class Send>
bool blank_selected(Send send_locked, uint32_t index, bool blank) noexcept {
    // The firmware display selection is global. Always restore display zero
    // within the same critical section, even after a failed select or blank.
    auto set = [send_locked](uint32_t id, uint32_t value) {
        Tag<1> tag(id, value);
        return single(send_locked, tag) && tag.replied();
    };
    const bool done = set(0x48013, index) && set(0x40002, blank);
    const bool restored = set(0x48013, 0);
    return done && restored;
}

} // namespace pectin::mbox::property

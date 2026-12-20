#pragma once

#include "hvs_plane.hpp"
#include "scanout.hpp"

namespace pectin::display::cursor {

// 26B131 submits a BGRA cursor surface independently of the size of its
// destination in output pixels. Match the display's advertised RGB scale.
constexpr unsigned layer = 1;
constexpr uint32_t mask = 1u << layer;
constexpr unsigned source_side = 128;
constexpr unsigned source_bytes = source_side * source_side * sizeof(uint32_t);
constexpr unsigned max_scale = 4;
constexpr unsigned output_side = source_side * max_scale;
constexpr unsigned bank_bytes = source_bytes;
constexpr unsigned banks = 3;

// Pack the visible rows at the same alignment as the desktop scanout.
constexpr unsigned row_bytes(unsigned width) noexcept {
    return (width * sizeof(uint32_t) + 63u) & ~63u;
}
static_assert(row_bytes(source_side) * source_side <= bank_bytes);
static_assert(hvs::desktop_lines + source_side * 4 * 4 / 128 <= hvs::port_lines);

struct Update {
    uint32_t surface;
    scanout::Rect source;
    scanout::Rect destination;

    // Called only for a complete 26B131 swap record. A missing update bit
    // preserves the last cursor, including during desktop-only flips.
    static Update read(const uint32_t *record) noexcept {
        const auto rect = [record](unsigned offset) {
            const auto *v = record + offset / 4 + layer * 4;
            return scanout::Rect{int32_t(v[0]), int32_t(v[1]), int32_t(v[2]), int32_t(v[3])};
        };
        if (record[0x150 / 4] & mask) return {};
        return {record[0x9c / 4 + layer], rect(0xac), rect(0x10c)};
    }

    bool accepts(const scanout::Image &image, uint32_t format) const noexcept {
        return format == 0x42475241u && image.pixels && !(uintptr_t(image.pixels) & 3u) &&
               !(image.pitch & 3u) && image.pitch >= uint64_t(image.width) * 4 &&
               source.fits(image.width, image.height) &&
               source.width <= int32_t(source_side) && source.height <= int32_t(source_side) &&
               (uint64_t(source.y) + source.height - 1) * image.pitch +
                   (uint64_t(source.x) + source.width) * 4 <= image.bytes &&
               destination.width > 0 && destination.width <= int32_t(output_side) &&
               destination.height > 0 && destination.height <= int32_t(output_side) &&
               source.width <= 2 * destination.width && source.height <= 2 * destination.height;
    }
};

// The destination is already relative to this output, with the click
// offset applied by macOS. Transparent pixels count towards its bounds.
// Compare in cached RAM. Position and image can change independently and
// QuartzCore can reuse the same IOSurface for successive images.
struct Snapshot {
    uint32_t *pixels{};
    scanout::Rect rect{};
    int32_t width{}, height{};

    enum Change { unchanged, geometry, bitmap };

    Change refresh(const Update &update, const scanout::Image &image) noexcept {
        const auto &source = update.source;
        const auto &destination = update.destination;
        bool changed = width != source.width || height != source.height;
        const bool moved = rect.x != destination.x || rect.y != destination.y ||
                           rect.width != destination.width || rect.height != destination.height;
        width = source.width;
        height = source.height;
        rect = destination;
        auto *dst = pixels;
        for (int y = 0; y < height; ++y) {
            const auto *row = reinterpret_cast<const uint32_t *>(
                image.pixels + (uint64_t(source.y) + y) * image.pitch) + source.x;
            for (int x = 0; x < width; ++x) {
                const uint32_t pixel = row[x];
                if (dst[x] != pixel) {
                    dst[x] = pixel;
                    changed = true;
                }
            }
            dst += source_side;
        }
        return changed ? bitmap : moved ? geometry : unchanged;
    }

    void upload(volatile uint32_t *dst) const noexcept {
        const unsigned stride = row_bytes(width) / sizeof(uint32_t);
        for (int y = 0; y < height; ++y, dst += stride)
            for (int x = 0; x < width; ++x) dst[x] = pixels[y * source_side + x];
    }
};

struct Span {
    unsigned offset;
    hvs::Axis axis;
};

// Advance by exactly the output pixels clipped off the leading edge. Split
// the source coordinate between the DMA address and a signed 1/64 phase.
// Never recompute the scale from rounded, clipped source dimensions.
constexpr Span span(unsigned input, unsigned output, unsigned skip, unsigned visible) noexcept {
    using hvs::Filter;
    if (input == output) return {skip, {visible, visible, Filter::Identity, 0, 0}};
    // The advertised 1/2 minimum is the only scale outside the 17-bit
    // polyphase range. Every surviving output then covers two whole pixels.
    if (input == 2 * output)
        return {2 * skip, {2 * visible, visible, Filter::Trapezoid, 2u << 16, 0}};

    const unsigned step = ((input << 16) / output) & ~1u;
    const unsigned error = (input << 16) - step * output;
    // Quantize the initial phase once, then advance from that same origin.
    const int origin = int((step + error) >> 11) - 32;
    const int center = origin + int((skip * step) >> 10);
    const unsigned first = center > 0 ? unsigned(center) >> 6 : 0;
    const unsigned phase = unsigned(center - int(first * 64)) & 127u;
    return {first, {input - first, visible, Filter::Polyphase, step, phase}};
}

struct Plane : hvs::Plane {
    Plane(const Snapshot &image, uint32_t width, uint32_t height, uint64_t address,
          uint32_t control, unsigned port, unsigned filter_address) noexcept {
        const auto rect = image.rect;
        const int64_t x = rect.x, y = rect.y;
        const int64_t left = x < 0 ? 0 : x, top = y < 0 ? 0 : y;
        const int64_t right = x + rect.width > width ? width : x + rect.width;
        const int64_t bottom = y + rect.height > height ? height : y + rect.height;
        if (left >= right || top >= bottom) return;

        const auto across = span(image.width, rect.width, left - x, right - left);
        const auto down = span(image.height, rect.height, top - y, bottom - top);
        const unsigned pitch = row_bytes(image.width);
        address += down.offset * pitch + across.offset * 4;
        // The two desktop prefetch windows precede the two cursor windows.
        const uint32_t ptr0 = ((512u + port * 256u) << 16) | ((15u - port) << 10) |
                              uint32_t((address >> 32) & 255);
        compose(control & ~(3u << 18), uint32_t(top << 16 | left), 0x2000fff0u,
                across.axis, down.axis, ptr0, uint32_t(address), pitch,
                port * hvs::port_lines + hvs::desktop_lines, filter_address);
    }
};

// A desktop-only flip may reuse the image from an earlier display list.
// Keep track of which image the live and pending lists still reference.
struct Storage {
    unsigned images[banks]{};
    unsigned current{};

    unsigned available(unsigned live, unsigned pending) const noexcept {
        unsigned next = 0;
        while ((live < banks && images[live] == next) ||
               (pending < banks && images[pending] == next)) ++next;
        return next;
    }
};

} // namespace pectin::display::cursor

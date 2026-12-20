#pragma once

#include "display_bcm2712.hpp"
#include "vc_mailbox.hpp"
#include "scanout.hpp"

namespace pectin::display {

// Align pixel centers without scaling. DMA allocation has already cleared the margins.
inline bool copy_boot_frame(scanout::Image source, scanout::Canvas target) noexcept {
    const auto w = source.width < target.width ? source.width : target.width;
    const auto h = source.height < target.height ? source.height : target.height;
    const auto centered = [w, h](uint32_t width, uint32_t height) {
        return scanout::Rect{int32_t(width / 2 - w / 2), int32_t(height / 2 - h / 2),
                             int32_t(w), int32_t(h)};
    };
    return target.draw(source, centered(source.width, source.height),
                       centered(target.width, target.height), true);
}

struct HvsPlane {
    uint64_t address;
    uint32_t width;
    uint32_t height;
    uint32_t pitch;
};

inline constexpr uint64_t kFirmwareLimit = 0x40000000ULL;
inline constexpr uint32_t kScanoutPitchMask = 0x1ffffu;

template <uint32_t PageSize>
constexpr bool firmware_scanout_desc(const mbox::DisplaySettings &mode, const HvsPlane &plane,
                                     FramebufferDesc &out) noexcept {
    static_assert(PageSize > 0u && (PageSize & (PageSize - 1u)) == 0u);
    // Firmware boot framebuffers are below XNU's Pi RAM aperture. Match the
    // unscaled plane to a firmware mode before using the firmware's pitch.
    if (mode.width < 640u || mode.width > 4096u || mode.height < 480u || mode.height > 2160u ||
        mode.depth != 32u || mode.virtual_width != mode.width || mode.virtual_height != mode.height ||
        plane.width != mode.width || plane.height != mode.height ||
        mode.pitch < mode.width * 4u || mode.pitch > kScanoutPitchMask || (mode.pitch & 3u) != 0u ||
        (plane.pitch != 0u && plane.pitch != mode.pitch) ||
        plane.address == 0u || plane.address >= kFirmwareLimit || (plane.address % PageSize) != 0u) {
        return false;
    }

    const uint64_t size = static_cast<uint64_t>(mode.pitch) * mode.height;
    const uint64_t mapped = (size + PageSize - 1u) & ~(static_cast<uint64_t>(PageSize) - 1u);
    if (mapped > kFirmwareLimit - plane.address) return false;
    out = {plane.address, mode.width, mode.height, mode.pitch, static_cast<uint32_t>(size)};
    return true;
}

template <uint32_t PageSize>
constexpr bool firmware_scanouts_disjoint(const FramebufferDesc &a, const FramebufferDesc &b) noexcept {
    static_assert(PageSize > 0u && (PageSize & (PageSize - 1u)) == 0u);
    const uint64_t align_mask = static_cast<uint64_t>(PageSize) - 1u;
    const uint64_t a_end = (a.phys_addr + a.size + align_mask) & ~align_mask;
    const uint64_t b_end = (b.phys_addr + b.size + align_mask) & ~align_mask;
    return a_end <= b.phys_addr || b_end <= a.phys_addr;
}

constexpr bool native_display_swap(const FramebufferDesc &output, const uint32_t src[4],
                                   const uint32_t dst[4]) noexcept {
    return src[0] == 0u && src[1] == 0u && src[2] == output.width && src[3] == output.height &&
           dst[0] == 0u && dst[1] == 0u && dst[2] == output.width && dst[3] == output.height;
}

} // namespace pectin::display

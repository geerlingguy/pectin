#pragma once

#include "cyw43455_control.hpp"

namespace pectin::wifi::native {

inline constexpr int kIoctlSupportedChannels = 27;
inline constexpr size_t kSupportedChannelBytes = 0x12d8;
inline constexpr size_t kChannelIncludeFlagsOffset = 0x12c8;
inline constexpr size_t kChannelExcludeFlagsOffset = 0x12cc;
inline constexpr size_t kChannelCountryRequestedOffset = 0x12d1;
inline constexpr size_t kChannelCountryOffset = 0x12d2;
inline constexpr uint16_t kChannel20Mhz = 0x02, kChannel2Ghz = 0x08, kChannel5Ghz = 0x10;
inline constexpr uint16_t kChannelActive = 0x80, kChannelDfs = 0x100;
inline constexpr unsigned kFirmwareScanChannelMax = 14 + (196 - 34 + 1);

struct FirmwareScanChannel {
    uint16_t chanspec;
    uint16_t flags;
};

struct FirmwareScanChannels {
    unsigned count;
    char country[4];
    FirmwareScanChannel entries[kFirmwareScanChannelMax];
};

constexpr uint16_t primary_scan_chanspec(uint32_t number, uint32_t flags) noexcept {
    switch (flags & (kChannel2Ghz | kChannel5Ghz)) {
    case kChannel2Ghz:
        return number >= 1 && number <= 14 ? static_cast<uint16_t>(0x1000u | number) : 0;
    case kChannel5Ghz:
        return number >= 34 && number <= 196 ? static_cast<uint16_t>(0xd000u | number) : 0;
    default:
        return 0;
    }
}

// The little-endian list starts with a count followed by 32-bit D11 chanspecs.
constexpr bool parse_firmware_scan_channels(ByteView wire, FirmwareScanChannels &channels) noexcept {
    channels.count = 0;
    if (!wire.bytes || wire.count < 4) return false;
    const uint32_t count = load_le32(wire.bytes);
    if (count > (wire.count - 4) / 4) return false;
    bool seen[197]{};
    for (unsigned index = 0; index < count; ++index) {
        const uint32_t spec = load_le32(wire.bytes + 4 + 4 * index);
        const unsigned number = spec & 0xffu;
        const uint16_t band = (spec & 0xc000u) ? kChannel5Ghz : kChannel2Ghz;
        const auto primary = primary_scan_chanspec(number, band);
        if (!primary || spec != primary || seen[number]) continue;
        seen[number] = true;
        channels.entries[channels.count++] = {static_cast<uint16_t>(spec), static_cast<uint16_t>(band | kChannel20Mhz)};
    }
    return channels.count != 0;
}

// Broadcom per_chan_info defines hardware/software validity and TX restrictions.
constexpr uint16_t firmware_scan_flags(uint16_t flags, uint32_t info) noexcept {
    constexpr uint32_t valid = (1u << 0) | (1u << 1);
    constexpr uint32_t radar = 1u << 3;
    constexpr uint32_t tx_restricted = radar | (1u << 4) | (1u << 5) | (1u << 6);
    if ((info & valid) != valid) return 0;
    if (info & radar) flags |= kChannelDfs;
    if (!(info & tx_restricted)) flags |= kChannelActive;
    return flags;
}

constexpr bool read_firmware_country(ByteView country, char (&code)[4]) noexcept {
    if (!country.bytes || country.count < 4 || country.bytes[3] != 0) return false;
    const auto valid = [](uint8_t c) { return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'); };
    if (!valid(country.bytes[0]) || !valid(country.bytes[1]) ||
        (country.bytes[2] && !valid(country.bytes[2]))) return false;
    for (unsigned i = 0; i < 4; ++i) code[i] = static_cast<char>(country.bytes[i]);
    return true;
}

constexpr bool channel_country_matches(const FirmwareScanChannels &channels, const uint8_t *data) noexcept {
    if (!data[kChannelCountryRequestedOffset]) return true;
    if (!channels.country[0]) return false;
    for (unsigned i = 0; i < 3; ++i)
        if (data[kChannelCountryOffset + i] != static_cast<uint8_t>(channels.country[i])) return false;
    return true;
}

constexpr unsigned write_supported_channels(const FirmwareScanChannels &channels, uint8_t *data) noexcept {
    uint32_t include = load_le32(data + kChannelIncludeFlagsOffset);
    const uint32_t exclude = load_le32(data + kChannelExcludeFlagsOffset);
    if (!include && !exclude) {
        include = UINT32_MAX;
        store_le32(data + kChannelIncludeFlagsOffset, include);
    }
    unsigned count = 0;
    for (unsigned i = 0; i < channels.count; ++i) {
        const auto channel = channels.entries[i];
        if (!(channel.flags & include) || (channel.flags & exclude)) continue;
        auto *entry = data + 8 + 12 * count++;
        store_le32(entry, 1);
        store_le32(entry + 4, channel.chanspec & 0xffu);
        store_le32(entry + 8, channel.flags);
    }
    store_le32(data, 1);
    store_le32(data + 4, count);
    return count;
}

static_assert(8 + 12 * kFirmwareScanChannelMax <= kChannelIncludeFlagsOffset);
static_assert(kChannelCountryOffset + 3 <= kSupportedChannelBytes);

} // namespace pectin::wifi::native

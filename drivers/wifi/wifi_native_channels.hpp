#pragma once

#include "cyw43455_scan.hpp"

namespace pectin::wifi::native {

inline constexpr int kIoctlSupportedChannels = 27;
inline constexpr size_t kSupportedChannelBytes = 0x12d8;
inline constexpr size_t kChannelIncludeFlagsOffset = 0x12c8;
inline constexpr unsigned kSupportedChannelMax = (kChannelIncludeFlagsOffset - 8) / 12;
inline constexpr size_t kChannelExcludeFlagsOffset = 0x12cc;
inline constexpr size_t kChannelCountryRequestedOffset = 0x12d1;
inline constexpr size_t kChannelCountryOffset = 0x12d2;
inline constexpr uint16_t kChannel20Mhz = 0x02, kChannel2Ghz = 0x08, kChannel5Ghz = 0x10;
inline constexpr uint16_t kChannelActive = 0x80, kChannelDfs = 0x100;
inline constexpr uint16_t kChannel40Mhz = 0x04, kChannelExtensionAbove = 0x200, kChannel80Mhz = 0x400;
inline constexpr unsigned kFirmwareScanChannelMax = 14 + (196 - 34 + 1);

struct FirmwareScanChannel {
    uint16_t chanspec;
    uint16_t flags;
    uint16_t widths; // Wider channels: kChannel40Mhz (extension below), kChannelExtensionAbove, kChannel80Mhz.
};

struct FirmwareScanChannels {
    unsigned count;
    char country[4];
    FirmwareScanChannel entries[kFirmwareScanChannelMax];
};

// Firmware API >= 2 and the Apple 26B131 reader share this 2.4/5 GHz encoding.
constexpr unsigned wcl_primary_channel(uint16_t chanspec) noexcept {
    const unsigned center = chanspec & 0xffu;
    const unsigned band = chanspec & 0xc000u;
    const unsigned width = (chanspec >> 11) & 7u;
    const unsigned sideband = (chanspec >> 8) & 7u;
    if ((band != 0 && band != 0xc000u) || width < 2 || width > 5 || (band == 0 && width > 3)) return 0;
    const unsigned subchannels = 1u << (width - 2);
    if (sideband >= subchannels) return 0;
    const int primary = static_cast<int>(center + 4 * sideband) - static_cast<int>(2 * (subchannels - 1));
    if (band == 0) return primary >= 1 && primary <= 14 ? primary : 0;
    return primary > 14 && primary <= 196 ? primary : 0;
}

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

constexpr uint16_t wide_channel_flag(uint32_t chanspec) noexcept {
    switch ((chanspec >> 11) & 7u) {
    case 3: return (chanspec & 0x700u) ? kChannel40Mhz : kChannelExtensionAbove;
    case 4: return kChannel80Mhz;
    default: return 0;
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
        channels.entries[channels.count++] = {static_cast<uint16_t>(spec), static_cast<uint16_t>(band | kChannel20Mhz), 0};
    }
    for (unsigned index = 0; index < count; ++index) {
        const uint32_t spec = load_le32(wire.bytes + 4 + 4 * index);
        const unsigned number = spec > 0xffffu ? 0 : wcl_primary_channel(static_cast<uint16_t>(spec));
        const uint16_t width = wide_channel_flag(spec);
        for (unsigned entry = 0; number && width && entry < channels.count; ++entry)
            if ((channels.entries[entry].chanspec & 0xffu) == number) channels.entries[entry].widths |= width;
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
        // Like Apple's driver, one entry for each width.
        const uint16_t common = channel.flags & static_cast<uint16_t>(~kChannel20Mhz);
        const uint16_t entries[]{
            channel.flags,
            static_cast<uint16_t>(channel.widths & kChannel40Mhz ? common | kChannel40Mhz : 0),
            static_cast<uint16_t>(channel.widths & kChannelExtensionAbove
                ? common | kChannel40Mhz | kChannelExtensionAbove : 0),
            static_cast<uint16_t>(channel.widths & kChannel80Mhz ? common | kChannel80Mhz : 0),
        };
        for (const auto flags : entries) {
            if (!(flags & include) || (flags & exclude) || count == kSupportedChannelMax) continue;
            auto *entry = data + 8 + 12 * count++;
            store_le32(entry, 1);
            store_le32(entry + 4, channel.chanspec & 0xffu);
            store_le32(entry + 8, flags);
        }
    }
    store_le32(data, 1);
    store_le32(data + 4, count);
    return count;
}

static_assert(kFirmwareScanChannelMax <= kSupportedChannelMax);
static_assert(kChannelCountryOffset + 3 <= kSupportedChannelBytes);

} // namespace pectin::wifi::native

#include "wifi_native_wcl_scan.hpp"
#include "cyw43455_station.hpp"

namespace pectin::wifi::native {
namespace {

constexpr unsigned kChannelCount = 0x54, kChannelFirst = 0x58, kChannelStride = 12;
constexpr unsigned kSsidCount = 0x1318, kSsidFirst = 0x131c, kSsidStride = 56;
constexpr unsigned kSsidMax = 10;

void copy_bytes(uint8_t *out, const uint8_t *in, size_t count) noexcept {
    for (size_t index = 0; index < count; ++index) out[index] = in[index];
}

} // namespace

// Firmware API >= 2 and the Apple 26B131 reader share this 2.4/5 GHz encoding.
unsigned wcl_primary_channel(uint16_t chanspec) noexcept {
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

bool WclScanRequest::channel_at(unsigned index, WclChannel &out) const noexcept {
    if (!channels.bytes || index >= channel_count || index >= channels.count / kChannelStride) return false;
    const auto *channel = channels.bytes + index * kChannelStride;
    out = {load_le32(channel), load_le32(channel + 4), load_le32(channel + 8)};
    return true;
}

bool WclScanRequest::ssid_at(unsigned index, ByteView &out) const noexcept {
    if (!ssids.bytes || index >= ssid_count || index >= ssids.count / kSsidStride) return false;
    const auto *entry = ssids.bytes + index * kSsidStride;
    const unsigned length = load_le32(entry + 4);
    if (length > 32) return false;
    out = {entry + 8, length};
    return true;
}

bool read_wcl_scan_request(ByteView wire, WclScanRequest &out) noexcept {
    if (!wire.bytes || wire.count != kWclScanRequestBytes) return false;
    const unsigned channels = load_le32(wire.bytes + kChannelCount);
    const unsigned ssids = load_le32(wire.bytes + kSsidCount);
    if (channels > (kSsidCount - kChannelFirst) / kChannelStride || ssids > kSsidMax) return false;
    WclScanRequest request{wire.bytes[4] != 0, load_le32(wire.bytes + 0x40), {}, channels, ssids,
                           {wire.bytes + kChannelFirst, channels * kChannelStride},
                           {wire.bytes + kSsidFirst, ssids * kSsidStride}};
    copy_bytes(request.bssid, wire.bytes + 0x14, sizeof(request.bssid));
    for (unsigned index = 0; index < ssids; ++index) {
        ByteView ssid{};
        if (!request.ssid_at(index, ssid)) return false;
    }
    out = request;
    return true;
}

size_t write_wcl_beacon(const ScanBss &bss, uint8_t *destination, size_t capacity) noexcept {
    const auto ies = bss.information_elements;
    const unsigned channel = wcl_primary_channel(bss.chanspec);
    if (!destination || capacity < kWclBeaconHeaderBytes || !channel ||
        (bss.control_channel && bss.control_channel != channel) || !unicast_bssid(bss.bssid) ||
        bss.ssid.count > 32 || (bss.ssid.count && !bss.ssid.bytes) || bss.rssi >= 0 || bss.rssi < -127 ||
        ies.count > kWclBeaconIeMax || ies.count > capacity - kWclBeaconHeaderBytes ||
        (ies.count && (!ies.bytes || !valid_ies(ies)))) return 0;

    for (size_t index = 0; index < kWclBeaconHeaderBytes; ++index) destination[index] = 0;
    store_le32(destination, static_cast<uint32_t>(ies.count));
    store_le16(destination + 0x04, bss.chanspec);
    copy_bytes(destination + 0x06, bss.ssid.bytes, bss.ssid.count);
    destination[0x26] = static_cast<uint8_t>(bss.ssid.count);
    destination[0x27] = static_cast<uint8_t>(channel);
    copy_bytes(destination + 0x29, bss.bssid, sizeof(bss.bssid));
    store_le32(destination + 0x30, static_cast<uint32_t>(bss.rssi));
    store_le16(destination + 0x34, static_cast<uint16_t>(bss.phy_noise));
    store_le16(destination + 0x36, static_cast<uint16_t>(bss.snr));
    store_le16(destination + 0x38, bss.beacon_interval);
    store_le16(destination + 0x3a, bss.capability);
    // The version-109 record carries SSID, PHY noise and SNR.
    const unsigned flags = 0x3002u | ((bss.firmware_flags & 4u) << 4);
    store_le32(destination + 0x40, flags);
    copy_bytes(destination + kWclBeaconHeaderBytes, ies.bytes, ies.count);
    return kWclBeaconHeaderBytes + ies.count;
}

uint32_t wcl_scan_status(uint32_t firmware_status) noexcept {
    if (!firmware_status) return 0;
    return firmware_status <= 255 ? 0xe0820400u | firmware_status : 0xe3ff8100u;
}

} // namespace pectin::wifi::native

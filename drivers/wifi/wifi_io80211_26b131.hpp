#pragma once

#include "cyw43455_control.hpp"

namespace pectin::wifi::native {

inline constexpr size_t kCardCapabilityBytes = 0x1c;
inline constexpr uint32_t kMessageCountryChanged = 0x0b;
inline constexpr uint32_t kMessageLinkQuality = 0x27;
inline constexpr size_t kLinkQualityBytes = 0x250;
inline constexpr uint32_t kMessageDriverAvailable = 0x37;
inline constexpr size_t kDriverAvailabilityBytes = 0xf8;
inline constexpr uint32_t kMessageDeauthDisassoc = 0xcb;
inline constexpr size_t kDeauthDisassocBytes = 20;
inline constexpr uint32_t kMessageAssocComplete = 0xd3;
inline constexpr size_t kAssocEventBytes = 28;
inline constexpr uint32_t kMessageSetSsidComplete = 0xd4;
inline constexpr size_t kSetSsidEventBytes = 20;
inline constexpr uint32_t kMessageConnectComplete = 0xd5;
inline constexpr size_t kConnectCompleteBytes = 164;
inline constexpr uint32_t kMessageLinkStatusInd = 0xd8;
inline constexpr size_t kLinkStatusIndBytes = 16;
inline constexpr size_t kChannelDataBytes = 16;
inline constexpr size_t kRateDataBytes = 24;
inline constexpr size_t kCipherKeyBytes = 148;

constexpr bool write_card_capabilities(uint8_t *destination, size_t capacity) noexcept {
    if (!destination || capacity < kCardCapabilityBytes) return false;
    for (size_t i = 0; i < kCardCapabilityBytes; ++i) destination[i] = 0;
    store_le32(destination, 1);
    // Match verified CYW43455 WPA2-PSK/CCMP + 802.11n/ac + async SCAN_DONE capabilities on 26B131.
    // byte 4: TKIP | AES | AES_CCM | PMGT (0x4e)
    // byte 5: SHSLOT | SHPREAMBLE | WPA1 | WPA2 | WPA (0xe6)
    // byte 6: WME | SHORT_GI_20 | SHORT_GI_40 (0x61)
    // byte 9: 0x40 (bit 46: required by Apple80211Scan to wait on SCAN_DONE semaphore for live scans)
    // byte 12..13: 0x0201 (stock AppleBCMWLANCore base capability bits)
    destination[4] = 0x4eu;
    destination[5] = 0xe6u;
    destination[6] = 0x61u;
    destination[9] = 0x40u;
    destination[12] = 0x01u;
    destination[13] = 0x02u;
    return true;
}

constexpr void write_assoc_event(uint8_t (&destination)[kAssocEventBytes], uint16_t status, uint16_t reason,
                                 bool is_assoc, const uint8_t *bssid) noexcept {
    for (auto &byte : destination) byte = 0;
    store_le16(destination + 0, status);
    store_le16(destination + 2, reason);
    destination[4] = is_assoc ? 1u : 0u;
    if (bssid) {
        for (unsigned i = 0; i < 6; ++i) destination[5 + i] = bssid[i];
    }
    if (status) store_le32(destination + 20, 0xe0820400u | (status & 0xffu));
    if (reason) store_le32(destination + 24, 0xe0821000u + reason);
}

constexpr void write_set_ssid_event(uint8_t (&destination)[kSetSsidEventBytes], uint16_t status, uint16_t reason,
                                    const uint8_t *bssid) noexcept {
    for (auto &byte : destination) byte = 0;
    store_le16(destination + 0, status);
    store_le16(destination + 2, reason);
    if (bssid) {
        for (unsigned i = 0; i < 6; ++i) destination[4 + i] = bssid[i];
    }
    if (status) store_le32(destination + 12, 0xe0820400u | (status & 0xffu));
    if (reason) store_le32(destination + 16, 0xe0821000u + reason);
}

constexpr void write_connect_complete_event(uint8_t (&destination)[kConnectCompleteBytes], uint16_t status,
                                            uint16_t reason, const uint8_t *bssid) noexcept {
    for (auto &byte : destination) byte = 0;
    store_le16(destination + 0, status);
    store_le16(destination + 2, reason);
    if (bssid) {
        for (unsigned i = 0; i < 6; ++i) destination[4 + i] = bssid[i];
    }
}

constexpr void write_link_status_ind(uint8_t (&destination)[kLinkStatusIndBytes],
                                     const uint8_t *bssid, bool link_up, uint32_t reason) noexcept {
    for (auto &byte : destination) byte = 0;
    if (bssid) {
        for (unsigned i = 0; i < 6; ++i) destination[i] = bssid[i];
    }
    destination[6] = link_up ? 1u : 0u;
    destination[7] = 0u;
    const uint32_t mapped = (reason >= 1u && reason <= 9u) ? (reason - 1u) : 0xffu;
    store_le32(destination + 8, mapped);
}

constexpr void write_deauth_disassoc_event(uint8_t (&destination)[kDeauthDisassocBytes], uint16_t reason,
                                           const uint8_t *bssid, bool is_deauth) noexcept {
    for (auto &byte : destination) byte = 0;
    store_le16(destination + 8, reason);
    if (bssid) {
        for (unsigned i = 0; i < 6; ++i) destination[10 + i] = bssid[i];
    }
    destination[16] = is_deauth ? 1u : 0u;
}

constexpr bool write_channel_data(uint8_t *destination, size_t capacity, uint32_t channel, uint32_t flags) noexcept {
    if (!destination || capacity < kChannelDataBytes || !channel) return false;
    store_le32(destination + 0, 1);
    store_le32(destination + 4, 1);
    store_le32(destination + 8, channel);
    store_le32(destination + 12, flags);
    return true;
}

constexpr bool write_rate_data(uint8_t *destination, size_t capacity, uint32_t mbps) noexcept {
    if (!destination || capacity < kRateDataBytes) return false;
    for (size_t i = 0; i < kRateDataBytes; ++i) destination[i] = 0;
    store_le32(destination + 0, 1);
    store_le32(destination + 4, 1);
    store_le32(destination + 8, mbps);
    return true;
}

// The firmware's nrate word, decoded like 26B131 AppleBCMWLANCore::getMCS_VHT, getMCS, getNSS and getGUARD_INTERVAL.
struct RateDetails {
    enum class Kind : uint8_t { Legacy, Ht, Vht } kind;
    uint8_t mcs;
    uint8_t streams;
    uint16_t width_mhz;
    uint16_t guard_ns;
};

constexpr RateDetails decode_nrate(uint32_t word) noexcept {
    RateDetails out{RateDetails::Kind::Legacy, 0, 0, 0, 800};
    const uint32_t encoding = (word >> 24) & 7u, width = (word >> 16) & 7u;
    if (width >= 1 && width <= 4) out.width_mhz = static_cast<uint16_t>(10u << width);
    if (encoding == 1) {
        out.kind = RateDetails::Kind::Ht;
        out.mcs = word & 0x7fu;
        out.streams = static_cast<uint8_t>(out.mcs < 32 ? out.mcs / 8 + 1 : 0);
    } else if (encoding == 2) {
        out.kind = RateDetails::Kind::Vht;
        out.mcs = word & 0xfu;
        out.streams = (word >> 4) & 0xfu;
    } else {
        return out;
    }
    if (word & 0x800000u) out.guard_ns = 400;
    return out;
}

constexpr void write_mcs_data(uint8_t (&data)[8], const RateDetails &rate) noexcept {
    const bool valid = rate.kind != RateDetails::Kind::Legacy;
    store_le32(data, valid ? 1 : 0);
    store_le32(data + 4, valid ? rate.mcs : 0);
}

constexpr void write_vht_mcs_data(uint8_t (&data)[20], const RateDetails &rate) noexcept {
    const bool valid = rate.kind == RateDetails::Kind::Vht;
    store_le32(data, valid ? 1 : 0);
    store_le32(data + 4, valid ? rate.mcs : 0);
    store_le32(data + 8, valid ? rate.streams : 0);
    store_le32(data + 12, valid ? rate.width_mhz : 0);
    store_le32(data + 16, valid ? rate.guard_ns : 0);
}

constexpr void write_driver_availability(uint8_t (&destination)[kDriverAvailabilityBytes],
                                         bool available, uint32_t reason) noexcept {
    for (auto &byte : destination) byte = 0;
    store_le32(destination, 3);
    store_le32(destination + 0x08, available ? 1 : 0);
    store_le32(destination + 0x10, reason);
}

// 26B131 AppleBCMWLANCore::getRSSI writes 52 bytes and reports version 1.
// The single-measurement path returns the same dBm at offsets 0x0c and 0x1c.
inline constexpr size_t kRssiBytes = 52;

constexpr bool write_rssi(uint8_t *destination, size_t capacity, int16_t dbm) noexcept {
    if (!destination || capacity < kRssiBytes || dbm >= 0 || dbm < -127) return false;
    for (size_t i = 0; i < kRssiBytes; ++i) destination[i] = 0;
    store_le32(destination, 1);
    store_le32(destination + 0x04, 1);
    store_le32(destination + 0x0c, static_cast<uint32_t>(dbm));
    store_le32(destination + 0x1c, static_cast<uint32_t>(dbm));
    return true;
}

struct LinkQuality {
    int16_t rssi;
    int16_t noise;
    uint32_t tx_packets; // Packets since the previous report.
    uint32_t rx_packets;
};

// 26B131 AppleBCMWLANCore::postLQMEvent. WCLNetManager leaves the network when 60 seconds pass
// without a report that has beacons, or without one that has traffic.
constexpr bool write_link_quality(uint8_t (&destination)[kLinkQualityBytes], const LinkQuality &link) noexcept {
    for (auto &byte : destination) byte = 0;
    if (link.rssi >= 0 || link.rssi < -127) return false;
    destination[0] = 1;
    store_le32(destination + 4, static_cast<uint32_t>(static_cast<int32_t>(link.rssi)));
    if (link.noise < 0 && link.noise >= -127) {
        destination[11] = 1;
        store_le16(destination + 12, static_cast<uint16_t>(link.rssi > link.noise ? link.rssi - link.noise : 0));
        destination[14] = 1;
        store_le16(destination + 16, static_cast<uint16_t>(link.noise));
    }
    store_le32(destination + 108, link.tx_packets);
    store_le32(destination + 116, link.rx_packets);
    store_le32(destination + 120, 1); // Beacons received. The firmware gives no count, only that there were some.
    destination[128] = 1; // Beacon fields valid.
    destination[129] = 1; // Packet fields valid.
    destination[560] = 1;
    destination[561] = 1;
    return true;
}

} // namespace pectin::wifi::native

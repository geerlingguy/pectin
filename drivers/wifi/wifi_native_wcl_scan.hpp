#pragma once

#include "cyw43455_scan.hpp"

namespace pectin::wifi::native {

inline constexpr uint32_t kWclScanRequest = 441;
inline constexpr size_t kWclScanRequestBytes = 0x1550;
inline constexpr uint32_t kWclBeacon = 0xc9;
inline constexpr uint32_t kWclScanDone = 0xed;
inline constexpr size_t kWclBeaconHeaderBytes = 0x44;
inline constexpr size_t kWclBeaconIeMax = 2048;
inline constexpr size_t kWclBeaconBytesMax = kWclBeaconHeaderBytes + kWclBeaconIeMax;

struct WclChannel {
    uint32_t version;
    uint32_t number;
    uint32_t flags;
};

struct WclScanRequest {
    bool private_address;
    uint32_t scan_type;
    uint8_t bssid[6];
    unsigned channel_count;
    unsigned ssid_count;
    // The channel and SSID records borrow the request buffer.
    ByteView channels;
    ByteView ssids;

    bool channel_at(unsigned index, WclChannel &out) const noexcept;
    bool ssid_at(unsigned index, ByteView &out) const noexcept;
};

bool read_wcl_scan_request(ByteView wire, WclScanRequest &out) noexcept;
unsigned wcl_primary_channel(uint16_t chanspec) noexcept;
size_t write_wcl_beacon(const ScanBss &bss, uint8_t *destination, size_t capacity) noexcept;
uint32_t wcl_scan_status(uint32_t firmware_status) noexcept;

} // namespace pectin::wifi::native

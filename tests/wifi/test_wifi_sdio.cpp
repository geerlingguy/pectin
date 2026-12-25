#include "cyw43455_backplane.hpp"
#include "cyw43455_control.hpp"
#include "cyw43455_nvram.hpp"
#include "cyw43455_scan.hpp"
#include "cyw43455_station.hpp"
#include "sdio_protocol.hpp"
#include "wifi_boot_firmware.hpp"
#include "wifi_io80211_26b131.hpp"

#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string_view>
#include <vector>

using namespace pectin::sdio;
using namespace pectin::wifi;

#define CHECK(condition) do { \
    if (!(condition)) { \
        std::fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); \
        std::abort(); \
    } \
} while (false)

namespace {

void native_availability_and_card_capabilities() {
    constexpr uint32_t powered_on = 0xe0821803;
    constexpr uint32_t offline = 0xe00002d9;
    uint8_t event[native::kDriverAvailabilityBytes];
    std::memset(event, 0x5a, sizeof(event));
    native::write_driver_availability(event, true, powered_on);
    CHECK(load_le32(event) == 3);
    CHECK(load_le32(event + 0x08) == 1);
    CHECK(load_le32(event + 0x10) == powered_on);
    CHECK(load_le32(event + 0x04) == 0 && load_le32(event + 0x0c) == 0);
    for (size_t i = 0x14; i < sizeof(event); ++i) CHECK(event[i] == 0);
    native::write_driver_availability(event, false, offline);
    CHECK(load_le32(event + 0x08) == 0 && load_le32(event + 0x10) == offline);

    uint8_t caps[native::kCardCapabilityBytes + 1];
    std::memset(caps, 0x5a, sizeof(caps));
    CHECK(!native::write_card_capabilities(caps, native::kCardCapabilityBytes - 1));
    CHECK(caps[0] == 0x5a);
    CHECK(!native::write_card_capabilities(nullptr, native::kCardCapabilityBytes));
    CHECK(native::write_card_capabilities(caps, sizeof(caps)));
    // 26B131 station capabilities include asynchronous scan completion.
    constexpr uint8_t expected[native::kCardCapabilityBytes] = {
        1, 0, 0, 0, 0x4e, 0xe6, 0x61, 0, 0, 0x40, 0, 0, 1, 2
    };
    CHECK(std::memcmp(caps, expected, sizeof(expected)) == 0);
    CHECK(caps[native::kCardCapabilityBytes] == 0x5a);
}

void native_rssi_response() {
    uint8_t bytes[native::kRssiBytes + 1];
    std::memset(bytes, 0x5a, sizeof(bytes));
    CHECK(!native::write_rssi(bytes, native::kRssiBytes - 1, -39));
    CHECK(!native::write_rssi(bytes, sizeof(bytes), -128));
    CHECK(!native::write_rssi(bytes, sizeof(bytes), 0));
    CHECK(!native::write_rssi(nullptr, sizeof(bytes), -39));
    CHECK(bytes[0] == 0x5a && bytes[native::kRssiBytes - 1] == 0x5a);
    CHECK(native::write_rssi(bytes, sizeof(bytes), -39));
    CHECK(load_le32(bytes) == 1 && load_le32(bytes + 4) == 1 && load_le32(bytes + 8) == 0);
    CHECK(load_le32(bytes + 0x0c) == 0xffffffd9 && load_le32(bytes + 0x1c) == 0xffffffd9);
    CHECK(load_le32(bytes + 0x10) == 0 && load_le32(bytes + 0x20) == 0 &&
          bytes[native::kRssiBytes] == 0x5a);
}

void native_link_quality_report() {
    uint8_t event[native::kLinkQualityBytes];
    std::memset(event, 0x5a, sizeof(event));
    CHECK(native::write_link_quality(event, {-63, -92, 7, 9}));
    // WCLNetManager::handleLqmUpdate reads these fields to keep the connection.
    CHECK(sizeof(event) == 592 && event[560] && event[561]);
    CHECK(event[128] && load_le32(event + 120) != 0);
    CHECK(load_le32(event + 108) == 7 && load_le32(event + 100) == 0 && load_le32(event + 116) == 9);
    CHECK(event[0] == 1 && load_le32(event + 4) == 0xffffffc1);
    CHECK(event[11] == 1 && load_le16(event + 12) == 29);
    CHECK(event[14] == 1 && load_le16(event + 16) == 0xffa4);
    // Unknown fields stay empty, so macOS does not take them for measurements.
    CHECK(event[8] == 0 && event[18] == 0 && event[164] == 0 && event[400] == 0 && event[420] == 0);

    CHECK(native::write_link_quality(event, {-63, 0, 0, 0}));
    CHECK(event[11] == 0 && event[14] == 0 && load_le32(event + 108) == 0 && load_le32(event + 116) == 0);
    CHECK(!native::write_link_quality(event, {0, -92, 1, 1}) && !native::write_link_quality(event, {-128, -92, 1, 1}));
    for (const auto byte : event) CHECK(byte == 0);
}

void firmware_roam_bss() {
    constexpr uint8_t ssid[]{'P', 'i', '5'};
    constexpr uint8_t peer[]{2, 0x7a, 0xa4, 0x93, 0xcd, 0xe2};
    constexpr uint8_t old_peer[]{0, 0x7a, 0xa4, 0x93, 0xcd, 0xe2};
    constexpr uint8_t rsn[]{48, 20, 1, 0, 0, 15, 172, 4, 1, 0, 0, 15, 172, 4,
                            1, 0, 0, 15, 172, 2, 0, 0};
    uint8_t response[4 + 128 + sizeof(rsn)]{};
    uint8_t *record = response + 4; // WLC_GET_BSS_INFO's size prefix.
    store_le32(response, sizeof(response));
    store_le32(record, 109);
    store_le32(record + 4, sizeof(response) - 4);
    std::memcpy(record + 8, peer, sizeof(peer));
    record[18] = sizeof(ssid);
    std::memcpy(record + 19, ssid, sizeof(ssid));
    store_le16(record + 72, 0xe16a);
    record[88] = 104;
    store_le16(record + 116, 128);
    store_le32(record + 120, sizeof(rsn));
    std::memcpy(record + 128, rsn, sizeof(rsn));

    ScanBss bss{};
    const ByteView expected_ssid{ssid, sizeof(ssid)};
    CHECK(!parse_bss_info({record, sizeof(response) - 5}, bss));
    CHECK(parse_bss_info({record, sizeof(response) - 4}, bss));
    CHECK(validate_wpa2_roam(bss, expected_ssid, peer, peer));
    CHECK(!validate_wpa2_roam(bss, expected_ssid, peer, old_peer));
    CHECK(!validate_wpa2_roam(bss, expected_ssid, old_peer, old_peer));
    record[19] = 'Z';
    CHECK(!validate_wpa2_roam(bss, expected_ssid, peer, peer));
    record[19] = 'P';
    record[128 + 19] = 8; // SAE-only BSS, no automatic authentication change.
    CHECK(!validate_wpa2_roam(bss, expected_ssid, peer, peer));
}

void station_frames() {
    native_rssi_response();
    native_link_quality_report();
    native_availability_and_card_capabilities();
    firmware_roam_bss();
    const uint8_t ssid[]{'P', 'i', 0x20, '5'};
    StationBss bss{};
    bss.chanspec = 0x100b;
    bss.bssid[0] = 2;
    bss.bssid[5] = 7;
    const uint8_t other_bssid[]{2, 0, 0, 0, 0, 8};
    const uint8_t multicast[]{1, 0, 0, 0, 0, 8};
    CHECK(matches_bssid(kAnyBssid, bss.bssid));
    CHECK(matches_bssid(bss.bssid, bss.bssid));
    CHECK(!matches_bssid(bss.bssid, other_bssid));
    CHECK(!matches_bssid(kAnyBssid, multicast) && !matches_bssid(kAnyBssid, kAnyBssid));
    uint8_t join[70];
    pack_station_join(join, {ssid, sizeof(ssid)}, bss);
    CHECK(load_le32(join) == sizeof(ssid) && std::memcmp(join + 4, ssid, sizeof(ssid)) == 0);
    CHECK(join[36] == 255 && join[37] == 0 && join[38] == 0 && join[39] == 0);
    for (unsigned i = 40; i < 56; ++i) CHECK(join[i] == 255);
    CHECK(std::memcmp(join + 56, bss.bssid, 6) == 0 && join[62] == 0 && join[63] == 0);
    CHECK(load_le32(join + 64) == 1 && load_le16(join + 68) == bss.chanspec);
    bss.chanspec = 0xe16a; // 80 MHz, center 106, control channel 104.
    bss.channel = 104;
    pack_station_join(join, {ssid, sizeof(ssid)}, bss);
    CHECK(load_le16(join + 68) == 0xd068);
    bss.channel = 0;
    CHECK(station_join_chanspec(bss) == 0xd068); // derive from center and sideband
    bss.chanspec = 0;
    CHECK(!station_join_chanspec(bss));

    uint8_t packet[kStationFrameHead + 14]{};
    pack_station_data(packet, sizeof(packet), 255);
    SdpcmHeader header{};
    CHECK(parse_sdpcm_header(packet, sizeof(packet), header));
    CHECK(header.size == sizeof(packet) && header.channel == 2 && header.offset == kSdpcmHeader);
    CHECK(packet[4] == 255 && !header.credit && !header.flow);
    BdcFrame data{};
    CHECK(parse_bdc({packet + header.offset, sizeof(packet) - header.offset}, data));
    CHECK(data.interface == 0 && data.ethernet.count == 14 && data.ethernet.bytes == packet + kStationFrameHead);

    uint8_t rsn[]{48, 20, 1, 0, 0, 15, 172, 4, 1, 0, 0, 15, 172, 4,
                  1, 0, 0, 15, 172, 2, 0, 0};
    CHECK(rsn_personal({rsn, sizeof(rsn)}, false));
    for (size_t size = 0; size < sizeof(rsn); ++size) CHECK(!rsn_personal({rsn, size}, false));
    rsn[20] = 0x40; // Protected management frames required.
    CHECK(!rsn_personal({rsn, sizeof(rsn)}, false));
    rsn[20] = 0x80; // Protected management frames optional.
    CHECK(rsn_personal({rsn, sizeof(rsn)}, false));
    rsn[19] = 8; // SAE only.
    CHECK(!rsn_personal({rsn, sizeof(rsn)}, false));
    CHECK(rsn_personal({rsn, sizeof(rsn)}, true));
    rsn[20] = 0;
    CHECK(!rsn_personal({rsn, sizeof(rsn)}, true));
    rsn[20] = 0xc0;
    CHECK(rsn_personal({rsn, sizeof(rsn)}, true));
    rsn[9] = 255; // Malformed pairwise count.
    CHECK(!rsn_personal({rsn, sizeof(rsn)}, false));

    uint8_t key[16]{1, 2, 3};
    uint8_t rsc[]{1, 2, 3, 4, 5, 6};
    uint8_t key_wire[kWsecKeyBytes];
    pack_ccmp_key(key_wire, bss.bssid, 0, key, nullptr);
    CHECK(load_le32(key_wire) == 0 && load_le32(key_wire + 4) == 16);
    CHECK(std::memcmp(key_wire + 8, key, sizeof(key)) == 0);
    CHECK(load_le32(key_wire + 112) == 4 && load_le32(key_wire + 116) == 0 &&
          load_le32(key_wire + 132) == 0);
    CHECK(std::memcmp(key_wire + 156, bss.bssid, 6) == 0);
    pack_ccmp_key(key_wire, nullptr, 2, key, rsc);
    CHECK(load_le32(key_wire) == 2 && load_le32(key_wire + 116) == 2 && load_le32(key_wire + 132) == 1);
    CHECK(load_le32(key_wire + 140) == 0x06050403 && load_le16(key_wire + 144) == 0x0201);
    CHECK(!load_le32(key_wire + 156));
    pack_ccmp_key(key_wire, nullptr, 2, nullptr, nullptr);
    CHECK(load_le32(key_wire) == 2 && load_le32(key_wire + 4) == 0 && load_le32(key_wire + 112) == 0);

    uint8_t eapol[20]{};
    eapol[12] = 0x88;
    eapol[13] = 0x8e;
    eapol[17] = 2;
    CHECK(eapol_frame({eapol, sizeof(eapol)}));
    CHECK(!eapol_frame({eapol, sizeof(eapol) - 1}));

    uint8_t legacy[16]{0x41, 0x10, 0x09};
    legacy[8] = 1u << 5; // ESCAN_RESULT.
    uint8_t events[4 + kExtendedEventBytes];
    pack_sae_events(events, legacy);
    CHECK(events[0] == 1 && events[1] == 3 && events[2] == 25 && events[3] == 0);
    CHECK(!std::memcmp(events + 4, legacy, sizeof(legacy)));
    CHECK(events[4 + 23] == 0x38 && events[4 + 24] == 0);

    uint8_t auth[60];
    const ByteView expected_ssid{ssid, sizeof(ssid)};
    pack_sae_result(auth, expected_ssid, bss.bssid, nullptr);
    for (unsigned flags = 0; flags <= 2; ++flags) {
        store_le16(auth, flags);
        CHECK(parse_sae_request({auth, sizeof(auth)}, expected_ssid, bss.bssid) ==
              (flags == 2 ? SaeRequest::Abort : SaeRequest::Start));
    }
    CHECK(parse_sae_request({auth, sizeof(auth) - 1}, expected_ssid, bss.bssid) == SaeRequest::Invalid);
    CHECK(parse_sae_request({auth, sizeof(auth)}, expected_ssid, other_bssid) == SaeRequest::Invalid);
    auth[12] = 'Z';
    CHECK(parse_sae_request({auth, sizeof(auth)}, expected_ssid, bss.bssid) == SaeRequest::Invalid);
    auth[12] = ssid[0];
    store_le16(auth, 3);
    CHECK(parse_sae_request({auth, sizeof(auth)}, expected_ssid, bss.bssid) == SaeRequest::Invalid);
}

void bundled_data_and_sae() {
    // The first segment includes the outer header; the individual frame
    // lengths exclude both the outer header and the SDIO-block padding.
    uint8_t descriptors[]{80, 0, 40, 0};
    SdpcmGlom glom{};
    CHECK(parse_sdpcm_glom_descriptor(descriptors, sizeof(descriptors), glom));
    CHECK(glom.count == 2 && glom.bytes == 120 && sdpcm_round_block(glom.bytes) == 512);
    uint8_t buffer[512]{};
    pack_sdpcm_control(buffer, 116, 5);
    buffer[5] = kSdpcmGlomChannel;
    pack_sdpcm_control(buffer + 12, 64, 5);
    buffer[12 + 5] = kSdpcmDataChannel;
    pack_sdpcm_control(buffer + 80, 36, 6);
    buffer[80 + 5] = kSdpcmEventChannel;
    SdpcmHeader outer{};
    CHECK(validate_sdpcm_glom(buffer, glom, outer));
    buffer[80 + 7] = 40;
    CHECK(!validate_sdpcm_glom(buffer, glom, outer));
    buffer[80 + 7] = 12;
    buffer[5] |= 0x80;
    CHECK(!validate_sdpcm_glom(buffer, glom, outer));
    CHECK(!parse_sdpcm_glom_descriptor(descriptors, 3, glom));
    descriptors[0] = 23;
    CHECK(!parse_sdpcm_glom_descriptor(descriptors, sizeof(descriptors), glom));

    uint8_t rx_auth[16 + 24 + 6]{};
    auto *frame = rx_auth + 16;
    store_le16(frame, 0xb0);
    store_le16(frame + 24, 3);
    const auto body = sae_event_body({rx_auth, sizeof(rx_auth)});
    CHECK(body.bytes == frame + 24 && body.count == 6);
    CHECK(!sae_event_body({rx_auth, sizeof(rx_auth) - 1}).count);
    StationBss bss{};
    bss.channel = 11;
    bss.bssid[0] = 2;
    uint8_t tx[38]{};
    pack_sae_tx(tx, body, bss, 42);
    CHECK(load_le32(tx + 4) == 4000 && load_le16(tx + 8) == 6 &&
          load_le16(tx + 10) == 0xb0 && load_le16(tx + 12) == 11 && load_le32(tx + 28) == 42);
    CHECK(tx[14] == 2 && tx[20] == 2 && load_le16(tx + 32) == 3);
    uint8_t auth_result[60], ssid[]{'P', 'i'}, id[16]{0x32, 0x12};
    pack_sae_result(auth_result, {ssid, sizeof(ssid)}, bss.bssid, id);
    CHECK(load_le16(auth_result) == 4 && auth_result[2] == 2 && load_le32(auth_result + 8) == 2 &&
          auth_result[12] == 'P' && auth_result[44] == 0x32);
    pack_sae_result(auth_result, {ssid, sizeof(ssid)}, bss.bssid, nullptr);
    CHECK(load_le16(auth_result) == 3 && !auth_result[44]);

    uint8_t dhcp[42]{};
    dhcp[12] = 8; dhcp[14] = 0x45; dhcp[17] = 28; dhcp[23] = 17;
    dhcp[35] = 68; dhcp[37] = 67;
    CHECK(dhcp_frame({dhcp, sizeof(dhcp)}));
    dhcp[20] = 0x20;
    CHECK(!dhcp_frame({dhcp, sizeof(dhcp)}));
}

void cmd5_ocr() {
    // R4 recorded on the BCM2712 C0 Pi 5. NF=3, MP=0, C=0.
    CHECK(cmd5_function_count(0x30ffff00u) == 3);
    CHECK(cmd5_wlan_voltage(0x30ffff00u) == 0x00300000u);
    CHECK(cmd5_wlan_voltage(0x20300000u) == 0x00300000u);
    CHECK(cmd5_wlan_voltage(0x70300000u) == 0x00300000u);
    CHECK(cmd5_wlan_voltage(0x00000000u) == 0);
    CHECK(cmd5_wlan_voltage(0x10300000u) == 0);
    CHECK(cmd5_wlan_voltage(0x38300000u) == 0); // SD memory present
    CHECK(cmd5_wlan_voltage(0x30040000u) == 0); // No 3.3 V overlap
}

void command_fields() {
    uint32_t arg = 0;
    CHECK(direct_arg(Direction::Write, 1, 0x1000a, 0x80, true, arg));
    CHECK(arg == 0x9a001480);
    CHECK(direct_arg(Direction::Read, 0, 0x110, 0xff, false, arg));
    CHECK(arg == 0x00022000);
    CHECK(!direct_arg(Direction::Read, 0, 0, 0, true, arg));
    CHECK(!direct_arg(Direction::Read, 8, 0, 0, false, arg));
    CHECK(!direct_arg(Direction::Write, 1, 0x20000, 0, false, arg));

    CHECK(extended_arg(Direction::Read, 1, 0x8000, AddressMode::Increment,
                       TransferMode::Bytes, 4, 0, arg));
    CHECK(arg == 0x15000004);
    CHECK(extended_arg(Direction::Write, 2, 0x8000, AddressMode::Fixed,
                       TransferMode::Blocks, 2, 512, arg));
    CHECK(arg == 0xa9000002);
    CHECK(extended_arg(Direction::Read, 2, 0, AddressMode::Fixed, TransferMode::Bytes, 512, 0, arg));
    CHECK(arg == 0x20000000);
    CHECK(extended_arg(Direction::Read, 1, kMaxAddress, AddressMode::Increment,
                       TransferMode::Bytes, 1, 0, arg));
    CHECK(!extended_arg(Direction::Read, 1, kMaxAddress, AddressMode::Increment,
                        TransferMode::Bytes, 2, 0, arg));
    CHECK(extended_arg(Direction::Read, 1, kMaxAddress, AddressMode::Fixed,
                       TransferMode::Blocks, 511, 512, arg));
    CHECK(!extended_arg(Direction::Read, 1, 0, AddressMode::Fixed, TransferMode::Blocks, 512, 512, arg));
    CHECK(!extended_arg(Direction::Read, 1, 0, AddressMode::Fixed, TransferMode::Bytes, 0, 0, arg));
    CHECK(!extended_arg(Direction::Read, 1, 0, AddressMode::Fixed, TransferMode::Blocks, 1, 0, arg));
    CHECK(!extended_arg(Direction::Read, 1, 0, AddressMode::Fixed, TransferMode::Blocks, 1, 2049, arg));
    CHECK(!extended_arg(Direction::Read, 9, 0, AddressMode::Fixed, TransferMode::Bytes, 2, 0, arg));

    // Independent field extraction across both address modes and all legal functions.
    for (unsigned fn = 0; fn <= 7; ++fn) {
        for (unsigned count = 1; count <= 512; ++count) {
            for (const auto mode : {AddressMode::Fixed, AddressMode::Increment}) {
                const uint32_t addr = (fn << 10) | count;
                CHECK(extended_arg(Direction::Write, fn, addr, mode, TransferMode::Bytes, count, 0, arg));
                CHECK((arg >> 31) == 1 && ((arg >> 28) & 7) == fn && ((arg >> 27) & 1) == 0);
                CHECK(((arg >> 26) & 1) == (mode == AddressMode::Increment));
                CHECK(((arg >> 9) & kMaxAddress) == addr);
                CHECK((arg & 511) == count % 512);
            }
        }
    }
}

template <size_t Size>
bool parse_cis(const std::array<uint8_t, Size> &bytes, unsigned function, CisInfo &info) {
    return read_cis([&](uint32_t address, uint8_t &out) {
        --address;
        if (address >= bytes.size()) return false;
        out = bytes[address];
        return true;
    }, 1, function, info);
}

void cis_tuples() {
    const std::array<uint8_t, 17> common{0, 0x81, 1, 42, 0x20, 4, 0xd0, 2, 0xbf, 0xa9,
                                         0x22, 4, 0, 0x40, 0, 0x32, 0xff};
    CisInfo info{};
    CHECK(parse_cis(common, 0, info));
    CHECK(info.has_identity && info.vendor == 0x02d0 && info.device == 0xa9bf && info.block_size == 64);

    std::array<uint8_t, 45> function{0x22, 42, 1};
    function[2 + 13] = 2;
    function.back() = 0xff;
    CHECK(parse_cis(function, 2, info));
    CHECK(!info.has_identity && info.block_size == 512);

    CHECK(parse_cis(std::array<uint8_t, 2>{0x81, 0xff}, 0, info));
    CHECK(!info.has_identity && info.block_size == 0);
    info.block_size = 75;
    CHECK(!parse_cis(std::array<uint8_t, 4>{0x20, 4, 0, 0}, 0, info));
    CHECK(info.block_size == 75);
    CHECK(!parse_cis(std::array<uint8_t, 8>{0x22, 3, 0, 0x40, 0, 0xff}, 0, info));
    CHECK(!parse_cis(std::array<uint8_t, 13>{0x20, 4, 0xd0, 2, 0xbf, 0xa9,
                                            0x20, 4, 0xd0, 2, 0x45, 0x43, 0xff}, 2, info));
    CHECK(!parse_cis(std::array<uint8_t, 1024>{}, 2, info));
    CHECK(!read_cis([](uint32_t, uint8_t &b) { b = 0x22; return true; }, kMaxAddress, 0, info));
}

void cyw43455_identity() {
    // MANFID and block limits reported on the live Pi 5. The common ID differs from F2.
    const CisInfo common{0x02d0, 0xa9a6, 0, true};
    const CisInfo function1{0x02d0, 0x4345, 64, true};
    const CisInfo function2{0x02d0, 0x4345, 512, true};
    CHECK(cyw43455_cis_matches(common, function1, function2));

    auto other = function2;
    other.device = 0xa9bf;
    CHECK(cyw43455_cis_matches(common, function1, other));
    other.device = 0xa9a6;
    CHECK(!cyw43455_cis_matches(common, function1, other));
    CHECK(!cyw43455_cis_matches(function2, function1, other));
    other.has_identity = false;
    CHECK(!cyw43455_cis_matches(common, function1, other));
    CHECK(cyw43455_cis_matches(function2, function1, other));
    other = function2;
    other.vendor = 0x04b4;
    CHECK(!cyw43455_cis_matches(common, function1, other));
    other = function2;
    other.block_size = 511;
    CHECK(!cyw43455_cis_matches(common, function1, other));
    auto short_function1 = function1;
    short_function1.block_size = 63;
    CHECK(!cyw43455_cis_matches(common, short_function1, function2));
}

void descriptor_and_crc() {
    const std::array<uint8_t, 12> payload{'1','2','3','4','5','6','7','8','9',0xfd,0xfe,0xff};
    CHECK(firmware_crc32([&](uint32_t off) { return load_le32(payload.data() + off); }, 9) == 0xcbf43926u);
    CHECK(firmware_crc32([&](uint32_t off) { return load_le32(payload.data() + off); }, 8) == 0x9ae0daafu);
    CHECK(firmware_crc32([&](uint32_t off) { return load_le32(payload.data() + off); }, 0) == 0);

    std::array<uint8_t, 32> property{0,0,0xe0,0x42, 0,0,0,0, 9,0,0,0, 0,0,0,0,
                                     3,0,0,0, 4,0,0,0, 2,0,0,0, 0x26,0x39,0xf4,0xcb};
    FirmwareDescriptor result{};
    CHECK(decode_firmware_descriptor(property.data(), property.size(), result));
    CHECK(result.bytes == 9 && result.binary_bytes == 3 && result.nvram_bytes == 4 &&
          result.clm_bytes == 2 && result.crc32 == 0xcbf43926u);
    CHECK(!decode_firmware_descriptor(property.data(), property.size() - 1, result));
    CHECK(!decode_firmware_descriptor(nullptr, property.size(), result));
    auto invalid = property;
    invalid[3] = 0x43;
    CHECK(!decode_firmware_descriptor(invalid.data(), invalid.size(), result));
    invalid = property;
    invalid[12] = 1;
    CHECK(!decode_firmware_descriptor(invalid.data(), invalid.size(), result));
    invalid = property;
    invalid[16] = 0;
    invalid[20] = 7;
    CHECK(!decode_firmware_descriptor(invalid.data(), invalid.size(), result));
    invalid = property;
    invalid[10] = invalid[18] = 0x10;
    CHECK(!decode_firmware_descriptor(invalid.data(), invalid.size(), result));
    invalid = property;
    invalid[17] = invalid[18] = invalid[19] = 0xff;
    CHECK(!decode_firmware_descriptor(invalid.data(), invalid.size(), result));
    CHECK(result.bytes == 9);
}

void bluetooth_handoff() {
    using namespace pectin::boot;
    std::array<uint8_t, kBluetoothHcdDescriptorBytes> data{};
    store_le32(data.data(), kBluetoothHcdPa);
    store_le32(data.data() + 8, kBluetoothHcdBytes);
    store_le32(data.data() + 16, kBluetoothHcdCrc32);
    CHECK(valid_bluetooth_hcd_descriptor(data.data(), data.size()));
    CHECK(!valid_bluetooth_hcd_descriptor(data.data(), data.size() - 1));
    for (unsigned byte : {0u, 4u, 8u, 12u, 16u, 20u}) {
        auto wrong = data;
        wrong[byte] ^= 0x80;
        CHECK(!valid_bluetooth_hcd_descriptor(wrong.data(), wrong.size()));
    }
    const std::array<uint8_t, 12> original{0,1,2,3,4,5,6,7,8,9,10,11};
    for (unsigned offset = 0; offset < original.size(); ++offset) {
        for (unsigned size = 0; size <= original.size() - offset; ++size) {
            std::array<uint8_t, 12> copy{};
            copy_bytes([&](uint32_t off) {
                CHECK(!(off & 3u) && off < original.size());
                return load_le32(original.data() + off);
            }, offset, copy.data(), size);
            CHECK(std::memcmp(copy.data(), original.data() + offset, size) == 0);
        }
    }
}

void backplane_rom() {
    constexpr uint32_t erom = 0x18100000;
    std::array<uint32_t, 18> rom{
        0x00083e01, 0x0a000001, 3, 0x18002005, 0x181020c5, // CR4, master wrapper
        0x00082901, 0x18000001, 0x18004005, 0x18104085,     // SDIO, slave wrapper
        0x00081201, 0x15000001, 3, 0x18001005, 0x181010c5, // D11, master wrapper
        0x1800503d, 0xf, 0x1000, 0xf,                       // skip 64-bit address and explicit size
    };
    WlanCores cores{};
    auto read = [&](uint32_t address, uint32_t &word) {
        const uint32_t index = (address - erom) / 4u;
        if (index >= rom.size()) return false;
        word = rom[index];
        return true;
    };
    CHECK(read_wlan_cores(read, erom, cores));
    CHECK(cores.arm_cr4.registers == 0x18002000 && cores.arm_cr4.wrapper == 0x18102000 &&
          cores.arm_cr4.revision == 10);
    CHECK(cores.sdio.registers == 0x18004000 && cores.sdio.wrapper == 0x18104000 && cores.sdio.revision == 24);

    CHECK(cores.d11_count == 1 && cores.d11[0].wrapper == 0x18101000 && cores.d11[0].revision == 21);

    CHECK(!read_wlan_cores(read, erom + 1, cores));
    CHECK(!read_wlan_cores(read, kEnumerationLimit - 4, cores));
    rom.back() = 0;
    CHECK(!read_wlan_cores(read, erom, cores));
    rom.back() = 0xf;
    rom[1] = 5;
    CHECK(!read_wlan_cores(read, erom, cores));
    rom[1] = 0x0a000001;
    rom[8] = 0x19004085;
    CHECK(!read_wlan_cores(read, erom, cores));
    CHECK(cores.sdio.wrapper == 0x18104000);
    unsigned reads = 0;
    CHECK(!read_wlan_cores([&](uint32_t, uint32_t &word) { ++reads; word = 0; return true; }, erom, cores));
    CHECK(reads == kEromWordBudget);
}

void control_headers() {
    std::array<uint8_t, 64> frame{};
    pack_sdpcm_control(frame.data(), 0x39, 0x05);
    const std::array<uint8_t, 12> known{0x39,0x00,0xc6,0xff, 5,0,0,12, 0,0,0,0};
    CHECK(std::memcmp(frame.data(), known.data(), known.size()) == 0);
    frame[9] = 9;
    SdpcmHeader parsed{};
    CHECK(parse_sdpcm_header(frame.data(), frame.size(), parsed));
    CHECK(parsed.size == 0x39 && parsed.channel == 0 && parsed.offset == 12 && parsed.credit == 9);
    CHECK(!parse_sdpcm_header(frame.data(), 11, parsed));
    frame[7] = 0x3a;
    CHECK(!parse_sdpcm_header(frame.data(), frame.size(), parsed));
    frame[7] = 11;
    CHECK(!parse_sdpcm_header(frame.data(), frame.size(), parsed));
    pack_sdpcm_control(frame.data(), kSdpcmRxMaximum + 1, 255);
    CHECK(!parse_sdpcm_header(frame.data(), frame.size(), parsed));
    pack_sdpcm_control(frame.data(), 512, 255);
    CHECK(parse_sdpcm_header(frame.data(), frame.size(), parsed));
    frame[2] ^= 1;
    CHECK(!parse_sdpcm_header(frame.data(), frame.size(), parsed));

    CHECK(sdpcm_remaining(50) == 0);
    CHECK(sdpcm_remaining(65) == 4);
    CHECK(sdpcm_remaining(576) == 512);
    CHECK(sdpcm_remaining(577) == 1024);
    CHECK(sdpcm_remaining(1601) == 1540);
    CHECK(sdpcm_remaining(2048) == 1984);
    CHECK(sdpcm_remaining(kSdpcmHeader + kBcdcHeader + kControlPayloadMax, kControlRxMaximum) == 2048);
    auto *bcdc = frame.data() + kSdpcmHeader;
    pack_bcdc(bcdc, kSetIovar, 400, 0x1234, true);
    const std::array<uint8_t, 16> request{7,1,0,0, 0x90,1,0,0, 2,0,0x34,0x12, 0,0,0,0};
    CHECK(std::memcmp(bcdc, request.data(), request.size()) == 0);
    uint32_t status = 10;
    CHECK(match_bcdc(bcdc, 16, kSetIovar, 0x1234, status) && status == 0);
    CHECK(!match_bcdc(bcdc, 15, kSetIovar, 0x1234, status));
    CHECK(!match_bcdc(bcdc, 16, kSetIovar, 0x1235, status));
    CHECK(!match_bcdc(bcdc, 16, kGetIovar, 0x1234, status));
    bcdc[9] = 0x10;
    CHECK(!match_bcdc(bcdc, 16, kSetIovar, 0x1234, status));
    bcdc[9] = 0;
    bcdc[8] |= 1;
    CHECK(!match_bcdc(bcdc, 16, kSetIovar, 0x1234, status));
    store_le32(bcdc + 12, 0xfffffffeu);
    CHECK(match_bcdc(bcdc, 16, kSetIovar, 0x1234, status) && status == 0xfffffffeu);
}

void firmware_scan_frames() {
    uint8_t request[kEscanV2Bytes]{};
    CHECK(passive_escan(request, false, 0x1234) == 72);
    CHECK(load_le32(request) == 1 && load_le16(request + 4) == 1 &&
          load_le16(request + 6) == 0x1234 && request[50] == 2 && request[51] == 1);
    CHECK(load_le32(request + 52) == 0xffffffff && load_le32(request + 68) == 0);
    for (unsigned i = 44; i < 50; ++i) CHECK(request[i] == 0xff);
    CHECK(passive_escan(request, true, 0x4321) == 80);
    CHECK(load_le32(request) == 2 && load_le16(request + 6) == 0x4321);
    CHECK(load_le16(request + 8) == 2 && load_le16(request + 10) == 72 &&
          request[54] == 2 && load_le32(request + 56) == 1);
    CHECK(load_le32(request + 60) == 0xffffffff && load_le32(request + 76) == 0);

    // Event traffic includes optional BDC word padding, followed by Ethernet and BCM headers.
    constexpr unsigned ethernet = 8, message = ethernet + 24, scan_header = message + 48;
    constexpr unsigned bss_header = scan_header + 12, size = 132;
    std::array<uint8_t, bss_header + size> packet{};
    packet[0] = 0x20;
    packet[1] = 6;
    packet[3] = 1;
    auto *eth = packet.data() + ethernet;
    eth[12] = 0x88;
    eth[13] = 0x6c;
    eth[14] = 0x80;
    eth[15] = 0x01;
    eth[20] = 0x10;
    eth[21] = 0x18;
    eth[23] = 1;
    auto *event_message = packet.data() + message;
    event_message[1] = 2;
    event_message[7] = 69;
    event_message[11] = 8;
    event_message[23] = size + 12;
    auto *escan = packet.data() + scan_header;
    store_le32(escan, size + 12);
    store_le16(escan + 8, 0x1234);
    store_le16(escan + 10, 1);
    auto *bss = packet.data() + bss_header;
    store_le32(bss, 109);
    store_le32(bss + 4, size);
    bss[8] = 2;
    bss[18] = 3;
    std::memcpy(bss + 19, "abc", 3);
    store_le32(bss + 52, 16);
    store_le16(bss + 72, 0x1006);
    store_le16(bss + 78, static_cast<uint16_t>(-65));
    bss[88] = 6;
    store_le16(bss + 116, 128);
    store_le32(bss + 120, 4);
    bss[128] = 1;
    bss[129] = 2;
    bss[130] = 0x82;
    bss[131] = 0x84;
    BdcFrame bdc{};
    FirmwareEvent event{};
    ScanBss network{};
    CHECK(parse_bdc({packet.data(), packet.size()}, bdc) && bdc.priority == 6 && !bdc.interface);
    CHECK(parse_firmware_event(bdc.ethernet, event) && event.type == kEscanEvent && event.status == kEventPartial);
    CHECK(parse_scan_bss(event.payload, 0x1234, network));
    CHECK(network.rssi == -65 && network.chanspec == 0x1006 && network.control_channel == 6);
    CHECK(network.bssid[0] == 2 && network.ssid.count == 3 && network.information_elements.count == 4);
    CHECK(!parse_scan_bss(event.payload, 0x1235, network));
    CHECK(!parse_bdc({packet.data(), 21}, bdc));
    CHECK(!parse_firmware_event({bdc.ethernet.bytes, bdc.ethernet.count - 1}, event));
    eth[20] ^= 1;
    CHECK(!parse_firmware_event(bdc.ethernet, event));
    eth[20] ^= 1;
    bss[18] = 33;
    CHECK(!parse_scan_bss(event.payload, 0x1234, network));
    bss[18] = 3;
    bss[129] = 3;
    CHECK(!parse_scan_bss(event.payload, 0x1234, network));
    bss[129] = 2;
    store_le16(bss + 116, 127);
    CHECK(!parse_scan_bss(event.payload, 0x1234, network));
}

std::vector<uint8_t> read_fixture(const char *path) {
    std::ifstream input(path, std::ios::binary);
    CHECK(input.is_open());
    return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

void board_mac(const char *dtb) {
    auto fdt = read_fixture(dtb);
    uint8_t mac[6]{};
    const uint8_t expected[]{0x02, 0x50, 0x34, 0x55, 0x00, 0x01};
    CHECK(wifi_mac_from_fdt(fdt.data(), fdt.size(), mac));
    CHECK(std::memcmp(mac, expected, sizeof(mac)) == 0);
    CHECK(!wifi_mac_from_fdt(fdt.data(), fdt.size() - 1, mac));
    CHECK(!wifi_mac_from_fdt(nullptr, fdt.size(), mac));
    const auto alias = find_fdt_property(fdt.data(), fdt.size(), "/aliases", "wifi0");
    CHECK(alias.size > 1);
    const auto value = find_fdt_property(fdt.data(), fdt.size(),
                                         reinterpret_cast<const char *>(alias.bytes), "local-mac-address");
    CHECK(value.size == sizeof(mac));
    CHECK(!find_fdt_property(fdt.data(), fdt.size(), "/aliasesx", "wifi0").bytes);
    CHECK(!find_fdt_property(fdt.data(), fdt.size(), "/aliases", "wifi").bytes);
    fdt[value.bytes - fdt.data()] |= 1;
    CHECK(!wifi_mac_from_fdt(fdt.data(), fdt.size(), mac));
    std::memset(fdt.data() + (value.bytes - fdt.data()), 0, value.size);
    CHECK(!wifi_mac_from_fdt(fdt.data(), fdt.size(), mac));
    fdt[alias.bytes - fdt.data()] = ':';
    CHECK(!wifi_mac_from_fdt(fdt.data(), fdt.size(), mac));
}

void nvram(const char *path) {
    uint8_t result[kNvramCapacity]{};
    const uint8_t board[]{0x02, 0x50, 0x34, 0x55, 0x00, 0x01};
    const uint8_t bad_mac[6]{};
    auto pack = [&](std::string_view lines, uint32_t cap = kNvramCapacity) {
        return pack_nvram(result, cap, reinterpret_cast<const uint8_t *>(lines.data()), lines.size(), board);
    };
    constexpr std::string_view input = "# heading\r\n\tmacaddr=00:00:00:00:00:00\r\nx=ab#comment\r\nx=cd\r\n";
    constexpr char expected[] = "macaddr=02:50:34:55:00:01\0x=ab\0x=cd\0";
    const auto size = pack(input);
    CHECK(size >= sizeof(expected) + 4 && size % 4 == 0);
    CHECK(std::memcmp(result, expected, sizeof(expected)) == 0);
    CHECK(load_le32(result + size - 4) == (~((size - 4) / 4) << 16 | ((size - 4) / 4)));
    CHECK(!pack(input, size - 1));
    CHECK(!pack("key=value"));
    CHECK(!pack("macaddr=x\nmacaddr=y"));
    CHECK(!pack("macaddr=x\nbad token"));
    CHECK(!pack_nvram(result, sizeof(result), reinterpret_cast<const uint8_t *>(input.data()), input.size(), bad_mac));

    const auto tested = read_fixture(path);
    const auto actual = pack_nvram(result, sizeof(result), tested.data(), tested.size(), board);
    CHECK(actual > 0 && actual % 4 == 0);
    bool replacement = false, first_btc = false, second_btc = false;
    for (unsigned i = 0; i < actual - 4 && result[i];) {
        const std::string_view pair(reinterpret_cast<const char *>(result + i));
        CHECK(pair != "macaddr=b8:27:eb:74:f2:6c");
        if (pair == "macaddr=02:50:34:55:00:01") replacement = true;
        if (pair.starts_with("btc_mode=")) {
            if (first_btc) second_btc = true;
            first_btc = true;
        }
        i += pair.size() + 1;
    }
    CHECK(replacement && first_btc && second_btc);
}

}  // namespace

int main(int argc, char **argv) {
    cmd5_ocr();
    command_fields();
    cis_tuples();
    cyw43455_identity();
    descriptor_and_crc();
    backplane_rom();
    bluetooth_handoff();
    control_headers();
    firmware_scan_frames();
    station_frames();
    bundled_data_and_sae();
    CHECK(argc >= 3);
    nvram(argv[1]);
    for (int i = 2; i < argc; ++i) board_mac(argv[i]);
    std::puts("PASS: CMD5/52/53, CIS bounds and identity, radio descriptors and CRC32, AI EROM, SDPCM/BCDC and BDC, firmware events and escan, FDT MAC, NVRAM, WPA2 RSN, targeted join, EAPOL and CCMP key framing, SDPCM aggregate bounds and SAE firmware framing");
}

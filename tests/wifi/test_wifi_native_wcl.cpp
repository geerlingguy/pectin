#include "wifi_io80211_26b131.hpp"
#include "wifi_native_scan_worker.hpp"
#include "cyw43455_station.hpp"
#include "wifi_native_channels.hpp"
#include "wifi_native_wcl_join.hpp"

#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

using namespace pectin::wifi;
using namespace pectin::wifi::native;

#define CHECK(condition) do { \
    if (!(condition)) { \
        std::fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); \
        std::abort(); \
    } \
} while (false)

constexpr uint8_t kBssid[]{2, 0x7a, 0xa4, 0x93, 0xcd, 0xe0};
constexpr uint8_t kSsid[]{'P', 'i', '5'};
constexpr uint8_t kIes[]{0, 3, 'P', 'i', '5', 1, 1, 0x82};

void test_firmware_channel_inventory() {
    FirmwareScanChannels channels{};
    uint8_t raw[4 + 8 * 4]{};
    store_le32(raw, 9);
    CHECK(!parse_firmware_scan_channels({raw, sizeof(raw)}, channels) && channels.count == 0);
    store_le32(raw, 8);
    const uint32_t advertised[]{0x100b, 0xd068, 0xe16a, 0xd068, 0x9005, 0xc034, 0xffffffff, 0x100e};
    for (unsigned i = 0; i < 8; ++i) store_le32(raw + 4 + 4 * i, advertised[i]);
    CHECK(parse_firmware_scan_channels({raw, sizeof(raw)}, channels) && channels.count == 3);
    CHECK(channels.entries[0].chanspec == 0x100b && channels.entries[1].chanspec == 0xd068);
    CHECK(channels.entries[2].chanspec == 0x100e);
    CHECK(!channels.entries[0].widths && channels.entries[1].widths == kChannel80Mhz && !channels.entries[2].widths);
    CHECK(primary_scan_chanspec(104, kChannel5Ghz) == 0xd068);
    CHECK(primary_scan_chanspec(11, kChannel2Ghz) == 0x100b);
    CHECK(!primary_scan_chanspec(104, kChannel2Ghz) && !primary_scan_chanspec(11, 0));
    CHECK(!primary_scan_chanspec(11, kChannel2Ghz | kChannel5Ghz));

    constexpr uint32_t hardware_and_country_valid = 3;
    channels.entries[0].flags = firmware_scan_flags(channels.entries[0].flags, hardware_and_country_valid);
    channels.entries[1].flags = firmware_scan_flags(channels.entries[1].flags, hardware_and_country_valid | 0x08);
    channels.entries[2].flags = firmware_scan_flags(channels.entries[2].flags, hardware_and_country_valid | 0x20);
    CHECK((channels.entries[0].flags & kChannelActive) != 0);
    CHECK((channels.entries[1].flags & kChannelDfs) != 0 && !(channels.entries[1].flags & kChannelActive));
    CHECK(!(channels.entries[2].flags & kChannelActive));
    CHECK(!firmware_scan_flags(kChannel20Mhz, 1));

    uint8_t reply[kSupportedChannelBytes + 1]{};
    reply[kSupportedChannelBytes] = 0x5a;
    CHECK(write_supported_channels(channels, reply) == 4);
    CHECK(load_le32(reply) == 1 && load_le32(reply + 4) == 4);
    CHECK(load_le32(reply + 8) == 1 && load_le32(reply + 12) == 11);
    CHECK(load_le32(reply + 24) == 104 && load_le32(reply + 28) == 0x112);
    CHECK(load_le32(reply + 36) == 104 && load_le32(reply + 40) == 0x510);
    CHECK(wide_channel_flag(0xd826) == kChannelExtensionAbove && wide_channel_flag(0xd926) == kChannel40Mhz &&
          !wide_channel_flag(0xd068));
    CHECK(reply[kSupportedChannelBytes] == 0x5a);
    store_le32(reply + kChannelIncludeFlagsOffset, kChannel5Ghz);
    CHECK(write_supported_channels(channels, reply) == 2 && load_le32(reply + 12) == 104);
    store_le32(reply + kChannelExcludeFlagsOffset, kChannelDfs);
    CHECK(!write_supported_channels(channels, reply) && !load_le32(reply + 4));

    const uint8_t country[]{'X', '2', 0, 0};
    CHECK(read_firmware_country({country, sizeof(country)}, channels.country));
    CHECK(channel_country_matches(channels, reply));
    reply[kChannelCountryRequestedOffset] = 1;
    reply[kChannelCountryOffset] = 'X';
    reply[kChannelCountryOffset + 1] = '2';
    CHECK(channel_country_matches(channels, reply));
    reply[kChannelCountryOffset] = 'D';
    CHECK(!channel_country_matches(channels, reply));
}

void test_rate_details() {
    // 802.11ac: MCS 5, one stream, 80 MHz, short guard interval
    const auto vht = decode_nrate(0x02830015);
    CHECK(vht.kind == RateDetails::Kind::Vht && vht.mcs == 5 && vht.streams == 1 && vht.width_mhz == 80 &&
          vht.guard_ns == 400);
    uint8_t wide[20]{};
    write_vht_mcs_data(wide, vht);
    CHECK(load_le32(wide) == 1 && load_le32(wide + 4) == 5 && load_le32(wide + 8) == 1 && load_le32(wide + 12) == 80 &&
          load_le32(wide + 16) == 400);
    const auto ht = decode_nrate(0x01010007);
    CHECK(ht.kind == RateDetails::Kind::Ht && ht.mcs == 7 && ht.streams == 1 && ht.width_mhz == 20 && ht.guard_ns == 800);
    CHECK(decode_nrate(0x0101000f).streams == 2);
    uint8_t mcs[8]{};
    write_mcs_data(mcs, ht);
    CHECK(load_le32(mcs) == 1 && load_le32(mcs + 4) == 7);
    write_vht_mcs_data(wide, ht);
    CHECK(!load_le32(wide) && !load_le32(wide + 8));
    const auto legacy = decode_nrate(0x0001006c);
    CHECK(legacy.kind == RateDetails::Kind::Legacy && !legacy.streams);
    write_mcs_data(mcs, legacy);
    CHECK(!load_le32(mcs) && !load_le32(mcs + 4));
}

void test_scan_request() {
    uint8_t wire[kWclScanRequestBytes]{};
    wire[4] = 1;
    store_le32(wire + 0x40, 2);
    std::memcpy(wire + 0x14, kBssid, sizeof(kBssid));
    store_le32(wire + 0x54, 2);
    store_le32(wire + 0x58, 1);
    store_le32(wire + 0x5c, 11);
    store_le32(wire + 0x60, 0x0a);
    store_le32(wire + 0x64, 1);
    store_le32(wire + 0x68, 104);
    store_le32(wire + 0x6c, 0x112);
    store_le32(wire + 0x1318, 2);
    store_le32(wire + 0x1320, sizeof(kSsid));
    std::memcpy(wire + 0x1324, kSsid, sizeof(kSsid));
    WclScanRequest request{};
    CHECK(!read_wcl_scan_request({wire, sizeof(wire) - 1}, request));
    CHECK(read_wcl_scan_request({wire, sizeof(wire)}, request));
    CHECK(request.private_address && request.scan_type == 2 && !std::memcmp(request.bssid, kBssid, 6));
    CHECK(request.channel_count == 2 && request.ssid_count == 2);
    WclChannel channel{};
    CHECK(request.channel_at(0, channel) && channel.version == 1 && channel.number == 11 &&
          channel.flags == 0x0a);
    CHECK(request.channel_at(1, channel) && channel.number == 104 && channel.flags == 0x112 &&
          !request.channel_at(2, channel));
    ByteView ssid{};
    CHECK(request.ssid_at(0, ssid) && ssid.count == 3 && !std::memcmp(ssid.bytes, kSsid, 3));
    CHECK(request.ssid_at(1, ssid) && ssid.count == 0 && !request.ssid_at(2, ssid));
    store_le32(wire + 0x1320, 33);
    CHECK(!read_wcl_scan_request({wire, sizeof(wire)}, request));
    store_le32(wire + 0x1320, 3);
    store_le32(wire + 0x1318, 11);
    CHECK(!read_wcl_scan_request({wire, sizeof(wire)}, request));
    store_le32(wire + 0x1318, 2);
    store_le32(wire + 0x54, 401);
    CHECK(!read_wcl_scan_request({wire, sizeof(wire)}, request));
}

void test_router_country() {
    const uint8_t ies[]{0, 1, 'n', 7, 6, 'D', 'E', ' ', 1, 13, 20};
    char code[3]{};
    CHECK(router_country({ies, sizeof(ies)}, code) && code[0] == 'D' && code[1] == 'E' && !code[2]);
    CHECK(!router_country({ies, 3}, code) && !router_country({ies, sizeof(ies) - 1}, code) && !router_country({}, code));
    const uint8_t placeholder[]{7, 3, 'X', 'X', ' '}, kosovo[]{7, 3, 'X', 'K', ' '}, invalid[]{7, 3, 'd', 'e', ' '};
    CHECK(!router_country({placeholder, sizeof(placeholder)}, code) && !router_country({invalid, sizeof(invalid)}, code));
    CHECK(router_country({kosovo, sizeof(kosovo)}, code) && code[1] == 'K');
}

void test_targeted_firmware_scan() {
    uint8_t target[kEscanTargetedBytes];
    const uint16_t channels[]{0x100b, 0xd068, 0xd02c};
    const ByteView ssids[]{{kSsid, sizeof(kSsid)}, {}};
    for (const bool v2 : {false, true}) {
        const unsigned fixed = v2 ? kEscanV2Bytes : kEscanV1Bytes;
        const unsigned bytes = targeted_escan(target, v2, 0x1234, {true, channels, 3, ssids, 2});
        CHECK(bytes == fixed + 8 + 2 * kEscanSsidBytes);
        CHECK(load_le16(target + 6) == 0x1234 && target[v2 ? 56 : 51] == 0);
        CHECK(load_le32(target + fixed - 4) == 0x20003);
        CHECK(load_le16(target + fixed) == 0x100b && load_le16(target + fixed + 2) == 0xd068);
        CHECK(load_le16(target + fixed + 4) == 0xd02c && load_le16(target + fixed + 6) == 0);
        CHECK(load_le32(target + fixed + 8) == 3 && !std::memcmp(target + fixed + 12, kSsid, sizeof(kSsid)));
        CHECK(!load_le32(target + fixed + 8 + kEscanSsidBytes));
        if (v2) CHECK(load_le16(target + 10) == bytes - 8);

        const auto wildcard = targeted_escan(target, v2, 1, {true, nullptr, 0, nullptr, 0});
        CHECK(wildcard == fixed + kEscanSsidBytes && load_le32(target + fixed - 4) == 0x10000 &&
              !load_le32(target + fixed));
        uint8_t baseline[kEscanV2Bytes];
        CHECK(targeted_escan(target, v2, 1, {}) == passive_escan(baseline, v2, 1));
        CHECK(!std::memcmp(target, baseline, fixed));
    }
    CHECK(!targeted_escan(target, false, 1, {true, nullptr, 1, nullptr, 0}));
    CHECK(!targeted_escan(target, false, 1, {true, channels, 3, ssids, kEscanMaxSsids + 1}));
}

void test_join_request() {
    uint8_t wire[kWclAssociateBytes]{};
    store_le32(wire + 0x14, 8);
    store_le32(wire + 0x1c, sizeof(kSsid));
    std::memcpy(wire + 0x20, kSsid, sizeof(kSsid));
    const uint8_t ies[]{48, 2, 1, 0, 244, 1, 0x20};
    store_le16(wire + 0xd4, sizeof(ies));
    std::memcpy(wire + 0xd6, ies, sizeof(ies));
    store_le32(wire + 0x214, 2);
    std::memcpy(wire + 0x21c, kBssid, 6);
    store_le16(wire + 0x228, 0xe16a);
    std::memcpy(wire + 0x21c + 18, kBssid, 6);
    wire[0x21c + 18] = 0;
    store_le16(wire + 0x228 + 18, 0x100b);
    WclJoinRequest request{};
    CHECK(read_wcl_join_request({wire, sizeof(wire) - 1}, request) == JoinRequestResult::Invalid);
    CHECK(read_wcl_join_request({wire, sizeof(wire)}, request) == JoinRequestResult::Valid);
    CHECK(request.authentication == PersonalAuthentication::Wpa2Psk && request.ssid.count == 3 &&
          !std::memcmp(request.ssid.bytes, kSsid, 3));
    CHECK(request.association_ies.count == sizeof(ies) &&
          !std::memcmp(request.association_ies.bytes, ies, sizeof(ies)));
    WclJoinCandidate candidate{};
    CHECK(request.candidate_at(0, candidate) && !std::memcmp(candidate.bssid, kBssid, 6) &&
          candidate.chanspec == 0xe16a);
    CHECK(request.candidate_at(1, candidate) && candidate.bssid[0] == 0 && candidate.chanspec == 0x100b &&
          !request.candidate_at(2, candidate));
    ScanBss scanned{};
    std::memcpy(scanned.bssid, kBssid, sizeof(kBssid));
    scanned.chanspec = 0xd068;
    scanned.control_channel = 104;
    CHECK(request.candidate_rank(scanned) == 0);
    scanned.bssid[0] = 0;
    scanned.chanspec = 0x100b;
    scanned.control_channel = 11;
    CHECK(request.candidate_rank(scanned) == 1);
    scanned.bssid[0] = 2;
    // A known BSSID on a changed channel is ranked below exact matches.
    CHECK(request.candidate_rank(scanned) == 16);
    scanned.bssid[0] = 4;
    CHECK(request.candidate_rank(scanned) == UINT32_MAX);
    store_le16(wire + 0xd4, 319);
    CHECK(read_wcl_join_request({wire, sizeof(wire)}, request) == JoinRequestResult::Invalid);
    store_le16(wire + 0xd4, sizeof(ies) - 1);
    CHECK(read_wcl_join_request({wire, sizeof(wire)}, request) == JoinRequestResult::Invalid);
    store_le16(wire + 0xd4, sizeof(ies));
    store_le32(wire + 0x14, 0x1000);
    CHECK(read_wcl_join_request({wire, sizeof(wire)}, request) == JoinRequestResult::Valid);
    CHECK(request.authentication == PersonalAuthentication::Wpa3Sae);
    store_le32(wire + 0x14, 0x2000);
    CHECK(read_wcl_join_request({wire, sizeof(wire)}, request) == JoinRequestResult::UnsupportedAuthentication);
    store_le32(wire + 0x14, 8);
    wire[0x21c] = 1;
    CHECK(read_wcl_join_request({wire, sizeof(wire)}, request) == JoinRequestResult::Invalid);
    wire[0x21c] = 2;
    store_le32(wire + 0x214, 0xFFFFFFFFu);
    CHECK(read_wcl_join_request({wire, sizeof(wire)}, request) == JoinRequestResult::Invalid);
}

struct EventCapture {
    unsigned seen = 0;
    uint32_t ids[3]{};
    size_t sizes[3]{};
    std::array<uint8_t, kWclBeaconBytesMax> data[3]{};
};

void capture(void *context, uint32_t event, ByteView payload) {
    auto &receiver = *static_cast<EventCapture *>(context);
    CHECK(receiver.seen < 3 && payload.count <= kWclBeaconBytesMax);
    const unsigned index = receiver.seen++;
    receiver.ids[index] = event;
    receiver.sizes[index] = payload.count;
    std::memcpy(receiver.data[index].data(), payload.bytes, payload.count);
}

void test_beacon_events() {
    uint8_t bss_info[128 + sizeof(kIes)]{};
    store_le32(bss_info, 109);
    store_le32(bss_info + 4, sizeof(bss_info));
    std::memcpy(bss_info + 8, kBssid, 6);
    store_le16(bss_info + 14, 100);
    store_le16(bss_info + 16, 0x431);
    bss_info[18] = sizeof(kSsid);
    std::memcpy(bss_info + 19, kSsid, sizeof(kSsid));
    store_le16(bss_info + 72, 0xe16a);
    store_le16(bss_info + 78, static_cast<uint16_t>(-40));
    bss_info[80] = static_cast<uint8_t>(-93);
    bss_info[88] = 104;
    bss_info[96] = 4;
    store_le16(bss_info + 116, 128);
    store_le32(bss_info + 120, sizeof(kIes));
    store_le16(bss_info + 124, 53);
    std::memcpy(bss_info + 128, kIes, sizeof(kIes));
    ScanBss bss{};
    CHECK(parse_bss_info({bss_info, sizeof(bss_info)}, bss));
    CHECK(bss.beacon_interval == 100 && bss.phy_noise == -93 && bss.snr == 53);
    uint8_t storage[kWclBeaconBytesMax];
    std::memset(storage, 0x5a, sizeof(storage));
    CHECK(!write_wcl_beacon(bss, storage, kWclBeaconHeaderBytes + sizeof(kIes) - 1));
    CHECK(storage[0] == 0x5a);
    EventCapture receiver;
    ScanEvents events(capture, &receiver, storage);
    events.report(bss);
    bss.chanspec = 0x100b;
    bss.control_channel = 0;
    bss.firmware_flags = 0x10; // The firmware could not measure the RSSI.
    events.report(bss);
    bss.chanspec = 0x8010; // 6 GHz does not belong to this radio's scan output.
    events.report(bss);
    events.complete(wcl_scan_status(4));
    events.complete(0);
    CHECK(receiver.seen == 3 && receiver.ids[0] == kWclBeacon && receiver.ids[1] == kWclBeacon &&
          receiver.ids[2] == kWclScanDone);
    const auto *beacon = receiver.data[0].data();
    CHECK(receiver.sizes[0] == kWclBeaconHeaderBytes + sizeof(kIes));
    CHECK(load_le32(beacon) == sizeof(kIes) && load_le16(beacon + 4) == 0xe16a);
    CHECK(!std::memcmp(beacon + 6, kSsid, 3) && beacon[0x26] == 3 && beacon[0x27] == 104);
    CHECK(!std::memcmp(beacon + 0x29, kBssid, 6));
    CHECK(load_le32(beacon + 0x30) == static_cast<uint32_t>(-40));
    CHECK(load_le16(beacon + 0x34) == static_cast<uint16_t>(-93) && load_le16(beacon + 0x36) == 53);
    CHECK(load_le16(beacon + 0x38) == 100 && load_le16(beacon + 0x3a) == 0x431);
    CHECK(load_le32(beacon + 0x40) == 0x7042);
    CHECK(load_le32(receiver.data[1].data() + 0x40) == 0x3002);
    CHECK(!std::memcmp(beacon + kWclBeaconHeaderBytes, kIes, sizeof(kIes)));
    CHECK(receiver.data[1][0x27] == 11);
    CHECK(receiver.sizes[2] == 4 && load_le32(receiver.data[2].data()) == 0xe0820404u);
    CHECK(wcl_scan_status(0) == 0 && wcl_scan_status(256) == 0xe3ff8100u);
    EventCapture empty;
    ScanEvents empty_scan(capture, &empty, storage);
    empty_scan.complete(0);
    CHECK(empty.seen == 1 && empty.ids[0] == kWclScanDone && !load_le32(empty.data[0].data()));
}

} // namespace

int main() {
    test_firmware_channel_inventory();
    test_rate_details();
    test_scan_request();
    test_router_country();
    test_targeted_firmware_scan();
    test_join_request();
    test_beacon_events();
    std::puts("PASS: firmware channel inventory, 26B131 channel filters, native WCL scan requests, WPA2/WPA3 join candidates, chip-to-WCL beacon translation and completion ordering");
}

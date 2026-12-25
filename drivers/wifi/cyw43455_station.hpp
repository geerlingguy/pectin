#pragma once

#include "cyw43455_scan.hpp"

namespace pectin::wifi {

inline constexpr unsigned kStationFrameMax = 1514;
inline constexpr unsigned kStationFrameHead = kSdpcmHeader + 4;
inline constexpr unsigned kRsnIeMax = 257, kRsnxeMax = 17;
inline constexpr uint32_t kSetSsidEvent = 0;
inline constexpr uint32_t kDeauthEvent = 5;
inline constexpr uint32_t kDeauthIndEvent = 6;
inline constexpr uint32_t kDisassocIndEvent = 12;
inline constexpr uint32_t kLinkEvent = 16;
inline constexpr uint32_t kRoamEvent = 19;
inline constexpr uint32_t kPskSupEvent = 46;
inline constexpr uint32_t kSupKeyedStatus = 6;
inline constexpr uint32_t kExtAuthRequest = 187;
inline constexpr uint32_t kExtAuthFrame = 188;
inline constexpr uint32_t kExtAuthTxStatus = 189;
inline constexpr unsigned kSaeFrameMax = 512;

inline void erase_secret(void *bytes, size_t count) noexcept {
    auto *p = static_cast<volatile uint8_t *>(bytes);
    while (count--) *p++ = 0;
}

constexpr bool same_bytes(const uint8_t *a, const uint8_t *b, size_t count) noexcept {
    for (size_t i = 0; i < count; ++i) if (a[i] != b[i]) return false;
    return true;
}

inline constexpr uint8_t kAnyBssid[6]{};

constexpr bool unicast_bssid(const uint8_t *bssid) noexcept {
    return !(bssid[0] & 1) && !same_bytes(bssid, kAnyBssid, 6);
}

constexpr bool matches_bssid(const uint8_t *wanted, const uint8_t *reported) noexcept {
    return unicast_bssid(reported) && (same_bytes(wanted, kAnyBssid, 6) ||
                                       same_bytes(wanted, reported, 6));
}

constexpr uint8_t kExtendedEventBytes = (197 + 7) / 8;

constexpr void pack_sae_events(uint8_t (&request)[4 + kExtendedEventBytes],
                               const uint8_t (&legacy)[16]) noexcept {
    for (auto &byte : request) byte = 0;
    request[0] = 1; // EVENTMSGS_VER.
    request[1] = 3; // EVENTMSGS_SET_MASK.
    request[2] = kExtendedEventBytes;
    for (unsigned i = 0; i < sizeof(legacy); ++i) request[4 + i] = legacy[i];
    constexpr unsigned events[]{kExtAuthRequest, kExtAuthFrame, kExtAuthTxStatus};
    for (const auto event : events)
        request[4 + event / 8] |= 1u << (event % 8);
}

constexpr uint64_t mac_number(const uint8_t *mac) noexcept {
    uint64_t number = 0;
    for (unsigned i = 0; i < 6; ++i) number = (number << 8) | mac[i];
    return number;
}

enum class SaeRequest : unsigned { Invalid, Start, Abort };

constexpr SaeRequest parse_sae_request(ByteView payload, ByteView ssid, const uint8_t *bssid) noexcept {
    if (payload.count < 60 || !ssid.count || ssid.count > 32 ||
        !same_bytes(payload.bytes + 2, bssid, 6) || load_le32(payload.bytes + 8) != ssid.count ||
        !same_bytes(payload.bytes + 12, ssid.bytes, ssid.count)) return SaeRequest::Invalid;
    const unsigned flags = load_le16(payload.bytes);
    // The CYW external-auth event itself requests START. Retain the defined ABORT flag.
    if (flags == 2) return SaeRequest::Abort;
    return flags <= 1 ? SaeRequest::Start : SaeRequest::Invalid;
}

constexpr bool eapol_frame(ByteView frame) noexcept {
    return frame.count >= 18 && net_u16(frame.bytes + 12) == 0x888e &&
           net_u16(frame.bytes + 16) <= frame.count - 18;
}

constexpr ByteView find_ie(ByteView ies, uint8_t id) noexcept {
    while (ies.count >= 2) {
        const unsigned length = 2u + ies.bytes[1];
        if (length > ies.count) break;
        if (ies.bytes[0] == id) return {ies.bytes, length};
        ies.bytes += length;
        ies.count -= length;
    }
    return {};
}

// 802.11d: the country that a router announces.
constexpr bool router_country(ByteView ies, char (&code)[3]) noexcept {
    const auto element = find_ie(ies, 7);
    if (element.count < 5) return false;
    const char first = static_cast<char>(element.bytes[2]), second = static_cast<char>(element.bytes[3]);
    const auto letter = [](char c) { return c >= 'A' && c <= 'Z'; };
    // Codes with X are placeholders, except for Kosovo.
    if (!letter(first) || !letter(second) || (first == 'X' && second != 'K')) return false;
    code[0] = first;
    code[1] = second;
    code[2] = 0;
    return true;
}

constexpr bool dhcp_frame(ByteView frame) noexcept {
    constexpr unsigned ethernet = 14, ipv4_min = 20, udp = 8;
    if (frame.count < ethernet + ipv4_min + udp || net_u16(frame.bytes + 12) != 0x0800) return false;
    const auto *ip = frame.bytes + ethernet;
    if (ip[0] >> 4 != 4 || ip[9] != 17 || (net_u16(ip + 6) & 0x3fffu)) return false;
    const unsigned ip_bytes = (ip[0] & 15u) * 4;
    const unsigned length = net_u16(ip + 2);
    if (ip_bytes < ipv4_min || length < ip_bytes + udp || length > frame.count - ethernet) return false;
    const unsigned source = net_u16(ip + ip_bytes), dest = net_u16(ip + ip_bytes + 2);
    return (source == 67 && dest == 68) || (source == 68 && dest == 67);
}

struct StationBss {
    uint8_t bssid[6]{};
    uint16_t chanspec = 0;
    int16_t rssi = -128;
    uint16_t rsn_bytes = 0;
    uint8_t channel = 0;
    bool sae_h2e = false;
    uint8_t rsnxe_bytes = 0;
    uint8_t rsnxe[kRsnxeMax];
    uint8_t rsn[kRsnIeMax]{};
};

constexpr bool rsn_suite(const uint8_t *p, uint8_t suite) noexcept {
    return p[0] == 0 && p[1] == 0x0f && p[2] == 0xac && p[3] == suite;
}

constexpr bool rsn_contains(ByteView &suites, uint8_t suite) noexcept {
    if (suites.count < 2) return false;
    const unsigned count = load_le16(suites.bytes);
    if (!count || count > (suites.count - 2) / 4) return false;
    bool found = false;
    for (unsigned i = 0; i < count; ++i) found |= rsn_suite(suites.bytes + 2 + i * 4, suite);
    suites.bytes += 2 + count * 4;
    suites.count -= 2 + count * 4;
    return found;
}

constexpr bool rsn_personal(ByteView element, bool sae) noexcept {
    if (element.count < 20 || element.bytes[0] != 48 || element.bytes[1] + 2u != element.count ||
        load_le16(element.bytes + 2) != 1 || !rsn_suite(element.bytes + 4, 4)) return false;
    ByteView suites{element.bytes + 8, element.count - 8};
    if (!rsn_contains(suites, 4) || !rsn_contains(suites, sae ? 8 : 2)) return false;
    if (!suites.count) return !sae;
    if (suites.count < 2) return false;
    const auto flags = load_le16(suites.bytes);
    if (!sae) return !(flags & (1u << 6));
    if (!(flags & (1u << 7))) return false; // WPA3 requires protected management frames.
    if (suites.count == 2) return true; // Default group management cipher is BIP-CMAC-128.
    if (suites.count < 4) return false;
    const unsigned pmkids = load_le16(suites.bytes + 2);
    if (pmkids > (suites.count - 4) / 16) return false;
    const unsigned remaining = static_cast<unsigned>(suites.count - 4 - pmkids * 16);
    return remaining == 0 || (remaining == 4 && rsn_suite(suites.bytes + 4 + pmkids * 16, 6));
}

constexpr bool matches_personal_network(const ScanBss &bss, ByteView ssid, const uint8_t *peer) noexcept {
    return bss.chanspec && bss.ssid.count == ssid.count &&
           same_bytes(bss.ssid.bytes, ssid.bytes, ssid.count) && matches_bssid(peer, bss.bssid);
}

constexpr bool validate_wpa2_roam(const ScanBss &bss, ByteView ssid, const uint8_t *indicated_peer,
                                  const uint8_t *firmware_peer) noexcept {
    return unicast_bssid(indicated_peer) && same_bytes(indicated_peer, firmware_peer, 6) &&
           matches_personal_network(bss, ssid, indicated_peer) &&
           rsn_personal(find_ie(bss.information_elements, 48), false);
}

constexpr uint16_t station_join_chanspec(const StationBss &bss) noexcept {
    constexpr uint16_t band_mask = 0xc000, width_mask = 0x3800, width20 = 0x1000;
    if ((bss.chanspec & width_mask) == width20) return bss.chanspec;
    unsigned primary = bss.channel;
    if (!primary) {
        const unsigned center = bss.chanspec & 0xffu;
        const unsigned width = (bss.chanspec >> 11) & 7u;
        const unsigned sideband = (bss.chanspec >> 8) & 7u;
        if (width >= 2 && width <= 5) {
            const unsigned sub = 1u << (width - 2);
            if (sideband < sub) {
                const int ch = static_cast<int>(center + 4u * sideband) - static_cast<int>(2u * (sub - 1u));
                if (ch > 0 && ch <= 196) primary = static_cast<unsigned>(ch);
            }
        }
    }
    if (!primary) return 0;
    return static_cast<uint16_t>((bss.chanspec & band_mask) | width20 | primary);
}

constexpr void pack_station_join(uint8_t (&join)[70], ByteView ssid, const StationBss &bss) noexcept {
    for (auto &byte : join) byte = 0;
    store_le32(join, static_cast<uint32_t>(ssid.count));
    for (unsigned i = 0; i < ssid.count && i < 32; ++i) join[4 + i] = ssid.bytes[i];
    join[36] = 0xff; // Default scan type.
    for (unsigned i = 40; i < 56; ++i) join[i] = 0xff; // Firmware dwell and probe defaults.
    for (unsigned i = 0; i < 6; ++i) join[56 + i] = bss.bssid[i];
    store_le32(join + 64, 1);
    store_le16(join + 68, station_join_chanspec(bss));
}

constexpr ByteView sae_event_body(ByteView payload) noexcept {
    constexpr unsigned metadata = 16, management = 24, authentication = 6;
    if (payload.count < metadata + management + authentication ||
        payload.count > metadata + management + kSaeFrameMax) return {};
    const auto *frame = payload.bytes + metadata;
    if ((load_le16(frame) & 0x00fcu) != 0x00b0u || load_le16(frame + management) != 3) return {};
    return {frame + management, payload.count - metadata - management};
}

constexpr void pack_sae_tx(uint8_t *command, ByteView body, const StationBss &bss, uint32_t id) noexcept {
    for (unsigned i = 0; i < 32; ++i) command[i] = 0;
    store_le32(command + 4, 4000); // MGMT_AUTH_FRAME_DWELL_TIME, milliseconds.
    store_le16(command + 8, static_cast<uint16_t>(body.count));
    store_le16(command + 10, 0x00b0);
    store_le16(command + 12, bss.channel);
    for (unsigned i = 0; i < 6; ++i) command[14 + i] = command[20 + i] = bss.bssid[i];
    store_le32(command + 28, id);
    for (unsigned i = 0; i < body.count; ++i) command[32 + i] = body.bytes[i];
}

constexpr void pack_sae_result(uint8_t (&command)[60], ByteView ssid, const uint8_t *bssid,
                               const uint8_t *pmkid) noexcept {
    for (auto &byte : command) byte = 0;
    store_le16(command, pmkid ? 4 : 3); // BRCMF_EXTAUTH_SUCCESS / BRCMF_EXTAUTH_FAIL.
    for (unsigned i = 0; i < 6; ++i) command[2 + i] = bssid[i];
    store_le32(command + 8, static_cast<uint32_t>(ssid.count));
    for (unsigned i = 0; i < ssid.count && i < 32; ++i) command[12 + i] = ssid.bytes[i];
    if (pmkid) for (unsigned i = 0; i < 16; ++i) command[44 + i] = pmkid[i];
}

inline constexpr unsigned kWsecKeyBytes = 164;

constexpr void pack_ccmp_key(uint8_t (&out)[kWsecKeyBytes], const uint8_t *bssid, unsigned index,
                             const uint8_t *key, const uint8_t *rsc) noexcept {
    for (auto &byte : out) byte = 0;
    store_le32(out, index);
    if (!bssid) store_le32(out + 116, 1u << 1); // BRCMF_PRIMARY_KEY for default/group slots.
    if (key) {
        store_le32(out + 4, 16);
        for (unsigned i = 0; i < 16; ++i) out[8 + i] = key[i];
        store_le32(out + 112, 4); // CRYPTO_ALGO_AES_CCM.
    }
    if (rsc) {
        store_le32(out + 132, 1);
        store_le32(out + 140, load_le32(rsc + 2));
        store_le16(out + 144, load_le16(rsc));
    }
    if (bssid) for (unsigned i = 0; i < 6; ++i) out[156 + i] = bssid[i];
}

constexpr void pack_station_data(uint8_t *frame, uint16_t size, uint8_t sequence) noexcept {
    pack_sdpcm_control(frame, size, sequence);
    frame[5] = 2;  // SDPCM data.
    frame[12] = 0x20; // BDC version 2, no checksum offload.
    frame[13] = 0;
    frame[14] = 0;
    frame[15] = 0;
}

} // namespace pectin::wifi

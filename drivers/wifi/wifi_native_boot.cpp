#include "sdio_bcm2712_dat1.hpp"
#include "wifi_native_registry.hpp"

#include "aes_accel.hpp"
#include "wifi_io80211_26b131.hpp"
#include "wifi_native_scan_worker.hpp"
#include "wifi_native_skywalk.hpp"
#include "wifi_native_wcl_join.hpp"
#include "wifi_native_wpa2.hpp"

inline void *operator new(size_t, void *memory) noexcept { return memory; }

namespace pectin::wifi::native {
namespace {

// A copy of the supplicant's result while the reply waits for the radio. The
// key fields have its sizes, the counter the six bytes CCMP uses.
struct PendingEapolReply {
    using Result = Wpa2Supplicant::Result;
    bool active;
    uint8_t frame[Wpa2Supplicant::kMaxReplyBytes];
    size_t frame_len;
    Wpa2Supplicant::Action action;
    uint8_t tk[sizeof(Result::tk)];
    uint8_t gtk[sizeof(Result::gtk)];
    uint8_t rsc[6];
    uint8_t gtk_index;
    bool have_gtk;
    unsigned attempts;
};

struct NativeStation {
    sdio::Bcm2712Host host;
    sdio::Dat1Interrupt irq{host};
    Backplane bus{host};
    ControlLink radio{bus};
    Wpa2Supplicant wpa2;
    PendingEapolReply pending_eapol{};
    bool roam_pending{};
    uint64_t tx_ok{};
    uint64_t rx_ok{};
    uint64_t reported_us{};
    uint64_t reported_tx{};
    uint64_t reported_rx{};
    StationEndpoint endpoint;
};

struct ScanDelivery {
    ScanEvents &events;
    const WclScanRequest &request;
    const EscanTarget &target;
    int16_t fallback_noise;
    unsigned seen;
    unsigned reported;
};

void post_assoc_failure(StationEndpoint &endpoint, uint16_t status, uint16_t reason, const uint8_t *bssid) noexcept {
    uint8_t assoc[kAssocEventBytes];
    write_assoc_event(assoc, status, reason, true, bssid);
    post_stock_scan_event(&endpoint.wcl, kMessageAssocComplete, {assoc, sizeof(assoc)});
    uint8_t set_ssid[kSetSsidEventBytes];
    write_set_ssid_event(set_ssid, status, reason, bssid);
    post_stock_scan_event(&endpoint.wcl, kMessageSetSsidComplete, {set_ssid, sizeof(set_ssid)});
    uint8_t connect[kConnectCompleteBytes];
    write_connect_complete_event(connect, status, reason, bssid);
    post_stock_scan_event(&endpoint.wcl, kMessageConnectComplete, {connect, sizeof(connect)});
}

void post_link_status(StationEndpoint &endpoint, const uint8_t *bssid, bool link_up, uint32_t reason) noexcept {
    uint8_t link[kLinkStatusIndBytes];
    write_link_status_ind(link, bssid, link_up, reason);
    post_stock_scan_event(&endpoint.wcl, kMessageLinkStatusInd, {link, sizeof(link)});
}

void post_link_quality(StationEndpoint &endpoint, const LinkQuality &link) noexcept {
    uint8_t report[kLinkQualityBytes];
    if (write_link_quality(report, link))
        post_stock_scan_event(&endpoint.wcl, kMessageLinkQuality, {report, sizeof(report)});
}

void post_assoc_success(StationEndpoint &endpoint, const uint8_t *bssid, bool send_connect_complete) noexcept {
    uint8_t assoc[kAssocEventBytes];
    write_assoc_event(assoc, 0, 0, true, bssid);
    post_stock_scan_event(&endpoint.wcl, kMessageAssocComplete, {assoc, sizeof(assoc)});
    uint8_t set_ssid[kSetSsidEventBytes];
    write_set_ssid_event(set_ssid, 0, 0, bssid);
    post_stock_scan_event(&endpoint.wcl, kMessageSetSsidComplete, {set_ssid, sizeof(set_ssid)});
    post_link_status(endpoint, bssid, true, 0);
    if (send_connect_complete) {
        uint8_t connect[kConnectCompleteBytes];
        write_connect_complete_event(connect, 0, 0, bssid);
        post_stock_scan_event(&endpoint.wcl, kMessageConnectComplete, {connect, sizeof(connect)});
    }
}

void post_connect_complete(StationEndpoint &endpoint, const uint8_t *bssid) noexcept {
    uint8_t connect[kConnectCompleteBytes];
    write_connect_complete_event(connect, 0, 0, bssid);
    post_stock_scan_event(&endpoint.wcl, kMessageConnectComplete, {connect, sizeof(connect)});
}

void post_deauth(StationEndpoint &endpoint, uint16_t reason, const uint8_t *bssid, bool is_deauth) noexcept {
    uint8_t deauth[kDeauthDisassocBytes];
    write_deauth_disassoc_event(deauth, reason, bssid, is_deauth);
    post_stock_scan_event(&endpoint.wcl, kMessageDeauthDisassoc, {deauth, sizeof(deauth)});
    post_link_status(endpoint, bssid, false, reason);
}

[[gnu::cold, clang::minsize]] void read_firmware_channels(ControlLink &radio, FirmwareScanChannels &channels) noexcept {
    uint8_t country[12];
    if (radio.iovar(kGetIovar, "country", country, sizeof(country)))
        (void)read_firmware_country({country, sizeof(country)}, channels.country);

    uint8_t data[1536]; // BRCMF_DCMD_MEDLEN for firmware chanspec lists.
    if (!parse_firmware_scan_channels(radio.read_chanspecs(data, sizeof(data)), channels)) {
        klog("[pectin:wifi] native firmware channel list unavailable\n");
        return;
    }
    unsigned kept = 0, active = 0, dfs = 0;
    for (unsigned index = 0; index < channels.count; ++index) {
        auto channel = channels.entries[index];
        uint32_t info = 0;
        if (!radio.read_channel_info(channel.chanspec, info)) {
            klog("[pectin:wifi] native per_chan_info failed chanspec=%04x\n", channel.chanspec);
            channels.count = 0;
            return;
        }
        channel.flags = firmware_scan_flags(channel.flags, info);
        if (!channel.flags) continue;
        channels.entries[kept++] = channel;
        active += (channel.flags & kChannelActive) != 0;
        dfs += (channel.flags & kChannelDfs) != 0;
    }
    channels.count = kept;
    klog("[pectin:wifi] native firmware channels count=%u active=%u dfs=%u country=%s\n",
         kept, active, dfs, channels.country);
}

bool build_scan_target(const WclScanRequest &request, const FirmwareScanChannels &allowed, EscanTarget &target,
                       uint16_t (&channels)[kFirmwareScanChannelMax], ByteView (&ssids)[kEscanMaxSsids]) noexcept {
    if (request.channel_count > kEscanMaxChannels || request.ssid_count > kEscanMaxSsids) return false;
    // Use passive scan for broadcast UI scans (and private-address scans) so all 36 channels
    // including 5 GHz DFS channels are scanned without dropping DFS or leaking the real MAC.
    target = {request.scan_type == 1 && !request.private_address && request.ssid_count > 0,
              channels, 0, ssids, request.ssid_count};
    for (unsigned index = 0; index < allowed.count; ++index) {
        const auto channel = allowed.entries[index];
        if (target.active && !(channel.flags & kChannelActive)) continue;
        bool selected = !request.channel_count;
        for (unsigned item = 0; item < request.channel_count && !selected; ++item) {
            WclChannel requested{};
            selected = request.channel_at(item, requested) &&
                primary_scan_chanspec(requested.number, requested.flags) == channel.chanspec;
        }
        if (selected) channels[target.channel_count++] = channel.chanspec;
    }
    if (!target.channel_count) return false;
    for (unsigned index = 0; index < request.ssid_count; ++index)
        if (!request.ssid_at(index, ssids[index])) return false;
    return true;
}

bool matches_scan(const ScanDelivery &delivery, const ScanBss &bss) noexcept {
    const auto &request = delivery.request;
    constexpr uint8_t broadcast[] = {255, 255, 255, 255, 255, 255};
    if (!matches_bssid(same_bytes(request.bssid, broadcast, sizeof(broadcast)) ? kAnyBssid : request.bssid,
                       bss.bssid)) return false;
    const auto band = (bss.chanspec & 0xc000u) == 0xc000u ? kChannel5Ghz : kChannel2Ghz;
    const auto observed = primary_scan_chanspec(wcl_primary_channel(bss.chanspec), band);
    bool channel_match = false;
    for (unsigned index = 0; index < delivery.target.channel_count && !channel_match; ++index)
        channel_match = delivery.target.channels[index] == observed;
    if (!channel_match) return false;
    if (!request.ssid_count) return true;
    for (unsigned index = 0; index < request.ssid_count; ++index) {
        ByteView ssid{};
        if (request.ssid_at(index, ssid) && (!ssid.count ||
            (ssid.count == bss.ssid.count && same_bytes(ssid.bytes, bss.ssid.bytes, ssid.count)))) return true;
    }
    return false;
}

void flush_pending_eapol(NativeStation &station) noexcept {
    auto &p = station.pending_eapol;
    if (!p.active) return;
    const auto tx = station.radio.send_data({p.frame, p.frame_len});
    if (tx == ControlLink::Tx::Blocked && ++p.attempts < 100u) return;

    if (p.action == Wpa2Supplicant::Action::SendM2) {
        klog("[pectin:wifi] native WPA2 M1->M2 tx=%u bytes=%zu attempts=%u\n",
             static_cast<unsigned>(tx), p.frame_len, p.attempts);
    } else if (p.action == Wpa2Supplicant::Action::InstallPtkGtkAndSendM4) {
        bool auth_ok = false;
        if (tx == ControlLink::Tx::Sent) {
            const bool ptk_ok = station.radio.set_ccmp_key(true, 0, p.tk, nullptr);
            const bool gtk_ok = !p.have_gtk ||
                station.radio.set_ccmp_key(false, p.gtk_index, p.gtk, p.rsc);
            auth_ok = ptk_ok && gtk_ok && station.radio.authorize();
            klog("[pectin:wifi] native WPA2 M3->M4 tx=%u ptk=%u gtk=%u(idx=%u) auth=%u\n",
                 static_cast<unsigned>(tx), ptk_ok, gtk_ok, p.gtk_index, auth_ok);
        }
    } else if (p.action == Wpa2Supplicant::Action::InstallGtkAndSendG2) {
        const bool gtk_ok = (tx == ControlLink::Tx::Sent) &&
            station.radio.set_ccmp_key(false, p.gtk_index, p.gtk, p.rsc);
        klog("[pectin:wifi] native WPA2 G1->G2 tx=%u gtk=%u(idx=%u)\n",
             static_cast<unsigned>(tx), gtk_ok, p.gtk_index);
    }
    erase_secret(&p, sizeof(p));
}

void receive_frame(void *context, ByteView frame) noexcept {
    auto &station = *static_cast<NativeStation *>(context);
    auto &endpoint = station.endpoint;
    const auto st = station.radio.station();
    const bool is_eapol = eapol_frame(frame);
    if (is_eapol && station.wpa2.armed()) {
        Wpa2Supplicant::Result res{};
        station.wpa2.process_eapol(frame, pectin::aes::aes128_decrypt_block, res);
        if (res.action == Wpa2Supplicant::Action::SendM2 ||
            res.action == Wpa2Supplicant::Action::InstallPtkGtkAndSendM4 ||
            res.action == Wpa2Supplicant::Action::InstallGtkAndSendG2) {
            auto &p = station.pending_eapol;
            erase_secret(&p, sizeof(p));
            if (res.reply_len <= sizeof(p.frame)) {
                p.active = true;
                mem_copy(p.frame, res.reply, res.reply_len);
                p.frame_len = res.reply_len;
                p.action = res.action;
                mem_copy(p.tk, res.tk, sizeof(p.tk));
                mem_copy(p.gtk, res.gtk, sizeof(p.gtk));
                mem_copy(p.rsc, res.rsc, sizeof(p.rsc));
                p.gtk_index = res.gtk_index;
                p.have_gtk = res.have_gtk;
                p.attempts = 0;
                flush_pending_eapol(station);
            }
        } else if (res.action == Wpa2Supplicant::Action::MicMismatch) {
            klog("[pectin:wifi] native WPA2 EAPOL MIC mismatch (wrong password?)\n");
        }
        erase_secret(&res, sizeof(res));
        return;
    }
    if ((st == ControlLink::Station::Connected ||
         (st == ControlLink::Station::Associated && is_eapol)) &&
        endpoint.pool && endpoint.rx) {
        const bool ok = receive_skywalk_frame(*endpoint.pool, *endpoint.rx, frame);
        if (ok) {
            ++station.rx_ok;
            endpoint.rx_packets = station.rx_ok;
        }
        if (is_eapol) klog("[pectin:wifi] native EAPOL RX bytes=%zu enqueued=%u\n", frame.count, ok);
    }
}

[[gnu::cold, clang::minsize]] void dispose(NativeStation *station) noexcept {
    station->wpa2.reset();
    erase_secret(&station->pending_eapol, sizeof(station->pending_eapol));
    erase_secret(station->endpoint.cached_pmk, sizeof(station->endpoint.cached_pmk));
    erase_secret(station->endpoint.key_ring, sizeof(station->endpoint.key_ring));
    if (station->endpoint.lock) kpi_IOLockFree(station->endpoint.lock);
    station->~NativeStation();
    kpi_IOFreeData(station, sizeof(NativeStation));
}

bool is_broadcast_or_zero(const uint8_t *mac) noexcept {
    constexpr uint8_t ff[6]{0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
    return same_bytes(mac, ff, 6) || same_bytes(mac, kAnyBssid, 6);
}

void service_cipher_keys(NativeStation &station) noexcept {
    auto &endpoint = station.endpoint;
    for (;;) {
        PendingCipherKey item{};
        bool have = false;
        kpi_IOLockLock(endpoint.lock);
        if (endpoint.key_head != endpoint.key_tail) {
            mem_copy(&item, &endpoint.key_ring[endpoint.key_head], sizeof(item));
            erase_secret(&endpoint.key_ring[endpoint.key_head], sizeof(PendingCipherKey));
            endpoint.key_head = (endpoint.key_head + 1u) % StationEndpoint::kKeyRingSize;
            have = true;
        }
        kpi_IOLockUnlock(endpoint.lock);
        if (!have) break;

        if (item.cipher_type == 6u || item.cipher_type == 9u) {
            kpi_IOLockLock(endpoint.lock);
            erase_secret(endpoint.cached_pmk, sizeof(endpoint.cached_pmk));
            if (item.key_len && item.key_len <= sizeof(endpoint.cached_pmk)) {
                mem_copy(endpoint.cached_pmk, item.key_data, item.key_len);
                endpoint.cached_pmk_len = item.key_len;
                endpoint.cached_pmk_passphrase = (item.cipher_type == 9u);
            } else {
                endpoint.cached_pmk_len = 0;
                endpoint.cached_pmk_passphrase = false;
            }
            kpi_IOLockUnlock(endpoint.lock);
            klog("[pectin:wifi] native PMK cached len=%u pass=%u\n", item.key_len, item.cipher_type == 9u);
        } else if (item.cipher_type == 0u) {
            (void)station.radio.clear_keys();
            klog("[pectin:wifi] native cipher keys cleared\n");
        } else if (item.cipher_type == 5u || item.cipher_type == 8u) {
            const bool pairwise = !is_broadcast_or_zero(item.key_ea) && item.key_index == 0u;
            const bool ok = station.radio.set_ccmp_key(pairwise, item.key_index,
                                                       item.key_len ? item.key_data : nullptr, nullptr);
            klog("[pectin:wifi] native key applied cipher=%u pairwise=%u idx=%u ok=%u\n",
                 item.cipher_type, pairwise, item.key_index, ok);
            if (ok && station.radio.authorize()) {
                kpi_IOLockLock(endpoint.lock);
                endpoint.connected = true;
                kpi_IOLockUnlock(endpoint.lock);
                klog("[pectin:wifi] native host RSN authorized -> Connected\n");
            }
        } else {
            klog("[pectin:wifi] native cipher=%u ignored\n", item.cipher_type);
        }
        erase_secret(&item, sizeof(item));
    }
}

void on_roam_started(void *context) noexcept {
    if (context) static_cast<NativeStation *>(context)->roam_pending = true;
}

void service_roam(NativeStation &station, ControlLink::Station &prev_state) noexcept {
    if (!station.roam_pending) return;
    station.roam_pending = false;
    auto &endpoint = station.endpoint;
    uint8_t pmk[32];
    uint8_t active_mac[6];
    uint8_t old_bssid[6];
    bool have_pmk = false;
    kpi_IOLockLock(endpoint.lock);
    if (endpoint.cached_pmk_len == sizeof(pmk)) {
        mem_copy(pmk, endpoint.cached_pmk, sizeof(pmk));
        have_pmk = true;
    }
    mem_copy(active_mac, endpoint.radio_address, sizeof(active_mac));
    mem_copy(old_bssid, endpoint.active_bss.bssid, sizeof(old_bssid));
    kpi_IOLockUnlock(endpoint.lock);

    StationBss new_bss{};
    uint8_t rsn[kRsnIeMax];
    unsigned rsn_len = 0;
    if (have_pmk && station.radio.confirm_wpa2_roam(new_bss, rsn, rsn_len)) {
        erase_secret(&station.pending_eapol, sizeof(station.pending_eapol));
        station.wpa2.reset();
        const bool armed = station.wpa2.arm(pmk, new_bss.bssid, active_mac, {rsn, rsn_len}, now_usec());
        erase_secret(pmk, sizeof(pmk));
        if (armed) {
            kpi_IOLockLock(endpoint.lock);
            mem_copy(&endpoint.active_bss, &new_bss, sizeof(new_bss));
            endpoint.connected = false;
            kpi_IOLockUnlock(endpoint.lock);
            prev_state = ControlLink::Station::Associated;
            klog("[pectin:wifi] native WPA2 roam re-armed for bssid=%012llx\n",
                 static_cast<unsigned long long>(mac_number(new_bss.bssid)));
            return;
        }
    }
    erase_secret(pmk, sizeof(pmk));
    station.wpa2.reset();
    erase_secret(&station.pending_eapol, sizeof(station.pending_eapol));
    (void)station.radio.disconnect();
    kpi_IOLockLock(endpoint.lock);
    endpoint.associated = false;
    endpoint.connected = false;
    endpoint.connect_complete_sent = false;
    endpoint.active_beacon_len = 0;
    endpoint.active_rsn_len = 0;
    kpi_IOLockUnlock(endpoint.lock);
    post_deauth(endpoint, 1, old_bssid, true);
    prev_state = ControlLink::Station::Idle;
}

void service_leave_and_abort(NativeStation &station, ControlLink::Station &prev_state) noexcept {
    auto &endpoint = station.endpoint;
    kpi_IOLockLock(endpoint.lock);
    const bool leave = endpoint.leave_pending;
    const bool abort = endpoint.join_abort_pending;
    endpoint.leave_pending = false;
    endpoint.join_abort_pending = false;
    uint8_t bssid[6];
    mem_copy(bssid, endpoint.active_bss.bssid, 6);
    kpi_IOLockUnlock(endpoint.lock);
    if (!leave && !abort) return;

    const bool was_joining = (prev_state == ControlLink::Station::Joining);
    const bool was_up = (prev_state == ControlLink::Station::Associated ||
                         prev_state == ControlLink::Station::Connected);
    station.wpa2.reset();
    erase_secret(&station.pending_eapol, sizeof(station.pending_eapol));
    (void)station.radio.disconnect();
    kpi_IOLockLock(endpoint.lock);
    endpoint.associated = false;
    endpoint.connected = false;
    endpoint.connect_complete_sent = false;
    endpoint.cached_rssi = 0;
    endpoint.cached_rate_mbps = 0;
    endpoint.cached_nrate = 0;
    endpoint.active_beacon_len = 0;
    endpoint.active_rsn_len = 0;
    mem_zero(&endpoint.active_bss, sizeof(endpoint.active_bss));
    kpi_IOLockUnlock(endpoint.lock);
    prev_state = ControlLink::Station::Idle;
    if (abort && was_joining) post_assoc_failure(endpoint, 1, 1, bssid);
    else if (leave && was_up) post_link_status(endpoint, bssid, false, 0);
    klog("[pectin:wifi] native station disconnected (leave=%u abort=%u)\n", leave, abort);
}

void service_power(NativeStation &station) noexcept {
    auto &endpoint = station.endpoint;
    bool pending = false;
    bool target = true;
    kpi_IOLockLock(endpoint.lock);
    if (endpoint.power_pending) {
        pending = true;
        target = endpoint.power_target;
        endpoint.power_pending = false;
    }
    kpi_IOLockUnlock(endpoint.lock);
    if (!pending) return;
    const bool ok = station.radio.set_radio_power(target);
    klog("[pectin:wifi] native radio power=%u ok=%u\n", target, ok);
}

void service_country(NativeStation &station) noexcept {
    auto &endpoint = station.endpoint;
    char cc[3]{};
    bool pending = false;
    kpi_IOLockLock(endpoint.lock);
    if (endpoint.country_pending && endpoint.radio_up) {
        mem_copy(cc, endpoint.pending_country, sizeof(cc));
        endpoint.country_pending = false;
        pending = true;
    }
    kpi_IOLockUnlock(endpoint.lock);
    if (!pending) return;
    const bool ok = station.radio.set_country(cc);
    klog("[pectin:wifi] country %s ok=%u\n", cc, ok);
    if (!ok) return;
    FirmwareScanChannels updated;
    mem_zero(&updated, sizeof(updated));
    read_firmware_channels(station.radio, updated);
    if (!updated.count) return;
    kpi_IOLockLock(endpoint.lock);
    mem_copy(&endpoint.channels, &updated, sizeof(updated));
    kpi_IOLockUnlock(endpoint.lock);
    post_stock_scan_event(&endpoint.wcl, kMessageCountryChanged, {});
}

void service_mac_address(NativeStation &station) noexcept {
    auto &endpoint = station.endpoint;
    uint8_t mac[6];
    bool pending = false;
    kpi_IOLockLock(endpoint.lock);
    if (endpoint.mac_pending) {
        mem_copy(mac, endpoint.pending_address, sizeof(mac));
        endpoint.mac_pending = false;
        pending = !same_bytes(mac, endpoint.radio_address, sizeof(mac));
    }
    kpi_IOLockUnlock(endpoint.lock);
    if (!pending) return;
    if (station.radio.set_cur_etheraddr(mac)) {
        kpi_IOLockLock(endpoint.lock);
        mem_copy(endpoint.radio_address, mac, sizeof(mac));
        kpi_IOLockUnlock(endpoint.lock);
    }
}

void service_join(NativeStation &station, ControlLink::Station &prev_state) noexcept {
    auto &endpoint = station.endpoint;
    uint8_t request[kWclAssociateBytes];
    uint8_t pmk[64];
    unsigned pmk_len = 0;
    bool pmk_pass = false;
    uint8_t old_bssid[6];
    bool was_up = false;
    kpi_IOLockLock(endpoint.lock);
    const bool pending = endpoint.join_pending;
    if (pending) {
        mem_copy(request, endpoint.join_request, sizeof(request));
        pmk_len = endpoint.cached_pmk_len;
        pmk_pass = endpoint.cached_pmk_passphrase;
        if (pmk_len) mem_copy(pmk, endpoint.cached_pmk, pmk_len);
        was_up = endpoint.associated || endpoint.connected;
        mem_copy(old_bssid, endpoint.active_bss.bssid, sizeof(old_bssid));
        endpoint.join_pending = false;
    }
    kpi_IOLockUnlock(endpoint.lock);
    if (!pending) return;

    station.roam_pending = false;
    station.wpa2.reset();
    erase_secret(&station.pending_eapol, sizeof(station.pending_eapol));
    if (was_up) {
        kpi_IOLockLock(endpoint.lock);
        endpoint.associated = false;
        endpoint.connected = false;
        endpoint.connect_complete_sent = false;
        endpoint.active_beacon_len = 0;
        endpoint.active_rsn_len = 0;
        kpi_IOLockUnlock(endpoint.lock);
        post_link_status(endpoint, old_bssid, false, 0);
    }
    StationBss selected{};
    uint8_t beacon[kWclBeaconBytesMax];
    size_t beacon_len = 0;
    const bool submitted = begin_wcl_native_join(station.radio, {request, sizeof(request)},
                                                 pmk_len ? pmk : nullptr, pmk_len, pmk_pass, selected,
                                                 beacon, &beacon_len);
    if (submitted && station.radio.fw_supplicant() && pmk_len == 32u) {
        uint8_t active_mac[6];
        kpi_IOLockLock(endpoint.lock);
        mem_copy(active_mac, endpoint.radio_address, sizeof(active_mac));
        kpi_IOLockUnlock(endpoint.lock);
        (void)station.wpa2.arm(pmk, selected.bssid, active_mac,
                               station.radio.last_assoc_rsn(), now_usec());
    }
    erase_secret(pmk, sizeof(pmk));
    if (!submitted) {
        WclJoinRequest parsed{};
        WclJoinCandidate cand{};
        const uint8_t *fail_bssid = (read_wcl_join_request({request, sizeof(request)}, parsed) == JoinRequestResult::Valid &&
                                     parsed.candidate_at(0, cand)) ? cand.bssid : kAnyBssid;
        klog("[pectin:wifi] native WCL join submit failed\n");
        post_assoc_failure(endpoint, 1, 1, fail_bssid);
        prev_state = ControlLink::Station::Idle;
        return;
    }

    const auto assoc_rsn = station.radio.last_assoc_rsn();
    int16_t live_noise = 0;
    const bool got_noise = station.radio.read_noise(live_noise);
    kpi_IOLockLock(endpoint.lock);
    if (got_noise) endpoint.cached_noise = live_noise;
    const int16_t noise = endpoint.cached_noise;
    mem_copy(&endpoint.active_bss, &selected, sizeof(selected));
    if (beacon_len && beacon_len <= sizeof(endpoint.active_beacon)) {
        mem_copy(endpoint.active_beacon, beacon, beacon_len);
        if (load_le16(endpoint.active_beacon + 0x34) == 0 && noise < 0 && noise >= -127) {
            store_le16(endpoint.active_beacon + 0x34, static_cast<uint16_t>(noise));
            if (selected.rssi < 0 && selected.rssi >= -127)
                store_le16(endpoint.active_beacon + 0x36,
                           static_cast<uint16_t>(selected.rssi > noise ? selected.rssi - noise : 0));
        }
        endpoint.active_beacon_len = beacon_len;
    } else {
        endpoint.active_beacon_len = 0;
    }
    if (assoc_rsn.bytes && assoc_rsn.count && assoc_rsn.count <= sizeof(endpoint.active_rsn)) {
        mem_copy(endpoint.active_rsn, assoc_rsn.bytes, assoc_rsn.count);
        endpoint.active_rsn_len = assoc_rsn.count;
    } else {
        endpoint.active_rsn_len = 0;
    }
    endpoint.associated = false;
    endpoint.connected = false;
    endpoint.connect_complete_sent = false;
    endpoint.cached_rssi = selected.rssi;
    endpoint.cached_rate_mbps = (selected.chanspec & 0xc000u) == 0xc000u ? 433u : 72u;
    endpoint.cached_nrate = 0;
    kpi_IOLockUnlock(endpoint.lock);
    prev_state = ControlLink::Station::Joining;
}

void service_station_state(NativeStation &station, ControlLink::Station &prev_state) noexcept {
    auto &endpoint = station.endpoint;
    const auto cur = station.radio.station();
    if (cur == prev_state) return;

    uint8_t bssid[6];
    mem_copy(bssid, station.radio.bssid(), 6);
    if (cur == ControlLink::Station::Associated) {
        int16_t noise = 0;
        const bool got_noise = station.radio.read_noise(noise);
        const bool host_rsn = !station.radio.fw_supplicant();
        kpi_IOLockLock(endpoint.lock);
        if (got_noise) endpoint.cached_noise = noise;
        endpoint.associated = true;
        if (host_rsn) endpoint.connect_complete_sent = true;
        kpi_IOLockUnlock(endpoint.lock);
        klog("[pectin:wifi] native WCL posting assoc complete (bssid=%012llx host_rsn=%u)\n",
             static_cast<unsigned long long>(mac_number(bssid)), host_rsn);
        post_assoc_success(endpoint, bssid, host_rsn);
    } else if (cur == ControlLink::Station::Connected) {
        int16_t rssi = 0, noise = 0;
        uint32_t rate = 0;
        const bool got_rssi = station.radio.read_rssi(rssi);
        const bool got_noise = station.radio.read_noise(noise);
        const bool got_rate = station.radio.read_rate(rate);
        // The router's channel can be wider than the one both sides agreed on.
        uint16_t chanspec = 0;
        uint32_t nrate = 0;
        const bool got_nrate = station.radio.read_nrate(nrate);
        const bool got_channel = station.radio.read_chanspec(chanspec) && wcl_primary_channel(chanspec);
        klog("[pectin:wifi] connected on channel %u (chanspec=%04x router=%04x rate=%u nrate=%08x country=%s)\n",
             wcl_primary_channel(chanspec), chanspec, endpoint.active_bss.chanspec, rate, nrate,
             endpoint.channels.country);
        kpi_IOLockLock(endpoint.lock);
        if (got_channel) endpoint.active_bss.chanspec = chanspec;
        const bool need_assoc = !endpoint.associated;
        const bool need_connect = !endpoint.connect_complete_sent;
        endpoint.associated = true;
        endpoint.connected = true;
        endpoint.connect_complete_sent = true;
        if (got_rssi) endpoint.cached_rssi = rssi;
        if (got_noise) endpoint.cached_noise = noise;
        if (got_rate) endpoint.cached_rate_mbps = rate;
        if (got_nrate) endpoint.cached_nrate = nrate;
        char country[3]{};
        if (endpoint.active_beacon_len > kWclBeaconHeaderBytes &&
            router_country({endpoint.active_beacon + kWclBeaconHeaderBytes,
                            endpoint.active_beacon_len - kWclBeaconHeaderBytes}, country) &&
            (country[0] != endpoint.channels.country[0] || country[1] != endpoint.channels.country[1])) {
            mem_copy(endpoint.pending_country, country, sizeof(country));
            endpoint.country_pending = true;
        }
        kpi_IOLockUnlock(endpoint.lock);
        if (need_assoc) {
            klog("[pectin:wifi] native WCL posting assoc+connect complete (bssid=%012llx)\n",
                 static_cast<unsigned long long>(mac_number(bssid)));
            post_assoc_success(endpoint, bssid, need_connect);
        } else if (need_connect) {
            klog("[pectin:wifi] native WCL posting connect complete (bssid=%012llx)\n",
                 static_cast<unsigned long long>(mac_number(bssid)));
            post_connect_complete(endpoint, bssid);
        }
    } else if (cur == ControlLink::Station::Failed) {
        const uint16_t reason = station.radio.last_disconnect_reason() ? station.radio.last_disconnect_reason() : 1u;
        const bool is_deauth = station.radio.last_disconnect_deauth();
        kpi_IOLockLock(endpoint.lock);
        const bool during_join = !endpoint.connect_complete_sent;
        const bool was_associated = endpoint.associated;
        endpoint.associated = false;
        endpoint.connected = false;
        endpoint.connect_complete_sent = false;
        endpoint.cached_rssi = 0;
        endpoint.cached_rate_mbps = 0;
        endpoint.cached_nrate = 0;
        endpoint.active_beacon_len = 0;
        endpoint.active_rsn_len = 0;
        kpi_IOLockUnlock(endpoint.lock);
        if (during_join && was_associated) {
            klog("[pectin:wifi] native WCL handshake failed reason=%u bssid=%012llx\n",
                 reason, static_cast<unsigned long long>(mac_number(bssid)));
            uint8_t connect[kConnectCompleteBytes];
            write_connect_complete_event(connect, 1, reason, bssid);
            post_stock_scan_event(&endpoint.wcl, kMessageConnectComplete, {connect, sizeof(connect)});
            post_link_status(endpoint, bssid, false, reason);
        } else if (during_join) {
            klog("[pectin:wifi] native WCL join failed reason=%u bssid=%012llx\n",
                 reason, static_cast<unsigned long long>(mac_number(bssid)));
            post_assoc_failure(endpoint, 1, reason, bssid);
        } else {
            klog("[pectin:wifi] native WCL link lost reason=%u deauth=%u bssid=%012llx\n",
                 reason, is_deauth, static_cast<unsigned long long>(mac_number(bssid)));
            post_deauth(endpoint, reason, bssid, is_deauth);
        }
        station.wpa2.reset();
        (void)station.radio.disconnect();
        prev_state = ControlLink::Station::Idle;
        return;
    }
    prev_state = cur;
}

enum class TxRingState { Idle, More, Retry };

TxRingState service_tx_ring(NativeStation &station) noexcept {
    auto &endpoint = station.endpoint;
    if (!endpoint.tx) return TxRingState::Idle;
    bool more = false;
    for (unsigned n = 0; n < 16; ++n) {
        IOSkywalkPacket *packet = nullptr;
        kpi_IOLockLock(endpoint.lock);
        if (endpoint.tx_head != endpoint.tx_tail) packet = endpoint.tx_ring[endpoint.tx_head];
        kpi_IOLockUnlock(endpoint.lock);
        if (!packet) break;
        const auto tx = transmit_skywalk_packet(station.radio, *endpoint.tx, *packet);
        if (tx == PacketTransmission::Retry) return TxRingState::Retry;
        if (tx == PacketTransmission::Sent) {
            ++station.tx_ok;
            endpoint.tx_packets = station.tx_ok;
        }
        kpi_IOLockLock(endpoint.lock);
        if (endpoint.tx_head != endpoint.tx_tail && endpoint.tx_ring[endpoint.tx_head] == packet) {
            endpoint.tx_ring[endpoint.tx_head] = nullptr;
            endpoint.tx_head = (endpoint.tx_head + 1u) % StationEndpoint::kTxRingSize;
        }
        more = (endpoint.tx_head != endpoint.tx_tail);
        kpi_IOLockUnlock(endpoint.lock);
    }
    return more ? TxRingState::More : TxRingState::Idle;
}

void service_link_quality(NativeStation &station, int16_t rssi, uint64_t now) noexcept {
    constexpr uint64_t interval_us = 5000000;
    if (now - station.reported_us < interval_us || !station.radio.confirms_peer()) return;
    auto &endpoint = station.endpoint;
    kpi_IOLockLock(endpoint.lock);
    const int16_t noise = endpoint.cached_noise;
    kpi_IOLockUnlock(endpoint.lock);
    post_link_quality(endpoint, {rssi, noise, static_cast<uint32_t>(station.tx_ok - station.reported_tx),
                                 static_cast<uint32_t>(station.rx_ok - station.reported_rx)});
    station.reported_us = now;
    station.reported_tx = station.tx_ok;
    station.reported_rx = station.rx_ok;
}

void wake_native_station(void *context) noexcept {
    if (context) static_cast<sdio::Dat1Interrupt *>(context)->wake();
}

uint64_t make_deadline_ms(uint64_t ms) noexcept {
    uint64_t delta = 0;
    kpi_nanoseconds_to_absolutetime(ms * 1000000ULL, &delta);
    return kpi_mach_absolute_time() + delta;
}

void worker(void *context) noexcept {
    auto *station = static_cast<NativeStation *>(context);
    if (!start_mac80211_service(station->endpoint)) {
        dispose(station);
        kpi_IOExitThread();
        return;
    }
    const bool irq_ok = station->irq.start();
    if (irq_ok) {
        station->endpoint.wake_context = &station->irq;
        station->endpoint.wake_worker = wake_native_station;
    }
    auto prev_state = ControlLink::Station::Idle;
    uint64_t last_telemetry_us = 0;
    for (;;) {
        station->host.begin_firmware_probe();
        service_leave_and_abort(*station, prev_state);
        service_power(*station);
        service_mac_address(*station);
        service_cipher_keys(*station);
        service_join(*station, prev_state);
        if (!station->radio.service()) {
            stop_mac80211_requests(station->endpoint);
            (void)publish_mac80211_availability(false);
            klog("[pectin:wifi] native firmware transport stopped\n");
            break;
        }
        flush_pending_eapol(*station);
        service_roam(*station, prev_state);
        service_station_state(*station, prev_state);
        const auto tx_state = service_tx_ring(*station);
        const bool tx_busy = (tx_state != TxRingState::Idle);
        const auto cur_st = station->radio.station();
        if (cur_st != ControlLink::Station::Joining && cur_st != ControlLink::Station::Associated &&
            !station->pending_eapol.active) {
            service_country(*station);
            service_mac80211_scan(station->endpoint, irq_ok ? &station->irq : nullptr);
        }

        const auto st = station->radio.station();
        if (st == ControlLink::Station::Connected) {
            const uint64_t now = now_usec();
            if (now - last_telemetry_us >= 1000000u) {
                last_telemetry_us = now;
                int16_t rssi = 0, noise = 0;
                uint32_t rate = 0, nrate = 0;
                const bool got_rssi = station->radio.read_rssi(rssi);
                const bool got_noise = station->radio.read_noise(noise);
                const bool got_rate = station->radio.read_rate(rate);
                const bool got_nrate = station->radio.read_nrate(nrate);
                if (got_rssi || got_noise || got_rate || got_nrate) {
                    kpi_IOLockLock(station->endpoint.lock);
                    if (got_rssi) station->endpoint.cached_rssi = rssi;
                    if (got_noise) station->endpoint.cached_noise = noise;
                    if (got_rate) station->endpoint.cached_rate_mbps = rate;
                    if (got_nrate) station->endpoint.cached_nrate = nrate;
                    kpi_IOLockUnlock(station->endpoint.lock);
                }
                if (got_rssi) service_link_quality(*station, rssi, now);
            }
        } else {
            station->reported_us = now_usec();
            station->reported_tx = station->tx_ok;
            station->reported_rx = station->rx_ok;
        }
        if (irq_ok) {
            if (tx_state == TxRingState::More) continue;
            if (station->irq.rearm_after_drain()) {
                const uint64_t wait_ms = (tx_state == TxRingState::Retry) ? 1u
                    : ((st == ControlLink::Station::Joining || st == ControlLink::Station::Associated) ? 50u
                       : (st == ControlLink::Station::Connected ? 1000u : 60000u));
                (void)station->irq.wait(make_deadline_ms(wait_ms));
                continue;
            }
        }
        const bool active = tx_busy || st == ControlLink::Station::Joining ||
                            st == ControlLink::Station::Associated || st == ControlLink::Station::Connected;
        kpi_IOSleep(active ? 1 : (station->endpoint.radio_up ? 10 : 20));
    }
    kpi_IOExitThread();
}

} // namespace

void service_mac80211_scan(StationEndpoint &station, sdio::Dat1Interrupt *dat1) noexcept {
    kpi_IOLockLock(station.lock);
    const bool pending = station.scan_pending;
    if (pending) {
        station.scan_running = true;
        station.scan_pending = false;
    }
    kpi_IOLockUnlock(station.lock);
    if (!pending) return;

    ScanEvents events(post_stock_scan_event, &station.wcl, station.scan_event);
    WclScanRequest request{};
    uint16_t channels[kFirmwareScanChannelMax];
    ByteView ssids[kEscanMaxSsids];
    EscanTarget target{};
    if (read_wcl_scan_request({station.scan_request, sizeof(station.scan_request)}, request) &&
        build_scan_target(request, station.channels, target, channels, ssids)) {
        klog("[pectin:wifi] native WCL scan requested type=%u private=%u active=%u channels=%u ssids=%u\n",
             request.scan_type, request.private_address, target.active, target.channel_count, target.ssid_count);
        int16_t live_noise = 0;
        if (station.radio->read_noise(live_noise)) {
            kpi_IOLockLock(station.lock);
            station.cached_noise = live_noise;
            kpi_IOLockUnlock(station.lock);
        }
        kpi_IOLockLock(station.lock);
        const int16_t fallback_noise = station.cached_noise;
        kpi_IOLockUnlock(station.lock);
        ScanDelivery delivery{events, request, target, fallback_noise, 0, 0};
        const auto report = [](void *context, const ScanBss &bss) {
            auto &state = *static_cast<ScanDelivery *>(context);
            ++state.seen;
            if (matches_scan(state, bss)) {
                ++state.reported;
                if (bss.phy_noise == 0 && state.fallback_noise < 0 && state.fallback_noise >= -127) {
                    ScanBss copy = bss;
                    copy.phy_noise = state.fallback_noise;
                    copy.snr = static_cast<int16_t>(copy.rssi > copy.phy_noise ? copy.rssi - copy.phy_noise : 0);
                    state.events.report(copy);
                } else {
                    state.events.report(bss);
                }
            }
        };
        ControlLink::ScanCompletion completion{};
        const bool ok = station.radio->scan(dat1, report, &delivery, &completion, &target);
        if (station.radio->read_noise(live_noise)) {
            kpi_IOLockLock(station.lock);
            station.cached_noise = live_noise;
            kpi_IOLockUnlock(station.lock);
        }
        const auto status = ok ? 0u : (completion.received && completion.firmware_status
            ? wcl_scan_status(completion.firmware_status) : static_cast<uint32_t>(kIOReturnError));
        events.complete(status);
        klog("[pectin:wifi] native WCL scan complete status=0x%x seen=%u reported=%u\n",
             status, delivery.seen, delivery.reported);
    } else {
        klog("[pectin:wifi] native WCL scan has no eligible channels (requested=%u active=%u)\n",
             request.channel_count, request.scan_type == 1);
        events.complete(static_cast<uint32_t>(kIOReturnBadArgument));
    }
    kpi_IOLockLock(station.lock);
    station.scan_running = false;
    kpi_IOLockUnlock(station.lock);
}

void stop_mac80211_requests(StationEndpoint &station) noexcept {
    kpi_IOLockLock(station.lock);
    station.accepting = false;
    station.radio_up = false;
    const bool queued = station.scan_pending;
    station.scan_pending = false;
    kpi_IOLockUnlock(station.lock);
    if (queued) {
        ScanEvents events(post_stock_scan_event, &station.wcl, station.scan_event);
        events.complete(static_cast<uint32_t>(kIOReturnOffline));
    }
}

bool start_native_station(bool is_d0, const MmioRegion &firmware,
                          const FirmwareDescriptor &descriptor,
                          bool (*identify)(sdio::Bcm2712Host &, Backplane &, WlanCores &, bool) noexcept) noexcept {
    void *memory = kpi_IOMallocData(sizeof(NativeStation));
    if (!memory) return false;
    auto *station = new (memory) NativeStation;
    mem_zero(&station->endpoint, sizeof(station->endpoint));
    station->endpoint.radio = &station->radio;
    station->endpoint.lock = kpi_IOLockAlloc();
    WlanCores cores{};
    if (station->endpoint.lock && station->host.initialize(is_d0) &&
        identify(station->host, station->bus, cores, true)) {
        station->host.begin_firmware_probe();
        if (start_radio(station->host, station->bus, cores, firmware, descriptor, station->radio,
                        station->endpoint.address) &&
            station->radio.prepare_station(receive_frame, nullptr, on_roam_started, station)) {
            mem_copy(station->endpoint.radio_address, station->endpoint.address,
                     sizeof(station->endpoint.radio_address));
            read_firmware_channels(station->radio, station->endpoint.channels);
            int16_t noise = 0;
            if (station->radio.read_noise(noise)) station->endpoint.cached_noise = noise;
            station->endpoint.radio_up = true;
            if (kpi_IOCreateThread(worker, station)) return true;
        }
    }
    dispose(station);
    return false;
}

} // namespace pectin::wifi::native

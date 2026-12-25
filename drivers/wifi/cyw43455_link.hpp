#pragma once

#include "cyw43455_firmware.hpp"
#include "cyw43455_scan.hpp"
#include "cyw43455_station.hpp"
#include "sdio_bcm2712_dat1.hpp"

namespace pectin::wifi {

class ControlLink {
public:
    explicit ControlLink(Backplane &bus) noexcept : bus_(bus) {}
    ~ControlLink();
    ControlLink(const ControlLink &) = delete;
    ControlLink &operator=(const ControlLink &) = delete;

    bool ready(uint32_t core) noexcept;
    enum class Station : uint8_t { Idle, Joining, Associated, Connected, Roaming, Failed };
    enum class Tx : uint8_t { Sent, Blocked, Failed };
    using ReceiveData = void (*)(void *, ByteView);
    using ExternalAuth = void (*)(void *, unsigned, ByteView);
    using RoamStarted = void (*)(void *);
    // Called on the radio worker. ScanBss views borrow the receive buffer until callback return.
    using ScanReport = void (*)(void *, const ScanBss &);
    // Lower ranks win. UINT32_MAX excludes the BSS.
    using CandidateRank = uint32_t (*)(void *, const ScanBss &) noexcept;
    struct ScanCompletion {
        bool received;
        uint32_t firmware_status;
    };
    ByteView read_chanspecs(uint8_t *data, uint32_t capacity) noexcept;
    bool read_channel_info(uint16_t chanspec, uint32_t &info) noexcept;
    bool prepare_station(ReceiveData receive, ExternalAuth auth, RoamStarted roam, void *context) noexcept;
    bool join_personal(ByteView ssid, ByteView rsn, const uint8_t *wanted_bssid, StationBss &bss, bool sae,
                       CandidateRank rank = nullptr, void *rank_context = nullptr) noexcept;
    bool join_native(ByteView ssid, ByteView rsn, const uint8_t *wanted_bssid, StationBss &bss, bool sae,
                     bool open, const uint8_t *pmk, unsigned pmk_len, bool pmk_passphrase,
                     CandidateRank rank = nullptr, void *rank_context = nullptr,
                     ScanReport on_selected = nullptr, void *selected_context = nullptr) noexcept;
    bool set_cur_etheraddr(const uint8_t mac[6]) noexcept;
    bool set_pmk(const uint8_t *pmk, unsigned len, bool passphrase) noexcept;
    bool send_sae(ByteView frame, const StationBss &bss) noexcept;
    bool finish_sae(const uint8_t *pmkid) noexcept;
    unsigned association_rsn(uint8_t *out, uint8_t *rsnxe, unsigned &rsnxe_bytes) noexcept;
    bool set_ccmp_key(bool pairwise, unsigned index, const uint8_t *key, const uint8_t *rsc) noexcept;
    bool clear_keys() noexcept;
    bool authorize() noexcept;
    bool confirm_wpa2_roam(StationBss &bss, uint8_t *request_rsn, unsigned &request_bytes) noexcept;
    const uint8_t *eapol_peer() const noexcept { return station_ == Station::Roaming ? roam_peer_ : bssid_; }
    const uint8_t *bssid() const noexcept { return bssid_; }
    unsigned association_generation() const noexcept { return association_generation_; }
    bool fw_supplicant() const noexcept { return fw_supplicant_; }
    ByteView last_assoc_rsn() const noexcept { return {assoc_rsn_, assoc_rsn_len_}; }
    uint32_t last_join_fail_step() const noexcept { return last_join_fail_step_; }
    uint16_t last_disconnect_reason() const noexcept { return last_disconnect_reason_; }
    bool last_disconnect_deauth() const noexcept { return last_disconnect_deauth_; }
    bool read_rssi(int16_t &dbm) noexcept;
    // The firmware still holds the association, so it received a beacon within its beacon timeout.
    bool confirms_peer() noexcept;
    bool read_noise(int16_t &dbm) noexcept;
    bool read_rate(uint32_t &mbps) noexcept;
    bool read_nrate(uint32_t &word) noexcept;
    bool read_chanspec(uint16_t &chanspec) noexcept;
    bool set_country(const char country[3]) noexcept;
    bool set_radio_power(bool on) noexcept;
    void log_current_peer() noexcept;
    bool disconnect() noexcept;
    bool service() noexcept;
    Tx send_data(ByteView packet) noexcept;
    Station station() const noexcept { return station_; }
    bool iovar(uint32_t command, const char *name, uint8_t *data, uint32_t bytes, bool allow_short = false) noexcept {
        return exchange(command, command == kSetIovar, name, data, bytes, allow_short);
    }
    bool passive_scan(sdio::Dat1Interrupt *dat1, ScanReport report = nullptr, void *context = nullptr,
                      ScanCompletion *completion = nullptr) noexcept {
        return scan(dat1, report, context, completion, nullptr);
    }
    bool scan(sdio::Dat1Interrupt *dat1, ScanReport report, void *context, ScanCompletion *completion,
              const EscanTarget *target) noexcept;

private:
    bool poll(uint32_t &signals, uint32_t &mailbox) noexcept;
    bool receive(SdpcmHeader &header) noexcept;
    bool exchange(uint32_t command, bool set, const char *name, uint8_t *data,
                  uint32_t bytes, bool allow_short, ByteView selector = {}, uint32_t *read_bytes = nullptr) noexcept;
    bool receive_glom(ByteView descriptor) noexcept;
    void update_credits(const SdpcmHeader &header) noexcept;
    void dispatch(ByteView body, unsigned channel) noexcept;
    void receive_event(ByteView body) noexcept;
    Backplane &bus_;
    bool enable_sae_events() noexcept;
    void log_sae_configuration() noexcept;
    bool station_iovar(const char *name, uint32_t value) noexcept;
    bool read_bssid(uint8_t *current) noexcept;
    void station_event(const FirmwareEvent &event) noexcept;
    uint32_t core_ = 0;
    ReceiveData input_ = nullptr;
    ExternalAuth external_auth_ = nullptr;
    RoamStarted roam_started_ = nullptr;
    void *input_context_ = nullptr;
    Station station_ = Station::Idle;
    uint8_t bssid_[6]{};
    uint8_t roam_peer_[6]{};
    unsigned association_generation_ = 0;
    bool sae_ = false, sae_started_ = false;
    bool open_ = false, fw_supplicant_ = false;
    uint8_t assoc_rsn_[kRsnIeMax]{};
    size_t assoc_rsn_len_ = 0;
    uint32_t last_join_fail_step_ = 0;
    uint16_t last_disconnect_reason_ = 0;
    bool last_disconnect_deauth_ = true;
    unsigned sae_event_logs_ = 0;
    uint8_t station_ssid_[32];
    unsigned station_ssid_bytes_ = 0;
    uint32_t mgmt_id_ = 0;
    bool pairwise_key_ = false;
    bool nrate_refused_ = false;
    uint8_t group_keys_ = 0;
    ScanReport scan_report_ = nullptr;
    void *scan_context_ = nullptr;
    uint16_t scan_id_ = 0x1233;
    bool global_flow_ = false;
    uint8_t priority_flow_ = 0;
    uint8_t *control_tx_ = nullptr;
    uint8_t *rx_ = nullptr;
    uint8_t *glom_rx_ = nullptr;
    uint32_t firmware_status_ = 0;
    uint8_t sequence_ = 0;
    uint8_t credit_ = 4;
    uint16_t request_ = 0;
    bool drain_ = false;
    bool scan_pending_ = false;
    uint32_t scan_status_ = 0;
    unsigned scan_reports_ = 0;
    unsigned scan_invalid_ = 0;
    int16_t strongest_rssi_ = -128;
    uint16_t strongest_chanspec_ = 0;

};

} // namespace pectin::wifi

#pragma once

#include "cyw43455_link.hpp"
#include "wifi_native_channels.hpp"
#include "wifi_native_wcl_join.hpp"
#include "wifi_native_wcl_kernel.hpp"
#include "wifi_native_wcl_scan.hpp"

struct IOSkywalkPacket;
struct IOSkywalkPacketBufferPool;
struct IOSkywalkRxCompletionQueue;
struct IOSkywalkTxCompletionQueue;

namespace pectin::wifi::native {

struct PendingCipherKey {
    uint32_t cipher_type;
    uint32_t key_len;
    uint16_t key_flags;
    uint16_t key_index;
    uint8_t key_data[64];
    uint8_t key_ea[6];
};

struct StationEndpoint {
    static constexpr unsigned kKeyRingSize = 8;
    static constexpr unsigned kTxRingSize = 128;

    ControlLink *radio;
    IOLock *lock;
    uint8_t address[6];
    uint8_t radio_address[6];
    uint8_t pending_address[6];
    bool mac_pending;
    bool accepting;
    bool radio_up;
    bool power_pending;
    bool power_target;
    bool country_pending;
    char pending_country[3];
    bool scan_pending;
    bool scan_running;
    bool join_pending;
    bool leave_pending;
    bool join_abort_pending;
    bool link_up_done;
    bool associated;
    bool connected;
    bool connect_complete_sent;
    FirmwareScanChannels channels;
    StationBss active_bss;
    uint8_t active_beacon[kWclBeaconBytesMax];
    size_t active_beacon_len;
    uint8_t active_rsn[64];
    size_t active_rsn_len;
    int16_t cached_rssi;
    int16_t cached_noise;
    uint32_t cached_rate_mbps;
    uint32_t cached_nrate;
    uint64_t tx_packets;
    uint64_t rx_packets;
    uint8_t scan_request[kWclScanRequestBytes];
    uint8_t scan_event[kWclBeaconBytesMax];
    uint8_t join_request[kWclAssociateBytes];
    PendingCipherKey key_ring[kKeyRingSize];
    unsigned key_head;
    unsigned key_tail;
    uint8_t cached_pmk[64];
    unsigned cached_pmk_len;
    bool cached_pmk_passphrase;
    WclKernelTarget wcl;
    IOSkywalkPacketBufferPool *pool;
    IOSkywalkRxCompletionQueue *rx;
    IOSkywalkTxCompletionQueue *tx;
    IOSkywalkPacket *tx_ring[kTxRingSize];
    unsigned tx_head;
    unsigned tx_tail;
    void (*wake_worker)(void *) noexcept;
    void *wake_context;

    void wake() const noexcept {
        if (wake_worker) wake_worker(wake_context);
    }
};

bool start_mac80211_service(StationEndpoint &station) noexcept;
bool publish_mac80211_availability(bool available) noexcept;
void service_mac80211_scan(StationEndpoint &station, sdio::Dat1Interrupt *dat1 = nullptr) noexcept;
void stop_mac80211_requests(StationEndpoint &station) noexcept;
bool start_native_station(bool is_d0, const MmioRegion &firmware, const FirmwareDescriptor &descriptor,
                          bool (*identify)(sdio::Bcm2712Host &, Backplane &, WlanCores &, bool) noexcept) noexcept;

} // namespace pectin::wifi::native

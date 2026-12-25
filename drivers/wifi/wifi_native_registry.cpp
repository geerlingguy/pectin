#include "wifi_native_registry.hpp"

#include "wifi_native_boot_slots.hpp"
#include "wifi_native_skywalk.hpp"
#include "wifi_io80211_26b131.hpp"

struct IOSkywalkPacket;
struct IOSkywalkPacketQueue;
struct IOSkywalkTxCompletionQueue;
struct IOSkywalkTxSubmissionQueue;
struct CoreCapturePipe;
struct CoreCaptureStream;
struct CCFaultReporter;
struct IO80211FaultReporter;
struct IO80211ControllerMonitor;
struct IONetworkMedium;

namespace pectin::wifi::native {
namespace {

struct alignas(8) CapturePipeOptions { uint8_t bytes[0x350]; };
struct alignas(8) CaptureStreamOptions { uint8_t bytes[0x358]; };
struct alignas(8) SkywalkRegistration { uint8_t bytes[0x130]; };

struct PoolOptions {
    uint32_t packets, buffers, buffer_size, buffers_per_packet, segment_size, flags;
    const void *dma_spec;
};
static_assert(sizeof(PoolOptions) == 0x20 && offsetof(PoolOptions, dma_spec) == 0x18);

using CompletionAction = unsigned (*)(OSObject *, IOSkywalkPacketQueue *, IOSkywalkPacket **, unsigned, void *);
using SubmissionAction = unsigned (*)(OSObject *, IOSkywalkTxSubmissionQueue *,
                                       IOSkywalkPacket *const *, unsigned, void *);
using GateAction = IOReturn (*)(OSObject *, void *, void *, void *, void *);

extern "C" {
uint32_t kpi_OSMetaClass_getClassSize(const OSMetaClass *);
extern const OSMetaClass native_Controller_meta;
extern const OSMetaClass native_Station_meta;
extern const uint64_t native_Controller_vtable[];
extern const uint64_t native_Station_vtable[];
IOService *native_Controller_alloc(size_t);
IOService *native_Station_alloc(size_t);
void native_Controller_ctor(IOService *, const OSMetaClass *);
void native_Station_ctor(IOService *, const OSMetaClass *);
bool native_Controller_init(IOService *, OSDictionary *);
bool native_Controller_start(IOService *, IOService *);
void native_Controller_stop(IOService *, IOService *);
bool native_Controller_publishMedium(IOService *, const OSDictionary *);
bool native_Controller_setSelectedMedium(IOService *, const IONetworkMedium *);
IONetworkMedium *native_NetworkMedium_create(uint32_t, uint64_t, uint32_t, uint32_t, const char *);
bool native_NetworkMedium_add(OSDictionary *, const IONetworkMedium *);
void native_Controller_postMessageSync(IOService *, IOService *, uint32_t, void *, size_t, bool);
IO80211ControllerMonitor *native_Controller_getMonitor(IOService *);
bool native_Monitor_getDriverAvailable(IO80211ControllerMonitor *);
IO80211CommandGate *native_Controller_getCommandGate(const IOService *);
IOReturn native_CommandGate_runAction(IO80211CommandGate *, GateAction, void *, void *, void *, void *);
bool native_Controller_attachStation(IOService *, OSObject *, IOService *);
void native_Controller_detachStation(IOService *, OSObject *, bool);
bool native_Station_init(IOService *);
bool native_Station_initWithAddress(IOService *, IOService *, uint8_t *);
bool native_Station_start(IOService *, IOService *);
void native_Station_stop(IOService *, IOService *);
void native_Station_setRole(IOService *, unsigned);
IOReturn native_Station_register(IOService *, SkywalkRegistration *, IOSkywalkPacketQueue **,
                                 unsigned, IOSkywalkPacketBufferPool *, IOSkywalkPacketBufferPool *);
void *native_IOWorkLoop_workLoop();
void *native_IOWorkQueue_workQueue();
void native_IOService_detach(IOService *, IOService *);
CoreCapturePipe *native_CCPipe_withOwner(IOService *, const char *, const char *, const CapturePipeOptions *);
bool native_CCLogPipe_start(CoreCapturePipe *, IOService *);
bool native_CCDataPipe_start(CoreCapturePipe *, IOService *);
CoreCaptureStream *native_CCLogStream_create(CoreCapturePipe *, const char *, const CaptureStreamOptions *);
CoreCaptureStream *native_CCDataStream_create(CoreCapturePipe *, const char *, const CaptureStreamOptions *);
CCFaultReporter *native_CCFaultReporter_create(CoreCaptureStream *, void *);
IO80211FaultReporter *native_IO80211FaultReporter_create(CCFaultReporter *);
bool native_Ethernet_initRegistration(IOService *, SkywalkRegistration *, unsigned, size_t);
IOReturn native_Network_deferBSDAttach(IOService *, bool);
IOSkywalkPacketBufferPool *native_NetworkPool_create(const char *, OSObject *, unsigned, const PoolOptions *);
IOSkywalkRxCompletionQueue *native_RxCompletion_create(IOSkywalkPacketBufferPool *, unsigned, unsigned,
                                                       OSObject *, CompletionAction, void *, unsigned);
IOSkywalkTxCompletionQueue *native_TxCompletion_create(IOSkywalkPacketBufferPool *, unsigned, unsigned,
                                                       OSObject *, CompletionAction, void *, unsigned);
IOSkywalkTxSubmissionQueue *native_TxSubmission_create(IOSkywalkPacketBufferPool *, unsigned, unsigned,
                                                       OSObject *, SubmissionAction, void *, unsigned);
}

constexpr char kFamily[] = "com.apple.iokit.IO80211Family";
constexpr char kControllerClass[] = "PectinCYW43455Controller";
constexpr char kInterfaceClass[] = "PectinCYW43455Infrastructure";
constexpr unsigned kControllerSize = 0x128, kStationSize = 0x130;
constexpr unsigned kInfrastructureRole = 1;
constexpr uint32_t kWifiAutoMedia = 0x80; // IFM_IEEE80211 | IFM_AUTO
constexpr uint32_t kWifiInactiveMedia = 0x82; // IFM_IEEE80211 | IFM_NONE
constexpr uint32_t kMediaCount = 2;
constexpr uint32_t kWifiIfnetSubFamily = 3; // IFNET_SUBFAMILY_WIFI
constexpr size_t kRegistrationSubFamily = 0x0c;
constexpr size_t kRegistrationMediaCount = 0x14;
constexpr size_t kRegistrationActiveMedia = 0x24;
constexpr size_t kRegistrationCurrentMedia = 0x28;
constexpr unsigned kQueueCapacity = 128;
constexpr uint32_t kAppleUnsupported = 0xe082280f;
constexpr unsigned kQueueCount = 4;

struct Registry {
    CustomMetaClass controller_meta, station_meta;
    IOService *controller, *station, *provider;
    StationEndpoint *endpoint;
    void *base_loop, *wifi_queue;
    IO80211CommandGate *station_gate;
    CoreCapturePipe *log_pipe, *fault_pipe;
    CoreCaptureStream *logger, *fault_stream;
    IO80211FaultReporter *faults;
    IOSkywalkTxCompletionQueue *tx;
    IOSkywalkTxSubmissionQueue *submission[kQueueCount];
    bool controller_started, controller_attached, station_started, station_attached, controller_linked;
    bool log_started, logger_started, data_started, stream_started, queues_enabled;
};

Registry registry{};

template <typename T> void release(T *&object) noexcept {
    if (!object) return;
    kpi_OSObject_release(reinterpret_cast<OSObject *>(object));
    object = nullptr;
}

OSObject *no_factory(const OSMetaClass *) noexcept { return nullptr; }
const OSMetaClass *controller_meta(const void *) noexcept { return registry.controller_meta.as_meta(); }
const OSMetaClass *station_meta(const void *) noexcept { return registry.station_meta.as_meta(); }
void *controller_work_loop(const void *) noexcept {
    return registry.controller_started ? registry.wifi_queue : registry.base_loop;
}
bool work_queue_ready(void *) noexcept { return registry.wifi_queue != nullptr; }
void *work_queue(const void *) noexcept { return registry.wifi_queue; }
CoreCaptureStream *logger(const void *) noexcept { return registry.logger; }
IO80211FaultReporter *fault_reporter(const void *) noexcept { return registry.faults; }
IOReturn unsupported_request(void *, void *) noexcept { return static_cast<IOReturn>(kAppleUnsupported); }
IOReturn unsupported_controller_request(void *, void *, void *) noexcept { return kIOReturnUnsupported; }
IOReturn unsupported_card_command(void *, void *, unsigned long, void *, bool) noexcept {
    return kIOReturnUnsupported;
}
IOSkywalkPacketBufferPool *packet_pool(const void *) noexcept { return registry.endpoint->pool; }
IOSkywalkRxCompletionQueue *rx_completion(const void *) noexcept { return registry.endpoint->rx; }
IOSkywalkTxCompletionQueue *tx_completion(const void *) noexcept { return registry.tx; }
uint32_t tx_queue_count(const void *) noexcept { return kQueueCount; }
IOSkywalkTxSubmissionQueue *tx_submission(const void *, unsigned category) noexcept {
    return category < kQueueCount ? registry.submission[category] : nullptr;
}

unsigned submit_tx_packets(OSObject *, IOSkywalkTxSubmissionQueue *, IOSkywalkPacket *const *packets,
                           unsigned count, void *) noexcept {
    if (!registry.endpoint || !packets || !count) return 0;
    auto &station = *registry.endpoint;
    unsigned accepted = 0;
    kpi_IOLockLock(station.lock);
    if (station.accepting) {
        while (accepted < count) {
            const unsigned next = (station.tx_tail + 1u) % StationEndpoint::kTxRingSize;
            if (next == station.tx_head) break;
            station.tx_ring[station.tx_tail] = packets[accepted++];
            station.tx_tail = next;
        }
    }
    kpi_IOLockUnlock(station.lock);
    if (accepted) station.wake();
    return accepted;
}

template <typename Method> Method service_method(void *object, unsigned index) noexcept {
    return reinterpret_cast<Method>((*static_cast<const uint64_t **>(object))[index]);
}

IOReturn add_event_source(void *work_loop, void *source) noexcept {
    using AddFn = IOReturn (*)(void *, void *);
    return (work_loop && source) ? service_method<AddFn>(work_loop, 44)(work_loop, source) : kIOReturnBadArgument;
}

void remove_event_source(void *work_loop, void *source) noexcept {
    using RemoveFn = IOReturn (*)(void *, void *);
    if (work_loop && source) (void)service_method<RemoveFn>(work_loop, 45)(work_loop, source);
}

void set_queue_enabled(void *queue, bool enable) noexcept {
    using ToggleFn = void (*)(void *);
    if (queue) service_method<ToggleFn>(queue, enable ? 46u : 47u)(queue);
}

void set_link_layer_address(void *station_obj, const uint8_t mac[6]) noexcept {
    using SetLladdrFn = IOReturn (*)(void *, const uint8_t *);
    if (station_obj && mac && unicast_bssid(mac)) {
        (void)service_method<SetLladdrFn>(station_obj, 346u)(station_obj, mac);
    }
}

void toggle_all_queues(bool enable) noexcept {
    for (auto *q : registry.submission) set_queue_enabled(q, enable);
    set_queue_enabled(registry.tx, enable);
    if (registry.endpoint) set_queue_enabled(registry.endpoint->rx, enable);
    registry.queues_enabled = enable;
}

IOReturn station_enable(void *self, unsigned flags) noexcept {
    using EnableFn = IOReturn (*)(void *, unsigned);
    const auto rc = reinterpret_cast<EnableFn>(native_Station_vtable[272])(self, flags);
    if (rc == kIOReturnSuccess) {
        toggle_all_queues(true);
        if (registry.endpoint) {
            uint8_t active_mac[6];
            kpi_IOLockLock(registry.endpoint->lock);
            mem_copy(active_mac,
                     registry.endpoint->mac_pending ? registry.endpoint->pending_address
                                                    : registry.endpoint->radio_address,
                     sizeof(active_mac));
            kpi_IOLockUnlock(registry.endpoint->lock);
            set_link_layer_address(self, active_mac);
        }
    }
    return rc;
}

IOReturn station_disable(void *self, unsigned flags) noexcept {
    using DisableFn = IOReturn (*)(void *, unsigned);
    toggle_all_queues(false);
    return reinterpret_cast<DisableFn>(native_Station_vtable[273])(self, flags);
}

bool start_capture_stream(CoreCaptureStream *stream, CoreCapturePipe *pipe) noexcept {
    using Start = bool (*)(CoreCaptureStream *, CoreCapturePipe *);
    return stream && service_method<Start>(stream, 190)(stream, pipe);
}

template <typename T, typename P> void stop_capture_service(T *object, P *provider, bool started) noexcept {
    using Stop = void (*)(T *, P *);
    if (started) service_method<Stop>(object, 191)(object, provider);
}

IOReturn controller_address(const void *, uint8_t *address) noexcept {
    if (!address) return kIOReturnBadArgument;
    mem_copy(address, registry.endpoint->address, sizeof(registry.endpoint->address));
    return kIOReturnSuccess;
}

IOReturn driver_version(void *, void *, uint8_t *version) noexcept {
    if (!version) return kIOReturnBadArgument;
    constexpr char identifier[] = "Broadcom CYW43455 SDIO";
    store_le32(version, 1);
    store_le16(version + 4, sizeof(identifier) - 1);
    mem_copy(version + 6, identifier, sizeof(identifier));
    return kIOReturnSuccess;
}

IOReturn hardware_version(void *, void *, uint8_t *version) noexcept {
    if (!version) return kIOReturnBadArgument;
    constexpr char identifier[] = "Broadcom CYW43455 rev 6";
    store_le32(version, 1);
    store_le16(version + 4, sizeof(identifier) - 1);
    mem_copy(version + 6, identifier, sizeof(identifier));
    return kIOReturnSuccess;
}

IOReturn card_capabilities(void *, void *, uint8_t *data) noexcept {
    return write_card_capabilities(data, kCardCapabilityBytes) ? kIOReturnSuccess : kIOReturnBadArgument;
}

IOReturn supported_channels(void *, uint8_t *data) noexcept {
    if (!data) return kIOReturnBadArgument;
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    IOReturn rc = kIOReturnNotReady;
    unsigned count = 0;
    if (station.channels.count) {
        if (!channel_country_matches(station.channels, data)) {
            rc = kIOReturnUnsupported;
        } else {
            count = write_supported_channels(station.channels, data);
            rc = kIOReturnSuccess;
        }
    }
    kpi_IOLockUnlock(station.lock);
    if (rc == kIOReturnSuccess) klog("[pectin:wifi] native supported channels count=%u\n", count);
    return rc;
}

IOReturn regulatory_country(void *, void *, uint8_t *data) noexcept {
    if (!data) return kIOReturnBadArgument;
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    char country[3];
    mem_copy(country, station.channels.country, sizeof(country));
    kpi_IOLockUnlock(station.lock);
    if (!country[0]) return kIOReturnNotReady;
    store_le32(data, 1);
    mem_copy(data + 4, country, sizeof(country));
    return kIOReturnSuccess;
}

IOReturn set_regulatory_country(void *, void *, const uint8_t *data) noexcept {
    if (!data) return kIOReturnBadArgument;
    auto up = [](uint8_t c) noexcept -> char {
        if (c >= 'a' && c <= 'z') c = static_cast<uint8_t>(c - 'a' + 'A');
        return (c >= 'A' && c <= 'Z') ? static_cast<char>(c) : '\0';
    };
    const char c0 = up(data[4]);
    const char c1 = up(data[5]);
    if (!c0 || !c1) return kIOReturnBadArgument;
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    IOReturn rc = kIOReturnNotReady;
    if (station.accepting) {
        if (station.channels.country[0] != c0 || station.channels.country[1] != c1) {
            station.pending_country[0] = c0;
            station.pending_country[1] = c1;
            station.pending_country[2] = '\0';
            station.country_pending = true;
        }
        rc = kIOReturnSuccess;
    }
    kpi_IOLockUnlock(station.lock);
    if (rc == kIOReturnSuccess) station.wake();
    return rc;
}

IOReturn radio_power(void *, void *, uint8_t *power) noexcept {
    if (!power) return kIOReturnBadArgument;
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    const bool running = station.radio_up;
    kpi_IOLockUnlock(station.lock);
    store_le32(power, 1);
    store_le32(power + 4, 1);
    store_le32(power + 8, running ? 1 : 0);
    return kIOReturnSuccess;
}

IOReturn power_requested(void *, void *, const uint8_t *power) noexcept {
    if (!power || load_le32(power + 4) != 1 || load_le32(power + 8) > 1) return kIOReturnBadArgument;
    const bool enable = load_le32(power + 8) != 0;
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    const bool was_up = station.radio_up;
    station.radio_up = enable;
    if (enable != was_up) {
        station.power_target = enable;
        station.power_pending = true;
    }
    if (!enable) {
        station.leave_pending = true;
        station.join_pending = false;
        station.scan_pending = false;
    }
    kpi_IOLockUnlock(station.lock);
    station.wake();
    klog("[pectin:wifi] native setPOWER requested=%u was_up=%u\n", enable, was_up);
    return kIOReturnSuccess;
}

int command_prohibited(const void *, int) noexcept {
    // Match stock AppleBCMWLANCore::isCommandProhibited: allow all standard and WCL
    // commands while the station is accepting (unimplemented slots return kAppleUnsupported),
    // and return ESHUTDOWN (58) once torn down.
    auto *station = registry.endpoint;
    return (station && station->accepting) ? 0 : 58;
}

IOReturn station_set_mac_address(void *self, const uint8_t *mlo_addrs) noexcept {
    if (!mlo_addrs || !unicast_bssid(mlo_addrs)) return kIOReturnBadArgument;
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    mem_copy(station.pending_address, mlo_addrs, sizeof(station.pending_address));
    station.mac_pending = true;
    kpi_IOLockUnlock(station.lock);
    station.wake();
    if (registry.queues_enabled) set_link_layer_address(self, mlo_addrs);
    klog("[pectin:wifi] native setMacAddress mac=%012llx\n",
         static_cast<unsigned long long>(mac_number(mlo_addrs)));
    return kIOReturnSuccess;
}

IOReturn station_hw_addr(void *, uint8_t *data) noexcept {
    if (!data) return kIOReturnBadArgument;
    store_le32(data, 1);
    mem_copy(data + 4, registry.endpoint->address, sizeof(registry.endpoint->address));
    return kIOReturnSuccess;
}

IOReturn station_bss_info(void *, uint8_t *data) noexcept {
    if (!data) return kIOReturnBadArgument;
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    const bool active = station.associated || station.connected;
    const size_t len = station.active_beacon_len;
    const int16_t rssi = station.cached_rssi;
    const int16_t noise = station.cached_noise;
    IOReturn result = static_cast<IOReturn>(0xe0822403u);
    if (active && len >= kWclBeaconHeaderBytes && len <= kWclBeaconBytesMax) {
        mem_zero(data, kWclBeaconBytesMax);
        mem_copy(data, station.active_beacon, len);
        if (rssi < 0 && rssi >= -127)
            store_le32(data + 0x30, static_cast<uint32_t>(static_cast<int32_t>(rssi)));
        if (noise < 0 && noise >= -127) {
            store_le16(data + 0x34, static_cast<uint16_t>(noise));
            if (rssi < 0 && rssi >= -127)
                store_le16(data + 0x36, static_cast<uint16_t>(rssi > noise ? rssi - noise : 0));
        }
        result = kIOReturnSuccess;
    }
    kpi_IOLockUnlock(station.lock);
    return result;
}

IOReturn station_traffic_counters(void *, uint8_t *data) noexcept {
    if (!data) return kIOReturnBadArgument;
    auto store_u64 = [](uint8_t *p, uint64_t v) noexcept {
        store_le32(p, static_cast<uint32_t>(v));
        store_le32(p + 4, static_cast<uint32_t>(v >> 32));
    };
    const auto &station = *registry.endpoint;
    mem_zero(data, 56);
    store_u64(data + 16, station.tx_packets);
    store_u64(data + 24, station.rx_packets);
    store_u64(data + 48, now_usec() * 1000ULL);
    return kIOReturnSuccess;
}

IOReturn station_extended_bss_info(void *, uint8_t *data) noexcept {
    if (!data) return kIOReturnBadArgument;
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    const bool active = station.associated || station.connected;
    const bool is_5g = (station.active_bss.chanspec & 0xc000u) == 0xc000u;
    const size_t rsn_len = station.active_rsn_len;
    IOReturn result = static_cast<IOReturn>(0xe0822403u);
    if (active) {
        mem_zero(data, 548);
        // +0..+187: apple80211_rate_set_data (version=1, num_rates=8, rates[8])
        static constexpr uint32_t kOfdmRates[8]{6, 9, 12, 18, 24, 36, 48, 54};
        store_le32(data + 0, 1);
        store_le16(data + 4, 8);
        for (unsigned i = 0; i < 8u; ++i) {
            store_le32(data + 8 + i * 12u, 1);
            store_le32(data + 12 + i * 12u, kOfdmRates[i]);
        }
        // +188..+203: HT MCS (1x1 MCS 0..7)
        store_le32(data + 188, 1);
        data[192] = 0xffu;
        // +204..+211: VHT MCS (1x1 MCS 0..9 on 5 GHz)
        if (is_5g) {
            store_le32(data + 204, 1);
            store_le16(data + 208, 0x0002u);
        }
        // +288..+544: Associated WPA/RSN IE (257 bytes max)
        if (rsn_len && rsn_len <= sizeof(station.active_rsn))
            mem_copy(data + 288, station.active_rsn, rsn_len);
        result = kIOReturnSuccess;
    }
    kpi_IOLockUnlock(station.lock);
    return result;
}

IOReturn station_get_powersave(void *, uint8_t *data) noexcept {
    if (!data) return kIOReturnBadArgument;
    store_le32(data + 0, 1);
    store_le32(data + 4, 0);
    return kIOReturnSuccess;
}

IOReturn noop_success(void *, const void *) noexcept {
    return kIOReturnSuccess;
}

IOReturn station_op_mode(void *, uint8_t *data) noexcept {
    if (!data) return kIOReturnBadArgument;
    store_le32(data, 1); // version = 1
    store_le32(data + 4, 1); // APPLE80211_M_STA
    return kIOReturnSuccess;
}

IOReturn station_channel(void *, uint8_t *data) noexcept {
    if (!data) return kIOReturnBadArgument;
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    const bool active = station.associated || station.connected;
    const uint16_t chanspec = station.active_bss.chanspec;
    kpi_IOLockUnlock(station.lock);
    if (!active || !chanspec) return kIOReturnNotReady;
    const unsigned ch = wcl_primary_channel(chanspec);
    const bool is_5g = (chanspec & 0xc000u) == 0xc000u;
    const unsigned bw = (chanspec >> 11) & 7u;
    uint32_t flags = is_5g ? 0x10u : 0x08u; // 5GHz : 2GHz
    if (bw == 4) flags |= 0x400u;           // 80MHz
    else if (bw == 3) flags |= 0x04u;       // 40MHz
    else flags |= 0x02u;                    // 20MHz
    return write_channel_data(data, kChannelDataBytes, ch, flags) ? kIOReturnSuccess : kIOReturnNotReady;
}

IOReturn station_rate(void *, uint8_t *data) noexcept {
    if (!data) return kIOReturnBadArgument;
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    const bool active = station.associated || station.connected;
    const uint32_t mbps = station.cached_rate_mbps;
    kpi_IOLockUnlock(station.lock);
    if (!active) return kIOReturnNotReady;
    return write_rate_data(data, kRateDataBytes, mbps ? mbps : 72u) ? kIOReturnSuccess : kIOReturnBadArgument;
}

bool current_rate(RateDetails &rate) noexcept {
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    const uint32_t word = station.connected ? station.cached_nrate : 0;
    kpi_IOLockUnlock(station.lock);
    rate = decode_nrate(word);
    return word != 0;
}

IOReturn station_mcs(void *, uint8_t (&data)[8]) noexcept {
    RateDetails rate{};
    if (!current_rate(rate)) return kIOReturnNotReady;
    write_mcs_data(data, rate);
    return kIOReturnSuccess;
}

IOReturn station_vht_mcs(void *, uint8_t (&data)[20]) noexcept {
    RateDetails rate{};
    if (!current_rate(rate)) return kIOReturnNotReady;
    write_vht_mcs_data(data, rate);
    return kIOReturnSuccess;
}

IOReturn station_guard_interval(void *, uint8_t *data) noexcept {
    RateDetails rate{};
    if (!current_rate(rate)) return kIOReturnNotReady;
    store_le32(data + 4, rate.guard_ns);
    return kIOReturnSuccess;
}

IOReturn station_streams(void *, uint8_t *data) noexcept {
    RateDetails rate{};
    if (!current_rate(rate)) return kIOReturnNotReady;
    store_le32(data + 4, rate.streams);
    return kIOReturnSuccess;
}

IOReturn queue_scan(void *, void *data) noexcept {
    if (!data) return kIOReturnBadArgument;
    auto &station = *registry.endpoint;
    WclScanRequest request{};
    if (!read_wcl_scan_request({static_cast<const uint8_t *>(data), kWclScanRequestBytes}, request))
        return kIOReturnBadArgument;
    if (request.scan_type != 1 && request.scan_type != 2 && request.scan_type != 3) {
        klog("[pectin:wifi] native WCL scan unsupported type=%u private=%u\n",
             request.scan_type, request.private_address);
        return kIOReturnUnsupported;
    }

    kpi_IOLockLock(station.lock);
    IOReturn result = kIOReturnNotReady;
    if (station.accepting && station.radio_up) {
        result = kIOReturnBusy;
        if (!station.scan_pending && !station.scan_running) {
            mem_copy(station.scan_request, data, kWclScanRequestBytes);
            station.scan_pending = true;
            result = kIOReturnSuccess;
        }
    }
    kpi_IOLockUnlock(station.lock);
    if (result == kIOReturnSuccess) station.wake();
    return result;
}

IOReturn queue_scan_abort(void *, void *) noexcept {
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    station.scan_pending = false;
    kpi_IOLockUnlock(station.lock);
    return kIOReturnSuccess;
}

IOReturn set_cipher_key(void *, const uint8_t *data) noexcept {
    if (!data) return kIOReturnBadArgument;
    const uint32_t key_len = load_le32(data + 4);
    const uint32_t cipher_type = load_le32(data + 8);
    const uint16_t key_flags = load_le16(data + 12);
    const uint16_t key_index = load_le16(data + 14);
    if (key_len > sizeof(PendingCipherKey::key_data)) return kIOReturnBadArgument;
    klog("[pectin:wifi] native setCIPHER_KEY cipher=%u len=%u idx=%u flags=0x%x ea=%012llx\n",
         cipher_type, key_len, key_index, key_flags,
         static_cast<unsigned long long>(mac_number(data + 92)));
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    IOReturn result = kIOReturnNotReady;
    if (station.accepting) {
        const unsigned next = (station.key_tail + 1u) % StationEndpoint::kKeyRingSize;
        if (next != station.key_head) {
            auto &slot = station.key_ring[station.key_tail];
            slot.cipher_type = cipher_type;
            slot.key_len = key_len;
            slot.key_flags = key_flags;
            slot.key_index = key_index;
            mem_zero(slot.key_data, sizeof(slot.key_data));
            if (key_len) mem_copy(slot.key_data, data + 16, key_len);
            mem_copy(slot.key_ea, data + 92, 6);
            station.key_tail = next;
            result = kIOReturnSuccess;
        } else {
            result = kIOReturnBusy;
        }
    }
    kpi_IOLockUnlock(station.lock);
    if (result == kIOReturnSuccess) station.wake();
    return result;
}

IOReturn queue_associate(void *, const void *data) noexcept {
    if (!data) return kIOReturnBadArgument;
    const auto *bytes = static_cast<const uint8_t *>(data);
    WclJoinRequest request{};
    const auto parsed = read_wcl_join_request({bytes, kWclAssociateBytes}, request);
    const uint32_t auth_val = load_le32(bytes + 0x14);
    const uint32_t emb_len = load_le32(bytes + 0x44);
    const uint32_t emb_cipher = load_le32(bytes + 0x48);
    klog("[pectin:wifi] native WCL_ASSOCIATE parsed=%u auth=0x%x ssid_len=%u cands=%u ie_len=%u key_len=%u key_ciph=%u\n",
         static_cast<unsigned>(parsed), auth_val, load_le32(bytes + 0x1c),
         load_le32(bytes + 0x214), load_le16(bytes + 0xd4), emb_len, emb_cipher);
    if (parsed == JoinRequestResult::Invalid) return kIOReturnBadArgument;
    if (parsed == JoinRequestResult::UnsupportedAuthentication) return kIOReturnUnsupported;
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    IOReturn result = kIOReturnNotReady;
    if (station.accepting && station.radio_up) {
        mem_copy(station.join_request, bytes, kWclAssociateBytes);
        if ((emb_cipher == 6u || emb_cipher == 9u) && emb_len > 0u && emb_len <= sizeof(station.cached_pmk)) {
            erase_secret(station.cached_pmk, sizeof(station.cached_pmk));
            mem_copy(station.cached_pmk, bytes + 0x50, emb_len);
            station.cached_pmk_len = emb_len;
            station.cached_pmk_passphrase = (emb_cipher == 9u);
        }
        station.join_pending = true;
        station.leave_pending = false;
        station.join_abort_pending = false;
        result = kIOReturnSuccess;
    }
    kpi_IOLockUnlock(station.lock);
    if (result == kIOReturnSuccess) station.wake();
    return result;
}

IOReturn queue_leave_network(void *, const void *) noexcept {
    klog("[pectin:wifi] native WCL_LEAVE_NETWORK requested\n");
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    station.leave_pending = true;
    station.join_pending = false;
    kpi_IOLockUnlock(station.lock);
    station.wake();
    return kIOReturnSuccess;
}

IOReturn queue_join_abort(void *, const void *) noexcept {
    klog("[pectin:wifi] native WCL_JOIN_ABORT requested\n");
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    station.join_abort_pending = true;
    station.join_pending = false;
    kpi_IOLockUnlock(station.lock);
    station.wake();
    return kIOReturnSuccess;
}

IOReturn station_link_up_done(void *, void *) noexcept {
    klog("[pectin:wifi] native WCL_LINK_UP_DONE\n");
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    station.link_up_done = true;
    kpi_IOLockUnlock(station.lock);
    return kIOReturnSuccess;
}

IOReturn read_station_rssi(void *, uint8_t *data) noexcept {
    if (!data) return kIOReturnBadArgument;
    auto &station = *registry.endpoint;
    kpi_IOLockLock(station.lock);
    const bool active = station.associated || station.connected;
    const int16_t rssi = station.cached_rssi;
    kpi_IOLockUnlock(station.lock);
    if (!active || rssi >= 0 || rssi < -127) return kIOReturnNotReady;
    return write_rssi(data, kRssiBytes, rssi) ? kIOReturnSuccess : kIOReturnNotReady;
}

[[gnu::cold, clang::minsize]] bool construct_classes() noexcept {
    if (kpi_OSMetaClass_getClassSize(&native_Controller_meta) != kControllerSize ||
        kpi_OSMetaClass_getClassSize(&native_Station_meta) != kStationSize) return false;
    auto *controller_table = clone_vtable(native_Controller_vtable, abi::kControllerSlots);
    auto *station_table = clone_vtable(native_Station_vtable, abi::kStationSlots);
    if (!controller_table || !station_table) return false;

    void *module = kpi_OSMetaClass_preModLoad(kFamily);
    if (!module) return false;
    const bool registered = registry.controller_meta.init(kControllerClass, &native_Controller_meta,
                                                          kControllerSize, no_factory) &&
                            registry.station_meta.init(kInterfaceClass, &native_Station_meta,
                                                       kStationSize, no_factory);
    if (kpi_OSMetaClass_postModLoad(module) || !registered) return false;

    set_vslot(controller_table, abi::kControllerGetMeta, controller_meta);
    set_vslot(controller_table, abi::kControllerWorkLoop, controller_work_loop);
    set_vslot(controller_table, abi::kControllerMac, controller_address);
    set_vslot(controller_table, abi::kControllerProhibit, command_prohibited);
    set_vslot(controller_table, abi::kControllerCreateWorkQueue, work_queue_ready);
    set_vslot(controller_table, abi::kControllerWorkQueue, work_queue);
    set_vslot(controller_table, abi::kControllerCardSpecific, unsupported_card_command);
    set_vslot(controller_table, abi::kControllerDriverVersion, driver_version);
    set_vslot(controller_table, abi::kControllerHardwareVersion, hardware_version);
    set_vslot(controller_table, abi::kControllerGetPower, radio_power);
    set_vslot(controller_table, abi::kControllerSetPower, power_requested);
    set_vslot(controller_table, abi::kControllerCapabilities, card_capabilities);
    set_vslot(controller_table, abi::kControllerGetCountry, regulatory_country);
    set_vslot(controller_table, abi::kControllerSetCountry, set_regulatory_country);
    set_vslot(controller_table, abi::kControllerDebugInfo, unsupported_controller_request);
    set_vslot(controller_table, abi::kControllerLogger, logger);
    set_vslot(controller_table, abi::kControllerFaultReporter, fault_reporter);

    for (unsigned slot = 483; slot < abi::kStationSlots; ++slot) set_vslot(station_table, slot, unsupported_request);
    set_vslot(station_table, abi::kStationGetMeta, station_meta);
    set_vslot(station_table, abi::kStationWorkLoop, work_queue);
    set_vslot(station_table, 272u, station_enable);
    set_vslot(station_table, 273u, station_disable);
    set_vslot(station_table, abi::kStationProhibit, command_prohibited);
    set_vslot(station_table, abi::kStationLogger, logger);
    set_vslot(station_table, abi::kStationRxCompletion, rx_completion);
    set_vslot(station_table, abi::kStationTxCompletion, tx_completion);
    set_vslot(station_table, abi::kStationTxSubmission, tx_submission);
    set_vslot(station_table, abi::kStationTxPool, packet_pool);
    set_vslot(station_table, abi::kStationRxPool, packet_pool);
    set_vslot(station_table, abi::kStationTxQueueCount, tx_queue_count);
    set_vslot(station_table, abi::kStationSetMacAddress, station_set_mac_address);
    set_vslot(station_table, abi::kStationChannel, station_channel);
    set_vslot(station_table, 485u, station_get_powersave);
    set_vslot(station_table, abi::kStationRate, station_rate);
    set_vslot(station_table, abi::kStationGuardInterval, station_guard_interval);
    set_vslot(station_table, abi::kStationMcs, station_mcs);
    set_vslot(station_table, abi::kStationVhtMcs, station_vht_mcs);
    set_vslot(station_table, abi::kStationStreams, station_streams);
    set_vslot(station_table, abi::kStationOpMode, station_op_mode);
    set_vslot(station_table, abi::kStationRSSI, read_station_rssi);
    set_vslot(station_table, abi::kStationSupportedChannels, supported_channels);
    set_vslot(station_table, abi::kStationHwAddr, station_hw_addr);
    set_vslot(station_table, abi::kStationBssInfo, station_bss_info);
    set_vslot(station_table, abi::kStationTrafficCounters, station_traffic_counters);
    set_vslot(station_table, 544u, station_extended_bss_info);
    set_vslot(station_table, abi::kStationSetKey, set_cipher_key);
    constexpr unsigned kNoopSetSlots[]{564u, 574u, abi::kStationBssBlacklist, 601u, 610u, 611u, 616u, 638u, 646u};
    for (const unsigned slot : kNoopSetSlots) set_vslot(station_table, slot, noop_success);
    set_vslot(station_table, abi::kStationLeaveNetwork, queue_leave_network);
    set_vslot(station_table, abi::kStationScanAbort, queue_scan_abort);
    set_vslot(station_table, abi::kStationJoinAbort, queue_join_abort);
    set_vslot(station_table, abi::kStationScan, queue_scan);
    set_vslot(station_table, abi::kStationAssociate, queue_associate);
    set_vslot(station_table, abi::kStationLinkUpDone, station_link_up_done);

    registry.controller = native_Controller_alloc(kControllerSize);
    if (!registry.controller) return false;
    native_Controller_ctor(registry.controller, registry.controller_meta.as_meta());
    install_vptr(registry.controller, controller_table);
    kpi_OSMetaClass_instanceConstructed(registry.controller_meta.as_meta());
    registry.station = native_Station_alloc(kStationSize);
    if (!registry.station) return false;
    native_Station_ctor(registry.station, registry.station_meta.as_meta());
    install_vptr(registry.station, station_table);
    kpi_OSMetaClass_instanceConstructed(registry.station_meta.as_meta());
    return true;
}

[[gnu::cold, clang::minsize]] bool create_capture() noexcept {
    CapturePipeOptions pipe;
    mem_zero(&pipe, sizeof(pipe));
    store_le32(pipe.bytes + 0x10, 64 * 1024);
    store_le32(pipe.bytes + 0x20, 1000);
    store_le32(pipe.bytes + 0x224, 2 * 1024 * 1024);
    store_le32(pipe.bytes + 0x228, 2);
    CaptureStreamOptions stream;
    mem_zero(&stream, sizeof(stream));
    store_le32(stream.bytes + 0x08, UINT32_MAX);
    store_le32(stream.bytes + 0x0c, UINT32_MAX);
    store_le16(stream.bytes + 0x150, 150);
    registry.log_pipe = native_CCPipe_withOwner(registry.controller, "CYW43455", kFamily, &pipe);
    if (!registry.log_pipe) return false;
    registry.log_started = native_CCLogPipe_start(registry.log_pipe, registry.controller);
    if (!registry.log_started) return false;
    registry.logger = native_CCLogStream_create(registry.log_pipe, "Driver", &stream);
    registry.logger_started = start_capture_stream(registry.logger, registry.log_pipe);
    if (!registry.logger_started) return false;
    store_le32(pipe.bytes, 1); // CCPipe::withOwnerNameCapacity selects CCDataPipe.
    store_le32(stream.bytes, 1);
    registry.fault_pipe = native_CCPipe_withOwner(registry.controller, "CYW43455Faults", kFamily, &pipe);
    if (!registry.fault_pipe) return false;
    registry.data_started = native_CCDataPipe_start(registry.fault_pipe, registry.controller);
    if (!registry.data_started) return false;
    registry.fault_stream = native_CCDataStream_create(registry.fault_pipe, "Faults", &stream);
    registry.stream_started = start_capture_stream(registry.fault_stream, registry.fault_pipe);
    if (!registry.stream_started) return false;
    auto *capture_faults = native_CCFaultReporter_create(registry.fault_stream, registry.base_loop);
    if (!capture_faults) return false;
    // The Wi-Fi reporter retains CoreCapture and supplies the PeerManager callback slots.
    registry.faults = native_IO80211FaultReporter_create(capture_faults);
    release(capture_faults);
    if (!registry.faults) return false;
    klog("[pectin:wifi] native IO80211 fault reporter ready\n");
    return true;
}

IOReturn publish_availability_gated(OSObject *, void *argument, void *, void *, void *) noexcept {
    auto *monitor = native_Controller_getMonitor(registry.controller);
    if (!monitor) return kIOReturnNotReady;
    const bool available = *static_cast<const bool *>(argument);
    uint8_t event[kDriverAvailabilityBytes];
    constexpr uint32_t kRadioPoweredOn = 0xe0821803; // Reason used by stock powerOn().
    const auto reason = available ? kRadioPoweredOn : static_cast<uint32_t>(kIOReturnOffline);
    write_driver_availability(event, available, reason);
    native_Controller_postMessageSync(registry.controller, registry.station,
                                      kMessageDriverAvailable, event, sizeof(event), true);
    return native_Monitor_getDriverAvailable(monitor) == available ? kIOReturnSuccess : kIOReturnError;
}

[[gnu::cold, clang::minsize]] bool register_skywalk(StationEndpoint &station) noexcept {
    auto *owner = reinterpret_cast<OSObject *>(registry.station);
    const PoolOptions options{512, 512, 2048, 1, 16384, 0, nullptr};
    station.pool = native_NetworkPool_create("CYW43455", owner, 1, &options);
    klog("[pectin:wifi] native Skywalk packet pool created=%u\n", station.pool != nullptr);
    if (!station.pool) return false;
    station.rx = native_RxCompletion_create(station.pool, kQueueCapacity, 0, owner, nullptr, nullptr, 0);
    klog("[pectin:wifi] native Skywalk RX completion queue created=%u\n", station.rx != nullptr);
    if (!station.rx) return false;
    registry.tx = native_TxCompletion_create(station.pool, kQueueCapacity, 0, owner, nullptr, nullptr, 0);
    station.tx = registry.tx;
    klog("[pectin:wifi] native Skywalk TX completion queue created=%u\n", registry.tx != nullptr);
    if (!registry.tx) return false;
    IOSkywalkPacketQueue *queues[kQueueCount + 2]{};
    for (unsigned category = 0; category < kQueueCount; ++category) {
        registry.submission[category] = native_TxSubmission_create(station.pool, kQueueCapacity, category,
                                                                   owner, submit_tx_packets, nullptr, 0);
        klog("[pectin:wifi] native Skywalk TX submission queue category=%u created=%u\n", category,
             registry.submission[category] != nullptr);
        if (!registry.submission[category]) return false;
        queues[category] = reinterpret_cast<IOSkywalkPacketQueue *>(registry.submission[category]);
    }
    queues[kQueueCount] = reinterpret_cast<IOSkywalkPacketQueue *>(registry.tx);
    queues[kQueueCount + 1] = reinterpret_cast<IOSkywalkPacketQueue *>(station.rx);
    for (unsigned idx = 0; idx < kQueueCount + 2; ++idx) {
        if (add_event_source(registry.wifi_queue, queues[idx]) != kIOReturnSuccess) return false;
    }
    SkywalkRegistration info;
    const bool initialized = native_Ethernet_initRegistration(registry.station, &info, 1, sizeof(info));
    klog("[pectin:wifi] native Skywalk initRegistrationInfo ok=%u\n", initialized);
    if (!initialized) return false;
    // The stock infrastructure registration uses Ethernet framing and a Wi-Fi subfamily.
    store_le32(info.bytes + kRegistrationSubFamily, kWifiIfnetSubFamily);
    store_le32(info.bytes + kRegistrationMediaCount, kMediaCount);
    store_le32(info.bytes + kRegistrationActiveMedia, kWifiInactiveMedia);
    store_le32(info.bytes + kRegistrationCurrentMedia, kWifiAutoMedia);
    mem_copy(info.bytes + 0x108, station.address, sizeof(station.address));
    const auto deferred = native_Network_deferBSDAttach(registry.station, true);
    klog("[pectin:wifi] native Skywalk deferBSDAttach(1) rc=0x%x\n", static_cast<uint32_t>(deferred));
    if (deferred != kIOReturnSuccess) return false;
    const auto registered = native_Station_register(registry.station, &info, queues, kQueueCount + 2,
                                                     station.pool, station.pool);
    klog("[pectin:wifi] native Skywalk registerInfraEthernetInterface rc=0x%x\n",
         static_cast<uint32_t>(registered));
    if (registered != kIOReturnSuccess) return false;
    klog("[pectin:wifi] native Skywalk Wi-Fi ifnet subfamily=%u\n", kWifiIfnetSubFamily);
    station.wcl = {reinterpret_cast<IO80211Controller *>(registry.controller),
                   reinterpret_cast<IO80211SkywalkInterface *>(registry.station), registry.station_gate};
    kpi_IOLockLock(station.lock);
    station.accepting = true;
    kpi_IOLockUnlock(station.lock);
    if (!publish_mac80211_availability(true)) return false;

    const auto resumed = native_Network_deferBSDAttach(registry.station, false);
    klog("[pectin:wifi] native Skywalk deferBSDAttach(0) rc=0x%x\n", static_cast<uint32_t>(resumed));
    if (resumed == kIOReturnSuccess) return true;
    (void)publish_mac80211_availability(false);
    return false;
}

[[gnu::cold, clang::minsize]] bool publish_wifi_media() noexcept {
    auto *media = kpi_OSDictionary_withCapacity(kMediaCount);
    if (!media) return false;
    auto *inactive = native_NetworkMedium_create(kWifiInactiveMedia, 0, 0, 0, nullptr);
    auto *automatic = native_NetworkMedium_create(kWifiAutoMedia, 0, 0, 0, nullptr);
    const bool published = inactive && automatic && native_NetworkMedium_add(media, inactive) &&
        native_NetworkMedium_add(media, automatic) && native_Controller_publishMedium(registry.controller, media) &&
        native_Controller_setSelectedMedium(registry.controller, automatic);
    release(automatic);
    release(inactive);
    release(media);
    return published;
}

IOReturn stop_station_gated(OSObject *, void *, void *, void *, void *) noexcept {
    if (registry.controller_linked) {
        native_Controller_detachStation(registry.controller, reinterpret_cast<OSObject *>(registry.station), false);
        registry.controller_linked = false;
    }
    native_Station_stop(registry.station, registry.controller);
    registry.station_started = false;
    return kIOReturnSuccess;
}

[[gnu::cold, clang::minsize]] void rollback() noexcept {
    if (registry.station_started) {
        // IO80211Glue sleeps on this gate while its serial work queue drains.
        const auto result = native_CommandGate_runAction(registry.station_gate, stop_station_gated,
                                                         nullptr, nullptr, nullptr, nullptr);
        klog("[pectin:wifi] native station rollback gate rc=0x%x\n", static_cast<uint32_t>(result));
    }
    if (registry.station_attached) native_IOService_detach(registry.station, registry.controller);
    for (auto *&queue : registry.submission) {
        set_queue_enabled(queue, false);
        remove_event_source(registry.wifi_queue, queue);
        release(queue);
    }
    set_queue_enabled(registry.tx, false);
    remove_event_source(registry.wifi_queue, registry.tx);
    release(registry.tx);
    set_queue_enabled(registry.endpoint->rx, false);
    remove_event_source(registry.wifi_queue, registry.endpoint->rx);
    release(registry.endpoint->rx);
    release(registry.endpoint->pool);
    release(registry.station);
    if (registry.controller_started) native_Controller_stop(registry.controller, registry.provider);
    if (registry.controller_attached) native_IOService_detach(registry.controller, registry.provider);
    release(registry.faults);
    stop_capture_service(registry.fault_stream, registry.fault_pipe, registry.stream_started);
    stop_capture_service(registry.logger, registry.log_pipe, registry.logger_started);
    release(registry.fault_stream);
    release(registry.logger);
    stop_capture_service(registry.fault_pipe, registry.controller, registry.data_started);
    stop_capture_service(registry.log_pipe, registry.controller, registry.log_started);
    release(registry.fault_pipe);
    release(registry.log_pipe);
    release(registry.controller);
    release(registry.wifi_queue);
    release(registry.base_loop);
    registry.station_gate = nullptr;
    registry.endpoint = nullptr;
}

[[gnu::cold, clang::minsize]] bool start(StationEndpoint &station) noexcept {
    const int family = kpi_OSKextLoadKextWithIdentifier(kFamily);
    if (family) {
        klog("[pectin:wifi] native IO80211Family load rc=0x%x\n", family);
        return false;
    }
    if (!construct_classes()) return false;
    klog("[pectin:wifi] native controller and infrastructure metaclasses constructed\n");
    registry.base_loop = native_IOWorkLoop_workLoop();
    registry.wifi_queue = native_IOWorkQueue_workQueue();
    registry.provider = kpi_IOService_getResourceService();
    if (!registry.base_loop || !registry.wifi_queue || !registry.provider ||
        !native_Controller_init(registry.controller, nullptr)) return false;
    registry.controller_attached = kpi_IOService_attach(registry.controller, registry.provider);
    if (!registry.controller_attached || !create_capture()) return false;
    klog("[pectin:wifi] native CoreCapture and work queue ready\n");
    registry.controller_started = native_Controller_start(registry.controller, registry.provider);
    if (!registry.controller_started) return false;
    klog("[pectin:wifi] native IO80211Controller started\n");
    const bool published_media = publish_wifi_media();
    klog("[pectin:wifi] native IEEE80211 media published=%u\n", published_media);
    if (!published_media) return false;
    registry.station_gate = native_Controller_getCommandGate(registry.controller);
    if (!registry.station_gate) {
        klog("[pectin:wifi] native controller command gate unavailable\n");
        return false;
    }
    if (!native_Station_init(registry.station) ||
        !native_Station_initWithAddress(registry.station, registry.controller, station.address)) return false;
    native_Station_setRole(registry.station, kInfrastructureRole);
    registry.station_attached = kpi_IOService_attach(registry.station, registry.controller);
    if (!registry.station_attached) return false;
    registry.station_started = native_Station_start(registry.station, registry.controller);
    if (!registry.station_started) return false;
    klog("[pectin:wifi] native infrastructure station started\n");
    registry.controller_linked = native_Controller_attachStation(registry.controller,
        reinterpret_cast<OSObject *>(registry.station), registry.controller);
    klog("[pectin:wifi] native attachInterface ok=%u\n", registry.controller_linked);
    if (!registry.controller_linked || !register_skywalk(station)) return false;
    klog("[pectin:wifi] native Skywalk infrastructure registered\n");
    kpi_IOService_registerService(registry.station, 0);
    kpi_IOService_registerService(registry.controller, 0);
    klog("[pectin:wifi] native scan station published (pi5_wifi_native=1)\n");
    return true;
}

} // namespace

bool publish_mac80211_availability(bool available) noexcept {
    const auto result = native_CommandGate_runAction(registry.station_gate, publish_availability_gated,
                                                     &available, nullptr, nullptr, nullptr);
    klog("[pectin:wifi] native driver availability requested=%u rc=0x%x\n",
         available, static_cast<uint32_t>(result));
    return result == kIOReturnSuccess;
}

bool start_mac80211_service(StationEndpoint &station) noexcept {
    registry.endpoint = &station;
    if (start(station)) return true;
    rollback();
    klog("[pectin:wifi] native IOKit startup failed before publication\n");
    return false;
}

} // namespace pectin::wifi::native

/* UVC 1.1 camera bridge for macOS 27.2.1 (vma2).
 *
 * Subclasses stock AppleUSBHostController (0x600 B, 385 slots) and
 * AppleUSBHostPort (0x3f8 B, 343 slots) with dynamically resolved KPIs
 * and vtable slots verified against the 26B131 profile by bindings.py.
 *
 * Matching chain on stock macOS 27.2.1:
 *   PectinUVCProvider (IOService)
 *     -> PectinUVCController (: AppleUSBHostController)
 *       -> PectinUVCPort (: AppleUSBHostPort, 1 per detected CAM0/CAM1)
 *         -> IOUSBHostDevice (stock, bDeviceClass=0xEF/0x02/0x01, USB 2.0 HS)
 *           -> AppleUSBHostCompositeDevice (stock IAD personality)
 *             -> IOUSBHostInterface #0 (0x0E/0x01 VideoControl)
 *             -> IOUSBHostInterface #1 (0x0E/0x02 VideoStreaming, Bulk IN 0x81)
 *               -> AppleUSBHostInterfaceUserClient (stock)
 *                 -> UVCAssistant / CoreMediaIO / AVFoundation
 */

#include "cam_uvc_bridge.hpp"

#include "cam_rp1_csi.hpp"
#include "cam_uvc_proto.hpp"
#include "platform.hpp"
#include "uart_log.hpp"
#include "vma2_kpi.hpp"

namespace pectin::cam::uvc {

namespace {

/* Opaque IOUSBHostFamily types */
struct AppleUSBHostController;
struct AppleUSBHostPort;
struct IOUSBHostDevice;
struct IOUSBHostInterface;
struct IOUSBHostPipe;
struct IOUSBHostStream;
struct AppleUSBHostRequest;
struct IOFilterInterruptEventSource;
struct IOInterruptEventSource;

/* Exact CreatePipeArgs layout verified from AppleUSBHostController::createPipe (+0x558) */
struct CreatePipeArgs {
    const void *endpoint_desc;
    const void *config_desc;
    IOUSBHostDevice *device;
    IOUSBHostInterface *interface;
};

/* Exact IOPMPowerState layout on macOS 27.2.1 ARM64 (96 B = 0x60, verified from
 * AppleUSBHostController::_sDefaultPowerStates in vma2_arm64.img). */
struct IOPMPowerState {
    uint64_t version;
    uint64_t capabilityFlags;
    uint64_t outputPowerCharacter;
    uint64_t inputPowerRequirement;
    uint64_t staticPower;
    uint64_t stateOrder;
    uint64_t powerToAttain;
    uint64_t timeToAttain;
    uint64_t settleUpTime;
    uint64_t timeToLower;
    uint64_t settleDownTime;
    uint64_t powerDomainBudget;
};
static_assert(sizeof(IOPMPowerState) == 0x60u);

/* Dynamic IOUSBHostFamily KPIs resolved by bindings.py */
extern "C" {
extern const uint64_t kpi_vtable_AppleUSBHostController[];
extern const uint64_t kpi_vtable_AppleUSBHostPort[];
extern const OSMetaClass kpi_gMetaClass_AppleUSBHostPort;
extern const OSMetaClass kpi_gMetaClass_IOUSBHostPipe;
uint32_t kpi_OSMetaClass_getClassSize(const OSMetaClass *);
uint64_t kpi_mach_absolute_time();

void kpi_IOService_PMinit(IOService *);
void kpi_IOService_joinPMtree(IOService *parent, IOService *child);
IOService *kpi_IOService_getPMRootDomain();
IOReturn kpi_IOService_registerPowerDriver(IOService *self, IOService *controllingDriver,
                                           IOPMPowerState *powerStates, unsigned long numberOfStates);
void kpi_IOService_makeUsable(IOService *);
IOReturn kpi_IOService_changePowerStateTo(IOService *, unsigned long ordinal);

void kpi_AppleUSBHostController_ctor(AppleUSBHostController *, const OSMetaClass *);
void kpi_AppleUSBHostController_dtor(AppleUSBHostController *);
bool kpi_AppleUSBHostController_init(AppleUSBHostController *, OSDictionary *);
bool kpi_AppleUSBHostController_attach(AppleUSBHostController *, IOService *);
bool kpi_AppleUSBHostController_start(AppleUSBHostController *, IOService *);
void kpi_AppleUSBHostController_registerService(AppleUSBHostController *, IOOptionBits);
void kpi_AppleUSBHostController_free(AppleUSBHostController *);

void kpi_AppleUSBHostPort_ctor(AppleUSBHostPort *, const OSMetaClass *);
void kpi_AppleUSBHostPort_dtor(AppleUSBHostPort *);
bool kpi_AppleUSBHostPort_init(AppleUSBHostPort *, OSDictionary *);
bool kpi_AppleUSBHostPort_start(AppleUSBHostPort *, IOService *);
void kpi_AppleUSBHostPort_registerService(AppleUSBHostPort *, IOOptionBits);
void kpi_AppleUSBHostPort_free(AppleUSBHostPort *);
void kpi_AppleUSBHostPort_signalInterrupt(AppleUSBHostPort *, uint32_t);
void kpi_AppleUSBHostPort_setDeferredInterrupt(AppleUSBHostPort *, bool);
IOReturn kpi_AppleUSBHostPort_setPowerFloor(AppleUSBHostPort *, unsigned long);
IOReturn kpi_AppleUSBHostPort_reset(AppleUSBHostPort *, uint32_t reason);
void kpi_AppleUSBHostPort_interruptOccurred(AppleUSBHostPort *, IOInterruptEventSource *, int);
IOReturn kpi_AppleUSBHostPort_acquireAddressLock(AppleUSBHostPort *);
void kpi_AppleUSBHostPort_releaseAddressLock(AppleUSBHostPort *);
IOUSBHostDevice *kpi_AppleUSBHostPort_createDevice(AppleUSBHostPort *, uint32_t options);
uint32_t kpi_AppleUSBHostPort_getPortType(AppleUSBHostPort *);
IOReturn kpi_AppleUSBRequestCompleter_completeRequestChain(AppleUSBHostRequest *);

IOUSBHostDevice *kpi_IOUSBHostDevice_withController(AppleUSBHostController *, uint8_t speed, uint16_t addr);
uint16_t kpi_IOUSBHostDevice_getAddress(const IOUSBHostDevice *);
uint8_t kpi_IOUSBHostDevice_getSpeed(const IOUSBHostDevice *);

IOUSBHostPipe *kpi_IOUSBHostPipe_withDescriptorsAndOwners(
    const void *ep_desc, const void *cfg_desc, AppleUSBHostController *ctrl,
    IOUSBHostDevice *dev, IOUSBHostInterface *iface, uint8_t speed, uint16_t addr);
const uint8_t *kpi_IOUSBHostPipe_getEndpointDescriptor(IOUSBHostPipe *, uint32_t options);
}

/* Verified macOS 27.2.1 (26B131) base class sizes (also checked at runtime via getClassSize) */
inline constexpr uint32_t kProviderSize    = 0x90u;
inline constexpr uint32_t kControllerSize  = 0x600u;
inline constexpr uint32_t kPortBaseSize    = 0x3f8u;
inline constexpr uint32_t kPortExtraSize   = 0x28u;
inline constexpr uint32_t kPortTotalSize   = kPortBaseSize + kPortExtraSize; /* 0x420 */
inline constexpr uint32_t kDeviceBaseSize  = 0x150u;
inline constexpr uint32_t kPipeBaseSize    = 0xb8u;

/* Verified IOUSBHostFamily constants (from AppleUSBVHCIPort & AppleUSBUserHCIPort) */
inline constexpr uint32_t kUsbSpeedHigh         = 2u;      /* tInternalUSBHostConnectionSpeed */
inline constexpr uint32_t kPortStatusConnected  = 0x1000u; /* BIT(12) */
inline constexpr uint32_t kPortStatusEnabled    = 0x0800u; /* BIT(11) */
inline constexpr uint32_t kPortStatusHighSpeed  = 0x0300u; /* speed field = 3 -> High-Speed */
inline constexpr IOReturn kIOReturnAborted      = static_cast<IOReturn>(0xe00002d6U);
inline constexpr IOReturn kIOUSBPipeStalled     = static_cast<IOReturn>(0xe000404fU);

inline constexpr uint32_t kMaxBulkQueue         = 16u;
inline constexpr uint32_t kChunkScratchBytes    = 65536u;
inline constexpr uint32_t kYuy2FrameMaxBytes    = 1280u * 720u * 2u; /* 1,843,200 B */

struct UvcPortTail {
    uint32_t slot_index;    /* 0..kNumCamPorts-1 inside BridgeState::slots */
    uint32_t cam_port;      /* 0=CAM0, 1=CAM1 */
    uint32_t usb_port_num;  /* 1-based USB root port number */
    uint32_t powered;
    uint32_t connected;
    uint32_t connect_sent;
};
static_assert(sizeof(UvcPortTail) <= kPortExtraSize);

inline UvcPortTail *port_tail(AppleUSBHostPort *port) noexcept {
    return reinterpret_cast<UvcPortTail *>(reinterpret_cast<uint8_t *>(port) + kPortBaseSize);
}

/* Type-safe virtual call on stock AppleUSBHostRequest using bindings slot indices */
template <typename Ret, typename... Args>
inline Ret vcall_obj(const void *obj, uint32_t slot, Args... args) noexcept {
    const uint64_t *vptr = *reinterpret_cast<const uint64_t *const *>(obj);
    using Fn = Ret (*)(const void *, Args...);
    auto fn = reinterpret_cast<Fn>(vptr[slot]);
    return fn(obj, args...);
}

inline IOMemoryDescriptor *req_get_buffer(const AppleUSBHostRequest *r) noexcept {
    return vcall_obj<IOMemoryDescriptor *>(r, kpi::kSlotUsbReqGetBuffer);
}
inline uint32_t req_get_io_length(const AppleUSBHostRequest *r) noexcept {
    return vcall_obj<uint32_t>(r, kpi::kSlotUsbReqGetIOLength);
}
inline const UsbSetupPacket *req_get_setup(const AppleUSBHostRequest *r) noexcept {
    return vcall_obj<const UsbSetupPacket *>(r, kpi::kSlotUsbReqGetRequest);
}
inline IOUSBHostDevice *req_get_device(const AppleUSBHostRequest *r) noexcept {
    return vcall_obj<IOUSBHostDevice *>(r, kpi::kSlotUsbReqGetDevice);
}
inline IOUSBHostPipe *req_get_pipe(const AppleUSBHostRequest *r) noexcept {
    return vcall_obj<IOUSBHostPipe *>(r, kpi::kSlotUsbReqGetPipe);
}
inline void req_set_status(AppleUSBHostRequest *r, IOReturn st) noexcept {
    vcall_obj<void>(r, kpi::kSlotUsbReqSetStatus, st);
}
inline void req_set_bytes_transferred(AppleUSBHostRequest *r, uint32_t n) noexcept {
    vcall_obj<void>(r, kpi::kSlotUsbReqSetBytesTransferred, n);
}
inline void req_set_timestamp(AppleUSBHostRequest *r, uint64_t ts) noexcept {
    vcall_obj<void>(r, kpi::kSlotUsbReqSetTimeStamp, ts);
}
/* Verified from AppleUSBVHCITransferQueue::completeRequest & AppleUSBIORequest::complete:
 * AppleUSBIORequest::complete() asserts it is invoked inside AppleUSBHostRequestCompleter's
 * workloop lock. Controllers MUST complete requests via completeRequestChain(req) ->
 * req->getRequestCompleter()->enqueueRequest(req), NEVER by calling req->complete() directly! */
inline void req_complete(AppleUSBHostRequest *r) noexcept {
    (void)kpi_AppleUSBRequestCompleter_completeRequestChain(r);
}

/* Per-camera virtual UVC device slot */
struct UvcCamSlot {
    bool active;
    uint32_t cam_port;       /* 0 = CAM0, 1 = CAM1 */
    uint32_t usb_port_num;   /* 1-based USB root hub port */
    uint16_t usb_addr;       /* 1 or 2 */
    bool csi_capture_ready;  /* true for IMX219 (full mode init); false -> color bars */
    IOLock *lock;
    AppleUSBHostPort *usb_port;
    IOUSBHostDevice *usb_dev;
    IOUSBHostPipe *bulk_pipe;

    UvcDeviceState uvc;
    UvcPayloadFramer framer;
    AeAwbController ae_awb;

    /* Streaming buffers (allocated lazily on first VS_COMMIT / Bulk IN) */
    uint8_t *yuy2_buf;
    uint32_t yuy2_cap;
    uint8_t *chunk_buf;
    uint32_t chunk_cap;
    uint32_t active_w;
    uint32_t active_h;
    uint32_t active_frame_bytes;
    bool active_half_res;
    bool csi_streaming;
    bool pump_running;
    bool pump_stop;
    uint64_t last_csi_seq;
    uint64_t last_frame_us;
    uint32_t fallback_frame_num;
    uint32_t ep0_log_count;
    bool logged_first_cfg;
    bool logged_first_bulk;

    /* Async Bulk IN request ring (protected by lock) */
    AppleUSBHostRequest *bulk_q[kMaxBulkQueue];
    uint32_t q_head;
    uint32_t q_tail;
    uint32_t q_count;
};

struct BridgeState {
    CustomMetaClass prov_meta;
    CustomMetaClass hc_meta;
    CustomMetaClass port_meta;
    uint64_t *prov_vtable;
    uint64_t *hc_vtable;
    uint64_t *port_vtable;
    IOService *provider;
    AppleUSBHostController *controller;
    uint32_t slot_count;
    uint32_t creating_slot_index;
    bool registered;
    UvcCamSlot slots[kNumCamPorts];
};

BridgeState *g_uvc = nullptr;

OSObject *no_factory(const OSMetaClass *) noexcept { return nullptr; }
const OSMetaClass *prov_get_meta(IOService *) noexcept { return g_uvc ? g_uvc->prov_meta.as_meta() : nullptr; }
const OSMetaClass *hc_get_meta(AppleUSBHostController *) noexcept { return g_uvc ? g_uvc->hc_meta.as_meta() : nullptr; }
const OSMetaClass *port_get_meta(AppleUSBHostPort *) noexcept { return g_uvc ? g_uvc->port_meta.as_meta() : nullptr; }

void prov_destroy(IOService *self) noexcept {
    kpi_IOFreeData(self, kProviderSize);
}

void hc_destroy(AppleUSBHostController *self) noexcept {
    kpi_AppleUSBHostController_dtor(self);
    kpi_IOFreeData(self, kControllerSize);
}

void port_destroy(AppleUSBHostPort *self) noexcept {
    kpi_AppleUSBHostPort_dtor(self);
    kpi_IOFreeData(self, kPortTotalSize);
}

/* Current 24 MHz UVC clock & 11-bit SOF derived from XNU uptime */
inline uint32_t current_clock_24mhz() noexcept {
    return static_cast<uint32_t>(now_usec() * 24ULL);
}
inline uint64_t current_raw_microframe() noexcept {
    return now_usec() / 125ULL;
}

UvcCamSlot *find_slot_by_device(IOUSBHostDevice *dev) noexcept {
    if (!g_uvc || !dev) return nullptr;
    for (uint32_t i = 0; i < g_uvc->slot_count; ++i) {
        if (g_uvc->slots[i].usb_dev == dev) return &g_uvc->slots[i];
    }
    const uint16_t addr = kpi_IOUSBHostDevice_getAddress(dev);
    for (uint32_t i = 0; i < g_uvc->slot_count; ++i) {
        if (g_uvc->slots[i].usb_addr == addr) return &g_uvc->slots[i];
    }
    return nullptr;
}

UvcCamSlot *find_slot_by_pipe(IOUSBHostPipe *pipe) noexcept {
    if (!g_uvc || !pipe) return nullptr;
    for (uint32_t i = 0; i < g_uvc->slot_count; ++i) {
        if (g_uvc->slots[i].bulk_pipe == pipe) return &g_uvc->slots[i];
    }
    return nullptr;
}

bool ensure_slot_buffers_locked(UvcCamSlot &slot) noexcept {
    if (!slot.yuy2_buf) {
        slot.yuy2_buf = static_cast<uint8_t *>(kpi_IOMallocData(kYuy2FrameMaxBytes));
        if (!slot.yuy2_buf) return false;
        slot.yuy2_cap = kYuy2FrameMaxBytes;
        mem_zero(slot.yuy2_buf, kYuy2FrameMaxBytes);
    }
    if (!slot.chunk_buf) {
        slot.chunk_buf = static_cast<uint8_t *>(kpi_IOMallocData(kChunkScratchBytes));
        if (!slot.chunk_buf) return false;
        slot.chunk_cap = kChunkScratchBytes;
        mem_zero(slot.chunk_buf, kChunkScratchBytes);
    }
    return true;
}

void drain_bulk_queue_locked(UvcCamSlot &slot, IOReturn status) noexcept {
    while (slot.q_count > 0u) {
        AppleUSBHostRequest *req = slot.bulk_q[slot.q_head];
        slot.bulk_q[slot.q_head] = nullptr;
        slot.q_head = (slot.q_head + 1u) % kMaxBulkQueue;
        --slot.q_count;
        if (req) {
            req_set_status(req, status);
            req_set_bytes_transferred(req, 0u);
            req_set_timestamp(req, kpi_mach_absolute_time());
            req_complete(req);
        }
    }
}

void stop_slot_stream_locked(UvcCamSlot &slot) noexcept {
    if (slot.csi_streaming) {
        (void)pectin::cam::stop_capture(slot.cam_port);
        slot.csi_streaming = false;
    }
    slot.framer.reset();
    drain_bulk_queue_locked(slot, kIOReturnAborted);
}

void start_slot_stream_locked(UvcCamSlot &slot, uint8_t frame_index) noexcept {
    const UvcFrameSpec &f = UvcDeviceState::frame_for_index(frame_index);
    slot.active_w = f.width;
    slot.active_h = f.height;
    slot.active_frame_bytes = f.frame_bytes;
    slot.active_half_res = f.half_res;
    slot.framer.reset();
    slot.ae_awb.reset(1763u);
    slot.last_csi_seq = 0ULL;
    slot.last_frame_us = 0ULL;
    if (!ensure_slot_buffers_locked(slot)) {
        vlog("[pectin:uvc] CAM%u: failed to allocate YUY2/chunk streaming buffers\n", slot.cam_port);
        return;
    }
    /* IMX219 mode 1 = 1280x720@30 (1:1 for 720p, 2x2 half-res for 360p) */
    if (slot.csi_capture_ready && !slot.csi_streaming) {
        slot.csi_streaming = pectin::cam::start_capture(slot.cam_port, /*mode_idx=*/1u, false);
        vlog("[pectin:uvc] CAM%u: VS_COMMIT %ux%u@30 YUY2 -> CSI capture=%u\n",
             slot.cam_port, f.width, f.height, slot.csi_streaming ? 1u : 0u);
    } else {
        vlog("[pectin:uvc] CAM%u: VS_COMMIT %ux%u@30 YUY2 (streaming=%u ready=%u)\n",
             slot.cam_port, f.width, f.height, slot.csi_streaming ? 1u : 0u,
             slot.csi_capture_ready ? 1u : 0u);
    }
}

/* Produce one debayered YUY2 frame into slot.yuy2_buf and update AE/AWB if live */
void produce_next_yuy2_frame(UvcCamSlot &slot) noexcept {
    uint32_t w = 1280u, h = 720u;
    bool half_res = false;
    bool csi_on = false;
    uint32_t cam_port = 0u;
    uint32_t r_gain = 256u, b_gain = 256u;
    int32_t brightness = 0;
    uint64_t prev_seq = 0ULL;
    uint64_t last_us = 0ULL;
    uint8_t *yuy2 = nullptr;

    {
        platform::ScopedIoLock guard(slot.lock);
        if (!ensure_slot_buffers_locked(slot)) return;
        w = slot.active_w ? slot.active_w : 1280u;
        h = slot.active_h ? slot.active_h : 720u;
        half_res = slot.active_half_res;
        csi_on = slot.csi_streaming;
        cam_port = slot.cam_port;
        r_gain = slot.ae_awb.r_gain_x256;
        b_gain = slot.ae_awb.b_gain_x256;
        brightness = slot.uvc.brightness;
        prev_seq = slot.last_csi_seq;
        last_us = slot.last_frame_us;
        yuy2 = slot.yuy2_buf;
    }

    /* Pace to ~30 fps (33.3 ms) while polling for a fresh CSI-2 FE frame */
    const uint8_t *raw_va = nullptr;
    uint32_t raw_stride = 0u, raw_w = 0u, raw_h = 0u;
    uint64_t raw_seq = 0ULL;
    bool got_live = false;

    const uint64_t deadline_us = (last_us > 0ULL) ? (last_us + 33333ULL) : (now_usec() + 10000ULL);
    if (csi_on && pectin::cam::wait_completed_frame(cam_port, prev_seq, deadline_us,
                                                    raw_va, raw_stride, raw_w, raw_h, raw_seq)) {
        if (raw_va && raw_seq != prev_seq && raw_w >= 640u && raw_h >= 360u) got_live = true;
    } else if (!csi_on) {
        const uint64_t now = now_usec();
        if (now < deadline_us) kpi_IOSleep(static_cast<uint32_t>((deadline_us - now + 999ULL) / 1000ULL));
    }

    IspStats stats{};
    const RawFrame raw{got_live ? raw_va : nullptr, raw_stride, raw_w, raw_h};
    const bool ok_debayer = next_picture(raw, {w, h, half_res, r_gain, b_gain, brightness}, yuy2,
                                         prev_seq != 0ULL, slot.fallback_frame_num, stats);

    bool do_exp = false, do_gain = false;
    uint32_t new_exp = 0u, new_gain = 256u;
    {
        platform::ScopedIoLock guard(slot.lock);
        slot.last_frame_us = now_usec();
        if (ok_debayer) {
            slot.last_csi_seq = raw_seq;
            if (stats.samples > 0u && slot.ae_awb.update(stats, 1763u, do_exp, do_gain)) {
                new_exp = slot.ae_awb.exposure_lines;
                new_gain = slot.ae_awb.gain_x256;
            }
        }
    }

    if (do_exp)  (void)pectin::cam::set_exposure_lines(cam_port, new_exp);
    if (do_gain) (void)pectin::cam::set_analog_gain_x256(cam_port, new_gain);
}

/* Dedicated asynchronous Bulk IN frame pump thread (never blocks USB workloop!) */
void uvc_stream_pump_thread(void *arg) noexcept {
    auto *slot = reinterpret_cast<UvcCamSlot *>(arg);
    if (!slot) return;

    while (true) {
        AppleUSBHostRequest *req = nullptr;
        bool need_new_frame = false;
        {
            platform::ScopedIoLock guard(slot->lock);
            // Sleep until a Bulk IN request is queued or the controller stops.
            while (!slot->pump_stop && slot->q_count == 0u)
                kpi_IOLockSleep(slot->lock, &slot->q_count, kThreadUnint);
            if (slot->pump_stop) {
                slot->pump_running = false;
                return;
            }
            req = slot->bulk_q[slot->q_head];
            slot->bulk_q[slot->q_head] = nullptr;
            slot->q_head = (slot->q_head + 1u) % kMaxBulkQueue;
            --slot->q_count;
            need_new_frame = (slot->framer.frame_offset == 0u);
        }

        if (need_new_frame) {
            produce_next_yuy2_frame(*slot);
        }

        IOMemoryDescriptor *md = req_get_buffer(req);
        const uint32_t req_len = req_get_io_length(req);
        uint32_t total_written = 0u;

        if (md && req_len > kUvcPayloadHdrLen) {
            platform::ScopedIoLock guard(slot->lock);
            if (ensure_slot_buffers_locked(*slot)) {
                const uint32_t frame_bytes = slot->active_frame_bytes ? slot->active_frame_bytes : kYuy2FrameMaxBytes;
                const uint32_t cap = (req_len < slot->chunk_cap) ? req_len : slot->chunk_cap;
                const uint32_t clk24 = current_clock_24mhz();
                const uint16_t sof11 = static_cast<uint16_t>((current_raw_microframe() >> 3) & 0x07FFu);
                bool frame_done = false;
                total_written = slot->framer.fill_bulk_packet(
                    slot->yuy2_buf, frame_bytes, slot->chunk_buf, cap, clk24, sof11, frame_done);
                if (total_written > 0u) {
                    (void)kpi_IOMemoryDescriptor_writeBytes(md, 0ULL, slot->chunk_buf, total_written);
                    if (!slot->logged_first_bulk) {
                        slot->logged_first_bulk = true;
                        vlog("[pectin:uvc] CAM%u: first Bulk IN packet sent (%u B, csi_seq=%llu)\n",
                             slot->cam_port, total_written,
                             static_cast<unsigned long long>(slot->last_csi_seq));
                    }
                }
            }
        }

        req_set_status(req, kIOReturnSuccess);
        req_set_bytes_transferred(req, total_written);
        req_set_timestamp(req, kpi_mach_absolute_time());
        req_complete(req);
    }
}

/* =========================================================================
 * AppleUSBHostPort Pure Virtual Implementations (7 slots)
 * ========================================================================= */
IOReturn port_power_off(AppleUSBHostPort *self) noexcept {
    port_tail(self)->powered = 0u;
    return kIOReturnSuccess;
}

IOReturn port_power_on(AppleUSBHostPort *self) noexcept {
    auto *t = port_tail(self);
    t->powered = 1u;
    vlog("[pectin:uvc] CAM%u: port_power_on (port #%u, connected=%u sent=%u)\n",
         t->cam_port, t->usb_port_num, t->connected, t->connect_sent);
    if (t->connected && !t->connect_sent) {
        kpi_AppleUSBHostPort_signalInterrupt(self, 0u);
    }
    return kIOReturnSuccess;
}

/* Override AppleUSBHostPort::interruptOccurred (slot 318), mirroring AppleUSBVHCIPort:
 * base AppleUSBHostPort::interruptOccurred only handles overcurrent/disconnect/idle and
 * never initiates connect -> reset(5) -> resetAndCreateDevice -> IOUSBHostDevice! */
void port_interrupt_occurred(AppleUSBHostPort *self, IOInterruptEventSource *src, int count) noexcept {
    auto *t = port_tail(self);
    const IOReturn pf_rc = kpi_AppleUSBHostPort_setPowerFloor(self, 3u);
    if (pf_rc != kIOReturnSuccess) {
        vlog("[pectin:uvc] CAM%u: port_interrupt_occurred setPowerFloor(3)=0x%x -> defer\n",
             t->cam_port, static_cast<uint32_t>(pf_rc));
        kpi_AppleUSBHostPort_setDeferredInterrupt(self, true);
        return;
    }

    kpi_AppleUSBHostPort_interruptOccurred(self, src, count);

    if (t->connected && !t->connect_sent) {
        t->connect_sent = 1u;
        const IOReturn rc = kpi_AppleUSBHostPort_reset(self, 5u); /* kTerminateDeviceReasonConnect */
        vlog("[pectin:uvc] CAM%u: port_interrupt_occurred -> reset(5) rc=0x%x\n",
             t->cam_port, static_cast<uint32_t>(rc));
        if (rc == static_cast<IOReturn>(0xe00002e3u) || rc == kIOReturnNotReady) {
            t->connect_sent = 0u;
            kpi_AppleUSBHostPort_setDeferredInterrupt(self, true);
        }
    }

    (void)kpi_AppleUSBHostPort_setPowerFloor(self, 0u);
}

IOReturn port_suspend(AppleUSBHostPort *) noexcept { return kIOReturnSuccess; }
IOReturn port_resume(AppleUSBHostPort *) noexcept { return kIOReturnSuccess; }

/* Verified from AppleUSBVHCIPort::resetAndCreateDevice (+0x61c..+0x7a4) &
 * AppleUSBHostPort::reset_block_invoke (+0xca0..+0xfd8):
 *   - Signature is IOUSBHostDevice *resetAndCreateDevice(uint32_t resetDurationMs) (NOT IOReturn!).
 *   - Caller stores the returned IOUSBHostDevice* at [port + 744] (and returns kIOReturnNoDevice
 *     if NULL is returned!).
 *   - Acquires & releases the port address lock around AppleUSBHostPort::createDevice(0). */
IOUSBHostDevice *port_reset_and_create_device(AppleUSBHostPort *self, uint32_t reset_ms) noexcept {
    auto *t = port_tail(self);
    if (!t->connected || !g_uvc) return nullptr;
    (void)kpi_AppleUSBHostPort_acquireAddressLock(self);
    g_uvc->creating_slot_index = t->slot_index;
    IOUSBHostDevice *dev = kpi_AppleUSBHostPort_createDevice(self, 0u);
    g_uvc->creating_slot_index = 0xFFFFFFFFu;
    kpi_AppleUSBHostPort_releaseAddressLock(self);
    vlog("[pectin:uvc] CAM%u: port_reset_and_create_device (reset_ms=%u) -> dev=%p\n",
         t->cam_port, reset_ms, static_cast<void *>(dev));
    return dev;
}

IOReturn port_get_status_gated(AppleUSBHostPort *self, uint32_t &out_status) noexcept {
    auto *t = port_tail(self);
    uint32_t st = kpi_AppleUSBHostPort_getPortType(self);
    if (t->connected) {
        st |= kPortStatusConnected | kPortStatusEnabled | kPortStatusHighSpeed;
    }
    out_status = st;
    return kIOReturnSuccess;
}

uint32_t port_get_speed(AppleUSBHostPort *) noexcept {
    return kUsbSpeedHigh; /* 2 = USB 2.0 High-Speed (480 Mbps) */
}

/* =========================================================================
 * AppleUSBHostController Pure Virtual Implementations (21 slots + createPorts)
 * ========================================================================= */
IOUSBHostDevice *hc_create_device(AppleUSBHostController *self, uint32_t speed,
                                  uint32_t route_string, uint32_t options) noexcept {
    if (!g_uvc) return nullptr;
    UvcCamSlot *slot = nullptr;
    if (g_uvc->creating_slot_index < g_uvc->slot_count) {
        slot = &g_uvc->slots[g_uvc->creating_slot_index];
    } else {
        for (uint32_t i = 0; i < g_uvc->slot_count; ++i) {
            if (g_uvc->slots[i].active && !g_uvc->slots[i].usb_dev) {
                slot = &g_uvc->slots[i];
                break;
            }
        }
    }
    if (!slot) {
        vlog("[pectin:uvc] hc_create_device: no matching slot (speed=%u route=0x%x opt=0x%x)\n",
             speed, route_string, options);
        return nullptr;
    }

    IOUSBHostDevice *dev = kpi_IOUSBHostDevice_withController(
        self, static_cast<uint8_t>(speed & 0xFFu), slot->usb_addr);
    if (!dev) {
        vlog("[pectin:uvc] CAM%u: IOUSBHostDevice::withController failed\n", slot->cam_port);
        return nullptr;
    }
    {
        platform::ScopedIoLock guard(slot->lock);
        slot->usb_dev = dev;
        slot->framer.reset();
    }
    vlog("[pectin:uvc] CAM%u: created virtual USB 2.0 HS UVC device (speed=%u route=0x%x addr=%u dev=%p)\n",
         slot->cam_port, speed, route_string, slot->usb_addr, static_cast<void *>(dev));
    return dev;
}

void hc_destroy_device(AppleUSBHostController *, IOUSBHostDevice *dev) noexcept {
    UvcCamSlot *slot = find_slot_by_device(dev);
    if (!slot) return;
    platform::ScopedIoLock guard(slot->lock);
    stop_slot_stream_locked(*slot);
    slot->usb_dev = nullptr;
    slot->bulk_pipe = nullptr;
}

IOReturn hc_create_pipe_gated(AppleUSBHostController *self, CreatePipeArgs *args,
                              IOUSBHostPipe *&out_pipe) noexcept {
    out_pipe = nullptr;
    if (!args || !args->device) return kIOReturnBadArgument;
    const uint8_t speed = kpi_IOUSBHostDevice_getSpeed(args->device);
    const uint16_t addr = kpi_IOUSBHostDevice_getAddress(args->device);
    IOUSBHostPipe *pipe = kpi_IOUSBHostPipe_withDescriptorsAndOwners(
        args->endpoint_desc, args->config_desc, self, args->device, args->interface, speed, addr);
    if (!pipe) return kIOReturnNoMemory;

    if (args->endpoint_desc) {
        const auto *ep = static_cast<const uint8_t *>(args->endpoint_desc);
        const uint8_t ep_addr = ep[2];
        if (ep_addr == kUvcBulkInEpAddr) {
            if (UvcCamSlot *slot = find_slot_by_device(args->device)) {
                platform::ScopedIoLock guard(slot->lock);
                slot->bulk_pipe = pipe;
                vlog("[pectin:uvc] CAM%u: Bulk IN pipe 0x%02x created\n", slot->cam_port, ep_addr);
            }
        }
    }
    out_pipe = pipe;
    return kIOReturnSuccess;
}

IOReturn hc_io_gated(AppleUSBHostController *, AppleUSBHostRequest *req) noexcept {
    if (!req) return kIOReturnBadArgument;
    IOUSBHostDevice *dev = req_get_device(req);
    IOUSBHostPipe *pipe = req_get_pipe(req);
    UvcCamSlot *slot = find_slot_by_device(dev);
    if (!slot) slot = find_slot_by_pipe(pipe);
    if (!slot) {
        req_set_status(req, kIOReturnNotFound);
        req_set_bytes_transferred(req, 0u);
        req_complete(req);
        return kIOReturnSuccess;
    }

    uint8_t ep_addr = 0u;
    if (pipe) {
        const uint8_t *ep = kpi_IOUSBHostPipe_getEndpointDescriptor(pipe, 0u);
        if (ep) ep_addr = ep[2];
    }

    /* --- EP 0x81 Bulk IN: enqueue asynchronously for stream pump thread --- */
    if (ep_addr == kUvcBulkInEpAddr) {
        bool spawn = false;
        {
            platform::ScopedIoLock guard(slot->lock);
            if (!slot->uvc.committed) {
                start_slot_stream_locked(*slot, 1u);
                slot->uvc.committed = true;
            }
            if (slot->q_count >= kMaxBulkQueue) {
                req_set_status(req, kIOReturnBusy);
                req_set_bytes_transferred(req, 0u);
                req_complete(req);
                return kIOReturnSuccess;
            }
            slot->bulk_q[slot->q_tail] = req;
            slot->q_tail = (slot->q_tail + 1u) % kMaxBulkQueue;
            ++slot->q_count;
            kpi_IOLockWakeup(slot->lock, &slot->q_count, true);
            if (!slot->pump_running) {
                slot->pump_running = true;
                slot->pump_stop = false;
                spawn = true;
            }
        }
        if (spawn) {
            if (!kpi_IOCreateThread(uvc_stream_pump_thread, slot)) {
                platform::ScopedIoLock guard(slot->lock);
                slot->pump_running = false;
                drain_bulk_queue_locked(*slot, kIOReturnNoMemory);
            }
        }
        return kIOReturnSuccess;
    }

    /* --- EP0 Control Request --- */
    const UsbSetupPacket *setup = req_get_setup(req);
    if (!setup) {
        req_set_status(req, kIOReturnBadArgument);
        req_set_bytes_transferred(req, 0u);
        req_complete(req);
        return kIOReturnSuccess;
    }

    IOMemoryDescriptor *md = req_get_buffer(req);
    const bool is_in = (setup->bmRequestType & 0x80u) != 0u;
    uint8_t ctl_buf[256];
    const uint32_t xfer_cap = (setup->wLength < sizeof(ctl_buf)) ? setup->wLength : sizeof(ctl_buf);
    if (!is_in && md && xfer_cap > 0u) {
        (void)kpi_IOMemoryDescriptor_readBytes(md, 0ULL, ctl_buf, xfer_cap);
    }

    uint32_t out_len = 0u;
    UvcControlSideEffects fx{};
    Ep0Result res = Ep0Result::Stall;
    bool log_ep0 = false;
    {
        platform::ScopedIoLock guard(slot->lock);
        res = slot->uvc.handle_ep0(*setup, ctl_buf, sizeof(ctl_buf), out_len, fx);
        if (slot->ep0_log_count < 16u || fx.commit_changed ||
            (res == Ep0Result::Ok && !slot->logged_first_cfg && setup->bRequest == kUsbReqSetConfiguration)) {
            ++slot->ep0_log_count;
            log_ep0 = true;
            if (res == Ep0Result::Ok && setup->bRequest == kUsbReqSetConfiguration) {
                slot->logged_first_cfg = true;
            }
        }
        if (res == Ep0Result::Ok && fx.commit_changed) {
            start_slot_stream_locked(*slot, fx.committed_frame_index);
        }
        if (res == Ep0Result::Ok && fx.ae_mode_changed) {
            slot->ae_awb.ae_enabled = fx.ae_auto;
        }
    }

    /* Apply sensor I2C side effects outside lock */
    uint64_t written = 0u;
    if (res == Ep0Result::Ok) {
        if (fx.exposure_changed) {
            const uint32_t lines = uvc_exposure_100us_to_lines(fx.exposure_100us, 1763u);
            (void)pectin::cam::set_exposure_lines(slot->cam_port, lines);
        }
        if (fx.gain_changed) {
            const uint32_t g256 = (static_cast<uint32_t>(fx.gain_x100) * 256u) / 100u;
            (void)pectin::cam::set_analog_gain_x256(slot->cam_port, g256);
        }
        if (is_in && md && out_len > 0u) {
            written = kpi_IOMemoryDescriptor_writeBytes(md, 0ULL, ctl_buf, out_len);
        }
        req_set_status(req, kIOReturnSuccess);
        req_set_bytes_transferred(req, out_len);
    } else {
        req_set_status(req, kIOUSBPipeStalled);
        req_set_bytes_transferred(req, 0u);
    }
    if (log_ep0) {
        vlog("[pectin:uvc] CAM%u: EP0 bm=0x%02x req=0x%02x val=0x%04x idx=0x%04x len=%u -> %s (%u B wr=%llu)\n",
             slot->cam_port, setup->bmRequestType, setup->bRequest, setup->wValue, setup->wIndex,
             setup->wLength, (res == Ep0Result::Ok) ? "OK" : "STALL", out_len,
             static_cast<unsigned long long>(written));
    }
    req_set_timestamp(req, kpi_mach_absolute_time());
    req_complete(req);
    return kIOReturnSuccess;
}

IOReturn hc_abort_pipe_gated(AppleUSBHostController *, IOUSBHostPipe *pipe, IOReturn status,
                             IOService *) noexcept {
    if (UvcCamSlot *slot = find_slot_by_pipe(pipe)) {
        platform::ScopedIoLock guard(slot->lock);
        drain_bulk_queue_locked(*slot, (status != kIOReturnSuccess) ? status : kIOReturnAborted);
    }
    return kIOReturnSuccess;
}

IOReturn hc_clear_pipe_stall_gated(AppleUSBHostController *, IOUSBHostPipe *) noexcept {
    return kIOReturnSuccess;
}

IOReturn hc_suspend_pipes_gated(AppleUSBHostController *, IOUSBHostDevice *dev) noexcept {
    if (UvcCamSlot *slot = find_slot_by_device(dev)) {
        platform::ScopedIoLock guard(slot->lock);
        stop_slot_stream_locked(*slot);
    }
    return kIOReturnSuccess;
}

IOReturn hc_resume_pipes_gated(AppleUSBHostController *, IOUSBHostDevice *) noexcept {
    return kIOReturnSuccess;
}

IOReturn hc_adjust_pipe_gated(AppleUSBHostController *, IOUSBHostPipe *, void *) noexcept {
    return kIOReturnSuccess;
}

IOReturn hc_close_pipe_gated(AppleUSBHostController *, IOUSBHostPipe *pipe) noexcept {
    if (UvcCamSlot *slot = find_slot_by_pipe(pipe)) {
        platform::ScopedIoLock guard(slot->lock);
        stop_slot_stream_locked(*slot);
        slot->bulk_pipe = nullptr;
    }
    return kIOReturnSuccess;
}

IOReturn hc_enable_streams_gated(AppleUSBHostController *, IOUSBHostPipe *) noexcept {
    return kIOReturnUnsupported;
}
IOReturn hc_disable_streams_gated(AppleUSBHostController *, IOUSBHostPipe *) noexcept {
    return kIOReturnUnsupported;
}
IOReturn hc_create_stream_gated(AppleUSBHostController *, IOUSBHostDevice *, IOUSBHostPipe *,
                                uint32_t, IOUSBHostStream *&out_stream) noexcept {
    out_stream = nullptr;
    return kIOReturnUnsupported;
}
IOReturn hc_abort_stream_gated(AppleUSBHostController *, IOUSBHostStream *, IOReturn) noexcept {
    return kIOReturnUnsupported;
}
IOReturn hc_close_stream_gated(AppleUSBHostController *, IOUSBHostStream *) noexcept {
    return kIOReturnUnsupported;
}

void *hc_get_dma_command(AppleUSBHostController *, uint32_t, uint32_t) noexcept {
    return nullptr; /* In-memory virtual UVC copies via IOMemoryDescriptor */
}

bool hc_filter_occurred(AppleUSBHostController *, IOFilterInterruptEventSource *) noexcept {
    return false;
}
void hc_interrupt_occurred(AppleUSBHostController *, IOInterruptEventSource *, int) noexcept {}

uint64_t hc_get_raw_microframe_count(AppleUSBHostController *) noexcept {
    return current_raw_microframe();
}
uint64_t hc_make_microframe_number(AppleUSBHostController *, uint64_t, uint64_t raw_mf) noexcept {
    return raw_mf;
}
/* Verified from AppleUSBHostController::raiseOnePowerStateTo(3) (+0x4c..+0xc0):
 * returns uint64_t raw microframe in x0 and writes mach_absolute_time() into *out_timestamp. */
uint64_t hc_generate_raw_ref_microframe(AppleUSBHostController *, uint64_t *out_timestamp) noexcept {
    if (out_timestamp) *out_timestamp = kpi_mach_absolute_time();
    return current_raw_microframe();
}

/* Invoked automatically by AppleUSBHostController::setPowerStateGated on power-on! */
IOReturn hc_create_ports(AppleUSBHostController *self) noexcept {
    if (!g_uvc) return kIOReturnNotReady;
    auto *svc_self = reinterpret_cast<IOService *>(self);
    vlog("[pectin:uvc] hc_create_ports entered (slots=%u)\n", g_uvc->slot_count);

    for (uint32_t i = 0; i < g_uvc->slot_count; ++i) {
        UvcCamSlot &slot = g_uvc->slots[i];
        if (!slot.active || slot.usb_port) continue;

        auto *port = static_cast<AppleUSBHostPort *>(kpi_IOMallocData(kPortTotalSize));
        if (!port) return kIOReturnNoMemory;
        mem_zero(port, kPortTotalSize);
        kpi_AppleUSBHostPort_ctor(port, g_uvc->port_meta.as_meta());
        install_vptr(port, g_uvc->port_vtable);
        kpi_OSMetaClass_instanceConstructed(g_uvc->port_meta.as_meta());

        auto *t = port_tail(port);
        t->slot_index = i;
        t->cam_port = slot.cam_port;
        t->usb_port_num = slot.usb_port_num;
        t->powered = 1u;
        t->connected = 1u;

        /* Verified from AppleUSBHostPort::getPortNumberFromDictionary & getPortTypeFromDictionary:
         *   "usb-port-number" MUST be a 4-byte LE OSData (OSNumber fails safeMetaCast -> init=false!)
         *   "port"            is 4-byte LE OSData
         *   "UsbConnector"    is OSNumber(255) = internal built-in USB port */
        OSDictionary *props = kpi_OSDictionary_withCapacity(4u);
        if (props) {
            const uint32_t pnum = slot.usb_port_num;
            if (OSData *pdata = kpi_OSData_withBytes(&pnum, sizeof(pnum))) {
                kpi_OSDictionary_setObject(props, "usb-port-number", reinterpret_cast<const OSObject *>(pdata));
                kpi_OSDictionary_setObject(props, "port", reinterpret_cast<const OSObject *>(pdata));
                kpi_OSObject_release(reinterpret_cast<const OSObject *>(pdata));
            }
            if (OSObject *conn = kpi_OSNumber_withNumber(255u, 32u)) {
                kpi_OSDictionary_setObject(props, "UsbConnector", conn);
                kpi_OSObject_release(conn);
            }
        }

        auto *port_svc = reinterpret_cast<IOService *>(port);
        const bool ok_init   = kpi_AppleUSBHostPort_init(port, props);
        const bool ok_attach = ok_init && kpi_IOService_attach(port_svc, svc_self);
        const bool ok_start  = ok_attach && kpi_AppleUSBHostPort_start(port, svc_self);
        if (props) kpi_OSObject_release(reinterpret_cast<const OSObject *>(props));
        if (!ok_start) {
            vlog("[pectin:uvc] CAM%u: PectinUVCPort #%u failed (init=%u attach=%u start=%u)\n",
                 slot.cam_port, slot.usb_port_num,
                 ok_init ? 1u : 0u, ok_attach ? 1u : 0u, ok_start ? 1u : 0u);
            kpi_OSObject_release(reinterpret_cast<const OSObject *>(port));
            continue;
        }
        kpi_IORegistryEntry_setName(port_svc, (slot.cam_port == 0u) ? "CAM0-UVC" : "CAM1-UVC", nullptr);
        /* Call AppleUSBHostPort::registerService (NOT base IOService::registerService) so
         * AppleUSBHostPort initializes its PM power states and powers on the port! */
        kpi_AppleUSBHostPort_registerService(port, 0u);
        slot.usb_port = port;
        /* Kick port state machine -> interruptOccurred -> resetAndCreateDevice -> IOUSBHostDevice */
        kpi_AppleUSBHostPort_signalInterrupt(port, 0u);
        vlog("[pectin:uvc] CAM%u: PectinUVCPort #%u started, registered & signaled connect\n",
             slot.cam_port, slot.usb_port_num);
    }
    return kIOReturnSuccess;
}

void hc_free(AppleUSBHostController *self) noexcept {
    if (g_uvc) {
        for (uint32_t i = 0; i < g_uvc->slot_count; ++i) {
            platform::ScopedIoLock guard(g_uvc->slots[i].lock);
            g_uvc->slots[i].pump_stop = true;
            kpi_IOLockWakeup(g_uvc->slots[i].lock, &g_uvc->slots[i].q_count, true);
            stop_slot_stream_locked(g_uvc->slots[i]);
        }
    }
    kpi_AppleUSBHostController_free(self);
}

bool ensure_uvc_classes(BridgeState &b) noexcept {
    (void)kpi_OSKextLoadKextWithIdentifier("com.apple.iokit.IOUSBHostFamily");
    (void)kpi_OSKextLoadKextWithIdentifier("com.apple.driver.usb.AppleUSBHostCompositeDevice");
    (void)kpi_OSKextLoadKextWithIdentifier("com.apple.UVCService");

    const uint32_t hc_sz   = kpi_OSMetaClass_getClassSize(&kpi_gMetaClass_AppleUSBHostController);
    const uint32_t port_sz = kpi_OSMetaClass_getClassSize(&kpi_gMetaClass_AppleUSBHostPort);
    const uint32_t dev_sz  = kpi_OSMetaClass_getClassSize(&kpi_gMetaClass_IOUSBHostDevice);
    const uint32_t pipe_sz = kpi_OSMetaClass_getClassSize(&kpi_gMetaClass_IOUSBHostPipe);
    if (hc_sz != kControllerSize || port_sz != kPortBaseSize ||
        dev_sz != kDeviceBaseSize || pipe_sz != kPipeBaseSize) {
        vlog("[pectin:uvc] IOUSBHostFamily size mismatch: hc=0x%x port=0x%x dev=0x%x pipe=0x%x\n",
             hc_sz, port_sz, dev_sz, pipe_sz);
        return false;
    }

    void *mod = kpi_OSMetaClass_preModLoad("com.apple.iokit.IOUSBHostFamily");
    if (!mod) {
        vlog("[pectin:uvc] IOUSBHostFamily preModLoad failed\n");
        return false;
    }
    const bool ok_meta =
        b.prov_meta.init("PectinUVCProvider", &kpi_gMetaClass_IOService, kProviderSize, no_factory) &&
        b.hc_meta.init("PectinUVCController", &kpi_gMetaClass_AppleUSBHostController, kControllerSize, no_factory) &&
        b.port_meta.init("PectinUVCPort", &kpi_gMetaClass_AppleUSBHostPort, kPortTotalSize, no_factory);
    const int post_rc = kpi_OSMetaClass_postModLoad(mod);
    if (post_rc != 0 || !ok_meta) {
        vlog("[pectin:uvc] MetaClass registration failed (post_rc=0x%x ok=%u)\n", post_rc, ok_meta ? 1u : 0u);
        return false;
    }

    b.prov_vtable = clone_vtable(kpi_vtable_IOService, kpi::kVtableSlotsIOService);
    b.hc_vtable   = clone_vtable(kpi_vtable_AppleUSBHostController, kpi::kVtableSlotsAppleUSBHostController);
    b.port_vtable = clone_vtable(kpi_vtable_AppleUSBHostPort, kpi::kVtableSlotsAppleUSBHostPort);
    if (!b.prov_vtable || !b.hc_vtable || !b.port_vtable) return false;

    set_vslot(b.prov_vtable, kpi::kSlotDtorD0, prov_destroy);
    set_vslot(b.prov_vtable, kpi::kSlotGetMetaClass, prov_get_meta);

    set_vslot(b.hc_vtable, kpi::kSlotDtorD0, hc_destroy);
    set_vslot(b.hc_vtable, kpi::kSlotGetMetaClass, hc_get_meta);
    set_vslot(b.hc_vtable, kpi::kSlotFree, hc_free);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcCreateDevice, hc_create_device);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcDestroyDevice, hc_destroy_device);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcCreatePipeGated, hc_create_pipe_gated);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcIoGated, hc_io_gated);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcAbortPipeGated, hc_abort_pipe_gated);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcClearPipeStallGated, hc_clear_pipe_stall_gated);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcSuspendPipesGated, hc_suspend_pipes_gated);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcResumePipesGated, hc_resume_pipes_gated);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcAdjustPipeGated, hc_adjust_pipe_gated);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcClosePipeGated, hc_close_pipe_gated);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcEnableStreamsGated, hc_enable_streams_gated);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcDisableStreamsGated, hc_disable_streams_gated);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcCreateStreamGated, hc_create_stream_gated);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcAbortStreamGated, hc_abort_stream_gated);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcCloseStreamGated, hc_close_stream_gated);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcGetDMACommand, hc_get_dma_command);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcCreatePorts, hc_create_ports);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcFilterOccurred, hc_filter_occurred);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcInterruptOccurred, hc_interrupt_occurred);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcGetRawMicroFrameCount, hc_get_raw_microframe_count);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcMakeMicroframeNumber, hc_make_microframe_number);
    set_vslot(b.hc_vtable, kpi::kSlotUsbHcGenerateRawRefMicroframe, hc_generate_raw_ref_microframe);

    set_vslot(b.port_vtable, kpi::kSlotDtorD0, port_destroy);
    set_vslot(b.port_vtable, kpi::kSlotGetMetaClass, port_get_meta);
    set_vslot(b.port_vtable, kpi::kSlotUsbPortPowerOff, port_power_off);
    set_vslot(b.port_vtable, kpi::kSlotUsbPortPowerOn, port_power_on);
    set_vslot(b.port_vtable, kpi::kSlotUsbPortSuspend, port_suspend);
    set_vslot(b.port_vtable, kpi::kSlotUsbPortResume, port_resume);
    set_vslot(b.port_vtable, kpi::kSlotUsbPortResetAndCreateDevice, port_reset_and_create_device);
    set_vslot(b.port_vtable, kpi::kSlotUsbPortInterruptOccurred, port_interrupt_occurred);
    set_vslot(b.port_vtable, kpi::kSlotUsbPortGetPortStatusGated, port_get_status_gated);
    set_vslot(b.port_vtable, kpi::kSlotUsbPortGetPortSpeed, port_get_speed);
    return true;
}

}  // namespace

bool register_bridge() noexcept {
    if (g_uvc && g_uvc->registered) return true;

    /* Collect all detected Pi 5 CSI-2 camera ports (CAM0 and/or CAM1) */
    CamPortStatus st[kNumCamPorts]{};
    uint32_t found_count = 0u;
    for (uint32_t p = 0; p < kNumCamPorts; ++p) {
        if (pectin::cam::get_port_info(p, st[p]) && st[p].present) {
            ++found_count;
        }
    }
    if (found_count == 0u) {
        vlog("[pectin:uvc] no CSI-2 cameras detected, skipping UVC registration\n");
        return false;
    }

    auto *b = static_cast<BridgeState *>(kpi_IOMallocData(sizeof(BridgeState)));
    if (!b) return false;
    mem_zero(b, sizeof(BridgeState));
    b->creating_slot_index = 0xFFFFFFFFu;
    g_uvc = b;

    if (!ensure_uvc_classes(*b)) {
        return false;
    }

    /* Populate one UvcCamSlot per detected camera */
    for (uint32_t p = 0; p < kNumCamPorts; ++p) {
        if (!st[p].present) continue;
        UvcCamSlot &slot = b->slots[b->slot_count];
        slot.active = true;
        slot.cam_port = p;
        slot.usb_port_num = b->slot_count + 1u;
        slot.usb_addr = static_cast<uint16_t>(b->slot_count + 1u);
        slot.csi_capture_ready = (st[p].sensor_id == SensorId::Imx219);
        slot.lock = kpi_IOLockAlloc();
        if (!slot.lock) return false;
        const char *prod = (p == 0u) ? "Raspberry Pi Camera (CAM0)" : "Raspberry Pi Camera (CAM1)";
        const char *ser  = (p == 0u) ? "PI5-CAM0-CSI" : "PI5-CAM1-CSI";
        slot.uvc.init(p, prod, ser);
        slot.framer.reset();
        slot.ae_awb.reset(1763u);
        ++b->slot_count;
    }

    /* Create lightweight built-in IOService provider attached to platform */
    IOService *platform = kpi_IOService_getPlatform();
    if (!platform) platform = kpi_IOService_getResourceService();
    if (!platform) return false;

    auto *prov = static_cast<IOService *>(kpi_IOMallocData(kProviderSize));
    if (!prov) return false;
    mem_zero(prov, kProviderSize);
    kpi_IOService_ctor(prov, b->prov_meta.as_meta());
    install_vptr(prov, b->prov_vtable);
    kpi_OSMetaClass_instanceConstructed(b->prov_meta.as_meta());
    if (!kpi_IOService_init(prov, nullptr) || !kpi_IOService_attach(prov, platform)) {
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(prov));
        return false;
    }
    kpi_IORegistryEntry_setName(prov, "rp1-csi-uvc-bridge", nullptr);
    kpi_IORegistryEntry_setPropBool(prov, "built-in", true);
    kpi_IORegistryEntry_setPropU64(prov, "USBBusNumber", 0x55u, 32u);
    kpi_IORegistryEntry_setPropU64(prov, "AAPL,current-available", 500u, 32u);
    kpi_IORegistryEntry_setPropU64(prov, "AAPL,current-extra", 500u, 32u);
    kpi_IORegistryEntry_setPropU64(prov, "AAPL,max-port-current-in-sleep", 500u, 32u);
    /* Join IOKit PM tree AND register a 2-state power table (Off / On+Usable) so
     * PectinUVCProvider actually supplies kIOPMPowerOn (0x2) to PectinUVCController,
     * driving CurrentPowerState 0->3 -> powerStateDidChangeTo -> hc_create_ports! */
    static constexpr IOPMPowerState kProviderPowerStates[2] = {
        { 1ULL, 0ULL,    0ULL, 0ULL, 0ULL, 0ULL, 0ULL, 0ULL, 0ULL, 0ULL, 0ULL, 0ULL },
        { 1ULL, 0x8002u, 0x2u, 0x2u, 0ULL, 0ULL, 0ULL, 0ULL, 0ULL, 0ULL, 0ULL, 0ULL },
    };
    kpi_IOService_PMinit(prov);
    IOService *pm_parent = kpi_IOService_getPMRootDomain();
    if (!pm_parent) pm_parent = platform;
    kpi_IOService_joinPMtree(pm_parent, prov);
    const IOReturn pm_rc = kpi_IOService_registerPowerDriver(
        prov, prov, const_cast<IOPMPowerState *>(kProviderPowerStates), 2u);
    kpi_IOService_makeUsable(prov);
    const IOReturn ch_rc = kpi_IOService_changePowerStateTo(prov, 1u);
    kpi_IOService_registerService(prov, 0u);
    b->provider = prov;
    vlog("[pectin:uvc] PectinUVCProvider PM power-on ready (reg=0x%x chg=0x%x bus=0x55)\n",
         static_cast<uint32_t>(pm_rc), static_cast<uint32_t>(ch_rc));

    /* Instantiate & start PectinUVCController (: AppleUSBHostController) */
    auto *hc = static_cast<AppleUSBHostController *>(kpi_IOMallocData(kControllerSize));
    if (!hc) return false;
    mem_zero(hc, kControllerSize);
    kpi_AppleUSBHostController_ctor(hc, b->hc_meta.as_meta());
    install_vptr(hc, b->hc_vtable);
    kpi_OSMetaClass_instanceConstructed(b->hc_meta.as_meta());

    auto *hc_svc = reinterpret_cast<IOService *>(hc);
    /* CRITICAL: Must call AppleUSBHostController::attach (sets [this+0x88]=provider checked by
     * AppleUSBHostController::start!) and AppleUSBHostController::registerService (triggers
     * controllerRegisteredThreadCall -> PMinit -> joinPMtree -> setPowerStateGated -> createPorts). */
    const bool hc_init   = kpi_AppleUSBHostController_init(hc, nullptr);
    const bool hc_attach = hc_init && kpi_AppleUSBHostController_attach(hc, prov);
    const bool hc_start  = hc_attach && kpi_AppleUSBHostController_start(hc, prov);
    if (!hc_start) {
        vlog("[pectin:uvc] PectinUVCController failed (init=%u attach=%u start=%u)\n",
             hc_init ? 1u : 0u, hc_attach ? 1u : 0u, hc_start ? 1u : 0u);
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(hc));
        return false;
    }
    kpi_IORegistryEntry_setName(hc_svc, "PectinUVCController", nullptr);
    kpi_AppleUSBHostController_registerService(hc, 0u);
    b->controller = hc;
    b->registered = true;

    vlog("[pectin:uvc] registered UVC 1.1 controller (%u camera port%s)\n",
         b->slot_count, (b->slot_count == 1u) ? "" : "s");
    return true;
}

bool is_registered() noexcept {
    return g_uvc && g_uvc->registered;
}

}  // namespace pectin::cam::uvc

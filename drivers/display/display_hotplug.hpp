#pragma once
/* HDMI monitor presence tracking and IOMobileFramebuffer hot-plug notification bookkeeping for the
 * Raspberry Pi 5 display driver (display_bcm2712.cpp). Pure logic, no kernel calls, so the
 * decisions are host-testable (tests/hotplug_host_test.cpp).
 *
 * Presence: the display driver polls the HDMI DDC bus (I2C address 0x50) of both HDMI ports. A
 * monitor that is attached and powered answers with the EDID block-0 header. HPD is not used: the
 * HDMI_HOTPLUG level register sits in the HDMI core block, which is not clocked when the firmware
 * found no display at boot, and an LT6911UXC receiver keeps HPD high while its DDC is
 * not answering, so HPD alone would report a monitor that cannot be driven.
 *
 * Notifications: IOMobileFramebuffer.framework registers, per notification type, a port with
 * IOConnectSetNotificationPort (-> IOUserClient::registerNotificationPort) and then a callout with
 * external method 72 SetNotify {callback, refcon, type, tag mask}. A hot-plug event is delivered
 * as an async result with two 32-bit arguments (state low/high), like
 * IOMobileFramebufferLegacy::hotPlug_notify does (macOS 27.2.1 26B131). */

#include <stdint.h>

namespace pectin::display::hotplug {

// GET_DISPLAY_ID returns the firmware output ID. Firmware display indices
// are compacted, so index zero can represent either HDMI connector.
constexpr int hdmi_port_for_display_id(uint32_t id) noexcept {
    switch (id) {
        case 2u: return 0;
        case 7u: return 1;
        default: return -1;
    }
}

/* --------------------------------------------------------------------------------------------
 * Monitor identity: HDMI port and EDID bytes 8..17 (manufacturer, product, serial, week, year).
 * ------------------------------------------------------------------------------------------ */
struct EdidId {
    uint8_t b[10];
    bool valid;
    uint8_t port;
};

inline bool edid_header_ok(const uint8_t *edid32) noexcept {
    static constexpr uint8_t kHeader[8] = {0x00u, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0x00u};
    for (uint32_t i = 0; i < 8u; ++i) {
        if (edid32[i] != kHeader[i]) return false;
    }
    return true;
}

inline EdidId edid_id_from(const uint8_t *edid32, uint32_t port) noexcept {
    EdidId id{};
    if (!edid32 || !edid_header_ok(edid32)) return id;
    for (uint32_t i = 0; i < 10u; ++i) id.b[i] = edid32[8u + i];
    id.valid = true;
    id.port = static_cast<uint8_t>(port);
    return id;
}

/* Added to the port of a monitor that is on another GPU and stands in for one on this port. The same monitor,
 * moved here, is then another one. */
inline constexpr uint32_t kStandInPorts = 2u;

/* Size of the first detailed timing. */
inline uint32_t edid_width(const uint8_t *edid) noexcept { return edid[56] | (edid[58] & 0xf0u) << 4; }
inline uint32_t edid_height(const uint8_t *edid) noexcept { return edid[59] | (edid[61] & 0xf0u) << 4; }

inline bool same_id(const EdidId &a, const EdidId &b) noexcept {
    if (a.valid != b.valid) return false;
    if (!a.valid) return true;
    if (a.port != b.port) return false;
    for (uint32_t i = 0; i < 10u; ++i) {
        if (a.b[i] != b.b[i]) return false;
    }
    return true;
}

/* --------------------------------------------------------------------------------------------
 * Presence state machine. One probe per poll; the caller acts on the returned event and reports
 * the outcome back (connected / scanout_failed).
 * ------------------------------------------------------------------------------------------ */
enum class State : uint8_t {
    kAbsent,       /* nothing answers on DDC, macOS was told: no display */
    kNoScanout,    /* a monitor answers, but the firmware gave no framebuffer yet: no display */
    kConnected,    /* scanout running, macOS was told: display connected */
};

// pi5_hotplug=0 disables detection and 2 forces the initial report for diagnostics.
// In normal operation a RAM console alone does not count as an HDMI display.
constexpr bool connected_at_boot(bool scanout_up, uint32_t hotplug_mode) noexcept {
    return scanout_up || hotplug_mode == 0u || hotplug_mode == 2u;
}

enum class Event : uint8_t {
    kNone,
    kConnect,      /* monitor confirmed: read its EDID, bring up scanout, then connected()/scanout_failed() */
    kRetry,        /* kNoScanout: time to ask the firmware for a framebuffer again */
    kChanged,      /* another monitor (other EDID identity), or the first EDID of a display the
                      firmware drove without one: re-read EDID, reconfigure if needed */
    kDisconnect,   /* the monitor stopped answering: tell macOS */
};

inline const char *event_name(Event e) noexcept {
    switch (e) {
        case Event::kNone:       return "none";
        case Event::kConnect:    return "connect";
        case Event::kRetry:      return "retry";
        case Event::kChanged:    return "changed";
        case Event::kDisconnect: return "disconnect";
    }
    return "?";
}

struct Monitor {
    /* Two answers in a row before a monitor counts as attached: the LT6911UXC answers for a
     * moment while it restarts, and a monitor being plugged in makes contact in steps. */
    static constexpr uint32_t kConnectConfirm = 2u;
    /* Three missed polls (2 s apart) before a connected monitor counts as removed: a single NAK
     * (bus noise, monitor busy) must not take the desktop away. */
    static constexpr uint32_t kRemoveConfirm = 3u;
    static constexpr uint32_t kPollAbsentMs = 1000u;
    static constexpr uint32_t kPollConnectedMs = 2000u;
    static constexpr uint32_t kRetryScanoutMs = 5000u;

    State state = State::kAbsent;
    /* The connection was seen on DDC. A display that the firmware drives without a readable
     * EDID (monitor without DDC, or DDC failing at boot) is never reported removed because DDC
     * is silent: presence on DDC was never the reason it counted as connected. */
    bool ddc_seen = false;
    EdidId id{};          /* identity of the connected (or kNoScanout) monitor */
    EdidId pending{};     /* identity seen by the last answering probe(s) */
    uint32_t ok_streak = 0u;
    uint32_t fail_streak = 0u;
    uint32_t since_retry_ms = 0u;

    /* Boot state as register_display() left it. */
    void boot(bool scanout_up, bool edid_read, const EdidId &boot_id) noexcept {
        state = scanout_up ? State::kConnected : (edid_read ? State::kNoScanout : State::kAbsent);
        ddc_seen = edid_read;
        id = boot_id;
        pending = boot_id;
        ok_streak = edid_read ? kConnectConfirm : 0u;
        fail_streak = 0u;
        since_retry_ms = 0u;
    }

    uint32_t poll_interval_ms() const noexcept {
        return (state == State::kConnected) ? kPollConnectedMs : kPollAbsentMs;
    }

    /* One DDC probe result. `answered` = EDID header read; `seen` = its identity. */
    Event on_probe(bool answered, const EdidId &seen, uint32_t elapsed_ms) noexcept {
        if (!answered) {
            ok_streak = 0u;
            pending = EdidId{};
            switch (state) {
                case State::kAbsent:
                    return Event::kNone;
                case State::kNoScanout:
                    /* the monitor left before it could be driven */
                    if (++fail_streak >= kRemoveConfirm) {
                        state = State::kAbsent;
                        fail_streak = 0u;
                        id = EdidId{};
                        ddc_seen = false;
                    }
                    return Event::kNone;
                case State::kConnected:
                    if (!ddc_seen) return Event::kNone;
                    if (++fail_streak >= kRemoveConfirm) {
                        state = State::kAbsent;
                        fail_streak = 0u;
                        ddc_seen = false;
                        id = EdidId{};
                        return Event::kDisconnect;
                    }
                    return Event::kNone;
            }
            return Event::kNone;
        }

        fail_streak = 0u;
        if (ok_streak == 0u || !same_id(pending, seen)) {
            pending = seen;
            ok_streak = 1u;
        } else if (ok_streak < kConnectConfirm) {
            ++ok_streak;
        }
        const bool confirmed = ok_streak >= kConnectConfirm;

        switch (state) {
            case State::kAbsent:
                return confirmed ? Event::kConnect : Event::kNone;
            case State::kNoScanout:
                if (confirmed && !same_id(id, seen)) {
                    since_retry_ms = 0u;
                    return Event::kConnect;   /* a different monitor: start over with its EDID */
                }
                since_retry_ms += elapsed_ms;
                if (since_retry_ms >= kRetryScanoutMs) {
                    since_retry_ms = 0u;
                    return Event::kRetry;
                }
                return Event::kNone;
            case State::kConnected:
                if (!ddc_seen) {
                    if (!confirmed) return Event::kNone;
                    ddc_seen = true;
                    id = seen;
                    return Event::kChanged;   /* first EDID of a display the firmware drove without one */
                }
                if (confirmed && !same_id(id, seen)) {
                    id = seen;                /* one event per change; the caller reports the outcome */
                    return Event::kChanged;
                }
                return Event::kNone;
        }
        return Event::kNone;
    }

    // A confirmed presence probe does not supply a complete EDID. Keep the
    // running firmware display and the normal removal debounce. Require a
    // new pair of presence probes before trying the full read again.
    void first_edid_failed() noexcept {
        id = EdidId{};
        pending = EdidId{};
        ok_streak = 0u;
    }

    bool stand_in() const noexcept { return id.valid && id.port >= kStandInPorts; }

    bool awaiting_first_edid() const noexcept {
        return state == State::kConnected && !id.valid;
    }

    /* Scanout is up for the monitor `now_id` and macOS was told so. */
    void connected(const EdidId &now_id) noexcept {
        state = State::kConnected;
        ddc_seen = now_id.valid;
        id = now_id;
        pending = now_id;
        fail_streak = 0u;
        since_retry_ms = 0u;
    }

    /* EDID read or firmware framebuffer failed: keep polling, retry the framebuffer later. */
    void scanout_failed(const EdidId &now_id) noexcept {
        state = State::kNoScanout;
        ddc_seen = now_id.valid;
        id = now_id;
        since_retry_ms = 0u;
    }

    /* The monitor was swapped (kChanged) and macOS was told it is gone before reconfiguring. */
    void disconnected() noexcept {
        state = State::kAbsent;
        ddc_seen = false;
        id = EdidId{};
        fail_streak = 0u;
        since_retry_ms = 0u;
    }
};

/* --------------------------------------------------------------------------------------------
 * Scanout mode selection.
 * ------------------------------------------------------------------------------------------ */
struct Mode {
    uint32_t w;
    uint32_t h;
};

inline bool mode_ok(uint32_t w, uint32_t h) noexcept {
    return w >= 640u && w <= 3840u && h >= 480u && h <= 2160u;
}

/* Framebuffer sizes to ask the firmware for, in order: pi5_res boot-arg, the monitor's preferred
 * EDID mode, 1920x1080, 1024x768. Duplicates and out-of-range sizes are dropped. */
inline uint32_t scanout_candidates(uint32_t boot_w, uint32_t boot_h, uint32_t edid_w, uint32_t edid_h,
                                   Mode out[4]) noexcept {
    uint32_t n = 0u;
    const Mode wanted[4] = {{boot_w, boot_h}, {edid_w, edid_h}, {1920u, 1080u}, {1024u, 768u}};
    for (const Mode &m : wanted) {
        if (!mode_ok(m.w, m.h)) continue;
        bool dup = false;
        for (uint32_t i = 0; i < n; ++i) dup = dup || (out[i].w == m.w && out[i].h == m.h);
        if (!dup) out[n++] = m;
    }
    return n;
}

/* Does connecting this monitor need a new firmware framebuffer? Not when the firmware already
 * drives one of the wanted size (warm replug of the same monitor, or the firmware brought the
 * display up at boot): the HDMI output kept running, and reallocating would only move the
 * framebuffer under WindowServer. */
inline bool needs_new_scanout(bool fb_is_firmware, uint32_t fb_w, uint32_t fb_h, const Mode &want) noexcept {
    return !fb_is_firmware || fb_w != want.w || fb_h != want.h;
}

/* --------------------------------------------------------------------------------------------
 * Notification registrations of the IOMobileFramebuffer user clients.
 * Port is the kernel send right handed to registerNotificationPort (owned by the table once
 * accepted); release(port) drops it.
 * ------------------------------------------------------------------------------------------ */
inline constexpr uint32_t kNotifyTypes = 12u;       /* IOMobileFramebufferUserClient: types 0..11 */
/* The types are those IOMobileFramebuffer.framework passes to SetNotify: 0 hot plug, 1 power, 4 CRC,
 * 5 vertical sync, 6 a swap is needed, 9 a reset of the display processor, 11 genlock. */
inline constexpr uint32_t kNotifyHotPlug = 0u;
inline constexpr uint32_t kNotifyVSync = 5u;
/* The frame time a VSync notification reports, in timer ticks. A display often runs faster than the
 * mode its EDID prefers. */
constexpr uint64_t frame_ticks(uint64_t timer_hz, uint32_t running_mhz, uint32_t preferred_mhz) noexcept {
    const uint32_t mhz = running_mhz ? running_mhz : preferred_mhz ? preferred_mhz : 60000u;
    return timer_hz * 1000ULL / mhz;
}

inline constexpr uint32_t kMaxNotifyClients = 16u;   /* bss of the kext is small (24 KiB) */

/* IOReturn values used by the table (iokit/IOKit/IOReturn.h) */
inline constexpr int32_t kRetSuccess = 0;
inline constexpr int32_t kRetBadArgument = static_cast<int32_t>(0xe00002c2u);
inline constexpr int32_t kRetNoResources = static_cast<int32_t>(0xe00002beu);
inline constexpr int32_t kRetNotReady = static_cast<int32_t>(0xe00002d8u);

template <typename Port>
struct NotifyClient {
    const void *uc;                  /* user client, nullptr = free slot */
    Port *ports[kNotifyTypes];
    uint64_t hotplug_callback;       /* userland callout (IOMobileFramebuffer.framework) */
    uint64_t hotplug_refcon;
    uint64_t hotplug_ref[8];         /* OSAsyncReference64 built in the client's own SetNotify call */
    uint64_t vsync_ref[8];           /* OSAsyncReference64 for type 5 VSync/VBL notifications */
    bool hotplug_armed;
    bool vsync_armed;
};

template <typename Port>
struct NotifyTable {
    NotifyClient<Port> c[kMaxNotifyClients]{};

    NotifyClient<Port> *find(const void *uc) noexcept {
        for (auto &e : c) {
            if (e.uc == uc && uc) return &e;
        }
        return nullptr;
    }

    NotifyClient<Port> *find_or_add(const void *uc) noexcept {
        if (NotifyClient<Port> *e = find(uc)) return e;
        for (auto &e : c) {
            if (!e.uc) {
                e = NotifyClient<Port>{};
                e.uc = uc;
                return &e;
            }
        }
        return nullptr;
    }

    /* registerNotificationPort(port, type, refcon). On success the table owns `port`; a port
     * registered before for the same type is handed back in *old (to release after unlocking).
     * On failure the caller keeps `port` (MIG releases it). */
    template <typename Release>
    int32_t register_port(const void *uc, uint32_t type, Port *port, Release release) noexcept {
        if (type >= kNotifyTypes || !uc) return kRetBadArgument;
        NotifyClient<Port> *e = find_or_add(uc);
        if (!e) return kRetNoResources;
        if (e->ports[type] != port) {
            if (e->ports[type]) release(e->ports[type]);
            /* the callout's async reference names the old port: SetNotify must arm it again */
            if (type == kNotifyHotPlug) e->hotplug_armed = false;
            else if (type == kNotifyVSync) e->vsync_armed = false;
        }
        e->ports[type] = port;
        return kRetSuccess;
    }

    /* SetNotify(callback, refcon, type, mask). callback == 0 removes the callout.
     * Supports hot-plug (type 0) and VSync/VBL (type 5); other types are accepted and ignored.
     * Unlike Apple: a client that asks for power changes (type 1) is never told of one.
     * make_ref(port, callback, refcon, ref[8]) builds the async reference (in the kernel:
     * IOUserClient::setAsyncReference64 with the calling task). */
    template <typename MakeRef>
    int32_t set_notify(const void *uc, uint64_t callback, uint64_t refcon, uint32_t type,
                       MakeRef make_ref) noexcept {
        if (type >= kNotifyTypes) return kRetBadArgument;
        if (type != kNotifyHotPlug && type != kNotifyVSync) return kRetSuccess;
        NotifyClient<Port> *e = find(uc);
        if (callback == 0u) {
            if (e) {
                if (type == kNotifyHotPlug) e->hotplug_armed = false;
                else e->vsync_armed = false;
            }
            return kRetSuccess;
        }
        if (!e || !e->ports[type]) return kRetNotReady;  /* no port registered */
        if (type == kNotifyHotPlug) {
            e->hotplug_callback = callback;
            e->hotplug_refcon = refcon;
            for (uint32_t i = 0; i < 8u; ++i) e->hotplug_ref[i] = 0u;
            make_ref(e->ports[kNotifyHotPlug], callback, refcon, e->hotplug_ref);
            e->hotplug_armed = true;
        } else {
            for (uint32_t i = 0; i < 8u; ++i) e->vsync_ref[i] = 0u;
            make_ref(e->ports[kNotifyVSync], callback, refcon, e->vsync_ref);
            e->vsync_armed = true;
        }
        return kRetSuccess;
    }

    /* Client closed or freed: drop every port it registered. */
    template <typename Release>
    void remove(const void *uc, Release release) noexcept {
        NotifyClient<Port> *e = find(uc);
        if (!e) return;
        for (uint32_t t = 0; t < kNotifyTypes; ++t) {
            if (e->ports[t]) release(e->ports[t]);
        }
        *e = NotifyClient<Port>{};
    }

    /* Calls send(client) for every armed hot-plug callout; returns how many. */
    template <typename Send>
    uint32_t for_each_hotplug(Send send) noexcept {
        uint32_t n = 0u;
        for (auto &e : c) {
            if (e.uc && e.hotplug_armed && e.ports[kNotifyHotPlug]) {
                send(e);
                ++n;
            }
        }
        return n;
    }

    /* Calls send(client) for every armed VSync/VBL callout; returns how many. */
    template <typename Send>
    uint32_t for_each_vsync(Send send) noexcept {
        uint32_t n = 0u;
        for (auto &e : c) {
            if (e.uc && e.vsync_armed && e.ports[kNotifyVSync]) {
                send(e);
                ++n;
            }
        }
        return n;
    }
};

}  // namespace pectin::display::hotplug

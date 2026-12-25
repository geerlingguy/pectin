// Host tests for display_hotplug.hpp (HDMI presence state machine, scanout mode choice and the
// IOMobileFramebuffer notification table). Run via run_hotplug_tests.sh. Not part of the kext.
#include <stdio.h>
#include <vector>
#include <string.h>

#include "display_hotplug.hpp"
#include "display_firmware_scanout.hpp"

using namespace pectin::display::hotplug;

static int g_fail = 0;
#define CHECK(name, cond)                                                     \
    do {                                                                      \
        if (cond) printf("PASS %s\n", name);                                  \
        else { printf("FAIL %s (line %d)\n", name, __LINE__); ++g_fail; }      \
    } while (0)

/* EDID block-0 head: header, manufacturer (bytes 8-9), product (10-11), serial (12-15) */
static void make_head(uint8_t out[32], uint16_t product, uint32_t serial) {
    static const uint8_t hdr[8] = {0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0};
    memset(out, 0, 32);
    memcpy(out, hdr, 8);
    out[8] = 0x30; out[9] = 0xE4;  /* "LGD" style mfg */
    out[10] = product & 0xFF; out[11] = product >> 8;
    for (int i = 0; i < 4; ++i) out[12 + i] = (serial >> (8 * i)) & 0xFF;
    out[16] = 10; out[17] = 34;
}

static EdidId id_of(uint16_t product, uint32_t serial, uint32_t port = 0u) {
    uint8_t h[32];
    make_head(h, product, serial);
    return edid_id_from(h, port);
}

static const EdidId kNone{};

static Event probe(Monitor &m, bool ok, const EdidId &id = kNone) {
    return m.on_probe(ok, id, m.poll_interval_ms());
}

static void test_boot_display_id() {
    CHECK("firmware display ID 2 identifies HDMI0", hdmi_port_for_display_id(2u) == 0);
    CHECK("firmware display ID 7 identifies HDMI1", hdmi_port_for_display_id(7u) == 1);
    CHECK("firmware display indices are not HDMI IDs", hdmi_port_for_display_id(0u) < 0 &&
          hdmi_port_for_display_id(1u) < 0);
}

static void test_boot_frame() {
    using namespace pectin::display;
    // A padded firmware frame with a marker on either side of the center.
    constexpr unsigned pitch = 1936;
    std::vector<uint32_t> pixels(pitch * 1080, 0xff000000);
    for (unsigned y = 0; y < 1080; ++y) pixels[y * pitch + 1920] = 0xffffffff;
    pixels[539 * pitch + 959] = 0xff123456;
    pixels[540 * pitch + 960] = 0xffabcdef;
    scanout::Image source{reinterpret_cast<const uint8_t *>(pixels.data()), 1920, 1080,
                          pitch * 4, pixels.size() * 4};
    const auto check = [&](unsigned w, unsigned h) {
        const unsigned row = (w + 15) & ~15u;
        std::vector<uint32_t> out(row * h);
        scanout::Canvas target{reinterpret_cast<uint8_t *>(out.data()), w, h, row * 4};
        if (!copy_boot_frame(source, target)) return false;
        const unsigned center = (h / 2) * row + w / 2;
        for (unsigned i = 0; i < out.size(); ++i) {
            if (i == center && out[i] != 0xffabcdef) return false;
            if (i == center - row - 1 && out[i] != 0xff123456) return false;
            if (i != center && i != center - row - 1 && (out[i] & 0xffffff)) return false;
        }
        return true;
    };
    CHECK("same-mode KMS takeover retains the boot image", check(1920, 1080));
    CHECK("720p crops the margins without scaling", check(1280, 720));
    CHECK("ultrawide boot preserves the center and excludes row padding", check(2560, 1080));
    CHECK("4K boot keeps the image at its original pixel size", check(3840, 2160));
    CHECK("odd width, padded target and taller output", check(1365, 1200));

    uint32_t sentinel = 0x12345678;
    scanout::Canvas small{reinterpret_cast<uint8_t *>(&sentinel), 1, 1, 4};
    --source.bytes;
    CHECK("short firmware mapping rejected before writing",
          !copy_boot_frame(source, small) && sentinel == 0x12345678);
}

static void test_firmware_scanouts() {
    using namespace pectin::display;
    constexpr uint32_t page = 16384u;
    const pectin::mbox::DisplaySettings mode{1920u, 1080u, 32u, 7680u, 1920u, 1080u};
    const HvsPlane hdmi0{0x3f400000ULL, 1920u, 1080u, 0u};
    const HvsPlane hdmi1{0x3ec00000ULL, 1920u, 1080u, 7680u};
    FramebufferDesc first{}, second{};
    CHECK("Cam Link descriptor uses firmware stride when the HVS field is zero",
          firmware_scanout_desc<page>(mode, hdmi0, first) &&
          first.phys_addr == hdmi0.address && first.stride == 7680u && first.size == 8294400u);
    CHECK("Dell descriptor matches the second live firmware buffer",
          firmware_scanout_desc<page>(mode, hdmi1, second) && second.phys_addr == hdmi1.address);
    CHECK("the two observed buffers have distinct mapping pages", firmware_scanouts_disjoint<page>(first, second));
    CHECK("a shared framebuffer is rejected", !firmware_scanouts_disjoint<page>(first, first));

    HvsPlane bad = hdmi1;
    bad.pitch = 4096u;
    FramebufferDesc ignored{};
    CHECK("an inconsistent nonzero HVS pitch is rejected", !firmware_scanout_desc<page>(mode, bad, ignored));
    bad = hdmi1;
    bad.address = 0x3fff0000ULL;
    CHECK("a span crossing the firmware aperture is rejected", !firmware_scanout_desc<page>(mode, bad, ignored));
    bad = hdmi1;
    bad.width = 640u;
    CHECK("a 640-wide HVS plane cannot stand in for the firmware 1080p buffer",
          !firmware_scanout_desc<page>(mode, bad, ignored));
    auto overlapping = second;
    overlapping.phys_addr = first.phys_addr + page;
    CHECK("separate addresses on overlapping pages are rejected", !firmware_scanouts_disjoint<page>(first, overlapping));
}

static void test_native_display_swap() {
    using namespace pectin::display;
    const FramebufferDesc hdmi0{0x3f400000ULL, 1920u, 1080u, 7680u, 8294400u};
    const FramebufferDesc hdmi1{0x3ec00000ULL, 1920u, 1080u, 7680u, 8294400u};
    const uint32_t full[4] = {0, 0, 1920, 1080};
    const uint32_t crop[4] = {1, 0, 1920, 1080};
    const uint32_t scaled[4] = {0, 0, 1280, 720};
    CHECK("native swap rectangles match either same-size output", native_display_swap(hdmi0, full, full) &&
          native_display_swap(hdmi1, full, full));
    CHECK("partial source or destination is rejected for native TFU",
          !native_display_swap(hdmi1, crop, full) && !native_display_swap(hdmi1, full, scaled));
}

static void test_edid_id() {
    uint8_t h[32];
    make_head(h, 0x1234, 7);
    EdidId a = edid_id_from(h, 0u);
    CHECK("edid header accepted", edid_header_ok(h) && a.valid);
    CHECK("identity = bytes 8..17", a.b[0] == 0x30 && a.b[2] == 0x34 && a.b[3] == 0x12 && a.b[4] == 7);
    h[0] = 0x01;
    CHECK("bad header -> invalid identity", !edid_id_from(h, 0u).valid);
    CHECK("null -> invalid identity", !edid_id_from(nullptr, 0u).valid);
    CHECK("same id", same_id(id_of(1, 2), id_of(1, 2)));
    CHECK("other serial differs", !same_id(id_of(1, 2), id_of(1, 3)));
    CHECK("invalid ids equal", same_id(kNone, kNone));
    CHECK("valid != invalid", !same_id(id_of(1, 2), kNone));
}

/* Failing warm reboot: firmware found no display, kext on the RAM fallback, monitor comes later. */
static void test_headless_boot_then_monitor() {
    CHECK("RAM console starts offline", !connected_at_boot(false, 1u));
    CHECK("disabled detection keeps boot display", connected_at_boot(false, 0u));
    CHECK("forced connection at startup", connected_at_boot(false, 2u));
    Monitor m;
    m.boot(false, false, kNone);
    CHECK("headless boot -> absent", m.state == State::kAbsent);
    CHECK("absent polls every 1 s", m.poll_interval_ms() == 1000u);
    CHECK("silence stays quiet", probe(m, false) == Event::kNone && probe(m, false) == Event::kNone);
    const EdidId kvm = id_of(0x6911, 1);
    CHECK("first answer not yet a monitor", probe(m, true, kvm) == Event::kNone);
    CHECK("second answer -> connect", probe(m, true, kvm) == Event::kConnect);
    m.connected(kvm);
    CHECK("connected, DDC seen", m.state == State::kConnected && m.ddc_seen);
    CHECK("connected polls every 2 s", m.poll_interval_ms() == 2000u);
    CHECK("steady monitor quiet", probe(m, true, kvm) == Event::kNone && probe(m, true, kvm) == Event::kNone);
}

/* Flicker: the LT6911UXC answers once while restarting. */
static void test_single_answer_is_ignored() {
    Monitor m;
    m.boot(false, false, kNone);
    const EdidId kvm = id_of(0x6911, 1);
    CHECK("flicker answer ignored", probe(m, true, kvm) == Event::kNone);
    CHECK("then silent", probe(m, false) == Event::kNone);
    CHECK("answer again restarts count", probe(m, true, kvm) == Event::kNone);
    CHECK("two in a row connect", probe(m, true, kvm) == Event::kConnect);
}

/* Two different monitors answering alternately never confirm. */
static void test_alternating_ids_do_not_confirm() {
    Monitor m;
    m.boot(false, false, kNone);
    const EdidId a = id_of(1, 1), b = id_of(2, 2);
    CHECK("a", probe(m, true, a) == Event::kNone);
    CHECK("b resets", probe(m, true, b) == Event::kNone);
    CHECK("a resets", probe(m, true, a) == Event::kNone);
    CHECK("a confirms", probe(m, true, a) == Event::kConnect);
}

static void test_unplug_and_replug() {
    Monitor m;
    const EdidId kvm = id_of(0x6911, 1);
    m.boot(true, true, kvm);
    CHECK("good boot -> connected", m.state == State::kConnected && m.ddc_seen);
    CHECK("good boot steady", probe(m, true, kvm) == Event::kNone);
    CHECK("1 miss tolerated", probe(m, false) == Event::kNone);
    CHECK("answer resets misses", probe(m, true, kvm) == Event::kNone);
    CHECK("miss 1", probe(m, false) == Event::kNone);
    CHECK("miss 2", probe(m, false) == Event::kNone);
    CHECK("miss 3 -> disconnect", probe(m, false) == Event::kDisconnect);
    CHECK("now absent", m.state == State::kAbsent && !m.ddc_seen);
    CHECK("absent stays quiet", probe(m, false) == Event::kNone);
    CHECK("replug 1", probe(m, true, kvm) == Event::kNone);
    CHECK("replug 2 -> connect", probe(m, true, kvm) == Event::kConnect);
    m.connected(kvm);
    CHECK("reconnected", m.state == State::kConnected);
}

/* Firmware drives a display whose DDC never answered at boot (no EDID): never reported removed. */
static void test_firmware_display_without_ddc() {
    CHECK("firmware scanout starts online without EDID", connected_at_boot(true, 1u));
    Monitor m;
    m.boot(true, false, kNone);
    CHECK("fw display, no DDC -> connected", m.state == State::kConnected && !m.ddc_seen);
    for (int i = 0; i < 10; ++i) {
        if (probe(m, false) != Event::kNone) { CHECK("silence never disconnects", false); return; }
    }
    CHECK("silence never disconnects", m.state == State::kConnected);
    const EdidId mon = id_of(0x5a5a, 9);
    CHECK("first DDC answer pending", probe(m, true, mon) == Event::kNone);
    CHECK("first EDID -> changed", probe(m, true, mon) == Event::kChanged);
    CHECK("changed only once", probe(m, true, mon) == Event::kNone);
    m.connected(mon);
    CHECK("then removable: miss", probe(m, false) == Event::kNone && probe(m, false) == Event::kNone);
    CHECK("then removable: disconnect", probe(m, false) == Event::kDisconnect);
}

static void test_failed_first_edid() {
    for (uint32_t port = 0; port < 2; ++port) {
        const auto mon = id_of(123, 456, port);
        const auto replacement = id_of(123, 457, port);
        Monitor m;
        m.boot(true, false, kNone);
        for (unsigned attempt = 0; attempt < 3; ++attempt) {
            CHECK("known boot port remains selected", m.awaiting_first_edid());
            CHECK("one answer cannot retrigger a full read", probe(m, true, mon) == Event::kNone);
            CHECK("two answers retry the full read", probe(m, true, mon) == Event::kChanged);
            m.first_edid_failed();
            CHECK("firmware scanout stays connected", m.state == State::kConnected && m.ddc_seen);
        }
        CHECK("a single missed poll is tolerated", probe(m, false) == Event::kNone);
        CHECK("first pending identity", probe(m, true, mon) == Event::kNone);
        CHECK("a different identity restarts confirmation", probe(m, true, replacement) == Event::kNone);
        CHECK("the replacement can succeed", probe(m, true, replacement) == Event::kChanged);
        m.connected(replacement);
        CHECK("no more full reads after success", !m.awaiting_first_edid() &&
              probe(m, true, replacement) == Event::kNone);

        m.boot(true, false, kNone);
        CHECK("second boot first probe", probe(m, true, mon) == Event::kNone);
        CHECK("second boot confirmed", probe(m, true, mon) == Event::kChanged);
        m.first_edid_failed();
        CHECK("two misses keep scanout", probe(m, false) == Event::kNone && probe(m, false) == Event::kNone);
        CHECK("third miss disconnects", probe(m, false) == Event::kDisconnect && !m.awaiting_first_edid());
        CHECK("can reconnect on other port", probe(m, true, id_of(123, 456, port ^ 1)) == Event::kNone &&
              probe(m, true, id_of(123, 456, port ^ 1)) == Event::kConnect);
    }
}

static void test_monitor_swap() {
    Monitor m;
    const EdidId a = id_of(1, 1), b = id_of(2, 2);
    m.boot(true, true, a);
    CHECK("swap: new id once pending", probe(m, true, b) == Event::kNone);
    CHECK("swap: confirmed -> changed", probe(m, true, b) == Event::kChanged);
    CHECK("swap: no second changed before the outcome", probe(m, true, b) == Event::kNone);
    m.connected(b);
    CHECK("swap: settled", probe(m, true, b) == Event::kNone);
}

static void test_monitor_port_change() {
    Monitor m;
    const EdidId hdmi0 = id_of(1, 1, 0), hdmi1 = id_of(1, 1, 1);
    m.boot(true, true, hdmi0);
    CHECK("same EDID on HDMI1 waits for confirmation", probe(m, true, hdmi1) == Event::kNone);
    CHECK("same EDID on HDMI1 changes the active port", probe(m, true, hdmi1) == Event::kChanged);
    m.connected(hdmi1);
    CHECK("HDMI1 remains connected", probe(m, true, hdmi1) == Event::kNone);
}

/* The monitor on an add-on's card stands in for one on this port. */
static void test_stand_in() {
    uint8_t edid[128];
    make_head(edid, 0x5b11, 7u);
    // 2560x1440, as in bytes 54 to 71 of a monitor's EDID
    static const uint8_t timing[] = {0x56, 0x5e, 0x00, 0xa0, 0xa0, 0xa0, 0x29, 0x50};
    memcpy(edid + 54, timing, sizeof timing);
    CHECK("width of the first timing", edid_width(edid) == 2560u);
    CHECK("height of the first timing", edid_height(edid) == 1440u);

    const EdidId card = edid_id_from(edid, kStandInPorts), here = edid_id_from(edid, 0u);
    Monitor m;
    m.boot(false, false, kNone);
    CHECK("no monitor is no stand-in", !m.stand_in());
    CHECK("stand-in seen once", probe(m, true, card) == Event::kNone);
    CHECK("stand-in connects", probe(m, true, card) == Event::kConnect);
    m.connected(card);
    CHECK("the card's monitor stands in", m.stand_in());
    CHECK("it stays", probe(m, true, card) == Event::kNone);
    make_head(edid, 0x5b11, 8u);
    const EdidId resized = edid_id_from(edid, kStandInPorts);
    CHECK("another identity, seen once", probe(m, true, resized) == Event::kNone);
    CHECK("another identity is another size", probe(m, true, resized) == Event::kChanged);
    m.connected(card);
    CHECK("the same monitor on the Pi's port, seen once", probe(m, true, here) == Event::kNone);
    CHECK("the same monitor on the Pi's port is another one", probe(m, true, here) == Event::kChanged);
    m.connected(here);
    CHECK("a real monitor is no stand-in", !m.stand_in());
    CHECK("one missed answer keeps the real one", probe(m, true, card) == Event::kNone &&
          probe(m, true, here) == Event::kNone && !m.stand_in());
    m.connected(card);
    for (unsigned i = 1; i < Monitor::kRemoveConfirm; ++i) (void)probe(m, false);
    CHECK("gone with the add-on", probe(m, false) == Event::kDisconnect && !m.stand_in());
}

/* Monitor answers but the firmware gives no framebuffer: retries every 5 s. */
static void test_no_scanout_retry() {
    Monitor m;
    const EdidId a = id_of(1, 1);
    m.boot(false, false, kNone);
    probe(m, true, a);
    CHECK("connect", probe(m, true, a) == Event::kConnect);
    m.scanout_failed(a);
    CHECK("no-scanout state", m.state == State::kNoScanout);
    CHECK("no-scanout polls 1 s", m.poll_interval_ms() == 1000u);
    int retries = 0, none = 0;
    for (int i = 0; i < 10; ++i) {
        Event e = probe(m, true, a);
        if (e == Event::kRetry) ++retries; else if (e == Event::kNone) ++none;
    }
    CHECK("retry every 5 polls of 1 s", retries == 2 && none == 8);
    const EdidId b = id_of(2, 2);
    probe(m, true, b);
    CHECK("other monitor in no-scanout -> connect", probe(m, true, b) == Event::kConnect);
    m.scanout_failed(b);
    CHECK("leaves: miss 1", probe(m, false) == Event::kNone);
    CHECK("leaves: miss 2", probe(m, false) == Event::kNone);
    CHECK("leaves: miss 3 (no event, macOS never saw it)", probe(m, false) == Event::kNone);
    CHECK("back to absent", m.state == State::kAbsent);
}

/* Boot: monitor answered DDC but the firmware made no framebuffer (EDID read, RAM fallback). */
static void test_boot_edid_but_no_fb() {
    Monitor m;
    const EdidId a = id_of(1, 1);
    m.boot(false, true, a);
    CHECK("boot edid, no fb -> no-scanout", m.state == State::kNoScanout);
    int r = 0;
    for (int i = 0; i < 5; ++i) r += probe(m, true, a) == Event::kRetry;
    CHECK("first retry after 5 s", r == 1);
}

static void test_modes() {
    Mode c[4];
    uint32_t n = scanout_candidates(0, 0, 1920, 1080, c);
    CHECK("edid 1080p: 1080p then 1024x768", n == 2 && c[0].w == 1920 && c[1].w == 1024);
    n = scanout_candidates(1280, 720, 2560, 1440, c);
    CHECK("pi5_res first, edid, 1080p, 768", n == 4 && c[0].w == 1280 && c[1].w == 2560 && c[2].w == 1920 && c[3].w == 1024);
    n = scanout_candidates(0, 0, 5120, 2880, c);
    CHECK("5K preferred dropped (over 4K)", n == 2 && c[0].w == 1920);
    n = scanout_candidates(0, 0, 0, 0, c);
    CHECK("no EDID mode: 1080p, 768", n == 2);
    n = scanout_candidates(1024, 768, 1024, 768, c);
    CHECK("duplicates dropped", n == 2 && c[0].w == 1024 && c[1].w == 1920);
    CHECK("RAM fallback always needs scanout", needs_new_scanout(false, 1920, 1080, {1920, 1080}));
    CHECK("firmware fb of right size kept", !needs_new_scanout(true, 1920, 1080, {1920, 1080}));
    CHECK("firmware fb of other size replaced", needs_new_scanout(true, 1024, 768, {1920, 1080}));
}

struct FakePort { int id; };

static void test_notify_table() {
    static NotifyTable<FakePort> t;   /* large: keep off the stack like the kext's global */
    FakePort p1{1}, p2{2}, p3{3};
    int u1 = 0, u2 = 0;
    int released[8]; int nrel = 0;
    auto rel = [&](FakePort *p) { released[nrel++] = p->id; };
    int made = 0;
    auto mk = [&](FakePort *p, uint64_t cb, uint64_t rf, uint64_t ref[8]) {
        ++made; ref[0] = static_cast<uint64_t>(p->id) | 1u; ref[1] = cb; ref[2] = rf;
    };

    CHECK("SetNotify before port -> not ready", t.set_notify(&u1, 0x1000, 7, 0, mk) == kRetNotReady);
    CHECK("bad type rejected", t.register_port(&u1, 12, &p1, rel) == kRetBadArgument);
    CHECK("bad SetNotify type rejected", t.set_notify(&u1, 0x1000, 7, 12, mk) == kRetBadArgument);
    CHECK("register type 0", t.register_port(&u1, 0, &p1, rel) == kRetSuccess && nrel == 0);
    CHECK("register type 5", t.register_port(&u1, 5, &p2, rel) == kRetSuccess);
    CHECK("type 2 SetNotify accepted, not armed", t.set_notify(&u1, 0x2000, 8, 2, mk) == kRetSuccess && made == 0);
    CHECK("type 1 (power) SetNotify accepted, never sent a vsync",
          t.set_notify(&u1, 0x2000, 8, 1, mk) == kRetSuccess && made == 0 &&
          t.for_each_vsync([&](NotifyClient<FakePort> &) {}) == 0);
    CHECK("arm vsync (type 5)", t.set_notify(&u1, 0x2000, 8, 5, mk) == kRetSuccess && made == 1);
    CHECK("one armed vsync callout", t.for_each_vsync([&](NotifyClient<FakePort> &) {}) == 1);
    CHECK("disarm vsync (type 5)", t.set_notify(&u1, 0, 0, 5, mk) == kRetSuccess && t.for_each_vsync([&](NotifyClient<FakePort> &) {}) == 0);
    CHECK("arm hot-plug", t.set_notify(&u1, 0x1000, 7, 0, mk) == kRetSuccess && made == 2);
    NotifyClient<FakePort> *e = t.find(&u1);
    CHECK("async ref built from port/cb/refcon", e && e->hotplug_ref[0] == 1u && e->hotplug_ref[1] == 0x1000 && e->hotplug_ref[2] == 7);
    uint32_t sent = t.for_each_hotplug([&](NotifyClient<FakePort> &) {});
    CHECK("one armed callout", sent == 1);
    CHECK("same port again: no release", t.register_port(&u1, 0, &p1, rel) == kRetSuccess && nrel == 0 && e->hotplug_armed);
    CHECK("new port releases old, disarms", t.register_port(&u1, 0, &p3, rel) == kRetSuccess && nrel == 1 && released[0] == 1 && !e->hotplug_armed);
    CHECK("disarmed: nothing sent", t.for_each_hotplug([&](NotifyClient<FakePort> &) {}) == 0);
    CHECK("rearm", t.set_notify(&u1, 0x1000, 7, 0, mk) == kRetSuccess && e->hotplug_ref[0] == 3u);
    CHECK("callback 0 disarms", t.set_notify(&u1, 0, 0, 0, mk) == kRetSuccess && !e->hotplug_armed);
    t.set_notify(&u1, 0x1000, 7, 0, mk);
    t.register_port(&u2, 0, &p2, rel);
    t.set_notify(&u2, 0x3000, 9, 0, mk);
    CHECK("two clients armed", t.for_each_hotplug([&](NotifyClient<FakePort> &) {}) == 2);
    nrel = 0;
    t.remove(&u1, rel);
    CHECK("close releases both ports of the client", nrel == 2);
    CHECK("closed client gone", t.find(&u1) == nullptr);
    CHECK("other client still armed", t.for_each_hotplug([&](NotifyClient<FakePort> &) {}) == 1);
    t.remove(&u1, rel);
    CHECK("double close harmless", nrel == 2);
    t.remove(&u2, rel);
    nrel = 0;

    int users[kMaxNotifyClients + 1];
    bool all_ok = true;
    for (uint32_t i = 0; i < kMaxNotifyClients; ++i) all_ok &= t.register_port(&users[i], 0, &p1, rel) == kRetSuccess;
    CHECK("table holds kMaxNotifyClients", all_ok);
    CHECK("table full -> no resources (MIG keeps the port)", t.register_port(&users[kMaxNotifyClients], 0, &p2, rel) == kRetNoResources && nrel == 0);
    t.remove(&users[3], rel);
    CHECK("slot freed on close is reused", t.register_port(&users[kMaxNotifyClients], 0, &p2, rel) == kRetSuccess);
    CHECK("null client rejected", t.register_port(nullptr, 0, &p1, rel) == kRetBadArgument);
}

static void test_frame_ticks() {
    CHECK("144 Hz on a display that prefers 60 Hz", frame_ticks(54000000u, 144000u, 60000u) == 375000u);
    CHECK("the firmware's mode is the preferred one", frame_ticks(54000000u, 0u, 60000u) == 900000u);
    CHECK("60 Hz when nothing is known", frame_ticks(54000000u, 0u, 0u) == 900000u);
}

int main() {
    test_boot_display_id();
    test_boot_frame();
    test_firmware_scanouts();
    test_native_display_swap();
    test_edid_id();
    test_headless_boot_then_monitor();
    test_single_answer_is_ignored();
    test_alternating_ids_do_not_confirm();
    test_unplug_and_replug();
    test_firmware_display_without_ddc();
    test_failed_first_edid();
    test_monitor_swap();
    test_monitor_port_change();
    test_stand_in();
    test_no_scanout_retry();
    test_boot_edid_but_no_fb();
    test_modes();
    test_notify_table();
    test_frame_ticks();
    printf("failures: %d\n", g_fail);
    return g_fail;
}

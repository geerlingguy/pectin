#include "properties.hpp"
#include "clock_policy.hpp"

#include <cassert>
#include <cstdio>
#include <cstring>

using namespace pectin::mbox;
using namespace pectin::mbox::property;

static void queries() {
    Tag<1> revision(0x10002);
    assert(single([](uint32_t *p, unsigned n) {
        const uint32_t wanted[] = {28,0,0x10002,4,0,0,0};
        assert(n == 7 && !memcmp(wanted, p, sizeof wanted));
        p[4] = 0x80000004;
        p[5] = 0xc04171;
        return true;
    }, revision));
    assert(revision.replied() && revision.data[0] == 0xc04171);

    Tag<3> rate(0x38002,3,2400000000u,0);
    assert(single([](uint32_t *p, unsigned n) {
        const uint32_t wanted[] = {36,0,0x38002,12,12,3,2400000000u,0,0};
        assert(n == 9 && !memcmp(p,wanted,sizeof wanted));
        p[6] = 2300000000u;
        return true;
    }, rate));
    assert(rate.data[1] == 2300000000u);

    Tag<34> edid(0x30020,1);
    assert(single([](uint32_t *p, unsigned n) {
        assert(n == 40 && p[0] == 160 && p[3] == 136 && p[4] == 4 && p[5] == 1);
        for (unsigned i = 6; i < 40; ++i) assert(!p[i]);
        p[38] = 0x12345678;
        return true;
    }, edid));
    assert(edid.data[33] == 0x12345678);
}

static void framebuffers() {
    FbAllocDiag diag{};
    FramebufferInfo screen{};
    for (unsigned fault = 0; fault <= 4; ++fault) {
        unsigned calls = 0;
        auto firmware = [&](uint32_t *p, unsigned n) {
            const unsigned h = ++calls == 1 ? 2160 : 1080;
            const uint32_t wanted[] = {
                144,0,0x48003,8,8,1920,1080,0x48004,8,8,1920,h,0x48009,8,8,0,0,
                0x48005,4,4,32,0x48006,4,4,0,0x40001,8,4,4096,0,0x40008,4,4,0,0,0
            };
            assert(n == 36 && !memcmp(wanted, p, sizeof wanted));
            p[1] = 0x80000000;
            p[4] = p[27] = 0x80000008;
            p[28] = 0xc0100000;
            p[29] = h * 7680;
            p[33] = 7680;
            if (calls == 1) {
                if (fault == 1) return false;
                if (fault == 2) p[28] = 0xc0000000;
                if (fault == 3) p[29] = 0;
                if (fault == 4) p[33] = 0;
            }
            return true;
        };
        assert(framebuffer(firmware,1920,1080,32,true,screen,diag));
        assert(calls == (fault ? 2 : 1));
        assert(screen.phys_addr == 0x100000 && screen.pitch == 7680);
        assert(screen.width == 1920 && screen.height == 1080 && screen.depth == 32);
        assert(screen.virtual_height == (fault ? 1080u : 2160u));
        assert(screen.size == screen.virtual_height * screen.pitch);
        assert(diag.double_buffer == !fault && diag.alloc_base == 0xc0100000 && diag.call_ok);
    }
    // Pi 500+ at 1080p: depth 32 was echoed even with a 3840-byte pitch.
    auto accepts = [&](uint32_t depth, uint32_t pitch, uint32_t bytes) {
        return framebuffer([&](uint32_t *p, unsigned) {
            p[20] = depth;
            p[28] = 0x3f800000;
            p[29] = bytes;
            p[33] = pitch;
            return true;
        }, 1920, 1080, 32, false, screen, diag);
    };
    assert(!accepts(32, 3840, 4147200));
    assert(!accepts(16, 7680, 8294400));
    assert(!accepts(32, 7680, 8294399));
    assert(!accepts(32, 7681, 7681 * 1080));
    assert(screen.phys_addr == 0x100000);
    assert(accepts(32, 7744, 7744 * 1080));

    unsigned count = 0;
    assert(!framebuffer([&](uint32_t *p,unsigned) {
        ++count;
        p[1] = 0x80000001;
        return false;
    },640,480,32,false,screen,diag));
    assert(count == 1 && !diag.call_ok && diag.msg_code == 0x80000001);
    assert(screen.width == 1920); // Never publish partial state.
}

static void selection() {
    for (unsigned bad = 0; bad != 4; ++bad) {
        unsigned calls = 0;
        bool restored = false;
        auto firmware = [&](uint32_t *p, unsigned count) {
            ++calls;
            assert(count == 7 && p[3] == 4 && p[4] == 4);
            if (calls == 1) assert(p[2] == 0x48013 && p[5] == 1);
            else if (p[2] == 0x48013) restored = p[5] == 0;
            else assert(p[2] == 0x40002 && p[5] == 1);
            p[4] = calls == bad ? 4 : 0x80000004;
            return true;
        };
        assert(blank_selected(firmware,1,true) == !bad);
        assert(restored && calls == (bad == 1 ? 2 : 3));
    }
}

// What the firmware can say when asked to switch on the USB-C port.
static void power() {
    auto ask = [](bool call, uint32_t response, uint32_t tag, uint32_t state) {
        unsigned calls = 0;
        const bool on = power_on([&](uint32_t *p, unsigned n) {
            const uint32_t wanted[] = {32, 0, 0x28001, 8, 8, 3, 1, 0};
            assert(++calls == 1 && n == 8 && !memcmp(wanted, p, sizeof wanted));
            p[1] = response;
            p[4] = tag;
            p[6] = state;
            return call;
        }, 3);
        assert(calls == 1);
        return on;
    };
    assert(ask(true, 0x80000000, 0x80000008, 1));
    assert(ask(true, 0x80000000, 0x80000008, 0)); // "off", as a Pi 500+ answers
    assert(!ask(true, 0x80000001, 8, 1));         // the firmware couldn't read the request
    assert(!ask(true, 0, 8, 1));                  // it left the request untouched
    assert(!ask(false, 0x80000000, 0x80000008, 1));
}

static void test_clock_policy() {
    using namespace clock_policy;
    Policy p{{600000000, 2800000000u}, {400000000, 950000000}, {}};
    p.start({});
    assert(p.requested.arm == 2800000000u && p.requested.v3d == 950000000);
    assert(!Policy::throttled(false, 81999) && Policy::throttled(false, 82000));
    assert(Policy::throttled(true, 72001) && !Policy::throttled(true, 72000));
    assert(p.limits(true).arm == 2400000000u && p.limits(true).v3d == 800000000);
    p.update({2700, 0});
    assert(p.writes(true, true, true, true).arm == 0);
    assert(p.writes(true, true, true, true).v3d == 800000000);
    assert(p.writes(false, false, true, false).arm == 2700000000u);
    assert(p.writes(false, false, true, false).v3d == 0);
    assert(p.limits(false).v3d == 950000000);
    p.update({1, 650});
    assert(p.limits(true).arm == 600000000 && p.limits(true).v3d == 650000000);
    p.update({UINT32_MAX, UINT32_MAX});
    assert(p.requested.arm == 2800000000u && p.requested.v3d == 950000000);
    p.start({1800, 780});
    assert(p.limits(true).arm == 1800000000u && p.limits(true).v3d == 780000000);
    Policy missing{};
    missing.start({});
    assert(!missing.requested.arm && !missing.requested.v3d);
    assert(missing.v3d.from_mhz(UINT32_MAX) == UINT32_MAX);
}

static void test_heat() {
    using namespace clock_policy;
    constexpr uint32_t low_voltage = 1, capped = 2, throttled = 4, happened = 0xf0000;
    // What thermalmonitord hands on: 1 is fair, 2 is fair too, 3 is serious.
    static_assert(uint32_t(Heat::nominal) == 0 && uint32_t(Heat::fair) == 1 && uint32_t(Heat::serious) == 3);
    assert(heat(false, 0, 79999) == Heat::nominal && heat(false, 0, 86000) == Heat::nominal);
    // The firmware slows the CPU from 80 °C and the GPU too from 85 °C.
    assert(heat(false, capped, 80000) == Heat::fair && heat(false, throttled, 84999) == Heat::fair);
    assert(heat(false, throttled, 85000) == Heat::serious && heat(true, capped, 85000) == Heat::serious);
    // Pectin's own limit stays on down to 72 °C.
    assert(heat(true, 0, 72001) == Heat::fair && heat(true, 0, 86000) == Heat::fair);
    // The firmware also slows both below 4.63 V, and remembers what happened.
    assert(heat(false, low_voltage | capped | throttled, 79999) == Heat::nominal);
    assert(heat(false, happened, 86000) == Heat::nominal && heat(false, low_voltage, 86000) == Heat::nominal);
}

int main() {
    test_clock_policy();
    test_heat();
    queries();
    framebuffers();
    selection();
    power();
    puts("PASS VideoCore property sizes, display selection, framebuffer negotiation, EDID and clocks");
}

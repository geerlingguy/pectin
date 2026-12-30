/* Host ASan/UBSan tests for pwrbtn_bcm2712.hpp: PWR_GPIO decoding, HID encoding (checked
 * against the 26B131 AppleVirtualPlatformButtons constants), boot-arg parsing, and the debounce /
 * edge state machine driven by simulated 20 ms polling of a bouncing contact. */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include <vector>

#include "pwrbtn_bcm2712.hpp"

using namespace pectin::pwrbtn;

namespace {

struct Ev {
    Edge e;
    uint64_t at_us;
};

/* Simulated line: returns pressed(t) from a list of [start,end) pressed intervals in microseconds. */
struct Line {
    std::vector<std::pair<uint64_t, uint64_t>> pressed;
    bool at(uint64_t t) const {
        for (auto &iv : pressed)
            if (t >= iv.first && t < iv.second) return true;
        return false;
    }
};

std::vector<Ev> run(const Line &line, uint64_t until_us, uint32_t poll_ms = kDefaultPollMs,
                    uint32_t debounce_ms = kDefaultDebounceMs, uint64_t t0 = 1000000ULL) {
    Debouncer d;
    d.reset(static_cast<uint64_t>(debounce_ms) * 1000ULL);
    std::vector<Ev> out;
    for (uint64_t t = t0; t <= until_us; t += poll_ms * 1000ULL) {
        uint64_t edge = 0;
        const Edge e = d.step(line.at(t), t, &edge);
        if (e != Edge::None) out.push_back({e, edge});
    }
    return out;
}

void test_hw_constants() {
    assert(kGioBase == 0x107d508500ULL);
    assert(gio_reg(0, kGioRegData) == 0x04u && gio_reg(0, kGioRegIodir) == 0x08u);
    assert(gio_reg(1, kGioRegData) == 0x24u);
    assert(kPwrGpioBank == 0u && kPwrGpioBit == (1u << 20));
    /* active low: bit 20 clear = pressed */
    assert(level_is_pressed(0x00000000u));
    assert(!level_is_pressed(0x00100000u));
    assert(level_is_pressed(0xffefffffu));
    assert(line_is_input(0x00100000u) && !line_is_input(0xffefffffu));
    assert(!bus_reads_valid(0xffffffffu, 0xffffffffu));
    assert(bus_reads_valid(0xffffffffu, 0x00100000u));
    /* pinctrl field positions (pinctrl-bcm2712.c GPIO_REGS for gpio20) */
    assert(kPin20C0.mux_off == 0x08u && kPin20C0.mux_shift == 16u);
    assert(kPin20C0.pull_off == 0x20u && kPin20C0.pull_shift == 24u);
    assert(kPin20D0.mux_off == 0x04u && kPin20D0.mux_shift == 16u);
    assert(kPin20D0.pull_off == 0x14u && kPin20D0.pull_shift == 4u);
    assert(pin_fsel(kPin20C0, 0x000a0000u) == 0xau);
    assert(pin_pull(kPin20D0, 0x00000020u) == 2u);
}

void test_hid_encoding() {
    /* AppleVirtualPlatformButtons (26B131): getPrimaryUsagePage -> 0xc, getPrimaryUsage -> 0x1,
     * _pressPowerButton -> IOHIDEvent::keyboardEvent(ts, 0xc, 0x30, 1, 0), release value 0. */
    assert(kHidPageConsumer == 0x0Cu && kHidUsageConsumerControl == 0x01u && kHidUsagePower == 0x30u);
    const HidKeyEvent d = power_key_event(true), u = power_key_event(false);
    assert(d.page == 0x0Cu && d.usage == 0x30u && d.down);
    assert(u.page == 0x0Cu && u.usage == 0x30u && !u.down);
    /* copyEvent: keyboard type only; a matching event must be Consumer/Power. */
    assert(kHidEventTypeKeyboard == 3u && kHidFieldKeyboardUsagePage == 0x30000u && kHidFieldKeyboardUsage == 0x30001u);
    assert(copy_event_matches(3u, false, 0u, 0u));
    assert(copy_event_matches(3u, true, 0x0Cu, 0x30u));
    assert(!copy_event_matches(3u, true, 0x0Cu, 0xE9u));
    assert(!copy_event_matches(3u, true, 0x07u, 0x30u));
    assert(!copy_event_matches(1u, false, 0u, 0u));
}

void test_bootargs() {
    assert(parse_mode(false, 0) == Mode::On);
    assert(parse_mode(true, 0) == Mode::Off);
    assert(parse_mode(true, 1) == Mode::On);
    assert(parse_mode(true, 2) == Mode::Observe);
    assert(parse_mode(true, 7) == Mode::On);
    assert(clamp_u32(false, 0, 50u, 10u, 200u) == 50u);
    assert(clamp_u32(true, 3, 50u, 10u, 200u) == 10u);
    assert(clamp_u32(true, -5, 50u, 10u, 200u) == 10u);
    assert(clamp_u32(true, 999, 50u, 10u, 200u) == 200u);
    assert(clamp_u32(true, 80, 50u, 10u, 200u) == 80u);
}

constexpr uint64_t ms(uint64_t v) { return v * 1000ULL; }

void test_clean_short_press() {
    Line l{{{ms(2000), ms(2200)}}};
    auto ev = run(l, ms(4000));
    assert(ev.size() == 2);
    assert(ev[0].e == Edge::Press && ev[1].e == Edge::Release);
    /* edge time = first sample at the new level (2000 ms is on the 20 ms grid starting at 1000 ms) */
    assert(ev[0].at_us == ms(2000) && ev[1].at_us == ms(2200));
}

void test_bounce_is_filtered() {
    /* 3 ms bounce pulses around a real 300 ms press: still exactly one press/release pair. */
    Line l;
    for (uint64_t t = ms(1990); t < ms(2010); t += ms(4)) l.pressed.push_back({t, t + ms(2)});
    l.pressed.push_back({ms(2010), ms(2310)});
    for (uint64_t t = ms(2310); t < ms(2330); t += ms(4)) l.pressed.push_back({t + ms(1), t + ms(3)});
    Debouncer d;
    d.reset(ms(kDefaultDebounceMs));
    std::vector<Ev> ev;
    for (uint64_t t = ms(1000); t <= ms(4000); t += ms(1)) { /* 1 kHz sampling sees every bounce */
        uint64_t edge = 0;
        const Edge e = d.step(l.at(t), t, &edge);
        if (e != Edge::None) ev.push_back({e, edge});
    }
    assert(ev.size() == 2 && ev[0].e == Edge::Press && ev[1].e == Edge::Release);
    assert(ev[0].at_us == ms(2010));
}

void test_glitch_shorter_than_debounce_ignored() {
    Line l{{{ms(2000), ms(2040)}}}; /* 40 ms < 50 ms */
    auto ev = run(l, ms(4000));
    assert(ev.empty());
}

void test_long_hold_single_pair() {
    Line l{{{ms(2000), ms(12000)}}}; /* 10 s hold: one press, one release, nothing in between */
    auto ev = run(l, ms(14000));
    assert(ev.size() == 2 && ev[0].e == Edge::Press && ev[1].e == Edge::Release);
    PressStats s;
    for (auto &e : ev) s.on_edge(e.e, e.at_us);
    assert(s.presses == 1u && s.last_hold_ms == 10000u);
}

void test_held_at_boot_not_reported() {
    /* Pressed from before the driver starts until 3 s: no events (never seen released before). */
    Line l{{{0, ms(3000)}}};
    auto ev = run(l, ms(5000));
    assert(ev.empty());
    /* A later real press is reported. */
    l.pressed.push_back({ms(6000), ms(6500)});
    ev = run(l, ms(8000));
    assert(ev.size() == 2 && ev[0].at_us == ms(6000));
}

void test_stuck_low_never_arms() {
    Line l{{{0, ms(100000)}}};
    assert(run(l, ms(99000)).empty());
}

void test_double_press() {
    Line l{{{ms(2000), ms(2150)}, {ms(2300), ms(2450)}}};
    auto ev = run(l, ms(4000));
    assert(ev.size() == 4);
    assert(ev[0].e == Edge::Press && ev[1].e == Edge::Release && ev[2].e == Edge::Press && ev[3].e == Edge::Release);
}

void test_poll_and_debounce_ranges() {
    /* Every allowed poll period reports a press of debounce + 2 * poll exactly once, for every
     * phase of the press against the polling grid. */
    for (uint32_t poll = kMinPollMs; poll <= kMaxPollMs; ++poll) {
        const uint64_t len = ms(kDefaultDebounceMs + 2u * poll);
        for (uint64_t phase = 0; phase < ms(poll); phase += 1000ULL) {
            Line l{{{ms(2000) + phase, ms(2000) + phase + len}}};
            auto ev = run(l, ms(4000), poll);
            assert(ev.size() == 2 && ev[0].e == Edge::Press && ev[1].e == Edge::Release);
        }
    }
    /* Release edges alternate with presses for any debounce in range. */
    for (uint32_t deb = kMinDebounceMs; deb <= kMaxDebounceMs; deb += 10) {
        Line l{{{ms(2000), ms(2600)}, {ms(3000), ms(3700)}}};
        auto ev = run(l, ms(6000), 5u, deb);
        assert(ev.size() == 4);
        for (size_t i = 0; i < ev.size(); ++i) assert(ev[i].e == ((i % 2) ? Edge::Release : Edge::Press));
    }
}

void test_loginwindow_windows() {
    /* Hold durations as macOS sees them (edge-to-edge): a 1.6 s hold must not be shortened below
     * loginwindow's 1.5 s shutdown-UI threshold, a 0.5 s tap stays above its 0.35 s debounce. */
    for (uint64_t hold : {500ULL, 1600ULL}) {
        Line l{{{ms(2000), ms(2000 + hold)}}};
        auto ev = run(l, ms(6000));
        assert(ev.size() == 2);
        assert(ev[1].at_us - ev[0].at_us == ms(hold));
    }
}

/* Presses that ended a sleep, sampled as poll_tick does from the first tick after the wake. */
std::vector<Edge> wake_with(uint64_t held_ms) {
    Debouncer d;
    d.reset(ms(kDefaultDebounceMs));
    uint64_t t = 0, at = 0;
    for (; !d.armed; t += ms(kDefaultPollMs)) d.step(false, t, &at);
    WakePress wake;
    std::vector<Edge> out;
    const uint64_t begin = t;
    for (; t < begin + ms(1000); t += ms(kDefaultPollMs)) {
        const bool pressed = t < begin + ms(held_ms);
        const Edge e = d.step(pressed, t, &at);
        if (e != Edge::None) out.push_back(e);
        if (wake.missed(t == begin, pressed, e)) out.insert(out.end(), {Edge::Press, Edge::Release});
    }
    return out;
}

void test_wake_press() {
    /* Over before the first sample, over before the debounce ends, and still held: one press each. */
    const std::vector<Edge> once{Edge::Press, Edge::Release};
    for (uint64_t held = 0; held <= 600; held += 5) assert(wake_with(held) == once);
    /* Without a wake, a line that stays released reports nothing. */
    WakePress wake;
    assert(!wake.missed(false, false, Edge::None) && !wake.missed(false, true, Edge::None));
}

/* The driver as it runs: an interrupt starts the timer, which samples until the line has settled. */
std::vector<Edge> run_interrupts(const Line &line, uint64_t until_us, EdgeSelect sel) {
    Debouncer d;
    d.reset(ms(kDefaultDebounceMs));
    std::vector<Edge> out;
    uint64_t next = ms(kDefaultPollMs), at = 0;
    bool was = line.at(0);
    for (uint64_t t = 0; t <= until_us; t += ms(1)) {
        const bool now = line.at(t);
        const bool rising = was && !now; /* active low: letting go raises the line */
        if (now != was && ((sel.ei & kPwrGpioBit) || rising == ((sel.ec & kPwrGpioBit) != 0u))) next = t + ms(1);
        was = now;
        if (t != next) continue;
        const Edge e = d.step(line.at(t), t, &at);
        if (e != Edge::None) out.push_back(e);
        if (!d.settled()) next = t + ms(kDefaultPollMs);
    }
    return out;
}

void test_interrupts() {
    const std::vector<Edge> once{Edge::Press, Edge::Release};
    const EdgeSelect both = both_edges({0u, 0xffffffffu});
    assert(both.ei == kPwrGpioBit && both.ec == ~kPwrGpioBit); /* other lines keep their setting */
    for (uint64_t hold : {100ULL, 304ULL, 1595ULL, 10000ULL})
        assert(run_interrupts(Line{{{ms(2000), ms(2000 + hold)}}}, ms(14000), both) == once);
    /* Held: the press is reported before the release. */
    assert(run_interrupts(Line{{{ms(2000), ms(9000)}}}, ms(3000), both) == std::vector<Edge>{Edge::Press});
    assert(run_interrupts(Line{{{ms(2000), ms(2300)}, {ms(2600), ms(2900)}}}, ms(5000), both).size() == 4);
    /* What the driver did before: with only the rising edge, a press of any length got lost. */
    assert(run_interrupts(Line{{{ms(2000), ms(3595)}}}, ms(14000), {0u, kPwrGpioBit}).empty());
}

}  // namespace

int main() {
    test_hw_constants();
    test_hid_encoding();
    test_bootargs();
    test_clean_short_press();
    test_bounce_is_filtered();
    test_glitch_shorter_than_debounce_ignored();
    test_long_hold_single_pair();
    test_held_at_boot_not_reported();
    test_stuck_low_never_arms();
    test_double_press();
    test_poll_and_debounce_ranges();
    test_loginwindow_windows();
    test_wake_press();
    test_interrupts();
    printf("pwrbtn host tests: 14/14 passed\n");
    return 0;
}

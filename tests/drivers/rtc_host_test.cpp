/* Host ASan/UBSan unit tests for Raspberry Pi 5 DA9091 PMIC RTC protocol, epoch
 * filtering (1970/2026/Y2038+/2106), battery voltage telemetry formatting, and
 * write-back rate-limiting logic (rtc_bcm2712.hpp).
 */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "pmic_clock.hpp"

using namespace pectin::rtc;

namespace {

void test_mailbox_framing() {
    /* Verify register indices match raspberrypi/linux drivers/rtc/rtc-rpi.c */
    assert(kMboxTagGetRtcReg == 0x00030087u);
    assert(kMboxTagSetRtcReg == 0x00038087u);
    assert(kRegTime == 0u);
    assert(kRegAlarm == 1u);
    assert(kRegAlarmPending == 2u);
    assert(kRegAlarmEnable == 3u);
    assert(kRegBbatChgVolts == 4u);
    assert(kRegBbatChgVoltsMin == 5u);
    assert(kRegBbatChgVoltsMax == 6u);
    assert(kRegBbatVolts == 7u);

    for (uint32_t r = 0u; r <= 7u; ++r) {
        assert(is_valid_reg_id(r));
    }
    assert(!is_valid_reg_id(8u));
    assert(!is_valid_reg_id(0xFFFFFFFFu));

    /* GET_RTC_REG request layout */
    uint32_t req[kMboxRtcWords] = {};
    build_get_rtc_reg_request(kRegTime, req);
    assert(req[0] == 32u);
    assert(req[1] == 0u);
    assert(req[2] == 0x00030087u);
    assert(req[3] == 8u);
    assert(req[4] == 8u);
    assert(req[5] == kRegTime);
    assert(req[6] == 0u);
    assert(req[7] == 0u);

    /* Valid GET response (epoch = 1796842731 from live Pi 5 boot14), testing 8-byte,
     * 4-byte (0x80000004, real Pi 5 firmware), and 0-byte BIT(31)-only response words. */
    uint32_t resp[kMboxRtcWords] = {
        32u, 0x80000000u, 0x00030087u, 8u, 0x80000008u, kRegTime, 1796842731u, 0u,
    };
    uint32_t val = 0u;
    assert(parse_get_rtc_reg_response(resp, val));
    assert(val == 1796842731u);

    /* Real Pi 5 VideoCore firmware returns resp_word = 0x80000004 (4 bytes) with value in req[6] */
    resp[4] = 0x80000004u;
    val = 0u;
    assert(parse_get_rtc_reg_response(resp, val));
    assert(val == 1796842731u);

    /* Also accept 0x80000000 (BIT(31) set, matching Linux rpi_firmware_property) */
    resp[4] = 0x80000000u;
    val = 0u;
    assert(parse_get_rtc_reg_response(resp, val));
    assert(val == 1796842731u);
    resp[4] = 0x80000008u;

    /* GET response with post-Y2038 unsigned 32-bit epoch */
    resp[6] = 0x90000000u;
    assert(parse_get_rtc_reg_response(resp, val));
    assert(val == 0x90000000u);

    /* Reject null, overall error, missing resp bit, wrong tag, short buf */
    assert(!parse_get_rtc_reg_response(nullptr, val));

    uint32_t bad[kMboxRtcWords];
    memcpy(bad, resp, sizeof(bad));
    bad[1] = 0x80000001u; /* firmware error */
    assert(!parse_get_rtc_reg_response(bad, val));

    memcpy(bad, resp, sizeof(bad));
    bad[4] = 8u; /* missing BIT(31) */
    assert(!parse_get_rtc_reg_response(bad, val));

    memcpy(bad, resp, sizeof(bad));
    bad[4] = 0u; /* unprocessed tag */
    assert(!parse_get_rtc_reg_response(bad, val));

    memcpy(bad, resp, sizeof(bad));
    bad[2] = 0x00038087u; /* wrong tag */
    assert(!parse_get_rtc_reg_response(bad, val));

    memcpy(bad, resp, sizeof(bad));
    bad[0] = 28u; /* short packet */
    assert(!parse_get_rtc_reg_response(bad, val));

    /* SET_RTC_REG request layout & response parsing */
    build_set_rtc_reg_request(kRegTime, 1796842731u, req);
    assert(req[0] == 32u);
    assert(req[1] == 0u);
    assert(req[2] == 0x00038087u);
    assert(req[3] == 8u);
    assert(req[4] == 8u);
    assert(req[5] == kRegTime);
    assert(req[6] == 1796842731u);
    assert(req[7] == 0u);

    uint32_t set_resp[kMboxRtcWords] = {
        32u, 0x80000000u, 0x00038087u, 8u, 0x80000008u, kRegTime, 1796842731u, 0u,
    };
    assert(parse_set_rtc_reg_response(set_resp));

    /* Firmware may also acknowledge SET with 0-byte payload length */
    set_resp[4] = 0x80000000u;
    assert(parse_set_rtc_reg_response(set_resp));

    /* Reject failed SET responses */
    assert(!parse_set_rtc_reg_response(nullptr));
    set_resp[4] = 8u; /* missing BIT(31) */
    assert(!parse_set_rtc_reg_response(set_resp));
    set_resp[4] = 0x80000008u;
    set_resp[1] = 0x80000001u;
    assert(!parse_set_rtc_reg_response(set_resp));
    set_resp[1] = 0x80000000u;
    set_resp[2] = 0x00030087u;
    assert(!parse_set_rtc_reg_response(set_resp));
}

void test_epoch_filtering_and_y2038() {
    /* Uninitialized / power-lost timestamps (1970..2023) must be rejected */
    assert(!is_valid_epoch_u32(0u));
    assert(!is_valid_epoch_u32(11u));             /* actual boot14 cold-boot value */
    assert(!is_valid_epoch_u32(86400u));          /* 1970-01-02 */
    assert(!is_valid_epoch_u32(1704067199u));     /* 2023-12-31T23:59:59Z */
    assert(!is_valid_epoch_u32(0xFFFFFFFFu));     /* all-ones bus-fault sentinel */

    /* Valid 2024..2106 timestamps including across Y2038 signed int32 boundary */
    assert(is_valid_epoch_u32(1704067200u));      /* 2024-01-01T00:00:00Z */
    assert(is_valid_epoch_u32(1796842731u));      /* 2026-12-09T19:58:51Z */
    assert(is_valid_epoch_u32(0x7FFFFFFFu));      /* 2038-01-19T03:14:07Z */
    assert(is_valid_epoch_u32(0x80000000u));      /* 2038-01-19T03:14:08Z (post-Y2038!) */
    assert(is_valid_epoch_u32(2500000000u));      /* 2049-03-22 */
    assert(is_valid_epoch_u32(0xFFFFFFFEu));      /* 2106-02-07T06:28:14Z */

    /* Signed 64-bit GMT sanitization (no Y2038 sign-extension/truncation bug) */
    uint32_t out = 0u;
    assert(!sanitize_signed_epoch(-1LL, out));
    assert(!sanitize_signed_epoch(-1796842731LL, out));
    assert(!sanitize_signed_epoch(0LL, out));
    assert(!sanitize_signed_epoch(11LL, out));
    assert(!sanitize_signed_epoch(0xFFFFFFFFLL, out));
    assert(!sanitize_signed_epoch(0x100000000LL, out));

    assert(sanitize_signed_epoch(1796842731LL, out) && out == 1796842731u);
    assert(sanitize_signed_epoch(0x80000000LL, out) && out == 0x80000000u);
    assert(sanitize_signed_epoch(0xFFFFFFFELL, out) && out == 0xFFFFFFFEu);

    /* Returning post-Y2038 u32 via 64-bit LP64 long stays positive */
    const int64_t gmt_2049 = static_cast<int64_t>(static_cast<uint64_t>(2500000000u));
    assert(gmt_2049 == 2500000000LL);
    assert(gmt_2049 > 0);

    /* UTC (secs, nsecs) sub-second rounding and edge cases */
    assert(sanitize_utc_epoch(1796842731ULL, 0u, out) && out == 1796842731u);
    assert(sanitize_utc_epoch(1796842731ULL, 499999999u, out) && out == 1796842731u);
    assert(sanitize_utc_epoch(1796842731ULL, 500000000u, out) && out == 1796842732u);
    assert(sanitize_utc_epoch(1796842731ULL, 999999999u, out) && out == 1796842732u);
    assert(sanitize_utc_epoch(0x80000000ULL, 750000000u, out) && out == 0x80000001u);

    /* Rounding across ceiling 0xFFFFFFFE + 500ms -> 0xFFFFFFFF must be rejected */
    assert(!sanitize_utc_epoch(0xFFFFFFFEULL, 500000000u, out));
    assert(sanitize_utc_epoch(0xFFFFFFFEULL, 499999999u, out) && out == 0xFFFFFFFEu);
    assert(!sanitize_utc_epoch(UINT64_MAX, 500000000u, out));
    /* Bogus nsecs >= 1e9 does not cause spurious +1 */
    assert(sanitize_utc_epoch(1796842731ULL, 1000000000u, out) && out == 1796842731u);
}

void test_battery_telemetry_formatting() {
    /* Overflow-free microvolts -> millivolts rounding */
    assert(uv_to_mv(0u) == 0u);
    assert(uv_to_mv(499u) == 0u);
    assert(uv_to_mv(500u) == 1u);
    assert(uv_to_mv(3012499u) == 3012u);
    assert(uv_to_mv(3012500u) == 3013u);
    assert(uv_to_mv(0xFFFFFFFFu) == 4294967u);

    char buf[64];
    format_voltage_mv(false, 3000000u, buf, sizeof(buf));
    assert(strcmp(buf, "n/a") == 0);
    format_voltage_mv(true, 0u, buf, sizeof(buf));
    assert(strcmp(buf, "0mV") == 0);
    format_voltage_mv(true, 3012400u, buf, sizeof(buf));
    assert(strcmp(buf, "3012mV") == 0);

    /* Backup battery present (e.g. ML2020 coin cell at 3.012V, trickle charge 3.000V) */
    BatteryTelemetry present{};
    present.bbat_ok = true;
    present.chg_ok = true;
    present.bbat_uv = 3012400u;
    present.chg_uv = 3000000u;
    assert(is_battery_present(present));
    format_battery_summary(present, buf, sizeof(buf));
    assert(strcmp(buf, "bbat=3012mV(present) chg=3000mV") == 0);

    /* No backup battery (like boot14.txt: 0uV / 0uV) */
    BatteryTelemetry absent{};
    absent.bbat_ok = true;
    absent.chg_ok = true;
    absent.bbat_uv = 0u;
    absent.chg_uv = 0u;
    assert(!is_battery_present(absent));
    format_battery_summary(absent, buf, sizeof(buf));
    assert(strcmp(buf, "bbat=0mV(absent) chg=0mV") == 0);

    /* Unreadable mailbox telemetry */
    BatteryTelemetry unavail{};
    assert(!is_battery_present(unavail));
    format_battery_summary(unavail, buf, sizeof(buf));
    assert(strcmp(buf, "bbat=n/a chg=n/a") == 0);

    /* Boundary check for presence threshold (999mV absent vs 1000mV present) */
    BatteryTelemetry edge{};
    edge.bbat_ok = true;
    edge.bbat_uv = 999400u; /* 999 mV */
    assert(!is_battery_present(edge));
    edge.bbat_uv = 1000000u; /* 1000 mV */
    assert(is_battery_present(edge));

    /* Tiny buffer truncation must never overflow (ASan verified) and always NUL-terminate */
    char tiny[8];
    memset(tiny, 'X', sizeof(tiny));
    const size_t len = format_battery_summary(present, tiny, sizeof(tiny));
    assert(len == 7u);
    assert(tiny[7] == '\0');
    assert(strcmp(tiny, "bbat=30") == 0);

    char one[1] = {'Z'};
    assert(format_voltage_mv(true, 3000000u, one, 1u) == 0u);
    assert(one[0] == '\0');
    assert(format_battery_summary(present, nullptr, 10u) == 0u);
    assert(format_battery_summary(present, one, 0u) == 0u);
}

void test_write_limiter() {
    WriteLimiter lim{};
    uint32_t out = 0u;

    /* Bogus initial timestamps are rejected without arming limiter */
    assert(lim.evaluate_utc(0ULL, 0u, 1000000ULL, out) == WriteDecision::kRejectInvalid);
    assert(lim.evaluate_utc(11ULL, 0u, 1000000ULL, out) == WriteDecision::kRejectInvalid);
    assert(lim.evaluate_gmt(-5LL, 1000000ULL, out) == WriteDecision::kRejectInvalid);
    assert(lim.evaluate_utc(0xFFFFFFFFULL, 0u, 1000000ULL, out) == WriteDecision::kRejectInvalid);
    assert(!lim.has_written);

    /* First valid NTP write goes through immediately */
    const uint64_t t0 = 10'000'000ULL; /* 10 s uptime */
    assert(lim.evaluate_utc(1796842731ULL, 200000000u, t0, out) == WriteDecision::kWrite);
    assert(out == 1796842731u);

    /* If hardware write fails, record_write is NOT called -> immediate retry still writes */
    assert(lim.evaluate_utc(1796842731ULL, 200000000u, t0 + 100000ULL, out) == WriteDecision::kWrite);

    /* Record successful write */
    lim.record_write(out, t0);

    /* Rapid duplicate or +/-1 s drift within 5 s window is debounced */
    assert(lim.evaluate_utc(1796842731ULL, 0u, t0 + 200'000ULL, out) == WriteDecision::kDebounced);
    assert(lim.evaluate_utc(1796842732ULL, 0u, t0 + 200'000ULL, out) == WriteDecision::kDebounced);
    /* After 2 s elapsed, predicted hardware RTC is 1796842733 -> 1796842732..1796842734 debounced */
    assert(lim.evaluate_utc(1796842732ULL, 0u, t0 + 2'000'000ULL, out) == WriteDecision::kDebounced);
    assert(lim.evaluate_utc(1796842733ULL, 0u, t0 + 2'000'000ULL, out) == WriteDecision::kDebounced);
    assert(lim.evaluate_utc(1796842734ULL, 0u, t0 + 2'000'000ULL, out) == WriteDecision::kDebounced);

    /* A real >= 2 s step (forward or backward) inside 5 s window writes immediately */
    assert(lim.evaluate_utc(1796842735ULL, 0u, t0 + 2'000'000ULL, out) == WriteDecision::kWrite);
    assert(out == 1796842735u);
    assert(lim.evaluate_utc(1796842731ULL, 0u, t0 + 2'000'000ULL, out) == WriteDecision::kWrite);
    assert(out == 1796842731u);

    /* Once >= 5 s debounce window passes, even a 0 s / 1 s adjustment persists */
    const uint64_t t1 = t0 + kWriteDebounceUs;
    assert(lim.evaluate_utc(1796842736ULL, 0u, t1, out) == WriteDecision::kWrite);
    assert(out == 1796842736u);
    lim.record_write(out, t1);

    /* Post-Y2038 step via evaluate_gmt works cleanly */
    assert(lim.evaluate_gmt(2500000000LL, t1 + 100'000ULL, out) == WriteDecision::kWrite);
    assert(out == 2500000000u);
    lim.record_write(out, t1 + 100'000ULL);
    assert(lim.evaluate_gmt(2500000000LL, t1 + 200'000ULL, out) == WriteDecision::kDebounced);

    /* Non-advancing / backward uptime edge case does not underflow */
    assert(lim.evaluate_gmt(2500000000LL, t1, out) == WriteDecision::kDebounced);
    assert(lim.evaluate_gmt(2500000010LL, t1, out) == WriteDecision::kWrite);

    /* Bogus write after valid write is still rejected */
    assert(lim.evaluate_utc(11ULL, 0u, t1 + 10'000'000ULL, out) == WriteDecision::kRejectInvalid);
}

struct TestFirmware {
    static inline uint32_t registers[8]{};
    static inline unsigned reads{}, writes{}, missing{}, refused{};
    static inline bool fail{};
    static bool get(unsigned reg, uint32_t &out) {
        assert(reg < 8);
        ++reads;
        if (missing & (1u << reg)) return false;
        out = registers[reg];
        return true;
    }
    static bool set(unsigned reg, uint32_t value) {
        assert(reg <= kRegBbatChgVolts);
        ++writes;
        if (fail || (refused & (1u << reg))) return false;
        if (reg == kRegAlarmEnable && value) assert(!registers[kRegAlarmPending]);
        registers[reg] = reg == kRegAlarmPending ? 0 : value; // writing one clears it
        return true;
    }
};

void test_clock() {
    using F = TestFirmware;
    Clock<F> clock;
    F::missing = 1u << kRegTime;
    auto state = clock.inspect();
    assert(!state.time.readable && state.time.seconds() == 0 && F::reads == 1);
    F::missing = (1u << kRegBbatChgVoltsMax) | (1u << kRegAlarmEnable);
    F::registers[kRegBbatVolts] = 3000000;
    state = clock.inspect();
    assert(state.time.readable && !state.time.valid());
    assert(is_battery_present(state.battery) && !state.battery.chg_range_ok && !state.alarm_known);

    uint32_t written = 1;
    constexpr uint32_t future = 2500000000;
    assert(clock.update(uint64_t(-1L), 0, 0, written) == Change::invalid && F::writes == 0);
    F::fail = true;
    assert(clock.update(future, 500000000, 10, written) == Change::failed);
    assert(written == 1 && F::writes == 1);
    F::fail = false;
    assert(clock.update(future, 500000000, 11, written) == Change::stored);
    assert(written == future + 1 && clock.sample().seconds() == written);
    assert(clock.update(future, 0, 12, written) == Change::deferred && F::writes == 2);
    F::missing = 0;
    F::registers[kRegAlarmEnable] = 1;
    state = clock.inspect();
    assert(state.time.valid() && state.alarm_known && state.alarm == 1 && state.battery.chg_range_ok);
    F::registers[kRegAlarmEnable] = 0;
    assert(clock.inspect().alarm == 0);

    // Charging follows config.txt, and an unchanged value is not rewritten.
    const auto before = F::writes;
    assert(clock.charge(3000000) && F::writes == before + 1);
    assert(clock.inspect().battery.chg_uv == 3000000);
    assert(clock.charge(3000000) && F::writes == before + 1);
    assert(clock.charge(0) && F::registers[kRegBbatChgVolts] == 0 && F::writes == before + 2);
    F::fail = true;
    assert(!clock.charge(3000000));
    F::fail = false;
}

// One start of the Pi as rtc_bcm2712.cpp runs it: the monotonic clock and its offset.
struct Session {
    using F = TestFirmware;
    Clock<F> clock;
    uint64_t base = 0, up = 0;
    int64_t offset = 0;

    Session() {
        const auto time = clock.sample();
        if (!time.valid()) return;
        const auto start = clock.start(time);
        base = uint64_t{time.raw} - start;
        offset = start * int64_t{1000000};
    }
    uint64_t monotonic() const { return base + up; }
    int64_t calendar() const { return offset / 1000000 + int64_t(monotonic()); }
    void run(uint32_t seconds) {
        up += seconds;
        F::registers[kRegTime] += seconds;
    }
    void set(uint32_t now) {
        uint32_t written = 0;
        offset = offset::from_calendar(now, 0, monotonic() * 1000000);
        assert(clock.update(now, 0, up * 1000000, written) != Change::invalid);
        clock.save_start(offset);
    }
};

// XNU learns how long the board slept from what this clock gained on
// mach_absolute_time since the last wake (clock_wakeup_calendar_legacy).
void test_sleep() {
    constexpr uint64_t hz = 54000000, start = 7 * hz + 12345;
    const Monotonic clock{500000000, start};
    uint64_t ticks = start, slept = 0, last = 0;
    const auto run = [&](uint64_t ms) { ticks += ms * hz / 1000; };
    const auto gain = [&] { return clock.usecs(ticks, hz) - (ticks - slept) * 1000000 / hz; };
    assert(clock.usecs(ticks, hz) == 500000000);
    last = gain();
    constexpr uint64_t sleeps[] = {30800, 0, 60000, 8 * 3600000};
    for (const uint64_t ms : sleeps) {
        run(1500);
        ticks += ms * hz / 1000;
        slept += ms * hz / 1000;
        run(20);
        const uint64_t asleep = gain() - last;
        assert(asleep + 2 >= ms * 1000 && asleep <= ms * 1000 + 2);
        last = gain();
    }
    // Microseconds stay exact after years, where ticks times a million would overflow.
    assert((Monotonic{0, 0}.usecs(hz * 400000000 + 27, hz)) == 400000000000000);
    assert((Monotonic{0, 0}.usecs(hz * 400000000 + 54, hz)) == 400000000000001);
}

// timed adds its own offset to the monotonic clock, so between two starts the
// clock may only move by the time that passed.
void test_starts() {
    using F = TestFirmware;
    constexpr uint32_t now = 1798168540;
    const auto restart = [](const Session &last) {
        F::registers[kRegTime] += 20;
        Session next;
        assert(next.monotonic() == last.monotonic() + 20 && next.offset == last.offset);
        assert(next.calendar() == last.calendar() + 20);
        return next;
    };
    const auto power_loss = [] {
        F::registers[kRegTime] = F::registers[kRegAlarm] = F::registers[kRegAlarmEnable] = 0;
    };

    // A clock that kept its time, but no start: it counts from 2024.
    power_loss();
    F::registers[kRegTime] = now;
    Session first;
    assert(first.calendar() == now && first.monotonic() == now - kMinValidEpoch);
    first.run(100);
    restart(first);

    // Power loss, time learned after 346 seconds, then two restarts.
    power_loss();
    Session lost;
    assert(lost.monotonic() == 0 && lost.offset == 0);
    lost.run(346);
    lost.set(now);
    assert(lost.calendar() == now && F::registers[kRegAlarm] == now - 346 - kMinValidEpoch);
    lost.run(30000);
    auto second = restart(lost);
    second.run(60);

    // The network corrects a clock that is three years ahead.
    auto ahead = restart(second);
    ahead.set(now - 94101340);
    assert(ahead.calendar() == now - 94101340);
    ahead.run(10);
    restart(ahead);

    // Power loss without the time being learned: both starts count from zero.
    power_loss();
    Session none;
    none.run(50);
    assert(Session().monotonic() == 0 && F::registers[kRegAlarm] == 0);

    // An alarm of another system is neither used nor changed.
    F::registers[kRegTime] = now;
    F::registers[kRegAlarm] = now - 5;
    F::registers[kRegAlarmEnable] = 1;
    Session other;
    assert(other.monotonic() == now - kMinValidEpoch);
    other.set(now + 100);
    assert(F::registers[kRegAlarm] == now - 5);
    // Nor is its time taken for a start once the alarm is off.
    F::registers[kRegAlarmEnable] = 0;
    assert(Session().monotonic() == now + 100 - kMinValidEpoch);

    // A start after the present time is no start.
    F::registers[kRegAlarm] = now + 200 - kMinValidEpoch;
    assert(Session().monotonic() == now + 100 - kMinValidEpoch);

    // An unchanged start is not rewritten, and a register that does not keep it is reported.
    using C = Clock<F>;
    assert(C::save_start(int64_t{now} * 1000000));
    const auto writes = F::writes;
    assert(C::save_start(int64_t{now} * 1000000 - 400000) && F::writes == writes);
    F::fail = true;
    assert(!C::save_start(int64_t{now + 2} * 1000000));
    F::fail = false;
    assert(!C::save_start(0) && !C::save_start(-5000000));
}

void test_power_date() {
    constexpr PowerDate date{2026, 12, 28, 13, 24, 59, 0, {}};
    static_assert(date.epoch() == 1798464299);
    static_assert(PowerDate{2028, 2, 29, 0, 0, 0, 0, {}}.epoch() == 1835395200);
    static_assert(PowerDate{2024, 1, 1, 0, 0, 0, 0, {}}.epoch() == kMinValidEpoch);
    // powerd cancels a start with zeros.
    static_assert(PowerDate{}.epoch() == 0);
    static_assert(PowerDate{2026, 13, 1, 0, 0, 0, 0, {}}.epoch() == 0);
    static_assert(PowerDate{2026, 1, 1, 24, 0, 0, 0, {}}.epoch() == 0);
    static_assert(PowerDate{2107, 1, 1, 0, 0, 0, 0, {}}.epoch() == 0);
}

// The startup drive and a board that turns off with an alarm and on again.
void test_scheduled_start() {
    using F = TestFirmware;
    using C = Clock<F>;
    constexpr uint32_t now = 1798460000, start = now - 90000;
    Parked drive{};
    bool writable = true;
    const auto park = [&](const Parked &parked) {
        assert(F::registers[kRegAlarmEnable] == 0);
        if (writable) drive = parked;
        return writable;
    };
    const auto running = [&] {
        F::refused = 0;
        F::registers[kRegTime] = now;
        F::registers[kRegAlarm] = start - kMinValidEpoch;
        F::registers[kRegAlarmEnable] = F::registers[kRegAlarmPending] = 0;
        writable = true;
    };
    const auto shut_down = [&](uint32_t when) { return C::set_alarm(when, start * int64_t{1000000}, park); };
    const auto turn_on = [&](uint32_t at) {
        F::registers[kRegTime] = at;
        return C::end_alarm(C::sample(), drive);
    };
    const auto resumed = [&] {
        return F::registers[kRegAlarm] == start - kMinValidEpoch && F::registers[kRegAlarmEnable] == 0 &&
               !C::holds_alarm() && C::start(C::sample()) == start;
    };

    // The alarm turns the board on, and the clock's start is back afterwards.
    running();
    assert(shut_down(now + 120) == Alarm::set);
    assert(F::registers[kRegAlarm] == now + 120 && F::registers[kRegAlarmEnable] == 1 && C::holds_alarm());
    assert(turn_on(now + 125) == start && resumed());

    // An alarm that went off earlier, as after Raspberry Pi OS, is cleared before a new one is set.
    running();
    F::registers[kRegAlarmPending] = 1;
    assert(shut_down(now + 120) == Alarm::set && F::registers[kRegAlarmPending] == 0);
    F::registers[kRegAlarmPending] = 1; // it went off
    assert(turn_on(now + 125) == start && resumed() && F::registers[kRegAlarmPending] == 0);

    // Someone turns the board on before: the alarm is off again.
    running();
    assert(shut_down(now + 7200) == Alarm::set);
    assert(turn_on(now + 60) == start && resumed());

    // A later schedule replaces an old copy, which fits no other alarm.
    const Parked old = drive;
    running();
    assert(shut_down(now + 9000) == Alarm::set);
    assert(C::end_alarm(C::sample(), old) == 0 && F::registers[kRegAlarm] == now + 9000);
    assert(turn_on(now + 9005) == start && resumed());

    // An alarm of Raspberry Pi OS is not taken for one of these.
    F::registers[kRegAlarm] = now + 20000;
    F::registers[kRegAlarmEnable] = 1;
    assert(turn_on(now + 9100) == 0 && F::registers[kRegAlarm] == now + 20000 && F::registers[kRegAlarmEnable] == 1);

    // Power lost while off, without a clock battery: no time, no alarm.
    running();
    assert(shut_down(now + 7200) == Alarm::set);
    F::registers[kRegAlarm] = F::registers[kRegAlarmEnable] = 0;
    assert(!C::holds_alarm() && turn_on(3) == 0 && F::registers[kRegAlarm] == 0);

    // A time that has passed, or that the register cannot tell from a start.
    running();
    const auto writes = F::writes;
    const Parked before = drive;
    assert(shut_down(now) == Alarm::past && shut_down(now - 1) == Alarm::past);
    assert(shut_down(0u - kMinValidEpoch) == Alarm::past);
    assert(F::writes == writes && drive.alarm == before.alarm && resumed());

    // Without a copy on the drive the register keeps the start.
    writable = false;
    assert(shut_down(now + 60) == Alarm::unsaved && F::writes == writes && resumed());

    // The firmware takes the time but not the alarm, or stops while giving the register back.
    running();
    F::refused = 1u << kRegAlarmEnable;
    assert(shut_down(now + 60) == Alarm::failed);
    F::refused = 0;
    assert(turn_on(now + 30) == start && resumed());
    running();
    assert(shut_down(now + 60) == Alarm::set);
    F::refused = 1u << kRegAlarm;
    assert(turn_on(now + 65) == start && C::holds_alarm());
    F::refused = 0;
    assert(turn_on(now + 95) == start && resumed());
}

// The values timed wrote on a Mac: the offset plus kern.monotonicclock_usecs is the calendar.
void test_calendar_offset() {
    constexpr uint64_t monotonic = 24658550877227u;
    constexpr int64_t mac = 1773151932419403;
    static_assert(offset::from_calendar(1797810483, 296630000, monotonic) == mac);

    uint64_t seconds = 0;
    uint32_t ns = 1;
    assert(offset::to_calendar(mac, monotonic, seconds, ns));
    assert(seconds == 1797810483 && ns == 296630000);

    // A monotonic clock that restarted at boot gives a larger offset for the same time.
    const int64_t pi = offset::from_calendar(1797810015, 0, 127205230);
    assert(pi == 1797809887794770);
    assert(offset::to_calendar(pi, 127205230 + 2500000, seconds, ns) && seconds == 1797810017 && ns == 500000000);

    assert(!offset::to_calendar(-2, 1, seconds, ns));
    assert(offset::to_calendar(-1, 1, seconds, ns) && seconds == 0 && ns == 0);
}

}  // namespace

int main() {
    test_mailbox_framing();
    test_epoch_filtering_and_y2038();
    test_battery_telemetry_formatting();
    test_write_limiter();
    test_clock();
    test_calendar_offset();
    test_starts();
    test_sleep();
    test_power_date();
    test_scheduled_start();
    printf("[RTC-TEST] PASS: all Pi 5 hardware RTC framing, epoch/Y2038, battery, and write-back tests passed!\n");
    return 0;
}

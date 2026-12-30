#pragma once

#include "rtc_bcm2712.hpp"

namespace pectin::rtc {

// IOPMCalendarStruct: when macOS asks for a start, in UTC. All zero cancels it.
struct PowerDate {
    uint32_t year;
    uint8_t month, day, hour, minute, second, selector;
    uint8_t padding[2];

    // Zero for no date, and for one the clock cannot hold.
    constexpr uint32_t epoch() const noexcept {
        if (year < 2024 || year > 2106 || month < 1 || month > 12 || day < 1 || day > 31 ||
            hour > 23 || minute > 59 || second > 59) return 0;
        const uint32_t y = year - (month < 3), m = (month + 9u) % 12u;
        const uint64_t days = uint64_t{365} * y + y / 4 - y / 100 + y / 400 + (153 * m + 2) / 5 + day - 1 - 719468;
        const uint64_t seconds = days * 86400 + hour * 3600u + minute * 60u + second;
        return is_valid_epoch_u64(seconds) ? static_cast<uint32_t>(seconds) : 0;
    }
};
static_assert(sizeof(PowerDate) == 12);

// The clock's start while an alarm has its register, and the alarm it made room for.
struct Parked {
    uint32_t alarm{};
    uint32_t start{};
};

// Firmware reports a whole number of seconds. An unreadable PMIC and an
// uninitialised clock both yield zero to IORTC, but only the latter has
// a sample worth publishing to the registry.
struct Sample {
    uint32_t raw{};
    bool readable{};

    constexpr bool valid() const noexcept { return readable && is_valid_epoch_u32(raw); }
    constexpr uint32_t seconds() const noexcept { return valid() ? raw : 0; }
};

struct Snapshot {
    Sample time;
    BatteryTelemetry battery;
    bool alarm_known{};
    uint32_t alarm{};
};

enum class Change { invalid, deferred, stored, failed };
enum class Alarm { past, unsaved, failed, set };

// timed keeps the calendar as kern.monotonicclock_usecs plus the offset in
// kern.monotoniclock_offset_usecs, which Apple's clocks provide and store.
namespace offset {

inline constexpr uint64_t kUsecPerSec = 1000000u;

constexpr int64_t from_calendar(uint64_t seconds, uint32_t ns, uint64_t monotonic_usecs) noexcept {
    return static_cast<int64_t>(seconds * kUsecPerSec + ns / 1000u - monotonic_usecs);
}

// False for a calendar time before 1970.
constexpr bool to_calendar(int64_t offset_usecs, uint64_t monotonic_usecs,
                           uint64_t &seconds, uint32_t &ns) noexcept {
    const int64_t usecs = offset_usecs + static_cast<int64_t>(monotonic_usecs);
    if (usecs < 0) return false;
    seconds = static_cast<uint64_t>(usecs) / kUsecPerSec;
    ns = static_cast<uint32_t>(static_cast<uint64_t>(usecs) % kUsecPerSec) * 1000u;
    return true;
}

} // namespace offset

// Counts on from a base with the timer's hardware counter. That keeps running while
// the board sleeps, as XNU expects: on waking it takes the growth of this clock over
// mach_absolute_time for the time asleep, and mach_continuous_time only follows then.
struct Monotonic {
    uint64_t base_usecs{};
    uint64_t start{};

    constexpr uint64_t usecs(uint64_t ticks, uint64_t frequency) const noexcept {
        const uint64_t passed = ticks - start;
        return base_usecs + passed / frequency * offset::kUsecPerSec +
               passed % frequency * offset::kUsecPerSec / frequency;
    }
};

// The service serialises writes. A failed mailbox operation must leave
// the previous successful time and timestamp intact for the next retry.
template<class Firmware>
class Clock {
    WriteLimiter history{};

    static bool alarm_free() noexcept {
        uint32_t enabled = 0;
        return Firmware::get(kRegAlarmEnable, enabled) && !(enabled & 1);
    }

    // Distances from 2024 wrap below zero for a start before it, down to 1970.
    static constexpr bool is_alarm_time(uint32_t value) noexcept {
        return value >= kMinValidEpoch && value < 0u - kMinValidEpoch;
    }

    static constexpr int64_t start_of(int64_t offset_usecs) noexcept {
        return (offset_usecs + 500000) / static_cast<int64_t>(offset::kUsecPerSec);
    }

public:
    static Sample sample() noexcept {
        Sample value{};
        value.readable = Firmware::get(kRegTime, value.raw);
        return value;
    }

    static Snapshot inspect() noexcept {
        Snapshot state{};
        state.time = sample();
        if (!state.time.readable) return state;
        auto &b = state.battery;
        b.bbat_ok = Firmware::get(kRegBbatVolts, b.bbat_uv);
        b.chg_ok = Firmware::get(kRegBbatChgVolts, b.chg_uv);
        const bool low = Firmware::get(kRegBbatChgVoltsMin, b.chg_min_uv);
        const bool high = Firmware::get(kRegBbatChgVoltsMax, b.chg_max_uv);
        b.chg_range_ok = low && high;
        state.alarm_known = Firmware::get(kRegAlarmEnable, state.alarm);
        return state;
    }

    // config.txt sets this with dtparam=rtc_bbat_vchg, in microvolts.
    // Zero turns the backup battery charger off.
    static bool charge(uint32_t microvolts) noexcept {
        uint32_t current = 0;
        if (Firmware::get(kRegBbatChgVolts, current) && current == microvolts) return true;
        return Firmware::set(kRegBbatChgVolts, microvolts);
    }

    // The calendar time at which the monotonic clock stood at zero. A Mac keeps
    // it in a register next to its clock. The DA9091 has none, so it takes the
    // place of the alarm time, which lasts exactly as long as the clock does.
    // It is stored as the distance from 2024. An alarm set by another system
    // lies between 2024 and 2052, which no saved distance can.
    static uint32_t start(const Sample &time) noexcept {
        uint32_t saved = 0;
        if (!time.valid() || !alarm_free() || !Firmware::get(kRegAlarm, saved) || is_alarm_time(saved))
            return kMinValidEpoch;
        const uint32_t start = kMinValidEpoch + saved;
        return start <= time.raw ? start : kMinValidEpoch;
    }

    // Saves the start that belongs to an offset. An unchanged one is not
    // rewritten, and an enabled alarm belongs to another system.
    static bool save_start(int64_t offset_usecs) noexcept {
        const int64_t start = start_of(offset_usecs);
        if (start <= 0 || start > int64_t{kMaxValidEpoch} || !alarm_free()) return false;
        const uint32_t distance = static_cast<uint32_t>(start) - kMinValidEpoch;
        if (is_alarm_time(distance)) return false;
        uint32_t saved = 0;
        if (Firmware::get(kRegAlarm, saved) && saved == distance) return true;
        return Firmware::set(kRegAlarm, distance) && Firmware::get(kRegAlarm, saved) && saved == distance;
    }

    // Has the board turn on at a time. The alarm takes the register from the
    // clock's start, so without a copy of that start no alarm is set.
    template<class Park>
    static Alarm set_alarm(uint32_t when, int64_t offset_usecs, Park park) noexcept {
        const auto now = sample();
        if (!now.valid() || when <= now.raw || !is_alarm_time(when)) return Alarm::past;
        const int64_t start = start_of(offset_usecs);
        if (start <= 0 || start > int64_t{now.raw}) return Alarm::unsaved;
        if (!park(Parked{when, static_cast<uint32_t>(start)})) return Alarm::unsaved;
        uint32_t held = 0, enabled = 0;
        // An alarm that already went off may still be marked, also one of another system.
        return Firmware::set(kRegAlarmPending, 1) &&
                       Firmware::set(kRegAlarm, when) && Firmware::set(kRegAlarmEnable, 1) &&
                       Firmware::get(kRegAlarm, held) && held == when &&
                       Firmware::get(kRegAlarmEnable, enabled) && (enabled & 1)
                   ? Alarm::set : Alarm::failed;
    }

    static bool holds_alarm() noexcept {
        uint32_t held = 0;
        return Firmware::get(kRegAlarm, held) && is_alarm_time(held);
    }

    // Takes the register back from an alarm that set_alarm() set, whether it
    // turned the board on or not. Zero if the copy belongs to another alarm.
    static uint32_t end_alarm(const Sample &time, const Parked &parked) noexcept {
        uint32_t held = 0;
        if (!time.valid() || !holds_alarm() || !Firmware::get(kRegAlarm, held) || held != parked.alarm ||
            parked.start == 0 || parked.start > time.raw) return 0;
        // Until the start is back in the register, the copy still matches it.
        if (Firmware::set(kRegAlarmEnable, 0) && Firmware::set(kRegAlarmPending, 1))
            save_start(static_cast<int64_t>(parked.start * offset::kUsecPerSec));
        return parked.start;
    }

    Change update(uint64_t seconds, uint32_t ns, uint64_t now, uint32_t &written) noexcept {
        uint32_t epoch = 0;
        switch (history.evaluate_utc(seconds, ns, now, epoch)) {
        case WriteDecision::kRejectInvalid: return Change::invalid;
        case WriteDecision::kDebounced: return Change::deferred;
        case WriteDecision::kWrite: break;
        }
        if (!Firmware::set(kRegTime, epoch)) return Change::failed;
        history.record_write(epoch, now);
        written = epoch;
        return Change::stored;
    }
};

} // namespace pectin::rtc

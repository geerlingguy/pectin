// SPDX-License-Identifier: MIT
#pragma once
#include "checked_clocks.hpp"
#include "clock_demand.hpp"
#include "hdmi_access.hpp"
#include "hvs_plane.hpp"
#include "paired_start.hpp"
#include "receiver_gate.hpp"

namespace pectin::hdmi_kms::native {

static constexpr clock_demand::Tier bvb_tiers[] = {
    {148'500'000, 75'000'000},
    {297'000'000, 150'000'000},
    {600'000'000, 300'000'000},
};
static constexpr clock_demand::Policy demand_policy{
    clock_demand::Aggregate::peak, {101, 100}, {101, 100}, 120'000'000, bvb_tiers, 3
};
static constexpr checked_clocks::Ids clock_ids{
    mbox::kClkM2mc, mbox::kClkPixelBvb, mbox::kClkDisp
};

enum class ClockPeer : uint8_t { untracked, native, firmware, paired };

struct ClockBus {
    uint32_t target_hz;
    ClockPeer peer;
    uint32_t peer_hz;
    uint32_t minimum_hz[3]{}; // M2MC, PIXEL_BVB, DISP

    static constexpr unsigned index(uint32_t id) noexcept {
        return id == clock_ids.first ? 0 : id == clock_ids.second ? 1 : 2;
    }

    bool maximum(uint32_t id, uint32_t* hz) noexcept {
        return mbox::get_max_clock_rate(id, hz);
    }

    bool rate(uint32_t id, uint32_t hz, uint32_t* returned) noexcept {
        return mbox::set_clock_rate(id, hz, 0, returned);
    }

    bool enable(uint32_t id) noexcept {
        return mbox::set_clock_state(id, 1);
    }

    bool reserve_firmware() noexcept {
        constexpr uint32_t ids[]{clock_ids.first, clock_ids.second, clock_ids.third};
        for (auto id : ids) {
            uint32_t hz{};
            if (!mbox::get_clock_rate(id, &hz) || !hz) return false;
            minimum_hz[index(id)] = hz;
        }
        return true;
    }

    // Keep the shared clock stages out of line to fit the kernel image.
    [[gnu::noinline]] checked_clocks::Prepared prepare() noexcept {
        auto& floor = minimum_hz;
        if (peer == ClockPeer::paired || peer == ClockPeer::native) {
            // With a live native peer only its reservation is binding.
            // Paired takeover must cover both before either may start.
            const auto need = clock_demand::peak<demand_policy>(
                peer_hz, peer == ClockPeer::paired ? target_hz : 0u);
            floor[0] = need.scaled_hz;
            floor[1] = need.tier_hz;
        }
        return checked_clocks::prepare(clock_ids, {floor[0], floor[1], floor[2]}, *this,
            [&](uint32_t m2mc, uint32_t disp) noexcept {
                const auto need = clock_demand::peak<demand_policy>(
                    target_hz, peer_hz, m2mc);
                uint32_t hz[3]{};
                hz[0] = need.limited_scaled_hz;
                hz[1] = need.tier_hz;
                hz[2] = disp >= 500'000'000 ? disp : 0u;
                if (peer == ClockPeer::firmware)
                    for (unsigned i = 0; i < 3; ++i)
                        if (hz[i] < floor[i]) hz[i] = floor[i];
                return checked_clocks::Rates{hz[0], hz[1], hz[2]};
            });
    }

    [[gnu::noinline]] bool apply(const checked_clocks::Prepared& plan) noexcept {
        return checked_clocks::apply(plan, *this).outcome == checked_clocks::Outcome::complete;
    }
};

static uint64_t storage_bytes(const BootTarget& target) noexcept {
    return uint64_t{target.stride} * target.timing.height;
}

static bool prepare_output(uint32_t port, const BootTarget& target,
                           board_mode::Values& values) noexcept {
    // The encoder projects high address bits, pitch and list position.
    // Reject any loss before asking it to build the hardware image.
    constexpr auto& layout = scanout_image::descriptor;
    constexpr uint64_t limit = (uint64_t{layout.high_mask} + 1) << 32;
    if (target.stride > layout.pitch_mask || target.address >= limit ||
        storage_bytes(target) > limit - target.address ||
        target.slot >= scanout_image::capacity || !scanout_image::fits(target.slot))
        return false;

    const auto& t = target.timing;
    const bool capable = target.hdmi && target.scdc;
    if (!display_guard::permits(t.link_hz(), 0, capable)) return false;
    constexpr auto profiles = sizeof(calc::kLaneProfiles) / sizeof(calc::kLaneProfiles[0]);
    return board_mode::prepare({
        calc::raster_input(t), target.address, target.stride, port, target.slot,
        display::hvs::context, profiles, t.link_hz(), t.vic, state.chip == 0x54, target.hdmi, capable,
        t.hdr_peak != 0
    }, values);
}

static bool separate(const BootTarget& a, const BootTarget& b) noexcept {
    constexpr auto& words = scanout_image::descriptor.words;
    constexpr auto count = sizeof(words) / sizeof(words[0]);
    return (a.slot + count <= b.slot || b.slot + count <= a.slot) &&
           (a.address + storage_bytes(a) <= b.address || b.address + storage_bytes(b) <= a.address);
}

static bool retire_output(uint32_t port, ModeSetResult& out) noexcept {
    const bool stopped = stop_output(port);
    out.waits.record(ModeWaits::valve_stop, stopped);
    return stopped;
}

class Session {
    hdmi_access::Guard lock;

public:
    bool read_boot_u32(const char* key, uint32_t& value) const noexcept {
        return lock && kpi_PE_parse_boot_argn(key, &value, sizeof(value));
    }

    Session& bank() noexcept { return *this; }

    bool query(bool enable) const noexcept {
        if (!lock || !enable) return false;
        if (!state.chip) {
            auto& hvs = state.regions.shared().hvs;
            constexpr auto range = bcm2712_resources::hvs;
            if (!hvs.valid() && (!hvs.map(range.base, range.size) || !hvs.valid()))
                return false;
            state.chip = static_cast<uint8_t>(hvs.rd32(0));
        }
        return (state.chip == 0x53 || state.chip == 0x54) &&
               state.regions.acquire_shared(DisplaySilicon::bcm2712);
    }

    bool request(bool enable, uint32_t port) const noexcept {
        return port < 2 && query(enable) &&
               state.regions.acquire(DisplaySilicon::bcm2712, port);
    }

    bool stop(uint32_t port) const noexcept { return stop_output(port); }

    bool apply(uint32_t port, const mbox::EdidTiming& t, uint64_t address, uint32_t stride,
               uint32_t slot, bool hdmi, bool scdc, ModeSetResult& out,
               void (*before_program)() noexcept) const noexcept {
        board_mode::Values values{};
        if (!prepare_output(port, {t, address, stride, slot, hdmi, scdc}, values))
            return false;

        const auto other = port ^ 1u;
        const auto peer = state.firmware[other] ? ClockPeer::firmware :
                          state.rate[other] ? ClockPeer::native : ClockPeer::untracked;
        ClockBus bus{t.link_hz(), peer, state.rate[other]};
        if (peer == ClockPeer::firmware && !bus.reserve_firmware()) return false;
        const auto plan = bus.prepare();
        if (!plan.ready()) return false;

        if (before_program) before_program();
        if (retire_output(port, out) && bus.apply(plan))
            start_output(port, t, hdmi, values, out);
        return true;
    }
};

} // namespace pectin::hdmi_kms::native

namespace pectin::hdmi_kms {
static native::Session acquire_display_manager() noexcept { return {}; }
} // namespace pectin::hdmi_kms

#include "hdmi_kms_entrypoints.inc"

namespace pectin::hdmi_kms {

void retain_firmware_clocks() noexcept {
    // Serialized boot, before exposing either port to modesetting.
    native::state.firmware[0] = native::state.firmware[1] = true;
}

void receiver_detached(uint32_t port) noexcept {
    hdmi_access::Guard lock;
    if (lock && port < 2) native::state.sinks[port].detach();
}

bool offer_scrambling(uint32_t port) noexcept {
    hdmi_access::Guard lock;
    return lock && port < 2 && native::state.sinks[port].again(mbox::scdc_write, kpi_IOSleep).success;
}

bool set_boot_pair(uint32_t primary, const BootTarget (&targets)[2],
                   ModeSetResult (&results)[2]) noexcept {
    using namespace native;
    auto scope = acquire_display_manager();
    mem_zero(results, sizeof(results));
    if (primary >= 2 || !scope.query(display_boot_enabled(scope)) ||
        (state.chip != 0x53 && state.chip != 0x54) ||
        !state.firmware[0] || !state.firmware[1])
        return false;

    board_mode::Values values[2]{};
    for (unsigned i = 0; i < 2; ++i) {
        const auto& t = targets[i];
        if (t.stride != ((t.timing.width * 4u + 63u) & ~63u) ||
            !scope.request(true, primary ^ i) || !prepare_output(primary ^ i, t, values[i]))
            return false;
    }
    if (!separate(targets[0], targets[1])) return false;

    const auto a = targets[0].timing.link_hz();
    const auto b = targets[1].timing.link_hz();
    ClockBus bus{a, ClockPeer::paired, b};
    const auto plan = bus.prepare();
    const auto result = paired_start::run(plan.ready(),
        [&](unsigned i) noexcept { return retire_output(primary ^ i, results[i]); },
        [&]() noexcept { return bus.apply(plan); },
        [&](unsigned i) noexcept {
            start_output(primary ^ i, targets[i].timing, targets[i].hdmi, values[i], results[i]);
            return results[i].ok;
        });

    if (result != paired_start::Result::complete)
        results[0].ok = results[1].ok = false;
    return result != paired_start::Result::rejected;
}

} // namespace pectin::hdmi_kms

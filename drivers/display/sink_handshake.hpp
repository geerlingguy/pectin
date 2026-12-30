// SPDX-License-Identifier: MIT
#pragma once

#include "tmds_link.hpp"

namespace pectin {

struct SinkPhase {
    uint32_t writes;
    bool success;
};

// One serialized controller per port. Supply a synchronous writer bound to
// tmds_link::scdc_address and a millisecond pause. Only transport ACK is known.
class SinkHandshake {
public:
    constexpr explicit SinkHandshake(uint32_t port) noexcept : port_(port) {}

    [[nodiscard]] bool pending() const noexcept { return pending_; }
    [[nodiscard]] bool needs_clear() const noexcept { return clear_; }
    // High requires a successful live write. Ordinary can complete without I/O.
    [[nodiscard]] bool completed() const noexcept { return completed_; }

    // Only on attachment change. Never apply the old sink's clear to a new one.
    void detach() noexcept { pending_ = clear_ = completed_ = false; }

    [[nodiscard]] SinkPhase prepare(uint64_t rate, bool high_supported,
                                    auto&& write, auto&& pause) noexcept {
        const auto mode = tmds_link::classify(rate);
        if (mode == tmds_link::Rate::ordinary)
            return retire(write, pause);
        if (mode != tmds_link::Rate::high || !high_supported)
            return {0, false};

        clear_ = pending_ = true;
        completed_ = false;
        return transfer(tmds_link::high_config, 3, 6, write, pause);
    }

    [[nodiscard]] SinkPhase live(auto&& write, auto&& pause) noexcept {
        if (!pending_)
            return {0, false};
        pending_ = false;
        const auto result = transfer(tmds_link::high_config, 6, 12, write, pause);
        completed_ = result.success;
        return result;
    }

    // After a live() without an answer: a receiver in standby takes a while to wake up.
    [[nodiscard]] SinkPhase again(auto&& write, auto&& pause) noexcept {
        if (!clear_ || completed_)
            return {0, completed_};
        const auto result = transfer(tmds_link::high_config, 1, 0, write, pause);
        completed_ = result.success;
        return result;
    }

    [[nodiscard]] SinkPhase retire(auto&& write, auto&& pause) noexcept {
        pending_ = false;
        const auto result = clear_ ? transfer(tmds_link::ordinary_config, 3, 6, write, pause)
                                   : SinkPhase{0, true};
        clear_ = !result.success;
        completed_ = result.success;
        return result;
    }

private:
    const uint32_t port_;
    bool pending_{}, clear_{}, completed_{};

    SinkPhase transfer(uint8_t value, uint32_t limit, uint32_t step,
                       auto& write, auto& pause) const noexcept {
        for (uint32_t n = 1; ; ++n) {
            if (write(port_, tmds_link::config_offset, value))
                return {n, true};
            if (n == limit)
                return {n, false};
            pause(n * step);
        }
    }
};

} // namespace pectin

#pragma once
#include <stdint.h>
#include "display_bcm2712.hpp"

namespace pectin::display {

// Only the display's presentation lock may update this history. A rejected
// transfer never got as far as the GPU. It cannot change either buffer or
// repair an earlier loss. Once submitted, even a failed copy can leave pixels.
struct ConversionHistory {
    PresentationStats stats{};
    bool invalid = true;
    bool early_swap = false;

    // The periodic stats reader runs on the sensor thread. It must not
    // wait on a transfer holding present_lock. Each total stands alone.
    PresentationStats snapshot() const noexcept {
        return {__atomic_load_n(&stats.rejected, __ATOMIC_RELAXED),
                __atomic_load_n(&stats.copies, __ATOMIC_RELAXED),
                __atomic_load_n(&stats.failures, __ATOMIC_RELAXED),
                __atomic_load_n(&stats.expired, __ATOMIC_RELAXED),
                __atomic_load_n(&stats.superseded, __ATOMIC_RELAXED),
                __atomic_load_n(&stats.early, __ATOMIC_RELAXED),
                __atomic_load_n(&stats.early_superseded, __ATOMIC_RELAXED),
                __atomic_load_n(&stats.other_held, __ATOMIC_RELAXED),
                stats.rejection.snapshot()};
    }

    void reject_before_acquire(uint64_t present, CopyTiming waits, uint64_t elapsed) noexcept {
        __atomic_fetch_add(&stats.rejection.before_acquire, 1ULL, __ATOMIC_RELAXED);
        stats.rejection.record(CopyResult::NoConversion, present, 0, waits, elapsed);
        copy_attempt(true);
    }

    void held_swap(bool drawing_same_surface) noexcept {
        if (drawing_same_surface) {
            early_swap = true;
            __atomic_fetch_add(&stats.early, 1ULL, __ATOMIC_RELAXED);
        } else {
            __atomic_fetch_add(&stats.other_held, 1ULL, __ATOMIC_RELAXED);
        }
    }

    void supersede() noexcept {
        if (early_swap) __atomic_fetch_add(&stats.early_superseded, 1ULL, __ATOMIC_RELAXED);
        __atomic_fetch_add(&stats.superseded, 1ULL, __ATOMIC_RELAXED);
    }

    void copy_attempt(bool rejected) noexcept {
        if (rejected) __atomic_fetch_add(&stats.rejected, 1ULL, __ATOMIC_RELAXED);
        else {
            __atomic_fetch_add(&stats.copies, 1ULL, __ATOMIC_RELAXED);
            invalid = true;
        }
    }

    void failed() noexcept {
        __atomic_fetch_add(&stats.failures, 1ULL, __ATOMIC_RELAXED);
        invalid = true;
    }

    void expire() noexcept {
        __atomic_fetch_add(&stats.expired, 1ULL, __ATOMIC_RELAXED);
        invalid = true;
    }

    bool acquire() noexcept {
        early_swap = false;
        const bool redraw = invalid;
        invalid = false;
        return redraw;
    }
};

// How long to sleep while an armed display list is not active yet. The HVS
// reports the end of a frame and switches lists shortly after that, without
// an event of its own. A check at the interrupt is too early, and waiting for
// the next one would lose a whole frame. After an interrupt, look again in
// short steps until the vertical blank must be over.
struct FlipWait {
    static constexpr uint32_t step_us = 200, steps = 10;
    static constexpr uint64_t frame_us = 20000;
    uint32_t left = 0;

    uint64_t sleep_us(uint64_t remaining) const noexcept {
        const uint64_t cap = left ? step_us : frame_us;
        return remaining < cap ? remaining : cap;
    }

    void woke(bool interrupt) noexcept {
        if (interrupt) left = steps;
        else if (left) --left;
    }
};

// The framebuffer client serializes begin, submit, poll and cancellation.
// These are submission receipts. Hardware scanout has a separate lifetime.
// Each new request ages the history, including requests later cancelled.
struct SwapReceipts {
    uint32_t issued, accepted;
    uint16_t history;
    bool open;

    uint32_t begin() noexcept {
        if (open) return 0;
        if (++issued == 0) {
            issued = 1;
            accepted = history = 0;
        } else {
            history = static_cast<uint16_t>(history << 1);
        }
        open = true;
        return issued;
    }

    bool claim(uint64_t ticket) noexcept {
        if (!open || ticket != issued) return false;
        open = false;
        return true;
    }

    void cancel_all() noexcept { open = false; }

    // The client may begin another swap while this one is being presented.
    void complete(uint32_t ticket) noexcept {
        if (!ticket || ticket > issued) return;
        if (ticket > accepted) accepted = ticket;
        const uint32_t age = issued - ticket;
        if (age < 16) history = static_cast<uint16_t>(history | (1u << age));
    }

    bool ready(uint64_t ticket, uint64_t mode) const noexcept {
        if (!ticket || ticket > issued || mode > UINT32_MAX) return false;
        if (mode != 0x80000000ULL && mode != 0x80000001ULL) return ticket == accepted;
        const uint32_t age = issued - static_cast<uint32_t>(ticket);
        return age < 16 && (history & (1u << age));
    }
};

// Pictures that WindowServer's driver has recorded but not drawn yet. Their
// swap can arrive first. It is accepted, and carried out when the driver
// closes the picture's ticket.
struct AwaitedSwaps {
    static constexpr uint32_t limit = 8;
    struct { uint32_t ticket, surface; bool swapped; } pictures[limit];
    uint32_t count, issued;

    // 0: no room, the driver has to draw before WindowServer can go on.
    uint32_t open(uint32_t surface) noexcept {
        if (!surface || count == limit) return 0;
        if (++issued == 0) issued = 1;
        pictures[count++] = {issued, surface, false};
        return issued;
    }

    // A swap shows the newest picture of its surface.
    bool defer(uint32_t surface) noexcept {
        for (uint32_t i = count; i-- > 0;) {
            if (pictures[i].surface != surface) continue;
            pictures[i].swapped = true;
            return true;
        }
        return false;
    }

    bool waiting(uint32_t ticket) const noexcept {
        for (uint32_t i = 0; i < count; ++i)
            if (pictures[i].ticket == ticket) return pictures[i].swapped;
        return false;
    }

    // The picture is in place, or will never be. Was its swap waiting?
    bool close(uint32_t ticket, bool &swapped) noexcept {
        for (uint32_t i = 0; i < count; ++i) {
            if (pictures[i].ticket != ticket) continue;
            swapped = pictures[i].swapped;
            for (--count; i < count; ++i) pictures[i] = pictures[i + 1];
            return true;
        }
        return false;
    }
};

} // namespace pectin::display

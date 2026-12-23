#pragma once
/* Raspberry Pi 5 (BCM2712) HDMI Display / IOBootFramebuffer bring-up. */

#include <stdint.h>
#include "transfer.hpp"

namespace pectin {
struct IOMemoryDescriptor;
}

struct addon_scanout;

namespace pectin::display {

struct FramebufferDesc {
    uint64_t phys_addr;
    uint32_t width;
    uint32_t height;
    uint32_t stride;
    uint32_t size;
};

struct BootHdmiScanout {
    FramebufferDesc fb;
    uint32_t firmware_index;
    uint32_t firmware_id;
};

/* Boot snapshot indexed by HDMI port. The capture precedes firmware
 * reconfiguration and cannot be used as a live framebuffer lease. */
bool boot_hdmi_scanout(uint32_t port, BootHdmiScanout &out) noexcept;

// WindowServer negotiates the display-directed hardware present path on its V3D connection.
int32_t enable_dual_presentation(void *task, uintptr_t owner) noexcept;
bool owns_dual_presentation(void *task, uintptr_t owner) noexcept;
bool owns_dual_presentation(uintptr_t owner) noexcept;
void release_dual_presentation(uintptr_t owner) noexcept;

bool register_display() noexcept;
const FramebufferDesc &active_fb() noexcept;
uint32_t fb_generation() noexcept;
/* Consistent copy of the scanout framebuffer; returns its generation, which changes whenever an
 * HDMI hot-plug moves the framebuffer or changes its size (the V3D client then maps it again). */
uint32_t fb_snapshot(FramebufferDesc &out, uint32_t display = 0u) noexcept;
bool fb_is_dram(uint32_t display = 0u) noexcept;
IOMemoryDescriptor *retain_fb_memory(uint32_t display = 0u) noexcept;

/* Tear-free scanout (two framebuffers flipped at frame start on the HVS6 display list). */
enum class ScanoutResult : uint32_t { kOk = 0, kUnavailable, kBusy, kBadState };
// One output. Observations are collected on normal buffer reuse,
// so the final outstanding flip may have no observation yet.
struct PresentationStats {
    uint64_t rejected, copies, failures, expired, superseded;
    uint64_t early, early_superseded, other_held;
    RejectionStats rejection;
};

struct ScanoutStats {
    uint64_t armed, confirmed, uncertain;
    PresentationStats presentation;

    // One outstanding flip at most. Cursor-only list changes and
    // resets with no outstanding flip must not advance any counter.
    void settle(bool observed = false) noexcept {
        if (armed == confirmed + uncertain) return;
        if (observed) ++confirmed;
        else ++uncertain;
    }

    void arm() noexcept {
        settle();
        ++armed;
    }
};
ScanoutStats scanout_stats(uint32_t display) noexcept;

struct ScanoutBuffer {
    uint32_t index;   /* buffer to render the next frame into (not scanned out) */
    uint32_t front;   /* buffer scanned out */
    uint64_t phys;    /* physical address of `index` */
    uint32_t size;    /* stride * height */
};
/* Waits (up to timeout_us) until the previous flip has been taken over by the display. */
ScanoutResult scanout_acquire(uintptr_t owner, uint64_t timeout_us, ScanoutBuffer &out) noexcept;
/* Shows buffer `index` from the next frame start on. */
ScanoutResult scanout_flip(uintptr_t owner, uint32_t index, uint32_t *out_frame) noexcept;
/* Owner closed: its last frame goes back to buffer 0, which is scanned out again. */
void scanout_release(uintptr_t owner) noexcept;
/* The display (0 or 1) that a surface's next picture goes to. 2: not known, or it cannot be drawn there directly. */
uint32_t direct_display(void *task, uintptr_t owner, uint32_t sid) noexcept;
/* draw a surface's picture straight into that display's back buffer; its swap then only flips */
ScanoutResult direct_acquire(void *task, uintptr_t owner, uint32_t display, uint32_t sid, uint32_t width,
                             uint32_t height, uint32_t pitch, ScanoutBuffer &out, bool &lost) noexcept;
void direct_forget(uint32_t sid) noexcept;
/* A picture that the driver draws later. 0: its swap cannot be held back. */
uint32_t awaited_open(void *task, uintptr_t owner, uint32_t sid) noexcept;
/* Has its swap come? */
bool awaited_swapped(void *task, uintptr_t owner, uint32_t ticket) noexcept;
/* It is drawn or given up. Carries out a swap that came in the meantime. */
bool awaited_close(void *task, uintptr_t owner, uint32_t sid, uint32_t ticket, int32_t &swap) noexcept;
bool direct_finish(void *task, uintptr_t owner, uint32_t display, uint32_t sid, uint32_t index, bool drawn, uint64_t seqno) noexcept;
/* the GPU queue: job 'seqno' is over. A picture swapped before that is shown now. */
void direct_job_done(uint64_t seqno, bool ok) noexcept;
IOMemoryDescriptor *retain_scanout_memory(uint32_t index, uint32_t display = 0u) noexcept;

/* The primary output for an add-on (addon_slot.h): its picture and cursor as scanned out now. */
bool addon_view(addon_scanout &out) noexcept;
/* The hidden buffer, for an add-on that writes a picture back. Shown with scanout_flip(), given up with
 * scanout_release(). Never waits. kUnavailable: no monitor; kBadState: the last flip is still pending;
 * kBusy: there is no second buffer, WindowServer uses it, or owner is 0. */
ScanoutResult addon_target(uintptr_t owner, addon_scanout &out) noexcept;
/* The EDID of the monitor on the add-on's card: see addon_slot.h. */
void addon_monitor(const uint8_t *edid) noexcept;

}  // namespace pectin::display

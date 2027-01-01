#pragma once
/* Raspberry Pi 5 (BCM2712) HDMI Display / IOBootFramebuffer bring-up. */

#include <stdint.h>
#include "tint.hpp"
#include "transfer.hpp"

namespace pectin {
struct IOMemoryDescriptor;
}

struct addon_scanout;
struct addon_mode;

namespace pectin::display {

struct FramebufferDesc {
    uint64_t phys_addr;
    uint32_t width;
    uint32_t height;
    uint32_t stride;
    uint32_t size;
    uint32_t hdr_white = 0u;   /* scanned out as HDR10 with this many nits for the desktop's white, 0 for SDR */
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
// outputs: 2, or 1 for a display without a scaler, whose pictures the client has to draw at its size (can_scale).
int32_t enable_display_swaps(void *task, uintptr_t owner, bool can_scale, uint32_t &outputs) noexcept;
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
    uint32_t hdr_white;   /* as in FramebufferDesc: holds 10-bit PQ pixels when not 0 */
    uint32_t tint;        /* number of the colors that the picture has to be converted with, see tint::Displays */
    tint::Colors colors;
};
/* Waits (up to timeout_us) until the previous flip has been taken over by the display. */
ScanoutResult scanout_acquire(uintptr_t owner, uint64_t timeout_us, ScanoutBuffer &out) noexcept;
/* Shows buffer `index` from the next frame start on. */
ScanoutResult scanout_flip(uintptr_t owner, uint32_t index, uint32_t *out_frame) noexcept;
/* Owner closed: its last frame goes back to buffer 0, which is scanned out again. */
void scanout_release(uintptr_t owner) noexcept;
/* The display (0 or 1) that a surface's next picture goes to. 2: not known, or it cannot be drawn there directly. */
uint32_t direct_display(void *task, uintptr_t owner, uint32_t sid) noexcept;
/* draw a surface's picture straight into that display's back buffer; its swap then only flips.
 * again: the picture on the screen, with the matrix that macOS has set since. It is shown without a swap.
 * kBusy: macOS has a newer one. */
ScanoutResult direct_acquire(void *task, uintptr_t owner, uint32_t display, uint32_t sid, uint32_t width,
                             uint32_t height, uint32_t pitch, ScanoutBuffer &out, bool &lost, bool again = false) noexcept;
/* Sleeps until the picture on a display has another matrix than the display should have. For the process that draws,
 * on a connection that it does not draw with. */
int32_t tint_wait(void *task, uintptr_t owner, const uint32_t (&given_up)[2], uint32_t &display, uint32_t &sid,
                  uint32_t &change) noexcept;
/* The colors of a display, their number and the nits of white in HDR10. */
uint32_t tint_of(uint32_t display, tint::Colors &colors, uint32_t &hdr_white) noexcept;
/* Copies the picture on the screen again, after its conversion has changed. */
int32_t show_again(void *task, uintptr_t owner, uint32_t display, uint32_t sid) noexcept;
void direct_forget(uint32_t sid) noexcept;
/* A picture that the driver draws later. 0: its swap cannot be held back. */
uint32_t awaited_open(void *task, uintptr_t owner, uint32_t sid) noexcept;
uint32_t awaited_open(void *task, uint32_t sid) noexcept;
/* Has its swap come? */
bool awaited_swapped(void *task, uintptr_t owner, uint32_t ticket) noexcept;
/* It is drawn or given up. Carries out a swap that came in the meantime. */
bool awaited_close(void *task, uintptr_t owner, uint32_t sid, uint32_t ticket, int32_t &swap) noexcept;
enum class DirectDraw { drawn, failed, untouched };
bool direct_finish(void *task, uintptr_t owner, uint32_t display, uint32_t sid, uint32_t index, DirectDraw draw, uint64_t seqno) noexcept;
/* the GPU queue: job 'seqno' is over. A picture swapped before that is shown now. */
void direct_job_done(uint64_t seqno, bool ok) noexcept;
IOMemoryDescriptor *retain_scanout_memory(uint32_t index, uint32_t display = 0u) noexcept;

/* How many displays an add-on can use, known after register_display(). */
uint32_t addon_displays() noexcept;
/* A display for an add-on (addon_slot.h), 0 the primary: its picture and cursor as scanned out now. */
bool addon_view(uint32_t display, addon_scanout &out) noexcept;
bool addon_off(uint32_t display) noexcept;   // macOS turned it off
/* The hidden buffer, for an add-on that writes a picture back. Shown with addon_flip(), given up with
 * addon_release(). Never waits. kUnavailable: no monitor; kBadState: the last flip is still pending;
 * kBusy: there is no second buffer, WindowServer uses it, or owner is 0. */
ScanoutResult addon_target(uint32_t display, uintptr_t owner, addon_scanout &out) noexcept;
bool addon_flip(uint32_t display, uintptr_t owner, uint32_t index) noexcept;
void addon_release(uintptr_t owner) noexcept;
/* The EDID of the monitor on the add-on's card: see addon_slot.h. gone: it was unplugged, so the display goes too. */
void addon_monitor(uint32_t display, const uint8_t *edid, bool gone, const addon_mode *modes = nullptr,
                   uint32_t count = 0u) noexcept;
void system_sleep() noexcept;
void system_wake(bool rp1) noexcept;   // did RP1 come back?

}  // namespace pectin::display

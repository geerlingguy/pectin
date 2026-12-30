#pragma once
/* native BCM2712 (VC6 C0/D0) HDMI0/HDMI1 KMS modesetting engine.
 * Programs HDMI PHY/PLL (25–600 MHz), SCDC HDMI 2.0 scrambling (>340 MHz),
 * PixelValve0/1, HVS6 COB/channel/dlist, CSC, and AVI InfoFrame directly
 * from EDID/CVT-RB timings without VideoCore legacy 1080p mailbox limits. */

#include <stdint.h>
#include "vc_mailbox.hpp"

namespace pectin::hdmi_kms {

// A checked bit records a sampled wait, an expired bit records no match.
// Neither indicates whether a physical transition occurred.
struct ModeWaits {
    enum Check : uint8_t {
        valve_stop = 1u, scheduler = 2u, avi_idle = 4u, avi_active = 8u, alignment = 16u
    };
    uint8_t checked;
    uint8_t expired;
    void record(Check check, bool matched) noexcept {
        checked |= check;
        if (!matched) expired |= check;
    }
};

struct ModeSetResult {
    bool ok;  // All required startup checks matched. Never a scanout release fence.
    bool hvs_d0;
    ModeWaits waits;
    uint32_t vco_div;
    uint32_t rm_offset;
    uint32_t pclk_hz;  // Set once the output runs. Without ok, only the monitor's answer is missing.
    uint32_t hvs_ctrl0;
    uint32_t hvs_primary[8];
};
// Reserve both firmware clock domains until their outputs have stopped.
void retain_firmware_clocks() noexcept;

/* Returns true if BCM2712 VC6 HVS (C0=0x53 or D0=0x54) is present and pi5_kms != 0. */
bool is_supported() noexcept;

// Forget a removed sink's outstanding SCDC state without touching the bus.
void receiver_detached(uint32_t port) noexcept;

// Offer the scrambling settings once more to a monitor that did not answer at the last set_mode().
bool offer_scrambling(uint32_t port) noexcept;

/* Cleanly disable PixelValve, HDMI PHY/SCDC, and HVS6 channel for `port` (0 or 1). */
bool disable_port(uint32_t port, bool *began = nullptr) noexcept;

/* Program HDMI port (0 or 1), PixelValve (0 or 1), and HVS6 channel (0 or 1)
 * to drive `timing` directly from linear BGRA8888 framebuffer at `fb_pa`/`fb_stride`.
 * Returns false only before programming starts. The output is then all zero.
 * A true return means the attempt started. Check out.ok before publishing
 * the mode. If false, retain both the old and candidate storage. The new
 * display list may already be armed. Only sampled waits have checked bits.
 * On success out.hvs_primary contains the descriptor for dlist_slot.
 * When supplied, before_program runs once after validation and before shutdown.
 * It runs in the engine critical section and must not reenter KMS. */
bool set_mode(uint32_t port, const mbox::EdidTiming &timing,
              uint64_t fb_pa, uint32_t fb_stride,
              uint32_t dlist_slot, bool is_hdmi, bool scdc_supported,
              ModeSetResult &out, void (*before_program)() noexcept) noexcept;

// Only during serialized boot with two confirmed firmware scanouts.
// Index 0 is the primary caller, independent of physical routing.
// False means neither stop began. Once started, commit only two successes.
struct BootTarget {
    mbox::EdidTiming timing;
    uint64_t address;
    uint32_t stride, slot;
    bool hdmi, scdc;
};
[[nodiscard]] bool set_boot_pair(uint32_t primary, const BootTarget (&targets)[2],
                                 ModeSetResult (&results)[2]) noexcept;

}  // namespace pectin::hdmi_kms

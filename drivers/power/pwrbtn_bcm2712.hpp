#pragma once
/* Raspberry Pi 5 side power button -> native macOS power key.
 *
 * Hardware (Raspberry Pi firmware DT bcm2712-rpi-5-b.dtb / bcm2712d0-rpi-5-b.dtb):
 *   pwr_button { compatible = "gpio-keys"; pwr { label = "pwr_button"; linux,code = <116>;  KEY_POWER
 *                gpios = <&gio 20 GPIO_ACTIVE_LOW>; debounce-interval = <50>; }; };
 *   gio: gpio@7d508500 { compatible = "brcm,bcm7445-gpio", "brcm,brcmstb-gpio";
 *                        reg = <0x7d508500 0x40>; brcm,gpio-bank-widths = <32 4>;
 *                        gpio-line-names[20] = "PWR_GPIO"; }   (soc@107c000000 -> ARM 0x10_7d50_8500)
 *   pwr_button_pins: function "gpio", pins "gpio20", bias-pull-up.
 * The button itself is wired to the DA9091 PMIC; while the board runs, the PMIC reflects it on
 * PWR_GPIO (low = pressed). A long hold is handled by the PMIC itself (hard power-off); when the
 * board is halted the bootloader wakes on the button (EEPROM POWER_OFF_ON_HALT / WAKE_ON_GPIO).
 *
 * brcmstb GPIO bank registers (drivers/gpio/gpio-brcmstb.c, bank stride 0x20):
 *   ODEN 0x00, DATA 0x04, IODIR 0x08 (1 = input), EC 0x0c, EI 0x10, MASK 0x14, LEVEL 0x18, STAT 0x1c.
 *
 * macOS side (26B131): the stock power-key producer in this very kernel collection is
 * AppleVirtualPlatformButtons (com.apple.driver.AppleVirtualPlatform), an IOHIDEventService with
 * getPrimaryUsagePage() = 0x0C, getPrimaryUsage() = 0x01, which dispatches
 * IOHIDEvent::keyboardEvent(mach_absolute_time(), 0x0C, 0x30, down, 0) for press and release.
 * loginwindow then applies the stock policy (0.35 s debounce, 1.5 s shutdown-dialog hold,
 * PowerButtonSleepsSystem). This driver publishes the same kind of service and reports the real
 * button edges only. The one exception is a press that ended a sleep and was over before macOS ran
 * again, see WakePress.
 *
 * Everything in this header is pure (no kernel calls) so the host tests exercise the exact code
 * the kext runs.
 */

#include <stddef.h>
#include <stdint.h>

namespace pectin::pwrbtn {

/* ---- hardware constants -------------------------------------------------------------------- */
inline constexpr uint64_t kGioBase = 0x107d508500ULL;      /* gio (brcmstb GPIO), ARM physical */
inline constexpr uint32_t kGioSize = 0x40u;                /* two banks (32 + 4 lines) */
inline constexpr uint32_t kGioBankStride = 0x20u;
inline constexpr uint32_t kGioRegData = 0x04u;
inline constexpr uint32_t kGioRegIodir = 0x08u;
inline constexpr uint32_t kGioRegEc = 0x0cu;
inline constexpr uint32_t kGioRegEi = 0x10u;
inline constexpr uint32_t kGioRegMask = 0x14u;
inline constexpr uint32_t kGioRegStat = 0x1cu;
inline constexpr uint32_t kPwrGpioLine = 20u;              /* PWR_GPIO, bank 0 */
inline constexpr uint32_t kPwrGpioBank = kPwrGpioLine / 32u;
inline constexpr uint32_t kPwrGpioBit = 1u << (kPwrGpioLine % 32u);

inline constexpr uint32_t gio_reg(uint32_t bank, uint32_t reg) noexcept {
    return bank * kGioBankStride + reg;
}

/* Which edges of the line interrupt. EI set: both. EI clear: only the one EC names, 1 = rising. The press
 * is the falling edge and the release the rising one, and both have to interrupt, as Linux gpio-keys
 * asks for (IRQ_TYPE_EDGE_BOTH in brcmstb_gpio_irq_set_type). */
struct EdgeSelect {
    uint32_t ei, ec;
};
inline constexpr EdgeSelect both_edges(EdgeSelect now) noexcept {
    return {now.ei | kPwrGpioBit, now.ec & ~kPwrGpioBit};
}

/* Non-AON pinctrl (pinctrl@7d504100), read only for diagnostics. Field positions for gpio20 from
 * drivers/pinctrl/bcm/pinctrl-bcm2712.c: C0 GPIO_REGS(20, 2, 4, 8, 12), D0 GPIO_REGS(20, 1, 4, 5, 2):
 * mux = 4-bit field at byte (mr * 4), shift (mb * 4); pull = 2-bit field at byte (pr * 4), shift
 * (pb * 2) & 31; pull 0 none, 1 down, 2 up; fsel 0 = GPIO. */
inline constexpr uint64_t kPinctrlBase = 0x107d504100ULL;
inline constexpr uint32_t kPinctrlSize = 0x30u;
struct PinFields {
    uint32_t mux_off, mux_shift, pull_off, pull_shift;
};
inline constexpr PinFields kPin20C0{2u * 4u, (4u * 4u) & 31u, 8u * 4u, (12u * 2u) & 31u};
inline constexpr PinFields kPin20D0{1u * 4u, (4u * 4u) & 31u, 5u * 4u, (2u * 2u) & 31u};
inline constexpr uint32_t pin_fsel(const PinFields &f, uint32_t mux_word) noexcept {
    return (mux_word >> f.mux_shift) & 0xfu;
}
inline constexpr uint32_t pin_pull(const PinFields &f, uint32_t pull_word) noexcept {
    return (pull_word >> f.pull_shift) & 0x3u;
}

/* ---- HID encoding (identical to AppleVirtualPlatformButtons in 26B131) ---------------------- */
inline constexpr uint32_t kHidPageConsumer = 0x0Cu;       /* kHIDPage_Consumer */
inline constexpr uint32_t kHidUsageConsumerControl = 0x01u; /* primary usage of the service */
inline constexpr uint32_t kHidUsagePower = 0x30u;         /* kHIDUsage_Csmr_Power */
inline constexpr uint32_t kHidEventTypeKeyboard = 3u;     /* kIOHIDEventTypeKeyboard (copyEvent) */
inline constexpr uint32_t kHidFieldKeyboardUsagePage = 0x30000u; /* IOHIDEventFieldBase(keyboard) + 0 */
inline constexpr uint32_t kHidFieldKeyboardUsage = 0x30001u;     /* IOHIDEventFieldBase(keyboard) + 1 */

/* copyEvent(type, matching): like AppleVirtualPlatformButtons, answer keyboard-type queries with the
 * current power key state; a matching event must name Consumer/Power. */
inline constexpr bool copy_event_matches(uint32_t type, bool has_matching, uint32_t page,
                                         uint32_t usage) noexcept {
    if (type != kHidEventTypeKeyboard) return false;
    return !has_matching || (page == kHidPageConsumer && usage == kHidUsagePower);
}

struct HidKeyEvent {
    uint32_t page;
    uint32_t usage;
    bool down;
};
inline constexpr HidKeyEvent power_key_event(bool down) noexcept {
    return HidKeyEvent{kHidPageConsumer, kHidUsagePower, down};
}

/* PWR_GPIO is active low with a pull-up: a cleared DATA bit means the button is held. */
inline constexpr bool level_is_pressed(uint32_t data_word) noexcept {
    return (data_word & kPwrGpioBit) == 0u;
}
inline constexpr bool line_is_input(uint32_t iodir_word) noexcept {
    return (iodir_word & kPwrGpioBit) != 0u;
}
/* An unreachable block reads all-ones (bus error fill); never trust it. */
inline constexpr bool bus_reads_valid(uint32_t data_word, uint32_t iodir_word) noexcept {
    return !(data_word == 0xFFFFFFFFu && iodir_word == 0xFFFFFFFFu);
}

/* ---- boot-args ----------------------------------------------------------------------------- */
/* pi5_pwrbtn: 0 = off (no MMIO access, no service), 1 = on (default), 2 = observe (log edges and
 * publish counters, no HID events). */
enum class Mode : uint32_t { Off = 0u, On = 1u, Observe = 2u };
inline constexpr Mode parse_mode(bool present, int value) noexcept {
    if (!present) return Mode::On;
    if (value == 0) return Mode::Off;
    if (value == 2) return Mode::Observe;
    return Mode::On;
}

inline constexpr uint32_t kDefaultDebounceMs = 50u;  /* DT debounce-interval = <50> */
inline constexpr uint32_t kMinDebounceMs = 10u;
inline constexpr uint32_t kMaxDebounceMs = 200u;
inline constexpr uint32_t kDefaultPollMs = 20u;  /* debounce reached on the 4th equal sample */
inline constexpr uint32_t kMinPollMs = 5u;
inline constexpr uint32_t kMaxPollMs = 25u;
/* A level is reported once it was observed stable for the debounce window, so any press or release
 * lasting at least debounce + 2 * poll is always reported (default 50 + 40 = 90 ms; loginwindow
 * ignores presses shorter than 350 ms anyway). */

inline constexpr uint32_t clamp_u32(bool present, int value, uint32_t dflt, uint32_t lo,
                                    uint32_t hi) noexcept {
    if (!present) return dflt;
    if (value < static_cast<int>(lo)) return lo;
    if (value > static_cast<int>(hi)) return hi;
    return static_cast<uint32_t>(value);
}

/* ---- debounce / edge state machine --------------------------------------------------------- */
/* Time-based debounce: a level becomes the reported state only after every sample for
 * `debounce_us` agreed with it, so contact bounce and glitches shorter than the window never
 * reach macOS. Reporting starts only after the line has been seen stably released once, so a
 * button held during boot (or a line that never reads high) produces no event at all. */
enum class Edge : uint8_t { None = 0u, Press = 1u, Release = 2u };

struct Debouncer {
    uint64_t debounce_us = static_cast<uint64_t>(kDefaultDebounceMs) * 1000ULL;
    bool have_sample = false;
    bool candidate_pressed = false;
    uint64_t candidate_since_us = 0ULL;
    bool armed = false;            /* stable release seen at least once */
    bool reported_pressed = false; /* state macOS has been told about */

    void reset(uint64_t debounce) noexcept {
        *this = Debouncer{};
        debounce_us = debounce;
    }

    /* Feed one sample (pressed = true when the button is held) taken at now_us. Returns the edge
     * to report, with *edge_us = time the new level first appeared (start of the stable run). */
    Edge step(bool pressed, uint64_t now_us, uint64_t *edge_us) noexcept {
        if (!have_sample || pressed != candidate_pressed) {
            have_sample = true;
            candidate_pressed = pressed;
            candidate_since_us = now_us;
            return Edge::None;
        }
        if (now_us < candidate_since_us || now_us - candidate_since_us < debounce_us) return Edge::None;
        if (!armed) {
            if (!candidate_pressed) armed = true;
            return Edge::None;
        }
        if (candidate_pressed == reported_pressed) return Edge::None;
        reported_pressed = candidate_pressed;
        if (edge_us) *edge_us = candidate_since_us;
        return reported_pressed ? Edge::Press : Edge::Release;
    }

    /* Nothing to wait for: the next change of the line comes with an interrupt. */
    bool settled() const noexcept { return armed && candidate_pressed == reported_pressed; }
};

/* A press that ends a sleep can be shorter than the wake itself. The debouncer then only sees the
 * released line, and macOS would not learn that somebody woke it. Report such a press afterwards. */
struct WakePress {
    bool waiting = false;

    /* After each debouncer step. True when a press and its release have to be reported now. */
    bool missed(bool woken, bool pressed, Edge edge) noexcept {
        waiting |= woken;
        if (!waiting || (pressed && edge != Edge::Press)) return false;
        waiting = false;
        return edge != Edge::Press;
    }
};

/* Press statistics published in the I/O Registry. */
struct PressStats {
    uint32_t presses = 0u;
    uint64_t press_start_us = 0ULL;
    uint64_t last_hold_ms = 0ULL;

    void on_edge(Edge e, uint64_t edge_us) noexcept {
        if (e == Edge::Press) {
            presses++;
            press_start_us = edge_us;
        } else if (e == Edge::Release && edge_us >= press_start_us) {
            last_hold_ms = (edge_us - press_start_us) / 1000ULL;
        }
    }
};

/* Kext entry (pwrbtn_bcm2712.cpp). Call after IOFindBSDRoot: loads IOHIDFamily on demand, publishes
 * PectinPi5PowerButton (IOHIDEventService) under IOResources and starts sampling PWR_GPIO.
 * Returns false (and leaves the hardware untouched) when disabled or when the line is not an input. */
bool start() noexcept;

}  // namespace pectin::pwrbtn

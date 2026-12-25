/* BCM2712 VideoCore Property Mailbox implementation. */

#include "vc_mailbox.hpp"
#include "sink_caps.hpp"
#include "detailed_timing.hpp"
#include "edid_extension.hpp"
#include "bus_contract.hpp"
#include "monitor_controller.hpp"
#include "record_pair.hpp"
#include "display_properties.hpp"
#include "property_frame.hpp"
#include "clock_policy.hpp"
#include "platform.hpp"
#include "identity_guard.hpp"
#include "cpu_dvfs_governor.hpp"
#include "cpu_report.hpp"
#include "pmic.hpp"
#include "rtc_bcm2712.hpp"
#include "vma2_kpi.hpp"

namespace pectin::mbox {

namespace {

/* Verified BCM2712 physical addresses (bcm2712-rpi-5-b.dtb).
 * Low-RAM DMA arena at 0x06000000 is clear of EEPROM image (<0x05000000),
 * optional initramfs (0x08000000), and XNU RAM (0x40000000+). */
inline constexpr uint64_t kVcMboxPhys  = 0x107c013880ULL;
inline constexpr uint64_t kMboxDmaPhys = 0x06000000ULL;
inline constexpr uint32_t kMboxDmaBytes = 0x1000u;   /* mapped DMA arena; bounds one property call */

inline constexpr uint32_t kMboxRegRead   = 0x00u;
inline constexpr uint32_t kMboxRegStatus = 0x18u;
inline constexpr uint32_t kMboxRegConfig = 0x1cu;
inline constexpr uint32_t kMboxRegWrite  = 0x20u;
inline constexpr uint32_t kMboxIrqData   = 0x00000001u; /* ARM_MC_IHAVEDATAIRQEN */
inline constexpr unsigned kMboxIntId     = 65u;         /* BCM2712 GIC SPI 33 */
inline constexpr uint32_t kMboxFull      = 0x80000000u;
inline constexpr uint32_t kMboxEmpty     = 0x40000000u;
inline constexpr uint32_t kPropChannel   = 8u;

inline constexpr uint32_t kTagGetBoardRev      = 0x00010002u;
inline constexpr uint32_t kTagGetBoardMac      = 0x00010003u;
inline constexpr uint32_t kTagGetBoardSerial   = 0x00010004u;
inline constexpr uint32_t kTagGetClockRate     = 0x00030002u;
inline constexpr uint32_t kTagGetMaxClockRate  = 0x00030004u;
inline constexpr uint32_t kTagGetTemperature   = 0x00030006u;
inline constexpr uint32_t kTagGetMinClockRate  = 0x00030007u;
inline constexpr uint32_t kTagGetMaxTemp       = 0x0003000au;
inline constexpr uint32_t kTagGetThrottled     = 0x00030046u;
inline constexpr uint32_t kTagGetClockMeasured = 0x00030047u;
inline constexpr uint32_t kTagSetClockState    = 0x00038001u;
inline constexpr uint32_t kTagSetClockRate     = 0x00038002u;
/* GET_GENCMD_RESULT: run a VideoCore "vcgencmd" command over the property channel (how
 * vcgencmd itself talks to the Pi 5 firmware, which has no VCHIQ gencmd service). */
inline constexpr uint32_t kTagGetGencmdResult  = 0x00030080u;
inline constexpr uint32_t kTagGetPrivateOtp    = 0x00030081u;
inline constexpr uint32_t kGencmdMaxString     = 1024u;   /* vcgencmd's MAX_STRING */

struct State {
    bool ready;
    bool initialized;
    bool hevc_claimed; // One owner for this boot. Protected by g.lock.
    IOLock *lock;
    MmioRegion reg;
    MmioRegion dma;
    MmioRegion avs_tmon;
    uint32_t board_rev;
    clock_policy::Policy clocks; // g.lock covers a policy change and both firmware calls
    uint32_t arm_ceiling;        // read by governor and diagnostics without the mailbox
    uint32_t core_max_hz;
    bool thermal_throttled;
    bool arm_governed;
    bool irq_enabled;
    uint32_t irq_chan;
    IOSimpleLock *irq_lock;
    IOService *irq_nub;
};

State g{};

/* Property-channel call.
 *
 * The old version polled a fixed 500000 status reads for the reply and gave up
 * silently. A reply that arrives after that (a slow firmware call such as
 * wait_vsync, or firmware busy) stays in the read FIFO. The next call then took
 * that stale reply as its own, copied the shared DMA buffer before the firmware
 * had processed the new request (words[1] still 0 -> false), and left its own
 * reply queued for the call after: every later call failed. Symptoms on the
 * Pi (2026-12-09): GET_INFO telemetry reads 0 MHz / 0.0 C after the first few
 * minutes of uptime, and the thermal watchdog's get_temperature() fails
 * silently, so it can no longer throttle.
 *
 * Now: (1) before sending, wait for a reply still owed by a timed-out call and
 * drain anything left in the read FIFO; (2) accept only a reply that carries
 * our buffer address and channel; (3) time out on the clock (kReplyTimeoutUs),
 * not on an iteration count; (4) log the first failures, with the reason. */
constexpr uint64_t kReplyTimeoutUs = 200000u;   /* wait_vsync can take a frame or more */
uint32_t g_owed_replies = 0u;                     /* replies a timed-out call left behind */
uint32_t g_fail_logs = 0u;

void log_failure(const char *why, uint32_t tag, uint32_t status) noexcept {
    if (g_fail_logs >= 16u) return;
    ++g_fail_logs;
    klog("[pectin:mailbox] property call tag=0x%08x failed: %s (status=0x%08x owed=%u)\n",
         tag, why, status, g_owed_replies);
}

int64_t mbox_relay(bool enable) noexcept {
    register uint64_t x0 __asm__("x0") = 0x77770008ULL;
    register uint64_t x1 __asm__("x1") = kMboxIntId;
    register uint64_t x2 __asm__("x2") = enable ? 1u : 0u;
    __asm__ volatile("hvc #0" : "+r"(x0) : "r"(x1), "r"(x2) : "memory");
    return static_cast<int64_t>(x0);
}

void mbox_irq_handler(OSObject *, void *, IOService *, int) noexcept {
    if (!g.irq_lock) return;
    kpi_IOSimpleLockLock(g.irq_lock);
    g.reg.wr32(kMboxRegConfig, 0u);
    (void)kpi_thread_wakeup_prim(&g.irq_chan, false, 0);
    kpi_IOSimpleLockUnlock(g.irq_lock);
}

void setup_mbox_irq() noexcept {
    if (g.irq_enabled || !g.initialized) return;
    g.irq_lock = kpi_IOSimpleLockAlloc();
    if (!g.irq_lock) return;
    IORegistryEntry *entry = kpi_IOBSDRegistryEntryForDeviceTree("/arm-io/mailbox");
    if (!entry) return;
    g.irq_nub = static_cast<IOService *>(kpi_OSMetaClassBase_metaCast(entry, "IOService"));
    if (!g.irq_nub) {
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(entry));
        return;
    }
    auto *owner = reinterpret_cast<OSObject *>(g.irq_nub);
    if (kpi_IOService_registerInterrupt(g.irq_nub, 0, owner, mbox_irq_handler, nullptr) != kIOReturnSuccess) return;
    if (kpi_IOService_enableInterrupt(g.irq_nub, 0) != kIOReturnSuccess || mbox_relay(true) != 0) {
        (void)kpi_IOService_unregisterInterrupt(g.irq_nub, 0);
        return;
    }
    g.reg.wr32(kMboxRegConfig, 0u);
    g.irq_enabled = true;
    klog("[pectin:mbox] VideoCore mailbox interrupt enabled (GIC INTID=%u)\n", kMboxIntId);
}

void wait_mbox_data(uint64_t end_us) noexcept {
    if (!g.irq_enabled || !g.irq_lock) {
        udelay(1u);
        return;
    }
    const uint64_t now = now_usec();
    if (now >= end_us) return;
    uint64_t delta = 0;
    kpi_nanoseconds_to_absolutetime((end_us - now) * 1000ULL, &delta);
    const uint64_t abs_dl = kpi_mach_absolute_time() + delta;

    const bool irq = kpi_ml_set_interrupts_enabled(false);
    kpi_IOSimpleLockLock(g.irq_lock);
    int ws = 0;
    if ((g.reg.rd32(kMboxRegStatus) & kMboxEmpty) != 0u) {
        g.reg.wr32(kMboxRegConfig, kMboxIrqData);
        if ((g.reg.rd32(kMboxRegStatus) & kMboxEmpty) == 0u) {
            g.reg.wr32(kMboxRegConfig, 0u);
        } else {
            ws = kpi_assert_wait_deadline(&g.irq_chan, 0u, abs_dl);
        }
    }
    kpi_IOSimpleLockUnlock(g.irq_lock);
    kpi_ml_set_interrupts_enabled(irq);
    if (ws == kThreadWaiting) (void)kpi_thread_block(nullptr);
}

/* Read and discard everything in the read FIFO; if replies are owed, wait for
 * them first (bounded), so they cannot be mistaken for ours. */
void drain_stale_replies() noexcept {
    const uint64_t t0 = now_usec();
    while (g_owed_replies && now_usec() - t0 < kReplyTimeoutUs) {
        if ((g.reg.rd32(kMboxRegStatus) & kMboxEmpty) != 0u) { udelay(1u); continue; }
        if ((g.reg.rd32(kMboxRegRead) & 0xfu) == kPropChannel) --g_owed_replies;
    }
    for (uint32_t i = 0; i < 64u && (g.reg.rd32(kMboxRegStatus) & kMboxEmpty) == 0u; ++i)
        (void)g.reg.rd32(kMboxRegRead);
    /* A reply still owed now is lost; carry on rather than wedge forever. */
    g_owed_replies = 0u;
}

// Caller holds g.lock and has validated the property message length.
bool call_property_locked(uint32_t *words, uint32_t count) noexcept {
    const uint32_t tag = words[2];

    drain_stale_replies();

    auto *dst = reinterpret_cast<volatile uint32_t *>(g.dma.raw());
    for (uint32_t i = 0; i < count; ++i) dst[i] = words[i];
    __asm__ volatile("dsb sy" ::: "memory");

    uint64_t t0 = now_usec();
    bool ok = false;
    while (now_usec() - t0 < kReplyTimeoutUs) {
        if ((g.reg.rd32(kMboxRegStatus) & kMboxFull) == 0u) {
            ok = true;
            break;
        }
        udelay(1u);
    }
    if (!ok) {
        log_failure("write FIFO full", tag, g.reg.rd32(kMboxRegStatus));
        return false;
    }

    const uint32_t msg = (static_cast<uint32_t>(kMboxDmaPhys) & ~0xfu) | kPropChannel;
    g.reg.wr32(kMboxRegWrite, msg);

    ok = false;
    t0 = now_usec();
    const uint64_t end_us = t0 + kReplyTimeoutUs;
    for (uint32_t spins = 0; now_usec() < end_us; ++spins) {
        if ((g.reg.rd32(kMboxRegStatus) & kMboxEmpty) != 0u) {
            if (spins < 16u) udelay(1u);
            else wait_mbox_data(end_us);
            continue;
        }
        const uint32_t resp = g.reg.rd32(kMboxRegRead);
        if (resp == msg) {
            ok = true;
            break;
        }
        /* someone else's reply or noise: ignore it and keep waiting for ours */
    }
    __asm__ volatile("dsb sy" ::: "memory");

    if (!ok) {
        ++g_owed_replies;   /* the firmware may still answer: drain it next time */
        log_failure("no reply", tag, g.reg.rd32(kMboxRegStatus));
        return false;
    }
    for (uint32_t i = 0; i < count; ++i) words[i] = dst[i];
    ok = (words[1] == 0x80000000u);
    if (!ok) log_failure("firmware returned an error code", tag, words[1]);
    return ok;
}

bool call_property(uint32_t *words, uint32_t count) noexcept {
    if (!g.ready || count < 4u || count > kMboxDmaBytes / 4u) return false;
    kpi_IOLockLock(g.lock);
    const bool other_hevc_set = g.hevc_claimed && count>=8u && words[5]==11u &&
        (words[2]==kTagSetClockState || words[2]==kTagSetClockRate);
    const bool ok = !other_hevc_set && call_property_locked(words, count);
    kpi_IOLockUnlock(g.lock);
    return ok;
}

// Read-only HEVC bring-up. Clock 11 from the BCM2712 codec@800000 DT
// and RPI_FIRMWARE_HEVC_CLK_ID. One transaction, no register or rate changes.
// A set rate alone does not establish that the clock is running.
void probe_hevc_clock() noexcept {
    uint32_t enabled = 1u;
    (void)kpi_PE_parse_boot_argn("pi5_hevc_probe", &enabled, sizeof(enabled));
    if (enabled == 0u) return;

    constexpr uint32_t clock_id = 11u;
    constexpr uint32_t tags[] = {0x00030001u, kTagGetClockRate, kTagGetMaxClockRate, kTagGetClockMeasured};
    constexpr uint32_t count = sizeof(tags) / sizeof(tags[0]);
    constexpr uint32_t words = 3u + 5u * count;
    uint32_t req[words] = {words * 4u, 0u};
    for (uint32_t i = 0; i < count; ++i) {
        uint32_t *t = req + 2u + i * 5u;
        t[0] = tags[i];
        t[1] = 8u;
        t[2] = 4u;
        t[3] = clock_id;
    }
    const bool replied = call_property(req, words);
    uint32_t valid = 0u;
    uint32_t values[count]{};
    if (replied && req[0] == words * 4u && req[words - 1u] == 0u) {
        for (uint32_t i = 0; i < count; ++i) {
            const uint32_t *t = req + 2u + i * 5u;
            if (t[0] == tags[i] && t[1] == 8u && t[2] == 0x80000008u && t[3] == clock_id) {
                valid |= 1u << i;
                values[i] = t[4];
            }
        }
    }
    klog("[pectin:hevc] clk=11 replied=%u valid=0x%x state=0x%x rate=%u max=%u measured=%u Hz\n",
         static_cast<uint32_t>(replied), valid, values[0], values[1], values[2], values[3]);
    if (auto *pe = kpi_IOService_getPlatform()) {
        kpi_IORegistryEntry_setPropU64(pe, "Pi5HEVCClockValid", valid, 32u);
        if (valid & 1u) kpi_IORegistryEntry_setPropU64(pe, "Pi5HEVCClockState", values[0], 32u);
        if (valid & 2u) kpi_IORegistryEntry_setPropU64(pe, "Pi5HEVCRateHz", values[1], 32u);
        if (valid & 4u) kpi_IORegistryEntry_setPropU64(pe, "Pi5HEVCMaxHz", values[2], 32u);
        if (valid & 8u) kpi_IORegistryEntry_setPropU64(pe, "Pi5HEVCMeasuredHz", values[3], 32u);
    }
}

constexpr bool hevc_hz(const char *s, uint32_t &hz) noexcept {
    constexpr char prefix[]="frequency(0)=";
    for (unsigned i=0;i<sizeof(prefix)-1;++i) {
        if (*s++!=prefix[i]) return false;
    }
    uint64_t value=0;
    unsigned n=0;
    while (*s>='0' && *s<='9') {
        if (++n>10) return false;
        value=value*10u+static_cast<unsigned>(*s++-'0');
    }
    if (*s=='\r') ++s;
    if (*s=='\n') ++s;
    if (*s || !n || value>UINT32_MAX) return false;
    hz=static_cast<uint32_t>(value);
    return true;
}

uint32_t bracket_on=0u;
struct ClockPair {
    uint32_t state;
    uint32_t rate;
};

// Firmware clock, exact 8-byte ID+value replies. Rate can be nonzero even when off.
bool hevc_pair(ClockPair &out, uint32_t id=11u) noexcept {
    uint32_t m[13] = {52u, 0u, 0x30001u, 8u, 4u, id, 0u,
                      kTagGetClockRate, 8u, 4u, id, 0u, 0u};
    if (!call_property(m, 13u) || m[0] != sizeof(m) || m[1] != 0x80000000u ||
        m[2] != 0x30001u || m[3] != 8u || m[4] != 0x80000008u || m[5] != id ||
        (m[6] & ~1u) || m[7] != kTagGetClockRate || m[8] != 8u ||
        m[9] != 0x80000008u || m[10] != id || !m[11] || m[12]) return false;
    out = {m[6], m[11]};
    return true;
}

bool clock_sample(const char *cmd, uint32_t &hz) noexcept {
    char text[64]{};
    uint32_t status = ~0u;
    return gencmd(cmd, text, sizeof(text), &status) && !status && hevc_hz(text, hz);
}

// Both points precede the thermal watchdog and CPU governor. No retries.
// Keep firmware sampling separate from GET_CLOCK_MEASURED's non-echoed IDs.
[[clang::noinline]] void hevc_bracket(bool post) noexcept {
    uint32_t enabled = 1u;
    (void)kpi_PE_parse_boot_argn("pi5_hevc_probe", &enabled, sizeof(enabled));
    if (enabled == 0u) return;
    ClockPair first{}, last{};
    uint32_t measured = 0u, arm = 0u;
    uint32_t mask = hevc_pair(first) ? 1u : 0u;
    if (mask && clock_sample("measure_clock hevc", measured)) mask |= 2u;
    if (mask && hevc_pair(last)) mask |= 4u;
    if ((mask & 4u) && clock_sample("measure_clock arm", arm)) mask |= 8u;
    if (mask==15u && first.state && last.state && first.rate==last.rate && measured)
        __atomic_fetch_or(&bracket_on,post ? 2u : 1u,__ATOMIC_RELEASE);
    klog("[pectin:hevc] post=%u valid=0x%x state=%u/%u rate=%u/%u hz=%u arm=%u\n",
         static_cast<uint32_t>(post), mask, first.state, last.state, first.rate, last.rate, measured, arm);
    if (auto *pe = kpi_IOService_getPlatform()) {
        auto put = [pe,post](const char *before, const char *after, uint32_t v) {
            kpi_IORegistryEntry_setPropU64(pe, post ? after : before, v, 32u);
        };
        put("Pi5HEVCPreValid", "Pi5HEVCPostValid", mask);
        if (mask & 1u) {
            put("Pi5HEVCPreState1", "Pi5HEVCPostState1", first.state);
            put("Pi5HEVCPreRate1", "Pi5HEVCPostRate1", first.rate);
        }
        if (mask & 2u) put("Pi5HEVCPreHz", "Pi5HEVCPostHz", measured);
        if (mask & 4u) {
            put("Pi5HEVCPreState2", "Pi5HEVCPostState2", last.state);
            put("Pi5HEVCPreRate2", "Pi5HEVCPostRate2", last.rate);
        }
        if (mask & 8u) put("Pi5HEVCPreArmHz", "Pi5HEVCPostArmHz", arm);
    }
}

// Identity-only critical clock. Keep enable asserted until reboot. No SET_RATE,
// off, rollback, or retry on a timeout. The caller owns the decoder resource.
enum class HoldResult : uint32_t {
    ok = 0, healthReply, healthUnsafe, initialState, enableReply, enabledState,
    measureReply, measureValue, finalState, thermalChanged
};
struct HoldReport {
    uint32_t temperature, throttle, maximum, tl, vl, ml;
    ClockPair initial, enabled, final;
    uint32_t setLength, setId, setState;
    uint32_t cmdLength, cmdStatus, hz;
};

bool hold_health(HoldReport &r,uint32_t id=11u) noexcept {
    // GET_THROTTLED takes one word. Zero requests no sticky-bit clearing.
    uint32_t m[17] = {68u,0u,kTagGetTemperature,8u,4u,0u,0u,
                      kTagGetThrottled,4u,4u,0u,
                      kTagGetMaxClockRate,8u,4u,id,0u,0u};
    const bool received=call_property(m,17u);
    r.tl=m[4]; r.vl=m[9]; r.ml=m[13];
    if (!received || m[0] != sizeof(m) || m[1] != 0x80000000u ||
        m[2] != kTagGetTemperature || m[3] != 8u || m[4] != 0x80000008u || m[5] ||
        m[7] != kTagGetThrottled || m[8] != 4u || m[9] != 0x80000004u ||
        m[11] != kTagGetMaxClockRate || m[12] != 8u || m[13] != 0x80000008u ||
        m[14] != id || !m[15] || m[16]) return false;
    r.temperature=m[6];
    r.throttle=m[10];
    r.maximum=m[15];
    return true;
}

bool hold_enable(HoldReport &r) noexcept {
    uint32_t m[8] = {32u,0u,kTagSetClockState,8u,8u,11u,1u,0u};
    kpi_IOLockLock(g.lock);
    const bool ok=call_property_locked(m,8u);
    kpi_IOLockUnlock(g.lock);
    if (!ok) return false;
    r.setLength=m[4];
    r.setId=m[5];
    r.setState=m[6];
    return m[0]==sizeof(m) && m[1]==0x80000000u && m[2]==kTagSetClockState &&
           m[3]==8u && m[4]==0x80000008u && m[5]==11u && m[6]==1u && !m[7];
}

// vcgencmd uses a status word followed by NUL-terminated command/result bytes.
// Check the reported span before parsing. No arbitrary command input.
[[clang::noinline]] bool hold_measure(HoldReport &r,bool isp=false) noexcept {
    constexpr uint32_t count=7u+kGencmdMaxString/4u;
    constexpr uint32_t cap=4u+kGencmdMaxString;
    uint32_t m[count]; mem_zero(m,sizeof(m));
    static_assert(sizeof(m)<=kMboxDmaBytes);
    m[0]=sizeof(m);
    m[2]=kTagGetGencmdResult;
    m[3]=cap;
    const char *cmd=isp ? "measure_clock isp" : "measure_clock hevc";
    char *text=reinterpret_cast<char *>(m+6);
    for (unsigned i=0;cmd[i];++i) text[i]=cmd[i];
    if (!call_property(m,count)) return false;
    r.cmdLength=m[4];
    r.cmdStatus=m[5];
    const uint32_t n=m[4]&0x7fffffffu;
    if (m[0]!=sizeof(m) || m[1]!=0x80000000u || m[2]!=kTagGetGencmdResult ||
        m[3]!=cap || !(m[4]&0x80000000u) || n<=4u || n>cap || m[5] || m[count-1]) return false;
    uint32_t i=0;
    while (i<n-4u && text[i]) ++i;
    return i<n-4u && hevc_hz(text,r.hz);
}

HoldResult hold_once(HoldReport &r,bool require_on) noexcept {
    if (!hold_health(r)) return HoldResult::healthReply;
    if (!r.temperature || r.temperature>=75000u || (r.throttle & 0xffffu) ||
        __atomic_load_n(&g.thermal_throttled,__ATOMIC_ACQUIRE)) return HoldResult::healthUnsafe;
    if (!hevc_pair(r.initial) || r.initial.rate>r.maximum) return HoldResult::initialState;
    if (require_on && (!r.initial.state || __atomic_load_n(&bracket_on,__ATOMIC_ACQUIRE)!=3u)) return HoldResult::initialState;
    if (require_on) {
        if (r.maximum!=910000000u || r.initial.rate!=500000000u) return HoldResult::initialState;
        // HEVC driver work-rate floor, via the firmware provider. No disable,
        // zero-rate, retry or clock reset. Keep the vote for this boot.
        uint32_t m[9]={36u,0u,kTagSetClockRate,12u,0u,11u,r.maximum,0u,0u};
        kpi_IOLockLock(g.lock);
        const bool ok=g.hevc_claimed && !__atomic_load_n(&g.thermal_throttled,__ATOMIC_ACQUIRE)
            && call_property_locked(m,9u);
        kpi_IOLockUnlock(g.lock);
        if (!ok || m[0]!=36u || m[1]!=0x80000000u || m[2]!=kTagSetClockRate ||
            m[3]!=12u || m[4]!=0x80000008u || m[5]!=11u || m[6]!=r.maximum || m[8])
            return HoldResult::enableReply;
    }
    if (!r.initial.state && !hold_enable(r)) return HoldResult::enableReply;
    if (!hevc_pair(r.enabled) || !r.enabled.state || r.enabled.rate>r.maximum || (require_on && r.enabled.rate!=r.maximum))
        return HoldResult::enabledState;
    if (!hold_measure(r)) return HoldResult::measureReply;
    if (!r.hz) return HoldResult::measureValue;
    if (!hevc_pair(r.final) || !r.final.state || r.final.rate!=r.enabled.rate)
        return HoldResult::finalState;
    if (__atomic_load_n(&g.thermal_throttled,__ATOMIC_ACQUIRE)) return HoldResult::thermalChanged;
    return HoldResult::ok;
}

// Clock-only diagnostic. Like the Pi Linux provider, use one property per
// request, 12 bytes of clock data and zero in the reserved request word.
// Never grant access to the codec. The caller verifies the CM5 and DT.
struct LinuxClock {
    uint32_t valid, earlyHz, firstUs, delayedUs, lastTag, lastReply, lastId;
    ClockPair after;
};

bool linux_clock_word(uint32_t tag,uint32_t &value,HoldReport &r,LinuxClock &d) noexcept {
    const bool enable=tag==kTagSetClockState;
    if (!enable && tag!=0x30001u && tag!=kTagGetClockRate) return false;
    uint32_t m[9]={36u,0u,tag,12u,0u,11u,enable ? 1u : 0u,0u,0u};
    d.lastTag=tag;
    d.lastReply=d.lastId=0;
    bool ok;
    if (enable) {
        kpi_IOLockLock(g.lock);
        ok=g.ready && g.hevc_claimed && !__atomic_load_n(&g.thermal_throttled,__ATOMIC_ACQUIRE)
            && call_property_locked(m,9u);
        kpi_IOLockUnlock(g.lock);
    } else ok=call_property(m,9u);
    if (!ok) return false;
    d.lastReply=m[4];
    d.lastId=m[5];
    if (enable) {
        r.setLength=m[4];
        r.setId=m[5];
        r.setState=m[6];
    }
    if (m[0]!=sizeof(m) || m[1]!=0x80000000u || m[2]!=tag || m[3]!=12u ||
        m[4]!=0x80000008u || m[5]!=11u || m[8]) return false;
    if (enable ? m[6]!=1u : tag==kTagGetClockRate ? (!m[6] || m[6]>r.maximum) : (m[6]&~1u))
        return false;
    value=m[6];
    return true;
}

bool linux_pair(ClockPair &p,HoldReport &r,LinuxClock &d) noexcept {
    return linux_clock_word(0x30001u,p.state,r,d) && linux_clock_word(kTagGetClockRate,p.rate,r,d);
}
bool linux_healthy(const HoldReport &r) noexcept {
    return r.temperature && r.temperature<75000u && !(r.throttle&0xffffu) &&
           !__atomic_load_n(&g.thermal_throttled,__ATOMIC_ACQUIRE);
}
[[clang::noinline]] HoldResult linux_hold(HoldReport &r,LinuxClock &d) noexcept {
    if (!hold_health(r)) return HoldResult::healthReply;
    if (!linux_healthy(r)) return HoldResult::healthUnsafe;
    if (!linux_pair(r.initial,r,d)) return HoldResult::initialState;
    d.valid=1u;
    if (!r.initial.state) {
        uint32_t reply;
        if (!linux_clock_word(kTagSetClockState,reply,r,d)) return HoldResult::enableReply;
        d.valid|=2u;
    }
    const uint64_t start=now_usec();
    if (!linux_pair(r.enabled,r,d)) return HoldResult::enabledState;
    d.firstUs=uint32_t(now_usec()-start);
    d.valid|=4u;
    if (!hold_measure(r)) return HoldResult::measureReply;
    d.earlyHz=r.hz;
    d.valid|=8u;
    if (__atomic_load_n(&g.thermal_throttled,__ATOMIC_ACQUIRE)) return HoldResult::thermalChanged;
    kpi_IOSleep(100u); // no lock held
    HoldReport health;
    mem_zero(&health,sizeof(health));
    if (!hold_health(health)) return HoldResult::healthReply;
    if (!linux_healthy(health) || health.maximum!=r.maximum) return HoldResult::thermalChanged;
    if (!linux_pair(r.final,r,d)) return HoldResult::finalState;
    d.delayedUs=uint32_t(now_usec()-start);
    d.valid|=16u;
    if (!hold_measure(r)) return HoldResult::measureReply;
    d.valid|=32u;
    if (!linux_pair(d.after,r,d)) return HoldResult::finalState;
    d.valid|=64u;
    if (__atomic_load_n(&g.thermal_throttled,__ATOMIC_ACQUIRE)) return HoldResult::thermalChanged;
    // A valid off reply is evidence. Keep both samples, refuse success.
    if (!r.enabled.state) return HoldResult::enabledState;
    if (!r.final.state || !d.after.state || r.final.rate!=r.enabled.rate ||
        d.after.rate!=r.final.rate || r.initial.rate!=r.enabled.rate) return HoldResult::finalState;
    if (!r.hz || !d.earlyHz) return HoldResult::measureValue;
    return HoldResult::ok;
}

// Clock 7 = ISP in the firmware clock table. BCM2712 PiSP BE uses isp_be.
// History bits 0/1 require consecutive valid boot brackets. Bit 2 latches
// any local state/rate SET attempt or failed live observation for this boot.
uint32_t isp_history=0, isp_boot_rate=0;
enum class IspResult : uint32_t {
    ok, missingProbe, healthReply, healthUnsafe, firstReply, commandReply,
    lastReply, disabled, stopped, changedRate, incompleteHistory, hostChange
};
IspResult isp_sample(IspClockReport &out) noexcept {
    HoldReport r;
    mem_zero(&r,sizeof(r));
    if (!hold_health(r,7u)) return IspResult::healthReply;
    out.temperature=r.temperature;
    out.throttle=r.throttle;
    out.maximum=r.maximum;
    out.valid=1u;
    if (!hevc_pair(r.initial,7u)) return IspResult::firstReply;
    out.first=r.initial.state;
    out.rate1=r.initial.rate;
    out.valid|=2u;
    const bool measured=hold_measure(r,true);
    out.cmdLength=r.cmdLength;
    out.cmdStatus=r.cmdStatus;
    if (!measured) return IspResult::commandReply;
    out.hz=r.hz;
    out.valid|=4u;
    if (!hevc_pair(r.final,7u)) return IspResult::lastReply;
    out.last=r.final.state;
    out.rate2=r.final.rate;
    out.valid|=8u;
    if (!out.first || !out.last) return IspResult::disabled;
    if (!out.hz) return IspResult::stopped;
    if (out.rate1!=out.rate2 || out.rate1>out.maximum) return IspResult::changedRate;
    if (!out.temperature || out.temperature>=75000u || (out.throttle&0xffffu) ||
        __atomic_load_n(&g.thermal_throttled,__ATOMIC_ACQUIRE)) return IspResult::healthUnsafe;
    return IspResult::ok;
}

void isp_publish(const IspClockReport &r,unsigned point) noexcept {
    klog("[pectin:isp] point=%u result=%u valid=0x%x history=0x%x state=%u/%u rate=%u/%u hz=%u\n",
         point,r.result,r.valid,r.history,r.first,r.last,r.rate1,r.rate2,r.hz);
    if (auto *pe=kpi_IOService_getPlatform()) {
        auto put=[pe,point](const char *a,const char *b,const char *c,uint32_t v) {
            kpi_IORegistryEntry_setPropU64(pe,point==0u ? a : (point==1u ? b : c),v,32u);
        };
        #define ISP_FIELD(name,v) put("Pi5HEVCISPPre" name,"Pi5HEVCISPPost" name,"Pi5HEVCISPLive" name,v)
        ISP_FIELD("History",r.history);
        ISP_FIELD("Valid",r.valid);
        if (r.valid&1u) {
            ISP_FIELD("Temp",r.temperature);
            ISP_FIELD("Throttle",r.throttle);
            ISP_FIELD("Max",r.maximum);
        }
        if (r.valid&2u) {
            ISP_FIELD("State1",r.first);
            ISP_FIELD("Rate1",r.rate1);
            ISP_FIELD("CmdLength",r.cmdLength);
            ISP_FIELD("CmdStatus",r.cmdStatus);
        }
        if (r.valid&4u) ISP_FIELD("Hz",r.hz);
        if (r.valid&8u) {
            ISP_FIELD("State2",r.last);
            ISP_FIELD("Rate2",r.rate2);
        }
        ISP_FIELD("Result",r.result);
        #undef ISP_FIELD
    }
}

bool isp_requested() noexcept {
    uint32_t enabled = 1u;
    (void)kpi_PE_parse_boot_argn("pi5_hevc_probe", &enabled, sizeof(enabled));
    return g.ready && enabled != 0u;
}

[[clang::noinline]] void isp_boot(bool post) noexcept {
    if (!isp_requested()) return;
    IspClockReport r;
    mem_zero(&r,sizeof(r));
    auto rc=isp_sample(r);
    const auto prior=__atomic_load_n(&isp_history,__ATOMIC_ACQUIRE);
    if (rc==IspResult::ok) {
        if (prior!=(post ? 1u : 0u)) rc=IspResult::incompleteHistory;
        else if (post && r.rate1!=isp_boot_rate) rc=IspResult::changedRate;
        else {
            if (!post) isp_boot_rate=r.rate1;
            __atomic_fetch_or(&isp_history,post ? 2u : 1u,__ATOMIC_RELEASE);
        }
    }
    r.history=__atomic_load_n(&isp_history,__ATOMIC_ACQUIRE);
    if (rc==IspResult::ok && (r.history&4u)) rc=IspResult::hostChange;
    r.result=static_cast<uint32_t>(rc);
    isp_publish(r,post ? 1u : 0u);
}

bool query_u32(uint32_t tag, uint32_t id, uint32_t *out) noexcept {
    property::Tag<2> request(tag, id);
    if (!property::single(call_property, request)) return false;
    if (out) *out = request.data[1];
    return true;
}

bool query_no_id(uint32_t tag, uint32_t *out) noexcept {
    property::Tag<1> request(tag);
    if (!property::single(call_property, request)) return false;
    if (out) *out = request.data[0];
    return true;
}

using clock_policy::Rates;

// Only ARM and V3D participate. These fixed-size property messages run
// inside the same mailbox transaction as the decision to change a rate.
template<uint32_t Id>
uint32_t clock_locked(uint32_t hz, uint32_t turbo = 0) noexcept {
    static_assert(Id == kClkArm || Id == kClkV3d);
    if (!hz) {
        property::Tag<2> read(kTagGetClockRate, Id);
        return property::single(call_property_locked, read) ? read.data[1] : 0;
    }
    property::Tag<3> write(kTagSetClockRate, Id, hz, turbo);
    if (!property::single(call_property_locked, write)) return 0;
    if constexpr (Id == kClkArm) cpu_report::acknowledged(write.data[1]);
    return write.data[1];
}

bool clock_limited() noexcept {
    return __atomic_load_n(&g.thermal_throttled, __ATOMIC_ACQUIRE);
}

Rates apply_locked(bool arm, bool v3d, bool read_back) noexcept {
    const bool hot = clock_limited();
    const bool governed = __atomic_load_n(&g.arm_governed, __ATOMIC_ACQUIRE);
    const Rates rates = g.clocks.writes(hot, governed, arm, v3d);
    __atomic_store_n(&g.arm_ceiling, g.clocks.limits(hot).arm, __ATOMIC_RELEASE);
    Rates actual{};
    if (rates.arm || read_back) actual.arm = clock_locked<kClkArm>(rates.arm);
    if (rates.v3d || read_back) actual.v3d = clock_locked<kClkV3d>(rates.v3d);
    return actual;
}

void thermal_watchdog_thread(void *) {
    constexpr uint64_t kPmPhys = 0x107d200000ULL;
    constexpr uint32_t kPmPassword = 0x5a000000u;
    constexpr uint32_t kPmRstc = 0x1cu;
    constexpr uint32_t kPmWdog = 0x24u;
    MmioRegion pm_wdt{};
    uint32_t wdt_sec = 0u;
    if (kpi_PE_parse_boot_argn("pi5_hw_wdt", &wdt_sec, sizeof(wdt_sec)) && wdt_sec != 0u) {
        if (wdt_sec == 1u) wdt_sec = 15u;
        else if (wdt_sec < 5u) wdt_sec = 5u;
        else if (wdt_sec > 15u) wdt_sec = 15u;
        if (pm_wdt.map(kPmPhys, 0x1000u)) {
            pm_wdt.wr32(kPmWdog, kPmPassword | (wdt_sec << 16));
            pm_wdt.wr32(kPmRstc, kPmPassword | (pm_wdt.rd32(kPmRstc) & 0xffffffcfu) | 0x20u);
            klog("[pectin:wdt] BCM2712 hardware watchdog armed (timeout=%us, pet=5s)\n", wdt_sec);
        }
    }
    for (;;) {
        kpi_IOSleep(5000u);
        if (pm_wdt.valid()) pm_wdt.wr32(kPmWdog, kPmPassword | (wdt_sec << 16));
        uint32_t temp = 0;
        if (!get_temperature(&temp)) continue;
        const bool hot = clock_policy::Policy::throttled(clock_limited(), temp);
        if (hot == clock_limited()) continue; // sole writer
        kpi_IOLockLock(g.lock);
        __atomic_store_n(&g.thermal_throttled, hot, __ATOMIC_RELEASE);
        const Rates cap = g.clocks.limits(hot);
        apply_locked(true, true, false);
        kpi_IOLockUnlock(g.lock);
        klog("[pectin:thermal] %u mC, ARM/V3D limits %u/%u MHz\n",
             temp, cap.arm / 1000000u, cap.v3d / 1000000u);
    }
}

}  // namespace

bool prepare() noexcept {
    if (g.ready) return true;
    g.lock = kpi_IOLockAlloc();
    if (!g.lock) return false;
    if (!g.reg.map(kVcMboxPhys, 0x1000u) || !g.dma.map(kMboxDmaPhys, 0x1000u)) {
        klog("[pectin:mailbox] failed to map VideoCore mailbox MMIO/DMA\n");
        kpi_IOLockFree(g.lock);
        g.lock = nullptr;
        return false;
    }
    g.ready = true;
    return true;
}

bool init() noexcept {
    if (g.initialized) return true;
    if (!prepare()) return false;

    uint32_t arm_cur = 0, arm_meas = 0, v3d_cur = 0, core_cur = 0, emmc_cur = 0;
    uint32_t temp = 0, max_temp = 0, throttled = 0;
    query_no_id(kTagGetBoardRev, &g.board_rev);
    query_u32(kTagGetClockRate, kClkArm, &arm_cur);
    query_u32(kTagGetClockMeasured, kClkArm, &arm_meas);
    query_u32(kTagGetMinClockRate, kClkArm, &g.clocks.arm.low);
    query_u32(kTagGetMaxClockRate, kClkArm, &g.clocks.arm.high);
    query_u32(kTagGetClockRate, kClkV3d, &v3d_cur);
    query_u32(kTagGetMinClockRate, kClkV3d, &g.clocks.v3d.low);
    query_u32(kTagGetMaxClockRate, kClkV3d, &g.clocks.v3d.high);
    query_u32(kTagGetClockRate, kClkCore, &core_cur);
    query_u32(kTagGetMaxClockRate, kClkCore, &g.core_max_hz);
    query_u32(kTagGetClockRate, kClkEmmc2, &emmc_cur);
    probe_hevc_clock();
    query_u32(kTagGetTemperature, 0u, &temp);
    query_u32(kTagGetMaxTemp, 0u, &max_temp);
    query_u32(kTagGetThrottled, 0u, &throttled);

    klog("[pectin:mailbox] BCM2712 rev=0x%x temp=%u.%u C (max=%u.%u C) throttled=0x%x\n",
              g.board_rev, temp / 1000u, (temp % 1000u) / 100u,
              max_temp / 1000u, (max_temp % 1000u) / 100u, throttled);
    klog("[pectin:mailbox] CLOCKS ARM=%u/%u MHz (meas=%u) V3D=%u/%u MHz CORE=%u/%u MHz EMMC2=%u MHz\n",
              arm_cur / 1000000u, g.clocks.arm.high / 1000000u, arm_meas / 1000000u,
              v3d_cur / 1000000u, g.clocks.v3d.high / 1000000u,
              core_cur / 1000000u, g.core_max_hz / 1000000u, emmc_cur / 1000000u);

    uint32_t req_arm_mhz = 0, req_v3d_mhz = 0;
    kpi_PE_parse_boot_argn("pi5_arm_mhz", &req_arm_mhz, sizeof(req_arm_mhz));
    kpi_PE_parse_boot_argn("pi5_v3d_mhz", &req_v3d_mhz, sizeof(req_v3d_mhz));

    isp_boot(false);
    hevc_bracket(false);
    kpi_IOLockLock(g.lock);
    g.clocks.start({req_arm_mhz, req_v3d_mhz});
    const Rates boot = apply_locked(true, true, false);
    kpi_IOLockUnlock(g.lock);
    udelay(2000u);
    klog("[pectin:clock] firmware acknowledged ARM/V3D %u/%u MHz\n",
         boot.arm / 1000000u, boot.v3d / 1000000u);
    hevc_bracket(true);
    isp_boot(true);
    klog("[pectin:mailbox] Starting thermal watchdog thread...\n");
    kpi_IOCreateThread(thermal_watchdog_thread, nullptr);
    g.initialized = true;
    (void)g.avs_tmon.map(0x107d542000ULL, 0x300u);
    cpu_dvfs_start();
    klog("[pectin:mailbox] Mailbox ready!\n");
    return true;
}

bool is_ready() noexcept { return g.ready; }

bool hevc_clock_owned() noexcept {
    const bool is_bcm2712 = ((g.board_rev & (1u << 23)) != 0u) && (((g.board_rev >> 12) & 0xfu) == 4u);
    return g.ready && g.hevc_claimed && is_bcm2712 &&
        __atomic_load_n(&bracket_on,__ATOMIC_ACQUIRE)==3u &&
        __atomic_load_n(&isp_history,__ATOMIC_ACQUIRE)==3u;
}
bool fixture_clocks_live() noexcept {
    return hevc_clock_owned() && !__atomic_load_n(&g.thermal_throttled,__ATOMIC_ACQUIRE);
}
bool hevc_clock_hold(bool require_on,uint32_t *version,volatile uint32_t **mapping) noexcept {
    uint32_t enabled = 1u;
    (void)kpi_PE_parse_boot_argn("pi5_hevc_hold", &enabled, sizeof(enabled));
    if (!g.ready || enabled == 0u) return false;
    // Serialize ownership with any generic setter already on the mailbox.
    kpi_IOLockLock(g.lock);
    const bool taken=g.hevc_claimed;
    g.hevc_claimed=true;
    kpi_IOLockUnlock(g.lock);
    if (taken) return false;
    MmioRegion regs;
    if (!require_on || !mapping || !version || !fixture_clocks_live() ||
        !regs.map(hevc::codec_base,65536u)) return false;
    *mapping=reinterpret_cast<volatile uint32_t *>(regs.raw());
    klog("[pectin:hevc] clock check revision=%u\n",uint32_t(require_on));
    HoldReport r{};
    LinuxClock d;
    mem_zero(&d,sizeof(d));
    const auto status=static_cast<uint32_t>(require_on ? hold_once(r,true) : linux_hold(r,d));
    if (!status && require_on) *version=regs.rd32(hevc::version_offset);
    klog("[pectin:hevc] hold=%u state=%u/%u/%u cmd=0x%x hz=%u\n",
         status,r.initial.state,r.enabled.state,r.final.state,r.cmdLength,r.hz);
    if (auto *pe=kpi_IOService_getPlatform()) {
        auto put=[pe](const char *key,uint32_t value) {
            kpi_IORegistryEntry_setPropU64(pe,key,value,32u);
        };
        put("Pi5HEVCHoldTemp",r.temperature);
        put("Pi5HEVCHoldThermalReply",r.tl);
        put("Pi5HEVCHoldThrottleReply",r.vl);
        put("Pi5HEVCHoldMaxReply",r.ml);
        put("Pi5HEVCHoldThrottle",r.throttle);
        put("Pi5HEVCHoldMax",r.maximum);
        if (r.initial.rate) {
            put("Pi5HEVCHoldInitial",r.initial.state);
            put("Pi5HEVCHoldInitialRate",r.initial.rate);
        }
        if (r.setLength) {
            put("Pi5HEVCHoldSetLength",r.setLength);
            put("Pi5HEVCHoldSetId",r.setId);
            put("Pi5HEVCHoldSetState",r.setState);
        }
        if (r.enabled.rate) {
            put("Pi5HEVCHoldEnabled",r.enabled.state);
            put("Pi5HEVCHoldRate",r.enabled.rate);
        }
        put("Pi5HEVCHoldCmdLength",r.cmdLength);
        put("Pi5HEVCHoldCmdStatus",r.cmdStatus);
        if (r.hz) put("Pi5HEVCHoldHz",r.hz);
        if (r.final.rate) {
            put("Pi5HEVCHoldFinal",r.final.state);
            put("Pi5HEVCHoldFinalRate",r.final.rate);
        }
        if (!require_on) {
            put("Pi5HEVCLinuxValid",d.valid);
            put("Pi5HEVCLinuxTag",d.lastTag);
            put("Pi5HEVCLinuxReply",d.lastReply);
            put("Pi5HEVCLinuxId",d.lastId);
            if (d.valid&4u) put("Pi5HEVCLinuxFirstUs",d.firstUs);
            if (d.valid&8u) put("Pi5HEVCLinuxFirstHz",d.earlyHz);
            if (d.valid&16u) put("Pi5HEVCLinuxDelayedUs",d.delayedUs);
            if (d.valid&32u) put("Pi5HEVCLinuxDelayedHz",r.hz);
            if (d.valid&64u) {
                put("Pi5HEVCLinuxAfter",d.after.state);
                put("Pi5HEVCLinuxAfterRate",d.after.rate);
            }
        }
        put("Pi5HEVCHoldResult",status);
    }
    return status==0u;
}


bool isp_clock_check(IspClockReport &r) noexcept {
    mem_zero(&r,sizeof(r));
    auto rc=isp_requested() ? isp_sample(r) : IspResult::missingProbe;
    r.history=__atomic_load_n(&isp_history,__ATOMIC_ACQUIRE);
    if (rc==IspResult::ok) {
        if (r.history&4u) rc=IspResult::hostChange;
        else if (r.history!=3u) rc=IspResult::incompleteHistory;
        else if (r.rate1!=isp_boot_rate) rc=IspResult::changedRate;
    }
    if (rc!=IspResult::ok) __atomic_fetch_or(&isp_history,4u,__ATOMIC_RELEASE);
    r.result=static_cast<uint32_t>(rc);
    return rc==IspResult::ok;
}

void isp_clock_publish(const IspClockReport &r) noexcept {
    isp_publish(r,2u);
}

bool set_clock_state(uint32_t clk_id, uint32_t state) noexcept {
    if (clk_id == 7) __atomic_fetch_or(&isp_history, 4u, __ATOMIC_RELEASE);
    if (display_properties::clock(clk_id))
        return display_properties::set_state(call_property, clk_id, state);
    property::Tag<2> request(kTagSetClockState, clk_id, state);
    return property::single(call_property, request);
}

bool set_clock_rate(uint32_t clk_id, uint32_t rate_hz, uint32_t skip_turbo,
                    uint32_t *actual_hz) noexcept {
    if (clk_id == 7) __atomic_fetch_or(&isp_history, 4u, __ATOMIC_RELEASE);
    if (display_properties::clock(clk_id))
        return display_properties::set_rate(call_property, clk_id, rate_hz, skip_turbo, actual_hz);
    property::Tag<3> request(kTagSetClockRate, clk_id, rate_hz, skip_turbo);
    if (!property::single(call_property, request)) return false;
    if (actual_hz) *actual_hz = request.data[1];
    return true;
}

bool get_clock_rate(uint32_t clk_id, uint32_t *out_hz) noexcept {
    if (display_properties::clock(clk_id))
        return display_properties::configured(call_property, clk_id, out_hz);
    return query_u32(kTagGetClockRate, clk_id, out_hz);
}

bool get_max_clock_rate(uint32_t clk_id, uint32_t *out_hz) noexcept {
    if (display_properties::clock(clk_id))
        return display_properties::maximum(call_property, clk_id, out_hz);
    return query_u32(kTagGetMaxClockRate, clk_id, out_hz);
}

bool get_clock_measured(uint32_t clk_id, uint32_t *out_hz) noexcept {
    return query_u32(kTagGetClockMeasured, clk_id, out_hz);
}

bool get_temperature(uint32_t *out_millic) noexcept {
    if (g.avs_tmon.valid()) {
        const uint32_t v = g.avs_tmon.rd32(0x200u);
        if ((v & 0x400u) != 0u) {
            const int32_t mc = 450000 - 550 * static_cast<int32_t>(v & 0x3ffu);
            if (mc > 0 && mc < 150000) {
                if (out_millic) *out_millic = static_cast<uint32_t>(mc);
                return true;
            }
        }
    }
    return query_u32(kTagGetTemperature, 0u, out_millic);
}

bool get_physical_wh(uint32_t *out_w, uint32_t *out_h) noexcept {
    property::Tag<2> size(0x40003);
    if (!property::single(call_property, size) || !size.data[0] || !size.data[1]) return false;
    if (out_w) *out_w = size.data[0];
    if (out_h) *out_h = size.data[1];
    return true;
}

namespace {
FbAllocDiag g_fb_diag{};
}  // namespace

const FbAllocDiag &last_fb_alloc_diag() noexcept { return g_fb_diag; }

bool alloc_framebuffer(uint32_t width, uint32_t height, uint32_t depth,
                       FramebufferInfo &out, bool double_buffer) noexcept {
    if (!g.ready) return false;
    return property::framebuffer(call_property, width, height, depth, double_buffer, out, g_fb_diag);
}

bool set_virtual_offset(uint32_t x, uint32_t y) noexcept {
    property::Tag<2> request(0x48009, x, y);
    return property::single(call_property, request);
}

bool wait_vsync() noexcept {
    property::Tag<1> request(0x4800e, 0);
    return property::single(call_property, request);
}

bool blank_screen(bool blank) noexcept {
    property::Tag<1> request(0x40002, blank);
    return property::single(call_property, request);
}

bool blank_screen_on_display(uint32_t index, bool blank) noexcept {
    if (!g.ready || index > 1) return false;
    platform::ScopedIoLock selection(g.lock);
    return property::blank_selected(call_property_locked, index, blank);
}

uint32_t get_num_displays() noexcept {
    if (!g.ready) return 1u;
    uint32_t count = 0u;
    return query_display_count(count) && count != 0u ? count : 1u;
}

// Restrict this check to fixed single-tag display reads. The shared
// decoder also serves requests that intentionally retain partial data.
static bool display_word(property::Tag<1> tag, uint32_t &out) noexcept {
    const auto checked = [&](uint32_t *words, uint32_t count) noexcept {
        return call_property(words, count) &&
               display_guard::frame(words, count, tag.id, sizeof(tag.data), sizeof(tag.data));
    };
    if (!property::single(checked, tag) || !tag.replied()) return false;
    out = tag.data[0];
    return true;
}

bool query_display_count(uint32_t &count) noexcept {
    return display_word(property::Tag<1>(0x40013), count);
}

bool get_display_id(uint32_t index, uint32_t &id) noexcept {
    return display_word(property::Tag<1>(0x40016, index), id);
}

bool get_display_settings(uint32_t index, DisplaySettings &settings) noexcept {
    // The first payload word selects the display without changing SET_DISPLAY_NUM.
    // Raspberry Pi Linux uses GET_DISPLAY_SETTINGS with a 64-byte value buffer.
    constexpr uint32_t kPayloadBytes = 64u;
    uint32_t req[6u + kPayloadBytes / sizeof(uint32_t)] = {
        sizeof(req), 0u, 0x00040014u, kPayloadBytes, 0u, index,
    };
    constexpr uint32_t words = sizeof(req) / sizeof(req[0]);
    if (!call_property(req, words) ||
        !display_guard::frame(req, words, 0x40014u, kPayloadBytes, 7u * sizeof(uint32_t)) ||
        (req[4] & 0x7fffffffu) > kPayloadBytes || req[5] != index) return false;
    settings = {req[6], req[7], req[8], req[9], req[10], req[11]};
    return true;
}

bool set_display_num(uint32_t display_id) noexcept {
    property::Tag<1> request(0x48013, display_id);
    return property::single(call_property, request);
}

bool get_edid_block(uint32_t block_num, uint8_t out_block[128]) noexcept {
    return display_properties::edid(call_property, block_num, out_block);
}

namespace {

/* BCM2712 HDMI DDC Broadcom STB I2C controllers (bcm2712.dtsi: brcm,brcmstb-i2c). */
constexpr uint32_t kBscRegCtl = monitor_controller::control;
constexpr uint32_t kBscRegIicEn = monitor_controller::command;
constexpr uint32_t kBscRegCtlHi = monitor_controller::format;
using MonitorBus = bus_contract::Policy<0x80, 0x30, monitor_controller::done, monitor_controller::rejected>;

static_assert(MonitorBus::complete(0x43) && MonitorBus::complete(0x03) &&
              !MonitorBus::complete(0x47));
static_assert([] {
    for (unsigned port = 0; port < 2; ++port) {
        bus_contract::Resource r{};
        if (!bus_contract::lookup(port, r) || r.size < kBscRegCtlHi + sizeof(uint32_t))
            return false;
    }
    return true;
}());

constexpr uint32_t ddc_clock_bits(uint32_t control) noexcept {
    return MonitorBus::transfer_clock(control);
}

bool edid_block_checksum_ok(const uint8_t block[128]) noexcept {
    uint8_t sum = 0u;
    for (uint32_t i = 0; i < 128u; ++i) sum = static_cast<uint8_t>(sum + block[i]);
    return sum == 0u;
}

bool edid_block0_header_ok(const uint8_t block[128]) noexcept {
    static constexpr uint8_t kHeader[8] = {0x00u, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0x00u};
    for (uint32_t i = 0; i < 8u; ++i) {
        if (block[i] != kHeader[i]) return false;
    }
    return edid_block_checksum_ok(block);
}

/* One ml_io_map per DDC controller for the life of the kernel (read_ddc_edid used to map on
 * every call; the hot-plug monitor reads EDID and probes repeatedly). Only the display driver
 * touches these controllers: register_display() at boot, then its monitor thread. */
MmioRegion g_ddc[2]{};

bool ddc_region(uint32_t port, MmioRegion &out) noexcept {
    bus_contract::Resource range{};
    if (!bus_contract::lookup(port, range)) return false;
    if (!g_ddc[port].valid() && !g_ddc[port].map(range.base, range.size)) return false;
    out = g_ddc[port];
    return true;
}

bool bsc_ddc_read_block(const MmioRegion &bsc, uint32_t base_off, uint8_t block[128],
                        uint32_t clk_bits, uint32_t *out_st) noexcept {
    for (uint32_t off = 0; off < 128u; off += 32u) {
        if (!monitor_controller::read(bsc, base_off + off, block + off, clk_bits, out_st,
                                      now_usec, udelay)) {
            return false;
        }
    }
    return true;
}

[[gnu::cold, clang::minsize]] void edid_add_timing_full(EdidMode &out, const EdidTiming &t) noexcept {
    if (t.width < 640u || t.width > 4096u || t.height < 480u || t.height > 2160u ||
        t.refresh_mhz < 23000u || t.refresh_mhz > 240000u) {
        return;
    }
    if (t.pclk_hz > 600000000u) return; /* BCM2712 HDMI 2.0 max pixel clock = 600 MHz */
    for (uint32_t i = 0; i < out.timing_count; ++i) {
        auto &e = out.timings[i];
        const uint32_t diff = (e.refresh_mhz > t.refresh_mhz)
            ? (e.refresh_mhz - t.refresh_mhz) : (t.refresh_mhz - e.refresh_mhz);
        if (e.width == t.width && e.height == t.height && diff < 300u) {
            if ((t.flags & kEdidFlagHasDtd) && !(e.flags & kEdidFlagHasDtd)) {
                const bool keep_pref = e.preferred || t.preferred;
                const uint8_t keep_vic = t.vic ? t.vic : e.vic;
                e = t;
                e.preferred = keep_pref;
                e.vic = keep_vic;
                if (keep_pref) e.flags |= kEdidFlagPreferred;
            } else {
                if (t.vic && !e.vic) e.vic = t.vic;
                if (t.preferred && !e.preferred) {
                    e.refresh_mhz = t.refresh_mhz;
                    e.preferred = true;
                    e.flags |= kEdidFlagPreferred;
                }
            }
            return;
        }
    }
    if (out.timing_count >= kEdidMaxTimings) return;
    out.timings[out.timing_count++] = t;
}

[[gnu::cold, clang::minsize]] void fill_cvt_rb(uint32_t w, uint32_t h, uint32_t hz, EdidTiming &t) noexcept {
    mem_zero(&t, sizeof(t));
    if (hz < 24u) hz = 60u;
    const uint32_t h_fp = 48u;
    const uint32_t h_sw = 32u;
    const uint32_t h_bp = 80u;
    const uint32_t h_blank = h_fp + h_sw + h_bp; /* 160 px (VESA CVT-RB standard) */
    const uint32_t h_total = w + h_blank;
    const uint32_t v_fp = 3u;
    uint32_t v_sw = 5u;
    if (w * 3u == h * 4u) v_sw = 4u;
    else if (w * 10u == h * 16u) v_sw = 6u;
    else if (w * 9u != h * 16u) v_sw = 10u;
    /* VESA CVT-RB minimum vertical blanking = 460 us:
     * h_period_est_ns = (1e9 / hz - 460000) / h; v_blank = ceil(460000 / h_period_est_ns). */
    const uint64_t frame_ns = 1000000000ULL / hz;
    const uint64_t active_ns = (frame_ns > 460000ULL) ? (frame_ns - 460000ULL) : (frame_ns / 2ULL);
    uint32_t v_blank = static_cast<uint32_t>((460000ULL * h + active_ns - 1ULL) / active_ns);
    if (v_blank < v_fp + v_sw + 6u) v_blank = v_fp + v_sw + 6u;
    const uint32_t v_total = h + v_blank;
    const uint64_t raw_pclk = static_cast<uint64_t>(h_total) * v_total * hz;
    const uint32_t pclk_hz = static_cast<uint32_t>((raw_pclk / 250000ULL) * 250000ULL);
    const uint64_t total_px = static_cast<uint64_t>(h_total) * v_total;
    t.width = static_cast<uint16_t>(w);
    t.height = static_cast<uint16_t>(h);
    t.h_blank = static_cast<uint16_t>(h_blank);
    t.h_fp = static_cast<uint16_t>(h_fp);
    t.h_sw = static_cast<uint16_t>(h_sw);
    t.v_blank = static_cast<uint16_t>(v_blank);
    t.v_fp = static_cast<uint16_t>(v_fp);
    t.v_sw = static_cast<uint16_t>(v_sw);
    t.pclk_hz = pclk_hz;
    t.refresh_mhz = (total_px > 0ULL) ? static_cast<uint32_t>((static_cast<uint64_t>(pclk_hz) * 1000ULL) / total_px) : (hz * 1000u);
    t.flags = kEdidFlagHasDtd | kEdidFlagHPos; /* CVT-RB: +HSync, -VSync */
}

void edid_add_timing(EdidMode &out, uint32_t w, uint32_t h, uint32_t refresh_mhz, bool preferred) noexcept {
    EdidTiming t;
    const uint32_t hz = (refresh_mhz + 500u) / 1000u;
    fill_cvt_rb(w, h, hz ? hz : 60u, t);
    t.refresh_mhz = refresh_mhz;
    t.preferred = preferred;
    if (preferred) t.flags |= kEdidFlagPreferred;
    edid_add_timing_full(out, t);
}

bool parse_edid_dtd(const uint8_t dtd[18], EdidTiming &out, bool &interlaced,
                    uint32_t *out_h_mm = nullptr, uint32_t *out_v_mm = nullptr) noexcept {
    ::edid::DetailedTiming descriptor{};
    if (!::edid::decode_detailed_timing(dtd, ::edid::detailed_timing_size, descriptor)) return false;
    const auto &h = descriptor.horizontal;
    const auto &v = descriptor.vertical;
    if (!h.active || !v.active) return false;

    const uint32_t periods = uint32_t(h.active + h.blanking) * (v.active + v.blanking);
    out = {};
    out.width = h.active;
    out.height = v.active;
    out.pclk_hz = descriptor.clock_hz();
    out.refresh_mhz = static_cast<uint32_t>(uint64_t{out.pclk_hz} * 1000u / periods);
    out.h_blank = h.blanking;
    out.h_fp = h.front_porch;
    out.h_sw = h.sync_width;
    out.v_blank = v.blanking;
    out.v_fp = v.front_porch;
    out.v_sw = v.sync_width;
    out.flags = kEdidFlagHasDtd;
    if (descriptor.horizontal_polarity() != ::edid::Polarity::negative) out.flags |= kEdidFlagHPos;
    if (descriptor.vertical_polarity() == ::edid::Polarity::positive) out.flags |= kEdidFlagVPos;
    interlaced = descriptor.interlaced();
    if (out_h_mm) *out_h_mm = descriptor.image_width;
    if (out_v_mm) *out_v_mm = descriptor.image_height;
    return true;
}

[[gnu::cold, clang::minsize]] void edid_add_cea_vic(EdidMode &out, uint8_t vic) noexcept {
    /* Exact CEA-861-G progressive video timings (sync polarity +H/+V except VIC 1..3 -H/-V). */
    static constexpr struct {
        uint8_t vic;
        uint16_t w, h, h_fp, h_sw, h_bp, v_fp, v_sw, v_bp;
        uint32_t pclk_khz;
        uint8_t flags;
    } kVic[] = {
        {  1u,  640u,  480u,   16u,  96u,  48u, 10u,  2u, 33u,  25175u, kEdidFlagHasDtd},
        {  2u,  720u,  480u,   16u,  62u,  60u,  9u,  6u, 30u,  27000u, kEdidFlagHasDtd},
        {  3u,  720u,  480u,   16u,  62u,  60u,  9u,  6u, 30u,  27000u, kEdidFlagHasDtd},
        {  4u, 1280u,  720u,  110u,  40u, 220u,  5u,  5u, 20u,  74250u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 16u, 1920u, 1080u,   88u,  44u, 148u,  4u,  5u, 36u, 148500u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 17u,  720u,  576u,   12u,  64u,  68u,  5u,  5u, 39u,  27000u, kEdidFlagHasDtd},
        { 18u,  720u,  576u,   12u,  64u,  68u,  5u,  5u, 39u,  27000u, kEdidFlagHasDtd},
        { 19u, 1280u,  720u,  440u,  40u, 220u,  5u,  5u, 20u,  74250u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 31u, 1920u, 1080u,  528u,  44u, 148u,  4u,  5u, 36u, 148500u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 32u, 1920u, 1080u,  638u,  44u, 148u,  4u,  5u, 36u,  74250u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 33u, 1920u, 1080u,  528u,  44u, 148u,  4u,  5u, 36u,  74250u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 34u, 1920u, 1080u,   88u,  44u, 148u,  4u,  5u, 36u,  74250u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 41u, 1280u,  720u,  440u,  40u, 220u,  5u,  5u, 20u, 148500u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 47u, 1280u,  720u,  110u,  40u, 220u,  5u,  5u, 20u, 148500u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 63u, 1920u, 1080u,   88u,  44u, 148u,  4u,  5u, 36u, 297000u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 64u, 1920u, 1080u,  528u,  44u, 148u,  4u,  5u, 36u, 297000u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 89u, 2560u, 1080u,  548u,  44u, 148u,  4u,  5u, 36u, 185625u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 90u, 2560u, 1080u,  248u,  44u, 148u,  4u,  5u, 11u, 198000u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 91u, 2560u, 1080u,  218u,  44u, 148u,  4u,  5u, 161u, 371250u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 92u, 2560u, 1080u,  548u,  44u, 148u,  4u,  5u, 161u, 495000u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 93u, 3840u, 2160u, 1276u,  88u, 296u,  8u, 10u, 72u, 297000u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 94u, 3840u, 2160u, 1056u,  88u, 296u,  8u, 10u, 72u, 297000u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 95u, 3840u, 2160u,  176u,  88u, 296u,  8u, 10u, 72u, 297000u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 96u, 3840u, 2160u, 1056u,  88u, 296u,  8u, 10u, 72u, 594000u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 97u, 3840u, 2160u,  176u,  88u, 296u,  8u, 10u, 72u, 594000u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 98u, 4096u, 2160u, 1020u,  88u, 296u,  8u, 10u, 72u, 297000u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        { 99u, 4096u, 2160u,  968u,  88u, 128u,  8u, 10u, 72u, 297000u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        {100u, 4096u, 2160u,   88u,  88u, 128u,  8u, 10u, 72u, 297000u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        {101u, 4096u, 2160u,  968u,  88u, 128u,  8u, 10u, 72u, 594000u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
        {102u, 4096u, 2160u,   88u,  88u, 128u,  8u, 10u, 72u, 594000u, kEdidFlagHasDtd | kEdidFlagHPos | kEdidFlagVPos},
    };
    for (const auto &v : kVic) {
        if (v.vic == vic) {
            EdidTiming t;
            mem_zero(&t, sizeof(t));
            t.width = v.w;
            t.height = v.h;
            t.h_fp = v.h_fp;
            t.h_sw = v.h_sw;
            t.h_blank = static_cast<uint16_t>(v.h_fp + v.h_sw + v.h_bp);
            t.v_fp = v.v_fp;
            t.v_sw = v.v_sw;
            t.v_blank = static_cast<uint16_t>(v.v_fp + v.v_sw + v.v_bp);
            t.pclk_hz = v.pclk_khz * 1000u;
            const uint64_t total_px = static_cast<uint64_t>(v.w + t.h_blank) * (v.h + t.v_blank);
            t.refresh_mhz = static_cast<uint32_t>((static_cast<uint64_t>(t.pclk_hz) * 1000ULL) / total_px);
            t.flags = v.flags;
            t.vic = vic;
            edid_add_timing_full(out, t);
            return;
        }
    }
}

[[gnu::cold, clang::minsize]] void edid_parse_cea_block(const uint8_t blk[128], EdidMode &out) noexcept {
    if (blk[0] != 0x02u || !edid_block_checksum_ok(blk)) return;
    out.scan = display::overscan::read(blk);
    const uint32_t dtd_off = blk[2];
    /* 1. CEA-861 Data Block Collection (bytes 4 .. dtd_off-1) */
    if (dtd_off > 4u && dtd_off <= 127u) {
        uint16_t forum_limit = 0;
        uint32_t pos = 4u;
        while (pos < dtd_off) {
            const uint8_t hdr = blk[pos++];
            const uint32_t tag = (hdr >> 5) & 7u;
            const uint32_t len = hdr & 0x1Fu;
            if (pos + len > dtd_off) break;
            if (tag == 2u) { /* Video Data Block (Short Video Descriptors) */
                for (uint32_t i = 0; i < len; ++i) {
                    const uint8_t svd = blk[pos + i];
                    const uint8_t vic = (svd <= 64u || svd >= 193u) ? (svd & 0x7Fu) : svd;
                    edid_add_cea_vic(out, vic);
                }
            } else if (tag == 3u) {
                // Keep the legacy limit separate until the entire collection is known.
                const auto block = sink_caps::inspect_vendor(blk + pos, len);
                if (block.kind == sink_caps::vendor_kind::legacy) {
                    out.is_hdmi = true;
                    if (block.legacy_max_clock.present) {
                        const uint16_t mhz = static_cast<uint16_t>(block.legacy_max_clock.value) * 5u;
                        if (mhz > out.max_tmds_mhz) out.max_tmds_mhz = mhz;
                    }
                    if (len >= 8u && (blk[pos + 7u] & 0x20u) != 0u) {
                        uint32_t voff = 8u;
                        if (blk[pos + 7u] & 0x80u) voff += 2u; /* Latency fields */
                        if (blk[pos + 7u] & 0x40u) voff += 2u; /* Interlaced latency fields */
                        if (voff + 2u <= len) {
                            const uint32_t vic_len = (blk[pos + voff + 1u] >> 5) & 7u;
                            voff += 2u;
                            for (uint32_t i = 0; i < vic_len && (voff + i) < len; ++i) {
                                const uint8_t hvic = blk[pos + voff + i];
                                if (hvic == 1u)      edid_add_cea_vic(out, 95u);
                                else if (hvic == 2u) edid_add_cea_vic(out, 94u);
                                else if (hvic == 3u) edid_add_cea_vic(out, 93u);
                                else if (hvic == 4u) edid_add_cea_vic(out, 98u);
                            }
                        }
                    }
                } else if (block.kind == sink_caps::vendor_kind::forum &&
                           block.status == sink_caps::diagnostic::ok) {
                    out.is_hdmi = true;
                    const uint16_t rate = static_cast<uint16_t>(block.forum_max_rate.value) * 5u;
                    // A zero rate caps TMDS at 340 million characters per second.
                    // Use the lowest limit across duplicate blocks.
                    const uint16_t limit = rate ? rate : 340u;
                    const bool scdc = (block.forum_flags.value & 0x80u) != 0;
                    out.scdc_supported = scdc && (!forum_limit || out.scdc_supported);
                    if (!forum_limit || limit < forum_limit) forum_limit = limit;
                }
            }
            pos += len;
        }
        // A Forum high-rate extension can exceed the classic clock limit.
        // Otherwise retain the smaller explicit ceiling, in either order.
        if (forum_limit && (forum_limit > 340u || !out.max_tmds_mhz || forum_limit < out.max_tmds_mhz))
            out.max_tmds_mhz = forum_limit;
    }
    /* 2. CEA-861 Detailed Timing Descriptors */
    if (dtd_off >= 4u && dtd_off <= 109u) {
        for (uint32_t off = dtd_off; off + 18u <= 127u; off += 18u) {
            EdidTiming dt;
            mem_zero(&dt, sizeof(dt));
            bool intl = false;
            if (parse_edid_dtd(blk + off, dt, intl) && !intl) {
                edid_add_timing_full(out, dt);
            }
        }
    }
}

uint8_t *g_full_edid[2];

/* edid holds the first two blocks. */
[[gnu::cold, clang::minsize]] void edid_read_more(const uint8_t *edid, uint32_t port, unsigned count, EdidMode &out) noexcept {
    MmioRegion bsc{};
    if (count <= 2u || port >= 2u || !ddc_region(port, bsc)) return;
    uint8_t *&full = g_full_edid[port];
    if (!full) full = static_cast<uint8_t *>(kpi_IOMallocData(::edid::max_blocks * ::edid::block_size));
    if (!full) return;
    mem_copy(full, edid, 2u * ::edid::block_size);
    const uint32_t clk_bits = ddc_clock_bits(bsc.rd32(kBscRegCtl));
    for (unsigned n = 2u; n < count; ++n) {
        uint8_t *const block = full + n * ::edid::block_size;
        uint32_t st = 0u;
        bool ok = false;
        for (unsigned attempt = 0u; !ok && attempt < 2u; ++attempt) {
            /* Type 0 is the first block again, from a display that ignored the segment. */
            ok = bsc_ddc_read_block(bsc, n * ::edid::block_size, block, clk_bits, &st) && block[0] &&
                 edid_block_checksum_ok(block);
        }
        klog("[pectin:disp] DDC%u EDID block %u: %s type 0x%x st=0x%x\n", port, n, ok ? "ok" : "unreadable", ok ? block[0] : 0u, st);
        if (!ok) return;
        out.blocks = static_cast<uint8_t>(n + 1u);
        const auto scan = out.scan;
        edid_parse_cea_block(block, out);
        out.scan = scan;
        ::edid::NativeSize native{out.native_w, out.native_h};
        ::edid::read_display_id(block, native, [&](const ::edid::ExtensionTiming &t) {
            if (t.preferred && !native.width) native = {t.width, t.height};
            if (t.clock_khz > 600000u) return;
            EdidTiming e{};
            e.width = t.width;
            e.height = t.height;
            e.h_blank = t.h_blank;
            e.h_fp = t.h_front;
            e.h_sw = t.h_sync;
            e.v_blank = t.v_blank;
            e.v_fp = t.v_front;
            e.v_sw = t.v_sync;
            e.pclk_hz = t.clock_khz * 1000u;
            e.refresh_mhz = static_cast<uint32_t>(uint64_t{e.pclk_hz} * 1000u /
                (uint64_t{uint32_t{t.width} + t.h_blank} * (uint32_t{t.height} + t.v_blank)));
            e.flags = static_cast<uint8_t>(kEdidFlagHasDtd | (t.h_positive ? kEdidFlagHPos : 0u) |
                                           (t.v_positive ? kEdidFlagVPos : 0u));
            edid_add_timing_full(out, e);
        });
        out.native_w = native.width;
        out.native_h = native.height;
    }
}

bool aspect_consistent(uint32_t aw, uint32_t ah, uint32_t bw, uint32_t bh) noexcept {
    if (!aw || !ah || !bw || !bh) return false;
    const uint64_t lhs = static_cast<uint64_t>(aw) * bh;
    const uint64_t rhs = static_cast<uint64_t>(ah) * bw;
    const uint64_t diff = (lhs > rhs) ? (lhs - rhs) : (rhs - lhs);
    return diff * 100ULL <= rhs * 15ULL; /* within 15% */
}

[[gnu::cold, clang::minsize]] bool read_ddc_edid_mask(uint32_t port_mask, uint8_t out_edid[256], uint32_t *out_len,
                        uint32_t *out_port, uint32_t *out_attempts) noexcept {
    if (!out_edid || !out_len) return false;
    *out_len = 0u;
    if (out_attempts) *out_attempts = 0u;
    mem_zero(out_edid, 256u);

    constexpr uint32_t kDdcMaxAttempts   = 3u;
    constexpr uint32_t kDdcRetryDelayMs  = 150u;
    constexpr uint64_t kDdcTotalBudgetUs = 500000ULL;

    struct DdcFailInfo {
        bool mapped;
        bool changed;
        bool rd_ok;
        uint32_t init_ctl;
        uint32_t init_ctlhi;
        uint32_t init_en;
        uint32_t last_st;
        uint8_t hdr[8];
    };

    /* The display driver re-reads EDID on every hot-plug: map the two controllers once. */
    MmioRegion bsc[2]{};
    DdcFailInfo fail[2]{};
    bool any_mapped = false;
    for (uint32_t port = 0; port < 2u; ++port) {
        if ((port_mask & (1u << port)) != 0u && ddc_region(port, bsc[port])) {
            fail[port].mapped = true;
            any_mapped = true;
        }
    }
    if (!any_mapped) return false;

    const uint64_t start_us = now_usec();
    uint32_t attempts_done = 0u;

    for (uint32_t attempt = 1u; attempt <= kDdcMaxAttempts; ++attempt) {
        attempts_done = attempt;
        if (out_attempts) *out_attempts = attempt;

        for (uint32_t port = 0; port < 2u; ++port) {
            if (!bsc[port].valid()) continue;
            const uint32_t init_ctl   = bsc[port].rd32(kBscRegCtl);
            const uint32_t init_ctlhi = bsc[port].rd32(kBscRegCtlHi);
            const uint32_t init_en    = bsc[port].rd32(kBscRegIicEn);
            const uint32_t clk_bits   = ddc_clock_bits(init_ctl);
            // Each block has its own checksum. A swap between blocks can leave
            // both valid. Require a second matching read on this same port.
            fail[port].changed = false;
            unsigned pass = 0u;
            const auto acquire = [&](uint32_t selected, uint8_t *destination) noexcept -> record_pair::acquisition {
                ++pass;
                mem_zero(destination, 256u);
                uint32_t last_st = 0u;
                const bool rd_ok = bsc_ddc_read_block(bsc[selected], 0u, destination, clk_bits, &last_st);
                if (!rd_ok || !edid_block0_header_ok(destination)) {
                    fail[selected].rd_ok      = rd_ok;
                    fail[selected].init_ctl   = init_ctl;
                    fail[selected].init_ctlhi = init_ctlhi;
                    fail[selected].init_en    = init_en;
                    fail[selected].last_st    = last_st;
                    mem_copy(fail[selected].hdr, destination, 8u);
                    bsc[selected].wr32(kBscRegIicEn, 0u);
                    return {false, 0u};
                }

                uint32_t len = 128u;
                if (destination[126] >= 1u) {
                    for (uint32_t ext_try = 0u; ext_try < 2u; ++ext_try) {
                        uint32_t st1 = 0u;
                        if (bsc_ddc_read_block(bsc[selected], 128u, destination + 128u, clk_bits, &st1) &&
                            edid_block_checksum_ok(destination + 128u)) {
                            len = 256u;
                            break;
                        }
                        bsc[selected].wr32(kBscRegIicEn, 0u);
                        mem_zero(destination + 128u, 128u);
                        if (ext_try == 0u) kpi_IOSleep(10u);
                    }
                }
                return {true, len};
            };
            const auto pair = record_pair::compare(port, out_edid, acquire);
            if (pair.state != record_pair::status::agreement) {
                if (pair.state == record_pair::status::different_data) {
                    fail[port].changed = true;
                    klog("[pectin:disp] DDC%u EDID changed during attempt %u\n", port, attempt);
                } else if (pass == 2u) {
                    klog("[pectin:disp] DDC%u EDID confirmation failed on attempt %u\n", port, attempt);
                }
                continue;
            }
            const auto len = static_cast<uint32_t>(pair.length);
            *out_len = len;
            if (out_port) *out_port = port;
            if (attempt > 1u) {
                klog("[pectin:disp] DDC%u EDID probe succeeded on attempt %u/%u (%uB, %llu ms)\n",
                     port, attempt, kDdcMaxAttempts, len,
                     static_cast<unsigned long long>((now_usec() - start_us) / 1000ULL));
            }
            return true;
        }

        if (attempt < kDdcMaxAttempts) {
            const uint64_t elapsed_us = now_usec() - start_us;
            if (elapsed_us >= kDdcTotalBudgetUs) break;
            const uint32_t rem_ms = static_cast<uint32_t>((kDdcTotalBudgetUs - elapsed_us) / 1000ULL);
            if (rem_ms < 20u) break;
            kpi_IOSleep((rem_ms < kDdcRetryDelayMs) ? rem_ms : kDdcRetryDelayMs);
        }
    }

    const uint64_t elapsed_ms = (now_usec() - start_us) / 1000ULL;
    for (uint32_t port = 0; port < 2u; ++port) {
        if (!fail[port].mapped || fail[port].changed) continue;
        klog("[pectin:disp] DDC%u probe failed after %u/%u attempts (%llu ms): init_ctl=0x%x ctlhi=0x%x en=0x%x "
             "rd_ok=%u st=0x%x hdr=%02x%02x%02x%02x %02x%02x%02x%02x\n",
             port, attempts_done, kDdcMaxAttempts, static_cast<unsigned long long>(elapsed_ms),
             fail[port].init_ctl, fail[port].init_ctlhi, fail[port].init_en,
             fail[port].rd_ok ? 1u : 0u, fail[port].last_st,
             fail[port].hdr[0], fail[port].hdr[1], fail[port].hdr[2], fail[port].hdr[3],
             fail[port].hdr[4], fail[port].hdr[5], fail[port].hdr[6], fail[port].hdr[7]);
    }
    return false;
}

} // namespace

bool read_ddc_edid(uint8_t out_edid[256], uint32_t *out_len, uint32_t *out_port,
                   uint32_t *out_attempts) noexcept {
    return read_ddc_edid_mask(3u, out_edid, out_len, out_port, out_attempts);
}

bool read_ddc_edid_on_port(uint32_t port, uint8_t out_edid[256], uint32_t *out_len,
                           uint32_t *out_attempts) noexcept {
    if (port >= 2u) return false;
    return read_ddc_edid_mask(1u << port, out_edid, out_len, nullptr, out_attempts);
}

bool scdc_write(uint32_t port, uint8_t reg, uint8_t val) noexcept {
    MmioRegion bsc{};
    if (!ddc_region(port, bsc)) return false;
    const uint32_t init_ctl = bsc.rd32(kBscRegCtl);
    const uint32_t clk_bits = ddc_clock_bits(init_ctl);
    return monitor_controller::write(bsc, reg, val, clk_bits, now_usec, udelay);
}

void compute_cvt_rb_timing(uint32_t w, uint32_t h, uint32_t hz, EdidTiming &out) noexcept {
    fill_cvt_rb(w, h, hz, out);
}

DdcProbe probe_ddc(uint32_t port, uint8_t out_head[32], uint32_t *out_st) noexcept {
    if (out_st) *out_st = 0u;
    if (!out_head) return DdcProbe::kUnavailable;
    mem_zero(out_head, 32u);
    MmioRegion bsc{};
    if (!ddc_region(port, bsc)) return DdcProbe::kUnavailable;
    const uint32_t init_ctl = bsc.rd32(kBscRegCtl);
    const uint32_t clk_bits = ddc_clock_bits(init_ctl);
    if (!monitor_controller::read(bsc, 0u, out_head, clk_bits, out_st, now_usec, udelay)) {
        bsc.wr32(kBscRegIicEn, 0u);
        return DdcProbe::kNoAnswer;
    }
    static constexpr uint8_t kHeader[8] = {0x00u, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0x00u};
    for (uint32_t i = 0; i < 8u; ++i) {
        if (out_head[i] != kHeader[i]) return DdcProbe::kNotEdid;
    }
    return DdcProbe::kEdid;
}

const uint8_t *full_edid(uint32_t port) noexcept { return g_full_edid[port]; }

[[gnu::cold, clang::minsize]] bool parse_edid_full(const uint8_t *edid, uint32_t edid_len, EdidMode &out, uint32_t ddc_port) noexcept {
    mem_zero(&out, sizeof(out));
    if (!edid || edid_len < 128u || !edid_block0_header_ok(edid)) return false;

    const uint16_t mfg = static_cast<uint16_t>((static_cast<uint16_t>(edid[8]) << 8) | edid[9]);
    out.manufacturer[0] = static_cast<char>(((mfg >> 10) & 0x1Fu) + '@');
    out.manufacturer[1] = static_cast<char>(((mfg >> 5) & 0x1Fu) + '@');
    out.manufacturer[2] = static_cast<char>((mfg & 0x1Fu) + '@');
    out.manufacturer[3] = 0;
    out.product_id = static_cast<uint16_t>(static_cast<uint16_t>(edid[10]) | (static_cast<uint16_t>(edid[11]) << 8));
    out.serial_number = static_cast<uint32_t>(edid[12]) | (static_cast<uint32_t>(edid[13]) << 8) |
                        (static_cast<uint32_t>(edid[14]) << 16) | (static_cast<uint32_t>(edid[15]) << 24);
    out.week_of_manufacture = edid[16];
    out.year_of_manufacture = static_cast<uint16_t>(1990u + edid[17]);
    out.width_cm  = edid[21];
    out.height_cm = edid[22];
    out.features = edid[24];
    out.scan = display::overscan::plain;

    /* 10-bit CIE 1931 chromaticity (edid[25..34]) -> 16.16 fixed point (<< 6) */
    const uint32_t rg_lo = edid[25];
    const uint32_t bw_lo = edid[26];
    out.red_x   = ((static_cast<uint32_t>(edid[27]) << 2) | ((rg_lo >> 6) & 3u)) << 6;
    out.red_y   = ((static_cast<uint32_t>(edid[28]) << 2) | ((rg_lo >> 4) & 3u)) << 6;
    out.green_x = ((static_cast<uint32_t>(edid[29]) << 2) | ((rg_lo >> 2) & 3u)) << 6;
    out.green_y = ((static_cast<uint32_t>(edid[30]) << 2) | (rg_lo & 3u)) << 6;
    out.blue_x  = ((static_cast<uint32_t>(edid[31]) << 2) | ((bw_lo >> 6) & 3u)) << 6;
    out.blue_y  = ((static_cast<uint32_t>(edid[32]) << 2) | ((bw_lo >> 4) & 3u)) << 6;
    out.white_x = ((static_cast<uint32_t>(edid[33]) << 2) | ((bw_lo >> 2) & 3u)) << 6;
    out.white_y = ((static_cast<uint32_t>(edid[34]) << 2) | (bw_lo & 3u)) << 6;

    /* Parse all 4 Block-0 18-byte descriptor slots (DTDs, monitor name 0xFC, range limits 0xFD) */
    bool have_pref = false;
    uint32_t pref_h_mm = 0u, pref_v_mm = 0u;
    for (uint32_t slot = 0; slot < 4u; ++slot) {
        const uint8_t *d = edid + 54u + slot * 18u;
        if (d[0] == 0u && d[1] == 0u && d[2] == 0u && (d[3] == 0xFCu || d[3] == 0xFFu)) {
            char *text = d[3] == 0xFCu ? out.monitor_name : out.serial_text;
            if (!text[0]) {
                uint32_t n = 0u;
                for (; n < 13u; ++n) {
                    const uint8_t ch = d[5u + n];
                    if (ch == 0x0Au || ch == 0x00u) break;
                    text[n] = static_cast<char>(ch);
                }
                while (n > 0u && text[n - 1u] == ' ') --n;
                text[n] = 0;
            }
            continue;
        }
        if (d[0] == 0u && d[1] == 0u && d[2] == 0u && d[3] == 0xFDu) {
            out.min_vrefresh = d[5];
            out.max_vrefresh = d[6];
            out.max_hfreq_khz = d[8];
            if (d[9] > 0u && d[9] != 0xFFu) out.max_pclk_mhz = static_cast<uint16_t>(d[9]) * 10u;
            continue;
        }
        EdidTiming dt;
        mem_zero(&dt, sizeof(dt));
        bool intl = false;
        uint32_t hmm = 0u, vmm = 0u;
        if (parse_edid_dtd(d, dt, intl, &hmm, &vmm) && !intl) {
            if (!have_pref) {
                out.width = dt.width;
                out.height = dt.height;
                out.refresh_mhz = dt.refresh_mhz;
                out.interlaced = false;
                have_pref = true;
                pref_h_mm = hmm;
                pref_v_mm = vmm;
                dt.preferred = true;
                dt.flags |= kEdidFlagPreferred;
            }
            edid_add_timing_full(out, dt);
        }
    }

    /* Optional Block-1 CEA-861 extension (Video Data Block VICs + HDMI 4K VSDB + HF-VSDB + DTDs) */
    if (edid_len >= 256u) {
        edid_parse_cea_block(edid + 128u, out);
        edid_read_more(edid, ddc_port, ::edid::block_count(edid, edid + 128u), out);
    }

    /* High-refresh CVT-RB synthesis for >60 Hz monitors (e.g. 120 Hz / 100 Hz / 75 Hz panels
     * advertising 48-120 Hz via Range Limits 0xFD + HDMI Forum VSDB within BCM2712's 600 MHz cap). */
    if (out.max_vrefresh >= 75u) {
        uint32_t link_max_mhz = out.scdc_supported ? 600u : 340u;
        if (out.max_tmds_mhz && out.max_tmds_mhz < link_max_mhz) link_max_mhz = out.max_tmds_mhz;
        if (out.max_pclk_mhz >= 150u && out.max_pclk_mhz < link_max_mhz) link_max_mhz = out.max_pclk_mhz;
        const uint32_t max_pclk_hz = link_max_mhz * 1000000u;
        const uint32_t max_hfreq_hz = (out.max_hfreq_khz >= 60u) ? (static_cast<uint32_t>(out.max_hfreq_khz) * 1000u) : 255000u;
        static constexpr uint32_t kHighRates[] = {120u, 100u, 75u};
        const uint32_t base_count = out.timing_count;
        for (uint32_t i = 0; i < base_count && i < 8u; ++i) {
            const uint32_t w = out.timings[i].width;
            const uint32_t h = out.timings[i].height;
            if (w < 1280u || h < 720u) continue;
            for (uint32_t hz : kHighRates) {
                if (hz > out.max_vrefresh) continue;
                EdidTiming hi;
                fill_cvt_rb(w, h, hz, hi);
                const uint32_t h_total = hi.width + hi.h_blank;
                const uint32_t hfreq_hz = (h_total > 0u) ? (hi.pclk_hz / h_total) : 0u;
                if (hi.pclk_hz <= max_pclk_hz && hfreq_hz <= max_hfreq_hz) {
                    edid_add_timing_full(out, hi);
                }
            }
        }
    }

    /* Block-0 Standard Timing descriptors (8 entries at bytes 38..53) */
    for (uint32_t i = 0; i < 8u; ++i) {
        const uint8_t b0 = edid[38u + i * 2u];
        const uint8_t b1 = edid[39u + i * 2u];
        if ((b0 == 0x01u && b1 == 0x01u) || (b0 == 0x00u && b1 == 0x00u)) continue;
        const uint32_t w = (static_cast<uint32_t>(b0) + 31u) * 8u;
        const uint32_t ar = (b1 >> 6) & 3u;
        uint32_t h = 0u;
        if (ar == 0u)      h = (w * 10u) / 16u;
        else if (ar == 1u) h = (w * 3u) / 4u;
        else if (ar == 2u) h = (w * 4u) / 5u;
        else               h = (w * 9u) / 16u;
        const uint32_t hz = (static_cast<uint32_t>(b1 & 0x3Fu) + 60u) * 1000u;
        edid_add_timing(out, w, h, hz, false);
    }

    /* Block-0 Established Timings (common progressive VESA modes & refresh rates) */
    if (edid[36] & 0x01u) edid_add_timing(out, 1280u, 1024u, 75000u, false);
    if (edid[36] & 0x02u) edid_add_timing(out, 1024u,  768u, 75000u, false);
    if (edid[36] & 0x04u) edid_add_timing(out, 1024u,  768u, 70000u, false);
    if (edid[36] & 0x08u) edid_add_timing(out, 1024u,  768u, 60000u, false);
    if (edid[36] & 0x40u) edid_add_timing(out,  800u,  600u, 75000u, false);
    if (edid[36] & 0x80u) edid_add_timing(out,  800u,  600u, 72000u, false);
    if (edid[35] & 0x01u) edid_add_timing(out,  800u,  600u, 60000u, false);
    if (edid[35] & 0x04u) edid_add_timing(out,  640u,  480u, 75000u, false);
    if (edid[35] & 0x08u) edid_add_timing(out,  640u,  480u, 72000u, false);
    if (edid[35] & 0x20u) edid_add_timing(out,  640u,  480u, 60000u, false);

    if (!have_pref && out.timing_count > 0u) {
        out.width = out.timings[0].width;
        out.height = out.timings[0].height;
        out.refresh_mhz = out.timings[0].refresh_mhz;
        have_pref = true;
    }

    /* Sanity-check Block-0 physical size (cm) against native pixel aspect ratio.
     * Some HDMI capture bridges / cloned EDIDs (e.g. LT6911UXC) put 5:4 cm (47x39)
     * in bytes 21..22 while DTD #0 is 1920x1080 (597x336 mm, 16:9), which tricks
     * macOS SkyLight into picking 1280x1024 as native and hiding 16:9 HiDPI modes. */
    if (have_pref && !aspect_consistent(out.width_cm, out.height_cm, out.width, out.height)) {
        if (pref_h_mm >= 100u && pref_v_mm >= 100u &&
            aspect_consistent(pref_h_mm, pref_v_mm, out.width, out.height)) {
            out.width_cm  = (pref_h_mm + 5u) / 10u;
            out.height_cm = (pref_v_mm + 5u) / 10u;
        } else {
            out.height_cm = 30u;
            out.width_cm  = (30u * out.width + (out.height / 2u)) / out.height;
        }
    }

    out.valid = have_pref;
    return have_pref;
}

bool parse_edid_preferred_mode(const uint8_t edid[128], EdidMode &out) noexcept {
    return parse_edid_full(edid, 128u, out);
}

bool get_rtc_reg(uint32_t reg_id, uint32_t *out_val) noexcept {
    if (!g.ready || !out_val || !rtc::is_valid_reg_id(reg_id)) return false;
    uint32_t req[rtc::kMboxRtcWords];
    rtc::build_get_rtc_reg_request(reg_id, req);
    const bool call_ok = call_property(req, rtc::kMboxRtcWords);
    const bool ok = call_ok && rtc::parse_get_rtc_reg_response(req, *out_val);
    if (!ok) {
        static uint32_t s_rtc_get_fail_logs = 0u;
        if (s_rtc_get_fail_logs < 8u) {
            ++s_rtc_get_fail_logs;
            klog("[pectin:rtc] get_rtc_reg(reg=%u) failed: call_ok=%u status=0x%08x tag=0x%08x "
                 "resp=0x%08x val0=0x%08x val1=0x%08x\n",
                 reg_id, call_ok ? 1u : 0u, req[1], req[2], req[4], req[5], req[6]);
        }
    }
    return ok;
}

bool set_rtc_reg(uint32_t reg_id, uint32_t val) noexcept {
    if (!g.ready || !rtc::is_valid_reg_id(reg_id)) return false;
    uint32_t req[rtc::kMboxRtcWords];
    rtc::build_set_rtc_reg_request(reg_id, val, req);
    const bool call_ok = call_property(req, rtc::kMboxRtcWords);
    const bool ok = call_ok && rtc::parse_set_rtc_reg_response(req);
    if (!ok) {
        static uint32_t s_rtc_set_fail_logs = 0u;
        if (s_rtc_set_fail_logs < 8u) {
            ++s_rtc_set_fail_logs;
            klog("[pectin:rtc] set_rtc_reg(reg=%u, val=%u) failed: call_ok=%u status=0x%08x "
                 "tag=0x%08x resp=0x%08x val0=0x%08x val1=0x%08x\n",
                 reg_id, val, call_ok ? 1u : 0u, req[1], req[2], req[4], req[5], req[6]);
        }
    }
    return ok;
}

bool get_board_mac(uint8_t out_mac[6]) noexcept {
    return get_board_mac(out_mac, nullptr);
}

bool get_board_mac(uint8_t out_mac[6], uint32_t *tag_response) noexcept {
    if (tag_response) *tag_response = 0u;
    if (!g.ready || !out_mac) return false;
    uint32_t req[8] = {32u, 0u, kTagGetBoardMac, 8u, 0u, 0u, 0u, 0u};
    const bool success = call_property(req, 8u);
    if (tag_response) *tag_response = req[4];
    if (!success || (req[4] & 0x80000000u) == 0u) return false;
    const auto *b = reinterpret_cast<const uint8_t *>(&req[5]);
    for (uint32_t i = 0; i < 6u; ++i) out_mac[i] = b[i];
    return (out_mac[0] | out_mac[1] | out_mac[2] | out_mac[3] | out_mac[4] | out_mac[5]) != 0u;
}

bool get_board_rev(uint32_t *out_rev) noexcept {
    if (!out_rev) return false;
    *out_rev = 0u;
    if (!g.ready) return false;
    if (g.board_rev != 0u) {
        *out_rev = g.board_rev;
        return true;
    }
    uint32_t rev = 0u;
    if (!query_no_id(kTagGetBoardRev, &rev) || rev == 0u) return false;
    g.board_rev = rev;
    *out_rev = rev;
    return true;
}

bool get_board_serial(uint64_t *out_serial) noexcept {
    if (!out_serial) return false;
    *out_serial = 0u;
    if (!g.ready) return false;
    uint32_t req[8] = {32u, 0u, kTagGetBoardSerial, 8u, 0u, 0u, 0u, 0u};
    if (!call_property(req, 8u)) return false;
    if ((req[4] & 0x80000000u) == 0u || (req[4] & 0x7fffffffu) < 8u) return false;
    const uint64_t serial = static_cast<uint64_t>(req[5]) | (static_cast<uint64_t>(req[6]) << 32);
    if (serial == 0u) return false;
    *out_serial = serial;
    return true;
}

bool get_otp_private_key(uint8_t out_key[32]) noexcept {
    if (!out_key) return false;
    mem_zero(out_key, 32u);
    if (!g.ready) return false;
    /* Read-only GET_PRIVATE_OTP (0x00030081): 16 words total (64 bytes), value buffer 40 bytes
     * {start_row=0, num_rows=8, 8 x 32-bit key words}. Blank on stock Pi 5 -> returns all zeros. */
    uint32_t req[16] = {
        64u, 0u, kTagGetPrivateOtp, 40u, 40u, 0u, 8u,
        0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u,
    };
    bool ok = false;
    if (g.lock) {
        kpi_IOLockLock(g.lock);
        ok = call_property_locked(req, 16u);
        auto *dma = reinterpret_cast<volatile uint32_t *>(g.dma.raw());
        for (uint32_t i = 0; i < 16u; ++i) dma[i] = 0u;
        __asm__ volatile("dsb sy" ::: "memory");
        kpi_IOLockUnlock(g.lock);
    }
    bool valid = false;
    if (ok && (req[4] & 0x80000000u) != 0u && (req[4] & 0x7fffffffu) >= 40u &&
        req[5] == 0u && req[6] == 8u) {
        uint32_t acc = 0u;
        for (uint32_t i = 0; i < 8u; ++i) {
            const uint32_t w = req[7u + i];
            acc |= w;
            out_key[4u * i]      = static_cast<uint8_t>(w);
            out_key[4u * i + 1u] = static_cast<uint8_t>(w >> 8);
            out_key[4u * i + 2u] = static_cast<uint8_t>(w >> 16);
            out_key[4u * i + 3u] = static_cast<uint8_t>(w >> 24);
        }
        valid = (acc != 0u);
    }
    auto *v = reinterpret_cast<volatile uint32_t *>(req);
    for (uint32_t i = 0; i < 16u; ++i) v[i] = 0u;
    if (!valid) mem_zero(out_key, 32u);
    return valid;
}

bool gencmd(const char *cmd, char *out, uint32_t out_len, uint32_t *out_status) noexcept {
    if (out && out_len) out[0] = '\0';
    if (!g.ready || !cmd || !out || out_len < 2u) return false;
    uint32_t len = 0;
    while (cmd[len]) ++len;
    if (len + 1u >= kGencmdMaxString) return false;

    /* Layout used by vcgencmd: {size, code, tag, buf_len, req_len, status, string[1024], end}. */
    constexpr uint32_t kWords = 6u + kGencmdMaxString / 4u + 1u;
    static_assert(kWords * 4u <= kMboxDmaBytes, "gencmd request must fit the DMA arena");
    uint32_t req[kWords];   /* ~1 KiB: boot-time only, called from the kext's init thread */
    mem_zero(req, sizeof(req));
    req[0] = kWords * 4u;
    req[2] = kTagGetGencmdResult;
    req[3] = kGencmdMaxString;
    auto *str = reinterpret_cast<char *>(&req[6]);
    for (uint32_t i = 0; i < len; ++i) str[i] = cmd[i];
    if (!call_property(req, kWords)) return false;
    if ((req[4] & 0x80000000u) == 0u) return false;   /* tag not answered */
    if (out_status) *out_status = req[5];
    uint32_t i = 0;
    for (; i + 1u < out_len && i < kGencmdMaxString && str[i]; ++i) out[i] = str[i];
    out[i] = '\0';
    return true;
}

uint32_t restore_v3d_clock() noexcept {
    if (!g.ready) return 0;
    kpi_IOLockLock(g.lock);
    const uint32_t hz = apply_locked(false, true, false).v3d;
    kpi_IOLockUnlock(g.lock);
    return hz;
}

void query_telemetry(Telemetry &out) noexcept {
    mem_zero(&out, sizeof(out));
    out.board_rev = g.board_rev;
    out.arm_max_hz = g.clocks.arm.high;
    out.v3d_max_hz = g.clocks.v3d.high;
    if (!g.ready) return;
    query_u32(kTagGetClockRate, kClkArm, &out.arm_cur_hz);
    query_u32(kTagGetClockMeasured, kClkArm, &out.arm_meas_hz);
    query_u32(kTagGetClockRate, kClkV3d, &out.v3d_cur_hz);
    query_u32(kTagGetClockMeasured, kClkV3d, &out.v3d_meas_hz);
    query_u32(kTagGetTemperature, 0u, &out.temp_millic);
    query_u32(kTagGetThrottled, 0u, &out.throttled);
}

void set_target_clocks(uint32_t arm_mhz, uint32_t v3d_mhz,
                       uint32_t *actual_arm_mhz, uint32_t *actual_v3d_mhz) noexcept {
    Rates actual{};
    if (g.ready) {
        kpi_IOLockLock(g.lock);
        g.clocks.update({arm_mhz, v3d_mhz});
        actual = apply_locked(arm_mhz != 0, v3d_mhz != 0, true);
        kpi_IOLockUnlock(g.lock);
    }
    if (actual_arm_mhz) *actual_arm_mhz = actual.arm / 1000000u;
    if (actual_v3d_mhz) *actual_v3d_mhz = actual.v3d / 1000000u;
}

/* ===================== Cortex-A76 idle <-> boost governor =====================
 *
 * Clock: SET_CLOCK_RATE(ARM) through the property mailbox, as Linux's clk-raspberrypi does for
 * cpufreq on this board. The firmware owns the PLL change, the voltage (Pi 5 DVFS is always on,
 * "effectively mode 3") and its own over-temperature / under-voltage protection.
 *
 * Turbo: every request passes skip_turbo = 0, exactly as Linux's clk-raspberrypi does (it sends
 * disable_turbo = 0 in every SET_CLOCK_RATE and never uses SET_TURBO/GET_TURBO). The firmware
 * then ties its turbo state to the ARM request: the maximum turns turbo on, anything lower turns
 * it off and runs the ARM clock at the requested rate. With skip_turbo = 1 the turbo state is
 * left alone, and while it is on the ARM clock stays at the turbo rate: live, first governor boot,
 * "probe 1500 MHz: set=1 ack=2400 ... turbo=1". Turning turbo off may also lower the other
 * clocks the firmware groups with it ("disabling sets GPU clocks to minimum"). Linux's own
 * drivers then ask for the V3D and CORE rates they need; here the kext already owns V3D at
 * the current thermal-adjusted V3D target, so after each ARM change the
 * governor re-requests that V3D rate if the firmware moved it (dvfs_keep_v3d). CORE is never
 * written by the kext: the self-test checks it does not move, and otherwise stays off.
 * The rate the firmware acknowledges is what is recorded and published, never the request, and
 * GET_CLOCK_MEASURED is published next to it.
 *
 * Load: XNU's own per-processor idle accounting (processor_info PROCESSOR_CPU_LOAD_INFO, the
 * counters top/Activity Monitor show). The vma2 kernel has no CLPC/PMGR: there is no Apple
 * performance controller to feed, and macOS on arm64 publishes no CPU frequency (no
 * hw.cpufrequency, no "Processor Speed" in System Information). The governor's state is
 * therefore published as plain IORegistry properties on the platform expert (Pi5CPU*), read
 * from the firmware, never derived.
 *
 * Boot: 60 s at the boot clock (like the firmware's initial_turbo = 60), then a one-time
 * self-test at the lowest and highest level (firmware readback, a timed instruction loop and
 * the system counter against the SoC's 1 MHz timer). Any inconsistency turns the governor off
 * and restores the previous fixed clock. Boot-args: pi5_dvfs=0 (off), pi5_dvfs_ms (sampling
 * period, default 100), pi5_dvfs_up (up threshold %, default 50), pi5_dvfs_down (sampling
 * down factor, default 50), pi5_dvfs_pmic_s (rail telemetry period, default 30, 0 = off). */

namespace {

namespace dv = pectin::dvfs;

constexpr uint32_t kDvfsBootHoldMs  = 60000u;
constexpr uint32_t kDvfsPublishMs   = 2000u;
constexpr uint32_t kDvfsSummaryMs   = 60000u;
constexpr uint32_t kDvfsMaxCpus     = 8u;
constexpr uint32_t kDvfsMaxFailures = 20u;
constexpr uint32_t kDvfsSkipTurbo   = 0u;   /* as Linux: let the firmware follow with turbo */
constexpr int kProcessorCpuLoadInfo = 2;      /* PROCESSOR_CPU_LOAD_INFO */
constexpr uint32_t kCpuStateIdle    = 2u;     /* CPU_STATE_IDLE */

struct Dvfs {
    bool enabled;
    uint32_t sample_ms;
    dv::Table table;
    dv::Params params;
    dv::State st;
    uint32_t cur_hz;
    uint64_t transitions;
    uint64_t set_failures;
    uint32_t consecutive_failures;
    uint64_t v3d_restores;
    uint64_t tis_ns[dv::kMaxLevels];
    uint32_t prev_idle[kDvfsMaxCpus];
    uint32_t ncpu;
    uint64_t tick_ns;
    uint64_t prev_sample_ns;
    uint64_t prev_tis_ns;
    uint64_t load_weighted;     /* sum of busiest permille * window ms since the last summary */
    uint64_t load_ms;
    uint32_t load_peak;
    uint64_t pmic_uv, pmic_ua;
    bool pmic_ok;
    char state[48];
};

Dvfs gd{};
char g_tis_text[dv::kMaxLevels * 14u];
char g_pmic_text[kGencmdMaxString];

uint64_t now_nsec() noexcept {
    uint64_t abstime = 0, ns = 0;
    kpi_clock_get_uptime(&abstime);
    kpi_absolutetime_to_nanoseconds(abstime, &ns);
    return ns;
}

void set_state_text(const char *text) noexcept {
    uint32_t i = 0;
    for (; text[i] && i + 1u < sizeof(gd.state); ++i) gd.state[i] = text[i];
    gd.state[i] = '\0';
}

/* The ceiling the governor honours: pi5_arm_mhz / SET_CLOCKS, then the existing thermal guard. */
uint32_t dvfs_ceiling_hz() noexcept {
    return __atomic_load_n(&g.arm_ceiling, __ATOMIC_ACQUIRE);
}

bool read_idle_ticks(uint32_t cpu, uint32_t *out) noexcept {
    void *proc = kpi_cpu_to_processor(static_cast<int>(cpu));
    if (!proc) return false;
    uint32_t info[4] = {0u, 0u, 0u, 0u};
    uint32_t count = 4u;
    void *host = nullptr;
    if (kpi_processor_info(proc, kProcessorCpuLoadInfo, &host, info, &count) != 0 || count < 4u)
        return false;
    *out = info[kCpuStateIdle];
    return true;
}

/* Busiest CPU of the window since the previous call, permille. A CPU whose counters cannot
 * be read counts as fully busy: a failed reading must never lower the clock. */
uint32_t sample_busiest(uint64_t now_ns) noexcept {
    const uint64_t elapsed = now_ns - gd.prev_sample_ns;
    gd.prev_sample_ns = now_ns;
    uint32_t busiest = 0u;
    for (uint32_t c = 0; c < gd.ncpu; ++c) {
        uint32_t idle = 0u;
        if (!read_idle_ticks(c, &idle)) { busiest = 1000u; continue; }
        const uint32_t l = dv::load_permille(gd.prev_idle[c], idle, gd.tick_ns, elapsed);
        gd.prev_idle[c] = idle;
        if (l > busiest) busiest = l;
    }
    const uint64_t ms = elapsed / 1000000u;
    gd.load_weighted += static_cast<uint64_t>(busiest) * ms;
    gd.load_ms += ms;
    if (busiest > gd.load_peak) gd.load_peak = busiest;
    return busiest;
}

void account_time(uint64_t now_ns) noexcept {
    const uint32_t i = gd.st.idx < gd.table.count ? gd.st.idx : 0u;
    gd.tis_ns[i] += now_ns - gd.prev_tis_ns;
    gd.prev_tis_ns = now_ns;
}

/* One ARM clock request. Records what the firmware acknowledged (never the request). A call
 * the firmware did not honour (no answer, or a clock left above the request) counts as a
 * failure; dvfs_give_up() follows after kDvfsMaxFailures in a row, so a refused level is not
 * re-requested forever. */
bool dvfs_set_hz(uint32_t hz, uint32_t skip_turbo, uint32_t *ack_out, bool release = false) noexcept {
    kpi_IOLockLock(g.lock);
    // The sample may predate a thermal event or a lower user ceiling.
    const uint32_t ceiling = g.clocks.limits(clock_limited()).arm;
    if (release || (ceiling && hz > ceiling)) hz = ceiling;
    const uint32_t ack = hz ? clock_locked<kClkArm>(hz, skip_turbo) : 0;
    if (release) __atomic_store_n(&g.arm_governed, false, __ATOMIC_RELEASE);
    kpi_IOLockUnlock(g.lock);
    const bool called = ack != 0;
    if (ack_out) *ack_out = called ? ack : 0u;
    if (called && ack != 0u) {
        if (ack != gd.cur_hz) ++gd.transitions;
        __atomic_store_n(&gd.cur_hz, ack, __ATOMIC_RELEASE);
        gd.st.idx = dv::index_of_rate(gd.table, ack);
    }
    if (!called || !dv::ack_accepted(hz, ack)) {
        ++gd.set_failures;
        ++gd.consecutive_failures;
        if (gd.set_failures <= 4u)
            klog("[pectin:clock] SET_CLOCK_RATE(ARM, %u MHz) not honoured: call=%u ack=%u MHz\n",
                 hz / 1000000u, called ? 1u : 0u, ack / 1000000u);
        return false;
    }
    gd.consecutive_failures = 0u;
    return true;
}

// A change of ARM turbo state can move V3D as well. Reconcile with the
// current policy, including any requests arriving since the ARM change.
bool dvfs_keep_v3d(uint32_t *fw_hz_out) noexcept {
    kpi_IOLockLock(g.lock);
    const uint32_t want = g.clocks.limits(clock_limited()).v3d;
    const uint32_t cur = clock_locked<kClkV3d>(0);
    const bool restore = want && cur && !dv::ack_exact(want, cur);
    const uint32_t ack = restore ? clock_locked<kClkV3d>(want) : cur;
    kpi_IOLockUnlock(g.lock);
    if (fw_hz_out) *fw_hz_out = cur;
    if (!restore) return !want || (cur && dv::ack_exact(want, cur));
    ++gd.v3d_restores;
    if (gd.v3d_restores <= 4u)
        klog("[pectin:clock] V3D was %u MHz after the ARM change; requested %u MHz -> %u MHz\n",
             cur / 1000000u, want / 1000000u, ack / 1000000u);
    return dv::ack_exact(want, ack);
}

/* All rail voltages and currents from the PMIC ADC ("vcgencmd pmic_read_adc"). This holds
 * the mailbox for the firmware's PMIC reads, so it runs rarely (pi5_dvfs_pmic_s, default 30 s,
 * 0 = never) and the first call logs how long it took. */
uint32_t g_pmic_period_s = 30u;
bool read_pmic() noexcept {
    static bool s_logged = false;
    if (g_pmic_period_s == 0u) return false;
    uint32_t status = 1u;
    const uint64_t t0 = now_nsec();
    const bool ok = gencmd("pmic_read_adc", g_pmic_text, sizeof(g_pmic_text), &status) &&
                    status == 0u;
    if (!s_logged) {
        s_logged = true;
        klog("[pectin:clock] pmic_read_adc: %s in %llu us (status %u)\n", ok ? "ok" : "unavailable",
             (now_nsec() - t0) / 1000u, status);
    }
    return ok;
}

void rail_value(OSDictionary *rail, const char *name, uint64_t value) noexcept {
    if (auto *number = kpi_OSNumber_withNumber(value, 64u)) {
        kpi_OSDictionary_setObject(rail, name, number);
        kpi_OSObject_release(number);
    }
}

// One dictionary per firmware reply. Never pair channels from different
// samples or retain a previous rail when a channel disappears.
void sample_rails() noexcept {
    if (!g_pmic_period_s) return;
    const char *text = read_pmic() ? g_pmic_text : nullptr;
    const auto core = pmic::read(text, "VDD_CORE");
    if (core.paired()) {
        __atomic_store_n(&gd.pmic_uv, core.uv, __ATOMIC_RELAXED);
        __atomic_store_n(&gd.pmic_ua, core.ua, __ATOMIC_RELAXED);
    }
    __atomic_store_n(&gd.pmic_ok, core.paired(), __ATOMIC_RELEASE);

    IOService *pe = kpi_IOService_getPlatform();
    if (!pe) return;
    if (core.paired()) {
        kpi_IORegistryEntry_setPropU64(pe, "Pi5CoreRailMicrovolts", core.uv, 64u);
        kpi_IORegistryEntry_setPropU64(pe, "Pi5CoreRailMicroamps", core.ua, 64u);
    }
    kpi_IORegistryEntry_setPropBool(pe, "Pi5CoreRailValid", core.paired());

    auto *sample = kpi_OSDictionary_withCapacity(sizeof(pmic::rails) / sizeof(pmic::rails[0]));
    if (!sample) return;
    for (const auto *name : pmic::rails) {
        const auto r = pmic::read(text, name);
        if (!r.voltage && !r.current) continue;
        auto *rail = kpi_OSDictionary_withCapacity(3u);
        if (!rail) continue;
        if (r.voltage) rail_value(rail, "Microvolts", r.uv);
        if (r.current) rail_value(rail, "Microamps", r.ua);
        if (r.paired()) rail_value(rail, "Microwatts", r.microwatts());
        kpi_OSDictionary_setObject(sample, name, reinterpret_cast<OSObject *>(rail));
        kpi_OSObject_release(reinterpret_cast<OSObject *>(rail));
    }
    kpi_IORegistryEntry_setPropObj(pe, "Pi5PowerRails", reinterpret_cast<OSObject *>(sample));
    kpi_OSObject_release(reinterpret_cast<OSObject *>(sample));
}

void dvfs_publish() noexcept {
    IOService *pe = kpi_IOService_getPlatform();
    if (!pe) return;
    uint32_t meas = 0u;
    get_clock_measured(kClkArm, &meas);
    kpi_IORegistryEntry_setPropStr(pe, "Pi5CPUDVFS", gd.state);
    kpi_IORegistryEntry_setPropU64(pe, "Pi5CPUFrequencyHz",
                                   __atomic_load_n(&gd.cur_hz, __ATOMIC_ACQUIRE), 64u);
    kpi_IORegistryEntry_setPropU64(pe, "Pi5CPUMeasuredFrequencyHz", meas, 64u);
    kpi_IORegistryEntry_setPropU64(pe, "Pi5CPUFrequencyMinHz", g.clocks.arm.low, 64u);
    kpi_IORegistryEntry_setPropU64(pe, "Pi5CPUFrequencyMaxHz", g.clocks.arm.high, 64u);
    kpi_IORegistryEntry_setPropU64(pe, "Pi5CPUFrequencyCeilingHz", dvfs_ceiling_hz(), 64u);
    kpi_IORegistryEntry_setPropU64(pe, "Pi5CPUFrequencyTransitions", gd.transitions, 64u);
    kpi_IORegistryEntry_setPropU64(pe, "Pi5CPUDVFSSetFailures", gd.set_failures, 64u);
    kpi_IORegistryEntry_setPropU64(pe, "Pi5CPUDVFSV3DRestores", gd.v3d_restores, 64u);
    (void)dv::format_time_in_state(gd.table, gd.tis_ns, g_tis_text, sizeof(g_tis_text));
    kpi_IORegistryEntry_setPropStr(pe, "Pi5CPUTimeInStateSeconds", g_tis_text);
}

void dvfs_summary() noexcept {
    uint32_t meas = 0u, temp = 0u;
    get_clock_measured(kClkArm, &meas);
    get_temperature(&temp);
    const uint64_t avg = gd.load_ms ? gd.load_weighted / gd.load_ms : 0u;
    (void)dv::format_time_in_state(gd.table, gd.tis_ns, g_tis_text, sizeof(g_tis_text));
    klog("[pectin:clock] %s arm=%u MHz meas=%u MHz busiest-cpu load avg=%llu.%llu%% peak=%u.%u%% "
         "transitions=%llu set-failures=%llu v3d-restores=%llu die=%u.%u C core=%llu uV %llu uA "
         "tis[s] %s\n",
         gd.state, gd.cur_hz / 1000000u, meas / 1000000u, avg / 10u, avg % 10u,
         gd.load_peak / 10u, gd.load_peak % 10u, gd.transitions, gd.set_failures, gd.v3d_restores,
         temp / 1000u, (temp % 1000u) / 100u, gd.pmic_ok ? gd.pmic_uv : 0ull,
         gd.pmic_ok ? gd.pmic_ua : 0ull, g_tis_text);
    gd.load_weighted = 0u;
    gd.load_ms = 0u;
    gd.load_peak = 0u;
}

/* Governor off (self-test or repeated mailbox failures): back to the fixed clock. */
void dvfs_give_up(const char *why) noexcept {
    gd.enabled = false;
    // Transfer ownership as part of the final governor write. Until then
    // external ARM requests only change the ceiling.
    dvfs_set_hz(dvfs_ceiling_hz(), 0u, nullptr, true);
    (void)dvfs_keep_v3d(nullptr);
    set_state_text("off (self-test or mailbox failure)");
    klog("[pectin:clock] governor off: %s; ARM back at %u MHz\n", why, gd.cur_hz / 1000000u);
}

void cpu_dvfs_thread(void *) {
    /* cpu_dvfs_thread starts from the boot-set ceiling */
    kpi_IOSleep(kDvfsBootHoldMs);

    uint64_t now = now_nsec();
    gd.prev_tis_ns = now;
    if (gd.enabled) {
        kpi_IOLockLock(g.lock);
        __atomic_store_n(&g.arm_governed, true, __ATOMIC_RELEASE);
        kpi_IOLockUnlock(g.lock);
    }
    if (gd.enabled) {
        set_state_text("ondemand");
        klog("[pectin:clock] governor on: %u levels %u..%u MHz, sample %u ms, up %u%%, target %u%%, "
             "down factor %u, skip_turbo=%u\n", gd.table.count, gd.table.hz[0] / 1000000u,
             gd.table.hz[gd.table.count - 1u] / 1000000u, gd.sample_ms,
             gd.params.up_permille / 10u, gd.params.target_permille / 10u,
             gd.params.down_factor, kDvfsSkipTurbo);
    }
    sample_rails();

    now = now_nsec();
    gd.prev_sample_ns = now;
    for (uint32_t c = 0; c < gd.ncpu; ++c) (void)read_idle_ticks(c, &gd.prev_idle[c]);
    const uint64_t pmic_ns = static_cast<uint64_t>(g_pmic_period_s) * 1000000000ull;
    uint64_t next_publish = 0u, next_pmic = now + pmic_ns;
    uint64_t next_summary = now + kDvfsSummaryMs * 1000000ull;

    for (;;) {
        const uint32_t mult = gd.enabled ? (gd.st.rate_mult ? gd.st.rate_mult : 1u) : 1u;
        const uint32_t sleep_ms = gd.enabled ? gd.sample_ms * mult : kDvfsPublishMs;
        kpi_IOSleep(sleep_ms);
        now = now_nsec();
        account_time(now);

        if (gd.enabled) {
            const uint32_t busiest = sample_busiest(now);
            const uint32_t next = dv::evaluate(gd.table, gd.params, gd.st, busiest,
                                               dvfs_ceiling_hz());
            if (next != gd.st.idx) {
                dvfs_set_hz(gd.table.hz[next], kDvfsSkipTurbo, nullptr);
                (void)dvfs_keep_v3d(nullptr);
            }
            if (gd.consecutive_failures >= kDvfsMaxFailures)
                dvfs_give_up("SET_CLOCK_RATE kept failing");
        }
        const bool pmic_due = g_pmic_period_s != 0u && now >= next_pmic;
        if (pmic_due) {
            sample_rails();
            next_pmic = now + pmic_ns;
        }
        if (now >= next_publish || pmic_due) {
            dvfs_publish();
            next_publish = now + kDvfsPublishMs * 1000000ull;
        }
        if (now >= next_summary) {
            dvfs_summary();
            next_summary = now + kDvfsSummaryMs * 1000000ull;
        }
    }
}

}  // namespace

void cpu_dvfs_start() noexcept {
    setup_mbox_irq();
    uint32_t on = 1u, ms = dv::kDefaultSampleMs, up = dv::kDefaultUpPermille / 10u;
    uint32_t down = dv::kDefaultDownFactor;
    kpi_PE_parse_boot_argn("pi5_dvfs", &on, sizeof(on));
    kpi_PE_parse_boot_argn("pi5_dvfs_ms", &ms, sizeof(ms));
    kpi_PE_parse_boot_argn("pi5_dvfs_up", &up, sizeof(up));
    kpi_PE_parse_boot_argn("pi5_dvfs_down", &down, sizeof(down));
    kpi_PE_parse_boot_argn("pi5_dvfs_pmic_s", &g_pmic_period_s, sizeof(g_pmic_period_s));
    if (g_pmic_period_s != 0u && g_pmic_period_s < 5u) g_pmic_period_s = 5u;
    if (ms < 20u) ms = 20u;
    if (ms > 1000u) ms = 1000u;
    if (up < 10u) up = 10u;
    if (up > 95u) up = 95u;
    if (down < 1u) down = 1u;
    if (down > 100u) down = 100u;

    gd.sample_ms = ms;
    gd.params = dv::make_params(up * 10u, down);
    dv::build_table(g.clocks.arm.low, g.clocks.arm.high, gd.table);
    gd.st = dv::State{0u, 1u};
    uint32_t cur = 0u;
    get_clock_rate(kClkArm, &cur);
    gd.cur_hz = cur;
    gd.st.idx = dv::index_of_rate(gd.table, cur);
    const int hz = kpi_hz;
    gd.tick_ns = (hz > 0 && hz <= 10000) ? 1000000000ull / static_cast<uint64_t>(hz) : 0u;
    const unsigned int n = kpi_ml_get_cpu_count();
    gd.ncpu = (n == 0u) ? 1u : (n > kDvfsMaxCpus ? kDvfsMaxCpus : n);

    const char *why = nullptr;
    if (!on) why = "pi5_dvfs=0";
    else if (gd.table.count < 2u) why = "firmware reported no ARM clock range";
    else if (gd.tick_ns == 0u) why = "kernel hz unavailable";
    gd.enabled = (why == nullptr);
    if (gd.enabled && !cpu_report::start(gd.table, cur))
        klog("[pectin:clock] CPU residency reporting unavailable\n");
    set_state_text(gd.enabled ? "starting (boot clock for 60 s)" : "off");
    klog("[pectin:clock] ARM %u..%u MHz, %u CPUs, hz=%d: governor %s%s%s\n",
         g.clocks.arm.low / 1000000u, g.clocks.arm.high / 1000000u, gd.ncpu, hz,
         gd.enabled ? "starts after the 60 s boot hold" : "off", why ? " - " : "", why ? why : "");
    if (!gd.enabled && on == 0u) set_state_text("off (pi5_dvfs=0)");
    kpi_IOCreateThread(cpu_dvfs_thread, nullptr);
}

void cpu_dvfs_status(CpuDvfsStatus &out) noexcept {
    out.governed = __atomic_load_n(&g.arm_governed, __ATOMIC_ACQUIRE);
    out.cur_hz = __atomic_load_n(&gd.cur_hz, __ATOMIC_ACQUIRE);
    out.min_hz = g.clocks.arm.low;
    out.max_hz = g.clocks.arm.high;
    out.ceiling_hz = dvfs_ceiling_hz();
    out.transitions = gd.transitions;
}

bool latest_pmic(uint64_t *out_uv, uint64_t *out_ua) noexcept {
    if (!__atomic_load_n(&gd.pmic_ok, __ATOMIC_ACQUIRE)) return false;
    if (out_uv) *out_uv = __atomic_load_n(&gd.pmic_uv, __ATOMIC_RELAXED);
    if (out_ua) *out_ua = __atomic_load_n(&gd.pmic_ua, __ATOMIC_RELAXED);
    return true;
}

}  // namespace pectin::mbox

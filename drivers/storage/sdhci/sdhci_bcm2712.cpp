/* Ultra-High-Speed BCM2712 SDHCI v3.0 (0x1000fff000) driver &
 * IOBlockStorageDevice service for macOS 27.2.1 on Raspberry Pi 5.
 *
 * Features:
 *   - Clean hardware microSD VCC power-cycle via gio_aon[4] (safe warm reboots from 1.8V)
 *   - BCM2712 Delay-Line PHY unlock via SDIO_CFG (+0x400: MAX_50MHZ_MODE + SD_PIN_SEL)
 *   - Full SD 3.01 UHS-I 1.8V signaling handshake (ACMD41 S18R/XPC + CMD11 + gio_aon[3])
 *   - UHS-I SDR104 (200 MHz) / SDR50 (100 MHz) / DDR50 / High-Speed (50 MHz) auto-negotiation
 *     with 800 mA / 400 mA current limit selection + Hardware CMD19 Sampling Clock Tuning
 *   - Zero-CPU-overhead 64-bit ADMA2 Scatter-Gather Direct DMA (512 KiB bursts + Auto-CMD23)
 *   - Automatic CRC/GPT verification + graceful speed/PIO fallback if any card declines UHS
 */

#include "sdhci_bcm2712.hpp"
#include "transfer.hpp"
#include "bus.hpp"
#include "command.hpp"
#include "card_layout.hpp"
#include "boot_device.hpp"
#include "nvstore_ean.hpp"
#include "platform.hpp"
#include "storage_props.hpp"
#include "vma2_kpi.hpp"
#include "block_io.hpp"
#include "vc_mailbox.hpp"

namespace pectin::sdhci {

namespace {

inline constexpr uint64_t kSdhciPhys       = 0x1000fff000ULL;
inline constexpr uint64_t kGioAonPhys      = 0x107d517c00ULL;
inline constexpr uint64_t kBlockSize = card::sector;
inline constexpr size_t   kDmaBufBytes = card::dmaBytes;
inline constexpr uint32_t kMaxAdmaDescs    = 128u;

/* SDHCI v3.0 standard register offsets */
inline constexpr uint32_t kRegSdmaArg2   = 0x00u;  /* Auto-CMD23 block count in ADMA2 mode */
inline constexpr uint32_t kRegHostCtl1   = 0x28u;
inline constexpr uint32_t kRegClockCtl   = 0x2Cu;
inline constexpr uint32_t kRegIntStsEn   = 0x34u;
inline constexpr uint32_t kRegIntSigEn   = 0x38u;
inline constexpr uint32_t kRegAutoCmdErr = 0x3Cu;
inline constexpr uint32_t kRegHostCtl2_16= 0x3Eu;  /* 16-bit Host Control 2 */
inline constexpr uint32_t kRegCap0       = 0x40u;
inline constexpr uint32_t kRegCap1       = 0x44u;
inline constexpr uint32_t kRegAdmaErr    = 0x54u;
inline constexpr uint32_t kRegAdmaAddrLo = 0x58u;
inline constexpr uint32_t kRegAdmaAddrHi = 0x5Cu;

/* BCM2712 SDIO_CFG register block (at kSdhciPhys + 0x400) */
inline constexpr uint32_t kCfgBase           = 0x400u;
inline constexpr uint32_t kCfgSdPinSel       = kCfgBase + 0x044u;
inline constexpr uint32_t kCfgCqCapability   = kCfgBase + 0x04Cu;
inline constexpr uint32_t kCfgMax50MhzMode   = kCfgBase + 0x1ACu;

/* BCM2712 Always-On GPIO (gio_aon @ 0x107d517c00)
 * bcm2712-rpi-5-b.dts:
 *   pin 3: sd_io_1v8_reg (0 = 3.3V, 1 = 1.8V)
 *   pin 4: sd_vcc_reg    (0 = OFF,  1 = 3.3V ON) */
inline constexpr uint32_t kGioData  = 0x04u;
inline constexpr uint32_t kGioIoDir = 0x08u;
inline constexpr uint32_t kPinIo1v8 = (1u << 3);
inline constexpr uint32_t kPinVccEn = (1u << 4);
/*   pin 5: SD_CDET_N (cd-gpios = <&gio_aon 5 GPIO_ACTIVE_LOW>): 0 = card inserted */
inline constexpr uint32_t kPinCdetN = (1u << 5);

/* BCM2712 AON pin controller (pinctrl_aon @ 0x107d510700, 0x20 bytes). The Pi 5 DT gives sdio1
 * pinctrl-0 = <&emmc_aon_cd_pins>: aon_gpio5, function "sd_card_g", bias-pull-up. SD_CDET_N is an
 * open switch to GND, so without that pull-up an empty slot floats low and both the GPIO and the
 * controller's own CD input (routed through sd_card_g) read "card inserted".
 * Field layout from Linux drivers/pinctrl/bcm/pinctrl-bcm2712.c, AGPIO_REGS(n, mux_reg, mux_bit,
 * pad_reg, pad_bit): mux = 4-bit field at word mux_reg, bit 4*mux_bit; pull = 2-bit field at word
 * pad_reg, bit 2*pad_bit (0 none, 1 down, 2 up); fsel = 1 + index in the pin's function list.
 *   C0/C1 (brcm,bcm2712c0-aon-pinctrl): AGPIO_REGS(5, 3, 5, 7, 0),  sd_card_g = fsel 6
 *   D0    (brcm,bcm2712d0-aon-pinctrl): AGPIO_REGS(5, 3, 5, 5, 14), sd_card_g = fsel 4 */
inline constexpr uint64_t kPinctrlAonPhys = 0x107d510700ULL;
inline constexpr uint32_t kAon5MuxWord    = 3u;
inline constexpr uint32_t kAon5MuxShift   = 20u;
inline constexpr uint32_t kPullUp         = 2u;
struct AonCdLayout { const char *name; uint32_t pull_word, pull_shift, fsel_sd_card_g; };
inline constexpr AonCdLayout kAonCdC0 = {"C0", 7u, 0u, 6u};
inline constexpr AonCdLayout kAonCdD0 = {"D0", 5u, 28u, 4u};

/* SDHCI PRESENT_STATE (0x24) card-detect bits (SD Host Controller Spec 3.00, 2.2.9) */
inline constexpr uint32_t kPsCardInserted = (1u << 16);
inline constexpr uint32_t kPsCardStable   = (1u << 17);
inline constexpr uint32_t kPsCdPinLevel   = (1u << 18);

/* SD Physical Layer Spec 4.2.3: the card must finish ACMD41 initialization within 1 s. */
inline constexpr uint64_t kAcmd41TimeoutUs   = 1000000ULL;
/* Whole-pass budget (power cycle .. bus speed switch); every step inside is bounded on its own,
 * this caps the sum so a misbehaving card can never hold up the boot for more than this. */
inline constexpr uint64_t kInitPassBudgetUs  = 4000000ULL;
inline constexpr uint64_t kDataTimeoutUs     = 3000000ULL; /* one 512 KiB transfer, slowest cards */

/* Time-based deadline on the ARM generic timer (CNTVCT_EL0), so every wait below is bounded in
 * real time, not in loop iterations whose cost depends on MMIO latency. */
struct Deadline {
    uint64_t end;
    explicit Deadline(uint64_t us) noexcept {
        uint64_t freq = 0, now = 0;
        __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(freq));
        if (freq == 0u) freq = 54000000ULL;
        __asm__ volatile("isb\nmrs %0, cntvct_el0" : "=r"(now));
        end = now + (us * freq + 999999ULL) / 1000000ULL;
    }
    bool expired() const noexcept {
        uint64_t now = 0;
        __asm__ volatile("isb\nmrs %0, cntvct_el0" : "=r"(now));
        return static_cast<int64_t>(now - end) >= 0;
    }
};

/* SDHCI Host Control 2 (16-bit @ 0x3E) bits */
inline constexpr uint16_t kHc2Sig1v8    = 0x0008u;
inline constexpr uint16_t kHc2ExecTune  = 0x0040u;
inline constexpr uint16_t kHc2TunedClk  = 0x0080u;

/* SDHCI command response flags (placed in upper 16 bits of command::issue) */
inline constexpr uint32_t kRespNone    = 0x00u;
inline constexpr uint32_t kResp136     = 0x01u | 0x08u;          /* R2 */
inline constexpr uint32_t kResp48      = 0x02u | 0x08u | 0x10u;  /* R1/R6/R7 */
inline constexpr uint32_t kResp48NoCrc = 0x02u;                  /* R3 (ACMD41) */
inline constexpr uint32_t kResp48Busy  = 0x03u | 0x08u | 0x10u;  /* R1b */

/* Object layout: 0x200 bytes total (base IOBlockStorageDevice <= 0x100 bytes).
 * Each published card instance carries a monotonic generation ID at kCardGenOffset so stale
 * callbacks on a terminated IOBlockStorageDevice never touch a newly inserted card. */
inline constexpr uint32_t kInstanceSize  = 0x200u;
inline constexpr uint32_t kCardGenOffset = 0x1F0u;

/* A terminated service can outlive its card. Its getters retain strings in the same instance. */
struct CardIdentity {
    char name[6];
    char revision[4];
    char transport[48];
};
inline constexpr size_t kCardIdentityOffset = kCardGenOffset - sizeof(CardIdentity);
static_assert(kCardIdentityOffset >= 0x100u);

struct Controller {
    MmioRegion mmio;
    MmioRegion gio_aon;
    MmioRegion pinctrl_aon;
    IOLock *lock;

    /* Physically-backed DMA descriptor ring + 512 KiB data buffer */
    IOBufferMemoryDescriptor *desc_md;
    Descriptor *desc_va;
    uint64_t desc_pa;

    IOBufferMemoryDescriptor *dma_md;
    uint8_t *bounce;
    card::Capacity capacity;
    Segment dma_segs[kMaxAdmaDescs];
    uint32_t dma_seg_count;

    uint64_t block_count;
    uint64_t capacity_bytes;
    uint32_t base_clock_hz;
    uint32_t active_mhz;
    uint32_t rca;
    uint32_t cid[4];   /* CMD2 R2 response words (CID[127:8] as SDHCI RESP[119:0]) */
    uint8_t scr[8];    /* ACMD51 64-bit SCR register */
    uint8_t speed_class; /* ACMD13 SD Status byte 8 (1=C2, 2=C4, 3=C6, 4=C10) */
    bool has_scr;
    uint32_t next_gen;
    uint32_t active_gen;
    void *active_svc;
    IOService *sdxc_ctrl; /* AppleSDXC subclass (System Information -> Card Reader) */
    IOService *sdxc_slot; /* unregistered AppleSDXCSlot child */
    bool sdhc;
    bool uhs_1v8;
    bool use_adma2;
    bool has_cmd23;
    bool read_only;
    bool online;
    bool ejected;
    bool hw_ready;
    bool cd_pulled_up;
    bool cd_enabled;
    bool is_root_card;
    bool publish_deferred;
    bool root_resolved;
    bool monitor_started;
    const char *mode_name;
};

Controller g_ctl{};
CustomMetaClass g_meta{};
CustomMetaClass g_sdxc_meta{};
CustomMetaClass g_slot_meta{};
uint64_t *g_vptr = nullptr;
uint64_t *g_sdxc_vptr = nullptr;
uint64_t *g_slot_vptr = nullptr;
bool g_meta_ready = false;
bool g_reader_ready = false;

const OSMetaClass *sdxc_getMetaClass(const void *) noexcept { return g_sdxc_meta.as_meta(); }
const OSMetaClass *slot_getMetaClass(const void *) noexcept { return g_slot_meta.as_meta(); }
void update_slot_card_properties(bool present) noexcept;

inline uint32_t *instance_gen_ref(void *self) noexcept {
    return reinterpret_cast<uint32_t *>(static_cast<uint8_t *>(self) + kCardGenOffset);
}

inline CardIdentity &instance_identity(void *self) noexcept {
    return *reinterpret_cast<CardIdentity *>(static_cast<uint8_t *>(self) + kCardIdentityOffset);
}

inline bool is_active_instance(const void *self) noexcept {
    if (!self) return false;
    const uint32_t inst_gen = __atomic_load_n(
        reinterpret_cast<const uint32_t *>(static_cast<const uint8_t *>(self) + kCardGenOffset),
        __ATOMIC_ACQUIRE);
    const uint32_t cur_gen = __atomic_load_n(&g_ctl.active_gen, __ATOMIC_ACQUIRE);
    return (inst_gen != 0u) && (inst_gen == cur_gen);
}

/* Fast single-sample GPIO card-detect helpers (valid once configure_cd_pin() succeeded). */
inline bool card_physically_present_fast() noexcept {
    if (!g_ctl.gio_aon.valid() || !g_ctl.cd_pulled_up) return false;
    if ((g_ctl.gio_aon.rd32(kGioIoDir) & kPinCdetN) == 0u) return false;
    return (g_ctl.gio_aon.rd32(kGioData) & kPinCdetN) == 0u;
}

inline bool card_physically_absent_fast() noexcept {
    if (!g_ctl.gio_aon.valid() || !g_ctl.cd_pulled_up) return false;
    if ((g_ctl.gio_aon.rd32(kGioIoDir) & kPinCdetN) == 0u) return false;
    return (g_ctl.gio_aon.rd32(kGioData) & kPinCdetN) != 0u;
}

/* =========================================================================
 * Low-level BCM2712 GPIO / PHY / Clock / Command Helpers
 * ========================================================================= */
void gio_set_sd_rails(bool vcc_on, bool io_1v8) noexcept {
    if (!g_ctl.gio_aon.valid()) return;
    /* Configure pins 3 and 4 as outputs (IODIR bit = 0 means output on brcmstb-gpio) */
    uint32_t dir = g_ctl.gio_aon.rd32(kGioIoDir);
    dir &= ~(kPinIo1v8 | kPinVccEn);
    g_ctl.gio_aon.wr32(kGioIoDir, dir);

    uint32_t data = g_ctl.gio_aon.rd32(kGioData);
    if (io_1v8) data |= kPinIo1v8; else data &= ~kPinIo1v8;
    if (vcc_on) data |= kPinVccEn; else data &= ~kPinVccEn;
    g_ctl.gio_aon.wr32(kGioData, data);
}

void cfg_init_2712(uint32_t base_mhz) noexcept {
    /* Unlock BCM2712 Delay-Line PHY for clocks > 50 MHz (SDR50 / SDR104 200 MHz!) */
    uint32_t m50 = g_ctl.mmio.rd32(kCfgMax50MhzMode);
    m50 &= ~1u;
    m50 |= (1u << 31);
    g_ctl.mmio.wr32(kCfgMax50MhzMode, m50);

    /* Select SD pin timing (not eMMC) */
    uint32_t psel = g_ctl.mmio.rd32(kCfgSdPinSel);
    psel = (psel & ~3u) | 2u;
    g_ctl.mmio.wr32(kCfgSdPinSel, psel);

    /* Program CQ timer frequency */
    g_ctl.mmio.wr32(kCfgCqCapability, (3u << 12) | (base_mhz ? base_mhz : 200u));
}

bool reset_lines(uint32_t mask) noexcept {
    const uint32_t reg = g_ctl.mmio.rd32(kRegClockCtl);
    g_ctl.mmio.wr32(kRegClockCtl, (reg & 0x00FFFFFFu) | ((mask & 0x07u) << 24));
    const Deadline dl(200000ULL);
    for (;;) {
        if (((g_ctl.mmio.rd32(kRegClockCtl) >> 24) & mask) == 0u) return true;
        if (dl.expired()) break;
        udelay(2u);
    }
    klog("[pectin:sd] software reset 0x%x timed out (CLKCTL=0x%08x)\n", mask,
         g_ctl.mmio.rd32(kRegClockCtl));
    return false;
}

bool set_clock(uint32_t target_hz) noexcept {
    /* Keep timeout counter at max (0x0E) while gating SD clock off */
    g_ctl.mmio.wr32(kRegClockCtl, (0x0Eu << 16));
    udelay(50u);

    /* Ensure BCM2712 SD pin timing is active before changing clock */
    uint32_t psel = g_ctl.mmio.rd32(kCfgSdPinSel);
    g_ctl.mmio.wr32(kCfgSdPinSel, (psel & ~3u) | 2u);

    if (target_hz == 0u) return true;

    const uint32_t clk = internal_clock(g_ctl.base_clock_hz, target_hz);
    g_ctl.mmio.wr32(kRegClockCtl, (0x0Eu << 16) | clk);

    bool stable = false;
    const Deadline dl(100000ULL);
    for (;;) {
        if ((g_ctl.mmio.rd32(kRegClockCtl) & 0x02u) != 0u) {
            stable = true;
            break;
        }
        if (dl.expired()) break;
        udelay(2u);
    }
    if (!stable) {
        klog("[pectin:sd] internal clock failed to stabilize (target=%u Hz)\n", target_hz);
        return false;
    }

    g_ctl.mmio.wr32(kRegClockCtl, (0x0Eu << 16) | clk | 0x04u);
    udelay(2000u);
    return true;
}

bool wait_inhibit(uint32_t mask, uint32_t timeout_ms) noexcept {
    const Deadline dl(static_cast<uint64_t>(timeout_ms) * 1000ULL);
    for (uint32_t i = 0;; ++i) {
        if ((g_ctl.mmio.rd32(command::present) & mask) == 0u) return true;
        if (dl.expired()) return false;
        if (i < 64u) __asm__ volatile("yield");
        else udelay(5u);
    }
}

/* Generic bounded poll of NORMAL/ERROR_INT_STATUS: returns the status word that matched `mask`
 * or had the error summary bit set, or 0 on timeout. */
uint32_t poll_int(uint32_t mask, uint64_t timeout_us, uint32_t spin = 256u) noexcept {
    const Deadline dl(timeout_us);
    for (uint32_t i = 0;; ++i) {
        const uint32_t st = g_ctl.mmio.rd32(command::interrupt);
        if ((st & (mask | 0x8000u)) != 0u) return st;
        if (dl.expired()) return 0u;
        if (i < spin) __asm__ volatile("yield");
        else udelay(1u);
    }
}

struct CardPort {
    bool available(unsigned mask) const noexcept { return wait_inhibit(mask, 500); }
    uint32_t poll(command::Event event, uint64_t budget, unsigned spins) const noexcept {
        return poll_int(event, budget, spins);
    }
    void recover() const noexcept { reset_lines(6); }
    void inhibited(unsigned index) const noexcept {
        klog("[pectin:sd] CMD%u inhibit timeout (PSTATE=0x%08x)\n", index, g_ctl.mmio.rd32(command::present));
    }
    void busy_expired(unsigned index) const noexcept {
        klog("[pectin:sd] CMD%u busy did not end within %llu ms\n", index,
             static_cast<unsigned long long>(command::busy_timeout / 1000));
    }
    void receive(uint8_t *bytes, unsigned count) const noexcept {
        const auto *port = reinterpret_cast<volatile uint32_t *>(g_ctl.mmio.raw() + command::data);
        for (unsigned i = 0; i < count; i += 4) {
            const uint32_t value = *port;
            for (unsigned k = 0; k < 4 && i + k < count; ++k)
                bytes[i + k] = uint8_t(value >> (8 * k));
        }
        __asm__ volatile("dsb sy" ::: "memory");
    }
};

bool send_cmd(uint32_t index, uint32_t parameter, uint32_t response, uint32_t *reply) noexcept {
    CardPort port;
    return command::execute(g_ctl.mmio, port, {index, parameter, response}, reply, nullptr);
}

bool read_small_pio(uint32_t index, uint32_t parameter, uint32_t count, uint8_t *bytes) noexcept {
    CardPort port;
    return command::execute(g_ctl.mmio, port, command::read(index, parameter, count), nullptr, bytes);
}

/* SD 3.01 CMD11 3.3V -> 1.8V signaling switch (uses gio_aon pin 3 = 1) */
bool switch_to_1v8_signaling() noexcept {
    uint32_t resp[4] = {};
    if (!send_cmd(11u, 0u, kResp48, resp)) return false;

    /* 1. Stop SDCLK and wait for DAT[3:0] (PSTATE bits [23:20]) to go LOW */
    uint32_t clk = g_ctl.mmio.rd32(kRegClockCtl);
    g_ctl.mmio.wr32(kRegClockCtl, clk & ~0x04u);

    bool dat_low = false;
    for (const Deadline dl(10000ULL);;) {
        if (((g_ctl.mmio.rd32(command::present) >> 20) & 0x0Fu) == 0u) {
            dat_low = true;
            break;
        }
        if (dl.expired()) break;
        udelay(2u);
    }
    if (!dat_low) {
        klog("[pectin:sd] CMD11 DAT[3:0] stayed high (PSTATE=0x%08x)\n",
             g_ctl.mmio.rd32(command::present));
        return false;
    }

    /* 2. Switch hardware 1.8V I/O regulator + SDHCI 1.8V Signaling Enable */
    gio_set_sd_rails(true, true);
    uint16_t hc2 = g_ctl.mmio.rd16(kRegHostCtl2_16);
    hc2 |= kHc2Sig1v8;
    g_ctl.mmio.wr16(kRegHostCtl2_16, hc2);
    udelay(6000u);  /* regulator-settling-time-us = 5000 + margin */

    if ((g_ctl.mmio.rd16(kRegHostCtl2_16) & kHc2Sig1v8) == 0u) {
        klog("[pectin:sd] HOST_CTL2 1.8V bit did not stick\n");
        return false;
    }

    /* 3. Re-enable SDCLK and wait >= 1 ms for DAT[3:0] to return HIGH */
    g_ctl.mmio.wr32(kRegClockCtl, clk | 0x04u);
    udelay(2000u);

    bool dat_high = false;
    for (const Deadline dl(10000ULL);;) {
        if (((g_ctl.mmio.rd32(command::present) >> 20) & 0x0Fu) == 0x0Fu) {
            dat_high = true;
            break;
        }
        if (dl.expired()) break;
        udelay(2u);
    }
    if (!dat_high) {
        klog("[pectin:sd] CMD11 DAT[3:0] did not return high at 1.8V (PSTATE=0x%08x)\n",
             g_ctl.mmio.rd32(command::present));
        return false;
    }
    return true;
}

/* SDHCI v3.0 Hardware CMD19 64-byte Sampling Clock Tuning (for SDR104 / SDR50) */
bool execute_tuning(uint32_t *out_loops) noexcept {
    if (!wait_inhibit(0x03u, 500u)) return false;

    uint16_t hc2 = g_ctl.mmio.rd16(kRegHostCtl2_16);
    hc2 |= kHc2ExecTune;
    g_ctl.mmio.wr16(kRegHostCtl2_16, hc2);

    uint32_t loops = 0;
    bool tuned = false;
    const Deadline tune_dl(150000ULL);  /* SD 3.01 4.2.4.5: tuning completes within 150 ms */
    for (loops = 1u; loops <= 40u && !tune_dl.expired(); ++loops) {
        command::read(19, 0, 64).start(g_ctl.mmio);
        const uint32_t st = poll_int(0x20u, 10000ULL, 0u);
        if (st) g_ctl.mmio.wr32(command::interrupt, st);

        hc2 = g_ctl.mmio.rd16(kRegHostCtl2_16);
        if ((hc2 & kHc2ExecTune) == 0u) {
            tuned = ((hc2 & kHc2TunedClk) != 0u);
            break;
        }
    }

    g_ctl.mmio.wr32(command::interrupt, 0xFFFFFFFFu);
    reset_lines(0x06u);
    if (out_loops) *out_loops = loops;
    return tuned;
}

bool switch_cmd6_mode(uint32_t access_mode, uint32_t cur_limit) noexcept {
    uint8_t status[64]{};
    const uint32_t arg = 0x80FF0000u | ((cur_limit & 0xFu) << 12) | 0x0F00u | 0x00F0u | (access_mode & 0xFu);
    if (!read_small_pio(6u, arg, 64u, status)) return false;
    return ((status[16] & 0x0Fu) == (access_mode & 0x0Fu));
}

/* =========================================================================
 * Data Transfer Engines: 64-bit ADMA2 Scatter-Gather Direct DMA + PIO Fallback
 * ========================================================================= */
void issue_transfer(uint64_t lba, uint32_t count, bool is_read, Transport path) noexcept {
    const auto request = transfer(lba, count, is_read, g_ctl.sdhc, path);
    g_ctl.mmio.wr32(command::block, request.size_count);
    g_ctl.mmio.wr32(command::argument, request.argument);
    if (request.auto_count) g_ctl.mmio.wr32(kRegSdmaArg2, request.auto_count);
    g_ctl.mmio.wr32(command::issue, request.command);
}

bool transfer_adma2_once(uint64_t lba, uint32_t count, bool is_read) noexcept {
    if (!g_ctl.use_adma2 || !g_ctl.desc_va || count == 0u || count > g_ctl.capacity.blocks()) return false;
    if (!wait_inhibit(0x03u, 1000u)) return false;

    const uint32_t total_bytes = count * kBlockSize;
    const auto desc_cnt = describe(g_ctl.desc_va, kMaxAdmaDescs, g_ctl.dma_segs,
                                   g_ctl.dma_seg_count, total_bytes);
    if (!desc_cnt) return false;

    /* Ensure descriptor table & data buffer are coherent with SDHCI DMA master */
    cpu_cache_clean_inv(g_ctl.desc_va, static_cast<size_t>(desc_cnt) * sizeof(Descriptor));
    cpu_cache_clean_inv(g_ctl.bounce, total_bytes);

    /* Select 64-bit ADMA2 in HOST_CTL1 bits [4:3] = 0b11 (0x18) */
    uint32_t hc1 = g_ctl.mmio.rd32(kRegHostCtl1);
    hc1 = (hc1 & ~0x18u) | 0x18u;
    g_ctl.mmio.wr32(kRegHostCtl1, hc1);

    g_ctl.mmio.wr32(command::interrupt, 0xFFFFFFFFu);
    g_ctl.mmio.wr32(kRegAdmaAddrLo, static_cast<uint32_t>(g_ctl.desc_pa & 0xFFFFFFFFULL));
    g_ctl.mmio.wr32(kRegAdmaAddrHi, static_cast<uint32_t>(g_ctl.desc_pa >> 32));
    issue_transfer(lba, count, is_read, g_ctl.has_cmd23 ? Transport::adma_counted : Transport::adma);

    bool xfer_ok = false;
    const Deadline xfer_dl(kDataTimeoutUs);
    for (uint32_t i = 0;; ++i) {
        const uint32_t st = g_ctl.mmio.rd32(command::interrupt);
        if ((st & 0x8000u) != 0u) {
            const uint32_t aerr = g_ctl.mmio.rd32(kRegAdmaErr);
            const uint32_t cerr = g_ctl.mmio.rd32(kRegAutoCmdErr) & 0xFFFFu;
            g_ctl.mmio.wr32(command::interrupt, st);
            klog("[pectin:sd] ADMA2 err st=0x%08x admaErr=0x%x acmdErr=0x%x lba=%llu cnt=%u\n",
                 st, aerr, cerr, static_cast<unsigned long long>(lba), count);
            return false;
        }
        if ((st & 0x02u) != 0u) {
            g_ctl.mmio.wr32(command::interrupt, st);
            xfer_ok = true;
            break;
        }
        if (xfer_dl.expired()) break;
        if (i < 4096u) {
            __asm__ volatile("yield");
        } else {
            udelay(1u);
        }
    }
    if (!xfer_ok) {
        klog("[pectin:sd] ADMA2 transfer timeout lba=%llu cnt=%u rd=%d st=0x%08x\n",
             static_cast<unsigned long long>(lba), count, is_read ? 1 : 0, g_ctl.mmio.rd32(command::interrupt));
        return false;
    }

    if (is_read) {
        cpu_cache_clean_inv(g_ctl.bounce, total_bytes);
    } else {
        return wait_inhibit(0x02u, 1000u);
    }
    return true;
}

bool transfer_pio_once(uint64_t lba, uint32_t count, bool is_read, uint8_t *buf) noexcept {
    if (!wait_inhibit(0x03u, 1000u)) return false;

    /* Clear DMA select bits for PIO */
    uint32_t hc1 = g_ctl.mmio.rd32(kRegHostCtl1);
    g_ctl.mmio.wr32(kRegHostCtl1, hc1 & ~0x18u);

    g_ctl.mmio.wr32(command::interrupt, 0xFFFFFFFFu);
    issue_transfer(lba, count, is_read, Transport::pio);

    bool cmd_ok = false;
    const Deadline cmd_dl(command::timeout);
    for (uint32_t i = 0;; ++i) {
        const uint32_t st = g_ctl.mmio.rd32(command::interrupt);
        if ((st & 0x8000u) != 0u) {
            const uint32_t aerr = g_ctl.mmio.rd32(kRegAdmaErr);
            const uint32_t cerr = g_ctl.mmio.rd32(kRegAutoCmdErr) & 0xFFFFu;
            g_ctl.mmio.wr32(command::interrupt, st);
            klog("[pectin:sd] ADMA2 err st=0x%08x admaErr=0x%x acmdErr=0x%x lba=%llu cnt=%u\n",
                 st, aerr, cerr, static_cast<unsigned long long>(lba), count);
            return false;
        }
        if ((st & 0x01u) != 0u) {
            g_ctl.mmio.wr32(command::interrupt, 0x01u);
            cmd_ok = true;
            break;
        }
        if (cmd_dl.expired()) break;
        if (i < 512u) __asm__ volatile("yield");
        else udelay(1u);
    }
    if (!cmd_ok) return false;

    auto *data_port = reinterpret_cast<volatile uint32_t *>(g_ctl.mmio.raw() + command::data);
    const uint32_t ready_bit = is_read ? 0x20u : 0x10u;

    for (uint32_t b = 0; b < count; ++b) {
        bool blk_ready = false;
        const Deadline blk_dl(command::block_timeout);
        for (uint32_t i = 0;; ++i) {
            const uint32_t st = g_ctl.mmio.rd32(command::interrupt);
            if ((st & 0x8000u) != 0u) {
                g_ctl.mmio.wr32(command::interrupt, st);
                return false;
            }
            if ((st & ready_bit) != 0u) {
                g_ctl.mmio.wr32(command::interrupt, ready_bit);
                blk_ready = true;
                break;
            }
            if (blk_dl.expired()) break;
            if (i < 2048u) __asm__ volatile("yield");
            else udelay(1u);
        }
        if (!blk_ready) return false;

        auto *words = reinterpret_cast<uint32_t *>(buf + static_cast<size_t>(b) * 512u);
        if (is_read) {
            for (uint32_t w = 0; w < 128u; ++w) words[w] = *data_port;
        } else {
            for (uint32_t w = 0; w < 128u; ++w) *data_port = words[w];
        }
        __asm__ volatile("dsb sy" ::: "memory");
    }

    bool xfer_ok = false;
    const Deadline done_dl(command::block_timeout);
    for (uint32_t i = 0;; ++i) {
        const uint32_t st = g_ctl.mmio.rd32(command::interrupt);
        if ((st & 0x8000u) != 0u) {
            const uint32_t aerr = g_ctl.mmio.rd32(kRegAdmaErr);
            const uint32_t cerr = g_ctl.mmio.rd32(kRegAutoCmdErr) & 0xFFFFu;
            g_ctl.mmio.wr32(command::interrupt, st);
            klog("[pectin:sd] ADMA2 err st=0x%08x admaErr=0x%x acmdErr=0x%x lba=%llu cnt=%u\n",
                 st, aerr, cerr, static_cast<unsigned long long>(lba), count);
            return false;
        }
        if ((st & 0x02u) != 0u) {
            g_ctl.mmio.wr32(command::interrupt, 0x02u);
            xfer_ok = true;
            break;
        }
        if (done_dl.expired()) break;
        if (i < 512u) __asm__ volatile("yield");
        else udelay(1u);
    }
    if (!xfer_ok) return false;

    return is_read || wait_inhibit(0x02u, 1000u);
}

bool transfer(uint64_t lba, uint32_t count, bool is_read, uint8_t *buf) noexcept {
    if (buf == g_ctl.bounce && count > g_ctl.capacity.blocks()) return false;
    const bool can_adma = g_ctl.use_adma2 && (buf == g_ctl.bounce);
    for (int attempt = 0; attempt < 3; ++attempt) {
        if (can_adma && attempt < 2) {
            if (transfer_adma2_once(lba, count, is_read)) return true;
        } else {
            if (transfer_pio_once(lba, count, is_read, buf)) return true;
        }
        reset_lines(0x06u);
        if (g_ctl.cd_enabled && card_physically_absent_fast()) {
            klog("[pectin:sd] transfer aborted: card removed (lba=%llu cnt=%u rd=%d)\n",
                 static_cast<unsigned long long>(lba), count, is_read ? 1 : 0);
            return false;
        }
        if (count > 1u) {
            uint32_t r[4];
            send_cmd(12u, 0u, kResp48Busy, r);
        }
        udelay(1000u);
    }
    klog("[pectin:sd] transfer failed after 3 attempts (lba=%llu cnt=%u rd=%d adma=%d)\n",
         static_cast<unsigned long long>(lba), count, is_read ? 1 : 0, can_adma ? 1 : 0);
    return false;
}

/* =========================================================================
 * Card Initialization: UHS-I SDR104 (200 MHz) + Tuning + Safe Fallback
 * ========================================================================= */
/* Verify tuned UHS-I data reads on ANY card (GPT, MBR, FAT32, exFAT, Linux, or blank):
 * SDHCI verifies the 16-bit CRC on every block; two consecutive reads of LBA 0..3 must both
 * succeed with zero CRC errors and return identical bytes. */
bool verify_lba0_gpt() noexcept {
    const uint32_t nsec = (g_ctl.block_count >= 4ULL) ? 4u : 1u;
    const size_t nbytes = static_cast<size_t>(nsec) * 512u;
    if (!transfer(0ULL, nsec, true, g_ctl.bounce)) return false;
    uint8_t *snap = g_ctl.bounce + 4096u;
    mem_copy(snap, g_ctl.bounce, nbytes);
    if (!transfer(0ULL, nsec, true, g_ctl.bounce)) return false;
    for (size_t i = 0; i < nbytes; ++i) {
        if (g_ctl.bounce[i] != snap[i]) return false;
    }
    return true;
}

void power_off_slot_locked() noexcept {
    if (!g_ctl.mmio.valid()) return;
    (void)set_clock(0u);
    g_ctl.mmio.wr32(kRegHostCtl1, 0u);
    g_ctl.mmio.wr16(kRegHostCtl2_16, 0u);
    gio_set_sd_rails(false, false);
}

bool g_cmd0_failed = false;
/* Set when a pass ends with no card response at all (CMD8 and every CMD55 timed out). */
bool g_no_card_response = false;
uint64_t g_pass_start_us = 0;

/* Every step of an init pass is bounded on its own; this caps the whole pass. */
bool pass_budget_ok(const char *stage) noexcept {
    const uint64_t dt = now_usec() - g_pass_start_us;
    if (dt <= kInitPassBudgetUs) return true;
    klog("[pectin:sd] init pass over budget at %s (%llu ms > %llu ms) -> giving up\n", stage,
         static_cast<unsigned long long>(dt / 1000ULL),
         static_cast<unsigned long long>(kInitPassBudgetUs / 1000ULL));
    return false;
}

enum class CardDetect { Absent, Present, Unknown };

/* Apply the DT pin configuration of the CD line (sd_card_g + pull-up) the way Linux pinctrl
 * does for sdio1's "default" state. The AON field layout differs between BCM2712 steppings and
 * the kext gets no firmware DT, so the stepping comes from the board revision: every Pi 5
 * revision 1.1 board (incl. the D0-only 1 GB and 16 GB models) is D0, revision 1.0 is C1 (on
 * this board the firmware picked bcm2712-rpi-5-b.dtb over bcm2712d0-rpi-5-b.dtb, i.e. C1).
 * boot-arg pectin_bcm2712_d0=0|1 overrides. Unknown boards are left untouched. Returns true
 * when the pull-up was applied. */
bool configure_cd_pin() noexcept {
    if (!g_ctl.pinctrl_aon.valid()) return false;
    pectin::mbox::Telemetry tel{};
    pectin::mbox::query_telemetry(tel);
    const uint32_t rev = tel.board_rev;
    const bool new_style = (rev & (1u << 23)) != 0u;
    const uint32_t type = (rev >> 4) & 0xFFu;
    int d0 = -1;
    if (new_style && (type == 0x17u || type == 0x18u || type == 0x19u || type == 0x1Au)) {
        d0 = (type == 0x17u) ? (((rev & 0xFu) >= 1u) ? 1 : 0) : 1;  /* Pi 5 rev 1.1+ / CM5 / Pi 500 / CM5 Lite = D0 */
    }
    int forced = -1;
    if (kpi_PE_parse_boot_argn("pectin_bcm2712_d0", &forced, sizeof(forced)) && (forced == 0 || forced == 1)) {
        d0 = forced;
    }
    if (d0 < 0) {
        klog("[pectin:sd] CD pinconf: board rev 0x%06x is not a Pi 5 -> AON pinctrl left as is\n", rev);
        return false;
    }
    const AonCdLayout &l = d0 ? kAonCdD0 : kAonCdC0;
    const uint32_t mux0 = g_ctl.pinctrl_aon.rd32(kAon5MuxWord * 4u);
    const uint32_t pad0 = g_ctl.pinctrl_aon.rd32(l.pull_word * 4u);
    uint32_t mux = (mux0 & ~(0xFu << kAon5MuxShift)) | (l.fsel_sd_card_g << kAon5MuxShift);
    uint32_t pad = (pad0 & ~(0x3u << l.pull_shift)) | (kPullUp << l.pull_shift);
    g_ctl.pinctrl_aon.wr32(l.pull_word * 4u, pad);
    g_ctl.pinctrl_aon.wr32(kAon5MuxWord * 4u, mux);
    mux = g_ctl.pinctrl_aon.rd32(kAon5MuxWord * 4u);
    pad = g_ctl.pinctrl_aon.rd32(l.pull_word * 4u);
    klog("[pectin:sd] CD pinconf: board rev 0x%06x -> BCM2712 %s%s layout; aon_gpio5 fsel %u->%u "
         "(sd_card_g) pull %u->%u (2=up)\n",
         rev, l.name, forced >= 0 ? " (boot-arg)" : "",
         (mux0 >> kAon5MuxShift) & 0xFu, (mux >> kAon5MuxShift) & 0xFu,
         (pad0 >> l.pull_shift) & 0x3u, (pad >> l.pull_shift) & 0x3u);
    /* Charge the line through the ~50 kOhm pad pull-up before sampling (tens of us; 2 ms margin). */
    udelay(2000u);
    return ((pad >> l.pull_shift) & 0x3u) == kPullUp;
}

/* Card detect before touching the slot's power rails.
 *  - Primary: SD_CDET_N on gio_aon pin 5 (bcm2712-rpi-5-b.dts: cd-gpios = <&gio_aon 5 ACTIVE_LOW>),
 *    sampled 5x over 10 ms and only trusted when all samples agree and the pin is an input.
 *  - Secondary: SDHCI PRESENT_STATE CARD_INSERTED/CARD_STATE_STABLE. On the Pi 5 the controller's
 *    own CD input reads "inserted" with an empty slot (PSTATE=0x1fff0000 on every no-card boot),
 *    so it can only ever prove absence (stable && !inserted), never presence.
 *  boot-arg pectin_sdhci_cd=0 ignores card detect (always probe). */
CardDetect detect_card() noexcept {
    int use_cd = 1;
    kpi_PE_parse_boot_argn("pectin_sdhci_cd", &use_cd, sizeof(use_cd));
    g_ctl.cd_enabled = (use_cd != 0);

    const bool pulled_up = configure_cd_pin();
    g_ctl.cd_pulled_up = pulled_up;
    CardDetect gpio_cd = CardDetect::Unknown;
    uint32_t iodir = 0xFFFFFFFFu, lvl_or = 0u, lvl_and = kPinCdetN;
    if (g_ctl.gio_aon.valid()) {
        iodir = g_ctl.gio_aon.rd32(kGioIoDir);
        for (uint32_t i = 0; i < 5u; ++i) {
            const uint32_t d = g_ctl.gio_aon.rd32(kGioData) & kPinCdetN;
            lvl_or |= d;
            lvl_and &= d;
            if (i + 1u < 5u) udelay(2500u);
        }
        /* GIO_IODIR bit set = input (gpio-brcmstb: bgpio dirin register). Without the pull-up a
         * low level does not prove a card: the empty slot floats low. */
        if ((iodir & kPinCdetN) != 0u && lvl_or == lvl_and && (pulled_up || lvl_or != 0u)) {
            gpio_cd = (lvl_or == 0u) ? CardDetect::Present : CardDetect::Absent;
        }
    }
    const uint32_t ps = g_ctl.mmio.rd32(command::present);
    CardDetect ps_cd = CardDetect::Unknown;
    if ((ps & kPsCardStable) != 0u && (ps & kPsCardInserted) == 0u) ps_cd = CardDetect::Absent;

    CardDetect result = CardDetect::Unknown;
    if (gpio_cd != CardDetect::Unknown) result = gpio_cd;
    else if (ps_cd == CardDetect::Absent) result = CardDetect::Absent;

    klog("[pectin:sd] card detect: SD_CDET_N=%s (iodir5=%u pullup=%u) PSTATE=0x%08x (ins=%u stable=%u cdpin=%u) -> %s%s\n",
         gpio_cd == CardDetect::Unknown ? "?" : (lvl_or ? "1" : "0"),
         (iodir >> 5) & 1u, pulled_up ? 1u : 0u, ps, (ps & kPsCardInserted) ? 1u : 0u, (ps & kPsCardStable) ? 1u : 0u,
         (ps & kPsCdPinLevel) ? 1u : 0u,
         result == CardDetect::Present ? "card present" : (result == CardDetect::Absent ? "no card" : "unknown (probing)"),
         use_cd ? "" : " [ignored: pectin_sdhci_cd=0]");
    if (!use_cd) return CardDetect::Unknown;
    return result;
}

struct CardBus {
    bus::Capabilities capabilities() const {
        uint8_t data[64]{};
        if (!read_small_pio(6, 0x00ffffff, sizeof data, data)) return {3, 1};
        klog("[pectin:sd] CMD6 caps: access_g1=0x%02x curlim_g4=0x%02x\n", data[13], data[7]);
        return {data[13], data[7]};
    }

    bool time_left(const char *name) const { return pass_budget_ok(name); }
    bool select(bus::Mode mode, unsigned limit) const { return switch_cmd6_mode(mode, limit); }
    bool clock(unsigned mhz) const { return set_clock(mhz * 1000000); }
    bool verify() const { return verify_lba0_gpt(); }

    void control(bus::Mode mode) const {
        const uint16_t old = g_ctl.mmio.rd16(kRegHostCtl2_16);
        g_ctl.mmio.wr16(kRegHostCtl2_16, bus::host_control(old, mode));
    }
    void high_speed() const {
        g_ctl.mmio.wr32(kRegHostCtl1, g_ctl.mmio.rd32(kRegHostCtl1) | 4u);
    }

    bool tune_and_verify(bus::Mode mode, unsigned current) const {
        uint32_t loops = 0;
        const bool tuned = execute_tuning(&loops);
        const bool ready = tuned && verify();
        if (ready && mode == bus::sdr104)
            klog("[pectin:sd] SDR104 200MHz TUNED & VERIFIED! (loops=%u HC2=0x%04x curLim=%u)\n",
                 loops, g_ctl.mmio.rd16(kRegHostCtl2_16), current);
        else if (ready)
            klog("[pectin:sd] SDR50 100MHz TUNED & VERIFIED! (loops=%u HC2=0x%04x)\n",
                 loops, g_ctl.mmio.rd16(kRegHostCtl2_16));
        else if (mode == bus::sdr104)
            klog("[pectin:sd] SDR104 tuning/verify failed (tuned=%d loops=%u) -> trying SDR50\n",
                 tuned ? 1 : 0, loops);
        return ready;
    }
};

bool init_card_pass(bool allow_uhs_1v8) noexcept {
    g_cmd0_failed = false;
    g_no_card_response = false;
    g_pass_start_us = now_usec();
    const uint32_t cap0 = g_ctl.mmio.rd32(kRegCap0);
    const uint32_t cap1 = g_ctl.mmio.rd32(kRegCap1);
    const uint32_t pstate0 = g_ctl.mmio.rd32(command::present);
    if (allow_uhs_1v8) {
        klog("[pectin:sd] CAP0=0x%08x CAP1=0x%08x PSTATE=0x%08x\n", cap0, cap1, pstate0);
    }

    uint32_t base_mhz = (cap0 >> 8) & 0xFFu;
    if (base_mhz == 0u) base_mhz = 200u;
    g_ctl.base_clock_hz = base_mhz * 1000000u;
    g_ctl.uhs_1v8 = false;
    g_ctl.has_cmd23 = false;
    g_ctl.has_scr = false;
    g_ctl.speed_class = 0u;
    for (uint32_t i = 0; i < 8u; ++i) g_ctl.scr[i] = 0u;
    g_ctl.mode_name = "HS-50";

    /* Configure BCM2712 Delay-Line PHY before card init */
    cfg_init_2712(base_mhz);

    /* Clean hardware power-cycle of microSD VCC & 1.8V rail via gio_aon */
    g_ctl.mmio.wr32(kRegHostCtl1, 0u);
    g_ctl.mmio.wr16(kRegHostCtl2_16, 0u);
    gio_set_sd_rails(false, false);
    udelay(25000u);
    gio_set_sd_rails(true, false);
    udelay(25000u);

    if (!reset_lines(0x01u)) {
        klog("[pectin:sd] SW_RESET_ALL failed\n");
        return false;
    }

    g_ctl.mmio.wr16(kRegHostCtl2_16, 0u);
    g_ctl.mmio.wr32(kRegHostCtl1, 0x00000F00u);  /* 3.3V | Bus Power ON */
    udelay(15000u);

    g_ctl.mmio.wr32(kRegIntStsEn, 0xFFFFFFFFu);
    g_ctl.mmio.wr32(kRegIntSigEn, 0u);
    g_ctl.mmio.wr32(command::interrupt, 0xFFFFFFFFu);

    if (!set_clock(400000u)) return false;

    uint32_t resp[4] = {};
    if (!send_cmd(0u, 0u, kRespNone, nullptr)) {
        g_cmd0_failed = true;
        klog("[pectin:sd] CMD0 failed\n");
        return false;
    }
    udelay(2000u);

    const bool v2 = send_cmd(8u, 0x000001AAu, kResp48, resp) && ((resp[0] & 0xFFFu) == 0x1AAu);
    /* Request HCS (SDHC/SDXC), XPC (Max Performance power budget), and S18R (1.8V UHS-I!) */
    uint32_t acmd41_arg = 0x00FF8000u;
    if (v2) {
        acmd41_arg |= 0x40000000u | 0x10000000u;
        if (allow_uhs_1v8) acmd41_arg |= 0x01000000u;  /* S18R */
    }

    /* SD Physical Layer Spec 4.2.3: repeat ACMD41 until the card leaves the busy state, for at
     * most 1 s from the first ACMD41. Bounded by elapsed time, not attempts. */
    uint32_t ocr = 0;
    bool ready = false;
    uint32_t attempts = 0, cmd55_fail = 0, acmd41_fail = 0;
    const uint64_t acmd_t0 = now_usec();
    const Deadline acmd_dl(kAcmd41TimeoutUs);
    while (!ready) {
        ++attempts;
        if (!send_cmd(55u, 0u, kResp48, resp)) {
            ++cmd55_fail;
        } else if (send_cmd(41u, acmd41_arg, kResp48NoCrc, resp)) {
            ocr = resp[0];
            if ((ocr & 0x80000000u) != 0u) {
                ready = true;
                break;
            }
        } else {
            ++acmd41_fail;
        }
        if (acmd_dl.expired()) break;
        udelay(2000u);
    }
    const uint64_t acmd_ms = (now_usec() - acmd_t0) / 1000ULL;
    if (!ready) {
        g_no_card_response = !v2 && cmd55_fail == attempts;
        klog("[pectin:sd] ACMD41 timeout after %llu ms (%u tries, CMD55 fail=%u ACMD41 fail=%u, v2=%d ocr=0x%08x) "
             "-> card not usable\n",
             static_cast<unsigned long long>(acmd_ms), attempts, cmd55_fail, acmd41_fail, v2 ? 1 : 0, ocr);
        return false;
    }
    klog("[pectin:sd] ACMD41 ready after %llu ms (%u tries, v2=%d ocr=0x%08x)\n",
         static_cast<unsigned long long>(acmd_ms), attempts, v2 ? 1 : 0, ocr);
    g_ctl.sdhc = ((ocr & 0x40000000u) != 0u);

    /* Execute SD 3.01 CMD11 1.8V voltage switch if card accepted S18A */
    if (allow_uhs_1v8 && ((ocr & 0x01000000u) != 0u)) {
        if (switch_to_1v8_signaling()) {
            g_ctl.uhs_1v8 = true;
            klog("[pectin:sd] CMD11 1.8V UHS-I signaling switch OK! (ocr=0x%08x)\n", ocr);
        } else {
            klog("[pectin:sd] CMD11 1.8V switch failed -> retrying clean 3.3V init\n");
            return false;
        }
    }

    if (!pass_budget_ok("CMD2")) return false;
    if (!send_cmd(2u, 0u, kResp136, resp)) {
        klog("[pectin:sd] CMD2 failed\n");
        return false;
    }
    const uint32_t cid3 = resp[3];
    const uint32_t cid2 = resp[2];
    for (uint32_t i = 0; i < 4u; ++i) g_ctl.cid[i] = resp[i];

    if (!send_cmd(3u, 0u, kResp48, resp)) {
        klog("[pectin:sd] CMD3 failed\n");
        return false;
    }
    g_ctl.rca = resp[0] & 0xFFFF0000u;

    if (!send_cmd(9u, g_ctl.rca, kResp136, resp)) {
        klog("[pectin:sd] CMD9 failed\n");
        return false;
    }
    const CardData csd{resp};
    const uint32_t csd_ver = csd.version();
    g_ctl.capacity_bytes = csd.capacity();
    g_ctl.block_count = g_ctl.capacity_bytes / kBlockSize;

    if (!send_cmd(7u, g_ctl.rca, kResp48Busy, resp)) {
        klog("[pectin:sd] CMD7 failed\n");
        return false;
    }

    /* Switch to 4-bit bus */
    if (send_cmd(55u, g_ctl.rca, kResp48, resp) && send_cmd(6u, 2u, kResp48, resp)) {
        g_ctl.mmio.wr32(kRegHostCtl1, 0x00000F02u);  /* 3.3V ON | 4-bit bus */
    }
    if (!g_ctl.sdhc) send_cmd(16u, 512u, kResp48, resp);

    /* Read 8-byte SCR via ACMD51 to check CMD23 (SET_BLOCK_COUNT) and SD spec version */
    uint8_t scr[8]{};
    if (send_cmd(55u, g_ctl.rca, kResp48, resp) && read_small_pio(51u, 0u, 8u, scr)) {
        for (uint32_t i = 0; i < 8u; ++i) g_ctl.scr[i] = scr[i];
        g_ctl.has_scr = true;
        /* SCR[33] = byte 3 bit 1 -> SET_BLOCK_COUNT (CMD23) supported */
        g_ctl.has_cmd23 = ((scr[3] & 0x02u) != 0u);
        klog("[pectin:sd] SCR=%02x%02x%02x%02x cmd23=%d\n",
             scr[0], scr[1], scr[2], scr[3], g_ctl.has_cmd23 ? 1 : 0);
    }

    /* Read 64-byte SD Status via ACMD13 (optional) for hardware Speed Class (byte 8) */
    uint8_t ssr[64]{};
    if (send_cmd(55u, g_ctl.rca, kResp48, resp) && read_small_pio(13u, 0u, 64u, ssr)) {
        g_ctl.speed_class = ssr[8];
    }

    if (!pass_budget_ok("bus speed switch")) return false;
    int max_mhz = 200;
    kpi_PE_parse_boot_argn("pectin_sdhci_mhz", &max_mhz, sizeof(max_mhz));
    CardBus port;
    const auto selected = bus::negotiate(port, g_ctl.uhs_1v8, max_mhz);
    if (selected.name) g_ctl.mode_name = selected.name;
    if (!selected.mhz) return false;
    g_ctl.active_mhz = selected.mhz;

    /* Data cards stay read-only by default. Startup selection runs after the GPT read. */
    g_ctl.read_only = true;
    int rw_arg = 0;
    if (kpi_PE_parse_boot_argn("pectin_sdhci_rw", &rw_arg, sizeof(rw_arg)) && rw_arg == 1) {
        g_ctl.read_only = false;
    }

    /* Optional 8 MiB sequential read self-benchmark (enable via pectin_sdhci_bench=1) */
    uint32_t mbps = 0u;
    int bench_arg = 0;
    if (kpi_PE_parse_boot_argn("pectin_sdhci_bench", &bench_arg, sizeof(bench_arg)) &&
        bench_arg == 1 && g_ctl.block_count >= 16384ULL) {
        const uint64_t t0 = now_usec();
        const auto bench = storage::issue(0, 16384, card::sector, g_ctl.capacity.blocks(),
            [](storage::Chunk chunk) { return transfer(chunk.lba, chunk.blocks, true, g_ctl.bounce); });
        const uint64_t dt = now_usec() - t0;
        if (bench.complete && dt > 0ULL) {
            /* 8 MiB = 8,388,608 bytes; MB/s = (8388608 / dt_us) */
            mbps = static_cast<uint32_t>((8ULL * 1000000ULL) / dt);
        }
    }

    klog("[pectin:sd] ONLINE! mode=%s clk=%uMHz dma=%s cmd23=%d bench=%uMB/s RCA=0x%04x "
         "SDHC=%d CSDv%u CID=%08x:%08x ro=%d sectors=%llu (%llu MiB)\n",
         g_ctl.mode_name, g_ctl.active_mhz, g_ctl.use_adma2 ? "ADMA2-64" : "PIO",
         g_ctl.has_cmd23 ? 1 : 0, mbps,
         g_ctl.rca >> 16, g_ctl.sdhc ? 1 : 0, csd_ver + 1u, cid3, cid2,
         g_ctl.read_only ? 1 : 0,
         static_cast<unsigned long long>(g_ctl.block_count),
         static_cast<unsigned long long>(g_ctl.capacity_bytes / (1024ULL * 1024ULL)));
    return true;
}

bool init_card_locked(bool skip_cd_detect) noexcept {
    /* Card detect before the rail power cycle: an empty slot is never powered or probed. */
    if (!skip_cd_detect && detect_card() == CardDetect::Absent) return false;

    const uint64_t t0 = now_usec();
    bool ok = false;
    int no_uhs = 0;
    kpi_PE_parse_boot_argn("pectin_sdhci_no_uhs", &no_uhs, sizeof(no_uhs));
    if (!no_uhs) {
        ok = init_card_pass(true);
        if (!ok && g_no_card_response) {
            /* Pass 1 already ran at 3.3V / 400 kHz up to ACMD41 (S18R is only a request bit), so
             * a card that never answered CMD8 or a single CMD55 will not answer a 3.3V retry. */
            klog("[pectin:sd] no response to CMD8/CMD55 at 3.3V -> no card in the slot, skipping 3.3V retry\n");
        } else if (!ok && !g_cmd0_failed) {
            klog("[pectin:sd] UHS-I init pass failed -> falling back to 3.3V High-Speed\n");
            ok = init_card_pass(false);
        }
        /* CMD0 failing in pass 1 means nothing answers at 3.3V / 400 kHz: no second pass. */
    } else {
        ok = init_card_pass(false);
    }
    if (!ok) {
        power_off_slot_locked();
    }
    klog("[pectin:sd] card init %s in %llu ms\n", ok ? "OK" : "FAILED",
         static_cast<unsigned long long>((now_usec() - t0) / 1000ULL));
    return ok;
}

/* =========================================================================
 * IOBlockStorageDevice virtual method implementations
 * ========================================================================= */
const OSMetaClass *mc_getMetaClass(const void *) noexcept { return g_meta.as_meta(); }
OSObject *mc_alloc(const OSMetaClass *) noexcept { return nullptr; }
void dtor_noop(void *) noexcept {}

IOReturn blk_doEjectMedia(void *self) noexcept {
    if (g_ctl.is_root_card) return kIOReturnUnsupported;
    if (!g_ctl.lock) return kIOReturnOffline;
    kpi_IOLockLock(g_ctl.lock);
    const bool active = is_active_instance(self);
    if (active) {
        __atomic_store_n(&g_ctl.ejected, true, __ATOMIC_RELEASE);
        __atomic_store_n(&g_ctl.online, false, __ATOMIC_RELEASE);
        power_off_slot_locked();
    }
    kpi_IOLockUnlock(g_ctl.lock);
    if (active) {
        update_slot_card_properties(false);
        klog("[pectin:sd] Ejected SD card -> slot powered off (safe to remove)\n");
    }
    return kIOReturnSuccess;
}
IOReturn blk_doFormatMedia(void *, uint64_t) noexcept { return kIOReturnUnsupported; }

uint32_t blk_doGetFormatCapacities(const void *self, uint64_t *capacities, uint32_t max_count) noexcept {
    if (!is_active_instance(self)) return 0u;
    if (capacities && max_count >= 1u) capacities[0] = g_ctl.capacity_bytes;
    return 1u;
}

IOReturn blk_doLockUnlockMedia(void *, bool) noexcept { return kIOReturnUnsupported; }
IOReturn blk_doSynchronizeCache(void *self) noexcept {
    if (!is_active_instance(self) || !__atomic_load_n(&g_ctl.online, __ATOMIC_ACQUIRE)) {
        return kIOReturnNotReady;
    }
    return kIOReturnSuccess;
}
IOReturn blk_doSynchronize(void *self, uint64_t, uint64_t, uint32_t) noexcept {
    return blk_doSynchronizeCache(self);
}

char *blk_getVendorString(void *) noexcept {
    static char s[] = "";
    return s;
}
char *blk_getProductString(void *self) noexcept {
    return instance_identity(self).name;
}
char *blk_getRevisionString(void *self) noexcept {
    return instance_identity(self).revision;
}
char *blk_getAdditionalInfo(void *self) noexcept {
    return instance_identity(self).transport;
}

IOReturn blk_reportBlockSize(void *, uint64_t *out) noexcept {
    if (!out) return kIOReturnBadArgument;
    *out = kBlockSize;
    return kIOReturnSuccess;
}

IOReturn blk_reportMaxValidBlock(void *self, uint64_t *out) noexcept {
    if (!out) return kIOReturnBadArgument;
    if (!is_active_instance(self) || g_ctl.block_count == 0u) {
        *out = 0ULL;
        return kIOReturnOffline;
    }
    *out = g_ctl.block_count - 1ULL;
    return kIOReturnSuccess;
}

IOReturn blk_reportMediaState(void *self, bool *media_present, bool *changed_state) noexcept {
    const bool present = is_active_instance(self) &&
                         __atomic_load_n(&g_ctl.online, __ATOMIC_ACQUIRE) &&
                         !__atomic_load_n(&g_ctl.ejected, __ATOMIC_ACQUIRE);
    if (media_present) *media_present = present;
    if (changed_state) *changed_state = false;
    return kIOReturnSuccess;
}

IOReturn blk_reportEjectability(void *, bool *out) noexcept {
    if (!out) return kIOReturnBadArgument;
    *out = !g_ctl.is_root_card;
    return kIOReturnSuccess;
}

IOReturn blk_reportLockability(void *, bool *out) noexcept {
    if (!out) return kIOReturnBadArgument;
    *out = false;
    return kIOReturnSuccess;
}

IOReturn blk_reportPollRequirements(void *, bool *poll_req, bool *poll_exp) noexcept {
    if (poll_req) *poll_req = false;
    if (poll_exp) *poll_exp = false;
    return kIOReturnSuccess;
}

IOReturn blk_reportRemovability(void *, bool *out) noexcept {
    if (!out) return kIOReturnBadArgument;
    *out = !g_ctl.is_root_card;
    return kIOReturnSuccess;
}

IOReturn blk_reportWriteProtection(void *, bool *out) noexcept {
    if (!out) return kIOReturnBadArgument;
    *out = g_ctl.read_only;
    return kIOReturnSuccess;
}

IOReturn blk_getWriteCacheState(void *, bool *out) noexcept {
    if (!out) return kIOReturnBadArgument;
    *out = false;
    return kIOReturnSuccess;
}

IOReturn blk_setWriteCacheState(void *, bool) noexcept { return kIOReturnUnsupported; }

IOReturn blk_doAsyncReadWrite(void *self, IOMemoryDescriptor *buffer, uint64_t block, uint64_t count,
                              IOStorageAttributes *, IOStorageCompletion *completion) noexcept {
    if (!buffer || !completion || !completion->action || !g_ctl.lock || count == 0u) {
        return kIOReturnBadArgument;
    }

    const IOByteCount length = count * kBlockSize;
    const IODirection dir = kpi_IOMemoryDescriptor_getDirection(buffer) & 0x3u;
    if (kpi_IOMemoryDescriptor_getLength(buffer) < length ||
        (dir != kIODirectionIn && dir != kIODirectionOut)) {
        return kIOReturnBadArgument;
    }

    kpi_IOLockLock(g_ctl.lock);
    if (!is_active_instance(self) || !__atomic_load_n(&g_ctl.online, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&g_ctl.ejected, __ATOMIC_ACQUIRE)) {
        kpi_IOLockUnlock(g_ctl.lock);
        return kIOReturnOffline;
    }
    if (block >= g_ctl.block_count || count > g_ctl.block_count - block) {
        kpi_IOLockUnlock(g_ctl.lock);
        return kIOReturnBadArgument;
    }
    static uint32_t s_io_logs = 0;
    if (s_io_logs < 6u) {
        s_io_logs++;
        klog("[pectin:sd] I/O #%u dir=%u lba=%llu cnt=%llu\n",
             s_io_logs, dir, static_cast<unsigned long long>(block),
             static_cast<unsigned long long>(count));
    }
    if (dir == kIODirectionOut && g_ctl.read_only) {
        kpi_IOLockUnlock(g_ctl.lock);
        complete_storage(completion, kIOReturnLockedWrite, 0u);
        return kIOReturnSuccess;
    }

    const bool write = dir == kIODirectionOut;
    auto copy = [&](uint64_t offset, uint64_t bytes) {
        const auto copied = write
            ? kpi_IOMemoryDescriptor_readBytes(buffer, offset, g_ctl.bounce, bytes)
            : kpi_IOMemoryDescriptor_writeBytes(buffer, offset, g_ctl.bounce, bytes);
        return copied == bytes;
    };
    auto card = [&](uint64_t sector, uint32_t sectors) {
        return transfer(sector, sectors, !write, g_ctl.bounce);
    };
    const auto result = storage::issue(block, count, kBlockSize, g_ctl.capacity.blocks(), [&](storage::Chunk chunk) {
        if (!is_active_instance(self) || !__atomic_load_n(&g_ctl.online, __ATOMIC_ACQUIRE) ||
            __atomic_load_n(&g_ctl.ejected, __ATOMIC_ACQUIRE)) return false;
        return storage::buffered(chunk, write, copy, card);
    });
    kpi_IOLockUnlock(g_ctl.lock);
    complete_storage(completion, result.complete ? kIOReturnSuccess : kIOReturnIOError, result.bytes);
    return kIOReturnSuccess;
}

bool setup_dma_buffers() noexcept {
    int no_dma = 0;
    kpi_PE_parse_boot_argn("pectin_sdhci_no_dma", &no_dma, sizeof(no_dma));

    g_ctl.dma_md = kpi_IOBufferMemoryDescriptor_withOptions(
        kIODirectionInOut, kDmaBufBytes, kHostPageSize);
    g_ctl.desc_md = kpi_IOBufferMemoryDescriptor_withOptions(
        kIODirectionInOut, kHostPageSize, kHostPageSize);

    if (g_ctl.dma_md && g_ctl.desc_md) {
        auto *dmd = reinterpret_cast<IOMemoryDescriptor *>(g_ctl.dma_md);
        auto *tmd = reinterpret_cast<IOMemoryDescriptor *>(g_ctl.desc_md);
        if (kpi_IOGeneralMemoryDescriptor_prepare(dmd, kIODirectionInOut) == kIOReturnSuccess &&
            kpi_IOGeneralMemoryDescriptor_prepare(tmd, kIODirectionInOut) == kIOReturnSuccess) {
            g_ctl.bounce = static_cast<uint8_t *>(kpi_IOBufferMemoryDescriptor_getBytesNoCopy(g_ctl.dma_md));
            if (g_ctl.bounce) g_ctl.capacity = {card::dmaBytes};
            g_ctl.desc_va = static_cast<Descriptor *>(kpi_IOBufferMemoryDescriptor_getBytesNoCopy(g_ctl.desc_md));
            IOByteCount tlen = 0;
            g_ctl.desc_pa = kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(tmd, 0u, &tlen, 0u);

            IOByteCount off = 0;
            g_ctl.dma_seg_count = 0u;
            while (off < kDmaBufBytes && g_ctl.dma_seg_count < kMaxAdmaDescs) {
                IOByteCount slen = 0;
                const uint64_t spa = kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(dmd, off, &slen, 0u);
                if (!spa || !slen) break;
                if (off + slen > kDmaBufBytes) slen = kDmaBufBytes - off;
                g_ctl.dma_segs[g_ctl.dma_seg_count++] = {spa, static_cast<uint32_t>(slen)};
                off += slen;
            }
            if (!no_dma && g_ctl.bounce && g_ctl.desc_va && g_ctl.desc_pa &&
                tlen >= sizeof(Descriptor) * kMaxAdmaDescs && off == kDmaBufBytes) {
                g_ctl.use_adma2 = true;
                klog("[pectin:sd] ADMA2-64 DMA ready: 512KiB (%u phys segs), desc_pa=0x%llx\n",
                     g_ctl.dma_seg_count, static_cast<unsigned long long>(g_ctl.desc_pa));
                return true;
            }
        }
    }

    /* Fallback to plain PIO bounce buffer if DMA buffer allocation failed */
    if (!g_ctl.bounce) {
        g_ctl.bounce = static_cast<uint8_t *>(kpi_IOMallocData(card::programmedBytes));
        if (g_ctl.bounce) g_ctl.capacity = {card::programmedBytes};
    }
    g_ctl.use_adma2 = false;
    return (g_ctl.bounce != nullptr);
}

}  // namespace

static bool ensure_meta() noexcept {
    if (g_meta_ready) return true;
    void *mod = kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    if (!g_meta.init("PectinPi5SDHCI", &kpi_gMetaClass_IOBlockStorageDevice, kInstanceSize, mc_alloc)) {
        if (mod) kpi_OSMetaClass_postModLoad(mod);
        klog("[pectin:sd] failed to initialize OSMetaClass\n");
        return false;
    }
    if (mod) kpi_OSMetaClass_postModLoad(mod);
    g_vptr = clone_vtable(kpi_vtable_IOBlockStorageDevice, kpi::kVtableSlotsIOBlockStorageDevice);
    if (!g_vptr) {
        klog("[pectin:sd] failed to allocate vtable\n");
        return false;
    }

    set_vslot(g_vptr, kpi::kSlotDtorD1, dtor_noop);
    set_vslot(g_vptr, kpi::kSlotDtorD0, dtor_noop);
    set_vslot(g_vptr, kpi::kSlotGetMetaClass, mc_getMetaClass);
    set_vslot(g_vptr, kpi::kSlotBlkDoEjectMedia, blk_doEjectMedia);
    set_vslot(g_vptr, kpi::kSlotBlkDoFormatMedia, blk_doFormatMedia);
    set_vslot(g_vptr, kpi::kSlotBlkDoGetFormatCapacities, blk_doGetFormatCapacities);
    set_vslot(g_vptr, kpi::kSlotBlkDoLockUnlockMedia, blk_doLockUnlockMedia);
    set_vslot(g_vptr, kpi::kSlotBlkDoSynchronizeCache, blk_doSynchronizeCache);
    set_vslot(g_vptr, kpi::kSlotBlkGetVendorString, blk_getVendorString);
    set_vslot(g_vptr, kpi::kSlotBlkGetProductString, blk_getProductString);
    set_vslot(g_vptr, kpi::kSlotBlkGetRevisionString, blk_getRevisionString);
    set_vslot(g_vptr, kpi::kSlotBlkGetAdditionalInfo, blk_getAdditionalInfo);
    set_vslot(g_vptr, kpi::kSlotBlkReportBlockSize, blk_reportBlockSize);
    set_vslot(g_vptr, kpi::kSlotBlkReportEjectability, blk_reportEjectability);
    set_vslot(g_vptr, kpi::kSlotBlkReportLockability, blk_reportLockability);
    set_vslot(g_vptr, kpi::kSlotBlkReportMaxValidBlock, blk_reportMaxValidBlock);
    set_vslot(g_vptr, kpi::kSlotBlkReportMediaState, blk_reportMediaState);
    set_vslot(g_vptr, kpi::kSlotBlkReportPollRequirements, blk_reportPollRequirements);
    set_vslot(g_vptr, kpi::kSlotBlkReportRemovability, blk_reportRemovability);
    set_vslot(g_vptr, kpi::kSlotBlkReportWriteProtection, blk_reportWriteProtection);
    set_vslot(g_vptr, kpi::kSlotBlkGetWriteCacheState, blk_getWriteCacheState);
    set_vslot(g_vptr, kpi::kSlotBlkSetWriteCacheState, blk_setWriteCacheState);
    set_vslot(g_vptr, kpi::kSlotBlkDoAsyncReadWrite, blk_doAsyncReadWrite);
    set_vslot(g_vptr, kpi::kSlotBlkDoSynchronize, blk_doSynchronize);
    g_meta_ready = true;
    return true;
}

static void dict_set_str_local(OSDictionary *d, const char *key, const char *val) noexcept {
    if (!d || !val || !val[0]) return;
    if (OSObject *s = kpi_OSString_withCString(val)) {
        kpi_OSDictionary_setObject(d, key, s);
        kpi_OSObject_release(s);
    }
}

static void dict_set_num_local(OSDictionary *d, const char *key, uint64_t val, uint32_t bits) noexcept {
    if (!d) return;
    if (OSObject *n = kpi_OSNumber_withNumber(val, bits)) {
        kpi_OSDictionary_setObject(d, key, n);
        kpi_OSObject_release(n);
    }
}

static void set_u64_data_prop(IOService *svc, const char *key, uint64_t val) noexcept {
    if (!svc) return;
    if (OSData *d = kpi_OSData_withBytes(&val, sizeof(val))) {
        kpi_IORegistryEntry_setPropObj(svc, key, reinterpret_cast<OSObject *>(d));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(d));
    }
}

/* Publish a permanent AppleSDXC -> AppleSDXCSlot parent hierarchy so macOS System Information
 * (SPCardReaderReporter: Hardware -> Card Reader) recognizes the Pi 5's built-in microSD reader
 * even when the slot is empty.
 *
 * Safety:
 *  - PectinPi5SDXC (AppleSDXC subclass, IOService vtable) IS registerService()d so
 *    IOServiceMatching("AppleSDXC") finds it; zero kexts match IOProviderClass=AppleSDXC.
 *  - PectinPi5SDXCSlot (AppleSDXCSlot subclass, IOService vtable) is NEVER registerService()d:
 *    SPCardReaderReporter walks children directly via IORegistryEntryCreateIterator, so stock
 *    AppleSDXCBlockStorageDevice (IOProviderClass=AppleSDXCSlot) can never match or cast it. */
static void ensure_reader_nodes() noexcept {
    if (g_reader_ready) return;
    g_reader_ready = true;

    const int krc = kpi_OSKextLoadKextWithIdentifier("com.apple.driver.AppleSDXC");
    const bool has_sdxc = (krc == 0) &&
                          (*reinterpret_cast<const volatile uint64_t *>(&kpi_gMetaClass_AppleSDXC) != 0ULL) &&
                          (*reinterpret_cast<const volatile uint64_t *>(&kpi_gMetaClass_AppleSDXCSlot) != 0ULL);
    if (!has_sdxc) {
        klog("[pectin:sd] AppleSDXC kext load rc=0x%x -> skipping native Card Reader profiler nodes\n", krc);
        return;
    }

    void *mod = kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    const bool ok = g_sdxc_meta.init("PectinPi5SDXC", &kpi_gMetaClass_AppleSDXC, kInstanceSize, mc_alloc) &&
                    g_slot_meta.init("PectinPi5SDXCSlot", &kpi_gMetaClass_AppleSDXCSlot, kInstanceSize, mc_alloc);
    if (mod) kpi_OSMetaClass_postModLoad(mod);
    if (!ok) {
        klog("[pectin:sd] failed to init AppleSDXC/AppleSDXCSlot metaclasses\n");
        return;
    }

    g_sdxc_vptr = clone_vtable(kpi_vtable_IOService, kpi::kVtableSlotsIOService);
    g_slot_vptr = clone_vtable(kpi_vtable_IOService, kpi::kVtableSlotsIOService);
    void *ctrl_obj = kpi_IOMallocData(kInstanceSize);
    void *slot_obj = kpi_IOMallocData(kInstanceSize);
    if (!g_sdxc_vptr || !g_slot_vptr || !ctrl_obj || !slot_obj) {
        klog("[pectin:sd] out of memory allocating AppleSDXC reader nodes\n");
        return;
    }
    set_vslot(g_sdxc_vptr, kpi::kSlotDtorD1, dtor_noop);
    set_vslot(g_sdxc_vptr, kpi::kSlotDtorD0, dtor_noop);
    set_vslot(g_sdxc_vptr, kpi::kSlotGetMetaClass, sdxc_getMetaClass);
    set_vslot(g_slot_vptr, kpi::kSlotDtorD1, dtor_noop);
    set_vslot(g_slot_vptr, kpi::kSlotDtorD0, dtor_noop);
    set_vslot(g_slot_vptr, kpi::kSlotGetMetaClass, slot_getMetaClass);

    IOService *resources = kpi_IOService_getResourceService();
    if (!resources) return;

    mem_zero(ctrl_obj, kInstanceSize);
    auto *ctrl = static_cast<IOService *>(ctrl_obj);
    kpi_IOService_ctor(ctrl, g_sdxc_meta.as_meta());
    install_vptr(ctrl, g_sdxc_vptr);
    kpi_OSMetaClass_instanceConstructed(g_sdxc_meta.as_meta());
    if (!kpi_IOService_init(ctrl, nullptr)) return;

    kpi_IORegistryEntry_setName(ctrl, "AppleSDXC", nullptr);
    kpi_IORegistryEntry_setPropStr(ctrl, "IOClass", "PectinPi5SDXC");
    if (OSDictionary *proto = kpi_OSDictionary_withCapacity(2u)) {
        dict_set_str_local(proto, "Physical Interconnect", "Secure Digital");
        dict_set_str_local(proto, "Physical Interconnect Location", "Internal");
        kpi_IORegistryEntry_setPropObj(ctrl, "Protocol Characteristics", reinterpret_cast<OSObject *>(proto));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(proto));
    }
    /* SPCardReaderController reads vendor-id/device-id/revision-id as 64-bit values from NSData
     * (`ldr x9, [x0]`, formatted "0x%04lx"), so 8-byte OSData avoids upper-32-bit garbage. */
    pectin::mbox::Telemetry tel{};
    pectin::mbox::query_telemetry(tel);
    set_u64_data_prop(ctrl, "vendor-id", 0x14e4ULL);                     /* Broadcom */
    set_u64_data_prop(ctrl, "device-id", 0x2712ULL);                     /* BCM2712 */
    set_u64_data_prop(ctrl, "revision-id", static_cast<uint64_t>(tel.board_rev & 0xFu));

    if (!kpi_IOService_attach(ctrl, resources)) return;
    kpi_IOService_start(ctrl, resources);

    mem_zero(slot_obj, kInstanceSize);
    auto *slot = static_cast<IOService *>(slot_obj);
    kpi_IOService_ctor(slot, g_slot_meta.as_meta());
    install_vptr(slot, g_slot_vptr);
    kpi_OSMetaClass_instanceConstructed(g_slot_meta.as_meta());
    if (!kpi_IOService_init(slot, nullptr)) return;

    kpi_IORegistryEntry_setName(slot, "AppleSDXCSlot", nullptr);
    kpi_IORegistryEntry_setPropStr(slot, "IOClass", "PectinPi5SDXCSlot");
    kpi_IORegistryEntry_setPropBool(slot, "Card Present", false);
    if (!kpi_IOService_attach(slot, ctrl)) return;
    kpi_IOService_start(slot, ctrl);
    /* Intentionally DO NOT call registerService(slot): AppleSDXCBlockStorageDevice matches it. */

    g_ctl.sdxc_ctrl = ctrl;
    g_ctl.sdxc_slot = slot;
    kpi_IOService_registerService(ctrl, 0u);
    klog("[pectin:sd] Registered native AppleSDXC/AppleSDXCSlot card reader (vendor=0x14e4 device=0x2712)\n");
}

static const char *decode_sd_spec_version(const uint8_t scr[8]) noexcept {
    const uint32_t sd_spec  = scr[0] & 0x0Fu;
    const uint32_t sd_spec3 = (scr[2] >> 7) & 1u;
    const uint32_t sd_spec4 = (scr[2] >> 2) & 1u;
    const uint32_t sd_specx = ((scr[2] & 0x03u) << 2) | ((scr[3] >> 6) & 0x03u);
    if (sd_spec == 2u && sd_spec3 != 0u) {
        if (sd_specx >= 5u) return "9.xx";
        if (sd_specx == 4u) return "8.xx";
        if (sd_specx == 3u) return "7.xx";
        if (sd_specx == 2u) return "6.xx";
        if (sd_specx == 1u) return "5.xx";
        if (sd_spec4 != 0u) return "4.xx";
        return "3.00";
    }
    if (sd_spec == 2u) return "2.00";
    if (sd_spec == 1u) return "1.10";
    return "1.01";
}

namespace {
void decode_cid_name_revision(uint32_t w2, uint32_t w1, char (&name)[6], char (&revision)[4]) noexcept {
    const char raw[5] = {static_cast<char>(w2 >> 24), static_cast<char>(w2 >> 16),
                         static_cast<char>(w2 >> 8), static_cast<char>(w2), static_cast<char>(w1 >> 24)};
    uint32_t n = 0u;
    for (char c : raw)
        if (c >= 0x20 && c < 0x7f) name[n++] = c;
    while (n && name[n - 1u] == ' ') --n;
    name[n] = '\0';

    const uint32_t major = (w1 >> 20) & 0xFu;
    const uint32_t minor = (w1 >> 16) & 0xFu;
    revision[0] = '\0';
    if (major <= 9u && minor <= 9u) {
        revision[0] = static_cast<char>('0' + major);
        revision[1] = '.';
        revision[2] = static_cast<char>('0' + minor);
        revision[3] = '\0';
    }
}

void format_transport(char (&out)[48], const char *mode, uint32_t mhz, bool adma) noexcept {
    if (!mode || !mhz) return;
    size_t pos = 0u;
    auto append = [&](const char *str) noexcept {
        while (*str && pos + 1u < sizeof(out)) out[pos++] = *str++;
    };
    append(mode);
    append(" ");
    char digits[10];
    size_t n = 0u;
    while (mhz) {
        digits[n++] = static_cast<char>('0' + (mhz % 10u));
        mhz /= 10u;
    }
    while (n && pos + 1u < sizeof(out)) out[pos++] = digits[--n];
    append(adma ? "MHz ADMA2-64" : "MHz PIO");
    out[pos] = '\0';
}

/* Update AppleSDXCSlot "Card Present" and "Card Characteristics" from live hardware registers.
 * Must be called outside g_ctl.lock (allocates IOKit OSDictionary/OSString/OSNumber objects). */
void update_slot_card_properties(bool present) noexcept {
    IOService *slot = g_ctl.sdxc_slot;
    if (!slot) return;

    if (!present) {
        kpi_IORegistryEntry_setPropBool(slot, "Card Present", false);
        if (OSDictionary *empty = kpi_OSDictionary_withCapacity(1u)) {
            kpi_IORegistryEntry_setPropObj(slot, "Card Characteristics", reinterpret_cast<OSObject *>(empty));
            kpi_OSObject_release(reinterpret_cast<const OSObject *>(empty));
        }
        return;
    }

    uint32_t cid[4]{};
    uint8_t scr[8]{};
    bool has_scr = false;
    bool sdhc = false;
    uint8_t speed_class = 0u;
    uint64_t cap_bytes = 0ULL;

    kpi_IOLockLock(g_ctl.lock);
    for (uint32_t i = 0; i < 4u; ++i) cid[i] = g_ctl.cid[i];
    for (uint32_t i = 0; i < 8u; ++i) scr[i] = g_ctl.scr[i];
    has_scr = g_ctl.has_scr;
    sdhc = g_ctl.sdhc;
    speed_class = g_ctl.speed_class;
    cap_bytes = g_ctl.capacity_bytes;
    kpi_IOLockUnlock(g_ctl.lock);

    /* SD CID bit layout in SDHCI RESP[119:0] (= CID[127:8]):
     *   MID = RESP[119:112] = cid[3][23:16]
     *   OID = RESP[111:96]  = cid[3][15:0] (2 ASCII chars)
     *   PNM = RESP[95:56]   = cid[2][31:0] + cid[1][31:24] (5 ASCII chars)
     *   PRV = RESP[55:48]   = cid[1][23:16] (major.minor BCD)
     *   PSN = RESP[47:16]   = cid[1][15:0]:cid[0][31:16] (32-bit serial)
     *   MDT = RESP[11:0]    = cid[0][11:0] (year = 2000 + bits[11:4], month = bits[3:0]) */
    const uint32_t w3 = cid[3], w2 = cid[2], w1 = cid[1], w0 = cid[0];
    const uint32_t mid = (w3 >> 16) & 0xFFu;
    const uint32_t o0 = (w3 >> 8) & 0xFFu;
    const uint32_t o1 = w3 & 0xFFu;
    const uint32_t oid16 = (o0 << 8) | o1;
    char pnm[6] = {};
    char prv[4] = {};
    decode_cid_name_revision(w2, w1, pnm, prv);
    const uint32_t psn = ((w1 & 0xFFFFu) << 16) | (w0 >> 16);
    char mdt_str[8] = {};
    {
        const uint32_t mdt = w0 & 0xFFFu;
        const uint32_t yr = 2000u + ((mdt >> 4) & 0xFFu);
        const uint32_t mo = mdt & 0x0Fu;
        if (mo >= 1u && mo <= 12u && yr >= 2000u && yr <= 2255u) {
            mdt_str[0] = static_cast<char>('0' + ((yr / 1000u) % 10u));
            mdt_str[1] = static_cast<char>('0' + ((yr / 100u) % 10u));
            mdt_str[2] = static_cast<char>('0' + ((yr / 10u) % 10u));
            mdt_str[3] = static_cast<char>('0' + (yr % 10u));
            mdt_str[4] = '-';
            mdt_str[5] = static_cast<char>('0' + (mo / 10u));
            mdt_str[6] = static_cast<char>('0' + (mo % 10u));
        }
    }
    const char *card_type = "SD";
    if (cap_bytes > (32ULL * 1024ULL * 1024ULL * 1024ULL)) card_type = "SDXC";
    else if (sdhc) card_type = "SDHC";

    if (OSDictionary *cc = kpi_OSDictionary_withCapacity(10u)) {
        dict_set_str_local(cc, "Card Type", card_type);
        if (speed_class >= 1u && speed_class <= 4u) {
            dict_set_num_local(cc, "Speed Class", speed_class, 64u);
        }
        dict_set_str_local(cc, "Product Name", pnm);
        /* SPCardReaderReporter decodes "Application ID" via [val intValue], byte-swapping the
         * low 16 bits into a 2-byte ASCII prefix (e.g. 0x5344 -> "SD") prepended to Product Name.
         * Publish it as a 16-bit OSNumber only when both CID OID bytes are printable ASCII so
         * non-ASCII/zero OIDs can never introduce NUL bytes into the serialized string. */
        if (o0 >= 0x20u && o0 < 0x7fu && o1 >= 0x20u && o1 < 0x7fu) {
            dict_set_num_local(cc, "Application ID", oid16, 16u);
        }
        dict_set_num_local(cc, "Manufacturer ID", mid, 64u);
        dict_set_str_local(cc, "Manufacturing Date", mdt_str);
        dict_set_str_local(cc, "Product Revision Level", prv);
        if (has_scr) {
            dict_set_str_local(cc, "Specification Version", decode_sd_spec_version(scr));
        }
        dict_set_num_local(cc, "Serial Number", psn, 32u);
        kpi_IORegistryEntry_setPropObj(slot, "Card Characteristics", reinterpret_cast<OSObject *>(cc));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(cc));
    }
    kpi_IORegistryEntry_setPropBool(slot, "Card Present", true);
}
}  // namespace

static bool publish_block_device() noexcept;
static void unpublish_block_device(const char *reason) noexcept;

/* Background SD_CDET_N hot-plug monitor started after IOFindBSDRoot finishes.
 * Watches gio_aon pin 5 (active-low with pull-up) every 250 ms; debounces insertion and removal,
 * brings cards up at full UHS-I/ADMA2 speed, publishes a fresh IOBlockStorageDevice on insert,
 * and cleanly cuts power + terminates the service on physical removal. */
static void hotplug_monitor_thread(void *) {
    bool card_in = __atomic_load_n(&g_ctl.online, __ATOMIC_ACQUIRE) ||
                   __atomic_load_n(&g_ctl.ejected, __ATOMIC_ACQUIRE);
    bool failed_insert = false;
    klog("[pectin:sd] hot-plug monitor started (SD_CDET_N active-low, 250ms poll, initial=%s)\n",
         card_in ? "inserted" : "empty");

    for (;;) {
        kpi_IOSleep(250u);

        const bool raw_present = card_physically_present_fast();

        if (!card_in && !failed_insert && raw_present) {
            /* Mechanical push-push spring debounce: wait 150 ms for power/data pins to seat,
             * then require 5 agreeing samples spaced 5 ms apart. */
            kpi_IOSleep(150u);
            bool stable_in = true;
            for (uint32_t s = 0u; s < 5u; ++s) {
                if (!card_physically_present_fast()) {
                    stable_in = false;
                    break;
                }
                if (s + 1u < 5u) kpi_IOSleep(5u);
            }
            if (!stable_in) continue;

            klog("[pectin:sd] Hot-plug: SD card inserted -> initializing...\n");
            bool init_ok = false;
            for (uint32_t attempt = 0u; attempt < 2u; ++attempt) {
                if (!card_physically_present_fast()) break;
                kpi_IOLockLock(g_ctl.lock);
                g_ctl.is_root_card = false;
                __atomic_store_n(&g_ctl.ejected, false, __ATOMIC_RELEASE);
                init_ok = init_card_locked(true);
                if (init_ok) {
                    __atomic_store_n(&g_ctl.online, true, __ATOMIC_RELEASE);
                } else {
                    __atomic_store_n(&g_ctl.online, false, __ATOMIC_RELEASE);
                }
                kpi_IOLockUnlock(g_ctl.lock);
                if (init_ok) break;
                if (attempt == 0u && card_physically_present_fast()) {
                    klog("[pectin:sd] Hot-plug: retrying card init after 300 ms settle...\n");
                    kpi_IOSleep(300u);
                }
            }

            if (init_ok) {
                if (publish_block_device()) {
                    card_in = true;
                    failed_insert = false;
                } else {
                    unpublish_block_device("publish failed");
                    failed_insert = true;
                }
            } else {
                klog("[pectin:sd] Hot-plug: card init failed -> waiting for removal\n");
                failed_insert = true;
            }
            continue;
        }

        if ((card_in || failed_insert) && !raw_present) {
            /* Confirm removal across 3 samples spaced 10 ms apart to ignore mechanical bumps. */
            bool stable_out = true;
            for (uint32_t s = 0u; s < 3u; ++s) {
                if (!card_physically_absent_fast()) {
                    stable_out = false;
                    break;
                }
                if (s + 1u < 3u) kpi_IOSleep(10u);
            }
            if (!stable_out) continue;

            const bool had_card = card_in;
            card_in = false;
            failed_insert = false;
            if (had_card) {
                unpublish_block_device("card removed");
            } else {
                klog("[pectin:sd] Hot-plug: unreadable card removed -> slot ready\n");
            }
        }
    }
}

bool register_service() noexcept {
    if (g_ctl.hw_ready) return __atomic_load_n(&g_ctl.online, __ATOMIC_ACQUIRE);
    int enable = 1;
    if (kpi_PE_parse_boot_argn("pectin_sdhci", &enable, sizeof(enable)) && enable == 0) {
        klog("[pectin:sd] disabled (pectin_sdhci=0)\n");
        return false;
    }

    g_ctl.lock = kpi_IOLockAlloc();
    if (!g_ctl.lock || !setup_dma_buffers()) {
        klog("[pectin:sd] failed to allocate lock/DMA buffers\n");
        return false;
    }
    if (!g_ctl.mmio.map(kSdhciPhys, 0x1000u)) {
        klog("[pectin:sd] failed to map SDHCI MMIO @ 0x%llx\n",
             static_cast<unsigned long long>(kSdhciPhys));
        return false;
    }
    if (!g_ctl.gio_aon.map(kGioAonPhys, 0x1000u)) {
        klog("[pectin:sd] warning: failed to map gio_aon @ 0x%llx (1.8V UHS disabled)\n",
             static_cast<unsigned long long>(kGioAonPhys));
    }
    if (!g_ctl.pinctrl_aon.map(kPinctrlAonPhys, 0x20u)) {
        klog("[pectin:sd] warning: failed to map pinctrl_aon @ 0x%llx (CD pull-up not applied)\n",
             static_cast<unsigned long long>(kPinctrlAonPhys));
    }
    g_ctl.hw_ready = true;
    ensure_reader_nodes();

    kpi_IOLockLock(g_ctl.lock);
    const bool ok = init_card_locked(false);
    if (!ok) {
        power_off_slot_locked();
        kpi_IOLockUnlock(g_ctl.lock);
        return false;
    }
    __atomic_store_n(&g_ctl.online, true, __ATOMIC_RELEASE);

    int repair_arg = 0;
    const bool requested = kpi_PE_parse_boot_argn("pectin_gpt_repair", &repair_arg, sizeof repair_arg) &&
                           repair_arg == 1;
    card::Repair result;
    const auto disk = card::inspect(g_ctl.bounce, g_ctl.capacity, g_ctl.block_count, requested, result,
        [](uint64_t lba, unsigned count, bool read, uint8_t *data) {
            return transfer(lba, count, read, data);
        }, bootdev::entry_is_recorded_root);
    if (requested) klog("[pectin:sd] partition header repair %s\n",
                        result == card::Repair::Written ? "written" :
                        result == card::Repair::Failed ? "write failed" : "refused");
    kpi_IOLockUnlock(g_ctl.lock);

    /* Only the startup disk is published before IOFindBSDRoot (boot_device.hpp): the card holding
     * the partition recorded on the boot partition, or without a record an APFS card when the
     * firmware booted from the SD card. Any other card (including one with macOS on it while the
     * Pi booted from USB) is a data card published after root, so it never takes the startup
     * disk's BSD unit. */
    if (!bootdev::publish_sd_before_root(disk.hasApfs, disk.hasRoot)) {
        g_ctl.is_root_card = false;
        g_ctl.publish_deferred = true;
        klog("[pectin:sd] card is not the startup disk -> publishing it after the root device is "
             "resolved\n");
        return true;
    }
    g_ctl.is_root_card = true;
    // During restore the RAM disk is root. Firmware still identifies the
    // installation card. Never infer write permission from APFS alone.
    int rw = 0;
    if (bootdev::booted_from_sd() && !kpi_PE_parse_boot_argn("pectin_sdhci_rw", &rw, sizeof rw))
        g_ctl.read_only = false;
    klog("[pectin:sd] card holds the startup partition -> publishing now (root candidate)\n");
    return publish_block_device();
}

static bool publish_block_device() noexcept {
    if (!ensure_meta()) return false;
    if (__atomic_load_n(&g_ctl.active_svc, __ATOMIC_ACQUIRE) != nullptr) return true;

    void *obj = kpi_IOMallocData(kInstanceSize);
    if (!obj) {
        klog("[pectin:sd] failed to allocate IOBlockStorageDevice instance\n");
        return false;
    }
    mem_zero(obj, kInstanceSize);

    kpi_IOBlockStorageDevice_ctor(obj, g_meta.as_meta());
    install_vptr(obj, g_vptr);
    kpi_OSMetaClass_instanceConstructed(g_meta.as_meta());

    if (!kpi_IOBlockStorageDevice_init(obj, nullptr)) {
        klog("[pectin:sd] IOBlockStorageDevice::init failed\n");
        kpi_IOFreeData(obj, kInstanceSize);
        return false;
    }

    const uint32_t new_gen = ++g_ctl.next_gen;
    __atomic_store_n(instance_gen_ref(obj), new_gen, __ATOMIC_RELEASE);

    auto *svc = static_cast<IOService *>(obj);
    kpi_IORegistryEntry_setName(svc, "PectinPi5SDHCI", nullptr);
    kpi_IORegistryEntry_setPropStr(svc, "IOClass", "PectinPi5SDHCI");
    kpi_IORegistryEntry_setPropU64(svc, "IOMaximumByteCountRead", g_ctl.capacity.bytes, 64u);
    kpi_IORegistryEntry_setPropU64(svc, "IOMaximumByteCountWrite", g_ctl.capacity.bytes, 64u);
    kpi_IORegistryEntry_setPropU64(svc, "IOMaximumBlockCountRead", g_ctl.capacity.blocks(), 64u);
    kpi_IORegistryEntry_setPropU64(svc, "IOMaximumBlockCountWrite", g_ctl.capacity.blocks(), 64u);

    /* Card identity from its CID register: PNM (5-char product name), PRV (n.m), PSN (32-bit
     * serial). RESP[119:0] holds CID[127:8], so CID bit b sits at RESP bit b-8:
     * PNM = CID[103:64] = resp[2] (4 chars, MSB first) + resp[1][31:24]; PRV = resp[1][23:16];
     * PSN = CID[55:24] = resp[1][15:0]:resp[0][31:16]. No "Vendor Name": the SD card
     * manufacturer ID (MID) has no public name table. An SD card is flash -> "Solid State". */
    CardIdentity &identity = instance_identity(obj);
    char psn[11] = {};
    {
        const uint32_t w2 = g_ctl.cid[2], w1 = g_ctl.cid[1], w0 = g_ctl.cid[0];
        decode_cid_name_revision(w2, w1, identity.name, identity.revision);
        format_transport(identity.transport, g_ctl.mode_name, g_ctl.active_mhz, g_ctl.use_adma2);
        const uint32_t sn = ((w1 & 0xFFFFu) << 16) | (w0 >> 16);
        static constexpr char kHex[] = "0123456789ABCDEF";
        psn[0] = '0';
        psn[1] = 'x';
        for (uint32_t i = 0; i < 8u; ++i) psn[2u + i] = kHex[(sn >> (28u - 4u * i)) & 0xFu];
    }
    storage_props::publish(svc, {nullptr, identity.name, identity.revision, psn, "Solid State", "Secure Digital",
                                 g_ctl.is_root_card ? "Internal" : "External"});
    if (!g_ctl.is_root_card) {
        if (OSDictionary *icon = kpi_OSDictionary_withCapacity(2u)) {
            dict_set_str_local(icon, "CFBundleIdentifier", "com.apple.iokit.IOSCSIArchitectureModelFamily");
            dict_set_str_local(icon, "IOBundleResourceFile", "SD.icns");
            kpi_IORegistryEntry_setPropObj(svc, "IOMediaIcon", reinterpret_cast<OSObject *>(icon));
            kpi_OSObject_release(reinterpret_cast<const OSObject *>(icon));
        }
    }

    update_slot_card_properties(true);

    IOService *parent = g_ctl.sdxc_slot ? g_ctl.sdxc_slot : kpi_IOService_getResourceService();
    if (!parent || !kpi_IOService_attach(svc, parent)) {
        klog("[pectin:sd] attach to parent failed\n");
        update_slot_card_properties(false);
        kpi_IOFreeData(obj, kInstanceSize);
        return false;
    }

    kpi_IOLockLock(g_ctl.lock);
    __atomic_store_n(&g_ctl.active_svc, obj, __ATOMIC_RELEASE);
    __atomic_store_n(&g_ctl.active_gen, new_gen, __ATOMIC_RELEASE);
    kpi_IOLockUnlock(g_ctl.lock);

    kpi_IOService_start(svc, parent);
    kpi_IOService_registerService(svc, 0u);
    if (g_ctl.is_root_card) nvstore::on_startup_disk_attached();
    klog("[pectin:sd] Registered IOBlockStorageDevice gen=%u '%s' (%llu MiB, %s, ro=%d)\n",
         new_gen, identity.name,
         static_cast<unsigned long long>(g_ctl.capacity_bytes / (1024ULL * 1024ULL)),
         g_ctl.is_root_card ? "internal" : "external", g_ctl.read_only ? 1 : 0);
    return true;
}

static void unpublish_block_device(const char *reason) noexcept {
    void *old = nullptr;
    kpi_IOLockLock(g_ctl.lock);
    __atomic_store_n(&g_ctl.online, false, __ATOMIC_RELEASE);
    __atomic_store_n(&g_ctl.ejected, false, __ATOMIC_RELEASE);
    __atomic_store_n(&g_ctl.active_gen, 0u, __ATOMIC_RELEASE);
    old = __atomic_exchange_n(&g_ctl.active_svc, static_cast<void *>(nullptr), __ATOMIC_ACQ_REL);
    if (old) {
        __atomic_store_n(instance_gen_ref(old), 0u, __ATOMIC_RELEASE);
    }
    power_off_slot_locked();
    g_ctl.block_count = 0ULL;
    g_ctl.capacity_bytes = 0ULL;
    g_ctl.rca = 0u;
    g_ctl.has_scr = false;
    g_ctl.speed_class = 0u;
    for (uint32_t i = 0; i < 4u; ++i) g_ctl.cid[i] = 0u;
    for (uint32_t i = 0; i < 8u; ++i) g_ctl.scr[i] = 0u;
    kpi_IOLockUnlock(g_ctl.lock);

    update_slot_card_properties(false);
    if (old) {
        kpi_IOService_terminate(static_cast<IOService *>(old), 0u);
    }
    klog("[pectin:sd] Unmounted SD slot (%s) -> powered off\n", reason ? reason : "removed");
}

void root_device_resolved() noexcept {
    __atomic_store_n(&g_ctl.root_resolved, true, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&g_ctl.online, __ATOMIC_ACQUIRE) && g_ctl.publish_deferred) {
        g_ctl.publish_deferred = false;
        klog("[pectin:sd] root device resolved -> publishing boot-inserted SD card now\n");
        (void)publish_block_device();
    }

    int hp = 1;
    kpi_PE_parse_boot_argn("pectin_sdhci_hotplug", &hp, sizeof(hp));
    if (!hp || !g_ctl.hw_ready || g_ctl.is_root_card) return;
    if (!g_ctl.cd_enabled || !g_ctl.cd_pulled_up || !g_ctl.gio_aon.valid()) {
        klog("[pectin:sd] hot-plug monitor disabled (cd_en=%d pullup=%d gio=%d)\n",
             g_ctl.cd_enabled ? 1 : 0, g_ctl.cd_pulled_up ? 1 : 0, g_ctl.gio_aon.valid() ? 1 : 0);
        return;
    }
    if (!__atomic_exchange_n(&g_ctl.monitor_started, true, __ATOMIC_ACQ_REL)) {
        kpi_IOCreateThread(hotplug_monitor_thread, nullptr);
    }
}

bool is_online() noexcept { return __atomic_load_n(&g_ctl.online, __ATOMIC_ACQUIRE); }

using storage::RawDiskRef;

static bool live_card(uint32_t generation) noexcept {
    return generation && generation == __atomic_load_n(&g_ctl.active_gen, __ATOMIC_ACQUIRE) &&
           g_ctl.is_root_card && !g_ctl.read_only && is_online() &&
           !__atomic_load_n(&g_ctl.ejected, __ATOMIC_ACQUIRE) &&
           !(g_ctl.cd_enabled && card_physically_absent_fast());
}

bool raw_disk_for_provider(const IORegistryEntry *provider, RawDiskRef &ref) noexcept {
    if (!provider || !g_ctl.lock) return false;
    platform::ScopedIoLock guard(g_ctl.lock);
    const auto generation = __atomic_load_n(&g_ctl.active_gen, __ATOMIC_ACQUIRE);
    if (provider != __atomic_load_n(&g_ctl.active_svc, __ATOMIC_ACQUIRE) || !live_card(generation)) return false;
    ref = {0, generation, kBlockSize, g_ctl.block_count, 0, 0};
    return true;
}

static bool raw_io(const RawDiskRef &ref, uint64_t lba, uint32_t n,
                   void *output, const void *input) noexcept {
    if (!g_ctl.lock || !n || (!output && !input)) return false;
    platform::ScopedIoLock guard(g_ctl.lock);
    if (!live_card(ref.attach_gen) || lba >= g_ctl.block_count || n > g_ctl.block_count - lba) return false;
    // A full keystore slot can exceed the programmed-I/O buffer.
    return storage::issue(lba, n, kBlockSize, g_ctl.capacity.blocks(), [&](storage::Chunk chunk) {
        if (!live_card(ref.attach_gen)) return false;
        if (input) mem_copy(g_ctl.bounce, static_cast<const uint8_t *>(input) + chunk.offset, chunk.bytes);
        if (!transfer(chunk.lba, chunk.blocks, output != nullptr, g_ctl.bounce)) return false;
        if (output) mem_copy(static_cast<uint8_t *>(output) + chunk.offset, g_ctl.bounce, chunk.bytes);
        return true;
    }).complete;
}

bool raw_read(const RawDiskRef &ref, uint64_t lba, uint32_t n, void *data) noexcept {
    return raw_io(ref, lba, n, data, nullptr);
}

bool raw_write(const RawDiskRef &ref, uint64_t lba, uint32_t n, const void *data) noexcept {
    return raw_io(ref, lba, n, nullptr, data);
}

bool raw_sync_cache(const RawDiskRef &ref) noexcept {
    // No write cache is enabled. Both transfer paths wait for data inhibit to clear.
    if (!g_ctl.lock) return false;
    platform::ScopedIoLock guard(g_ctl.lock);
    return live_card(ref.attach_gen) && wait_inhibit(0x02u, 1000u);
}

}  // namespace pectin::sdhci

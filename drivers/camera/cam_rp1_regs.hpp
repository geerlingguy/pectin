#pragma once
/* Raspberry Pi 5 (RP1) MIPI CSI-2 Camera register definitions,
 * Synopsys DesignWare I2C polling master, Synopsys D-PHY hsfreqrange & test-bus
 * programming, multi-sensor auto-probe dispatch (IMX219, OV5647, IMX708 + DW9807,
 * IMX477, IMX296), and integer-only Bayer RGGB10 -> NV12 debayer engine.
 *
 * Pure freestanding C++20 header with ZERO kernelcache dependencies so identical
 * code compiles in both the ARM64 macOS 27.2.1 kext (-mgeneral-regs-only) and
 * the host ASan/UBSan verification test suite.
 *
 * All register offsets, pinmux funcsel indices, clock offsets, I2C addresses,
 * chip IDs, and D-PHY / CSI-2 bitfields verified against official raspberrypi/linux:
 *   - arch/arm64/boot/dts/broadcom/rp1.dtsi & bcm2712-rpi-5-b.dts
 *   - drivers/pinctrl/pinctrl-rp1.c
 *   - drivers/clk/clk-rp1.c
 *   - drivers/i2c/busses/i2c-designware-core.h
 *   - drivers/media/platform/raspberrypi/rp1-cfe/{dphy.c,csi2.c,cfe.c}
 *   - drivers/media/i2c/{imx219.c,ov5647.c,imx708.c,imx477.c,imx296.c}
 */

#include <stddef.h>
#include "../i2c/designware.hpp"
#include <stdint.h>

namespace pectin::cam {

/* =========================================================================
 * 1. RP1 Southbridge Peripheral Offsets (relative to RP1 BAR1 @ 0x1f00000000)
 * ========================================================================= */
inline constexpr uint32_t kNumCamPorts = 2u;

/* RP1 Clocks (rp1.dtsi: clocks_main @ 0x40018000 -> BAR1 + 0x18000) */
inline constexpr uint64_t kRp1ClocksOffset      = 0x018000ULL;
inline constexpr uint32_t kClkMipi0CfgCtrl      = 0x000c4u;
inline constexpr uint32_t kClkMipi0CfgDivInt    = 0x000c8u;
inline constexpr uint32_t kClkMipi0CfgSel       = 0x000d0u;
inline constexpr uint32_t kClkMipi1CfgCtrl      = 0x000d4u;
inline constexpr uint32_t kClkMipi1CfgDivInt    = 0x000d8u;
inline constexpr uint32_t kClkMipi1CfgSel       = 0x000e0u;
inline constexpr uint32_t kClkCtrlEnable        = 1u << 11;
inline constexpr uint32_t kClkCtrlAuxSrcShift   = 5u;
inline constexpr uint32_t kClkCtrlAuxSrcMask    = 0x1Fu << kClkCtrlAuxSrcShift;
inline constexpr uint32_t kRp1ClkSysHz          = 200000000u; /* rp1.dtsi clk_sys = 200 MHz */

/* RP1 Bank 2 GPIO / SYS_RIO / PADS (GPIO 34..53, verified from pinctrl-rp1.c & fan_rp1.cpp) */
inline constexpr uint64_t kRp1IoBank2Offset     = 0x0d8000ULL;
inline constexpr uint64_t kRp1SysRio2Offset     = 0x0e8000ULL;
inline constexpr uint64_t kRp1PadsBank2Offset   = 0x0f8000ULL;
inline constexpr uint32_t kRp1Bank2FirstGpio    = 34u;
inline constexpr uint32_t kRp1Bank2GpioCount    = 20u; /* GPIO 34..53 */

inline constexpr uint32_t kGpioCtrlFuncselMask  = 0x1Fu;
inline constexpr uint32_t kFuncselI2cBank2      = 3u; /* PIN(38..41): a3 = i2c6 / i2c4 */
inline constexpr uint32_t kFuncselSysRio        = 5u; /* a5 = SYS_RIO (GPIO) */

inline constexpr uint32_t kRioOut               = 0x00u;
inline constexpr uint32_t kRioOe                = 0x04u;
inline constexpr uint32_t kRioSetAlias          = 0x2000u;
inline constexpr uint32_t kRioClrAlias          = 0x3000u;

/* RP1 Pads Bank 2 register bits (rp1-peripherals / pinctrl-rp1.c) */
inline constexpr uint32_t kPadOutDisable        = 1u << 7;
inline constexpr uint32_t kPadInputEnable       = 1u << 6;
inline constexpr uint32_t kPadDriveMask         = 3u << 4;
inline constexpr uint32_t kPadDrive4mA          = 1u << 4;
inline constexpr uint32_t kPadPullUpEnable      = 1u << 3;
inline constexpr uint32_t kPadPullDownEnable    = 1u << 2;
inline constexpr uint32_t kPadSchmittEnable     = 1u << 1;

inline constexpr uint32_t bank2_gpio_ctrl_off(uint32_t gpio) noexcept {
    return (gpio - kRp1Bank2FirstGpio) * 8u + 4u;
}
inline constexpr uint32_t bank2_pad_off(uint32_t gpio) noexcept {
    return 0x04u + (gpio - kRp1Bank2FirstGpio) * 4u;
}
inline constexpr uint32_t bank2_rio_bit(uint32_t gpio) noexcept {
    return 1u << (gpio - kRp1Bank2FirstGpio);
}

/* Dual-port Pi 5 CAM0 & CAM1 hardware configuration (rp1.dtsi + bcm2712-rpi-5-b.dts) */
struct CamPortConfig {
    uint32_t port_index;
    const char *name;
    uint32_t power_gpio;       /* cam0_reg=GPIO34, cam1_reg=GPIO46 (enable-active-high) */
    uint32_t i2c_sda_gpio;     /* CAM0=GPIO38 (i2c6), CAM1=GPIO40 (i2c4) */
    uint32_t i2c_scl_gpio;     /* CAM0=GPIO39 (i2c6), CAM1=GPIO41 (i2c4) */
    uint32_t i2c_funcsel;      /* 3 (a3) */
    uint64_t i2c_offset;       /* rp1_i2c6=0x088000, rp1_i2c4=0x080000 */
    uint64_t csi2_offset;      /* rp1_csi0=0x110000, rp1_csi1=0x128000 */
    uint64_t dphy_offset;      /* rp1_csi0=0x114000, rp1_csi1=0x12c000 */
    uint64_t mipicfg_offset;   /* rp1_csi0=0x120000, rp1_csi1=0x138000 */
    uint64_t pisp_fe_offset;   /* rp1_csi0=0x124000, rp1_csi1=0x13c000 */
    uint32_t clk_ctrl_off;     /* CLK_MIPI0_CFG_CTRL / CLK_MIPI1_CFG_CTRL */
    uint32_t clk_div_int_off;  /* CLK_MIPI0_CFG_DIV_INT / CLK_MIPI1_CFG_DIV_INT */
    uint32_t clk_sel_off;      /* CLK_MIPI0_CFG_SEL / CLK_MIPI1_CFG_SEL */
    uint32_t rp1_irq;          /* 47 (CSI0), 48 (CSI1) */
};

inline constexpr CamPortConfig kCamPorts[kNumCamPorts] = {
    {
        0u, "CAM0",
        34u, 38u, 39u, kFuncselI2cBank2,
        0x088000ULL, /* rp1_i2c6 (i2c_csi_dsi0) */
        0x110000ULL, /* rp1_csi0 CSI2 DMA */
        0x114000ULL, /* rp1_csi0 DW D-PHY / CSI Host */
        0x120000ULL, /* rp1_csi0 MIPICFG */
        0x124000ULL, /* rp1_csi0 PiSP FE */
        kClkMipi0CfgCtrl, kClkMipi0CfgDivInt, kClkMipi0CfgSel,
        47u,
    },
    {
        1u, "CAM1",
        46u, 40u, 41u, kFuncselI2cBank2,
        0x080000ULL, /* rp1_i2c4 (i2c_csi_dsi1) */
        0x128000ULL, /* rp1_csi1 CSI2 DMA */
        0x12c000ULL, /* rp1_csi1 DW D-PHY / CSI Host */
        0x138000ULL, /* rp1_csi1 MIPICFG */
        0x13c000ULL, /* rp1_csi1 PiSP FE */
        kClkMipi1CfgCtrl, kClkMipi1CfgDivInt, kClkMipi1CfgSel,
        48u,
    },
};

/* =========================================================================
 * 2. Synopsys DesignWare I2C Master (drivers/i2c/busses/i2c-designware-core.h)
 * ========================================================================= */
using namespace pectin::i2c;

enum class I2cStatus : uint32_t {
    Ok = 0,
    BusNotReady = 1,
    InvalidArg = 2,
    TxAbort = 3,
    Timeout = 4,
};

/* Pure freestanding DesignWare I2C polling master templated on a register bus:
 *   Bus must provide: uint32_t rd32(uint32_t off) const; void wr32(uint32_t off, uint32_t val);
 *   DelayUs must be callable as delay_us(uint32_t us).
 */
template <typename Bus, typename DelayUs>
class DwI2cMaster {
  public:
    DwI2cMaster(Bus &bus, DelayUs delay_us, uint32_t ic_clk_hz = kRp1ClkSysHz) noexcept
        : bus_(bus), delay_us_(delay_us), ic_clk_hz_(ic_clk_hz) {}

    bool init(bool fast_mode = false) noexcept {
        if (!disable()) return false;
        const auto ss = compute_dw_i2c_timing(ic_clk_hz_, false);
        const auto fs = compute_dw_i2c_timing(ic_clk_hz_, true);
        const uint32_t con = kDwConMaster | kDwConSlaveDisable | kDwConRestartEn |
                             (fast_mode ? kDwConSpeedFast : kDwConSpeedStd);
        bus_.wr32(kDwIcIntrMask, 0u);
        bus_.wr32(kDwIcCon, con);
        bus_.wr32(kDwIcSsSclHcnt, ss.hcnt);
        bus_.wr32(kDwIcSsSclLcnt, ss.lcnt);
        bus_.wr32(kDwIcFsSclHcnt, fs.hcnt);
        bus_.wr32(kDwIcFsSclLcnt, fs.lcnt);
        bus_.wr32(kDwIcFsSpklen, fs.spklen);
        bus_.wr32(kDwIcSdaHold, fs.sda_hold);
        (void)bus_.rd32(kDwIcClrIntr);
        last_abrt_source_ = 0u;
        cur_addr_ = 0xFFu;
        fast_mode_ = fast_mode;
        return true;
    }

    uint32_t last_abort_source() const noexcept { return last_abrt_source_; }

    /* Raw combined write-then-read transaction (repeated START if both wr_len & rd_len > 0). */
    I2cStatus xfer(uint8_t addr7, const uint8_t *wr, size_t wr_len,
                   uint8_t *rd, size_t rd_len) noexcept {
        if (addr7 > 0x7Fu || (wr_len == 0u && rd_len == 0u)) return I2cStatus::InvalidArg;
        if ((wr_len > 0u && !wr) || (rd_len > 0u && !rd)) return I2cStatus::InvalidArg;

        if (!select_target(addr7)) return I2cStatus::BusNotReady;
        (void)bus_.rd32(kDwIcClrIntr);
        last_abrt_source_ = 0u;

        /* Write phase */
        for (size_t i = 0; i < wr_len; ++i) {
            if (!wait_tx_not_full()) {
                const I2cStatus st = check_abort_or_timeout();
                recover();
                return st;
            }
            uint32_t cmd = static_cast<uint32_t>(wr[i]);
            if (rd_len == 0u && i + 1u == wr_len) cmd |= kDwCmdStop;
            bus_.wr32(kDwIcDataCmd, cmd);
        }

        /* Read phase */
        size_t rx_issued = 0u;
        size_t rx_done = 0u;
        uint32_t spin = 0u;
        while (rx_done < rd_len) {
            if (bus_.rd32(kDwIcRawIntrStat) & kDwIntrTxAbrt) {
                last_abrt_source_ = bus_.rd32(kDwIcTxAbrtSource);
                (void)bus_.rd32(kDwIcClrTxAbrt);
                recover();
                return I2cStatus::TxAbort;
            }
            if (rx_issued < rd_len && (bus_.rd32(kDwIcStatus) & kDwStatusTfnf)) {
                uint32_t cmd = kDwCmdRead;
                if (rx_issued == 0u && wr_len > 0u) cmd |= kDwCmdRestart;
                if (rx_issued + 1u == rd_len) cmd |= kDwCmdStop;
                bus_.wr32(kDwIcDataCmd, cmd);
                ++rx_issued;
            }
            if (bus_.rd32(kDwIcStatus) & kDwStatusRfne) {
                rd[rx_done++] = static_cast<uint8_t>(bus_.rd32(kDwIcDataCmd) & 0xFFu);
                spin = 0u;
            } else {
                delay_us_(10u);
                if (++spin > 2500u) { /* 25 ms bounded timeout */
                    const I2cStatus st = check_abort_or_timeout();
                    recover();
                    return st;
                }
            }
        }

        /* Wait for TX FIFO drain + master idle */
        if (!wait_idle()) {
            const I2cStatus st = check_abort_or_timeout();
            recover();
            return st;
        }
        if (bus_.rd32(kDwIcRawIntrStat) & kDwIntrTxAbrt) {
            last_abrt_source_ = bus_.rd32(kDwIcTxAbrtSource);
            (void)bus_.rd32(kDwIcClrTxAbrt);
            return I2cStatus::TxAbort;
        }
        return I2cStatus::Ok;
    }

    /* 16-bit big-endian register address -> 8-bit value write/read (IMX219/477/708/296/OV5647) */
    I2cStatus write_reg16_u8(uint8_t addr7, uint16_t reg, uint8_t val) noexcept {
        const uint8_t buf[3] = {
            static_cast<uint8_t>((reg >> 8) & 0xFFu),
            static_cast<uint8_t>(reg & 0xFFu),
            val,
        };
        return xfer(addr7, buf, 3u, nullptr, 0u);
    }

    I2cStatus write_reg16_u16be(uint8_t addr7, uint16_t reg, uint16_t val) noexcept {
        const uint8_t buf[4] = {
            static_cast<uint8_t>((reg >> 8) & 0xFFu),
            static_cast<uint8_t>(reg & 0xFFu),
            static_cast<uint8_t>((val >> 8) & 0xFFu),
            static_cast<uint8_t>(val & 0xFFu),
        };
        return xfer(addr7, buf, 4u, nullptr, 0u);
    }

    I2cStatus read_reg16_u8(uint8_t addr7, uint16_t reg, uint8_t &out) noexcept {
        const uint8_t wbuf[2] = {
            static_cast<uint8_t>((reg >> 8) & 0xFFu),
            static_cast<uint8_t>(reg & 0xFFu),
        };
        return xfer(addr7, wbuf, 2u, &out, 1u);
    }

    I2cStatus read_reg16_u16be(uint8_t addr7, uint16_t reg, uint16_t &out) noexcept {
        const uint8_t wbuf[2] = {
            static_cast<uint8_t>((reg >> 8) & 0xFFu),
            static_cast<uint8_t>(reg & 0xFFu),
        };
        uint8_t rbuf[2] = {0u, 0u};
        const I2cStatus st = xfer(addr7, wbuf, 2u, rbuf, 2u);
        if (st == I2cStatus::Ok) {
            out = static_cast<uint16_t>((static_cast<uint16_t>(rbuf[0]) << 8) | rbuf[1]);
        }
        return st;
    }

    I2cStatus read_reg16_u16le(uint8_t addr7, uint16_t reg, uint16_t &out) noexcept {
        const uint8_t wbuf[2] = {
            static_cast<uint8_t>((reg >> 8) & 0xFFu),
            static_cast<uint8_t>(reg & 0xFFu),
        };
        uint8_t rbuf[2] = {0u, 0u};
        const I2cStatus st = xfer(addr7, wbuf, 2u, rbuf, 2u);
        if (st == I2cStatus::Ok) {
            out = static_cast<uint16_t>((static_cast<uint16_t>(rbuf[1]) << 8) | rbuf[0]);
        }
        return st;
    }

    /* 8-bit register address -> 8-bit value write/read (DW9807 VCM, EEPROMs, etc.) */
    I2cStatus write_reg8_u8(uint8_t addr7, uint8_t reg, uint8_t val) noexcept {
        const uint8_t buf[2] = {reg, val};
        return xfer(addr7, buf, 2u, nullptr, 0u);
    }

    I2cStatus read_reg8_u8(uint8_t addr7, uint8_t reg, uint8_t &out) noexcept {
        return xfer(addr7, &reg, 1u, &out, 1u);
    }

  private:
    bool disable() noexcept {
        bus_.wr32(kDwIcEnable, 0u);
        for (uint32_t i = 0; i < 100u; ++i) {
            if ((bus_.rd32(kDwIcEnableStatus) & 1u) == 0u) return true;
            delay_us_(25u);
        }
        return false;
    }

    bool enable() noexcept {
        bus_.wr32(kDwIcEnable, 1u);
        for (uint32_t i = 0; i < 100u; ++i) {
            if ((bus_.rd32(kDwIcEnableStatus) & 1u) != 0u) return true;
            delay_us_(25u);
        }
        return false;
    }

    bool select_target(uint8_t addr7) noexcept {
        if (cur_addr_ == addr7 && (bus_.rd32(kDwIcEnableStatus) & 1u) != 0u) return true;
        if (!disable()) return false;
        bus_.wr32(kDwIcTar, static_cast<uint32_t>(addr7) & 0x7Fu);
        if (!enable()) return false;
        cur_addr_ = addr7;
        return true;
    }

    bool wait_tx_not_full() noexcept {
        for (uint32_t i = 0; i < 2000u; ++i) {
            if (bus_.rd32(kDwIcRawIntrStat) & kDwIntrTxAbrt) return false;
            if (bus_.rd32(kDwIcStatus) & kDwStatusTfnf) return true;
            delay_us_(10u);
        }
        return false;
    }

    bool wait_idle() noexcept {
        for (uint32_t i = 0; i < 3000u; ++i) {
            if (bus_.rd32(kDwIcRawIntrStat) & kDwIntrTxAbrt) return false;
            const uint32_t st = bus_.rd32(kDwIcStatus);
            if ((st & kDwStatusTfe) != 0u && (st & (kDwStatusActivity | kDwStatusMstAct)) == 0u) {
                return true;
            }
            delay_us_(10u);
        }
        return false;
    }

    I2cStatus check_abort_or_timeout() noexcept {
        if (bus_.rd32(kDwIcRawIntrStat) & kDwIntrTxAbrt) {
            last_abrt_source_ = bus_.rd32(kDwIcTxAbrtSource);
            (void)bus_.rd32(kDwIcClrTxAbrt);
            return I2cStatus::TxAbort;
        }
        return I2cStatus::Timeout;
    }

    void recover() noexcept {
        const uint32_t saved_abrt = last_abrt_source_;
        (void)disable();
        (void)bus_.rd32(kDwIcClrIntr);
        cur_addr_ = 0xFFu;
        (void)init(fast_mode_);
        last_abrt_source_ = saved_abrt;
    }

    Bus &bus_;
    DelayUs delay_us_;
    uint32_t ic_clk_hz_;
    uint32_t last_abrt_source_ = 0u;
    uint8_t cur_addr_ = 0xFFu;
    bool fast_mode_ = false;
};

/* =========================================================================
 * 3. RP1 Synopsys DesignWare MIPI D-PHY (rp1-cfe/dphy.c)
 * ========================================================================= */
inline constexpr uint32_t kDphyVersion          = 0x000u;
inline constexpr uint32_t kDphyNLanes           = 0x004u;
inline constexpr uint32_t kDphyResetN           = 0x008u;
inline constexpr uint32_t kDphyPhyShutdownZ     = 0x040u;
inline constexpr uint32_t kDphyDphyRstZ         = 0x044u;
inline constexpr uint32_t kDphyPhyRx            = 0x048u;
inline constexpr uint32_t kDphyPhyStopState     = 0x04cu;
inline constexpr uint32_t kDphyPhyTstCtrl0      = 0x050u;
inline constexpr uint32_t kDphyPhyTstCtrl1      = 0x054u;

inline constexpr uint32_t kDphyTstCtrl0Clr      = 1u << 0;
inline constexpr uint32_t kDphyTstCtrl0Clk      = 1u << 1;
inline constexpr uint32_t kDphyTstCtrl1TestEn   = 1u << 16;

/* D-PHY internal test-bus register addresses */
inline constexpr uint8_t kDphyTestRegHsRxLane0  = 0x44u; /* hsfreqrange << 1 */

struct DphyHsFreqEntry {
    uint16_t max_mbps;
    uint8_t code;
};

/* Synopsys DesignWare MIPI D-PHY 1.5 Gbps hsfreqrange lookup table (80..1500 Mbps).
 * Verified against Synopsys D-PHY Databook Table 5-7 & Linux Synopsys D-PHY / rp1-cfe drivers.
 * Covers all 5 official Pi camera sensors:
 *   OV5647  (280 MHz DDR =  560 Mbps -> 0x37)
 *   IMX708  (450 MHz DDR =  900 Mbps -> 0x29)
 *   IMX477  (450 MHz DDR =  900 Mbps -> 0x29)
 *   IMX219  (456 MHz DDR =  912 Mbps -> 0x29)
 *   IMX296  (594 MHz DDR = 1188 Mbps -> 0x3b)
 */
inline constexpr DphyHsFreqEntry kDphyHsFreqTable[] = {
    {  89u, 0x00u }, {  99u, 0x10u }, { 109u, 0x20u }, { 119u, 0x30u },
    { 129u, 0x01u }, { 139u, 0x11u }, { 149u, 0x21u }, { 159u, 0x31u },
    { 169u, 0x02u }, { 179u, 0x12u }, { 189u, 0x22u }, { 204u, 0x32u },
    { 219u, 0x03u }, { 234u, 0x13u }, { 249u, 0x23u }, { 274u, 0x33u },
    { 299u, 0x04u }, { 324u, 0x14u }, { 349u, 0x25u }, { 399u, 0x35u },
    { 449u, 0x05u }, { 499u, 0x16u }, { 549u, 0x26u }, { 599u, 0x37u },
    { 649u, 0x07u }, { 699u, 0x17u }, { 749u, 0x27u }, { 799u, 0x39u },
    { 849u, 0x09u }, { 899u, 0x19u }, { 949u, 0x29u }, { 999u, 0x3au },
    {1049u, 0x0au }, {1099u, 0x1au }, {1149u, 0x2au }, {1199u, 0x3bu },
    {1249u, 0x0bu }, {1299u, 0x1bu }, {1349u, 0x2bu }, {1399u, 0x3cu },
    {1449u, 0x0cu }, {1499u, 0x1cu }, {1500u, 0x2cu },
};

/* Look up Synopsys D-PHY hsfreqrange code from per-lane Mbps (2 * link_freq_mhz).
 * Returns false if lane_mbps is outside [80, 1500] Mbps. */
inline constexpr bool dphy_lookup_hsfreqrange(uint32_t lane_mbps, uint8_t &out_code) noexcept {
    if (lane_mbps < 80u || lane_mbps > 1500u) return false;
    for (const auto &e : kDphyHsFreqTable) {
        if (lane_mbps <= e.max_mbps) {
            out_code = e.code;
            return true;
        }
    }
    return false;
}

/* Indirect D-PHY test-bus write transaction (verified against rp1-cfe/dphy.c). */
template <typename Bus, typename DelayUs>
inline uint8_t dphy_test_transaction(Bus &dphy, DelayUs delay_us, uint8_t reg, uint8_t data) noexcept {
    /* 1. Drive TESTCLK high, TESTEN low, present address byte */
    dphy.wr32(kDphyPhyTstCtrl0, kDphyTstCtrl0Clk);
    dphy.wr32(kDphyPhyTstCtrl1, static_cast<uint32_t>(reg));
    /* 2. Assert TESTEN = 1, latch address on falling edge of TESTCLK */
    dphy.wr32(kDphyPhyTstCtrl1, kDphyTstCtrl1TestEn | static_cast<uint32_t>(reg));
    delay_us(1u);
    dphy.wr32(kDphyPhyTstCtrl0, 0u);
    delay_us(1u);
    /* 3. Deassert TESTEN = 0, present data byte, latch on rising edge of TESTCLK */
    dphy.wr32(kDphyPhyTstCtrl1, static_cast<uint32_t>(data));
    delay_us(1u);
    dphy.wr32(kDphyPhyTstCtrl0, kDphyTstCtrl0Clk);
    delay_us(1u);
    const uint8_t readback = static_cast<uint8_t>((dphy.rd32(kDphyPhyTstCtrl1) >> 8) & 0xFFu);
    dphy.wr32(kDphyPhyTstCtrl0, 0u);
    return readback;
}

/* Start the receiver from reset, with the sensor still in standby. */
template <typename Bus, typename DelayUs>
inline bool dphy_start_rx(Bus &dphy, DelayUs delay_us, uint32_t active_lanes,
                          uint32_t link_freq_mhz, uint8_t &out_code) noexcept {
    if (active_lanes == 0u || active_lanes > 4u) return false;
    if (link_freq_mhz > 750u || !dphy_lookup_hsfreqrange(link_freq_mhz * 2u, out_code))
        return false;

    /* Keep the receiver isolated while changing lane count and clock range.
     * Each control edge needs its own settling interval before the next edge. */
    auto settle = [&](uint32_t reg, uint32_t value, uint32_t us) {
        dphy.wr32(reg, value);
        delay_us(us);
    };
    dphy.wr32(kDphyResetN, 0);
    dphy.wr32(kDphyPhyShutdownZ, 0);
    dphy.wr32(kDphyDphyRstZ, 0);
    settle(kDphyPhyTstCtrl0, kDphyTstCtrl0Clr, 5);
    settle(kDphyPhyTstCtrl0, 0, 5);
    dphy.wr32(kDphyNLanes, active_lanes - 1);
    dphy_test_transaction(dphy, delay_us, kDphyTestRegHsRxLane0,
                          static_cast<uint8_t>(out_code << 1));

    settle(kDphyPhyShutdownZ, 1, 15);
    settle(kDphyDphyRstZ, 1, 15);
    settle(kDphyResetN, 0xffffffffu, 20);
    return true;
}

template <typename Bus>
inline void dphy_stop_rx(Bus &dphy) noexcept {
    dphy.wr32(kDphyResetN, 0u);
    dphy.wr32(kDphyDphyRstZ, 0u);
    dphy.wr32(kDphyPhyShutdownZ, 0u);
}

/* =========================================================================
 * 4. RP1 MIPICFG & CSI-2 DMA Receiver (rp1-cfe/cfe.c & rp1-cfe/csi2.c)
 * ========================================================================= */
/* MIPICFG registers */
inline constexpr uint32_t kMipiCfgCfg           = 0x004u;
inline constexpr uint32_t kMipiCfgIntr          = 0x028u;
inline constexpr uint32_t kMipiCfgInte          = 0x02cu;
inline constexpr uint32_t kMipiCfgIntf          = 0x030u;
inline constexpr uint32_t kMipiCfgInts          = 0x034u;
inline constexpr uint32_t kMipiCfgSelCsi        = 1u << 0;
inline constexpr uint32_t kMipiCfgIntCsiDma     = 1u << 0;
inline constexpr uint32_t kMipiCfgIntCsiHost    = 1u << 2;

/* CSI-2 global registers (verified against drivers/media/platform/raspberrypi/rp1-cfe/csi2.c) */
inline constexpr uint32_t kCsi2Status           = 0x000u;
inline constexpr uint32_t kCsi2Qos              = 0x004u;
inline constexpr uint32_t kCsi2DiscardsOverflow = 0x008u;
inline constexpr uint32_t kCsi2DiscardsInactive = 0x00cu;
inline constexpr uint32_t kCsi2DiscardsUnmatch  = 0x010u; /* [31:24]=last unmatched VC/DT, [23:0]=count */
inline constexpr uint32_t kCsi2DiscardsLenLim   = 0x014u;
inline constexpr uint32_t kCsi2LlevPanic0       = 0x018u;
inline constexpr uint32_t kCsi2LlevPanic1       = 0x01cu;
inline constexpr uint32_t kCsi2IrqMask          = 0x020u;
inline constexpr uint32_t kCsi2Ctrl             = 0x024u;
inline constexpr uint32_t kCsi2CtrlEopIsEol     = 1u << 0;

/* CSI2_IRQ_MASK error interrupt enable bits (rp1-cfe/csi2.c) */
inline constexpr uint32_t kCsi2IrqMaskOverflow        = 1u << 0;
inline constexpr uint32_t kCsi2IrqMaskDiscardOverflow = 1u << 1;
inline constexpr uint32_t kCsi2IrqMaskDiscardLenLim   = 1u << 2;
inline constexpr uint32_t kCsi2IrqMaskDiscardUnmatch  = 1u << 3;
inline constexpr uint32_t kCsi2IrqMaskDiscardInactive = 1u << 4;
inline constexpr uint32_t kCsi2IrqMaskAll             = 0x1Fu;

/* CSI2_STATUS per-channel & global IRQ bits (ch = 0..3) */
inline constexpr uint32_t csi2_status_irq_fs(uint32_t ch) noexcept     { return 1u << (0u + ch); }
inline constexpr uint32_t csi2_status_irq_fe(uint32_t ch) noexcept     { return 1u << (4u + ch); }
inline constexpr uint32_t csi2_status_irq_fe_ack(uint32_t ch) noexcept { return 1u << (8u + ch); }
inline constexpr uint32_t csi2_status_irq_le(uint32_t ch) noexcept     { return 1u << (12u + ch); }
inline constexpr uint32_t csi2_status_irq_le_ack(uint32_t ch) noexcept { return 1u << (16u + ch); }
inline constexpr uint32_t kCsi2StatusIrqOverflow        = 1u << 20;
inline constexpr uint32_t kCsi2StatusIrqDiscardOverflow = 1u << 21;
inline constexpr uint32_t kCsi2StatusIrqDiscardLenLim   = 1u << 22;
inline constexpr uint32_t kCsi2StatusIrqDiscardUnmatch  = 1u << 23;
inline constexpr uint32_t kCsi2StatusIrqDiscardInactive = 1u << 24;
inline constexpr uint32_t csi2_status_irq_ch_mask(uint32_t ch) noexcept {
    return csi2_status_irq_fs(ch) | csi2_status_irq_fe(ch) | csi2_status_irq_fe_ack(ch) |
           csi2_status_irq_le(ch) | csi2_status_irq_le_ack(ch);
}

/* CSI-2 per-channel registers (ch = 0..3, stride 0x40) */
inline constexpr uint32_t csi2_ch_ctrl(uint32_t ch) noexcept       { return ch * 0x40u + 0x28u; }
inline constexpr uint32_t csi2_ch_addr0(uint32_t ch) noexcept      { return ch * 0x40u + 0x2cu; }
inline constexpr uint32_t csi2_ch_stride(uint32_t ch) noexcept     { return ch * 0x40u + 0x30u; }
inline constexpr uint32_t csi2_ch_length(uint32_t ch) noexcept     { return ch * 0x40u + 0x34u; }
inline constexpr uint32_t csi2_ch_debug(uint32_t ch) noexcept      { return ch * 0x40u + 0x38u; }
inline constexpr uint32_t csi2_ch_addr1(uint32_t ch) noexcept      { return ch * 0x40u + 0x3cu; }
inline constexpr uint32_t csi2_ch_frame_size(uint32_t ch) noexcept { return ch * 0x40u + 0x40u; }
inline constexpr uint32_t csi2_ch_comp_ctrl(uint32_t ch) noexcept  { return ch * 0x40u + 0x44u; }

/* MIPI CSI-2 Data Types */
inline constexpr uint8_t kMipiDtRaw8  = 0x2Au;
inline constexpr uint8_t kMipiDtRaw10 = 0x2Bu;
inline constexpr uint8_t kMipiDtRaw12 = 0x2Cu;

/* Only VC0, packed lines and explicit re-arming are used by the capture ring.
 * The CSI-2 packet type occupies bits 12:7. Request the start, end and
 * end-acknowledge events for each DMA buffer. */
inline constexpr uint32_t csi2_capture_word(uint8_t packet_type) noexcept {
    constexpr uint32_t frame_events = 7u << 13;
    constexpr uint32_t packed_dma = (1u << 29) | 1u;
    return packed_dma | frame_events | ((packet_type & 63u) << 7);
}

/* Program 16-byte aligned 64-bit RP1 DMA address (ADDR1 upper first, ADDR0 lower latches!). */
template <typename Bus>
inline void csi2_program_dma_buffer(Bus &csi2, uint32_t ch, uint64_t rp1_dma_addr,
                                    uint32_t stride_bytes, uint32_t size_bytes) noexcept {
    csi2.wr32(csi2_ch_stride(ch), stride_bytes >> 4);
    csi2.wr32(csi2_ch_length(ch), size_bytes >> 4);
    csi2.wr32(csi2_ch_addr1(ch), static_cast<uint32_t>(rp1_dma_addr >> 36));
    csi2.wr32(csi2_ch_addr0(ch), static_cast<uint32_t>((rp1_dma_addr >> 4) & 0xFFFFFFFFu));
}

/* A stopped receiver must have no DMA destination pending. FORCE disables
 * capture. The channel shutdown sequence commits two zero low addresses.
 * Keep the two MMIO transactions distinct. */
template <typename Bus>
inline void csi2_stop_channel(Bus &csi2, uint32_t ch) noexcept {
    constexpr uint32_t force_idle = 1u << 3;
    csi2.wr32(csi2_ch_ctrl(ch), force_idle);
    for (unsigned latch = 0; latch < 2; ++latch)
        csi2.wr32(csi2_ch_addr0(ch), 0);
}

/* Start a CSI-2 channel and latch its configuration by arming the initial DMA buffer
 * AFTER writing CSI2_CH_CTRL (required by RP1 CSI2AXI shadow-register latching!). */
template <typename Bus>
inline uint32_t csi2_start_channel_and_arm(Bus &csi2, uint32_t ch, uint8_t dt,
                                           uint32_t width, uint32_t height, uint64_t rp1_dma_addr,
                                           uint32_t stride_bytes, uint32_t size_bytes) noexcept {
    csi2.wr32(csi2_ch_comp_ctrl(ch), 0u);
    csi2.wr32(csi2_ch_frame_size(ch), (height << 16) | (width & 0xFFFFu));
    const uint32_t ctrl = csi2_capture_word(dt);
    csi2.wr32(csi2_ch_ctrl(ch), ctrl);
    csi2_program_dma_buffer(csi2, ch, rp1_dma_addr, stride_bytes, size_bytes);
    return ctrl;
}

/* =========================================================================
 * 5. Multi-Sensor Auto-Probe Table (All 5 Official Raspberry Pi Cameras)
 * ========================================================================= */
enum class SensorId : uint32_t {
    None   = 0,
    Imx219 = 1, /* Pi Camera Module v2 / v2.1 (8 MP) */
    Ov5647 = 2, /* Pi Camera Module v1 / v1.3 (5 MP) */
    Imx708 = 3, /* Pi Camera Module 3 (12 MP + DW9807 AF VCM) */
    Imx477 = 4, /* Pi High Quality Camera (12.3 MP) */
    Imx296 = 5, /* Pi Global Shutter Camera (1.6 MP) */
};

enum class SensorReadOrder : uint8_t {
    BigEndian16 = 0,
    LittleEndian16 = 1,
};

struct CamModeSpec {
    const char *name;
    uint16_t width;
    uint16_t height;
    uint16_t fps;
    uint16_t crop_left;      /* sensor array offset from active area */
    uint16_t crop_top;
    uint16_t crop_width;
    uint16_t crop_height;
    uint8_t bin_h;           /* IMX219: 0=none, 1=2x2, 3=2x2 analog */
    uint8_t bin_v;
    uint16_t line_length_pck;
    uint16_t vts_default;
    uint8_t mipi_dt;         /* 0x2b = RAW10, 0x2c = RAW12 */
    uint8_t bpp;             /* 10 or 12 */
};

/* Compute 64-byte cache-safe line stride for packed CSI-2 RAW10/RAW12. */
inline constexpr uint32_t compute_csi_packed_stride(uint32_t width, uint8_t bpp) noexcept {
    const uint32_t raw_bytes = (bpp == 10u) ? ((width * 5u + 3u) / 4u)
                             : (bpp == 12u) ? ((width * 3u + 1u) / 2u)
                                            : width;
    return (raw_bytes + 63u) & ~63u;
}

struct SensorProbeEntry {
    SensorId id;
    const char *name;
    const char *model_label;
    uint8_t i2c_addr;
    uint16_t chip_id_reg;
    SensorReadOrder id_order;
    uint16_t id_mask;
    uint16_t id_shift;
    uint16_t expected_id;
    uint8_t vcm_i2c_addr;    /* 0x0c for DW9807 on IMX708, 0 otherwise */
    uint8_t mipi_lanes;
    uint32_t link_freq_mhz;
    uint8_t default_dt;
    bool full_mode_init_ready;
};

inline constexpr SensorProbeEntry kSensorProbeTable[] = {
    {
        SensorId::Imx219, "imx219", "Raspberry Pi Camera Module v2 (IMX219)",
        0x10u, 0x0000u, SensorReadOrder::BigEndian16, 0xFFFFu, 0u, 0x0219u,
        0x00u, 2u, 456u, kMipiDtRaw10, true,
    },
    {
        SensorId::Ov5647, "ov5647", "Raspberry Pi Camera Module v1 (OV5647)",
        0x36u, 0x300Au, SensorReadOrder::BigEndian16, 0xFFFFu, 0u, 0x5647u,
        0x00u, 2u, 280u, kMipiDtRaw10, false, /* probe + stream/ctrl verified; mode PLL table staged */
    },
    {
        SensorId::Imx708, "imx708", "Raspberry Pi Camera Module 3 (IMX708)",
        0x1Au, 0x0016u, SensorReadOrder::BigEndian16, 0xFFFFu, 0u, 0x0708u,
        0x0Cu /* DW9807 VCM */, 2u, 450u, kMipiDtRaw10, false, /* probe + VCM verified */
    },
    {
        SensorId::Imx477, "imx477", "Raspberry Pi HQ Camera (IMX477)",
        0x1Au, 0x0016u, SensorReadOrder::BigEndian16, 0xFFFFu, 0u, 0x0477u,
        0x00u, 2u, 450u, kMipiDtRaw12, false, /* probe verified */
    },
    {
        SensorId::Imx296, "imx296", "Raspberry Pi Global Shutter Camera (IMX296)",
        0x1Au, 0x3148u, SensorReadOrder::LittleEndian16, 0x01FFu, 6u, 296u,
        0x00u, 1u, 594u, kMipiDtRaw10, false, /* probe verified (BIT(15) = mono flag) */
    },
};

/* =========================================================================
 * 6. Sony IMX219 Register Map, Mode Tables & Exposure/Gain Math (imx219.c)
 * ========================================================================= */
inline constexpr uint8_t  kImx219I2cAddr         = 0x10u;
inline constexpr uint16_t kImx219RegChipId       = 0x0000u;
inline constexpr uint16_t kImx219RegModeSelect   = 0x0100u; /* 0=standby, 1=stream */
inline constexpr uint16_t kImx219RegCsiLaneMode  = 0x0114u; /* 0x01=2-lane, 0x03=4-lane */
inline constexpr uint16_t kImx219RegExckFreq     = 0x012au; /* 16-bit: (MHz << 8) */
inline constexpr uint16_t kImx219RegAnalogGain   = 0x0157u; /* 8-bit: 0..232 */
inline constexpr uint16_t kImx219RegDigitalGain  = 0x0158u; /* 16-bit: 0x0100 = 1.0x */
inline constexpr uint16_t kImx219RegExposure     = 0x015au; /* 16-bit coarse integration lines */
inline constexpr uint16_t kImx219RegFrmLengthA   = 0x0160u; /* 16-bit VTS */
inline constexpr uint16_t kImx219RegLineLengthA  = 0x0162u; /* 16-bit HTS (3448) */
inline constexpr uint16_t kImx219RegXAddStaA     = 0x0164u;
inline constexpr uint16_t kImx219RegXAddEndA     = 0x0166u;
inline constexpr uint16_t kImx219RegYAddStaA     = 0x0168u;
inline constexpr uint16_t kImx219RegYAddEndA     = 0x016au;
inline constexpr uint16_t kImx219RegXOutputSize  = 0x016cu;
inline constexpr uint16_t kImx219RegYOutputSize  = 0x016eu;
inline constexpr uint16_t kImx219RegOrientation  = 0x0172u; /* bit0=HFLIP, bit1=VFLIP */
inline constexpr uint16_t kImx219RegBinningH     = 0x0174u;
inline constexpr uint16_t kImx219RegBinningV     = 0x0175u;
inline constexpr uint16_t kImx219RegCsiDataFmtA  = 0x018cu; /* 0x0a0a = RAW10, 0x0808 = RAW8 */
inline constexpr uint16_t kImx219RegVtpxckDiv    = 0x0301u;
inline constexpr uint16_t kImx219RegVtsyckDiv    = 0x0303u;
inline constexpr uint16_t kImx219RegPrepllVtDiv  = 0x0304u;
inline constexpr uint16_t kImx219RegPrepllOpDiv  = 0x0305u;
inline constexpr uint16_t kImx219RegPllVtMpy     = 0x0306u; /* 16-bit */
inline constexpr uint16_t kImx219RegOppxckDiv    = 0x0309u;
inline constexpr uint16_t kImx219RegOpsyckDiv    = 0x030bu;
inline constexpr uint16_t kImx219RegPllOpMpy     = 0x030cu; /* 16-bit */
inline constexpr uint16_t kImx219RegTpMode       = 0x0600u; /* 16-bit: 0=off, 2=color bars */
inline constexpr uint16_t kImx219RegTpWidth      = 0x0624u;
inline constexpr uint16_t kImx219RegTpHeight     = 0x0626u;

inline constexpr uint16_t kImx219LineLength      = 3448u; /* Verified from imx219.c */
inline constexpr uint32_t kImx219PixelRateHz     = 182400000u; /* 24 MHz / 3 * 57 / 5 * 2 = 182.4 MHz */
inline constexpr uint16_t kImx219ExposureMin     = 4u;
inline constexpr uint16_t kImx219ExposureMargin  = 4u;
inline constexpr uint8_t  kImx219AnalogGainMax   = 232u; /* 256/(256-232) = 10.67x */

/* Sony IMX219PQH5-C, register access sequence on p. 41. Keep the two
 * command pairs around the access mask as separate I2C transactions. */
template <class Sensor>
inline I2cStatus imx219_unlock(Sensor &sensor) noexcept {
    auto command = [&](uint8_t key) {
        I2cStatus st = sensor.write_reg16_u8(kImx219I2cAddr, 0x30eb, 5);
        if (st != I2cStatus::Ok) return st;
        return sensor.write_reg16_u8(kImx219I2cAddr, 0x30eb, key);
    };
    I2cStatus st = command(12);
    if (st != I2cStatus::Ok) return st;
    for (uint16_t reg = 0x300a; reg <= 0x300b; ++reg) {
        st = sensor.write_reg16_u8(kImx219I2cAddr, reg, 0xff);
        if (st != I2cStatus::Ok) return st;
    }
    return command(9);
}

/* Modified from Zephyr's imx219_vendor_regs. Only the vendor tuning values
 * are retained, separated from the documented access sequence and clocks.
 * Copyright (c) 2022-2023 Circuit Valley
 * Copyright (c) 2024-2025 tinyVision.ai Inc.
 * Apache-2.0, see third_party/licenses/zephyr.txt. */
template <class Sensor>
inline I2cStatus imx219_tune(Sensor &sensor) noexcept {
    struct Setting { uint16_t address; uint8_t value; };
    constexpr Setting vendor[] = {
        {0x455e, 0x00}, {0x471e, 0x4b}, {0x4767, 0x0f},
        {0x4750, 0x14}, {0x4540, 0x00}, {0x47b4, 0x14},
        {0x4713, 0x30}, {0x478b, 0x10}, {0x478f, 0x10},
        {0x4793, 0x10}, {0x4797, 0x0e}, {0x479b, 0x0e},
    };
    for (auto setting : vendor) {
        auto st = sensor.write_reg16_u8(kImx219I2cAddr, setting.address, setting.value);
        if (st != I2cStatus::Ok) return st;
    }
    return I2cStatus::Ok;
}

/* The Pi's 24 MHz input feeds both PLLs through a divide-by-three stage.
 * Program multi-byte parameters high byte first on the sensor's control bus. */
template <class Sensor>
inline I2cStatus imx219_standby(Sensor &sensor) noexcept {
    auto set = [&](uint16_t reg, uint8_t value) {
        return sensor.write_reg16_u8(kImx219I2cAddr, reg, value);
    };
    auto pair = [&](uint16_t reg, uint16_t value) {
        auto st = set(reg, static_cast<uint8_t>(value >> 8));
        if (st != I2cStatus::Ok) return st;
        return set(reg + 1, static_cast<uint8_t>(value));
    };
    constexpr unsigned input_mhz = 24, divider = 3, link_mhz = 456;
    constexpr unsigned reference = input_mhz / divider;
    constexpr unsigned pixels = 5;
    static_assert(link_mhz * 2000000u / pixels == kImx219PixelRateHz);
    auto st = set(kImx219RegModeSelect, 0);
    if (st == I2cStatus::Ok) st = imx219_unlock(sensor);
    if (st == I2cStatus::Ok) st = imx219_tune(sensor);
    if (st == I2cStatus::Ok) st = pair(kImx219RegExckFreq, input_mhz << 8);
    if (st == I2cStatus::Ok) st = set(kImx219RegVtpxckDiv, pixels);
    if (st == I2cStatus::Ok) st = set(kImx219RegVtsyckDiv, 1);
    if (st == I2cStatus::Ok) st = set(kImx219RegPrepllVtDiv, divider);
    if (st == I2cStatus::Ok) st = set(kImx219RegPrepllOpDiv, divider);
    if (st == I2cStatus::Ok) st = pair(kImx219RegPllVtMpy, link_mhz / reference);
    if (st == I2cStatus::Ok) st = set(kImx219RegOpsyckDiv, 1);
    if (st == I2cStatus::Ok) st = pair(kImx219RegPllOpMpy, 2 * link_mhz / reference);
    if (st == I2cStatus::Ok) st = set(kImx219RegCsiLaneMode, 1);
    if (st == I2cStatus::Ok) st = pair(kImx219RegDigitalGain, 1u << 8);
    if (st == I2cStatus::Ok) st = set(kImx219RegOrientation, 0);
    return st;
}

/* IMX219 modes:
 *   Mode 0: 1640x1232 @ 30 fps (2x2 binned full 3280x2464 sensor FoV; VTS = 1763 -> 30.00 fps)
 *   Mode 1: 1280x720  @ 30 fps (2x2 binned centered 2560x1440 window; VTS = 1763 -> 30.00 fps)
 * Note: 182,400,000 / (3448 * 1763) = 30.0057 fps!
 */
inline constexpr CamModeSpec kImx219Modes[2] = {
    {
        "1640x1232@30 (2x2 full-FoV)",
        1640u, 1232u, 30u,
        0u, 0u, 3280u, 2464u,
        1u, 1u, kImx219LineLength, 1763u,
        kMipiDtRaw10, 10u,
    },
    {
        "1280x720@30 (2x2 16:9)",
        1280u, 720u, 30u,
        360u, 512u, 2560u, 1440u,
        1u, 1u, kImx219LineLength, 1763u,
        kMipiDtRaw10, 10u,
    },
};

/* IMX219 analog gain conversion (datasheet: gain = 256 / (256 - reg), reg in [0, 232]).
 * Input gain_x256 is fixed-point 8.8 (256 = 1.0x, 512 = 2.0x, 2731 = 10.67x). */
inline constexpr uint8_t imx219_gain_x256_to_reg(uint32_t gain_x256) noexcept {
    if (gain_x256 <= 256u) return 0u;
    /* reg = 256 - round(65536 / gain_x256) */
    const uint32_t denom = (65536u + (gain_x256 / 2u)) / gain_x256;
    if (denom >= 256u) return 0u;
    const uint32_t reg = 256u - denom;
    return (reg > kImx219AnalogGainMax) ? kImx219AnalogGainMax : static_cast<uint8_t>(reg);
}

inline constexpr uint32_t imx219_reg_to_gain_x256(uint8_t reg) noexcept {
    const uint32_t clamped = (reg > kImx219AnalogGainMax) ? kImx219AnalogGainMax : reg;
    return (65536u + ((256u - clamped) / 2u)) / (256u - clamped);
}

/* Clamp IMX219 coarse exposure lines to hardware-safe [4, vts - 4]. */
inline constexpr uint16_t imx219_clamp_exposure(uint32_t lines, uint16_t vts) noexcept {
    const uint16_t max_exp = (vts > (kImx219ExposureMin + kImx219ExposureMargin))
                                 ? static_cast<uint16_t>(vts - kImx219ExposureMargin)
                                 : kImx219ExposureMin;
    if (lines < kImx219ExposureMin) return kImx219ExposureMin;
    if (lines > max_exp) return max_exp;
    return static_cast<uint16_t>(lines);
}

/* Program IMX219 common + 2-lane PLL + mode geometry + RAW10 format (stays in standby). */
template <typename Bus, typename DelayUs>
inline I2cStatus imx219_configure_mode(DwI2cMaster<Bus, DelayUs> &i2c, const CamModeSpec &mode,
                                       bool test_pattern_bars = false) noexcept {
    I2cStatus st = imx219_standby(i2c);
    if (st != I2cStatus::Ok) return st;
    const uint16_t x_end = static_cast<uint16_t>(mode.crop_left + mode.crop_width - 1u);
    const uint16_t y_end = static_cast<uint16_t>(mode.crop_top + mode.crop_height - 1u);
    const uint16_t fmt = static_cast<uint16_t>((static_cast<uint16_t>(mode.bpp) << 8) | mode.bpp);
    const uint16_t default_exp = imx219_clamp_exposure(mode.vts_default / 2u, mode.vts_default);

    st = i2c.write_reg16_u16be(kImx219I2cAddr, kImx219RegFrmLengthA, mode.vts_default);
    if (st != I2cStatus::Ok) return st;
    st = i2c.write_reg16_u16be(kImx219I2cAddr, kImx219RegLineLengthA, mode.line_length_pck);
    if (st != I2cStatus::Ok) return st;
    st = i2c.write_reg16_u16be(kImx219I2cAddr, kImx219RegXAddStaA, mode.crop_left);
    if (st != I2cStatus::Ok) return st;
    st = i2c.write_reg16_u16be(kImx219I2cAddr, kImx219RegXAddEndA, x_end);
    if (st != I2cStatus::Ok) return st;
    st = i2c.write_reg16_u16be(kImx219I2cAddr, kImx219RegYAddStaA, mode.crop_top);
    if (st != I2cStatus::Ok) return st;
    st = i2c.write_reg16_u16be(kImx219I2cAddr, kImx219RegYAddEndA, y_end);
    if (st != I2cStatus::Ok) return st;
    st = i2c.write_reg16_u16be(kImx219I2cAddr, kImx219RegXOutputSize, mode.width);
    if (st != I2cStatus::Ok) return st;
    st = i2c.write_reg16_u16be(kImx219I2cAddr, kImx219RegYOutputSize, mode.height);
    if (st != I2cStatus::Ok) return st;
    st = i2c.write_reg16_u8(kImx219I2cAddr, kImx219RegBinningH, mode.bin_h);
    if (st != I2cStatus::Ok) return st;
    st = i2c.write_reg16_u8(kImx219I2cAddr, kImx219RegBinningV, mode.bin_v);
    if (st != I2cStatus::Ok) return st;
    st = i2c.write_reg16_u16be(kImx219I2cAddr, kImx219RegCsiDataFmtA, fmt);
    if (st != I2cStatus::Ok) return st;
    st = i2c.write_reg16_u8(kImx219I2cAddr, kImx219RegOppxckDiv, mode.bpp);
    if (st != I2cStatus::Ok) return st;
    st = i2c.write_reg16_u16be(kImx219I2cAddr, kImx219RegTpWidth, mode.width);
    if (st != I2cStatus::Ok) return st;
    st = i2c.write_reg16_u16be(kImx219I2cAddr, kImx219RegTpHeight, mode.height);
    if (st != I2cStatus::Ok) return st;
    st = i2c.write_reg16_u16be(kImx219I2cAddr, kImx219RegTpMode, test_pattern_bars ? 2u : 0u);
    if (st != I2cStatus::Ok) return st;
    st = i2c.write_reg16_u16be(kImx219I2cAddr, kImx219RegExposure, default_exp);
    if (st != I2cStatus::Ok) return st;
    st = i2c.write_reg16_u8(kImx219I2cAddr, kImx219RegAnalogGain, 0u);
    return st;
}

/* Auto-probe result for a camera port */
struct SensorProbeResult {
    SensorId id = SensorId::None;
    const SensorProbeEntry *entry = nullptr;
    uint16_t raw_id_reg = 0u;
    bool mono = false;         /* IMX296LL monochrome bit */
    bool vcm_present = false;  /* DW9807 VCM detected at 0x0c (IMX708) */
};

/* Probe all 5 official Raspberry Pi sensors cleanly in order. */
template <typename Bus, typename DelayUs>
inline bool probe_known_sensors(DwI2cMaster<Bus, DelayUs> &i2c, SensorProbeResult &out) noexcept {
    out = {};
    for (const auto &s : kSensorProbeTable) {
        uint16_t raw = 0u;
        const I2cStatus st = (s.id_order == SensorReadOrder::LittleEndian16)
                                 ? i2c.read_reg16_u16le(s.i2c_addr, s.chip_id_reg, raw)
                                 : i2c.read_reg16_u16be(s.i2c_addr, s.chip_id_reg, raw);
        if (st != I2cStatus::Ok) continue;
        const uint16_t extracted = static_cast<uint16_t>((raw >> s.id_shift) & s.id_mask);
        if (extracted != s.expected_id) continue;

        out.id = s.id;
        out.entry = &s;
        out.raw_id_reg = raw;
        if (s.id == SensorId::Imx296) {
            out.mono = (raw & 0x8000u) != 0u;
        }
        if (s.vcm_i2c_addr != 0u) {
            uint8_t vcm_ctrl = 0u;
            /* DW9807 control register 0x02 probe */
            out.vcm_present = (i2c.read_reg8_u8(s.vcm_i2c_addr, 0x02u, vcm_ctrl) == I2cStatus::Ok);
        }
        return true;
    }
    return false;
}

/* =========================================================================
 * 7. Fast Integer-Only Bayer RGGB10 -> NV12 (4:2:0)
 *    Safe inside ARM64 kernel (-mgeneral-regs-only, zero FP/NEON registers).
 * ========================================================================= */
inline constexpr uint8_t clamp_u8(int32_t v) noexcept {
    return (v < 0) ? 0u : ((v > 255) ? 255u : static_cast<uint8_t>(v));
}

/* BT.601 studio-range RGB8 -> Y, U, V (integer fixed-point, exact +/-1 LSB). */
inline constexpr void rgb8_to_bt601(uint8_t r, uint8_t g, uint8_t b,
                                    uint8_t &y, uint8_t &u, uint8_t &v) noexcept {
    const int32_t ri = r, gi = g, bi = b;
    y = clamp_u8((( 66 * ri + 129 * gi +  25 * bi + 128) >> 8) + 16);
    u = clamp_u8(((-38 * ri -  74 * gi + 112 * bi + 128) >> 8) + 128);
    v = clamp_u8(((112 * ri -  94 * gi -  18 * bi + 128) >> 8) + 128);
}

/* Unpack a single MIPI CSI-2 RAW10 packed row (5 bytes -> 4 pixels) into 8-bit top bits.
 * For 10-bit CSI-2 packed format, bytes 0..3 hold the MSBs [9:2] of pixels 0..3 directly,
 * and byte 4 holds the 2 LSBs of each pixel — reading MSBs gives zero-cost 8-bit Bayer! */
inline uint8_t raw10_packed_pixel_msb8(const uint8_t *row, uint32_t x) noexcept {
    const uint32_t group = x >> 2;
    const uint32_t lane = x & 3u;
    return row[group * 5u + lane];
}

/* Full-resolution 2x2-quad RGGB10-packed -> NV12 (Y plane + interleaved UV 4:2:0 plane).
 * Output: src_w x src_h NV12 (Y plane: dst_y_stride * src_h, UV plane: dst_uv_stride * (src_h/2)). */
inline bool debayer_rggb10_packed_to_nv12(const uint8_t *src, uint32_t src_stride,
                                          uint32_t src_w, uint32_t src_h,
                                          uint8_t *dst_y, uint32_t dst_y_stride,
                                          uint8_t *dst_uv, uint32_t dst_uv_stride) noexcept {
    if (!src || !dst_y || !dst_uv || (src_w & 3u) != 0u || (src_h & 1u) != 0u ||
        src_w < 4u || src_h < 2u || dst_y_stride < src_w || dst_uv_stride < src_w) {
        return false;
    }
    for (uint32_t y = 0; y < src_h; y += 2u) {
        const uint8_t *r0 = src + y * src_stride;
        const uint8_t *r1 = src + (y + 1u) * src_stride;
        uint8_t *oy0 = dst_y + y * dst_y_stride;
        uint8_t *oy1 = dst_y + (y + 1u) * dst_y_stride;
        uint8_t *ouv = dst_uv + (y >> 1) * dst_uv_stride;

        for (uint32_t x = 0; x < src_w; x += 4u) {
            const uint32_t grp = (x >> 2) * 5u;
            /* Two adjacent 2x2 RGGB quads per 5-byte group */
            for (uint32_t q = 0; q < 2u; ++q) {
                const uint32_t px = x + q * 2u;
                const uint8_t r  = r0[grp + q * 2u + 0u];
                const uint8_t gr = r0[grp + q * 2u + 1u];
                const uint8_t gb = r1[grp + q * 2u + 0u];
                const uint8_t b  = r1[grp + q * 2u + 1u];
                const uint8_t g_avg = static_cast<uint8_t>((static_cast<uint32_t>(gr) + gb) >> 1);

                uint8_t y00, u0, v0, y01, u1, v1, y10, u2, v2, y11, u3, v3;
                rgb8_to_bt601(r, g_avg, b, y00, u0, v0);
                rgb8_to_bt601(r, gr,    b, y01, u1, v1);
                rgb8_to_bt601(r, gb,    b, y10, u2, v2);
                rgb8_to_bt601(r, g_avg, b, y11, u3, v3);

                oy0[px + 0u] = y00;
                oy0[px + 1u] = y01;
                oy1[px + 0u] = y10;
                oy1[px + 1u] = y11;
                ouv[px + 0u] = static_cast<uint8_t>((static_cast<uint32_t>(u0) + u1 + u2 + u3) >> 2);
                ouv[px + 1u] = static_cast<uint8_t>((static_cast<uint32_t>(v0) + v1 + v2 + v3) >> 2);
            }
        }
    }
    return true;
}

}  // namespace pectin::cam

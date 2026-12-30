/* Host ASan/UBSan unit test suite for RP1 CSI-2 Camera driver (cam_rp1_regs.hpp).
 *
 * Verifies:
 *   (a) Synopsys DesignWare I2C register framing, RESTART/STOP, NACK/TX_ABRT & recovery
 *   (b) Multi-sensor auto-probe dispatch (IMX219, OV5647, IMX708+DW9807, IMX477, IMX296)
 *       and IMX219 mode register sequences + exposure/gain math
 *   (c) RP1 Synopsys D-PHY hsfreqrange lookup across all 5 sensors, test-bus 0x44
 *       transaction, LP-11 sequencing, and CSI-2 64-bit RP1 DMA address latching
 *   (d) Integer-only Bayer RGGB10 packed -> YUY2 & NV12 debayer accuracy on synthetic patterns
 */

#include "../../drivers/camera/cam_rp1_regs.hpp"
#include "../../drivers/camera/cam_uvc_proto.hpp"

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <cstring>
#include <map>
#include <utility>
#include <vector>

namespace {

using namespace pectin::cam;
using namespace pectin::cam::uvc;

void noop_delay_us(uint32_t) noexcept {}

/* =========================================================================
 * Mock Synopsys DesignWare I2C Controller with attached virtual I2C slaves
 * ========================================================================= */
struct MockI2cSlave {
    bool reg8_mode = false;
    std::map<uint16_t, uint8_t> regs;
};

struct MockDwI2cBus {
    uint32_t con = 0u;
    uint32_t tar = 0u;
    uint32_t enable = 0u;
    uint32_t ss_hcnt = 0u, ss_lcnt = 0u;
    uint32_t fs_hcnt = 0u, fs_lcnt = 0u;
    uint32_t sda_hold = 0u, spklen = 0u;
    uint32_t raw_intr = 0u;
    uint32_t tx_abrt_src = 0u;

    std::map<uint8_t, MockI2cSlave> slaves;
    std::vector<uint8_t> cur_tx;
    std::vector<uint8_t> rx_fifo;
    size_t rx_head = 0u;
    uint16_t read_cursor = 0u;
    bool have_addr = false;
    uint32_t restart_seen = 0u;
    uint32_t stop_seen = 0u;

    void flush_write() {
        auto it = slaves.find(static_cast<uint8_t>(tar & 0x7Fu));
        if (it == slaves.end()) {
            raw_intr |= kDwIntrTxAbrt;
            tx_abrt_src |= 1u; /* ABRT_7B_ADDR_NOACK */
            cur_tx.clear();
            return;
        }
        MockI2cSlave &sl = it->second;
        const size_t addr_len = sl.reg8_mode ? 1u : 2u;
        if (cur_tx.size() >= addr_len) {
            const uint16_t reg = sl.reg8_mode
                                     ? static_cast<uint16_t>(cur_tx[0])
                                     : static_cast<uint16_t>((static_cast<uint16_t>(cur_tx[0]) << 8) | cur_tx[1]);
            read_cursor = reg;
            have_addr = true;
            for (size_t i = addr_len; i < cur_tx.size(); ++i) {
                sl.regs[static_cast<uint16_t>(reg + (i - addr_len))] = cur_tx[i];
            }
        }
        cur_tx.clear();
    }

    uint32_t rd32(uint32_t off) noexcept {
        switch (off) {
            case kDwIcCon:          return con;
            case kDwIcTar:          return tar;
            case kDwIcEnable:       return enable;
            case kDwIcEnableStatus: return enable & 1u;
            case kDwIcRawIntrStat:  return raw_intr;
            case kDwIcTxAbrtSource: return tx_abrt_src;
            case kDwIcClrIntr:
                raw_intr = 0u;
                tx_abrt_src = 0u;
                return 0u;
            case kDwIcClrTxAbrt:
                raw_intr &= ~kDwIntrTxAbrt;
                tx_abrt_src = 0u;
                return 0u;
            case kDwIcStatus: {
                uint32_t st = kDwStatusTfnf | kDwStatusTfe;
                if (rx_head < rx_fifo.size()) st |= kDwStatusRfne;
                return st;
            }
            case kDwIcDataCmd: {
                assert(rx_head < rx_fifo.size());
                const uint8_t b = rx_fifo[rx_head++];
                if (rx_head == rx_fifo.size()) {
                    rx_fifo.clear();
                    rx_head = 0u;
                }
                return b;
            }
            default: return 0u;
        }
    }

    void wr32(uint32_t off, uint32_t val) noexcept {
        switch (off) {
            case kDwIcCon:       con = val; break;
            case kDwIcTar:       tar = val; break;
            case kDwIcEnable:    enable = val & 1u; break;
            case kDwIcSsSclHcnt: ss_hcnt = val; break;
            case kDwIcSsSclLcnt: ss_lcnt = val; break;
            case kDwIcFsSclHcnt: fs_hcnt = val; break;
            case kDwIcFsSclLcnt: fs_lcnt = val; break;
            case kDwIcSdaHold:   sda_hold = val; break;
            case kDwIcFsSpklen:  spklen = val; break;
            case kDwIcDataCmd: {
                if (val & kDwCmdRestart) ++restart_seen;
                if (val & kDwCmdRead) {
                    if (!cur_tx.empty()) flush_write();
                    auto it = slaves.find(static_cast<uint8_t>(tar & 0x7Fu));
                    if (it == slaves.end()) {
                        raw_intr |= kDwIntrTxAbrt;
                        tx_abrt_src |= 1u;
                    } else {
                        const uint8_t b = it->second.regs.count(read_cursor)
                                              ? it->second.regs[read_cursor]
                                              : 0u;
                        ++read_cursor;
                        rx_fifo.push_back(b);
                    }
                } else {
                    cur_tx.push_back(static_cast<uint8_t>(val & 0xFFu));
                }
                if (val & kDwCmdStop) {
                    ++stop_seen;
                    if (!cur_tx.empty()) flush_write();
                    have_addr = false;
                }
                break;
            }
            default: break;
        }
    }
};

/* =========================================================================
 * Mock D-PHY & CSI-2 Register File
 * ========================================================================= */
struct MockDphyBus {
    std::vector<std::pair<uint32_t, uint32_t>> log;
    uint32_t tst_ctrl0 = 0u;
    uint32_t tst_ctrl1 = 0u;
    uint8_t latched_addr = 0u;
    std::map<uint8_t, uint8_t> test_regs;

    uint32_t rd32(uint32_t off) const noexcept {
        if (off == kDphyPhyTstCtrl0) return tst_ctrl0;
        if (off == kDphyPhyTstCtrl1) {
            auto it = test_regs.find(latched_addr);
            const uint8_t rd = (it != test_regs.end()) ? it->second : 0u;
            return (tst_ctrl1 & ~0xFF00u) | (static_cast<uint32_t>(rd) << 8);
        }
        return 0u;
    }

    void wr32(uint32_t off, uint32_t val) noexcept {
        log.push_back({off, val});
        if (off == kDphyPhyTstCtrl1) {
            tst_ctrl1 = val;
        } else if (off == kDphyPhyTstCtrl0) {
            const bool prev_clk = (tst_ctrl0 & kDphyTstCtrl0Clk) != 0u;
            const bool new_clk  = (val & kDphyTstCtrl0Clk) != 0u;
            const bool testen   = (tst_ctrl1 & kDphyTstCtrl1TestEn) != 0u;
            /* Falling edge with TESTEN=1 latches address; rising edge with TESTEN=0 writes data */
            if (prev_clk && !new_clk && testen) {
                latched_addr = static_cast<uint8_t>(tst_ctrl1 & 0xFFu);
            } else if (!prev_clk && new_clk && !testen) {
                test_regs[latched_addr] = static_cast<uint8_t>(tst_ctrl1 & 0xFFu);
            }
            tst_ctrl0 = val;
        }
    }
};

struct MockCsi2Bus {
    std::vector<std::pair<uint32_t, uint32_t>> writes;
    uint32_t rd32(uint32_t) const noexcept { return 0u; }
    void wr32(uint32_t off, uint32_t val) noexcept { writes.push_back({off, val}); }
};

/* =========================================================================
 * Test (a): DW-I2C register framing, NACK/TX_ABRT, recovery, timing
 * ========================================================================= */
void test_dw_i2c_framing() {
    /* 1. Timing calculation sanity for 200 MHz clk_sys */
    const auto ss = compute_dw_i2c_timing(kRp1ClkSysHz, false);
    const auto fs = compute_dw_i2c_timing(kRp1ClkSysHz, true);
    assert(ss.hcnt > 800u && ss.hcnt < 900u);
    assert(ss.lcnt > 1100u && ss.lcnt < 1200u);
    assert(fs.hcnt > 150u && fs.hcnt < 210u);
    assert(fs.lcnt > 300u && fs.lcnt < 350u);
    assert(fs.spklen == 10u);

    MockDwI2cBus bus{};
    bus.slaves[0x10u] = MockI2cSlave{false, {}};
    bus.slaves[0x0Cu] = MockI2cSlave{true, {{0x02u, 0xA5u}}};

    DwI2cMaster<MockDwI2cBus, void (*)(uint32_t) noexcept> i2c(bus, noop_delay_us, kRp1ClkSysHz);
    assert(i2c.init(false));
    assert(bus.ss_hcnt == ss.hcnt && bus.ss_lcnt == ss.lcnt);

    /* 2. 16-bit reg address -> 8-bit & 16-bit BE write/read */
    assert(i2c.write_reg16_u8(0x10u, 0x0100u, 0x01u) == I2cStatus::Ok);
    uint8_t v8 = 0u;
    assert(i2c.read_reg16_u8(0x10u, 0x0100u, v8) == I2cStatus::Ok);
    assert(v8 == 0x01u);
    assert(bus.restart_seen >= 1u);
    assert(bus.stop_seen >= 2u);

    assert(i2c.write_reg16_u16be(0x10u, 0x0160u, 0x06E3u) == I2cStatus::Ok);
    assert(bus.slaves[0x10u].regs[0x0160u] == 0x06u);
    assert(bus.slaves[0x10u].regs[0x0161u] == 0xE3u);
    uint16_t v16 = 0u;
    assert(i2c.read_reg16_u16be(0x10u, 0x0160u, v16) == I2cStatus::Ok);
    assert(v16 == 0x06E3u);

    /* 3. 16-bit LE read (IMX296) */
    bus.slaves[0x10u].regs[0x3148u] = 0x00u;
    bus.slaves[0x10u].regs[0x3149u] = 0x4Au;
    uint16_t le16 = 0u;
    assert(i2c.read_reg16_u16le(0x10u, 0x3148u, le16) == I2cStatus::Ok);
    assert(le16 == 0x4A00u);

    /* 4. 8-bit reg address (DW9807 VCM) */
    uint8_t vcm = 0u;
    assert(i2c.read_reg8_u8(0x0Cu, 0x02u, vcm) == I2cStatus::Ok);
    assert(vcm == 0xA5u);
    assert(i2c.write_reg8_u8(0x0Cu, 0x03u, 0x3Fu) == I2cStatus::Ok);
    assert(bus.slaves[0x0Cu].regs[0x03u] == 0x3Fu);

    /* 5. NACK / TX_ABRT on missing device + clean recovery for subsequent valid xfer */
    uint16_t missing = 0u;
    assert(i2c.read_reg16_u16be(0x36u, 0x300Au, missing) == I2cStatus::TxAbort);
    assert((i2c.last_abort_source() & 1u) != 0u);
    assert(i2c.read_reg16_u16be(0x10u, 0x0160u, v16) == I2cStatus::Ok);
    assert(v16 == 0x06E3u);

    /* 6. Invalid argument guards */
    assert(i2c.xfer(0x80u, &v8, 1u, nullptr, 0u) == I2cStatus::InvalidArg);
    assert(i2c.xfer(0x10u, nullptr, 0u, nullptr, 0u) == I2cStatus::InvalidArg);
    printf("[PASS] test_dw_i2c_framing\n");
}

/* =========================================================================
 * Test (b): Multi-sensor auto-probe dispatch & IMX219 exposure/gain/mode math
 * ========================================================================= */
void test_sensor_probe_and_imx219() {
    /* An interrupted unlock or PLL change must never continue programming. */
    struct Sensor {
        unsigned writes = 0, fail = 0;
        I2cStatus write_reg16_u8(uint8_t addr, uint16_t, uint8_t) {
            assert(addr == kImx219I2cAddr);
            return ++writes == fail ? I2cStatus::TxAbort : I2cStatus::Ok;
        }
    };
    Sensor success;
    assert(imx219_standby(success) == I2cStatus::Ok);
    for (unsigned i = 1; i <= success.writes; ++i) {
        Sensor interrupted{0, i};
        assert(imx219_standby(interrupted) == I2cStatus::TxAbort);
        assert(interrupted.writes == i);
    }

    /* 1. Empty bus -> probe returns false cleanly */
    {
        MockDwI2cBus bus{};
        DwI2cMaster<MockDwI2cBus, void (*)(uint32_t) noexcept> i2c(bus, noop_delay_us);
        assert(i2c.init(false));
        SensorProbeResult res{};
        assert(!probe_known_sensors(i2c, res));
        assert(res.id == SensorId::None);
    }

    /* 2. IMX219 probe + full mode init (1640x1232 & 1280x720) */
    {
        MockDwI2cBus bus{};
        bus.slaves[0x10u] = MockI2cSlave{false, {{0x0000u, 0x02u}, {0x0001u, 0x19u}}};
        DwI2cMaster<MockDwI2cBus, void (*)(uint32_t) noexcept> i2c(bus, noop_delay_us);
        assert(i2c.init(false));
        SensorProbeResult res{};
        assert(probe_known_sensors(i2c, res));
        assert(res.id == SensorId::Imx219);
        assert(res.raw_id_reg == 0x0219u);
        assert(res.entry->full_mode_init_ready);

        /* Configure mode 0: 1640x1232@30 */
        assert(imx219_configure_mode(i2c, kImx219Modes[0], false) == I2cStatus::Ok);
        auto &r = bus.slaves[0x10u].regs;
        assert(r[kImx219RegModeSelect] == 0x00u); /* stays in standby */
        assert(r[kImx219RegCsiLaneMode] == 0x01u); /* 2-lane */
        assert(r[0x018Cu] == 0x0Au && r[0x018Du] == 0x0Au); /* RAW10 */
        assert(r[kImx219RegOppxckDiv] == 10u);
        auto word = [&](uint16_t reg) { return r[reg] * 256u + r[reg + 1]; };
        assert(word(kImx219RegExckFreq) == 24u * 256);
        assert(word(kImx219RegPllVtMpy) == 57);
        assert(word(kImx219RegPllOpMpy) == 114);
        assert(word(kImx219RegDigitalGain) == 256);
        assert(r[0x30eb] == 9 && r[0x479b] == 14);
        assert(((static_cast<uint16_t>(r[0x016Cu]) << 8) | r[0x016Du]) == 1640u);
        assert(((static_cast<uint16_t>(r[0x016Eu]) << 8) | r[0x016Fu]) == 1232u);
        assert(((static_cast<uint16_t>(r[0x0160u]) << 8) | r[0x0161u]) == 1763u);
        assert(((static_cast<uint16_t>(r[0x0162u]) << 8) | r[0x0163u]) == 3448u);
        assert(r[kImx219RegBinningH] == 1u && r[kImx219RegBinningV] == 1u);

        /* Configure mode 1: 1280x720@30 with test pattern bars */
        assert(imx219_configure_mode(i2c, kImx219Modes[1], true) == I2cStatus::Ok);
        assert(((static_cast<uint16_t>(r[0x016Cu]) << 8) | r[0x016Du]) == 1280u);
        assert(((static_cast<uint16_t>(r[0x016Eu]) << 8) | r[0x016Fu]) == 720u);
        assert(((static_cast<uint16_t>(r[0x0164u]) << 8) | r[0x0165u]) == 360u);
        assert(((static_cast<uint16_t>(r[0x0166u]) << 8) | r[0x0167u]) == 360u + 2560u - 1u);
        assert(((static_cast<uint16_t>(r[0x0600u]) << 8) | r[0x0601u]) == 2u);
    }

    /* 3. OV5647 (v1) */
    {
        MockDwI2cBus bus{};
        bus.slaves[0x36u] = MockI2cSlave{false, {{0x300Au, 0x56u}, {0x300Bu, 0x47u}}};
        DwI2cMaster<MockDwI2cBus, void (*)(uint32_t) noexcept> i2c(bus, noop_delay_us);
        assert(i2c.init(false));
        SensorProbeResult res{};
        assert(probe_known_sensors(i2c, res));
        assert(res.id == SensorId::Ov5647 && res.raw_id_reg == 0x5647u);
    }

    /* 4. IMX708 (v3) + DW9807 VCM */
    {
        MockDwI2cBus bus{};
        bus.slaves[0x1Au] = MockI2cSlave{false, {{0x0016u, 0x07u}, {0x0017u, 0x08u}}};
        bus.slaves[0x0Cu] = MockI2cSlave{true,  {{0x02u, 0x00u}}};
        DwI2cMaster<MockDwI2cBus, void (*)(uint32_t) noexcept> i2c(bus, noop_delay_us);
        assert(i2c.init(false));
        SensorProbeResult res{};
        assert(probe_known_sensors(i2c, res));
        assert(res.id == SensorId::Imx708 && res.raw_id_reg == 0x0708u && res.vcm_present);
    }

    /* 5. IMX477 (HQ) */
    {
        MockDwI2cBus bus{};
        bus.slaves[0x1Au] = MockI2cSlave{false, {{0x0016u, 0x04u}, {0x0017u, 0x77u}}};
        DwI2cMaster<MockDwI2cBus, void (*)(uint32_t) noexcept> i2c(bus, noop_delay_us);
        assert(i2c.init(false));
        SensorProbeResult res{};
        assert(probe_known_sensors(i2c, res));
        assert(res.id == SensorId::Imx477 && res.raw_id_reg == 0x0477u && !res.vcm_present);
    }

    /* 6. IMX296 (GS) color (0x4a00) and monochrome (0xca00) */
    for (int mono = 0; mono <= 1; ++mono) {
        MockDwI2cBus bus{};
        const uint8_t hi = mono ? 0xCAu : 0x4Au;
        bus.slaves[0x1Au] = MockI2cSlave{false, {{0x3148u, 0x00u}, {0x3149u, hi}}};
        DwI2cMaster<MockDwI2cBus, void (*)(uint32_t) noexcept> i2c(bus, noop_delay_us);
        assert(i2c.init(false));
        SensorProbeResult res{};
        assert(probe_known_sensors(i2c, res));
        assert(res.id == SensorId::Imx296 && res.mono == (mono == 1));
    }

    /* 7. IMX219 exposure clamping & analog gain math */
    assert(imx219_clamp_exposure(0u, 1763u) == 4u);
    assert(imx219_clamp_exposure(500u, 1763u) == 500u);
    assert(imx219_clamp_exposure(5000u, 1763u) == 1759u);

    assert(imx219_gain_x256_to_reg(128u) == 0u);   /* <1x clamps to 0 */
    assert(imx219_gain_x256_to_reg(256u) == 0u);   /* 1.0x -> 0 */
    assert(imx219_gain_x256_to_reg(512u) == 128u); /* 2.0x -> 128 */
    assert(imx219_gain_x256_to_reg(1024u) == 192u);/* 4.0x -> 192 */
    assert(imx219_gain_x256_to_reg(2048u) == 224u);/* 8.0x -> 224 */
    assert(imx219_gain_x256_to_reg(9999u) == 232u);/* max clamp -> 232 (10.67x) */
    assert(imx219_reg_to_gain_x256(0u) == 256u);
    assert(imx219_reg_to_gain_x256(128u) == 512u);
    assert(imx219_reg_to_gain_x256(192u) == 1024u);
    assert(imx219_reg_to_gain_x256(224u) == 2048u);
    printf("[PASS] test_sensor_probe_and_imx219\n");
}

/* =========================================================================
 * Test (c): D-PHY hsfreqrange lookup, LP-11 sequencing, and CSI-2 DMA latch
 * ========================================================================= */
void test_dphy_and_csi2() {
    uint8_t code = 0u;
    /* Out-of-range checks */
    assert(!dphy_lookup_hsfreqrange(79u, code));
    assert(!dphy_lookup_hsfreqrange(1501u, code));

    /* All 5 official Pi cameras' link frequencies (DDR = 2 * link_freq_mhz) */
    assert(dphy_lookup_hsfreqrange(280u * 2u, code) && code == 0x37u); /* OV5647: 560 Mbps */
    assert(dphy_lookup_hsfreqrange(450u * 2u, code) && code == 0x29u); /* IMX708/477: 900 Mbps */
    assert(dphy_lookup_hsfreqrange(456u * 2u, code) && code == 0x29u); /* IMX219: 912 Mbps */
    assert(dphy_lookup_hsfreqrange(594u * 2u, code) && code == 0x3bu); /* IMX296: 1188 Mbps */

    /* Boundary checks across full 80..1500 Mbps range */
    assert(dphy_lookup_hsfreqrange(80u, code) && code == 0x00u);
    assert(dphy_lookup_hsfreqrange(1500u, code) && code == 0x2cu);
    for (uint32_t mbps = 80u; mbps <= 1500u; ++mbps) {
        assert(dphy_lookup_hsfreqrange(mbps, code));
    }

    /* Verify D-PHY start sequence & test-bus write of (0x29 << 1) = 0x52 to reg 0x44 */
    MockDphyBus dphy{};
    assert(!dphy_start_rx(dphy, noop_delay_us, 2u, 0x800001c8u, code));
    assert(dphy.log.empty());
    assert(dphy_start_rx(dphy, noop_delay_us, 2u, 456u, code));
    assert(code == 0x29u);
    assert(dphy.test_regs[kDphyTestRegHsRxLane0] == static_cast<uint8_t>(0x29u << 1));
    /* Final writes must release PHY_SHUTDOWNZ=1, DPHY_RSTZ=1, RESETN=0xffffffff */
    assert(dphy.log.size() >= 10u);
    assert(dphy.log[dphy.log.size() - 3] == std::make_pair(kDphyPhyShutdownZ, 1u));
    assert(dphy.log[dphy.log.size() - 2] == std::make_pair(kDphyDphyRstZ, 1u));
    assert(dphy.log[dphy.log.size() - 1] == std::make_pair(kDphyResetN, 0xFFFFFFFFu));

    /* Verify CSI-2 16-byte shifted 64-bit RP1 DMA programming & ADDR1-before-ADDR0 latch order */
    MockCsi2Bus csi2{};
    const uint64_t rp1_dma = 0x1012345670ULL; /* phys 0x12345670 | 0x10_0000_0000 */
    const uint32_t stride = compute_csi_packed_stride(1640u, 10u);
    assert(stride == 2048u + 64u); /* 1640*5/4 = 2050 -> aligned up to 64B = 2112 */
    const uint32_t frame_sz = stride * 1232u;
    csi2_program_dma_buffer(csi2, 0u, rp1_dma, stride, frame_sz);
    assert(csi2.writes.size() == 4u);
    assert(csi2.writes[0] == std::make_pair(csi2_ch_stride(0u), stride >> 4));
    assert(csi2.writes[1] == std::make_pair(csi2_ch_length(0u), frame_sz >> 4));
    assert(csi2.writes[2] == std::make_pair(csi2_ch_addr1(0u), 0x1u));
    assert(csi2.writes[3] == std::make_pair(csi2_ch_addr0(0u), 0x01234567u));

    constexpr uint32_t ctrl = 0x2000f581u;
    static_assert(csi2_capture_word(kMipiDtRaw10) == ctrl);
    static_assert(csi2_capture_word(kMipiDtRaw12) == 0x2000f601u);

    /* Verify csi2_start_channel_and_arm writes CH_CTRL BEFORE ADDR0 latch! */
    csi2.writes.clear();
    const uint32_t armed_ctrl = csi2_start_channel_and_arm(
        csi2, 0u, kMipiDtRaw10,
        1640u, 1232u, rp1_dma, stride, frame_sz);
    assert(armed_ctrl == ctrl);
    assert(csi2.writes.size() == 7u);
    assert(csi2.writes[0] == std::make_pair(csi2_ch_comp_ctrl(0u), 0u));
    assert(csi2.writes[1] == std::make_pair(csi2_ch_frame_size(0u), (1232u << 16) | 1640u));
    assert(csi2.writes[2] == std::make_pair(csi2_ch_ctrl(0u), ctrl));
    assert(csi2.writes[3] == std::make_pair(csi2_ch_stride(0u), stride >> 4));
    assert(csi2.writes[4] == std::make_pair(csi2_ch_length(0u), frame_sz >> 4));
    assert(csi2.writes[5] == std::make_pair(csi2_ch_addr1(0u), 0x1u));
    assert(csi2.writes[6] == std::make_pair(csi2_ch_addr0(0u), 0x01234567u));

    /* Both low-address commits must target the selected channel. */
    for (unsigned channel : {0u, 1u}) {
        csi2.writes.clear();
        csi2_stop_channel(csi2, channel);
        assert(csi2.writes.size() == 3);
        assert(csi2.writes.front() == std::make_pair(csi2_ch_ctrl(channel), 8u));
        for (size_t i = 1; i < csi2.writes.size(); ++i)
            assert(csi2.writes[i] == std::make_pair(csi2_ch_addr0(channel), 0u));
    }
    printf("[PASS] test_dphy_and_csi2\n");
}

/* =========================================================================
 * Test (d): Bayer RGGB10 packed -> YUY2 and NV12 debayer correctness
 * ========================================================================= */
void fill_rggb10_packed_patch(std::vector<uint8_t> &raw, uint32_t stride,
                              uint32_t w, uint32_t h,
                              uint8_t r8, uint8_t g8, uint8_t b8) {
    raw.assign(static_cast<size_t>(stride) * h, 0u);
    for (uint32_t y = 0; y < h; ++y) {
        uint8_t *row = raw.data() + y * stride;
        const bool even_y = (y & 1u) == 0u;
        for (uint32_t x = 0; x < w; x += 4u) {
            const uint32_t grp = (x >> 2) * 5u;
            if (even_y) {
                /* R Gr R Gr */
                row[grp + 0u] = r8;
                row[grp + 1u] = g8;
                row[grp + 2u] = r8;
                row[grp + 3u] = g8;
            } else {
                /* Gb B Gb B */
                row[grp + 0u] = g8;
                row[grp + 1u] = b8;
                row[grp + 2u] = g8;
                row[grp + 3u] = b8;
            }
            row[grp + 4u] = 0u; /* LSBs */
        }
    }
}

void test_bayer_debayer() {
    struct ColorCase {
        const char *name;
        uint8_t r, g, b;
    };
    const ColorCase cases[] = {
        { "black", 0u,   0u,   0u   },
        { "white", 255u, 255u, 255u },
        { "red",   255u, 0u,   0u   },
        { "green", 0u,   255u, 0u   },
        { "blue",  0u,   0u,   255u },
        { "gray",  128u, 128u, 128u },
    };

    const uint32_t src_w = 16u, src_h = 8u;
    const uint32_t src_stride = compute_csi_packed_stride(src_w, 10u);
    std::vector<uint8_t> raw;
    std::vector<uint8_t> yuy2((src_w / 2u) * 2u * (src_h / 2u), 0u);
    std::vector<uint8_t> nv12_y(src_w * src_h, 0u);
    std::vector<uint8_t> nv12_uv(src_w * (src_h / 2u), 0u);

    for (const auto &c : cases) {
        fill_rggb10_packed_patch(raw, src_stride, src_w, src_h, c.r, c.g, c.b);
        uint8_t exp_y, exp_u, exp_v;
        rgb8_to_bt601(c.r, c.g, c.b, exp_y, exp_u, exp_v);

        IspStats stats{};
        assert(debayer_rggb10_packed_half_to_yuy2_isp(raw.data(), src_stride, src_w, src_h, yuy2.data(),
                                                      (src_w / 2u) * 2u, 256u, 256u, 0, stats));
        for (size_t i = 0; i < yuy2.size(); i += 4u) {
            assert(yuy2[i + 0u] == exp_y);
            assert(yuy2[i + 1u] == exp_u);
            assert(yuy2[i + 2u] == exp_y);
            assert(yuy2[i + 3u] == exp_v);
        }

        assert(debayer_rggb10_packed_to_nv12(raw.data(), src_stride, src_w, src_h,
                                             nv12_y.data(), src_w, nv12_uv.data(), src_w));
        for (uint8_t yv : nv12_y) assert(yv == exp_y);
        for (size_t i = 0; i < nv12_uv.size(); i += 2u) {
            assert(nv12_uv[i + 0u] == exp_u);
            assert(nv12_uv[i + 1u] == exp_v);
        }
    }

    /* Invalid geometry / null pointer guards */
    IspStats none{};
    assert(!debayer_rggb10_packed_half_to_yuy2_isp(nullptr, src_stride, src_w, src_h, yuy2.data(), src_w,
                                                   256u, 256u, 0, none));
    assert(!debayer_rggb10_packed_half_to_yuy2_isp(raw.data(), src_stride, 6u, src_h, yuy2.data(), src_w,
                                                   256u, 256u, 0, none));
    assert(!debayer_rggb10_packed_to_nv12(raw.data(), src_stride, src_w, 3u,
                                          nv12_y.data(), src_w, nv12_uv.data(), src_w));
    printf("[PASS] test_bayer_debayer\n");
}

/* =========================================================================
 * Test (e): UVC 1.1 Descriptor Tree Integrity & Length Walking
 * ========================================================================= */
void test_uvc_descriptors() {
    UvcDeviceState cam0{}, cam1{};
    cam0.init(0u, "Raspberry Pi Camera (CAM0)", "PI5-CAM0-CSI");
    cam1.init(1u, "Raspberry Pi Camera (CAM1)", "PI5-CAM1-CSI");

    /* Device descriptor checks (18 B, USB 2.0, 0xEF/0x02/0x01 IAD, PID 0xC001 / 0xC002) */
    assert(cam0.desc.device[0] == 18u && cam0.desc.device[1] == kUsbDescDevice);
    assert(cam0.desc.device[4] == 0xEFu && cam0.desc.device[5] == 0x02u && cam0.desc.device[6] == 0x01u);
    assert(cam0.desc.device[8] == 0x8Au && cam0.desc.device[9] == 0x2Eu);
    assert(cam0.desc.device[10] == 0x01u && cam0.desc.device[11] == 0xC0u);
    assert(cam1.desc.device[10] == 0x02u && cam1.desc.device[11] == 0xC0u);

    /* Device Qualifier descriptor (10 B) */
    assert(cam0.desc.qualifier[0] == 10u && cam0.desc.qualifier[1] == kUsbDescDeviceQualifier);

    /* Walk EVERY descriptor in the 201-byte Config tree and verify lengths sum cleanly */
    const uint8_t *cfg = cam0.desc.config;
    const uint16_t wTotalLength = static_cast<uint16_t>(cfg[2] | (cfg[3] << 8));
    assert(wTotalLength == kUvcConfigTotalLen);
    assert(kUvcConfigTotalLen == 201u);

    uint32_t off = 0u;
    uint32_t desc_count = 0u;
    bool saw_iad = false, saw_vc_hdr = false, saw_vs_hdr = false, saw_bulk_ep = false;
    uint32_t vs_frames = 0u;
    while (off < kUvcConfigTotalLen) {
        const uint8_t len = cfg[off];
        const uint8_t dtype = cfg[off + 1u];
        assert(len >= 2u);
        assert(off + len <= kUvcConfigTotalLen);
        if (dtype == kUsbDescIad) {
            assert(len == 8u && cfg[off + 2u] == 0u && cfg[off + 3u] == 2u);
            assert(cfg[off + 4u] == 0x0Eu && cfg[off + 5u] == 0x03u);
            saw_iad = true;
        } else if (dtype == kUsbDescCsInterface && cfg[off + 2u] == 0x01u && len == 13u) {
            const uint16_t vc_tot = static_cast<uint16_t>(cfg[off + 5u] | (cfg[off + 6u] << 8));
            assert(vc_tot == kUvcVcTotalLen);
            saw_vc_hdr = true;
        } else if (dtype == kUsbDescCsInterface && cfg[off + 2u] == 0x01u && len == 14u) {
            const uint16_t vs_tot = static_cast<uint16_t>(cfg[off + 4u] | (cfg[off + 5u] << 8));
            assert(vs_tot == kUvcVsTotalLen);
            assert(cfg[off + 6u] == kUvcBulkInEpAddr);
            saw_vs_hdr = true;
        } else if (dtype == kUsbDescCsInterface && cfg[off + 2u] == 0x05u && len == 30u) {
            const uint16_t fw = static_cast<uint16_t>(cfg[off + 5u] | (cfg[off + 6u] << 8));
            const uint16_t fh = static_cast<uint16_t>(cfg[off + 7u] | (cfg[off + 8u] << 8));
            if (vs_frames == 0u) assert(fw == 1280u && fh == 720u);
            if (vs_frames == 1u) assert(fw == 640u && fh == 360u);
            ++vs_frames;
        } else if (dtype == kUsbDescEndpoint) {
            assert(len == 7u && cfg[off + 2u] == kUvcBulkInEpAddr && cfg[off + 3u] == 0x02u);
            const uint16_t mps = static_cast<uint16_t>(cfg[off + 4u] | (cfg[off + 5u] << 8));
            assert(mps == 512u);
            saw_bulk_ep = true;
        }
        off += len;
        ++desc_count;
    }
    assert(off == kUvcConfigTotalLen);
    assert(saw_iad && saw_vc_hdr && saw_vs_hdr && saw_bulk_ep && vs_frames == 2u);
    assert(desc_count == 14u);

    /* String descriptor UTF-16LE encoding */
    uint8_t sbuf[64]{};
    const uint32_t slen = build_usb_string_desc("PI5", sbuf, sizeof(sbuf));
    assert(slen == 8u && sbuf[0] == 8u && sbuf[1] == kUsbDescString);
    assert(sbuf[2] == 'P' && sbuf[3] == 0u && sbuf[4] == 'I' && sbuf[5] == 0u && sbuf[6] == '5' && sbuf[7] == 0u);
    printf("[PASS] test_uvc_descriptors (%u descriptors, %uB config)\n", desc_count, kUvcConfigTotalLen);
}

/* =========================================================================
 * Test (f): UVC 1.1 EP0 Control State Machine (Standard + VS_PROBE/COMMIT + VC)
 * ========================================================================= */
void test_uvc_ep0_state_machine() {
    UvcDeviceState dev{};
    dev.init(0u, "Raspberry Pi Camera (CAM0)", "PI5-CAM0-CSI");
    uint8_t buf[256]{};
    uint32_t out_len = 0u;
    UvcControlSideEffects fx{};

    /* 1. GET_DESCRIPTOR Device & Config & Strings 0..3 */
    UsbSetupPacket get_dev{0x80u, kUsbReqGetDescriptor, static_cast<uint16_t>(kUsbDescDevice << 8), 0u, 18u};
    assert(dev.handle_ep0(get_dev, buf, sizeof(buf), out_len, fx) == Ep0Result::Ok && out_len == 18u);
    assert(buf[0] == 18u && buf[4] == 0xEFu);

    UsbSetupPacket get_cfg{0x80u, kUsbReqGetDescriptor, static_cast<uint16_t>(kUsbDescConfiguration << 8), 0u, 255u};
    assert(dev.handle_ep0(get_cfg, buf, sizeof(buf), out_len, fx) == Ep0Result::Ok && out_len == kUvcConfigTotalLen);

    for (uint8_t idx = 0u; idx <= 3u; ++idx) {
        UsbSetupPacket gs{0x80u, kUsbReqGetDescriptor, static_cast<uint16_t>((kUsbDescString << 8) | idx), 0x0409u, 64u};
        assert(dev.handle_ep0(gs, buf, sizeof(buf), out_len, fx) == Ep0Result::Ok && out_len >= 4u);
        assert(buf[0] == out_len && buf[1] == kUsbDescString);
    }

    /* 2. SET_CONFIGURATION(1) + GET_CONFIGURATION */
    UsbSetupPacket set_cfg{0x00u, kUsbReqSetConfiguration, 1u, 0u, 0u};
    assert(dev.handle_ep0(set_cfg, buf, sizeof(buf), out_len, fx) == Ep0Result::Ok && dev.configuration == 1u);
    UsbSetupPacket get_cfg_val{0x80u, kUsbReqGetConfiguration, 0u, 0u, 1u};
    assert(dev.handle_ep0(get_cfg_val, buf, sizeof(buf), out_len, fx) == Ep0Result::Ok && out_len == 1u && buf[0] == 1u);

    /* 3. VS_PROBE GET_LEN / GET_INFO / GET_DEF / SET_CUR(frame 2) / GET_CUR */
    UsbSetupPacket vs_len{0xA1u, kUvcGetLen, static_cast<uint16_t>(kUvcVsProbeCtrl << 8), 1u, 2u};
    assert(dev.handle_ep0(vs_len, buf, sizeof(buf), out_len, fx) == Ep0Result::Ok && out_len == 2u);
    assert(buf[0] == 26u && buf[1] == 0u);

    UsbSetupPacket vs_info{0xA1u, kUvcGetInfo, static_cast<uint16_t>(kUvcVsProbeCtrl << 8), 1u, 1u};
    assert(dev.handle_ep0(vs_info, buf, sizeof(buf), out_len, fx) == Ep0Result::Ok && out_len == 1u && buf[0] == 0x03u);

    UvcStreamingControl req_ctrl{};
    req_ctrl.bFormatIndex = 1u;
    req_ctrl.bFrameIndex = 2u; /* 640x360 */
    req_ctrl.dwFrameInterval = kUvcDefaultInterval;
    std::memcpy(buf, &req_ctrl, sizeof(req_ctrl));
    UsbSetupPacket vs_probe_set{0x21u, kUvcSetCur, static_cast<uint16_t>(kUvcVsProbeCtrl << 8), 1u, 26u};
    assert(dev.handle_ep0(vs_probe_set, buf, sizeof(buf), out_len, fx) == Ep0Result::Ok && !fx.commit_changed);

    UsbSetupPacket vs_probe_get{0xA1u, kUvcGetCur, static_cast<uint16_t>(kUvcVsProbeCtrl << 8), 1u, 26u};
    assert(dev.handle_ep0(vs_probe_get, buf, sizeof(buf), out_len, fx) == Ep0Result::Ok && out_len == 26u);
    UvcStreamingControl got_ctrl{};
    std::memcpy(&got_ctrl, buf, sizeof(got_ctrl));
    assert(got_ctrl.bFrameIndex == 2u && got_ctrl.dwMaxVideoFrameSize == 640u * 360u * 2u);

    /* 4. VS_COMMIT SET_CUR triggers commit_changed side effect */
    req_ctrl.bFrameIndex = 1u; /* 1280x720 */
    std::memcpy(buf, &req_ctrl, sizeof(req_ctrl));
    UsbSetupPacket vs_commit_set{0x21u, kUvcSetCur, static_cast<uint16_t>(kUvcVsCommitCtrl << 8), 1u, 26u};
    assert(dev.handle_ep0(vs_commit_set, buf, sizeof(buf), out_len, fx) == Ep0Result::Ok);
    assert(fx.commit_changed && fx.committed_frame_index == 1u && dev.committed);

    /* 5. VideoControl: CT_AE_MODE, CT_EXPOSURE_TIME_ABSOLUTE, PU_BRIGHTNESS, PU_GAIN */
    buf[0] = 0x01u; /* Manual AE */
    UsbSetupPacket ae_set{0x21u, kUvcSetCur, static_cast<uint16_t>(kUvcCtAeModeCtrl << 8),
                          static_cast<uint16_t>(kUvcEntityCameraTerm << 8), 1u};
    assert(dev.handle_ep0(ae_set, buf, sizeof(buf), out_len, fx) == Ep0Result::Ok);
    assert(fx.ae_mode_changed && !fx.ae_auto);

    const uint32_t exp_val = 250u;
    std::memcpy(buf, &exp_val, 4u);
    UsbSetupPacket exp_set{0x21u, kUvcSetCur, static_cast<uint16_t>(kUvcCtExposureAbsCtrl << 8),
                           static_cast<uint16_t>(kUvcEntityCameraTerm << 8), 4u};
    assert(dev.handle_ep0(exp_set, buf, sizeof(buf), out_len, fx) == Ep0Result::Ok);
    assert(fx.exposure_changed && fx.exposure_100us == 250u);

    const int16_t bright = 24;
    std::memcpy(buf, &bright, 2u);
    UsbSetupPacket br_set{0x21u, kUvcSetCur, static_cast<uint16_t>(kUvcPuBrightnessCtrl << 8),
                          static_cast<uint16_t>(kUvcEntityProcUnit << 8), 2u};
    assert(dev.handle_ep0(br_set, buf, sizeof(buf), out_len, fx) == Ep0Result::Ok && dev.brightness == 24);

    const uint16_t gain = 400u;
    std::memcpy(buf, &gain, 2u);
    UsbSetupPacket gn_set{0x21u, kUvcSetCur, static_cast<uint16_t>(kUvcPuGainCtrl << 8),
                          static_cast<uint16_t>(kUvcEntityProcUnit << 8), 2u};
    assert(dev.handle_ep0(gn_set, buf, sizeof(buf), out_len, fx) == Ep0Result::Ok);
    assert(fx.gain_changed && fx.gain_x100 == 400u);

    /* 6. Invalid control -> Stall + non-zero VC_REQUEST_ERROR_CODE_CONTROL */
    UsbSetupPacket bogus{0xA1u, kUvcGetCur, static_cast<uint16_t>(0x3Fu << 8),
                         static_cast<uint16_t>(kUvcEntityProcUnit << 8), 2u};
    assert(dev.handle_ep0(bogus, buf, sizeof(buf), out_len, fx) == Ep0Result::Stall);
    assert(dev.last_error_code != 0u);
    UsbSetupPacket err_get{0xA1u, kUvcGetCur, static_cast<uint16_t>(kUvcVcReqErrorCodeCtrl << 8), 0u, 1u};
    assert(dev.handle_ep0(err_get, buf, sizeof(buf), out_len, fx) == Ep0Result::Ok && out_len == 1u && buf[0] != 0u);
    printf("[PASS] test_uvc_ep0_state_machine\n");
}

/* =========================================================================
 * Test (g): Bulk IN 12-Byte UVC Payload Framer & FID/EOF Toggling
 * ========================================================================= */
void test_uvc_payload_framer() {
    UvcPayloadFramer framer{};
    framer.reset();

    const uint32_t frame_bytes = 640u * 360u * 2u; /* 460,800 B */
    std::vector<uint8_t> src0(frame_bytes), src1(frame_bytes);
    for (uint32_t i = 0; i < frame_bytes; ++i) {
        src0[i] = static_cast<uint8_t>((i * 7u + 3u) & 0xFFu);
        src1[i] = static_cast<uint8_t>((i * 13u + 91u) & 0xFFu);
    }

    /* Stream Frame 0 in 64 KiB Bulk IN transfers and Frame 1 in odd 5120 B transfers */
    const uint32_t xfer_sizes[2] = {65536u, 5120u};
    const std::vector<uint8_t> *srcs[2] = {&src0, &src1};

    for (uint32_t f = 0; f < 2u; ++f) {
        std::vector<uint8_t> reassembled;
        reassembled.reserve(frame_bytes);
        std::vector<uint8_t> pkt(xfer_sizes[f], 0u);
        const uint8_t expected_fid = static_cast<uint8_t>(f & 1u);
        uint32_t chunks = 0u;
        bool done = false;
        while (!done) {
            const uint32_t n = framer.fill_bulk_packet(
                srcs[f]->data(), frame_bytes, pkt.data(), xfer_sizes[f],
                0x12345678u + f * 800000u, static_cast<uint16_t>(100u + chunks), done);
            assert(n > kUvcPayloadHdrLen && n <= xfer_sizes[f]);
            assert(pkt[0] == kUvcPayloadHdrLen);
            const uint8_t flags = pkt[1];
            assert((flags & (kUvcHdrEoh | kUvcHdrPts | kUvcHdrScr)) == (kUvcHdrEoh | kUvcHdrPts | kUvcHdrScr));
            assert((flags & kUvcHdrFid) == expected_fid);
            if (done) {
                assert((flags & kUvcHdrEof) != 0u);
            } else {
                assert((flags & kUvcHdrEof) == 0u);
            }
            reassembled.insert(reassembled.end(), pkt.begin() + kUvcPayloadHdrLen, pkt.begin() + n);
            ++chunks;
            assert(chunks < 200u);
        }
        assert(reassembled.size() == frame_bytes);
        assert(reassembled == *srcs[f]);
        assert(framer.frame_offset == 0u);
        assert(framer.fid == ((f + 1u) & 1u)); /* FID flipped ONLY after EOF */
    }
    printf("[PASS] test_uvc_payload_framer (2 full frames, 64KiB & 5120B chunks, exact FID/EOF)\n");
}

/* =========================================================================
 * Test (h): 1:1 ISP Debayer (1280x720) + Mean-Luma AE & Gray-World AWB Stability
 * ========================================================================= */
void test_uvc_isp_debayer_and_ae_awb() {
    const uint32_t w = 64u, h = 32u;
    const uint32_t stride = compute_csi_packed_stride(w, 10u);
    std::vector<uint8_t> raw;
    std::vector<uint8_t> yuy2(w * h * 2u, 0u);
    IspStats stats{};

    /* 1. Neutral mid-gray patch with unity gains and +16 brightness */
    fill_rggb10_packed_patch(raw, stride, w, h, 100u, 100u, 100u);
    assert(debayer_rggb10_packed_to_yuy2_isp(raw.data(), stride, w, h, yuy2.data(), w * 2u,
                                             256u, 256u, 16, stats));
    assert(stats.samples > 0u);
    assert(stats.mean_r == 100u && stats.mean_g == 100u && stats.mean_b == 100u);
    /* Verify Y channel and mean_y reflect BT.601 +16 brightness offset */
    uint8_t exp_y, exp_u, exp_v;
    rgb8_to_bt601(100u, 100u, 100u, exp_y, exp_u, exp_v);
    assert(stats.mean_y == static_cast<uint32_t>(exp_y + 16u));
    assert(yuy2[0] == static_cast<uint8_t>(exp_y + 16u));
    assert(yuy2[1] == exp_u && yuy2[3] == exp_v);

    /* The half-size picture gets the same colors and measures the same scene. */
    fill_rggb10_packed_patch(raw, stride, w, h, 60u, 100u, 80u);
    IspStats half{};
    std::vector<uint8_t> small(w * h / 2u, 0u);
    assert(debayer_rggb10_packed_to_yuy2_isp(raw.data(), stride, w, h, yuy2.data(), w * 2u,
                                             427u, 320u, 16, stats));
    assert(debayer_rggb10_packed_half_to_yuy2_isp(raw.data(), stride, w, h, small.data(), w,
                                                  427u, 320u, 16, half));
    assert(half.samples == stats.samples && half.mean_y == stats.mean_y);
    assert(half.mean_r == 60u && half.mean_g == 100u && half.mean_b == 80u);
    for (size_t i = 0; i < small.size(); ++i) assert(small[i] == yuy2[i % 4u]);
    assert(small[0] == static_cast<uint8_t>(exp_y + 16u) && small[1] == exp_u && small[3] == exp_v);

    /* 2. AE dark scene -> ramps exposure up, then ramps gain up */
    AeAwbController ctrl{};
    ctrl.reset(1763u);
    const uint32_t exp0 = ctrl.exposure_lines;
    IspStats dark{20u, 20u, 20u, 20u, 100u};
    bool exp_ch = false, gain_ch = false;
    for (uint32_t f = 0; f < 40u; ++f) {
        (void)ctrl.update(dark, 1763u, exp_ch, gain_ch);
    }
    assert(ctrl.exposure_lines > exp0);
    assert(ctrl.exposure_lines == 1759u);
    assert(ctrl.gain_x256 > 256u);

    /* 3. AE bright scene -> lowers gain first, then lowers exposure */
    IspStats bright{230u, 230u, 230u, 230u, 100u};
    for (uint32_t f = 0; f < 80u; ++f) {
        (void)ctrl.update(bright, 1763u, exp_ch, gain_ch);
    }
    assert(ctrl.gain_x256 == 256u);
    assert(ctrl.exposure_lines < exp0);

    /* 4. AE deadband stability: scene at target luma causes ZERO changes */
    const uint32_t stable_exp = ctrl.exposure_lines;
    const uint32_t stable_gain = ctrl.gain_x256;
    IspStats neutral{118u, 118u, 118u, 118u, 100u};
    for (uint32_t f = 0; f < 20u; ++f) {
        assert(!ctrl.update(neutral, 1763u, exp_ch, gain_ch));
        assert(!exp_ch && !gain_ch);
    }
    assert(ctrl.exposure_lines == stable_exp && ctrl.gain_x256 == stable_gain);

    /* 5. Gray-World AWB: reddish scene lowers r_gain_x256 and raises b_gain_x256 smoothly */
    ctrl.reset(1763u);
    IspStats warm{160u, 110u, 70u, 118u, 100u};
    for (uint32_t f = 0; f < 30u; ++f) {
        (void)ctrl.update(warm, 1763u, exp_ch, gain_ch);
    }
    assert(ctrl.r_gain_x256 < 256u && ctrl.r_gain_x256 >= 128u);
    assert(ctrl.b_gain_x256 > 256u && ctrl.b_gain_x256 <= 640u);
    printf("[PASS] test_uvc_isp_debayer_and_ae_awb (r_gain=%u b_gain=%u)\n",
           ctrl.r_gain_x256, ctrl.b_gain_x256);
}

void test_uvc_next_picture() {
    const uint32_t w = 64u, h = 32u;
    const uint32_t stride = compute_csi_packed_stride(w, 10u);
    std::vector<uint8_t> raw;
    fill_rggb10_packed_patch(raw, stride, w, h, 60u, 100u, 80u);
    const RawFrame live{raw.data(), stride, w, h}, missing{nullptr, 0u, 0u, 0u};
    IspStats stats{};
    for (const uint32_t scale : {1u, 2u}) {
        const PictureFormat format{w / scale, h / scale, scale == 2u, 427u, 320u, 0};
        std::vector<uint8_t> picture(format.width * format.height * 2u, 0u), bars(picture.size());
        uint32_t shown = 0u;

        /* Color bars until the first sensor frame */
        assert(!next_picture(missing, format, picture.data(), false, shown, stats));
        fill_yuy2_colorbars(bars.data(), format.width, format.height, 1u);
        assert(shown == 1u && picture == bars);

        /* A later gap, or a frame of another size, repeats the last picture */
        assert(next_picture(live, format, picture.data(), false, shown, stats) && stats.samples > 0u);
        assert(picture != bars);
        const auto last = picture;
        assert(!next_picture(missing, format, picture.data(), true, shown, stats));
        assert(!next_picture({raw.data(), stride, w / 4u, h}, format, picture.data(), true, shown, stats));
        assert(shown == 1u && picture == last);
    }
    printf("[PASS] test_uvc_next_picture\n");
}

}  // namespace

int main() {
    test_dw_i2c_framing();
    test_sensor_probe_and_imx219();
    test_dphy_and_csi2();
    test_bayer_debayer();
    test_uvc_descriptors();
    test_uvc_ep0_state_machine();
    test_uvc_payload_framer();
    test_uvc_isp_debayer_and_ae_awb();
    test_uvc_next_picture();
    printf("[ALL PASS] RP1 CSI-2 + Option B Virtual UVC host unit tests (9/9) succeeded!\n");
    return 0;
}

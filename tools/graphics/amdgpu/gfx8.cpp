/*
 * GFX8 command-processor bring-up for pectin-amdgpu (Polaris, GCN 4).
 *
 * The sequence follows Linux amdgpu at v4.14, the last release whose VI code
 * still carried the direct ("legacy") microcode path that the
 * amdgpu.fw_load_type=0 option selected on Polaris:
 * drivers/gpu/drm/amd/amdgpu/gfx_v8_0.c (gfx_v8_0_rlc_resume,
 * gfx_v8_0_rlc_load_microcode, gfx_v8_0_cp_gfx_load_microcode,
 * gfx_v8_0_cp_gfx_resume, gfx_v8_0_cp_gfx_start, gfx_v8_0_ring_test_ring,
 * gfx_v8_0_ring_emit_fence_gfx) and gmc_v8_0.c (gmc_v8_0_mc_program,
 * gmc_v8_0_gart_enable), MIT, Copyright Advanced Micro Devices, Inc.
 * Register offsets and fields come from gfx_8_0_d.h, gmc_8_1_d.h,
 * oss_3_0_d.h, bif_5_0_d.h and their _sh_mask.h files; packet encodings from
 * vid.h; the firmware header layout from amdgpu_ucode.h.
 *
 * Differences from Linux, all to keep the GPU inside its own VRAM:
 *  - The ring, the read-pointer write-back and the fences live in the VRAM
 *    BAR, not in system memory, and VMID 0 runs without a page table.
 *  - No clear-state buffer, golden registers, power gating or SMU: enough for
 *    the CP to fetch and execute packets, not yet for draws.
 *  - Completion is polled; no interrupts.
 */
#include "gfx8.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <string>
#include <time.h>
#include <unistd.h>
#include <vector>

namespace pectin::amdgpu {
namespace {

enum : uint32_t {
    // memory controller and VM (gmc_8_1_d.h)
    mmVM_L2_CNTL = 0x500,
    mmVM_L2_CNTL2 = 0x501,
    mmVM_L2_CNTL3 = 0x502,
    mmVM_CONTEXT0_CNTL = 0x504,
    mmVM_CONTEXT1_CNTL = 0x505,
    mmMC_VM_FB_LOCATION = 0x809,
    mmMC_VM_AGP_TOP = 0x80a,
    mmMC_VM_AGP_BOT = 0x80b,
    mmMC_VM_AGP_BASE = 0x80c,
    mmMC_VM_SYSTEM_APERTURE_LOW_ADDR = 0x80d,
    mmMC_VM_SYSTEM_APERTURE_HIGH_ADDR = 0x80e,
    mmMC_VM_SYSTEM_APERTURE_DEFAULT_ADDR = 0x80f,
    mmMC_VM_MX_L1_TLB_CNTL = 0x819,
    mmMC_VM_FB_OFFSET = 0x81a,
    // OSS / BIF / HDP
    mmSRBM_STATUS = 0x394,
    mmHDP_NONSURFACE_BASE = 0xb01,
    mmHDP_DEBUG0 = 0xbcc,
    mmHDP_MEM_COHERENCY_FLUSH_CNTL = 0x1520,
    mmBIF_FB_EN = 0x1524,
    // GRBM / CP / RLC (gfx_8_0_d.h)
    mmGRBM_STATUS2 = 0x2002,
    mmGRBM_STATUS = 0x2004,
    mmGRBM_SOFT_RESET = 0x2008,
    mmCP_CPF_STATUS = 0x2087,
    mmCP_MEC_CNTL = 0x208d,
    mmCP_STALLED_STAT3 = 0x219c,
    mmCP_STALLED_STAT1 = 0x219d,
    mmCP_STALLED_STAT2 = 0x219e,
    mmCP_BUSY_STAT = 0x219f,
    mmCP_STAT = 0x21a0,
    mmCP_ME_HEADER_DUMP = 0x21a1,
    mmCP_PFP_HEADER_DUMP = 0x21a2,
    mmCP_ME_CNTL = 0x21b6,
    mmCP_RB0_RPTR = 0x21c0,
    mmCP_RB_WPTR_DELAY = 0x21c1,
    mmCP_RB0_BASE = 0x3040,
    mmCP_RB0_CNTL = 0x3041,
    mmCP_RB0_RPTR_ADDR = 0x3043,
    mmCP_RB0_RPTR_ADDR_HI = 0x3044,
    mmCP_RB0_WPTR = 0x3045,
    mmCP_RB_WPTR_POLL_ADDR_LO = 0x3046,
    mmCP_RB_WPTR_POLL_ADDR_HI = 0x3047,
    mmCP_DEVICE_ID = 0x304b,
    mmCP_ENDIAN_SWAP = 0x3050,
    mmCP_RB_VMID = 0x3051,
    mmCP_RB_DOORBELL_CONTROL = 0x3059,
    mmCP_INT_CNTL_RING0 = 0x306a,
    mmCP_MAX_CONTEXT = 0x30ae,
    mmCP_RB0_BASE_HI = 0x30b1,
    mmSCRATCH_REG0 = 0xc040,
    mmRLC_CNTL = 0xec00,
    mmRLC_STAT = 0xec04,
    mmRLC_PG_CNTL = 0xec43,
    mmRLC_CGCG_CGLS_CTRL = 0xec49,
    mmRLC_SERDES_CU_MASTER_BUSY = 0xec61,
    mmRLC_SERDES_NONCU_MASTER_BUSY = 0xec62,
    mmRLC_CGCG_CGLS_CTRL_3D = 0xec9d,
    mmCP_PFP_UCODE_ADDR = 0xf814,
    mmCP_PFP_UCODE_DATA = 0xf815,
    mmCP_ME_RAM_WADDR = 0xf816,
    mmCP_ME_RAM_DATA = 0xf817,
    mmCP_CE_UCODE_ADDR = 0xf818,
    mmCP_CE_UCODE_DATA = 0xf819,
    mmRLC_GPM_UCODE_ADDR = 0xf83c,
    mmRLC_GPM_UCODE_DATA = 0xf83d,
};

// Fields (gfx_8_0_sh_mask.h, gmc_8_1_sh_mask.h)
constexpr uint32_t CP_ME_CNTL__CE_HALT = 1u << 24, CP_ME_CNTL__PFP_HALT = 1u << 26, CP_ME_CNTL__ME_HALT = 1u << 28;
constexpr uint32_t CP_MEC_CNTL__ME2_HALT = 1u << 28, CP_MEC_CNTL__ME1_HALT = 1u << 30;
constexpr uint32_t RLC_CNTL__RLC_ENABLE_F32 = 1u << 0;
constexpr uint32_t GRBM_SOFT_RESET__SOFT_RESET_RLC = 1u << 2;
constexpr uint32_t RLC_CGCG_CGLS_CTRL__CGCG_EN = 1u << 0, RLC_CGCG_CGLS_CTRL__CGLS_EN = 1u << 1;
constexpr uint32_t CP_INT_CNTL_RING0__IDLE_BITS = (1u << 18) | (1u << 19) | (1u << 20) | (1u << 21);
constexpr uint32_t CP_RB0_CNTL__RB_RPTR_WR_ENA = 1u << 31;
constexpr uint32_t CP_RB_DOORBELL_CONTROL__DOORBELL_EN = 1u << 30;
constexpr uint32_t GRBM_STATUS__CP_BUSY = 1u << 29, GRBM_STATUS__GUI_ACTIVE = 1u << 31;
constexpr uint32_t L1_TLB__ENABLE = 1u << 0, L1_TLB__FRAGMENT = 1u << 1, L1_TLB__ACCESS_MODE_MASK = 3u << 3,
                   L1_TLB__UNMAPPED_PASS_THRU = 1u << 5, L1_TLB__ADVANCED_DRIVER_MODEL = 1u << 6;
constexpr uint32_t VM_CONTEXT__ENABLE = 1u << 0;
constexpr uint32_t VM_L2_CNTL__ENABLE_L2_CACHE = 1u << 0;

// PM4 type-3 packets (vid.h)
constexpr uint32_t packet3(uint32_t op, uint32_t count) { return (3u << 30) | ((count & 0x3fff) << 16) | ((op & 0xff) << 8); }
enum : uint32_t {
    PACKET3_NOP = 0x10,
    PACKET3_CONTEXT_CONTROL = 0x28,
    PACKET3_WRITE_DATA = 0x37,
    PACKET3_EVENT_WRITE_EOP = 0x47,
    PACKET3_SET_UCONFIG_REG = 0x79,
    PACKET3_SET_UCONFIG_REG_START = 0xc000,
};
constexpr uint32_t WRITE_DATA_DST_SEL_MEMORY = 5u << 8, WR_CONFIRM = 1u << 20; // ENGINE_SEL 0 (ME)
constexpr uint32_t EOP_TC_WB_ACTION_EN = 1u << 15, EOP_TCL1_ACTION_EN = 1u << 16, EOP_TC_ACTION_EN = 1u << 17;
constexpr uint32_t CACHE_FLUSH_AND_INV_TS_EVENT = 0x14; // gfx_8_0_enum.h VGT_EVENT_TYPE
constexpr uint32_t event_index(uint32_t x) { return x << 8; }
constexpr uint32_t data_sel(uint32_t x) { return x << 29; }

// Layout of the area this tool claims, from the top of the VRAM aperture
// downwards so it stays clear of the scanout surface at 16 MiB.
constexpr uint64_t kAreaSize = 1u << 20;
constexpr uint32_t kRingBytes = 16u << 10; // 4096 dwords
constexpr uint64_t kRingOffset = 0;        // 256-byte aligned (CP_RB0_BASE is addr >> 8)
constexpr uint64_t kWritebackOffset = 64u << 10;
constexpr uint64_t kRptrSlot = 0, kWptrPollSlot = 8, kWriteDataSlot = 64, kFenceSlot = 128; // bytes into writeback
constexpr uint64_t kScratchPageOffset = 128u << 10; // MC_VM_SYSTEM_APERTURE_DEFAULT_ADDR target

struct Gpu {
    const Bus &bus;
    uint64_t fbStart = 0, fbEnd = 0; // MC addresses
    uint64_t area = 0;               // offset of our area in the BAR

    uint32_t rd(uint32_t reg) const { return bus.rd(bus.cookie, reg); }
    void wr(uint32_t reg, uint32_t v) const { bus.wr(bus.cookie, reg, v); }
    void mask(uint32_t reg, uint32_t clear, uint32_t set) const { wr(reg, (rd(reg) & ~clear) | set); }
    uint64_t mc(uint64_t offset) const { return fbStart + area + offset; }
    volatile uint32_t *cpu(uint64_t offset) const {
        return reinterpret_cast<volatile uint32_t *>(bus.vram + area + offset);
    }
    // VRAM writes go through the write-combining BAR and the HDP. Drain both
    // before the GPU may look (unaligned or wide stores to the BAR fault, so
    // only aligned 32-bit stores are used).
    void publish() const {
#if defined(__aarch64__)
        __asm__ volatile("dsb sy" ::: "memory");
#else
        __sync_synchronize();
#endif
        wr(mmHDP_MEM_COHERENCY_FLUSH_CNTL, 1);
        (void)rd(mmHDP_MEM_COHERENCY_FLUSH_CNTL);
    }
    // Before reading what the GPU wrote: drop stale lines in the HDP read cache
    // (vi_invalidate_hdp).
    void invalidate() const {
        wr(mmHDP_DEBUG0, 1);
        (void)rd(mmHDP_DEBUG0);
    }
};

void sleep_us(unsigned us) { usleep(us); }

uint64_t now_us() {
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return uint64_t(t.tv_sec) * 1000000u + uint64_t(t.tv_nsec) / 1000u;
}

// ---------------------------------------------------------------------------
// Firmware files (amdgpu_ucode.h: common_firmware_header, then
// gfx_firmware_header_v1_0 or rlc_firmware_header_v2_0)
// ---------------------------------------------------------------------------
struct Firmware {
    std::string name;
    std::vector<uint8_t> file;
    uint32_t version = 0, feature = 0;
    const uint8_t *ucode = nullptr;
    uint32_t dwords = 0;
};

uint32_t le32(const uint8_t *p) { return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24; }
uint16_t le16(const uint8_t *p) { return uint16_t(p[0] | p[1] << 8); }

bool load_firmware(const char *dir, const char *chip, const char *block, Firmware &fw) {
    fw.name = std::string(chip) + "_" + block + ".bin";
    const std::string path = std::string(dir) + "/" + fw.name;
    FILE *f = fopen(path.c_str(), "rb");
    if (!f) {
        fprintf(stderr, "cannot open %s: %s\n", path.c_str(), strerror(errno));
        return false;
    }
    uint8_t buf[4096];
    size_t n;
    while ((n = fread(buf, 1, sizeof buf, f)) > 0) fw.file.insert(fw.file.end(), buf, buf + n);
    fclose(f);
    const auto &d = fw.file;
    if (d.size() < 44) {
        fprintf(stderr, "%s: too short for a firmware header\n", fw.name.c_str());
        return false;
    }
    const uint32_t size = le32(&d[0]), ipMajor = le16(&d[12]);
    const uint32_t ucodeSize = le32(&d[20]), ucodeOffset = le32(&d[24]);
    fw.version = le32(&d[16]);
    fw.feature = le32(&d[32]); // ucode_feature_version, first field after the common header
    if (size != d.size() || ucodeOffset > d.size() || ucodeSize > d.size() - ucodeOffset || ucodeSize % 4) {
        fprintf(stderr, "%s: header sizes do not match the file (%zu bytes)\n", fw.name.c_str(), d.size());
        return false;
    }
    if (ipMajor != 8) {
        fprintf(stderr, "%s: built for IP version %u, not GFX8\n", fw.name.c_str(), ipMajor);
        return false;
    }
    fw.ucode = &d[ucodeOffset];
    fw.dwords = ucodeSize / 4;
    printf("  %-18s version 0x%x, feature %u, %u dwords\n", fw.name.c_str(), fw.version, fw.feature, fw.dwords);
    return true;
}

void upload(const Gpu &g, const Firmware &fw, uint32_t addrReg, uint32_t dataReg) {
    g.wr(addrReg, 0);
    for (uint32_t i = 0; i < fw.dwords; ++i) g.wr(dataReg, le32(fw.ucode + 4 * i));
    g.wr(addrReg, fw.version);
}

// ---------------------------------------------------------------------------
// Memory controller: VMID 0 with no page table, physical access to VRAM
// ---------------------------------------------------------------------------
void program_mc(const Gpu &g) {
    // gmc_v8_0_mc_program: the system aperture covers VRAM, and stray accesses
    // land on a scratch page in our area instead of address 0.
    g.wr(mmMC_VM_SYSTEM_APERTURE_LOW_ADDR, uint32_t(g.fbStart >> 12));
    g.wr(mmMC_VM_SYSTEM_APERTURE_HIGH_ADDR, uint32_t(g.fbEnd >> 12));
    g.wr(mmMC_VM_SYSTEM_APERTURE_DEFAULT_ADDR, uint32_t(g.mc(kScratchPageOffset) >> 12));
    // gmc_v8_0_gart_enable's L1 TLB setup (SYSTEM_ACCESS_MODE 3: addresses in
    // the system aperture are physical), without a GART: context 0 stays off.
    g.mask(mmMC_VM_MX_L1_TLB_CNTL, L1_TLB__ACCESS_MODE_MASK | L1_TLB__UNMAPPED_PASS_THRU,
           L1_TLB__ENABLE | L1_TLB__FRAGMENT | (3u << 3) | L1_TLB__ADVANCED_DRIVER_MODEL);
    if (!(g.rd(mmVM_L2_CNTL) & VM_L2_CNTL__ENABLE_L2_CACHE)) g.mask(mmVM_L2_CNTL, 0, VM_L2_CNTL__ENABLE_L2_CACHE);
    g.mask(mmVM_CONTEXT0_CNTL, VM_CONTEXT__ENABLE, 0);
    g.mask(mmVM_CONTEXT1_CNTL, VM_CONTEXT__ENABLE, 0);
}

// ---------------------------------------------------------------------------
// RLC and CP
// ---------------------------------------------------------------------------
bool wait_rlc_serdes(const Gpu &g) {
    for (int i = 0; i < 100000; ++i) {
        if (!g.rd(mmRLC_SERDES_CU_MASTER_BUSY) && !g.rd(mmRLC_SERDES_NONCU_MASTER_BUSY)) return true;
        sleep_us(1);
    }
    return false;
}

void rlc_resume(const Gpu &g, const Firmware &rlc) {
    g.mask(mmRLC_CNTL, RLC_CNTL__RLC_ENABLE_F32, 0);
    g.mask(mmCP_INT_CNTL_RING0, CP_INT_CNTL_RING0__IDLE_BITS, 0);
    if (!wait_rlc_serdes(g)) printf("  RLC serdes still busy after stop\n");
    g.mask(mmRLC_CGCG_CGLS_CTRL, RLC_CGCG_CGLS_CTRL__CGCG_EN | RLC_CGCG_CGLS_CTRL__CGLS_EN, 0);
    g.mask(mmRLC_CGCG_CGLS_CTRL_3D, 0x3, 0);
    g.wr(mmRLC_PG_CNTL, 0);
    g.mask(mmGRBM_SOFT_RESET, 0, GRBM_SOFT_RESET__SOFT_RESET_RLC);
    sleep_us(50);
    g.mask(mmGRBM_SOFT_RESET, GRBM_SOFT_RESET__SOFT_RESET_RLC, 0);
    sleep_us(50);
    upload(g, rlc, mmRLC_GPM_UCODE_ADDR, mmRLC_GPM_UCODE_DATA);
    g.mask(mmRLC_CNTL, 0, RLC_CNTL__RLC_ENABLE_F32);
    sleep_us(50);
}

void cp_gfx_halt(const Gpu &g, bool halt) {
    const uint32_t bits = CP_ME_CNTL__CE_HALT | CP_ME_CNTL__PFP_HALT | CP_ME_CNTL__ME_HALT;
    g.mask(mmCP_ME_CNTL, bits, halt ? bits : 0);
    sleep_us(50);
}

struct Ring {
    const Gpu &g;
    uint32_t wptr = 0; // dwords
    static constexpr uint32_t kMask = kRingBytes / 4 - 1;
    void emit(uint32_t v) {
        *g.cpu(kRingOffset + 4u * (wptr & kMask)) = v;
        ++wptr;
    }
    void commit() {
        while (wptr & 7) emit(packet3(PACKET3_NOP, 0x3fff)); // amdgpu pads to 8 dwords (type-3 NOP, no body)
        g.publish();
        g.wr(mmCP_RB0_WPTR, wptr & kMask);
        (void)g.rd(mmCP_RB0_WPTR);
    }
};

// gfx_v8_0_cp_gfx_resume + gfx_v8_0_cp_gfx_start, minus the clear-state buffer.
void cp_gfx_resume(const Gpu &g, Ring &ring) {
    for (uint32_t i = 0; i < kRingBytes / 4; ++i) *g.cpu(kRingOffset + 4u * i) = packet3(PACKET3_NOP, 0x3fff);
    for (uint32_t i = 0; i < 64; ++i) *g.cpu(kWritebackOffset + 4u * i) = 0;
    g.publish();

    g.wr(mmCP_RB_WPTR_DELAY, 0);
    g.wr(mmCP_RB_VMID, 0);
    const uint32_t bufsz = 11; // order_base_2(16 KiB / 8)
    const uint32_t cntl = bufsz | (bufsz - 2) << 8 | 3u << 15 /* MTYPE UC */ | 1u << 22 /* MIN_IB_AVAILSZ */;
    g.wr(mmCP_RB0_CNTL, cntl | CP_RB0_CNTL__RB_RPTR_WR_ENA);
    g.wr(mmCP_RB0_WPTR, 0);
    const uint64_t rptr = g.mc(kWritebackOffset + kRptrSlot), poll = g.mc(kWritebackOffset + kWptrPollSlot);
    g.wr(mmCP_RB0_RPTR_ADDR, uint32_t(rptr));
    g.wr(mmCP_RB0_RPTR_ADDR_HI, uint32_t(rptr >> 32) & 0xff);
    g.wr(mmCP_RB_WPTR_POLL_ADDR_LO, uint32_t(poll));
    g.wr(mmCP_RB_WPTR_POLL_ADDR_HI, uint32_t(poll >> 32));
    sleep_us(1000);
    g.wr(mmCP_RB0_CNTL, cntl);
    const uint64_t base = g.mc(kRingOffset) >> 8;
    g.wr(mmCP_RB0_BASE, uint32_t(base));
    g.wr(mmCP_RB0_BASE_HI, uint32_t(base >> 32));
    g.mask(mmCP_RB_DOORBELL_CONTROL, CP_RB_DOORBELL_CONTROL__DOORBELL_EN, 0);

    g.wr(mmCP_MAX_CONTEXT, 7); // max_hw_contexts (8) - 1
    g.wr(mmCP_ENDIAN_SWAP, 0);
    g.wr(mmCP_DEVICE_ID, 1);
    cp_gfx_halt(g, false);

    ring.wptr = 0;
    ring.emit(packet3(PACKET3_CONTEXT_CONTROL, 1));
    ring.emit(0x80000000);
    ring.emit(0x80000000);
    ring.commit();
}

// ---------------------------------------------------------------------------
// Diagnostics
// ---------------------------------------------------------------------------
void dump_cp(const Gpu &g) {
    printf("  GRBM_STATUS 0x%08x GRBM_STATUS2 0x%08x SRBM_STATUS 0x%08x\n", g.rd(mmGRBM_STATUS), g.rd(mmGRBM_STATUS2),
           g.rd(mmSRBM_STATUS));
    printf("  CP_ME_CNTL 0x%08x CP_MEC_CNTL 0x%08x CP_STAT 0x%08x CP_BUSY_STAT 0x%08x CP_CPF_STATUS 0x%08x\n",
           g.rd(mmCP_ME_CNTL), g.rd(mmCP_MEC_CNTL), g.rd(mmCP_STAT), g.rd(mmCP_BUSY_STAT), g.rd(mmCP_CPF_STATUS));
    printf("  CP_STALLED_STAT1/2/3 0x%08x 0x%08x 0x%08x\n", g.rd(mmCP_STALLED_STAT1), g.rd(mmCP_STALLED_STAT2),
           g.rd(mmCP_STALLED_STAT3));
    printf("  CP_ME_HEADER_DUMP 0x%08x CP_PFP_HEADER_DUMP 0x%08x\n", g.rd(mmCP_ME_HEADER_DUMP),
           g.rd(mmCP_PFP_HEADER_DUMP));
    printf("  CP_RB0_CNTL 0x%08x BASE 0x%08x_%08x RPTR 0x%x WPTR 0x%x\n", g.rd(mmCP_RB0_CNTL), g.rd(mmCP_RB0_BASE_HI),
           g.rd(mmCP_RB0_BASE), g.rd(mmCP_RB0_RPTR), g.rd(mmCP_RB0_WPTR));
    printf("  RLC_CNTL 0x%08x RLC_STAT 0x%08x RLC_PG_CNTL 0x%08x RLC_CGCG_CGLS_CTRL 0x%08x\n", g.rd(mmRLC_CNTL),
           g.rd(mmRLC_STAT), g.rd(mmRLC_PG_CNTL), g.rd(mmRLC_CGCG_CGLS_CTRL));
}

void dump_mc(const Gpu &g) {
    printf("  MC_VM_FB_LOCATION 0x%08x (VRAM at MC 0x%llx-0x%llx) MC_VM_FB_OFFSET 0x%08x\n", g.rd(mmMC_VM_FB_LOCATION),
           (unsigned long long)g.fbStart, (unsigned long long)g.fbEnd, g.rd(mmMC_VM_FB_OFFSET));
    printf("  SYSTEM_APERTURE low 0x%08x high 0x%08x default 0x%08x\n", g.rd(mmMC_VM_SYSTEM_APERTURE_LOW_ADDR),
           g.rd(mmMC_VM_SYSTEM_APERTURE_HIGH_ADDR), g.rd(mmMC_VM_SYSTEM_APERTURE_DEFAULT_ADDR));
    printf("  AGP base 0x%08x bot 0x%08x top 0x%08x  HDP_NONSURFACE_BASE 0x%08x BIF_FB_EN 0x%x\n",
           g.rd(mmMC_VM_AGP_BASE), g.rd(mmMC_VM_AGP_BOT), g.rd(mmMC_VM_AGP_TOP), g.rd(mmHDP_NONSURFACE_BASE),
           g.rd(mmBIF_FB_EN));
    printf("  MC_VM_MX_L1_TLB_CNTL 0x%08x VM_L2_CNTL 0x%08x/0x%08x/0x%08x VM_CONTEXT0/1_CNTL 0x%08x 0x%08x\n",
           g.rd(mmMC_VM_MX_L1_TLB_CNTL), g.rd(mmVM_L2_CNTL), g.rd(mmVM_L2_CNTL2), g.rd(mmVM_L2_CNTL3),
           g.rd(mmVM_CONTEXT0_CNTL), g.rd(mmVM_CONTEXT1_CNTL));
}

bool init_layout(Gpu &g) {
    const uint32_t loc = g.rd(mmMC_VM_FB_LOCATION);
    g.fbStart = uint64_t(loc & 0xffff) << 24;
    g.fbEnd = (uint64_t(loc >> 16) << 24) | 0xffffff;
    if (g.bus.vramSize < (32u << 20)) {
        fprintf(stderr, "VRAM aperture too small (%llu MiB)\n", (unsigned long long)g.bus.vramSize >> 20);
        return false;
    }
    g.area = g.bus.vramSize - kAreaSize;
    return true;
}

// Polls a VRAM dword (or register) until it equals `want`.
template <typename Read> bool poll(Read read, uint32_t want, uint32_t &got, unsigned timeoutUs = 100000) {
    const uint64_t end = now_us() + timeoutUs;
    do {
        got = read();
        if (got == want) return true;
        sleep_us(10);
    } while (now_us() < end);
    return false;
}

} // namespace

void gfx_status(const Bus &bus) {
    Gpu g{bus};
    if (!init_layout(g)) return;
    printf("Memory controller:\n");
    dump_mc(g);
    printf("Graphics engine:\n");
    dump_cp(g);
}

int gfx_ring_test(const Bus &bus, const char *fwDir, const char *chip) {
    Gpu g{bus};
    if (!init_layout(g)) return 1;

    printf("Firmware from %s:\n", fwDir);
    Firmware rlc, pfp, ce, me;
    if (!load_firmware(fwDir, chip, "rlc", rlc) || !load_firmware(fwDir, chip, "pfp", pfp) ||
        !load_firmware(fwDir, chip, "ce", ce) || !load_firmware(fwDir, chip, "me", me))
        return 1;

    printf("Before:\n");
    dump_mc(g);
    dump_cp(g);
    printf("GPU work area: BAR offset 0x%llx, MC 0x%llx\n", (unsigned long long)g.area,
           (unsigned long long)g.mc(0));

    // 1. VRAM sanity through the BAR, at the addresses the CP will use.
    *g.cpu(kWritebackOffset + kFenceSlot) = 0x12345678;
    g.publish();
    g.invalidate();
    if (*g.cpu(kWritebackOffset + kFenceSlot) != 0x12345678) {
        fprintf(stderr, "VRAM read-back through the BAR failed\n");
        return 1;
    }

    printf("Programming the memory controller (VMID 0, no page table)\n");
    program_mc(g);
    printf("Loading RLC microcode and starting the RLC\n");
    rlc_resume(g, rlc);
    printf("Halting the CP and loading PFP, CE and ME microcode\n");
    cp_gfx_halt(g, true);
    g.wr(mmCP_MEC_CNTL, CP_MEC_CNTL__ME1_HALT | CP_MEC_CNTL__ME2_HALT); // compute stays halted for now
    upload(g, pfp, mmCP_PFP_UCODE_ADDR, mmCP_PFP_UCODE_DATA);
    upload(g, ce, mmCP_CE_UCODE_ADDR, mmCP_CE_UCODE_DATA);
    upload(g, me, mmCP_ME_RAM_WADDR, mmCP_ME_RAM_DATA);

    printf("Starting the GFX ring\n");
    Ring ring{g};
    cp_gfx_resume(g, ring);
    uint32_t got = 0;
    const bool started = poll([&] { return g.rd(mmCP_RB0_RPTR); }, ring.wptr & Ring::kMask, got);
    printf("  CP read pointer %s (0x%x of 0x%x)\n", started ? "caught up" : "did NOT advance", got,
           ring.wptr & Ring::kMask);
    if (!started) {
        dump_cp(g);
        return 1;
    }

    int failures = 0;

    // 2. gfx_v8_0_ring_test_ring: SET_UCONFIG_REG writes a scratch register.
    g.wr(mmSCRATCH_REG0, 0xCAFEDEAD);
    ring.emit(packet3(PACKET3_SET_UCONFIG_REG, 1));
    ring.emit(uint32_t(mmSCRATCH_REG0) - uint32_t(PACKET3_SET_UCONFIG_REG_START));
    ring.emit(0xDEADBEEF);
    ring.commit();
    bool ok = poll([&] { return g.rd(mmSCRATCH_REG0); }, 0xDEADBEEF, got);
    printf("Test 1, scratch register write: %s (SCRATCH_REG0 = 0x%08x)\n", ok ? "PASS" : "FAIL", got);
    failures += !ok;

    // 3. WRITE_DATA to VRAM (the shape of gfx_v8_0_ring_emit_fence_compute).
    const uint64_t wd = g.mc(kWritebackOffset + kWriteDataSlot);
    ring.emit(packet3(PACKET3_WRITE_DATA, 3));
    ring.emit(WRITE_DATA_DST_SEL_MEMORY | WR_CONFIRM);
    ring.emit(uint32_t(wd));
    ring.emit(uint32_t(wd >> 32));
    ring.emit(0x0DDBA11);
    ring.commit();
    ok = poll(
        [&] {
            g.invalidate();
            return *g.cpu(kWritebackOffset + kWriteDataSlot);
        },
        0x0DDBA11, got);
    printf("Test 2, WRITE_DATA to VRAM: %s (0x%08x)\n", ok ? "PASS" : "FAIL", got);
    failures += !ok;

    // 4. End-of-pipe fence with cache flush (gfx_v8_0_ring_emit_fence_gfx).
    const uint64_t fence = g.mc(kWritebackOffset + kFenceSlot);
    const uint32_t seq = 0x5EC00001;
    ring.emit(packet3(PACKET3_EVENT_WRITE_EOP, 4));
    ring.emit(EOP_TCL1_ACTION_EN | EOP_TC_ACTION_EN | EOP_TC_WB_ACTION_EN | CACHE_FLUSH_AND_INV_TS_EVENT |
              event_index(5));
    ring.emit(uint32_t(fence) & 0xfffffffc);
    ring.emit((uint32_t(fence >> 32) & 0xffff) | data_sel(1));
    ring.emit(seq);
    ring.emit(0);
    ring.commit();
    ok = poll(
        [&] {
            g.invalidate();
            return *g.cpu(kWritebackOffset + kFenceSlot);
        },
        seq, got);
    printf("Test 3, end-of-pipe fence: %s (0x%08x)\n", ok ? "PASS" : "FAIL", got);
    failures += !ok;

    g.invalidate();
    printf("Read pointer write-back in VRAM: 0x%x (register 0x%x)\n", *g.cpu(kWritebackOffset + kRptrSlot),
           g.rd(mmCP_RB0_RPTR));
    if (failures) {
        printf("After:\n");
        dump_cp(g);
    }
    const uint32_t grbm = g.rd(mmGRBM_STATUS);
    printf("GRBM_STATUS 0x%08x (%s)\n", grbm,
           grbm & (GRBM_STATUS__GUI_ACTIVE | GRBM_STATUS__CP_BUSY) ? "still busy" : "idle");
    printf(failures ? "%d of 3 ring tests failed\n" : "All ring tests passed: the command processor is running.\n",
           failures);
    return failures ? 1 : 0;
}

} // namespace pectin::amdgpu

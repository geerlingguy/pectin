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
 * Polaris rejects that direct path on this card (the microcode RAM reads
 * back as noise), so the default is the SMU path Linux uses today:
 * drivers/gpu/drm/amd/pm/powerplay/smumgr/smu7_smumgr.c and polaris10_smumgr.c
 * (smu7_upload_smu_firmware_image, polaris10_start_smu_in_*_mode,
 * smu7_request_smu_load_fw, smu7_check_fw_load_finish), amdgpu_cgs.c
 * (amdgpu_cgs_get_firmware_info) and amdgpu_ucode.c (image layout,
 * amdgpu_ucode_patch_jt) at v6.12; registers from smu_7_1_3_d.h and
 * _sh_mask.h, messages from smu7_ppsmc.h, the TOC from smu_ucode_xfer_vi.h,
 * firmware header and soft-register offsets from smu74.h.
 *
 * Differences from Linux, all to keep the GPU inside its own VRAM:
 *  - The ring, the read-pointer write-back and the fences live in the VRAM
 *    BAR, not in system memory, and VMID 0 runs without a page table.
 *  - No clear-state buffer or power gating: enough for
 *    the CP to fetch and execute packets, not yet for draws.
 *  - Completion is polled; no interrupts.
 */
#include "gfx8.hpp"
#include "pm/pectin_pm.h"
#include "paco.h"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <initializer_list>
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
    mmVM_CONTEXT0_CNTL2 = 0x50c,
    mmVM_INVALIDATE_REQUEST = 0x51e,
    mmVM_CONTEXT0_PROTECTION_FAULT_DEFAULT_ADDR = 0x546,
    mmVM_CONTEXT0_PAGE_TABLE_BASE_ADDR = 0x54f,
    mmVM_CONTEXT0_PAGE_TABLE_START_ADDR = 0x557,
    mmVM_CONTEXT0_PAGE_TABLE_END_ADDR = 0x55f,
    mmVM_L2_CNTL4 = 0x578,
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
    mmSMC_IND_ACCESS_CNTL = 0x92,
    mmSMC_MESSAGE_0 = 0x94,
    mmSMC_RESP_0 = 0x95,
    mmSMC_MSG_ARG_0 = 0xa4,
    mmSMC_IND_INDEX_11 = 0x1ac,
    mmSMC_IND_DATA_11 = 0x1ad,
    mmSRBM_STATUS = 0x394,
    mmSRBM_SOFT_RESET = 0x398,
    mmGMCON_DEBUG = 0xd5f,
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
    mmSH_MEM_BASES = 0x230a,
    mmSH_MEM_APE1_BASE = 0x230b,
    mmSH_MEM_APE1_LIMIT = 0x230c,
    mmSH_MEM_CONFIG = 0x230d,
    mmSH_STATIC_MEM_CONFIG = 0x2581,
    mmGB_ADDR_CONFIG = 0x263e,
    mmGRBM_STATUS_SE0 = 0x2005,
    mmGRBM_STATUS_SE1 = 0x2006,
    mmGRBM_GFX_INDEX = 0xc200,
    mmCC_GC_SHADER_ARRAY_CONFIG = 0x226f,
    mmGC_USER_SHADER_ARRAY_CONFIG = 0x2270,
    mmRLC_PG_ALWAYS_ON_CU_MASK = 0xec53,
    mmSPI_ARB_PRIORITY = 0x31c0,
    mmSQ_IND_INDEX = 0x2378,
    mmSQ_IND_DATA = 0x2379,
    mmSQ_CMD = 0x237b,
    // golden_settings_polaris1x_a11 / polaris1x_golden_common_all
    mmCB_HW_CONTROL = 0x2684,
    mmCB_HW_CONTROL_2 = 0x2686,
    mmCB_HW_CONTROL_3 = 0x2683,
    mmDB_DEBUG2 = 0x260d,
    mmPA_SC_ENHANCE = 0x22fc,
    mmPA_SC_LINE_STIPPLE_STATE = 0xc281,
    mmPA_SC_RASTER_CONFIG_1 = 0xa0d5,
    mmSQ_CONFIG = 0x2300,
    mmSQC_CONFIG = 0x2301,
    mmTA_CNTL_AUX = 0x2542,
    mmTCC_CTRL = 0x2b80,
    mmTCC_EXE_DISABLE = 0x2b84,
    mmTCP_CNTL = 0x2b02,
    mmTCP_ADDR_CONFIG = 0x2b05,
    mmTCP_CHAN_STEER_HI = 0x2b04,
    mmTCP_CHAN_STEER_LO = 0x2b03,
    mmVGT_RESET_DEBUG = 0x2232,
    mmSPI_RESOURCE_RESERVE_CU_0 = 0x31dc,
    mmSPI_RESOURCE_RESERVE_CU_1 = 0x31dd,
    mmSPI_RESOURCE_RESERVE_EN_CU_0 = 0x31e6,
    mmSPI_RESOURCE_RESERVE_EN_CU_1 = 0x31e7,
    mmCOMPUTE_START_X = 0x2e04,
    mmCOMPUTE_PGM_LO = 0x2e0c,
    mmCOMPUTE_PGM_RSRC1 = 0x2e12,
    mmCOMPUTE_RESOURCE_LIMITS = 0x2e15,
    mmCOMPUTE_STATIC_THREAD_MGMT_SE0 = 0x2e16,
    mmCOMPUTE_STATIC_THREAD_MGMT_SE1 = 0x2e17,
    mmCOMPUTE_STATIC_THREAD_MGMT_SE2 = 0x2e19,
    mmCOMPUTE_STATIC_THREAD_MGMT_SE3 = 0x2e1a,
    mmCOMPUTE_USER_DATA_0 = 0x2e40,
    mmSRBM_GFX_CNTL = 0x391,
    mmPA_SC_RASTER_CONFIG = 0xa0d4,
    mmSCRATCH_REG0 = 0xc040,
    mmSCRATCH_REG1 = 0xc041,
    mmRLC_CNTL = 0xec00,
    mmRLC_STAT = 0xec04,
    mmRLC_PG_CNTL = 0xec43,
    mmRLC_CGCG_CGLS_CTRL = 0xec49,
    mmRLC_SERDES_CU_MASTER_BUSY = 0xec61,
    mmRLC_SERDES_NONCU_MASTER_BUSY = 0xec62,
    mmRLC_CGCG_CGLS_CTRL_3D = 0xec9d,
    mmCP_PFP_UCODE_ADDR = 0xf814,
    mmCP_PFP_UCODE_DATA = 0xf815,
    mmCP_ME_RAM_WADDR = 0xf816, // also CP_ME_RAM_RADDR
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
constexpr uint32_t GRBM_SOFT_RESET__CP_ALL = 1u << 0 | 1u << 16 | 1u << 17 | 1u << 18 | 1u << 19; // CP, GFX, CPF, CPC, CPG
constexpr uint32_t SRBM_SOFT_RESET__SOFT_RESET_GRBM = 1u << 8;
constexpr uint32_t GMCON_DEBUG__GFX_STALL = 1u << 0, GMCON_DEBUG__GFX_CLEAR = 1u << 1;
constexpr uint32_t PREAMBLE_BEGIN_CLEAR_STATE = 2u << 28, PREAMBLE_END_CLEAR_STATE = 3u << 28;
constexpr uint32_t CE_PARTITION_BASE = 3;
constexpr uint32_t RLC_CGCG_CGLS_CTRL__CGCG_EN = 1u << 0, RLC_CGCG_CGLS_CTRL__CGLS_EN = 1u << 1;
constexpr uint32_t CP_INT_CNTL_RING0__IDLE_BITS = (1u << 18) | (1u << 19) | (1u << 20) | (1u << 21);
constexpr uint32_t CP_RB0_CNTL__RB_RPTR_WR_ENA = 1u << 31;
constexpr uint32_t CP_RB_DOORBELL_CONTROL__DOORBELL_EN = 1u << 30;
constexpr uint32_t GRBM_STATUS__CP_BUSY = 1u << 29, GRBM_STATUS__GUI_ACTIVE = 1u << 31;
constexpr uint32_t L1_TLB__ENABLE = 1u << 0, L1_TLB__FRAGMENT = 1u << 1, L1_TLB__ACCESS_MODE_MASK = 3u << 3,
                   L1_TLB__UNMAPPED_PASS_THRU = 1u << 5, L1_TLB__ADVANCED_DRIVER_MODEL = 1u << 6;
constexpr uint32_t VM_CONTEXT__ENABLE = 1u << 0;
constexpr uint32_t VM_L2_CNTL__ENABLE_L2_CACHE = 1u << 0;
constexpr uint32_t GRBM_GFX_INDEX_BROADCAST = 0xe0000000; // SE, SH and instance broadcast
constexpr uint32_t SQ_IND_INDEX__AUTO_INCR = 1u << 12, SQ_IND_INDEX__FORCE_READ = 1u << 13;
constexpr uint32_t ixSQ_WAVE_STATUS = 0x12, ixSQ_WAVE_TRAPSTS = 0x13, ixSQ_WAVE_HW_ID = 0x14, ixSQ_WAVE_IB_STS = 0x17,
                   ixSQ_WAVE_PC_LO = 0x18, ixSQ_WAVE_PC_HI = 0x19, ixSQ_WAVE_SGPRS = 0x200;
constexpr uint32_t SQ_WAVE_STATUS__VALID = 1u << 16;

// SMC indirect registers (smu_7_1_3_d.h) and fields
enum : uint32_t {
    ixSMC_SYSCON_RESET_CNTL = 0x80000000,
    ixSMC_SYSCON_CLOCK_CNTL_0 = 0x80000004,
    ixSMC_PC_C = 0x80000370,
    ixRCU_UC_EVENTS = 0xc0000004,
    ixSMU_STATUS = 0xe0003088,
    ixSMU_FIRMWARE = 0xe00030a4,
    ixFIRMWARE_FLAGS = 0x3f000,
};
constexpr uint32_t SMC_IND_ACCESS_CNTL__AUTO_INCREMENT_IND_11 = 0x800;
constexpr uint32_t RCU_UC_EVENTS__boot_seq_done = 0x80, RCU_UC_EVENTS__INTERRUPTS_ENABLED = 0x10000;
constexpr uint32_t SMU_STATUS__SMU_DONE = 0x1, SMU_STATUS__SMU_PASS = 0x2;
constexpr uint32_t SMU_FIRMWARE__SMU_MODE = 0x10000, SMU_FIRMWARE__SMU_SEL = 0x20000;
constexpr uint32_t FIRMWARE_FLAGS__INTERRUPTS_ENABLED = 0x1;
constexpr uint32_t kSmcRamSize = 0x20000, kSmcFirmwareHeader = 0x20000; // SMU7_SMC_SIZE, SMU7_FIRMWARE_HEADER_LOCATION
constexpr uint32_t kSmuHeaderSoftRegisters = 48;     // offsetof(SMU74_Firmware_Header, SoftRegisters)
constexpr uint32_t kSoftRegsUcodeLoadStatus = 108;   // offsetof(SMU74_SoftRegisters, UcodeLoadStatus)
enum : uint16_t { // smu7_ppsmc.h
    PPSMC_MSG_Test = 0x100,
    PPSMC_MSG_DRV_DRAM_ADDR_HI = 0x250,
    PPSMC_MSG_DRV_DRAM_ADDR_LO = 0x251,
    PPSMC_MSG_SMU_DRAM_ADDR_HI = 0x252,
    PPSMC_MSG_SMU_DRAM_ADDR_LO = 0x253,
    PPSMC_MSG_LoadUcodes = 0x254,
};
enum : uint16_t { // smu_ucode_xfer_vi.h UCODE_ID_*
    UCODE_ID_CP_CE = 3,
    UCODE_ID_CP_PFP = 4,
    UCODE_ID_CP_ME = 5,
    UCODE_ID_CP_MEC = 6,
    UCODE_ID_CP_MEC_JT1 = 7,
    UCODE_ID_CP_MEC_JT2 = 8,
    UCODE_ID_RLC_G = 10,
};
constexpr uint32_t ucode_mask(uint16_t id) { return 1u << id; }

// PM4 type-3 packets (vid.h)
constexpr uint32_t packet3(uint32_t op, uint32_t count) { return (3u << 30) | ((count & 0x3fff) << 16) | ((op & 0xff) << 8); }
enum : uint32_t {
    PACKET3_NOP = 0x10,
    PACKET3_SET_BASE = 0x11,
    PACKET3_CLEAR_STATE = 0x12,
    PACKET3_PREAMBLE_CNTL = 0x4a,
    PACKET3_SET_CONTEXT_REG = 0x69,
    PACKET3_SET_CONTEXT_REG_START = 0xa000,
    PACKET3_CONTEXT_CONTROL = 0x28,
    PACKET3_WRITE_DATA = 0x37,
    PACKET3_EVENT_WRITE_EOP = 0x47,
    PACKET3_SET_UCONFIG_REG = 0x79,
    PACKET3_DISPATCH_DIRECT = 0x15,
    PACKET3_SURFACE_SYNC = 0x43,
    PACKET3_COPY_DATA = 0x40,
    PACKET3_SET_SH_REG = 0x76,
    PACKET3_SET_SH_REG_START = 0x2c00,
    PACKET3_SET_UCONFIG_REG_START = 0xc000,
};
// Compute packets on the GFX ring carry SHADER_TYPE = 1 (vid.h PACKET3_COMPUTE).
constexpr uint32_t packet3_compute(uint32_t op, uint32_t count) { return packet3(op, count) | 1u << 1; }
constexpr uint32_t COHER_TC_WB_ACTION_ENA = 1u << 18, COHER_TCL1_ACTION_ENA = 1u << 22, COHER_TC_ACTION_ENA = 1u << 23, COHER_SH_KCACHE_ACTION_ENA = 1u << 27,
                   COHER_SH_ICACHE_ACTION_ENA = 1u << 29;
constexpr uint32_t SQC_CONFIG_PER_VMID_INV_DISABLE = 1u << 11;
constexpr uint32_t MTYPE_NC = 1, MTYPE_CC = 2, MTYPE_UC = 3, SH_MEM_ALIGNMENT_MODE_UNALIGNED = 3; // gfx_8_0_enum.h
constexpr uint32_t WRITE_DATA_DST_SEL_MEMORY = 5u << 8, WR_CONFIRM = 1u << 20; // ENGINE_SEL 0 (ME)
constexpr uint32_t EOP_TC_WB_ACTION_EN = 1u << 15, EOP_TCL1_ACTION_EN = 1u << 16, EOP_TC_ACTION_EN = 1u << 17;
constexpr uint32_t CACHE_FLUSH_AND_INV_TS_EVENT = 0x14; // gfx_8_0_enum.h VGT_EVENT_TYPE
constexpr uint32_t event_index(uint32_t x) { return x << 8; }
constexpr uint32_t data_sel(uint32_t x) { return x << 29; }

// Layout of the area this tool claims, from the top of the VRAM aperture
// downwards so it stays clear of the scanout surface at 16 MiB.
constexpr uint64_t kAreaSize = 4u << 20;
constexpr uint32_t kRingBytes = 16u << 10; // 4096 dwords
constexpr uint64_t kRingOffset = 0;        // 256-byte aligned (CP_RB0_BASE is addr >> 8)
constexpr uint64_t kWritebackOffset = 64u << 10;
constexpr uint64_t kRptrSlot = 0, kWptrPollSlot = 8, kWriteDataSlot = 64, kFenceSlot = 128,
                   kKernelFenceSlot = 192; // bytes into writeback; the last is PectinPolarisAccelerator's
constexpr uint64_t kScratchPageOffset = 128u << 10; // MC_VM_SYSTEM_APERTURE_DEFAULT_ADDR target
constexpr uint64_t kShaderOffset = 256u << 10;      // 256-byte aligned (COMPUTE_PGM_LO is addr >> 8)
constexpr uint64_t kOutputOffset = 512u << 10;
constexpr uint32_t kGroups = 16, kGroupSize = 64;
constexpr uint64_t kTocOffset = 1u << 20;                 // SMU_DRAMData_TOC (header_buffer)
constexpr uint64_t kImagesOffset = kTocOffset + (64u << 10); // microcode images, 4 KiB aligned
constexpr uint64_t kSmuBufferOffset = 2u << 20;           // SMU scratch (smu_buffer, 200 pages)
constexpr uint32_t kSmuBufferSize = 200u * 4096u;
// GART (VM context 0 page table): 8-byte PTEs mapping kGartPages system pages at kGartMc. The
// kernel's accelerator fills entries for host memory it gives clients (HOSTALLOC).
constexpr uint64_t kGartTableOffset = 3u << 20;
constexpr uint32_t kGartPages = 64u << 10;             // 256 MiB, a 512 KiB table
static_assert(kGartTableOffset + kGartPages * 8ull <= kAreaSize, "GART table outside the area");
constexpr uint32_t kPage = 4096;

// Test 4's compute shader, GCN 3 (gfx803). Each lane stores 0xC0DE0000 | its
// global id into the buffer whose address arrives in user SGPRs s[0:1] with a
// buffer instruction, and 0xF1A70000 | id 64 KiB further on with a FLAT store
// (what ACO emits for global memory). s2 is the workgroup id, v0 the lane's id
// within the group. Assembled with `llvm-mc -arch=amdgcn -mcpu=gfx803`:
//   s_mov_b32 s4, s0                         ; buffer resource s[4:7]: base
//   s_and_b32 s5, s1, 0xffff                 ;   base high bits, stride 0
//   s_mov_b32 s6, -1                         ;   num_records
//   s_mov_b32 s7, 0x27fac                    ;   dst_sel xyzw, FLOAT/32 format
//   s_lshl_b32 s8, s2, 6                     ; group * 64
//   v_add_u32 v3, vcc, s8, v0                ; global id
//   v_lshlrev_b32 v1, 2, v3                  ; byte offset
//   v_or_b32 v2, 0xc0de0000, v3
//   buffer_store_dword v2, v1, s[4:7], 0 offen
//   s_add_u32 s10, s0, 0x10000               ; second buffer, 64 KiB on
//   s_addc_u32 s11, s1, 0
//   v_mov_b32 v5, s11
//   v_add_u32 v4, vcc, s10, v1
//   v_addc_u32 v5, vcc, v5, 0, vcc
//   v_or_b32 v6, 0xf1a70000, v3
//   flat_store_dword v[4:5], v6
//   s_waitcnt vmcnt(0) lgkmcnt(0)
//   s_endpgm
constexpr uint8_t kStoreIdShader[] = {
    0x00, 0x00, 0x84, 0xbe, 0x01, 0xff, 0x05, 0x86, 0xff, 0xff, 0x00, 0x00, 0xc1, 0x00, 0x86, 0xbe,
    0xff, 0x00, 0x87, 0xbe, 0xac, 0x7f, 0x02, 0x00, 0x02, 0x86, 0x08, 0x8e, 0x08, 0x00, 0x06, 0x32,
    0x82, 0x06, 0x02, 0x24, 0xff, 0x06, 0x04, 0x28, 0x00, 0x00, 0xde, 0xc0, 0x00, 0x10, 0x70, 0xe0,
    0x01, 0x02, 0x01, 0x80, 0x00, 0xff, 0x0a, 0x80, 0x00, 0x00, 0x01, 0x00, 0x01, 0x80, 0x0b, 0x82,
    0x0b, 0x02, 0x0a, 0x7e, 0x0a, 0x02, 0x08, 0x32, 0x05, 0x6a, 0x1c, 0xd1, 0x05, 0x01, 0xa9, 0x01,
    0xff, 0x06, 0x0c, 0x28, 0x00, 0x00, 0xa7, 0xf1, 0x00, 0x00, 0x70, 0xdc, 0x04, 0x06, 0x00, 0x00,
    0x70, 0x00, 0x8c, 0xbf, 0x00, 0x00, 0x81, 0xbf,
};
constexpr uint32_t kBufferTag = 0xC0DE0000, kFlatTag = 0xF1A70000, kFlatOutputOffset = 64u << 10;
// The wave probe's shader spins forever (s_branch -1; s_endpgm) so its waves
// can be found with SQ_IND_INDEX and then killed with SQ_CMD.
constexpr uint8_t kSpinShader[] = {0xff, 0xff, 0x82, 0xbf, 0x00, 0x00, 0x81, 0xbf};
constexpr uint64_t kSpinShaderOffset = kShaderOffset + 4096;
static_assert(sizeof kStoreIdShader % 4 == 0);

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
        if (!bus.wr) return; // a kernel client: SUBMIT flushes the HDP
        wr(mmHDP_MEM_COHERENCY_FLUSH_CNTL, 1);
        (void)rd(mmHDP_MEM_COHERENCY_FLUSH_CNTL);
    }
    // Before reading what the GPU wrote: drop stale lines in the HDP read cache
    // (vi_invalidate_hdp).
    void invalidate() const {
        if (!bus.wr) return; // a kernel client: WAIT invalidates the HDP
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

// ---------------------------------------------------------------------------
// Firmware files (amdgpu_ucode.h: common_firmware_header, then
// gfx_firmware_header_v1_0 or rlc_firmware_header_v2_0)
// ---------------------------------------------------------------------------
struct Firmware {
    std::string name;
    std::vector<uint8_t> file;
    uint32_t version = 0, feature = 0;
    uint32_t jtOffset = 0, jtSize = 0; // gfx_firmware_header_v1_0 (dwords); SMC: ucode_start_addr in jtOffset
    const uint8_t *ucode = nullptr;
    uint32_t dwords = 0;
};

uint32_t le32(const uint8_t *p) { return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24; }
uint16_t le16(const uint8_t *p) { return uint16_t(p[0] | p[1] << 8); }

bool load_firmware(const char *dir, const char *chip, const char *block, Firmware &fw, bool quiet = false) {
    fw.name = std::string(chip) + "_" + block + ".bin";
    const std::string path = std::string(dir) + "/" + fw.name;
    FILE *f = fopen(path.c_str(), "rb");
    if (!f) {
        if (!quiet) fprintf(stderr, "cannot open %s: %s\n", path.c_str(), strerror(errno));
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
    fw.jtOffset = le32(&d[36]);
    fw.jtSize = d.size() >= 48 ? le32(&d[40]) : 0;
    if (size != d.size() || ucodeOffset > d.size() || ucodeSize > d.size() - ucodeOffset || ucodeSize % 4) {
        fprintf(stderr, "%s: header sizes do not match the file (%zu bytes)\n", fw.name.c_str(), d.size());
        return false;
    }
    if (ipMajor != 8 && !strstr(block, "smc")) {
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

// Reads the microcode back through the same port and compares it. The read
// address register is the write address register for every engine here
// (CP_ME_RAM_RADDR shares its offset with CP_ME_RAM_WADDR).
bool verify(const Gpu &g, const Firmware &fw, uint32_t addrReg, uint32_t dataReg) {
    g.wr(addrReg, 0);
    uint32_t bad = 0, firstBad = 0, want = 0, got = 0;
    for (uint32_t i = 0; i < fw.dwords; ++i) {
        const uint32_t v = g.rd(dataReg), w = le32(fw.ucode + 4 * i);
        if (v != w && !bad++) {
            firstBad = i;
            want = w;
            got = v;
        }
    }
    g.wr(addrReg, fw.version);
    if (bad)
        printf("  %-18s read-back: %u of %u dwords differ, first at %u (0x%08x, wanted 0x%08x)\n", fw.name.c_str(), bad,
               fw.dwords, firstBad, got, want);
    else
        printf("  %-18s read-back matches\n", fw.name.c_str());
    return !bad;
}

// gfx_v8_0_soft_reset for a CP the previous run left busy: stall the GFX
// memory clients, pulse the CP and GRBM resets, release.
void soft_reset_cp(const Gpu &g) {
    g.mask(mmGMCON_DEBUG, 0, GMCON_DEBUG__GFX_STALL | GMCON_DEBUG__GFX_CLEAR);
    sleep_us(50);
    g.mask(mmGRBM_SOFT_RESET, 0, GRBM_SOFT_RESET__CP_ALL);
    (void)g.rd(mmGRBM_SOFT_RESET);
    sleep_us(50);
    g.mask(mmGRBM_SOFT_RESET, GRBM_SOFT_RESET__CP_ALL, 0);
    (void)g.rd(mmGRBM_SOFT_RESET);
    g.mask(mmSRBM_SOFT_RESET, 0, SRBM_SOFT_RESET__SOFT_RESET_GRBM);
    (void)g.rd(mmSRBM_SOFT_RESET);
    sleep_us(50);
    g.mask(mmSRBM_SOFT_RESET, SRBM_SOFT_RESET__SOFT_RESET_GRBM, 0);
    (void)g.rd(mmSRBM_SOFT_RESET);
    sleep_us(50);
    g.mask(mmGMCON_DEBUG, GMCON_DEBUG__GFX_STALL | GMCON_DEBUG__GFX_CLEAR, 0);
    sleep_us(50);
}

// ---------------------------------------------------------------------------
// SMU (SMC) firmware and SMU-driven microcode loading
// ---------------------------------------------------------------------------
uint32_t smc_rd(const Gpu &g, uint32_t ix) { // vi_smc_rreg, also SMC SRAM reads (smu7_read_smc_sram_dword)
    g.mask(mmSMC_IND_ACCESS_CNTL, SMC_IND_ACCESS_CNTL__AUTO_INCREMENT_IND_11, 0);
    g.wr(mmSMC_IND_INDEX_11, ix);
    return g.rd(mmSMC_IND_DATA_11);
}
void smc_wr(const Gpu &g, uint32_t ix, uint32_t v) {
    g.mask(mmSMC_IND_ACCESS_CNTL, SMC_IND_ACCESS_CNTL__AUTO_INCREMENT_IND_11, 0);
    g.wr(mmSMC_IND_INDEX_11, ix);
    g.wr(mmSMC_IND_DATA_11, v);
}
void smc_mask(const Gpu &g, uint32_t ix, uint32_t clear, uint32_t set) { smc_wr(g, ix, (smc_rd(g, ix) & ~clear) | set); }

bool smc_wait(const Gpu &g, uint32_t ix, uint32_t mask, uint32_t value, bool equal, const char *what,
              unsigned timeoutUs = 2000000) {
    const uint64_t end = now_us() + timeoutUs;
    uint32_t v = 0;
    do {
        v = smc_rd(g, ix) & mask;
        if ((v == value) == equal) return true;
        sleep_us(10);
    } while (now_us() < end);
    printf("  timed out waiting for %s (0x%x)\n", what, v);
    return false;
}

void dump_smc(const Gpu &g) {
    printf("  SMU_FIRMWARE 0x%08x SMC_SYSCON_RESET_CNTL 0x%x CLOCK_CNTL_0 0x%x SMC_PC_C 0x%x\n", smc_rd(g, ixSMU_FIRMWARE),
           smc_rd(g, ixSMC_SYSCON_RESET_CNTL), smc_rd(g, ixSMC_SYSCON_CLOCK_CNTL_0), smc_rd(g, ixSMC_PC_C));
    printf("  RCU_UC_EVENTS 0x%08x SMU_STATUS 0x%08x FIRMWARE_FLAGS 0x%08x SMC_RESP_0 0x%x\n", smc_rd(g, ixRCU_UC_EVENTS),
           smc_rd(g, ixSMU_STATUS), smc_rd(g, ixFIRMWARE_FLAGS), g.rd(mmSMC_RESP_0));
}

bool smc_running(const Gpu &g) { // smu7_is_smc_ram_running
    return !(smc_rd(g, ixSMC_SYSCON_CLOCK_CNTL_0) & 1) && smc_rd(g, ixSMC_PC_C) >= 0x20100;
}

// smu7_send_msg_to_smc(_with_parameter): wait for the previous answer, post, wait for this one.
bool smc_msg(const Gpu &g, uint16_t msg, uint32_t arg, bool withArg = true) {
    uint32_t resp = 0;
    if (!poll([&] { return g.rd(mmSMC_RESP_0) & 0xffff ? 1u : 0u; }, 1u, resp, 2000000)) {
        printf("  SMC busy before message 0x%x\n", msg);
        return false;
    }
    if (withArg) g.wr(mmSMC_MSG_ARG_0, arg);
    g.wr(mmSMC_RESP_0, 0);
    g.wr(mmSMC_MESSAGE_0, msg);
    if (!poll([&] { return g.rd(mmSMC_RESP_0) & 0xffff ? 1u : 0u; }, 1u, resp, 2000000)) {
        printf("  SMC did not answer message 0x%x\n", msg);
        return false;
    }
    resp = g.rd(mmSMC_RESP_0) & 0xffff;
    if (resp != 1) printf("  SMC answered message 0x%x with 0x%x\n", msg, resp);
    return resp == 1;
}

// smu7_upload_smc_firmware_data: the image goes to SMC RAM at 0x20000 through the auto-incrementing port.
void smc_upload(const Gpu &g, const Firmware &smc) {
    g.wr(mmSMC_IND_INDEX_11, kSmcFirmwareHeader);
    g.mask(mmSMC_IND_ACCESS_CNTL, 0, SMC_IND_ACCESS_CNTL__AUTO_INCREMENT_IND_11);
    for (uint32_t i = 0; i < smc.dwords; ++i) g.wr(mmSMC_IND_DATA_11, le32(smc.ucode + 4 * i));
    g.mask(mmSMC_IND_ACCESS_CNTL, SMC_IND_ACCESS_CNTL__AUTO_INCREMENT_IND_11, 0);
}

// polaris10_start_smu: start the SMC on our firmware unless it already runs.
bool start_smc(const Gpu &g, const char *fwDir, const char *chip) {
    if (smc_running(g)) {
        printf("  SMC firmware is already running (PC 0x%x); not reloading it\n", smc_rd(g, ixSMC_PC_C));
        return true;
    }
    const uint32_t fwreg = smc_rd(g, ixSMU_FIRMWARE);
    const bool protectedMode = fwreg & SMU_FIRMWARE__SMU_MODE, hardKey = fwreg & SMU_FIRMWARE__SMU_SEL;
    // amdgpu_cgs_get_firmware_info: SMU_SEL picks the production image (kicker parts have their own)
    // or the _sk one.
    std::string block = "smc_sk";
    if (hardKey) {
        block = "smc";
        if (g.bus.deviceId == 0x67ef && (g.bus.revision == 0xe0 || g.bus.revision == 0xe5)) block = "k_smc";
        if (g.bus.deviceId == 0x67ef && g.bus.revision == 0xe2) block = "k2_smc";
        if (g.bus.deviceId == 0x67ff && (g.bus.revision == 0xcf || g.bus.revision == 0xef || g.bus.revision == 0xff))
            block = "k_smc";
        // Polaris 10: ASICID_IS_P20 (RX 580/570 kickers) and ASICID_IS_P30 (RX 590)
        const uint8_t r = g.bus.revision;
        if ((g.bus.deviceId == 0x67df && (r == 0xe3 || r == 0xe4 || r == 0xe5 || r == 0xe7 || r == 0xef)) ||
            (g.bus.deviceId == 0x6fdf && (r == 0xe7 || r == 0xef || r == 0xff)))
            block = "k_smc";
        if (g.bus.deviceId == 0x67df && (r == 0xe1 || r == 0xf7)) block = "k2_smc";
    }
    printf("  SMC is stopped: %s mode, %s key; loading %s_%s.bin\n", protectedMode ? "protected" : "non-protected",
           hardKey ? "hard" : "soft", chip, block.c_str());
    Firmware smc;
    if (!load_firmware(fwDir, chip, block.c_str(), smc)) return false;
    if (smc.dwords * 4 > kSmcRamSize) {
        printf("  SMC image too large\n");
        return false;
    }
    if (!protectedMode) { // polaris10_start_smu_in_non_protection_mode
        if (!smc_wait(g, ixRCU_UC_EVENTS, RCU_UC_EVENTS__boot_seq_done, 0, false, "SMC boot sequence")) return false;
        smc_wr(g, ixFIRMWARE_FLAGS, 0);
        smc_mask(g, ixSMC_SYSCON_RESET_CNTL, 0, 1);
        smc_upload(g, smc);
        smc_wr(g, 0, 0xE0008040); // smu7_program_jump_on_start: bytes E0 00 80 40, MSB first
        smc_mask(g, ixSMC_SYSCON_CLOCK_CNTL_0, 1, 0);
        smc_mask(g, ixSMC_SYSCON_RESET_CNTL, 1, 0);
        return smc_wait(g, ixFIRMWARE_FLAGS, FIRMWARE_FLAGS__INTERRUPTS_ENABLED, FIRMWARE_FLAGS__INTERRUPTS_ENABLED, true,
                        "SMC firmware to initialize");
    }
    // polaris10_start_smu_in_protection_mode
    smc_mask(g, ixSMC_SYSCON_RESET_CNTL, 0, 1);
    smc_upload(g, smc);
    smc_wr(g, ixSMU_STATUS, 0);
    smc_mask(g, ixSMC_SYSCON_CLOCK_CNTL_0, 1, 0);
    smc_mask(g, ixSMC_SYSCON_RESET_CNTL, 1, 0);
    if (!smc_wait(g, ixRCU_UC_EVENTS, RCU_UC_EVENTS__INTERRUPTS_ENABLED, RCU_UC_EVENTS__INTERRUPTS_ENABLED, true,
                  "SMC boot ROM"))
        return false;
    smc_msg(g, PPSMC_MSG_Test, 0x20000); // smu7_send_msg_to_smc_offset: authenticate and start the image
    if (!smc_wait(g, ixSMU_STATUS, SMU_STATUS__SMU_DONE, 0, false, "SMU_DONE")) return false;
    if (!(smc_rd(g, ixSMU_STATUS) & SMU_STATUS__SMU_PASS)) {
        printf("  SMU firmware start failed (SMU_STATUS 0x%x)\n", smc_rd(g, ixSMU_STATUS));
        return false;
    }
    smc_wr(g, ixFIRMWARE_FLAGS, 0);
    smc_mask(g, ixSMC_SYSCON_RESET_CNTL, 0, 1);
    smc_mask(g, ixSMC_SYSCON_RESET_CNTL, 1, 0);
    return smc_wait(g, ixFIRMWARE_FLAGS, FIRMWARE_FLAGS__INTERRUPTS_ENABLED, FIRMWARE_FLAGS__INTERRUPTS_ENABLED, true,
                    "SMC firmware to initialize");
}

void vram_copy(const Gpu &g, uint64_t offset, const uint8_t *src, uint32_t bytes) {
    for (uint32_t i = 0; i < bytes; i += 4) {
        uint32_t v = 0;
        for (uint32_t b = 0; b < 4 && i + b < bytes; ++b) v |= uint32_t(src[i + b]) << (8 * b);
        *g.cpu(offset + i) = v;
    }
}

struct TocEntry {
    uint16_t id, version;
    uint64_t mc;
    uint32_t bytes;
    uint16_t flags;
};

// smu7_request_smu_load_fw with the images laid out as amdgpu_ucode_init_bo does:
// each image 4 KiB aligned, the MEC jump table in the page after the MEC code.
bool smu_load_ucode(const Gpu &g, const Firmware &rlc, const Firmware &ce, const Firmware &pfp, const Firmware &me,
                    const Firmware &mec) {
    const uint32_t softRegs = smc_rd(g, kSmcFirmwareHeader + kSmuHeaderSoftRegisters);
    printf("  SMU soft registers at SMC 0x%x\n", softRegs);
    if (!softRegs || softRegs >= 0x40000) {
        printf("  that is not a valid SMC RAM address; the SMC firmware is not what we expect\n");
        return false;
    }
    std::vector<TocEntry> toc;
    uint64_t off = kImagesOffset;
    auto place = [&](uint16_t id, const Firmware &fw, uint32_t bytes, uint16_t flags) {
        vram_copy(g, off, fw.ucode, bytes);
        toc.push_back({id, uint16_t(fw.version), g.mc(off), bytes, flags});
        const uint64_t at = off;
        off += (uint64_t(bytes) + kPage - 1) / kPage * kPage;
        return at;
    };
    place(UCODE_ID_RLC_G, rlc, rlc.dwords * 4, 1);
    place(UCODE_ID_CP_CE, ce, ce.dwords * 4, 0);
    place(UCODE_ID_CP_PFP, pfp, pfp.dwords * 4, 0);
    place(UCODE_ID_CP_ME, me, me.dwords * 4, 0);
    // MEC: code without the jump table, then the jump table on the next page boundary past the full image.
    const uint64_t mecAt = off;
    vram_copy(g, mecAt, mec.ucode, mec.dwords * 4);
    toc.push_back({UCODE_ID_CP_MEC, uint16_t(mec.version), g.mc(mecAt), mec.jtOffset * 4, 1});
    const uint64_t jtAt = mecAt + (uint64_t(mec.dwords) * 4 + kPage - 1) / kPage * kPage;
    vram_copy(g, jtAt, mec.ucode + mec.jtOffset * 4, mec.jtSize * 4);
    toc.push_back({UCODE_ID_CP_MEC_JT1, uint16_t(mec.version), g.mc(jtAt), mec.jtSize * 4, 0});
    toc.push_back({UCODE_ID_CP_MEC_JT2, uint16_t(mec.version), g.mc(jtAt), mec.jtSize * 4, 0});
    if (jtAt + kPage > kSmuBufferOffset) {
        printf("  microcode images overflow their VRAM window\n");
        return false;
    }
    // SMU_DRAMData_TOC
    *g.cpu(kTocOffset + 0) = 1; // structure_version
    *g.cpu(kTocOffset + 4) = uint32_t(toc.size());
    for (size_t i = 0; i < toc.size(); ++i) {
        const uint64_t e = kTocOffset + 8 + 28 * i;
        const TocEntry &t = toc[i];
        *g.cpu(e + 0) = uint32_t(t.id) | uint32_t(t.version) << 16;
        *g.cpu(e + 4) = uint32_t(t.mc >> 32);
        *g.cpu(e + 8) = uint32_t(t.mc);
        *g.cpu(e + 12) = 0;
        *g.cpu(e + 16) = 0;
        *g.cpu(e + 20) = t.bytes;
        *g.cpu(e + 24) = t.flags; // num_register_entries 0
    }
    for (uint32_t i = 0; i < kSmuBufferSize; i += 4) *g.cpu(kSmuBufferOffset + i) = 0;
    g.publish();

    const uint32_t mask = ucode_mask(UCODE_ID_RLC_G) | ucode_mask(UCODE_ID_CP_CE) | ucode_mask(UCODE_ID_CP_PFP) |
                          ucode_mask(UCODE_ID_CP_ME) | ucode_mask(UCODE_ID_CP_MEC);
    smc_wr(g, softRegs + kSoftRegsUcodeLoadStatus, 0);
    const uint64_t smuBuf = g.mc(kSmuBufferOffset), tocAddr = g.mc(kTocOffset);
    bool ok = smc_msg(g, PPSMC_MSG_SMU_DRAM_ADDR_HI, uint32_t(smuBuf >> 32));
    ok &= smc_msg(g, PPSMC_MSG_SMU_DRAM_ADDR_LO, uint32_t(smuBuf));
    ok &= smc_msg(g, PPSMC_MSG_DRV_DRAM_ADDR_HI, uint32_t(tocAddr >> 32));
    ok &= smc_msg(g, PPSMC_MSG_DRV_DRAM_ADDR_LO, uint32_t(tocAddr));
    ok &= smc_msg(g, PPSMC_MSG_LoadUcodes, mask);
    if (!ok) printf("  an SMC message failed; waiting for the load anyway\n");
    const bool loaded = smc_wait(g, softRegs + kSoftRegsUcodeLoadStatus, mask, mask, true, "UcodeLoadStatus");
    printf("  UcodeLoadStatus 0x%x (wanted 0x%x)\n", smc_rd(g, softRegs + kSoftRegsUcodeLoadStatus), mask);
    return loaded;
}

// ---------------------------------------------------------------------------
// Memory controller: VMID 0 with no page table, physical access to VRAM
// ---------------------------------------------------------------------------
// gmc_v8_0_gart_enable for context 0 only: a one-level page table in our area, all entries
// invalid (accesses fault to the scratch page) until the kernel maps host pages. The GART sits
// above VRAM in the MC address space.
uint64_t gart_mc(const Gpu &g) { return (g.fbEnd + (1ull << 32)) & ~((1ull << 32) - 1); }
void setup_gart(const Gpu &g) {
    for (uint32_t i = 0; i < kGartPages * 2; ++i) *g.cpu(kGartTableOffset + 4ull * i) = 0;
    g.publish();
    g.wr(mmMC_VM_AGP_BASE, 0);
    g.wr(mmMC_VM_AGP_TOP, 0);
    g.wr(mmMC_VM_AGP_BOT, 0x3fffffff);
    // VM_L2_CNTL: L2 cache, fragment processing, PTE/PDE0 LRU update by write, queue size 7,
    // context 1 identity access, default page out to system memory
    g.wr(mmVM_L2_CNTL, (g.rd(mmVM_L2_CNTL) & ~((7u << 15) | (1u << 19))) | 1u << 0 | 1u << 1 | 1u << 9 |
                           1u << 10 | 1u << 11 | 7u << 15 | 1u << 19);
    g.wr(mmVM_L2_CNTL2, 1u << 0 | 1u << 1); // invalidate all L1 TLBs and the L2 cache
    g.wr(mmVM_L2_CNTL3, (g.rd(mmVM_L2_CNTL3) & ~(0x1fu | 0x1fu << 15 | 1u << 20)) | 4u | 4u << 15 | 1u << 20);
    g.wr(mmVM_L2_CNTL4, 0);
    const uint64_t start = gart_mc(g), end = start + uint64_t(kGartPages) * 4096u - 1;
    g.wr(mmVM_CONTEXT0_PAGE_TABLE_START_ADDR, uint32_t(start >> 12));
    g.wr(mmVM_CONTEXT0_PAGE_TABLE_END_ADDR, uint32_t(end >> 12));
    g.wr(mmVM_CONTEXT0_PAGE_TABLE_BASE_ADDR, uint32_t(g.mc(kGartTableOffset) >> 12));
    g.wr(mmVM_CONTEXT0_PROTECTION_FAULT_DEFAULT_ADDR, uint32_t(g.mc(kScratchPageOffset) >> 12));
    g.wr(mmVM_CONTEXT0_CNTL2, 0);
    // ENABLE_CONTEXT, PAGE_TABLE_DEPTH 0, RANGE_PROTECTION_FAULT_ENABLE_DEFAULT
    g.wr(mmVM_CONTEXT0_CNTL, (g.rd(mmVM_CONTEXT0_CNTL) & ~(3u << 1)) | 1u << 0 | 1u << 4);
    g.wr(mmVM_INVALIDATE_REQUEST, 1u);
    printf("  GART: %u MiB at MC 0x%llx, table at MC 0x%llx\n", kGartPages / 256u, (unsigned long long)start,
           (unsigned long long)g.mc(kGartTableOffset));
}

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
    g.mask(mmVM_CONTEXT1_CNTL, VM_CONTEXT__ENABLE, 0);
    setup_gart(g);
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

void rlc_resume(const Gpu &g, const Firmware *rlc) { // rlc == nullptr: the SMU loaded it
    g.mask(mmRLC_CNTL, RLC_CNTL__RLC_ENABLE_F32, 0);
    g.mask(mmCP_INT_CNTL_RING0, CP_INT_CNTL_RING0__IDLE_BITS, 0);
    printf("  RLC stopped\n");
    if (!wait_rlc_serdes(g)) printf("  RLC serdes still busy after stop\n");
    g.mask(mmRLC_CGCG_CGLS_CTRL, RLC_CGCG_CGLS_CTRL__CGCG_EN | RLC_CGCG_CGLS_CTRL__CGLS_EN, 0);
    g.mask(mmRLC_CGCG_CGLS_CTRL_3D, 0x3, 0);
    g.wr(mmRLC_PG_CNTL, 0);
    g.mask(mmGRBM_SOFT_RESET, 0, GRBM_SOFT_RESET__SOFT_RESET_RLC);
    sleep_us(50);
    g.mask(mmGRBM_SOFT_RESET, GRBM_SOFT_RESET__SOFT_RESET_RLC, 0);
    sleep_us(50);
    printf("  RLC reset\n");
    if (rlc) upload(g, *rlc, mmRLC_GPM_UCODE_ADDR, mmRLC_GPM_UCODE_DATA);
    g.mask(mmRLC_CNTL, 0, RLC_CNTL__RLC_ENABLE_F32);
    sleep_us(50);
    printf("  RLC started\n");
}

void cp_gfx_halt(const Gpu &g, bool halt) {
    const uint32_t bits = CP_ME_CNTL__CE_HALT | CP_ME_CNTL__PFP_HALT | CP_ME_CNTL__ME_HALT;
    g.mask(mmCP_ME_CNTL, bits, halt ? bits : 0);
    sleep_us(50);
}

struct Ring {
    const Gpu &g;
    uint32_t wptr = 0; // dwords
    bool ib = false;   // kernel client: build an indirect buffer at kRingOffset instead
    static constexpr uint32_t kMask = kRingBytes / 4 - 1;
    void emit(uint32_t v) {
        if (ib && wptr > kMask) {
            fprintf(stderr, "indirect buffer overflow\n");
            exit(1);
        }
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
    ring.emit(packet3(PACKET3_PREAMBLE_CNTL, 0));
    ring.emit(PREAMBLE_BEGIN_CLEAR_STATE);
    ring.emit(packet3(PACKET3_CONTEXT_CONTROL, 1));
    ring.emit(0x80000000);
    ring.emit(0x80000000);
    ring.emit(packet3(PACKET3_SET_CONTEXT_REG, 2));
    ring.emit(uint32_t(mmPA_SC_RASTER_CONFIG) - uint32_t(PACKET3_SET_CONTEXT_REG_START));
    ring.emit(0x16000012); // Polaris raster config (gfx_v8_0_get_csb_buffer)
    ring.emit(is_polaris10(g.bus.deviceId) ? 0x0000002a : 0x00000000);
    ring.emit(packet3(PACKET3_PREAMBLE_CNTL, 0));
    ring.emit(PREAMBLE_END_CLEAR_STATE);
    ring.emit(packet3(PACKET3_CLEAR_STATE, 0));
    ring.emit(0);
    ring.emit(packet3(PACKET3_SET_BASE, 2)); // CE RAM partitions
    ring.emit(CE_PARTITION_BASE);
    ring.emit(0x8000);
    ring.emit(0x8000);
    ring.commit();
}

// gfx_v8_0_gpu_init's shader memory setup for VMID 0: uncached, unaligned
// access allowed, no flat apertures in use.
// gfx_v8_0_init_golden_registers (Polaris 10 and 11/12) and the SPI part of
// gfx_v8_0_constants_init. Each entry: register, mask, value; a full mask
// writes the value as is (amdgpu_device_program_register_sequence). The
// clock-gating entries (ATC_MISC_CG, CG_ACLK_CNTL) are left out.
void apply_golden_registers(const Gpu &g) {
    static const uint32_t p11[] = {
        mmCB_HW_CONTROL, 0x0000f3cf, 0x00007208,
        mmCB_HW_CONTROL_2, 0x0f000000, 0x0f000000,
        mmCB_HW_CONTROL_3, 0x000001ff, 0x00000040,
        mmDB_DEBUG2, 0xf00fffff, 0x00000400,
        mmPA_SC_ENHANCE, 0xffffffff, 0x20000001,
        mmPA_SC_LINE_STIPPLE_STATE, 0x0000ff0f, 0x00000000,
        mmPA_SC_RASTER_CONFIG, 0x3f3fffff, 0x16000012,
        mmPA_SC_RASTER_CONFIG_1, 0x0000003f, 0x00000000,
        mmRLC_CGCG_CGLS_CTRL, 0x00000003, 0x0001003c,
        mmRLC_CGCG_CGLS_CTRL_3D, 0xffffffff, 0x0001003c,
        mmSQ_CONFIG, 0x07f80000, 0x01180000,
        mmTA_CNTL_AUX, 0x000f000f, 0x000b0000,
        mmTCC_CTRL, 0x00100000, 0xf31fff7f,
        mmTCP_ADDR_CONFIG, 0x000003ff, 0x000000f3,
        mmTCP_CHAN_STEER_HI, 0xffffffff, 0x00000000,
        mmTCP_CHAN_STEER_LO, 0xffffffff, 0x00003210,
        mmVGT_RESET_DEBUG, 0x00000004, 0x00000004,
        mmGRBM_GFX_INDEX, 0xffffffff, GRBM_GFX_INDEX_BROADCAST,
        mmGB_ADDR_CONFIG, 0xffffffff, 0x22011002,
        mmSPI_RESOURCE_RESERVE_CU_0, 0xffffffff, 0x00000800,
        mmSPI_RESOURCE_RESERVE_CU_1, 0xffffffff, 0x00000800,
        mmSPI_RESOURCE_RESERVE_EN_CU_0, 0xffffffff, 0x00FF7FBF,
        mmSPI_RESOURCE_RESERVE_EN_CU_1, 0xffffffff, 0x00FF7FAF,
    };
    static const uint32_t p10[] = {
        mmCB_HW_CONTROL, 0x0001f3cf, 0x00007208,
        mmCB_HW_CONTROL_2, 0x0f000000, 0x0f000000,
        mmCB_HW_CONTROL_3, 0x000001ff, 0x00000040,
        mmDB_DEBUG2, 0xf00fffff, 0x00000400,
        mmPA_SC_ENHANCE, 0xffffffff, 0x20000001,
        mmPA_SC_LINE_STIPPLE_STATE, 0x0000ff0f, 0x00000000,
        mmPA_SC_RASTER_CONFIG, 0x3f3fffff, 0x16000012,
        mmPA_SC_RASTER_CONFIG_1, 0x0000003f, 0x0000002a,
        mmRLC_CGCG_CGLS_CTRL, 0x00000003, 0x0001003c,
        mmRLC_CGCG_CGLS_CTRL_3D, 0xffffffff, 0x0001003c,
        mmSQ_CONFIG, 0x07f80000, 0x07180000,
        mmTA_CNTL_AUX, 0x000f000f, 0x000b0000,
        mmTCC_CTRL, 0x00100000, 0xf31fff7f,
        mmTCP_ADDR_CONFIG, 0x000003ff, 0x000000f7,
        mmTCP_CHAN_STEER_HI, 0xffffffff, 0x00000000,
        mmVGT_RESET_DEBUG, 0x00000004, 0x00000004,
        mmGRBM_GFX_INDEX, 0xffffffff, GRBM_GFX_INDEX_BROADCAST,
        mmPA_SC_RASTER_CONFIG, 0xffffffff, 0x16000012,
        mmPA_SC_RASTER_CONFIG_1, 0xffffffff, 0x0000002a,
        mmGB_ADDR_CONFIG, 0xffffffff, 0x22011003,
        mmSPI_RESOURCE_RESERVE_CU_0, 0xffffffff, 0x00000800,
        mmSPI_RESOURCE_RESERVE_CU_1, 0xffffffff, 0x00000800,
        mmSPI_RESOURCE_RESERVE_EN_CU_0, 0xffffffff, 0x00FF7FBF,
        mmSPI_RESOURCE_RESERVE_EN_CU_1, 0xffffffff, 0x00FF7FAF,
    };
    const bool big = is_polaris10(g.bus.deviceId);
    const uint32_t *seq = big ? p10 : p11;
    const size_t n = big ? sizeof p10 / sizeof p10[0] : sizeof p11 / sizeof p11[0];
    for (size_t i = 0; i < n; i += 3) {
        const uint32_t reg = seq[i], andMask = seq[i + 1], orMask = seq[i + 2];
        g.wr(reg, andMask == 0xffffffff ? orMask : (g.rd(reg) & ~andMask) | (orMask & andMask));
    }
    g.mask(mmSPI_ARB_PRIORITY, 0xfff, 2u << 0 | 2u << 3 | 2u << 6 | 2u << 9); // PIPE_ORDER_TS0..3
    // Dispatches may use every CU of every shader engine (Polaris 10 has 4).
    for (uint32_t reg : {mmCOMPUTE_STATIC_THREAD_MGMT_SE0, mmCOMPUTE_STATIC_THREAD_MGMT_SE1,
                         mmCOMPUTE_STATIC_THREAD_MGMT_SE2, mmCOMPUTE_STATIC_THREAD_MGMT_SE3})
        g.wr(reg, 0xffffffff);
}

constexpr uint32_t kMaxCu = 16;
// Shader engines: Polaris 10 has 4 (9 CUs each), Polaris 11 has 2 (8 each).
uint32_t num_se(const Gpu &g) { return is_polaris10(g.bus.deviceId) ? 4 : 2; }

void select_se(const Gpu &g, uint32_t se, uint32_t cu) { g.wr(mmGRBM_GFX_INDEX, se << 16 | cu); }

// Which compute units exist and are enabled (gfx_v8_0_get_cu_active_bitmap).
void dump_cus(const Gpu &g) {
    for (uint32_t se = 0; se < num_se(g); ++se) {
        g.wr(mmGRBM_GFX_INDEX, se << 16 | 1u << 30); // this SE, SH 0, all instances
        const uint32_t cc = g.rd(mmCC_GC_SHADER_ARRAY_CONFIG), user = g.rd(mmGC_USER_SHADER_ARRAY_CONFIG);
        const uint32_t active = ~((cc | user) >> 16) & 0xffff; // INACTIVE_CUS is 16 bits
        printf("  SE%u: CC_GC_SHADER_ARRAY_CONFIG 0x%08x GC_USER_SHADER_ARRAY_CONFIG 0x%08x active CUs 0x%04x (%d)\n",
               se, cc, user, active, __builtin_popcount(active));
    }
    g.wr(mmGRBM_GFX_INDEX, GRBM_GFX_INDEX_BROADCAST);
    printf("  RLC_PG_ALWAYS_ON_CU_MASK 0x%08x SQ_CONFIG 0x%08x TCP_ADDR_CONFIG 0x%08x SPI_ARB_PRIORITY 0x%08x\n",
           g.rd(mmRLC_PG_ALWAYS_ON_CU_MASK), g.rd(mmSQ_CONFIG), g.rd(mmTCP_ADDR_CONFIG), g.rd(mmSPI_ARB_PRIORITY));
}

uint32_t wave_read(const Gpu &g, uint32_t simd, uint32_t wave, uint32_t index) { // wave_read_ind
    g.wr(mmSQ_IND_INDEX, wave | simd << 4 | index << 16 | SQ_IND_INDEX__FORCE_READ);
    return g.rd(mmSQ_IND_DATA);
}

// Lists live waves on every CU (gfx_v8_0_read_wave_data); returns how many.
unsigned dump_waves(const Gpu &g, unsigned maxShown) {
    unsigned found = 0;
    for (uint32_t se = 0; se < num_se(g); ++se)
        for (uint32_t cu = 0; cu < kMaxCu; ++cu) {
            select_se(g, se, cu);
            for (uint32_t simd = 0; simd < 4; ++simd)
                for (uint32_t wave = 0; wave < 10; ++wave) {
                    const uint32_t status = wave_read(g, simd, wave, ixSQ_WAVE_STATUS);
                    if (!(status & SQ_WAVE_STATUS__VALID) || status == 0xffffffff) continue;
                    if (found++ >= maxShown) continue;
                    const uint32_t pcLo = wave_read(g, simd, wave, ixSQ_WAVE_PC_LO);
                    const uint32_t pcHi = wave_read(g, simd, wave, ixSQ_WAVE_PC_HI);
                    const uint32_t hwId = wave_read(g, simd, wave, ixSQ_WAVE_HW_ID);
                    const uint32_t trap = wave_read(g, simd, wave, ixSQ_WAVE_TRAPSTS);
                    const uint32_t ib = wave_read(g, simd, wave, ixSQ_WAVE_IB_STS);
                    g.wr(mmSQ_IND_INDEX, wave | simd << 4 | ixSQ_WAVE_SGPRS << 16 | SQ_IND_INDEX__FORCE_READ |
                                             SQ_IND_INDEX__AUTO_INCR);
                    uint32_t sgpr[4];
                    for (uint32_t &v : sgpr) v = g.rd(mmSQ_IND_DATA);
                    printf("  wave SE%u CU%u SIMD%u W%u: STATUS 0x%08x PC 0x%04x%08x HW_ID 0x%08x TRAPSTS 0x%08x "
                           "IB_STS 0x%08x s0-s3 %08x %08x %08x %08x\n",
                           se, cu, simd, wave, status, pcHi & 0xffff, pcLo, hwId, trap, ib, sgpr[0], sgpr[1], sgpr[2],
                           sgpr[3]);
                }
        }
    g.wr(mmGRBM_GFX_INDEX, GRBM_GFX_INDEX_BROADCAST);
    return found;
}

void init_shader_memory(const Gpu &g) {
    g.wr(mmSH_STATIC_MEM_CONFIG, 1u << 0 | 1u << 1 | 3u << 3); // SWIZZLE_ENABLE, ELEMENT_SIZE 1, INDEX_STRIDE 3
    g.wr(mmSRBM_GFX_CNTL, 0);                                  // select ME 0, pipe 0, queue 0, VMID 0
    // MTYPE NC, not the UC Linux gives VMID 0: with UC the L2 passed shader
    // atomics on as plain writes (AND/OR left value & mask, ADD left 1) and an
    // atomic waiting for its old value never got it, hanging the GPU. NC
    // fixed both on hardware.
    g.wr(mmSH_MEM_CONFIG, MTYPE_NC << 5 | MTYPE_NC << 8 | SH_MEM_ALIGNMENT_MODE_UNALIGNED << 3);
    g.wr(mmSH_MEM_BASES, 0);
    g.wr(mmSH_MEM_APE1_BASE, 1);
    g.wr(mmSH_MEM_APE1_LIMIT, 0);
}

void set_sh_regs(Ring &ring, uint32_t reg, std::initializer_list<uint32_t> values) {
    ring.emit(packet3_compute(PACKET3_SET_SH_REG, uint32_t(values.size())));
    ring.emit(reg - PACKET3_SET_SH_REG_START);
    for (uint32_t v : values) ring.emit(v);
}

// Write back and invalidate the shader caches before a dispatch
// (gfx_v8_0_emit_mem_sync). On the GFX ring of GFX8 this is SURFACE_SYNC;
// ACQUIRE_MEM, the compute rings' form, left the scalar cache stale here.
// CP_COHER_SIZE counts 256-byte units, so 0xffffffff covers the 1 TiB the MC
// addresses VRAM at.
constexpr uint32_t kCoherAll = COHER_TCL1_ACTION_ENA | COHER_TC_ACTION_ENA | COHER_SH_KCACHE_ACTION_ENA |
                               COHER_SH_ICACHE_ACTION_ENA | COHER_TC_WB_ACTION_ENA;
void emit_mem_sync(Ring &ring) {
    ring.emit(packet3(PACKET3_SURFACE_SYNC, 3));
    ring.emit(kCoherAll);
    ring.emit(0xffffffff); // CP_COHER_SIZE
    ring.emit(0);          // CP_COHER_BASE
    ring.emit(0x0a);       // poll interval
}


void emit_fence(Ring &ring, uint64_t addr, uint32_t seq) { // gfx_v8_0_ring_emit_fence_gfx
    ring.emit(packet3(PACKET3_EVENT_WRITE_EOP, 4));
    ring.emit(EOP_TCL1_ACTION_EN | EOP_TC_ACTION_EN | EOP_TC_WB_ACTION_EN | CACHE_FLUSH_AND_INV_TS_EVENT |
              event_index(5));
    ring.emit(uint32_t(addr) & 0xfffffffc);
    ring.emit((uint32_t(addr >> 32) & 0xffff) | data_sel(1));
    ring.emit(seq);
    ring.emit(0);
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


// Loads the microcode (through the SMU unless `direct`) and starts the GFX
// ring in VRAM; shared by gfx-test and run-kernel.
bool bring_up(Gpu &g, Ring &ring, const char *fwDir, const char *chip, bool direct) {
    const Bus &bus = g.bus;
    if (!init_layout(g)) return false;

    printf("Firmware from %s:\n", fwDir);
    Firmware rlc, pfp, ce, me, mec;
    if (!load_firmware(fwDir, chip, "rlc", rlc) || !load_firmware(fwDir, chip, "pfp", pfp) ||
        !load_firmware(fwDir, chip, "ce", ce) || !load_firmware(fwDir, chip, "me", me))
        return false;
    if (!direct && !load_firmware(fwDir, chip, "mec", mec)) return false;

    printf("Before:\n");
    dump_mc(g);
    dump_cp(g);
    printf("  PCI device %04x revision %02x\n", bus.deviceId, bus.revision);
    dump_smc(g);
    printf("GPU work area: BAR offset 0x%llx, MC 0x%llx\n", (unsigned long long)g.area,
           (unsigned long long)g.mc(0));

    // 1. VRAM sanity through the BAR, at the addresses the CP will use.
    *g.cpu(kWritebackOffset + kFenceSlot) = 0x12345678;
    g.publish();
    g.invalidate();
    if (*g.cpu(kWritebackOffset + kFenceSlot) != 0x12345678) {
        fprintf(stderr, "VRAM read-back through the BAR failed\n");
        return false;
    }

    printf("Programming the memory controller (VMID 0, no page table)\n");
    program_mc(g);
    printf("Halting and resetting the CP\n");
    cp_gfx_halt(g, true);
    g.wr(mmCP_MEC_CNTL, CP_MEC_CNTL__ME1_HALT | CP_MEC_CNTL__ME2_HALT); // compute stays halted for now
    g.mask(mmRLC_CNTL, RLC_CNTL__RLC_ENABLE_F32, 0);
    soft_reset_cp(g);
    // On a cold card the VBIOS leaves coarse-grain clock gating on
    // (RLC_CGCG_CGLS_CTRL 0x0001003f); stopping the RLC with it on hung a
    // register read right after the SMU had loaded the microcode. Linux's
    // golden registers clear it before rlc_resume. Clear only those bits
    // here: with the whole golden set applied this early, byte-masking
    // atomics later zeroed their neighbours and a large dispatch hung.
    printf("Turning coarse-grain clock gating off\n");
    g.mask(mmRLC_CGCG_CGLS_CTRL, RLC_CGCG_CGLS_CTRL__CGCG_EN | RLC_CGCG_CGLS_CTRL__CGLS_EN, 0);
    g.mask(mmRLC_CGCG_CGLS_CTRL_3D, 0x3, 0);
    if (direct) {
        printf("Loading RLC microcode and starting the RLC\n");
        rlc_resume(g, &rlc);
        printf("Loading PFP, CE and ME microcode directly\n");
        cp_gfx_halt(g, true);
        upload(g, pfp, mmCP_PFP_UCODE_ADDR, mmCP_PFP_UCODE_DATA);
        upload(g, ce, mmCP_CE_UCODE_ADDR, mmCP_CE_UCODE_DATA);
        upload(g, me, mmCP_ME_RAM_WADDR, mmCP_ME_RAM_DATA);
        bool loaded = verify(g, pfp, mmCP_PFP_UCODE_ADDR, mmCP_PFP_UCODE_DATA);
        loaded &= verify(g, ce, mmCP_CE_UCODE_ADDR, mmCP_CE_UCODE_DATA);
        loaded &= verify(g, me, mmCP_ME_RAM_WADDR, mmCP_ME_RAM_DATA);
        if (!loaded) printf("  The CP's microcode RAM did not keep what was written; direct loading looks blocked.\n");
    } else {
        printf("Starting the SMC\n");
        if (!start_smc(g, fwDir, chip)) {
            dump_smc(g);
            return false;
        }
        printf("Asking the SMU to load RLC, CE, PFP, ME and MEC microcode from VRAM\n");
        if (!smu_load_ucode(g, rlc, ce, pfp, me, mec)) {
            dump_smc(g);
            dump_cp(g);
            return false;
        }
        if (bus.pm) {
            // amdgpu enables DPM (powerplay hw_init) after the SMU has loaded
            // the microcode and before GFX hw_init starts the RLC and CP.
            printf("Enabling power management (clock/voltage levels, fan curve, thermal limits)\n");
            if (pectin_pm_enable(bus.pm, 1))
                printf("  Power management setup failed; the GPU keeps its boot clocks\n");
        }
        printf("Restarting the RLC on the loaded microcode\n");
        rlc_resume(g, nullptr);
    }

    printf("Applying %s golden registers\n", is_polaris10(g.bus.deviceId) ? "Polaris 10" : "Polaris 11");
    apply_golden_registers(g);
    // With per-VMID invalidation on (the reset value), SURFACE_SYNC and
    // ACQUIRE_MEM left the scalar caches holding what an earlier dispatch
    // read: a binding table the CPU rewrote kept its old contents on the CUs
    // that had cached it. Invalidating regardless of VMID fixed it on
    // hardware; nothing here uses more than VMID 0 yet.
    g.wr(mmSQC_CONFIG, g.rd(mmSQC_CONFIG) | SQC_CONFIG_PER_VMID_INV_DISABLE);
    init_shader_memory(g);
    dump_cus(g);

    printf("Starting the GFX ring\n");
    cp_gfx_resume(g, ring);
    uint32_t got = 0;
    const bool started = poll([&] { return g.rd(mmCP_RB0_RPTR); }, ring.wptr & Ring::kMask, got);
    printf("  CP read pointer %s (0x%x of 0x%x)\n", started ? "caught up" : "did NOT advance", got,
           ring.wptr & Ring::kMask);
    if (!started) {
        dump_cp(g);
        return false;
    }

    return true;
}

} // namespace

void gfx_status(const Bus &bus) {
    Gpu g{bus};
    if (!init_layout(g)) return;
    printf("Memory controller:\n");
    dump_mc(g);
    printf("Graphics engine:\n");
    dump_cp(g);
    printf("SMC (PCI %04x rev %02x):\n", bus.deviceId, bus.revision);
    dump_smc(g);
    print_thermal(bus);
}

// Thermal and fan state, read as smu7_thermal.c does (SMU7 CG_* registers
// through the SMC index port). Nothing here runs a fan curve: without the
// SMC's DPM/fan tables set up, the fan keeps whatever mode the VBIOS left.
constexpr uint32_t ixCG_THERMAL_STATUS = 0xc0300008, ixCG_MULT_THERMAL_STATUS = 0xc0300014,
                   ixCG_FDO_CTRL0 = 0xc0300064, ixCG_FDO_CTRL1 = 0xc0300068, ixCG_FDO_CTRL2 = 0xc030006c,
                   ixCG_TACH_STATUS = 0xc0300074;
constexpr uint32_t kFdoModeMask = 0x3800, kFdoModeShift = 11, kFdoModeStatic = 1;
constexpr uint16_t kPpsmcStopFanControl = 0x5C; // smu7_ppsmc.h
constexpr uint32_t kXclk10kHz = 2700;           // Polaris reference clock, 27 MHz
constexpr uint32_t kFeatureStatus = 0x3f010, kFeatureVoltageControllerOn = 0x2000; // smu_7_1_3: SMC soft register
constexpr uint32_t kTargetAndCurrentProfileIndex = 0xc0200014;
constexpr uint16_t kPpsmcGetCurrPkgPwr = 0x282;  // smu7_ppsmc.h PPSMC_MSG_GetCurrPkgPwr

bool dpm_running(const Bus &bus) {
    Gpu g{bus};
    // After a cold power-on SMC RAM holds random bits, so the flags alone can
    // claim DPM is up while the SMC still runs its boot ROM. Messages sent to
    // the boot ROM then wedged it (the RX 580 needed a power cycle), so first
    // make sure our firmware is what runs.
    return smc_running(g) && (smc_rd(g, ixFIRMWARE_FLAGS) & 1) &&
           (smc_rd(g, kFeatureStatus) & kFeatureVoltageControllerOn);
}

int gpu_temperature(const Bus &bus) {
    Gpu g{bus};
    const uint32_t t = (smc_rd(g, ixCG_MULT_THERMAL_STATUS) >> 9) & 0x1ff;
    return (t & 0x100) ? -1 : int(t & 0xff); // bit 8 of the field: reading out of range
}

void print_thermal(const Bus &bus) {
    Gpu g{bus};
    const int temp = gpu_temperature(bus);
    const uint32_t duty100 = smc_rd(g, ixCG_FDO_CTRL1) & 0xff;
    const uint32_t duty = (smc_rd(g, ixCG_THERMAL_STATUS) >> 9) & 0xff;
    const uint32_t ctrl2 = smc_rd(g, ixCG_FDO_CTRL2);
    const uint32_t tach = smc_rd(g, ixCG_TACH_STATUS);
    if (temp < 0) printf("  GPU temperature: no valid reading\n");
    else printf("  GPU temperature: %d C\n", temp);
    printf("  Fan: PWM %u%% (duty %u of %u), mode %u%s, ", duty100 ? duty * 100 / duty100 : 0, duty, duty100,
           (ctrl2 & kFdoModeMask) >> kFdoModeShift,
           ((ctrl2 & kFdoModeMask) >> kFdoModeShift) == kFdoModeStatic ? " (static)" : "");
    if (tach) printf("about %u RPM\n", 60u * kXclk10kHz * 10000u / tach);
    else printf("no tachometer reading\n");
    // With DPM running (gfx-init sets it up), the SMC answers the running
    // clocks (PPSMC_MSG_API_GetSclkFrequency/GetMclkFrequency, 10 kHz units).
    const uint32_t features = (smc_rd(g, ixFIRMWARE_FLAGS) & 1) ? smc_rd(g, kFeatureStatus) : 0;
    if (!(features & kFeatureVoltageControllerOn)) {
        printf("  Power management: off (boot clocks)\n");
        return;
    }
    uint32_t clk[2] = {0, 0};
    for (int i = 0; i < 2; ++i)
        if (smc_msg(g, uint16_t(0x200 + i), 0, false)) clk[i] = g.rd(mmSMC_MSG_ARG_0);
    const uint32_t idx = smc_rd(g, kTargetAndCurrentProfileIndex);
    printf("  Power management: on, engine %u MHz (level %u%s), memory %u MHz (level %u%s)\n", clk[0] / 100,
           (idx >> 16) & 0x1f, (features & 1) ? "" : ", DPM off", clk[1] / 100, (idx >> 8) & 0xf,
           (features & 2) ? "" : ", DPM off");
    // smu7_get_gpu_power: Polaris answers PPSMC_MSG_GetCurrPkgPwr with the package power in
    // 8.8 fixed point watts (what amdgpu's hwmon power1_average shows).
    if (smc_msg(g, kPpsmcGetCurrPkgPwr, 0)) {
        const uint32_t p = g.rd(mmSMC_MSG_ARG_0);
        if (p) printf("  GPU package power: %u.%02u W\n", p >> 8, (p & 0xff) * 100 / 256);
        else printf("  GPU package power: no reading\n");
    }
}

// smu7_fan_ctrl_set_fan_speed_percent: static PWM duty, fan no longer follows
// temperature until the next reboot (or a later --fan).
int set_fan_percent(const Bus &bus, uint32_t pct) {
    Gpu g{bus};
    if (pct > 100) pct = 100;
    const uint32_t duty100 = smc_rd(g, ixCG_FDO_CTRL1) & 0xff;
    if (!duty100) {
        printf("  FMAX_DUTY100 is 0: the fan controller isn't set up, not touching it\n");
        return 1;
    }
    if (smc_rd(g, ixFIRMWARE_FLAGS) & 1) smc_msg(g, kPpsmcStopFanControl, 0, false);
    smc_mask(g, ixCG_FDO_CTRL0, 0xff, duty100 * pct / 100);
    smc_mask(g, ixCG_FDO_CTRL2, kFdoModeMask | 0xff, kFdoModeStatic << kFdoModeShift); // TMIN 0
    printf("  Fan set to a static %u%% (duty %u of %u)\n", pct, duty100 * pct / 100, duty100);
    return 0;
}

int gfx_ring_test(const Bus &bus, const char *fwDir, const char *chip, bool direct) {
    Gpu g{bus};
    Ring ring{g};
    if (!bring_up(g, ring, fwDir, chip, direct)) return 1;
    printf("\n===== Results =====\n");
    uint32_t got = 0;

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

    // 4. End-of-pipe fence with cache flush.
    const uint64_t fence = g.mc(kWritebackOffset + kFenceSlot);
    uint32_t seq = 0x5EC00001;
    emit_fence(ring, fence, seq);
    ring.commit();
    ok = poll(
        [&] {
            g.invalidate();
            return *g.cpu(kWritebackOffset + kFenceSlot);
        },
        seq, got);
    printf("Test 3, end-of-pipe fence: %s (0x%08x)\n", ok ? "PASS" : "FAIL", got);
    failures += !ok;

    // 5. A compute shader: DISPATCH_DIRECT on the GFX ring, as radeonsi does
    // on GFX8 (si_emit_dispatch_packets), with registers from si_compute.c.
    auto dispatch = [&](uint64_t pgm, uint32_t groups, uint64_t userData) {
        emit_mem_sync(ring); // fresh instruction and constant caches
        set_sh_regs(ring, mmCOMPUTE_START_X, {0, 0, 0, kGroupSize, 1, 1}); // START_XYZ, NUM_THREAD_XYZ
        set_sh_regs(ring, mmCOMPUTE_PGM_LO, {uint32_t(pgm >> 8), uint32_t(pgm >> 40) & 0xff});
        set_sh_regs(ring, mmCOMPUTE_PGM_RSRC1,
                    {1u << 0 | 2u << 6,        // RSRC1: VGPRS 1 (8 VGPRs), SGPRS 2 (24 SGPRs)
                     2u << 1 | 1u << 7});      // RSRC2: USER_SGPR 2, TGID_X_EN
        set_sh_regs(ring, mmCOMPUTE_RESOURCE_LIMITS,
                    {0, 0xffffffff, 0xffffffff, 0, 0xffffffff, 0xffffffff}); // limits, CU masks SE0/1, TMPRING, SE2/3
        set_sh_regs(ring, mmCOMPUTE_USER_DATA_0, {uint32_t(userData), uint32_t(userData >> 32)});
        ring.emit(packet3_compute(PACKET3_DISPATCH_DIRECT, 3));
        ring.emit(groups);
        ring.emit(1);
        ring.emit(1);
        ring.emit(1u << 0 | 1u << 2); // COMPUTE_SHADER_EN, FORCE_START_AT_000
        emit_fence(ring, fence, ++seq);
        ring.commit();
    };
    auto wait_fence = [&](unsigned timeoutUs) {
        return poll(
            [&] {
                g.invalidate();
                return *g.cpu(kWritebackOffset + kFenceSlot);
            },
            seq, got, timeoutUs);
    };
    constexpr uint32_t kSentinel = 0xAAAAAAAA, kLanes = kGroups * kGroupSize;
    if (!failures) {
        for (size_t i = 0; i < sizeof kStoreIdShader; i += 4) *g.cpu(kShaderOffset + i) = le32(kStoreIdShader + i);
        for (uint32_t i = 0; i < kLanes; ++i) {
            *g.cpu(kOutputOffset + 4u * i) = kSentinel;
            *g.cpu(kOutputOffset + kFlatOutputOffset + 4u * i) = kSentinel;
        }
        g.publish();
        const uint64_t pgm = g.mc(kShaderOffset), out = g.mc(kOutputOffset);
        printf("Dispatching %u workgroups of %u lanes (shader at MC 0x%llx, output at MC 0x%llx, GB_ADDR_CONFIG 0x%08x)\n",
               kGroups, kGroupSize, (unsigned long long)pgm, (unsigned long long)out, g.rd(mmGB_ADDR_CONFIG));
        dispatch(pgm, kGroups, out);
        ok = wait_fence(1000000);
        printf("  fence %s; GRBM_STATUS 0x%08x SE0 0x%08x SE1 0x%08x\n", ok ? "signalled" : "timed out",
               g.rd(mmGRBM_STATUS), g.rd(mmGRBM_STATUS_SE0), g.rd(mmGRBM_STATUS_SE1));
        g.invalidate();
        bool allGood = ok;
        for (int flat = 0; flat < 2; ++flat) {
            const uint32_t tag = flat ? kFlatTag : kBufferTag;
            const uint64_t base = kOutputOffset + (flat ? kFlatOutputOffset : 0);
            uint32_t wrong = 0, untouched = 0, firstBad = 0, firstVal = 0;
            for (uint32_t i = 0; i < kLanes; ++i) {
                const uint32_t v = *g.cpu(base + 4u * i);
                if (v == (tag | i)) continue;
                untouched += v == kSentinel;
                if (!wrong++) {
                    firstBad = i;
                    firstVal = v;
                }
            }
            printf("Test %s, compute shader %s store: %s (%u of %u values wrong, %u untouched", flat ? "5" : "4",
                   flat ? "FLAT" : "buffer", ok && !wrong ? "PASS" : "FAIL", wrong, kLanes, untouched);
            if (wrong) printf("; first at %u = 0x%08x", firstBad, firstVal);
            printf(")\n");
            failures += !(ok && !wrong);
            allGood &= !wrong;
        }
        if (!allGood) {
            // Did the stores land somewhere else in our area? Skip the shader,
            // which holds both tags as literals.
            unsigned shown = 0;
            for (uint64_t off = 0; off < kAreaSize; off += 4) {
                if (off >= kShaderOffset && off < kShaderOffset + 8192) continue;
                if (off >= kOutputOffset && off < kOutputOffset + kFlatOutputOffset + 4u * kLanes) continue;
                const uint32_t v = *g.cpu(off);
                const uint32_t hi = v & 0xffff0000;
                if ((hi == kBufferTag || hi == kFlatTag) && (v & 0xffff) < kLanes && shown++ < 8)
                    printf("  stray store at area offset 0x%llx (MC 0x%llx): 0x%08x\n", (unsigned long long)off,
                           (unsigned long long)g.mc(off), v);
            }
            if (!shown) printf("  no shader values anywhere else in the 4 MiB work area\n");

            // Wave probe: launch one group of a shader that spins, look for its
            // waves, then kill them (gfx_v8_0_ring_soft_recovery).
            printf("Wave probe: dispatching one group of a spinning shader\n");
            for (size_t i = 0; i < sizeof kSpinShader; i += 4) *g.cpu(kSpinShaderOffset + i) = le32(kSpinShader + i);
            g.publish();
            dispatch(g.mc(kSpinShaderOffset), 1, out);
            sleep_us(50000);
            printf("  GRBM_STATUS 0x%08x SE0 0x%08x SE1 0x%08x\n", g.rd(mmGRBM_STATUS), g.rd(mmGRBM_STATUS_SE0),
                   g.rd(mmGRBM_STATUS_SE1));
            const unsigned waves = dump_waves(g, 4);
            printf("  %u live wave(s)%s\n", waves, waves ? "" : ": the dispatch launched nothing");
            g.wr(mmSQ_CMD, 3u << 0 | 1u << 4 | 1u << 7 | 0u << 28); // KILL, broadcast, VMID 0
            const bool drained = wait_fence(1000000);
            printf("  after SQ kill: fence %s, %u live wave(s)\n", drained ? "signalled" : "timed out",
                   dump_waves(g, 0));
        }
    }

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
    printf(failures ? "\nRESULT: %d test(s) failed\n" : "\nRESULT: all tests passed: the command processor runs packets and shaders.\n",
           failures);
    return failures ? 1 : 0;
}

// ---------------------------------------------------------------------------
// run-kernel: a kernel compiled by pectin-aco (paco.h), dispatched on the GFX
// ring with a binding table and buffers in the work area.
// ---------------------------------------------------------------------------
namespace {

constexpr uint64_t kTableOffset = 192u << 10;   // binding table (PACO_TABLE_SLOTS x 16 bytes)
constexpr uint64_t kParamOffset = kTableOffset + 4096; // small constant buffers
constexpr uint64_t kBufferOffset = kOutputOffset;      // kernel buffers, up to the TOC
constexpr uint64_t kBufferSpace = kTocOffset - kBufferOffset;

struct Kernel {
    paco_header h{};
    std::vector<uint32_t> code;
};

bool load_paco(const char *path, Kernel &k) {
    FILE *f = fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "%s: %s\n", path, strerror(errno));
        return false;
    }
    bool ok = fread(&k.h, sizeof k.h, 1, f) == 1 && k.h.magic == PACO_MAGIC && k.h.version == PACO_VERSION &&
              k.h.code_dw > 0 && k.h.code_dw <= (kOutputOffset - kShaderOffset) / 4;
    if (ok) {
        k.code.resize(k.h.code_dw);
        ok = fread(k.code.data(), 4, k.code.size(), f) == k.code.size();
    }
    fclose(f);
    if (!ok) fprintf(stderr, "%s: not a pectin-aco kernel (version %u)\n", path, PACO_VERSION);
    else if (k.h.user_sgprs != PACO_USER_SGPRS || k.h.scratch_bytes_per_wave || k.h.lds_bytes > 32768) {
        fprintf(stderr, "%s: needs scratch, more threadgroup memory or another ABI than run-kernel provides\n", path);
        ok = false;
    }
    return ok;
}

struct Runner {
    Gpu &g;
    Ring &ring;
    const Kernel &k;
    uint32_t seq = 0x7E570000;
    uint64_t tableOffset = kTableOffset;

    void bind(uint32_t slot, uint64_t offset, uint32_t size) const {
        const uint64_t a = g.mc(offset);
        volatile uint32_t *e = g.cpu(tableOffset + slot * PACO_TABLE_ENTRY_BYTES);
        e[0] = uint32_t(a);
        e[1] = uint32_t(a >> 32);
        e[2] = size;
        e[3] = 0;
    }

    // Dispatches `threads` threads in x (rounded up to whole threadgroups) and
    // waits for the end-of-pipe fence.
    bool dispatch(uint32_t threads) {
        const uint32_t groups = (threads + k.h.local[0] - 1) / k.h.local[0];
        const uint64_t table = g.mc(tableOffset);
        return dispatch_raw(kShaderOffset, k.h.rsrc1, k.h.rsrc2, k.h.local, groups,
                            {uint32_t(table), uint32_t(table >> 32), groups, 1, 1});
    }

    // One DISPATCH_DIRECT of `groups` threadgroups of the code at `pgmOffset`,
    // after a cache sync, then waits for the end-of-pipe fence.
    bool dispatch_raw(uint64_t pgmOffset, uint32_t rsrc1, uint32_t rsrc2, const uint32_t local[3], uint32_t groups,
                      std::initializer_list<uint32_t> userData) {
        g.publish();
        const uint64_t pgm = g.mc(pgmOffset);
        emit_mem_sync(ring);
        set_sh_regs(ring, mmCOMPUTE_START_X, {0, 0, 0, local[0], local[1], local[2]});
        set_sh_regs(ring, mmCOMPUTE_PGM_LO, {uint32_t(pgm >> 8), uint32_t(pgm >> 40) & 0xff});
        set_sh_regs(ring, mmCOMPUTE_PGM_RSRC1, {rsrc1, rsrc2});
        set_sh_regs(ring, mmCOMPUTE_RESOURCE_LIMITS, {0, 0xffffffff, 0xffffffff, 0, 0xffffffff, 0xffffffff});
        set_sh_regs(ring, mmCOMPUTE_USER_DATA_0, userData);
        ring.emit(packet3_compute(PACKET3_DISPATCH_DIRECT, 3));
        ring.emit(groups);
        ring.emit(1);
        ring.emit(1);
        ring.emit(1u << 0 | 1u << 2); // COMPUTE_SHADER_EN, FORCE_START_AT_000
        if (ring.ib) {
            while (ring.wptr & 7) ring.emit(packet3(PACKET3_NOP, 0x3fff));
            g.publish();
            const uint32_t done = g.bus.submit(g.bus.cookie, g.mc(kRingOffset), ring.wptr);
            ring.wptr = 0;
            const bool ok = done && g.bus.wait(g.bus.cookie, done);
            if (!ok) printf("  %s failed\n", done ? "waiting for the fence" : "SUBMIT");
            return ok;
        }
        const uint64_t fence = g.mc(kWritebackOffset + kFenceSlot);
        emit_fence(ring, fence, ++seq);
        ring.commit();
        uint32_t got = 0;
        const bool ok = poll(
            [&] {
                g.invalidate();
                return *g.cpu(kWritebackOffset + kFenceSlot);
            },
            seq, got, 1000000);
        if (!ok) printf("  fence timed out (0x%08x); GRBM_STATUS 0x%08x\n", got, g.rd(mmGRBM_STATUS));
        g.invalidate();
        return ok;
    }
};

uint8_t vram_byte(const Gpu &g, uint64_t off) { return uint8_t(*g.cpu(off & ~3ull) >> (8 * (off & 3))); }

// pectin_fill_buffer (graphics/compiler/mfcs_fill_buffer.metal): buffer 0 is
// bound at the word holding the range's first byte, buffer 1 = uint4 {byte
// offset in that word, length, value in all four bytes}. One thread per word.
// `isolate`: every case gets its own binding table and parameter block, so no
// address the GPU read in an earlier case is read again.
int check_fill_buffer(Runner &r, bool isolate) {
    struct Case {
        uint32_t word, first, length;
        uint8_t value;
    };
    static const Case cases[] = {
        {0, 0, 4096, 0xa5}, {1, 1, 13, 0x3c}, {10, 3, 1, 0xe7}, {3, 2, 1000, 0x81},
        {0, 0, 2, 0x42},    {7, 1, 2, 0x99},  {0, 0, 65536, 0x5e}, {100, 3, 40000, 0x17},
    };
    static_assert(sizeof cases / sizeof cases[0] * 512 <= kParamOffset - kTableOffset);
    constexpr uint32_t kSpan = 128u << 10; // bytes checked around each range
    int failures = 0;
    for (uint32_t n = 0; n < sizeof cases / sizeof cases[0]; ++n) {
        const Case &c = cases[n];
        r.tableOffset = kTableOffset + (isolate ? 512u * n : 0);
        const uint64_t params = kParamOffset + (isolate ? 256u * n : 0);
        for (uint32_t i = 0; i < kSpan; i += 4) {
            uint32_t w = 0;
            for (uint32_t b = 0; b < 4; ++b) w |= uint32_t(uint8_t((i + b) * 7 + 3)) << (8 * b);
            *r.g.cpu(kBufferOffset + i) = w;
        }
        volatile uint32_t *p = r.g.cpu(params);
        p[0] = c.first;
        p[1] = c.length;
        p[2] = c.value * 0x01010101u;
        p[3] = 0;
        r.bind(0, kBufferOffset + 4u * c.word, kSpan - 4u * c.word);
        r.bind(1, params, 16);
        // what the CPU sees before the dispatch, for the failure report
        r.g.publish();
        r.g.invalidate();
        const uint32_t seenP[3] = {p[0], p[1], p[2]}, seenW = *r.g.cpu(kBufferOffset);
        const uint32_t threads = (c.first + c.length + 3) / 4;
        const bool ran = r.dispatch(threads);
        const uint64_t lo = 4ull * c.word + c.first, hi = lo + c.length;
        uint32_t wrong = 0;
        uint64_t firstBad = 0, lastBad = 0;
        for (uint64_t i = 0; i < kSpan; ++i) {
            const uint8_t want = i >= lo && i < hi ? c.value : uint8_t(i * 7 + 3);
            if (vram_byte(r.g, kBufferOffset + i) != want) {
                if (!wrong++) firstBad = i;
                lastBad = i;
            }
        }
        const bool pass = ran && !wrong;
        printf("  fill bytes [%llu, %llu) with 0x%02x: %u threads, %s", (unsigned long long)lo,
               (unsigned long long)hi, c.value, threads, pass ? "PASS" : "FAIL");
        if (wrong)
            printf(" (%u wrong bytes in [%llu, %llu], first = 0x%02x; before the dispatch the CPU read params "
                   "%u/%u/0x%08x, first word 0x%08x)",
                   wrong, (unsigned long long)firstBad, (unsigned long long)lastBad,
                   vram_byte(r.g, kBufferOffset + firstBad), seenP[0], seenP[1], seenP[2], seenW);
        printf("\n");
        failures += !pass;
    }
    return failures;
}

} // namespace

namespace {
int run_checks(Gpu &g, Ring &ring, const Kernel &k);
}

int gfx_run_kernel(const Bus &bus, const char *fwDir, const char *chip, bool direct, const char *path,
                   const char *check) {
    if (strcmp(check, "fill-buffer") != 0) {
        fprintf(stderr, "unknown check %s (have: fill-buffer)\n", check);
        return 2;
    }
    Kernel k;
    if (!load_paco(path, k)) return 1;
    static_assert(kBufferOffset + (128u << 10) <= kTocOffset, "buffers overlap the SMU table");
    static_assert(kBufferSpace >= (128u << 10));
    printf("%s: %u dwords, threadgroup %ux%ux%u, buffers 0x%x, RSRC1 0x%08x RSRC2 0x%08x\n", path, k.h.code_dw,
           k.h.local[0], k.h.local[1], k.h.local[2], k.h.buffer_mask, k.h.rsrc1, k.h.rsrc2);
    Gpu g{bus};
    Ring ring{g};
    if (!bring_up(g, ring, fwDir, chip, direct)) return 1;
    return run_checks(g, ring, k);
}

int gfx_client_run_kernel(const Bus &bus, const char *path, const char *check) {
    if (strcmp(check, "fill-buffer") != 0) {
        fprintf(stderr, "unknown check %s (have: fill-buffer)\n", check);
        return 2;
    }
    Kernel k;
    if (!load_paco(path, k)) return 1;
    Gpu g{bus};
    g.fbStart = bus.fbMc;
    g.area = bus.area;
    Ring ring{g};
    ring.ib = true;
    printf("Client area at aperture offset 0x%llx (MC 0x%llx); work goes through the kernel's ring\n",
           (unsigned long long)g.area, (unsigned long long)g.mc(0));
    return run_checks(g, ring, k);
}

// The client area: VRAM the kernel tells clients (the Metal plug-in,
// client-run) they may use. It starts above the scanout surface the display
// commands put at 16 MiB and ends at this tool's area at the top.
constexpr uint64_t kClientOffset = 64u << 20;

int gfx_init(const Bus &bus, const char *fwDir, const char *chip, bool direct, Handoff &out) {
    Gpu g{bus};
    Ring ring{g};
    if (!bring_up(g, ring, fwDir, chip, direct)) return 1;
    *g.cpu(kWritebackOffset + kKernelFenceSlot) = 0;
    g.publish();
    out = {g.area + kRingOffset, kRingBytes / 4, ring.wptr & Ring::kMask, g.area + kWritebackOffset + kKernelFenceSlot,
           0, g.fbStart, kClientOffset, g.area - kClientOffset, gart_mc(g), g.area + kGartTableOffset, kGartPages};
    return 0;
}

namespace {
// Atomic probes, one lane each. The first ANDs then ORs a byte into a word
// and adds 1 to the next, all without returning the old value: atomics the
// L2 treats as plain writes leave 0x0000aa00 and 1. The second adds 1 with
// GLC and stores the old value it got back; on a card where atomics don't
// execute, that wait never ends and hangs the GPU, so it runs last.
constexpr uint64_t kAtomicShaderOffset = kShaderOffset + 8192;
constexpr uint64_t kAtomicReturnShaderOffset = kAtomicShaderOffset + 256;
constexpr uint64_t kAtomicOffset = kParamOffset + 3072;
constexpr uint32_t kAtomicShader[] = {
    0x7e000200, 0x7e020201, 0x7e0402ff, 0xffff00ff, 0xdd200000, 0x00000200, 0xbf8c0070,
    0x7e0602ff, 0x0000aa00, 0xdd240000, 0x00000300, 0xbf8c0070, 0x32000084, 0x38020280,
    0x7e0a0281, 0xdd080000, 0x00000500, 0xbf8c0070, 0xbf810000,
};
constexpr uint32_t kAtomicReturnShader[] = {
    0x7e000200, 0x7e020201, 0x7e0402ff, 0xffff00ff, 0xdd200000, 0x00000200, 0xbf8c0070, 0x7e0602ff,
    0x0000aa00, 0xdd240000, 0x00000300, 0xbf8c0070, 0x32000084, 0x38020280, 0x7e0a0281, 0xdd090000,
    0x04000500, 0xbf8c0070, 0x32000084, 0x38020280, 0xdc700000, 0x00000400, 0xbf8c0070, 0xbf810000,
};

bool atomic_probe_once(Runner &r, const char *label, bool withReturn) {
    Gpu &g = r.g;
    const uint64_t pgm = withReturn ? kAtomicReturnShaderOffset : kAtomicShaderOffset;
    const uint32_t *code = withReturn ? kAtomicReturnShader : kAtomicShader;
    const size_t words = withReturn ? sizeof kAtomicReturnShader / 4 : sizeof kAtomicShader / 4;
    for (size_t i = 0; i < words; ++i) *g.cpu(pgm + 4 * i) = code[i];
    volatile uint32_t *w = g.cpu(kAtomicOffset);
    w[0] = 0x11223344;
    w[1] = 0x55667788;
    w[2] = 0xdeadbeef;
    const uint64_t a = g.mc(kAtomicOffset);
    static const uint32_t local[3] = {1, 1, 1};
    const bool ran = r.dispatch_raw(pgm, 0x002c0041, 2u << 1, local, 1, {uint32_t(a), uint32_t(a >> 32)});
    g.invalidate();
    const uint32_t v0 = w[0], v1 = w[1], v2 = w[2];
    const bool ok = ran && v0 == 0x1122aa44 && v1 == 0x55667789 && (!withReturn || v2 == 0x55667788);
    printf("  %-28s %s: and+or 0x%08x (want 0x1122aa44), add 0x%08x (want 0x55667789)", label, ok ? "PASS" : "FAIL", v0,
           v1);
    if (withReturn) printf(", returned 0x%08x (want 0x55667788)", v2);
    printf("\n");
    return ok;
}

// Checks that shader atomics read memory. If they don't and the registers
// are ours to write (root), tries settings that change how the L2 handles
// them, and keeps the first that works. Only atomics without a return value
// are tried here, since a lost return hangs the GPU.
int atomic_probe(Runner &r) {
    Gpu &g = r.g;
    const bool canWrite = g.bus.wr != nullptr;
    if (canWrite)
        printf("Atomics, no return value (TCC_EXE_DISABLE 0x%08x TCC_CTRL 0x%08x TCP_CNTL 0x%08x SH_MEM_CONFIG 0x%08x):\n",
               g.rd(mmTCC_EXE_DISABLE), g.rd(mmTCC_CTRL), g.rd(mmTCP_CNTL), g.rd(mmSH_MEM_CONFIG));
    else
        printf("Atomics, no return value:\n");
    if (atomic_probe_once(r, "as set up", false)) return 0;
    if (!canWrite) return 1;
    const uint32_t exe = g.rd(mmTCC_EXE_DISABLE), shMem = g.rd(mmSH_MEM_CONFIG);
    const uint32_t shMemBase = shMem & ~(3u << 5 | 3u << 8);
    const uint32_t nc = shMemBase | MTYPE_NC << 5 | MTYPE_NC << 8, cc = shMemBase | MTYPE_CC << 5 | MTYPE_CC << 8;
    struct Variant {
        const char *label;
        uint32_t exe, shMem;
    };
    const Variant variants[] = {
        {"MTYPE NC", exe, nc},
        {"MTYPE CC", exe, cc},
        {"TCC_EXE_DISABLE bit 1 off", exe & ~2u, shMem},
        {"TCC_EXE_DISABLE bit 1 on", exe | 2u, shMem},
        {"MTYPE NC, EXE_DISABLE on", exe | 2u, nc},
    };
    for (const Variant &v : variants) {
        g.wr(mmTCC_EXE_DISABLE, v.exe);
        g.wr(mmSRBM_GFX_CNTL, 0);
        g.wr(mmSH_MEM_CONFIG, v.shMem);
        if (atomic_probe_once(r, v.label, false)) {
            printf("  Keeping \"%s\" for the fill checks\n", v.label);
            return 1;
        }
    }
    g.wr(mmTCC_EXE_DISABLE, exe);
    g.wr(mmSH_MEM_CONFIG, shMem);
    printf("  No setting made atomics work\n");
    return 1;
}

int run_checks(Gpu &g, Ring &ring, const Kernel &k) {
    for (uint32_t i = 0; i < k.h.code_dw; ++i) *g.cpu(kShaderOffset + 4u * i) = k.code[i];
    for (uint32_t i = 0; i < PACO_TABLE_SLOTS * PACO_TABLE_ENTRY_BYTES / 4; ++i) *g.cpu(kTableOffset + 4u * i) = 0;
    Runner r{g, ring, k};
    // Pass 1 reuses one binding table and parameter block, so it fails if a
    // GPU cache keeps an earlier case's values; pass 2 gives every case its own.
    printf("\n===== Results =====\n");
    int failures = atomic_probe(r);
    printf("Fill buffer, pass 1 (one binding table, rewritten for every case):\n");
    failures += check_fill_buffer(r, false);
    // Clear the per-case slots first, so values left by an earlier run cannot
    // pass for ones written now.
    for (uint64_t off = kTableOffset; off < kParamOffset + 4096; off += 4) *g.cpu(off) = 0xFFFFFFFF;
    g.publish();
    printf("Fill buffer, pass 2 (a fresh binding table and parameters for every case):\n");
    failures += check_fill_buffer(r, true);
    printf("Atomic with a return value (last, since a lost return hangs the GPU):\n");
    failures += !atomic_probe_once(r, "add with GLC", true);
    printf(failures ? "\nRESULT: %d check(s) failed\n" : "\nRESULT: all checks passed, the Metal kernel ran on the GPU.\n", failures);
    return failures ? 1 : 0;
}
} // namespace

} // namespace pectin::amdgpu

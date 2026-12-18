#pragma once
#include "kshim.h"
struct pci_dev { uint16_t device, subsystem_vendor, subsystem_device; uint8_t revision; };
struct atom_context { uint8_t *bios; void *pectin; };
struct amdgpu_dpm_thermal {
    int min_temp, max_temp, edge_min_temp, sw_ctf_threshold, min_mem_temp, max_mem_crit_temp, max_mem_emergency_temp,
        min_hotspot_temp, max_hotspot_crit_temp, max_hotspot_emergency_temp, max_edge_emergency_temp;
};
struct amdgpu_dpm { struct amdgpu_dpm_thermal thermal; };
struct amdgpu_pm { uint32_t pcie_gen_mask, pcie_mlw_mask, pp_feature; bool ac_power, no_fan, dpm_enabled; struct amdgpu_dpm dpm; };
struct amdgpu_mode_info { struct atom_context *atom_context; };
struct amdgpu_gmc { uint32_t vram_width, vram_type; };
struct amdgpu_cu_info { uint32_t number; };
struct amdgpu_gfx_config { uint32_t max_shader_engines; };
struct amdgpu_gfx { struct amdgpu_cu_info cu_info; struct amdgpu_gfx_config config; };
struct amdgpu_powerplay { void *pp_handle; };
struct amdgpu_clock_spll { uint32_t reference_freq; };
struct amdgpu_clock { struct amdgpu_clock_spll spll; };
struct amdgpu_device {
    uint32_t family;
    struct amdgpu_clock clock;
    void *pectin;
    struct pci_dev *pdev;
    int asic_type;
    struct amdgpu_mode_info mode_info;
    struct device *dev;
    struct amdgpu_pm pm;
    struct mutex grbm_idx_mutex;
    struct amdgpu_gmc gmc;
    uint32_t pg_flags, cg_flags;
    struct amdgpu_powerplay powerplay;
    bool in_suspend;
    struct amdgpu_gfx gfx;
};
#define AMDGPU_VRAM_TYPE_GDDR5 5
int amdgpu_atom_execute_table(struct atom_context *ctx, int index, uint32_t *params, int params_size);
bool amdgpu_atom_parse_data_header(struct atom_context *ctx, int index, uint16_t *size, uint8_t *frev, uint8_t *crev,
                                   uint16_t *data_start);
bool amdgpu_atom_parse_cmd_header(struct atom_context *ctx, int index, uint8_t *frev, uint8_t *crev);
uint32_t amdgpu_asic_get_xclk(struct amdgpu_device *adev);
void amdgpu_gfx_rlc_enter_safe_mode(struct amdgpu_device *adev, int xcc);
void amdgpu_gfx_rlc_exit_safe_mode(struct amdgpu_device *adev, int xcc);
/* polaris10 kickers */
#define ASICID_IS_P20(did, rid)		(((did == 0x67DF) && \
					 ((rid == 0xE3) || \
					  (rid == 0xE4) || \
					  (rid == 0xE5) || \
					  (rid == 0xE7) || \
					  (rid == 0xEF))) || \
					 ((did == 0x6FDF) && \
					 ((rid == 0xE7) || \
					  (rid == 0xEF) || \
					  (rid == 0xFF))))

/* polaris11 kickers */
#define ASICID_IS_P21(did, rid)		(((did == 0x67EF) && \
					 ((rid == 0xE0) || \
					  (rid == 0xE5))) || \
					 ((did == 0x67FF) && \
					 ((rid == 0xCF) || \
					  (rid == 0xEF) || \
					  (rid == 0xFF))))

/* polaris12 kickers */
#define ASICID_IS_P23(did, rid)		(((did == 0x6987) && \
					 ((rid == 0xC0) || \
					  (rid == 0xC1) || \
					  (rid == 0xC3) || \
					  (rid == 0xC7))) || \
					 ((did == 0x6981) && \
					 ((rid == 0x00) || \
					  (rid == 0x01) || \
					  (rid == 0x10))))

#define ASICID_IS_P30(did, rid)		((did == 0x67DF) && \
					((rid == 0xE1) || \
					 (rid == 0xF7)))

#define ASICID_IS_P31(did, rid)		((did == 0x67EF) && \
					((rid == 0xE2)))

struct amdgpu_irq_src;
struct amdgpu_iv_entry;
struct amdgpu_irq_src_funcs {
    int (*process)(struct amdgpu_device *adev, struct amdgpu_irq_src *source, struct amdgpu_iv_entry *entry);
};
struct amdgpu_irq_src { const struct amdgpu_irq_src_funcs *funcs; };
#define AMDGPU_IRQ_CLIENTID_LEGACY 0
static inline int amdgpu_irq_add_id(struct amdgpu_device *a, unsigned c, unsigned s, struct amdgpu_irq_src *src) { return 0; }
struct amdgpu_iv_entry { unsigned client_id, src_id, src_data[4]; };
#define AMDGPU_SWCTF_EXTRA_DELAY 50
#define SOC15_IH_CLIENTID_THM 0
#define SOC15_IH_CLIENTID_ROM_SMUIO 0
#define SOC15_IH_CLIENTID_MP1 0
static inline bool amdgpu_passthrough(struct amdgpu_device *a) { return false; }
enum amd_ip_block_type_shim { AMD_IP_BLOCK_TYPE_UVD_SHIM };
static inline int amdgpu_device_ip_set_powergating_state(void *a, int t, int s) { return 0; }
static inline int amdgpu_device_ip_set_clockgating_state(void *a, int t, int s) { return 0; }
#define PAGE_SIZE 4096
#define AMDGPU_GEM_DOMAIN_VRAM 4
struct amdgpu_bo;
int amdgpu_bo_create_kernel(struct amdgpu_device *a, unsigned long size, int align, uint32_t domain, struct amdgpu_bo **bo, uint64_t *gpu, void **cpu);
void amdgpu_bo_free_kernel(struct amdgpu_bo **bo, uint64_t *gpu, void **cpu);
int amdgpu_ucode_init_bo(struct amdgpu_device *a);
static inline bool amdgpu_sriov_vf(struct amdgpu_device *a) { return false; }
extern int amdgpu_dpm;
static inline bool amdgpu_sriov_is_pp_one_vf(struct amdgpu_device *a) { return false; }

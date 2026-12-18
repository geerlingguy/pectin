/* hwmgr.c names every SMU family; only Polaris is built here. */
#include "hwmgr.h"
const struct pp_smumgr_func ci_smu_funcs, smu8_smu_funcs, iceland_smu_funcs, tonga_smu_funcs, fiji_smu_funcs,
    vegam_smu_funcs, vega10_smu_funcs, vega12_smu_funcs, vega20_smu_funcs, smu10_smu_funcs;
int vega10_hwmgr_init(struct pp_hwmgr *h) { (void)h; return -EINVAL; }
int vega12_hwmgr_init(struct pp_hwmgr *h) { (void)h; return -EINVAL; }
int vega20_hwmgr_init(struct pp_hwmgr *h) { (void)h; return -EINVAL; }
int smu10_init_function_pointers(struct pp_hwmgr *h) { (void)h; return -EINVAL; }
int smu8_init_function_pointers(struct pp_hwmgr *h) { (void)h; return -EINVAL; }
/* PowerPlay table v0 (pre-Tonga) and sysfs/BACO pieces are not built. */
const struct pp_table_func pptable_funcs;
int pp_tables_get_num_of_entries(struct pp_hwmgr *h, unsigned long *n) { (void)h; *n = 0; return -EINVAL; }
int pp_tables_get_entry(struct pp_hwmgr *h, unsigned long i, struct pp_power_state *ps,
                        int (*f)(struct pp_hwmgr *, struct pp_power_state *, unsigned int,
                                 const void *, const void *, const void *, const void *)) {
    (void)h; (void)i; (void)ps; (void)f; return -EINVAL;
}
const char *const amdgpu_pp_profile_name[10] = {"BOOTUP_DEFAULT", "3D_FULL_SCREEN", "POWER_SAVING", "VIDEO", "VR", "COMPUTE", "CUSTOM"};
int smu7_get_bamaco_support(struct pp_hwmgr *h) { (void)h; return 0; }

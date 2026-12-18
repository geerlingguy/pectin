/* Human-readable dump of what powerplay derived from the VBIOS and built for the SMC. */
#include "amdgpu.h"
#include "pp_debug.h"
#include "hwmgr.h"
#include "smumgr.h"
#include "smu7_hwmgr.h"
#include "polaris10_smumgr.h"
#include "pectin_pm.h"

#define BE32(x) __builtin_bswap32(x)
#define BE16(x) __builtin_bswap16(x)

static void dep(const char *what, const struct phm_ppt_v1_clock_voltage_dependency_table *t) {
    if (!t) { printf("  %s: none\n", what); return; }
    printf("  %s:", what);
    for (unsigned i = 0; i < t->count; ++i) printf(" %u MHz@%u mV", t->entries[i].clk / 100, t->entries[i].vddc);
    printf("\n");
}

void pectin_pm_dump(struct pp_hwmgr *hwmgr) {
    const struct phm_ppt_v1_information *ti = (const struct phm_ppt_v1_information *)hwmgr->pptable;
    const struct polaris10_smumgr *smu = (const struct polaris10_smumgr *)hwmgr->smu_backend;
    const struct smu7_hwmgr *data = (const struct smu7_hwmgr *)hwmgr->backend;
    printf("PowerPlay table (after leakage/EVV patching):\n");
    if (!ti) { printf("  not parsed\n"); return; }
    dep("engine clock levels", ti->vdd_dep_on_sclk);
    dep("memory clock levels", ti->vdd_dep_on_mclk);
    if (ti->vddc_lookup_table) {
        printf("  VDDC lookup:");
        for (unsigned i = 0; i < ti->vddc_lookup_table->count; ++i) printf(" %u", ti->vddc_lookup_table->entries[i].us_vdd);
        printf(" mV\n");
    }
    if (ti->cac_dtp_table)
        printf("  TDP %u W, TDC %u A, max power delivery %u W, target temp %u C, operating temp max %u C\n",
               ti->cac_dtp_table->usTDP, ti->cac_dtp_table->usTDC, ti->cac_dtp_table->usMaximumPowerDeliveryLimit,
               ti->cac_dtp_table->usTargetOperatingTemp, ti->cac_dtp_table->usOperatingTempMaxLimit);
    const struct pp_fan_info *fi = &hwmgr->thermal_controller.fanInfo;
    const struct pp_advance_fan_control_parameters *f = &hwmgr->thermal_controller.advanceFanControlParameters;
    printf("  Fan: %s, curve %u.%02u C -> %u.%02u%%, %u.%02u C -> %u.%02u%%, %u.%02u C -> %u.%02u%%, max %u RPM, "
           "target %u C\n", fi->bNoFan ? "none" : "present",
           f->usTMin / 100, f->usTMin % 100, f->usPWMMin / 100, f->usPWMMin % 100, f->usTMed / 100, f->usTMed % 100,
           f->usPWMMed / 100, f->usPWMMed % 100, f->usTHigh / 100, f->usTHigh % 100, f->usPWMHigh / 100,
           f->usPWMHigh % 100, f->usMaxFanRPM, f->ucTargetTemperature);
    (void)data;
    const SMU74_Discrete_DpmTable *t = &smu->smc_state_table;
    printf("SMC DPM table:\n  %u graphics levels:", t->GraphicsDpmLevelCount);
    for (unsigned i = 0; i < t->GraphicsDpmLevelCount && i < SMU74_MAX_LEVELS_GRAPHICS; ++i) {
        const uint32_t mv = BE32(t->GraphicsLevel[i].MinVoltage);
        printf(" %u MHz@%u mV", BE32(t->GraphicsLevel[i].SclkSetting.SclkFrequency) / 100,
               ((mv >> VDDC_SHIFT) & 0x7fff) / VOLTAGE_SCALE);
    }
    printf("\n  %u memory levels:", t->MemoryDpmLevelCount);
    for (unsigned i = 0; i < t->MemoryDpmLevelCount && i < SMU74_MAX_LEVELS_MEMORY; ++i) {
        const uint32_t mv = BE32(t->MemoryLevel[i].MinVoltage);
        printf(" %u MHz@%u mV", BE32(t->MemoryLevel[i].MclkFrequency) / 100, ((mv >> VDDC_SHIFT) & 0x7fff) / VOLTAGE_SCALE);
    }
    printf("\n  temperature limit %u..%u C, VRConfig 0x%x, SystemFlags 0x%x\n", BE16(t->TemperatureLimitLow) / 256,
           BE16(t->TemperatureLimitHigh) / 256, BE32(t->VRConfig), BE32(t->SystemFlags));
    if (data)
        printf("  enabled levels: engine mask 0x%x, memory mask 0x%x\n", data->dpm_level_enable_mask.sclk_dpm_enable_mask,
               data->dpm_level_enable_mask.mclk_dpm_enable_mask);
}

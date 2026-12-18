/* Interface between pectin-amdgpu (C++) and Linux's powerplay (C) for SMU7 DPM. */
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
struct pectin_pm_host {
    void *cookie;
    uint32_t (*rd)(void *cookie, uint32_t dword);            /* MMIO register, dword offset */
    void (*wr)(void *cookie, uint32_t dword, uint32_t value);
    void *atom;                                              /* atom::Context */
    int (*atom_exec)(void *atom, int index, uint32_t *params, int params_size);
    int (*atom_data)(void *atom, int index, uint16_t *offset, uint16_t *size, uint8_t *frev, uint8_t *crev);
    int (*atom_cmd_rev)(void *atom, int index, uint8_t *frev, uint8_t *crev);
    uint8_t *bios;
    uint16_t device, subsystem_vendor, subsystem_device;
    uint8_t revision;
    uint32_t vram_width;
    uint32_t power_limit_w; /* nonzero: package power limit for the SMC (PkgPwrSetLimit) */
    uint32_t sclk_max_mhz;  /* nonzero: engine levels above this clock are disabled */
    int mclk_high;          /* pin memory to its top level */
};
/* Runs what amdgpu's powerplay does at hw_init for a Polaris SMU7 part: reads the
 * PowerPlay table, builds and uploads the SMC DPM tables, enables DPM, thermal
 * protection and the fan controller. Returns 0 on success. */
int pectin_pm_enable(const struct pectin_pm_host *host, int verbose);
#ifdef __cplusplus
}
#endif

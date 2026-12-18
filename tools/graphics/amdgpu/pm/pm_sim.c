/* Offline test: run pectin_pm_enable against a simulated register file and the VBIOS dump. */
#include "pectin_pm.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static uint32_t regs[0x10000];
static uint32_t smc[0x40000 / 4 + 0x1000];
static uint32_t smc_index;
uint32_t sim_rd(void *c, uint32_t r) {
    (void)c;
    if (r == 0x1ad) { /* SMC_IND_DATA_11 */
        uint32_t ix = regs[0x1ac];
        if (ix < 0x40000) return smc[ix / 4];
        return regs[0x8000 + (ix & 0x7fff) / 4];
    }
    if (r == 0x95) return 1; /* SMC_RESP_0: OK */
    return r < 0x10000 ? regs[r] : 0;
}
void sim_wr(void *c, uint32_t r, uint32_t v) {
    (void)c;
    if (r == 0x1ad) {
        uint32_t ix = regs[0x1ac];
        if (ix < 0x40000) smc[ix / 4] = v; else regs[0x8000 + (ix & 0x7fff) / 4] = v;
        return;
    }
    if (r == 0x94) printf("  [sim] SMC msg 0x%x arg 0x%x\n", v, regs[0xa4]);
    if (r < 0x10000) regs[r] = v;
}
int sim_atom_exec(void *a, int index, uint32_t *p, int n);
int sim_atom_data(void *a, int index, uint16_t *o, uint16_t *s, uint8_t *f, uint8_t *c);
int sim_atom_cmd(void *a, int index, uint8_t *f, uint8_t *c);
void *sim_atom_create(uint8_t *bios, size_t n);
int main(int argc, char **argv) {
    FILE *f = fopen(argv[1], "rb");
    static uint8_t bios[65536];
    size_t n = fread(bios, 1, sizeof bios, f);
    fclose(f);
    /* SMU74 firmware header at 0x20000: DpmTable, SoftRegisters, etc. point into SMC RAM */
    for (int i = 0; i < 32; ++i) smc[0x20000 / 4 + i] = 0x30000 + i * 0x800;
    smc[0x20000 / 4 + 0] = 0x00170000; /* Digest.. */
    regs[0x8000 + 0x68 / 4] = 135; /* CG_FDO_CTRL1.FMAX_DUTY100 */
    struct pectin_pm_host h = {0};
    h.rd = sim_rd; h.wr = sim_wr;
    h.atom = sim_atom_create(bios, n);
    h.atom_exec = sim_atom_exec; h.atom_data = sim_atom_data; h.atom_cmd_rev = sim_atom_cmd;
    h.bios = bios; h.device = 0x67ef; h.revision = 0xcf; h.subsystem_vendor = 0x1682; h.subsystem_device = 0x9460;
    h.vram_width = 128;
    int r = pectin_pm_enable(&h, 1);
    printf("pectin_pm_enable -> %d\n", r);
    return 0;
}

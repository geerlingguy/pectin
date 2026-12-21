#pragma once
/* AtomBIOS command table interpreter for AMD GPUs behind PCIe1.
 *
 * Adapted from Linux drivers/gpu/drm/amd/amdgpu/atom.c; see atom_bios.cpp
 * for the origin and license. The interpreter runs the VBIOS command tables
 * from a RAM copy of the option ROM and reaches the GPU only through the
 * register callbacks below. All state lives on the heap.
 */

#include <stdint.h>

namespace pectin::pci::atom {

struct Card {
    void *cookie;
    // Register access by dword index, like amdgpu's RREG32/WREG32.
    uint32_t (*reg_read)(void *cookie, uint32_t reg);
    void (*reg_write)(void *cookie, uint32_t reg, uint32_t value);
};

struct Context;

// Validates the ROM headers and indexes the indirect I/O programs. The
// interpreter keeps a pointer to `bios`, which must outlive the context.
Context *parse(const Card &card, const uint8_t *bios, uint32_t size) noexcept;
void destroy(Context *ctx) noexcept;

// Runs command table `index`. Returns 0 on success.
int execute_table(Context *ctx, int index, uint32_t *params, int params_size) noexcept;

// Runs ASIC_Init with the default engine and memory clocks from the
// FirmwareInfo table, as amdgpu_atom_asic_init() does. Returns 0 on success.
int asic_init(Context *ctx) noexcept;

// Default engine and memory clocks from FirmwareInfo, in 10 kHz units.
void default_clocks(const Context *ctx, uint32_t *sclk, uint32_t *mclk) noexcept;

// Master table lookups, as amdgpu_atom_parse_cmd_header/parse_data_header.
bool command_revision(const Context *ctx, int index, uint8_t *frev, uint8_t *crev) noexcept;
bool data_table(const Context *ctx, int index, uint16_t *offset, uint16_t *size, uint8_t *frev,
                uint8_t *crev) noexcept;

// The FB scratch area that ATOM_ARG_FB operands and I2C transactions use.
const uint8_t *scratch(const Context *ctx, uint32_t *bytes) noexcept;

// Number of command tables run and problems seen during the last call.
unsigned tables_run(const Context *ctx) noexcept;
unsigned errors(const Context *ctx) noexcept;

} // namespace pectin::pci::atom

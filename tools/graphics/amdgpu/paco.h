/*
 * PACO: a compiled Polaris compute kernel, as pectin-aco writes it and
 * `pectin-amdgpu run-kernel` loads it. Little-endian; the header is followed
 * by code_dw dwords of gfx803 machine code.
 *
 * Kernel ABI (see aco/pectin_aco.c):
 *   s[0:1]  VRAM address of the binding table: PACO_TABLE_SLOTS entries of
 *           PACO_TABLE_ENTRY_BYTES { address lo, address hi, size, 0 },
 *           indexed by Metal [[buffer(n)]] slot
 *   s[2:4]  grid size in threadgroups (x, y, z)
 *   s5..s7  threadgroup id (x, y, z), loaded by the hardware (TGID_*_EN)
 *   v0..v2  thread position in the threadgroup (TIDIG_COMP_CNT 2)
 */
#ifndef PECTIN_PACO_H
#define PECTIN_PACO_H

#include <stdint.h>

#define PACO_MAGIC 0x4f434150u /* "PACO" */
#define PACO_VERSION 1u
#define PACO_USER_SGPRS 5u
#define PACO_TABLE_SLOTS 32u
#define PACO_TABLE_ENTRY_BYTES 16u

struct paco_header {
   uint32_t magic;
   uint32_t version;
   uint32_t rsrc1;          /* COMPUTE_PGM_RSRC1 */
   uint32_t rsrc2;          /* COMPUTE_PGM_RSRC2 */
   uint32_t code_dw;
   uint32_t local[3];       /* threadgroup size the kernel was compiled for */
   uint32_t user_sgprs;
   uint32_t buffer_mask;    /* Metal buffer slots the kernel uses */
   uint32_t lds_bytes;
   uint32_t scratch_bytes_per_wave;
   uint32_t num_sgprs;
   uint32_t num_vgprs;
   uint32_t write_mask;     /* buffer slots the kernel may store to or atomically update */
   uint32_t reserved;
};

#endif

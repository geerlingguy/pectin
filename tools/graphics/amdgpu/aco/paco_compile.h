/*
 * paco_compile: AIR kernel -> gfx803 machine code (paco_compile.c).
 * Not thread-safe: callers compile one kernel at a time.
 */
#ifndef PECTIN_PACO_COMPILE_H
#define PECTIN_PACO_COMPILE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "paco.h"

#ifdef __cplusplus
extern "C" {
#endif

struct paco_kernel {
   struct paco_header h;
   uint32_t *code; /* h.code_dw dwords, malloc'd */
   bool disasm;    /* print ACO's disassembly to stdout */
   uint32_t tg_mask; /* out: [[threadgroup(n)]] buffer arguments the kernel declares */
};

/* Compiles the kernel function 'kernel' of an AIR module for a fixed
 * threadgroup size. tg_len: PACO_MAX_TG_BUFFERS lengths in bytes bound
 * with setThreadgroupMemoryLength:atIndex: (NULL: the sizes the AIR
 * declares). On failure returns false with a reason in err. */
#define PACO_MAX_TG_BUFFERS 31
bool paco_compile(const void *air, size_t air_size, const char *kernel, const unsigned local[3],
                  const uint32_t *tg_len, bool print_nir, bool disasm, struct paco_kernel *out, char *err,
                  size_t errlen);
void paco_kernel_free(struct paco_kernel *k);

#ifdef __cplusplus
}
#endif

#endif

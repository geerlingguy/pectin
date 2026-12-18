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
};

/* Compiles the kernel function 'kernel' of an AIR module for a fixed
 * threadgroup size. On failure returns false with a reason in err. */
bool paco_compile(const void *air, size_t air_size, const char *kernel, const unsigned local[3], bool print_nir,
                  bool disasm, struct paco_kernel *out, char *err, size_t errlen);
void paco_kernel_free(struct paco_kernel *k);

#ifdef __cplusplus
}
#endif

#endif

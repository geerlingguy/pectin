/* [[threads_per_grid]] is the size given to dispatchThreads:, also when it ends in partial threadgroups.
 * The kernels of grid.ll must store the words mfcs_dispatch writes for the grid, and those must be right. */
#include "mfcs.c"
#include "mfv3d_offline.h"

static struct mf_offline gpu;

/* Every value the kernel stores is component i of the grid in the parameter block, in order. */
static bool
stores_grid(const nir_shader *s, unsigned want)
{
   unsigned n = 0;
   nir_foreach_function_impl(impl, s)
      nir_foreach_block(block, impl)
         nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_intrinsic)
               continue;
            nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
            if (in->intrinsic != nir_intrinsic_store_ssbo)
               continue;
            for (unsigned c = 0; c < in->src[0].ssa->num_components; c++, n++) {
               nir_scalar v = nir_scalar_resolved(in->src[0].ssa, c);
               if (nir_scalar_is_alu(v) && nir_scalar_alu_op(v) == nir_op_u2u16)
                  v = nir_scalar_chase_alu_src(v, 0);
               v = nir_scalar_chase_movs(v);
               if (!nir_scalar_is_intrinsic(v) || nir_scalar_intrinsic_op(v) != nir_intrinsic_load_ubo)
                  return false;
               const nir_intrinsic_instr *load = nir_def_as_intrinsic(v.def);
               if (nir_src_as_uint(load->src[0]) != MFCS_PARAM_UBO ||
                   nir_src_as_uint(load->src[1]) + 4 * v.comp != PARAM_GRID + 4 * n)
                  return false;
            }
         }
   return n == want;
}

int
main(void)
{
   mf_offline_init(&gpu);
   FILE *f = fopen("grid.bc", "rb");
   if (!f || !mfcs_init_backend(&mf_offline_ops, &gpu))
      return 1;
   static uint8_t bc[1 << 16];
   const size_t size = fread(bc, 1, sizeof(bc), f);
   fclose(f);

   static const struct { const char *name; unsigned stored; } kernels[] = {
      { "grid_uint3", 3 }, { "grid_uint", 1 }, { "grid_ushort2", 2 },
   };
   static const struct { uint32_t groups[3], local[3], grid[3], want[3]; } cases[] = {
      { { 7, 1, 1 }, { 16, 1, 1 }, { 100, 1, 1 }, { 100, 1, 1 } },
      { { 7, 5, 2 }, { 16, 8, 2 }, { 100, 37, 3 }, { 100, 37, 3 } },
      { { 4, 2, 2 }, { 16, 8, 2 }, { 64, 16, 4 }, { 64, 16, 4 } },
      { { 4, 2, 1 }, { 32, 32, 1 }, { 100, 37, 1 }, { 100, 37, 1 } },   /* more than V3D's 256 threads */
      { { 3, 2, 1 }, { 16, 8, 2 }, { 0 }, { 48, 16, 2 } },              /* dispatchThreadgroups: */
   };
   struct mf_bo *out = mf_bo_create(&g_dev, 4096, "out");
   unsigned failures = 0;
   for (unsigned k = 0; k < ARRAY_SIZE(kernels); k++) {
      char err[256] = "";
      struct mfcs_pipeline *p = mfcs_pipeline_create(bc, size, kernels[k].name, NULL, err, sizeof(err));
      if (!p || !stores_grid(p->tmpl, kernels[k].stored)) {
         printf("FAIL %s: does not store the grid %s\n", kernels[k].name, err);
         failures++;
         continue;
      }
      for (unsigned i = 0; i < ARRAY_SIZE(cases); i++) {
         struct mfcs_bindings b = { .buffers[0] = { .handle = out->handle, .va = out->offset, .size = out->size } };
         const bool ok = mfcs_dispatch(p, &b, cases[i].groups, cases[i].local,
                                       cases[i].grid[0] ? cases[i].grid : NULL, err, sizeof(err));
         const uint32_t *got = (const uint32_t *)((const uint8_t *)g_scratch->map + PARAM_GRID);
         if (!ok || memcmp(got, cases[i].want, sizeof(cases[i].want))) {
            printf("FAIL %s, case %u: %u %u %u %s\n", kernels[k].name, i, got[0], got[1], got[2], err);
            failures++;
         }
      }
      mfcs_pipeline_destroy(p);
   }
   if (!failures)
      puts("PASS threads_per_grid with full and partial threadgroups");
   return failures != 0;
}

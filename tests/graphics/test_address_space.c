/* A buffer argument without "air.address_space" in its metadata is bound by its pointer type.
 * Each function of address_space.ll must reach its buffers the way it would with the entry. */
#include "mfcs.c"
#include "mfv3d_offline.h"

static struct mf_offline gpu;

struct access {
   unsigned ubo[2], ssbo_store, shared_store;   /* ubo: loads from buffers 0 and 1 */
};

static struct access
count_access(const nir_shader *s)
{
   struct access a = { 0 };
   nir_foreach_function_impl(impl, s)
      nir_foreach_block(block, impl)
         nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_intrinsic)
               continue;
            nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
            if (in->intrinsic == nir_intrinsic_load_ubo && nir_src_is_const(in->src[0]) &&
                nir_src_as_uint(in->src[0]) < 2)
               a.ubo[nir_src_as_uint(in->src[0])]++;
            a.ssbo_store += in->intrinsic == nir_intrinsic_store_ssbo;
            a.shared_store += in->intrinsic == nir_intrinsic_store_shared;
         }
   return a;
}

int
main(void)
{
   mf_offline_init(&gpu);
   FILE *f = fopen("address_space.bc", "rb");
   if (!f || !mfcs_init_backend(&mf_offline_ops, &gpu))
      return 1;
   static uint8_t bc[1 << 16];
   const size_t size = fread(bc, 1, sizeof(bc), f);
   fclose(f);

   static const struct {
      const char *name;
      uint32_t buffers, threadgroup;
      struct access want;
   } cases[] = {
      { "space_fragment", 0x3, 0x0, { .ubo = { 1, 1 } } },
      { "space_kernel", 0x3, 0x1, { .ubo = { 0, 1 }, .ssbo_store = 1, .shared_store = 1 } },
   };
   unsigned failures = 0;
   for (unsigned i = 0; i < ARRAY_SIZE(cases); i++) {
      struct mf_air_varyings v = { 0 };
      struct mf_air_info info = { 0 };
      char err[256] = "";
      nir_shader *s = mf_air_to_nir(&g_dev, bc, size, cases[i].name, NULL, &v, &info, err, sizeof(err));
      const struct access a = s ? count_access(s) : (struct access){ 0 };
      if (!s || info.buffer_mask != cases[i].buffers || info.tg_buffer_mask != cases[i].threadgroup ||
          memcmp(&a, &cases[i].want, sizeof(a))) {
         printf("FAIL %s: buffers 0x%x, threadgroup 0x%x, loads %u %u, stores %u, threadgroup stores %u %s\n",
                cases[i].name, info.buffer_mask, info.tg_buffer_mask, a.ubo[0], a.ubo[1], a.ssbo_store,
                a.shared_store, err);
         failures++;
      }
      ralloc_free(s);
   }
   struct mf_air_varyings v = { 0 };
   struct mf_air_info info = { 0 };
   char err[256] = "";
   nir_shader *none = mf_air_to_nir(&g_dev, bc, size, "space_none", NULL, &v, &info, err, sizeof(err));
   if (none || !strstr(err, "unsupported buffer address space 0")) {
      printf("FAIL space_none: %s\n", none ? "accepted" : err);
      ralloc_free(none);
      failures++;
   }
   if (!failures)
      puts("PASS buffers without air.address_space are bound by their pointer type");
   return failures != 0;
}

/* RG11B10Float as a render target and a texture, and vertex functions that take the amplification arguments,
 * whose only values on V3D are view 0 of 1. */
#include "mfcs.c"
#include "mfv3d_offline.h"

static struct mf_offline gpu;
static unsigned failures;
#define CHECK(c, ...)                                                       \
   do {                                                                     \
      if (!(c)) {                                                           \
         failures++;                                                        \
         printf("FAIL line %d: ", __LINE__);                                \
         printf(__VA_ARGS__);                                               \
         puts("");                                                          \
      }                                                                     \
   } while (0)

/* The constant that channel c of the position is, or -1. */
static double
position_channel(nir_shader *s, unsigned c)
{
   nir_foreach_function_impl(impl, s)
      nir_foreach_block(block, impl)
         nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_intrinsic)
               continue;
            nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
            if (in->intrinsic != nir_intrinsic_store_deref ||
                nir_intrinsic_get_var(in, 0)->data.location != VARYING_SLOT_POS)
               continue;
            nir_scalar v = nir_scalar_resolved(in->src[1].ssa, c);
            return nir_scalar_is_const(v) ? nir_scalar_as_float(v) : -1;
         }
   return -1;
}

int
main(void)
{
   mf_offline_init(&gpu);
   FILE *f = fopen("targets.bc", "rb");
   if (!f || !mfcs_init_backend(&mf_offline_ops, &gpu))
      return 1;
   static uint8_t bc[1 << 16];
   const size_t size = fread(bc, 1, sizeof(bc), f);
   fclose(f);

   char err[512] = "";
   struct mfrp_pipeline_desc d = {
      .vs_bitcode = bc, .vs_size = size, .vs_name = "amplified_vertex",
      .fs_bitcode = bc, .fs_size = size, .fs_name = "texture_fragment",
      .color[0] = { .pixel_format = 92, .write_mask = 15, .blend = 1, .src_rgb = 8, .dst_rgb = 9, .src_a = 10 },
      .rasterization_enabled = 1, .sample_count = 1,
   };
   struct mfrp_pipeline *p = mfrp_pipeline_create(&d, err, sizeof(err));
   CHECK(p, "%s", err);
   if (p) {
      nir_shader *vs = rp_clone_template(&p->vs);
      nir_opt_constant_folding(vs);
      const double id = position_channel(vs, 0), views = position_channel(vs, 1);
      CHECK(id == 0 && views == 1, "amplification id %g, count %g", id, views);
      ralloc_free(vs);
      struct mf_bo *rt = mf_bo_create(&g_dev, 64 * 64 * 4, "target"), *tex = mf_bo_create(&g_dev, 64 * 64 * 4, "texture");
      struct mfrp_pass_desc pd = {
         .width = 64, .height = 64,
         .color[0] = { .pixel_format = 92, .handle = rt->handle, .va = rt->offset, .width = 64, .height = 64,
                       .pitch = 256, .load = 2, .store = 1 },
      };
      struct mfrp_pass *ps = mfrp_pass_begin(&pd, err, sizeof(err));
      CHECK(ps, "%s", err);
      struct mfrp_draw_state st = {
         .pipeline = p, .viewport = { 0, 0, 64, 64, 0, 1 }, .depth_compare = 7,
         .fs.textures[0] = { .pixel_format = 92, .handle = tex->handle, .va = tex->offset, .width = 64, .height = 64,
                             .pitch = 256 },
      };
      const struct mfrp_draw draw = { .primitive = 3, .vertex_count = 3, .instance_count = 1 };
      CHECK(ps && mfrp_draw(ps, &st, &draw, err, sizeof(err)), "draw: %s", err);
      uint64_t us;
      CHECK(ps && mfrp_pass_end(ps, &us, err, sizeof(err)), "pass: %s", err);
      mfrp_pipeline_destroy(p);
   }
   /* the target has no alpha: 1, 1 - 1 and min(As, 1 - 1) */
   CHECK(rp_target_blend_factor(MF_FORMAT_RG11B10F, 8) == 1 && !rp_target_blend_factor(MF_FORMAT_RG11B10F, 9) &&
         !rp_target_blend_factor(MF_FORMAT_RG11B10F, 10) && rp_target_blend_factor(MF_FORMAT_RGBA16F, 8) == 8,
         "blend factors of the target's alpha");
   if (!failures)
      puts("PASS RG11B10Float targets and textures, and vertex amplification arguments");
   return failures != 0;
}

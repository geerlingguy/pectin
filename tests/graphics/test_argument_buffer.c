/* Shaders follow buffer addresses they read from an argument buffer, and a job lists the buffers that
 * useResource: named, as nothing else tells it what those addresses reach. Textures and samplers in one
 * get slots of their own, for the caller to bind. */
#include "mfcs.c"
#include "air_reflect.h"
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

static unsigned
count(const nir_shader *s, nir_intrinsic_op op)
{
   unsigned n = 0;
   nir_foreach_function_impl(impl, s)
      nir_foreach_block(block, impl)
         nir_foreach_instr(instr, block)
            n += instr->type == nir_instr_type_intrinsic && nir_instr_as_intrinsic(instr)->intrinsic == op;
   return n;
}

static int
position(const uint32_t *handles, uint32_t n, uint32_t handle)
{
   for (uint32_t i = 0; i < n; i++)
      if (handles[i] == handle)
         return (int)i;
   return -1;
}

static struct mfcs_buffer
binding(const struct mf_bo *bo)
{
   return (struct mfcs_buffer){ .handle = bo->handle, .va = bo->offset, .size = bo->size };
}

int
main(void)
{
   mf_offline_init(&gpu);
   FILE *f = fopen("argument_buffer.bc", "rb");
   if (!f || !mfcs_init_backend(&mf_offline_ops, &gpu))
      return 1;
   static uint8_t bc[1 << 16];
   const size_t size = fread(bc, 1, sizeof(bc), f);
   fclose(f);

   struct mf_bo *args = mf_bo_create(&g_dev, 4096, "arguments");
   struct mf_bo *data[MF_MAX_JOB_BOS + 1];
   struct mfcs_buffer used[MF_MAX_JOB_BOS + 1];
   for (unsigned i = 0; i < ARRAY_SIZE(data); i++) {
      data[i] = mf_bo_create(&g_dev, 4096, "data");
      used[i] = binding(data[i]);
   }
   char err[512] = "";

   struct mfcs_pipeline *k = mfcs_pipeline_create(bc, size, "pointer_kernel", NULL, err, sizeof(err));
   CHECK(k, "%s", err);
   if (k) {
      CHECK(count(k->tmpl, nir_intrinsic_store_global_2x32) == 1 &&
            count(k->tmpl, nir_intrinsic_global_atomic_2x32) == 1, "the kernel does not write through its addresses");
      const uint32_t groups[3] = { 4, 1, 1 }, local[3] = { 16, 1, 1 };
      struct mfcs_bindings b = { .buffers[0] = binding(args), .used = used, .used_count = 2 };
      CHECK(mfcs_dispatch(k, &b, groups, local, NULL, err, sizeof(err)), "%s", err);
      const struct mf_submit_csd *s = &gpu.csd[gpu.csd_count - 1];
      for (unsigned i = 0; gpu.csd_count && i < 2; i++) {
         const int at = position(s->bo_handles, s->bo_handle_count, data[i]->handle);
         CHECK(at >= 0 && !(s->bo_post_nosync_mask & (1ull << at)), "written buffer %u is not synchronised", i);
      }
      b.used_count = ARRAY_SIZE(used);
      CHECK(!mfcs_dispatch(k, &b, groups, local, NULL, err, sizeof(err)), "a dispatch with too many buffers ran");
      mfcs_pipeline_destroy(k);
   }

   struct mfrp_pipeline_desc d = {
      .vs_bitcode = bc, .vs_size = size, .vs_name = "pointer_vertex",
      .fs_bitcode = bc, .fs_size = size, .fs_name = "plain_fragment",
      .color[0] = { .pixel_format = 70, .write_mask = 15 },
      .rasterization_enabled = 1, .sample_count = 1,
   };
   struct mfrp_pipeline *p = mfrp_pipeline_create(&d, err, sizeof(err));
   CHECK(p && p->vs.info.reads_addresses && !p->fs.info.reads_addresses, "render pipeline: %s", err);
   if (p) {
      struct mf_bo *rt = mf_bo_create(&g_dev, 64 * 64 * 4, "target");
      struct mfrp_pass_desc pd = {
         .width = 64, .height = 64,
         .color[0] = { .pixel_format = 70, .handle = rt->handle, .va = rt->offset, .width = 64, .height = 64,
                       .pitch = 256, .load = 2, .store = 1 },
      };
      struct mfrp_pass *ps = mfrp_pass_begin(&pd, err, sizeof(err));
      CHECK(ps, "%s", err);
      struct mfrp_draw_state st = {
         .pipeline = p, .vs.buffers[0] = binding(args), .used = used, .used_count = 2,
         .viewport = { 0, 0, 64, 64, 0, 1 }, .depth_compare = 7,
      };
      const struct mfrp_draw draw = { .primitive = 3, .vertex_count = 3, .instance_count = 1 };
      CHECK(ps && mfrp_draw(ps, &st, &draw, err, sizeof(err)), "draw: %s", err);
      uint64_t us;
      CHECK(ps && mfrp_pass_end(ps, &us, err, sizeof(err)), "pass: %s", err);
      const struct mf_submit_cl *s = &gpu.cl[gpu.cl_count - 1];
      for (unsigned i = 0; gpu.cl_count && i < 2; i++)
         CHECK(position(s->bo_handles, s->bo_handle_count, data[i]->handle) >= 0, "the draw's job lacks buffer %u", i);
      mfrp_pipeline_destroy(p);
   }

   d.defer_translation = 1;
   p = mfrp_pipeline_create(&d, err, sizeof(err));
   CHECK(p, "deferred pipeline: %s", err);
   if (p) {
      pthread_mutex_lock(&p->lock);
      while (p->xlate != RP_X_DONE && p->xlate != RP_X_FAILED)
         pthread_cond_wait(&p->cond, &p->lock);
      CHECK(p->xlate == RP_X_FAILED && strstr(p->xlate_err, "addresses in an argument buffer"),
            "the compositor accepts a shader that follows addresses: %s", p->xlate_err);
      pthread_mutex_unlock(&p->lock);
      mfrp_pipeline_destroy(p);
   }
   d.defer_translation = 0;

   d.fs_name = "texture_fragment";
   p = mfrp_pipeline_create(&d, err, sizeof(err));
   CHECK(p, "textures: %s", err);
   if (p) {
      static const struct mfcs_arg_resource want[] = { { 24, 2, 0, 1 }, { 32, 2, 1, 0 }, { 48, 2, 2, 0 } };
      struct mfcs_arg_resource r;
      for (uint32_t i = 0; i < ARRAY_SIZE(want); i++)
         CHECK(mfrp_pipeline_arg_resource(p, 1, i, &r) && r.offset == want[i].offset && r.buffer == want[i].buffer &&
               r.slot == want[i].slot && r.sampler == want[i].sampler, "resource %u: offset %u, slot %u", i, r.offset, r.slot);
      CHECK(!mfrp_pipeline_arg_resource(p, 1, ARRAY_SIZE(want), &r) && !mfrp_pipeline_arg_resource(p, 0, 0, &r),
            "more resources than the function reads");
      CHECK(p->fs.tex_mask == 7 && p->fs.smp_mask == 1, "textures 0x%x, samplers 0x%x", p->fs.tex_mask, p->fs.smp_mask);
      struct rp_key key = {0};
      CHECK(rp_get_variant(p, &key, err, sizeof(err)), "textures: %s", err);
      mfrp_pipeline_destroy(p);
   }
   d.fs_name = "indexed_fragment";
   p = mfrp_pipeline_create(&d, err, sizeof(err));
   CHECK(!p && strstr(err, "not at a fixed place"), "a texture chosen by the draw: %s", err);

   struct mf_air_reflection *rf = mf_air_reflect(bc, size, "texture_fragment", err, sizeof(err));
   const struct mf_air_type *t = rf && rf->count ? &rf->bindings[0].type : NULL;
   CHECK(t && t->member_count == 6 && t->members[1].id == 1 && t->members[2].id == 200 &&
         t->members[2].type.data_type == 59 && t->members[3].id == 201 && t->members[3].type.member_count == 1 &&
         t->members[3].type.members[0].type.data_type == 2 && t->members[3].type.members[0].type.element_type == 58 &&
         t->members[3].type.members[0].type.length == 3, "reflection of an argument buffer: %s", err);
   if (t && t->member_count == 6 && t->members[3].type.member_count == 1) {
      const struct mf_air_type *x = t->members[3].type.members[0].type.element, *w = &t->members[4].type, *l = &t->members[5].type;
      CHECK(x && x->texture_type == 2 && x->texel_type == 3 && !x->access && !x->depth, "a texture's texels and kind");
      CHECK(w->data_type == 60 && w->element_type == 3 && w->access == 1 && w->size == 4 && w->align == 4 && !w->constant &&
            t->members[4].id == 300, "a pointer to numbers: type %u", w->data_type);
      CHECK(l->data_type == 60 && l->element_type == 1 && l->element && l->element->member_count == 1 && l->constant &&
            l->size == 16 && t->members[5].id == 301, "a pointer to structs: type %u", l->data_type);
   }
   mf_air_reflection_free(rf);

   if (!failures)
      puts("PASS buffer addresses, textures and samplers in argument buffers");
   return failures != 0;
}

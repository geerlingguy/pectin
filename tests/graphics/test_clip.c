/* Compile the pair as a render pipeline. Translating each stage alone
 * misses the fragment inputs generated from vertex clip distances. */
#include "mfcs.c"
#include "mfv3d_offline.h"
#include "broadcom/compiler/v3d_compiler.h"

static struct mf_offline gpu;

int main(void)
{
   char err[256] = "";
   FILE *file = fopen("clip.bc", "rb");
   if (!file) return 1;
   uint8_t bytes[16384];
   size_t n = fread(bytes, 1, sizeof(bytes), file);
   fclose(file);
   mf_offline_init(&gpu);
   if (!n || n == sizeof(bytes) || !mfcs_init_backend(&mf_offline_ops, &gpu)) return 1;
   struct mfrp_pipeline_desc d = {
      .vs_bitcode = bytes, .vs_size = n, .vs_name = "clip_vertex",
      .fs_bitcode = bytes, .fs_size = n, .fs_name = "clip_fragment",
      .color[0] = { .pixel_format = 81, .write_mask = 15 },
      .rasterization_enabled = 1, .sample_count = 1, .has_vertex_desc = 1,
      .layout[0] = { .stride = 20, .step_function = 1, .step_rate = 1 },
      .attr[0] = { .format = 31 }, .attr[1] = { .format = 13, .offset = 16 }
   };
   struct mfrp_pipeline *p = mfrp_pipeline_create(&d, err, sizeof(err));
   struct rp_key key = {0};
   struct rp_variant *v = p ? rp_get_variant(p, &key, err, sizeof(err)) : NULL;
   struct mf_fs_inputs inputs = { .valid = true, .n = 6 };
   for (unsigned i = 0; i < inputs.n; ++i)
      inputs.slots[i] = v3d_slot_from_slot_and_component(VARYING_SLOT_CLIP_DIST0 + i / 4, i % 4).slot_and_component;
   if (!v || p->nattrs != 2 || p->attr_type[1] != MF_ATTR_USHORT || p->attr_comps[1] != 2 ||
       !mf_pipeline_fs_inputs_equal(&v->rp, &inputs)) {
      fprintf(stderr, "clip pipeline failed: %s\n", err);
      return 1;
   }
   mfrp_pipeline_destroy(p);
   puts("PASS integer vertex fetch, bit extraction and six clip distances");
   d.vs_name = "packed_vertex";
   d.fs_name = "depth_fragment";
   d.depth_format = 252;
   d.layout[0].stride = 4;
   d.attr[0].format = d.attr[1].format = 1;
   d.attr[1].offset = 2;
   p = mfrp_pipeline_create(&d, err, sizeof(err));
   v = p ? rp_get_variant(p, &key, err, sizeof(err)) : NULL;
   const struct v3d_fs_prog_data *fs = v ? (const void *)v->rp.fs.prog_data : NULL;
   if (!fs || !fs->writes_z || fs->writes_z_from_fep || !fs->disable_ez ||
       p->nattrs != 2 || p->attr_type[0] != MF_ATTR_UBYTE_SCALED || p->attr_type[1] != MF_ATTR_UBYTE ||
       p->attr_comps[0] != 2 || p->attr_comps[1] != 2) {
      fprintf(stderr, "packed attributes and fragment depth failed: %s\n", err);
      return 1;
   }
   mfrp_pipeline_destroy(p);
   puts("PASS UChar2 numeric and integer fetch, explicit fragment depth and late depth test");
   return 0;
}

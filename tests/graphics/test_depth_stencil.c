/* Exercise Metal pass setup and decode V3D 7.1 transfers without a GPU. */
#include "mfcs.c"
#include "mfv3d_offline.h"

#define __gen_user_data void
#define __gen_address_type uint32_t
#define __gen_address_offset(reloc) (*(reloc))
#define __gen_emit_reloc(cl, reloc)
#define __gen_unpack_address(cl, s, e) (__gen_unpack_uint(cl, s, e) << (31 - (e - s)))
#include "broadcom/common/v3d_macros.h"
#include "broadcom/cle/v3dx_pack.h"

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%d: %s (%s)\n", __LINE__, #x, err); exit(1); } } while (0)
static struct mf_offline gpu;
static char err[256];

/* With no draws, the generic tile list starts at the beginning of the
 * indirect buffer. Check the memory addresses, not just the pass state. */
static void transfers(struct mfrp_pass_desc pd, unsigned load, unsigned store, unsigned stencil_rows)
{
   pd.depth.load = load & 1 ? 1 : 2;
   pd.stencil.load = load & 2 ? 1 : 2;
   struct mfrp_pass *pass = mfrp_pass_begin(&pd, err, sizeof(err));
   CHECK(pass && pass->job.zs[0].surf.bo == pass->job.zs[1].surf.bo);
   CHECK(mfrp_pass_set_zs_store(pass, 0, store & 1));
   CHECK(mfrp_pass_set_zs_store(pass, 1, store & 2));
   const uint8_t *p = pass->job.indirect.base;
   CHECK(mfrp_pass_end(pass, NULL, err, sizeof(err)));
   CHECK(!mf_validate_submit(&g_dev, &gpu.cl[gpu.cl_count - 1], gpu.bos, gpu.bo_count, NULL, stderr));
   CHECK(*p == V3D71_TILE_COORDINATES_IMPLICIT_opcode);
   p += V3D71_TILE_COORDINATES_IMPLICIT_length;
   const unsigned pitch = pd.depth.pitch / 2;
   const unsigned rows = pd.depth.height * (pd.samples == 4 ? 2 : 1);
   const unsigned stencil_layout = stencil_rows % 32 ? V3D_MEMORY_FORMAT_UIF_NO_XOR : V3D_MEMORY_FORMAT_UIF_XOR;
   const unsigned base = pd.depth.va + pd.depth.offset;
   for (unsigned i = 0; i < 2; i++) {
      if (!(load & (1u << i))) continue;
      struct V3D71_LOAD_TILE_BUFFER_GENERAL op;
      CHECK(*p == V3D71_LOAD_TILE_BUFFER_GENERAL_opcode);
      V3D71_LOAD_TILE_BUFFER_GENERAL_unpack(p, &op);
      CHECK(op.buffer_to_load == (i ? STENCIL : Z));
      CHECK(op.input_image_format == (i ? V3D_OUTPUT_IMAGE_FORMAT_S8 : V3D_OUTPUT_IMAGE_FORMAT_D32F));
      CHECK(op.address == base + i * pitch * rows);
      CHECK(op.memory_format == (i ? stencil_layout : V3D_MEMORY_FORMAT_RASTER));
      CHECK(op.height_in_ub_or_stride == (i ? stencil_rows : pitch));
      CHECK(op.decimate_mode == (pd.samples == 4 ? V3D_DECIMATE_MODE_ALL_SAMPLES : V3D_DECIMATE_MODE_SAMPLE_0));
      p += V3D71_LOAD_TILE_BUFFER_GENERAL_length;
   }
   CHECK(*p == V3D71_END_OF_LOADS_opcode);
   p += V3D71_END_OF_LOADS_length;
   for (unsigned i = 0; i < 2; i++) {
      if (!(store & (1u << i))) continue;
      struct V3D71_STORE_TILE_BUFFER_GENERAL op;
      CHECK(*p == V3D71_STORE_TILE_BUFFER_GENERAL_opcode);
      V3D71_STORE_TILE_BUFFER_GENERAL_unpack(p, &op);
      CHECK(op.buffer_to_store == (i ? STENCIL : Z));
      CHECK(op.output_image_format == (i ? V3D_OUTPUT_IMAGE_FORMAT_S8 : V3D_OUTPUT_IMAGE_FORMAT_D32F));
      CHECK(op.address == base + i * pitch * rows);
      CHECK(op.memory_format == (i ? stencil_layout : V3D_MEMORY_FORMAT_RASTER));
      CHECK(op.height_in_ub_or_stride == (i ? stencil_rows : pitch));
      CHECK(op.decimate_mode == (pd.samples == 4 ? V3D_DECIMATE_MODE_ALL_SAMPLES : V3D_DECIMATE_MODE_SAMPLE_0));
      p += V3D71_STORE_TILE_BUFFER_GENERAL_length;
   }
   CHECK(*p == (load == 3 ? V3D71_END_OF_TILE_MARKER_opcode : V3D71_CLEAR_RENDER_TARGETS_opcode));
}

int main(void)
{
   mf_offline_init(&gpu);
   CHECK(mf_device_init(&g_dev, &mf_offline_ops, &gpu));
   g_ok = true;
   struct mf_bo *bo = mf_bo_create(&g_dev, 4 * 1024 * 1024, "depth/stencil");
   CHECK(bo);
   struct mfrp_pass_desc pd = { .width = 65, .height = 47 };
   for (unsigned f = 1; f <= 2; f++) {
      pd.samples = f * f;
      pd.depth = pd.stencil = (struct mfrp_attachment){
         .pixel_format = 260, .handle = bo->handle, .va = bo->offset, .width = pd.width, .height = pd.height,
         .offset = 4096, .pitch = mfrp_zs_pitch(pd.width * f, pd.height * f), .store = 1, .clear = {0.75, 43}
      };
      for (unsigned load = 0; load < 4; ++load)
         for (unsigned store = 1; store < 4; ++store)
            transfers(pd, load, store, 3 * f);
      pd.depth.pitch -= 64;
      CHECK(!mfrp_pass_begin(&pd, err, sizeof(err)));
      pd.depth = pd.stencil;
      pd.depth.load = 1;
      pd.stencil.store = 0;
      struct mfrp_pass *pass = mfrp_pass_begin(&pd, err, sizeof(err));
      CHECK(pass && !pass->job.zs[1].surf.bo);
      CHECK(rp_split(pass, MF_RP_BARRIER, err, sizeof(err)));
      CHECK(pass->job.zs[0].load && pass->job.zs[0].store);
      CHECK(pass->job.zs[1].load && !pass->job.zs[1].store);
      CHECK(pass->job.zs[1].surf.bo == pass->zs_scratch[1] && pass->zs_scratch[1]);
      CHECK(mfrp_pass_end(pass, NULL, err, sizeof(err)));
   }
   pd.width = pd.height = 1;
   pd.samples = 1;
   pd.depth.width = pd.stencil.width = pd.depth.height = pd.stencil.height = 1;
   pd.depth.pitch = pd.stencil.pitch = mfrp_zs_pitch(1, 1);
   CHECK(pd.depth.pitch == 2048);
   transfers(pd, 3, 3, 1);
   pd.stencil.pitch = 128;
   pd.stencil.load = 1;
   CHECK(!mfrp_pass_begin(&pd, err, sizeof(err)));
   /* Narrow last tile. 34 UIF block rows need four rows of bank
    * padding, while a full 32-row page cache uses XOR addressing. */
   pd.depth.width = pd.stencil.width = pd.width = 835;
   pd.depth.height = pd.stencil.height = pd.height = 540;
   pd.depth.pitch = pd.stencil.pitch = mfrp_zs_pitch(pd.width, pd.height);
   transfers(pd, 3, 3, 38);
   pd.depth.height = pd.stencil.height = pd.height = 512;
   transfers(pd, 3, 3, 32);
   pd.width = 65;
   pd.height = 47;
   struct mfcs_texture image = {
      .pixel_format = 260, .owned_bo = 1, .offset = 4096, .width = 65, .height = 47,
      .pitch = mfrp_zs_pitch(65, 47), .levels = 2,
      .level_pitch = { mfrp_zs_pitch(65, 47), mfrp_zs_pitch(32, 23) },
      .level_offset = { 4096, 4096 + 47 * mfrp_zs_pitch(65, 47) }
   };
   struct mfcs_texture view = image;
   mfcs_bind_depth_plane(&view);
   CHECK(view.pixel_format == 252 && view.offset == image.offset && view.pitch * 2 == image.pitch);
   CHECK(view.level_pitch[0] == view.pitch && view.level_pitch[1] * 2 == image.level_pitch[1]);
   CHECK(view.level_offset[1] == image.level_offset[1]);
   CHECK(tex_byte_span(&view) == 47 * image.pitch + 23 * view.level_pitch[1]);
   view = image;
   view.owned_bo = 0;
   mfcs_bind_depth_plane(&view);
   CHECK(view.pixel_format == 260 && view.pitch == image.pitch);
   view = image;
   view.kind = MFCS_TEX_2D_ARRAY;
   view.layers = 2;
   mfcs_bind_depth_plane(&view);
   CHECK(view.pixel_format == 260 && view.pitch == image.pitch);

   /* Two layers with independent pitches and slice strides. */
   pd.samples = 1;
   pd.layers = 2;
   pd.depth = (struct mfrp_attachment){
      .pixel_format = 252, .handle = bo->handle, .va = bo->offset, .width = pd.width, .height = pd.height,
      .pitch = 320, .layer_stride = 16384, .load = 1, .store = 1
   };
   pd.stencil = (struct mfrp_attachment){
      .pixel_format = 253, .handle = bo->handle, .va = bo->offset, .width = pd.width, .height = pd.height,
      .offset = 32768, .pitch = 128, .layer_stride = 8192, .load = 1, .store = 1
   };
   struct mfrp_pass *pass = mfrp_pass_begin(&pd, err, sizeof(err));
   CHECK(pass && pass->job.zs[0].layer_stride == 16384 && pass->job.zs[1].layer_stride == 8192);
   CHECK(pass->job.zs[1].surf.offset == 32768 && pass->job.zs[1].surf.stride == 128);
   CHECK(mfrp_pass_end(pass, NULL, err, sizeof(err)));
   CHECK(!mf_validate_submit(&g_dev, &gpu.cl[gpu.cl_count - 1], gpu.bos, gpu.bo_count, NULL, stderr));
   pd.stencil.layer_stride = 4096;
   CHECK(!mfrp_pass_begin(&pd, err, sizeof(err)));
   mf_bo_destroy(&g_dev, bo);
   mf_device_finish(&g_dev);
   puts("PASS independent depth and stencil transfers, samples, split and late stores");
   return 0;
}

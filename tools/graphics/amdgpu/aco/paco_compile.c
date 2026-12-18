/*
 * paco_compile: compiles a Metal kernel for Polaris (GCN 3, gfx803), for
 * pectin-aco and the PectinPolaris Metal plug-in.
 *
 * AIR bitcode -> NIR with Pectin's air2nir (graphics/compiler), then Mesa's
 * ACO compiler, the same back end RADV uses.
 *
 * Buffers: air2nir names a Metal [[buffer(n)]] argument by its slot n
 * (load_ubo / load_ssbo / store_ssbo / ssbo_atomic with index n). Here those
 * become global memory accesses through a binding table: 32 entries of
 * 16 bytes { address lo, address hi, size in bytes, 0 } whose VRAM address the
 * kernel receives in user SGPRs s[0:1]. s[2:4] hold the grid size in
 * threadgroups, then the hardware appends the threadgroup id (x, y, z), and
 * v0-v2 hold the thread's position in its threadgroup (paco.h).
 *
 * The threadgroup size is fixed when compiling, so a Metal pipeline is
 * compiled once per threadgroup size it is dispatched with.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "paco_compile.h"

#include "air2nir.h"

#include "ac_gpu_info.h"
#include "ac_nir.h"
#include "ac_shader_args.h"
#include "aco_interface.h"
#include "amdgpu_devices.h"
#include "compiler/glsl_types.h"
#include "nir.h"
#include "nir_builder.h"
#include "util/ralloc.h"

static nir_shader_compiler_options g_nir_options;

/* air2nir asks the driver for its NIR options; this "driver" is ACO. */
const struct nir_shader_compiler_options *
mf_nir_options(struct mf_device *dev)
{
   (void)dev;
   return &g_nir_options;
}

struct lower_state {
   struct ac_shader_args *args;
   struct ac_arg table;
};

/* VRAM address of the buffer bound at Metal slot 'index' */
static nir_def *
slot_entry(nir_builder *b, struct lower_state *st, nir_def *index, unsigned component)
{
   nir_def *table = nir_pack_64_2x32(b, ac_nir_load_arg(b, st->args, st->table));
   nir_def *entry = nir_iadd(b, table, nir_u2u64(b, nir_imul_imm(b, index, PACO_TABLE_ENTRY_BYTES)));
   if (component == 0)
      return nir_load_global_constant(b, 1, 64, entry, .align_mul = 8, .access = ACCESS_CAN_REORDER | ACCESS_NON_WRITEABLE);
   return nir_load_global_constant(b, 1, 32, nir_iadd_imm(b, entry, 8), .align_mul = 8,
                                   .access = ACCESS_CAN_REORDER | ACCESS_NON_WRITEABLE);
}

static nir_def *
slot_address(nir_builder *b, struct lower_state *st, nir_def *index, nir_def *offset)
{
   return nir_iadd(b, slot_entry(b, st, index, 0), nir_u2u64(b, offset));
}

static bool
lower_buffers(nir_builder *b, nir_intrinsic_instr *intr, void *data)
{
   struct lower_state *st = data;
   b->cursor = nir_before_instr(&intr->instr);
   nir_def *res = NULL;
   switch (intr->intrinsic) {
   case nir_intrinsic_load_ubo:
      res = nir_load_global_constant(b, intr->def.num_components, intr->def.bit_size,
                                     slot_address(b, st, intr->src[0].ssa, intr->src[1].ssa),
                                     .align_mul = nir_intrinsic_align_mul(intr),
                                     .align_offset = nir_intrinsic_align_offset(intr),
                                     .access = ACCESS_CAN_REORDER | ACCESS_NON_WRITEABLE);
      break;
   case nir_intrinsic_load_ssbo:
      res = nir_load_global(b, intr->def.num_components, intr->def.bit_size,
                            slot_address(b, st, intr->src[0].ssa, intr->src[1].ssa),
                            .align_mul = nir_intrinsic_align_mul(intr),
                            .align_offset = nir_intrinsic_align_offset(intr), .access = nir_intrinsic_access(intr));
      break;
   case nir_intrinsic_store_ssbo:
      nir_store_global(b, intr->src[0].ssa, slot_address(b, st, intr->src[1].ssa, intr->src[2].ssa),
                       .align_mul = nir_intrinsic_align_mul(intr), .align_offset = nir_intrinsic_align_offset(intr),
                       .write_mask = nir_intrinsic_write_mask(intr), .access = nir_intrinsic_access(intr));
      nir_instr_remove(&intr->instr);
      return true;
   case nir_intrinsic_ssbo_atomic:
      res = nir_global_atomic(b, intr->def.bit_size, slot_address(b, st, intr->src[0].ssa, intr->src[1].ssa),
                              intr->src[2].ssa, .atomic_op = nir_intrinsic_atomic_op(intr));
      break;
   case nir_intrinsic_ssbo_atomic_swap:
      res = nir_global_atomic_swap(b, intr->def.bit_size, slot_address(b, st, intr->src[0].ssa, intr->src[1].ssa),
                                   intr->src[2].ssa, intr->src[3].ssa, .atomic_op = nir_intrinsic_atomic_op(intr));
      break;
   case nir_intrinsic_get_ssbo_size:
      res = slot_entry(b, st, intr->src[0].ssa, 1);
      break;
   default:
      return false;
   }
   nir_def_replace(&intr->def, res);
   return true;
}

static void
optimize(nir_shader *s)
{
   bool progress;
   do {
      progress = false;
      NIR_PASS(progress, s, nir_lower_vars_to_ssa);
      NIR_PASS(progress, s, nir_opt_copy_prop);
      NIR_PASS(progress, s, nir_opt_remove_phis);
      NIR_PASS(progress, s, nir_opt_dce);
      NIR_PASS(progress, s, nir_opt_dead_cf);
      NIR_PASS(progress, s, nir_opt_cse);
      NIR_PASS(progress, s, nir_opt_peephole_select, &(nir_opt_peephole_select_options){.limit = 8});
      NIR_PASS(progress, s, nir_opt_algebraic);
      NIR_PASS(progress, s, nir_opt_constant_folding);
      NIR_PASS(progress, s, nir_opt_if, nir_opt_if_optimize_phi_true_false);
      NIR_PASS(progress, s, nir_opt_loop);
      NIR_PASS(progress, s, nir_opt_undef);
   } while (progress);
}

static bool
polaris11_info(struct radeon_info *info)
{
   const struct amdgpu_device *dev = NULL;
   for (int i = 0; i < num_amdgpu_devices; i++)
      if (!strcmp(amdgpu_devices[i].name, "polaris10"))
         dev = &amdgpu_devices[i];
   if (!dev)
      return false;
   memset(info, 0, sizeof(*info));
   ac_fill_hw_ip_info(info, &dev->dev, AMD_IP_GFX, &dev->hw_ip_gfx);
   ac_fill_hw_ip_info(info, &dev->dev, AMD_IP_COMPUTE, &dev->hw_ip_compute);
   ac_identify_chip(info, &dev->dev);
   info->family = CHIP_POLARIS11; /* same GFX8 ISA; the table only lists a Polaris 10 */
   ac_fill_hw_info(info, &dev->dev);
   ac_fill_feature_info(info, &dev->dev);
   ac_fill_bug_info(info);
   ac_fill_compiler_info(info, &dev->dev, false);
   return true;
}

static void
aco_done(void **priv, const aco_callback_params *p)
{
   struct paco_kernel *k = (struct paco_kernel *)priv;
   if (k->disasm && p->disasm_size)
      fwrite(p->disasm_str, 1, p->disasm_size, stdout);
   const struct ac_shader_config *cfg = &p->config;
   struct paco_header *h = &k->h;
   h->code_dw = p->code_dw;
   h->num_sgprs = cfg->num_sgprs;
   h->num_vgprs = cfg->num_vgprs;
   h->scratch_bytes_per_wave = cfg->scratch_bytes_per_wave;
   /* COMPUTE_PGM_RSRC1/2 for GFX8 (radv_postprocess_binary_config) */
   h->rsrc1 = ((cfg->num_vgprs - 1) / 4) | ((cfg->num_sgprs - 1) / 8) << 6 | (cfg->float_mode & 0xff) << 12 |
              1u << 21; /* DX10_CLAMP */
   const uint32_t lds_granules = (h->lds_bytes + 511) / 512;
   h->rsrc2 = (h->scratch_bytes_per_wave ? 1u : 0u) | PACO_USER_SGPRS << 1 | 1u << 7 | 1u << 8 | 1u << 9 |
              2u << 11 /* TIDIG_COMP_CNT: x, y, z */ | lds_granules << 15;
   k->code = malloc(p->code_dw * 4u);
   if (k->code)
      memcpy(k->code, p->code, p->code_dw * 4u);
}

bool
paco_compile(const void *air_bytes, size_t air_size, const char *kernel, const unsigned local[3], bool print_nir,
             bool disasm, struct paco_kernel *out, char *err, size_t errlen)
{
   static struct radeon_info info;
   static bool ready;
   if (!ready) {
      glsl_type_singleton_init_or_ref();
      if (!polaris11_info(&info)) {
         snprintf(err, errlen, "Mesa has no Polaris device description");
         return false;
      }
      ac_nir_set_options(&info.compiler_info, false, &g_nir_options);
      ready = true;
   }
   memset(out, 0, sizeof(*out));
   struct mf_air_varyings varyings;
   struct mf_air_info air;
   memset(&varyings, 0, sizeof(varyings));
   memset(&air, 0, sizeof(air));
   nir_shader *s = mf_air_to_nir(NULL, air_bytes, air_size, kernel, NULL, &varyings, &air, err, errlen);
   if (!s)
      return false;
   if (s->info.stage != MESA_SHADER_COMPUTE) {
      snprintf(err, errlen, "%s is not a kernel function", kernel);
      ralloc_free(s);
      return false;
   }
   if (air.texture_mask || air.sampler_mask || air.tg_buffer_mask || air.imageblock_pixel_bytes) {
      snprintf(err, errlen, "%s uses textures, samplers, threadgroup buffers or imageblocks, not supported yet", kernel);
      ralloc_free(s);
      return false;
   }
   s->info.workgroup_size[0] = local[0];
   s->info.workgroup_size[1] = local[1];
   s->info.workgroup_size[2] = local[2];
   s->info.workgroup_size_variable = false;

   struct ac_shader_args args;
   memset(&args, 0, sizeof(args));
   struct lower_state st = {.args = &args};
   ac_add_arg(&args, AC_ARG_SGPR, 2, AC_ARG_VALUE, &st.table);
   ac_add_arg(&args, AC_ARG_SGPR, 3, AC_ARG_VALUE, &args.num_work_groups);
   for (int i = 0; i < 3; i++)
      ac_add_arg(&args, AC_ARG_SGPR, 1, AC_ARG_VALUE, &args.workgroup_ids[i]);
   ac_add_arg(&args, AC_ARG_VGPR, 1, AC_ARG_VALUE, &args.local_invocation_id_x);
   ac_add_arg(&args, AC_ARG_VGPR, 1, AC_ARG_VALUE, &args.local_invocation_id_y);
   ac_add_arg(&args, AC_ARG_VGPR, 1, AC_ARG_VALUE, &args.local_invocation_id_z);

   const unsigned wg = local[0] * local[1] * local[2];
   NIR_PASS(_, s, nir_lower_returns);
   NIR_PASS(_, s, nir_lower_vars_to_ssa);
   NIR_PASS(_, s, nir_remove_dead_variables, nir_var_function_temp, NULL);
   optimize(s);
   NIR_PASS(_, s, nir_shader_intrinsics_pass, lower_buffers, nir_metadata_control_flow, &st);
   nir_lower_compute_system_values_options csv = {0};
   NIR_PASS(_, s, nir_lower_compute_system_values, &csv);
   NIR_PASS(_, s, nir_lower_system_values);
   NIR_PASS(_, s, nir_lower_memory_model);
   optimize(s);
   NIR_PASS(_, s, nir_opt_idiv_const, 8);
   NIR_PASS(_, s, nir_lower_idiv, &(nir_lower_idiv_options){.allow_fp16 = false});
   NIR_PASS(_, s, ac_nir_lower_intrinsics_to_args, &args,
            &(ac_nir_lower_intrinsics_to_args_options){
               .gfx_level = info.gfx_level,
               .hw_stage = AC_HW_COMPUTE_SHADER,
               .wave_size = 64,
               .workgroup_size = wg,
            });
   optimize(s);
   NIR_PASS(_, s, ac_nir_flag_smem_for_loads, info.gfx_level, false);
   NIR_PASS(_, s, ac_nir_lower_mem_access_bit_sizes, info.gfx_level, false);
   NIR_PASS(_, s, ac_nir_lower_global_access, info.gfx_level);
   NIR_PASS(_, s, nir_lower_int64);
   if (ac_nir_might_lower_bit_size(s))
      NIR_PASS(_, s, nir_lower_bit_size, ac_nir_lower_bit_size_callback, &info.gfx_level);
   optimize(s);
   /* the late rules turn what the driver options lower (ineg, isub, ...) into
    * instructions ACO selects (radv_optimize_nir_algebraic) */
   bool late;
   do {
      late = false;
      NIR_PASS(late, s, nir_opt_algebraic_late);
      if (late) {
         NIR_PASS(_, s, nir_opt_constant_folding);
         NIR_PASS(_, s, nir_opt_copy_prop);
         NIR_PASS(_, s, nir_opt_dce);
         NIR_PASS(_, s, nir_opt_cse);
      }
   } while (late);
   NIR_PASS(_, s, nir_lower_alu_width, ac_nir_opt_vectorize_cb, &info.gfx_level);
   NIR_PASS(_, s, nir_lower_load_const_to_scalar);
   NIR_PASS(_, s, nir_opt_copy_prop);
   NIR_PASS(_, s, nir_opt_dce);
   nir_validate_shader(s, "pectin-aco");
   if (print_nir)
      nir_print_shader(s, stdout);

   out->disasm = disasm;
   struct paco_header *hdr = &out->h;
   *hdr = (struct paco_header){
      .magic = PACO_MAGIC,
      .version = PACO_VERSION,
      .local = {local[0], local[1], local[2]},
      .user_sgprs = PACO_USER_SGPRS,
      .buffer_mask = air.buffer_mask,
      .lds_bytes = s->info.shared_size,
   };
   struct aco_compiler_options o = {
      .compiler_info = &info.compiler_info,
      .record_asm = disasm,
      .family = info.family,
      .gfx_level = info.gfx_level,
      .address32_hi = info.address32_hi,
   };
   struct aco_shader_info si = {
      .hw_stage = AC_HW_COMPUTE_SHADER,
      .wave_size = 64,
      .workgroup_size = wg,
      .lds_size = s->info.shared_size,
   };
   aco_compile_shader(&o, &si, 1, &s, &args, aco_done, (void **)out);
   ralloc_free(s);
   if (!out->code) {
      snprintf(err, errlen, "%s: ACO did not compile the kernel", kernel);
      return false;
   }
   return true;
}

void
paco_kernel_free(struct paco_kernel *k)
{
   free(k->code);
   k->code = NULL;
}

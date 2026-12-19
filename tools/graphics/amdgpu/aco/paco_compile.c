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
static struct radeon_info g_info;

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
   uint32_t written; /* slots stored to (all, if a slot index isn't constant) */
};

/* The slots a buffer number can be: a constant, or selects between constants
 * (a store through a pointer into one of several buffers). 0 if unknown. */
static uint32_t
index_slots(nir_scalar s, unsigned depth)
{
   if (nir_scalar_is_const(s))
      return nir_scalar_as_uint(s) < 32 ? 1u << nir_scalar_as_uint(s) : 0;
   if (depth < 8 && nir_scalar_is_alu(s) && nir_scalar_alu_op(s) == nir_op_bcsel) {
      const uint32_t x = index_slots(nir_scalar_chase_alu_src(s, 1), depth + 1);
      const uint32_t y = index_slots(nir_scalar_chase_alu_src(s, 2), depth + 1);
      return x && y ? x | y : 0;
   }
   return 0;
}

static void
note_write(struct lower_state *st, nir_def *index)
{
   const uint32_t slots = index_slots(nir_get_scalar(index, 0), 0);
   st->written |= slots ? slots : ~0u;
}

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

/*
 * The address of byte 'offset' of the buffer at slot 'index'. Constant terms
 * of the 32-bit offset are added after the widening to 64 bits, so that
 * accesses at x, x + 4, x + 8, ... share one base and differ by a constant:
 * only then can nir_opt_load_store_vectorize merge them (u2u64(x + 4) is not
 * u2u64(x) + 4 as far as NIR knows, since the 32-bit add could wrap). Buffer
 * offsets stay far below 4 GiB, so splitting them changes nothing. Without
 * this, llama.cpp's float4 loads became one flat_load_dword each, with its
 * own 64-bit address arithmetic.
 */
static nir_def *
slot_address(nir_builder *b, struct lower_state *st, nir_def *index, nir_def *offset)
{
   nir_def *entry = slot_entry(b, st, index, 0);
   if (offset->bit_size != 32 || offset->num_components != 1)
      return nir_iadd(b, entry, nir_u2u64(b, offset));
   int64_t c = 0;
   nir_scalar x = nir_get_scalar(offset, 0);
   for (int depth = 0; depth < 8 && nir_scalar_is_alu(x) && nir_scalar_alu_op(x) == nir_op_iadd; depth++) {
      nir_scalar l = nir_scalar_chase_alu_src(x, 0), r = nir_scalar_chase_alu_src(x, 1);
      if (nir_scalar_is_const(r)) {
         c += (int32_t)nir_scalar_as_uint(r);
         x = l;
      } else if (nir_scalar_is_const(l)) {
         c += (int32_t)nir_scalar_as_uint(l);
         x = r;
      } else {
         break;
      }
   }
   if (nir_scalar_is_const(x)) {
      c += (int64_t)(uint32_t)nir_scalar_as_uint(x);
      return nir_iadd_imm(b, entry, c);
   }
   nir_def *base = nir_iadd(b, entry, nir_u2u64(b, nir_mov_scalar(b, x)));
   return c ? nir_iadd_imm(b, base, c) : base;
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
      note_write(st, intr->src[1].ssa);
      nir_store_global(b, intr->src[0].ssa, slot_address(b, st, intr->src[1].ssa, intr->src[2].ssa),
                       .align_mul = nir_intrinsic_align_mul(intr), .align_offset = nir_intrinsic_align_offset(intr),
                       .write_mask = nir_intrinsic_write_mask(intr), .access = nir_intrinsic_access(intr));
      nir_instr_remove(&intr->instr);
      return true;
   case nir_intrinsic_ssbo_atomic:
      note_write(st, intr->src[0].ssa);
      res = nir_global_atomic(b, intr->def.bit_size, slot_address(b, st, intr->src[0].ssa, intr->src[1].ssa),
                              intr->src[2].ssa, .atomic_op = nir_intrinsic_atomic_op(intr));
      break;
   case nir_intrinsic_ssbo_atomic_swap:
      note_write(st, intr->src[0].ssa);
      res = nir_global_atomic_swap(b, intr->def.bit_size, slot_address(b, st, intr->src[0].ssa, intr->src[1].ssa),
                                   intr->src[2].ssa, intr->src[3].ssa, .atomic_op = nir_intrinsic_atomic_op(intr));
      break;
   case nir_intrinsic_load_ssbo_address:
      res = slot_address(b, st, intr->src[0].ssa, intr->src[1].ssa);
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

/*
 * Metal SIMD-groups are 32 threads wide, and Metal code is written for that
 * (llama.cpp's kernels hard-code it). GCN runs 64-lane waves, so each wave
 * holds two SIMD-groups: lane l of a wave is lane l % 32 of SIMD-group
 * l / 32. Threadgroups are linear in waves (thread i is lane i % 64 of wave
 * i / 64), so the SIMD-group of thread i is i / 32, as Metal numbers them.
 * Every subgroup operation air2nir emits is rewritten here to stay inside its
 * own half of the wave; nir_lower_subgroups then lowers them for wave64.
 */
struct simd32_state {
   unsigned wg; /* threads per threadgroup */
};

static nir_def *
lane64(nir_builder *b)
{
   return nir_iand_imm(b, nir_load_local_invocation_index(b), 63);
}

/* bit i: lane i of this thread's 32-lane half has 'cond' (active lanes only) */
static nir_def *
ballot32(nir_builder *b, nir_def *cond)
{
   nir_def *all = nir_ballot(b, 1, 64, cond);
   return nir_u2u32(b, nir_ushr(b, all, nir_iand_imm(b, lane64(b), 32)));
}

static nir_def *
first_lane32(nir_builder *b)
{
   return nir_find_lsb(b, ballot32(b, nir_imm_true(b)));
}

/* the value of 'v' in lane 'lane' (0..31) of this thread's SIMD-group */
static nir_def *
shuffle32(nir_builder *b, nir_def *v, nir_def *lane)
{
   nir_def *src = nir_ior(b, nir_iand_imm(b, lane64(b), 32), nir_iand_imm(b, lane, 31));
   return nir_shuffle(b, v, src);
}

/* Hillis-Steele scan inside a SIMD-group (Metal's simd_prefix_*) */
static nir_def *
scan32(nir_builder *b, nir_def *v, nir_op op, bool exclusive)
{
   nir_def *l = nir_iand_imm(b, lane64(b), 31);
   nir_def *ident = nir_build_imm(b, 1, v->bit_size, (nir_const_value[]){nir_alu_binop_identity(op, v->bit_size)});
   nir_def *x = v;
   for (unsigned d = 1; d < 32; d *= 2) {
      nir_def *y = shuffle32(b, x, nir_iadd_imm(b, l, -(int)d));
      y = nir_bcsel(b, nir_uge_imm(b, l, d), y, ident);
      x = nir_build_alu2(b, op, x, y);
   }
   if (!exclusive)
      return x;
   nir_def *y = shuffle32(b, x, nir_iadd_imm(b, l, -1));
   return nir_bcsel(b, nir_uge_imm(b, l, 1), y, ident);
}

static bool
lower_simd32(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
   struct simd32_state *st = data;
   b->cursor = nir_before_instr(&in->instr);
   nir_def *res = NULL;
   switch (in->intrinsic) {
   case nir_intrinsic_load_subgroup_size:
      res = nir_imm_intN_t(b, 32, in->def.bit_size);
      break;
   case nir_intrinsic_load_subgroup_invocation:
      res = nir_iand_imm(b, nir_load_local_invocation_index(b), 31);
      break;
   case nir_intrinsic_load_subgroup_id:
      res = nir_ushr_imm(b, nir_load_local_invocation_index(b), 5);
      break;
   case nir_intrinsic_load_num_subgroups:
      res = nir_imm_int(b, (int)((st->wg + 31) / 32));
      break;
   case nir_intrinsic_reduce: {
      const unsigned cl = nir_intrinsic_cluster_size(in);
      if (cl && cl <= 32)
         return false;
      nir_intrinsic_set_cluster_size(in, 32);
      return true;
   }
   case nir_intrinsic_inclusive_scan:
   case nir_intrinsic_exclusive_scan:
      if (in->def.num_components != 1)
         return false; /* air2nir scans scalars */
      res = scan32(b, in->src[0].ssa, nir_intrinsic_reduction_op(in), in->intrinsic == nir_intrinsic_exclusive_scan);
      break;
   case nir_intrinsic_shuffle:
      res = shuffle32(b, in->src[0].ssa, in->src[1].ssa);
      break;
   case nir_intrinsic_shuffle_xor:
      res = shuffle32(b, in->src[0].ssa, nir_ixor(b, nir_iand_imm(b, lane64(b), 31), in->src[1].ssa));
      break;
   case nir_intrinsic_shuffle_down:
   case nir_intrinsic_shuffle_up: {
      /* a source lane outside the SIMD-group: the thread keeps its own value */
      nir_def *l = nir_iand_imm(b, lane64(b), 31);
      nir_def *d = in->src[1].ssa;
      nir_def *t = in->intrinsic == nir_intrinsic_shuffle_down ? nir_iadd(b, l, d) : nir_isub(b, l, d);
      nir_def *ok = in->intrinsic == nir_intrinsic_shuffle_down ? nir_ult_imm(b, t, 32) : nir_uge(b, l, d);
      res = shuffle32(b, in->src[0].ssa, nir_bcsel(b, ok, t, l));
      break;
   }
   case nir_intrinsic_read_invocation:
      res = shuffle32(b, in->src[0].ssa, in->src[1].ssa);
      break;
   case nir_intrinsic_read_first_invocation:
      res = shuffle32(b, in->src[0].ssa, first_lane32(b));
      break;
   case nir_intrinsic_elect:
      res = nir_ieq(b, nir_iand_imm(b, lane64(b), 31), first_lane32(b));
      break;
   case nir_intrinsic_ballot:
      res = ballot32(b, in->src[0].ssa);
      if (in->def.bit_size != 32)
         res = nir_u2uN(b, res, in->def.bit_size);
      break;
   case nir_intrinsic_vote_any:
      res = nir_ine_imm(b, ballot32(b, in->src[0].ssa), 0);
      break;
   case nir_intrinsic_vote_all:
      res = nir_ieq(b, ballot32(b, in->src[0].ssa), ballot32(b, nir_imm_true(b)));
      break;
   default:
      return false;
   }
   nir_def_replace(&in->def, res);
   return true;
}

/* [[threadgroup(n)]] buffers: air2nir reads buffer n's offset in shared
 * memory from MF_AIR_TG_PARAM_OFF + 4n of MF_AIR_IB_PARAM_UBO. They are laid
 * out after the kernel's own threadgroup memory at the lengths this variant
 * is compiled for, so the offsets are constants. */
struct tg_place {
   uint32_t off[MF_AIR_MAX_TG_BUFFERS];
   unsigned left;
};

static bool
place_tg_buffers(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
   struct tg_place *tp = data;
   if (in->intrinsic != nir_intrinsic_load_ubo || !nir_src_is_const(in->src[0]) ||
       nir_src_as_uint(in->src[0]) != MF_AIR_IB_PARAM_UBO)
      return false;
   const uint64_t o = nir_src_is_const(in->src[1]) ? nir_src_as_uint(in->src[1]) : 0;
   if (in->def.bit_size != 32 || !nir_src_is_const(in->src[1]) || o < MF_AIR_TG_PARAM_OFF || (o - MF_AIR_TG_PARAM_OFF) % 4u ||
       o + 4u * in->def.num_components > MF_AIR_TG_PARAM_OFF + 4u * MF_AIR_MAX_TG_BUFFERS) {
      tp->left++;
      return false;
   }
   b->cursor = nir_before_instr(&in->instr);
   nir_def *c[4];
   for (unsigned i = 0; i < in->def.num_components; i++)
      c[i] = nir_imm_int(b, (int)tp->off[(o - MF_AIR_TG_PARAM_OFF) / 4u + i]);
   nir_def_replace(&in->def, nir_vec(b, c, in->def.num_components));
   return true;
}

/*
 * gfx-init sets SH_MEM_CONFIG.ALIGNMENT_MODE = UNALIGNED, so global loads of
 * any width work at any address. llama.cpp's quantized blocks read their
 * bytes one at a time (q[i], i = 0..15) from addresses NIR can't prove
 * aligned: merge them anyway, and give the merged load dword alignment so it
 * stays one flat_load_dwordx4 instead of 16 flat_load_ubyte with their own
 * 64-bit address math. Only loads (no SMEM: the fixup runs after
 * ac_nir_flag_smem_for_loads, which needs real alignment). MFCS_NO_UNALIGNED=1
 * turns it off.
 */
static bool g_unaligned_global;

static bool
paco_vectorize_cb(unsigned align_mul, unsigned align_offset, unsigned bit_size, unsigned num_components,
                  int64_t hole_size, nir_intrinsic_instr *low, nir_intrinsic_instr *high, void *data)
{
   if (g_unaligned_global && low->intrinsic == nir_intrinsic_load_global &&
       high->intrinsic == nir_intrinsic_load_global && bit_size < 32 && hole_size <= 0 &&
       nir_combined_align(align_mul, align_offset) < 4 && bit_size * num_components <= 128)
      return true;
   return ac_nir_mem_vectorize_callback(align_mul, align_offset, bit_size, num_components, hole_size, low, high,
                                        data);
}

static bool
assume_dword_aligned(nir_builder *b, nir_intrinsic_instr *intr, void *data)
{
   (void)b;
   (void)data;
   if (intr->intrinsic != nir_intrinsic_load_global || intr->def.bit_size >= 32 ||
       (intr->def.bit_size * intr->def.num_components) % 32 || nir_intrinsic_align(intr) >= 4 ||
       (nir_intrinsic_access(intr) & ACCESS_SMEM_AMD))
      return false;
   nir_intrinsic_set_align(intr, 4, 0);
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

static bool
paco_init(char *err, size_t errlen)
{
   static bool ready;
   if (ready)
      return true;
   glsl_type_singleton_init_or_ref();
   if (!polaris11_info(&g_info)) {
      snprintf(err, errlen, "Mesa has no Polaris device description");
      return false;
   }
   ac_nir_set_options(&g_info.compiler_info, false, &g_nir_options);
   mf_air_keep_subgroup_ops(true); /* lower_simd32 */
   mf_air_keep_int64(true);         /* nir_lower_int64 / ACO */
   ready = true;
   return true;
}

const struct nir_shader_compiler_options *
paco_nir_options(void)
{
   char err[80];
   return paco_init(err, sizeof err) ? &g_nir_options : NULL;
}

static bool compile_nir(nir_shader *s, const char *kernel, const unsigned local[3], const uint32_t *tg_len,
                        const struct mf_air_info *air, bool print_nir, bool disasm, struct paco_kernel *out,
                        char *err, size_t errlen);

static bool
paco_compile_once(const void *air_bytes, size_t air_size, const char *kernel, const unsigned local[3],
                  const uint32_t *tg_len, bool print_nir, bool disasm, struct paco_kernel *out, char *err,
                  size_t errlen)
{
   if (!paco_init(err, errlen))
      return false;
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
   if (air.texture_mask || air.sampler_mask || air.imageblock_pixel_bytes) {
      snprintf(err, errlen, "%s uses textures, samplers or imageblocks, not supported yet", kernel);
      ralloc_free(s);
      return false;
   }
   return compile_nir(s, kernel, local, tg_len, &air, print_nir, disasm, out, err, errlen);
}

bool
paco_compile_nir(nir_shader *s, const unsigned local[3], uint32_t buffer_mask, bool print_nir, bool disasm,
                 struct paco_kernel *out, char *err, size_t errlen)
{
   memset(out, 0, sizeof(*out));
   if (!paco_init(err, errlen)) {
      ralloc_free(s);
      return false;
   }
   struct mf_air_info air;
   memset(&air, 0, sizeof(air));
   air.buffer_mask = buffer_mask;
   const char *name = s->info.name ? s->info.name : "nir";
   return compile_nir(s, name, local, NULL, &air, print_nir, disasm, out, err, errlen);
}

/* The back end: a compute shader in NIR (from AIR, or built directly) to gfx803 code. Frees s. */
static bool
compile_nir(nir_shader *s, const char *kernel, const unsigned local[3], const uint32_t *tg_len,
            const struct mf_air_info *airp, bool print_nir, bool disasm, struct paco_kernel *out, char *err,
            size_t errlen)
{
   const struct mf_air_info air = *airp;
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
   /* flrp, as the options ask (shaders built directly in NIR use it; AIR never does) */
   NIR_PASS(_, s, nir_lower_flrp, 16 | 32 | 64, false);
   NIR_PASS(_, s, nir_lower_vars_to_ssa);
   NIR_PASS(_, s, nir_remove_dead_variables, nir_var_function_temp, NULL);
   optimize(s);
   out->tg_mask = air.tg_buffer_mask;
   if (air.tg_buffer_mask) {
      struct tg_place tp = {0};
      uint32_t off = (s->info.shared_size + 15u) & ~15u;
      for (unsigned n = 0; n < MF_AIR_MAX_TG_BUFFERS; n++) {
         tp.off[n] = off;
         if (air.tg_buffer_mask & (1u << n)) {
            uint32_t len = tg_len ? tg_len[n] : 0;
            if (len < air.tg_buffer_size[n])
               len = air.tg_buffer_size[n];
            off += (len + 15u) & ~15u;
         }
      }
      s->info.shared_size = off;
      s->info.shared_memory_explicit_layout = true;
      NIR_PASS(_, s, nir_shader_intrinsics_pass, place_tg_buffers, nir_metadata_control_flow, &tp);
      if (tp.left) {
         snprintf(err, errlen, "%s: a threadgroup buffer offset was not resolved", kernel);
         ralloc_free(s);
         return false;
      }
   }
   if (s->info.shared_size > 65536) {
      snprintf(err, errlen, "%s needs %u bytes of threadgroup memory; the RX 460 has 64 KiB", kernel,
               s->info.shared_size);
      ralloc_free(s);
      return false;
   }
   struct simd32_state ss = {.wg = wg};
   NIR_PASS(_, s, nir_shader_intrinsics_pass, lower_simd32, nir_metadata_control_flow, &ss);
   NIR_PASS(_, s, nir_lower_subgroups,
            &(nir_lower_subgroups_options){
               .subgroup_size = 64,
               .ballot_bit_size = 64,
               .ballot_components = 1,
               .lower_to_scalar = 1,
               .lower_subgroup_masks = 1,
               .lower_relative_shuffle = 1,
               .lower_shuffle_to_32bit = 1,
               .lower_vote_feq = 1,
               .lower_vote_ieq = 1,
               .lower_vote_bool_eq = 1,
               .lower_quad_broadcast_dynamic = 1,
               .lower_shuffle_to_swizzle_amd = 1,
               .lower_ballot_bit_count_to_mbcnt_amd = 1,
               .lower_boolean_reduce = 1,
               .lower_boolean_shuffle = true,
            });
   NIR_PASS(_, s, nir_shader_intrinsics_pass, lower_buffers, nir_metadata_control_flow, &st);
   nir_lower_compute_system_values_options csv = {.lower_local_invocation_index = true};
   NIR_PASS(_, s, nir_lower_compute_system_values, &csv);
   NIR_PASS(_, s, nir_lower_system_values);
   NIR_PASS(_, s, nir_lower_memory_model);
   optimize(s);
   NIR_PASS(_, s, nir_opt_idiv_const, 8);
   NIR_PASS(_, s, nir_lower_idiv, &(nir_lower_idiv_options){.allow_fp16 = false});
   NIR_PASS(_, s, ac_nir_lower_intrinsics_to_args, &args,
            &(ac_nir_lower_intrinsics_to_args_options){
               .gfx_level = g_info.gfx_level,
               .hw_stage = AC_HW_COMPUTE_SHADER,
               .wave_size = 64,
               .workgroup_size = wg,
               /* s[2:4] hold the grid size itself (PACO ABI); without this
                * ACO reads it through s[2:3] as a pointer */
               .load_grid_size_from_user_sgpr = true,
            });
   optimize(s);
   /* wider memory accesses, as RADV does: adjacent loads and stores merge (dwordx4,
    * ds_read_b64/b128), with alignments derived from the offsets */
   NIR_PASS(_, s, nir_opt_load_store_update_alignments);
   bool vec = false;
   g_unaligned_global = !getenv("MFCS_NO_UNALIGNED");
   NIR_PASS(vec, s, nir_opt_load_store_vectorize,
            &(nir_load_store_vectorize_options){
               .modes = nir_var_mem_ssbo | nir_var_mem_ubo | nir_var_mem_shared | nir_var_mem_global,
               .callback = paco_vectorize_cb,
               .cb_data = &(struct ac_nir_config){g_info.gfx_level, true},
               .robust_modes = 0,
               .bounds_checked_modes = nir_var_mem_ssbo | nir_var_mem_ubo | nir_var_mem_shared,
               .has_shared2_amd = false,
            });
   if (vec) {
      NIR_PASS(_, s, nir_opt_copy_prop);
      NIR_PASS(_, s, nir_opt_shrink_stores, true);
   }
   NIR_PASS(_, s, ac_nir_flag_smem_for_loads, g_info.gfx_level, false);
   if (g_unaligned_global)
      NIR_PASS(_, s, nir_shader_intrinsics_pass, assume_dword_aligned, nir_metadata_all, NULL);
   NIR_PASS(_, s, ac_nir_lower_mem_access_bit_sizes, g_info.gfx_level, false);
   /* as RADV's late pass: pairs of LDS accesses become ds_read2/ds_write2 */
   NIR_PASS(_, s, nir_opt_load_store_vectorize,
            &(nir_load_store_vectorize_options){
               .modes = nir_var_mem_global | nir_var_mem_shared,
               .callback = ac_nir_mem_vectorize_callback,
               .cb_data = &(struct ac_nir_config){g_info.gfx_level, true},
               .robust_modes = 0,
               .bounds_checked_modes = nir_var_mem_ssbo | nir_var_mem_ubo | nir_var_mem_shared,
               .has_shared2_amd = true, /* ds_read2/ds_write2 */
            });
   NIR_PASS(_, s, ac_nir_lower_mem_access_bit_sizes, g_info.gfx_level, false);
   NIR_PASS(_, s, ac_nir_lower_global_access, g_info.gfx_level);
   NIR_PASS(_, s, nir_lower_int64);
   NIR_PASS(_, s, nir_normalize_sin_cos); /* ACO selects fsin/fcos_normalized_2_pi */
   if (ac_nir_might_lower_bit_size(s))
      NIR_PASS(_, s, nir_lower_bit_size, ac_nir_lower_bit_size_callback, &g_info.gfx_level);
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
   NIR_PASS(_, s, nir_lower_alu_width, ac_nir_opt_vectorize_cb, &g_info.gfx_level);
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
      .write_mask = st.written,
      .lds_bytes = s->info.shared_size,
   };
   struct aco_compiler_options o = {
      .compiler_info = &g_info.compiler_info,
      .record_asm = disasm,
      .family = g_info.family,
      .gfx_level = g_info.gfx_level,
      .address32_hi = g_info.address32_hi,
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

/* Fully unrolled simdgroup_matrix loops keep every tile in registers; when that spills (scratch,
 * which the driver has no support for yet), compile the kernel again with the loops rolled. */
bool
paco_compile(const void *air_bytes, size_t air_size, const char *kernel, const unsigned local[3],
             const uint32_t *tg_len, bool print_nir, bool disasm, struct paco_kernel *out, char *err, size_t errlen)
{
   if (!paco_compile_once(air_bytes, air_size, kernel, local, tg_len, print_nir, disasm, out, err, errlen))
      return false;
   if (!out->h.scratch_bytes_per_wave)
      return true;
   struct paco_kernel rolled;
   mf_air_matrix_unroll(false);
   const bool ok = paco_compile_once(air_bytes, air_size, kernel, local, tg_len, print_nir, disasm, &rolled, err, errlen);
   mf_air_matrix_unroll(true);
   if (!ok || rolled.h.scratch_bytes_per_wave >= out->h.scratch_bytes_per_wave) {
      if (ok)
         paco_kernel_free(&rolled);
      return true;   /* the first result stands (the caller reports its scratch) */
   }
   paco_kernel_free(out);
   *out = rolled;
   return true;
}

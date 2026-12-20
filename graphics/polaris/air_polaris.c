/*
 * air_polaris: Metal render pipelines as Polaris compute kernels (see air_polaris.h).
 *
 * The vertex and fragment functions come from air2nir exactly as mfrp (graphics/compiler/mfcs.c) gets
 * them for V3D, with one varying table for both. Then:
 *   - texture reads and samples become loads of texture memory (mfcs_tex_lower.inc, its UBO mode: texture
 *     t at slot AIRP_SLOT_TEX0 + t, parameters at AIRP_SLOT_PARAM), while the fragment function is still
 *     a fragment shader (implicit LODs use derivatives);
 *   - shader inputs and outputs become local variables, set and read by the code built around the
 *     function's body (the body moves inside a guarded block, as in mfws_polaris.c);
 *   - slots in the key's in_place mask read V3D memory through the V3D's page table;
 *   - paco_compile_nir (ACO) compiles the result for gfx803.
 */
#include "air_polaris.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../tools/graphics/amdgpu/aco/paco_compile.h"
#include "air2nir.h"
#include "mfcs.h"
#include "mfv3d.h"
#include "texel_fetch.h"
#include "texture_access.h"

#include "compiler/glsl_types.h"
#include "compiler/nir/nir.h"
#include "compiler/nir/nir_builder.h"
#include "compiler/nir/nir_builtin_builder.h"
#include "compiler/nir/nir_format_convert.h"
#include "util/half_float.h"
#include "util/ralloc.h"

/* mfcs_tex_lower.inc's parameter block, in mfcs.c's layout */
#define MFCS_PARAM_UBO AIRP_SLOT_PARAM
#define MFCS_TEX_SSBO_BASE 32 /* (compute mode only; not used here) */
#define PARAM_TEX 16
#define PARAM_BYTES (PARAM_TEX + 16 * MFCS_MAX_TEXTURES)
#define CS_PARAM_IB PARAM_BYTES
#define CS_PARAM_TEX_MIP (CS_PARAM_IB + 16)
#define CS_PARAM_TEX_LAYERS (CS_PARAM_TEX_MIP + 16 * MFCS_MAX_TEXTURES * MFCS_MAX_LEVELS)

#include "mfcs_tex_formats.inc"
#include "mfcs_tex_lower.inc"

_Static_assert(sizeof(struct airp_header) == AIRP_HEADER_BYTES, "airp_header layout");
_Static_assert(PARAM_BYTES <= AIRP_MIP_TABLE, "texture parameter block");

struct airp_pipeline {
   char name[200];
   nir_shader *vs, *fs;
   struct mf_air_info vsi, fsi;
   struct mf_air_varyings vary;
   struct airp_info info;
   struct mfrp_color_desc color;
   struct mfrp_vertex_attr attr[MFRP_MAX_ATTRS];
   struct mfrp_vertex_layout layout[MFCS_MAX_BUFFERS];
};

static const struct mf_air_constants *
constants(const struct mfcs_constants *in, struct mf_air_constants *out)
{
   if (!in || !(in->set[0] | in->set[1]))
      return NULL;
   memset(out, 0, sizeof(*out));
   for (unsigned i = 0; i < 128; i++)
      if ((in->set[i >> 6] >> (i & 63)) & 1ull)
         mf_air_constant_set(out, i, in->bytes[i], 16);
   return out;
}

/* MTLVertexFormat: components, and how they are stored */
enum vfmt { VF_NONE, VF_FLOAT, VF_HALF, VF_UNORM8, VF_SNORM8, VF_UNORM16, VF_SNORM16, VF_UINT, VF_INT, VF_UNORM8_BGRA };
static unsigned
vertex_format(uint8_t f, enum vfmt *t)
{
   static const struct { uint8_t f, n, t; } k[] = {
      {28, 1, VF_FLOAT}, {29, 2, VF_FLOAT}, {30, 3, VF_FLOAT}, {31, 4, VF_FLOAT},
      {53, 1, VF_HALF},  {25, 2, VF_HALF},  {26, 3, VF_HALF},  {27, 4, VF_HALF},
      {47, 1, VF_UNORM8}, {7, 2, VF_UNORM8}, {8, 3, VF_UNORM8}, {9, 4, VF_UNORM8}, {42, 4, VF_UNORM8_BGRA},
      {48, 1, VF_SNORM8}, {10, 2, VF_SNORM8}, {11, 3, VF_SNORM8}, {12, 4, VF_SNORM8},
      {51, 1, VF_UNORM16}, {19, 2, VF_UNORM16}, {20, 3, VF_UNORM16}, {21, 4, VF_UNORM16},
      {52, 1, VF_SNORM16}, {22, 2, VF_SNORM16}, {23, 3, VF_SNORM16}, {24, 4, VF_SNORM16},
      {36, 1, VF_UINT}, {37, 2, VF_UINT}, {38, 3, VF_UINT}, {39, 4, VF_UINT},
      {32, 1, VF_INT},  {33, 2, VF_INT},  {34, 3, VF_INT},  {35, 4, VF_INT},
   };
   for (unsigned i = 0; i < sizeof(k) / sizeof(k[0]); i++)
      if (k[i].f == f) {
         *t = (enum vfmt)k[i].t;
         return k[i].n;
      }
   *t = VF_NONE;
   return 0;
}

struct airp_pipeline *
airp_create(const struct mfrp_pipeline_desc *d, char *err, size_t errlen)
{
   if (!paco_nir_options()) {
      snprintf(err, errlen, "Mesa has no Polaris device description");
      return NULL;
   }
   if (!d->vs_bitcode || !d->fs_bitcode || d->vs_linked_count || d->fs_linked_count) {
      snprintf(err, errlen, "needs a vertex and a fragment function without linked functions");
      return NULL;
   }
   if (d->depth_format || d->stencil_format || (d->sample_count > 1) || d->alpha_to_coverage || d->alpha_to_one) {
      snprintf(err, errlen, "depth, stencil or multisampling");
      return NULL;
   }
   for (unsigned i = 1; i < MFRP_MAX_RTS; i++)
      if (d->color[i].pixel_format) {
         snprintf(err, errlen, "more than one colour attachment");
         return NULL;
      }
   const struct mfrp_color_desc *c = &d->color[0];
   if (c->blend && (c->src_rgb > 14 || c->dst_rgb > 14 || c->src_a > 14 || c->dst_a > 14 || c->op_rgb > 4 || c->op_a > 4)) {
      snprintf(err, errlen, "blend factor or operation %u/%u/%u/%u/%u/%u (dual source?)", c->src_rgb, c->dst_rgb,
               c->op_rgb, c->src_a, c->dst_a, c->op_a);
      return NULL;
   }
   struct airp_pipeline *p = calloc(1, sizeof(*p));
   if (!p) {
      snprintf(err, errlen, "out of memory");
      return NULL;
   }
   snprintf(p->name, sizeof(p->name), "%s+%s", d->vs_name ? d->vs_name : "?", d->fs_name ? d->fs_name : "?");
   struct mf_air_constants fc[2];
   p->vs = mf_air_to_nir(NULL, d->vs_bitcode, d->vs_size, d->vs_name, constants(d->vs_constants, &fc[0]), &p->vary,
                         &p->vsi, err, errlen);
   if (p->vs)
      p->fs = mf_air_to_nir(NULL, d->fs_bitcode, d->fs_size, d->fs_name, constants(d->fs_constants, &fc[1]), &p->vary,
                            &p->fsi, err, errlen);
   const char *why = NULL;
   if (!p->vs || !p->fs)
      why = "";
   else if (p->vs->info.stage != MESA_SHADER_VERTEX || p->fs->info.stage != MESA_SHADER_FRAGMENT)
      why = "not a vertex and a fragment function";
   else if (p->vsi.texture_mask || p->vsi.sampler_mask)
      why = "the vertex function samples textures";
   else if (p->vs->info.writes_memory || p->fs->info.writes_memory)
      why = "a function writes memory";
   else if (p->fsi.fb_fetch_mask & ~1u)
      why = "reads colour attachments other than 0";
   else if (p->vsi.writes_layer || p->fsi.reads_layer || p->fsi.reads_point_coord)
      why = "layered rendering or point sprites";
   else if (p->vsi.buffer_mask >> AIRP_SLOT_PARAM)
      why = "vertex buffers at slots past 26";
   else if (p->fsi.buffer_mask >> AIRP_SLOT_TEX0)
      why = "fragment buffers at slots past 11";
   else if (p->fsi.texture_mask >> AIRP_MAX_TEX)
      why = "fragment textures at slots past 14";
   if (why) {
      if (*why)
         snprintf(err, errlen, "%s: %s", p->name, why);
      airp_destroy(p);
      return NULL;
   }
   for (unsigned t = 0; t < AIRP_MAX_TEX; t++)
      if ((p->fsi.texture_mask >> t & 1) && p->fsi.texture_dim[t] != MF_AIR_TEX_2D) {
         snprintf(err, errlen, "%s: texture %u is not a 2D texture", p->name, t);
         airp_destroy(p);
         return NULL;
      }
   p->color = *c;
   memcpy(p->attr, d->attr, sizeof(p->attr));
   memcpy(p->layout, d->layout, sizeof(p->layout));
   struct airp_info *in = &p->info;
   in->vs_buffers = p->vsi.buffer_mask;
   in->fs_buffers = p->fsi.buffer_mask;
   for (unsigned i = 0; i < 31; i++) {
      in->vs_buffer_size[i] = p->vsi.buffer_size[i];
      in->fs_buffer_size[i] = p->fsi.buffer_size[i];
      in->vs_buffer_elem[i] = p->vsi.buffer_elem[i];
   }
   for (unsigned loc = 0; loc < MFRP_MAX_ATTRS; loc++) {
      if (!(p->vsi.vertex_input_mask >> loc & 1))
         continue;
      enum vfmt t;
      if (!d->has_vertex_desc || !vertex_format(d->attr[loc].format, &t) || d->attr[loc].buffer >= AIRP_SLOT_PARAM ||
          d->layout[d->attr[loc].buffer].stride == MFRP_STRIDE_DYNAMIC) {
         snprintf(err, errlen, "%s: vertex attribute %u (format %u, buffer %u) not supported", p->name, loc,
                  d->attr[loc].format, d->attr[loc].buffer);
         airp_destroy(p);
         return NULL;
      }
      in->attr_buffers |= 1u << d->attr[loc].buffer;
   }
   in->vs_buffers |= in->attr_buffers;
   in->fs_textures = p->fsi.texture_mask;
   in->fs_samplers = p->fsi.sampler_mask;
   in->varyings = p->vary.count;
   in->reads_dst = c->blend || (p->fsi.fb_fetch_mask & 1) || (c->write_mask & 0xf) != 0xf;
   return p;
}

void
airp_destroy(struct airp_pipeline *p)
{
   if (!p)
      return;
   ralloc_free(p->vs);
   ralloc_free(p->fs);
   free(p);
}

const struct airp_info *
airp_info(const struct airp_pipeline *p)
{
   return &p->info;
}

/* ---- shared pieces ---------------------------------------------------------- */

static nir_def *
hdr_load(nir_builder *b, unsigned n, unsigned off)
{
   return nir_load_ubo(b, n, 32, nir_imm_int(b, AIRP_SLOT_HDR), nir_imm_int(b, (int)off), .align_mul = 4,
                       .align_offset = 0, .range_base = 0, .range = ~0u);
}

/* Plain loads and stores of a slot (vector memory: what an earlier dispatch wrote is seen) */
static nir_def *
ssbo_load(nir_builder *b, unsigned n, unsigned slot, nir_def *off, unsigned align)
{
   return nir_load_ssbo(b, n, 32, nir_imm_int(b, (int)slot), off, .align_mul = align, .align_offset = 0);
}

/* Shader inputs and outputs become locals (the derefs of those variables are retargeted). */
struct io_map {
   nir_variable *from[64], *to[64];
   unsigned n;
};

static nir_variable *
io_local(struct io_map *m, nir_function_impl *impl, nir_variable *v)
{
   for (unsigned i = 0; i < m->n; i++)
      if (m->from[i] == v)
         return m->to[i];
   if (m->n == 64)
      return NULL;
   nir_variable *l = nir_local_variable_create(impl, v->type, v->name);
   m->from[m->n] = v;
   m->to[m->n++] = l;
   return l;
}

static nir_variable *
io_find(const struct io_map *m, const nir_variable *v)
{
   for (unsigned i = 0; i < m->n; i++)
      if (m->from[i] == v)
         return m->to[i];
   return NULL;
}

static bool
retarget_io(nir_builder *b, nir_instr *instr, void *data)
{
   (void)b;
   const struct io_map *m = data;
   if (instr->type != nir_instr_type_deref)
      return false;
   nir_deref_instr *d = nir_instr_as_deref(instr);
   if (d->deref_type != nir_deref_type_var)
      return false;
   nir_variable *to = io_find(m, d->var);
   if (!to)
      return false;
   d->var = to;
   d->modes = nir_var_function_temp;
   return true;
}

/* Every shader_in / shader_out variable gets a local; false if there are too many. */
static bool
map_io(nir_shader *s, struct io_map *m)
{
   nir_function_impl *impl = nir_shader_get_entrypoint(s);
   memset(m, 0, sizeof(*m));
   nir_foreach_variable_with_modes(v, s, nir_var_shader_in | nir_var_shader_out)
      if (!io_local(m, impl, v))
         return false;
   nir_shader_instructions_pass(s, retarget_io, nir_metadata_control_flow, m);
   /* derefs of the retargeted variables changed mode: fix up their children */
   nir_foreach_block(block, impl) {
      nir_foreach_instr(instr, block) {
         if (instr->type != nir_instr_type_deref)
            continue;
         nir_deref_instr *d = nir_instr_as_deref(instr);
         if (d->deref_type != nir_deref_type_var) {
            nir_deref_instr *parent = nir_deref_instr_parent(d);
            if (parent)
               d->modes = parent->modes;
         }
      }
   }
   return true;
}

static const struct glsl_type *
var_type(const struct io_map *m, unsigned i, unsigned *ncomp, bool *is_float)
{
   const struct glsl_type *t = m->from[i]->type;
   *ncomp = glsl_get_vector_elements(t);
   if (!*ncomp)
      *ncomp = 1;
   *is_float = glsl_get_base_type(t) == GLSL_TYPE_FLOAT;
   return t;
}

/* Turns slot loads of in-place slots into V3D page-table translated loads (as mfws_polaris.c). */
static nir_def *
v3d_addr(nir_builder *b, unsigned slot, nir_def *off, unsigned bytes, nir_def **ok)
{
   nir_def *va = hdr_load(b, 1, offsetof(struct airp_header, va) + 4 * slot);
   nir_def *size = hdr_load(b, 1, offsetof(struct airp_header, size) + 4 * slot);
   nir_def *a = nir_iadd(b, va, off);
   nir_def *pte = nir_load_global(b, 1, 32,
                                  nir_iadd(b, nir_imm_int64(b, (int64_t)((1ull << 36) | 0x06400000ull)),
                                           nir_u2u64(b, nir_ishl_imm(b, nir_ushr_imm(b, a, 12), 2))),
                                  .align_mul = 4, .access = ACCESS_CAN_REORDER | ACCESS_NON_WRITEABLE);
   nir_def *frame = nir_iand_imm(b, pte, 0x0fffffff);
   *ok = nir_iand(b, nir_iand(b, nir_ine_imm(b, frame, 0), nir_ult_imm(b, frame, (16ull << 30) >> 12)),
                  nir_ult(b, nir_iadd_imm(b, off, bytes - 1), size));
   return nir_ior(b, nir_imm_int64(b, (int64_t)(1ull << 36)),
                  nir_ior(b, nir_ishl_imm(b, nir_u2u64(b, frame), 12), nir_u2u64(b, nir_iand_imm(b, a, 4095))));
}

static bool
lower_in_place(nir_builder *b, nir_instr *instr, void *data)
{
   const uint32_t slots = *(const uint32_t *)data;
   if (instr->type != nir_instr_type_intrinsic)
      return false;
   nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
   if (in->intrinsic == nir_intrinsic_store_ssbo) {
      /* the target in place (fragment kernel): a pixel's 4 or 8 bytes never straddle a page */
      if (!nir_src_is_const(in->src[1]) || nir_src_as_uint(in->src[1]) != AIRP_SLOT_DST || !(slots >> AIRP_SLOT_DST & 1))
         return false;
      b->cursor = nir_before_instr(instr);
      nir_def *v = in->src[0].ssa;
      for (unsigned i = 0; i < v->num_components; i++) {
         nir_def *ok, *addr = v3d_addr(b, AIRP_SLOT_DST, nir_iadd_imm(b, in->src[2].ssa, 4 * i), 4, &ok);
         nir_push_if(b, ok);
         nir_store_global(b, nir_channel(b, v, i), addr, .write_mask = 1, .align_mul = 4);
         nir_pop_if(b, NULL);
      }
      nir_instr_remove(instr);
      return true;
   }
   if (in->intrinsic != nir_intrinsic_load_ubo && in->intrinsic != nir_intrinsic_load_ssbo)
      return false;
   if (!nir_src_is_const(in->src[0]))
      return false;
   const unsigned slot = nir_src_as_uint(in->src[0]);
   if (slot >= 32 || !(slots >> slot & 1))
      return false;
   b->cursor = nir_before_instr(instr);
   nir_def *off = in->src[1].ssa;
   const unsigned n = in->def.num_components, bits = in->def.bit_size;
   if (bits != 32) {
      /* 8/16-bit loads: the containing dword */
      nir_def *ok, *addr = v3d_addr(b, slot, nir_iand_imm(b, off, ~3), 4, &ok);
      nir_push_if(b, ok);
      nir_def *w = nir_load_global(b, 1, 32, addr, .align_mul = 4);
      nir_pop_if(b, NULL);
      w = nir_if_phi(b, w, nir_imm_int(b, 0));
      nir_def *c[4];
      for (unsigned i = 0; i < n && i < 4; i++) {
         nir_def *sh = nir_imul_imm(b, nir_iand_imm(b, nir_iadd_imm(b, off, i * bits / 8), 3), 8);
         c[i] = nir_u2uN(b, nir_ushr(b, w, sh), bits);
      }
      nir_def_replace(&in->def, nir_vec(b, c, n));
      return true;
   }
   /* one translated dword each: bindings are only 4-byte aligned and may straddle a page */
   nir_def *c[16];
   for (unsigned i = 0; i < n; i++) {
      nir_def *ok, *addr = v3d_addr(b, slot, nir_iadd_imm(b, off, 4 * i), 4, &ok);
      nir_push_if(b, ok);
      nir_def *v = nir_load_global(b, 1, 32, addr, .align_mul = 4);
      nir_pop_if(b, NULL);
      c[i] = nir_if_phi(b, v, nir_imm_int(b, 0));
   }
   nir_def_replace(&in->def, nir_vec(b, c, n));
   return true;
}

static void
compute_stage(nir_shader *s, const char *name)
{
   s->info.stage = MESA_SHADER_COMPUTE;
   memset(&s->info.cs, 0, sizeof(s->info.cs));
   s->info.name = ralloc_strdup(s, name);
}

/* ---- vertex kernel ------------------------------------------------------------ */

struct vs_lower {
   nir_variable *vid;
   bool bad;
   char what[64];
};

static bool
lower_vs_sysvals(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
   struct vs_lower *L = data;
   b->cursor = nir_before_instr(&in->instr);
   nir_def *r;
   switch (in->intrinsic) {
   case nir_intrinsic_load_vertex_id:
      r = nir_load_var(b, L->vid);
      break;
   case nir_intrinsic_load_vertex_id_zero_base:
      r = nir_isub(b, nir_load_var(b, L->vid), hdr_load(b, 1, offsetof(struct airp_header, base_vertex)));
      break;
   case nir_intrinsic_load_base_vertex:
      r = hdr_load(b, 1, offsetof(struct airp_header, base_vertex));
      break;
   case nir_intrinsic_load_first_vertex:
      r = hdr_load(b, 1, offsetof(struct airp_header, vertex_start));
      break;
   case nir_intrinsic_load_instance_id:
   case nir_intrinsic_load_base_instance:
   case nir_intrinsic_load_draw_id:
      r = nir_imm_int(b, 0);
      break;
   default:
      return false;
   }
   if (r->bit_size != in->def.bit_size)
      r = nir_u2uN(b, r, in->def.bit_size);
   nir_def_replace(&in->def, r);
   return true;
}

/* attribute 'loc' of vertex (or instance-0) index 'idx', as 'ncomp' components of the variable's type */
static nir_def *
fetch_attr(nir_builder *b, const struct airp_pipeline *p, unsigned loc, nir_def *idx, unsigned ncomp, bool flt)
{
   const struct mfrp_vertex_attr *a = &p->attr[loc];
   const struct mfrp_vertex_layout *l = &p->layout[a->buffer];
   enum vfmt t;
   const unsigned n = vertex_format(a->format, &t);
   nir_def *i = l->step_function == 1 ? idx : nir_imm_int(b, 0);
   nir_def *off = nir_isub(b, nir_iadd_imm(b, nir_imul_imm(b, i, (int)l->stride), (int)a->offset),
                           hdr_load(b, 1, offsetof(struct airp_header, vbias) + 4 * a->buffer));
   const unsigned slot = a->buffer;
   nir_def *c[4] = {NULL, NULL, NULL, NULL};
   switch (t) {
   case VF_FLOAT:
   case VF_UINT:
   case VF_INT: {
      nir_def *w = ssbo_load(b, n, slot, off, 4);
      for (unsigned k = 0; k < n; k++)
         c[k] = nir_channel(b, w, k);
      break;
   }
   case VF_HALF: {
      nir_def *w = ssbo_load(b, (n + 1) / 2, slot, off, 4);
      for (unsigned k = 0; k < n; k++) {
         nir_def *h = nir_unpack_half_2x16(b, nir_channel(b, w, k / 2));
         c[k] = nir_channel(b, h, k & 1);
      }
      break;
   }
   case VF_UNORM8:
   case VF_SNORM8:
   case VF_UNORM8_BGRA: {
      nir_def *w = ssbo_load(b, 1, slot, off, 4);
      nir_def *v = t == VF_SNORM8 ? nir_unpack_snorm_4x8(b, w) : nir_unpack_unorm_4x8(b, w);
      for (unsigned k = 0; k < n; k++)
         c[k] = nir_channel(b, v, t == VF_UNORM8_BGRA && k < 3 ? 2 - k : k);
      break;
   }
   case VF_UNORM16:
   case VF_SNORM16: {
      nir_def *w = ssbo_load(b, (n + 1) / 2, slot, off, 4);
      for (unsigned k = 0; k < n; k++) {
         nir_def *h = t == VF_SNORM16 ? nir_unpack_snorm_2x16(b, nir_channel(b, w, k / 2))
                                      : nir_unpack_unorm_2x16(b, nir_channel(b, w, k / 2));
         c[k] = nir_channel(b, h, k & 1);
      }
      break;
   }
   default:
      return nir_imm_zero(b, ncomp, 32);
   }
   /* Metal fills missing components with 0, 0, 0, 1 */
   const bool src_float = t != VF_UINT && t != VF_INT;
   nir_def *o[4];
   for (unsigned k = 0; k < ncomp && k < 4; k++) {
      if (k < n)
         o[k] = c[k];
      else
         o[k] = k == 3 ? (flt ? nir_imm_float(b, 1.0f) : nir_imm_int(b, 1)) : nir_imm_int(b, 0);
      (void)src_float;
   }
   return nir_vec(b, o, ncomp);
}

static nir_shader *
build_vs(const struct airp_pipeline *p, const struct airp_key *k, char *err, size_t errlen)
{
   nir_shader *s = nir_shader_clone(NULL, p->vs);
   NIR_PASS(_, s, nir_lower_returns);
   nir_function_impl *impl = nir_shader_get_entrypoint(s);
   struct io_map m;
   if (!map_io(s, &m)) {
      snprintf(err, errlen, "%s: too many vertex inputs and outputs", p->name);
      ralloc_free(s);
      return NULL;
   }
   struct vs_lower L = {.vid = nir_local_variable_create(impl, glsl_int_type(), "vid")};
   nir_shader_intrinsics_pass(s, lower_vs_sysvals, nir_metadata_control_flow, &L);
   compute_stage(s, "airp_vs");

   const unsigned stride = (1 + p->vary.count) * 16;
   nir_cf_list body;
   nir_cf_extract(&body, nir_before_impl(impl), nir_after_impl(impl));
   nir_builder bb = nir_builder_at(nir_before_impl(impl));
   nir_builder *b = &bb;
   nir_def *i = nir_iadd(b, nir_imul_imm(b, nir_channel(b, nir_load_workgroup_id(b), 0), AIRP_LOCAL),
                         nir_channel(b, nir_load_local_invocation_id(b), 0));
   nir_if *vif = nir_push_if(b, nir_ult(b, i, hdr_load(b, 1, offsetof(struct airp_header, nvert))));
   {
      nir_def *vid;
      if (k->index_type) {
         const unsigned isz = k->index_type == 1 ? 2 : 4;
         nir_def *w = ssbo_load(b, 1, AIRP_SLOT_INDEX, nir_iand_imm(b, nir_imul_imm(b, i, isz), ~3), 4);
         if (isz == 2)
            w = nir_iand_imm(b, nir_ushr(b, w, nir_imul_imm(b, nir_iand_imm(b, i, 1), 16)), 0xffff);
         vid = nir_iadd(b, w, hdr_load(b, 1, offsetof(struct airp_header, base_vertex)));
      } else {
         vid = nir_iadd(b, i, hdr_load(b, 1, offsetof(struct airp_header, vertex_start)));
      }
      nir_store_var(b, L.vid, vid, 0x1);
      /* inputs: the attributes; outputs start at zero */
      for (unsigned v = 0; v < m.n; v++) {
         unsigned nc;
         bool flt;
         var_type(&m, v, &nc, &flt);
         const nir_variable *from = m.from[v];
         nir_def *val;
         if (from->data.mode == nir_var_shader_in) {
            const int loc = from->data.location - VERT_ATTRIB_GENERIC0;
            if (loc < 0 || loc >= MFRP_MAX_ATTRS) {
               snprintf(err, errlen, "%s: vertex input at location %d", p->name, from->data.location);
               ralloc_free(s);
               return NULL;
            }
            val = fetch_attr(b, p, (unsigned)loc, vid, nc, flt);
         } else {
            val = nir_imm_zero(b, nc, 32);
         }
         if (glsl_type_is_vector_or_scalar(m.to[v]->type))
            nir_store_var(b, m.to[v], val, nir_component_mask(nc));
      }
      nir_cf_reinsert(&body, b->cursor);
      b->cursor = nir_after_cf_list(&vif->then_list);
      /* the position in window coordinates, then the varyings */
      nir_def *base = nir_iadd_imm(b, nir_imul_imm(b, i, (int)stride), AIRP_VOUT_BASE);
      nir_def *pos = NULL;
      for (unsigned v = 0; v < m.n; v++)
         if (m.from[v]->data.mode == nir_var_shader_out && m.from[v]->data.location == VARYING_SLOT_POS)
            pos = nir_pad_vector_imm_int(b, nir_load_var(b, m.to[v]), 0, 4);
      if (!pos) {
         snprintf(err, errlen, "%s: the vertex function writes no position", p->name);
         ralloc_free(s);
         return NULL;
      }
      nir_def *vp = hdr_load(b, 4, offsetof(struct airp_header, vp));
      nir_def *vz = hdr_load(b, 2, offsetof(struct airp_header, vp) + 16);
      nir_def *w = nir_channel(b, pos, 3);
      nir_def *ok = nir_flt(b, nir_imm_float(b, 1e-20f), w);
      nir_def *iw = nir_bcsel(b, ok, nir_frcp(b, w), nir_imm_float(b, 0.0f));
      nir_def *nx = nir_fmul(b, nir_channel(b, pos, 0), iw), *ny = nir_fmul(b, nir_channel(b, pos, 1), iw);
      nir_def *nz = nir_fmul(b, nir_channel(b, pos, 2), iw);
      nir_def *sx = nir_ffma(b, nir_fadd_imm(b, nir_fmul_imm(b, nx, 0.5), 0.5), nir_channel(b, vp, 2), nir_channel(b, vp, 0));
      nir_def *sy = nir_ffma(b, nir_fadd_imm(b, nir_fmul_imm(b, ny, -0.5), 0.5), nir_channel(b, vp, 3), nir_channel(b, vp, 1));
      nir_def *sz = nir_ffma(b, nz, nir_fsub(b, nir_channel(b, vz, 1), nir_channel(b, vz, 0)), nir_channel(b, vz, 0));
      nir_store_ssbo(b, nir_vec4(b, sx, sy, sz, iw), nir_imm_int(b, AIRP_SLOT_VOUT), base, .align_mul = 16,
                     .align_offset = 0, .write_mask = 0xf);
      for (unsigned j = 0; j < p->vary.count; j++) {
         nir_def *val = nir_imm_zero(b, 4, 32);
         for (unsigned v = 0; v < m.n; v++)
            if (m.from[v]->data.mode == nir_var_shader_out &&
                m.from[v]->data.location == (int)(VARYING_SLOT_VAR0 + j) &&
                glsl_type_is_vector_or_scalar(m.to[v]->type)) {
               nir_def *x = nir_load_var(b, m.to[v]);
               if (x->bit_size != 32)
                  x = nir_u2u32(b, x);
               val = nir_pad_vector_imm_int(b, x, 0, 4);
            }
         nir_store_ssbo(b, val, nir_imm_int(b, AIRP_SLOT_VOUT), nir_iadd_imm(b, base, 16 * (int)(1 + j)),
                        .align_mul = 16, .align_offset = 0, .write_mask = 0xf);
      }
      /* the draw's pixel bounds (inclusive); a vertex behind the eye: the whole clip rectangle */
      nir_def *lim = nir_imm_float(b, 1.0e6f);
      nir_def *fx = nir_fmin(b, nir_fmax(b, sx, nir_fneg(b, lim)), lim);
      nir_def *fy = nir_fmin(b, nir_fmax(b, sy, nir_fneg(b, lim)), lim);
      nir_def *x0 = nir_bcsel(b, ok, nir_f2i32(b, nir_ffloor(b, fx)), nir_imm_int(b, -1000000));
      nir_def *y0 = nir_bcsel(b, ok, nir_f2i32(b, nir_ffloor(b, fy)), nir_imm_int(b, -1000000));
      nir_def *x1 = nir_bcsel(b, ok, nir_f2i32(b, nir_fceil(b, fx)), nir_imm_int(b, 1000000));
      nir_def *y1 = nir_bcsel(b, ok, nir_f2i32(b, nir_fceil(b, fy)), nir_imm_int(b, 1000000));
      /* per 32 vertices (a SIMD-group: paco_compile's subgroups), at 16 * (i / 32) */
      nir_def *r0 = nir_reduce(b, x0, .reduction_op = nir_op_imin);
      nir_def *r1 = nir_reduce(b, y0, .reduction_op = nir_op_imin);
      nir_def *r2 = nir_reduce(b, x1, .reduction_op = nir_op_imax);
      nir_def *r3 = nir_reduce(b, y1, .reduction_op = nir_op_imax);
      nir_push_if(b, nir_elect(b, 1));
      nir_store_ssbo(b, nir_vec4(b, r0, r1, r2, r3), nir_imm_int(b, AIRP_SLOT_VOUT),
                     nir_ishl_imm(b, nir_ushr_imm(b, i, 5), 4), .align_mul = 16, .align_offset = 0, .write_mask = 0xf);
      nir_pop_if(b, NULL);
   }
   nir_pop_if(b, vif);
   nir_progress(true, impl, nir_metadata_none);
   nir_foreach_variable_with_modes_safe(v, s, nir_var_shader_in | nir_var_shader_out)
      exec_node_remove(&v->node);
   return s;
}

/* ---- fragment kernel ---------------------------------------------------------- */

struct fs_lower {
   nir_variable *kill, *front, *cur;
   bool bad;
   char what[80];
};

static bool
lower_fs_instr(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
   struct fs_lower *L = data;
   b->cursor = nir_before_instr(&in->instr);
   switch (in->intrinsic) {
   case nir_intrinsic_load_tlb_color_brcm: {
      nir_def *v = nir_channel(b, nir_load_var(b, L->cur), nir_intrinsic_component(in));
      nir_def_replace(&in->def, v);
      return true;
   }
   case nir_intrinsic_demote_if:
   case nir_intrinsic_terminate_if:
      nir_store_var(b, L->kill, nir_ior(b, nir_load_var(b, L->kill), in->src[0].ssa), 0x1);
      nir_instr_remove(&in->instr);
      return true;
   case nir_intrinsic_demote:
   case nir_intrinsic_terminate:
      nir_store_var(b, L->kill, nir_imm_true(b), 0x1);
      nir_instr_remove(&in->instr);
      return true;
   case nir_intrinsic_load_front_face:
      nir_def_replace(&in->def, in->def.bit_size == 1 ? nir_load_var(b, L->front)
                                                      : nir_b2iN(b, nir_load_var(b, L->front), in->def.bit_size));
      return true;
   case nir_intrinsic_load_helper_invocation:
   case nir_intrinsic_is_helper_invocation:
      nir_def_replace(&in->def, nir_imm_false(b));
      return true;
   case nir_intrinsic_load_sample_id:
      nir_def_replace(&in->def, nir_imm_int(b, 0));
      return true;
   case nir_intrinsic_load_sample_mask_in:
      nir_def_replace(&in->def, nir_imm_int(b, 1));
      return true;
   default:
      return false;
   }
}

/* Edge function of the directed edge a -> c at p (mfws_polaris.c: exactly opposite for the two triangles
 * sharing an edge) */
static nir_def *
edge(nir_builder *b, nir_def *a, nir_def *c, nir_def *p)
{
   nir_def *ax = nir_channel(b, a, 0), *ay = nir_channel(b, a, 1);
   nir_def *cx = nir_channel(b, c, 0), *cy = nir_channel(b, c, 1);
   nir_def *swap = nir_ior(b, nir_flt(b, cy, ay), nir_iand(b, nir_feq(b, cy, ay), nir_flt(b, cx, ax)));
   nir_def *a2 = nir_trim_vector(b, a, 2), *c2 = nir_trim_vector(b, c, 2);
   nir_def *lo = nir_bcsel(b, swap, c2, a2), *hi = nir_bcsel(b, swap, a2, c2);
   nir_def *d = nir_fsub(b, hi, lo), *q = nir_fsub(b, p, lo);
   nir_def *e = nir_fsub(b, nir_fmul(b, nir_channel(b, d, 0), nir_channel(b, q, 1)),
                         nir_fmul(b, nir_channel(b, d, 1), nir_channel(b, q, 0)));
   return nir_bcsel(b, swap, nir_fneg(b, e), e);
}

static nir_def *
inside(nir_builder *b, nir_def *e, nir_def *a, nir_def *c, nir_def *sgn)
{
   nir_def *dx = nir_fmul(b, nir_fsub(b, nir_channel(b, c, 0), nir_channel(b, a, 0)), sgn);
   nir_def *dy = nir_fmul(b, nir_fsub(b, nir_channel(b, c, 1), nir_channel(b, a, 1)), sgn);
   nir_def *owns = nir_ior(b, nir_fgt_imm(b, dy, 0.0), nir_iand(b, nir_feq_imm(b, dy, 0.0), nir_flt_imm(b, dx, 0.0)));
   nir_def *es = nir_fmul(b, e, sgn);
   return nir_ior(b, nir_fgt_imm(b, es, 0.0), nir_iand(b, nir_feq_imm(b, es, 0.0), owns));
}

static nir_def *
dst_load(nir_builder *b, uint32_t fmt, nir_def *addr)
{
   nir_def *slot = nir_imm_int(b, AIRP_SLOT_DST);
   if (fmt == 115) {
      nir_def *w = nir_load_ssbo(b, 2, 32, slot, addr, .align_mul = 8, .align_offset = 0);
      nir_def *lo = nir_unpack_half_2x16(b, nir_channel(b, w, 0));
      nir_def *hi = nir_unpack_half_2x16(b, nir_channel(b, w, 1));
      return nir_vec4(b, nir_channel(b, lo, 0), nir_channel(b, lo, 1), nir_channel(b, hi, 0), nir_channel(b, hi, 1));
   }
   nir_def *c = nir_unpack_unorm_4x8(b, nir_load_ssbo(b, 1, 32, slot, addr, .align_mul = 4, .align_offset = 0));
   if (fmt == 70)
      return c;
   return nir_vec4(b, nir_channel(b, c, 2), nir_channel(b, c, 1), nir_channel(b, c, 0), nir_channel(b, c, 3));
}

static void
dst_store(nir_builder *b, uint32_t fmt, nir_def *addr, nir_def *v)
{
   nir_def *slot = nir_imm_int(b, AIRP_SLOT_DST);
   if (fmt == 115) {
      nir_def *w = nir_vec2(b, nir_pack_half_2x16(b, nir_channels(b, v, 0x3)), nir_pack_half_2x16(b, nir_channels(b, v, 0xc)));
      nir_store_ssbo(b, w, slot, addr, .write_mask = 0x3, .align_mul = 8, .align_offset = 0);
      return;
   }
   nir_def *x = fmt == 70 ? v : nir_vec4(b, nir_channel(b, v, 2), nir_channel(b, v, 1), nir_channel(b, v, 0), nir_channel(b, v, 3));
   nir_store_ssbo(b, nir_pack_unorm_4x8(b, x), slot, addr, .write_mask = 0x1, .align_mul = 4, .align_offset = 0);
}

/* The value the target holds after storing v */
static nir_def *
dst_quantize(nir_builder *b, uint32_t fmt, nir_def *v)
{
   if (fmt == 115) {
      nir_def *lo = nir_unpack_half_2x16(b, nir_pack_half_2x16(b, nir_channels(b, v, 0x3)));
      nir_def *hi = nir_unpack_half_2x16(b, nir_pack_half_2x16(b, nir_channels(b, v, 0xc)));
      return nir_vec4(b, nir_channel(b, lo, 0), nir_channel(b, lo, 1), nir_channel(b, hi, 0), nir_channel(b, hi, 1));
   }
   return nir_unpack_unorm_4x8(b, nir_pack_unorm_4x8(b, v));
}

/* MTLBlendFactor for the colour (alpha false: a vec3 of rgb factors) or the alpha */
static nir_def *
blend_factor(nir_builder *b, unsigned f, nir_def *s, nir_def *d, nir_def *k, bool alpha)
{
   const unsigned n = alpha ? 1 : 3;
   nir_def *one = nir_imm_floatN_t(b, 1.0, 32);
   nir_def *sa = nir_channel(b, s, 3), *da = nir_channel(b, d, 3), *ka = nir_channel(b, k, 3);
   nir_def *sc = alpha ? sa : nir_trim_vector(b, s, 3), *dc = alpha ? da : nir_trim_vector(b, d, 3);
   nir_def *kc = alpha ? ka : nir_trim_vector(b, k, 3);
   nir_def *x;
   switch (f) {
   case 0: x = nir_imm_float(b, 0.0f); break;
   case 1: x = one; break;
   case 2: x = sc; break;
   case 3: x = nir_fsub(b, one, sc); break;
   case 4: x = sa; break;
   case 5: x = nir_fsub(b, one, sa); break;
   case 6: x = dc; break;
   case 7: x = nir_fsub(b, one, dc); break;
   case 8: x = da; break;
   case 9: x = nir_fsub(b, one, da); break;
   case 10: x = alpha ? one : nir_fmin(b, sa, nir_fsub(b, one, da)); break;
   case 11: x = kc; break;
   case 12: x = nir_fsub(b, one, kc); break;
   case 13: x = ka; break;
   default: x = nir_fsub(b, one, ka); break;
   }
   if (x->num_components != n)
      x = nir_replicate(b, x, n);
   return x;
}

static nir_def *
blend_op(nir_builder *b, unsigned op, nir_def *s, nir_def *fs, nir_def *d, nir_def *fd)
{
   switch (op) {
   case 1: return nir_fsub(b, nir_fmul(b, s, fs), nir_fmul(b, d, fd));
   case 2: return nir_fsub(b, nir_fmul(b, d, fd), nir_fmul(b, s, fs));
   case 3: return nir_fmin(b, s, d);
   case 4: return nir_fmax(b, s, d);
   default: return nir_ffma(b, s, fs, nir_fmul(b, d, fd));
   }
}

static nir_def *
blend(nir_builder *b, const struct mfrp_color_desc *c, uint32_t fmt, nir_def *s, nir_def *d)
{
   if (fmt != 115)
      s = nir_fsat(b, s); /* unorm targets clamp what the fragment function returns */
   nir_def *r = s;
   if (c->blend) {
      nir_def *k = hdr_load(b, 4, offsetof(struct airp_header, blend_color));
      if (fmt != 115)
         k = nir_fsat(b, k);
      nir_def *rgb = blend_op(b, c->op_rgb, nir_trim_vector(b, s, 3), blend_factor(b, c->src_rgb, s, d, k, false),
                              nir_trim_vector(b, d, 3), blend_factor(b, c->dst_rgb, s, d, k, false));
      nir_def *a = blend_op(b, c->op_a, nir_channel(b, s, 3), blend_factor(b, c->src_a, s, d, k, true),
                            nir_channel(b, d, 3), blend_factor(b, c->dst_a, s, d, k, true));
      r = nir_vec4(b, nir_channel(b, rgb, 0), nir_channel(b, rgb, 1), nir_channel(b, rgb, 2), a);
   }
   nir_def *ch[4];
   for (unsigned i = 0; i < 4; i++)
      ch[i] = (c->write_mask & (8u >> i)) ? nir_channel(b, r, i) : nir_channel(b, d, i);
   return nir_vec(b, ch, 4);
}

/* a plane through three vertices' values (n components), evaluated at rel = p - v0 */
struct plane {
   nir_def *d1x, *d1y, *d2x, *d2y, *idet, *rx, *ry;
};

static nir_def *
plane_eval(nir_builder *b, const struct plane *P, nir_def *a0, nir_def *a1, nir_def *a2)
{
   nir_def *e1 = nir_fsub(b, a1, a0), *e2 = nir_fsub(b, a2, a0);
   nir_def *ddx = nir_fmul(b, nir_fsub(b, nir_fmul(b, e1, P->d2y), nir_fmul(b, e2, P->d1y)), P->idet);
   nir_def *ddy = nir_fmul(b, nir_fsub(b, nir_fmul(b, e2, P->d1x), nir_fmul(b, e1, P->d2x)), P->idet);
   return nir_fadd(b, a0, nir_fadd(b, nir_fmul(b, ddx, P->rx), nir_fmul(b, ddy, P->ry)));
}

static void
tex_key(const struct airp_pipeline *p, const struct airp_key *k, uint8_t *fmt, uint32_t *swz, struct sampler_key *smp,
        char *err, size_t errlen, bool *bad)
{
   for (unsigned t = 0; t < AIRP_MAX_TEX; t++) {
      if (!(p->fsi.texture_mask >> t & 1) || !k->tex_format[t])
         continue;
      const struct fmt_desc *f = fmt_lookup(k->tex_format[t]);
      if (!f || fmt_is_int(f) || fmt_is_422(f) || k->tex_kind[t] != MFCS_TEX_2D) {
         snprintf(err, errlen, "%s: texture %u (format %u, kind %u) not supported", p->name, t, k->tex_format[t],
                  k->tex_kind[t]);
         *bad = true;
         return;
      }
      fmt[t] = (uint8_t)(f - k_formats + 1);
      swz[t] = swz_norm(k->tex_swizzle[t]);
      if (swz[t] == 0xffffffffu) {
         snprintf(err, errlen, "%s: texture %u swizzle %08x", p->name, t, k->tex_swizzle[t]);
         *bad = true;
         return;
      }
   }
   for (unsigned s = 0; s < MFCS_MAX_SAMPLERS; s++) {
      if (!(p->fsi.sampler_mask >> s & 1))
         continue;
      struct sampler_key *sk = &smp[s];
      sk->used = 1;
      sk->normalized = 1;
      if (!k->smp[s].valid)
         continue;
      const struct mfcs_sampler bs = {
         .valid = 1, .min_linear = k->smp[s].min_linear, .mag_linear = k->smp[s].mag_linear,
         .addr_s = k->smp[s].addr_s, .addr_t = k->smp[s].addr_t, .normalized = k->smp[s].normalized,
         .border = k->smp[s].border, .mip = k->smp[s].mip, .addr_r = k->smp[s].addr_r, .compare = k->smp[s].compare,
         .lod_clamp = k->smp[s].lod_clamp, .max_aniso = k->smp[s].max_aniso, .lod_min = k->smp[s].lod_min,
         .lod_max = k->smp[s].lod_max,
      };
      sk->min_linear = bs.min_linear;
      sk->mag_linear = bs.mag_linear;
      sk->addr_s = bs.addr_s;
      sk->addr_t = bs.addr_t;
      sk->normalized = bs.normalized;
      sk->border = bs.border;
      sk->mip = bs.mip;
      sk->addr_r = bs.addr_r;
      sk->compare = bs.compare;
      smp_key_from(sk, &bs);
   }
   /* constexpr samplers: AIR's packed bits (mfcs.c decode_inline_sampler) */
   static const uint8_t addr[8] = {MFCS_ADDR_CLAMP_ZERO, MFCS_ADDR_CLAMP_EDGE, MFCS_ADDR_REPEAT,
                                   MFCS_ADDR_MIRROR_REPEAT, MFCS_ADDR_CLAMP_BORDER, MFCS_ADDR_MIRROR_CLAMP_EDGE,
                                   MFCS_ADDR_CLAMP_EDGE, MFCS_ADDR_CLAMP_EDGE};
   static const uint8_t cmp[16] = {0, 1, 3, 4, 6, 2, 5, 7, 0};
   for (unsigned i = 0; i < p->fsi.inline_sampler_count && i < MF_AIR_MAX_INLINE_SAMPLERS; i++) {
      const uint64_t bits = p->fsi.inline_sampler_bits[i];
      struct sampler_key *sk = &smp[MFCS_MAX_SAMPLERS + i];
      sk->used = 1;
      sk->addr_s = addr[bits & 7];
      sk->addr_t = addr[(bits >> 3) & 7];
      sk->mag_linear = (bits >> 9) & 1;
      sk->min_linear = (bits >> 11) & 1;
      sk->normalized = !((bits >> 15) & 1);
      sk->border = (bits >> 56) & 3;
      sk->addr_r = addr[(bits >> 6) & 7];
      sk->compare = cmp[(bits >> 16) & 15];
      sk->mip = (bits >> 13) & 3;
      smp_key_lod(sk, _mesa_half_to_float((uint16_t)(bits >> 24)), _mesa_half_to_float((uint16_t)(bits >> 40)),
                  (unsigned)((bits >> 20) & 15) + 1);
   }
}

static nir_shader *
build_fs(const struct airp_pipeline *p, const struct airp_key *k, char *err, size_t errlen)
{
   const uint32_t fmt = k->dst_format;
   nir_shader *s = nir_shader_clone(NULL, p->fs);
   NIR_PASS(_, s, nir_lower_returns);
   /* textures, while this is still a fragment shader */
   uint8_t tfmt[MFCS_MAX_TEXTURES] = {0};
   uint32_t tswz[MFCS_MAX_TEXTURES] = {0};
   struct sampler_key smp[MFCS_MAX_SAMPLERS + MF_AIR_MAX_INLINE_SAMPLERS];
   memset(smp, 0, sizeof(smp));
   bool bad = false;
   tex_key(p, k, tfmt, tswz, smp, err, errlen, &bad);
   if (bad) {
      ralloc_free(s);
      return NULL;
   }
   uint32_t mip_used = 0;   /* levels past 0 come from the parameter block's mip table (AIRP_MIP_TABLE) */
   struct lower_ctx lc = {.tex_fmt = tfmt, .tex_swz = tswz, .smp = smp, .ubo = true, .unbound_zero = true,
                          .tex_mem_base = AIRP_SLOT_TEX0, .tex_param_base = 0, .mip_used = &mip_used,
                          .mip_slot_base = 0, .err = err, .err_size = errlen};
   NIR_PASS(_, s, nir_shader_instructions_pass, lower_instr, nir_metadata_none, &lc);
   if (lc.failed) {
      ralloc_free(s);
      return NULL;
   }
   s->info.num_textures = 0;
   s->info.num_images = 0;

   nir_function_impl *impl = nir_shader_get_entrypoint(s);
   struct io_map m;
   if (!map_io(s, &m)) {
      snprintf(err, errlen, "%s: too many fragment inputs and outputs", p->name);
      ralloc_free(s);
      return NULL;
   }
   struct fs_lower L = {
      .kill = nir_local_variable_create(impl, glsl_bool_type(), "kill"),
      .front = nir_local_variable_create(impl, glsl_bool_type(), "front"),
      .cur = nir_local_variable_create(impl, glsl_vec4_type(), "cur"),
   };
   nir_shader_intrinsics_pass(s, lower_fs_instr, nir_metadata_none, &L);
   nir_variable *out = NULL;
   for (unsigned v = 0; v < m.n; v++) {
      const nir_variable *from = m.from[v];
      if (from->data.mode == nir_var_shader_out) {
         if (from->data.location == FRAG_RESULT_DATA0)
            out = m.to[v];
         continue;
      }
      const int loc = from->data.location;
      if (loc != VARYING_SLOT_POS && (loc < VARYING_SLOT_VAR0 || loc >= VARYING_SLOT_VAR0 + (int)p->vary.count)) {
         snprintf(err, errlen, "%s: fragment input at location %d", p->name, loc);
         ralloc_free(s);
         return NULL;
      }
      if (!glsl_type_is_vector_or_scalar(from->type)) {
         snprintf(err, errlen, "%s: fragment input %s is not a vector", p->name, from->name);
         ralloc_free(s);
         return NULL;
      }
   }
   char name[64];
   snprintf(name, sizeof(name), "airp_fs_%u", fmt);
   compute_stage(s, name);
   s->info.derivative_group = DERIVATIVE_GROUP_QUADS;

   nir_cf_list body;
   nir_cf_extract(&body, nir_before_impl(impl), nir_after_impl(impl));
   nir_builder bb = nir_builder_at(nir_before_impl(impl));
   nir_builder *b = &bb;
   const unsigned stride = (1 + p->vary.count) * 16;

   /* lane l of the 8x8 tile: quad l / 4 at (l / 4 % 4, l / 16) * 2, then (l & 1, l >> 1 & 1) inside it */
   nir_def *l = nir_channel(b, nir_load_local_invocation_id(b), 0);
   nir_def *wg = nir_load_workgroup_id(b);
   nir_def *qx = nir_iand_imm(b, nir_ushr_imm(b, l, 2), 3), *qy = nir_ushr_imm(b, l, 4);
   nir_def *tx = nir_ior(b, nir_ishl_imm(b, qx, 1), nir_iand_imm(b, l, 1));
   nir_def *ty = nir_ior(b, nir_ishl_imm(b, qy, 1), nir_iand_imm(b, nir_ushr_imm(b, l, 1), 1));
   nir_def *o = hdr_load(b, 2, offsetof(struct airp_header, ox));
   nir_def *tile_x = nir_iadd(b, nir_channel(b, o, 0), nir_ishl_imm(b, nir_channel(b, wg, 0), 3));
   nir_def *tile_y = nir_iadd(b, nir_channel(b, o, 1), nir_ishl_imm(b, nir_channel(b, wg, 1), 3));
   nir_def *x = nir_iadd(b, tile_x, tx), *y = nir_iadd(b, tile_y, ty);
   nir_def *clip = hdr_load(b, 4, offsetof(struct airp_header, clip));
   /* the vertex kernel's bounds (per 32 vertices): a tile outside them has nothing to draw */
   nir_def *nent = nir_ushr_imm(b, nir_iadd_imm(b, hdr_load(b, 1, offsetof(struct airp_header, nvert)), 31), 5);
   nir_variable *bv = nir_local_variable_create(impl, glsl_ivec4_type(), "bounds");
   nir_variable *be = nir_local_variable_create(impl, glsl_int_type(), "bent");
   nir_store_var(b, bv, nir_imm_ivec4(b, 0x7fffffff, 0x7fffffff, -0x7fffffff, -0x7fffffff), 0xf);
   nir_store_var(b, be, nir_imm_int(b, 0), 0x1);
   nir_push_loop(b);
   {
      nir_def *e = nir_load_var(b, be);
      nir_break_if(b, nir_ige(b, e, nir_umin(b, nent, nir_imm_int(b, AIRP_VOUT_BASE / 16))));
      nir_def *r = ssbo_load(b, 4, AIRP_SLOT_VOUT, nir_ishl_imm(b, e, 4), 16);
      nir_def *c = nir_load_var(b, bv);
      nir_store_var(b, bv, nir_vec4(b, nir_imin(b, nir_channel(b, c, 0), nir_channel(b, r, 0)),
                                    nir_imin(b, nir_channel(b, c, 1), nir_channel(b, r, 1)),
                                    nir_imax(b, nir_channel(b, c, 2), nir_channel(b, r, 2)),
                                    nir_imax(b, nir_channel(b, c, 3), nir_channel(b, r, 3))), 0xf);
      nir_store_var(b, be, nir_iadd_imm(b, e, 1), 0x1);
   }
   nir_pop_loop(b, NULL);
   nir_def *bnd = nir_load_var(b, bv);
   nir_def *live = nir_iand(b, nir_iand(b, nir_ige(b, nir_channel(b, bnd, 2), tile_x),
                                        nir_ige(b, nir_channel(b, bnd, 3), tile_y)),
                            nir_iand(b, nir_ilt(b, nir_channel(b, bnd, 0), nir_iadd_imm(b, tile_x, 8)),
                                     nir_ilt(b, nir_channel(b, bnd, 1), nir_iadd_imm(b, tile_y, 8))));
   /* too many vertices to keep bounds for: every tile shades */
   live = nir_ior(b, live, nir_ilt(b, nir_imm_int(b, AIRP_VOUT_BASE / 16), nent));
   nir_push_if(b, live);
   nir_def *in_clip = nir_iand(b, nir_iand(b, nir_ige(b, x, nir_channel(b, clip, 0)), nir_ige(b, y, nir_channel(b, clip, 1))),
                               nir_iand(b, nir_ilt(b, x, nir_channel(b, clip, 2)), nir_ilt(b, y, nir_channel(b, clip, 3))));
   nir_def *cx = nir_imin(b, nir_imax(b, x, nir_channel(b, clip, 0)), nir_iadd_imm(b, nir_channel(b, clip, 2), -1));
   nir_def *cy = nir_imin(b, nir_imax(b, y, nir_channel(b, clip, 1)), nir_iadd_imm(b, nir_channel(b, clip, 3), -1));
   const unsigned bpp = fmt == 115 ? 8 : 4;
   nir_def *addr = nir_iadd(b, nir_imul(b, cy, hdr_load(b, 1, offsetof(struct airp_header, dst_pitch))),
                            nir_imul_imm(b, cx, bpp));
   /* the target is read only where a triangle covers the pixel (in place: over PCIe) */
   nir_store_var(b, L.cur, nir_imm_zero(b, 4, 32), 0xf);
   nir_variable *loaded = nir_local_variable_create(impl, glsl_bool_type(), "loaded");
   nir_store_var(b, loaded, nir_imm_false(b), 0x1);
   nir_variable *hit = nir_local_variable_create(impl, glsl_bool_type(), "hit");
   nir_variable *vt = nir_local_variable_create(impl, glsl_int_type(), "tri");
   nir_store_var(b, hit, nir_imm_false(b), 0x1);
   nir_store_var(b, vt, nir_imm_int(b, 0), 0x1);
   nir_def *pc = nir_vec2(b, nir_fadd_imm(b, nir_i2f32(b, x), 0.5), nir_fadd_imm(b, nir_i2f32(b, y), 0.5));
   nir_def *ntri = hdr_load(b, 1, offsetof(struct airp_header, ntri));
   nir_def *flags = hdr_load(b, 1, offsetof(struct airp_header, flags));

   nir_loop *loop = nir_push_loop(b);
   {
      nir_def *t = nir_load_var(b, vt);
      nir_break_if(b, nir_ige(b, t, ntri));
      /* the triangle's vertices (output order); strips: every other one reversed to keep the winding */
      nir_def *iv[3], *first;
      if (k->primitive == 4) {
         nir_def *odd = nir_ine_imm(b, nir_iand_imm(b, t, 1), 0);
         iv[0] = nir_bcsel(b, odd, nir_iadd_imm(b, t, 1), t);
         iv[1] = nir_bcsel(b, odd, t, nir_iadd_imm(b, t, 1));
         iv[2] = nir_iadd_imm(b, t, 2);
         first = t;
      } else {
         iv[0] = nir_imul_imm(b, t, 3);
         iv[1] = nir_iadd_imm(b, iv[0], 1);
         iv[2] = nir_iadd_imm(b, iv[0], 2);
         first = iv[0];
      }
      nir_def *vb[3], *pos[3];
      for (int i = 0; i < 3; i++) {
         vb[i] = nir_iadd_imm(b, nir_imul_imm(b, iv[i], (int)stride), AIRP_VOUT_BASE);
         pos[i] = ssbo_load(b, 4, AIRP_SLOT_VOUT, vb[i], 16);
      }
      nir_def *vfirst = nir_iadd_imm(b, nir_imul_imm(b, first, (int)stride), AIRP_VOUT_BASE);
      nir_def *area = edge(b, pos[0], pos[1], pos[2]);
      /* window coordinates (y down): clockwise on screen is a positive area */
      nir_def *ccw = nir_ine_imm(b, nir_iand_imm(b, flags, AIRP_F_CCW), 0);
      nir_def *front = nir_bcsel(b, ccw, nir_flt_imm(b, area, 0.0), nir_fgt_imm(b, area, 0.0));
      nir_def *culled = nir_ior(b, nir_iand(b, nir_ine_imm(b, nir_iand_imm(b, flags, AIRP_F_CULL_BACK), 0), nir_inot(b, front)),
                                nir_iand(b, nir_ine_imm(b, nir_iand_imm(b, flags, AIRP_F_CULL_FRONT), 0), front));
      nir_def *visible = nir_iand(b, nir_iand(b, nir_fgt_imm(b, nir_channel(b, pos[0], 3), 0.0),
                                              nir_fgt_imm(b, nir_channel(b, pos[1], 3), 0.0)),
                                  nir_fgt_imm(b, nir_channel(b, pos[2], 3), 0.0));
      visible = nir_iand(b, visible, nir_iand(b, nir_fneu_imm(b, area, 0.0), nir_inot(b, culled)));
      nir_def *sgn = nir_bcsel(b, nir_flt_imm(b, area, 0.0), nir_imm_float(b, -1.0f), nir_imm_float(b, 1.0f));
      nir_def *e0 = edge(b, pos[1], pos[2], pc), *e1 = edge(b, pos[2], pos[0], pc), *e2 = edge(b, pos[0], pos[1], pc);
      nir_def *cov = nir_iand(b, nir_iand(b, in_clip, visible),
                              nir_iand(b, inside(b, e0, pos[1], pos[2], sgn),
                                       nir_iand(b, inside(b, e1, pos[2], pos[0], sgn), inside(b, e2, pos[0], pos[1], sgn))));
      nir_if *any = nir_push_if(b, nir_vote_any(b, 1, cov));
      {
         nir_push_if(b, nir_iand(b, cov, nir_inot(b, nir_load_var(b, loaded))));
         nir_store_var(b, L.cur, dst_load(b, fmt, addr), 0xf);
         nir_store_var(b, loaded, nir_imm_true(b), 0x1);
         nir_pop_if(b, NULL);
         struct plane P;
         nir_def *d1 = nir_fsub(b, pos[1], pos[0]), *d2 = nir_fsub(b, pos[2], pos[0]);
         P.d1x = nir_channel(b, d1, 0);
         P.d1y = nir_channel(b, d1, 1);
         P.d2x = nir_channel(b, d2, 0);
         P.d2y = nir_channel(b, d2, 1);
         nir_def *det = nir_fsub(b, nir_fmul(b, P.d1x, P.d2y), nir_fmul(b, P.d2x, P.d1y));
         P.idet = nir_frcp(b, nir_bcsel(b, nir_feq_imm(b, det, 0.0), nir_imm_float(b, 1.0f), det));
         nir_def *rel = nir_fsub(b, pc, nir_trim_vector(b, pos[0], 2));
         P.rx = nir_channel(b, rel, 0);
         P.ry = nir_channel(b, rel, 1);
         nir_def *zw = plane_eval(b, &P, nir_channels(b, pos[0], 0xc), nir_channels(b, pos[1], 0xc),
                                  nir_channels(b, pos[2], 0xc)); /* z, 1/w */
         nir_def *q[3] = {nir_channel(b, pos[0], 3), nir_channel(b, pos[1], 3), nir_channel(b, pos[2], 3)};
         nir_def *iq = nir_frcp(b, nir_channel(b, zw, 1));
         for (unsigned v = 0; v < m.n; v++) {
            const nir_variable *from = m.from[v];
            if (from->data.mode != nir_var_shader_in)
               continue;
            unsigned nc;
            bool flt;
            var_type(&m, v, &nc, &flt);
            nir_def *val;
            if (from->data.location == VARYING_SLOT_POS) {
               val = nir_vec4(b, nir_channel(b, pc, 0), nir_channel(b, pc, 1), nir_channel(b, zw, 0), nir_channel(b, zw, 1));
            } else {
               const int off = 16 * (1 + from->data.location - VARYING_SLOT_VAR0);
               if (!flt || from->data.interpolation == INTERP_MODE_FLAT) {
                  val = ssbo_load(b, 4, AIRP_SLOT_VOUT, nir_iadd_imm(b, vfirst, off), 16);
               } else {
                  nir_def *a[3];
                  for (int i = 0; i < 3; i++)
                     a[i] = ssbo_load(b, 4, AIRP_SLOT_VOUT, nir_iadd_imm(b, vb[i], off), 16);
                  if (from->data.interpolation == INTERP_MODE_NOPERSPECTIVE) {
                     val = plane_eval(b, &P, a[0], a[1], a[2]);
                  } else {
                     val = nir_fmul(b, plane_eval(b, &P, nir_fmul(b, a[0], q[0]), nir_fmul(b, a[1], q[1]),
                                                  nir_fmul(b, a[2], q[2])),
                                    iq);
                  }
               }
            }
            nir_store_var(b, m.to[v], nir_trim_vector(b, val, nc), nir_component_mask(nc));
         }
         if (out)
            nir_store_var(b, out, nir_imm_zero(b, glsl_get_vector_elements(out->type), 32),
                          nir_component_mask(glsl_get_vector_elements(out->type)));
         nir_store_var(b, L.kill, nir_imm_false(b), 0x1);
         nir_store_var(b, L.front, front, 0x1);
         nir_cf_reinsert(&body, b->cursor);
         b->cursor = nir_after_cf_list(&any->then_list);
         nir_def *cur = nir_load_var(b, L.cur);
         nir_def *res = cur;
         if (out) {
            nir_def *r = nir_load_var(b, out);
            if (r->bit_size != 32)
               r = nir_f2f32(b, r);
            /* missing components: 0, 0, 0, 1 */
            nir_def *ch[4];
            for (unsigned i = 0; i < 4; i++)
               ch[i] = i < r->num_components ? nir_channel(b, r, i) : nir_imm_float(b, i == 3 ? 1.0f : 0.0f);
            res = dst_quantize(b, fmt, blend(b, &p->color, fmt, nir_vec(b, ch, 4), cur));
         }
         nir_def *ok = nir_iand(b, cov, nir_inot(b, nir_load_var(b, L.kill)));
         nir_store_var(b, L.cur, nir_bcsel(b, ok, res, cur), 0xf);
         nir_store_var(b, hit, nir_ior(b, nir_load_var(b, hit), ok), 0x1);
      }
      nir_pop_if(b, any);
      nir_store_var(b, vt, nir_iadd_imm(b, t, 1), 0x1);
   }
   nir_pop_loop(b, loop);
   nir_push_if(b, nir_load_var(b, hit));
   dst_store(b, fmt, addr, nir_load_var(b, L.cur));
   nir_pop_if(b, NULL);
   nir_pop_if(b, NULL); /* live */
   nir_progress(true, impl, nir_metadata_none);
   nir_foreach_variable_with_modes_safe(v, s, nir_var_shader_in | nir_var_shader_out)
      exec_node_remove(&v->node);
   return s;
}

bool
airp_compile(struct airp_pipeline *p, const struct airp_key *k, bool print_nir, struct paco_kernel *vs,
             struct paco_kernel *fs, char *err, size_t errlen)
{
   memset(vs, 0, sizeof(*vs));
   memset(fs, 0, sizeof(*fs));
   if (k->primitive != 3 && k->primitive != 4) {
      snprintf(err, errlen, "%s: primitive type %u (only triangles and strips)", p->name, k->primitive);
      return false;
   }
   if (k->dst_format != 115 && k->dst_format != 80 && k->dst_format != 70) {
      snprintf(err, errlen, "%s: target format %u", p->name, k->dst_format);
      return false;
   }
   if (k->in_place & (1u << AIRP_SLOT_HDR | 1u << AIRP_SLOT_VOUT | 1u << AIRP_SLOT_PARAM)) {
      snprintf(err, errlen, "%s: in-place header, vertex-out or parameters", p->name);
      return false;
   }
   static const unsigned local[3] = {AIRP_LOCAL, 1, 1};
   uint32_t place = k->in_place & p->info.vs_buffers;
   nir_shader *v = build_vs(p, k, err, errlen);
   if (!v)
      return false;
   if (place)
      nir_shader_instructions_pass(v, lower_in_place, nir_metadata_none, &place);
   nir_validate_shader(v, "airp vs");
   uint32_t used = (p->info.vs_buffers & ~place) | 1u << AIRP_SLOT_HDR | 1u << AIRP_SLOT_VOUT |
                   (k->index_type ? 1u << AIRP_SLOT_INDEX : 0);
   if (!paco_compile_nir(v, local, used, print_nir, false, vs, err, errlen))
      return false;
   uint32_t texslots = 0;
   for (unsigned t = 0; t < AIRP_MAX_TEX; t++)
      if ((p->fsi.texture_mask >> t & 1) && k->tex_format[t])
         texslots |= 1u << (AIRP_SLOT_TEX0 + t);
   place = k->in_place & (p->info.fs_buffers | texslots | 1u << AIRP_SLOT_DST);
   nir_shader *f = build_fs(p, k, err, errlen);
   if (!f) {
      paco_kernel_free(vs);
      return false;
   }
   if (place)
      nir_shader_instructions_pass(f, lower_in_place, nir_metadata_none, &place);
   nir_validate_shader(f, "airp fs");
   used = ((p->info.fs_buffers | texslots | 1u << AIRP_SLOT_DST) & ~place) | 1u << AIRP_SLOT_HDR |
          1u << AIRP_SLOT_VOUT | (texslots ? 1u << AIRP_SLOT_PARAM : 0);
   if (!paco_compile_nir(f, local, used, print_nir, false, fs, err, errlen)) {
      paco_kernel_free(vs);
      return false;
   }
   return true;
}

/* ---- self test (pectin-aco --airp): a QuartzCore-like pipeline built by hand in NIR, as air2nir makes
 * them (no AIR needed), compiled for the variants WindowServer's desktop draws need ---- */

static nir_shader *
selftest_vs(void)
{
   nir_builder bb = nir_builder_init_simple_shader(MESA_SHADER_VERTEX, paco_nir_options(), "selftest_vs");
   nir_builder *b = &bb;
   nir_variable *a0 = nir_variable_create(b->shader, nir_var_shader_in, glsl_vec4_type(), "attr");
   a0->data.location = VERT_ATTRIB_GENERIC0;
   nir_variable *a1 = nir_variable_create(b->shader, nir_var_shader_in, glsl_vec_type(2), "attr");
   a1->data.location = VERT_ATTRIB_GENERIC1;
   nir_variable *a2 = nir_variable_create(b->shader, nir_var_shader_in, glsl_vec4_type(), "attr");
   a2->data.location = VERT_ATTRIB_GENERIC2;
   nir_variable *op = nir_variable_create(b->shader, nir_var_shader_out, glsl_vec4_type(), "air.position");
   op->data.location = VARYING_SLOT_POS;
   nir_variable *ot = nir_variable_create(b->shader, nir_var_shader_out, glsl_vec_type(2), "air.vertex_output");
   ot->data.location = VARYING_SLOT_VAR0;
   nir_variable *oc = nir_variable_create(b->shader, nir_var_shader_out, glsl_vec4_type(), "air.vertex_output");
   oc->data.location = VARYING_SLOT_VAR1;
   nir_def *p = nir_load_var(b, a0);
   nir_def *r[4];
   for (int i = 0; i < 4; i++) {
      nir_def *row = nir_load_ubo(b, 4, 32, nir_imm_int(b, 2), nir_imm_int(b, 16 * i), .align_mul = 16,
                                  .align_offset = 0, .range_base = 0, .range = ~0u);
      r[i] = nir_fdot4(b, row, p);
   }
   nir_store_var(b, op, nir_vec(b, r, 4), 0xf);
   nir_store_var(b, ot, nir_load_var(b, a1), 0x3);
   nir_store_var(b, oc, nir_load_var(b, a2), 0xf);
   return b->shader;
}

static nir_shader *
selftest_fs(bool fetch)
{
   nir_builder bb = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT, paco_nir_options(), "selftest_fs");
   nir_builder *b = &bb;
   nir_variable *it = nir_variable_create(b->shader, nir_var_shader_in, glsl_vec_type(2), "tc");
   it->data.location = VARYING_SLOT_VAR0;
   it->data.interpolation = INTERP_MODE_SMOOTH;
   nir_variable *ic = nir_variable_create(b->shader, nir_var_shader_in, glsl_vec4_type(), "col");
   ic->data.location = VARYING_SLOT_VAR1;
   ic->data.interpolation = INTERP_MODE_NOPERSPECTIVE;
   nir_variable *ip = nir_variable_create(b->shader, nir_var_shader_in, glsl_vec4_type(), "air.position");
   ip->data.location = VARYING_SLOT_POS;
   nir_variable *o = nir_variable_create(b->shader, nir_var_shader_out, glsl_vec4_type(), "air.render_target");
   o->data.location = FRAG_RESULT_DATA0;
   nir_def *tc = nir_load_var(b, it);
   nir_tex_instr *t = nir_tex_instr_create(b->shader, 1);
   t->sampler_dim = GLSL_SAMPLER_DIM_2D;
   t->op = nir_texop_tex;
   t->dest_type = nir_type_float32;
   t->coord_components = 2;
   t->texture_index = 0;
   t->sampler_index = 0;
   t->src[0] = nir_tex_src_for_ssa(nir_tex_src_coord, tc);
   nir_def_init(&t->instr, &t->def, 4, 32);
   nir_builder_instr_insert(b, &t->instr);
   nir_def *c = nir_fmul(b, &t->def, nir_load_var(b, ic));
   nir_def *pos = nir_load_var(b, ip);
   nir_demote_if(b, nir_flt_imm(b, nir_channel(b, pos, 0), 0.0));
   if (fetch) {
      nir_def *d[4];
      for (int i = 0; i < 4; i++)
         d[i] = nir_load_tlb_color_brcm(b, 1, 32, nir_imm_int(b, 0), .base = 0, .component = i);
      c = nir_fadd(b, c, nir_fmul_imm(b, nir_vec(b, d, 4), 0.5));
   }
   nir_store_var(b, o, c, 0xf);
   return b->shader;
}

int
airp_selftest(bool print_nir)
{
   if (!paco_nir_options()) {
      printf("airp: Mesa has no Polaris device description\n");
      return 1;
   }
   int bad = 0;
   for (int variant = 0; variant < 2; variant++) {
      struct airp_pipeline *p = calloc(1, sizeof(*p));
      snprintf(p->name, sizeof(p->name), "selftest%d", variant);
      p->vs = selftest_vs();
      p->fs = selftest_fs(variant == 1);
      p->vary.count = 2;
      p->vsi.buffer_mask = 1u << 2;
      p->vsi.vertex_input_mask = 7;
      p->fsi.texture_mask = 1;
      p->fsi.sampler_mask = 1;
      p->color = (struct mfrp_color_desc){.pixel_format = 115, .blend = variant == 0, .src_rgb = 1, .dst_rgb = 5,
                                          .op_rgb = 0, .src_a = 1, .dst_a = 5, .op_a = 0, .write_mask = 0xf};
      p->attr[0] = (struct mfrp_vertex_attr){.format = 31, .buffer = 1, .offset = 0};
      p->attr[1] = (struct mfrp_vertex_attr){.format = 25, .buffer = 1, .offset = 16};
      p->attr[2] = (struct mfrp_vertex_attr){.format = 9, .buffer = 1, .offset = 20};
      p->layout[1] = (struct mfrp_vertex_layout){.stride = 24, .step_function = 1, .step_rate = 1};
      p->info.vs_buffers = (1u << 2) | (1u << 1);
      p->info.attr_buffers = 1u << 1;
      p->info.fs_textures = 1;
      p->info.fs_samplers = 1;
      p->info.varyings = 2;
      static const struct {
         const char *what;
         uint8_t prim, index;
         uint32_t dst, tex, inplace;
         uint8_t linear;
      } cases[] = {
         {"list u16, RGBA16F <- RGBA16F (VRAM), nearest", 3, 1, 115, 115, 0, 0},
         {"strip, RGBA16F <- BGRA8 (in place), linear", 4, 0, 115, 80, 1u << AIRP_SLOT_TEX0, 1},
         {"list u32, BGRA8 <- RGBA16F, linear, vertex buffer in place", 3, 2, 80, 115, 1u << 1, 1},
         {"list u16, RGBA16F in place <- RGBA16F in place, vertex buffers in place", 3, 1, 115, 115,
          1u << AIRP_SLOT_DST | 1u << AIRP_SLOT_TEX0 | 1u << 1 | 1u << 2, 1},
      };
      for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
         struct airp_key k;
         memset(&k, 0, sizeof(k));
         k.primitive = cases[i].prim;
         k.index_type = cases[i].index;
         k.dst_format = cases[i].dst;
         k.tex_format[0] = cases[i].tex;
         k.in_place = cases[i].inplace;
         k.smp[0].valid = 1;
         k.smp[0].normalized = 1;
         k.smp[0].min_linear = k.smp[0].mag_linear = cases[i].linear;
         struct paco_kernel vs, fs;
         char err[400];
         if (!airp_compile(p, &k, print_nir, &vs, &fs, err, sizeof(err))) {
            printf("airp %s %-60s FAILED: %s\n", p->name, cases[i].what, err);
            bad++;
            continue;
         }
         printf("airp %s %-60s vs %4u dw %3u vgpr scratch %u | fs %5u dw %3u vgpr %3u sgpr scratch %u\n", p->name,
                cases[i].what, vs.h.code_dw, vs.h.num_vgprs, vs.h.scratch_bytes_per_wave, fs.h.code_dw,
                fs.h.num_vgprs, fs.h.num_sgprs, fs.h.scratch_bytes_per_wave);
         bad += vs.h.scratch_bytes_per_wave || fs.h.scratch_bytes_per_wave;
         paco_kernel_free(&vs);
         paco_kernel_free(&fs);
      }
      airp_destroy(p);
   }
   return bad;
}

_Static_assert(RP_MIP_TABLE == AIRP_MIP_TABLE && RP_MIP_SLOT_BYTES == AIRP_MIP_SLOT_BYTES, "air_polaris.h mip table");

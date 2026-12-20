/*
 * mfws_polaris: mfws's fragment shaders as Polaris compute kernels (see mfws_polaris.h).
 *
 * build_fs (mfws_shaders.inc) builds the fragment shader exactly as for V3D. Then:
 *   - its varyings (VAR0 texcoords, VAR1 colour) and its colour output become local variables;
 *   - nir_load_tlb_color_brcm (the destination) reads the pixel's current value;
 *   - nir_demote_if marks the pixel as not written by this triangle;
 *   - the whole body moves into a loop over the draw's triangles, run when any lane of the wave
 *     covers the triangle (a uniform condition, so ddx / ddy see all four lanes of each quad);
 *   - a prologue finds the pixel and reads the destination, an epilogue stores it once.
 * The shader is then compiled for gfx803 by paco_compile_nir (ACO).
 */
#include "mfws_polaris.h"

#include <stdio.h>
#include <string.h>

#include "compiler/glsl_types.h"
#include "nir.h"
#include "nir_builder.h"
#include "util/ralloc.h"

#define PARAM_STRIDE 1024u
#define MFWS_NIR_OPTIONS paco_nir_options()
#include "../compositor/mfws_shaders.inc"

enum { HEADER_BYTES = 64, VERTEX_BYTES = MFWSP_VERTEX_FLOATS * 4 };
_Static_assert(sizeof(struct mfwsp_header) == HEADER_BYTES, "mfwsp_header layout");

static bool
supported(uint64_t key, int dst_fmt, char *err, size_t errlen)
{
   const char *why = NULL;
   if (key == KEY_ONEPASS || KEY_XR2P(key) || KEY_XR1P(key))
      why = "two-plane or paired render targets";
   else if (KEY_BLEND(key))
      why = "fixed-function blending (use a shader blend)";
   else if (KEY_BLUR_TMU(key))
      why = "texture-unit blur sampling";
   else if (KEY_CPROG(key, 0) || KEY_CPROG(key, 1))
      why = "colour programs";
   else if (dst_fmt != MFWS_FMT_BGRA8 && dst_fmt != MFWS_FMT_RGBA8 && dst_fmt != MFWS_FMT_XR10 &&
            dst_fmt != MFWS_FMT_RGBA16F)
      why = "this destination format";
   else if ((dst_fmt == MFWS_FMT_XR10) != (KEY_XR10(key) != 0) || (dst_fmt == MFWS_FMT_RGBA16F) != (KEY_F16(key) != 0))
      why = "a key for another destination format";
   if (why)
      snprintf(err, errlen, "mfws key 0x%016llx: %s not supported yet", (unsigned long long)key, why);
   return !why;
}

struct lower {
   nir_variable *in_uv, *in_col, *out;            /* the fragment shader's */
   nir_variable *uv, *col, *res, *kill, *cur;     /* local replacements */
   bool xr;
};

/* Varyings and outputs become locals; destination reads and demotes are rewritten. */
static bool
lower_frag_instr(nir_builder *b, nir_instr *instr, void *data)
{
   struct lower *L = data;
   if (instr->type == nir_instr_type_deref) {
      nir_deref_instr *d = nir_instr_as_deref(instr);
      if (d->deref_type != nir_deref_type_var)
         return false;
      nir_variable *to = d->var == L->in_uv ? L->uv : d->var == L->in_col ? L->col : d->var == L->out ? L->res : NULL;
      if (!to)
         return false;
      d->var = to;
      d->modes = nir_var_function_temp;
      return true;
   }
   if (instr->type != nir_instr_type_intrinsic)
      return false;
   nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
   b->cursor = nir_before_instr(instr);
   switch (in->intrinsic) {
   case nir_intrinsic_load_tlb_color_brcm: {
      nir_def *cur = nir_load_var(b, L->cur);
      nir_def_replace(&in->def, L->xr ? cur : nir_channel(b, cur, nir_intrinsic_component(in)));
      return true;
   }
   case nir_intrinsic_demote_if:
      nir_store_var(b, L->kill, nir_ior(b, nir_load_var(b, L->kill), in->src[0].ssa), 0x1);
      nir_instr_remove(instr);
      return true;
   case nir_intrinsic_demote:
   case nir_intrinsic_terminate:
      nir_store_var(b, L->kill, nir_imm_true(b), 0x1);
      nir_instr_remove(instr);
      return true;
   default:
      return false;
   }
}

/* Edge function of the directed edge a -> b at p: cross(b - a, p - a), computed from the lower endpoint
 * (by y, then x) so the two triangles sharing an edge get exactly opposite values. */
static nir_def *
edge(nir_builder *b, nir_def *a, nir_def *c, nir_def *p)
{
   nir_def *ax = nir_channel(b, a, 0), *ay = nir_channel(b, a, 1);
   nir_def *cx = nir_channel(b, c, 0), *cy = nir_channel(b, c, 1);
   nir_def *swap = nir_ior(b, nir_flt(b, cy, ay), nir_iand(b, nir_feq(b, cy, ay), nir_flt(b, cx, ax)));
   nir_def *lo = nir_bcsel(b, swap, c, a), *hi = nir_bcsel(b, swap, a, c);
   nir_def *d = nir_fsub(b, hi, lo), *q = nir_fsub(b, p, lo);
   nir_def *e = nir_fsub(b, nir_fmul(b, nir_channel(b, d, 0), nir_channel(b, q, 1)),
                         nir_fmul(b, nir_channel(b, d, 1), nir_channel(b, q, 0)));
   return nir_bcsel(b, swap, nir_fneg(b, e), e);
}

/* Is p inside edge a -> b of a triangle with orientation sign sgn? On the edge itself, the edge owns
 * the pixel if, in the triangle's normalised orientation, it points down, or exactly left. */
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
hdr(nir_builder *b, unsigned n, int off)
{
   return ubo_load(b, n, MFWSP_SLOT_DRAW, nir_imm_int(b, off));
}

/* The destination word(s) at byte offset addr, as the fragment shader's TLB reads see them. */
static nir_def *
dst_load(nir_builder *b, int dst_fmt, nir_def *addr)
{
   nir_def *slot = nir_imm_int(b, MFWSP_SLOT_DST);
   if (dst_fmt == MFWS_FMT_RGBA16F) {
      nir_def *w = nir_load_ssbo(b, 2, 32, slot, addr, .align_mul = 8, .align_offset = 0);
      nir_def *lo = nir_unpack_half_2x16(b, nir_channel(b, w, 0));
      nir_def *hi = nir_unpack_half_2x16(b, nir_channel(b, w, 1));
      return nir_vec4(b, nir_channel(b, lo, 0), nir_channel(b, lo, 1), nir_channel(b, hi, 0), nir_channel(b, hi, 1));
   }
   nir_def *w = nir_load_ssbo(b, 1, 32, slot, addr, .align_mul = 4, .align_offset = 0);
   if (dst_fmt == MFWS_FMT_XR10)
      return w;
   nir_def *c = nir_unpack_unorm_4x8(b, w);
   if (dst_fmt == MFWS_FMT_RGBA8)
      return c;
   return nir_vec4(b, nir_channel(b, c, 2), nir_channel(b, c, 1), nir_channel(b, c, 0), nir_channel(b, c, 3));
}

/* The value the render target holds after storing v (8-bit: unorm, RGBA16F: half floats). */
static nir_def *
dst_quantize(nir_builder *b, int dst_fmt, nir_def *v)
{
   if (dst_fmt == MFWS_FMT_XR10)
      return v;
   if (dst_fmt == MFWS_FMT_RGBA16F)
      return round_rgba(b, v);
   return q8(b, v);
}

static void
dst_store(nir_builder *b, int dst_fmt, nir_def *addr, nir_def *v)
{
   nir_def *slot = nir_imm_int(b, MFWSP_SLOT_DST);
   if (dst_fmt == MFWS_FMT_RGBA16F) {
      nir_def *w = nir_vec2(b, nir_pack_half_2x16(b, nir_channels(b, v, 0x3)), nir_pack_half_2x16(b, nir_channels(b, v, 0xc)));
      nir_store_ssbo(b, w, slot, addr, .write_mask = 0x3, .align_mul = 8, .align_offset = 0);
      return;
   }
   nir_def *w = v;
   if (dst_fmt != MFWS_FMT_XR10) {
      const bool bgra = dst_fmt == MFWS_FMT_BGRA8;
      nir_def *c[4];
      for (int i = 0; i < 4; i++)
         c[i] = to_u8(b, nir_channel(b, v, i));
      nir_def *r = bgra ? c[2] : c[0], *bl = bgra ? c[0] : c[2];
      w = nir_ior(b, nir_ior(b, r, nir_ishl_imm(b, c[1], 8)), nir_ior(b, nir_ishl_imm(b, bl, 16), nir_ishl_imm(b, c[3], 24)));
   }
   nir_store_ssbo(b, w, slot, addr, .write_mask = 0x1, .align_mul = 4, .align_offset = 0);
}

static nir_shader *
build_cs(uint64_t key, int dst_fmt)
{
   nir_shader *s = build_fs(key);
   nir_function_impl *impl = nir_shader_get_entrypoint(s);
   struct lower L = { .xr = dst_fmt == MFWS_FMT_XR10 };
   nir_foreach_variable_with_modes(v, s, nir_var_shader_in | nir_var_shader_out) {
      if (v->data.mode == nir_var_shader_in && v->data.location == VARYING_SLOT_VAR0)
         L.in_uv = v;
      else if (v->data.mode == nir_var_shader_in && v->data.location == VARYING_SLOT_VAR1)
         L.in_col = v;
      else if (v->data.mode == nir_var_shader_out && v->data.location == FRAG_RESULT_DATA0)
         L.out = v;
   }
   const struct glsl_type *val = L.xr ? glsl_uint_type() : glsl_vec4_type();
   L.uv = nir_local_variable_create(impl, glsl_vec4_type(), "uv");
   L.col = nir_local_variable_create(impl, glsl_vec4_type(), "col");
   L.res = nir_local_variable_create(impl, L.out ? L.out->type : val, "res");
   L.kill = nir_local_variable_create(impl, glsl_bool_type(), "kill");
   L.cur = nir_local_variable_create(impl, val, "cur");
   nir_shader_instructions_pass(s, lower_frag_instr, nir_metadata_none, &L);
   nir_foreach_variable_with_modes_safe(v, s, nir_var_shader_in | nir_var_shader_out)
      exec_node_remove(&v->node);

   s->info.stage = MESA_SHADER_COMPUTE;
   memset(&s->info.cs, 0, sizeof(s->info.cs));
   s->info.derivative_group = DERIVATIVE_GROUP_QUADS; /* lanes 4n..4n+3 are a 2x2 quad (set up below) */
   s->info.name = ralloc_asprintf(s, "mfws_cs_%016llx_%d", (unsigned long long)key, dst_fmt);

   nir_cf_list body;
   nir_cf_extract(&body, nir_before_impl(impl), nir_after_impl(impl));
   nir_builder bb = nir_builder_at(nir_before_impl(impl));
   nir_builder *b = &bb;

   /* lane l of the 8x8 tile: quad l / 4 at (l / 4 % 4, l / 16) * 2, then (l & 1, l >> 1 & 1) inside it */
   nir_def *l = nir_channel(b, nir_load_local_invocation_id(b), 0);
   nir_def *wg = nir_load_workgroup_id(b);
   nir_def *qx = nir_iand_imm(b, nir_ushr_imm(b, l, 2), 3), *qy = nir_ushr_imm(b, l, 4);
   nir_def *tx = nir_ior(b, nir_ishl_imm(b, qx, 1), nir_iand_imm(b, l, 1));
   nir_def *ty = nir_ior(b, nir_ishl_imm(b, qy, 1), nir_iand_imm(b, nir_ushr_imm(b, l, 1), 1));
   nir_def *o = hdr(b, 2, 0);
   nir_def *x = nir_iadd(b, nir_channel(b, o, 0), nir_iadd(b, nir_ishl_imm(b, nir_channel(b, wg, 0), 3), tx));
   nir_def *y = nir_iadd(b, nir_channel(b, o, 1), nir_iadd(b, nir_ishl_imm(b, nir_channel(b, wg, 1), 3), ty));
   nir_def *clip = hdr(b, 4, 8);
   nir_def *rest = hdr(b, 3, 24); /* ntri, pitch, write mask */
   nir_def *ntri = nir_channel(b, rest, 0), *pitch = nir_channel(b, rest, 1), *wm = nir_channel(b, rest, 2);
   nir_def *in_clip = nir_iand(b, nir_iand(b, nir_ige(b, x, nir_channel(b, clip, 0)), nir_ige(b, y, nir_channel(b, clip, 1))),
                               nir_iand(b, nir_ilt(b, x, nir_channel(b, clip, 2)), nir_ilt(b, y, nir_channel(b, clip, 3))));
   /* helper lanes outside the clip read a pixel inside it */
   nir_def *cx = nir_imin(b, nir_imax(b, x, nir_channel(b, clip, 0)), nir_iadd_imm(b, nir_channel(b, clip, 2), -1));
   nir_def *cy = nir_imin(b, nir_imax(b, y, nir_channel(b, clip, 1)), nir_iadd_imm(b, nir_channel(b, clip, 3), -1));
   const unsigned bpp = dst_fmt == MFWS_FMT_RGBA16F ? 8 : 4;
   nir_def *addr = nir_iadd(b, nir_imul(b, cy, pitch), nir_imul_imm(b, cx, bpp));
   nir_store_var(b, L.cur, dst_load(b, dst_fmt, addr), L.xr ? 0x1 : 0xf);
   nir_variable *hit = nir_local_variable_create(impl, glsl_bool_type(), "hit");
   nir_variable *vt = nir_local_variable_create(impl, glsl_int_type(), "tri");
   nir_store_var(b, hit, nir_imm_false(b), 0x1);
   nir_store_var(b, vt, nir_imm_int(b, 0), 0x1);
   nir_def *p = nir_vec2(b, nir_fadd_imm(b, nir_i2f32(b, x), 0.5), nir_fadd_imm(b, nir_i2f32(b, y), 0.5));

   nir_loop *loop = nir_push_loop(b);
   {
      nir_def *t = nir_load_var(b, vt);
      nir_break_if(b, nir_ige(b, t, ntri));
      nir_def *base = nir_iadd_imm(b, nir_imul_imm(b, t, 3 * VERTEX_BYTES), HEADER_BYTES);
      nir_def *pos[3], *uv[3], *col[3];
      for (int i = 0; i < 3; i++) {
         nir_def *vo = nir_iadd_imm(b, base, i * VERTEX_BYTES);
         pos[i] = ubo_load(b, 2, MFWSP_SLOT_DRAW, vo);
         uv[i] = ubo_load(b, 4, MFWSP_SLOT_DRAW, nir_iadd_imm(b, vo, 8));
         col[i] = ubo_load(b, 4, MFWSP_SLOT_DRAW, nir_iadd_imm(b, vo, 24));
      }
      nir_def *area = edge(b, pos[0], pos[1], pos[2]);
      nir_def *sgn = nir_bcsel(b, nir_flt_imm(b, area, 0.0), nir_imm_float(b, -1.0f), nir_imm_float(b, 1.0f));
      nir_def *e0 = edge(b, pos[1], pos[2], p), *e1 = edge(b, pos[2], pos[0], p), *e2 = edge(b, pos[0], pos[1], p);
      nir_def *cov = nir_iand(b, nir_iand(b, in_clip, nir_fneu_imm(b, area, 0.0)),
                              nir_iand(b, inside(b, e0, pos[1], pos[2], sgn),
                                       nir_iand(b, inside(b, e1, pos[2], pos[0], sgn), inside(b, e2, pos[0], pos[1], sgn))));
      nir_if *any = nir_push_if(b, nir_vote_any(b, 1, cov));
      {
         /* Varyings as plane equations from vertex 0, like the V3D's interpolator: exact at the vertex and
          * exactly linear in x and y, so mirror-symmetric pixels get equal values (barycentrics through
          * rcp(area) did not, which flipped SDF normals at diagonal ties). The gradients are uniform. */
         nir_def *d1 = nir_fsub(b, pos[1], pos[0]), *d2 = nir_fsub(b, pos[2], pos[0]);
         nir_def *d1x = nir_channel(b, d1, 0), *d1y = nir_channel(b, d1, 1);
         nir_def *d2x = nir_channel(b, d2, 0), *d2y = nir_channel(b, d2, 1);
         nir_def *det = nir_fsub(b, nir_fmul(b, d1x, d2y), nir_fmul(b, d2x, d1y));
         nir_def *idet = nir_frcp(b, nir_bcsel(b, nir_feq_imm(b, det, 0.0), nir_imm_float(b, 1.0f), det));
         nir_def *rel = nir_fsub(b, p, pos[0]);
         nir_def *rx = nir_channel(b, rel, 0), *ry = nir_channel(b, rel, 1);
         nir_def *v4[2][3] = {{uv[0], uv[1], uv[2]}, {col[0], col[1], col[2]}};
         nir_variable *dstv[2] = {L.uv, L.col};
         for (int k = 0; k < 2; k++) {
            nir_def *a1 = nir_fsub(b, v4[k][1], v4[k][0]), *a2 = nir_fsub(b, v4[k][2], v4[k][0]);
            nir_def *ddx = nir_fmul(b, nir_fsub(b, nir_fmul(b, a1, d2y), nir_fmul(b, a2, d1y)), idet);
            nir_def *ddy = nir_fmul(b, nir_fsub(b, nir_fmul(b, a2, d1x), nir_fmul(b, a1, d2x)), idet);
            nir_store_var(b, dstv[k], nir_fadd(b, v4[k][0], nir_fadd(b, nir_fmul(b, ddx, rx), nir_fmul(b, ddy, ry))), 0xf);
         }
         nir_store_var(b, L.kill, nir_imm_false(b), 0x1);
         nir_cf_reinsert(&body, b->cursor);
         b->cursor = nir_after_cf_list(&any->then_list);
         nir_def *cur = nir_load_var(b, L.cur);
         nir_def *res = nir_load_var(b, L.res);
         if (!L.xr) {
            /* the Metal write mask keeps unwritten channels (V3D: per-channel write disables) */
            nir_def *ch[4];
            for (int i = 0; i < 4; i++) {
               nir_def *on = nir_ior(b, nir_ieq_imm(b, wm, 0), nir_ine_imm(b, nir_iand_imm(b, wm, 8 >> i), 0));
               ch[i] = nir_bcsel(b, on, nir_channel(b, res, i), nir_channel(b, cur, i));
            }
            res = nir_vec(b, ch, 4);
         }
         nir_def *ok = nir_iand(b, cov, nir_inot(b, nir_load_var(b, L.kill)));
         nir_store_var(b, L.cur, nir_bcsel(b, ok, dst_quantize(b, dst_fmt, res), cur), L.xr ? 0x1 : 0xf);
         nir_store_var(b, hit, nir_ior(b, nir_load_var(b, hit), ok), 0x1);
      }
      nir_pop_if(b, any);
      nir_store_var(b, vt, nir_iadd_imm(b, t, 1), 0x1);
   }
   nir_pop_loop(b, loop);
   nir_push_if(b, nir_load_var(b, hit));
   dst_store(b, dst_fmt, addr, nir_load_var(b, L.cur));
   nir_pop_if(b, NULL);
   nir_progress(true, impl, nir_metadata_none);
   return s;
}

/* MFWSP_FMT_V3D: textures and the destination are V3D memory, named by V3D virtual address and size in the
 * header (va[3], size[3]); each access finds its page through the V3D's page table and goes to Pi RAM over
 * PCIe through the AGP aperture. Out-of-range or unmapped accesses read 0 and don't write. */
static nir_def *
v3d_addr(nir_builder *b, int slot, nir_def *off, unsigned bytes, nir_def **ok)
{
   const int i = slot == MFWSP_SLOT_DST ? 2 : slot - MFWSP_SLOT_TEX0;
   nir_def *va = ubo_load(b, 1, MFWSP_SLOT_DRAW, nir_imm_int(b, (int)offsetof(struct mfwsp_header, va) + 4 * i));
   nir_def *size = ubo_load(b, 1, MFWSP_SLOT_DRAW, nir_imm_int(b, (int)offsetof(struct mfwsp_header, size) + 4 * i));
   nir_def *a = nir_iadd(b, va, off);
   nir_def *pte = nir_load_global(b, 1, 32, nir_iadd(b, nir_imm_int64(b, (int64_t)((1ull << 36) | MFWSP_V3D_PT_PHYS)),
                                                     nir_u2u64(b, nir_ishl_imm(b, nir_ushr_imm(b, a, 12), 2))),
                                  .align_mul = 4, .access = ACCESS_CAN_REORDER | ACCESS_NON_WRITEABLE);
   nir_def *frame = nir_iand_imm(b, pte, 0x0fffffff);
   *ok = nir_iand(b, nir_iand(b, nir_ine_imm(b, frame, 0), nir_ult_imm(b, frame, (16ull << 30) >> 12)),
                  nir_ult(b, nir_iadd_imm(b, off, bytes - 1), size));
   return nir_ior(b, nir_imm_int64(b, (int64_t)(1ull << 36)),
                  nir_ior(b, nir_ishl_imm(b, nir_u2u64(b, frame), 12), nir_u2u64(b, nir_iand_imm(b, a, 4095))));
}

static nir_def *
v3d_load(nir_builder *b, int slot, nir_def *off, unsigned ncomp, unsigned align)
{
   nir_def *ok, *addr = v3d_addr(b, slot, off, ncomp * 4, &ok);
   nir_def *zero = nir_imm_zero(b, ncomp, 32);
   nir_push_if(b, ok);
   nir_def *v = nir_load_global(b, ncomp, 32, addr, .align_mul = align);
   nir_pop_if(b, NULL);
   return nir_if_phi(b, v, zero);
}

static bool
lower_v3d_instr(nir_builder *b, nir_instr *instr, void *data)
{
   const unsigned slots = *(const unsigned *)data; /* bit per binding slot */
   if (instr->type != nir_instr_type_intrinsic)
      return false;
   nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
   const bool st = in->intrinsic == nir_intrinsic_store_ssbo;
   if (in->intrinsic != nir_intrinsic_load_ubo && in->intrinsic != nir_intrinsic_load_ssbo && !st)
      return false;
   nir_src *idx = &in->src[st ? 1 : 0];
   if (!nir_src_is_const(*idx))
      return false;
   const int slot = (int)nir_src_as_uint(*idx);
   if (!(slots & 1u << slot))
      return false;
   b->cursor = nir_before_instr(instr);
   nir_def *off = in->src[st ? 2 : 1].ssa;
   if (st) {
      /* destination stores are naturally aligned (4 or 8 bytes), so never cross a page */
      nir_def *v = in->src[0].ssa;
      nir_def *ok, *addr = v3d_addr(b, slot, off, v->num_components * 4, &ok);
      nir_push_if(b, ok);
      nir_store_global(b, v, addr, .align_mul = v->num_components * 4, .write_mask = nir_component_mask(v->num_components));
      nir_pop_if(b, NULL);
      nir_instr_remove(instr);
      return true;
   }
   const unsigned n = in->def.num_components;
   nir_def *r;
   if (in->intrinsic == nir_intrinsic_load_ssbo) {
      r = v3d_load(b, slot, off, n, n * 4); /* the destination: naturally aligned */
   } else {
      /* texture loads are only 4-byte aligned and may straddle a page: one translated dword each */
      nir_def *c[4];
      for (unsigned i = 0; i < n; i++)
         c[i] = v3d_load(b, slot, nir_iadd_imm(b, off, 4 * i), 1, 4);
      r = nir_vec(b, c, n);
   }
   nir_def_replace(&in->def, r);
   return true;
}

/* MFWSP_KEY_COPY_IN / _OUT (mfws_polaris.h): one 16-byte chunk per thread between a V3D surface and its
 * VRAM copy in slot 4. */
static nir_shader *
build_copy(bool in)
{
   nir_builder bld = nir_builder_init_simple_shader(MESA_SHADER_COMPUTE, paco_nir_options(),
                                                    in ? "mfwsp_copy_in" : "mfwsp_copy_out");
   nir_builder *b = &bld;
   nir_def *o = hdr(b, 2, 0);    /* first byte of each row, first row */
   nir_def *n = hdr(b, 2, 8);    /* bytes per row, rows */
   nir_def *p = hdr(b, 2, 28);   /* VRAM pitch, V3D pitch */
   nir_def *wg = nir_load_workgroup_id(b);
   nir_def *c = nir_iadd(b, nir_imul_imm(b, nir_channel(b, wg, 0), MFWSP_LOCAL),
                         nir_channel(b, nir_load_local_invocation_id(b), 0));
   nir_def *x = nir_iadd(b, nir_channel(b, o, 0), nir_ishl_imm(b, c, 4));
   nir_def *y = nir_iadd(b, nir_channel(b, o, 1), nir_channel(b, wg, 1));
   nir_push_if(b, nir_iand(b, nir_ult(b, nir_ishl_imm(b, c, 4), nir_channel(b, n, 0)),
                           nir_ult(b, nir_channel(b, wg, 1), nir_channel(b, n, 1))));
   {
      nir_def *vram = nir_iadd(b, nir_imul(b, y, nir_channel(b, p, 0)), x);
      nir_def *ok, *addr = v3d_addr(b, MFWSP_SLOT_DST, nir_iadd(b, nir_imul(b, y, nir_channel(b, p, 1)), x), 16, &ok);
      nir_push_if(b, ok);
      if (in) {
         nir_def *v = nir_load_global(b, 4, 32, addr, .align_mul = 16);
         nir_store_ssbo(b, v, nir_imm_int(b, MFWSP_SLOT_DST), vram, .align_mul = 16, .write_mask = 0xf);
      } else {
         nir_def *v = nir_load_ssbo(b, 4, 32, nir_imm_int(b, MFWSP_SLOT_DST), vram, .align_mul = 16);
         nir_store_global(b, v, addr, .align_mul = 16, .write_mask = 0xf);
      }
      nir_pop_if(b, NULL);
   }
   nir_pop_if(b, NULL);
   return b->shader;
}

/* MFWSP_KEY_SCANOUT (mfws_polaris.h): RGBA16F VRAM copy -> BGRA8 scanout buffer, one pixel per thread. */
static nir_shader *
build_scanout(void)
{
   nir_builder bld = nir_builder_init_simple_shader(MESA_SHADER_COMPUTE, paco_nir_options(), "mfwsp_scanout");
   nir_builder *b = &bld;
   nir_def *o = hdr(b, 2, 0);    /* first pixel */
   nir_def *n = hdr(b, 2, 8);    /* pixels per row, rows */
   nir_def *p = hdr(b, 2, 28);   /* scanout pitch, source pitch */
   nir_def *wg = nir_load_workgroup_id(b);
   nir_def *i = nir_iadd(b, nir_imul_imm(b, nir_channel(b, wg, 0), MFWSP_LOCAL),
                         nir_channel(b, nir_load_local_invocation_id(b), 0));
   nir_push_if(b, nir_iand(b, nir_ult(b, i, nir_channel(b, n, 0)), nir_ult(b, nir_channel(b, wg, 1), nir_channel(b, n, 1))));
   {
      nir_def *x = nir_iadd(b, nir_channel(b, o, 0), i);
      nir_def *y = nir_iadd(b, nir_channel(b, o, 1), nir_channel(b, wg, 1));
      nir_def *w = nir_load_ssbo(b, 2, 32, nir_imm_int(b, MFWSP_SLOT_TEX0),
                                 nir_iadd(b, nir_imul(b, y, nir_channel(b, p, 1)), nir_ishl_imm(b, x, 3)),
                                 .align_mul = 8, .align_offset = 0);
      nir_def *lo = nir_unpack_half_2x16(b, nir_channel(b, w, 0));
      nir_def *hi = nir_unpack_half_2x16(b, nir_channel(b, w, 1));
      nir_def *r = to_u8(b, nir_channel(b, lo, 0)), *g = to_u8(b, nir_channel(b, lo, 1));
      nir_def *bl = to_u8(b, nir_channel(b, hi, 0));
      nir_def *px = nir_ior_imm(b, nir_ior(b, nir_ior(b, bl, nir_ishl_imm(b, g, 8)), nir_ishl_imm(b, r, 16)),
                                0xff000000u);
      nir_store_ssbo(b, px, nir_imm_int(b, MFWSP_SLOT_DST),
                     nir_iadd(b, nir_imul(b, y, nir_channel(b, p, 0)), nir_ishl_imm(b, x, 2)),
                     .write_mask = 0x1, .align_mul = 4, .align_offset = 0);
   }
   nir_pop_if(b, NULL);
   return b->shader;
}

/* MFWSP_KEY_V3D_PROBE: thread i copies 16 bytes at V3D virtual address va + 16 i to dst + 16 i, finding
 * the physical page through the V3D's own page table (a flat table of 4 KiB entries in Pi RAM) and reading
 * Pi RAM over PCIe through the AGP aperture. Unmapped pages (or frames past 16 GiB) read as 0xdead0000 | page
 * index. */
static nir_shader *
build_v3d_probe(void)
{
   nir_builder bld = nir_builder_init_simple_shader(MESA_SHADER_COMPUTE, paco_nir_options(), "mfwsp_v3d_probe");
   nir_builder *b = &bld;
   nir_def *prm = ubo_load(b, 4, MFWSP_SLOT_DRAW, nir_imm_int(b, 0));   /* pt lo, pt hi, ram lo, ram hi */
   nir_def *prm2 = ubo_load(b, 2, MFWSP_SLOT_DRAW, nir_imm_int(b, 16)); /* va, chunks */
   nir_def *pt = nir_pack_64_2x32_split(b, nir_channel(b, prm, 0), nir_channel(b, prm, 1));
   nir_def *ram = nir_pack_64_2x32_split(b, nir_channel(b, prm, 2), nir_channel(b, prm, 3));
   nir_def *i = nir_iadd(b, nir_imul_imm(b, nir_channel(b, nir_load_workgroup_id(b), 0), MFWSP_LOCAL),
                         nir_channel(b, nir_load_local_invocation_id(b), 0));
   nir_push_if(b, nir_ult(b, i, nir_channel(b, prm2, 1)));
   {
      nir_def *va = nir_iadd(b, nir_channel(b, prm2, 0), nir_ishl_imm(b, i, 4));
      nir_def *page = nir_ushr_imm(b, va, 12);
      nir_def *pte = nir_load_global(b, 1, 32, nir_iadd(b, pt, nir_u2u64(b, nir_ishl_imm(b, page, 2))), .align_mul = 4);
      nir_def *frame = nir_iand_imm(b, pte, 0x0fffffff);
      nir_def *phys = nir_ior(b, nir_ishl_imm(b, nir_u2u64(b, frame), 12), nir_u2u64(b, nir_iand_imm(b, va, 4095)));
      /* only frames inside the 16 GiB AGP aperture: anything else would go out on PCIe as a stray address */
      nir_def *ok = nir_iand(b, nir_ine_imm(b, frame, 0), nir_ult_imm(b, frame, (16ull << 30) >> 12));
      nir_def *bad = nir_ior_imm(b, page, 0xdead0000u);
      bad = nir_vec4(b, bad, bad, bad, bad); /* defined before the if: the phi's else value */
      nir_push_if(b, ok);
      nir_def *v = nir_load_global(b, 4, 32, nir_ior(b, ram, phys), .align_mul = 16);
      nir_pop_if(b, NULL);
      v = nir_if_phi(b, v, bad);
      nir_store_ssbo(b, v, nir_imm_int(b, MFWSP_SLOT_DST), nir_ishl_imm(b, i, 4), .align_mul = 16,
                     .write_mask = 0xf);
   }
   nir_pop_if(b, NULL);
   return b->shader;
}

bool
mfwsp_compile(uint64_t key, int dst_fmt, bool print_nir, bool disasm, struct paco_kernel *out, char *err,
              size_t errlen)
{
   memset(out, 0, sizeof(*out));
   if (key == MFWSP_KEY_V3D_PROBE) {
      if (!paco_nir_options()) {
         snprintf(err, errlen, "Mesa has no Polaris device description");
         return false;
      }
      static const unsigned local[3] = { MFWSP_LOCAL, 1, 1 };
      return paco_compile_nir(build_v3d_probe(), local, 1u << MFWSP_SLOT_DRAW | 1u << MFWSP_SLOT_DST, print_nir,
                              disasm, out, err, errlen);
   }
   if (key == MFWSP_KEY_COPY_IN || key == MFWSP_KEY_COPY_OUT) {
      if (!paco_nir_options()) {
         snprintf(err, errlen, "Mesa has no Polaris device description");
         return false;
      }
      static const unsigned local[3] = { MFWSP_LOCAL, 1, 1 };
      return paco_compile_nir(build_copy(key == MFWSP_KEY_COPY_IN), local, 1u << MFWSP_SLOT_DRAW | 1u << MFWSP_SLOT_DST,
                              print_nir, disasm, out, err, errlen);
   }
   if (key == MFWSP_KEY_SCANOUT) {
      if (!paco_nir_options()) {
         snprintf(err, errlen, "Mesa has no Polaris device description");
         return false;
      }
      static const unsigned local[3] = { MFWSP_LOCAL, 1, 1 };
      return paco_compile_nir(build_scanout(), local,
                              1u << MFWSP_SLOT_DRAW | 1u << MFWSP_SLOT_TEX0 | 1u << MFWSP_SLOT_DST, print_nir, disasm,
                              out, err, errlen);
   }
   unsigned slots = 0;
   if (dst_fmt & MFWSP_FMT_V3D)
      slots = 1u << MFWSP_SLOT_TEX0 | 1u << MFWSP_SLOT_TEX1 | 1u << MFWSP_SLOT_DST;
   if (dst_fmt & MFWSP_FMT_V3D_TEX0)
      slots |= 1u << MFWSP_SLOT_TEX0;
   if (dst_fmt & MFWSP_FMT_V3D_TEX1)
      slots |= 1u << MFWSP_SLOT_TEX1;
   if (dst_fmt & MFWSP_FMT_V3D_DST)
      slots |= 1u << MFWSP_SLOT_DST;
   const bool v3d = slots != 0;
   dst_fmt &= ~MFWSP_FMT_FLAGS;
   if (!supported(key, dst_fmt, err, errlen))
      return false;
   if (!paco_nir_options()) {
      snprintf(err, errlen, "Mesa has no Polaris device description");
      return false;
   }
   nir_shader *s = build_cs(key, dst_fmt);
   if (v3d) {
      nir_shader_instructions_pass(s, lower_v3d_instr, nir_metadata_none, &slots);
      s->info.name = ralloc_asprintf(s, "%s_v3d%x", s->info.name, slots);
   }
   nir_validate_shader(s, "mfws_polaris");
   static const unsigned local[3] = { MFWSP_LOCAL, 1, 1 };
   const uint32_t used = (1u << MFWSP_SLOT_DRAW | 1u << MFWSP_SLOT_PARAMS | 1u << MFWSP_SLOT_TEX0 |
                          1u << MFWSP_SLOT_TEX1 | 1u << MFWSP_SLOT_DST) & ~slots;
   return paco_compile_nir(s, local, used, print_nir, disasm, out, err, errlen);
}

/* struct mfwsp_header's users (tests) fill the parameter block by these offsets */
_Static_assert(offsetof(struct draw_params, tex[1]) == 32 && offsetof(struct draw_params, blend) == 64,
               "draw_params layout: tex[0] at 0, tex[1] at 32, blend at 64");
/* mfws hands WindowServer's draws to the kernels in this layout (mfws.h, struct mfws_rx_header) */
_Static_assert(sizeof(struct mfws_rx_header) == sizeof(struct mfwsp_header) &&
                  offsetof(struct mfws_rx_header, va) == offsetof(struct mfwsp_header, va) &&
                  offsetof(struct mfws_rx_header, size) == offsetof(struct mfwsp_header, size) &&
                  offsetof(struct mfws_rx_header, write_mask) == offsetof(struct mfwsp_header, write_mask),
               "struct mfws_rx_header matches struct mfwsp_header");

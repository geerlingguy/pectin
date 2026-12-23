/* command_decoder.c - offline decoding and validation of V3D 7.1 jobs.
 *
 * Uses Mesa's packet spec (v3d_packet.xml, embedded at build time) to walk
 * every control list the way the CLE would, and Mesa's CLIF dumper for a
 * human-readable dump. Packet structs are unpacked with plain uint32_t
 * addresses here (like src/broadcom/clif/v3dx_dump.c), so this file does not
 * include mfv3d_cl.h. */
#include "mfv3d.h"

#include <stdlib.h>
#include <string.h>

#include "broadcom/common/v3d_device_info.h"
#include "broadcom/clif/clif_dump.h"
#include "clif_output.h"
#include "broadcom/cle/v3d_decoder.h"
#include "broadcom/qpu/qpu_instr.h"
#include "drm-uapi/v3d_drm.h"

#define __gen_user_data void
#define __gen_address_type uint32_t
#define __gen_address_offset(reloc) (*(reloc))
#define __gen_emit_reloc(cl, reloc)
#define __gen_unpack_address(cl, s, e) (__gen_unpack_uint(cl, s, e) << (31 - (e - s)))
#define V3D_VERSION 71
#include "broadcom/common/v3d_macros.h"
#include "broadcom/cle/v3dx_pack.h"

static struct clif_dump *
make_clif(struct mf_device *dev, struct mf_bo *const *bos, uint32_t n, struct log_stream *stream, bool pretty, void **zero_out)
{
   struct clif_dump *clif = clif_dump_init(dev->devinfo, stream, pretty, false);
   uint32_t max_unmapped = 0;
   if (zero_out) {
      *zero_out = NULL;
      for (uint32_t i = 0; i < n; i++)
         if (!bos[i]->map && bos[i]->size > max_unmapped)
            max_unmapped = bos[i]->size;
      if (max_unmapped)
         *zero_out = calloc(1, max_unmapped);
   }
   for (uint32_t i = 0; i < n; i++)
      clif_dump_add_bo(clif, bos[i]->name[0] ? bos[i]->name : "bo", bos[i]->offset,
                       bos[i]->size, bos[i]->map ? bos[i]->map : (zero_out ? *zero_out : NULL));
   return clif;
}

void
mf_clif_dump(struct mf_device *dev, const struct mf_submit_cl *submit,
             struct mf_bo *const *bos, uint32_t bo_count, FILE *out, bool pretty)
{
   void *zero = NULL;
   struct clif_output stream = { .file = out };
   struct clif_dump *clif = make_clif(dev, bos, bo_count, &stream.log, pretty, &zero);
   struct drm_v3d_submit_cl s;
   memset(&s, 0, sizeof(s));
   s.bcl_start = submit->bcl_start;
   s.bcl_end = submit->bcl_end;
   s.rcl_start = submit->rcl_start;
   s.rcl_end = submit->rcl_end;
   s.qma = submit->qma;
   s.qms = submit->qms;
   s.qts = submit->qts;
   clif_dump(clif, &s);
   clif_dump_destroy(clif);
   free(zero);
}

/* ------------------------------------------------------------------------ */

struct vctx {
   struct mf_device *dev;
   struct mf_bo *const *bos;
   uint32_t bo_count;
   struct v3d_spec *spec;
   struct clif_dump *clif;
   struct mf_cl_stats *st;
   FILE *log;
   /* binning state the draws see: CFG_BITS' depth bounds test, DEPTH_BOUNDS_TEST_LIMITS seen */
   bool depth_bounds_on, depth_bounds_set;
};

#define ERR(v, ...)                                    \
   do {                                                \
      (v)->st->errors++;                               \
      if ((v)->log) {                                  \
         fprintf((v)->log, "  ERROR: " __VA_ARGS__);   \
         fprintf((v)->log, "\n");                      \
      }                                                \
   } while (0)

static struct mf_bo *
lookup(struct vctx *v, uint32_t addr, uint32_t len)
{
   for (uint32_t i = 0; i < v->bo_count; i++) {
      struct mf_bo *bo = v->bos[i];
      if (addr >= bo->offset && addr + len <= bo->offset + bo->size)
         return bo;
   }
   return NULL;
}

static const uint8_t *
vaddr(struct vctx *v, uint32_t addr, uint32_t len)
{
   struct mf_bo *bo = lookup(v, addr, len);
   return (bo && bo->map) ? (const uint8_t *)bo->map + (addr - bo->offset) : NULL;
}

/* Every address field of every packet must point into a BO of the job. */
static void
check_addresses(struct vctx *v, struct v3d_group *grp, const uint8_t *p, uint32_t at)
{
   struct v3d_field_iterator it;
   v3d_field_iterator_init(&it, grp, p);
   while (v3d_field_iterator_next(v->clif, &it)) {
      if (strstr(it.value, "BO unknown"))
         ERR(v, "%s @0x%08x: field '%s' = %s", v3d_group_get_name(grp), at, it.name, it.value);
   }
}

/* Walk a shader's QPU code (up to the zero padding the driver leaves after
 * each program) next to its uniform stream. Every instruction must decode
 * and the program must contain a thread switch. Each uniform read
 * (ldunif, ldunifrf, wrtmuc, uniform branch) consumes the next stream word;
 * the wrtmuc words are TMU config P0, P1 (and P2), counted from the last
 * TMU lookup trigger (a write to TMUS/TMUSCM/TMUSF/TMUSLOD/TMUA/TMUAU); the
 * compiler may schedule them apart. Their upper bits are the 32-byte-aligned
 * texture / sampler state
 * addresses. Those states, and the texture memory itself, must lie in job
 * BOs. */
static void
check_shader(struct vctx *v, uint32_t addr, uint32_t unif, const char *what)
{
   if (addr & 7)
      ERR(v, "%s code address 0x%08x not 8-byte aligned", what, addr);
   uint32_t thrsw = 0, n = 0, nunif = 0;
   unsigned tmu_param = 0;   /* index of the next wrtmuc within this lookup */
   for (uint32_t i = 0; i < 16384; i++) {
      const uint8_t *p = vaddr(v, addr + i * 8, 8);
      if (!p)
         break;
      uint64_t inst;
      memcpy(&inst, p, 8);
      if (inst == 0)
         break;
      struct v3d_qpu_instr instr;
      if (!v3d_qpu_instr_unpack(v->dev->devinfo, inst, &instr)) {
         ERR(v, "%s instruction %u (0x%016llx) does not decode", what, i,
             (unsigned long long)inst);
         return;
      }
      n++;
      bool reads_unif = false, is_wrtmuc = false, triggers = false;
      if (instr.type == V3D_QPU_INSTR_TYPE_ALU) {
         thrsw += instr.sig.thrsw;
         reads_unif = instr.sig.ldunif || instr.sig.ldunifrf;
         is_wrtmuc = instr.sig.wrtmuc;
         const struct { bool magic; uint8_t waddr; } wr[2] = {
            { instr.alu.add.magic_write, instr.alu.add.waddr },
            { instr.alu.mul.magic_write, instr.alu.mul.waddr },
         };
         for (int k = 0; k < 2; k++)
            if (wr[k].magic && (wr[k].waddr == V3D_QPU_WADDR_TMUS || wr[k].waddr == V3D_QPU_WADDR_TMUSCM ||
                                wr[k].waddr == V3D_QPU_WADDR_TMUSF || wr[k].waddr == V3D_QPU_WADDR_TMUSLOD ||
                                wr[k].waddr == V3D_QPU_WADDR_TMUA || wr[k].waddr == V3D_QPU_WADDR_TMUAU))
               triggers = true;
      } else {
         reads_unif = instr.branch.ub;
      }
      if (reads_unif || is_wrtmuc) {
         const uint8_t *u = vaddr(v, unif + nunif * 4, 4);
         if (!u) {
            ERR(v, "%s: uniform %u (instruction %u) outside the job BOs", what, nunif, i);
            return;
         }
         uint32_t w;
         memcpy(&w, u, 4);
         if (is_wrtmuc) {
            const bool is_p1 = tmu_param == 1;
            const bool is_p2 = tmu_param >= 2;
            tmu_param++;
            const uint32_t state = w & ~31u;
            const uint8_t *sp = is_p2 ? (const uint8_t *)"" : vaddr(v, state, 24);
            if (!sp) {
               ERR(v, "%s: TMU config %s 0x%08x points outside the job BOs", what,
                   is_p1 ? "P1 (sampler)" : "P0 (texture)", w);
            } else if (is_p1) {
               struct V3D71_SAMPLER_STATE s;
               V3D71_SAMPLER_STATE_unpack(sp, &s);
               v->st->samplers++;
               v->st->sampler_min_lod = s.min_level_of_detail;
               v->st->sampler_max_lod = s.max_level_of_detail;
               v->st->sampler_aniso = s.anisotropy_enable;
               v->st->sampler_max_aniso = s.maximum_anisotropy;
            } else if (!is_p1 && !is_p2) {
               struct V3D71_TEXTURE_SHADER_STATE t;
               V3D71_TEXTURE_SHADER_STATE_unpack(sp, &t);
               uint32_t bpp = 4;
               if (t.texture_type == TEXTURE_DATA_FORMAT_R8 || t.texture_type == TEXTURE_DATA_FORMAT_R8UI)
                  bpp = 1;
               else if (t.texture_type == TEXTURE_DATA_FORMAT_RG8 || t.texture_type == TEXTURE_DATA_FORMAT_DEPTH_COMP16)
                  bpp = 2;
               else if (t.texture_type == TEXTURE_DATA_FORMAT_RGBA16F)
                  bpp = 8;
               uint32_t bw = 1, bh = 1;
               if (t.texture_type >= TEXTURE_DATA_FORMAT_ASTC_4X4 && t.texture_type <= TEXTURE_DATA_FORMAT_ASTC_12X12) {
                  mf_format_block(MF_FORMAT_ASTC_4X4 + (t.texture_type - TEXTURE_DATA_FORMAT_ASTC_4X4), &bw, &bh);
                  bpp = 16;
               }
               const uint32_t bytes = ((t.image_width + bw - 1) / bw) * ((t.image_height + bh - 1) / bh) * bpp;
               /* The low six address bits encode flip, transfer function and reverse. */
               const uint32_t base = t.texture_base_pointer & ~63u;
               if (!lookup(v, base, bytes ? bytes : 1))
                  ERR(v, "%s: texture %ux%u at 0x%08x is not inside a job BO", what,
                      t.image_width, t.image_height, base);
            }
         }
         nunif++;
      }
      if (triggers)
         tmu_param = 0;
   }
   if (n == 0)
      ERR(v, "%s at 0x%08x is empty or outside the job BOs", what, addr);
   else if (thrsw == 0)
      ERR(v, "%s at 0x%08x (%u instructions) has no thread end", what, addr, n);
}

static void
check_shader_record(struct vctx *v, uint32_t rec, uint32_t num_attrs, bool after_gs)
{
   v->st->shader_records++;
   /* after the geometry shader's records it simply follows them (v3dvx_cmd_buffer.c) */
   if ((rec & 31) && !after_gs)
      ERR(v, "shader record 0x%08x not 32-byte aligned", rec);
   const uint32_t len = V3D71_GL_SHADER_STATE_RECORD_length +
                        num_attrs * V3D71_GL_SHADER_STATE_ATTRIBUTE_RECORD_length;
   const uint8_t *p = vaddr(v, rec, len);
   if (!p) {
      ERR(v, "shader record 0x%08x (+%u bytes) not inside a job BO", rec, len);
      return;
   }
   struct V3D71_GL_SHADER_STATE_RECORD r;
   V3D71_GL_SHADER_STATE_RECORD_unpack(p, &r);
   check_shader(v, r.coordinate_shader_code_address, r.coordinate_shader_uniforms_address,
                "coordinate shader");
   check_shader(v, r.vertex_shader_code_address, r.vertex_shader_uniforms_address, "vertex shader");
   check_shader(v, r.fragment_shader_code_address, r.fragment_shader_uniforms_address,
                "fragment shader");
   if (!lookup(v, r.coordinate_shader_uniforms_address, 4) ||
       !lookup(v, r.vertex_shader_uniforms_address, 4) ||
       !lookup(v, r.fragment_shader_uniforms_address, 4))
      ERR(v, "shader record 0x%08x: uniform stream outside the job BOs", rec);
   for (uint32_t i = 0; i < num_attrs; i++) {
      struct V3D71_GL_SHADER_STATE_ATTRIBUTE_RECORD a;
      V3D71_GL_SHADER_STATE_ATTRIBUTE_RECORD_unpack(
         p + V3D71_GL_SHADER_STATE_RECORD_length + i * V3D71_GL_SHADER_STATE_ATTRIBUTE_RECORD_length, &a);
      if (!lookup(v, a.address, 4))
         ERR(v, "attribute %u address 0x%08x outside the job BOs", i, a.address);
   }
}

/* GL Shader State including GS: the geometry shader record, the tessellation / geometry common
 * parameters and the bin and render shader parameters, then the usual record */
static void
check_gs_shader_record(struct vctx *v, uint32_t rec, uint32_t num_attrs)
{
   const uint32_t gs_len = V3D71_GEOMETRY_SHADER_STATE_RECORD_length + V3D71_TESSELLATION_GEOMETRY_COMMON_PARAMS_length +
                           2 * V3D71_TESSELLATION_GEOMETRY_SHADER_PARAMS_length;
   if (rec & 31)
      ERR(v, "GS shader record 0x%08x not 32-byte aligned", rec);
   const uint8_t *p = vaddr(v, rec, gs_len);
   if (!p) {
      ERR(v, "GS shader record 0x%08x (+%u bytes) not inside a job BO", rec, gs_len);
      return;
   }
   struct V3D71_GEOMETRY_SHADER_STATE_RECORD g;
   V3D71_GEOMETRY_SHADER_STATE_RECORD_unpack(p, &g);
   check_shader(v, g.geometry_bin_mode_shader_code_address, g.geometry_bin_mode_shader_uniforms_address,
                "geometry shader (bin)");
   check_shader(v, g.geometry_render_mode_shader_code_address, g.geometry_render_mode_shader_uniforms_address,
                "geometry shader (render)");
   if (!lookup(v, g.geometry_bin_mode_shader_uniforms_address, 4) ||
       !lookup(v, g.geometry_render_mode_shader_uniforms_address, 4))
      ERR(v, "GS shader record 0x%08x: uniform stream outside the job BOs", rec);
   struct V3D71_TESSELLATION_GEOMETRY_COMMON_PARAMS c;
   V3D71_TESSELLATION_GEOMETRY_COMMON_PARAMS_unpack(p + V3D71_GEOMETRY_SHADER_STATE_RECORD_length, &c);
   if (c.geometry_shader_output_format > 2 || c.geometry_shader_instances == 0)
      ERR(v, "GS shader record 0x%08x: output format %u, %u instances", rec, c.geometry_shader_output_format,
          c.geometry_shader_instances);
   for (int k = 0; k < 2; k++) {
      struct V3D71_TESSELLATION_GEOMETRY_SHADER_PARAMS t;
      V3D71_TESSELLATION_GEOMETRY_SHADER_PARAMS_unpack(p + V3D71_GEOMETRY_SHADER_STATE_RECORD_length +
                                                       V3D71_TESSELLATION_GEOMETRY_COMMON_PARAMS_length +
                                                       k * V3D71_TESSELLATION_GEOMETRY_SHADER_PARAMS_length, &t);
      if (t.gs_output_segment_size_in_sectors == 0)
         ERR(v, "GS shader record 0x%08x: %s GS output segment of 0 sectors", rec, k ? "render" : "bin");
   }
   v->st->gs_records++;
   check_shader_record(v, rec + gs_len, num_attrs, true);
}

#define RCFG_COMMON (0x100 | 0)
#define RCFG_ZS     (0x100 | 1)
#define RCFG_RT1    (0x100 | 2)

struct walk {
   uint16_t ops[1024]; /* opcode, or 0x100|sub_id for the opcode-121 cfg packets */
   const char *names[1024];
   uint32_t offsets[1024];
   uint32_t n;
   uint32_t end_addr;    /* address after the last packet walked */
};

static const char *
last_name(const struct walk *w)
{
   return w->n ? w->names[w->n - 1] : "";
}

static int
find_first(const struct walk *w, uint16_t op)
{
   for (uint32_t i = 0; i < w->n; i++)
      if (w->ops[i] == op)
         return (int)i;
   return -1;
}

static uint32_t
count(const struct walk *w, uint16_t op)
{
   uint32_t c = 0;
   for (uint32_t i = 0; i < w->n; i++)
      c += w->ops[i] == op;
   return c;
}

static bool
last_is(const struct walk *w, uint16_t op)
{
   return w->n && w->ops[w->n - 1] == op;
}

#define MAX_GTL 256
static bool
walk_cl(struct vctx *v, const char *what, uint32_t start, uint32_t end, int terminator,
        struct walk *w, uint32_t *gtl_start, uint32_t *gtl_end, uint32_t *ngtl)
{
   memset(w, 0, sizeof(*w));
   uint32_t addr = start, back = 0;   /* back: where a called list returns to */
   for (;;) {
      if (end && addr == end)
         break;
      const uint8_t *p = vaddr(v, addr, 1);
      if (!p) {
         ERR(v, "%s: address 0x%08x outside the job BOs", what, addr);
         return false;
      }
      struct v3d_group *grp = v3d_spec_find_instruction(v->spec, p);
      if (!grp) {
         ERR(v, "%s @0x%08x: unknown opcode %u", what, addr, p[0]);
         return false;
      }
      const int len = v3d_group_get_length(grp);
      if (!vaddr(v, addr, len)) {
         ERR(v, "%s @0x%08x: packet runs off its BO", what, addr);
         return false;
      }
      const char *name = v3d_group_get_name(grp);
      const uint8_t op = p[0];
      check_addresses(v, grp, p, addr);
      if (w->n < 1024) {
         w->ops[w->n] = op == V3D71_TILE_RENDERING_MODE_CFG_COMMON_opcode ? (0x100 | (p[1] & 7)) : op;
         w->names[w->n] = name;
         w->offsets[w->n] = addr - start;
         w->n++;
      }

      if (op == V3D71_GL_SHADER_STATE_opcode) {
         struct V3D71_GL_SHADER_STATE s;
         V3D71_GL_SHADER_STATE_unpack(p, &s);
         check_shader_record(v, s.address, s.number_of_attribute_arrays, false);
      } else if (op == V3D71_GL_SHADER_STATE_INCLUDING_GS_opcode) {
         struct V3D71_GL_SHADER_STATE_INCLUDING_GS s;
         V3D71_GL_SHADER_STATE_INCLUDING_GS_unpack(p, &s);
         check_gs_shader_record(v, s.address, s.number_of_attribute_arrays);
      } else if (op == V3D71_START_ADDRESS_OF_GENERIC_TILE_LIST_opcode && gtl_start) {
         /* one per layer of a layered pass */
         struct V3D71_START_ADDRESS_OF_GENERIC_TILE_LIST g;
         V3D71_START_ADDRESS_OF_GENERIC_TILE_LIST_unpack(p, &g);
         if (*ngtl < MAX_GTL) {
            gtl_start[*ngtl] = g.start;
            gtl_end[*ngtl] = g.end;
            ++*ngtl;
         } else {
            ERR(v, "%s: more than %u generic tile lists", what, MAX_GTL);
         }
      } else if (op == V3D71_CFG_BITS_opcode) {
         struct V3D71_CFG_BITS c;
         V3D71_CFG_BITS_unpack(p, &c);
         v->depth_bounds_on = c.depth_bounds_test_enable;
      } else if (op == V3D71_DEPTH_BOUNDS_TEST_LIMITS_opcode) {
         struct V3D71_DEPTH_BOUNDS_TEST_LIMITS b;
         V3D71_DEPTH_BOUNDS_TEST_LIMITS_unpack(p, &b);
         v->depth_bounds_set = true;
         v->st->depth_bounds_min = b.lower_test_limit;
         v->st->depth_bounds_max = b.upper_test_limit;
         if (!(b.lower_test_limit <= b.upper_test_limit))
            ERR(v, "%s @0x%08x: depth bounds [%g, %g] are empty", what, addr, b.lower_test_limit, b.upper_test_limit);
      } else if (op == V3D71_VERTEX_ARRAY_PRIMS_opcode || op == V3D71_INDEXED_PRIM_LIST_opcode ||
                 op == V3D71_VERTEX_ARRAY_INSTANCED_PRIMS_opcode ||
                 op == V3D71_INDEXED_INSTANCED_PRIM_LIST_opcode) {
         if (back && v->st->draws < 64)
            v->st->called |= 1ull << v->st->draws;
         v->st->draws++;
         if (v->depth_bounds_on) {
            v->st->depth_bounds_draws++;
            if (!v->depth_bounds_set)
               ERR(v, "%s @0x%08x: a draw with the depth bounds test on and no DEPTH_BOUNDS_TEST_LIMITS", what, addr);
         }
      }
      if (op == V3D71_BRANCH_TO_SUB_LIST_opcode) {
         struct V3D71_BRANCH_TO_SUB_LIST b;
         V3D71_BRANCH_TO_SUB_LIST_unpack(p, &b);
         if (back) {
            ERR(v, "%s @0x%08x: a called list calls another one", what, addr);
            return false;
         }
         back = addr + (uint32_t)len;
         addr = b.address;
         continue;
      }
      if (back && op == V3D71_RETURN_FROM_SUB_LIST_opcode) {
         addr = back;
         back = 0;
         continue;
      }
      addr += len;
      if (terminator >= 0 && op == terminator)
         break;
      if (w->n > 100000)
         break;
   }
   w->end_addr = addr;
   return true;
}

uint32_t
mf_validate_submit(struct mf_device *dev, const struct mf_submit_cl *submit,
                   struct mf_bo *const *bos, uint32_t bo_count, struct mf_cl_stats *stats,
                   FILE *log)
{
   FILE *devnull = fopen("/dev/null", "w");
   struct mf_cl_stats local;
   struct vctx v = {
      .dev = dev, .bos = bos, .bo_count = bo_count, .st = stats ? stats : &local, .log = log,
   };
   memset(v.st, 0, sizeof(*v.st));
   v.spec = v3d_spec_load(dev->devinfo);
   if (!devnull) return 1;
   struct clif_output stream = { .file = devnull };
   v.clif = make_clif(dev, bos, bo_count, &stream.log, false, NULL);

   if (!lookup(&v, submit->qma, submit->qms) || !lookup(&v, submit->qts, 4))
      ERR(&v, "tile alloc / tile state memory not inside the job BOs");

   /* ---- BCL ---- */
   struct walk bcl;
   uint32_t bin_w = 0, bin_h = 0, bin_lw = 0, bin_lh = 0, bin_layers = 1;
   if (submit->bcl_start != submit->bcl_end) {
      if (walk_cl(&v, "BCL", submit->bcl_start, submit->bcl_end, -1, &bcl, NULL, NULL, NULL)) {
         v.st->bcl_packets = bcl.n;
         int i_cfg = find_first(&bcl, V3D71_TILE_BINNING_MODE_CFG_opcode);
         int i_stb = find_first(&bcl, V3D71_START_TILE_BINNING_opcode);
         int i_gss = find_first(&bcl, V3D71_GL_SHADER_STATE_opcode);
         const int i_ggs = find_first(&bcl, V3D71_GL_SHADER_STATE_INCLUDING_GS_opcode);
         if (i_ggs >= 0 && (i_gss < 0 || i_ggs < i_gss))
            i_gss = i_ggs;
         const int i_nl = find_first(&bcl, V3D71_NUMBER_OF_LAYERS_opcode);
         if (i_nl >= 0) {
            struct V3D71_NUMBER_OF_LAYERS nl;
            V3D71_NUMBER_OF_LAYERS_unpack(vaddr(&v, submit->bcl_start + bcl.offsets[i_nl], 1), &nl);
            bin_layers = nl.number_of_layers;
         }
         if (i_cfg < 0)
            ERR(&v, "BCL has no Tile Binning Mode Cfg");
         if (i_stb < 0 || i_stb < i_cfg)
            ERR(&v, "BCL: Start Tile Binning missing or before the binning config");
         if (i_gss >= 0 && i_gss < i_stb)
            ERR(&v, "BCL: draw state before Start Tile Binning");
         if (!last_is(&bcl, V3D71_FLUSH_opcode))
            ERR(&v, "BCL does not end with Flush (ends with '%s')", last_name(&bcl));
         if (i_cfg >= 0) {
            struct V3D71_TILE_BINNING_MODE_CFG c;
            V3D71_TILE_BINNING_MODE_CFG_unpack(vaddr(&v, submit->bcl_start + bcl.offsets[i_cfg], 1), &c);
            bin_w = c.width_in_pixels;
            bin_h = c.height_in_pixels;
            bin_lw = c.log2_tile_width;
            bin_lh = c.log2_tile_height;
         }
         int first_prim = -1;
         const uint16_t prim_ops[4] = {
            V3D71_VERTEX_ARRAY_PRIMS_opcode,
            V3D71_INDEXED_PRIM_LIST_opcode,
            V3D71_VERTEX_ARRAY_INSTANCED_PRIMS_opcode,
            V3D71_INDEXED_INSTANCED_PRIM_LIST_opcode,
         };
         for (int k = 0; k < 4; k++) {
            int p_idx = find_first(&bcl, prim_ops[k]);
            if (p_idx >= 0 && (first_prim < 0 || p_idx < first_prim))
               first_prim = p_idx;
         }
         if (first_prim >= 0 && (i_gss < 0 || i_gss > first_prim))
            ERR(&v, "BCL: primitive before any GL Shader State");
      }
   }

   /* ---- RCL ---- */
   struct walk rcl;
   uint32_t gtl_start[MAX_GTL], gtl_end[MAX_GTL], ngtl = 0;
   if (walk_cl(&v, "RCL", submit->rcl_start, submit->rcl_end, -1, &rcl, gtl_start, gtl_end, &ngtl)) {
      v.st->rcl_packets = rcl.n;
      if (rcl.n == 0 || rcl.ops[0] != RCFG_COMMON)
         ERR(&v, "RCL must start with Tile Rendering Mode Cfg (Common), starts with '%s'",
             rcl.n ? rcl.names[0] : "");
      if (!last_is(&rcl, V3D71_END_OF_RENDERING_opcode))
         ERR(&v, "RCL does not end with End of rendering (ends with '%s')", last_name(&rcl));
      int i_zs = find_first(&rcl, RCFG_ZS);
      int i_init = find_first(&rcl, V3D71_TILE_LIST_INITIAL_BLOCK_SIZE_opcode);
      int i_rt = find_first(&rcl, RCFG_RT1);
      int i_st = find_first(&rcl, V3D71_SUPERTILE_COORDINATES_opcode);
      if (i_rt < 0 || i_zs < 0 || i_rt > i_zs)
         ERR(&v, "RCL: render target config must precede ZS clear values");
      if (i_init < 0 || i_init < i_zs)
         ERR(&v, "RCL: Tile List Initial Block Size missing or before ZS clear values");
      if (i_st < 0)
         ERR(&v, "RCL: no Supertile Coordinates (nothing rendered)");
      v.st->supertiles = count(&rcl, V3D71_SUPERTILE_COORDINATES_opcode);

      int i_cfg = find_first(&rcl, V3D71_MULTICORE_RENDERING_SUPERTILE_CFG_opcode);
      if (i_cfg >= 0) {
         struct V3D71_MULTICORE_RENDERING_SUPERTILE_CFG c;
         V3D71_MULTICORE_RENDERING_SUPERTILE_CFG_unpack(
            vaddr(&v, submit->rcl_start + rcl.offsets[i_cfg], 1), &c);
         /* a layered pass renders the supertiles of every layer */
         if (v.st->supertiles == 0 ||
             v.st->supertiles > c.total_frame_width_in_supertiles * c.total_frame_height_in_supertiles * bin_layers)
            ERR(&v, "RCL: %u supertile coordinates for a %ux%u supertile frame of %u layer(s)", v.st->supertiles,
                c.total_frame_width_in_supertiles, c.total_frame_height_in_supertiles, bin_layers);
         if (submit->bcl_start != submit->bcl_end && bin_layers > 1 &&
             (ngtl != bin_layers ||
              count(&rcl, V3D71_MULTICORE_RENDERING_TILE_LIST_SET_BASE_opcode) != bin_layers))
            ERR(&v, "RCL: %u layers binned, %u generic tile lists and %u tile list bases", bin_layers, ngtl,
                count(&rcl, V3D71_MULTICORE_RENDERING_TILE_LIST_SET_BASE_opcode));
         if (c.total_frame_width_in_supertiles * c.total_frame_height_in_supertiles > 256)
            ERR(&v, "RCL: more than 256 supertiles");
      } else {
         ERR(&v, "RCL: no Multicore Rendering Supertile Cfg");
      }

      struct V3D71_TILE_RENDERING_MODE_CFG_COMMON cc;
      V3D71_TILE_RENDERING_MODE_CFG_COMMON_unpack(vaddr(&v, submit->rcl_start, 1), &cc);
      if (bin_w && (cc.image_width_pixels != bin_w || cc.image_height_pixels != bin_h ||
                    cc.log2_tile_width != bin_lw || cc.log2_tile_height != bin_lh))
         ERR(&v, "binning (%ux%u, tile log2 %u/%u) and rendering (%ux%u, %u/%u) configs disagree",
             bin_w, bin_h, bin_lw, bin_lh, cc.image_width_pixels, cc.image_height_pixels,
             cc.log2_tile_width, cc.log2_tile_height);
   }

   /* ---- generic tile list(s) ---- */
   if (!ngtl)
      ERR(&v, "RCL has no Start Address of Generic Tile List");
   v.st->gtl_packets = 0;
   for (uint32_t li = 0; li < ngtl; li++) {
      struct walk g;
      if (walk_cl(&v, "generic tile list", gtl_start[li], 0, V3D71_RETURN_FROM_SUB_LIST_opcode, &g, NULL, NULL,
                  NULL)) {
         v.st->gtl_packets += g.n;
         if (g.end_addr != gtl_end[li])
            ERR(&v, "generic tile list: Return at 0x%08x but list end is 0x%08x", g.end_addr, gtl_end[li]);
         int i_eol = find_first(&g, V3D71_END_OF_LOADS_opcode);
         int i_br = find_first(&g, V3D71_BRANCH_TO_IMPLICIT_TILE_LIST_opcode);
         int i_store = find_first(&g, V3D71_STORE_TILE_BUFFER_GENERAL_opcode);
         int i_eot = find_first(&g, V3D71_END_OF_TILE_MARKER_opcode);
         for (uint32_t k = 0; k < g.n; k++) {
            const uint8_t *packet = vaddr(&v, gtl_start[li] + g.offsets[k], 1);
            if (g.ops[k] == V3D71_LOAD_TILE_BUFFER_GENERAL_opcode && v.st->loads < 8) {
               struct V3D71_LOAD_TILE_BUFFER_GENERAL load;
               V3D71_LOAD_TILE_BUFFER_GENERAL_unpack(packet, &load);
               v.st->load_addr[v.st->loads++] = load.address;
            } else if (g.ops[k] == V3D71_STORE_TILE_BUFFER_GENERAL_opcode && v.st->stores < 8) {
               struct V3D71_STORE_TILE_BUFFER_GENERAL store;
               V3D71_STORE_TILE_BUFFER_GENERAL_unpack(packet, &store);
               if (store.buffer_to_store != NONE)
                  v.st->store_addr[v.st->stores++] = store.address;
            }
         }
         if (g.n == 0 || g.ops[0] != V3D71_TILE_COORDINATES_IMPLICIT_opcode)
            ERR(&v, "generic tile list must start with Tile Coordinates Implicit");
         if (i_eol < 0)
            ERR(&v, "generic tile list has no End of Loads");
         if (i_br >= 0 && i_br < i_eol)
            ERR(&v, "generic tile list branches to the bin list before End of Loads");
         if (submit->bcl_start != submit->bcl_end && i_br < 0)
            ERR(&v, "job has a binning list but the tile list never branches to it");
         if (submit->bcl_start == submit->bcl_end && i_br >= 0)
            ERR(&v, "tile list branches to a bin list but the job has no binning list");
         if (i_store < 0 || i_store < i_eol)
            ERR(&v, "generic tile list: no store after End of Loads");
         if (i_eot < 0 || i_eot < i_store)
            ERR(&v, "generic tile list: End of Tile Marker missing or before the store");
      }
   }

   clif_dump_destroy(v.clif);
   fclose(devnull);
   return v.st->errors;
}

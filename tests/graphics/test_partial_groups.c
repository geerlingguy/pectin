/* A dispatchThreads: grid that its threadgroups do not divide, without a GPU. mfcs translates and lowers the
 * kernels of air-unit/partial_groups.ll, and every job it submits is run through the NIR that goes to the V3D
 * compiler, a whole threadgroup in step. A V3D hardware thread is 16 threads of the group, and a barrier waits
 * for all hardware threads: one that does not come (its 16 threads are past the grid and skip the kernel) stops
 * the GPU, so here it is a failure. Each thread of the grid has to run once and to be told its place. */
#include "nir.h"
#include "nir_constant_expressions.h"
#include "mfv3d.h"
#include "mfv3d_offline.h"

static bool keep_and_compile(struct mf_device *dev, nir_shader *s, uint32_t tex32,
                             struct mf_compute_pipeline *out, FILE *log);
static bool run_job(struct mf_device *dev, const struct mf_compute_dispatch *job);
#define mf_compute_compile keep_and_compile
#define mf_compute_run run_job
#include "mfcs.c"
#undef mf_compute_compile
#undef mf_compute_run

enum { WIDTH = 128, HEIGHT = 64, DEPTH = 8, WORDS = 16, ROUNDS = 3, LANES = 16, UNWRITTEN = 0xeeeeeeee };

typedef nir_const_value value[NIR_MAX_VEC_COMPONENTS];
struct lanes {
   bool on[V3D_MAX_WG];
};
struct group {
   const nir_shader *s;
   uint32_t at[3], of[3], threads;
   value *defs[V3D_MAX_WG];
   const nir_block *from[V3D_MAX_WG];
   int jump[V3D_MAX_WG];
   uint32_t shared[64];
};

static struct mf_offline gpu;
static struct { const struct mf_compute_pipeline *cp; nir_shader *s; } shaders[64];
static unsigned nshaders, stuck, limits; /* limits: reads of the grid's size, which only its guard needs */
static struct mf_bo *out, *rounds;
static uint8_t *writes; /* per vec4 of out */
static int failed;
static char what[200];

static void
fail(const char *why)
{
   fprintf(stderr, "FAIL %s: %s\n", what, why);
   failed = 1;
}

static bool
count_limits(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
   (void)b, (void)data;
   limits += in->intrinsic == nir_intrinsic_load_ubo && nir_src_as_uint(in->src[0]) == MFCS_PARAM_UBO &&
             nir_src_is_const(in->src[1]) && nir_src_as_uint(in->src[1]) == PARAM_GRID;
   return false;
}

static bool
keep_and_compile(struct mf_device *dev, nir_shader *s, uint32_t tex32,
                             struct mf_compute_pipeline *cp, FILE *log)
{
   nir_shader *k = nir_shader_clone(NULL, s);
   NIR_PASS(_, k, nir_lower_vars_to_ssa);
   NIR_PASS(_, k, nir_opt_constant_folding);
   nir_index_ssa_defs(nir_shader_get_entrypoint(k));
   nir_shader_intrinsics_pass(k, count_limits, nir_metadata_all, NULL);
   assert(nshaders < ARRAY_SIZE(shaders));
   shaders[nshaders].cp = cp;
   shaders[nshaders++].s = k;
   return mf_compute_compile(dev, s, tex32, cp, log);
}

static void
run_intrinsic(struct group *g, const nir_intrinsic_instr *in, unsigned lane)
{
   const uint16_t *size = g->s->info.workgroup_size;
   const uint32_t id[3] = { lane % size[0], lane / size[0] % size[1], lane / size[0] / size[1] };
   value *defs = g->defs[lane];
   nir_const_value *v = nir_intrinsic_infos[in->intrinsic].has_dest ? defs[in->def.index] : NULL;
#define WORD(i) defs[in->src[i].ssa->index][0].u32
   switch (in->intrinsic) {
   case nir_intrinsic_load_workgroup_id: for (unsigned i = 0; i < 3; ++i) v[i].u32 = g->at[i]; break;
   case nir_intrinsic_load_num_workgroups: for (unsigned i = 0; i < 3; ++i) v[i].u32 = g->of[i]; break;
   case nir_intrinsic_load_local_invocation_id: for (unsigned i = 0; i < 3; ++i) v[i].u32 = id[i]; break;
   case nir_intrinsic_load_local_invocation_index: v[0].u32 = lane; break;
   case nir_intrinsic_load_global_invocation_id:
      for (unsigned i = 0; i < 3; ++i) v[i].u32 = g->at[i] * size[i] + id[i];
      break;
   case nir_intrinsic_load_ubo: {
      const uint8_t *from = WORD(0) == MFCS_PARAM_UBO ? g_scratch->map : rounds->map;
      for (unsigned i = 0; i < in->def.num_components; ++i) memcpy(&v[i].u32, from + WORD(1) + 4 * i, 4);
      break;
   }
   case nir_intrinsic_store_ssbo: {
      const uint32_t to = WORD(2);
      if (WORD(1) || to % 16 || to >= out->size) { fail("a thread past the grid stores"); break; }
      for (unsigned i = 0; i < in->src[0].ssa->num_components; ++i)
         memcpy((uint8_t *)out->map + to + 4 * i, &defs[in->src[0].ssa->index][i].u32, 4);
      ++writes[to / 16];
      break;
   }
   case nir_intrinsic_nop: break;
   case nir_intrinsic_load_shared: v[0].u32 = g->shared[(WORD(0) + nir_intrinsic_base(in)) / 4]; break;
   case nir_intrinsic_store_shared: g->shared[(WORD(1) + nir_intrinsic_base(in)) / 4] = WORD(0); break;
   case nir_intrinsic_shared_atomic: {
      uint32_t *at = &g->shared[(WORD(0) + nir_intrinsic_base(in)) / 4];
      assert(nir_intrinsic_atomic_op(in) == nir_atomic_op_iadd);
      v[0].u32 = *at;
      *at += WORD(1);
      break;
   }
   default:
      fprintf(stderr, "cannot run %s\n", nir_intrinsic_infos[in->intrinsic].name);
      exit(1);
   }
#undef WORD
}

static void
run_alu(value *defs, const nir_alu_instr *alu)
{
   nir_const_value from[NIR_ALU_MAX_INPUTS][NIR_MAX_VEC_COMPONENTS], *src[NIR_ALU_MAX_INPUTS];
   unsigned bits = nir_op_infos[alu->op].output_size || nir_alu_type_get_type_size(nir_op_infos[alu->op].output_type)
                      ? 0 : alu->def.bit_size;
   for (unsigned i = 0; i < nir_op_infos[alu->op].num_inputs; ++i) {
      if (!bits && !nir_alu_type_get_type_size(nir_op_infos[alu->op].input_types[i]))
         bits = alu->src[i].src.ssa->bit_size;
      for (unsigned c = 0; c < nir_ssa_alu_instr_src_components(alu, i); ++c)
         from[i][c] = defs[alu->src[i].src.ssa->index][alu->src[i].swizzle[c]];
      src[i] = from[i];
   }
   nir_eval_const_opcode(alu->op, defs[alu->def.index], NULL, alu->def.num_components, bits ? bits : 32, src, 0);
}

/* Each hardware thread has to have a thread at the barrier. */
static void
meet(const struct group *g, const struct lanes *l)
{
   for (unsigned first = 0; first < g->threads; first += LANES) {
      bool here = false;
      for (unsigned i = first; i < MIN2(first + LANES, g->threads); ++i) here |= l->on[i];
      stuck += !here;
   }
}

static void
run_block(struct group *g, nir_block *block, struct lanes *l)
{
   for (unsigned i = 0; i < g->threads; ++i) {
      value next[64];
      unsigned n = 0;
      if (!l->on[i]) continue;
      nir_foreach_phi(phi, block) {
         assert(n < ARRAY_SIZE(next));
         memcpy(next[n++], g->defs[i][nir_phi_get_src_from_block(phi, (nir_block *)g->from[i])->src.ssa->index],
                sizeof(value));
      }
      n = 0;
      nir_foreach_phi(phi, block) memcpy(g->defs[i][phi->def.index], next[n++], sizeof(value));
      g->from[i] = block;
   }
   nir_foreach_instr(instr, block) {
      if (instr->type == nir_instr_type_intrinsic &&
          nir_instr_as_intrinsic(instr)->intrinsic == nir_intrinsic_barrier) {
         if (nir_intrinsic_execution_scope(nir_instr_as_intrinsic(instr)) >= SCOPE_WORKGROUP) meet(g, l);
         continue;
      }
      for (unsigned i = 0; i < g->threads; ++i) {
         if (!l->on[i]) continue;
         switch (instr->type) {
         case nir_instr_type_phi: case nir_instr_type_undef: case nir_instr_type_deref: break;
         case nir_instr_type_load_const: {
            const nir_load_const_instr *k = nir_instr_as_load_const(instr);
            memcpy(g->defs[i][k->def.index], k->value, k->def.num_components * sizeof(k->value[0]));
            break;
         }
         case nir_instr_type_alu: run_alu(g->defs[i], nir_instr_as_alu(instr)); break;
         case nir_instr_type_intrinsic: run_intrinsic(g, nir_instr_as_intrinsic(instr), i); break;
         case nir_instr_type_jump:
            g->jump[i] = nir_instr_as_jump(instr)->type;
            l->on[i] = false;
            break;
         default: fprintf(stderr, "cannot run instruction type %u\n", instr->type); exit(1);
         }
      }
   }
}

/* Runs the threads that are on; those that jump out of the list are off after it. */
static void
run_list(struct group *g, struct exec_list *list, struct lanes *l)
{
   foreach_list_typed(nir_cf_node, node, node, list) {
      if (node->type == nir_cf_node_block) {
         run_block(g, nir_cf_node_as_block(node), l);
      } else if (node->type == nir_cf_node_if) {
         nir_if *nif = nir_cf_node_as_if(node);
         struct lanes other = *l;
         for (unsigned i = 0; i < g->threads; ++i) {
            const bool yes = l->on[i] && g->defs[i][nif->condition.ssa->index][0].b;
            other.on[i] = l->on[i] && !yes;
            l->on[i] = yes;
         }
         run_list(g, &nif->then_list, l);
         run_list(g, &nif->else_list, &other);
         for (unsigned i = 0; i < g->threads; ++i) l->on[i] |= other.on[i];
      } else {
         struct lanes left = {0};
         for (bool any = true; any;) {
            const struct lanes in = *l;
            any = false;
            run_list(g, &nir_cf_node_as_loop(node)->body, l);
            for (unsigned i = 0; i < g->threads; ++i) {
               if (!in.on[i]) continue;
               left.on[i] = !l->on[i] && g->jump[i] == nir_jump_break;
               l->on[i] |= g->jump[i] == nir_jump_continue;
               g->jump[i] = -1;
               any |= l->on[i];
            }
         }
         *l = left;
      }
   }
}

static bool
run_job(struct mf_device *dev, const struct mf_compute_dispatch *job)
{
   struct group g = {0};
   for (unsigned i = 0; i < nshaders; ++i)
      if (shaders[i].cp == job->pipeline) g.s = shaders[i].s;
   nir_function_impl *impl = nir_shader_get_entrypoint(g.s);
   const uint16_t *size = g.s->info.workgroup_size;
   g.threads = size[0] * size[1] * size[2];
   value *defs = calloc(g.threads, impl->ssa_alloc * sizeof(value));
   for (unsigned i = 0; i < g.threads; ++i) g.defs[i] = defs + i * impl->ssa_alloc;
   memcpy(g.of, (const uint32_t[]){ job->all_x, job->all_y, job->all_z }, sizeof(g.of));
   for (uint32_t n = 0; n < job->wg_x * job->wg_y * job->wg_z; ++n) {
      struct lanes l;
      g.at[0] = job->base_x + n % job->wg_x;
      g.at[1] = job->base_y + n / job->wg_x % job->wg_y;
      g.at[2] = job->base_z + n / job->wg_x / job->wg_y;
      memset(l.on, true, sizeof(l.on));
      memset(g.jump, -1, sizeof(g.jump));
      run_list(&g, &impl->body, &l);
   }
   free(defs);
   return mf_compute_run(dev, job);
}

static struct mfcs_pipeline *
pipeline(const char *kernel)
{
   static uint8_t module[1 << 16];
   char err[512] = "";
   FILE *f = fopen("partial_groups.bc", "rb");
   const size_t size = f ? fread(module, 1, sizeof(module), f) : 0;
   if (f) fclose(f);
   struct mfcs_pipeline *p = mfcs_pipeline_create(module, size, kernel, NULL, err, sizeof(err));
   if (!p) fail(err);
   return p;
}

/* amount: threads (dispatchThreads:) or threadgroups. boxes: how many shaders the dispatch takes, 0: the one it
 * always took, guarded where threads are asked for. */
static void
check(const char *kernel, bool threads, const uint32_t amount[3], const uint32_t tg[3], unsigned boxes)
{
   uint32_t grid[3], groups[3];
   char err[512] = "";
   snprintf(what, sizeof(what), "%s, %ux%ux%u %s in %ux%ux%u", kernel, amount[0], amount[1], amount[2],
            threads ? "threads" : "groups", tg[0], tg[1], tg[2]);
   struct mfcs_pipeline *p = pipeline(kernel);
   if (!p) return;
   for (unsigned i = 0; i < 3; ++i) {
      grid[i] = threads ? amount[i] : amount[i] * tg[i];
      groups[i] = DIV_ROUND_UP(grid[i], tg[i]);
   }
   const bool barrier = strcmp(kernel, "plain"), sizes = !strcmp(kernel, "sizes");
   struct mfcs_bindings b = { .buffers = { { .handle = out->handle, .va = out->offset, .size = out->size },
                                           { .handle = rounds->handle, .va = rounds->offset, .size = rounds->size } } };
   memset(out->map, 0xee, out->size);
   memset(writes, 0, out->size / 16);
   stuck = limits = gpu.csd_count = 0;
   if (!mfcs_dispatch(p, &b, groups, tg, threads ? grid : NULL, err, sizeof(err))) {
      fail(err);
      return;
   }
   if (stuck) {
      snprintf(err, sizeof(err), "%u times a hardware thread does not come to a barrier that others wait at", stuck);
      fail(err);
   }
   if (sizes)
      limits = 0;   /* it may ask for them */
   if (boxes ? p->nvariants != boxes || limits : p->nvariants != 1 || p->variants->key.bounded != threads) {
      snprintf(err, sizeof(err), "%u shaders that read the grid's size %u times, want %u%s", p->nvariants, limits,
               MAX2(boxes, 1), boxes ? " that do not" : ", as for any other grid");
      fail(err);
   }
   unsigned bad = 0;
   for (uint32_t i = 0; i < WIDTH * HEIGHT * DEPTH; ++i) {
      const uint32_t at[3] = { i % WIDTH, i / WIDTH % HEIGHT, i / WIDTH / HEIGHT };
      const bool in = at[0] < grid[0] && at[1] < grid[1] && at[2] < grid[2];
      const uint32_t *got = (const uint32_t *)out->map + i * WORDS;
      uint32_t want[12] = {0}, threads = 1;
      for (unsigned c = 0; c < 3; ++c) {
         want[c] = at[c] / tg[c];
         want[4 + c] = at[c] % tg[c];
         want[8 + c] = groups[c];
         threads *= MIN2(tg[c], grid[c] - want[c] * tg[c]);
      }
      /* a partial group is told of whole ones, with and without a barrier (an Apple GPU gives the sizes as they
       * are, and the index in them) */
      want[7] = (want[6] * tg[1] + want[5]) * tg[0] + want[4];
      if (barrier) want[11] = threads * (strcmp(kernel, "loop") ? 1 : ROUNDS);
      if (sizes)
         memcpy(want, (const uint32_t[12]){ grid[0], grid[1], grid[2], 0, tg[0], tg[1], tg[2] }, sizeof(want));
      for (unsigned c = 0; c < 12 && !in; ++c) want[c] = UNWRITTEN;
      const bool once = writes[i * 4] == in && writes[i * 4 + 1] == in && writes[i * 4 + 2] == in;
      if ((once && !memcmp(got, want, sizeof(want))) || bad++) continue;
      snprintf(err, sizeof(err), "thread %u %u %u ran %u times, was told %u %u %u, %u %u %u, %u, %u %u %u, %u, "
               "want %u %u %u, %u %u %u, %u, %u %u %u, %u", at[0], at[1], at[2], writes[i * 4], got[0], got[1], got[2],
               got[4], got[5], got[6], got[7], got[8], got[9], got[10], got[11], want[0], want[1], want[2], want[4],
               want[5], want[6], want[7], want[8], want[9], want[10], want[11]);
   }
   if (bad) {
      fail(err);
      fprintf(stderr, "     %u threads are wrong\n", bad);
   }
   mfcs_pipeline_destroy(p);
   while (nshaders) ralloc_free(shaders[--nshaders].s);
}

int
main(void)
{
   mf_offline_init(&gpu);
   if (!mfcs_init_backend(&mf_offline_ops, &gpu)) return 1;
   out = mf_bo_create(&g_dev, WIDTH * HEIGHT * DEPTH * WORDS * 4, "out");
   rounds = mf_bo_create(&g_dev, 4096, "rounds");
   writes = malloc(out->size / 16);
   *(uint32_t *)rounds->map = ROUNDS;
   static const struct { uint32_t threads[3], group[3]; unsigned boxes; } partial[] = {
      { { 40, 8, 1 }, { 32, 8, 1 }, 2 }, { { 16, 50, 1 }, { 16, 8, 1 }, 2 }, { { 100, 50, 1 }, { 16, 8, 1 }, 4 },
      { { 13, 11, 7 }, { 4, 4, 4 }, 8 }, { { 5, 3, 1 }, { 8, 8, 1 }, 1 }, { { 5, 18, 1 }, { 8, 8, 1 }, 2 },
      /* over 256 threads, which run as rounds of 256; the partial groups have fewer or not */
      { { 45, 21, 1 }, { 32, 16, 1 }, 4 }, { { 50, 40, 1 }, { 32, 32, 1 }, 4 },
   };
   static const uint32_t whole[3] = { 48, 16, 1 }, count[3] = { 3, 2, 1 }, group[3] = { 16, 8, 1 };
   static const uint32_t large[3] = { 64, 32, 1 }, large_count[3] = { 2, 2, 1 }, large_group[3] = { 32, 16, 1 };
   for (unsigned i = 0; i < ARRAY_SIZE(partial); ++i) {
      check("once", true, partial[i].threads, partial[i].group, partial[i].boxes);
      check("loop", true, partial[i].threads, partial[i].group, partial[i].boxes);
      check("sizes", true, partial[i].threads, partial[i].group, partial[i].boxes);
      /* without a barrier a guard is enough, but a group of over 256 threads has none */
      const uint32_t *tg = partial[i].group;
      check("plain", true, partial[i].threads, tg, tg[0] * tg[1] * tg[2] > V3D_MAX_WG ? partial[i].boxes : 0);
   }
   static const char *const kernels[] = { "once", "loop", "sizes", "plain" };
   for (unsigned k = 0; k < ARRAY_SIZE(kernels); ++k) {
      check(kernels[k], true, whole, group, 0);
      check(kernels[k], false, count, group, 0);
      if (!strcmp(kernels[k], "plain")) continue;
      check(kernels[k], true, large, large_group, 0);
      check(kernels[k], false, large_count, large_group, 0);
   }
   if (failed) return 1;
   puts("PASS partial groups: with a barrier each hardware thread comes to it, each thread of the grid runs once "
        "and knows its place; whole groups, and small ones without a barrier, take one shader as before");
   return 0;
}

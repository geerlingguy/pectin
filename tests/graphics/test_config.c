/* A fragment function that chooses by a configuration is compiled for the configuration of each draw. */
#define RP_LARGE_FUNCTION 0
#include "mfcs.c"
#include <mach/mach.h>
#include "mfv3d_offline.h"

static struct mf_offline gpu;

/* Entries are written in order, so once this one can be read all earlier ones can. */
static bool
written(void)
{
   static const uint8_t last[32] = { 1 };
   mf_air_cache_write(&g_dev, last, last, sizeof(last));
   for (unsigned i = 0; i < 1000; i++) {
      size_t n = 0;
      void *data = mf_air_cache_read(&g_dev, last, &n);
      free(data);
      if (data)
         return true;
      usleep(10000);
   }
   return false;
}

static int
priority(void)
{
   thread_extended_info_data_t info;
   mach_msg_type_number_t n = THREAD_EXTENDED_INFO_COUNT;
   const thread_t self = pthread_mach_thread_np(pthread_self());
   return thread_info(self, THREAD_EXTENDED_INFO, (thread_info_t)&info, &n) ? -1 : info.pth_curpri;
}

/* A compile thread that is at work on p until its priority rises. */
struct slow {
   struct mfrp_pipeline *p;
   int before, raised, after;
   bool done;
};

static void *
slow_translation(void *arg)
{
   struct slow *s = arg;
   s->before = priority();
   pthread_mutex_lock(&s->p->lock);
   rp_translating_locked(s->p);
   pthread_cond_broadcast(&s->p->cond);
   pthread_mutex_unlock(&s->p->lock);
   const uint64_t end = rp_now_us() + 5000000;
   do
      s->raised = priority();
   while (s->raised <= s->before && rp_now_us() < end);
   pthread_mutex_lock(&s->p->lock);
   s->p->xlate = RP_X_DONE;
   pthread_cond_broadcast(&s->p->cond);
   pthread_mutex_unlock(&s->p->lock);
   usleep(200000);
   s->after = priority();
   __atomic_store_n(&s->done, true, __ATOMIC_RELEASE);
   return NULL;
}

/* What is left of the function: loads from buffers 0 and 1, and the red it writes if that is constant. */
struct rest {
   unsigned config, values;
   float red;
};

static struct rest
apply(struct mfrp_pipeline *p, const struct rp_key *key)
{
   struct rest r = { .red = -1 };
   nir_shader *s = rp_fragment_shader(p, key);
   nir_validate_shader(s, "configuration");
   nir_foreach_function_impl(impl, s) {
      nir_foreach_block(block, impl) {
         nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_intrinsic)
               continue;
            nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
            if (in->intrinsic == nir_intrinsic_load_ubo) {
               r.config += nir_src_as_uint(in->src[0]) == 0;
               r.values += nir_src_as_uint(in->src[0]) == 1;
            } else if (in->intrinsic == nir_intrinsic_store_deref || in->intrinsic == nir_intrinsic_store_output) {
               const nir_scalar x = nir_scalar_resolved(in->src[in->intrinsic == nir_intrinsic_store_deref].ssa, 0);
               if (nir_scalar_is_const(x))
                  r.red = nir_scalar_as_float(x);
            }
         }
      }
   }
   ralloc_free(s);
   return r;
}

/* A fragment function gets a version for the zeros and ones in its buffer, and draws the same with it. */
struct values {
   float on;
   uint8_t gap[12];
   uint16_t half;
   uint8_t gap2[2], byte, gap3[11];
   float v[4];
};

static bool
wait_done(struct mfrp_pipeline *p)
{
   for (unsigned i = 0; i < 5000; i++) {
      bool busy = false;
      pthread_mutex_lock(&p->lock);
      for (const struct rp_variant *v = p->variants; v; v = v->next)
         busy |= v->state != RP_V_DONE;
      pthread_mutex_unlock(&p->lock);
      if (!busy)
         return true;
      usleep(1000);
   }
   return false;
}

static const char *
check_values(const uint8_t *bytes, size_t n)
{
   char err[256] = "";
   const struct mfrp_pipeline_desc d = {
      .vs_bitcode = bytes, .vs_size = n, .vs_name = "config_vertex",
      .fs_bitcode = bytes, .fs_size = n, .fs_name = "values_fragment",
      .color[0] = { .pixel_format = 115, .write_mask = 15 },
      .rasterization_enabled = 1, .sample_count = 1, .defer_translation = 1,
   };
   struct mfrp_pipeline *p = mfrp_pipeline_create(&d, err, sizeof(err));
   struct rp_key general;
   if (!p || !rp_ensure_translated(p, err, sizeof(err)) || !rp_predict_key(p, &general))
      return "no pipeline";
   if (p->nfields != 7)
      return "the places it reads";
   _Static_assert(sizeof(struct values) == 48, "layout of the function's buffer");
   struct values off = { .on = 0, .half = 0x3c00, .byte = 1, .v = { 5, 5, 5, 5 } };
   struct values on = { .on = 1, .half = 0x4000, .byte = 0, .v = { 5, 5, 0, 5 } };
   struct mfrp_draw_state st = { .pipeline = p, .fs_values = 1 };
   struct mfcs_buffer *b = &st.fs.buffers[2];

   /* what is left of the function */
   const struct {
      const struct values *u;
      bool inline_bytes;
      uint32_t size;
      unsigned loads;
      float red;
   } cases[] = {
      { &off, true, sizeof(off), 0, 0.5f },
      { &off, false, sizeof(off), 0, 0.5f },
      { &on, false, sizeof(on), 1, -1 },    /* the half is 2 */
      { &off, false, 17, 2, -1 },           /* the buffer ends within the half */
   };
   for (unsigned i = 0; i < ARRAY_SIZE(cases); i++) {
      *b = (struct mfcs_buffer){ .size = cases[i].size, .contents = cases[i].u };
      if (cases[i].inline_bytes)
         *b = (struct mfcs_buffer){ .bytes = cases[i].u, .bytes_len = cases[i].size };
      struct rp_key key = general;
      if (!rp_values_key(p, &st, &key))
         return "nothing known";
      nir_shader *s = rp_fragment_shader(p, &key);
      nir_validate_shader(s, "values");
      unsigned loads = 0;
      float red = -1;
      nir_foreach_function_impl(impl, s)
         nir_foreach_block(block, impl)
            nir_foreach_instr(instr, block) {
               if (instr->type != nir_instr_type_intrinsic)
                  continue;
               nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
               loads += in->intrinsic == nir_intrinsic_load_ubo;
               if (in->intrinsic == nir_intrinsic_store_deref) {
                  const nir_scalar x = nir_scalar_resolved(in->src[1].ssa, 0);
                  red = nir_scalar_is_const(x) ? nir_scalar_as_float(x) : -1;
               }
            }
      ralloc_free(s);
      if (loads != cases[i].loads || red != cases[i].red) {
         fprintf(stderr, "case %u: %u loads, red %g\n", i, loads, red);
         return "what is left of the function";
      }
   }

   /* two kinds of draws in turn: each gets its version after some draws, and no draw waits for one */
   unsigned made = 0;
   for (unsigned i = 0; i < 40; i++) {
      *b = (struct mfcs_buffer){ .size = sizeof(on), .contents = i & 1 ? &on : &off };
      const struct rp_variant *v = rp_values_variant(p, &st, &general);
      if (i < 14 && v)
         return "a version for a draw that came only a few times";
      if (i >= 16 && !v)
         return "no version for a repeated draw";
      made += v != NULL;
      if (i >= 13 && !wait_done(p))
         return "a compile that does not end";
   }
   if (p->nvalue_variants != 2 || made < 24)
      return "one version for each kind of draw";
   st.fs_values = 0;
   if (rp_values_variant(p, &st, &general))
      return "a version that was not asked for";
   /* values that change all the time */
   st.fs_values = 1;
   for (unsigned i = 0; i < 400; i++) {
      off.half = (uint16_t)(0x3c01 + i % 50);
      off.v[0] = i % 3 == 0;
      off.v[1] = i % 5 == 0;
      off.v[2] = i % 7 == 0;
      off.v[3] = i % 11 == 0;
      off.on = i % 13 == 0;
      off.byte = i % 2;
      *b = (struct mfcs_buffer){ .size = sizeof(off), .contents = &off };
      rp_values_variant(p, &st, &general);
   }
   if (p->nvalue_variants > 16 || !wait_done(p))
      return "too many versions";
   mfrp_pipeline_destroy(p);
   return NULL;
}

int
main(void)
{
   char err[256] = "";
   static uint8_t bytes[16384];
   FILE *file = fopen("config.bc", "rb");
   const size_t n = file ? fread(bytes, 1, sizeof(bytes), file) : 0;
   if (file)
      fclose(file);
   mf_offline_init(&gpu);
   if (!n || n == sizeof(bytes) || !mfcs_init_backend(&mf_offline_ops, &gpu))
      return 1;
   struct mfrp_pipeline_desc d = {
      .vs_bitcode = bytes, .vs_size = n, .vs_name = "config_vertex",
      .fs_bitcode = bytes, .fs_size = n, .fs_name = "config_fragment",
      .color[0] = { .pixel_format = 115, .write_mask = 15 },
      .rasterization_enabled = 1, .sample_count = 1, .fs_config = 1,
   };
   struct mfrp_pipeline *p = mfrp_pipeline_create(&d, err, sizeof(err));
   if (!p) {
      fprintf(stderr, "configured pipeline failed: %s\n", err);
      return 1;
   }
   static const struct {
      uint8_t size, bytes[4];
      struct rest want;
   } cases[] = {
      { 4, { 0, 4, 4 }, { .red = 0.5f } },
      { 4, { 1, 4, 3 }, { .red = 0.25f } },
      { 4, { 2, 4, 3 }, { .values = 1, .red = -1 } },
      { 4, { 1, 9 }, { .red = 0.75f } },
      /* a configuration that ends before the kind, and none: read when the function runs */
      { 1, { 1 }, { .config = 1, .values = 1 } },
      { 0, { 0 }, { .config = 2, .values = 1 } },
   };
   /* first without a cache, then filling one, then from it */
   mfcs_write_cache_behind();
   for (unsigned round = 0; round < 3; round++) {
      if (round == 1 && !mfcs_set_shader_cache_dir("config-cache")) {
         fputs("no cache directory\n", stderr);
         return 1;
      }
      if (round == 2 && !written()) {
         fputs("the cache is not written\n", stderr);
         return 1;
      }
      for (unsigned i = 0; i < ARRAY_SIZE(cases); i++) {
         struct mfrp_draw_state st = { .pipeline = p, .fs_config_size = cases[i].size };
         memcpy(st.fs_config, cases[i].bytes, sizeof(cases[i].bytes));
         struct rp_key key = { 0 };
         rp_config_key(&st, &key);
         /* a stored configuration does not need the whole function */
         const struct blob whole = p->fs.packed;
         if (round == 2 && cases[i].size)
            blob_init(&p->fs.packed);
         const struct rest r = apply(p, &key), w = cases[i].want;
         p->fs.packed = whole;
         struct rp_variant *v = rp_get_variant(p, &key, err, sizeof(err));
         if (r.config != w.config || r.values != w.values || (!w.config && r.red != w.red) || !v ||
             rp_get_variant(p, &key, err, sizeof(err)) != v) {
            fprintf(stderr, "round %u, configuration %u: %u + %u loads, red %g: %s\n", round, i, r.config, r.values,
                    r.red, err);
            return 1;
         }
      }
   }
   unsigned variants = 0;
   for (const struct rp_variant *v = p->variants; v; v = v->next)
      variants++;
   if (variants != ARRAY_SIZE(cases)) {
      fprintf(stderr, "%u variants\n", variants);
      return 1;
   }
   mfrp_pipeline_destroy(p);
   puts("PASS one shader for each configuration, without the cases it does not use, also from disk");

   const char *wrong = check_values(bytes, n);
   if (wrong) {
      fprintf(stderr, "values: %s\n", wrong);
      return 1;
   }
   puts("PASS a large shader gets a version for the zeros and ones in its buffers, without a draw waiting for it");

   d.defer_translation = 1;
   p = mfrp_pipeline_create(&d, err, sizeof(err));
   if (!p || !rp_ensure_translated(p, err, sizeof(err)) || p->variants) {
      fprintf(stderr, "deferred configured pipeline failed: %s\n", err);
      return 1;
   }
   puts("PASS nothing is compiled before a draw gives its configuration");

   struct slow slow = { .p = p };
   pthread_t thread;
   if (!rp_thread_start(&thread, slow_translation, &slow, true))
      return 1;
   pthread_mutex_lock(&p->lock);
   while (p->xlate != RP_X_RUNNING)
      pthread_cond_wait(&p->cond, &p->lock);
   pthread_mutex_unlock(&p->lock);
   const bool translated = rp_ensure_translated(p, err, sizeof(err));
   while (!__atomic_load_n(&slow.done, __ATOMIC_ACQUIRE))
      usleep(1000);
   if (!translated || slow.raised <= slow.before || slow.after >= slow.raised) {
      fprintf(stderr, "priority %d, %d while a draw waited, %d afterwards\n", slow.before, slow.raised, slow.after);
      return 1;
   }
   mfrp_pipeline_destroy(p);
   puts("PASS a compile thread gets a waiting draw's priority, and only for that long");
   return 0;
}

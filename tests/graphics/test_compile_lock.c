/* A new kernel must not hold up the process: while it is translated or compiled, other threads draw and dispatch.
 * They do that from within the translator and the compiler here, so no timing is involved. */
#include "nir.h"
#include "mfcs.h"
#include "mfv3d.h"
#include "mfv3d_offline.h"
#include "air2nir.h"
#include <pthread.h>

static nir_shader *translate(struct mf_device *dev, const void *bitcode, size_t size, const char *name,
                             const struct mf_air_constants *constants, const struct mf_air_linked_function *linked,
                             unsigned linked_count, bool opencl, struct mf_air_varyings *vary, struct mf_air_info *info,
                             char *err, size_t err_size);
static bool compile(struct mf_device *dev, nir_shader *s, uint32_t tex32, struct mf_compute_pipeline *out, FILE *log);
static bool run(struct mf_device *dev, const struct mf_compute_dispatch *job);
#define mf_air_to_nir_linked translate
#define mf_compute_compile compile
#define mf_compute_run run
#include "mfcs.c"
#undef mf_air_to_nir_linked
#undef mf_compute_compile
#undef mf_compute_run

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)
static struct mf_offline gpu;
static uint8_t module[1 << 16];
static size_t module_size;
static struct mf_bo *out, *rounds, *color;
static struct mfcs_pipeline *ready, *fresh;   /* one is compiled already, the other is not */
static unsigned translated, compiled, passes, runs;
static bool busy;   /* other threads work during the next translation or compile */
static pthread_t same;
static bool same_started;

static void *
dispatch(void *pipeline)
{
   char err[256] = "";
   const struct mfcs_bindings b = { .buffers = { { .handle = out->handle, .va = out->offset, .size = out->size },
                                                 { .handle = rounds->handle, .va = rounds->offset, .size = rounds->size } } };
   if (!mfcs_dispatch(pipeline, &b, (const uint32_t[3]){ 2, 2, 1 }, (const uint32_t[3]){ 8, 8, 1 }, NULL, err, sizeof(err))) {
      fprintf(stderr, "%s\n", err);
      exit(1);
   }
   return NULL;
}

static void *
draw(void *unused)
{
   char err[256] = "";
   struct mfrp_pass_desc pd = { .width = 16, .height = 16, .samples = 1 };
   pd.color[0] = (struct mfrp_attachment){ .pixel_format = 80, .handle = color->handle, .va = color->offset, .width = 16,
                                           .height = 16, .pitch = 64, .load = 2, .store = 1 };
   struct mfrp_pass *ps = mfrp_pass_begin(&pd, err, sizeof(err));
   CHECK(ps && mfrp_pass_end(ps, NULL, err, sizeof(err)));
   ++passes;
   return unused;
}

static void
others_work(const char *when)
{
   if (!busy)
      return;
   busy = false;
   if (pthread_mutex_trylock(&g_lock)) {
      fprintf(stderr, "FAIL a kernel is %s with the lock that every draw and dispatch needs\n", when);
      exit(1);
   }
   pthread_mutex_unlock(&g_lock);
   pthread_t t[2];
   CHECK(!pthread_create(&t[0], NULL, draw, NULL) && !pthread_join(t[0], NULL));
   CHECK(!pthread_create(&t[1], NULL, dispatch, ready) && !pthread_join(t[1], NULL));
}

static nir_shader *
translate(struct mf_device *dev, const void *bitcode, size_t size, const char *name,
          const struct mf_air_constants *constants, const struct mf_air_linked_function *linked, unsigned linked_count,
          bool opencl, struct mf_air_varyings *vary, struct mf_air_info *info, char *err, size_t err_size)
{
   __atomic_add_fetch(&translated, 1, __ATOMIC_RELAXED);
   others_work("translated");
   return mf_air_to_nir_linked(dev, bitcode, size, name, constants, linked, linked_count, opencl, vary, info, err, err_size);
}

static bool
compile(struct mf_device *dev, nir_shader *s, uint32_t tex32, struct mf_compute_pipeline *cp, FILE *log)
{
   __atomic_add_fetch(&compiled, 1, __ATOMIC_RELAXED);
   if (busy && fresh) {
      /* one more thread wants the kernel that is being compiled */
      same_started = !pthread_create(&same, NULL, dispatch, fresh);
      CHECK(same_started);
   }
   others_work("compiled");
   return mf_compute_compile(dev, s, tex32, cp, log);
}

static bool
run(struct mf_device *dev, const struct mf_compute_dispatch *job)
{
   /* The dispatch waits for its inputs and runs without letting go of the lock in between. */
   CHECK(pthread_mutex_trylock(&g_lock) == EBUSY);
   ++runs;
   return mf_compute_run(dev, job);
}

static struct mfcs_pipeline *
pipeline(const char *kernel)
{
   char err[512] = "";
   struct mfcs_pipeline *p = mfcs_pipeline_create(module, module_size, kernel, NULL, err, sizeof(err));
   if (!p) {
      fprintf(stderr, "%s: %s\n", kernel, err);
      exit(1);
   }
   return p;
}

static void *
share(void *unused)
{
   char err[512] = "";
   for (unsigned i = 0; i < 40; ++i) {
      struct mfcs_pipeline *p = mfcs_pipeline_create_shared(module, module_size, i & 1 ? "plain" : "once", 0, err, sizeof(err));
      CHECK(p);
      dispatch(p);
      if (i % 5 == 0) cs_share_trim(0);
      mfcs_pipeline_destroy(p);
   }
   return unused;
}

int
main(void)
{
   FILE *f = fopen("partial_groups.bc", "rb");
   CHECK(f && (module_size = fread(module, 1, sizeof(module), f)));
   fclose(f);
   mf_offline_init(&gpu);
   CHECK(mfcs_init_backend(&mf_offline_ops, &gpu));
   out = mf_bo_create(&g_dev, 1 << 20, "out");
   rounds = mf_bo_create(&g_dev, 4096, "rounds");
   color = mf_bo_create(&g_dev, 64 * 1024, "color");
   CHECK(out && rounds && color);
   ready = pipeline("plain");
   dispatch(ready);
   CHECK(translated == 1 && compiled == 1 && runs == 1);

   busy = true;
   struct mfcs_pipeline *p = pipeline("once");
   CHECK(!busy && translated == 2 && passes == 1 && runs == 2);

   fresh = p;
   busy = true;
   dispatch(fresh);
   CHECK(!busy && same_started && !pthread_join(same, NULL));
   CHECK(compiled == 2 && fresh->nvariants == 1 && passes == 2 && runs == 5);

   /* The same kernel again, also after its last user has gone, is neither translated nor compiled again. */
   char err[512] = "";
   struct mfcs_pipeline *a = mfcs_pipeline_create_shared(module, module_size, "plain", 0, err, sizeof(err));
   struct mfcs_pipeline *b = mfcs_pipeline_create_shared(module, module_size, "plain", 0, err, sizeof(err));
   CHECK(a && a == b && a != ready && translated == 3);
   dispatch(a);
   const unsigned made = compiled;
   mfcs_pipeline_destroy(a);
   mfcs_pipeline_destroy(b);
   CHECK(a == mfcs_pipeline_create_shared(module, module_size, "plain", 0, err, sizeof(err)));
   dispatch(a);
   CHECK(translated == 3 && compiled == made);
   struct mfcs_pipeline *other = mfcs_pipeline_create_shared(module, module_size, "once", 0, err, sizeof(err));
   CHECK(other && other != a && translated == 4);
   CHECK(!mfcs_pipeline_create_shared(module, module_size, "missing", 0, err, sizeof(err)) && err[0]);
   /* A kernel in use stays when the unused ones go. */
   mfcs_pipeline_destroy(other);
   cs_share_trim(0);
   CHECK(g_cs_share == a && !a->share_next);
   dispatch(a);
   mfcs_pipeline_destroy(a);

   pthread_t many[4];
   for (unsigned i = 0; i < 4; ++i) CHECK(!pthread_create(&many[i], NULL, share, NULL));
   for (unsigned i = 0; i < 4; ++i) CHECK(!pthread_join(many[i], NULL));

   mfcs_pipeline_destroy(fresh);
   mfcs_pipeline_destroy(ready);
   puts("PASS other threads draw and dispatch while a kernel is translated and compiled, once for all who want it, and shared kernels stay for the next user");
   return 0;
}

/* Failed GPU jobs of the compositor: single ones cost one job each, several in a row turn the GPU path off for a
 * while. */
#define mf_perf_now_ns test_clock
#include "mfws.c"
#undef mf_perf_now_ns
#include "mfv3d_offline.h"

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)
#define SECOND 1000000000ull

static uint64_t now = 100 * SECOND;
static struct mf_offline gpu;
static struct mf_backend_ops ops;
static bool faulty;
static struct mfws_surface dst;

uint64_t test_clock(void) { return now; }

static bool
submit(void *ctx, const struct mf_submit_cl *s)
{
   gpu.cl_count = 0;
   return !faulty && mf_offline_ops.submit_cl(ctx, s);
}

/* one job; false if the CPU has to draw the picture */
static bool
picture(void)
{
   struct mfws_vertex v[4];
   memset(v, 0, sizeof(v));
   for (int i = 0; i < 4; i++) {
      v[i].x = i & 1 ? 40 : 8;
      v[i].y = i & 2 ? 40 : 8;
      v[i].a = 1;
   }
   struct mfws_draw d = { .dst = dst, .fs = MFWS_FS_COLOR, .clip_x1 = 64, .clip_y1 = 64, .verts = v, .count = 4,
                          .strip = 1 };
   gpu.cl_count = 0;
   const bool drawn = mfws_draw(1, &d);
   mfws_flush();
   CHECK(gpu.cl_count == (drawn && !faulty));
   return drawn;
}

static void
fail(void)
{
   faulty = true;
   CHECK(picture());
   faulty = false;
}

int
main(void)
{
   mf_offline_init(&gpu);
   ops = mf_offline_ops;
   ops.submit_cl = submit;
   CHECK(mfws_init_backend(&ops, &gpu, NULL, NULL));
   struct mf_bo *bo = mf_bo_create(&g_dev, 64 * 64 * 4, "target");
   CHECK(bo);
   dst = (struct mfws_surface){ .handle = bo->handle, .va = bo->offset, .width = 64, .height = 64, .pitch = 256,
                                .len = 64 * 64 * 4, .bpp = 4 };
   CHECK(picture());

   /* now and then: the GPU stays on */
   for (int i = 0; i < 20; i++) {
      fail();
      CHECK(picture());
      now += 11 * SECOND;
   }

   /* four in a row: off for a second */
   for (int i = 0; i < 4; i++) {
      CHECK(mfws_enabled());
      fail();
   }
   CHECK(!mfws_enabled() && !picture());
   now += SECOND - 1;
   CHECK(!picture());
   now++;
   CHECK(picture());

   /* still broken: off at once, and twice as long each time, up to a minute */
   for (uint64_t pause = 2; pause < 200; pause *= 2) {
      const uint64_t t = (pause < 60 ? pause : 60) * SECOND;
      fail();
      CHECK(!mfws_enabled());
      now += t - 1;
      CHECK(!mfws_enabled());
      now++;
      CHECK(picture());
   }

   /* working for a while forgets all that */
   now += 11 * SECOND;
   for (int i = 0; i < 3; i++)
      fail();
   CHECK(picture());
   fail();
   CHECK(!mfws_enabled());
   now += SECOND;
   CHECK(picture());

   /* a clear held back when the GPU goes off does not come later */
   const float clear[4] = { 0, 0, 0, 1 };
   fail();
   now += 2 * SECOND;
   CHECK(mfws_clear(1, &dst, clear));
   pthread_mutex_lock(&g_lock);
   submit_batch_locked(false);
   CHECK(g_pclear.active);
   go_dead("test");
   pthread_mutex_unlock(&g_lock);
   CHECK(!g_pclear.active && !mfws_enabled());
   printf("PASS compositor failures: single, in a row, pauses and recovery\n");
   return 0;
}

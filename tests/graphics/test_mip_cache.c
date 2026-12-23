/* Drive the real raster-to-tiled cache against the V3D offline backend. */
#define mf_iokit_finish_cl finish_for_test
#define mf_iokit_submit_cl_async submit_for_test
#define mf_iokit_submit_tfu_async copy_for_test
#define mf_iokit_wait_seqno copied_for_test
#define mf_iokit_note_write written_for_test
#define mf_iokit_wait_writer writer_for_test
#include "mfcs.c"
#undef mf_iokit_finish_cl
#undef mf_iokit_submit_cl_async
#undef mf_iokit_submit_tfu_async
#undef mf_iokit_wait_seqno
#undef mf_iokit_note_write
#undef mf_iokit_wait_writer
#include "mfv3d_offline.h"

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)
static struct mf_offline gpu;
static struct mf_bo *src;
static struct mfcs_texture chain;
static const enum mf_format fmt = MF_FORMAT_RGBA8_UNORM;

static struct mfrp_pass *sample(void)
{
   char err[256];
   struct mfrp_pass *p = calloc(1, sizeof(*p));
   CHECK(p && rp_shadow(p, &chain, fmt, err, sizeof(err)));
   return p;
}

static void copies(unsigned mask)
{
   char err[256];
   struct mfrp_pass *p = sample();
   uint32_t first = gpu.tfu_count;
   CHECK(rp_copy_shadows(p, err, sizeof(err)));
   for (unsigned l = 0; l < chain.levels; ++l)
      if (mask & (1u << l)) {
         CHECK(first < gpu.tfu_count);
         CHECK(gpu.tfu[first++].iia == chain.va + chain.level_offset[l]);
      }
   CHECK(first == gpu.tfu_count);
   rp_pass_free_locked(p);
}

static void write_level(unsigned l)
{
   struct mf_surface rt;
   mf_surface_init_raster(&rt, src, chain.level_offset[l], chain.width >> l, chain.height >> l,
                          chain.level_pitch[l], fmt);
   shadow_cache_store_mip_locked(&rt, &chain, chain.gen + 1);
   ++chain.gen;
}

static uint64_t completed, failed_receipt;
static bool reject_submit;
uint64_t submit_for_test(struct mf_iokit *io, const struct mf_submit_cl *cl, bool *post)
{
   CHECK(io == &g_kio);
   *post = true;
   return reject_submit ? 0 : completed + in_flight_count + 1;
}
bool finish_for_test(struct mf_iokit *io, const struct mf_submit_cl *cl, uint64_t seq, bool post)
{
   CHECK(io == &g_kio && seq == ++completed);
   return seq != 3 && seq != failed_receipt;
}

static unsigned queued_copies, checked_copies, waited_writers;
static uint32_t last_write, waited_handle;
static bool copy_fails;
uint64_t copy_for_test(struct mf_iokit *io, const struct mf_submit_tfu *tfu)
{
   CHECK(io == &g_kio && tfu->bo_handles[0]);
   return 1000 + ++queued_copies;
}
bool copied_for_test(struct mf_iokit *io, uint64_t seq)
{
   CHECK(io == &g_kio && seq > 1000);
   checked_copies++;
   return !copy_fails;
}
void written_for_test(uint32_t handle, uint64_t seq)
{
   CHECK(handle && seq);
   last_write = handle;
}
bool writer_for_test(struct mf_iokit *io, uint32_t handle)
{
   CHECK(io == &g_kio);
   waited_writers++;
   waited_handle = handle;
   return true;
}

static void dependencies(void)
{
   struct mfrp_ticket tickets[2] = {0};
   g_kio_used = &g_kio;
   for (unsigned n = 0; n < 3; ++n) {
      struct mfrp_pass *pass = calloc(1, sizeof(*pass));
      CHECK(pass && rp_wrap_ex(pass, 10 + n, 0, 256, false, false, false));
      mfrp_enqueue(pass, &tickets[n == 2]);
      pass->ticket->outstanding++;
      pass->receipt = n + 1;
      in_flight[n] = pass;
      in_flight_count++;
      g_kio_used->render_pending++;
   }
   mfrp_wait_resource(99);
   CHECK(completed == 0 && in_flight_count == 3);
   mfrp_wait_resource(11);
   CHECK(completed == 2 && in_flight_count == 1 && g_kio_used->render_pending == 1);
   CHECK(mfrp_finish(&tickets[0]) && completed == 2);
   CHECK(!mfrp_finish(&tickets[1]) && completed == 3);
   CHECK(!tickets[1].outstanding && !in_flight_count && !g_kio_used->render_pending);
   g_kio_used = NULL;
}

static struct mfrp_pass *queue_reader(struct mfrp_ticket *ticket, bool owned)
{
   struct mfrp_pass *p = calloc(1, sizeof(*p));
   struct mfcs_buffer b = { .handle = 22, .va = 4096, .owned_bo = owned };
   CHECK(in_flight_count < RP_MAX_POOLS - 1 && p && rp_wrap_buffer(p, &b, true));
   mfrp_enqueue(p, ticket);
   ticket->outstanding++;
   p->receipt = completed + in_flight_count + 1;
   in_flight[in_flight_count++] = p;
   g_kio_used->render_pending++;
   return p;
}

static void readers(void)
{
   struct mfrp_ticket ticket = {0};
   g_kio_used = &g_kio;
   for (unsigned i = 0; i < 3; ++i) {
      rp_wait_access_locked(22, 4096, true);
      CHECK(in_flight_count == i);
      queue_reader(&ticket, true);
   }
   rp_wait_access_locked(22, 4096, true);
   CHECK(ticket.outstanding == 3);
   rp_wait_access_locked(22, 4096, false);  // overwrite waits for every reader
   CHECK(ticket.outstanding == 0);

   struct mfrp_pass *p = queue_reader(&ticket, true);
   struct mf_bo *dst = rp_wrap_ex(p, 22, 4096, 256, true, true, false);
   CHECK(dst && !dst->shared_read);
   CHECK(rp_wrap_ex(p, 22, 4096, 256, true, true, true) == dst && !dst->shared_read);
   rp_wait_access_locked(22, 4096, true);  // preceding write wins in either binding order
   CHECK(!in_flight_count);
   queue_reader(&ticket, false);  // unknown backing or import
   rp_wait_access_locked(22, 4096, true);
   CHECK(!in_flight_count);
   queue_reader(&ticket, true);
   rp_wait_access_locked(22, 8192, true);  // different base in the same allocation
   CHECK(!in_flight_count);
   p = queue_reader(&ticket, true);
   CHECK(rp_wrap_ex(p, 22, 8192, 256, false, false, false));
   rp_wait_access_locked(22, 4096, true);  // first match cannot hide a later alias
   CHECK(!in_flight_count);
   queue_reader(&ticket, true);
   mfrp_wait_resource(22);  // CPU access stays exclusive
   CHECK(mfrp_finish(&ticket) && !ticket.outstanding && !in_flight_count && !g_kio_used->render_pending);
   g_kio_used = NULL;
}

static unsigned marks[8], invalid;
static void mark(uint32_t sid, uint32_t w, uint32_t h, uint32_t x, uint32_t y, uint32_t x1, uint32_t y1)
{
   CHECK(sid && sid < 8 && w == 64 && h == 32);
   if (!x1 && !y1) invalid++;
   else CHECK(x == 3 && y == 4 && x1 == 31 && y1 == 17);
   marks[sid]++;
}

/* Use the production submit and retirement paths. Only the IOKit calls
 * are substituted so failure and pending states are deterministic. */
static struct mfrp_pass *desktop_pass(struct mfrp_ticket *ticket, uint32_t handle, uint32_t sid)
{
   struct mfrp_pass *p = calloc(1, sizeof(*p));
   CHECK(p);
   struct mf_bo *bo = rp_wrap_ex(p, handle, handle * 16384, 8192, true, true, false);
   CHECK(bo);
   p->nrt = p->samples = p->layers = p->njobs = 1;
   p->width = 64;
   p->height = 32;
   p->rts[0].store = true;
   p->rts[0].load = MF_LOAD_LOAD;
   mf_surface_init_raster(&p->rts[0].surf, bo, 0, 64, 32, 256, MF_FORMAT_BGRA8_UNORM);
   p->job.rt[0] = p->rts[0];
   p->job.store_bounds = (struct mf_rect){3, 4, 31, 17};
   mfrp_track_output(p, (struct mfrp_output){sid, handle, 64, 32, 256, mark});
   mfrp_enqueue(p, ticket);
   return p;
}

static void desktop(void)
{
   struct mfrp_ticket ticket = {0};
   struct mf_submit_cl cl = {0};
   g_kio_used = &g_kio;
   g_kio.queued_compute = true;
   const uint64_t start = completed;
   struct mfrp_pass *first = desktop_pass(&ticket, 21, 1);
   CHECK(rp_submit_render(first, &cl) && first->receipt && first->post_sync);
   CHECK(rp_submit_render(desktop_pass(&ticket, 22, 2), &cl));
   CHECK(completed == start && ticket.outstanding == 2 && marks[1] == 1 && marks[2] == 1);
   /* Different import of the first surface. The unrelated second job stays pending. */
   rp_wait_storage_locked(31, 0, false, 1);
   CHECK(completed == start + 1 && marks[1] == 2 && marks[2] == 1);
   struct mfrp_pass *next = desktop_pass(&ticket, 32, 2);
   CHECK(rp_wrap_buffer(next, &(struct mfcs_buffer){.handle=40, .surface_id=3}, true));
   /* The same surface under a second handle: the queue keeps the order of two GPU-only targets. */
   CHECK(rp_submit_render(next, &cl));
   CHECK(completed == start + 1 && marks[2] == 2 && ticket.outstanding == 2 && last_write == 40);
   CHECK(waited_handle == 40);   /* the geometry step may read a buffer, whoever wrote it */
   CHECK(rp_submit_render(desktop_pass(&ticket, 41, 3), &cl));
   CHECK(marks[2] == 2 && ticket.outstanding == 3);
   mfrp_wait_resource(32);
   CHECK(marks[2] == 4 && ticket.outstanding == 1);
   failed_receipt = completed + 1;
   mfrp_desktop_barrier();
   CHECK(marks[3] == 2 && invalid == 1 && !mfrp_finish(&ticket));
   CHECK(!ticket.outstanding && !in_flight_count && !g_kio.render_pending);
   reject_submit = true;
   struct mfrp_pass *bad = desktop_pass(&ticket, 42, 4);
   CHECK(!rp_submit_render(bad, &cl) && !bad->receipt && marks[4] == 2 && invalid == 2);
   rp_pass_free_locked(bad);
   reject_submit = false;
   g_kio.queued_compute = false;
   g_kio_used = NULL;
}

/* Which memory of an earlier pass makes the next one wait, with the production submit path. */
static void handover(void)
{
   enum { TARGET, TEXTURE, VERTEX_BUFFER, VERTEX_TEXTURE, CPU_SYNC };
   struct mf_submit_cl cl = {0};
   g_kio_used = &g_kio;
   g_kio.queued_compute = true;
   failed_receipt = 0;
   for (int use = TARGET; use <= CPU_SYNC; ++use) {
      struct mfrp_ticket ticket = {0};
      CHECK(rp_submit_render(desktop_pass(&ticket, 50, 5), &cl));
      struct mfrp_pass *next = desktop_pass(&ticket, use == TARGET ? 50 : 51, use == TARGET ? 5 : 6);
      struct mf_bo *bo = NULL;
      if (use == VERTEX_BUFFER)
         bo = rp_wrap_buffer(next, &(struct mfcs_buffer){ .handle = 50, .owned_bo = true }, true);
      else if (use != TARGET)
         bo = rp_wrap_ex(next, 50, 50 * 16384, 8192, use != CPU_SYNC, true, true);
      CHECK(use == TARGET || bo);
      if (use == VERTEX_TEXTURE) bo->binning = true;
      const unsigned before = waited_writers;
      CHECK(rp_submit_render(next, &cl));
      const bool waits = use >= VERTEX_BUFFER, binning = use == VERTEX_BUFFER || use == VERTEX_TEXTURE;
      CHECK(ticket.outstanding == (waits ? 1 : 2) && waited_writers - before == binning);
      mfrp_desktop_barrier();
      CHECK(mfrp_finish(&ticket) && !ticket.outstanding);
   }

   /* One vertex buffer, read by two passes: neither the second pass nor the CPU's next use waits. A pass
    * that writes it makes both wait. */
   for (int writes = 0; writes < 2; ++writes) {
      const struct mfcs_buffer vertices = { .handle = 60, .va = 60 * 16384, .owned_bo = true };
      struct mfrp_ticket ticket = {0};
      struct mfrp_pass *first = desktop_pass(&ticket, 50, 5), *second = desktop_pass(&ticket, 51, 6);
      CHECK(rp_wrap_buffer(first, &vertices, !writes) && rp_wrap_buffer(second, &vertices, true));
      CHECK(rp_submit_render(first, &cl));
      mfrp_wait_writes(60, 60 * 16384);
      CHECK(ticket.outstanding == !writes);
      CHECK(rp_submit_render(second, &cl) && ticket.outstanding == 2 - writes);
      mfrp_desktop_barrier();
      CHECK(mfrp_finish(&ticket));
   }

   /* A texture drawn by a queued pass: its copy is queued too, and a failed copy fails the pass. */
   for (int fail = 0; fail < 2; ++fail) {
      struct mfrp_ticket ticket = {0};
      CHECK(rp_submit_render(desktop_pass(&ticket, 50, 5), &cl));
      struct mfcs_texture t = { .handle = 50, .va = 50 * 16384, .width = 32, .height = 16, .pitch = 128,
                                .pixel_format = 70, .gpu_clean = 1, .owned_bo = 1 };
      struct mfrp_pass *next = desktop_pass(&ticket, 51, 6);
      char err[128];
      const unsigned direct = gpu.tfu_count, queued = queued_copies, checked = checked_copies;
      CHECK(rp_shadow(next, &t, fmt, err, sizeof(err)) && rp_copy_shadows(next, err, sizeof(err)));
      CHECK(gpu.tfu_count == direct && queued_copies == queued + 1 && ticket.outstanding == 1);
      CHECK(rp_submit_render(next, &cl) && ticket.outstanding == 2 && checked_copies == checked);
      copy_fails = fail;
      mfrp_desktop_barrier();
      CHECK(checked_copies == checked + 1 && mfrp_finish(&ticket) == (fail ? 0 : 1));
   }
   copy_fails = false;

   /* The compositor waits for a surface under any handle, and for no other pass. */
   for (int same = 0; same < 2; ++same) {
      struct mfrp_ticket ticket = {0};
      CHECK(rp_submit_render(desktop_pass(&ticket, 50, 5), &cl) && ticket.outstanding == 1);
      mfrp_wait_surface(99, same ? 5 : 6);
      CHECK(ticket.outstanding == !same);
      mfrp_desktop_barrier();
      CHECK(mfrp_finish(&ticket));
   }

   /* Every level of a mip chain is copied in the queue, and a failed copy of one fails the pass. */
   for (int fail = 0; fail < 2; ++fail) {
      struct mfrp_ticket ticket = {0};
      CHECK(rp_submit_render(desktop_pass(&ticket, 50, 5), &cl));
      struct mfcs_texture t = { .handle = 50, .va = 50 * 16384, .width = 32, .height = 16, .pitch = 128,
                                .pixel_format = 70, .gpu_clean = 1, .owned_bo = 1, .levels = 3,
                                .level_offset = { 0, 2048, 2560 }, .level_pitch = { 128, 64, 64 } };
      struct mfrp_pass *next = desktop_pass(&ticket, 51, 6);
      char err[128];
      const unsigned direct = gpu.tfu_count, queued = queued_copies, checked = checked_copies;
      CHECK(rp_shadow(next, &t, fmt, err, sizeof(err)) && rp_copy_shadows(next, err, sizeof(err)));
      CHECK(gpu.tfu_count == direct && queued_copies == queued + 3 && ticket.outstanding == 1);
      CHECK(rp_submit_render(next, &cl) && checked_copies == checked);
      copy_fails = fail;
      mfrp_desktop_barrier();
      CHECK(checked_copies == checked + 3 && mfrp_finish(&ticket) == (fail ? 0 : 1));
   }
   copy_fails = false;

   /* A copy outside the queue waits for the pass that draws its source. */
   struct mfrp_ticket ticket = {0};
   CHECK(rp_submit_render(desktop_pass(&ticket, 50, 5), &cl));
   struct mfcs_texture t = { .handle = 50, .va = 50 * 16384, .width = 32, .height = 16, .pitch = 128,
                             .pixel_format = 70, .gpu_clean = 1, .owned_bo = 1 };
   struct mfrp_pass *next = calloc(1, sizeof(*next));
   char err[128];
   const unsigned direct = gpu.tfu_count;
   CHECK(next && rp_shadow(next, &t, fmt, err, sizeof(err)) && rp_copy_shadows(next, err, sizeof(err)));
   CHECK(gpu.tfu_count == direct + 1 && ticket.outstanding == 0);
   rp_pass_free_locked(next);
   g_kio.queued_compute = false;
   g_kio_used = NULL;
   puts("PASS passes follow each other without a wait unless the CPU or the geometry step needs the memory");
}

static void joining(void)
{
   struct mfrp_pipeline p = {0};
   pthread_mutex_init(&p.lock, NULL);
   p.vs.read_only = p.fs.read_only = true;
   p.xlate = RP_X_DONE;
   CHECK(!mfrp_can_join(&p));
   p.qc_fixed_position = true;
   CHECK(mfrp_can_join(&p));
   p.fs.tex_mask = 8;
   CHECK(!mfrp_can_join(&p));
   p.fs.tex_mask = 0;
   p.vs.tex_mask = 1;
   CHECK(!mfrp_can_join(&p));
   p.vs.tex_mask = 0;
   p.fs.read_only = false;
   CHECK(!mfrp_can_join(&p));
   p.fs.read_only = true;
   p.xlate = RP_X_PENDING;
   CHECK(!mfrp_can_join(&p));
   pthread_mutex_destroy(&p.lock);
}

static const void *unmapped(void *ctx, uint32_t handle, uint32_t va, size_t *size)
{
   return NULL;
}

/* Exercise the uploaded geometry lookup and the actual RCL together. */
static void separated_triangles(void)
{
   float matrix[16] = { [0] = 1, [5] = 1, [10] = 1, [15] = 1 };
   float vertices[6][12] = {
      {-.98f,.98f,0,1}, {-.96f,.98f,0,1}, {-.98f,.96f,0,1},
      {.98f,-.98f,0,1}, {.96f,-.98f,0,1}, {.98f,-.96f,0,1}
   };
   uint16_t indices[] = {2,1,0,3,5,4};
   struct mf_bo vb = {.map = vertices, .size = sizeof vertices};
   struct mf_bo mb = {.map = matrix, .size = sizeof matrix};
   struct mf_bo ib = {.map = indices, .size = sizeof indices};
   const unsigned w = 1920, h = 1080;
   struct mf_bo *dst = mf_bo_create(&g_dev, w*h*4, "coverage");
   CHECK(dst);
   struct mf_rt_target rt = {.load = MF_LOAD_LOAD, .store = true};
   mf_surface_init_raster(&rt.surf, dst, 0, w, h, w*4, fmt);
   enum { LIST, TWO, UNKNOWN, SHORT, BAD_W, STRIP, CLEAR, CLIPPED, MIXED, FULL, MANY, TOO_MANY };
   for (unsigned mode = LIST; mode <= TOO_MANY; ++mode) {
      struct mfrp_pass *p = calloc(1, sizeof(*p));
      CHECK(p);
      p->width = w; p->height = h;
      p->nrt = p->samples = p->layers = p->njobs = 1;
      rt.load = mode == CLEAR ? MF_LOAD_CLEAR : MF_LOAD_LOAD;
      struct mf_job *j = &p->job;
      CHECK(mf_job_begin_targets(&g_dev, j, NULL, &rt, 1, w, h, 1));
      j->render_bbox_only = true;
      j->bb_x1 = w; j->bb_y1 = h;
      j->draw_count = mode == TWO || mode == UNKNOWN || mode == MIXED || mode == FULL ? 2 : 1;
      matrix[15] = mode == BAD_W ? 0 : 1;
      matrix[12] = mode == CLIPPED ? 1 : 0;
      p->qc[0] = (struct rp_qc_bounds){.vertex=&vb, .matrix=&mb, .index=&ib,
         .index_bytes=2, .n=mode == TWO ? 3 : 6, .strip=mode == STRIP,
         .vertex_bytes=mode == SHORT ? 80 : sizeof vertices};
      if (mode == TWO) {
         p->qc[1] = p->qc[0];
         p->qc[1].ioff = 3*sizeof(uint16_t);
      }
      if (mode == MANY || mode == TOO_MANY) {
         j->draw_count = RP_BOUND_DRAWS + (mode == TOO_MANY);
         for (unsigned i = 1; i < RP_BOUND_DRAWS; ++i) p->qc[i] = p->qc[0];
      }
      if (mode == CLIPPED) j->bb_x1 = 64;
      if (mode == MIXED || mode == FULL) {
         p->qc[1] = p->qc[0];
         p->qc[0] = (struct rp_qc_bounds){0};
         struct mf_draw draw = {.has_scissor=true, .sc_x0=960, .sc_y0=540, .sc_x1=962, .sc_y1=542};
         if (mode == FULL) draw.has_scissor = false;
         rp_record_clip(p, &p->qc[0], &draw);
      }
      mfrp_ws_bound_draws(p, unmapped, NULL);
      struct mf_submit_cl cmd;
      CHECK(mf_job_end(j, &cmd));
      if (mode == LIST || mode == TWO || mode == MIXED || mode == MANY) {
         CHECK(j->perf_st_emit == (mode == MIXED ? 3 : 2));
         CHECK(!j->store_bounds.x0 && !j->store_bounds.y0);
         CHECK(j->store_bounds.x1 == w && j->store_bounds.y1 == h);
      } else if (mode == CLIPPED) {
         CHECK(j->perf_st_emit == 1);
      } else {
         CHECK(j->perf_st_emit == j->perf_st_grid);
      }
      mf_job_destroy(j);
      free(p);
   }
   mf_bo_destroy(&g_dev, dst);
   puts("PASS disjoint triangle coverage and conservative render lists");
}

static void astc_mips(void)
{
   const struct mfcs_texture t = { .handle = src->handle, .va = src->offset,
      .width = 129, .height = 65, .pitch = 320, .pixel_format = 194, .levels = 4,
      .level_offset = { 0, 2880, 3392, 3520 }, .level_pitch = { 320, 128, 64, 64 } };
   CHECK(tex_byte_span(&t) == 3584);
   const struct fmt_desc *desc = fmt_lookup(t.pixel_format);
   enum mf_format sampled;
   bool wide;
   uint8_t swizzle[4];
   CHECK(desc && tmu_format(desc, &sampled, swizzle, &wide));
   CHECK(!wide && sampled == MF_FORMAT_ASTC_8X8_SRGB && mf_format_cpp(sampled) == 16);
   struct mfrp_pass *pass = calloc(1, sizeof(*pass));
   char err[128];
   CHECK(pass);
   const struct mf_surface *surface = rp_shadow(pass, &t, sampled, err, sizeof(err));
   CHECK(surface && surface->width == 129 && surface->height == 65);
   unsigned start = gpu.tfu_count;
   CHECK(rp_copy_shadows(pass, err, sizeof(err)) && gpu.tfu_count == start + 4);
   const unsigned blocks[] = { (9 << 16) | 17, (4 << 16) | 8, (2 << 16) | 4, (1 << 16) | 2 };
   for (unsigned l = 0; l < t.levels; ++l) {
      const struct mf_submit_tfu *copy = &gpu.tfu[start + l];
      CHECK(copy->iia == t.va + t.level_offset[l] && copy->ios == blocks[l]);
      CHECK(copy->iis == t.level_pitch[l] / 16);
   }
   rp_pass_free_locked(pass);
}

static void astc_formats(void)
{
   /* MTLPixelFormat order; 0 marks the two unused values */
   static const struct { uint8_t w, h; } blocks[] = {
      { 4, 4 }, { 5, 4 }, { 5, 5 }, { 6, 5 }, { 6, 6 }, { 0, 0 }, { 8, 5 }, { 8, 6 },
      { 8, 8 }, { 10, 5 }, { 10, 6 }, { 10, 8 }, { 10, 10 }, { 12, 10 }, { 12, 12 },
   };
   for (unsigned srgb = 0; srgb < 2; srgb++) {
      enum mf_format next = srgb ? MF_FORMAT_ASTC_4X4_SRGB : MF_FORMAT_ASTC_4X4;
      for (unsigned i = 0; i < 15; i++) {
         const uint32_t mtl = (srgb ? 186 : 204) + i;
         const struct fmt_desc *desc = fmt_lookup(mtl);
         CHECK(!desc == !blocks[i].w);
         if (!desc)
            continue;
         enum mf_format f;
         bool wide;
         uint8_t swizzle[4];
         uint32_t w, h;
         CHECK(tmu_format(desc, &f, swizzle, &wide) && !wide && f == next++);
         mf_format_block(f, &w, &h);
         CHECK(w == blocks[i].w && h == blocks[i].h && mf_format_cpp(f) == 16);
         /* 61 x 31 texels: rows and columns end in a partial block */
         const uint32_t bw = (61 + w - 1) / w, bh = (31 + h - 1) / h;
         const struct mfcs_texture t = { .handle = src->handle, .va = src->offset, .width = 61, .height = 31,
                                         .pitch = 256, .pixel_format = mtl, .levels = 1 };
         CHECK(tex_byte_span(&t) == 256 * bh);
         struct mfrp_pass *pass = calloc(1, sizeof(*pass));
         char err[128];
         CHECK(pass);
         const struct mf_surface *surface = rp_shadow(pass, &t, f, err, sizeof(err));
         CHECK(surface && surface->width == 61 && surface->height == 31);
         const unsigned start = gpu.tfu_count;
         CHECK(rp_copy_shadows(pass, err, sizeof(err)) && gpu.tfu_count == start + 1);
         CHECK(gpu.tfu[start].ios == ((bh << 16) | bw) && gpu.tfu[start].iis == 16);
         rp_pass_free_locked(pass);
      }
   }
   /* Levels from 2 on follow level 1 padded to a power of two in blocks, not in texels:
    * 37 texels are 7 blocks of 6, padded to 8, so level 2 has 4. */
   struct mf_miptree mt;
   CHECK(mf_miptree_layout(&mt, 75, 75, MF_FORMAT_ASTC_6X6, 3));
   CHECK(mt.slice[2].width == 18 && mt.slice[2].stride == 4 * 16);
}

int main(void)
{
   mf_offline_init(&gpu);
   CHECK(mf_device_init(&g_dev, &mf_offline_ops, &gpu));
   g_ok = true;
   separated_triangles();
   joining();
   // A render target sampled in a later pass must keep its packed channel order.
   for (unsigned pf = 90; pf <= 94; pf += 4) {
      bool ok, wide;
      uint8_t swizzle[4];
      enum mf_format sampled;
      enum mf_format target = rp_rt_format(pf, &ok);
      CHECK(ok && mf_format_cpp(target) == 4);
      CHECK((target == MF_FORMAT_RGB10A2_UNORM) == (pf == 90));
      const struct fmt_desc *desc = fmt_lookup(pf);
      CHECK(desc && desc->bpp == 4 && desc->has_alpha && tmu_inexact_format(desc));
      CHECK(tmu_format(desc, &sampled, swizzle, &wide) && !wide && sampled == target);
   }
   dependencies();
   readers();
   desktop();
   handover();
   src = mf_bo_create(&g_dev, 16384, "mip_test");
   CHECK(src);
   astc_mips();
   astc_formats();
   chain = (struct mfcs_texture){ .handle = src->handle, .va = src->offset,
      .width = 64, .height = 32, .pitch = 256, .pixel_format = 70, .gen = 1, .levels = 3,
      .level_offset = { 0, 8192, 10240 }, .level_pitch = { 256, 128, 64 } };
   // A texture first cached by compute is shared with the render path.
   // Evict the old image on a store through a different import, even
   // while the first reader still holds its own reference.
   struct mfcs_texture imported = chain;
   imported.levels = 1;
   imported.surface_id = 7;
   struct cs_shadow_ref pinned;
   char reason[128];
   CHECK(shadow_acquire_and_copy_locked(&imported, fmt, &pinned, reason, sizeof(reason)));
   CHECK(pinned.cache_ent && pinned.cache_ent->surface_id == 7);
   shadow_cache_invalidate_locked(999, 6);
   CHECK(g_shadow_cache_n == 1 && !pinned.cache_ent->evicted);
   shadow_cache_invalidate_locked(999, 7);
   CHECK(!g_shadow_cache_n && pinned.cache_ent->evicted && pinned.cache_ent->pins == 1);
   shadow_ref_release_locked(&pinned);
   copies(7);
   copies(0);
   // Reading the same raster image through an unmipped sampler must
   // neither allocate a second surface nor evict the full chain.
   struct mf_surface first = g_shadow_cache[0]->dst;
   struct mfcs_texture base = chain;
   base.levels = 1;
   char message[128];
   struct cs_shadow_ref view;
   unsigned initial = gpu.tfu_count;
   CHECK(shadow_acquire_and_copy_locked(&base, fmt, &view, message, sizeof(message)));
   CHECK(gpu.tfu_count == initial && g_shadow_cache_n == 1);
   CHECK(view.dst.levels == 1 && view.dst.bo == first.bo && view.dst.offset == first.offset);
   shadow_ref_release_locked(&view);
   write_level(2);
   base.gen = chain.gen;
   struct mfrp_pass *one = calloc(1, sizeof(*one));
   CHECK(one);
   const struct mf_surface *rt = rp_shadow(one, &base, fmt, message, sizeof(message));
   CHECK(rt && rt->levels == 1 && rt->bo == first.bo && rt->offset == first.offset);
   CHECK(rp_copy_shadows(one, message, sizeof(message)) && gpu.tfu_count == initial);
   rp_pass_free_locked(one);
   copies(4); // the level-0 viewer left level 2 dirty
   write_level(0);
   write_level(1);
   base.gen = chain.gen;
   CHECK(shadow_acquire_and_copy_locked(&base, fmt, &view, message, sizeof(message)));
   CHECK(view.dst.bo == first.bo && view.dst.levels == 1 && gpu.tfu_count == initial + 2);
   CHECK(gpu.tfu[initial + 1].iia == chain.va);
   shadow_ref_release_locked(&view);
   copies(2);
   write_level(1);
   copies(2);
   write_level(0);
   write_level(2);
   copies(5);
   struct cs_shadow_ref cs;
   char err[128];
   struct mf_bo *old = g_shadow_cache[0]->dst.bo;
   write_level(1);
   unsigned start = gpu.tfu_count;
   CHECK(shadow_acquire_and_copy_locked(&chain, fmt, &cs, err, sizeof(err)));
   CHECK(cs.dst.bo == old && gpu.tfu_count == start + 1);
   CHECK(gpu.tfu[start].iia == chain.va + chain.level_offset[1]);
   shadow_ref_release_locked(&cs);
   copies(0);
   ++chain.gen; /* an unrelated write precedes a known mip store */
   write_level(2);
   copies(7);
   chain.level_offset[2] += 256;
   write_level(1);
   copies(7);
   write_level(0);
   rp_pass_free_locked(sample()); /* abort before any copies */
   copies(7);
   struct mfrp_pass *reader = sample();
   write_level(1);
   copies(7); /* the pinned copy must not be modified */
   rp_pass_free_locked(reader);
   shadow_cache_clear_locked();
   mf_bo_destroy(&g_dev, src);
   mf_device_finish(&g_dev);
   puts("PASS queue dependencies, shared readers, writers, failure, mip transfers, aliases and abort");
   return 0;
}

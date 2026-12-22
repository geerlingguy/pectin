/* The compositor and the AIR renderer together, against a simulated kernel: passes join the compositor's open job.
 * Every job is decoded when it is submitted, and again when somebody waits for it: until then the GPU may still read
 * its memory. */
#include <IOKit/IOKitLib.h>
#include <mach/mach.h>
#include "mfcs.c"
#include "mfws.h"
#include "../../drivers/gpu/jobs.h"

int mfws_init_backend(const struct mf_backend_ops *ops, void *backend, const char *log_path, const char *cache_dir);

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)
enum { W = 1280, H = 720, MAX_BOS = 2048, MAX_JOBS = 512 };

static struct mf_bo store[MAX_BOS];
static struct mf_bo *bos[MAX_BOS];
static uint32_t nbos, next_va = 0x100000;
static struct { struct mf_submit_cl s; struct mf_cl_stats st; } jobs[MAX_JOBS];
static uint32_t njobs;              /* render jobs */
static uint64_t last, completed;    /* queue numbers; every render job and copy takes one */
static uint64_t seq_of[MAX_JOBS];
static char order[4096];            /* R render, T copy */
static int refuse;                  /* the kernel refuses the next render job */

static void
decode(uint32_t j)
{
   CHECK(!mf_validate_submit(&g_dev, &jobs[j].s, bos, nbos, &jobs[j].st, stdout));
}

kern_return_t
IOConnectCallScalarMethod(mach_port_t conn, uint32_t method, const uint64_t *in, uint32_t nin, uint64_t *out,
                          uint32_t *nout)
{
   if (method == PECTIN_CREATE_BUFFER) {
      CHECK(nbos < MAX_BOS);
      struct mf_bo *b = &store[nbos];
      const uint32_t size = ((uint32_t)in[0] + 0xfffu) & ~0xfffu;
      *b = (struct mf_bo){ .handle = nbos + 1, .offset = next_va, .size = size, .map = calloc(1, size) };
      bos[nbos++] = b;
      next_va += size + 0x10000;
      out[0] = b->handle;
      out[1] = b->offset;
      out[2] = size;
      *nout = 3;
   } else if (method == PECTIN_WAIT_SEQNO) {
      CHECK(in[0] && in[0] <= last);
      for (uint32_t j = 0; j < njobs; j++)
         if (seq_of[j] > completed && seq_of[j] <= in[0])
            decode(j);
      if (in[0] > completed)
         completed = in[0];
      out[0] = completed;
      out[2] = 0;
   }
   return KERN_SUCCESS;
}

kern_return_t
IOConnectMapMemory64(io_connect_t conn, uint32_t type, task_port_t task, mach_vm_address_t *addr,
                     mach_vm_size_t *size, IOOptionBits options)
{
   *addr = (mach_vm_address_t)(uintptr_t)store[type - 1].map;
   *size = store[type - 1].size;
   return KERN_SUCCESS;
}

kern_return_t
IOConnectUnmapMemory64(io_connect_t conn, uint32_t type, task_port_t task, mach_vm_address_t addr)
{
   return KERN_SUCCESS;
}

kern_return_t
IOConnectCallMethod(mach_port_t conn, uint32_t method, const uint64_t *in, uint32_t nin, const void *data, size_t bytes,
                    uint64_t *out, uint32_t *nout, void *odata, size_t *obytes)
{
   const size_t n = strlen(order);
   CHECK(n + 1 < sizeof(order));
   if (method == PECTIN_SUBMIT_TFU2) {
      order[n] = 'T';
      out[0] = ++last;
      return KERN_SUCCESS;
   }
   CHECK(method == PECTIN_SUBMIT_CL2 && bytes == sizeof(PectinQueuedCl) && njobs < MAX_JOBS);
   if (refuse && refuse--)
      return kIOReturnIOError;
   const PectinQueuedCl *q = data;
   struct mf_submit_cl *s = &jobs[njobs].s;
   *s = (struct mf_submit_cl){ .bcl_start = q->cl.bcl_start, .bcl_end = q->cl.bcl_end, .rcl_start = q->cl.rcl_start,
                               .rcl_end = q->cl.rcl_end, .qma = q->cl.qma, .qms = q->cl.qms, .qts = q->cl.qts,
                               .bo_handle_count = q->bo_count };
   memcpy(s->bo_handles, q->bo_handles, sizeof(s->bo_handles));
   decode(njobs);
   /* every buffer is listed once */
   for (uint32_t i = 0; i < q->bo_count; i++)
      for (uint32_t k = 0; k < i; k++)
         CHECK(q->bo_handles[i] != q->bo_handles[k]);
   order[n] = 'R';
   seq_of[njobs++] = out[0] = ++last;
   return KERN_SUCCESS;
}

static struct mfrp_pipeline *pipeline;
static struct mfrp_ticket ticket;
static struct mfws_surface A, B, scan, S, S2;

static struct mfws_surface
image(const char *name, uint32_t w, uint32_t h)
{
   struct mf_bo *bo = mf_bo_create(&g_dev, w * h * 4, name);
   CHECK(bo);
   return (struct mfws_surface){ .handle = bo->handle, .va = bo->offset, .width = w, .height = h, .pitch = w * 4,
                                 .len = w * h * 4, .bpp = 4, .gpu_clean = 1, .no_post_sync = 1 };
}

static struct mfws_surface target(const char *name) { return image(name, W, H); }

static float at_u, at_v;   /* the texel that the next pictures start at */

/* the compositor draws a rectangle, with an image if there is one */
static void
picture(const struct mfws_surface *dst, const struct mfws_surface *tex)
{
   struct mfws_vertex v[4];
   memset(v, 0, sizeof(v));
   for (int i = 0; i < 4; i++) {
      v[i].x = i & 1 ? 40 : 8;
      v[i].y = i & 2 ? 40 : 8;
      v[i].u0 = at_u + v[i].x;
      v[i].v0 = at_v + v[i].y;
      v[i].r = v[i].g = v[i].b = v[i].a = 1;
   }
   struct mfws_draw d;
   memset(&d, 0, sizeof(d));
   d.dst = *dst; d.fs = tex ? MFWS_FS_TEX : MFWS_FS_COLOR; d.clip_x1 = dst->width; d.clip_y1 = dst->height;
   d.verts = v; d.count = 4; d.strip = 1;
   if (tex)
      d.tex[0] = *tex;
   CHECK(mfws_draw(1, &d));
}

static void rect(const struct mfws_surface *dst) { picture(dst, NULL); }

/* the next jobs, in this order: target and draws */
static void
expect(uint32_t *at, const struct mfws_surface *dst, uint32_t draws)
{
   CHECK(*at < njobs && jobs[*at].st.store_addr[0] == dst->va && jobs[*at].st.draws == draws);
   ++*at;
}

static bool on_the_side;   /* mfws_submit_before was called instead */

static struct mfrp_pass *
begin(const struct mfws_surface *dst, bool share)
{
   char err[256] = "";
   if (share)
      mfws_submit_others(dst);
   else if (!on_the_side)
      mfws_submit();
   struct mfrp_pass_desc pd;
   memset(&pd, 0, sizeof(pd));
   pd.width = dst->width;
   pd.height = dst->height;
   pd.color[0] = (struct mfrp_attachment){ .pixel_format = 80, .handle = dst->handle, .va = dst->va, .width = dst->width,
                                           .height = dst->height, .pitch = dst->pitch, .load = 1, .store = 1, .gpu_clean = 1,
                                           .no_post_sync = 1 };
   struct mfrp_pass *ps = mfrp_pass_begin(&pd, err, sizeof(err));
   CHECK(ps);
   if (share)
      mfrp_pass_share(ps, dst);
   mfrp_enqueue(ps, &ticket);
   static const float verts[3][5] = { { 0, 0, 0, 1 }, { 1, 0, 0, 1 }, { 0, 1, 0, 1 } };
   struct mfrp_draw_state st;
   memset(&st, 0, sizeof(st));
   st.pipeline = pipeline;
   st.viewport[2] = dst->width;
   st.viewport[3] = dst->height;
   st.viewport[5] = 1;
   st.has_scissor = true;
   st.scissor[0] = dst->width > 600 ? 600 : 0;
   st.scissor[1] = dst->width > 600 ? 300 : 0;
   st.scissor[2] = st.scissor[3] = 50;
   st.vs.buffers[0] = (struct mfcs_buffer){ .bytes = verts, .bytes_len = sizeof(verts) };
   const struct mfrp_draw dr = { .primitive = 3, .vertex_count = 3, .instance_count = 1 };
   CHECK(mfrp_draw(ps, &st, &dr, err, sizeof(err)));
   return ps;
}

static void
end(struct mfrp_pass *ps)
{
   char err[256] = "";
   uint64_t us;
   CHECK(mfrp_pass_end(ps, &us, err, sizeof(err)));
}

static void pass(const struct mfws_surface *dst, bool share) { end(begin(dst, share)); }

static void
settled(uint32_t expected)
{
   CHECK(njobs == expected && !in_flight_count && !__atomic_load_n(&ticket.outstanding, __ATOMIC_RELAXED));
}

int
main(void)
{
   setprogname("WindowServer");
   struct mf_iokit a = { .conn = 1, .borrowed = true, .has_v2 = true, .queued_compute = true, .wait_timeout_us = 1000 };
   a.info = (PectinGpuInfo){ .core_ident0 = (7u << 24) | 0x443356u, .core_ident1 = (2u << 28) | (4u << 8) | (4u << 4) | 1u,
                             .hub_ident3 = 7u << 8, .ver = 71, .total_qpus = 16 };
   struct mf_iokit b = a;
   char err[512] = "";
   static uint8_t code[16384];
   FILE *f = fopen("clip.bc", "rb");
   CHECK(f);
   const size_t n = fread(code, 1, sizeof(code), f);
   fclose(f);
   CHECK(mfcs_init_backend(&mf_iokit_ops, &a) && mfws_init_backend(&mf_iokit_ops, &b, NULL, NULL));
   const struct mfrp_pipeline_desc d = {
      .vs_bitcode = code, .vs_size = n, .vs_name = "clip_vertex", .fs_bitcode = code, .fs_size = n,
      .fs_name = "clip_fragment", .color[0] = { .pixel_format = 80, .write_mask = 15 }, .rasterization_enabled = 1,
      .sample_count = 1, .has_vertex_desc = 1, .layout[0] = { .stride = 20, .step_function = 1, .step_rate = 1 },
      .attr[0] = { .format = 31 }, .attr[1] = { .format = 13, .offset = 16 } };
   pipeline = mfrp_pipeline_create(&d, err, sizeof(err));
   CHECK(pipeline);
   mfrp_set_shared_jobs((int (*)(const void *, struct mf_job *, uint64_t *))mfws_call, mfws_submit);
   A = target("A");
   B = target("B");
   scan = target("scanout");
   uint32_t at = 0;

   /* compositor, pass, pass, compositor: one job, in that order */
   rect(&A);
   pass(&A, true);
   pass(&A, true);
   rect(&A);
   CHECK(njobs == at && in_flight_count == 2 && ticket.outstanding == 2);
   mfws_flush();
   CHECK(mfrp_finish(&ticket));
   settled(++at);
   const struct mf_cl_stats *st = &jobs[at - 1].st;
   CHECK(st->draws == 4 && st->called == 6 && st->loads == 1 && st->stores == 1 && st->store_addr[0] == A.va);
   const uint32_t tiles = st->supertiles;
   CHECK(tiles > 1 && tiles < 100);

   /* a pass alone; whoever waits for it sends it off */
   pass(&A, true);
   CHECK(njobs == at);
   CHECK(mfrp_finish(&ticket));
   settled(++at);
   CHECK(jobs[at - 1].st.draws == 1 && jobs[at - 1].st.called == 1);
   pass(&A, true);
   mfrp_wait_resource(A.handle);
   settled(++at);

   /* another surface: its job comes after the open one */
   rect(&A);
   pass(&A, true);
   pass(&B, true);
   CHECK(njobs == at + 1);
   rect(&A);
   CHECK(njobs == at + 2);
   mfws_flush();
   CHECK(mfrp_finish(&ticket));
   at += 3;
   settled(at);
   CHECK(jobs[at - 3].st.store_addr[0] == A.va && jobs[at - 3].st.draws == 2);
   CHECK(jobs[at - 2].st.store_addr[0] == B.va && jobs[at - 1].st.store_addr[0] == A.va);

   /* small images drawn on the side come first, and the large target stays one job */
   S = image("small", 64, 64);
   S2 = image("small 2", 64, 64);
   rect(&A);
   rect(&S);
   picture(&S2, &S);
   picture(&A, &S2);
   rect(&S);
   CHECK(njobs == at + 2);
   rect(&A);
   mfws_flush();
   expect(&at, &S, 1);
   expect(&at, &S2, 1);
   expect(&at, &S, 1);
   expect(&at, &A, 3);
   settled(at);

   /* not when the large job has read the small image, or the small one reads the large target */
   picture(&A, &S);
   rect(&S);
   picture(&A, &S);
   picture(&S2, &A);
   rect(&A);
   mfws_flush();
   expect(&at, &A, 1);
   expect(&at, &S, 1);
   expect(&at, &A, 1);
   expect(&at, &S2, 1);
   expect(&at, &A, 1);
   settled(at);

   /* it may read parts of the large target that the open job has not drawn on */
   rect(&A);
   pass(&A, true);   /* 600, 300, 50 x 50 */
   at_u = 900; at_v = 500;
   picture(&S2, &A);
   picture(&S, &A);
   at_u = 550; at_v = 280;
   picture(&S, &A);
   at_u = at_v = 0;
   rect(&A);
   mfws_flush();
   CHECK(mfrp_finish(&ticket));
   expect(&at, &S2, 1);
   expect(&at, &S, 1);
   expect(&at, &A, 2);
   expect(&at, &S, 1);
   expect(&at, &A, 1);
   settled(at);

   /* the same while the large job already waits */
   rect(&A);
   rect(&S);
   picture(&S2, &A);
   rect(&A);
   mfws_flush();
   expect(&at, &S, 1);
   expect(&at, &A, 1);
   expect(&at, &S2, 1);
   expect(&at, &A, 1);
   settled(at);

   /* an IOSurface under a second handle */
   struct mfws_surface alias = image("alias", 64, 64);
   alias.surface_id = S.surface_id = 7;
   picture(&A, &S);
   rect(&alias);
   rect(&A);
   mfws_flush();
   expect(&at, &A, 1);
   expect(&at, &alias, 1);
   expect(&at, &A, 1);
   settled(at);
   S.surface_id = 0;

   /* a clear on the side, and one of the large target */
   const float clear[4] = { 0, 0, 0, 1 };
   rect(&A);
   CHECK(mfws_clear(1, &S, clear));
   rect(&S);
   rect(&A);
   CHECK(mfws_clear(1, &A, clear));
   rect(&A);
   mfws_flush();
   expect(&at, &S, 1);
   expect(&at, &A, 2);
   expect(&at, &A, 1);
   settled(at);

   /* a pass on a small image leaves the large job open unless it depends on it */
   const struct mfws_ref large = { A.handle, 0 }, small = { S.handle, 0 }, other = { S2.handle, 0 };
   rect(&A);
   mfws_submit_before(small, 64 * 64, &other, 1);
   CHECK(njobs == at);
   on_the_side = true;
   pass(&S, false);
   on_the_side = false;
   expect(&at, &S, 1);
   pass(&A, true);
   picture(&A, &S);
   CHECK(njobs == at);
   mfws_submit_before(small, 64 * 64, &other, 1);
   expect(&at, &A, 3);
   rect(&A);
   mfws_submit_before(small, 64 * 64, &other, 1);
   CHECK(njobs == at);
   mfws_submit_before(small, 64 * 64, &large, 1);
   expect(&at, &A, 1);
   CHECK(mfrp_finish(&ticket));
   mfws_flush();
   settled(at);

   /* the same picture again is not drawn: same input, and nobody else wrote the image */
   uint64_t gen = 100;
   uint32_t texels[16 * 16];
   memset(texels, 0x55, sizeof(texels));
   struct mfws_surface label = image("label", 90, 28);
   const struct mfws_surface text = { .width = 16, .height = 16, .pitch = 64, .len = sizeof(texels), .bpp = 4, .cpu = texels };
   for (int i = 0; i < 9; i++) {
      if (i == 3)
         texels[40] ^= 1;      /* another text */
      if (i == 5)
         gen++;                /* another writer */
      if (i == 7)
         at_u = 1;             /* another place */
      label.gen = gen;
      CHECK(mfws_clear(1, &label, clear));
      mfws_wrote(label.handle, ++gen);
      label.gen = gen;
      if (i & 1)
         rect(&S2);            /* the clear waits meanwhile */
      picture(&label, &text);
      mfws_wrote(label.handle, ++gen);
      picture(&A, &label);
      mfws_flush();
      if (i & 1)
         expect(&at, &S2, 1);
      if (i == 0 || i == 3 || i == 5 || i == 7)
         expect(&at, &label, 1);
      expect(&at, &A, 1);
      settled(at);
   }
   at_u = 0;
   /* not without knowing its generation */
   CHECK(mfws_clear(1, &label, clear));
   picture(&label, &text);
   mfws_flush();
   expect(&at, &label, 1);

   /* more small jobs than there are slots */
   rect(&A);
   for (int i = 0; i < 60; i++)
      rect(i & 1 ? &S : &S2);
   rect(&A);
   mfws_flush();
   for (int i = 0; i < 60; i++)
      expect(&at, i & 1 ? &S : &S2, 1);
   expect(&at, &A, 2);
   settled(at);

   /* a failure on the side is reported to the passes of the large job */
   rect(&A);
   pass(&A, true);
   refuse = 1;
   rect(&S);
   mfws_flush();
   CHECK(!mfrp_finish(&ticket));
   ticket.failed = 0;
   at = njobs;
   settled(at);

   /* a pass that does not share keeps its place */
   rect(&A);
   pass(&A, false);
   rect(&A);
   mfws_flush();
   CHECK(mfrp_finish(&ticket));
   at += 3;
   settled(at);
   CHECK(!jobs[at - 2].st.called && jobs[at - 2].st.draws == 1);

   /* one that cannot share after all follows the open job */
   rect(&A);
   struct mfrp_pass *ps = begin(&A, true);
   ps->writes_memory = true;
   end(ps);
   CHECK(njobs == at + 2 && jobs[at].st.draws == 1 && !jobs[at + 1].st.called);
   CHECK(mfrp_finish(&ticket));
   at += 2;
   settled(at);

   /* the compositor's job is sent off while a pass is being recorded */
   rect(&A);
   ps = begin(&A, true);
   mfws_flush();
   end(ps);
   rect(&A);
   mfws_flush();
   CHECK(mfrp_finish(&ticket));
   at += 2;
   settled(at);
   CHECK(jobs[at - 2].st.draws == 1 && jobs[at - 1].st.draws == 2 && jobs[at - 1].st.called == 1);

   /* more passes than one job, or the pass pools, can hold */
   for (int i = 0; i < 40; i++)
      pass(&A, true);
   mfws_flush();
   CHECK(mfrp_finish(&ticket));
   uint32_t draws = 0;
   const uint32_t first = at;
   for (; at < njobs; at++)
      draws += jobs[at].st.draws;
   settled(at);
   CHECK(draws == 40 && at - first >= 4 && at - first < 20);

   /* the display copy joins the job although a pass drew last */
   mfws_onepass_pair(&A, &scan);
   int damage[1][4] = { { 600, 300, 650, 350 } };
   rect(&A);
   pass(&A, true);
   CHECK(mfws_onepass(&A, scan.handle, damage, 1));
   pass(&A, true);
   mfws_flush();
   CHECK(mfrp_finish(&ticket));
   at += 2;
   settled(at);
   CHECK(jobs[at - 2].st.stores == 2 && jobs[at - 2].st.store_addr[1] == scan.va && jobs[at - 1].st.stores == 1);
   mfws_onepass_forget(scan.handle);

   /* a waiting pass samples a texture copy; refilling it comes after that pass */
   struct mf_bo *src = mf_bo_create(&g_dev, 256 * 64, "texture"), *dst = mf_bo_create(&g_dev, 65536, "copy");
   CHECK(src && dst);
   src->no_sync = dst->no_sync = true;
   struct rp_shadow copy = { .handle = src->handle, .pitch = 256, .width = 64, .height = 64, .mtl = 80, .levels = 1 };
   mf_surface_init_raster(&copy.src, src, 0, 64, 64, 256, MF_FORMAT_BGRA8_UNORM);
   mf_surface_init_uif(&copy.dst, dst, 0, 64, 64, MF_FORMAT_BGRA8_UNORM);
   struct mfrp_pass *reader = begin(&A, true);
   reader->shadow[0] = copy;
   reader->nshadow = reader->nshadow_copied = 1;
   end(reader);
   memset(order, 0, sizeof(order));
   ps = begin(&A, true);
   ps->shadow[0] = copy;
   ps->shadow[0].needs_copy = true;
   ps->nshadow = 1;
   CHECK(rp_copy_shadows(ps, err, sizeof(err)));
   CHECK(!strcmp(order, "RT") && reader->receipt);
   reader->nshadow = reader->nshadow_copied = ps->nshadow = ps->nshadow_copied = 0;
   end(ps);
   CHECK(mfrp_finish(&ticket));
   at += 2;
   settled(at);

   /* a refused job reports failure to its passes, and the next one works */
   refuse = 1;
   rect(&A);
   pass(&A, true);
   mfws_flush();
   CHECK(!mfrp_finish(&ticket));
   settled(at);
   ticket.failed = 0;
   rect(&A);
   pass(&A, true);
   mfws_flush();
   CHECK(mfrp_finish(&ticket));
   settled(++at);
   printf("PASS shared jobs: order, waits, small images on the side, repeated pictures, full jobs, display copy, texture copies and failures (%u jobs)\n", njobs);
   return 0;
}

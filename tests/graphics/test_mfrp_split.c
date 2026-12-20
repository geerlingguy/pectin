/* test_mfrp_split.c - a render pass whose draws reference more BOs than one
 * V3D job takes (MF_MAX_JOB_BOS) runs as several jobs, offline.
 *
 * Usage: test_mfrp_split CASEDIR N OUTDIR
 *   CASEDIR/pNNN.txt + pNNN_vs_*.bc + pNNN_fs_*.bc as test_mfcs --rp reads
 *   them; case N is drawn 48 times into a 64x64 colour target with a Stencil8
 *   attachment, every draw binding its own buffers (distinct BOs) and the
 *   same four textures. Each
 *   submitted job is validated (command_decoder.c) and dumped as CLIF to OUTDIR;
 *   the first job must clear and store depth/stencil, later ones load it, and
 *   every job but the first loads the colour target.
 *
 * Usage: test_mfrp_split --layered LAYDIR OUTDIR   (2r2)
 *   LAYDIR: lay_capture's output (lay_vs.bc, lay_fs.bc); 96 draws of 3 instances
 *   into the 3 layers of a 64x64 RGBA8 2D array with a Depth32Float attachment,
 *   every draw with its own vertex buffer. Every job renders each layer from its
 *   own tile lists: the first clears depth and stores it for each layer, later
 *   ones load colour and depth for each layer, each at its layer's offset. */
#include "../../graphics/compiler/mfcs.c"
#include "mfv3d_offline.h"

static int failures;
#define CHECK(c, ...)                                                       \
   do {                                                                     \
      if (!(c)) {                                                           \
         failures++;                                                        \
         fprintf(stderr, "FAIL %s:%d: ", __FILE__, __LINE__);               \
         fprintf(stderr, __VA_ARGS__);                                      \
         fprintf(stderr, "\n");                                             \
      }                                                                     \
   } while (0)

static void *
slurp(const char *path, size_t *size)
{
   FILE *f = fopen(path, "rb");
   if (!f)
      return NULL;
   fseek(f, 0, SEEK_END);
   *size = (size_t)ftell(f);
   fseek(f, 0, SEEK_SET);
   void *p = malloc(*size);
   if (p && fread(p, 1, *size, f) != *size) {
      free(p);
      p = NULL;
   }
   fclose(f);
   return p;
}

static unsigned
count_in(const char *path, const char *needle)
{
   size_t n;
   char *s = slurp(path, &n);
   if (!s)
      return 0;
   s = realloc(s, n + 1);
   s[n] = 0;
   unsigned c = 0;
   for (char *p = strstr(s, needle); p; p = strstr(p + 1, needle))
      c++;
   free(s);
   return c;
}

/* Each job is checked when it is submitted, while its BOs (pool control
 * lists, texture copies) still hold what it runs. */
static struct mf_offline off;
static const char *g_outdir;
static unsigned g_jobs, g_errors[64], g_draws[64], g_bos[64], g_zs_load[64], g_zs_store[64], g_rt_load[64];
static const char *g_zs_load_s = "Buffer to Load: 10", *g_zs_store_s = "Buffer to Store: 10";

static bool
checked_submit_cl(void *ctx, const struct mf_submit_cl *s)
{
   const unsigned j = g_jobs++;
   char path[1024];
   if (j < 64) {
      struct mf_cl_stats cst;
      snprintf(path, sizeof(path), "%s/job%u_validate.txt", g_outdir, j);
      FILE *vl = fopen(path, "w");
      g_errors[j] = mf_validate_submit(&g_dev, s, off.bos, off.bo_count, &cst, vl);
      fclose(vl);
      g_draws[j] = cst.draws;
      g_bos[j] = s->bo_handle_count;
      snprintf(path, sizeof(path), "%s/job%u.clif", g_outdir, j);
      FILE *cf = fopen(path, "w");
      mf_clif_dump(&g_dev, s, off.bos, off.bo_count, cf, true);
      fclose(cf);
      g_zs_load[j] = count_in(path, g_zs_load_s);
      g_zs_store[j] = count_in(path, g_zs_store_s);
      g_rt_load[j] = count_in(path, "Buffer to Load: 0 ");
   }
   return mf_offline_ops.submit_cl(ctx, s);
}

static int
layered(const char *dir, const char *outdir)
{
   g_outdir = outdir;
   g_zs_load_s = "Buffer to Load: 9 ";
   g_zs_store_s = "Buffer to Store: 9 ";
   mf_offline_init(&off);
   static struct mf_backend_ops ops;
   ops = mf_offline_ops;
   ops.submit_cl = checked_submit_cl;
   if (!mfcs_init_backend(&ops, &off)) {
      fprintf(stderr, "offline back end failed\n");
      return 1;
   }
   char path[1024], err[512] = "";
   size_t vn = 0, fn = 0;
   snprintf(path, sizeof(path), "%s/lay_vs.bc", dir);
   void *vbc = slurp(path, &vn);
   snprintf(path, sizeof(path), "%s/lay_fs.bc", dir);
   void *fbc = slurp(path, &fn);
   struct mfrp_pipeline_desc d;
   memset(&d, 0, sizeof(d));
   d.rasterization_enabled = 1;
   d.sample_count = 1;
   d.vs_bitcode = vbc; d.vs_size = vn; d.vs_name = "lay_vs";
   d.fs_bitcode = fbc; d.fs_size = fn; d.fs_name = "lay_fs";
   d.color[0] = (struct mfrp_color_desc){ .pixel_format = 70, .write_mask = 15 };
   d.depth_format = 252;
   struct mfrp_pipeline *p = vbc && fbc ? mfrp_pipeline_create(&d, err, sizeof(err)) : NULL;
   CHECK(p, "pipeline lay_vs + lay_fs: %s", err);
   if (!p)
      return 1;
   const uint32_t L = 3, lstride = 64 * 64 * 4;
   struct mf_bo *rt = mf_bo_create(&g_dev, lstride * L, "rt layers");
   struct mfrp_pass_desc pd;
   memset(&pd, 0, sizeof(pd));
   pd.width = pd.height = 64;
   pd.layers = L;
   pd.color[0] = (struct mfrp_attachment){ .pixel_format = 70, .handle = rt->handle, .va = rt->offset, .width = 64,
                                           .height = 64, .pitch = 64 * 4, .load = 2, .store = 1,
                                           .layer_stride = lstride };
   pd.depth = (struct mfrp_attachment){ .pixel_format = 252, .load = 2, .clear = { 1.0 } };
   struct mfrp_pass *ps = mfrp_pass_begin(&pd, err, sizeof(err));
   CHECK(ps, "pass: %s", err);
   if (!ps)
      return 1;
   const unsigned draws = 96;
   unsigned drawn = 0;
   for (unsigned k = 0; k < draws; k++) {
      struct mfrp_draw_state st;
      memset(&st, 0, sizeof(st));
      st.pipeline = p;
      st.viewport[2] = st.viewport[3] = 64;
      st.viewport[5] = 1;
      st.depth_compare = 1;
      st.depth_write = 1;
      struct mf_bo *bo = mf_bo_create(&g_dev, 4096, "client buffer");
      st.vs.buffers[0] = (struct mfcs_buffer){ .handle = bo->handle, .va = bo->offset, .size = 4096 };
      struct mfrp_draw dr = { .primitive = 3, .vertex_count = 3, .instance_count = L };
      if (!mfrp_draw(ps, &st, &dr, err, sizeof(err))) {
         CHECK(0, "draw %u: %s", k, err);
         break;
      }
      drawn++;
   }
   const unsigned jobs = ps->njobs;
   const uint32_t zs_stride = ps->zs[0].layer_stride;
   uint64_t us;
   CHECK(mfrp_pass_end(ps, &us, err, sizeof(err)), "pass end: %s", err);
   printf("layered: %u draws in %u jobs, depth carried %u bytes per layer; %u CL submissions\n", drawn, jobs,
          zs_stride, off.cl_count);
   CHECK(drawn == draws, "all draws encoded");
   CHECK(jobs >= 2 && off.cl_count == jobs && zs_stride, "the pass must run as several jobs (%u jobs, %u submissions)",
         jobs, off.cl_count);
   unsigned total = 0;
   for (unsigned j = 0; j < g_jobs && j < 64; j++) {
      printf("job %u: %u BOs, %u draws, %u validation errors, colour loads %u, Z loads %u, Z stores %u\n", j, g_bos[j],
             g_draws[j], g_errors[j], g_rt_load[j], g_zs_load[j], g_zs_store[j]);
      total += g_draws[j];
      CHECK(g_errors[j] == 0, "job %u validates (see %s/job%u_validate.txt)", j, outdir, j);
      CHECK(j == 0 ? !g_zs_load[j] && !g_rt_load[j] : g_zs_load[j] == L && g_rt_load[j] == L,
            "job %u: colour and depth %s for each layer", j, j ? "loaded" : "cleared, not loaded");
      CHECK(j + 1 < g_jobs ? g_zs_store[j] == L : !g_zs_store[j], "job %u: depth %s", j,
            j + 1 < g_jobs ? "stored for each layer" : "not stored (transient)");
   }
   CHECK(total == drawn, "%u of %u draws in the submitted jobs", total, drawn);
   mfrp_pipeline_destroy(p);
   printf("%s: %d failure(s)\n", failures ? "FAILED" : "PASSED", failures);
   return failures ? 1 : 0;
}

int
main(int argc, char **argv)
{
   if (argc == 4 && !strcmp(argv[1], "--layered"))
      return layered(argv[2], argv[3]);
   if (argc < 4) {
      fprintf(stderr, "usage: test_mfrp_split CASEDIR N OUTDIR | --layered LAYDIR OUTDIR\n");
      return 2;
   }
   const char *dir = argv[1], *outdir = argv[3];
   const unsigned ci = (unsigned)atoi(argv[2]);
   g_outdir = outdir;
   mf_offline_init(&off);
   static struct mf_backend_ops ops;
   ops = mf_offline_ops;
   ops.submit_cl = checked_submit_cl;
   if (!mfcs_init_backend(&ops, &off)) {
      fprintf(stderr, "offline back end failed\n");
      return 1;
   }
   char path[1024], line[512], vname[160] = "", fname[160] = "";
   snprintf(path, sizeof(path), "%s/p%03u.txt", dir, ci);
   FILE *f = fopen(path, "r");
   if (!f) {
      fprintf(stderr, "cannot read %s\n", path);
      return 1;
   }
   struct mfrp_pipeline_desc d;
   memset(&d, 0, sizeof(d));
   d.rasterization_enabled = 1;
   d.sample_count = 1;
   while (fgets(line, sizeof(line), f)) {
      unsigned c, fmt, bl, s0, d0, o0, s1, d1, o1, mask;
      if (sscanf(line, "vertex %159s", vname) == 1 || sscanf(line, "fragment %159s", fname) == 1)
         continue;
      if (sscanf(line, "color%u fmt %u blend %u rgb %u %u op %u a %u %u op %u mask %u", &c, &fmt, &bl, &s0, &d0,
                 &o0, &s1, &d1, &o1, &mask) == 10 && c == 0) {
         /* colour 0 only: one 64x64 RGBA16F target */
         d.color[0] = (struct mfrp_color_desc){ .pixel_format = 115, .blend = bl, .src_rgb = s0, .dst_rgb = d0,
                                                .op_rgb = o0, .src_a = s1, .dst_a = d1, .op_a = o1,
                                                .write_mask = 15 };
      }
   }
   fclose(f);
   d.stencil_format = 253;
   size_t vn = 0, fn = 0;
   snprintf(path, sizeof(path), "%s/p%03u_vs_%s.bc", dir, ci, vname);
   void *vbc = slurp(path, &vn);
   snprintf(path, sizeof(path), "%s/p%03u_fs_%s.bc", dir, ci, fname);
   void *fbc = slurp(path, &fn);
   d.vs_bitcode = vbc; d.vs_size = vn; d.vs_name = vname;
   d.fs_bitcode = fbc; d.fs_size = fn; d.fs_name = fname;
   char err[512] = "";
   struct mfrp_pipeline *p = vbc && fbc ? mfrp_pipeline_create(&d, err, sizeof(err)) : NULL;
   CHECK(p, "pipeline %s + %s: %s", vname, fname, err);
   if (!p)
      return 1;
   printf("pipeline %s + %s: vertex buffers 0x%x, fragment buffers 0x%x, fragment textures 0x%x\n", vname, fname,
          p->vs.info.buffer_mask, p->fs.info.buffer_mask, p->fs.tex_mask);

   struct mf_bo *rt = mf_bo_create(&g_dev, 64 * 64 * 8, "rt");
   struct mfrp_pass_desc pd;
   memset(&pd, 0, sizeof(pd));
   pd.width = pd.height = 64;
   pd.color[0] = (struct mfrp_attachment){ .pixel_format = 115, .handle = rt->handle, .va = rt->offset,
                                           .width = 64, .height = 64, .pitch = 64 * 8, .load = 2, .store = 1 };
   pd.stencil.pixel_format = 253;
   pd.stencil.load = 2;
   struct mfrp_pass *ps = mfrp_pass_begin(&pd, err, sizeof(err));
   CHECK(ps, "pass: %s", err);
   if (!ps)
      return 1;
   /* the same four textures on every draw (the TMU samples copies of them) */
   struct mf_bo *tex[4];
   for (unsigned t = 0; t < 4; t++)
      tex[t] = mf_bo_create(&g_dev, 32 * 32 * 8, "client texture");
   const unsigned draws = 48;
   unsigned drawn = 0;
   for (unsigned k = 0; k < draws; k++) {
      struct mfrp_draw_state st;
      memset(&st, 0, sizeof(st));
      st.pipeline = p;
      st.viewport[2] = st.viewport[3] = 64;
      st.viewport[5] = 1;
      st.depth_compare = 7;
      st.stencil_enabled = 1;
      st.stencil_front = st.stencil_back = (struct mfrp_stencil_face){ .compare = 7, .read_mask = 0xff,
                                                                       .write_mask = 0xff, .pass = 2 };
      struct mfrp_stage_bindings *sb[2] = { &st.vs, &st.fs };
      const uint32_t masks[2] = { p->vs.info.buffer_mask, p->fs.info.buffer_mask };
      for (int s = 0; s < 2; s++)
         for (unsigned b = 0; b < MFCS_MAX_BUFFERS; b++)
            if (masks[s] & (1u << b)) {
               struct mf_bo *bo = mf_bo_create(&g_dev, 4096, "client buffer");
               sb[s]->buffers[b] = (struct mfcs_buffer){ .handle = bo->handle, .va = bo->offset, .size = 4096 };
            }
      for (unsigned t = 0; t < 4; t++)
         st.fs.textures[t] = (struct mfcs_texture){ .handle = tex[t]->handle, .va = tex[t]->offset, .width = 32,
                                                    .height = 32, .pitch = 32 * 8, .pixel_format = 115 };
      struct mfrp_draw dr = { .primitive = 4, .vertex_count = 4, .instance_count = 1 };
      if (!mfrp_draw(ps, &st, &dr, err, sizeof(err))) {
         CHECK(0, "draw %u: %s", k, err);
         break;
      }
      drawn++;
   }
   const unsigned jobs = ps->njobs;
   uint64_t us;
   CHECK(mfrp_pass_end(ps, &us, err, sizeof(err)), "pass end: %s", err);
   printf("%u draws in %u jobs; %u CL submissions, %u TFU copies\n", drawn, jobs, off.cl_count, off.tfu_count);
   CHECK(drawn == draws, "all draws encoded");
   CHECK(jobs >= 2 && off.cl_count == jobs, "the pass must run as several jobs (%u jobs, %u submissions)", jobs,
         off.cl_count);
   unsigned total = 0;
   for (unsigned j = 0; j < g_jobs && j < 64; j++) {
      printf("job %u: %u BOs, %u draws, %u validation errors, colour loads %u, Z/S loads %u, Z/S stores %u\n", j,
             g_bos[j], g_draws[j], g_errors[j], g_rt_load[j], g_zs_load[j], g_zs_store[j]);
      total += g_draws[j];
      CHECK(g_bos[j] <= MF_MAX_JOB_BOS, "job %u: %u BOs", j, g_bos[j]);
      CHECK(g_errors[j] == 0, "job %u validates (see %s/job%u_validate.txt)", j, outdir, j);
      CHECK(j == 0 ? !g_zs_load[j] && !g_rt_load[j] : g_zs_load[j] && g_rt_load[j],
            "job %u: colour and depth/stencil %s", j, j ? "loaded" : "cleared, not loaded");
      CHECK(j + 1 < g_jobs ? g_zs_store[j] > 0 : !g_zs_store[j], "job %u: depth/stencil %s", j,
            j + 1 < g_jobs ? "stored" : "not stored (transient)");
   }
   CHECK(total == drawn, "%u of %u draws in the submitted jobs", total, drawn);
   mfrp_pipeline_destroy(p);
   printf("%s: %d failure(s)\n", failures ? "FAILED" : "PASSED", failures);
   return failures ? 1 : 0;
}

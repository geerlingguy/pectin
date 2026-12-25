/* mfv3d_shader.c - NIR -> V3D 7.1 QPU through Mesa's broadcom compiler.
 *
 * A Metal render pipeline becomes three QPU programs, as in v3dv:
 *   coordinate shader  = VS compiled with key.is_coord (runs in the binner,
 *                        only computes position)
 *   vertex shader      = VS compiled for the render pass (all varyings the FS
 *                        reads)
 *   fragment shader
 * The NIR preparation mirrors v3dv_pipeline.c (preprocess_nir, lower_fs_io,
 * lower_vs_io). */
#include "mfv3d.h"

#include <stdlib.h>
#include <string.h>

#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <mach-o/loader.h>
#include <dirent.h>
#include <pthread.h>
#include <stdio.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <unistd.h>

#include "broadcom/common/v3d_debug.h"
#include "broadcom/common/v3d_device_info.h"
#include "broadcom/compiler/v3d_compiler.h"
#include "broadcom/qpu/qpu_disasm.h"
#include "compiler/glsl_types.h"
#include "compiler/nir/nir.h"
#include "compiler/nir/nir_builder.h"
#include "compiler/nir/nir_serialize.h"
#include "util/blob.h"
#include "util/half_float.h"
#include "util/mesa-blake3.h"
#include "util/ralloc.h"
#include "util/u_qsort.h"

#include "nir_options.h"

const struct nir_shader_compiler_options *
mf_nir_options(struct mf_device *dev)
{
   (void)dev;
   return &pectin_v3d71_options;
}

static unsigned
type_size_vec4(const struct glsl_type *type, bool bindless)
{
   (void)bindless;
   return glsl_count_attribute_slots(type, false);
}

static void
debug_output(const char *msg, void *data)
{
   FILE *log = data;
   if (log && msg && msg[0])
      fprintf(log, "  [v3d] %s\n", msg);
}

/* Whether a 32-bit float value is a half already: a widened half (16-bit texture returns
 * and half varyings arrive as f2f32 of a 16-bit value), a constant a half represents, or an
 * operation that cannot leave the halves (neg, abs, min, max, saturate, the roundings to
 * integers, a select between halves). Rounding such a value to half changes nothing. */
static bool
half_exact(nir_scalar s, unsigned depth)
{
   if (nir_scalar_is_const(s)) {
      const float f = nir_scalar_as_float(s);
      return f != f || _mesa_half_to_float(_mesa_float_to_half(f)) == f;
   }
   if (!nir_scalar_is_alu(s) || depth > 6)
      return false;
   nir_alu_instr *alu = nir_instr_as_alu(nir_def_instr(s.def));
   switch (alu->op) {
   case nir_op_f2f32:
      return alu->src[0].src.ssa->bit_size == 16;
   case nir_op_unpack_half_2x16:
      return true;
   case nir_op_mov: case nir_op_fneg: case nir_op_fabs: case nir_op_fsat: case nir_op_ffloor:
   case nir_op_fceil: case nir_op_ftrunc: case nir_op_fround_even: case nir_op_fmin: case nir_op_fmax:
      for (unsigned i = 0; i < nir_op_infos[alu->op].num_inputs; i++)
         if (!half_exact(nir_scalar_chase_alu_src(s, i), depth + 1))
            return false;
      return true;
   case nir_op_bcsel: case nir_op_b32csel:
      return half_exact(nir_scalar_chase_alu_src(s, 1), depth + 1) &&
             half_exact(nir_scalar_chase_alu_src(s, 2), depth + 1);
   default:
      return false;
   }
}

/* The shader's own conversions from float to half (AIR fptrunc float -> half, f2f16 in NIR)
 * are kept: marked exact, so the optimisation loop's inexact folding of f2f32(f2f16(x)) to x
 * (nir_opt_algebraic "~f2f32(f2f(a))") no longer drops them. Apple's GPUs round there; a
 * shader that checks a value for half overflow (x > 65504 becomes inf as a half: fm_guard_h)
 * or depends on the rounding saw the unrounded 32-bit value on V3D. A conversion of a value
 * that is a half already (half_exact) is left inexact: it changes nothing and still folds. */
static bool
keep_half_conversion(nir_builder *b, nir_instr *instr, void *data)
{
   (void)b;
   (void)data;
   if (instr->type != nir_instr_type_alu)
      return false;
   nir_alu_instr *alu = nir_instr_as_alu(instr);
   if ((alu->op != nir_op_f2f16 && alu->op != nir_op_f2f16_rtne && alu->op != nir_op_f2f16_rtz) ||
       nir_alu_instr_is_exact(alu) || alu->src[0].src.ssa->bit_size != 32)
      return false;
   bool all_half = true;
   for (unsigned c = 0; c < alu->def.num_components && all_half; c++)
      all_half = half_exact(nir_get_scalar(alu->src[0].src.ssa, alu->src[0].swizzle[c]), 0);
   if (all_half)
      return false;
   alu->fp_math_ctrl |= nir_op_valid_fp_math_ctrl(alu->op, nir_fp_exact);
   return true;
}

/* Keep the seven V3D 7.1 operations handled natively by Mesa's
 * lower_bit_size_cb. Handle the other half operations here so a comparison
 * still observes the rounding inserted by nir_lower_bit_size. */
static unsigned
half_alu_bit_size_cb(const nir_instr *instr, void *data)
{
   (void)data;
   if (instr->type != nir_instr_type_alu)
      return 0;
   const nir_alu_instr *alu = nir_instr_as_alu(instr);
   switch (alu->op) {
   case nir_op_fadd: case nir_op_fsub: case nir_op_fmul:
   case nir_op_fmin: case nir_op_fmax: case nir_op_fabs: case nir_op_fneg:
   case nir_op_mov: case nir_op_vec2: case nir_op_vec3: case nir_op_vec4: case nir_op_vec5:
   case nir_op_vec8: case nir_op_vec16:
   case nir_op_b2i8: case nir_op_b2f16: case nir_op_b2i16: case nir_op_b2f32: case nir_op_b2i32:
   case nir_op_f2f16: case nir_op_f2f16_rtne: case nir_op_f2f16_rtz: case nir_op_f2f32:
   case nir_op_f2i32: case nir_op_f2u32: case nir_op_i2i8: case nir_op_i2i16: case nir_op_i2f16:
   case nir_op_i2f32: case nir_op_i2i32: case nir_op_u2u8: case nir_op_u2u16: case nir_op_u2f16:
   case nir_op_u2f32: case nir_op_u2u32:
   case nir_op_pack_32_2x16_split: case nir_op_pack_32_4x8_split: case nir_op_pack_half_2x16_split:
      return 0;
   default:
      break;
   }
   /* float operations only: integer 8/16-bit arithmetic is left to v3d_compile as before */
   const nir_op_info *info = &nir_op_infos[alu->op];
   bool f16 = nir_alu_type_get_base_type(info->output_type) == nir_type_float && alu->def.bit_size == 16;
   for (unsigned i = 0; i < info->num_inputs; i++)
      if (nir_alu_type_get_base_type(info->input_types[i]) == nir_type_float && alu->src[i].src.ssa->bit_size == 16)
         f16 = true;
   return f16 ? 32 : 0;
}

/* Whether a widened value is compared (directly or through fabs/fneg/fsat/mov). */
static bool
observed_by_compare(nir_def *d, unsigned depth)
{
   nir_foreach_use(u, d) {
      nir_instr *ui = nir_src_use_instr(u);
      if (ui->type != nir_instr_type_alu)
         continue;
      nir_alu_instr *a = nir_instr_as_alu(ui);
      switch (a->op) {
      case nir_op_flt: case nir_op_fge: case nir_op_feq: case nir_op_fneu:
      case nir_op_flt32: case nir_op_fge32: case nir_op_feq32: case nir_op_fneu32:
         return true;
      case nir_op_fabs: case nir_op_fneg: case nir_op_fsat: case nir_op_mov:
         if (depth < 3 && observed_by_compare(&a->def, depth + 1))
            return true;
         break;
      default:
         break;
      }
   }
   return false;
}

/* The rounding to half of a widened half operation, kept (marked exact) where the half result
 * is compared. QuartzCore's infinity guard sums the components of a half colour in half
 * arithmetic and tests the bits of the sum, (as_type<ushort>(t) & 0x7c00) == 0x7c00, which
 * LLVM turns into |t| == inf: on Apple's GPU the half sum overflows to inf above 65504, on V3D
 * the comparison saw the 32-bit sum and never fired (fm_guard_hs). Native half arithmetic already
 * rounds its result. Only widened operations need this extra protection. */
static bool
keep_compared_half_rounding(nir_builder *b, nir_instr *instr, void *data)
{
   (void)b;
   (void)data;
   if (instr->type != nir_instr_type_alu)
      return false;
   nir_alu_instr *alu = nir_instr_as_alu(instr);
   if ((alu->op != nir_op_f2f16 && alu->op != nir_op_f2f16_rtne) || nir_alu_instr_is_exact(alu) ||
       alu->src[0].src.ssa->bit_size != 32)
      return false;
   nir_foreach_use(u, &alu->def) {
      nir_instr *ui = nir_src_use_instr(u);
      if (ui->type == nir_instr_type_alu && nir_instr_as_alu(ui)->op == nir_op_f2f32 &&
          observed_by_compare(&nir_instr_as_alu(ui)->def, 0)) {
         alu->fp_math_ctrl |= nir_op_valid_fp_math_ctrl(alu->op, nir_fp_exact);
         return true;
      }
   }
   return false;
}

/* Exact half, the cheap mode: the shader's own conversions to half, and the roundings of half
 * operations whose results are compared. Before v3d_optimize_nir. */
static void
keep_half_roundings(nir_shader *nir)
{
   NIR_PASS(_, nir, nir_shader_instructions_pass, keep_half_conversion, nir_metadata_all, NULL);
   NIR_PASS(_, nir, nir_lower_bit_size, half_alu_bit_size_cb, NULL);
   NIR_PASS(_, nir, nir_shader_instructions_pass, keep_compared_half_rounding, nir_metadata_all, NULL);
}

static void
prepare_nir(nir_shader *nir)
{
   nir->info.separate_shader = true;
   /* gl_FragCoord / point coord are FS inputs on V3D, not system values
    * (v3dv_pipeline.c preprocess_nir); air2nir emits load_frag_coord. */
   const struct nir_lower_sysvals_to_varyings_options sysvals_to_varyings = {
      .frag_coord = true,
      .point_coord = true,
   };
   NIR_PASS(_, nir, nir_lower_sysvals_to_varyings, &sysvals_to_varyings);
   NIR_PASS(_, nir, nir_lower_variable_initializers, nir_var_shader_out);
   /* V3D VS input and output VPM segments are shared (vir.c: separate_segments
    * = false): every output store must come after every input load, or a
    * store overwrites attributes not read yet. GLSL front ends get this from
    * io_to_temporaries (v3dv preprocess_nir); do the same for all stages. */
   if (nir->info.stage == MESA_SHADER_VERTEX) {
      NIR_PASS(_, nir, nir_lower_io_vars_to_temporaries, nir_shader_get_entrypoint(nir), nir_var_shader_out);
      NIR_PASS(_, nir, nir_lower_global_vars_to_local);
      /* Output temporaries can copy an entire clip-distance array. SSA
       * promotion needs the individual element copies. */
      NIR_PASS(_, nir, nir_split_var_copies);
   }
   NIR_PASS(_, nir, nir_lower_vars_to_ssa);
   NIR_PASS(_, nir, nir_lower_system_values);
   NIR_PASS(_, nir, nir_lower_io_array_vars_to_elements_no_indirects, false);

   if (nir->info.stage == MESA_SHADER_FRAGMENT) {
      NIR_PASS(_, nir, nir_remove_dead_variables, nir_var_shader_out, NULL);
      nir_assign_io_var_locations(nir, nir_var_shader_in);
      nir_assign_io_var_locations(nir, nir_var_shader_out);
      NIR_PASS(_, nir, nir_lower_io, nir_var_shader_in | nir_var_shader_out, type_size_vec4, 0);
   } else {
      /* v3d_compile() lowers VS I/O itself (v3d_nir_lower_io); lowering here
       * as well breaks ntq_setup_vs_inputs(). Same note as v3dv. */
      nir_assign_io_var_locations(nir, nir_var_shader_in);
      nir_assign_io_var_locations(nir, nir_var_shader_out);
   }
   NIR_PASS(_, nir, nir_lower_alu_to_scalar, NULL, NULL);
   keep_half_roundings(nir);
   /* as v3dv's preprocess_nir: run the optimisation loop (nir_opt_algebraic
    * lowers unsupported ALU operations) before v3d_compile */
   v3d_optimize_nir(NULL, nir);
   nir_shader_gather_info(nir, nir_shader_get_entrypoint(nir));
}

static bool
upload(struct mf_device *dev, struct mf_shader *sh, const uint64_t *code, uint32_t size,
       const char *name)
{
   /* The QPU prefetches past the program end; pad like v3dv does. */
   const uint32_t pad = 64;
   sh->bo = mf_bo_create(dev, size + pad, name);
   if (!sh->bo)
      return false;
   memcpy(sh->bo->map, code, size);
   memset((uint8_t *)sh->bo->map + size, 0, pad);
   /* Shader code BOs are immutable after upload: flush once and skip per-job syncs. */
   if (!dev->ops->bo_sync || dev->ops->bo_sync(dev->backend, sh->bo))
      sh->bo->no_sync = true;
   sh->code_offset = 0;
   sh->qpu_count = size / 8;
   return true;
}

/* ---- compiled program cache ------------------------------------------------
 *
 * Compiling a large shader (an application's uber shader: thousands of NIR
 * instructions, register spilling) takes seconds on the Pi, so compiled
 * programs are kept: in memory for the process, and on disk, like Apple's
 * own Metal shader cache, in the process's Darwin user cache directory.
 *
 * An entry is found by a hash of everything the program depends on: the
 * NIR handed to v3d_compile() (serialized), the v3d key, the GPU's device
 * info, the compiler debug flags, and the build of this code (the Mach-O
 * UUID of the image it is linked into: any change to the compiler is a new
 * build). A file is used only if its header and checksum match; anything
 * else (missing, short, corrupt, another version) is compiled again and
 * rewritten. Files are written to a temporary name and renamed into place,
 * so readers never see a partial entry.
 *
 * The directory is kept under a size limit (MF_CACHE_DEFAULT_MAX, or
 * MF_SHADER_CACHE_MAX_MB): an entry's modification time is its last use
 * (refreshed on every hit), and once the entries add up to more than the
 * limit the least recently used ones are deleted until they fit in 3/4 of
 * it. Several processes may share the directory: a file deleted while
 * another process reads it stays readable to that process, and a missing
 * entry is simply compiled again.
 *
 * Compiles run on several threads at once (render pipelines are compiled in
 * the background from their creation): a program another thread is already
 * compiling is waited for rather than compiled twice.
 */

#define MF_CACHE_MAGIC "MFV3DSC1"
#define MF_CACHE_MAX_CODE (16u << 20)
#define MF_CACHE_MAX_UNIFORMS (1u << 20)
#define MF_CACHE_DEFAULT_MAX (64ull << 20)
/* leftovers of writers that died between create and rename */
#define MF_CACHE_TMP_MAX_AGE 600

struct mf_cache_entry {
   struct mf_cache_entry *next;
   blake3_hash key;
   uint64_t *code;
   uint32_t size;
   struct v3d_prog_data *pd;
};

/* a program being compiled by some thread (compile_one) */
struct mf_cache_pending {
   struct mf_cache_pending *next;
   blake3_hash key;
};

struct mf_shader_cache {
   pthread_mutex_t lock;
   pthread_cond_t done;              /* a pending compile finished */
   struct mf_cache_entry *mem;
   struct mf_cache_pending *pending;
   char *dir;          /* NULL: memory only */
   bool have_build_id;
   uint8_t build_id[16];
   /* disk size limit (bytes, 0 = none) and what this process wrote since it
    * last measured the directory */
   uint64_t max_bytes;
   uint64_t written_since_trim;
   bool trimmed;
   bool trimming;
   dispatch_queue_t writer;
};

struct mf_cache_header {
   char magic[8];
   blake3_hash key;
   uint32_t stage, code_size, pd_size, uniform_count;
   blake3_hash sum;    /* of everything after the header */
};

static bool
image_uuid(uint8_t out[16])
{
   Dl_info info;
   if (!dladdr((const void *)&image_uuid, &info) || !info.dli_fbase)
      return false;
   const struct mach_header_64 *mh = info.dli_fbase;
   if (mh->magic != MH_MAGIC_64)
      return false;
   const uint8_t *p = (const uint8_t *)(mh + 1);
   for (uint32_t i = 0; i < mh->ncmds; i++) {
      const struct load_command *lc = (const void *)p;
      if (lc->cmd == LC_UUID) {
         memcpy(out, ((const struct uuid_command *)(const void *)lc)->uuid, 16);
         return true;
      }
      p += lc->cmdsize;
   }
   return false;
}

static uint64_t
cache_max_bytes(void)
{
   const char *e = getenv("MF_SHADER_CACHE_MAX_MB");
   if (e && *e) {
      char *end = NULL;
      const double mb = strtod(e, &end);
      if (end && !*end && mb >= 0 && mb < 1e6)
         return (uint64_t)(mb * 1048576.0);   /* 0: no limit */
   }
   return MF_CACHE_DEFAULT_MAX;
}

static pthread_mutex_t g_cache_create_lock = PTHREAD_MUTEX_INITIALIZER;

static struct mf_shader_cache *
shader_cache(struct mf_device *dev)
{
   struct mf_shader_cache *sc = __atomic_load_n(&dev->shader_cache, __ATOMIC_ACQUIRE);
   if (sc)
      return sc;
   pthread_mutex_lock(&g_cache_create_lock);
   if (!dev->shader_cache) {
      sc = calloc(1, sizeof(*sc));
      if (sc) {
         pthread_mutex_init(&sc->lock, NULL);
         pthread_cond_init(&sc->done, NULL);
         sc->writer = dispatch_queue_create("pectin.shader-cache", dispatch_queue_attr_make_with_qos_class(
                                               DISPATCH_QUEUE_SERIAL, QOS_CLASS_UTILITY, 0));
         sc->have_build_id = image_uuid(sc->build_id);
         sc->max_bytes = cache_max_bytes();
         __atomic_store_n(&dev->shader_cache, sc, __ATOMIC_RELEASE);
      }
   }
   sc = dev->shader_cache;
   pthread_mutex_unlock(&g_cache_create_lock);
   return sc;
}

static void
entry_free(struct mf_cache_entry *e)
{
   free(e->code);
   ralloc_free(e->pd);
   free(e);
}

static void
no_write(void *unused)
{
   (void)unused;
}

void
mf_shader_cache_free(struct mf_device *dev)
{
   struct mf_shader_cache *sc = dev->shader_cache;
   if (!sc)
      return;
   if (sc->writer) {
      dispatch_sync_f(sc->writer, NULL, no_write);
      dispatch_release(sc->writer);
   }
   for (struct mf_cache_entry *e = sc->mem, *n; e; e = n) {
      n = e->next;
      entry_free(e);
   }
   pthread_cond_destroy(&sc->done);
   pthread_mutex_destroy(&sc->lock);
   free(sc->dir);
   free(sc);
   dev->shader_cache = NULL;
}

bool
mf_device_set_shader_cache_dir(struct mf_device *dev, const char *dir)
{
   struct mf_shader_cache *sc = shader_cache(dev);
   if (!sc || !dir || !dir[0] || !sc->have_build_id)
      return false;
   if (mkdir(dir, 0700) != 0 && errno != EEXIST)
      return false;
   struct stat st;
   if (lstat(dir, &st) != 0 || !S_ISDIR(st.st_mode) || st.st_uid != geteuid() ||
       (st.st_mode & 077) || access(dir, W_OK | X_OK) != 0)
      return false;
   char *copy = strdup(dir);
   if (!copy)
      return false;
   pthread_mutex_lock(&sc->lock);
   free(sc->dir);
   sc->dir = copy;
   pthread_mutex_unlock(&sc->lock);
   return true;
}

/* Both live renderers use the same bounded store in this process's Darwin
 * cache domain. The driver image UUID and GPU are part of every program key. */
bool
mf_device_use_user_cache(struct mf_device *dev)
{
   char path[1024];
   const size_t n = confstr(_CS_DARWIN_USER_CACHE_DIR, path, sizeof(path));
   if (n < 2 || n > sizeof(path) || path[0] != '/')
      return false;
   size_t used = n - 1;
   if (path[used - 1] == '/')
      used--;
   static const char leaf[] = "/io.github.cosmo.pectin.driver.Metal";
   if (used + sizeof(leaf) + 96 > sizeof(path))
      return false;
   memcpy(path + used, leaf, sizeof(leaf));
   return mf_device_set_shader_cache_dir(dev, path);
}

static size_t
key_size(mesa_shader_stage stage)
{
   switch (stage) {
   case MESA_SHADER_FRAGMENT: return sizeof(struct v3d_fs_key);
   case MESA_SHADER_VERTEX:   return sizeof(struct v3d_vs_key);
   case MESA_SHADER_GEOMETRY: return sizeof(struct v3d_gs_key);
   default:                   return sizeof(struct v3d_key);
   }
}

static bool
cache_key(struct mf_device *dev, struct mf_shader_cache *sc, nir_shader *nir,
          const struct v3d_key *key, int program_id, uint32_t debug, blake3_hash out)
{
   if (!sc->have_build_id)
      return false;
   struct blob b;
   blob_init(&b);
   nir_serialize(&b, nir, false);
   if (b.out_of_memory) {
      blob_finish(&b);
      return false;
   }
   const uint32_t stage = nir->info.stage, pid = program_id;
   struct mesa_blake3 h;
   _mesa_blake3_init(&h);
   _mesa_blake3_update(&h, MF_CACHE_MAGIC, 8);
   _mesa_blake3_update(&h, sc->build_id, sizeof(sc->build_id));
   _mesa_blake3_update(&h, dev->devinfo, sizeof(*dev->devinfo));
   _mesa_blake3_update(&h, &debug, sizeof(debug));
   _mesa_blake3_update(&h, &stage, sizeof(stage));
   _mesa_blake3_update(&h, &pid, sizeof(pid));
   _mesa_blake3_update(&h, key, key_size(stage));
   _mesa_blake3_update(&h, b.data, b.size);
   _mesa_blake3_final(&h, out);
   blob_finish(&b);
   return true;
}

static struct v3d_prog_data *
prog_data_from(mesa_shader_stage stage, const void *bytes, uint32_t count,
               const uint32_t *contents, const uint32_t *data)
{
   const uint32_t sz = v3d_prog_data_size(stage);
   struct v3d_prog_data *pd = ralloc_size(NULL, sz);
   if (!pd)
      return NULL;
   memcpy(pd, bytes, sz);
   pd->uniforms.count = count;
   pd->uniforms.data = ralloc_array(pd, uint32_t, count);
   pd->uniforms.contents = ralloc_array(pd, enum quniform_contents, count);
   if (count && (!pd->uniforms.data || !pd->uniforms.contents)) {
      ralloc_free(pd);
      return NULL;
   }
   for (uint32_t i = 0; i < count; i++) {
      pd->uniforms.contents[i] = (enum quniform_contents)contents[i];
      pd->uniforms.data[i] = data[i];
   }
   return pd;
}

static struct v3d_prog_data *
prog_data_clone(mesa_shader_stage stage, const struct v3d_prog_data *src)
{
   const uint32_t n = src->uniforms.count;
   uint32_t *u = malloc((size_t)(n ? n : 1) * 2 * sizeof(uint32_t));
   if (!u)
      return NULL;
   for (uint32_t i = 0; i < n; i++) {
      u[i] = src->uniforms.contents[i];
      u[n + i] = src->uniforms.data[i];
   }
   struct v3d_prog_data *pd = prog_data_from(stage, src, n, u, u + n);
   free(u);
   return pd;
}

static void
entry_path(const char *dir, const blake3_hash key, char *path, size_t len)
{
   char hex[BLAKE3_HEX_LEN];
   _mesa_blake3_format(hex, key);
   snprintf(path, len, "%s/%s", dir, hex);
}

/* The payload after the header: code, prog_data (uniform pointers cleared),
 * uniform contents, uniform data. */
static void *
payload_build(mesa_shader_stage stage, const uint64_t *code, uint32_t size,
              const struct v3d_prog_data *pd, size_t *len)
{
   const uint32_t pdsz = v3d_prog_data_size(stage), n = pd->uniforms.count;
   *len = (size_t)size + pdsz + (size_t)n * 8;
   uint8_t *p = malloc(*len ? *len : 1);
   if (!p)
      return NULL;
   memcpy(p, code, size);
   struct v3d_prog_data *copy = (struct v3d_prog_data *)(p + size);
   memcpy(copy, pd, pdsz);
   copy->uniforms.contents = NULL;
   copy->uniforms.data = NULL;
   uint32_t *u = (uint32_t *)(p + size + pdsz);
   for (uint32_t i = 0; i < n; i++) {
      u[i] = pd->uniforms.contents[i];
      u[n + i] = pd->uniforms.data[i];
   }
   return p;
}

static bool
disk_load(const char *dir, mesa_shader_stage stage, const blake3_hash key,
          uint64_t **code_out, uint32_t *size_out, struct v3d_prog_data **pd_out)
{
   char path[1024];
   entry_path(dir, key, path, sizeof(path));
   int fd = open(path, O_RDONLY | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK);
   if (fd < 0)
      return false;
   bool ok = false;
   uint8_t *buf = NULL;
   struct stat st;
   struct mf_cache_header h;
   if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) || st.st_uid != geteuid() ||
       (st.st_mode & 077) || st.st_size < (off_t)sizeof(h) ||
       pread(fd, &h, sizeof(h), 0) != (ssize_t)sizeof(h))
      goto out;
   const uint32_t pdsz = v3d_prog_data_size(stage);
   if (memcmp(h.magic, MF_CACHE_MAGIC, 8) != 0 || memcmp(h.key, key, sizeof(blake3_hash)) != 0 ||
       h.stage != (uint32_t)stage || h.pd_size != pdsz || !h.code_size ||
       h.code_size > MF_CACHE_MAX_CODE || h.code_size % 8 ||
       h.uniform_count > MF_CACHE_MAX_UNIFORMS)
      goto out;
   const size_t len = (size_t)h.code_size + pdsz + (size_t)h.uniform_count * 8;
   if ((size_t)st.st_size != sizeof(h) + len)
      goto out;
   buf = malloc(len);
   if (!buf || pread(fd, buf, len, sizeof(h)) != (ssize_t)len)
      goto out;
   blake3_hash sum;
   struct mesa_blake3 bh;
   _mesa_blake3_init(&bh);
   _mesa_blake3_update(&bh, buf, len);
   _mesa_blake3_final(&bh, sum);
   if (memcmp(sum, h.sum, sizeof(sum)) != 0)
      goto out;
   const uint32_t *u = (const uint32_t *)(buf + h.code_size + pdsz);
   struct v3d_prog_data *pd = prog_data_from(stage, buf + h.code_size, h.uniform_count,
                                             u, u + h.uniform_count);
   uint64_t *code = malloc(h.code_size);
   if (!pd || !code) {
      ralloc_free(pd);
      free(code);
      goto out;
   }
   memcpy(code, buf, h.code_size);
   *code_out = code;
   *size_out = h.code_size;
   *pd_out = pd;
   ok = true;
   /* the modification time is the entry's last use (size limit: LRU) */
   (void)futimes(fd, NULL);
out:
   free(buf);
   close(fd);
   return ok;
}

static uint64_t
file_write(const char *path, const struct mf_cache_header *h, const void *data, size_t n)
{
   static uint32_t counter;
   char tmp[1100];
   snprintf(tmp, sizeof(tmp), "%s.%d.%u.tmp", path, (int)getpid(),
            __atomic_fetch_add(&counter, 1, __ATOMIC_RELAXED));
   const int fd = open(tmp, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
   if (fd < 0)
      return 0;
   const bool ok = write(fd, h, sizeof(*h)) == (ssize_t)sizeof(*h) && write(fd, data, n) == (ssize_t)n;
   if (close(fd) || !ok || rename(tmp, path) != 0) {
      unlink(tmp);
      return 0;
   }
   return sizeof(*h) + n;
}

/* ---- disk size limit ------------------------------------------------------ */

struct trim_file {
   char name[BLAKE3_HEX_LEN + 32];
   uint64_t size;
   struct timespec mtime;
};

static int
trim_older_first(const void *a, const void *b)
{
   const struct trim_file *x = a, *y = b;
   if (x->mtime.tv_sec != y->mtime.tv_sec)
      return x->mtime.tv_sec < y->mtime.tv_sec ? -1 : 1;
   if (x->mtime.tv_nsec != y->mtime.tv_nsec)
      return x->mtime.tv_nsec < y->mtime.tv_nsec ? -1 : 1;
   return strcmp(x->name, y->name);
}

static bool
is_entry_name(const char *n)
{
   size_t i = 0;
   for (; n[i]; i++)
      if (!((n[i] >= '0' && n[i] <= '9') || (n[i] >= 'a' && n[i] <= 'f')))
         return false;
   return i == BLAKE3_HEX_LEN - 1;
}

static bool
is_tmp_name(const char *n)
{
   const size_t l = strlen(n);
   return l > BLAKE3_HEX_LEN - 1 + 4 && !strcmp(n + l - 4, ".tmp") && n[BLAKE3_HEX_LEN - 1] == '.';
}

/* Measures the directory and deletes least recently used entries until they
 * fit in 3/4 of the limit. Returns the bytes kept. */
static uint64_t
disk_trim(const char *dir, uint64_t max_bytes, FILE *log)
{
   DIR *d = opendir(dir);
   if (!d)
      return 0;
   struct trim_file *f = NULL;
   size_t n = 0, cap = 0;
   uint64_t total = 0;
   const time_t now = time(NULL);
   struct dirent *de;
   while ((de = readdir(d)) != NULL) {
      const bool entry = is_entry_name(de->d_name), tmp = !entry && is_tmp_name(de->d_name);
      if (!entry && !tmp)
         continue;
      struct stat st;
      if (fstatat(dirfd(d), de->d_name, &st, AT_SYMLINK_NOFOLLOW) != 0 || !S_ISREG(st.st_mode))
         continue;
      if (tmp) {
         if (now - st.st_mtimespec.tv_sec > MF_CACHE_TMP_MAX_AGE)
            (void)unlinkat(dirfd(d), de->d_name, 0);
         continue;
      }
      if (n == cap) {
         const size_t nc = cap ? cap * 2 : 256;
         struct trim_file *nf = realloc(f, nc * sizeof(*f));
         if (!nf)
            break;
         f = nf;
         cap = nc;
      }
      strlcpy(f[n].name, de->d_name, sizeof(f[n].name));
      f[n].size = (uint64_t)st.st_size;
      f[n].mtime = st.st_mtimespec;
      total += f[n].size;
      n++;
   }
   if (max_bytes && total > max_bytes) {
      qsort(f, n, sizeof(*f), trim_older_first);
      const uint64_t target = max_bytes / 4 * 3;
      size_t removed = 0;
      for (size_t i = 0; i < n && total > target; i++) {
         if (unlinkat(dirfd(d), f[i].name, 0) == 0 || errno == ENOENT) {
            total -= f[i].size;
            removed++;
         }
      }
      if (log)
         fprintf(log, "shader cache %s: over %llu KiB, removed %zu least recently used entries, %llu KiB kept\n",
                 dir, (unsigned long long)(max_bytes >> 10), removed, (unsigned long long)(total >> 10));
   }
   closedir(d);
   free(f);
   return total;
}

/* After a store: measure (and trim) the directory the first time this
 * process writes to it, and again whenever it has written another 1/8 of the
 * limit since (other processes write to it too). */
static void
cache_note_store(struct mf_shader_cache *sc, uint64_t bytes, FILE *log)
{
   if (!bytes)
      return;
   pthread_mutex_lock(&sc->lock);
   sc->written_since_trim += bytes;
   const bool due = sc->dir && sc->max_bytes && !sc->trimming &&
                    (!sc->trimmed || sc->written_since_trim > sc->max_bytes / 8);
   char *dir = due ? strdup(sc->dir) : NULL;
   if (dir) {
      sc->trimming = true;
      sc->written_since_trim = 0;
   }
   const uint64_t max = sc->max_bytes;
   pthread_mutex_unlock(&sc->lock);
   if (!dir)
      return;
   disk_trim(dir, max, log);
   free(dir);
   pthread_mutex_lock(&sc->lock);
   sc->trimming = false;
   sc->trimmed = true;
   pthread_mutex_unlock(&sc->lock);
}

/* A file on its way to the directory. */
struct cache_file {
   struct mf_shader_cache *sc;
   struct mf_cache_header h;
   char path[1024];
   size_t n;
   uint8_t data[];
};

static bool g_write_behind;

void
mf_shader_cache_write_behind(void)
{
   __atomic_store_n(&g_write_behind, true, __ATOMIC_RELAXED);
}

static void
cache_file_write(void *arg)
{
   struct cache_file *f = arg;
   cache_note_store(f->sc, file_write(f->path, &f->h, f->data, f->n), NULL);
   free(f);
}

/* Writes an entry, or hands it to the writer (mf_shader_cache_write_behind); false if it was not written. */
static bool
cache_write(struct mf_shader_cache *sc, const char *path, struct mf_cache_header *h, const void *data, size_t n,
            FILE *log)
{
   struct mesa_blake3 b;
   _mesa_blake3_init(&b);
   _mesa_blake3_update(&b, data, n);
   _mesa_blake3_final(&b, h->sum);
   struct cache_file *f = NULL;
   if (sc->writer && __atomic_load_n(&g_write_behind, __ATOMIC_RELAXED))
      f = malloc(sizeof(*f) + n);
   if (f) {
      f->sc = sc;
      f->h = *h;
      snprintf(f->path, sizeof(f->path), "%s", path);
      f->n = n;
      memcpy(f->data, data, n);
      dispatch_async_f(sc->writer, f, cache_file_write);
      return true;
   }
   const uint64_t stored = file_write(path, h, data, n);
   cache_note_store(sc, stored, log);
   return stored != 0;
}

static bool
disk_store(struct mf_shader_cache *sc, const char *dir, mesa_shader_stage stage, const blake3_hash key,
           const uint64_t *code, uint32_t size, const struct v3d_prog_data *pd, FILE *log)
{
   size_t len;
   uint8_t *payload = payload_build(stage, code, size, pd, &len);
   if (!payload)
      return false;
   struct mf_cache_header h;
   memset(&h, 0, sizeof(h));
   memcpy(h.magic, MF_CACHE_MAGIC, 8);
   memcpy(h.key, key, sizeof(blake3_hash));
   h.stage = stage;
   h.code_size = size;
   h.pd_size = v3d_prog_data_size(stage);
   h.uniform_count = pd->uniforms.count;
   char path[1024];
   entry_path(dir, key, path, sizeof(path));
   const bool stored = cache_write(sc, path, &h, payload, len, log);
   free(payload);
   return stored;
}

/* Private shader cache with a separate digest domain for serialized AIR
 * translations. The image UUID versions the entire internal representation. */
static struct mf_shader_cache *
air_path(struct mf_device *dev, const uint8_t digest[32], char path[1024], blake3_hash key)
{
   struct mf_shader_cache *sc = shader_cache(dev);
   if (!sc || !sc->have_build_id)
      return NULL;
   struct mesa_blake3 h;
   _mesa_blake3_init(&h);
   _mesa_blake3_update(&h, "WS-NIR-1", 8);
   _mesa_blake3_update(&h, sc->build_id, sizeof(sc->build_id));
   _mesa_blake3_update(&h, dev->devinfo, sizeof(*dev->devinfo));
   _mesa_blake3_update(&h, digest, 32);
   _mesa_blake3_final(&h, key);
   pthread_mutex_lock(&sc->lock);
   char *dir = sc->dir ? strdup(sc->dir) : NULL;
   pthread_mutex_unlock(&sc->lock);
   struct stat st;
   bool ok = dir && strlen(dir) + BLAKE3_HEX_LEN + 1 < 1024 &&
             lstat(dir, &st) == 0 && S_ISDIR(st.st_mode) && st.st_uid == geteuid() && !(st.st_mode & 077);
   if (ok)
      entry_path(dir, key, path, 1024);
   free(dir);
   return ok ? sc : NULL;
}

void *
mf_air_cache_read(struct mf_device *dev, const uint8_t digest[32], size_t *n)
{
   char path[1024];
   blake3_hash key;
   if (!air_path(dev, digest, path, key))
      return NULL;
   int fd = open(path, O_RDONLY | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK);
   if (fd < 0)
      return NULL;
   struct stat st;
   struct mf_cache_header h;
   void *data = NULL;
   if (fstat(fd, &st) || !S_ISREG(st.st_mode) || st.st_uid != geteuid() || (st.st_mode & 077) ||
       read(fd, &h, sizeof(h)) != sizeof(h) || memcmp(h.magic, "WS-NIR-1", 8) ||
       memcmp(h.key, key, sizeof(key)) || !h.code_size || h.code_size > (9u << 20) ||
       (size_t)st.st_size != sizeof(h) + h.code_size)
      goto out;
   data = malloc(h.code_size);
   if (!data)
      goto out;
   if (read(fd, data, h.code_size) != h.code_size)
      goto invalid;
   struct mesa_blake3 b;
   blake3_hash sum;
   _mesa_blake3_init(&b);
   _mesa_blake3_update(&b, data, h.code_size);
   _mesa_blake3_final(&b, sum);
   if (memcmp(h.sum, sum, sizeof(sum)))
      goto invalid;
   *n = h.code_size;
   (void)futimes(fd, NULL);
   goto out;
invalid:
   free(data);
   data = NULL;
out:
   close(fd);
   return data;
}

void
mf_air_cache_write(struct mf_device *dev, const uint8_t digest[32], const void *data, size_t n)
{
   char path[1024];
   struct mf_cache_header h = {0};
   struct mf_shader_cache *sc = air_path(dev, digest, path, h.key);
   if (!sc || !n || n > (9u << 20))
      return;
   memcpy(h.magic, "WS-NIR-1", 8);
   h.code_size = n;
   cache_write(sc, path, &h, data, n, NULL);
}

/* A compiled program for (nir, key), from memory or disk. The caller owns the
 * returned code (malloc) and prog_data (ralloc). */
/* Memory part of the lookup; sc->lock held. */
static bool
mem_lookup_locked(struct mf_shader_cache *sc, mesa_shader_stage stage, const blake3_hash key,
                  uint64_t **code, uint32_t *size, struct v3d_prog_data **pd)
{
   bool found = false;
   for (struct mf_cache_entry *e = sc->mem; e; e = e->next) {
      if (memcmp(e->key, key, sizeof(blake3_hash)) != 0)
         continue;
      *code = malloc(e->size);
      *pd = prog_data_clone(stage, e->pd);
      if (*code && *pd) {
         memcpy(*code, e->code, e->size);
         *size = e->size;
         found = true;
      } else {
         free(*code);
         ralloc_free(*pd);
      }
      break;
   }
   return found;
}

static struct mf_cache_pending **
pending_find_locked(struct mf_shader_cache *sc, const blake3_hash key)
{
   struct mf_cache_pending **pp = &sc->pending;
   for (; *pp; pp = &(*pp)->next)
      if (!memcmp((*pp)->key, key, sizeof(blake3_hash)))
         return pp;
   return NULL;
}

/* A compiled program for (nir, key), from memory or disk. The caller owns the
 * returned code (malloc) and prog_data (ralloc). If it is not there and no
 * other thread is compiling it, the caller is registered as its compiler
 * (*claimed) and must call cache_finish() whatever the outcome; if another
 * thread is compiling it, this waits for that compile. */
static bool
cache_lookup(struct mf_shader_cache *sc, mesa_shader_stage stage, const blake3_hash key,
             uint64_t **code, uint32_t *size, struct v3d_prog_data **pd, bool *claimed)
{
   *claimed = false;
   pthread_mutex_lock(&sc->lock);
   for (;;) {
      if (mem_lookup_locked(sc, stage, key, code, size, pd)) {
         pthread_mutex_unlock(&sc->lock);
         return true;
      }
      if (!pending_find_locked(sc, key))
         break;
      pthread_cond_wait(&sc->done, &sc->lock);
   }
   struct mf_cache_pending *pe = calloc(1, sizeof(*pe));
   if (pe) {
      memcpy(pe->key, key, sizeof(blake3_hash));
      pe->next = sc->pending;
      sc->pending = pe;
      *claimed = true;
   }
   char *dir = sc->dir ? strdup(sc->dir) : NULL;
   pthread_mutex_unlock(&sc->lock);
   bool found = dir && disk_load(dir, stage, key, code, size, pd);
   free(dir);
   return found;
}

/* The claimed compile of 'key' is over (the result, if any, was inserted). */
static void
cache_finish(struct mf_shader_cache *sc, const blake3_hash key)
{
   pthread_mutex_lock(&sc->lock);
   struct mf_cache_pending **pp = pending_find_locked(sc, key);
   if (pp) {
      struct mf_cache_pending *pe = *pp;
      *pp = pe->next;
      free(pe);
   }
   pthread_cond_broadcast(&sc->done);
   pthread_mutex_unlock(&sc->lock);
}

enum persistence { NO_DIRECTORY, WRITE_FAILED, STORED };

static enum persistence
cache_insert(struct mf_shader_cache *sc, mesa_shader_stage stage, const blake3_hash key,
             const uint64_t *code, uint32_t size, const struct v3d_prog_data *pd,
             bool to_disk, FILE *log)
{
   struct mf_cache_entry *e = calloc(1, sizeof(*e));
   if (e) {
      memcpy(e->key, key, sizeof(blake3_hash));
      e->code = malloc(size);
      e->pd = prog_data_clone(stage, pd);
      e->size = size;
      if (!e->code || !e->pd) {
         entry_free(e);
         e = NULL;
      } else {
         memcpy(e->code, code, size);
      }
   }
   pthread_mutex_lock(&sc->lock);
   if (e) {
      e->next = sc->mem;
      sc->mem = e;
   }
   char *dir = to_disk && sc->dir ? strdup(sc->dir) : NULL;
   pthread_mutex_unlock(&sc->lock);
   if (dir) {
      const bool stored = disk_store(sc, dir, stage, key, code, size, pd, log);
      free(dir);
      return stored ? STORED : WRITE_FAILED;
   }
   return NO_DIRECTORY;
}

static bool
compile_one(struct mf_device *dev, nir_shader *nir, struct v3d_key *key, struct mf_shader *out,
            int program_id, const char *name, FILE *log)
{
   struct v3d_prog_data *pd = NULL;
   uint32_t size = 0;
   if (getenv("MF_DUMP_NIR")) {
      nir->info.internal = false;
      v3d_process_debug_variable();
   }
   const uint32_t debug = v3d_mesa_debug;
   struct mf_shader_cache *sc = shader_cache(dev);
   const uint64_t started = mf_perf_now_ns();
   uint64_t compiler_ns = 0;
   enum persistence persistence = NO_DIRECTORY;
   blake3_hash ckey;
   const bool keyed = sc && cache_key(dev, sc, nir, key, program_id, debug, ckey);
   uint64_t *code = NULL;
   bool claimed = false;
   bool cached = keyed && cache_lookup(sc, nir->info.stage, ckey, &code, &size, &pd, &claimed);
   if (cached && claimed) {
      /* from disk: keep it in memory too */
      cache_insert(sc, nir->info.stage, ckey, code, size, pd, false, log);
   } else if (!cached) {
      const uint64_t before = mf_perf_now_ns();
      code = v3d_compile(dev->compiler, key, &pd, nir, debug_output, log,
                         program_id, 0, &size);
      compiler_ns = mf_perf_now_ns() - before;
      if (keyed && code && pd)
         persistence = cache_insert(sc, nir->info.stage, ckey, code, size, pd, true, log);
   }
   if (claimed)
      cache_finish(sc, ckey);
   mf_perf_record_compile(compiler_ns, mf_perf_now_ns() - started, cached, cached && claimed,
                          persistence != NO_DIRECTORY, persistence == STORED);
   if (log && cached)
      fprintf(log, "[%s] from the shader cache\n", name);
   if (!code || !pd) {
      if (log)
         fprintf(log, "v3d_compile failed for %s\n", name);
      free(code);
      return false;
   }
   if (getenv("MF_QHASH")) {
      /* fingerprint of the generated program (checks that compiler changes keep the code) */
      uint64_t hsh = 0xcbf29ce484222325ull;
      for (uint32_t i = 0; i < size; i++)
         hsh = (hsh ^ ((const uint8_t *)code)[i]) * 0x100000001b3ull;
      printf("QHASH %s %u thr %u spill %u %016llx\n", name, size / 8, pd->threads, pd->spill_size,
             (unsigned long long)hsh);
#if PECTIN_GRAPHICS_DIAGNOSTICS
      unsigned dots = 0, modes = 0, ballots = 0, mul24 = 0;
      for (uint32_t i = 0; i < size / 8; ++i) {
         struct v3d_qpu_instr op;
         if (!v3d_qpu_instr_unpack(dev->devinfo, code[i], &op) ||
             op.type != V3D_QPU_INSTR_TYPE_ALU) continue;
         dots += op.alu.mul.op == V3D_QPU_M_V8DOT;
         mul24 += op.alu.mul.op == V3D_QPU_M_UMUL24_RTOP0;
         ballots += op.alu.add.op == V3D_QPU_A_BALLOT;
         switch (op.alu.add.op) {
         case V3D_QPU_A_SETNNMODE_UU: modes |= 1; break;
         case V3D_QPU_A_SETNNMODE_SS: modes |= 2; break;
         case V3D_QPU_A_SETNNMODE_SU: modes |= 4; break;
         case V3D_QPU_A_SETNNMODE_US: modes |= 8; break;
         default: break;
         }
      }
      printf("QSTATS %s %016llx words=%u strategy=%u spills=%u fills=%u cached=%u compile_us=%llu "
             "v8dot=%u modes=%x ballot=%u mul24=%u\n", name, (unsigned long long)hsh, size / 8,
             pd->compile_strategy_idx, pd->tmu_spills, pd->tmu_fills, cached,
             (unsigned long long)(compiler_ns / 1000), dots, modes, ballots, mul24);
      fflush(stdout);
#endif
   }
   out->stage = nir->info.stage;
   out->prog_data = pd;
   bool ok = upload(dev, out, code, size, name);
   const uint64_t *code_copy = code;
   if (log) {
      fprintf(log, "[%s] %u QPU instructions, %u threads, %u uniforms, spill %u bytes\n",
              name, size / 8, pd->threads, pd->uniforms.count, pd->spill_size);
      if (nir->info.stage == MESA_SHADER_FRAGMENT) {
         const struct v3d_fs_prog_data *fpd = (const void *)pd;
         uint32_t thrsw = 0, first_thrsw = ~0u, first_tlbr = ~0u;
         for (uint32_t i = 0; i < size / 8; i++) {
            struct v3d_qpu_instr in;
            if (!v3d_qpu_instr_unpack(dev->devinfo, code_copy[i], &in))
               continue;
            if (in.sig.thrsw) { thrsw++; if (first_thrsw == ~0u) first_thrsw = i; }
            if ((in.sig.ldtlb || in.sig.ldtlbu) && first_tlbr == ~0u)
               first_tlbr = i;
         }
         fprintf(log, "[%s] fs: lock_scoreboard_on_first_thrsw %d, %u thrsw (first at %d), first tlb read at %d\n",
                 name, fpd->lock_scoreboard_on_first_thrsw, thrsw, (int)first_thrsw, (int)first_tlbr);
      }
   }
   free(code);
   return ok;
}

static bool
pipeline_compile(struct mf_device *dev, nir_shader *vs, nir_shader *fs,
                 uint32_t num_vattrs, const uint8_t *vattr_components,
                 bool swap_rb, bool blend, int rt_mode, bool depth_only, uint32_t tex_32bit_mask,
                 const enum mf_format *rt_formats, uint32_t nrt,
                 struct mf_render_pipeline *out, FILE *log);

/* Format the FS key describes a general target with (the tile buffer holds
 * RGBA for BGRA targets: the load/store packets swap). */
static enum pipe_format
rt_pipe_format(enum mf_format f, bool *is_f32, bool *is_uint)
{
   *is_f32 = false;
   *is_uint = false;
   switch (f) {
   case MF_FORMAT_RGBA16F:       return PIPE_FORMAT_R16G16B16A16_FLOAT;
   case MF_FORMAT_RG16F:         return PIPE_FORMAT_R16G16_FLOAT;
   case MF_FORMAT_R16F:          return PIPE_FORMAT_R16_FLOAT;
   case MF_FORMAT_RGBA32F:       *is_f32 = true; return PIPE_FORMAT_R32G32B32A32_FLOAT;
   case MF_FORMAT_RG32F:         *is_f32 = true; return PIPE_FORMAT_R32G32_FLOAT;
   case MF_FORMAT_R32F:          *is_f32 = true; return PIPE_FORMAT_R32_FLOAT;
   case MF_FORMAT_R8_UNORM:      return PIPE_FORMAT_R8_UNORM;
   case MF_FORMAT_RG8_UNORM:     return PIPE_FORMAT_R8G8_UNORM;
   case MF_FORMAT_BGR10A2_UNORM:
   case MF_FORMAT_RGB10A2_UNORM: return PIPE_FORMAT_R10G10B10A2_UNORM;
   case MF_FORMAT_RG11B10F:      return PIPE_FORMAT_R11G11B10_FLOAT;
   case MF_FORMAT_RGBA8_SRGB:
   case MF_FORMAT_BGRA8_SRGB:    return PIPE_FORMAT_R8G8B8A8_SRGB;
   case MF_FORMAT_RG16_UINT:     *is_uint = true; return PIPE_FORMAT_R16G16_UINT;
   case MF_FORMAT_BGR10_XR:
   case MF_FORMAT_R32_UINT:      *is_uint = true; return PIPE_FORMAT_R32_UINT;
   case MF_FORMAT_R8_UINT:       *is_uint = true; return PIPE_FORMAT_R8_UINT;
   default:                      return PIPE_FORMAT_R8G8B8A8_UNORM;
   }
}

bool
mf_pipeline_compile_targets(struct mf_device *dev, struct nir_shader *vs, struct nir_shader *fs,
                            uint32_t num_vattrs, const uint8_t *vattr_components,
                            const enum mf_format *rt_formats, uint32_t nrt, uint32_t tex_32bit_mask,
                            struct mf_render_pipeline *out, FILE *log)
{
   static const enum mf_format none = MF_FORMAT_RGBA8_UNORM;
   return pipeline_compile(dev, vs, fs, num_vattrs, vattr_components, false, false, 0, nrt == 0, tex_32bit_mask,
                           nrt ? rt_formats : &none, nrt, out, log);
}

bool
mf_pipeline_compile(struct mf_device *dev, nir_shader *vs, nir_shader *fs,
                    uint32_t num_vattrs, const uint8_t *vattr_components,
                    bool swap_rb, bool blend, struct mf_render_pipeline *out, FILE *log)
{
   return pipeline_compile(dev, vs, fs, num_vattrs, vattr_components, swap_rb, blend, 0, false, 0, NULL, 0, out, log);
}

bool
mf_pipeline_compile_uint(struct mf_device *dev, nir_shader *vs, nir_shader *fs,
                         uint32_t num_vattrs, const uint8_t *vattr_components,
                         struct mf_render_pipeline *out, FILE *log)
{
   return pipeline_compile(dev, vs, fs, num_vattrs, vattr_components, false, false, 1, false, 0, NULL, 0, out, log);
}

bool
mf_pipeline_compile_xr10_2p(struct mf_device *dev, nir_shader *vs, nir_shader *fs,
                            uint32_t num_vattrs, const uint8_t *vattr_components,
                            struct mf_render_pipeline *out, FILE *log)
{
   return pipeline_compile(dev, vs, fs, num_vattrs, vattr_components, false, false, 2, false, 0, NULL, 0, out, log);
}

bool
mf_pipeline_compile_3d(struct mf_device *dev, struct nir_shader *vs, struct nir_shader *fs,
                       uint32_t num_vattrs, const uint8_t *vattr_components,
                       bool swap_rb, bool blend, bool depth_only, uint32_t tex_32bit_mask,
                       struct mf_render_pipeline *out, FILE *log)
{
   return pipeline_compile(dev, vs, fs, num_vattrs, vattr_components, swap_rb, blend, 0,
                           depth_only, tex_32bit_mask, NULL, 0, out, log);
}

static int
fs_input_cmp(const void *a, const void *b, void *ctx)
{
   (void)ctx;
   const nir_variable *va = *(nir_variable *const *)a, *vb = *(nir_variable *const *)b;
   /* nir_to_vir.c driver_location_compare */
   return va->data.driver_location == vb->data.driver_location ?
          va->data.location_frac - vb->data.location_frac :
          va->data.driver_location - vb->data.driver_location;
}

/* The input slots v3d_compile will give a prepared FS, worked out before it
 * is compiled so the render VS can be compiled alongside: nir_to_vir.c
 * ntq_setup_fs_inputs() walks the input variables sorted by driver location
 * (sorted here the same way, on a copy) and takes one slot per component
 * read through ldvary; gl_FragCoord, point coordinates and the implicit
 * primitive ID take none. v3d_compile leaves FS input variables alone, but
 * callers still compare the prediction with the compiled FS
 * (mf_pipeline_fs_inputs_equal) and only use what matches. */
static void
fs_predict_inputs(nir_shader *fs, const struct v3d_fs_key *key, struct mf_fs_inputs *in)
{
   memset(in, 0, sizeof(*in));
   unsigned nvars = 0;
   nir_foreach_shader_in_variable(var, fs)
      nvars++;
   nir_variable **vars = malloc((nvars ? nvars : 1) * sizeof(*vars));
   if (!vars)
      return;
   unsigned i = 0;
   nir_foreach_shader_in_variable(var, fs)
      vars[i++] = var;
   util_qsort_r(vars, nvars, sizeof(*vars), fs_input_cmp, NULL);
   bool ok = true;
#define MF_ADD_SLOT(loc, comp)                                                         \
   do {                                                                                \
      if (in->n >= V3D_MAX_FS_INPUTS) { ok = false; break; }                          \
      in->slots[in->n++] = v3d_slot_from_slot_and_component((loc), (comp)).slot_and_component; \
   } while (0)
   for (i = 0; i < nvars && ok; i++) {
      const nir_variable *var = vars[i];
      const unsigned var_len = glsl_count_vec4_slots(var->type, false, false);
      if (var->data.location == VARYING_SLOT_POS)
         continue;
      if (var->data.location == VARYING_SLOT_PRIMITIVE_ID && !key->has_gs)
         continue;
      /* util_varying_is_point_coord() (gallium/auxiliary/util/u_helpers.h) */
      if (var->data.location == VARYING_SLOT_PNTC ||
          (var->data.location >= VARYING_SLOT_TEX0 && var->data.location <= VARYING_SLOT_TEX7 &&
           (key->point_sprite_mask & (1u << (var->data.location - VARYING_SLOT_TEX0)))))
         continue;
      if (var->data.compact) {
         for (unsigned j = 0; j < var_len && ok; j++)
            MF_ADD_SLOT(var->data.location + j / 4, var->data.location_frac + j % 4);
      } else {
         const unsigned nelem = glsl_type_is_struct(glsl_without_array(var->type)) ?
                                4 : glsl_get_vector_elements(var->type);
         for (unsigned j = 0; j < var_len && ok; j++)
            for (unsigned k = 0; k < nelem && ok; k++)
               MF_ADD_SLOT(var->data.location + j, var->data.location_frac + k);
      }
   }
#undef MF_ADD_SLOT
   free(vars);
   in->valid = ok;
}
_Static_assert(sizeof(((struct mf_fs_inputs *)0)->slots) == V3D_MAX_FS_INPUTS, "mf_fs_inputs size");

/* [[sample_mask]] of a fragment stage for single-sampled passes: Metal keeps the fragment when
 * bit 0 (its one sample) is set; V3D ANDs the whole value into the coverage mask (SETMSF), so
 * bit 0 becomes all bits */
static bool
lower_single_sample_mask(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
   (void)data;
   if (in->intrinsic != nir_intrinsic_store_output ||
       nir_intrinsic_io_semantics(in).location != FRAG_RESULT_SAMPLE_MASK)
      return false;
   b->cursor = nir_before_instr(&in->instr);
   nir_def *v = in->src[0].ssa;
   nir_src_rewrite(&in->src[0], nir_bcsel(b, nir_ine_imm(b, nir_iand_imm(b, v, 1), 0), nir_imm_int(b, ~0),
                                          nir_imm_int(b, 0)));
   return true;
}

static bool
lower_sample_count(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
   if (in->intrinsic != nir_intrinsic_load_rasterization_samples_amd)
      return false;
   b->cursor = nir_before_instr(&in->instr);
   nir_def_replace(&in->def, nir_imm_int(b, *(const bool *)data ? V3D_MAX_SAMPLES : 1));
   return true;
}

/* alphaToOneEnabled: colour output 0's alpha is written as 1, at any sample count, the other
 * outputs' alpha as the shader computes it (measured on Apple GPUs). The V3D compiler's
 * sample_alpha_to_one would set every target's. */
static bool
lower_alpha_to_one(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
   (void)data;
   if (in->intrinsic != nir_intrinsic_store_output ||
       nir_intrinsic_io_semantics(in).location != FRAG_RESULT_DATA0)
      return false;
   nir_def *v = in->src[0].ssa;
   const unsigned first = nir_intrinsic_component(in);
   if (first > 3 || first + v->num_components <= 3 || !(nir_intrinsic_write_mask(in) & (1u << (3 - first))))
      return false;
   b->cursor = nir_before_instr(&in->instr);
   nir_def *c[4];
   for (unsigned i = 0; i < v->num_components; i++)
      c[i] = first + i == 3 ? nir_imm_floatN_t(b, 1.0, v->bit_size) : nir_channel(b, v, i);
   nir_src_rewrite(&in->src[0], nir_vec(b, c, v->num_components));
   return true;
}

static bool
fs_stage(struct mf_device *dev, nir_shader *fs,
         uint32_t num_vattrs, const uint8_t *vattr_components,
         bool swap_rb, bool blend, int rt_mode, bool depth_only, uint32_t tex_32bit_mask,
         const enum mf_format *rt_formats, uint32_t nrt, const struct mf_fs_ms *ms,
         mf_fs_inputs_cb inputs_cb, void *cb_ctx,
         struct mf_render_pipeline *out, FILE *log)
{
   memset(out, 0, sizeof(*out));
   out->num_vattrs = num_vattrs;
   for (uint32_t i = 0; i < num_vattrs && i < 16; i++)
      out->vattr_components[i] = vattr_components[i];
   out->blend_enable = blend;
   out->rt_uint = rt_mode != 0;

   /* Fragment shader first: the VS key needs the FS input slots. */
   bool msaa = ms && ms->msaa;
   NIR_PASS(_, fs, nir_shader_intrinsics_pass, lower_sample_count, nir_metadata_control_flow, &msaa);
   prepare_nir(fs);
   if (!msaa && (fs->info.outputs_written & BITFIELD64_BIT(FRAG_RESULT_SAMPLE_MASK)))
      NIR_PASS(_, fs, nir_shader_intrinsics_pass, lower_single_sample_mask, nir_metadata_control_flow, NULL);
   /* alpha to one with output 0 the only colour output: the compiler's (at the TLB write, after
    * alpha to coverage read the shader's alpha); with more outputs: output 0's alone (mfrp
    * refuses that together with alpha to coverage) */
   const uint64_t data_out = fs->info.outputs_written & BITFIELD64_RANGE(FRAG_RESULT_DATA0, 8);
   const bool a2one_tlb = ms && ms->alpha_to_one && !(data_out & ~BITFIELD64_BIT(FRAG_RESULT_DATA0));
   if (ms && ms->alpha_to_one && !a2one_tlb)
      NIR_PASS(_, fs, nir_shader_intrinsics_pass, lower_alpha_to_one, nir_metadata_control_flow, NULL);
   struct v3d_fs_key fk;
   memset(&fk, 0, sizeof(fk));
   fk.base.sampler_is_32b = tex_32bit_mask;
   fk.base.is_last_geometry_stage = true;
   fk.cbufs = (depth_only || fs->info.outputs_written == 0) ? 0x0 : (rt_mode == 2 ? 0x3 : 0x1);
   fk.swap_color_rb = swap_rb ? 0x1 : 0x0;
   /* A zeroed key means PIPE_LOGICOP_CLEAR (0): the compiler would then read
    * the TLB and write 0. Metal has no logic ops: always COPY. */
   fk.logicop_func = PIPE_LOGICOP_COPY;
   /* RT 0 format, needed by framebuffer fetch (TLB reads, nir_to_vir.c
    * vir_emit_tlb_color_read). BGRA surfaces are swapped by the TLB
    * load/store packets, so the shader sees RGBA. */
   fk.color_fmt[0].format = rt_mode != 0 ? PIPE_FORMAT_R32_UINT : PIPE_FORMAT_R8G8B8A8_UNORM;
   for (int i = 0; i < 4; i++)
      fk.color_fmt[0].swizzle[i] = i;
   if (rt_mode == 2) {
      fk.color_fmt[1].format = PIPE_FORMAT_R8_UINT;
      for (int i = 0; i < 4; i++)
         fk.color_fmt[1].swizzle[i] = i;
      fk.f32_color_rb = 0x3;
   } else if (rt_mode == 1) {
      fk.f32_color_rb = 0x1;
   }
   if (rt_formats && nrt) {
      /* general targets: FS output n -> target n */
      fk.cbufs = 0;
      fk.swap_color_rb = 0;
      for (uint32_t i = 0; i < nrt && i < V3D_MAX_DRAW_BUFFERS; i++) {
         bool f32, uint_;
         fk.color_fmt[i].format = rt_pipe_format(rt_formats[i], &f32, &uint_);
         for (int c = 0; c < 4; c++)
            fk.color_fmt[i].swizzle[c] = c;
         if (fs->info.outputs_written & BITFIELD64_BIT(FRAG_RESULT_DATA0 + i))
            fk.cbufs |= 1u << i;
         /* Write UNorm8 colors as float32 to avoid rounding twice through fp16.
          * Targets stored as fp16 in the tile buffer can use half-precision writes. */
         if (f32 || uint_ || rt_formats[i] == MF_FORMAT_RGBA8_UNORM || rt_formats[i] == MF_FORMAT_BGRA8_UNORM ||
             rt_formats[i] == MF_FORMAT_R8_UNORM || rt_formats[i] == MF_FORMAT_RG8_UNORM)
            fk.f32_color_rb |= 1u << i;
      }
   }
   fk.is_points = ms && ms->points;
   /* Mesa lowers the enabled clip planes to interpolated inputs and discards. */
   fk.ucp_enables = ms ? (1u << ms->clip_distances) - 1 : 0;
   if (ms && ms->msaa) {
      /* 4x passes (nir_to_vir.c): TLB colour writes go to the covered samples, [[sample_id]] /
       * sample interpolation / interpolate-at-sample use the sample offsets, alpha to coverage
       * ANDs output 0's alpha (FTOC) into the coverage mask at the end of the shader */
      fk.msaa = true;
      fk.sample_alpha_to_coverage = ms->alpha_to_coverage;
   }
   fk.sample_alpha_to_one = a2one_tlb;
   /* Clip inputs are added during compilation, after input prediction. */
   if (inputs_cb && !fk.ucp_enables) {
      struct mf_fs_inputs in;
      fs_predict_inputs(fs, &fk, &in);
      inputs_cb(cb_ctx, &in);
   }
   bool ok = compile_one(dev, fs, &fk.base, &out->fs, 1, "fs", log);
   ralloc_free(fs);
   if (!ok) {
      mf_pipeline_destroy(dev, out);
      return false;
   }
   struct v3d_fs_prog_data *fsd = (struct v3d_fs_prog_data *)out->fs.prog_data;
   /* per-sample shading where the shader asks for it (vir.c: uses_sample_shading), as v3dv's
    * enable_sample_rate_shading = msaa && force_per_sample_msaa */
   out->msaa = fk.msaa;
   out->sample_rate = fk.msaa && fsd->force_per_sample_msaa;
   if (getenv("MF_DUMP_NIR"))
      for (uint32_t i = 0; i < fsd->num_inputs; i++)
         fprintf(stderr, "fs input %u: slot 0x%x\n", i, fsd->input_slots[i].slot_and_component);
   return true;
}

static void destroy_shader(struct mf_device *dev, struct mf_shader *sh);

/* VPM configuration and spill scratch once all three shaders are in place. */
static bool
pipeline_finish(struct mf_device *dev, struct mf_render_pipeline *out, FILE *log)
{
   struct vpm_config bin, ren;
   if (!v3d_compute_vpm_config(dev->devinfo,
                               (struct v3d_vs_prog_data *)out->cs.prog_data,
                               (struct v3d_vs_prog_data *)out->vs.prog_data,
                               out->has_gs ? (struct v3d_gs_prog_data *)out->gs_bin.prog_data : NULL,
                               out->has_gs ? (struct v3d_gs_prog_data *)out->gs.prog_data : NULL, &bin, &ren)) {
      if (log)
         fprintf(log, "v3d_compute_vpm_config failed\n");
      return false;
   }
   out->vpm_bin_As = bin.As; out->vpm_bin_Vc = bin.Vc; out->vpm_bin_Ve = bin.Ve;
   out->vpm_As = ren.As;     out->vpm_Vc = ren.Vc;     out->vpm_Ve = ren.Ve;
   out->vpm_bin_gs_width = bin.gs_width; out->vpm_bin_Gd = bin.Gd; out->vpm_bin_Gv = bin.Gv;
   out->vpm_gs_width = ren.gs_width;     out->vpm_Gd = ren.Gd;     out->vpm_Gv = ren.Gv;
   /* spill scratch: the TIDX the shaders index it with is
    * (core << 6) | (qpu << 2) | thread, so 4 slots per QPU whatever the
    * thread count (v3dv_pipeline.c pipeline_check_spill_size) */
   uint32_t spill = 0;
   const struct mf_shader *sh[5] = { &out->cs, &out->vs, &out->fs, &out->gs_bin, &out->gs };
   for (int i = 0; i < 5; i++)
      if (sh[i]->prog_data && sh[i]->prog_data->spill_size > spill)
         spill = sh[i]->prog_data->spill_size;
   if (spill) {
      out->spill_bo = mf_bo_create_ex(dev, 4 * dev->devinfo->qpu_count * spill, "spill", false);
      if (!out->spill_bo)
         return false;
      out->spill_size_per_thread = spill;
   }
   return true;
}

static bool
vs_writes_psiz(const nir_shader *vs)
{
   return vs->info.outputs_written & BITFIELD64_BIT(VARYING_SLOT_PSIZ);
}

/* Coordinate shader: the VS for the binner, which only computes positions,
 * so it does not depend on the fragment shader. 'vs_bin' is a clone of a VS
 * that went through mf_vs_prepare(); it is consumed. */
static bool
cs_compile(struct mf_device *dev, nir_shader *vs_bin, uint32_t tex_32bit_mask, struct mf_shader *cs, FILE *log)
{
   struct v3d_vs_key ck;
   memset(&ck, 0, sizeof(ck));
   ck.base.sampler_is_32b = tex_32bit_mask;
   ck.base.is_last_geometry_stage = true;
   ck.is_coord = true;
   /* [[point_size]]: into the VPM, where the record's "point size in shaded vertex data"
    * makes V3D take it (v3dv_pipeline.c pipeline_populate_v3d_vs_key) */
   ck.per_vertex_point_size = vs_writes_psiz(vs_bin);
   const bool ok = compile_one(dev, vs_bin, &ck.base, cs, 2, "cs", log);
   ralloc_free(vs_bin);
   cs->is_coord = true;
   return ok;
}

/* Render VS against the compiled FS's inputs (prepared VS, consumed). */
static bool
vs_compile_slots(struct mf_device *dev, nir_shader *vs, uint32_t tex_32bit_mask,
                 const struct v3d_varying_slot *slots, uint32_t nslots, struct mf_shader *out, FILE *log)
{
   struct v3d_vs_key vk;
   memset(&vk, 0, sizeof(vk));
   vk.base.sampler_is_32b = tex_32bit_mask;
   vk.base.is_last_geometry_stage = true;
   vk.per_vertex_point_size = vs_writes_psiz(vs);
   vk.num_used_outputs = nslots;
   for (uint32_t i = 0; i < nslots; i++)
      vk.used_outputs[i] = slots[i];
   const bool ok = compile_one(dev, vs, &vk.base, out, 3, "vs", log);
   ralloc_free(vs);
   return ok;
}

static bool
vs_compile(struct mf_device *dev, nir_shader *vs, uint32_t tex_32bit_mask, struct mf_render_pipeline *out, FILE *log)
{
   const struct v3d_fs_prog_data *fsd = (const struct v3d_fs_prog_data *)out->fs.prog_data;
   return vs_compile_slots(dev, vs, tex_32bit_mask, fsd->input_slots, fsd->num_inputs, &out->vs, log);
}

/* Coordinate + render vertex shader against the compiled FS's inputs.
 * Consumes vs. Does not finish the pipeline. */
static bool
vs_stage(struct mf_device *dev, nir_shader *vs, uint32_t tex_32bit_mask, struct mf_render_pipeline *out, FILE *log)
{
   prepare_nir(vs);
   nir_shader *vs_bin = nir_shader_clone(NULL, vs);
   if (!cs_compile(dev, vs_bin, tex_32bit_mask, &out->cs, log)) {
      ralloc_free(vs);
      return false;
   }
   return vs_compile(dev, vs, tex_32bit_mask, out, log);
}

static bool
pipeline_compile(struct mf_device *dev, nir_shader *vs, nir_shader *fs,
                 uint32_t num_vattrs, const uint8_t *vattr_components,
                 bool swap_rb, bool blend, int rt_mode, bool depth_only, uint32_t tex_32bit_mask,
                 const enum mf_format *rt_formats, uint32_t nrt,
                 struct mf_render_pipeline *out, FILE *log)
{
   if (!fs_stage(dev, fs, num_vattrs, vattr_components, swap_rb, blend, rt_mode, depth_only, tex_32bit_mask,
                 rt_formats, nrt, NULL, NULL, NULL, out, log)) {
      ralloc_free(vs);
      return false;
   }
   if (!vs_stage(dev, vs, tex_32bit_mask, out, log) || !pipeline_finish(dev, out, log)) {
      mf_pipeline_destroy(dev, out);
      return false;
   }
   return true;
}

bool
mf_pipeline_compile_fs_targets(struct mf_device *dev, struct nir_shader *fs,
                               uint32_t num_vattrs, const uint8_t *vattr_components,
                               const enum mf_format *rt_formats, uint32_t nrt, uint32_t tex_32bit_mask,
                               struct mf_render_pipeline *out, FILE *log)
{
   static const enum mf_format none = MF_FORMAT_RGBA8_UNORM;
   return fs_stage(dev, fs, num_vattrs, vattr_components, false, false, 0, nrt == 0, tex_32bit_mask,
                   nrt ? rt_formats : &none, nrt, NULL, NULL, NULL, out, log);
}

bool
mf_pipeline_compile_fs_targets_cb(struct mf_device *dev, struct nir_shader *fs,
                                  uint32_t num_vattrs, const uint8_t *vattr_components,
                                  const enum mf_format *rt_formats, uint32_t nrt, uint32_t tex_32bit_mask,
                                  const struct mf_fs_ms *ms, mf_fs_inputs_cb inputs_cb, void *cb_ctx,
                                  struct mf_render_pipeline *out, FILE *log)
{
   static const enum mf_format none = MF_FORMAT_RGBA8_UNORM;
   return fs_stage(dev, fs, num_vattrs, vattr_components, false, false, 0, nrt == 0, tex_32bit_mask,
                   nrt ? rt_formats : &none, nrt, ms, inputs_cb, cb_ctx, out, log);
}

/* ---- layered rendering --------------------------------------------------------------
 * V3D takes a primitive's layer only from a geometry shader (the GS vertex header, which
 * v3d_nir_lower_io fills from VARYING_SLOT_LAYER, clamping layers past the framebuffer's to 0 -
 * where Apple's GPU puts them too, lay_capture). The vertex function's layer output moves to a
 * free generic varying, and a pass-through GS - v3dv's multiview broadcast GS
 * (pipeline_add_multiview_gs), with the layer read from the first vertex instead of the view
 * index - re-emits each primitive with every other output and that layer. */
static nir_shader *
layer_gs_build(struct mf_device *dev, nir_shader *vs, uint8_t prim, unsigned layer_slot)
{
   const unsigned nv = prim == MF_GS_PRIM_POINTS ? 1 : prim == MF_GS_PRIM_LINES ? 2 : 3;
   nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_GEOMETRY, mf_nir_options(dev), "mf layer gs");
   nir_shader *gs = b.shader;
   gs->info.gs.input_primitive = prim == MF_GS_PRIM_POINTS ? MESA_PRIM_POINTS
                                 : prim == MF_GS_PRIM_LINES ? MESA_PRIM_LINES : MESA_PRIM_TRIANGLES;
   gs->info.gs.output_primitive = prim == MF_GS_PRIM_POINTS ? MESA_PRIM_POINTS
                                  : prim == MF_GS_PRIM_LINES ? MESA_PRIM_LINE_STRIP : MESA_PRIM_TRIANGLE_STRIP;
   gs->info.gs.vertices_in = nv;
   gs->info.gs.vertices_out = nv;
   gs->info.gs.invocations = 1;
   gs->info.gs.active_stream_mask = 0x1;
   nir_variable *in[VARYING_SLOT_MAX], *out[VARYING_SLOT_MAX], *in_layer = NULL;
   unsigned n = 0;
   nir_foreach_shader_out_variable(v, vs) {
      if (n >= VARYING_SLOT_MAX)
         break;
      nir_variable *iv = nir_variable_create(gs, nir_var_shader_in, glsl_array_type(v->type, nv, 0), v->name);
      iv->data.location = v->data.location;
      iv->data.location_frac = v->data.location_frac;
      iv->data.interpolation = v->data.interpolation;
      if (v->data.location == (int)layer_slot) {
         in_layer = iv;
         continue;
      }
      nir_variable *ov = nir_variable_create(gs, nir_var_shader_out, v->type, v->name);
      ov->data.location = v->data.location;
      ov->data.location_frac = v->data.location_frac;
      ov->data.interpolation = v->data.interpolation;
      in[n] = iv;
      out[n++] = ov;
   }
   nir_variable *ol = nir_variable_create(gs, nir_var_shader_out, glsl_uint_type(), "layer");
   ol->data.location = VARYING_SLOT_LAYER;
   ol->data.interpolation = INTERP_MODE_FLAT;
   nir_def *layer = in_layer ? nir_load_deref(&b, nir_build_deref_array_imm(&b, nir_build_deref_var(&b, in_layer), 0))
                             : nir_imm_int(&b, 0);
   if (layer->bit_size != 32)
      layer = nir_u2u32(&b, layer);
   if (in_layer && prim == MF_GS_PRIM_TRIANGLE_STRIP) {
      /* an odd triangle of a strip comes in as (i + 1, i, i + 2): vertex i is input 1 (the
       * primitive ID counts the strip's triangles, from 0 for each instance) */
      nir_def *l1 = nir_load_deref(&b, nir_build_deref_array_imm(&b, nir_build_deref_var(&b, in_layer), 1));
      if (l1->bit_size != 32)
         l1 = nir_u2u32(&b, l1);
      nir_def *odd = nir_i2b(&b, nir_iand_imm(&b, nir_load_primitive_id(&b), 1));
      layer = nir_bcsel(&b, odd, l1, layer);
   }
   for (unsigned vi = 0; vi < nv; vi++) {
      for (unsigned i = 0; i < n; i++)
         nir_copy_deref(&b, nir_build_deref_var(&b, out[i]),
                        nir_build_deref_array_imm(&b, nir_build_deref_var(&b, in[i]), vi));
      nir_store_var(&b, ol, layer, 0x1);
      nir_emit_vertex(&b, 0);
   }
   nir_end_primitive(&b, 0);
   /* v3dv preprocess_nir + lower_gs_io */
   gs->info.separate_shader = true;
   NIR_PASS(_, gs, nir_lower_var_copies);
   NIR_PASS(_, gs, nir_lower_io_array_vars_to_elements_no_indirects, false);
   nir_assign_io_var_locations(gs, nir_var_shader_in);
   nir_assign_io_var_locations(gs, nir_var_shader_out);
   NIR_PASS(_, gs, nir_lower_vars_to_ssa);
   NIR_PASS(_, gs, nir_lower_system_values);
   NIR_PASS(_, gs, nir_lower_alu_to_scalar, NULL, NULL);
   v3d_optimize_nir(NULL, gs);
   nir_shader_gather_info(gs, nir_shader_get_entrypoint(gs));
   return gs;
}

static void
slots_from(const struct v3d_varying_slot *in, uint32_t n, struct v3d_varying_slot *out, uint8_t *nout)
{
   for (uint32_t i = 0; i < n; i++)
      out[i] = in[i];
   *nout = (uint8_t)n;
}

bool
mf_pipeline_compile_layered_vertex(struct mf_device *dev, struct nir_shader *vs, uint8_t gs_prim,
                                   struct mf_render_pipeline *out, FILE *log)
{
   const struct v3d_fs_prog_data *fsd = (const struct v3d_fs_prog_data *)out->fs.prog_data;
   if (!fsd || fsd->uses_pid) {
      if (log)
         fprintf(log, "layered vertex stage: %s\n", fsd ? "[[primitive_id]] with [[render_target_array_index]] is "
                                                         "not supported (the layer geometry shader does not pass it)"
                                                       : "no fragment stage");
      ralloc_free(vs);
      return false;
   }
   /* the layer output moves to a generic varying the VS may write (the highest free one) */
   uint64_t used = 0;
   nir_variable *lv = NULL;
   nir_foreach_shader_out_variable(v, vs) {
      if (v->data.location == VARYING_SLOT_LAYER)
         lv = v;
      else if (v->data.location >= 0 && v->data.location < 64)
         used |= 1ull << v->data.location;
   }
   int slot = -1;
   for (int sl = VARYING_SLOT_VAR31; sl >= VARYING_SLOT_VAR0 && slot < 0; sl--)
      if (!(used & (1ull << sl)))
         slot = sl;
   if (!lv || slot < 0) {
      if (log)
         fprintf(log, "layered vertex stage: %s\n", lv ? "no free varying for the layer" : "no layer output");
      ralloc_free(vs);
      return false;
   }
   lv->data.location = slot;
   lv->data.interpolation = INTERP_MODE_FLAT;
   nir_shader_gather_info(vs, nir_shader_get_entrypoint(vs));
   /* [[point_size]]: the GS passes it on (layer_gs_build copies every VS output) */
   const bool psiz = vs_writes_psiz(vs);

   nir_shader *gs = layer_gs_build(dev, vs, gs_prim, (unsigned)slot);
   nir_shader *gs_bin = nir_shader_clone(NULL, gs);
   struct v3d_gs_key gk;
   memset(&gk, 0, sizeof(gk));
   gk.base.is_last_geometry_stage = true;
   gk.per_vertex_point_size = psiz;
   slots_from(fsd->input_slots, fsd->num_inputs, gk.used_outputs, &gk.num_used_outputs);
   bool ok = compile_one(dev, gs, &gk.base, &out->gs, 5, "gs", log);
   ralloc_free(gs);
   struct v3d_gs_key gbk;
   memset(&gbk, 0, sizeof(gbk));
   gbk.base.is_last_geometry_stage = true;
   gbk.is_coord = true;
   gbk.per_vertex_point_size = psiz;
   ok = ok && compile_one(dev, gs_bin, &gbk.base, &out->gs_bin, 6, "gs_bin", log);
   ralloc_free(gs_bin);
   if (!ok) {
      ralloc_free(vs);
      return false;
   }
   const struct v3d_gs_prog_data *gsd = (const void *)out->gs.prog_data, *gsbd = (const void *)out->gs_bin.prog_data;
   /* coordinate shader: the VS feeding the GS bin program */
   nir_shader *vs_bin = nir_shader_clone(NULL, vs);
   struct v3d_vs_key ck;
   memset(&ck, 0, sizeof(ck));
   ck.base.sampler_is_32b = 0;
   ck.is_coord = true;
   ck.per_vertex_point_size = psiz;
   slots_from(gsbd->input_slots, gsbd->num_inputs, ck.used_outputs, &ck.num_used_outputs);
   ok = compile_one(dev, vs_bin, &ck.base, &out->cs, 2, "cs", log);
   ralloc_free(vs_bin);
   out->cs.is_coord = true;
   struct v3d_vs_key vk;
   memset(&vk, 0, sizeof(vk));
   vk.base.sampler_is_32b = 0;
   vk.per_vertex_point_size = psiz;
   slots_from(gsd->input_slots, gsd->num_inputs, vk.used_outputs, &vk.num_used_outputs);
   ok = ok && compile_one(dev, vs, &vk.base, &out->vs, 3, "vs", log);
   ralloc_free(vs);
   out->has_gs = true;
   out->gs_prim = gs_prim;
   if (!ok || !pipeline_finish(dev, out, log)) {
      mf_pipeline_destroy(dev, out);
      return false;
   }
   return true;
}

bool
mf_pipeline_compile_vs_stage(struct mf_device *dev, struct nir_shader *vs, struct mf_render_pipeline *out,
                             FILE *log)
{
   if (!vs_stage(dev, vs, 0, out, log) || !pipeline_finish(dev, out, log)) {
      mf_pipeline_destroy(dev, out);
      return false;
   }
   return true;
}

void
mf_vs_prepare(struct nir_shader *vs)
{
   prepare_nir(vs);
}

bool
mf_pipeline_compile_cs(struct mf_device *dev, struct nir_shader *vs_bin, struct mf_shader *cs, FILE *log)
{
   memset(cs, 0, sizeof(*cs));
   if (cs_compile(dev, vs_bin, 0, cs, log))
      return true;
   destroy_shader(dev, cs);
   return false;
}

bool
mf_pipeline_compile_vs_with_cs(struct mf_device *dev, struct nir_shader *vs, struct mf_shader *cs,
                               struct mf_render_pipeline *out, FILE *log)
{
   out->cs = *cs;
   memset(cs, 0, sizeof(*cs));
   if (!vs_compile(dev, vs, 0, out, log) || !pipeline_finish(dev, out, log)) {
      mf_pipeline_destroy(dev, out);
      return false;
   }
   return true;
}

bool
mf_vs_compile_for_inputs(struct mf_device *dev, struct nir_shader *vs, const struct mf_fs_inputs *in,
                         struct mf_shader *vs_out, FILE *log)
{
   memset(vs_out, 0, sizeof(*vs_out));
   struct v3d_varying_slot slots[V3D_MAX_FS_INPUTS];
   for (uint32_t i = 0; i < in->n; i++)
      slots[i].slot_and_component = in->slots[i];
   if (vs_compile_slots(dev, vs, 0, slots, in->n, vs_out, log))
      return true;
   destroy_shader(dev, vs_out);
   return false;
}

bool
mf_pipeline_fs_inputs_equal(const struct mf_render_pipeline *fs_only, const struct mf_fs_inputs *in)
{
   const struct v3d_fs_prog_data *fsd = (const struct v3d_fs_prog_data *)fs_only->fs.prog_data;
   if (!fsd || !in->valid || fsd->num_inputs != in->n)
      return false;
   for (uint32_t i = 0; i < in->n; i++)
      if (fsd->input_slots[i].slot_and_component != in->slots[i])
         return false;
   return true;
}

bool
mf_pipeline_finish_vertex(struct mf_device *dev, struct mf_shader *cs, struct mf_shader *vs,
                          struct mf_render_pipeline *out, FILE *log)
{
   out->cs = *cs;
   out->vs = *vs;
   memset(cs, 0, sizeof(*cs));
   memset(vs, 0, sizeof(*vs));
   if (!pipeline_finish(dev, out, log)) {
      mf_pipeline_destroy(dev, out);
      return false;
   }
   return true;
}

void
mf_shader_destroy(struct mf_device *dev, struct mf_shader *sh)
{
   destroy_shader(dev, sh);
}

bool
mf_pipeline_vs_compatible(const struct mf_render_pipeline *a, const struct mf_render_pipeline *b)
{
   const struct v3d_fs_prog_data *fa = (const void *)a->fs.prog_data, *fb = (const void *)b->fs.prog_data;
   if (!fa || !fb || !a->vs.prog_data || a->vs_borrowed || fa->num_inputs != fb->num_inputs)
      return false;
   for (uint32_t i = 0; i < fa->num_inputs; i++)
      if (fa->input_slots[i].slot_and_component != fb->input_slots[i].slot_and_component)
         return false;
   return true;
}

bool
mf_pipeline_borrow_vs(struct mf_device *dev, struct mf_render_pipeline *out, const struct mf_render_pipeline *from,
                      FILE *log)
{
   out->cs = from->cs;
   out->vs = from->vs;
   out->vs_borrowed = true;
   if (!pipeline_finish(dev, out, log)) {
      mf_pipeline_destroy(dev, out);
      return false;
   }
   return true;
}

static void
destroy_shader(struct mf_device *dev, struct mf_shader *sh)
{
   if (sh->bo)
      mf_bo_destroy(dev, sh->bo);
   if (sh->prog_data)
      ralloc_free(sh->prog_data);
   memset(sh, 0, sizeof(*sh));
}

void
mf_pipeline_destroy(struct mf_device *dev, struct mf_render_pipeline *p)
{
   if (p->vs_borrowed) {
      memset(&p->cs, 0, sizeof(p->cs));
      memset(&p->vs, 0, sizeof(p->vs));
      p->vs_borrowed = false;
   }
   destroy_shader(dev, &p->cs);
   destroy_shader(dev, &p->vs);
   destroy_shader(dev, &p->fs);
   destroy_shader(dev, &p->gs_bin);
   destroy_shader(dev, &p->gs);
   p->has_gs = false;
   if (p->spill_bo)
      mf_bo_destroy(dev, p->spill_bo);
   p->spill_bo = NULL;
}

/* the hardware delivers 16-bit group numbers that start at 0 in every slice (cs_run_sliced); Metal allows
 * 32 bits. The slice's start comes as a uniform, so the hardware's own offset (CSD_CFG0..2) stays 0. */
static bool
add_group_base(nir_builder *b, nir_intrinsic_instr *in, void *data)
{
   if (in->intrinsic != nir_intrinsic_load_workgroup_id)
      return false;
   b->cursor = nir_after_instr(&in->instr);
   nir_def *sum = nir_iadd(b, &in->def, nir_load_base_workgroup_id(b, in->def.bit_size));
   nir_def_rewrite_uses_after(&in->def, sum);
   return true;
}

bool
mf_compute_compile(struct mf_device *dev, struct nir_shader *cs, uint32_t tex_32bit_mask,
                   struct mf_compute_pipeline *out, FILE *log)
{
   memset(out, 0, sizeof(*out));
   cs->info.separate_shader = true;
   if (!cs->info.shared_memory_explicit_layout) {
      NIR_PASS(_, cs, nir_lower_vars_to_explicit_types, nir_var_mem_shared,
               glsl_get_natural_size_align_bytes);
   }
   NIR_PASS(_, cs, nir_lower_explicit_io, nir_var_mem_shared, nir_address_format_32bit_offset);
   if (cs->info.shared_size > 0 && !cs->info.workgroup_size_variable &&
       cs->info.workgroup_size[0] * cs->info.workgroup_size[1] * cs->info.workgroup_size[2] > 0) {
      /* Zero-initialize each workgroup's shared-memory slice on the GPU at shader
       * entry (16-byte vectorized stores + workgroup barrier) so csd_shared_bo
       * can stay unmapped (need_map=false, zero CPU memset/civac) and be capped
       * to V3D's wg_in_mem slot count with zero cross-workgroup stale data. */
      cs->info.shared_size = (cs->info.shared_size + 15u) & ~15u;
      NIR_PASS(_, cs, nir_zero_initialize_shared_memory, cs->info.shared_size, 16u);
   }
   const struct nir_lower_compute_system_values_options cs_opts = {
      /* add_group_base() below adds it, for the group's and the thread's position */
      .has_base_workgroup_id = false,
   };
   NIR_PASS(_, cs, nir_lower_compute_system_values, &cs_opts);
   NIR_PASS(_, cs, nir_shader_intrinsics_pass, add_group_base, nir_metadata_control_flow, NULL);
   NIR_PASS(_, cs, nir_lower_vars_to_ssa);
   NIR_PASS(_, cs, nir_lower_system_values);
   NIR_PASS(_, cs, nir_lower_alu_to_scalar, NULL, NULL);
   keep_half_roundings(cs);
   v3d_optimize_nir(NULL, cs);
   nir_shader_gather_info(cs, nir_shader_get_entrypoint(cs));

   struct v3d_key key;
   memset(&key, 0, sizeof(key));
   key.sampler_is_32b = tex_32bit_mask;
   bool ok = compile_one(dev, cs, &key, &out->cs, 4, "comp", log);
   ralloc_free(cs);
   if (!ok) {
      mf_compute_destroy(dev, out);
      return false;
   }
   const struct v3d_compute_prog_data *cpd = (const void *)out->cs.prog_data;
   out->local_size[0] = cpd->local_size[0];
   out->local_size[1] = cpd->local_size[1];
   out->local_size[2] = cpd->local_size[2];
   out->shared_size = cpd->shared_size;
   /* Kernels the register allocator cannot fit (CoreImage's long blur filters) spill to TMU
    * scratch: 4 slots per QPU, indexed by TIDX like the render pipelines' (and v3dv's
    * pipeline_check_spill_size, which covers compute pipelines too). */
   if (out->cs.prog_data->spill_size) {
      out->spill_size_per_thread = out->cs.prog_data->spill_size;
      out->spill_bo = mf_bo_create_ex(dev, 4 * dev->devinfo->qpu_count * out->spill_size_per_thread, "csd_spill", false);
      if (!out->spill_bo) {
         if (log)
            fprintf(log, "comp: cannot allocate %u bytes of spill scratch\n",
                    4 * dev->devinfo->qpu_count * out->spill_size_per_thread);
         mf_compute_destroy(dev, out);
         return false;
      }
   }
   return true;
}

void
mf_compute_destroy(struct mf_device *dev, struct mf_compute_pipeline *p)
{
   if (p->spill_bo)
      mf_bo_destroy(dev, p->spill_bo);
   p->spill_bo = NULL;
   p->spill_size_per_thread = 0;
   destroy_shader(dev, &p->cs);
}

void
mf_shader_disasm(struct mf_device *dev, const struct mf_shader *sh, FILE *out)
{
   const uint64_t *code = (const uint64_t *)((const uint8_t *)sh->bo->map + sh->code_offset);
   for (uint32_t i = 0; i < sh->qpu_count; i++) {
      const char *d = v3d_qpu_disasm(dev->devinfo, code[i]);
      fprintf(out, "  %3u: %016llx  %s\n", i, (unsigned long long)code[i], d ? d : "<invalid>");
      ralloc_free((void *)d);
   }
   const struct v3d_uniform_list *u = &sh->prog_data->uniforms;
   fprintf(out, "  uniforms (%u):", u->count);
   for (uint32_t i = 0; i < u->count; i++)
      fprintf(out, " [%u]=%u:0x%x", i, (unsigned)u->contents[i], u->data[i]);
   fprintf(out, "\n");
}

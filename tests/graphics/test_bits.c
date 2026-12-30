/* ctz, clz, popcount, funnel shifts and round through the translator, against Metal's rules.
 * Metal counts within the argument's type and answers that type, so ctz(0) and clz(0)
 * are its width; round gives +0.0 for a zero result, as an Apple GPU does. bits.ll
 * has one kernel per function and width, on constants: after constant folding, the
 * stores hold the answers. */
#include "air2nir.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "compiler/glsl_types.h"
#include "compiler/nir/nir.h"

static int failures;

#define CHECK(cond, ...)                                                    \
   do {                                                                     \
      if (!(cond)) {                                                        \
         failures++;                                                        \
         fprintf(stderr, "FAIL %s:%d: ", __FILE__, __LINE__);               \
         fprintf(stderr, __VA_ARGS__);                                      \
         fprintf(stderr, "\n");                                             \
      }                                                                     \
   } while (0)

static void *
read_file(const char *path, size_t *size)
{
   FILE *f = fopen(path, "rb");
   if (!f)
      return NULL;
   fseek(f, 0, SEEK_END);
   *size = (size_t)ftell(f);
   fseek(f, 0, SEEK_SET);
   void *p = malloc(*size);
   if (fread(p, 1, *size, f) != *size) {
      free(p);
      p = NULL;
   }
   fclose(f);
   return p;
}

static const char *bit_fns[] = { "ctz", "clz", "popcount" };
static const unsigned widths[] = { 8, 16, 32, 64 };
static const unsigned shapes[] = { 1, 2 };
#define NVAL 4

static uint64_t
mask_for(unsigned w)
{
   return w >= 64 ? ~0ull : (1ull << w) - 1;
}

/* value i of width w, in the order bits.ll stores them */
static uint64_t
test_value(unsigned w, unsigned i)
{
   switch (i) {
   case 0: return 0;
   case 1: return 1;
   case 2: return 1ull << (w - 1);
   default: return 0x5A5A5A5A5A5A5A5Aull & mask_for(w);
   }
}

static uint64_t
expect_bit(const char *fn, unsigned w, uint64_t x)
{
   x &= mask_for(w);
   if (!strcmp(fn, "popcount"))
      return (uint64_t)__builtin_popcountll(x);
   if (!strcmp(fn, "ctz"))
      return x ? (uint64_t)__builtin_ctzll(x) : w;
   return x ? (uint64_t)__builtin_clzll(x) - (64 - w) : w;   /* clz */
}

/* One stored result: the raw components of the store's value and their width.
 * A 64-bit result arrives as one store of two 32-bit components (lo, hi) —
 * air2nir splits 64-bit stores for V3D's 32-bit registers. */
struct stored {
   uint64_t comp[4];
   unsigned ncomp, bits;
};

static unsigned
collect_stores(nir_shader *s, struct stored *out, unsigned max)
{
   unsigned n = 0;
   nir_foreach_function_impl(impl, s)
      nir_foreach_block(block, impl)
         nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_intrinsic)
               continue;
            nir_intrinsic_instr *in = nir_instr_as_intrinsic(instr);
            if (in->intrinsic != nir_intrinsic_store_ssbo)
               continue;
            if (n >= max)
               return max + 1;
            nir_def *val = in->src[0].ssa;
            struct stored *st = &out[n++];
            st->ncomp = val->num_components;
            st->bits = val->bit_size;
            for (unsigned c = 0; c < st->ncomp && c < 4; c++) {
               const nir_scalar sc = nir_scalar_resolved(val, c);
               st->comp[c] = nir_scalar_is_const(sc) ? nir_scalar_as_uint(sc) : ~0ull;
            }
         }
   return n;
}

static void
fold(nir_shader *s)
{
   for (unsigned i = 0; i < 64 && nir_opt_constant_folding(s); i++)
      ;
}

static nir_shader *
translate(const void *bc, size_t size, const char *name)
{
   struct mf_air_varyings v = { 0 };
   struct mf_air_info info;
   char err[256] = "";
   /* The translator only takes the NIR options from the device, and they
    * ignore it (mfv3d_shader.c: mf_nir_options), so NULL does. */
   nir_shader *s = mf_air_to_nir(NULL, bc, size, name, NULL, &v, &info, err, sizeof(err));
   if (!s)
      fprintf(stderr, "%s: %s\n", name, err);
   return s;
}

static void
check_bit_kernel(const void *bc, size_t size, const char *fn, unsigned w)
{
   char name[64];
   snprintf(name, sizeof(name), "bits_%s_%u", fn, w);
   nir_shader *s = translate(bc, size, name);
   CHECK(s != NULL, "%s: translation failed", name);
   if (!s)
      return;
   fold(s);

   struct stored st[32] = { 0 };
   const unsigned n = collect_stores(s, st, 32);
   ralloc_free(s);

   /* the expected sequence: for each shape, the calls carry the values
    * cyclically and each component is stored in turn */
   unsigned k = 0, want_n = 0;
   for (unsigned si = 0; si < 2; si++)
      want_n += ((NVAL + shapes[si] - 1) / shapes[si]) * shapes[si];
   CHECK(n == want_n, "%s: %u stores, want %u", name, n, want_n);
   if (n != want_n)
      return;

   for (unsigned si = 0; si < 2; si++) {
      const unsigned c = shapes[si];
      const unsigned ncalls = (NVAL + c - 1) / c;
      for (unsigned call = 0; call < ncalls; call++)
         for (unsigned j = 0; j < c; j++, k++) {
            const unsigned vi = (call * c + j) % NVAL;
            const uint64_t x = test_value(w, vi);
            const uint64_t want = expect_bit(fn, w, x);
            const struct stored *g = &st[k];
            if (w == 64) {
               /* one store of two 32-bit components, lo then hi */
               const bool shape_ok = g->ncomp == 2 && g->bits == 32;
               const uint64_t got = shape_ok ? g->comp[0] | (g->comp[1] << 32) : g->comp[0];
               CHECK(shape_ok && got == want,
                     "%s store %u (shape %u, value %u = 0x%llx): got %u x %u-bit 0x%llx 0x%llx, want one 64-bit store of %llu",
                     name, k, c, vi, (unsigned long long)x, g->ncomp, g->bits,
                     (unsigned long long)g->comp[0], (unsigned long long)g->comp[1],
                     (unsigned long long)want);
            } else {
               CHECK(g->ncomp == 1 && g->bits == w && g->comp[0] == want,
                     "%s store %u (shape %u, value %u = 0x%llx): got %u x %u-bit 0x%llx, want %u-bit %llu",
                     name, k, c, vi, (unsigned long long)x, g->ncomp, g->bits,
                     (unsigned long long)g->comp[0], w, (unsigned long long)want);
            }
         }
   }
}

/* llvm.fshl/fshr: the upper or lower half of hi:lo shifted by n modulo the width */
static uint64_t
expect_funnel(bool right, unsigned w, uint64_t hi, uint64_t lo, unsigned n)
{
   n %= w;
   if (!n)
      return right ? lo : hi;
   return (right ? hi << (w - n) | lo >> n : hi << n | lo >> (w - n)) & mask_for(w);
}

static void
check_funnel_kernel(const void *bc, size_t size, bool right, unsigned w)
{
   char name[64];
   snprintf(name, sizeof(name), "bits_%s_%u", right ? "fshr" : "fshl", w);
   nir_shader *s = translate(bc, size, name);
   CHECK(s != NULL, "%s: translation failed", name);
   if (!s)
      return;
   fold(s);

   struct stored st[16] = { 0 };
   const unsigned n = collect_stores(s, st, 16);
   ralloc_free(s);

   /* two values, one value twice (a rotation), then a vector with the values
    * swapped in its second component and a count for each */
   const uint64_t hi = 0x0123456789ABCDEFull & mask_for(w), lo = 0xF00DFACE12345679ull & mask_for(w);
   const unsigned counts[] = { 0, 5, w - 1, w + 3 };
   uint64_t want[10];
   for (unsigned i = 0; i < 4; i++) {
      want[i] = expect_funnel(right, w, hi, lo, counts[i]);
      want[4 + i] = expect_funnel(right, w, hi, hi, counts[i]);
   }
   want[8] = expect_funnel(right, w, hi, lo, 5);
   want[9] = expect_funnel(right, w, lo, hi, w - 1);
   CHECK(n == 10, "%s: %u stores, want 10", name, n);
   if (n != 10)
      return;
   for (unsigned k = 0; k < n; k++) {
      const struct stored *g = &st[k];
      const bool shape_ok = w == 64 ? g->ncomp == 2 && g->bits == 32 : g->ncomp == 1 && g->bits == w;
      const uint64_t got = w == 64 ? g->comp[0] | (g->comp[1] << 32) : g->comp[0];
      CHECK(shape_ok && got == want[k], "%s store %u: got %u x %u-bit 0x%llx, want 0x%llx", name, k,
            g->ncomp, g->bits, (unsigned long long)got, (unsigned long long)want[k]);
   }
}

static void
check_round_kernel(const void *bc, size_t size, const char *name, unsigned bits,
                   const uint64_t *want, unsigned n)
{
   nir_shader *s = translate(bc, size, name);
   CHECK(s != NULL, "%s: translation failed", name);
   if (!s)
      return;
   fold(s);

   struct stored st[16] = { 0 };
   const unsigned got_n = collect_stores(s, st, 16);
   ralloc_free(s);
   CHECK(got_n == n, "%s: %u stores, want %u", name, got_n, n);
   if (got_n != n)
      return;
   for (unsigned k = 0; k < n; k++) {
      const struct stored *g = &st[k];
      CHECK(g->ncomp == 1 && g->bits == bits && g->comp[0] == want[k],
            "%s store %u: got %u x %u-bit 0x%llx, want %u-bit 0x%llx", name, k,
            g->ncomp, g->bits, (unsigned long long)g->comp[0], bits,
            (unsigned long long)want[k]);
   }
}

int
main(void)
{
   size_t size = 0;
   void *bc = read_file("bits.bc", &size);
   if (!bc) {
      fprintf(stderr, "cannot read bits.bc\n");
      return 1;
   }
   glsl_type_singleton_init_or_ref();

   for (unsigned f = 0; f < 3; f++)
      for (unsigned wi = 0; wi < 4; wi++)
         check_bit_kernel(bc, size, bit_fns[f], widths[wi]);
   if (!failures)
      puts("PASS ctz, clz and popcount at 8, 16, 32 and 64 bits, scalar and vector, count within the type and answer it");

   for (unsigned wi = 0; wi < 4; wi++) {
      check_funnel_kernel(bc, size, false, widths[wi]);
      check_funnel_kernel(bc, size, true, widths[wi]);
   }
   if (!failures)
      puts("PASS funnel shifts and rotations at 8, 16, 32 and 64 bits, scalar and vector, count modulo the width");

   /* round: a zero result is +0.0, also for a negative operand. Bit patterns, so
    * -0.0 and +0.0 are distinct. The float list is -0.0, -0.25, -0.5,
    * 0.49999997 (assembles to 0x3EFFFFFF, the largest float below 0.5:
    * trunc(x + 0.5) rounds the sum to 1.0 and answers 1), 2.5, -2.5 and
    * 8388609.0 (2^23 + 1, exactly representable; trunc(x + 0.5) rounds the
    * sum to 8388610.0). */
   static const uint64_t round_f32[] = {
      0x00000000, 0x00000000, 0xBF800000, 0x00000000,
      0x40400000, 0xC0400000, 0x4B000001,
   };
   check_round_kernel(bc, size, "bits_round_f32", 32, round_f32, 7);
   /* half: the values exactly representable in half (-0.0, -0.25, -0.5, 2.5,
    * -2.5); 0.49999997 rounds to 0.5 and 8388609.0 overflows, so they do not
    * apply. */
   static const uint64_t round_f16[] = { 0x0000, 0x0000, 0xBC00, 0x4200, 0xC200 };
   check_round_kernel(bc, size, "bits_round_f16", 16, round_f16, 5);
   if (!failures)
      puts("PASS round away from zero at halves, with +0.0 for a zero result, in float and half");

   glsl_type_singleton_decref();
   free(bc);
   if (failures) {
      fprintf(stderr, "FAILED: %d failure(s)\n", failures);
      return 1;
   }
   return 0;
}

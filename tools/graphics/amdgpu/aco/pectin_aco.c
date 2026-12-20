/*
 * pectin-aco: compiles a Metal kernel for Polaris (GCN 3, gfx803) into a
 * small "PACO" file that `pectin-amdgpu run-kernel` loads into VRAM and
 * dispatches. The compiler itself is paco_compile.c.
 *
 * Buffers: air2nir names a Metal [[buffer(n)]] argument by its slot n
 * (load_ubo / load_ssbo / store_ssbo / ssbo_atomic with index n). Here those
 * become global memory accesses through a binding table: 32 entries of
 * 16 bytes { address lo, address hi, size in bytes, 0 } whose VRAM address the
 * kernel receives in user SGPRs s[0:1]. s[2:4] hold the grid size in
 * threadgroups, then the hardware appends the threadgroup id (x, y, z), and
 * v0-v2 hold the thread's position in its threadgroup.
 *
 * The threadgroup size is fixed when compiling (--local), as Metal pipelines
 * allow it to vary per dispatch only up to maxTotalThreadsPerThreadgroup.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <llvm-c/BitReader.h>
#include <llvm-c/Core.h>

#include "mfcs_copy_bytes_air.h"
#include "mfcs_fill_buffer_air.h"
#include "paco_compile.h"
#include "../../../../graphics/compositor/mfws.h"
#include "../../../../graphics/polaris/mfws_polaris.h"
#include "../../../../graphics/polaris/air_polaris.h"

static void *
read_file(const char *path, size_t *size)
{
   FILE *f = fopen(path, "rb");
   if (!f)
      return NULL;
   fseek(f, 0, SEEK_END);
   long n = ftell(f);
   fseek(f, 0, SEEK_SET);
   void *p = n > 0 ? malloc((size_t)n) : NULL;
   if (p && fread(p, 1, (size_t)n, f) != (size_t)n) {
      free(p);
      p = NULL;
   }
   fclose(f);
   *size = (size_t)n;
   return p;
}

/* --all: compile every kernel listed in the file's !air.kernel, one line each.
 * For finding what the compiler can't translate yet without running anything. */
static int
compile_all(const void *bitcode, size_t size, const unsigned local[3], const uint32_t *tg_len)
{
   LLVMContextRef ctx = LLVMContextCreate();
   LLVMMemoryBufferRef mb = LLVMCreateMemoryBufferWithMemoryRangeCopy(bitcode, size, "air");
   LLVMModuleRef mod;
   if (LLVMParseBitcodeInContext2(ctx, mb, &mod)) {
      fprintf(stderr, "not an AIR (LLVM bitcode) file\n");
      return 1;
   }
   unsigned n = LLVMGetNamedMetadataNumOperands(mod, "air.kernel");
   LLVMValueRef *nodes = calloc(n ? n : 1, sizeof(*nodes));
   LLVMGetNamedMetadataOperands(mod, "air.kernel", nodes);
   unsigned ok = 0, bad = 0;
   for (unsigned i = 0; i < n; i++) {
      if (LLVMGetMDNodeNumOperands(nodes[i]) < 1)
         continue;
      LLVMValueRef ops[8];
      LLVMGetMDNodeOperands(nodes[i], ops);
      size_t len;
      const char *name = ops[0] ? LLVMGetValueName2(ops[0], &len) : NULL;
      if (!name || !*name)
         continue;
      char err[512] = "";
      struct paco_kernel k;
      if (paco_compile(bitcode, size, name, local, tg_len, false, false, &k, err, sizeof(err))) {
         printf("OK   %s: %u dwords, %u SGPRs, %u VGPRs, scratch %u\n", name, k.h.code_dw, k.h.num_sgprs,
                k.h.num_vgprs, k.h.scratch_bytes_per_wave);
         paco_kernel_free(&k);
         ok++;
      } else {
         printf("FAIL %s: %s\n", name, err);
         bad++;
      }
      fflush(stdout);
   }
   printf("%u kernels compiled, %u failed\n", ok, bad);
   free(nodes);
   LLVMDisposeModule(mod);
   LLVMContextDispose(ctx);
   return bad ? 1 : 0;
}

/* --mfws: compile the RX 580 compositor kernels for common draw kinds (graphics/polaris/mfws_polaris.c) */
static int
compile_mfws(bool print_nir, bool disasm)
{
   static const struct {
      const char *name;
      unsigned op, in0, in1, fmt0, lin0, fmt1, lin1, blend, tf;
      int dst;
   } cases[] = {
      {"fill", MFWS_OP_COLOR, MFWS_IN_WHT, MFWS_IN_WHT, 0, 0, 0, 0, MFWS_BLEND_NONE, 0, MFWS_FMT_RGBA16F},
      {"fill sover", MFWS_OP_COLOR, MFWS_IN_WHT, MFWS_IN_WHT, 0, 0, 0, 0, MFWS_BLEND_SOVER, 0, MFWS_FMT_RGBA16F},
      {"fill state bgra8", MFWS_OP_COLOR, MFWS_IN_WHT, MFWS_IN_WHT, 0, 0, 0, 0, MFWS_BLEND_STATE, 0, MFWS_FMT_BGRA8},
      {"img h4 nearest", MFWS_OP_IMG, MFWS_IN_TEX, MFWS_IN_WHT, MFWS_FMT_RGBA16F_RAW, 0, 0, 0, MFWS_BLEND_NONE, 0, MFWS_FMT_RGBA16F},
      {"img h4 linear sover", MFWS_OP_IMG, MFWS_IN_TEX, MFWS_IN_WHT, MFWS_FMT_RGBA16F, 1, 0, 0, MFWS_BLEND_SOVER, 0, MFWS_FMT_RGBA16F},
      {"img bgra8 linear sover", MFWS_OP_IMG, MFWS_IN_TEX, MFWS_IN_WHT, MFWS_FMT_BGRA8, 1, 0, 0, MFWS_BLEND_SOVER, 0, MFWS_FMT_RGBA16F},
      {"img bgra8 -> bgra8", MFWS_OP_IMG, MFWS_IN_TEX, MFWS_IN_WHT, MFWS_FMT_BGRA8, 0, 0, 0, MFWS_BLEND_SOVER, 0, MFWS_FMT_BGRA8},
      {"img r8 mask", MFWS_OP_IMG, MFWS_IN_AAAA, MFWS_IN_WHT, MFWS_FMT_R8, 1, 0, 0, MFWS_BLEND_SOVER, 0, MFWS_FMT_RGBA16F},
      {"mua", MFWS_OP_MUA, MFWS_IN_TEX, MFWS_IN_TEX, MFWS_FMT_RGBA16F, 1, MFWS_FMT_R8, 1, MFWS_BLEND_SOVER, 0, MFWS_FMT_RGBA16F},
      {"sdf rim", MFWS_OP_SDF_RIM, MFWS_IN_REF, MFWS_IN_WHT, 0, 0, 0, 0, MFWS_BLEND_SOVER, 0, MFWS_FMT_RGBA16F},
      {"glass", MFWS_OP_GLASS, MFWS_IN_WHT, MFWS_IN_WHT, 0, 0, 0, 0, MFWS_BLEND_SOVER, 0, MFWS_FMT_RGBA16F},
      {"blur", MFWS_OP_BLUR, MFWS_IN_TEX, MFWS_IN_WHT, MFWS_FMT_RGBA16F_RAW, 1, 0, 0, MFWS_BLEND_NONE, 0, MFWS_FMT_RGBA16F},
      {"img xr10 sover", MFWS_OP_IMG, MFWS_IN_TEX, MFWS_IN_WHT, MFWS_FMT_BGRA8, 1, 0, 0, MFWS_BLEND_SOVER, 0, MFWS_FMT_XR10},
   };
   int bad = 0;
   for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
      const uint64_t key = mfwsp_key(cases[i].op, cases[i].in0, cases[i].in1, cases[i].fmt0, cases[i].lin0,
                                     cases[i].fmt1, cases[i].lin1, cases[i].blend, cases[i].tf, cases[i].dst);
      char err[512] = "";
      struct paco_kernel k;
      if (!mfwsp_compile(key, cases[i].dst, print_nir, disasm, &k, err, sizeof(err))) {
         printf("%-24s 0x%016llx FAILED: %s\n", cases[i].name, (unsigned long long)key, err);
         bad++;
         continue;
      }
      printf("%-24s 0x%016llx %5u dwords, %3u SGPRs, %3u VGPRs, scratch %u\n", cases[i].name,
             (unsigned long long)key, k.h.code_dw, k.h.num_sgprs, k.h.num_vgprs, k.h.scratch_bytes_per_wave);
      bad += k.h.scratch_bytes_per_wave != 0;
      paco_kernel_free(&k);
   }
   for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i += 4) { /* in place in V3D memory */
      const uint64_t key = mfwsp_key(cases[i].op, cases[i].in0, cases[i].in1, cases[i].fmt0, cases[i].lin0,
                                     cases[i].fmt1, cases[i].lin1, cases[i].blend, cases[i].tf, cases[i].dst);
      char err[512] = "", name[48];
      struct paco_kernel k;
      snprintf(name, sizeof name, "%s (v3d%s)", cases[i].name, (i / 4) & 1 ? " tex" : "");
      const int fl = (i / 4) & 1 ? MFWSP_FMT_V3D_TEX0 | MFWSP_FMT_V3D_TEX1 : MFWSP_FMT_V3D; /* VRAM dst */
      if (!mfwsp_compile(key, cases[i].dst | fl, print_nir, disasm, &k, err, sizeof(err))) {
         printf("%-24s 0x%016llx FAILED: %s\n", name, (unsigned long long)key, err);
         bad++;
         continue;
      }
      printf("%-24s 0x%016llx %5u dwords, %3u SGPRs, %3u VGPRs, scratch %u\n", name, (unsigned long long)key,
             k.h.code_dw, k.h.num_sgprs, k.h.num_vgprs, k.h.scratch_bytes_per_wave);
      bad += k.h.scratch_bytes_per_wave != 0;
      paco_kernel_free(&k);
   }
   static const struct { const char *name; uint64_t key; } extra[] = {
      {"copy in", MFWSP_KEY_COPY_IN}, {"copy out", MFWSP_KEY_COPY_OUT}, {"scanout", MFWSP_KEY_SCANOUT}};
   for (unsigned i = 0; i < sizeof(extra) / sizeof(extra[0]); i++) {
      char err[512] = "";
      struct paco_kernel k;
      if (!mfwsp_compile(extra[i].key, 0, print_nir, disasm, &k, err, sizeof(err))) {
         printf("%-24s FAILED: %s\n", extra[i].name, err);
         bad++;
         continue;
      }
      printf("%-24s %18s %5u dwords, %3u SGPRs, %3u VGPRs, scratch %u\n", extra[i].name, "", k.h.code_dw,
             k.h.num_sgprs, k.h.num_vgprs, k.h.scratch_bytes_per_wave);
      paco_kernel_free(&k);
   }
   char err[512] = "";
   struct paco_kernel k;
   if (!mfwsp_compile(MFWSP_KEY_V3D_PROBE, 0, print_nir, disasm, &k, err, sizeof(err))) {
      printf("%-24s FAILED: %s\n", "v3d probe", err);
      bad++;
   } else {
      printf("%-24s %18s %5u dwords, %3u SGPRs, %3u VGPRs, scratch %u\n", "v3d probe", "", k.h.code_dw,
             k.h.num_sgprs, k.h.num_vgprs, k.h.scratch_bytes_per_wave);
      paco_kernel_free(&k);
   }
   return bad ? 1 : 0;
}

static void
usage(void)
{
   fprintf(stderr, "usage: pectin-aco [--air FILE --kernel NAME | --builtin fill_buffer|copy_bytes] [--local X,Y,Z] [--tg INDEX=BYTES] [--nir] "
                   "[--disasm] -o OUT.paco\n"
                   "       pectin-aco --air FILE --all   (compile every kernel in FILE, report each)\n"
                   "       pectin-aco --mfws [--nir] [--disasm]   (compile the RX 580 compositor kernels, report each)\n"
                   "       pectin-aco --airp [--nir]              (compile a test render pipeline as RX 580 kernels)\n");
   exit(2);
}

int
main(int argc, char **argv)
{
   const char *air_path = NULL, *kernel = NULL, *out = NULL, *builtin = NULL;
   unsigned local[3] = {64, 1, 1};
   bool print_nir = false, disasm = false, all = false, mfws = false, airp = false;
   uint32_t tg_len[PACO_MAX_TG_BUFFERS] = {0};
   for (int i = 1; i < argc; i++) {
      if (!strcmp(argv[i], "--air") && i + 1 < argc)
         air_path = argv[++i];
      else if (!strcmp(argv[i], "--kernel") && i + 1 < argc)
         kernel = argv[++i];
      else if (!strcmp(argv[i], "--builtin") && i + 1 < argc)
         builtin = argv[++i];
      else if (!strcmp(argv[i], "--local") && i + 1 < argc) {
         if (sscanf(argv[++i], "%u,%u,%u", &local[0], &local[1], &local[2]) != 3)
            usage();
      } else if (!strcmp(argv[i], "--tg") && i + 1 < argc) {
         unsigned n, len;
         if (sscanf(argv[++i], "%u=%u", &n, &len) != 2 || n >= PACO_MAX_TG_BUFFERS)
            usage();
         tg_len[n] = len;
      } else if (!strcmp(argv[i], "-o") && i + 1 < argc)
         out = argv[++i];
      else if (!strcmp(argv[i], "--nir"))
         print_nir = true;
      else if (!strcmp(argv[i], "--disasm"))
         disasm = true;
      else if (!strcmp(argv[i], "--all"))
         all = true;
      else if (!strcmp(argv[i], "--mfws"))
         mfws = true;
      else if (!strcmp(argv[i], "--airp"))
         airp = true;
      else
         usage();
   }
   if (airp)
      return airp_selftest(print_nir) ? 1 : 0;
   if (mfws)
      return compile_mfws(print_nir, disasm);
   if (all && air_path) {
      size_t size;
      void *bitcode = read_file(air_path, &size);
      if (!bitcode) {
         perror(air_path);
         return 1;
      }
      return compile_all(bitcode, size, local, tg_len);
   }
   if (!out || (!builtin && (!air_path || !kernel)))
      usage();
   if (local[0] * local[1] * local[2] == 0 || local[0] * local[1] * local[2] > 1024) {
      fprintf(stderr, "threadgroup size must be 1 to 1024 threads\n");
      return 2;
   }

   const void *bitcode;
   size_t size;
   if (builtin) {
      if (!strcmp(builtin, "fill_buffer")) {
         bitcode = kMfcsFillAir;
         size = sizeof(kMfcsFillAir);
         kernel = MFCS_FILL_KERNEL;
      } else if (!strcmp(builtin, "copy_bytes")) {
         bitcode = kMfcsCopyAir;
         size = sizeof(kMfcsCopyAir);
         kernel = MFCS_COPY_KERNEL;
      } else {
         fprintf(stderr, "unknown builtin kernel %s (have: fill_buffer, copy_bytes)\n", builtin);
         return 2;
      }
   } else if (!(bitcode = read_file(air_path, &size))) {
      perror(air_path);
      return 1;
   }

   char err[512] = "";
   struct paco_kernel k;
   if (!paco_compile(bitcode, size, kernel, local, tg_len, print_nir, disasm, &k, err, sizeof(err))) {
      fprintf(stderr, "%s: %s\n", kernel, err);
      return 1;
   }
   FILE *f = fopen(out, "wb");
   if (!f) {
      perror(out);
      return 1;
   }
   bool ok = fwrite(&k.h, sizeof(k.h), 1, f) == 1 && fwrite(k.code, 4, k.h.code_dw, f) == k.h.code_dw;
   ok &= fclose(f) == 0;
   if (!ok) {
      perror(out);
      return 1;
   }
   printf("%s: %u dwords of gfx803 code, %u SGPRs, %u VGPRs, %u bytes threadgroup memory, scratch %u bytes/wave, "
          "RSRC1 0x%08x RSRC2 0x%08x\n",
          out, k.h.code_dw, k.h.num_sgprs, k.h.num_vgprs, k.h.lds_bytes, k.h.scratch_bytes_per_wave, k.h.rsrc1,
          k.h.rsrc2);
   if (k.h.scratch_bytes_per_wave)
      fprintf(stderr, "warning: the kernel needs scratch memory, which run-kernel does not set up yet\n");
   paco_kernel_free(&k);
   return 0;
}

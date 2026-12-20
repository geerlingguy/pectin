/* air2nir.c - prototype AIR (Apple Metal IR, LLVM bitcode) -> NIR translator.
 * See air2nir.h for scope. Uses only the LLVM-C API (Homebrew LLVM 23 reads
 * AIR 2.9 bitcode as-is) and Mesa's nir_builder. */
#include "air2nir.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <llvm-c/BitReader.h>
#include <llvm-c/Core.h>
#include <llvm-c/Linker.h>
#include <llvm-c/Target.h>
#include <llvm-c/Transforms/PassBuilder.h>

/* air2nir_passes.cpp */
int mf_air_run_cleanup_passes(LLVMModuleRef mod);

#include "compiler/glsl_types.h"
#include "compiler/nir/nir.h"
#include "compiler/nir/nir_format_convert.h"
#include "util/u_dynarray.h"
#include "compiler/nir/nir_builder.h"
#include "compiler/nir/nir_builtin_builder.h"
#include "util/half_float.h"
#include "util/hash_table.h"
#include "util/ralloc.h"

enum aval_kind {
   AV_VALUE,
   AV_AGG,
   AV_PTR_UBO,
   AV_PTR_SSBO,
   AV_PTR_SHARED,
   AV_PTR_PRIV,      /* thread-private memory (alloca): words of a function_temp array */
   AV_NULL_PTR,
   AV_TEXTURE,
   AV_SAMPLER,
};

struct aval {
   enum aval_kind kind;
   nir_def *def;          /* AV_VALUE */
#define MAX_AGG 24
#define MAX_CLIP_DISTANCES 8   /* V3D ucp_enables, two varying slots */
   nir_def *m[MAX_AGG];   /* AV_AGG members */
   unsigned nm;
   unsigned res;          /* buffer / texture / sampler slot */
   nir_def *offset;       /* AV_PTR_* byte offset (32-bit) */
   nir_def *nn;           /* AV_PTR_* that may be null (a select / phi with a null side): 1-bit
                           * "not null"; loads through it read 0 when null. NULL = never null */
   nir_variable *priv;    /* AV_PTR_PRIV: the uint[] variable backing the alloca */
   uint64_t cand;         /* AV_PTR_SSBO: the buffers (bits) a run-time choice (select / phi of pointers
                           * into different buffers) can point into; 0 = always 'res' */
   nir_def *which;        /* with cand: the chosen buffer's number (32-bit) */
};
#define MAX_CAND 32u
#define PRIV_PTR_NOT_NULL 0x100u /* in the buffer-number word of a pointer kept in thread memory */

/* what the pointers stored in one alloca point into */
struct priv_ptrs {
   enum aval_kind kind; /* AV_VALUE: none stored yet (only null) */
   uint64_t cand;       /* the buffers any of them points into */
   bool nn;             /* one may be null */
};

static bool
is_mem_ptr(const struct aval *a)
{
   return a && (a->kind == AV_PTR_UBO || a->kind == AV_PTR_SSBO || a->kind == AV_PTR_SHARED ||
                a->kind == AV_PTR_PRIV);
}

/* 1-bit "pointer is not null" of a memory or null pointer */
static nir_def *
ptr_nn(nir_builder *b, const struct aval *a)
{
   if (a->kind == AV_NULL_PTR)
      return nir_imm_false(b);
   return a->nn ? a->nn : nir_imm_true(b);
}

static nir_def *
ptr_which(nir_builder *b, const struct aval *a)
{
   return a->cand ? a->which : nir_imm_int(b, (int)a->res);
}

static uint64_t
ptr_cand(const struct aval *a)
{
   return a->cand ? a->cand : a->kind == AV_PTR_SSBO && a->res < 64u ? 1ull << a->res : 0;
}

struct phi_var {
   LLVMValueRef phi;
   void *var;
   nir_variable *which;  /* pointer phi over several buffers: the buffer's number */
   nir_variable *nn;  /* pointer phi that may be null: its 1-bit "not null" temporary */
};

struct ctx {
   nir_builder b;
   LLVMModuleRef mod;
   LLVMTargetDataRef td;
   struct hash_table *vals;
   struct mf_air_varyings *vary;
   struct mf_air_info *info;
   char *err;
   size_t err_size;
   bool failed;
   /* control flow: LLVM block -> its NIR block and the nop that marks
    * where phi stores for its successors go (just before the jump) */
   struct hash_table *blocks;   /* LLVMBasicBlockRef -> struct ablock */
   /* The phis, in program order (their stores are emitted in this order,
    * so it must not depend on where things are in memory). */
   struct util_dynarray phis;    /* struct phi_var: phi -> nir_variable */
   struct util_dynarray aggphis; /* struct phi_var: struct phi -> nir_variable *[members] */
   bool has_priv;               /* allocas were translated (indirect derefs to lower) */
   struct hash_table *sgmat_priv; /* alloca variables holding only simdgroup matrices -> element bytes */
   uint32_t shared_epoch;       /* bumped by anything that may change threadgroup memory (sgmat_lazy) */
   struct hash_table *alloca_group; /* alloca -> struct alloca_group *: allocas one pointer select/phi
                                     * chooses between share one variable (group_allocas) */
   /* pointers stored in thread memory (an array of buffer pointers), per alloca variable:
    * struct priv_ptrs. Kept there as two words: the offset, and the buffer number with
    * PRIV_PTR_NOT_NULL set unless the pointer is null. */
   struct hash_table *priv_ptrs;
   bool has_subgroups;          /* subgroup ops emitted (lower reductions/scans/shuffles) */
   nir_load_const_instr *ib_base_const; /* patched to imageblock_shared_base after globals */
   nir_def *ib_size_def;        /* uvec2(imageblock_w, imageblock_h) from param UBO */
   /* tile function: implicit imageblock members (byte offset -> render target), see
    * MF_AIR_TILE_RT_SLOT */
   unsigned tile_members;
   uint32_t tile_member_off[MF_AIR_TILE_MAX_RTS], tile_member_rt[MF_AIR_TILE_MAX_RTS];
   /* tile function: 32-wide SIMD-groups emulated through threadgroup memory (emit_simd32_call) */
   bool simd32;
   /* a fragment function that runs once per sample (Metal: it reads [[sample_id]] or has
    * sample-interpolated inputs): its centre-interpolated inputs and [[position]] are still
    * the pixel centre's (measured on Apple GPUs: tests/mfcs/ms_capture.m interp_sid, sample_pos) */
   bool per_sample;
   uint64_t s32_uniform_args;   /* arguments with one value for the whole threadgroup */
   uint32_t s32_scratch;
   unsigned s32_npub;
   struct s32_pub {
      nir_def *def;
      uint32_t off;
      bool is_float;
   } s32_pub[16];
   nir_def *tile_pos, *tile_ti;   /* tile_thread() */
   struct aval null_tex;        /* texture operand that is a null pointer (get_tex) */
};

struct alloca_group {
   struct alloca_group *parent;   /* union-find */
   LLVMValueRef alloca;
   uint64_t size, align, off;      /* off: in the root's variable */
   uint64_t total;                 /* root: the variable's bytes */
   nir_variable *var;              /* root: once created */
};

static struct alloca_group *
group_find(struct alloca_group *g)
{
   while (g->parent != g)
      g = g->parent = g->parent->parent;
   return g;
}

static struct priv_ptrs *
priv_ptrs_of(struct ctx *c, const struct aval *p)
{
   if (!c->priv_ptrs)
      c->priv_ptrs = _mesa_pointer_hash_table_create(NULL);
   struct hash_entry *e = _mesa_hash_table_search(c->priv_ptrs, p->priv);
   if (e)
      return e->data;
   struct priv_ptrs *pp = rzalloc(c->priv_ptrs, struct priv_ptrs);
   _mesa_hash_table_insert(c->priv_ptrs, p->priv, pp);
   return pp;
}

struct ablock {
   nir_block *block;
   nir_instr *end_nop;
};

static void
fail(struct ctx *c, const char *fmt, ...)
{
   if (c->failed)
      return;
   c->failed = true;
   va_list ap;
   va_start(ap, fmt);
   vsnprintf(c->err, c->err_size, fmt, ap);
   va_end(ap);
}

/* ---- metadata helpers ---------------------------------------------------- */

static const char *
md_str(LLVMValueRef v)
{
   unsigned len;
   if (!v || !LLVMIsAMDString(v))
      return NULL;
   return LLVMGetMDString(v, &len);
}

static unsigned
md_ops(LLVMValueRef node, LLVMValueRef *ops, unsigned max)
{
   const unsigned total = LLVMGetMDNodeNumOperands(node);
   const unsigned n = total > max ? max : total;
   LLVMValueRef stack[64];
   LLVMValueRef *tmp = total <= 64 ? stack : malloc(total * sizeof(*tmp));
   if (!tmp)
      return 0;
   LLVMGetMDNodeOperands(node, tmp);
   memcpy(ops, tmp, n * sizeof(*ops));
   if (tmp != stack)
      free(tmp);
   return n;
}

static int64_t
md_int(LLVMValueRef v, int64_t dflt)
{
   if (v && LLVMIsAConstantInt(v))
      return LLVMConstIntGetSExtValue(v);
   return dflt;
}

/* An integer attribute that is either a constant or a function-constant
 * expression: Metal puts e.g. [[color(expr)]] in a global
 * (@__metal_implicit_attr_int_expr_N) that the air.static_init constructor
 * stores; after specialisation globalopt leaves the value as its initializer.
 * Returns false when it is neither. */
static bool
md_int_expr(LLVMValueRef v, int64_t *out)
{
   if (v && LLVMIsAConstantInt(v)) {
      *out = LLVMConstIntGetSExtValue(v);
      return true;
   }
   LLVMValueRef init = v && LLVMIsAGlobalVariable(v) ? LLVMGetInitializer(v) : NULL;
   if (init && LLVMIsAConstantInt(init)) {
      *out = LLVMConstIntGetSExtValue(init);
      return true;
   }
   return false;
}

/* index of MDString 'key' in ops[], or -1 */
static int
md_find(LLVMValueRef *ops, unsigned n, const char *key)
{
   for (unsigned i = 0; i < n; i++) {
      const char *s = md_str(ops[i]);
      if (s && !strcmp(s, key))
         return (int)i;
   }
   return -1;
}

/* ---- types --------------------------------------------------------------- */

/* The function being translated uses the upper halves of 64-bit integers (uses_int64): they stay
 * 64-bit values and lower_int64() splits them at the end. Per thread: shaders compile in parallel. */
static _Thread_local bool t_int64;
static bool g_keep_int64; /* see mf_air_keep_int64 */
static bool g_keep_subgroup_ops; /* see mf_air_keep_subgroup_ops */
static bool g_no_matrix_unroll; /* see mf_air_matrix_unroll */

static bool
type_shape(LLVMTypeRef t, unsigned *ncomp, unsigned *bits, bool *is_float)
{
   *ncomp = 1;
   if (LLVMGetTypeKind(t) == LLVMVectorTypeKind) {
      *ncomp = LLVMGetVectorSize(t);
      /* a simdgroup_matrix<T, 8, 8>: the thread's own two elements (see emit_sgmat_call) */
      if (*ncomp == 64 && g_keep_subgroup_ops)
         *ncomp = 2;
      t = LLVMGetElementType(t);
   }
   switch (LLVMGetTypeKind(t)) {
   case LLVMFloatTypeKind: *bits = 32; *is_float = true; return true;
   case LLVMHalfTypeKind:  *bits = 16; *is_float = true; return true;
   case LLVMIntegerTypeKind:
      *bits = LLVMGetIntTypeWidth(t);
      *is_float = false;
      /* most 64-bit integers are the index/offset arithmetic of 64-bit pointers
       * (sext/zext to i64 before getelementptr); V3D addresses are 32-bit,
       * so they are translated as 32-bit values */
      if (*bits == 64 && !t_int64)
         *bits = 32;
      return *bits == 1 || *bits == 8 || *bits == 16 || *bits == 32 || *bits == 64;
   default:
      return false;
   }
}

static bool
is_int64(LLVMTypeRef t)
{
   if (LLVMGetTypeKind(t) == LLVMVectorTypeKind)
      t = LLVMGetElementType(t);
   return LLVMGetTypeKind(t) == LLVMIntegerTypeKind && LLVMGetIntTypeWidth(t) == 64;
}

/* Whether 'fn' does anything to a 64-bit integer whose result depends on its upper half. Adding,
 * multiplying, masking and truncating do not: the low 32 bits of the result need no more than the
 * low 32 bits of the operands. (Comparisons alone are loop counters of 32-bit indices.) */
static bool
uses_int64(LLVMValueRef fn)
{
   for (LLVMBasicBlockRef bb = LLVMGetFirstBasicBlock(fn); bb; bb = LLVMGetNextBasicBlock(bb)) {
      for (LLVMValueRef i = LLVMGetFirstInstruction(bb); i; i = LLVMGetNextInstruction(i)) {
         const unsigned n = LLVMGetNumOperands(i);
         bool wide = is_int64(LLVMTypeOf(i));
         for (unsigned k = 0; k < n && !wide; k++)
            wide = is_int64(LLVMTypeOf(LLVMGetOperand(i, k)));
         if (!wide)
            continue;
         switch (LLVMGetInstructionOpcode(i)) {
         case LLVMLShr: case LLVMAShr: case LLVMUDiv: case LLVMSDiv: case LLVMURem: case LLVMSRem:
         case LLVMUIToFP: case LLVMSIToFP: case LLVMFPToUI: case LLVMFPToSI: case LLVMBitCast:
         case LLVMLoad: case LLVMStore:
            return true;
         case LLVMCall: {
            LLVMValueRef f = LLVMGetCalledValue(i);
            size_t l;
            const char *nm = f ? LLVMGetValueName2(f, &l) : "";
            if (strncmp(nm, "llvm.lifetime.", 14) && strncmp(nm, "air.is_uniform.", 15))
               return true;
            break;
         }
         default:
            break;
         }
      }
   }
   return false;
}

static bool
def_is_64(nir_def *d, void *found)
{
   if (d->bit_size == 64)
      *(bool *)found = true;
   return true;
}

/* V3D has 32-bit registers and its compiler takes the low half of a 64-bit value without a word:
 * split them all here. False if one is left. */
static bool
lower_int64(nir_shader *s)
{
   NIR_PASS(_, s, nir_lower_vars_to_ssa);
   NIR_PASS(_, s, nir_lower_alu_to_scalar, NULL, NULL);
   /* undefined: any value will do, and a constant folds */
   nir_foreach_function_impl(impl, s)
      nir_foreach_block(block, impl)
         nir_foreach_instr_safe(instr, block) {
            if (instr->type != nir_instr_type_undef || nir_instr_as_undef(instr)->def.bit_size != 64)
               continue;
            nir_def *u = &nir_instr_as_undef(instr)->def;
            nir_builder b = nir_builder_at(nir_before_instr(instr));
            nir_def_replace(u, nir_imm_zero(&b, u->num_components, 64));
         }
   NIR_PASS(_, s, nir_lower_all_phis_to_scalar);
   bool progress = true;
   for (unsigned i = 0; progress && i < 16; i++) {
      progress = false;
      NIR_PASS(progress, s, nir_lower_64bit_phis);
      NIR_PASS(progress, s, nir_lower_int64);
      NIR_PASS(progress, s, nir_opt_constant_folding);
      NIR_PASS(progress, s, nir_opt_algebraic);
      NIR_PASS(progress, s, nir_lower_alu_to_scalar, NULL, NULL);
      NIR_PASS(progress, s, nir_opt_copy_prop);
      NIR_PASS(progress, s, nir_opt_dce);
   }
   bool left = false;
   nir_foreach_function_impl(impl, s)
      nir_foreach_block(block, impl)
         nir_foreach_instr(instr, block)
            nir_foreach_def(instr, def_is_64, &left);
   if (left && getenv("MFCS_LOG_INT64"))
      nir_print_shader(s, stderr);
   return !left;
}

/* bits of a scalar or vector type as LLVM stores it (0: not a plain value) */
static unsigned
raw_bits(LLVMTypeRef t)
{
   unsigned n = 1;
   if (LLVMGetTypeKind(t) == LLVMVectorTypeKind) {
      n = LLVMGetVectorSize(t);
      t = LLVMGetElementType(t);
   }
   switch (LLVMGetTypeKind(t)) {
   case LLVMHalfTypeKind:    return n * 16;
   case LLVMFloatTypeKind:   return n * 32;
   case LLVMIntegerTypeKind: return n * LLVMGetIntTypeWidth(t);
   default:                  return 0;
   }
}

static const struct glsl_type *
glsl_for(LLVMTypeRef t)
{
   unsigned n, bits;
   bool f;
   if (!type_shape(t, &n, &bits, &f) || bits != 32)
      return NULL;
   return glsl_vector_type(f ? GLSL_TYPE_FLOAT : GLSL_TYPE_INT, n);
}

/* any scalar/vector shape, for phi temporaries */
static const struct glsl_type *
glsl_for_any(LLVMTypeRef t)
{
   unsigned n, bits;
   bool f;
   if (!type_shape(t, &n, &bits, &f) || n > 16)
      return NULL;
   enum glsl_base_type bt;
   switch (bits) {
   case 1:  bt = GLSL_TYPE_BOOL; break;
   case 8:  bt = GLSL_TYPE_UINT8; break;
   case 16: bt = f ? GLSL_TYPE_FLOAT16 : GLSL_TYPE_UINT16; break;
   case 64: bt = GLSL_TYPE_UINT64; break;
   default: bt = f ? GLSL_TYPE_FLOAT : GLSL_TYPE_UINT; break;
   }
   return glsl_vector_type(bt, n);
}

/* ---- values -------------------------------------------------------------- */

static struct aval *
new_val(struct ctx *c, LLVMValueRef v, enum aval_kind kind)
{
   struct aval *a = rzalloc(c->vals, struct aval);
   a->kind = kind;
   _mesa_hash_table_insert(c->vals, v, a);
   return a;
}

static nir_def *
const_scalar(struct ctx *c, LLVMValueRef v, unsigned bits, bool is_float)
{
   nir_builder *b = &c->b;
   if (LLVMIsAConstantFP(v)) {
      LLVMBool lossy;
      return nir_imm_floatN_t(b, LLVMConstRealGetDouble(v, &lossy), bits);
   }
   if (LLVMIsAConstantInt(v)) {
      if (bits == 1)
         return nir_imm_bool(b, LLVMConstIntGetZExtValue(v) != 0);
      return nir_imm_intN_t(b, LLVMConstIntGetZExtValue(v), bits);
   }
   if (LLVMIsAUndefValue(v) || LLVMIsAPoisonValue(v))
      return nir_undef(b, 1, bits);
   if (LLVMIsAConstantAggregateZero(v) || LLVMIsNull(v))
      return nir_imm_zero(b, 1, bits);
   (void)is_float;
   return NULL;
}

static nir_def *getd(struct ctx *c, LLVMValueRef v);
static bool starts(const char *s, const char *p);
static bool global_is_fixed_table(LLVMValueRef g);
static struct aval *const_table(struct ctx *c, LLVMValueRef g, const char *gname);
static nir_def *gep_offset(struct ctx *c, LLVMValueRef inst);

static struct aval *
get(struct ctx *c, LLVMValueRef v)
{
   struct hash_entry *he = _mesa_hash_table_search(c->vals, v);
   if (he)
      return he->data;
   if (LLVMIsAGlobalVariable(v)) {
      size_t len;
      const char *gname = LLVMGetValueName2(v, &len);
      LLVMValueRef init = LLVMGetInitializer(v);
      if (LLVMGetPointerAddressSpace(LLVMTypeOf(v)) == 3 &&
          c->b.shader->info.stage == MESA_SHADER_COMPUTE) {
         /* kernel-scope 'threadgroup' variable: a range of shared memory */
         nir_builder *b = &c->b;
         uint32_t align = LLVMGetAlignment(v);
         align = align < 16 ? 16 : align;
         uint32_t off = (b->shader->info.shared_size + align - 1) & ~(align - 1);
         uint64_t size = LLVMABISizeOfType(c->td, LLVMGlobalGetValueType(v));
         nir_cursor saved = b->cursor;
         b->cursor = nir_before_impl(b->impl);
         struct aval *a = new_val(c, v, AV_PTR_SHARED);
         a->res = 0;
         a->offset = nir_imm_int(b, (int)off);
         b->cursor = saved;
         b->shader->info.shared_memory_explicit_layout = true;
         b->shader->info.shared_size = off + (uint32_t)((size + 15) & ~15ull);
         return a;
      }
      if (strncmp(gname, "__air_sampler_state", 19) && LLVMGetPointerAddressSpace(LLVMTypeOf(v)) == 2 &&
          global_is_fixed_table(v))
         return const_table(c, v, gname);
      if (strncmp(gname, "__air_sampler_state", 19) || !init) {
         fail(c, "global variable %.60s not supported yet", gname);
         return NULL;
      }
      LLVMValueRef w0 = LLVMGetAggregateElement(init, 0);
      const uint64_t bits = w0 && LLVMIsAConstantInt(w0) ? LLVMConstIntGetZExtValue(w0) : 0;
      /* identical constexpr samplers (one global per use site) share a slot */
      unsigned slot = 0;
      while (slot < c->info->inline_sampler_count && c->info->inline_sampler_bits[slot] != bits)
         slot++;
      if (slot >= MF_AIR_MAX_INLINE_SAMPLERS) {
         fail(c, "more than %u distinct constexpr samplers", MF_AIR_MAX_INLINE_SAMPLERS);
         return NULL;
      }
      if (slot == c->info->inline_sampler_count)
         c->info->inline_sampler_bits[c->info->inline_sampler_count++] = bits;
      struct aval *a = new_val(c, v, AV_SAMPLER);
      a->res = MF_AIR_INLINE_SAMPLER_BASE + slot;
      c->info->sampler_mask |= 1u << a->res;
      return a;
   }
   if (!LLVMIsAConstant(v)) {
      char *s = LLVMPrintValueToString(v);
      fail(c, "value used before definition: %.120s", s);
      LLVMDisposeMessage(s);
      return NULL;
   }
   /* constant-expression GEPs and casts of a global's address, e.g.
    * 'getelementptr inbounds (i8, ptr addrspace(2) @table, i64 8)' */
   if (LLVMIsAConstantExpr(v) && LLVMGetTypeKind(LLVMTypeOf(v)) == LLVMPointerTypeKind &&
       (LLVMGetConstOpcode(v) == LLVMGetElementPtr || LLVMGetConstOpcode(v) == LLVMBitCast ||
        LLVMGetConstOpcode(v) == LLVMAddrSpaceCast)) {
      struct aval *p = get(c, LLVMGetOperand(v, 0));
      if (!p)
         return NULL;
      if (p->kind == AV_NULL_PTR) {
         struct aval *r = new_val(c, v, AV_NULL_PTR);
         r->res = ~0u;
         return r;
      }
      if (!is_mem_ptr(p)) {
         fail(c, "constant-expression pointer into something that is not memory");
         return NULL;
      }
      /* cached for every use: computed right after the base's offset, which a
       * global's is (at the top of the entry block) */
      nir_builder *b = &c->b;
      nir_cursor saved = b->cursor;
      b->cursor = nir_after_instr(nir_def_instr(p->offset));
      struct aval *r = new_val(c, v, p->kind);
      r->res = p->res;
      r->priv = p->priv;
      r->nn = p->nn;
      r->cand = p->cand;
      r->which = p->which;
      r->offset = LLVMGetConstOpcode(v) == LLVMGetElementPtr ? nir_iadd(b, p->offset, gep_offset(c, v)) : p->offset;
      b->cursor = saved;
      return r;
   }
   /* constant structs (e.g. <{ <4 x float>, <4 x float> }> or <{ float }>) -> AV_AGG */
   if (LLVMGetTypeKind(LLVMTypeOf(v)) == LLVMStructTypeKind) {
      LLVMTypeRef st = LLVMTypeOf(v);
      unsigned nm = LLVMCountStructElementTypes(st);
      if (nm > MAX_AGG) {
         fail(c, "constant struct with %u members (max %u)", nm, MAX_AGG);
         return NULL;
      }
      struct aval *a = new_val(c, v, AV_AGG);
      a->nm = nm;
      for (unsigned i = 0; i < nm; i++) {
         LLVMValueRef elem = LLVMGetAggregateElement(v, i);
         if (!elem) {
            LLVMTypeRef et = LLVMStructGetTypeAtIndex(st, i);
            elem = LLVMIsAConstantAggregateZero(v) ? LLVMConstNull(et) : LLVMGetUndef(et);
         }
         a->m[i] = getd(c, elem);
         if (c->failed)
            return NULL;
      }
      return a;
   }
   /* constants: scalars and vectors of scalars */
   unsigned n, bits;
   bool f;
   if (!type_shape(LLVMTypeOf(v), &n, &bits, &f)) {
      /* null pointer constant (e.g. ptr addrspace(1) null for unused texture or
       * buffer). An undef/poison pointer may be any pointer, so null too: that is
       * what a texture argument a function constant switched off leaves in the
       * specialised code (SceneKit's standard_frag samples 'undef' textures in
       * branches its constants never take). */
      if (LLVMGetTypeKind(LLVMTypeOf(v)) == LLVMPointerTypeKind && (LLVMIsNull(v) || LLVMIsUndef(v))) {
         struct aval *a = new_val(c, v, AV_NULL_PTR);
         a->res = ~0u;
         return a;
      }
      char *ts = LLVMPrintTypeToString(LLVMTypeOf(v));
      fail(c, "unsupported constant of type %.80s", ts);
      LLVMDisposeMessage(ts);
      return NULL;
   }
   nir_builder *b = &c->b;
   /* Constants are cached per LLVM value and may be used from any block, so
    * materialise them at the top of the entry block (which dominates all). */
   nir_cursor saved = b->cursor;
   b->cursor = nir_before_impl(b->impl);
   nir_def *d = NULL;
   if (LLVMIsAUndefValue(v) || LLVMIsAPoisonValue(v)) {
      d = nir_undef(b, n, bits);
   } else if (LLVMIsAConstantAggregateZero(v)) {
      d = bits == 1 ? nir_imm_zero(b, n, 1) : nir_imm_zero(b, n, bits);
   } else if (LLVMGetTypeKind(LLVMTypeOf(v)) == LLVMVectorTypeKind) {
      nir_def *comps[16];
      for (unsigned i = 0; i < n; i++) {
         comps[i] = const_scalar(c, LLVMGetAggregateElement(v, i), bits, f);
         if (!comps[i]) {
            b->cursor = saved;
            fail(c, "unsupported vector constant element");
            return NULL;
         }
      }
      d = nir_vec(b, comps, n);
   } else {
      d = const_scalar(c, v, bits, f);
   }
   b->cursor = saved;
   if (!d) {
      fail(c, "unsupported constant");
      return NULL;
   }
   struct aval *a = new_val(c, v, AV_VALUE);
   a->def = d;
   return a;
}

static const char *
aval_kind_name(const struct aval *a)
{
   static const char *const names[] = { "value", "struct", "UBO pointer", "SSBO pointer", "threadgroup pointer",
                                        "private pointer", "null pointer", "texture", "sampler" };
   return a && (unsigned)a->kind < sizeof(names) / sizeof(names[0]) ? names[a->kind] : "?";
}

static nir_def *
getd(struct ctx *c, LLVMValueRef v)
{
   struct aval *a = get(c, v);
   if (!a)
      return c->failed ? nir_undef(&c->b, 1, 32) : NULL;   /* keep the builder going; result discarded */
   if (a->kind != AV_VALUE) {
      char *vs = LLVMPrintValueToString(v);
      fail(c, "expected a plain value, got a %s: %.100s",
           a->kind == AV_AGG ? "struct" : is_mem_ptr(a) ? "memory pointer"
           : a->kind == AV_NULL_PTR ? "null pointer"
           : a->kind == AV_TEXTURE ? "texture" : "sampler", vs);
      LLVMDisposeMessage(vs);
      return nir_undef(&c->b, 1, 32);
   }
   return a->def;
}

/* A texture operand. Null and undef pointer constants (texture and buffer
 * pointers are the same 'ptr addrspace(1)' type, so the constant itself is
 * AV_NULL_PTR) are a null texture here: reads and samples return zero and
 * queries 0, as for air.get_null_texture_*. */
static struct aval *
get_tex(struct ctx *c, LLVMValueRef v)
{
   struct aval *a = get(c, v);
   if (a && a->kind == AV_NULL_PTR) {
      c->null_tex.kind = AV_TEXTURE;
      c->null_tex.res = ~0u;
      return &c->null_tex;
   }
   return a;
}

static void
set_def(struct ctx *c, LLVMValueRef inst, nir_def *d)
{
   if (!d) {
      fail(c, "internal: null result");
      return;
   }
   new_val(c, inst, AV_VALUE)->def = d;
}

/* ---- function signature ---------------------------------------------------- */

static int
varying_slot(struct ctx *c, const char *name)
{
   for (uint32_t i = 0; i < c->vary->count; i++)
      if (!strcmp(c->vary->names[i], name))
         return VARYING_SLOT_VAR0 + i;
   if (c->vary->count >= MF_AIR_MAX_VARYINGS) {
      fail(c, "too many varyings");
      return VARYING_SLOT_VAR0;
   }
   snprintf(c->vary->names[c->vary->count], sizeof(c->vary->names[0]), "%s", name);
   return VARYING_SLOT_VAR0 + c->vary->count++;
}

/* Metadata entries predicated on a function constant look like
 *   { [i,] "air.function_constant", !{ptr @pred, type, name}, kind, ... }
 * Returns 1 = present (the two predicate entries are removed from ops),
 * 0 = absent, -1 = predicate did not fold (failure recorded). 'at' is the
 * index of the "air.function_constant" string. */
static int
fc_predicate(struct ctx *c, LLVMValueRef *ops, unsigned *n, unsigned at)
{
   const char *k = *n > at + 2 ? md_str(ops[at]) : NULL;
   if (!k || strcmp(k, "air.function_constant"))
      return 1;
   LLVMValueRef pops[4];
   LLVMValueRef pred = md_ops(ops[at + 1], pops, 4) >= 1 ? pops[0] : NULL;
   LLVMValueRef pv = pred && LLVMIsAGlobalVariable(pred) ? LLVMGetInitializer(pred) : NULL;
   if (!pv || !LLVMIsAConstantInt(pv)) {
      fail(c, "function-constant predicate did not fold");
      return -1;
   }
   if (!LLVMConstIntGetZExtValue(pv))
      return 0;
   memmove(&ops[at], &ops[at + 2], (*n - at - 2) * sizeof(ops[0]));
   *n -= 2;
   return 1;
}

/* I/O variables are 32-bit (V3D's VPM/varyings/TLB paths are 32-bit);
 * 16-bit AIR values are converted at the boundary. */
static const struct glsl_type *
glsl_io_for(LLVMTypeRef t)
{
   unsigned n, bits;
   bool f;
   if (!type_shape(t, &n, &bits, &f) || (bits != 32 && bits != 16) || n > 4)
      return NULL;
   return glsl_vector_type(f ? GLSL_TYPE_FLOAT : GLSL_TYPE_INT, n);
}

static nir_def *
io_load(struct ctx *c, nir_variable *var, LLVMTypeRef t)
{
   nir_def *d = nir_load_var(&c->b, var);
   unsigned n, bits;
   bool f;
   if (type_shape(t, &n, &bits, &f) && bits == 16)
      d = f ? nir_f2f16(&c->b, d) : nir_i2i16(&c->b, d);
   return d;
}

static void
io_store(struct ctx *c, nir_variable *var, nir_def *d)
{
   if (!var || !d)
      return;
   if (d->bit_size == 16)
      d = glsl_get_base_type(var->type) == GLSL_TYPE_FLOAT ? nir_f2f32(&c->b, d) : nir_i2i32(&c->b, d);
   else if (d->bit_size == 1)
      d = nir_b2i32(&c->b, d);
   if (var->data.compact) {
      nir_deref_instr *array = nir_build_deref_var(&c->b, var);
      /* The SSA vector can have padding lanes for six or seven distances. */
      for (unsigned i = 0; i < glsl_get_length(var->type); ++i)
         nir_store_deref(&c->b, nir_build_deref_array_imm(&c->b, array, i), nir_channel(&c->b, d, i), 1);
      return;
   }
   nir_store_var(&c->b, var, d, nir_component_mask(d->num_components));
}

static nir_def *
cast_compute_sysval(nir_builder *b, nir_def *v, LLVMTypeRef ty)
{
   unsigned n, bits;
   bool f;
   if (!type_shape(ty, &n, &bits, &f))
      return v;
   if (n < v->num_components)
      v = nir_trim_vector(b, v, n);
   if (bits != v->bit_size)
      v = nir_u2uN(b, v, bits);
   return v;
}

/* A tile function's threads, in the order Apple's GPUs run -dispatchThreadsPerTile: (measured on
 * this Mac for every even size up to 32x32 that was tried, tests/mfcs/tile_simdmap.m): threads
 * come in 2x2 quads; thread_index_in_threadgroup numbers the quads row-major (4 per quad, quad lane
 * (y&1)*2 + (x&1)); SIMD-groups take the quads in bands of 8 quad columns, each band from the top
 * in rows of 2 quads, each such row in blocks of 4 quad columns, each block's upper quad row before
 * its lower one. Here the local invocation index l is that order (SIMD-group l/32, lane l%32, quad
 * lane l%4 - also the QPU's quad), from which the position and the thread index follow. The
 * threads per tile are even in both directions and at most 32 (rv_tile_dispatch refuses others:
 * Apple's GPUs do not run them that way). */
static void
tile_thread(struct ctx *c, nir_def **pos, nir_def **ti)
{
   nir_builder *b = &c->b;
   if (!c->tile_pos) {
      nir_def *l = nir_load_local_invocation_index(b);
      nir_def *wg = nir_load_workgroup_size(b);
      nir_def *qw = nir_ushr_imm(b, nir_channel(b, wg, 0), 1);          /* quads per row */
      nir_def *nrpt = nir_ushr_imm(b, nir_channel(b, wg, 1), 1);        /* quad rows */
      nir_def *q = nir_ushr_imm(b, l, 2), *ql = nir_iand_imm(b, l, 3);
      nir_def *band = nir_ishl_imm(b, nrpt, 3);                         /* quads of a full band */
      nir_def *B = nir_udiv(b, q, band);
      nir_def *r1 = nir_isub(b, q, nir_imul(b, B, band));
      nir_def *bw = nir_umin(b, nir_imm_int(b, 8), nir_isub(b, qw, nir_ishl_imm(b, B, 3)));
      nir_def *rows2 = nir_ishl_imm(b, bw, 1);                          /* quads of 2 full quad rows */
      nir_def *R = nir_udiv(b, r1, rows2);
      nir_def *r2 = nir_isub(b, r1, nir_imul(b, R, rows2));
      nir_def *nrp = nir_umin(b, nir_imm_int(b, 2), nir_isub(b, nrpt, nir_ishl_imm(b, R, 1)));
      nir_def *blk = nir_ishl_imm(b, nrp, 2);                           /* quads of a full block */
      nir_def *C = nir_udiv(b, r2, blk);
      nir_def *rc = nir_isub(b, r2, nir_imul(b, C, blk));
      nir_def *cw = nir_umin(b, nir_imm_int(b, 4), nir_isub(b, bw, nir_ishl_imm(b, C, 2)));
      nir_def *rp = nir_udiv(b, rc, cw);
      nir_def *qx = nir_iadd(b, nir_iadd(b, nir_ishl_imm(b, B, 3), nir_ishl_imm(b, C, 2)),
                             nir_isub(b, rc, nir_imul(b, rp, cw)));
      nir_def *qy = nir_iadd(b, nir_ishl_imm(b, R, 1), rp);
      nir_def *x = nir_iadd(b, nir_ishl_imm(b, qx, 1), nir_iand_imm(b, ql, 1));
      nir_def *y = nir_iadd(b, nir_ishl_imm(b, qy, 1), nir_ushr_imm(b, ql, 1));
      c->tile_pos = nir_vec3(b, x, y, nir_imm_int(b, 0));
      c->tile_ti = nir_iadd(b, nir_ishl_imm(b, nir_iadd(b, nir_imul(b, qy, qw), qx), 2), ql);
   }
   *pos = c->tile_pos;
   *ti = c->tile_ti;
}

static void
bind_args(struct ctx *c, LLVMValueRef fn, LLVMValueRef args_md)
{
   nir_builder *b = &c->b;
   LLVMValueRef entries[64];
   unsigned ne = md_ops(args_md, entries, 64);
   if (b->shader->info.stage == MESA_SHADER_FRAGMENT) {
      for (unsigned e = 0; e < ne; e++) {
         LLVMValueRef ops[32];
         const unsigned n = md_ops(entries[e], ops, 32);
         const char *kind = n >= 2 ? md_str(ops[1]) : NULL;
         if (kind && (!strcmp(kind, "air.sample_id") ||
                      ((!strcmp(kind, "air.fragment_input") || !strcmp(kind, "air.position")) &&
                       md_find(ops, n, "air.sample") >= 0)))
            c->per_sample = true;
      }
      /* per-sample shading in 4x passes (vir.c: force_per_sample_msaa; the GL shader state
       * record's enable_sample_rate_shading) */
      b->shader->info.fs.uses_sample_shading = c->per_sample;
   }
   for (unsigned e = 0; e < ne && !c->failed; e++) {
      LLVMValueRef ops[32];
      unsigned n = md_ops(entries[e], ops, 32);
      if (n < 2)
         continue;
      const unsigned argi = (unsigned)md_int(ops[0], -1);
      /* a predicated argument exists only when its predicate is true; when
       * absent its uses were dead-code eliminated */
      const int present = fc_predicate(c, ops, &n, 1);
      if (present < 0)
         return;
      if (!present) {
         /* normally dead after specialisation; if a use survives (e.g. a
          * select on another constant), it reads an undefined value */
         if (argi < LLVMCountParams(fn)) {
            LLVMValueRef arg = LLVMGetParam(fn, argi);
            unsigned nc, bits;
            bool f;
            if (LLVMGetTypeKind(LLVMTypeOf(arg)) == LLVMPointerTypeKind) {
               /* an absent buffer / texture / sampler argument is not bound: a
                * null pointer (loads read 0, stores and atomics are dropped,
                * a texture is the null texture). Uses survive specialisation
                * when guarded by a run-time value rather than by the predicate
                * (RenderBox's 'tables' buffer under has_tables, read only for
                * table transfer functions chosen by a uniform). */
               new_val(c, arg, AV_NULL_PTR)->res = ~0u;
            } else if (type_shape(LLVMTypeOf(arg), &nc, &bits, &f)) {
               new_val(c, arg, AV_VALUE)->def = nir_undef(b, nc, bits == 1 ? 1 : bits);
            }
         }
         continue;
      }
      const char *kind = md_str(ops[1]);
      if (!kind || argi >= LLVMCountParams(fn)) {
         fail(c, "malformed argument metadata");
         return;
      }
      LLVMValueRef arg = LLVMGetParam(fn, argi);
      LLVMTypeRef ty = LLVMTypeOf(arg);
      if (argi < 64 && (!strcmp(kind, "air.threadgroup_position_in_grid") || !strcmp(kind, "air.threads_per_threadgroup") ||
                        !strcmp(kind, "air.threadgroups_per_grid") || !strcmp(kind, "air.threads_per_grid") ||
                        !strcmp(kind, "air.threads_per_simdgroup") || !strcmp(kind, "air.simdgroups_per_threadgroup") ||
                        !strcmp(kind, "air.buffer") || !strcmp(kind, "air.texture") || !strcmp(kind, "air.sampler") ||
                        !strcmp(kind, "air.imageblock")))
         c->s32_uniform_args |= 1ull << argi;   /* (a buffer argument: its address) */
      int li = md_find(ops, n, "air.location_index");
      const unsigned loc = li >= 0 ? (unsigned)md_int(ops[li + 1], 0) : 0;
      const bool unused = md_find(ops, n, "air.arg_unused") >= 0;

      if (!strcmp(kind, "air.vertex_input")) {
         const struct glsl_type *gt = glsl_io_for(ty);
         if (!gt || loc >= 16) {
            fail(c, "unsupported vertex input type/location");
            return;
         }
         /* the vertex fetch converts half/normalised formats to 32-bit */
         nir_variable *var = nir_variable_create(b->shader, nir_var_shader_in, gt, "attr");
         var->data.location = VERT_ATTRIB_GENERIC0 + loc;
         c->info->vertex_input_mask |= 1u << loc;
         c->info->vertex_input_components[loc] = glsl_get_vector_elements(gt);
         new_val(c, arg, AV_VALUE)->def = io_load(c, var, ty);
      } else if (!strcmp(kind, "air.buffer")) {
         int as = md_find(ops, n, "air.address_space");
         const int64_t space = as >= 0 ? md_int(ops[as + 1], 0) : -1;
         /* constant buffers (addrspace 2) become UBOs; device buffers (addrspace 1)
          * become SSBOs in compute kernels (read+write) or UBOs in graphics stages;
          * threadgroup buffers (addrspace 3) map to compute shared memory. */
         if (space == 3) {
            if (b->shader->info.stage != MESA_SHADER_COMPUTE) {
               fail(c, "threadgroup buffer argument outside compute shader");
               return;
            }
            if (loc >= MF_AIR_MAX_TG_BUFFERS || (c->info->tg_buffer_mask & (1u << loc))) {
               fail(c, "threadgroup buffer argument index %u", loc);
               return;
            }
            int sz = md_find(ops, n, "air.buffer_size");
            uint32_t bsz = sz >= 0 ? (uint32_t)md_int(ops[sz + 1], 0) : 0;
            struct aval *a = new_val(c, arg, AV_PTR_SHARED);
            a->res = loc;
            /* its offset depends on the lengths bound at dispatch (MF_AIR_TG_PARAM_OFF) */
            a->offset = nir_load_ubo(b, 1, 32, nir_imm_int(b, MF_AIR_IB_PARAM_UBO),
                                     nir_imm_int(b, MF_AIR_TG_PARAM_OFF + 4 * (int)loc),
                                     .align_mul = 4, .align_offset = 0, .range_base = 0, .range = ~0u);
            b->shader->info.shared_memory_explicit_layout = true;
            c->info->tg_buffer_mask |= 1u << loc;
            c->info->tg_buffer_size[loc] = bsz;
         } else if (space != 2 && space != 1) {
            fail(c, "unsupported buffer address space %lld", (long long)space);
            return;
         } else {
            int sz = md_find(ops, n, "air.buffer_size");
            const bool is_ssbo = (space == 1 && b->shader->info.stage == MESA_SHADER_COMPUTE);
            struct aval *a = new_val(c, arg, is_ssbo ? AV_PTR_SSBO : AV_PTR_UBO);
            a->res = loc;
            a->offset = nir_imm_int(b, 0);
            c->info->buffer_mask |= 1u << loc;
            if (loc < 31) {
               c->info->buffer_size[loc] = sz >= 0 ? (uint32_t)md_int(ops[sz + 1], 0) : 0;
               const int ts = md_find(ops, n, "air.arg_type_size");
               c->info->buffer_elem[loc] = ts >= 0 ? (uint32_t)md_int(ops[ts + 1], 0) : 0;
            }
         }
      } else if (!strcmp(kind, "air.texture")) {
         new_val(c, arg, AV_TEXTURE)->res = loc;
         c->info->texture_mask |= 1u << loc;
      } else if (!strcmp(kind, "air.sampler")) {
         new_val(c, arg, AV_SAMPLER)->res = loc;
         c->info->sampler_mask |= 1u << loc;
      } else if (!strcmp(kind, "air.fragment_input")) {
         const char *vname = md_str(ops[2]);
         const struct glsl_type *gt = glsl_io_for(ty);
         if (!vname || !gt) {
            fail(c, "unsupported fragment input");
            return;
         }
         nir_variable *var = nir_variable_create(b->shader, nir_var_shader_in, gt, vname);
         var->data.location = varying_slot(c, vname);
         if (md_find(ops, n, "air.flat") >= 0)
            var->data.interpolation = INTERP_MODE_FLAT;
         else if (md_find(ops, n, "air.no_perspective") >= 0)
            var->data.interpolation = INTERP_MODE_NOPERSPECTIVE;
         else
            var->data.interpolation = INTERP_MODE_SMOOTH;
         var->data.centroid = md_find(ops, n, "air.centroid") >= 0;
         var->data.sample = md_find(ops, n, "air.sample") >= 0;
         if (c->per_sample && var->data.interpolation != INTERP_MODE_FLAT && !var->data.centroid &&
             !var->data.sample) {
            /* V3D interpolates at the sample when shading per sample; Metal's centre inputs
             * stay at the pixel centre: interpolate at offset 0 from it (nir_to_vir.c
             * ntq_emit_load_interpolated_input) */
            nir_deref_instr *dv = nir_build_deref_var(b, var);
            nir_def *d = nir_interp_deref_at_offset(b, glsl_get_vector_elements(gt) ? glsl_get_vector_elements(gt) : 1,
                                                    32, &dv->def, nir_imm_vec2(b, 0.0f, 0.0f));
            unsigned tn, tbits;
            bool tf;
            if (type_shape(ty, &tn, &tbits, &tf) && tbits == 16)
               d = tf ? nir_f2f16(b, d) : nir_i2i16(b, d);
            new_val(c, arg, AV_VALUE)->def = d;
         } else {
            new_val(c, arg, AV_VALUE)->def = io_load(c, var, ty);
         }
      } else if (!strcmp(kind, "air.sample_id") && c->b.shader->info.stage == MESA_SHADER_FRAGMENT) {
         new_val(c, arg, AV_VALUE)->def = nir_load_sample_id(b);
      } else if (!strcmp(kind, "air.sample_mask_in") && c->b.shader->info.stage == MESA_SHADER_FRAGMENT) {
         /* the samples of the pixel the primitive covers (V3D: MSF) */
         new_val(c, arg, AV_VALUE)->def = nir_load_sample_mask_in(b);
      } else if (!strcmp(kind, "air.position") && c->b.shader->info.stage == MESA_SHADER_FRAGMENT) {
         /* V3D reads the fragment position as an FS input at VARYING_SLOT_POS
          * (what nir_lower_sysvals_to_varyings makes of gl_FragCoord). */
         if (unused) {
            new_val(c, arg, AV_VALUE)->def = nir_undef(b, 4, 32);
         } else {
            nir_variable *pv = nir_variable_create(b->shader, nir_var_shader_in, glsl_vec4_type(),
                                                   "air.position");
            pv->data.location = VARYING_SLOT_POS;
            pv->data.interpolation = INTERP_MODE_NOPERSPECTIVE;
            nir_def *pos = nir_load_var(b, pv);
            if (c->per_sample && md_find(ops, n, "air.sample") < 0) {
               /* per-sample shading puts V3D's fragment coordinates at the sample; Metal's
                * [[position]] (air.center) stays at the pixel centre */
               nir_def *xy = nir_fadd_imm(b, nir_ffloor(b, nir_trim_vector(b, pos, 2)), 0.5f);
               pos = nir_vec4(b, nir_channel(b, xy, 0), nir_channel(b, xy, 1), nir_channel(b, pos, 2),
                              nir_channel(b, pos, 3));
            }
            new_val(c, arg, AV_VALUE)->def = pos;
         }
      } else if (!strcmp(kind, "air.render_target") &&
                 c->b.shader->info.stage == MESA_SHADER_FRAGMENT) {
         /* [[color(n)]] input = framebuffer fetch: read the tile buffer. The
          * V3D compiler turns load_tlb_color_brcm into TLB reads after the
          * scoreboard lock (nir_to_vir.c vir_emit_tlb_color_read); the FS key
          * must describe the RT format (mfv3d_shader.c sets color_fmt). */
         int64_t rt = -1;
         unsigned nc, bits;
         bool f;
         if (!md_int_expr(ops[2], &rt) || rt < 0 || rt >= 8 || !type_shape(ty, &nc, &bits, &f) || !f) {
            fail(c, "unsupported render_target input (index %lld)", (long long)rt);
            return;
         }
         nir_def *comp[4];
         for (unsigned i = 0; i < 4; i++)
            comp[i] = nir_load_tlb_color_brcm(b, 1, 32, nir_imm_int(b, (int)rt), .base = 0,
                                              .component = i);
         nir_def *v = nir_vec(b, comp, nc > 4 ? 4 : nc);
         if (bits == 16)
            v = nir_f2f16(b, v);
         new_val(c, arg, AV_VALUE)->def = v;
         c->info->fb_fetch_mask |= 1u << rt;
      } else if (!strcmp(kind, "air.render_target_array_index") && c->b.shader->info.stage == MESA_SHADER_FRAGMENT) {
         /* the primitive's layer (2r2): a flat varying the geometry shader writes with it */
         nir_variable *lv = nir_variable_create(b->shader, nir_var_shader_in, glsl_uint_type(),
                                                "air.render_target_array_index");
         lv->data.location = VARYING_SLOT_LAYER;
         lv->data.interpolation = INTERP_MODE_FLAT;
         nir_def *l = nir_load_var(b, lv);
         unsigned tn, tbits;
         bool tf;
         if (type_shape(ty, &tn, &tbits, &tf) && tbits == 16)
            l = nir_u2u16(b, l);
         new_val(c, arg, AV_VALUE)->def = l;
         c->info->reads_layer = true;
      } else if (!strcmp(kind, "air.front_facing") && c->b.shader->info.stage == MESA_SHADER_FRAGMENT) {
         new_val(c, arg, AV_VALUE)->def = nir_load_front_face(b, 1);
      } else if (!strcmp(kind, "air.point_coord") && c->b.shader->info.stage == MESA_SHADER_FRAGMENT) {
         nir_variable *pv = nir_variable_create(b->shader, nir_var_shader_in, glsl_vec_type(2),
                                                "air.point_coord");
         pv->data.location = VARYING_SLOT_PNTC;
         /* Metal's origin is the point's upper left corner, y growing down the render target as
          * [[position]]; V3D's point_y grows the other way (v3dv_pipeline.c lower_point_coord_cb:
          * the same flip for Vulkan's upper left origin). Read only in point draws (mfrp keys the
          * FS with is_points then; elsewhere Metal leaves it undefined). */
         nir_def *pc = nir_load_var(b, pv);
         new_val(c, arg, AV_VALUE)->def =
            nir_vec2(b, nir_channel(b, pc, 0), nir_fsub_imm(b, 1.0, nir_channel(b, pc, 1)));
         c->info->reads_point_coord = true;
      } else if (!strcmp(kind, "air.vertex_id")) {
         new_val(c, arg, AV_VALUE)->def = nir_load_vertex_id(b);
      } else if (!strcmp(kind, "air.instance_id")) {
         /* Metal's instance_id counts from baseInstance; V3D's starts at 0 */
         new_val(c, arg, AV_VALUE)->def = nir_iadd(b, nir_load_instance_id(b), nir_load_base_instance(b));
      } else if (!strcmp(kind, "air.base_instance")) {
         new_val(c, arg, AV_VALUE)->def = nir_load_base_instance(b);
      } else if (!strcmp(kind, "air.base_vertex")) {
         new_val(c, arg, AV_VALUE)->def = nir_load_base_vertex(b);
      } else if (!c->simd32 && !strcmp(kind, "air.thread_position_in_grid")) {
         /* (a tile function's thread positions and indices: tile_thread, below - these generic
          * branches used to come first and shadowed it, so tile functions ran row-major threads
          * against 2x2 quads: 2z3 hardware run, tile_downsample_4/8, tile_average_luma(_quad),
          * qmap_t) */
         new_val(c, arg, AV_VALUE)->def = cast_compute_sysval(b, nir_load_global_invocation_id(b, 32), ty);
      } else if (!c->simd32 && !strcmp(kind, "air.thread_position_in_threadgroup")) {
         new_val(c, arg, AV_VALUE)->def = cast_compute_sysval(b, nir_load_local_invocation_id(b), ty);
      } else if (!strcmp(kind, "air.threadgroup_position_in_grid")) {
         new_val(c, arg, AV_VALUE)->def = cast_compute_sysval(b, nir_load_workgroup_id(b), ty);
      } else if (!strcmp(kind, "air.threads_per_threadgroup")) {
         new_val(c, arg, AV_VALUE)->def = cast_compute_sysval(b, nir_load_workgroup_size(b), ty);
      } else if (!strcmp(kind, "air.threadgroups_per_grid")) {
         new_val(c, arg, AV_VALUE)->def = cast_compute_sysval(b, nir_load_num_workgroups(b), ty);
      } else if (!strcmp(kind, "air.threads_per_grid")) {
         nir_def *tpg = nir_imul(b, nir_load_num_workgroups(b), nir_load_workgroup_size(b));
         new_val(c, arg, AV_VALUE)->def = cast_compute_sysval(b, tpg, ty);
      } else if (!c->simd32 && !strcmp(kind, "air.thread_index_in_threadgroup")) {
         new_val(c, arg, AV_VALUE)->def = cast_compute_sysval(b, nir_load_local_invocation_index(b), ty);
      } else if (c->simd32 && (!strcmp(kind, "air.thread_position_in_threadgroup") ||
                               !strcmp(kind, "air.thread_index_in_threadgroup") ||
                               !strcmp(kind, "air.thread_position_in_grid") ||
                               !strcmp(kind, "air.quadgroup_index_in_threadgroup"))) {
         /* a tile function: Apple's thread order (tile_thread) */
         nir_def *pos, *ti, *v;
         tile_thread(c, &pos, &ti);
         if (!strcmp(kind, "air.thread_position_in_threadgroup"))
            v = pos;
         else if (!strcmp(kind, "air.thread_index_in_threadgroup"))
            v = ti;
         else if (!strcmp(kind, "air.quadgroup_index_in_threadgroup"))
            v = nir_ushr_imm(b, ti, 2);
         else
            v = nir_iadd(b, nir_imul(b, nir_load_workgroup_id(b), nir_load_workgroup_size(b)), pos);
         new_val(c, arg, AV_VALUE)->def = cast_compute_sysval(b, v, ty);
      } else if (c->simd32 && (!strcmp(kind, "air.simdgroup_index_in_threadgroup") ||
                               !strcmp(kind, "air.simdgroups_per_threadgroup") ||
                               !strcmp(kind, "air.thread_index_in_simdgroup") ||
                               !strcmp(kind, "air.threads_per_simdgroup") ||
                               !strcmp(kind, "air.thread_index_in_quadgroup"))) {
         /* 32-wide SIMD-groups (emit_simd32_call): lane l of SIMD-group g = local invocation 32g + l */
         nir_def *li = nir_load_local_invocation_index(b), *v;
         if (!strcmp(kind, "air.simdgroup_index_in_threadgroup"))
            v = nir_ushr_imm(b, li, 5);
         else if (!strcmp(kind, "air.simdgroups_per_threadgroup")) {
            nir_def *wg = nir_load_workgroup_size(b);
            nir_def *nt = nir_imul(b, nir_imul(b, nir_channel(b, wg, 0), nir_channel(b, wg, 1)), nir_channel(b, wg, 2));
            v = nir_ushr_imm(b, nir_iadd_imm(b, nt, 31), 5);
         } else if (!strcmp(kind, "air.thread_index_in_simdgroup"))
            v = nir_iand_imm(b, li, 31);
         else if (!strcmp(kind, "air.threads_per_simdgroup"))
            v = nir_imm_int(b, 32);
         else
            v = nir_iand_imm(b, li, 3);   /* thread_index_in_quadgroup */
         new_val(c, arg, AV_VALUE)->def = cast_compute_sysval(b, v, ty);
      } else if (!strcmp(kind, "air.simdgroup_index_in_threadgroup")) {
         new_val(c, arg, AV_VALUE)->def = cast_compute_sysval(b, nir_load_subgroup_id(b), ty);
      } else if (!strcmp(kind, "air.simdgroups_per_threadgroup")) {
         new_val(c, arg, AV_VALUE)->def = cast_compute_sysval(b, nir_load_num_subgroups(b), ty);
      } else if (!strcmp(kind, "air.thread_index_in_simdgroup")) {
         new_val(c, arg, AV_VALUE)->def = cast_compute_sysval(b, nir_load_subgroup_invocation(b), ty);
      } else if (!strcmp(kind, "air.thread_index_in_quadgroup")) {
         /* quadgroups are lanes 4q..4q+3 of a SIMD-group (the quad_* operations' lanes) */
         new_val(c, arg, AV_VALUE)->def =
            cast_compute_sysval(b, nir_iand_imm(b, nir_load_subgroup_invocation(b), 3), ty);
      } else if (!strcmp(kind, "air.quadgroup_index_in_threadgroup")) {
         nir_def *lane = nir_iadd(b, nir_imul(b, nir_load_subgroup_id(b), nir_load_subgroup_size(b)),
                                  nir_load_subgroup_invocation(b));
         new_val(c, arg, AV_VALUE)->def = cast_compute_sysval(b, nir_ushr_imm(b, lane, 2), ty);
      } else if (!strcmp(kind, "air.threads_per_simdgroup")) {
         new_val(c, arg, AV_VALUE)->def = cast_compute_sysval(b, nir_load_subgroup_size(b), ty);
      } else if (!strcmp(kind, "air.imageblock")) {
         /* Explicit compute imageblocks map to threadgroup shared memory.
          * Implicit imageblocks belong to TBDR tile shaders (not programmable on V3D)
          * and are refused explicitly. */
         const char *layout = n > 2 ? md_str(ops[2]) : NULL;
         int dsi = md_find(ops, n, "air.imageblock_data_size");
         uint32_t pbytes = dsi >= 0 ? (uint32_t)md_int(ops[dsi + 1], 0) : 0;
         if (b->shader->info.stage == MESA_SHADER_COMPUTE && layout && !strcmp(layout, "implicit")) {
            /* a tile function's tile memory: its members are render targets
             * (air.struct_type_info: offset, size, ?, type, name, "air.render_target", n) */
            int si = md_find(ops, n, "air.struct_type_info");
            LLVMValueRef m[64];
            unsigned nm = si >= 0 ? md_ops(ops[si + 1], m, 64) : 0;
            for (unsigned k = 0; k + 1 < nm && !c->failed; k++) {
               const char *key = md_str(m[k]);
               if (!key || strcmp(key, "air.render_target"))
                  continue;
               /* the member's tuple starts 5 entries before its "air.render_target" */
               const int64_t off = k >= 5 ? md_int(m[k - 5], -1) : -1;
               const int64_t rt = md_int(m[k + 1], -1);
               if (off < 0 || rt < 0 || rt >= MF_AIR_TILE_MAX_RTS || c->tile_members == MF_AIR_TILE_MAX_RTS) {
                  fail(c, "implicit imageblock member %u: render target %lld at %lld not supported", k,
                       (long long)rt, (long long)off);
                  return;
               }
               c->tile_member_off[c->tile_members] = (uint32_t)off;
               c->tile_member_rt[c->tile_members++] = (uint32_t)rt;
               c->info->tile_rt_mask |= 1u << rt;
            }
            if (!c->tile_members) {
               fail(c, "implicit imageblock without render target members (only [[color(n)]] tile memory is supported)");
               return;
            }
            c->ib_size_def = nir_load_ubo(b, 2, 32, nir_imm_int(b, MF_AIR_IB_PARAM_UBO),
                                          nir_imm_int(b, MF_AIR_IB_PARAM_OFF),
                                          .align_mul = 16, .align_offset = 0,
                                          .range_base = 0, .range = ~0u);
            struct aval *a = new_val(c, arg, AV_NULL_PTR);
            a->res = ~0u;
            continue;
         }
         if (b->shader->info.stage != MESA_SHADER_COMPUTE || !layout ||
             strcmp(layout, "explicit") || !pbytes) {
            fail(c, "argument kind air.imageblock (%s) not supported on V3D",
                 layout ? layout : "unknown");
            return;
         }
         /* Allocate the imageblock at the end of shared memory (after all addrspace(3)
          * globals are placed during emit_cfg) so runtime resizing never overlaps them. */
         c->info->imageblock_pixel_bytes = pbytes;
         b->shader->info.shared_memory_explicit_layout = true;
         c->ib_base_const = nir_load_const_instr_create(b->shader, 1, 32);
         c->ib_base_const->value[0].u32 = 0;
         nir_builder_instr_insert(b, &c->ib_base_const->instr);
         c->ib_size_def = nir_load_ubo(b, 2, 32, nir_imm_int(b, MF_AIR_IB_PARAM_UBO),
                                       nir_imm_int(b, MF_AIR_IB_PARAM_OFF),
                                       .align_mul = 16, .align_offset = 0,
                                       .range_base = 0, .range = ~0u);
         /* The imageblock parameter struct is never read directly; all accesses go
          * through air.imageblock_data(). */
         struct aval *a = new_val(c, arg, AV_NULL_PTR);
         a->res = ~0u;
      } else if (unused) {
         new_val(c, arg, AV_VALUE)->def = nir_undef(b, 1, 32);
      } else {
         fail(c, "argument kind %s not supported yet", kind);
      }
   }
}

/* Output variables, in return-value order. */
struct outputs {
   nir_variable *var[MAX_AGG];
   unsigned n;
};

static void
make_outputs(struct ctx *c, LLVMTypeRef ret, LLVMValueRef outs_md, struct outputs *o)
{
   nir_builder *b = &c->b;
   LLVMValueRef entries[MAX_AGG];
   unsigned ne = md_ops(outs_md, entries, MAX_AGG);
   const bool is_struct = LLVMGetTypeKind(ret) == LLVMStructTypeKind;
   for (unsigned e = 0; e < ne && !c->failed; e++) {
      LLVMValueRef ops[16];
      unsigned nops = md_ops(entries[e], ops, 16);
      const int present = fc_predicate(c, ops, &nops, 0);
      if (present < 0)
         return;
      if (!present) {
         o->var[o->n++] = NULL; /* struct member stays; its value is not stored */
         continue;
      }
      const char *kind = md_str(ops[0]);
      LLVMTypeRef ty = is_struct ? LLVMStructGetTypeAtIndex(ret, e) : ret;
      if (kind && !strcmp(kind, "air.clip_distance") && b->shader->info.stage == MESA_SHADER_VERTEX) {
         const int idx = md_find(ops, nops, "air.clip_distance_array_size");
         const int64_t count = idx >= 0 && idx + 1 < nops ? md_int(ops[idx + 1], 0) : 0;
         if (count < 1 || count > MAX_CLIP_DISTANCES || LLVMGetTypeKind(ty) != LLVMArrayTypeKind ||
             LLVMGetArrayLength(ty) != count || LLVMGetTypeKind(LLVMGetElementType(ty)) != LLVMFloatTypeKind) {
            fail(c, "unsupported clip distance array");
            return;
         }
         const struct glsl_type *array = glsl_array_type(glsl_float_type(), count, 0);
         nir_variable *clip = nir_variable_create(b->shader, nir_var_shader_out, array, kind);
         clip->data.location = VARYING_SLOT_CLIP_DIST0;
         clip->data.compact = true;
         b->shader->info.clip_distance_array_size = count;
         o->var[o->n++] = clip;
         continue;
      }
      const struct glsl_type *gt = glsl_io_for(ty);
      if (!kind || !gt) {
         fail(c, "unsupported output");
         return;
      }
      nir_variable *var = nir_variable_create(b->shader, nir_var_shader_out, gt, kind);
      if (!strcmp(kind, "air.position")) {
         var->data.location = VARYING_SLOT_POS;
      } else if (!strcmp(kind, "air.point_size")) {
         var->data.location = VARYING_SLOT_PSIZ;
         c->info->writes_point_size = true;
      } else if (!strcmp(kind, "air.vertex_output")) {
         var->data.location = varying_slot(c, md_str(ops[1]) ? md_str(ops[1]) : "?");
      } else if (!strcmp(kind, "air.render_target")) {
         int64_t rti = -1;
         if (!md_int_expr(ops[1], &rti) || rti < 0 || rti >= 8) {
            fail(c, "unsupported render_target output (index %lld)", (long long)rti);
            return;
         }
         const unsigned rt = (unsigned)rti;
         var->data.location = FRAG_RESULT_DATA0 + rt;
         c->info->render_target_mask |= 1u << rt;
      } else if (!strcmp(kind, "air.depth") && b->shader->info.stage == MESA_SHADER_FRAGMENT) {
         const int idx = md_find(ops, nops, "air.depth_qualifier");
         const char *qualifier = idx >= 0 && idx + 1 < nops ? md_str(ops[idx + 1]) : NULL;
         if (LLVMGetTypeKind(ty) != LLVMFloatTypeKind || !qualifier || strcmp(qualifier, "air.any")) {
            fail(c, "unsupported fragment depth type or qualifier");
            return;
         }
         var->data.location = FRAG_RESULT_DEPTH;
         b->shader->info.fs.depth_layout = FRAG_DEPTH_LAYOUT_ANY;
      } else if (!strcmp(kind, "air.sample_mask") && c->b.shader->info.stage == MESA_SHADER_FRAGMENT) {
         /* [[sample_mask]]: ANDed with the coverage (nir_to_vir.c emit_frag_end: SETMSF) */
         var->data.location = FRAG_RESULT_SAMPLE_MASK;
      } else if (!strcmp(kind, "air.render_target_array_index") && c->b.shader->info.stage == MESA_SHADER_VERTEX) {
         /* the layer of a layered render pass (2r2): mfv3d hands it to the geometry shader it adds
          * (V3D's binner takes the layer from a GS's vertex header only) */
         var->data.location = VARYING_SLOT_LAYER;
         c->info->writes_layer = true;
      } else {
         fail(c, "output kind %s not supported yet", kind);
         return;
      }
      o->var[o->n++] = var;
   }
}

/* ---- thread-private memory (alloca) -------------------------------------------
 *
 * What SROA leaves behind (arrays indexed with a run-time index, mostly) lives
 * in a function_temp uint[] variable: byte offsets address its 32-bit words,
 * narrower values are bit fields of a word. Indirect indices are lowered to
 * selects after translation (nir_lower_indirect_derefs_to_if_else_trees), then to SSA. */

static nir_deref_instr *
priv_word(struct ctx *c, nir_variable *var, nir_def *byte_off)
{
   nir_builder *b = &c->b;
   return nir_build_deref_array(b, nir_build_deref_var(b, var), nir_ushr_imm(b, byte_off, 2));
}

static nir_def *
priv_load(struct ctx *c, const struct aval *p, unsigned n, unsigned bits)
{
   nir_builder *b = &c->b;
   nir_def *comps[16];
   for (unsigned i = 0; i < n && i < 16; i++) {
      nir_def *off = nir_iadd_imm(b, p->offset, i * (bits / 8));
      nir_def *w = nir_load_deref(b, priv_word(c, p->priv, off));
      if (bits == 32) {
         comps[i] = w;
      } else {
         nir_def *sh = nir_imul_imm(b, nir_iand_imm(b, off, 3), 8);
         comps[i] = nir_u2uN(b, nir_ushr(b, w, sh), bits);
      }
   }
   return n == 1 ? comps[0] : nir_vec(b, comps, n);
}

static void
priv_store(struct ctx *c, const struct aval *p, nir_def *val)
{
   nir_builder *b = &c->b;
   const unsigned bits = val->bit_size;
   for (unsigned i = 0; i < val->num_components; i++) {
      nir_def *off = nir_iadd_imm(b, p->offset, i * (bits / 8));
      nir_deref_instr *d = priv_word(c, p->priv, off);
      nir_def *v = nir_channel(b, val, i);
      if (bits == 32) {
         nir_store_deref(b, d, v, 1);
         continue;
      }
      nir_def *sh = nir_imul_imm(b, nir_iand_imm(b, off, 3), 8);
      nir_def *mask = nir_ishl(b, nir_imm_int(b, (int)((1u << bits) - 1)), sh);
      nir_def *old = nir_load_deref(b, d);
      nir_def *nw = nir_ior(b, nir_iand(b, old, nir_inot(b, mask)), nir_ishl(b, nir_u2u32(b, v), sh));
      nir_store_deref(b, d, nw, 1);
   }
}

static void sgmat_lazy_priv_store(const struct aval *p, nir_def *val);
static void sgmat_lazy_priv_load(const struct aval *p, nir_def *ld);

/* Store 'val' through a device / threadgroup / thread-private pointer. */
static void
store_ptr(struct ctx *c, struct aval *p, nir_def *val, unsigned align)
{
   nir_builder *b = &c->b;
   if (p->nn) {
      /* would need a branch around the store; the translator emits unstructured
       * NIR here, so it is reported rather than written to the wrong buffer */
      fail(c, "store through a pointer that may be null");
      return;
   }
   if (p->cand && !g_keep_int64) {
      fail(c, "store through a pointer into one of several buffers");
      return;
   }
   if (val->bit_size == 1)
      val = nir_b2i8(b, val);
   if (p->cand) {
      /* a back end with real buffer addresses (mf_air_keep_int64: PectinPolaris looks
       * the slot up in its binding table) takes the buffer number as a run-time value,
       * so the store goes straight to the chosen buffer. llama.cpp's gated delta net
       * picks its state output this way: fused ? dst_fuse : dst + attn_size. */
      nir_store_ssbo(b, val, p->which, p->offset,
                     .write_mask = nir_component_mask(val->num_components),
                     .align_mul = align ? align : 4, .align_offset = 0);
      b->shader->info.writes_memory = true;
      return;
   }
   if (p->kind == AV_PTR_PRIV) {
      priv_store(c, p, val);
      sgmat_lazy_priv_store(p, val);
   } else if (p->kind == AV_PTR_SHARED) {
      nir_store_shared(b, val, p->offset,
                       .write_mask = nir_component_mask(val->num_components),
                       .align_mul = align ? align : 4, .align_offset = 0);
   } else {
      nir_store_ssbo(b, val, nir_imm_int(b, p->res), p->offset,
                     .write_mask = nir_component_mask(val->num_components),
                     .align_mul = align ? align : 4, .align_offset = 0);
      b->shader->info.writes_memory = true;
   }
}

/* Load n x bits through a device / constant / threadgroup / thread-private pointer. */
static nir_def *
load_ptr(struct ctx *c, const struct aval *p, unsigned n, unsigned bits, unsigned align)
{
   nir_builder *b = &c->b;
   nir_def *ld;
   if (p->kind == AV_PTR_PRIV) {
      ld = priv_load(c, p, n, bits);
      sgmat_lazy_priv_load(p, ld);
   } else if (p->kind == AV_PTR_SHARED) {
      ld = nir_load_shared(b, n, bits, p->offset, .align_mul = align ? align : 4, .align_offset = 0);
   } else if (p->kind == AV_PTR_SSBO && p->cand) {
      /* read every buffer it can be (the ones it is not at offset 0) and keep the right value */
      ld = NULL;
      u_foreach_bit64(res, p->cand) {
         nir_def *is = nir_ieq_imm(b, p->which, res);
         nir_def *v = nir_load_ssbo(b, n, bits, nir_imm_int(b, res), nir_bcsel(b, is, p->offset, nir_imm_int(b, 0)),
                                    .align_mul = align ? align : 4, .align_offset = 0);
         ld = ld ? nir_bcsel(b, is, v, ld) : v;
      }
   } else if (p->kind == AV_PTR_SSBO) {
      ld = nir_load_ssbo(b, n, bits, nir_imm_int(b, p->res), p->offset,
                         .align_mul = align ? align : 4, .align_offset = 0);
   } else {
      ld = nir_load_ubo(b, n, bits, nir_imm_int(b, p->res), p->offset,
                        .align_mul = align ? align : 4, .align_offset = 0,
                        .range_base = 0, .range = ~0u);
   }
   /* through a pointer that may be null: the memory read uses offset 0 of the
    * other side's buffer when null (always valid), and the result is 0 then */
   if (p->nn && ld)
      ld = nir_bcsel(b, p->nn, ld, nir_imm_zero(b, ld->num_components, ld->bit_size));
   return ld;
}

/* ---- llvm.memset / llvm.memcpy / llvm.memmove ---------------------------------
 *
 * Clang initialises private arrays it cannot break up (indexed with a run-time
 * index) with memset (zero-filled parts of an initialiser list, '= {}') and
 * copies aggregates with memcpy ('S s = buf[i];', array members of structs).
 * The length is a constant in every form MSL produces; the copy is unrolled
 * into 16-, 4- and 1-byte accesses, as wide as the pointers' alignment allows. */
#define MEM_INTRINSIC_MAX_BYTES 16384u

/* The 'align' attribute of a call's pointer argument (1 when there is none). */
static unsigned
call_arg_align(LLVMValueRef call, unsigned arg)
{
   const unsigned kind = LLVMGetEnumAttributeKindForName("align", 5);
   LLVMAttributeRef a = LLVMGetCallSiteEnumAttribute(call, arg + 1, kind);
   const uint64_t v = a ? LLVMGetEnumAttributeValue(a) : 1;
   return v ? (unsigned)v : 1;
}

static bool
emit_mem_intrinsic(struct ctx *c, LLVMValueRef inst, const char *name)
{
   const bool is_set = starts(name, "llvm.memset.");
   const bool is_move = starts(name, "llvm.memmove.");
   if (!is_set && !is_move && !starts(name, "llvm.memcpy."))
      return false;
   nir_builder *b = &c->b;
   const char *what = is_set ? "memset" : is_move ? "memmove" : "memcpy";
   LLVMValueRef lenv = LLVMGetOperand(inst, 2);
   if (!LLVMIsAConstantInt(lenv)) {
      fail(c, "%s with a run-time length", what);
      return true;
   }
   const uint64_t len = LLVMConstIntGetZExtValue(lenv);
   if (len > MEM_INTRINSIC_MAX_BYTES) {
      fail(c, "%s of %llu bytes", what, (unsigned long long)len);
      return true;
   }
   struct aval *dst = get(c, LLVMGetOperand(inst, 0));
   struct aval *src = is_set ? NULL : get(c, LLVMGetOperand(inst, 1));
   nir_def *byte = is_set ? getd(c, LLVMGetOperand(inst, 1)) : NULL;
   if (c->failed)
      return true;
   /* nothing to write, or writes through a null pointer (dropped, as a store is) */
   if (!len || (dst && dst->kind == AV_NULL_PTR))
      return true;
   if (!dst || (dst->kind != AV_PTR_SSBO && dst->kind != AV_PTR_SHARED && dst->kind != AV_PTR_PRIV)) {
      fail(c, "%s to an unsupported pointer", what);
      return true;
   }
   if (!is_set && (!src || (!is_mem_ptr(src) && src->kind != AV_NULL_PTR))) {
      fail(c, "%s from an unsupported pointer", what);
      return true;
   }
   unsigned align = call_arg_align(inst, 0);
   if (!is_set) {
      const unsigned sa = call_arg_align(inst, 1);
      align = sa < align ? sa : align;
   }
   nir_def *word = NULL;
   if (is_set)
      word = nir_imul_imm(b, nir_u2u32(b, byte), 0x01010101);
   /* chunks: 16 and 4 bytes while the alignment allows, then single bytes */
   const unsigned nchunk_max = (unsigned)len;
   uint32_t *coff = malloc(nchunk_max * sizeof(*coff));
   uint8_t *csz = malloc(nchunk_max);
   nir_def **cval = is_move ? calloc(nchunk_max, sizeof(*cval)) : NULL;
   unsigned nchunk = 0;
   for (uint64_t i = 0; i < len;) {
      unsigned sz = 1;
      if (align >= 4 && len - i >= 16)
         sz = 16;
      else if (align >= 4 && len - i >= 4)
         sz = 4;
      coff[nchunk] = (uint32_t)i;
      csz[nchunk++] = (uint8_t)sz;
      i += sz;
   }
   const unsigned acc_align = align >= 4 ? 4 : 1;
   for (int pass = is_move ? 0 : 1; pass < 2 && !c->failed; pass++) {
      for (unsigned k = 0; k < nchunk && !c->failed; k++) {
         const unsigned n = csz[k] == 1 ? 1 : csz[k] / 4, bits = csz[k] == 1 ? 8 : 32;
         nir_def *v;
         if (is_set) {
            v = bits == 8 ? byte : nir_replicate(b, word, n);
         } else if (cval && pass == 1) {
            v = cval[k];
         } else if (src->kind == AV_NULL_PTR) {
            v = nir_imm_zero(b, n, bits);
         } else {
            struct aval s = *src;
            s.offset = nir_iadd_imm(b, src->offset, coff[k]);
            v = load_ptr(c, &s, n, bits, acc_align);
         }
         if (pass == 0) {
            cval[k] = v;   /* memmove: every byte is read before any is written */
            continue;
         }
         struct aval d = *dst;
         d.offset = nir_iadd_imm(b, dst->offset, coff[k]);
         store_ptr(c, &d, v, acc_align);
      }
   }
   free(coff);
   free(csz);
   free(cval);
   return true;
}

/* ---- program-scope constant tables -------------------------------------------
 *
 * 'constant T table[N] = {...};' at program scope is an addrspace(2) global with
 * an initialiser. A run-time index into it is translated like a private array:
 * a function_temp uint[] variable holding the initialiser's bytes (written at
 * the top of the function, so constant indices fold and run-time ones become
 * selects between the words). */

/* The little-endian bytes of constant 'k' of type 't' at buf[0..size). */
static bool
const_bytes(struct ctx *c, LLVMValueRef k, LLVMTypeRef t, uint8_t *buf, uint64_t size)
{
   const uint64_t tsz = LLVMStoreSizeOfType(c->td, t);
   if (tsz > size)
      return false;
   if (LLVMIsAConstantAggregateZero(k) || LLVMIsAConstantPointerNull(k) || LLVMIsAUndefValue(k) ||
       LLVMIsAPoisonValue(k)) {
      memset(buf, 0, tsz);   /* undef: any value is the value */
      return true;
   }
   switch (LLVMGetTypeKind(t)) {
   case LLVMIntegerTypeKind: {
      if (!LLVMIsAConstantInt(k))
         return false;
      const unsigned w = LLVMGetIntTypeWidth(t);
      if (w > 64)
         return false;
      uint64_t v = LLVMConstIntGetZExtValue(k);
      for (uint64_t i = 0; i < tsz; i++)
         buf[i] = (uint8_t)(v >> (8 * i));
      return true;
   }
   case LLVMHalfTypeKind:
   case LLVMBFloatTypeKind:
   case LLVMFloatTypeKind:
   case LLVMDoubleTypeKind: {
      if (!LLVMIsAConstantFP(k))
         return false;
      LLVMBool lossy;
      const double d = LLVMConstRealGetDouble(k, &lossy);
      const float f = (float)d;
      uint32_t u32;
      memcpy(&u32, &f, 4);
      uint64_t v;
      if (LLVMGetTypeKind(t) == LLVMHalfTypeKind)
         v = _mesa_float_to_half(f);
      else if (LLVMGetTypeKind(t) == LLVMBFloatTypeKind)
         v = u32 >> 16;   /* a bfloat constant is exact as a float */
      else if (LLVMGetTypeKind(t) == LLVMFloatTypeKind)
         v = u32;
      else
         memcpy(&v, &d, 8);
      for (uint64_t i = 0; i < tsz; i++)
         buf[i] = (uint8_t)(v >> (8 * i));
      return true;
   }
   case LLVMArrayTypeKind:
   case LLVMVectorTypeKind: {
      const bool vec = LLVMGetTypeKind(t) == LLVMVectorTypeKind;
      LLVMTypeRef et = LLVMGetElementType(t);
      const unsigned n = vec ? LLVMGetVectorSize(t) : (unsigned)LLVMGetArrayLength2(t);
      /* array elements are ABI-size apart; vector elements are packed */
      const uint64_t stride = vec ? LLVMStoreSizeOfType(c->td, et) : LLVMABISizeOfType(c->td, et);
      if (vec && LLVMSizeOfTypeInBits(c->td, et) % 8)
         return false;   /* vectors of i1 */
      memset(buf, 0, tsz);
      for (unsigned i = 0; i < n; i++) {
         LLVMValueRef e = LLVMGetAggregateElement(k, i);
         if (!e || !const_bytes(c, e, et, buf + i * stride, size - i * stride))
            return false;
      }
      return true;
   }
   case LLVMStructTypeKind: {
      memset(buf, 0, tsz);
      for (unsigned i = 0, n = LLVMCountStructElementTypes(t); i < n; i++) {
         LLVMValueRef e = LLVMGetAggregateElement(k, i);
         const uint64_t off = LLVMOffsetOfElement(c->td, t, i);
         if (!e || !const_bytes(c, e, LLVMStructGetTypeAtIndex(t, i), buf + off, size - off))
            return false;
      }
      return true;
   }
   default:
      return false;   /* pointers (tables of addresses) and others */
   }
}

/* The initialiser of 'g' is its value in every execution: a 'constant' global
 * with an initialiser that the linker or the loader cannot replace. */
static bool
global_is_fixed_table(LLVMValueRef g)
{
   if (!LLVMIsGlobalConstant(g) || !LLVMGetInitializer(g) || LLVMIsExternallyInitialized(g))
      return false;
   switch (LLVMGetLinkage(g)) {
   case LLVMInternalLinkage:
   case LLVMPrivateLinkage:
   case LLVMExternalLinkage:
   case LLVMLinkOnceODRLinkage:
   case LLVMWeakODRLinkage:
      return true;
   default:
      return false;
   }
}

static struct aval *
const_table(struct ctx *c, LLVMValueRef g, const char *gname)
{
   nir_builder *b = &c->b;
   LLVMTypeRef t = LLVMGlobalGetValueType(g);
   const uint64_t size = LLVMStoreSizeOfType(c->td, t);
   const unsigned words = (unsigned)((size + 3) / 4);
   if (!words || words > 4096) {
      fail(c, "constant table %.60s of %llu bytes", gname, (unsigned long long)size);
      return NULL;
   }
   uint8_t *bytes = calloc(words, 4);
   if (!const_bytes(c, LLVMGetInitializer(g), t, bytes, (uint64_t)words * 4)) {
      free(bytes);
      fail(c, "constant table %.60s: unsupported initialiser", gname);
      return NULL;
   }
   nir_variable *var = nir_local_variable_create(b->impl, glsl_array_type(glsl_uint_type(), words, 4), "ctab");
   nir_cursor saved = b->cursor;
   b->cursor = nir_before_impl(b->impl);
   for (unsigned i = 0; i < words; i++) {
      uint32_t w;
      memcpy(&w, bytes + 4 * i, 4);
      nir_store_deref(b, nir_build_deref_array_imm(b, nir_build_deref_var(b, var), i), nir_imm_int(b, (int)w), 1);
   }
   struct aval *a = new_val(c, g, AV_PTR_PRIV);
   a->priv = var;
   a->res = 0;
   a->offset = nir_imm_int(b, 0);
   b->cursor = saved;
   free(bytes);
   c->has_priv = true;
   return a;
}

/* The pointer an inttoptr's integer was computed from: its address taken with
 * ptrtoint and then moved by integer arithmetic (rounding up to an alignment,
 * adding a byte count). NULL if the integer comes from no pointer or from two
 * different ones. */
static LLVMValueRef
int_ptr_source_rec(LLVMValueRef v, struct hash_table *seen, unsigned depth)
{
   if (!LLVMIsAInstruction(v) || depth > 32 || _mesa_hash_table_search(seen, v))
      return NULL;
   _mesa_hash_table_insert(seen, v, v);
   const LLVMOpcode op = LLVMGetInstructionOpcode(v);
   if (op == LLVMPtrToInt)
      return LLVMGetOperand(v, 0);
   switch (op) {
   case LLVMAdd: case LLVMSub: case LLVMAnd: case LLVMOr: case LLVMXor: case LLVMShl: case LLVMLShr:
   case LLVMZExt: case LLVMSExt: case LLVMTrunc: case LLVMSelect: case LLVMPHI:
      break;
   default:
      return NULL;
   }
   LLVMValueRef found = NULL;
   const unsigned n = op == LLVMPHI ? LLVMCountIncoming(v) : (unsigned)LLVMGetNumOperands(v);
   for (unsigned i = 0; i < n; i++) {
      LLVMValueRef o = op == LLVMPHI ? LLVMGetIncomingValue(v, i) : LLVMGetOperand(v, i);
      LLVMValueRef r = int_ptr_source_rec(o, seen, depth + 1);
      if (r && found && r != found)
         return NULL;
      if (r)
         found = r;
   }
   return found;
}

static LLVMValueRef
int_ptr_source(LLVMValueRef inttoptr)
{
   struct hash_table *seen = _mesa_pointer_hash_table_create(NULL);
   LLVMValueRef r = int_ptr_source_rec(LLVMGetOperand(inttoptr, 0), seen, 0);
   _mesa_hash_table_destroy(seen, NULL);
   return r;
}

/* Which memory a pointer-typed phi/select points into: follows GEPs, casts,
 * selects and phis back to the argument / global / alloca they derive from.
 * 1 = found (kind/res/priv in 'out'), 0 = no constraint (cycle or null),
 * -1 = unsupported. */
static int
ptr_root(struct ctx *c, LLVMValueRef v, struct aval *out, struct hash_table *seen, unsigned depth)
{
   struct hash_entry *he = _mesa_hash_table_search(c->vals, v);
   if (he) {
      struct aval *a = he->data;
      if (a->kind == AV_NULL_PTR)
         return 0;
      if (!is_mem_ptr(a) || a->cand)
         return -1;
      out->kind = a->kind;
      out->res = a->res;
      out->priv = a->priv;
      return 1;
   }
   if (_mesa_hash_table_search(seen, v) || depth > 256)
      return 0;
   _mesa_hash_table_insert(seen, v, v);
   if (LLVMIsAConstantPointerNull(v) || LLVMIsAUndefValue(v) || LLVMIsAPoisonValue(v))
      return 0; /* null adds no buffer; undef may be taken as the other incoming pointer */
   if (LLVMIsAArgument(v) || LLVMIsAGlobalVariable(v) || LLVMIsAConstantExpr(v)) {
      struct aval *a = get(c, v);
      if (!a)
         return -1;
      if (a->kind == AV_NULL_PTR)
         return 0;
      if (!is_mem_ptr(a) || a->cand)
         return -1;
      out->kind = a->kind;
      out->res = a->res;
      out->priv = a->priv;
      return 1;
   }
   if (!LLVMIsAInstruction(v))
      return -1;
   LLVMValueRef ops[64];
   unsigned nops = 0;
   switch (LLVMGetInstructionOpcode(v)) {
   case LLVMGetElementPtr:
   case LLVMBitCast:
   case LLVMAddrSpaceCast:
      ops[nops++] = LLVMGetOperand(v, 0);
      break;
   case LLVMIntToPtr:
      if (!(ops[nops] = int_ptr_source(v)))
         return -1;
      nops++;
      break;
   case LLVMSelect:
      ops[nops++] = LLVMGetOperand(v, 1);
      ops[nops++] = LLVMGetOperand(v, 2);
      break;
   case LLVMPHI:
      for (unsigned i = 0, n = LLVMCountIncoming(v); i < n && nops < 64; i++)
         ops[nops++] = LLVMGetIncomingValue(v, i);
      break;
   default:
      return -1;
   }
   int found = 0;
   for (unsigned i = 0; i < nops; i++) {
      struct aval r;
      memset(&r, 0, sizeof(r));
      const int k = ptr_root(c, ops[i], &r, seen, depth + 1);
      if (k < 0)
         return -1;
      if (!k)
         continue;
      if (found && (r.kind != out->kind || r.res != out->res || r.priv != out->priv))
         return -1;
      out->kind = r.kind;
      out->res = r.res;
      out->priv = r.priv;
      found = 1;
   }
   return found;
}

static bool
ptr_root_of(struct ctx *c, LLVMValueRef v, struct aval *out)
{
   struct hash_table *seen = _mesa_pointer_hash_table_create(NULL);
   memset(out, 0, sizeof(*out));
   const int k = ptr_root(c, v, out, seen, 0);
   _mesa_hash_table_destroy(seen, NULL);
   return k > 0;
}

/* the buffers a pointer-typed phi can point into (bits), followed back like ptr_root; false if one of
 * them is not a buffer. */
static bool
ptr_cand_rec(struct ctx *c, LLVMValueRef v, uint64_t *mask, struct hash_table *seen, unsigned depth)
{
   struct hash_entry *he = _mesa_hash_table_search(c->vals, v);
   const struct aval *a = he ? he->data : NULL;
   if (!a && (LLVMIsAConstantPointerNull(v) || LLVMIsAUndefValue(v) || LLVMIsAPoisonValue(v)))
      return true;
   if (!a && (LLVMIsAArgument(v) || LLVMIsAGlobalVariable(v) || LLVMIsAConstantExpr(v)) && !(a = get(c, v)))
      return false;
   if (a) {
      *mask |= ptr_cand(a);
      return a->kind == AV_NULL_PTR || ptr_cand(a);
   }
   if (_mesa_hash_table_search(seen, v))
      return true;
   if (depth > 256 || !LLVMIsAInstruction(v))
      return false;
   _mesa_hash_table_insert(seen, v, v);
   switch (LLVMGetInstructionOpcode(v)) {
   case LLVMGetElementPtr:
   case LLVMBitCast:
   case LLVMAddrSpaceCast:
      return ptr_cand_rec(c, LLVMGetOperand(v, 0), mask, seen, depth + 1);
   case LLVMIntToPtr: {
      LLVMValueRef src = int_ptr_source(v);
      return src ? ptr_cand_rec(c, src, mask, seen, depth + 1) : false;
   }
   case LLVMSelect:
      return ptr_cand_rec(c, LLVMGetOperand(v, 1), mask, seen, depth + 1) &&
             ptr_cand_rec(c, LLVMGetOperand(v, 2), mask, seen, depth + 1);
   case LLVMPHI:
      for (unsigned i = 0, n = LLVMCountIncoming(v); i < n; i++)
         if (!ptr_cand_rec(c, LLVMGetIncomingValue(v, i), mask, seen, depth + 1))
            return false;
      return true;
   default:
      return false;
   }
}

static uint64_t
ptr_cand_of(struct ctx *c, LLVMValueRef v)
{
   struct hash_table *seen = _mesa_pointer_hash_table_create(NULL);
   uint64_t mask = 0;
   const bool ok = ptr_cand_rec(c, v, &mask, seen, 0);
   _mesa_hash_table_destroy(seen, NULL);
   return ok && util_bitcount64(mask) <= MAX_CAND ? mask : 0;
}

/* True when every pointer 'v' can be (through GEPs, casts, selects and phis) is
 * a null pointer: an argument bound as AV_NULL_PTR or a null constant. */
static bool
ptr_null_rec(struct ctx *c, LLVMValueRef v, struct hash_table *seen, unsigned depth)
{
   struct hash_entry *he = _mesa_hash_table_search(c->vals, v);
   if (he)
      return ((struct aval *)he->data)->kind == AV_NULL_PTR;
   if (_mesa_hash_table_search(seen, v))
      return true; /* a cycle adds no other root */
   if (depth > 256)
      return false;
   _mesa_hash_table_insert(seen, v, v);
   if (LLVMIsAConstantPointerNull(v) || LLVMIsAUndefValue(v) || LLVMIsAPoisonValue(v))
      return true;
   if (!LLVMIsAInstruction(v))
      return false;
   switch (LLVMGetInstructionOpcode(v)) {
   case LLVMGetElementPtr:
   case LLVMBitCast:
   case LLVMAddrSpaceCast:
      return ptr_null_rec(c, LLVMGetOperand(v, 0), seen, depth + 1);
   case LLVMIntToPtr: {
      LLVMValueRef src = int_ptr_source(v);
      return src ? ptr_null_rec(c, src, seen, depth + 1) : false;
   }
   case LLVMSelect:
      return ptr_null_rec(c, LLVMGetOperand(v, 1), seen, depth + 1) &&
             ptr_null_rec(c, LLVMGetOperand(v, 2), seen, depth + 1);
   case LLVMPHI:
      for (unsigned i = 0, n = LLVMCountIncoming(v); i < n; i++)
         if (!ptr_null_rec(c, LLVMGetIncomingValue(v, i), seen, depth + 1))
            return false;
      return true;
   default:
      return false;
   }
}

/* True when pointer 'v' may be null: some GEP / cast / select / phi path leads to
 * a null pointer (constant, absent argument) or to a pointer that may be null. */
static bool
ptr_may_null_rec(struct ctx *c, LLVMValueRef v, struct hash_table *seen, unsigned depth)
{
   struct hash_entry *he = _mesa_hash_table_search(c->vals, v);
   if (he) {
      const struct aval *a = he->data;
      return a->kind == AV_NULL_PTR || (is_mem_ptr(a) && a->nn);
   }
   if (_mesa_hash_table_search(seen, v))
      return false;
   if (depth > 256)
      return true;
   _mesa_hash_table_insert(seen, v, v);
   if (LLVMIsAConstantPointerNull(v))
      return true;
   if (LLVMIsAUndefValue(v) || LLVMIsAPoisonValue(v))
      return false; /* undef may be taken as any pointer: the other incoming one */
   if (LLVMIsAArgument(v) || LLVMIsAGlobalVariable(v) || LLVMIsAConstantExpr(v)) {
      const struct aval *a = get(c, v);
      return a && a->kind == AV_NULL_PTR;
   }
   if (!LLVMIsAInstruction(v))
      return false;
   switch (LLVMGetInstructionOpcode(v)) {
   case LLVMGetElementPtr:
   case LLVMBitCast:
   case LLVMAddrSpaceCast:
      return ptr_may_null_rec(c, LLVMGetOperand(v, 0), seen, depth + 1);
   case LLVMIntToPtr: {
      LLVMValueRef src = int_ptr_source(v);
      return src ? ptr_may_null_rec(c, src, seen, depth + 1) : true;
   }
   case LLVMSelect:
      return ptr_may_null_rec(c, LLVMGetOperand(v, 1), seen, depth + 1) ||
             ptr_may_null_rec(c, LLVMGetOperand(v, 2), seen, depth + 1);
   case LLVMPHI:
      for (unsigned i = 0, n = LLVMCountIncoming(v); i < n; i++)
         if (ptr_may_null_rec(c, LLVMGetIncomingValue(v, i), seen, depth + 1))
            return true;
      return false;
   default:
      return false;
   }
}

static bool
ptr_may_null(struct ctx *c, LLVMValueRef v)
{
   struct hash_table *seen = _mesa_pointer_hash_table_create(NULL);
   const bool r = ptr_may_null_rec(c, v, seen, 0);
   _mesa_hash_table_destroy(seen, NULL);
   return r;
}

static bool
ptr_root_all_null(struct ctx *c, LLVMValueRef v)
{
   struct hash_table *seen = _mesa_pointer_hash_table_create(NULL);
   const bool r = ptr_null_rec(c, v, seen, 0);
   _mesa_hash_table_destroy(seen, NULL);
   return r;
}

/* ---- instructions ---------------------------------------------------------- */

/* Sizes and member offsets of a type as this translator lays it out in memory:
 * LLVM's, except that a simdgroup_matrix's <64 x T> takes only the thread's two
 * elements (see emit_sgmat_call), so that arrays of matrices in thread memory
 * (indexed at run time, as in ggml's mul_mv_mma) need 8 bytes per matrix, not 256. */
/* only types made of nothing but matrices of one element size (esz bytes), so that a
 * byte offset in LLVM's layout maps to this one without knowing the type it points
 * into (constant-index getelementptrs are byte offsets in AIR: see sgmat_byte_offset) */
static bool
sgmat_pure(LLVMTypeRef t, unsigned *esz)
{
   switch (LLVMGetTypeKind(t)) {
   case LLVMVectorTypeKind: {
      if (!g_keep_subgroup_ops || LLVMGetVectorSize(t) != 64)
         return false;
      LLVMTypeKind ek = LLVMGetTypeKind(LLVMGetElementType(t));
      const unsigned e = ek == LLVMFloatTypeKind ? 4 : ek == LLVMHalfTypeKind ? 2 : 0;
      if (!e || (*esz && *esz != e))
         return false;
      *esz = e;
      return true;
   }
   case LLVMArrayTypeKind:
      return sgmat_pure(LLVMGetElementType(t), esz);
   case LLVMStructTypeKind: {
      const unsigned n = LLVMCountStructElementTypes(t);
      for (unsigned i = 0; i < n; i++)
         if (!sgmat_pure(LLVMStructGetTypeAtIndex(t, i), esz))
            return false;
      return n > 0;
   }
   default:
      return false;
   }
}

static bool
has_sgmat(LLVMTypeRef t)
{
   unsigned esz = 0;
   return sgmat_pure(t, &esz);
}

static uint64_t ty_align(struct ctx *c, LLVMTypeRef t);

static uint64_t
ty_size(struct ctx *c, LLVMTypeRef t)
{
   if (!has_sgmat(t))
      return LLVMABISizeOfType(c->td, t);
   switch (LLVMGetTypeKind(t)) {
   case LLVMVectorTypeKind:
      return 2 * LLVMABISizeOfType(c->td, LLVMGetElementType(t));
   case LLVMArrayTypeKind:
      return LLVMGetArrayLength2(t) * ty_size(c, LLVMGetElementType(t));
   default: { /* struct */
      uint64_t off = 0;
      for (unsigned i = 0, n = LLVMCountStructElementTypes(t); i < n; i++) {
         LLVMTypeRef et = LLVMStructGetTypeAtIndex(t, i);
         const uint64_t a = ty_align(c, et);
         off = (off + a - 1) / a * a + ty_size(c, et);
      }
      const uint64_t a = ty_align(c, t);
      return (off + a - 1) / a * a;
   }
   }
}

static uint64_t
ty_align(struct ctx *c, LLVMTypeRef t)
{
   if (!has_sgmat(t))
      return LLVMABIAlignmentOfType(c->td, t);
   switch (LLVMGetTypeKind(t)) {
   case LLVMVectorTypeKind:
      return 2 * LLVMABISizeOfType(c->td, LLVMGetElementType(t));
   case LLVMArrayTypeKind:
      return ty_align(c, LLVMGetElementType(t));
   default: {
      uint64_t a = 1;
      for (unsigned i = 0, n = LLVMCountStructElementTypes(t); i < n; i++) {
         const uint64_t ea = ty_align(c, LLVMStructGetTypeAtIndex(t, i));
         a = ea > a ? ea : a;
      }
      return a;
   }
   }
}

static uint64_t
ty_offset(struct ctx *c, LLVMTypeRef st, unsigned field)
{
   if (!has_sgmat(st))
      return LLVMOffsetOfElement(c->td, st, field);
   uint64_t off = 0;
   for (unsigned i = 0; i <= field; i++) {
      LLVMTypeRef et = LLVMStructGetTypeAtIndex(st, i);
      const uint64_t a = ty_align(c, et);
      off = (off + a - 1) / a * a;
      if (i < field)
         off += ty_size(c, et);
   }
   return off;
}

static nir_def *
gep_offset(struct ctx *c, LLVMValueRef inst)
{
   nir_builder *b = &c->b;
   LLVMTypeRef t = LLVMGetGEPSourceElementType(inst);
   const unsigned nidx = LLVMGetNumOperands(inst) - 1;
   nir_def *off = nir_imm_int(b, 0);
   for (unsigned i = 0; i < nidx && !c->failed; i++) {
      LLVMValueRef idx = LLVMGetOperand(inst, i + 1);
      if (i == 0) {
         uint64_t sz = ty_size(c, t);
         if (LLVMIsAConstantInt(idx))
            off = nir_iadd_imm(b, off, (int64_t)sz * LLVMConstIntGetSExtValue(idx));
         else {
            nir_def *iv = getd(c, idx);
            if (!iv)
               return off;
            off = nir_iadd(b, off, nir_imul_imm(b, nir_u2u32(b, iv), sz));
         }
         continue;
      }
      switch (LLVMGetTypeKind(t)) {
      case LLVMStructTypeKind: {
         unsigned field = (unsigned)LLVMConstIntGetZExtValue(idx);
         off = nir_iadd_imm(b, off, ty_offset(c, t, field));
         t = LLVMStructGetTypeAtIndex(t, field);
         break;
      }
      case LLVMArrayTypeKind:
      case LLVMVectorTypeKind: {
         LLVMTypeRef et = LLVMGetElementType(t);
         uint64_t sz = LLVMGetTypeKind(t) == LLVMVectorTypeKind ? LLVMABISizeOfType(c->td, et) : ty_size(c, et);
         if (LLVMIsAConstantInt(idx))
            off = nir_iadd_imm(b, off, (int64_t)sz * LLVMConstIntGetSExtValue(idx));
         else {
            nir_def *iv = getd(c, idx);
            if (!iv)
               return off;
            off = nir_iadd(b, off, nir_imul_imm(b, nir_u2u32(b, iv), sz));
         }
         t = et;
         break;
      }
      default:
         fail(c, "getelementptr into unsupported type");
         return off;
      }
   }
   return off;
}

/* Texture dimension metadata helper for all Metal texture/depth types. */
struct tex_dim_info {
   enum glsl_sampler_dim glsl_dim;
   bool is_array;
   bool is_depth;
   bool has_offset;    /* cube / cube_array have no integer offset operand */
   unsigned base_dims; /* non-array coordinate components (1, 2, or 3) */
};

static struct tex_dim_info
tex_dim_props(int dim)
{
   switch (dim) {
   case MF_AIR_TEX_1D:
      return (struct tex_dim_info){ GLSL_SAMPLER_DIM_1D, false, false, true, 1 };
   case MF_AIR_TEX_1D_ARRAY:
      return (struct tex_dim_info){ GLSL_SAMPLER_DIM_1D, true, false, true, 1 };
   case MF_AIR_TEX_2D:
      return (struct tex_dim_info){ GLSL_SAMPLER_DIM_2D, false, false, true, 2 };
   case MF_AIR_TEX_2D_ARRAY:
      return (struct tex_dim_info){ GLSL_SAMPLER_DIM_2D, true, false, true, 2 };
   case MF_AIR_TEX_3D:
      return (struct tex_dim_info){ GLSL_SAMPLER_DIM_3D, false, false, true, 3 };
   case MF_AIR_TEX_CUBE:
      return (struct tex_dim_info){ GLSL_SAMPLER_DIM_CUBE, false, false, false, 3 };
   case MF_AIR_TEX_CUBE_ARRAY:
      return (struct tex_dim_info){ GLSL_SAMPLER_DIM_CUBE, true, false, false, 3 };
   case MF_AIR_TEX_2D_DEPTH:
      return (struct tex_dim_info){ GLSL_SAMPLER_DIM_2D, false, true, true, 2 };
   case MF_AIR_TEX_2D_ARRAY_DEPTH:
      return (struct tex_dim_info){ GLSL_SAMPLER_DIM_2D, true, true, true, 2 };
   case MF_AIR_TEX_CUBE_DEPTH:
      return (struct tex_dim_info){ GLSL_SAMPLER_DIM_CUBE, false, true, false, 3 };
   case MF_AIR_TEX_CUBE_ARRAY_DEPTH:
      return (struct tex_dim_info){ GLSL_SAMPLER_DIM_CUBE, true, true, false, 3 };
   case MF_AIR_TEX_2D_MS:
      return (struct tex_dim_info){ GLSL_SAMPLER_DIM_MS, false, false, false, 2 };
   case MF_AIR_TEX_2D_MS_DEPTH:
      return (struct tex_dim_info){ GLSL_SAMPLER_DIM_MS, false, true, false, 2 };
   default:
      return (struct tex_dim_info){ GLSL_SAMPLER_DIM_2D, false, false, true, 2 };
   }
}

/* Parse texture dimension suffix ("texture_2d", "texture_2d_array", "texture_3d",
 * "texture_cube", "texture_cube_array", "texture_1d", "texture_1d_array",
 * "depth_2d", "depth_2d_array", "depth_cube", "depth_cube_array", "texture_2d_ms", "depth_2d_ms") with exact
 * boundary check ('.' or '\0'). The multisample arrays (texture_2d_ms_array,
 * depth_2d_ms_array) are not in the table: they fail as unknown intrinsics. */
static int
parse_tex_dim_suffix(const char *s)
{
   static const struct { const char *tag; int dim; } tbl[] = {
      { "texture_2d_array",   MF_AIR_TEX_2D_ARRAY },
      { "texture_1d_array",   MF_AIR_TEX_1D_ARRAY },
      { "texture_cube_array", MF_AIR_TEX_CUBE_ARRAY },
      { "texture_cube",       MF_AIR_TEX_CUBE },
      { "texture_3d",         MF_AIR_TEX_3D },
      { "texture_2d",         MF_AIR_TEX_2D },
      { "texture_1d",         MF_AIR_TEX_1D },
      { "depth_2d_array",     MF_AIR_TEX_2D_ARRAY_DEPTH },
      { "depth_cube_array",   MF_AIR_TEX_CUBE_ARRAY_DEPTH },
      { "depth_cube",         MF_AIR_TEX_CUBE_DEPTH },
      { "depth_2d",           MF_AIR_TEX_2D_DEPTH },
      { "texture_2d_ms",      MF_AIR_TEX_2D_MS },
      { "depth_2d_ms",        MF_AIR_TEX_2D_MS_DEPTH },
   };
   for (unsigned i = 0; i < sizeof(tbl) / sizeof(tbl[0]); i++) {
      size_t n = strlen(tbl[i].tag);
      if (!strncmp(s, tbl[i].tag, n) && (s[n] == '\0' || s[n] == '.'))
         return tbl[i].dim;
   }
   return -1;
}

static nir_alu_type
tex_dest_type_from_name(const char *name, bool is_float)
{
   if (is_float)
      return nir_type_float32;
   return strstr(name, ".s.") ? nir_type_int32 : nir_type_uint32;
}

/* Append an integer array layer (converted to float for sample/gather or kept int for txf) */
static nir_def *
append_coord_layer(nir_builder *b, nir_def *coord, nir_def *layer, bool as_float)
{
   nir_def *l = as_float ? nir_u2f32(b, nir_u2u32(b, layer)) : nir_u2u32(b, layer);
   unsigned nc = coord->num_components;
   nir_def *comps[4];
   for (unsigned i = 0; i < nc && i < 3; i++)
      comps[i] = nir_channel(b, coord, i);
   comps[nc] = l;
   return nir_vec(b, comps, nc + 1);
}

/* air.sample_texture_{1d,1d_array,2d,2d_array,3d,cube,cube_array}.*
 * air.sample_depth_{2d,2d_array,cube}.*
 * air.sample_compare_depth_{2d,2d_array,cube}.* */
static nir_def *
sample_tex(struct ctx *c, LLVMValueRef call, const char *name, int dim, bool is_compare)
{
   const struct tex_dim_info di = tex_dim_props(dim);
   const unsigned nargs = LLVMGetNumArgOperands(call);
   struct aval *tex = get_tex(c, LLVMGetOperand(call, 0));
   struct aval *smp = get(c, LLVMGetOperand(call, 1));
   /* Depth sample/compare intrinsics have an i32 mode operand at index 2 before coord */
   unsigned idx = di.is_depth ? 3 : 2;
   nir_def *coord = getd(c, LLVMGetOperand(call, idx++));
   nir_def *layer = di.is_array ? getd(c, LLVMGetOperand(call, idx++)) : NULL;
   nir_def *cmp_ref = is_compare ? getd(c, LLVMGetOperand(call, idx++)) : NULL;
   if (c->failed)
      return NULL;
   /* a null texture samples as zero whatever the sampler (may be undef too) */
   if (tex->kind != AV_TEXTURE || (tex->res != ~0u && smp->kind != AV_SAMPLER)) {
      fail(c, "texture sample with non-argument texture/sampler (argument buffers)");
      return NULL;
   }
   nir_builder *b = &c->b;
   LLVMTypeRef ret_st = LLVMTypeOf(call);
   LLVMTypeRef ret_v = LLVMGetTypeKind(ret_st) == LLVMStructTypeKind
      ? LLVMStructGetTypeAtIndex(ret_st, 0) : ret_st;
   unsigned rn = 4, rbits = 32;
   bool rf = true;
   type_shape(ret_v, &rn, &rbits, &rf);
   if (tex->res == ~0u)
      return nir_imm_zero(b, rn, rbits);

   LLVMValueRef offset = NULL;
   if (di.has_offset) {
      idx++; /* skip i1 unnormalized/clamp flag */
      offset = idx < nargs ? LLVMGetOperand(call, idx++) : NULL;
   }
   LLVMValueRef is_lod_v = idx < nargs ? LLVMGetOperand(call, idx++) : NULL;
   LLVMValueRef bias_or_lod = idx < nargs ? LLVMGetOperand(call, idx++) : NULL;
   /* min_lod_clamp(m) (2v: was dropped), 0 without one */
   LLVMValueRef min_lod_v = idx < nargs ? LLVMGetOperand(call, idx++) : NULL;
   const bool zero_mlc = !min_lod_v || LLVMGetTypeKind(LLVMTypeOf(min_lod_v)) != LLVMFloatTypeKind ||
                         (LLVMIsAConstantFP(min_lod_v) && LLVMConstRealGetDouble(min_lod_v, &(LLVMBool){0}) == 0.0);
   const bool zero_off = !offset || LLVMIsAConstantAggregateZero(offset) ||
                         (LLVMIsAConstantInt(offset) && LLVMConstIntGetZExtValue(offset) == 0);
   const bool zero_bl = !bias_or_lod ||
                        (LLVMIsAConstantFP(bias_or_lod) &&
                         LLVMConstRealGetDouble(bias_or_lod, &(LLVMBool){0}) == 0.0);
   const bool is_explicit_lod = is_lod_v && LLVMIsAConstantInt(is_lod_v) &&
                                LLVMConstIntGetZExtValue(is_lod_v) != 0;
   if (tex->res < 16)
      c->info->texture_dim[tex->res] = (uint8_t)dim;
   if (coord->bit_size == 16)
      coord = nir_f2f32(b, coord);
   unsigned ncoord = di.base_dims;
   if (di.is_array) {
      coord = append_coord_layer(b, coord, layer, true);
      ncoord = di.base_dims + 1;
   }
   const bool non_fs = b->shader->info.stage != MESA_SHADER_FRAGMENT;
   const bool use_txl = non_fs || is_explicit_lod;
   const bool use_txb = !use_txl && !zero_bl;
   unsigned nsrcs = 1 + (!zero_off ? 1 : 0) + ((use_txl || use_txb) ? 1 : 0) + (is_compare ? 1 : 0) + (zero_mlc ? 0 : 1);
   nir_tex_instr *t = nir_tex_instr_create(b->shader, nsrcs);
   t->sampler_dim = di.glsl_dim;
   t->is_array = di.is_array;
   t->is_shadow = is_compare;
   t->op = use_txl ? nir_texop_txl : (use_txb ? nir_texop_txb : nir_texop_tex);
   if (!zero_mlc) {
      nir_def *m = getd(c, min_lod_v);
      if (m && m->bit_size == 16)
         m = nir_f2f32(b, m);
      t->src[nsrcs - 1] = nir_tex_src_for_ssa(nir_tex_src_min_lod, m ? m : nir_imm_float(b, 0.0f));
   }
   t->dest_type = tex_dest_type_from_name(name, rf);
   t->coord_components = ncoord;
   t->texture_index = tex->res;
   t->sampler_index = smp->res;
   unsigned si = 0;
   t->src[si++] = nir_tex_src_for_ssa(nir_tex_src_coord, coord);
   if (is_compare) {
      if (cmp_ref->bit_size == 16)
         cmp_ref = nir_f2f32(b, cmp_ref);
      t->src[si++] = nir_tex_src_for_ssa(nir_tex_src_comparator, cmp_ref);
   }
   if (!zero_off)
      t->src[si++] = nir_tex_src_for_ssa(nir_tex_src_offset, getd(c, offset));
   if (use_txl) {
      /* kernels (no derivatives) sample at LOD 0: bias(b) adds to it (Apple's GPU, r2u/lod.m:
       * bias and level give the same in a kernel; 2v: the bias was dropped) */
      nir_def *lod = !zero_bl ? getd(c, bias_or_lod) : nir_imm_float(b, 0.0f);
      if (lod && lod->bit_size == 16) lod = nir_f2f32(b, lod);
      t->src[si++] = nir_tex_src_for_ssa(nir_tex_src_lod, lod ? lod : nir_imm_float(b, 0.0f));
   } else if (use_txb) {
      nir_def *bi = getd(c, bias_or_lod);
      if (bi && bi->bit_size == 16) bi = nir_f2f32(b, bi);
      t->src[si++] = nir_tex_src_for_ssa(nir_tex_src_bias, bi ? bi : nir_imm_float(b, 0.0f));
   }
   if (c->failed)
      return NULL;
   nir_def_init(&t->instr, &t->def, is_compare ? 1 : 4, 32);
   nir_builder_instr_insert(b, &t->instr);
   nir_def *res = &t->def;
   if (di.is_depth && !is_compare && rn == 1)
      res = nir_channel(b, res, 0);
   if (rbits == 16)
      res = rf ? nir_f2f16(b, res) : (t->dest_type == nir_type_int32 ? nir_i2i16(b, res) : nir_u2u16(b, res));
   return res;
}

/* air.gather_texture_{2d,2d_array,cube}.*
 * air.gather_depth_{2d,2d_array,cube}.*
 * air.gather_compare_depth_{2d,2d_array,cube}.* */
static nir_def *
gather_tex(struct ctx *c, LLVMValueRef call, const char *name, int dim, bool is_compare)
{
   const struct tex_dim_info di = tex_dim_props(dim);
   const unsigned nargs = LLVMGetNumArgOperands(call);
   struct aval *tex = get_tex(c, LLVMGetOperand(call, 0));
   struct aval *smp = get(c, LLVMGetOperand(call, 1));
   unsigned idx = di.is_depth ? 3 : 2;
   nir_def *coord = getd(c, LLVMGetOperand(call, idx++));
   nir_def *layer = di.is_array ? getd(c, LLVMGetOperand(call, idx++)) : NULL;
   nir_def *cmp_ref = is_compare ? getd(c, LLVMGetOperand(call, idx++)) : NULL;
   if (c->failed)
      return NULL;
   if (tex->kind != AV_TEXTURE || (tex->res != ~0u && smp->kind != AV_SAMPLER)) {
      fail(c, "texture gather with non-argument texture/sampler");
      return NULL;
   }
   nir_builder *b = &c->b;
   LLVMTypeRef ret_st = LLVMTypeOf(call);
   LLVMTypeRef ret_v = LLVMGetTypeKind(ret_st) == LLVMStructTypeKind
      ? LLVMStructGetTypeAtIndex(ret_st, 0) : ret_st;
   unsigned rn = 4, rbits = 32;
   bool rf = true;
   type_shape(ret_v, &rn, &rbits, &rf);
   if (tex->res == ~0u)
      return nir_imm_zero(b, rn, rbits);

   LLVMValueRef offset = NULL;
   if (di.has_offset) {
      idx++; /* skip i1 clamp/coord flag */
      offset = idx < nargs ? LLVMGetOperand(call, idx++) : NULL;
   }
   unsigned comp = 0;
   if (!di.is_depth && idx < nargs) {
      LLVMValueRef cv = LLVMGetOperand(call, idx++);
      if (LLVMIsAConstantInt(cv))
         comp = (unsigned)LLVMConstIntGetZExtValue(cv) & 3u;
   }
   const bool zero_off = !offset || LLVMIsAConstantAggregateZero(offset) ||
                         (LLVMIsAConstantInt(offset) && LLVMConstIntGetZExtValue(offset) == 0);
   if (tex->res < 16)
      c->info->texture_dim[tex->res] = (uint8_t)dim;
   if (coord->bit_size == 16)
      coord = nir_f2f32(b, coord);
   unsigned ncoord = di.base_dims;
   if (di.is_array) {
      coord = append_coord_layer(b, coord, layer, true);
      ncoord = di.base_dims + 1;
   }
   unsigned nsrcs = 1 + (!zero_off ? 1 : 0) + (is_compare ? 1 : 0);
   nir_tex_instr *t = nir_tex_instr_create(b->shader, nsrcs);
   t->sampler_dim = di.glsl_dim;
   t->is_array = di.is_array;
   t->is_shadow = is_compare;
   t->op = nir_texop_tg4;
   t->component = comp;
   t->dest_type = tex_dest_type_from_name(name, rf);
   t->coord_components = ncoord;
   t->texture_index = tex->res;
   t->sampler_index = smp->res;
   unsigned si = 0;
   t->src[si++] = nir_tex_src_for_ssa(nir_tex_src_coord, coord);
   if (is_compare) {
      if (cmp_ref->bit_size == 16)
         cmp_ref = nir_f2f32(b, cmp_ref);
      t->src[si++] = nir_tex_src_for_ssa(nir_tex_src_comparator, cmp_ref);
   }
   if (!zero_off)
      t->src[si++] = nir_tex_src_for_ssa(nir_tex_src_offset, getd(c, offset));
   if (c->failed)
      return NULL;
   nir_def_init(&t->instr, &t->def, 4, 32);
   nir_builder_instr_insert(b, &t->instr);
   nir_def *res = &t->def;
   if (rbits == 16)
      res = rf ? nir_f2f16(b, res) : (t->dest_type == nir_type_int32 ? nir_i2i16(b, res) : nir_u2u16(b, res));
   return res;
}

/* air.read_texture_{1d,1d_array,2d,2d_array,3d,cube,cube_array,2d_ms}[.i16].*
 * air.read_depth_{2d,2d_array,cube,cube_array,2d_ms}[.i16].*
 * A cube face is read as image 'face' of a 2D array, a cube array's as image 6 * index + face. */
static nir_def *
read_tex(struct ctx *c, LLVMValueRef call, const char *name, int dim)
{
   const struct tex_dim_info di = tex_dim_props(dim);
   const bool is_cube_face = di.glsl_dim == GLSL_SAMPLER_DIM_CUBE;
   const bool is_ms = di.glsl_dim == GLSL_SAMPLER_DIM_MS;
   const unsigned nargs = LLVMGetNumArgOperands(call);
   struct aval *tex = get_tex(c, LLVMGetOperand(call, 0));
   /* op(0)=tex, op(1)=read_sampler, [op(2)=i32 mode if depth], coord, [layer/face], [offset], lod;
    * multisampled: coord, sample, (an i32 1) */
   unsigned idx = di.is_depth ? 3 : 2;
   nir_def *coord = getd(c, LLVMGetOperand(call, idx++));
   if (is_ms) {
      nir_def *sample = idx < nargs ? getd(c, LLVMGetOperand(call, idx)) : NULL;
      if (c->failed)
         return NULL;
      if (!tex || tex->kind != AV_TEXTURE || !sample) {
         fail(c, "read of a multisample texture with a non-argument texture or no sample index");
         return NULL;
      }
      nir_builder *b = &c->b;
      LLVMTypeRef ret_st = LLVMTypeOf(call);
      LLVMTypeRef ret_v = LLVMGetTypeKind(ret_st) == LLVMStructTypeKind ? LLVMStructGetTypeAtIndex(ret_st, 0) : ret_st;
      unsigned rn = 4, rbits = 32;
      bool rf = true;
      type_shape(ret_v, &rn, &rbits, &rf);
      if (tex->res == ~0u)
         return nir_imm_zero(b, rn, rbits);
      if (tex->res < 16)
         c->info->texture_dim[tex->res] = (uint8_t)dim;
      if (coord->bit_size != 32)
         coord = nir_u2u32(b, coord);
      /* the sample of pixel 'coord' (the back end knows the samples' layout) */
      nir_tex_instr *t = nir_tex_instr_create(b->shader, 2);
      t->sampler_dim = GLSL_SAMPLER_DIM_MS;
      t->op = nir_texop_txf_ms;
      t->dest_type = tex_dest_type_from_name(name, rf);
      t->coord_components = 2;
      t->texture_index = tex->res;
      t->sampler_index = tex->res;
      t->src[0] = nir_tex_src_for_ssa(nir_tex_src_coord, coord);
      t->src[1] = nir_tex_src_for_ssa(nir_tex_src_ms_index, nir_u2u32(b, sample));
      nir_def_init(&t->instr, &t->def, 4, 32);
      nir_builder_instr_insert(b, &t->instr);
      nir_def *res = &t->def;
      if (di.is_depth && rn == 1)
         res = nir_channel(b, res, 0);
      if (rbits == 16)
         res = rf ? nir_f2f16(b, res) : (t->dest_type == nir_type_int32 ? nir_i2i16(b, res) : nir_u2u16(b, res));
      return res;
   }
   nir_def *layer = (di.is_array || is_cube_face) ? getd(c, LLVMGetOperand(call, idx++)) : NULL;
   /* cube arrays: face, then the array index */
   nir_def *cube_index = is_cube_face && di.is_array ? getd(c, LLVMGetOperand(call, idx++)) : NULL;
   /* read_texture_cube has no offset operand; non-cube read has an offset operand before lod */
   if (!is_cube_face && idx < nargs)
      idx++; /* skip offset (zero in Metal read()) */
   nir_def *lod = idx < nargs ? getd(c, LLVMGetOperand(call, idx)) : NULL;
   if (c->failed)
      return NULL;
   if (!tex || tex->kind != AV_TEXTURE) {
      fail(c, "read_texture with non-argument texture");
      return NULL;
   }
   nir_builder *b = &c->b;
   LLVMTypeRef ret_st = LLVMTypeOf(call);
   LLVMTypeRef ret_v = LLVMGetTypeKind(ret_st) == LLVMStructTypeKind
      ? LLVMStructGetTypeAtIndex(ret_st, 0) : ret_st;
   unsigned rn = 4, rbits = 32;
   bool rf = true;
   type_shape(ret_v, &rn, &rbits, &rf);
   if (tex->res == ~0u)
      return nir_imm_zero(b, rn, rbits);
   if (tex->res < 16)
      c->info->texture_dim[tex->res] = (uint8_t)dim;
   if (coord->bit_size != 32)
      coord = nir_u2u32(b, coord);
   unsigned ncoord = is_cube_face ? 2 : di.base_dims;
   if (cube_index)
      layer = nir_iadd(b, nir_imul_imm(b, nir_u2u32(b, cube_index), 6), nir_u2u32(b, layer));
   if (di.is_array || is_cube_face) {
      coord = append_coord_layer(b, coord, layer, false);
      ncoord += 1;
   }
   nir_tex_instr *t = nir_tex_instr_create(b->shader, 2);
   /* Cube texelFetch uses 2D-array addressing (x, y, face) on V3D TMU */
   t->sampler_dim = is_cube_face ? GLSL_SAMPLER_DIM_2D : di.glsl_dim;
   t->is_array = di.is_array || is_cube_face;
   t->op = nir_texop_txf;
   t->dest_type = tex_dest_type_from_name(name, rf);
   t->coord_components = ncoord;
   t->texture_index = tex->res;
   t->sampler_index = tex->res;
   t->src[0] = nir_tex_src_for_ssa(nir_tex_src_coord, coord);
   t->src[1] = nir_tex_src_for_ssa(nir_tex_src_lod, lod ? nir_u2u32(b, lod) : nir_imm_int(b, 0));
   nir_def_init(&t->instr, &t->def, 4, 32);
   nir_builder_instr_insert(b, &t->instr);
   nir_def *res = &t->def;
   if (di.is_depth && rn == 1)
      res = nir_channel(b, res, 0);
   if (rbits == 16)
      res = rf ? nir_f2f16(b, res) : (t->dest_type == nir_type_int32 ? nir_i2i16(b, res) : nir_u2u16(b, res));
   return res;
}

/* air.write_texture_{1d,1d_array,2d,2d_array,3d,cube,cube_array}[.i16].* (a cube array's image
 * 6 * index + face, as image_store's third coordinate) */
static void
write_tex(struct ctx *c, LLVMValueRef call, const char *name, int dim)
{
   const struct tex_dim_info di = tex_dim_props(dim);
   const bool is_cube_face = di.glsl_dim == GLSL_SAMPLER_DIM_CUBE;
   struct aval *tex = get_tex(c, LLVMGetOperand(call, 0));
   unsigned idx = 1;
   nir_def *coord = getd(c, LLVMGetOperand(call, idx++));
   nir_def *layer = (di.is_array || is_cube_face) ? getd(c, LLVMGetOperand(call, idx++)) : NULL;
   nir_def *cube_index = is_cube_face && di.is_array ? getd(c, LLVMGetOperand(call, idx++)) : NULL;
   nir_def *val = getd(c, LLVMGetOperand(call, idx++));
   const unsigned nargs = LLVMGetNumArgOperands(call);
   nir_def *lod = NULL;
   if (dim != MF_AIR_TEX_1D && dim != MF_AIR_TEX_1D_ARRAY && idx + 1 < nargs)
      lod = getd(c, LLVMGetOperand(call, idx));
   if (c->failed)
      return;
   if (!tex || tex->kind != AV_TEXTURE) {
      fail(c, "write_texture on non-texture");
      return;
   }
   if (tex->res == ~0u)
      return;
   nir_builder *b = &c->b;
   if (tex->res < 16)
      c->info->texture_dim[tex->res] = (uint8_t)dim;
   if (coord->bit_size != 32)
      coord = nir_u2u32(b, coord);
   if (cube_index)
      layer = nir_iadd(b, nir_imul_imm(b, nir_u2u32(b, cube_index), 6), nir_u2u32(b, layer));
   if (di.is_array || is_cube_face)
      coord = append_coord_layer(b, coord, layer, false);
   nir_def *c4 = nir_pad_vec4(b, coord);
   nir_def *lod32 = lod ? (lod->bit_size == 32 ? lod : nir_u2u32(b, lod)) : nir_imm_int(b, 0);
   const bool is_signed = strstr(name, ".s.") != NULL;
   const bool is_uint = strstr(name, ".u.") != NULL;
   const bool is_float = !is_signed && !is_uint;
   nir_def *v32 = val;
   if (val->bit_size != 32)
      v32 = is_float ? nir_f2f32(b, val) : (is_signed ? nir_i2i32(b, val) : nir_u2u32(b, val));
   nir_def *v4 = nir_pad_vec4(b, v32);
   nir_image_store(b, nir_imm_int(b, tex->res), c4, nir_imm_int(b, 0), v4, lod32,
                   .image_dim = di.glsl_dim,
                   .image_array = di.is_array,
                   .format = is_float ? PIPE_FORMAT_R32G32B32A32_FLOAT
                             : is_signed ? PIPE_FORMAT_R32G32B32A32_SINT
                                         : PIPE_FORMAT_R32G32B32A32_UINT,
                   .src_type = is_float ? nir_type_float32
                               : is_signed ? nir_type_int32
                                           : nir_type_uint32);
   if (tex->res + 1 > b->shader->info.num_images)
      b->shader->info.num_images = tex->res + 1;
   b->shader->info.writes_memory = true;
}

static nir_def *
query_tex_size(struct ctx *c, LLVMValueRef call, int dim, unsigned comp)
{
   const struct tex_dim_info di = tex_dim_props(dim);
   struct aval *tex = get_tex(c, LLVMGetOperand(call, 0));
   nir_def *lod = LLVMGetNumArgOperands(call) > 1 ? getd(c, LLVMGetOperand(call, 1)) : NULL;
   if (c->failed)
      return NULL;
   if (!tex || tex->kind != AV_TEXTURE) {
      fail(c, "texture query on non-argument texture");
      return NULL;
   }
   nir_builder *b = &c->b;
   if (tex->res == ~0u)
      return nir_imm_int(b, 0);
   if (tex->res < 16)
      c->info->texture_dim[tex->res] = (uint8_t)dim;
   /* txs result components: 1D->1, 1D_array->2, 2D/cube->2, 2D_array/3D/cube_array->3 */
   unsigned txs_base = (di.glsl_dim == GLSL_SAMPLER_DIM_CUBE) ? 2 : di.base_dims;
   unsigned nres = txs_base + (di.is_array ? 1 : 0);
   nir_tex_instr *t = nir_tex_instr_create(b->shader, 1);
   t->sampler_dim = di.glsl_dim;
   t->is_array = di.is_array;
   t->op = nir_texop_txs;
   t->dest_type = nir_type_int32;
   t->texture_index = tex->res;
   t->sampler_index = tex->res;
   t->src[0] = nir_tex_src_for_ssa(nir_tex_src_lod, lod ? nir_i2i32(b, lod) : nir_imm_int(b, 0));
   nir_def_init(&t->instr, &t->def, nres, 32);
   nir_builder_instr_insert(b, &t->instr);
   return nres > 1 ? nir_channel(b, &t->def, comp) : &t->def;
}

static bool
starts(const char *s, const char *p)
{
   return !strncmp(s, p, strlen(p));
}

static unsigned
result_bits(LLVMTypeRef t)
{
   unsigned n, bits;
   bool f;
   return type_shape(t, &n, &bits, &f) ? bits : 32;
}

static nir_def *
imageblock_pixel_offset(struct ctx *c, nir_def *x, nir_def *y)
{
   nir_builder *b = &c->b;
   nir_def *ib_w = c->ib_size_def ? nir_channel(b, c->ib_size_def, 0)
                                  : nir_channel(b, nir_load_workgroup_size(b), 0);
   nir_def *idx = nir_iadd(b, nir_imul(b, nir_u2u32(b, y), ib_w), nir_u2u32(b, x));
   nir_def *off = nir_imul_imm(b, idx, c->info->imageblock_pixel_bytes);
   return c->ib_base_const ? nir_iadd(b, off, &c->ib_base_const->def) : off;
}

/* Code run only where 'cond' holds, in either CFG mode: an if in structured NIR, else (one
 * nir_block per LLVM block, before nir_lower_goto_ifs) a block of its own that jumps to a join
 * block, as the float atomic's compare-and-swap loop does. cond_end continues after it. */
static nir_block *
cond_begin(struct ctx *c, nir_def *cond)
{
   nir_builder *b = &c->b;
   if (b->impl->structured) {
      nir_push_if(b, cond);
      return NULL;
   }
   nir_block *then_blk = nir_block_create(b->impl), *join = nir_block_create(b->impl);
   exec_list_push_tail(&b->impl->body, &then_blk->cf_node.node);
   then_blk->cf_node.parent = &b->impl->cf_node;
   exec_list_push_tail(&b->impl->body, &join->cf_node.node);
   join->cf_node.parent = &b->impl->cf_node;
   nir_goto_if(b, then_blk, cond, join);
   b->cursor = nir_after_block(then_blk);
   return join;
}

static void
cond_end(struct ctx *c, nir_block *join)
{
   nir_builder *b = &c->b;
   if (!join) {
      nir_pop_if(b, NULL);
      return;
   }
   nir_goto(b, join);
   b->cursor = nir_after_block(join);
}

static bool
emit_imageblock_call(struct ctx *c, LLVMValueRef inst, const char *name, unsigned nargs)
{
   nir_builder *b = &c->b;
   const bool tile_load = starts(name, "air.load.implicit_imageblock.");
   if (tile_load || starts(name, "air.store.implicit_imageblock.")) {
      /* load(member_off, coord, i32 0, i16 0) / store(value, member_off, coord, i32 0, i16 0):
       * the render target in memory (MF_AIR_TILE_RT_SLOT), at this threadgroup's tile */
      const unsigned o = tile_load ? 0 : 1;
      if (nargs != o + 4 || !c->tile_members) {
         fail(c, "%s: %s", name, c->tile_members ? "unexpected operands" : "no implicit imageblock argument");
         return true;
      }
      LLVMValueRef mo = LLVMGetOperand(inst, o), s0 = LLVMGetOperand(inst, o + 2), s1 = LLVMGetOperand(inst, o + 3);
      if (!LLVMIsAConstantInt(mo) || !LLVMIsAConstantInt(s0) || LLVMConstIntGetZExtValue(s0) ||
          !LLVMIsAConstantInt(s1) || LLVMConstIntGetZExtValue(s1)) {
         fail(c, "%s with a variable member or a sample/layer other than 0 (multisampled tile memory)", name);
         return true;
      }
      const uint32_t off = (uint32_t)LLVMConstIntGetZExtValue(mo);
      unsigned k = 0;
      while (k < c->tile_members && c->tile_member_off[k] != off)
         k++;
      if (k == c->tile_members) {
         fail(c, "%s: no render target member at byte %u of the imageblock", name, off);
         return true;
      }
      const unsigned slot = MF_AIR_TILE_RT_SLOT(c->tile_member_rt[k]);
      if (c->info->texture_mask & (1u << slot)) {
         fail(c, "texture %u is both an argument and render target %u's tile memory", slot, c->tile_member_rt[k]);
         return true;
      }
      nir_def *coord = getd(c, LLVMGetOperand(inst, o + 1));
      nir_def *val = tile_load ? NULL : getd(c, LLVMGetOperand(inst, 0));
      if (c->failed)
         return true;
      if (coord->num_components != 2) {
         fail(c, "%s requires a 2-component coordinate", name);
         return true;
      }
      if (coord->bit_size != 32)
         coord = nir_u2u32(b, coord);
      nir_def *origin = nir_imul(b, nir_trim_vector(b, nir_load_workgroup_id(b), 2), c->ib_size_def);
      nir_def *pos = nir_iadd(b, origin, coord);
      /* a coordinate outside the tile (imageblock width x height) is no pixel of it: Apple's GPU
       * reads (0, 0, 0, 0) there (tile_capture: QuartzCore's tile_downsample_1 reads up to twice
       * the tile size; measured with the output texture set to 4 first, it writes 0) - here it
       * would have been the next tile's pixel in memory (2z2 hardware run, 16365 values); a store
       * there is dropped, as Apple's GPU drops it (measured: writes at x + 32 / y + 40 of a 32x32
       * tile change no pixel of the render target, writes at x + 16 land in the tile) */
      nir_def *inside = nir_iand(b, nir_ult(b, nir_channel(b, coord, 0), nir_channel(b, c->ib_size_def, 0)),
                                 nir_ult(b, nir_channel(b, coord, 1), nir_channel(b, c->ib_size_def, 1)));
      c->info->texture_dim[slot] = (uint8_t)MF_AIR_TEX_2D;
      if (tile_load) {
         unsigned rn = 4, rbits = 32;
         bool rf = true;
         type_shape(LLVMTypeOf(inst), &rn, &rbits, &rf);
         if (!rf) {
            fail(c, "%s: integer tile memory is not supported", name);
            return true;
         }
         nir_tex_instr *t = nir_tex_instr_create(b->shader, 2);
         t->sampler_dim = GLSL_SAMPLER_DIM_2D;
         t->op = nir_texop_txf;
         t->dest_type = nir_type_float32;
         t->coord_components = 2;
         t->texture_index = slot;
         t->sampler_index = slot;
         t->src[0] = nir_tex_src_for_ssa(nir_tex_src_coord, pos);
         t->src[1] = nir_tex_src_for_ssa(nir_tex_src_lod, nir_imm_int(b, 0));
         nir_def_init(&t->instr, &t->def, 4, 32);
         nir_builder_instr_insert(b, &t->instr);
         nir_def *res = nir_bcsel(b, inside, &t->def, nir_imm_zero(b, 4, 32));
         if (rn < 4)
            res = nir_trim_vector(b, res, rn);
         if (rbits == 16)
            res = nir_f2f16(b, res);
         set_def(c, inst, res);
      } else {
         if (val->bit_size != 32)
            val = nir_f2f32(b, val);
         nir_block *join = cond_begin(c, inside);
         nir_image_store(b, nir_imm_int(b, slot), nir_pad_vec4(b, pos), nir_imm_int(b, 0), nir_pad_vec4(b, val),
                         nir_imm_int(b, 0), .image_dim = GLSL_SAMPLER_DIM_2D, .image_array = false,
                         .format = PIPE_FORMAT_R32G32B32A32_FLOAT, .src_type = nir_type_float32);
         cond_end(c, join);
         if (slot + 1 > b->shader->info.num_images)
            b->shader->info.num_images = slot + 1;
         b->shader->info.writes_memory = true;
      }
      return true;
   }
   if (!strcmp(name, "air.get_imageblock_width") || !strcmp(name, "air.get_imageblock_height")) {
      unsigned comp = strstr(name, "height") ? 1 : 0;
      nir_def *dim = c->ib_size_def ? nir_channel(b, c->ib_size_def, comp)
                                    : nir_channel(b, nir_load_workgroup_size(b), comp);
      set_def(c, inst, nir_u2uN(b, dim, result_bits(LLVMTypeOf(inst))));
      return true;
   }
   if (!strcmp(name, "air.imageblock_data")) {
      if (!c->info->imageblock_pixel_bytes) {
         struct aval *a = new_val(c, inst, AV_NULL_PTR);
         a->res = ~0u;
         return true;
      }
      nir_def *coord = nargs >= 1 ? getd(c, LLVMGetOperand(inst, 0)) : NULL;
      if (c->failed)
         return true;
      if (!coord || coord->num_components != 2) {
         fail(c, "air.imageblock_data requires a 2-component coordinate");
         return true;
      }
      for (unsigned i = 1; i < nargs; i++) {
         LLVMValueRef op = LLVMGetOperand(inst, i);
         if (!LLVMIsAConstantInt(op) || LLVMConstIntGetZExtValue(op) != 0) {
            fail(c, "air.imageblock_data with non-zero sample/layer operand %u", i);
            return true;
         }
      }
      struct aval *a = new_val(c, inst, AV_PTR_SHARED);
      a->res = 0;
      LLVMValueRef coord_v = LLVMGetOperand(inst, 0);
      if (LLVMIsNull(coord_v) || LLVMIsAConstantAggregateZero(coord_v))
         a->offset = c->ib_base_const ? &c->ib_base_const->def : nir_imm_int(b, 0);
      else
         a->offset = imageblock_pixel_offset(c, nir_channel(b, coord, 0), nir_channel(b, coord, 1));
      return true;
   }
   if (starts(name, "air.write_imageblock_slice_to_texture_2d.")) {
      /* air.write_imageblock_slice_to_texture_2d.<coord>.<val>(
       *    tex, slice_ptr, i1, origin, size, dst, lod, i1, i32) */
      if (!c->info->imageblock_pixel_bytes)
         return true;
      if (nargs < 7) {
         fail(c, "%s with %u operands", name, nargs);
         return true;
      }
      const char *last_dot = strrchr(name, '.');
      const char *vt = last_dot ? last_dot + 1 : "";
      unsigned count = 1, bits = 0;
      char kind = 0;
      if (sscanf(vt, "v%u%c%u", &count, &kind, &bits) != 3) {
         count = 1;
         if (sscanf(vt, "%c%u", &kind, &bits) != 2)
            kind = 0;
      }
      if ((kind != 'f' && kind != 'i') || (bits != 16 && bits != 32) || count < 1 || count > 4) {
         fail(c, "%s unsupported pixel type %s", name, vt);
         return true;
      }
      struct aval *tex = get_tex(c, LLVMGetOperand(inst, 0));
      struct aval *slice = get(c, LLVMGetOperand(inst, 1));
      nir_def *origin = getd(c, LLVMGetOperand(inst, 3));
      LLVMValueRef size_v = LLVMGetOperand(inst, 4);
      nir_def *size = (LLVMIsAUndefValue(size_v) || LLVMIsAPoisonValue(size_v))
         ? (c->ib_size_def ? c->ib_size_def : nir_trim_vector(b, nir_load_workgroup_size(b), 2))
         : getd(c, size_v);
      if (LLVMIsAConstant(size_v) && !LLVMIsAUndefValue(size_v) && !LLVMIsAPoisonValue(size_v)) {
         LLVMValueRef e0 = LLVMGetAggregateElement(size_v, 0);
         LLVMValueRef e1 = LLVMGetAggregateElement(size_v, 1);
         if (e0 && LLVMIsAConstantInt(e0)) {
            uint32_t sw = (uint32_t)LLVMConstIntGetZExtValue(e0);
            if (sw > c->info->imageblock_min_w)
               c->info->imageblock_min_w = sw;
         }
         if (e1 && LLVMIsAConstantInt(e1)) {
            uint32_t sh = (uint32_t)LLVMConstIntGetZExtValue(e1);
            if (sh > c->info->imageblock_min_h)
               c->info->imageblock_min_h = sh;
         }
      }
      nir_def *dst = getd(c, LLVMGetOperand(inst, 5));
      nir_def *lod = nir_u2u32(b, getd(c, LLVMGetOperand(inst, 6)));
      if (c->failed)
         return true;
      if (!tex || tex->kind != AV_TEXTURE) {
         fail(c, "%s on non-texture", name);
         return true;
      }
      if (tex->res == ~0u)
         return true;
      if (!slice || slice->kind != AV_PTR_SHARED) {
         fail(c, "%s with non-imageblock slice pointer", name);
         return true;
      }
      origin = nir_u2u32(b, origin);
      size = nir_u2u32(b, size);
      dst = nir_u2u32(b, dst);
      nir_def *member_off = (c->ib_base_const && slice->offset == &c->ib_base_const->def)
         ? nir_imm_int(b, 0)
         : (c->ib_base_const ? nir_isub(b, slice->offset, &c->ib_base_const->def) : slice->offset);
      const bool is_float = (kind == 'f');

      /* Emit a deferred imageblock-slice flush as a single image_store with
       * image_dim = GLSL_SAMPLER_DIM_SUBPASS. mfcs.c hoists it out of
       * single-thread `if (tid == 0)` guards and lowers it after workgroup
       * coarsening into a flat parallel loop across all physical threads
       * (0..phys_wg_size-1) with raw direct copy when formats match.
       *   src[0] (1x32): texture slot (keeps scan_template tex_write_mask intact)
       *   src[1] (4x32): uvec4(dx, dy, sx, sy)
       *   src[2] (1x32): member_off (byte offset inside imageblock pixel struct)
       *   src[3] (4x32): uvec4(ox, oy, 0, 0)
       *   src[4] (1x32): lod
       *   format:        encodes channel count (1..4)
       *   src_type:      encodes scalar kind + bit size (float16/32, uint16/32) */
      static const enum pipe_format fmt_tbl[2][2][4] = {
         /* is_float = 0 (uint) */
         {
            { PIPE_FORMAT_R16_UINT, PIPE_FORMAT_R16G16_UINT, PIPE_FORMAT_R16G16B16_UINT, PIPE_FORMAT_R16G16B16A16_UINT },
            { PIPE_FORMAT_R32_UINT, PIPE_FORMAT_R32G32_UINT, PIPE_FORMAT_R32G32B32_UINT, PIPE_FORMAT_R32G32B32A32_UINT },
         },
         /* is_float = 1 (float) */
         {
            { PIPE_FORMAT_R16_FLOAT, PIPE_FORMAT_R16G16_FLOAT, PIPE_FORMAT_R16G16B16_FLOAT, PIPE_FORMAT_R16G16B16A16_FLOAT },
            { PIPE_FORMAT_R32_FLOAT, PIPE_FORMAT_R32G32_FLOAT, PIPE_FORMAT_R32G32B32_FLOAT, PIPE_FORMAT_R32G32B32A32_FLOAT },
         },
      };
      nir_def *dst_sz = nir_vec4(b, nir_channel(b, dst, 0), nir_channel(b, dst, 1),
                                 nir_channel(b, size, 0), nir_channel(b, size, 1));
      nir_def *orig_pad = nir_vec4(b, nir_channel(b, origin, 0), nir_channel(b, origin, 1),
                                   nir_imm_int(b, 0), nir_imm_int(b, 0));
      nir_image_store(b, nir_imm_int(b, tex->res), dst_sz, member_off, orig_pad, lod,
                      .image_dim = GLSL_SAMPLER_DIM_SUBPASS,
                      .format = fmt_tbl[is_float ? 1 : 0][bits == 32 ? 1 : 0][count - 1],
                      .src_type = nir_type_uint32);

      if (tex->res + 1 > b->shader->info.num_images)
         b->shader->info.num_images = tex->res + 1;
      b->shader->info.writes_memory = true;
      return true;
   }
   return false;
}

/* Numeric conversion between kinds 'f'/'s'/'u' (source k, destination dk)
 * and a destination bit size; bool (1-bit) on either side as Metal does it. */
static nir_def *
convert(nir_builder *b, nir_def *x, char k, char dk, unsigned bits)
{
   if (bits == 1)
      return k == 'f' ? nir_fneu(b, x, nir_imm_floatN_t(b, 0, x->bit_size))
                      : nir_ine(b, x, nir_imm_intN_t(b, 0, x->bit_size));
   if (x->bit_size == 1)
      return dk == 'f' ? nir_b2fN(b, x, bits) : nir_b2iN(b, x, bits);
   if (k == 'f')
      return dk == 'f' ? nir_f2fN(b, x, bits) : dk == 's' ? nir_f2iN(b, x, bits) : nir_f2uN(b, x, bits);
   if (dk == 'f')
      return k == 's' ? nir_i2fN(b, x, bits) : nir_u2fN(b, x, bits);
   return k == 's' ? nir_i2iN(b, x, bits) : nir_u2uN(b, x, bits);
}

/* Widen narrow (16-bit / 8-bit) values to 32-bit for V3D subgroup shuffles/reductions
 * (V3D vir_SHUFFLE operates on 32-bit registers) and narrow back after. */
static nir_def *
subgroup_widen(nir_builder *b, nir_def *v, bool is_float, bool is_signed)
{
   if (v->bit_size == 32 || v->bit_size == 1)
      return v;
   if (is_float)
      return nir_f2f32(b, v);
   return is_signed ? nir_i2i32(b, v) : nir_u2u32(b, v);
}

static nir_def *
subgroup_narrow(nir_builder *b, nir_def *v, unsigned orig_bits, bool is_float, bool is_signed)
{
   if (orig_bits == 32 || orig_bits == 1 || v->bit_size == orig_bits)
      return v;
   if (is_float)
      return nir_f2fN(b, v, orig_bits);
   return is_signed ? nir_i2iN(b, v, orig_bits) : nir_u2uN(b, v, orig_bits);
}

/* Parse the scalar kind (float / signed / unsigned) from an AIR SIMD suffix
 * such as ".f32", ".v3f32", ".v4f16", ".s.i32", ".u.i32", ".s.v4i16". */
static void
simd_type_flags(const char *suffix, bool *is_float, bool *is_signed)
{
   *is_float = strchr(suffix, 'f') != NULL;
   *is_signed = !*is_float && (starts(suffix, ".s.") || strstr(suffix, ".s.") != NULL);
}

/* Emit a subgroup shuffle over a scalar or vector (32-bit lane registers on V3D). */
static nir_def *
emit_simd_shuffle(nir_builder *b, nir_def *val, nir_def *lane_idx, bool is_float)
{
   const unsigned orig_bits = val->bit_size;
   nir_def *w = subgroup_widen(b, val, is_float, false);
   nir_def *idx = nir_u2u32(b, lane_idx);
   nir_def *res;
   if (w->num_components == 1) {
      res = nir_shuffle(b, w, idx);
   } else {
      nir_def *comps[16];
      for (unsigned i = 0; i < w->num_components; i++)
         comps[i] = nir_shuffle(b, nir_channel(b, w, i), idx);
      res = nir_vec(b, comps, w->num_components);
   }
   return subgroup_narrow(b, res, orig_bits, is_float, false);
}

/* ---- 32-wide SIMD-groups (tile functions) ----------------------------------------------
 * A tile function runs in a render pipeline, which has no threadExecutionWidth: code written
 * for Apple's GPUs relies on their SIMD-groups of 32 threads (QuartzCore's tile_simd_blur_*
 * reads a 32-pixel row per SIMD-group and fills from 32 pixels on; tile_average_luma writes 8
 * partial sums per 256-thread threadgroup). V3D's QPUs are 16 wide, so for these kernels a
 * SIMD-group is emulated: lane l of SIMD-group g is local invocation 32g + l, and values cross
 * lanes through threadgroup memory behind a threadgroup barrier. That needs every thread of
 * the threadgroup to reach the operation (checked on the AIR's control flow, else the kernel
 * is refused with the reason); a value defined where all threads pass once is published there,
 * once, so the operations on it (a blur's taps in a loop) need no barrier of their own. Quad
 * operations stay on the hardware (a quad is 4 aligned lanes of a 16-lane QPU too). */
#define S32_MAX_THREADS 1024u   /* the largest threadgroup mfcs runs (MFCS_MAX_COARSEN_WG) */
#define S32_MAX_SCRATCH (48u * 1024u)

static unsigned
s32_bb_index(LLVMBasicBlockRef *bbs, unsigned n, LLVMBasicBlockRef bb)
{
   for (unsigned i = 0; i < n; i++)
      if (bbs[i] == bb)
         return i;
   return n;
}

/* blocks reachable from 'from' (not through 'avoid'); 'from' itself only via a cycle */
static void
s32_reach(LLVMBasicBlockRef *bbs, unsigned n, unsigned from, unsigned avoid, bool *seen)
{
   unsigned stack[256], sp = 0;
   memset(seen, 0, n * sizeof(bool));
   LLVMValueRef t = LLVMGetBasicBlockTerminator(bbs[from]);
   for (unsigned s = 0; t && s < LLVMGetNumSuccessors(t) && sp < 256; s++)
      stack[sp++] = s32_bb_index(bbs, n, LLVMGetSuccessor(t, s));
   while (sp) {
      const unsigned i = stack[--sp];
      if (i >= n || i == avoid || seen[i])
         continue;
      seen[i] = true;
      LLVMValueRef ti = LLVMGetBasicBlockTerminator(bbs[i]);
      for (unsigned s = 0; ti && s < LLVMGetNumSuccessors(ti) && sp < 256; s++)
         stack[sp++] = s32_bb_index(bbs, n, LLVMGetSuccessor(ti, s));
   }
}

static bool s32_uniform(struct ctx *c, LLVMValueRef v, LLVMValueRef *stack, unsigned depth);

static bool
s32_branch_uniform(struct ctx *c, LLVMBasicBlockRef bb, LLVMValueRef *stack, unsigned depth)
{
   LLVMValueRef t = LLVMGetBasicBlockTerminator(bb);
   if (!t)
      return false;
   if (LLVMGetNumSuccessors(t) <= 1)
      return true;
   const LLVMOpcode op = LLVMGetInstructionOpcode(t);
   if (op == LLVMCondBr)
      return s32_uniform(c, LLVMGetCondition(t), stack, depth + 1);
   if (op == LLVMSwitch)
      return s32_uniform(c, LLVMGetOperand(t, 0), stack, depth + 1);
   return false;
}

/* the same value in every thread of the threadgroup (conservative; a cycle is assumed
 * uniform until something on it is not) */
static bool
s32_uniform(struct ctx *c, LLVMValueRef v, LLVMValueRef *stack, unsigned depth)
{
   if (!v || depth >= 64)
      return false;
   if (LLVMIsAConstant(v))
      return true;
   if (LLVMIsAArgument(v)) {
      LLVMValueRef fn = LLVMGetParamParent(v);
      for (unsigned i = 0; i < LLVMCountParams(fn) && i < 64; i++)
         if (LLVMGetParam(fn, i) == v)
            return (c->s32_uniform_args >> i) & 1u;
      return false;
   }
   if (!LLVMIsAInstruction(v))
      return false;
   for (unsigned i = 0; i < depth; i++)
      if (stack[i] == v)
         return true;
   stack[depth] = v;
   const LLVMOpcode op = LLVMGetInstructionOpcode(v);
   const unsigned nops = (unsigned)LLVMGetNumOperands(v);
   switch (op) {
   case LLVMPHI: {
      for (unsigned i = 0; i < LLVMCountIncoming(v); i++)
         if (!s32_uniform(c, LLVMGetIncomingValue(v, i), stack, depth + 1))
            return false;
      /* which value arrives depends on every branch on the way here */
      LLVMValueRef fn = LLVMGetBasicBlockParent(LLVMGetInstructionParent(v));
      LLVMBasicBlockRef bbs[256];
      const unsigned n = LLVMCountBasicBlocks(fn);
      if (n > 256)
         return false;
      LLVMGetBasicBlocks(fn, bbs);
      const unsigned pi = s32_bb_index(bbs, n, LLVMGetInstructionParent(v));
      bool seen[256];
      for (unsigned x = 0; x < n; x++) {
         s32_reach(bbs, n, x, n, seen);
         if (pi < n && seen[pi] && !s32_branch_uniform(c, bbs[x], stack, depth + 1))
            return false;
      }
      return true;
   }
   case LLVMLoad: {
      LLVMValueRef ptr = LLVMGetOperand(v, 0);
      return LLVMGetPointerAddressSpace(LLVMTypeOf(ptr)) == 2 && s32_uniform(c, ptr, stack, depth + 1);
   }
   case LLVMCall: {
      LLVMValueRef callee = LLVMGetCalledValue(v);
      size_t len = 0;
      const char *nm = callee ? LLVMGetValueName2(callee, &len) : NULL;
      return nm && starts(nm, "air.get_simdgroup_size.");
   }
   case LLVMAdd: case LLVMFAdd: case LLVMSub: case LLVMFSub: case LLVMMul: case LLVMFMul:
   case LLVMUDiv: case LLVMSDiv: case LLVMFDiv: case LLVMURem: case LLVMSRem: case LLVMFRem:
   case LLVMShl: case LLVMLShr: case LLVMAShr: case LLVMAnd: case LLVMOr: case LLVMXor:
   case LLVMFNeg: case LLVMTrunc: case LLVMZExt: case LLVMSExt: case LLVMFPToUI: case LLVMFPToSI:
   case LLVMUIToFP: case LLVMSIToFP: case LLVMFPTrunc: case LLVMFPExt: case LLVMBitCast:
   case LLVMICmp: case LLVMFCmp: case LLVMSelect: case LLVMGetElementPtr: case LLVMExtractElement:
   case LLVMInsertElement: case LLVMShuffleVector: case LLVMExtractValue: case LLVMInsertValue:
   case LLVMFreeze:
      for (unsigned i = 0; i < nops; i++)
         if (!s32_uniform(c, LLVMGetOperand(v, i), stack, depth + 1))
            return false;
      return true;
   default:
      return false;
   }
}

/* Every thread of the threadgroup runs block 'bb' (as often as the others): it is on every
 * path from the entry to a return, and any cycle through it is left on uniform conditions. */
static bool
s32_block_uniform(struct ctx *c, LLVMBasicBlockRef bb, bool *in_cycle)
{
   LLVMValueRef fn = LLVMGetBasicBlockParent(bb);
   LLVMBasicBlockRef bbs[256];
   const unsigned n = LLVMCountBasicBlocks(fn);
   *in_cycle = false;
   if (n > 256)
      return false;
   LLVMGetBasicBlocks(fn, bbs);
   const unsigned bi = s32_bb_index(bbs, n, bb);
   if (bi == 0)
      return true;
   bool seen[256], back[256];
   /* from the entry without passing 'bb': no return may be reachable */
   s32_reach(bbs, n, 0, bi, seen);
   seen[0] = true;
   for (unsigned x = 0; x < n; x++) {
      LLVMValueRef t = LLVMGetBasicBlockTerminator(bbs[x]);
      if (seen[x] && x != bi && (!t || LLVMGetNumSuccessors(t) == 0))
         return false;
   }
   s32_reach(bbs, n, bi, n, seen);
   if (!seen[bi])
      return true;
   *in_cycle = true;
   LLVMValueRef stack[64];
   for (unsigned x = 0; x < n; x++) {
      if (!seen[x])
         continue;
      s32_reach(bbs, n, x, n, back);
      if (back[bi] && !s32_branch_uniform(c, bbs[x], stack, 0))
         return false;
   }
   return true;
}

static nir_def *
s32_local_index(nir_builder *b)
{
   return nir_load_local_invocation_index(b);
}

/* 32-bit lanes of a value for threadgroup memory (booleans as 0/1) */
static nir_def *
s32_widen(nir_builder *b, nir_def *v, bool is_float, bool is_signed)
{
   if (v->bit_size == 1)
      return nir_b2i32(b, v);
   return subgroup_widen(b, v, is_float, is_signed);
}

static nir_def *
s32_narrow(nir_builder *b, nir_def *v, unsigned bits, bool is_float, bool is_signed)
{
   if (bits == 1)
      return nir_ine_imm(b, v, 0);
   return subgroup_narrow(b, v, bits, is_float, is_signed);
}

static void
s32_barrier(nir_builder *b)
{
   nir_barrier(b, .execution_scope = SCOPE_WORKGROUP, .memory_scope = SCOPE_WORKGROUP,
               .memory_semantics = NIR_MEMORY_ACQ_REL, .memory_modes = nir_var_mem_shared);
}

/* Each thread's value of 'lv' (its translation 'v') in threadgroup memory, slot = local
 * invocation index; *trail: the caller must end with a barrier (the slot is written again
 * when the operation runs again). 0 if the operation cannot be emulated (c->failed). */
static bool
s32_publish(struct ctx *c, LLVMValueRef inst, LLVMValueRef lv, nir_def *v, bool is_float, bool is_signed,
            uint32_t *off, bool *trail)
{
   nir_builder *b = &c->b;
   *trail = false;
   for (unsigned i = 0; i < c->s32_npub; i++) {
      if (c->s32_pub[i].def == v && c->s32_pub[i].is_float == is_float) {
         *off = c->s32_pub[i].off;
         return true;
      }
   }
   const unsigned ncomp = v->num_components;
   const uint32_t o = (b->shader->info.shared_size + 15u) & ~15u;
   if (c->s32_scratch + S32_MAX_THREADS * 4u * ncomp > S32_MAX_SCRATCH) {
      fail(c, "too many 32-wide SIMD-group operations (threadgroup memory for their lanes)");
      return false;
   }
   c->s32_scratch += S32_MAX_THREADS * 4u * ncomp;
   b->shader->info.shared_size = o + S32_MAX_THREADS * 4u * ncomp;
   *off = o;
   /* where every thread passes once and the value is defined: published there, for all uses */
   bool hoist = false, cyc = false;
   nir_instr *at = nir_def_instr(v);
   if (LLVMIsAInstruction(lv)) {
      LLVMBasicBlockRef db = LLVMGetInstructionParent(lv);
      struct hash_entry *he = _mesa_hash_table_search(c->blocks, db);
      const struct ablock *ab = he ? he->data : NULL;
      hoist = ab && at->block == ab->block && s32_block_uniform(c, db, &cyc) && !cyc;
   } else {
      hoist = at->block == nir_start_block(b->impl);
   }
   const nir_cursor saved = b->cursor;
   if (hoist) {
      b->cursor = at->type == nir_instr_type_phi ? nir_after_phis(at->block) : nir_after_instr(at);
   } else {
      if (!s32_block_uniform(c, LLVMGetInstructionParent(inst), &cyc)) {
         size_t len = 0;
         LLVMValueRef callee = LLVMGetCalledValue(inst);
         fail(c, "%s in control flow that not every thread of the threadgroup takes: 32-wide SIMD-groups "
              "(a tile function's) are emulated with threadgroup barriers", callee ? LLVMGetValueName2(callee, &len) : "?");
         return false;
      }
      *trail = true;
   }
   nir_def *w = s32_widen(b, v, is_float, is_signed);
   nir_store_shared(b, w, nir_iadd_imm(b, nir_imul_imm(b, s32_local_index(b), 4u * ncomp), o),
                    .write_mask = (1u << ncomp) - 1u, .align_mul = 4, .align_offset = 0);
   s32_barrier(b);
   if (hoist) {
      b->cursor = saved;
      if (c->s32_npub < ARRAY_SIZE(c->s32_pub))
         c->s32_pub[c->s32_npub++] = (struct s32_pub){ v, o, is_float };
   }
   return true;
}

/* lane 'idx' (0..31) of this thread's SIMD-group: its published value */
static nir_def *
s32_lane_value(nir_builder *b, uint32_t off, unsigned ncomp, nir_def *idx)
{
   nir_def *base = nir_iand_imm(b, s32_local_index(b), ~31u);
   nir_def *slot = nir_iadd(b, base, nir_iand_imm(b, idx, 31u));
   return nir_load_shared(b, ncomp, 32, nir_iadd_imm(b, nir_imul_imm(b, slot, 4u * ncomp), off),
                          .align_mul = 4, .align_offset = 0);
}

static bool
emit_simd32_call(struct ctx *c, LLVMValueRef inst, const char *name, unsigned nargs)
{
   nir_builder *b = &c->b;
   if (starts(name, "air.get_simdgroup_size.")) {
      set_def(c, inst, nir_imm_intN_t(b, 32, result_bits(LLVMTypeOf(inst))));
      return true;
   }
   if (starts(name, "air.simdgroup.barrier")) {
      /* the 32 threads of a SIMD-group are two QPU threads here */
      bool cyc;
      if (!s32_block_uniform(c, LLVMGetInstructionParent(inst), &cyc)) {
         fail(c, "simdgroup_barrier in control flow that not every thread of the threadgroup takes "
              "(32-wide SIMD-groups of a tile function)");
         return true;
      }
      nir_barrier(b, .execution_scope = SCOPE_WORKGROUP, .memory_scope = SCOPE_WORKGROUP,
                  .memory_semantics = NIR_MEMORY_ACQ_REL, .memory_modes = nir_var_mem_shared | nir_var_mem_ssbo);
      return true;
   }
   if (!starts(name, "air.simd_"))
      return false;   /* quad_* and everything else: as for any kernel */
   const char *base = name + 9;
   nir_def *lane = nir_iand_imm(b, s32_local_index(b), 31u);
   if (!strcmp(name, "air.simd_is_first")) {
      set_def(c, inst, nir_ieq_imm(b, lane, 0));
      return true;
   }
   const char *dot = strchr(base, '.');
   bool is_float = false, is_signed = false;
   if (dot)
      simd_type_flags(dot, &is_float, &is_signed);
   LLVMValueRef lv = nargs ? LLVMGetOperand(inst, 0) : NULL;
   nir_def *v = lv ? getd(c, lv) : NULL;
   if (c->failed || !v)
      return true;
   const unsigned bits = v->bit_size, ncomp = v->num_components;
   uint32_t off = 0;
   bool trail = false;
   nir_def *res = NULL;
   const bool vote_any = !strcmp(name, "air.simd_any"), vote_all = !strcmp(name, "air.simd_all");
   const bool ballot = starts(name, "air.simd_ballot.");
   if (vote_any || vote_all || ballot) {
      if (!s32_publish(c, inst, lv, v, false, false, &off, &trail))
         return true;
      nir_def *acc = nir_imm_int(b, vote_all ? 1 : 0);
      for (unsigned j = 0; j < 32; j++) {
         nir_def *x = nir_ine_imm(b, s32_lane_value(b, off, 1, nir_imm_int(b, j)), 0);
         if (ballot)
            acc = nir_ior(b, acc, nir_bcsel(b, x, nir_imm_int(b, (int)(1u << j)), nir_imm_int(b, 0)));
         else
            acc = vote_all ? nir_iand(b, acc, nir_b2i32(b, x)) : nir_ior(b, acc, nir_b2i32(b, x));
      }
      res = ballot ? nir_u2uN(b, acc, result_bits(LLVMTypeOf(inst))) : nir_ine_imm(b, acc, 0);
   } else {
      const bool incl = starts(base, "prefix_inclusive_"), excl = starts(base, "prefix_exclusive_");
      const char *red = incl || excl ? base + 17 : base;
      nir_op rop = nir_num_opcodes;
      if (starts(red, "sum."))
         rop = is_float ? nir_op_fadd : nir_op_iadd;
      else if (starts(red, "product."))
         rop = is_float ? nir_op_fmul : nir_op_imul;
      else if (starts(red, "min."))
         rop = is_float ? nir_op_fmin : is_signed ? nir_op_imin : nir_op_umin;
      else if (starts(red, "max."))
         rop = is_float ? nir_op_fmax : is_signed ? nir_op_imax : nir_op_umax;
      else if (starts(red, "and."))
         rop = nir_op_iand;
      else if (starts(red, "or."))
         rop = nir_op_ior;
      else if (starts(red, "xor."))
         rop = nir_op_ixor;
      if (rop != nir_num_opcodes) {
         /* in lane order 0..31 */
         if (!s32_publish(c, inst, lv, v, is_float, is_signed, &off, &trail))
            return true;
         nir_def *acc = NULL;
         for (unsigned j = 0; j < 32; j++) {
            nir_def *x = s32_lane_value(b, off, ncomp, nir_imm_int(b, j));
            if (incl || excl) {
               nir_def *take = incl ? nir_uge_imm(b, lane, j) : nir_ult(b, nir_imm_int(b, j), lane);
               nir_def *id = nir_imm_zero(b, ncomp, 32);
               if (rop == nir_op_fmul)
                  id = nir_imm_floatN_t(b, 1.0, 32);
               else if (rop == nir_op_imul)
                  id = nir_imm_int(b, 1);
               else if (rop == nir_op_fmin)
                  id = nir_imm_float(b, INFINITY);
               else if (rop == nir_op_fmax)
                  id = nir_imm_float(b, -INFINITY);
               else if (rop == nir_op_imin)
                  id = nir_imm_int(b, INT32_MAX);
               else if (rop == nir_op_imax)
                  id = nir_imm_int(b, INT32_MIN);
               else if (rop == nir_op_umin || rop == nir_op_iand)
                  id = nir_imm_int(b, -1);
               if (id->num_components != ncomp)
                  id = nir_replicate(b, id, ncomp);
               x = nir_bcsel(b, take, x, id);
            }
            acc = acc ? nir_build_alu2(b, rop, acc, x) : x;
         }
         if (excl && !acc)
            acc = nir_imm_zero(b, ncomp, 32);
         res = s32_narrow(b, acc, bits, is_float, is_signed);
      } else if (starts(base, "broadcast_first.") && nargs == 1) {
         if (!s32_publish(c, inst, lv, v, is_float, is_signed, &off, &trail))
            return true;
         res = s32_narrow(b, s32_lane_value(b, off, ncomp, nir_imm_int(b, 0)), bits, is_float, is_signed);
      } else if ((starts(base, "broadcast.") || starts(base, "shuffle.") || starts(base, "shuffle_down.") ||
                  starts(base, "shuffle_up.") || starts(base, "shuffle_xor.")) && nargs == 2) {
         nir_def *arg = nir_u2u32(b, getd(c, LLVMGetOperand(inst, 1)));
         if (c->failed || !s32_publish(c, inst, lv, v, is_float, is_signed, &off, &trail))
            return true;
         nir_def *t, *keep = NULL;
         if (starts(base, "shuffle_xor."))
            t = nir_ixor(b, lane, arg);
         else if (starts(base, "shuffle_down.")) {
            t = nir_iadd(b, lane, arg);
            keep = nir_uge_imm(b, t, 32);   /* the upper lanes keep their value */
         } else if (starts(base, "shuffle_up.")) {
            keep = nir_ult(b, lane, arg);
            t = nir_isub(b, lane, arg);
         } else
            t = arg;
         res = s32_narrow(b, s32_lane_value(b, off, ncomp, t), bits, is_float, is_signed);
         if (keep)
            res = nir_bcsel(b, keep, v, res);
      } else if ((starts(base, "shuffle_and_fill_down.") || starts(base, "shuffle_and_fill_up.")) && nargs == 4) {
         /* (data, filling_data, delta, modulo): within each modulo-lane segment */
         LLVMValueRef lf = LLVMGetOperand(inst, 1);
         nir_def *fill = getd(c, lf);
         nir_def *delta = nir_u2u32(b, getd(c, LLVMGetOperand(inst, 2)));
         nir_def *mod = nir_u2u32(b, getd(c, LLVMGetOperand(inst, 3)));
         uint32_t foff = 0;
         bool ftrail = false;
         if (c->failed || !s32_publish(c, inst, lv, v, is_float, is_signed, &off, &trail) ||
             !s32_publish(c, inst, lf, fill, is_float, is_signed, &foff, &ftrail))
            return true;
         trail = trail || ftrail;
         mod = nir_umin(b, nir_umax(b, mod, nir_imm_int(b, 1)), nir_imm_int(b, 32));
         nir_def *mask = nir_iadd_imm(b, mod, -1);
         nir_def *local = nir_iand(b, lane, mask);
         nir_def *seg = nir_isub(b, lane, local);
         nir_def *use_fill, *src, *fsrc;
         if (starts(base, "shuffle_and_fill_down.")) {
            nir_def *sh = nir_iadd(b, local, delta);
            use_fill = nir_uge(b, sh, mod);
            src = nir_iadd(b, seg, nir_iand(b, sh, mask));
            fsrc = nir_iadd(b, seg, nir_iand(b, nir_isub(b, sh, mod), mask));
         } else {
            use_fill = nir_ult(b, local, delta);
            src = nir_iadd(b, seg, nir_iand(b, nir_isub(b, local, delta), mask));
            fsrc = nir_iadd(b, seg, nir_iand(b, nir_iadd(b, nir_isub(b, local, delta), mod), mask));
         }
         nir_def *d = s32_lane_value(b, off, ncomp, src), *f = s32_lane_value(b, foff, ncomp, fsrc);
         res = s32_narrow(b, nir_bcsel(b, use_fill, f, d), bits, is_float, is_signed);
      } else {
         fail(c, "%s with 32-wide SIMD-groups (a tile function's) is not supported", name);
         return true;
      }
   }
   if (trail)
      s32_barrier(b);   /* nobody writes the slots again before all have read them */
   set_def(c, inst, res);
   return true;
}

static bool
emit_simd_call(struct ctx *c, LLVMValueRef inst, const char *name, unsigned nargs)
{
   nir_builder *b = &c->b;
   if (c->simd32 && emit_simd32_call(c, inst, name, nargs))
      return true;
   if (starts(name, "air.simdgroup.barrier")) {
      /* All 16 lanes of a V3D subgroup execute in lockstep: flush TMU memory
       * ordering without emitting a workgroup-wide TSY execution barrier
       * (which would deadlock if subgroups diverge). */
      nir_barrier(b, .execution_scope = SCOPE_NONE, .memory_scope = SCOPE_SUBGROUP,
                  .memory_semantics = NIR_MEMORY_ACQ_REL,
                  .memory_modes = nir_var_mem_shared | nir_var_mem_ssbo);
      return true;
   }
   if (starts(name, "air.get_simdgroup_size.")) {
      c->has_subgroups = true;
      set_def(c, inst, nir_u2uN(b, nir_load_subgroup_size(b), result_bits(LLVMTypeOf(inst))));
      return true;
   }
   if (!starts(name, "air.simd_") && !starts(name, "air.quad_"))
      return false;

   c->has_subgroups = true;
   if (!strcmp(name, "air.simd_is_first")) {
      set_def(c, inst, nir_elect(b, 1));
      return true;
   }
   if (!strcmp(name, "air.simd_any")) {
      nir_def *x = getd(c, LLVMGetOperand(inst, 0));
      if (!c->failed)
         set_def(c, inst, nir_vote_any(b, 1, x));
      return true;
   }
   if (!strcmp(name, "air.simd_all")) {
      nir_def *x = getd(c, LLVMGetOperand(inst, 0));
      if (!c->failed)
         set_def(c, inst, nir_vote_all(b, 1, x));
      return true;
   }
   if (starts(name, "air.simd_ballot.")) {
      nir_def *x = getd(c, LLVMGetOperand(inst, 0));
      if (!c->failed) {
         /* V3D subgroup width is 16; fits in 32-bit ballot (type_shape narrows i64 -> i32). */
         nir_def *bal = nir_ballot(b, 1, 32, x);
         set_def(c, inst, nir_u2uN(b, bal, result_bits(LLVMTypeOf(inst))));
      }
      return true;
   }

   /* Reductions and prefix scans: sum, product, min, max, and, or, xor */
   const char *opname = name + 4; /* after "air." */
   bool is_quad = starts(opname, "quad_");
   const char *base = is_quad ? opname + 5 : opname + 5; /* skip "simd_" or "quad_" */

   /* Determine reduction / scan kind */
   nir_intrinsic_op scan_kind = nir_intrinsic_reduce;
   const char *red_tail = NULL;
   if (!is_quad && starts(base, "prefix_exclusive_")) {
      scan_kind = nir_intrinsic_exclusive_scan;
      red_tail = base + 17;
   } else if (!is_quad && starts(base, "prefix_inclusive_")) {
      scan_kind = nir_intrinsic_inclusive_scan;
      red_tail = base + 17;
   } else if (starts(base, "sum.") || starts(base, "product.") || starts(base, "min.") ||
              starts(base, "max.") || starts(base, "and.") || starts(base, "or.") ||
              starts(base, "xor.")) {
      scan_kind = nir_intrinsic_reduce;
      red_tail = base;
   }
   if (red_tail) {
      const char *dot = strchr(red_tail, '.');
      if (!dot || nargs < 1)
         return false;
      nir_def *val = getd(c, LLVMGetOperand(inst, 0));
      if (c->failed)
         return true;
      bool is_float = false, is_signed = false;
      simd_type_flags(dot, &is_float, &is_signed);
      nir_op rop = nir_num_opcodes;
      if (starts(red_tail, "sum."))
         rop = is_float ? nir_op_fadd : nir_op_iadd;
      else if (starts(red_tail, "product."))
         rop = is_float ? nir_op_fmul : nir_op_imul;
      else if (starts(red_tail, "min."))
         rop = is_float ? nir_op_fmin : is_signed ? nir_op_imin : nir_op_umin;
      else if (starts(red_tail, "max."))
         rop = is_float ? nir_op_fmax : is_signed ? nir_op_imax : nir_op_umax;
      else if (starts(red_tail, "and."))
         rop = nir_op_iand;
      else if (starts(red_tail, "or."))
         rop = nir_op_ior;
      else if (starts(red_tail, "xor."))
         rop = nir_op_ixor;
      if (rop == nir_num_opcodes)
         return false;

      const unsigned orig_bits = val->bit_size;
      nir_def *w = subgroup_widen(b, val, is_float, is_signed);
      unsigned cluster = is_quad ? 4 : 0;
      nir_def *res;
      if (scan_kind == nir_intrinsic_reduce)
         res = nir_reduce(b, w, .reduction_op = rop, .cluster_size = cluster);
      else if (scan_kind == nir_intrinsic_exclusive_scan)
         res = nir_exclusive_scan(b, w, .reduction_op = rop);
      else
         res = nir_inclusive_scan(b, w, .reduction_op = rop);
      set_def(c, inst, subgroup_narrow(b, res, orig_bits, is_float, is_signed));
      return true;
   }

   /* Broadcasts and shuffles */
   if (starts(base, "broadcast_first.") && nargs == 1) {
      nir_def *val = getd(c, LLVMGetOperand(inst, 0));
      if (c->failed)
         return true;
      bool is_float = false, is_signed = false;
      simd_type_flags(strchr(base, '.'), &is_float, &is_signed);
      const unsigned orig_bits = val->bit_size;
      nir_def *w = subgroup_widen(b, val, is_float, is_signed);
      nir_def *res;
      if (w->num_components == 1) {
         res = nir_read_first_invocation(b, w);
      } else {
         nir_def *comps[16];
         for (unsigned i = 0; i < w->num_components; i++)
            comps[i] = nir_read_first_invocation(b, nir_channel(b, w, i));
         res = nir_vec(b, comps, w->num_components);
      }
      set_def(c, inst, subgroup_narrow(b, res, orig_bits, is_float, is_signed));
      return true;
   }
   if ((starts(base, "broadcast.") || starts(base, "shuffle.") ||
        starts(base, "shuffle_down.") || starts(base, "shuffle_up.") ||
        starts(base, "shuffle_xor.")) && nargs == 2) {
      nir_def *val = getd(c, LLVMGetOperand(inst, 0));
      nir_def *arg = getd(c, LLVMGetOperand(inst, 1));
      if (c->failed)
         return true;
      bool is_float = false, is_signed = false;
      simd_type_flags(strchr(base, '.'), &is_float, &is_signed);
      nir_def *arg32 = nir_u2u32(b, arg);
      if (!is_quad) {
         // Let V3D perform relative indexing and scalarize vector shuffles.
         nir_def *w = subgroup_widen(b, val, is_float, false);
         nir_def *result;
         if (starts(base, "shuffle_xor."))
            result = nir_shuffle_xor(b, w, arg32);
         else if (starts(base, "shuffle_down."))
            result = nir_shuffle_down(b, w, arg32);
         else if (starts(base, "shuffle_up."))
            result = nir_shuffle_up(b, w, arg32);
         else
            result = nir_shuffle(b, w, arg32);
         set_def(c, inst, subgroup_narrow(b, result, val->bit_size, is_float, false));
         return true;
      }
      // A quad wraps within its four lanes, including on a larger SIMD group.
      nir_def *lane = nir_load_subgroup_invocation(b);
      nir_def *qbase = nir_iand_imm(b, lane, ~3u);
      nir_def *qidx = arg32;
      if (starts(base, "shuffle_xor."))
         qidx = nir_ixor(b, lane, arg32);
      else if (starts(base, "shuffle_down."))
         qidx = nir_iadd(b, lane, arg32);
      else if (starts(base, "shuffle_up."))
         qidx = nir_isub(b, lane, arg32);
      nir_def *target = nir_ior(b, qbase, nir_iand_imm(b, qidx, 3u));
      set_def(c, inst, emit_simd_shuffle(b, val, target, is_float));
      return true;
   }
   if (!is_quad && (starts(base, "shuffle_and_fill_down.") || starts(base, "shuffle_and_fill_up.")) &&
       nargs == 4) {
      /* simd_shuffle_and_fill_{down,up}(data, filling_data, delta, modulo) */
      nir_def *data = getd(c, LLVMGetOperand(inst, 0));
      nir_def *fill = getd(c, LLVMGetOperand(inst, 1));
      nir_def *delta = nir_u2u32(b, getd(c, LLVMGetOperand(inst, 2)));
      nir_def *mod = nir_u2u32(b, getd(c, LLVMGetOperand(inst, 3)));
      if (c->failed)
         return true;
      bool is_float = false, is_signed = false;
      simd_type_flags(strchr(base, '.'), &is_float, &is_signed);
      nir_def *lane = nir_load_subgroup_invocation(b);
      /* modulo is always a power of 2 in Metal (2, 4, 8, 16, 32); clamp to subgroup size 16 */
      mod = nir_umin(b, mod, nir_imm_int(b, 16));
      nir_def *mask = nir_iadd_imm(b, mod, -1);
      nir_def *local = nir_iand(b, lane, mask);
      nir_def *chunk_base = nir_isub(b, lane, local);
      nir_def *use_fill, *src_lane, *fill_lane;
      if (starts(base, "shuffle_and_fill_down.")) {
         nir_def *shifted = nir_iadd(b, local, delta);
         use_fill = nir_uge(b, shifted, mod);
         src_lane = nir_iadd(b, chunk_base, nir_iand(b, shifted, mask));
         fill_lane = nir_iadd(b, chunk_base, nir_iand(b, nir_isub(b, shifted, mod), mask));
      } else {
         use_fill = nir_ult(b, local, delta);
         src_lane = nir_iadd(b, chunk_base, nir_iand(b, nir_isub(b, local, delta), mask));
         fill_lane = nir_iadd(b, chunk_base, nir_iand(b, nir_iadd(b, nir_isub(b, local, delta), mod), mask));
      }
      nir_def *from_data = emit_simd_shuffle(b, data, src_lane, is_float);
      nir_def *from_fill = emit_simd_shuffle(b, fill, fill_lane, is_float);
      set_def(c, inst, nir_bcsel(b, use_fill, from_fill, from_data));
      return true;
   }
   return false;
}

/* Derivatives work on 32-bit values only: V3D keeps a half in the low 16 bits of a
 * register, and nir_lower_bit_size does not widen the ddx/ddy intrinsics, so FDX/FDY
 * would difference the raw half bit patterns. */
static nir_def *
deriv(nir_builder *b, nir_def *v, bool y)
{
   if (v->bit_size != 16)
      return y ? nir_ddy(b, v) : nir_ddx(b, v);
   nir_def *w = nir_f2f32(b, v);
   return nir_f2f16(b, y ? nir_ddy(b, w) : nir_ddx(b, w));
}

/* Lower air.atomic.{global,local}.* intrinsics to V3D 7.1 TMU atomics
 * (ssbo_atomic / shared_atomic). Float atomic add is lowered via a CAS loop
 * over cmpxchg because V3D TMU atomics are integer-only. */
static bool
emit_atomic_call(struct ctx *c, LLVMValueRef inst, const char *name, unsigned nargs)
{
   if (!starts(name, "air.atomic."))
      return false;
   const char *p = name + 11;
   bool is_local = false;
   if (starts(p, "global.")) {
      is_local = false;
      p += 7;
   } else if (starts(p, "local.")) {
      is_local = true;
      p += 6;
   } else {
      return false;
   }

   nir_builder *b = &c->b;
   struct aval *ptr = nargs >= 1 ? get(c, LLVMGetOperand(inst, 0)) : NULL;
   if (c->failed)
      return true;
   if (!ptr || (is_local ? ptr->kind != AV_PTR_SHARED
                         : (ptr->kind != AV_PTR_SSBO && ptr->kind != AV_PTR_UBO && ptr->kind != AV_NULL_PTR))) {
      fail(c, "atomic %s on unsupported pointer", name);
      return true;
   }
   if (ptr->nn) {
      fail(c, "atomic %s through a pointer that may be null", name);
      return true;
   }
   if (ptr->cand) {
      fail(c, "atomic %s through a pointer into one of several buffers", name);
      return true;
   }
   if (ptr->kind == AV_NULL_PTR) {
      if (LLVMGetTypeKind(LLVMTypeOf(inst)) != LLVMVoidTypeKind) {
         unsigned n = 1, bits = 32;
         bool f = false;
         type_shape(LLVMTypeOf(inst), &n, &bits, &f);
         set_def(c, inst, nir_imm_zero(b, n, bits));
      }
      return true;
   }

   /* air.atomic.{global,local}.load.{i32,f32}(ptr, order, scope, ...) */
   if (starts(p, "load.")) {
      unsigned n = 1, bits = 32;
      bool f = false;
      if (!type_shape(LLVMTypeOf(inst), &n, &bits, &f) || n != 1 || bits != 32) {
         fail(c, "atomic load of unsupported type: %s", name);
         return true;
      }
      nir_def *d = is_local
         ? nir_load_shared(b, 1, 32, ptr->offset, .align_mul = 4, .align_offset = 0)
         : nir_load_ssbo(b, 1, 32, nir_imm_int(b, ptr->res), ptr->offset, .align_mul = 4, .align_offset = 0);
      set_def(c, inst, d);
      return true;
   }

   /* air.atomic.{global,local}.store.{i32,f32}(ptr, val, order, scope, ...) */
   if (starts(p, "store.")) {
      nir_def *val = nargs >= 2 ? getd(c, LLVMGetOperand(inst, 1)) : NULL;
      if (c->failed || !val || val->bit_size != 32) {
         if (!c->failed)
            fail(c, "atomic store of unsupported value: %s", name);
         return true;
      }
      if (is_local) {
         nir_store_shared(b, val, ptr->offset, .write_mask = 1, .align_mul = 4, .align_offset = 0);
      } else {
         nir_store_ssbo(b, val, nir_imm_int(b, ptr->res), ptr->offset, .write_mask = 1,
                        .align_mul = 4, .align_offset = 0);
         b->shader->info.writes_memory = true;
      }
      return true;
   }

   /* air.atomic.{global,local}.cmpxchg.{weak,strong}.i32(ptr, expected_ptr, desired, ...) */
   if (starts(p, "cmpxchg.")) {
      if (nargs < 3) {
         fail(c, "atomic %s missing operands", name);
         return true;
      }
      struct aval *exp_ptr = get(c, LLVMGetOperand(inst, 1));
      nir_def *desired = getd(c, LLVMGetOperand(inst, 2));
      if (c->failed)
         return true;
      if (!is_mem_ptr(exp_ptr) || exp_ptr->nn || exp_ptr->cand || desired->bit_size != 32) {
         fail(c, "atomic %s with unsupported operand", name);
         return true;
      }
      nir_def *exp_val = exp_ptr->kind == AV_PTR_PRIV
         ? priv_load(c, exp_ptr, 1, 32)
         : exp_ptr->kind == AV_PTR_SHARED
            ? nir_load_shared(b, 1, 32, exp_ptr->offset, .align_mul = 4, .align_offset = 0)
            : nir_load_ssbo(b, 1, 32, nir_imm_int(b, exp_ptr->res), exp_ptr->offset, .align_mul = 4, .align_offset = 0);
      nir_def *old = is_local
         ? nir_shared_atomic_swap(b, 32, ptr->offset, exp_val, desired, .atomic_op = nir_atomic_op_cmpxchg)
         : nir_ssbo_atomic_swap(b, 32, nir_imm_int(b, ptr->res), ptr->offset, exp_val, desired,
                                .atomic_op = nir_atomic_op_cmpxchg);
      if (!is_local)
         b->shader->info.writes_memory = true;
      nir_def *ok = nir_ieq(b, old, exp_val);
      /* On failure Metal writes the observed value back to *expected_ptr */
      store_ptr(c, exp_ptr, nir_bcsel(b, ok, exp_val, old), 4);
      set_def(c, inst, ok);
      return true;
   }

   /* Read-modify-write atomics: add, sub, min, max, and, or, xor, xchg */
   nir_def *val = nargs >= 2 ? getd(c, LLVMGetOperand(inst, 1)) : NULL;
   if (c->failed)
      return true;
   if (!val || val->bit_size != 32 || val->num_components != 1) {
      fail(c, "atomic %s only 32-bit scalar supported", name);
      return true;
   }

   /* Float atomic add -> CAS loop (V3D TMU has integer atomics only) */
   if (starts(p, "add.f32") || starts(p, "sub.f32")) {
      nir_def *delta = starts(p, "sub.") ? nir_fneg(b, val) : val;
      nir_variable *v_old = nir_local_variable_create(b->impl, glsl_uint_type(), "fatom_old");
      nir_def *init = is_local
         ? nir_load_shared(b, 1, 32, ptr->offset, .align_mul = 4, .align_offset = 0)
         : nir_load_ssbo(b, 1, 32, nir_imm_int(b, ptr->res), ptr->offset, .align_mul = 4, .align_offset = 0);
      nir_store_var(b, v_old, init, 1);
      if (b->impl->structured) {
         nir_push_loop(b);
         {
            nir_def *cur = nir_load_var(b, v_old);
            nir_def *next = nir_fadd(b, cur, delta);
            nir_def *obs = is_local
               ? nir_shared_atomic_swap(b, 32, ptr->offset, cur, next, .atomic_op = nir_atomic_op_cmpxchg)
               : nir_ssbo_atomic_swap(b, 32, nir_imm_int(b, ptr->res), ptr->offset, cur, next,
                                      .atomic_op = nir_atomic_op_cmpxchg);
            nir_store_var(b, v_old, obs, 1);
            nir_push_if(b, nir_ieq(b, obs, cur));
            nir_jump(b, nir_jump_break);
            nir_pop_if(b, NULL);
         }
         nir_pop_loop(b, NULL);
         NIR_PASS(_, b->shader, nir_lower_vars_to_ssa);
      } else {
         /* Unstructured CFG mode (before nir_lower_goto_ifs) */
         nir_block *hdr = nir_block_create(b->impl);
         nir_block *exit_blk = nir_block_create(b->impl);
         exec_list_push_tail(&b->impl->body, &hdr->cf_node.node);
         hdr->cf_node.parent = &b->impl->cf_node;
         exec_list_push_tail(&b->impl->body, &exit_blk->cf_node.node);
         exit_blk->cf_node.parent = &b->impl->cf_node;
         nir_goto(b, hdr);
         b->cursor = nir_after_block(hdr);
         nir_def *cur = nir_load_var(b, v_old);
         nir_def *next = nir_fadd(b, cur, delta);
         nir_def *obs = is_local
            ? nir_shared_atomic_swap(b, 32, ptr->offset, cur, next, .atomic_op = nir_atomic_op_cmpxchg)
            : nir_ssbo_atomic_swap(b, 32, nir_imm_int(b, ptr->res), ptr->offset, cur, next,
                                   .atomic_op = nir_atomic_op_cmpxchg);
         nir_store_var(b, v_old, obs, 1);
         nir_goto_if(b, exit_blk, nir_ieq(b, obs, cur), hdr);
         b->cursor = nir_after_block(exit_blk);
      }
      if (!is_local)
         b->shader->info.writes_memory = true;
      set_def(c, inst, nir_load_var(b, v_old));
      return true;
   }

   nir_atomic_op aop = nir_atomic_op_iadd;
   if (starts(p, "add.")) {
      aop = nir_atomic_op_iadd;
   } else if (starts(p, "sub.")) {
      aop = nir_atomic_op_iadd;
      val = nir_ineg(b, val);
   } else if (starts(p, "min.s.")) {
      aop = nir_atomic_op_imin;
   } else if (starts(p, "min.u.")) {
      aop = nir_atomic_op_umin;
   } else if (starts(p, "max.s.")) {
      aop = nir_atomic_op_imax;
   } else if (starts(p, "max.u.")) {
      aop = nir_atomic_op_umax;
   } else if (starts(p, "and.")) {
      aop = nir_atomic_op_iand;
   } else if (starts(p, "or.")) {
      aop = nir_atomic_op_ior;
   } else if (starts(p, "xor.")) {
      aop = nir_atomic_op_ixor;
   } else if (starts(p, "xchg.")) {
      aop = nir_atomic_op_xchg;
   } else {
      fail(c, "atomic intrinsic %s not supported yet", name);
      return true;
   }

   nir_def *old = is_local
      ? nir_shared_atomic(b, 32, ptr->offset, val, .atomic_op = aop)
      : nir_ssbo_atomic(b, 32, nir_imm_int(b, ptr->res), ptr->offset, val, .atomic_op = aop);
   if (!is_local)
      b->shader->info.writes_memory = true;
   set_def(c, inst, old);
   return true;
}

/* A one-ulp low estimate can turn a tie into a strict win, including
 * comparisons of a distance plus a bias. Only pay for the correction on
 * scalar roots used directly in a comparison or through one add/subtract. */
static bool
sqrt_feeds_compare(LLVMValueRef root)
{
   for (LLVMUseRef u = LLVMGetFirstUse(root); u; u = LLVMGetNextUse(u)) {
      LLVMValueRef use = LLVMGetUser(u);
      if (LLVMIsAFCmpInst(use))
         return true;
      if (!LLVMIsABinaryOperator(use))
         continue;
      LLVMOpcode op = LLVMGetInstructionOpcode(use);
      if (op != LLVMFAdd && op != LLVMFSub)
         continue;
      for (LLVMUseRef v = LLVMGetFirstUse(use); v; v = LLVMGetNextUse(v))
         if (LLVMIsAFCmpInst(LLVMGetUser(v)))
            return true;
   }
   return false;
}

static nir_def *
copy_sign(nir_builder *b, nir_def *mag, nir_def *sgn)
{
   return nir_ior(b, nir_iand_imm(b, mag, 0x7fffffff), nir_iand_imm(b, sgn, 0x80000000ll));
}

/* NIR takes shift counts of 32 bits whatever the size of the value; LLVM's have the value's type.
 * With a 64-bit count, lowering a 64-bit shift compared the count's halves and shifted by count & 31. */
static nir_def *
shift_count(nir_builder *b, nir_def *n)
{
   return n->bit_size == 64 ? nir_u2u32(b, n) : n;   /* V3D's compiler widens 8 and 16 bits itself */
}

/* sinh, cosh, tanh from exp2. Near 0, where the difference of the two exponentials would cancel,
 * sinh and tanh use a polynomial (Cephes tanhf; Taylor for sinh). */
static nir_def *
hyperbolic(nir_builder *b, nir_def *v, char which)
{
   nir_def *x = v->bit_size == 16 ? nir_f2f32(b, v) : v, *d;
   nir_def *ax = nir_fabs(b, x), *z = nir_fmul(b, x, x);
   if (which == 't') {
      nir_def *e = nir_fexp2(b, nir_fmul_imm(b, ax, 2.0 * 1.4426950408889634));
      nir_def *big = nir_fsub_imm(b, 1.0, nir_fdiv(b, nir_imm_floatN_t(b, 2.0, 32), nir_fadd_imm(b, e, 1.0)));
      /* 1 from 10 on: the exponential may overflow to infinity */
      big = copy_sign(b, nir_bcsel(b, nir_fge(b, ax, nir_imm_float(b, 10.0)), nir_imm_floatN_t(b, 1.0, 32), big), x);
      nir_def *p = nir_fadd_imm(b, nir_fmul_imm(b, z, -5.70498872745e-3), 2.06390887954e-2);
      p = nir_fadd_imm(b, nir_fmul(b, p, z), -5.37397155531e-2);
      p = nir_fadd_imm(b, nir_fmul(b, p, z), 1.33314422036e-1);
      p = nir_fadd_imm(b, nir_fmul(b, p, z), -3.33332819422e-1);
      d = nir_bcsel(b, nir_flt(b, ax, nir_imm_float(b, 0.625)), nir_fadd(b, nir_fmul(b, nir_fmul(b, p, z), x), x), big);
   } else {
      /* halves inside the exponent, so that the result overflows no earlier than it must */
      nir_def *k = nir_fmul_imm(b, ax, 1.4426950408889634);
      nir_def *ep = nir_fexp2(b, nir_fadd_imm(b, k, -1.0)), *en = nir_fexp2(b, nir_fsub_imm(b, -1.0, k));
      if (which == 'c') {
         d = nir_fadd(b, ep, en);
      } else {
         nir_def *p = nir_fadd_imm(b, nir_fmul_imm(b, z, 1.0 / 5040.0), 1.0 / 120.0);
         p = nir_fadd_imm(b, nir_fmul(b, p, z), 1.0 / 6.0);
         d = nir_bcsel(b, nir_flt(b, ax, nir_imm_float(b, 1.0)), nir_fadd(b, nir_fmul(b, nir_fmul(b, p, z), x), x),
                       copy_sign(b, nir_fsub(b, ep, en), x));
      }
   }
   return v->bit_size == 16 ? nir_f2f16(b, d) : d;
}

/* ---- simdgroup_matrix (8x8, 32-lane SIMD-groups) -----------------------------
 *
 * AIR models a simdgroup_matrix<T, 8, 8> as one <64 x T> per thread, of which
 * the thread's own part is elements 0 and 1 (thread_elements() reinterprets the
 * storage as vec<T, 2>). Only the air.simdgroup_matrix_8x8_* intrinsics see the
 * whole matrix, so a <64 x T> is translated as that vec2 (type_shape) and the
 * intrinsics spread it over the SIMD-group as Apple GPUs do (the layout
 * thread_elements() code assumes; as documented by metal-flash-attention's
 * morton_order): lane l holds row ((l >> 4) & 1) * 4 + ((l >> 1) & 3), columns
 * c and c + 1 from c = ((l >> 3) & 1) * 4 + (l & 1) * 2.
 *
 * A multiply gathers each lane's row of A and columns of B with subgroup
 * shuffles (needs real 32-lane SIMD-groups: kept subgroup ops, as PectinPolaris
 * compiles them). Shuffled rows and columns are reused while the same block
 * multiplies the same matrix again (ggml's mul_mm multiplies each A by two Bs). */
#define SGMAT_CACHE 16
struct sgmat_cached {
   nir_def *src;
   nir_block *blk;
   bool col;         /* B's columns (else A's row) */
   nir_def *v[8];    /* f32 vec2 per k: A: A[r][2k], A[r][2k+1] (k < 4); B: B[k][c], B[k][c+1] */
};
static _Thread_local struct sgmat_cached t_sgmat[SGMAT_CACHE];
static _Thread_local unsigned t_sgmat_next;

static nir_def *
sgmat_lane(nir_builder *b)
{
   return nir_load_subgroup_invocation(b);
}

static nir_def *
sgmat_row(nir_builder *b, nir_def *l)
{
   return nir_iadd(b, nir_imul_imm(b, nir_iand_imm(b, nir_ushr_imm(b, l, 4), 1), 4),
                   nir_iand_imm(b, nir_ushr_imm(b, l, 1), 3));
}

static nir_def *
sgmat_col(nir_builder *b, nir_def *l)
{
   return nir_iadd(b, nir_imul_imm(b, nir_iand_imm(b, nir_ushr_imm(b, l, 3), 1), 4),
                   nir_imul_imm(b, nir_iand_imm(b, l, 1), 2));
}

/* the lane holding element (row, col) (col even) */
static nir_def *
sgmat_lane_of(nir_builder *b, nir_def *row, nir_def *col)
{
   nir_def *l = nir_ishl_imm(b, nir_iand_imm(b, nir_ushr_imm(b, row, 2), 1), 4);
   l = nir_ior(b, l, nir_ishl_imm(b, nir_iand_imm(b, row, 3), 1));
   l = nir_ior(b, l, nir_ishl_imm(b, nir_iand_imm(b, nir_ushr_imm(b, col, 2), 1), 3));
   return nir_ior(b, l, nir_iand_imm(b, nir_ushr_imm(b, col, 1), 1));
}

/* lane 'lane's two elements of 'm' (16- or 32-bit vec2), as f32 vec2 */
static nir_def *
sgmat_fetch(struct ctx *c, nir_def *m, nir_def *lane)
{
   nir_builder *b = &c->b;
   c->has_subgroups = true;
   if (m->bit_size == 16) {
      nir_def *w = nir_shuffle(b, nir_pack_32_2x16(b, m), lane);
      return nir_f2f32(b, nir_unpack_32_2x16(b, w));
   }
   return nir_vec2(b, nir_shuffle(b, nir_channel(b, m, 0), lane), nir_shuffle(b, nir_channel(b, m, 1), lane));
}

/* A matrix simdgroup_load read from threadgroup memory that is still there unchanged
 * (no store, atomic or barrier since: shared_epoch): a multiply reads the row of A and the
 * columns of B it needs straight from threadgroup memory, which costs fewer and cheaper
 * instructions than gathering them from the other lanes. Also followed through thread
 * memory at constant offsets (ggml keeps its matrices in arrays). */
struct sgmat_lazy {
   nir_def *val;
   nir_block *blk;
   uint32_t epoch;
   nir_def *base;                  /* byte offset of element (0, 0) of the stored matrix */
   nir_def *sx, *sy, *ox, *oy;     /* element strides and origin (32-bit) */
   bool unit_x;
   unsigned mbits;
};
#define SGMAT_LAZY 64
static _Thread_local struct sgmat_lazy t_lazy[SGMAT_LAZY];
static _Thread_local unsigned t_lazy_n;
struct sgmat_lazy_priv { nir_variable *var; uint32_t off; int lazy; };
static _Thread_local struct sgmat_lazy_priv t_lazy_priv[SGMAT_LAZY];
static _Thread_local unsigned t_lazy_priv_n;

static int
sgmat_lazy_find(nir_def *v)
{
   for (unsigned i = 0; i < t_lazy_n; i++)
      if (t_lazy[i].val == v)
         return (int)i;
   return -1;
}

static void
sgmat_lazy_alias(nir_def *v, int from)
{
   if (from < 0 || t_lazy_n >= SGMAT_LAZY)
      return;
   t_lazy[t_lazy_n] = t_lazy[from];
   t_lazy[t_lazy_n++].val = v;
}

/* the value of a 32-bit offset computed from constants only */
static bool
def_const_u32(nir_def *d, uint32_t *out, unsigned depth)
{
   if (depth > 16 || d->num_components != 1)
      return false;
   nir_instr *in = nir_def_instr(d);
   if (in->type == nir_instr_type_load_const) {
      *out = (uint32_t)nir_def_as_load_const(d)->value[0].u64;
      return true;
   }
   if (in->type != nir_instr_type_alu)
      return false;
   nir_alu_instr *alu = nir_instr_as_alu(in);
   const unsigned ns = nir_op_infos[alu->op].num_inputs;
   uint32_t v[3] = {0};
   for (unsigned i = 0; i < ns && i < 3; i++)
      if (alu->src[i].swizzle[0] != 0 || !def_const_u32(alu->src[i].src.ssa, &v[i], depth + 1))
         return false;
   switch (alu->op) {
   case nir_op_iadd: *out = v[0] + v[1]; return true;
   case nir_op_isub: *out = v[0] - v[1]; return true;
   case nir_op_imul: *out = v[0] * v[1]; return true;
   case nir_op_ishl: *out = v[0] << (v[1] & 31); return true;
   case nir_op_ushr: *out = v[0] >> (v[1] & 31); return true;
   case nir_op_iand: *out = v[0] & v[1]; return true;
   case nir_op_ior: *out = v[0] | v[1]; return true;
   case nir_op_udiv: if (!v[1]) return false; *out = v[0] / v[1]; return true;
   case nir_op_umod: if (!v[1]) return false; *out = v[0] % v[1]; return true;
   case nir_op_u2u32: case nir_op_i2i32: case nir_op_mov: *out = v[0]; return true;
   default: return false;
   }
}

/* a store of 'val' to thread memory: what that slot holds now */
static void
sgmat_lazy_priv_store(const struct aval *p, nir_def *val)
{
   uint32_t off;
   const bool k = def_const_u32(p->offset, &off, 0);
   for (unsigned i = 0; i < t_lazy_priv_n;) {
      if (t_lazy_priv[i].var == p->priv && (!k || t_lazy_priv[i].off == off))
         t_lazy_priv[i] = t_lazy_priv[--t_lazy_priv_n];
      else
         i++;
   }
   const int l = val->num_components == 2 ? sgmat_lazy_find(val) : -1;
   if (k && l >= 0 && t_lazy_priv_n < SGMAT_LAZY)
      t_lazy_priv[t_lazy_priv_n++] = (struct sgmat_lazy_priv){p->priv, off, l};
}

static void
sgmat_lazy_priv_load(const struct aval *p, nir_def *ld)
{
   uint32_t off;
   if (ld->num_components != 2 || !def_const_u32(p->offset, &off, 0))
      return;
   for (unsigned i = 0; i < t_lazy_priv_n; i++)
      if (t_lazy_priv[i].var == p->priv && t_lazy_priv[i].off == off) {
         sgmat_lazy_alias(ld, t_lazy_priv[i].lazy);
         return;
      }
}

/* elements (r, k0..k0+n-1) of a lazy matrix (row), or (k0..k0+n-1, c) (column) as f32 */
static nir_def *
sgmat_lazy_elem(struct ctx *c, const struct sgmat_lazy *z, nir_def *row, nir_def *col)
{
   nir_builder *b = &c->b;
   nir_def *e = nir_iadd(b, nir_imul(b, nir_iadd(b, z->oy, row), z->sy), nir_imul(b, nir_iadd(b, z->ox, col), z->sx));
   return nir_iadd(b, z->base, nir_imul_imm(b, e, z->mbits / 8));
}

static bool
sgmat_lazy_gather(struct ctx *c, struct sgmat_cached *e, const struct sgmat_lazy *z, bool col)
{
   nir_builder *b = &c->b;
   if (!z->unit_x)
      return false;
   const unsigned esz = z->mbits / 8;
   nir_def *l = sgmat_lane(b);
   if (!col) {
      /* row r: 8 adjacent elements */
      nir_def *off = sgmat_lazy_elem(c, z, sgmat_row(b, l), nir_imm_int(b, 0));
      nir_def *v = nir_load_shared(b, 8, z->mbits, off, .align_mul = esz, .align_offset = 0);
      for (unsigned k = 0; k < 4; k++)
         e->v[k] = nir_f2f32(b, nir_channels(b, v, 3u << (2 * k)));
   } else {
      /* columns c, c + 1: two adjacent elements in each of 8 rows */
      nir_def *off = sgmat_lazy_elem(c, z, nir_imm_int(b, 0), sgmat_col(b, l));
      nir_def *rowb = nir_imul_imm(b, z->sy, esz);
      for (unsigned k = 0; k < 8; k++) {
         nir_def *o = nir_iadd(b, off, nir_imul_imm(b, rowb, k));
         e->v[k] = nir_f2f32(b, nir_load_shared(b, 2, z->mbits, o, .align_mul = esz, .align_offset = 0));
      }
   }
   return true;
}

static struct sgmat_cached *
sgmat_gather(struct ctx *c, nir_def *m, bool col)
{
   nir_builder *b = &c->b;
   nir_block *blk = nir_cursor_current_block(b->cursor);
   for (unsigned i = 0; i < SGMAT_CACHE; i++)
      if (t_sgmat[i].src == m && t_sgmat[i].blk == blk && t_sgmat[i].col == col)
         return &t_sgmat[i];
   struct sgmat_cached *e = &t_sgmat[t_sgmat_next++ % SGMAT_CACHE];
   e->src = m;
   e->blk = blk;
   e->col = col;
   const int zi = sgmat_lazy_find(m);
   if (zi >= 0 && t_lazy[zi].blk == blk && t_lazy[zi].epoch == c->shared_epoch &&
       sgmat_lazy_gather(c, e, &t_lazy[zi], col))
      return e;
   nir_def *l = sgmat_lane(b);
   if (!col) {
      nir_def *r = sgmat_row(b, l);
      for (unsigned k = 0; k < 4; k++)
         e->v[k] = sgmat_fetch(c, m, sgmat_lane_of(b, r, nir_imm_int(b, 2 * k)));
   } else {
      nir_def *cc = sgmat_col(b, l);
      for (unsigned k = 0; k < 8; k++)
         e->v[k] = sgmat_fetch(c, m, sgmat_lane_of(b, nir_imm_int(b, k), cc));
   }
   return e;
}

/* "<..>.p<as><type>" in an intrinsic name: the memory's element bits (16 or 32), 0 if unknown */
static unsigned
sgmat_mem_bits(const char *name)
{
   for (const char *p = strstr(name, ".p"); p; p = strstr(p + 1, ".p")) {
      const char *q = p + 2;
      while (*q >= '0' && *q <= '9')
         q++;
      if (q == p + 2)
         continue;
      if (starts(q, "f32") || starts(q, "i32"))
         return 32;
      if (starts(q, "f16") || starts(q, "bf16") || starts(q, "i16"))
         return 16;
   }
   return 0;
}

static nir_def *
sgmat_index(struct ctx *c, LLVMValueRef v, unsigned comp)
{
   nir_def *d = getd(c, v);
   if (c->failed)
      return nir_imm_int(&c->b, 0);
   if (comp >= d->num_components)
      comp = d->num_components - 1;
   return nir_u2u32(&c->b, nir_channel(&c->b, d, comp));
}

/* element offsets (in elements) of this lane's two elements. AIR passes the
 * source's extent (unused here), the strides of a column and of a row step
 * (<1, elements_per_row>; swapped for a transposed load or store) and the
 * origin, all <2 x i64> (x = column, y = row): element (r, c) is at
 * (origin.x + c) * stride.x + (origin.y + r) * stride.y. */
static void
sgmat_offsets(struct ctx *c, LLVMValueRef stride_v, LLVMValueRef org_v, nir_def *off[2])
{
   nir_builder *b = &c->b;
   nir_def *sx = sgmat_index(c, stride_v, 0), *sy = sgmat_index(c, stride_v, 1);
   nir_def *ox = sgmat_index(c, org_v, 0), *oy = sgmat_index(c, org_v, 1);
   nir_def *l = sgmat_lane(b), *r = sgmat_row(b, l), *col = sgmat_col(b, l);
   nir_def *rowoff = nir_imul(b, nir_iadd(b, oy, r), sy);
   for (unsigned j = 0; j < 2; j++)
      off[j] = nir_iadd(b, rowoff, nir_imul(b, nir_iadd(b, ox, nir_iadd_imm(b, col, j)), sx));
}

/* whether a <2 x i64> stride's x is the constant 1 (a row's elements are adjacent) */
static bool
sgmat_unit_x(LLVMValueRef stride_v)
{
   if (!LLVMIsAConstant(stride_v))
      return false;
   LLVMValueRef e = LLVMGetAggregateElement(stride_v, 0);
   return e && LLVMIsAConstantInt(e) && LLVMConstIntGetZExtValue(e) == 1;
}

static nir_def *
sgmat_to(nir_builder *b, nir_def *v, unsigned bits)
{
   if (v->bit_size == bits)
      return v;
   return bits == 16 ? nir_f2f16(b, v) : nir_f2f32(b, v);
}

static void
emit_sgmat_call(struct ctx *c, LLVMValueRef inst, const char *name, unsigned nargs)
{
   nir_builder *b = &c->b;
   const char *op = name + strlen("air.simdgroup_matrix_8x8_");
   if (!starts(name, "air.simdgroup_matrix_8x8_")) {
      fail(c, "%s: only 8x8 SIMD-group matrices are supported", name);
      return;
   }
   if (!g_keep_subgroup_ops) {
      fail(c, "%s: SIMD-group matrices need 32-lane SIMD-groups", name);
      return;
   }
   LLVMTypeRef rt = LLVMTypeOf(inst);
   const unsigned rbits = LLVMGetTypeKind(rt) == LLVMVoidTypeKind ? 0 : result_bits(rt);
   if (starts(op, "init_filled.") && nargs >= 1) {
      nir_def *v = sgmat_to(b, getd(c, LLVMGetOperand(inst, 0)), rbits);
      if (!c->failed)
         set_def(c, inst, nir_vec2(b, v, v));
      return;
   }
   if ((starts(op, "init_diag.") || starts(op, "init_diagonal.")) && nargs >= 1) {
      nir_def *v = sgmat_to(b, getd(c, LLVMGetOperand(inst, 0)), rbits);
      if (c->failed)
         return;
      nir_def *l = sgmat_lane(b), *r = sgmat_row(b, l), *col = sgmat_col(b, l);
      nir_def *z = nir_imm_zero(b, 1, rbits);
      set_def(c, inst, nir_vec2(b, nir_bcsel(b, nir_ieq(b, r, col), v, z),
                                nir_bcsel(b, nir_ieq(b, r, nir_iadd_imm(b, col, 1)), v, z)));
      return;
   }
   const bool is_load = starts(op, "load."), is_store = starts(op, "store.");
   if ((is_load && nargs >= 4) || (is_store && nargs >= 5)) {
      const unsigned pi = is_store ? 1 : 0;
      struct aval *p = get(c, LLVMGetOperand(inst, pi));
      if (c->failed)
         return;
      if (!is_mem_ptr(p)) {
         fail(c, "%s through a %s", name, aval_kind_name(p));
         return;
      }
      unsigned mbits = sgmat_mem_bits(name);
      LLVMValueRef stride_v = LLVMGetOperand(inst, pi + 2);
      const bool adjacent = sgmat_unit_x(stride_v);
      nir_def *off[2];
      sgmat_offsets(c, stride_v, LLVMGetOperand(inst, pi + 3), off);
      nir_def *m = is_store ? getd(c, LLVMGetOperand(inst, 0)) : NULL;
      if (c->failed)
         return;
      const unsigned vbits = is_store ? m->bit_size : rbits;
      if (!mbits)
         mbits = vbits;
      const unsigned esz = mbits / 8;
      struct aval q = *p;
      if (adjacent) {
         /* the two elements are next to each other */
         q.offset = nir_iadd(b, p->offset, nir_imul_imm(b, off[0], esz));
         if (is_store) {
            store_ptr(c, &q, sgmat_to(b, m, mbits), esz);
            return;
         }
         nir_def *ld = sgmat_to(b, load_ptr(c, &q, 2, mbits, esz), rbits);
         set_def(c, inst, ld);
         if (p->kind == AV_PTR_SHARED && !p->nn && t_lazy_n < SGMAT_LAZY && !getenv("MFCS_NO_SGMAT_LAZY")) {
            LLVMValueRef org_v = LLVMGetOperand(inst, pi + 3);
            t_lazy[t_lazy_n++] = (struct sgmat_lazy){
               .val = ld, .blk = nir_cursor_current_block(b->cursor), .epoch = c->shared_epoch,
               .base = p->offset, .sx = sgmat_index(c, stride_v, 0), .sy = sgmat_index(c, stride_v, 1),
               .ox = sgmat_index(c, org_v, 0), .oy = sgmat_index(c, org_v, 1), .unit_x = true, .mbits = mbits};
         }
         return;
      }
      nir_def *e[2];
      for (unsigned j = 0; j < 2; j++) {
         q.offset = nir_iadd(b, p->offset, nir_imul_imm(b, off[j], esz));
         if (is_store)
            store_ptr(c, &q, sgmat_to(b, nir_channel(b, m, j), mbits), esz);
         else
            e[j] = load_ptr(c, &q, 1, mbits, esz);
      }
      if (is_load)
         set_def(c, inst, sgmat_to(b, nir_vec2(b, e[0], e[1]), rbits));
      return;
   }
   const bool mac = starts(op, "multiply_accumulate.");
   if ((mac && nargs >= 3) || (starts(op, "multiply.") && nargs >= 2)) {
      /* D = A * B (+ C) */
      nir_def *A = getd(c, LLVMGetOperand(inst, 0)), *B = getd(c, LLVMGetOperand(inst, 1));
      nir_def *C = mac ? getd(c, LLVMGetOperand(inst, 2)) : NULL;
      if (c->failed)
         return;
      struct sgmat_cached *ra = sgmat_gather(c, A, false);
      nir_def *arow[4];
      memcpy(arow, ra->v, sizeof(arow));   /* the B gather may reuse ra's cache slot */
      struct sgmat_cached *cb = sgmat_gather(c, B, true);
      nir_def *acc = C ? nir_f2f32(b, C) : nir_imm_zero(b, 2, 32);
      for (unsigned k = 0; k < 8; k++) {
         nir_def *a = nir_channel(b, arow[k / 2], k % 2);
         acc = nir_ffma(b, nir_vec2(b, a, a), cb->v[k], acc);
      }
      set_def(c, inst, sgmat_to(b, acc, rbits));
      return;
   }
   char *is = LLVMPrintValueToString(inst);
   fail(c, "%s is not supported: %.400s", name, is);
   LLVMDisposeMessage(is);
}

static void
emit_call(struct ctx *c, LLVMValueRef inst)
{
   nir_builder *b = &c->b;
   LLVMValueRef callee = LLVMGetCalledValue(inst);
   size_t len;
   const char *name = LLVMGetValueName2(callee, &len);
   const unsigned nargs = LLVMGetNumArgOperands(inst);
   if (starts(name, "air.sample_") && !strstr(name, "_grad")) {
      bool is_cmp = starts(name, "air.sample_compare_");
      int dim = parse_tex_dim_suffix(name + (is_cmp ? 19 : 11));
      if (dim >= 0) {
         nir_def *s = sample_tex(c, inst, name, dim, is_cmp);
         if (!s)
            return;
         struct aval *r = new_val(c, inst, AV_AGG);
         r->m[0] = s;
         r->m[1] = nir_imm_intN_t(b, 0, 8);
         r->nm = 2;
         return;
      }
   }
   if (starts(name, "air.gather_")) {
      bool is_cmp = starts(name, "air.gather_compare_");
      int dim = parse_tex_dim_suffix(name + (is_cmp ? 19 : 11));
      if (dim >= 0) {
         nir_def *s = gather_tex(c, inst, name, dim, is_cmp);
         if (!s)
            return;
         struct aval *r = new_val(c, inst, AV_AGG);
         r->m[0] = s;
         r->m[1] = nir_imm_intN_t(b, 0, 8);
         r->nm = 2;
         return;
      }
   }
   if (starts(name, "air.read_")) {
      int dim = parse_tex_dim_suffix(name + 9);
      if (dim >= 0) {
         nir_def *s = read_tex(c, inst, name, dim);
         if (!s)
            return;
         struct aval *r = new_val(c, inst, AV_AGG);
         r->m[0] = s;
         r->m[1] = nir_imm_intN_t(b, 0, 8);
         r->nm = 2;
         return;
      }
   }
   if (starts(name, "air.write_")) {
      int dim = parse_tex_dim_suffix(name + 10);
      if (dim >= 0) {
         write_tex(c, inst, name, dim);
         return;
      }
   }
   if (starts(name, "air.simdgroup_matrix_")) {
      emit_sgmat_call(c, inst, name, nargs);
      return;
   }
   if (starts(name, "air.get_width_")) {
      int dim = parse_tex_dim_suffix(name + 14);
      if (dim >= 0) {
         set_def(c, inst, query_tex_size(c, inst, dim, 0));
         return;
      }
   }
   if (starts(name, "air.get_height_")) {
      int dim = parse_tex_dim_suffix(name + 15);
      if (dim >= 0) {
         set_def(c, inst, query_tex_size(c, inst, dim, 1));
         return;
      }
   }
   if (!strcmp(name, "air.get_depth_texture_3d")) {
      set_def(c, inst, query_tex_size(c, inst, MF_AIR_TEX_3D, 2));
      return;
   }
   if (starts(name, "air.get_array_size_")) {
      int dim = parse_tex_dim_suffix(name + 19);
      if (dim >= 0) {
         const struct tex_dim_info di = tex_dim_props(dim);
         unsigned comp = (di.glsl_dim == GLSL_SAMPLER_DIM_CUBE) ? 2 : di.base_dims;
         set_def(c, inst, query_tex_size(c, inst, dim, comp));
         return;
      }
   }
   if (starts(name, "air.get_num_samples_")) {
      const int dim = parse_tex_dim_suffix(name + 20);
      if (dim == MF_AIR_TEX_2D_MS || dim == MF_AIR_TEX_2D_MS_DEPTH) {
         struct aval *tex = get_tex(c, LLVMGetOperand(inst, 0));
         if (!tex || tex->kind != AV_TEXTURE) {
            fail(c, "get_num_samples on non-argument texture");
            return;
         }
         if (tex->res < 16)
            c->info->texture_dim[tex->res] = (uint8_t)dim;
         /* every multisample texture of this device has 4 samples - V3D's one multisample mode
          * (supportsTextureSampleCount: 1 and 4 only); the null texture 0 */
         set_def(c, inst, nir_imm_int(b, tex->res == ~0u ? 0 : 4));
         return;
      }
   }
   if (starts(name, "air.get_num_mip_levels_")) {
      int dim = parse_tex_dim_suffix(name + 23);
      if (dim >= 0) {
         const struct tex_dim_info di = tex_dim_props(dim);
         struct aval *tex = get_tex(c, LLVMGetOperand(inst, 0));
         if (!tex || tex->kind != AV_TEXTURE) {
            fail(c, "get_num_mip_levels on non-texture");
            return;
         }
         if (tex->res == ~0u) {
            set_def(c, inst, nir_imm_int(b, 0));
            return;
         }
         if (tex->res < 16)
            c->info->texture_dim[tex->res] = (uint8_t)dim;
         nir_tex_instr *t = nir_tex_instr_create(b->shader, 0);
         t->sampler_dim = di.glsl_dim;
         t->is_array = di.is_array;
         t->op = nir_texop_query_levels;
         t->dest_type = nir_type_int32;
         t->texture_index = tex->res;
         t->sampler_index = tex->res;
         nir_def_init(&t->instr, &t->def, 1, 32);
         nir_builder_instr_insert(b, &t->instr);
         set_def(c, inst, &t->def);
         return;
      }
   }
   if (!strcmp(name, "air.get_read_sampler")) {
      struct aval *s = new_val(c, inst, AV_SAMPLER);
      s->res = 0;
      return;
   }
   if (starts(name, "air.get_null_texture_") || starts(name, "air.get_null_depth_")) {
      struct aval *t = new_val(c, inst, AV_TEXTURE);
      t->res = ~0u;
      return;
   }
   if (starts(name, "air.is_null_texture_") || starts(name, "air.is_null_depth_")) {
      struct aval *tex = get(c, LLVMGetOperand(inst, 0));
      set_def(c, inst, nir_imm_bool(b, !tex || tex->kind == AV_NULL_PTR ||
                                       tex->kind != AV_TEXTURE || tex->res == ~0u));
      return;
   }
   if (!strcmp(name, "air.discard_fragment")) {
      nir_demote(b);
      return;
   }
   if (emit_imageblock_call(c, inst, name, nargs))
      return;
   if (starts(name, "air.wg.barrier")) {
      nir_barrier(b, .execution_scope = SCOPE_WORKGROUP, .memory_scope = SCOPE_WORKGROUP,
                  .memory_semantics = NIR_MEMORY_ACQ_REL,
                  .memory_modes = nir_var_mem_shared | nir_var_mem_ssbo);
      return;
   }
   if (starts(name, "llvm.lifetime.") || starts(name, "llvm.assume") ||
       starts(name, "llvm.experimental.noalias.scope.decl"))
      return;
   if (emit_mem_intrinsic(c, inst, name))
      return;
   if (emit_atomic_call(c, inst, name, nargs))
      return;
   if ((starts(name, "air.sincos.") || starts(name, "air.fast_sincos.")) && nargs == 2) {
      /* T sincos(T x, thread T *cosval): sin returned, cos stored through pointer */
      nir_def *x = getd(c, LLVMGetOperand(inst, 0));
      struct aval *cp = get(c, LLVMGetOperand(inst, 1));
      if (c->failed)
         return;
      if (!cp || (!is_mem_ptr(cp) && cp->kind != AV_NULL_PTR)) {
         fail(c, "sincos with an unsupported cosine pointer");
         return;
      }
      if (cp->kind != AV_NULL_PTR)
         store_ptr(c, cp, nir_fcos(b, x), 0);
      set_def(c, inst, nir_fsin(b, x));
      return;
   }
   if ((starts(name, "air.frexp.") || starts(name, "air.fast_frexp.")) && nargs == 2) {
      /* T frexp(T x, thread int *exp): significand in [0.5, 1) returned, the
       * exponent stored through the pointer (ggml's fp8 conversions use it) */
      nir_def *x = getd(c, LLVMGetOperand(inst, 0));
      struct aval *ep = get(c, LLVMGetOperand(inst, 1));
      if (c->failed)
         return;
      if (!ep || (!is_mem_ptr(ep) && ep->kind != AV_NULL_PTR)) {
         fail(c, "frexp with an unsupported exponent pointer");
         return;
      }
      if (ep->kind != AV_NULL_PTR)
         store_ptr(c, ep, nir_frexp_exp(b, x), 0);
      set_def(c, inst, nir_frexp_sig(b, x));
      return;
   }
   if ((starts(name, "air.modf.") || starts(name, "air.fast_modf.")) && nargs == 2) {
      /* T modf(T x, thread T *intpart): trunc stored through pointer, x - trunc returned */
      nir_def *x = getd(c, LLVMGetOperand(inst, 0));
      struct aval *ip = get(c, LLVMGetOperand(inst, 1));
      if (c->failed)
         return;
      if (!ip || (!is_mem_ptr(ip) && ip->kind != AV_NULL_PTR)) {
         fail(c, "modf with an unsupported integer-part pointer");
         return;
      }
      nir_def *tr = nir_ftrunc(b, x);
      if (ip->kind != AV_NULL_PTR)
         store_ptr(c, ip, tr, 0);
      set_def(c, inst, nir_fsub(b, x, tr));
      return;
   }
   nir_def *a[4] = { 0 };
   for (unsigned i = 0; i < nargs && i < 4; i++)
      a[i] = getd(c, LLVMGetOperand(inst, i));
   if (c->failed)
      return;
   nir_def *d = NULL;
   /* Test before normalising the intrinsic name. Regular air.sqrt and
    * vector roots retain the existing lowering. */
   const bool compared_fast_root = !strcmp(name, "air.fast_sqrt.f32") && sqrt_feeds_compare(inst);
   char nbuf[96];
   if (starts(name, "air.fast_")) {
      snprintf(nbuf, sizeof(nbuf), "air.%s", name + 9);
      name = nbuf;
   }
   if (starts(name, "air.convert.") && strlen(name) > 16) {
      /* air.convert.<dk>.<dtype>.<sk>.<stype> */
      const char dk = name[12];
      const char *q = strchr(name + 14, '.');
      const char sk = q ? q[1] : 0;
      if ((dk == 'f' || dk == 's' || dk == 'u') && (sk == 'f' || sk == 's' || sk == 'u')) {
         set_def(c, inst, convert(b, a[0], sk, dk, result_bits(LLVMTypeOf(inst))));
         return;
      }
   }
   if (starts(name, "air.unpack.unorm4x8.")) {
      d = nir_unpack_unorm_4x8(b, nir_u2u32(b, a[0]));
      if (result_bits(LLVMTypeOf(inst)) == 16)
         d = nir_f2f16(b, d);
      set_def(c, inst, d);
      return;
   }
   if (emit_simd_call(c, inst, name, nargs))
      return;
   if (starts(name, "air.fwidth."))
      d = nir_fadd(b, nir_fabs(b, deriv(b, a[0], false)), nir_fabs(b, deriv(b, a[0], true)));
   else if (starts(name, "air.sqrt.")) {
      d = nir_fsqrt(b, a[0]);
      if (compared_fast_root) {
         /* V3D lowers sqrt to rcp(rsqrt(x)). For integer n in [1,4096],
          * n*n is exactly representable in fp32, so equality proves the
          * exact root. Preserve the normal result for every other input. */
         nir_def *c = nir_fmin(b, nir_fmax(b, d, nir_imm_float(b, 1.0f)), nir_imm_float(b, 4096.0f));
         nir_def *n = nir_fround_even(b, c);
         d = nir_bcsel(b, nir_feq(b, nir_fmul(b, n, n), a[0]), n, d);
      }
   } else if (starts(name, "air.rsqrt."))
      d = nir_frsq(b, a[0]);
   else if (starts(name, "air.fabs."))
      d = nir_fabs(b, a[0]);
   else if (starts(name, "air.abs.s."))
      d = nir_iabs(b, a[0]);
   else if (starts(name, "air.max.s."))
      d = nir_imax(b, a[0], a[1]);
   else if (starts(name, "air.max.u."))
      d = nir_umax(b, a[0], a[1]);
   else if (starts(name, "air.min.s."))
      d = nir_imin(b, a[0], a[1]);
   else if (starts(name, "air.min.u."))
      d = nir_umin(b, a[0], a[1]);
   else if (starts(name, "air.clamp.s."))
      d = nir_imin(b, nir_imax(b, a[0], a[1]), a[2]);
   else if (starts(name, "air.clamp.u."))
      d = nir_umin(b, nir_umax(b, a[0], a[1]), a[2]);
   else if (starts(name, "air.pack.unorm4x8."))
      d = nir_pack_unorm_4x8(b, a[0]->bit_size == 16 ? nir_f2f32(b, a[0]) : a[0]);
   else if (starts(name, "air.pack.unorm.rgb565.")) {
      /* pack_{float,half}_to_unorm565: x in bits 4:0, y 10:5, z 15:11, each
       * saturated and rounded to nearest (measured on the M5 Max: host-verify/pack565) */
      static const unsigned bits565[3] = { 5, 6, 5 };
      nir_def *f = a[0]->bit_size == 16 ? nir_f2f32(b, a[0]) : a[0];
      nir_def *u = nir_format_float_to_unorm(b, nir_trim_vector(b, f, 3), bits565);
      d = nir_u2u16(b, nir_format_pack_uint(b, u, bits565, 3));
   } else if (starts(name, "air.pack.snorm4x8."))
      d = nir_pack_snorm_4x8(b, a[0]->bit_size == 16 ? nir_f2f32(b, a[0]) : a[0]);
   else if (starts(name, "air.unpack.snorm4x8.")) {
      d = nir_unpack_snorm_4x8(b, nir_u2u32(b, a[0]));
      if (result_bits(LLVMTypeOf(inst)) == 16)
         d = nir_f2f16(b, d);
   } else if (!strcmp(name, "air.extract_bits.u.i32")) {
      d = nir_ubitfield_extract(b, a[0], a[1], a[2]);
   } else if (starts(name, "air.reverse_bits.")) {
      if (a[0]->bit_size == 32) {
         d = nir_bitfield_reverse(b, a[0]);
      } else if (a[0]->bit_size == 16) {
         d = nir_u2u16(b, nir_ushr_imm(b, nir_bitfield_reverse(b, nir_u2u32(b, a[0])), 16));
      } else if (a[0]->bit_size == 8) {
         d = nir_u2u8(b, nir_ushr_imm(b, nir_bitfield_reverse(b, nir_u2u32(b, a[0])), 24));
      } else {
         fail(c, "air.reverse_bits unsupported bit size %u", a[0]->bit_size);
         return;
      }
   } else if (starts(name, "air.rotate.")) {
      /* Metal rotate(v, i): bitwise rotate left by (i mod bit_size) */
      const unsigned bits = a[0]->bit_size;
      nir_def *sh = nir_iand_imm(b, a[1], (int64_t)(bits - 1));
      nir_def *rsh = nir_iand_imm(b, nir_ineg(b, sh), (int64_t)(bits - 1));
      d = nir_ior(b, nir_ishl(b, a[0], sh), nir_ushr(b, a[0], rsh));
   } else if (starts(name, "air.ctz."))
      d = nir_find_lsb(b, a[0]);
   else if (starts(name, "air.clz."))
      d = nir_uclz(b, a[0]);
   else if (starts(name, "air.popcount."))
      d = nir_bit_count(b, a[0]);
   else if (starts(name, "air.floor."))
      d = nir_ffloor(b, a[0]);
   else if (starts(name, "air.ceil."))
      d = nir_fceil(b, a[0]);
   else if (starts(name, "air.trunc."))
      d = nir_ftrunc(b, a[0]);
   else if (starts(name, "air.rint."))
      d = nir_fround_even(b, a[0]);
   else if (starts(name, "air.round.")) {
      /* Metal round(): halfway cases round away from zero (exact for f16 & f32,
       * avoids the 0.49999997 + 0.5 rounding-up pitfall and preserves -0.0). */
      nir_def *x = a[0];
      nir_def *t = nir_ftrunc(b, x);
      nir_def *rem = nir_fabs(b, nir_fsub(b, x, t));
      nir_def *half = nir_imm_floatN_t(b, 0.5, x->bit_size);
      nir_def *one = nir_imm_floatN_t(b, 1.0, x->bit_size);
      const uint64_t sign_bit = 1ull << (x->bit_size - 1);
      nir_def *signed_one = nir_ior(b, one, nir_iand_imm(b, x, (int64_t)sign_bit));
      d = nir_fadd(b, t, nir_bcsel(b, nir_fge(b, rem, half), signed_one, nir_imm_floatN_t(b, 0.0, x->bit_size)));
   } else if (starts(name, "air.fmod."))
      /* Metal fmod(x, y) = x - y * trunc(x / y) (preserves sign of x) */
      d = nir_fsub(b, a[0], nir_fmul(b, a[1], nir_ftrunc(b, nir_fdiv(b, a[0], a[1]))));
   else if (starts(name, "air.fract."))
      d = nir_ffract(b, a[0]);
   else if (starts(name, "air.log2."))
      d = nir_flog2(b, a[0]);
   else if (starts(name, "air.exp2."))
      d = nir_fexp2(b, a[0]);
   else if (starts(name, "air.ldexp."))
      d = nir_ldexp(b, a[0], nir_i2i32(b, a[1]));
   else if (starts(name, "air.pow.") || starts(name, "air.powr."))
      d = nir_fpow(b, a[0], a[1]);
   else if (starts(name, "air.exp."))
      d = nir_fexp2(b, nir_fmul_imm(b, a[0], 1.4426950408889634));
   else if (starts(name, "air.exp10."))
      d = nir_fexp2(b, nir_fmul_imm(b, a[0], 3.321928094887362));
   else if (starts(name, "air.log."))
      d = nir_fmul_imm(b, nir_flog2(b, a[0]), 0.6931471805599453);
   else if (starts(name, "air.log10."))
      d = nir_fmul_imm(b, nir_flog2(b, a[0]), 0.30102999566398120);
   else if (starts(name, "llvm.is.fpclass.")) {
      /* test mask: 0 sNaN, 1 qNaN, 2 -inf, 3 -normal, 4 -subnormal, 5 -0, 6 +0, 7 +subnormal, 8 +normal, 9 +inf */
      LLVMValueRef mv = LLVMGetOperand(inst, 1);
      const unsigned mask = LLVMIsAConstantInt(mv) ? (unsigned)LLVMConstIntGetZExtValue(mv) : 0;
      const unsigned bs = a[0]->bit_size, mb = bs == 16 ? 10 : 23, eb = bs == 16 ? 5 : 8;
      nir_def *x = a[0];
      nir_def *e = nir_iand_imm(b, nir_ushr_imm(b, x, mb), (1 << eb) - 1);
      nir_def *m = nir_iand_imm(b, x, (1ll << mb) - 1);
      nir_def *neg = nir_ine_imm(b, nir_ushr_imm(b, x, bs - 1), 0);
      nir_def *emax = nir_ieq_imm(b, e, (1 << eb) - 1), *ezero = nir_ieq_imm(b, e, 0);
      nir_def *mzero = nir_ieq_imm(b, m, 0);
      nir_def *nan = nir_iand(b, emax, nir_inot(b, mzero));
      nir_def *qbit = nir_ine_imm(b, nir_iand_imm(b, m, 1ll << (mb - 1)), 0);
      nir_def *cls[10] = {
         nir_iand(b, nan, nir_inot(b, qbit)), nir_iand(b, nan, qbit),
         nir_iand(b, neg, nir_iand(b, emax, mzero)),
         nir_iand(b, neg, nir_inot(b, nir_ior(b, emax, ezero))),
         nir_iand(b, neg, nir_iand(b, ezero, nir_inot(b, mzero))),
         nir_iand(b, neg, nir_iand(b, ezero, mzero)),
         nir_iand(b, nir_inot(b, neg), nir_iand(b, ezero, mzero)),
         nir_iand(b, nir_inot(b, neg), nir_iand(b, ezero, nir_inot(b, mzero))),
         nir_iand(b, nir_inot(b, neg), nir_inot(b, nir_ior(b, emax, ezero))),
         nir_iand(b, nir_inot(b, neg), nir_iand(b, emax, mzero)),
      };
      d = nir_imm_false(b);
      if (x->num_components > 1)
         d = nir_imm_zero(b, x->num_components, 1);
      for (unsigned i = 0; i < 10; i++)
         if (mask & (1u << i))
            d = nir_ior(b, d, cls[i]);
   } else if (starts(name, "llvm.fmuladd.") || starts(name, "llvm.fma."))
      /* no FMA on V3D (see air.fma below) */
      d = nir_fadd(b, nir_fmul(b, a[0], a[1]), a[2]);
   else if (starts(name, "llvm.fabs."))
      d = nir_fabs(b, a[0]);
   else if (starts(name, "llvm.copysign.")) {
      const uint64_t sign = 1ull << (a[0]->bit_size - 1);
      d = nir_ior(b, nir_iand_imm(b, a[0], (int64_t)(sign - 1)), nir_iand_imm(b, a[1], (int64_t)sign));
   } else if (starts(name, "llvm.minnum.") || starts(name, "llvm.minimum."))
      d = nir_fmin(b, a[0], a[1]);
   else if (starts(name, "llvm.maxnum.") || starts(name, "llvm.maximum."))
      d = nir_fmax(b, a[0], a[1]);
   else if (starts(name, "llvm.floor."))
      d = nir_ffloor(b, a[0]);
   else if (starts(name, "llvm.ceil."))
      d = nir_fceil(b, a[0]);
   else if (starts(name, "llvm.trunc."))
      d = nir_ftrunc(b, a[0]);
   else if (starts(name, "llvm.rint.") || starts(name, "llvm.roundeven."))
      d = nir_fround_even(b, a[0]);
   else if (starts(name, "llvm.sqrt."))
      d = nir_fsqrt(b, a[0]);
   else if (starts(name, "air.sin."))
      d = nir_fsin(b, a[0]);
   else if (starts(name, "air.cos."))
      d = nir_fcos(b, a[0]);
   else if (starts(name, "air.atan2."))
      d = nir_atan2(b, a[0], a[1]);
   else if (starts(name, "air.acos.") || starts(name, "air.asin.")) {
      /* acos(x) = atan2(sqrt(1 - x^2), x), asin(x) = atan2(x, sqrt(1 - x^2)) */
      nir_def *x = a[0];
      nir_def *r = nir_fsqrt(b, nir_fsub(b, nir_imm_floatN_t(b, 1.0, x->bit_size), nir_fmul(b, x, x)));
      d = starts(name, "air.acos.") ? nir_atan2(b, r, x) : nir_atan2(b, x, r);
   } else if (starts(name, "air.tan."))
      d = nir_fdiv(b, nir_fsin(b, a[0]), nir_fcos(b, a[0]));
   else if (starts(name, "air.tanh.") || starts(name, "air.sinh.") || starts(name, "air.cosh."))
      d = hyperbolic(b, a[0], name[4] == 't' ? 't' : name[4] == 's' ? 's' : 'c');
   else if (starts(name, "air.atanh."))
      d = nir_fmul_imm(b, nir_flog2(b, nir_fdiv(b, nir_fadd_imm(b, a[0], 1.0), nir_fsub_imm(b, 1.0, a[0]))), 0.5 * 0.6931471805599453);
   else if (starts(name, "air.sinpi.") || starts(name, "air.cospi.") || starts(name, "air.tanpi.")) {
      /* reduce to one period first, so that large arguments keep their fraction */
      nir_def *x = a[0]->bit_size == 16 ? nir_f2f32(b, a[0]) : a[0];
      x = nir_fmul_imm(b, nir_fsub(b, x, nir_fmul_imm(b, nir_fround_even(b, nir_fmul_imm(b, x, 0.5)), 2.0)), M_PI);
      d = name[4] == 's' ? nir_fsin(b, x) : name[4] == 'c' ? nir_fcos(b, x) : nir_fdiv(b, nir_fsin(b, x), nir_fcos(b, x));
      if (a[0]->bit_size == 16)
         d = nir_f2f16(b, d);
   } else if (starts(name, "air.is_uniform.")) {
      /* asks whether the compiler knows the value to be the same in the whole SIMD-group and only
       * picks between two equivalent ways to compute; "not known" is always a correct answer */
      const unsigned n = LLVMGetTypeKind(LLVMTypeOf(inst)) == LLVMVectorTypeKind ? LLVMGetVectorSize(LLVMTypeOf(inst)) : 1;
      d = nir_imm_zero(b, n, result_bits(LLVMTypeOf(inst)));
   } else if (starts(name, "air.mul_hi.")) {
      const unsigned bs = a[0]->bit_size;
      const bool sg = name[11] == 's';
      if (bs == 32)
         d = sg ? nir_imul_high(b, a[0], a[1]) : nir_umul_high(b, a[0], a[1]);
      else if (bs < 32)
         d = nir_u2uN(b, nir_ushr_imm(b, sg ? nir_imul(b, nir_i2i32(b, a[0]), nir_i2i32(b, a[1]))
                                            : nir_imul(b, nir_u2u32(b, a[0]), nir_u2u32(b, a[1])), bs), bs);
      else {
         fail(c, "AIR intrinsic %s not supported yet", name);
         return;
      }
   } else if (starts(name, "llvm.usub.sat."))
      d = nir_isub(b, nir_umax(b, a[0], a[1]), a[1]);
   else if (starts(name, "llvm.uadd.sat."))
      d = nir_iadd(b, nir_umin(b, a[0], nir_inot(b, a[1])), a[1]);
   else if (starts(name, "air.atan."))
      d = nir_atan(b, a[0]);
   else if (starts(name, "air.step."))
      d = nir_sge(b, a[1], a[0]);
   else if (starts(name, "air.fast_fmax.") || starts(name, "air.fmax."))
      d = nir_fmax(b, a[0], a[1]);
   else if (starts(name, "air.fast_fmin.") || starts(name, "air.fmin."))
      d = nir_fmin(b, a[0], a[1]);
   else if (starts(name, "air.fmax3."))
      d = nir_fmax(b, nir_fmax(b, a[0], a[1]), a[2]);
   else if (starts(name, "air.fmin3."))
      d = nir_fmin(b, nir_fmin(b, a[0], a[1]), a[2]);
   else if (starts(name, "llvm.umax."))
      d = nir_umax(b, a[0], a[1]);
   else if (starts(name, "llvm.umin."))
      d = nir_umin(b, a[0], a[1]);
   else if (starts(name, "llvm.smax."))
      d = nir_imax(b, a[0], a[1]);
   else if (starts(name, "llvm.smin."))
      d = nir_imin(b, a[0], a[1]);
   else if (starts(name, "llvm.abs."))
      d = nir_iabs(b, a[0]);
   else if (starts(name, "air.dot."))
      d = nir_fdot(b, a[0], a[1]);
   else if (starts(name, "air.fast_saturate.") || starts(name, "air.saturate."))
      d = nir_fsat(b, a[0]);
   else if (starts(name, "air.fast_clamp.") || starts(name, "air.clamp."))
      d = nir_fmin(b, nir_fmax(b, a[0], a[1]), a[2]);
   else if (starts(name, "air.mix."))
      d = nir_flrp(b, a[0], a[1], a[2]);
   else if (starts(name, "air.fast_rsqrt."))
      d = nir_frsq(b, a[0]);
   else if (starts(name, "air.fast_fabs."))
      d = nir_fabs(b, a[0]);
   else if (starts(name, "air.fast_floor."))
      d = nir_ffloor(b, a[0]);
   else if (starts(name, "air.fast_fract."))
      d = nir_ffract(b, a[0]);
   else if (starts(name, "air.fast_pow."))
      d = nir_fpow(b, a[0], a[1]);
   else if (starts(name, "air.sign."))
      d = nir_fsign(b, a[0]);
   else if (starts(name, "air.dfdx."))
      d = deriv(b, a[0], false);
   else if (starts(name, "air.dfdy."))
      d = deriv(b, a[0], true);
   else if (starts(name, "air.fast_fma.") || starts(name, "air.fma."))
      /* V3D 7.1 has half multiply and add. Emit them separately as
       * the hardware has no fused multiply-add instruction. */
      d = nir_fadd(b, nir_fmul(b, a[0], a[1]), a[2]);
   else if (starts(name, "air.convert.f.f32.s.i32") || starts(name, "air.convert.f.v"))
      d = a[0]->bit_size == 1 ? nir_b2f32(b, a[0]) : nir_i2f32(b, a[0]);
   else if (starts(name, "air.convert.s.i32.f.f32"))
      d = nir_f2i32(b, a[0]);
   else if (starts(name, "air.any."))
      d = nir_bany(b, a[0]);
   else if (starts(name, "air.all."))
      d = nir_ball(b, a[0]);
   else if (!strcmp(name, "air.discard_fragment")) {
      nir_demote(b);
      return;
   } else if (!starts(name, "air.")) {
      fail(c, "call to non-inlined function %.60s", name);
      return;
   } else {
      fail(c, "AIR intrinsic %s not supported yet", name);
      return;
   }
   set_def(c, inst, d);
}

/* With relaxed arithmetic, an optimizer can discard a self-comparison
 * or fold two less-than tests into inequality. Test the IEEE encoding
 * directly to preserve LLVM's unordered predicates on NaNs. */
static nir_def *
fp_unordered(nir_builder *b, nir_def *x, nir_def *y)
{
   const bool half = x->bit_size == 16;
   const unsigned magnitude = half ? 0x7fffu : 0x7fffffffu;
   const unsigned first_nan = half ? 0x7c01u : 0x7f800001u;
   return nir_ior(b, nir_uge_imm(b, nir_iand_imm(b, x, magnitude), first_nan),
                     nir_uge_imm(b, nir_iand_imm(b, y, magnitude), first_nan));
}

/* Keep LLVM's ordered and unordered NaN cases distinct. Exact comparisons
 * prevent NIR from replacing comparison/select with NaN-dropping min/max. */
static nir_def *
fcmp(nir_builder *b, LLVMRealPredicate p, nir_def *x, nir_def *y)
{
   const uint32_t previous_ctrl = b->fp_math_ctrl;
   b->fp_math_ctrl |= nir_fp_exact;
   nir_def *r;
   switch (p) {
   case LLVMRealOEQ: r = nir_feq(b, x, y); break;
   case LLVMRealUEQ:
   case LLVMRealONE:
      r = nir_ior(b, nir_feq(b, x, y), fp_unordered(b, x, y));
      if (p == LLVMRealONE)
         r = nir_inot(b, r);
      break;
   case LLVMRealUNE: r = nir_fneu(b, x, y); break;
   case LLVMRealOLT: r = nir_flt(b, x, y); break;
   case LLVMRealULT: r = nir_inot(b, nir_fge(b, x, y)); break;
   case LLVMRealOGT: r = nir_flt(b, y, x); break;
   case LLVMRealUGT: r = nir_inot(b, nir_fge(b, y, x)); break;
   case LLVMRealOLE: r = nir_fge(b, y, x); break;
   case LLVMRealULE: r = nir_inot(b, nir_flt(b, y, x)); break;
   case LLVMRealOGE: r = nir_fge(b, x, y); break;
   case LLVMRealUGE: r = nir_inot(b, nir_flt(b, x, y)); break;
   case LLVMRealORD: r = nir_inot(b, fp_unordered(b, x, y)); break;
   case LLVMRealUNO: r = fp_unordered(b, x, y); break;
   case LLVMRealPredicateTrue: r = nir_imm_true(b); break;
   case LLVMRealPredicateFalse: r = nir_imm_false(b); break;
   default: r = NULL; break;
   }
   b->fp_math_ctrl = previous_ctrl;
   return r;
}

static nir_def *
icmp(nir_builder *b, LLVMIntPredicate p, nir_def *x, nir_def *y)
{
   switch (p) {
   case LLVMIntEQ:  return nir_ieq(b, x, y);
   case LLVMIntNE:  return nir_ine(b, x, y);
   case LLVMIntSLT: return nir_ilt(b, x, y);
   case LLVMIntSGT: return nir_ilt(b, y, x);
   case LLVMIntSLE: return nir_ige(b, y, x);
   case LLVMIntSGE: return nir_ige(b, x, y);
   case LLVMIntULT: return nir_ult(b, x, y);
   case LLVMIntUGT: return nir_ult(b, y, x);
   case LLVMIntULE: return nir_uge(b, y, x);
   case LLVMIntUGE: return nir_uge(b, x, y);
   default:         return NULL;
   }
}

/* A pointer's 64-bit address (null is 0): only with 64-bit integers kept
 * (mf_air_keep_int64), where buffer addresses are real. NULL if this kind of
 * pointer has none. */
static nir_def *
ptr_address64(nir_builder *b, const struct aval *p)
{
   if (p && p->kind == AV_NULL_PTR)
      return nir_imm_int64(b, 0);
   if (p && p->kind == AV_PTR_SHARED)
      return nir_u2u64(b, p->offset);
   if (!p || (p->kind != AV_PTR_SSBO && p->kind != AV_PTR_UBO) || !g_keep_int64)
      return NULL;
   nir_def *zero = nir_imm_int(b, 0);
   nir_def *base = nir_load_ssbo_address(b, 1, 64, nir_imm_int(b, (int)p->res), zero);
   if (p->cand) {
      u_foreach_bit64(r, p->cand) {
         base = nir_bcsel(b, nir_ieq_imm(b, p->which, r),
                          nir_load_ssbo_address(b, 1, 64, nir_imm_int(b, (int)r), zero), base);
      }
   }
   nir_def *v = nir_iadd(b, base, nir_u2u64(b, p->offset));
   if (p->nn)
      v = nir_bcsel(b, p->nn, v, nir_imm_int64(b, 0));
   return v;
}

static void
emit_inst(struct ctx *c, LLVMValueRef inst, struct outputs *outs)
{
   nir_builder *b = &c->b;
   const LLVMOpcode op = LLVMGetInstructionOpcode(inst);
   c->info->instructions++;
   if (op == LLVMStore || op == LLVMAtomicRMW || op == LLVMAtomicCmpXchg) {
      /* only threadgroup (AIR address space 3) memory matters to sgmat_lazy: stores to
       * thread memory (ggml keeps its loaded matrices in arrays) and to device memory
       * leave the matrices in threadgroup memory as they were */
      LLVMValueRef ptr = LLVMGetOperand(inst, op == LLVMStore ? 1 : 0);
      LLVMTypeRef pt = ptr ? LLVMTypeOf(ptr) : NULL;
      const unsigned as = pt && LLVMGetTypeKind(pt) == LLVMPointerTypeKind ? LLVMGetPointerAddressSpace(pt) : 3;
      if (as != 0 && as != 1 && as != 2)
         c->shared_epoch++;
   } else if (op == LLVMFence)
      c->shared_epoch++;
   else if (op == LLVMCall) {
      size_t nl;
      const char *cn = LLVMGetValueName2(LLVMGetCalledValue(inst), &nl);
      if (!cn || !(starts(cn, "air.simdgroup_matrix_8x8_") || starts(cn, "air.simdgroup.barrier") ||
                   starts(cn, "llvm.lifetime.") || starts(cn, "air.fma.") || starts(cn, "air.convert.")))
         c->shared_epoch++;
   }
#define OPD(i) getd(c, LLVMGetOperand(inst, i))
   switch (op) {
   case LLVMFAdd: set_def(c, inst, nir_fadd(b, OPD(0), OPD(1))); break;
   case LLVMFSub: set_def(c, inst, nir_fsub(b, OPD(0), OPD(1))); break;
   case LLVMFMul: set_def(c, inst, nir_fmul(b, OPD(0), OPD(1))); break;
   case LLVMFDiv: set_def(c, inst, nir_fdiv(b, OPD(0), OPD(1))); break;
   case LLVMFNeg: set_def(c, inst, nir_fneg(b, OPD(0))); break;
   case LLVMAdd:  set_def(c, inst, nir_iadd(b, OPD(0), OPD(1))); break;
   case LLVMSub:  set_def(c, inst, nir_isub(b, OPD(0), OPD(1))); break;
   case LLVMMul:  set_def(c, inst, nir_imul(b, OPD(0), OPD(1))); break;
   case LLVMAnd:  set_def(c, inst, nir_iand(b, OPD(0), OPD(1))); break;
   case LLVMOr:   set_def(c, inst, nir_ior(b, OPD(0), OPD(1))); break;
   case LLVMXor:  set_def(c, inst, nir_ixor(b, OPD(0), OPD(1))); break;
   case LLVMShl:  set_def(c, inst, nir_ishl(b, OPD(0), shift_count(b, OPD(1)))); break;
   case LLVMLShr: set_def(c, inst, nir_ushr(b, OPD(0), shift_count(b, OPD(1)))); break;
   case LLVMAShr: set_def(c, inst, nir_ishr(b, OPD(0), shift_count(b, OPD(1)))); break;
   case LLVMSIToFP:
   case LLVMUIToFP:
   case LLVMFPToSI:
   case LLVMFPToUI: {
      nir_def *s = OPD(0);
      const char k = op == LLVMSIToFP ? 's' : op == LLVMUIToFP ? 'u' : 'f';
      const char dk = op == LLVMFPToSI ? 's' : op == LLVMFPToUI ? 'u' : 'f';
      if (s)
         set_def(c, inst, convert(b, s, k, dk, result_bits(LLVMTypeOf(inst))));
      break;
   }
   case LLVMUDiv: set_def(c, inst, nir_udiv(b, OPD(0), OPD(1))); break;
   case LLVMSDiv: set_def(c, inst, nir_idiv(b, OPD(0), OPD(1))); break;
   case LLVMURem: set_def(c, inst, nir_umod(b, OPD(0), OPD(1))); break;
   case LLVMSRem: set_def(c, inst, nir_irem(b, OPD(0), OPD(1))); break;
   case LLVMFRem: set_def(c, inst, nir_frem(b, OPD(0), OPD(1))); break;
   case LLVMFPExt:
   case LLVMFPTrunc: {
      unsigned n, bits; bool f;
      type_shape(LLVMTypeOf(inst), &n, &bits, &f);
      set_def(c, inst, bits == 16 ? nir_f2f16(b, OPD(0)) : nir_f2f32(b, OPD(0)));
      break;
   }
   case LLVMZExt:
   case LLVMSExt:
   case LLVMTrunc: {
      unsigned n, bits; bool f;
      type_shape(LLVMTypeOf(inst), &n, &bits, &f);
      nir_def *s = OPD(0);
      if (!s)
         break;
      if (s->bit_size == 1)
         set_def(c, inst, op == LLVMSExt ? nir_ineg(b, nir_b2iN(b, s, bits)) : nir_b2iN(b, s, bits));
      else if (bits == 1)
         set_def(c, inst, nir_ine_imm(b, nir_iand_imm(b, s, 1), 0));
      else
         set_def(c, inst, op == LLVMSExt ? nir_i2iN(b, s, bits) : nir_u2uN(b, s, bits));
      break;
   }
   case LLVMPtrToInt: {
      /* a pointer's address as an integer (alignment checks, pointer differences): with
       * 64-bit addresses (mf_air_keep_int64), the buffer's base address plus the offset */
      struct aval *p = get(c, LLVMGetOperand(inst, 0));
      LLVMTypeRef dt = LLVMTypeOf(inst);
      if (c->failed)
         break;
      if (LLVMGetTypeKind(dt) != LLVMIntegerTypeKind) {
         fail(c, "ptrtoint to a vector");
         break;
      }
      const unsigned bits = LLVMGetIntTypeWidth(dt);
      nir_def *v = ptr_address64(b, p);
      if (!v) {
         fail(c, "ptrtoint of a %s pointer", p ? aval_kind_name(p) : "unknown");
         break;
      }
      set_def(c, inst, bits == 1 ? nir_ine_imm(b, v, 0) : nir_u2uN(b, v, bits));
      break;
   }
   case LLVMIntToPtr: {
      /* back from an integer address (ptrtoint, then arithmetic): the same
       * buffer as the pointer it came from, moved by the integer difference */
      LLVMValueRef from = int_ptr_source(inst);
      struct aval *p = from ? get(c, from) : NULL;
      nir_def *v = OPD(0);
      if (c->failed)
         break;
      if (!p || !is_mem_ptr(p) || p->kind == AV_PTR_PRIV) {
         fail(c, "inttoptr of an integer that is not a buffer or threadgroup address");
         break;
      }
      nir_def *a = ptr_address64(b, p);
      if (!a) {
         fail(c, "inttoptr of a %s pointer", aval_kind_name(p));
         break;
      }
      struct aval *r = new_val(c, inst, p->kind);
      *r = *p;
      r->offset = nir_iadd(b, p->offset, nir_u2u32(b, nir_isub(b, nir_u2u64(b, v), a)));
      break;
   }
   case LLVMBitCast: {
      LLVMTypeRef st = LLVMTypeOf(LLVMGetOperand(inst, 0)), dt = LLVMTypeOf(inst);
      if (LLVMGetTypeKind(st) == LLVMPointerTypeKind && LLVMGetTypeKind(dt) == LLVMPointerTypeKind) {
         struct aval *src = get(c, LLVMGetOperand(inst, 0));
         if (src) {
            struct aval *r = new_val(c, inst, src->kind);
            *r = *src;
         }
         break;
      }
      nir_def *x = OPD(0);
      if (c->failed)
         break;
      /* a value bitcast that changes the vector shape (e.g. <2 x float> ->
       * <4 x half>, a packed half4 passed as float2) repacks the bits;
       * same-shape casts (float <-> int) need no instruction */
      unsigned sn, sbits, dn, dbits;
      bool sf, df;
      if (LLVMGetTypeKind(st) != LLVMPointerTypeKind && LLVMGetTypeKind(dt) != LLVMPointerTypeKind &&
          type_shape(st, &sn, &sbits, &sf) && type_shape(dt, &dn, &dbits, &df) &&
          (x->num_components != dn || x->bit_size != dbits)) {
         /* 64-bit integers are narrowed to 32 bits (type_shape): their bit
          * pattern is not there to reinterpret */
         if (x->num_components * x->bit_size != dn * dbits || raw_bits(st) != x->num_components * x->bit_size ||
             raw_bits(dt) != dn * dbits) {
            fail(c, "bitcast between %u x %u-bit and %u x %u-bit values", x->num_components, x->bit_size, dn, dbits);
            break;
         }
         x = nir_bitcast_vector(b, x, dbits);
      }
      set_def(c, inst, x);
      break;
   }
   case LLVMFCmp: set_def(c, inst, fcmp(b, LLVMGetFCmpPredicate(inst), OPD(0), OPD(1))); break;
   case LLVMICmp: {
      struct aval *a0 = get(c, LLVMGetOperand(inst, 0));
      struct aval *a1 = get(c, LLVMGetOperand(inst, 1));
      if (c->failed)
         break;
      if (g_keep_int64 && a0 && a1 &&
          (a0->kind == AV_PTR_SSBO || a0->kind == AV_PTR_UBO || a1->kind == AV_PTR_SSBO || a1->kind == AV_PTR_UBO)) {
         /* with real addresses, two buffer slots can hold the same memory
          * (llama.cpp binds src0 again for "no mask" and tests src1 != src0) */
         nir_def *p0 = ptr_address64(b, a0), *p1 = ptr_address64(b, a1);
         if (p0 && p1) {
            set_def(c, inst, icmp(b, LLVMGetICmpPredicate(inst), p0, p1));
            break;
         }
      }
      if (a0 && a1 && a0->kind == AV_PTR_SSBO && a1->kind == AV_PTR_SSBO && (a0->cand || a1->cand)) {
         const LLVMIntPredicate pred = LLVMGetICmpPredicate(inst);
         if (pred != LLVMIntEQ && pred != LLVMIntNE) {
            fail(c, "comparison of pointers into one of several buffers");
            break;
         }
         nir_def *nn0 = ptr_nn(b, a0), *nn1 = ptr_nn(b, a1);
         nir_def *same = nir_iand(b, nir_ieq(b, ptr_which(b, a0), ptr_which(b, a1)), nir_ieq(b, a0->offset, a1->offset));
         nir_def *eq = nir_bcsel(b, nir_iand(b, nn0, nn1), same, nir_inot(b, nir_ior(b, nn0, nn1)));
         set_def(c, inst, pred == LLVMIntEQ ? eq : nir_inot(b, eq));
         break;
      }
      if (a0 && a1 && ((is_mem_ptr(a0) && a0->nn) || (is_mem_ptr(a1) && a1->nn))) {
         /* a pointer that may be null against another (or null) pointer */
         const LLVMIntPredicate pred = LLVMGetICmpPredicate(inst);
         if ((pred != LLVMIntEQ && pred != LLVMIntNE) || (!is_mem_ptr(a0) && a0->kind != AV_NULL_PTR) ||
             (!is_mem_ptr(a1) && a1->kind != AV_NULL_PTR)) {
            fail(c, "comparison of a pointer that may be null");
            break;
         }
         nir_def *nn0 = ptr_nn(b, a0), *nn1 = ptr_nn(b, a1);
         nir_def *both_null = nir_inot(b, nir_ior(b, nn0, nn1));
         nir_def *eq = both_null;
         if (is_mem_ptr(a0) && is_mem_ptr(a1) && a0->kind == a1->kind && a0->res == a1->res && a0->priv == a1->priv)
            eq = nir_ior(b, both_null, nir_iand(b, nir_iand(b, nn0, nn1), nir_ieq(b, a0->offset, a1->offset)));
         set_def(c, inst, pred == LLVMIntEQ ? eq : nir_inot(b, eq));
         break;
      }
      if (a0 && a1 && is_mem_ptr(a0) && is_mem_ptr(a1) && a0->kind == a1->kind && a0->res == a1->res &&
          a0->priv == a1->priv) {
         /* pointers into the same buffer: compare the offsets */
         set_def(c, inst, icmp(b, LLVMGetICmpPredicate(inst), a0->offset, a1->offset));
         break;
      }
      if (a0 && a1 && (a0->kind != AV_VALUE || a1->kind != AV_VALUE)) {
         LLVMIntPredicate pred = LLVMGetICmpPredicate(inst);
         bool n0 = (a0->kind == AV_NULL_PTR) || (a0->kind == AV_TEXTURE && a0->res == ~0u);
         bool n1 = (a1->kind == AV_NULL_PTR) || (a1->kind == AV_TEXTURE && a1->res == ~0u);
         bool eq = (n0 && n1) || (!n0 && !n1 && a0->kind == a1->kind && a0->res == a1->res);
         set_def(c, inst, nir_imm_bool(b, pred == LLVMIntEQ ? eq : !eq));
         break;
      }
      set_def(c, inst, icmp(b, LLVMGetICmpPredicate(inst), OPD(0), OPD(1)));
      break;
   }
   case LLVMAlloca: {
      LLVMValueRef cnt = LLVMGetOperand(inst, 0);
      uint64_t size = ty_size(c, LLVMGetAllocatedType(inst));
      if (!LLVMIsAConstantInt(cnt)) {
         fail(c, "alloca with a run-time size");
         break;
      }
      size *= LLVMConstIntGetZExtValue(cnt);
      const unsigned words = (unsigned)((size + 3) / 4);
      if (!words || words > 4096) {
         fail(c, "alloca of %llu bytes", (unsigned long long)size);
         break;
      }
      struct hash_entry *ge = c->alloca_group ? _mesa_hash_table_search(c->alloca_group, inst) : NULL;
      if (ge) {
         /* one of several allocas a pointer select/phi chooses between: their shared variable */
         struct alloca_group *g = ge->data, *gr = group_find(g);
         if (!gr->var) {
            const unsigned gw = (unsigned)((gr->total + 3) / 4);
            if (gw > 4096) {
               fail(c, "thread arrays of %llu bytes together", (unsigned long long)gr->total);
               break;
            }
            nir_cursor saved = b->cursor;
            gr->var = nir_local_variable_create(b->impl, glsl_array_type(glsl_uint_type(), gw, 4), "priv");
            b->cursor = saved;
         }
         if (has_sgmat(LLVMGetAllocatedType(inst))) {
            fail(c, "simdgroup matrices in thread memory that a pointer select also reaches from another array");
            break;
         }
         struct aval *r = new_val(c, inst, AV_PTR_PRIV);
         r->priv = gr->var;
         r->res = 0;
         r->offset = nir_imm_int(b, (int)g->off);
         c->has_priv = true;
         break;
      }
      nir_variable *var = nir_local_variable_create(b->impl, glsl_array_type(glsl_uint_type(), words, 4),
                                                    "priv");
      unsigned esz = 0;
      if (sgmat_pure(LLVMGetAllocatedType(inst), &esz)) {
         if (!c->sgmat_priv)
            c->sgmat_priv = _mesa_pointer_hash_table_create(NULL);
         _mesa_hash_table_insert(c->sgmat_priv, var, (void *)(uintptr_t)esz);
      }
      struct aval *r = new_val(c, inst, AV_PTR_PRIV);
      r->priv = var;
      r->res = 0;
      r->offset = nir_imm_int(b, 0);
      c->has_priv = true;
      break;
   }
   case LLVMSelect: {
      LLVMValueRef cv = LLVMGetOperand(inst, 0);
      if (LLVMGetTypeKind(LLVMTypeOf(inst)) == LLVMPointerTypeKind && !LLVMIsAConstantInt(cv)) {
         struct aval *x = get(c, LLVMGetOperand(inst, 1)), *y = get(c, LLVMGetOperand(inst, 2));
         nir_def *cond = OPD(0);
         if (c->failed)
            break;
         const bool xn = x->kind == AV_NULL_PTR, yn = y->kind == AV_NULL_PTR;
         if (xn && yn) {
            /* e.g. two absent (function-constant) buffer arguments */
            new_val(c, inst, AV_NULL_PTR)->res = ~0u;
            break;
         }
         const uint64_t many = xn || yn || (!x->cand && !y->cand && x->res == y->res) || !ptr_cand(x) || !ptr_cand(y)
                                  ? 0 : ptr_cand(x) | ptr_cand(y);
         if ((!is_mem_ptr(x) && !xn) || (!is_mem_ptr(y) && !yn) || util_bitcount64(many) > MAX_CAND ||
             (!xn && !yn && !many && (x->kind != y->kind || x->res != y->res || x->priv != y->priv))) {
            fail(c, "select between pointers into different buffers (%s %d, %s %d)", aval_kind_name(x),
                 (int)x->res, aval_kind_name(y), (int)y->res);
            break;
         }
         const struct aval *k = xn ? y : x;
         struct aval *r = new_val(c, inst, k->kind);
         r->res = k->res;
         r->priv = k->priv;
         r->cand = many ? many : k->cand;   /* with a null side: the other side's buffers */
         r->which = many ? nir_bcsel(b, cond, ptr_which(b, x), ptr_which(b, y)) : k->which;
         r->offset = nir_bcsel(b, cond, xn ? nir_imm_int(b, 0) : x->offset, yn ? nir_imm_int(b, 0) : y->offset);
         if (xn || yn || x->nn || y->nn)
            r->nn = nir_bcsel(b, cond, ptr_nn(b, x), ptr_nn(b, y));
         break;
      }
      if (LLVMIsAConstantInt(cv)) {
         struct aval *chosen = get(c, LLVMGetOperand(inst, LLVMConstIntGetZExtValue(cv) ? 1 : 2));
         if (chosen && chosen->kind != AV_VALUE) {
            struct aval *r = new_val(c, inst, chosen->kind);
            *r = *chosen;
            break;
         }
      }
      nir_def *cond = OPD(0), *x = OPD(1), *y = OPD(2);
      if (c->failed)
         break;
      set_def(c, inst, nir_bcsel(b, cond, x, y));
      break;
   }
   case LLVMExtractElement: {
      nir_def *v = OPD(0);
      LLVMValueRef idx = LLVMGetOperand(inst, 1);
      if (c->failed)
         break;
      if (LLVMIsAConstantInt(idx) && LLVMConstIntGetZExtValue(idx) >= v->num_components) {
         /* a simdgroup matrix's elements past the thread's own two (see emit_sgmat_call) */
         set_def(c, inst, nir_undef(b, 1, v->bit_size));
         break;
      }
      set_def(c, inst, LLVMIsAConstantInt(idx)
                          ? nir_channel(b, v, (unsigned)LLVMConstIntGetZExtValue(idx))
                          : nir_vector_extract(b, v, nir_u2u32(b, getd(c, idx))));
      break;
   }
   case LLVMInsertElement: {
      nir_def *v = OPD(0), *s = OPD(1);
      LLVMValueRef idx = LLVMGetOperand(inst, 2);
      if (c->failed)
         break;
      /* dynamic index: a select per component (an out-of-range index is
       * poison in LLVM; the vector is left unchanged) */
      if (LLVMIsAConstantInt(idx) && LLVMConstIntGetZExtValue(idx) >= v->num_components) {
         set_def(c, inst, v);   /* past a simdgroup matrix's thread elements */
         break;
      }
      set_def(c, inst, LLVMIsAConstantInt(idx)
                          ? nir_vector_insert_imm(b, v, s, (unsigned)LLVMConstIntGetZExtValue(idx))
                          : nir_vector_insert(b, v, s, nir_u2u32(b, getd(c, idx))));
      break;
   }
   case LLVMShuffleVector: {
      nir_def *x = OPD(0), *y = OPD(1);
      if (c->failed)
         break;
      unsigned n = LLVMGetNumMaskElements(inst), rn, rbits;
      bool rf;
      /* a simdgroup matrix result keeps only the thread's two elements */
      if (type_shape(LLVMTypeOf(inst), &rn, &rbits, &rf) && rn < n)
         n = rn;
      const unsigned xl = LLVMGetVectorSize(LLVMTypeOf(LLVMGetOperand(inst, 0)));
      nir_def *comps[16];
      for (unsigned i = 0; i < n && i < 16; i++) {
         int m = LLVMGetMaskValue(inst, i);
         if (m == LLVMGetUndefMaskElem())
            comps[i] = nir_undef(b, 1, x->bit_size);
         else if ((unsigned)m < xl)
            comps[i] = (unsigned)m < x->num_components ? nir_channel(b, x, m) : nir_undef(b, 1, x->bit_size);
         else
            comps[i] = (unsigned)m - xl < y->num_components ? nir_channel(b, y, m - xl) : nir_undef(b, 1, y->bit_size);
      }
      set_def(c, inst, n == 1 ? comps[0] : nir_vec(b, comps, n));
      break;
   }
   case LLVMExtractValue: {
      struct aval *agg = get(c, LLVMGetOperand(inst, 0));
      if (!agg || LLVMGetNumIndices(inst) != 1 || agg->kind != AV_AGG) {
         fail(c, "unsupported extractvalue");
         break;
      }
      unsigned i = LLVMGetIndices(inst)[0];
      if (i >= MAX_AGG) {
         fail(c, "extractvalue index %u too large", i);
         break;
      }
      set_def(c, inst, agg->m[i]);
      break;
   }
   case LLVMInsertValue: {
      LLVMValueRef base = LLVMGetOperand(inst, 0);
      LLVMTypeRef st = LLVMTypeOf(inst);
      /* AIR assembles a clip-distance array before inserting it as a single
       * member of the vertex result. Keep its scalar lanes together until I/O. */
      if (LLVMGetTypeKind(st) == LLVMArrayTypeKind && LLVMGetNumIndices(inst) == 1 &&
          LLVMGetTypeKind(LLVMGetElementType(st)) == LLVMFloatTypeKind && LLVMGetArrayLength(st) <= MAX_CLIP_DISTANCES) {
         unsigned n = LLVMGetArrayLength(st), i = LLVMGetIndices(inst)[0];
         nir_def *v = LLVMIsAUndefValue(base) || LLVMIsAPoisonValue(base) ? nir_undef(b, nir_round_up_components(n), 32) : OPD(0);
         nir_def *x = OPD(1);
         if (v && x)
            new_val(c, inst, AV_VALUE)->def = n == 1 ? x : nir_vector_insert_imm(b, v, x, i);
         break;
      }
      struct aval *r = new_val(c, inst, AV_AGG);
      if (LLVMGetTypeKind(st) != LLVMStructTypeKind || LLVMGetNumIndices(inst) < 1) {
         fail(c, "unsupported insertvalue");
         break;
      }
      r->nm = LLVMCountStructElementTypes(st);
      if (r->nm > MAX_AGG || LLVMGetIndices(inst)[0] >= MAX_AGG) {
         fail(c, "struct with %u members (max %u)", r->nm, MAX_AGG);
         break;
      }
      if (!LLVMIsAUndefValue(base) && !LLVMIsAPoisonValue(base)) {
         struct aval *ba = get(c, base);
         if (!ba || ba->kind != AV_AGG) {
            fail(c, "insertvalue into a non-aggregate");
            break;
         }
         memcpy(r->m, ba->m, sizeof(r->m));
      }
      if (LLVMGetNumIndices(inst) == 1)
         r->m[LLVMGetIndices(inst)[0]] = OPD(1);
      /* Multi-index insertvalue (e.g. padding array [2 x i8] at end of a
       * vertex output struct): preserve all other fields; field remains NULL
       * so any accidental extractvalue will fail cleanly. */
      break;
   }
   case LLVMGetElementPtr: {
      struct aval *p = get(c, LLVMGetOperand(inst, 0));
      if (p && p->kind == AV_NULL_PTR) {
         struct aval *r = new_val(c, inst, AV_NULL_PTR);
         r->res = ~0u;
         break;
      }
      if (!is_mem_ptr(p)) {
         fail(c, "getelementptr on a pointer that is not a buffer");
         break;
      }
      struct aval *r = new_val(c, inst, p->kind);
      r->res = p->res;
      r->priv = p->priv;
      r->nn = p->nn;
      r->cand = p->cand;
      r->which = p->which;
      nir_def *go = gep_offset(c, inst);
      struct hash_entry *se = p->kind == AV_PTR_PRIV && c->sgmat_priv
                                 ? _mesa_hash_table_search(c->sgmat_priv, p->priv) : NULL;
      if (se && !has_sgmat(LLVMGetGEPSourceElementType(inst))) {
         /* a byte (or element) step through matrices kept in thread memory: whole
          * matrices are 64 elements apart in LLVM's layout, 2 in this one */
         const unsigned esz = (unsigned)(uintptr_t)se->data;
         nir_def *whole = nir_udiv_imm(b, go, 64 * esz);
         go = nir_iadd(b, nir_imul_imm(b, whole, 2 * esz), nir_umod_imm(b, go, 64 * esz));
      }
      r->offset = nir_iadd(b, p->offset, go);
      break;
   }
   case LLVMLoad: {
      struct aval *p = get(c, LLVMGetOperand(inst, 0));
      unsigned n, bits;
      bool f;
      if (p && p->kind == AV_NULL_PTR && type_shape(LLVMTypeOf(inst), &n, &bits, &f) && bits >= 8) {
         set_def(c, inst, nir_imm_zero(b, n, bits));
         break;
      }
      if (p && p->kind == AV_NULL_PTR && LLVMGetTypeKind(LLVMTypeOf(inst)) == LLVMPointerTypeKind) {
         /* a pointer (e.g. a texture of an absent array_ref<texture> argument) read
          * through a null pointer: null, like any other load from it */
         new_val(c, inst, AV_NULL_PTR)->res = ~0u;
         break;
      }
      if (p && p->kind == AV_PTR_PRIV && LLVMGetTypeKind(LLVMTypeOf(inst)) == LLVMPointerTypeKind) {
         /* a buffer pointer kept in thread memory (see LLVMStore) */
         struct priv_ptrs *pp = priv_ptrs_of(c, p);
         if (pp->kind == AV_VALUE) {
            fail(c, "a pointer loaded from thread memory before any is stored there");
            break;
         }
         nir_def *w = load_ptr(c, p, 2, 32, 4);
         if (!w)
            break;
         struct aval *r = new_val(c, inst, pp->kind);
         r->offset = nir_channel(b, w, 0);
         nir_def *w1 = nir_channel(b, w, 1);
         const uint64_t cand = pp->cand;
         r->res = cand ? (unsigned)__builtin_ctzll(cand) : 0;
         if (cand & (cand - 1)) {
            if (pp->kind != AV_PTR_SSBO) {
               fail(c, "a pointer into one of several constant buffers kept in thread memory");
               break;
            }
            r->cand = cand;
            r->which = nir_iand_imm(b, w1, PRIV_PTR_NOT_NULL - 1);
         }
         if (pp->nn)
            r->nn = nir_ine_imm(b, nir_iand_imm(b, w1, PRIV_PTR_NOT_NULL), 0);
         break;
      }
      if (!is_mem_ptr(p) || !type_shape(LLVMTypeOf(inst), &n, &bits, &f) || bits < 8) {
         fail(c, "load from an unsupported pointer or of an unsupported type");
         break;
      }
      if (bits == 64) {
         nir_def *q[16];
         for (unsigned i = 0; i < n && i < 16; i++) {
            struct aval e = *p;
            e.offset = nir_iadd_imm(b, p->offset, 8 * i);
            nir_def *w = load_ptr(c, &e, 2, 32, 4);
            if (!w)
               break;
            q[i] = nir_pack_64_2x32_split(b, nir_channel(b, w, 0), nir_channel(b, w, 1));
         }
         if (!c->failed)
            set_def(c, inst, n == 1 ? q[0] : nir_vec(b, q, n));
         break;
      }
      set_def(c, inst, load_ptr(c, p, n, bits, LLVMGetAlignment(inst)));
      break;
   }
   case LLVMStore: {
      struct aval *pv = get(c, LLVMGetOperand(inst, 0));
      struct aval *pd = get(c, LLVMGetOperand(inst, 1));
      if (pv && pd && pd->kind == AV_PTR_PRIV && pv->kind == AV_NULL_PTR &&
          LLVMGetTypeKind(LLVMTypeOf(LLVMGetOperand(inst, 0))) == LLVMPointerTypeKind) {
         /* a null pointer kept in thread memory: loads through it read 0 */
         priv_ptrs_of(c, pd)->nn = true;
         store_ptr(c, pd, nir_imm_ivec2(b, 0, 0), 4);
         break;
      }
      if (pv && pd && pd->kind == AV_PTR_PRIV && is_mem_ptr(pv)) {
         /* a buffer pointer kept in thread memory: its offset and buffer number */
         if (pv->kind == AV_PTR_PRIV) {
            fail(c, "a pointer to thread memory stored in thread memory");
            break;
         }
         struct priv_ptrs *pp = priv_ptrs_of(c, pd);
         if (pp->kind != AV_VALUE && pp->kind != pv->kind) {
            fail(c, "pointers into %s and %s memory stored in one thread memory array",
                 aval_kind_name(&(struct aval){.kind = pp->kind}), aval_kind_name(pv));
            break;
         }
         if (pv->kind == AV_PTR_UBO && pv->cand) {
            fail(c, "a pointer into one of several constant buffers stored in thread memory");
            break;
         }
         pp->kind = pv->kind;
         pp->cand |= pv->kind == AV_PTR_SHARED ? 0 : pv->cand ? pv->cand : 1ull << (pv->res & 63);
         nir_def *w1 = nir_ior_imm(b, ptr_which(b, pv), PRIV_PTR_NOT_NULL);
         if (pv->nn) {
            pp->nn = true;
            w1 = nir_bcsel(b, pv->nn, w1, nir_imm_int(b, 0));
         }
         store_ptr(c, pd, nir_vec2(b, pv->offset, w1), 4);
         break;
      }
      nir_def *val = getd(c, LLVMGetOperand(inst, 0));
      struct aval *p = get(c, LLVMGetOperand(inst, 1));
      if (c->failed)
         break;
      if (p && p->kind == AV_NULL_PTR)
         break;
      if (!p || (p->kind != AV_PTR_SSBO && p->kind != AV_PTR_SHARED && p->kind != AV_PTR_PRIV) ||
          !val || val->bit_size < 8) {
         fail(c, "store to an unsupported pointer or type");
         break;
      }
      if (val->bit_size == 64) {
         for (unsigned i = 0; i < val->num_components && !c->failed; i++) {
            struct aval e = *p;
            nir_def *q = nir_channel(b, val, i);
            e.offset = nir_iadd_imm(b, p->offset, 8 * i);
            store_ptr(c, &e, nir_vec2(b, nir_unpack_64_2x32_split_x(b, q), nir_unpack_64_2x32_split_y(b, q)), 4);
         }
         break;
      }
      store_ptr(c, p, val, LLVMGetAlignment(inst));
      break;
   }
   case LLVMCall:
      emit_call(c, inst);
      break;
   case LLVMRet: {
      if (LLVMGetNumOperands(inst) == 0)
         break;
      LLVMValueRef rv = LLVMGetOperand(inst, 0);
      if (outs->n == 1 && LLVMGetTypeKind(LLVMTypeOf(rv)) != LLVMStructTypeKind) {
         nir_def *d = getd(c, rv);
         io_store(c, outs->var[0], d);
         break;
      }
      struct aval *r = get(c, rv);
      if (!r || r->kind != AV_AGG || r->nm < outs->n) {
         fail(c, "unsupported return value");
         break;
      }
      for (unsigned i = 0; i < outs->n; i++)
         if (r->m[i])
            io_store(c, outs->var[i], r->m[i]);
      break;
   }
   case LLVMFreeze: {
      struct aval *src = get(c, LLVMGetOperand(inst, 0));
      if (src) {
         struct aval *r = new_val(c, inst, src->kind);
         *r = *src;
      }
      break;
   }
   default:
      fail(c, "LLVM instruction opcode %d not supported yet", (int)op);
      break;
   }
#undef OPD
}

/* ---- control flow -----------------------------------------------------------
 *
 * Multi-block functions are emitted as unstructured NIR (one nir_block per
 * LLVM block, nir_goto / nir_goto_if for terminators) and then structurised
 * by nir_lower_goto_ifs, the same route spirv_to_nir takes for OpenCL
 * kernels. LLVM phis become function_temp variables: a load at the top of the
 * block, a store at the end of every predecessor (after its end_nop, before
 * the jump); nir_lower_vars_to_ssa turns them back into NIR phis. Blocks are
 * emitted in reverse post-order so every LLVM definition is translated before
 * its (dominated) uses. Switches are removed beforehand by LLVM's lower-switch.
 */

static unsigned
llvm_rpo(LLVMValueRef fn, LLVMBasicBlockRef *out, unsigned max, void *mem_ctx)
{
   struct hash_table *seen = _mesa_pointer_hash_table_create(mem_ctx);
   struct frame { LLVMBasicBlockRef bb; unsigned next; } *stack =
      ralloc_array(mem_ctx, struct frame, max + 1);
   LLVMBasicBlockRef *post = ralloc_array(mem_ctx, LLVMBasicBlockRef, max);
   unsigned sp = 0, np = 0;
   LLVMBasicBlockRef entry = LLVMGetEntryBasicBlock(fn);
   _mesa_hash_table_insert(seen, entry, entry);
   stack[sp++] = (struct frame){ entry, 0 };
   while (sp) {
      struct frame *f = &stack[sp - 1];
      LLVMValueRef term = LLVMGetBasicBlockTerminator(f->bb);
      unsigned ns = term ? LLVMGetNumSuccessors(term) : 0;
      if (f->next < ns) {
         LLVMBasicBlockRef s = LLVMGetSuccessor(term, f->next++);
         if (!_mesa_hash_table_search(seen, s) && sp <= max) {
            _mesa_hash_table_insert(seen, s, s);
            stack[sp++] = (struct frame){ s, 0 };
         }
      } else {
         post[np++] = f->bb;
         sp--;
      }
   }
   for (unsigned i = 0; i < np; i++)
      out[i] = post[np - 1 - i];
   _mesa_hash_table_destroy(seen, NULL);
   return np;
}

static struct ablock *
ablock(struct ctx *c, LLVMBasicBlockRef bb)
{
   struct hash_entry *he = _mesa_hash_table_search(c->blocks, bb);
   return he ? he->data : NULL;
}

static void
emit_cfg(struct ctx *c, LLVMValueRef fn, struct outputs *outs)
{
   nir_builder *b = &c->b;
   nir_function_impl *impl = b->impl;
   const unsigned nbb = LLVMCountBasicBlocks(fn);
   const bool multi = nbb > 1;
   LLVMBasicBlockRef *order = ralloc_array(c->vals, LLVMBasicBlockRef, nbb);
   const unsigned norder = llvm_rpo(fn, order, nbb, c->vals);
   c->blocks = _mesa_pointer_hash_table_create(c->vals);
   util_dynarray_init(&c->phis, c->vals);
   util_dynarray_init(&c->aggphis, c->vals);

   if (multi)
      impl->structured = false;
   for (unsigned i = 0; i < norder; i++) {
      struct ablock *ab = rzalloc(c->vals, struct ablock);
      if (i == 0) {
         ab->block = nir_start_block(impl);
      } else {
         ab->block = nir_block_create(b->impl);
         exec_list_push_tail(&impl->body, &ab->block->cf_node.node);
         ab->block->cf_node.parent = &impl->cf_node;
      }
      _mesa_hash_table_insert(c->blocks, order[i], ab);
   }
   if (multi)
      c->info->blocks = norder;

   for (unsigned i = 0; i < norder && !c->failed; i++) {
      LLVMBasicBlockRef bb = order[i];
      struct ablock *ab = ablock(c, bb);
      b->cursor = nir_after_block(ab->block);
      LLVMValueRef term = LLVMGetBasicBlockTerminator(bb);
      for (LLVMValueRef inst = LLVMGetFirstInstruction(bb); inst && inst != term && !c->failed;
           inst = LLVMGetNextInstruction(inst)) {
         if (LLVMGetInstructionOpcode(inst) == LLVMPHI &&
             LLVMGetTypeKind(LLVMTypeOf(inst)) == LLVMPointerTypeKind) {
            /* pointer phi: all incoming pointers derive from the same buffer
             * (checked), so the phi is over the byte offset */
            struct aval root;
            if (ptr_root_all_null(c, inst)) {
               /* every incoming pointer is null (absent function-constant arguments) */
               new_val(c, inst, AV_NULL_PTR)->res = ~0u;
               continue;
            }
            uint64_t many = 0;
            if (!ptr_root_of(c, inst, &root)) {
               if (!(many = ptr_cand_of(c, inst))) {
                  fail(c, "phi of pointers into different (or unknown) buffers");
                  break;
               }
               memset(&root, 0, sizeof(root));
               root.kind = AV_PTR_SSBO;
               root.res = (unsigned)u_bit_scan64(&(uint64_t){ many });
            }
            nir_variable *v = nir_local_variable_create(impl, glsl_uint_type(), "pphi");
            nir_variable *nnv = ptr_may_null(c, inst)
                                   ? nir_local_variable_create(impl, glsl_bool_type(), "pphi_nn") : NULL;
            nir_variable *wv = many ? nir_local_variable_create(impl, glsl_uint_type(), "pphi_which") : NULL;
            util_dynarray_append(&c->phis, ((struct phi_var){ .phi = inst, .var = v, .which = wv, .nn = nnv }));
            struct aval *a = new_val(c, inst, root.kind);
            a->res = root.res;
            a->priv = root.priv;
            a->offset = nir_load_var(b, v);
            a->cand = many;
            if (wv)
               a->which = nir_load_var(b, wv);
            if (nnv)
               a->nn = nir_load_var(b, nnv);
            c->info->phis++;
            continue;
         }
         if (LLVMGetInstructionOpcode(inst) == LLVMPHI &&
             LLVMGetTypeKind(LLVMTypeOf(inst)) == LLVMStructTypeKind) {
            /* struct phi (e.g. a texture sample's { value, status }): one
             * temporary per member */
            LLVMTypeRef st = LLVMTypeOf(inst);
            const unsigned nm = LLVMCountStructElementTypes(st);
            if (nm > MAX_AGG) {
               fail(c, "phi of a struct with %u members", nm);
               break;
            }
            struct aval *a = new_val(c, inst, AV_AGG);
            a->nm = nm;
            nir_variable **vars = ralloc_array(c->vals, nir_variable *, nm);
            for (unsigned m = 0; m < nm && !c->failed; m++) {
               const struct glsl_type *t = glsl_for_any(LLVMStructGetTypeAtIndex(st, m));
               if (!t) {
                  char *ts = LLVMPrintTypeToString(st);
                  fail(c, "phi of type %.80s not supported yet", ts);
                  LLVMDisposeMessage(ts);
                  break;
               }
               vars[m] = nir_local_variable_create(impl, t, "sphi");
               a->m[m] = nir_load_var(b, vars[m]);
            }
            util_dynarray_append(&c->aggphis, ((struct phi_var){ inst, vars }));
            c->info->phis++;
            continue;
         }
         if (LLVMGetInstructionOpcode(inst) == LLVMPHI) {
            const struct glsl_type *t = glsl_for_any(LLVMTypeOf(inst));
            if (!t) {
               char *ts = LLVMPrintTypeToString(LLVMTypeOf(inst));
               fail(c, "phi of type %.80s not supported yet", ts);
               LLVMDisposeMessage(ts);
               break;
            }
            nir_variable *v = nir_local_variable_create(impl, t, "phi");
            util_dynarray_append(&c->phis, ((struct phi_var){ inst, v }));
            set_def(c, inst, nir_load_var(b, v));
            c->info->phis++;
            continue;
         }
         emit_inst(c, inst, outs);
      }
      if (c->failed || !term)
         break;
      if (multi)
         ab->end_nop = &nir_nop(b)->instr;
      const LLVMOpcode op = LLVMGetInstructionOpcode(term);
      switch (op) {
      case LLVMRet:
         emit_inst(c, term, outs);
         if (multi)
            nir_goto(b, impl->end_block);
         break;
      case LLVMUnreachable:
         if (multi)
            nir_goto(b, impl->end_block);
         break;
      case LLVMUncondBr:
      case LLVMCondBr: {
         if (!multi) {
            fail(c, "internal: branch in a single-block function");
            break;
         }
         struct ablock *t = ablock(c, LLVMGetSuccessor(term, 0));
         if (!LLVMIsConditional(term)) {
            nir_goto(b, t->block);
            break;
         }
         struct ablock *e = ablock(c, LLVMGetSuccessor(term, 1));
         nir_def *cond = getd(c, LLVMGetCondition(term));
         if (c->failed)
            break;
         if (t == e)
            nir_goto(b, t->block);
         else
            nir_goto_if(b, t->block, cond, e->block);
         break;
      }
      default:
         fail(c, "terminator opcode %d not supported yet", (int)op);
         break;
      }
   }

   /* phi stores at the end of each predecessor */
   util_dynarray_foreach(&c->phis, struct phi_var, pv) {
      if (c->failed)
         break;
      LLVMValueRef phi = pv->phi;
      nir_variable *v = pv->var;
      for (unsigned i = 0, n = LLVMCountIncoming(phi); i < n && !c->failed; i++) {
         struct ablock *pab = ablock(c, LLVMGetIncomingBlock(phi, i));
         if (!pab || !pab->end_nop)
            continue; /* unreachable predecessor */
         b->cursor = nir_after_instr(pab->end_nop);
         if (LLVMGetTypeKind(LLVMTypeOf(phi)) == LLVMPointerTypeKind) {
            struct aval *pa = get(c, LLVMGetIncomingValue(phi, i));
            struct aval *self = get(c, phi);
            if (!pa)
               break;
            if (pa->kind == AV_NULL_PTR) {
               nir_store_var(b, v, nir_imm_int(b, 0), 1);
               if (pv->which)
                  nir_store_var(b, pv->which, nir_imm_int(b, self->res), 1);
               if (pv->nn)
                  nir_store_var(b, pv->nn, nir_imm_false(b), 1);
               continue;
            }
            if (self->cand ? !ptr_cand(pa) || (ptr_cand(pa) & ~self->cand)
                           : !is_mem_ptr(pa) || pa->kind != self->kind || pa->res != self->res || pa->cand ||
                                pa->priv != self->priv) {
               fail(c, "phi of pointers into different buffers");
               break;
            }
            if (pa->nn && !pv->nn) {
               fail(c, "phi of a pointer that may be null, not seen as such");
               break;
            }
            nir_store_var(b, v, pa->offset, 1);
            if (pv->which)
               nir_store_var(b, pv->which, ptr_which(b, pa), 1);
            if (pv->nn)
               nir_store_var(b, pv->nn, ptr_nn(b, pa), 1);
            continue;
         }
         nir_def *d = getd(c, LLVMGetIncomingValue(phi, i));
         if (d)
            nir_store_var(b, v, d, nir_component_mask(d->num_components));
      }
   }

   /* struct phis: member stores */
   util_dynarray_foreach(&c->aggphis, struct phi_var, pv) {
      if (c->failed)
         break;
      LLVMValueRef phi = pv->phi;
      nir_variable **vars = pv->var;
      const unsigned nm = LLVMCountStructElementTypes(LLVMTypeOf(phi));
      for (unsigned i = 0, n = LLVMCountIncoming(phi); i < n && !c->failed; i++) {
         struct ablock *pab = ablock(c, LLVMGetIncomingBlock(phi, i));
         if (!pab || !pab->end_nop)
            continue;
         LLVMValueRef iv = LLVMGetIncomingValue(phi, i);
         if (LLVMIsAUndefValue(iv) || LLVMIsAPoisonValue(iv))
            continue;
         b->cursor = nir_after_instr(pab->end_nop);
         struct aval *ia = get(c, iv);
         if (!ia || ia->kind != AV_AGG) {
            fail(c, "struct phi with a non-struct incoming value");
            break;
         }
         for (unsigned m = 0; m < nm; m++)
            if (ia->m[m])
               nir_store_var(b, vars[m], ia->m[m], nir_component_mask(ia->m[m]->num_components));
      }
   }

   if (multi && !c->failed) {
      nir_lower_goto_ifs(b->shader);
      nir_lower_vars_to_ssa(b->shader);
   }
}

/* ---- function constants ------------------------------------------------------
 *
 * AIR encodes [[function_constant(i)]] as an externally_initialized constant
 * global "<name>.MTL_FC_INIT_<i>_<type>" listed in !air.function_constants
 * (global, type name, name, index, required). A static constructor
 * (section "air.static_init", in llvm.global_ctors) copies those into the
 * internal globals the shader code loads, and computes the implicit
 * predicates for [[function_constant(x)]] arguments through
 * air.normalize_function_constant_predicate. We give each FC_INIT global its
 * value as an initializer, replace the normalise calls with (x != 0), and let
 * LLVM's globalopt evaluate the constructor; the loads then fold to
 * constants and simplifycfg drops the dead branches. */

static float
half_to_float(uint16_t h)
{
   const uint32_t s = (uint32_t)(h >> 15) << 31, e = (h >> 10) & 31, m = h & 1023;
   uint32_t u;
   if (e == 0) {
      if (!m) {
         u = s;
      } else { /* subnormal */
         float f = (float)m / 16777216.0f; /* m * 2^-24 */
         return s ? -f : f;
      }
   } else if (e == 31) {
      u = s | 0x7f800000u | (m << 13);
   } else {
      u = s | ((e + 112) << 23) | (m << 13);
   }
   float f;
   memcpy(&f, &u, 4);
   return f;
}

/* Build a constant of AIR type 't' from little-endian bytes (scalars and
 * vectors of ints/half/float). NULL if the type is not handled. */
static LLVMValueRef
fc_const(LLVMTypeRef t, const uint8_t *raw)
{
   LLVMTypeKind k = LLVMGetTypeKind(t);
   if (k == LLVMVectorTypeKind || k == LLVMArrayTypeKind) {
      LLVMTypeRef et = LLVMGetElementType(t);
      const unsigned n = k == LLVMVectorTypeKind ? LLVMGetVectorSize(t) : LLVMGetArrayLength(t);
      unsigned esz;
      switch (LLVMGetTypeKind(et)) {
      case LLVMIntegerTypeKind: esz = (LLVMGetIntTypeWidth(et) + 7) / 8; break;
      case LLVMHalfTypeKind: esz = 2; break;
      case LLVMFloatTypeKind: esz = 4; break;
      default: return NULL;
      }
      const unsigned stride = esz;
      if (n > 16 || n * stride > MF_AIR_FC_BYTES)
         return NULL;
      LLVMValueRef el[16];
      for (unsigned i = 0; i < n; i++)
         if (!(el[i] = fc_const(et, raw + i * stride)))
            return NULL;
      return k == LLVMVectorTypeKind ? LLVMConstVector(el, n) : LLVMConstArray2(et, el, n);
   }
   switch (k) {
   case LLVMIntegerTypeKind: {
      const unsigned w = LLVMGetIntTypeWidth(t);
      uint64_t v = 0;
      for (unsigned i = 0; i < (w + 7) / 8 && i < 8; i++)
         v |= (uint64_t)raw[i] << (8 * i);
      if (w == 1)
         v &= 1;
      return LLVMConstInt(t, v, 0);
   }
   case LLVMHalfTypeKind:
      return LLVMConstReal(t, half_to_float((uint16_t)(raw[0] | raw[1] << 8)));
   case LLVMFloatTypeKind: {
      float f;
      memcpy(&f, raw, 4);
      return LLVMConstReal(t, f);
   }
   default:
      return NULL;
   }
}

static bool
specialize(struct ctx *c, const struct mf_air_constants *fc)
{
   const char *md = "air.function_constants";
   unsigned n = LLVMGetNamedMetadataNumOperands(c->mod, md);
   LLVMValueRef nodes[MF_AIR_MAX_FUNCTION_CONSTANTS];
   if (n > MF_AIR_MAX_FUNCTION_CONSTANTS) {
      fail(c, "%u function constants (max %u)", n, MF_AIR_MAX_FUNCTION_CONSTANTS);
      return false;
   }
   LLVMGetNamedMetadataOperands(c->mod, md, nodes);
   for (unsigned i = 0; i < n; i++) {
      LLVMValueRef ops[8];
      if (md_ops(nodes[i], ops, 8) < 4 || !LLVMIsAGlobalVariable(ops[0])) {
         fail(c, "malformed !air.function_constants entry");
         return false;
      }
      const int64_t idx = md_int(ops[3], -1);
      if (idx < 0 || idx >= MF_AIR_MAX_FUNCTION_CONSTANTS) {
         fail(c, "function constant index %lld out of range", (long long)idx);
         return false;
      }
      c->info->function_constants[idx / 64] |= 1ull << (idx % 64);
      const bool defined = mf_air_constant_is_set(fc, (unsigned)idx);
      static const uint8_t zero[MF_AIR_FC_BYTES];
      const uint8_t *raw = defined ? fc->value[idx] : zero;
      LLVMValueRef g = ops[0];
      LLVMTypeRef t = LLVMGlobalGetValueType(g);
      LLVMValueRef init = fc_const(t, raw);
      if (!init) {
         const char *nm = md_str(ops[2]);
         char *ts = LLVMPrintTypeToString(t);
         fail(c, "function constant %s of type %.40s not supported yet", nm ? nm : "?", ts);
         LLVMDisposeMessage(ts);
         return false;
      }
      LLVMSetInitializer(g, init);
      LLVMSetExternallyInitialized(g, 0);
      LLVMSetGlobalConstant(g, 1);

      /* air.is_function_constant_defined(ptr @g) -> constant */
      LLVMValueRef calls[64];
      unsigned nc = 0;
      for (LLVMUseRef u = LLVMGetFirstUse(g); u && nc < 64; u = LLVMGetNextUse(u)) {
         LLVMValueRef user = LLVMGetUser(u);
         if (!LLVMIsACallInst(user))
            continue;
         LLVMValueRef callee = LLVMGetCalledValue(user);
         size_t cl;
         const char *cn = callee ? LLVMGetValueName2(callee, &cl) : "";
         if (!strcmp(cn, "air.is_function_constant_defined"))
            calls[nc++] = user;
      }
      for (unsigned k = 0; k < nc; k++) {
         LLVMReplaceAllUsesWith(calls[k], LLVMConstInt(LLVMTypeOf(calls[k]), defined, 0));
         LLVMInstructionEraseFromParent(calls[k]);
      }
   }

   /* air.normalize_function_constant_predicate.iN(x) -> zext(x != 0) */
   LLVMBuilderRef bld = LLVMCreateBuilderInContext(LLVMGetModuleContext(c->mod));
   for (LLVMValueRef f = LLVMGetFirstFunction(c->mod); f; f = LLVMGetNextFunction(f)) {
      size_t len;
      const char *fname = LLVMGetValueName2(f, &len);
      if (strncmp(fname, "air.normalize_function_constant_predicate", 41))
         continue;
      LLVMValueRef calls[64];
      unsigned nc = 0;
      for (LLVMUseRef u = LLVMGetFirstUse(f); u && nc < 64; u = LLVMGetNextUse(u)) {
         LLVMValueRef user = LLVMGetUser(u);
         if (LLVMIsACallInst(user))
            calls[nc++] = user;
      }
      for (unsigned i = 0; i < nc; i++) {
         LLVMPositionBuilderBefore(bld, calls[i]);
         LLVMValueRef x = LLVMGetOperand(calls[i], 0);
         LLVMValueRef ne = LLVMBuildICmp(bld, LLVMIntNE, x, LLVMConstNull(LLVMTypeOf(x)), "");
         LLVMValueRef z = LLVMBuildZExt(bld, ne, LLVMTypeOf(calls[i]), "");
         LLVMReplaceAllUsesWith(calls[i], z);
         LLVMInstructionEraseFromParent(calls[i]);
      }
   }
   /* air.convert.<dk>.<dtype>.<sk>.<stype> in the constructor -> an LLVM cast, which globalopt folds */
   for (LLVMValueRef f = LLVMGetFirstFunction(c->mod); f; f = LLVMGetNextFunction(f)) {
      const char *sec = LLVMGetSection(f);
      if (!sec || strcmp(sec, "air.static_init"))
         continue;
      for (LLVMBasicBlockRef bb = LLVMGetFirstBasicBlock(f); bb; bb = LLVMGetNextBasicBlock(bb)) {
         for (LLVMValueRef i = LLVMGetFirstInstruction(bb), next; i; i = next) {
            next = LLVMGetNextInstruction(i);
            LLVMValueRef callee = LLVMIsACallInst(i) ? LLVMGetCalledValue(i) : NULL;
            size_t len;
            const char *cn = callee ? LLVMGetValueName2(callee, &len) : "";
            if (strncmp(cn, "air.convert.", 12) || strlen(cn) <= 16)
               continue;
            const char dk = cn[12], *q = strchr(cn + 14, '.'), sk = q ? q[1] : 0;
            LLVMValueRef x = LLVMGetOperand(i, 0), y;
            LLVMTypeRef t = LLVMTypeOf(i);
            LLVMPositionBuilderBefore(bld, i);
            if (dk == 'f')
               y = sk == 'f' ? LLVMBuildFPCast(bld, x, t, "") : sk == 's' ? LLVMBuildSIToFP(bld, x, t, "")
                 : sk == 'u' ? LLVMBuildUIToFP(bld, x, t, "") : NULL;
            else if (dk == 's' || dk == 'u')
               y = sk != 'f' ? (sk == 's' || sk == 'u' ? LLVMBuildIntCast2(bld, x, t, sk == 's', "") : NULL)
                 : dk == 's' ? LLVMBuildFPToSI(bld, x, t, "") : LLVMBuildFPToUI(bld, x, t, "");
            else
               y = NULL;
            if (!y)
               continue;
            LLVMReplaceAllUsesWith(i, y);
            LLVMInstructionEraseFromParent(i);
         }
      }
   }
   LLVMDisposeBuilder(bld);
   return true;
}

/* After globalopt the static constructor must be gone, or the loads of
 * function-constant globals would silently read their zero initializers. */
static bool
static_init_evaluated(struct ctx *c)
{
   for (LLVMValueRef f = LLVMGetFirstFunction(c->mod); f; f = LLVMGetNextFunction(f)) {
      const char *sec = LLVMGetSection(f);
      if (sec && !strcmp(sec, "air.static_init") && LLVMCountBasicBlocks(f) > 0 &&
          LLVMGetFirstUse(f))
         return false;
   }
   return true;
}

/* ---- linked visible functions ---------------------------------------------- */

/* The unresolved visible-function reference of !air.visible_function_references
 * entry 'node' ({ !"air.visible_function_reference", ptr @decl, !"name" }): its
 * declaration and the function name, or false when the entry is resolved
 * already (the declaration was replaced by a linked definition) or unused. */
static bool
visible_ref(LLVMValueRef node, LLVMValueRef *decl, const char **fname)
{
   LLVMValueRef ops[3];
   if (md_ops(node, ops, 3) < 3)
      return false;
   const char *tag = md_str(ops[0]);
   *fname = md_str(ops[2]);
   *decl = ops[1];
   if (!tag || strcmp(tag, "air.visible_function_reference") || !*fname || !*decl ||
       !LLVMIsAFunction(*decl))
      return false;
   return LLVMCountBasicBlocks(*decl) == 0 && LLVMGetFirstUse(*decl);
}

/* A caller may pass a linked function more arguments than it takes: the calling convention of
 * Apple's GPUs ignores the rest, and MPSGraph relies on it (reductionStitched::write_fn). Returns a
 * function of the caller's type that passes the first ones on, or 'def' when the types differ otherwise. */
static LLVMValueRef
drop_extra_arguments(struct ctx *c, LLVMValueRef def, LLVMTypeRef want, const char *name)
{
   LLVMTypeRef have = LLVMGlobalGetValueType(def), wp[32], hp[32];
   const unsigned nw = LLVMCountParamTypes(want), nh = LLVMCountParamTypes(have);
   if (nw > 32 || nh >= nw || LLVMIsFunctionVarArg(want) || LLVMIsFunctionVarArg(have) ||
       LLVMGetReturnType(want) != LLVMGetReturnType(have))
      return def;
   LLVMGetParamTypes(want, wp);
   LLVMGetParamTypes(have, hp);
   for (unsigned i = 0; i < nh; i++)
      if (wp[i] != hp[i])
         return def;
   char wn[200];
   snprintf(wn, sizeof(wn), "%s.prefix", name);
   LLVMValueRef w = LLVMAddFunction(c->mod, wn, want), args[32];
   LLVMContextRef lc = LLVMGetModuleContext(c->mod);
   LLVMBuilderRef bld = LLVMCreateBuilderInContext(lc);
   LLVMPositionBuilderAtEnd(bld, LLVMAppendBasicBlockInContext(lc, w, ""));
   for (unsigned i = 0; i < nh; i++)
      args[i] = LLVMGetParam(w, i);
   LLVMValueRef r = LLVMBuildCall2(bld, have, def, args, nh, "");
   LLVMSetInstructionCallConv(r, LLVMGetFunctionCallConv(def));
   if (LLVMGetTypeKind(LLVMGetReturnType(want)) == LLVMVoidTypeKind)
      LLVMBuildRetVoid(bld);
   else
      LLVMBuildRet(bld, r);
   LLVMDisposeBuilder(bld);
   LLVMSetFunctionCallConv(w, LLVMGetFunctionCallConv(def));
   LLVMSetLinkage(def, LLVMInternalLinkage);
   return w;
}

/* Link the visible functions the module calls from 'linked' (the pipeline's
 * MTLLinkedFunctions) into c->mod. Each definition is renamed to a private
 * name, replaces the declaration its callers use and becomes internal, so the
 * inliner folds it into the shader. Linked functions may call further
 * visible functions; those resolve from the same set. */
static bool
link_visible_functions(struct ctx *c, LLVMContextRef lctx, const struct mf_air_linked_function *linked,
                       unsigned linked_count)
{
   const char *md = "air.visible_function_references";
   unsigned serial = 0;
   for (unsigned round = 0;; round++) {
      unsigned n = LLVMGetNamedMetadataNumOperands(c->mod, md);
      LLVMValueRef *nodes = n ? calloc(n, sizeof(*nodes)) : NULL;
      if (n && !nodes) {
         fail(c, "out of memory");
         return false;
      }
      if (n)
         LLVMGetNamedMetadataOperands(c->mod, md, nodes);
      unsigned resolved = 0, pending = 0;
      for (unsigned i = 0; i < n && !c->failed; i++) {
         LLVMValueRef decl;
         const char *fname;
         if (!visible_ref(nodes[i], &decl, &fname))
            continue;
         pending++;
         if (round >= 8) {
            fail(c, "visible function %.80s: linked functions call each other more than 8 levels deep", fname);
            break;
         }
         const struct mf_air_linked_function *lf = NULL;
         for (unsigned k = 0; k < linked_count && !lf; k++)
            if (linked[k].name && !strcmp(linked[k].name, fname))
               lf = &linked[k];
         if (!lf)
            continue;   /* may sit on a path function constants remove (checked after clean-up) */
         if (!lf->bitcode || !lf->size) {
            fail(c, "linked function %.80s has no AIR bitcode", fname);
            break;
         }
         LLVMMemoryBufferRef mb = LLVMCreateMemoryBufferWithMemoryRangeCopy(lf->bitcode, lf->size, "air-linked");
         LLVMModuleRef lm = NULL;
         const bool bad = LLVMParseBitcodeInContext2(lctx, mb, &lm) != 0;
         LLVMDisposeMemoryBuffer(mb);
         if (bad) {
            fail(c, "linked function %.80s: bitcode does not parse", fname);
            break;
         }
         LLVMValueRef def = LLVMGetNamedFunction(lm, fname);
         if (!def || LLVMCountBasicBlocks(def) == 0) {
            LLVMDisposeModule(lm);
            fail(c, "linked function %.80s: no definition named %.80s in its module", fname, fname);
            break;
         }
         char uname[160];
         snprintf(uname, sizeof(uname), "air2nir.linked.%u.%.120s", serial++, fname);
         LLVMSetValueName2(def, uname, strlen(uname));
         if (LLVMLinkModules2(c->mod, lm)) {   /* consumes lm */
            fail(c, "linked function %.80s: modules do not link", fname);
            break;
         }
         LLVMValueRef ldef = LLVMGetNamedFunction(c->mod, uname);
         if (!ldef) {
            fail(c, "linked function %.80s lost while linking", fname);
            break;
         }
         /* (compared after linking: the linker maps the linked module's
          * struct types onto this module's) */
         if (LLVMGlobalGetValueType(ldef) != LLVMGlobalGetValueType(decl))
            ldef = drop_extra_arguments(c, ldef, LLVMGlobalGetValueType(decl), uname);
         if (LLVMGlobalGetValueType(ldef) != LLVMGlobalGetValueType(decl)) {
            char *want = LLVMPrintTypeToString(LLVMGlobalGetValueType(decl));
            char *have = LLVMPrintTypeToString(LLVMGlobalGetValueType(ldef));
            fail(c, "linked function %.60s: called as %.120s, defined as %.120s", fname, want, have);
            LLVMDisposeMessage(want);
            LLVMDisposeMessage(have);
            break;
         }
         LLVMReplaceAllUsesWith(decl, ldef);
         LLVMDeleteFunction(decl);
         LLVMSetLinkage(ldef, LLVMInternalLinkage);
         resolved++;
      }
      free(nodes);
      if (c->failed)
         return false;
      if (!pending || !resolved)
         break;   /* what is left is not supplied: unresolved_calls() decides */
   }
   return true;
}

/* After specialisation and clean-up: a call left to a function outside the
 * module (a visible function the pipeline does not link, a visible function
 * table, a function pointer, an intersection function) needs an indirect call
 * the V3D cannot make. */
static bool
unresolved_calls(struct ctx *c)
{
   const char *md = "air.visible_function_references";
   const unsigned n = LLVMGetNamedMetadataNumOperands(c->mod, md);
   LLVMValueRef *nodes = n ? calloc(n, sizeof(*nodes)) : NULL;
   if (nodes)
      LLVMGetNamedMetadataOperands(c->mod, md, nodes);
   for (unsigned i = 0; i < n && nodes; i++) {
      LLVMValueRef decl;
      const char *fname;
      if (visible_ref(nodes[i], &decl, &fname)) {
         fail(c, "calls visible function %.80s, which the pipeline does not link (MTLLinkedFunctions)", fname);
         break;
      }
   }
   free(nodes);
   for (LLVMValueRef f = LLVMGetFirstFunction(c->mod); f && !c->failed; f = LLVMGetNextFunction(f)) {
      size_t len;
      const char *fname = LLVMGetValueName2(f, &len);
      const char *sec = LLVMGetSection(f);
      if (LLVMCountBasicBlocks(f) == 0 && LLVMGetFirstUse(f) &&
          ((sec && !strcmp(sec, "air.externally_defined")) || strstr(fname, ".MTL_VISIBLE_FN_REF")))
         fail(c, "calls externally defined function %.100s, which is not a linked visible function", fname);
   }
   return c->failed;
}

/* ---- entry ----------------------------------------------------------------- */

/* see air2nir.h */
/* Whether loops around simdgroup_matrix calls are fully unrolled (air2nir_passes.cpp); on by
 * default. A caller turns it off to retry a kernel whose unrolled form spills registers. */
void
mf_air_matrix_unroll(bool on)
{
   g_no_matrix_unroll = !on;
}

int
mf_air_matrix_unroll_enabled(void)
{
   return !g_no_matrix_unroll;
}

void
mf_air_keep_subgroup_ops(bool keep)
{
   g_keep_subgroup_ops = keep;
}

/* Backends with 64-bit integer instructions (ACO) take the 64-bit operations
 * that lower_int64 can't split into 32-bit ones. */
static bool g_keep_int64;
void
mf_air_keep_int64(bool keep)
{
   g_keep_int64 = keep;
}

struct nir_shader *
mf_air_to_nir(struct mf_device *dev, const void *bitcode, size_t size, const char *name,
              const struct mf_air_constants *constants, struct mf_air_varyings *varyings,
              struct mf_air_info *info, char *err, size_t err_size)
{
   return mf_air_to_nir_linked(dev, bitcode, size, name, constants, NULL, 0, varyings, info, err, err_size);
}

/* A private array read or written at a run-time index in the list? */
static bool
list_indexes_private_array(struct exec_list *list)
{
   foreach_list_typed(nir_cf_node, node, node, list) {
      if (node->type == nir_cf_node_block) {
         nir_foreach_instr(instr, nir_cf_node_as_block(node)) {
            if (instr->type != nir_instr_type_deref)
               continue;
            nir_deref_instr *d = nir_instr_as_deref(instr);
            if (d->deref_type == nir_deref_type_array && nir_deref_mode_is(d, nir_var_function_temp) &&
                !nir_src_is_const(d->arr.index))
               return true;
         }
      } else if (node->type == nir_cf_node_if) {
         nir_if *nif = nir_cf_node_as_if(node);
         if (list_indexes_private_array(&nif->then_list) || list_indexes_private_array(&nif->else_list))
            return true;
      } else if (node->type == nir_cf_node_loop) {
         if (list_indexes_private_array(&nir_cf_node_as_loop(node)->body))
            return true;
      }
   }
   return false;
}

static bool
list_has_loop(struct exec_list *list)
{
   foreach_list_typed(nir_cf_node, node, node, list) {
      if (node->type == nir_cf_node_loop)
         return true;
      if (node->type == nir_cf_node_if) {
         nir_if *nif = nir_cf_node_as_if(node);
         if (list_has_loop(&nif->then_list) || list_has_loop(&nif->else_list))
            return true;
      }
   }
   return false;
}

/* Only the innermost loops that index a private array may be unrolled; true if there is one. */
static bool
mark_loops(struct exec_list *list, bool reset)
{
   bool any = false;
   foreach_list_typed(nir_cf_node, node, node, list) {
      if (node->type == nir_cf_node_if) {
         nir_if *nif = nir_cf_node_as_if(node);
         any |= mark_loops(&nif->then_list, reset);
         any |= mark_loops(&nif->else_list, reset);
      } else if (node->type == nir_cf_node_loop) {
         nir_loop *loop = nir_cf_node_as_loop(node);
         const bool yes = !list_has_loop(&loop->body) && list_indexes_private_array(&loop->body);
         loop->control = yes || reset ? nir_loop_control_none : nir_loop_control_dont_unroll;
         any |= yes;
         any |= mark_loops(&loop->body, reset);
      }
   }
   return any;
}

/* "for (i = 0; i < 8; i++) acc[i] += ..." - the shape of MetalPerformanceShaders' matrix kernels.
 * Without unrolling every acc[i] becomes a tree of branches over the whole array (MatrixMultiplyNN: 6,700
 * QPU instructions with spills); unrolled, the indices are constants and the array is plain values. */
/* Allocas that one pointer select or phi chooses between (Metal: "cond ? &a[i] : &b[j]"
 * on two thread arrays, as ggml's mul_mv_mma does) share one thread-memory variable, each
 * at its own offset, so that the chosen pointer is one variable and an offset. */
static void
alloca_roots(LLVMValueRef v, LLVMValueRef *out, unsigned *n, unsigned cap, struct hash_table *seen, unsigned depth)
{
   if (!v || depth > 64 || _mesa_hash_table_search(seen, v))
      return;
   _mesa_hash_table_insert(seen, v, v);
   if (!LLVMIsAInstruction(v))
      return;
   switch (LLVMGetInstructionOpcode(v)) {
   case LLVMAlloca:
      if (*n < cap)
         out[(*n)++] = v;
      return;
   case LLVMGetElementPtr: case LLVMBitCast: case LLVMAddrSpaceCast:
      alloca_roots(LLVMGetOperand(v, 0), out, n, cap, seen, depth + 1);
      return;
   case LLVMSelect:
      alloca_roots(LLVMGetOperand(v, 1), out, n, cap, seen, depth + 1);
      alloca_roots(LLVMGetOperand(v, 2), out, n, cap, seen, depth + 1);
      return;
   case LLVMPHI:
      for (unsigned i = 0, k = LLVMCountIncoming(v); i < k; i++)
         alloca_roots(LLVMGetIncomingValue(v, i), out, n, cap, seen, depth + 1);
      return;
   default:
      return;
   }
}

static void
group_allocas(struct ctx *c, LLVMValueRef fn)
{
   for (LLVMBasicBlockRef bb = LLVMGetFirstBasicBlock(fn); bb; bb = LLVMGetNextBasicBlock(bb)) {
      for (LLVMValueRef i = LLVMGetFirstInstruction(bb); i; i = LLVMGetNextInstruction(i)) {
         const LLVMOpcode op = LLVMGetInstructionOpcode(i);
         if ((op != LLVMSelect && op != LLVMPHI) || LLVMGetTypeKind(LLVMTypeOf(i)) != LLVMPointerTypeKind ||
             LLVMGetPointerAddressSpace(LLVMTypeOf(i)) != 0)
            continue;
         LLVMValueRef roots[16];
         unsigned n = 0;
         struct hash_table *seen = _mesa_pointer_hash_table_create(NULL);
         alloca_roots(i, roots, &n, 16, seen, 0);
         _mesa_hash_table_destroy(seen, NULL);
         if (n < 2)
            continue;
         if (!c->alloca_group)
            c->alloca_group = _mesa_pointer_hash_table_create(NULL);
         struct alloca_group *first = NULL;
         for (unsigned k = 0; k < n; k++) {
            struct hash_entry *he = _mesa_hash_table_search(c->alloca_group, roots[k]);
            struct alloca_group *g = he ? he->data : NULL;
            if (!g) {
               g = rzalloc(c->alloca_group, struct alloca_group);
               g->parent = g;
               g->alloca = roots[k];
               LLVMValueRef cnt = LLVMGetOperand(roots[k], 0);
               g->size = ty_size(c, LLVMGetAllocatedType(roots[k])) *
                         (LLVMIsAConstantInt(cnt) ? LLVMConstIntGetZExtValue(cnt) : 1);
               g->align = 16;
               _mesa_hash_table_insert(c->alloca_group, roots[k], g);
            }
            if (!first)
               first = group_find(g);
            else if (group_find(g) != first)
               group_find(g)->parent = first;
         }
      }
   }
   if (!c->alloca_group)
      return;
   /* offsets in program order: each root's members, 16-byte aligned */
   for (LLVMBasicBlockRef bb = LLVMGetFirstBasicBlock(fn); bb; bb = LLVMGetNextBasicBlock(bb))
      for (LLVMValueRef i = LLVMGetFirstInstruction(bb); i; i = LLVMGetNextInstruction(i)) {
         struct hash_entry *he = LLVMGetInstructionOpcode(i) == LLVMAlloca
                                    ? _mesa_hash_table_search(c->alloca_group, i) : NULL;
         if (!he)
            continue;
         struct alloca_group *g = he->data, *r = group_find(g);
         g->off = (r->total + 15) & ~(uint64_t)15;
         r->total = g->off + g->size;
      }
}

static void
unroll_private_array_loops(nir_shader *s)
{
   nir_function_impl *impl = nir_shader_get_entrypoint(s);
   if (!list_has_loop(&impl->body) || !list_indexes_private_array(&impl->body))
      return;
   const nir_shader_compiler_options *const own = s->options;
   nir_shader_compiler_options more = *own;
   more.max_unroll_iterations = 64;
   s->options = &more;
   for (unsigned round = 0; round < 8; round++) {
      bool progress = false;
      NIR_PASS(_, s, nir_lower_vars_to_ssa);
      NIR_PASS(_, s, nir_lower_alu_to_scalar, NULL, NULL);
      NIR_PASS(_, s, nir_opt_copy_prop);
      NIR_PASS(_, s, nir_opt_constant_folding);
      NIR_PASS(_, s, nir_opt_algebraic);
      NIR_PASS(_, s, nir_opt_constant_folding);
      NIR_PASS(_, s, nir_opt_cse);
      NIR_PASS(_, s, nir_opt_dce);
      if (!mark_loops(&impl->body, false))
         break;
      NIR_PASS(progress, s, nir_opt_loop_unroll);
      if (!progress)
         break;
   }
   mark_loops(&impl->body, true);
   s->options = own;
}

struct nir_shader *
mf_air_to_nir_linked(struct mf_device *dev, const void *bitcode, size_t size, const char *name,
                     const struct mf_air_constants *constants, const struct mf_air_linked_function *linked,
                     unsigned linked_count, struct mf_air_varyings *varyings, struct mf_air_info *info,
                     char *err, size_t err_size)
{
   struct ctx c;
   memset(&c, 0, sizeof(c));
   memset(info, 0, sizeof(*info));
   memset(t_sgmat, 0, sizeof(t_sgmat));   /* nir_defs of an earlier shader */
   t_lazy_n = t_lazy_priv_n = 0;
   c.vary = varyings;
   c.info = info;
   c.err = err;
   c.err_size = err_size;
   err[0] = 0;

   LLVMContextRef lctx = LLVMContextCreate();
   LLVMMemoryBufferRef mb = LLVMCreateMemoryBufferWithMemoryRangeCopy(bitcode, size, "air");
   if (LLVMParseBitcodeInContext2(lctx, mb, &c.mod)) {
      snprintf(err, err_size, "bitcode does not parse");
      LLVMContextDispose(lctx);
      return NULL;
   }
   if (getenv("MFCS_DUMP_AIR")) {
      /* MFCS_DUMP_AIR=DIR: the module as LLVM text, DIR/NAME.ll (for reading what Metal emits) */
      char path[1024], *msg = NULL;
      snprintf(path, sizeof path, "%s/%s.ll", getenv("MFCS_DUMP_AIR"), name);
      if (LLVMPrintModuleToFile(c.mod, path, &msg))
         fprintf(stderr, "MFCS_DUMP_AIR: %s: %s\n", path, msg ? msg : "?");
      if (msg)
         LLVMDisposeMessage(msg);
   }
   LLVMValueRef fn = LLVMGetNamedFunction(c.mod, name);
   if (!fn) {
      snprintf(err, err_size, "function %s not in module", name);
      goto out_mod;
   }

   /* Statically linked visible functions first: they become helpers of the
    * shader like its own, specialised and inlined with them below. */
   if (!link_visible_functions(&c, lctx, linked, linked_count)) {
      if (!c.failed)
         snprintf(err, err_size, "linking visible functions failed");
      goto out_mod;
   }
   fn = LLVMGetNamedFunction(c.mod, name);

   /* Specialise function constants, then inline the shader's internal
    * helper functions and clean up; AIR intrinsics are declarations and stay
    * calls. globalopt evaluates the function-constant static constructor. */
   if (!specialize(&c, constants))
      goto out_mod;
   /* GPU code has no calls: force every helper with a body to inline, whatever
    * the inliner's cost model thinks (big blur kernels called from several
    * branches stay calls otherwise). */
   {
      const unsigned ai = LLVMGetEnumAttributeKindForName("alwaysinline", 12);
      const unsigned ni = LLVMGetEnumAttributeKindForName("noinline", 8);
      LLVMAttributeRef always = LLVMCreateEnumAttribute(lctx, ai, 0);
      for (LLVMValueRef f = LLVMGetFirstFunction(c.mod); f; f = LLVMGetNextFunction(f)) {
         /* "no-builtins" on some functions but not others (Metal's stitcher
          * emits it on the stitched kernel, not on the airstitcher.* nodes)
          * makes the inliner refuse to inline across the mismatch; nothing
          * here relies on libcall recognition, so drop it everywhere. */
         LLVMRemoveStringAttributeAtIndex(f, LLVMAttributeFunctionIndex, "no-builtins", 11);
         if (f == fn || LLVMCountBasicBlocks(f) == 0)
            continue;
         LLVMRemoveEnumAttributeAtIndex(f, LLVMAttributeFunctionIndex, ni);
         LLVMAddAttributeAtIndex(f, LLVMAttributeFunctionIndex, always);
      }
   }
   /* globalopt, inlining, then sroa/early-cse/instcombine/lower-switch/
    * simplifycfg per function (air2nir_passes.cpp: the passes are linked
    * individually, PassBuilder would pull in all of LLVM's transforms).
    * instcombine folds the insertvalue/extractvalue chains Metal's stitcher
    * emits for by-value structs. */
   if (!mf_air_run_cleanup_passes(c.mod)) {
      snprintf(err, err_size, "LLVM passes failed");
      goto out_mod;
   }
   if (getenv("MFCS_DUMP_AIR_POST")) {
      /* MFCS_DUMP_AIR_POST=DIR: the module after the cleanup passes, DIR/NAME.ll */
      char path[1024], *msg = NULL;
      snprintf(path, sizeof path, "%s/%s.ll", getenv("MFCS_DUMP_AIR_POST"), name);
      if (LLVMPrintModuleToFile(c.mod, path, &msg))
         fprintf(stderr, "MFCS_DUMP_AIR_POST: %s: %s\n", path, msg ? msg : "?");
      if (msg)
         LLVMDisposeMessage(msg);
   }
   if (!static_init_evaluated(&c)) {
      snprintf(err, err_size, "function-constant initialiser (air.static_init) not evaluated");
      goto out_mod;
   }
   if (unresolved_calls(&c))
      goto out_mod;

   /* stage from !air.vertex / !air.fragment / !air.kernel */
   const char *stages[3] = { "air.vertex", "air.fragment", "air.kernel" };
   const int stage_ids[3] = { MESA_SHADER_VERTEX, MESA_SHADER_FRAGMENT, MESA_SHADER_COMPUTE };
   LLVMValueRef node = NULL;
   int stage = -1;
   for (int s = 0; s < 3 && !node; s++) {
      /* a whole library (e.g. one .air of many kernels) can list hundreds */
      unsigned n = LLVMGetNamedMetadataNumOperands(c.mod, stages[s]);
      LLVMValueRef *nodes = n ? malloc(n * sizeof(*nodes)) : NULL;
      if (!nodes)
         continue;
      LLVMGetNamedMetadataOperands(c.mod, stages[s], nodes);
      for (unsigned i = 0; i < n; i++) {
         LLVMValueRef ops[4];
         if (md_ops(nodes[i], ops, 4) >= 3 && ops[0] == fn) {
            node = nodes[i];
            stage = stage_ids[s];
         }
      }
      free(nodes);
   }
   if (!node) {
      snprintf(err, err_size, "function is not vertex, fragment, or kernel");
      goto out_mod;
   }
   info->stage = stage;
   c.td = LLVMCreateTargetData(LLVMGetDataLayoutStr(c.mod));
   c.vals = _mesa_pointer_hash_table_create(NULL);
   c.b = nir_builder_init_simple_shader(stage, mf_nir_options(dev), "%s", name);
   if (stage == MESA_SHADER_COMPUTE) {
      /* Default workgroup size (64, 1, 1) unless overridden by runtime dispatch metadata */
      c.b.shader->info.workgroup_size[0] = 64;
      c.b.shader->info.workgroup_size[1] = 1;
      c.b.shader->info.workgroup_size[2] = 1;
   }

   LLVMValueRef md[4];
   md_ops(node, md, 4);
   LLVMTypeRef ret = LLVMGetReturnType(LLVMGlobalGetValueType(fn));
   struct outputs outs = { 0 };
   if (stage == MESA_SHADER_COMPUTE) {
      /* a tile function (tile memory = an implicit imageblock): Apple's 32-wide SIMD-groups */
      LLVMValueRef ents[64];
      const unsigned ne = md_ops(md[2], ents, 64);
      for (unsigned e = 0; e < ne; e++) {
         LLVMValueRef ops[8];
         const unsigned n = md_ops(ents[e], ops, 8);
         const char *k = n > 2 ? md_str(ops[1]) : NULL, *l = n > 2 ? md_str(ops[2]) : NULL;
         if (k && l && !strcmp(k, "air.imageblock") && !strcmp(l, "implicit"))
            c.simd32 = true;
      }
   }
   t_int64 = uses_int64(fn);
   bind_args(&c, fn, md[2]);
   if (!c.failed && LLVMGetTypeKind(ret) != LLVMVoidTypeKind)
      make_outputs(&c, ret, md[1], &outs);

   if (!c.failed)
      group_allocas(&c, fn);
   if (!c.failed)
      emit_cfg(&c, fn, &outs);
   if (!c.failed && c.info->imageblock_pixel_bytes && c.ib_base_const) {
      uint32_t base = (c.b.shader->info.shared_size + 15u) & ~15u;
      c.info->imageblock_shared_base = base;
      c.ib_base_const->value[0].u32 = base;
      uint32_t def_px = c.info->imageblock_min_w * c.info->imageblock_min_h;
      if (def_px < 256u)
         def_px = 256u;
      c.b.shader->info.shared_size = base + ((def_px * c.info->imageblock_pixel_bytes + 15u) & ~15u);
   }
   if (!c.failed && c.has_priv) {
      /* private arrays: constant word indices become SSA values, run-time
       * ones select between the words */
      if (stage == MESA_SHADER_COMPUTE)
         unroll_private_array_loops(c.b.shader);
      NIR_PASS(_, c.b.shader, nir_opt_constant_folding);
      NIR_PASS(_, c.b.shader, nir_lower_indirect_derefs_to_if_else_trees, nir_var_function_temp, UINT32_MAX);
      NIR_PASS(_, c.b.shader, nir_lower_vars_to_ssa);
   }
   if (!c.failed && c.has_subgroups && !g_keep_subgroup_ops) {
      /* Lower subgroup reductions and scans (nir_reduce / inclusive_scan /
       * exclusive_scan) to V3D's native 16-lane shuffle + ballot instructions. */
      const nir_lower_subgroups_options sg_opts = {
         .subgroup_size = 16,
         .ballot_components = 1,
         .ballot_bit_size = 32,
         .lower_to_scalar = true,
         .lower_reduce = true,
         .lower_relative_shuffle = true,
         .lower_quad = true,
      };
      NIR_PASS(_, c.b.shader, nir_lower_subgroups, &sg_opts);
   }

   if (!c.failed && t_int64 && !lower_int64(c.b.shader) && !g_keep_int64)
      fail(&c, "a 64-bit integer operation has no 32-bit form");

   nir_shader *result = NULL;
   if (!c.failed) {
      nir_validate_shader(c.b.shader, "air2nir");
      result = c.b.shader;
   } else {
      ralloc_free(c.b.shader);
   }
   _mesa_hash_table_destroy(c.vals, NULL);
   if (c.priv_ptrs)
      _mesa_hash_table_destroy(c.priv_ptrs, NULL);
   if (c.sgmat_priv)
      _mesa_hash_table_destroy(c.sgmat_priv, NULL);
   if (c.alloca_group)
      ralloc_free(c.alloca_group);
   LLVMDisposeTargetData(c.td);
   LLVMDisposeModule(c.mod);
   LLVMContextDispose(lctx);
   return result;

out_mod:
   LLVMDisposeModule(c.mod);
   LLVMContextDispose(lctx);
   return NULL;
}

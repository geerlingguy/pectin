/* air2nir_passes.cpp - the LLVM clean-up pipeline air2nir runs on AIR before
 * translating it, built from the individual passes instead of PassBuilder.
 *
 * LLVMRunPasses() goes through PassBuilder, whose pass-name registry links
 * every LLVM transform (vectorisers, instrumentation, coroutines, ...): about
 * 50 MB of code per architecture. The Metal plug-in needs this pipeline at
 * pipeline-creation time, so it is spelled out here with only the passes it
 * uses, plus the analyses those passes query. Equivalent pipeline string:
 *
 *   globalopt,always-inline,cgscc(inline),
 *   function(sroa,early-cse,instcombine<no-verify-fixpoint>,dse,lower-switch,simplifycfg)
 *
 * dse: a store that nothing reads, e.g. of a texture into a struct whose other
 * fields are written in a loop (so SROA keeps it in private memory), would
 * otherwise reach the translator, which has no texture values in memory.
 */
#include "llvm-c/Core.h"
#include <cstdlib>
#include "llvm/Analysis/AliasAnalysis.h"
#include "llvm/Analysis/AssumptionCache.h"
#include "llvm/Analysis/BasicAliasAnalysis.h"
#include "llvm/Analysis/BlockFrequencyInfo.h"
#include "llvm/Analysis/BranchProbabilityInfo.h"
#include "llvm/Analysis/CGSCCPassManager.h"
#include "llvm/Analysis/CallGraph.h"
#include "llvm/Analysis/CycleAnalysis.h"
#include "llvm/Analysis/DemandedBits.h"
#include "llvm/Analysis/GlobalsModRef.h"
#include "llvm/Analysis/InlineAdvisor.h"
#include "llvm/Analysis/LastRunTrackingAnalysis.h"
#include "llvm/Analysis/LazyCallGraph.h"
#include "llvm/Analysis/LazyValueInfo.h"
#include "llvm/Analysis/LoopAnalysisManager.h"
#include "llvm/Analysis/LoopInfo.h"
#include "llvm/Analysis/MemoryDependenceAnalysis.h"
#include "llvm/Analysis/MemorySSA.h"
#include "llvm/Analysis/OptimizationRemarkEmitter.h"
#include "llvm/Analysis/PhiValues.h"
#include "llvm/Analysis/PostDominators.h"
#include "llvm/Analysis/ProfileSummaryInfo.h"
#include "llvm/Analysis/ScalarEvolution.h"
#include "llvm/Analysis/ScopedNoAliasAA.h"
#include "llvm/Analysis/TargetLibraryInfo.h"
#include "llvm/Analysis/TargetTransformInfo.h"
#include "llvm/Analysis/TypeBasedAliasAnalysis.h"
#include "llvm/IR/Dominators.h"
#include "llvm/IR/Instructions.h"
#include "llvm/IR/Constants.h"
#include "llvm/IR/Module.h"
#include "llvm/IR/PassInstrumentation.h"
#include "llvm/IR/PassManager.h"
#include "llvm/IR/IRBuilder.h"
#include "llvm/IR/InstIterator.h"
#include "llvm/IR/Operator.h"
#include "llvm/Transforms/IPO/AlwaysInliner.h"
#include "llvm/Transforms/IPO/GlobalOpt.h"
#include "llvm/Transforms/IPO/Inliner.h"
#include "llvm/Transforms/InstCombine/InstCombine.h"
#include "llvm/Transforms/Scalar/DeadStoreElimination.h"
#include "llvm/Transforms/Scalar/EarlyCSE.h"
#include "llvm/Transforms/Scalar/LoopUnrollPass.h"
#include "llvm/Transforms/Scalar/SROA.h"
#include "llvm/Transforms/Scalar/SimplifyCFG.h"
#include "llvm/Transforms/Utils/LoopSimplify.h"
#include "llvm/Transforms/Utils/LowerSwitch.h"

using namespace llvm;

/* Metal compiles with fast math, and AIR carries it as LLVM's "fast" flags (ninf and nnan
 * among them) plus "no-infs-fp-math"/"no-nans-fp-math" function attributes. To LLVM those
 * promise that no value is ever an infinity or a NaN, and InstCombine relies on it:
 * QuartzCore's infinity guard on a half sum, (as_type<ushort>(t) & 0x7c00) == 0x7c00 ? -1 : ...,
 * becomes llvm.is.fpclass(t, inf|nan), which folds to false, so the guard disappears and V3D
 * writes the infinity (qcrp BcolXhfcu: inf, TimgBdfu: 1e30). Apple's GPU compiler does not
 * read fast math that way: it keeps such tests, and Apple's GPU draws -1 there
 * (tests/mfcs/hfb_capture.m, channel G). So the no-inf and no-NaN parts of fast math are
 * dropped before the passes run; the others (reassociation, contraction, reciprocals,
 * approximate functions, signed zeros) stay. (LLVMSetFastMathFlags can only add flags.) */
static void
keep_inf_nan_semantics(Module &m)
{
   for (Function &f : m) {
      f.removeFnAttr("no-infs-fp-math");
      f.removeFnAttr("no-nans-fp-math");
      for (Instruction &i : instructions(f)) {
         if (!isa<FPMathOperator>(i))
            continue;
         i.setHasNoInfs(false);
         i.setHasNoNaNs(false);
      }
   }
}

/* simdgroup_matrix kernels (ggml's mul_mm) keep their 8x8 tiles in small thread-memory arrays
 * (ma[4], mb[2], mc[8]) filled and consumed by constant-count loops that Apple's frontend leaves
 * rolled. air2nir can only keep such a tile as SSA, and read A rows / B columns lazily straight
 * from threadgroup memory instead of gathering them with lane shuffles, when the loads and the
 * multiply-accumulates are straight-line code over constant indices. So loops that contain
 * simdgroup_matrix calls and run a small constant number of times are marked for full unrolling
 * (any earlier loop metadata, such as unroll.disable, is replaced); the unroller then runs only on
 * marked loops, and SROA turns the arrays into values. Modules without simdgroup_matrix calls
 * (everything V3D runs) take none of this. */
static bool
is_matrix_call(const Instruction &i)
{
   const CallBase *cb = dyn_cast<CallBase>(&i);
   const Function *callee = cb ? cb->getCalledFunction() : nullptr;
   return callee && callee->getName().starts_with("air.simdgroup_matrix_");
}

static bool
module_uses_simdgroup_matrix(const Module &m)
{
   for (const Function &f : m)
      if (f.isDeclaration() && f.getName().starts_with("air.simdgroup_matrix_") && !f.use_empty())
         return true;
   return false;
}

struct MarkMatrixLoopsForUnroll : PassInfoMixin<MarkMatrixLoopsForUnroll> {
   PreservedAnalyses run(Function &f, FunctionAnalysisManager &fam)
   {
      if (f.isDeclaration())
         return PreservedAnalyses::all();
      LoopInfo &li = fam.getResult<LoopAnalysis>(f);
      ScalarEvolution &se = fam.getResult<ScalarEvolutionAnalysis>(f);
      LLVMContext &ctx = f.getContext();
      for (Loop *l : li.getLoopsInPreorder()) {
         unsigned trips = se.getSmallConstantTripCount(l);
         if (trips == 0 || trips > 64)
            continue;
         bool has = false;
         for (BasicBlock *bb : l->blocks()) {
            for (Instruction &i : *bb)
               if (is_matrix_call(i)) {
                  has = true;
                  break;
               }
            if (has)
               break;
         }
         if (!has)
            continue;
         Metadata *ops[] = {nullptr, MDNode::get(ctx, MDString::get(ctx, "llvm.loop.unroll.full"))};
         MDNode *id = MDNode::getDistinct(ctx, ops);
         id->replaceOperandWith(0, id);
         l->setLoopID(id);
      }
      return PreservedAnalyses::all();
   }
};

/* air2nir keeps only lanes 0 and 1 of a <64 x T> simdgroup matrix (the thread's own elements).
 * Once the matrix arrays are SSA values, InstCombine merges thread_elements() writes into
 * shufflevectors that park a value in a higher lane of one <64 x T> and move it to lane 0 or 1
 * of another (shuffle <4 x float> %v to lane 3, then take lane 67 of that), which the vec2 view
 * loses. So every <64 x T> shufflevector is rebuilt here as two insertelements of the scalars
 * that end up in lanes 0 and 1, traced through the chain of shuffles and inserts; extracts of
 * such a lane get the traced scalar too. Must run after the last InstCombine (which would fold
 * the inserts back into shuffles). */
static bool
is_matrix_vec(Type *t)
{
   auto *vt = dyn_cast<FixedVectorType>(t);
   return vt && vt->getNumElements() == 64;
}

/* the scalar in lane i of v as (vector, lane) to extract from, or {nullptr} for poison */
struct LaneSrc { Value *vec; Value *scalar; unsigned lane; };

static LaneSrc
trace_lane(Value *v, unsigned i, unsigned depth)
{
   if (depth > 64)
      return {v, nullptr, i};
   if (auto *sv = dyn_cast<ShuffleVectorInst>(v)) {
      int m = sv->getMaskValue(i);
      if (m < 0)
         return {nullptr, nullptr, 0};
      unsigned n0 = cast<FixedVectorType>(sv->getOperand(0)->getType())->getNumElements();
      return (unsigned)m < n0 ? trace_lane(sv->getOperand(0), m, depth + 1)
                              : trace_lane(sv->getOperand(1), m - n0, depth + 1);
   }
   if (auto *ie = dyn_cast<InsertElementInst>(v)) {
      if (auto *ci = dyn_cast<ConstantInt>(ie->getOperand(2))) {
         if (ci->getZExtValue() == i)
            return {nullptr, ie->getOperand(1), 0};
         return trace_lane(ie->getOperand(0), i, depth + 1);
      }
      return {v, nullptr, i};
   }
   if (isa<PoisonValue>(v) || isa<UndefValue>(v))
      return {nullptr, nullptr, 0};
   if (auto *c = dyn_cast<Constant>(v))
      if (Constant *e = c->getAggregateElement(i))
         return {nullptr, e, 0};
   return {v, nullptr, i};
}

static Value *
materialize_lane(const LaneSrc &s, Type *elt, Instruction *before)
{
   if (s.scalar)
      return s.scalar;
   if (!s.vec)
      return PoisonValue::get(elt);
   /* lanes past 1 of an untraceable matrix are what air2nir drops anyway */
   if (is_matrix_vec(s.vec->getType()) && s.lane >= 2)
      return PoisonValue::get(elt);
   IRBuilder<> b(before);
   return b.CreateExtractElement(s.vec, b.getInt64(s.lane));
}

struct FoldMatrixLaneShuffles : PassInfoMixin<FoldMatrixLaneShuffles> {
   PreservedAnalyses run(Function &f, FunctionAnalysisManager &)
   {
      SmallVector<std::pair<Instruction *, Value *>, 64> repl;
      for (Instruction &i : instructions(f)) {
         if (auto *sv = dyn_cast<ShuffleVectorInst>(&i)) {
            if (!is_matrix_vec(sv->getType()))
               continue;
            Type *elt = cast<FixedVectorType>(sv->getType())->getElementType();
            Value *l0 = materialize_lane(trace_lane(sv, 0, 0), elt, sv);
            Value *l1 = materialize_lane(trace_lane(sv, 1, 0), elt, sv);
            IRBuilder<> b(sv);
            Value *n = b.CreateInsertElement(PoisonValue::get(sv->getType()), l0, b.getInt64(0));
            n = b.CreateInsertElement(n, l1, b.getInt64(1));
            repl.push_back({sv, n});
         } else if (auto *ee = dyn_cast<ExtractElementInst>(&i)) {
            auto *ci = dyn_cast<ConstantInt>(ee->getIndexOperand());
            if (!ci || !is_matrix_vec(ee->getVectorOperand()->getType()))
               continue;
            LaneSrc s = trace_lane(ee->getVectorOperand(), (unsigned)ci->getZExtValue(), 0);
            if (s.vec == ee->getVectorOperand())
               continue;
            repl.push_back({ee, materialize_lane(s, ee->getType(), ee)});
         }
      }
      if (repl.empty())
         return PreservedAnalyses::all();
      for (auto &r : repl)
         r.first->replaceAllUsesWith(r.second);
      for (auto &r : repl)
         if (r.first->use_empty())
            r.first->eraseFromParent();
      /* the shuffles feeding the removed ones */
      bool again = true;
      while (again) {
         again = false;
         for (Instruction &i : make_early_inc_range(instructions(f)))
            if ((isa<ShuffleVectorInst>(i) || isa<InsertElementInst>(i) || isa<ExtractElementInst>(i)) &&
                i.use_empty()) {
               i.eraseFromParent();
               again = true;
            }
      }
      return PreservedAnalyses::none();
   }
};

extern "C" int mf_air_matrix_unroll_enabled(void);

extern "C" int
mf_air_run_cleanup_passes(LLVMModuleRef mod)
{
   Module *m = unwrap(mod);
   if (!m)
      return 0;
   keep_inf_nan_semantics(*m);

   LoopAnalysisManager lam;
   FunctionAnalysisManager fam;
   CGSCCAnalysisManager cgam;
   ModuleAnalysisManager mam;

   /* Analyses the passes below query (what PassBuilder::register*Analyses
    * would register, restricted to the Analysis library). */
   fam.registerPass([] {
      AAManager aa;
      aa.registerFunctionAnalysis<BasicAA>();
      aa.registerFunctionAnalysis<ScopedNoAliasAA>();
      aa.registerFunctionAnalysis<TypeBasedAA>();
      return aa;
   });
   fam.registerPass([] { return BasicAA(); });
   fam.registerPass([] { return ScopedNoAliasAA(); });
   fam.registerPass([] { return TypeBasedAA(); });
   fam.registerPass([] { return AssumptionAnalysis(); });
   fam.registerPass([] { return BlockFrequencyAnalysis(); });
   fam.registerPass([] { return BranchProbabilityAnalysis(); });
   fam.registerPass([] { return CycleAnalysis(); });
   fam.registerPass([] { return DemandedBitsAnalysis(); });
   fam.registerPass([] { return DominatorTreeAnalysis(); });
   fam.registerPass([] { return LastRunTrackingAnalysis(); });
   fam.registerPass([] { return LazyValueAnalysis(); });
   fam.registerPass([] { return LoopAnalysis(); });
   fam.registerPass([] { return MemoryDependenceAnalysis(); });
   fam.registerPass([] { return MemorySSAAnalysis(); });
   fam.registerPass([] { return OptimizationRemarkEmitterAnalysis(); });
   fam.registerPass([] { return PhiValuesAnalysis(); });
   fam.registerPass([] { return PostDominatorTreeAnalysis(); });
   fam.registerPass([] { return ScalarEvolutionAnalysis(); });
   fam.registerPass([] { return ShouldNotRunFunctionPassesAnalysis(); });
   fam.registerPass([] { return TargetIRAnalysis(); });
   fam.registerPass([] { return TargetLibraryAnalysis(); });
   fam.registerPass([] { return PassInstrumentationAnalysis(); });

   mam.registerPass([] { return CallGraphAnalysis(); });
   mam.registerPass([] { return GlobalsAA(); });
   mam.registerPass([] { return InlineAdvisorAnalysis(); });
   mam.registerPass([] { return LazyCallGraphAnalysis(); });
   mam.registerPass([] { return ProfileSummaryAnalysis(); });
   mam.registerPass([] { return PassInstrumentationAnalysis(); });

   cgam.registerPass([] { return PassInstrumentationAnalysis(); });
   lam.registerPass([] { return PassInstrumentationAnalysis(); });

   /* the cross-manager proxies (PassBuilder::crossRegisterProxies) */
   mam.registerPass([&] { return FunctionAnalysisManagerModuleProxy(fam); });
   mam.registerPass([&] { return CGSCCAnalysisManagerModuleProxy(cgam); });
   cgam.registerPass([&] { return ModuleAnalysisManagerCGSCCProxy(mam); });
   fam.registerPass([&] { return CGSCCAnalysisManagerFunctionProxy(cgam); });
   fam.registerPass([&] { return ModuleAnalysisManagerFunctionProxy(mam); });
   fam.registerPass([&] { return LoopAnalysisManagerFunctionProxy(lam); });
   lam.registerPass([&] { return FunctionAnalysisManagerLoopProxy(fam); });
   cgam.registerPass([&] { return FunctionAnalysisManagerCGSCCProxy(); });

   FunctionPassManager fpm;
   fpm.addPass(SROAPass(SROAOptions::PreserveCFG));
   fpm.addPass(EarlyCSEPass(/*UseMemorySSA=*/false));
   fpm.addPass(InstCombinePass());   /* VerifyFixpoint is off by default */
   fpm.addPass(DSEPass());
   fpm.addPass(LowerSwitchPass());
   fpm.addPass(SimplifyCFGPass());
   if (module_uses_simdgroup_matrix(*m) && mf_air_matrix_unroll_enabled() && !getenv("MFCS_NO_MATRIX_UNROLL")) {
      fpm.addPass(LoopSimplifyPass());   /* preheaders/dedicated exits for trip counts */
      fpm.addPass(MarkMatrixLoopsForUnroll());
      fpm.addPass(LoopUnrollPass(LoopUnrollOptions(2, /*OnlyWhenForced=*/true, /*ForgetSCEV=*/false)));
      fpm.addPass(SROAPass(SROAOptions::PreserveCFG));
      fpm.addPass(EarlyCSEPass(/*UseMemorySSA=*/false));
      fpm.addPass(InstCombinePass());
      fpm.addPass(SimplifyCFGPass());
      fpm.addPass(LowerSwitchPass());   /* SimplifyCFG turns compare chains back into switches */
      fpm.addPass(FoldMatrixLaneShuffles());
   }

   ModulePassManager mpm;
   mpm.addPass(GlobalOptPass());
   mpm.addPass(AlwaysInlinerPass());
   mpm.addPass(createModuleToPostOrderCGSCCPassAdaptor(InlinerPass()));
   mpm.addPass(createModuleToFunctionPassAdaptor(std::move(fpm)));
   mpm.run(*m, mam);
   return 1;
}

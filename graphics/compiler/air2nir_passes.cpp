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
#include "llvm/IR/Module.h"
#include "llvm/IR/PassInstrumentation.h"
#include "llvm/IR/PassManager.h"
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
   if (module_uses_simdgroup_matrix(*m) && !getenv("MFCS_NO_MATRIX_UNROLL")) {
      fpm.addPass(LoopSimplifyPass());   /* preheaders/dedicated exits for trip counts */
      fpm.addPass(MarkMatrixLoopsForUnroll());
      fpm.addPass(LoopUnrollPass(LoopUnrollOptions(2, /*OnlyWhenForced=*/true, /*ForgetSCEV=*/false)));
      fpm.addPass(SROAPass(SROAOptions::PreserveCFG));
      fpm.addPass(EarlyCSEPass(/*UseMemorySSA=*/false));
      fpm.addPass(InstCombinePass());
      fpm.addPass(SimplifyCFGPass());
      fpm.addPass(LowerSwitchPass());   /* SimplifyCFG turns compare chains back into switches */
   }

   ModulePassManager mpm;
   mpm.addPass(GlobalOptPass());
   mpm.addPass(AlwaysInlinerPass());
   mpm.addPass(createModuleToPostOrderCGSCCPassAdaptor(InlinerPass()));
   mpm.addPass(createModuleToFunctionPassAdaptor(std::move(fpm)));
   mpm.run(*m, mam);
   return 1;
}

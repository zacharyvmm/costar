// YIELD_ON_VOLATILE for Clang: an LLVM pass that counts volatile and atomic
// loads down, and calls costar_loads_spent() when the count reaches 0
// (ports/common/busy_poll.c).
//
//     x = *flag;      →      if (--costar_loads_left <= 0) costar_loads_spent();
//                            x = *flag;
//
// A busy loop on a flag then lets time pass and interrupts in.  The pass runs
// last, so it doesn't get in the way of other optimizations, and what isn't
// optimized away is counted the same way at every level.
//
// cmake/CostarYieldPlugin.cmake builds it for the compiler in use and passes
// it to Clang with -fpass-plugin.
#include "llvm/IR/IRBuilder.h"
#include "llvm/IR/InstIterator.h"
#include "llvm/IR/MDBuilder.h"
#include "llvm/IR/Module.h"
#include "llvm/Passes/PassBuilder.h"
#if __has_include("llvm/Plugins/PassPlugin.h")
#include "llvm/Plugins/PassPlugin.h"  // LLVM 22 moved it
#else
#include "llvm/Passes/PassPlugin.h"
#endif
#include "llvm/Transforms/Utils/BasicBlockUtils.h"

using namespace llvm;

namespace {

bool reads_shared_memory(const Instruction& instruction) {
  if (const auto* load = dyn_cast<LoadInst>(&instruction)) return load->isVolatile() || load->isAtomic();
  if (const auto* copy = dyn_cast<MemTransferInst>(&instruction)) return copy->isVolatile();  // a volatile struct
  if (const auto* update = dyn_cast<AtomicRMWInst>(&instruction)) {  // spin locks
    // but not coverage counters (COSTAR_COVERAGE updates them atomically)
    return !update->getPointerOperand()->stripInBoundsOffsets()->getName().starts_with("__llvm_");
  }
  return isa<AtomicCmpXchgInst>(instruction);
}

struct YieldPass : PassInfoMixin<YieldPass> {
  static bool isRequired() { return true; }  // also in functions marked optnone

  PreservedAnalyses run(Module& module, ModuleAnalysisManager&) {
    SmallVector<Instruction*, 64> loads;
    for (Function& function : module) {
      for (Instruction& instruction : instructions(function)) {
        if (reads_shared_memory(instruction)) loads.push_back(&instruction);
      }
    }
    if (loads.empty()) return PreservedAnalyses::all();

    LLVMContext& context = module.getContext();
    Type* int_type = Type::getInt32Ty(context);
    // Hidden: they are the image's own, and need no indirection.
    auto* left = cast<GlobalVariable>(module.getOrInsertGlobal("costar_loads_left", int_type));
    left->setVisibility(GlobalValue::HiddenVisibility);
    FunctionCallee spent = module.getOrInsertFunction("costar_loads_spent", Type::getVoidTy(context));
    cast<Function>(spent.getCallee())->setVisibility(GlobalValue::HiddenVisibility);
    MDNode* unlikely = MDBuilder(context).createBranchWeights(1, 63);

    for (Instruction* load : loads) {
      IRBuilder<> before(load);
      Value* count = before.CreateSub(before.CreateLoad(int_type, left), before.getInt32(1));
      before.CreateStore(count, left);
      Value* reached_zero = before.CreateICmpSLE(count, before.getInt32(0));
      Instruction* then = SplitBlockAndInsertIfThen(reached_zero, load, /*Unreachable=*/false, unlikely);
      IRBuilder<>(then).CreateCall(spent);
    }
    return PreservedAnalyses::none();
  }
};

}  // namespace

extern "C" LLVM_ATTRIBUTE_WEAK PassPluginLibraryInfo llvmGetPassPluginInfo() {
  return {LLVM_PLUGIN_API_VERSION, "costar-yield", "1", [](PassBuilder& builder) {
            // LLVM 20 added a third argument.
            builder.registerOptimizerLastEPCallback(
                [](ModulePassManager& passes, auto...) { passes.addPass(YieldPass()); });
          }};
}

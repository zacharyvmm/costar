// YIELD_ON_VOLATILE for GCC: the same pass as llvm.cpp, as a GCC plugin.
//
//     x = *flag;      →      if (--costar_loads_left <= 0) costar_loads_spent();
//                            x = *flag;
//
// cmake/CostarYieldPlugin.cmake builds it for the compiler in use and passes
// it to GCC with -fplugin.  Only the compiler loads it: neither it nor GCC's
// headers become part of an image.
#include "gcc-plugin.h"
#include "plugin-version.h"

#include "tree.h"
#include "tree-pass.h"
#include "context.h"
#include "gimple.h"
#include "gimple-iterator.h"
#include "gimple-walk.h"
#include "gimple-ssa.h"
#include "internal-fn.h"
#include "basic-block.h"
#include "cfg.h"
#include "cfghooks.h"
#include "cfgloop.h"
#include "ssa.h"
#include "stringpool.h"
#include "tree-cfg.h"
#include "tree-into-ssa.h"
#include "tree-ssanames.h"

// GCC loads no plugin without this statement that its licence allows it
// (costar's does).
int plugin_is_GPL_compatible;

namespace {

GTY(()) tree loads_left;   // extern int costar_loads_left;
GTY(()) tree loads_spent;  // extern void costar_loads_spent(void);

// Hidden: they are the image's own, and need no indirection.
void hide(tree declaration) {
  DECL_VISIBILITY(declaration) = VISIBILITY_HIDDEN;
  DECL_VISIBILITY_SPECIFIED(declaration) = 1;
}

void declare_counter() {
  if (loads_left != NULL_TREE) return;
  loads_left = build_decl(UNKNOWN_LOCATION, VAR_DECL, get_identifier("costar_loads_left"), integer_type_node);
  TREE_PUBLIC(loads_left) = 1;
  DECL_EXTERNAL(loads_left) = 1;
  DECL_ARTIFICIAL(loads_left) = 1;
  TREE_USED(loads_left) = 1;
  hide(loads_left);
  loads_spent = build_fn_decl("costar_loads_spent", build_function_type_list(void_type_node, NULL_TREE));
  hide(loads_spent);
}

bool is_volatile_load(gimple*, tree, tree operand, void*) { return TREE_THIS_VOLATILE(operand); }

// gcov's counters (COSTAR_COVERAGE updates them atomically), not the program's.
bool counts_coverage(const gimple* call) {
  if (gimple_call_num_args(call) == 0) return false;
  tree address = gimple_call_arg(call, 0);
  if (TREE_CODE(address) != ADDR_EXPR) return false;
  tree object = get_base_address(TREE_OPERAND(address, 0));
  return object != NULL_TREE && VAR_P(object) && DECL_ARTIFICIAL(object);
}

// __atomic_* and __sync_* calls (C11 and C++ atomics become them) read
// memory, except for plain stores, clears and fences.
bool is_atomic_read(const gimple* statement) {
  if (!gimple_call_builtin_p(statement, BUILT_IN_NORMAL)) {
    // Calls GCC has already simplified, a bit test of a fetch_or() say.
    if (!gimple_call_internal_p(statement)) return false;
    return startswith(internal_fn_name(gimple_call_internal_fn(statement)), "ATOMIC_");
  }
  const char* name = IDENTIFIER_POINTER(DECL_NAME(gimple_call_fndecl(statement)));
  if (startswith(name, "__sync_")) {
    return strcmp(name, "__sync_synchronize") != 0 && !startswith(name, "__sync_lock_release");
  }
  if (!startswith(name, "__atomic_")) return false;
  for (const char* no_read : {"__atomic_store", "__atomic_clear", "__atomic_thread_fence", "__atomic_signal_fence",
                              "__atomic_always_lock_free", "__atomic_is_lock_free", "__atomic_feraiseexcept"}) {
    if (startswith(name, no_read)) return false;
  }
  return true;
}

bool reads_shared_memory(gimple* statement) {
  if (gimple_clobber_p(statement) || is_gimple_debug(statement)) return false;
  if (is_gimple_call(statement) && is_atomic_read(statement)) return !counts_coverage(statement);
  return walk_stmt_load_store_ops(statement, nullptr, is_volatile_load, nullptr);
}

// if (--costar_loads_left <= 0) costar_loads_spent();
void count_before(gimple* load) {
  gimple_seq countdown = nullptr;
  tree before = make_ssa_name(integer_type_node);
  tree after = make_ssa_name(integer_type_node);
  gimple_seq_add_stmt(&countdown, gimple_build_assign(before, loads_left));
  gimple_seq_add_stmt(&countdown, gimple_build_assign(after, PLUS_EXPR, before, integer_minus_one_node));
  gimple_seq_add_stmt(&countdown, gimple_build_assign(loads_left, after));
  gcond* reached_zero = gimple_build_cond(LE_EXPR, after, integer_zero_node, NULL_TREE, NULL_TREE);
  gimple_seq_add_stmt(&countdown, reached_zero);
  gimple_stmt_iterator at = gsi_for_stmt(load);
  gsi_insert_seq_before(&at, countdown, GSI_SAME_STMT);

  // counting ─(very likely)→ loading;  counting → spent → loading
  basic_block counting = gimple_bb(load);
  edge to_loading = split_block(counting, reached_zero);
  basic_block loading = to_loading->dest;
  basic_block spent = create_empty_bb(counting);
  if (current_loops != nullptr) add_bb_to_loop(spent, counting->loop_father);
  to_loading->flags = (to_loading->flags & ~EDGE_FALLTHRU) | EDGE_FALSE_VALUE;
  edge to_spent = make_edge(counting, spent, EDGE_TRUE_VALUE);
  to_spent->probability = profile_probability::very_unlikely();
  to_loading->probability = to_spent->probability.invert();
  spent->count = to_spent->count();
  make_single_succ_edge(spent, loading, EDGE_FALLTHRU);
  gimple_stmt_iterator start = gsi_start_bb(spent);
  gsi_insert_after(&start, gimple_build_call(loads_spent, 0), GSI_NEW_STMT);
}

const pass_data kYield = {GIMPLE_PASS,
                          "costar_yield",
                          OPTGROUP_NONE,
                          TV_NONE,
                          PROP_ssa | PROP_cfg,
                          0,
                          0,
                          0,
                          TODO_update_ssa_only_virtuals | TODO_cleanup_cfg};

struct YieldPass : gimple_opt_pass {
  explicit YieldPass(gcc::context* context) : gimple_opt_pass(kYield, context) {}

  unsigned execute(function* function) override {
    auto_vec<gimple*> loads;
    basic_block block;
    FOR_EACH_BB_FN(block, function) {
      for (auto at = gsi_start_bb(block); !gsi_end_p(at); gsi_next(&at)) {
        if (reads_shared_memory(gsi_stmt(at))) loads.safe_push(gsi_stmt(at));
      }
    }
    if (loads.is_empty()) return 0;
    declare_counter();
    for (gimple* load : loads) count_before(load);
    free_dominance_info(CDI_DOMINATORS);
    free_dominance_info(CDI_POST_DOMINATORS);
    mark_virtual_operands_for_renaming(function);
    return 0;
  }
};

const ggc_root_tab kRoots[] = {{&loads_left, 1, sizeof(tree), &gt_ggc_mx_tree_node, nullptr},
                               {&loads_spent, 1, sizeof(tree), &gt_ggc_mx_tree_node, nullptr},
                               LAST_GGC_ROOT_TAB};

}  // namespace

int plugin_init(plugin_name_args* plugin, plugin_gcc_version* version) {
  // A plugin works in the very compiler it was built for.
  if (!plugin_default_version_check(version, &gcc_version)) return 1;
  // After GCC's own optimizations; "optimized" is the last pass before RTL, at every level.
  register_pass_info where = {new YieldPass(g), "optimized", 1, PASS_POS_INSERT_AFTER};
  register_callback(plugin->base_name, PLUGIN_REGISTER_GGC_ROOTS, nullptr, const_cast<ggc_root_tab*>(kRoots));
  register_callback(plugin->base_name, PLUGIN_PASS_MANAGER_SETUP, nullptr, &where);
  return 0;
}

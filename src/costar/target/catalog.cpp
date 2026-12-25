// The core and peripheral types a board can name.  Each family adds its own
// here, in one line, through a function declared in its header.
#include "costar/target/arm/cortex_m.hpp"
#include "costar/target/arm/stellaris.hpp"
#include "costar/target/board.hpp"
#include "costar/target/riscv/hart.hpp"

namespace costar::target {

const Catalog& catalog() {
  static const Catalog all = [] {
    Catalog types;
    arm::add_core_types(types.cores);
    arm::add_stellaris_types(types.peripherals);
    riscv::add_types(types);
    return types;
  }();
  return all;
}

}  // namespace costar::target

// The core and peripheral types a board can name.  Each family adds its own
// here, in one line, through a function declared in its header.
#include "costar/target/arm/cortex_m.hpp"
#include "costar/target/arm/stellaris.hpp"
#include "costar/target/board.hpp"
#include "costar/target/riscv/hart.hpp"
#include "costar/target/nrf/model.hpp"
#include "costar/target/rp2040/model.hpp"
#include "costar/target/stm32/model.hpp"
#include "costar/target/stub.hpp"

namespace costar::target {

const Catalog& catalog() {
  static const Catalog all = [] {
    Catalog types;
    nrf::add_types(types.peripherals);
    rp2040::add_types(types.peripherals);
    stm32::add_types(types.peripherals);
    arm::add_core_types(types.cores);
    arm::add_stellaris_types(types.peripherals);
    riscv::add_types(types);
    types.peripherals["stub"] = make_stub;
    return types;
  }();
  return all;
}

}  // namespace costar::target

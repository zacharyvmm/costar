// The core and peripheral types a board can name.  Each family adds its own
// here, in one line, through a function declared in its header.
#include "costar/target/board.hpp"

namespace costar::target {

const Catalog& catalog() {
  static const Catalog all = [] {
    Catalog types;
    return types;
  }();
  return all;
}

}  // namespace costar::target

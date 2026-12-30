#pragma once

#include <cstdint>
#include <string_view>

namespace costar::target::riscv {

// The extensions a core has, named as in the RISC-V specifications.  Zicsr and
// Zifencei are always there: older ISA strings don't mention them.
struct Isa {
  bool embedded = false;  // RV32E: x0 to x15
  bool mul = false;       // Zmmul
  bool div = false;       // the rest of M
  bool amo = false;       // Zaamo
  bool lrsc = false;      // Zalrsc
  bool f = false;
  bool d = false;
  bool zca = false;  // C without its floating-point loads and stores
  bool zcf = false;
  bool zcd = false;
  bool zcb = false;
  bool zcmp = false;
  bool zicond = false;
  bool zba = false;
  bool zbb = false;
  bool zbc = false;
  bool zbs = false;
  bool zbkb = false;
  // Not ratified extensions but what a vendor's cores add: CSRs, for the most
  // part (hart.hpp says which).
  bool xvexriscv = false;
  bool xandes = false;
  bool user = true;  // user mode, and with it PMP's use; not part of the ISA string

  // What misa reads.
  uint32_t misa() const;
};

// An ISA string: "rv32imac_zicsr_zba".  Throws std::invalid_argument, naming
// the extension, for one costar doesn't implement.
Isa parse_isa(std::string_view text);

}  // namespace costar::target::riscv

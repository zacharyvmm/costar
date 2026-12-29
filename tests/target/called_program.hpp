#pragma once

#include "costar/target/image_file.hpp"
#include "riscv_program.hpp"

// A program with functions, for the tests of hooks and profiles: main calls
// work(n), with n from 1 to 5, and stores what it returns at kData; work calls
// leaf(n), which returns n + 1, and adds 10.  Then main sleeps.  A timer
// interrupt at 200 ns (mtime has a tick each 100 ns) runs handler, which switches the timer off.
namespace costar::target::riscv::test {

inline constexpr uint32_t kWork = kCode + 0x100, kLeaf = kCode + 0x200, kTimer = kCode + 0x300;

inline Program called_program() {
  Program program;
  program.li(sp, kData + 0x1000).li(t0, kTimer)({csrw(kMtvec, t0)});
  program.li(t0, kClint + 0x4000).li(t1, 2)({sw(t1, t0, 0), sw(zero, t0, 4)});  // mtimecmp
  program.li(t0, 0x80)({csrw(kMie, t0), addi(t0, zero, 8), csrw(kMstatus, t0)});
  program.li(s0, 0).li(s1, kData).li(s2, kWork);
  program({addi(s0, s0, 1), addi(a0, s0, 0), jalr(ra, s2), sw(a0, s1, 0), addi(t0, zero, 5), bne(s0, t0, -20), kWfi, kSelf});
  program.at(kWork)({addi(sp, sp, -16), sw(ra, sp, 12)});
  program.li(t0, kLeaf)({jalr(ra, t0), addi(a0, a0, 10), lw(ra, sp, 12), addi(sp, sp, 16), jalr(zero, ra)});
  program.at(kLeaf)({addi(a0, a0, 1), jalr(zero, ra)});
  program.at(kTimer).li(t0, kClint + 0x4000)({addi(t1, zero, -1), sw(t1, t0, 4), kMret});
  return program;
}

inline Firmware called_firmware() {
  using Kind = ElfImage::Symbol::Kind;
  Firmware firmware{.image = called_program().image(), .elfs = {}};
  firmware.image.machine = ElfImage::kRiscv;
  firmware.image.symbols = {{"main", kCode, 0x100, Kind::Function},
                            {"work", kWork, 0x24, Kind::Function},
                            {"leaf", kLeaf, 8, Kind::Function},
                            {"handler", kTimer, 0x20, Kind::Function},
                            {"result", kData, 4, Kind::Object}};
  return firmware;
}

}  // namespace costar::target::riscv::test

#pragma once

#include <cstdint>

namespace costar::target::arm {

// The registers instructions work on.  Plain data: translated code may keep a
// copy in locals while it runs and write it back before calling the core.
struct State {
  // r13 is the active stack pointer; r15 is the next instruction's address,
  // which instructions never read (see Insn); r[16] is always 0 (kZero).
  uint32_t r[17];
  // N is n's top bit, Z is set if z is 0, C is c (0 or 1), V is v's top bit.
  uint32_t n, z, c, v;
  uint32_t q;   // 0 or 1
  uint32_t ge;  // 4 bits
  uint32_t it;  // ITSTATE of the next instruction
  // The active stack pointer may not be set below this (0: no limit).
  uint32_t sp_limit;
  uint32_t fpscr;
  // Floating-point instructions may use the registers below at once: access
  // is enabled, an FP context exists and no lazy state is waiting to be saved.
  uint32_t fp_ready;
  uint32_t s[32];  // D<n> is s[2n] (low word) and s[2n + 1]
};

// What MRS and MSR call the special registers (SYSm).
namespace special {
enum Special : uint32_t {
  kIpsr = 5, kMsp = 8, kPsp = 9, kMspLimit = 10, kPspLimit = 11,
  kPrimask = 16, kBasepri = 17, kBasepriMax = 18, kFaultmask = 19, kControl = 20,
  kNonSecure = 0x80, kSpNonSecure = 0x98,
};
}  // namespace special

inline uint64_t read_d(const State& s, unsigned n) { return uint64_t{s.s[2 * n + 1]} << 32 | s.s[2 * n]; }
inline void write_d(State& s, unsigned n, uint64_t value) {
  s.s[2 * n] = static_cast<uint32_t>(value);
  s.s[2 * n + 1] = static_cast<uint32_t>(value >> 32);
}

// APSR's flags, in their place in the PSR.
inline uint32_t read_nzcv(const State& s) {
  return (s.n & 0x8000'0000) | (s.z == 0) << 30 | s.c << 29 | (s.v >> 31) << 28;
}
inline void write_nzcv(State& s, uint32_t psr) {
  s.n = psr;
  s.z = ~psr & 0x4000'0000;
  s.c = psr >> 29 & 1;
  s.v = psr << 3;
}

}  // namespace costar::target::arm

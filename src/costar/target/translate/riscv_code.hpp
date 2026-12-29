#pragma once

#include "costar/target/riscv/ops.hpp"
#include "costar/target/translate/runtime.hpp"

// What C++ generated from RISC-V firmware uses.  COSTAR_COMPRESSED says whether
// the core has compressed instructions.
namespace costar::target::riscv::generated {

using namespace translate;
using riscv::State;

// The host's stack grows downwards on every host.
#define STACK_IS_LOW(c) \
  (static_cast<const char*>(__builtin_frame_address(0)) < (c).stack_limit)
#define START(s)
#define L(reg) s.reg = g.reg;
#define S(reg) g.reg = s.reg;
// The operation `name` on the instruction `...` at `pc`.
#define RUN(name, pc, left, ...) ops::name(s, Insn{Op::name, __VA_ARGS__}, pc, named(Here{c, pc, left}))

COSTAR_RISCV_INLINE bool stopped(Next how) { return how != Next::Sequential && how != Next::Jump; }
COSTAR_RISCV_INLINE bool undone(Next how) { return how == Next::Trap; }
COSTAR_RISCV_INLINE uint64_t why(Next) { return kTrapped; }
COSTAR_RISCV_INLINE bool taken(Next how) { return how == Next::Jump; }
COSTAR_RISCV_INLINE uint32_t next_pc(const State& s) { return s.pc; }

// The Env of ops.hpp: one instruction, at `pc`, with `left` cycles before it.
struct Here {
  Context& c;
  uint32_t pc;
  uint64_t left;

  static Next next_after(Outcome outcome) {
    if (outcome == Outcome::Done) return Next::Sequential;
    return outcome == Outcome::Leave ? Next::Leave : Next::Trap;
  }

  template <class T>
  COSTAR_RISCV_INLINE Next load(uint32_t address, uint32_t& value, int more = 0) const {
    const uint8_t* host = find_aligned<T>(c.ram, address);
    if (host == nullptr) host = find_aligned<T>(c.rom, address);
    if (host != nullptr) [[likely]] {
      T direct;
      std::memcpy(&direct, host, sizeof direct);
      value = direct;
      return Next::Sequential;
    }
    const Loaded loaded = c.load(c, address, sizeof(T) | static_cast<uint32_t>(more) << 16, pc, left);
    value = loaded.value;
    return next_after(loaded.outcome);
  }

  template <class T>
  COSTAR_RISCV_INLINE Next store(uint32_t address, uint32_t value, int more = 0) const {
    if (uint8_t* host = find_aligned<T>(c.ram, address)) [[likely]] {
      const T direct = static_cast<T>(value);
      std::memcpy(host, &direct, sizeof direct);
      return Next::Sequential;
    }
    return next_after(c.store(c, address, sizeof(T) | static_cast<uint32_t>(more) << 16, value, pc, left));
  }

  template <class F>
  COSTAR_RISCV_INLINE Next atomic(uint32_t address, uint32_t& old, F update) const {
    if (uint8_t* host = find_aligned<uint32_t>(c.ram, address)) [[likely]] {
      uint32_t before;
      std::memcpy(&before, host, sizeof before);
      const uint32_t after = update(before);
      std::memcpy(host, &after, sizeof after);
      old = before;
      return Next::Sequential;
    }
    const Loaded loaded = c.load(c, address, kForAtomic, pc, left);
    if (loaded.outcome == Outcome::Trapped) return Next::Trap;
    old = loaded.value;
    return next_after(c.store(c, address, sizeof(uint32_t), update(loaded.value), pc, left));
  }

  Next raise(Cause cause, uint32_t value) const {
    c.raise(c, static_cast<uint32_t>(cause), value);
    return Next::Trap;
  }
  Next illegal(const Insn& insn) const { return raise(Cause::IllegalInstruction, insn.bits); }
  static constexpr bool misaligned_target(uint32_t address) { return (address & 2) != 0 && !COSTAR_COMPRESSED; }

  // Context::load's `how`: the size, or this for the first half of an atomic,
  // with `more` in the upper half.
  static constexpr uint32_t kForAtomic = 0x100;
};

// Operations take their Env by reference.  It lives until they return.
COSTAR_RISCV_INLINE Here& named(Here&& here) { return here; }

}  // namespace costar::target::riscv::generated

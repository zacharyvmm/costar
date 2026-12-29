#pragma once

#include "costar/target/arm/ops.hpp"
#include "costar/target/translate/runtime.hpp"

// What C++ generated from Arm firmware uses.
namespace costar::target::arm::generated {

using namespace translate;
using arm::State;

// The host's stack grows downwards on every host.
#define STACK_IS_LOW(c) (static_cast<const char*>(__builtin_frame_address(0)) < (c).stack_limit)
#define START(s) s.sp_limit = 0  // loaded if the core has them
#define L(reg) s.reg = g.reg;
#define S(reg) g.reg = s.reg;
// The operation `name` on the instruction `...` at `pc`.
#define RUN(name, pc, left, ...) run<Op::name, false>(Here{s, c, pc, left}, INSTRUCTION(name, __VA_ARGS__))
// One that goes where its result says.
#define RUN_JUMP(name, pc, left, ...) run<Op::name, true>(Here{s, c, pc, left}, INSTRUCTION(name, __VA_ARGS__))
// One that accesses a block, which is a constant: see ops.hpp.
#define RUN_BLOCK(name, block, pc, left, ...) \
  run<Op::name, false>(HereWithBlock<block>{{s, c, pc, left}}, INSTRUCTION(name, __VA_ARGS__))
#define RUN_BLOCK_JUMP(name, block, pc, left, ...) \
  run<Op::name, true>(HereWithBlock<block>{{s, c, pc, left}}, INSTRUCTION(name, __VA_ARGS__))
// The flags that it has set, from registers in `state`.
#define FLAGS_AFTER(name, state, ...) flags_after<Op::name>(state, INSTRUCTION(name, __VA_ARGS__))
#define FLAGS_RARELY(name, state, ...) flags_rarely<Op::name>(state, INSTRUCTION(name, __VA_ARGS__))
// Compilers take longer for one that isn't static.
#define INSTRUCTION(name, ...) (*({ static constexpr Insn insn{.op = Op::name, __VA_ARGS__}; &insn; }))

#define COSTAR_INLINED __attribute__((always_inline))

enum class How : uint8_t {
  Next,
  Branch,
  // The same, but the core has to look for interrupts and requests.
  Leave,
  LeaveBranch,
  Fault,  // an exception is pending
  Bail,   // nothing has happened: the interpreter has to execute it
};
COSTAR_ALWAYS_INLINE bool stopped(How how) { return how > How::Branch; }
COSTAR_ALWAYS_INLINE bool undone(How how) { return how >= How::Fault; }
COSTAR_ALWAYS_INLINE uint64_t why(How how) { return how == How::Fault ? kTrapped : 0; }
COSTAR_ALWAYS_INLINE bool taken(How how) { return how == How::Branch; }
COSTAR_ALWAYS_INLINE uint32_t next_pc(const State& s) { return s.r[15]; }

// The Cpu of ops.hpp: one instruction, at `pc`, with `left` cycles before it.
struct Here {
  State& s;
  Context& c;
  uint32_t pc;
  uint64_t left;
  bool on_stack = false;  // its accesses are to the stack: their base is SP
  bool leave = false, bail = false;

  COSTAR_ALWAYS_INLINE uint32_t next(const Insn& i) const { return pc + i.length; }

  template <unsigned size>
  using Unit = std::conditional_t<size == 4, uint32_t, std::conditional_t<size == 2, uint16_t, uint8_t>>;

  // Unaligned accesses are the core's: it knows whether they fault.
  template <unsigned size>
  COSTAR_ALWAYS_INLINE const uint8_t* readable(uint32_t address) const {
    if (on_stack) return find_aligned<Unit<size>>(c.stack, address);
    const uint8_t* host = find_aligned<Unit<size>>(c.ram, address);
    return host != nullptr ? host : find_aligned<Unit<size>>(c.rom, address);
  }

  template <unsigned size>
  COSTAR_ALWAYS_INLINE bool load(uint32_t address, uint32_t& value, unsigned flags) {
    const uint8_t* host = (flags & Insn::kUnprivileged) == 0 ? readable<size>(address) : nullptr;
    if (host != nullptr) [[likely]] {
      Unit<size> direct;
      std::memcpy(&direct, host, size);
      value = direct;
      return true;
    }
    const Loaded loaded = c.load(c, address, size | flags << 8, pc, left);
    value = loaded.value;
    return done(loaded.outcome);
  }

  template <unsigned size>
  COSTAR_ALWAYS_INLINE bool store(uint32_t address, uint32_t value, unsigned flags) {
    const Window& window = on_stack ? c.stack : c.ram;
    uint8_t* host = (flags & Insn::kUnprivileged) == 0 ? find_aligned<Unit<size>>(window, address) : nullptr;
    if (host != nullptr) [[likely]] {
      const auto direct = static_cast<Unit<size>>(value);
      std::memcpy(host, &direct, size);
      return true;
    }
    return done(c.store(c, address, size | flags << 8, value, pc, left));
  }

  // `values` has to stay out of memory if it can, so only a copy is shown to
  // the core.
  template <unsigned count>
  COSTAR_ALWAYS_INLINE bool load_block(uint32_t address, uint32_t* values) {
    const uint8_t* host = find_block(on_stack ? c.stack : c.ram, address, count);
    if (host != nullptr) [[likely]] {
      return each<count>([&](unsigned n) COSTAR_INLINED { return std::memcpy(&values[n], host + 4 * n, 4) != nullptr; });
    }
    uint32_t copy[count];
    const Outcome outcome = c.load_block(c, address, copy, count, pc, left);
    if (outcome == Outcome::Trapped) return false;
    each<count>([&](unsigned n) COSTAR_INLINED { return values[n] = copy[n], true; });
    return done(outcome);
  }
  template <unsigned count>
  COSTAR_ALWAYS_INLINE bool store_block(uint32_t address, const uint32_t* values) {
    uint8_t* host = find_block(on_stack ? c.stack : c.ram, address, count);
    if (host != nullptr) [[likely]] {
      return each<count>([&](unsigned n) COSTAR_INLINED { return std::memcpy(host + 4 * n, &values[n], 4) != nullptr; });
    }
    uint32_t copy[count];
    each<count>([&](unsigned n) COSTAR_INLINED { return copy[n] = values[n], true; });
    return done(c.store_block(c, address, copy, count, pc, left));
  }

  template <class Access>
  COSTAR_ALWAYS_INLINE static bool sized(unsigned size, const Access& access) {
    return size == 4 ? access.template operator()<4>() : size == 2 ? access.template operator()<2>() : access.template operator()<1>();
  }
  COSTAR_ALWAYS_INLINE bool load_exclusive(uint32_t address, unsigned size, uint32_t& value) {
    if (c.other_cores) [[unlikely]] return rare() == Flow::Next;
    const auto access = [&]<unsigned bytes>() COSTAR_INLINED { return load<bytes>(address, value, Insn::kAligned); };
    if (!sized(size, access)) return false;
    *c.exclusive = 1;
    return true;
  }
  COSTAR_ALWAYS_INLINE bool store_exclusive(uint32_t address, unsigned size, uint32_t value, uint32_t& failed) {
    if ((address & (size - 1)) != 0 || c.other_cores) [[unlikely]] return rare() == Flow::Next;
    failed = *c.exclusive == 0;
    if (failed != 0) return true;
    const auto access = [&]<unsigned bytes>() COSTAR_INLINED { return store<bytes>(address, value, Insn::kAligned); };
    if (!sized(size, access)) return false;
    *c.exclusive = 0;
    return true;
  }
  COSTAR_ALWAYS_INLINE void clear_exclusive() { *c.exclusive = 0; }

  // Those that ArmFrontend doesn't leave to the core.
  COSTAR_ALWAYS_INLINE Flow read_special(uint32_t number, uint32_t& value) {
    value = c.read_special(c, number);
    return Flow::Next;
  }
  COSTAR_ALWAYS_INLINE Flow write_special(uint32_t number, unsigned, uint32_t value) {
    done(c.write_mask(c, number, value, pc, left));
    return Flow::Next;
  }
  COSTAR_ALWAYS_INLINE Flow change_masks(bool, bool, bool set) { return write_special(special::kPrimask, 0, set); }

  // The core has cut its budget short if it wants to go on after this
  // instruction, which may have more accesses to make.
  COSTAR_ALWAYS_INLINE bool done(Outcome outcome) {
    if (outcome == Outcome::Leave) {
      leave = true;
      left = 1;
    }
    return outcome != Outcome::Trapped;
  }

  // Rare: ops.hpp calls these before it has changed anything, except where
  // plain_jump() rules them out.
  Flow rare() {
    bail = true;
    return Flow::Fault;
  }
  Flow branch_exchange(uint32_t) { return rare(); }
  Flow leave_thumb(uint32_t) { return rare(); }
  Flow stack_overflow() { return rare(); }
  bool prepare_fp() { return rare() == Flow::Next; }
  bool divide_by_zero_traps() { return rare() == Flow::Fault; }
};

template <uint32_t block>
struct HereWithBlock : Here {
  static constexpr uint32_t kBlock = block;
};

// Whether a jump goes to Thumb code, and not out of an exception or a secure
// function.  Asked before the instruction is executed: ones that load their
// target change registers first.
template <Op name>
COSTAR_ALWAYS_INLINE bool plain_jump(const Here& here, const Insn& i) {
  // A call that isn't inlined would keep the registers in memory.
  const State& s = here.s;
  const auto plain = [](uint32_t target) COSTAR_INLINED { return (target & 1) != 0 && target < 0xFE00'0000; };
  const auto plain_at = [&](uint32_t address) COSTAR_INLINED {
    const uint8_t* host = here.readable<4>(address);
    if (host == nullptr) return false;
    uint32_t target;
    std::memcpy(&target, host, sizeof target);
    return plain(target);
  };
  if constexpr (name == Op::Bx) return plain(reg(s, i.rm));
  if constexpr (name == Op::Blx) return (reg(s, i.rm) & 1) != 0;
  if constexpr (name == Op::LdrImm) return plain_at(address_of(s, i).access);
  if constexpr (name == Op::LdrReg) return plain_at(reg(s, i.rn) + (reg(s, i.rm) << i.amount));
  if constexpr (name == Op::Ldm) {
    const auto words = static_cast<uint32_t>(std::popcount(i.imm));
    return plain_at(block_of(s, i, words).start + 4 * (words - 1));
  }
  return true;
}

template <Op name, bool jumps, class Cpu>
COSTAR_ALWAYS_INLINE How run(Cpu here, const Insn& i) {
  here.on_stack = i.rn == 13;
  if constexpr (jumps) {
    if (!plain_jump<name>(here, i)) [[unlikely]] return How::Bail;
  }
  switch (op(Is<name>{}, here, i)) {
    case Flow::Next: return here.leave ? How::Leave : How::Next;
    case Flow::Branch: return here.leave ? How::LeaveBranch : How::Branch;
    default: return here.bail ? How::Bail : How::Fault;
  }
}

struct Flags {
  uint32_t n, z, c, v;
};
// Those of a result that is still in a register.
COSTAR_ALWAYS_INLINE Flags flags_of(uint32_t result) { return {result, result, 0, 0}; }

// The same value, but the compiler doesn't know that.  If it did, it would take
// the flags from where they were set, and compute them there each time.
COSTAR_ALWAYS_INLINE uint32_t hidden(uint32_t value) {
  __asm__("" : "+r"(value));
  return value;
}

// What `name` has set, from the values in its registers: its operands, but the
// result where it has overwritten one.
template <Op name>
COSTAR_ALWAYS_INLINE Flags flags_from(uint32_t rd, uint32_t rn, uint32_t rm, const Insn& i) {
  struct Registers {
    State& s;
    Flow stack_overflow() { return Flow::Fault; }
  };
  constexpr bool adds = name == Op::AddImm || name == Op::AddReg, reverses = name == Op::RsbImm || name == Op::RsbReg;
  State before = {};
  if (i.rm != kZero) before.r[i.rm] = rm;
  if (i.rn != kZero) before.r[i.rn] = rn;
  if (i.rd != kZero && i.rd == i.rn) {
    const uint32_t b = i.rm != kZero ? second(before, i).value : i.imm;
    before.r[i.rn] = adds ? rd - b : reverses ? b - rd : rd + b;
  } else if (i.rd != kZero && i.rd == i.rm) {
    before.r[i.rm] = adds ? rd - rn : reverses ? rd + rn : rn - rd;
  }
  Registers registers{before};
  op(Is<name>{}, registers, i);
  return {before.n, before.z, before.c, before.v};
}
template <Op name>
COSTAR_ALWAYS_INLINE Flags flags_after(const State& s, const Insn& i) {
  return flags_from<name>(hidden(reg(s, i.rd)), hidden(reg(s, i.rn)), hidden(reg(s, i.rm)), i);
}
template <Op name>
[[gnu::noinline, gnu::cold]] Flags flags_from_copies(uint32_t rd, uint32_t rn, uint32_t rm, const Insn& i) {
  return flags_from<name>(rd, rn, rm, i);
}
template <Op name>
COSTAR_ALWAYS_INLINE Flags flags_rarely(const State& s, const Insn& i) {
  return flags_from_copies<name>(reg(s, i.rd), reg(s, i.rn), reg(s, i.rm), i);
}

// An instruction of an IT block did `how`: ITSTATE is what it was `before` if
// it has to be executed again.
COSTAR_ALWAYS_INLINE How in_block(State& s, How how, uint32_t before, uint32_t after) {
  s.it = undone(how) ? before : after;
  return how;
}

}  // namespace costar::target::arm::generated

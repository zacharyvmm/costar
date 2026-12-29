#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include "costar/target/arm/decode.hpp"
#include "costar/target/arm/state.hpp"
#include "costar/target/loops.hpp"

namespace costar::target::arm {

// What instructions use besides r0 to r14, as LoopRecorder's places.
enum Place : unsigned {
  kPlaceN = 16, kPlaceZ, kPlaceC, kPlaceV, kPlacePrimask, kPlaceFaultmask, kPlaceBasepri, kPlaceIpsr, kPlaceControl,
  kPlaceExclusive,
};

// Tells a LoopRecorder what each instruction of a turn does.
class Follower {
 public:
  Follower(LoopRecorder& recorder, const LoopHost& core) : recorder_(recorder), core_(core) {}

  // `i`, at `pc` and `at` cycles into the turn, is about to be executed.
  void before(const Insn& i, uint32_t pc, const State& s, uint64_t at);
  // It has been.  What it does that isn't a sum is taken from here.
  void after(const State& s);
  // The turn is over.
  void finish(const State& s);

  // Whether an instruction set PRIMASK or BASEPRI.
  bool changes_masks() const { return changes_masks_; }
  // Gives registers what a load put there, for a follower without a core.
  void put_loaded(State& s) const;

 private:
  // The two numbers whose difference, or sum, the flags are from.
  struct Compared {
    bool adds;
    Term a, b;
  };

  Term reg(const State& s, unsigned number);
  Term second(const Insn& i, const State& s);
  void carry(const State& s);
  void guard_condition(unsigned condition, const State& s);
  void set(unsigned number, const Term& term);
  void set_loaded(unsigned number, const Term& term);
  void set_flags(const Compared& compared, const Term& result);
  void set_nz(const Term& result);
  void take_result(unsigned place) { results_[result_count_++] = static_cast<uint8_t>(place); }
  void arithmetic(const Insn& i, const Compared& compared, bool keeps_result);
  void other(const Insn& i, const State& s);
  void jump(const Term& target);
  Term load(uint32_t address, unsigned size, bool is_signed = false);
  void store(uint32_t address, unsigned size, const Term& term);
  uint32_t address_of(const Insn& i, const State& s);
  void load_block(const Insn& i, const State& s);
  void store_block(const Insn& i, const State& s);
  void read_special(const Insn& i);
  void set_mask(const Insn& i, const State& s);
  Term place(unsigned number) { return recorder_.read(number, core_.read_place(number)); }

  LoopRecorder& recorder_;
  const LoopHost& core_;
  uint64_t at_ = 0;
  bool changes_masks_ = false;
  // Places that get what is in them after the instruction, in every turn.
  std::array<uint8_t, 8> results_{};
  unsigned result_count_ = 0;
  // Registers that were loaded, and what should be there.
  struct Loaded {
    unsigned number;
    uint32_t value;
  };
  std::vector<Loaded> loaded_;
  std::optional<Compared> carry_from_, overflow_from_;
  bool sign_from_too_ = false;  // N is from what V is from, not from a later instruction
};

// Whether a loop from `start` to the branch back at `branch` may be one that
// can be skipped, as far as its instructions tell; `code` is where it starts.
bool may_wait(const Isa& isa, uint32_t start, uint32_t branch, const uint8_t* code);

}  // namespace costar::target::arm

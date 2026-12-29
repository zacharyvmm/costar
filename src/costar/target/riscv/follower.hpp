#pragma once

#include <cstdint>
#include <optional>

#include "costar/target/loops.hpp"
#include "costar/target/riscv/ops.hpp"

namespace costar::target::riscv {

// What instructions use besides x1 to x31, as LoopRecorder's places.
enum Place : unsigned { kPlaceReservation = 33, kPlaceMstatus };

// Tells a LoopRecorder what each instruction of a turn does.
class Follower {
 public:
  Follower(LoopRecorder& recorder, const LoopHost& hart) : recorder_(recorder), hart_(hart) {}

  // `i`, at `pc` and `at` cycles into the turn, is about to be executed.
  void before(const Insn& i, uint32_t pc, const State& s, uint64_t at);
  // It has been.  What it does that isn't a sum is taken from here.
  void after(const State& s);

  // Whether an instruction wrote mstatus.
  bool changes_masks() const { return changes_masks_; }
  // Gives the register that was loaded what it gets, for a follower without a hart.
  void put_loaded(State& s) const;

 private:
  Term reg(const State& s, unsigned number);
  void set(unsigned number, const Term& term);
  void set_loaded(unsigned number, const Term& term);
  void set_result(unsigned place) { result_ = place; }
  Term load(uint32_t address, unsigned size, bool is_signed);
  void store(uint32_t address, unsigned size, const Term& term);
  void access_csr(const Insn& i, const State& s, uint64_t at);
  void atomic(const Insn& i, const State& s);

  LoopRecorder& recorder_;
  const LoopHost& hart_;
  uint64_t at_ = 0;
  bool changes_masks_ = false;
  // The place that gets what is in it after the instruction, in every turn.
  std::optional<unsigned> result_;
  struct Loaded {
    unsigned number;
    uint32_t value;
  };
  std::optional<Loaded> loaded_;
};

// Whether a loop from `start` to the branch back at `branch` may be one that
// can be skipped, as far as its instructions tell; `code` is where it starts.
bool may_wait(const Isa& isa, uint32_t start, uint32_t branch, const uint8_t* code);

}  // namespace costar::target::riscv

#include "costar/target/arm/follower.hpp"

#include <bit>
#include <cstring>

#include "costar/target/arm/ops.hpp"

namespace costar::target::arm {

namespace {

constexpr unsigned kSp = 13, kLr = 14, kPc = 15;

// Whether an operation that sets N and Z leaves the carry.
bool keeps_carry(const Insn& i) {
  using enum Op;
  switch (i.op) {
    case AndImm: case BicImm: case OrrImm: case OrnImm: case EorImm: case MovImm: case MvnImm: case TstImm: case TeqImm:
      return i.amount == kCarryKept;
    case AndReg: case BicReg: case OrrReg: case OrnReg: case EorReg: case MovReg: case MvnReg: case TstReg: case TeqReg:
      return i.shift == Shift::Lsl && i.amount == 0;
    case Mla: case Umull: case Smull: return true;
    default: return false;
  }
}

struct Access {
  unsigned size;
  bool is_signed;
};
Access access_of(Op op) {
  using enum Op;
  switch (op) {
    case LdrbImm: case LdrbReg: case StrbImm: case StrbReg: return {1, false};
    case LdrsbImm: case LdrsbReg: return {1, true};
    case LdrhImm: case LdrhReg: case StrhImm: case StrhReg: return {2, false};
    case LdrshImm: case LdrshReg: return {2, true};
    default: return {4, false};
  }
}

}  // namespace

// ── Registers and flags ───────────────────────────────────────────────

Term Follower::reg(const State& s, unsigned number) {
  return number == kZero ? LoopRecorder::constant(0) : recorder_.read(number, s.r[number]);
}

void Follower::set(unsigned number, const Term& term) {
  if (number == kZero) return;
  if (number == kSp) {  // its limit is checked, and its last bits are cleared
    recorder_.still(term);
    if ((term.value & 3) != 0) recorder_.fail();
  }
  recorder_.write(number, term);
}

void Follower::set_loaded(unsigned number, const Term& term) {
  set(number, term);
  if (number != kZero) loaded_.push_back({number, term.value});
}

// The second operand of a register form.
Term Follower::second(const Insn& i, const State& s) {
  const Term term = reg(s, i.rm);
  if (i.shift == Shift::Lsl) return recorder_.times(term, 1u << i.amount);
  recorder_.still(term);
  if (i.shift == Shift::Rrx) carry(s);
  return LoopRecorder::constant(arm::second(s, i).value);
}

// The carry is used: it has to be the same in every turn.
void Follower::carry(const State& s) {
  if (!carry_from_) {
    recorder_.still(recorder_.read(kPlaceC, s.c));
    return;
  }
  // a - b carries unless it borrows, a + b if a is above ~b.
  const auto& [adds, a, b] = *carry_from_;
  if (adds) recorder_.guard(Relation::Below, recorder_.subtract(LoopRecorder::constant(~0u), b), a);
  else recorder_.guard(Relation::Below, a, b);
}

// The condition is used: it has to have the same outcome in every turn.
void Follower::guard_condition(unsigned condition, const State& s) {
  const Term zero = LoopRecorder::constant(0);
  const auto z = [&] { recorder_.guard(Relation::Equal, recorder_.read(kPlaceZ, s.z), zero); };
  const auto n = [&] { recorder_.guard(Relation::Less, recorder_.read(kPlaceN, s.n), zero); };
  const auto v = [&] {
    if (overflow_from_) {
      recorder_.still(overflow_from_->a);
      recorder_.still(overflow_from_->b);
    } else {
      recorder_.still(recorder_.read(kPlaceV, s.v));
    }
  };
  switch (condition) {
    case 0: case 1: return z();
    case 2: case 3: return carry(s);
    case 4: case 5: return n();
    case 6: case 7: return v();
    case 8: case 9:
      carry(s);
      return z();
    case 10: case 11: case 12: case 13:
      if (condition >= 12) z();
      if (sign_from_too_ && !overflow_from_->adds) {  // after a - b, N differs from V if a < b
        return recorder_.guard(Relation::Less, overflow_from_->a, overflow_from_->b);
      }
      n();
      return v();
    default: return;
  }
}

void Follower::set_nz(const Term& result) {
  sign_from_too_ = false;
  recorder_.write(kPlaceN, result);
  recorder_.write(kPlaceZ, result);
}

// C and V aren't sums: whoever uses them looks at what they are from.
void Follower::set_flags(const Compared& compared, const Term& result) {
  set_nz(result);
  carry_from_ = overflow_from_ = compared;
  sign_from_too_ = true;
  recorder_.write(kPlaceC, {});
  recorder_.write(kPlaceV, {});
}

void Follower::arithmetic(const Insn& i, const Compared& compared, bool keeps_result) {
  const Term result =
      compared.adds ? recorder_.add(compared.a, compared.b) : recorder_.subtract(compared.a, compared.b);
  if (i.has(Insn::kSetFlags) || !keeps_result) set_flags(compared, result);
  if (keeps_result) set(i.rd, result);
}

// An operation whose result is no sum of its operands: they have to be the
// same in every turn, and then so is what comes out.
void Follower::other(const Insn& i, const State& s) {
  using enum Op;
  recorder_.still(reg(s, i.rn));
  recorder_.still(reg(s, i.rm));
  const bool with_carry = i.op == AdcImm || i.op == AdcReg || i.op == SbcImm || i.op == SbcReg;
  const bool shifts = i.op == LslReg || i.op == LsrReg || i.op == AsrReg || i.op == RorReg;
  const bool only_flags = i.op == TstImm || i.op == TstReg || i.op == TeqImm || i.op == TeqReg;
  const bool sets_flags = i.has(Insn::kSetFlags) || only_flags;
  // Shifted by 0, a register form leaves the carry.
  if (with_carry || i.shift == Shift::Rrx || (shifts && sets_flags)) carry(s);
  if (i.op == MovTop || i.op == Bfi) recorder_.still(reg(s, i.rd));
  if (i.op == Mla || i.op == Mls) recorder_.still(reg(s, i.ra));

  if (!only_flags) {
    if (i.rd >= kSp && i.rd != kLr) return recorder_.fail();
    take_result(i.rd);
  }
  if (i.op == Umull || i.op == Smull) {
    if (i.ra >= kSp && i.ra != kLr) return recorder_.fail();
    take_result(i.ra);
  }
  if (!sets_flags) return;
  sign_from_too_ = false;
  take_result(kPlaceN);
  take_result(kPlaceZ);
  if (keeps_carry(i)) return;
  carry_from_.reset();
  take_result(kPlaceC);
  if (!with_carry) return;
  overflow_from_.reset();
  take_result(kPlaceV);
}

// ── Memory ────────────────────────────────────────────────────────────

Term Follower::load(uint32_t address, unsigned size, bool is_signed) {
  if (address % size != 0) recorder_.fail();
  if (recorder_.failed()) return {};
  Term term;
  if (const uint8_t* const memory = core_.readable(address, size)) {
    uint32_t value = 0;
    std::memcpy(&value, memory, size);
    term = recorder_.load(address, size, value);
  } else if (const std::optional<SteadyRegister> found = core_.steady(address, size)) {
    term = recorder_.load_device(address, size, *found, at_);
  } else {
    recorder_.fail();
    return {};
  }
  if (!is_signed) return term;
  const uint32_t value = recorder_.still(term), sign = 1u << (8 * size - 1);
  return LoopRecorder::constant((value ^ sign) - sign);
}

void Follower::store(uint32_t address, unsigned size, const Term& term) {
  if (address % size != 0 || core_.writable(address, size) == nullptr) return recorder_.fail();
  recorder_.store(address, size, term);
}

uint32_t Follower::address_of(const Insn& i, const State& s) {
  if (i.has(Insn::kUnprivileged)) recorder_.fail();
  if (i.rm != kZero) return recorder_.still(reg(s, i.rn)) + (recorder_.still(reg(s, i.rm)) << i.amount);
  const uint32_t base = recorder_.still(reg(s, i.rn));
  if (i.has(Insn::kWriteback)) set(i.rn, LoopRecorder::constant(base + i.imm));
  return i.has(Insn::kPreIndex) ? base + i.imm : base;
}

void Follower::load_block(const Insn& i, const State& s) {
  const auto [start, updated] = block_of(s, i, static_cast<uint32_t>(std::popcount(i.imm)));
  recorder_.still(reg(s, i.rn));
  if (i.has(Insn::kWriteback)) set(i.rn, LoopRecorder::constant(updated));
  uint32_t address = start;
  for (uint32_t list = i.imm; list != 0; list &= list - 1, address += 4) {
    const auto number = static_cast<unsigned>(std::countr_zero(list));
    const Term value = load(address, 4);
    if (number == kPc) jump(value);
    else set_loaded(number, value);
  }
}

void Follower::store_block(const Insn& i, const State& s) {
  const auto [start, updated] = block_of(s, i, static_cast<uint32_t>(std::popcount(i.imm)));
  recorder_.still(reg(s, i.rn));
  uint32_t address = start;
  for (uint32_t list = i.imm; list != 0; list &= list - 1, address += 4) {
    store(address, 4, reg(s, static_cast<unsigned>(std::countr_zero(list))));
  }
  if (i.has(Insn::kWriteback)) set(i.rn, LoopRecorder::constant(updated));
}

// ── The rest ──────────────────────────────────────────────────────────

// To an address that says no more than where to go.
void Follower::jump(const Term& target) {
  recorder_.still(target);
  if ((target.value & 1) == 0 || target.value >= 0xFE00'0000) recorder_.fail();
}

void Follower::read_special(const Insn& i) {
  switch (i.imm) {
    case 5: return set_loaded(i.rd, place(kPlaceIpsr));
    case 16: return set_loaded(i.rd, place(kPlacePrimask));
    case 17: case 18: return set_loaded(i.rd, place(kPlaceBasepri));
    case 19: return set_loaded(i.rd, place(kPlaceFaultmask));
    case 20: return set_loaded(i.rd, place(kPlaceControl));
    default: return recorder_.fail();
  }
}

// PRIMASK and BASEPRI, which matter to nothing but interrupts and each other.
void Follower::set_mask(const Insn& i, const State& s) {
  changes_masks_ = true;
  for (const unsigned number : {kPlacePrimask, kPlaceFaultmask, kPlaceBasepri, kPlaceIpsr, kPlaceControl}) {
    recorder_.still(place(number));
  }
  if (i.op == Op::Cps) {
    if ((i.imm & 1) != 0) return recorder_.fail();
    return take_result(kPlacePrimask);
  }
  recorder_.still(reg(s, i.rn));
  if (i.imm == 16) return take_result(kPlacePrimask);
  if (i.imm == 17 || i.imm == 18) return take_result(kPlaceBasepri);
  recorder_.fail();
}

void Follower::before(const Insn& i, uint32_t pc, const State& s, uint64_t at) {
  at_ = at;
  result_count_ = 0;
  loaded_.clear();
  if (i.cond != kAlways) {
    guard_condition(i.cond, s);
    if (!passed(s, i.cond)) return;
  }
  const auto constant = [](uint32_t value) { return LoopRecorder::constant(value); };
  const bool sets_flags = i.has(Insn::kSetFlags);
  const auto [size, is_signed] = access_of(i.op);
  using enum Op;
  switch (i.op) {
    case Nop: case It: case B: return;

    // ── Sums ────────────────────────────────────────────────────────
    case MovImm:
      set(i.rd, constant(i.imm));
      if (!sets_flags) return;
      set_nz(constant(i.imm));
      if (keeps_carry(i)) return;
      carry_from_.reset();
      return recorder_.write(kPlaceC, constant(i.amount));
    case MovReg:
      if (sets_flags && !keeps_carry(i)) return other(i, s);
      set(i.rd, second(i, s));
      if (sets_flags) set_nz(reg(s, i.rm));
      return;
    case AddImm: return arithmetic(i, {true, reg(s, i.rn), constant(i.imm)}, true);
    case AddReg: return arithmetic(i, {true, reg(s, i.rn), second(i, s)}, true);
    case SubImm: return arithmetic(i, {false, reg(s, i.rn), constant(i.imm)}, true);
    case SubReg: return arithmetic(i, {false, reg(s, i.rn), second(i, s)}, true);
    case RsbImm: return arithmetic(i, {false, constant(i.imm), reg(s, i.rn)}, true);
    case RsbReg: return arithmetic(i, {false, second(i, s), reg(s, i.rn)}, true);
    case CmpImm: return arithmetic(i, {false, reg(s, i.rn), constant(i.imm)}, false);
    case CmpReg: return arithmetic(i, {false, reg(s, i.rn), second(i, s)}, false);
    case CmnImm: return arithmetic(i, {true, reg(s, i.rn), constant(i.imm)}, false);
    case CmnReg: return arithmetic(i, {true, reg(s, i.rn), second(i, s)}, false);

    // ── Memory ──────────────────────────────────────────────────────
    case LdrImm: case LdrbImm: case LdrhImm: case LdrsbImm: case LdrshImm:
    case LdrReg: case LdrbReg: case LdrhReg: case LdrsbReg: case LdrshReg: {
      const Term value = load(address_of(i, s), size, is_signed);
      return i.rd == kPc ? jump(value) : set_loaded(i.rd, value);
    }
    case StrImm: case StrbImm: case StrhImm: case StrReg: case StrbReg: case StrhReg: {
      const Term value = reg(s, i.rd);
      return store(address_of(i, s), size, value);
    }
    case Ldrd: {
      const uint32_t address = address_of(i, s);
      const Term first = load(address, 4), next = load(address + 4, 4);
      set_loaded(i.rd, first);
      return set_loaded(i.ra, next);
    }
    case Strd: {
      const Term first = reg(s, i.rd), next = reg(s, i.ra);
      const uint32_t address = address_of(i, s);
      store(address, 4, first);
      return store(address + 4, 4, next);
    }
    case Ldm: return load_block(i, s);
    case Stm: return store_block(i, s);
    case Ldrex:
      set_loaded(i.rd, load(recorder_.still(reg(s, i.rn)) + i.imm, i.amount));
      return recorder_.write(kPlaceExclusive, constant(1));
    case Strex: {
      const uint32_t address = recorder_.still(reg(s, i.rn)) + i.imm;
      const bool stores = recorder_.still(place(kPlaceExclusive)) != 0;
      if (address % i.amount != 0) recorder_.fail();
      if (stores) {
        store(address, i.amount, reg(s, i.rd));
        recorder_.write(kPlaceExclusive, constant(0));
      }
      return set_loaded(i.ra, constant(stores ? 0 : 1));
    }
    case Clrex: return recorder_.write(kPlaceExclusive, constant(0));

    // ── Branches ────────────────────────────────────────────────────
    case Bl: return set(kLr, constant((pc + i.length) | 1));
    case Bx: return jump(reg(s, i.rm));
    case Blx:
      jump(reg(s, i.rm));
      return set(kLr, constant((pc + i.length) | 1));
    case BranchReg:
      recorder_.still(reg(s, i.rm));
      return;
    case Cbz: case Cbnz: return recorder_.guard(Relation::Equal, reg(s, i.rn), constant(0));
    case TableBranch: {
      const uint32_t table = recorder_.still(reg(s, i.rn)) + i.imm;
      recorder_.still(load(table + (recorder_.still(reg(s, i.rm)) << i.amount), i.amount + 1u));
      return;
    }

    // ── The core's own registers ────────────────────────────────────
    case Mrs: return read_special(i);
    case Msr: case Cps: return set_mask(i, s);

    case AndImm: case BicImm: case OrrImm: case OrnImm: case EorImm: case MvnImm: case TstImm: case TeqImm:
    case AndReg: case BicReg: case OrrReg: case OrnReg: case EorReg: case MvnReg: case TstReg: case TeqReg:
    case LslReg: case LsrReg: case AsrReg: case RorReg: case AdcImm: case AdcReg: case SbcImm: case SbcReg:
    case MovTop: case Bfi: case Ubfx: case Sbfx: case Clz: case Rbit: case Rev: case Rev16: case Revsh:
    case Sxtb: case Sxth: case Uxtb: case Uxth: case Mla: case Mls: case Umull: case Smull: case Udiv: case Sdiv:
      return other(i, s);
    default: return recorder_.fail();
  }
}

void Follower::after(const State& s) {
  for (unsigned n = 0; n < result_count_; ++n) {
    const unsigned number = results_[n];
    const uint32_t value = number < kPlaceN    ? s.r[number]
                           : number == kPlaceN ? s.n
                           : number == kPlaceZ ? s.z
                           : number == kPlaceC ? s.c
                           : number == kPlaceV ? s.v
                                               : core_.read_place(number);
    recorder_.write(number, LoopRecorder::constant(value));
  }
  for (const Loaded& loaded : loaded_) {
    if (s.r[loaded.number] != loaded.value) recorder_.fail();
  }
}

void Follower::put_loaded(State& s) const {
  for (const Loaded& loaded : loaded_) s.r[loaded.number] = loaded.value;
}

// C and V are only known as what they are from: the next turn may use C.
void Follower::finish(const State& s) {
  if (carry_from_ && recorder_.is_source(kPlaceC)) {
    carry(s);
    recorder_.write(kPlaceC, LoopRecorder::constant(s.c));
  }
  if (overflow_from_ && recorder_.is_source(kPlaceV)) recorder_.fail();
}

// ── By the instructions alone ─────────────────────────────────────────

namespace {

// Everything holds some number that nothing else does.
struct NothingKnown final : LoopHost {
  mutable uint32_t last = 0x5A00'0000;
  uint32_t unique() const { return last += 0x0001'0010; }
  uint32_t read_place(unsigned) const override { return unique(); }
  void write_place(unsigned, uint32_t) override {}
  const uint8_t* readable(uint32_t, unsigned) const override { return some_memory(); }
  uint8_t* writable(uint32_t, unsigned) const override { return some_memory(); }
  std::optional<SteadyRegister> steady(uint32_t, unsigned) const override { return std::nullopt; }

 private:
  uint8_t* some_memory() const {
    unique();
    return reinterpret_cast<uint8_t*>(&last);
  }
};

}  // namespace

bool may_wait(const Isa& isa, uint32_t start, uint32_t branch, const uint8_t* code) {
  const auto halfword = [&](uint32_t address) {
    uint16_t value;
    std::memcpy(&value, code + (address - start), sizeof value);
    return value;
  };
  const NothingKnown core;
  LoopRecorder recorder;
  Follower follower(recorder, core);
  State s{};
  for (uint32_t& r : s.r) r = core.unique();
  s.r[kZero] = 0;
  uint32_t pc = start;
  while (pc < branch) {
    const uint16_t first = halfword(pc);
    const Insn i = decode(isa, pc, first, is_wide(first) ? halfword(pc + 2) : uint16_t{0}, 0);
    using enum Op;
    const bool goes_on = i.op == B ? i.cond != kAlways : i.cond == kAlways;
    const bool goes_elsewhere = i.op == It || i.op == Bl || i.op == Blx || i.op == Bx || i.op == BranchReg ||
                                i.op == TableBranch || i.rd == kPc || (i.op == Ldm && (i.imm & 0x8000) != 0);
    if (!goes_on || goes_elsewhere) return false;
    follower.before(i, pc, s, 0);
    // Whatever it did: a number that is only right by chance is none.
    s.n = s.z = core.unique();
    s.v = core.unique();
    if (i.rd != kZero) s.r[i.rd] = core.unique();
    if (i.ra != kZero) s.r[i.ra] = core.unique();
    follower.put_loaded(s);
    follower.after(s);
    if (recorder.failed()) return false;
    pc += i.length;
  }
  follower.finish(s);
  return pc == branch && recorder.finish(1).has_value();
}

}  // namespace costar::target::arm

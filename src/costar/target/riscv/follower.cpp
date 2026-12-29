#include "costar/target/riscv/follower.hpp"

#include <cstring>

namespace costar::target::riscv {

// ── Registers and memory ──────────────────────────────────────────────

Term Follower::reg(const State& s, unsigned number) {
  return number == 0 ? LoopRecorder::constant(0) : recorder_.read(number, s.x[number]);
}

void Follower::set(unsigned number, const Term& term) {
  if (number != kNoRegister) recorder_.write(number, term);
}

void Follower::set_loaded(unsigned number, const Term& term) {
  set(number, term);
  if (number != kNoRegister) loaded_ = {number, term.value};
}

Term Follower::load(uint32_t address, unsigned size, bool is_signed) {
  if (address % size != 0) recorder_.fail();
  if (recorder_.failed()) return {};
  Term term;
  if (const uint8_t* const memory = hart_.readable(address, size)) {
    uint32_t value = 0;
    std::memcpy(&value, memory, size);
    term = recorder_.load(address, size, value);
  } else if (const std::optional<SteadyRegister> found = hart_.steady(address, size)) {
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
  if (address % size != 0 || hart_.writable(address, size) == nullptr) return recorder_.fail();
  recorder_.store(address, size, term);
}

// One that adds or exchanges; the others' results are hardly ever counted.
void Follower::atomic(const Insn& i, const State& s) {
  const uint32_t address = recorder_.still(reg(s, i.rs1));
  const Term operand = reg(s, i.rs2), old = load(address, 4, false);
  store(address, 4, i.op == Op::AmoaddW ? recorder_.add(old, operand) : operand);
  set_loaded(i.rd, old);
}

// ── CSRs ──────────────────────────────────────────────────────────────

void Follower::access_csr(const Insn& i, const State& s, uint64_t at) {
  constexpr uint32_t kMstatus = 0x300;
  const auto number = static_cast<uint32_t>(i.imm);
  const bool exchanges = i.op == Op::Csrrw || i.op == Op::Csrrwi;
  const bool writes = exchanges || i.rs1 != 0;
  if (number == kMstatus) {
    const std::optional<SteadyRegister> now = hart_.steady(kMstatus, 0);
    if (!now) return recorder_.fail();
    recorder_.still(recorder_.read(kPlaceMstatus, s.mstatus));
    const bool by_register = i.op == Op::Csrrw || i.op == Op::Csrrs || i.op == Op::Csrrc;
    if (by_register) recorder_.still(reg(s, i.rs1));
    if (i.rd != kNoRegister) set_loaded(i.rd, LoopRecorder::constant(now->value));
    if (!writes) return;
    changes_masks_ = true;
    return set_result(kPlaceMstatus);
  }
  const std::optional<SteadyRegister> found = writes ? std::nullopt : hart_.steady(number, 0);
  if (!found) return recorder_.fail();
  set_loaded(i.rd, recorder_.load_device(number, 0, *found, at));
}

// ── Instructions ──────────────────────────────────────────────────────

void Follower::before(const Insn& i, uint32_t pc, const State& s, uint64_t at) {
  at_ = at;
  result_.reset();
  loaded_.reset();
  const auto constant = [](uint32_t value) { return LoopRecorder::constant(value); };
  const auto immediate = constant(static_cast<uint32_t>(i.imm));
  const auto address = [&] { return recorder_.still(reg(s, i.rs1)) + static_cast<uint32_t>(i.imm); };
  using enum Op;
  switch (i.op) {
    case Fence: return;

    // ── Sums ────────────────────────────────────────────────────────
    case Lui: return set(i.rd, immediate);
    case Auipc: return set(i.rd, constant(pc + static_cast<uint32_t>(i.imm)));
    case Addi: return set(i.rd, recorder_.add(reg(s, i.rs1), immediate));
    case Add: return set(i.rd, recorder_.add(reg(s, i.rs1), reg(s, i.rs2)));
    case Sub: return set(i.rd, recorder_.subtract(reg(s, i.rs1), reg(s, i.rs2)));
    case Slli: return set(i.rd, recorder_.times(reg(s, i.rs1), 1u << (i.imm & 31)));
    case Sh1add: return set(i.rd, recorder_.add(recorder_.times(reg(s, i.rs1), 2), reg(s, i.rs2)));
    case Sh2add: return set(i.rd, recorder_.add(recorder_.times(reg(s, i.rs1), 4), reg(s, i.rs2)));
    case Sh3add: return set(i.rd, recorder_.add(recorder_.times(reg(s, i.rs1), 8), reg(s, i.rs2)));

    // ── Comparisons ─────────────────────────────────────────────────
    case Beq: case Bne: return recorder_.guard(Relation::Equal, reg(s, i.rs1), reg(s, i.rs2));
    case Blt: case Bge: return recorder_.guard(Relation::Less, reg(s, i.rs1), reg(s, i.rs2));
    case Bltu: case Bgeu: return recorder_.guard(Relation::Below, reg(s, i.rs1), reg(s, i.rs2));
    case Slt: recorder_.guard(Relation::Less, reg(s, i.rs1), reg(s, i.rs2)); return set_result(i.rd);
    case Sltu: recorder_.guard(Relation::Below, reg(s, i.rs1), reg(s, i.rs2)); return set_result(i.rd);
    case Slti: recorder_.guard(Relation::Less, reg(s, i.rs1), immediate); return set_result(i.rd);
    case Sltiu: recorder_.guard(Relation::Below, reg(s, i.rs1), immediate); return set_result(i.rd);

    // ── Jumps ───────────────────────────────────────────────────────
    case Jal: return set(i.rd, constant(pc + i.length));
    case Jalr:
      recorder_.still(reg(s, i.rs1));
      return set(i.rd, constant(pc + i.length));

    // ── Memory ──────────────────────────────────────────────────────
    case Lb: return set_loaded(i.rd, load(address(), 1, true));
    case Lbu: return set_loaded(i.rd, load(address(), 1, false));
    case Lh: return set_loaded(i.rd, load(address(), 2, true));
    case Lhu: return set_loaded(i.rd, load(address(), 2, false));
    case Lw: return set_loaded(i.rd, load(address(), 4, false));
    case Sb: return store(address(), 1, reg(s, i.rs2));
    case Sh: return store(address(), 2, reg(s, i.rs2));
    case Sw: return store(address(), 4, reg(s, i.rs2));
    case LrW: {
      const uint32_t reserved = recorder_.still(reg(s, i.rs1));
      set_loaded(i.rd, load(reserved, 4, false));
      return recorder_.write(kPlaceReservation, constant(reserved));
    }
    case ScW: {
      const uint32_t target = recorder_.still(reg(s, i.rs1));
      const uint32_t reserved = recorder_.still(recorder_.read(kPlaceReservation, s.reservation));
      if (reserved == target) store(target, 4, reg(s, i.rs2));
      recorder_.write(kPlaceReservation, constant(State::kNoReservation));
      return set_loaded(i.rd, constant(reserved == target ? 0 : 1));
    }
    case AmoaddW: case AmoswapW: return atomic(i, s);

    case Csrrw: case Csrrs: case Csrrc: case Csrrwi: case Csrrsi: case Csrrci: return access_csr(i, s, at);
    default: break;
  }

  // Of the rest, those that only compute with integer registers.
  const bool computes = (i.op >= Xori && i.op <= Srai) || (i.op >= Sll && i.op <= And) || (i.op >= Mul && i.op <= Remu) ||
                        (i.op >= Andn && i.op <= CzeroNez);
  if (!computes) return recorder_.fail();
  recorder_.still(reg(s, i.rs1));
  recorder_.still(reg(s, i.rs2));
  set_result(i.rd);
}

void Follower::after(const State& s) {
  if (result_ && *result_ != kNoRegister) {
    recorder_.write(*result_, LoopRecorder::constant(*result_ == kPlaceMstatus ? s.mstatus : s.x[*result_]));
  }
  if (loaded_ && s.x[loaded_->number] != loaded_->value) recorder_.fail();
}

void Follower::put_loaded(State& s) const {
  if (loaded_) s.x[loaded_->number] = loaded_->value;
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
  std::optional<SteadyRegister> steady(uint32_t, unsigned) const override { return SteadyRegister{unique(), 1, 1}; }

 private:
  uint8_t* some_memory() const {
    unique();
    return reinterpret_cast<uint8_t*>(&last);
  }
};

}  // namespace

bool may_wait(const Isa& isa, uint32_t start, uint32_t branch, const uint8_t* code) {
  const NothingKnown hart;
  LoopRecorder recorder;
  Follower follower(recorder, hart);
  State s;
  for (unsigned n = 1; n < kNoRegister; ++n) s.x[n] = hart.unique();
  uint32_t pc = start;
  while (pc <= branch) {
    uint32_t bits = 0;
    std::memcpy(&bits, code + (pc - start), 2);
    if (instruction_length(bits) == 4) std::memcpy(&bits, code + (pc - start), 4);
    const Insn i = decode(bits, isa);
    if (i.op == Op::Jal || i.op == Op::Jalr) return false;
    follower.before(i, pc, s, 0);
    // Whatever it did: a number that is only right by chance is none.
    if (i.rd != kNoRegister) s.x[i.rd] = hart.unique();
    follower.put_loaded(s);
    follower.after(s);
    if (recorder.failed()) return false;
    pc += i.length;
  }
  return recorder.finish(1).has_value();
}

}  // namespace costar::target::riscv

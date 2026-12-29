#include "costar/target/translate/riscv_frontend.hpp"

#include <format>
#include <utility>

#include "costar/target/riscv/decode.hpp"
#include "costar/target/riscv/follower.hpp"
#include "costar/target/riscv/ops.hpp"

namespace costar::target::translate {

namespace {

using riscv::Insn;
using riscv::Op;
using Flow = Instruction::Flow;

// Numbers in a RegisterSet.
constexpr size_t kInteger = 0, kFloat = 32, kMstatus = 64, kFflags = 65, kFrm = 66;

enum class Kind {
  Plain,    // integer registers only, and always the next instruction
  Memory,   // the same, but it can stop
  Branch,
  Float,    // see float_operands()
  Push, Pop, PopReturn, MoveToSaved, MoveFromSaved,
  Jal, Jalr,
  InCore,
  Interpret,
};

Kind kind_of(Op op) {
  using enum Op;
  if (op >= Flw && op <= FcvtDS) return Kind::Float;
  if (op >= AmoswapW && op <= AmomaxuW) return Kind::Memory;
  switch (op) {
    case Lb: case Lh: case Lw: case Lbu: case Lhu: case Sb: case Sh: case Sw: return Kind::Memory;
    case Beq: case Bne: case Blt: case Bge: case Bltu: case Bgeu: return Kind::Branch;
    case Jal: return Kind::Jal;
    case Jalr: return Kind::Jalr;
    case CmPush: return Kind::Push;
    case CmPop: return Kind::Pop;
    case CmPopret: case CmPopretz: return Kind::PopReturn;
    case CmMvsa01: return Kind::MoveToSaved;
    case CmMva01s: return Kind::MoveFromSaved;
    // The reservation belongs to the core, which clears it when others write there.
    case LrW: case ScW:
    case Csrrw: case Csrrs: case Csrrc: case Csrrwi: case Csrrsi: case Csrrci: return Kind::InCore;
    case Illegal: case Ecall: case Ebreak: case Mret: case Wfi: case FenceI: return Kind::Interpret;
    default: return Kind::Plain;
  }
}

// Which operands of a floating-point operation are integer registers.
struct FloatOperands {
  bool destination = false, source = false;
};
FloatOperands float_operands(Op op) {
  using enum Op;
  switch (op) {
    case Flw: case Fld: case Fsw: case Fsd: return {.source = true};
    case FeqS: case FltS: case FleS: case FclassS: case FcvtWS: case FcvtWuS: case FmvXW:
    case FeqD: case FltD: case FleD: case FclassD: case FcvtWD: case FcvtWuD: return {.destination = true};
    case FcvtSW: case FcvtSWu: case FmvWX: case FcvtDW: case FcvtDWu: return {.source = true};
    default: return {};
  }
}

void add_register(RegisterSet& set, size_t bank, uint8_t number) {
  const bool exists = number < 32 && (bank == kFloat || number != 0);
  if (exists) set.set(bank + number);
}

void add_float_registers(Instruction& out, const Insn& insn) {
  const FloatOperands integer = float_operands(insn.op);
  const bool is_store = insn.op == Op::Fsw || insn.op == Op::Fsd;
  add_register(out.reads, integer.source ? kInteger : kFloat, insn.rs1);
  add_register(out.reads, kFloat, insn.rs2);
  add_register(out.reads, kFloat, insn.rs3);
  if (!is_store) add_register(out.writes, integer.destination ? kInteger : kFloat, insn.rd);
  for (const size_t number : {kMstatus, kFflags, kFrm}) out.reads.set(number);
  out.writes.set(kMstatus);
  out.writes.set(kFflags);
}

RegisterSet stacked_registers(const Insn& insn) {
  RegisterSet set;
  for (unsigned index = 0; index < insn.rs2; ++index) set.set(kInteger + riscv::ops::stacked_register(index));
  return set;
}

bool is_link(uint8_t number) { return number == 1 || number == 5; }

}  // namespace

Instruction RiscvFrontend::decode(uint32_t address, std::span<const uint8_t> code, uint8_t) const {
  const auto halfword = [&](size_t at) { return at + 2 <= code.size() ? code[at] | uint32_t{code[at + 1]} << 8 : 0u; };
  const uint32_t bits = halfword(0) | halfword(2) << 16;
  const Insn insn = riscv::decode(bits, isa_);
  Instruction out{.address = address, .length = insn.length};
  out.target = address + static_cast<uint32_t>(insn.imm);
  add_register(out.reads, kInteger, insn.rs1);
  add_register(out.reads, kInteger, insn.rs2);
  add_register(out.writes, kInteger, insn.rd);

  const bool target_exists = isa_.zca || out.target % 4 == 0;
  Kind kind = kind_of(insn.op);
  if ((kind == Kind::Branch || kind == Kind::Jal) && !target_exists) kind = Kind::Interpret;
  switch (kind) {
    case Kind::Plain: break;
    case Kind::Memory: out.stops = true; break;
    case Kind::Branch:
      out.flow = Flow::Jump;
      out.conditional = true;
      break;
    case Kind::Float:
      out.stops = true;
      out.reads = out.writes = {};
      add_float_registers(out, insn);
      break;
    case Kind::Push:
      out.stops = true;
      out.reads = stacked_registers(insn).set(riscv::ops::kSp);
      out.writes = RegisterSet().set(riscv::ops::kSp);
      break;
    case Kind::Pop:
    case Kind::PopReturn:
      out.stops = out.partly = true;
      out.reads = RegisterSet().set(riscv::ops::kSp);
      out.writes = stacked_registers(insn).set(riscv::ops::kSp);
      if (kind == Kind::Pop) break;
      if (insn.op == Op::CmPopretz) out.writes.set(riscv::ops::kA0);
      out.flow = Flow::Return;
      break;
    case Kind::MoveToSaved:
      std::swap(out.reads, out.writes);
      out.reads.set(riscv::ops::kA0).set(riscv::ops::kA1);
      break;
    case Kind::MoveFromSaved: out.writes = RegisterSet().set(riscv::ops::kA0).set(riscv::ops::kA1); break;
    case Kind::Jal: out.flow = insn.rd == riscv::kNoRegister ? Flow::Jump : Flow::Call; break;
    case Kind::Jalr:
      out.stops = !isa_.zca;
      out.flow = insn.rd != riscv::kNoRegister ? Flow::CallRegister
                 : is_link(insn.rs1)           ? Flow::Return
                                               : Flow::JumpRegister;
      break;
    case Kind::InCore: out.flow = Flow::InCore; break;
    case Kind::Interpret: out.flow = Flow::Interpret; break;
  }
  if (out.flow == Flow::InCore || out.flow == Flow::Interpret) {
    out.reads = out.writes = {};
    return out;
  }
  out.code = std::format("RUN({}, {:#x}, @, {}, {}, {}, {}, {}, {}, {}, {:#x})", riscv::name(insn.op), address,
                         insn.length, insn.rd, insn.rs1, insn.rs2, insn.rs3, insn.rm, insn.imm, insn.bits);
  return out;
}

bool RiscvFrontend::may_wait(uint32_t start, uint32_t jump, std::span<const uint8_t> code) const {
  return riscv::may_wait(isa_, start, jump, code.data());
}

std::string RiscvFrontend::register_name(size_t number) const {
  if (number < kFloat) return std::format("x[{}]", number);
  if (number < kMstatus) return std::format("f[{}]", number - kFloat);
  return number == kMstatus ? "mstatus" : number == kFflags ? "fflags" : "frm";
}

uint32_t RiscvFrontend::code_address(uint32_t word) const {
  const uint32_t alignment = isa_.zca ? 2 : 4;
  return word % alignment == 0 ? word : 0;
}

std::string RiscvFrontend::prelude() const {
  return std::format("#define COSTAR_COMPRESSED {}\n#include \"costar/target/translate/riscv_code.hpp\"\n"
                     "namespace costar::target::riscv::generated {{\n",
                     isa_.zca ? 1 : 0);
}

std::string RiscvFrontend::configuration() const {
  const riscv::Isa& i = isa_;
  std::string text = "riscv ";
  for (const bool has : {i.embedded, i.mul, i.div, i.amo, i.lrsc, i.f, i.d, i.zca, i.zcf, i.zcd, i.zcb, i.zcmp, i.zicond,
                         i.zba, i.zbb, i.zbc, i.zbs, i.zbkb, i.user}) {
    text += has ? '1' : '0';
  }
  return text;
}

}  // namespace costar::target::translate

#include "costar/target/riscv/decode.hpp"

#include <bit>

namespace costar::target::riscv {

namespace {

constexpr uint32_t bits(uint32_t word, unsigned high, unsigned low) {
  return word >> low & ((2u << (high - low)) - 1);
}
constexpr uint32_t bit(uint32_t word, unsigned index) { return word >> index & 1; }
constexpr int32_t sign_extend(uint32_t value, unsigned width) {
  return static_cast<int32_t>(value << (32 - width)) >> (32 - width);
}
constexpr uint8_t destination(uint32_t reg) { return reg == 0 ? kNoRegister : static_cast<uint8_t>(reg); }
constexpr uint8_t source(uint32_t reg) { return static_cast<uint8_t>(reg); }

// ── 32-bit instructions ───────────────────────────────────────────────

struct Fields {
  explicit constexpr Fields(uint32_t word)
      : word(word), rd(bits(word, 11, 7)), rs1(bits(word, 19, 15)), rs2(bits(word, 24, 20)),
        funct3(bits(word, 14, 12)), funct7(bits(word, 31, 25)) {}
  uint32_t word, rd, rs1, rs2, funct3, funct7;

  int32_t i_imm() const { return static_cast<int32_t>(word) >> 20; }
  int32_t s_imm() const { return sign_extend(funct7 << 5 | rd, 12); }
  int32_t b_imm() const {
    return sign_extend(bit(word, 31) << 12 | bit(word, 7) << 11 | bits(word, 30, 25) << 5 | bits(word, 11, 8) << 1, 13);
  }
  int32_t j_imm() const {
    return sign_extend(
        bit(word, 31) << 20 | bits(word, 19, 12) << 12 | bit(word, 20) << 11 | bits(word, 30, 21) << 1, 21);
  }
};

Insn r_type(Op op, const Fields& f) {
  return {.op = op, .rd = destination(f.rd), .rs1 = source(f.rs1), .rs2 = source(f.rs2)};
}
Insn i_type(Op op, const Fields& f, int32_t imm) {
  return {.op = op, .rd = destination(f.rd), .rs1 = source(f.rs1), .imm = imm};
}
Insn s_type(Op op, const Fields& f) {
  return {.op = op, .rs1 = source(f.rs1), .rs2 = source(f.rs2), .imm = f.s_imm()};
}

Op one_of(uint32_t index, std::initializer_list<Op> ops) {
  return index < ops.size() ? ops.begin()[index] : Op::Illegal;
}

Op alu_op(const Fields& f, const Isa& isa) {
  using enum Op;
  const auto when = [](bool present, Op op) { return present ? op : Illegal; };
  const bool zbb_or_zbkb = isa.zbb || isa.zbkb;
  switch (f.funct7) {
    case 0x00: return one_of(f.funct3, {Add, Sll, Slt, Sltu, Xor, Srl, Or, And});
    case 0x20:
      if (f.funct3 == 0) return Sub;
      if (f.funct3 == 5) return Sra;
      return when(zbb_or_zbkb, one_of(f.funct3, {Illegal, Illegal, Illegal, Illegal, Xnor, Illegal, Orn, Andn}));
    case 0x01:
      return when(f.funct3 < 4 ? isa.mul : isa.div,
                  one_of(f.funct3, {Mul, Mulh, Mulhsu, Mulhu, Div, Divu, Rem, Remu}));
    case 0x04:
      if (f.funct3 == 4 && f.rs2 == 0 && isa.zbb) return ZextH;
      return when(isa.zbkb, one_of(f.funct3, {Illegal, Illegal, Illegal, Illegal, Pack, Illegal, Illegal, Packh}));
    case 0x05:
      if (f.funct3 < 4) return when(isa.zbc, one_of(f.funct3, {Illegal, Clmul, Clmulr, Clmulh}));
      return when(isa.zbb, one_of(f.funct3 - 4, {Min, Minu, Max, Maxu}));
    case 0x07:
      return when(isa.zicond, f.funct3 == 5 ? CzeroEqz : f.funct3 == 7 ? CzeroNez : Illegal);
    case 0x10:
      return when(isa.zba, one_of(f.funct3, {Illegal, Illegal, Sh1add, Illegal, Sh2add, Illegal, Sh3add}));
    case 0x14: return when(isa.zbs && f.funct3 == 1, Bset);
    case 0x24: return when(isa.zbs, f.funct3 == 1 ? Bclr : f.funct3 == 5 ? Bext : Illegal);
    case 0x30: return when(zbb_or_zbkb, f.funct3 == 1 ? Rol : f.funct3 == 5 ? Ror : Illegal);
    case 0x34: return when(isa.zbs && f.funct3 == 1, Binv);
    default: return Illegal;
  }
}

// OP-IMM with funct3 1 or 5: shifts, and what shares their encodings.
Op shift_immediate_op(const Fields& f, const Isa& isa) {
  using enum Op;
  const auto when = [](bool present, Op op) { return present ? op : Illegal; };
  const bool left = f.funct3 == 1;
  const uint32_t funct12 = bits(f.word, 31, 20);
  if (funct12 == 0x08F) return when(isa.zbkb, left ? Zip : Unzip);
  if (funct12 == 0x687 && !left) return when(isa.zbkb, Brev8);
  if (funct12 == 0x698 && !left) return when(isa.zbb || isa.zbkb, Rev8);
  if (funct12 == 0x287 && !left) return when(isa.zbb, OrcB);
  switch (f.funct7) {
    case 0x00: return left ? Slli : Srli;
    case 0x20: return left ? Illegal : Srai;
    case 0x14: return when(isa.zbs && left, Bseti);
    case 0x24: return when(isa.zbs, left ? Bclri : Bexti);
    case 0x34: return when(isa.zbs && left, Binvi);
    case 0x30:
      if (!left) return when(isa.zbb || isa.zbkb, Rori);
      return when(isa.zbb, one_of(f.rs2, {Clz, Ctz, Cpop, Illegal, SextB, SextH}));
    default: return Illegal;
  }
}

Insn decode_op_imm(const Fields& f, const Isa& isa) {
  if (f.funct3 == 1 || f.funct3 == 5) {
    return i_type(shift_immediate_op(f, isa), f, static_cast<int32_t>(f.rs2));
  }
  using enum Op;
  return i_type(one_of(f.funct3, {Addi, Illegal, Slti, Sltiu, Xori, Illegal, Ori, Andi}), f, f.i_imm());
}

Insn decode_atomic(const Fields& f, const Isa& isa) {
  if (f.funct3 != 2) return {};
  using enum Op;
  const uint32_t funct5 = f.funct7 >> 2;
  if (funct5 == 2) return isa.lrsc && f.rs2 == 0 ? r_type(LrW, f) : Insn{};
  if (funct5 == 3) return isa.lrsc ? r_type(ScW, f) : Insn{};
  if (!isa.amo) return {};
  switch (funct5) {
    case 0x00: return r_type(AmoaddW, f);
    case 0x01: return r_type(AmoswapW, f);
    case 0x04: return r_type(AmoxorW, f);
    case 0x08: return r_type(AmoorW, f);
    case 0x0C: return r_type(AmoandW, f);
    case 0x10: return r_type(AmominW, f);
    case 0x14: return r_type(AmomaxW, f);
    case 0x18: return r_type(AmominuW, f);
    case 0x1C: return r_type(AmomaxuW, f);
    default: return {};
  }
}

constexpr bool rounding_mode_exists(uint32_t rm) { return rm <= 4 || rm == 7; }

Insn decode_float(const Fields& f, const Isa& isa) {
  using enum Op;
  const bool is_double = (f.funct7 & 1) != 0;
  if ((f.funct7 & 2) != 0 || !(is_double ? isa.d : isa.f)) return {};
  const auto sized = [&](Op single, Op twice) { return is_double ? twice : single; };
  // Results that go to an integer register, where x0 discards them.
  const auto to_integer = [&](Op op) {
    return Insn{.op = op, .rd = destination(f.rd), .rs1 = source(f.rs1), .rs2 = source(f.rs2),
                .rm = static_cast<uint8_t>(f.funct3)};
  };
  const auto to_float = [&](Op op) {
    Insn insn = to_integer(op);
    insn.rd = source(f.rd);
    return insn;
  };
  const auto rounded = [&](Insn insn) { return rounding_mode_exists(f.funct3) ? insn : Insn{}; };
  switch (f.funct7 >> 2) {
    case 0x00: return rounded(to_float(sized(FaddS, FaddD)));
    case 0x01: return rounded(to_float(sized(FsubS, FsubD)));
    case 0x02: return rounded(to_float(sized(FmulS, FmulD)));
    case 0x03: return rounded(to_float(sized(FdivS, FdivD)));
    case 0x0B: return f.rs2 == 0 ? rounded(to_float(sized(FsqrtS, FsqrtD))) : Insn{};
    case 0x04: return to_float(is_double ? one_of(f.funct3, {FsgnjD, FsgnjnD, FsgnjxD})
                                         : one_of(f.funct3, {FsgnjS, FsgnjnS, FsgnjxS}));
    case 0x05: return to_float(is_double ? one_of(f.funct3, {FminD, FmaxD}) : one_of(f.funct3, {FminS, FmaxS}));
    case 0x14: return to_integer(is_double ? one_of(f.funct3, {FleD, FltD, FeqD}) : one_of(f.funct3, {FleS, FltS, FeqS}));
    case 0x08:  // between the two formats: the source is in rs2's place
      if (!isa.d || f.rs2 != (is_double ? 0 : 1)) return {};
      return rounded(to_float(sized(FcvtSD, FcvtDS)));
    case 0x18: return rounded(to_integer(is_double ? one_of(f.rs2, {FcvtWD, FcvtWuD}) : one_of(f.rs2, {FcvtWS, FcvtWuS})));
    case 0x1A: return rounded(to_float(is_double ? one_of(f.rs2, {FcvtDW, FcvtDWu}) : one_of(f.rs2, {FcvtSW, FcvtSWu})));
    case 0x1C:
      if (f.rs2 != 0) return {};
      if (f.funct3 == 1) return to_integer(sized(FclassS, FclassD));
      return f.funct3 == 0 && !is_double ? to_integer(FmvXW) : Insn{};
    case 0x1E: return f.rs2 == 0 && f.funct3 == 0 && !is_double ? to_float(FmvWX) : Insn{};
    default: return {};
  }
}

Insn decode_multiply_add(const Fields& f, const Isa& isa, Op single, Op twice) {
  const uint32_t format = bits(f.word, 26, 25);
  const bool present = (format == 0 && isa.f) || (format == 1 && isa.d);
  if (!present || !rounding_mode_exists(f.funct3)) return {};
  return {.op = format == 0 ? single : twice,
          .rd = source(f.rd),
          .rs1 = source(f.rs1),
          .rs2 = source(f.rs2),
          .rs3 = source(bits(f.word, 31, 27)),
          .rm = static_cast<uint8_t>(f.funct3)};
}

Insn decode_system(const Fields& f) {
  using enum Op;
  switch (f.word) {
    case 0x0000'0073: return {.op = Ecall};
    case 0x0010'0073: return {.op = Ebreak};
    case 0x3020'0073: return {.op = Mret};
    case 0x1050'0073: return {.op = Wfi};
  }
  const Op op = one_of(f.funct3, {Illegal, Csrrw, Csrrs, Csrrc, Illegal, Csrrwi, Csrrsi, Csrrci});
  return i_type(op, f, static_cast<int32_t>(bits(f.word, 31, 20)));
}

Insn decode_32(uint32_t word, const Isa& isa) {
  using enum Op;
  const Fields f(word);
  switch (bits(word, 6, 0)) {
    case 0x37: return {.op = Lui, .rd = destination(f.rd), .imm = static_cast<int32_t>(word & 0xFFFF'F000)};
    case 0x17: return {.op = Auipc, .rd = destination(f.rd), .imm = static_cast<int32_t>(word & 0xFFFF'F000)};
    case 0x6F: return {.op = Jal, .rd = destination(f.rd), .imm = f.j_imm()};
    case 0x67: return f.funct3 == 0 ? i_type(Jalr, f, f.i_imm()) : Insn{};
    case 0x63: {
      Insn insn = s_type(one_of(f.funct3, {Beq, Bne, Illegal, Illegal, Blt, Bge, Bltu, Bgeu}), f);
      insn.imm = f.b_imm();
      return insn;
    }
    case 0x03: return i_type(one_of(f.funct3, {Lb, Lh, Lw, Illegal, Lbu, Lhu}), f, f.i_imm());
    case 0x23: return s_type(one_of(f.funct3, {Sb, Sh, Sw}), f);
    case 0x13: return decode_op_imm(f, isa);
    case 0x33: return r_type(alu_op(f, isa), f);
    case 0x0F:
      if (f.funct3 == 0) return {.op = Fence};
      // VexRiscv: invalidate a line of the data cache, or all of it.  There is none here.
      if (isa.xvexriscv && f.funct3 == 5 && f.rs2 == 0) return {.op = Fence};
      return f.funct3 == 1 ? Insn{.op = FenceI} : Insn{};
    case 0x73: return decode_system(f);
    case 0x2F: return decode_atomic(f, isa);
    case 0x07: {
      Insn insn = i_type(f.funct3 == 2 && isa.f ? Flw : f.funct3 == 3 && isa.d ? Fld : Illegal, f, f.i_imm());
      insn.rd = source(f.rd);
      return insn;
    }
    case 0x27: return s_type(f.funct3 == 2 && isa.f ? Fsw : f.funct3 == 3 && isa.d ? Fsd : Illegal, f);
    case 0x43: return decode_multiply_add(f, isa, FmaddS, FmaddD);
    case 0x47: return decode_multiply_add(f, isa, FmsubS, FmsubD);
    case 0x4B: return decode_multiply_add(f, isa, FnmsubS, FnmsubD);
    case 0x4F: return decode_multiply_add(f, isa, FnmaddS, FnmaddD);
    case 0x53: return decode_float(f, isa);
    default: return {};
  }
}

// ── 16-bit instructions ───────────────────────────────────────────────

constexpr uint8_t kRa = 1, kSp = 2;

// The registers a three-bit field can name: x8 to x15.
constexpr uint8_t short_register(uint32_t word, unsigned low) { return static_cast<uint8_t>(8 + bits(word, low + 2, low)); }

int32_t short_word_offset(uint32_t w) {
  return static_cast<int32_t>(bits(w, 12, 10) << 3 | bit(w, 6) << 2 | bit(w, 5) << 6);
}
int32_t short_double_offset(uint32_t w) { return static_cast<int32_t>(bits(w, 12, 10) << 3 | bits(w, 6, 5) << 6); }
int32_t short_jump_offset(uint32_t w) {
  return sign_extend(bit(w, 12) << 11 | bit(w, 11) << 4 | bits(w, 10, 9) << 8 | bit(w, 8) << 10 | bit(w, 7) << 6 |
                         bit(w, 6) << 7 | bits(w, 5, 3) << 1 | bit(w, 2) << 5, 12);
}
int32_t short_branch_offset(uint32_t w) {
  return sign_extend(
      bit(w, 12) << 8 | bits(w, 11, 10) << 3 | bits(w, 6, 5) << 6 | bits(w, 4, 3) << 1 | bit(w, 2) << 5, 9);
}
int32_t short_immediate(uint32_t w) { return sign_extend(bit(w, 12) << 5 | bits(w, 6, 2), 6); }

Insn decode_zcb_memory(uint32_t w) {
  using enum Op;
  const uint8_t address = short_register(w, 7), value = short_register(w, 2);
  const auto byte_offset = static_cast<int32_t>(bit(w, 5) << 1 | bit(w, 6));
  const auto half_offset = static_cast<int32_t>(bit(w, 5) << 1);
  switch (bits(w, 12, 10)) {
    case 0: return {.op = Lbu, .rd = value, .rs1 = address, .imm = byte_offset};
    case 1: return {.op = bit(w, 6) != 0 ? Lh : Lhu, .rd = value, .rs1 = address, .imm = half_offset};
    case 2: return {.op = Sb, .rs1 = address, .rs2 = value, .imm = byte_offset};
    case 3: return bit(w, 6) == 0 ? Insn{.op = Sh, .rs1 = address, .rs2 = value, .imm = half_offset} : Insn{};
    default: return {};
  }
}

Insn decode_quadrant_0(uint32_t w, const Isa& isa) {
  using enum Op;
  const uint8_t base = short_register(w, 7), value = short_register(w, 2);
  switch (bits(w, 15, 13)) {
    case 0: {
      const auto imm = static_cast<int32_t>(bits(w, 12, 11) << 4 | bits(w, 10, 7) << 6 | bit(w, 6) << 2 | bit(w, 5) << 3);
      return imm != 0 ? Insn{.op = Addi, .rd = value, .rs1 = kSp, .imm = imm} : Insn{};
    }
    case 1: return isa.zcd ? Insn{.op = Fld, .rd = value, .rs1 = base, .imm = short_double_offset(w)} : Insn{};
    case 2: return {.op = Lw, .rd = value, .rs1 = base, .imm = short_word_offset(w)};
    case 3: return isa.zcf ? Insn{.op = Flw, .rd = value, .rs1 = base, .imm = short_word_offset(w)} : Insn{};
    case 4: return isa.zcb ? decode_zcb_memory(w) : Insn{};
    case 5: return isa.zcd ? Insn{.op = Fsd, .rs1 = base, .rs2 = value, .imm = short_double_offset(w)} : Insn{};
    case 6: return {.op = Sw, .rs1 = base, .rs2 = value, .imm = short_word_offset(w)};
    default: return isa.zcf ? Insn{.op = Fsw, .rs1 = base, .rs2 = value, .imm = short_word_offset(w)} : Insn{};
  }
}

Insn decode_short_arithmetic(uint32_t w, const Isa& isa) {
  using enum Op;
  const uint8_t rd = short_register(w, 7), rs2 = short_register(w, 2);
  const bool shift_too_far = bit(w, 12) != 0;
  const auto shift = static_cast<int32_t>(bits(w, 6, 2));
  const uint32_t selector = bits(w, 6, 5);
  switch (bits(w, 11, 10)) {
    case 0: return shift_too_far ? Insn{} : Insn{.op = Srli, .rd = rd, .rs1 = rd, .imm = shift};
    case 1: return shift_too_far ? Insn{} : Insn{.op = Srai, .rd = rd, .rs1 = rd, .imm = shift};
    case 2: return {.op = Andi, .rd = rd, .rs1 = rd, .imm = short_immediate(w)};
  }
  if (bit(w, 12) == 0) return {.op = one_of(selector, {Sub, Xor, Or, And}), .rd = rd, .rs1 = rd, .rs2 = rs2};
  if (!isa.zcb) return {};
  if (selector == 2) return isa.mul ? Insn{.op = Mul, .rd = rd, .rs1 = rd, .rs2 = rs2} : Insn{};
  if (selector != 3) return {};
  switch (bits(w, 4, 2)) {
    case 0: return {.op = Andi, .rd = rd, .rs1 = rd, .imm = 0xFF};
    case 1: return isa.zbb ? Insn{.op = SextB, .rd = rd, .rs1 = rd} : Insn{};
    case 2: return isa.zbb ? Insn{.op = ZextH, .rd = rd, .rs1 = rd} : Insn{};
    case 3: return isa.zbb ? Insn{.op = SextH, .rd = rd, .rs1 = rd} : Insn{};
    case 5: return {.op = Xori, .rd = rd, .rs1 = rd, .imm = -1};
    default: return {};
  }
}

Insn decode_quadrant_1(uint32_t w, const Isa& isa) {
  using enum Op;
  const uint32_t reg = bits(w, 11, 7);
  const uint8_t rd = destination(reg);
  switch (bits(w, 15, 13)) {
    case 0: return {.op = Addi, .rd = rd, .rs1 = source(reg), .imm = short_immediate(w)};
    case 1: return {.op = Jal, .rd = kRa, .imm = short_jump_offset(w)};
    case 2: return {.op = Addi, .rd = rd, .imm = short_immediate(w)};
    case 3: {
      const int32_t upper = short_immediate(w);
      if (upper == 0) return {};
      if (reg != kSp) return {.op = Lui, .rd = rd, .imm = static_cast<int32_t>(static_cast<uint32_t>(upper) << 12)};
      const int32_t adjust = sign_extend(
          bit(w, 12) << 9 | bit(w, 6) << 4 | bit(w, 5) << 6 | bits(w, 4, 3) << 7 | bit(w, 2) << 5, 10);
      return {.op = Addi, .rd = kSp, .rs1 = kSp, .imm = adjust};
    }
    case 4: return decode_short_arithmetic(w, isa);
    case 5: return {.op = Jal, .imm = short_jump_offset(w)};
    case 6: return {.op = Beq, .rs1 = short_register(w, 7), .imm = short_branch_offset(w)};
    default: return {.op = Bne, .rs1 = short_register(w, 7), .imm = short_branch_offset(w)};
  }
}

// s0 to s7 by the number Zcmp gives them.
constexpr uint8_t saved_register(uint32_t number) { return static_cast<uint8_t>(number < 2 ? 8 + number : 16 + number); }

Insn decode_zcmp(uint32_t w, const Isa& isa) {
  using enum Op;
  if (bits(w, 12, 10) == 3) {
    const uint8_t first = saved_register(bits(w, 9, 7)), second = saved_register(bits(w, 4, 2));
    if (bits(w, 6, 5) == 1 && first != second) return {.op = CmMvsa01, .rs1 = first, .rs2 = second};
    return bits(w, 6, 5) == 3 ? Insn{.op = CmMva01s, .rs1 = first, .rs2 = second} : Insn{};
  }
  if (bit(w, 12) == 0 || bit(w, 8) != 0) return {};
  const Op op = one_of(bits(w, 11, 9), {Illegal, Illegal, Illegal, Illegal, CmPush, CmPop, CmPopretz, CmPopret});
  const uint32_t list = bits(w, 7, 4);
  const uint32_t largest_list = isa.embedded ? 6 : 15;
  if (list < 4 || list > largest_list) return {};
  const uint32_t registers = list == 15 ? 13 : list - 3;
  const uint32_t frame = (registers * 4 + 15) / 16 * 16 + bits(w, 3, 2) * 16;
  return {.op = op, .rs2 = static_cast<uint8_t>(registers), .imm = static_cast<int32_t>(frame)};
}

Insn decode_quadrant_2(uint32_t w, const Isa& isa) {
  using enum Op;
  const uint32_t reg = bits(w, 11, 7), rs2 = bits(w, 6, 2);
  const uint8_t rd = destination(reg);
  const auto word_load_offset = static_cast<int32_t>(bit(w, 12) << 5 | bits(w, 6, 4) << 2 | bits(w, 3, 2) << 6);
  const auto word_store_offset = static_cast<int32_t>(bits(w, 12, 9) << 2 | bits(w, 8, 7) << 6);
  switch (bits(w, 15, 13)) {
    case 0: {
      const bool shift_too_far = bit(w, 12) != 0;
      return shift_too_far ? Insn{} : Insn{.op = Slli, .rd = rd, .rs1 = source(reg), .imm = static_cast<int32_t>(rs2)};
    }
    case 1: {
      const auto offset = static_cast<int32_t>(bit(w, 12) << 5 | bits(w, 6, 5) << 3 | bits(w, 4, 2) << 6);
      return isa.zcd ? Insn{.op = Fld, .rd = source(reg), .rs1 = kSp, .imm = offset} : Insn{};
    }
    case 2: return reg != 0 ? Insn{.op = Lw, .rd = rd, .rs1 = kSp, .imm = word_load_offset} : Insn{};
    case 3: return isa.zcf ? Insn{.op = Flw, .rd = source(reg), .rs1 = kSp, .imm = word_load_offset} : Insn{};
    case 4: {
      const bool adds_or_links = bit(w, 12) != 0;
      if (rs2 != 0) return {.op = Add, .rd = rd, .rs1 = source(adds_or_links ? reg : 0), .rs2 = source(rs2)};
      if (reg != 0) return {.op = Jalr, .rd = adds_or_links ? kRa : kNoRegister, .rs1 = source(reg)};
      return adds_or_links ? Insn{.op = Ebreak} : Insn{};
    }
    case 5: {
      if (isa.zcmp) return decode_zcmp(w, isa);
      const auto offset = static_cast<int32_t>(bits(w, 12, 10) << 3 | bits(w, 9, 7) << 6);
      return isa.zcd ? Insn{.op = Fsd, .rs1 = kSp, .rs2 = source(rs2), .imm = offset} : Insn{};
    }
    case 6: return {.op = Sw, .rs1 = kSp, .rs2 = source(rs2), .imm = word_store_offset};
    default: return isa.zcf ? Insn{.op = Fsw, .rs1 = kSp, .rs2 = source(rs2), .imm = word_store_offset} : Insn{};
  }
}

Insn decode_16(uint32_t w, const Isa& isa) {
  if (!isa.zca) return {};
  switch (w & 3) {
    case 0: return decode_quadrant_0(w, isa);
    case 1: return decode_quadrant_1(w, isa);
    default: return decode_quadrant_2(w, isa);
  }
}

// Whether an RV32E core, with x0 to x15, lacks a register `insn` names.
bool names_missing_register(const Insn& insn) {
  const bool immediate_in_rs1 = insn.op == Op::Csrrwi || insn.op == Op::Csrrsi || insn.op == Op::Csrrci;
  const bool rd_missing = insn.rd != kNoRegister && insn.rd >= 16;
  const bool rs1_missing = !immediate_in_rs1 && insn.rs1 >= 16;
  return rd_missing || rs1_missing || insn.rs2 >= 16;
}

}  // namespace

Insn decode(uint32_t bits, const Isa& isa) {
  const unsigned length = instruction_length(bits);
  const uint32_t word = length == 2 ? bits & 0xFFFF : bits;
  Insn insn = length == 2 ? decode_16(word, isa) : decode_32(word, isa);
  if (isa.embedded && names_missing_register(insn)) insn = {};
  if (insn.op == Op::Illegal) insn = {};
  insn.length = static_cast<uint8_t>(length);
  insn.bits = word;
  return insn;
}

const char* name(Op op) {
  static constexpr const char* kNames[] = {
#define COSTAR_RISCV_OP(name) #name,
      COSTAR_RISCV_OPS(COSTAR_RISCV_OP)
#undef COSTAR_RISCV_OP
  };
  return kNames[static_cast<uint8_t>(op)];
}

}  // namespace costar::target::riscv

#include "costar/target/arm/decode.hpp"

#include <bit>
#include <format>

namespace costar::target::arm {

namespace {

constexpr uint32_t bits(uint32_t word, unsigned high, unsigned low) {
  return (word >> low) & ((2u << (high - low)) - 1);
}
constexpr bool bit(uint32_t word, unsigned n) { return (word >> n & 1) != 0; }
constexpr uint32_t sign_extend(uint32_t value, unsigned width) {
  return static_cast<uint32_t>(static_cast<int32_t>(value << (32 - width)) >> (32 - width));
}
constexpr bool sp_or_pc(uint32_t r) { return r == 13 || r == 15; }

// Reads one instruction.  Every encoding class is one method, named as in the
// Arm Architecture Reference Manuals (DDI 0403, DDI 0553).
class Decoder {
 public:
  Decoder(const Isa& isa, uint32_t address, uint16_t first, uint16_t second, uint8_t it)
      : isa_(isa), pc_(address + 4), a_(first), b_(second) {
    in_it_ = (it & 0xF) != 0;
    in_it_not_last_ = (it & 7) != 0;
    i_.it = it;
    i_.length = is_wide(first) ? 4 : 2;
    if (in_it_) i_.cond = it >> 4;
  }

  Insn decode() {
    if (is_wide(a_)) {
      wide();
    } else {
      narrow();
    }
    return i_;
  }

 private:
  using Flag = Insn::Flag;

  // ── Results ─────────────────────────────────────────────────────────
  void undefined() { i_.op = Op::Undefined; }
  void unpredictable() { i_.op = Op::Unpredictable; }
  void unpredictable_if(bool condition) {
    if (condition) unpredictable();
  }
  void flag(Flag flag, bool on = true) {
    if (on) i_.flags |= flag;
  }
  // 16-bit data processing sets the flags, except in an IT block.
  void narrow_flags() { flag(Insn::kSetFlags, !in_it_); }
  void three(Op op, uint32_t rd, uint32_t rn, uint32_t rm) {
    i_.op = op;
    i_.rd = static_cast<uint8_t>(rd), i_.rn = static_cast<uint8_t>(rn), i_.rm = static_cast<uint8_t>(rm);
  }
  void with_imm(Op op, uint32_t rd, uint32_t rn, uint32_t imm) {
    three(op, rd, rn, kZero);
    i_.imm = imm;
  }
  void constant(uint32_t rd, uint32_t value) {
    with_imm(Op::MovImm, rd, kZero, value);
    i_.amount = kCarryKept;
  }
  void shifted(uint32_t type, uint32_t amount) {
    i_.shift = static_cast<Shift>(type);
    i_.amount = static_cast<uint8_t>(amount);
    if (amount != 0) return;
    if (i_.shift == Shift::Lsr || i_.shift == Shift::Asr) i_.amount = 32;
    if (i_.shift == Shift::Ror) i_.shift = Shift::Rrx, i_.amount = 1;
  }
  void branch(Op op, uint32_t target) {
    i_.op = op;
    i_.imm = target;
    unpredictable_if(in_it_not_last_);
  }
  void coprocessor(uint32_t number) {
    i_.op = Op::Coprocessor;
    i_.imm = number;
  }

  // ── 16-bit instructions ─────────────────────────────────────────────
  void narrow() {
    const uint32_t low = bits(a_, 2, 0), next = bits(a_, 5, 3), high = bits(a_, 10, 8);
    const uint32_t imm5 = bits(a_, 10, 6), imm8 = bits(a_, 7, 0);
    switch (bits(a_, 15, 11)) {
      case 0b00000:
      case 0b00001:
      case 0b00010:
        three(Op::MovReg, low, kZero, next);
        shifted(bits(a_, 12, 11), imm5);
        narrow_flags();
        return unpredictable_if(bits(a_, 12, 6) == 0 && in_it_);
      case 0b00011:
        if (bit(a_, 10)) {
          with_imm(bit(a_, 9) ? Op::SubImm : Op::AddImm, low, next, bits(a_, 8, 6));
        } else {
          three(bit(a_, 9) ? Op::SubReg : Op::AddReg, low, next, bits(a_, 8, 6));
        }
        return narrow_flags();
      case 0b00100: constant(high, imm8); return narrow_flags();
      case 0b00101: with_imm(Op::CmpImm, kZero, high, imm8); return flag(Insn::kSetFlags);
      case 0b00110: with_imm(Op::AddImm, high, high, imm8); return narrow_flags();
      case 0b00111: with_imm(Op::SubImm, high, high, imm8); return narrow_flags();
      case 0b01000: return bit(a_, 10) ? high_registers() : narrow_data_processing();
      case 0b01001: return load_literal(Op::LdrImm, high, (pc_ & ~3u) + imm8 * 4);
      case 0b01010:
      case 0b01011: {
        static constexpr Op kOps[] = {Op::StrReg, Op::StrhReg, Op::StrbReg, Op::LdrsbReg,
                                      Op::LdrReg, Op::LdrhReg, Op::LdrbReg, Op::LdrshReg};
        three(kOps[bits(a_, 11, 9)], low, next, bits(a_, 8, 6));
        return flag(Insn::kPreIndex);
      }
      case 0b01100: return access(Op::StrImm, low, next, imm5 * 4);
      case 0b01101: return access(Op::LdrImm, low, next, imm5 * 4);
      case 0b01110: return access(Op::StrbImm, low, next, imm5);
      case 0b01111: return access(Op::LdrbImm, low, next, imm5);
      case 0b10000: return access(Op::StrhImm, low, next, imm5 * 2);
      case 0b10001: return access(Op::LdrhImm, low, next, imm5 * 2);
      case 0b10010: return access(Op::StrImm, high, 13, imm8 * 4);
      case 0b10011: return access(Op::LdrImm, high, 13, imm8 * 4);
      case 0b10100: return constant(high, (pc_ & ~3u) + imm8 * 4);
      case 0b10101: return with_imm(Op::AddImm, high, 13, imm8 * 4);
      case 0b10110:
      case 0b10111: return narrow_miscellaneous();
      case 0b11000: return multiple(Op::Stm, high, imm8, Insn::kWriteback);
      case 0b11001: return multiple(Op::Ldm, high, imm8, bit(imm8, high) ? 0 : Insn::kWriteback);
      case 0b11010:
      case 0b11011: {
        const uint32_t cond = bits(a_, 11, 8);
        if (cond == 14) return undefined();
        if (cond == 15) return with_imm(Op::Svc, kZero, kZero, imm8);
        i_.op = Op::B;
        i_.cond = static_cast<uint8_t>(cond);
        i_.imm = pc_ + sign_extend(imm8 << 1, 9);
        return unpredictable_if(in_it_);
      }
      default: return branch(Op::B, pc_ + sign_extend(bits(a_, 10, 0) << 1, 12));
    }
  }

  void narrow_data_processing() {
    const uint32_t dn = bits(a_, 2, 0), m = bits(a_, 5, 3);
    switch (bits(a_, 9, 6)) {
      case 0: three(Op::AndReg, dn, dn, m); break;
      case 1: three(Op::EorReg, dn, dn, m); break;
      case 2: three(Op::LslReg, dn, dn, m); break;
      case 3: three(Op::LsrReg, dn, dn, m); break;
      case 4: three(Op::AsrReg, dn, dn, m); break;
      case 5: three(Op::AdcReg, dn, dn, m); break;
      case 6: three(Op::SbcReg, dn, dn, m); break;
      case 7: three(Op::RorReg, dn, dn, m); break;
      case 8: three(Op::TstReg, kZero, dn, m); return flag(Insn::kSetFlags);
      case 9: with_imm(Op::RsbImm, dn, m, 0); break;
      case 10: three(Op::CmpReg, kZero, dn, m); return flag(Insn::kSetFlags);
      case 11: three(Op::CmnReg, kZero, dn, m); return flag(Insn::kSetFlags);
      case 12: three(Op::OrrReg, dn, dn, m); break;
      case 13: three(Op::Mla, dn, m, dn); break;
      case 14: three(Op::BicReg, dn, dn, m); break;
      default: three(Op::MvnReg, dn, kZero, m); break;
    }
    narrow_flags();
  }

  void high_registers() {
    const uint32_t m = bits(a_, 6, 3), dn = bits(a_, 2, 0) | bit(a_, 7) << 3;
    switch (bits(a_, 9, 8)) {
      case 0:
        if (dn == 15 && (m == 15 || in_it_not_last_)) return unpredictable();
        if (dn == 15) return three(Op::BranchReg, kZero, kZero, m), void(i_.imm = pc_);
        if (m == 15) return with_imm(Op::AddImm, dn, dn, pc_);
        return three(Op::AddReg, dn, dn, m);
      case 1:
        three(Op::CmpReg, kZero, dn, m);
        flag(Insn::kSetFlags);
        return unpredictable_if((dn < 8 && m < 8) || dn == 15 || m == 15);
      case 2:
        if (dn == 15) {
          if (m == 15) return branch(Op::B, pc_);
          three(Op::BranchReg, kZero, kZero, m);
          return unpredictable_if(in_it_not_last_);
        }
        if (m == 15) return constant(dn, pc_);
        return three(Op::MovReg, dn, kZero, m);
      default: {
        const bool link = bit(a_, 7), non_secure = bit(a_, 2);
        if (non_secure && !isa_.security) return isa_.v8 ? undefined() : unpredictable();
        three(non_secure ? (link ? Op::Blxns : Op::Bxns) : (link ? Op::Blx : Op::Bx), kZero, kZero, m);
        return unpredictable_if(bits(a_, 1, 0) != 0 || sp_or_pc(m) || in_it_not_last_);
      }
    }
  }

  void narrow_miscellaneous() {
    const uint32_t low = bits(a_, 2, 0), next = bits(a_, 5, 3), imm8 = bits(a_, 7, 0);
    switch (bits(a_, 11, 8)) {
      case 0b0000: return with_imm(bit(a_, 7) ? Op::SubImm : Op::AddImm, 13, 13, bits(a_, 6, 0) * 4);
      case 0b0010: {
        static constexpr Op kOps[] = {Op::Sxth, Op::Sxtb, Op::Uxth, Op::Uxtb};
        return three(kOps[bits(a_, 7, 6)], low, kZero, next);
      }
      case 0b0001:
      case 0b0011:
      case 0b1001:
      case 0b1011:
        if (!isa_.mainline && !isa_.v8) return undefined();
        with_imm(bit(a_, 11) ? Op::Cbnz : Op::Cbz, kZero, low, pc_ + (bit(a_, 9) << 6 | bits(a_, 7, 3) << 1));
        return unpredictable_if(in_it_);
      case 0b0100:
      case 0b0101: return multiple(Op::Stm, 13, imm8 | bit(a_, 8) << 14, Insn::kWriteback | Insn::kPreIndex);
      case 0b1100:
      case 0b1101: return multiple(Op::Ldm, 13, imm8 | bit(a_, 8) << 15, Insn::kWriteback);
      case 0b0110: {
        if (bits(a_, 7, 5) != 0b011) return undefined();
        i_.op = Op::Cps;
        i_.imm = bits(a_, 1, 0);
        flag(Insn::kVariant, bit(a_, 4));  // disable: set the mask
        const bool wrong = isa_.mainline ? i_.imm == 0 : i_.imm != 2;
        return unpredictable_if(in_it_ || wrong || bits(a_, 3, 2) != 0);
      }
      case 0b1010: {
        static constexpr Op kOps[] = {Op::Rev, Op::Rev16, Op::Undefined, Op::Revsh};
        return three(kOps[bits(a_, 7, 6)], low, kZero, next);
      }
      case 0b1110:
        with_imm(Op::Bkpt, kZero, kZero, imm8);
        i_.cond = kAlways;
        return;
      case 0b1111: return bits(a_, 3, 0) == 0 ? hint(bits(a_, 7, 4)) : if_then();
      default: return undefined();
    }
  }

  void if_then() {
    if (!isa_.mainline) return undefined();
    const uint32_t cond = bits(a_, 7, 4), mask = bits(a_, 3, 0);
    with_imm(Op::It, kZero, kZero, bits(a_, 7, 0));
    i_.cond = kAlways;
    unpredictable_if(in_it_ || cond == 15 || (cond == 14 && std::popcount(mask) != 1));
  }

  void hint(uint32_t number) {
    switch (number) {
      case 2: i_.op = Op::Wfe; break;
      case 3: i_.op = Op::Wfi; break;
      case 4: i_.op = Op::Sev; break;
      default: i_.op = Op::Nop; break;  // YIELD, CSDB, DBG and those not allocated
    }
  }

  void access(Op op, uint32_t rt, uint32_t rn, uint32_t offset) {
    with_imm(op, rt, rn, offset);
    flag(Insn::kPreIndex);
  }
  void load_literal(Op op, uint32_t rt, uint32_t address) { access(op, rt, kZero, address); }

  void multiple(Op op, uint32_t rn, uint32_t registers, unsigned flags) {
    with_imm(op, kZero, rn, registers);
    i_.flags = static_cast<uint8_t>(flags);
    unpredictable_if(registers == 0 || (bit(registers, 15) && in_it_not_last_));
  }

  // ── 32-bit instructions ─────────────────────────────────────────────
  void wide() {
    if (!isa_.mainline && !in_baseline()) return undefined();
    const uint32_t op2 = bits(a_, 10, 4);
    switch (bits(a_, 12, 11)) {
      case 0b01:
        if (bit(op2, 6)) return coprocessor_space();
        if (bit(op2, 5)) return shifted_register();
        return bit(op2, 2) ? dual_or_exclusive() : wide_multiple();
      case 0b10:
        if (bit(b_, 15)) return branches_and_control();
        return bit(op2, 5) ? plain_immediate() : modified_immediate();
      default:
        if (bit(op2, 6)) return coprocessor_space();
        if (bits(op2, 6, 4) == 0b010) return register_operations();
        if (bits(op2, 6, 3) == 0b0110) return multiply();
        if (bits(op2, 6, 3) == 0b0111) return long_multiply();
        return single_access();
    }
  }

  // The few 32-bit instructions of Armv6-M and Armv8-M Baseline.
  bool in_baseline() const {
    const bool control = bits(a_, 15, 11) == 0b11110 && bit(b_, 15);
    if (control) {
      const uint32_t kind = bits(b_, 14, 12);
      const bool call = (kind & 0b101) == 0b101;
      const bool jump = (kind & 0b101) == 0b001;
      const bool special = (kind & 0b101) == 0 && bits(a_, 9, 7) == 0b111 && bits(a_, 10, 4) != 0b0111010;
      return call || special || (jump && isa_.v8);
    }
    if (!isa_.v8) return false;
    const bool move = (a_ & 0xFB70) == 0xF240;  // MOVW, MOVT
    const bool divide = (a_ & 0xFFD0) == 0xFB90;
    const bool exclusive = (a_ & 0xFFE0) == 0xE840 || ((a_ & 0xFFE0) == 0xE8C0 && bits(b_, 7, 6) != 0);
    const bool gateway = a_ == 0xE97F && b_ == 0xE97F;
    const bool coprocessor = bits(a_, 15, 13) == 7 && bits(a_, 11, 10) == 3;
    return move || divide || exclusive || gateway || coprocessor;
  }

  void wide_multiple() {
    const uint32_t kind = bits(a_, 8, 7), rn = bits(a_, 3, 0);
    const bool load = bit(a_, 4), writeback = bit(a_, 5);
    if (kind != 1 && kind != 2) return undefined();
    multiple(load ? Op::Ldm : Op::Stm, rn, b_, (writeback ? Insn::kWriteback : 0) | (kind == 2 ? Insn::kPreIndex : 0));
    const bool both = bit(b_, 15) && bit(b_, 14);
    unpredictable_if(rn == 15 || std::popcount(uint32_t{b_}) < 2 || bit(b_, 13) || (load ? both : bit(b_, 15)) ||
                     (writeback && bit(b_, rn)));
  }

  void dual_or_exclusive() {
    if (a_ == 0xE97F && b_ == 0xE97F && isa_.security) return void(i_.op = Op::Sg);
    const uint32_t rn = bits(a_, 3, 0), rt = bits(b_, 15, 12), rt2 = bits(b_, 11, 8);
    const bool pre = bit(a_, 8), up = bit(a_, 7), writeback = bit(a_, 5), load = bit(a_, 4);
    if (!pre && !writeback) return up ? table_or_exclusive() : exclusive_word();
    const uint32_t offset = bits(b_, 7, 0) * 4;
    with_imm(load ? Op::Ldrd : Op::Strd, rt, rn, up ? offset : 0u - offset);
    i_.ra = static_cast<uint8_t>(rt2);
    flag(Insn::kPreIndex, pre);
    flag(Insn::kWriteback, writeback);
    if (rn == 15) {
      i_.rn = kZero;
      i_.imm += pc_ & ~3u;
      if (writeback || !load) return unpredictable();
    }
    unpredictable_if(sp_or_pc(rt) || sp_or_pc(rt2) || (load && rt == rt2) || (writeback && (rn == rt || rn == rt2)));
  }

  void exclusive_word() {
    const uint32_t rn = bits(a_, 3, 0), rt = bits(b_, 15, 12), rd = bits(b_, 11, 8), offset = bits(b_, 7, 0) * 4;
    if (bit(a_, 4)) {
      exclusive(Op::Ldrex, rt, rn, kZero, 4);
      i_.imm = offset;
      return unpredictable_if(rd != 15 || sp_or_pc(rt) || rn == 15);
    }
    if (rt == 15 && isa_.v8 && bits(b_, 5, 0) == 0) {
      three(Op::Tt, rd, rn, kZero);
      flag(Insn::kVariant, bit(b_, 7));  // the A forms: the Non-secure state's view
      flag(Insn::kUnprivileged, bit(b_, 6));
      return unpredictable_if(sp_or_pc(rd) || rn == 15);
    }
    exclusive(Op::Strex, rt, rn, rd, 4);
    i_.imm = offset;
    unpredictable_if(sp_or_pc(rd) || sp_or_pc(rt) || rn == 15 || rd == rn || rd == rt);
  }

  void exclusive(Op op, uint32_t rt, uint32_t rn, uint32_t status, uint32_t size) {
    three(op, rt, rn, kZero);
    i_.ra = static_cast<uint8_t>(status);
    i_.amount = static_cast<uint8_t>(size);
  }

  void table_or_exclusive() {
    const uint32_t rn = bits(a_, 3, 0), rt = bits(b_, 15, 12), op = bits(b_, 7, 4), rd = bits(b_, 3, 0);
    const uint32_t size = 1u << bits(op, 1, 0);
    const bool load = bit(a_, 4);
    if (load && op <= 1) {
      three(Op::TableBranch, kZero, rn == 15 ? kZero : rn, rd);
      i_.imm = rn == 15 ? pc_ : 0;
      i_.amount = static_cast<uint8_t>(op);  // 1: halfwords
      return unpredictable_if(rn == 13 || sp_or_pc(rd) || in_it_not_last_ || bits(b_, 15, 8) != 0xF0);
    }
    const bool exclusive_access = bit(op, 2), ordered = bit(op, 3);
    if (size == 8 || (!ordered && (!exclusive_access || size == 4)) || (ordered && !isa_.v8)) return undefined();
    if (!exclusive_access) {
      static constexpr Op kLoads[] = {Op::LdrbImm, Op::LdrhImm, Op::LdrImm};
      static constexpr Op kStores[] = {Op::StrbImm, Op::StrhImm, Op::StrImm};
      const Op* const ops = load ? kLoads : kStores;
      access(ops[bits(op, 1, 0)], rt, rn, 0);
      flag(Insn::kAligned);
      return unpredictable_if(sp_or_pc(rt) || rn == 15 || bits(b_, 11, 8) != 15 || rd != 15);
    }
    exclusive(load ? Op::Ldrex : Op::Strex, rt, rn, load ? kZero : rd, size);
    const bool status_wrong = load ? rd != 15 : sp_or_pc(rd) || rd == rn || rd == rt;
    unpredictable_if(sp_or_pc(rt) || rn == 15 || bits(b_, 11, 8) != 15 || status_wrong);
  }

  // AND, ADD, ... rd, rn, <operand>: an immediate or a shifted register, which
  // the caller has decoded.
  void data_processing(bool immediate, uint32_t rm) {
    const uint32_t rn = bits(a_, 3, 0), rd = bits(b_, 11, 8);
    const bool set_flags = bit(a_, 4);
    const auto choose = [&](Op imm, Op reg) { return immediate ? imm : reg; };
    const auto pick = [&](Op imm, Op reg, uint32_t d, uint32_t n) {
      i_.op = choose(imm, reg);
      i_.rd = static_cast<uint8_t>(d), i_.rn = static_cast<uint8_t>(n);
      flag(Insn::kSetFlags, set_flags);
    };
    const bool compare = rd == 15 && set_flags;
    const bool bad_operand = !immediate && sp_or_pc(rm);
    switch (bits(a_, 8, 5)) {
      case 0b0000:
        if (compare) pick(Op::TstImm, Op::TstReg, kZero, rn);
        else pick(Op::AndImm, Op::AndReg, rd, rn);
        return unpredictable_if(bad_operand || sp_or_pc(rn) || (!compare && sp_or_pc(rd)));
      case 0b0001:
        pick(Op::BicImm, Op::BicReg, rd, rn);
        return unpredictable_if(bad_operand || sp_or_pc(rn) || sp_or_pc(rd));
      case 0b0010: {
        if (rn != 15) {
          pick(Op::OrrImm, Op::OrrReg, rd, rn);
          return unpredictable_if(bad_operand || rn == 13 || sp_or_pc(rd));
        }
        pick(Op::MovImm, Op::MovReg, rd, kZero);
        const bool plain = !immediate && !set_flags && i_.shift == Shift::Lsl && i_.amount == 0;
        if (plain) return unpredictable_if(rd == 15 || rm == 15 || (rd == 13 && rm == 13));
        return unpredictable_if(bad_operand || sp_or_pc(rd));
      }
      case 0b0011:
        if (rn == 15) pick(Op::MvnImm, Op::MvnReg, rd, kZero);
        else pick(Op::OrnImm, Op::OrnReg, rd, rn);
        return unpredictable_if(bad_operand || rn == 13 || sp_or_pc(rd));
      case 0b0100:
        if (compare) pick(Op::TeqImm, Op::TeqReg, kZero, rn);
        else pick(Op::EorImm, Op::EorReg, rd, rn);
        return unpredictable_if(bad_operand || sp_or_pc(rn) || (!compare && sp_or_pc(rd)));
      case 0b0110: return immediate ? undefined() : pack_halfwords(rd, rn, rm);
      case 0b1000:
        if (compare) pick(Op::CmnImm, Op::CmnReg, kZero, rn);
        else pick(Op::AddImm, Op::AddReg, rd, rn);
        return sum_registers(compare, bad_operand, rd, rn, immediate);
      case 0b1010:
        pick(Op::AdcImm, Op::AdcReg, rd, rn);
        return unpredictable_if(bad_operand || sp_or_pc(rn) || sp_or_pc(rd));
      case 0b1011:
        pick(Op::SbcImm, Op::SbcReg, rd, rn);
        return unpredictable_if(bad_operand || sp_or_pc(rn) || sp_or_pc(rd));
      case 0b1101:
        if (compare) pick(Op::CmpImm, Op::CmpReg, kZero, rn);
        else pick(Op::SubImm, Op::SubReg, rd, rn);
        return sum_registers(compare, bad_operand, rd, rn, immediate);
      case 0b1110:
        pick(Op::RsbImm, Op::RsbReg, rd, rn);
        return unpredictable_if(bad_operand || sp_or_pc(rn) || sp_or_pc(rd));
      default: return undefined();
    }
  }

  // ADD and SUB may write SP, from SP and a small offset.
  void sum_registers(bool compare, bool bad_operand, uint32_t rd, uint32_t rn, bool immediate) {
    const bool small = immediate || (i_.shift == Shift::Lsl && i_.amount <= 3);
    const bool bad_sp = rd == 13 && (rn != 13 || !small);
    unpredictable_if(bad_operand || rn == 15 || (!compare && rd == 15) || bad_sp);
  }

  void pack_halfwords(uint32_t rd, uint32_t rn, uint32_t rm) {
    if (!isa_.dsp || bit(a_, 4) || bit(b_, 4)) return undefined();
    three(bit(b_, 5) ? Op::Pkhtb : Op::Pkhbt, rd, rn, rm);
    unpredictable_if(sp_or_pc(rd) || sp_or_pc(rn) || sp_or_pc(rm));
  }

  void shifted_register() {
    const uint32_t rm = bits(b_, 3, 0);
    i_.rm = static_cast<uint8_t>(rm);
    shifted(bits(b_, 5, 4), bits(b_, 14, 12) << 2 | bits(b_, 7, 6));
    data_processing(false, rm);
    if (bit(b_, 15)) unpredictable();
  }

  void modified_immediate() {
    const uint32_t imm12 = bit(a_, 10) << 11 | bits(b_, 14, 12) << 8 | bits(b_, 7, 0);
    const uint32_t byte = bits(imm12, 7, 0);
    i_.amount = kCarryKept;
    bool zero_pattern = false;
    if (bits(imm12, 11, 10) == 0) {
      static constexpr uint32_t kRepeat[] = {0x1, 0x0001'0001, 0x0100'0100, 0x0101'0101};
      i_.imm = byte * kRepeat[bits(imm12, 9, 8)];
      zero_pattern = bits(imm12, 9, 8) != 0 && byte == 0;
    } else {
      i_.imm = std::rotr(byte | 0x80, static_cast<int>(bits(imm12, 11, 7)));
      i_.amount = static_cast<uint8_t>(i_.imm >> 31);
    }
    data_processing(true, kZero);
    if (zero_pattern) unpredictable();
  }

  void plain_immediate() {
    const uint32_t rn = bits(a_, 3, 0), rd = bits(b_, 11, 8);
    const uint32_t imm12 = bit(a_, 10) << 11 | bits(b_, 14, 12) << 8 | bits(b_, 7, 0);
    const uint32_t low = bits(b_, 14, 12) << 2 | bits(b_, 7, 6), high = bits(b_, 4, 0);
    switch (bits(a_, 8, 4)) {
      case 0b00000:
      case 0b01010: {
        const bool subtract = bit(a_, 7);
        if (rn == 15) {
          constant(rd, (pc_ & ~3u) + (subtract ? 0u - imm12 : imm12));
          return unpredictable_if(sp_or_pc(rd));
        }
        with_imm(subtract ? Op::SubImm : Op::AddImm, rd, rn, imm12);
        return unpredictable_if(rd == 15 || (rd == 13 && rn != 13));
      }
      case 0b00100:
        constant(rd, rn << 12 | imm12);
        return unpredictable_if(sp_or_pc(rd));
      case 0b01100:
        with_imm(Op::MovTop, rd, rd, rn << 12 | imm12);
        return unpredictable_if(sp_or_pc(rd));
      case 0b10000:
      case 0b10010:
      case 0b11000:
      case 0b11010: {
        const bool is_unsigned = bit(a_, 7), arithmetic = bit(a_, 5);
        const bool halves = arithmetic && low == 0;
        if (halves && (!isa_.dsp || bit(b_, 4))) return undefined();
        const Op op = halves ? (is_unsigned ? Op::Usat16 : Op::Ssat16) : (is_unsigned ? Op::Usat : Op::Ssat);
        three(op, rd, kZero, rn);
        i_.imm = is_unsigned ? high : high + 1;  // bits kept
        if (!halves) i_.shift = arithmetic ? Shift::Asr : Shift::Lsl, i_.amount = static_cast<uint8_t>(low);
        return unpredictable_if(sp_or_pc(rd) || sp_or_pc(rn));
      }
      case 0b10100:
      case 0b11100:
        with_imm(bit(a_, 7) ? Op::Ubfx : Op::Sbfx, rd, rn, high + 1);  // width
        i_.amount = static_cast<uint8_t>(low);
        return unpredictable_if(sp_or_pc(rd) || sp_or_pc(rn) || low + high > 31);
      case 0b10110:
        with_imm(Op::Bfi, rd, rn == 15 ? kZero : rn, high - low + 1);
        i_.amount = static_cast<uint8_t>(low);
        return unpredictable_if(sp_or_pc(rd) || rn == 13 || high < low);
      default: return undefined();
    }
  }

  void branches_and_control() {
    const uint32_t kind = bits(b_, 14, 12);
    const bool sign = bit(a_, 10);
    if (bit(kind, 0)) {
      const bool i1 = bit(b_, 13) == sign, i2 = bit(b_, 11) == sign;
      const uint32_t offset =
          sign << 24 | i1 << 23 | i2 << 22 | bits(a_, 9, 0) << 12 | bits(b_, 10, 0) << 1;
      return branch(bit(kind, 2) ? Op::Bl : Op::B, pc_ + sign_extend(offset, 25));
    }
    if (bit(kind, 2)) return undefined();
    if (bits(a_, 9, 7) != 0b111) {
      const uint32_t offset =
          sign << 20 | bit(b_, 11) << 19 | bit(b_, 13) << 18 | bits(a_, 5, 0) << 12 | bits(b_, 10, 0) << 1;
      i_.op = Op::B;
      i_.cond = static_cast<uint8_t>(bits(a_, 9, 6));
      i_.imm = pc_ + sign_extend(offset, 21);
      return unpredictable_if(in_it_);
    }
    switch (bits(a_, 10, 4)) {
      case 0b0111000:
      case 0b0111001: {
        const uint32_t rn = bits(a_, 3, 0), mask = bits(b_, 11, 10);
        with_imm(Op::Msr, kZero, rn, bits(b_, 7, 0));
        i_.amount = static_cast<uint8_t>(mask);
        const bool flags = i_.imm <= 3;
        const bool bad_mask = mask == 0 || (mask != 2 && !(flags && isa_.dsp));
        return unpredictable_if(bit(a_, 4) || sp_or_pc(rn) || bad_mask);
      }
      case 0b0111010:
        if (bits(b_, 10, 8) != 0) return undefined();
        return hint(bits(b_, 7, 0) > 255 ? 0 : bits(b_, 7, 0) <= 4 ? bits(b_, 7, 0) : 0);
      case 0b0111011:
        switch (bits(b_, 7, 4)) {
          case 2: i_.op = Op::Clrex; return isa_.mainline || isa_.v8 ? void() : undefined();
          case 4:
          case 5:
          case 6: i_.op = Op::Nop; return;  // DSB, DMB, ISB: this core executes in order
          default: return undefined();
        }
      case 0b0111110:
      case 0b0111111: {
        const uint32_t rd = bits(b_, 11, 8);
        with_imm(Op::Mrs, rd, kZero, bits(b_, 7, 0));
        return unpredictable_if(bit(a_, 4) || bits(a_, 3, 0) != 15 || sp_or_pc(rd));
      }
      default: return undefined();
    }
  }

  void single_access() {
    const uint32_t rn = bits(a_, 3, 0), rt = bits(b_, 15, 12), size = bits(a_, 6, 5), rm = bits(b_, 3, 0);
    const bool is_signed = bit(a_, 8), load = bit(a_, 4);
    if (size == 3 || (is_signed && (size == 2 || !load)) || (rn == 15 && !load)) return undefined();
    static constexpr Op kImm[3][3] = {{Op::StrbImm, Op::StrhImm, Op::StrImm},
                                      {Op::LdrbImm, Op::LdrhImm, Op::LdrImm},
                                      {Op::LdrsbImm, Op::LdrshImm, Op::Undefined}};
    static constexpr Op kReg[3][3] = {{Op::StrbReg, Op::StrhReg, Op::StrReg},
                                      {Op::LdrbReg, Op::LdrhReg, Op::LdrReg},
                                      {Op::LdrsbReg, Op::LdrshReg, Op::Undefined}};
    const unsigned kind = is_signed ? 2 : load;
    const Op by_offset = kImm[kind][size];
    // Byte and halfword loads to PC are hints: preloads, which do nothing here.
    const bool hint_form = load && size != 2 && rt == 15;
    const bool bad_target = size == 2 ? (load ? rt == 15 && in_it_not_last_ : rt == 15) : rt == 13 || (rt == 15 && !load);

    if (rn == 15) {
      if (hint_form) return void(i_.op = Op::Nop);
      const uint32_t offset = bits(b_, 11, 0);
      load_literal(by_offset, rt, (pc_ & ~3u) + (bit(a_, 7) ? offset : 0u - offset));
      return unpredictable_if(bad_target);
    }
    if (bit(a_, 7)) {
      if (hint_form) return void(i_.op = Op::Nop);
      access(by_offset, rt, rn, bits(b_, 11, 0));
      return unpredictable_if(bad_target);
    }
    if (bit(b_, 11)) {
      const bool pre = bit(b_, 10), up = bit(b_, 9), writeback = bit(b_, 8);
      if (!pre && !writeback) return undefined();
      const uint32_t offset = bits(b_, 7, 0);
      const bool unprivileged = pre && up && !writeback;
      if (hint_form && pre && !up && !writeback) return void(i_.op = Op::Nop);
      with_imm(by_offset, rt, rn, up ? offset : 0u - offset);
      flag(Insn::kPreIndex, pre);
      flag(Insn::kWriteback, writeback);
      flag(Insn::kUnprivileged, unprivileged);
      return unpredictable_if(bad_target || (writeback && rn == rt) || hint_form || (unprivileged && sp_or_pc(rt)));
    }
    if (bits(b_, 10, 6) != 0) return undefined();
    if (hint_form) return sp_or_pc(rm) ? unpredictable() : void(i_.op = Op::Nop);
    three(kReg[kind][size], rt, rn, rm);
    i_.amount = static_cast<uint8_t>(bits(b_, 5, 4));
    flag(Insn::kPreIndex);
    unpredictable_if(bad_target || sp_or_pc(rm));
  }

  void register_operations() {
    const uint32_t rn = bits(a_, 3, 0), rd = bits(b_, 11, 8), rm = bits(b_, 3, 0);
    const uint32_t op1 = bits(a_, 7, 4), op2 = bits(b_, 7, 4);
    if (bits(b_, 15, 12) != 15) return undefined();
    bool bad = sp_or_pc(rd) || sp_or_pc(rm);
    if (!bit(op1, 3) && op2 == 0) {
      static constexpr Op kShifts[] = {Op::LslReg, Op::LsrReg, Op::AsrReg, Op::RorReg};
      three(kShifts[bits(op1, 2, 1)], rd, rn, rm);
      flag(Insn::kSetFlags, bit(op1, 0));
      return unpredictable_if(bad || sp_or_pc(rn));
    }
    if (!bit(op1, 3) && bit(op2, 3)) {
      static constexpr Op kExtends[] = {Op::Sxth, Op::Uxth, Op::Sxtb16, Op::Uxtb16, Op::Sxtb, Op::Uxtb};
      if (op1 > 5 || bit(op2, 2)) return undefined();
      const bool plain = rn == 15 && op1 != 2 && op1 != 3;
      if (!plain && !isa_.dsp) return undefined();
      three(kExtends[op1], rd, rn == 15 ? kZero : rn, rm);
      i_.amount = static_cast<uint8_t>(bits(op2, 1, 0) * 8);
      return unpredictable_if(bad || rn == 13);
    }
    bad = bad || sp_or_pc(rn);
    if (bit(op1, 3) && !bit(op2, 3)) {
      const uint32_t operation = bits(op1, 2, 0), prefix = bits(op2, 2, 0);
      if (!isa_.dsp || bits(prefix, 1, 0) == 3 || operation == 3 || operation == 7) return undefined();
      three(Op::Parallel, rd, rn, rm);
      i_.amount = static_cast<uint8_t>(operation);
      i_.imm = prefix;
      return unpredictable_if(bad);
    }
    if (!bit(op1, 3)) return undefined();
    const uint32_t which = bits(op2, 1, 0);
    switch (bits(op1, 2, 0)) {
      case 0b000: {
        static constexpr Op kOps[] = {Op::Qadd, Op::Qdadd, Op::Qsub, Op::Qdsub};
        if (!isa_.dsp || bit(op2, 2)) return undefined();
        three(kOps[which], rd, rn, rm);
        return unpredictable_if(bad);
      }
      case 0b001: {
        static constexpr Op kOps[] = {Op::Rev, Op::Rev16, Op::Rbit, Op::Revsh};
        if (bit(op2, 2)) return undefined();
        three(kOps[which], rd, kZero, rm);
        return unpredictable_if(bad || rn != rm);
      }
      case 0b010:
        if (!isa_.dsp || which != 0 || bit(op2, 2)) return undefined();
        three(Op::Sel, rd, rn, rm);
        return unpredictable_if(bad);
      case 0b011:
        if (which != 0 || bit(op2, 2)) return undefined();
        three(Op::Clz, rd, kZero, rm);
        return unpredictable_if(bad || rn != rm);
      default: return undefined();
    }
  }

  void multiply() {
    const uint32_t rn = bits(a_, 3, 0), ra = bits(b_, 15, 12), rd = bits(b_, 11, 8), rm = bits(b_, 3, 0);
    const uint32_t op1 = bits(a_, 6, 4), op2 = bits(b_, 5, 4);
    if (bits(b_, 7, 6) != 0) return undefined();
    if (op1 != 0 && !isa_.dsp) return undefined();
    three(Op::Undefined, rd, rn, rm);
    i_.ra = static_cast<uint8_t>(ra == 15 ? kZero : ra);
    i_.amount = static_cast<uint8_t>(op2);
    bool subtracts = false;
    switch (op1) {
      case 0:
        if (op2 > 1) return undefined();
        i_.op = op2 == 0 ? Op::Mla : Op::Mls;
        subtracts = op2 == 1;
        break;
      case 1: i_.op = Op::SmlaHalf; break;  // amount: which halves
      case 2: i_.op = Op::Smlad; break;     // amount 1: rm's halves exchanged
      case 3: i_.op = Op::SmlaWide; break;
      case 4: i_.op = Op::Smlsd; break;
      case 5: i_.op = Op::Smmla; break;  // amount 1: round
      case 6: i_.op = Op::Smmls; subtracts = true; break;
      default: i_.op = Op::Usad8; break;
    }
    if ((op1 >= 2 && op2 > 1) || (op1 == 7 && op2 != 0)) return undefined();
    unpredictable_if(sp_or_pc(rd) || sp_or_pc(rn) || sp_or_pc(rm) || ra == 13 || (subtracts && ra == 15));
  }

  void long_multiply() {
    const uint32_t rn = bits(a_, 3, 0), low = bits(b_, 15, 12), high = bits(b_, 11, 8), rm = bits(b_, 3, 0);
    const uint32_t op1 = bits(a_, 6, 4), op2 = bits(b_, 7, 4);
    const bool bad = sp_or_pc(rn) || sp_or_pc(rm) || sp_or_pc(high);
    if ((op1 == 1 || op1 == 3) && op2 == 15) {
      three(op1 == 1 ? Op::Sdiv : Op::Udiv, high, rn, rm);
      return unpredictable_if(bad || low != 15);
    }
    three(Op::Undefined, low, rn, rm);
    i_.ra = static_cast<uint8_t>(high);
    const bool halves = bits(op2, 3, 2) == 0b10, dual = bits(op2, 3, 1) == 0b110;
    if (op1 == 0 && op2 == 0) i_.op = Op::Smull;
    else if (op1 == 2 && op2 == 0) i_.op = Op::Umull;
    else if (op1 == 4 && op2 == 0) i_.op = Op::Smlal;
    else if (op1 == 6 && op2 == 0) i_.op = Op::Umlal;
    else if (!isa_.dsp) return undefined();
    else if (op1 == 6 && op2 == 6) i_.op = Op::Umaal;
    else if (op1 == 4 && halves) i_.op = Op::SmlalHalf, i_.amount = static_cast<uint8_t>(bits(op2, 1, 0));
    else if (op1 == 4 && dual) i_.op = Op::Smlald, i_.amount = static_cast<uint8_t>(bits(op2, 0, 0));
    else if (op1 == 5 && dual) i_.op = Op::Smlsld, i_.amount = static_cast<uint8_t>(bits(op2, 0, 0));
    else return undefined();
    unpredictable_if(bad || sp_or_pc(low) || low == high);
  }

  // ── Coprocessors and floating point ─────────────────────────────────
  void coprocessor_space() {
    if (bits(a_, 11, 8) == 0b1111) return undefined();  // Advanced SIMD's, which these cores don't have
    const uint32_t number = bits(b_, 11, 8);
    const bool lazy_state = (a_ & 0xFFE0) == 0xEC20 && b_ == 0x0A00;
    if (lazy_state && isa_.v8 && isa_.mainline && isa_.security) {
      with_imm(bit(a_, 4) ? Op::Vlldm : Op::Vlstm, kZero, bits(a_, 3, 0), 0);
      return unpredictable_if(bits(a_, 3, 0) == 15);
    }
    if (bits(number, 3, 1) != 0b101 || isa_.fp == Isa::None) return coprocessor(number);
    const bool transfer = bits(a_, 11, 9) == 0b110;
    if (transfer && bit(a_, 12)) return coprocessor(10);
    if (transfer) return bits(a_, 8, 5) == 0b0010 ? fp_core_pair() : fp_load_store();
    if (bit(b_, 4)) return bit(a_, 12) ? coprocessor(10) : fp_core_transfer();
    return bit(a_, 12) ? fp5_operations() : fp_operations();
  }

  // A register operand: 4 bits and one more, which is the lowest of an S
  // number and the highest of a D number.
  uint8_t fp_register(uint32_t four, bool extra, bool dp) {
    if (!dp) return static_cast<uint8_t>(four << 1 | extra);
    if (extra) no_such_register_ = true;  // D16-D31
    return static_cast<uint8_t>(four);
  }
  uint8_t fd(bool dp) { return fp_register(bits(b_, 15, 12), bit(a_, 6), dp); }
  uint8_t fn(bool dp) { return fp_register(bits(a_, 3, 0), bit(b_, 7), dp); }
  uint8_t fm(bool dp) { return fp_register(bits(b_, 3, 0), bit(b_, 5), dp); }

  void fp3(Op op, bool dp) {
    i_.op = op;
    i_.rd = fd(dp), i_.rn = fn(dp), i_.rm = fm(dp);
    fp_finish(dp);
  }
  void fp2(Op op, bool dp) {
    i_.op = op;
    i_.rd = fd(dp), i_.rm = fm(dp);
    fp_finish(dp);
  }
  void fp_finish(bool dp) {
    flag(Insn::kDouble, dp);
    if (no_such_register_ || (dp && isa_.fp != Isa::Double)) coprocessor(10);
  }

  void fp_operations() {
    const bool dp = bit(b_, 8), op = bit(b_, 6);
    switch (bits(a_, 7, 4) & 0b1011) {
      case 0b0000: return fp3(op ? Op::Vmls : Op::Vmla, dp);
      case 0b0001: return fp3(op ? Op::Vnmla : Op::Vnmls, dp);
      case 0b0010: return fp3(op ? Op::Vnmul : Op::Vmul, dp);
      case 0b0011: return fp3(op ? Op::Vsub : Op::Vadd, dp);
      case 0b1000: return op ? coprocessor(10) : fp3(Op::Vdiv, dp);
      case 0b1001: return fp3(op ? Op::Vfnma : Op::Vfnms, dp);
      case 0b1010: return fp3(op ? Op::Vfms : Op::Vfma, dp);
      default: return op ? fp_unary(dp) : fp_constant(dp);
    }
  }

  void fp_constant(bool dp) {
    const uint32_t imm8 = bits(a_, 3, 0) << 4 | bits(b_, 3, 0);
    const uint32_t sign = bit(imm8, 7), top = bit(imm8, 6), rest = bits(imm8, 5, 0);
    i_.op = Op::VmovImm;
    i_.rd = fd(dp);
    // The value, or its high word if it is a double.
    i_.imm = dp ? sign << 31 | (top ^ 1) << 30 | (top ? 0xFFu : 0u) << 22 | rest << 16
                : sign << 31 | (top ^ 1) << 30 | (top ? 0x1Fu : 0u) << 25 | rest << 19;
    fp_finish(dp);
    if (bit(b_, 7) || bit(b_, 5)) unpredictable();
  }

  void fp_unary(bool dp) {
    const bool high = bit(b_, 7);
    const uint32_t opc2 = bits(a_, 3, 0);
    switch (opc2) {
      case 0b0000: return fp2(high ? Op::Vabs : Op::VmovReg, dp);
      case 0b0001: return fp2(high ? Op::Vsqrt : Op::Vneg, dp);
      case 0b0010:
      case 0b0011: {  // half precision: always in S registers, on that side
        const bool to_half = bit(opc2, 0);
        i_.op = to_half ? Op::VcvtToHalf : Op::VcvtFromHalf;
        i_.rd = fd(dp && !to_half), i_.rm = fm(dp && to_half);
        flag(Insn::kVariant, high);  // the top half
        if (dp && !isa_.fp5) return coprocessor(10);
        return fp_finish(dp);
      }
      case 0b0100:
      case 0b0101:
        i_.op = Op::Vcmp;
        i_.rd = fd(dp);
        flag(Insn::kVariant, high);  // VCMPE: a quiet NaN is an invalid operation too
        if (bit(opc2, 0)) {
          flag(Insn::kPreIndex);  // with zero
          if (bits(b_, 3, 0) != 0 || bit(b_, 5)) return unpredictable();
        } else {
          i_.rm = fm(dp);
        }
        return fp_finish(dp);
      case 0b0110:
      case 0b0111:
        if (opc2 == 7 && high) {
          i_.op = Op::VcvtPrecision;  // kDouble: from double
          i_.rd = fd(!dp), i_.rm = fm(dp);
          fp_finish(dp);
          if (isa_.fp != Isa::Double) coprocessor(10);
          return;
        }
        if (!isa_.fp5) return coprocessor(10);
        i_.amount = static_cast<uint8_t>(high ? Rounding::Zero : Rounding::Fpscr);
        flag(Insn::kVariant, opc2 == 7);  // VRINTX: signals inexact
        return fp2(Op::Vrint, dp);
      case 0b1000:
        i_.op = Op::VcvtFromInt;
        i_.rd = fd(dp), i_.rm = fm(false);
        flag(Insn::kUnsigned, !high);
        return fp_finish(dp);
      case 0b1100:
      case 0b1101:
        i_.op = Op::VcvtToInt;
        i_.rd = fd(false), i_.rm = fm(dp);
        i_.amount = static_cast<uint8_t>(high ? Rounding::Zero : Rounding::Fpscr);
        flag(Insn::kUnsigned, !bit(opc2, 0));
        return fp_finish(dp);
      case 0b1010:
      case 0b1011:
      case 0b1110:
      case 0b1111: {
        const uint32_t size = high ? 32 : 16, imm5 = bits(b_, 3, 0) << 1 | bit(b_, 5);
        i_.op = bit(opc2, 2) ? Op::VcvtToFixed : Op::VcvtFromFixed;
        i_.rd = fd(dp);
        i_.amount = static_cast<uint8_t>(size - imm5);  // fraction bits
        i_.imm = size;
        flag(Insn::kUnsigned, bit(opc2, 0));
        fp_finish(dp);
        return unpredictable_if(imm5 > size);
      }
      default: return coprocessor(10);
    }
  }

  // FPv5: encodings outside IT blocks.
  void fp5_operations() {
    if (!isa_.fp5) return coprocessor(10);
    const bool dp = bit(b_, 8), op = bit(b_, 6), high = bit(b_, 7);
    const uint32_t opc2 = bits(a_, 3, 0);
    if (!bit(a_, 7) && !op) {
      static constexpr uint8_t kConditions[] = {0, 6, 10, 12};  // EQ, VS, GE, GT
      i_.amount = kConditions[bits(a_, 5, 4)];
      fp3(Op::Vsel, dp);
    } else if (bit(a_, 7) && bits(a_, 5, 4) == 0) {
      fp3(op ? Op::Vminnm : Op::Vmaxnm, dp);
    } else if (bit(a_, 7) && bits(a_, 5, 4) == 3 && op && bit(opc2, 3)) {
      static constexpr Rounding kModes[] = {Rounding::NearestAway, Rounding::Nearest, Rounding::PlusInfinity,
                                            Rounding::MinusInfinity};
      i_.amount = static_cast<uint8_t>(kModes[bits(opc2, 1, 0)]);
      if (bit(opc2, 2)) {
        i_.op = Op::VcvtToInt;
        i_.rd = fd(false), i_.rm = fm(dp);
        flag(Insn::kUnsigned, !high);
        fp_finish(dp);
      } else {
        if (high) return coprocessor(10);
        fp2(Op::Vrint, dp);
      }
    } else {
      return coprocessor(10);
    }
    if (in_it_ && i_.op != Op::Coprocessor) unpredictable();
  }

  void fp_load_store() {
    const bool pre = bit(a_, 8), up = bit(a_, 7), writeback = bit(a_, 5), load = bit(a_, 4), dp = bit(b_, 8);
    const uint32_t rn = bits(a_, 3, 0), imm8 = bits(b_, 7, 0);
    if (pre == up && writeback) return coprocessor(10);
    if (!pre && !up) return coprocessor(10);
    const uint8_t first = fp_register(bits(b_, 15, 12), bit(a_, 6), dp);
    if (no_such_register_) return coprocessor(10);
    i_.rn = static_cast<uint8_t>(rn);
    i_.rd = dp ? static_cast<uint8_t>(first * 2) : first;  // always an S number
    if (pre && !writeback) {
      i_.op = load ? Op::Vldr : Op::Vstr;
      i_.imm = up ? imm8 * 4 : 0u - imm8 * 4;
      flag(Insn::kDouble, dp);
      if (rn != 15) return;
      i_.rn = kZero;
      i_.imm += pc_ & ~3u;
      return unpredictable_if(!load);
    }
    i_.op = load ? Op::Vldm : Op::Vstm;
    i_.amount = static_cast<uint8_t>(dp ? imm8 & ~1u : imm8);  // S registers (FLDMX: one word more is skipped)
    i_.imm = imm8 * 4;
    flag(Insn::kPreIndex, pre);
    flag(Insn::kWriteback, writeback);
    if (rn == 15 && load && !writeback) {
      i_.rn = kZero;
      return unpredictable();
    }
    unpredictable_if(rn == 15 || i_.amount == 0 || i_.rd + i_.amount > 32u);
  }

  void fp_core_pair() {
    const bool to_core = bit(a_, 4), dp = bit(b_, 8);
    const uint32_t rt = bits(b_, 15, 12), rt2 = bits(a_, 3, 0);
    if ((b_ & 0xD0) != 0x10 || !bit(a_, 6)) return coprocessor(10);
    const uint8_t m = fm(dp);
    if (no_such_register_) return coprocessor(10);
    three(to_core ? Op::VmovToCore2 : Op::VmovFromCore2, rt, kZero, dp ? m * 2u : m);
    i_.ra = static_cast<uint8_t>(rt2);
    unpredictable_if(sp_or_pc(rt) || sp_or_pc(rt2) || (!dp && m == 31) || (to_core && rt == rt2));
  }

  void fp_core_transfer() {
    const bool to_core = bit(a_, 4), dp = bit(b_, 8);
    const uint32_t rt = bits(b_, 15, 12), op = bits(a_, 7, 5);
    if (!dp && op == 0b111) {
      if (bits(a_, 3, 0) != 1) return coprocessor(10);
      three(to_core ? Op::Vmrs : Op::Vmsr, rt, kZero, kZero);  // VMRS rd = 15: to the flags
      return unpredictable_if(rt == 13 || (rt == 15 && !to_core));
    }
    uint32_t s;
    if (!dp) {
      if (op != 0) return coprocessor(10);
      s = fn(false);
    } else {
      if (bit(op, 2) || bit(op, 1) || bits(b_, 6, 5) != 0 || bit(b_, 7)) return coprocessor(10);
      s = bits(a_, 3, 0) * 2 + bit(op, 0);
    }
    three(to_core ? Op::VmovToCore : Op::VmovFromCore, rt, kZero, s);
    unpredictable_if(sp_or_pc(rt));
  }

  const Isa& isa_;
  uint32_t pc_;  // as the instruction reads it: its address + 4
  uint32_t a_, b_;
  bool in_it_, in_it_not_last_;
  bool no_such_register_ = false;
  Insn i_;
};

constexpr const char* kNames[] = {
#define X(name) #name,
    COSTAR_ARM_OPS(X)
#undef X
};

}  // namespace

Insn decode(const Isa& isa, uint32_t address, uint16_t first, uint16_t second, uint8_t it) {
  return Decoder(isa, address, first, second, it).decode();
}

const char* name(Op op) { return kNames[static_cast<unsigned>(op)]; }

std::string describe(const Insn& i) {
  return std::format("{} rd={} rn={} rm={} ra={} imm=0x{:x} shift={}/{} flags=0x{:02x} cond={} length={}", name(i.op), i.rd,
                     i.rn, i.rm, i.ra, i.imm, static_cast<int>(i.shift), i.amount, i.flags, i.cond, i.length);
}

}  // namespace costar::target::arm

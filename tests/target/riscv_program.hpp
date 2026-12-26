#pragma once

#include <cstdint>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <vector>

#include "costar/target/riscv/boards.hpp"
#include "costar/target/system.hpp"
#include "fakes.hpp"

// RISC-V test programs written as instructions, so that the tests need no cross
// compiler, and a board to run them on.
namespace costar::target::riscv::test {

enum Reg : uint32_t { zero, ra, sp, gp, tp, t0, t1, t2, s0, s1, a0, a1, a2, a3, a4, a5, a6, a7, s2, s3, s4, s5 };

constexpr uint32_t r_type(uint32_t opcode, uint32_t funct3, uint32_t funct7, uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return funct7 << 25 | rs2 << 20 | rs1 << 15 | funct3 << 12 | rd << 7 | opcode;
}
constexpr uint32_t i_type(uint32_t opcode, uint32_t funct3, uint32_t rd, uint32_t rs1, int32_t imm) {
  return static_cast<uint32_t>(imm) << 20 | rs1 << 15 | funct3 << 12 | rd << 7 | opcode;
}
constexpr uint32_t s_type(uint32_t funct3, uint32_t rs2, uint32_t rs1, int32_t offset) {
  const auto imm = static_cast<uint32_t>(offset);
  return (imm >> 5 & 0x7F) << 25 | rs2 << 20 | rs1 << 15 | funct3 << 12 | (imm & 0x1F) << 7 | 0x23;
}
constexpr uint32_t b_type(uint32_t funct3, uint32_t rs1, uint32_t rs2, int32_t offset) {
  const auto imm = static_cast<uint32_t>(offset);
  return (imm >> 12 & 1) << 31 | (imm >> 5 & 0x3F) << 25 | rs2 << 20 | rs1 << 15 | funct3 << 12 | (imm >> 1 & 0xF) << 8 |
         (imm >> 11 & 1) << 7 | 0x63;
}

constexpr uint32_t addi(Reg rd, Reg rs1, int32_t imm) { return i_type(0x13, 0, rd, rs1, imm); }
constexpr uint32_t add(Reg rd, Reg rs1, Reg rs2) { return r_type(0x33, 0, 0, rd, rs1, rs2); }
constexpr uint32_t mul(Reg rd, Reg rs1, Reg rs2) { return r_type(0x33, 0, 1, rd, rs1, rs2); }
constexpr uint32_t lui(Reg rd, uint32_t upper) { return upper << 12 | uint32_t{rd} << 7 | 0x37; }
constexpr uint32_t lw(Reg rd, Reg base, int32_t offset) { return i_type(0x03, 2, rd, base, offset); }
constexpr uint32_t lh(Reg rd, Reg base, int32_t offset) { return i_type(0x03, 1, rd, base, offset); }
constexpr uint32_t lbu(Reg rd, Reg base, int32_t offset) { return i_type(0x03, 4, rd, base, offset); }
constexpr uint32_t sw(Reg value, Reg base, int32_t offset) { return s_type(2, value, base, offset); }
constexpr uint32_t sb(Reg value, Reg base, int32_t offset) { return s_type(0, value, base, offset); }
constexpr uint32_t beq(Reg a, Reg b, int32_t offset) { return b_type(0, a, b, offset); }
constexpr uint32_t bne(Reg a, Reg b, int32_t offset) { return b_type(1, a, b, offset); }
constexpr uint32_t jalr(Reg rd, Reg base) { return i_type(0x67, 0, rd, base, 0); }
constexpr uint32_t csrrw(Reg rd, uint32_t csr, Reg rs1) { return i_type(0x73, 1, rd, rs1, static_cast<int32_t>(csr)); }
constexpr uint32_t csrrs(Reg rd, uint32_t csr, Reg rs1) { return i_type(0x73, 2, rd, rs1, static_cast<int32_t>(csr)); }
constexpr uint32_t csrr(Reg rd, uint32_t csr) { return csrrs(rd, csr, zero); }
constexpr uint32_t csrw(uint32_t csr, Reg rs1) { return csrrw(zero, csr, rs1); }
constexpr uint32_t lr_w(Reg rd, Reg address) { return r_type(0x2F, 2, 0x08, rd, address, 0); }
constexpr uint32_t sc_w(Reg rd, Reg value, Reg address) { return r_type(0x2F, 2, 0x0C, rd, address, value); }

inline constexpr uint32_t kNop = 0x0000'0013, kSelf = 0x0000'006F /* j . */, kEcall = 0x0000'0073, kEbreak = 0x0010'0073,
                          kMret = 0x3020'0073, kWfi = 0x1050'0073, kFenceI = 0x0000'100F;
inline constexpr uint32_t kMstatus = 0x300, kMisa = 0x301, kMie = 0x304, kMtvec = 0x305, kMcounteren = 0x306,
                          kMscratch = 0x340, kMepc = 0x341, kMcause = 0x342, kMtval = 0x343, kMip = 0x344, kPmpcfg0 = 0x3A0,
                          kPmpaddr0 = 0x3B0, kMcycle = 0xB00, kMinstret = 0xB02, kTime = 0xC01;

inline constexpr uint32_t kCode = 0x8000'0000, kHandler = 0x8000'0800, kData = 0x8000'4000;
inline constexpr uint32_t kClint = 0x0200'0000, kPlic = 0x0C00'0000, kUart = 0x1000'0000;

class Program {
 public:
  Program& operator()(std::initializer_list<uint32_t> instructions) {
    for (const uint32_t word : instructions) halfwords(word);
    return *this;
  }
  Program& halfword(uint16_t bits) {
    bytes_.push_back(static_cast<uint8_t>(bits));
    bytes_.push_back(static_cast<uint8_t>(bits >> 8));
    return *this;
  }
  // Always two instructions.
  Program& li(Reg rd, uint32_t value) {
    const auto low = static_cast<int32_t>(value << 20) >> 20;
    return (*this)({lui(rd, (value - static_cast<uint32_t>(low)) >> 12), addi(rd, rd, low)});
  }
  // Goes on at `address`, with nops up to there.
  Program& at(uint32_t address) {
    if (address < here()) throw std::logic_error("Program::at: addresses only go up");
    while (bytes_.size() < address - kCode) (*this)({kNop});
    return *this;
  }
  uint32_t here() const { return kCode + static_cast<uint32_t>(bytes_.size()); }

  ElfImage image() const {
    ElfImage image;
    image.entry = kCode;
    image.segments.push_back({.address = kCode, .bytes = bytes_, .executable = true});
    return image;
  }

 private:
  void halfwords(uint32_t word) {
    halfword(static_cast<uint16_t>(word));
    halfword(static_cast<uint16_t>(word >> 16));
  }
  std::vector<uint8_t> bytes_;
};

// QEMU's virt with 64 KiB of RAM and a 1 GHz core: a cycle is a nanosecond.
inline BoardSpec board(const std::string& isa = "rv32imafdc_zba_zbb_zbc_zbs_zcb_zicond", Params params = {}) {
  BoardSpec spec = qemu_virt({.isa = isa, .hz = 1'000'000'000, .ram_size = 0x1'0000});
  spec.core.params["misaligned"] = false;
  for (const auto& [name, value] : params) spec.core.params[name] = value;
  return spec;
}

struct Machine {
  explicit Machine(const Program& program, const BoardSpec& spec = board()) : system(spec, program.image(), out) {}

  // Until `horizon`, whatever is sent meanwhile.
  void run(Time horizon) {
    while (system.run(horizon) == System::Stop::Sent) {
    }
  }
  uint32_t x(Reg reg) { return static_cast<uint32_t>(system.core().read_register(reg)); }
  uint32_t word(uint32_t address) { return system.bus().peek(address, 4).value_or(0xDEAD'DEAD); }
  uint64_t named(const std::string& name) {
    const auto& registers = system.core().registers();
    for (size_t i = 0; i < registers.size(); ++i) {
      if (registers[i].name == name) return system.core().read_register(i);
    }
    throw std::out_of_range(name);
  }

  Recorder out;
  System system;
};

}  // namespace costar::target::riscv::test

#pragma once

#include "costar/target/riscv/isa.hpp"
#include "costar/target/translate/program.hpp"

namespace costar::target::translate {

class RiscvFrontend final : public Frontend {
 public:
  explicit RiscvFrontend(const riscv::Isa& isa) : isa_(isa) {}

  Instruction decode(uint32_t address, std::span<const uint8_t> code, uint8_t mode) const override;
  bool may_wait(uint32_t start, uint32_t jump, std::span<const uint8_t> code) const override;
  std::string register_name(size_t number) const override;
  uint32_t code_address(uint32_t word) const override;
  std::string prelude() const override;
  std::string configuration() const override;

 private:
  riscv::Isa isa_;
};

}  // namespace costar::target::translate

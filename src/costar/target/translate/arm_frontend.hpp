#pragma once

#include "costar/target/arm/decode.hpp"
#include "costar/target/translate/program.hpp"

namespace costar::target::translate {

class ArmFrontend final : public Frontend {
 public:
  // `loads_constants`: also those behind a function's code, for a core that has to see each load.
  explicit ArmFrontend(const arm::Isa& isa, bool loads_constants = false) : isa_(isa), loads_constants_(loads_constants) {}

  // `mode` is ITSTATE.
  Instruction decode(uint32_t address, std::span<const uint8_t> code, uint8_t mode) const override;
  bool may_wait(uint32_t start, uint32_t jump, std::span<const uint8_t> code) const override;
  std::string register_name(size_t number) const override;
  uint32_t code_address(uint32_t word) const override;
  std::string prelude() const override;
  std::vector<std::string> support() const override;
  std::string configuration() const override;

 private:
  arm::Isa isa_;
  bool loads_constants_;
};

}  // namespace costar::target::translate

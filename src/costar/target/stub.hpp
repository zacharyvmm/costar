#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include "costar/target/board.hpp"
#include "costar/target/peripheral.hpp"

namespace costar::target {

// Type "stub": a peripheral described by a board file alone, for firmware that
// only needs an answer.  Each of PeripheralSpec::registers reads its value;
// writes change its writable bits; and some bits can change by themselves after a
// number of reads or some time, as a "ready" flag does.  Whatever isn't
// described stops the machine, or reads 0 and ignores writes with
// `others = "zero"`.
class Stub final : public Peripheral {
 public:
  Stub(Chip& chip, const PeripheralSpec& spec);

  uint32_t read(uint32_t offset, unsigned width) override;
  void write(uint32_t offset, uint32_t value, unsigned width) override;
  std::optional<uint32_t> peek(uint32_t offset, unsigned width) const override;
  std::string register_name(uint32_t offset) const override;
  void reset() override;
  void state(StateIo& io) override;

 private:
  struct Register {
    StubRegister spec;
    size_t starts_with;  // the register whose writes start the count: itself if none, which then never do
    bool changes = false;  // by itself, and may still
    uint32_t value = 0;
    uint64_t reads = 0;
    Time since = 0;
  };
  static uint32_t mask(unsigned width) { return width == 4 ? UINT32_MAX : (1u << 8 * width) - 1; }
  size_t index_of(uint32_t offset) const;  // registers_.size(): none
  void start(Register& reg);
  // Whether the bits that change by themselves have.
  bool changed(const Register& reg) const;
  uint32_t value_of(const Register& reg) const;
  void refuse(const char* does, uint32_t offset);

  std::vector<Register> registers_;
  bool others_are_zero_ = false;
};

std::unique_ptr<Peripheral> make_stub(Chip& chip, const PeripheralSpec& spec);

}  // namespace costar::target

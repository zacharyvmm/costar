#pragma once

#include <memory>
#include <optional>

#include "costar/target/system.hpp"

namespace costar::target {

// A device to wait for, with registers that say how long they stay as they are.
class Gauge final : public Peripheral {
 public:
  static constexpr uint32_t kLevel = 0;      // 1 every other kHalf ns
  static constexpr uint32_t kCount = 4;      // of kTick ns
  static constexpr uint32_t kReads = 8;      // of this register: reading it does something
  static constexpr uint32_t kAlarm = 12;     // written: so many ns until kRang is 1, and an interrupt pulses
  static constexpr uint32_t kRang = 16;      // cleared by writing anything
  static constexpr uint32_t kUnknown = 20;   // as kCount, but it doesn't say how long
  static constexpr Time kHalf = 5'003, kTick = 37;
  static constexpr unsigned kLine = 4;

  using Peripheral::Peripheral;
  uint32_t read(uint32_t offset, unsigned) override { return offset == kReads ? ++reads_ : value(offset); }
  void write(uint32_t offset, uint32_t value, unsigned) override {
    if (offset == kAlarm) chip_.schedule(*this, chip_.now() + value);
    if (offset == kRang) rang_ = 0;
  }
  std::optional<Steady> steady(uint32_t offset, unsigned) const override {
    const Time now = chip_.now();
    switch (offset) {
      case kLevel: return Steady{value(offset), now - now % kHalf + kHalf};
      case kCount: return Steady{value(offset), now - now % kTick + kTick};
      case kRang: return Steady{value(offset)};
      default: return std::nullopt;
    }
  }
  void reset() override { rang_ = 0; }
  void on_time() override {
    rang_ = 1;
    chip_.set_irq(kLine, true);
    chip_.set_irq(kLine, false);
  }
  void state(StateIo& io) override { io(reads_, rang_); }

  static void add_to(Catalog& types) {
    types.peripherals["gauge"] = [](Chip& chip, const PeripheralSpec& spec) {
      return std::make_unique<Gauge>(chip, spec.name);
    };
  }

 private:
  uint32_t value(uint32_t offset) const {
    const auto now = static_cast<uint64_t>(chip_.now());
    switch (offset) {
      case kLevel: return static_cast<uint32_t>(now / kHalf % 2);
      case kCount: case kUnknown: return static_cast<uint32_t>(now / kTick);
      case kRang: return rang_;
      default: return 0;
    }
  }

  uint32_t reads_ = 0, rang_ = 0;
};

}  // namespace costar::target

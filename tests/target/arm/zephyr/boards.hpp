#pragma once

#include <algorithm>
#include <deque>
#include <format>
#include <initializer_list>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "costar/target/arm/stellaris.hpp"

// The machines QEMU has and Zephyr supports, as far as Zephyr's kernel tests
// need them: a console and, on the micro:bit, the system timer.  They are for
// tests, and leave out what those never touch.
namespace costar::target {

// The UART of Arm's Cortex-M System Design Kit.  Sending takes no time.
class CmsdkUart final : public Peripheral {
 public:
  // Interrupt lines: receive, transmit.
  CmsdkUart(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name), irqs_(spec.irqs) {
    if (irqs_.size() != 2) throw std::invalid_argument("board: " + spec.name + " needs two interrupt lines");
  }

  uint32_t read(uint32_t offset, unsigned width) override {
    const uint32_t value = peek(offset, width).value_or(0);
    if (offset == kData) full_ = false;
    return value;
  }
  std::optional<uint32_t> peek(uint32_t offset, unsigned) const override {
    switch (offset) {
      case kData: return received_;
      case kState: return uint32_t{full_} << 1 | uint32_t{overrun_} << 3;
      case kControl: return control_;
      case kInterrupts: return interrupts_;
      case kDivisor: return divisor_;
      default: return 0;
    }
  }
  void write(uint32_t offset, uint32_t value, unsigned) override {
    switch (offset) {
      case kData:
        if ((control_ & 1) == 0) return;
        chip_.send(name(), {static_cast<uint8_t>(value)});
        if ((control_ & 4) != 0) interrupts_ |= 1;
        break;
      case kState: overrun_ = overrun_ && (value & 8) == 0; break;
      case kControl: control_ = value & 0x7F; break;
      case kInterrupts: interrupts_ &= ~value; break;
      case kDivisor: divisor_ = value & 0xFFFFF; break;
      default: chip_.unsupported(std::format("{}: no register at offset {:#x}", name(), offset));
    }
    update();
  }
  void receive(std::string_view, Frame frame) override {
    for (const uint8_t character : frame) {
      if ((control_ & 2) == 0) continue;
      if (full_) {
        overrun_ = true;
        continue;
      }
      received_ = character;
      full_ = true;
      if ((control_ & 8) != 0) interrupts_ |= 2;
    }
    update();
  }
  void reset() override {
    received_ = 0;
    full_ = overrun_ = false;
    control_ = interrupts_ = divisor_ = 0;
    update();
  }
  std::vector<DeviceSpec> devices() const override { return {{name(), DeviceKind::Channel, irqs_[0]}}; }
  void state(StateIo& io) override { io(received_, full_, overrun_, control_, interrupts_, divisor_); }

 private:
  enum : uint32_t { kData = 0, kState = 4, kControl = 8, kInterrupts = 0xC, kDivisor = 0x10 };

  void update() {
    chip_.set_irq(irqs_[0], (interrupts_ & 2) != 0);
    chip_.set_irq(irqs_[1], (interrupts_ & 1) != 0);
  }

  std::vector<unsigned> irqs_;
  uint8_t received_ = 0;
  bool full_ = false, overrun_ = false;
  uint32_t control_ = 0, interrupts_ = 0, divisor_ = 0;
};

// The UART of Nordic's nRF51.  Sending takes no time.
class NrfUart final : public Peripheral {
 public:
  NrfUart(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name), irq_(spec.irqs.at(0)) {}

  uint32_t read(uint32_t offset, unsigned width) override {
    const uint32_t value = peek(offset, width).value_or(0);
    if (offset == kReceived && !received_.empty()) {
      received_.pop_front();
      ready_ = !received_.empty();
      update();
    }
    return value;
  }
  std::optional<uint32_t> peek(uint32_t offset, unsigned) const override {
    switch (offset) {
      case kReceiveReady: return ready_;
      case kSendReady: return sent_;
      case kEnableInterrupts:
      case kDisableInterrupts: return enabled_;
      case kReceived: return received_.empty() ? 0 : received_.front();
      default: return 0;
    }
  }
  void write(uint32_t offset, uint32_t value, unsigned) override {
    switch (offset) {
      case kStartReceiving: receiving_ = true; break;
      case kStopReceiving: receiving_ = false; break;
      case kStartSending: sending_ = true; break;
      case kStopSending: sending_ = false; break;
      case kReceiveReady: ready_ = value != 0; break;
      case kSendReady: sent_ = value != 0; break;
      case kEnableInterrupts: enabled_ |= value; break;
      case kDisableInterrupts: enabled_ &= ~value; break;
      case kSend:
        if (!sending_) return;
        chip_.send(name(), {static_cast<uint8_t>(value)});
        sent_ = true;
        break;
      default: break;  // pins, speed and errors
    }
    update();
  }
  void receive(std::string_view, Frame frame) override {
    if (!receiving_) return;
    received_.insert(received_.end(), frame.begin(), frame.end());
    ready_ = !received_.empty();
    update();
  }
  void reset() override {
    received_.clear();
    receiving_ = sending_ = ready_ = sent_ = false;
    enabled_ = 0;
    update();
  }
  std::vector<DeviceSpec> devices() const override { return {{name(), DeviceKind::Channel, irq_}}; }
  void state(StateIo& io) override { io(received_, receiving_, sending_, ready_, sent_, enabled_); }

 private:
  enum : uint32_t {
    kStartReceiving = 0, kStopReceiving = 4, kStartSending = 8, kStopSending = 0xC, kReceiveReady = 0x108,
    kSendReady = 0x11C, kEnableInterrupts = 0x304, kDisableInterrupts = 0x308, kReceived = 0x518, kSend = 0x51C,
  };

  void update() { chip_.set_irq(irq_, (ready_ && (enabled_ & 1 << 2) != 0) || (sent_ && (enabled_ & 1 << 7) != 0)); }

  unsigned irq_;
  std::deque<uint8_t> received_;
  bool receiving_ = false, sending_ = false, ready_ = false, sent_ = false;
  uint32_t enabled_ = 0;
};

// The nRF51's TIMER in timer mode, always 32 bits wide.
class NrfTimer final : public Peripheral {
 public:
  NrfTimer(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name), irq_(spec.irqs.at(0)) {}

  uint32_t read(uint32_t offset, unsigned width) override { return peek(offset, width).value_or(0); }
  std::optional<uint32_t> peek(uint32_t offset, unsigned) const override {
    if (offset >= kEvents && offset < kEvents + 16) return matched_[(offset - kEvents) / 4];
    if (offset >= kCompare && offset < kCompare + 16) return compare_[(offset - kCompare) / 4];
    if (offset == kEnableInterrupts || offset == kDisableInterrupts) return enabled_;
    return offset == kPrescaler ? prescaler_ : 0;
  }
  void write(uint32_t offset, uint32_t value, unsigned) override {
    if (offset >= kCapture && offset < kCapture + 16) {
      compare_[(offset - kCapture) / 4] = static_cast<uint32_t>(ticks());
    } else if (offset >= kEvents && offset < kEvents + 16) {
      matched_[(offset - kEvents) / 4] = value != 0;
    } else if (offset >= kCompare && offset < kCompare + 16) {
      compare_[(offset - kCompare) / 4] = value;
    } else {
      switch (offset) {
        case kStart: start(ticks()); break;
        case kStop:
          stopped_at_ = ticks();
          running_ = false;
          break;
        case kClear:
          stopped_at_ = 0;
          since_ = chip_.now();
          break;
        case kEnableInterrupts: enabled_ |= value; break;
        case kDisableInterrupts: enabled_ &= ~value; break;
        case kPrescaler: prescaler_ = value & 15; break;
        case kMode:
          if (value != 0) chip_.unsupported(name() + ": only timer mode is modelled");
          break;
        case kWidth:
          if (value != 3) chip_.unsupported(name() + ": only 32 bits are modelled");
          break;
        default: chip_.unsupported(std::format("{}: no register at offset {:#x}", name(), offset));
      }
    }
    update();
  }
  void on_time() override {
    for (size_t n = 0; n < 4; ++n) matched_[n] |= static_cast<uint32_t>(ticks()) == compare_[n];
    update();
  }
  void reset() override {
    running_ = false;
    since_ = 0;
    stopped_at_ = 0;
    prescaler_ = 4;
    enabled_ = 0;
    for (size_t n = 0; n < 4; ++n) compare_[n] = 0, matched_[n] = false;
    update();
  }
  void state(StateIo& io) override {
    io(running_, since_, stopped_at_, prescaler_, enabled_, compare_, matched_);
  }

 private:
  enum : uint32_t {
    kStart = 0, kStop = 4, kClear = 0xC, kCapture = 0x40, kEvents = 0x140, kEnableInterrupts = 0x304,
    kDisableInterrupts = 0x308, kMode = 0x504, kWidth = 0x508, kPrescaler = 0x510, kCompare = 0x540,
  };

  // 16 MHz >> prescaler_, counted from since_.
  uint64_t ticks() const {
    if (!running_) return stopped_at_;
    return stopped_at_ + (static_cast<uint64_t>(chip_.now() - since_) * 16 / 1000 >> prescaler_);
  }
  Time time_of(uint64_t tick) const {
    return since_ + static_cast<Time>((((tick - stopped_at_) << prescaler_) * 1000 + 15) / 16);
  }
  void start(uint64_t from) {
    stopped_at_ = from;
    since_ = chip_.now();
    running_ = true;
  }
  void update() {
    bool line = false;
    Time next = kNever;
    const uint64_t now = ticks();
    for (size_t n = 0; n < 4; ++n) {
      line |= matched_[n] && (enabled_ >> (16 + n) & 1) != 0;
      const uint32_t distance = compare_[n] - static_cast<uint32_t>(now);
      const uint64_t match = now + (distance == 0 ? uint64_t{1} << 32 : distance);
      if (running_) next = std::min(next, time_of(match));
    }
    chip_.set_irq(irq_, line);
    chip_.schedule(*this, next);
  }

  unsigned irq_;
  bool running_ = false;
  Time since_ = 0;
  uint64_t stopped_at_ = 0;  // the count at since_
  uint32_t prescaler_ = 4, enabled_ = 0;
  uint32_t compare_[4] = {};
  bool matched_[4] = {};
};

// Registers that all read as one value, whatever is written.
class Constant final : public Peripheral {
 public:
  Constant(Chip& chip, const PeripheralSpec& spec, uint32_t value) : Peripheral(chip, spec.name), value_(value) {}
  uint32_t read(uint32_t, unsigned) override { return value_; }
  void write(uint32_t, uint32_t, unsigned) override {}
  void reset() override {}
  void state(StateIo&) override {}

 private:
  uint32_t value_;
};

inline Catalog test_catalog() {
  Catalog types = catalog();
  types.peripherals["cmsdk-uart"] = [](Chip& chip, const PeripheralSpec& spec) {
    return std::make_unique<CmsdkUart>(chip, spec);
  };
  types.peripherals["nrf51-uart"] = [](Chip& chip, const PeripheralSpec& spec) {
    return std::make_unique<NrfUart>(chip, spec);
  };
  types.peripherals["nrf51-timer"] = [](Chip& chip, const PeripheralSpec& spec) {
    return std::make_unique<NrfTimer>(chip, spec);
  };
  // "done" in every event register: a clock that starts at once.
  types.peripherals["ones"] = [](Chip& chip, const PeripheralSpec& spec) {
    return std::make_unique<Constant>(chip, spec, 1);
  };
  types.peripherals["zeros"] = [](Chip& chip, const PeripheralSpec& spec) {
    return std::make_unique<Constant>(chip, spec, 0);
  };
  return types;
}

// The registers of what Zephyr sets up but the suites don't use: timers, GPIO, I2C, LEDs.
inline void add_unused(BoardSpec& board, std::initializer_list<std::pair<uint32_t, uint32_t>> ranges) {
  for (const auto& [base, size] : ranges) {
    board.peripherals.push_back({.type = "zeros", .name = std::format("unused-{:x}", base), .base = base, .size = size});
  }
}

// `count` UARTs from `base`, with lines from `irq`: receive and transmit of each in turn.
inline void add_uarts(BoardSpec& board, unsigned count, uint32_t base, unsigned irq) {
  for (unsigned n = 0; n < count; ++n) {
    board.peripherals.push_back({.type = "cmsdk-uart", .name = std::format("uart{}", n), .base = base + n * 0x1000,
                                 .size = 0x1000, .irqs = {irq + 2 * n, irq + 2 * n + 1}});
  }
}

// Arm's MPS2+ board with the images of application notes 386 (Cortex-M4) and 500 (M7).
inline BoardSpec mps2(const std::string& name, const std::string& core, const std::string& fpu) {
  BoardSpec board;
  board.name = name;
  board.core = {.type = core, .hz = 25'000'000, .irq_lines = 32, .params = {{"priority_bits", int64_t{3}}, {"fpu", fpu}}};
  board.memories = {{.name = "code", .base = 0, .size = 4 << 20}, {.name = "sram", .base = 0x2000'0000, .size = 4 << 20}};
  add_uarts(board, 3, 0x4000'4000, 0);
  add_unused(board, {{0x4000'0000, 0x3000}, {0x4000'8000, 0x1000}, {0x4001'0000, 0x2'0000}});
  return board;
}

// The same with application note 521: a Cortex-M33 in an SSE-200, where bit 28 of an address says Secure.
inline BoardSpec mps2_an521() {
  BoardSpec board;
  board.name = "mps2-an521";
  board.core = {.type = "cortex-m33", .hz = 20'000'000, .irq_lines = 96};
  board.core.params = {{"fpu", std::string("sp")},
                       {"priority_bits", int64_t{3}},
                       {"vtor", int64_t{0x1000'0000}},
                       {"idau", std::string("0x0-0x0fffffff:ns, 0x10000000-0x1fffffff:nsc, 0x20000000-0x2fffffff:ns, "
                                            "0x30000000-0x3fffffff:nsc, 0x40000000-0x4fffffff:ns, "
                                            "0x50000000-0x5fffffff:s")}};
  board.memories = {{.name = "code", .base = 0x1000'0000, .size = 4 << 20},
                    {.name = "sram", .base = 0x3800'0000, .size = 4 << 20}};
  board.aliases = {{0, 0x1000'0000, 4 << 20}, {0x2800'0000, 0x3800'0000, 4 << 20}};
  add_uarts(board, 5, 0x5020'0000, 32);
  add_unused(board, {{0x5000'0000, 0x5000}, {0x5008'1000, 0x1000}, {0x5010'0000, 0x4000}, {0x5020'7000, 0x7000},
                     {0x5030'2000, 0x1000}});
  return board;
}

inline BoardSpec test_board(const std::string& name) {
  if (name == "lm3s6965evb") return arm::lm3s6965evb();
  if (name == "mps2-an386") return mps2(name, "cortex-m4", "sp");
  if (name == "mps2-an500") return mps2(name, "cortex-m7", "dp");
  if (name == "mps2-an521") return mps2_an521();
  if (name == "microbit") {
    return {
        .name = name,
        .core = {.type = "cortex-m0", .hz = 16'000'000, .irq_lines = 32},
        .memories = {{.name = "flash", .base = 0, .size = 256 << 10, .writable = false},
                     {.name = "sram", .base = 0x2000'0000, .size = 16 << 10}},
        .peripherals = {{.type = "ones", .name = "clock", .base = 0x4000'0000, .size = 0x1000},
                        {.type = "nrf51-uart", .name = "uart0", .base = 0x4000'2000, .size = 0x1000, .irqs = {2}},
                        {.type = "zeros", .name = "gpiote", .base = 0x4000'6000, .size = 0x1000},
                        {.type = "nrf51-timer", .name = "timer0", .base = 0x4000'8000, .size = 0x1000, .irqs = {8}},
                        {.type = "zeros", .name = "gpio", .base = 0x5000'0000, .size = 0x1000},
                        // Which chip and revision it is, for start-up code that works around errata.
                        {.type = "zeros", .name = "ficr", .base = 0x1000'0000, .size = 0x2000},
                        {.type = "zeros", .name = "revision", .base = 0xF000'0000, .size = 0x1000}},
    };
  }
  throw std::invalid_argument("no test board named " + name);
}

}  // namespace costar::target

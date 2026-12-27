// The STM32 peripherals of a few registers: random numbers, CRC, debug support,
// the device's own data, and those that costar doesn't model.
#include <format>

#include "costar/target/stm32/flash.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

// ── RNG (RM0090 ch. 24) ───────────────────────────────────────────────
//
// Not random: splitmix64 from a seed, so runs repeat.  The seed is the board's
// `seed` XOR registers 0 (low 32 bits) and 1 (high) of its registers device,
// read when the generator is switched on: as costar's Zephyr entropy driver.
// A word takes 40 cycles of the 48 MHz clock.  Without that clock, CECS is set
// and no words come.
class Rng final : public Model {
 public:
  Rng(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, {{CR, "CR"}, {SR, "SR"}, {DR, "DR"}}), seed_(static_cast<uint64_t>(int_param(spec, "seed", 0))) {}

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers}}; }
  void input(std::string_view, uint32_t reg, uint32_t value) override {
    if (reg < 2) outside_seed_[reg] = value;
  }
  void clocks_changed() override { run(); }

 private:
  enum : uint32_t { CR = 0x00, SR = 0x04, DR = 0x08 };
  static constexpr uint32_t kOn = bit(2), kInterruptOn = bit(3), kReady = bit(0), kClockError = bit(1), kClockErrorFlag = bit(5);

  void on_reset() override { started_ = false; }
  void on_state(StateIo& io) override { io(outside_seed_, state_, started_); }

  std::optional<Time> steady_until(uint32_t reg) const override { return reg == DR ? std::nullopt : std::optional(kNever); }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = reg_(reg);
    if (reg == DR && (reg_(SR) & kReady) != 0) {
      reg_(SR) &= ~kReady;
      run();
    }
    return result;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == CR) {
      const bool starts = (value & kOn) != 0 && (reg_(CR) & kOn) == 0;
      reg_(CR) = value;
      if (starts && !started_) {
        state_ = seed_ ^ (uint64_t{outside_seed_[1]} << 32 | outside_seed_[0]);
        started_ = true;
      }
      run();
    } else if (reg == SR) {
      reg_(SR) &= value | ~(kClockErrorFlag | bit(6));
      update();
    }
  }

  // Work on the next word, if there is a clock to do it.
  void run() {
    const bool on = (reg_(CR) & kOn) != 0 && clock_hz() != 0;
    const uint64_t hz = rcc() != nullptr ? rcc()->pll48() : 48'000'000;
    reg_(SR) &= ~kClockError;
    if (on && hz == 0) {
      reg_(SR) |= kClockError | kClockErrorFlag;
      warn_once(CR | 1, "the random number generator is on, but its 48 MHz clock is not");
    }
    const bool works = on && hz != 0 && (reg_(SR) & kReady) == 0;
    chip_.schedule(*this, works ? chip_.now() + ticks_to_ns(40, hz) : kNever);
    update();
  }

  void on_time() override {
    state_ += 0x9e37'79b9'7f4a'7c15;
    uint64_t z = state_;
    z = (z ^ z >> 30) * 0xbf58'476d'1ce4'e5b9;
    z = (z ^ z >> 27) * 0x94d0'49bb'1331'11eb;
    reg_(DR) = static_cast<uint32_t>(z ^ z >> 31);
    reg_(SR) |= kReady;
    update();
  }

  void update() { set_irq(0, (reg_(CR) & kInterruptOn) != 0 && (reg_(SR) & (kReady | kClockErrorFlag)) != 0); }

  const uint64_t seed_;
  std::array<uint32_t, 2> outside_seed_{};
  uint64_t state_ = 0;
  bool started_ = false;
};

// ── CRC (RM0090 ch. 4): the Ethernet polynomial, a word at a time ─────

class Crc final : public Model {
 public:
  Crc(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, {{DR, "DR", 0xFFFF'FFFF}, {IDR, "IDR"}, {CR, "CR"}}) {}

 private:
  enum : uint32_t { DR = 0x00, IDR = 0x04, CR = 0x08 };

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == IDR) {
      reg_(IDR) = value & 0xFF;
    } else if (reg == CR) {
      if ((value & 1) != 0) reg_(DR) = 0xFFFF'FFFF;
    } else {
      if (access_width() != 4) warn_once(DR | 1, "DR is written in less than a word: the rest counts as what DR holds");
      uint32_t crc = reg_(DR) ^ value;
      for (int i = 0; i < 32; ++i) crc = (crc & 0x8000'0000) != 0 ? crc << 1 ^ 0x04C1'1DB7 : crc << 1;
      reg_(DR) = crc;
    }
  }
};

// ── DBGMCU (RM0090 ch. 38): which chip this is ────────────────────────
//
// Board parameter: idcode.  The freeze bits are kept and have no effect: costar
// stops the whole machine under a debugger.
class Dbgmcu final : public Model {
 public:
  Dbgmcu(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{IDCODE, "IDCODE", static_cast<uint32_t>(int_param(spec, "idcode", 0x1007'6413))}, {CR, "CR"},
               {APB1FZ, "APB1_FZ"}, {APB2FZ, "APB2_FZ"}}) {}

 private:
  enum : uint32_t { IDCODE = 0x00, CR = 0x04, APB1FZ = 0x08, APB2FZ = 0x0C };
  void on_write(uint32_t reg, uint32_t value) override {
    if (reg != IDCODE) reg_(reg) = value;
  }
};

// ── Device information, 0x1FFF7800 (RM0090 ch. 39, datasheet) ─────────
//
// The one-time programmable area, erased, then the calibration values, the
// unique identifier and the flash's size.  Board parameters: flash_kb, uid
// (24 hexadecimal digits).
class DeviceInfo final : public Peripheral {
 public:
  DeviceInfo(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name), base_(spec.base), bytes_(spec.size, 0xFF) {
    const std::string uid = text_param(spec, "uid", "000000000000000000000001");
    if (uid.size() != 24 || uid.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos) {
      throw std::invalid_argument(name() + ": uid must have 24 hexadecimal digits");
    }
    for (uint32_t i = 0; i < 12; ++i) put(kUid + i, static_cast<uint32_t>(std::stoul(uid.substr(2 * (11 - i), 2), nullptr, 16)), 1);
    put(kFlashSize, static_cast<uint32_t>(int_param(spec, "flash_kb", 1024)), 2);
    // At 3.3 V: VREFINT is 1.21 V; the sensor gives 0.7725 V at 30 degrees and
    // 0.9725 V at 110, as the datasheet's slope has it.
    put(kVrefint, 1501, 2);
    put(kTemperature30, 958, 2);
    put(kTemperature110, 1207, 2);
  }

  uint32_t read(uint32_t offset, unsigned width) override { return peek(offset, width).value_or(0); }
  std::optional<uint32_t> peek(uint32_t offset, unsigned width) const override {
    if (offset + width > bytes_.size()) return std::nullopt;
    uint32_t value = 0;
    for (unsigned i = 0; i < width; ++i) value |= uint32_t{bytes_[offset + i]} << 8 * i;
    return value;
  }
  void write(uint32_t, uint32_t, unsigned) override {
    chip_.unsupported(name() + ": programming the one-time programmable area");
  }
  void reset() override {}
  void state(StateIo&) override {}

 private:
  static constexpr uint32_t kUid = 0x210, kFlashSize = 0x222, kVrefint = 0x22A, kTemperature30 = 0x22C, kTemperature110 = 0x22E;

  void put(uint32_t offset, uint32_t value, unsigned width) {
    for (unsigned i = 0; i < width && offset + i < bytes_.size(); ++i) bytes_[offset + i] = static_cast<uint8_t>(value >> 8 * i);
  }

  const uint32_t base_;
  std::vector<uint8_t> bytes_;
};

// ── Parts of the chip that costar doesn't model ───────────────────────
//
// They exist, so that touching one stops the machine with its name rather than
// a bus fault that looks like a bug in the firmware.
class NotModelled final : public Peripheral {
 public:
  using Peripheral::Peripheral;
  uint32_t read(uint32_t offset, unsigned) override { return report("reads", offset), 0; }
  void write(uint32_t offset, uint32_t, unsigned) override { report("writes", offset); }
  void reset() override {}
  void state(StateIo&) override {}

 private:
  void report(const char* what, uint32_t offset) {
    chip_.unsupported(std::format("{}: firmware {} offset 0x{:03x} of a peripheral that costar does not model", name(), what, offset));
  }
};

}  // namespace

std::unique_ptr<Peripheral> make_rng(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Rng>(chip, spec); }
std::unique_ptr<Peripheral> make_crc(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Crc>(chip, spec); }
std::unique_ptr<Peripheral> make_dbgmcu(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Dbgmcu>(chip, spec); }
std::unique_ptr<Peripheral> make_device_info(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<DeviceInfo>(chip, spec);
}
std::unique_ptr<Peripheral> make_not_modelled(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<NotModelled>(chip, spec.name);
}

}  // namespace costar::target::stm32

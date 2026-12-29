// The STM32 peripherals of a few registers: random numbers, CRC, debug support,
// the device's own data, and those that costar doesn't model.
#include <algorithm>
#include <array>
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
  bool has_own_clock() const override { return true; }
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
    const uint64_t hz = rcc() != nullptr ? rcc()->kernel_rate(*this) : 48'000'000;
    reg_(SR) &= ~kClockError;
    if (on && hz == 0) {
      reg_(SR) |= kClockError | kClockErrorFlag;
      warn_once(CR | 1, "the random number generator is on, but its 48 MHz clock is not");
    }
    const bool works = on && hz != 0 && (reg_(SR) & kReady) == 0;
    chip_.schedule(*this, works ? time_add(chip_.now(), ticks_to_ns(40, hz)) : kNever);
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

// ── The CRC unit of later chips (RM0433 ch. 21, RM0385 ch. 12) ────────
//
// Any polynomial of 7, 8, 16 or 32 bits and initial value, data of 8, 16 or 32 bits,
// and either order of bits.  Board parameter: idr_bits (32, or the 8 of the F7).
class CrcV2 final : public Model {
 public:
  CrcV2(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{DR, "DR", 0xFFFF'FFFF}, {IDR, "IDR"}, {CR, "CR"}, {INIT, "INIT", 0xFFFF'FFFF}, {POL, "POL", 0x04C1'1DB7}}),
        idr_mask_(int_param(spec, "idr_bits", 32) == 8 ? 0xFF : ~0u) {}

 private:
  enum : uint32_t { DR = 0x00, IDR = 0x04, CR = 0x08, INIT = 0x10, POL = 0x14 };

  unsigned size() const {
    static constexpr unsigned kSizes[] = {32, 16, 8, 7};
    return kSizes[bits(reg_(CR), 3, 2)];
  }
  static uint32_t reversed(uint32_t value, unsigned count) {
    uint32_t result = 0;
    for (unsigned i = 0; i < count; ++i) result |= bits(value, i, 1) << (count - 1 - i);
    return result;
  }

  void on_reset() override { remainder_ = ~0u; }
  void on_state(StateIo& io) override { io(remainder_); }

  uint32_t value(uint32_t reg) const override {
    if (reg != DR) return reg_(reg);
    const uint32_t result = bits(remainder_, 0, size());
    return bits(reg_(CR), 7, 1) != 0 ? reversed(result, size()) : result;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case DR: return add(bits(value, 0, 8 * access_width()), 8 * access_width());
      case IDR: reg_(IDR) = value & idr_mask_; return;
      case CR:
        reg_(CR) = value & 0xF8;
        if ((value & 1) != 0) remainder_ = reg_(INIT);
        return;
      case INIT:
        reg_(INIT) = value;
        remainder_ = value;  // "CRC_DR is automatically initialized upon the CRC_INIT register write access"
        return;
      default: reg_(reg) = value;
    }
  }

  void add(uint32_t data, unsigned count) {
    // The bits of each byte, halfword or word are turned around.
    static constexpr unsigned kUnits[] = {1, 8, 16, 32};
    const unsigned unit = std::min(kUnits[bits(reg_(CR), 5, 2)], count);
    uint32_t input = 0;
    for (unsigned at = 0; at < count; at += unit) input |= reversed(bits(data, at, unit), unit) << at;

    const unsigned top = size() - 1;
    const uint32_t polynomial = reg_(POL);
    for (unsigned i = count; i-- > 0;) {
      const bool subtract = (bits(remainder_, top, 1) ^ bits(input, i, 1)) != 0;
      remainder_ = remainder_ << 1 ^ (subtract ? polynomial : 0);
    }
    remainder_ = bits(remainder_, 0, size());
  }

  const uint32_t idr_mask_;
  uint32_t remainder_ = ~0u;
};

// ── DBGMCU (RM0090 ch. 38): which chip this is ────────────────────────
//
// Board parameters: idcode, and freeze = the names of the registers after CR
// ("APB1_FZ APB2_FZ"), which follow it, start at freeze_at, or have an offset of their
// own ("APB3FZ1@0x34").  The freeze bits are kept and have no effect: costar stops the
// whole machine under a debugger.
class Dbgmcu final : public Model {
 public:
  Dbgmcu(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, table(spec)) {}

 private:
  enum : uint32_t { IDCODE = 0x00, CR = 0x04 };
  static Registers table(const PeripheralSpec& spec) {
    Registers all = {{IDCODE, "IDCODE", static_cast<uint32_t>(int_param(spec, "idcode", 0x1007'6413))}, {CR, "CR"}};
    uint32_t at = static_cast<uint32_t>(int_param(spec, "freeze_at", 0x08));
    for (const std::string& text : words(text_param(spec, "freeze", "APB1_FZ APB2_FZ"))) {
      const size_t mark = text.find('@');
      if (mark != std::string::npos) at = static_cast<uint32_t>(std::stoul(text.substr(mark + 1), nullptr, 0));
      all.push_back({at, text.substr(0, mark)});
      at += 4;
    }
    return all;
  }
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
    const auto place = [&](const char* key, int64_t fallback) { return static_cast<uint32_t>(int_param(spec, key, fallback)); };
    const std::string uid = text_param(spec, "uid", "000000000000000000000001");
    if (uid.size() != 24 || uid.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos) {
      throw std::invalid_argument(name() + ": uid must have 24 hexadecimal digits");
    }
    for (uint32_t i = 0; i < 12; ++i) put(place("uid_at", 0x210) + i, static_cast<uint32_t>(std::stoul(uid.substr(2 * (11 - i), 2), nullptr, 16)), 1);
    put(place("flash_size_at", 0x222), place("flash_kb", 1024), 2);
    // At 3.3 V: VREFINT is 1.21 V; the sensor gives 0.7725 V at 30 degrees and
    // 0.9725 V at 110, as the datasheet's slope has it.
    put(place("vrefint_at", 0x22A), place("vrefint", 1501), 2);
    put(place("temperature30_at", 0x22C), place("temperature30", 958), 2);
    put(place("temperature110_at", 0x22E), place("temperature110", 1207), 2);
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
  void put(uint32_t offset, uint32_t value, unsigned width) {
    for (unsigned i = 0; i < width && offset + i < bytes_.size(); ++i) bytes_[offset + i] = static_cast<uint8_t>(value >> 8 * i);
  }

  const uint32_t base_;
  std::vector<uint8_t> bytes_;
};

// ── The H7's external memory controller, switched off (RM0433 ch. 22) ──
//
// ST's startup code closes its first bank, which is open after a reset, so that the CPU
// doesn't speculate into it.  The registers keep what is written; switching the
// controller, a NAND bank or an SDRAM on stops the machine, as no memory is there.
class Fmc final : public Model {
 public:
  Fmc(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, table()) {}

 private:
  enum : uint32_t { BCR1 = 0x00, BWTR1 = 0x104, PCR = 0x80, SR = 0x84, PMEM = 0x88, PATT = 0x8C, ECCR = 0x94,
                    SDCR1 = 0x140, SDTR1 = 0x148, SDCMR = 0x150, SDRTR = 0x154, SDSR = 0x158 };
  static constexpr uint32_t kOn = bit(31), kNandOn = bit(2);

  static Registers table() {
    Registers all = {{PCR, "PCR", 0x18}, {SR, "SR", 0x40}, {PMEM, "PMEM", 0xFCFC'FCFC}, {PATT, "PATT", 0xFCFC'FCFC},
                     {ECCR, "ECCR"}, {SDCMR, "SDCMR"}, {SDRTR, "SDRTR"}, {SDSR, "SDSR"}};
    for (uint32_t n = 0; n < 4; ++n) {
      all.push_back({BCR1 + 8 * n, std::format("BCR{}", n + 1), n == 0 ? 0x30DBu : 0x30D2u});
      all.push_back({BCR1 + 8 * n + 4, std::format("BTR{}", n + 1), 0x0FFF'FFFF});
      all.push_back({BWTR1 + 8 * n, std::format("BWTR{}", n + 1), 0x0FFF'FFFF});
    }
    for (uint32_t n = 0; n < 2; ++n) {
      all.push_back({SDCR1 + 4 * n, std::format("SDCR{}", n + 1), 0x2D0});
      all.push_back({SDTR1 + 4 * n, std::format("SDTR{}", n + 1), 0x0FFF'FFFF});
    }
    return all;
  }
  void on_write(uint32_t reg, uint32_t value) override {
    const bool switches_on = (reg == BCR1 && (value & kOn) != 0) || (reg == PCR && (value & kNandOn) != 0) || reg == SDCMR;
    if (switches_on) return unsupported("external memory (" + register_name(reg) + ")");
    if (reg != ECCR && reg != SDSR) reg_(reg) = value;
  }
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
std::unique_ptr<Peripheral> make_crc_v2(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<CrcV2>(chip, spec); }
std::unique_ptr<Peripheral> make_dbgmcu(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Dbgmcu>(chip, spec); }
std::unique_ptr<Peripheral> make_device_info(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<DeviceInfo>(chip, spec);
}
std::unique_ptr<Peripheral> make_fmc(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Fmc>(chip, spec); }
std::unique_ptr<Peripheral> make_not_modelled(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<NotModelled>(chip, spec.name);
}

}  // namespace costar::target::stm32

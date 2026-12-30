// The nRF52 peripherals of a few registers: software events, random numbers, the
// thermometer, the watchdog, the factory's data, and those that costar doesn't
// model.
#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <stdexcept>

#include "costar/target/nrf/clock.hpp"
#include "costar/target/nrf/types.hpp"

namespace costar::target::nrf {

namespace {

// splitmix64: a different 64-bit number for each seed.
uint64_t mixed(uint64_t seed) {
  uint64_t z = seed + 0x9e37'79b9'7f4a'7c15;
  z = (z ^ z >> 30) * 0xbf58'476d'1ce4'e5b9;
  z = (z ^ z >> 27) * 0x94d0'49bb'1331'11eb;
  return z ^ z >> 31;
}

// ── EGU, and the SWI interrupts at the same addresses ─────────────────
class Egu final : public Model {
 public:
  Egu(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, {{TASKS, "TASKS_TRIGGER", 0, 16}, {EVENTS, "EVENTS_TRIGGERED", 0, 16}}) {}

 private:
  void on_task(uint32_t task) override { event(EVENTS + task); }
};

// ── RNG ───────────────────────────────────────────────────────────────
//
// Not random: splitmix64 from a seed, so runs repeat.  The seed is the board's
// `seed`, the machine's number, and registers 0 (low 32 bits) and 1 (high) of
// its registers device, all XORed, when the generator starts for the first time.
// The next byte is made once the last one's event was cleared: firmware can't
// tell, and nothing happens while nobody asks.
class Rng final : public Model {
 public:
  Rng(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{START, "TASKS_START"}, {STOP, "TASKS_STOP"}, {VALRDY, "EVENTS_VALRDY"}, {CONFIG, "CONFIG"}, {VALUE, "VALUE"}},
              {{0, VALRDY, STOP}}),
        seed_(static_cast<uint64_t>(param<int64_t>("seed", 0))) {}

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers}}; }
  void input(std::string_view, uint32_t reg, uint32_t value) override {
    if (reg < 2) outside_seed_[reg] = value;
  }

 private:
  enum : uint32_t { START = 0x000, STOP = 0x004, VALRDY = 0x100, CONFIG = 0x504, VALUE = 0x508 };

  Time period() const { return (reg_(CONFIG) & 1) != 0 ? 120'000 : 30'000; }  // with bias correction, or without

  void on_task(uint32_t task) override {
    on_ = task == START;
    if (on_ && !seeded_) {
      seeded_ = true;
      state_ = seed_ ^ mixed(chip_.serial()) ^ (uint64_t{outside_seed_[1]} << 32 | outside_seed_[0]);
    }
    next_at_ = on_ ? chip_.now() + period() : kNever;
    chip_.schedule(*this, next_at_);
  }

  void on_control() override {
    if (!on_ || next_at_ != kNever || has_happened(VALRDY)) return;
    next_at_ = chip_.now() + period();
    chip_.schedule(*this, next_at_);
  }

  void on_time() override {
    state_ += 0x9e37'79b9'7f4a'7c15;
    reg_(VALUE) = mixed(state_) >> 56;
    next_at_ = kNever;
    const bool wanted_again = is_awaited(VALRDY) && !interrupt_enabled(VALRDY);
    event(VALRDY);
    if (!on_ || !wanted_again) return;
    next_at_ = chip_.now() + period();
    chip_.schedule(*this, next_at_);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == CONFIG) reg_(CONFIG) = value & 1;
  }

  void on_reset() override {
    on_ = seeded_ = false;
    next_at_ = kNever;
  }
  void on_state(StateIo& io) override { io(outside_seed_, state_, on_, seeded_, next_at_); }

  const uint64_t seed_;
  std::array<uint32_t, 2> outside_seed_{};
  uint64_t state_ = 0;
  bool on_ = false, seeded_ = false;
  Time next_at_ = kNever;
};

// ── TEMP ──────────────────────────────────────────────────────────────
//
// Registers device `<name>`: register 0 is the die's temperature in thousandths
// of a degree Celsius, signed.  Parameter: millidegrees, where it starts (25000).
class Temp final : public Model {
 public:
  Temp(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{START, "TASKS_START"}, {STOP, "TASKS_STOP"}, {DATARDY, "EVENTS_DATARDY"}, {TEMP, "TEMP"},
               {0x520, "A", 0, 6}, {0x540, "B", 0, 6}, {0x560, "T", 0, 5}}),
        temperature_(static_cast<int32_t>(param<int64_t>("millidegrees", 25'000))) {}

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers}}; }
  void input(std::string_view, uint32_t reg, uint32_t value) override {
    if (reg == 0) temperature_ = static_cast<int32_t>(value);
  }

 private:
  enum : uint32_t { START = 0x000, STOP = 0x004, DATARDY = 0x100, TEMP = 0x508 };
  static constexpr Time kConversion = 36'000;

  void on_task(uint32_t task) override { chip_.schedule(*this, task == START ? chip_.now() + kConversion : kNever); }
  void on_time() override {
    const int32_t rounding = temperature_ < 0 ? -125 : 125;
    reg_(TEMP) = static_cast<uint32_t>((temperature_ + rounding) / 250);  // quarters of a degree
    event(DATARDY);
  }
  void on_write(uint32_t reg, uint32_t value) override {
    if (reg != TEMP) reg_(reg) = value;  // the calibration, which this thermometer doesn't need
  }
  void on_state(StateIo& io) override { io(temperature_); }

  int32_t temperature_;
};

// ── WDT ───────────────────────────────────────────────────────────────
//
// Once started it can't be stopped, and a soft reset leaves it running.
class Wdt final : public Model {
 public:
  Wdt(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{START, "TASKS_START"}, {TIMEOUT, "EVENTS_TIMEOUT"}, {RUNSTATUS, "RUNSTATUS"}, {REQSTATUS, "REQSTATUS", 1},
               {CRV, "CRV", ~0u}, {RREN, "RREN", 1}, {CONFIG, "CONFIG", 1}, {RR, "RR", 0, kChannels}}) {}

 private:
  enum : uint32_t {
    START = 0x000, TIMEOUT = 0x100, RUNSTATUS = 0x400, REQSTATUS = 0x404, CRV = 0x504, RREN = 0x508, CONFIG = 0x50C, RR = 0x600,
  };
  static constexpr unsigned kChannels = 8;
  static constexpr uint32_t kReload = 0x6E52'4635;
  static constexpr uint32_t kRunsInSleep = bit(0);
  static constexpr uint64_t kHz = 32'768;

  bool running() const { return reg_(RUNSTATUS) != 0; }

  void connect() override {
    clock_ = part<Clock>("clock");
    if (clock_ == nullptr) throw std::invalid_argument(name() + ": the board has no part named clock");
  }

  void on_task(uint32_t) override {
    if (running()) return;
    if ((reg_(CONFIG) & kRunsInSleep) == 0) return unsupported("a watchdog that pauses while the CPU sleeps (CONFIG.SLEEP = 0)");
    reg_(RUNSTATUS) = 1;
    reload();
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg >= RR) {
      if (value == kReload && running()) request_reload((reg - RR) / 4);
    } else if (reg == CRV || reg == RREN || reg == CONFIG) {
      if (running()) return warn_once(reg | 1, register_name(reg) + " is written while the watchdog runs: ignored");
      reg_(reg) = reg == CRV ? std::max(value, 0xFu) : value;
    }
  }

  // Every channel that is enabled has to ask.
  void request_reload(unsigned channel) {
    reg_(REQSTATUS) &= ~bit(channel);
    if (reg_(REQSTATUS) == 0 && !expired_) reload();
  }

  void reload() {
    reg_(REQSTATUS) = reg_(RREN) & 0xFF;
    due_ = chip_.now() + ticks_to_ns(uint64_t{reg_(CRV)} + 1, kHz);
    chip_.schedule(*this, due_);
  }

  void on_time() override {
    if (!expired_) {
      expired_ = true;
      due_ += ticks_to_ns(2, kHz);  // what an interrupt handler has left
      chip_.schedule(*this, due_);
      return event(TIMEOUT);
    }
    clock_->reset_by(Clock::Cause::Watchdog);
    chip_.request_reset();
  }

  bool is_retained(uint32_t) const override { return running() && !expired_; }
  void on_reset() override {
    expired_ = false;
    if (running()) chip_.schedule(*this, due_); else due_ = kNever;
  }
  void on_state(StateIo& io) override { io(due_, expired_); }

  Clock* clock_ = nullptr;
  Time due_ = kNever;
  bool expired_ = false;
};

// ── FICR ──────────────────────────────────────────────────────────────
//
// What the factory wrote into the chip.  A word that this model doesn't know
// reads as erased flash.  Each machine of a world has its own identity, so that
// two of the same board are two devices: it follows from the machine's number.
//
// Parameters: part, variant, package, ram_kb, flash_kb; revision, which chip of
// the family and which build code it is, for Nordic's workarounds.  A board
// can give the 48 bits of DEVICEADDR as device_address.
class Ficr final : public Peripheral {
 public:
  Ficr(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name) {
    ParamReader params(spec.params, spec.name);
    const auto word = [&](std::string_view key, int64_t otherwise) {
      return static_cast<uint32_t>(params.get<int64_t>(key, otherwise));
    };
    const uint32_t part = word("part", 0x52840);
    const uint32_t flash_kb = word("flash_kb", 1024), ram_kb = word("ram_kb", 256);
    words_ = {{0x010, 4096},
              {0x014, flash_kb / 4},
              {0x0A0, 1},  // a random address
              {0x100, part},
              {0x104, word("variant", 0x4141'4330)},
              {0x108, word("package", 0x2004)},
              {0x10C, ram_kb},
              {0x110, flash_kb},
              {0x130, word("chip", 0x08)},
              {0x134, word("revision", 0x03)}};
    const uint32_t identity[] = {0x060, 0x064, 0x080, 0x084, 0x088, 0x08C, 0x090, 0x094, 0x098, 0x09C, 0x0A4, 0x0A8};
    for (const uint32_t offset : identity) {
      const uint64_t seed = chip.serial() << 12 | offset;
      words_[offset] = static_cast<uint32_t>(mixed(seed) >> 32);
    }
    if (spec.params.contains("device_address")) {
      const int64_t address = params.get<int64_t>("device_address", 0);
      if (address < 0 || address > 0xFFFF'FFFF'FFFF) {
        throw std::invalid_argument(spec.name + ": device_address must fit in 48 bits");
      }
      words_[0x0A4] = static_cast<uint32_t>(address);
      words_[0x0A8] = static_cast<uint32_t>(address >> 32);
    }
    params.finish();
  }

  uint32_t read(uint32_t offset, unsigned width) override { return *peek(offset, width); }
  std::optional<uint32_t> peek(uint32_t offset, unsigned width) const override {
    const auto word = words_.find(offset & ~3u);
    const uint32_t whole = word == words_.end() ? ~0u : word->second;
    return whole >> 8 * (offset & 3) & (width == 4 ? ~0u : (1u << 8 * width) - 1);
  }
  void write(uint32_t offset, uint32_t value, unsigned) override {
    chip_.trace("warning", offset, std::format("{}: writes 0x{:x} to offset 0x{:03x}, which is read-only", name(), value, offset));
  }
  void reset() override {}
  void state(StateIo&) override {}

 private:
  std::map<uint32_t, uint32_t> words_;
};

// The component identification of the CPU's ROM table, at its end.  Nordic's
// start-up code tells chips and revisions apart by it.
class RomTable final : public Peripheral {
 public:
  RomTable(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name) {
    ParamReader params(spec.params, spec.name);
    chip_id_ = static_cast<uint32_t>(params.get<int64_t>("chip", 0x08));
    revision_ = static_cast<uint32_t>(params.get<int64_t>("revision", 0x03));
    params.finish();
  }
  uint32_t read(uint32_t offset, unsigned width) override { return *peek(offset, width); }
  std::optional<uint32_t> peek(uint32_t offset, unsigned) const override {
    return offset == 0xFE0 ? chip_id_ : offset == 0xFE8 ? revision_ << 4 : 0;
  }
  void write(uint32_t, uint32_t, unsigned) override {}
  void reset() override {}
  void state(StateIo&) override {}

 private:
  uint32_t chip_id_, revision_;
};

// ── What costar doesn't have ──────────────────────────────────────────
//
// Nordic's start-up code writes undocumented registers of some of these; they are
// listed as parameter `accepts`, offsets separated by spaces.
class NotModelled final : public Peripheral {
 public:
  NotModelled(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name), base_(spec.base) {
    ParamReader params(spec.params, spec.name);
    what_ = params.get<std::string>("what", spec.name);
    std::string text = params.get<std::string>("accepts", "");
    params.finish();
    for (size_t at = 0; at < text.size();) {
      size_t used = 0;
      accepts_.push_back(static_cast<uint32_t>(std::stoul(text.substr(at), &used, 0)));
      at += used;
      while (at < text.size() && text[at] == ' ') ++at;
    }
  }
  uint32_t read(uint32_t offset, unsigned) override {
    // Whether it is on, which start-up code may ask.
    if (offset != ENABLE && !accepted(offset)) refuse(offset, "reads");
    return 0;
  }
  void write(uint32_t offset, uint32_t value, unsigned) override {
    const bool turns_off = offset == ENABLE && value == 0;
    const bool no_interrupts = offset == INTENCLR || (offset >= EVENTS && offset < SHORTS && value == 0);
    if (!turns_off && !no_interrupts && !accepted(offset)) refuse(offset, "writes");
  }
  void reset() override {}
  void state(StateIo&) override {}

 private:
  bool accepted(uint32_t offset) const { return std::ranges::find(accepts_, offset & ~3u) != accepts_.end(); }
  void refuse(uint32_t offset, const char* does) {
    chip_.unsupported(std::format("firmware {} 0x{:08x}: costar doesn't model {}", does, base_ + offset, what_));
  }

  const uint32_t base_;
  std::string what_;
  std::vector<uint32_t> accepts_;
};

}  // namespace

std::unique_ptr<Model> make_egu(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Egu>(chip, spec); }
std::unique_ptr<Model> make_rng(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Rng>(chip, spec); }
std::unique_ptr<Model> make_temp(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Temp>(chip, spec); }
std::unique_ptr<Model> make_wdt(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Wdt>(chip, spec); }
std::unique_ptr<Peripheral> make_rom_table(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<RomTable>(chip, spec);
}

std::unique_ptr<Peripheral> make_ficr(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Ficr>(chip, spec); }
std::unique_ptr<Peripheral> make_not_modelled(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<NotModelled>(chip, spec);
}

}  // namespace costar::target::nrf

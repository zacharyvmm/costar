// SIO (datasheet 2.3.1): what each core reaches in one cycle.  Both see the
// GPIO, spinlock and FIFO registers; the divider and the interpolators are
// each core's own, at the same addresses.
//
// A division takes 8 cycles, as DIV_CSR.READY says.  Its result can be read at
// once, where the chip has an intermediate value: firmware has to wait.
//
// Board: `irqs` = SIO_IRQ_PROC0 and SIO_IRQ_PROC1, each for its core only.
#include <array>
#include <memory>

#include "costar/target/rp2040/clocks.hpp"
#include "costar/target/rp2040/pins.hpp"
#include "costar/target/rp2040/types.hpp"

namespace costar::target::rp2040 {

namespace {

enum : uint32_t {
  CPUID = 0x00, GPIO_IN = 0x04, GPIO_HI_IN = 0x08, GPIO_OUT = 0x10, GPIO_HI_OUT = 0x30, FIFO_ST = 0x50, FIFO_WR = 0x54,
  FIFO_RD = 0x58, SPINLOCK_ST = 0x5C, DIV_UDIVIDEND = 0x60, DIV_UDIVISOR = 0x64, DIV_SDIVIDEND = 0x68,
  DIV_SDIVISOR = 0x6C, DIV_QUOTIENT = 0x70, DIV_REMAINDER = 0x74, DIV_CSR = 0x78, INTERP0 = 0x80, INTERP1 = 0xC0,
  SPINLOCK0 = 0x100, END = 0x180,
};
// Within an interpolator:
enum : uint32_t {
  ACCUM0 = 0x00, ACCUM1 = 0x04, BASE0 = 0x08, BASE1 = 0x0C, BASE2 = 0x10, POP_LANE0 = 0x14, POP_FULL = 0x1C,
  PEEK_LANE0 = 0x20, PEEK_FULL = 0x28, CTRL_LANE0 = 0x2C, CTRL_LANE1 = 0x30, ACCUM0_ADD = 0x34, ACCUM1_ADD = 0x38,
  BASE_1AND0 = 0x3C,
};
constexpr uint32_t kBank0Pins = 0x3FFF'FFFF, kQspiPins = 0x3F;

Registers sio_table() {
  Registers all = {{CPUID, "CPUID", 0, 0}, {GPIO_IN, "GPIO_IN", 0, 0}, {GPIO_HI_IN, "GPIO_HI_IN", 0, 0}};
  for (const bool high : {false, true}) {
    const uint32_t base = high ? GPIO_HI_OUT : GPIO_OUT, pins = high ? kQspiPins : kBank0Pins;
    const std::string name = high ? "GPIO_HI_" : "GPIO_";
    uint32_t at = base;
    for (const char* const what : {"OUT", "OE"}) {
      for (const char* const how : {"", "_SET", "_CLR", "_XOR"}) {
        all.push_back({at, name + what + how, 0, pins});
        at += 4;
      }
    }
  }
  const Registers more = {{FIFO_ST, "FIFO_ST", 2, 0, 0xC}, {FIFO_WR, "FIFO_WR"}, {FIFO_RD, "FIFO_RD", 0, 0},
                          {SPINLOCK_ST, "SPINLOCK_ST", 0, 0}, {DIV_UDIVIDEND, "DIV_UDIVIDEND"},
                          {DIV_UDIVISOR, "DIV_UDIVISOR"}, {DIV_SDIVIDEND, "DIV_SDIVIDEND"},
                          {DIV_SDIVISOR, "DIV_SDIVISOR"}, {DIV_QUOTIENT,
                          "DIV_QUOTIENT"},
                          {DIV_REMAINDER, "DIV_REMAINDER"}, {DIV_CSR, "DIV_CSR", 1, 0}};
  all.insert(all.end(), more.begin(), more.end());
  for (unsigned n = 0; n < 2; ++n) {
    uint32_t at = n == 0 ? INTERP0 : INTERP1;
    const std::string name = n == 0 ? "INTERP0_" : "INTERP1_";
    for (const char* const what : {"ACCUM0", "ACCUM1", "BASE0", "BASE1", "BASE2", "POP_LANE0", "POP_LANE1", "POP_FULL", "PEEK_LANE0",
                                   "PEEK_LANE1", "PEEK_FULL", "CTRL_LANE0", "CTRL_LANE1", "ACCUM0_ADD",
                                   "ACCUM1_ADD", "BASE_1AND0"}) {
      const uint32_t in = at & 0x3F;
      const uint32_t writable = in == CTRL_LANE0 ? (n == 0 ? 0x3F'FFFF : 0x5F'FFFF) : in == CTRL_LANE1 ? 0x1F'FFFF : ~0u;
      all.push_back({at, name + what, 0, writable});
      at += 4;
    }
  }
  add_registers(all, 32, 4, {{SPINLOCK0, "SPINLOCK"}});
  return all;
}

// One of the messages' queues: to a core, from the other.
struct Fifo {
  static constexpr uint32_t kDepth = 8;
  std::array<uint32_t, kDepth> words{};
  uint32_t first = 0, count = 0;

  void push(uint32_t word) { words[(first + count++) % kDepth] = word; }
  uint32_t pop() {
    const uint32_t word = words[first];
    first = (first + 1) % kDepth;
    --count;
    return word;
  }
};

struct Divider {
  uint32_t dividend = 0, divisor = 0, quotient = 0, remainder = 0;
  bool is_signed = false, dirty = false;
  Time ready_at = 0;

  void divide() {
    dirty = true;
    const bool negative = is_signed && (dividend >> 31) != 0;
    const bool negative_divisor = is_signed && (divisor >> 31) != 0;
    const uint32_t a = negative ? 0 - dividend : dividend, b = negative_divisor ? 0 - divisor : divisor;
    quotient = b == 0 ? ~0u : a / b;
    remainder = b == 0 ? a : a % b;
    if (negative != negative_divisor) quotient = 0 - quotient;
    if (negative) remainder = 0 - remainder;
  }
};

// Datasheet 2.3.1.6.
struct Interpolator {
  std::array<uint32_t, 2> accumulator{};
  std::array<uint32_t, 3> base{};
  std::array<uint32_t, 2> control{};

  static constexpr uint32_t kSigned = bit(15), kCrossInput = bit(16), kCrossResult = bit(17), kAddRaw = bit(18);
  static constexpr uint32_t kBlend = bit(21), kClamp = bit(22);

  struct Lane {
    uint32_t raw, masked;
    bool overflows;
  };
  Lane lane(unsigned n) const {
    const uint32_t how = control[n];
    const uint32_t input = accumulator[(how & kCrossInput) != 0 ? 1 - n : n];
    const uint32_t shifted = input >> bits(how, 0, 5);
    const uint32_t low = bits(how, 5, 5), high = bits(how, 10, 5);
    const uint32_t up_to_high = (2u << high) - 1;
    uint32_t masked = shifted & up_to_high & ~((1u << low) - 1);
    if ((how & kSigned) != 0 && (masked >> high & 1) != 0) masked |= ~up_to_high;
    return {input, masked, (shifted & ~up_to_high) != 0};
  }

  struct Results {
    std::array<uint32_t, 3> all;  // lane 0, lane 1, full
    uint32_t overflow;
  };
  Results results(bool second) const {
    const Lane zero = lane(0), one = lane(1);
    const auto added = [this](const Lane& lane, unsigned n) {
      return ((control[n] & kAddRaw) != 0 ? lane.raw : lane.masked) + base[n];
    };
    Results results = {{added(zero, 0), added(one, 1), base[2] + zero.masked + one.masked}, 0};
    if (!second && (control[0] & kBlend) != 0) {
      const uint32_t fraction = one.masked & 0xFF;
      const bool is_signed = (control[1] & kSigned) != 0;
      const int64_t from = is_signed ? static_cast<int32_t>(base[0]) : int64_t{base[0]};
      const int64_t to = is_signed ? static_cast<int32_t>(base[1]) : int64_t{base[1]};
      results.all = {fraction, static_cast<uint32_t>(from + ((to - from) * fraction >> 8)), base[2] + zero.masked};
    }
    if (second && (control[0] & kClamp) != 0) {
      const bool is_signed = (control[0] & kSigned) != 0;
      const auto below = [is_signed](uint32_t a, uint32_t b) {
        return is_signed ? static_cast<int32_t>(a) < static_cast<int32_t>(b) : a < b;
      };
      results.all[0] = below(zero.masked, base[0]) ? base[0] : below(base[1], zero.masked) ? base[1] : zero.masked;
    }
    if (zero.overflows) results.overflow |= bit(23) | bit(25);
    if (one.overflows) results.overflow |= bit(24) | bit(25);
    return results;
  }
  // As the core reads lane n's result.
  uint32_t shown(const Results& results, unsigned n) const {
    return n == 2 ? results.all[2] : results.all[n] | bits(control[n], 19, 2) << 28;
  }
  void pop(const Results& results) {
    for (unsigned n = 0; n < 2; ++n) accumulator[n] = results.all[(control[n] & kCrossResult) != 0 ? 1 - n : n];
  }
};

class Sio final : public Model {
 public:
  Sio(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, sio_table()) {}

  bool is_private(uint32_t offset) const override {
    return offset == CPUID || (offset >= DIV_UDIVIDEND && offset < SPINLOCK0);
  }

 private:
  struct PerCore {
    Fifo received;
    bool overflowed = false, underflowed = false;  // its writes, its reads
    Divider divider;
    std::array<Interpolator, 2> interpolators;
  };
  struct Pins {
    uint32_t levels = 0, enabled = 0;
  };

  void connect() override {
    bank0_ = &part<IoBank>("gpio");
    qspi_ = &part<IoBank>("gpio_qspi");
  }
  void on_reset() override {
    cores_ = {};
    taken_ = 0;
    pins_ = {};
    drive();
    for (unsigned core = 0; core < 2; ++core) update_irq(core);
  }
  void on_state(StateIo& io) override {
    for (PerCore& core : cores_) {
      io(core.received.words, core.received.first, core.received.count, core.overflowed, core.underflowed);
      Divider& divider = core.divider;
      io(divider.dividend, divider.divisor, divider.quotient, divider.remainder, divider.is_signed, divider.dirty,
         divider.ready_at);
      for (Interpolator& one : core.interpolators) io(one.accumulator, one.base, one.control);
    }
    for (Pins& pins : pins_) io(pins.levels, pins.enabled);
    io(taken_);
  }

  unsigned me() const { return chip_.core_index() & 1; }
  void drive() {
    bank0_->drive(IoBank::kSio, pins_[0].levels, pins_[0].enabled);
    qspi_->drive(IoBank::kSio, pins_[1].levels, pins_[1].enabled);
  }

  // ── FIFOs ───────────────────────────────────────────────────────────
  uint32_t fifo_status(unsigned core) const {
    const PerCore& it = cores_[core];
    const bool room = cores_[1 - core].received.count < Fifo::kDepth;
    return (it.received.count > 0 ? 1 : 0) | (room ? 2 : 0) | (it.overflowed ? 4 : 0) | (it.underflowed ? 8 : 0);
  }
  void update_irq(unsigned core) {
    if (core < chip_.core_count()) chip_.set_irq_of(core, irq_line(core), (fifo_status(core) & 0xD) != 0);
  }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = value(reg);
    PerCore& core = cores_[me()];
    if (reg == FIFO_RD) {
      if (core.received.count > 0) {
        core.received.pop();
      } else {
        core.underflowed = true;
      }
      update_irq(me());
    } else if (reg == DIV_QUOTIENT) {
      core.divider.dirty = false;
    } else if (reg >= INTERP0 && reg < SPINLOCK0) {
      const uint32_t in = reg & 0x3F;
      Interpolator& one = core.interpolators[reg >= INTERP1 ? 1 : 0];
      if (in >= POP_LANE0 && in <= POP_FULL) one.pop(one.results(reg >= INTERP1));
    } else if (reg >= SPINLOCK0) {
      taken_ |= bit((reg - SPINLOCK0) / 4);
    }
    return result;
  }

  // GPIO_IN may show what PWM does at the moment.
  std::optional<Time> steady_until(uint32_t reg) const override {
    const bool reading_acts = reg == FIFO_RD || reg == DIV_QUOTIENT || (reg >= INTERP0 && reg < SPINLOCK0) ||
                              (reg >= SPINLOCK0 && (taken_ & bit((reg - SPINLOCK0) / 4)) == 0);
    const bool moves = reg == GPIO_IN && bank0_->pwm_pins() != 0;
    if (reading_acts || moves) return std::nullopt;
    const Time division_ends = cores_[me()].divider.ready_at;
    return reg == DIV_CSR && chip_.now() < division_ends ? division_ends : kNever;
  }
  uint32_t value(uint32_t reg) const override {
    const PerCore& core = cores_[me()];
    if (reg >= SPINLOCK0) {
      const uint32_t mask = bit((reg - SPINLOCK0) / 4);
      return (taken_ & mask) != 0 ? 0 : mask;
    }
    if (reg >= INTERP0) return interpolator_value(core.interpolators[reg >= INTERP1 ? 1 : 0], reg & 0x3F, reg >= INTERP1);
    if (reg >= GPIO_OUT && reg < FIFO_ST) {
      const Pins& pins = pins_[reg >= GPIO_HI_OUT ? 1 : 0];
      return (reg & 0x10) != 0 ? pins.levels : pins.enabled;
    }
    switch (reg) {
      case CPUID: return me();
      case GPIO_IN: return bank0_->inputs();
      case GPIO_HI_IN: return qspi_->inputs();
      case FIFO_ST: return fifo_status(me());
      case FIFO_RD: return core.received.count > 0 ? core.received.words[core.received.first] : 0;
      case SPINLOCK_ST: return taken_;
      case DIV_UDIVIDEND:
      case DIV_SDIVIDEND: return core.divider.dividend;
      case DIV_UDIVISOR:
      case DIV_SDIVISOR: return core.divider.divisor;
      case DIV_QUOTIENT: return core.divider.quotient;
      case DIV_REMAINDER: return core.divider.remainder;
      case DIV_CSR: return (chip_.now() >= core.divider.ready_at ? 1 : 0) | (core.divider.dirty ? 2 : 0);
      default: return 0;
    }
  }

  static uint32_t interpolator_value(const Interpolator& one, uint32_t in, bool second) {
    if (in >= POP_LANE0 && in <= PEEK_FULL) {
      const unsigned n = (in - POP_LANE0) / 4 % 3;
      return one.shown(one.results(second), n);
    }
    switch (in) {
      case ACCUM0:
      case ACCUM1: return one.accumulator[in / 4];
      case BASE0:
      case BASE1:
      case BASE2: return one.base[(in - BASE0) / 4];
      case CTRL_LANE0: return one.control[0] | one.results(second).overflow;
      case CTRL_LANE1: return one.control[1];
      case ACCUM0_ADD: return one.lane(0).masked;
      case ACCUM1_ADD: return one.lane(1).masked;
      default: return 0;
    }
  }

  void on_write(uint32_t reg, uint32_t value) override {
    PerCore& core = cores_[me()];
    if (reg >= SPINLOCK0) {
      taken_ &= ~bit((reg - SPINLOCK0) / 4);
      return;
    }
    if (reg >= INTERP0) {
      return write_interpolator(core.interpolators[reg >= INTERP1 ? 1 : 0], reg & 0x3F, value, reg >= INTERP1);
    }
    if (reg >= GPIO_OUT && reg < FIFO_ST) return write_pins(reg, value);
    Divider& divider = core.divider;
    switch (reg) {
      case FIFO_ST:
        core.overflowed = core.underflowed = false;
        return update_irq(me());
      case FIFO_WR: {
        Fifo& to = cores_[1 - me()].received;
        if (to.count == Fifo::kDepth) {
          core.overflowed = true;
          return update_irq(me());
        }
        to.push(value);
        return update_irq(1 - me());
      }
      case DIV_UDIVIDEND:
      case DIV_SDIVIDEND:
        divider.dividend = value;
        divider.is_signed = reg == DIV_SDIVIDEND;
        return start(divider);
      case DIV_UDIVISOR:
      case DIV_SDIVISOR:
        divider.divisor = value;
        divider.is_signed = reg == DIV_SDIVISOR;
        return start(divider);
      case DIV_QUOTIENT:
        divider.quotient = value;
        divider.dirty = true;
        divider.ready_at = 0;  // it ends a division
        return;
      case DIV_REMAINDER:
        divider.remainder = value;
        divider.dirty = true;
        divider.ready_at = 0;
        return;
      default: return;  // read-only
    }
  }

  void start(Divider& divider) {
    divider.divide();
    // Rounded down: the core's cycles come at times that are rounded up.
    const uint64_t hz = clocks().sys_hz();
    divider.ready_at = hz == 0 ? 0 : chip_.now() + 8 * kNsPerSecond / hz;
  }

  void write_pins(uint32_t reg, uint32_t value) {
    Pins& pins = pins_[reg >= GPIO_HI_OUT ? 1 : 0];
    uint32_t& target = (reg & 0x10) != 0 ? pins.levels : pins.enabled;
    switch (reg & 0xC) {
      case 0x0: target = value; break;
      case 0x4: target |= value; break;
      case 0x8: target &= ~value; break;
      default: target ^= value;
    }
    drive();
  }

  static void write_interpolator(Interpolator& one, uint32_t in, uint32_t value, bool second) {
    switch (in) {
      case ACCUM0:
      case ACCUM1: one.accumulator[in / 4] = value; return;
      case BASE0:
      case BASE1:
      case BASE2: one.base[(in - BASE0) / 4] = value; return;
      case CTRL_LANE0:
      case CTRL_LANE1: one.control[(in - CTRL_LANE0) / 4] = value & 0x7F'FFFF; return;
      case ACCUM0_ADD:
      case ACCUM1_ADD: one.accumulator[(in - ACCUM0_ADD) / 4] += value & 0xFF'FFFF; return;
      case BASE_1AND0: {
        // In blend mode lane 1's SIGNED counts for both.
        const bool blend = !second && (one.control[0] & Interpolator::kBlend) != 0;
        for (unsigned n = 0; n < 2; ++n) {
          const uint32_t half = value >> 16 * n & 0xFFFF;
          const bool is_signed = (one.control[blend ? 1 : n] & Interpolator::kSigned) != 0;
          one.base[n] = is_signed && (half >> 15) != 0 ? half | 0xFFFF'0000 : half;
        }
        return;
      }
      default: return;  // read-only
    }
  }

  IoBank* bank0_ = nullptr;
  IoBank* qspi_ = nullptr;
  std::array<PerCore, 2> cores_{};
  std::array<Pins, 2> pins_{};
  uint32_t taken_ = 0;  // spinlocks
};

}  // namespace

std::unique_ptr<Model> make_sio(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Sio>(chip, spec); }

}  // namespace costar::target::rp2040

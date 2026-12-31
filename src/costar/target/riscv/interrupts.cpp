// The CLINT and PLIC, for one hart.
#include <algorithm>
#include <array>
#include <bit>
#include <format>

#include "costar/target/riscv/interrupts.hpp"
#include "costar/target/params.hpp"
#include "costar/target/riscv/peripherals.hpp"

namespace costar::target::riscv {

namespace {

// SiFive's core-local interruptor: the software interrupt and the machine
// timer, whose counter runs off virtual time whatever the core's clock does.
//
// Parameters: timebase_hz, the rate of mtime (10000000).
class Clint final : public WordPeripheral, public Timer {
 public:
  Clint(Chip& chip, const PeripheralSpec& spec) : WordPeripheral(chip, spec.name) {
    ParamReader params(spec.params, spec.name);
    hz_ = params.number("timebase_hz", 10'000'000);
    params.finish();
    if (hz_ == 0) throw std::invalid_argument(spec.name + ": timebase_hz must not be 0");
  }

  uint64_t time() const override { return ticks_at(chip_.now(), hz_) + ahead_; }
  Time next_tick() const override { return time_of_tick(ticks_at(chip_.now(), hz_) + 1, hz_); }

  void reset() override {
    software_ = false;
    compare_ = UINT64_MAX;
    ahead_ = 0 - ticks_at(chip_.now(), hz_);
    chip_.set_irq(kHartLines + kSoftwareInterrupt, false);
    update();
  }
  void on_time() override { update(); }
  void state(StateIo& io) override { io(software_, compare_, ahead_); }

 private:
  static constexpr uint32_t kMsip = 0x0, kMtimecmp = 0x4000, kMtime = 0xBFF8;

  std::optional<uint32_t> value(uint32_t offset) const override {
    switch (offset) {
      case kMsip: return software_;
      case kMtimecmp: return static_cast<uint32_t>(compare_);
      case kMtimecmp + 4: return static_cast<uint32_t>(compare_ >> 32);
      case kMtime: return static_cast<uint32_t>(time());
      case kMtime + 4: return static_cast<uint32_t>(time() >> 32);
      default: return std::nullopt;
    }
  }

  std::optional<Time> steady_until(uint32_t offset) const override {
    if (offset != kMtime && offset != kMtime + 4) return kNever;
    const uint64_t to_carry = (uint64_t{1} << 32) - static_cast<uint32_t>(time());
    return offset == kMtime ? next_tick() : time_of_tick(ticks_at(chip_.now(), hz_) + to_carry, hz_);
  }

  void write_word(uint32_t offset, uint32_t value) override {
    if (offset == kMsip) {
      software_ = (value & 1) != 0;
      return chip_.set_irq(kHartLines + kSoftwareInterrupt, software_);
    }
    const unsigned shift = offset % 8 * 8;
    const auto replace_half = [&](uint64_t whole) {
      return (whole & ~(uint64_t{0xFFFF'FFFF} << shift)) | uint64_t{value} << shift;
    };
    if (offset < kMtime) {
      compare_ = replace_half(compare_);
    } else {
      ahead_ += replace_half(time()) - time();
    }
    update();
  }

  void update() {
    const uint64_t now = time();
    const bool due = now >= compare_;
    chip_.set_irq(kHartLines + kTimerInterrupt, due);
    const bool wraps_first = compare_ - ahead_ < ticks_at(chip_.now(), hz_);
    chip_.schedule(*this, due || wraps_first ? kNever : time_of_tick(compare_ - ahead_, hz_));
  }

  uint32_t hz_;
  bool software_ = false;
  uint64_t compare_ = UINT64_MAX;
  uint64_t ahead_ = 0;  // of the ticks since virtual time 0
};

// The platform-level interrupt controller, for one hart's machine mode
// (context 0).  A further context, such as the supervisor's on QEMU's virt,
// can be programmed but interrupts nobody.
//
// Parameters: sources, the highest source number (52); priority_bits (3);
// contexts (1). With no priority bits, all sources have fixed priority
// one and the threshold is zero, as on Mi-V.
//
// Andes' NCEPLIC100 has more: firmware sets pending bits by writing ones to them,
// which is all that raises an interrupt of the software one (PLIC_SW), and there
// are registers for how sources trigger (all by level here) and how many there are.
// Its own extensions, preemption and vectors, are off at reset and unsupported.
enum class PlicKind { Sifive, Andes };

class Plic : public WordPeripheral {
 public:
  // `interrupt`: the hart's, which it drives.
  Plic(Chip& chip, const PeripheralSpec& spec, PlicKind kind, unsigned interrupt)
      : WordPeripheral(chip, spec.name), kind_(kind), interrupt_(interrupt) {
    ParamReader params(spec.params, spec.name);
    sources_ = params.number("sources", 52);
    const uint32_t priority_bits = params.number("priority_bits", 3);
    const uint32_t contexts = params.number("contexts", 1);
    params.finish();
    if (sources_ == 0 || sources_ > 1023 || priority_bits > 31 || contexts == 0 || contexts > 16) {
      throw std::invalid_argument(spec.name + ": 1 to 1023 sources, up to 31 priority_bits, 1 to 16 contexts");
    }
    largest_priority_ = (1u << priority_bits) - 1;
    priority_.resize(sources_ + 1);
    contexts_.resize(contexts);
  }

 protected:
  void set_level(unsigned source, bool level) {
    if (source == 0 || source > sources_) return unsupported(std::format("interrupt source {}: it has 1 to {}", source, sources_));
    if (bit(level_, source) == level) return;
    set_bit(level_, source, level);
    if (level && !bit(in_service_, source)) set_bit(pending_, source, true);
    update();
  }

 public:
  void reset() override {
    std::ranges::fill(priority_, largest_priority_ == 0 ? 1u : 0u);
    priority_[0] = 0;  // no interrupt
    std::ranges::fill(contexts_, Context{});
    level_ = pending_ = in_service_ = {};
    update();
  }

  void state(StateIo& io) override {
    io(priority_, level_, pending_, in_service_);
    for (Context& context : contexts_) io(context.enabled, context.threshold);
  }

 private:
  using Bits = std::array<uint32_t, 32>;
  struct Context {
    Bits enabled{};
    uint32_t threshold = 0;
  };
  static constexpr uint32_t kFeatures = 0x0, kTriggers = 0x1080, kNumbers = 0x1100;  // Andes'
  static constexpr uint32_t kPending = 0x1000, kEnable = 0x2000, kEnableStride = 0x80, kContext = 0x20'0000,
                            kContextStride = 0x1000, kClaim = 4;

  static bool bit(const Bits& bits, unsigned source) { return (bits[source / 32] >> (source % 32) & 1) != 0; }
  static void set_bit(Bits& bits, unsigned source, bool on) {
    bits[source / 32] = (bits[source / 32] & ~(1u << source % 32)) | uint32_t{on} << source % 32;
  }

  // Bits and priorities of sources the controller doesn't have read as 0 and
  // ignore writes, so firmware built for a larger one works.
  uint32_t existing(uint32_t word) const {
    uint32_t mask = 0;
    for (unsigned source = std::max(word * 32, 1u); source < word * 32 + 32 && source <= sources_; ++source) {
      mask |= 1u << source % 32;
    }
    return mask;
  }

  uint32_t best(const Context& context, uint32_t above) const {
    uint32_t best = 0, best_priority = above;
    for (unsigned word = 0; word <= sources_ / 32; ++word) {
      for (uint32_t ready = pending_[word] & context.enabled[word]; ready != 0; ready &= ready - 1) {
        const unsigned source = word * 32 + static_cast<unsigned>(std::countr_zero(ready));
        if (priority_[source] <= best_priority) continue;
        best = source;
        best_priority = priority_[source];
      }
    }
    return best;
  }

  std::optional<uint32_t> value(uint32_t offset) const override {
    if (offset < kPending) {
      const uint32_t source = offset / 4;
      return source <= sources_ ? priority_[source] : 0;
    }
    if (offset < kPending + kEnableStride) return pending_[(offset - kPending) / 4];
    if (kind_ == PlicKind::Andes && offset < kTriggers + kEnableStride) return 0;
    if (kind_ == PlicKind::Andes && offset == kNumbers) return static_cast<uint32_t>(contexts_.size()) << 16 | sources_;
    if (offset >= kEnable && offset < kEnable + kEnableStride * contexts_.size()) {
      return contexts_[(offset - kEnable) / kEnableStride].enabled[offset % kEnableStride / 4];
    }
    if (offset < kContext || offset >= kContext + kContextStride * contexts_.size()) return std::nullopt;
    const Context& context = contexts_[(offset - kContext) / kContextStride];
    const uint32_t reg = offset % kContextStride;
    if (reg == 0) return context.threshold;
    return reg == kClaim ? std::optional(best(context, 0)) : std::nullopt;
  }

  uint32_t read_word(uint32_t offset) override {
    const uint32_t result = *value(offset);
    const bool claims = offset >= kContext && offset % kContextStride == kClaim && result != 0;
    if (claims) {
      set_bit(pending_, result, false);
      set_bit(in_service_, result, true);
      update();
    }
    return result;
  }

  void write_word(uint32_t offset, uint32_t value) override {
    if (kind_ == PlicKind::Andes && offset == kFeatures) {
      if (value != 0) unsupported(std::format("preemption or vectors (0x{:x} in its feature enable register)", value));
      return;
    }
    if (offset < kPending) {
      const uint32_t source = offset / 4;
      if (source != 0 && source <= sources_ && largest_priority_ != 0) priority_[source] = value & largest_priority_;
    } else if (offset >= kContext) {
      Context& context = contexts_[(offset - kContext) / kContextStride];
      if (offset % kContextStride == kClaim) {
        complete(context, value);
      } else {
        context.threshold = value & largest_priority_;
      }
    } else if (offset >= kEnable) {
      const uint32_t word = offset % kEnableStride / 4;
      contexts_[(offset - kEnable) / kEnableStride].enabled[word] = value & existing(word);
    } else if (kind_ == PlicKind::Andes && offset < kTriggers) {
      const uint32_t word = (offset - kPending) / 4;
      pending_[word] |= value & existing(word);
    }
    update();
  }

  // A source whose line is still high is pending again at once.
  void complete(const Context& context, uint32_t source) {
    if (source == 0 || source > sources_ || !bit(context.enabled, source)) return;
    if (!bit(in_service_, source)) return;
    set_bit(in_service_, source, false);
    if (bit(level_, source)) set_bit(pending_, source, true);
  }

  void update() {
    const Context& machine = contexts_[0];
    chip_.set_irq(kHartLines + interrupt_, best(machine, machine.threshold) != 0);
  }

  const PlicKind kind_;
  const unsigned interrupt_;
  uint32_t sources_;
  uint32_t largest_priority_;
  std::vector<uint32_t> priority_;
  std::vector<Context> contexts_;
  Bits level_{}, pending_{}, in_service_{};
};

// The one that takes the board's interrupt lines.
class SourcePlic final : public Plic, public InterruptController {
 public:
  SourcePlic(Chip& chip, const PeripheralSpec& spec, PlicKind kind) : Plic(chip, spec, kind, kExternalInterrupt) {}
  void set_source(unsigned source, bool level) override { set_level(source, level); }
};

}  // namespace

std::unique_ptr<Peripheral> make_clint(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<Clint>(chip, spec);
}
std::unique_ptr<Peripheral> make_plic(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<SourcePlic>(chip, spec, PlicKind::Sifive);
}
std::unique_ptr<Peripheral> make_andes_plic(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<SourcePlic>(chip, spec, PlicKind::Andes);
}
std::unique_ptr<Peripheral> make_andes_plic_sw(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<Plic>(chip, spec, PlicKind::Andes, kSoftwareInterrupt);
}

}  // namespace costar::target::riscv

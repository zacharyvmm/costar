#include "costar/target/riscv/clic.hpp"

#include <algorithm>
#include <format>
#include <stdexcept>

#include "costar/target/riscv/params.hpp"

namespace costar::target::riscv {

namespace {

// In memory.
constexpr uint32_t kConfig = 0x0, kInfo = 0x4, kTriggers = 0x40, kTriggersEnd = 0xC0, kInterrupts = 0x1000;
// Through miselect.
constexpr uint32_t kSelectControl = 0x1000, kSelectPending = 0x1400, kSelectTrigger = 0x1480, kSelectConfig = 0x14A0;
constexpr uint32_t kMostInterrupts = 4096;

// clicintattr
constexpr uint8_t kVectored = 1, kEdge = 2, kNegative = 4, kMachineMode = 0xC0;

}  // namespace

Clic::Clic(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name) {
  ParamReader params(spec.params, spec.name);
  const uint32_t interrupts = params.number("interrupts", 64);
  ctl_bits_ = params.number("ctl_bits", 8);
  vectoring_ = params.get<bool>("vectoring", true);
  cfg_from_bit_ = params.number("cfg_from_bit", 0);
  params.finish();
  if (interrupts < 16 || interrupts > kMostInterrupts || ctl_bits_ > 8 || cfg_from_bit_ > 1) {
    throw std::invalid_argument(spec.name + ": 16 to 4096 interrupts, up to 8 ctl_bits, cfg_from_bit 0 or 1");
  }
  interrupts_.resize(interrupts);
}

void Clic::reset() {
  std::ranges::fill(interrupts_, Interrupt{});
  for (Interrupt& interrupt : interrupts_) interrupt.control = static_cast<uint8_t>(0xFF >> ctl_bits_);
  level_bits_ = 0;
  update();
}

void Clic::state(StateIo& io) {
  io(level_bits_);
  for (Interrupt& one : interrupts_) io(one.attributes, one.control, one.enabled, one.edge_pending, one.line);
  if (io.restoring()) update();
}

// ── Choosing ──────────────────────────────────────────────────────────

bool Clic::pending(const Interrupt& interrupt) const {
  if ((interrupt.attributes & kEdge) != 0) return interrupt.edge_pending;
  return interrupt.line != ((interrupt.attributes & kNegative) != 0);
}

void Clic::update() {
  const Interrupt* best = nullptr;
  for (const Interrupt& one : interrupts_) {
    if (!one.enabled || !pending(one)) continue;
    const bool at_least_as_urgent = best == nullptr || one.control >= best->control;  // of equals, the last
    if (at_least_as_urgent) best = &one;
  }
  choice_ = {};
  if (best != nullptr) {
    choice_ = {.interrupt = static_cast<uint32_t>(best - interrupts_.data()),
               .level = static_cast<uint8_t>(best->control | 0xFF >> level_bits_),
               .vectored = (best->attributes & kVectored) != 0};
  }
  chip_.set_irq(kHartLines + kClicChanged, choice_.level != 0);
}

void Clic::set_source(unsigned number, bool level) {
  if (number >= interrupts_.size()) {
    return chip_.unsupported(std::format("{}: interrupt {}: it has 0 to {}", name(), number, interrupts_.size() - 1));
  }
  Interrupt& interrupt = interrupts_[number];
  if (interrupt.line == level) return;
  interrupt.line = level;
  const bool active_edge = level != ((interrupt.attributes & kNegative) != 0);
  const bool edge_triggered = (interrupt.attributes & kEdge) != 0;
  if (edge_triggered && active_edge) interrupt.edge_pending = true;
  update();
}

void Clic::claim(uint32_t interrupt) {
  interrupts_.at(interrupt).edge_pending = false;
  update();
}

// ── Registers ─────────────────────────────────────────────────────────

uint8_t Clic::field(uint32_t number, Field field) const {
  if (number >= interrupts_.size()) return 0;
  const Interrupt& interrupt = interrupts_[number];
  switch (field) {
    case kPending: return pending(interrupt);
    case kEnabled: return interrupt.enabled;
    case kAttributes: return interrupt.attributes | kMachineMode;
    case kControl: return interrupt.control;
  }
  return 0;
}

void Clic::set_field(uint32_t number, Field field, uint8_t value) {
  if (number >= interrupts_.size()) return;
  Interrupt& interrupt = interrupts_[number];
  switch (field) {
    case kPending:
      if ((interrupt.attributes & kEdge) != 0) interrupt.edge_pending = (value & 1) != 0;
      break;
    case kEnabled: interrupt.enabled = (value & 1) != 0; break;
    case kAttributes: interrupt.attributes = value & (kEdge | kNegative | (vectoring_ ? kVectored : 0)); break;
    case kControl: interrupt.control = static_cast<uint8_t>(value | 0xFF >> ctl_bits_); break;
  }
}

uint32_t Clic::config() const { return level_bits_ << cfg_from_bit_; }

// nmbits stay 0: every interrupt is machine mode's.
void Clic::set_config(uint32_t value) { level_bits_ = std::min(value >> cfg_from_bit_ & 0xF, 8u); }

std::optional<uint8_t> Clic::byte(uint32_t offset) const {
  const auto of = [&](uint32_t word) { return static_cast<uint8_t>(word >> 8 * (offset % 4)); };
  if (offset < kConfig + 4) return of(config() | (cfg_from_bit_ == 1 && vectoring_ ? 1 : 0));  // nvbits
  if (offset >= kInfo && offset < kInfo + 4) return of(static_cast<uint32_t>(interrupts_.size()) | ctl_bits_ << 21);
  if (offset >= kTriggers && offset < kTriggersEnd) return 0;  // there are none
  if (offset < kInterrupts || offset >= kInterrupts + 4 * kMostInterrupts) return std::nullopt;
  return field((offset - kInterrupts) / 4, static_cast<Field>(offset % 4));
}

std::optional<uint32_t> Clic::peek(uint32_t offset, unsigned width) const {
  uint32_t value = 0;
  for (unsigned i = 0; i < width; ++i) {
    const std::optional<uint8_t> one = byte(offset + i);
    if (!one) return std::nullopt;
    value |= uint32_t{*one} << 8 * i;
  }
  return value;
}

uint32_t Clic::read(uint32_t offset, unsigned width) {
  const std::optional<uint32_t> value = peek(offset, width);
  if (!value) chip_.unsupported(std::format("{}: a {}-byte read at offset 0x{:x}", name(), width, offset));
  return value.value_or(0);
}

void Clic::write(uint32_t offset, uint32_t value, unsigned width) {
  if (!byte(offset)) {
    return chip_.unsupported(std::format("{}: a {}-byte write of 0x{:x} at offset 0x{:x}", name(), width, value, offset));
  }
  if (offset == kConfig) set_config(value);
  if (offset >= kInterrupts) {
    // The attributes first: they say what writing the pending bit means.
    for (const Field field : {kAttributes, kPending, kEnabled, kControl}) {
      const uint32_t at = field - offset % 4;
      if (at < width) set_field((offset - kInterrupts) / 4, field, static_cast<uint8_t>(value >> 8 * at));
    }
  }
  update();
}

std::optional<uint32_t> Clic::read_indirect(uint32_t select, unsigned mireg) const {
  uint32_t value = 0;
  if (select >= kSelectControl && select < kSelectPending) {
    const uint32_t first = (select - kSelectControl) * 4;
    for (uint32_t i = 0; i < 4; ++i) value |= uint32_t{field(first + i, mireg == 1 ? kControl : kAttributes)} << 8 * i;
    return value;
  }
  if (select >= kSelectPending && select < kSelectTrigger) {
    const uint32_t first = (select - kSelectPending) * 32;
    for (uint32_t i = 0; i < 32; ++i) value |= uint32_t{field(first + i, mireg == 1 ? kPending : kEnabled)} << i;
    return value;
  }
  if (mireg == 1 && select >= kSelectTrigger && select < kSelectConfig) return 0;
  if (mireg == 1 && select == kSelectConfig) return config();
  return std::nullopt;
}

void Clic::write_indirect(uint32_t select, unsigned mireg, uint32_t value) {
  if (select < kSelectPending) {
    const uint32_t first = (select - kSelectControl) * 4;
    for (uint32_t i = 0; i < 4; ++i) {
      set_field(first + i, mireg == 1 ? kControl : kAttributes, static_cast<uint8_t>(value >> 8 * i));
    }
  } else if (select < kSelectTrigger) {
    const uint32_t first = (select - kSelectPending) * 32;
    for (uint32_t i = 0; i < 32; ++i) set_field(first + i, mireg == 1 ? kPending : kEnabled, value >> i & 1);
  } else if (select == kSelectConfig) {
    set_config(value);
  }
  update();
}

std::unique_ptr<Peripheral> make_clic(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Clic>(chip, spec); }

}  // namespace costar::target::riscv

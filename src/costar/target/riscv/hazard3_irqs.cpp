#include "costar/target/riscv/hazard3_irqs.hpp"

#include <algorithm>
#include <stdexcept>

#include "costar/target/riscv/interrupts.hpp"

namespace costar::target::riscv {

namespace {

enum Csr : uint32_t { kMeiea = 0xBE0, kMeipa, kMeifa, kMeipra, kMeinext, kMeicontext };

constexpr uint8_t kPreemptNever = 16;  // above the highest priority
constexpr uint32_t kNoIrq = 1u << 31, kUpdate = 1;
constexpr uint32_t kRestores = 1 << 0, kClearTimerSoftware = 1 << 1, kSoftwareSaved = 1 << 2, kTimerSaved = 1 << 3,
                   kIdle = 1 << 15;
constexpr uint32_t kSoftwareEnable = 1u << kSoftwareInterrupt, kTimerEnable = 1u << kTimerInterrupt;

}  // namespace

Hazard3Irqs::Hazard3Irqs(uint32_t interrupts, uint32_t priority_bits)
    : priority_mask_(static_cast<uint8_t>(0xF0 >> priority_bits & 0xF)), interrupts_(interrupts) {
  if (interrupts == 0 || interrupts > 512 || priority_bits > 4) {
    throw std::invalid_argument("xh3irq: 1 to 512 interrupts, up to 4 priority bits");
  }
}

void Hazard3Irqs::reset() {
  for (Interrupt& one : interrupts_) one = {0, false, false, one.line};
  preempt_ = previous_preempt_ = third_preempt_ = 0;
  idle_ = true;
  current_ = 0;
  restores_ = false;
}

void Hazard3Irqs::state(StateIo& io) {
  for (Interrupt& one : interrupts_) io(one.priority, one.enabled, one.forced, one.line);
  io(preempt_, previous_preempt_, third_preempt_, idle_, current_, restores_);
}

// ── Choosing ──────────────────────────────────────────────────────────

bool Hazard3Irqs::pending() const {
  return std::ranges::any_of(interrupts_, [&](const Interrupt& one) {
    return one.pending() && one.enabled && one.priority >= preempt_;
  });
}

std::optional<uint32_t> Hazard3Irqs::next() const {
  std::optional<uint32_t> best;
  for (uint32_t i = 0; i < size(); ++i) {
    const Interrupt& one = interrupts_[i];
    const bool eligible = one.pending() && one.enabled && one.priority >= previous_preempt_;
    if (eligible && (!best || one.priority > interrupts_[*best].priority)) best = i;  // of equals, the first
  }
  return best;
}

uint8_t Hazard3Irqs::level_above(std::optional<uint32_t> interrupt) const {
  if (!interrupt) return kPreemptNever;
  const unsigned lowest_implemented_bit = priority_mask_ & -priority_mask_;
  const unsigned step = priority_mask_ == 0 ? kPreemptNever : lowest_implemented_bit;
  return static_cast<uint8_t>(interrupts_[*interrupt].priority + step);
}

void Hazard3Irqs::enter(bool external_interrupt) {
  restores_ = external_interrupt;
  if (!external_interrupt) return;
  const uint8_t preempt = level_above(next());
  third_preempt_ = previous_preempt_;
  previous_preempt_ = preempt_ & 0xF;
  preempt_ = preempt;
}

void Hazard3Irqs::leave() {
  if (restores_) {
    preempt_ = previous_preempt_;
    previous_preempt_ = third_preempt_;
    third_preempt_ = 0;
  }
  restores_ = false;
}

// ── CSRs ──────────────────────────────────────────────────────────────

// The upper half of an array's CSR: 16 bits of it, or 4 priorities.
uint32_t Hazard3Irqs::window(uint32_t csr, uint32_t index) const {
  const uint32_t each = csr == kMeipra ? 4 : 1, count = 16 / each;
  uint32_t value = 0;
  for (uint32_t i = 0; i < count && index * count + i < size(); ++i) {
    const Interrupt& one = interrupts_[index * count + i];
    const uint32_t field = csr == kMeiea ? one.enabled : csr == kMeipa ? one.pending() : csr == kMeifa ? one.forced : one.priority;
    value |= field << (16 + each * i);
  }
  return value;
}

void Hazard3Irqs::set_window(uint32_t csr, uint32_t index, uint32_t value) {
  const uint32_t each = csr == kMeipra ? 4 : 1, count = 16 / each;
  for (uint32_t i = 0; i < count && index * count + i < size(); ++i) {
    Interrupt& one = interrupts_[index * count + i];
    const uint32_t field = value >> (16 + each * i);
    if (csr == kMeiea) one.enabled = (field & 1) != 0;
    if (csr == kMeifa) one.forced = (field & 1) != 0;
    if (csr == kMeipra) one.priority = field & priority_mask_;
  }
}

uint32_t Hazard3Irqs::context(uint32_t shown_enables) const {
  return uint32_t{third_preempt_} << 28 | uint32_t{previous_preempt_} << 24 | uint32_t{preempt_} << 16 | (idle_ ? kIdle : 0) |
         current_ << 4 | shown_enables | (restores_ ? kRestores : 0);
}

uint32_t Hazard3Irqs::access(uint32_t csr, uint32_t operand, CsrOp op, bool writes, uint32_t& mie) {
  const auto written = [&](uint32_t old) {
    return op == CsrOp::Write ? operand : op == CsrOp::Set ? old | operand : old & ~operand;
  };
  if (csr == kMeinext) {
    const std::optional<uint32_t> interrupt = next();
    const uint32_t old = interrupt ? *interrupt << 2 : kNoIrq;
    if (writes && (written(old) & kUpdate) != 0) {
      preempt_ = level_above(interrupt);
      idle_ = !interrupt;
      current_ = interrupt.value_or(0);
    }
    if (interrupt) interrupts_[*interrupt].forced = false;
    return old;
  }
  if (csr == kMeicontext) {
    const bool clears = writes && op != CsrOp::Clear && (operand & kClearTimerSoftware) != 0;
    const uint32_t enables = ((mie & kSoftwareEnable) != 0 ? kSoftwareSaved : 0) | ((mie & kTimerEnable) != 0 ? kTimerSaved : 0);
    const uint32_t old = context(clears ? enables : 0);
    if (!writes) return old;
    const uint32_t value = written(old);
    third_preempt_ = value >> 28 & priority_mask_;
    previous_preempt_ = value >> 24 & priority_mask_;
    preempt_ = value >> 16 & (kPreemptNever | priority_mask_);
    idle_ = (value & kIdle) != 0;
    current_ = value >> 4 & 0x1FF;
    restores_ = (value & kRestores) != 0;
    if ((value & kSoftwareSaved) != 0) mie |= kSoftwareEnable;
    if ((value & kTimerSaved) != 0) mie |= kTimerEnable;
    if (clears) mie &= ~(kSoftwareEnable | kTimerEnable);
    return old;
  }
  const uint32_t index = operand & (csr == kMeipra ? 0x7F : 0x1F);
  const uint32_t old = window(csr, index);
  if (writes) set_window(csr, index, written(old));
  return old;
}

}  // namespace costar::target::riscv

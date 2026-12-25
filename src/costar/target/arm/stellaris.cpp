#include "costar/target/arm/stellaris.hpp"

#include <format>
#include <stdexcept>
#include <utility>

namespace costar::target::arm {

namespace {

enum UartRegister : uint32_t {
  kData = 0x000, kErrors = 0x004, kFlags = 0x018, kLowPower = 0x020, kIntegerDivisor = 0x024,
  kFractionDivisor = 0x028, kLineControl = 0x02C, kControl = 0x030, kFifoLevels = 0x034, kInterruptMask = 0x038,
  kInterrupts = 0x03C, kMaskedInterrupts = 0x040, kInterruptClear = 0x044, kIdentity = 0xFE0,
};
constexpr uint32_t kEnabled = 1 << 0, kLoopback = 1 << 7, kSend = 1 << 8, kReceive = 1 << 9;
constexpr uint32_t kFifos = 1 << 4;  // in the line control register
constexpr uint32_t kReceived = 1 << 4, kSent = 1 << 5, kReceiveTimeout = 1 << 6, kOverrun = 1 << 10;
constexpr uint32_t kReceiveEmpty = 1 << 4, kReceiveFull = 1 << 6, kSendEmpty = 1 << 7;
constexpr size_t kFifoSize = 16;
constexpr uint8_t kIdentityBytes[] = {0x11, 0x00, 0x18, 0x01, 0x0D, 0xF0, 0x05, 0xB1};

}  // namespace

StellarisUart::StellarisUart(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name) {
  if (spec.irqs.size() != 1) throw std::invalid_argument("board: " + spec.name + " needs one interrupt line");
  irq_ = spec.irqs[0];
}

void StellarisUart::reset() {
  received_.clear();
  integer_divisor_ = fraction_divisor_ = line_control_ = 0;
  control_ = kSend | kReceive;
  fifo_levels_ = 0x12;
  interrupt_mask_ = interrupts_ = 0;
  overrun_ = false;
  update();
}

void StellarisUart::update() {
  chip_.set_irq(irq_, (interrupts_ & interrupt_mask_) != 0);
}

void StellarisUart::accept(uint8_t character) {
  const size_t room = (line_control_ & kFifos) != 0 ? kFifoSize : 1;
  if (received_.size() >= room) {
    overrun_ = true;
    interrupts_ |= kOverrun;
    return;
  }
  received_.push_back(character);
  constexpr size_t kLevels[] = {2, 4, 8, 12, 14};
  const uint32_t selected = fifo_levels_ >> 3 & 7;
  const size_t level = room == 1 ? 1 : kLevels[selected < 5 ? selected : 4];
  if (received_.size() >= level) interrupts_ |= kReceived;
  interrupts_ |= kReceiveTimeout;  // at once, rather than 32 bit times later
}

void StellarisUart::receive(std::string_view, Frame frame) {
  if ((control_ & kEnabled) == 0 || (control_ & kReceive) == 0) return;
  for (const uint8_t character : frame) accept(character);
  update();
}

uint32_t StellarisUart::read(uint32_t offset, unsigned width) {
  if (offset != kData) return peek(offset, width).value_or(0);
  if (received_.empty()) return 0;
  const uint8_t character = received_.front();
  received_.pop_front();
  if (received_.empty()) interrupts_ &= ~(kReceived | kReceiveTimeout);
  update();
  return character;
}

std::optional<uint32_t> StellarisUart::peek(uint32_t offset, unsigned) const {
  const size_t room = (line_control_ & kFifos) != 0 ? kFifoSize : 1;
  if (offset >= kIdentity && offset < kIdentity + 4 * std::size(kIdentityBytes)) {
    return kIdentityBytes[(offset - kIdentity) / 4];
  }
  switch (offset) {
    case kData: return received_.empty() ? 0 : received_.front();
    case kErrors: return uint32_t{overrun_} << 3;
    case kFlags: return kSendEmpty | (received_.empty() ? kReceiveEmpty : 0) | (received_.size() >= room ? kReceiveFull : 0);
    case kIntegerDivisor: return integer_divisor_;
    case kFractionDivisor: return fraction_divisor_;
    case kLineControl: return line_control_;
    case kControl: return control_;
    case kFifoLevels: return fifo_levels_;
    case kInterruptMask: return interrupt_mask_;
    case kInterrupts: return interrupts_;
    case kMaskedInterrupts: return interrupts_ & interrupt_mask_;
    default: return 0;
  }
}

void StellarisUart::write(uint32_t offset, uint32_t value, unsigned) {
  switch (offset) {
    case kData:
      if ((control_ & kEnabled) == 0 || (control_ & kSend) == 0) return;
      if ((control_ & kLoopback) != 0) accept(static_cast<uint8_t>(value));
      else chip_.send(name(), {static_cast<uint8_t>(value)});
      interrupts_ |= kSent;
      break;
    case kErrors: overrun_ = false; break;
    case kIntegerDivisor: integer_divisor_ = value & 0xFFFF; break;
    case kFractionDivisor: fraction_divisor_ = value & 0x3F; break;
    case kLineControl: line_control_ = value & 0xFF; break;
    case kControl: control_ = value & 0xFFFF; break;
    case kFifoLevels: fifo_levels_ = value & 0x3F; break;
    case kInterruptMask: interrupt_mask_ = value & 0x7FF; break;
    case kInterruptClear: interrupts_ &= ~value; break;
    case kLowPower: chip_.unsupported(name() + ": IrDA isn't modelled"); break;
    default: break;
  }
  update();
}

void StellarisUart::state(StateIo& io) {
  io(received_, integer_divisor_, fraction_divisor_, line_control_, control_, fifo_levels_, interrupt_mask_,
     interrupts_, overrun_);
}

void StellarisSystemControl::reset() {
  clock_ = 0x078E'3AD1;
  clock2_ = 0x0780'2810;
  for (uint32_t& gate : gates_) gate = 0;
  gates_[0] = gates_[3] = gates_[6] = 0x40;  // the watchdog's
}

std::optional<uint32_t> StellarisSystemControl::peek(uint32_t offset, unsigned) const {
  if (offset >= 0x100 && offset < 0x130 && (offset & 0xF) < 12) return gates_[(offset - 0x100) / 16 * 3 + (offset & 0xF) / 4];
  switch (offset) {
    case 0x000: return 0x1001'0002;  // DID0
    case 0x004: return 0x1073'402E;  // DID1
    case 0x008: return 0x00FF'007F;  // DC0: 64 KB of RAM, 256 KB of flash
    case 0x050: return 0x40;         // RIS: the PLL is locked
    case 0x060: return clock_;
    case 0x070: return clock2_;
    default: return 0;
  }
}

void StellarisSystemControl::write(uint32_t offset, uint32_t value, unsigned) {
  if (offset >= 0x100 && offset < 0x130 && (offset & 0xF) < 12) {
    gates_[(offset - 0x100) / 16 * 3 + (offset & 0xF) / 4] = value;
  } else if (offset == 0x060) {
    clock_ = value;
  } else if (offset == 0x070) {
    clock2_ = value;
  } else if (offset != 0x058) {
    chip_.unsupported(std::format("{}: writing the register at offset 0x{:03x} isn't modelled", name(), offset));
  }
}

void add_stellaris_types(PeripheralTypes& types) {
  types["stellaris-uart"] = [](Chip& chip, const PeripheralSpec& spec) {
    return std::make_unique<StellarisUart>(chip, spec);
  };
  types["stellaris-sysctl"] = [](Chip& chip, const PeripheralSpec& spec) {
    return std::make_unique<StellarisSystemControl>(chip, spec);
  };
}

BoardSpec lm3s6965evb() {
  return {
      .name = "lm3s6965evb",
      .core = {.type = "cortex-m3", .hz = 12'000'000, .irq_lines = 64, .params = {{"priority_bits", int64_t{3}}}},
      .memories = {{.name = "flash", .base = 0, .size = 256 << 10, .writable = false, .persistent = true},
                   {.name = "sram", .base = 0x2000'0000, .size = 64 << 10}},
      .peripherals = {{.type = "stellaris-sysctl", .name = "sysctl", .base = 0x400F'E000, .size = 0x1000},
                      {.type = "stellaris-uart", .name = "uart0", .base = 0x4000'C000, .size = 0x1000, .irqs = {5}},
                      {.type = "stellaris-uart", .name = "uart1", .base = 0x4000'D000, .size = 0x1000, .irqs = {6}},
                      {.type = "stellaris-uart", .name = "uart2", .base = 0x4000'E000, .size = 0x1000, .irqs = {33}}},
  };
}

}  // namespace costar::target::arm

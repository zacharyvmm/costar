// The mailbox flags between the two cores of an STM32WB (RM0434, inter-processor
// communication controller): 6 channels each way.  A sender sets a channel's flag
// (occupied) and the receiver clears it (free).  A core has an interrupt for channels it
// receives on that are occupied, and one for channels it sends on that are free.
//
// The second core isn't modelled.  Nothing answers for it: a channel that the first core
// occupies stays so, as while the second core is held in reset.  Its half of the registers
// works, since the first core reaches it too (ST's start-up code clears both halves), but
// its interrupts go nowhere.
//
// Board: `irqs` = the first core's: receive channel occupied, send channel free.
#include <memory>

#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

class Ipcc final : public Model {
 public:
  Ipcc(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{C1CR, "C1CR"}, {C1MR, "C1MR", ~0u}, {C1SCR, "C1SCR"}, {C1TOC2SR, "C1TOC2SR"},
               {C2CR, "C2CR"}, {C2MR, "C2MR", ~0u}, {C2SCR, "C2SCR"}, {C2TOC1SR, "C2TOC1SR"}}) {}

 private:
  enum : uint32_t { C1CR = 0x00, C1MR = 0x04, C1SCR = 0x08, C1TOC2SR = 0x0C, C2CR = 0x10, C2MR = 0x14, C2SCR = 0x18, C2TOC1SR = 0x1C };
  enum : size_t { kOccupiedIrq, kFreeIrq };
  static constexpr unsigned kSending = 16;  // the upper half of CR, MR and SCR is about the channels a core sends on
  static constexpr uint32_t kChannels = 0x3F;
  static constexpr uint32_t kEnables = bit(0) | bit(kSending);
  static constexpr uint32_t kMasks = kChannels | kChannels << kSending;

  // Nothing changes but by a write.
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case C1CR:
      case C2CR: reg_(reg) = value & kEnables; break;
      case C1MR:
      case C2MR: reg_(reg) = value | ~kMasks; break;
      case C1SCR: set_and_clear(value, C1TOC2SR, C2TOC1SR); break;
      case C2SCR: set_and_clear(value, C2TOC1SR, C1TOC2SR); break;
      default: return;  // the flags are read-only
    }
    update();
  }

  void set_and_clear(uint32_t value, uint32_t sent, uint32_t received) {
    reg_(sent) |= value >> kSending & kChannels;
    reg_(received) &= ~(value & kChannels);
  }

  void update() {
    const uint32_t enabled = reg_(C1CR), unmasked = ~reg_(C1MR);
    set_irq(kOccupiedIrq, (enabled & bit(0)) != 0 && (reg_(C2TOC1SR) & unmasked & kChannels) != 0);
    set_irq(kFreeIrq, (enabled & bit(kSending)) != 0 && (~reg_(C1TOC2SR) & unmasked >> kSending & kChannels) != 0);
  }
};

}  // namespace

std::unique_ptr<Peripheral> make_ipcc(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Ipcc>(chip, spec); }

}  // namespace costar::target::stm32

// Hardware semaphores (RM0433 ch. 11): 32 locks that a core and process take by
// writing their numbers (two steps: write, read back) or by a read (one step, as
// process 0).  Freeing one raises an interrupt for whoever waits.
//
// Board: `irqs` = the core's interrupt.  Parameter `core_id`: the number with
// which the core's reads lock (3: a Cortex-M7).
#include <format>

#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

class Hsem final : public Model {
 public:
  Hsem(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table()), core_id_(static_cast<uint32_t>(int_param(spec, "core_id", 3))) {}

 private:
  static constexpr unsigned kSemaphores = 32;
  enum : uint32_t { R = 0x00, RLR = 0x80, IER = 0x100, ICR = 0x104, ISR = 0x108, MISR = 0x10C, CR = 0x140, KEYR = 0x144 };
  static constexpr uint32_t kLock = bit(31), kOwner = 0xFFF, kCore = 0xF00;

  static Registers table() {
    Registers all = {{IER, "C1IER"}, {ICR, "C1ICR"}, {ISR, "C1ISR"}, {MISR, "C1MISR"}, {CR, "CR"}, {KEYR, "KEYR"}};
    for (uint32_t n = 0; n < kSemaphores; ++n) {
      all.push_back({R + 4 * n, std::format("R{}", n)});
      all.push_back({RLR + 4 * n, std::format("RLR{}", n)});
    }
    return all;
  }

  uint32_t value(uint32_t reg) const override {
    if (reg >= RLR && reg < IER) return reg_(reg - RLR);
    if (reg == MISR) return reg_(ISR) & reg_(IER);
    if (reg == ICR || reg == CR) return 0;
    return reg_(reg);
  }

  std::optional<Time> steady_until(uint32_t reg) const override {
    const bool takes = reg >= RLR && reg < IER && reg_(reg - RLR) == 0;
    return takes ? std::nullopt : std::optional(kNever);
  }

  uint32_t on_read(uint32_t reg) override {
    if (reg >= RLR && reg < IER && reg_(reg - RLR) == 0) reg_(reg - RLR) = kLock | core_id_ << 8;
    return value(reg);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg < RLR) return take_or_free(reg / 4, value);
    switch (reg) {
      case IER: reg_(IER) = value; break;
      case ICR: reg_(ISR) &= ~value; break;
      case KEYR: reg_(KEYR) = value & 0xFFFF'0000; return;
      case CR:  // free all that a core has
        if (((value ^ reg_(KEYR)) & 0xFFFF'0000) != 0) return warn_once(CR | 1, "CR is written without the key in KEYR: ignored");
        for (unsigned n = 0; n < kSemaphores; ++n) {
          if ((reg_(4 * n) & kLock) != 0 && ((reg_(4 * n) ^ value) & kCore) == 0) free(n);
        }
        break;
      default: return;
    }
    update();
  }

  void take_or_free(unsigned n, uint32_t value) {
    uint32_t& semaphore = reg_(4 * n);
    const uint32_t owner = value & kOwner;
    if ((value & kLock) != 0) {
      if (semaphore == 0) semaphore = kLock | owner;
    } else if (semaphore == (kLock | owner)) {
      free(n);
      update();
    }
  }

  void free(unsigned n) {
    reg_(4 * n) = 0;
    reg_(ISR) |= bit(n);
  }

  void update() { set_irq(0, (reg_(ISR) & reg_(IER)) != 0); }

  const uint32_t core_id_;
};

}  // namespace

std::unique_ptr<Peripheral> make_hsem(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Hsem>(chip, spec); }

}  // namespace costar::target::stm32

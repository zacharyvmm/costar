// External interrupts of the families after the F4 (RM0351 ch. 14, RM0444 ch. 12,
// RM0434, RM0433): edges on pins and on the chip's own wake-up lines, latched until
// firmware clears them, in up to three banks of 32 lines.
//
// Lines without an edge detector ("direct") only wake the chip: the parts behind
// them have interrupts of their own.  Their mask bits can be written and are kept.
//
// Board: `irqs` in the order of `lines`.  Parameters:
//   layout     where the registers are: "f1" (F0, F1, F3, L0, L4, G4), "wb" (WB, WL),
//              "g0" (G0, L5: a pending register for each edge, and the ports of
//              the pins, which are SYSCFG's or AFIO's elsewhere), "h7"
//   lines      the EXTI lines on each of `irqs`: "0-1 2-3 4-15 16+35-38"
//   edges1, edges2, edges3   the lines of each bank that have an edge detector, as
//              "0-17 19 33" or a mask (the first 23 of bank 1, and none)
//   reset_IMR1, reset_IMR2, reset_IMR3
#include <algorithm>
#include <array>
#include <format>
#include <stdexcept>

#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/gpio.hpp"
#include "costar/target/stm32/syscfg.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

constexpr uint32_t kAbsent = ~0u;

struct Bank {
  uint32_t rising_edges, falling_edges, software;
  uint32_t pending;                    // after a rising edge, or any
  uint32_t pending_falling = kAbsent;  // where that has a register of its own
  uint32_t interrupts, events;
};

constexpr uint32_t kG0Ports = 0x60;
constexpr uint32_t kH7Domain3 = 0x0C;

std::vector<Bank> banks_of(const std::string& layout, const std::string& owner) {
  if (layout == "f1") {
    return {{.rising_edges = 0x08, .falling_edges = 0x0C, .software = 0x10, .pending = 0x14, .interrupts = 0x00, .events = 0x04},
            {.rising_edges = 0x28, .falling_edges = 0x2C, .software = 0x30, .pending = 0x34, .interrupts = 0x20, .events = 0x24}};
  }
  if (layout == "wb") {
    return {{.rising_edges = 0x00, .falling_edges = 0x04, .software = 0x08, .pending = 0x0C, .interrupts = 0x80, .events = 0x84},
            {.rising_edges = 0x20, .falling_edges = 0x24, .software = 0x28, .pending = 0x2C, .interrupts = 0x90, .events = 0x94}};
  }
  if (layout == "g0") {
    return {{.rising_edges = 0x00, .falling_edges = 0x04, .software = 0x08, .pending = 0x0C, .pending_falling = 0x10,
             .interrupts = 0x80, .events = 0x84},
            {.rising_edges = 0x28, .falling_edges = 0x2C, .software = 0x30, .pending = 0x34, .pending_falling = 0x38,
             .interrupts = 0x90, .events = 0x94}};
  }
  if (layout == "h7") {
    return {{.rising_edges = 0x00, .falling_edges = 0x04, .software = 0x08, .pending = 0x88, .interrupts = 0x80, .events = 0x84},
            {.rising_edges = 0x20, .falling_edges = 0x24, .software = 0x28, .pending = 0x98, .interrupts = 0x90, .events = 0x94},
            {.rising_edges = 0x40, .falling_edges = 0x44, .software = 0x48, .pending = 0xA8, .interrupts = 0xA0, .events = 0xA4}};
  }
  throw std::invalid_argument(owner + ": layout must be f1, wb, g0 or h7");
}

using Lines = std::array<uint32_t, 3>;  // a mask for each bank

// "16+35-38"
Lines parse_lines(const std::string& owner, const std::string& text) {
  Lines lines{};
  size_t at = 0;
  while (at < text.size()) {
    size_t used = 0;
    const auto number = [&] {
      const unsigned long value = std::stoul(text.substr(at), &used);
      at += used;
      return static_cast<unsigned>(value);
    };
    const unsigned first = number();
    unsigned last = first;
    if (at < text.size() && text[at] == '-') {
      ++at;
      last = number();
    }
    if (last < first || last >= 96) throw std::invalid_argument(owner + ": no such EXTI lines: " + text);
    for (unsigned line = first; line <= last; ++line) lines[line / 32] |= bit(line % 32);
    if (at < text.size() && text[at++] != '+') throw std::invalid_argument(owner + ": lines are written \"0 1 5-9 16+35-38\"");
  }
  return lines;
}

// The lines that have an edge detector.
Lines edges_of(const PeripheralSpec& spec) {
  Lines edges{};
  for (size_t n = 0; n < edges.size(); ++n) {
    const std::string key = std::format("edges{}", n + 1);
    const auto given = spec.params.find(key);
    if (given == spec.params.end() || std::holds_alternative<int64_t>(given->second)) {
      edges[n] = static_cast<uint32_t>(int_param(spec, key, n == 0 ? 0x7F'FFFF : 0));
      continue;
    }
    for (const std::string& word : words(text_param(spec, key, ""))) {
      const Lines lines = parse_lines(spec.name, word);
      for (size_t bank = 0; bank < lines.size(); ++bank) {
        if (bank != n && lines[bank] != 0) throw std::invalid_argument(std::format("{}: {} names lines of bank {}", spec.name, key, bank + 1));
      }
      edges[n] |= lines[n];
    }
  }
  return edges;
}

// A bank is there if something in it is: edges, or mask bits that are set after a reset.
std::vector<Bank> banks_of(const PeripheralSpec& spec) {
  std::vector<Bank> banks = banks_of(text_param(spec, "layout", "f1"), spec.name);
  const Lines edges = edges_of(spec);
  while (banks.size() > 1) {
    const std::string mask = std::format("reset_IMR{}", banks.size());
    if (edges[banks.size() - 1] != 0 || int_param(spec, mask, 0) != 0) break;
    banks.pop_back();
  }
  return banks;
}

Registers table(const PeripheralSpec& spec) {
  const std::vector<Bank> banks = banks_of(spec);
  const std::string layout = text_param(spec, "layout", "f1");
  const Lines edges = edges_of(spec);
  Registers all;
  for (size_t n = 0; n < banks.size(); ++n) {
    const Bank& bank = banks[n];
    const std::string number = std::to_string(n + 1);
    all.push_back({bank.interrupts, "IMR" + number, static_cast<uint32_t>(int_param(spec, "reset_IMR" + number, 0))});
    all.push_back({bank.events, "EMR" + number});
    if (edges[n] == 0) continue;
    const bool split = bank.pending_falling != kAbsent;
    all.push_back({bank.rising_edges, "RTSR" + number});
    all.push_back({bank.falling_edges, "FTSR" + number});
    all.push_back({bank.software, "SWIER" + number});
    all.push_back({bank.pending, (split ? "RPR" : "PR") + number, 0, ~0u});
    if (split) all.push_back({bank.pending_falling, "FPR" + number, 0, ~0u});
  }
  if (layout == "h7") {
    // Which lines wake the D3 domain by itself.  It never sleeps without the core here, so
    // these are only kept.
    for (uint32_t n = 0; n < 3; ++n) {
      all.push_back({kH7Domain3 + 0x20 * n, std::format("D3PMR{}", n + 1)});
      all.push_back({kH7Domain3 + 0x20 * n + 4, std::format("D3PCR{}L", n + 1)});
      all.push_back({kH7Domain3 + 0x20 * n + 8, std::format("D3PCR{}H", n + 1)});
    }
  }
  if (layout == "g0") {
    for (uint32_t i = 0; i < 4; ++i) all.push_back({kG0Ports + 4 * i, std::format("EXTICR{}", i + 1)});
  }
  return all;
}

class ExtiV2 final : public Exti, public ExtiPorts {
 public:
  ExtiV2(Chip& chip, const PeripheralSpec& spec)
      : Exti(chip, spec, table(spec)),
        banks_(banks_of(spec)),
        edges_(edges_of(spec)),
        has_ports_(text_param(spec, "layout", "f1") == "g0"),
        software_clears_itself_(has_ports_ || text_param(spec, "layout", "f1") == "h7") {
    for (const std::string& text : words(text_param(spec, "lines", ""))) irq_lines_.push_back(parse_lines(name(), text));
    if (irq_lines_.size() != spec.irqs.size()) throw std::invalid_argument(name() + ": lines must name the EXTI lines of each of irqs");
  }

  void pin_changed(char port, unsigned pin, bool level) override {
    if (port_of(pin) == port) set_line(pin, level);
  }

  void ports_changed() override {
    for (unsigned line = 0; line < 16; ++line) {
      const auto* gpio = part<Gpio>(std::string("gpio") + port_of(line));
      const bool level = gpio != nullptr && gpio->level(line);
      levels_[0] = (levels_[0] & ~bit(line)) | (level ? bit(line) : 0);
    }
  }

  void set_line(unsigned line, bool level) override {
    const size_t n = line / 32;
    const uint32_t mask = bit(line % 32);
    if (n >= banks_.size() || ((levels_[n] & mask) != 0) == level) return;
    levels_[n] ^= mask;
    const Bank& bank = banks_[n];
    if ((reg_(level ? bank.rising_edges : bank.falling_edges) & mask & edges_[n]) == 0) return;
    const bool falling_apart = !level && bank.pending_falling != kAbsent;
    reg_(falling_apart ? bank.pending_falling : bank.pending) |= mask;
    if ((reg_(bank.events) & mask) != 0) chip_.send_event();
    update_interrupts();
    fire(Trigger::ExtiLine, kPulse, line);
  }

  bool line_active(unsigned line) const override {
    return line / 32 < banks_.size() && (active(line / 32) & bit(line % 32)) != 0;
  }

  char exti_port(unsigned line) const override {
    return static_cast<char>('a' + bits(reg_(kG0Ports + line / 4 * 4), line % 4 * 8, 8));
  }

 private:
  void connect() override {
    if (has_ports_) return void(ports_ = this);
    for (const char* owner : {"syscfg", "afio"}) {
      if (ports_ == nullptr) ports_ = part<ExtiPorts>(owner);
    }
  }

  void on_reset() override { ports_changed(); }
  void on_state(StateIo& io) override { io(levels_); }

  char port_of(unsigned line) const { return ports_ == nullptr ? 'a' : ports_->exti_port(line); }

  void on_write(uint32_t reg, uint32_t value) override {
    if (has_ports_ && reg >= kG0Ports && reg < kG0Ports + 16) {
      reg_(reg) = value;
      return ports_changed();
    }
    if (register_name(reg).starts_with("D3")) reg_(reg) = value;
    for (size_t n = 0; n < banks_.size(); ++n) {
      const Bank& bank = banks_[n];
      const uint32_t edges = edges_[n];
      if (reg == bank.pending || reg == bank.pending_falling) {
        reg_(reg) &= ~value;
        if (edges != 0) reg_(bank.software) &= ~value;
      } else if (reg == bank.software) {
        const uint32_t raised = value & edges & ~reg_(reg);
        if (!software_clears_itself_) reg_(reg) = value & edges;
        reg_(bank.pending) |= software_clears_itself_ ? raised : raised & reg_(bank.interrupts);
        if ((raised & reg_(bank.events)) != 0) chip_.send_event();
        for (unsigned line = 0; line < 32; ++line) {
          if ((raised & bit(line)) != 0) fire(Trigger::ExtiLine, kPulse, static_cast<unsigned>(32 * n + line));
        }
      } else if (reg == bank.rising_edges || reg == bank.falling_edges) {
        reg_(reg) = value & edges;
      } else if (reg == bank.events) {
        reg_(reg) = value;
      } else if (reg == bank.interrupts) {
        reg_(reg) = value;
      }
    }
    update_interrupts();
  }

  // The lines of a bank that are pending and not masked.
  uint32_t active(size_t n) const {
    if (edges_[n] == 0) return 0;
    const Bank& bank = banks_[n];
    const uint32_t falling = bank.pending_falling != kAbsent ? reg_(bank.pending_falling) : 0;
    return (reg_(bank.pending) | falling) & reg_(bank.interrupts);
  }

  void update_interrupts() {
    Lines active{};
    for (size_t n = 0; n < banks_.size(); ++n) active[n] = this->active(n);
    for (size_t i = 0; i < irq_lines_.size(); ++i) {
      bool raised = false;
      for (size_t n = 0; n < active.size(); ++n) raised |= (active[n] & irq_lines_[i][n]) != 0;
      set_irq(i, raised);
    }
  }

  const std::vector<Bank> banks_;
  const Lines edges_;
  const bool has_ports_;
  const bool software_clears_itself_;  // SWIER reads as 0
  std::vector<Lines> irq_lines_;  // of each of the board's `irqs`
  ExtiPorts* ports_ = nullptr;
  Lines levels_{};
};

}  // namespace

std::unique_ptr<Peripheral> make_exti_v2(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<ExtiV2>(chip, spec); }

}  // namespace costar::target::stm32

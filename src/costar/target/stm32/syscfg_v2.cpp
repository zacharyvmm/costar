// The system configuration controller of the families after the F4 (RM0091 ch. 9,
// RM0316 ch. 12, RM0367 ch. 10, RM0351 ch. 9, RM0440 ch. 10, RM0444 ch. 8, RM0434):
// the ports of the EXTI lines, what is at address 0, DMA requests that move, and
// which part raised a shared interrupt.
//
// Drive strengths, analog switches and the like are kept and have no effect.
//
// Unsupported: another memory at address 0 than the flash and SRAM, the G4's second
// flash bank in place of the first, erasing SRAM2 by SCSR.
//
// Board parameters:
//   family            f0, f3, l0, l4, g4, wb or g0
//   sram_kb           how much SRAM there is at 0x20000000, for showing it at address 0
//   itline0 to 31     what the bits of ITLINEn say, from 0 on: "dma1:1 dma1:2" are the
//                     second and third of dma1's interrupts, "exti:4" is EXTI line 4,
//                     "rtc:1/rtc:2" is either, "-" is nothing.  A part with one line for
//                     several bits (TIM1) shows all of them
#include <algorithm>
#include <array>
#include <format>
#include <stdexcept>

#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/flash.hpp"
#include "costar/target/stm32/syscfg.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

constexpr uint32_t kSram = 0x2000'0000;
constexpr uint32_t kInterruptLines = 0x80;  // ITLINE0
constexpr unsigned kLines = 32;

struct Layout {
  uint32_t memory_mode;  // the register whose lowest bits say what is at address 0
  uint32_t ports;        // EXTICR1, or 0: EXTI has them itself
  uint32_t sram2_control = 0;
  Registers registers;
};

Layout layout_of(const PeripheralSpec& spec) {
  const std::string family = text_param(spec, "family", "");
  const Registers ports = {{0x08, "EXTICR1"}, {0x0C, "EXTICR2"}, {0x10, "EXTICR3"}, {0x14, "EXTICR4"}};
  const auto with = [](Registers all, const Registers& more) {
    all.insert(all.end(), more.begin(), more.end());
    return all;
  };
  if (family == "f0") return {.memory_mode = 0, .ports = 8, .registers = with(ports, {{0x00, "CFGR1"}, {0x18, "CFGR2"}})};
  if (family == "f3") {
    return {.memory_mode = 0, .ports = 8,
            .registers = with(ports, {{0x00, "CFGR1", 0x7C00'0000}, {0x04, "RCR"}, {0x18, "CFGR2"}, {0x48, "CFGR4"}, {0x50, "CFGR3"}})};
  }
  if (family == "l0") {
    return {.memory_mode = 0, .ports = 8,
            .registers = with(ports, {{0x00, "CFGR1"}, {0x04, "CFGR2"}, {0x18, "COMP1_CSR"}, {0x1C, "COMP2_CSR"}, {0x20, "CFGR3"}})};
  }
  if (family == "g0") {
    return {.memory_mode = 0, .ports = 0, .registers = {{0x00, "CFGR1"}, {0x18, "CFGR2"}}};
  }
  const Registers common = with(ports, {{0x00, "MEMRMP"}, {0x04, "CFGR1", 0x7C00'0001}, {0x18, "SCSR"}, {0x1C, "CFGR2"},
                                        {0x20, "SWPR"}, {0x24, "SKR"}});
  if (family == "l4" || family == "g4") return {.memory_mode = 0, .ports = 8, .sram2_control = 0x18, .registers = common};
  if (family == "wb") {
    return {.memory_mode = 0, .ports = 8, .sram2_control = 0x18,
            .registers = with(common, {{0x28, "SWPR2"}, {0x100, "IMR1"}, {0x104, "IMR2"}, {0x108, "C2IMR1"}, {0x10C, "C2IMR2"},
                                       {0x110, "SIPCR"}})};
  }
  throw std::invalid_argument(spec.name + ": family must be f0, f3, l0, l4, g4, wb or g0");
}

Registers table(const PeripheralSpec& spec) {
  Registers all = layout_of(spec).registers;
  bool shared = false;
  for (unsigned n = 0; n < kLines; ++n) shared |= !text_param(spec, std::format("itline{}", n), "").empty();
  for (unsigned n = 0; shared && n < kLines; ++n) all.push_back({kInterruptLines + 4 * n, std::format("ITLINE{}", n)});
  return all;
}

class SyscfgV2 final : public Model, public ExtiPorts, public DmaRemap {
 public:
  SyscfgV2(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table(spec)),
        layout_(layout_of(spec)),
        family_(text_param(spec, "family", "")),
        sram_size_(static_cast<uint32_t>(int_param(spec, "sram_kb", 0)) * 1024) {
    for (unsigned n = 0; n < kLines; ++n) {
      for (const std::string& text : words(text_param(spec, std::format("itline{}", n), ""))) sources_[n].push_back(parse_sources(text));
    }
  }

  char exti_port(unsigned line) const override {
    if (layout_.ports == 0) return 'a';
    return static_cast<char>('a' + bits(reg_(layout_.ports + line / 4 * 4), line % 4 * 4, 4));
  }

  uint32_t dma_remaps() const override { return reg_(kConfiguration1); }

 private:
  static constexpr uint32_t kConfiguration1 = 0x00;  // on the F0 and F3, whose DMA requests move
  struct Source {
    std::string part;
    unsigned n = 0;
  };

  static std::vector<Source> parse_sources(std::string text) {
    if (text == "-") return {};
    std::ranges::replace(text, '/', ' ');
    std::vector<Source> either;
    for (const std::string& one : words(text)) {
      const size_t colon = one.find(':');
      either.push_back({one.substr(0, colon), colon == std::string::npos ? 0 : static_cast<unsigned>(std::stoul(one.substr(colon + 1)))});
    }
    return either;
  }

  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  uint32_t value(uint32_t reg) const override {
    if (reg >= kInterruptLines && family_ != "wb") return pending((reg - kInterruptLines) / 4);
    if (family_ == "l0" && reg == 0x20) return reg_(reg) | bit(30);  // the reference voltage is ready
    if (family_ == "g4" || family_ == "l4" || family_ == "wb") return reg == 0x24 ? 0 : reg_(reg);
    return reg_(reg);
  }

  uint32_t pending(unsigned line) const {
    uint32_t raised = 0;
    for (unsigned i = 0; i < sources_[line].size(); ++i) {
      for (const Source& source : sources_[line][i]) raised |= is_raised(source) ? bit(i) : 0;
    }
    return raised;
  }

  bool is_raised(const Source& source) const {
    Peripheral* part = chip_.find(source.part);
    if (const auto* exti = dynamic_cast<const Exti*>(part)) return exti->line_active(source.n);
    const auto* model = dynamic_cast<const Model*>(part);
    return model != nullptr && model->irq_level(source.n);
  }

  void on_reset() override { show_at_0(0); }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg >= kInterruptLines && family_ != "wb") return;
    const uint32_t before = reg_(reg);
    if (reg == layout_.sram2_control && reg != 0 && (value & 1) != 0) return unsupported("erasing SRAM2 (SCSR.SRAM2ER)");
    if (layout_.sram2_control != 0 && reg == layout_.memory_mode && (value & bit(8)) != 0) return unsupported("swapping the flash banks (MEMRMP.FB_MODE)");
    reg_(reg) = value;
    if (reg == layout_.memory_mode) {
      const uint32_t field = family_ == "l4" || family_ == "g4" || family_ == "wb" ? 7 : 3;
      if (((before ^ value) & field) != 0) show_at_0(value & field);
      if (family_ == "f0" || family_ == "f3") tell_dma();
    }
    if (layout_.ports != 0 && reg >= layout_.ports && reg < layout_.ports + 16) {
      reg_(reg) = value & 0xFFFF;
      if (Exti* exti = part<Exti>("exti")) exti->ports_changed();
    }
  }

  void tell_dma() {
    for (const char* name : {"dma1", "dma2"}) {
      if (auto* dma = part<RemappedDma>(name)) dma->requests_moved();
    }
  }

  void show_at_0(uint32_t mode) {
    if (mode == 0) {
      if (const Flash* flash = part<Flash>("flash")) chip_.map_alias(0, flash->base(), flash->size());
    } else if (mode == 3 && sram_size_ != 0) {
      chip_.map_alias(0, kSram, sram_size_);
    } else {
      unsupported(std::format("memory remap mode {} ({})", mode, register_name(layout_.memory_mode)));
    }
  }

  const Layout layout_;
  const std::string family_;
  const uint32_t sram_size_;
  std::array<std::vector<std::vector<Source>>, kLines> sources_;  // of each bit of each line
};

}  // namespace

std::unique_ptr<Peripheral> make_syscfg_v2(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<SyscfgV2>(chip, spec); }

}  // namespace costar::target::stm32

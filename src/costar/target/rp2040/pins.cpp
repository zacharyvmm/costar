#include "costar/target/rp2040/pins.hpp"

#include <charconv>
#include <format>
#include <sstream>
#include <stdexcept>

namespace costar::target::rp2040 {

namespace {

enum Function : unsigned { kFunctionPwm = 4, kFunctionSio = 5, kFunctionPio0 = 6, kFunctionPio1 = 7, kFunctionNone = 31 };
constexpr uint32_t kControlBits = 0x3003'331F;
enum : unsigned { kEnables, kForced, kStatus };  // the kinds of register for each target

Registers pad_table(bool qspi) {
  Registers all = {{0, "VOLTAGE_SELECT", 0, 1}};
  if (!qspi) {
    add_registers(all, 30, 4, {{4, "GPIO", 0x56, 0xFF}});
    all.push_back({0x7C, "SWCLK", 0xDA, 0xFF});
    all.push_back({0x80, "SWD", 0x5A, 0xFF});
    return all;
  }
  all.push_back({0x04, "GPIO_QSPI_SCLK", 0x56, 0xFF});
  add_registers(all, 4, 4, {{0x08, "GPIO_QSPI_SD", 0x52, 0xFF}});
  all.push_back({0x18, "GPIO_QSPI_SS", 0x5A, 0xFF});
  return all;
}

unsigned count_of_pins(const PeripheralSpec& spec) {
  const auto it = spec.params.find("pins");
  const int64_t* const pins = it == spec.params.end() ? nullptr : std::get_if<int64_t>(&it->second);
  const int64_t count = pins == nullptr ? 30 : *pins;
  if (count < 1 || count > 32) throw std::invalid_argument(spec.name + ": pins must be 1 to 32");
  return static_cast<unsigned>(count);
}

Registers bank_table(unsigned pins) {
  Registers all;
  static constexpr const char* kQspi[] = {"_QSPI_SCLK", "_QSPI_SS", "_QSPI_SD0", "_QSPI_SD1", "_QSPI_SD2", "_QSPI_SD3"};
  for (unsigned pin = 0; pin < pins; ++pin) {
    const std::string name = "GPIO" + (pins == 6 ? kQspi[pin] : std::to_string(pin));
    all.push_back({8 * pin, name + "_STATUS", 0, 0});
    all.push_back({8 * pin + 4, name + "_CTRL", 0x1F, kControlBits});
  }
  const unsigned words = (pins + 7) / 8;
  uint32_t at = 8 * pins;
  const auto add = [&](const std::string& name, uint32_t writable, uint32_t clears) {
    if (words == 1) all.push_back({at, name, 0, writable, clears});
    else add_registers(all, words, 4, {{at, name, 0, writable, clears}});
    at += 4 * words;
  };
  add("INTR", 0, 0xCCCC'CCCC);
  for (const char* const target : {"PROC0_", "PROC1_", "DORMANT_WAKE_"}) {
    add(std::string(target) + "INTE", ~0u, 0);
    add(std::string(target) + "INTF", ~0u, 0);
    add(std::string(target) + "INTS", 0, 0);
  }
  return all;
}

// Four bits a pin from one bit a pin.
uint32_t spread(uint32_t pins) {
  uint32_t all = 0;
  for (unsigned pin = 0; pin < 8; ++pin) all |= (pins >> pin & 1) << 4 * pin;
  return all;
}

}  // namespace

// ── Pads ──────────────────────────────────────────────────────────────

Pads::Pads(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec, pad_table((spec.name.find("qspi") != std::string::npos))),
      bank_name_(param<std::string>("bank", "gpio")),
      qspi_((spec.name.find("qspi") != std::string::npos)) {}

void Pads::connect() { bank_ = &part<IoBank>(bank_name_); }

uint32_t Pads::pad(unsigned pin) const {
  // SCLK, SS, SD0 to SD3 in the IO bank; SCLK, SD0 to SD3, SS here.
  static constexpr std::array<uint32_t, 6> kQspi = {0x04, 0x18, 0x08, 0x0C, 0x10, 0x14};
  return reg_(qspi_ ? kQspi.at(pin) : 4 + 4 * pin);
}

void Pads::before_reset() { bank_->reconfigures(); }

void Pads::on_reset() { bank_->configure(); }

void Pads::on_write(uint32_t reg, uint32_t value) {
  bank_->reconfigures();
  reg_(reg) = value;
  bank_->configure();
}

// ── The bank ──────────────────────────────────────────────────────────

IoBank::IoBank(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec, bank_table(count_of_pins(spec))),
      pins_(static_cast<unsigned>(param<int64_t>("pins", 30))),
      mask_(bits(~0u, 0, pins_)),
      words_((pins_ + 7) / 8),
      pads_name_(param<std::string>("pads", "pads_bank0")),
      pulled_up_(static_cast<uint32_t>(param<int64_t>("pulled_up", 0)) & mask_) {
  std::istringstream list(param<std::string>("jumpers", ""));
  for (std::string word; list >> word;) {
    unsigned from = 32, to = 32;
    const char* const end = word.data() + word.size();
    const auto first = std::from_chars(word.data(), end, from);
    const bool colon = first.ptr != end && *first.ptr == ':';
    const bool whole = colon && std::from_chars(first.ptr + 1, end, to).ptr == end;
    if (!whole || from >= pins_ || to >= pins_) {
      throw std::invalid_argument(std::format("{}: jumpers needs pairs of pins, as \"0:1 2:5\", not \"{}\"", name(),
                                              word));
    }
    jumpers_.emplace_back(from, to);
    jumpered_ |= bit(from) | bit(to);
  }
}

void IoBank::connect() { pads_ = &part<Pads>(pads_name_); }

void IoBank::before_reset() { reconfigures(); }

void IoBank::on_reset() {
  polled_ = 0;
  if (power_on()) shown_ = 0;
  configure();
}

void IoBank::on_state(StateIo& io) {
  for (Drive& drive : drives_) io(drive.levels, drive.enabled);
  outside_.state(io);
  io(watched_, polled_, levels_, driven_low_, seen_, shown_, drive_, irqs_on_);
}

// Only now, as it's from the pads' registers too.
void IoBank::restored() { decode(); }

void IoBank::reconfigures() {
  for (PinListener* const listener : listeners_) listener->take_in_pins();
  if (pwm_pins() != 0) refresh();  // the next edge is one from here on
}

void IoBank::configure() {
  if (pads_ == nullptr) return;
  const Override before = output_;
  decode();
  // First, as PWM has its own edges looked for, which aren't the wiring's.
  refresh((before.low ^ output_.low) | (before.high ^ output_.high), /*is_new_wiring=*/true);
  if (pwm_ != nullptr) pwm_->watched_pins_changed();
}

void IoBank::decode() {
  of_function_ = {};
  output_ = enable_ = input_ = irq_ = {};
  output_disabled_ = input_enabled_ = pull_up_ = pull_down_ = 0;
  for (unsigned pin = 0; pin < pins_; ++pin) {
    const uint32_t control = reg_(8 * pin + 4), mask = bit(pin);
    of_function_[bits(control, 0, 5)] |= mask;
    const auto add = [&](Override& all, unsigned low) {
      const uint32_t how = bits(control, low, 2);
      if (how == 1) all.inverted |= mask;
      if (how == 2) all.low |= mask;
      if (how == 3) all.high |= mask;
    };
    add(output_, 8);
    add(enable_, 12);
    add(input_, 16);
    add(irq_, 28);
    const uint32_t pad = pads_->pad(pin);
    if ((pad & Pads::kOutputDisable) != 0) output_disabled_ |= mask;
    if ((pad & Pads::kInputEnable) != 0) input_enabled_ |= mask;
    if ((pad & Pads::kPullUp) != 0) pull_up_ |= mask;
    if ((pad & Pads::kPullDown) != 0) pull_down_ |= mask;
  }
}

IoBank::Outputs IoBank::outputs(Time at) const {
  Outputs all;
  static constexpr std::array<unsigned, kSources> kFunctions = {kFunctionSio, kFunctionPio0, kFunctionPio1};
  for (unsigned source = 0; source < kSources; ++source) {
    const uint32_t its = of_function_[kFunctions[source]];
    all.from_peripheral.levels |= drives_[source].levels & its;
    all.from_peripheral.enabled |= drives_[source].enabled & its;
  }
  if (const uint32_t its = of_function_[kFunctionPwm]; its != 0 && pwm_ != nullptr) {
    all.from_peripheral.levels |= pwm_->levels(at) * 0x1'0001u & its;
    all.from_peripheral.enabled |= pwm_->enabled(at) * 0x1'0001u & its;
  }
  all.to_pad.levels = output_.over(all.from_peripheral.levels) & mask_;
  all.to_pad.enabled = enable_.over(all.from_peripheral.enabled) & mask_;
  return all;
}

// Those pins, and the ones that jumpers join with them.
uint32_t IoBank::joined(uint32_t pins) const {
  for (size_t again = 0; again < jumpers_.size(); ++again) {  // as often as the longest chain needs
    for (const auto& [from, to] : jumpers_) {
      const uint32_t both = bit(from) | bit(to);
      if ((pins & both) != 0) pins |= both;
    }
  }
  return pins;
}

// The pads' levels.  Where jumpers join outputs that disagree, low wins, as on any
// other wire.  A pad with both pulls keeps the level it had.
uint32_t IoBank::resolve(const Drive& own) const {
  const uint32_t enabled = own.enabled & ~output_disabled_;
  const uint32_t low = joined(enabled & ~own.levels);
  const uint32_t driven = low | joined(enabled & own.levels);
  const uint32_t kept = levels_ & pull_up_ & pull_down_;
  const PinDrive chip{.driven = driven, .high = driven & ~low, .pull_up = joined(pulls_up() | kept), .pull_down = joined(pulls_down())};
  const PinsOutside outside = outside_.through([this](uint32_t pins) { return joined(pins); });
  return outside.levels(chip) & mask_;
}

uint32_t IoBank::levels(Time at) const {
  const bool lazy = of_function_[kFunctionPwm] != 0 && pwm_ != nullptr;
  return lazy ? resolve(outputs(at).to_pad) : levels_;
}

uint32_t IoBank::inputs(Time at) const { return input_.over(levels(at) & input_enabled_) & mask_; }

void IoBank::refresh(uint32_t reconfigured, bool is_new_wiring) {
  if (pads_ == nullptr) return;
  const Outputs all = outputs(chip_.now());
  const uint32_t before = levels_;
  levels_ = resolve(all.to_pad);
  const uint32_t driven = all.to_pad.enabled & ~output_disabled_ & ~of_function_[kFunctionPwm];
  const uint32_t shown = all.to_pad.levels & driven;
  if (shown != shown_) {
    shown_ = shown;
    chip_.set_output(name(), 1, shown_);
  }
  const PinDrive drive{.driven = driven, .high = shown, .pull_up = pulls_up() & ~driven, .pull_down = pulls_down() & ~driven};
  if (drive != drive_) {
    drive_ = drive;
    chip_.drive_pins(name(), drive);
  }
  if (uint32_t edges = levels_ ^ before; edges != 0) {
    if (!is_new_wiring && (edges & pwm_pins()) != 0) edges &= ~pwm_pins() | pins_with_edges();
    raise_edges(edges & levels_, edges & before);
  }
  update_irqs();
  const uint32_t seen = input_.over(levels_ & input_enabled_) & mask_;
  const uint32_t driven_low = all.to_pad.enabled & ~all.to_pad.levels & ~output_disabled_;
  const uint32_t changed = (seen ^ seen_) | (driven_low ^ driven_low_) | reconfigured;
  seen_ = seen;
  driven_low_ = driven_low;
  if (changed == 0) return;
  for (PinListener* const listener : listeners_) listener->pins_changed(changed);
}

void IoBank::drive(Source source, uint32_t levels, uint32_t enabled) {
  if (drives_[source].levels == levels && drives_[source].enabled == enabled) return;
  drives_[source] = {levels, enabled};
  refresh();
}

void IoBank::input(std::string_view, uint32_t reg, uint32_t value) {
  if (untold_pins() != 0) reconfigures();
  if (reg == 0) {
    outside_.drive_all(value, mask_);
  } else if (reg >= 16 && reg < 16 + pins_) {
    outside_.set(reg - 16, value);
  } else {
    return;
  }
  refresh();
}

// ── Interrupts ────────────────────────────────────────────────────────

void IoBank::raise_edges(uint32_t rose, uint32_t fell) {
  rose &= input_enabled_;
  fell &= input_enabled_;
  for (unsigned word = 0; word < words_; ++word) {
    reg_(interrupts() + 4 * word) |= spread(rose >> 8 * word & 0xFF) << 3 | spread(fell >> 8 * word & 0xFF) << 2;
  }
}

uint32_t IoBank::raw(unsigned word) const {
  const uint32_t levels = irq_.over(this->levels(chip_.now()) & input_enabled_) & mask_;
  const uint32_t high = spread(levels >> 8 * word & 0xFF);
  const uint32_t low = spread((~levels & mask_) >> 8 * word & 0xFF);
  return reg_(interrupts() + 4 * word) | high << 1 | low;
}

void IoBank::update_irqs() {
  for (unsigned target = 0; target < 2; ++target) {
    uint32_t on = 0;
    for (unsigned word = 0; word < words_; ++word) {
      const uint32_t enabled = reg_(target_register(target, kEnables, word));
      const uint32_t forced = reg_(target_register(target, kForced, word));
      if ((enabled | forced) != 0) on |= (raw(word) & enabled) | forced;
    }
    const uint32_t level = on != 0 ? 1 : 0;
    if (level == irqs_on_[target]) continue;
    irqs_on_[target] = level;
    if (target < chip_.core_count()) chip_.set_irq_of(target, irq_line(0), level != 0);
  }
}

void IoBank::watch(Source source, uint32_t pins) {
  if (watched_[source] == pins) return;
  reconfigures();
  watched_[source] = pins;
  if (pwm_ != nullptr) pwm_->watched_pins_changed();
}

// A pad with both pulls keeps the level that PWM leaves it with, so that one has to be known.
uint32_t IoBank::pwm_pins_watched() const {
  const uint32_t keepers = pull_up_ & pull_down_;
  return (pins_with_edges() | watched_[kPio0] | watched_[kPio1] | keepers) & pwm_pins();
}

// The pins whose edges INTR has.  Those of PWM that only a PIO follows aren't among them:
// for how long it does depends on who looks at it.
uint32_t IoBank::pins_with_edges() const {
  uint32_t watched = jumpered_ | polled_;
  for (unsigned target = 0; target < 2; ++target) {
    for (unsigned word = 0; word < words_; ++word) {
      const uint32_t enabled = reg_(target_register(target, kEnables, word));
      for (unsigned pin = 0; pin < 8; ++pin) {
        if ((enabled >> 4 * pin & 0xF) != 0) watched |= bit(8 * word + pin);
      }
    }
  }
  return watched;
}

// ── Registers ─────────────────────────────────────────────────────────

uint32_t IoBank::value(uint32_t reg) const {
  if (reg < interrupts()) {
    if (reg % 8 != 0) return reg_(reg);
    const unsigned pin = reg / 8;
    const Outputs all = outputs(chip_.now());
    const uint32_t pad = resolve(all.to_pad) & input_enabled_;
    const auto at = [pin](uint32_t values, unsigned to) { return (values >> pin & 1) << to; };
    return at(all.from_peripheral.levels, 8) | at(all.to_pad.levels, 9) | at(all.from_peripheral.enabled, 12) |
           at(all.to_pad.enabled, 13) | at(pad, 17) | at(input_.over(pad), 19) | at(pad, 24) | at(irq_.over(pad), 26);
  }
  const unsigned index = (reg - interrupts()) / 4, word = index % words_, group = index / words_;
  if (group == 0) return raw(word);
  const unsigned target = (group - 1) / 3, kind = (group - 1) % 3;
  if (kind != kStatus) return reg_(reg);
  return (raw(word) & reg_(target_register(target, kEnables, word))) | reg_(target_register(target, kForced, word));
}

// Whoever looks for edges in INTR, with no interrupt enabled, gets all from then on.
uint32_t IoBank::newly_polled(uint32_t reg) const {
  const uint32_t word = (reg - interrupts()) / 4;
  return reg >= interrupts() && word < words_ && pwm_ != nullptr ? 0xFFu << 8 * word & mask_ & ~polled_ : 0;
}

uint32_t IoBank::on_read(uint32_t reg) {
  if (const uint32_t polled = newly_polled(reg); polled != 0) {
    reconfigures();
    polled_ |= polled;
    pwm_->watched_pins_changed();
  }
  return value(reg);
}

void IoBank::on_write(uint32_t reg, uint32_t value) {
  reconfigures();
  if (reg < interrupts()) {
    reg_(reg) = value;
    return configure();
  }
  const unsigned group = (reg - interrupts()) / 4 / words_;
  reg_(reg) = group == 0 ? reg_(reg) & ~value : value;
  if (group != 0 && pwm_ != nullptr) pwm_->watched_pins_changed();
  update_irqs();
}

}  // namespace costar::target::rp2040

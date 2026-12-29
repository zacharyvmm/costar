#include "costar/target/nrf/gpio.hpp"

#include <algorithm>
#include <charconv>
#include <sstream>
#include <stdexcept>

#include "costar/target/nrf/clock.hpp"

namespace costar::target::nrf {

namespace {

// From the port's base in the product specification: P0's registers start at
// 0x504, and P1 is 0x300 after it.
enum : uint32_t {
  OUT = 0x504, OUTSET = 0x508, OUTCLR = 0x50C, IN = 0x510, DIR = 0x514, DIRSET = 0x518, DIRCLR = 0x51C, LATCH = 0x520,
  DETECTMODE = 0x524, PIN_CNF = 0x700,
};
// PIN_CNF
constexpr uint32_t kOutput = bit(0), kInputOff = bit(1);
constexpr uint32_t kPullDown = 1, kPullUp = 3, kSenseHigh = 2, kSenseLow = 3;
// DRIVE: which level is left to the pin's surroundings.
constexpr uint32_t kReleasesLow = 0b0011'0000, kReleasesHigh = 0b1100'0000;

// GPIOTE
enum : uint32_t { TASKS_OUT = 0x000, TASKS_SET = 0x030, TASKS_CLR = 0x060, EVENTS_IN = 0x100, EVENTS_PORT = 0x17C, CONFIG = 0x510 };
constexpr uint32_t kEventMode = 1, kTaskMode = 3;
constexpr uint32_t kRising = 1, kFalling = 2, kToggle = 3;

std::optional<unsigned> parse_number(std::string_view text) {
  unsigned number = 0;
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), number);
  if (error != std::errc{} || end != text.data() + text.size()) return std::nullopt;
  return number;
}

unsigned checked_pins(int64_t pins, const std::string& name) {
  if (pins < 1 || pins > 32) throw std::invalid_argument(name + ": pins must be from 1 to 32");
  return static_cast<unsigned>(pins);
}

}  // namespace

std::vector<std::string> words(std::string_view text) {
  std::istringstream in{std::string(text)};
  std::vector<std::string> all;
  for (std::string word; in >> word;) all.push_back(word);
  return all;
}

PinName parse_pin(const std::string& text, const std::string& what) {
  const size_t dot = text.find('.');
  const auto pin = dot == std::string::npos ? std::nullopt : parse_number(std::string_view(text).substr(dot + 1));
  if (!pin || *pin > 31) throw std::invalid_argument(what + ": \"" + text + "\" should be a pin, as \"gpio0.13\"");
  return {text.substr(0, dot), *pin};
}

// ── GPIO ──────────────────────────────────────────────────────────────

Gpio::Gpio(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec,
            {{OUT, "OUT"}, {OUTSET, "OUTSET"}, {OUTCLR, "OUTCLR"}, {IN, "IN"}, {DIR, "DIR"}, {DIRSET, "DIRSET"}, {DIRCLR, "DIRCLR"},
             {LATCH, "LATCH"}, {DETECTMODE, "DETECTMODE"}, {PIN_CNF, "PIN_CNF", 2, 32}},
            {}, spec.params.contains("first") ? static_cast<uint32_t>(std::get<int64_t>(spec.params.at("first"))) : 0),
      pins_(checked_pins(param<int64_t>("pins", 32), spec.name)),
      mask_(pins_ == 32 ? ~0u : bit(pins_) - 1),
      pulled_up_(static_cast<uint32_t>(param<int64_t>("pulled_up", 0)) & mask_) {
  param<int64_t>("first", 0);
  for (const std::string& text : words(param<std::string>("jumpers", ""))) {
    const size_t colon = text.find(':');
    if (colon == std::string::npos) throw std::invalid_argument(name() + ": a jumper is written \"1:gpio1.2\"");
    const PinName here = parse_pin(name() + "." + text.substr(0, colon), name() + ": jumpers");
    jumpers_.push_back({here.pin, parse_pin(text.substr(colon + 1), name() + ": jumpers")});
  }
}

void Gpio::Driven::set(unsigned pin, std::optional<bool> level) {
  pins = (pins & ~bit(pin)) | (level ? bit(pin) : 0);
  high = (high & ~bit(pin)) | (level.value_or(false) ? bit(pin) : 0);
}

void Gpio::connect() {
  clock_ = part<Clock>("clock");
  gpiote_ = part<Gpiote>("gpiote");
  // The other end learns of the jumper, so that either may drive it.
  for (size_t i = 0; i < jumpers_.size(); ++i) {
    const Jumper jumper = jumpers_[i];
    Gpio* other = part<Gpio>(jumper.other.port);
    if (other == nullptr) throw std::invalid_argument(name() + ": a jumper to " + jumper.other.port + ", which the board lacks");
    const bool known = std::ranges::any_of(
        other->jumpers_, [&](const Jumper& j) { return j.pin == jumper.other.pin && j.other.port == name() && j.other.pin == jumper.pin; });
    if (!known) other->jumpers_.push_back({jumper.other.pin, {name(), jumper.pin}});
  }
}

void Gpio::pull_up(unsigned pin) {
  pulled_up_ |= bit(pin);
  refresh();
}

void Gpio::on_reset() {
  from_gpiote_ = {};
  detect_ = false;
  refresh();
}

uint32_t Gpio::value(uint32_t reg) const {
  switch (reg) {
    case OUTSET: case OUTCLR: return reg_(OUT);
    case DIRSET: case DIRCLR: return reg_(DIR);
    case IN: {
      uint32_t connected = 0;
      for (unsigned pin = 0; pin < pins_; ++pin) {
        if ((reg_(PIN_CNF + 4 * pin) & kInputOff) == 0) connected |= bit(pin);
      }
      return levels_ & connected;
    }
    default: return reg_(reg);
  }
}

void Gpio::on_write(uint32_t reg, uint32_t value) {
  const auto set_directions = [&](uint32_t directions) {
    reg_(DIR) = directions & mask_;
    for (unsigned pin = 0; pin < pins_; ++pin) {
      uint32_t& config = reg_(PIN_CNF + 4 * pin);
      config = (config & ~kOutput) | bits(reg_(DIR), pin, 1);
    }
  };
  switch (reg) {
    case OUT: reg_(OUT) = value & mask_; break;
    case OUTSET: reg_(OUT) |= value & mask_; break;
    case OUTCLR: reg_(OUT) &= ~value; break;
    case IN: return;
    case DIR: set_directions(value); break;
    case DIRSET: set_directions(reg_(DIR) | value); break;
    case DIRCLR: set_directions(reg_(DIR) & ~value); break;
    case LATCH:
      reg_(LATCH) &= ~value;
      return update_detect(/*latch_cleared=*/true);
    case DETECTMODE:
      reg_(DETECTMODE) = value & 1;
      return update_detect(/*latch_cleared=*/false);
    default: {
      reg_(reg) = value;
      const unsigned pin = (reg - PIN_CNF) / 4;
      if (pin >= pins_) return warn_once(reg | 1, "configures a pin that the port doesn't have");
      reg_(DIR) = (reg_(DIR) & ~bit(pin)) | (value & kOutput) << pin;
    }
  }
  refresh();
}

// What the output drivers do, GPIOTE's included, except where the drive
// configuration lets go of the pin.
Gpio::Driven Gpio::own_drive() const {
  Driven own{.pins = reg_(DIR) | from_gpiote_.pins, .high = from_gpiote_.over(reg_(OUT))};
  for (uint32_t pins = own.pins; pins != 0; pins &= pins - 1) {
    const auto pin = static_cast<unsigned>(__builtin_ctz(pins));
    const uint32_t drive = bit(bits(reg_(PIN_CNF + 4 * pin), 8, 3));
    const bool high = (own.high & bit(pin)) != 0;
    if ((drive & (high ? kReleasesHigh : kReleasesLow)) != 0) own.pins &= ~bit(pin);
  }
  own.high &= own.pins;
  return own;
}

void Gpio::refresh() {
  const Driven own = own_drive();
  uint32_t up = pulled_up_, down = 0;
  for (unsigned pin = 0; pin < pins_; ++pin) {
    const uint32_t pull = bits(reg_(PIN_CNF + 4 * pin), 2, 2);
    if (pull == kPullUp) up |= bit(pin);
    if (pull == kPullDown) up &= ~bit(pin), down |= bit(pin);
  }
  // A jumper is as good as a driver of its own.
  const uint32_t levels =
      outside_.levels({.driven = own.pins | jumper_.pins, .high = own.over(jumper_.high), .pull_up = up, .pull_down = down});

  const uint32_t changed = levels ^ levels_;
  const uint32_t drive_changed = (own.pins ^ own_.pins) | (own.high ^ own_.high);
  levels_ = levels;
  own_ = own;

  const uint32_t outputs = (reg_(DIR) | from_gpiote_.pins) & levels;
  if (outputs != outputs_) {
    outputs_ = outputs;
    chip_.set_output(name(), 1, outputs);
  }
  const PinDrive drive{.driven = own.pins, .high = own.high, .pull_up = up & ~own.pins, .pull_down = down & ~own.pins};
  if (drive != shown_) {
    shown_ = drive;
    chip_.drive_pins(name(), drive);
  }
  for (const Jumper& jumper : jumpers_) {
    if ((drive_changed & bit(jumper.pin)) == 0) continue;
    const bool drives = (own.pins & bit(jumper.pin)) != 0;
    const bool high = (own.high & bit(jumper.pin)) != 0;
    part<Gpio>(jumper.other.port)->drive_from_jumper(jumper.other.pin, drives ? std::optional(high) : std::nullopt);
  }
  for (uint32_t pins = changed; pins != 0; pins &= pins - 1) {
    const auto pin = static_cast<unsigned>(__builtin_ctz(pins));
    for (PinListener* listener : listeners_) listener->pin_changed(*this, pin, (levels & bit(pin)) != 0);
  }
  update_detect(/*latch_cleared=*/false);
}

void Gpio::drive_from_jumper(unsigned pin, std::optional<bool> level) {
  jumper_.set(pin, level);
  refresh();
}

void Gpio::drive_from_gpiote(unsigned pin, std::optional<bool> level) {
  from_gpiote_.set(pin, level);
  refresh();
}

void Gpio::input(std::string_view, uint32_t reg, uint32_t value) {
  if (reg == 0) {
    outside_.drive_all(value, mask_);
  } else if (reg >= 16 && reg < 16 + pins_) {
    outside_.set(reg - 16, value);
  } else {
    return;
  }
  refresh();
}

// ── DETECT ────────────────────────────────────────────────────────────

// The pins with the level that their SENSE field waits for.
uint32_t Gpio::sensed() const {
  uint32_t pins = 0;
  for (unsigned pin = 0; pin < pins_; ++pin) {
    const uint32_t config = reg_(PIN_CNF + 4 * pin);
    const uint32_t sense = bits(config, 16, 2);
    if (sense < kSenseHigh || (config & kInputOff) != 0) continue;
    if (level(pin) == (sense != kSenseLow)) pins |= bit(pin);
  }
  return pins;
}

void Gpio::update_detect(bool latch_cleared) {
  const uint32_t pins = sensed();
  reg_(LATCH) |= pins;
  const bool latched = (reg_(DETECTMODE) & 1) != 0;
  const bool detect = (latched ? reg_(LATCH) : pins) != 0;
  // The latched signal goes low for a moment when firmware clears a latch.
  const bool rises = detect && (!detect_ || (latched && latch_cleared));
  detect_ = detect;
  if (!rises) return;
  if (gpiote_ != nullptr) gpiote_->port_detected();
  if (clock_ != nullptr) clock_->pin_detected();
}

void Gpio::on_state(StateIo& io) {
  outside_.state(io);
  io(jumper_, from_gpiote_, own_, levels_, outputs_, shown_, detect_);
}

// ── GPIOTE ────────────────────────────────────────────────────────────

Gpiote::Gpiote(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec,
            {{TASKS_OUT, "TASKS_OUT", 0, kChannels}, {TASKS_SET, "TASKS_SET", 0, kChannels}, {TASKS_CLR, "TASKS_CLR", 0, kChannels},
             {EVENTS_IN, "EVENTS_IN", 0, kChannels}, {EVENTS_PORT, "EVENTS_PORT"}, {CONFIG, "CONFIG", 0, kChannels}}) {}

void Gpiote::connect() {
  ports_ = {part<Gpio>("gpio0"), part<Gpio>("gpio1")};
  for (Gpio* port : ports_) {
    if (port != nullptr) port->add_listener(*this);
  }
}

void Gpiote::on_reset() { out_ = {}; }

void Gpiote::on_write(uint32_t reg, uint32_t value) { configure((reg - CONFIG) / 4, value); }

void Gpiote::configure(unsigned channel, uint32_t value) {
  uint32_t& config = reg_(CONFIG + 4 * channel);
  const auto drives = [](uint32_t config) { return bits(config, 0, 2) == kTaskMode; };
  const uint32_t before = config;
  config = value;
  const bool same_pin = bits(before, 8, 6) == bits(value, 8, 6);
  if (drives(before) && !(drives(value) && same_pin)) {
    if (Gpio* port = port_of(before)) port->drive_from_gpiote(bits(before, 8, 5), std::nullopt);
  }
  if (bits(value, 0, 2) == 0) return;
  if (port_of(value) == nullptr) return unsupported("a channel is given a pin of port 1, which this chip doesn't have");
  if (drives(value)) drive(channel, bits(value, 20, 1) != 0);
}

void Gpiote::drive(unsigned channel, bool level) {
  const uint32_t config = reg_(CONFIG + 4 * channel);
  out_[channel] = level;
  port_of(config)->drive_from_gpiote(bits(config, 8, 5), level);
}

void Gpiote::on_task(uint32_t task) {
  const unsigned channel = task % 0x30 / 4;
  const uint32_t config = reg_(CONFIG + 4 * channel);
  if (bits(config, 0, 2) != kTaskMode) return;
  if (task >= TASKS_CLR) return drive(channel, false);
  if (task >= TASKS_SET) return drive(channel, true);
  const uint32_t polarity = bits(config, 16, 2);
  if (polarity == kRising) drive(channel, true);
  if (polarity == kFalling) drive(channel, false);
  if (polarity == kToggle) drive(channel, !out_[channel]);
}

void Gpiote::pin_changed(const Gpio& port, unsigned pin, bool level) {
  for (unsigned channel = 0; channel < kChannels; ++channel) {
    const uint32_t config = reg_(CONFIG + 4 * channel);
    if (bits(config, 0, 2) != kEventMode || port_of(config) != &port || bits(config, 8, 5) != pin) continue;
    const uint32_t polarity = bits(config, 16, 2);
    if ((polarity & (level ? kRising : kFalling)) != 0) event(EVENTS_IN + 4 * channel);
  }
}

void Gpiote::port_detected() { event(EVENTS_PORT); }

}  // namespace costar::target::nrf

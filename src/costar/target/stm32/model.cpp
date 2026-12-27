#include "costar/target/stm32/model.hpp"

#include <algorithm>
#include <charconv>
#include <format>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "costar/target/stm32/rcc.hpp"

namespace costar::target::stm32 {

namespace {

[[noreturn]] void bad_param(const PeripheralSpec& spec, std::string_view key, std::string_view needs) {
  throw std::invalid_argument(std::format("{}: {} must be {}", spec.name, key, needs));
}

template <class T>
T typed_param(const PeripheralSpec& spec, std::string_view key, T fallback, std::string_view needs) {
  const auto it = spec.params.find(key);
  if (it == spec.params.end()) return fallback;
  const T* value = std::get_if<T>(&it->second);
  if (value == nullptr) bad_param(spec, key, needs);
  return *value;
}

std::optional<unsigned> parse_number(std::string_view text) {
  unsigned number = 0;
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), number);
  if (error != std::errc{} || end != text.data() + text.size()) return std::nullopt;
  return number;
}

// "apb1:17", or "apb1" for a clock that is always on.
Gate parse_gate(const PeripheralSpec& spec, std::string_view key, Gate fallback) {
  const std::string text = text_param(spec, key, "");
  if (text.empty()) return fallback;
  const size_t colon = text.find(':');
  const std::string bus = text.substr(0, colon);
  static const std::pair<std::string_view, Gate::Bus> kBuses[] = {
      {"ahb1", Gate::Bus::Ahb1}, {"ahb2", Gate::Bus::Ahb2}, {"ahb3", Gate::Bus::Ahb3},
      {"apb1", Gate::Bus::Apb1}, {"apb2", Gate::Bus::Apb2}};
  const auto known = std::ranges::find(kBuses, bus, &std::pair<std::string_view, Gate::Bus>::first);
  if (known == std::end(kBuses)) bad_param(spec, key, "a bus and a bit, as \"apb1:17\"");
  if (colon == std::string::npos) return {known->second, -1};
  const auto number = parse_number(std::string_view(text).substr(colon + 1));
  if (!number || *number > 31) bad_param(spec, key, "a bus and a bit, as \"apb1:17\"");
  return {known->second, static_cast<int>(*number)};
}

std::vector<int16_t> index_registers(const Registers& table) {
  std::vector<int16_t> index;
  for (size_t i = 0; i < table.size(); ++i) {
    const size_t word = table[i].offset / 4;
    if (word >= index.size()) index.resize(word + 1, -1);
    index[word] = static_cast<int16_t>(i);
  }
  return index;
}

uint32_t lane_mask(unsigned width) { return width == 4 ? ~0u : (1u << 8 * width) - 1; }

constexpr uint64_t kUngatedHz = 16'000'000;  // until RCC says otherwise

}  // namespace

// ── Board parameters ──────────────────────────────────────────────────

int64_t int_param(const PeripheralSpec& spec, std::string_view key, int64_t fallback) {
  return typed_param<int64_t>(spec, key, fallback, "an integer");
}

std::string text_param(const PeripheralSpec& spec, std::string_view key, std::string_view fallback) {
  return typed_param<std::string>(spec, key, std::string(fallback), "a string");
}

bool flag_param(const PeripheralSpec& spec, std::string_view key, bool fallback) {
  return typed_param<bool>(spec, key, fallback, "true or false");
}

std::vector<std::string> words(std::string_view text) {
  std::istringstream in{std::string(text)};
  std::vector<std::string> all;
  for (std::string word; in >> word;) all.push_back(word);
  return all;
}

PinName parse_pin(const std::string& text, const std::string& what) {
  const size_t dot = text.find('.');
  const auto pin = dot == std::string::npos ? std::nullopt : parse_number(std::string_view(text).substr(dot + 1));
  if (!pin || *pin > 15) throw std::invalid_argument(what + ": \"" + text + "\" should be a pin, as \"gpioa.5\"");
  return {text.substr(0, dot), *pin};
}

// ── Model ─────────────────────────────────────────────────────────────

Model::Model(Chip& chip, const PeripheralSpec& spec, Registers registers)
    : Peripheral(chip, spec.name),
      base_(spec.base),
      table_(std::move(registers)),
      index_(index_registers(table_)),
      clock_gate_(parse_gate(spec, "clock", {})),
      reset_gate_(parse_gate(spec, "reset", clock_gate_)),
      irqs_(spec.irqs),
      trace_registers_(flag_param(spec, "trace_registers", false)),
      values_(index_.size(), 0),
      hz_(clock_gate_.bit < 0 ? kUngatedHz : 0) {
  if (irqs_.size() > 32) throw std::invalid_argument(spec.name + ": at most 32 interrupt lines");
}

bool Model::accessible(uint32_t offset, const char* what) {
  const uint32_t reg = offset & ~3u;
  const bool exists = has(reg);
  const std::string which = exists ? register_name(reg) : std::format("offset 0x{:03x}, where it has no register", offset);
  if (hz_ == 0) {
    warn_once(reg, std::format("{} {} with its clock off", what, which));
    return false;
  }
  if (!exists) warn_once(reg | 1, std::format("{} {}", what, which));
  return exists;
}

uint32_t Model::read(uint32_t offset, unsigned width) {
  if (!accessible(offset, "reads")) return 0;
  access_offset_ = offset;
  access_width_ = width;
  const uint32_t whole = on_read(offset & ~3u);
  const uint32_t part = whole >> 8 * (offset & 3) & lane_mask(width);
  if (trace_registers_) chip_.trace("register", part, name() + "." + register_name(offset & ~3u) + " read");
  return part;
}

// A read that is warned of, or traced, does something each time.
std::optional<Steady> Model::steady(uint32_t offset, unsigned width) const {
  const uint32_t reg = offset & ~3u;
  if (hz_ == 0 || !has(reg) || trace_registers_) return std::nullopt;
  const std::optional<Time> until = steady_until(reg);
  if (!until) return std::nullopt;
  return Steady{steady_value(reg) >> 8 * (offset & 3) & lane_mask(width), *until};
}

void Model::write(uint32_t offset, uint32_t value, unsigned width) {
  if (!accessible(offset, "writes")) return;
  access_offset_ = offset;
  access_width_ = width;
  const uint32_t reg = offset & ~3u;
  if (trace_registers_) chip_.trace("register", value, name() + "." + register_name(reg) + " write");
  if (width < 4) {
    const unsigned shift = 8 * (offset & 3);
    const uint32_t mask = lane_mask(width) << shift;
    const uint32_t kept = this->value(reg) & ~table_[index_[reg / 4]].write_1_clears & ~mask;
    value = kept | (value << shift & mask);
  }
  on_write(reg, value);
}

std::optional<uint32_t> Model::peek(uint32_t offset, unsigned width) const {
  if (!has(offset & ~3u)) return std::nullopt;
  return value(offset & ~3u) >> 8 * (offset & 3) & lane_mask(width);
}

void Model::reset() {
  if (!connected_) {
    connected_ = true;
    rcc_ = part<Rcc>("rcc");
    connect();
    if (rcc_ != nullptr) rcc_->attach(*this);
  }
  chip_.schedule(*this, kNever);
  for (const Register& r : table_) {
    if (power_on_ || !in_backup_domain(r.offset)) values_[r.offset / 4] = r.reset;
  }
  warned_.clear();
  for (size_t n = 0; n < irqs_.size(); ++n) set_irq(n, false);
  on_reset();
  power_on_ = false;
}

void Model::set_clock(uint64_t hz) {
  if (hz == hz_) return;
  const bool started = hz_ == 0;
  if (started) warned_.clear();
  hz_ = hz;
  on_clock();
}

uint64_t Model::input_rate(const Rcc& rcc) const { return rcc.bus_rate(clock_gate_.bus); }

bool Model::drives(unsigned line) const {
  for (size_t n = 0; n < irqs_.size(); ++n) {
    if (irqs_[n] == line && (irq_levels_ & bit(static_cast<unsigned>(n))) != 0) return true;
  }
  return false;
}

void Model::set_irq(size_t n, bool level) {
  if (n >= irqs_.size()) return;  // the board leaves it unconnected
  const uint32_t mask = bit(static_cast<unsigned>(n));
  if (((irq_levels_ & mask) != 0) == level) return;
  irq_levels_ ^= mask;
  const unsigned line = irqs_[n];
  chip_.set_irq(line, rcc_ != nullptr ? rcc_->any_drives(line) : drives(line));
}

void Model::warn_once(uint32_t key, std::string text) {
  if (std::ranges::find(warned_, key) != warned_.end()) return;
  warned_.push_back(key);
  chip_.trace("warning", base_ + (key & ~3u), name() + ": " + std::move(text));
}

void Model::state(StateIo& io) {
  io(values_, hz_, irq_levels_, power_on_, warned_);
  on_state(io);
}

}  // namespace costar::target::stm32

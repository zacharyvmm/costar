#include "costar/target/rp2040/model.hpp"

#include <algorithm>
#include <format>
#include <stdexcept>
#include <utility>

#include "costar/target/rp2040/clocks.hpp"
#include "costar/target/rp2040/dma.hpp"

namespace costar::target::rp2040 {

namespace {

// Bits 13:12 of an address say how a write there is meant.
constexpr uint32_t kRegisterBits = 0xFFF;
enum Alias : uint32_t { kPlain, kFlip, kSet, kClear };

std::vector<int16_t> index_registers(const Registers& table) {
  std::vector<int16_t> index;
  for (size_t i = 0; i < table.size(); ++i) {
    const size_t word = table[i].offset / 4;
    if (word >= index.size()) index.resize(word + 1, -1);
    index[word] = static_cast<int16_t>(i);
  }
  return index;
}

uint32_t lane(uint32_t word, uint32_t offset, unsigned width) {
  return width == 4 ? word : word >> 8 * (offset & 3) & ((1u << 8 * width) - 1);
}

uint32_t repeated(uint32_t value, unsigned width) {
  return width == 4 ? value : width == 2 ? (value & 0xFFFF) * 0x1'0001u : (value & 0xFF) * 0x0101'0101u;
}

}  // namespace

void add_registers(Registers& all, unsigned count, uint32_t stride, const Registers& each) {
  for (unsigned n = 0; n < count; ++n) {
    for (Register one : each) {
      one.offset += n * stride;
      const size_t at = one.name.find('#');
      one.name = at == std::string::npos ? one.name + std::to_string(n) : one.name.replace(at, 1, std::to_string(n));
      all.push_back(std::move(one));
    }
  }
}

Model::Model(Chip& chip, const PeripheralSpec& spec, Registers registers)
    : Peripheral(chip, spec.name),
      base_(spec.base),
      params_(spec.params, spec.name),
      table_(std::move(registers)),
      index_(index_registers(table_)),
      irqs_(spec.irqs),
      reset_bit_(static_cast<int>(params_.get<int64_t>("reset", -1))),
      dreq_(static_cast<int>(params_.get<int64_t>("dreq", -1))),
      values_(index_.size(), 0) {
  if (irqs_.size() > 32) throw std::invalid_argument(spec.name + ": at most 32 interrupt lines");
  if (reset_bit_ > 24) throw std::invalid_argument(spec.name + ": reset is a bit of RESETS, 0 to 24");
}

void Model::missing(std::string_view name) const {
  throw std::invalid_argument(std::format("{} needs a part named {}, which the board lacks", this->name(), name));
}

bool Model::accessible(uint32_t reg, const char* what) {
  const bool exists = has(reg);
  const std::string which = exists ? table_[index_[reg / 4]].name :
      std::format("offset 0x{:03x}, where it has no register", reg);
  if (held_) {
    warn_once(reg, std::format("{} {} while {} holds it in reset", what, which, reset_bit_ >= 0 ? "RESETS" : "PSM"));
    return false;
  }
  if (!exists) warn_once(reg | 1, std::format("{} {}", what, which));
  return exists;
}

std::string Model::register_name(uint32_t offset) const {
  const uint32_t reg = offset & kRegisterBits & ~3u;
  return has(reg) ? table_[index_[reg / 4]].name : std::string();
}

uint32_t Model::read(uint32_t offset, unsigned width) {
  const uint32_t reg = offset & kRegisterBits & ~3u;
  const bool usable = has(reg) && !held_;
  if (!usable && !accessible(reg, "reads")) return 0;
  return lane(on_read(reg), offset, width);
}

// A read that is warned of does something, once.
std::optional<Steady> Model::steady(uint32_t offset, unsigned width) const {
  const uint32_t reg = offset & kRegisterBits & ~3u;
  if (!has(reg) || held_) return std::nullopt;
  const std::optional<Time> until = steady_until(reg);
  if (!until) return std::nullopt;
  return Steady{lane(value(reg), offset, width), *until};
}

void Model::write(uint32_t offset, uint32_t written, unsigned width) {
  const uint32_t reg = offset & kRegisterBits & ~3u;
  const bool usable = has(reg) && !held_;
  if (!usable && !accessible(reg, "writes")) return;
  const Register& entry = table_[index_[reg / 4]];
  const uint32_t data = repeated(written, width);
  const auto alias = static_cast<Alias>(offset >> 12 & 3);
  uint32_t to = data, concerned = data;  // what the bits become, and which are written
  const uint32_t now = alias != kPlain && aliases_read() ? on_read(reg) : value(reg);
  switch (alias) {
    case kPlain: concerned = ~0u; break;
    case kFlip: to = now ^ data; break;
    case kSet: break;
    case kClear: to = 0; break;
  }
  concerned &= entry.writable | entry.write_1_clears;
  // Bits that can't be written may be computed when they are read: on_write()
  // gets what is stored, as it may store it again.
  const uint32_t before = (now & entry.writable) | (reg_(reg) & ~entry.writable);
  const uint32_t kept = before & ~concerned & ~entry.write_1_clears;
  on_write(reg, kept | (to & concerned));
}

std::optional<uint32_t> Model::peek(uint32_t offset, unsigned width) const {
  const uint32_t reg = offset & kRegisterBits & ~3u;
  if (!has(reg)) return std::nullopt;
  return held_ ? 0 : lane(value(reg), offset, width);
}

void Model::reset() {
  if (!connected_) {
    connected_ = true;
    clocks_ = &part<Clocks>("clocks");
    if (dreq_ >= 0) dma_ = &part<Dma>("dma");
    connect();
    clocks_->attach(*this);
  }
  held_ = false;
  chip_.schedule(*this, kNever);
  for (const Register& r : table_) {
    if (power_on_ || by_pin_ || !is_retained(r.offset)) values_[r.offset / 4] = r.reset;
  }
  warned_.clear();
  for (size_t n = 0; n < irqs_.size(); ++n) set_irq(n, false);
  on_reset();
  power_on_ = by_pin_ = false;
  held_ = reset_bit_ >= 0;
}

void Model::hold_in_reset(bool on) {
  if (on == held_) return;
  before_reset();
  reset();  // at its end too: its time starts then, with the clocks there are by then
  held_ = on;
}

void Model::set_irq(size_t n, bool level) {
  if (n >= irqs_.size()) return;  // the board leaves it unconnected
  const uint32_t mask = bit(static_cast<unsigned>(n));
  if (((irq_levels_ & mask) != 0) == level) return;
  irq_levels_ ^= mask;
  chip_.set_irq(irqs_[n], level);
}

void Model::set_dreq(unsigned n, bool level) {
  if (dma_ != nullptr) dma_->set_request(static_cast<unsigned>(dreq_) + n, level);
}

void Model::warn_once(uint32_t key, std::string text) {
  if (std::ranges::find(warned_, key) != warned_.end()) return;
  warned_.push_back(key);
  chip_.trace("warning", base_ + (key & ~3u), name() + ": " + std::move(text));
}

void Model::state(StateIo& io) {
  io(values_, irq_levels_, held_, power_on_, warned_);
  on_state(io);
}

}  // namespace costar::target::rp2040

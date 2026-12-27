#include "costar/target/nrf/model.hpp"

#include <algorithm>
#include <format>
#include <stdexcept>
#include <utility>

#include "costar/target/nrf/ppi.hpp"

namespace costar::target::nrf {

namespace {

bool is_task(uint32_t offset) { return offset < EVENTS; }
bool is_event(uint32_t offset) { return offset >= EVENTS && offset < SHORTS; }

// One entry for each instance of the registers that come several times.
std::vector<Register> expanded(const Registers& registers) {
  std::vector<Register> all;
  for (const Register& r : registers) {
    for (unsigned n = 0; n < r.count; ++n) {
      const std::string name = r.count == 1 ? r.name : std::format("{}[{}]", r.name, n);
      all.push_back({r.offset + n * r.stride, name, r.reset});
    }
  }
  return all;
}

std::vector<int16_t> index_registers(const std::vector<Register>& table) {
  std::vector<int16_t> index(INTENCLR / 4 + 1, -1);
  for (size_t i = 0; i < table.size(); ++i) {
    const size_t word = table[i].offset / 4;
    if (word >= index.size()) index.resize(word + 1, -1);
    index[word] = static_cast<int16_t>(i);
  }
  return index;
}

uint32_t lane_mask(unsigned width) { return width == 4 ? ~0u : (1u << 8 * width) - 1; }

}  // namespace

Model::Model(Chip& chip, const PeripheralSpec& spec, const Registers& registers, Shorts shorts, uint32_t first)
    : Peripheral(chip, spec.name),
      first_(first),
      base_(spec.base - first),
      table_(expanded(registers)),
      shorts_(std::move(shorts)),
      irq_(spec.irqs.empty() ? std::nullopt : std::optional(spec.irqs[0])),
      params_(std::in_place, spec.params, spec.name) {
  if (spec.irqs.size() > 1) throw std::invalid_argument(spec.name + ": a Nordic peripheral has one interrupt");
  const bool has_events = std::ranges::any_of(table_, [](const Register& r) { return is_event(r.offset); });
  if (!shorts_.empty()) table_.push_back({SHORTS, "SHORTS"});
  // Some peripherals don't document INTEN, but all have it.
  if (has_events) table_.insert(table_.end(), {{INTEN, "INTEN"}, {INTENSET, "INTENSET"}, {INTENCLR, "INTENCLR"}});
  index_ = index_registers(table_);
  values_.resize(index_.size(), 0);
}

void Model::check_parameters() {
  params_->finish();
  params_.reset();
}

// ── Accesses ──────────────────────────────────────────────────────────

uint32_t Model::read(uint32_t offset, unsigned width) {
  offset += first_;
  const uint32_t reg = offset & ~3u;
  if (!has(reg)) {
    if (std::ranges::find(undocumented_, reg) == undocumented_.end()) {
      warn_once(reg, std::format("reads offset 0x{:03x}, where it has no register", offset));
    }
    return 0;
  }
  uint32_t whole = 0;
  if (is_task(reg)) {
    whole = 0;
  } else if (is_event(reg) || reg == SHORTS) {
    whole = reg_(reg);
  } else if (reg == INTEN || reg == INTENSET || reg == INTENCLR) {
    whole = reg_(INTEN);
  } else {
    whole = on_read(reg);
  }
  return whole >> 8 * (offset & 3) & lane_mask(width);
}

void Model::write(uint32_t offset, uint32_t value, unsigned width) {
  offset += first_;
  const uint32_t reg = offset & ~3u;
  if (!has(reg)) {
    if (std::ranges::find(undocumented_, reg) == undocumented_.end()) {
      warn_once(reg | 1, std::format("writes 0x{:x} to offset 0x{:03x}, where it has no register", value, offset));
    }
    return;
  }
  if (width < 4) {
    const unsigned shift = 8 * (offset & 3);
    const uint32_t mask = lane_mask(width) << shift;
    const bool acts_on_ones = is_task(reg) || reg == INTENSET || reg == INTENCLR;
    const uint32_t kept = acts_on_ones ? 0 : this->value(reg) & ~mask;
    value = kept | (value << shift & mask);
  }
  if (is_task(reg)) {
    if ((value & 1) != 0) on_task(reg);
    return;
  }
  if (is_event(reg)) {
    reg_(reg) = value & 1;
  } else if (reg == INTENSET) {
    reg_(INTEN) |= value;
  } else if (reg == INTENCLR) {
    reg_(INTEN) &= ~value;
  } else if (reg == INTEN || reg == SHORTS) {
    reg_(reg) = value;
  } else {
    return on_write(reg, value);
  }
  on_control();
  update_interrupt();
}

std::optional<uint32_t> Model::peek(uint32_t offset, unsigned width) const {
  offset += first_;
  const uint32_t reg = offset & ~3u;
  if (!has(reg)) return std::nullopt;
  uint32_t whole = 0;
  if (reg == INTENSET || reg == INTENCLR) {
    whole = reg_(INTEN);
  } else if (!is_task(reg)) {
    whole = reg <= INTENCLR ? reg_(reg) : value(reg);
  }
  return whole >> 8 * (offset & 3) & lane_mask(width);
}

// Tasks, events, SHORTS and INTEN are plain values.
std::optional<Steady> Model::steady(uint32_t offset, unsigned width) const {
  const uint32_t reg = (offset + first_) & ~3u;
  if (!has(reg)) return std::nullopt;
  const std::optional<Time> until = reg <= INTENCLR ? kNever : steady_until(reg);
  if (!until) return std::nullopt;
  return Steady{*peek(offset, width), *until};
}

// ── Events ────────────────────────────────────────────────────────────

void Model::event(uint32_t event) {
  reg_(event) = 1;
  update_interrupt();
  for (const Short& s : shorts_) {
    if (s.event == event && short_enabled(s.bit)) on_task(s.task);
  }
  if (ppi_ != nullptr && is_routed(event)) ppi_->event(base_ + event);
}

bool Model::is_awaited(uint32_t event) const {
  if (interrupt_enabled(event)) return true;
  const auto starts = [&](const Short& s) { return s.event == event && short_enabled(s.bit); };
  if (std::ranges::any_of(shorts_, starts)) return true;
  return ppi_ != nullptr && is_routed(event) && ppi_->is_connected(base_ + event);
}

void Model::update_interrupt() {
  if (!irq_) return;
  bool level = false;
  for (uint32_t enabled = reg_(INTEN); enabled != 0 && !level; enabled &= enabled - 1) {
    const uint32_t event = EVENTS + 4 * static_cast<uint32_t>(__builtin_ctz(enabled));
    level = reg_(event) != 0;
  }
  if (level == irq_level_) return;
  irq_level_ = level;
  chip_.set_irq(*irq_, level);
}

// ── Life ──────────────────────────────────────────────────────────────

void Model::reset() {
  if (!connected_) {
    connected_ = true;
    ppi_ = part<Ppi>("ppi");
    connect();
  }
  chip_.schedule(*this, kNever);
  for (const Register& r : table_) {
    if (power_on_ || !is_retained(r.offset)) values_[r.offset / 4] = r.reset;
  }
  warned_.clear();
  update_interrupt();
  on_reset();
  power_on_ = false;
}

void Model::warn_once(uint32_t key, std::string text) {
  if (std::ranges::find(warned_, key) != warned_.end()) return;
  warned_.push_back(key);
  chip_.trace("warning", base_ + (key & ~3u), name() + ": " + std::move(text));
}

bool Model::dma_read(uint32_t address, std::span<uint8_t> to) {
  constexpr uint32_t kRam = 0x2000'0000;
  const bool in_ram = to.empty() || address >= kRam;
  if (in_ram && (to.empty() || chip_.dma_read(address, to))) return true;
  unsupported(std::format("EasyDMA reads {} bytes at 0x{:08x}, which is not RAM", to.size(), address));
  return false;
}

bool Model::dma_write(uint32_t address, std::span<const uint8_t> from) {
  if (from.empty() || chip_.dma_write(address, from)) return true;
  unsupported(std::format("EasyDMA writes {} bytes at 0x{:08x}, which is not RAM", from.size(), address));
  return false;
}

void Model::state(StateIo& io) {
  io(values_, irq_level_, power_on_, warned_);
  on_state(io);
}

}  // namespace costar::target::nrf

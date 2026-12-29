#include "costar/target/stub.hpp"

#include <algorithm>
#include <format>
#include <stdexcept>

#include "costar/target/params.hpp"

namespace costar::target {

Stub::Stub(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name) {
  ParamReader params(spec.params, spec.name);
  const std::string others = params.get<std::string>("others", "stop");
  if (others != "stop" && others != "zero") throw std::invalid_argument(spec.name + ": others is \"stop\" or \"zero\"");
  others_are_zero_ = others == "zero";
  params.finish();

  for (const StubRegister& reg : spec.registers) {
    const auto fail = [&](const std::string& why) {
      throw std::invalid_argument(std::format("{}: register {}: {}", spec.name, reg.name, why));
    };
    if (reg.offset % 4 != 0 || reg.offset >= spec.size) fail("its offset must be a multiple of 4 within the peripheral");
    if (index_of(reg.offset) != registers_.size()) fail("another one has its offset");
    const bool counts = reg.after_reads != 0 || reg.after != 0;
    if (reg.after_reads != 0 && reg.after != 0) fail("its bits change after reads or after some time, not both");
    if (((reg.set | reg.clear) != 0) != (counts || !reg.after_write.empty())) {
      fail("set and clear go with after_reads, a time (after_us) or after_write");
    }
    if (reg.set & reg.clear) fail("the same bit is in set and clear");
    size_t starts_with = registers_.size();
    if (!reg.after_write.empty()) {
      starts_with = static_cast<size_t>(std::ranges::find(spec.registers, reg.after_write, &StubRegister::name) - spec.registers.begin());
      if (starts_with == spec.registers.size()) fail("after_write names no register: " + reg.after_write);
    }
    registers_.push_back({.spec = reg, .starts_with = starts_with});
  }
}

size_t Stub::index_of(uint32_t offset) const {
  const auto found = std::ranges::find_if(registers_, [&](const Register& reg) { return reg.spec.offset == (offset & ~3u); });
  return static_cast<size_t>(found - registers_.begin());
}

std::string Stub::register_name(uint32_t offset) const {
  const size_t index = index_of(offset);
  return index == registers_.size() ? "" : registers_[index].spec.name;
}

void Stub::start(Register& reg) {
  reg.changes = (reg.spec.set | reg.spec.clear) != 0;
  reg.value = (reg.value & ~reg.spec.set) | reg.spec.clear;  // as before the change
  reg.reads = 0;
  reg.since = chip_.now();
}

void Stub::reset() {
  for (Register& reg : registers_) {
    reg.value = reg.spec.value;
    reg.changes = false;
    if (reg.spec.after_write.empty() && (reg.spec.set | reg.spec.clear) != 0) start(reg);
  }
}

bool Stub::changed(const Register& reg) const {
  if (!reg.changes) return false;
  return reg.spec.after != 0 ? chip_.now() - reg.since >= reg.spec.after : reg.reads >= reg.spec.after_reads;
}

uint32_t Stub::value_of(const Register& reg) const {
  return changed(reg) ? (reg.value | reg.spec.set) & ~reg.spec.clear : reg.value;
}

void Stub::refuse(const char* does, uint32_t offset) {
  chip_.unsupported(std::format("firmware {} offset 0x{:x} of {}, a stub that doesn't have it (others = \"zero\" lets it go on)",
                                does, offset, name()));
}

uint32_t Stub::read(uint32_t offset, unsigned width) {
  const size_t index = index_of(offset);
  if (index == registers_.size()) {
    if (!others_are_zero_) refuse("reads", offset);
    return 0;
  }
  Register& reg = registers_[index];
  if (changed(reg)) {  // for good: a later write to its other bits keeps it
    reg.value = value_of(reg);
    reg.changes = false;
  }
  ++reg.reads;
  return reg.value >> 8 * (offset % 4) & mask(width);
}

std::optional<uint32_t> Stub::peek(uint32_t offset, unsigned width) const {
  const size_t index = index_of(offset);
  if (index == registers_.size()) return others_are_zero_ ? std::optional(0u) : std::nullopt;
  return value_of(registers_[index]) >> 8 * (offset % 4) & mask(width);
}

void Stub::write(uint32_t offset, uint32_t value, unsigned width) {
  const size_t index = index_of(offset);
  if (index == registers_.size()) {
    if (!others_are_zero_) refuse("writes", offset);
    return;
  }
  Register& reg = registers_[index];
  const uint32_t bits = reg.spec.writable & mask(width) << 8 * (offset % 4);
  reg.value = (value_of(reg) & ~bits) | (value << 8 * (offset % 4) & bits);
  if (changed(reg)) reg.changes = false;
  for (Register& other : registers_) {
    if (!other.spec.after_write.empty() && other.starts_with == index) start(other);
  }
}

void Stub::state(StateIo& io) {
  for (Register& reg : registers_) io(reg.changes, reg.value, reg.reads, reg.since);
}

std::unique_ptr<Peripheral> make_stub(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Stub>(chip, spec); }

}  // namespace costar::target

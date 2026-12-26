#pragma once

// A tiny chip for tests of everything around the core: a processor with nine
// instructions, a serial port, pins, a timer and a system controller.  Its
// firmware is built here, instruction by instruction, into a real ELF file.

#include <array>
#include <cstdint>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "costar/target/target_cpu.hpp"

namespace toy {

using costar::Frame;
using costar::Time;
namespace target = costar::target;

inline constexpr uint32_t kFlash = 0, kRam = 0x2000'0000, kBackup = 0x3000'0000;
inline constexpr uint32_t kUart = 0x4000'0000, kPins = 0x4000'1000, kTimer = 0x4000'2000, kSystem = 0x4000'3000;

enum class Op : uint8_t { Trap, Li, Lui, Add, AddImm, Load, Store, Bne, Jump, Wfi };

// op, registers a and b, and a 16-bit immediate.  One cycle each.
class Core final : public target::Core {
 public:
  Core(target::Chip& chip, target::Bus& bus) : chip_(chip), bus_(bus) {}

  void reset(uint32_t entry) override { r_ = {}, pc_ = entry, asleep_ = false, lines_ = 0, at_breakpoint_ = false; }
  void run(uint64_t budget) override {
    stopping_ = false;
    while (budget-- > 0 && !stopping_ && !asleep_) {
      if (breakpoints_.contains(pc_) && !std::exchange(at_breakpoint_, !at_breakpoint_)) return;
      at_breakpoint_ = false;
      step();
      ++cycles_;
    }
  }
  void request_stop() override { stopping_ = true; }
  uint64_t cycles() const override { return cycles_; }
  uint64_t idle_cycles() const override { return asleep_ ? UINT64_MAX : 0; }
  void skip(uint64_t count) override { cycles_ += count; }
  void set_irq(unsigned line, bool level) override {
    lines_ = level ? lines_ | 1u << line : lines_ & ~(1u << line);
    if (lines_ != 0) asleep_ = false;
  }
  const std::vector<Register>& registers() const override {
    static const std::vector<Register> pc{{"pc", 32}};
    return pc;
  }
  uint64_t read_register(size_t) const override { return pc_; }
  void write_register(size_t, uint64_t value) override { pc_ = static_cast<uint32_t>(value); }
  uint32_t pc() const override { return pc_; }
  void set_breakpoint(uint32_t address, bool on) override {
    if (on) breakpoints_.insert(address);
    else breakpoints_.erase(address);
  }
  bool at_breakpoint() const override { return at_breakpoint_; }
  void state(target::StateIo& io) override { io(r_, pc_, lines_, asleep_, cycles_, at_breakpoint_); }

 private:
  void step() {
    uint32_t word = 0;
    if (!bus_.read(pc_, 4, word)) return chip_.unsupported("no memory to execute");
    const auto op = static_cast<Op>(word >> 24);
    uint32_t& a = r_[word >> 20 & 0xf];
    const uint32_t b = r_[word >> 16 & 0xf];
    const uint32_t imm = word & 0xffff;
    const auto offset = static_cast<uint32_t>(static_cast<int16_t>(imm));
    uint32_t next = pc_ + 4;
    switch (op) {
      case Op::Trap: return chip_.unsupported("a trap instruction");
      case Op::Li: a = imm; break;
      case Op::Lui: a |= imm << 16; break;
      case Op::Add: a += b; break;
      case Op::AddImm: a = b + offset; break;
      case Op::Load:
        if (!bus_.read(b + offset, 4, a)) return chip_.unsupported("a load from nowhere");
        break;
      case Op::Store:
        if (!bus_.write(b + offset, 4, a)) return chip_.unsupported("a store to nowhere");
        break;
      case Op::Bne:
        if (a != b) next = imm * 4;
        break;
      case Op::Jump: next = imm * 4; break;
      case Op::Wfi: asleep_ = lines_ == 0; break;
    }
    pc_ = next;
  }

  target::Chip& chip_;
  target::Bus& bus_;
  std::array<uint32_t, 16> r_{};
  uint32_t pc_ = 0, lines_ = 0;
  bool asleep_ = false, stopping_ = false, at_breakpoint_ = false;
  uint64_t cycles_ = 0;
  std::set<uint32_t> breakpoints_;
};

// +0: send a byte.  +4: take a received byte (0: none).  +8: how many wait.
// Its interrupt line is high while any does.
class Uart final : public target::Peripheral {
 public:
  using Peripheral::Peripheral;
  uint32_t read(uint32_t offset, unsigned) override {
    if (offset == 8) return static_cast<uint32_t>(fifo_.size());
    if (offset != 4 || fifo_.empty()) return 0;
    const uint8_t byte = fifo_.front();
    fifo_.pop_front();
    chip_.set_irq(0, !fifo_.empty());
    return byte;
  }
  void write(uint32_t, uint32_t value, unsigned) override { chip_.send(name(), {static_cast<uint8_t>(value)}); }
  void reset() override { fifo_.clear(); }
  std::vector<costar::DeviceSpec> devices() const override {
    return {{.name = name(), .kind = costar::DeviceKind::Channel}};
  }
  void receive(std::string_view, Frame frame) override {
    fifo_.insert(fifo_.end(), frame.begin(), frame.end());
    chip_.set_irq(0, !fifo_.empty());
  }
  void state(target::StateIo& io) override { io(fifo_); }

 private:
  std::deque<uint8_t> fifo_;
};

// +0: set output register 0.  +4: read input register 1.  +8: read whether it
// changed since the last read; its interrupt line is high while so.
class Pins final : public target::Peripheral {
 public:
  using Peripheral::Peripheral;
  uint32_t read(uint32_t offset, unsigned) override {
    if (offset == 4) return input_;
    chip_.set_irq(1, false);
    return std::exchange(changed_, false);
  }
  void write(uint32_t, uint32_t value, unsigned) override { chip_.set_output(name(), 0, value); }
  std::optional<uint32_t> peek(uint32_t, unsigned) const override { return input_; }
  void reset() override { changed_ = false; }
  std::vector<costar::DeviceSpec> devices() const override {
    return {{.name = name(), .kind = costar::DeviceKind::Registers}};
  }
  void input(std::string_view, uint32_t, uint32_t value) override {
    input_ = value, changed_ = true;
    chip_.set_irq(1, true);
  }
  void state(target::StateIo& io) override { io(input_, changed_); }

 private:
  uint32_t input_ = 0;
  bool changed_ = false;
};

// +0: tick every `value` ns.  +4 (write): acknowledge a tick.  Its interrupt
// line is high from a tick until then.
class Timer final : public target::Peripheral {
 public:
  using Peripheral::Peripheral;
  uint32_t read(uint32_t, unsigned) override { return ticks_; }
  void write(uint32_t offset, uint32_t value, unsigned) override {
    if (offset == 4) return chip_.set_irq(2, false);
    period_ = value;
    next_ = chip_.now() + period_;
    chip_.schedule(*this, next_);
  }
  void reset() override { ticks_ = 0; }
  void on_time() override {
    ++ticks_;
    next_ += period_;
    chip_.schedule(*this, next_);
    chip_.set_irq(2, true);
  }
  void state(target::StateIo& io) override { io(ticks_, period_, next_); }

 private:
  uint32_t ticks_ = 0, period_ = 0;
  Time next_ = 0;
};

// +0: trace `mark`.  +4: the time in ns.  +8: reset the chip.  +12: stop with
// a status.  +16: reset the chip `value` ns later, as a watchdog does.
class System final : public target::Peripheral {
 public:
  using Peripheral::Peripheral;
  uint32_t read(uint32_t, unsigned) override { return static_cast<uint32_t>(chip_.now()); }
  void write(uint32_t offset, uint32_t value, unsigned) override {
    if (offset == 0) chip_.trace("mark", value);
    if (offset == 8) chip_.request_reset();
    if (offset == 12) chip_.stop(static_cast<int>(value));
    if (offset == 16) chip_.schedule(*this, chip_.now() + value);
  }
  void reset() override {}
  void on_time() override { chip_.request_reset(); }
  void state(target::StateIo&) override {}
};

inline const target::Catalog& types() {
  static const target::Catalog all = [] {
    target::Catalog types;
    types.cores["toy"] = [](target::Chip& chip, target::Bus& bus, const target::CoreSpec&) {
      return std::make_unique<Core>(chip, bus);
    };
    const auto add = [&]<class P>(const char* name, std::type_identity<P>) {
      types.peripherals[name] = [](target::Chip& chip, const target::PeripheralSpec& spec) {
        return std::make_unique<P>(chip, spec.name);
      };
    };
    add("toy-uart", std::type_identity<Uart>{});
    add("toy-pins", std::type_identity<Pins>{});
    add("toy-timer", std::type_identity<Timer>{});
    add("toy-system", std::type_identity<System>{});
    return types;
  }();
  return all;
}

inline target::BoardSpec board(uint64_t hz = 100'000'000) {
  return {.name = "toy",
          .core = {.type = "toy", .hz = hz},
          .memories = {{.name = "flash", .base = kFlash, .size = 0x1000, .writable = false, .persistent = true},
                       {.name = "ram", .base = kRam, .size = 0x1000},
                       {.name = "backup", .base = kBackup, .size = 0x400, .persistent = true}},
          .peripherals = {{.type = "toy-uart", .name = "uart", .base = kUart, .size = 0x20},
                          {.type = "toy-pins", .name = "pins", .base = kPins, .size = 0x20},
                          {.type = "toy-timer", .name = "timer", .base = kTimer, .size = 0x20},
                          {.type = "toy-system", .name = "system", .base = kSystem, .size = 0x20}}};
}

inline target::TargetSpec spec(uint64_t hz = 100'000'000) { return {.board = board(hz), .types = &types()}; }

// Firmware, one instruction per call.  Registers are numbers; r0 stays 0.
class Program {
 public:
  Program& label(const std::string& name) {
    labels_[name] = static_cast<uint32_t>(code_.size() * 4);
    return *this;
  }
  // A variable in RAM, by name, for the symbol table.
  Program& variable(const std::string& name, uint32_t address, uint32_t size = 4) {
    variables_.push_back({name, {address, size}});
    return *this;
  }
  Program& li(unsigned a, uint32_t value) {
    emit(Op::Li, a, 0, value & 0xffff);
    return value > 0xffff ? emit(Op::Lui, a, 0, value >> 16) : *this;
  }
  Program& add(unsigned a, unsigned b) { return emit(Op::Add, a, b, 0); }
  Program& addi(unsigned a, unsigned b, int value) { return emit(Op::AddImm, a, b, static_cast<uint16_t>(value)); }
  Program& load(unsigned a, unsigned base, int offset = 0) { return emit(Op::Load, a, base, static_cast<uint16_t>(offset)); }
  Program& store(unsigned a, unsigned base, int offset = 0) { return emit(Op::Store, a, base, static_cast<uint16_t>(offset)); }
  Program& bne(unsigned a, unsigned b, const std::string& to) { return branch(Op::Bne, a, b, to); }
  Program& jump(const std::string& to) { return branch(Op::Jump, 0, 0, to); }
  Program& wfi() { return emit(Op::Wfi, 0, 0, 0); }
  Program& trap() { return emit(Op::Trap, 0, 0, 0); }

  uint32_t address(const std::string& label) const { return labels_.at(label); }

  // Write it as an ELF file in this process's own directory.
  std::filesystem::path write(const std::string& name) const {
    static const std::filesystem::path dir = [] {
      std::filesystem::path pattern;
      do {
        pattern = std::filesystem::temp_directory_path() / ("costar-toy-" + std::to_string(std::random_device{}()));
      } while (!std::filesystem::create_directory(pattern));
      static const struct Remove {
        std::filesystem::path dir;
        ~Remove() { std::filesystem::remove_all(dir); }
      } remove{pattern};
      return remove.dir;
    }();
    const std::vector<uint8_t> file = elf();
    const std::filesystem::path path = dir / (name + ".elf");
    std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(file.data()), static_cast<std::streamsize>(file.size()));
    return path;
  }

 private:
  Program& emit(Op op, unsigned a, unsigned b, uint32_t imm) {
    code_.push_back(static_cast<uint32_t>(op) << 24 | a << 20 | b << 16 | imm);
    return *this;
  }
  Program& branch(Op op, unsigned a, unsigned b, const std::string& to) {
    branches_.push_back({code_.size(), to});
    return emit(op, a, b, 0);
  }

  std::vector<uint8_t> elf() const {
    std::vector<uint32_t> code = code_;
    for (const auto& [at, to] : branches_) code[at] |= labels_.at(to) / 4;
    std::string names(1, '\0');
    std::vector<uint32_t> symbols(4, 0);  // the null symbol
    const auto add = [&](const std::string& name, uint32_t address, uint32_t size, uint32_t info) {
      symbols.insert(symbols.end(), {static_cast<uint32_t>(names.size()), address, size, info | 1u << 16});
      names += name + '\0';
    };
    for (const auto& [name, address] : labels_) add(name, address, 4, 0x12);
    for (const auto& [name, where] : variables_) add(name, where.first, where.second, 0x11);

    std::vector<uint8_t> file(0x200);
    const auto put = [&](size_t at, uint32_t value, unsigned width) { std::memcpy(&file[at], &value, width); };
    const auto append = [&](const void* data, size_t size) {
      const size_t at = file.size();
      file.resize(at + (size + 3) / 4 * 4);
      if (size != 0) std::memcpy(&file[at], data, size);
      return static_cast<uint32_t>(at);
    };
    const auto code_size = static_cast<uint32_t>(code.size() * 4);
    const auto symbols_size = static_cast<uint32_t>(symbols.size() * 4);
    const uint32_t code_at = append(code.data(), code_size);
    const uint32_t symbols_at = append(symbols.data(), symbols_size);
    const uint32_t names_at = append(names.data(), names.size());
    std::memcpy(file.data(), "\x7f" "ELF\1\1\1", 7);
    put(16, 2, 2), put(18, 40, 2), put(24, kFlash, 4);
    put(28, 0x40, 4), put(42, 32, 2), put(44, 1, 2);
    put(32, 0x80, 4), put(46, 40, 2), put(48, 3, 2);
    put(0x40, 1, 4), put(0x44, code_at, 4), put(0x48, kFlash, 4), put(0x4c, kFlash, 4), put(0x50, code_size, 4);
    put(0x54, code_size, 4), put(0x58, 5, 4);
    put(0xa8 + 4, 2, 4), put(0xa8 + 16, symbols_at, 4), put(0xa8 + 20, symbols_size, 4), put(0xa8 + 24, 2, 4);
    put(0xd0 + 4, 3, 4), put(0xd0 + 16, names_at, 4), put(0xd0 + 20, static_cast<uint32_t>(names.size()), 4);
    return file;
  }

  std::vector<uint32_t> code_;
  std::map<std::string, uint32_t> labels_;
  std::vector<std::pair<std::string, std::pair<uint32_t, uint32_t>>> variables_;
  std::vector<std::pair<size_t, std::string>> branches_;
};

// Put the peripherals' addresses in r10 (uart), r11 (pins), r12 (timer) and
// r13 (system).
inline Program program() {
  return Program().label("start").li(10, kUart).li(11, kPins).li(12, kTimer).li(13, kSystem);
}

// Sends 1, then answers every byte with the next one, tracing what it gets.
inline Program echo(bool starts) {
  Program p = program();
  if (starts) p.li(1, 1).store(1, 10);
  return p.label("wait").wfi().label("next").load(1, 10, 4).store(1, 13).addi(1, 1, 1).store(1, 10)
      .load(2, 10, 8).bne(2, 0, "next").jump("wait");
}

// Counts in RAM (`count`) forever, tracing every 100th round: a CPU that never
// sleeps.
inline Program counter() {
  return program().variable("count", kRam).li(9, kRam).li(3, 0).li(4, 100)
      .label("round").addi(3, 3, 1).load(1, 9).label("add").addi(1, 1, 1).store(1, 9).bne(3, 4, "round")
      .store(1, 13).li(3, 0).jump("round");
}

// Every `period` ns: sends its tick count and sets its pin to it.  Anything
// else that wakes it (a frame, its input pin) makes it do so once more.
inline Program ticker(uint32_t period) {
  return program().li(1, period).store(1, 12)
      .label("wait").wfi().store(0, 12, 4).load(3, 11, 8).load(3, 10, 4).load(2, 12).store(2, 11).store(2, 10).store(2, 13).jump("wait");
}

}  // namespace toy

#pragma once

// A chip from boards/, driven by a test instead of by firmware: the test makes
// the bus accesses, by register names, and says how much time passes.
#include <doctest/doctest.h>

#include <format>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "costar/target/board_file.hpp"
#include "costar/target/nrf/model.hpp"
#include "costar/target/rp2040/model.hpp"
#include "costar/target/stm32/model.hpp"
#include "costar/target/system.hpp"

namespace costar::target {

// A core that sleeps forever, and remembers its interrupt lines.
struct SleepingCore : Core {
  uint64_t count = 0;
  std::set<unsigned> lines;
  std::map<unsigned, unsigned> edges;  // times each line went high

  void reset(uint32_t) override {}
  void run(uint64_t budget) override { count += budget; }
  void request_stop() override {}
  uint64_t cycles() const override { return count; }
  uint64_t idle_cycles() const override { return UINT64_MAX; }
  void skip(uint64_t n) override { count += n; }
  void set_irq(unsigned line, bool level) override {
    if (level) edges[line] += lines.insert(line).second; else lines.erase(line);
  }
  const std::vector<Register>& registers() const override {
    static const std::vector<Register> none;
    return none;
  }
  uint64_t read_register(size_t) const override { return 0; }
  void write_register(size_t, uint64_t) override {}
  uint32_t pc() const override { return 0; }
  void set_breakpoint(uint32_t, bool) override {}
  bool at_breakpoint() const override { return false; }
  void state(StateIo& io) override { io(count); }
};

inline BoardSpec shipped_board(const std::string& name) { return load_board(COSTAR_BOARDS_DIR "/" + name + ".toml"); }

class TestBoard : private Outside {
 public:
  struct Sent {
    Time at;
    Frame frame;
  };
  using Change = std::function<void(BoardSpec&)>;

  explicit TestBoard(const std::string& name = "stm32f4_disco", const Change& change = {})
      : spec_(changed(shipped_board(name), change)), system_(spec_, ElfImage{}, *this, 0, types()) {}

  System& system() { return system_; }
  SleepingCore& core() { return dynamic_cast<SleepingCore&>(system_.core()); }

  // ── Firmware's side ─────────────────────────────────────────────────
  // "usart2.CR1"
  uint32_t address(const std::string& reg) {
    const size_t dot = reg.find('.');
    const std::string name = reg.substr(0, dot);
    for (const PeripheralSpec& part : spec_.peripherals) {
      if (part.name != name) continue;
      const std::string wanted = reg.substr(dot + 1);
      if (const auto* model = dynamic_cast<stm32::Model*>(system_.find(name))) {
        for (const stm32::Register& r : model->registers()) {
          if (r.name == wanted) return part.base + r.offset;
        }
      }
      if (const auto* model = dynamic_cast<nrf::Model*>(system_.find(name))) {
        for (const nrf::Register& r : model->registers()) {
          if (r.name == wanted) return model->base() + r.offset;
        }
      }
      if (const auto* model = dynamic_cast<rp2040::Model*>(system_.find(name))) {
        for (const rp2040::Register& r : model->registers()) {
          if (r.name == wanted) return part.base + r.offset;
        }
      }
    }
    throw std::invalid_argument("no register " + reg);
  }
  uint32_t read(uint32_t address, unsigned width = 4) {
    uint32_t value = 0;
    REQUIRE(system_.bus().read(address, width, value));
    return value;
  }
  void write(uint32_t address, uint32_t value, unsigned width = 4) { REQUIRE(system_.bus().write(address, width, value)); }
  uint32_t read(const std::string& reg, unsigned width = 4) { return read(address(reg), width); }
  void write(const std::string& reg, uint32_t value, unsigned width = 4) { write(address(reg), value, width); }
  void set(const std::string& reg, uint32_t bits) { write(reg, read(reg) | bits); }
  void clear(const std::string& reg, uint32_t bits) { write(reg, read(reg) & ~bits); }
  // Without a read's side effects.
  uint32_t peek(const std::string& reg) {
    const uint32_t at = address(reg);
    const std::string name = reg.substr(0, reg.find('.'));
    for (const PeripheralSpec& part : spec_.peripherals) {
      if (part.name == name) return system_.find(name)->peek(at - part.base, 4).value();
    }
    return 0;
  }

  bool irq(unsigned line, unsigned core = 0) { return dynamic_cast<SleepingCore&>(system_.core(core)).lines.contains(line); }
  unsigned irq_edges(unsigned line) { return core().edges[line]; }

  // Switch on the bus clocks of these parts.
  void clock(std::initializer_list<std::string> parts) {
    for (const std::string& name : parts) {
      const stm32::Gate& gate = dynamic_cast<stm32::Model&>(*system_.find(name)).clock_gate();
      static const std::map<stm32::Gate::Bus, std::string> kRegisters{{stm32::Gate::Bus::Ahb1, "rcc.AHB1ENR"},
                                                                      {stm32::Gate::Bus::Ahb2, "rcc.AHB2ENR"},
                                                                      {stm32::Gate::Bus::Ahb3, "rcc.AHB3ENR"},
                                                                      {stm32::Gate::Bus::Apb1, "rcc.APB1ENR"},
                                                                      {stm32::Gate::Bus::Apb2, "rcc.APB2ENR"}};
      set(kRegisters.at(gate.bus), 1u << gate.bit);
    }
  }

  // ── Time ────────────────────────────────────────────────────────────
  Time now() { return system_.now(); }
  void run_until(Time at) {
    while (!system_.stopped() && system_.now() < at) system_.run(at);
    if (!system_.stopped()) system_.run(at);
  }
  void run_ns(Time time) { run_until(system_.now() + time); }
  void run_us(Time time) { run_ns(time * 1'000); }
  void run_ms(Time time) { run_ns(time * 1'000'000); }
  // Until the masked register has this value; how long it took.
  Time wait(const std::string& reg, uint32_t mask, uint32_t value, Time timeout_us = 1'000'000, Time step_ns = 100) {
    const Time start = now();
    while ((read(reg) & mask) != value) {
      REQUIRE_MESSAGE(now() - start < timeout_us * 1'000, reg << " never became as expected: it is " << read(reg));
      run_ns(step_ns);
    }
    return now() - start;
  }

  // ── The outside ─────────────────────────────────────────────────────
  void receive(const std::string& device, Frame frame, uint32_t flags = 0) { system_.receive(device, std::move(frame), flags); }
  void input(const std::string& device, uint32_t reg, uint32_t value) { system_.input(device, reg, value); }
  std::vector<Sent>& sent(const std::string& device) { return sent_[device]; }
  // What each of them says about the line (costar_uart.h).
  const std::vector<uint32_t>& sent_flags(const std::string& device) { return sent_flags_[device]; }
  // The bytes of every frame sent on a device so far.
  Frame bytes(const std::string& device) {
    Frame all;
    for (const Sent& s : sent_[device]) all.insert(all.end(), s.frame.begin(), s.frame.end());
    return all;
  }
  uint32_t medium = 0;  // what its channels are on
  uint32_t output(const std::string& device, uint32_t reg) { return outputs_[{device, reg}]; }
  // Called with each frame as it is sent; what it returns is received after
  // `latency` ns.
  void answer(const std::string& device, std::function<std::vector<Frame>(const Frame&)> with) { answers_[device] = std::move(with); }

  // Traces since the last call, as "label: text".
  std::vector<std::string> take_traces() { return std::exchange(traces_, {}); }
  // The outputs that changed since the last call and the traces, each with its time.
  std::vector<std::string> take_events() { return std::exchange(events_, {}); }
  // How many `warning`s hold this text.
  int warnings(std::string_view text = "") {
    int found = 0;
    for (const std::string& line : traces_) found += line.starts_with("warning: ") && line.find(text) != std::string::npos;
    return found;
  }
  bool unsupported(std::string_view text) {
    for (const std::string& line : traces_) {
      if (line.starts_with("unsupported: ") && line.find(text) != std::string::npos) return system_.stopped();
    }
    return false;
  }

 private:
  static BoardSpec changed(BoardSpec board, const Change& change) {
    if (change) change(board);
    return board;
  }
  static const Catalog& types() {
    static const Catalog all = [] {
      Catalog types = catalog();
      for (const char* core : {"cortex-m0plus", "cortex-m4", "rv32", "rv32imac"}) {
        types.cores[core] = [](Chip&, Bus&, const CoreSpec&) { return std::make_unique<SleepingCore>(); };
      }
      return types;
    }();
    return all;
  }

  void send(Time at, std::string_view device, Frame frame) override { send_flagged(at, device, std::move(frame), 0); }
  void send_flagged(Time at, std::string_view device, Frame frame, uint32_t flags) override {
    const std::string name(device);
    sent_[name].push_back({at, frame});
    sent_flags_[name].push_back(flags);
    if (const auto it = answers_.find(name); it != answers_.end()) {
      for (Frame& reply : it->second(frame)) system_.receive(name, std::move(reply));
    }
  }
  uint32_t medium_of(std::string_view) const override { return medium; }
  void set_output(Time at, std::string_view device, uint32_t reg, uint32_t value) override {
    events_.push_back(std::format("{} {}.{}={}", at, device, reg, value));
    outputs_[{std::string(device), reg}] = value;
  }
  void trace(Time at, std::string_view label, uint32_t, std::string text) override {
    events_.push_back(std::format("{} {}: {}", at, label, text));
    traces_.push_back(std::format("{}: {}", label, text));
  }
  void log(Time, std::string_view) override {}

  BoardSpec spec_;
  std::map<std::string, std::vector<Sent>> sent_;
  std::map<std::string, std::vector<uint32_t>> sent_flags_;
  std::map<std::pair<std::string, uint32_t>, uint32_t> outputs_;
  std::map<std::string, std::function<std::vector<Frame>(const Frame&)>> answers_;
  std::vector<std::string> traces_, events_;
  System system_;
};

inline PeripheralSpec& part_of(BoardSpec& board, const std::string& name) {
  for (PeripheralSpec& part : board.peripherals) {
    if (part.name == name) return part;
  }
  throw std::invalid_argument("no part " + name);
}

// The clocks of the F407 at 168 MHz from an 8 MHz crystal: 42 MHz on APB1,
// 84 MHz on APB2, twice that for the timers, 48 MHz for USB, SDIO and RNG.
inline void run_at_168_mhz(TestBoard& board) {
  board.set("rcc.CR", 1u << 16);  // HSEON
  board.wait("rcc.CR", 1u << 17, 1u << 17);
  board.write("rcc.PLLCFGR", 8 | 336u << 6 | 0u << 16 | 1u << 22 | 7u << 24);
  board.set("rcc.CR", 1u << 24);  // PLLON
  board.wait("rcc.CR", 1u << 25, 1u << 25);
  board.write("flash.ACR", 0x705);
  board.write("rcc.CFGR", 5u << 10 | 4u << 13);
  board.set("rcc.CFGR", 2);
  board.wait("rcc.CFGR", 0xC, 0x8);
}

}  // namespace costar::target

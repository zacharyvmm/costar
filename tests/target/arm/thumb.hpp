#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "arm/boards.hpp"

// Small programs written in the tests that run them, and the board they run on.
namespace costar::target {

// Thumb code, one call per instruction.
struct Code {
  std::vector<uint16_t> halfwords;

  Code& raw(std::initializer_list<uint16_t> more) {
    halfwords.insert(halfwords.end(), more);
    return *this;
  }
  Code& then(const Code& more) {
    halfwords.insert(halfwords.end(), more.halfwords.begin(), more.halfwords.end());
    return *this;
  }
  // Two instructions, MOVW and MOVT: not for the Armv6-M cores.
  Code& set(unsigned rd, uint32_t value) {
    const auto half = [&](uint32_t opcode, uint32_t imm) {
      halfwords.push_back(static_cast<uint16_t>(opcode | (imm >> 11 & 1) << 10 | imm >> 12));
      halfwords.push_back(static_cast<uint16_t>((imm >> 8 & 7) << 12 | rd << 8 | (imm & 0xFF)));
    };
    half(0xF240, value & 0xFFFF);
    half(0xF2C0, value >> 16);
    return *this;
  }
  Code& load(unsigned rt, unsigned rn, unsigned offset = 0) { return raw({half(0x6800 | offset / 4 << 6 | rn << 3 | rt)}); }
  Code& store(unsigned rt, unsigned rn, unsigned offset = 0) { return raw({half(0x6000 | offset / 4 << 6 | rn << 3 | rt)}); }
  // Five instructions; uses r0 and r1.
  Code& poke(uint32_t address, uint32_t value) { return set(0, value).set(1, address).store(0, 1); }
  Code& ipsr(unsigned rd) { return raw({0xF3EF, half(0x8005 | rd << 8)}); }
  Code& nops(unsigned count) {
    halfwords.insert(halfwords.end(), count, 0xBF00);
    return *this;
  }
  Code& enable_interrupts() { return raw({0xB662}); }
  Code& disable_interrupts() { return raw({0xB672}); }
  Code& wait_for_interrupt() { return raw({0xBF30}); }
  Code& stay() { return raw({0xE7FE}); }          // B .
  Code& back(unsigned halfwords_up) { return raw({half(0xE000 | ((0x800 - halfwords_up - 2) & 0x7FF))}); }
  Code& give_back() { return raw({0x4770}); }     // BX LR
  // Semihosting's SYS_EXIT; r0 and r1.
  Code& finish() { return set(1, 0x20026).raw({0x2018, 0xBEAB}); }

 private:
  static uint16_t half(uint32_t value) { return static_cast<uint16_t>(value); }
};

// What a test sees of a program: words it stores at kReport, with the cycle of
// each store; and interrupt lines that it, or the test, moves.
class Probe final : public Peripheral {
 public:
  static constexpr uint32_t kBase = 0x4000'0000;
  static constexpr uint32_t kReport = kBase, kRaise = kBase + 4, kLower = kBase + 8, kPulse = kBase + 12;
  static constexpr uint32_t kRaiseLater = kBase + 16;  // line << 24 | nanoseconds from now
  // As a DMA controller, with the word at the address written there: reads and reports it, or sets it to 0xD0D0D0D0.
  static constexpr uint32_t kDmaRead = kBase + 20, kDmaWrite = kBase + 24;

  struct Report {
    Time at;
    uint32_t value;
    bool operator==(const Report&) const = default;
  };

  using Peripheral::Peripheral;
  uint32_t read(uint32_t, unsigned) override { return static_cast<uint32_t>(reports.size()); }
  void write(uint32_t offset, uint32_t value, unsigned) override {
    switch (kBase + offset) {
      case kReport: reports.push_back({chip_.now(), value}); break;
      case kRaise: chip_.set_irq(value, true); break;
      case kLower: chip_.set_irq(value, false); break;
      case kPulse: chip_.set_irq(value, true), chip_.set_irq(value, false); break;
      case kRaiseLater:
        line_ = value >> 24;
        chip_.schedule(*this, chip_.now() + (value & 0xFF'FFFF));
        break;
      case kDmaRead: {
        std::array<uint8_t, 4> bytes{};
        chip_.dma_read(value, bytes);
        reports.push_back({chip_.now(), uint32_t{bytes[0]} | bytes[1] << 8 | bytes[2] << 16 | uint32_t{bytes[3]} << 24});
        break;
      }
      case kDmaWrite: chip_.dma_write(value, std::array<uint8_t, 4>{0xD0, 0xD0, 0xD0, 0xD0}); break;
      default: break;
    }
  }
  void on_time() override { chip_.set_irq(line_, true); }
  void reset() override { line_ = 0; }
  void state(StateIo& io) override { io(line_); }

  std::vector<Report> reports;

 private:
  uint32_t line_ = 0;
};

// A plain board (1 GHz: a cycle is a nanosecond) with a Probe.
class Machine {
 public:
  static constexpr uint32_t kRam = 0x2000'0000, kStack = kRam + 0x4000;

  explicit Machine(const std::string& core) : board_(plain_board(core)), types_(catalog()) {
    code_base_ = board_.memories.at(0).base;
    board_.core.hz = 1'000'000'000;
    board_.peripherals.push_back({.type = "probe", .name = "probe", .base = Probe::kBase, .size = 0x400});
    types_.peripherals["probe"] = [](Chip& chip, const PeripheralSpec& spec) {
      return std::make_unique<Probe>(chip, spec.name);
    };
    vectors_.resize(16 + 480);
    vectors_[0] = board_.memories.at(1).base + 0x4000;
    at(1, Code().stay());
  }

  BoardSpec& board() { return board_; }
  // The code of exception `number` (1: reset); returns its address.
  uint32_t at(unsigned number, const Code& code) {
    const uint32_t address = code_base_ + next_;
    vectors_[number] = address | 1;
    next_ += 0x400;
    code_[address] = code;
    return address;
  }
  // A handler that reports its exception number, 5 instructions.
  static Code report_number() { return Code().ipsr(0).set(1, Probe::kReport).store(0, 1).give_back(); }

  ElfImage image() const {
    ElfImage image;
    image.machine = ElfImage::kArm;
    image.segments.push_back({code_base_, bytes(vectors_), false});
    for (const auto& [address, code] : code_) image.segments.push_back({address, bytes(code.halfwords), true});
    return image;
  }
  const Catalog& types() const { return types_; }

  System& start() { return start(console); }
  System& start(Outside& outside) {
    system_.emplace(board_, image(), outside, 0, types_);
    return *system_;
  }
  System& system() { return *system_; }
  // Run until `end` cycles since the start, in slices of `slice` (0: whole).
  void run(Time end, Time slice = 0) {
    while (!system_->stopped() && system_->now() < end) {
      system_->run(slice == 0 ? end : std::min(end, system_->now() + slice));
    }
  }
  const std::vector<Probe::Report>& reports() { return dynamic_cast<Probe*>(system_->find("probe"))->reports; }
  std::vector<uint32_t> values() {
    std::vector<uint32_t> values;
    for (const Probe::Report& report : reports()) values.push_back(report.value);
    return values;
  }
  uint32_t word(uint32_t address) { return system_->bus().peek(address, 4).value_or(0xDEAD'0BAD); }

  Console console;

 private:
  template <typename T>
  static std::vector<uint8_t> bytes(const std::vector<T>& items) {
    std::vector<uint8_t> result;
    for (const T item : items) {
      for (size_t n = 0; n < sizeof(T); ++n) result.push_back(static_cast<uint8_t>(item >> (8 * n)));
    }
    return result;
  }

  BoardSpec board_;
  Catalog types_;
  std::vector<uint32_t> vectors_;
  std::map<uint32_t, Code> code_;
  uint32_t code_base_, next_ = 0x1000;  // where, and the next code's offset
  std::optional<System> system_;
};

}  // namespace costar::target

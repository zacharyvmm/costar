#pragma once

// Firmware for a chip from boards/, given as a list of what it does: for tests in which the
// core's own instructions, its sleep and its interrupts matter.
#include <algorithm>
#include <array>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "arm/boards.hpp"
#include "stm32_board.hpp"

namespace costar::target {

// A program walks through lists of steps: main through one, before it sleeps for good, and
// every interrupt through another.  Main can go on in the third, `Later`.
class Guest {
 public:
  enum List : uint32_t { Main, Interrupt, Later };
  static constexpr uint32_t kWords = 0x2000'0200;  // for what is to be seen afterwards

  explicit Guest(const std::string& board, const TestBoard::Change& change = {}) : spec_(shipped_board(board)), names_(board, change) {
    if (change) change(spec_);
  }

  // The steps that follow belong to this list.
  Guest& in(List list) {
    list_ = list;
    return *this;
  }
  Guest& store(uint32_t address, uint32_t value) { return step({1, address, 0, value}); }
  Guest& await(uint32_t address, uint32_t mask, uint32_t value) { return step({2, address, mask, value}); }
  Guest& copy(uint32_t from, uint32_t to) { return step({3, from, 0, to}); }
  Guest& sleep() { return step({4, 0, 0, 0}); }
  // Goes on in `Later` if the masked word has this value.
  Guest& later_if(uint32_t address, uint32_t mask, uint32_t value) { return step({5, address, mask, value}); }
  Guest& add(uint32_t address, uint32_t value) { return step({6, address, 0, value}); }

  Guest& store(const std::string& reg, uint32_t value) { return store(names_.address(reg), value); }
  Guest& await(const std::string& reg, uint32_t mask, uint32_t value) { return await(names_.address(reg), mask, value); }
  Guest& later_if(const std::string& reg, uint32_t mask, uint32_t value) { return later_if(names_.address(reg), mask, value); }
  // Switches on the bus clocks of these parts, and of those named before.
  Guest& clock(std::initializer_list<std::string> parts) {
    names_.clock(parts);
    for (const stm32::Register& r : dynamic_cast<stm32::Model&>(*names_.system().find("rcc")).registers()) {
      const bool enables = r.name.find("ENR") != std::string::npos && r.name.find("SMENR") == std::string::npos;
      if (enables) store("rcc." + r.name, names_.read("rcc." + r.name));
    }
    return *this;
  }
  Guest& enable_irq(unsigned line) { return store(0xE000'E100 + line / 32 * 4, 1u << line % 32); }

  uint32_t address(const std::string& reg) { return names_.address(reg); }
  bool has(const std::string& reg) { return names_.has(reg); }

  // A chip that runs it, from its power-on.
  struct Machine {
    Console outside;
    std::optional<System> system;

    uint32_t word(uint32_t address) { return system->bus().peek(address, 4).value_or(0xDEAD'0BAD); }
    std::vector<uint8_t> run(Time horizon) {
      while (!system->stopped() && system->now() < horizon) system->run(horizon);
      return system->save();
    }
  };
  void start(Machine& machine) const { machine.system.emplace(spec_, image(), machine.outside, 0, catalog()); }

 private:
  using Step = std::array<uint32_t, 4>;

  static constexpr uint32_t kFlash = 0x0800'0000, kCode = kFlash + 0x400, kLists = kFlash + 0x2000, kListSize = 0x1000;

  Guest& step(const Step& step) {
    lists_[list_].push_back(step);
    return *this;
  }

  template <class T>
  static std::vector<uint8_t> bytes_of(const std::vector<T>& items) {
    std::vector<uint8_t> bytes;
    for (const T item : items) {
      for (size_t i = 0; i < sizeof(T); ++i) bytes.push_back(static_cast<uint8_t>(item >> 8 * i));
    }
    return bytes;
  }

  ElfImage image() const {
    // main:   ldr r0, =Main; bl run
    // rest:   wfi; b rest
    // (0x20)  the interrupts: ldr r0, =Interrupt, and on into
    // run:    push {r4, r5, lr}
    // next:   ldmia r0!, {r1-r4}, then by r1, which tells what to do with the masked word at r2:
    //   1 str r4, [r2]         2 wait until it is r4        3 copy it to [r4]
    //   4 dsb; wfi             5 if it is r4, ldr r0, =Later   6 add r4 to it
    //   otherwise pop {r4, r5, pc}
    static const std::vector<uint16_t> kProgram = {
        0x481B, 0xF000, 0xF80E, 0xBF30, 0xE7FD, 0xBF00, 0xBF00, 0xBF00, 0xBF00, 0xBF00, 0xBF00, 0xBF00, 0xBF00, 0xBF00, 0xBF00, 0xBF00,
        0x4814, 0xB530, 0xC81E, 0x2901, 0xD00A, 0x2902, 0xD00A, 0x2903, 0xD00D, 0x2904, 0xD00E, 0x2905, 0xD010, 0x2906, 0xD014, 0xBD30,
        0x6014, 0xE7EF, 0x6815, 0x401D, 0x42A5, 0xD1FB, 0xE7EA, 0x6815, 0x6025, 0xE7E7, 0xF3BF, 0x8F4F, 0xBF30, 0xE7E3,
        0x6815, 0x401D, 0x42A5, 0xD1DF, 0x4804, 0xE7DD, 0x6815, 0x192D, 0x6015, 0xE7D9};
    ElfImage image;
    image.machine = ElfImage::kArm;
    std::vector<uint32_t> vectors(16 + 110, kCode + 0x21);
    vectors[0] = 0x2000'1000;
    vectors[1] = kCode + 1;
    image.segments.push_back({kFlash, bytes_of(vectors), false});
    std::vector<uint8_t> code = bytes_of(kProgram);
    const std::vector<uint8_t> addresses = bytes_of(std::vector<uint32_t>{kLists, kLists + kListSize, kLists + 2 * kListSize});
    code.insert(code.end(), addresses.begin(), addresses.end());
    image.segments.push_back({kCode, code, true});
    for (size_t i = 0; i < lists_.size(); ++i) {
      std::vector<uint32_t> words;
      for (const Step& step : lists_[i]) words.insert(words.end(), step.begin(), step.end());
      words.insert(words.end(), 4, 0);
      image.segments.push_back({kLists + static_cast<uint32_t>(i) * kListSize, bytes_of(words), false});
    }
    return image;
  }

  BoardSpec spec_;
  TestBoard names_;  // only asked where the registers are
  std::array<std::vector<Step>, 3> lists_;
  List list_ = Main;
};

// The chip after `horizon`, which has to be the same in one run, in slices that end at every
// deadline while the core sleeps, and after a snapshot, at the first of those and at some
// times in between, is restored in a chip that was somewhere else.
inline void run_every_way(const Guest& guest, Guest::Machine& whole, Time horizon) {
  guest.start(whole);
  const std::vector<uint8_t> expected = whole.run(horizon);
  INFO(whole.outside.problem);
  REQUIRE_FALSE(whole.system->stopped());

  Guest::Machine sliced;
  guest.start(sliced);
  System& system = *sliced.system;
  std::vector<std::vector<uint8_t>> snapshots;
  unsigned sleeps = 0;
  constexpr unsigned kSnapshots = 16;
  Time planned = horizon / 7;
  while (system.now() < horizon) {
    const Time next = system.next_event();
    const bool asleep = next > system.now();
    system.run(std::min(horizon, asleep ? next : system.now() + 700));
    const bool is_planned = system.now() >= planned;
    if (is_planned) planned += horizon / 7;
    if (is_planned || (asleep && sleeps++ < kSnapshots)) snapshots.push_back(system.save());
  }
  CHECK(difference(expected, system.save()) == "");

  CHECK(snapshots.size() > 2);
  for (const std::vector<uint8_t>& snapshot : snapshots) {
    Guest::Machine other;
    guest.start(other);
    other.run(horizon / 3);
    other.system->restore(snapshot);
    REQUIRE(difference(expected, other.run(horizon)) == "");
  }
}

}  // namespace costar::target

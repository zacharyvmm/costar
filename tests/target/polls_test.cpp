// Random firmware that waits for the shipped chips' own parts: loops that are skipped
// have to see DMA, converters, timers, serial parts and CAN come as far as loops that aren't.
#include <doctest/doctest.h>

#include <algorithm>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "arm/thumb.hpp"
#include "costar/target/board_file.hpp"
#include "fakes.hpp"
#include "translate.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kProbe = 0x5080'0000;

uint16_t half(uint32_t value) { return static_cast<uint16_t>(value); }

// Something to wait for: the loop goes round while `test`, which has the register in
// r0, sets the flags for `condition`.
struct Poll {
  uint32_t address;
  Code test;
  uint32_t condition;
};
constexpr uint32_t kEqual = 0, kNotEqual = 1, kBelow = 3, kNegative = 4, kPositive = 5, kAbove = 8;

// While bit n is set, or clear.
Poll while_bit(uint32_t address, uint32_t n, bool set) {
  return {address, Code().raw({half((31 - n) << 6 | 1)}), set ? kNegative : kPositive};  // LSLS r1, r0, #31 - n
}

class Polls {
 public:
  // `most`: the turns a loop goes round if what it waits for never comes.
  explicit Polls(uint32_t seed, uint32_t most = 20'000) : random_(seed), most_(most) {}
  uint32_t below(uint32_t end) { return static_cast<uint32_t>(random_() % end); }

  // r4: what is polled.  r5: RAM of its own.  r6: how often it is, at most.  r7: the probe.
  Code wait_for(const Poll& poll) {
    Code code;
    code.set(4, poll.address).set(6, below(5) == 0 ? 1 + below(300) : most_);
    const size_t top = code.halfwords.size();
    const uint32_t before = below(3), after = below(3);
    for (uint32_t n = 0; n < before; ++n) code.then(other());
    code.load(0, 4).raw({half(0x3E01), half(0xD000 | static_cast<uint32_t>(after + poll.test.halfwords.size()))});  // SUBS r6; BEQ out
    for (uint32_t n = 0; n < after; ++n) code.then(other());
    code.then(poll.test);
    const auto up = static_cast<uint32_t>(code.halfwords.size() - top) + 2;
    code.raw({half(0xD000 | poll.condition << 8 | ((0u - up) & 0xFF))});
    return code.store(0, 7).store(6, 7).store(3, 7);
  }

 private:
  // One instruction that leaves r0 alone.
  Code other() {
    switch (below(5)) {
      case 0: return Code().raw({0x3301});       // ADDS r3, #1
      case 1: return Code().raw({0xBF00});       // NOP
      case 2: return Code().load(2, 5, 4);
      case 3: return Code().store(3, 5, 8);
      default: return Code().raw({0x18D2});      // ADDS r2, r2, r3
    }
  }
  std::mt19937 random_;
  uint32_t most_;
};

struct Firmware {
  BoardSpec board;
  ElfImage image;
  Catalog types = catalog();

  explicit Firmware(const std::string& name) : board(load_board(COSTAR_BOARDS_DIR "/" + name + ".toml")) {
    board.peripherals.push_back({.type = "probe", .name = "probe", .base = kProbe, .size = 0x400});
    types.peripherals["probe"] = [](Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Probe>(chip, spec.name); };
    image.machine = ElfImage::kArm;
  }
  template <class T>
  void put(uint32_t address, const std::vector<T>& items, bool code) {
    std::vector<uint8_t> bytes;
    for (const T item : items) {
      for (size_t n = 0; n < sizeof(T); ++n) bytes.push_back(static_cast<uint8_t>(item >> 8 * n));
    }
    image.segments.push_back({address, bytes, code});
  }
  void put(uint32_t address, const Code& code) {
    put(address, code.halfwords, true);
    image = with_functions(std::move(image), {address});
  }
};

struct Seen {
  std::vector<Probe::Report> reports;
  std::vector<uint8_t> state;
  std::vector<std::string> events;  // warnings, frames and what pins do
  uint64_t skipped = 0;
};

Seen run(const Firmware& firmware, bool skips, bool translated, Time slice, Time end) {
  Recorder out;
  System system(firmware.board, firmware.image, out, 0, firmware.types);
  if (translated) system.use(translation_of(system));
  for (size_t core = 0; core < system.cores(); ++core) system.core(core).skip_loops(skips);
  while (!system.stopped() && system.now() < end) system.run(std::min(end, system.now() + slice));
  CHECK_MESSAGE(!system.stopped(), system.failure());
  Seen seen{dynamic_cast<Probe*>(system.find("probe"))->reports, system.save(), std::move(out.events)};
  for (size_t core = 0; core < system.cores(); ++core) seen.skipped += system.core(core).skipped();
  return seen;
}

// Returns the cycles that were skipped.
uint64_t check(const Firmware& firmware, Time end, size_t reports, bool translates) {
  const Seen every_turn = run(firmware, false, false, end, end);
  CHECK(every_turn.reports.size() >= reports);
  CHECK(every_turn.skipped == 0);
  uint64_t skipped = 0;
  for (const bool translated : {false, true}) {
    for (const Time slice : {end, Time{7'919}}) {
      if (translated && !(translates && can_translate())) continue;
      CAPTURE(translated);
      CAPTURE(slice);
      const Seen seen = run(firmware, true, translated, slice, end);
      const auto [one, other] = std::ranges::mismatch(every_turn.reports, seen.reports);
      if (one != every_turn.reports.end() && other != seen.reports.end()) {
        FAIL("report ", one - every_turn.reports.begin(), ": ", other->value, " at ", other->at, " ns, instead of ", one->value, " at ",
             one->at, " ns");
      }
      REQUIRE(seen.reports == every_turn.reports);
      REQUIRE(seen.state == every_turn.state);
      REQUIRE(seen.events == every_turn.events);
      skipped += seen.skipped;
    }
  }
  return skipped;
}

// ── The RP2040 ────────────────────────────────────────────────────────

constexpr uint32_t kDma = 0x5000'0000, kSio = 0xD000'0000, kFrom = 0x2000'1000, kTo = 0x2000'3000;
constexpr uint32_t kAlias = 0x0100'0000;  // the same RAM once more

// One copy or more, and loops that wait for how far they have come.
Code copies(Polls& polls, unsigned rounds) {
  Code code;
  for (unsigned round = 0; round < rounds; ++round) {
    const uint32_t channel = polls.below(3), at = kDma + 0x40 * channel;
    const uint32_t size = polls.below(3), count = 1 + polls.below(polls.below(2) == 0 ? 20 : 400);
    const bool paced = polls.below(4) == 0, chained = polls.below(4) == 0;
    uint32_t from = kFrom + 4 * polls.below(64), to = kTo + 4 * polls.below(64);
    const uint32_t kind = polls.below(8), where = polls.below(32);
    if (kind == 0) to = from + 4 * (where % 8);        // onto itself
    if (kind == 1) to = 0x2000'00C0 + 4 * where;       // over what the loops use
    if (polls.below(3) == 0) from += polls.below(4);   // the low bits don't count, but are kept
    if (polls.below(3) == 0) to += polls.below(4);
    if (polls.below(4) == 0) from += kAlias;
    if (polls.below(4) == 0) to += kAlias;
    const uint32_t control = 1 | size << 2 | 1 << 4 | 1 << 5 | (chained ? 3 : channel) << 11 | (paced ? 59u : 63u) << 15;
    code.poke(kDma + 0x420, 1 << 16 | (2 + polls.below(30)));  // TIMER0
    if (chained) {
      code.poke(kDma + 0xC0, kFrom).poke(kDma + 0xC4, kTo + 0x1000).poke(kDma + 0xC8, 1 + polls.below(40));
      code.poke(kDma + 0xD0, 1 | 2 << 2 | 1 << 4 | 1 << 5 | 3 << 11 | 63 << 15);  // AL1_CTRL
    }
    // The last item isn't there yet, whatever the copy before left.
    const uint32_t last = ((to >> size << size) + (count << size) - 1) & ~3u;
    code.poke(last, 0).poke(at, from).poke(at + 4, to).poke(at + 8, count).poke(at + 12, control);
    const uint32_t loops = 1 + polls.below(3);
    for (uint32_t n = 0; n < loops; ++n) {
      const uint32_t left = polls.below(std::min(count, 200u));
      switch (polls.below(7)) {
        case 0: case 1: code.then(polls.wait_for(while_bit(at + 12, 24, true))); break;                             // BUSY
        case 2: code.then(polls.wait_for({at + 8, Code().raw({half(0x2800 | left)}), kAbove})); break;               // TRANS_COUNT
        case 3: code.then(polls.wait_for({at + 8, Code().raw({0x2800}), kNotEqual})); break;
        case 4: code.then(polls.wait_for(while_bit(kDma + 0x400, chained ? 3 : channel, false))); break;            // INTR
        case 5: code.then(polls.wait_for({last, Code().raw({0x2800}), kEqual})); break;                             // what it copies
        default: code.then(polls.wait_for({at + 0x800, Code().raw({half(0x2800 | (1 + polls.below(20)))}), kBelow}));  // DBG_CTDREQ
      }
    }
    code.then(polls.wait_for(while_bit(at + 12, 24, true))).then(polls.wait_for(while_bit(kDma + 0xCC, 24, true)));
    code.poke(kDma + 0x400, 0xFFF);
  }
  return code;
}

Code divisions(Polls& polls, unsigned rounds) {
  Code code;
  for (unsigned round = 0; round < rounds; ++round) {
    const uint32_t dividend = polls.below(100'000), divisor = 1 + polls.below(100);
    code.set(2, dividend).set(3, divisor).set(1, kSio + 0x60).store(2, 1).store(3, 1, 4);
    code.then(polls.wait_for(while_bit(kSio + 0x78, 0, false)));
    code.set(1, kSio + 0x60).load(0, 1, 16).store(0, 7).nops(polls.below(12));
  }
  return code;
}

// Pins that a PIO's program and PWM drive, now and then, and loops that wait for
// them, for their edges in INTR, for the flags of both, and for the ADC.
Code pins(Polls& polls, unsigned rounds) {
  constexpr uint32_t kBank = 0x4001'4000, kPwm = 0x4005'0014, kPio = 0x5020'0000, kIntr = kBank + 0xF0, kSet = 0xE001;
  constexpr uint32_t kAdc = 0x4004'C000, kChannel = kDma + 0x100, kWrap = 25, kSample = 36;  // requests
  constexpr uint32_t kByPwm = 4, kBySio = 5, kByPio = 6;
  const uint32_t high = polls.below(32), low = polls.below(32);
  Code code = Code().poke(kPio + 0x48, 0xE081).poke(kPio + 0x4C, kSet | high << 8);  // SET PINDIRS, 1; SET PINS, 1
  code.poke(kPio + 0x50, (kSet & ~1u) | low << 8).poke(kPio + 0x54, 0xC000);           // SET PINS, 0; IRQ SET 0
  code.poke(kPio + 0xC8, (1 + polls.below(40)) << 16 | polls.below(2) << 15);          // SM0_CLKDIV
  code.poke(kPio + 0xCC, 3 << 12 | 1 << 7).poke(kPio + 0xDC, 1 << 26);                 // round from the second to the fourth
  code.poke(kPwm + 4, 1 << 4 | polls.below(64)).poke(kPwm + 16, 1 + polls.below(300)).poke(kPwm + 12, polls.below(200));  // DIV, TOP, CC
  code.poke(kPio, 1).poke(0x4000'8060, 1 << 11 | 2 << 5).poke(kAdc + 8, 1 | 1 << 3 | 1 << 24);  // CLK_ADC_CTRL: the ROSC; FCS
  for (unsigned round = 0; round < rounds; ++round) {
    if (polls.below(3) == 0) code.poke(kBank + 4, polls.below(4) == 0 ? kBySio : kByPio);  // pin 0
    if (polls.below(4) == 0) code.poke(kBank + 20, polls.below(2) == 0 ? kBySio : kByPwm);  // pin 2
    if (polls.below(3) == 0) code.poke(kPwm, polls.below(4) == 0 ? 0 : 1 | polls.below(4) << 1);  // CSR
    if (polls.below(8) == 0) code.poke(kPio, polls.below(2));
    const uint32_t pin = 2 * polls.below(2), edge = 4 * pin + 2 + polls.below(2);
    const bool level = polls.below(2) == 0;
    switch (polls.below(9)) {
      case 0: case 1: code.then(polls.wait_for(while_bit(kSio + 4, pin, level))); break;  // GPIO_IN
      case 2: case 3:
        if (polls.below(2) == 0) code.poke(kIntr, 1u << edge);
        code.then(polls.wait_for(while_bit(kIntr, edge, false)));
        break;
      case 4: code.poke(kPio + 0x30, 1).then(polls.wait_for(while_bit(kPio + 0x30, 0, false))); break;  // the PIO's IRQ
      case 5: case 6: {  // DMA that PWM or the ADC paces
        const bool samples = polls.below(2) == 0;
        if (samples) code.poke(kAdc, 1 | 1 << 3);  // START_MANY
        code.poke(kChannel, kFrom).poke(kChannel + 4, kTo).poke(kChannel + 8, 1 + polls.below(6));
        code.poke(kChannel + 12, 1 | 2 << 2 | 3 << 4 | 4 << 11 | (samples ? kSample : kWrap) << 15);
        if (polls.below(2) == 0) code.then(polls.wait_for({kChannel + 8, Code().raw({half(0x2800 | polls.below(4))}), kAbove}));
        code.then(polls.wait_for(while_bit(kChannel + 12, 24, true)));
        break;
      }
      case 7:
        code.poke(kAdc, polls.below(2) == 0 ? 1 | 1 << 2 : 1);  // START_ONCE
        code.then(polls.wait_for(while_bit(kAdc, 8, false))).then(polls.wait_for(while_bit(kAdc + 8, 8, polls.below(2) == 0)));
        break;
      default: code.poke(kPwm + 0x90, 2).then(polls.wait_for(while_bit(kPwm + 0x90, 1, false)));        // PWM's INTR
    }
  }
  return code.poke(kPio, 0).poke(kPwm, 0);
}

// Both cores begin at `start`.  Neither goes on for ever.
enum class Waits { ForCopies, ForPins };
Firmware pico(uint32_t seed, bool both, Waits waits = Waits::ForCopies) {
  Firmware firmware("rpi_pico");
  for (CoreSpec* core : {&firmware.board.core, &firmware.board.other_cores.at(0)}) core->type = "cortex-m4";  // for MOVW
  std::erase_if(firmware.board.peripherals, [](const PeripheralSpec& part) { return part.name == "boot"; });  // which has the ROM
  firmware.board.aliases.push_back({.base = 0x2000'0000 + kAlias, .target = 0x2000'0000, .size = 0x42000});
  Polls polls(seed, 600);
  constexpr Time kQuanta[] = {1'000, 1, 20'000};
  firmware.board.quantum = kQuanta[seed % 3];

  constexpr uint32_t kStart = 0x400, kFirst = 0x10000100, kSecond = 0x10010000;
  std::vector<uint32_t> vectors(64);
  vectors[0] = 0x2000'8000;
  vectors[1] = kStart | 1;
  firmware.put(0, vectors, false);
  firmware.put(kStart, Code().set(2, kFirst | 1).set(3, kSecond | 1).set(0, kSio).load(1, 0)
                           .raw({0x2900, 0xD000, 0x4718, 0x4710}));  // CMP r1, #0; BEQ over; BX r3; BX r2

  std::vector<uint32_t> data(600);
  for (uint32_t i = 0; i < data.size(); ++i) data[i] = 0x0101'0101 * (1 + i % 255);
  firmware.put(kFrom, data, false);

  Code first = Code().poke(0x4000'C000, 0).set(7, kProbe).set(5, 0x2000'0100);  // RESETS
  if (waits == Waits::ForPins) first.then(pins(polls, 30));
  for (int part = 0; part < 3 && waits == Waits::ForCopies; ++part) first.then(copies(polls, 3)).then(divisions(polls, 4));
  firmware.put(kFirst, first.wait_for_interrupt().back(1));
  Code second = Code().set(7, kProbe).set(5, 0x2000'0200);
  if (both) second.nops(polls.below(100)).then(divisions(polls, 40));
  firmware.put(kSecond, second.wait_for_interrupt().back(1));
  return firmware;
}

// ── FDCAN ─────────────────────────────────────────────────────────────

// Frames that the controller sends to itself.
Firmware can(uint32_t seed) {
  constexpr uint32_t kRcc = 0x4002'1000, kCan = 0x4000'6400, kRam = 0x4000'A400, kFlash = 0x0800'0000;
  Firmware firmware("nucleo_g474re");
  Polls polls(seed, 3'000);
  std::vector<uint32_t> vectors(128);
  vectors[0] = 0x2000'8000;
  vectors[1] = (kFlash + 0x1000) | 1;
  firmware.put(kFlash, vectors, false);

  Code code = Code().set(7, kProbe).set(5, 0x2000'0100);
  code.poke(kRcc + 0x58, 1u << 25).poke(kRcc + 0x88, 2u << 24);  // APB1ENR1, CCIPR: the bus's clock
  constexpr uint32_t kSet = 0x18, kLoopback = 1 << 5 | 1 << 7;
  code.poke(kCan + kSet, 1).poke(kCan + kSet, 3).poke(kCan + kSet, 3 | kLoopback).poke(kCan + 0x10, 1 << 4);
  code.poke(kCan + 0x1C, 1u << 16 | 11u << 8 | 2).poke(kCan + 0x80, 0);  // NBTP; RXGFC: all into FIFO 0
  for (uint32_t buffer = 0; buffer < 3; ++buffer) {
    const uint32_t element = kRam + 0x278 + 72 * buffer;
    code.poke(element, (0x100 + buffer) << 18).poke(element + 4, polls.below(9) << 16 | 1u << 23).poke(element + 8, 0x1234'5678);
  }
  code.poke(kCan + kSet, kLoopback).then(polls.wait_for(while_bit(kCan + kSet, 0, true)));

  constexpr uint32_t kIr = kCan + 0x50, kFifo = kCan + 0x90, kPending = kCan + 0xC8, kSent = kCan + 0xD4, kEvents = kCan + 0xE4;
  for (int round = 0; round < 12; ++round) {
    const uint32_t frames = 1 + polls.below(7), one = polls.below(3);
    code.poke(kCan + 0xCC, frames);  // TXBAR
    const uint32_t loops = 1 + polls.below(3);
    for (uint32_t n = 0; n < loops; ++n) {
      switch (polls.below(7)) {
        case 0: code.then(polls.wait_for({kPending, Code().raw({0x2800}), kNotEqual})); break;
        case 1: code.then(polls.wait_for(while_bit(kIr, polls.below(8), false))); break;
        case 2: code.then(polls.wait_for(while_bit(kFifo, 25, false))); break;  // an element was lost
        case 3: code.then(polls.wait_for(while_bit(kFifo, 24, false))); break;  // full
        case 4: code.then(polls.wait_for(while_bit(kSent, one, false))); break;
        case 5: code.then(polls.wait_for(while_bit(kEvents, polls.below(2) == 0 ? 25 : 0, false))); break;
        default: code.then(polls.wait_for(while_bit(kCan + 0x44, 3, false)));  // PSR.ACT
      }
    }
    code.then(polls.wait_for({kPending, Code().raw({0x2800}), kNotEqual}));
    if (polls.below(2) == 0) code.poke(kIr, 0xFF'FFFF);
    if (polls.below(3) == 0) code.poke(kFifo + 4, polls.below(3));
    if (polls.below(3) == 0) code.poke(kEvents + 4, polls.below(3));
  }
  firmware.put(kFlash + 0x1000, code.wait_for_interrupt().back(1));
  return firmware;
}

// ── Clocks that stop ──────────────────────────────────────────────────

struct Write {
  uint32_t address, value;
};
// A part of an STM32, by what firmware does with it: gets it ready, sets something
// going in one of several ways, and waits for a bit or a number of a register.
struct Part {
  Write clock;  // RCC's register, and the bit in it
  std::vector<Write> ready;
  std::vector<std::vector<Write>> starts;
  std::vector<Write> bits;     // to wait for
  std::vector<uint32_t> counts;  // go up, or down
};
struct Family {
  std::string board;
  std::vector<Write> ready;
  std::vector<Part> parts;
};

// The newer parts: converters by software and by a timer, also oversampling, DMA behind a
// multiplexer, and serial parts.
Family g474() {
  constexpr uint32_t kRcc = 0x4002'1000, kAdc = 0x5000'0000, kTimer = 0x4000'0400, kLow = 0x4000'7C00, kUart = 0x4000'4400;
  constexpr uint32_t kSpi = 0x4001'3000, kDma1 = 0x4002'0000, kI2c = 0x4000'5400;
  constexpr uint32_t kAdcOn = 1u << 28 | 1;
  Part adc{{kRcc + 0x4C, 1u << 13},
           {{kAdc + 0x308, 1 << 16}, {kAdc + 8, 0}, {kAdc + 8, 1u << 28}, {kAdc + 0x30, 2 | 1 << 6 | 2 << 12 | 3 << 18}, {kAdc + 0x4C, 1 | 4 << 9 | 5 << 15}},
           {{{kAdc + 8, kAdcOn}, {kAdc + 0x0C, 1 << 12}, {kAdc + 8, kAdcOn | 1 << 2}},                         // OVRMOD
            {{kAdc + 8, kAdcOn}, {kAdc + 0x0C, 1 << 12 | 1 << 16}, {kAdc + 8, kAdcOn | 1 << 2}},               // DISCEN
            {{kAdc + 8, kAdcOn}, {kAdc + 0x10, 1 | 2 << 2 | 1 << 5}, {kAdc + 8, kAdcOn | 1 << 2 | 1 << 3}},    // ROVSE, 8 samples
            {{kAdc + 8, kAdcOn}, {kAdc + 0x14, 0x3FFF'FFFF}, {kAdc + 0x0C, 1 << 12 | 1 << 10 | 4 << 5}, {kAdc + 8, kAdcOn | 1 << 2}},  // TIM3's TRGO
            {{kAdc, 0x7FF}, {kAdc + 8, kAdcOn | 1 << 3}},
            {{kAdc + 8, kAdcOn | 1 << 4}}},                                                                      // ADSTP
           {{kAdc, 0}, {kAdc, 1}, {kAdc, 2}, {kAdc, 3}, {kAdc, 5}, {kAdc, 6}, {kAdc + 8, 2}, {kAdc + 8, 3}},
           {kAdc + 0x40, kAdc + 0x80}};
  Part timer{{kRcc + 0x58, 1 << 1},
             {{kTimer + 4, 2 << 4}, {kTimer + 0x28, 3}, {kTimer + 0x2C, 700}, {kTimer + 0x34, 300}, {kTimer + 0x0C, 1 << 8}},  // MMS, UDE
             {{{kTimer, 1}, {kTimer + 0x10, 0}}, {{kTimer, 9}}, {{kTimer, 0x61}, {kTimer + 0x10, 0}}, {{kTimer + 0x14, 1}}},
             {{kTimer + 0x10, 0}, {kTimer + 0x10, 1}, {kTimer, 0}},
             {kTimer + 0x24}};
  Part low{{kRcc + 0x58, 1u << 31},
           {{kLow + 0x0C, 1 << 9}, {kLow + 0x10, 1}, {kLow + 0x18, 400}, {kLow + 0x14, 90}},
           {{{kLow + 0x10, 5}, {kLow + 4, 0x7F}}, {{kLow + 0x10, 3}, {kLow + 4, 0x7F}}},
           {{kLow, 0}, {kLow, 1}},
           {kLow + 0x1C}};
  Part uart{{kRcc + 0x58, 1 << 17},
            {{kUart + 0x0C, 700}, {kUart, 0xD}},
            {{{kUart + 0x28, 0x55}}, {{kUart + 0x28, 0x12}, {kUart + 0x28, 0x34}, {kUart + 0x20, 1 << 6}}, {{kUart + 0x18, 2}}},  // RQR: SBKRQ
            {{kUart + 0x1C, 6}, {kUart + 0x1C, 7}, {kUart + 0x1C, 18}},
            {}};
  Part spi{{kRcc + 0x60, 1 << 12},
           {{kSpi, 0x344 | 5 << 3}},
           {{{kSpi + 0x0C, 0x1234}}, {{kSpi + 0x0C, 1}, {kSpi + 0x0C, 2}, {kSpi + 0x0C, 3}}},
           {{kSpi + 8, 0}, {kSpi + 8, 1}, {kSpi + 8, 7}},
           {}};
  Part dma{{kRcc + 0x48, 1},
           {{0x4002'0800, 65}, {kDma1 + 0x14, 0x2000'3000}},
           {{{kDma1 + 8, 0}, {kDma1 + 4, 0xF}, {kDma1 + 0x10, kTimer + 0x24}, {kDma1 + 0x0C, 12}, {kDma1 + 8, 0xA81}, {kTimer, 1}},  // by TIM3's update
            {{kDma1 + 8, 0}, {kDma1 + 4, 0xF}, {kDma1 + 0x10, 0x2000'1000}, {kDma1 + 0x0C, 60}, {kDma1 + 8, 0x4AC1}}},                // MEM2MEM
           {{kDma1, 1}, {kDma1, 2}},
           {kDma1 + 0x0C}};
  Part i2c{{kRcc + 0x58, 1 << 21},
           {{kI2c + 0x10, 0x1042'0F13}, {kI2c, 1}},
           {{{kI2c + 4, 2u << 16 | 1 << 13 | 0xA0}}, {{kI2c + 0x1C, 0x3F38}}},  // to nobody: NACKF and STOPF
           {{kI2c + 0x18, 4}, {kI2c + 0x18, 5}, {kI2c + 0x18, 15}},
           {}};
  return {"nucleo_g474re", {{kRcc + 0x48, 7}, {kRcc + 0x88, 2u << 28}}, {adc, timer, low, uart, spi, dma, i2c}};
}

// The older ones.
Family f446() {
  constexpr uint32_t kRcc = 0x4002'3800, kAdc = 0x4001'2000, kTimer = 0x4000'0400, kUart = 0x4000'4400, kDma1 = 0x4002'6000;
  constexpr uint32_t kSpi = 0x4001'3000, kI2c = 0x4000'5400;
  Part adc{{kRcc + 0x44, 1 << 8},
           {{kAdc + 4, 1 << 8}, {kAdc + 0x2C, 2 << 20}, {kAdc + 0x34, 1 | 2 << 5 | 3 << 10}, {kAdc + 0x38, 4 << 15}, {kAdc + 8, 1}},
           {{{kAdc, 0}, {kAdc + 8, 1 | 1 << 10 | 1 << 30}},                       // each conversion's end
            {{kAdc, 0}, {kAdc + 8, 1 | 1 << 30}},
            {{kAdc, 0}, {kAdc + 0x10, 0x3FFF'FFFF}, {kAdc + 8, 1 | 1 << 22}},      // JSWSTART
            {{kAdc, 0}, {kAdc + 8, 1 | 1 << 28 | 8 << 24}}},                       // TIM3's TRGO
           {{kAdc, 1}, {kAdc, 2}, {kAdc, 3}, {kAdc, 4}},
           {kAdc + 0x4C, kAdc + 0x3C}};
  Part timer{{kRcc + 0x40, 1 << 1},
             {{kTimer + 4, 2 << 4}, {kTimer + 0x28, 3}, {kTimer + 0x2C, 700}, {kTimer + 0x34, 300}, {kTimer + 0x0C, 1 << 8}},
             {{{kTimer, 1}, {kTimer + 0x10, 0}}, {{kTimer, 9}}, {{kTimer, 0x61}, {kTimer + 0x10, 0}}, {{kTimer + 0x14, 1}}},
             {{kTimer + 0x10, 0}, {kTimer + 0x10, 1}, {kTimer, 0}},
             {kTimer + 0x24}};
  Part uart{{kRcc + 0x40, 1 << 17},
            {{kUart + 8, 100}, {kUart + 0x0C, 0x200C}},
            {{{kUart + 4, 0x55}}, {{kUart, 0}, {kUart + 4, 0x12}, {kUart + 4, 0x34}}, {{kUart + 0x0C, 0x200D}}},  // SBK
            {{kUart, 6}, {kUart, 7}, {kUart + 0x0C, 0}},
            {}};
  Part spi{{kRcc + 0x44, 1 << 12},
           {{kSpi, 0x344 | 5 << 3}},
           {{{kSpi + 0x0C, 0x12}}, {{kSpi + 0x0C, 1}, {kSpi + 0x0C, 2}}},
           {{kSpi + 8, 0}, {kSpi + 8, 1}, {kSpi + 8, 7}},
           {}};
  constexpr uint32_t kStream = kDma1 + 0x10 + 0x18 * 2;
  Part dma{{kRcc + 0x30, 1 << 21},
           {{kStream + 8, kTimer + 0x24}, {kStream + 0x0C, 0x2000'3000}},
           {{{kStream, 0}, {kDma1 + 8, 0x3D'0000}, {kStream + 4, 12}, {kStream, 5u << 25 | 0x5401}, {kTimer, 1}}},
           {{kDma1, 20}, {kDma1, 21}},
           {kStream + 4}};
  Part i2c{{kRcc + 0x40, 1 << 21},
           {{kI2c, 0}, {kI2c + 4, 16}, {kI2c + 0x1C, 80}, {kI2c + 0x20, 17}, {kI2c, 1}},
           {{{kI2c, 0x101}}, {{kI2c + 0x10, 0xA0}}, {{kI2c, 0x201}, {kI2c + 0x14, 0}}},
           {{kI2c + 0x14, 0}, {kI2c + 0x14, 10}, {kI2c + 0x18, 0}, {kI2c + 0x18, 1}},
           {}};
  return {"nucleo_f446re", {}, {adc, timer, uart, spi, dma, i2c}};
}

// SysTick's handler stops the clock of one of the parts, or starts it again, while the
// program waits for that part or for another.
Firmware stops(uint32_t seed) {
  constexpr uint32_t kFlash = 0x0800'0000, kStart = kFlash + 0x1000, kHandler = kFlash + 0x400, kChosen = 0x2000'0300, kSysTick = 0xE000'E010;
  const Family family = seed % 2 == 0 ? g474() : f446();
  Firmware firmware(family.board);
  Polls polls(seed, 2'000);
  std::vector<uint32_t> vectors(200);
  vectors[0] = 0x2000'8000;
  vectors[1] = kStart | 1;
  vectors[15] = kHandler | 1;
  firmware.put(kFlash, vectors, false);
  // LDR r2, [r1]; LDR r3, [r1, #4]; LDR r1, [r2]; EORS r1, r3; STR r1, [r2]; BX LR
  firmware.put(kHandler, Code().set(1, kChosen).load(2, 1).load(3, 1, 4).load(1, 2).raw({0x4059}).store(1, 2).give_back());

  Code code = Code().set(7, kProbe).set(5, 0x2000'0100);
  const auto write = [&code](const std::vector<Write>& all) {
    for (const Write& one : all) code.poke(one.address, one.value);
  };
  const auto turn_on = [&code](const Write& clock) {
    code.set(1, clock.address).set(2, clock.value).load(0, 1).raw({0x4310}).store(0, 1);  // ORRS r0, r2
  };
  write(family.ready);
  for (const Part& part : family.parts) {
    turn_on(part.clock);
    write(part.ready);
  }
  const auto any = [&polls](const auto& of) { return static_cast<size_t>(polls.below(static_cast<uint32_t>(of.size()))); };
  for (int round = 0; round < 25; ++round) {
    const Part& part = family.parts[any(family.parts)];
    const Part& other = polls.below(3) == 0 ? family.parts[any(family.parts)] : part;
    write(part.starts[any(part.starts)]);
    if (polls.below(4) != 0) {
      code.poke(kChosen, other.clock.address).poke(kChosen + 4, other.clock.value);
      code.poke(kSysTick + 4, 40 + polls.below(polls.below(2) == 0 ? 200 : 4'000)).poke(kSysTick + 8, 0).poke(kSysTick, 7);
    }
    const uint32_t loops = 1 + polls.below(2);
    for (uint32_t n = 0; n < loops; ++n) {
      const bool counts = !part.counts.empty() && polls.below(3) == 0;
      if (counts) {
        const uint32_t address = part.counts[any(part.counts)], least = polls.below(200);
        code.then(polls.wait_for({address, Code().raw({half(0x2800 | least)}), polls.below(2) == 0 ? kAbove : kBelow}));
      } else {
        const Write flag = part.bits[any(part.bits)];
        code.then(polls.wait_for(while_bit(flag.address, flag.value, polls.below(4) == 0)));
      }
    }
    code.poke(kSysTick, 0);
    turn_on(other.clock);
  }
  firmware.put(kStart, code.wait_for_interrupt().back(1));
  return firmware;
}

}  // namespace

TEST_CASE("polls: loops that wait while the clock of an STM32's part stops see the same if they are skipped") {
  uint64_t skipped = 0;
  for (uint32_t seed = 1; seed <= 60; ++seed) {
    CAPTURE(seed);
    skipped += check(stops(seed), 60'000'000, 60, seed % 20 == 0);
  }
  CHECK(skipped > 1'000'000);
}

TEST_CASE("polls: loops that wait for the RP2040's DMA and divider see the same if they are skipped") {
  uint64_t skipped = 0;
  for (uint32_t seed = 1; seed <= 60; ++seed) {
    CAPTURE(seed);
    skipped += check(pico(seed, seed % 2 == 0), 30'000'000, 60, seed % 15 == 0);  // translating takes long
  }
  CHECK(skipped > 100'000);
}

TEST_CASE("polls: loops that wait for pins, their edges, PIO and PWM see the same if they are skipped") {
  uint64_t skipped = 0;
  for (uint32_t seed = 1; seed <= 40; ++seed) {
    CAPTURE(seed);
    skipped += check(pico(seed, seed % 3 == 0, Waits::ForPins), 30'000'000, 60, seed % 20 == 0);
  }
  CHECK(skipped > 100'000);
}

TEST_CASE("polls: loops that wait for FDCAN see the same if they are skipped") {
  uint64_t skipped = 0;
  for (uint32_t seed = 1; seed <= 6; ++seed) {
    CAPTURE(seed);
    skipped += check(can(seed), 40'000'000, 60, seed % 3 == 0);
  }
  CHECK(skipped > 1'000'000);
}

namespace {

// One copy by channel 1, and a loop that waits; nothing else.
struct Copy {
  uint32_t from, to, items, control;
  Code words(const Poll& poll) const {
    Code code = Code().poke(0x4000'C000, 0).set(7, kProbe).set(5, 0x2000'0100);
    code.poke(kChannel, from).poke(kChannel + 4, to).poke(kChannel + 8, items).poke(kChannel + 12, control).set(4, poll.address);
    const size_t top = code.halfwords.size();
    code.load(0, 4).then(poll.test);
    const auto up = static_cast<uint32_t>(code.halfwords.size() - top) + 2;
    return code.raw({half(0xD000 | poll.condition << 8 | ((0u - up) & 0xFF))}).store(0, 7).wait_for_interrupt().back(1);
  }
  // The cycles that were skipped.
  uint64_t check(const Poll& poll) const {
    Firmware firmware = pico(1, false);
    std::erase_if(firmware.image.segments, [](const ElfImage::Segment& segment) { return segment.address == 0x1000'0100; });
    firmware.put(0x1000'0100, words(poll));
    const Seen every_turn = run(firmware, false, false, 1'000'000, 20'000'000), seen = run(firmware, true, false, 1'000'000, 20'000'000);
    CHECK(seen.reports.size() == 1);
    CHECK(seen.reports == every_turn.reports);
    CHECK(seen.state == every_turn.state);
    return seen.skipped;
  }
  static constexpr uint32_t kChannel = kDma + 0x40;
  static constexpr uint32_t kWords = 1 | 2 << 2 | 1 << 4 | 1 << 5 | 1 << 11 | 63 << 15;  // CTRL: unpaced, both addresses count
};
const Poll kBusy = while_bit(Copy::kChannel + 12, 24, true);

}  // namespace

// DMA moves an item in every cycle, which would leave no time to skip a turn.
TEST_CASE("polls: a loop is skipped while DMA copies, if it can't see how far the copy is") {
  constexpr uint32_t kItems = 30'000;
  const Copy copy{kFrom, 0x2000'8000, kItems, Copy::kWords | 12 << 6};  // from a ring of 4 KB
  CHECK(copy.check(kBusy) > kItems * 9 / 10);
  CHECK(copy.check(while_bit(kDma + 0x400, 1, false)) > kItems * 9 / 10);                                 // INTR
  CHECK(copy.check({copy.to + 4 * kItems - 4, Code().raw({0x2800}), kEqual}) > kItems * 9 / 10);           // the last word
  CHECK(copy.check({Copy::kChannel + 8, Code().raw({0x2800}), kNotEqual}) < 1'000);                       // TRANS_COUNT
}

TEST_CASE("polls: a copy between addresses with low bits is the same while a loop that waits for it is skipped") {
  for (const uint32_t from : {0u, 1u}) {
    for (const uint32_t to : {0u, 2u}) {
      CAPTURE(from);
      CAPTURE(to);
      CHECK(Copy{kFrom + from, kTo + to, 500, Copy::kWords}.check(kBusy) > 300);
    }
  }
}

TEST_CASE("polls: a copy onto itself, one word higher, repeats that word while a loop that waits for it is skipped") {
  for (const uint32_t alias : {0u, kAlias}) {
    CAPTURE(alias);
    CHECK(Copy{kFrom, kFrom + alias + 4, 500, Copy::kWords}.check(kBusy) > 300);
  }
}

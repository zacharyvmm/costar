// Which event of the hardware latches data, sets a flag or starts something: the edges of a trigger, a
// match of a timer, the end of a sampling phase, the beginning of a slave's data frame.  Each test changes
// what the event looks at on both sides of it, and most go on from a snapshot in between.
#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "costar_uart.h"
#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kOn = 1;

// A board that goes on as a new one at every hop, which was somewhere else, if it has `snapshots`.
class Hopper {
 public:
  Hopper(std::string name, bool snapshots, TestBoard::Change change = {})
      : name_(std::move(name)), change_(std::move(change)), snapshots_(snapshots), board_(another()) {}
  TestBoard* operator->() { return board_.get(); }
  TestBoard& operator*() { return *board_; }
  void hop() {
    if (!snapshots_) return;
    std::unique_ptr<TestBoard> other = another();
    other->run_us(3);
    other->system().restore(board_->system().save());
    other->core().lines = board_->core().lines;  // which the test's core doesn't save
    other->outputs_like(*board_);
    board_ = std::move(other);
  }

 private:
  std::unique_ptr<TestBoard> another() const { return std::make_unique<TestBoard>(name_, change_); }

  std::string name_;
  TestBoard::Change change_;
  bool snapshots_;
  std::unique_ptr<TestBoard> board_;
};

// The value of EXTSEL or JEXTSEL for a trigger, from the board's list.
uint32_t selection(const std::string& board, const char* list, const std::string& trigger) {
  BoardSpec spec = shipped_board(board);
  const std::vector<std::string> all = stm32::words(stm32::text_param(part_of(spec, "adc1"), list, ""));
  const auto found = std::ranges::find(all, trigger);
  REQUIRE(found != all.end());
  return static_cast<uint32_t>(found - all.begin());
}

}  // namespace

// ── Triggers have edges ───────────────────────────────────────────────

namespace {

enum Edge : uint32_t { kRising = 1, kFalling = 2 };

// ADC1 of a family, set up for one channel that a trigger of `timer` starts.
struct Converter {
  const char* board;
  const char* timer;
  bool injected;
  bool has_edges = true;  // the F1 knows rising ones alone
};

// Without its trigger's settings yet, and with 1 us a tick for the timers.
void switch_on(TestBoard& board, const std::string& name) {
  const bool newer = board.has("adc1.ISR");
  board.clock({"adc1", "tim1", "tim3"});
  if (!newer) return board.write("adc1.CR2", kOn);
  board.write(name == "nucleo_g474re" ? "adc12_common.CCR" : "adc_common.CCR", 1u << 16);
  board.write("adc1.CR", 1u << 28);
  board.run_us(20);
  board.write("adc1.ISR", 1);
  board.set("adc1.CR", 1);
  board.wait("adc1.ISR", 1, 1);
  if (name == "nucleo_h743zi") board.write("adc1.PCSEL", 0xFF);
}

void select(TestBoard& board, const Converter& c, const std::string& trigger, uint32_t edges) {
  if (std::string(c.board) == "stm32f4_disco" || std::string(c.board) == "nucleo_f746zg") {
    // RM0090 tables 68 and 69, RM0385 tables 88 and 89
    const bool f7 = std::string(c.board) == "nucleo_f746zg";
    const uint32_t source = trigger == "exti11" ? 15 : c.injected ? (f7 ? 0 : 1) : f7 ? 9 : 8;
    return board.write("adc1.CR2", kOn | (c.injected ? source << 16 | edges << 20 : source << 24 | edges << 28));
  }
  if (std::string(c.board) == "nucleo_f103rb") {
    return board.write("adc1.CR2", c.injected ? kOn | 1u << 15 : kOn | 1u << 20 | 4u << 17);  // TIM1's TRGO, or TIM3's
  }
  const uint32_t source = selection(c.board, c.injected ? "injected_triggers" : "triggers", trigger);
  const bool wide = std::string(c.board) != "nucleo_l476rg";
  if (c.injected) {
    board.write("adc1.JSQR", source << 2 | edges << (wide ? 7 : 6));
  } else {
    board.write("adc1.CFGR", source << (wide ? 5 : 6) | edges << 10);
  }
  board.set("adc1.CR", c.injected ? 1u << 3 : 1u << 2);
}

// Whether a conversion has ended since the last call.
bool converted(TestBoard& board, bool injected) {
  const bool newer = board.has("adc1.ISR");
  const std::string status = newer ? "adc1.ISR" : "adc1.SR";
  const uint32_t flag = newer ? (injected ? 1u << 5 : 1u << 2) : injected ? 1u << 2 : 1u << 1;
  if ((board.read(status) & flag) == 0) return false;
  board.write(status, newer ? flag : ~flag);
  board.read(injected ? "adc1.JDR1" : "adc1.DR");
  return true;
}

constexpr Converter kConverters[] = {
    {"stm32f4_disco", "tim3", false}, {"stm32f4_disco", "tim1", true}, {"nucleo_f746zg", "tim1", false}, {"nucleo_f746zg", "tim1", true},
    {"nucleo_f103rb", "tim3", false, false}, {"nucleo_f103rb", "tim1", true, false},
    {"nucleo_l476rg", "tim1", false}, {"nucleo_l476rg", "tim1", true}, {"nucleo_g474re", "tim1", false}, {"nucleo_g474re", "tim1", true},
    {"nucleo_h743zi", "tim1", false}, {"nucleo_h743zi", "tim1", true},
};

void tick_by_microseconds(TestBoard& board, const std::string& timer) {
  board.write(timer + ".PSC", static_cast<uint32_t>(board.core_hz() / 1'000'000) - 1);
}

}  // namespace

TEST_CASE("stm32 adc: a trigger output that is a level starts conversions at the edges that EXTEN or JEXTEN selects") {
  for (const Converter& c : kConverters) {
    for (const uint32_t edges : {0u + kRising, 0u + kFalling, kRising | kFalling}) {
      if (!c.has_edges && edges != kRising) continue;
      for (const bool snapshots : {false, true}) {
        CAPTURE(c.board);
        CAPTURE(c.injected);
        CAPTURE(edges);
        CAPTURE(snapshots);
        Hopper board(c.board, snapshots);
        switch_on(*board, c.board);
        // TRGO = OC1REF: high for 30 us of each 100.
        const std::string timer = c.timer;
        tick_by_microseconds(*board, timer);
        board->write(timer + ".ARR", 99);
        board->write(timer + ".CCR1", 30);
        board->write(timer + ".CCMR1", 6u << 4);
        board->write(timer + ".EGR", 1);
        board->write(timer + ".CNT", 50);
        board->write(timer + ".CR2", 4u << 4);
        select(*board, c, timer + "_trgo", edges);
        board->write(timer + ".CR1", kOn);
        std::multiset<Edge> seen;
        for (int i = 0; i < 150; ++i) {
          board->run_us(2);
          if (i % 7 == 0) board.hop();
          if (!converted(*board, c.injected)) continue;
          const uint32_t count = board->read(timer + ".CNT");
          CHECK((count < 12 || (count >= 30 && count < 42)));
          seen.insert(count < 12 ? kRising : kFalling);
        }
        CHECK(seen.count(kRising) == ((edges & kRising) != 0 ? 3 : 0));
        CHECK(seen.count(kFalling) == ((edges & kFalling) != 0 ? 3 : 0));
      }
    }
  }
}

TEST_CASE("stm32 adc: a counter's enable has a rising and a falling edge, and an update or an EXTI line both at once") {
  for (const Converter& c : kConverters) {
    if (!c.has_edges) continue;
    for (const uint32_t edges : {kRising, kFalling}) {
      CAPTURE(c.board);
      CAPTURE(c.injected);
      CAPTURE(edges);
      TestBoard board(c.board);
      switch_on(board, c.board);
      const std::string timer = c.timer;
      tick_by_microseconds(board, timer);
      board.write(timer + ".ARR", 999);
      board.write(timer + ".EGR", 1);
      board.write(timer + ".CR2", 1u << 4);
      select(board, c, timer + "_trgo", edges);
      board.write(timer + ".CR1", kOn);
      board.run_us(20);
      CHECK(converted(board, c.injected) == (edges == kRising));
      board.write(timer + ".CR1", 0);
      board.run_us(20);
      CHECK(converted(board, c.injected) == (edges == kFalling));

      board.write(timer + ".CR2", 2u << 4);
      board.run_us(20);
      converted(board, c.injected);
      board.write(timer + ".EGR", 1);
      board.run_us(20);
      CHECK(converted(board, c.injected));
      if (c.injected || std::string(c.board) != "stm32f4_disco") continue;
      select(board, c, "exti11", edges);
      board.write("exti.SWIER", 1u << 11);
      board.run_us(20);
      CHECK(converted(board, false));
    }
  }
}

TEST_CASE("stm32 adc: an injected trigger just as a regular conversion ends doesn't take it back") {
  constexpr uint32_t kFirst = 2;  // the count that starts the regular conversion
  struct Case {
    const char* board;
    uint32_t length;  // of a conversion, in ticks of TIM1
  };
  for (const auto& [name, length] : {Case{"stm32f4_disco", 30}, Case{"nucleo_f746zg", 30}, Case{"nucleo_f103rb", 28}, Case{"nucleo_l476rg", 15}}) {
    for (const uint32_t later : {length - 3, length, length + 3}) {
      CAPTURE(name);
      CAPTURE(length);
      CAPTURE(later);
      TestBoard board(name);
      const Time tick = 1'000'000'000'000 / board.core_hz();  // in ps
      switch_on(board, name);
      board.write("tim1.CCR1", kFirst);
      board.write("tim1.CCR4", kFirst + later);
      board.write("tim1.EGR", 1);
      if (std::string(name) == "nucleo_l476rg") {
        board.write("adc1.CFGR", selection(name, "triggers", "tim1_cc1") << 6 | kRising << 10);
        board.write("adc1.JSQR", selection(name, "injected_triggers", "tim1_cc4") << 2 | kRising << 6);
        board.set("adc1.CR", 1u << 2 | 1u << 3);
      } else if (std::string(name) == "nucleo_f103rb") {
        board.write("adc1.CR2", kOn | 1u << 12 | 1u << 15 | 1u << 20);
      } else {
        const uint32_t source = std::string(name) == "nucleo_f746zg" ? 1 : 0;
        board.write("adc1.CR2", kOn | source << 16 | 1u << 20 | 1u << 28);
      }
      const Time start = board.now();
      const auto run_to = [&](uint32_t count) { board.run_until(start + (2 * count + 1) * tick / 2'000); };
      board.write("tim1.CR1", kOn);
      run_to(kFirst + length);
      CHECK(converted(board, false) == (later >= length));
      run_to(kFirst + later + length);
      CHECK(converted(board, true));
      if (std::string(name) == "nucleo_f103rb") CHECK(converted(board, false));  // where both set EOC
      run_to(kFirst + later + 2 * length);  // an interrupted one is done again
      CHECK(converted(board, false) == (later < length));
    }
  }
}

TEST_CASE("stm32 tim: a reset by RCC lets a trigger output fall, for the timer and the converter that go on") {
  struct Case {
    const char *board, *reset;
    uint32_t bit;
  };
  for (const auto& [name, reset, bit] : {Case{"stm32f4_disco", "rcc.APB2RSTR", 1}, Case{"nucleo_f746zg", "rcc.APB2RSTR", 1},
                                         Case{"nucleo_l476rg", "rcc.APB2RSTR", 1u << 11}, Case{"nucleo_h743zi", "rcc.APB2RSTR", 1}}) {
    for (const bool from_reference : {false, true}) {
      for (const bool snapshots : {false, true}) {
        CAPTURE(name);
        CAPTURE(from_reference);
        CAPTURE(snapshots);
        Hopper board(name, snapshots);
        board->clock({"tim1", "tim3"});
        tick_by_microseconds(*board, "tim3");
        board->write("tim3.EGR", 1);
        board->write("tim3.SR", 0);
        board->write("tim3.SMCR", 5);  // gated by ITR0
        board->write("tim3.CR1", kOn);
        if (from_reference) {
          board->write("tim1.CCMR1", 5u << 4);  // forced high
          board->write("tim1.CR2", 4u << 4);
        } else {
          board->write("tim1.CR2", 1u << 4);
          board->write("tim1.CR1", kOn);
        }
        board->run_us(30);
        CHECK(board->read("tim3.CNT") >= 29);
        board.hop();
        board->write(reset, bit);
        const uint32_t count = board->read("tim3.CNT");
        board->write(reset, 0);
        board.hop();
        board->run_us(30);
        CHECK(board->read("tim3.CNT") == count);
        CHECK((board->read("tim3.SR") & 1u << 6) != 0);  // TIF, at both edges of a gate
        // The gate opens again with TIM1's next trigger.
        board->clock({"tim1"});
        board->write("tim1.CR2", 1u << 4);
        board->write("tim1.CR1", kOn);
        board->run_us(30);
        CHECK(board->read("tim3.CNT") >= count + 29);
      }
    }
  }
  for (const Converter& c : kConverters) {
    if (!c.has_edges || std::string(c.timer) != "tim1") continue;
    CAPTURE(c.board);
    CAPTURE(c.injected);
    TestBoard board(c.board);
    switch_on(board, c.board);
    board.write("tim1.CR2", 1u << 4);
    board.write("tim1.CR1", kOn);
    select(board, c, "tim1_trgo", kFalling);
    board.run_us(50);
    CHECK_FALSE(converted(board, c.injected));
    const bool is_late = std::string(c.board) == "nucleo_l476rg" || std::string(c.board) == "nucleo_g474re";
    board.write("rcc.APB2RSTR", is_late ? 1u << 11 : 1);
    board.run_us(50);
    CHECK(converted(board, c.injected));
  }
}

TEST_CASE("stm32 tim: a trigger output that is a level has an edge whatever moved the counter or the compare value") {
  using Act = std::function<void(TestBoard&, const std::string&)>;
  struct Case {
    const char* what;
    bool only_tim3;  // the one that TIM1 can lead here
    Act prepare, act;
  };
  // PWM mode 1 with a compare value of 40 of 100, 50 us after the start: the output is low, and each of these raises it.
  const Act nothing = [](TestBoard&, const std::string&) {};
  const std::vector<Case> cases = {
      {"UG", false, nothing, [](TestBoard& b, const std::string& t) { b.write(t + ".EGR", 1); }},
      {"CNT is written", false, nothing, [](TestBoard& b, const std::string& t) { b.write(t + ".CNT", 5); }},
      {"CCR1 is written", false, nothing, [](TestBoard& b, const std::string& t) { b.write(t + ".CCR1", 90); }},
      {"an update loads CCR1", false,
       [](TestBoard& b, const std::string& t) {
         b.set(t + ".CCMR1", 1u << 3), b.write(t + ".CCR1", 0);
         b.write(t + ".EGR", 1), b.write(t + ".CCR1", 40);
       },
       [](TestBoard& b, const std::string&) { b.run_us(55); }},
      {"an input resets", false,
       [](TestBoard& b, const std::string& t) { b.write(t + ".CCMR1", b.read(t + ".CCMR1") | 1u << 8), b.write(t + ".SMCR", 6u << 4 | 4); },
       [](TestBoard& b, const std::string& t) { b.input(t, 17, 1); }},
      {"another timer resets", true, [](TestBoard& b, const std::string& t) { b.write(t + ".SMCR", 4); },
       [](TestBoard& b, const std::string&) { b.write("tim1.EGR", 1); }},
      {"another timer counts on", true,
       [](TestBoard& b, const std::string& t) { b.write(t + ".CNT", 99), b.write(t + ".SMCR", 7); },
       [](TestBoard& b, const std::string&) { b.write("tim1.EGR", 1); }},
  };
  for (const Converter& c : kConverters) {
    const std::string timer = c.timer;
    for (const Case& test : cases) {
      if (test.only_tim3 && timer != "tim3") continue;
      for (const uint32_t edges : {kRising, kFalling}) {  // mode 2 is the other way round
        if (!c.has_edges && edges == kFalling) continue;
        for (const bool snapshots : {false, true}) {
          CAPTURE(c.board);
          CAPTURE(c.injected);
          CAPTURE(test.what);
          CAPTURE(edges);
          CAPTURE(snapshots);
          Hopper board(c.board, snapshots);
          switch_on(*board, c.board);
          tick_by_microseconds(*board, timer);
          board->write(timer + ".ARR", 99);
          board->write(timer + ".CCR1", 40);
          board->write(timer + ".CCMR1", (edges == kRising ? 6u : 7u) << 4);
          board->write(timer + ".EGR", 1);
          board->write(timer + ".CR2", 4u << 4);  // OC1REF is TRGO
          test.prepare(*board, timer);
          board->write(timer + ".CR1", kOn);
          select(*board, c, timer + "_trgo", edges);
          board->run_us(50);
          board.hop();
          converted(*board, c.injected);
          test.act(*board, timer);
          board.hop();
          board->run_us(10);
          CHECK(converted(*board, c.injected));
        }
      }
    }
  }
}

TEST_CASE("stm32 dac: a trigger converts as it rises, not as it falls") {
  for (const bool snapshots : {false, true}) {
    CAPTURE(snapshots);
    Hopper board("stm32f4_disco", snapshots);
    board->clock({"dac1", "tim2"});
    tick_by_microseconds(*board, "tim2");
    board->write("tim2.ARR", 99);
    board->write("tim2.CCR1", 30);
    board->write("tim2.CCMR1", 6u << 4);
    board->write("tim2.EGR", 1);
    board->write("tim2.CNT", 80);
    board->write("tim2.CR2", 4u << 4);
    board->write("dac1.CR", 1 | 1u << 2 | 4u << 3);  // on, triggered by TIM2's TRGO
    board->write("tim2.CR1", kOn);
    board->write("dac1.DHR12R1", 100);
    board->run_us(30);  // at 10 of the next period
    CHECK(board->read("dac1.DOR1") == 100);
    board->write("dac1.DHR12R1", 200);
    board.hop();
    board->run_us(30);  // it has fallen
    CHECK(board->read("dac1.DOR1") == 100);
    board.hop();
    board->run_us(80);
    CHECK(board->read("dac1.DOR1") == 200);
  }
}

TEST_CASE("stm32 tim: a slave counts its leader's rising edges, and its gate is open while the trigger is high") {
  constexpr uint32_t kCounts = 7, kGated = 5;
  const auto lead = [](TestBoard& board, uint32_t slave_mode) {
    board.clock({"tim1", "tim3"});
    for (const char* timer : {"tim1", "tim3"}) tick_by_microseconds(board, timer);
    board.write("tim1.ARR", 99);
    board.write("tim1.CCR1", 30);
    board.write("tim1.CCMR1", 6u << 4);
    board.write("tim1.EGR", 1);
    board.write("tim1.CNT", 50);
    board.write("tim1.CR2", 4u << 4);
    if (slave_mode == kCounts) board.write("tim3.PSC", 0);
    board.write("tim3.EGR", 1);
    board.write("tim3.SMCR", slave_mode);  // ITR0
    board.write("tim3.SR", 0);
    board.write("tim3.CR1", kOn);
    board.write("tim1.CR1", kOn);
  };
  for (const bool snapshots : {false, true}) {
    CAPTURE(snapshots);
    Hopper board("stm32f4_disco", snapshots);
    SUBCASE("an external clock") {
      lead(*board, kCounts);
      for (uint32_t period = 1; period <= 3; ++period) {
        board->run_us(60);  // high
        board.hop();
        CHECK(board->read("tim3.CNT") == period);
        board->run_us(40);  // low
        board.hop();
        CHECK(board->read("tim3.CNT") == period);
      }
    }
    SUBCASE("a gate") {
      lead(*board, kGated);
      for (uint32_t period = 1; period <= 3; ++period) {
        board->run_us(65);
        board.hop();
        board->run_us(35);
        CHECK(board->read("tim3.CNT") == doctest::Approx(30 * period).epsilon(0.04));
      }
      // A trigger output that turns into another falls if that is low, and one that is always high opens the gate.
      board->write("tim1.CCMR1", 5u << 4);
      const uint32_t before = board->read("tim3.CNT");
      board->run_us(200);
      CHECK(board->read("tim3.CNT") == doctest::Approx(before + 200).epsilon(0.02));
      board->write("tim1.CR2", 2u << 4);
      const uint32_t after = board->read("tim3.CNT");
      board.hop();
      board->run_us(350);  // with three updates, whose pulses open it for no time
      CHECK(board->read("tim3.CNT") == after);
      CHECK((board->read("tim3.SR") & 1u << 6) != 0);
    }
  }
}

// ── Matches of a timer ────────────────────────────────────────────────

TEST_CASE("stm32 tim: a match drives the output whatever CMS says of its flag, and an unreached value flags without one") {
  // Ticks from the start at 0 going up to the first match, and to the first flag after it.
  constexpr uint32_t kTop = 8, kInside = 3, kNo = 0;
  struct Case {
    uint32_t alignment, compare;
    uint32_t match, flag;
  };
  const std::vector<Case> cases = {
      {0, 0, 9, 9},          {0, kInside, 3, 3},  {0, kTop, 8, 8},   {0, kTop + 4, kNo, 9},
      {1, 0, 16, kNo},       {1, kInside, 3, 13}, {1, kTop, 8, 8},   {1, kTop + 4, kNo, 8},
      {2, 0, 16, 16},        {2, kInside, 3, 3},  {2, kTop, 8, kNo}, {2, kTop + 4, kNo, 8},
      {3, 0, 16, 16},        {3, kInside, 3, 3},  {3, kTop, 8, 8},   {3, kTop + 4, kNo, 8},
  };
  constexpr uint32_t kSetOnMatch = 1, kClearOnMatch = 2;
  constexpr uint32_t kMost = 24;
  for (const char* name : {"stm32f4_disco", "nucleo_f746zg", "nucleo_l476rg", "nucleo_h743zi"}) {
    for (const auto& [alignment, compare, match, flag] : cases) {
      for (const uint32_t mode : {kSetOnMatch, kClearOnMatch}) {
        for (const bool snapshots : {false, true}) {
          CAPTURE(name);
          CAPTURE(alignment);
          CAPTURE(compare);
          CAPTURE(mode);
          CAPTURE(snapshots);
          Hopper board(name, snapshots);
          const Time tick = 1'000'000'000'000 / board->core_hz();
          board->clock({"tim3"});
          board->write("tim3.PSC", 999);
          board->write("tim3.ARR", kTop);
          board->write("tim3.CCR1", compare);
          board->write("tim3.CCER", 1);
          board->write("tim3.EGR", 1);
          if (mode == kClearOnMatch) {  // an event by software turns it on
            board->write("tim3.CCMR1", kSetOnMatch << 4);
            board->write("tim3.EGR", 2);
          }
          board->write("tim3.CCMR1", mode << 4);
          board->write("tim3.SR", 0);
          board->write("tim3.CR1", alignment << 5);
          board->write("tim3.CR1", alignment << 5 | kOn);
          const auto high = [&] { return board->output("tim3", 1) != 0; };
          const bool before = mode == kClearOnMatch;
          CHECK(high() == before);
          uint32_t matched = kNo, flagged = kNo;
          board->run_ns(tick / 2);
          for (uint32_t ticks = 1; ticks <= kMost; ++ticks) {
            if (ticks == match || ticks == flag || ticks == match + 1 || ticks == flag + 1) board.hop();
            board->run_ns(tick);
            if (matched == kNo && high() != before) matched = ticks;
            if (flagged == kNo && (board->read("tim3.SR") & 2) != 0) flagged = ticks;
          }
          CHECK(matched == match);
          CHECK(flagged == flag);
        }
      }
    }
  }
}

TEST_CASE("stm32 tim: an output that toggles does so at every match, once or twice a period") {
  constexpr uint32_t kTop = 10;
  struct Case {
    uint32_t alignment, compare;
    uint32_t period, pulse;  // in ticks
  };
  const std::vector<Case> cases = {
      {0, 0, 22, 11}, {0, 4, 22, 11}, {0, kTop, 22, 11}, {0, kTop + 4, 11, 0},
      {1, 0, 40, 20}, {1, 4, 20, 12}, {1, kTop, 40, 20}, {1, kTop + 4, 20, 0},
      {2, 0, 40, 20}, {2, 4, 20, 12}, {2, kTop, 40, 20}, {2, kTop + 4, 20, 0},
      {3, 0, 40, 20}, {3, 4, 20, 12}, {3, kTop, 40, 20}, {3, kTop + 4, 20, 0},
  };
  for (const auto& [alignment, compare, period, pulse] : cases) {
    CAPTURE(alignment);
    CAPTURE(compare);
    TestBoard board;
    board.clock({"tim1", "tim3"});
    board.write("tim1.BDTR", 1u << 15);
    board.write("tim1.PSC", 15);  // 1 us
    board.write("tim1.ARR", kTop);
    board.write("tim1.CCR1", compare);
    board.write("tim1.CCMR1", 3u << 4);
    board.write("tim1.CCER", 1);
    board.write("tim1.CR2", 4u << 4);
    board.write("tim1.EGR", 1);
    board.write("tim3.SMCR", 7);  // counts the rising edges of OC1REF
    board.write("tim3.CR1", kOn);
    board.write("tim1.CR1", alignment << 5);
    board.write("tim1.CR1", alignment << 5 | kOn);
    board.run_us(20 * period + 1);
    CHECK(board.read("tim3.CNT") == (pulse == 0 ? 0 : 20));
    board.read("tim1.CNT");
    CHECK(board.output("tim1", 0) == period * 1000);
    CHECK(board.output("tim1", 1) == pulse * 1000);
  }
}

TEST_CASE("stm32 tim: a preloaded compare value that arrives at the top is the one that matches there") {
  constexpr uint32_t kTop = 8;
  struct Case {
    uint32_t before, after;
    uint32_t alignment;
    bool flagged;
  };
  // The old value flags an end that it was beyond, and the new one a count that it equals.
  for (const auto& [before, after, alignment, flagged] :
       {Case{4, kTop, 3, true}, Case{4, kTop, 1, true}, Case{4, kTop, 2, false}, Case{kTop, 4, 3, false}, Case{kTop, 4, 1, false},
        Case{12, 4, 3, true}, Case{12, 4, 2, true}, Case{4, 12, 3, false}}) {
    for (const bool snapshots : {false, true}) {
      CAPTURE(before);
      CAPTURE(after);
      CAPTURE(alignment);
      CAPTURE(snapshots);
      Hopper board("nucleo_h743zi", snapshots);
      board->clock({"tim1"});
      tick_by_microseconds(*board, "tim1");
      board->write("tim1.ARR", kTop);
      board->write("tim1.CCMR3", 1u << 3);  // OC5PE
      board->write("tim1.CCR5", before);
      board->write("tim1.EGR", 1);
      board->write("tim1.CR1", alignment << 5);
      board->write("tim1.CR1", alignment << 5 | kOn);
      board->write("tim1.CCR5", after);
      board->run_ns(7'500);
      board->write("tim1.SR", 0);
      board.hop();
      board->run_us(1);
      CHECK(((board->read("tim1.SR") & 1u << 16) != 0) == flagged);
      CHECK(board->read("tim1.CNT") == kTop);
    }
  }
}

// ── ADC: the end of the sampling phase ────────────────────────────────

TEST_CASE("stm32 adc: the input is measured at the end of the sampling phase") {
  struct Case {
    const char* board;
    Time sampled;  // 480 clocks of 8 MHz, or 239.5 of 4 MHz
  };
  for (const auto& [name, sampled] : {Case{"stm32f4_disco", 60'000}, Case{"nucleo_f746zg", 60'000}, Case{"nucleo_f103rb", 59'875}}) {
    for (const bool injected : {false, true}) {
      for (const bool late : {false, true}) {
        for (const bool snapshots : {false, true}) {
          CAPTURE(name);
          CAPTURE(injected);
          CAPTURE(late);
          CAPTURE(snapshots);
          const bool f1 = std::string(name) == "nucleo_f103rb";
          Hopper board(name, snapshots);
          board->clock({"adc1"});
          board->input("adc1", 3, 1650);
          board->write("adc1.SMPR2", 7u << 9);
          board->write("adc1.SQR3", 3);
          board->write("adc1.JSQR", 3u << 15);
          if (f1) {
            board->write("adc1.CR2", kOn);
            board->run_us(2);
            const uint32_t chosen = kOn | (injected ? 7u << 12 | 1u << 15 : 7u << 17 | 1u << 20);
            board->write("adc1.CR2", chosen | (injected ? 1u << 21 : 1u << 22));
          } else {
            board->write("adc1.CR2", kOn);
            board->set("adc1.CR2", injected ? 1u << 22 : 1u << 30);
          }
          board->run_ns(late ? sampled + 500 : sampled - 500);
          board.hop();
          board->input("adc1", 3, 825);
          board.hop();
          board->input("adc1", 3, late ? 825 : 1650);
          if (!late) board->input("adc1", 3, 825);
          board->run_us(5);
          CHECK(board->read(injected ? "adc1.JDR1" : "adc1.DR") == (late ? 2048 : 1024));
        }
      }
    }
  }
}

TEST_CASE("stm32 adc: a sample that is taken stays when CCR disconnects its channel before EOC") {
  for (const char* name : {"stm32f4_disco", "nucleo_f746zg", "nucleo_f767zi"}) {
    for (const bool injected : {false, true}) {
      for (const bool late : {false, true}) {
        for (const bool snapshots : {false, true}) {
          CAPTURE(name);
          CAPTURE(injected);
          CAPTURE(late);
          CAPTURE(snapshots);
          Hopper board(name, snapshots);
          board->clock({"adc1"});
          board->write("adc_common.CCR", 1u << 23);  // TSVREFE
          board->write("adc1.SMPR1", 7u << 21);
          board->write("adc1.SQR3", 17);
          board->write("adc1.JSQR", 17u << 15);
          board->write("adc1.CR2", kOn);
          board->set("adc1.CR2", injected ? 1u << 22 : 1u << 30);
          board->run_ns(late ? 60'500 : 59'500);  // 480 clocks of 8 MHz
          board.hop();
          board->write("adc_common.CCR", 0);
          board.hop();
          board->run_us(5);
          CHECK(board->read(injected ? "adc1.JDR1" : "adc1.DR") == (late ? 1501 : 0));  // 1210 mV
        }
      }
    }
  }
}

TEST_CASE("stm32 adc: the F4's DMA requests end with the DMA's last transfer, not with a read by firmware") {
  TestBoard board;
  board.clock({"adc1", "dma2"});
  board.input("adc1", 0, 1650);
  board.write("dma2.S0PAR", board.address("adc1.DR"));
  board.write("dma2.S0M0AR", 0x2000'0000);
  board.write("dma2.S0NDTR", 1);
  board.write("dma2.S0CR", 1u << 13 | 1u << 11 | 1u << 10 | 1);
  board.clear("rcc.AHB1ENR", 1u << 22);  // the DMA stands still
  board.write("adc1.CR2", kOn | 1u << 8);
  board.set("adc1.CR2", 1u << 30);
  board.run_us(10);
  CHECK(board.read("adc1.DR") == 2048);
  board.set("rcc.AHB1ENR", 1u << 22);
  CHECK(board.read("dma2.S0NDTR") == 1);
  board.set("adc1.CR2", 1u << 30);
  board.run_us(10);
  CHECK(board.read("dma2.S0NDTR") == 0);
  CHECK(board.read(0x2000'0000, 2) == 2048);
}

// ── SPI: the beginning of a slave's data frame ────────────────────────

TEST_CASE("stm32 spi: a slave's data leaves for the bus as its frame begins, and what is written later is for the next") {
  struct Case {
    const char* board;
    bool v3;
  };
  for (const auto& [name, v3] : {Case{"stm32f4_disco", false}, Case{"nucleo_f103rb", false}, Case{"nucleo_l476rg", false},
                                 Case{"nucleo_f072rb", false}, Case{"nucleo_h743zi", true}}) {
    for (const bool loaded : {true, false}) {
      for (const bool snapshots : {false, true}) {
        CAPTURE(name);
        CAPTURE(loaded);
        CAPTURE(snapshots);
        Hopper board(name, snapshots);
        board->clock({"spi1"});
        const std::string data = v3 ? "spi1.TXDR" : "spi1.DR";
        constexpr uint32_t kUnderrun = 1u << 5;
        if (v3) {
          board->write("spi1.CFG1", 7);
          board->write("spi1.CFG2", 1u << 26);
          board->write("spi1.UDRDR", 0xEE);
          board->write("spi1.CR1", 1);
        } else {
          board->write("spi1.CR2", 7u << 8 | 1u << 12);
          board->write("spi1.CR1", 1u << 9 | 1u << 6);
        }
        if (loaded) board->write(data, 0x51, 1);
        board->receive("spi1", {0, 1, 3, 0, 2, 0, 2, 0xA1, 0xA2});  // two frames of 8 us
        board->run_ns(100);
        const bool empty = v3 ? (board->read("spi1.SR") & kUnderrun) != 0 : (board->read("spi1.SR") & 2) != 0;
        CHECK(empty == (v3 ? !loaded : true));  // UDR, or TXE
        board.hop();
        board->write(data, 0x61, 1);
        board.hop();
        board->run_us(20);
        const Frame reply = board->sent("spi1").back().frame;
        const uint8_t nothing = v3 ? 0xEE : 0;
        // The H7 goes on with the pattern until UDR is cleared.
        const uint8_t second = v3 && !loaded ? nothing : 0x61;
        CHECK(Frame(reply.begin() + 3, reply.end()) == Frame{loaded ? uint8_t{0x51} : nothing, second});
      }
    }
  }
}

// ── The clock stops around an event ───────────────────────────────────

TEST_CASE("stm32 adc: a clock that stops before or after the end of the sampling phase decides which input is measured") {
  struct Case {
    const char* board;
    Time sampled, all;  // 480 and 12 clocks of 8 MHz, or 239.5 and 12.5 of 4 MHz
  };
  constexpr Time kPause = 50'000;
  for (const auto& [name, sampled, all] : {Case{"stm32f4_disco", 60'000, 61'500}, Case{"nucleo_f746zg", 60'000, 61'500}, Case{"nucleo_f103rb", 59'875, 63'000}}) {
    for (const Time off_at : {Time{0}, Time{20'000}, sampled - 500, sampled + 500, all - 500}) {
      for (const bool snapshots : {false, true}) {
        CAPTURE(name);
        CAPTURE(off_at);
        CAPTURE(snapshots);
        Hopper board(name, snapshots);
        board->clock({"adc1"});
        board->input("adc1", 3, 1650);
        board->write("adc1.SMPR2", 7u << 9);
        board->write("adc1.SQR3", 3);
        const bool f1 = std::string(name) == "nucleo_f103rb";
        board->write("adc1.CR2", kOn | (f1 ? 7u << 17 | 1u << 20 : 0));
        board->run_us(2);
        board->set("adc1.CR2", f1 ? 1u << 22 : 1u << 30);
        const Time start = board->now();
        board->run_ns(off_at);
        board.hop();
        const Time off = board->now();
        board->stop_clock("adc1");
        board.hop();
        board->input("adc1", 3, 825);
        board->run_ns(kPause);
        board.hop();
        board->clock({"adc1"});
        board.hop();
        board->input("adc1", 3, 2475);
        const Time end = start + all + (board->now() - off);
        board->run_until(end - 400);
        CHECK((board->read("adc1.SR") & 2) == 0);
        board->run_until(end + 400);
        CHECK((board->read("adc1.SR") & 2) == 2);
        CHECK(board->read("adc1.DR") == (off_at < sampled ? 3072 : 2048));
      }
    }
  }
}

// Two data frames of 8 us each, of which the first has 0x51 to send and the second 0x61.  What goes out is
// decided as a frame begins, what comes in as it ends.  An H7's slave needs no clock (RM0433, 50.4.1).
TEST_CASE("stm32 spi: a slave's clock that stops and starts between the events of its data frames") {
  struct Pause {
    Time from, to;  // in us
    bool first_in, second_out, second_in;
  };
  constexpr Pause kPauses[] = {
      {4, 6, true, true, true}, {4, 12, false, false, true}, {4, 20, false, false, false}, {10, 12, true, true, true}, {10, 20, true, true, false},
  };
  for (const char* name : {"stm32f4_disco", "nucleo_f103rb", "nucleo_l476rg", "nucleo_h743zi"}) {
    for (const Pause& pause : kPauses) {
      for (const bool snapshots : {false, true}) {
        CAPTURE(name);
        CAPTURE(pause.from);
        CAPTURE(pause.to);
        CAPTURE(snapshots);
        const bool v3 = std::string(name) == "nucleo_h743zi", has_fifo = v3 || std::string(name) == "nucleo_l476rg";
        Hopper board(name, snapshots);
        board->clock({"spi1"});
        const std::string data = v3 ? "spi1.TXDR" : "spi1.DR";
        if (v3) {
          board->write("spi1.CFG1", 7);
          board->write("spi1.CFG2", 1u << 26);
          board->write("spi1.CR1", 1);
        } else {
          board->write("spi1.CR2", 7u << 8 | 1u << 12);
          board->write("spi1.CR1", 1u << 9 | 1u << 6);
        }
        Frame came, reply;
        const auto take = [&] {
          while ((board->read("spi1.SR") & 1) != 0) came.push_back(static_cast<uint8_t>(board->read(v3 ? "spi1.RXDR" : "spi1.DR", 1)));
        };
        board->write(data, 0x51, 1);
        board->receive("spi1", {0, 1, 3, 0, 2, 0, 2, 0xA1, 0xA2});
        const Time start = board->now();
        board->run_us(1);
        board->write(data, 0x61, 1);
        for (Time at = 1; at < 30; ++at) {
          board->run_until(start + 1'000 * at);
          if (at == pause.from) board->stop_clock("spi1");
          if (at == pause.to) board->clock({"spi1"});
          if (at == 9 && pause.from > 9) take();
          if (!board->sent("spi1").empty()) reply = board->sent("spi1").back().frame;
          board.hop();  // which forgets it
        }
        take();
        REQUIRE(reply.size() == 5);
        CHECK(Frame(reply.begin() + 3, reply.end()) == Frame{0x51, v3 || pause.second_out ? uint8_t{0x61} : uint8_t{0xFF}});
        Frame expected;
        if (v3 || pause.first_in) expected.push_back(0xA1);
        if (v3 || pause.second_in) expected.push_back(0xA2);
        if (!has_fifo && pause.from < 9 && expected.size() == 2) expected.pop_back();  // the first wasn't read in time
        CHECK(came == expected);
      }
    }
  }
}

TEST_CASE("stm32 spi: a request that finds a slave without its clock is lost as a whole, even if the clock returns during it") {
  for (const char* name : {"stm32f4_disco", "nucleo_f767zi", "nucleo_l476rg"}) {
    for (const bool snapshots : {false, true}) {
      CAPTURE(name);
      CAPTURE(snapshots);
      Hopper board(name, snapshots);
      board->clock({"spi1"});
      board->write("spi1.CR2", 7u << 8 | 1u << 12);
      board->write("spi1.CR1", 1u << 9 | 1u << 6);
      board->write("spi1.DR", 0x51, 1);
      board->stop_clock("spi1");
      board->receive("spi1", {0, 1, 3, 0, 2, 0, 2, 0xA1, 0xA2});  // 16 us
      CHECK(board->sent("spi1").back().frame == Frame{0, 1, 0, 0xFF, 0xFF});
      board->run_us(4);
      board->clock({"spi1"});
      board.hop();
      board->run_us(20);
      CHECK((board->read("spi1.SR") & 1) == 0);
      board->receive("spi1", {0, 2, 3, 0, 1, 0, 1, 0xA3});
      CHECK(board->sent("spi1").back().frame == Frame{0, 2, 0, 0x51});
      board->run_us(10);
      CHECK(board->read("spi1.DR", 1) == 0xA3);
    }
  }
}

// TIM1's OC1REF, 30 us of 100 high, is TIM3's clock or gate.  Either timer's clock stops for a while; the
// other goes on, with the level that the trigger has then.
TEST_CASE("stm32 tim: leader and slave count what happens while their own clocks are on") {
  constexpr uint32_t kCounts = 7, kGated = 5;
  constexpr double kAll = 400;
  for (const char* name : {"stm32f4_disco", "nucleo_l476rg", "nucleo_h743zi"}) {
    for (const uint32_t mode : {kCounts, kGated}) {
      for (const std::string stops : {"tim1", "tim3"}) {
        for (const double from : {10.5, 49.5, 50.5, 65.5, 79.5, 80.5, 149.5}) {
          for (const double length : {1.0, 20.0, 45.0, 130.0}) {
            CAPTURE(name);
            CAPTURE(mode);
            CAPTURE(stops);
            CAPTURE(from);
            CAPTURE(length);
            Hopper board(name, length > 1 && from > 50);
            board->clock({"tim1", "tim3"});
            for (const char* timer : {"tim1", "tim3"}) tick_by_microseconds(*board, timer);
            board->write("tim1.ARR", 99);
            board->write("tim1.CCR1", 30);
            board->write("tim1.CCMR1", 6u << 4);
            board->write("tim1.EGR", 1);
            board->write("tim1.CNT", 50);
            board->write("tim1.CR2", 4u << 4);
            if (mode == kCounts) board->write("tim3.PSC", 0);
            board->write("tim3.EGR", 1);
            board->write("tim3.SMCR", mode);  // ITR0
            board->write("tim3.CR1", kOn);
            board->write("tim1.CR1", kOn);
            board->run_ns(static_cast<Time>(from * 1000));
            board->stop_clock(stops);
            board.hop();
            board->run_ns(static_cast<Time>(length * 1000));
            board.hop();
            board->clock({stops});
            board->run_ns(static_cast<Time>((kAll - from - length) * 1000));

            double expected = 0;
            const auto leader = [&](double now) {  // its count, which a pause holds
              const double paused = stops == "tim1" ? std::clamp(now - from, 0.0, length) : 0;
              return 50 + now - paused;
            };
            constexpr double kStep = 0.25;
            for (double now = 0; now < kAll; now += kStep) {
              if (stops == "tim3" && now >= from && now < from + length) continue;
              const double count = leader(now + kStep);
              if (mode == kGated) expected += count - 100 * std::floor(count / 100) < 30 ? kStep : 0;
              else expected += std::floor(count / 100) != std::floor(leader(now) / 100) ? 1 : 0;
            }
            const double tolerance = mode == kGated ? 2.5 : 0;
            CHECK(std::abs(static_cast<double>(board->read("tim3.CNT")) - expected) <= tolerance);
          }
        }
      }
    }
  }
}

TEST_CASE("stm32 tim: a pause of its clock makes a timer's events later, and changes none") {
  constexpr Time kStep = 500, kPause = 33'000;
  struct Event {
    Time at;
    uint32_t flags;
    bool operator==(const Event&) const = default;
  };
  for (const char* name : {"stm32f4_disco", "nucleo_g474re", "nucleo_h743zi"}) {
    for (const uint32_t alignment : {0u, 1u, 2u, 3u}) {
      CAPTURE(name);
      CAPTURE(alignment);
      const auto events = [&](Time off_at, bool snapshots) {
        Hopper board(name, snapshots);
        board->clock({"tim1"});
        tick_by_microseconds(*board, "tim1");
        board->write("tim1.ARR", 10);
        board->write("tim1.RCR", 1);
        for (const auto& [reg, value] : {std::pair{"tim1.CCR1", 0u}, {"tim1.CCR2", 3u}, {"tim1.CCR3", 7u}, {"tim1.CCR4", 10u}}) board->write(reg, value);
        board->write("tim1.CCMR1", 6u << 4 | 3u << 12);  // PWM, and toggling
        board->write("tim1.EGR", 1);
        board->write("tim1.SR", 0);
        board->write("tim1.CR1", alignment << 5);
        board->write("tim1.CR1", alignment << 5 | kOn);
        std::vector<Event> all;
        for (Time at = 0; at < 60'000; at += kStep) {
          if (at == off_at) {
            board->stop_clock("tim1");
            board.hop();
            board->run_ns(kPause);
            CHECK(board->read("tim1.CNT") == 0);  // as every register, without its clock
            board->clock({"tim1"});
            board.hop();
          }
          const uint32_t flags = board->read("tim1.SR") & 0x1F;
          if (flags != 0) all.push_back({at, flags});
          board->write("tim1.SR", ~flags);
          board->run_ns(kStep);
        }
        return all;
      };
      const std::vector<Event> alone = events(kNever, false);
      REQUIRE(alone.size() > 5);
      for (const Time off_at : {Time{2'500}, Time{3'000}, Time{3'500}, Time{9'500}, Time{10'000}, Time{10'500}, Time{11'000}, Time{20'000}, Time{22'000}}) {
        CAPTURE(off_at);
        CHECK(events(off_at, false) == alone);
        CHECK(events(off_at, true) == alone);
      }
    }
  }
}

// ── The end of time ───────────────────────────────────────────────────

TEST_CASE("stm32: what would end after the last time there is doesn't end") {
  const auto end_of_time = [](TestBoard& board, Time before) {
    board.system().run(kNever - 100'000);
    board.run_until(kNever - before);
    REQUIRE(board.now() >= kNever - before);
  };
  const auto with_select = [](BoardSpec& spec) {
    PeripheralSpec& spi = part_of(spec, "spi1");
    spi.params["cs"] = std::string("nss");
    spi.params["loopback"] = true;
  };
  SUBCASE("the H7's pauses of SPI") {
    constexpr uint32_t kStart = 1u << 9;
    TestBoard board("nucleo_h743zi", with_select);
    board.write("rcc.D2CCIP1R", 4u << 12);  // per_ck: 64 MHz, 32 MHz on the bus
    board.clock({"spi1"});
    board.write("spi1.CFG1", 7);
    uint32_t pauses = 0, frames = 0;
    Time before = 0;
    SUBCASE("MSSI") { pauses = 15, frames = 0, before = 300; }
    SUBCASE("MIDI") { pauses = 15u << 4, frames = 1, before = 600; }
    board.write("spi1.CFG2", 1u << 22 | 1u << 29 | pauses);
    board.write("spi1.CR2", 2);
    board.write("spi1.CR1", 1);
    board.write("spi1.TXDR", 0x5251, 2);
    end_of_time(board, before);
    board.set("spi1.CR1", kStart);
    board.run_until(kNever - 20);
    CHECK(board.sent("spi1").size() == frames);
  }
  SUBCASE("a conversion of the F4's ADC") {
    TestBoard board;
    board.clock({"adc1"});
    board.write("adc1.CR2", kOn);
    board.write("adc1.SMPR2", 7);
    end_of_time(board, 10'000);
    board.set("adc1.CR2", 1u << 30);
    board.run_us(5);
    CHECK((board.read("adc1.SR") & 2) == 0);
  }
}

// ── A UART's line is low, or high ─────────────────────────────────────

namespace {

constexpr Time kBit = 10'000;  // of the USARTs here
constexpr uint32_t break_of(uint32_t bits) { return COSTAR_UART_BREAK | COSTAR_UART_BREAK_BITS(bits); }

// A USART2 of either kind that receives, and what its flags are called.
struct Receiver {
  static constexpr uint32_t kFraming = 1u << 1, kIdle = 1u << 4, kReceived = 1u << 5, kBreak = 1u << 8, kTimeout = 1u << 11,
                            kBusy = 1u << 16, kWakeup = 1u << 20;
  static constexpr uint32_t kLin = 1u << 14, kNineBits = 1u << 12 | 1u << 10, kWakesFromStop = 1u << 1;

  explicit Receiver(const std::string& board) : newer(board != "stm32f4_disco") {}
  uint32_t on() const { return newer ? 1u << 2 | 1 : 1u << 13 | 1u << 2; }
  const char* status() const { return newer ? "usart2.ISR" : "usart2.SR"; }
  const char* data() const { return newer ? "usart2.RDR" : "usart2.DR"; }
  void start(TestBoard& board, uint32_t control1, uint32_t control2, uint32_t control3 = 0) const {
    board.clock({"usart2"});
    board.write("usart2.BRR", static_cast<uint32_t>(board.core_hz() * kBit / 1'000'000'000));
    board.write("usart2.CR2", control2);
    board.write("usart2.CR3", control3);
    board.write("usart2.CR1", on() | control1);
  }

  const bool newer;
};

constexpr const char* kSerialBoards[] = {"stm32f4_disco", "nucleo_f767zi", "nucleo_g474re", "nucleo_h743zi"};

}  // namespace

TEST_CASE("stm32 usart: FE, LBD, IDLE and the time-out each come at their own point of a break") {
  constexpr Time kStart = 200'000, kLook = kBit / 2;
  constexpr uint32_t kPatience = 12;  // RTOR, in bits
  struct Case {
    uint32_t low;
    bool nine, lin, before, after, wakes;
  };
  std::vector<Case> cases;
  for (const uint32_t low : {10u, 13u, 20u}) {
    for (unsigned n = 0; n < 32; ++n) cases.push_back({low, (n & 1) != 0, (n & 2) != 0, (n & 4) != 0, (n & 8) != 0, (n & 16) != 0});
  }
  for (const char* name : kSerialBoards) {
    const Receiver usart(name);
    const std::string_view board_name = name;  // the G4's and the H7's USARTs are of the F7's model
    const bool tries_every_length = board_name == "stm32f4_disco" || board_name == "nucleo_f767zi";
    for (const Case& c : cases) {
      if (c.wakes && !usart.newer) continue;
      if (c.low != 13 && !tries_every_length) continue;
      for (const bool snapshots : {false, true}) {
        CAPTURE(name);
        CAPTURE(c.low);
        CAPTURE(c.nine);
        CAPTURE(c.lin);
        CAPTURE(c.before);
        CAPTURE(c.after);
        CAPTURE(c.wakes);
        CAPTURE(snapshots);
        const Time frame = (c.nine ? 11 : 10) * kBit, high = std::max<Time>(c.low * kBit, frame);
        const Time before = kStart - frame - 5 * kBit;  // IDLE and the time-out would come in the break's first bits
        const Time after = kStart + high + kBit;  // the delimiter is a bit
        const Time quiet = c.after ? after + frame : kStart + high;

        Hopper board(name, snapshots);
        const uint32_t wakes = c.wakes ? 1u << 22 | 2u << 20 : 0;  // WUFIE, at the start bit
        usart.start(*board, (c.nine ? Receiver::kNineBits : 0) | (c.wakes ? Receiver::kWakesFromStop : 0),
                    (c.lin ? Receiver::kLin : 0) | (usart.newer ? 1u << 23 : 0), wakes);
        if (usart.newer) board->write("usart2.RTOR", kPatience);

        std::map<uint32_t, Time> seen;  // each flag, when it was first there
        std::vector<Time> bytes;
        const Time began = board->now();
        const auto look = [&] {
          const uint32_t status = board->read(usart.status());
          for (uint32_t flag = 1; flag <= Receiver::kWakeup; flag <<= 1) {
            if ((status & flag) != 0) seen.try_emplace(flag, board->now() - began);
          }
          if ((status & Receiver::kReceived) == 0) return;
          bytes.push_back(board->now() - began);
          board->read(usart.data());
        };
        bool sent_before = !c.before, sent = false, sent_after = !c.after;
        const std::set<Time> hops = {kStart + 3 * kBit, kStart + frame + kLook, kStart + high - kLook, quiet + 5 * kBit};
        for (Time at = before; at < quiet + (kPatience + 2) * kBit; at += kLook) {
          board->run_until(began + at);
          if (!sent_before) board->receive("usart2", {'b'}), sent_before = true;
          if (!sent && at >= kStart) {
            look();
            board->receive("usart2", {0}, break_of(c.low));
            sent = true;
          }
          if (!sent_after && at >= after) board->receive("usart2", {'a'}), sent_after = true;
          look();
          if (hops.contains(at)) board.hop();
        }
        const auto comes_at = [&](uint32_t flag, Time expected) {
          CAPTURE(flag);
          REQUIRE(seen.contains(flag));
          CHECK(seen[flag] >= expected);
          CHECK(seen[flag] <= expected + kLook + 1'000);  // the registers take a while to read
        };
        comes_at(Receiver::kFraming, kStart + frame);
        comes_at(Receiver::kIdle, quiet + frame);
        if (usart.newer) comes_at(Receiver::kTimeout, quiet + kPatience * kBit);
        CHECK(seen.contains(Receiver::kBreak) == c.lin);
        if (c.lin) comes_at(Receiver::kBreak, kStart + high);
        if (c.wakes) comes_at(Receiver::kWakeup, c.before ? before : kStart);
        CHECK(bytes.size() == 1u + c.before + c.after);
      }
    }
  }
}

TEST_CASE("stm32 usart: idle is a whole frame without a start bit, after bytes that come one by one") {
  for (const char* name : kSerialBoards) {
    const Receiver usart(name);
    for (const unsigned gap : {0u, 1u, 9u, 11u, 15u}) {  // bits between two bytes
      for (const bool snapshots : {false, true}) {
        CAPTURE(name);
        CAPTURE(gap);
        CAPTURE(snapshots);
        Hopper board(name, snapshots);
        usart.start(*board, 0, 0);
        const Time began = board->now();
        board->receive("usart2", {'a'});
        board->read(usart.data());
        board->run_until(began + (9 + gap) * kBit);
        board.hop();
        board->run_until(began + (10 + gap) * kBit);
        CHECK(((board->read(usart.status()) & Receiver::kIdle) != 0) == (gap > 10));
        board->receive("usart2", {'b'});
        if (usart.newer) board->write("usart2.ICR", Receiver::kIdle);
        CHECK(board->read(usart.data()) == 'b');
        CHECK((board->read(usart.status()) & Receiver::kIdle) == 0);
        board->run_us(185);
        CHECK((board->read(usart.status()) & Receiver::kIdle) == 0);
        board.hop();
        board->run_us(20);
        CHECK((board->read(usart.status()) & Receiver::kIdle) != 0);
      }
    }
  }
}

TEST_CASE("stm32 usart: a byte that is sent before the line is free waits for it, from a snapshot, too") {
  for (const char* name : kSerialBoards) {
    const Receiver usart(name);
    for (const bool is_break : {false, true}) {
      for (const bool snapshots : {false, true}) {
        CAPTURE(name);
        CAPTURE(is_break);
        CAPTURE(snapshots);
        Hopper board(name, snapshots);
        usart.start(*board, 0, 0);
        const Time began = board->now();
        board->receive("usart2", {0}, is_break ? break_of(13) : 0);
        board->run_until(began + (is_break ? 11 : 1) * kBit);
        board->read(usart.status());
        board->read(usart.data());
        board.hop();
        board->receive("usart2", {'a'});
        const Time free = began + (is_break ? 14 : 10) * kBit;
        board->run_until(free - kBit / 2);
        CHECK((board->read(usart.status()) & Receiver::kReceived) == 0);
        board->run_until(free + kBit / 2);
        CHECK((board->read(usart.status()) & Receiver::kReceived) != 0);
        CHECK(board->read(usart.data()) == 'a');
      }
    }
  }
}

TEST_CASE("stm32 usart: a break that its clock stops in is detected later by the pause") {
  for (const char* name : kSerialBoards) {
    const Receiver usart(name);
    CAPTURE(name);
    TestBoard board(name);
    usart.start(board, 0, Receiver::kLin);
    const Time began = board.now();
    board.receive("usart2", {0}, break_of(13));
    board.run_until(began + 11 * kBit);
    board.stop_clock("usart2");
    board.run_us(100);
    board.clock({"usart2"});
    CHECK((board.read(usart.status()) & Receiver::kBreak) == 0);
    board.run_us(15);
    CHECK((board.read(usart.status()) & Receiver::kBreak) == 0);
    board.run_us(10);
    CHECK((board.read(usart.status()) & Receiver::kBreak) != 0);
  }
}

TEST_CASE("stm32 usart: BUSY lasts from a start bit to the line's being high, whatever IDLE waits for") {
  struct Case {
    uint32_t low;  // of a break, or 0: a byte
    Time busy;
  };
  for (const char* name : kSerialBoards) {
    const Receiver usart(name);
    if (!usart.newer) continue;  // SR has no BUSY
    for (const auto& [low, busy] : {Case{0, 10 * kBit}, Case{13, 13 * kBit}, Case{20, 20 * kBit}}) {
      for (const bool wakes : {false, true}) {
        for (const bool snapshots : {false, true}) {
          CAPTURE(name);
          CAPTURE(low);
          CAPTURE(wakes);
          CAPTURE(snapshots);
          Hopper board(name, snapshots);
          usart.start(*board, wakes ? Receiver::kWakesFromStop : 0, 0);
          const auto is_busy = [&] { return (board->read(usart.status()) & Receiver::kBusy) != 0; };
          CHECK_FALSE(is_busy());
          for (int i = 0; i < 4; ++i) {  // the gap is too short for IDLE
            const Time begins = board->now();
            board->receive("usart2", {0}, low != 0 ? break_of(low) : 0);
            CHECK(is_busy());
            board->run_until(begins + busy / 2);
            board.hop();
            board->run_until(begins + busy - kBit / 4);
            CHECK(is_busy());
            board->run_until(begins + busy + kBit / 4);
            CHECK_FALSE(is_busy());
            board.hop();
            board->run_until(begins + busy + 5 * kBit);
            CHECK_FALSE(is_busy());
          }
          CHECK((board->read(usart.status()) & Receiver::kIdle) == 0);
          board->run_us(100);
          CHECK((board->read(usart.status()) & Receiver::kIdle) != 0);
        }
      }
    }
  }
}

TEST_CASE("stm32 usart: a half-duplex USART is busy with its own bytes, too") {
  constexpr uint32_t kTransmitterOn = 1u << 3, kHalfDuplex = 1u << 3;
  for (const char* name : kSerialBoards) {
    const Receiver usart(name);
    if (!usart.newer) continue;
    CAPTURE(name);
    TestBoard board(name);
    usart.start(board, kTransmitterOn, 0, kHalfDuplex);
    const auto is_busy = [&] { return (board.read(usart.status()) & Receiver::kBusy) != 0; };
    const Time began = board.now();
    board.write("usart2.TDR", 'a');
    CHECK(is_busy());
    board.run_until(began + 10 * kBit - kBit / 4);
    CHECK(is_busy());
    board.run_until(began + 10 * kBit + kBit / 4);
    CHECK_FALSE(is_busy());
    CHECK(board.read(usart.data()) == 'a');
  }
}

TEST_CASE("stm32 usart: a frame during which the receiver is switched off is lost, and the next one isn't") {
  constexpr uint32_t kReceiverOn = 1u << 2;
  for (const char* name : kSerialBoards) {
    const Receiver usart(name);
    const uint32_t usart_on = usart.newer ? 1u : 1u << 13;
    for (const uint32_t switched : {usart_on, kReceiverOn}) {
      for (const bool is_break : {false, true}) {
        if (!is_break && !usart.newer) continue;  // it has a byte from the start bit on, as the others without UESM
        for (const bool more : {false, true}) {
          for (const bool snapshots : {false, true}) {
            CAPTURE(name);
            CAPTURE(switched);
            CAPTURE(is_break);
            CAPTURE(more);
            CAPTURE(snapshots);
            Hopper board(name, snapshots);
            usart.start(*board, is_break ? 0 : Receiver::kWakesFromStop, Receiver::kLin);
            const Time began = board->now();
            board->receive("usart2", {0x55}, is_break ? break_of(13) : 0);
            if (more) board->receive("usart2", {'a'});
            board->run_until(began + 3 * kBit);
            board->clear("usart2.CR1", switched);
            board.hop();
            board->run_until(began + 5 * kBit);
            board->set("usart2.CR1", switched);
            const Time next = began + (is_break ? 14 : 10) * kBit;
            constexpr uint32_t kSeen = Receiver::kReceived | Receiver::kFraming | Receiver::kBreak | Receiver::kIdle;
            board->run_until(next - kBit / 2);
            CHECK((board->read(usart.status()) & kSeen) == 0);
            board->run_until(next + 11 * kBit);
            CHECK((board->read(usart.status()) & kSeen) == (more ? Receiver::kReceived : 0));
            if (more) CHECK(board->read(usart.data()) == 'a');
            board->run_us(300);
            CHECK(((board->read(usart.status()) & Receiver::kIdle) != 0) == more);
            board->receive("usart2", {'b'});
            board->run_us(110);
            CHECK(board->read(usart.data()) == 'b');
          }
        }
      }
    }
  }
}

TEST_CASE("stm32 usart: what is on the line as RCC resets the USART doesn't come later") {
  for (const char* name : kSerialBoards) {
    const Receiver usart(name);
    const std::string board_name = name;
    const char* reset = board_name == "nucleo_g474re" ? "rcc.APB1RSTR1" : board_name == "nucleo_h743zi" ? "rcc.APB1LRSTR" : "rcc.APB1RSTR";
    for (const bool snapshots : {false, true}) {
      CAPTURE(name);
      CAPTURE(snapshots);
      Hopper board(name, snapshots);
      usart.start(*board, 0, 0);
      const Time began = board->now();
      board->receive("usart2", {0}, break_of(13));
      board->receive("usart2", {'a'});
      board->run_until(began + 3 * kBit);
      board->write(reset, 1u << 17);
      board->write(reset, 0);
      board.hop();
      usart.start(*board, 0, 0);
      board->run_us(300);
      CHECK((board->read(usart.status()) & (Receiver::kReceived | Receiver::kFraming)) == 0);
      board->receive("usart2", {'b'});
      board->run_us(200);
      CHECK((board->read(usart.status()) & (Receiver::kReceived | Receiver::kFraming)) == Receiver::kReceived);
      CHECK(board->read(usart.data()) == 'b');
    }
  }
}

// RM0410, RTOF: "if a time equal to the value programmed in RTOR register separates 2 characters, RTOF is not
// set. If this time exceeds this value + 2 sample times (2/16 or 2/8, depending on the oversampling method)", it is.
TEST_CASE("stm32 usart: the receiver's time-out is over two samples after RTOR's bits, and a start bit is in time until then") {
  constexpr uint32_t kOversample8 = 1u << 15, kTimeoutOn = 1u << 23, kBits = 12;
  for (const char* name : kSerialBoards) {
    const Receiver usart(name);
    if (!usart.newer) continue;
    for (const bool over8 : {false, true}) {
      for (const bool snapshots : {false, true}) {
        CAPTURE(name);
        CAPTURE(over8);
        CAPTURE(snapshots);
        Hopper board(name, snapshots);
        usart.start(*board, 0, kTimeoutOn);
        if (over8) {
          board->clear("usart2.CR1", 1);
          board->write("usart2.BRR", 2 * board->read("usart2.BRR"));
          board->set("usart2.CR1", kOversample8);
          board->set("usart2.CR1", 1);
        }
        board->write("usart2.RTOR", kBits);
        const auto is_over = [&] { return (board->read(usart.status()) & Receiver::kTimeout) != 0; };
        Time begins = board->now();
        for (int i = 0; i < 4; ++i) {
          board->receive("usart2", {'a'});
          board->run_until(begins + 15 * kBit);
          board.hop();
          CHECK_FALSE(is_over());
          begins += (10 + kBits) * kBit;
          board->run_until(begins);
        }
        const Time due = begins + (over8 ? kBit / 4 : kBit / 8);
        CHECK_FALSE(is_over());
        board->run_until(due - 300);
        CHECK_FALSE(is_over());
        board->run_until(due + 300);
        CHECK(is_over());
      }
    }
  }
}

TEST_CASE("stm32 usart: a LIN frame that DMA receives until the line is idle is whole") {
  for (const char* name : {"stm32f4_disco", "nucleo_f767zi"}) {
    const Receiver usart(name);
    for (const bool at_once : {false, true}) {
      for (const bool snapshots : {false, true}) {
        CAPTURE(name);
        CAPTURE(at_once);
        CAPTURE(snapshots);
        Hopper board(name, snapshots);
        board->clock({"dma1"});
        board->write("dma1.S5PAR", board->address(usart.data()));
        board->write("dma1.S5M0AR", 0x2000'0100);
        board->write("dma1.S5NDTR", 16);
        board->write("dma1.S5CR", 4u << 25 | 1u << 10 | 1);
        usart.start(*board, 1u << 4, Receiver::kLin, 1u << 6);  // IDLEIE, DMAR
        board->receive("usart2", {0}, break_of(13));
        const Frame rest = {0x55, 0x10, 1, 2, 3};
        if (at_once) board->receive("usart2", rest);
        for (unsigned bit = 0; bit < 14 + 10 * rest.size() + 9; ++bit) {
          if (!at_once && bit >= 14 && (bit - 14) % 10 == 0 && (bit - 14) / 10 < rest.size()) board->receive("usart2", {rest[(bit - 14) / 10]});
          CHECK_FALSE(board->irq(38));
          board->run_ns(kBit);
          if (bit % 4 == 0) board.hop();
        }
        board->run_ns(2 * kBit);
        CHECK(board->irq(38));
        CHECK(board->read("dma1.S5NDTR") == 10);
        for (uint32_t i = 0; i < 6; ++i) CHECK(board->read(0x2000'0100 + i, 1) == (i == 0 ? 0 : rest[i - 1]));
      }
    }
  }
}

TEST_CASE("stm32 usart: one that hears itself has its own break as everyone else does") {
  for (const char* name : kSerialBoards) {
    const Receiver usart(name);
    for (const bool half_duplex : {false, true}) {
      CAPTURE(name);
      CAPTURE(half_duplex);
      TestBoard board(name, [&](BoardSpec& b) { part_of(b, "usart2").params["loopback"] = !half_duplex; });
      usart.start(board, 1u << 3, Receiver::kLin, half_duplex ? 1u << 3 : 0);
      if (usart.newer) board.write("usart2.RQR", 2); else board.set("usart2.CR1", 1);
      const auto flags = [&] { return board.read(usart.status()) & (Receiver::kFraming | Receiver::kReceived | Receiver::kBreak | Receiver::kIdle); };
      board.run_us(95);
      CHECK(flags() == 0);
      board.run_us(10);
      CHECK(flags() == (Receiver::kFraming | Receiver::kReceived));
      board.run_us(20);
      CHECK((flags() & Receiver::kBreak) == 0);
      board.run_us(10);
      CHECK((flags() & Receiver::kBreak) != 0);
      board.run_us(90);
      CHECK((flags() & Receiver::kIdle) == 0);
      board.run_us(10);
      CHECK((flags() & Receiver::kIdle) != 0);
    }
  }
}

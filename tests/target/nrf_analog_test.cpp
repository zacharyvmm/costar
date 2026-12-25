// nRF52: SAADC, comparators and PWM.
#include <doctest/doctest.h>

#include "nrf_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {
constexpr uint32_t kRam = NrfBoard::kRam;
}

TEST_CASE("nrf saadc: channels one after the other, single-ended and differential") {
  NrfBoard board;
  board.input("saadc", 1, 1800);  // AIN1
  board.input("saadc", 2, 600);
  board.write("saadc.ENABLE", 1);
  board.write("saadc.RESOLUTION", 2);          // 12 bits
  board.write("saadc.CH.PSELP[0]", 2);         // AIN1, gain 1/6, 0.6 V: 3.6 V is full scale
  board.write("saadc.CH.PSELP[3]", 3);         // AIN2 - AIN1
  board.write("saadc.CH.PSELN[3]", 2);
  board.write("saadc.CH.CONFIG[3]", 0x0012'0000);
  board.write("saadc.RESULT.PTR", kRam);
  board.write("saadc.RESULT.MAXCNT", 2);
  board.task("saadc.TASKS_START");
  CHECK(board.happened("saadc.EVENTS_STARTED"));
  board.task("saadc.TASKS_SAMPLE");
  const Time took = board.wait("saadc.EVENTS_END", 1, 1);
  CHECK(took == doctest::Approx(24'000).epsilon(0.02));
  CHECK(board.read(kRam, 2) == 2048);
  CHECK(static_cast<int16_t>(board.read(kRam + 2, 2)) == -683);
}

TEST_CASE("nrf saadc: limits, oversampling, and a missing buffer") {
  NrfBoard board;
  board.input("saadc", 0, 3000);
  board.write("saadc.ENABLE", 1);
  board.write("saadc.OVERSAMPLE", 2);
  board.write("saadc.CH.PSELP[0]", 1);
  board.write("saadc.CH.LIMIT[0]", 500u << 16);
  board.write("saadc.RESULT.PTR", kRam);
  board.write("saadc.RESULT.MAXCNT", 1);
  board.task("saadc.TASKS_START");
  for (int i = 0; i < 3; ++i) {
    board.task("saadc.TASKS_SAMPLE");
    board.run_us(13);
  }
  CHECK_FALSE(board.happened("saadc.EVENTS_END"));
  board.task("saadc.TASKS_SAMPLE");
  board.run_us(13);
  CHECK(board.happened("saadc.EVENTS_END"));
  CHECK(board.read(kRam, 2) == 853);
  CHECK(board.happened("saadc.EVENTS_CH.LIMITH[0]"));
  CHECK_FALSE(board.happened("saadc.EVENTS_CH.LIMITL[0]"));
}

TEST_CASE("nrf lpcomp: crossing half the supply") {
  NrfBoard board;
  board.write("comp.ENABLE", 1);
  board.write("comp.PSEL", 3);
  board.write("comp.REFSEL", 3);  // 4/8 of VDD
  board.write("comp.INTENSET", 1u << 3);
  board.task("comp.TASKS_START");
  board.wait("comp.EVENTS_READY", 1, 1);
  board.input("saadc", 3, 1400);
  CHECK_FALSE(board.irq(19));
  board.input("saadc", 3, 1600);
  CHECK(board.irq(19));
  CHECK(board.happened("comp.EVENTS_UP"));
  board.task("comp.TASKS_SAMPLE");
  CHECK(board.read("comp.RESULT") == 1);
}

TEST_CASE("nrf pwm: a sequence, then its last value until STOP") {
  NrfBoard board;
  board.store(kRam, from_hex("fa80 7d00"));  // 250 high first; 125 low first (common)
  board.write("pwm0.ENABLE", 1);
  board.write("pwm0.PSEL.OUT[0]", 13);
  board.write("pwm0.PRESCALER", 4);  // 1 MHz
  board.write("pwm0.COUNTERTOP", 1000);
  board.write("pwm0.SEQ.PTR[0]", kRam);
  board.write("pwm0.SEQ.CNT[0]", 2);
  board.write("pwm0.SEQ.REFRESH[0]", 0);
  board.task("pwm0.TASKS_SEQSTART[0]");
  CHECK(board.happened("pwm0.EVENTS_SEQSTARTED[0]"));
  CHECK(board.output("pwm0", 0) == 1'000'000);
  CHECK(board.output("pwm0", 1) == 250'000);
  CHECK(board.output("pwm0", 2) == 0);
  CHECK_FALSE(board.happened("pwm0.EVENTS_SEQEND[0]"));
  board.run_us(1001);
  CHECK(board.output("pwm0", 1) == 125'000);
  CHECK(board.output("pwm0", 2) == 1);
  CHECK(board.happened("pwm0.EVENTS_SEQEND[0]"));
  board.run_ms(5);
  CHECK(board.output("pwm0", 0) == 1'000'000);
  board.task("pwm0.TASKS_STOP");
  CHECK_FALSE(board.happened("pwm0.EVENTS_STOPPED"));
  board.run_ms(1);
  CHECK(board.happened("pwm0.EVENTS_STOPPED"));
  CHECK(board.output("pwm0", 0) == 0);
}

TEST_CASE("nrf pwm: two sequences in a loop") {
  NrfBoard board;
  board.store(kRam, from_hex("6480 c880"));  // 100, 200
  board.write("pwm0.ENABLE", 1);
  board.write("pwm0.PSEL.OUT[0]", 13);
  board.write("pwm0.PRESCALER", 4);
  board.write("pwm0.COUNTERTOP", 1000);
  board.write("pwm0.LOOP", 2);
  board.write("pwm0.SHORTS", 1u << 4);  // LOOPSDONE_STOP
  for (const uint32_t n : {0u, 1u}) {
    const std::string which = "[" + std::to_string(n) + "]";
    board.write("pwm0.SEQ.PTR" + which, kRam + 2 * n);
    board.write("pwm0.SEQ.CNT" + which, 1);
    board.write("pwm0.SEQ.REFRESH" + which, 0);
  }
  board.task("pwm0.TASKS_SEQSTART[0]");
  for (const uint32_t pulse : {100'000u, 200'000u, 100'000u, 200'000u}) {
    board.run_us(500);
    CHECK(board.output("pwm0", 1) == pulse);
    CHECK_FALSE(board.happened("pwm0.EVENTS_LOOPSDONE"));
    board.run_us(500);
  }
  board.run_us(10);
  CHECK(board.happened("pwm0.EVENTS_LOOPSDONE"));
}

// Profiles (profile.hpp), on a RISC-V program.  With threads, and on Arm:
// cli_tools.py.
#include <doctest/doctest.h>

#include <format>
#include <map>
#include <optional>
#include <sstream>
#include <string>

#include "called_program.hpp"
#include "costar/target/profile.hpp"

using namespace costar;
using namespace costar::target;
using namespace costar::target::riscv::test;

namespace {

struct Profiled {
  explicit Profiled(const Profile::Settings& settings = {}, bool with_timeline = false) {
    if (with_timeline) timeline.emplace([this](std::string_view text) { events += text; });
    profile.emplace(firmware, spec, "node", settings, timeline ? &*timeline : nullptr);
    profile->attach(system);
  }
  void run(Time horizon) {
    while (system.run(horizon) == System::Stop::Sent) {
    }
    profile->detach();
    std::ostringstream out;
    profile->write_folded(out);
    std::istringstream lines(out.str());
    for (std::string line; std::getline(lines, line);) {
      const size_t space = line.rfind(' ');
      stacks[line.substr(0, space)] = std::stoull(line.substr(space + 1));
    }
  }
  Time total() const {
    Time sum = 0;
    for (const auto& [stack, time] : stacks) sum += time;
    return sum;
  }
  std::string report() const {
    std::ostringstream out;
    profile->write_report(out);
    return out.str();
  }

  Firmware firmware = called_firmware();
  BoardSpec spec = board();
  Recorder out;
  System system{spec, firmware.image, out};
  std::string events;
  std::optional<Timeline> timeline;
  std::optional<Profile> profile;
  std::map<std::string, Time> stacks;
};

}  // namespace

TEST_CASE("a profile has the exact time of each call stack") {
  Profiled run;
  run.run(2000);
  // One instruction is one cycle, and one nanosecond, on this board.
  CHECK(run.stacks["node;startup;main;work;leaf"] == 5 * 2);
  CHECK(run.stacks["node;startup;main;work"] == 5 * 9);
  CHECK(run.stacks["node;[timer interrupt];handler"] == 5);
  CHECK(run.stacks.size() == 4);

  // All that is left is main, and it sleeps from its WFI to the interrupt.
  const std::string report = run.report();
  CAPTURE(report);
  CHECK(report.find("node: 0.002000 ms") != std::string::npos);
  CHECK(report.find("[timer interrupt]") != std::string::npos);
  const Time asleep = 2000 - run.total();
  CHECK(asleep > 0);
  CHECK(asleep < 200);
  CHECK(report.find(std::format("of which 0.{:06} ms", asleep)) != std::string::npos);
}

TEST_CASE("the profile of a window has the time of that window") {
  Profiled run({.from = 40, .until = 90});
  run.run(2000);
  CHECK(run.total() == 50);
}

TEST_CASE("the profiles of two windows add up to that of both, also if the border is in a sleep") {
  const auto asleep = [](const Profiled& run) {
    const std::string report = run.report();
    const size_t at = report.find("of which ");
    REQUIRE(at != std::string::npos);
    return std::stoull(report.substr(at + 11, 6));  // "of which 0.000123 ms"
  };
  Profiled whole;
  whole.run(2000);
  bool in_a_sleep = false;
  for (Time border = 3; border < 2000; border += 7) {
    CAPTURE(border);
    Profiled before({.from = 0, .until = border}), after({.from = border, .until = 2000});
    before.run(2000);
    after.run(2000);
    CHECK(before.total() + asleep(before) == border);
    CHECK(after.total() + asleep(after) == 2000 - border);
    CHECK(asleep(before) + asleep(after) == asleep(whole));
    in_a_sleep |= asleep(before) > 0 && asleep(after) > 0;
    std::map<std::string, Time> both = before.stacks;
    for (const auto& [stack, time] : after.stacks) both[stack] += time;
    CHECK(both == whole.stacks);
    CHECK(before.system.core().cycles() == after.system.core().cycles());
  }
  CHECK(in_a_sleep);
}

TEST_CASE("the timeline has a slice for each call that is long enough") {
  const auto count = [](const std::string& text, std::string_view what) {
    size_t found = 0;
    for (size_t at = 0; (at = text.find(what, at)) != std::string::npos; ++at) ++found;
    return found;
  };
  Profiled all({.shortest = 0}, true);
  all.run(2000);
  all.timeline->finish();
  CHECK(count(all.events, "\"name\":\"leaf\"") == 5);
  CHECK(count(all.events, "\"name\":\"work\"") == 5);
  CHECK(count(all.events, "\"name\":\"asleep\"") == 1);
  CHECK(count(all.events, "\"name\":\"[timer interrupt]\"") == 2);  // running, and on the interrupts' track
  CHECK(all.events.ends_with("]}\n"));

  Profiled longer({.shortest = 5}, true);
  longer.run(2000);
  CHECK(count(longer.events, "\"name\":\"leaf\"") == 0);
  CHECK(count(longer.events, "\"name\":\"work\"") == 5);
}

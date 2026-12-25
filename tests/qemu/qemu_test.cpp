// Machines that QEMU emulates, tested with a bare-metal guest (standin.S).
#define DOCTEST_CONFIG_IMPLEMENT
#include <doctest/doctest.h>

#include <signal.h>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "costar/qemu/board.hpp"
#include "costar/scenario.hpp"
#include "costar/session.hpp"
#include "costar/world.hpp"
#include "toy.hpp"

namespace fs = std::filesystem;
using costar::Frame;
using costar::microseconds;
using costar::milliseconds;
using costar::Scenario;
using costar::Session;
using costar::Time;
using costar::TraceRecord;
using costar::World;
using costar::qemu::Attachment;
using costar::qemu::Board;
using costar::qemu::Spec;

namespace {

constexpr Time seconds(uint64_t s) { return milliseconds(1000 * s); }

Frame frame(const std::string& text) { return Frame(text.begin(), text.end()); }

enum : size_t { kConsole, kUart, kGpio, kCan };

Spec standin(const std::string& gic = "3") {
  return {.system = "aarch64",
          .machine = "virt,gic-version=" + gic,
          .cpu = "cortex-a57",
          .memory_mb = 128,
          .kernel = STANDIN_IMAGE,
          .args = {"-device", "pvpanic-pci"},
          .attachments = {{"console", Attachment::Kind::Serial},
                          {"uart", Attachment::Kind::Serial},
                          {"gpio", Attachment::Kind::Gpio, "pl061"},
                          {"can", Attachment::Kind::Can, "kvaser_pci"}}};
}

struct Sent {
  Time at;
  size_t attachment;
  std::string text;  // Gpio: its levels
  bool operator==(const Sent&) const = default;
};
doctest::String toString(const Sent& sent) {
  return std::format("{} {} {}", sent.at, sent.attachment, sent.text).c_str();
}

// Runs a board, keeping what it sends.
struct Bench {
  explicit Bench(Spec spec = standin()) : board(std::move(spec), "standin") { board.power_on(0); }

  void run_until(Time until, Time slice = costar::kNever) {
    while (board.alive() && board.now() < until) {
      board.run(slice == costar::kNever ? until : std::min(until, board.now() + slice));
      for (const Board::Output& output : board.take_outputs()) {
        const bool levels = output.attachment == kGpio;
        sent.push_back({board.now(), output.attachment,
                        levels ? std::to_string(output.levels) : std::string(output.frame.begin(), output.frame.end())});
      }
    }
  }
  void type(const std::string& commands) { board.send(kConsole, frame(commands)); }
  std::string text(size_t attachment = kConsole) const {
    std::string all;
    for (const Sent& s : sent) {
      if (s.attachment == attachment) all += s.text;
    }
    return all;
  }

  Board board;
  std::vector<Sent> sent;
};

std::vector<int> children() {
  std::vector<int> out;
  for (const auto& task : fs::directory_iterator("/proc/self/task")) {
    std::ifstream list(task.path() / "children");
    std::copy(std::istream_iterator<int>(list), {}, std::back_inserter(out));
  }
  return out;
}

ptrdiff_t open_files() { return std::distance(fs::directory_iterator("/proc/self/fd"), {}); }

// The message `work` throws.
template <class F>
std::string error_of(F work) {
  try {
    work();
  } catch (const std::exception& error) {
    return error.what();
  }
  return "(no error)";
}

bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

Scenario scenario(const std::string& text) {
  return costar::parse_scenario(text, "test.toml", {fs::path(STANDIN_IMAGE).parent_path()});
}

const std::string kStandinMachine = R"(
[[machine]]
name = "standin"
devices = [
  { name = "console", kind = "channel", qemu = "serial", console = true },
  { name = "uart", kind = "channel", qemu = "serial" },
  { name = "gpio", kind = "registers", qemu = "pl061" },
  { name = "can", kind = "channel", qemu = "kvaser_pci" },
]
[machine.qemu]
system = "aarch64"
machine = "virt,gic-version=3"
cpu = "cortex-a57"
memory_mb = 128
kernel = "standin.bin"
args = ["-device", "pvpanic-pci"]
)";

std::string input(int at_ms, const std::string& what) {
  return std::format("[[input]]\nat_ms = {}\ntarget = \"standin{}\n", at_ms, what);
}
std::string typed(int at_ms, const std::string& commands) {
  return input(at_ms, ".console\"\ndeliver = \"" + commands + "\"");
}

std::vector<TraceRecord> run(const std::string& text, Time until, Time slice = costar::kNever) {
  World world;
  costar::build_world(scenario(text), world);
  for (Time at = slice; at < until; at += slice) world.run_until(at);
  world.run_until(until);
  return world.trace().records();
}

std::vector<TraceRecord> with_label(const std::vector<TraceRecord>& records, const std::string& label) {
  std::vector<TraceRecord> out;
  std::ranges::copy_if(records, std::back_inserter(out), [&](const TraceRecord& r) { return r.label == label; });
  return out;
}

std::vector<std::string> logged(const std::vector<TraceRecord>& records) {
  std::vector<std::string> out;
  for (const TraceRecord& record : with_label(records, "log")) out.push_back(record.text.value());
  return out;
}

}  // namespace

// ── The board ─────────────────────────────────────────────────────────

TEST_CASE("a raw image boots at EL1 with a device tree, on either GIC") {
  for (const std::string gic : {"2", "3"}) {
    Bench bench(standin(gic));
    bench.run_until(milliseconds(5));
    CHECK(bench.text() == "stand-in: gic v" + gic + ", device tree\n");
    CHECK(bench.board.asleep_since().has_value());
  }
}

TEST_CASE("it also boots as firmware, given with bios or in a flash drive") {
  // With firmware, `virt` has a PL061 only without ACPI.
  Spec bios = standin("3,acpi=off");
  bios.bios = std::exchange(bios.kernel, std::nullopt);
  Bench from_bios(std::move(bios));
  from_bios.run_until(milliseconds(5));
  CHECK(from_bios.text() == "stand-in: gic v3, no device tree\n");

  const fs::path flash = fs::path(STANDIN_IMAGE).replace_extension("flash");
  fs::copy_file(STANDIN_IMAGE, flash, fs::copy_options::overwrite_existing);
  fs::resize_file(flash, 64 << 20);  // the size of the machine's flash; mostly a hole
  Spec pflash = standin("3,acpi=off");
  pflash.kernel.reset();
  pflash.drives.push_back({.file = flash, .device = "pflash"});
  Bench from_flash(std::move(pflash));
  from_flash.run_until(milliseconds(5));
  CHECK(from_flash.text() == "stand-in: gic v3, no device tree\n");
  fs::remove(flash);
}

TEST_CASE("the guest stops exactly at the horizon, busy or idle") {
  Bench bench;
  bench.run_until(1'234'567);
  CHECK(bench.board.now() == 1'234'567);
  bench.type("b");
  bench.run_until(2'000'001);
  CHECK_FALSE(bench.board.asleep_since().has_value());
  for (const Time step : {1, 2, 3, 17, 99'999, 100'000, 100'001, 7}) {
    const Time horizon = bench.board.now() + step;
    bench.run_until(horizon);
    CHECK(bench.board.now() == horizon);
  }
}

TEST_CASE("with longer instructions, it passes the horizon by less than one") {
  Spec spec = standin();
  spec.icount_shift = 5;
  Bench bench(std::move(spec));
  bench.run_until(milliseconds(5));
  bench.type("b");
  for (Time horizon = milliseconds(6); horizon < milliseconds(7); horizon += 100'003) {
    bench.board.run(horizon);
    if (bench.board.has_outputs()) {
      bench.board.take_outputs();
      continue;
    }
    CHECK(bench.board.now() >= horizon);
    CHECK(bench.board.now() - horizon < 32);
  }
}

// The loop takes two instructions of 1 ns each.
int64_t loops_left_at(Time at, Time slice) {
  Bench bench;
  bench.run_until(milliseconds(2), slice);
  bench.type("b");
  bench.run_until(at, slice);
  bench.sent.clear();
  bench.type("n");
  bench.run_until(at + microseconds(200), slice);
  return std::stoll(bench.text(), nullptr, 16);
}

TEST_CASE("an input interrupts a busy guest at an exact instruction, however the run is sliced") {
  const int64_t loops = loops_left_at(milliseconds(3), costar::kNever);
  CHECK(loops_left_at(milliseconds(3), costar::kNever) == loops);
  CHECK(loops_left_at(milliseconds(3), 7'777) == loops);
  CHECK(loops_left_at(milliseconds(3), 130'001) == loops);
  CHECK(loops_left_at(milliseconds(3) + 1000, costar::kNever) == loops - 500);
  CHECK(loops_left_at(milliseconds(3) + 1002, 50'000) == loops - 501);
}

TEST_CASE("what the guest sends, and when, repeats exactly and doesn't depend on slicing") {
  const auto session = [](Time slice) {
    Bench bench;
    bench.run_until(milliseconds(2), slice);
    bench.type("tb");
    bench.board.send(kUart, frame("Costar"));
    bench.run_until(milliseconds(4), slice);
    bench.board.set_levels(kGpio, 2);
    bench.type("cg");
    bench.board.send(kCan, {0x00, 0x00, 0x07, 0xff, 3, 1, 2, 3});
    bench.run_until(milliseconds(9), slice);
    return std::pair(bench.sent, bench.board.fingerprint());
  };
  const auto [sent, fingerprint] = session(costar::kNever);
  for (int i = 0; i < 4; ++i) CHECK(session(costar::kNever) == std::pair(sent, fingerprint));
  CHECK(session(33'333).first == sent);
  CHECK(session(milliseconds(1)).first == sent);
}

TEST_CASE("the guest's own clock agrees") {
  Bench bench;
  bench.run_until(milliseconds(2));
  bench.sent.clear();
  bench.type("m");
  bench.run_until(milliseconds(3));
  const uint64_t first = std::stoull(bench.text(), nullptr, 16);
  bench.run_until(seconds(2) + milliseconds(2));
  bench.sent.clear();
  bench.type("m");
  bench.run_until(seconds(3));
  const uint64_t counted = std::stoull(bench.text(), nullptr, 16) - first;  // at 62.5 MHz
  CHECK(counted == 125'000'000);
}

TEST_CASE("idle time is skipped") {
  Bench bench;
  bench.run_until(milliseconds(5));
  const uint64_t before = bench.board.settling_points();
  bench.run_until(seconds(100'000));
  CHECK(bench.board.now() == seconds(100'000));
  CHECK(bench.board.settling_points() - before < 10);
}

TEST_CASE("what a guest sends leaves within a quantum") {
  for (const Time quantum : {microseconds(10), microseconds(500)}) {
    Spec spec = standin();
    spec.quantum = quantum;
    Bench bench(std::move(spec));
    bench.run_until(milliseconds(2));
    bench.type("b");
    bench.run_until(milliseconds(3));
    CHECK(bench.sent.back().text == "busy\n");
    CHECK(bench.sent.back().at > milliseconds(2));
    CHECK(bench.sent.back().at <= milliseconds(2) + quantum);
  }
}

TEST_CASE("serial ports, GPIO lines and CAN frames, both ways") {
  Bench bench;
  bench.run_until(milliseconds(2));
  bench.sent.clear();
  bench.board.send(kUart, frame("Costar"));
  bench.type("g");
  bench.run_until(milliseconds(3));
  CHECK(bench.text(kUart) == "cOSTAR");
  CHECK(bench.text(kGpio) == "1");
  bench.board.set_levels(kGpio, 2);
  bench.run_until(milliseconds(4));
  bench.board.set_levels(kGpio, 0);
  bench.type("g");
  bench.run_until(milliseconds(5));
  CHECK(bench.text(kGpio) == "10");
  bench.board.send(kCan, {0x00, 0x00, 0x07, 0xff, 3, 0x0a, 0x0b, 0x0c});
  bench.type("c");
  bench.run_until(milliseconds(6));
  CHECK(bench.text(kCan) == std::string("\0\0\x01\x23\x02\xca\xfe", 7));
  CHECK(bench.text() == "pin 1\npin 0\ncan 7ff 0a0b0c\n");
}

TEST_CASE("CPUs take turns, and repeat too") {
  const auto fingerprint = [] {
    Spec spec = standin();
    spec.cpus = 2;
    Bench bench(std::move(spec));
    bench.run_until(milliseconds(2));
    bench.type("b");
    bench.run_until(milliseconds(9));
    CHECK(contains(bench.text(), "busy\ndone\n"));
    return bench.board.fingerprint();
  };
  CHECK(fingerprint() == fingerprint());
}

// ── Its life ──────────────────────────────────────────────────────────

TEST_CASE("a guest powers off, resets or panics") {
  const auto ending_of = [](const std::string& command) {
    Bench bench;
    bench.run_until(milliseconds(2));
    bench.type(command);
    bench.run_until(milliseconds(9));
    CHECK_FALSE(bench.board.alive());
    CHECK(bench.board.now() < milliseconds(3));
    CHECK(children().empty());
    return bench.board.ending();
  };
  CHECK(ending_of("o") == Board::Ending::PowerOff);
  CHECK(ending_of("r") == Board::Ending::Reset);
  CHECK(ending_of("p") == Board::Ending::Panic);
}

TEST_CASE("QEMU ends at once when the guest does, though a CPU executes on") {
  Spec spec = standin();
  spec.cpus = 2;
  Bench bench(std::move(spec));
  bench.run_until(milliseconds(2));
  bench.type("so");
  const auto began = std::chrono::steady_clock::now();
  bench.run_until(milliseconds(9));
  CHECK(bench.board.ending() == Board::Ending::PowerOff);
  CHECK(children().empty());
  // Not after waiting for CPU 1 to sleep, which it never does.
  CHECK(std::chrono::steady_clock::now() - began < std::chrono::seconds(3));
}

TEST_CASE("a board that goes leaves no process and no open file") {
  const ptrdiff_t files = open_files();
  {
    Spec spec = standin();
    spec.drives.push_back({.file = STANDIN_IMAGE});
    Bench bench(std::move(spec));
    bench.run_until(milliseconds(2));
    CHECK(children().size() == 1);
    bench.board.power_off();
    CHECK(children().empty());
    bench.board.power_on(milliseconds(2));
    bench.run_until(milliseconds(4));
    CHECK(children().size() == 1);
  }
  CHECK(children().empty());
  CHECK(open_files() == files);
}

TEST_CASE("errors say what QEMU said, and leave nothing behind") {
  const ptrdiff_t files = open_files();
  const auto error_with = [](auto change) {
    Spec spec = standin();
    change(spec);
    return error_of([&] { Bench(std::move(spec)).run_until(milliseconds(5)); });
  };
  CHECK(contains(error_with([](Spec& s) { s.system = "pdp11"; }), "qemu-system-pdp11 is not in"));
  CHECK(contains(error_with([](Spec& s) { s.binary = "/nowhere/qemu"; }), "can't run /nowhere/qemu: No such file"));
  CHECK(contains(error_with([](Spec& s) { s.machine = "toaster"; }), "QEMU ended: exit status 1\n"));
  CHECK(contains(error_with([](Spec& s) { s.machine = "toaster"; }), "unsupported machine type"));
  CHECK(contains(error_with([](Spec& s) { s.kernel = "/nowhere/kernel"; }), "/nowhere/kernel"));
  CHECK(contains(error_with([](Spec& s) { s.drives.push_back({.file = "/nowhere/disk"}); }), "/nowhere/disk"));
  CHECK(contains(error_with([](Spec& s) { s.attachments.push_back({"third", Attachment::Kind::Serial}); }),
                 "fewer UARTs than its serial devices"));
  CHECK(contains(error_with([](Spec& s) { s.attachments[kGpio].model = "sifive_soc.gpio"; }), "no sifive_soc.gpio"));
  // Held by a debugger that never lets it go, it doesn't answer.
  CHECK(contains(error_with([](Spec& s) {
                   s.args.push_back("-S");
                   s.patience = std::chrono::seconds(1);
                 }),
                 "no answer in 1 s"));
  CHECK(children().empty());
  CHECK(open_files() == files);
}

TEST_CASE("a QEMU that crashes is an error") {
  Bench bench;
  bench.run_until(milliseconds(2));
  REQUIRE(children().size() == 1);
  kill(children().front(), SIGSEGV);
  const std::string error = error_of([&] { bench.run_until(seconds(1)); });
  CHECK(contains(error, "QEMU ended: signal 11"));
  CHECK_FALSE(bench.board.powered());
  CHECK(children().empty());
}

// ── In a world ────────────────────────────────────────────────────────

TEST_CASE("power inputs, and a guest that resets, powers off or panics, are in the trace") {
  const auto records =
      run(kStandinMachine + typed(2, "r") + input(4, "\"\npower = \"off\"") + input(5, ".uart\"\ndeliver = \"lost\"") +
              input(6, "\"\npower = \"on\"") + typed(8, "p") + input(9, "\"\npower = \"off\"") +
              input(9, "\"\npower = \"on\"") + typed(11, "o") + typed(12, "m"),
          milliseconds(15));
  std::vector<std::string> life;
  for (const TraceRecord& record : records) {
    if (record.label != "log" && record.label != "tx") {
      life.push_back(std::format("{} {} {} {}", record.at / milliseconds(1), record.label, record.value,
                                 record.text.value()));
    }
  }
  const std::vector<std::string> expected{
      "2 rx 1 console 72", "2 reset 0 ",  "4 power 0 ",         "5 drop 4 uart", "6 power 1 ",
      "8 rx 1 console 70", "8 panic 0 ",  "9 power 0 ",         "9 power 1 ",             "11 rx 1 console 6f",
      "11 stop 0 ",        "12 rx 1 console 6d"};
  CHECK(life == expected);
  CHECK(logged(records) == std::vector<std::string>(4, "stand-in: gic v3, device tree"));
}

TEST_CASE("GPIO is a register device: 0 reads what the guest sees, 1 what it drives") {
  World world;
  costar::build_world(scenario(kStandinMachine + input(2, ".gpio\"\nregister = 0\nvalue = 2") + typed(3, "g")), world);
  world.run_until(milliseconds(5));
  CHECK(world.machine(0).reg_read(world.machine(0).devices().find("gpio"), 1) == 1);
  CHECK(logged(world.trace().records()).back() == "pin 1");
}

TEST_CASE("a world with a guest repeats, however it is sliced") {
  const std::string text = kStandinMachine + typed(2, "tb") + typed(3, "n") + typed(4, "cg") + typed(7, "r");
  const auto records = run(text, milliseconds(12));
  CHECK(records.size() > 15);
  CHECK(run(text, milliseconds(12)) == records);
  CHECK(run(text, milliseconds(12), microseconds(77)) == records);
}

std::string two_guests(const std::string& latency) {
  std::string second = kStandinMachine;
  second.replace(second.find("\"standin\""), 9, "\"other\"");
  return kStandinMachine + second + "[[wire]]\nendpoints = [\"standin.can\", \"other.can\"]\nlatency_us = " + latency +
         "\n" + typed(3, "cb") + "[[input]]\nat_ms = 3\ntarget = \"other.console\"\ndeliver = \"bc\"\n";
}

TEST_CASE("guests on a wire keep within its latency of each other") {
  const auto records = run(two_guests("30"), milliseconds(8));
  const auto sent = with_label(records, "tx");
  const auto received = with_label(records, "rx");
  int frames = 0;
  for (const TraceRecord& rx : received) {
    if (!rx.text.value().starts_with("can")) continue;
    ++frames;
    CHECK(std::ranges::any_of(sent, [&](const TraceRecord& tx) {
      return tx.text == rx.text && tx.machine != rx.machine && tx.at + microseconds(30) == rx.at;
    }));
  }
  CHECK(frames == 2);
  CHECK(run(two_guests("30"), milliseconds(8), microseconds(13)) == records);
}

TEST_CASE("a frame over a wire that takes no time reaches a guest at the next quantum") {
  const auto records = run("quantum_us = 50\n" + two_guests("0"), milliseconds(5));
  const auto received = with_label(records, "rx");
  const auto frames = std::ranges::count_if(received,
                                             [](const TraceRecord& rx) { return rx.text.value().starts_with("can"); });
  CHECK(frames == 2);
  for (const TraceRecord& rx : received) {
    if (rx.text.value().starts_with("can")) CHECK(rx.at % microseconds(50) == 0);
  }
}

TEST_CASE("a world skips the time in which its guest sleeps") {
  World world;
  costar::build_world(scenario(kStandinMachine), world);
  world.run_until(milliseconds(5));
  CHECK(world.quiescent());
  world.at(seconds(100'000), [&world] { world.machine(0).deliver("console", frame("m")); });
  world.run_until(seconds(100'001));
  // It prints the low half of its counter, which runs at 62.5 MHz.
  const auto counter = static_cast<uint32_t>(std::stoul(logged(world.trace().records()).back(), nullptr, 16));
  CHECK(counter - static_cast<uint32_t>(uint64_t{100'000} * 62'500'000) < 1000);
}

TEST_CASE("a QEMU that crashes is its machine's failure, and the others go on") {
  World world;
  costar::build_world(scenario(kStandinMachine + "[[machine]]\nname = \"host\"\ndevices = [{ name = \"link\", kind = "
                               "\"channel\" }]\n[[input]]\nat_ms = 6\ntarget = \"host.link\"\nsend = \"hello\"\n" +
                               typed(5, "m") + input(7, "\"\npower = \"reset\"") + typed(9, "m")),
                      world);
  world.run_until(milliseconds(4));
  REQUIRE(children().size() == 1);
  kill(children().front(), SIGSEGV);
  world.run_until(milliseconds(6));
  REQUIRE(world.failures().size() == 1);
  CHECK(world.failures()[0].machine == 0);
  CHECK(contains(world.failures()[0].why, "QEMU ended: signal 11"));
  CHECK(world.machine(0).cpu().state() == costar::Cpu::State::Exited);
  CHECK(world.trace().for_machine(1).size() == 1);
  CHECK(children().empty());
  world.run_until(milliseconds(10));  // switched off and on, it works again
  CHECK(logged(world.trace().records()).size() == 3);
}

// ── Beside other machines ─────────────────────────────────────────────

// A guest, a FreeRTOS image built for the host, and a target binary on the toy
// chip.  FreeRTOS shouts back what it sees on the guest's console, which the
// guest ignores.  The target sends a byte, and each of the two answers the
// other's from then on.
Scenario every_kind_of_machine() {
  const std::string toy_file = toy::echo(true).write("beside_a_guest").string();
  const costar::BoardSource boards{
      .load = [](const std::string&, const std::vector<fs::path>&) { return toy::board(10'000'000); },
      .types = &toy::types()};
  return costar::parse_scenario(kStandinMachine + "[[machine]]\nname = \"rtos\"\nimage = \"" ECHO_IMAGE "\"\n" + R"(
devices = [{ name = "uart", kind = "channel", irq = 1 }]
[[machine]]
name = "target"
board = "toy"
image = ")" + toy_file + R"("
[[wire]]
endpoints = ["standin.console", "rtos.uart"]
bits_per_second = 1_000_000
[[wire]]
endpoints = ["standin.uart", "target.uart"]
latency_us = 20
)" + typed(3, "tb") + typed(4, "n"),
                                "test.toml", {fs::path(STANDIN_IMAGE).parent_path()}, {}, boards);
}

TEST_CASE("a guest works beside an image built for the host and a target binary") {
  const auto outcome = [](Time slice) {
    World world;
    costar::build_world(every_kind_of_machine(), world);
    for (Time at = slice; at < milliseconds(8); at += slice) world.run_until(at);
    world.run_until(milliseconds(8));
    CHECK(world.failures().empty());
    return std::pair(world.steps(), std::vector<TraceRecord>(world.trace().records()));
  };
  const auto whole = outcome(milliseconds(8));
  const std::vector<TraceRecord>& records = whole.second;
  CHECK(std::ranges::is_sorted(records, {}, [](const TraceRecord& r) { return std::pair(r.at, r.machine); }));

  const auto count = [&](uint32_t machine, const std::string& label, const std::string& text) {
    return std::ranges::count_if(records, [&](const TraceRecord& r) {
      return r.machine == machine && r.label == label && r.text.value().starts_with(text);
    });
  };
  // The target's first byte came before the guest listened.
  CHECK(count(2, "tx", "uart 01") >= 1);
  CHECK(count(1, "tx", "uart 5354414e442d494e") == 1);  // STAND-IN
  // What one sent, the other got 20 us later.
  for (const auto& [from, to] : {std::pair(0u, 2u), std::pair(2u, 0u)}) {
    for (const TraceRecord& sent : records) {
      if (sent.machine != from || sent.label != "tx" ||
          !sent.text.value().starts_with("uart") || sent.at > milliseconds(7)) continue;
      CHECK(std::ranges::any_of(records, [&](const TraceRecord& got) {
        return got.machine == to && got.label == "rx" && got.text == sent.text && got.at == sent.at + microseconds(20);
      }));
    }
  }
  for (const Time slice : {milliseconds(1), microseconds(83)}) CHECK(outcome(slice) == whole);
}

TEST_CASE("a session with every kind of machine seeks and clones by running it again") {
  const auto run_to = [](Session& s, Time until) {
    s.run(until);
    return s.stopped().get();
  };
  const auto trace_of = [](Session& s) {
    Session::TraceCursor cursor;
    return s.wait_trace(cursor, std::chrono::seconds(10)).value();
  };
  Session session(every_kind_of_machine(), {});
  run_to(session, microseconds(3300));
  session.input({.kind = costar::Input::Kind::Deliver, .at = 0, .target = {2, "uart"}, .data = {40}});
  run_to(session, milliseconds(6));
  const auto whole = trace_of(session);
  const auto clone = session.clone();
  CHECK(trace_of(*clone) == whole);
  session.seek(microseconds(3700));
  CHECK(trace_of(session).size() < whole.size());
  run_to(session, milliseconds(6));
  CHECK(trace_of(session) == whole);
  run_to(session, milliseconds(7));
  run_to(*clone, milliseconds(7));
  CHECK(trace_of(session) == trace_of(*clone));
}

TEST_CASE("a session with a guest seeks and clones by running it again") {
  Session session(scenario(kStandinMachine + typed(2, "tb") + typed(3, "n")), {});
  const auto run_to = [](Session& s, Time until) {
    s.run(until);
    return s.stopped().get();
  };
  const auto trace_of = [](Session& s) {
    Session::TraceCursor cursor;
    return s.wait_trace(cursor, std::chrono::seconds(10)).value();
  };
  run_to(session, microseconds(3500));
  session.input({.kind = costar::Input::Kind::Deliver, .at = 0, .target = {0, "console"}, .data = frame("n")});
  run_to(session, milliseconds(8));
  const auto whole = trace_of(session);
  CHECK(logged(whole).size() == 8);

  const auto clone = session.clone();
  CHECK(trace_of(*clone) == whole);
  session.seek(microseconds(3700));
  CHECK(trace_of(session).size() < whole.size());
  run_to(session, milliseconds(8));
  CHECK(trace_of(session) == whole);
}

// ── Scenario files ────────────────────────────────────────────────────

TEST_CASE("scenario mistakes are errors when the scenario is loaded") {
  const auto error_with = [](const std::string& from, const std::string& to) {
    std::string text = kStandinMachine;
    text.replace(text.find(from), from.size(), to);
    return error_of([&] { scenario(text); });
  };
  CHECK(contains(error_with("standin.bin", "nothing.bin"), "'nothing.bin' not found"));
  CHECK(contains(error_with("memory_mb", "memory"), "memory"));
  CHECK(contains(error_with("\"pl061\"", "\"serial\""), "pl061 for registers"));
  CHECK(contains(error_with(", qemu = \"kvaser_pci\"", ""), "qemu"));
  CHECK(contains(error_with("\"kvaser_pci\"", "\"kvaser_pci\", console = true"), "only a serial port"));
  CHECK(contains(error_with("\"kvaser_pci\"", "\"kvaser_pci\", irq = 3"), "have no irq"));
  CHECK(contains(error_with("args =", "ns_per_instruction = 3\nargs ="), "power of 2"));
  CHECK(contains(error_with("args =", "quantum_ns = 5\nargs ="), "quantum must be"));
  CHECK(contains(error_with("[machine.qemu]", "stack_check = true\n[machine.qemu]"), "stack_check"));
  CHECK(contains(error_with("[machine.qemu]", "cpu = { ns_per_block = 10 }\n[machine.qemu]"), "cpu"));
  CHECK(contains(error_with("[machine.qemu]", "image = \"standin.bin\"\n[machine.qemu]"),
                 "image doesn't go with qemu"));
}

// Without a QEMU that costar can use, exits as CTest's SKIP_RETURN_CODE.
int main(int argc, char** argv) {
  const std::string error = error_of([] { Board(standin(), "standin").power_on(0); });
  if (contains(error, "QEMU 9.0 or later")) {
    std::cout << "skipped: " << error << "\n";
    return 77;
  }
  return doctest::Context(argc, argv).run();
}

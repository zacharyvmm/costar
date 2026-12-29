// The virtual CPU's interrupts and an image's libc, without an RTOS
// (firmware/bare_probe).
#include <doctest/doctest.h>

#ifdef __linux__
#include <sched.h>
#include <sys/stat.h>
#endif

#include <chrono>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <format>
#include <fstream>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "costar/image.hpp"
#include "costar/irq.hpp"
#include "costar/os.hpp"
#include "costar/scenario.hpp"
#include "costar/session.hpp"
#include "costar/world.hpp"

using costar::DeviceKind;
using costar::IrqSet;
using costar::IrqTimers;
using costar::kNever;
using costar::microseconds;
using costar::milliseconds;
using costar::Scenario;
using costar::Session;
using costar::TraceRecord;
using costar::World;

namespace {

using LabelledValue = std::pair<std::string, uint32_t>;

costar::Machine& add_probe(World& world, uint32_t probe) {
  costar::Machine& machine =
      world.add_machine(BARE_PROBE, {{.name = "probe", .kind = DeviceKind::Registers},
                                     {.name = "button", .kind = DeviceKind::Registers, .irq = 9}});
  machine.set_register("probe", 0, probe);
  return machine;
}

// What the firmware on `machine` traced.
std::vector<LabelledValue> traced(const std::vector<TraceRecord>& records, uint32_t machine = 0) {
  std::vector<LabelledValue> out;
  for (const TraceRecord& r : records) {
    const bool host_side = r.label == "set" || r.label == "power";
    if (r.machine == machine && !host_side) out.emplace_back(r.label, r.value);
  }
  return out;
}


}  // namespace

TEST_CASE("an IRQ set gives its lowest line first, across words") {
  IrqSet set;
  CHECK(set.empty());
  for (const unsigned irq : {255u, 64u, 63u, 0u, 64u}) set.add(irq);
  set.remove(0);
  std::vector<unsigned> lines;
  set.for_each([&](unsigned irq) { lines.push_back(irq); });
  CHECK(lines == std::vector<unsigned>{63, 64, 255});
  for (const unsigned irq : lines) CHECK(set.take_lowest() == irq);
  CHECK(set.empty());
}

TEST_CASE("IRQ timers know the earliest, however they are set, moved and cancelled") {
  IrqTimers timers;
  IrqSet pending;
  CHECK(timers.next() == kNever);
  timers.set(200, 30);
  timers.set(3, 10);
  CHECK(timers.next() == 10);
  timers.set(3, 40);  // later: the other is now the earliest
  CHECK(timers.next() == 30);
  timers.expire(29, pending);
  CHECK(pending.empty());
  timers.set(100, 30);
  timers.expire(30, pending);
  CHECK(pending.take_lowest() == 100);
  CHECK(pending.take_lowest() == 200);
  CHECK(pending.empty());
  CHECK(timers.next() == 40);
  timers.set(200, 50);
  timers.set(3, kNever);
  CHECK(timers.next() == 50);
  timers.set(200, kNever);
  CHECK(timers.next() == kNever);
}

TEST_CASE("software can pend an interrupt, on any of the lines") {
  World world;
  add_probe(world, 1);
  world.run();
  CHECK(traced(world.trace().records()) == std::vector<LabelledValue>{
                                               {"pended_masked", 0},
                                               {"isr_software", 0},
                                               {"isr_second", 0},
                                               {"unmasked", 0},
                                               {"isr_second", 0},
                                               {"pended_unmasked", 0},
                                               {"isr_last", 300},
                                               {"isr_timer", 400},
                                               {"slept", 500},
                                               {"stop", 0},
                                           });
}

TEST_CASE("interrupts come at their time during busy time, and the rest of it follows") {
  World world;
  costar::Machine& machine = add_probe(world, 2);
  world.at(milliseconds(3), [&] { machine.set_register("button", 0, 1); });
  world.run();
  CHECK(traced(world.trace().records()) == std::vector<LabelledValue>{
                                               {"isr_timer", 1500},
                                               {"isr_device", 3000},
                                               {"poll_done", 5000},
                                               {"masked_poll_done", 7000},
                                               {"isr_timer", 7000},  // due at 6000, masked until now
                                               {"isr_slow_done", 7150},
                                               {"isr_timer", 7150},  // due at 7110, during that ISR
                                               {"interrupted_poll_done", 8050},
                                               {"stop", 0},
                                           });
}

TEST_CASE("every machine and every boot has its own libc state") {
  // glibc's first values, whatever the host's libc (Windows' rand() has 15 bits of them).
  const std::vector<LabelledValue> fresh = {
      {"rand", 1804289383 & RAND_MAX}, {"random", 846930886}, {"lrand48", 0}, {"strtok", 7}, {"year", 1970}, {"time_ms", 0},
      {"rand", 1681692777 & RAND_MAX}, {"random", 1714636915}, {"lrand48", 2116118}, {"strtok", 8}, {"year", 1971}, {"time_ms", 1},
      {"seeded_by_time", 1804289383 & RAND_MAX}, {"stop", 0}};
  World world;
  costar::Machine& a = add_probe(world, 3);
  add_probe(world, 3);
  world.at(milliseconds(1) / 2, [] { std::srand(7), std::rand(); });  // the host's own
  world.run();
  CHECK(traced(world.trace().records(), 0) == fresh);
  CHECK(traced(world.trace().records(), 1) == fresh);
  a.power_off();
  a.power_on();
  world.run();
  std::vector<LabelledValue> rebooted = traced(world.trace().records(), 0);
  rebooted.erase(rebooted.begin(), rebooted.begin() + static_cast<long>(fresh.size()));
  // The clock went on: it is the world's.
  std::vector<LabelledValue> expected = fresh;
  expected[5].second = 2;
  expected[11].second = 3;
  CHECK(rebooted == expected);
}

TEST_CASE("a seek and a clone repeat firmware that uses libc's hidden state") {
  Scenario scenario;
  scenario.name = "libc";
  scenario.machines.push_back({.name = "a",
                               .image = BARE_PROBE,
                               .devices = {{.name = "probe", .kind = DeviceKind::Registers}}});
  scenario.inputs.push_back(
      {.kind = costar::Input::Kind::SetRegister, .at = 0, .target = {0, "probe"}, .reg = 0, .value = 3});
  Session session(scenario, {});
  const auto trace_of = [](Session& s) {
    Session::TraceCursor cursor;
    return traced(s.wait_trace(cursor, std::chrono::seconds(5)).value());
  };
  session.run(milliseconds(5));
  static_cast<void>(session.stopped().get());
  const std::vector<LabelledValue> first = trace_of(session);
  CHECK(first.size() == 14);
  session.seek(milliseconds(5));
  CHECK(trace_of(session) == first);
  CHECK(trace_of(*session.clone()) == first);
}

#ifndef _WIN32
TEST_CASE("an image's calendar time is virtual, and UTC wherever costar runs") {
  const char* outer = std::getenv("TZ");
  const std::string saved = outer == nullptr ? "" : outer;
  setenv("TZ", "EST5", 1);
  tzset();
  World world;
  add_probe(world, 10);
  world.run();
  outer == nullptr ? unsetenv("TZ") : setenv("TZ", saved.c_str(), 1);
  tzset();
  CHECK(world.trace().records()[2].text == "Fri Jan  2 00:00:00 1970");
  CHECK(traced(world.trace().records()) ==
        std::vector<LabelledValue>{{"mktime", 86400}, {"log", 0}, {"timespec_get", TIME_UTC}, {"ms", 1500}, {"stop", 0}});
}
#endif

TEST_CASE("an image's time zone isn't the host's") {
#ifdef _WIN32
  _putenv_s("TZ", "EST5");
  _tzset();
#else
  const char* outer = std::getenv("TZ");
  const std::string saved = outer == nullptr ? "" : outer;
  setenv("TZ", "EST5", 1);
  tzset();
#endif
  World world;
  add_probe(world, 12);
  world.run();
  std::vector<std::string> texts;
  for (const TraceRecord& record : world.trace().records()) {
    if (record.label == "log") texts.push_back(record.text.value());
  }
#ifdef _WIN32
  _putenv_s("TZ", "");
  _tzset();
  CHECK(texts == std::vector<std::string>{"1971 31536000 000031536000 %s", "GMT +0000"});
#else
  outer == nullptr ? unsetenv("TZ") : setenv("TZ", saved.c_str(), 1);
  tzset();
  CHECK(texts == std::vector<std::string>{"1971 31536000 000031536000 %s", "GMT +0000", "GMT"});
  CHECK(traced(world.trace().records()).at(2) == LabelledValue{"timezone", 0});
#endif
}

TEST_CASE("an image's entropy differs between machines and boots, and not between runs") {
  const auto drawn = [] {
    World world;
    costar::Machine& a = add_probe(world, 11);
    add_probe(world, 11);
    world.at(milliseconds(1), [&a] { a.power_off(), a.power_on(); });
    world.run();
    std::vector<uint32_t> values;
    for (const TraceRecord& record : world.trace().records()) {
      if (record.label == "entropy") values.push_back(record.value);
    }
    return values;
  };
  const std::vector<uint32_t> values = drawn();
  REQUIRE(values.size() == 6);
  CHECK(std::set(values.begin(), values.end()).size() == values.size());
  CHECK(drawn() == values);
  CHECK(values[0] == 3295976986);  // the same on every host
}

TEST_CASE("libc functions costar can't give each image its own of stop the machine, saying so") {
  World world;
  add_probe(world, 8);
  world.run();
  const auto& records = world.trace().records();
  REQUIRE(records.size() == 3);
  CHECK(records[1].text.value().find("initstate()") != std::string::npos);
  CHECK(records[2] == TraceRecord{0, 0, "stop", 1});
}

#ifdef __linux__
TEST_CASE("of an image, only what the loader needs is copied") {
  namespace fs = std::filesystem;
  // An image with something at its end that no segment has.
  const std::string marker = "not for the loader";
  std::string image = (fs::temp_directory_path() / "costar-image-test-XXXXXX.so").string();
  costar::os::close_file(costar::os::create_unique_file(image));
  fs::copy_file(BARE_PROBE, image, fs::copy_options::overwrite_existing);
  std::ofstream(image, std::ios::binary | std::ios::app) << marker;
  std::string path = (fs::temp_directory_path() / "costar-image-test-XXXXXX.so").string();
  const int fd = costar::os::create_unique_file(path);
  REQUIRE(fd >= 0);
  CHECK(costar::os::copy_loaded_parts(image, fd));
  CHECK(fs::file_size(path) == fs::file_size(image));
  std::string end(marker.size(), '?');
  std::ifstream(path, std::ios::binary).seekg(-static_cast<std::streamoff>(end.size()), std::ios::end).read(end.data(), static_cast<std::streamsize>(end.size()));
  CHECK(end == std::string(marker.size(), '\0'));
  void* library = costar::os::load_library(path);
  CHECK(costar::os::library_symbol(library, COSTAR_IMAGE_ATTACH_SYMBOL) != nullptr);
  costar::os::unload_library(library);

  // Files that the loader will complain about are copied whole, for its message.
  CHECK_FALSE(costar::os::copy_loaded_parts(__FILE__, fd));
  CHECK_FALSE(costar::os::copy_loaded_parts("/nonexistent/firmware.so", fd));
  // Nobody writes to this pipe: it must not be waited for.
  fs::remove(image);
  REQUIRE(mkfifo(image.c_str(), 0600) == 0);
  CHECK_FALSE(costar::os::copy_loaded_parts(image, fd));
  CHECK_THROWS(costar::Image(fs::path(image)));
  costar::os::close_file(fd);
  fs::remove(path);
  fs::remove(image);
}

TEST_CASE("the processors costar uses are those it is allowed") {
  namespace fs = std::filesystem;
  // Room for every processor the kernel can have, or it refuses to tell.
  constexpr size_t kMost = 1 << 16;
  using Set = std::vector<unsigned long>;
  const size_t size = CPU_ALLOC_SIZE(kMost);
  const auto as_set = [](Set& set) { return reinterpret_cast<cpu_set_t*>(set.data()); };
  Set before(size / sizeof(unsigned long));
  REQUIRE(sched_getaffinity(0, size, as_set(before)) == 0);
  CHECK(costar::os::usable_processors() >= 1);
  CHECK(costar::os::usable_processors() <= static_cast<unsigned>(CPU_COUNT_S(size, as_set(before))));
  Set one(before.size());
  size_t cpu = 0;
  while (!CPU_ISSET_S(cpu, size, as_set(before))) ++cpu;
  CPU_SET_S(cpu, size, as_set(one));
  REQUIRE(sched_setaffinity(0, size, as_set(one)) == 0);
  CHECK(costar::os::usable_processors() == 1);
  REQUIRE(sched_setaffinity(0, size, as_set(before)) == 0);
}

TEST_CASE("the processors costar uses are those its control groups allow") {
  namespace fs = std::filesystem;
  std::string base = (fs::temp_directory_path() / "costar-quota-test-XXXXXX").string();
  REQUIRE(mkdtemp(base.data()) != nullptr);
  const fs::path root = fs::path(base) / "a mount";  // mountinfo writes the space as \040
  fs::create_directories(root / "a/b");
  const auto limit = [&](const char* group, const char* text) { std::ofstream(root / group / "cpu.max") << text; };
  const auto mount = [&](const char* shown, const char* type = "cgroup2 cgroup2 rw", int id = 49, int parent = 46) {
    return std::format("{} {} 0:32 {} {}/a\\040mount rw,nosuid shared:7 master:1 - {}\n", id, parent, shown, base, type);
  };
  const auto quota = [](const std::string& mounts, const std::string& groups) {
    std::istringstream mountinfo("22 1 8:1 / / rw - ext4 /dev/root rw\n" + mounts);
    std::istringstream cgroup(groups);
    return costar::os::processor_quota(mountinfo, cgroup);
  };
  CHECK(quota("", "0::/a/b\n") == 0);  // nothing to see
  CHECK(quota(mount("/"), "0::/a/b\n") == 0);
  limit("a/b", "max 100000\n");
  CHECK(quota(mount("/"), "0::/a/b\n") == 0);
  limit("a", "350000 100000\n");
  CHECK(quota(mount("/"), "0::/a/b\n") == 3);  // a limit holds for the groups below
  limit("a/b", "50000 100000\n");
  CHECK(quota(mount("/"), "0::/a/b\n") == 1);
  CHECK(quota(mount("/"), "0::/a\n") == 3);
  CHECK(quota(mount("/"), "0::/\n") == 0);
  limit(".", "200000 100000\n");
  CHECK(quota(mount("/"), "0::/\n") == 2);

  // A container that sees its own part of the hierarchy only, by its outer name.
  limit("a/b", "100000 100000\n");
  limit("a", "max 100000\n");
  CHECK(quota(mount("/docker"), "0::/docker\n") == 2);
  CHECK(quota(mount("/docker"), "0::/docker/a/b\n") == 1);
  // Of several mounts at a point, the one on top is there, wherever it is in the list.
  const std::string below = mount("/");
  const std::string above = mount("/docker", "cgroup2 cgroup2 rw", 50, 49);
  CHECK(quota(below + above, "0::/docker/a/b\n") == 1);
  CHECK(quota(above + below, "0::/docker/a/b\n") == 1);
  CHECK(quota(above + below, "0::/a/b\n") == 1);  // not to be seen
  CHECK(quota(below + mount("/", "tmpfs tmpfs rw", 50, 49), "0::/a/b\n") == 0);
  // A namespace with the mount from outside: nobody can tell which group it is.
  CHECK(quota(mount("/../.."), "0::/\n") == 1);
  CHECK(quota(mount("/docker"), "0::/docker2\n") == 1);
  CHECK(quota(mount("/"), "0::/../a\n") == 1);
  CHECK(quota(mount("/"), "0::/..a\n") == 2);  // a name like any other

  // Version 1, alone and beside version 2 for other controllers.
  const auto limit1 = [&](const char* group, const char* most) {
    std::ofstream(root / group / "cpu.cfs_quota_us") << most;
    std::ofstream(root / group / "cpu.cfs_period_us") << "50000\n";
  };
  const std::string version1 = mount("/", "cgroup cgroup rw,cpu,cpuacct");
  const std::string groups = "5:memory:/m\n4:cpu,cpuacct:/a/b\n1:name=systemd:/s\n0::/s\n";
  limit1("a/b", "-1\n");
  CHECK(quota(version1, groups) == 0);
  limit1("a", "200000\n");
  CHECK(quota(version1, groups) == 4);
  limit1("a/b", "150000\n");
  CHECK(quota(version1, groups) == 3);
  CHECK(quota(mount("/", "cgroup cgroup rw,cpuset"), groups) == 0);
  fs::remove_all(base);
}
#endif

TEST_CASE("an image that can't be copied leaves no temporary file behind") {
  namespace fs = std::filesystem;
#ifdef _WIN32
  constexpr const char* kVariable = "TMP";
  const auto set = [](const char* value) { _putenv_s(kVariable, value); };  // "" removes it
#else
  constexpr const char* kVariable = "TMPDIR";
  const auto set = [](const char* value) { *value ? setenv(kVariable, value, 1) : unsetenv(kVariable); };
#endif
  const char* outer = std::getenv(kVariable);
  const std::string saved = outer == nullptr ? "" : outer;
  std::string dir = (fs::temp_directory_path() / "costar-image-test-XXXXXX").string();
  REQUIRE(mkdtemp(dir.data()) != nullptr);
  set(dir.c_str());
  CHECK_THROWS(costar::Image(fs::path("/nonexistent/firmware.so")));
  CHECK_THROWS(costar::Image(fs::path("/")));                  // not a file
  CHECK_THROWS(costar::Image(fs::path(__FILE__)));             // copied, but not an image
  CHECK(fs::is_empty(dir));
  set(saved.c_str());
  fs::remove_all(dir);
}

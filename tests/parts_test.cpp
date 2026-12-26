#include <doctest/doctest.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "costar_i2c.h"
#include "costar_spi.h"
#include "costar/part_file.hpp"
#include "costar/part_script.hpp"
#include "costar/scenario.hpp"
#include "costar/world.hpp"

using costar::Expression;
using costar::Frame;
using costar::microseconds;
using costar::milliseconds;
using costar::Script;
using costar::ScriptNames;
using costar::Time;
using costar::Value;
namespace fs = std::filesystem;

namespace {

// ── Scripts ───────────────────────────────────────────────────────────

// Integers a and b, a real number r, a constant k, a timer t and a FIFO f of pairs.
class Names final : public ScriptNames {
 public:
  std::optional<Name> find_value(std::string_view name) const override {
    if (name == "a") return Name{0, false, true};
    if (name == "b.low") return Name{1, false, true};
    if (name == "r") return Name{2, true, true};
    if (name == "k") return Name{3, false, false};
    return std::nullopt;
  }
  std::optional<int> find_timer(std::string_view name) const override { return only(name == "t"); }
  std::optional<int> find_fifo(std::string_view name) const override { return only(name == "f"); }
  size_t fifo_width(int) const override { return 2; }

 private:
  static std::optional<int> only(bool found) { return found ? std::optional(0) : std::nullopt; }
};

class Memory final : public costar::ScriptMachine {
 public:
  Value get(int name) const override { return values[static_cast<size_t>(name)]; }
  void set(int name, Value value) override { values[static_cast<size_t>(name)] = value; }
  int64_t time_us() const override { return 42; }
  void start_timer(int, double microseconds) override { timer = microseconds; }
  void stop_timer(int) override { timer.reset(); }
  bool timer_runs(int) const override { return timer.has_value(); }
  int64_t fifo_count(int) const override { return static_cast<int64_t>(fifo.size()); }
  int64_t fifo_front(int, size_t value) const override { return fifo.empty() ? 0 : fifo.front().at(value); }
  void fifo_push(int, std::vector<int64_t> entry) override { fifo.push_back(std::move(entry)); }
  void fifo_pop(int) override { fifo.erase(fifo.begin()); }
  void fifo_clear(int) override { fifo.clear(); }
  void reset() override { values[0] = Value::of(int64_t{-1}); }

  std::vector<Value> values{Value::of(int64_t{6}), Value::of(int64_t{0x1F0}), Value::of(2.5), Value::of(int64_t{7})};
  std::optional<double> timer;
  std::vector<std::vector<int64_t>> fifo;
};

int64_t integer(const std::string& text) {
  const Expression expression(text, Names{});
  CHECK_FALSE(expression.real());
  return expression.evaluate(Memory{}).integer;
}
double real(const std::string& text) {
  const Expression expression(text, Names{});
  CHECK(expression.real());
  return expression.evaluate(Memory{}).number;
}
std::string error(const std::string& text) {
  try {
    Expression(text, Names{});
  } catch (const std::runtime_error& failure) {
    return failure.what();
  }
  return "";
}

}  // namespace

TEST_CASE("part scripts: expressions bind as in C, and know their types") {
  CHECK(integer("1 + 2 * 3 - 4") == 3);
  CHECK(integer("1 | 2 << 4 & 0xF0 ^ 1") == (1 | ((2 << 4 & 0xF0) ^ 1)));
  CHECK(integer("a == 6 && b.low != 0") == 1);
  CHECK(integer("~0 & 0b1010_0101") == 0xA5);
  CHECK(integer("-a % 4") == -2);
  CHECK(integer("!a + !0") == 1);
  CHECK(integer("a > 5 ? a < 6 ? 1 : 2 : 3") == 2);
  CHECK(integer("k >> 1 | (r > 2) << 8") == 0x103);
  CHECK(real("7 / 2") == 3.5);
  CHECK(real("a / 4 + 1") == 2.5);
  CHECK(real("a ? r : 0") == 2.5);
  CHECK(real("1e-3 * 2") == doctest::Approx(0.002));
  CHECK(integer("div(-7, 2)") == -3);
  // Halves go away from zero, and nothing is undefined.
  CHECK(integer("round(r)") == 3);
  CHECK(integer("round(-r)") == -3);
  CHECK(integer("floor(-r)") == -3);
  CHECK(integer("ceil(-r)") == -2);
  CHECK(integer("div(1, 0) + 1 % 0 + round(1 / 0)") == 0);
  CHECK(integer("1 << 64") == 0);
  CHECK(integer("round(1e300)") > int64_t{1} << 62);
  CHECK(integer("clamp(-200, -128, 127) + max(1, 2) * min(3, 4) + abs(-5)") == -128 + 6 + 5);
  CHECK(real("clamp(r, 0, 1)") == 1.0);
  CHECK(integer("signed(0xFFE, 12)") == -2);
  CHECK(integer("bits(b.low, 4, 4)") == 0xF);
  CHECK(integer("bcd(59) + unbcd(0x59)") == 0x59 + 59);
  CHECK(integer("crc8(0xBEEF, 2, 0x31, 0xFF)") == 0x92);  // the SHT3x datasheet's example
  CHECK(integer("time_us()") == 42);
}

TEST_CASE("part scripts: dates") {
  CHECK(integer("date(2000, 1, 1, 0, 0, 0)") == 0);
  CHECK(integer("date(2024, 2, 29, 12, 34, 56)") == 762525296);  // Unix time 1709210096
  for (const int64_t at : {int64_t{0}, int64_t{762525296}, costar::seconds_of(2099, 12, 31, 23, 59, 59),
                           costar::seconds_of(2100, 3, 1, 0, 0, 0)}) {
    const std::string t = std::to_string(at);
    CHECK(integer("date(year(" + t + "), month(" + t + "), day(" + t + "), hour(" + t + "), minute(" + t + "), second(" + t +
                  "))") == at);
  }
  CHECK(integer("month(762525296) * 100 + day(762525296)") == 229);
  CHECK(integer("weekday(0)") == 6);          // a Saturday
  CHECK(integer("weekday(762525296)") == 4);  // a Thursday
  // Nonsense gives something, soon.
  CHECK(integer("year(0x7fffffffffffffff)") > 2100);
  CHECK(integer("date(0x7fffffffffffffff, 1, 0x7fffffffffffffff, 0x7fffffffffffffff, 0, 0) * 0") == 0);
}

TEST_CASE("part scripts: too many brackets are an error") {
  CHECK(integer(std::string(50, '(') + "1" + std::string(50, ')')) == 1);
  CHECK_THROWS_WITH(integer(std::string(100'000, '(')), doctest::Contains("nested too deeply"));
  CHECK_THROWS_WITH(integer(std::string(100'000, '-') + "1"), doctest::Contains("nested too deeply"));
}

TEST_CASE("part scripts: mistakes are found when they are read") {
  CHECK(error("a + ") == "'a + ', at character 5: expected a value");
  CHECK(error("a + c") == "'a + c', at character 5: nothing here is called 'c'");
  CHECK(error("r & 1") == "'r & 1', at character 3: & is for integers: use round(), floor() or ceil()");
  CHECK(error("bcd(r)") == "'bcd(r)', at character 5: bcd() takes integers: use round(), floor() or ceil()");
  CHECK(error("min(1)") == "'min(1)', at character 1: min() takes 2 arguments");
  CHECK(error("sin(1)") == "'sin(1)', at character 1: there is no function sin()");
  CHECK(error("running(f)") == "'running(f)', at character 10: the part has no timer 'f'");
  CHECK(error("1 2") == "'1 2', at character 3: unexpected text");
  CHECK(error("(1") == "'(1', at character 3: expected ')'");
  CHECK(error("0x") == "'0x', at character 1: not a number");
  const auto statement = [](const std::string& line) { Script({line}, Names{}); };
  CHECK_THROWS_WITH(statement("k = 1"), "'k = 1', at character 1: 'k' can't be changed");
  CHECK_THROWS_WITH(statement("a = r"), "'a = r', at character 5: a value for a must be an integer: use round(), floor() or ceil()");
  CHECK_THROWS_WITH(statement("push(f, 1)"), "'push(f, 1)', at character 10: an entry of this FIFO has 2 values, not 1");
  CHECK_THROWS_WITH(statement("halt()"), "'halt()', at character 1: there is no statement halt()");
}

TEST_CASE("part scripts: statements") {
  Memory memory;
  Script({"a = a + 1", "if a == 7: b.low = 2", "if a == 8: b.low = 3", "r = a", "start(t, r / 2)", "push(f, 1, 2)", "push(f, 3, a)",
          "pop(f)"},
         Names{})
      .run(memory);
  CHECK(memory.values[0].integer == 7);
  CHECK(memory.values[1].integer == 2);
  CHECK(memory.values[2].number == 7.0);
  CHECK(memory.timer == 3.5);
  CHECK(memory.fifo == std::vector<std::vector<int64_t>>{{3, 7}});
  CHECK(Expression("running(t) && count(f) == 1 ? front(f, 1) : 0", Names{}).evaluate(memory).integer == 7);
  Script({"stop(t)", "clear(f)", "if a: reset()"}, Names{}).run(memory);
  CHECK_FALSE(memory.timer);
  CHECK(memory.fifo.empty());
  CHECK(memory.values[0].integer == -1);
}

// ── Part files ────────────────────────────────────────────────────────

TEST_CASE("a part file's mistakes are reported with their line") {
  const auto error = [](const std::string& text) -> std::string {
    try {
      costar::parse_part(text, "part.toml");
    } catch (const std::runtime_error& failure) {
      return failure.what();
    }
    return "";
  };
  const std::string bus = "[i2c]\naddress = 0x10\n";
  CHECK(error(bus) == "");
  CHECK(error("name = 1") == "part.toml:1: name must be a string");
  CHECK(error("[i2c") .starts_with("part.toml:1: "));
  CHECK(error("name = \"x\"") == "part.toml:1: a part needs an [i2c] or [spi] table: how it is addressed");
  CHECK(error("[spi]\n") == "part.toml:1: a part on SPI needs `read`: the bit of the address that is set to read");
  CHECK(error(bus + "[register.a]\nbytes = 2") == "part.toml:3: a register needs its address");
  CHECK(error(bus + "[register.a]\naddress = 1\nsize = 2") == "part.toml:5: unknown key 'size'");
  CHECK(error(bus + "[register.a]\naddress = 1\nvalue = \"b + 1\"") ==
        "part.toml:5: 'b + 1', at character 1: nothing here is called 'b'");
  CHECK(error(bus + "[register.a]\naddress = 1\nvalue = \"1 / 2\"") ==
        "part.toml:5: value must be an integer: use round(), floor() or ceil()");
  CHECK(error(bus + "[register.a]\naddress = 1\nfields = { x = 8 }") ==
        "part.toml:5: a field is a bit (7) or its highest and lowest (\"7:4\"), below 8");
  CHECK(error(bus + "[register.a]\naddress = 1\nbytes = 6") .starts_with("part.toml:3: a register of more than 4 bytes"));
  CHECK(error(bus + "[register.a]\naddress = 1\n[register.b]\naddress = 1") .ends_with("registers a and b both have address 0x1"));
  CHECK(error(bus + "[variable]\na = 1\n[register.a]\naddress = 1") == "part.toml:5: there are two things called 'a'");
  CHECK(error(bus + "[variable]\na = 1\n[register.b]\naddress = 1\non_read = \"a = written\"") ==
        "part.toml:7: 'a = written', at character 5: nothing here is called 'written'");
  CHECK(error(bus + "[quantity]\na = { register = 1 }\n[output]\nb = { register = 1, value = \"1\" }")
            .ends_with("two quantities or outputs are register 1"));
  CHECK_THROWS_WITH_AS(costar::load_part("nowhere.toml"), "nowhere.toml: no such part file", std::runtime_error);
  CHECK_THROWS_WITH_AS(costar::find_part("nothing", {}), doctest::Contains("no part 'nothing' (looked in "), std::runtime_error);
}

TEST_CASE("every part that costar ships can be read") {
  size_t count = 0;
  for (const auto& entry : fs::directory_iterator(COSTAR_PARTS_DIR)) {
    if (entry.path().extension() != ".toml") continue;
    INFO(entry.path().string());
    CHECK_NOTHROW(costar::load_part(entry.path()));
    ++count;
  }
  CHECK(count >= 7);
}

// ── Parts on a bus ────────────────────────────────────────────────────

namespace {

// A controller and a board with one part, whose pins go to the controller's
// GPIO (a passive machine stands in for firmware).
class Bench {
 public:
  Bench(const std::string& part, const std::string& where, const std::string& pins = "", const std::string& more = "")
      : world(std::make_unique<costar::World>()) {
    text_ = R"(
[[machine]]
name = "mcu"
devices = [{ name = "bus", kind = "channel" }, { name = "gpio", kind = "registers" }]
[[machine]]
name = "board"
devices = [{ name = "bus", kind = "channel" }, { name = "part", kind = "registers" }]
[[wire]]
endpoints = ["mcu.bus", "board.bus"]
[[model]]
type = "part"
part = ")" + part + "\"\nbus = \"board.bus\"\ndevice = \"board.part\"\n" + where + "\npins = { " + pins + " }\n" + more;
    build(*world);
    address = static_cast<uint8_t>(costar::parse_scenario(text_, "test.toml").models[0].address());
  }

  void build(costar::World& into) const { costar::build_world(costar::parse_scenario(text_, "test.toml"), into); }

  // The status, and what was read.
  std::pair<uint8_t, Frame> transfer(const Frame& request, size_t header) {
    world->machine(0).send("bus", request);
    world->run_until(world->now());
    const std::optional<Frame> reply = world->machine(0).receive("bus");
    REQUIRE(reply);
    return {reply->at(header - 1), Frame(reply->begin() + static_cast<long>(header), reply->end())};
  }

  // ── I2C ─────────────────────────────────────────────────────────────
  uint8_t write(const Frame& bytes) { return i2c({{COSTAR_I2C_MSG_STOP, bytes}}, 0).first; }
  // Write the register address, then read after a repeated start.
  Frame read(const Frame& reg, uint8_t length) {
    const auto [status, data] = i2c({{0, reg}}, length);
    CHECK(status == COSTAR_I2C_ACK);
    return data;
  }
  std::pair<uint8_t, Frame> i2c(const std::vector<std::pair<uint8_t, Frame>>& writes, uint8_t length) {
    Frame request{0, address, 1};
    for (const auto& [flags, bytes] : writes) {
      request.insert(request.end(), {flags, 0, static_cast<uint8_t>(bytes.size())});
      request.insert(request.end(), bytes.begin(), bytes.end());
    }
    if (length > 0) {
      request.insert(request.end(), {COSTAR_I2C_MSG_READ | COSTAR_I2C_MSG_RESTART | COSTAR_I2C_MSG_STOP, 0, length});
    }
    return transfer(request, COSTAR_I2C_REPLY_HEADER);
  }

  // ── SPI ─────────────────────────────────────────────────────────────
  Frame spi(const Frame& out, uint8_t length) {
    Frame request{address, 1, COSTAR_SPI_SELECT | COSTAR_SPI_DESELECT, 0, length, 0, length};
    request.insert(request.end(), out.begin(), out.end());
    const auto [status, data] = transfer(request, COSTAR_SPI_REPLY_HEADER);
    CHECK(status == COSTAR_SPI_OK);
    return data;
  }

  // What it measures, as its device counts it.
  void set(uint32_t reg, int32_t value) { world->machine(1).set_register("part", reg, static_cast<uint32_t>(value)); }
  uint32_t device(uint32_t reg) { return world->machine(1).devices().get<costar::Registers>("part").values[reg]; }
  bool pin(unsigned number) { return (world->machine(0).devices().get<costar::Registers>("gpio").values[0] >> number & 1) != 0; }
  void run(Time duration) { world->run_until(world->now() + duration); }

  // Go on in another world that this one was copied to.
  void move_to_copy() {
    const costar::World::Saved saved = world->save();
    auto copy = std::make_unique<costar::World>();
    build(*copy);
    copy->restore(saved, world->trace().records());
    world = std::move(copy);
  }

  std::unique_ptr<costar::World> world;
  uint8_t address;

 private:
  std::string text_;
};

int16_t be16(const Frame& bytes, size_t at = 0) { return static_cast<int16_t>(bytes.at(at) << 8 | bytes.at(at + 1)); }
int16_t le16(const Frame& bytes, size_t at = 0) { return static_cast<int16_t>(bytes.at(at + 1) << 8 | bytes.at(at)); }

}  // namespace

TEST_CASE("tmp112: conversions, the alert comparator and one-shot mode") {
  Bench bench("tmp112", "address = 0x49", "alert = \"mcu.gpio.3\"");
  CHECK(bench.read({0}, 2) == Frame{0, 0});  // nothing is converted yet
  CHECK(bench.read({1}, 2) == Frame{0x60, 0xA0});
  CHECK(bench.pin(3));  // it pulls low only when it alerts
  bench.run(milliseconds(26));
  CHECK(bench.read({0}, 2) == Frame{0x19, 0x00});  // 25 degrees: 0x190 sixteenths
  bench.set(0, -25250);
  CHECK(bench.read({0}, 2) == Frame{0x19, 0x00});  // until the next conversion
  bench.run(milliseconds(250));
  CHECK(be16(bench.read({0}, 2)) / 16 == -404);

  // The comparator, with a fault queue of 2: 80 degrees trips it, 75 releases it.
  CHECK(bench.write({1, 0x68, 0xA0}) == COSTAR_I2C_ACK);
  bench.set(0, 80000);
  bench.run(milliseconds(250));
  CHECK(bench.pin(3));
  bench.run(milliseconds(250));
  CHECK_FALSE(bench.pin(3));
  CHECK((bench.read({1}, 2)[1] & 0x20) == 0);
  bench.set(0, 76000);
  bench.run(milliseconds(1000));
  CHECK_FALSE(bench.pin(3));
  bench.set(0, 74000);
  bench.run(milliseconds(500));
  CHECK(bench.pin(3));

  // Interrupt mode, active high: until it is read.
  bench.write({1, 0x66, 0xA0});
  CHECK_FALSE(bench.pin(3));
  bench.set(0, 90000);
  bench.run(milliseconds(250));
  CHECK(bench.pin(3));
  bench.read({0}, 2);
  CHECK_FALSE(bench.pin(3));

  // Shut down it keeps its last result, but for a conversion on demand; in
  // extended mode it goes beyond 128 degrees.
  bench.write({1, 0x61, 0xB0});
  bench.set(0, 140000);
  bench.run(milliseconds(1000));
  CHECK(bench.read({0}, 2)[0] != 0x46);
  bench.write({1, 0xE1, 0xB0});
  CHECK((bench.read({1}, 1)[0] & 0x80) == 0);
  bench.run(milliseconds(26));
  CHECK((bench.read({1}, 1)[0] & 0x80) != 0);
  CHECK(bench.read({0}, 2) == Frame{0x46, 0x01});  // 140 * 16 << 3 | 1
}

TEST_CASE("tca9534: outputs, inputs and its interrupt") {
  Bench bench("tca9534", "address = 0x21", "int = \"mcu.gpio.0\", p0 = \"mcu.gpio.8\"");
  CHECK(bench.pin(0));
  CHECK(bench.read({0}, 1) == Frame{0xFF});
  bench.write({1, 0x0E});  // P0 low, as soon as it is an output
  CHECK(bench.pin(8));
  bench.write({3, 0xF0});
  CHECK_FALSE(bench.pin(8));
  CHECK(bench.device(1) == 0xFE);  // what the pins are at
  bench.write({1, 0x0F, 0x01, 0x00});  // each byte goes to the same register
  CHECK(bench.device(1) == 0xF0);

  CHECK(bench.pin(0));
  bench.set(0, 0xEF);  // P4 goes low
  bench.run(0);
  CHECK_FALSE(bench.pin(0));
  bench.set(0, 0xFF);  // and back
  bench.run(0);
  CHECK(bench.pin(0));
  bench.set(0, 0x7F);
  bench.run(0);
  bench.write({2, 0x80});
  CHECK(bench.read({0}, 1) == Frame{0xF0});  // P7 is inverted; reading clears INT
  CHECK(bench.pin(0));
}

TEST_CASE("ads1115: inputs, ranges, single shots and the comparator") {
  Bench bench("ads1115", "", "alert = \"mcu.gpio.1\"", "[model.initial]\nain0 = 1.0\nain1 = 0.25\nain3 = 3.0\n");
  CHECK(bench.address == 0x48);
  CHECK(bench.read({1}, 2) == Frame{0x85, 0x83});
  bench.write({1, 0xC3, 0x83});  // start: AIN0, +-4.096 V, 128 a second
  CHECK((bench.read({1}, 1)[0] & 0x80) == 0);
  bench.run(microseconds(7800));
  CHECK((bench.read({1}, 1)[0] & 0x80) == 0);
  bench.run(microseconds(40));
  CHECK((bench.read({1}, 1)[0] & 0x80) != 0);
  CHECK(be16(bench.read({0}, 2)) == 8000);
  bench.write({1, 0x85, 0xE3});  // AIN0 - AIN1, +-2.048 V, 860 a second
  bench.run(milliseconds(2));
  CHECK(be16(bench.read({0}, 2)) == 12000);
  bench.write({1, 0xF7, 0xE3});  // AIN3 alone, +-1.024 V: too much
  bench.run(milliseconds(2));
  CHECK(be16(bench.read({0}, 2)) == 32767);

  // Continuously, with the comparator: above 1.5 V for two conversions, until
  // below 1.0 V.
  bench.write({2, 0x1F, 0x40});
  bench.write({3, 0x2E, 0xE0});
  bench.write({1, 0x42, 0xE1});
  bench.set(0, 1600000);
  bench.run(microseconds(1200));
  CHECK(bench.pin(1));
  bench.run(microseconds(1200));
  CHECK_FALSE(bench.pin(1));
  bench.set(0, 1200000);
  bench.run(milliseconds(5));
  CHECK_FALSE(bench.pin(1));
  bench.set(0, 900000);
  bench.run(milliseconds(5));
  CHECK(bench.pin(1));

  // As a conversion-ready pin.
  bench.write({3, 0x80, 0x00});
  bench.write({2, 0x00, 0x00});
  bench.write({1, 0xC3, 0xE0});
  CHECK(bench.pin(1));
  bench.run(milliseconds(2));
  CHECK_FALSE(bench.pin(1));
}

TEST_CASE("sht31: commands, checksums and nothing to read") {
  Bench bench("sht31", "");
  const auto command = [&](uint16_t code) { return bench.write({static_cast<uint8_t>(code >> 8), static_cast<uint8_t>(code)}); };
  CHECK(command(0x2400) == COSTAR_I2C_ACK);
  CHECK(bench.i2c({}, 6).first == COSTAR_I2C_NACK_ADDRESS);
  bench.run(milliseconds(15));
  const auto [status, data] = bench.i2c({}, 6);
  CHECK(status == COSTAR_I2C_ACK);
  CHECK(be16(data) == 26214);  // (25 + 45) / 175 * 65535
  CHECK(static_cast<uint16_t>(be16(data, 3)) == 32768);
  const Expression crc("crc8(26214, 2, 0x31, 0xFF)", Names{});
  CHECK(data[2] == crc.evaluate(Memory{}).integer);
  CHECK(bench.i2c({}, 6).first == COSTAR_I2C_NACK_ADDRESS);  // read already

  bench.set(1, 100000);
  CHECK(bench.read({0x2C, 0x06}, 6)[3] == 0xFF);  // with clock stretching

  CHECK(command(0x2737) == COSTAR_I2C_ACK);  // ten times a second
  bench.run(milliseconds(16));
  bench.set(1, 0);
  CHECK(bench.read({0xE0, 0x00}, 6)[3] == 0xFF);
  CHECK(bench.i2c({{0, {0xE0, 0x00}}}, 6).first == COSTAR_I2C_NACK_ADDRESS);
  bench.run(milliseconds(100));
  CHECK(bench.read({0xE0, 0x00}, 6)[3] == 0x00);
  command(0x3093);
  bench.run(milliseconds(500));
  CHECK(bench.i2c({{0, {0xE0, 0x00}}}, 6).first == COSTAR_I2C_NACK_ADDRESS);

  CHECK(bench.read({0xF3, 0x2D}, 2) == Frame{0x80, 0x10});
  command(0x306D);
  command(0x3041);
  CHECK(bench.read({0xF3, 0x2D}, 2) == Frame{0x20, 0x00});
  command(0x30A2);
  CHECK(bench.read({0xF3, 0x2D}, 2) == Frame{0x80, 0x10});
}

TEST_CASE("ds3231: the time, across midnight and the century, and its alarms") {
  Bench bench("ds3231", "", "int = \"mcu.gpio.2\"");
  CHECK(bench.read({0x0E}, 2) == Frame{0x1C, 0x88});
  CHECK(bench.read({0x00}, 7) == Frame{0, 0, 0, 1, 1, 1, 0});
  bench.run(milliseconds(1500));
  CHECK(bench.read({0x00}, 1) == Frame{1});

  // Tuesday 2024-12-31 23:59:58; setting the seconds starts a second.
  bench.write({0x00, 0x58, 0x59, 0x23, 0x02, 0x31, 0x12, 0x24});
  bench.run(milliseconds(999));
  CHECK(bench.read({0x00}, 7) == Frame{0x58, 0x59, 0x23, 0x02, 0x31, 0x12, 0x24});
  bench.run(milliseconds(1001));
  CHECK(bench.read({0x00}, 7) == Frame{0x00, 0x00, 0x00, 0x03, 0x01, 0x01, 0x25});
  // Only the day: the rest goes on, the second too.
  bench.run(milliseconds(500));
  bench.write({0x04, 0x28});
  bench.run(milliseconds(499));
  CHECK(bench.read({0x00}, 5) == Frame{0x00, 0x00, 0x00, 0x03, 0x28});
  bench.run(milliseconds(1));
  CHECK(bench.read({0x00}, 1) == Frame{0x01});
  // 11 in the evening on a 12-hour clock, at the end of a century.
  bench.write({0x00, 0x59, 0x59, 0x71, 0x07, 0x31, 0x12, 0x99});
  bench.run(milliseconds(1000));
  CHECK(bench.read({0x00}, 7) == Frame{0x00, 0x00, 0x52, 0x01, 0x01, 0x81, 0x00});

  // Alarm 1 at 10:30:15 every day, alarm 2 every minute; INT tells.
  bench.write({0x00, 0x13, 0x30, 0x10});
  bench.write({0x07, 0x15, 0x30, 0x10, 0x80, 0x80, 0x80, 0x80});
  bench.write({0x0E, 0x1D, 0x00});
  bench.run(milliseconds(1999));
  CHECK(bench.pin(2));
  bench.run(milliseconds(1));
  CHECK_FALSE(bench.pin(2));
  CHECK(bench.read({0x0F}, 1) == Frame{0x01});
  bench.write({0x0F, 0x00});
  CHECK(bench.pin(2));
  bench.run(milliseconds(45000));
  CHECK(bench.read({0x0F}, 1) == Frame{0x02});
  CHECK(bench.pin(2));  // that one is not enabled

  // The thermometer, and a square wave of 1 Hz.
  bench.set(0, -10250);
  bench.write({0x0E, 0x3C});
  CHECK(bench.read({0x0E}, 1) == Frame{0x3C});
  bench.run(milliseconds(125));
  CHECK(bench.read({0x0E}, 1) == Frame{0x1C});
  CHECK(bench.read({0x11}, 4) == Frame{0xF5, 0xC0, 0x00, 0x31});  // -10.25; then it is at the seconds again
  bench.write({0x0E, 0x00});
  bench.run(milliseconds(500));
  CHECK_FALSE(bench.pin(2));
  bench.run(milliseconds(500));
  CHECK(bench.pin(2));
}

TEST_CASE("lps22hb: on I2C and SPI") {
  Bench bench("lps22hb", "", "int_drdy = \"mcu.gpio.0\"");
  CHECK(bench.read({0x0F}, 1) == Frame{0xB1});
  bench.write({0x12, 0x04});
  bench.write({0x10, 0x20});  // ten times a second
  bench.run(milliseconds(99));
  CHECK_FALSE(bench.pin(0));
  bench.run(milliseconds(1));
  CHECK(bench.pin(0));
  // The status, 1013.25 hPa and 25 degrees.
  CHECK(bench.read({0x27}, 6) == Frame{0x03, 0x00, 0x54, 0x3F, 0xC4, 0x09});
  CHECK_FALSE(bench.pin(0));
  bench.run(milliseconds(200));
  CHECK(bench.read({0x27}, 1) == Frame{0x33});  // it was overrun
  bench.write({0x11, 0x00});
  CHECK(bench.read({0x0F}, 2) == Frame{0xB1, 0xB1});  // without auto-increment
  bench.write({0x11, 0x14});
  CHECK(bench.read({0x10}, 2) == Frame{0x00, 0x10});  // reset

  Bench on_spi("lps22hb", "chip_select = 2");
  CHECK(on_spi.spi({0x8F}, 2) == Frame{0xFF, 0xB1});
  on_spi.spi({0x11, 0x11}, 2);  // once
  on_spi.run(milliseconds(20));
  CHECK(on_spi.spi({0x80 | 0x27}, 7) == Frame{0xFF, 0x03, 0x00, 0x54, 0x3F, 0xC4, 0x09});
}

TEST_CASE("lis3dh: resolutions, the FIFO and movement") {
  Bench bench("lis3dh", "address = 0x19", "int1 = \"mcu.gpio.5\"");
  CHECK(bench.read({0x0F}, 1) == Frame{0x33});
  bench.set(0, -500);
  bench.write({0x20, 0x57});  // 100 a second, 10 bits
  bench.write({0x22, 0x10});
  bench.run(milliseconds(9));
  CHECK(bench.read({0x27}, 1) == Frame{0x00});
  bench.run(milliseconds(1));
  CHECK(bench.pin(5));
  Frame sample = bench.read({0x80 | 0x27}, 7);
  CHECK(sample[0] == 0x0F);
  CHECK(le16(sample, 1) == -8000);  // sixteenths of a thousandth of g
  CHECK(le16(sample, 3) == 0);
  CHECK(le16(sample, 5) == 16000);
  CHECK_FALSE(bench.pin(5));
  // 12 bits at +-16 g, 12 thousandths a digit; then 8 bits.
  bench.write({0x23, 0x38});
  bench.run(milliseconds(10));
  CHECK(le16(bench.read({0x80 | 0x2C}, 2)) / 16 == 83);
  bench.write({0x20, 0x5F});
  bench.write({0x23, 0x00});
  bench.run(milliseconds(10));
  CHECK(bench.read({0x80 | 0x2C}, 2) == Frame{0x00, 0x3E});

  // The FIFO: read in bursts, which wrap around the output registers.
  bench.write({0x20, 0x57});
  bench.write({0x22, 0x04});
  bench.write({0x24, 0x40});
  bench.write({0x2E, 0x80 | 3});  // stream; tell above 3
  bench.run(milliseconds(30));
  CHECK_FALSE(bench.pin(5));
  bench.set(0, 250);
  bench.run(milliseconds(10));
  CHECK(bench.pin(5));
  CHECK(bench.read({0x2F}, 1) == Frame{0x80 | 4});
  sample = bench.read({0x80 | 0x28}, 24);
  CHECK(le16(sample, 0) == -8000);
  CHECK(le16(sample, 18) == 4000 / 64 * 64);
  CHECK(bench.read({0x2F}, 1) == Frame{0x20});
  bench.run(milliseconds(400));
  CHECK(bench.read({0x2F}, 1) == Frame{0x80 | 0x40 | 31});

  // Movement: X above half a g for longer than 20 ms, latched.
  bench.write({0x24, 0x08});
  bench.write({0x22, 0x40});
  bench.write({0x32, 0x20});
  bench.write({0x33, 0x02});
  bench.write({0x30, 0x02});
  bench.run(milliseconds(50));
  CHECK_FALSE(bench.pin(5));
  bench.set(0, 700);
  bench.run(milliseconds(20));
  CHECK_FALSE(bench.pin(5));
  bench.run(milliseconds(10));
  CHECK(bench.pin(5));
  bench.set(0, 0);
  bench.run(milliseconds(20));
  CHECK(bench.pin(5));
  CHECK((bench.read({0x31}, 1)[0] & 0x40) != 0);
  CHECK_FALSE(bench.pin(5));

  Bench on_spi("lis3dh", "chip_select = 0");
  CHECK(on_spi.spi({0x8F, 0}, 2) == Frame{0xFF, 0x33});
  on_spi.spi({0x40 | 0x20, 0x77, 0x01}, 3);  // two registers at once
  CHECK(on_spi.spi({0xC0 | 0x20}, 3) == Frame{0xFF, 0x77, 0x01});
}

// ── In a scenario ─────────────────────────────────────────────────────

TEST_CASE("a part goes on from a snapshot as if nothing had happened") {
  const auto script = [](Bench& bench, bool copy) {
    bench.write({0x20, 0x57});
    bench.write({0x24, 0x40});
    bench.write({0x2E, 0x80 | 3});
    bench.write({0x22, 0x04});
    bench.set(0, 100);
    bench.run(milliseconds(25));
    if (copy) bench.move_to_copy();
    bench.set(1, 200);
    bench.run(milliseconds(25));
    bench.read({0x80 | 0x28}, 30);
    return bench.world->trace().format();
  };
  Bench straight("lis3dh", "", "int1 = \"mcu.gpio.5\""), copied("lis3dh", "", "int1 = \"mcu.gpio.5\"");
  const std::string trace = script(straight, false);
  CHECK(trace.find("gpio[0]") != std::string::npos);
  CHECK(script(copied, true) == trace);
}

TEST_CASE("scenarios find their parts, and say what is wrong with them") {
  const fs::path dir = fs::temp_directory_path() / ("costar_parts_test-" + std::to_string(std::random_device{}()));
  fs::create_directories(dir / "parts");
  std::ofstream(dir / "parts" / "mine.toml") << "[i2c]\naddress = 0x33\n[register.id]\naddress = 0\nvalue = 0x5A\n";
  const std::string board = "[[machine]]\nname = \"b\"\ndevices = [{ name = \"i2c\", kind = \"channel\" }, "
                            "{ name = \"p\", kind = \"registers\" }]\n[[model]]\ntype = \"part\"\nbus = \"b.i2c\"\ndevice = \"b.p\"\n";
  const auto parse = [&](const std::string& model) { return costar::parse_scenario(board + model, (dir / "test.toml").string()); };
  CHECK(parse("part = \"parts/mine\"").models[0].address() == 0x33);
  CHECK_THROWS_WITH_AS(parse("part = \"yours\""), doctest::Contains("model 1: no part 'yours'"), std::runtime_error);
  CHECK_THROWS_WITH_AS(parse("part = \"tmp112\"\nchip_select = 1"), doctest::Contains("model 1: TMP112 can't be on SPI"),
                       std::runtime_error);
  CHECK_THROWS_WITH_AS(parse("part = \"tmp112\"\npins = { ready = \"b.p.0\" }"), doctest::Contains("model 1: TMP112 has no pin ready"),
                       std::runtime_error);
  CHECK_THROWS_WITH_AS(parse("part = \"tmp112\"\ninitial = { pressure = 1 }"),
                       doctest::Contains("model 1: TMP112 doesn't measure pressure"), std::runtime_error);
  CHECK_THROWS_WITH_AS(parse("part = \"tmp112\"\n[[model]]\ntype = \"part\"\nbus = \"b.i2c\"\ndevice = \"b.p\"\npart = \"ads1115\""),
                       doctest::Contains("another model on b.i2c answers I2C address 72"), std::runtime_error);
  fs::remove_all(dir);
}

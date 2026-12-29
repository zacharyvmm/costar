// Runs a firmware ELF on a board file, with what the board is wired to, and
// prints what its console sends:
//
//   costar_run_board BOARD.toml FIRMWARE.elf [options]
//     --console DEVICE   channel device to print (usart2, or uart0 if the
//                        board has none)
//     --until TEXT       stop when the console has said this (exit 0), or with
//     --fail TEXT        this (exit 1)
//     --and TEXT         --until isn't enough: the console has to say this too,
//                        before or after it, with --steady as well
//     --steady MS        stop only when --until's text has been the last change
//                        for MS: a LED that blinks first and then stays on
//     --no-sooner MS     --until's text must not come before this: the firmware
//                        was asleep for as long
//     --expect S=LOW:HIGH  at the end the variable S, a word or less, is in this range
//     --ms N             stop after N ms of virtual time (10000; exit 3 with --until)
//     --set PART.KEY=V   set a parameter of a part: a number, true, false or
//                        text, as in "gpioc.jumpers=1:gpiob.2"; or "core.hz"
//     --pwm A=B          a timer's output to a timer's input: "tim3.0=tim2.1".
//                        "pwm0.0/gpio1.4=gpio1.5" also says which pin it is
//                        on: B has that pin's own level while the timer is off
//     --signal A=P:H     a square wave at a timer's input ("tim3.1"), high for H
//                        of every P nanoseconds
//     --analog A=B       a register to a register: "dac.0=adc1.4"
//     --link A=B         two channel devices on one bus: "i2c1=i2c2"
//     --peer ELF         a second board like the first runs this; the devices
//                        in the other options are its if they start with
//                        "peer:", as in --link usart1=peer:usart1
//     --wires NS         carry frames and levels this often (1000): a data frame
//                        of a fast SPI master ends sooner than that
//     --hold MS          the first board's reset button is held down for MS, so
//                        that the second one is ready before it
//     --watch A          print a register whenever it changes, with how many
//                        times it had that value: "gpiod.28 = 1 (#2)"
//     --at MS:A=V        set a register at a time: "100:gpioa.16=1"
//     --type WHEN=TEXT   once the console has said WHEN, type TEXT on it; the
//                        next --type looks from there on.  WHEN can be a
//                        time instead: "@1000", in ms.  Exit 1 if that
//                        never came
//     --trace            print warnings and other traces too
//     --translate MODE   off (default), auto or wait: run translated code
//
// For the driver suites of docs/ARCHITECTURE.md, which need no scenario.
// To debug firmware, or measure it: costar_run_elf.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <format>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "costar/os.hpp"
#include "costar/target/board_file.hpp"
#include "costar/target/system.hpp"
#include "costar/target/translate/digest.hpp"

using namespace costar;
using namespace costar::target;

namespace {

struct Register {
  std::string device;
  unsigned number;
};
struct Input {
  Time at;
  Register to;
  uint32_t value;
};
struct Wire {
  Register from, to;
};

// A PWM output's edges at a timer's input.
struct Pwm {
  Wire wire;
  std::optional<Register> pin = {};  // where it leaves the chip
  bool pin_level = false;
  Time period = 0, pulse = 0;
  bool inverted = false;
  Time edge = kNever;  // the next one
  bool active = false;
};

struct Expected {
  std::string symbol;
  uint32_t low, high;
};

struct Options {
  std::string console;
  std::string until, fail, peer;
  std::vector<std::string> until_too;
  Time hold_ms = 0;
  uint64_t ms = 10'000;
  bool trace = false;
  translate::Mode translate = translate::Mode::Off;
  std::vector<Wire> analog;
  std::vector<std::pair<std::string, std::string>> links, typed;
  std::vector<Register> watched;
  std::vector<Input> inputs;
  std::vector<Pwm> pwms;  // and --signal's
  std::vector<Expected> expected;
  uint64_t steady_ms = 0;
  uint64_t no_sooner_ms = 0;
  uint64_t wires_ns = 1'000;
};

struct Terminal : Outside {
  explicit Terminal(const Options& options) : options(options), pwms(options.pwms) {}
  const Options& options;
  std::vector<Pwm> pwms;
  std::map<std::string, uint32_t> ports;                   // GPIO register 1
  std::string text;
  std::map<std::string, unsigned> changes;                 // watched ones, and how often
  std::string last_change;
  uint64_t all_changes = 0;
  std::vector<std::pair<Register, uint32_t>> levels;       // to set
  std::vector<std::pair<std::string, Frame>> frames;       // to deliver

  void send(Time, std::string_view device, Frame frame) override {
    for (const auto& [a, b] : options.links) {
      if (device == a) frames.emplace_back(b, frame);
      if (device == b) frames.emplace_back(a, frame);
    }
    if (device == options.console) print(std::string(frame.begin(), frame.end()));
  }

  void set_output(Time at, std::string_view device, uint32_t reg, uint32_t value) override {
    output_changed(at, device, reg, value);
    const bool is_port = device.starts_with("gpio") || device.starts_with("peer:gpio");
    if (!is_port || reg != 1) return;
    // A port says what its pins drive in one register; --watch has numbers for
    // single pins.
    uint32_t& before = ports[std::string(device)];
    const uint32_t changed = before ^ value;
    before = value;
    for (unsigned pin = 0; pin < 32; ++pin) {
      if ((changed >> pin & 1) != 0) output_changed(at, device, 16 + pin, value >> pin & 1);
    }
  }

  void output_changed(Time at, std::string_view device, uint32_t reg, uint32_t value) {
    for (const Register& watched : options.watched) {
      if (device != watched.device || reg != watched.number) continue;
      const std::string change = std::format("{}.{} = {}", device, reg, value);
      last_change = std::format("{} (#{})\n", change, ++changes[change]);
      ++all_changes;
      print(last_change);
    }
    for (const auto& [from, to] : options.analog) {
      if (device == from.device && reg == from.number) levels.push_back({to, value});
    }
    for (Pwm& pwm : pwms) {
      if (pwm.pin && device == pwm.pin->device && reg == 16 + pwm.pin->number) {
        pwm.pin_level = value != 0;
        if (pwm.period == 0) levels.push_back({input_of(pwm), pwm.pin_level});
      }
      const unsigned first = 3 * pwm.wire.from.number;
      if (device != pwm.wire.from.device || reg < first || reg > first + 2) continue;
      if (reg == first) pwm.period = value;
      if (reg == first + 1) pwm.pulse = value;
      if (reg == first + 2) pwm.inverted = value != 0;
      pwm.active = false;
      pwm.edge = pwm.period != 0 ? at : kNever;
      if (pwm.pin && reg == first && pwm.period == 0) levels.push_back({input_of(pwm), pwm.pin_level});
    }
  }

  static Register input_of(const Pwm& pwm) { return {pwm.wire.to.device, 16 + pwm.wire.to.number}; }

  // The PWM edges due at `now`.
  void edges(Time now) {
    for (Pwm& pwm : pwms) {
      while (pwm.edge <= now) {
        const bool constant = pwm.pulse == 0 || pwm.pulse >= pwm.period;
        pwm.active = constant ? pwm.pulse != 0 : !pwm.active;
        levels.push_back({input_of(pwm), pwm.active != pwm.inverted});
        pwm.edge = constant ? kNever : pwm.edge + (pwm.active ? pwm.pulse : pwm.period - pwm.pulse);
      }
    }
  }
  Time next_edge() const {
    Time next = kNever;
    for (const Pwm& pwm : pwms) next = std::min(next, pwm.edge);
    return next;
  }

  void trace(Time at, std::string_view label, uint32_t value, std::string what) override {
    if (!options.trace && label != "unsupported") return;
    std::printf("[%llu.%06llu ms] %.*s 0x%08x %s\n", static_cast<unsigned long long>(at / 1'000'000),
                static_cast<unsigned long long>(at % 1'000'000), static_cast<int>(label.size()), label.data(), value, what.c_str());
  }
  void log(Time, std::string_view what) override { print(std::string(what)); }

  void print(const std::string& what) {
    std::fwrite(what.data(), 1, what.size(), stdout);
    text += what;
  }
};

constexpr std::string_view kPeer = "peer:";

// The second board's outside: the terminal, which knows its devices by prefix.
struct PeerOutside : Outside {
  explicit PeerOutside(Terminal& terminal) : terminal(terminal) {}
  Terminal& terminal;

  static std::string named(std::string_view device) { return std::string(kPeer) + std::string(device); }
  void send(Time at, std::string_view device, Frame frame) override { terminal.send(at, named(device), std::move(frame)); }
  void set_output(Time at, std::string_view device, uint32_t reg, uint32_t value) override {
    terminal.set_output(at, named(device), reg, value);
  }
  void trace(Time at, std::string_view label, uint32_t value, std::string what) override {
    terminal.trace(at, label, value, std::string(kPeer) + " " + what);
  }
  void log(Time at, std::string_view what) override { terminal.log(at, what); }
};

Param parse_param(const std::string& text) {
  if (text == "true" || text == "false") return text == "true";
  char* end = nullptr;
  const long long number = std::strtoll(text.c_str(), &end, 0);
  if (!text.empty() && *end == '\0') return static_cast<int64_t>(number);
  return text;
}

std::pair<std::string, std::string> split(const std::string& text, char at) {
  const size_t place = text.find(at);
  if (place == std::string::npos) throw std::invalid_argument("\"" + text + "\" needs a '" + at + "'");
  return {text.substr(0, place), text.substr(place + 1)};
}

Register parse_register(const std::string& text) {
  const auto [device, number] = split(text, '.');
  return {device, static_cast<unsigned>(std::stoul(number))};
}

Wire parse_wire(const std::string& text) {
  const auto [from, to] = split(text, '=');
  return {parse_register(from), parse_register(to)};
}

Pwm parse_pwm(const std::string& text) {
  const size_t slash = text.find('/');
  if (slash == std::string::npos) return {.wire = parse_wire(text)};
  const Wire from_pin = parse_wire(text.substr(slash + 1));
  return {.wire = {parse_register(text.substr(0, slash)), from_pin.to}, .pin = from_pin.from};
}

// A misspelt device would make a wire that is never there.
void check_devices(const Options& options, const std::vector<DeviceSpec>& devices) {
  const auto check = [&](std::string_view name) {
    if (name.empty()) return;  // a --signal comes from nowhere
    const bool of_peer = name.starts_with(kPeer) && !options.peer.empty();
    const std::string_view device = of_peer ? name.substr(kPeer.size()) : name;
    if (std::ranges::find(devices, device, &DeviceSpec::name) != devices.end()) return;
    throw std::invalid_argument("the board has no device " + std::string(name));
  };
  check(options.console);
  for (const auto& [from, to] : options.analog) check(from.device), check(to.device);
  for (const auto& [a, b] : options.links) check(a), check(b);
  for (const Register& watched : options.watched) check(watched.device);
  for (const Input& input : options.inputs) check(input.to.device);
  for (const Pwm& pwm : options.pwms) {
    check(pwm.wire.from.device), check(pwm.wire.to.device);
    if (pwm.pin) check(pwm.pin->device);
  }
}

int run(int argc, char** argv) {
  if (argc < 3) return std::fprintf(stderr, "usage: %s BOARD.toml FIRMWARE.elf [options]\n", argv[0]), 2;
  Options options;
  BoardSpec board = load_board(argv[1]);
  for (int i = 3; i < argc; ++i) {
    const std::string option = argv[i];
    if (option == "--trace") {
      options.trace = true;
      continue;
    }
    if (++i == argc) throw std::invalid_argument(option + " needs a value");
    const std::string value = argv[i];
    if (option == "--console") options.console = value;
    else if (option == "--peer") options.peer = value;
    else if (option == "--wires") options.wires_ns = std::max<uint64_t>(std::stoull(value), 1);
    else if (option == "--hold") options.hold_ms = std::stoull(value);
    else if (option == "--until") options.until = value;
    else if (option == "--and") options.until_too.push_back(value);
    else if (option == "--fail") options.fail = value;
    else if (option == "--ms") options.ms = std::stoull(value);
    else if (option == "--analog") options.analog.push_back(parse_wire(value));
    else if (option == "--translate") options.translate = translate::parse_mode(value).value();
    else if (option == "--pwm") options.pwms.push_back(parse_pwm(value));
    else if (option == "--link") options.links.push_back(split(value, '='));
    else if (option == "--type") options.typed.push_back(split(value, '='));
    else if (option == "--watch") options.watched.push_back(parse_register(value));
    else if (option == "--steady") options.steady_ms = std::stoull(value);
    else if (option == "--no-sooner") options.no_sooner_ms = std::stoull(value);
    else if (option == "--expect") {
      const auto [symbol, range] = split(value, '=');
      const auto [low, high] = split(range, ':');
      options.expected.push_back({symbol, static_cast<uint32_t>(std::stoul(low)), static_cast<uint32_t>(std::stoul(high))});
    } else if (option == "--signal") {
      const auto [to, shape] = split(value, '=');
      const auto [period, high] = split(shape, ':');
      Pwm signal{.wire = {{"", 0}, parse_register(to)}, .period = std::stoull(period), .pulse = std::stoull(high)};
      signal.edge = 0;
      options.pwms.push_back(signal);
    } else if (option == "--at") {
      const auto [ms, change] = split(value, ':');
      const auto [to, level] = split(change, '=');
      options.inputs.push_back({std::stoull(ms) * 1'000'000, parse_register(to), static_cast<uint32_t>(std::stoul(level))});
    } else if (option == "--set") {
      const auto [key, param] = split(value, '=');
      if (key == "core.hz") {
        board.core.hz = std::stoull(param);
        continue;
      }
      const auto [part, name] = split(key, '.');
      const auto spec = std::ranges::find(board.peripherals, part, &PeripheralSpec::name);
      if (spec == board.peripherals.end()) throw std::invalid_argument("the board has no part " + part);
      spec->params[name] = parse_param(param);
    } else {
      throw std::invalid_argument("no option " + option);
    }
  }

  if (options.console.empty()) {
    const bool is_stm32 = std::ranges::find(board.peripherals, "usart2", &PeripheralSpec::name) != board.peripherals.end();
    options.console = is_stm32 ? "usart2" : "uart0";
  }

  Terminal terminal(options);
  const auto began = std::chrono::steady_clock::now();
  const ElfImage firmware = load_elf(argv[2]);
  System system(board, firmware, terminal);
  const auto translation =
      translate::Translation::of(system.firmware(), argv[2], system.core().translator(), options.translate);
  if (translation) system.use(translation);
  PeerOutside peer_outside(terminal);
  std::optional<System> peer;
  if (!options.peer.empty()) peer.emplace(board, load_elf(options.peer), peer_outside);
  check_devices(options, system.devices());
  const auto input = [&](const Register& to, uint32_t value) {
    if (to.device.starts_with(kPeer)) return peer.value().input(to.device.substr(kPeer.size()), to.number, value);
    system.input(to.device, to.number, value);
  };
  const auto receive = [&](const std::string& device, Frame frame) {
    if (device.starts_with(kPeer)) return peer.value().receive(device.substr(kPeer.size()), std::move(frame));
    system.receive(device, std::move(frame));
  };
  const Time end = options.ms * 1'000'000;
  int status = options.until.empty() ? 0 : 3;
  const auto said = [&](const std::string& what, size_t from) {
    return what.empty() ? std::string::npos : terminal.text.find(what, from);
  };
  size_t heard = 0;                        // the console's text that a --type has answered
  std::string typing;                      // characters still to type, one a millisecond
  Time next_key = kNever;
  std::ranges::stable_sort(options.inputs, {}, &Input::at);
  auto next_input = options.inputs.begin();
  auto to_type = options.typed.begin();
  const auto type_due = [&]() -> Time {
    const bool is_time = to_type != options.typed.end() && to_type->first.starts_with('@');
    return is_time ? std::stoull(to_type->first.substr(1)) * 1'000'000 : kNever;
  };
  // Wires, keys and the console's text are looked at every microsecond (--wires)
  // of virtual time that anything happens in.
  Time settled_at = kNever;  // when --steady is over
  uint64_t settled_changes = 0;
  Time let_go = options.hold_ms == 0 ? kNever : options.hold_ms * 1'000'000;
  if (let_go != kNever) system.hold_in_reset(true);
  while (!system.stopped() && system.now() < end) {
    const Time input_due = next_input == options.inputs.end() ? kNever : next_input->at;
    const Time peer_due = peer && !peer->stopped() ? peer->next_event() : kNever;
    const Time due = std::min({system.next_event(), peer_due, terminal.next_edge(), next_key, input_due, let_go, std::max(type_due(), Time{system.now()}), end});
    const Time until = std::max(system.now() + options.wires_ns, due);
    system.run(until);
    // run() also returns where a frame was sent
    while (peer && !peer->stopped() && peer->now() < system.now()) peer->run(system.now());
    terminal.edges(system.now());
    if (system.now() >= let_go) {
      system.hold_in_reset(false);
      let_go = kNever;
    }
    for (; next_input != options.inputs.end() && next_input->at <= system.now(); ++next_input) {
      input(next_input->to, next_input->value);
    }
    for (const auto& [to, level] : std::exchange(terminal.levels, {})) input(to, level);
    for (auto& [device, frame] : std::exchange(terminal.frames, {})) receive(device, std::move(frame));

    if (to_type != options.typed.end() && typing.empty()) {
      const std::string& when = to_type->first;
      const size_t at = said(when, heard);
      const bool is_time = when.starts_with('@');
      if (is_time ? system.now() >= type_due() : at != std::string::npos) {
        if (!is_time) heard = at + when.size();
        typing = to_type++->second;
        next_key = system.now() + 1'000'000;
      }
    }
    if (!typing.empty() && system.now() >= next_key) {
      system.receive(options.console, {static_cast<uint8_t>(typing.front())});
      typing.erase(0, 1);
      next_key = typing.empty() ? kNever : system.now() + 1'000'000;
    }
    if (said(options.fail, 0) != std::string::npos) { status = 1; break; }
    const auto is_said = [&](const std::string& what) { return said(what, 0) != std::string::npos; };
    if (options.steady_ms == 0) {
      if (is_said(options.until)) settled_at = system.now();
    } else if (terminal.all_changes != settled_changes) {
      const bool is_last = terminal.last_change.find(options.until) != std::string::npos;
      settled_at = is_last ? system.now() + options.steady_ms * 1'000'000 : kNever;
      settled_changes = terminal.all_changes;
    }
    if (settled_at <= system.now() && std::ranges::all_of(options.until_too, is_said)) {
      status = system.now() < options.no_sooner_ms * 1'000'000 ? 1 : 0;
      break;
    }
  }
  if (system.status().value_or(0) != 0 || (peer && peer->status().value_or(0) != 0)) status = 1;
  if (to_type != options.typed.end()) {
    std::printf("never typed \"%s\": the console didn't say \"%s\"\n", to_type->second.c_str(), to_type->first.c_str());
    if (status == 0) status = 1;
  }
  for (const auto& [name, low, high] : options.expected) {
    const ElfImage::Symbol* symbol = firmware.find(name);
    uint32_t value = 0;
    const unsigned width = symbol != nullptr && (symbol->size == 1 || symbol->size == 2) ? symbol->size : 4;
    if (symbol == nullptr || !system.bus().read(symbol->address, width, value)) throw std::runtime_error("no variable " + name);
    std::printf("%s = %u\n", name.c_str(), value);
    if (value < low || value > high) status = 1;
  }
  const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
  std::fprintf(stderr, "\n[%.3f s of virtual time, %.1f million instructions or idle cycles, %.2f s, pc 0x%08x, state %016llx]\n",
               static_cast<double>(system.now()) / 1e9, static_cast<double>(system.core().cycles()) / 1e6, took,
               system.core().pc(), static_cast<unsigned long long>(translate::checksum(system.save())));
  return status;
}

}  // namespace

int main(int argc, char** argv) {
  costar::os::keep_newlines();
  std::setvbuf(stdout, nullptr, _IOLBF, BUFSIZ);  // a run that is cut short shows what it said
  try {
    return run(argc, argv);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 2;
  }
}

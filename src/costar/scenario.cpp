#include "costar/scenario.hpp"

#include <algorithm>
#include <bit>
#include <cctype>
#include <charconv>
#include <cmath>
#include <format>
#include <limits>
#include <fstream>
#include <iterator>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tuple>

#include <toml++/toml.hpp>

#include "costar.h"
#include "costar_uart.h"
#include "costar/csv.hpp"
#include "costar/qemu/guest_cpu.hpp"
#include "costar/part_file.hpp"
#include "costar/part_model.hpp"
#include "costar/target/board_file.hpp"
#include "costar/usb_packets.hpp"
#include "costar/world.hpp"

namespace costar {

namespace fs = std::filesystem;

namespace {

// A sweep's range may have at most this many values.
constexpr uint64_t kMaxSweepValues = 1'000'000;

// `value` units of `scale` ns.  nullopt: negative, or too long for a Time.
std::optional<Time> scaled_time(int64_t value, uint32_t scale) {
  Time ns = 0;
  if (value < 0 || __builtin_mul_overflow(static_cast<Time>(value), Time{scale}, &ns) || ns == kNever) return std::nullopt;
  return ns;
}

// The same, to the nearest ns, and up from halfway.  Exact, with integers: a
// long double, which could hold the product, has another precision on each host.
std::optional<Time> scaled_time(double value, uint32_t scale) {
  if (!std::isfinite(value) || value < 0) return std::nullopt;
  int exponent = 0;
  const auto significand = static_cast<uint64_t>(std::ldexp(std::frexp(value, &exponent), 53));
  const uint64_t low = (significand & UINT32_MAX) * scale;
  const uint64_t high = (significand >> 32) * scale + (low >> 32);
  const uint64_t rest = low & UINT32_MAX;
  // The product is (high * 2^32 + rest) * 2^(exponent - 53).  In half ns:
  const int shift = 52 - exponent;
  uint64_t halves = 0;
  if (shift >= 32) {
    halves = shift - 32 < 64 ? high >> (shift - 32) : 0;
  } else {
    const bool too_long = shift <= -32 || high >> (32 + shift) != 0;
    if (too_long) return std::nullopt;
    halves = high << (32 - shift) | (shift >= 0 ? rest >> shift : rest << -shift);
  }
  return halves / 2 + halves % 2;
}

// Reads one scenario file, strictly: unknown keys, wrong types and values
// outside their range are errors that name the file and the table.
// Machines are parsed first so that wires and inputs can refer to them.
class Parser {
 public:
  Parser(const fs::path& source, const std::vector<fs::path>& image_dirs, const BoardSource& boards,
         bool check_sweeps = true)
      : source_(source),
        dir_(source.parent_path()),
        image_dirs_(image_dirs),
        boards_(boards),
        check_sweeps_(check_sweeps) {}

  Scenario parse(std::string_view text, const std::vector<Override>& overrides) {
    toml::table root;
    try {
      root = toml::parse(text, source_.string());
    } catch (const toml::parse_error& error) {
      fail(std::string(error.description()));
    }
    extend(root, 0);
    for (const Override& o : overrides) set(root, o);
    scenario_.overrides = overrides;
    return parse(root);
  }

 private:
  Scenario parse(const toml::table& root) {
    const std::string top = "the scenario";
    allow_keys(root, top, {"name", "duration_ms", "duration_us", "duration_ns", "machine", "wire", "radio", "lin", "usb", "gpio", "can", "model", "input",
                           "hook", "profile",
                           "plant", "bridge", "expect", "stall_limit", "stack_check", "sweep", "max_runs", "quantum_ms",
                           "quantum_us", "quantum_ns"});
    scenario_.name = optional_string(root, "name", top).value_or(source_.stem().string());
    scenario_.file = source_;
    scenario_.duration = time(root, "duration", top);
    if (const auto limit = optional_integer(root, "stall_limit", top, 0, std::numeric_limits<int64_t>::max())) {
      scenario_.stall_limit = static_cast<uint64_t>(*limit);
    }
    scenario_.quantum = time(root, "quantum", top);
    if (scenario_.quantum == 0) fail("the quantum must be positive");
    if (const toml::node* check = root.get("stack_check")) scenario_.stack_check = stack_check(*check, {}, top);
    for_each_table(root, "machine", [&](const toml::table& t) { scenario_.machines.push_back(machine(t)); });
    for_each_table(root, "wire", [&](const toml::table& t) { scenario_.wires.push_back(wire(t)); });
    for_each_table(root, "lin", [&](const toml::table& t) { scenario_.lins.push_back(lin(t)); });
    for_each_table(root, "usb", [&](const toml::table& t) { scenario_.usb_hosts.push_back(usb(t)); });
    size_t radios = 0;
    for_each_table(root, "radio", [&](const toml::table& t) { scenario_.wires.push_back(radio(t, ++radios)); });
    for_each_table(root, "gpio", [&](const toml::table& t) { scenario_.gpio_wires.push_back(gpio_wire(t)); });
    for_each_table(root, "can", [&](const toml::table& t) { scenario_.can_wires.push_back(can_wire(t)); });
    for_each_table(root, "model", [&](const toml::table& t) { scenario_.models.push_back(model(t)); });
    size_t inputs = 0;
    for_each_table(root, "input", [&](const toml::table& t) {
      const std::string what = "input " + std::to_string(++inputs);
      t.contains("csv") ? recorded_inputs(t, what) : scenario_.inputs.push_back(input(t, what));
    });
    for_each_table(root, "plant", [&](const toml::table& t) { scenario_.plants.push_back(plant(t)); });
    for_each_table(root, "bridge", [&](const toml::table& t) { scenario_.bridges.push_back(bridge(t)); });
    if (const toml::node* profile = root.get("profile")) scenario_.profile = profile_spec(*profile);
    if (const toml::node* expect = root.get("expect")) {
      if (!expect->is_table()) fail("[expect] must be a table");
      const toml::table& t = *expect->as_table();
      allow_keys(t, "[expect]", {"trace", "trace_machines", "trace_labels", "trace_exclude_labels", "event", "no", "call"});
      if (const auto trace = optional_string(t, "trace", "[expect]")) scenario_.expected_trace = dir_ / *trace;
      golden_filter(t);
      for (const bool present : {true, false}) {
        size_t index = 0;
        for_each_table(t, present ? "event" : "no", [&](const toml::table& e) {
          scenario_.expectations.push_back(expectation(e, present, ++index));
        });
      }
      size_t calls = 0;
      for_each_table(t, "call", [&](const toml::table& e) {
        scenario_.expectations.push_back(expected_call(e, "expect.call " + std::to_string(++calls)));
      });
    }
    // After the expected calls: hooks act in the order they were added, and one that answers a call is the last to see it.
    size_t hooks = 0;
    for_each_table(root, "hook", [&](const toml::table& t) { hook(t, "hook " + std::to_string(++hooks)); });
    // max_runs first: a range stops there.
    if (const auto max_runs = optional_integer(root, "max_runs", top, 1, std::numeric_limits<int64_t>::max())) {
      scenario_.max_runs = static_cast<uint64_t>(*max_runs);
    }
    for_each_table(root, "sweep", [&](const toml::table& t) { scenario_.sweeps.push_back(sweep(t)); });
    if (!scenario_.sweeps.empty()) check_sweeps(root);
    return std::move(scenario_);
  }

  // ── Scenarios that extend another ─────────────────────────────────

  // Replace `root` by the scenario that it `extends`, with `root` added.  The
  // other's name is not taken over: this is another scenario.  `set` has
  // overrides for the other, as --set takes them.
  void extend(toml::table& root, unsigned depth) {
    const std::string top = "the scenario";
    const auto base_name = optional_string(root, "extends", top);
    const std::vector<std::string> settings = strings(root, "set", top);
    root.erase("extends");
    root.erase("set");
    if (!base_name) {
      if (!settings.empty()) fail("set goes with extends");
      return;
    }
    constexpr unsigned kDeepest = 8;
    if (depth == kDeepest) fail("extends " + *base_name + ": too many scenarios extend each other");
    const fs::path file = dir_ / *base_name;
    std::ifstream in(file, std::ios::binary);
    if (!in || !fs::is_regular_file(file)) fail("extends: cannot read " + file.string());
    toml::table base;
    try {
      base = toml::parse(in, file.string());
    } catch (const toml::parse_error& error) {
      fail("extends " + file.string() + ": " + std::string(error.description()));
    }
    Parser other(file, image_dirs_, boards_, false);
    other.extend(base, depth + 1);
    for (const std::string& setting : settings) other.set(base, parse_override(setting));
    base.erase("name");
    other.keep_paths(base);
    other_dirs_.push_back(other.dir_);
    other_dirs_.insert(other_dirs_.end(), other.other_dirs_.begin(), other.other_dirs_.end());
    merge(base, root);
    root = std::move(base);
  }

  // Files that are written or compared belong next to the scenario that names
  // them; images and boards are looked for (other_dirs_).
  void keep_paths(toml::table& root) const {
    const auto keep = [&](toml::table* table, std::string_view key) {
      const auto path = table != nullptr ? table->get(key) : nullptr;
      if (path != nullptr && path->is_string()) table->insert_or_assign(key, fs::absolute(dir_ / *path->value<std::string>()).string());
    };
    keep(root["expect"].as_table(), "trace");
    for (const auto& [name, key] : {std::pair{"bridge", "link"}, std::pair{"input", "csv"}}) {
      toml::array* tables = root[name].as_array();
      if (tables == nullptr) continue;
      for (toml::node& table : *tables) keep(table.as_table(), key);
    }
  }

  static void merge(toml::table& base, const toml::table& more) {
    // One time replaces another, whatever its unit.
    constexpr std::string_view kUnits[] = {"_ms", "_us", "_ns"};
    for (const auto& [key, node] : more) {
      const std::string_view name = key.str();
      if (name.size() < 3 || std::ranges::find(kUnits, name.substr(name.size() - 3)) == std::end(kUnits)) continue;
      for (const std::string_view unit : kUnits) base.erase(std::string(name.substr(0, name.size() - 3)) + std::string(unit));
    }
    for (const auto& [key, node] : more) {
      toml::node* there = base.get(key);
      const toml::array* items = node.as_array();
      if (there != nullptr && there->is_array() && items != nullptr && !items->empty()) {
        for (const toml::node& item : *items) there->as_array()->push_back(item);
      } else if (there != nullptr && there->is_table() && node.is_table()) {
        merge(*there->as_table(), *node.as_table());
      } else {
        base.insert_or_assign(key, node);
      }
    }
  }

  [[noreturn]] void fail(const std::string& what) const { throw std::runtime_error(source_.string() + ": " + what); }

  void allow_keys(const toml::table& t, const std::string& what, std::initializer_list<std::string_view> keys) const {
    for (const auto& [key, node] : t) {
      if (std::ranges::find(keys, key.str()) == keys.end()) {
        fail(what + ": unknown key '" + std::string(key.str()) + "'");
      }
    }
  }

  template <class F>
  void for_each_table(const toml::table& root, std::string_view key, F&& f) const {
    const toml::node* node = root.get(key);
    if (node == nullptr) return;
    const toml::array* array = node->as_array();
    if (array == nullptr) fail(std::string(key) + " must be an array of tables ([[" + std::string(key) + "]])");
    for (const toml::node& element : *array) {
      if (!element.is_table()) fail("each " + std::string(key) + " must be a table");
      f(*element.as_table());
    }
  }

  std::optional<std::string> optional_string(const toml::table& t, std::string_view key, const std::string& what) const {
    const toml::node* node = t.get(key);
    if (node == nullptr) return std::nullopt;
    if (!node->is_string()) fail(what + ": " + std::string(key) + " must be a string");
    return node->value<std::string>();
  }

  std::string required_string(const toml::table& t, std::string_view key, const std::string& what) const {
    const auto value = optional_string(t, key, what);
    if (!value) fail(what + " needs a string '" + std::string(key) + "'");
    return *value;
  }

  std::optional<int64_t> optional_integer(const toml::table& t, std::string_view key, const std::string& what,
                                          int64_t min, int64_t max) const {
    const toml::node* node = t.get(key);
    if (node == nullptr) return std::nullopt;
    if (!node->is_integer()) fail(what + ": " + std::string(key) + " must be an integer");
    const int64_t value = *node->value<int64_t>();
    if (value < min || value > max) {
      fail(what + ": " + std::string(key) + " must be between " + std::to_string(min) + " and " + std::to_string(max));
    }
    return value;
  }

  bool optional_bool(const toml::table& t, std::string_view key, const std::string& what, bool fallback = false) const {
    const toml::node* node = t.get(key);
    if (node == nullptr) return fallback;
    if (!node->is_boolean()) fail(what + ": " + std::string(key) + " must be true or false");
    return *node->value<bool>();
  }

  // `<key>_ms`, `<key>_us` or `<key>_ns` (at most one), non-negative and
  // representable.
  std::optional<Time> time(const toml::table& t, std::string_view key, const std::string& what) const {
    std::optional<Time> result;
    for (const auto& [suffix, scale] : {std::pair{"_ms", 1'000'000u}, std::pair{"_us", 1000u}, std::pair{"_ns", 1u}}) {
      const std::string name = std::string(key) + suffix;
      const toml::node* node = t.get(name);
      if (node == nullptr) continue;
      if (result) fail(what + ": give only one of " + std::string(key) + "_ms, _us or _ns");
      if (node->is_integer()) {
        result = scaled_time(*node->value<int64_t>(), scale);
      } else if (node->is_floating_point() && scale != 1) {
        result = scaled_time(*node->value<double>(), scale);
      } else {
        fail(what + ": " + name + " must be a number" + (scale == 1 ? " of whole nanoseconds" : ""));
      }
      if (!result) fail(what + ": " + name + " must be a non-negative time that fits in 64-bit nanoseconds");
    }
    return result;
  }

  // `<key> = "text"` or `<key>_hex = "0a 0b"` (at most one).
  std::optional<Frame> bytes(const toml::table& t, std::string_view key, const std::string& what) const {
    const std::string name(key);
    const auto text = optional_string(t, name, what);
    const auto hex = optional_string(t, name + "_hex", what);
    if (text && hex) fail(what + ": give only one of " + name + " and " + name + "_hex");
    if (text) return Frame(text->begin(), text->end());
    if (!hex) return std::nullopt;
    std::string digits;
    for (char c : *hex) {
      if (c == ' ' || c == ':' || c == '-') continue;
      if (!std::isxdigit(static_cast<unsigned char>(c))) fail(what + ": bad hex digit in " + name + "_hex");
      digits += c;
    }
    if (digits.size() % 2 != 0) fail(what + ": " + name + "_hex needs an even number of digits");
    Frame out;
    for (size_t i = 0; i < digits.size(); i += 2) {
      out.push_back(static_cast<uint8_t>(std::stoul(digits.substr(i, 2), nullptr, 16)));
    }
    return out;
  }

  uint32_t machine_id(const std::string& name, const std::string& what) const {
    for (uint32_t id = 0; id < scenario_.machines.size(); ++id) {
      if (scenario_.machines[id].name == name) return id;
    }
    fail(what + ": no machine named '" + name + "'");
  }

  // "machine.device": an existing device of the given kind.
  Endpoint endpoint(const std::string& text, DeviceKind kind, const std::string& what) const {
    const size_t dot = text.find('.');
    if (dot == std::string::npos) fail(what + ": '" + text + "' should be machine.device");
    const std::string machine = text.substr(0, dot);
    const std::string device = text.substr(dot + 1);
    for (uint32_t id = 0; id < scenario_.machines.size(); ++id) {
      if (scenario_.machines[id].name != machine) continue;
      for (const DeviceSpec& spec : scenario_.machines[id].devices) {
        if (spec.name != device) continue;
        if (spec.kind != kind) fail(what + ": " + text + " is not a " + kind_name(kind) + " device");
        return {id, device};
      }
      fail(what + ": machine '" + machine + "' has no device '" + device + "'");
    }
    fail(what + ": no machine named '" + machine + "'");
  }

  const DeviceSpec& device_of(const Endpoint& endpoint) const {
    for (const DeviceSpec& spec : scenario_.machines[endpoint.machine].devices) {
      if (spec.name == endpoint.device) return spec;
    }
    throw std::logic_error("endpoint() returned an unknown device");
  }

  static std::string kind_name(DeviceKind kind) {
    switch (kind) {
      case DeviceKind::Channel: return "channel";
      case DeviceKind::Registers: return "registers";
      case DeviceKind::Memory: return "memory";
    }
    return "?";
  }

  fs::path find_image(const std::string& image, const std::string& what) const {
    std::vector<fs::path> candidates{dir_ / image};
    for (const fs::path& dir : other_dirs_) candidates.push_back(dir / image);
    for (const fs::path& dir : image_dirs_) candidates.push_back(dir / image);
    for (const fs::path& candidate : candidates) {
      if (fs::exists(candidate)) return candidate;
    }
    fail(what + ": image '" + image + "' not found next to the scenario or in the image directories");
  }

  // stack_check = true | false | { allowance = 2.0, extra_bytes = 8192 }:
  // `base`, switched on or off, or on with the given values.
  StackCheck stack_check(const toml::node& node, StackCheck base, const std::string& what) const {
    const std::string key = what + ": stack_check";
    if (const auto enabled = node.value_exact<bool>()) {
      base.enabled = *enabled;
      return base;
    }
    if (!node.is_table()) fail(key + " must be true, false or a table");
    const toml::table& t = *node.as_table();
    allow_keys(t, key, {"allowance", "extra_bytes"});
    base.enabled = true;
    if (const toml::node* allowance = t.get("allowance")) {
      const std::optional<double> value = allowance->is_number() ? allowance->value<double>() : std::nullopt;
      if (!value || !(*value > 0 && *value <= 1000)) fail(key + ": allowance must be a number above 0, at most 1000");
      base.allowance = *value;
    }
    if (const auto extra = optional_integer(t, "extra_bytes", key, 0, int64_t{1} << 30)) {
      base.extra = static_cast<size_t>(*extra);
    }
    return base;
  }

  MachineSpec machine(const toml::table& t) const {
    MachineSpec spec{.name = required_string(t, "name", "a machine")};
    const std::string what = "machine '" + spec.name + "'";
    for (const MachineSpec& other : scenario_.machines) {
      if (other.name == spec.name) fail("two machines are named '" + spec.name + "'");
    }
    if (t.contains("qemu")) return qemu_machine(t, std::move(spec), what);
    allow_keys(t, what, {"name", "image", "images", "symbols", "entry", "board", "devices", "stack_check", "cpu", "translate",
                         "svd", "unmodelled", "log_calls", "log_returns", "log_accesses"});
    std::vector<target::ImageFile> images = image_files(t, what);
    if (!images.empty()) spec.image = images.front().file;
    const bool target_binary = std::ranges::any_of(images, [](const target::ImageFile& image) {
      return image.format || image.address || target::image_format(image.file);
    });
    if (target_binary) return target_machine(t, std::move(spec), std::move(images), what);
    if (images.size() > 1) fail(what + ": images are files for a microcontroller's memories, and none of these is one");
    for (const char* key : {"symbols", "entry", "svd", "unmodelled", "log_calls", "log_returns", "log_accesses"}) {
      if (t.contains(key)) fail(what + ": " + key + " is for target binaries (an ELF for Arm or RISC-V)");
    }
    if (t.contains("board")) {
      fail(what + ": a board goes with a target binary (an ELF for Arm or RISC-V)" +
           (spec.image ? ", which " + spec.image->string() + " is not" : ""));
    }
    if (t.contains("translate")) fail(what + ": translate is for target binaries (an ELF for Arm or RISC-V)");
    if (const toml::node* check = t.get("stack_check")) {
      if (!spec.image) fail(what + ": stack_check needs an image (a passive machine has no threads)");
      spec.stack_check = stack_check(*check, scenario_.stack_check.value_or(StackCheck{}), what);
    }
    if (const toml::node* cpu = t.get("cpu")) {
      // cpu = { ns_per_block = 12.5 }: what a basic block of instrumented
      // code costs (INSTRUMENT), to the picosecond.
      const std::string key = what + ": cpu";
      if (!spec.image) fail(key + " needs an image (a passive machine has no CPU)");
      if (!cpu->is_table()) fail(key + " must be a table");
      allow_keys(*cpu->as_table(), key, {"ns_per_block"});
      const toml::node* ns = cpu->as_table()->get("ns_per_block");
      const std::optional<double> value = ns != nullptr && ns->is_number() ? ns->value<double>() : std::nullopt;
      if (!value || !(*value >= 0.001 && *value <= 1e6)) {
        fail(key + ": ns_per_block must be a number from 0.001 to 1000000");
      }
      spec.block_ps = static_cast<uint64_t>(std::llround(*value * 1000));
    }
    for_each_device(t, what, [&](const toml::table& d) { spec.devices.push_back(device(d, what)); });
    check_device_names(spec, what);
    return spec;
  }

  // A machine that QEMU emulates.
  MachineSpec qemu_machine(const toml::table& t, MachineSpec spec, const std::string& what) const {
    allow_keys(t, what, {"name", "image", "board", "devices", "stack_check", "cpu", "qemu"});
    for (const char* key : {"image", "board", "stack_check", "cpu"}) {
      if (t.contains(key)) fail(what + ": " + key + " doesn't go with qemu: [machine.qemu] says what QEMU emulates");
    }
    const toml::node& qemu = *t.get("qemu");
    if (!qemu.is_table()) fail(what + ": qemu must be a table ([machine.qemu])");
    spec.qemu = qemu_spec(*qemu.as_table(), what + ": qemu");
    for_each_device(t, what, [&](const toml::table& d) {
      spec.devices.push_back(device(d, what, /*of_guest=*/true));
      attach_to_guest(spec, d, what);
    });
    check_device_names(spec, what);
    return spec;
  }

  // [machine.qemu]: the machine QEMU emulates.  Its files are looked for as
  // images are.
  qemu::Spec qemu_spec(const toml::table& t, const std::string& what) const {
    allow_keys(t, what, {"system", "binary", "machine", "cpu", "cpus", "memory_mb", "kernel", "dtb", "initrd", "bios",
                         "append", "drives", "args", "clock_base", "seed", "ns_per_instruction", "quantum_ms",
                         "quantum_us", "quantum_ns", "reply_timeout_s"});
    qemu::Spec spec{.system = required_string(t, "system", what), .machine = required_string(t, "machine", what)};
    if (const auto binary = optional_string(t, "binary", what)) spec.binary = find_image(*binary, what + ".binary");
    spec.cpu = optional_string(t, "cpu", what).value_or("");
    spec.cpus = static_cast<uint32_t>(optional_integer(t, "cpus", what, 1, 512).value_or(spec.cpus));
    spec.memory_mb =
        static_cast<uint32_t>(optional_integer(t, "memory_mb", what, 1, UINT32_MAX).value_or(spec.memory_mb));
    const auto file = [&](std::string_view key) -> std::optional<fs::path> {
      const auto path = optional_string(t, key, what);
      return path ? std::optional(find_image(*path, what + "." + std::string(key))) : std::nullopt;
    };
    spec.kernel = file("kernel");
    spec.dtb = file("dtb");
    spec.initrd = file("initrd");
    spec.bios = file("bios");
    spec.append = optional_string(t, "append", what).value_or("");
    if (!spec.kernel && (spec.initrd || !spec.append.empty())) fail(what + ": initrd and append go with kernel");
    for_each_table(t, "drives", [&](const toml::table& d) {
      const std::string drive = what + ", a drive";
      allow_keys(d, drive, {"file", "format", "readonly", "device"});
      qemu::Drive parsed{.file = find_image(required_string(d, "file", drive), drive)};
      parsed.format = optional_string(d, "format", drive).value_or(parsed.format);
      parsed.readonly = optional_bool(d, "readonly", drive);
      parsed.device = optional_string(d, "device", drive).value_or(parsed.device);
      spec.drives.push_back(std::move(parsed));
    });
    spec.args = strings(t, "args", what);
    spec.clock_base = optional_string(t, "clock_base", what).value_or(spec.clock_base);
    spec.seed = static_cast<uint32_t>(optional_integer(t, "seed", what, 0, UINT32_MAX).value_or(spec.seed));
    const auto ns = static_cast<uint64_t>(optional_integer(t, "ns_per_instruction", what, 1, 1024).value_or(1));
    if (!std::has_single_bit(ns)) fail(what + ": ns_per_instruction must be a power of 2 (QEMU counts by shifting)");
    spec.icount_shift = static_cast<unsigned>(std::countr_zero(ns));
    spec.quantum = time(t, "quantum", what).value_or(spec.quantum);
    if (spec.quantum < 1000 || spec.quantum > milliseconds(100)) fail(what + ": quantum must be 1 us to 100 ms");
    spec.patience = std::chrono::seconds(
        optional_integer(t, "reply_timeout_s", what, 1, 86400).value_or(spec.patience.count()));
    return spec;
  }

  // A device of a QEMU machine says how the guest reaches it: `qemu`, as QEMU
  // names it.
  void attach_to_guest(MachineSpec& machine, const toml::table& t, const std::string& of) const {
    using Kind = qemu::Attachment::Kind;
    static const std::map<std::string, Kind, std::less<>> kChannels{
        {"serial", Kind::Serial},          {"pci-serial", Kind::PciSerial},  {"virtserialport", Kind::VirtioSerial},
        {"virtio-net-pci", Kind::Net},     {"virtio-net-device", Kind::Net}, {"kvaser_pci", Kind::Can},
        {"ctucan_pci", Kind::Can}};
    static const std::map<std::string, Kind, std::less<>> kRegisters{{"pl061", Kind::Gpio}};
    const DeviceSpec& device = machine.devices.back();
    const std::string what = of + ", device '" + device.name + "'";
    const std::string model = required_string(t, "qemu", what);
    const auto& kinds = device.kind == DeviceKind::Channel ? kChannels : kRegisters;
    const auto kind = kinds.find(model);
    if (kind == kinds.end() || device.kind == DeviceKind::Memory || device.watchdog) {
      fail(what + ": qemu must be serial, pci-serial, virtserialport, virtio-net-pci, virtio-net-device, kvaser_pci or "
                  "ctucan_pci for a channel, or pl061 for registers");
    }
    qemu::Attachment attachment{.device = device.name, .kind = kind->second, .model = model};
    attachment.mac = optional_string(t, "mac", what).value_or("");
    if (!attachment.mac.empty() && attachment.kind != Kind::Net) fail(what + ": only a network card has a mac");
    if (optional_bool(t, "console", what)) {
      if (attachment.kind != Kind::Serial && attachment.kind != Kind::PciSerial &&
          attachment.kind != Kind::VirtioSerial) {
        fail(what + ": only a serial port can be the console");
      }
      if (machine.console) fail(of + ": two devices are the console");
      machine.console = device.name;
    }
    if (t.contains("irq")) fail(what + ": QEMU's machine has its own interrupts, so its devices have no irq");
    machine.qemu->attachments.push_back(std::move(attachment));
  }

  // image = "app.elf", or images = ["boot.hex", { file = "app.bin", address = 0xc000 }]
  std::vector<target::ImageFile> image_files(const toml::table& t, const std::string& what) const {
    if (t.contains("image") && t.contains("images")) fail(what + ": give either image or images");
    std::vector<target::ImageFile> images;
    if (const toml::node* image = t.get("image")) images.push_back(image_file(*image, what + ": image"));
    if (const toml::node* list = t.get("images")) {
      if (!list->is_array() || list->as_array()->empty()) fail(what + ": images must be an array of files");
      for (const toml::node& image : *list->as_array()) {
        images.push_back(image_file(image, std::format("{}: images, file {}", what, images.size() + 1)));
      }
    }
    return images;
  }

  target::ImageFile image_file(const toml::node& node, const std::string& what) const {
    if (const auto file = node.value_exact<std::string>()) return {.file = find_image(*file, what)};
    if (!node.is_table()) fail(what + " must be a string (a file's name) or a table with its file");
    const toml::table& t = *node.as_table();
    allow_keys(t, what, {"file", "address", "format", "family", "name"});
    target::ImageFile image{.file = find_image(required_string(t, "file", what), what)};
    if (const auto address = optional_integer(t, "address", what, 0, UINT32_MAX)) {
      image.address = static_cast<uint32_t>(*address);
    }
    if (const auto family = optional_integer(t, "family", what, 0, UINT32_MAX)) image.family = static_cast<uint32_t>(*family);
    if (const auto format = optional_string(t, "format", what)) {
      image.format = target::parse_image_format(*format);
      if (!image.format) fail(what + ": format must be elf, hex, srec, uf2, uimage or binary");
    }
    image.module = module_name(t, what);
    return image;
  }

  // symbols = ["app.elf", { file = "boot/zephyr.elf", name = "boot" }]
  std::vector<target::SymbolFile> symbol_files(const toml::table& t, const std::string& machine) const {
    std::vector<target::SymbolFile> files;
    const toml::node* list = t.get("symbols");
    if (list == nullptr) return files;
    if (!list->is_array()) fail(machine + ": symbols must be an array of ELF files");
    for (const toml::node& node : *list->as_array()) {
      const std::string what = std::format("{}: symbols, file {}", machine, files.size() + 1);
      if (const auto file = node.value_exact<std::string>()) {
        files.push_back({.file = find_image(*file, what)});
        continue;
      }
      if (!node.is_table()) fail(what + " must be a string (a file's name) or a table with its file");
      const toml::table& s = *node.as_table();
      allow_keys(s, what, {"file", "name", "check"});
      files.push_back({.file = find_image(required_string(s, "file", what), what),
                       .module = module_name(s, what),
                       .check = optional_bool(s, "check", what, true)});
    }
    return files;
  }

  std::string module_name(const toml::table& t, const std::string& what) const {
    const std::string name = optional_string(t, "name", what).value_or("");
    if (name.find(':') != std::string::npos) fail(what + ": a name can't have a colon, which ends it in \"name:function\"");
    return name;
  }

  // A machine whose image is a target binary: its devices are its board's, and
  // `devices` can give them other names:
  //   devices = [{ name = "console", board_device = "usart2" }]
  MachineSpec target_machine(const toml::table& t, MachineSpec spec, std::vector<target::ImageFile> images,
                             const std::string& what) const {
    for (const char* key : {"stack_check", "cpu"}) {
      if (t.contains(key)) fail(what + ": " + key + " is for images built for the host, and this is a target binary");
    }
    const auto board = optional_string(t, "board", what);
    if (!board) {
      fail(what + ": " + spec.image->filename().string() +
           " is a target binary, so it needs a board = \"<name, or a file.toml>\"");
    }
    const std::string translate = optional_string(t, "translate", what).value_or("auto");
    const auto mode = target::translate::parse_mode(translate);
    if (!mode) fail(what + ": translate is \"off\", \"auto\" or \"wait\", not \"" + translate + "\"");
    target::TargetSpec target{.board = load_board(*board, what), .types = boards_.types, .translate = *mode,
                              .images = std::move(images), .symbols = symbol_files(t, what)};
    if (const auto entry = optional_integer(t, "entry", what, 0, UINT32_MAX)) {
      target.entry = static_cast<uint32_t>(*entry);
    }
    if (const auto svd = optional_string(t, "svd", what)) {
      try {
        target.board.svd = target::shared_svd(find_image(*svd, what + ": svd"));
      } catch (const std::exception& error) {
        fail(what + ": " + error.what());
      }
    }
    if (const auto unmodelled = optional_string(t, "unmodelled", what)) {
      const auto mode = target::parse_unmodelled(*unmodelled);
      if (!mode) fail(what + ": unmodelled is \"stop\", \"warn\" or \"svd\", not \"" + *unmodelled + "\"");
      target.board.unmodelled = *mode;
    }
    add_logs(t, target, what);
    if (target.board.unmodelled == target::Unmodelled::Svd && target.board.svd == nullptr) {
      fail(what + ": unmodelled = \"svd\" needs svd = \"<the chip's SVD file>\"");
    }
    for_each_device(t, what, [&](const toml::table& device) {
      const std::string name = required_string(device, "name", what + ": a device");
      const std::string named = what + ", device '" + name + "'";
      allow_keys(device, named, {"name", "board_device"});
      const std::string original = required_string(device, "board_device", named + " (its board has the devices)");
      if (!target.device_names.emplace(original, name).second) fail(named + ": " + original + " has a name already");
    });
    try {
      spec.devices = target::devices_of(target);
    } catch (const std::exception& error) {
      fail(what + ": " + error.what());
    }
    check_device_names(spec, what);
    spec.target = std::move(target);
    return spec;
  }

  // Where boards and parts are looked for, before those that costar ships.
  std::vector<fs::path> search_dirs() const {
    std::vector<fs::path> dirs{dir_};
    dirs.insert(dirs.end(), other_dirs_.begin(), other_dirs_.end());
    dirs.insert(dirs.end(), image_dirs_.begin(), image_dirs_.end());
    return dirs;
  }

  target::BoardSpec load_board(const std::string& board, const std::string& what) const {
    try {
      return boards_.load(board, search_dirs());
    } catch (const std::exception& failure) {
      fail(what + ": board '" + board + "': " + failure.what());
    }
  }

  template <class F>
  void for_each_device(const toml::table& t, const std::string& machine, F&& f) const {
    const toml::node* devices = t.get("devices");
    if (devices == nullptr) return;
    if (!devices->is_array()) fail(machine + ": devices must be an array of tables");
    for (const toml::node& node : *devices->as_array()) {
      if (!node.is_table()) fail(machine + ": each device must be a table");
      f(*node.as_table());
    }
  }

  void check_device_names(const MachineSpec& spec, const std::string& what) const {
    std::set<std::string_view> names;
    for (const DeviceSpec& device : spec.devices) {
      if (!names.insert(device.name).second) fail(what + ": two devices are named '" + device.name + "'");
    }
  }

  DeviceSpec device(const toml::table& t, const std::string& machine, bool of_guest = false) const {
    DeviceSpec spec{.name = required_string(t, "name", machine + ": a device"), .kind = DeviceKind::Channel};
    const std::string what = machine + ", device '" + spec.name + "'";
    if (of_guest) {
      allow_keys(t, what, {"name", "kind", "irq", "size", "qemu", "mac", "console"});
    } else {
      allow_keys(t, what, {"name", "kind", "irq", "size"});
    }
    const std::string kind = required_string(t, "kind", what);
    if (kind == "registers" || kind == "watchdog") {
      spec.kind = DeviceKind::Registers;
      spec.watchdog = kind == "watchdog";
    } else if (kind == "memory") {
      spec.kind = DeviceKind::Memory;
      // Offsets are 32-bit, so 4 GiB at most, and no more than a size_t holds.
      const auto max_size = static_cast<int64_t>(std::min<uint64_t>(uint64_t{1} << 32, SIZE_MAX));
      const auto size = optional_integer(t, "size", what, 1, max_size);
      if (!size) fail(what + ": a memory device needs a size");
      spec.size = static_cast<size_t>(*size);
    } else if (kind != "channel") {
      fail(what + ": kind must be channel, registers, memory or watchdog");
    }
    if (spec.kind != DeviceKind::Memory && t.contains("size")) fail(what + ": only memory devices have a size");
    if (spec.watchdog && t.contains("irq")) fail(what + ": a watchdog has no irq (it resets the machine)");
    if (const auto irq = optional_integer(t, "irq", what, 0, COSTAR_IRQ_LINES - 1)) {
      spec.irq = static_cast<unsigned>(*irq);
    }
    return spec;
  }

  Wire wire(const toml::table& t) const {
    const std::string what = "wire " + std::to_string(scenario_.wires.size() + 1);
    allow_keys(t, what, {"endpoints", "latency_ms", "latency_us", "latency_ns", "bits_per_second", "bits_per_byte",
                         "byte_stream", "shared_medium", "protocol", "faults", "seed"});
    Wire w{.endpoints = channels(t, what)};
    w.latency = time(t, "latency", what).value_or(0);
    w.bits_per_second = static_cast<uint64_t>(
        optional_integer(t, "bits_per_second", what, 0, std::numeric_limits<int64_t>::max()).value_or(0));
    w.bits_per_byte = static_cast<uint32_t>(optional_integer(t, "bits_per_byte", what, 1, UINT32_MAX).value_or(8));
    w.byte_stream = optional_bool(t, "byte_stream", what);
    w.shared_medium = optional_bool(t, "shared_medium", what);
    if (const auto protocol = optional_string(t, "protocol", what)) {
      const auto known = {"ethernet", "can", "uart", "i2c", "spi", "other"};
      if (std::ranges::find(known, *protocol) == known.end()) {
        fail(what + ": protocol must be ethernet, can, uart, i2c, spi or other");
      }
      w.protocol = *protocol;
    }
    w.faults = faults(t, what);
    w.seed = seed(t, what);
    for (const WireFault& fault : w.faults) {
      if (fault.kind == WireFault::Kind::Line && !w.byte_stream) {
        fail(what + ", fault: noise, framing, parity, break and overrun are a UART's: the wire needs byte_stream = true");
      }
    }
    return w;
  }

  uint64_t seed(const toml::table& t, const std::string& what) const {
    return static_cast<uint64_t>(optional_integer(t, "seed", what, 0, std::numeric_limits<int64_t>::max()).value_or(0));
  }

  std::optional<double> probability(const toml::table& t, std::string_view key, const std::string& what) const {
    const std::optional<double> value = optional_number(t, key, what);
    if (value && !(*value >= 0 && *value <= 1)) fail(what + ": " + std::string(key) + " must be a probability, from 0 to 1");
    return value;
  }

  // The air between radios: a wire of its own kind.
  Wire radio(const toml::table& t, size_t number) const {
    const std::string what = "radio " + std::to_string(number);
    allow_keys(t, what, {"endpoints", "latency_us", "latency_ns", "seed", "path_loss_db", "loss", "corrupt", "links", "faults"});
    Wire w{.endpoints = channels(t, what)};
    RadioMedium medium{.everywhere = radio_link(t, what, {})};
    medium.seed = seed(t, what);
    // A receiver has to know of a transmission before its address has passed,
    // which can take 24 us and is reported 5 us later.
    constexpr Time kLongest = microseconds(24);
    w.latency = time(t, "latency", what).value_or(microseconds(16));
    if (w.latency == 0 || w.latency > kLongest) fail(what + ": the latency must be from 1 ns to 24 us");
    if (const toml::node* links = t.get("links")) {
      if (!links->is_array()) fail(what + ": links must be an array of tables");
      for (const toml::node& node : *links->as_array()) {
        if (!node.is_table()) fail(what + ": each link must be a table");
        const toml::table& link = *node.as_table();
        const std::string which = what + ", link";
        allow_keys(link, which, {"from", "to", "one_way", "path_loss_db", "loss", "corrupt"});
        const size_t from = radio_index(w, link, "from", which), to = radio_index(w, link, "to", which);
        if (from == to) fail(which + ": from and to must be two radios");
        const RadioMedium::Link parsed = radio_link(link, which, medium.everywhere);
        medium.pairs.push_back({from, to, parsed});
        if (!optional_bool(link, "one_way", which)) medium.pairs.push_back({to, from, parsed});
      }
    }
    w.faults = faults(t, what);
    for (const WireFault& fault : w.faults) {
      if (fault.kind != WireFault::Kind::Drop && fault.kind != WireFault::Kind::Corrupt) {
        fail(what + ", fault: " + (fault.kind == WireFault::Kind::Delay ? "nothing delays a radio wave" : "a radio packet is lost or spoilt") +
             ": use drop or corrupt");
      }
    }
    medium.sent.resize(w.endpoints.size());
    w.radio = std::move(medium);
    return w;
  }

  // What `t` says about a link; the rest is as in `otherwise`.
  RadioMedium::Link radio_link(const toml::table& t, const std::string& what, const RadioMedium::Link& otherwise) const {
    const auto probability = [&](std::string_view key, double fallback) {
      const toml::node* node = t.get(key);
      if (node == nullptr) return fallback;
      const std::optional<double> value = node->is_number() ? node->value<double>() : std::nullopt;
      if (!value || !(*value >= 0 && *value <= 1)) fail(what + ": " + std::string(key) + " must be a probability, from 0 to 1");
      return *value;
    };
    const auto path_loss = optional_integer(t, "path_loss_db", what, 0, 200).value_or(otherwise.path_loss_db);
    return {.path_loss_db = static_cast<int>(path_loss),
            .loss = probability("loss", otherwise.loss),
            .corrupt = probability("corrupt", otherwise.corrupt)};
  }

  size_t radio_index(const Wire& air, const toml::table& link, std::string_view key, const std::string& what) const {
    const std::string name = required_string(link, key, what);
    const auto found = std::ranges::find(air.endpoints, endpoint(name, DeviceKind::Channel, what));
    if (found == air.endpoints.end()) fail(what + ": " + name + " is not one of the endpoints");
    return static_cast<size_t>(found - air.endpoints.begin());
  }

  std::vector<Endpoint> channels(const toml::table& t, const std::string& what) const {
    const toml::node* names = t.get("endpoints");
    if (names == nullptr || !names->is_array() || names->as_array()->size() < 2) {
      fail(what + ": endpoints must list at least two \"machine.device\" channels");
    }
    return endpoint_list(*names, "endpoints", what);
  }

  std::vector<Endpoint> endpoint_list(const toml::node& names, const std::string& list, const std::string& what) const {
    std::vector<Endpoint> endpoints;
    if (!names.is_array()) fail(what + ": " + list + " must be an array of \"machine.device\" strings");
    for (const toml::node& node : *names.as_array()) {
      if (!node.is_string()) fail(what + ": " + list + " are \"machine.device\" strings");
      const std::string name = *node.value<std::string>();
      const Endpoint next = endpoint(name, DeviceKind::Channel, what);
      if (std::ranges::find(endpoints, next) != endpoints.end()) fail(what + ": " + list + " list " + name + " twice");
      endpoints.push_back(next);
    }
    return endpoints;
  }

  // `with_nodes`: each may say which nodes of a CAN bus it is for.
  std::vector<WireFault> faults(const toml::table& t, const std::string& what, bool with_nodes = false) const {
    const toml::node* list = t.get("faults");
    if (list == nullptr) return {};
    if (!list->is_array()) fail(what + ": faults must be an array of tables");
    std::vector<WireFault> parsed_faults;
    for (const toml::node& node : *list->as_array()) {
      if (!node.is_table()) fail(what + ": each fault must be a table");
      const toml::table& f = *node.as_table();
      const std::string fault = what + ", fault";
      allow_keys(f, fault, {"kind", "from_ms", "from_us", "from_ns", "until_ms", "until_us", "until_ns", "delay_ms",
                            "delay_us", "delay_ns", "match", "match_hex", "probability", "bits", "bit_rate", "nodes"});
      if (f.contains("nodes") && !with_nodes) fail(fault + ": only a CAN bus's faults have nodes");
      const std::string kind = required_string(f, "kind", fault);
      WireFault parsed{.kind = WireFault::Kind::Drop,
                       .from = time(f, "from", fault).value_or(0),
                       .until = time(f, "until", fault).value_or(kNever),
                       .match = bytes(f, "match", fault).value_or(Frame{}),
                       .probability = probability(f, "probability", fault)};
      static const std::map<std::string, uint32_t> kLine{{"noise", COSTAR_UART_NOISE},
                                                         {"framing", COSTAR_UART_FRAMING},
                                                         {"parity", COSTAR_UART_PARITY},
                                                         {"break", COSTAR_UART_BREAK},
                                                         {"overrun", COSTAR_UART_OVERRUN}};
      const std::optional<Time> delay = time(f, "delay", fault);
      if (kind == "corrupt") {
        parsed.kind = WireFault::Kind::Corrupt;
      } else if (kind == "delay") {
        if (!delay) fail(fault + ": a delay fault needs a delay");
        parsed.kind = WireFault::Kind::Delay;
        parsed.delay = *delay;
      } else if (kind == "duplicate") {
        parsed.kind = WireFault::Kind::Duplicate;
      } else if (kind == "flip") {
        parsed.kind = WireFault::Kind::Flip;
        parsed.bit_rate = probability(f, "bit_rate", fault).value_or(0);
        if (f.contains("bit_rate") && f.contains("bits")) fail(fault + ": give only one of bits and bit_rate");
        if (!f.contains("bit_rate")) {
          parsed.bits = static_cast<uint32_t>(optional_integer(f, "bits", fault, 1, 1'000'000).value_or(1));
        }
      } else if (const auto line = kLine.find(kind); line != kLine.end()) {
        parsed.kind = WireFault::Kind::Line;
        parsed.line = line->second;
      } else if (kind != "drop") {
        fail(fault + ": kind must be drop, corrupt, flip, duplicate, delay, or on a UART noise, framing, parity, break or overrun");
      }
      if (kind != "flip" && (f.contains("bits") || f.contains("bit_rate"))) fail(fault + ": only flip faults have bits");
      if (delay && kind != "delay") fail(fault + ": only delay faults have a delay");
      parsed_faults.push_back(std::move(parsed));
    }
    return parsed_faults;
  }

  ModelSpec model(const toml::table& t) const {
    const std::string what = "model " + std::to_string(scenario_.models.size() + 1);
    const std::string type = required_string(t, "type", what);
    const std::string bus = required_string(t, "bus", what);
    ModelSpec spec{.bus = endpoint(bus, DeviceKind::Channel, what), .part = I2cRegistersSpec{}};
    if (scenario_.machines[spec.bus.machine].image || scenario_.machines[spec.bus.machine].qemu) {
      fail(what + ": its bus " + bus + " must be a device of a passive machine (one without an image)");
    }
    const auto device = [&](std::string_view key, DeviceKind kind) {
      return endpoint(required_string(t, key, what), kind, what);
    };
    const auto i2c_address = [&] {
      const auto address = optional_integer(t, "address", what, 0, 0x7f);
      if (!address) fail(what + " needs its 7-bit I2C address");
      return static_cast<uint8_t>(*address);
    };
    if (type == "i2c-bus") {
      allow_keys(t, what, {"type", "bus"});
      spec.part = I2cBusSpec{};
    } else if (type == "i2c-registers") {
      allow_keys(t, what, {"type", "bus", "address", "registers", "address_bytes", "register_bytes", "little_endian",
                           "auto_increment", "faults"});
      spec.part = I2cRegistersSpec{
          .address = i2c_address(),
          .registers = device("registers", DeviceKind::Registers),
          .address_bytes = static_cast<uint32_t>(optional_integer(t, "address_bytes", what, 1, 2).value_or(1)),
          .register_bytes = static_cast<uint32_t>(optional_integer(t, "register_bytes", what, 1, 4).value_or(1)),
          .little_endian = optional_bool(t, "little_endian", what),
          .auto_increment = optional_bool(t, "auto_increment", what, true),
          .nacks = nacks(t, what)};
    } else if (type == "i2c-eeprom") {
      allow_keys(t, what, {"type", "bus", "address", "memory", "address_bytes", "page_size", "write_time_ms",
                           "write_time_us", "write_time_ns", "faults"});
      I2cEepromSpec part{.address = i2c_address(), .memory = device("memory", DeviceKind::Memory)};
      const size_t size = device_of(part.memory).size;
      part.address_bytes = static_cast<uint32_t>(optional_integer(t, "address_bytes", what, 1, 2).value_or(1));
      const auto page_size = optional_integer(t, "page_size", what, 1, static_cast<int64_t>(size));
      if (!page_size) fail(what + " needs its page_size");
      part.page_size = static_cast<uint32_t>(*page_size);
      part.write_time = time(t, "write_time", what).value_or(0);
      part.nacks = nacks(t, what);
      if (part.address + i2c_eeprom_address_count(part, size) > 0x80) {
        fail(what + ": its memory needs more I2C addresses than there are above " + std::to_string(part.address));
      }
      spec.part = std::move(part);
    } else if (type == "spi-nor") {
      allow_keys(t, what, {"type", "bus", "chip_select", "memory", "jedec_id", "page_size", "program_time_ms",
                           "program_time_us", "program_time_ns", "erase_time_ms", "erase_time_us", "erase_time_ns"});
      const auto chip_select = optional_integer(t, "chip_select", what, 0, 255);
      const auto jedec_id = optional_integer(t, "jedec_id", what, 0, 0xffffff);
      if (!chip_select || !jedec_id) fail(what + " needs its chip_select and jedec_id");
      SpiNorSpec part{.chip_select = static_cast<uint8_t>(*chip_select),
                      .memory = device("memory", DeviceKind::Memory),
                      .jedec_id = static_cast<uint32_t>(*jedec_id)};
      const size_t size = device_of(part.memory).size;
      if (size > size_t{1} << 24) fail(what + ": a SPI NOR flash holds at most 16 MiB (3-byte addresses)");
      part.page_size = static_cast<uint32_t>(
          optional_integer(t, "page_size", what, 1, static_cast<int64_t>(size)).value_or(std::min<size_t>(256, size)));
      part.program_time = time(t, "program_time", what).value_or(0);
      part.erase_time = time(t, "erase_time", what).value_or(0);
      spec.part = std::move(part);
    } else if (type == "part") {
      spec.part = part(t, bus, what);
    } else {
      fail(what + ": type must be i2c-bus, i2c-registers, i2c-eeprom, spi-nor or part");
    }
    // The other models on its bus are of its kind, and answer other
    // addresses or chip selects.
    const auto [first, count] = addresses(spec);
    for (const ModelSpec& other : scenario_.models) {
      if (other.bus != spec.bus) continue;
      if (other.is_spi() != spec.is_spi()) fail(what + ": I2C and SPI models can't share " + bus);
      const auto [other_first, other_count] = addresses(other);
      if (first < other_first + other_count && other_first < first + count) {
        fail(what + ": another model on " + bus + " answers " + (spec.is_spi() ? "chip select " : "I2C address ") +
             std::to_string(std::max(first, other_first)));
      }
    }
    return spec;
  }

  // The I2C addresses (or SPI chip selects) a model answers: the first, and
  // how many.
  std::pair<uint32_t, uint32_t> addresses(const ModelSpec& spec) const {
    if (std::holds_alternative<I2cBusSpec>(spec.part)) return {0, 0};
    if (const auto* part = std::get_if<I2cEepromSpec>(&spec.part)) {
      return {part->address, i2c_eeprom_address_count(*part, device_of(part->memory).size)};
    }
    return {spec.address(), 1};
  }

  // A part that a file describes.
  PartSpec part(const toml::table& t, const std::string& bus, const std::string& what) const {
    allow_keys(t, what, {"type", "part", "bus", "address", "chip_select", "device", "pins", "initial", "faults"});
    const std::string name = required_string(t, "part", what);
    PartSpec spec;
    try {
      spec.type = load_part(find_part(name, search_dirs()));
    } catch (const std::exception& failure) {
      fail(what + ": " + failure.what());
    }
    const auto chip_select = optional_integer(t, "chip_select", what, 0, 255);
    const auto address = optional_integer(t, "address", what, 0, 0x7f);
    if (chip_select && address) fail(what + ": give its address (on I2C) or its chip_select (on SPI)");
    spec.spi = chip_select || !spec.type->i2c;
    if (spec.spi) {
      if (!chip_select) fail(what + " needs its chip_select");
      spec.address = static_cast<uint8_t>(*chip_select);
    } else {
      const std::optional<uint8_t> usual = spec.type->i2c->address;
      if (!address && !usual) fail(what + " needs its 7-bit I2C address");
      spec.address = address ? static_cast<uint8_t>(*address) : *usual;
    }
    spec.device = endpoint(required_string(t, "device", what), DeviceKind::Registers, what);
    if (spec.device.machine != endpoint(bus, DeviceKind::Channel, what).machine) {
      fail(what + ": its device must be on the same machine as its bus " + bus);
    }
    if (const toml::node* pins = t.get("pins")) {
      if (!pins->is_table()) fail(what + ": pins must be a table");
      for (const auto& [pin, to] : *pins->as_table()) {
        if (!to.is_string()) fail(what + ": pin " + std::string(pin.str()) + " must be a string");
        spec.pins.push_back(part_pin(std::string(pin.str()), *to.value<std::string>(), what));
      }
    }
    if (const toml::node* initial = t.get("initial")) {
      if (!initial->is_table()) fail(what + ": initial must be a table");
      for (const auto& [quantity, value] : *initial->as_table()) {
        if (!value.is_number()) fail(what + ": initial " + std::string(quantity.str()) + " must be a number");
        spec.initial.emplace(quantity.str(), *value.value<double>());
      }
    }
    spec.nacks = nacks(t, what);
    if (spec.spi && !spec.nacks.empty()) fail(what + ": only a part on I2C can NACK its address");
    try {
      PartModel{spec};
    } catch (const std::exception& failure) {
      fail(what + ": " + failure.what());
    }
    return spec;
  }

  // Where a part's pin goes: "machine.gpio.9", pin 9 of a GPIO device, or
  // "machine.device[41]", a register that is 1 while the pin is high.
  PartPin part_pin(const std::string& pin, const std::string& to, const std::string& what) const {
    if (to.ends_with(']')) {
      const auto [device, reg] = register_place(to, what + ": pin " + pin);
      return {pin, device, reg, 1};
    }
    const auto [device, number] = pin_place(to, what + ": pin " + pin);
    const DeviceSpec& port = device_of(device);
    if (port.pins == 0) return {pin, device, 0, 1u << number};
    return {pin, device, port.first_pin_register + number, 1};
  }

  // "machine.gpio.9": pin 9 of a GPIO device.
  std::pair<Endpoint, uint32_t> pin_place(const std::string& text, const std::string& what) const {
    const size_t split = text.rfind('.');
    uint32_t number = 0;
    const char* end = text.data() + text.size();
    const char* start = split == std::string::npos ? end : text.data() + split + 1;
    const auto [stop, error] = std::from_chars(start, end, number);
    if (error != std::errc() || stop != end) {
      fail(what + ": '" + text + "' should be machine.gpio.pin or machine.device[register]");
    }
    const Endpoint device = endpoint(text.substr(0, split), DeviceKind::Registers, what);
    const DeviceSpec& port = device_of(device);
    if (scenario_.machines[device.machine].target && port.pins == 0) {
      fail(what + ": " + text.substr(0, split) + " is not a GPIO port");
    }
    const uint32_t pins = port.pins == 0 ? 32 : port.pins;
    if (number >= pins) fail(what + ": " + device.device + " has pins 0 to " + std::to_string(pins - 1));
    return {device, number};
  }

  // [[lin]]: a LIN bus, with a machine for costar's node on it.
  LinSpec lin(const toml::table& t) {
    LinSpec spec{.machine = static_cast<uint32_t>(scenario_.machines.size())};
    const std::string name = required_string(t, "name", "lin " + std::to_string(scenario_.lins.size() + 1));
    const std::string what = "lin " + name;
    allow_keys(t, what, {"name", "endpoints", "bits_per_second", "checksum", "frames", "faults", "seed"});
    if (std::ranges::find(scenario_.machines, name, &MachineSpec::name) != scenario_.machines.end()) {
      fail(what + ": a machine has this name");
    }
    const toml::node* endpoints = t.get("endpoints");
    if (endpoints == nullptr) fail(what + ": endpoints must list the UARTs on the bus");
    Wire wire{.endpoints = endpoint_list(*endpoints, "endpoints", what)};
    wire.endpoints.push_back({spec.machine, "bus"});
    spec.bits_per_second = static_cast<uint64_t>(optional_integer(t, "bits_per_second", what, 1'000, 1'000'000).value_or(19'200));
    wire.bits_per_second = spec.bits_per_second;
    wire.bits_per_byte = 10;
    wire.byte_stream = wire.shared_medium = wire.echo = true;
    wire.protocol = "uart";
    wire.faults = faults(t, what);
    wire.seed = seed(t, what);
    spec.classic = classic_checksum(t, what).value_or(false);
    for_each_table(t, "frames", [&](const toml::table& f) { spec.frames.push_back(lin_frame(f, what + ", frame")); });
    scenario_.machines.push_back({.name = name, .devices = lin_devices()});
    scenario_.wires.push_back(std::move(wire));
    return spec;
  }

  // [[usb]]: a cable from a device controller to costar's host, a machine.
  UsbHostSpec usb(const toml::table& t) {
    UsbHostSpec spec{.machine = static_cast<uint32_t>(scenario_.machines.size())};
    const std::string name = required_string(t, "name", "usb " + std::to_string(scenario_.usb_hosts.size() + 1));
    const std::string what = "usb " + name;
    allow_keys(t, what, {"name", "device", "attached", "faults", "seed"});
    if (std::ranges::find(scenario_.machines, name, &MachineSpec::name) != scenario_.machines.end()) {
      fail(what + ": a machine has this name");
    }
    const Endpoint device = endpoint(required_string(t, "device", what), DeviceKind::Channel, what + ": device");
    const auto has_it = [&](const Wire& wire) { return wire.attaches(device); };
    if (std::ranges::any_of(scenario_.wires, has_it)) {
      fail(what + ": " + scenario_.machines[device.machine].name + "." + device.device + " is on another wire");
    }
    if (t.contains("attached")) spec.attached = optional_bool(t, "attached", what);
    // A device answers 2 to 6.5 bit times after a packet, and models take none.
    constexpr Time kTurnaround = 400, kCable = 26;
    Wire wire{.endpoints = {device, {spec.machine, "usb"}},
              .latency = kTurnaround + kCable,
              .bits_per_second = usb::kBitsPerSecond,
              .protocol = "usb",
              .usb = true};
    // Sync, check bits and end of a packet, which frames do not have.
    constexpr Time kFraming = 2'474;
    wire.latency += kFraming;
    wire.faults = faults(t, what);
    wire.seed = seed(t, what);
    for (WireFault& fault : wire.faults) {
      if (fault.kind != WireFault::Kind::Drop && fault.kind != WireFault::Kind::Corrupt) {
        fail(what + ", fault: a USB packet is lost or spoilt: use drop or corrupt");
      }
      // Whoever gets a packet with wrong check bits says nothing.
      fault.kind = WireFault::Kind::Drop;
    }
    scenario_.machines.push_back({.name = name, .devices = usb_host_devices()});
    scenario_.wires.push_back(std::move(wire));
    return spec;
  }

  std::optional<bool> classic_checksum(const toml::table& t, const std::string& what) const {
    const auto checksum = optional_string(t, "checksum", what);
    if (!checksum) return std::nullopt;
    if (*checksum != "classic" && *checksum != "enhanced") fail(what + ": checksum must be classic or enhanced");
    return *checksum == "classic";
  }

  LinFrame lin_frame(const toml::table& t, const std::string& what) const {
    allow_keys(t, what, {"id", "length", "checksum", "response", "response_hex", "every_ms", "every_us", "every_ns", "from_ms",
                         "from_us", "from_ns"});
    const auto id = optional_integer(t, "id", what, 0, 0x3F);
    if (!id) fail(what + " needs an id");
    LinFrame frame{.id = static_cast<uint8_t>(*id), .classic = classic_checksum(t, what), .response = bytes(t, "response", what)};
    if (const auto length = optional_integer(t, "length", what, 1, 8)) frame.length = static_cast<uint8_t>(*length);
    if (frame.response && (frame.response->empty() || frame.response->size() > 8)) fail(what + ": a response has 1 to 8 bytes");
    if (frame.response && frame.length) fail(what + ": a response has its own length");
    frame.period = time(t, "every", what);
    if (frame.period == Time{0}) fail(what + ": every must be positive");
    const std::optional<Time> first = time(t, "from", what);
    if (first && !frame.period) fail(what + ": from goes with every");
    frame.first = first.value_or(0);
    return frame;
  }

  // [[can]]: a bus that arbitrates, acknowledges and counts errors.
  CanWire can_wire(const toml::table& t) const {
    std::string what = "can " + std::to_string(scenario_.can_wires.size() + 1);
    allow_keys(t, what, {"name", "endpoints", "bits_per_second", "data_bits_per_second", "seed", "faults"});
    CanWire wire;
    wire.name = optional_string(t, "name", what).value_or("");
    if (!wire.name.empty()) what += " (" + wire.name + ")";
    wire.endpoints = channels(t, what);
    for (const Endpoint& endpoint : wire.endpoints) {
      const auto has_it = [&](const auto& other) { return std::ranges::find(other.endpoints, endpoint) != other.endpoints.end(); };
      if (std::ranges::any_of(scenario_.can_wires, has_it) || std::ranges::any_of(scenario_.wires, has_it)) {
        fail(what + ": " + scenario_.machines[endpoint.machine].name + "." + endpoint.device + " is on another bus or wire");
      }
    }
    constexpr int64_t kFastest = 10'000'000;
    const auto rate = optional_integer(t, "bits_per_second", what, 1'000, kFastest);
    if (!rate) fail(what + " needs bits_per_second");
    wire.bits_per_second = static_cast<uint64_t>(*rate);
    wire.data_bits_per_second =
        static_cast<uint64_t>(optional_integer(t, "data_bits_per_second", what, *rate, kFastest).value_or(0));
    wire.seed = seed(t, what);
    const std::vector<WireFault> all = faults(t, what, /*with_nodes=*/true);
    for (size_t f = 0; f < all.size(); ++f) {
      const std::string which = what + ", fault " + std::to_string(f + 1);
      if (all[f].kind == WireFault::Kind::Line || all[f].kind == WireFault::Kind::Delay) {
        fail(which + ": on a CAN bus it is drop, corrupt, flip or duplicate");
      }
      CanFault fault{.fault = all[f]};
      const toml::table& table = *(*t.get("faults")->as_array())[f].as_table();
      if (table.contains("nodes")) {
        if (all[f].kind == WireFault::Kind::Duplicate) fail(which + ": duplicate happens to the whole bus");
        for (const Endpoint& node : endpoint_list(*table.get("nodes"), "nodes", which)) {
          const auto found = std::ranges::find(wire.endpoints, node);
          if (found == wire.endpoints.end()) fail(which + ": nodes must be among the bus's endpoints");
          fault.nodes.push_back(static_cast<uint32_t>(found - wire.endpoints.begin()));
        }
      }
      wire.faults.push_back(std::move(fault));
    }
    return wire;
  }

  // [[gpio]]: a wire between pins.
  GpioWire gpio_wire(const toml::table& t) const {
    std::string what = "gpio " + std::to_string(scenario_.gpio_wires.size() + 1);
    allow_keys(t, what, {"name", "pins", "from", "to", "resets", "invert", "pull", "delay_ms", "delay_us", "delay_ns", "bounce"});
    GpioWire wire{.name = optional_string(t, "name", what).value_or(""), .pins = {}};
    if (!wire.name.empty()) what += " ('" + wire.name + "')";
    const bool both_ways = t.contains("pins");
    if (both_ways == t.contains("from")) fail(what + " needs one of pins and from");
    if (both_ways && t.contains("to")) fail(what + ": to goes with from");
    const auto add = [&](std::string_view key, bool drives, bool listens) {
      const toml::node* node = t.get(key);
      if (node == nullptr) return;
      const auto each = [&](const toml::node& pin) {
        wire.pins.push_back(wired_pin(pin, drives, listens, what + ": " + std::string(key)));
      };
      if (!node->is_array()) return each(*node);
      for (const toml::node& pin : *node->as_array()) each(pin);
    };
    if (both_ways) {
      add("pins", true, true);
    } else {
      add("from", true, false);
      add("to", false, true);
    }
    for (const std::string& machine : strings(t, "resets", what)) {
      wire.pins.push_back({.kind = WiredPin::Kind::Reset, .device = {machine_id(machine, what + ": resets"), ""}, .listens = true});
    }
    if (wire.pins.size() < 2 && !both_ways) fail(what + " has nothing at its other end: give to or resets");
    for (size_t i = 0; i < wire.pins.size(); ++i) {
      for (size_t j = 0; j < i; ++j) {
        const WiredPin &a = wire.pins[i], &b = wire.pins[j];
        if (a.kind == b.kind && a.device == b.device && a.number == b.number) fail(what + ": a pin is on it twice");
      }
    }
    wire.invert = optional_bool(t, "invert", what);
    if (wire.invert && both_ways) fail(what + ": only a wire with from and to can invert");
    const std::string pull = optional_string(t, "pull", what).value_or("none");
    if (pull != "none" && pull != "up" && pull != "down") fail(what + ": pull must be up, down or none");
    wire.pull = pull == "up" ? Pull::Up : pull == "down" ? Pull::Down : Pull::None;
    wire.delay = time(t, "delay", what).value_or(0);
    if (const toml::node* bounce = t.get("bounce")) {
      const std::string key = what + ": bounce";
      if (!bounce->is_table()) fail(key + " must be a table");
      const toml::table& b = *bounce->as_table();
      allow_keys(b, key, {"time_ms", "time_us", "time_ns", "edges", "seed"});
      const auto lasts = time(b, "time", key);
      if (!lasts || *lasts == 0) fail(key + " needs a time above 0");
      wire.bounce = {.time = *lasts,
                     .edges = static_cast<uint32_t>(optional_integer(b, "edges", key, 1, 1000).value_or(5)),
                     .seed = static_cast<uint64_t>(
                         optional_integer(b, "seed", key, 0, std::numeric_limits<int64_t>::max()).value_or(0))};
    }
    return wire;
  }

  // "machine.gpio.9", "machine.device[2]", or { pin = one of these, open_drain = true }.
  WiredPin wired_pin(const toml::node& node, bool drives, bool listens, const std::string& what) const {
    WiredPin pin{.device = {}, .drives = drives, .listens = listens};
    std::string place;
    if (const toml::table* t = node.as_table()) {
      allow_keys(*t, what, {"pin", "open_drain"});
      place = required_string(*t, "pin", what);
      pin.open_drain = optional_bool(*t, "open_drain", what);
      if (pin.open_drain && !drives) fail(what + ": open_drain is for pins that drive");
    } else if (const auto text = node.value_exact<std::string>()) {
      place = *text;
    } else {
      fail(what + ": a pin is \"machine.gpio.pin\", \"machine.device[register]\" or a table with such a pin");
    }
    if (place.ends_with(']')) {
      pin.kind = WiredPin::Kind::Register;
      std::tie(pin.device, pin.number) = register_place(place, what);
      if (drives) pin.listens = false;  // the register says what it does, not what it sees
    } else {
      std::tie(pin.device, pin.number) = pin_place(place, what);
    }
    if (scenario_.machines[pin.device.machine].qemu && pin.kind == WiredPin::Kind::Register) {
      fail(what + ": a QEMU machine's pins are machine.device.pin");
    }
    return pin;
  }

  // A model's `faults`: windows in which it NACKs its address.
  std::vector<NackWindow> nacks(const toml::table& t, const std::string& what) const {
    std::vector<NackWindow> out;
    const toml::node* faults = t.get("faults");
    if (faults == nullptr) return out;
    if (!faults->is_array()) fail(what + ": faults must be an array of tables");
    for (const toml::node& node : *faults->as_array()) {
      if (!node.is_table()) fail(what + ": each fault must be a table");
      const toml::table& f = *node.as_table();
      const std::string fault = what + ", fault";
      allow_keys(f, fault, {"kind", "from_ms", "from_us", "from_ns", "until_ms", "until_us", "until_ns"});
      if (required_string(f, "kind", fault) != "nack") fail(fault + ": kind must be nack");
      out.push_back({.from = time(f, "from", fault).value_or(0), .until = time(f, "until", fault).value_or(kNever)});
    }
    return out;
  }

  Input input(const toml::table& t, const std::string& what) const {
    allow_keys(t, what, {"at_ms", "at_us", "at_ns", "target", "deliver", "deliver_hex", "send", "send_hex", "write",
                         "write_hex", "offset", "register", "value", "power", "symbol", "line", "break_bits"});
    const std::string target = required_string(t, "target", what);
    Input in{.kind = Input::Kind::Deliver, .at = time(t, "at", what).value_or(0), .target = {}};
    int kinds = 0;
    if (auto data = bytes(t, "deliver", what)) {
      in.kind = Input::Kind::Deliver, in.data = *data, ++kinds;
    }
    if (auto data = bytes(t, "send", what)) {
      in.kind = Input::Kind::Send, in.data = *data, ++kinds;
    }
    if (auto data = bytes(t, "write", what)) {
      in.kind = Input::Kind::WriteMemory, in.data = *data, ++kinds;
    }
    if (t.contains("register")) {
      in.kind = Input::Kind::SetRegister, ++kinds;
      in.reg = static_cast<uint32_t>(*optional_integer(t, "register", what, 0, UINT32_MAX));
      in.value = static_cast<uint32_t>(optional_integer(t, "value", what, 0, UINT32_MAX).value_or(0));
    } else if (t.contains("value")) {
      fail(what + ": value goes with register");
    }
    if (const auto power = optional_string(t, "power", what)) {
      in.kind = Input::Kind::Power, ++kinds;
      if (*power == "off") {
        in.power = Input::Power::Off;
      } else if (*power == "on") {
        in.power = Input::Power::On;
      } else if (*power != "reset") {
        fail(what + ": power must be off, on or reset");
      }
    }
    if (kinds != 1) fail(what + ": needs exactly one of deliver, send, write, register or power");
    const bool on_a_line = in.kind == Input::Kind::Deliver || in.kind == Input::Kind::Send;
    in.flags = line_flags(t, what);
    if (in.flags != 0 && !on_a_line) fail(what + ": line goes with deliver or send");
    if (in.kind == Input::Kind::Power) {
      if (target.find('.') != std::string::npos) fail(what + ": a power input's target is a machine, not a device");
      if (t.contains("offset")) fail(what + ": offset goes with write");
      in.target = {machine_id(target, what), ""};
      return in;
    }

    if (const auto symbol = optional_string(t, "symbol", what)) {
      if (in.kind != Input::Kind::WriteMemory) fail(what + ": symbol goes with write");
      if (target.find('.') != std::string::npos) fail(what + ": a symbol's target is a machine, not a device");
      in.kind = Input::Kind::WriteVariable;
      in.target = {machine_id(target, what), ""};
      in.symbol = *symbol;
      in.offset = static_cast<uint32_t>(optional_integer(t, "offset", what, 0, UINT32_MAX).value_or(0));
      if (scenario_.machines[in.target.machine].qemu) fail(what + ": costar can't reach the memory of a QEMU machine");
      if (!scenario_.machines[in.target.machine].image) fail(what + ": '" + target + "' has no firmware");
      return in;
    }

    const DeviceKind kind = in.kind == Input::Kind::SetRegister   ? DeviceKind::Registers
                            : in.kind == Input::Kind::WriteMemory ? DeviceKind::Memory
                                                                  : DeviceKind::Channel;
    in.target = endpoint(target, kind, what);
    if (in.kind == Input::Kind::WriteMemory) {
      in.offset = static_cast<uint32_t>(optional_integer(t, "offset", what, 0, UINT32_MAX).value_or(0));
      if (in.offset + in.data.size() > device_of(in.target).size) fail(what + ": write runs past the end of memory");
    } else if (t.contains("offset")) {
      fail(what + ": offset goes with write");
    }
    return in;
  }

  // What a UART's receiver finds wrong with an input's bytes: `line = ["framing",
  // "noise"]`, or a break of `break_bits`.
  uint32_t line_flags(const toml::table& t, const std::string& what) const {
    static const std::map<std::string, uint32_t> kNames{{"parity", COSTAR_UART_PARITY},
                                                        {"framing", COSTAR_UART_FRAMING},
                                                        {"noise", COSTAR_UART_NOISE},
                                                        {"overrun", COSTAR_UART_OVERRUN},
                                                        {"break", COSTAR_UART_BREAK}};
    uint32_t flags = 0;
    for (const std::string& name : strings(t, "line", what)) {
      const auto found = kNames.find(name);
      if (found == kNames.end()) fail(what + ": line lists parity, framing, noise, overrun or break, not " + name);
      flags |= found->second;
    }
    if (const auto bits = optional_integer(t, "break_bits", what, 1, 255)) {
      if (!(flags & COSTAR_UART_BREAK)) fail(what + ": break_bits goes with line = [\"break\"]");
      flags |= COSTAR_UART_BREAK_BITS(static_cast<uint32_t>(*bits));
    }
    return flags;
  }

  // [[input]] with `csv`: a file's columns, each played into a register.  A row
  // whose value is the same as before, or isn't there, writes nothing.
  void recorded_inputs(const toml::table& t, const std::string& what) {
    allow_keys(t, what, {"csv", "at_ms", "at_us", "at_ns", "time", "time_unit", "columns"});
    struct Column {
      size_t place;
      std::string name;
      Endpoint target;
      uint32_t reg;
      double scale = 1;
      double offset = 0;
      std::optional<uint32_t> last = {};
    };
    const std::map<std::string, double> units{{"s", 1e9}, {"ms", 1e6}, {"us", 1e3}, {"ns", 1}};
    const auto unit = units.find(optional_string(t, "time_unit", what).value_or("ms"));
    if (unit == units.end()) fail(what + ": time_unit must be s, ms, us or ns");
    const Time start = time(t, "at", what).value_or(0);
    const toml::table* columns = t["columns"].as_table();
    if (columns == nullptr || columns->empty()) fail(what + ": needs columns: { name = \"machine.device[register]\" }");
    try {
      const CsvFile file(dir_ / required_string(t, "csv", what));
      const size_t when = file.column(optional_string(t, "time", what).value_or("time"));
      std::vector<Column> all;
      for (const auto& [name, node] : *columns) {
        const std::string column = what + " column '" + std::string(name.str()) + "'";
        const toml::table* more = node.as_table();
        if (more != nullptr) allow_keys(*more, column, {"target", "scale", "offset"});
        const auto target = more != nullptr ? required_string(*more, "target", column) : node.value<std::string>();
        if (!target) fail(column + " must be \"machine.device[register]\", or a table with that as its target");
        const auto [device, reg] = register_place(*target, column);
        all.push_back({.place = file.column(name.str()), .name = std::string(name.str()), .target = device, .reg = reg});
        if (more != nullptr) {
          all.back().scale = optional_number(*more, "scale", column).value_or(1);
          all.back().offset = optional_number(*more, "offset", column).value_or(0);
        }
      }
      Time last = start;
      for (const CsvFile::Row& row : file.rows()) {
        const double at = std::round(file.number(row, when) * unit->second);
        if (!(at >= 0) || at >= 9e18) file.fail(row, "its time must be positive, and fit in 64-bit nanoseconds");
        const Time now = time_add(start, static_cast<Time>(at));
        if (now < last) file.fail(row, "times go backwards");
        last = now;
        for (Column& column : all) {
          if (row.fields[column.place].empty()) continue;
          const double value = std::round(file.number(row, column.place) * column.scale + column.offset);
          if (!(value >= INT32_MIN && value <= UINT32_MAX)) {
            file.fail(row, "column '" + column.name + "' gives " + std::to_string(value) + ", which doesn't fit in a register");
          }
          const auto written = static_cast<uint32_t>(static_cast<int64_t>(value));
          if (column.last == written) continue;
          column.last = written;
          scenario_.inputs.push_back({.kind = Input::Kind::SetRegister, .at = now, .target = column.target,
                                      .reg = column.reg, .value = written});
        }
      }
    } catch (const std::runtime_error& error) {
      const std::string text = error.what();
      if (text.starts_with(source_.string() + ": ")) throw;
      fail(what + ": " + text);
    }
  }

  // "machine.device[41]": a register of a registers device.
  std::pair<Endpoint, uint32_t> register_place(const std::string& text, const std::string& what) const {
    const size_t open = text.rfind('[');
    uint32_t reg = 0;
    const char* const end = text.data() + text.size() - 1;
    if (open == std::string::npos || text.back() != ']') fail(what + ": '" + text + "' should be machine.device[register]");
    const auto [stop, error] = std::from_chars(text.data() + open + 1, end, reg);
    if (error != std::errc() || stop != end) fail(what + ": '" + text + "' should be machine.device[register]");
    return {endpoint(text.substr(0, open), DeviceKind::Registers, what), reg};
  }

  std::optional<double> optional_number(const toml::table& t, std::string_view key, const std::string& what) const {
    const toml::node* node = t.get(key);
    if (node == nullptr) return std::nullopt;
    if (!node->is_number()) fail(what + ": " + std::string(key) + " must be a number");
    return node->value<double>();
  }

  BridgeSpec bridge(const toml::table& t) const {
    const std::string what = "bridge " + std::to_string(scenario_.bridges.size() + 1);
    allow_keys(t, what, {"endpoint", "kind", "local", "remote", "address", "framing", "interface", "link"});
    BridgeSpec spec{.endpoint = endpoint(required_string(t, "endpoint", what), DeviceKind::Channel, what),
                    .kind = BridgeSpec::Kind::Udp};
    const std::string kind = required_string(t, "kind", what);
    const auto only = [&](std::initializer_list<std::string_view> keys) {
      allow_keys(t, what + " (" + kind + ")", keys);
    };
    if (kind == "udp") {
      only({"endpoint", "kind", "local", "remote"});
      spec.local = required_string(t, "local", what);
      spec.remote = optional_string(t, "remote", what).value_or("");
    } else if (kind == "tcp-listen" || kind == "tcp-connect") {
      only({"endpoint", "kind", "address", "framing"});
      spec.kind = kind == "tcp-listen" ? BridgeSpec::Kind::TcpListen : BridgeSpec::Kind::TcpConnect;
      spec.address = required_string(t, "address", what);
      const std::string framing = optional_string(t, "framing", what).value_or("length");
      if (framing == "raw") {
        spec.framing = Framing::Raw;
      } else if (framing != "length") {
        fail(what + ": framing must be length or raw");
      }
    } else if (kind == "tap") {
      only({"endpoint", "kind", "interface"});
      spec.kind = BridgeSpec::Kind::Tap;
      spec.interface = required_string(t, "interface", what);
    } else if (kind == "pty") {
      only({"endpoint", "kind", "link"});
      spec.kind = BridgeSpec::Kind::Pty;
      spec.link = optional_string(t, "link", what).value_or("");
      if (!spec.link.empty()) spec.link = (dir_ / spec.link).string();
    } else {
      fail(what + ": kind must be udp, tcp-listen, tcp-connect, tap or pty");
    }
    return spec;
  }

  std::vector<std::string> strings(const toml::table& t, std::string_view key, const std::string& what) const {
    std::vector<std::string> out;
    const toml::node* node = t.get(key);
    if (node == nullptr) return out;
    if (!node->is_array()) fail(what + ": " + std::string(key) + " must be an array of strings");
    for (const toml::node& element : *node->as_array()) {
      if (!element.is_string()) fail(what + ": " + std::string(key) + " must be an array of strings");
      out.push_back(*element.value<std::string>());
    }
    return out;
  }

  // What the golden trace covers: trace_machines, trace_labels and
  // trace_exclude_labels, as `costar run`'s --machine, --label and
  // --exclude-label.
  void golden_filter(const toml::table& t) {
    const std::string what = "[expect]";
    TraceFilter& filter = scenario_.golden_filter;
    for (const std::string& machine : strings(t, "trace_machines", what)) {
      filter.machines.push_back(machine_id(machine, what + ": trace_machines"));
    }
    filter.labels = strings(t, "trace_labels", what);
    filter.excluded_labels = strings(t, "trace_exclude_labels", what);
    if (!filter.empty() && !scenario_.expected_trace) fail(what + ": trace_machines and trace_labels go with trace");
  }

  Expectation expectation(const toml::table& t, bool present, size_t index) const {
    const std::string what = (present ? "expect.event " : "expect.no ") + std::to_string(index);
    allow_keys(t, what, {"label", "machine", "value", "text", "contains", "after_ms", "after_us", "after_ns", "before_ms",
                         "before_us", "before_ns"});
    Expectation e{.present = present, .label = required_string(t, "label", what), .name = what};
    if (const auto machine = optional_string(t, "machine", what)) e.machine = machine_id(*machine, what);
    if (const auto value = optional_integer(t, "value", what, 0, UINT32_MAX)) e.value = static_cast<uint32_t>(*value);
    e.text = optional_string(t, "text", what);
    e.contains = optional_string(t, "contains", what);
    if (e.value && e.text) fail(what + ": give only one of value and text");
    if (e.contains && (e.value || e.text)) fail(what + ": contains goes without value and text");
    e.after = time(t, "after", what).value_or(0);
    e.before = time(t, "before", what).value_or(kNever);
    if (e.after > e.before) fail(what + ": after is later than before");
    return e;
  }

  ProfileSpec profile_spec(const toml::node& node) const {
    const std::string what = "[profile]";
    if (!node.is_table()) fail(what + " must be a table");
    const toml::table& t = *node.as_table();
    allow_keys(t, what, {"file", "from_ms", "from_us", "from_ns", "until_ms", "until_us", "until_ns", "shortest_ms", "shortest_us",
                         "shortest_ns"});
    ProfileSpec spec{.files = {}};
    for (const std::string& file : names(t, "file", what)) spec.files.push_back(dir_ / file);
    if (spec.files.empty()) fail(what + " needs a file, or a list of them");
    spec.from = time(t, "from", what).value_or(spec.from);
    spec.until = time(t, "until", what).value_or(spec.until);
    spec.shortest = time(t, "shortest", what).value_or(spec.shortest);
    return spec;
  }

  // ── Hooks ─────────────────────────────────────────────────────────

  // The machine that `t` names: it can leave that out if only one runs a target binary.
  uint32_t target_of(const toml::table& t, const std::string& what) const {
    std::optional<uint32_t> id;
    if (const auto name = optional_string(t, "machine", what)) {
      id = machine_id(*name, what);
    } else {
      const auto runs_target = [](const MachineSpec& machine) { return machine.target.has_value(); };
      if (std::ranges::count_if(scenario_.machines, runs_target) > 1) fail(what + " needs a machine: several run target binaries");
      const auto found = std::ranges::find_if(scenario_.machines, runs_target);
      if (found != scenario_.machines.end()) id = static_cast<uint32_t>(found - scenario_.machines.begin());
    }
    if (!id || !scenario_.machines[*id].target) fail(what + " is for a machine that runs a target binary (an ELF for Arm or RISC-V)");
    return *id;
  }

  // A number, text or a truth value, as target::Calls::is() takes it.
  std::string value_text(const toml::node& node, const std::string& what) const {
    if (const auto text = node.value_exact<std::string>()) return *text;
    if (const auto number = node.value_exact<int64_t>()) return std::to_string(*number);
    if (const auto number = node.value_exact<double>()) return std::format("{}", *number);
    if (const auto yes = node.value_exact<bool>()) return *yes ? "true" : "false";
    fail(what + " must be a number, a string, true or false");
  }

  std::vector<target::Hook::Named> named_values(const toml::table& t, std::string_view key, const std::string& what) const {
    std::vector<target::Hook::Named> all;
    const toml::node* node = t.get(key);
    if (node == nullptr) return all;
    if (!node->is_table()) fail(what + ": " + std::string(key) + " must be a table, { name = value }");
    for (const auto& [name, value] : *node->as_table()) {
      all.push_back({std::string(name.str()), value_text(value, what + ": " + std::string(key) + "." + std::string(name.str()))});
    }
    return all;
  }

  // A name, or a list of them.
  std::vector<std::string> names(const toml::table& t, std::string_view key, const std::string& what) const {
    const toml::node* node = t.get(key);
    if (node != nullptr && node->is_string()) return {*node->value<std::string>()};
    return strings(t, key, what);
  }

  void hook(const toml::table& t, const std::string& what) {
    using On = target::Hook::On;
    allow_keys(t, what, {"machine", "name", "call", "at", "watch", "interrupt", "access", "arguments", "skip", "times", "from_ms",
                         "from_us", "from_ns", "until_ms", "until_us", "until_ns", "accesses", "bytes", "log", "log_return",
                         "return", "registers"});
    target::Hook hook{.name = optional_string(t, "name", what).value_or(what)};
    unsigned places = 0;
    for (const auto& [key, on] : {std::pair{"call", On::Call}, std::pair{"at", On::Address}, std::pair{"watch", On::Watch},
                                  std::pair{"interrupt", On::Interrupt}, std::pair{"access", On::Access}}) {
      if (!t.contains(key)) continue;
      ++places;
      hook.on = on;
      hook.what = names(t, key, what);
    }
    if (places != 1 || hook.what.empty()) fail(what + " needs one of call, at, watch, interrupt and access");
    const auto only_for = [&](std::initializer_list<const char*> keys, std::initializer_list<On> kinds, const char* text) {
      for (const char* key : keys) {
        if (t.contains(key) && std::ranges::find(kinds, hook.on) == kinds.end()) fail(what + ": " + key + " goes with " + text);
      }
    };
    only_for({"arguments", "log_return", "return"}, {On::Call}, "call");
    only_for({"registers"}, {On::Call, On::Address}, "call or at");
    only_for({"accesses"}, {On::Watch, On::Access}, "watch or access");
    only_for({"bytes"}, {On::Watch}, "watch");

    hook.arguments = named_values(t, "arguments", what);
    hook.set = named_values(t, "registers", what);
    hook.after = static_cast<uint64_t>(optional_integer(t, "skip", what, 0, INT64_MAX).value_or(0));
    hook.times = static_cast<uint64_t>(optional_integer(t, "times", what, 1, INT64_MAX).value_or(0));
    hook.from = time(t, "from", what).value_or(0);
    hook.until = time(t, "until", what).value_or(kNever);
    if (const auto accesses = optional_string(t, "accesses", what)) {
      if (*accesses != "read" && *accesses != "write") fail(what + ": accesses is \"read\" or \"write\" (both: leave it out)");
      hook.reads = *accesses == "read";
      hook.writes = !hook.reads;
    }
    hook.size = static_cast<uint32_t>(optional_integer(t, "bytes", what, 1, 4096).value_or(0));
    hook.log = optional_bool(t, "log", what, true);
    hook.log_return = optional_bool(t, "log_return", what);
    if (const toml::node* result = t.get("return")) {
      const auto number = result->value_exact<int64_t>();
      if (!number) fail(what + ": return must be a whole number");
      hook.result = *number;
    }
    scenario_.machines[target_of(t, what)].target->hooks.push_back(std::move(hook));
  }

  // log_calls, log_returns and log_accesses of a machine.
  void add_logs(const toml::table& t, target::TargetSpec& target, const std::string& what) const {
    const std::vector<std::string> calls = names(t, "log_calls", what), returns = names(t, "log_returns", what),
                                   accesses = names(t, "log_accesses", what);
    if (!calls.empty()) target.hooks.push_back({.on = target::Hook::On::Call, .what = calls});
    if (!returns.empty()) target.hooks.push_back({.on = target::Hook::On::Call, .what = returns, .log_return = true});
    if (!accesses.empty()) target.hooks.push_back({.on = target::Hook::On::Access, .what = accesses});
  }

  Expectation expected_call(const toml::table& t, const std::string& what) {
    allow_keys(t, what, {"machine", "function", "arguments", "returns", "times", "after_ms", "after_us", "after_ns", "before_ms",
                         "before_us", "before_ns"});
    const uint32_t machine = target_of(t, what);
    Expectation e{.present = true, .label = "hook", .machine = machine, .name = what};
    const auto times = optional_integer(t, "times", what, 0, INT64_MAX);
    if (times == 0) e.present = false;
    if (times > 0) e.times = static_cast<uint64_t>(*times);
    e.after = time(t, "after", what).value_or(0);
    e.before = time(t, "before", what).value_or(kNever);
    if (e.after > e.before) fail(what + ": after is later than before");

    target::Hook hook{.on = target::Hook::On::Call, .what = {required_string(t, "function", what)}, .name = what};
    hook.from = e.after;
    hook.until = e.before;
    hook.arguments = named_values(t, "arguments", what);
    if (const toml::node* returns = t.get("returns")) hook.returned = value_text(*returns, what + ": returns");
    for (const target::Hook::Named& argument : hook.arguments) {
      e.call += (e.call.empty() ? "" : ", ") + argument.name + "=" + argument.value;
    }
    e.call = hook.what.front() + "(" + e.call + ")" + (hook.returned ? " returning " + *hook.returned : "");
    scenario_.machines[machine].target->hooks.push_back(std::move(hook));
    return e;
  }

  // ── Overrides and sweeps ──────────────────────────────────────────

  // Set `o.value` at `o.key` in the file's tables (see Override).
  void set(toml::table& root, const Override& o) const {
    const std::string what = "--set " + o.key;
    std::vector<std::string> steps;
    for (size_t start = 0;;) {
      const size_t dot = o.key.find('.', start);
      steps.push_back(o.key.substr(start, dot - start));
      if (steps.back().empty()) fail(what + ": a key is names separated by '.'");
      if (dot == std::string::npos) break;
      start = dot + 1;
    }
    toml::node* node = &root;
    std::string path;  // the steps taken, for messages
    for (size_t i = 0; i < steps.size();) {
      const std::string where = path.empty() ? "the scenario" : path;
      std::string taken = steps[i];
      if (toml::table* table = node->as_table()) {
        if (i + 1 == steps.size()) {
          assign(*table, steps[i], o.value);
          return;
        }
        node = table->get(steps[i]);
        if (node == nullptr) fail(what + ": " + where + " has no " + steps[i]);
        i += 1;
      } else if (toml::array* array = node->as_array()) {
        const auto [index, used] = element(*array, steps, i, what, where);
        if (i + used == steps.size()) {
          if (used != 1) fail(what + ": a key must follow " + steps[i] + "." + steps[i + 1]);
          with_value(o.value, [&](const auto& value) {
            array->replace(array->cbegin() + static_cast<ptrdiff_t>(index), value);
          });
          return;
        }
        node = array->get(index);
        taken = std::to_string(index + 1);
        i += used;
      } else {
        fail(what + ": " + where + " is a value, not a table");
      }
      path += (path.empty() ? "" : ".") + taken;
    }
  }

  // The element of `array` that steps[i] (and maybe steps[i + 1]) select: a
  // position from 1, a table's `name`, or a wire's endpoint.  Returns its
  // index and how many steps it took.
  std::pair<size_t, size_t> element(const toml::array& array, const std::vector<std::string>& steps, size_t i,
                                    const std::string& what, const std::string& where) const {
    const std::string& step = steps[i];
    size_t position = 0;
    const auto [end, error] = std::from_chars(step.data(), step.data() + step.size(), position);
    if (error == std::errc() && end == step.data() + step.size()) {
      if (position < 1 || position > array.size()) {
        fail(what + ": " + where + " has " + std::to_string(array.size()) + " element(s), not " + step);
      }
      return {position - 1, 1};
    }
    for (size_t index = 0; index < array.size(); ++index) {
      const toml::table* table = array.get(index)->as_table();
      if (table != nullptr && table->get("name") != nullptr && table->get("name")->value<std::string>() == step) {
        return {index, 1};
      }
    }
    // A wire by one of its endpoints: two steps, machine and device.
    if (i + 1 < steps.size()) {
      const std::string endpoint = step + "." + steps[i + 1];
      std::optional<size_t> found;
      for (size_t index = 0; index < array.size(); ++index) {
        const toml::table* table = array.get(index)->as_table();
        const toml::array* endpoints = table != nullptr && table->get("endpoints") != nullptr
                                           ? table->get("endpoints")->as_array()
                                           : nullptr;
        if (endpoints == nullptr) continue;
        for (const toml::node& e : *endpoints) {
          if (e.value<std::string>() != endpoint) continue;
          if (found) fail(what + ": more than one of " + where + " has the endpoint " + endpoint);
          found = index;
        }
      }
      if (found) return {*found, 2};
    }
    fail(what + ": " + where + " has nothing named " + step);
  }

  // Call `f` with `text` as a TOML value, or as a string if it isn't one.
  template <class F>
  static void with_value(const std::string& text, F&& f) {
    toml::table parsed;
    try {
      parsed = toml::parse("value = " + text);
    } catch (const toml::parse_error&) {
    }
    if (parsed.size() != 1 || !parsed.contains("value")) parsed = toml::table{{"value", text}};
    parsed.get("value")->visit(f);
  }

  // `table.key = text`.  A time replaces the same time in other units.
  static void assign(toml::table& table, const std::string& key, const std::string& text) {
    for (const std::string_view suffix : {"_ms", "_us", "_ns"}) {
      if (!key.ends_with(suffix)) continue;
      const std::string base = key.substr(0, key.size() - suffix.size());
      for (const char* other : {"_ms", "_us", "_ns"}) table.erase(base + other);
    }
    with_value(text, [&](const auto& value) { table.insert_or_assign(key, value); });
  }

  Sweep sweep(const toml::table& t) const {
    const std::string what = "sweep " + std::to_string(scenario_.sweeps.size() + 1);
    allow_keys(t, what, {"key", "values", "range"});
    Sweep out{.key = required_string(t, "key", what), .values = {}};
    const toml::node* values = t.get("values");
    const toml::node* range = t.get("range");
    if ((values == nullptr) == (range == nullptr)) fail(what + ": needs one of values and range");
    if (values != nullptr) {
      if (!values->is_array() || values->as_array()->empty()) fail(what + ": values must be a non-empty array");
      for (const toml::node& value : *values->as_array()) {
        if (value.is_array() || value.is_table()) fail(what + ": each value must be a number, string or boolean");
        if (value.is_floating_point()) {
          out.values.push_back(float_text(*value.value<double>()));
          continue;
        }
        std::ostringstream text;
        value.visit([&text](const auto& v) { text << v; });
        out.values.push_back(text.str());
      }
      return out;
    }
    const toml::array* bounds = range->as_array();
    if (bounds == nullptr || bounds->size() != 3 || !std::ranges::all_of(*bounds, [](const toml::node& n) {
          return n.is_number();
        })) {
      fail(what + ": range must be [from, to, step], numbers");
    }
    // A range has at most max_runs values (it would have more combinations),
    // and kMaxSweepValues in any case: it is generated in full.
    const uint64_t limit = std::min(scenario_.max_runs, kMaxSweepValues);
    const auto too_many = [&] {
      fail(what + (limit == kMaxSweepValues ? ": range has too many values"
                                            : ": range has more values than max_runs (" +
                                                  std::to_string(scenario_.max_runs) + ")"));
    };
    if (std::ranges::all_of(*bounds, [](const toml::node& n) { return n.is_integer(); })) {
      const int64_t from = *(*bounds)[0].value<int64_t>(), to = *(*bounds)[1].value<int64_t>();
      const int64_t step = *(*bounds)[2].value<int64_t>();
      if (step <= 0 || from > to) fail(what + ": range needs from <= to and a positive step");
      // Distances in unsigned arithmetic: they may not fit in an int64_t.
      const auto distance = [](int64_t a, int64_t b) { return static_cast<uint64_t>(b) - static_cast<uint64_t>(a); };
      if (distance(from, to) / static_cast<uint64_t>(step) >= limit) too_many();
      for (int64_t v = from;; v += step) {
        out.values.push_back(std::to_string(v));
        if (distance(v, to) < static_cast<uint64_t>(step)) break;
      }
      return out;
    }
    const double from = *(*bounds)[0].value<double>(), to = *(*bounds)[1].value<double>();
    const double step = *(*bounds)[2].value<double>();
    if (!std::isfinite(from) || !std::isfinite(to) || !std::isfinite(step) || !(step > 0) || !(from <= to)) {
      fail(what + ": range needs finite numbers, from <= to and a positive step");
    }
    // The end is included if a step lands on it, give or take rounding, and
    // values are rounded to the decimals the range was written with.
    int decimals = 0;
    for (const double bound : {from, to, step}) {
      const std::string text = std::format("{}", bound);
      if (text.find('e') != std::string::npos) decimals = -1;  // shortest form it is
      const size_t dot = text.find('.');
      if (decimals >= 0 && dot != std::string::npos) {
        decimals = std::max(decimals, static_cast<int>(text.size() - dot - 1));
      }
    }
    // Each value must be above the last: a step too small for the values'
    // precision would repeat one forever.
    double last = 0;
    for (uint64_t i = 0;; ++i) {
      double value = from + static_cast<double>(i) * step;
      if (!std::isfinite(value) || value - to > step * 1e-9) break;
      if (decimals >= 0) value = std::stod(std::format("{:.{}f}", value, decimals));
      if (i > 0 && !(value > last)) fail(what + ": range does not advance (its step is too small for its values)");
      if (i == limit) too_many();
      out.values.push_back(float_text(value));
      last = value;
    }
    return out;
  }

  // The shortest text that reads back as `value`, and as a TOML float.
  static std::string float_text(double value) {
    std::string text = std::format("{}", value);
    if (text.find_first_of(".eEn") == std::string::npos) text += ".0";  // "nan" and "inf" have an n
    return text;
  }

  // Sweeps are checked when the scenario is loaded, like the rest of it:
  // each value parses on its own, and there aren't too many combinations.
  void check_sweeps(const toml::table& root) const {
    uint64_t runs = 1;
    for (const Sweep& sweep : scenario_.sweeps) {
      if (runs > scenario_.max_runs / sweep.values.size()) {
        fail("the sweeps have more combinations than max_runs (" + std::to_string(scenario_.max_runs) + ")");
      }
      runs *= sweep.values.size();
    }
    if (!check_sweeps_) return;
    for (size_t i = 0; i < scenario_.sweeps.size(); ++i) {
      for (const std::string& value : scenario_.sweeps[i].values) {
        toml::table copy = root;
        const Override o{scenario_.sweeps[i].key, value};
        try {
          Parser parser(source_, image_dirs_, boards_, false);
          parser.other_dirs_ = other_dirs_;
          parser.set(copy, o);
          parser.parse(copy);
        } catch (const std::runtime_error& error) {
          fail("sweep " + std::to_string(i + 1) + " (" + o.text() + "): " + without_source(error.what()));
        }
      }
    }
  }

  // An error's message without the "<source>: " this parser puts first.
  std::string without_source(std::string_view message) const {
    const std::string prefix = source_.string() + ": ";
    return std::string(message.starts_with(prefix) ? message.substr(prefix.size()) : message);
  }

  PlantSpec plant(const toml::table& t) const {
    const std::string type = required_string(t, "type", "a plant");
    const std::string what = "plant '" + type + "'";
    const std::optional<Time> period = time(t, "period", what);
    if (!period || *period == 0) fail(what + " needs a positive period");
    PlantSpec spec{.type = type, .period = *period};
    for (const auto& [key, node] : t) {
      const std::string name(key.str());
      if (name == "type" || name == "period_ms" || name == "period_us" || name == "period_ns") continue;
      if (const auto i = node.value_exact<int64_t>()) {
        spec.params[name] = *i;
      } else if (const auto d = node.value_exact<double>()) {
        spec.params[name] = *d;
      } else if (const auto s = node.value_exact<std::string>()) {
        spec.params[name] = *s;
      } else {
        fail(what + ": parameter " + name + " must be a number or a string");
      }
    }
    return spec;
  }

  fs::path source_;
  fs::path dir_;
  std::vector<fs::path> other_dirs_ = {};  // of the scenarios that this one extends
  std::vector<fs::path> image_dirs_;
  const BoardSource& boards_;
  bool check_sweeps_;
  Scenario scenario_;
};

void apply(Machine& machine, const Input& input) {
  const std::string& device = input.target.device;
  switch (input.kind) {
    case Input::Kind::Deliver: machine.deliver(device, input.data, input.flags); break;
    case Input::Kind::Send: machine.send(device, input.data, input.flags); break;
    case Input::Kind::SetRegister: machine.set_register(device, input.reg, input.value); break;
    case Input::Kind::WriteMemory: machine.write_memory(device, input.offset, input.data); break;
    case Input::Kind::WriteVariable: machine.write_variable(input.symbol, input.offset, input.data); break;
    case Input::Kind::WriteCpuRegister: {
      uint64_t value = 0;
      for (size_t i = input.data.size(); i-- > 0;) value = value << 8 | input.data[i];
      machine.write_register(input.symbol, value);
      break;
    }
    case Input::Kind::AddHook: machine.target_cpu().add_hook(*input.hook); break;
    case Input::Kind::RemoveHook: machine.target_cpu().remove_hook(input.symbol); break;
    case Input::Kind::ReturnFromCall: machine.return_from_call(input.result); break;
    case Input::Kind::Power:
      if (input.power != Input::Power::On) machine.power_off();
      if (input.power != Input::Power::Off) machine.power_on();
      break;
  }
}

// "m0 label value=3 at or before 15000000 ns", for messages.
std::string describe(const Expectation& e, const Scenario& scenario) {
  std::string out = e.machine ? scenario.machines.at(*e.machine).name : "any machine";
  out += e.call.empty() ? " " + e.label : " to call " + e.call;
  if (e.value) out += " " + std::to_string(*e.value);
  if (e.text) out += " \"" + *e.text + "\"";
  if (e.contains) out += " with \"" + *e.contains + "\"";
  if (e.after != 0) out += " at or after " + std::to_string(e.after) + " ns";
  if (e.before != kNever) out += " at or before " + std::to_string(e.before) + " ns";
  return out;
}

}  // namespace

uint32_t Scenario::machine_id(std::string_view machine) const {
  for (uint32_t id = 0; id < machines.size(); ++id) {
    if (machines[id].name == machine) return id;
  }
  throw std::invalid_argument("scenario " + name + " has no machine named " + std::string(machine));
}

Override parse_override(std::string_view text) {
  const size_t equals = text.find('=');
  if (equals == std::string_view::npos || equals == 0) {
    throw std::invalid_argument("--set needs KEY=VALUE, not '" + std::string(text) + "'");
  }
  return {std::string(text.substr(0, equals)), std::string(text.substr(equals + 1))};
}

const BoardSource& board_files() {
  static const BoardSource files{
      .load = [](const std::string& name, const std::vector<fs::path>& dirs) { return target::load_board(target::find_board(name, dirs)); },
      .types = &target::catalog()};
  return files;
}

Scenario parse_scenario(std::string_view text, const fs::path& source, const std::vector<fs::path>& image_dirs,
                        const std::vector<Override>& overrides, const BoardSource& boards) {
  return Parser(source, image_dirs, boards).parse(text, overrides);
}

std::vector<std::vector<Override>> sweep_combinations(const Scenario& scenario) {
  if (scenario.sweeps.empty()) return {};
  std::vector<std::vector<Override>> out{{}};
  for (const Sweep& sweep : scenario.sweeps) {
    std::vector<std::vector<Override>> next;
    for (const std::vector<Override>& combination : out) {
      for (const std::string& value : sweep.values) {
        next.push_back(combination);
        next.back().push_back({sweep.key, value});
      }
    }
    out = std::move(next);
  }
  return out;
}

Scenario load_scenario(const fs::path& file, const std::vector<fs::path>& image_dirs,
                       const std::vector<Override>& overrides, const BoardSource& boards) {
  std::ifstream in(file, std::ios::binary);
  if (!in || !fs::is_regular_file(file)) throw std::runtime_error("cannot read " + file.string());
  const std::string text(std::istreambuf_iterator<char>(in), {});
  if (in.bad()) throw std::runtime_error("cannot read " + file.string());
  return parse_scenario(text, file, image_dirs, overrides, boards);
}

void Input::state(target::StateIo& io) {
  io(kind, at, target.machine, target.device, data, reg, value, offset, power, symbol, result, flags);
  bool has_hook = hook != nullptr;
  io(has_hook);
  if (!has_hook) return;
  target::Hook copy = hook ? *hook : target::Hook{};
  copy.state(io);
  hook = std::make_shared<const target::Hook>(std::move(copy));
}

void schedule_input(World& world, const Input& input) {
  world.at(input.at, input.target.machine, [&world, input] { apply(world.machine(input.target.machine), input); });
}

std::vector<std::string> check_expectations(const Scenario& scenario, const Trace& trace) {
  std::vector<std::string> failures;
  for (const Expectation& e : scenario.expectations) {
    const auto matches = [&e](const TraceRecord& r) {
      if (!e.call.empty() && !(*r.text).starts_with(e.name + ": ")) return false;
      return r.label == e.label && r.at >= e.after && r.at <= e.before && (!e.machine || r.machine == *e.machine) &&
             (!e.value || r.value == *e.value) && (!e.text || r.text == *e.text) &&
             (!e.contains || (r.text && (*r.text).find(*e.contains) != std::string::npos));
    };
    if (e.times) {
      const auto times = static_cast<uint64_t>(std::ranges::count_if(trace.records(), matches));
      if (times != *e.times) failures.push_back(std::format("{}: expected {} {} times, but it was {}", e.name, describe(e, scenario), *e.times, times));
      continue;
    }
    const auto found = std::ranges::find_if(trace.records(), matches);
    if (e.present && found == trace.records().end()) {
      failures.push_back(e.name + ": expected " + describe(e, scenario) + ", but it never happened");
    } else if (!e.present && found != trace.records().end()) {
      failures.push_back(e.name + ": expected no " + describe(e, scenario) + ", but got: " + format(*found));
    }
  }
  return failures;
}

static Machine& add_guest(World& world, const MachineSpec& machine) {
  return world.add_machine([&machine](Outside& outside) {
    return qemu::make_guest_cpu(machine.name, *machine.qemu, machine.devices, machine.console, outside);
  });
}

void build_world(const Scenario& scenario, World& world, const PlantFactories& plants) {
  if (scenario.stall_limit) world.set_stall_limit(*scenario.stall_limit);
  if (scenario.stack_check) world.set_stack_check(*scenario.stack_check);
  if (scenario.quantum) world.set_quantum(*scenario.quantum);
  for (const MachineSpec& machine : scenario.machines) {
    Machine& added = machine.qemu      ? add_guest(world, machine)
                     : !machine.image  ? world.add_passive_machine(machine.devices)
                     : machine.target  ? world.add_machine(*machine.image, *machine.target)
                                       : world.add_machine(*machine.image, machine.devices);
    added.set_name(machine.name);
    if (machine.stack_check) added.set_stack_check(*machine.stack_check);
    if (machine.block_ps) added.set_block_ps(*machine.block_ps);
  }
  for (const Wire& wire : scenario.wires) world.connect(wire);
  for (const GpioWire& wire : scenario.gpio_wires) world.connect_pins(wire);
  for (const CanWire& wire : scenario.can_wires) world.connect_can(wire);
  add_models(world, scenario.models);
  for (const LinSpec& lin : scenario.lins) world.add_model({lin.machine, "bus"}, make_lin_node(lin));
  for (const UsbHostSpec& host : scenario.usb_hosts) world.add_model({host.machine, "usb"}, make_usb_host(host));
  for (const Input& input : scenario.inputs) schedule_input(world, input);
  for (const BridgeSpec& bridge : scenario.bridges) {
    switch (bridge.kind) {
      case BridgeSpec::Kind::Udp: world.bridge(bridge.endpoint, udp_link(bridge.local, bridge.remote)); break;
      case BridgeSpec::Kind::TcpListen:
        world.bridge(bridge.endpoint, tcp_listen_link(bridge.address, bridge.framing));
        break;
      case BridgeSpec::Kind::TcpConnect:
        world.bridge(bridge.endpoint, tcp_connect_link(bridge.address, bridge.framing));
        break;
      case BridgeSpec::Kind::Tap: world.bridge(bridge.endpoint, tap_link(bridge.interface)); break;
      case BridgeSpec::Kind::Pty: world.bridge(bridge.endpoint, pty_link(bridge.link)); break;
    }
  }
  for (const PlantSpec& plant : scenario.plants) {
    const auto factory = plants.find(plant.type);
    if (factory == plants.end()) throw std::runtime_error("unknown plant type '" + plant.type + "'");
    world.add_plant(factory->second(plant.params, scenario), plant.period);
  }
}

}  // namespace costar

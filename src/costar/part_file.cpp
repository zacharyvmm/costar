#include "costar/part_file.hpp"

#include <algorithm>
#include <charconv>
#include <format>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <map>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <toml++/toml.hpp>

#if __has_include("costar/os.hpp")
#include "costar/os.hpp"
#endif

namespace costar {

namespace fs = std::filesystem;

namespace {

// The first names of every part: the register address, and two that only a
// register's `on_write` may use.
constexpr int kPointer = 0, kWritten = 1, kPrevious = 2;

class WriteNames final : public ScriptNames {
 public:
  explicit WriteNames(const PartType& part) : part_(part) {}
  std::optional<Name> find_value(std::string_view name) const override {
    if (name == "written") return Name{kWritten, false, false};
    if (name == "previous") return Name{kPrevious, false, false};
    return part_.find_value(name);
  }
  std::optional<int> find_timer(std::string_view name) const override { return part_.find_timer(name); }
  std::optional<int> find_fifo(std::string_view name) const override { return part_.find_fifo(name); }
  size_t fifo_width(int fifo) const override { return part_.fifo_width(fifo); }

 private:
  const PartType& part_;
};

constexpr uint64_t mask_of(unsigned bits) { return bits >= 64 ? ~uint64_t{0} : (uint64_t{1} << bits) - 1; }

class Reader {
 public:
  explicit Reader(std::string file) : file_(std::move(file)) {}

  // Say where `f`'s errors are.
  template <class F>
  auto within(const toml::node& node, F&& f) const {
    try {
      return f();
    } catch (const std::runtime_error& error) {
      fail(node, error.what());
    }
  }

  std::shared_ptr<const PartType> read(std::string_view text) {
    try {
      root_ = toml::parse(text, file_);
    } catch (const toml::parse_error& error) {
      throw std::runtime_error(std::format("{}:{}: {}", file_, error.source().begin.line, error.description()));
    }
    allow_keys(root_, {"name", "i2c", "spi", "quantity", "variable", "register", "value", "timer", "fifo", "output", "pin",
                       "on_reset", "on_stop"});
    part_->name = string(root_, "name").value_or(fs::path(file_).stem().string());
    using Kind = PartType::Name::Kind;
    part_->names.push_back({Kind::Pointer, "pointer", 0});
    part_->names.push_back({Kind::Written, "written", 0});
    part_->names.push_back({Kind::Previous, "previous", 0});

    // First everything that has a name, so that scripts can use it wherever
    // it stands, and then the scripts.
    each("quantity", [this](const std::string& name, const toml::table& t) { quantity(name, t); });
    each("variable", [this](const std::string& name, const toml::node& node) { variable(name, node); });
    each("timer", [this](const std::string& name, const toml::table& t) {
      allow_keys(t, {"run"});
      part_->timers.push_back({name, {}});
    });
    each("fifo", [this](const std::string& name, const toml::table& t) { fifo(name, t); });
    each("register", [this](const std::string& name, const toml::table& t) { register_layout(name, t); });
    each("value", [this](const std::string& name, const toml::node& node) {
      Expression value = expression(node);
      add_name(node, {Kind::Value, name, part_->values.size(), 0, 0, value.real()});
      part_->values.push_back({name, std::move(value)});
    });

    size_t index = 0;
    each("timer", [&](const std::string&, const toml::table& t) { part_->timers[index++].run = script(t, "run"); });
    index = 0;
    each("register", [&](const std::string&, const toml::table& t) { register_behaviour(part_->registers[index++], t); });
    each("output", [this](const std::string& name, const toml::table& t) { output(name, t); });
    each("pin", [this](const std::string& name, const toml::table& t) {
      allow_keys(t, {"level"});
      part_->pins.push_back({name, required_expression(t, "level")});
    });
    part_->on_reset = script(root_, "on_reset");
    part_->on_stop = script(root_, "on_stop");
    part_->i2c = bus("i2c");
    part_->spi = bus("spi");
    if (!part_->i2c && !part_->spi) fail(root_, "a part needs an [i2c] or [spi] table: how it is addressed");
    check_addresses();
    return part_;
  }

 private:
  using Kind = PartType::Name::Kind;

  // ── What has a name ─────────────────────────────────────────────────

  void add_name(const toml::node& node, PartType::Name name) {
    if (part_->find_value(name.text)) fail(node, "there are two things called '" + name.text + "'");
    part_->names.push_back(std::move(name));
  }

  void quantity(const std::string& name, const toml::table& t) {
    allow_keys(t, {"register", "per_unit", "initial", "unit"});
    string(t, "unit");  // for readers
    const uint32_t reg = device_register(t);
    add_name(t, {Kind::Quantity, name, part_->quantities.size(), 0, 0, true});
    part_->quantities.push_back({name, reg, per_unit(t), number(t, "initial").value_or(0)});
  }

  void variable(const std::string& name, const toml::node& node) {
    Value initial;
    if (const auto integer = node.value_exact<int64_t>()) {
      initial = Value::of(*integer);
    } else if (const auto real = node.value_exact<double>()) {
      initial = Value::of(*real);
    } else {
      fail(node, "a variable's value must be a number: 0 for an integer, 0.0 for a real number");
    }
    add_name(node, {Kind::Variable, name, part_->variables.size(), 0, 0, initial.real, true});
    part_->variables.push_back({name, initial});
  }

  void fifo(const std::string& name, const toml::table& t) {
    allow_keys(t, {"depth", "values", "full"});
    const auto depth = integer(t, "depth", 1, 65536);
    if (!depth) fail(t, "a FIFO needs its depth");
    const std::string full = string(t, "full").value_or("drop-oldest");
    if (full != "drop-oldest" && full != "drop-newest") fail(*t.get("full"), "full must be drop-oldest or drop-newest");
    part_->fifos.push_back(
        {name, static_cast<size_t>(integer(t, "values", 1, 16).value_or(1)), static_cast<size_t>(*depth), full == "drop-newest"});
  }

  void register_layout(const std::string& name, const toml::table& t) {
    allow_keys(t, {"address", "bytes", "order", "reset", "writable", "fields", "value", "ready", "next", "on_select",
                   "on_read", "on_write"});
    PartType::Register r{.name = name};
    r.bytes = static_cast<uint32_t>(integer(t, "bytes", 1, 8).value_or(1));
    const std::string order = string(t, "order").value_or("big");
    if (order != "big" && order != "little") fail(*t.get("order"), "order must be big (the high byte first) or little");
    r.little_endian = order == "little";
    r.kept = !t.contains("value") || t.contains("reset") || t.contains("writable") || t.contains("fields");
    if (r.kept && r.bytes > 4) fail(t, "a register of more than 4 bytes can't keep what is written to it: it needs a value, and nothing else");
    r.addresses = addresses(t);
    if (r.kept && r.addresses.size() > 1) fail(t, "a register with several addresses can't keep what is written to it");
    const auto all = static_cast<int64_t>(mask_of(8 * std::min(r.bytes, 7u)));
    r.reset = static_cast<uint32_t>(integer(t, "reset", 0, all).value_or(0));
    r.writable = static_cast<uint64_t>(integer(t, "writable", 0, all).value_or(0));
    const size_t index = part_->registers.size();
    if (r.kept) add_name(t, {Kind::Register, name, index, 0, mask_of(8 * r.bytes), false, true});
    if (const toml::node* fields = t.get("fields")) {
      if (!fields->is_table()) fail(*fields, "fields must be a table");
      for (const auto& [field, place] : in_order(*fields->as_table())) {
        const auto [low, high] = bits(*place, 8 * r.bytes);
        add_name(*place, {Kind::Field, name + "." + field, index, low, mask_of(high - low + 1), false, true});
      }
    }
    part_->registers.push_back(std::move(r));
  }

  // One, or a list of them.
  std::vector<uint32_t> addresses(const toml::table& t) const {
    const toml::node* node = t.get("address");
    if (node == nullptr) fail(t, "a register needs its address");
    const auto address = [this](const toml::node& item) {
      const auto value = item.value_exact<int64_t>();
      if (!value || *value < 0 || *value > 0xFFFF) fail(item, "an address must be an integer from 0 to 0xFFFF");
      return static_cast<uint32_t>(*value);
    };
    const toml::array* list = node->as_array();
    if (list == nullptr) return {address(*node)};
    if (list->empty()) fail(*node, "a register needs an address");
    std::vector<uint32_t> all;
    for (const toml::node& item : *list) all.push_back(address(item));
    return all;
  }

  // 7, or "7:4": the lowest and highest bit.
  std::pair<unsigned, unsigned> bits(const toml::node& node, unsigned width) const {
    unsigned low = 0, high = 0;
    if (const auto bit = node.value_exact<int64_t>(); bit && *bit >= 0 && *bit < width) {
      low = high = static_cast<unsigned>(*bit);
      return {low, high};
    }
    const std::string text = node.value_exact<std::string>().value_or("");
    const char *start = text.data(), *end = start + text.size();
    const auto first = std::from_chars(start, end, high);
    if (first.ec == std::errc() && first.ptr != end && *first.ptr == ':') {
      const auto second = std::from_chars(first.ptr + 1, end, low);
      if (second.ec == std::errc() && second.ptr == end && low <= high && high < width) return {low, high};
    }
    fail(node, std::format("a field is a bit (7) or its highest and lowest (\"7:4\"), below {}", width));
  }

  // ── What it does ────────────────────────────────────────────────────

  void register_behaviour(PartType::Register& r, const toml::table& t) {
    if (t.contains("value")) r.value = integer_expression(t, "value");
    if (t.contains("ready")) r.ready = required_expression(t, "ready");
    if (t.contains("next")) r.next = integer_expression(t, "next");
    r.on_select = script(t, "on_select");
    r.on_read = script(t, "on_read");
    r.on_write = script(t, "on_write", WriteNames(*part_));
  }

  void output(const std::string& name, const toml::table& t) {
    allow_keys(t, {"register", "per_unit", "value", "unit"});
    string(t, "unit");
    part_->outputs.push_back({name, device_register(t), per_unit(t), required_expression(t, "value")});
  }

  std::optional<PartType::Bus> bus(const char* kind) {
    const toml::node* node = root_.get(kind);
    if (node == nullptr) return std::nullopt;
    if (!node->is_table()) fail(*node, std::string("[") + kind + "] must be a table");
    const toml::table& t = *node->as_table();
    const bool spi = std::string_view(kind) == "spi";
    spi ? allow_keys(t, {"address_bytes", "read", "increment"}) : allow_keys(t, {"address", "address_bytes", "increment"});
    PartType::Bus bus;
    if (const auto address = integer(t, "address", 0, 0x7F)) bus.address = static_cast<uint8_t>(*address);
    bus.address_bytes = static_cast<uint32_t>(integer(t, "address_bytes", 1, 2).value_or(1));
    const auto all = static_cast<uint32_t>(mask_of(8 * bus.address_bytes));
    if (spi) {
      const auto read = integer(t, "read", 1, all);
      if (!read) fail(t, "a part on SPI needs `read`: the bit of the address that is set to read");
      bus.read_bit = static_cast<uint32_t>(*read);
    }
    if (const toml::node* increment = t.get("increment")) {
      if (increment->is_integer()) {
        bus.increment_bit = static_cast<uint32_t>(*integer(t, "increment", 1, all));
      } else if (const auto always = increment->value_exact<bool>()) {
        bus.increment = Expression(*always ? "1" : "0", *part_);
      } else {
        bus.increment = expression(*increment);
      }
    }
    bus.address_mask = all & ~(bus.read_bit | bus.increment_bit);
    return bus;
  }

  // Two registers can't have the same address, nor two things the same
  // register of the device.
  void check_addresses() const {
    std::map<uint32_t, std::string> taken;
    for (const PartType::Register& r : part_->registers) {
      for (const uint32_t address : r.addresses) {
        const auto [other, is_new] = taken.emplace(address, r.name);
        if (!is_new) fail(root_, std::format("registers {} and {} both have address {:#x}", other->second, r.name, address));
      }
    }
    std::vector<uint32_t> used;
    for (const auto& quantity : part_->quantities) used.push_back(quantity.reg);
    for (const auto& output : part_->outputs) used.push_back(output.reg);
    std::ranges::sort(used);
    if (const auto twice = std::ranges::adjacent_find(used); twice != used.end()) {
      fail(root_, std::format("two quantities or outputs are register {}", *twice));
    }
  }

  // ── Reading TOML ────────────────────────────────────────────────────

  [[noreturn]] void fail(const toml::node& node, const std::string& what) const {
    throw std::runtime_error(std::format("{}:{}: {}", file_, node.source().begin.line, what));
  }

  static std::vector<std::pair<std::string, const toml::node*>> in_order(const toml::table& table) {
    std::vector<std::pair<std::string, const toml::node*>> entries;
    for (const auto& [key, node] : table) entries.emplace_back(key.str(), &node);
    std::ranges::stable_sort(entries, {}, [](const auto& entry) {
      const toml::source_position at = entry.second->source().begin;
      return std::pair(at.line, at.column);
    });
    return entries;
  }

  // Every entry of [`key`], in the order they are written.
  template <class F>
  void each(const char* key, F&& f) {
    const toml::node* node = root_.get(key);
    if (node == nullptr) return;
    if (!node->is_table()) fail(*node, std::format("{0} must be tables: [{0}.<name>]", key));
    for (const auto& [name, entry] : in_order(*node->as_table())) {
      if constexpr (std::is_invocable_v<F, const std::string&, const toml::node&>) {
        f(name, *entry);
      } else {
        if (!entry->is_table()) fail(*entry, std::format("[{}.{}] must be a table", key, name));
        f(name, *entry->as_table());
      }
    }
  }

  void allow_keys(const toml::table& t, std::initializer_list<std::string_view> keys) const {
    for (const auto& [key, node] : t) {
      if (std::ranges::find(keys, key.str()) == keys.end()) fail(node, "unknown key '" + std::string(key.str()) + "'");
    }
  }

  std::optional<std::string> string(const toml::table& t, std::string_view key) const {
    const toml::node* node = t.get(key);
    if (node == nullptr) return std::nullopt;
    if (!node->is_string()) fail(*node, std::string(key) + " must be a string");
    return node->value<std::string>();
  }

  std::optional<int64_t> integer(const toml::table& t, std::string_view key, int64_t min, int64_t max) const {
    const toml::node* node = t.get(key);
    if (node == nullptr) return std::nullopt;
    const auto value = node->value_exact<int64_t>();
    if (!value || *value < min || *value > max) fail(*node, std::format("{} must be an integer from {} to {}", key, min, max));
    return value;
  }

  std::optional<double> number(const toml::table& t, std::string_view key) const {
    const toml::node* node = t.get(key);
    if (node == nullptr) return std::nullopt;
    if (!node->is_number()) fail(*node, std::string(key) + " must be a number");
    return node->value<double>();
  }

  double per_unit(const toml::table& t) const {
    const double value = number(t, "per_unit").value_or(1);
    if (!(value > 0)) fail(*t.get("per_unit"), "per_unit must be above 0");
    return value;
  }

  uint32_t device_register(const toml::table& t) const {
    const auto reg = integer(t, "register", 0, kPartRegisters - 1);
    if (!reg) fail(t, "it needs its register, in the part's device");
    return static_cast<uint32_t>(*reg);
  }

  // Scripts are strings, or numbers if that is all they are.
  Expression expression(const toml::node& node) const {
    if (const auto number = node.value_exact<int64_t>()) return within(node, [&] { return Expression(std::to_string(*number), *part_); });
    const auto text = node.value_exact<std::string>();
    if (!text) fail(node, "an expression must be a string, or an integer");
    return within(node, [&] { return Expression(*text, *part_); });
  }
  Expression required_expression(const toml::table& t, std::string_view key) const {
    const toml::node* node = t.get(key);
    if (node == nullptr) fail(t, "it needs its " + std::string(key));
    return expression(*node);
  }
  Expression integer_expression(const toml::table& t, std::string_view key) const {
    Expression value = required_expression(t, key);
    if (value.real()) fail(*t.get(key), std::string(key) + " must be an integer: use round(), floor() or ceil()");
    return value;
  }

  // One statement, or a list of them.
  Script script(const toml::table& t, std::string_view key, const ScriptNames& names) const {
    const toml::node* node = t.get(key);
    if (node == nullptr) return {};
    std::vector<std::string> lines;
    if (const auto line = node->value_exact<std::string>()) {
      lines.push_back(*line);
    } else if (const toml::array* list = node->as_array()) {
      for (const toml::node& item : *list) {
        const auto line = item.value_exact<std::string>();
        if (!line) fail(item, "a statement must be a string");
        lines.push_back(*line);
      }
    } else {
      fail(*node, std::string(key) + " must be a statement or a list of them");
    }
    return within(*node, [&] { return Script(lines, names); });
  }
  Script script(const toml::table& t, std::string_view key) const { return script(t, key, *part_); }

  std::string file_;
  toml::table root_;
  std::shared_ptr<PartType> part_ = std::make_shared<PartType>();
};

template <class Items>
std::optional<size_t> find_named(const Items& items, std::string_view name) {
  for (size_t i = 0; i < items.size(); ++i) {
    if (items[i].name == name) return i;
  }
  return std::nullopt;
}
std::optional<int> as_int(std::optional<size_t> index) {
  return index ? std::optional(static_cast<int>(*index)) : std::nullopt;
}

}  // namespace

const PartType::Register* PartType::register_at(uint32_t address) const {
  for (const Register& reg : registers) {
    if (std::ranges::find(reg.addresses, address) != reg.addresses.end()) return &reg;
  }
  return nullptr;
}
std::optional<size_t> PartType::find_quantity(std::string_view name) const { return find_named(quantities, name); }
std::optional<size_t> PartType::find_pin(std::string_view name) const { return find_named(pins, name); }

std::optional<ScriptNames::Name> PartType::find_value(std::string_view name) const {
  for (size_t i = 0; i < names.size(); ++i) {
    if (i == kWritten || i == kPrevious) continue;
    if (names[i].text == name) return ScriptNames::Name{static_cast<int>(i), names[i].real, names[i].writable};
  }
  return std::nullopt;
}
std::optional<int> PartType::find_timer(std::string_view name) const { return as_int(find_named(timers, name)); }
std::optional<int> PartType::find_fifo(std::string_view name) const { return as_int(find_named(fifos, name)); }

std::shared_ptr<const PartType> parse_part(std::string_view text, const std::string& file) { return Reader(file).read(text); }

std::shared_ptr<const PartType> load_part(const fs::path& file) {
  std::error_code error;
  std::ifstream in(file, std::ios::binary);
  if (!in || !fs::is_regular_file(file, error)) throw std::runtime_error(file.string() + ": no such part file");
  std::ostringstream text;
  text << in.rdbuf();
  return parse_part(text.str(), file.string());
}

namespace {

// Where costar's own parts are: installed beside the program, or in the source
// tree this was built from.
std::vector<fs::path> own_parts() {
  std::vector<fs::path> dirs;
#if __has_include("costar/os.hpp")
  std::error_code error;
  const fs::path installed = os::program_file().parent_path().parent_path() / "share" / "costar" / "parts";
  if (fs::is_directory(installed, error)) dirs.push_back(installed);
#endif
  dirs.push_back(COSTAR_PARTS_DIR);
  return dirs;
}

}  // namespace

fs::path find_part(std::string_view name, std::span<const fs::path> dirs) {
  std::error_code error;
  fs::path wanted(name);
  if (wanted.extension() != ".toml") wanted += ".toml";
  std::vector<fs::path> all(dirs.begin(), dirs.end());
  std::ranges::copy(own_parts(), std::back_inserter(all));
  std::string searched;
  for (const fs::path& dir : all) {
    const fs::path file = dir / wanted;
    if (fs::is_regular_file(file, error)) return file;
    searched += (searched.empty() ? "" : ", ") + dir.string();
  }
  throw std::runtime_error(std::format("no part '{}' (looked in {})", name, searched));
}

}  // namespace costar

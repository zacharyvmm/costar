#include "costar/target/board_file.hpp"

#include <algorithm>
#include <format>
#include <iterator>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <toml++/toml.hpp>

#include "costar/os.hpp"
#include "costar/target/bus.hpp"

namespace costar::target {

namespace fs = std::filesystem;

namespace {

// A table of the board, merged from every file that has a part of it.
struct Entry {
  std::string name;
  std::string where;  // "file:line" of its first part
  std::vector<std::pair<std::string, toml::node_view<const toml::node>>> keys;
  bool removed = false;
};

class Loader {
 public:
  BoardSpec load(const fs::path& file) {
    read(file, "");
    const std::vector<CoreSpec> all = cores();
    BoardSpec board{.name = name_, .core = all.front(), .memories = memories(), .aliases = aliases(), .peripherals = peripherals(),
                    .svd = svd_, .unmodelled = unmodelled_};
    board.other_cores.assign(all.begin() + 1, all.end());
    board.quantum = quantum_;
    check_overlaps(board);
    check_aliases(board);
    return board;
  }

 private:
  // ── Files ───────────────────────────────────────────────────────────

  void read(const fs::path& path, const std::string& included_from) {
    const fs::path file = path.lexically_normal();
    if (std::ranges::find(open_, file) != open_.end()) {
      throw std::runtime_error(included_from + ": " + file.string() + " includes itself");
    }
    toml::table root;
    try {
      std::error_code error;
      if (!fs::is_regular_file(file, error)) {
        throw std::runtime_error((included_from.empty() ? "" : included_from + ": ") + file.string() + ": no such board file");
      }
      root = toml::parse_file(file.string());
    } catch (const toml::parse_error& error) {
      throw std::runtime_error(std::format("{}:{}: {}", file.string(), error.source().begin.line, error.description()));
    }
    // Entries keep views into it.
    const toml::table& table = *files_.emplace_back(std::make_unique<toml::table>(std::move(root)));
    open_.push_back(file);
    file_ = file.string();
    if (const toml::node* include = table.get("include")) {
      for (const std::string& name : include_names(*include)) {
        read(file.parent_path() / name, at(*include));
        file_ = file.string();
      }
    }
    merge(table, file.stem().string());
    open_.pop_back();
  }

  std::vector<std::string> include_names(const toml::node& include) const {
    if (const auto name = include.value<std::string>()) return {*name};
    std::vector<std::string> names;
    if (const toml::array* list = include.as_array()) {
      for (const toml::node& item : *list) {
        const auto name = item.value<std::string>();
        if (!name) fail(item, "include must be a file name or a list of them");
        names.push_back(*name);
      }
      return names;
    }
    fail(include, "include must be a file name or a list of them");
  }

  std::string at(const toml::node& node) const { return std::format("{}:{}", file_, node.source().begin.line); }
  [[noreturn]] void fail(const toml::node& node, const std::string& what) const { throw std::runtime_error(at(node) + ": " + what); }

  void merge(const toml::table& root, const std::string& stem) {
    name_ = stem;
    for (const auto& [key, node] : in_order(root)) {
      if (key == "include") continue;
      if (key == "name") {
        const auto name = node->value<std::string>();
        if (!name) fail(*node, "name must be a string");
        name_ = *name;
      } else if (key == "quantum_ns") {
        const auto quantum = node->value_exact<int64_t>();
        if (!quantum || *quantum < 1 || *quantum > 1'000'000) fail(*node, "quantum_ns must be a whole number from 1 to 1000000");
        quantum_ = static_cast<Time>(*quantum);
      } else if (key == "core" && has_named_cores(*node)) {
        for (const auto& [name, part] : in_order(*node->as_table())) {
          auto entry = std::ranges::find(cores_, name, &Entry::name);
          if (entry == cores_.end()) entry = cores_.insert(cores_.end(), Entry{});
          merge(*entry, name, *part, std::format("[core.{}]", name));
        }
      } else if (key == "svd") {
        const auto file = node->value<std::string>();
        if (!file) fail(*node, "svd must be a file's name");
        try {
          svd_ = shared_svd(fs::path(file_).parent_path() / *file);
        } catch (const std::exception& error) {
          fail(*node, error.what());
        }
      } else if (key == "unmodelled") {
        const auto mode = parse_unmodelled(node->value<std::string>().value_or(""));
        if (!mode) fail(*node, "unmodelled must be \"stop\", \"warn\" or \"svd\"");
        unmodelled_ = *mode;
      } else if (key == "core") {
        merge(core_, "core", *node, "[core]");
      } else if (key == "memory" || key == "alias" || key == "peripheral") {
        if (!node->is_table()) fail(*node, std::format("{0} must be tables: [{0}.<name>]", key));
        std::vector<Entry>& entries = key == "memory" ? memories_ : key == "alias" ? aliases_ : peripherals_;
        for (const auto& [name, part] : in_order(*node->as_table())) {
          auto entry = std::ranges::find(entries, name, &Entry::name);
          if (entry == entries.end()) entry = entries.insert(entries.end(), Entry{});
          merge(*entry, name, *part, std::format("[{}.{}]", key, name));
        }
      } else {
        fail(*node, std::format("unknown key '{}'", key));
      }
    }
  }

  // [core.NAME] tables, one for each of several, instead of [core].
  static bool has_named_cores(const toml::node& node) {
    const toml::table* table = node.as_table();
    return table != nullptr && !table->empty() &&
           std::ranges::all_of(*table, [](const auto& item) { return item.second.is_table(); });
  }

  void merge(Entry& entry, const std::string& name, const toml::node& node, const std::string& what) {
    if (!node.is_table()) fail(node, what + " must be a table");
    const toml::table& table = *node.as_table();
    if (const toml::node* remove = table.get("remove")) {
      if (remove->value<bool>() != true || table.size() != 1) fail(*remove, what + ": remove must be true, with nothing else beside it");
      if (entry.where.empty() || entry.removed) fail(*remove, what + ": there is nothing of that name to remove");
      entry.removed = true;
      entry.keys.clear();
      return;
    }
    if (entry.where.empty() || entry.removed) entry = {.name = name, .where = at(node), .keys = {}};
    for (const auto& [key, value] : in_order(table)) {
      const auto old = std::ranges::find(entry.keys, key, [](const auto& pair) { return pair.first; });
      const toml::node_view<const toml::node> view(*value);
      if (old != entry.keys.end()) old->second = view; else entry.keys.emplace_back(key, view);
      places_[value] = at(*value);
    }
  }

  // A table's keys as they are written, not sorted.
  static std::vector<std::pair<std::string, const toml::node*>> in_order(const toml::table& table) {
    std::vector<std::pair<std::string, const toml::node*>> all;
    std::vector<toml::source_position> positions;
    for (const auto& [key, node] : table) {
      const auto place = std::ranges::find_if(positions, [&](const auto& p) { return key.source().begin < p; });
      const auto index = place - positions.begin();
      positions.insert(place, key.source().begin);
      all.emplace(all.begin() + index, std::string(key.str()), &node);
    }
    return all;
  }

  // ── Entries ─────────────────────────────────────────────────────────

  // Reads an entry's keys; those left over are the type's parameters.
  class Reader {
   public:
    Reader(const Loader& loader, const Entry& entry, std::string what)
        : loader_(loader), entry_(entry), what_(std::move(what)), used_(entry.keys.size(), false) {}

    std::string text(std::string_view key) {
      const toml::node* node = take(key);
      if (node == nullptr) missing(key);
      if (const auto value = node->value_exact<std::string>()) return *value;
      fail(*node, std::format("{} must be a string", key));
    }

    uint64_t number(std::string_view key, uint64_t most, std::optional<uint64_t> fallback = std::nullopt) {
      const toml::node* node = take(key);
      if (node == nullptr && !fallback) missing(key);
      return node == nullptr ? *fallback : number(*node, key, most);
    }

    bool flag(std::string_view key, bool fallback) {
      const toml::node* node = take(key);
      if (node == nullptr) return fallback;
      if (const auto value = node->value_exact<bool>()) return *value;
      fail(*node, std::format("{} must be true or false", key));
    }

    std::vector<unsigned> numbers(std::string_view key) {
      const toml::node* node = take(key);
      if (node == nullptr) return {};
      if (!node->is_array()) fail(*node, std::format("{} must be a list of numbers", key));
      std::vector<unsigned> all;
      for (const toml::node& item : *node->as_array()) {
        all.push_back(static_cast<unsigned>(number(item, key, std::numeric_limits<unsigned>::max())));
      }
      return all;
    }

    // Names of the board's cores.
    CoreList cores(std::string_view key, const std::vector<Entry>& known) {
      const toml::node* node = take(key);
      if (node == nullptr) return {};
      CoreList all;
      const toml::array* list = node->as_array();
      if (list == nullptr || list->empty()) fail(*node, std::format("{} must be a list of cores", key));
      for (const toml::node& item : *list) {
        const auto name = item.value_exact<std::string>();
        unsigned number = 0;
        const bool found = name && std::ranges::any_of(known, [&](const Entry& core) {
          if (core.removed) return false;
          return core.name == *name || (++number, false);
        });
        if (!found) fail(*node, std::format("{}: the board has no such core", key));
        all.push_back(number);
      }
      return all;
    }

    std::vector<StubRegister> registers() {
      const toml::node* node = take("registers");
      if (node == nullptr) return {};
      if (!node->is_array()) fail(*node, "registers must be a list of tables");
      std::vector<StubRegister> all;
      for (const toml::node& item : *node->as_array()) {
        if (!item.is_table()) fail(*node, "registers must be a list of tables");
        all.push_back(stub_register(*item.as_table(), *node, all.size() + 1));
      }
      return all;
    }

    Params params() {
      Params all;
      for (size_t i = 0; i < used_.size(); ++i) {
        if (used_[i]) continue;
        const auto& [key, view] = entry_.keys[i];
        const toml::node& node = *view.node();
        if (const auto text = node.value_exact<std::string>()) all[key] = *text;
        else if (const auto number = node.value_exact<int64_t>()) all[key] = *number;
        else if (const auto real = node.value_exact<double>()) all[key] = *real;
        else if (const auto flag = node.value_exact<bool>()) all[key] = *flag;
        else fail(node, std::format("{} must be a string, a number, true or false", key));
      }
      return all;
    }

    void finish() const {
      for (size_t i = 0; i < used_.size(); ++i) {
        if (!used_[i]) fail(*entry_.keys[i].second.node(), std::format("unknown key '{}'", entry_.keys[i].first));
      }
    }

   private:
    const toml::node* take(std::string_view key) {
      for (size_t i = 0; i < used_.size(); ++i) {
        if (entry_.keys[i].first != key) continue;
        used_[i] = true;
        return entry_.keys[i].second.node();
      }
      return nullptr;
    }

    // Of the list that starts at `list`, which is what messages can point to.
    StubRegister stub_register(const toml::table& table, const toml::node& list, size_t position) const {
      StubRegister reg{.name = std::format("register {}", position), .offset = 0};
      const std::string which = std::format("registers, number {}: ", position);
      bool has_offset = false;
      for (const auto& [key, node] : table) {
        const auto text = node.value_exact<std::string>();
        const auto count = node.value_exact<int64_t>();
        const auto word = [&] {
          if (!count || *count < 0 || static_cast<uint64_t>(*count) > kWord) {
            fail(list, std::format("{}{} must be a whole number from 0 to {}", which, key.str(), kWord));
          }
          return static_cast<uint32_t>(*count);
        };
        if (key == "name" || key == "after_write") {
          if (!text) fail(list, std::format("{}{} must be a string", which, key.str()));
          (key == "name" ? reg.name : reg.after_write) = *text;
        } else if (key == "offset") {
          reg.offset = word();
          has_offset = true;
        } else if (key == "value") {
          reg.value = word();
        } else if (key == "writable") {
          reg.writable = word();
        } else if (key == "set") {
          reg.set = word();
        } else if (key == "clear") {
          reg.clear = word();
        } else if (key == "after_reads") {
          reg.after_reads = word();
        } else if (key == "after_ns" || key == "after_us" || key == "after_ms") {
          if (reg.after != 0) fail(list, which + "give only one of after_ns, after_us and after_ms");
          reg.after = word() * (key == "after_ns" ? Time{1} : key == "after_us" ? Time{1000} : Time{1'000'000});
        } else {
          fail(list, std::format("{}unknown key '{}'", which, key.str()));
        }
      }
      if (!has_offset) fail(list, which + "it needs an offset");
      return reg;
    }

    uint64_t number(const toml::node& node, std::string_view key, uint64_t most) const {
      const auto value = node.value_exact<int64_t>();
      if (!value || *value < 0 || static_cast<uint64_t>(*value) > most) {
        fail(node, std::format("{} must be a whole number from 0 to {}", key, most));
      }
      return static_cast<uint64_t>(*value);
    }

    [[noreturn]] void missing(std::string_view key) const {
      throw std::runtime_error(std::format("{}: {} needs '{}'", entry_.where, what_, key));
    }
    [[noreturn]] void fail(const toml::node& node, const std::string& problem) const {
      const auto place = loader_.places_.find(&node);
      throw std::runtime_error(std::format("{}: {}: {}", place == loader_.places_.end() ? entry_.where : place->second, what_, problem));
    }

    const Loader& loader_;
    const Entry& entry_;
    const std::string what_;
    std::vector<bool> used_;
  };

  static constexpr uint64_t kWord = std::numeric_limits<uint32_t>::max();

  std::vector<CoreSpec> cores() const {
    const bool one = !core_.where.empty() && !core_.removed;
    std::vector<CoreSpec> all;
    for (const Entry& entry : cores_) {
      if (entry.removed) continue;
      all.push_back(core(entry, "[core." + entry.name + "]"));
      all.back().name = entry.name;
    }
    constexpr size_t kMost = 8;  // Bus::PageUse has a bit for each
    if (one && !all.empty()) throw std::runtime_error(core_.where + ": a board has one [core], or several named [core.<name>]");
    if (all.size() > kMost) throw std::runtime_error(std::format("{}: more than {} cores", cores_.back().where, kMost));
    if (one) all.push_back(core(core_, "[core]"));
    if (all.empty()) throw std::runtime_error(file_ + ": the board needs a [core]");
    return all;
  }

  CoreSpec core(const Entry& entry, const std::string& what) const {
    Reader reader(*this, entry, what);
    CoreSpec spec{.type = reader.text("type")};
    spec.held_in_reset = reader.flag("held_in_reset", false);
    spec.hz = reader.number("hz", 10'000'000'000, spec.hz);
    spec.irq_lines = static_cast<unsigned>(reader.number("irq_lines", 4096, spec.irq_lines));
    spec.params = reader.params();
    if (spec.hz == 0) throw std::runtime_error(entry.where + ": " + what + ": hz must not be 0");
    return spec;
  }

  std::vector<MemorySpec> memories() const {
    std::vector<MemorySpec> all;
    for (const Entry& entry : memories_) {
      if (entry.removed) continue;
      Reader reader(*this, entry, "[memory." + entry.name + "]");
      all.push_back({.name = entry.name,
                     .base = static_cast<uint32_t>(reader.number("base", kWord)),
                     .size = static_cast<uint32_t>(reader.number("size", kWord)),
                     .writable = reader.flag("writable", true),
                     .persistent = reader.flag("persistent", false),
                     .cores = reader.cores("cores", cores_),
                     .erased = static_cast<uint8_t>(reader.number("erased", 0xFF, 0xFF))});
      reader.finish();
      check_range(entry, "memory", all.back().base, all.back().size);
      check_pages(entry, "memory", all.back().base | all.back().size);
    }
    return all;
  }

  std::vector<AliasSpec> aliases() const {
    std::vector<AliasSpec> all;
    for (const Entry& entry : aliases_) {
      if (entry.removed) continue;
      Reader reader(*this, entry, "[alias." + entry.name + "]");
      all.push_back({.base = static_cast<uint32_t>(reader.number("base", kWord)),
                     .target = static_cast<uint32_t>(reader.number("target", kWord)),
                     .size = static_cast<uint32_t>(reader.number("size", kWord)),
                     .cores = reader.cores("cores", cores_)});
      reader.finish();
      check_range(entry, "alias", all.back().base, all.back().size);
      check_pages(entry, "alias", all.back().base | all.back().target | all.back().size);
    }
    return all;
  }

  std::vector<PeripheralSpec> peripherals() const {
    std::vector<PeripheralSpec> all;
    for (const Entry& entry : peripherals_) {
      if (entry.removed) continue;
      Reader reader(*this, entry, "[peripheral." + entry.name + "]");
      all.push_back({.type = reader.text("type"),
                     .name = entry.name,
                     .base = static_cast<uint32_t>(reader.number("base", kWord)),
                     .size = static_cast<uint32_t>(reader.number("size", kWord)),
                     .irqs = reader.numbers("irqs"),
                     .cores = reader.cores("cores", cores_),
                     .irq_cores = reader.cores("irq_cores", cores_),
                     .registers = reader.registers()});
      all.back().params = reader.params();
      if (all.back().type != "stub" && !all.back().registers.empty()) {
        throw std::runtime_error(std::format("{}: [peripheral.{}]: registers are for type \"stub\"", entry.where, entry.name));
      }
      check_range(entry, "peripheral", all.back().base, all.back().size);
    }
    return all;
  }

  static void check_range(const Entry& entry, const char* kind, uint32_t base, uint32_t size) {
    if (size != 0 && uint64_t{base} + size <= uint64_t{1} << 32) return;
    throw std::runtime_error(std::format("{}: [{}.{}]: 0x{:x} bytes at 0x{:08x} is no range of addresses", entry.where, kind, entry.name, size, base));
  }

  // `all`: the entry's addresses and size, or'ed together.
  static void check_pages(const Entry& entry, const char* kind, uint32_t all) {
    if (all % Bus::kPageSize == 0) return;
    throw std::runtime_error(std::format("{}: [{}.{}]: addresses and sizes must be multiples of {}", entry.where, kind,
                                         entry.name, Bus::kPageSize));
  }

  // An alias shows memory, all of it.
  void check_aliases(const BoardSpec& board) const {
    auto entry = aliases_.begin();
    for (const AliasSpec& alias : board.aliases) {
      while (entry->removed) ++entry;
      const bool found = std::ranges::any_of(board.memories, [&](const MemorySpec& memory) {
        return alias.target >= memory.base && uint64_t{alias.target} + alias.size <= uint64_t{memory.base} + memory.size;
      });
      if (!found) {
        throw std::runtime_error(std::format("{}: [alias.{}]: its target, 0x{:x} bytes at 0x{:08x}, is not in one memory",
                                             entry->where, entry->name, alias.size, alias.target));
      }
      ++entry;
    }
  }

  static bool share_a_core(const CoreList& a, const CoreList& b) {
    return a.empty() || b.empty() || std::ranges::find_first_of(a, b) != a.end();
  }

  // Two memories or two peripherals can't answer at the same address.
  void check_overlaps(const BoardSpec& board) const {
    check_overlaps("memory", board.memories, memories_);
    check_overlaps("peripheral", board.peripherals, peripherals_);
  }
  template <class Spec>
  static void check_overlaps(const char* kind, std::vector<Spec> all, const std::vector<Entry>& entries) {
    std::ranges::stable_sort(all, {}, &Spec::base);
    for (size_t i = 1; i < all.size(); ++i) {
      const Spec& high = all[i];
      for (size_t below = i; below-- > 0;) {
        const Spec& low = all[below];
        if (uint64_t{low.base} + low.size <= high.base || !share_a_core(low.cores, high.cores)) continue;
        const auto entry = std::ranges::find(entries, high.name, &Entry::name);
        throw std::runtime_error(std::format("{}: [{}.{}] overlaps {}", entry->where, kind, high.name, low.name));
      }
    }
  }

  std::vector<std::unique_ptr<toml::table>> files_;
  std::vector<fs::path> open_;  // the files being read, outermost first
  std::string file_;            // the one being merged
  std::map<const toml::node*, std::string> places_;  // only looked up, never iterated

  std::string name_;
  Time quantum_ = 1;
  std::shared_ptr<const Svd> svd_;
  Unmodelled unmodelled_ = Unmodelled::Stop;
  Entry core_;
  std::vector<Entry> cores_;  // or several, named
  std::vector<Entry> memories_, aliases_, peripherals_;
};

}  // namespace

BoardSpec load_board(const fs::path& file) { return Loader().load(file); }

namespace {

// Where costar's own boards are: installed beside the program, or in the
// source tree this was built from.
std::vector<fs::path> own_boards() {
  std::error_code error;
  std::vector<fs::path> dirs;
  const fs::path installed = os::program_file().parent_path().parent_path() / "share" / "costar" / "boards";
  if (fs::is_directory(installed, error)) dirs.push_back(installed);
  dirs.push_back(COSTAR_BOARDS_DIR);
  return dirs;
}

}  // namespace

fs::path find_board(std::string_view name, std::span<const fs::path> dirs) {
  std::error_code error;
  fs::path wanted(name);
  if (wanted.extension() != ".toml") wanted += ".toml";
  std::string searched;
  std::vector<fs::path> all(dirs.begin(), dirs.end());
  std::ranges::copy(own_boards(), std::back_inserter(all));
  for (const fs::path& dir : all) {
    const fs::path file = dir / wanted;
    if (fs::is_regular_file(file, error)) return file;
    searched += (searched.empty() ? "" : ", ") + dir.string();
  }
  throw std::runtime_error(std::format("no board '{}' (looked in {})", name, searched));
}

}  // namespace costar::target

#include "costar/debug_types.hpp"

#include <algorithm>
#include <cctype>
#include <format>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <span>
#include <stdexcept>
#include <unordered_map>

namespace costar {

namespace {

using Bytes = std::span<const uint8_t>;

// Bounds-checked reading, front to back.
class Cursor {
 public:
  Cursor(Bytes bytes, const std::string& owner, uint64_t at = 0) : bytes_(bytes), owner_(&owner) { skip(at); }

  bool done() const { return at_ == bytes_.size(); }
  uint64_t position() const { return at_; }
  void skip(uint64_t count) {
    if (count > bytes_.size() - at_) throw std::runtime_error(*owner_ + ": debug information is truncated or malformed");
    at_ += count;
  }
  uint64_t number(unsigned size) {
    const uint64_t from = at_;
    skip(size);
    uint64_t value = 0;
    for (unsigned i = 0; i < size && i < 8; ++i) value |= uint64_t{bytes_[from + i]} << 8 * i;
    return value;
  }
  uint64_t uleb() {
    uint64_t value = 0;
    for (unsigned shift = 0;; shift += 7) {
      const uint64_t part = number(1);
      if (shift < 64) value |= (part & 0x7F) << shift;
      if ((part & 0x80) == 0) return value;
    }
  }
  int64_t sleb() {
    uint64_t value = 0;
    for (unsigned shift = 0;; shift += 7) {
      const uint64_t part = number(1);
      if (shift < 64) value |= (part & 0x7F) << shift;
      if ((part & 0x80) != 0) continue;
      if ((part & 0x40) != 0 && shift + 7 < 64) value |= ~uint64_t{0} << (shift + 7);
      return static_cast<int64_t>(value);
    }
  }
  std::string_view text() {
    const uint64_t from = at_;
    while (number(1) != 0) {
    }
    return {reinterpret_cast<const char*>(bytes_.data()) + from, static_cast<size_t>(at_ - from - 1)};
  }
  Bytes take(uint64_t size) {
    const uint64_t from = at_;
    skip(size);
    return bytes_.subspan(from, size);
  }
  [[noreturn]] void fail(const std::string& why) const { throw std::runtime_error(*owner_ + ": " + why); }

 private:
  Bytes bytes_;
  const std::string* owner_;
  uint64_t at_ = 0;
};

enum Tag : uint64_t {
  kArray = 0x01, kClass = 0x02, kEnumeration = 0x04, kFormalParameter = 0x05, kMember = 0x0D, kPointer = 0x0F, kReference = 0x10,
  kCompileUnit = 0x11, kStructure = 0x13, kSubroutineType = 0x15, kTypedef = 0x16, kUnion = 0x17,
  kUnspecifiedParameters = 0x18,
  kInheritance = 0x1C, kPointerToMember = 0x1F, kSubrange = 0x21, kBaseType = 0x24, kConst = 0x26,
  kEnumerator = 0x28, kSubprogram = 0x2E, kVariable = 0x34, kVolatile = 0x35, kRestrict = 0x37, kRvalueReference = 0x42, kAtomic = 0x47,
};

enum Attribute : uint64_t {
  kLocation = 0x02, kName = 0x03, kByteSize = 0x0B, kBitOffset = 0x0C, kBitSize = 0x0D, kLowPc = 0x11, kConstValue = 0x1C,
  kUpperBound = 0x2F, kAbstractOrigin = 0x31, kCount = 0x37, kMemberLocation = 0x38, kDeclaration = 0x3C,
  kEncoding = 0x3E, kSpecification = 0x47, kType = 0x49, kDataBitOffset = 0x6B, kStringOffsetsBase = 0x72,
};

struct Value {
  enum class Kind { None, Number, Text, Block } kind = Kind::None;
  uint64_t number = 0;
  std::string_view text = {};
  Bytes block = {};
};

}  // namespace

// Reads entries where they are: a first pass finds the variables, and types are
// made when they are asked for.
class DebugTypes::Reader {
 public:
  explicit Reader(const std::filesystem::path& path) : name_(path.string()) {
    std::ifstream in(path, std::ios::binary);
    file_.assign(std::istreambuf_iterator<char>(in), {});
    read_sections();
    Cursor info(info_, name_);
    while (!info.done()) read_unit(info);
    for (Unit& unit : units_) find_variables(unit);
  }

  std::optional<Variable> variable(std::string_view name) {
    std::string_view file;
    if (const size_t colon = name.find(':'); colon != std::string_view::npos && !name.substr(colon).starts_with("::")) {
      file = name.substr(0, colon);
      name.remove_prefix(colon + 1);
    }
    if (const size_t scope = name.rfind("::"); scope != std::string_view::npos) name.remove_prefix(scope + 2);
    std::vector<const Found*> found;
    for (auto [at, end] = variables_.equal_range(std::string(name)); at != end; ++at) {
      const bool in_file = file.empty() || ("/" + units_[at->second.unit].file).ends_with("/" + std::string(file));
      const bool known = std::ranges::any_of(found, [&](const Found* f) { return f->address == at->second.address; });
      if (in_file && !known) found.push_back(&at->second);
    }
    if (found.empty()) return std::nullopt;
    if (found.size() > 1) {
      std::string files;
      for (const Found* f : found) files += std::format("{}{}:{}", files.empty() ? "" : ", ", units_[f->unit].file, name);
      throw std::invalid_argument(std::format("several variables are named {}: {}", name, files));
    }
    const Found& the = *found.front();
    return Variable{std::string(name), units_[the.unit].file, the.address, type_at(the.type)};
  }
  bool empty() const { return variables_.empty(); }

  std::optional<Function> function(uint64_t address) {
    const auto found = functions_.find(address);
    if (found == functions_.end()) return std::nullopt;
    const Unit& unit = unit_of(found->second);
    Cursor at = cursor(unit, found->second);
    const Entry definition = read_entry(at, unit);
    const Entry entry = with_origins(definition);
    Function function{.name = entry.name(), .result = type_at(entry.number(kType)), .parameters = {}};
    if (!definition.has_children) return function;
    for (int depth = 0; !at.done();) {
      const Entry child = read_entry(at, unit);
      if (child.tag == 0 && depth-- == 0) break;
      if (depth == 0 && child.tag == kFormalParameter) {
        const Entry parameter = with_origins(child);
        function.parameters.push_back({parameter.name(), type_at(parameter.number(kType))});
      }
      if (depth == 0 && child.tag == kUnspecifiedParameters) function.variadic = true;
      if (child.has_children) ++depth;
    }
    return function;
  }

 private:
  struct Unit {
    uint64_t begin, end;  // in .debug_info
    uint64_t entries;     // where its first entry is
    uint16_t version;
    unsigned address_size;
    uint64_t string_offsets = 8;  // where its part of .debug_str_offsets begins
    std::string file = {};
    struct Abbreviation {
      uint64_t tag;
      bool has_children;
      struct Item {
        uint64_t attribute, form;
        int64_t constant;
      };
      std::vector<Item> items;
    };
    std::unordered_map<uint64_t, Abbreviation>* abbreviations;
  };
  struct Entry {
    uint64_t tag = 0;  // 0: the end of a list of children
    bool has_children = false;
    std::vector<std::pair<uint64_t, Value>> values;
    const Value* get(uint64_t attribute) const {
      const auto found = std::ranges::find(values, attribute, &std::pair<uint64_t, Value>::first);
      return found == values.end() ? nullptr : &found->second;
    }
    uint64_t number(uint64_t attribute, uint64_t otherwise = 0) const {
      const Value* value = get(attribute);
      return value != nullptr && value->kind == Value::Kind::Number ? value->number : otherwise;
    }
    std::string name() const {
      const Value* value = get(kName);
      return value == nullptr ? "" : std::string(value->text);
    }
  };
  struct Found {
    size_t unit;
    uint64_t address, type;
  };

  // ── The ELF file ────────────────────────────────────────────────────

  void read_sections() {
    constexpr uint32_t kNoBits = 8;
    constexpr uint64_t kCompressed = 0x800;
    const Bytes file(file_);
    if (file.size() < 20 || file[0] != 0x7F || file[1] != 'E' || file[5] != 1) return;  // of another kind: no types
    const bool wide = file[4] == 2;
    const unsigned word = wide ? 8 : 4;
    const uint64_t table = Cursor(file, name_, wide ? 40 : 32).number(word);
    Cursor header(file, name_, wide ? 58 : 46);
    const uint64_t size = header.number(2), count = header.number(2), names_index = header.number(2);
    struct Section {
      uint64_t name, type, flags;
      Bytes bytes;
    };
    const auto section = [&](uint64_t index) {
      Cursor at(file, name_, table + index * size);
      Section s{.name = at.number(4), .type = at.number(4), .flags = at.number(word), .bytes = {}};
      at.skip(word);  // its address
      const uint64_t from = at.number(word), length = at.number(word);
      if (s.type != kNoBits) s.bytes = Cursor(file, name_, from).take(length);
      return s;
    };
    if (names_index == 0 || names_index >= count) return;  // 0: sections have no names
    const Bytes names = section(names_index).bytes;
    for (uint64_t i = 0; i < count; ++i) {
      const Section s = section(i);
      const std::string_view name = Cursor(names, name_, s.name).text();
      for (const auto& [wanted, bytes] : {std::pair{".debug_info", &info_}, std::pair{".debug_abbrev", &abbreviations_},
                                          std::pair{".debug_str", &strings_}, std::pair{".debug_line_str", &line_strings_},
                                          std::pair{".debug_str_offsets", &string_offsets_}}) {
        if (name != wanted) continue;
        if ((s.flags & kCompressed) != 0) {
          throw std::runtime_error(name_ + ": its debug information is compressed: link it without --compress-debug-sections");
        }
        *bytes = s.bytes;
      }
    }
  }

  // ── Units and entries ───────────────────────────────────────────────

  void read_unit(Cursor& info) {
    Unit unit{};
    unit.begin = info.position();
    const uint64_t length = info.number(4);
    if (length >= 0xFFFF'FFF0) info.fail("64-bit DWARF isn't supported");
    unit.end = info.position() + length;
    info.skip(length);
    Cursor header(info_.first(unit.end), name_, unit.begin + 4);
    unit.version = static_cast<uint16_t>(header.number(2));
    if (unit.version < 2 || unit.version > 5) header.fail(std::format("DWARF version {} isn't supported", unit.version));
    uint64_t kind = 1;
    if (unit.version >= 5) {
      kind = header.number(1);
      unit.address_size = static_cast<unsigned>(header.number(1));
    }
    const uint64_t abbreviations = header.number(4);
    if (unit.version < 5) unit.address_size = static_cast<unsigned>(header.number(1));
    const bool compiles = kind == 1 || kind == 3;
    if (!compiles) return;  // type units (-fdebug-types-section) and split DWARF
    unit.entries = header.position();
    unit.abbreviations = &read_abbreviations(abbreviations);
    Cursor at = cursor(unit, unit.entries);
    unit.string_offsets = read_entry(at, unit).number(kStringOffsetsBase, 8);
    at = cursor(unit, unit.entries);
    unit.file = read_entry(at, unit).name();
    units_.push_back(std::move(unit));
  }

  std::unordered_map<uint64_t, Unit::Abbreviation>& read_abbreviations(uint64_t offset) {
    const auto [place, is_new] = abbreviation_tables_.try_emplace(offset);
    if (!is_new) return place->second;
    constexpr uint64_t kImplicitConst = 0x21;
    Cursor from(abbreviations_, name_, offset);
    while (const uint64_t code = from.uleb()) {
      Unit::Abbreviation& abbreviation = place->second[code];
      abbreviation.tag = from.uleb();
      abbreviation.has_children = from.number(1) != 0;
      for (;;) {
        const uint64_t attribute = from.uleb(), form = from.uleb();
        const int64_t constant = form == kImplicitConst ? from.sleb() : 0;
        if (attribute == 0 && form == 0) break;
        abbreviation.items.push_back({attribute, form, constant});
      }
    }
    return place->second;
  }

  Cursor cursor(const Unit& unit, uint64_t offset) const { return {info_.first(unit.end), name_, offset}; }

  Entry read_entry(Cursor& from, const Unit& unit) const {
    Entry entry;
    const uint64_t code = from.uleb();
    if (code == 0) return entry;
    const auto abbreviation = unit.abbreviations->find(code);
    if (abbreviation == unit.abbreviations->end()) from.fail("debug information is malformed");
    entry.tag = abbreviation->second.tag;
    entry.has_children = abbreviation->second.has_children;
    entry.values.reserve(abbreviation->second.items.size());
    for (const auto& [attribute, form, constant] : abbreviation->second.items) {
      entry.values.emplace_back(attribute, read_value(from, form, constant, unit));
    }
    return entry;
  }

  // DWARF 5, section 7.5.6.  References are made offsets in .debug_info.
  Value read_value(Cursor& from, uint64_t form, int64_t constant, const Unit& unit) const {
    const auto number = [](uint64_t value) { return Value{.kind = Value::Kind::Number, .number = value}; };
    const auto text = [](std::string_view value) { return Value{.kind = Value::Kind::Text, .text = value}; };
    const auto block = [&](uint64_t size) { return Value{.kind = Value::Kind::Block, .block = from.take(size)}; };
    const auto indexed = [&](uint64_t index) {
      const uint64_t offset = Cursor(string_offsets_, name_, unit.string_offsets + 4 * index).number(4);
      return text(Cursor(strings_, name_, offset).text());
    };
    switch (form) {
      case 0x01: return number(from.number(unit.address_size));                               // addr
      case 0x03: return block(from.number(2));                                                // block2
      case 0x04: return block(from.number(4));                                                // block4
      case 0x05: return number(from.number(2));                                               // data2
      case 0x06: case 0x17: case 0x1C: case 0x1D: return number(from.number(4));              // data4, sec_offset, ref_sup4, strp_sup
      case 0x07: return number(from.number(8));                                               // data8
      case 0x08: return text(from.text());                                                    // string
      case 0x09: case 0x18: return block(from.uleb());                                        // block, exprloc
      case 0x0A: return block(from.number(1));                                                // block1
      case 0x0B: case 0x0C: return number(from.number(1));                                    // data1, flag
      case 0x0D: return number(static_cast<uint64_t>(from.sleb()));                           // sdata
      case 0x0E: return text(Cursor(strings_, name_, from.number(4)).text());                 // strp
      case 0x0F: return number(from.uleb());                                                  // udata
      case 0x10: return number(from.number(unit.version <= 2 ? unit.address_size : 4));       // ref_addr
      case 0x11: return number(unit.begin + from.number(1));                                  // ref1
      case 0x12: return number(unit.begin + from.number(2));                                  // ref2
      case 0x13: return number(unit.begin + from.number(4));                                  // ref4
      case 0x14: return number(unit.begin + from.number(8));                                  // ref8
      case 0x15: return number(unit.begin + from.uleb());                                     // ref_udata
      case 0x16: {                                                                            // indirect
        const uint64_t actual = from.uleb();
        if (actual == form) from.fail("debug information is malformed");
        return read_value(from, actual, 0, unit);
      }
      case 0x19: return number(1);                                                            // flag_present
      case 0x1A: return indexed(from.uleb());                                                 // strx
      case 0x1B: case 0x22: case 0x23: from.uleb(); return {};                                // addrx, loclistx, rnglistx
      case 0x1E: return block(16);                                                            // data16
      case 0x1F: return text(Cursor(line_strings_, name_, from.number(4)).text());            // line_strp
      case 0x20: from.skip(8); return {};                                                     // ref_sig8
      case 0x21: return number(static_cast<uint64_t>(constant));                              // implicit_const
      case 0x25: return indexed(from.number(1));                                              // strx1
      case 0x26: return indexed(from.number(2));                                              // strx2
      case 0x27: return indexed(from.number(3));                                              // strx3
      case 0x28: return indexed(from.number(4));                                              // strx4
      case 0x29: case 0x2A: case 0x2B: case 0x2C: from.skip(form - 0x28); return {};          // addrx1 to addrx4
      default: from.fail(std::format("DWARF form {:#x} isn't supported", form));
    }
  }

  // ── Variables ───────────────────────────────────────────────────────

  void find_variables(const Unit& unit) {
    const size_t index = static_cast<size_t>(&unit - units_.data());
    Cursor at = cursor(unit, unit.entries);
    while (!at.done()) {
      const uint64_t offset = at.position();
      const Entry entry = read_entry(at, unit);
      const bool declares = entry.number(kDeclaration) != 0;
      if ((entry.tag == kStructure || entry.tag == kClass || entry.tag == kUnion || entry.tag == kEnumeration) && !declares) {
        if (const std::string name = entry.name(); !name.empty()) definitions_.try_emplace(name, offset);
      }
      if (entry.tag == kSubprogram && entry.get(kLowPc) != nullptr) functions_.try_emplace(entry.number(kLowPc), offset);
      if (entry.tag != kVariable) continue;
      constexpr uint8_t kAddress = 0x03;
      const Value* location = entry.get(kLocation);
      if (location == nullptr || location->block.size() != 1 + unit.address_size || location->block[0] != kAddress) continue;
      const uint64_t address = Cursor(location->block, name_, 1).number(unit.address_size);
      const Entry named = with_origins(entry);
      if (const std::string name = named.name(); !name.empty()) variables_.emplace(name, Found{index, address, named.number(kType)});
    }
  }

  // A definition can leave its name and type to a declaration before it.
  Entry with_origins(const Entry& entry) const {
    Entry named = entry;
    for (int hops = 0; hops < 4 && (named.get(kName) == nullptr || named.get(kType) == nullptr); ++hops) {
      const uint64_t other = named.number(kSpecification, named.number(kAbstractOrigin));
      if (other == 0) break;
      const Unit& there = unit_of(other);
      Cursor from = cursor(there, other);
      const Entry before = read_entry(from, there);
      named.values.insert(named.values.end(), before.values.begin(), before.values.end());
      std::erase_if(named.values, [&, first = true](const auto& value) mutable {
        const bool followed = first && (value.first == kSpecification || value.first == kAbstractOrigin);
        if (followed) first = false;
        return followed;
      });
    }
    return named;
  }

  const Unit& unit_of(uint64_t offset) const {
    const auto after = std::ranges::upper_bound(units_, offset, {}, &Unit::begin);
    if (after == units_.begin() || offset >= std::prev(after)->end) throw std::runtime_error(name_ + ": debug information is malformed");
    return *std::prev(after);
  }

  // ── Types ───────────────────────────────────────────────────────────

  // The type whose entry is at `offset`; 0: void.  Types refer to each other in
  // circles, so each is known before what it is made of is read.
  const DataType* type_at(uint64_t offset) {
    if (offset == 0) return nullptr;
    const auto [place, is_new] = types_.try_emplace(offset);
    if (!is_new) return place->second.get();
    place->second = std::make_unique<DataType>();
    DataType& type = *place->second;
    const Unit& unit = unit_of(offset);
    Cursor at = cursor(unit, offset);
    const Entry entry = read_entry(at, unit);
    type.name = entry.name();
    type.size = entry.number(kByteSize);
    const DataType* inner = nullptr;
    if (const Value* value = entry.get(kType); value != nullptr) inner = type_at(value->number);
    const std::string inner_name = inner == nullptr ? "void" : inner->name;
    const auto alias = [&](const std::string& name) {
      for (const DataType* t = inner; t != nullptr; t = t->kind == DataType::Kind::Alias ? t->element : nullptr) {
        if (t == &type) at.fail("debug information is malformed");  // another name for itself
      }
      type.kind = inner == nullptr ? DataType::Kind::Unknown : DataType::Kind::Alias;
      type.element = inner;
      type.name = name;
      type.size = inner == nullptr ? 0 : inner->size;
    };
    switch (entry.tag) {
      case kBaseType: type.kind = base_kind(entry.number(kEncoding), type.name); break;
      case kTypedef: alias(type.name); break;
      case kConst: alias("const " + inner_name); break;
      case kVolatile: alias("volatile " + inner_name); break;
      case kRestrict: case kAtomic: alias(inner_name); break;
      case kPointer: case kReference: case kRvalueReference:
        type.kind = DataType::Kind::Pointer;
        type.element = inner;
        type.name = inner_name + (entry.tag == kPointer ? " *" : " &");
        if (type.size == 0) type.size = unit.address_size;
        break;
      case kSubroutineType: type.name = "function"; break;
      case kArray: make_array(type, at, unit, entry, inner); break;
      case kStructure: case kClass: case kUnion: make_struct(type, at, unit, entry); break;
      case kEnumeration: make_enum(type, at, unit, entry, inner); break;
      default: break;  // Unknown: its bytes can be read
    }
    return &type;
  }

  // `unsigned char` and `signed char` are how C spells 8-bit numbers (uint8_t):
  // only plain `char` is text.
  static DataType::Kind base_kind(uint64_t encoding, std::string_view name) {
    switch (encoding) {
      case 0x02: return DataType::Kind::Boolean;
      case 0x04: return DataType::Kind::Float;
      case 0x05: return DataType::Kind::Signed;
      case 0x06: return name == "char" ? DataType::Kind::Character : DataType::Kind::Signed;
      case 0x08: return name == "char" ? DataType::Kind::Character : DataType::Kind::Unsigned;
      case 0x10: return DataType::Kind::Character;  // UTF
      case 0x01: case 0x07: return DataType::Kind::Unsigned;
      default: return DataType::Kind::Unknown;
    }
  }

  template <class F>
  void for_each_child(Cursor at, const Unit& unit, const Entry& parent, F&& f) const {
    if (!parent.has_children) return;
    for (unsigned depth = 0;;) {
      const Entry child = read_entry(at, unit);
      if (child.tag == 0 && depth-- == 0) return;
      if (child.tag == 0) continue;
      if (depth == 0) f(child);
      if (child.has_children) ++depth;
    }
  }

  void make_array(DataType& type, const Cursor& at, const Unit& unit, const Entry& entry, const DataType* element) {
    std::vector<uint64_t> counts;
    for_each_child(at, unit, entry, [&](const Entry& child) {
      if (child.tag != kSubrange) return;
      const bool bounded = child.get(kUpperBound) != nullptr && child.get(kUpperBound)->kind == Value::Kind::Number;
      counts.push_back(child.number(kCount, bounded ? child.number(kUpperBound) + 1 : 0));
    });
    if (counts.empty()) counts.push_back(0);
    // Several dimensions are arrays of arrays: the last one's elements are the innermost.
    for (size_t i = counts.size(); i-- > 0;) {
      DataType& array = i == 0 ? type : *parts_.emplace_back(std::make_unique<DataType>());
      array.kind = DataType::Kind::Array;
      array.element = element;
      array.count = counts[i];
      array.size = element == nullptr ? 0 : counts[i] * element->size;
      std::string lengths;
      for (size_t k = i; k < counts.size(); ++k) lengths += counts[k] == 0 ? "[]" : std::format("[{}]", counts[k]);
      const DataType* innermost = element;
      for (size_t k = i + 1; k < counts.size(); ++k) innermost = innermost->element;
      array.name = (innermost == nullptr ? "void" : innermost->name) + " " + lengths;
      element = &array;
    }
  }

  void make_struct(DataType& type, const Cursor& at, const Unit& unit, const Entry& entry) {
    const bool is_union = entry.tag == kUnion;
    type.kind = is_union ? DataType::Kind::Union : DataType::Kind::Struct;
    const std::string name = type.name;
    type.name = name.empty() ? (is_union ? "union" : "struct") : (is_union ? "union " : "struct ") + name;
    if (entry.number(kDeclaration) != 0) {
      const auto defined = definitions_.find(name);  // in another unit
      if (defined == definitions_.end()) return;
      const DataType* whole = type_at(defined->second);
      type.kind = DataType::Kind::Alias;
      type.element = whole;
      type.size = whole->size;
      return;
    }
    for_each_child(at, unit, entry, [&](const Entry& child) {
      if (child.tag != kMember && child.tag != kInheritance) return;
      if (child.get(kDeclaration) != nullptr) return;  // a static member
      DataType::Field field{.name = child.name(), .offset = member_offset(child), .type = type_at(child.number(kType))};
      if (field.type == nullptr) return;
      if (const uint64_t bits = child.number(kBitSize); bits != 0) {
        field.bit_size = static_cast<unsigned>(bits);
        uint64_t from = child.number(kDataBitOffset);
        if (child.get(kBitOffset) != nullptr) {  // before DWARF 4, from the highest bit of its storage
          const uint64_t storage = child.number(kByteSize, field.type->size);
          from = 8 * field.offset + 8 * storage - child.number(kBitOffset) - bits;
        }
        field.offset = from / 8;
        field.bit_offset = static_cast<unsigned>(from % 8);
      }
      type.fields.push_back(std::move(field));
    });
  }

  uint64_t member_offset(const Entry& member) const {
    const Value* location = member.get(kMemberLocation);
    if (location == nullptr || location->kind != Value::Kind::Block) return member.number(kMemberLocation);
    constexpr uint64_t kPlusConstant = 0x23;
    Cursor expression(location->block, name_);
    return !expression.done() && expression.number(1) == kPlusConstant ? expression.uleb() : 0;
  }

  void make_enum(DataType& type, const Cursor& at, const Unit& unit, const Entry& entry, const DataType* inner) {
    type.kind = DataType::Kind::Enum;
    type.name = type.name.empty() ? "enum" : "enum " + type.name;
    type.is_signed = inner != nullptr && inner->real().kind == DataType::Kind::Signed;
    for_each_child(at, unit, entry, [&](const Entry& child) {
      if (child.tag == kEnumerator) type.values.emplace_back(child.name(), static_cast<int64_t>(child.number(kConstValue)));
    });
  }

  std::string name_;
  std::vector<uint8_t> file_;
  Bytes info_, abbreviations_, strings_, line_strings_, string_offsets_;
  std::map<uint64_t, std::unordered_map<uint64_t, Unit::Abbreviation>> abbreviation_tables_;  // by offset
  std::vector<Unit> units_;                                                                   // by offset
  std::multimap<std::string, Found> variables_;
  std::unordered_map<uint64_t, uint64_t> functions_;  // where each starts → its entry
  std::unordered_map<std::string, uint64_t> definitions_;  // of structs, by name
  std::unordered_map<uint64_t, std::unique_ptr<DataType>> types_;
  std::vector<std::unique_ptr<DataType>> parts_;  // of arrays of several dimensions
};

DebugTypes::DebugTypes(const std::filesystem::path& file) : reader_(std::make_unique<Reader>(file)) {}
DebugTypes::~DebugTypes() = default;
std::optional<DebugTypes::Variable> DebugTypes::variable(std::string_view name) const { return reader_->variable(name); }
std::optional<DebugTypes::Function> DebugTypes::function(uint64_t address) const { return reader_->function(address); }
bool DebugTypes::empty() const { return reader_->empty(); }

// ── Expressions ───────────────────────────────────────────────────────

DataPlace parse_place(std::string_view expression) {
  const std::string whole(expression);
  const auto fail = [&](const std::string& why) {
    throw std::invalid_argument("'" + whole + "': " + why + " (as in settings.offsets[1].x or current->mode)");
  };
  const auto name_length = [](std::string_view text, std::string_view also) {
    const auto end = std::ranges::find_if_not(text, [also](char c) {
      return std::isalnum(static_cast<unsigned char>(c)) || c == '_' || also.find(c) != std::string_view::npos;
    });
    return static_cast<size_t>(end - text.begin());
  };
  DataPlace place;
  // A file's name before a colon has dots and slashes of its own.
  size_t file = expression.rfind(':', expression.find_first_of("[>"));
  file = file == std::string_view::npos ? 0 : file + 1;
  const size_t length = file + name_length(expression.substr(file), "$");
  if (length == file) fail("a variable's name is missing");
  place.variable = expression.substr(0, length);
  expression.remove_prefix(length);
  while (!expression.empty()) {
    if (expression[0] == '[') {
      const size_t close = expression.find(']');
      const std::string_view digits = expression.substr(1, close == std::string_view::npos ? 0 : close - 1);
      uint64_t index = 0;
      for (const char c : digits) {
        if (!std::isdigit(static_cast<unsigned char>(c)) || index > UINT32_MAX) fail("an index is a number");
        index = 10 * index + static_cast<uint64_t>(c - '0');
      }
      if (digits.empty()) fail("an index is a number in brackets");
      place.steps.push_back({.kind = DataPlace::Step::Kind::Index, .index = index});
      expression.remove_prefix(close + 1);
      continue;
    }
    const bool follows = expression.starts_with("->");
    if (!follows && expression[0] != '.') fail("after a name come .field, ->field or [index]");
    if (follows) place.steps.push_back({.kind = DataPlace::Step::Kind::Dereference});
    expression.remove_prefix(follows ? 2 : 1);
    const size_t field = name_length(expression, "");
    if (field == 0) fail("a field's name is missing");
    place.steps.push_back({.kind = DataPlace::Step::Kind::Field, .name = std::string(expression.substr(0, field))});
    expression.remove_prefix(field);
  }
  return place;
}

std::optional<DataType::Field> find_field(const DataType& type, std::string_view name) {
  const DataType& whole = type.real();
  for (const DataType::Field& field : whole.fields) {
    if (field.name == name) return field;
  }
  for (const DataType::Field& field : whole.fields) {
    if (!field.name.empty()) continue;
    if (std::optional<DataType::Field> inner = find_field(*field.type, name)) {
      inner->offset += field.offset;
      return inner;
    }
  }
  return std::nullopt;
}

std::vector<FlatType> flatten(const DataType& type) {
  std::vector<FlatType> flat;
  std::map<const DataType*, uint32_t> places;
  const std::function<uint32_t(const DataType&)> add = [&](const DataType& wanted) {
    const auto [place, is_new] = places.emplace(&wanted, static_cast<uint32_t>(flat.size()));
    const uint32_t index = place->second;
    if (!is_new) return index;
    const DataType& real = wanted.real();
    flat.push_back({.kind = real.kind, .name = wanted.name.empty() ? real.name : wanted.name, .size = real.size,
                    .is_signed = real.is_signed, .values = real.values, .count = real.count});
    if (real.kind == DataType::Kind::Array && real.element != nullptr) {
      const uint32_t element = add(*real.element);  // which moves flat's items
      flat[index].element = element;
    }
    for (const DataType::Field& field : real.fields) {
      const uint32_t at = add(*field.type);
      flat[index].fields.push_back({field.name, field.offset, at, field.bit_offset, field.bit_size});
    }
    return index;
  };
  add(type);
  return flat;
}

}  // namespace costar

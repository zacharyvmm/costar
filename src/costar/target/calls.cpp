#include "costar/target/calls.hpp"

#include <algorithm>
#include <bit>
#include <charconv>
#include <fstream>
#include <format>
#include <stdexcept>
#include <utility>

#include "costar/os.hpp"

namespace costar::target {

bool matches_pattern(std::string_view text, std::string_view pattern) {
  size_t t = 0, p = 0, star = std::string_view::npos, resume = 0;
  while (t < text.size()) {
    if (p < pattern.size() && pattern[p] == '*') {
      star = p++;
      resume = t;
    } else if (p < pattern.size() && (pattern[p] == '?' || pattern[p] == text[t])) {
      ++p, ++t;
    } else if (star != std::string_view::npos) {
      p = star + 1;
      t = ++resume;
    } else {
      return false;
    }
  }
  return pattern.find_first_not_of('*', p) == std::string_view::npos;
}

bool can_start(std::string_view start, std::string_view pattern) {
  std::vector<bool> reached(pattern.size() + 1);  // how much of the pattern the text so far can be
  reached[0] = true;
  const auto pass_stars = [&] {
    for (size_t p = 0; p < pattern.size(); ++p) {
      if (reached[p] && pattern[p] == '*') reached[p + 1] = true;
    }
  };
  pass_stars();
  for (const char c : start) {
    std::vector<bool> next(pattern.size() + 1);
    for (size_t p = 0; p < pattern.size(); ++p) {
      if (!reached[p]) continue;
      if (pattern[p] == '*') next[p] = true;
      else if (pattern[p] == '?' || pattern[p] == c) next[p + 1] = true;
    }
    reached = std::move(next);
    pass_stars();
  }
  reached.pop_back();  // that is no longer text
  return std::ranges::find(reached, true) != reached.end();
}

namespace {

using Kind = DataType::Kind;

// A part of a function that the compiler took out of it, and that the rest calls.
bool is_part(std::string_view name) { return name.find(".part.") != std::string_view::npos; }

// What `name` was before the compiler made a version of its own of it.
std::string_view source_name(std::string_view name) {
  if (is_part(name)) return name;
  for (const std::string_view mark : {".isra.", ".constprop.", ".lto_priv."}) name = name.substr(0, name.find(mark));
  return name;
}

struct Number {
  uint64_t bits;  // in two's complement
  bool negative;
  // Whether `size` bytes can hold it, with a sign or without.
  bool fits(uint64_t size) const {
    if (size >= 8) return true;
    const uint64_t limit = uint64_t{1} << 8 * size;
    return negative ? 0 - bits <= limit / 2 : bits < limit;
  }
};

// nullopt: it is none, or needs more than 64 bits.
std::optional<Number> as_number(std::string_view text) {
  const bool minus = text.starts_with('-');
  if (minus) text.remove_prefix(1);
  const bool hexadecimal = text.starts_with("0x");
  if (hexadecimal) text.remove_prefix(2);
  uint64_t value = 0;
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value, hexadecimal ? 16 : 10);
  if (error != std::errc() || end != text.data() + text.size()) return std::nullopt;
  if (minus && value > uint64_t{1} << 63) return std::nullopt;
  return Number{minus ? 0 - value : value, minus && value != 0};
}

int64_t extended(uint64_t bits, uint64_t size) {
  const unsigned unused = static_cast<unsigned>(64 - 8 * std::clamp<uint64_t>(size, 1, 8));
  return static_cast<int64_t>(bits << unused) >> unused;
}

uint64_t size_of(const DataType* type) { return type == nullptr ? 4 : type->real().size; }

bool is_composite(const DataType* type) {
  if (type == nullptr) return false;
  const Kind kind = type->real().kind;
  return kind == Kind::Struct || kind == Kind::Union || kind == Kind::Array;
}

bool is_float(const DataType* type) { return type != nullptr && type->real().kind == Kind::Float; }

// Aligned to eight bytes: it has something in it that is.
bool is_wide(const DataType* type) {
  if (type == nullptr) return false;
  const DataType& real = type->real();
  if (real.kind == Kind::Array) return is_wide(real.element);
  if (real.kind != Kind::Struct && real.kind != Kind::Union) return real.size == 8;
  return std::ranges::any_of(real.fields, [](const DataType::Field& field) { return is_wide(field.type); });
}

// The members of `type`, in structs and arrays inside it as well.  False: there
// are more than two, or something can't be told apart.
struct Member {
  uint64_t offset, size;
  bool is_float;
};
bool list_members(const DataType* type, uint64_t offset, std::vector<Member>& members) {
  if (type == nullptr) return false;
  const DataType& real = type->real();
  if (real.kind == Kind::Struct) {
    return std::ranges::all_of(real.fields, [&](const DataType::Field& f) { return list_members(f.type, offset + f.offset, members); });
  }
  if (real.kind == Kind::Array) {
    if (real.element == nullptr) return false;
    const uint64_t size = real.element->real().size;
    for (uint64_t i = 0; i < real.count && size != 0; ++i) {
      if (!list_members(real.element, offset + i * size, members)) return false;
    }
    return true;
  }
  if (real.kind == Kind::Union || real.kind == Kind::Unknown) return false;
  members.push_back({offset, real.size, real.kind == Kind::Float});
  return members.size() <= 2;
}

// What a struct of a single member has in it, and `type` itself else.
const DataType* only_member(const DataType* type) {
  const DataType& real = type->real();
  if (real.kind != Kind::Struct || real.fields.size() != 1) return type;
  const DataType::Field& field = real.fields[0];
  return field.type != nullptr && field.bit_size == 0 && field.type->real().size == real.size ? only_member(field.type) : type;
}

// Arm: the floats or doubles that `type` consists of, if of nothing else: how
// many, and the size of one.
struct Floats {
  unsigned count = 0;
  uint64_t size = 0;
};
Floats floats_in(const DataType* type) {
  if (type == nullptr) return {};
  const DataType& real = type->real();
  if (real.kind == Kind::Float) return real.size <= 8 ? Floats{1, real.size} : Floats{};
  if (real.kind == Kind::Array) {
    const Floats one = floats_in(real.element);
    return {one.count * static_cast<unsigned>(real.count), one.size};
  }
  if (real.kind != Kind::Struct && real.kind != Kind::Union) return {};
  Floats all;
  for (const DataType::Field& field : real.fields) {
    const Floats one = floats_in(field.type);
    if (one.count == 0 || (all.count != 0 && one.size != all.size)) return {};
    all = {real.kind == Kind::Union ? std::max(all.count, one.count) : all.count + one.count, one.size};
  }
  return all;
}

std::string quoted_text(std::string_view text) {
  std::string out = "\"";
  for (const char c : text) {
    if (c == '"' || c == '\\') out += '\\', out += c;
    else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "\\r";
    else if (c == '\t') out += "\\t";
    else if (static_cast<unsigned char>(c) < 0x20 || c == 0x7F) out += std::format("\\x{:02x}", c);
    else out += c;
  }
  return out + "\"";
}

// The string at `address`; nullopt: there is none.
std::optional<std::string> string_at(const Bus& bus, uint32_t address, size_t most) {
  std::string text;
  while (text.size() < most) {
    uint8_t c = 0;
    if (!bus.read_block(address++, {&c, 1})) return std::nullopt;
    if (c == 0) return text;
    text += static_cast<char>(c);
  }
  return text + "...";
}

}  // namespace

struct Calls::Module {
  std::filesystem::path file;
  uint32_t flags = 0;  // of its ELF header
  std::unique_ptr<DebugTypes> types = nullptr;  // once they are asked for
};

Calls::Calls(const Firmware& firmware) : firmware_(firmware), riscv_(firmware.image.machine == ElfImage::kRiscv) {
  for (const std::filesystem::path& file : firmware.elfs) {
    char flags[4] = {};
    std::ifstream(file, std::ios::binary).seekg(36).read(flags, 4);
    uint32_t value = 0;
    for (int i = 0; i < 4; ++i) value |= uint32_t{static_cast<uint8_t>(flags[i])} << 8 * i;
    modules_.push_back(std::make_unique<Module>(Module{.file = file, .flags = value}));
  }
  for (const ElfImage::Symbol& symbol : firmware.image.symbols) {
    if (symbol.kind != ElfImage::Symbol::Kind::Function) continue;
    uint32_t end = symbol.address + symbol.size;
    if (symbol.size == 0 && symbol.code_end > symbol.address) {
      end = symbol.code_end;
    } else if (symbol.size == 0) {
      const auto has_it = [&](const ElfImage::Segment& s) { return symbol.address - s.address < s.bytes.size(); };
      const auto segment = std::ranges::find_if(firmware.image.segments, has_it);
      end = segment == firmware.image.segments.end() ? symbol.address + 2
                                                     : segment->address + static_cast<uint32_t>(segment->bytes.size());
    }
    if (!ranges_.empty() && ranges_.back().begin == symbol.address) {  // two names: the one that has a size
      if (symbol.size != 0) ranges_.back() = {symbol.address, end, &symbol};
      continue;
    }
    if (!ranges_.empty()) ranges_.back().end = std::min(ranges_.back().end, symbol.address);
    ranges_.push_back({symbol.address, end, &symbol});
  }
  // Assembly may leave out what kind of symbol its entry points are.
  std::vector<Range> labels;
  for (const ElfImage::Symbol& symbol : firmware.image.symbols) {
    if (symbol.kind != ElfImage::Symbol::Kind::Other || symbol.address >= symbol.code_end) continue;
    if (range_at(symbol.address) != nullptr) continue;
    if (!labels.empty() && labels.back().begin == symbol.address) continue;
    const auto next = std::ranges::upper_bound(ranges_, symbol.address, {}, &Range::begin);
    if (!labels.empty()) labels.back().end = std::min(labels.back().end, symbol.address);
    labels.push_back({symbol.address, next == ranges_.end() ? symbol.code_end : std::min(symbol.code_end, next->begin), &symbol});
  }
  ranges_.insert(ranges_.end(), labels.begin(), labels.end());
  std::ranges::sort(ranges_, {}, &Range::begin);
}
Calls::~Calls() = default;

// ── Functions ─────────────────────────────────────────────────────────

const Calls::Range* Calls::range_at(uint32_t address) const {
  const auto after = std::ranges::upper_bound(ranges_, address, {}, &Range::begin);
  if (after == ranges_.begin() || address >= std::prev(after)->end) return nullptr;
  return &*std::prev(after);
}

std::vector<const ElfImage::Symbol*> Calls::matching(std::string_view pattern) const {
  std::vector<const ElfImage::Symbol*> found;
  const auto address = pattern.starts_with("0x") ? as_number(pattern) : std::nullopt;
  if (address && address->fits(4)) {
    const uint32_t start = static_cast<uint32_t>(address->bits) & ~1u;
    const ElfImage::Symbol* function = at(start);
    if (function != nullptr && function->address == start) found.push_back(function);
  }
  const ElfImage::Qualified wanted = firmware_.image.qualified(pattern);
  for (const ElfImage::Symbol& symbol : firmware_.image.symbols) {
    if (address || symbol.kind != ElfImage::Symbol::Kind::Function || (wanted.module && symbol.module != *wanted.module)) continue;
    if (!matches_pattern(symbol.name, wanted.name) && !matches_pattern(source_name(symbol.name), wanted.name)) continue;
    // Several names of one function: the first.
    if (found.empty() || found.back()->address != symbol.address) found.push_back(&symbol);
  }
  if (found.empty()) {
    const char* why = address                               ? " starts there"
                      : firmware_.image.symbols.empty()     ? ": it has no symbols"
                      : pattern.find_first_of("*?") == pattern.npos ? " is called that: the compiler may have put it into its callers"
                                                                    : " is called like that";
    throw std::invalid_argument(std::format("{}: no function of the firmware{}", pattern, why));
  }
  return found;
}

std::optional<DebugTypes::Function> Calls::declaration(const ElfImage::Symbol& function) const {
  // Its parameters may be fewer than those that were declared.
  if (is_part(function.name)) return std::nullopt;
  if (source_name(function.name) != function.name && function.name.find(".lto_priv.") == std::string::npos) return std::nullopt;
  return as_declared(function);
}

std::optional<DebugTypes::Function> Calls::as_declared(const ElfImage::Symbol& function) const {
  if (function.module >= modules_.size()) return std::nullopt;
  Module& module = *modules_[function.module];
  if (!module.types) module.types = std::make_unique<DebugTypes>(module.file);
  return module.types->function(function.address);
}

uint32_t Calls::abi_of(const ElfImage::Symbol& function) const {
  return function.module < modules_.size() ? modules_[function.module]->flags : 0;
}

// ── Where arguments are ───────────────────────────────────────────────

// Hands out registers and places on the stack, one argument after another.
class Calls::Placer {
 public:
  Placer(const Calls& calls, System& system, size_t core, uint32_t flags, bool variadic)
      : calls_(calls), core_(system.core(core)), bus_(system.bus(core)) {
    if (calls.riscv_) {
      constexpr uint32_t kFloats = 0x2, kDoubles = 0x4, kRv32e = 0x8;
      registers_ = (flags & kRv32e) != 0 ? 6 : 8;
      float_size_ = (flags & kDoubles) != 0 ? 8 : (flags & kFloats) != 0 ? 4 : 0;
    } else {
      constexpr uint32_t kHardFloat = 0x400;
      registers_ = 4;
      float_size_ = (flags & kHardFloat) != 0 && !variadic ? 8 : 0;
    }
    stack_ = static_cast<uint32_t>(core_.read_register(calls.stack_pointer()));
  }

  // The address of a result that is too big for registers is passed as an argument.
  void hidden_result(const DataType* type) {
    if ((is_composite(type) || is_float(type)) && !in_registers(type)) ++next_;
  }

  std::vector<uint32_t> take(const DataType* type) {
    const uint64_t size = std::max<uint64_t>(size_of(type), 1);
    const auto count = static_cast<unsigned>((size + 3) / 4);
    if (calls_.riscv_) {
      const std::vector<Member> members = apart(type);
      const auto floats = static_cast<unsigned>(std::ranges::count(members, true, &Member::is_float));
      const auto others = static_cast<unsigned>(members.size()) - floats;
      if (floats != 0 && next_float_ + floats <= 8 && next_ + others <= registers_) return each_from_its_own(members, count);
    } else if (const Floats floats = arm_floats_in(type); floats.count != 0) {
      return arm_floats(floats);
    }
    if (calls_.riscv_ && size > 8) return pointed_to(count);
    if (!calls_.riscv_ && is_wide(type)) next_ = (next_ + 1) & ~1u;
    // On the stack it is all there, but for what still fits in Arm's registers
    // while nothing is on the stack, and one half on RISC-V.
    std::vector<uint32_t> words;
    if (!calls_.riscv_ && next_ + count > registers_ && on_stack_ != 0) next_ = registers_;
    if (next_ >= registers_ && is_wide(type)) on_stack_ = (on_stack_ + 7) & ~7u;
    for (unsigned i = 0; i < count && i < kMost; ++i) {
      words.push_back(next_ < registers_ ? general(next_++) : stacked());
    }
    return words;
  }

  std::vector<uint32_t> result(const DataType* type) {
    if (!in_registers(type)) return {};
    if (!apart(type).empty() || arm_floats_in(type).count != 0) return take(type);
    next_ = 0;
    std::vector<uint32_t> words;
    for (uint64_t at = 0; at < std::max<uint64_t>(size_of(type), 1); at += 4) words.push_back(general(next_++));
    return words;
  }

  bool in_registers(const DataType* type) const {
    if (!apart(type).empty() || arm_floats_in(type).count != 0) return true;
    return size_of(type) <= (calls_.riscv_ || !is_composite(type) ? 8 : 4);
  }

  // Puts `value` where a result of `type` belongs, and not a struct.
  void give(const DataType* type, int64_t value) {
    const uint64_t size = size_of(type);
    uint64_t bits = static_cast<uint64_t>(value);
    if (is_float(type)) {
      bits = size == 4 ? std::bit_cast<uint32_t>(static_cast<float>(value)) : std::bit_cast<uint64_t>(static_cast<double>(value));
      if (size <= float_size_) {
        const size_t first = calls_.riscv_ ? kRiscvFa0 : kArmD0;
        if (!calls_.riscv_ && size == 4) bits |= core_.read_register(first) & ~uint64_t{UINT32_MAX};  // s1
        if (calls_.riscv_ && size == 4) bits |= ~uint64_t{UINT32_MAX};                                // a NaN, as a double
        return core_.write_register(first, bits);
      }
    } else if (type != nullptr) {  // smaller ones fill the register
      const DataType& real = type->real();
      const bool is_signed = real.kind == Kind::Signed || (real.kind == Kind::Enum && real.is_signed);
      if (real.kind == Kind::Boolean) bits = value != 0;
      else if (size < 8) bits = is_signed ? static_cast<uint64_t>(extended(bits, size)) : bits & ((uint64_t{1} << 8 * size) - 1);
    }
    core_.write_register(calls_.first_argument(), static_cast<uint32_t>(bits));
    if (type == nullptr || size == 8) core_.write_register(calls_.first_argument() + 1, static_cast<uint32_t>(bits >> 32));
  }

  uint32_t general(unsigned n) const { return static_cast<uint32_t>(core_.read_register(calls_.first_argument() + n)); }
  bool has_float_registers() const { return float_size_ != 0; }

 private:
  static constexpr unsigned kMost = 8;         // words of one argument
  static constexpr size_t kRiscvFa0 = 33 + 10;
  static constexpr size_t kArmD0 = 17;

  // RISC-V, chapter "Hardware Floating-point Calling Convention": the members of
  // `type` that have a register each, as there is a floating-point one for
  // at least one of them.  Empty: it goes with the integers.
  std::vector<Member> apart(const DataType* type) const {
    std::vector<Member> members;
    if (!calls_.riscv_ || float_size_ == 0 || !list_members(type, 0, members)) return {};
    const auto fits = [&](const Member& m) { return m.size <= (m.is_float ? float_size_ : 4); };
    const bool any = std::ranges::any_of(members, &Member::is_float);
    return any && std::ranges::all_of(members, fits) ? members : std::vector<Member>{};
  }

  std::vector<uint32_t> each_from_its_own(const std::vector<Member>& members, unsigned count) {
    std::vector<uint32_t> words(count);
    for (const Member& member : members) {
      const uint64_t value = member.is_float ? core_.read_register(kRiscvFa0 + next_float_++) : general(next_++);
      for (uint64_t i = 0; i < member.size; ++i) {  // to where it is in memory
        words.at((member.offset + i) / 4) |= static_cast<uint32_t>(value >> 8 * i & 0xFF) << (member.offset + i) % 4 * 8;
      }
    }
    return words;
  }

  Floats arm_floats_in(const DataType* type) const {
    const Floats floats = calls_.riscv_ || float_size_ == 0 ? Floats{} : floats_in(type);
    return floats.count <= 4 ? floats : Floats{};
  }

  // A float goes into the first free s register, also one that doubles left out.
  std::vector<uint32_t> arm_floats(const Floats& floats) {
    const unsigned width = static_cast<unsigned>(floats.size / 4);
    for (unsigned first = 0; first + floats.count * width <= 16; first += width) {
      const uint32_t mask = ((1u << floats.count * width) - 1) << first;
      if ((float_registers_ & mask) != 0) continue;
      float_registers_ |= mask;
      std::vector<uint32_t> words;
      for (unsigned s = first; s < first + floats.count * width; ++s) {
        words.push_back(static_cast<uint32_t>(core_.read_register(kArmD0 + s / 2) >> 32 * (s % 2)));
      }
      return words;
    }
    float_registers_ = 0xFFFF;  // and none after it
    if (width == 2) on_stack_ = (on_stack_ + 7) & ~7u;
    std::vector<uint32_t> words;
    for (unsigned i = 0; i < floats.count * width; ++i) words.push_back(stacked());
    return words;
  }

  std::vector<uint32_t> pointed_to(unsigned count) {
    const uint32_t from = next_ < registers_ ? general(next_++) : stacked();
    std::vector<uint32_t> words;
    for (unsigned i = 0; i < count && i < kMost; ++i) words.push_back(bus_.peek(from + 4 * i, 4).value_or(0));
    return words;
  }

  uint32_t stacked() {
    const uint32_t at = stack_ + on_stack_;
    on_stack_ += 4;
    uint8_t bytes[4] = {};
    bus_.read_block(at, bytes);
    return bytes[0] | bytes[1] << 8 | bytes[2] << 16 | uint32_t{bytes[3]} << 24;
  }

  const Calls& calls_;
  Core& core_;
  const Bus& bus_;
  unsigned registers_ = 0;       // that arguments are passed in
  uint64_t float_size_ = 0;      // the biggest that is passed in a floating-point register
  unsigned next_ = 0, next_float_ = 0;
  uint32_t float_registers_ = 0;  // Arm: which of s0 to s15 are taken
  uint32_t stack_ = 0, on_stack_ = 0;
};

std::vector<Calls::Value> Calls::arguments(System& system, const ElfImage::Symbol& function, size_t core) const {
  std::vector<Value> values;
  const std::optional<DebugTypes::Function> declared = declaration(function);
  Placer placer(*this, system, core, abi_of(function), declared && declared->variadic);
  if (!declared) {
    for (unsigned n = 0; n < 4; ++n) values.push_back({.name = "", .words = {placer.general(n)}});
    return values;
  }
  placer.hidden_result(declared->result);
  for (const DebugTypes::Function::Parameter& parameter : declared->parameters) {
    values.push_back({.name = parameter.name, .type = parameter.type, .words = placer.take(parameter.type)});
  }
  return values;
}

std::optional<Calls::Value> Calls::result(System& system, const ElfImage::Symbol& function, size_t core) const {
  const std::optional<DebugTypes::Function> declared = declaration(function);
  Placer placer(*this, system, core, abi_of(function), declared && declared->variadic);
  if (!declared) return Value{.name = "", .words = {placer.general(0)}};
  if (declared->result == nullptr) return std::nullopt;
  return Value{.name = "", .type = declared->result, .words = placer.result(declared->result)};
}

std::string Calls::no_caller(const ElfImage::Symbol& function) {
  return function.name + ", which handles an exception: it has no caller to return to";
}

std::string Calls::why_stay(System& system, const ElfImage::Symbol& function, size_t core) const {
  if (!system.core(core).returns_to()) return no_caller(function);
  const std::optional<DebugTypes::Function> declared = as_declared(function);
  const Placer placer(*this, system, core, abi_of(function), declared && declared->variadic);
  if (!declared && placer.has_float_registers()) {
    return function.name + ", which has no debug information: its result may belong into a floating-point register";
  }
  if (!declared || declared->result == nullptr) return "";
  const DataType* const type = only_member(declared->result);
  const Kind kind = type->real().kind;
  const bool is_number = !is_composite(type) && kind != Kind::Unknown && size_of(type) <= 8 && (kind != Kind::Float || size_of(type) >= 4);
  if (is_number && placer.in_registers(declared->result)) return "";
  return std::format("{}: its result is a {}, which a number can't stand for", function.name, declared->result->name);
}

std::string Calls::leave(System& system, const ElfImage::Symbol& function, int64_t value, size_t core) const {
  if (std::string why = why_stay(system, function, core); !why.empty()) return why;
  const uint32_t back = *system.core(core).returns_to();
  const std::optional<DebugTypes::Function> declared = as_declared(function);
  Placer placer(*this, system, core, abi_of(function), declared && declared->variadic);
  if (!declared) {
    placer.give(nullptr, value);
  } else if (declared->result != nullptr) {
    placer.give(only_member(declared->result), value);
  }
  system.core(core).write_register(program_counter(), back);
  return "";
}

// ── As text ───────────────────────────────────────────────────────────

std::string Calls::place(uint32_t address) const {
  const ElfImage::Symbol* symbol = firmware_.image.at(address);
  if (symbol == nullptr) return std::format("0x{:x}", address);
  const uint32_t beyond = address - symbol->address;
  const bool thumb = symbol->kind == ElfImage::Symbol::Kind::Function && !riscv_ && beyond == 1;
  return std::format("0x{:x} <{}{}>", address, symbol->name, beyond == 0 || thumb ? "" : std::format("+{}", beyond));
}

namespace {

uint64_t bits_of(const Calls::Value& value) {
  const uint64_t size = size_of(value.type);
  uint64_t bits = value.words[0];
  if (value.words.size() > 1) bits |= uint64_t{value.words[1]} << 32;
  return size >= 8 ? bits : bits & ((uint64_t{1} << 8 * std::max<uint64_t>(size, 1)) - 1);
}

bool points_to_text(const DataType& real) {
  return real.kind == Kind::Pointer && real.element != nullptr && real.element->real().kind == Kind::Character;
}

}  // namespace

std::string Calls::text(System& system, const Value& value, size_t core) const {
  constexpr size_t kLongest = 80;
  if (value.words.empty()) return "?";
  const uint64_t bits = bits_of(value);
  if (value.type == nullptr) return place(static_cast<uint32_t>(bits));
  const DataType& real = value.type->real();
  switch (real.kind) {
    case Kind::Signed: return std::to_string(extended(bits, real.size));
    case Kind::Unsigned: return bits > 0xFFFF ? std::format("0x{:x}", bits) : std::to_string(bits);
    case Kind::Boolean: return bits != 0 ? "true" : "false";
    case Kind::Character:
      return bits >= 0x20 && bits < 0x7F ? std::format("'{}'", static_cast<char>(bits)) : std::to_string(bits);
    case Kind::Float:
      if (real.size == 4) return std::format("{}", std::bit_cast<float>(static_cast<uint32_t>(bits)));
      return real.size == 8 ? std::format("{}", std::bit_cast<double>(bits)) : "?";
    case Kind::Enum: {
      const int64_t number = real.is_signed ? extended(bits, real.size) : static_cast<int64_t>(bits);
      const auto named = std::ranges::find(real.values, number, &std::pair<std::string, int64_t>::second);
      return named != real.values.end() ? named->first : std::to_string(number);
    }
    case Kind::Pointer:
      if (points_to_text(real) && bits != 0) {
        if (const auto text = string_at(system.bus(core), static_cast<uint32_t>(bits), kLongest)) return quoted_text(*text);
      }
      return place(static_cast<uint32_t>(bits));
    default: break;
  }
  std::string words = "{";
  for (const uint32_t word : value.words) words += std::format("{}0x{:x}", words.size() > 1 ? ", " : "", word);
  return words + (4 * value.words.size() < real.size ? ", ...}" : "}");
}

std::string Calls::text(System& system, const ElfImage::Symbol& function, const std::vector<Value>& arguments,
                        size_t core) const {
  std::string out = function.name + "(";
  for (size_t i = 0; i < arguments.size(); ++i) {
    out += (i == 0 ? "" : ", ") + (arguments[i].name.empty() ? "" : arguments[i].name + "=") + text(system, arguments[i], core);
  }
  return out + ")";
}

bool Calls::is(System& system, const Value& value, std::string_view wanted, size_t core) const {
  constexpr size_t kLongest = 4096;
  if (value.words.empty()) return false;
  const uint64_t bits = bits_of(value);
  const uint64_t size = std::max<uint64_t>(size_of(value.type), 1);
  const DataType* real = value.type == nullptr ? nullptr : &value.type->real();
  if (real != nullptr && points_to_text(*real) && bits != 0) {
    if (string_at(system.bus(core), static_cast<uint32_t>(bits), kLongest) == wanted) return true;
  }
  if (is_float(value.type)) {
    double number = 0;
    const auto [end, error] = os::read_number(wanted.data(), wanted.data() + wanted.size(), number);
    if (error != std::errc() || end != wanted.data() + wanted.size()) return false;
    return size == 4 ? std::bit_cast<float>(static_cast<uint32_t>(bits)) == static_cast<float>(number)
                     : std::bit_cast<double>(bits) == number;
  }
  // -5 and 0xfffffffb are the same 32 bits.
  if (const auto number = as_number(wanted)) return number->fits(size) && extended(number->bits, size) == extended(bits, size);
  if (wanted == "true" || wanted == "false") return (bits != 0) == (wanted == "true");
  if (real != nullptr && real->kind == Kind::Enum) {
    const auto named = std::ranges::find(real->values, wanted, &std::pair<std::string, int64_t>::first);
    return named != real->values.end() && extended(static_cast<uint64_t>(named->second), size) == extended(bits, size);
  }
  const ElfImage::Qualified name = firmware_.image.qualified(wanted);
  return std::ranges::any_of(firmware_.image.symbols, [&](const ElfImage::Symbol& symbol) {
    const bool thumb = symbol.kind == ElfImage::Symbol::Kind::Function && !riscv_;
    return symbol.name == name.name && symbol.address == (static_cast<uint32_t>(bits) & (thumb ? ~1u : ~0u)) &&
           (!name.module || symbol.module == *name.module);
  });
}

}  // namespace costar::target

#include "costar/target/line_table.hpp"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <map>
#include <optional>
#include <stdexcept>
#include <string_view>

#include "costar/target/elf.hpp"

namespace costar::target {

namespace {

using Bytes = std::span<const uint8_t>;

// Bounds-checked reading, front to back.
class Cursor {
 public:
  Cursor(Bytes bytes, const std::string& owner, size_t at = 0) : bytes_(bytes), owner_(owner) { skip(at); }

  bool done() const { return at_ == bytes_.size(); }
  size_t position() const { return at_; }
  void skip(uint64_t count) {
    if (count > bytes_.size() - at_) throw std::runtime_error(owner_ + ": debug information is truncated or malformed");
    at_ += count;
  }
  uint64_t number(unsigned size) {
    const size_t from = at_;
    skip(size);
    uint64_t value = 0;
    for (unsigned i = 0; i < size && i < 8; ++i) value |= uint64_t{bytes_[from + i]} << 8 * i;
    return value;
  }
  uint8_t byte() { return static_cast<uint8_t>(number(1)); }
  uint16_t half() { return static_cast<uint16_t>(number(2)); }
  uint32_t word() { return static_cast<uint32_t>(number(4)); }
  uint64_t uleb() {
    uint64_t value = 0;
    for (unsigned shift = 0;; shift += 7) {
      const uint8_t part = byte();
      if (shift < 64) value |= uint64_t{part & 0x7Fu} << shift;
      if ((part & 0x80) == 0) return value;
    }
  }
  int64_t sleb() {
    int64_t value = 0;
    for (unsigned shift = 0;; shift += 7) {
      const uint8_t part = byte();
      if (shift < 64) value |= static_cast<int64_t>(uint64_t{part & 0x7Fu} << shift);
      if ((part & 0x80) != 0) continue;
      const bool negative = (part & 0x40) != 0 && shift + 7 < 64;
      return negative ? value | static_cast<int64_t>(~uint64_t{0} << (shift + 7)) : value;
    }
  }
  std::string text() {
    std::string result;
    while (const uint8_t c = byte()) result += static_cast<char>(c);
    return result;
  }
  // The next `size` bytes, to be read on their own.
  Cursor take(uint64_t size) {
    const size_t from = at_;
    skip(size);
    return {bytes_.subspan(from, size), owner_};
  }
  [[noreturn]] void fail(const std::string& why) const { throw std::runtime_error(owner_ + ": " + why); }

 private:
  Bytes bytes_;
  const std::string& owner_;
  size_t at_ = 0;
};

struct Sections {
  Bytes line, info, abbreviations, strings, line_strings;
  std::vector<LineTable::Code> code;
};

Sections read_sections(Bytes elf, const std::string& name) {
  constexpr uint32_t kNoBits = 8, kExecutable = 4;
  Sections sections;
  Cursor header(elf, name, 32);
  const uint32_t table = header.word();
  header.skip(46 - 36);
  const uint16_t size = header.half(), count = header.half(), names_index = header.half();
  const auto field = [&](uint32_t index, uint32_t offset) { return Cursor(elf, name, uint64_t{table} + uint64_t{index} * size + offset).word(); };
  const auto contents = [&](uint32_t index) {
    const uint32_t from = field(index, 16), bytes = field(index, 20);
    Cursor(elf, name, from).skip(bytes);  // it is all there
    return elf.subspan(from, bytes);
  };
  if (count == 0 || names_index >= count) return sections;
  const Bytes names = contents(names_index);
  for (uint32_t i = 0; i < count; ++i) {
    if (field(i, 4) == kNoBits) continue;
    const std::string section = Cursor(names, name, field(i, 0)).text();
    if (section == ".debug_line") sections.line = contents(i);
    if (section == ".debug_info") sections.info = contents(i);
    if (section == ".debug_abbrev") sections.abbreviations = contents(i);
    if (section == ".debug_str") sections.strings = contents(i);
    if (section == ".debug_line_str") sections.line_strings = contents(i);
    if ((field(i, 8) & kExecutable) != 0) {
      const Bytes bytes = contents(i);
      sections.code.push_back({field(i, 12), {bytes.begin(), bytes.end()}});
    }
  }
  return sections;
}

// ── Attribute values (DWARF 5, section 7.5.6) ─────────────────────────

struct Value {
  Value(uint64_t number = 0, std::string text = {}) : number(number), text(std::move(text)) {}
  uint64_t number;
  std::string text;
};

Value read_value(Cursor& from, uint64_t form, unsigned address_size, unsigned version, const Sections& sections,
                 const std::string& name) {
  switch (form) {
    case 0x01: return {from.number(address_size)};                                         // addr
    case 0x03: from.skip(from.half()); return {};                                          // block2
    case 0x04: from.skip(from.word()); return {};                                          // block4
    case 0x05: case 0x12: case 0x26: case 0x2A: return {from.half()};                      // data2, ref2, strx2, addrx2
    case 0x06: case 0x13: case 0x17: case 0x28: case 0x2C: return {from.word()};           // data4, ref4, sec_offset, strx4, addrx4
    case 0x07: case 0x14: case 0x20: return {from.number(8)};                              // data8, ref8, ref_sig8
    case 0x08: return {0, from.text()};                                                    // string
    case 0x09: case 0x18: from.skip(from.uleb()); return {};                               // block, exprloc
    case 0x0A: from.skip(from.byte()); return {};                                          // block1
    case 0x0B: case 0x0C: case 0x11: case 0x25: case 0x29: return {from.byte()};           // data1, flag, ref1, strx1, addrx1
    case 0x0D: return {static_cast<uint64_t>(from.sleb())};                                // sdata
    case 0x0E: return {0, Cursor(sections.strings, name, from.word()).text()};             // strp
    case 0x0F: case 0x15: case 0x1A: case 0x1B: case 0x22: case 0x23: return {from.uleb()};  // udata, ref_udata, strx, addrx, ...
    case 0x10: return {from.number(version <= 2 ? address_size : 4)};                      // ref_addr
    case 0x19: case 0x21: return {1};                                                      // flag_present, implicit_const
    case 0x1C: case 0x1D: return {from.word()};                                            // ref_sup4, strp_sup
    case 0x1E: from.skip(16); return {};                                                   // data16
    case 0x1F: return {0, Cursor(sections.line_strings, name, from.word()).text()};        // line_strp
    case 0x27: case 0x2B: return {from.number(3)};                                         // strx3, addrx3
    default: from.fail("DWARF form " + std::to_string(form) + " isn't supported");
  }
}

uint32_t unit_length(Cursor& from) {
  const uint32_t length = from.word();
  if (length >= 0xFFFF'FFF0) from.fail("64-bit DWARF isn't supported");
  return length;
}

// The directory each line program's compiler ran in, by the program's offset.
// Before DWARF 5 only .debug_info has it.
std::map<uint32_t, std::string> read_directories(const Sections& sections, const std::string& name) {
  constexpr uint64_t kStatementList = 0x10, kDirectory = 0x1B, kImplicitConst = 0x21, kCompileUnit = 0x11;
  std::map<uint32_t, std::string> directories;
  Cursor info(sections.info, name);
  while (!info.done()) {
    Cursor unit = info.take(unit_length(info));
    const uint16_t version = unit.half();
    const uint8_t type = version >= 5 ? unit.byte() : 1;
    unsigned address_size = version >= 5 ? unit.byte() : 0;
    const uint32_t abbreviations = unit.word();
    if (version < 5) address_size = unit.byte();
    if (type != 1) continue;  // not a compilation unit: types

    // The first entry is the unit's own.
    const uint64_t code = unit.uleb();
    Cursor abbreviation(sections.abbreviations, name, abbreviations);
    uint64_t tag = 0;
    while (true) {
      const uint64_t number = abbreviation.uleb();
      if (number == 0) break;
      tag = abbreviation.uleb();
      abbreviation.skip(1);
      if (number == code) break;
      while (true) {
        const uint64_t attribute = abbreviation.uleb(), form = abbreviation.uleb();
        if (form == kImplicitConst) abbreviation.sleb();
        if (attribute == 0 && form == 0) break;
      }
      tag = 0;
    }
    if (tag != kCompileUnit) continue;
    std::optional<uint32_t> program;
    std::string directory;
    while (true) {
      const uint64_t attribute = abbreviation.uleb(), form = abbreviation.uleb();
      if (form == kImplicitConst) abbreviation.sleb();
      if (attribute == 0 && form == 0) break;
      const Value value = read_value(unit, form, address_size, version, sections, name);
      if (attribute == kStatementList) program = static_cast<uint32_t>(value.number);
      if (attribute == kDirectory) directory = value.text;
    }
    if (program) directories[*program] = directory;
  }
  return directories;
}

// ── Line programs (DWARF 5, section 6.2) ──────────────────────────────

std::string join(const std::string& directory, const std::string& file) {
  return (std::filesystem::path(directory) / file).lexically_normal().string();
}

// The paths that the program's file numbers stand for.
std::vector<std::string> read_files(Cursor& header, uint16_t version, unsigned address_size, const std::string& directory,
                                    const Sections& sections, const std::string& name) {
  std::vector<std::string> directories, files;
  if (version < 5) {
    directories.push_back(directory);
    for (std::string text = header.text(); !text.empty(); text = header.text()) directories.push_back(join(directory, text));
    files.push_back(directory);  // they count from 1
    for (std::string text = header.text(); !text.empty(); text = header.text()) {
      const uint64_t index = header.uleb();
      header.uleb(), header.uleb();  // time and size
      files.push_back(join(index < directories.size() ? directories[index] : directory, text));
    }
    return files;
  }
  // Directory 0 is the compiler's own, and the others are relative to it.
  constexpr uint64_t kPath = 1, kDirectoryIndex = 2;
  const auto read_paths = [&](std::vector<std::string>& paths) {
    std::vector<std::pair<uint64_t, uint64_t>> format(header.byte());
    for (auto& [content, form] : format) content = header.uleb(), form = header.uleb();
    const uint64_t count = header.uleb();
    for (uint64_t i = 0; i < count; ++i) {
      std::string text;
      uint64_t index = 0;
      for (const auto& [content, form] : format) {
        const Value value = read_value(header, form, address_size, version, sections, name);
        if (content == kPath) text = value.text;
        if (content == kDirectoryIndex) index = value.number;
      }
      paths.push_back(index < directories.size() ? join(directories[index], text) : text);
    }
  };
  read_paths(directories);
  read_paths(files);
  return files;
}

struct ProgramRow {
  uint32_t address, file, line;
  bool ends;
};

// Runs one program, and hands on each sequence of rows it makes.
template <class OnSequence>
void run_program(Cursor unit, const std::string& directory, const Sections& sections, const std::string& name,
                 std::vector<std::string>& files, const OnSequence& on_sequence) {
  const uint16_t version = unit.half();
  if (version < 2 || version > 5) unit.fail("line table version " + std::to_string(version) + " isn't supported");
  unsigned address_size = 4;
  if (version >= 5) {
    address_size = unit.byte();
    unit.skip(1);
  }
  const uint32_t header_length = unit.word();
  Cursor header = unit.take(header_length);
  const uint8_t smallest_instruction = header.byte();
  if (version >= 4) header.skip(1);  // operations per instruction, for VLIW
  header.skip(1);                    // default_is_stmt
  const auto line_base = static_cast<int8_t>(header.byte());
  const uint8_t line_range = header.byte(), opcode_base = header.byte();
  if (line_range == 0 || opcode_base == 0) unit.fail("a line table is malformed");
  std::vector<uint8_t> operands(opcode_base);
  for (size_t i = 1; i < operands.size(); ++i) operands[i] = header.byte();
  files = read_files(header, version, address_size, directory, sections, name);

  ProgramRow row{0, 1, 1, false};
  std::vector<ProgramRow> sequence;
  const auto special = [&](unsigned adjusted) { row.address += adjusted / line_range * smallest_instruction; };
  while (!unit.done()) {
    const uint8_t opcode = unit.byte();
    if (opcode >= opcode_base) {
      const unsigned adjusted = opcode - opcode_base;
      special(adjusted);
      row.line += static_cast<uint32_t>(line_base + static_cast<int>(adjusted % line_range));
      sequence.push_back(row);
      continue;
    }
    switch (opcode) {
      case 0: {
        Cursor extended = unit.take(unit.uleb());
        if (extended.done()) break;
        const uint8_t kind = extended.byte();
        if (kind == 1) {  // end_sequence
          row.ends = true;
          sequence.push_back(row);
          on_sequence(sequence);
          sequence.clear();
          row = {0, 1, 1, false};
        }
        if (kind == 2) row.address = extended.word();  // set_address
        break;
      }
      case 1: sequence.push_back(row); break;
      case 2: row.address += static_cast<uint32_t>(unit.uleb()) * smallest_instruction; break;
      case 3: row.line += static_cast<uint32_t>(unit.sleb()); break;
      case 4: row.file = static_cast<uint32_t>(unit.uleb()); break;
      case 8: special(255u - opcode_base); break;
      case 9: row.address += unit.half(); break;
      default:  // no effect on addresses or lines
        for (uint8_t i = 0; i < operands[opcode]; ++i) unit.uleb();
    }
  }
}

}  // namespace

const LineTable::Row* LineTable::at(uint32_t address) const {
  auto it = std::ranges::upper_bound(rows, address, {}, &Row::begin);
  if (it == rows.begin()) return nullptr;
  --it;
  return address < it->end ? &*it : nullptr;
}

void LineTable::add(const LineTable& other) {
  const auto first_file = static_cast<uint32_t>(files.size());
  files.insert(files.end(), other.files.begin(), other.files.end());
  for (Row row : other.rows) {
    row.file += first_file;
    rows.push_back(row);
  }
  std::ranges::stable_sort(rows, {}, &Row::begin);
  code.insert(code.end(), other.code.begin(), other.code.end());
}

LineTable load_line_table(const std::filesystem::path& file) {
  std::ifstream in(file, std::ios::binary);
  if (!in) throw std::runtime_error(file.string() + ": can't be read");
  const std::vector<uint8_t> bytes{std::istreambuf_iterator<char>(in), {}};
  return parse_line_table(bytes, file.string());
}

LineTable parse_line_table(std::span<const uint8_t> elf, const std::string& name) {
  const ElfImage image = parse_elf(elf, name);  // for the checks, and what starts at address 0
  Sections sections = read_sections(elf, name);
  const std::map<uint32_t, std::string> directories = read_directories(sections, name);

  LineTable table;
  table.code = std::move(sections.code);
  std::map<std::string, uint32_t> numbers;
  // Functions that the linker dropped still have lines, from address 0.
  const bool function_at_zero = std::ranges::any_of(image.symbols, [](const ElfImage::Symbol& symbol) {
    return symbol.address == 0 && symbol.kind == ElfImage::Symbol::Kind::Function;
  });
  const auto is_code = [&](uint32_t address) {
    if (address == 0 && !function_at_zero) return false;
    return std::ranges::any_of(table.code, [&](const LineTable::Code& code) { return address - code.address < code.bytes.size(); });
  };

  Cursor programs(sections.line, name);
  while (!programs.done()) {
    const auto offset = static_cast<uint32_t>(programs.position());
    const auto directory = directories.find(offset);
    std::vector<std::string> files;
    const auto add_sequence = [&](const std::vector<ProgramRow>& sequence) {
      if (!is_code(sequence.front().address)) return;
      for (size_t i = 0; i + 1 < sequence.size(); ++i) {
        const ProgramRow& row = sequence[i];
        const uint32_t end = sequence[i + 1].address;
        if (end <= row.address || row.file >= files.size()) continue;
        const auto [file, is_new] = numbers.try_emplace(files[row.file], static_cast<uint32_t>(table.files.size()));
        if (is_new) table.files.push_back(files[row.file]);
        table.rows.push_back({row.address, end, file->second, row.line});
      }
    };
    run_program(programs.take(unit_length(programs)), directory == directories.end() ? "" : directory->second, sections, name,
                files, add_sequence);
  }
  std::ranges::stable_sort(table.rows, {}, &LineTable::Row::begin);
  const auto repeated = std::ranges::unique(table.rows, {}, &LineTable::Row::begin);
  table.rows.erase(repeated.begin(), repeated.end());
  return table;
}

}  // namespace costar::target

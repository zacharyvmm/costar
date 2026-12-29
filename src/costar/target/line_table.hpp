#pragma once

#include <cstdint>
#include <filesystem>
#include <span>
#include <string>
#include <vector>

namespace costar::target {

// Which source line each instruction of an ELF file came from: its DWARF line
// table, versions 2 to 5, as compilers write it with -g.
struct LineTable {
  struct Row {
    uint32_t begin, end;  // addresses, `end` excluded
    uint32_t file;        // index in `files`
    uint32_t line;        // 0: from no line
  };
  struct Code {
    uint32_t address;  // where it is executed, which can be elsewhere than where it is loaded
    std::vector<uint8_t> bytes;
  };

  std::vector<std::string> files;  // absolute where the compiler knew
  std::vector<Row> rows;           // by address, not overlapping
  std::vector<Code> code;          // the executable sections

  // The row of `address`, else nullptr.
  const Row* at(uint32_t address) const;
  // Those of another ELF file, whose code is elsewhere.
  void add(const LineTable& other);
};

// Throws std::runtime_error naming the file if its debug information is
// malformed.  Without any, there are no rows.
LineTable load_line_table(const std::filesystem::path& file);
LineTable parse_line_table(std::span<const uint8_t> elf, const std::string& name);

}  // namespace costar::target

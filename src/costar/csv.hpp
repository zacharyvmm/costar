#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace costar {

// A CSV file (RFC 4180) with a header: comma-separated fields, which may be in
// double quotes.  Blank lines are skipped, and so are spaces around a field.
// Fields don't go on over a line end.
class CsvFile {
 public:
  struct Row {
    std::vector<std::string> fields;  // as many as the header has
    size_t line;                      // in the file, from 1
  };

  // Throws std::runtime_error with the file and line if it isn't one.
  explicit CsvFile(const std::filesystem::path& file);

  const std::vector<Row>& rows() const { return rows_; }
  // Where the header has `name`; throws if it hasn't.
  size_t column(std::string_view name) const;
  // The number in a field: decimal, or 0x and hexadecimal.
  double number(const Row& row, size_t column) const;
  [[noreturn]] void fail(const Row& row, const std::string& what) const;

 private:
  std::string name_;
  std::vector<std::string> header_;
  std::vector<Row> rows_;
};

}  // namespace costar

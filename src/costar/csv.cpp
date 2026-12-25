#include "costar/csv.hpp"

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <fstream>
#include <stdexcept>

#include "costar/os.hpp"

namespace costar {

namespace {

std::string trimmed(const std::string& text) {
  const size_t first = text.find_first_not_of(" \t\r");
  return first == std::string::npos ? "" : text.substr(first, text.find_last_not_of(" \t\r") - first + 1);
}

// Empty: the last field's quotes don't end.
std::vector<std::string> split(const std::string& line) {
  std::vector<std::string> fields;
  size_t at = 0;
  for (;;) {
    std::string field;
    const size_t start = std::min(line.find_first_not_of(" \t", at), line.size());
    if (start < line.size() && line[start] == '"') {
      at = start + 1;
      while (at < line.size() && (line[at] != '"' || (at + 1 < line.size() && line[at + 1] == '"'))) {
        at += line[at] == '"' ? 1 : 0;  // two of them are one
        field += line[at++];
      }
      if (at == line.size()) return {};
      at = std::min(line.find(',', at), line.size());
    } else {
      at = std::min(line.find(',', at), line.size());
      field = trimmed(line.substr(start, std::max(at, start) - start));
    }
    fields.push_back(std::move(field));
    if (at == line.size()) return fields;
    ++at;
  }
}

}  // namespace

CsvFile::CsvFile(const std::filesystem::path& file) : name_(file.string()) {
  std::ifstream in(file, std::ios::binary);
  if (!in || !std::filesystem::is_regular_file(file)) throw std::runtime_error("cannot read " + name_);
  std::string text;
  for (size_t line = 1; std::getline(in, text); ++line) {
    if (line == 1 && text.starts_with("\xEF\xBB\xBF")) text.erase(0, 3);  // a byte order mark
    if (trimmed(text).empty()) continue;
    Row row{split(text), line};
    if (row.fields.empty()) fail(row, "a quoted field doesn't end on its line");
    if (header_.empty()) {
      header_ = std::move(row.fields);
      continue;
    }
    if (row.fields.size() > header_.size()) {
      fail(row, std::to_string(row.fields.size()) + " fields, and the header has " + std::to_string(header_.size()));
    }
    row.fields.resize(header_.size());
    rows_.push_back(std::move(row));
  }
  if (header_.empty()) throw std::runtime_error(name_ + " is empty: it needs a header");
}

size_t CsvFile::column(std::string_view name) const {
  const auto found = std::ranges::find(header_, name);
  if (found != header_.end()) return static_cast<size_t>(found - header_.begin());
  std::string all;
  for (const std::string& each : header_) all += (all.empty() ? "" : ", ") + each;
  throw std::runtime_error(name_ + " has no column '" + std::string(name) + "' (it has " + all + ")");
}

double CsvFile::number(const Row& row, size_t column) const {
  const std::string& text = row.fields[column];
  const char* const end = text.data() + text.size();
  if (text.starts_with("0x") || text.starts_with("0X")) {
    uint64_t value = 0;
    const auto [stop, error] = std::from_chars(text.data() + 2, end, value, 16);
    if (error == std::errc() && stop == end) return static_cast<double>(value);
  } else {
    double value = 0;
    const auto [stop, error] = os::read_number(text.data() + (text.starts_with('+') ? 1 : 0), end, value);
    if (error == std::errc() && stop == end) return value;
  }
  fail(row, "'" + text + "' in column '" + header_[column] + "' is not a number");
}

void CsvFile::fail(const Row& row, const std::string& what) const {
  throw std::runtime_error(name_ + ":" + std::to_string(row.line) + ": " + what);
}

}  // namespace costar

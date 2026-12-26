#pragma once

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace costar {

// The bytes of a shared library's file, for image_symbols_<os>.cpp.  Reading
// beyond its end throws.
class ObjectFile {
 public:
  explicit ObjectFile(const std::filesystem::path& path) : name_(path.string()) {
    std::ifstream in(path, std::ios::binary);
    bytes_.assign(std::istreambuf_iterator<char>(in), {});
  }

  template <class T>
  T at(uint64_t offset) const {
    static_assert(std::is_trivially_copyable_v<T>);
    T value;
    std::memcpy(&value, part(offset, sizeof value).data(), sizeof value);
    return value;
  }
  std::string_view part(uint64_t offset, uint64_t size) const {
    if (offset > bytes_.size() || size > bytes_.size() - offset) throw std::runtime_error(name_ + ": malformed file");
    return {bytes_.data() + offset, static_cast<size_t>(size)};
  }

 private:
  std::string name_;
  std::vector<char> bytes_;
};

// The text at `offset` in a table of zero-terminated ones; empty: outside it.
inline std::string_view text_in(std::string_view table, uint64_t offset) {
  if (offset >= table.size()) return {};
  const std::string_view rest = table.substr(static_cast<size_t>(offset));
  return rest.substr(0, rest.find('\0'));
}

}  // namespace costar

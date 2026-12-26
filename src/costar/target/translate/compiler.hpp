#pragma once

#include <atomic>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace costar::target::translate {

// The headers that generated code includes, as they were when costar was
// built (embed.cmake).
struct Header {
  std::string_view path, text;
};
std::span<const Header> embedded_headers();
// Of them, and of the translator's own source.
std::string_view translator_digest();

// The host's C++ compiler: $COSTAR_CXX, which may have arguments, else c++,
// g++ or clang++.
class Compiler {
 public:
  // nullopt: there is none.
  static std::optional<Compiler> find();

  // What the code it makes depends on: itself and its options.
  std::string digest() const;
  const std::string& name() const { return command_[0]; }

  // Compiles `files` to one shared library, `jobs` at a time, in `directory`,
  // where an earlier attempt may have left some of the work.  nullopt: `stop`
  // was set.  Throws std::runtime_error with what the compiler said.
  std::optional<std::filesystem::path> compile(const std::vector<std::string>& files,
                                               const std::filesystem::path& directory, unsigned jobs,
                                               const std::atomic<bool>& stop) const;

 private:
  explicit Compiler(std::vector<std::string> command) : command_(std::move(command)) {}

  std::vector<std::string> command_;  // the program's path and its first arguments
};

}  // namespace costar::target::translate

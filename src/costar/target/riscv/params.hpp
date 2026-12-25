#pragma once

#include <format>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "costar/target/board.hpp"

namespace costar::target::riscv {

// Reads a part's parameters, each with its default.  finish() rejects those
// that no one asked for, so a misspelt one doesn't go unnoticed.
class ParamReader {
 public:
  ParamReader(const Params& params, std::string owner) : params_(params), owner_(std::move(owner)) {}

  // A parameter read elsewhere.
  void known(std::string_view name) { known_.push_back(name); }

  template <class T>
  T get(std::string_view name, T otherwise) {
    known(name);
    const auto it = params_.find(name);
    if (it == params_.end()) return otherwise;
    if (const T* value = std::get_if<T>(&it->second)) return *value;
    throw std::invalid_argument(std::format("{}: parameter {} has the wrong type", owner_, name));
  }
  uint32_t number(std::string_view name, uint32_t otherwise) {
    const int64_t value = get<int64_t>(name, otherwise);
    if (value < 0 || value > UINT32_MAX) {
      throw std::invalid_argument(std::format("{}: parameter {} is out of range", owner_, name));
    }
    return static_cast<uint32_t>(value);
  }

  void finish() const {
    for (const auto& [name, value] : params_) {
      bool known = false;
      for (const std::string_view one : known_) known = known || one == name;
      if (!known) throw std::invalid_argument(std::format("{}: there is no parameter {}", owner_, name));
    }
  }

 private:
  const Params& params_;
  std::string owner_;
  std::vector<std::string_view> known_;
};

}  // namespace costar::target::riscv

#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "costar/target/bus.hpp"
#include "costar/target/core.hpp"
#include "costar/target/peripheral.hpp"

namespace costar::target {

using Param = std::variant<int64_t, double, bool, std::string>;
using Params = std::map<std::string, Param, std::less<>>;

struct CoreSpec {
  std::string type;             // "cortex-m4", "rv32imac", ...: a name in Catalog::cores
  uint64_t hz = 16'000'000;     // at reset
  unsigned irq_lines = 240;     // external interrupt lines
  Params params = {};           // what else the core type takes (fpu, mpu_regions, priority_bits, ...)
};

struct MemorySpec {
  std::string name;
  uint32_t base;
  uint32_t size;
  bool writable = true;     // false: flash or ROM
  bool persistent = false;  // keeps its contents when the machine loses power
};

// `size` bytes from `target` are also seen at `base`.
struct AliasSpec {
  uint32_t base;
  uint32_t target;
  uint32_t size;
};

struct PeripheralSpec {
  std::string type;  // a name in Catalog::peripherals
  std::string name;  // unique on the board: "usart2"
  uint32_t base;
  uint32_t size;
  std::vector<unsigned> irqs = {};  // interrupt lines, in the order the type documents
  Params params = {};
};

// Everything needed to build a chip and its board.  Plain data: read from a
// board file, or generated.
struct BoardSpec {
  std::string name;
  CoreSpec core;
  std::vector<MemorySpec> memories;
  std::vector<AliasSpec> aliases = {};
  std::vector<PeripheralSpec> peripherals = {};
  // Different for each machine of a world, so that two of the same board aren't
  // the same device: not from the board file.
  uint64_t serial = 0;
};

using CoreFactory = std::function<std::unique_ptr<Core>(Chip&, Bus&, const CoreSpec&)>;
using PeripheralFactory = std::function<std::unique_ptr<Peripheral>(Chip&, const PeripheralSpec&)>;
using CoreTypes = std::map<std::string, CoreFactory, std::less<>>;
using PeripheralTypes = std::map<std::string, PeripheralFactory, std::less<>>;

// What boards can be built from.
struct Catalog {
  CoreTypes cores;
  PeripheralTypes peripherals;
};

// Every core and peripheral type costar has (catalog.cpp).
const Catalog& catalog();

}  // namespace costar::target

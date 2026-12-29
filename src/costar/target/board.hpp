#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "costar/target/bus.hpp"
#include "costar/target/core.hpp"
#include "costar/target/peripheral.hpp"
#include "costar/target/svd.hpp"

namespace costar::target {

using Param = std::variant<int64_t, double, bool, std::string>;
using Params = std::map<std::string, Param, std::less<>>;

struct CoreSpec {
  std::string type;             // "cortex-m4", "rv32imac", ...: a name in Catalog::cores
  uint64_t hz = 16'000'000;     // at reset
  unsigned irq_lines = 240;     // external interrupt lines
  Params params = {};           // what else the core type takes (fpu, mpu_regions, priority_bits, ...)
  std::string name = {};        // on a board with several
  bool held_in_reset = false;   // until a peripheral lets it start
};

// Which of a board's cores something concerns: their numbers, in board order.
// Empty: all of them.
using CoreList = std::vector<unsigned>;

struct MemorySpec {
  std::string name;
  uint32_t base;
  uint32_t size;
  bool writable = true;     // false: flash or ROM
  bool persistent = false;  // keeps its contents when the machine loses power
  CoreList cores = {};      // that see it
  uint8_t erased = 0xFF;    // what read-only memory holds where the firmware put nothing
};

// `size` bytes from `target` are also seen at `base`.
struct AliasSpec {
  uint32_t base;
  uint32_t target;
  uint32_t size;
  CoreList cores = {};  // that see it
};

// A register of a "stub" peripheral (stub.hpp).
struct StubRegister {
  std::string name;
  uint32_t offset;
  uint32_t value = 0;               // at reset
  uint32_t writable = UINT32_MAX;   // the bits that keep what is written
  // These bits change by themselves: with the read after `after_reads` others, or
  // `after` ns, counted from reset, or from the last write to register `after_write`.
  uint32_t set = 0, clear = 0;
  uint64_t after_reads = 0;
  Time after = 0;
  std::string after_write = {};
};

struct PeripheralSpec {
  std::string type;  // a name in Catalog::peripherals
  std::string name;  // unique on the board: "usart2"
  uint32_t base;
  uint32_t size;
  std::vector<unsigned> irqs = {};  // interrupt lines, in the order the type documents
  Params params = {};
  CoreList cores = {};      // that see it
  CoreList irq_cores = {};  // that get its interrupts; empty: those that see it
  std::vector<StubRegister> registers = {};  // "stub" only
};

// What happens when firmware uses a peripheral that no model covers.
enum class Unmodelled {
  Stop,  // the machine stops, or the core has a bus error
  Warn,  // it goes on, with a warning: registers read as they were written
  Svd,   // the same, for registers that the SVD file has
};

// "stop", "warn" or "svd"
std::optional<Unmodelled> parse_unmodelled(std::string_view name);

// Everything needed to build a chip and its board.  Plain data: read from a
// board file, or generated.
struct BoardSpec {
  std::string name;
  CoreSpec core;  // the first, or only one
  std::vector<CoreSpec> other_cores = {};
  std::vector<MemorySpec> memories = {};
  std::vector<AliasSpec> aliases = {};
  std::vector<PeripheralSpec> peripherals = {};
  // The registers of the chip, for their names and reset values (svd.hpp).
  // nullptr: unknown.
  std::shared_ptr<const Svd> svd = {};
  Unmodelled unmodelled = Unmodelled::Stop;
  // Different for each machine of a world, so that two of the same board aren't
  // the same device: not from the board file.
  uint64_t serial = 0;
  // How far one core may run ahead of another, in ns; 1: not at all.  See System.
  Time quantum = 1;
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

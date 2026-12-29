#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "costar/part_script.hpp"

namespace costar {

// A kind of part on an I2C or SPI bus, described in a file: its registers, what
// they hold, and how it behaves.  Its scripts are read once, for every part of
// this kind.
//
// The file (parts/*.toml has examples, and ARCHITECTURE.md every key):
//
//   name = "TMP112"
//   [i2c]                      # and/or [spi]: how a register is addressed
//   address = 0x48
//   [quantity.temperature]     # what it measures: register 0 of the part's
//   register = 0               # `device`, in thousandths
//   per_unit = 1000
//   [variable] / [value] / [timer.<name>] / [fifo.<name>]
//   [register.config]
//   address = 1
//   bytes = 2
//   reset = 0x60A0
//   writable = 0x9FD0
//   fields = { shutdown = 8, rate = "7:6" }
//   on_write = ["if written & 0x8000: start(conversion, 26000)"]
//   [pin.alert]
//   level = "..."
class PartType final : public ScriptNames {
 public:
  // In the numbers that scripts know names by.
  struct Name {
    enum class Kind { Quantity, Variable, Register, Field, Value, Pointer, Written, Previous } kind;
    std::string text;
    size_t index;        // of the quantity, variable, register or value
    unsigned shift = 0;  // a field's place
    uint64_t mask = 0;
    bool real = false;
    bool writable = false;
  };
  struct Quantity {
    std::string name;
    uint32_t reg;       // of the part's device
    double per_unit;    // what the register counts for one unit
    double initial;     // in units, until the register is first set
  };
  struct Variable {
    std::string name;
    costar::Value initial;
  };
  struct Computed {
    std::string name;
    Expression value;
  };
  struct Register {
    std::string name;
    std::vector<uint32_t> addresses = {};  // that it answers; a kept one has one
    uint32_t bytes = 1;
    bool little_endian = false;
    bool kept = true;       // it keeps what is written to it, in the part's device
    uint32_t reset = 0;
    uint64_t writable = 0;  // by the bus
    std::optional<Expression> value = {};  // what it reads as, if not what it keeps
    std::optional<Expression> ready = {};  // an I2C read of it is NACKed while this is 0
    std::optional<Expression> next = {};   // the address after it
    Script on_select = {}, on_read = {}, on_write = {};
  };
  struct Timer {
    std::string name;
    Script run;
  };
  struct Fifo {
    std::string name;
    size_t values;  // in an entry
    size_t depth;
    bool keeps_oldest;  // when full: otherwise the oldest entry makes room
  };
  struct Output {
    std::string name;
    uint32_t reg;  // of the part's device
    double per_unit;
    Expression value;
  };
  struct Pin {
    std::string name;
    Expression level;
  };
  // How the part is addressed on one kind of bus.
  struct Bus {
    std::optional<uint8_t> address = {};  // I2C: unless the scenario says otherwise
    uint32_t address_bytes = 1;           // of a register's
    uint32_t address_mask = 0xFF;         // the bits of these that are the address
    uint32_t read_bit = 0;                // SPI: set to read
    uint32_t increment_bit = 0;           // set to go on to the next register
    std::optional<Expression> increment = {};  // or whether it does; neither: it does
  };

  std::string name;
  std::string source;  // the file's text: all that the part is
  std::vector<Quantity> quantities;
  std::vector<Variable> variables;
  std::vector<Register> registers;
  std::vector<Computed> values;
  std::vector<Timer> timers;
  std::vector<Fifo> fifos;
  std::vector<Output> outputs;
  std::vector<Pin> pins;
  std::vector<Name> names;
  std::optional<Bus> i2c, spi;
  Script on_reset, on_stop;

  // nullptr: nothing is there.
  const Register* register_at(uint32_t address) const;
  std::optional<size_t> find_quantity(std::string_view name) const;
  std::optional<size_t> find_pin(std::string_view name) const;

  // ── ScriptNames ─────────────────────────────────────────────────────
  std::optional<ScriptNames::Name> find_value(std::string_view name) const override;
  std::optional<int> find_timer(std::string_view name) const override;
  std::optional<int> find_fifo(std::string_view name) const override;
  size_t fifo_width(int fifo) const override { return fifos[static_cast<size_t>(fifo)].values; }
};

// A part's registers in its device: register n is at this plus n.
inline constexpr uint32_t kPartRegisters = 0x100;

// Throws std::runtime_error, with the line of the file, if it can't be read.
std::shared_ptr<const PartType> load_part(const std::filesystem::path& file);
// The same, of its text; `file` is for messages.
std::shared_ptr<const PartType> parse_part(std::string_view text, const std::string& file);

// The file of the part called `name`, as target::find_board() finds boards: in
// `dirs`, or one that costar ships.  Throws if there is none.
std::filesystem::path find_part(std::string_view name, std::span<const std::filesystem::path> dirs);

}  // namespace costar

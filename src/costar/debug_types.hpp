#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace costar {

// A C or C++ type of a firmware's.
struct DataType {
  enum class Kind { Unknown, Signed, Unsigned, Float, Boolean, Character, Enum, Pointer, Struct, Union, Array, Alias };
  struct Field {
    std::string name;  // "": an unnamed struct or union, or a base class
    uint64_t offset;   // in bytes
    const DataType* type;
    unsigned bit_offset = 0, bit_size = 0;  // of a bit field, from the lowest bit at `offset`; size 0: it is none
  };

  Kind kind = Kind::Unknown;
  std::string name = {};  // "uint32_t", "struct settings", "char *"
  uint64_t size = 0;
  std::vector<Field> fields = {};                            // Struct, Union
  std::vector<std::pair<std::string, int64_t>> values = {};  // Enum
  bool is_signed = false;                                    // Enum: its values can be negative
  const DataType* element = nullptr;  // Array; Pointer (nullptr: void); Alias: what it stands for
  uint64_t count = 0;                 // Array: 0 if its declaration has no length

  // What a chain of typedefs and qualifiers stands for.
  const DataType& real() const { return kind == Kind::Alias && element != nullptr ? element->real() : *this; }
};

// A type and those it is made of, each once, for others to read: the type
// itself first.  Aliases are gone, but for their names; what a pointer points to
// is left out.
struct FlatType {
  struct Field {
    std::string name;
    uint64_t offset = 0;
    uint32_t type = 0;  // its place in the list
    uint32_t bit_offset = 0, bit_size = 0;
  };
  DataType::Kind kind = DataType::Kind::Unknown;
  std::string name = {};
  uint64_t size = 0;
  bool is_signed = false;
  std::vector<Field> fields = {};
  std::vector<std::pair<std::string, int64_t>> values = {};
  uint32_t element = 0;  // Array
  uint64_t count = 0;    // Array
};
std::vector<FlatType> flatten(const DataType& type);

// The types of a firmware's variables, from its ELF file's debug information
// (DWARF 2 to 5, as compilers write it with -g): for target binaries and for
// images built for the host, on Linux.
class DebugTypes {
 public:
  struct Variable {
    std::string name;
    std::string file;  // the source file that defines it, as its compiler was given it
    uint64_t address;  // as linked
    const DataType* type;
  };

  struct Function {
    std::string name;
    const DataType* result;  // nullptr: void
    struct Parameter {
      std::string name;
      const DataType* type;  // nullptr: unknown
    };
    std::vector<Parameter> parameters;
    bool variadic = false;  // it takes more than those
  };

  // Throws std::runtime_error naming the file if its debug information is
  // malformed.  Without any, there are no variables.
  explicit DebugTypes(const std::filesystem::path& file);
  ~DebugTypes();
  DebugTypes(const DebugTypes&) = delete;
  DebugTypes& operator=(const DebugTypes&) = delete;

  // A global or static variable, by its name.  Where several have it, "file.c:name"
  // tells which.  nullopt: there is none; throws std::invalid_argument if there
  // are several.
  std::optional<Variable> variable(std::string_view name) const;
  // The function whose code starts at `address`, as it was declared: a compiler
  // that makes its own version of it (.isra, .constprop) may pass it less.
  std::optional<Function> function(uint64_t address) const;
  bool empty() const;

 private:
  class Reader;
  std::unique_ptr<Reader> reader_;
};

// Follows an expression such as "settings.offsets[1].x" or "current->mode" from a
// variable to a part of it.
struct DataPlace {
  std::string variable;  // the name it starts with, "file.c:" included
  struct Step {
    enum class Kind { Field, Index, Dereference };
    Kind kind;
    std::string name = {};  // Field
    uint64_t index = 0;     // Index
  };
  std::vector<Step> steps;
};
// Throws std::invalid_argument if `expression` isn't one.  "a->b" is a
// Dereference and a Field.
DataPlace parse_place(std::string_view expression);

// The field `name` of a struct or union, also within its unnamed ones.
std::optional<DataType::Field> find_field(const DataType& type, std::string_view name);

}  // namespace costar

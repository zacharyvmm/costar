#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace costar {

// The expressions and statements in part files (part_file.hpp).
//
// An expression is C's, over 64-bit integers and real numbers (IEEE doubles, so
// the same everywhere), with these differences: `/` always divides as real
// numbers (div(a, b) as integers), and bits and shifts are for integers only.
// Its type is known when the file is read, so a mistake is an error then.
//
//   clamp(round(temperature / 0.0625), -2048, 2047) << 4
//   status.ready && !config.disabled ? 1 : 0
//
// Statements change what a part keeps:
//
//   config.busy = 1               a register, a field of one, or a variable
//   if written & 0x80: reset()
//   start(conversion, 26000)      a timer, in microseconds; stop(conversion)
//   push(samples, x, y, z)        a FIFO; pop(samples), clear(samples)

struct Value {
  bool real = false;
  int64_t integer = 0;
  double number = 0;

  static Value of(int64_t value) { return {false, value, 0}; }
  static Value of(double value) { return {true, 0, value}; }
  double as_real() const { return real ? number : static_cast<double>(integer); }
  bool truth() const { return real ? number != 0 : integer != 0; }
};

// What the names in a part's scripts mean: the part (part_model.cpp).  Names are
// looked up once, when the file is read, and are numbers from then on.
class ScriptNames {
 public:
  struct Name {
    int index;
    bool real;      // its type
    bool writable;  // by statements
  };
  virtual ~ScriptNames() = default;
  virtual std::optional<Name> find_value(std::string_view name) const = 0;
  // Of a timer or FIFO; for a FIFO, how many values an entry has.
  virtual std::optional<int> find_timer(std::string_view name) const = 0;
  virtual std::optional<int> find_fifo(std::string_view name) const = 0;
  virtual size_t fifo_width(int fifo) const = 0;
};

// What a script sees and does while it runs.
class ScriptMachine {
 public:
  virtual ~ScriptMachine() = default;
  virtual Value get(int name) const = 0;
  virtual void set(int name, Value value) = 0;
  virtual int64_t time_us() const = 0;
  virtual void start_timer(int timer, double microseconds) = 0;
  virtual void stop_timer(int timer) = 0;
  virtual bool timer_runs(int timer) const = 0;
  virtual int64_t fifo_count(int fifo) const = 0;
  // Of its oldest entry; 0 if it is empty.
  virtual int64_t fifo_front(int fifo, size_t value) const = 0;
  virtual void fifo_push(int fifo, std::vector<int64_t> entry) = 0;
  virtual void fifo_pop(int fifo) = 0;
  virtual void fifo_clear(int fifo) = 0;
  virtual void reset() = 0;
};

class Expression {
 public:
  // Throws std::runtime_error saying what is wrong with `text`, and where.
  Expression(std::string_view text, const ScriptNames& names);
  Value evaluate(const ScriptMachine& machine) const { return run_(machine); }
  bool real() const { return real_; }

  using Run = std::function<Value(const ScriptMachine&)>;

 private:
  Run run_;
  bool real_ = false;
};

class Script {
 public:
  Script() = default;
  // One statement per line of `lines`.
  Script(const std::vector<std::string>& lines, const ScriptNames& names);
  void run(ScriptMachine& machine) const;
  bool empty() const { return statements_.empty(); }

  using Statement = std::function<void(ScriptMachine&)>;

 private:
  std::vector<Statement> statements_;
};

// Dates, for real-time clocks: seconds since 2000-01-01 00:00:00, without leap
// seconds.
int64_t seconds_of(int64_t year, int64_t month, int64_t day, int64_t hour, int64_t minute, int64_t second);

}  // namespace costar

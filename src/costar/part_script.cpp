#include "costar/part_script.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

#include "costar/os.hpp"

namespace costar {

namespace {

using Run = Expression::Run;

struct Typed {
  Run run;
  bool real;
};

// ── Arithmetic ────────────────────────────────────────────────────────

// Integers wrap around, as registers do: no value of a part's is undefined.
int64_t wrap(uint64_t value) { return static_cast<int64_t>(value); }

int64_t to_integer(double value) {
  if (std::isnan(value)) return 0;
  constexpr double kLimit = 9.2233720368547748e18;  // 2^63 and a little less
  return static_cast<int64_t>(std::clamp(value, -kLimit, kLimit));
}

// Halves away from zero, whatever the host's rounding mode.
int64_t round_half_away(double value) {
  const double whole = std::trunc(value);
  const double rest = value - whole;
  return to_integer(rest >= 0.5 ? whole + 1 : rest <= -0.5 ? whole - 1 : whole);
}

int64_t divide(int64_t a, int64_t b) {
  if (b == 0) return 0;  // a part's registers can hold anything, so no expression fails
  if (b == -1) return wrap(-static_cast<uint64_t>(a));
  return a / b;
}
int64_t remainder(int64_t a, int64_t b) { return b == 0 || b == -1 ? 0 : a % b; }

int64_t to_bcd(int64_t value) {
  int64_t out = 0;
  for (unsigned shift = 0; value > 0 && shift < 64; shift += 4, value /= 10) out |= (value % 10) << shift;
  return out;
}
int64_t from_bcd(int64_t bcd) {
  int64_t out = 0;
  for (int shift = 60; shift >= 0; shift -= 4) out = out * 10 + (bcd >> shift & 0xF);
  return out;
}

// Of the lowest `bytes` bytes of `value`, the highest first, bits likewise.
int64_t crc8(int64_t value, int64_t bytes, int64_t polynomial, int64_t start) {
  auto crc = static_cast<uint8_t>(start);
  for (int64_t i = std::min<int64_t>(bytes, 8); i-- > 0;) {
    crc ^= static_cast<uint8_t>(static_cast<uint64_t>(value) >> 8 * i);
    for (int bit = 0; bit < 8; ++bit) crc = static_cast<uint8_t>((crc & 0x80) != 0 ? crc << 1 ^ polynomial : crc << 1);
  }
  return crc;
}

// ── Dates ─────────────────────────────────────────────────────────────

constexpr int64_t kDay = 24 * 60 * 60;
constexpr int64_t kLastYear = 1'000'000;  // a script's numbers can be anything, and this is far enough

bool is_leap(int64_t year) { return (year % 4 == 0 && year % 100 != 0) || year % 400 == 0; }
int64_t days_in(int64_t year, int64_t month) {
  constexpr int kDays[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  return month == 2 && is_leap(year) ? 29 : kDays[std::clamp<int64_t>(month, 1, 12) - 1];
}
// The days from 2000-01-01 to the first of a year.
int64_t days_before(int64_t year) {
  const int64_t before = year - 1;
  return 365 * (year - 2000) + (before / 4 - 1999 / 4) - (before / 100 - 1999 / 100) + (before / 400 - 1999 / 400);
}

struct Date {
  int64_t year, month, day;
};
Date date_of(int64_t seconds) {
  int64_t days = std::clamp<int64_t>(seconds, 0, (kLastYear - 2000) * 365 * kDay) / kDay;
  Date date{2000 + days / 366, 1, 1};
  while (days_before(date.year + 1) <= days) ++date.year;
  days -= days_before(date.year);
  while (days >= days_in(date.year, date.month)) days -= days_in(date.year, date.month++);
  date.day = days + 1;
  return date;
}

// ── Functions ─────────────────────────────────────────────────────────

struct Function {
  size_t arguments;
  std::function<int64_t(const std::vector<int64_t>&)> apply;
};

// Of integers.
const std::map<std::string, Function, std::less<>>& integer_functions() {
  using A = const std::vector<int64_t>&;
  static const std::map<std::string, Function, std::less<>> functions{
      {"div", {2, [](A a) { return divide(a[0], a[1]); }}},
      {"bcd", {1, [](A a) { return to_bcd(a[0]); }}},
      {"unbcd", {1, [](A a) { return from_bcd(a[0]); }}},
      {"crc8", {4, [](A a) { return crc8(a[0], a[1], a[2], a[3]); }}},
      {"bits", {3, [](A a) { return a[2] >= 64 ? a[0] >> (a[1] & 63) : a[0] >> (a[1] & 63) & wrap((uint64_t{1} << (a[2] & 63)) - 1); }}},
      {"signed", {2, [](A a) {
         const int unused = 64 - static_cast<int>(std::clamp<int64_t>(a[1], 1, 64));
         return wrap(static_cast<uint64_t>(a[0]) << unused) >> unused;
       }}},
      {"date", {6, [](A a) { return seconds_of(a[0], a[1], a[2], a[3], a[4], a[5]); }}},
      {"year", {1, [](A a) { return date_of(a[0]).year; }}},
      {"month", {1, [](A a) { return date_of(a[0]).month; }}},
      {"day", {1, [](A a) { return date_of(a[0]).day; }}},
      // 1 is Monday: 2000-01-01 was a Saturday.
      {"weekday", {1, [](A a) { return (a[0] / kDay + 5) % 7 + 1; }}},
      {"hour", {1, [](A a) { return a[0] % kDay / 3600; }}},
      {"minute", {1, [](A a) { return a[0] / 60 % 60; }}},
      {"second", {1, [](A a) { return a[0] % 60; }}},
  };
  return functions;
}

// ── Reading ───────────────────────────────────────────────────────────

// Names may have dots within: "config.mode".
bool starts_name(char c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_'; }
bool in_name(char c) { return starts_name(c) || (c >= '0' && c <= '9') || c == '.'; }

class Reader {
 public:
  Reader(std::string_view text, const ScriptNames& names) : text_(text), names_(names) { skip_space(); }

  [[noreturn]] void fail(const std::string& what) const {
    throw std::runtime_error(std::format("'{}', at character {}: {}", text_, at_ + 1, what));
  }

  bool done() const { return at_ == text_.size(); }
  void expect_end() const {
    if (!done()) fail("unexpected text");
  }
  bool take(std::string_view token) {
    if (!text_.substr(at_).starts_with(token)) return false;
    at_ += token.size();
    skip_space();
    return true;
  }
  void expect(std::string_view token) {
    if (!take(token)) fail("expected '" + std::string(token) + "'");
  }
  std::string name() {
    if (done() || !starts_name(text_[at_])) fail("expected a name");
    const size_t start = at_;
    while (at_ < text_.size() && in_name(text_[at_])) ++at_;
    const std::string found(text_.substr(start, at_ - start));
    skip_space();
    return found;
  }
  size_t place() const { return at_; }
  void go_to(size_t place) { at_ = place; }

  // From the loosest binding to the tightest, as in C.
  Typed expression() {
    const Nesting nesting(*this);
    Typed condition = binary(0);
    if (!take("?")) return condition;
    Typed yes = expression();
    expect(":");
    Typed no = expression();
    const bool real = yes.real || no.real;
    return {[condition = condition.run, yes = as(yes, real), no = as(no, real)](const ScriptMachine& m) {
              return condition(m).truth() ? yes(m) : no(m);
            },
            real};
  }

  Run integer(const std::string& what) {
    const size_t start = at_;
    Typed typed = expression();
    if (typed.real) {
      at_ = start;
      fail(what + " must be an integer: use round(), floor() or ceil()");
    }
    return typed.run;
  }

  int timer() { return listed(name(), "timer", &ScriptNames::find_timer); }
  int fifo() { return listed(name(), "FIFO", &ScriptNames::find_fifo); }
  const ScriptNames& names() const { return names_; }

  static Run as(const Typed& typed, bool real) {
    if (typed.real || !real) return typed.run;
    return [run = typed.run](const ScriptMachine& m) { return Value::of(run(m).as_real()); };
  }

 private:
  // Expressions within expressions take stack.
  struct Nesting {
    explicit Nesting(Reader& reader) : in(reader) {
      constexpr unsigned kDeepest = 200;
      if (++in.depth_ > kDeepest) in.fail("this is nested too deeply");
    }
    ~Nesting() { --in.depth_; }
    Reader& in;
  };

  void skip_space() {
    while (at_ < text_.size() && (text_[at_] == ' ' || text_[at_] == '\t')) ++at_;
  }

  int listed(const std::string& name, const char* kind, std::optional<int> (ScriptNames::*find)(std::string_view) const) {
    const std::optional<int> index = (names_.*find)(name);
    if (!index) fail(std::string("the part has no ") + kind + " '" + name + "'");
    return *index;
  }

  using Integers = int64_t (*)(int64_t, int64_t);
  using Reals = Value (*)(double, double);
  struct Operator {
    const char* token;
    Integers integers;  // nullptr: real numbers only
    Reals reals;        // nullptr: integers only
    const char* not_before = "";  // a character that makes it another operator
  };

  static const std::vector<std::vector<Operator>>& levels() {
    static const std::vector<std::vector<Operator>> operators{
        {{"||", nullptr, nullptr}},
        {{"&&", nullptr, nullptr}},
        {{"|", [](int64_t a, int64_t b) { return a | b; }, nullptr, "|"}},
        {{"^", [](int64_t a, int64_t b) { return a ^ b; }, nullptr}},
        {{"&", [](int64_t a, int64_t b) { return a & b; }, nullptr, "&"}},
        {{"==", [](int64_t a, int64_t b) { return int64_t{a == b}; }, [](double a, double b) { return Value::of(int64_t{a == b}); }},
         {"!=", [](int64_t a, int64_t b) { return int64_t{a != b}; }, [](double a, double b) { return Value::of(int64_t{a != b}); }}},
        {{"<=", [](int64_t a, int64_t b) { return int64_t{a <= b}; }, [](double a, double b) { return Value::of(int64_t{a <= b}); }},
         {">=", [](int64_t a, int64_t b) { return int64_t{a >= b}; }, [](double a, double b) { return Value::of(int64_t{a >= b}); }},
         {"<", [](int64_t a, int64_t b) { return int64_t{a < b}; }, [](double a, double b) { return Value::of(int64_t{a < b}); }, "<"},
         {">", [](int64_t a, int64_t b) { return int64_t{a > b}; }, [](double a, double b) { return Value::of(int64_t{a > b}); }, ">"}},
        {{"<<", [](int64_t a, int64_t b) { return b < 0 || b > 63 ? 0 : wrap(static_cast<uint64_t>(a) << b); }, nullptr},
         {">>", [](int64_t a, int64_t b) { return a >> std::clamp<int64_t>(b, 0, 63); }, nullptr}},
        {{"+", [](int64_t a, int64_t b) { return wrap(static_cast<uint64_t>(a) + static_cast<uint64_t>(b)); },
          [](double a, double b) { return Value::of(a + b); }},
         {"-", [](int64_t a, int64_t b) { return wrap(static_cast<uint64_t>(a) - static_cast<uint64_t>(b)); },
          [](double a, double b) { return Value::of(a - b); }}},
        {{"*", [](int64_t a, int64_t b) { return wrap(static_cast<uint64_t>(a) * static_cast<uint64_t>(b)); },
          [](double a, double b) { return Value::of(a * b); }},
         {"/", nullptr, [](double a, double b) { return Value::of(b == 0 ? 0 : a / b); }},
         {"%", &remainder, nullptr}},
    };
    return operators;
  }

  const Operator* take_operator(size_t level) {
    for (const Operator& op : levels()[level]) {
      const std::string_view token = op.token;
      if (!text_.substr(at_).starts_with(token)) continue;
      const size_t next = at_ + token.size();
      if (next < text_.size() && std::string_view(op.not_before).find(text_[next]) != std::string_view::npos) continue;
      at_ = next;
      skip_space();
      return &op;
    }
    return nullptr;
  }

  Typed binary(size_t level) {
    if (level == levels().size()) return unary();
    Typed left = binary(level + 1);
    for (;;) {
      const size_t start = at_;
      const Operator* op = take_operator(level);
      if (op == nullptr) return left;
      Typed right = binary(level + 1);
      const std::string_view token = op->token;
      if (level < 2) {  // || and &&, which look at the right side only if they need it
        left = {[a = left.run, b = right.run, either = level == 0](const ScriptMachine& m) {
                  const bool first = a(m).truth();
                  return Value::of(int64_t{first == either ? first : b(m).truth()});
                },
                false};
        continue;
      }
      const bool reals = left.real || right.real || op->integers == nullptr;
      if (reals && op->reals == nullptr) {
        at_ = start;
        fail(std::string(token) + " is for integers: use round(), floor() or ceil()");
      }
      const bool compares = level == 5 || level == 6;
      if (reals) {
        left = {[a = left.run, b = right.run, apply = op->reals](const ScriptMachine& m) {
                  return apply(a(m).as_real(), b(m).as_real());
                },
                !compares};
      } else {
        left = {[a = left.run, b = right.run, apply = op->integers](const ScriptMachine& m) {
                  return Value::of(apply(a(m).integer, b(m).integer));
                },
                false};
      }
    }
  }

  Typed unary() {
    const Nesting nesting(*this);
    if (take("-")) {
      Typed operand = unary();
      if (operand.real) return {[a = operand.run](const ScriptMachine& m) { return Value::of(-a(m).number); }, true};
      return {[a = operand.run](const ScriptMachine& m) { return Value::of(wrap(-static_cast<uint64_t>(a(m).integer))); }, false};
    }
    if (take("!")) {
      return {[a = unary().run](const ScriptMachine& m) { return Value::of(int64_t{!a(m).truth()}); }, false};
    }
    if (take("~")) {
      const size_t start = at_;
      Typed operand = unary();
      if (operand.real) {
        at_ = start;
        fail("~ is for integers");
      }
      return {[a = operand.run](const ScriptMachine& m) { return Value::of(~a(m).integer); }, false};
    }
    if (take("(")) {
      Typed inner = expression();
      expect(")");
      return inner;
    }
    if (done()) fail("expected a value");
    if (text_[at_] >= '0' && text_[at_] <= '9') return number();
    const size_t start = at_;
    const std::string word = name();
    if (take("(")) return call(word, start);
    if (word == "true" || word == "false") return constant(Value::of(int64_t{word == "true"}));
    const std::optional<ScriptNames::Name> found = names_.find_value(word);
    if (!found) {
      at_ = start;
      fail("nothing here is called '" + word + "'");
    }
    return {[index = found->index](const ScriptMachine& m) { return m.get(index); }, found->real};
  }

  static Typed constant(Value value) {
    return {[value](const ScriptMachine&) { return value; }, value.real};
  }

  Typed number() {
    std::string digits;
    const bool hex = text_.substr(at_).starts_with("0x"), binary = text_.substr(at_).starts_with("0b");
    size_t end = at_ + (hex || binary ? 2 : 0);
    bool real = false;
    for (; end < text_.size(); ++end) {
      const char c = text_[end];
      if (c == '_') continue;
      const bool digit = c >= '0' && c <= '9';
      const bool in_hex = hex && ((c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'));
      const bool exponent = !hex && !binary && (c == 'e' || (c == '-' && !digits.empty() && digits.back() == 'e'));
      const bool point = !hex && !binary && c == '.';
      if (!digit && !in_hex && !exponent && !point) break;
      real |= exponent || point;
      digits += c;
    }
    const char *first = digits.data(), *last = first + digits.size();
    if (real) {
      double value = 0;
      if (const auto [stop, error] = os::read_number(first, last, value); error != std::errc() || stop != last) fail("not a number");
      at_ = end;
      skip_space();
      return constant(Value::of(value));
    }
    uint64_t value = 0;
    const auto [stop, error] = std::from_chars(first, last, value, hex ? 16 : binary ? 2 : 10);
    if (error != std::errc() || stop != last) fail("not a number");
    at_ = end;
    skip_space();
    return constant(Value::of(wrap(value)));
  }

  Typed call(const std::string& function, size_t start) {
    const auto close = [this](Typed typed) {
      expect(")");
      return typed;
    };
    if (function == "time_us") return close({[](const ScriptMachine& m) { return Value::of(m.time_us()); }, false});
    if (function == "running") {
      return close({[index = timer()](const ScriptMachine& m) { return Value::of(int64_t{m.timer_runs(index)}); }, false});
    }
    if (function == "count") {
      return close({[index = fifo()](const ScriptMachine& m) { return Value::of(m.fifo_count(index)); }, false});
    }
    if (function == "front") {
      const int index = fifo();
      expect(",");
      return close({[index, item = integer("an entry's value")](const ScriptMachine& m) {
                      return Value::of(m.fifo_front(index, static_cast<size_t>(item(m).integer)));
                    },
                    false});
    }

    std::vector<Typed> arguments;
    std::vector<size_t> places;
    while (!take(")")) {
      if (!arguments.empty()) expect(",");
      places.push_back(at_);
      arguments.push_back(expression());
    }
    const auto wants = [&](size_t count) {
      if (arguments.size() == count) return;
      at_ = start;
      fail(std::format("{}() takes {} argument{}", function, count, count == 1 ? "" : "s"));
    };
    using ToInteger = int64_t (*)(double);
    for (const auto& [name, apply] : {std::pair<const char*, ToInteger>{"round", &round_half_away},
                                      {"floor", [](double v) { return to_integer(std::floor(v)); }},
                                      {"ceil", [](double v) { return to_integer(std::ceil(v)); }}}) {
      if (function != name) continue;
      wants(1);
      if (!arguments[0].real) return arguments[0];
      return {[a = arguments[0].run, apply](const ScriptMachine& m) { return Value::of(apply(a(m).number)); }, false};
    }
    if (function == "abs") {
      wants(1);
      return {[a = arguments[0].run](const ScriptMachine& m) {
                const Value v = a(m);
                return v.real ? Value::of(std::abs(v.number)) : v.integer < 0 ? Value::of(wrap(-static_cast<uint64_t>(v.integer))) : v;
              },
              arguments[0].real};
    }
    if (function == "min" || function == "max" || function == "clamp") {
      wants(function == "clamp" ? 3 : 2);
      const bool real = std::ranges::any_of(arguments, &Typed::real);
      std::vector<Run> runs;
      for (const Typed& argument : arguments) runs.push_back(as(argument, real));
      const auto less = [](const Value& a, const Value& b) { return a.real ? a.number < b.number : a.integer < b.integer; };
      if (function == "clamp") {
        return {[runs, less](const ScriptMachine& m) {
                  const Value value = runs[0](m), low = runs[1](m), high = runs[2](m);
                  return less(value, low) ? low : less(high, value) ? high : value;
                },
                real};
      }
      return {[runs, less, largest = function == "max"](const ScriptMachine& m) {
                const Value a = runs[0](m), b = runs[1](m);
                return less(a, b) == largest ? b : a;
              },
              real};
    }

    const auto found = integer_functions().find(function);
    if (found == integer_functions().end()) {
      at_ = start;
      fail("there is no function " + function + "()");
    }
    wants(found->second.arguments);
    std::vector<Run> runs;
    for (size_t i = 0; i < arguments.size(); ++i) {
      if (arguments[i].real) {
        at_ = places[i];
        fail(function + "() takes integers: use round(), floor() or ceil()");
      }
      runs.push_back(arguments[i].run);
    }
    return {[runs, &apply = found->second.apply](const ScriptMachine& m) {
              std::vector<int64_t> values;
              for (const Run& run : runs) values.push_back(run(m).integer);
              return Value::of(apply(values));
            },
            false};
  }

  std::string_view text_;
  const ScriptNames& names_;
  size_t at_ = 0;
  unsigned depth_ = 0;
};

// ── Statements ────────────────────────────────────────────────────────

Script::Statement statement(Reader& in) {
  const size_t start = in.place();
  const std::string word = in.name();
  if (word == "if") {
    const Run condition = in.expression().run;
    in.expect(":");
    const Script::Statement then = statement(in);
    return [condition, then](ScriptMachine& m) {
      if (condition(m).truth()) then(m);
    };
  }
  if (!in.take("(")) {
    const std::optional<ScriptNames::Name> target = in.names().find_value(word);
    if (!target || !target->writable) {
      in.go_to(start);
      in.fail(target ? "'" + word + "' can't be changed" : "nothing here is called '" + word + "'");
    }
    in.expect("=");
    const Run value = target->real ? Reader::as(in.expression(), true) : in.integer("a value for " + word);
    return [index = target->index, value](ScriptMachine& m) { m.set(index, value(m)); };
  }

  const auto close = [&in](Script::Statement done) {
    in.expect(")");
    return done;
  };
  if (word == "reset") return close([](ScriptMachine& m) { m.reset(); });
  if (word == "stop") return close([timer = in.timer()](ScriptMachine& m) { m.stop_timer(timer); });
  if (word == "pop") return close([fifo = in.fifo()](ScriptMachine& m) { m.fifo_pop(fifo); });
  if (word == "clear") return close([fifo = in.fifo()](ScriptMachine& m) { m.fifo_clear(fifo); });
  if (word == "start") {
    const int timer = in.timer();
    in.expect(",");
    return close([timer, after = Reader::as(in.expression(), true)](ScriptMachine& m) { m.start_timer(timer, after(m).number); });
  }
  if (word == "push") {
    const int fifo = in.fifo();
    std::vector<Run> values;
    while (in.take(",")) values.push_back(in.integer("a FIFO's value"));
    if (values.size() != in.names().fifo_width(fifo)) {
      in.fail(std::format("an entry of this FIFO has {} values, not {}", in.names().fifo_width(fifo), values.size()));
    }
    return close([fifo, values](ScriptMachine& m) {
      std::vector<int64_t> entry;
      for (const Run& value : values) entry.push_back(value(m).integer);
      m.fifo_push(fifo, std::move(entry));
    });
  }
  in.go_to(start);
  in.fail("there is no statement " + word + "()");
}

}  // namespace

Expression::Expression(std::string_view text, const ScriptNames& names) {
  Reader in(text, names);
  Typed typed = in.expression();
  in.expect_end();
  run_ = std::move(typed.run);
  real_ = typed.real;
}

Script::Script(const std::vector<std::string>& lines, const ScriptNames& names) {
  for (const std::string& line : lines) {
    Reader in(line, names);
    statements_.push_back(statement(in));
    in.expect_end();
  }
}

void Script::run(ScriptMachine& machine) const {
  for (const Statement& statement : statements_) statement(machine);
}

int64_t seconds_of(int64_t year, int64_t month, int64_t day, int64_t hour, int64_t minute, int64_t second) {
  year = std::clamp(year, -kLastYear, kLastYear);
  int64_t days = days_before(year);
  for (int64_t m = 1; m < month && m <= 12; ++m) days += days_in(year, m);
  // Without signs, for wrap().
  const uint64_t hours = (static_cast<uint64_t>(days) + static_cast<uint64_t>(day) - 1) * 24 + static_cast<uint64_t>(hour);
  return wrap((hours * 60 + static_cast<uint64_t>(minute)) * 60 + static_cast<uint64_t>(second));
}

}  // namespace costar

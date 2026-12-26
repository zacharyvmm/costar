#pragma once

#include <algorithm>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iterator>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "costar/target/state_io.hpp"
#include "costar/time.hpp"

namespace costar {

struct TraceRecord;
class TextWriter;

// A record's text, if it has one.  Firmware writes registers far more often
// than anyone reads the trace, so a register write's text, "device[reg]=value",
// is kept as its parts and written out only when asked for.
class TraceText {
 public:
  TraceText() = default;
  TraceText(std::nullopt_t) {}
  TraceText(std::string text) : kind_(Kind::Text), text_(std::move(text)) {}
  TraceText(const char* text) : TraceText(std::string(text)) {}
  static TraceText register_write(std::string_view device, uint32_t reg, uint32_t value) {
    return {Kind::Register, reg, value, device};
  }

  bool empty() const { return kind_ != Kind::Register && text_.empty(); }
  bool has_value() const { return kind_ != Kind::None; }
  explicit operator bool() const { return has_value(); }
  // The text; "" if there is none.
  std::string operator*() const;
  std::string value() const { return **this; }
  // For snapshots.
  void state(target::StateIo& io) { io(kind_, reg_, value_, text_); }

  friend bool operator==(const TraceText& a, const TraceText& b);
  friend bool operator==(const TraceText& a, const std::string& b) { return a.is(b); }
  friend bool operator==(const TraceText& a, const char* b) { return a.is(b); }

 private:
  enum class Kind : uint8_t { None, Text, Register };

  TraceText(Kind kind, uint32_t reg, uint32_t value, std::string_view text)
      : kind_(kind), reg_(reg), value_(value), text_(text) {}
  bool is(std::string_view text) const;
  void write(TextWriter& out) const;
  friend class TraceLines;

  Kind kind_ = Kind::None;
  uint32_t reg_ = 0;
  uint32_t value_ = 0;
  std::string text_;  // Register: the device
};

struct TraceRecord {
  Time at;
  uint32_t machine;
  std::string label;
  uint32_t value = 0;
  TraceText text = {};  // set for text records (console output, frames, ...)

  bool operator==(const TraceRecord&) const = default;
};

// "<time ns> m<machine> <label> <value or text>"
std::string format(const TraceRecord& record);

// format(), for many records in a row, each line added to `out`.  Records
// mostly come at the same instant as the one before, so the start of its line
// is kept.
class TraceLines {
 public:
  void add(const TraceRecord& record, std::string& out);

 private:
  std::string start_ = {};  // "<time ns> m<machine> "
  Time at_ = 0;
  uint32_t machine_ = 0;
};

// Which records to keep (`costar run --machine/--label`, `[expect]`'s
// trace_machines and trace_labels): those from one of `machines` (any if
// none), with one of `labels` (any if none), and with none of
// `excluded_labels`.  A label ending in '*' matches every label that starts
// with what comes before it.
struct TraceFilter {
  std::vector<uint32_t> machines = {};
  std::vector<std::string> labels = {};
  std::vector<std::string> excluded_labels = {};

  bool empty() const { return machines.empty() && labels.empty() && excluded_labels.empty(); }
  bool keeps(const TraceRecord& record) const;
};

// One JSON object (JSON lines), for tools:
//   {"time_ns":5000000,"machine":"host","label":"tx","value":2,"device":"uart","hex":"6869"}
// The record's text comes apart into "device" and "hex" (tx, rx), "device"
// (drop), "device", "offset" and "hex" (mem), or "device" and "register"
// (reg, set); any other text (log) is "text".
std::string format_json(const TraceRecord& record, std::string_view machine);

// `text` as valid UTF-8: each byte that isn't part of a UTF-8 sequence
// becomes the code point of the same value (U+0080..U+00FF).  Firmware can
// log anything; JSON and XML reports need valid text.
std::string to_utf8(std::string_view text);

// `text` for XML (JUnit reports): valid UTF-8 (to_utf8()), with &, <, >
// and " as entities, and '?' for each character XML 1.0 doesn't allow (C0
// controls other than tab, newline and carriage return; U+FFFE and U+FFFF).
// An `attribute` keeps its tabs, newlines and carriage returns as character
// references; text keeps tabs and newlines as they are.
std::string xml_escaped(std::string_view text, bool attribute);

// The trace in Chrome's trace-event format (a JSON array), which
// ui.perfetto.dev and chrome://tracing open: a track per machine with an
// instant event per record (its fields, as in format_json(), as args), and a
// counter track per register written (reg, set).  Written as the run goes:
// begin(), then event() for each record, then end().  A file cut short (a
// timeout) still opens: the closing bracket is optional in this format.
class PerfettoTrace {
 public:
  PerfettoTrace(std::string title, std::vector<std::string> machines);
  std::string begin() const;
  std::string event(const TraceRecord& record) const;
  static std::string end() { return "\n]\n"; }

 private:
  std::string title_;
  std::vector<std::string> machines_;
};

// A trace's records: as much of std::vector as reading them needs.  They are
// kept in blocks, so adding one never moves the others: a trace can have
// millions, and moving them would take longer than making them.
class TraceRecords {
 public:
  class const_iterator {
   public:
    using iterator_category = std::random_access_iterator_tag;
    using value_type = TraceRecord;
    using difference_type = std::ptrdiff_t;
    using pointer = const TraceRecord*;
    using reference = const TraceRecord&;

    const_iterator() = default;
    const_iterator(const TraceRecords* records, size_t index) : records_(records), index_(index) {}

    reference operator*() const { return (*records_)[index_]; }
    pointer operator->() const { return &**this; }
    reference operator[](difference_type n) const { return *(*this + n); }
    const_iterator& operator+=(difference_type n) { return index_ += static_cast<size_t>(n), *this; }
    const_iterator& operator-=(difference_type n) { return *this += -n; }
    const_iterator& operator++() { return *this += 1; }
    const_iterator& operator--() { return *this += -1; }
    const_iterator operator++(int) { return std::exchange(*this, *this + 1); }
    const_iterator operator--(int) { return std::exchange(*this, *this - 1); }
    friend const_iterator operator+(const_iterator it, difference_type n) { return it += n; }
    friend const_iterator operator+(difference_type n, const_iterator it) { return it += n; }
    friend const_iterator operator-(const_iterator it, difference_type n) { return it -= n; }
    friend difference_type operator-(const_iterator a, const_iterator b) {
      return static_cast<difference_type>(a.index_ - b.index_);
    }
    friend bool operator==(const_iterator a, const_iterator b) { return a.index_ == b.index_; }
    friend auto operator<=>(const_iterator a, const_iterator b) { return a.index_ <=> b.index_; }

   private:
    const TraceRecords* records_ = nullptr;
    size_t index_ = 0;
  };

  size_t size() const { return size_; }
  bool empty() const { return size_ == 0; }
  const TraceRecord& operator[](size_t i) const { return blocks_[i / kBlock][i % kBlock]; }
  const TraceRecord& at(size_t i) const { return blocks_.at(i / kBlock).at(i % kBlock); }
  const TraceRecord& front() const { return (*this)[0]; }
  const TraceRecord& back() const { return (*this)[size_ - 1]; }
  const_iterator begin() const { return {this, 0}; }
  const_iterator end() const { return {this, size_}; }
  operator std::vector<TraceRecord>() const { return {begin(), end()}; }

  // Adds the record that make() returns, which is made in its place.
  template <class Make>
  const TraceRecord& add(Make make) {
    struct InPlace {
      Make& make;
      operator TraceRecord() const { return make(); }
    };
    if (size_ % kBlock == 0) blocks_.emplace_back().reserve(kBlock);
    ++size_;
    return blocks_.back().emplace_back(InPlace{make});
  }

  // Drop all but the first `count`.
  void truncate(size_t count) {
    if (count >= size_) return;
    blocks_.resize((count + kBlock - 1) / kBlock);
    if (count % kBlock != 0) blocks_.back().erase(blocks_.back().begin() + static_cast<std::ptrdiff_t>(count % kBlock), blocks_.back().end());
    size_ = count;
  }

  friend bool operator==(const TraceRecords& a, const TraceRecords& b) { return a.blocks_ == b.blocks_; }
  friend bool operator==(const TraceRecords& a, const std::vector<TraceRecord>& b) {
    return a.size() == b.size() && std::equal(b.begin(), b.end(), a.begin());
  }

 private:
  static constexpr size_t kBlock = 512;

  std::vector<std::vector<TraceRecord>> blocks_;  // full, but for the last
  size_t size_ = 0;
};

// Everything observable that happened during a run, in order.
class Trace {
 public:
  using Sink = std::function<void(const TraceRecord&)>;

  void record(TraceRecord record) {
    if (holds_back_) return hold(std::move(record));
    const TraceRecord& added = records_.add([&] { return std::move(record); });
    if (sink_) sink_(added);
  }
  // record(), for a register write, which must be cheap: firmware makes many.
  void record_write(Time at, uint32_t machine, std::string_view label, std::string_view device, uint32_t reg,
                    uint32_t value) {
    const auto make = [&] {
      return TraceRecord{at, machine, std::string(label), value, TraceText::register_write(device, reg, value)};
    };
    if (holds_back_) return hold(make());
    const TraceRecord& added = records_.add(make);
    if (sink_) sink_(added);
  }
  // Keep records back until release(), from now on: a machine that runs
  // ahead records its future before others have recorded their past.
  void hold_back() { holds_back_ = true; }
  // Everything before `before` has been recorded: let it through in time
  // order, and in machine order within an instant.
  void release(Time before);
  // For snapshots: what is held back.
  void state(target::StateIo& io);
  // Start with `records`, without telling the sink.
  void restore(std::vector<TraceRecord> records) {
    records_ = {};
    for (TraceRecord& record : records) records_.add([&] { return std::move(record); });
  }
  // Drop all but the first `count` records, without telling the sink.
  void rewind(size_t count) { records_.truncate(count); }
  // Called with each record as it is recorded.
  void set_sink(Sink sink) { sink_ = std::move(sink); }
  const TraceRecords& records() const { return records_; }
  std::vector<TraceRecord> for_machine(uint32_t machine) const;
  // One line per record: "<time ns> m<machine> <label> <value or text>".
  std::string format(const TraceFilter& filter = {}) const;

 private:
  struct Held {
    TraceRecord record;
    uint64_t sequence;
  };
  static bool later(const Held& a, const Held& b);
  void hold(TraceRecord record);

  TraceRecords records_;
  Sink sink_;
  bool holds_back_ = false;
  std::vector<Held> held_;  // a heap, the first to release on top
  uint64_t held_so_far_ = 0;
};

}  // namespace costar

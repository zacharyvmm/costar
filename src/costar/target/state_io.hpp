#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <deque>
#include <map>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace costar::target {

// Outside the class, where GCC before 14 doesn't take a partial specialization.
template <class T>
inline constexpr bool kIsOptional = false;
template <class T>
inline constexpr bool kIsOptional<std::optional<T>> = true;

// Saves or restores the state of a core or peripheral.  Each names its fields
// once, in one function that serves both directions:
//
//   void state(StateIo& io) override { io(control_, status_, fifo_); }
//
// State is plain data: no pointers.  A snapshot is only ever restored into the
// same board built by the same program, so there is no versioning.
class StateIo {
 public:
  // Save into an empty buffer.
  StateIo() = default;
  // Restore from a saved one.
  explicit StateIo(std::span<const uint8_t> saved) : saved_(saved), restoring_(true) {}

  bool restoring() const { return restoring_; }
  // What was saved.
  std::vector<uint8_t> take() { return std::move(bytes_); }

  template <class... Fields>
  void operator()(Fields&... fields) {
    (field(fields), ...);
  }

  // Before that many items, of at least `least` bytes each, which the caller names
  // one by one.  Restoring, it is how many there are to come: never more than
  // there are bytes for, so that a damaged snapshot doesn't ask for all of the memory.
  size_t count(size_t items, size_t least = 1) {
    uint64_t number = items;
    field(number);
    if (restoring_ && number > saved_.size() / least) throw std::runtime_error("snapshot: too short for this board");
    return static_cast<size_t>(number);
  }

  void raw(void* data, size_t size) {
    if (size == 0) return;
    if (!restoring_) {
      // Not insert(), which copies byte by byte in unoptimized builds.
      const size_t end = bytes_.size();
      if (bytes_.capacity() < end + size) bytes_.reserve(2 * (end + size));
      bytes_.resize(end + size);
      std::memcpy(bytes_.data() + end, data, size);
      return;
    }
    if (size > saved_.size()) throw std::runtime_error("snapshot: too short for this board");
    std::memcpy(data, saved_.data(), size);
    saved_ = saved_.subspan(size);
  }

 private:
  // Items that a vector saves and restores all at once.
  template <class T>
  static constexpr bool kCopied =
      std::is_trivially_copyable_v<T> && !std::is_pointer_v<T> && !std::is_same_v<T, bool> && !kIsOptional<T>;

  template <class T>
  void field(T& value) {
    static_assert(std::is_trivially_copyable_v<T> && !std::is_pointer_v<T>, "name the fields of this type one by one");
    raw(&value, sizeof value);
  }
  // Any other byte than 0 or 1 isn't a bool, and undefined to read as one.
  void field(bool& value) {
    uint8_t byte = value ? 1 : 0;
    raw(&byte, 1);
    if (byte > 1) throw std::runtime_error("snapshot: damaged");
    value = byte == 1;
  }
  template <size_t N>
  void field(std::array<bool, N>& items) {
    for (bool& item : items) field(item);
  }
  // An empty one's value is indeterminate: equal states must save equal bytes.
  template <class T>
  void field(std::optional<T>& item) {
    bool present = item.has_value();
    field(present);
    if (restoring_) item = present ? std::optional<T>(T{}) : std::nullopt;
    if (item) field(*item);
  }
  void field(std::string& text) { sequence(text); }
  template <class T>
  void field(std::vector<T>& items) {
    if constexpr (kCopied<T>) {
      const size_t saved = count(items.size(), sizeof(T));
      if (restoring_) items.resize(saved);
      raw(items.data(), items.size() * sizeof(T));
    } else {
      sequence(items);
    }
  }
  template <class T>
  void field(std::deque<T>& items) {
    sequence(items);
  }
  template <class Key, class Value>
  void field(std::map<Key, Value>& items) {
    const size_t saved = count(items.size());
    if (!restoring_) {
      for (auto& [key, value] : items) {
        Key saved_key = key;
        field(saved_key);
        field(value);
      }
      return;
    }
    items.clear();
    for (size_t i = 0; i < saved; ++i) {
      Key key{};
      field(key);
      field(items[key]);
    }
  }
  template <class Items>
  void sequence(Items& items) {
    const size_t saved = count(items.size());
    if (restoring_) items.resize(saved);
    for (auto& item : items) field(item);
  }

  std::vector<uint8_t> bytes_;
  std::span<const uint8_t> saved_;
  bool restoring_ = false;
};

}  // namespace costar::target

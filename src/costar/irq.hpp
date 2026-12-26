#pragma once

#include <array>
#include <bit>
#include <cstdint>

#include "costar.h"
#include "costar/time.hpp"

namespace costar {

// A set of interrupt lines.
class IrqSet {
 public:
  bool empty() const { return used_words_ == 0; }
  void add(unsigned irq) {
    words_[irq / 64] |= bit(irq);
    used_words_ |= 1u << (irq / 64);
  }
  void remove(unsigned irq) {
    uint64_t& word = words_[irq / 64];
    word &= ~bit(irq);
    if (word == 0) used_words_ &= ~(1u << (irq / 64));
  }
  // The lowest line in the set, which must not be empty.
  unsigned lowest() const {
    const unsigned word = std::countr_zero(used_words_);
    return word * 64 + std::countr_zero(words_[word]);
  }
  unsigned take_lowest() {
    const unsigned irq = lowest();
    remove(irq);
    return irq;
  }
  // `visit` may remove the line it is given.
  template <class F>
  void for_each(F&& visit) const {
    for (uint32_t words = used_words_; words != 0; words &= words - 1) {
      const unsigned word = std::countr_zero(words);
      for (uint64_t bits = words_[word]; bits != 0; bits &= bits - 1) visit(word * 64 + std::countr_zero(bits));
    }
  }

 private:
  static constexpr unsigned kWords = (COSTAR_IRQ_LINES + 63) / 64;
  static_assert(kWords <= 32);
  static constexpr uint64_t bit(unsigned irq) { return uint64_t{1} << (irq % 64); }

  std::array<uint64_t, kWords> words_{};
  uint32_t used_words_ = 0;  // which words have a line
};

// A one-shot timer per interrupt line.  next() is read at every step of the
// world and must not depend on how many lines there are, so the earliest time
// is kept; only the armed timers are visited to find it again.
class IrqTimers {
 public:
  // When the next timer is due (kNever: none is armed).
  Time next() const { return next_; }

  // Raise `irq` at `at` (kNever cancels).
  void set(unsigned irq, Time at) {
    const Time before = due_[irq];  // stale if it wasn't armed, which only costs a search
    due_[irq] = at;
    if (at == kNever) {
      armed_.remove(irq);
    } else {
      armed_.add(irq);
    }
    if (at <= next_) {
      next_ = at;
    } else if (before == next_) {
      find_next();
    }
  }

  // Move the lines whose timers are due at or before `now` to `pending`.
  void expire(Time now, IrqSet& pending) {
    if (next_ > now || next_ == kNever) return;
    armed_.for_each([&](unsigned irq) {
      if (due_[irq] > now) return;
      armed_.remove(irq);
      pending.add(irq);
    });
    find_next();
  }

  void cancel_all() {
    armed_ = {};
    next_ = kNever;
  }

 private:
  void find_next() {
    next_ = kNever;
    armed_.for_each([&](unsigned irq) { next_ = due_[irq] < next_ ? due_[irq] : next_; });
  }

  IrqSet armed_;
  std::array<Time, COSTAR_IRQ_LINES> due_{};  // of the armed ones
  Time next_ = kNever;
};

}  // namespace costar

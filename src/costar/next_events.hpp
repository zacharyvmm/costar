#pragma once

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "costar/time.hpp"

namespace costar {

// When each machine next has something to do: the earliest time in one step,
// and the machines due by then without looking at the others.  A tree of
// minima over the machines, in id order.
class NextEvents {
 public:
  NextEvents() { resize(0); }

  // Room for `machines`; new ones have nothing to do.
  void resize(size_t machines) {
    const size_t leaves = std::bit_ceil(std::max<size_t>(machines, 1));
    if (leaves != first_leaf_) {
      std::vector<Time> times(first_leaf_ == 0 ? tree_.begin() : tree_.begin() + static_cast<ptrdiff_t>(first_leaf_),
                              tree_.end());
      times.resize(leaves, kNever);
      first_leaf_ = leaves;
      tree_.assign(2 * leaves, kNever);
      std::ranges::copy(times, tree_.begin() + static_cast<ptrdiff_t>(leaves));
      rebuild();
    }
  }

  void set(uint32_t machine, Time at) {
    size_t node = first_leaf_ + machine;
    if (tree_[node] == at) return;
    tree_[node] = at;
    while (node > 1) {
      node /= 2;
      const Time earliest = std::min(tree_[2 * node], tree_[2 * node + 1]);
      if (tree_[node] == earliest) return;
      tree_[node] = earliest;
    }
  }
  // Faster than set() when many change at once: set_leaf() for each, then
  // rebuild().
  void set_leaf(uint32_t machine, Time at) { tree_[first_leaf_ + machine] = at; }
  void rebuild() {
    for (size_t node = first_leaf_ - 1; node > 0; --node) tree_[node] = std::min(tree_[2 * node], tree_[2 * node + 1]);
  }
  Time of(uint32_t machine) const { return tree_[first_leaf_ + machine]; }
  // The earliest of all (kNever: none).
  Time earliest() const { return tree_[1]; }

  // Put the machines due at or before `now` in `due`, in id order.
  void collect_due(Time now, std::vector<uint32_t>& due) const {
    due.clear();
    size_t node = 1;
    for (;;) {
      const bool here = tree_[node] <= now;
      if (here && node < first_leaf_) {
        node *= 2;
        continue;
      }
      if (here) due.push_back(static_cast<uint32_t>(node - first_leaf_));
      while (node % 2 == 1) node /= 2;  // up from a right child (or the root, to 0)
      if (node == 0) return;
      ++node;
    }
  }

 private:
  size_t first_leaf_ = 0;
  std::vector<Time> tree_;  // tree_[1] is the root; machine m's leaf is first_leaf_ + m
};

}  // namespace costar

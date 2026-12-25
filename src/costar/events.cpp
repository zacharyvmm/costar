#include "costar/events.hpp"

#include <algorithm>
#include <utility>

namespace costar {

void EventQueue::schedule(Time at, uint32_t machine, HostEvent::What what) {
  heap_.push_back({at, next_sequence_++, machine, std::move(what)});
  std::ranges::push_heap(heap_, later);
  if (!times_.empty()) times_of(machine).push(at);
}

HostEvent EventQueue::take_next() {
  std::ranges::pop_heap(heap_, later);
  HostEvent event = std::move(heap_.back());
  heap_.pop_back();
  // Events run in time order, so this one is the earliest of its machine's.
  if (!times_.empty()) times_of(event.machine).pop();
  return event;
}

void EventQueue::track(size_t machines) {
  times_.assign(machines + 1, {});
  for (const HostEvent& event : heap_) times_of(event.machine).push(event.at);
}

void EventQueue::restore(std::vector<HostEvent> events, uint64_t next_sequence) {
  heap_ = std::move(events);
  std::ranges::make_heap(heap_, later);
  next_sequence_ = next_sequence;
  if (!times_.empty()) track(times_.size() - 1);
}

}  // namespace costar

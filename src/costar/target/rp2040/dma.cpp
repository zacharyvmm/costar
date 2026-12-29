#include "costar/target/rp2040/dma.hpp"

#include <algorithm>
#include <bit>
#include <cstdint>
#include <format>
#include <span>
#include <utility>

#include "costar/target/rp2040/clocks.hpp"

namespace costar::target::rp2040 {

namespace {

enum : uint32_t {
  INTR = 0x400, INTE0 = 0x404, INTF0 = 0x408, INTS0 = 0x40C, INTE1 = 0x414, INTF1 = 0x418, INTS1 = 0x41C, TIMER0 = 0x420,
  MULTI_CHAN_TRIGGER = 0x430, SNIFF_CTRL = 0x434, SNIFF_DATA = 0x438, FIFO_LEVELS = 0x440, CHAN_ABORT = 0x444,
  N_CHANNELS = 0x448, DEBUG = 0x800,
};
constexpr uint32_t kChannelSize = 0x40, kAll = 0xFFF;
// CTRL
constexpr uint32_t kEnable = bit(0), kHighPriority = bit(1), kIncrementRead = bit(4), kIncrementWrite = bit(5),
                   kRingWrite = bit(10), kQuiet = bit(21), kSwap = bit(22), kSniff = bit(23), kBusy = bit(24), kWriteError = bit(29),
                   kReadError = bit(30),
                   kAnyError = bit(31), kControlBits = 0x00FF'FFFF;
constexpr unsigned kPwm0 = 24, kTimer0 = 59, kUnpaced = 63;
constexpr uint32_t kMostCredit = 63;
constexpr uint32_t kBlock = 1024;  // bytes that are copied together

// The four registers of each alias, in address order.
enum Word : uint8_t { kRead, kWrite, kCount, kControl };
constexpr Word kWords[4][4] = {{kRead, kWrite, kCount, kControl},
                               {kControl, kRead, kWrite, kCount},
                               {kControl, kCount, kRead, kWrite},
                               {kControl, kWrite, kCount, kRead}};

Registers dma_table() {
  Registers all;
  for (unsigned n = 0; n < 12; ++n) {
    static constexpr const char* kNames[] = {"READ_ADDR", "WRITE_ADDR", "TRANS_COUNT", "CTRL"};
    for (unsigned word = 0; word < 16; ++word) {
      const Word what = kWords[word / 4][word % 4];
      const std::string alias = word < 4 ? "" : std::format("AL{}_", word / 4);
      const uint32_t clears = what == kControl ? kReadError | kWriteError : 0;
      const std::string name = std::format("CH{}_{}{}{}", n, alias, kNames[what], word % 4 == 3 ? "_TRIG" : "");
      all.push_back({n * kChannelSize + 4 * word, name, 0, what == kControl ? kControlBits : ~0u, clears});
    }
    all.push_back({DEBUG + n * kChannelSize, std::format("CH{}_DBG_CTDREQ", n), 0, 0, 0x3F});
    all.push_back({DEBUG + n * kChannelSize + 4, std::format("CH{}_DBG_TCR", n), 0, 0});
  }
  const Registers more = {{INTR, "INTR", 0, 0, kAll}, {INTE0, "INTE0", 0, kAll}, {INTF0, "INTF0", 0, kAll},
                          {INTS0, "INTS0", 0, 0, kAll}, {INTE1, "INTE1", 0, kAll}, {INTF1, "INTF1", 0, kAll},
                          {INTS1, "INTS1", 0, 0, kAll}, {MULTI_CHAN_TRIGGER, "MULTI_CHAN_TRIGGER", 0, kAll},
                          {SNIFF_CTRL, "SNIFF_CTRL", 0, 0xFFF}, {SNIFF_DATA, "SNIFF_DATA"},
                          {FIFO_LEVELS, "FIFO_LEVELS", 0, 0}, {CHAN_ABORT, "CHAN_ABORT", 0, kAll},
                          {N_CHANNELS, "N_CHANNELS", 12, 0}};
  all.insert(all.end(), more.begin(), more.end());
  add_registers(all, 4, 4, {{TIMER0, "TIMER"}});
  return all;
}

uint32_t reversed(uint32_t value, unsigned bits) {
  uint32_t result = 0;
  for (unsigned i = 0; i < bits; ++i) result = result << 1 | (value >> i & 1);
  return result;
}

uint32_t swapped(uint32_t value, unsigned size) {
  if (size == 4) return value << 24 | (value & 0xFF00) << 8 | (value >> 8 & 0xFF00) | value >> 24;
  return size == 2 ? (value & 0xFF) << 8 | value >> 8 : value;
}

unsigned size_of(uint32_t control) { return 1u << std::min(bits(control, 2, 2), 2u); }
bool is_pulsed(unsigned line) { return line >= kPwm0 && line < kPwm0 + 8; }

}  // namespace

Dma::Dma(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, dma_table()) {}

void Dma::on_reset() {
  channels_ = {};
  for (unsigned n = 0; n < kChannels; ++n) channels_[n].control = n << 11;  // chained to itself: not at all
  next_high_ = last_low_ = 0;
  ending_ = kNone;
  bus_ = clock_ = {.start = chip_.now(), .hz = clocks().sys_hz()};
  items_ = first_cycle_ = 0;
  timers_ = {};
}

void Dma::on_state(StateIo& io) {
  for (Channel& c : channels_) io(c.read, c.write, c.count, c.reload, c.control, c.credit, c.ticks, c.busy);
  io(requests_, next_high_, last_low_, ending_, bus_.start, bus_.hz, items_, clock_.start, clock_.hz, first_cycle_);
  for (PacingTimer& timer : timers_) io(timer.cycle, timer.ticks, timer.phase);
}

// ── Pacing ────────────────────────────────────────────────────────────

void Dma::set_request(unsigned line, bool level) {
  const uint64_t mask = uint64_t{1} << line;
  if (((requests_ & mask) != 0) == level) return;
  requests_ ^= mask;
  if (level) plan();
}

void Dma::pulse_request(unsigned line) {
  for (Channel& channel : channels_) {
    if (channel.busy && bits(channel.control, 15, 6) == line) channel.credit = std::min(channel.credit + 1, kMostCredit);
  }
  plan();
}

bool Dma::is_wanted(unsigned line) const {
  return std::ranges::any_of(channels_, [line](const Channel& c) { return c.busy && bits(c.control, 15, 6) == line; });
}

bool Dma::running(unsigned n) const {
  const Channel& channel = channels_[n];
  const bool halted = (channel.control & (kReadError | kWriteError)) != 0;
  return channel.busy && (channel.control & kEnable) != 0 && !halted && n != ending_;
}

uint64_t Dma::ticks_now(unsigned timer) const {
  const uint32_t rate = reg_(TIMER0 + 4 * timer), x = rate >> 16, y = rate & 0xFFFF;
  const PacingTimer& from = timers_[timer];
  if (x == 0 || y == 0) return from.ticks;
  const uint64_t cycles = cycle_now() - from.cycle;
  return from.ticks + (x >= y ? cycles : (from.phase + cycles * x) / y);  // at most one in a cycle
}

Time Dma::time_of_tick(unsigned timer, uint64_t tick) const {
  const uint32_t rate = reg_(TIMER0 + 4 * timer), x = rate >> 16, y = rate & 0xFFFF;
  const PacingTimer& from = timers_[timer];
  if (tick <= from.ticks) return chip_.now();
  if (x == 0 || y == 0) return kNever;
  const uint64_t missing = tick - from.ticks;
  const uint64_t cycles = x >= y ? missing : (missing * y - from.phase + x - 1) / x;
  const uint64_t cycle = from.cycle + cycles;
  return cycle <= first_cycle_ ? chip_.now() : clock_.at(cycle - first_cycle_);
}

Time Dma::ready_at(unsigned n, Time now) const {
  if (!running(n)) return kNever;
  const unsigned line = bits(channels_[n].control, 15, 6);
  if (line == kUnpaced) return now;
  if (line >= kTimer0) return std::max(now, time_of_tick(line - kTimer0, channels_[n].ticks + 1));
  return (requests_ >> line & 1) != 0 || channels_[n].credit > 0 ? now : kNever;
}

Dma::Turn Dma::next_turn() const {
  const Time now = chip_.now();
  const auto goes = [&](unsigned n, bool high) {
    return ((channels_[n].control & kHighPriority) != 0) == high && ready_at(n, now) <= now;
  };
  for (unsigned n = next_high_; n < kChannels; ++n) {
    if (goes(n, true)) return {.channel = n, .next_high = n + 1, .last_low = last_low_};
  }
  for (unsigned i = 1; i <= kChannels; ++i) {
    const unsigned n = (last_low_ + i) % kChannels;
    if (goes(n, false)) return {.channel = n, .next_high = 0, .last_low = n};
  }
  for (unsigned n = 0; n < next_high_; ++n) {
    if (goes(n, true)) return {.channel = n, .next_high = n + 1, .last_low = last_low_};
  }
  return {};
}

void Dma::plan() {
  if (moving_ || held_in_reset()) return;
  const Time now = chip_.now(), free = bus_free();
  Time next = ending_ != kNone ? free : kNever;
  for (unsigned n = 0; n < kChannels; ++n) {
    const Time ready = ready_at(n, now);
    if (ready != kNever) next = std::min(next, std::max(ready, free));
  }
  chip_.schedule(*this, next);
}

void Dma::clocks_changed() {
  if (held_in_reset() || clock_.hz == clocks().sys_hz()) return;
  const uint64_t hz = clocks().sys_hz();
  bus_ = {.start = bus_free(), .hz = hz};
  items_ = 0;
  first_cycle_ = cycle_now();
  clock_ = {.start = chip_.now(), .hz = hz};
  plan();
}

// ── Moving ────────────────────────────────────────────────────────────

void Dma::on_time() {
  moving_ = true;
  if (ending_ != kNone) finish(std::exchange(ending_, kNone));
  Time wait = 0;
  if (const Turn turn = next_turn(); turn.channel != kNone) {
    const unsigned n = turn.channel;
    wait = item_waits_until(n);
    if (wait <= chip_.now()) {
      next_high_ = turn.next_high;
      last_low_ = turn.last_low;
      const bool was_idle = bus_free() < chip_.now();
      if (was_idle) {
        bus_.start = chip_.now();
        items_ = 0;
      }
      ++items_;
      if (move(n)) items_ += move_more(n, chip_.undisturbed_until());
      if (channels_[n].count == 0 && running(n)) ending_ = n;
    }
  }
  moving_ = false;
  plan();
  if (wait > chip_.now()) chip_.schedule(*this, wait);
}

// Until another core that is ahead can't have used the next item's memory.
Time Dma::item_waits_until(unsigned n) const {
  const Channel& channel = channels_[n];
  const uint32_t size = size_of(channel.control);
  const Time read = chip_.dma_waits_until(channel.read & ~(size - 1), size, /*write=*/false);
  return std::max(read, chip_.dma_waits_until(channel.write & ~(size - 1), size, /*write=*/true));
}

// How many of the next items may go before their time, in one block: 0 if anything
// happens at the next but that memory changes, or if another core is ahead with that.
uint32_t Dma::plain_items(unsigned n, uint32_t most) const {
  const Channel& channel = channels_[n];
  const uint32_t control = channel.control, size = size_of(control);
  const uint32_t from = channel.read & ~(size - 1), to = channel.write & ~(size - 1);
  const uint8_t* const source = chip_.memory_at(from, size, /*write=*/false);
  const uint8_t* const target = chip_.memory_at(to, size, /*write=*/true);
  if (source == nullptr || target == nullptr || item_waits_until(n) > chip_.now()) return 0;
  constexpr uint32_t kBoth = kIncrementRead | kIncrementWrite;
  if ((control & kBoth) != kBoth || (control & kSwap) != 0 || is_sniffed(n)) return 1;

  // Up to where one of them turns back or leaves its page.
  const uint32_t ring = bits(control, 6, 4), turn = ring == 0 ? kBlock : std::min(1u << ring, kBlock);
  const bool write_turns = (control & kRingWrite) != 0;
  const uint32_t read_part = write_turns ? kBlock : turn, write_part = write_turns ? turn : kBlock;
  const uint32_t room = std::min(read_part - from % read_part, write_part - to % write_part);
  const uint32_t items = std::min(most, room / size), bytes = items * size;
  if (items < 2) return 1;
  if (chip_.memory_at(from, bytes, /*write=*/false) == nullptr) return 1;
  if (chip_.memory_at(to, bytes, /*write=*/true) == nullptr) return 1;
  // An item may read what one before it has written, whatever address that had.
  const auto first = reinterpret_cast<uintptr_t>(source), second = reinterpret_cast<uintptr_t>(target);
  return first < second + bytes && second < first + bytes ? 1 : items;
}

// Items of the next cycles, with the same result as at their own times, while
// nobody can see that they have moved already and nothing else wants the bus.
uint32_t Dma::move_more(unsigned n, Time until) {
  const uint32_t limit = items_before(n, until);
  uint32_t moved = 0;
  while (moved < limit) {
    const uint32_t items = plain_items(n, limit - moved);
    if (items == 0 || !move(n, items)) break;
    moved += items;
  }
  return moved;
}

// How many items channel n moves in a row before `until`.
uint32_t Dma::items_before(unsigned n, Time until) const {
  const Channel& channel = channels_[n];
  if (bits(channel.control, 15, 6) != kUnpaced || !running(n) || until <= bus_free()) return 0;
  const Time now = chip_.now();
  for (unsigned other = 0; other < kChannels; ++other) {
    if (other != n) until = std::min(until, ready_at(other, now));
  }
  if (until <= bus_free()) return 0;
  const uint64_t fit = until == kNever ? channel.count : bus_.ticks(until - 1) + 1 - items_;
  return static_cast<uint32_t>(std::min<uint64_t>(channel.count, fit));
}

// A core that polls whether a copy is over (BUSY, its interrupt or the last word)
// learns nothing from the items before that.
void Dma::work_ahead(const Ahead& ahead) {
  const auto tells = [](uint32_t offset) {
    const uint32_t reg = offset & 0xFFC;
    const bool is_control = reg < kChannels * kChannelSize && kWords[reg / 16 % 4][reg / 4 % 4] == kControl;
    const bool is_interrupt = reg >= INTR && reg <= INTS1;
    return !is_control && !is_interrupt;
  };
  if (ending_ != kNone || bus_free() < chip_.now() || std::ranges::any_of(ahead.registers, tells)) return;
  const Turn turn = next_turn();
  if (turn.channel == kNone || plain_items(turn.channel, 1) == 0) return;
  const Channel& channel = channels_[turn.channel];
  const uint32_t size = size_of(channel.control);
  const auto is_used = [&](uint32_t items, uint32_t address, uint32_t moves, bool rings) {
    const uint32_t ring = rings ? bits(channel.control, 6, 4) : 0, first = address & ~(size - 1);
    if (moves == 0) return ahead.uses(first, size);
    return ring == 0 ? ahead.uses(first, items * size) : ahead.uses(first >> ring << ring, std::max(size, 1u << ring));
  };
  const bool ring_is_written = (channel.control & kRingWrite) != 0;
  const auto shows = [&](uint32_t items) {
    return is_used(items, channel.read, channel.control & kIncrementRead, !ring_is_written) ||
           is_used(items, channel.write, channel.control & kIncrementWrite, ring_is_written);
  };
  constexpr uint32_t kMost = 1 << 16;  // at a time, so that the addresses don't go round
  uint32_t items = std::min(items_before(turn.channel, ahead.until), kMost);
  while (items != 0 && shows(items)) items /= 2;  // the core may wait for the last ones
  if (items == 0) return;

  moving_ = true;
  const Time last = bus_.at(items_ + items - 1);
  const uint32_t moved = move_more(turn.channel, time_add(last, 1));
  if (moved != 0) {
    next_high_ = turn.next_high;
    last_low_ = turn.last_low;
    items_ += moved;
    if (channel.count == 0) ending_ = turn.channel;
  }
  moving_ = false;
  plan();
}

bool Dma::move(unsigned n, uint32_t items) {
  Channel& channel = channels_[n];
  const uint32_t control = channel.control;
  const unsigned size = size_of(control), line = bits(control, 15, 6);
  const uint32_t bytes = items * size;
  const uint32_t ring = bits(control, 6, 4), wrap = ring == 0 ? 0 : (1u << ring) - 1;
  const auto next = [&](uint32_t address, bool moves, bool wraps) {
    if (!moves) return address;
    return wraps && wrap != 0 ? (address & ~wrap) | ((address + bytes) & wrap) : address + bytes;
  };
  std::array<uint8_t, kBlock> data;
  std::fill_n(data.begin(), 4, uint8_t{0});
  const std::span<uint8_t> item(data.data(), bytes);
  const uint32_t from = channel.read & ~(size - 1), to = channel.write & ~(size - 1);
  if (!chip_.dma_read(from, item)) {
    fail(n, kReadError, from);
    return false;
  }
  if ((control & kSwap) != 0) std::ranges::reverse(item);
  if (is_sniffed(n)) {
    const uint32_t passed = data[0] | data[1] << 8 | data[2] << 16 | static_cast<uint32_t>(data[3]) << 24;
    sniff(passed, 8 * size);
  }
  // First, as the write may be to this controller's own registers.
  channel.read = next(channel.read, (control & kIncrementRead) != 0, (control & kRingWrite) == 0);
  channel.write = next(channel.write, (control & kIncrementWrite) != 0, (control & kRingWrite) != 0);
  channel.count -= items;
  channel.credit -= std::min(channel.credit, items);
  if (line >= kTimer0 && line != kUnpaced) {
    const uint64_t ticks = ticks_now(line - kTimer0);
    if (ticks - channel.ticks > kMostCredit) channel.ticks = ticks - kMostCredit;
    ++channel.ticks;
  }
  if (chip_.dma_write(to, item)) return true;
  fail(n, kWriteError, to);
  return false;
}

void Dma::fail(unsigned n, uint32_t error, uint32_t address) {
  channels_[n].control |= error;
  chip_.trace("warning", address, std::format("{}: channel {} stops at a bus error at 0x{:08x}", name(), n, address));
  reg_(INTR) |= bit(n);
  update_irqs();
}

void Dma::start(unsigned n) {
  Channel& channel = channels_[n];
  if (channel.busy || (channel.control & kEnable) == 0) return;
  before_waiting(bits(channel.control, 15, 6));
  channel.busy = true;
  channel.count = channel.reload;
  begin_waiting(channel);
  if (channel.count == 0) finish(n);
}

void Dma::before_waiting(unsigned line) {
  if (pulsed_ != nullptr && is_pulsed(line)) pulsed_->take_in_wraps();
}

void Dma::begin_waiting(Channel& channel) {
  const unsigned line = bits(channel.control, 15, 6);
  channel.credit = 0;
  if (line >= kTimer0 && line != kUnpaced) channel.ticks = ticks_now(line - kTimer0);
  if (pulsed_ != nullptr && is_pulsed(line)) pulsed_->requests_wanted();
}

void Dma::finish(unsigned n) {
  Channel& channel = channels_[n];
  channel.busy = false;
  if ((channel.control & kQuiet) == 0) {
    reg_(INTR) |= bit(n);
    update_irqs();
  }
  const unsigned next = bits(channel.control, 11, 4);
  if (next != n && next < kChannels) start(next);
}

// ── The sniffer ───────────────────────────────────────────────────────

bool Dma::is_sniffed(unsigned n) const {
  const uint32_t control = reg_(SNIFF_CTRL);
  return (channels_[n].control & kSniff) != 0 && (control & 1) != 0 && bits(control, 1, 4) == n;
}

void Dma::sniff(uint32_t data, unsigned width) {
  const uint32_t control = reg_(SNIFF_CTRL);
  uint32_t& result = reg_(SNIFF_DATA);
  if ((control & bit(9)) != 0) data = swapped(data, width / 8);
  const uint32_t how = bits(control, 5, 4);
  switch (how) {
    case 0x0:    // CRC-32
    case 0x1: {  // the same, with each item's least significant bit first
      if (how == 1) data = reversed(data, width);
      for (unsigned i = width; i-- > 0;) {
        const bool out = ((result >> 31 ^ data >> i) & 1) != 0;
        result = result << 1 ^ (out ? 0x04C1'1DB7 : 0);
      }
      return;
    }
    case 0x2:  // CRC-16-CCITT
    case 0x3: {
      if (how == 3) data = reversed(data, width);
      uint32_t crc = result & 0xFFFF;
      for (unsigned i = width; i-- > 0;) {
        const bool out = ((crc >> 15 ^ data >> i) & 1) != 0;
        crc = (crc << 1 ^ (out ? 0x1021 : 0)) & 0xFFFF;
      }
      result = crc;
      return;
    }
    case 0xE: result ^= static_cast<uint32_t>(std::popcount(data) & 1); return;
    case 0xF: result += data; return;
    default: unsupported(std::format("SNIFF_CTRL.CALC = {}, a reserved value", how));
  }
}

uint32_t Dma::sniffed() const {
  uint32_t result = reg_(SNIFF_DATA);
  if ((reg_(SNIFF_CTRL) & bit(10)) != 0) result = reversed(result, 32);
  return (reg_(SNIFF_CTRL) & bit(11)) != 0 ? ~result : result;
}

// ── Registers ─────────────────────────────────────────────────────────

void Dma::update_irqs() {
  set_irq(0, ((reg_(INTR) & reg_(INTE0)) | reg_(INTF0)) != 0);
  set_irq(1, ((reg_(INTR) & reg_(INTE1)) | reg_(INTF1)) != 0);
}

// DBG_CTDREQ: how many items a channel may move right away.
uint32_t Dma::asked_for(unsigned n) const {
  const Channel& channel = channels_[n];
  const unsigned line = bits(channel.control, 15, 6);
  if (line < kTimer0 || line == kUnpaced || !channel.busy) return channel.credit;
  return static_cast<uint32_t>(std::min<uint64_t>(ticks_now(line - kTimer0) - channel.ticks, kMostCredit));
}

// Everything else changes when an item moves, which has a deadline.
std::optional<Time> Dma::steady_until(uint32_t reg) const {
  const bool is_credit = reg >= DEBUG && reg % kChannelSize == 0;
  if (!is_credit) return kNever;
  const unsigned n = (reg - DEBUG) / kChannelSize, line = bits(channels_[n].control, 15, 6);
  const bool grows = channels_[n].busy && line >= kTimer0 && line != kUnpaced;
  return grows ? std::nullopt : std::optional(kNever);
}

uint32_t Dma::value(uint32_t reg) const {
  const unsigned n = reg % DEBUG / kChannelSize;
  if (reg >= DEBUG) return reg % 8 == 4 ? channels_[n].reload : asked_for(n);
  if (n < kChannels) {
    const Channel& channel = channels_[n];
    const unsigned word = reg / 4 % 16;
    switch (kWords[word / 4][word % 4]) {
      case kRead: return channel.read;
      case kWrite: return channel.write;
      case kCount: return channel.count;
      case kControl: {
        const bool error = (channel.control & (kReadError | kWriteError)) != 0;
        return channel.control | (channel.busy ? kBusy : 0) | (error ? kAnyError : 0);
      }
    }
  }
  switch (reg) {
    case INTS0: return (reg_(INTR) & reg_(INTE0)) | reg_(INTF0);
    case INTS1: return (reg_(INTR) & reg_(INTE1)) | reg_(INTF1);
    case MULTI_CHAN_TRIGGER:
    case CHAN_ABORT: return 0;
    case SNIFF_DATA: return sniffed();
    default: return reg_(reg);
  }
}

void Dma::write_channel(unsigned n, unsigned word, uint32_t value) {
  Channel& channel = channels_[n];
  switch (kWords[word / 4][word % 4]) {
    case kRead: channel.read = value; break;
    case kWrite: channel.write = value; break;
    case kCount: channel.reload = value; break;
    case kControl: {
      const uint32_t errors = channel.control & ~value & (kReadError | kWriteError);
      const unsigned line = bits(value, 15, 6);
      const bool waits_anew = channel.busy && line != bits(channel.control, 15, 6);
      if (waits_anew) before_waiting(line);
      channel.control = (value & kControlBits) | errors;
      if (waits_anew) begin_waiting(channel);
    }
  }
  if (word % 4 != 3) return;
  if (value == 0) {  // a null trigger ends a chain of control blocks
    if ((channel.control & kQuiet) != 0) reg_(INTR) |= bit(n);
    return update_irqs();
  }
  start(n);
}

void Dma::on_write(uint32_t reg, uint32_t value) {
  const unsigned n = reg % DEBUG / kChannelSize;
  if (reg >= DEBUG) {
    if (reg % 8 != 0) return;
    const unsigned line = bits(channels_[n].control, 15, 6);
    channels_[n].credit = 0;
    if (line >= kTimer0 && line != kUnpaced) channels_[n].ticks = ticks_now(line - kTimer0);
    return plan();
  }
  if (n < kChannels) {
    write_channel(n, reg / 4 % 16, value);
    return plan();
  }
  switch (reg) {
    case INTR:
    case INTS0:
    case INTS1: reg_(INTR) &= ~value; break;
    case MULTI_CHAN_TRIGGER:
      for (unsigned channel = 0; channel < kChannels; ++channel) {
        if ((value & bit(channel)) != 0) start(channel);
      }
      break;
    case CHAN_ABORT:
      for (unsigned channel = 0; channel < kChannels; ++channel) {
        if ((value & bit(channel)) == 0) continue;
        channels_[channel].busy = false;
        if (ending_ == channel) ending_ = kNone;
      }
      break;
    default:
      if (reg >= TIMER0 && reg < MULTI_CHAN_TRIGGER) {  // it goes on counting, at the new rate
        const unsigned timer = (reg - TIMER0) / 4;
        timers_[timer] = {.cycle = cycle_now(), .ticks = ticks_now(timer)};
      }
      reg_(reg) = value;
  }
  update_irqs();
  plan();
}

}  // namespace costar::target::rp2040

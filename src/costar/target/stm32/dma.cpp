#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/rcc.hpp"

#include <algorithm>
#include <format>
#include <span>
#include <stdexcept>

namespace costar::target::stm32 {

namespace {

enum : uint32_t { LISR = 0x00, HISR = 0x04, LIFCR = 0x08, HIFCR = 0x0C, kFirstStream = 0x10, kStreamSize = 0x18 };
enum : uint32_t { SCR = 0x00, SNDTR = 0x04, SPAR = 0x08, SM0AR = 0x0C, SM1AR = 0x10, SFCR = 0x14 };

// SxCR
constexpr uint32_t kEnable = bit(0), kDirectErrorIe = bit(1), kErrorIe = bit(2), kHalfIe = bit(3), kDoneIe = bit(4),
                   kPeripheralFlow = bit(5), kCircular = bit(8), kPeripheralIncrement = bit(9),
                   kMemoryIncrement = bit(10), kIncrementBy4 = bit(15), kDoubleBuffer = bit(18), kSecondBuffer = bit(19);
constexpr uint32_t kInterruptEnables = kDirectErrorIe | kErrorIe | kHalfIe | kDoneIe;
// SxFCR
constexpr uint32_t kFifoMode = bit(2), kFifoErrorIe = bit(7);
// A stream's flags in LISR and HISR, before shifting.
constexpr uint32_t kFifoError = bit(0), kDirectError = bit(2), kError = bit(3), kHalf = bit(4), kDone = bit(5);
constexpr uint32_t kAllFlags = kFifoError | kDirectError | kError | kHalf | kDone;

enum Direction : uint32_t { kFromPeripheral, kToPeripheral, kMemoryToMemory };

// Requests served at one instant.  Eight streams that all run to their end need
// fewer; a circular one that misses its peripheral's data register never ends.
constexpr uint32_t kMostAtOnce = 8 * 0x1'0000;

constexpr uint32_t at(unsigned stream, uint32_t reg) { return kFirstStream + stream * kStreamSize + reg; }
constexpr unsigned flag_shift(unsigned stream) {
  constexpr unsigned kShifts[] = {0, 6, 16, 22};
  return kShifts[stream % 4];
}

Direction direction(uint32_t control) { return static_cast<Direction>(bits(control, 6, 2)); }
uint32_t peripheral_size(uint32_t control) { return 1u << bits(control, 11, 2); }
// Without the FIFO, memory is accessed in the peripheral's size.
uint32_t memory_size(uint32_t control, uint32_t fifo_control) {
  return (fifo_control & kFifoMode) != 0 ? 1u << bits(control, 13, 2) : peripheral_size(control);
}
uint32_t burst(uint32_t field) { return field == 0 ? 1 : 2u << field; }

Registers table() {
  Registers all = {{LISR, "LISR"}, {HISR, "HISR"}, {LIFCR, "LIFCR"}, {HIFCR, "HIFCR"}};
  for (unsigned s = 0; s < 8; ++s) {
    all.push_back({at(s, SCR), std::format("S{}CR", s)});
    all.push_back({at(s, SNDTR), std::format("S{}NDTR", s)});
    all.push_back({at(s, SPAR), std::format("S{}PAR", s)});
    all.push_back({at(s, SM0AR), std::format("S{}M0AR", s)});
    all.push_back({at(s, SM1AR), std::format("S{}M1AR", s)});
    all.push_back({at(s, SFCR), std::format("S{}FCR", s), 0x21});
  }
  return all;
}

}  // namespace

Dma::Dma(Chip& chip, const PeripheralSpec& spec)
    : DmaController(chip, spec, table()), copies_memory_(flag_param(spec, "memory_to_memory", false)) {
  for (unsigned s = 0; s < 8; ++s) {
    const std::string key = std::format("stream{}", s);
    requests_[s] = words(text_param(spec, key, "- - - - - - - -"));
    if (requests_[s].size() == 16) channel_bits_ = 4;
    if (requests_[s].size() != 8 && requests_[s].size() != 16) {
      throw std::invalid_argument(name() + ": " + key + " needs a request for each of 8 or 16 channels");
    }
  }
}

std::vector<Dma::Route> Dma::routes(std::string_view request) const {
  std::vector<Route> found;
  for (unsigned stream = 0; stream < 8; ++stream) {
    for (unsigned channel = 0; channel < requests_[stream].size(); ++channel) {
      std::string_view joined = requests_[stream][channel];
      while (!joined.empty()) {
        const size_t plus = joined.find('+');
        if (joined.substr(0, plus) == request) found.push_back({stream, channel});
        joined = plus == std::string_view::npos ? std::string_view{} : joined.substr(plus + 1);
      }
    }
  }
  return found;
}

// ── Registers ─────────────────────────────────────────────────────────

uint32_t& Dma::control(unsigned stream) { return reg_(at(stream, SCR)); }
uint32_t Dma::control(unsigned stream) const { return reg_(at(stream, SCR)); }
uint32_t& Dma::count(unsigned stream) { return reg_(at(stream, SNDTR)); }
bool Dma::enabled(unsigned stream) const { return (control(stream) & kEnable) != 0; }

uint32_t Dma::value(uint32_t reg) const {
  if (reg == LIFCR || reg == HIFCR) return 0;
  if (reg >= kFirstStream && (reg - kFirstStream) % kStreamSize == SFCR) {
    const uint32_t fill = streams_[(reg - kFirstStream) / kStreamSize].fill;
    const uint32_t level = fill == 0 ? 4 : fill == 16 ? 5 : fill / 4;  // FS
    return (reg_(reg) & ~0x38u) | level << 3;
  }
  return reg_(reg);
}

void Dma::connect() {
  for (unsigned s = 0; s < 8; ++s) done_[s].connect(chip_, std::format("{}_stream{}_tc", name(), s));
}

void Dma::on_reset() {
  for (DmaRequest& done : done_) done.reset();
  for (Stream& s : streams_) s = {.requested = s.requested & ~s.pulsed};
  next_copy_ = kNever;
}

void Dma::on_write(uint32_t reg, uint32_t value) {
  if (reg == LISR || reg == HISR) return;
  if (reg == LIFCR || reg == HIFCR) {
    reg_(reg == LIFCR ? LISR : HISR) &= ~value;
    const unsigned first = reg == LIFCR ? 0 : 4;
    for (unsigned s = first; s < first + 4; ++s) update_interrupt(s);
    return;
  }
  const unsigned stream = (reg - kFirstStream) / kStreamSize;
  const uint32_t which = (reg - kFirstStream) % kStreamSize;
  if (which == SCR) return write_control(stream, value);
  if (enabled(stream)) {
    // In double-buffer mode the address of the buffer not in use may change.
    const bool second_in_use = (control(stream) & kSecondBuffer) != 0;
    const bool idle_buffer = (control(stream) & kDoubleBuffer) != 0 && which == (second_in_use ? SM0AR : SM1AR);
    if (which == SFCR) {
      reg_(reg) = (reg_(reg) & ~kFifoErrorIe) | (value & kFifoErrorIe);
      return;
    }
    if (!idle_buffer) {
      return warn_once(reg | 2, register_name(reg) + " is written while its stream is enabled: ignored");
    }
  }
  reg_(reg) = which == SNDTR ? value & 0xFFFF : value;
}

void Dma::write_control(unsigned stream, uint32_t value) {
  value &= channel_bits_ == 4 ? 0x1FFF'FFFF : 0x0FFF'FFFF;
  const uint32_t before = control(stream);
  if ((before & kEnable) != 0) {
    if ((value & kEnable) != 0) {
      constexpr uint32_t kFree = kInterruptEnables;
      if (((before ^ value) & ~kFree & ~kSecondBuffer) != 0) {
        warn_once(at(stream, SCR) | 2, register_name(at(stream, SCR)) + "'s configuration is written while its stream is enabled: ignored");
      }
      control(stream) = (before & ~kFree) | (value & kFree);
    } else {
      control(stream) = (value & ~kSecondBuffer) | (before & kSecondBuffer);
      stop(stream);
    }
    return update_interrupt(stream);
  }
  control(stream) = value;
  update_interrupt(stream);
  if ((value & kEnable) != 0) start(stream);
}

// ── Flags ─────────────────────────────────────────────────────────────

uint32_t Dma::flags(unsigned stream) const { return reg_(stream < 4 ? LISR : HISR) >> flag_shift(stream) & kAllFlags; }

void Dma::raise(unsigned stream, uint32_t flags) {
  reg_(stream < 4 ? LISR : HISR) |= flags << flag_shift(stream);
  update_interrupt(stream);
}

void Dma::update_interrupt(unsigned stream) {
  const uint32_t raised = flags(stream);
  const uint32_t control = this->control(stream);
  const auto active = [&](uint32_t flag, uint32_t enable) { return (raised & flag) != 0 && (control & enable) != 0; };
  const bool fifo_error = (raised & kFifoError) != 0 && (reg_(at(stream, SFCR)) & kFifoErrorIe) != 0;
  set_irq(stream, active(kDone, kDoneIe) || active(kHalf, kHalfIe) || active(kError, kErrorIe) ||
                      active(kDirectError, kDirectErrorIe) || fifo_error);
  done_[stream].set((raised & kDone) != 0);
}

// ── Streams ───────────────────────────────────────────────────────────

void Dma::start(unsigned stream) {
  Stream& s = streams_[stream];
  const uint32_t control = this->control(stream);
  if (flags(stream) != 0) {
    warn_once(at(stream, SCR) | 3, std::format("stream {} is enabled with flags of its last transfer still set", stream));
  }
  if (!check(stream)) return;
  s.reload = count(stream);
  s.peripheral = reg_(at(stream, SPAR));
  const bool second = (control & kDoubleBuffer) != 0 && (control & kSecondBuffer) != 0;
  s.memory = reg_(at(stream, second ? SM1AR : SM0AR));
  s.fill = 0;
  s.moved = 0;
  s.last_item = false;
  if (s.reload == 0 && (control & kPeripheralFlow) == 0) {
    this->control(stream) &= ~kEnable;  // nothing to move
    return;
  }
  if (direction(control) == kMemoryToMemory) return schedule_copy();
  serve();
}

// What the hardware refuses, and what isn't possible.
bool Dma::check(unsigned stream) {
  const uint32_t control = this->control(stream);
  const uint32_t fifo_control = reg_(at(stream, SFCR));
  const auto refuse = [&](uint32_t flag, const std::string& why) {
    warn_once(at(stream, SCR) | 1, std::format("stream {} does not start: {}", stream, why));
    this->control(stream) &= ~kEnable;
    raise(stream, flag);
    return false;
  };
  if (direction(control) == 3) return refuse(kError, "DIR is 3");
  if (bits(control, 11, 2) == 3 || bits(control, 13, 2) == 3) return refuse(kError, "a data size of 3");
  if ((fifo_control & kFifoMode) != 0) {
    // A memory burst must fit the FIFO threshold a whole number of times.
    const uint32_t beat = memory_size(control, fifo_control);
    const uint32_t memory_burst = burst(bits(control, 23, 2)) * beat;
    const uint32_t threshold = 4 * (bits(fifo_control, 0, 2) + 1);
    const bool fits = memory_burst <= 16 && threshold % memory_burst == 0;
    if (memory_burst > beat && !fits) return refuse(kFifoError, "its memory burst does not fit the FIFO threshold");
  } else if (bits(control, 23, 2) != 0 || bits(control, 21, 2) != 0) {
    warn_once(at(stream, SFCR) | 1, std::format("stream {}: bursts need FIFO mode: single transfers are used", stream));
  }
  if (direction(control) == kMemoryToMemory) {
    if ((control & (kCircular | kDoubleBuffer)) != 0) return refuse(kError, "memory-to-memory cannot be circular");
    if (!copies_memory_) {
      return refuse(kError, "this controller cannot copy from memory to memory");
    }
  }
  return true;
}

// Firmware switched the stream off.
void Dma::stop(unsigned stream) {
  if (direction(control(stream)) == kFromPeripheral) write_memory(stream, true);
  streams_[stream].fill = 0;
  schedule_copy();
  raise(stream, kDone);
}

void Dma::set_request(Route route, bool level) {
  Stream& s = streams_[route.stream];
  if (level) {
    s.requested |= bit(route.channel);
    serve();
  } else {
    s.requested &= ~bit(route.channel);
    s.pulsed &= ~bit(route.channel);
  }
}

void Dma::pulse_request(Route route) {
  if (!running(route)) return;
  streams_[route.stream].pulsed |= bit(route.channel);
  set_request(route, true);
}

bool Dma::running(Route route) const {
  const uint32_t control = this->control(route.stream);
  return works() && (control & kEnable) != 0 && channel_of(control) == route.channel;
}

uint32_t Dma::remaining(Route route) const { return running(route) ? reg_(at(route.stream, SNDTR)) : 0; }

bool Dma::repeats(Route route) const {
  return running(route) && (control(route.stream) & (kCircular | kDoubleBuffer)) != 0;
}

void Dma::finish(Route route) {
  if (!running(route) || (control(route.stream) & kPeripheralFlow) == 0) return;
  // Within serve(), it is the item being moved that is the last one.
  if (serving_) streams_[route.stream].last_item = true; else finish_block(route.stream);
}

// Serve every stream that has a request, until none has.
void Dma::serve() {
  if (serving_ || clock_hz() == 0 || (rcc() != nullptr && rcc()->changes_clocks())) return;
  serving_ = true;
  for (uint32_t served = 0;; ++served) {
    int best = -1;
    for (unsigned s = 0; s < 8; ++s) {
      const uint32_t control = this->control(s);
      if ((control & kEnable) == 0 || (streams_[s].requested & bit(channel_of(control))) == 0) continue;
      if (direction(control) == kMemoryToMemory) continue;
      if (best < 0 || bits(control, 16, 2) > bits(this->control(static_cast<unsigned>(best)), 16, 2)) best = static_cast<int>(s);
    }
    if (best < 0) break;
    if (served == kMostAtOnce) {
      const auto stream = static_cast<unsigned>(best);
      unsupported(std::format("stream {} would go on for ever: what it moves at 0x{:08x} (S{}PAR) does not end its request", stream,
                              streams_[stream].peripheral, stream));
      break;
    }
    serve(static_cast<unsigned>(best));
  }
  serving_ = false;
}

// One request: a burst of items.
void Dma::serve(unsigned stream) {
  Stream& s = streams_[stream];
  const uint32_t channel = bit(channel_of(control(stream)));
  if ((s.pulsed & channel) != 0) {
    s.pulsed &= ~channel;
    s.requested &= ~channel;
  }
  const bool fifo = (reg_(at(stream, SFCR)) & kFifoMode) != 0;
  const uint32_t items = fifo ? burst(bits(control(stream), 21, 2)) : 1;
  for (uint32_t i = 0; i < items && enabled(stream); ++i) {
    if (!move_item(stream)) return bus_error(stream);
    item_done(stream);
  }
}

bool Dma::move_item(unsigned stream) {
  return direction(control(stream)) == kFromPeripheral ? from_peripheral(stream) : to_peripheral(stream);
}

bool Dma::from_peripheral(unsigned stream) {
  Stream& s = streams_[stream];
  const uint32_t size = peripheral_size(control(stream));
  if (!bus_read(s.peripheral, std::span(s.fifo).subspan(s.fill, size), Port::Second)) return false;
  s.fill += size;
  const uint32_t fifo_control = reg_(at(stream, SFCR));
  const uint32_t threshold = (fifo_control & kFifoMode) != 0 ? 4 * (bits(fifo_control, 0, 2) + 1) : size;
  return s.fill < threshold || write_memory(stream, false);
}

bool Dma::to_peripheral(unsigned stream) {
  Stream& s = streams_[stream];
  const uint32_t size = peripheral_size(control(stream));
  if (!read_memory(stream, size)) return false;
  std::array<uint8_t, 4> item{};
  std::copy_n(s.fifo.begin(), size, item.begin());
  std::copy(s.fifo.begin() + size, s.fifo.end(), s.fifo.begin());
  s.fill -= size;
  return bus_write(s.peripheral, std::span(item).first(size), Port::Second);
}

// Empty the FIFO into memory, in units of the memory's size; `everything`
// also writes a rest that is smaller, as a flush does.
bool Dma::write_memory(unsigned stream, bool everything) {
  Stream& s = streams_[stream];
  const uint32_t control = this->control(stream);
  const uint32_t size = memory_size(control, reg_(at(stream, SFCR)));
  uint32_t done = 0;
  bool good = true;
  while (good && (s.fill - done >= size || (everything && done < s.fill))) {
    const uint32_t part = std::min(size, s.fill - done);
    good = bus_write(s.memory, std::span<const uint8_t>(s.fifo).subspan(done, part));
    if ((control & kMemoryIncrement) != 0) s.memory += size;
    done += part;
  }
  std::copy(s.fifo.begin() + done, s.fifo.end(), s.fifo.begin());
  s.fill -= done;
  return good;
}

// Have at least `bytes` in the FIFO.
bool Dma::read_memory(unsigned stream, uint32_t bytes) {
  Stream& s = streams_[stream];
  const uint32_t control = this->control(stream);
  const uint32_t size = memory_size(control, reg_(at(stream, SFCR)));
  while (s.fill < bytes) {
    if (!bus_read(s.memory, std::span(s.fifo).subspan(s.fill, size))) return false;
    if ((control & kMemoryIncrement) != 0) s.memory += size;
    s.fill += size;
  }
  return true;
}

void Dma::item_done(unsigned stream) {
  Stream& s = streams_[stream];
  const uint32_t control = this->control(stream);
  if ((control & kPeripheralIncrement) != 0) {
    s.peripheral += (control & kIncrementBy4) != 0 ? 4 : peripheral_size(control);
  }
  if ((control & kPeripheralFlow) != 0) {
    count(stream) = 0xFFFF - ++s.moved;  // the peripheral says when it is over
    if (s.last_item) finish_block(stream);
    return;
  }
  // An odd length is half done after the smaller half.
  if (--count(stream) == s.reload - s.reload / 2 && s.reload > 1) raise(stream, kHalf);
  if (count(stream) == 0) finish_block(stream);
}

void Dma::finish_block(unsigned stream) {
  Stream& s = streams_[stream];
  if (direction(control(stream)) != kToPeripheral && !write_memory(stream, true)) return bus_error(stream);
  s.fill = 0;
  uint32_t& control = this->control(stream);
  const Route request{stream, channel_of(control)};
  if ((control & kDoubleBuffer) != 0) {
    control ^= kSecondBuffer;
    s.memory = reg_(at(stream, (control & kSecondBuffer) != 0 ? SM1AR : SM0AR));
  } else if ((control & kCircular) != 0) {
    s.memory = reg_(at(stream, SM0AR));
  } else {
    control &= ~kEnable;
  }
  if ((control & kEnable) != 0) {
    s.peripheral = reg_(at(stream, SPAR));
    count(stream) = s.reload;
  }
  s.last_item = false;
  raise(stream, kDone);
  if (direction(control) != kMemoryToMemory) done(request);
}

void Dma::bus_error(unsigned stream) {
  warn_once(at(stream, SPAR) | 1, std::format("stream {} met an address where nothing answers (0x{:08x}, 0x{:08x})", stream,
                                              streams_[stream].peripheral, streams_[stream].memory));
  control(stream) &= ~kEnable;
  streams_[stream].fill = 0;
  raise(stream, kError);
}

// ── Memory to memory ──────────────────────────────────────────────────

void Dma::schedule_copy() {
  bool copying = false;
  for (unsigned s = 0; s < 8; ++s) copying |= enabled(s) && direction(control(s)) == kMemoryToMemory;
  if (!copying || clock_hz() == 0) {
    next_copy_ = kNever;
  } else if (next_copy_ == kNever) {
    next_copy_ = time_add(chip_.now(), ticks_to_ns(kCyclesPerFifo, clock_hz()));
  }
  chip_.schedule(*this, next_copy_);
}

void Dma::on_time() {
  next_copy_ = kNever;
  for (unsigned s = 0; s < 8; ++s) {
    if (enabled(s) && direction(control(s)) == kMemoryToMemory) copy_chunk(s);
  }
  schedule_copy();
}

// The "peripheral" address is the source.
void Dma::copy_chunk(unsigned stream) {
  const uint32_t items = 16 / peripheral_size(control(stream));
  for (uint32_t i = 0; i < items && enabled(stream); ++i) {
    if (!from_peripheral(stream)) return bus_error(stream);
    item_done(stream);
  }
}

// ── Request lines ─────────────────────────────────────────────────────

void DmaRequest::connect(Chip& chip, std::string_view request, DmaUser* user) {
  for (const char* controller : {"dma1", "dma2", "dmamux1", "dmamux2", "mdma"}) {
    auto* dma = dynamic_cast<DmaController*>(chip.find(controller));
    if (dma == nullptr) continue;
    for (const DmaController::Route route : dma->routes(request)) {
      targets_.push_back({dma, route});
      if (user != nullptr) dma->tell_when_done(route, *user);
    }
  }
}

void DmaRequest::set(bool level) {
  if (level == level_) return;
  level_ = level;
  for (const Target& t : targets_) t.dma->set_request(t.route, level);
}

void DmaRequest::pulse() {
  for (const Target& t : targets_) t.dma->pulse_request(t.route);
}

void DmaRequest::finish() {
  for (const Target& t : targets_) t.dma->finish(t.route);
}

uint32_t DmaRequest::remaining() const {
  uint32_t most = 0;
  for (const Target& t : targets_) most = std::max(most, t.dma->remaining(t.route));
  return most;
}

bool DmaRequest::repeats() const {
  return std::ranges::any_of(targets_, [](const Target& t) { return t.dma->repeats(t.route); });
}

}  // namespace costar::target::stm32

// The DMA controller of channels, of the F0, F1, F3, L0, L1, L4, G0, G4 and WB
// (RM0008 ch. 13, RM0351 ch. 11), and the request multiplexer in front of it
// (DMAMUX; RM0444 ch. 11).
//
// A transfer happens at the instant of its request.  Channels that can go at the
// same instant do so in order of priority, then number.  A memory-to-memory copy
// moves kItemsAtOnce items every kCyclesPerItem cycles each.
#include <algorithm>
#include <array>
#include <charconv>
#include <format>
#include <span>
#include <stdexcept>

#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/syscfg.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

// ── DMA ───────────────────────────────────────────────────────────────
//
// Board: `irqs` are the channels' lines.  Parameters:
//   channels               7
//   channel1 to channel8   the requests of each.  "tim2_ch3+usart3_tx": any of
//                          them starts a transfer, as on the F1 (and one channel
//                          serves one at a time).  Several words are the choices of
//                          CSELR, from 0 on: "adc1 - spi1_rx".  A request with
//                          "?9" goes there only if bit 9 of SYSCFG_CFGR1 is set,
//                          and one with "?!9" only if it is clear ("?11?!13": both).
//                          Without these a DMAMUX brings the requests.
enum : uint32_t { ISR = 0x00, IFCR = 0x04, kFirstChannel = 0x08, kChannelSize = 0x14, CSELR = 0xA8 };
enum : uint32_t { CCR = 0x0, CNDTR = 0x4, CPAR = 0x8, CMAR = 0xC };

// CCR
constexpr uint32_t kEnable = bit(0), kDoneIe = bit(1), kHalfIe = bit(2), kErrorIe = bit(3), kFromMemory = bit(4),
                   kCircular = bit(5), kPeripheralIncrement = bit(6), kMemoryIncrement = bit(7), kMemoryToMemory = bit(14);
constexpr uint32_t kInterruptEnables = kDoneIe | kHalfIe | kErrorIe;
// A channel's flags in ISR, before shifting.
constexpr uint32_t kGlobal = bit(0), kDone = bit(1), kHalf = bit(2), kError = bit(3);

constexpr unsigned kMostChannels = 8;
constexpr unsigned kItemsAtOnce = 8, kCyclesPerItem = 5;

// Requests served at one instant.  Channels that all run to their end need
// fewer; a circular one that misses its peripheral's data register never ends.
constexpr uint32_t kMostAtOnce = kMostChannels * 0x1'0000;

constexpr uint32_t at(unsigned channel, uint32_t reg) { return kFirstChannel + channel * kChannelSize + reg; }

// A peripheral's request at a channel.
struct Request {
  std::string name;
  uint32_t selection = 0;  // CSELR's value for it
  uint32_t remap_set = 0, remap_clear = 0;  // bits of SYSCFG_CFGR1 that bring it here
};

Request parse_request(std::string_view text, uint32_t selection, const std::string& owner) {
  Request request{.name = std::string(text.substr(0, text.find('?'))), .selection = selection};
  text.remove_prefix(request.name.size());
  while (!text.empty()) {
    text.remove_prefix(1);
    const bool set = !text.starts_with('!');
    if (!set) text.remove_prefix(1);
    unsigned n = 0;
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), n);
    text.remove_prefix(static_cast<size_t>(end - text.data()));
    if (error != std::errc{} || n > 31 || !(text.empty() || text.starts_with('?'))) {
      throw std::invalid_argument(owner + ": a request that SYSCFG moves is written \"usart1_tx?9\" or \"usart1_tx?!9\"");
    }
    (set ? request.remap_set : request.remap_clear) |= bit(n);
  }
  return request;
}

unsigned channel_count(const PeripheralSpec& spec) {
  const int64_t channels = int_param(spec, "channels", 7);
  if (channels < 1 || channels > kMostChannels) throw std::invalid_argument(spec.name + ": 1 to 8 channels");
  return static_cast<unsigned>(channels);
}

bool has_selection(const PeripheralSpec& spec) {
  for (unsigned c = 0; c < channel_count(spec); ++c) {
    if (words(text_param(spec, std::format("channel{}", c + 1), "")).size() > 1) return true;
  }
  return false;
}

Registers table(const PeripheralSpec& spec) {
  Registers all = {{ISR, "ISR"}, {IFCR, "IFCR"}};
  for (unsigned c = 0; c < channel_count(spec); ++c) {
    all.push_back({at(c, CCR), std::format("CCR{}", c + 1)});
    all.push_back({at(c, CNDTR), std::format("CNDTR{}", c + 1)});
    all.push_back({at(c, CPAR), std::format("CPAR{}", c + 1)});
    all.push_back({at(c, CMAR), std::format("CMAR{}", c + 1)});
  }
  if (has_selection(spec)) all.push_back({CSELR, "CSELR"});
  return all;
}

class DmaV1 final : public DmaController, public RemappedDma {
 public:
  DmaV1(Chip& chip, const PeripheralSpec& spec) : DmaController(chip, spec, table(spec)), count_(channel_count(spec)) {
    for (unsigned c = 0; c < count_; ++c) {
      const std::vector<std::string> choices = words(text_param(spec, std::format("channel{}", c + 1), ""));
      for (size_t selection = 0; selection < choices.size(); ++selection) {
        std::string_view joined = choices[selection];
        while (!joined.empty()) {
          const size_t plus = joined.find('+');
          const std::string_view one = joined.substr(0, plus);
          if (one != "-") requests_[c].push_back(parse_request(one, static_cast<uint32_t>(selection), name()));
          joined = plus == std::string_view::npos ? std::string_view{} : joined.substr(plus + 1);
        }
      }
      if (requests_[c].size() > 32) throw std::invalid_argument(name() + ": more than 32 requests at a channel");
    }
  }

  // Route::channel is the request's place in requests_, or 0 for a DMAMUX's.
  std::vector<Route> routes(std::string_view request) const override {
    std::vector<Route> found;
    for (unsigned c = 0; c < count_; ++c) {
      for (unsigned i = 0; i < requests_[c].size(); ++i) {
        if (requests_[c][i].name == request) found.push_back({c, i});
      }
    }
    return found;
  }

  void set_request(Route route, bool level) override {
    if (route.stream >= count_) return;
    Channel& channel = channels_[route.stream];
    if (level) {
      channel.requested |= bit(route.channel);
      serve();
    } else {
      channel.requested &= ~bit(route.channel);
      channel.pulsed &= ~bit(route.channel);
    }
  }

  void pulse_request(Route route) override {
    if (!running(route)) return;
    channels_[route.stream].pulsed |= bit(route.channel);
    set_request(route, true);
  }

  uint32_t remaining(Route route) const override { return running(route) ? reg_(at(route.stream, CNDTR)) : 0; }
  bool repeats(Route route) const override { return running(route) && (control(route.stream) & kCircular) != 0; }

  void requests_moved() override { serve(); }

 private:
  struct Channel {
    uint32_t reload = 0;      // CNDTR when it was enabled
    uint32_t peripheral = 0;  // the addresses in use
    uint32_t memory = 0;
    uint32_t requested = 0;   // requests that are there, one bit each
    uint32_t pulsed = 0;      // of those, the ones served once
  };

  void connect() override { remap_ = part<DmaRemap>("syscfg"); }

  void on_reset() override {
    for (Channel& c : channels_) c = {.requested = c.requested & ~c.pulsed};
    next_copy_ = kNever;
  }

  void on_state(StateIo& io) override {
    for (Channel& c : channels_) io(c.reload, c.peripheral, c.memory, c.requested, c.pulsed);
    io(next_copy_);
  }

  void on_clock() override { schedule_copy(); }
  void clocks_settled() override { serve(); }
  std::vector<Time*> deadlines() override { return {&next_copy_}; }
  void deadlines_moved() override { schedule_copy(); }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t control(unsigned channel) const { return reg_(at(channel, CCR)); }
  bool enabled(unsigned channel) const { return (control(channel) & kEnable) != 0; }
  bool copies(unsigned channel) const { return (~control(channel) & (kEnable | kMemoryToMemory)) == 0; }

  uint32_t value(uint32_t reg) const override { return reg == IFCR ? 0 : reg_(reg); }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == ISR) return;
    if (reg == IFCR) {
      for (unsigned c = 0; c < count_; ++c) {
        const uint32_t cleared = bits(value, 4 * c, 4);
        set_flags(c, (cleared & kGlobal) != 0 ? 0 : flags(c) & ~cleared);
      }
      return;
    }
    if (reg == CSELR) {
      reg_(reg) = value;
      return serve();
    }
    const unsigned channel = (reg - kFirstChannel) / kChannelSize;
    const uint32_t which = (reg - kFirstChannel) % kChannelSize;
    if (which == CCR) return write_control(channel, value & 0x7FFF);
    if (enabled(channel)) return warn_once(reg | 2, register_name(reg) + " is written while its channel is enabled: ignored");
    reg_(reg) = which == CNDTR ? value & 0xFFFF : value;
  }

  void write_control(unsigned channel, uint32_t value) {
    const uint32_t before = control(channel);
    const bool stays_on = (before & value & kEnable) != 0;
    if (stays_on && ((before ^ value) & ~kInterruptEnables) != 0) {
      warn_once(at(channel, CCR) | 2, register_name(at(channel, CCR)) + "'s configuration is written while its channel is enabled: ignored");
      value = (before & ~kInterruptEnables) | (value & kInterruptEnables);
    }
    reg_(at(channel, CCR)) = value;
    update_interrupt(channel);
    if ((before & kEnable) == 0 && (value & kEnable) != 0) start(channel);
    schedule_copy();
  }

  uint32_t flags(unsigned channel) const { return bits(reg_(ISR), 4 * channel, 4); }

  void set_flags(unsigned channel, uint32_t flags) {
    flags &= ~kGlobal;
    if (flags != 0) flags |= kGlobal;
    reg_(ISR) = (reg_(ISR) & ~(0xFu << 4 * channel)) | flags << 4 * channel;
    update_interrupt(channel);
  }

  void update_interrupt(unsigned channel) {
    // The enables are where the flags are.
    set_irq(channel, (flags(channel) & control(channel) & kInterruptEnables) != 0);
  }

  // ── Requests ────────────────────────────────────────────────────────

  // Those of its requests that reach a channel now.
  uint32_t connected(unsigned channel) const {
    const std::vector<Request>& requests = requests_[channel];
    if (requests.empty()) return bit(0);  // the DMAMUX's
    const uint32_t selection = has(CSELR) ? bits(reg_(CSELR), 4 * channel, 4) : 0;
    uint32_t all = 0;
    for (unsigned i = 0; i < requests.size(); ++i) {
      const Request& request = requests[i];
      const uint32_t remapped = remap_ == nullptr ? request.remap_set : remap_->dma_remaps();
      const bool moved_away = (~remapped & request.remap_set) != 0 || (remapped & request.remap_clear) != 0;
      if (request.selection == selection && !moved_away) all |= bit(i);
    }
    return all;
  }

  bool running(Route route) const {
    return works() && route.stream < count_ && enabled(route.stream) && (connected(route.stream) & bit(route.channel)) != 0;
  }

  void start(unsigned channel) {
    Channel& c = channels_[channel];
    c.reload = reg_(at(channel, CNDTR));
    c.peripheral = reg_(at(channel, CPAR));
    c.memory = reg_(at(channel, CMAR));
    const uint32_t control = this->control(channel);
    if (bits(control, 8, 2) == 3 || bits(control, 10, 2) == 3) return unsupported(std::format("channel {}: a data size of 3", channel + 1));
    if ((control & kMemoryToMemory) != 0 && (control & kCircular) != 0) {
      return unsupported(std::format("channel {}: a circular memory-to-memory copy", channel + 1));
    }
    serve();
  }

  // Serve every channel that has a request, until none has.
  void serve() {
    if (serving_ || clock_hz() == 0 || (rcc() != nullptr && rcc()->changes_clocks())) return;
    serving_ = true;
    for (uint32_t served = 0;; ++served) {
      int best = -1;
      uint32_t best_priority = 0;
      for (unsigned c = 0; c < count_; ++c) {
        const uint32_t control = this->control(c);
        const bool waits = (control & (kEnable | kMemoryToMemory)) == kEnable && reg_(at(c, CNDTR)) != 0;
        if (!waits || channels_[c].requested == 0 || (channels_[c].requested & connected(c)) == 0) continue;
        const uint32_t priority = bits(control, 12, 2);
        if (best >= 0 && priority <= best_priority) continue;
        best = static_cast<int>(c);
        best_priority = priority;
      }
      if (best < 0) break;
      const auto channel = static_cast<unsigned>(best);
      if (served == kMostAtOnce) {
        unsupported(std::format("channel {0} would go on for ever: what it moves at 0x{1:08x} (CPAR{0}) does not end its request",
                                channel + 1, channels_[channel].peripheral));
        break;
      }
      const uint32_t once = channels_[channel].pulsed & connected(channel);
      channels_[channel].pulsed &= ~once;
      channels_[channel].requested &= ~once;
      move_item(channel);
    }
    serving_ = false;
  }

  // ── Transfers ───────────────────────────────────────────────────────

  // Each side has its size: a smaller source is extended with zeros, a larger
  // one loses its upper bytes.
  void move_item(unsigned channel) {
    Channel& c = channels_[channel];
    const uint32_t control = this->control(channel);
    const uint32_t peripheral_size = 1u << bits(control, 8, 2), memory_size = 1u << bits(control, 10, 2);
    const bool from_memory = (control & kFromMemory) != 0;
    std::array<uint8_t, 4> item{};
    const std::span<uint8_t> bytes(item);
    const bool moved = from_memory ? bus_read(c.memory, bytes.first(memory_size)) && bus_write(c.peripheral, bytes.first(peripheral_size))
                                   : bus_read(c.peripheral, bytes.first(peripheral_size)) && bus_write(c.memory, bytes.first(memory_size));
    if (!moved) return bus_error(channel);
    if ((control & kPeripheralIncrement) != 0) c.peripheral += peripheral_size;
    if ((control & kMemoryIncrement) != 0) c.memory += memory_size;

    uint32_t& left = reg_(at(channel, CNDTR));
    // An odd length is half done after the smaller half.
    if (--left == c.reload - c.reload / 2 && c.reload > 1) set_flags(channel, flags(channel) | kHalf);
    if (left != 0) return;
    if ((control & kCircular) != 0) {
      left = c.reload;
      c.peripheral = reg_(at(channel, CPAR));
      c.memory = reg_(at(channel, CMAR));
    }
    set_flags(channel, flags(channel) | kDone);  // EN stays, and does nothing more
    if ((control & kMemoryToMemory) != 0) return;
    const uint32_t requests = connected(channel);
    for (unsigned i = 0; i < 32; ++i) {
      if ((requests & bit(i)) != 0) done({channel, i});
    }
  }

  void bus_error(unsigned channel) {
    const Channel& c = channels_[channel];
    warn_once(at(channel, CPAR) | 1, std::format("channel {} met an address where nothing answers (0x{:08x}, 0x{:08x})", channel + 1,
                                                 c.peripheral, c.memory));
    reg_(at(channel, CCR)) &= ~kEnable;
    set_flags(channel, flags(channel) | kError);
  }

  // ── Memory to memory ────────────────────────────────────────────────

  void schedule_copy() {
    bool copying = false;
    for (unsigned c = 0; c < count_; ++c) copying |= copies(c) && reg_(at(c, CNDTR)) != 0;
    if (!copying || clock_hz() == 0) {
      next_copy_ = kNever;
    } else if (next_copy_ == kNever) {
      next_copy_ = time_add(chip_.now(), ticks_to_ns(kItemsAtOnce * kCyclesPerItem, clock_hz()));
    }
    chip_.schedule(*this, next_copy_);
  }

  void on_time() override {
    next_copy_ = kNever;
    for (unsigned c = 0; c < count_; ++c) {
      for (unsigned i = 0; i < kItemsAtOnce && copies(c) && reg_(at(c, CNDTR)) != 0; ++i) move_item(c);
    }
    schedule_copy();
  }

  const unsigned count_;
  std::array<std::vector<Request>, kMostChannels> requests_;
  const DmaRemap* remap_ = nullptr;
  std::array<Channel, kMostChannels> channels_{};
  Time next_copy_ = kNever;
  bool serving_ = false;  // within serve(): requests that change now are seen by its loop
};

// ── DMAMUX ────────────────────────────────────────────────────────────
//
// Any request to any channel, and requests made from an EXTI line's edges by its
// generators.
//
// Unsupported: synchronisation, and generators with other signals than EXTI lines.
//
// Board: `irqs` = the overrun interrupt.  Parameters:
//   outputs    the channels behind it, in order: "dma1:7 dma2:5"
//   requests   the peripherals' numbers in the manual's table: "5:adc1 10:i2c1_rx"
//   generators      how many there are (4)
//   signals    of the generators, by number, if they aren't the 16 EXTI lines: "- - exti0"
enum : uint32_t { kStatus = 0x80, kClear = 0x84, kGenerators = 0x100, kGeneratorStatus = 0x140, kGeneratorClear = 0x144 };
constexpr uint32_t kGeneratorOn = bit(16), kGeneratorOverrunIe = bit(8), kSynchronised = bit(16);

struct Output {
  std::string controller;
  unsigned channel;
};

std::vector<Output> outputs_of(const PeripheralSpec& spec) {
  std::vector<Output> all;
  for (const std::string& text : words(text_param(spec, "outputs", "dma1:7"))) {
    const size_t colon = text.find(':');
    if (colon == std::string::npos) throw std::invalid_argument(spec.name + ": outputs are written \"dma1:7 dma2:5\"");
    const unsigned long count = std::stoul(text.substr(colon + 1));
    for (unsigned c = 0; c < count; ++c) all.push_back({text.substr(0, colon), c});
  }
  if (all.size() > 16) throw std::invalid_argument(spec.name + ": at most 16 outputs");
  return all;
}

uint32_t generator_count(const PeripheralSpec& spec) {
  const int64_t count = int_param(spec, "generators", 4);
  if (count < 0 || count > 8) throw std::invalid_argument(spec.name + ": at most 8 generators");
  return static_cast<uint32_t>(count);
}

// The EXTI line that each signal of the generators is; kOther: something else.
constexpr unsigned kOther = ~0u;
std::vector<unsigned> signals_of(const PeripheralSpec& spec) {
  static constexpr const char* kLines = "exti0 exti1 exti2 exti3 exti4 exti5 exti6 exti7 exti8 exti9 exti10 exti11 exti12 exti13 exti14 exti15";
  std::vector<unsigned> all;
  for (const std::string& text : words(text_param(spec, "signals", kLines))) {
    if (text != "-" && !text.starts_with("exti")) throw std::invalid_argument(spec.name + ": signals are written \"- - exti0\"");
    all.push_back(text == "-" ? kOther : static_cast<unsigned>(std::stoul(text.substr(4))));
  }
  return all;
}

Registers mux_table(const PeripheralSpec& spec) {
  Registers all;
  for (uint32_t i = 0; i < outputs_of(spec).size(); ++i) all.push_back({4 * i, std::format("C{}CR", i)});
  all.push_back({kStatus, "CSR"});
  all.push_back({kClear, "CFR"});
  for (uint32_t i = 0; i < generator_count(spec); ++i) all.push_back({kGenerators + 4 * i, std::format("RG{}CR", i)});
  all.push_back({kGeneratorStatus, "RGSR"});
  all.push_back({kGeneratorClear, "RGCFR"});
  return all;
}

class DmaMux final : public DmaController, public TriggerListener {
 public:
  DmaMux(Chip& chip, const PeripheralSpec& spec) : DmaController(chip, spec, mux_table(spec)), outputs_(outputs_of(spec)), signals_(signals_of(spec)), generators_(generator_count(spec)) {
    for (const std::string& text : words(text_param(spec, "requests", ""))) {
      const size_t colon = text.find(':');
      if (colon == std::string::npos) throw std::invalid_argument(name() + ": requests are written \"5:adc1 10:i2c1_rx\"");
      const unsigned long number = std::stoul(text.substr(0, colon));
      if (number >= 256) throw std::invalid_argument(name() + ": requests have the numbers 1 to 255");
      requests_.push_back({text.substr(colon + 1), static_cast<unsigned>(number)});
    }
  }

  // Route::channel is the request's number.
  std::vector<Route> routes(std::string_view request) const override {
    std::vector<Route> found;
    for (const auto& [name, number] : requests_) {
      if (name == request) found.push_back({0, number});
    }
    return found;
  }

  void set_request(Route route, bool level) override {
    uint32_t& word = levels_[route.channel / 32];
    word = (word & ~bit(route.channel % 32)) | (level ? bit(route.channel % 32) : 0);
    for_outputs(route, [level](DmaController& dma, Route to) { dma.set_request(to, level); });
  }
  void pulse_request(Route route) override {
    for_outputs(route, [](DmaController& dma, Route to) { dma.pulse_request(to); });
  }
  void finish(Route route) override {
    for_outputs(route, [](DmaController& dma, Route to) { dma.finish(to); });
  }
  uint32_t remaining(Route route) const override {
    if (!works()) return 0;
    uint32_t most = 0;
    for (size_t i = 0; i < outputs_.size(); ++i) {
      if (selected(i) == route.channel && controllers_[i] != nullptr) {
        most = std::max(most, controllers_[i]->remaining({outputs_[i].channel, 0}));
      }
    }
    return most;
  }
  bool repeats(Route route) const override {
    for (size_t i = 0; i < outputs_.size(); ++i) {
      if (selected(i) != route.channel || controllers_[i] == nullptr) continue;
      if (controllers_[i]->repeats({outputs_[i].channel, 0})) return true;
    }
    return false;
  }

  bool listens(const TriggerSource&, Trigger what, unsigned line) const override {
    if (what != Trigger::ExtiLine) return false;
    for (uint32_t i = 0; i < generators_; ++i) {
      const uint32_t control = reg_(kGenerators + 4 * i);
      if ((control & kGeneratorOn) != 0 && bits(control, 17, 2) != 0 && signal(control) == line) return true;
    }
    return false;
  }

  void triggered(const TriggerSource&, Trigger, unsigned line, Edges) override {
    for (uint32_t i = 0; i < generators_; ++i) {
      const uint32_t control = reg_(kGenerators + 4 * i);
      if ((control & kGeneratorOn) == 0 || bits(control, 17, 2) == 0 || signal(control) != line) continue;
      for (uint32_t n = 0; n <= bits(control, 19, 5); ++n) pulse_request({0, i + 1});
    }
  }

 private:
  // An output's channel has made its last transfer: that of the request that is selected there.
  struct Forward final : DmaUser {
    Forward() = default;
    Forward(DmaMux* mux, size_t output) : mux(mux), output(output) {}
    void dma_done() override { mux->done({0, mux->selected(output)}); }
    DmaMux* mux = nullptr;
    size_t output = 0;
  };

  void connect() override {
    for (const Output& output : outputs_) controllers_.push_back(part<DmaController>(output.controller));
    for (size_t i = 0; i < outputs_.size(); ++i) {
      forwards_[i] = {this, i};
      if (controllers_[i] != nullptr) controllers_[i]->tell_when_done({outputs_[i].channel, 0}, forwards_[i]);
    }
    if (Exti* exti = part<Exti>("exti")) exti->add_listener(*this);
  }

  void on_reset() override {
    for (size_t i = 0; i < outputs_.size(); ++i) connect_output(i);
  }
  void on_state(StateIo& io) override { io(levels_); }

  // The EXTI line that starts a generator.
  unsigned signal(uint32_t control) const {
    const uint32_t number = bits(control, 0, 5);
    return number < signals_.size() ? signals_[number] : kOther;
  }

  uint32_t selected(size_t output) const { return reg_(static_cast<uint32_t>(4 * output)) & 0xFF; }
  bool level(uint32_t request) const { return request != 0 && (levels_[request / 32] & bit(request % 32)) != 0; }

  template <class Do>
  void for_outputs(Route route, Do&& act) {
    if (!works()) return;
    for (size_t i = 0; i < outputs_.size(); ++i) {
      if (selected(i) == route.channel && controllers_[i] != nullptr) act(*controllers_[i], Route{outputs_[i].channel, 0});
    }
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg >= kGenerators && reg < kGenerators + 4 * generators_) {
      const bool other_signal = (value & kGeneratorOn) != 0 && bits(value, 17, 2) != 0 && signal(value) == kOther;
      if (other_signal) return unsupported(std::format("a request generator with signal {}: only EXTI lines", bits(value, 0, 5)));
      reg_(reg) = value;
      return;
    }
    if (reg >= kStatus) return;  // nothing overruns: requests are served at once
    if ((value & kSynchronised) != 0) return unsupported("synchronisation (CxCR.SE)");
    reg_(reg) = value;
    connect_output(reg / 4);
  }

  void connect_output(size_t output) {
    if (controllers_[output] != nullptr) controllers_[output]->set_request({outputs_[output].channel, 0}, works() && level(selected(output)));
  }

  void on_clock() override {
    for (size_t i = 0; i < outputs_.size(); ++i) connect_output(i);  // without its clock, to nothing
  }

  const std::vector<Output> outputs_;
  const std::vector<unsigned> signals_;  // of the generators
  const uint32_t generators_;
  std::vector<std::pair<std::string, unsigned>> requests_;
  std::vector<DmaController*> controllers_;  // of each output
  std::array<Forward, 16> forwards_;         // of each output
  std::array<uint32_t, 8> levels_{};         // of the requests, by number
};

}  // namespace

std::unique_ptr<Peripheral> make_dma_v1(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<DmaV1>(chip, spec); }
std::unique_ptr<Peripheral> make_dmamux(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<DmaMux>(chip, spec); }

}  // namespace costar::target::stm32

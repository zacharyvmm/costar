// The master DMA controller of the H7 (RM0433 ch. 14): 16 channels that copy
// buffers, blocks, repeated blocks and linked lists of them, between any two
// addresses, the TCMs included, for software or for the end of another transfer.
//
// The controller is idle, or moves one buffer (TLEN + 1 bytes) of the channel `active_`, until
// `done_at_`: one clock for each 8 bytes and kClocksPerBuffer more.
//
//   idle -> moving     a channel has a request and something to move: the one with the highest
//                      priority, of those the lowest number
//   moving -> either   the time is over: the data, the acknowledgement, the flags, and then a new
//                      choice.  Until then nothing that firmware does changes what is moved.
//
// and each of its channels is off (EN = 0), waiting or requested (CRQA):
//
//   off -> waiting        EN
//   waiting -> requested  SWRQ, or TSEL's line: a level, remembered from its start if it falls again
//   requested -> waiting  what TRGM makes of a request was moved (a line that is still there asks again,
//                         so firmware has the channel clear what caused it, by MAR and MDR)
//   either -> off         EN = 0: at once, but after its buffer for the active one, which reads EN = 1
//                         until then (CTCIF); the end of the last block (CTCIF); an error (TEIF)
//
// A channel that is switched on again goes on where it stopped, with a new request.
//
// Two buses lead out of it: AXI, and AHB to the TCMs; TBR.SBUS and DBUS choose.  Lists and
// MDR go over AXI.
//
// Unsupported: exchanging bytes, and padding data that changes its size.
//
// Board: `irqs` = the interrupt.  Parameter `requests`: what each value of TBR.TSEL is, "-"
// for what isn't modelled: "dma1_stream0_tc ... quadspi quadspi_tc".  `second_port`: the TCMs.
#include <algorithm>
#include <array>
#include <format>
#include <optional>
#include <stdexcept>

#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

constexpr unsigned kChannels = 16;
constexpr uint64_t kClocksPerBuffer = 8;

// Of each channel, from 0x40 on
enum : uint32_t {
  ISR = 0x00, IFCR = 0x04, ESR = 0x08, CR = 0x0C, TCR = 0x10, BNDTR = 0x14, SAR = 0x18, DAR = 0x1C, BRUR = 0x20, LAR = 0x24,
  TBR = 0x28, MAR = 0x30, MDR = 0x34,
};
constexpr uint32_t GISR0 = 0x00;
// ISR; CR's enables are one bit higher
constexpr uint32_t kError = bit(0), kAllDone = bit(1), kRepeatsDone = bit(2), kBlockDone = bit(3), kBufferDone = bit(4),
                   kRequested = bit(16);
// CR
constexpr uint32_t kOn = bit(0), kExchanges = bit(12) | bit(13) | bit(14), kSoftwareRequest = bit(16),
                   kProtected = kExchanges | bit(6) | bit(7);  // while EN is 1
// TCR
constexpr uint32_t kPacks = bit(25), kBySoftware = bit(30);
// ESR
constexpr uint32_t kWriting = bit(7), kInList = bit(8), kInMaskData = bit(9), kBadAddress = bit(10), kBadBlock = bit(11);
// TBR
constexpr uint32_t kSourceOnAhb = bit(16), kDestinationOnAhb = bit(17);
// BNDTR
constexpr uint32_t kSourceGoesBack = bit(18), kDestinationGoesBack = bit(19);

constexpr uint32_t at(unsigned channel, uint32_t reg) { return 0x40 * (channel + 1) + reg; }

class Mdma final : public DmaController {
 public:
  Mdma(Chip& chip, const PeripheralSpec& spec) : DmaController(chip, spec, table()), names_(words(text_param(spec, "requests", ""))) {
    if (names_.size() > 32) throw std::invalid_argument(name() + ": more than 32 requests");
  }

  std::vector<Route> routes(std::string_view request) const override {
    std::vector<Route> found;
    for (unsigned n = 0; n < names_.size(); ++n) {
      if (names_[n] == request) found.push_back({n, 0});
    }
    return found;
  }
  void set_request(Route route, bool level) override {
    levels_ = (levels_ & ~bit(route.stream)) | (level ? bit(route.stream) : 0);
    for (unsigned n = 0; level && works() && n < kChannels; ++n) {
      if (on(n) && by_hardware(n) && selected_line(n) == route.stream) channels_[n].remembered = true;
    }
    plan();
  }
  void pulse_request(Route) override {}  // all its sources are levels
  uint32_t remaining(Route) const override { return 0; }

 private:
  static Registers table() {
    Registers all = {{GISR0, "GISR0"}};
    for (unsigned n = 0; n < kChannels; ++n) {
      const auto add = [&](uint32_t reg, const char* text) { all.push_back({at(n, reg), std::format("C{}{}", n, text)}); };
      add(ISR, "ISR"), add(IFCR, "IFCR"), add(ESR, "ESR"), add(CR, "CR"), add(TCR, "TCR"), add(BNDTR, "BNDTR"), add(SAR, "SAR");
      add(DAR, "DAR"), add(BRUR, "BRUR"), add(LAR, "LAR"), add(TBR, "TBR"), add(MAR, "MAR"), add(MDR, "MDR");
    }
    return all;
  }

  struct Channel {
    uint32_t block = 0;        // BNDT as it was written, for the repetitions
    bool by_software = false;  // it has a request by software,
    bool remembered = false;   // or one by hardware,
    bool following = false;    // of which more buffers are to come
    bool stopping = false;     // EN was cleared during its buffer
  };

  uint32_t value(uint32_t reg) const override {
    if (reg == GISR0) {
      uint32_t pending = 0;
      for (unsigned n = 0; n < kChannels; ++n) pending |= interrupting(n) ? bit(n) : 0;
      return pending;
    }
    const unsigned channel = reg / 0x40 - 1;
    switch (reg % 0x40) {
      case ISR: return reg_(reg) | (requested(channel) ? kRequested : 0);
      case IFCR: return 0;
      default: return reg_(reg);
    }
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == GISR0) return;
    const unsigned channel = reg / 0x40 - 1;
    const bool running = on(channel);
    switch (reg % 0x40) {
      case ISR: case ESR: return;
      case IFCR:
        reg_(at(channel, ISR)) &= ~(value & 0x1F);
        if ((value & kError) != 0) reg_(at(channel, ESR)) = 0;
        break;
      case CR: write_control(channel, value); break;
      default:
        if (running) return warn_once(reg | 1, register_name(reg) + " is written while the channel is on: ignored");
        reg_(reg) = value;
        if (reg % 0x40 == BNDTR) channels_[channel].block = bits(value, 0, 17);
    }
    plan();
  }

  void write_control(unsigned channel, uint32_t value) {
    const uint32_t before = reg_(at(channel, CR));
    const bool was_on = on(channel);
    if (was_on) {
      if (((before ^ value) & kProtected) != 0) warn_once(at(channel, CR) | 2, std::format("channel {} is on: CR.PL, BEX, HEX and WEX stay", channel));
      value = (value & ~kProtected) | (before & kProtected);
    }
    reg_(at(channel, CR)) = value & ~kSoftwareRequest;
    if ((value & kOn) == 0) {
      if (!was_on) return;
      if (active_ != channel) return switch_off(channel, kAllDone);
      reg_(at(channel, CR)) |= kOn;
      channels_[channel].stopping = true;
      return;
    }
    if (!was_on && !check(channel)) return;
    if ((value & kSoftwareRequest) != 0) {
      if (!by_hardware(channel)) channels_[channel].by_software = true;
      else warn_once(at(channel, CR) | 1, std::format("channel {} gets a software request, but waits for hardware (TCR.SWRM): ignored", channel));
    }
  }

  // With the flag that tells why.
  void switch_off(unsigned channel, uint32_t flag) {
    reg_(at(channel, ISR)) |= flag;
    reg_(at(channel, CR)) &= ~kOn;
    channels_[channel] = {.block = channels_[channel].block};
  }

  // Whether the model can do what a channel is set up for.
  bool check(unsigned channel) {
    const uint32_t control = reg_(at(channel, TCR));
    const auto refuse = [&](const std::string& what) {
      unsupported(std::format("{} (channel {})", what, channel));
      return false;
    };
    if ((reg_(at(channel, CR)) & kExchanges) != 0) return refuse("exchanging bytes (CR.BEX, HEX, WEX)");
    if (bits(control, 4, 2) != bits(control, 6, 2) && (control & kPacks) == 0) return refuse("padding data (TCR.PAM)");
    const uint32_t request = selected_line(channel);
    if (by_hardware(channel) && (request >= names_.size() || names_[request] == "-")) {
      return refuse(std::format("request {} (TBR.TSEL)", request));
    }
    return true;
  }

  bool on(unsigned channel) const { return (reg_(at(channel, CR)) & kOn) != 0; }
  uint32_t left_of_block(unsigned channel) const { return bits(reg_(at(channel, BNDTR)), 0, 17); }
  bool by_hardware(unsigned channel) const { return (reg_(at(channel, TCR)) & kBySoftware) == 0; }
  uint32_t selected_line(unsigned channel) const { return bits(reg_(at(channel, TBR)), 0, 6); }
  bool requested(unsigned channel) const {
    if (!on(channel)) return false;
    const Channel& c = channels_[channel];
    if (c.following || c.by_software || c.remembered) return true;
    return by_hardware(channel) && selected_line(channel) < 32 && (levels_ & bit(selected_line(channel))) != 0;
  }
  // A request for a block of nothing stays, and nothing is done for it.
  bool wanted(unsigned channel) const { return requested(channel) && left_of_block(channel) != 0; }

  bool interrupting(unsigned channel) const {
    return (reg_(at(channel, ISR)) & bits(reg_(at(channel, CR)), 1, 5)) != 0;
  }

  // ── Transfers ───────────────────────────────────────────────────────

  std::optional<unsigned> next_channel() const {
    std::optional<unsigned> best;
    for (unsigned n = 0; n < kChannels; ++n) {
      if (!wanted(n)) continue;
      if (!best || bits(reg_(at(n, CR)), 6, 2) > bits(reg_(at(*best, CR)), 6, 2)) best = n;
    }
    return best;
  }

  uint32_t buffer_size(unsigned channel) const {
    return std::min(bits(reg_(at(channel, TCR)), 18, 7) + 1, left_of_block(channel));
  }

  Time buffer_time(unsigned channel) const { return ticks_to_ns(kClocksPerBuffer + (buffer_size(channel) + 7) / 8, clock_hz()); }

  // Choose a channel, if none is active.
  void plan() {
    bool interrupts = false;
    for (unsigned n = 0; n < kChannels; ++n) interrupts |= interrupting(n);
    set_irq(0, interrupts);
    if (active_ || !works()) return;
    active_ = next_channel();
    done_at_ = active_ ? time_add(chip_.now(), buffer_time(*active_)) : kNever;
    chip_.schedule(*this, done_at_);
  }

  void on_time() override {
    if (!active_ || done_at_ > chip_.now()) return;
    done_at_ = kNever;
    const unsigned channel = *active_;
    move_buffer(channel);  // what this causes, such as new requests, finds the channel active still
    active_.reset();
    if (channels_[channel].stopping) switch_off(channel, kAllDone);
    plan();
  }

  void on_clock() override { plan(); }
  std::vector<Time*> deadlines() override { return {&done_at_}; }
  void deadlines_moved() override { chip_.schedule(*this, done_at_); }

  // The addresses of one side: fixed, or going up or down by TCR's offset.
  struct Side {
    uint32_t address;
    uint32_t item;
    uint32_t step;
    Port port;
  };
  Side side(unsigned channel, bool source) const {
    const uint32_t control = reg_(at(channel, TCR));
    const uint32_t mode = bits(control, source ? 0 : 2, 2), offset = 1u << bits(control, source ? 8 : 10, 2);
    return {.address = reg_(at(channel, source ? SAR : DAR)),
            .item = 1u << bits(control, source ? 4 : 6, 2),
            .step = mode == 2 ? offset : mode == 3 ? 0 - offset : 0,
            .port = (reg_(at(channel, TBR)) & (source ? kSourceOnAhb : kDestinationOnAhb)) != 0 ? Port::Second : Port::Main};
  }

  // What the hardware refuses to do: ESR's bits and the address, or nothing.
  struct Refusal {
    uint32_t error;
    uint32_t address;
  };
  std::optional<Refusal> refused(unsigned channel, const Side& side) const {
    if (side.address % side.item != 0) return Refusal{kBadAddress, side.address};
    if (side.port == Port::Second && side.item == 8) return Refusal{0, side.address};  // the AHB bus is 32 bits wide
    // A block that isn't a multiple of the items fails at its last item, and no data of that
    // buffer is written (RM0433 14.3.16 and BNDT).
    const uint32_t size = buffer_size(channel);
    const bool is_last = size == left_of_block(channel);
    if (is_last && size % side.item != 0) return Refusal{kBadBlock, side.address + size / side.item * side.step};
    return std::nullopt;
  }

  void move_buffer(unsigned channel) {
    const uint32_t size = buffer_size(channel);
    std::array<uint8_t, 128> buffer{};
    Side from = side(channel, true), to = side(channel, false);
    if (const auto refusal = refused(channel, from)) return transfer_error(channel, refusal->error, refusal->address);
    if (const auto refusal = refused(channel, to)) return transfer_error(channel, refusal->error | kWriting, refusal->address);
    for (uint32_t i = 0; i < size; i += from.item) {
      const bool moved = bus_read(from.address, std::span(buffer).subspan(i, std::min(from.item, size - i)), from.port);
      if (!moved) return transfer_error(channel, 0, from.address);
      from.address += from.step;
    }
    for (uint32_t i = 0; i < size; i += to.item) {
      const bool moved = bus_write(to.address, std::span(buffer).subspan(i, std::min(to.item, size - i)), to.port);
      if (!moved) return transfer_error(channel, kWriting, to.address);
      to.address += to.step;
    }
    if (!active_) return;  // the transfer itself has reset the controller

    reg_(at(channel, SAR)) = from.address;
    reg_(at(channel, DAR)) = to.address;
    reg_(at(channel, BNDTR)) -= size;
    if (acknowledge(channel)) buffer_over(channel);
  }

  // Tell the source of the request that it was served, unless that is firmware.  False on a bus error.
  bool acknowledge(unsigned channel) {
    if (!by_hardware(channel)) return true;
    const uint32_t address = reg_(at(channel, MAR)), data = reg_(at(channel, MDR));
    if (address == 0) return true;
    const std::array<uint8_t, 4> bytes{static_cast<uint8_t>(data), static_cast<uint8_t>(data >> 8), static_cast<uint8_t>(data >> 16),
                                       static_cast<uint8_t>(data >> 24)};
    if (bus_write(address, bytes)) return active_.has_value();
    transfer_error(channel, kInMaskData | kWriting, address);
    return false;
  }

  void buffer_over(unsigned channel) {
    enum : uint32_t { Buffer, Block, Repeats, List };
    Channel& c = channels_[channel];
    const uint32_t served = bits(reg_(at(channel, TCR)), 28, 2);  // what one request is for
    uint32_t& flags = reg_(at(channel, ISR));
    uint32_t& count = reg_(at(channel, BNDTR));
    uint32_t reached = Buffer;
    flags |= kBufferDone;
    if (bits(count, 0, 17) == 0) {
      reached = Block;
      flags |= kBlockDone;
      if (bits(count, 20, 12) != 0) {
        repeat(channel);
      } else {
        reached = Repeats;
        flags |= kRepeatsDone;
        if (reg_(at(channel, LAR)) == 0) return switch_off(channel, kAllDone);
        if (!load_next(channel)) return;
      }
    }
    c.following = reached < served;
    if (!c.following) c.by_software = c.remembered = false;
  }

  void repeat(unsigned channel) {
    uint32_t& count = reg_(at(channel, BNDTR));
    const uint32_t update = reg_(at(channel, BRUR));
    const auto moved = [&](uint32_t address, uint32_t by, uint32_t back) { return (count & back) != 0 ? address - by : address + by; };
    reg_(at(channel, SAR)) = moved(reg_(at(channel, SAR)), bits(update, 0, 16), kSourceGoesBack);
    reg_(at(channel, DAR)) = moved(reg_(at(channel, DAR)), bits(update, 16, 16), kDestinationGoesBack);
    count = count - bit(20) + channels_[channel].block;
  }

  // The registers of the next element of a list, from memory.
  bool load_next(unsigned channel) {
    static constexpr std::array<uint32_t, 10> kInOrder = {TCR, BNDTR, SAR, DAR, BRUR, LAR, TBR, 0, MAR, MDR};
    std::array<uint8_t, 4 * kInOrder.size()> bytes{};
    const uint32_t address = reg_(at(channel, LAR)) & ~7u;
    if (!bus_read(address, bytes)) return transfer_error(channel, kInList, address), false;
    for (size_t i = 0; i < kInOrder.size(); ++i) {
      if (kInOrder[i] == 0) continue;
      uint32_t word = 0;
      for (size_t b = 0; b < 4; ++b) word |= uint32_t{bytes[4 * i + b]} << 8 * b;
      reg_(at(channel, kInOrder[i])) = word;
    }
    channels_[channel].block = bits(reg_(at(channel, BNDTR)), 0, 17);
    return check(channel);
  }

  void transfer_error(unsigned channel, uint32_t error, uint32_t address) {
    const char* const what = (error & kBadAddress) != 0 ? "the address doesn't fit the data size"
                             : (error & kBadBlock) != 0 ? "the block isn't a multiple of the data size"
                                                        : "bus error";
    warn_once(at(channel, ESR) | 1, std::format("channel {}: {} while {} 0x{:08x}", channel, what,
                                               (error & kWriting) != 0 ? "writing" : "reading", address));
    reg_(at(channel, ESR)) = error | ((error & kInList) != 0 ? 0 : address & 0x7F);
    switch_off(channel, kError);
  }

  void on_reset() override {
    channels_ = {};
    active_.reset();
    done_at_ = kNever;
  }

  void on_state(StateIo& io) override {
    for (Channel& c : channels_) io(c.block, c.by_software, c.remembered, c.following, c.stopping);
    io(levels_, active_, done_at_);
  }

  const std::vector<std::string> names_;
  std::array<Channel, kChannels> channels_{};
  uint32_t levels_ = 0;  // of the requests
  std::optional<unsigned> active_;  // the channel whose buffer is being moved
  Time done_at_ = kNever;           // when that is over
};

}  // namespace

std::unique_ptr<Peripheral> make_mdma(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Mdma>(chip, spec); }

}  // namespace costar::target::stm32

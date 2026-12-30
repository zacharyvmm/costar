// The USB full-speed device controller with a packet memory, of the parts that have no
// OTG core (RM0434 ch. 31, RM0394 ch. 45, RM0091 ch. 30), on a costar channel device of the
// same name: its end of a cable ([[usb]] in a scenario, usb_packets.hpp).
//
// Firmware and the controller share the packet memory, half-word by half-word.  A table in it
// (BTABLE) says where each endpoint register's packets are.  A register answers for the
// endpoint number in its EA field, whichever register that is.
//
// The pull-up is BCDR.DPPU, and nothing senses VBUS.  It stays on when the clocks stop: the
// device is then still on the bus and doesn't answer, but a resume wakes it (ISTR.WKUP).
//
// Isochronous endpoints and double-buffered bulk ones (EP_KIND) have one direction, and use both
// halves of their entry in the table in turn: the controller the one that DTOG names, and
// firmware the one of SW_BUF, which is the other direction's DTOG.  While the two
// name the same buffer, a bulk one answers NAK, whether STAT is VALID or NAK.  A sender's STAT
// then becomes NAK, and a receiver's stays: the manual doesn't tell them apart, but Flipper Zero's
// driver, which works on the chip, only writes to the one and reads from the other like that.
//
// Not modelled: the CRC that follows a packet in the memory, link power management (costar's host never asks for it), chargers
// (a powered port is a standard one), PWR's switch for VDDUSB, and the start of frame as CRS's
// synchronisation.  PMAOVR and ERR never come.  Parts with 512 bytes, whose half-words
// are 4 bytes apart, and those without BCDR need more than this.
//
// Board: `size` = 0x800, the registers and then the packet memory; `irqs` = the interrupt for
// all events, and where there is one, that of high priority (transfers with two buffers).
// Parameter: pma_bytes (1024)
#include <algorithm>
#include <array>
#include <format>
#include <span>
#include <stdexcept>
#include <vector>

#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"
#include "costar/target/usb_port.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t { EP0R = 0x00, CNTR = 0x40, ISTR = 0x44, FNR = 0x48, DADDR = 0x4C, BTABLE = 0x50, LPMCSR = 0x54, BCDR = 0x58 };
constexpr unsigned kEndpoints = 8;  // endpoint registers
constexpr uint32_t kPacketMemory = 0x400;

// EPnR.  The transmitter's STAT, DTOG and CTR are the receiver's, 8 bits lower.
constexpr uint32_t kTransferred = bit(7), kToggle = bit(6), kStatus = 3u << 4;
constexpr unsigned kReceiver = 8;
constexpr uint32_t kSetup = bit(11), kKind = bit(8), kNumber = 0xF, kType = 3u << 9;
constexpr uint32_t kBothTransferred = kTransferred | kTransferred << kReceiver;
constexpr uint32_t kToggled = kToggle | kStatus | (kToggle | kStatus) << kReceiver;  // writing 1 inverts them
constexpr uint32_t kBulk = 0u << 9, kControl = 1u << 9, kIsochronous = 2u << 9;
enum Status : uint32_t { kDisabled = 0, kStalls = 1, kNaks = 2, kValid = 3 };
// CNTR
constexpr uint32_t kForceReset = bit(0), kPowerDown = bit(1), kLowPower = bit(2), kForceSuspend = bit(3), kResume = bit(4);
constexpr uint32_t kControlBits = 0xFFBF;
// ISTR, and its masks in CNTR
constexpr uint32_t kToHost = 0, kFromHost = bit(4);  // DIR
constexpr uint32_t kMissedSof = bit(8), kSof = bit(9), kBusReset = bit(10), kSuspend = bit(11), kWakeUp = bit(12), kCorrectTransfer = bit(15);
constexpr uint32_t kFlags = 0x7F80;  // that writing 0 clears
// DADDR
constexpr uint32_t kEnabled = bit(7);
// BCDR
constexpr uint32_t kDetectors = 0xF, kDetectContact = bit(1), kContact = bit(4), kPullUp = bit(15);

Registers table() {
  Registers all;
  for (uint32_t n = 0; n < kEndpoints; ++n) all.push_back({EP0R + 4 * n, std::format("EP{}R", n)});
  all.insert(all.end(), {{CNTR, "CNTR", kForceReset | kPowerDown}, {ISTR, "ISTR"}, {FNR, "FNR"}, {DADDR, "DADDR"},
                         {BTABLE, "BTABLE"}, {LPMCSR, "LPMCSR"}, {BCDR, "BCDR"}});
  return all;
}

class UsbFs final : public Model, private UsbController {
 public:
  UsbFs(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, table()), port_(chip, name(), *this) {
    const int64_t bytes = int_param(spec, "pma_bytes", 1024);
    if (bytes < 64 || bytes > 1024 || bytes % 64 != 0) throw std::invalid_argument(name() + ": pma_bytes must be a multiple of 64 up to 1024");
    memory_.resize(static_cast<size_t>(bytes));
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }

  void receive(std::string_view, Frame frame) override {
    const bool ran = port_.frames_run();
    port_.receive(frame);
    if (port_.frames_run() && !ran) {
      line_ = Line::Idle;
      frame_seen_ = frames_since_ = chip_.now();
      idle_since_ = kNever;
    } else if (ran && !port_.frames_run()) {
      idle_since_ = miss_seen_ = chip_.now();
    }
    update();
  }

 private:
  enum class Line : uint8_t { Idle, Reset, Resume };

  // One direction of an endpoint register.
  struct Pipe {
    unsigned n = kEndpoints;
    unsigned shift = 0;  // of its bits
    bool found() const { return n < kEndpoints; }
  };

  void on_reset() override {
    port_.chip_reset();
    if (power_on()) std::ranges::fill(memory_, uint8_t{0});
    line_ = Line::Idle;
    unacknowledged_ = 0;
    frame_seen_ = miss_seen_ = chip_.now();
    frames_since_ = idle_since_ = kNever;
  }

  void on_state(StateIo& io) override { io(memory_, line_, unacknowledged_, frame_seen_, frames_since_, idle_since_, miss_seen_); port_.state(io); }

  // The transceiver and the engine behind it work: with the bus's clock and the 48 MHz.
  bool runs() const {
    return works() && (reg_(CNTR) & (kForceReset | kPowerDown)) == 0 && (rcc() == nullptr || rcc()->pll48() != 0);
  }
  void on_clock() override { update(); }
  void clocks_changed() override { update(); }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case ISTR: return reg_(ISTR) | transfer_status();
      case FNR: return frame_status();
      case BCDR: {
        const bool contact = (reg_(BCDR) & kDetectContact) != 0 && port_.powered();
        return reg_(BCDR) | (contact ? kContact : 0);
      }
      default: return reg_(reg);
    }
  }

  std::optional<Time> steady_until(uint32_t reg) const override {
    if (reg != FNR) return kNever;
    return port_.frames_run() ? port_.next_frame(chip_.now()) : next_miss(chip_.now());
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (access_width() == 1) return unsupported("a register is written by a byte, not by a half-word or word");
    value &= 0xFFFF;
    if (reg < CNTR) {
      write_endpoint(reg_(reg), value);
    } else {
      switch (reg) {
        case CNTR: write_control(value); break;
        case ISTR:
          reg_(ISTR) &= value;
          if ((value & kSof) == 0) frame_seen_ = chip_.now();
          if ((value & kMissedSof) == 0) miss_seen_ = chip_.now();
          break;
        case FNR: return;
        case DADDR:
          if (!held_in_reset("DADDR")) reg_(DADDR) = value & 0xFF;
          break;
        case BTABLE: reg_(BTABLE) = value & 0xFFF8; break;
        case LPMCSR: reg_(LPMCSR) = value & 3; break;
        case BCDR:
          reg_(BCDR) = value & (kPullUp | kDetectors);
          port_.pull_up((value & kPullUp) != 0);
          break;
        default: break;
      }
    }
    update();
  }

  bool held_in_reset(const char* what) {
    if ((reg_(CNTR) & kForceReset) == 0) return false;
    warn_once(DADDR | 1, std::format("{} is written while CNTR.FRES holds it in reset: ignored", what));
    return true;
  }

  void write_endpoint(uint32_t& reg, uint32_t value) {
    if (held_in_reset("an endpoint register")) return;
    reg = (reg & kSetup) | (reg & value & kBothTransferred) | ((reg ^ value) & kToggled) | (value & (kType | kKind | kNumber));
  }

  void write_control(uint32_t value) {
    const uint32_t rising = value & ~reg_(CNTR);
    reg_(CNTR) = value & kControlBits;
    if ((value & kForceReset) != 0) {
      reset_endpoints();
      // Firmware's own reset is like one from the bus.
      if ((value & kPowerDown) == 0) reg_(ISTR) |= kBusReset;
    }
    if ((rising & kResume) != 0 && runs() && port_.suspended()) port_.wake_host();
  }

  // CTR stays, so that no packet that came just before is missed.
  void reset_endpoints() {
    for (unsigned n = 0; n < kEndpoints; ++n) reg_(EP0R + 4 * n) &= kBothTransferred;
    reg_(DADDR) = 0;
    unacknowledged_ = 0;
  }

  // CTR, DIR and EP_ID: of the register that comes first, those with two buffers before others.
  uint32_t transfer_status() const {
    for (const bool urgent : {true, false}) {
      for (unsigned n = 0; n < kEndpoints; ++n) {
        const uint32_t reg = endpoint(n);
        if ((reg & kBothTransferred) == 0 || has_two_buffers(reg) != urgent) continue;
        return kCorrectTransfer | n | ((reg & kTransferred << kReceiver) != 0 ? kFromHost : kToHost);
      }
    }
    return 0;
  }

  uint32_t frame_status() const {
    const Time now = chip_.now();
    uint32_t status = port_.frame_number(now);
    if (port_.frames_run()) {
      if (now >= time_add(frames_since_, usb::kFrameTime)) status |= bit(13);  // LCK: two in a row
    } else if (idle_since_ != kNever) {
      status |= static_cast<uint32_t>(std::min<Time>((now - idle_since_) / usb::kFrameTime, 3)) << 11;  // LSOF
    }
    const bool attached = (reg_(BCDR) & kPullUp) != 0;
    if (line_ == Line::Resume) return status | bit(14);  // D-
    return line_ == Line::Idle && attached ? status | bit(15) : status;
  }

  // ── The packet memory ───────────────────────────────────────────────

  bool in_window(uint32_t offset) const override { return offset >= kPacketMemory && offset < kPacketMemory + memory_.size(); }
  uint32_t read_window(uint32_t offset, unsigned width) override {
    if (width == 4) warn_of_words();
    uint32_t value = 0;
    for (unsigned i = 0; i < width; ++i) value |= uint32_t{memory_[offset - kPacketMemory + i]} << 8 * i;
    return value;
  }
  void write_window(uint32_t offset, uint32_t value, unsigned width) override {
    if (width == 4) warn_of_words();
    for (unsigned i = 0; i < width; ++i) memory_[offset - kPacketMemory + i] = static_cast<uint8_t>(value >> 8 * i);
  }
  // The manual only allows bytes and half-words, and doesn't say what a word does.  Shipped
  // drivers clear table entries by words all the same (Flipper Zero 1.5.1): both halves count here.
  void warn_of_words() { warn_once(kPacketMemory | 1, "the packet memory is accessed by a word: the manual allows half-words and bytes"); }

  // The controller's side, whose addresses wrap.
  uint8_t& byte(uint32_t at) { return memory_[at % memory_.size()]; }
  uint8_t byte(uint32_t at) const { return memory_[at % memory_.size()]; }
  uint32_t half(uint32_t at) const { return byte(at) | uint32_t{byte(at + 1)} << 8; }

  // An entry of the table has the address and count for sending, then those for receiving;
  // or those of the two buffers.
  uint32_t entry(Pipe pipe) const {
    const uint32_t reg = endpoint(pipe.n);
    const bool second = has_two_buffers(reg) ? (reg & kToggle << pipe.shift) != 0 : pipe.shift == kReceiver;
    return reg_(BTABLE) + 8 * pipe.n + (second ? 4 : 0);
  }

  // False if firmware gave it less room than that.
  bool store(Pipe pipe, std::span<const uint8_t> data) {
    const uint32_t at = entry(pipe), address = half(at) & ~1u, count = half(at + 2);
    const uint32_t blocks = bits(count, 10, 5);
    if (data.size() > ((count & bit(15)) != 0 ? 32 * (blocks + 1) : 2 * blocks)) return false;
    for (uint32_t i = 0; i < data.size(); ++i) byte(address + i) = data[i];
    const uint32_t result = (count & 0xFC00) | static_cast<uint32_t>(data.size());
    byte(at + 2) = static_cast<uint8_t>(result);
    byte(at + 3) = static_cast<uint8_t>(result >> 8);
    return true;
  }

  Frame load(Pipe pipe) const {
    const uint32_t at = entry(pipe), address = half(at) & ~1u;
    Frame data(half(at + 2) & 0x3FF);
    for (uint32_t i = 0; i < data.size(); ++i) data[i] = byte(address + i);
    return data;
  }

  // ── Endpoints ───────────────────────────────────────────────────────

  uint32_t& endpoint(unsigned n) { return reg_(EP0R + 4 * n); }
  uint32_t endpoint(unsigned n) const { return reg_(EP0R + 4 * n); }
  static bool is_isochronous(uint32_t reg) { return (reg & kType) == kIsochronous; }
  static bool is_double_bulk(uint32_t reg) { return (reg & (kType | kKind)) == (kBulk | kKind); }
  static bool has_two_buffers(uint32_t reg) { return is_isochronous(reg) || is_double_bulk(reg); }
  uint32_t status(Pipe pipe) const {
    const uint32_t reg = endpoint(pipe.n), written = bits(reg, 4 + pipe.shift, 2);
    if (!is_double_bulk(reg) || written == kDisabled || written == kStalls) return written;
    const bool conflict = ((reg & kToggle) != 0) == ((reg & kToggle << kReceiver) != 0);
    return conflict ? kNaks : kValid;
  }
  void set_status(Pipe pipe, uint32_t status) {
    endpoint(pipe.n) = (endpoint(pipe.n) & ~(kStatus << pipe.shift)) | status << (4 + pipe.shift);
  }

  // The register for one direction of an endpoint number, unless that is disabled.
  Pipe find(unsigned number, unsigned shift) const {
    for (unsigned n = 0; n < kEndpoints; ++n) {
      const Pipe pipe{n, shift};
      if ((endpoint(n) & kNumber) == number && status(pipe) != kDisabled) return pipe;
    }
    return {};
  }

  void show_conflict(Pipe pipe) {
    if (pipe.shift == 0 && is_double_bulk(endpoint(pipe.n)) && status(pipe) == kNaks) set_status(pipe, kNaks);
  }

  // A packet went over.
  void complete(Pipe pipe) {
    uint32_t& reg = endpoint(pipe.n);
    reg = (reg ^ kToggle << pipe.shift) | kTransferred << pipe.shift;
    if (!has_two_buffers(reg)) set_status(pipe, kNaks); else show_conflict(pipe);
  }

  // ── The cable ───────────────────────────────────────────────────────

  bool usb_answers_to(uint8_t address) const override { return runs() && reg_(DADDR) == (kEnabled | address); }

  void usb_power(bool on) override {
    if (!on) line_ = Line::Idle, idle_since_ = kNever;
  }

  void usb_reset(bool starts) override {
    line_ = starts ? Line::Reset : Line::Idle;
    if (!starts) return;
    wake();
    if (!runs()) return;
    reg_(ISTR) |= kBusReset;
    reset_endpoints();
  }
  // FSUSP turns the detection off.
  void usb_suspended() override {
    if (runs() && (reg_(CNTR) & kForceSuspend) == 0) reg_(ISTR) |= kSuspend;
  }
  void usb_resumed() override {
    line_ = Line::Resume;
    idle_since_ = kNever;
    wake();
  }
  // The bus stirs, which a suspended device notices without a clock.
  void wake() {
    if ((reg_(CNTR) & (kForceSuspend | kForceReset | kPowerDown)) != kForceSuspend) return;
    reg_(CNTR) &= ~kLowPower;
    reg_(ISTR) |= kWakeUp;
  }

  // A SETUP can't be refused.  One that comes before firmware has seen the last packet gets
  // no answer, and the host sends it again.
  Handshake usb_setup(uint8_t number, const std::array<uint8_t, 8>& request) override {
    const Pipe pipe = find(number, kReceiver);
    if (!pipe.found()) return Handshake::None;
    uint32_t& reg = endpoint(pipe.n);
    if ((reg & kType) != kControl || (reg & kTransferred << kReceiver) != 0 || !store(pipe, request)) return Handshake::None;
    complete(pipe);
    reg |= kSetup | kToggle | kToggle << kReceiver;
    set_status({pipe.n, 0}, kNaks);
    unacknowledged_ &= ~bit(pipe.n);
    return Handshake::Ack;
  }

  Handshake usb_out(uint8_t number, bool toggle, std::span<const uint8_t> data) override {
    const Pipe pipe = find(number, kReceiver);
    if (!pipe.found()) return Handshake::None;
    uint32_t& reg = endpoint(pipe.n);
    if (is_isochronous(reg)) {
      if (status(pipe) == kValid && store(pipe, data)) complete(pipe);
      return Handshake::None;
    }
    if (status(pipe) == kStalls) return Handshake::Stall;
    if (status(pipe) != kValid) return Handshake::Nak;  // even to a packet that it has already
    if (toggle != ((reg & kToggle << kReceiver) != 0)) return Handshake::Ack;
    const bool only_status = (reg & (kType | kKind)) == (kControl | kKind);  // STATUS_OUT
    if ((only_status && !data.empty()) || !store(pipe, data)) return Handshake::Stall;
    complete(pipe);
    reg &= ~kSetup;
    return Handshake::Ack;
  }

  Handshake usb_in(uint8_t number, bool& toggle, Frame& data) override {
    const Pipe pipe = find(number, 0);
    if (!pipe.found()) return Handshake::None;
    const bool isochronous = is_isochronous(endpoint(pipe.n));
    show_conflict(pipe);
    if (status(pipe) != kValid) return isochronous ? Handshake::None : status(pipe) == kStalls ? Handshake::Stall : Handshake::Nak;
    toggle = !isochronous && (endpoint(pipe.n) & kToggle) != 0;
    data = load(pipe);
    if (isochronous) complete(pipe); else unacknowledged_ |= bit(pipe.n);
    return Handshake::Ack;
  }

  void usb_in_acknowledged(uint8_t number) override {
    const Pipe pipe = find(number, 0);
    if (!pipe.found() || (unacknowledged_ & bit(pipe.n)) == 0) return;
    unacknowledged_ &= ~bit(pipe.n);
    if (status(pipe) == kValid) complete(pipe);
  }

  // ── Time and interrupts ─────────────────────────────────────────────

  // On an idle bus a start of frame is missed every millisecond.
  Time next_miss(Time after) const {
    if (idle_since_ == kNever) return kNever;
    return idle_since_ + ((after - idle_since_) / usb::kFrameTime + 1) * usb::kFrameTime;
  }

  void on_time() override {
    const Time now = chip_.now();
    if (runs()) {
      if (now >= port_.next_frame(frame_seen_)) {
        frame_seen_ = now;
        reg_(ISTR) |= kSof;
      }
      if (now >= next_miss(miss_seen_)) {
        miss_seen_ = now;
        reg_(ISTR) |= kMissedSof;
      }
    }
    port_.on_time(now);
    update();
  }

  void update() {
    const uint32_t status_now = value(ISTR), raised = status_now & reg_(CNTR) & (kFlags | kCorrectTransfer);
    set_irq(0, raised != 0);
    set_irq(1, (raised & kCorrectTransfer) != 0 && has_two_buffers(endpoint(status_now & 7)));

    // Whoever got a Nak asks again once the answer would be another.
    for (uint8_t number = 0; number < 16; ++number) {
      const Pipe in = find(number, 0), out = find(number, kReceiver);
      if (!in.found() || status(in) != kNaks) port_.ready(number | usb::kDirectionIn);
      if (!out.found() || status(out) != kNaks) port_.ready(number);
    }

    // A flag that is set already needs no deadline: firmware has to clear it first.
    Time next = port_.deadline();
    if (runs()) {
      const Time now = chip_.now();
      if (port_.frames_run() && (reg_(ISTR) & kSof) == 0) next = std::min(next, port_.next_frame(std::max(frame_seen_, now)));
      if ((reg_(ISTR) & kMissedSof) == 0) next = std::min(next, next_miss(std::max(miss_seen_, now)));
    }
    chip_.schedule(*this, next);
  }

  UsbPort port_;
  std::vector<uint8_t> memory_;
  Line line_ = Line::Idle;
  uint32_t unacknowledged_ = 0;  // registers whose packet the host has not acknowledged yet
  Time frame_seen_ = 0;          // the last start of frame that ISTR told of, or could have
  Time frames_since_ = kNever;
  Time idle_since_ = kNever;     // the bus, after frames
  Time miss_seen_ = 0;
};

}  // namespace

std::unique_ptr<Peripheral> make_usb_fs(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<UsbFs>(chip, spec); }

}  // namespace costar::target::stm32

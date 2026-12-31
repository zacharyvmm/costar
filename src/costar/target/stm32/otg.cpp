// The USB controllers OTG_FS and OTG_HS as a device at full speed (RM0090 ch. 34
// and 35, RM0390 ch. 31), on a costar channel device of the same name: its end of
// a cable ([[usb]] in a scenario, usb_packets.hpp).  What the F7 and H7 say about
// themselves is from TinyUSB's dwc2_info.md, which has it from the chips.
//
// Firmware moves the data itself, through the FIFOs.  Host mode, the DMA of OTG_HS
// and an external PHY for high speed are unsupported.  The registers of the host
// keep what is written.
//
// A packet that arrives while no endpoint waits for it, or that the receive FIFO
// has no room for, is answered NAK, and the host tries again once firmware did
// something about that.
//
// Board: `irqs` = the global interrupt.  Parameters:
//   endpoints   in each direction, endpoint 0 included (4; OTG_HS has 6)
//   fifo_words  of all FIFOs together (320; OTG_HS has 1024)
//   guid        the core's version as CID says it (0x1200): from 0x2000 on, GCCFG
//               has VBDEN, and GOTGCTL an override of what VBUS says
//   high_speed  it can have an external PHY, and is only at full speed with
//               GUSBCFG.PHYSEL set (false)
//   release     Synopsys' number for it, in the register after CID (0x4F54281A)
//   hwcfg2, hwcfg3, hwcfg4   what else it says about itself
#include <algorithm>
#include <array>
#include <deque>
#include <format>
#include <utility>
#include <vector>

#include "costar/target/stm32/types.hpp"
#include "costar/target/usb_port.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  GOTGCTL = 0x000, GOTGINT = 0x004, GAHBCFG = 0x008, GUSBCFG = 0x00C, GRSTCTL = 0x010, GINTSTS = 0x014, GINTMSK = 0x018,
  GRXSTSR = 0x01C, GRXSTSP = 0x020, GRXFSIZ = 0x024, DIEPTXF0 = 0x028, HNPTXSTS = 0x02C, GI2CCTL = 0x030, GCCFG = 0x038,
  CID = 0x03C, GSNPSID = 0x040, GHWCFG1 = 0x044, GHWCFG2 = 0x048, GHWCFG3 = 0x04C, GHWCFG4 = 0x050, GLPMCFG = 0x054,
  GDFIFOCFG = 0x05C, HPTXFSIZ = 0x100, DIEPTXF1 = 0x104, HCFG = 0x400, HPRT = 0x440, HCCHAR0 = 0x500,
  DCFG = 0x800, DCTL = 0x804, DSTS = 0x808, DIEPMSK = 0x810, DOEPMSK = 0x814, DAINT = 0x818, DAINTMSK = 0x81C,
  DVBUSDIS = 0x828, DVBUSPULSE = 0x82C, DTHRCTL = 0x830, DIEPEMPMSK = 0x834, DEACHINT = 0x838, DEACHINTMSK = 0x83C,
  DIEP = 0x900, DOEP = 0xB00, PCGCCTL = 0xE00,
};
// Of an endpoint, in steps of 0x20
enum : uint32_t { kControl = 0x00, kInterrupt = 0x08, kSize = 0x10, kDma = 0x14, kFifoRoom = 0x18 };
constexpr uint32_t kMostEndpoints = 16, kMostChannels = 16;
constexpr uint32_t kFifos = 0x1000, kFifoWindow = 0x1000;

// GOTGCTL
constexpr uint32_t kOverrideOn = bit(6), kOverrideValid = bit(7), kIdIsB = bit(16), kSessionValid = bit(19);
constexpr uint32_t kSessionEnds = bit(2);  // GOTGINT
constexpr uint32_t kGlobalInterrupt = bit(0), kDmaOn = bit(5), kWhenEmpty = bit(7);  // GAHBCFG
constexpr uint32_t kFullSpeedPhy = bit(6), kForceHost = bit(29);                     // GUSBCFG
// GRSTCTL
constexpr uint32_t kCoreReset = bit(0), kFlushReceive = bit(4), kFlushTransmit = bit(5), kBusIdle = bit(31);
// GINTSTS and GINTMSK
constexpr uint32_t kOtgInterrupt = bit(2), kSof = bit(3), kReceived = bit(4), kInNakOn = bit(6), kOutNakOn = bit(7),
                   kEarlySuspend = bit(10), kSuspend = bit(11), kBusReset = bit(12), kEnumerated = bit(13), kInEndpoint = bit(18),
                   kOutEndpoint = bit(19), kIsoInMissed = bit(20), kIsoOutMissed = bit(21), kSessionRequest = bit(30),
                   kWakeUp = bit(31);
constexpr uint32_t kStatusFlags = bit(1) | kSof | kEarlySuspend | kSuspend | kBusReset | kEnumerated | bit(14) | bit(15) |
                                  kIsoInMissed | kIsoOutMissed | bit(28) | bit(29) | kSessionRequest | kWakeUp;
// Packet status in GRXSTS
enum : uint32_t { kOutNak = 1, kOutData = 2, kOutDone = 3, kSetupDone = 4, kSetupData = 6 };
// GCCFG
constexpr uint32_t kTransceiverOn = bit(16), kSenseB = bit(19), kNoSensing = bit(21), kDetectVbus = bit(21);
// DCTL
constexpr uint32_t kRemoteWakeUp = bit(0), kDisconnected = bit(1), kInNak = bit(2), kOutNakStatus = bit(3);
// DSTS
constexpr uint32_t kSuspended = bit(0), kFullSpeed = 3u << 1;
// Endpoint control
constexpr uint32_t kActive = bit(15), kOddFrame = bit(16), kNak = bit(17), kStall = bit(21), kClearNak = bit(26), kSetNak = bit(27),
                   kEven = bit(28), kOdd = bit(29), kDisable = bit(30), kEnable = bit(31);
constexpr uint32_t kCommands = kClearNak | kSetNak | kEven | kOdd | kDisable | kEnable;
constexpr uint32_t kControlFields = 0x7FF | kActive | 3u << 18 | bit(20) | kStall | 0xFu << 22;
// Endpoint interrupts
constexpr uint32_t kComplete = bit(0), kIsDisabled = bit(1), kSetupPhaseDone = bit(3), kTokenWhenEmpty = bit(4),
                   kTokenWhenDisabled = bit(4), kNakEffective = bit(6), kFifoEmpty = bit(7);

Registers table(unsigned endpoints, const PeripheralSpec& spec) {
  const auto number = [&](const char* key, int64_t fallback) { return static_cast<uint32_t>(int_param(spec, key, fallback)); };
  Registers all = {{GOTGCTL, "GOTGCTL", kIdIsB},
                   {GOTGINT, "GOTGINT", 0, ~0u},
                   {GAHBCFG, "GAHBCFG"},
                   {GUSBCFG, "GUSBCFG", flag_param(spec, "high_speed", false) ? 0x1400u : 0x1440u},
                   {GRSTCTL, "GRSTCTL", kBusIdle},
                   {GINTSTS, "GINTSTS", 0x0400'0020, kStatusFlags},
                   {GINTMSK, "GINTMSK"},
                   {GRXSTSR, "GRXSTSR"},
                   {GRXSTSP, "GRXSTSP"},
                   {GRXFSIZ, "GRXFSIZ", 0x200},
                   {DIEPTXF0, "DIEPTXF0", 0x0200'0200},
                   {HNPTXSTS, "HNPTXSTS", 0x0008'0200},
                   {GI2CCTL, "GI2CCTL"},
                   {GCCFG, "GCCFG"},
                   {CID, "CID", number("guid", 0x1200)},
                   {GSNPSID, "GSNPSID", number("release", 0x4F54'281A)},
                   {GHWCFG1, "GHWCFG1"},
                   {GHWCFG2, "GHWCFG2", number("hwcfg2", 0x229D'CD20)},
                   {GHWCFG3, "GHWCFG3", number("hwcfg3", 0x0200'01E8)},
                   {GHWCFG4, "GHWCFG4", number("hwcfg4", 0x0FF0'8030)},
                   {GLPMCFG, "GLPMCFG"},
                   {GDFIFOCFG, "GDFIFOCFG"},
                   {HPTXFSIZ, "HPTXFSIZ", 0x0200'0600},
                   {HCFG, "HCFG"},
                   {HPRT, "HPRT"},
                   {DCFG, "DCFG", 0x0220'0000},
                   {DCTL, "DCTL"},
                   {DSTS, "DSTS", 0x10},
                   {DIEPMSK, "DIEPMSK"},
                   {DOEPMSK, "DOEPMSK"},
                   {DAINT, "DAINT"},
                   {DAINTMSK, "DAINTMSK"},
                   {DVBUSDIS, "DVBUSDIS", 0x17D7},
                   {DVBUSPULSE, "DVBUSPULSE", 0x5B8},
                   {DTHRCTL, "DTHRCTL"},
                   {DIEPEMPMSK, "DIEPEMPMSK"},
                   {DEACHINT, "DEACHINT"},
                   {DEACHINTMSK, "DEACHINTMSK"},
                   {PCGCCTL, "PCGCCTL"}};
  for (uint32_t n = 1; n < endpoints; ++n) all.push_back({DIEPTXF1 + 4 * (n - 1), std::format("DIEPTXF{}", n), 0x0200'0200});
  // The core can have 16 endpoints.  ST's HAL clears all FIFO sizes, and Zephyr's
  // driver looks for endpoints that are on, whatever this one has.
  for (uint32_t n = endpoints; n < kMostEndpoints; ++n) {
    all.push_back({DIEPTXF1 + 4 * (n - 1), std::format("DIEPTXF{}", n)});
    all.push_back({DIEP + 0x20 * n + kControl, std::format("DIEPCTL{}", n)});
    all.push_back({DOEP + 0x20 * n + kControl, std::format("DOEPCTL{}", n)});
  }
  for (uint32_t n = 0; n < endpoints; ++n) {
    const uint32_t in = DIEP + 0x20 * n, out = DOEP + 0x20 * n;
    all.push_back({in + kControl, std::format("DIEPCTL{}", n), n == 0 ? kActive : 0});
    all.push_back({in + kInterrupt, std::format("DIEPINT{}", n), kFifoEmpty, ~kFifoEmpty});
    all.push_back({in + kSize, std::format("DIEPTSIZ{}", n)});
    all.push_back({in + kDma, std::format("DIEPDMA{}", n)});
    all.push_back({in + kFifoRoom, std::format("DTXFSTS{}", n)});
    all.push_back({out + kControl, std::format("DOEPCTL{}", n), n == 0 ? kActive : 0});
    all.push_back({out + kInterrupt, std::format("DOEPINT{}", n), 0, ~0u});
    all.push_back({out + kSize, std::format("DOEPTSIZ{}", n)});
    all.push_back({out + kDma, std::format("DOEPDMA{}", n)});
  }
  for (uint32_t channel = 0; channel < std::min(2 * endpoints, kMostChannels); ++channel) {
    static constexpr std::pair<uint32_t, const char*> kChannel[] = {{0, "HCCHAR"}, {8, "HCINT"}, {12, "HCINTMSK"}, {16, "HCTSIZ"}};
    for (const auto& [offset, name] : kChannel) all.push_back({HCCHAR0 + 0x20 * channel + offset, name + std::to_string(channel)});
  }
  return all;
}

class Otg final : public Model, private UsbController {
 public:
  Otg(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table(count(spec), spec)),
        endpoints_(count(spec)),
        fifo_words_(static_cast<uint32_t>(int_param(spec, "fifo_words", 320))),
        guid_(static_cast<uint32_t>(int_param(spec, "guid", 0x1200))),
        high_speed_(flag_param(spec, "high_speed", false)),
        port_(chip, name(), *this),
        in_(endpoints_),
        out_(endpoints_) {}

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }
  // Without its clock the controller is off the bus (on_clock), and only VBUS gets to it.
  void receive(std::string_view, Frame frame) override {
    const bool is_vbus = !frame.empty() && frame[0] <= static_cast<uint8_t>(usb::Bus::Power);
    if (!works() && !is_vbus) return;
    port_.receive(frame);
    update();
  }

 private:
  struct In {
    std::vector<uint8_t> fifo;
    uint32_t left = 0;     // bytes of the transfer that are still to be sent
    uint32_t written = 0;  // of the transfer, into the FIFO
    bool toggle = false;
  };
  struct Out {
    bool toggle = false;
    bool in_setup = false;  // the last packet was a SETUP
  };
  // An entry of the receive FIFO: a status word, then the packet's words.
  struct Arrived {
    uint32_t status = 0;
    Frame data;
  };

  static unsigned count(const PeripheralSpec& spec) {
    const int64_t endpoints = int_param(spec, "endpoints", 4);
    if (endpoints < 1 || endpoints > 16) throw std::invalid_argument(spec.name + ": endpoints must be from 1 to 16");
    return static_cast<unsigned>(endpoints);
  }

  // The chip was reset.  The core's own reset is the same but for the pull-up.
  void on_reset() override {
    port_.chip_reset();
    forget();
    frame_seen_ = chip_.now();
  }

  void forget() {
    in_.assign(endpoints_, {});
    out_.assign(endpoints_, {});
    arrived_.clear();
    reading_.clear();
    reads_from_ = 0;
    address_ = 0;
  }

  void on_state(StateIo& io) override {
    port_.state(io);
    for (In& e : in_) io(e.fifo, e.left, e.written, e.toggle);
    for (Out& e : out_) io(e.toggle, e.in_setup);
    const size_t waiting = io.count(arrived_.size());
    if (io.restoring()) arrived_.resize(waiting);
    for (Arrived& a : arrived_) io(a.status, a.data);
    io(reading_, reads_from_, address_, frame_seen_, session_);
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t& in_reg(unsigned n, uint32_t reg) { return reg_(DIEP + 0x20 * n + reg); }
  uint32_t in_reg(unsigned n, uint32_t reg) const { return reg_(DIEP + 0x20 * n + reg); }
  uint32_t& out_reg(unsigned n, uint32_t reg) { return reg_(DOEP + 0x20 * n + reg); }
  uint32_t out_reg(unsigned n, uint32_t reg) const { return reg_(DOEP + 0x20 * n + reg); }

  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case GOTGCTL: return (reg_(reg) & ~kSessionValid) | (session_valid() ? kSessionValid : 0);
      case GINTSTS: return interrupts();
      case GRXSTSR: case GRXSTSP: return arrived_.empty() ? 0 : arrived_.front().status;
      case DAINT: return endpoint_interrupts();
      case DSTS: {
        const uint32_t frame = port_.frame_number(chip_.now()) << 8;
        return frame | kFullSpeed | (port_.suspended() ? kSuspended : 0);
      }
      default: break;
    }
    if (reg >= DIEP && reg < DOEP) {
      const unsigned n = (reg - DIEP) / 0x20;
      if (reg % 0x20 == kInterrupt) return reg_(reg) | (fifo_is_empty(n) ? kFifoEmpty : 0);
      if (reg % 0x20 == kFifoRoom) return room(n);
    }
    return reg_(reg);
  }

  std::optional<Time> steady_until(uint32_t reg) const override {
    if (reg == GRXSTSP) return std::nullopt;
    return reg == DSTS ? port_.next_frame(chip_.now()) : kNever;
  }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = value(reg);
    if (reg == GRXSTSP) {
      pop();
      update();
    }
    return result;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg >= DIEP && reg < PCGCCTL) {
      const bool in = reg < DOEP;
      const unsigned n = (reg - (in ? DIEP : DOEP)) / 0x20;
      if (n >= endpoints_) return;
      switch (reg % 0x20) {
        case kControl: control(in, n, value); break;
        case kInterrupt: reg_(reg) &= ~value; break;
        case kFifoRoom: break;
        case kSize:
          reg_(reg) = value;
          // A transfer that a reset cut short may still have the endpoint enabled.
          if (in) in_[n].written = 0;
          if (in) in_[n].left = bits(value, 0, n == 0 ? 7 : 19);
          break;
        default: reg_(reg) = value;
      }
      return update();
    }
    switch (reg) {
      case GOTGCTL: reg_(reg) = (reg_(reg) & kIdIsB) | (value & (guid_ >= 0x2000 ? 0xFFu : 0u)); break;
      case GOTGINT: reg_(reg) &= ~value; break;
      case GINTSTS:
        reg_(reg) &= ~(value & kStatusFlags);
        if ((value & kSof) != 0) frame_seen_ = chip_.now();
        break;
      case GAHBCFG:
        if ((value & kDmaOn) != 0) return unsupported("its own DMA (GAHBCFG.DMAEN): firmware has to move the data itself");
        reg_(reg) = value;
        break;
      case GUSBCFG:
        if ((value & kForceHost) != 0) return unsupported("host mode (GUSBCFG.FHMOD)");
        reg_(reg) = value | (high_speed_ ? 0 : kFullSpeedPhy);
        break;
      case GRSTCTL: reset_parts(value); break;
      case GRXSTSR: case GRXSTSP: case CID: case GSNPSID: case GHWCFG1: case GHWCFG2: case GHWCFG3: case GHWCFG4: case DAINT:
      case DSTS: case HNPTXSTS: return;
      case DCTL: write_control(value); break;
      default: reg_(reg) = value;
    }
    attach();
    update();
  }

  void write_control(uint32_t value) {
    uint32_t nak = reg_(DCTL) & (kInNak | kOutNakStatus);
    if ((value & bit(7)) != 0) nak |= kInNak;          // SGINAK
    if ((value & bit(8)) != 0) nak &= ~kInNak;         // CGINAK
    if ((value & bit(9)) != 0 && (nak & kOutNakStatus) == 0) {  // SGONAK
      nak |= kOutNakStatus;
      arrived_.push_back({kOutNak << 17, {}});
    }
    if ((value & bit(10)) != 0) {                      // CGONAK
      nak &= ~kOutNakStatus;
      reg_(GINTSTS) &= ~kOutNakOn;
    }
    const bool wakes = (value & kRemoteWakeUp) != 0 && (reg_(DCTL) & kRemoteWakeUp) == 0;
    reg_(DCTL) = (value & (kRemoteWakeUp | kDisconnected | 0x70 | bit(11))) | nak;
    if (wakes && port_.suspended()) port_.wake_host();
    if (nak == 0) all_ready();
  }

  void reset_parts(uint32_t value) {
    if ((value & kCoreReset) != 0) {
      // The clock and power settings stay.
      for (const Register& r : registers()) {
        if (r.offset != GCCFG && r.offset != GUSBCFG && r.offset != PCGCCTL && r.offset != GAHBCFG) reg_(r.offset) = r.reset;
      }
      forget();
    }
    if ((value & kFlushReceive) != 0) {
      arrived_.clear();
      reading_.clear();
      reads_from_ = 0;
    }
    if ((value & kFlushTransmit) != 0) {
      const uint32_t fifo = bits(value, 6, 5);
      for (unsigned n = 0; n < endpoints_; ++n) {
        if (fifo == 0x10 || fifo_of(n) == fifo) in_[n].fifo.clear();
      }
    }
    reg_(GRSTCTL) = kBusIdle | (value & 0x1Fu << 6);
  }

  // ── VBUS and the pull-up ────────────────────────────────────────────

  bool session_valid() const {
    const uint32_t config = reg_(GCCFG);
    if (guid_ < 0x2000) return (config & kNoSensing) != 0 || ((config & kSenseB) != 0 && port_.powered());
    if ((reg_(GOTGCTL) & kOverrideOn) != 0) return (reg_(GOTGCTL) & kOverrideValid) != 0;
    return (config & kDetectVbus) != 0 && port_.powered();
  }

  // Something changed that the pull-up depends on.  Without a clock nothing notices.
  void attach() {
    if (!works()) return;
    const bool valid = session_valid();
    if (valid != std::exchange(session_, valid)) {
      if (valid) {
        reg_(GINTSTS) |= kSessionRequest;
      } else {
        reg_(GOTGINT) |= kSessionEnds;
      }
    }
    const bool on = (reg_(GCCFG) & kTransceiverOn) != 0 && (reg_(DCTL) & kDisconnected) == 0 && valid;
    if (on && (reg_(GUSBCFG) & kFullSpeedPhy) == 0) return unsupported("high speed with an external PHY (GUSBCFG.PHYSEL is 0)");
    port_.pull_up(on);
  }

  // The host sees it go with the clock, and what was going on with the bus ends there:
  // there are no deadlines() that could stand still.
  void on_clock() override {
    if (works()) attach(); else port_.pull_up(false);
    update();
  }

  // ── FIFOs ───────────────────────────────────────────────────────────

  bool in_window(uint32_t offset) const override { return offset >= kFifos && offset < kFifos + endpoints_ * kFifoWindow; }

  // Any of the windows reads the receive FIFO.
  uint32_t read_window(uint32_t, unsigned) override {
    uint32_t word = 0;
    if (reads_from_ >= reading_.size()) {
      warn_once(kFifos | 1, "the receive FIFO is read beyond the packet that GRXSTSP announced");
      return 0;
    }
    for (unsigned i = 0; i < 4 && reads_from_ < reading_.size(); ++i) word |= uint32_t{reading_[reads_from_++]} << 8 * i;
    return word;
  }

  void write_window(uint32_t offset, uint32_t value, unsigned) override {
    const unsigned n = (offset - kFifos) / kFifoWindow;
    In& endpoint = in_[n];
    if (room(n) == 0) return warn_once(kFifos | 2, std::format("the FIFO of endpoint {} overflows: a word is lost", n));
    const uint32_t bytes = std::min<uint32_t>(4, transfer_size(n) - std::min(endpoint.written, transfer_size(n)));
    for (unsigned i = 0; i < bytes; ++i) endpoint.fifo.push_back(static_cast<uint8_t>(value >> 8 * i));
    endpoint.written += bytes;
    // The register counts down as the data goes into the FIFO.
    in_reg(n, kSize) -= bytes;
    if (would_send(n)) port_.ready(static_cast<uint8_t>(n | 0x80));
    update();
  }

  uint32_t transfer_size(unsigned n) const { return in_[n].written + bits(in_reg(n, kSize), 0, n == 0 ? 7 : 19); }

  uint32_t fifo_of(unsigned n) const { return bits(in_reg(n, kControl), 22, 4); }
  // The words of an endpoint's transmit FIFO.
  uint32_t depth(unsigned n) const {
    const uint32_t fifo = fifo_of(n);
    if (fifo >= endpoints_) return 0;
    return std::min(reg_(fifo == 0 ? uint32_t{DIEPTXF0} : DIEPTXF1 + 4 * (fifo - 1)) >> 16, fifo_words_);
  }
  static uint32_t words_of(size_t bytes) { return static_cast<uint32_t>((bytes + 3) / 4); }
  uint32_t room(unsigned n) const {
    const uint32_t used = words_of(in_[n].fifo.size());
    return depth(n) - std::min(depth(n), used);
  }
  bool fifo_is_empty(unsigned n) const {
    const uint32_t used = words_of(in_[n].fifo.size());
    return (reg_(GAHBCFG) & kWhenEmpty) != 0 ? used == 0 : used <= depth(n) / 2;
  }

  bool has_room_for(size_t bytes) const {
    uint32_t used = words_of(reading_.size() - reads_from_);
    for (const Arrived& a : arrived_) used += 1 + words_of(a.data.size());
    return used + 1 + words_of(bytes) <= std::min(reg_(GRXFSIZ) & 0xFFFF, fifo_words_);
  }

  void push(uint32_t what, unsigned n, bool toggle, std::span<const uint8_t> data = {}) {
    const uint32_t pid = toggle ? 2 : 0;
    const uint32_t frame = port_.frame_number(chip_.now()) & 0xF;
    arrived_.push_back({n | static_cast<uint32_t>(data.size()) << 4 | pid << 15 | what << 17 | frame << 21, Frame(data.begin(), data.end())});
  }

  void pop() {
    if (arrived_.empty()) return warn_once(GRXSTSP | 1, "GRXSTSP is read while the receive FIFO is empty");
    if (reads_from_ < reading_.size()) warn_once(GRXSTSP | 2, "the next status is taken from the receive FIFO before the packet's data");
    Arrived first = std::move(arrived_.front());
    arrived_.pop_front();
    reading_ = std::move(first.data);
    reads_from_ = 0;
    const unsigned n = first.status & 0xF;
    switch (bits(first.status, 17, 4)) {
      case kOutNak: reg_(GINTSTS) |= kOutNakOn; break;
      case kOutDone: out_reg(n, kInterrupt) |= kComplete; break;
      case kSetupDone: out_reg(n, kInterrupt) |= kSetupPhaseDone; break;
      default: break;
    }
    // There is room again.
    for (unsigned e = 0; e < endpoints_; ++e) {
      if (would_take(e)) port_.ready(static_cast<uint8_t>(e));
    }
  }

  // ── Endpoints ───────────────────────────────────────────────────────

  void control(bool in, unsigned n, uint32_t value) {
    uint32_t& control = in ? in_reg(n, kControl) : out_reg(n, kControl);
    const uint32_t before = control;
    uint32_t now = (value & kControlFields) | (before & (kEnable | kNak | kOddFrame));
    if (n == 0) now |= kActive;
    if ((value & kClearNak) != 0) now &= ~kNak;
    if ((value & kSetNak) != 0) {
      now |= kNak;
      if (in) in_reg(n, kInterrupt) |= kNakEffective;
    }
    if ((value & kEven) != 0) now &= ~kOddFrame;
    if ((value & kOdd) != 0) now |= kOddFrame;
    // For endpoints with a toggle, the two set it.
    if ((value & (kEven | kOdd)) != 0) (in ? in_[n].toggle : out_[n].toggle) = (value & kOdd) != 0;
    if ((value & kDisable) != 0 && (before & kEnable) != 0) {
      now &= ~kEnable;
      (in ? in_reg(n, kInterrupt) : out_reg(n, kInterrupt)) |= kIsDisabled;
    } else if ((value & kEnable) != 0) {
      now |= kEnable;
    }
    // Only a SETUP takes the stall of endpoint 0 away.
    if (n == 0) now |= before & kStall;
    control = now;
    if (in ? would_send(n) || (now & kStall) != 0 : would_take(n) || (now & kStall) != 0) {
      port_.ready(static_cast<uint8_t>(n | (in ? 0x80 : 0)));
    }
  }

  void all_ready() {
    for (unsigned n = 0; n < endpoints_; ++n) {
      if (would_take(n)) port_.ready(static_cast<uint8_t>(n));
      if (would_send(n)) port_.ready(static_cast<uint8_t>(n | 0x80));
    }
  }

  uint32_t largest_packet(unsigned n) const {
    const uint32_t field = in_reg(n, kControl) & 0x7FF;
    return n == 0 ? 64u >> (field & 3) : field;
  }
  bool is_iso(uint32_t control) const { return bits(control, 18, 2) == 1; }

  bool would_send(unsigned n) const {
    const uint32_t control = in_reg(n, kControl);
    if ((control & (kEnable | kNak)) != kEnable || (reg_(DCTL) & kInNak) != 0) return false;
    if (bits(in_reg(n, kSize), 19, n == 0 ? 2 : 10) == 0) return false;
    return in_[n].fifo.size() >= std::min(in_[n].left, largest_packet(n));
  }
  bool would_take(unsigned n) const {
    const uint32_t control = out_reg(n, kControl);
    if ((control & (kEnable | kNak)) != kEnable || (reg_(DCTL) & kOutNakStatus) != 0) return false;
    const uint32_t largest = n == 0 ? 64 : control & 0x7FF;
    return bits(out_reg(n, kSize), 19, n == 0 ? 1 : 10) != 0 && has_room_for(largest);
  }

  // ── The cable ───────────────────────────────────────────────────────

  uint8_t new_address() const { return static_cast<uint8_t>(bits(reg_(DCFG), 4, 7)); }
  // Firmware writes DCFG before the status stage of Set Address, which is still at the old one.
  bool usb_answers_to(uint8_t address) const override { return address == address_ || address == new_address(); }

  void usb_power(bool) override { attach(); }

  void usb_reset(bool starts) override {
    if (!starts) {
      reg_(GINTSTS) |= kEnumerated;
      frame_seen_ = chip_.now();
      return;
    }
    reg_(GINTSTS) |= kBusReset;
    reg_(DCFG) &= ~(0x7Fu << 4);
    address_ = 0;
    reg_(DCTL) &= ~kRemoteWakeUp;
    for (unsigned n = 0; n < endpoints_; ++n) {
      in_[n].toggle = out_[n].toggle = false;
      out_[n].in_setup = false;
      if (n == 0) continue;
      in_reg(n, kControl) &= ~kActive;
      out_reg(n, kControl) &= ~kActive;
    }
  }
  void usb_suspended() override { reg_(GINTSTS) |= kEarlySuspend | kSuspend; }
  void usb_resumed() override { reg_(GINTSTS) |= kWakeUp; }

  Handshake usb_setup(uint8_t n, const std::array<uint8_t, 8>& request) override {
    if (n >= endpoints_ || bits(out_reg(n, kControl), 18, 2) != 0) return Handshake::None;
    if (!has_room_for(request.size() + 8)) return Handshake::None;
    push(kSetupData, n, false, request);
    out_[n].in_setup = true;
    uint32_t& size = out_reg(n, kSize);
    if (const uint32_t packets = bits(size, 29, 2)) size = (size & ~(3u << 29)) | (packets - 1) << 29;
    for (uint32_t* control : {&in_reg(n, kControl), &out_reg(n, kControl)}) *control = (*control | kNak) & ~kStall;
    in_[n].toggle = out_[n].toggle = true;
    return Handshake::Ack;
  }

  // The next stage of a control transfer begins.  Before, the host may send the SETUP
  // again, if it missed the Ack: firmware hears of the last one only.
  void end_setup(uint8_t n) {
    if (std::exchange(out_[n].in_setup, false)) push(kSetupDone, n, false);
  }

  Handshake usb_out(uint8_t n, bool toggle, std::span<const uint8_t> data) override {
    if (n >= endpoints_) return Handshake::None;
    end_setup(n);
    const uint32_t control = out_reg(n, kControl);
    if ((control & kActive) == 0) return Handshake::None;
    const bool iso = is_iso(control);
    if ((control & kStall) != 0) return Handshake::Stall;
    if (!iso && toggle != out_[n].toggle) return Handshake::Ack;
    if (!would_take(n)) {
      if ((control & kEnable) == 0) out_reg(n, kInterrupt) |= kTokenWhenDisabled;
      return iso ? Handshake::None : Handshake::Nak;
    }
    out_[n].toggle = !toggle;
    push(kOutData, n, toggle, data);
    uint32_t& size = out_reg(n, kSize);
    const uint32_t expected = bits(size, 0, n == 0 ? 7 : 19);
    size -= std::min(expected, static_cast<uint32_t>(data.size()));
    size -= 1u << 19;
    const uint32_t largest = n == 0 ? largest_packet(0) : control & 0x7FF;
    if (bits(size, 19, n == 0 ? 1 : 10) == 0 || data.size() < largest) {
      push(kOutDone, n, toggle);
      out_reg(n, kControl) = (control & ~kEnable) | kNak;
    }
    return iso ? Handshake::None : Handshake::Ack;
  }

  Handshake usb_in(uint8_t n, bool& toggle, Frame& data) override {
    if (n >= endpoints_) return Handshake::None;
    end_setup(n);
    const uint32_t control = in_reg(n, kControl);
    if ((control & kActive) == 0) return Handshake::None;
    const bool iso = is_iso(control);
    if ((control & kStall) != 0) return Handshake::Stall;
    if (!would_send(n)) {
      if ((control & (kEnable | kNak)) == kEnable && in_[n].fifo.empty()) in_reg(n, kInterrupt) |= kTokenWhenEmpty;
      return iso ? Handshake::None : Handshake::Nak;
    }
    toggle = !iso && in_[n].toggle;
    const uint32_t size = std::min(in_[n].left, largest_packet(n));
    data.assign(in_[n].fifo.begin(), in_[n].fifo.begin() + size);
    if (iso) usb_in_acknowledged(n);
    return Handshake::Ack;
  }

  void usb_in_acknowledged(uint8_t n) override {
    if (n >= endpoints_ || !would_send(n)) return;
    if (n == 0) address_ = new_address();
    In& endpoint = in_[n];
    const uint32_t size = std::min(endpoint.left, largest_packet(n));
    endpoint.fifo.erase(endpoint.fifo.begin(), endpoint.fifo.begin() + size);
    endpoint.left -= size;
    endpoint.toggle = !endpoint.toggle;
    in_reg(n, kSize) -= 1u << 19;
    if (bits(in_reg(n, kSize), 19, n == 0 ? 2 : 10) != 0) return;
    in_reg(n, kControl) = (in_reg(n, kControl) & ~kEnable) | kNak;
    in_reg(n, kInterrupt) |= kComplete;
  }

  // ── Time and interrupts ─────────────────────────────────────────────

  void on_time() override {
    const Time now = chip_.now();
    if (now >= port_.next_frame(frame_seen_)) {
      frame_seen_ = now;
      reg_(GINTSTS) |= kSof;
    }
    port_.on_time(now);
    update();
  }

  uint32_t endpoint_interrupts() const {
    uint32_t all = 0;
    for (unsigned n = 0; n < endpoints_; ++n) {
      const uint32_t enabled = reg_(DIEPMSK) | (bits(reg_(DIEPEMPMSK), n, 1) != 0 ? kFifoEmpty : 0);
      const uint32_t in = in_reg(n, kInterrupt) | (fifo_is_empty(n) ? kFifoEmpty : 0);
      if ((in & enabled) != 0) all |= bit(n);
      if ((out_reg(n, kInterrupt) & reg_(DOEPMSK)) != 0) all |= bit(16 + n);
    }
    return all;
  }

  uint32_t interrupts() const {
    const uint32_t endpoints = endpoint_interrupts() & reg_(DAINTMSK);
    return reg_(GINTSTS) | (reg_(GOTGINT) != 0 ? kOtgInterrupt : 0) | (arrived_.empty() ? 0 : kReceived) |
           ((reg_(DCTL) & kInNak) != 0 ? kInNakOn : 0) | ((endpoints & 0xFFFF) != 0 ? kInEndpoint : 0) |
           (endpoints >> 16 != 0 ? kOutEndpoint : 0);
  }

  void update() {
    set_irq(0, (reg_(GAHBCFG) & kGlobalInterrupt) != 0 && (interrupts() & reg_(GINTMSK)) != 0);
    // A start of frame only sets its flag, which firmware has to clear before the next one matters.
    const Time next_frame = (reg_(GINTSTS) & kSof) != 0 ? kNever : port_.next_frame(frame_seen_);
    chip_.schedule(*this, std::min(port_.deadline(), next_frame));
  }

  const unsigned endpoints_;
  const uint32_t fifo_words_, guid_;
  const bool high_speed_;
  UsbPort port_;
  std::vector<In> in_;
  std::vector<Out> out_;
  std::deque<Arrived> arrived_;  // the receive FIFO, whose first status GRXSTSR shows
  Frame reading_;                // the data that goes with the last status taken from it
  uint32_t reads_from_ = 0;
  uint8_t address_ = 0;
  Time frame_seen_ = 0;
  bool session_ = false;
};

}  // namespace

std::unique_ptr<Peripheral> make_otg(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Otg>(chip, spec); }

}  // namespace costar::target::stm32

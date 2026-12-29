// The CAN FD controller, FDCAN (RM0433 ch. 56 for the H7, RM0440 ch. 44 for the
// G4), on a costar channel device of the same name, with the frames of costar's
// Zephyr CAN driver:
//
//   bytes 0-3  the identifier, big-endian, plus 0x80000000 for an extended one,
//              0x40000000 for a remote and 0x20000000 for a CAN FD frame
//   byte 4     the DLC, plus 0x80 if the data goes at the data bit rate
//   bytes 5-   the data (none in a remote frame)
//
// Filters, received frames, frames to send and transmit events are in the
// message RAM, which is ordinary memory of the board: the core and the controller
// both read and write it.  On the H7 firmware says where each list is; on the G4
// each controller has a fixed layout.
//
// A frame is sent when its first bit goes out, and has been when its last one has:
// the time comes from NBTP, DBTP and the frame's own bits, stuffing included.
// Every transmission is acknowledged and there are no bus errors.  Controllers
// that start at the same instant don't arbitrate: the wire queues their frames.
//
// Unsupported: the timeout counter, timestamps from a timer, and time-triggered
// operation (whose registers are not there).
//
// Board: `irqs` = interrupt lines 0 and 1.  Parameters:
//   layout   "h7", or "g4": also the G0's, L5's and U5's
//   ram      the address of the message RAM; on the G4, of this controller's part
//   ram_kb   how much there is from there on (h7: 10)
//   divider  the part whose register at `divider_register` divides the kernel
//            clock for all controllers: the clock calibration unit's (h7) or
//            the first controller's (g4)
#include <algorithm>
#include <array>
#include <optional>
#include <vector>

#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  CREL = 0x000, ENDN = 0x004, DBTP = 0x00C, TEST = 0x010, RWD = 0x014, CCCR = 0x018, NBTP = 0x01C, TSCC = 0x020, TSCV = 0x024,
  TOCC = 0x028, TOCV = 0x02C, ECR = 0x040, PSR = 0x044, TDCR = 0x048, IR = 0x050, IE = 0x054, ILS = 0x058, ILE = 0x05C,
  // From here on the H7 and the G4 differ: the H7's offsets
  GFC = 0x080, SIDFC = 0x084, XIDFC = 0x088, XIDAM = 0x090, HPMS = 0x094, NDAT1 = 0x098, NDAT2 = 0x09C, RXF0C = 0x0A0,
  RXF0S = 0x0A4, RXF0A = 0x0A8, RXBC = 0x0AC, RXF1C = 0x0B0, RXF1S = 0x0B4, RXF1A = 0x0B8, RXESC = 0x0BC, TXBC = 0x0C0,
  TXFQS = 0x0C4, TXESC = 0x0C8, TXBRP = 0x0CC, TXBAR = 0x0D0, TXBCR = 0x0D4, TXBTO = 0x0D8, TXBCF = 0x0DC, TXBTIE = 0x0E0,
  TXBCIE = 0x0E4, TXEFC = 0x0F0, TXEFS = 0x0F4, TXEFA = 0x0F8,
};

struct Moved {
  uint32_t g4;
  uint32_t h7;
};
// The G4's registers after ILE, and what they are on the H7.
constexpr std::array kMoved = std::to_array<Moved>({
    {0x080, GFC}, {0x084, XIDAM}, {0x088, HPMS}, {0x090, RXF0S}, {0x094, RXF0A}, {0x098, RXF1S}, {0x09C, RXF1A},
    {0x0C0, TXBC}, {0x0C4, TXFQS}, {0x0C8, TXBRP}, {0x0CC, TXBAR}, {0x0D0, TXBCR}, {0x0D4, TXBTO}, {0x0D8, TXBCF},
    {0x0DC, TXBTIE}, {0x0E0, TXBCIE}, {0x0E4, TXEFS}, {0x0E8, TXEFA},
});

// CCCR
constexpr uint32_t kInit = bit(0), kConfigure = bit(1), kRestricted = bit(2), kClockStopped = bit(3), kStopClock = bit(4),
                   kMonitor = bit(5), kOneShot = bit(6), kTestMode = bit(7), kFdOperation = bit(8), kRateSwitch = bit(9);
constexpr uint32_t kLoopback = bit(4);  // TEST

// The interrupts, numbered as in the H7's IR
enum Event : unsigned {
  Fifo0New = 0, Fifo0Watermark = 1, Fifo0Full = 2, Fifo0Lost = 3, Fifo1New = 4, Fifo1Lost = 7, HighPriority = 8, Sent = 9, Cancelled = 10,
  FifoEmpty = 11, EventNew = 12, EventWatermark = 13, EventFull = 14, EventLost = 15, TimestampWrap = 16, BufferNew = 19,
};
// The G4's IR bit of each: it has no watermarks or receive buffers.
constexpr std::array<int, 30> kG4Bit = {0, -1, 1, 2, 3, -1, 4, 5, 6, 7, 8, 9, 10, -1, 11, 12, 13, 14, 15, -1,
                                        -1, -1, 16, 17, 18, 19, 20, 21, 22, 23};
// The G4's ILS moves interrupts by groups: the first IR bit after each group.
constexpr std::array<unsigned, 7> kG4GroupEnd = {3, 6, 9, 13, 16, 18, 24};

// In a message RAM element, whether sent or received
constexpr uint32_t kExtended = bit(30), kRemote = bit(29), kFd = bit(21), kSwitched = bit(20);
// On the channel
constexpr uint32_t kWireExtended = bit(31), kWireRemote = bit(30), kWireFd = bit(29);
constexpr uint8_t kWireSwitched = 0x80;

struct CanFrame {
  uint32_t id = 0;       // word 0 of an element: XTD, RTR and the identifier
  uint32_t control = 0;  // of word 1: FDF, BRS and DLC
  std::vector<uint8_t> data;

  bool extended() const { return (id & kExtended) != 0; }
  bool remote() const { return (id & kRemote) != 0; }
  uint32_t number() const { return extended() ? id & 0x1FFF'FFFF : id >> 18 & 0x7FF; }
  uint32_t dlc() const { return bits(control, 16, 4); }
  bool fd() const { return (control & kFd) != 0; }
  bool switched() const { return (control & kSwitched) != 0; }
};

size_t length_of(uint32_t dlc, bool fd) {
  constexpr std::array<uint8_t, 16> kFdLengths = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
  return fd ? kFdLengths[dlc] : std::min<size_t>(dlc, 8);
}

struct FrameBits {
  unsigned nominal = 0;
  unsigned data = 0;  // of a frame that switches its bit rate
};

// The bits a frame takes on the bus, from its first to the end of the
// intermission after it.
FrameBits bits_on_bus(const CanFrame& frame) {
  std::vector<bool> sent;
  const auto put = [&](uint32_t value, unsigned count) {
    for (unsigned i = count; i-- > 0;) sent.push_back((value >> i & 1) != 0);
  };
  const uint32_t number = frame.number();
  const uint32_t remote = frame.remote() ? 1 : 0;
  put(0, 1);  // start of frame
  if (frame.extended()) {
    put(number >> 18, 11);
    put(3, 2);  // SRR, IDE
    put(number & 0x3FFFF, 18);
    put(remote, 1);
  } else {
    put(number, 11);
    put(remote << 1, 2);  // RTR, IDE
  }
  if (frame.fd()) put(frame.switched() ? 5 : 4, 3);  // FDF, res, BRS
  else put(0, frame.extended() ? 2 : 1);
  const size_t arbitration = sent.size();
  if (frame.fd()) put(0, 1);  // ESI
  put(frame.dlc(), 4);
  for (const uint8_t byte : frame.data) put(byte, 8);

  if (!frame.fd()) {
    uint32_t crc = 0;
    for (const bool sent_bit : sent) {
      const bool invert = sent_bit != ((crc & 0x4000) != 0);
      crc = (crc << 1 & 0x7FFF) ^ (invert ? 0x4599 : 0);
    }
    put(crc, 15);
  }
  // After five equal bits comes an opposite one, which counts for the next five.
  unsigned stuffed_early = 0, stuffed_late = 0, run = 0;
  bool last = true;
  for (size_t i = 0; i < sent.size(); ++i) {
    run = sent[i] == last ? run + 1 : 1;
    last = sent[i];
    if (run == 5) {
      ++(i < arbitration ? stuffed_early : stuffed_late);
      last = !last;
      run = 1;
    }
  }
  constexpr unsigned kDelimitersAckEndAndIntermission = 1 + 2 + 7 + 3;
  FrameBits all;
  all.nominal = static_cast<unsigned>(arbitration) + stuffed_early + kDelimitersAckEndAndIntermission;
  unsigned rest = static_cast<unsigned>(sent.size() - arbitration) + stuffed_late;
  // An FD frame's CRC follows a stuff count, with a stuff bit before every four bits.
  if (frame.fd()) rest += 4 + (frame.data.size() <= 16 ? 17 + 6 : 21 + 7);
  (frame.switched() ? all.data : all.nominal) += rest;
  return all;
}

Registers table(const PeripheralSpec& spec) {
  const bool g4 = text_param(spec, "layout", "h7") == "g4";
  Registers all = {{CREL, "CREL", 0x3214'1218}, {ENDN, "ENDN", 0x8765'4321}, {DBTP, "DBTP", 0x0000'0A33}, {TEST, "TEST"},
                   {RWD, "RWD"}, {CCCR, "CCCR", 1}, {NBTP, "NBTP", 0x0600'0A03}, {TSCC, "TSCC"}, {TSCV, "TSCV"},
                   {TOCC, "TOCC", 0xFFFF'0000}, {TOCV, "TOCV", 0xFFFF}, {ECR, "ECR"}, {PSR, "PSR", 0x707}, {TDCR, "TDCR"},
                   {IR, "IR", 0, ~0u}, {IE, "IE"}, {ILS, "ILS"}, {ILE, "ILE"}};
  const Registers h7 = {{GFC, "GFC"}, {SIDFC, "SIDFC"}, {XIDFC, "XIDFC"}, {XIDAM, "XIDAM", 0x1FFF'FFFF}, {HPMS, "HPMS"},
                        {NDAT1, "NDAT1", 0, ~0u}, {NDAT2, "NDAT2", 0, ~0u}, {RXF0C, "RXF0C"}, {RXF0S, "RXF0S"}, {RXF0A, "RXF0A"},
                        {RXBC, "RXBC"}, {RXF1C, "RXF1C"}, {RXF1S, "RXF1S"}, {RXF1A, "RXF1A"}, {RXESC, "RXESC"}, {TXBC, "TXBC"},
                        {TXFQS, "TXFQS", g4 ? 3u : 0u}, {TXESC, "TXESC"}, {TXBRP, "TXBRP"}, {TXBAR, "TXBAR"}, {TXBCR, "TXBCR"},
                        {TXBTO, "TXBTO"}, {TXBCF, "TXBCF"}, {TXBTIE, "TXBTIE"}, {TXBCIE, "TXBCIE"}, {TXEFC, "TXEFC"},
                        {TXEFS, "TXEFS"}, {TXEFA, "TXEFA"}};
  if (!g4) {
    all.insert(all.end(), h7.begin(), h7.end());
    return all;
  }
  for (const Moved& moved : kMoved) {
    Register r = *std::ranges::find(h7, moved.h7, &Register::offset);
    r.offset = moved.g4;
    if (moved.h7 == GFC) r.name = "RXGFC";
    all.push_back(r);
  }
  // The clock divider of all controllers, beyond the first one's registers
  if (!text_param(spec, "divider", "").empty() && text_param(spec, "divider", "") == spec.name) all.push_back({0x100, "CKDIV"});
  return all;
}

class Fdcan final : public Model {
 public:
  Fdcan(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table(spec)),
        g4_(text_param(spec, "layout", "h7") == "g4"),
        ram_(static_cast<uint32_t>(int_param(spec, "ram", 0))),
        ram_words_(g4_ ? 0x350 / 4 : static_cast<uint32_t>(int_param(spec, "ram_kb", 10)) * 256),
        divider_name_(text_param(spec, "divider", "")) {
    const std::string layout = text_param(spec, "layout", "h7");
    if (layout != "h7" && layout != "g4") throw std::invalid_argument(name() + ": no layout '" + layout + "'");
    if (ram_ == 0) throw std::invalid_argument(name() + ": needs the address of its message RAM ('ram')");
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }

  void receive(std::string_view, Frame bytes) override {
    if (bytes.size() < 5) return warn_once(RXF0S | 1, "a frame too short for CAN arrives: ignored");
    const uint32_t header = uint32_t{bytes[0]} << 24 | uint32_t{bytes[1]} << 16 | uint32_t{bytes[2]} << 8 | bytes[3];
    CanFrame frame;
    frame.id = (header & kWireExtended) != 0 ? (header & 0x1FFF'FFFF) | kExtended : (header & 0x7FF) << 18;
    if ((header & kWireRemote) != 0) frame.id |= kRemote;
    frame.control = uint32_t{bytes[4] & 0xFu} << 16;
    if ((header & kWireFd) != 0) frame.control |= kFd | ((bytes[4] & kWireSwitched) != 0 ? kSwitched : 0);
    if (frame.fd() && (cccr() & kFdOperation) == 0) {
      return warn_once(RXF0S | 2, "a CAN FD frame arrives and CCCR.FDOE is off: a chip would signal a bus error; ignored");
    }
    frame.data.assign(bytes.begin() + 5, bytes.end());
    frame.data.resize(frame.remote() ? 0 : length_of(frame.dlc(), frame.fd()));
    if (!on_bus() || loops_back() || chip_.now() < on_bus_at_) return;
    note_good_frame(frame);
    accept(frame);
    update();
  }

  void clocks_changed() override {
    if (kernel_hz() == stamp_clock_.hz) return;
    stamp_cycles_ = stamp_cycles();
    stamp_clock_ = {chip_.now(), kernel_hz()};
    transmit_next(chip_.now());
    update();
  }

  // What the divider register of this part does to the kernel clock.
  uint32_t kernel_divider() const {
    if (g4_) return std::max(1u, 2 * bits(reg_(0x100), 0, 4));
    return 1;
  }

 private:
  struct List {
    uint32_t start = 0;  // in words of message RAM
    uint32_t count = 0;
    uint32_t words = 0;  // of an element
  };
  struct Fifo {
    uint32_t fill = 0, get = 0, put = 0;
  };
  static constexpr uint32_t kNone = ~0u;

  void connect() override {
    if (divider_name_.empty()) return;
    divider_ = part<Model>(divider_name_);
    if (divider_ == nullptr) throw std::invalid_argument(name() + ": its divider " + divider_name_ + " is not on the board");
  }

  bool has_own_clock() const override { return true; }
  void on_clock() override { clocks_changed(); }  // its enable bit is the bus's

  void on_reset() override {
    leave_bus();
    restart_stamps();
  }

  // What CCE and a reset do to the lists.
  void leave_bus() {
    rx_ = {};
    events_ = {};
    pending_ = cancelling_ = 0;
    tx_get_ = tx_put_ = used_ = 0;
    sending_ = kNone;
    done_at_ = kNever;
    for (const uint32_t reg : {HPMS, TXBTO, TXBCF}) at(reg) = 0;
  }

  void on_state(StateIo& io) override {
    for (Fifo& f : rx_) io(f.fill, f.get, f.put);
    io(events_.fill, events_.get, events_.put, pending_, cancelling_, tx_get_, tx_put_, used_, sending_, done_at_,
       on_bus_at_, stamp_cycles_, stamp_clock_, wraps_seen_);
  }

  // ── Registers, by the H7's names ────────────────────────────────────

  uint32_t offset_of(uint32_t reg) const {
    if (!g4_ || reg < GFC) return reg;
    const auto moved = std::ranges::find(kMoved, reg, &Moved::h7);
    return moved == kMoved.end() ? kNone : moved->g4;
  }
  uint32_t name_of(uint32_t offset) const {
    if (!g4_ || offset < GFC) return offset;
    const auto moved = std::ranges::find(kMoved, offset, &Moved::g4);
    return moved == kMoved.end() ? kNone : moved->h7;
  }
  uint32_t& at(uint32_t reg) { return reg_(offset_of(reg)); }
  uint32_t at(uint32_t reg) const { return reg_(offset_of(reg)); }
  uint32_t cccr() const { return reg_(CCCR); }

  List standard_filters() const {
    if (g4_) return {0, bits(at(GFC), 16, 5), 1};
    return {bits(at(SIDFC), 2, 14), std::min(bits(at(SIDFC), 16, 8), 128u), 1};
  }
  List extended_filters() const {
    if (g4_) return {28, bits(at(GFC), 24, 4), 2};
    return {bits(at(XIDFC), 2, 14), std::min(bits(at(XIDFC), 16, 7), 64u), 2};
  }
  static uint32_t element_words(uint32_t code) {
    constexpr std::array<uint8_t, 8> kDataWords = {2, 3, 4, 5, 6, 8, 12, 16};
    return 2 + kDataWords[code];
  }
  List rx_list(unsigned fifo) const {
    if (g4_) return {fifo == 0 ? 44u : 98u, 3, 18};
    const uint32_t config = at(fifo == 0 ? RXF0C : RXF1C);
    return {bits(config, 2, 14), std::min(bits(config, 16, 7), 64u), element_words(bits(at(RXESC), 4 * fifo, 3))};
  }
  List rx_buffers() const { return {bits(at(RXBC), 2, 14), 64, element_words(bits(at(RXESC), 8, 3))}; }
  List event_list() const {
    if (g4_) return {152, 3, 2};
    return {bits(at(TXEFC), 2, 14), std::min(bits(at(TXEFC), 16, 6), 32u), 2};
  }
  List tx_buffers() const {
    if (g4_) return {158, 3, 18};
    return {bits(at(TXBC), 2, 14), std::min(dedicated() + queued(), 32u), element_words(bits(at(TXESC), 0, 3))};
  }
  // The transmit buffers: first the dedicated ones, then those of the FIFO or queue.
  uint32_t dedicated() const { return g4_ ? 0 : std::min(bits(at(TXBC), 16, 6), 32u); }
  uint32_t queued() const { return g4_ ? 3 : std::min(bits(at(TXBC), 24, 6), 32u - dedicated()); }
  bool is_queue() const { return (at(TXBC) & bit(g4_ ? 24 : 30)) != 0; }
  bool overwrites(unsigned fifo) const { return g4_ ? (at(GFC) & bit(9 - fifo)) != 0 : (at(fifo == 0 ? RXF0C : RXF1C) & bit(31)) != 0; }

  uint32_t load(uint32_t word) {
    std::array<uint8_t, 4> bytes{};
    if (word >= ram_words_ || !chip_.dma_read(ram_ + 4 * word, bytes)) {
      warn_once(CCCR | 1, "a list of the message RAM goes beyond its end");
      return 0;
    }
    return uint32_t{bytes[0]} | uint32_t{bytes[1]} << 8 | uint32_t{bytes[2]} << 16 | uint32_t{bytes[3]} << 24;
  }
  void store(uint32_t word, uint32_t value) {
    const std::array<uint8_t, 4> bytes = {static_cast<uint8_t>(value), static_cast<uint8_t>(value >> 8),
                                          static_cast<uint8_t>(value >> 16), static_cast<uint8_t>(value >> 24)};
    if (word >= ram_words_ || !chip_.dma_write(ram_ + 4 * word, bytes)) {
      warn_once(CCCR | 1, "a list of the message RAM goes beyond its end");
    }
  }

  std::optional<Time> steady_until(uint32_t offset) const override {
    const uint32_t reg = name_of(offset);
    if (reg == PSR) {
      if ((reg_(PSR) & 0x7F07) != 0x707) return std::nullopt;  // reading changes it
      return on_bus() && chip_.now() < on_bus_at_ ? on_bus_at_ : kNever;
    }
    const bool counts = (reg == IR && bits(reg_(TSCC), 0, 2) == 1) || reg == TSCV || reg == ECR;
    return counts ? std::nullopt : std::optional(kNever);
  }

  uint32_t on_read(uint32_t offset) override {
    const uint32_t result = value(offset);
    if (offset == PSR) reg_(PSR) = (reg_(PSR) & ~0x7800u) | 0x707;  // reading sets LEC to "no change"
    if (offset == ECR) reg_(ECR) &= 0xFFFF;
    return result;
  }

  // That an element was lost is a copy of the interrupt's flag, and goes with it.
  uint32_t fifo_status(const Fifo& fifo, uint32_t size, Event lost) const {
    const bool full = size != 0 && fifo.fill == size;
    return fifo.fill | fifo.get << 8 | fifo.put << 16 | (full ? bit(24) : 0) | ((reg_(IR) & flag(lost)) != 0 ? bit(25) : 0);
  }

  uint32_t value(uint32_t offset) const override {
    const uint32_t reg = name_of(offset);
    switch (reg) {
      case RXF0S: return fifo_status(rx_[0], rx_list(0).count, Fifo0Lost);
      case RXF1S: return fifo_status(rx_[1], rx_list(1).count, Fifo1Lost);
      case TXEFS: return fifo_status(events_, event_list().count, EventLost);
      case TXFQS: return queue_status();
      case TXBRP: return pending_;
      case TXBAR: case TXBCR: return 0;
      case TSCV: return timestamp();
      case IR: return reg_(IR) | (wraps() != wraps_seen_ ? flag(TimestampWrap) : 0);
      case PSR: return reg_(PSR) | activity() << 3;
      case TEST: return reg_(TEST) | bit(7);  // RX is recessive
      default: return reg_(offset);
    }
  }

  uint32_t activity() const {
    if (!on_bus() || chip_.now() < on_bus_at_) return 0;
    return sending_ != kNone ? 3 : 1;
  }

  // Registers that say how the controller works, which CCCR.INIT and CCE unlock.
  bool is_protected(uint32_t reg) const {
    switch (reg) {
      case DBTP: case TEST: case RWD: case NBTP: case TSCC: case TOCC: case TDCR: case GFC: case SIDFC: case XIDFC: case XIDAM:
      case RXF0C: case RXF1C: case RXBC: case RXESC: case TXBC: case TXESC: case TXEFC: case kNone: return true;
      default: return false;
    }
  }

  void on_write(uint32_t offset, uint32_t value) override {
    const uint32_t reg = name_of(offset);
    if (is_protected(reg) && (cccr() & (kInit | kConfigure)) != (kInit | kConfigure)) {
      return warn_once(offset | 1, register_name(offset) + " is written without CCCR.INIT and CCE: ignored");
    }
    switch (reg) {
      case CREL: case ENDN: case ECR: case PSR: case HPMS: case RXF0S: case RXF1S: case TXFQS: case TXBRP: case TXBTO: case TXBCF:
      case TXEFS: return;
      case CCCR: write_control(value); break;
      case TSCC:
        if (bits(value, 0, 2) == 2) return unsupported("timestamps from a timer (TSCC.TSS = 2)");
        reg_(TSCC) = value & 0xF'0003;
        restart_stamps();
        break;
      case TSCV: restart_stamps(); break;
      case TOCC:
        if ((value & 1) != 0) return unsupported("the timeout counter (TOCC.ETOC)");
        reg_(TOCC) = value;
        reg_(TOCV) = value >> 16;
        break;
      case TOCV: return;
      case TEST: reg_(TEST) = value & 0x70; break;
      case IR:
        if ((value & flag(TimestampWrap)) != 0) wraps_seen_ = wraps();
        reg_(IR) &= ~value;
        break;
      case NDAT1: case NDAT2: at(reg) &= ~value; break;
      case RXF0A: acknowledge(rx_[0], rx_list(0).count, value & 0x3F, offset); break;
      case RXF1A: acknowledge(rx_[1], rx_list(1).count, value & 0x3F, offset); break;
      case TXEFA: acknowledge(events_, event_list().count, value & 0x1F, offset); break;
      case TXBAR: request(value); break;
      case TXBCR: cancel(value); break;
      default: reg_(offset) = value; break;
    }
    transmit_next(chip_.now());
    update();
  }

  void write_control(uint32_t value) {
    const uint32_t before = cccr();
    const bool configurable = (before & (kInit | kConfigure)) == (kInit | kConfigure);
    uint32_t next = value & 0xF3F7;
    if (!configurable) {
      // Test, monitoring and restricted modes can be left at any time, but nothing entered.
      const uint32_t leaves = kRestricted | kMonitor | kTestMode;
      const uint32_t fixed = 0xF3F7 & ~(kInit | kConfigure | kStopClock | leaves);
      const uint32_t wanted = next;
      next = (wanted & (kInit | kConfigure | kStopClock)) | (before & fixed) | (before & wanted & leaves);
      if (next != wanted) warn_once(CCCR | 2, "CCCR's modes are written without INIT and CCE: ignored");
    }
    if ((next & kStopClock) != 0) next |= kInit | kClockStopped;
    if ((next & kInit) == 0 || (before & kInit) == 0) next &= ~kConfigure;  // CCE needs INIT to have been there
    if ((next & kTestMode) == 0) reg_(TEST) = 0;
    reg_(CCCR) = next;
    if ((next & kConfigure) != 0 && (before & kConfigure) == 0) leave_bus();
    if ((next & kInit) != 0 && (before & kInit) == 0 && sending_ != kNone) {
      sending_ = kNone;  // cut short; the frame is sent again when the bus is joined
      done_at_ = kNever;
    }
    if ((next & kInit) == 0 && (before & kInit) != 0) {
      if (kernel_hz() != stamp_clock_.hz) restart_stamps();  // the divider changed
      on_bus_at_ = time_add(chip_.now(), bus_time({.nominal = 11}));
    }
  }

  bool on_bus() const { return (cccr() & kInit) == 0 && kernel_hz() != 0; }
  bool loops_back() const { return (reg_(TEST) & kLoopback) != 0; }

  // ── Time ────────────────────────────────────────────────────────────

  uint64_t kernel_hz() const {
    const uint64_t rate = rcc() != nullptr ? rcc()->running_kernel(*this) : clock_hz();
    if (divider_ == nullptr) return rate;
    if (const auto* first = dynamic_cast<const Fdcan*>(divider_)) return rate / first->kernel_divider();
    // The H7's calibration unit: CCFG.CDIV
    const uint32_t divide = bits(divider_->peek(4, 4).value_or(0), 16, 4);
    return rate / std::max(1u, 2 * divide);
  }

  uint64_t nominal_cycles() const {
    const uint32_t timing = reg_(NBTP);
    return uint64_t{bits(timing, 16, 9) + 1} * (bits(timing, 8, 8) + bits(timing, 0, 7) + 3);
  }
  uint64_t data_cycles() const {
    const uint32_t timing = reg_(DBTP);
    return uint64_t{bits(timing, 16, 5) + 1} * (bits(timing, 8, 5) + bits(timing, 4, 4) + 3);
  }
  Time bus_time(const FrameBits& frame) const {
    if (kernel_hz() == 0) return 0;
    return ticks_to_ns(frame.nominal * nominal_cycles() + frame.data * data_cycles(), kernel_hz());
  }

  // Of the kernel clock, since the timestamps began.
  uint64_t stamp_cycles() const { return stamp_cycles_ + stamp_clock_.ticks(chip_.now()); }
  uint64_t cycles_per_stamp() const { return nominal_cycles() * (bits(reg_(TSCC), 16, 4) + 1); }
  // Bit times, by TSCC's prescaler.
  uint64_t stamps() const { return bits(reg_(TSCC), 0, 2) == 1 ? stamp_cycles() / cycles_per_stamp() : 0; }
  uint32_t timestamp() const { return static_cast<uint32_t>(stamps() & 0xFFFF); }
  uint64_t wraps() const { return stamps() >> 16; }
  void restart_stamps() {
    stamp_clock_ = {chip_.now(), kernel_hz()};
    stamp_cycles_ = 0;
    wraps_seen_ = 0;
  }

  // ── Sending ─────────────────────────────────────────────────────────

  uint32_t queue_status() const {
    const uint32_t first = dedicated(), size = queued();
    const uint32_t waiting = static_cast<uint32_t>(__builtin_popcountll(pending_ & queue_mask()));
    const bool full = size == 0 || waiting == size;
    if (is_queue()) {
      uint32_t free = first;
      while (free < first + size && (pending_ & bit(free)) != 0) ++free;
      return (full ? bit(21) : 0) | (full ? 0 : free << 16);
    }
    // A FIFO frees its buffers in order: a cancelled one stays until its turn.
    return (size - used_) | (size == 0 ? 0 : (first + tx_get_) << 8 | (first + tx_put_) << 16) | (used_ == size ? bit(21) : 0);
  }
  uint32_t queue_mask() const {
    const uint64_t mask = ((uint64_t{1} << queued()) - 1) << dedicated();
    return static_cast<uint32_t>(mask);
  }

  void request(uint32_t which) {
    if ((cccr() & kConfigure) != 0) return warn_once(TXBAR | 1, "TXBAR is written with CCCR.CCE set: ignored");
    const uint32_t all = tx_buffers().count;
    for (uint32_t b = 0; b < 32; ++b) {
      if ((which & bit(b)) == 0) continue;
      if (b >= all) {
        warn_once(TXBAR | 2, "TXBAR asks for a transmit buffer that TXBC doesn't have: ignored");
        continue;
      }
      if ((pending_ & bit(b)) != 0) continue;
      pending_ |= bit(b);
      at(TXBTO) &= ~bit(b);
      at(TXBCF) &= ~bit(b);
      if (!is_queue() && (queue_mask() & bit(b)) != 0) {
        tx_put_ = (tx_put_ + 1) % queued();
        ++used_;
      }
    }
  }

  void cancel(uint32_t which) {
    const uint32_t wanted = which & pending_;
    if (sending_ != kNone && (wanted & bit(sending_)) != 0) cancelling_ |= bit(sending_);
    const uint32_t now = sending_ != kNone ? wanted & ~bit(sending_) : wanted;
    pending_ &= ~now;
    at(TXBCF) |= now;
    if ((now & at(TXBCIE)) != 0) raise(Cancelled);
    free_buffers();
  }

  // A FIFO's get index passes the buffers that wait no more.
  void free_buffers() {
    if (is_queue()) return;
    while (used_ > 0 && (pending_ & bit(dedicated() + tx_get_)) == 0) {
      tx_get_ = (tx_get_ + 1) % queued();
      if (--used_ == 0) raise(FifoEmpty);
    }
  }

  // Of the frames waiting, the most urgent identifier; of a FIFO only its oldest.
  uint32_t next_to_send() {
    const List buffers = tx_buffers();
    uint32_t best = kNone, best_rank = 0;
    for (uint32_t b = 0; b < buffers.count; ++b) {
      if ((pending_ & bit(b)) == 0) continue;
      if (!is_queue() && b >= dedicated() && b != dedicated() + tx_get_) continue;
      const uint32_t rank = urgency(load(buffers.start + b * buffers.words));
      if (best == kNone || rank < best_rank) {
        best = b;
        best_rank = rank;
      }
    }
    return best;
  }
  // As arbitration sees an identifier: a base one before its extensions.
  static uint32_t urgency(uint32_t id) {
    const uint32_t remote = (id & kRemote) != 0 ? 1 : 0;
    if ((id & kExtended) != 0) return (id >> 18 & 0x7FF) << 21 | bit(20) | bit(19) | (id & 0x3FFFF) << 1 | remote;
    return (id >> 18 & 0x7FF) << 21 | remote << 20;
  }

  CanFrame buffer_frame(uint32_t buffer) {
    const List buffers = tx_buffers();
    const uint32_t start = buffers.start + buffer * buffers.words;
    CanFrame frame{.id = load(start) & 0x7FFF'FFFF, .control = load(start + 1) & 0x3F'0000, .data = {}};
    if ((cccr() & kFdOperation) == 0) frame.control &= ~(kFd | kSwitched);
    if ((cccr() & kRateSwitch) == 0 || !frame.fd()) frame.control &= ~kSwitched;
    if (frame.fd()) frame.id &= ~kRemote;
    if (!frame.extended()) frame.id &= ~0x3FFFFu;
    const size_t length = frame.remote() ? 0 : length_of(frame.dlc(), frame.fd());
    const size_t held = 4 * (buffers.words - 2);
    if (length > held) warn_once(TXESC | 1, "a frame is longer than TXESC's data field: the rest is sent as 0xCC");
    for (size_t i = 0; i < length; ++i) {
      const uint32_t word = i < held ? load(start + 2 + static_cast<uint32_t>(i / 4)) : 0xCCCC'CCCC;
      frame.data.push_back(static_cast<uint8_t>(word >> 8 * (i % 4)));
    }
    return frame;
  }

  void transmit_next(Time now) {
    if (sending_ != kNone || pending_ == 0 || !on_bus()) return;
    if (chip_.now() < on_bus_at_) return chip_.schedule(*this, on_bus_at_);
    const bool silent = (cccr() & (kMonitor | kRestricted)) != 0;
    if (silent && !loops_back()) {
      return warn_once(TXBAR | 3, "a frame waits to be sent in bus monitoring or restricted mode: it never will be");
    }
    sending_ = next_to_send();
    if (sending_ == kNone) return;
    const CanFrame frame = buffer_frame(sending_);
    done_at_ = time_add(now, bus_time(bits_on_bus(frame)));
    chip_.schedule(*this, done_at_);
    if (!silent) chip_.send(name(), wire_format(frame));
  }

  static Frame wire_format(const CanFrame& frame) {
    const uint32_t header = frame.number() | (frame.extended() ? kWireExtended : 0) | (frame.remote() ? kWireRemote : 0) |
                            (frame.fd() ? kWireFd : 0);
    Frame bytes{static_cast<uint8_t>(header >> 24), static_cast<uint8_t>(header >> 16), static_cast<uint8_t>(header >> 8),
                static_cast<uint8_t>(header), static_cast<uint8_t>(frame.dlc() | (frame.switched() ? kWireSwitched : 0))};
    bytes.insert(bytes.end(), frame.data.begin(), frame.data.end());
    return bytes;
  }

  bool has_clock() const override { return kernel_hz() != 0; }
  std::vector<Time*> deadlines() override { return {&done_at_, &on_bus_at_}; }
  void deadlines_moved() override { chip_.schedule(*this, sending_ != kNone ? done_at_ : pending_ != 0 ? on_bus_at_ : kNever); }

  void on_time() override {
    if (sending_ == kNone || chip_.now() < done_at_) {
      transmit_next(chip_.now());
      return update();
    }
    const Time end = done_at_;
    const uint32_t buffer = sending_;
    const CanFrame frame = buffer_frame(buffer);
    const bool in_spite_of_cancelling = (cancelling_ & bit(buffer)) != 0;
    sending_ = kNone;
    done_at_ = kNever;
    pending_ &= ~bit(buffer);
    cancelling_ &= ~bit(buffer);
    at(TXBTO) |= bit(buffer);
    if ((at(TXBTIE) & bit(buffer)) != 0) raise(Sent);
    if (in_spite_of_cancelling) {
      at(TXBCF) |= bit(buffer);
      if ((at(TXBCIE) & bit(buffer)) != 0) raise(Cancelled);
    }
    note_good_frame(frame);
    log_event(buffer, frame, in_spite_of_cancelling || (cccr() & kOneShot) != 0);
    free_buffers();
    if (loops_back()) accept(frame);
    transmit_next(end);
    update();
  }

  void note_good_frame(const CanFrame& frame) {
    uint32_t status = reg_(PSR) & ~7u;
    if (frame.fd()) {
      status |= bit(13);  // REDL
      if (frame.switched()) status = (status & ~0x700u) | bit(12);
    }
    reg_(PSR) = status;
  }

  void log_event(uint32_t buffer, const CanFrame& frame, bool cancelled) {
    const List buffers = tx_buffers(), events = event_list();
    const uint32_t control = load(buffers.start + buffer * buffers.words + 1);
    if ((control & bit(23)) == 0) return;
    if (events_.fill == events.count) return raise(EventLost);  // of none too
    const uint32_t element = events.start + events_.put * events.words;
    const uint32_t kind = cancelled ? 2 : 1;
    store(element, frame.id);
    store(element + 1, (control & 0xFF00'0000) | kind << 22 | frame.control | timestamp());
    events_.put = (events_.put + 1) % events.count;
    ++events_.fill;
    raise(EventNew);
    if (events_.fill == events.count) raise(EventFull);
    if (!g4_ && events_.fill == bits(at(TXEFC), 24, 6)) raise(EventWatermark);
  }

  // ── Receiving ───────────────────────────────────────────────────────

  struct Match {
    enum class To { Reject, Fifo, Buffer };
    To to = To::Reject;
    unsigned where = 0;    // the FIFO or the buffer
    bool priority = false;
    bool stored = true;    // false: only the priority is signalled
    std::optional<uint32_t> filter;
  };

  // What the global configuration does with frames that no filter matches.
  static Match unmatched(uint32_t code) {
    return code > 1 ? Match{} : Match{.to = Match::To::Fifo, .where = code, .priority = false, .stored = true, .filter = {}};
  }

  static bool id_matches(uint32_t type, uint32_t id, uint32_t first, uint32_t second) {
    switch (type) {
      case 1: return id == first || id == second;
      case 2: return (id & second) == (first & second);
      default: return id >= first && id <= second;
    }
  }

  // The first filter that takes the frame.
  Match filter(const CanFrame& frame) {
    const uint32_t global = at(GFC);
    const bool extended = frame.extended();
    if (frame.remote() && (global & bit(extended ? 0 : 1)) != 0) return {};
    const List filters = extended ? extended_filters() : standard_filters();
    const uint32_t id = frame.number();
    for (uint32_t i = 0; i < filters.count; ++i) {
      const uint32_t word = load(filters.start + i * filters.words);
      uint32_t action, type, first, second, compared = id;
      if (extended) {
        const uint32_t second_word = load(filters.start + i * filters.words + 1);
        action = bits(word, 29, 3);
        type = bits(second_word, 30, 2);
        first = word & 0x1FFF'FFFF;
        second = second_word & 0x1FFF'FFFF;
        if (type != 3) compared &= at(XIDAM);
      } else {
        action = bits(word, 27, 3);
        type = bits(word, 30, 2);
        first = bits(word, 16, 11);
        second = bits(word, 0, 11);
        if (type == 3) continue;
      }
      if (action == 0) continue;
      if (action == 7) {
        if (g4_) continue;
        const uint32_t buffer = second & 0x3F;
        const bool taken = (at(buffer < 32 ? NDAT1 : NDAT2) & bit(buffer % 32)) != 0;
        if (compared != first || taken) continue;
        return {.to = Match::To::Buffer, .where = buffer, .priority = false, .stored = true, .filter = i};
      }
      if (!id_matches(type, compared, first, second)) continue;
      if (action == 3) return {};
      const bool priority = action >= 4;
      const bool stored = action != 4;
      return {.to = Match::To::Fifo, .where = action == 2 || action == 6 ? 1u : 0u, .priority = priority, .stored = stored, .filter = i};
    }
    return unmatched(bits(global, extended ? 2 : 4, 2));
  }

  void accept(const CanFrame& frame) {
    const Match match = filter(frame);
    if (match.to == Match::To::Reject) return;
    if (match.to == Match::To::Buffer) {
      write_element(rx_buffers(), match.where, frame, match);
      at(match.where < 32 ? NDAT1 : NDAT2) |= bit(match.where % 32);
      return raise(BufferNew);
    }
    uint32_t index = 0;
    const bool kept = match.stored && store_in_fifo(match.where, frame, match, index);
    if (!match.priority) return;
    const uint32_t indicator = !match.stored ? 0 : !kept ? 1 : 2 + match.where;
    at(HPMS) = index | indicator << 6 | match.filter.value_or(0) << 8 | (frame.extended() ? bit(15) : 0);
    raise(HighPriority);
  }

  bool store_in_fifo(unsigned which, const CanFrame& frame, const Match& match, uint32_t& index) {
    const List list = rx_list(which);
    Fifo& fifo = rx_[which];
    const auto event = [&](Event of_fifo_0) { raise(static_cast<Event>(of_fifo_0 + 4 * which)); };
    if (list.count == 0) {
      warn_once(which == 0 ? RXF0C : RXF1C, "a frame is for a receive FIFO without elements: lost");
      event(Fifo0Lost);
      return false;
    }
    if (fifo.fill == list.count) {
      if (!overwrites(which)) {
        event(Fifo0Lost);
        return false;
      }
      fifo.get = (fifo.get + 1) % list.count;
      --fifo.fill;
    }
    index = fifo.put;
    write_element(list, index, frame, match);
    fifo.put = (fifo.put + 1) % list.count;
    ++fifo.fill;
    event(Fifo0New);
    if (fifo.fill == list.count) event(Fifo0Full);
    if (!g4_ && fifo.fill == bits(at(which == 0 ? RXF0C : RXF1C), 24, 7)) event(Fifo0Watermark);
    return true;
  }

  void write_element(const List& list, uint32_t index, const CanFrame& frame, const Match& match) {
    const uint32_t start = list.start + index * list.words;
    const uint32_t which = match.filter ? *match.filter << 24 : bit(31);
    store(start, frame.id);
    store(start + 1, which | frame.control | timestamp());
    const size_t held = std::min<size_t>(frame.data.size(), 4 * (list.words - 2));
    for (size_t i = 0; i < held; i += 4) {
      uint32_t word = 0;
      for (size_t b = 0; b < 4 && i + b < held; ++b) word |= uint32_t{frame.data[i + b]} << 8 * b;
      store(start + 2 + static_cast<uint32_t>(i / 4), word);
    }
  }

  // Everything up to `index` has been read.
  void acknowledge(Fifo& fifo, uint32_t size, uint32_t index, uint32_t offset) {
    const uint32_t taken = size == 0 || index >= size ? 0 : (index + size - fifo.get) % size + 1;
    if (taken == 0 || taken > fifo.fill) {
      return warn_once(offset | 1, register_name(offset) + " acknowledges an element that is not in the FIFO: ignored");
    }
    fifo.get = (index + 1) % size;
    fifo.fill -= taken;
  }

  // ── Interrupts ──────────────────────────────────────────────────────

  uint32_t flag(Event event) const { return g4_ ? (kG4Bit[event] < 0 ? 0 : bit(static_cast<unsigned>(kG4Bit[event]))) : bit(event); }
  void raise(Event event) { reg_(IR) |= flag(event); }

  // The interrupts that go to line 1.
  uint32_t second_line() const {
    if (!g4_) return reg_(ILS);
    uint32_t moved = 0;
    unsigned first = 0;
    for (size_t group = 0; group < kG4GroupEnd.size(); ++group) {
      if ((reg_(ILS) & bit(static_cast<unsigned>(group))) != 0) moved |= bits(~0u, first, kG4GroupEnd[group] - first) << first;
      first = kG4GroupEnd[group];
    }
    return moved;
  }

  void update() {
    const uint32_t active = value(IR) & reg_(IE);
    set_irq(0, (reg_(ILE) & 1) != 0 && (active & ~second_line()) != 0);
    set_irq(1, (reg_(ILE) & 2) != 0 && (active & second_line()) != 0);
    // Only a timestamp's wrap comes by itself.
    if (sending_ != kNone || (pending_ != 0 && chip_.now() < on_bus_at_)) return;
    const bool wants_wrap = (reg_(IE) & flag(TimestampWrap)) != 0 && bits(reg_(TSCC), 0, 2) == 1 && wraps() == wraps_seen_;
    const uint64_t wrap = (wraps() + 1) * 0x1'0000 * cycles_per_stamp();
    chip_.schedule(*this, wants_wrap ? stamp_clock_.at(wrap - stamp_cycles_) : kNever);
  }

  const bool g4_;
  const uint32_t ram_;
  const uint32_t ram_words_;
  const std::string divider_name_;
  Model* divider_ = nullptr;

  std::array<Fifo, 2> rx_;
  Fifo events_;
  uint32_t pending_ = 0;     // transmit buffers waiting or being sent
  uint32_t cancelling_ = 0;  // the one being sent, if firmware wants it cancelled
  uint32_t tx_get_ = 0, tx_put_ = 0, used_ = 0;  // of the transmit FIFO
  uint32_t sending_ = kNone;
  Time done_at_ = kNever;
  Time on_bus_at_ = 0;
  uint64_t stamp_cycles_ = 0;  // until stamp_clock_ started
  TickClock stamp_clock_;
  uint64_t wraps_seen_ = 0;
};

// The H7's clock calibration unit, in front of both controllers' kernel clock.
// Only its divider is used: calibrating on received frames is unsupported.
class ClockCalibration final : public Model {
 public:
  ClockCalibration(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, {{0x00, "CREL"}, {kConfig, "CCFG", 0x4}, {0x08, "CSTAT", 0x0203'FFFF}, {0x0C, "CWD"}, {0x10, "IR", 0, 3},
                           {0x14, "IE"}}) {}

 private:
  static constexpr uint32_t kConfig = 0x04;
  static constexpr uint32_t kBypass = bit(6), kReset = bit(31);

  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  void on_write(uint32_t reg, uint32_t value) override {
    if (reg != kConfig) return;
    if ((value & kReset) != 0) return reset();
    const bool calibrates = (value & kBypass) == 0 && bits(value, 8, 8) != 0;
    if (calibrates) return unsupported("clock calibration on received frames (CCFG.OCPM without BCC)");
    reg_(kConfig) = value;
  }
};

}  // namespace

std::unique_ptr<Peripheral> make_fdcan_ccu(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<ClockCalibration>(chip, spec);
}

std::unique_ptr<Peripheral> make_fdcan(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Fdcan>(chip, spec); }

}  // namespace costar::target::stm32

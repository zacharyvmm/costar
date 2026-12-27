// The Ethernet MAC with its DMA (RM0090 ch. 33) and a PHY on its MDIO bus, on a
// costar channel device of the same name.  A channel frame is an Ethernet frame
// without preamble, FCS or padding, as in costar's Zephyr driver.
//
// A frame is sent when the MAC starts to send it, and its descriptor is closed
// when its last bit (and the gap after it) is out, at 10 or 100 Mbit/s.  A frame
// that arrives is stored at once; with no descriptor free it waits in the 2 KB
// FIFO, and is counted as missed when that is full.
//
// Modelled: normal and enhanced descriptors, rings and chains, address filters,
// checksum offload, receive interrupt delay, IEEE 1588 time (coarse and fine)
// with its time stamps and alarm, magic-packet wake-up, MMC counters.  Not:
// half duplex (no collisions happen), pause frames, wake-up frame filters,
// VLAN filtering, jabber.
//
// Board: `irqs` = the interrupt (the wake-up goes to EXTI line 19).  Parameters:
//   phy          "lan8742" (default), "lan8720" or "dp83848"
//   phy_address  0
//   link_up_ms   1000: how long auto-negotiation takes
// Device `<name>-phy`, register 0: 1 pulls the cable out.
#include <algorithm>
#include <array>
#include <deque>
#include <format>
#include <optional>
#include <vector>

#include "costar/target/stm32/eth_frame.hpp"
#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  MACCR = 0x000, MACFFR = 0x004, MACHTHR = 0x008, MACHTLR = 0x00C, MACMIIAR = 0x010, MACMIIDR = 0x014, MACFCR = 0x018,
  MACVLANTR = 0x01C, MACRWUFFR = 0x028, MACPMTCSR = 0x02C, MACDBGR = 0x034, MACSR = 0x038, MACIMR = 0x03C, MACA0HR = 0x040,
  MMCCR = 0x100, MMCRIR = 0x104, MMCTIR = 0x108, MMCRIMR = 0x10C, MMCTIMR = 0x110, MMCTGFSCCR = 0x14C, MMCTGFMSCCR = 0x150,
  MMCTGFCR = 0x168, MMCRFCECR = 0x194, MMCRFAECR = 0x198, MMCRGUFCR = 0x1C4,
  PTPTSCR = 0x700, PTPSSIR = 0x704, PTPTSHR = 0x708, PTPTSLR = 0x70C, PTPTSHUR = 0x710, PTPTSLUR = 0x714, PTPTSAR = 0x718,
  PTPTTHR = 0x71C, PTPTTLR = 0x720, PTPTSSR = 0x728, PTPPPSCR = 0x72C,
  DMABMR = 0x1000, DMATPDR = 0x1004, DMARPDR = 0x1008, DMARDLAR = 0x100C, DMATDLAR = 0x1010, DMASR = 0x1014, DMAOMR = 0x1018,
  DMAIER = 0x101C, DMAMFBOCR = 0x1020, DMARSWTR = 0x1024, DMACHTDR = 0x1048, DMACHRDR = 0x104C, DMACHTBAR = 0x1050,
  DMACHRBAR = 0x1054,
};
// MACCR
constexpr uint32_t kReceive = bit(2), kTransmit = bit(3), kStripPad = bit(7), kCheckReceived = bit(10), kLoopback = bit(12),
                   kFast = bit(14), kStripCrc = bit(25);
// MACFFR
constexpr uint32_t kPromiscuous = bit(0), kHashUnicast = bit(1), kHashMulticast = bit(2), kInverse = bit(3), kAllMulticast = bit(4),
                   kNoBroadcast = bit(5), kSourceInverse = bit(8), kSourceFilter = bit(9), kHashOrPerfect = bit(10),
                   kReceiveAll = bit(31);
// MACPMTCSR
constexpr uint32_t kPowerDown = bit(0), kMagicOn = bit(1), kWakeupFrameOn = bit(2), kMagicSeen = bit(5);
// PTPTSCR
constexpr uint32_t kStampOn = bit(0), kFineUpdate = bit(1), kInitTime = bit(2), kUpdateTime = bit(3), kAlarmOn = bit(4),
                   kUpdateAddend = bit(5), kStampAll = bit(8), kDecimal = bit(9);
// DMABMR
constexpr uint32_t kSoftReset = bit(0), kEnhanced = bit(7);
// DMASR and DMAIER
constexpr uint32_t kSent = bit(0), kSendStopped = bit(1), kNothingToSend = bit(2), kSendUnderflow = bit(5), kReceived = bit(6),
                   kNoReceiveBuffer = bit(7), kReceiveStopped = bit(8), kBusError = bit(13), kAbnormal = bit(15), kNormal = bit(16);
constexpr uint32_t kNormalEvents = kSent | kNothingToSend | kReceived | bit(14);
constexpr uint32_t kAbnormalEvents = kSendStopped | bit(3) | bit(4) | kSendUnderflow | kNoReceiveBuffer | kReceiveStopped | bit(9) |
                                     bit(10) | kBusError;
// DMAOMR
constexpr uint32_t kReceiveStart = bit(1), kForwardErrors = bit(7), kSendStart = bit(13), kFlushTransmit = bit(20),
                   kStoreAndForward = bit(21), kKeepChecksumErrors = bit(26);
// Descriptors
constexpr uint32_t kOwn = bit(31);
constexpr uint32_t kTxInterrupt = bit(30), kTxLast = bit(29), kTxFirst = bit(28), kTxStamp = bit(25), kTxEndOfRing = bit(21),
                   kTxChained = bit(20), kTxStamped = bit(17), kTxHeaderError = bit(16);
constexpr uint32_t kRxFilterFailed = bit(30), kRxError = bit(15), kRxNoRoom = bit(14), kRxSourceFailed = bit(13), kRxVlan = bit(10),
                   kRxFirst = bit(9), kRxLast = bit(8), kRxStampOrHeaderError = bit(7), kRxTypeFrame = bit(5),
                   kRxExtendedOrPayloadError = bit(0);
constexpr uint32_t kRxNoInterrupt = bit(31), kRxEndOfRing = bit(15), kRxChained = bit(14);
constexpr size_t kFifoBytes = 2048;

Registers table() {
  Registers all = {
      {MACCR, "MACCR", 0x8000}, {MACFFR, "MACFFR"}, {MACHTHR, "MACHTHR"}, {MACHTLR, "MACHTLR"}, {MACMIIAR, "MACMIIAR"},
      {MACMIIDR, "MACMIIDR"}, {MACFCR, "MACFCR"}, {MACVLANTR, "MACVLANTR"}, {MACRWUFFR, "MACRWUFFR"}, {MACPMTCSR, "MACPMTCSR"},
      {MACDBGR, "MACDBGR"}, {MACSR, "MACSR"}, {MACIMR, "MACIMR"}, {MMCCR, "MMCCR"}, {MMCRIR, "MMCRIR"}, {MMCTIR, "MMCTIR"},
      {MMCRIMR, "MMCRIMR"}, {MMCTIMR, "MMCTIMR"}, {MMCTGFSCCR, "MMCTGFSCCR"}, {MMCTGFMSCCR, "MMCTGFMSCCR"},
      {MMCTGFCR, "MMCTGFCR"}, {MMCRFCECR, "MMCRFCECR"}, {MMCRFAECR, "MMCRFAECR"}, {MMCRGUFCR, "MMCRGUFCR"},
      {PTPTSCR, "PTPTSCR", 0x2000}, {PTPSSIR, "PTPSSIR"}, {PTPTSHR, "PTPTSHR"}, {PTPTSLR, "PTPTSLR"}, {PTPTSHUR, "PTPTSHUR"},
      {PTPTSLUR, "PTPTSLUR"}, {PTPTSAR, "PTPTSAR"}, {PTPTTHR, "PTPTTHR"}, {PTPTTLR, "PTPTTLR"}, {PTPTSSR, "PTPTSSR"},
      {PTPPPSCR, "PTPPPSCR"}, {DMABMR, "DMABMR", 0x0002'0101}, {DMATPDR, "DMATPDR"}, {DMARPDR, "DMARPDR"},
      {DMARDLAR, "DMARDLAR"}, {DMATDLAR, "DMATDLAR"}, {DMASR, "DMASR", 0, 0x0001'FFFF}, {DMAOMR, "DMAOMR"}, {DMAIER, "DMAIER"},
      {DMAMFBOCR, "DMAMFBOCR"}, {DMARSWTR, "DMARSWTR"}, {DMACHTDR, "DMACHTDR"}, {DMACHRDR, "DMACHRDR"},
      {DMACHTBAR, "DMACHTBAR"}, {DMACHRBAR, "DMACHRBAR"}};
  for (uint32_t n = 0; n < 4; ++n) {
    all.push_back({MACA0HR + 8 * n, std::format("MACA{}HR", n), n == 0 ? 0x8000'FFFFu : 0xFFFFu});
    all.push_back({MACA0HR + 8 * n + 4, std::format("MACA{}LR", n), 0xFFFF'FFFF});
  }
  return all;
}

// The transceiver, as software sees it over MDIO (IEEE 802.3 clause 22).
class Phy {
 public:
  Phy(const PeripheralSpec& spec)
      : model_(text_param(spec, "phy", "lan8742")),
        address_(static_cast<unsigned>(int_param(spec, "phy_address", 0))),
        negotiation_(static_cast<Time>(int_param(spec, "link_up_ms", 1000)) * 1'000'000) {
    if (model_ != "lan8742" && model_ != "lan8720" && model_ != "dp83848") {
      throw std::invalid_argument(spec.name + ": phy must be \"lan8742\", \"lan8720\" or \"dp83848\"");
    }
    write(kControl, 0x3100, 0);
  }

  unsigned address() const { return address_; }
  void plug(bool in, Time now) {
    if (plugged_ == in) return;
    plugged_ = in;
    up_at_ = now + negotiation_;
  }
  bool link(Time now) const { return plugged_ && (control_ & (kPowerDownPhy | kIsolate)) == 0 && now >= up_at_; }

  uint16_t read(unsigned reg, Time now) const {
    const bool up = link(now);
    const bool lan = model_ != "dp83848";
    switch (reg) {
      case kControl: return control_;
      case 1: return static_cast<uint16_t>(0x7809 | (up ? 0x24 : 0));
      case 2: return lan ? 0x0007 : 0x2000;
      case 3: return model_ == "lan8742" ? 0xC131 : lan ? 0xC0F1 : 0x5C90;
      case 4: return advertised_;
      case 5: return up ? 0x45E1 : 0;  // the partner: everything, and pause
      case 6: return up ? 1 : 0;
      case 16: return lan ? 0 : static_cast<uint16_t>((up ? 1 : 0) | (fast() ? 0 : 2) | (full_duplex() ? 4 : 0) | (up ? 0x10 : 0));
      case 31: {
        if (!lan) return 0;
        const unsigned speed = (fast() ? 2 : 1) | (full_duplex() ? 4 : 0);
        return static_cast<uint16_t>((up ? bit(12) : 0) | speed << 2);
      }
      default: return 0;
    }
  }

  void write(unsigned reg, uint16_t value, Time now) {
    if (reg == 4) advertised_ = value;
    if (reg != kControl) return;
    if ((value & kResetPhy) != 0) {
      value = 0x3100;
      advertised_ = 0x01E1;
    }
    const uint16_t restarts = kRestart | kPowerDownPhy | kNegotiate;
    if (((control_ ^ value) & restarts) != 0 || (value & kRestart) != 0) up_at_ = now + ((value & kNegotiate) != 0 ? negotiation_ : 0);
    control_ = value & ~kRestart;
  }

  void state(StateIo& io) { io(control_, advertised_, up_at_, plugged_); }

 private:
  static constexpr unsigned kControl = 0;
  static constexpr uint16_t kResetPhy = 0x8000, kFastPhy = 0x2000, kNegotiate = 0x1000, kPowerDownPhy = 0x0800, kIsolate = 0x0400,
                            kRestart = 0x0200, kFullDuplex = 0x0100;

  bool negotiated() const { return (control_ & kNegotiate) != 0; }
  bool fast() const { return negotiated() ? (advertised_ & 0x180) != 0 : (control_ & kFastPhy) != 0; }
  bool full_duplex() const { return negotiated() ? (advertised_ & (fast() ? 0x100 : 0x40)) != 0 : (control_ & kFullDuplex) != 0; }

  const std::string model_;
  const unsigned address_;
  const Time negotiation_;

  uint16_t control_ = 0;
  uint16_t advertised_ = 0x01E1;
  Time up_at_ = 0;
  bool plugged_ = true;
};

// What one half of the DMA is doing.
enum class Engine : uint32_t { Stopped, Fetching, Working, Suspended };

class Eth final : public Model {
 public:
  Eth(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, table()), phy_(spec) {}

  std::vector<DeviceSpec> devices() const override {
    return {{.name = name(), .kind = DeviceKind::Channel}, {.name = name() + "-phy", .kind = DeviceKind::Registers}};
  }

  void input(std::string_view, uint32_t reg, uint32_t value) override {
    if (reg == 0) phy_.plug(value == 0, chip_.now());
  }

  void receive(std::string_view, Frame frame) override {
    if (!phy_.link(chip_.now())) return;
    if (clock_hz() == 0 || !receive_clocked()) return;
    accept(std::move(frame));
    update();
  }

 private:
  struct Descriptor {
    uint32_t address = 0;
    std::array<uint32_t, 4> words{};
  };

  void connect() override { exti_ = part<Exti>("exti"); }

  void on_reset() override {
    frame_.clear();
    sending_ = {};
    first_control_ = 0;
    sent_at_ = delayed_interrupt_at_ = mdio_done_at_ = alarm_at_ = kNever;
    transmit_ = receive_ = Engine::Stopped;
    fifo_.clear();
    seconds_ = subseconds_ = 0;
    addend_ = 0;
    clock_ = {.start = chip_.now(), .hz = clock_hz()};
  }

  void on_state(StateIo& io) override {
    io(frame_, sending_, first_control_, sent_at_, delayed_interrupt_at_, mdio_done_at_, alarm_at_, transmit_, receive_,
       seconds_, subseconds_, addend_, clock_);
    uint64_t waiting = fifo_.size();
    io(waiting);
    if (io.restoring()) fifo_.assign(waiting, {});
    for (Frame& frame : fifo_) io(frame);
    phy_.state(io);
  }

  void on_clock() override {
    set_clock_base();
    find_alarm();
    reschedule();
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case PTPTSHR: return static_cast<uint32_t>(time_now().first);
      case PTPTSLR: return time_now().second;
      case DMASR: return dma_status();
      case MACSR: return reg_(MACSR) | ((reg_(PTPTSSR) & bit(1)) != 0 ? bit(9) : 0);
      case DMABMR: return reg_(DMABMR) & ~kSoftReset;
      default: return reg_(reg);
    }
  }

  uint32_t dma_status() const {
    static constexpr std::array<uint32_t, 4> kReceiving{0, 1, 3, 4}, kSending{0, 1, 3, 6};  // by Engine
    return reg_(DMASR) | kReceiving[static_cast<size_t>(receive_)] << 17 | kSending[static_cast<size_t>(transmit_)] << 20 |
           ((reg_(MACSR) & bit(3)) != 0 ? bit(28) : 0) | ((reg_(PTPTSSR) & bit(1)) != 0 ? bit(29) : 0);
  }

  std::optional<Time> steady_until(uint32_t reg) const override {
    const bool polled = reg == DMABMR || reg == DMASR || reg == DMAOMR || reg == MACMIIAR || reg == MACMIIDR;
    return polled ? std::optional(kNever) : std::nullopt;
  }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = value(reg);
    if (reg == MACPMTCSR) {
      reg_(MACPMTCSR) &= ~(kMagicSeen | bit(6));
      reg_(MACSR) &= ~bit(3);
      update();
    } else if (reg == PTPTSSR) {
      reg_(PTPTSSR) = 0;
      update();
    } else if (reg == DMAMFBOCR || (reg >= MMCTGFSCCR && reg <= MMCRGUFCR && (reg_(MMCCR) & bit(2)) != 0)) {
      reg_(reg) = 0;
    }
    return result;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case MACCR: reg_(MACCR) = value & 0x02CE'FEFC; break;
      case MACFCR:
        if ((value & bit(0)) != 0) return unsupported("sending pause frames (MACFCR.FCB)");
        reg_(MACFCR) = value;
        break;
      case MACMIIAR: start_mdio(value); break;
      case MACPMTCSR:
        if ((value & kWakeupFrameOn) != 0) return unsupported("wake-up frame filters (MACPMTCSR.WFE)");
        reg_(MACPMTCSR) = (reg_(MACPMTCSR) & kMagicSeen) | (value & (kPowerDown | kMagicOn | bit(9)));
        break;
      case MMCCR:
        if ((value & bit(0)) != 0) {
          for (const uint32_t counter : {MMCTGFSCCR, MMCTGFMSCCR, MMCTGFCR, MMCRFCECR, MMCRFAECR, MMCRGUFCR}) reg_(counter) = 0;
        }
        reg_(MMCCR) = value & 0x3E;
        break;
      case PTPTSCR: write_time_control(value); break;
      case DMABMR:
        if ((value & kSoftReset) != 0) return software_reset();
        reg_(DMABMR) = value;
        break;
      case DMATPDR:
        if (transmit_ == Engine::Suspended) transmit_ = Engine::Fetching;
        transmit_next();
        break;
      case DMARPDR: store_waiting(); break;
      case DMASR: reg_(DMASR) &= ~(value & 0x0001'E7FF); break;
      case DMAOMR: write_operation_mode(value); break;
      case DMARDLAR: reg_(reg) = reg_(DMACHRDR) = value & ~3u; break;
      case DMATDLAR: reg_(reg) = reg_(DMACHTDR) = value & ~3u; break;
      case PTPTTHR: case PTPTTLR: reg_(reg) = value; find_alarm(); break;
      case MACDBGR: case MACSR: case MMCRIR: case MMCTIR: case MMCTGFSCCR: case MMCTGFMSCCR: case MMCTGFCR: case MMCRFCECR:
      case MMCRFAECR: case MMCRGUFCR: case PTPTSHR: case PTPTSLR: case PTPTSSR: case DMAMFBOCR: case DMACHTDR: case DMACHRDR:
      case DMACHTBAR: case DMACHRBAR:
        return warn_once(reg | 1, register_name(reg) + " is written, but it is read-only");
      default: reg_(reg) = value;
    }
    if (reg == MACCR) transmit_next();
    reschedule();
    update();
  }

  // DMABMR.SR resets the MAC, but not the PHY, which has a reset of its own.
  void software_reset() {
    if (rcc() != nullptr && !(transmit_clocked() && receive_clocked())) {
      warn_once(DMABMR | 1, "a software reset needs the clocks of the PHY, and ETHMACTXEN or ETHMACRXEN is off");
    }
    reset();
  }

  void write_operation_mode(uint32_t value) {
    const uint32_t before = reg_(DMAOMR);
    reg_(DMAOMR) = value & ~kFlushTransmit;
    if (((value ^ before) & kReceiveStart) != 0) {
      const bool starts = (value & kReceiveStart) != 0;
      receive_ = starts ? Engine::Working : Engine::Stopped;
      if (starts) store_waiting(); else raise(kReceiveStopped);
    }
    if (((value ^ before) & kSendStart) != 0) {
      const bool starts = (value & kSendStart) != 0;
      transmit_ = starts ? Engine::Fetching : Engine::Stopped;
      if (starts) transmit_next(); else raise(kSendStopped);
    }
  }

  bool gate_open(unsigned n) const { return rcc() == nullptr || (rcc()->peek(0x30, 4).value_or(~0u) & bit(n)) != 0; }
  bool transmit_clocked() const { return gate_open(26); }
  bool receive_clocked() const { return gate_open(27); }

  // ── MDIO ────────────────────────────────────────────────────────────

  void start_mdio(uint32_t value) {
    if ((reg_(MACMIIAR) & 1) != 0) return warn_once(MACMIIAR | 1, "MDIO is started while it is busy: ignored");
    reg_(MACMIIAR) = value & 0xFFDF;
    if ((value & 1) == 0) return;
    static constexpr std::array<unsigned, 8> kDividers{42, 62, 16, 26, 102, 42, 42, 42};
    const uint64_t rate = std::max<uint64_t>(clock_hz() / kDividers[bits(value, 2, 3)], 1);
    if (rate > 2'500'000) warn_once(MACMIIAR | 2, std::format("MDC runs at {} Hz: at most 2.5 MHz is allowed", rate));
    mdio_done_at_ = chip_.now() + ticks_to_ns(64, rate);
  }

  void finish_mdio() {
    mdio_done_at_ = kNever;
    const uint32_t request = reg_(MACMIIAR);
    const unsigned reg = bits(request, 6, 5);
    const bool there = bits(request, 11, 5) == phy_.address();
    if ((request & 2) == 0) {
      reg_(MACMIIDR) = there ? phy_.read(reg, chip_.now()) : 0xFFFF;  // nobody pulls MDIO low
    } else if (there) {
      phy_.write(reg, static_cast<uint16_t>(reg_(MACMIIDR)), chip_.now());
    }
    reg_(MACMIIAR) &= ~1u;
  }

  // ── Descriptors ─────────────────────────────────────────────────────

  bool enhanced() const { return (reg_(DMABMR) & kEnhanced) != 0; }

  std::optional<uint32_t> load(uint32_t address) {
    std::array<uint8_t, 4> bytes{};
    if (!chip_.dma_read(address, bytes)) return bus_error(address), std::nullopt;
    return uint32_t{bytes[0]} | uint32_t{bytes[1]} << 8 | uint32_t{bytes[2]} << 16 | uint32_t{bytes[3]} << 24;
  }
  bool store(uint32_t address, uint32_t value) {
    const std::array<uint8_t, 4> bytes{static_cast<uint8_t>(value), static_cast<uint8_t>(value >> 8),
                                       static_cast<uint8_t>(value >> 16), static_cast<uint8_t>(value >> 24)};
    return chip_.dma_write(address, bytes) || (bus_error(address), false);
  }
  void bus_error(uint32_t address) {
    warn_once(DMASR | 1, std::format("the DMA met an address where nothing answers (0x{:08x})", address));
    raise(kBusError);
  }

  std::optional<Descriptor> fetch(uint32_t address) {
    Descriptor descriptor{.address = address};
    for (uint32_t i = 0; i < 4; ++i) {
      const auto word = load(address + 4 * i);
      if (!word) return std::nullopt;
      descriptor.words[i] = *word;
    }
    return descriptor;
  }

  // The descriptor after this one, on a ring or a chain.
  uint32_t after(const Descriptor& descriptor, uint32_t list, bool end_of_ring, bool chained) const {
    if (end_of_ring) return list;
    if (chained) return descriptor.words[3];
    return descriptor.address + (enhanced() ? 32 : 16) + 4 * bits(reg_(DMABMR), 2, 5);
  }

  void write_stamp(const Descriptor& descriptor) {
    const auto [seconds, subseconds] = time_now();
    const uint32_t at = descriptor.address + (enhanced() ? 24 : 8);
    store(at, subseconds);
    store(at + 4, static_cast<uint32_t>(seconds));
  }

  // ── Sending ─────────────────────────────────────────────────────────

  void transmit_next() {
    const bool able = (reg_(MACCR) & kTransmit) != 0 && (reg_(MACPMTCSR) & kPowerDown) == 0;
    while (transmit_ == Engine::Fetching && sent_at_ == kNever && able) {
      const auto descriptor = fetch(reg_(DMACHTDR));
      if (!descriptor) { transmit_ = Engine::Stopped; return; }
      const uint32_t control = descriptor->words[0];
      if ((control & kOwn) == 0) {
        transmit_ = Engine::Suspended;
        return raise(frame_.empty() ? kNothingToSend : kNothingToSend | kSendUnderflow);
      }
      if ((control & kTxFirst) != 0) {
        frame_.clear();
        first_control_ = control;
      }
      const uint32_t sizes = descriptor->words[1];
      const bool chained = (control & kTxChained) != 0;
      if (!gather(descriptor->words[2], bits(sizes, 0, 13)) || (!chained && !gather(descriptor->words[3], bits(sizes, 16, 13)))) {
        transmit_ = Engine::Stopped;
        return;
      }
      reg_(DMACHTDR) = after(*descriptor, reg_(DMATDLAR), (control & kTxEndOfRing) != 0, chained);
      if ((control & kTxLast) != 0) {
        send_frame(*descriptor);
      } else {
        store(descriptor->address, control & ~kOwn);
      }
    }
  }

  bool gather(uint32_t address, uint32_t size) {
    if (size == 0) return true;
    const size_t at = frame_.size();
    reg_(DMACHTBAR) = address;
    frame_.resize(at + size);
    return chip_.dma_read(address, std::span(frame_).subspan(at)) || (bus_error(address), false);
  }

  void send_frame(const Descriptor& last) {
    sending_ = last;
    const uint64_t on_wire = 8 + std::max<uint64_t>(frame_.size() + 4, 64) + 12;
    const uint64_t rate = (reg_(MACCR) & kFast) != 0 ? 100'000'000 : 10'000'000;
    sent_at_ = chip_.now() + ticks_to_ns(8 * on_wire, rate);
    transmit_ = Engine::Working;
    reschedule();
    offload_checksums();

    if ((reg_(MACCR) & kLoopback) != 0) return accept(frame_);
    if (!transmit_clocked()) return warn_once(MACCR | 1, "a frame is sent with ETHMACTXEN off: it is lost");
    if (phy_.link(chip_.now())) chip_.send(name(), frame_);
  }

  void offload_checksums() {
    const unsigned mode = bits(first_control_, 22, 2);
    if (mode == 0) return;
    if ((reg_(DMAOMR) & kStoreAndForward) == 0) {
      warn_once(DMAOMR | 1, "checksums are only inserted in store-and-forward mode (DMAOMR.TSF)");
      return;
    }
    const auto ip = find_ip(frame_);
    if (!ip) return;
    insert_header_checksum(frame_, *ip);
    if (mode >= 2) insert_payload_checksum(frame_, *ip, mode == 3);
  }

  void finish_frame() {
    sent_at_ = kNever;
    const uint32_t control = sending_.words[0];
    const bool stamped = (first_control_ & kTxStamp) != 0 && (reg_(PTPTSCR) & kStampOn) != 0;
    if (stamped) write_stamp(sending_);
    store(sending_.address, (control & ~(kOwn | 0x0001'FFFF)) | (stamped ? kTxStamped : 0));
    frame_.clear();
    count(MMCTGFCR);
    if (transmit_ == Engine::Working) transmit_ = Engine::Fetching;
    if ((control & kTxInterrupt) != 0) raise(kSent);
    transmit_next();
  }

  // ── Receiving ───────────────────────────────────────────────────────

  uint64_t address(uint32_t n) const { return uint64_t{reg_(MACA0HR + 8 * n) & 0xFFFF} << 32 | reg_(MACA0HR + 8 * n + 4); }

  // Whether one of the address registers holds the address at `at`.
  bool matches(const Frame& frame, size_t at, bool source) const {
    uint64_t wanted = 0;
    for (size_t i = 0; i < 6; ++i) wanted |= uint64_t{frame[at + i]} << 8 * i;
    if (!source && wanted == address(0)) return true;
    for (uint32_t n = 1; n < 4; ++n) {
      const uint32_t high = reg_(MACA0HR + 8 * n);
      if ((high & bit(31)) == 0 || ((high & bit(30)) != 0) != source) continue;
      uint64_t ignored = 0;
      for (unsigned byte = 0; byte < 6; ++byte) {
        if ((high & bit(24 + byte)) != 0) ignored |= uint64_t{0xFF} << 8 * byte;
      }
      if (((wanted ^ address(n)) & ~ignored) == 0) return true;
    }
    return false;
  }

  bool in_hash_table(const Frame& frame) const {
    // The upper 6 bits of the address's CRC, in bit-reversed order.
    const uint32_t crc = ethernet_crc(std::span(frame).first(6));
    unsigned index = 0;
    for (unsigned i = 0; i < 6; ++i) index |= (~crc >> i & 1) << (5 - i);
    return (reg_(index < 32 ? MACHTLR : MACHTHR) >> index % 32 & 1) != 0;
  }

  bool destination_passes(const Frame& frame) const {
    const uint32_t filter = reg_(MACFFR);
    if ((filter & kPromiscuous) != 0) return true;
    const bool group = (frame[0] & 1) != 0;
    if (std::all_of(frame.begin(), frame.begin() + 6, [](uint8_t byte) { return byte == 0xFF; })) return (filter & kNoBroadcast) == 0;
    if (group && (filter & kAllMulticast) != 0) return true;
    const bool by_hash = (filter & (group ? kHashMulticast : kHashUnicast)) != 0;
    bool passes = by_hash ? in_hash_table(frame) : matches(frame, 0, false);
    if (by_hash && (filter & kHashOrPerfect) != 0) passes |= matches(frame, 0, false);
    return passes != ((filter & kInverse) != 0);
  }

  bool source_passes(const Frame& frame) const {
    const uint32_t filter = reg_(MACFFR);
    if ((filter & kSourceFilter) == 0) return true;
    return matches(frame, 6, true) != ((filter & kSourceInverse) != 0);
  }

  void accept(Frame frame) {
    if ((reg_(MACCR) & kReceive) == 0) return;
    if (frame.size() < 14) return warn_once(MACCR | 2, "a frame too short for Ethernet arrives: ignored");
    if (frame.size() < 60) frame.resize(60, 0);  // as its sender had to
    if ((reg_(MACPMTCSR) & kPowerDown) != 0) return look_for_magic(frame);
    if (!(destination_passes(frame) && source_passes(frame)) && (reg_(MACFFR) & kReceiveAll) == 0) return;
    if ((frame[0] & 1) == 0) count(MMCRGUFCR);
    if (!fifo_.empty() || !store_frame(frame)) keep_waiting(std::move(frame));
    // A suspended receiver looks at the next descriptor again when a frame comes.
    store_waiting();
  }

  void keep_waiting(Frame frame) {
    size_t bytes = frame.size();
    for (const Frame& waiting : fifo_) bytes += waiting.size();
    if (bytes <= kFifoBytes) return fifo_.push_back(std::move(frame));
    if (receive_ == Engine::Stopped) return;
    if ((reg_(DMAMFBOCR) & 0xFFFF) == 0xFFFF) reg_(DMAMFBOCR) |= bit(16);
    reg_(DMAMFBOCR) = (reg_(DMAMFBOCR) & ~0xFFFFu) | ((reg_(DMAMFBOCR) + 1) & 0xFFFF);
  }

  void store_waiting() {
    while (!fifo_.empty() && store_frame(fifo_.front())) fifo_.pop_front();
  }

  // False if there is no descriptor for it: it has to wait.
  bool store_frame(const Frame& frame) {
    if (receive_ == Engine::Stopped) return false;
    std::vector<uint8_t> bytes = frame;
    const uint32_t type = uint32_t{frame[12]} << 8 | frame[13];
    const bool strips = type >= 0x600 ? (reg_(MACCR) & kStripCrc) != 0 : (reg_(MACCR) & kStripPad) != 0;
    if (!strips) {
      const uint32_t crc = ethernet_crc(frame);
      for (unsigned i = 0; i < 4; ++i) bytes.push_back(static_cast<uint8_t>(crc >> 8 * i));
    }

    const auto ip = (reg_(MACCR) & kCheckReceived) != 0 ? find_ip(frame) : std::nullopt;
    const bool header_bad = ip && !header_checksum_good(frame, *ip);
    const bool payload_bad = ip && !payload_checksum_good(frame, *ip);
    constexpr uint32_t kKeeps = kForwardErrors | kKeepChecksumErrors;
    if ((header_bad || payload_bad) && (reg_(DMAOMR) & kKeeps) == 0) return true;  // dropped

    uint32_t status = static_cast<uint32_t>(bytes.size()) << 16 | kRxFirst | (type >= 0x600 ? kRxTypeFrame : 0);
    if (!destination_passes(frame)) status |= kRxFilterFailed;
    if (!source_passes(frame)) status |= kRxSourceFailed;
    if (type == 0x8100) status |= kRxVlan;
    if (header_bad || payload_bad) status |= kRxError;
    if (!enhanced()) status |= (header_bad ? kRxStampOrHeaderError : 0) | (payload_bad ? kRxExtendedOrPayloadError : 0);

    size_t at = 0;
    while (true) {
      const auto descriptor = fetch(reg_(DMACHRDR));
      if (!descriptor) return receive_ = Engine::Stopped, true;
      const uint32_t control = descriptor->words[1];
      if ((descriptor->words[0] & kOwn) == 0) {
        receive_ = Engine::Suspended;
        raise(kNoReceiveBuffer);
        if (at == 0) return false;
        // The frame lost its end: the last descriptor it got says so.
        store(last_received_, (status & ~kRxFirst) | kRxLast | kRxNoRoom | kRxError);
        return true;
      }
      receive_ = Engine::Working;
      const bool chained = (control & kRxChained) != 0;
      at += scatter(bytes, at, descriptor->words[2], bits(control, 0, 13));
      if (!chained) at += scatter(bytes, at, descriptor->words[3], bits(control, 16, 13));
      reg_(DMACHRDR) = after(*descriptor, reg_(DMARDLAR), (control & kRxEndOfRing) != 0, chained);
      last_received_ = descriptor->address;
      if (at >= bytes.size()) {
        finish_reception(*descriptor, status | kRxLast, ip, header_bad, payload_bad);
        return true;
      }
      store(descriptor->address, status);
      status &= ~kRxFirst;
    }
  }

  size_t scatter(const std::vector<uint8_t>& bytes, size_t at, uint32_t address, uint32_t size) {
    const size_t part = std::min<size_t>(size, bytes.size() - at);
    if (part == 0) return 0;
    reg_(DMACHRBAR) = address;
    if (!chip_.dma_write(address, std::span(bytes).subspan(at, part))) bus_error(address);
    return part;
  }

  void finish_reception(const Descriptor& last, uint32_t status, const std::optional<IpPacket>& ip, bool header_bad,
                        bool payload_bad) {
    if (enhanced()) {
      uint32_t extended = 0;
      if (ip) {
        const unsigned type = ip->fragment ? 0 : ip->protocol == 17 ? 1 : ip->protocol == 6 ? 2 : ip->protocol == 1 || ip->protocol == 58 ? 3 : 0;
        extended = type | (header_bad ? bit(3) : 0) | (payload_bad ? bit(4) : 0) | (type == 0 ? bit(5) : 0) | (ip->v6 ? bit(7) : bit(6));
      }
      store(last.address + 16, extended);
      if (extended != 0) status |= kRxExtendedOrPayloadError;
    }
    // Without TSSARFE only PTP event messages are stamped.
    const bool stamped = (reg_(PTPTSCR) & kStampOn) != 0 && ((reg_(PTPTSCR) & kStampAll) != 0 || is_ptp_event());
    if (stamped) {
      write_stamp(last);
      if (enhanced()) status |= kRxStampOrHeaderError;
    }
    store(last.address, status);
    if ((last.words[1] & kRxNoInterrupt) == 0) {
      raise(kReceived);
    } else if (reg_(DMARSWTR) != 0 && clock_hz() != 0) {
      delayed_interrupt_at_ = chip_.now() + ticks_to_ns(256 * uint64_t{reg_(DMARSWTR) & 0xFF}, clock_hz());
      reschedule();
    }
  }

  bool is_ptp_event() {
    warn_once(PTPTSCR | 1, "received frames are only stamped with PTPTSCR.TSSARFE: costar does not look for PTP messages");
    return false;
  }

  // Six times 0xFF, then this station's address 16 times, anywhere.
  void look_for_magic(const Frame& frame) {
    if ((reg_(MACPMTCSR) & kMagicOn) == 0) return;
    std::vector<uint8_t> magic(6, 0xFF);
    for (int i = 0; i < 16; ++i) {
      for (unsigned byte = 0; byte < 6; ++byte) magic.push_back(static_cast<uint8_t>(address(0) >> 8 * byte));
    }
    if (std::search(frame.begin(), frame.end(), magic.begin(), magic.end()) == frame.end()) return;
    reg_(MACPMTCSR) = (reg_(MACPMTCSR) & ~kPowerDown) | kMagicSeen;
    reg_(MACSR) |= bit(3);
    if (exti_ != nullptr) {
      exti_->set_line(19, true);
      exti_->set_line(19, false);
    }
  }

  void count(uint32_t counter) {
    if ((reg_(MMCCR) & bit(3)) == 0) ++reg_(counter);  // not frozen
  }

  // ── IEEE 1588 time ──────────────────────────────────────────────────

  uint32_t rollover() const { return (reg_(PTPTSCR) & kDecimal) != 0 ? 1'000'000'000 : 0x8000'0000; }

  // How often the subseconds were incremented since the time was last set:
  // each HCLK cycle, or each overflow of the addend's accumulator.
  uint64_t increments() const {
    const uint64_t ticks = clock_.ticks(chip_.now());
    if ((reg_(PTPTSCR) & kFineUpdate) == 0) return ticks;
    return (ticks >> 32) * addend_ + ((ticks & 0xFFFF'FFFF) * addend_ >> 32);
  }

  std::pair<uint64_t, uint32_t> time_now() const {
    if ((reg_(PTPTSCR) & kStampOn) == 0) return {seconds_, static_cast<uint32_t>(subseconds_)};
    const uint64_t subseconds = subseconds_ + increments() * (reg_(PTPSSIR) & 0xFF);
    return {seconds_ + subseconds / rollover(), static_cast<uint32_t>(subseconds % rollover())};
  }

  // Count from now, before something changes the pace.
  void set_clock_base() {
    const auto [seconds, subseconds] = time_now();
    seconds_ = seconds;
    subseconds_ = subseconds;
    clock_ = {.start = chip_.now(), .hz = clock_hz()};
  }

  void write_time_control(uint32_t value) {
    set_clock_base();
    if ((value & kUpdateAddend) != 0) addend_ = reg_(PTPTSAR);
    if ((value & kInitTime) != 0) {
      seconds_ = reg_(PTPTSHUR);
      subseconds_ = reg_(PTPTSLUR) & 0x7FFF'FFFF;
    }
    reg_(PTPTSCR) = value & 0x0007'FF1B & ~kUpdateTime;
    if ((value & kUpdateTime) != 0) {
      const uint64_t part = reg_(PTPTSLUR) & 0x7FFF'FFFF;
      if ((reg_(PTPTSLUR) & bit(31)) == 0) {
        seconds_ += reg_(PTPTSHUR);
        subseconds_ += part;
      } else {
        const bool borrows = subseconds_ < part;
        seconds_ -= reg_(PTPTSHUR) + (borrows ? 1 : 0);
        subseconds_ += (borrows ? rollover() : 0) - part;
      }
    }
    find_alarm();
  }

  void find_alarm() {
    alarm_at_ = kNever;
    if ((reg_(PTPTSCR) & (kStampOn | kAlarmOn)) != (kStampOn | kAlarmOn) || clock_hz() == 0) return;
    const auto [seconds, subseconds] = time_now();
    const uint64_t wanted = reg_(PTPTTHR), wanted_part = reg_(PTPTTLR) & 0x7FFF'FFFF;
    if (seconds > wanted || (seconds == wanted && subseconds >= wanted_part)) {
      alarm_at_ = chip_.now();
      return;
    }
    // Look again when it is due at the current pace, or a second ahead of
    // that: rounding can't make it late by more than an increment.
    const bool fine = (reg_(PTPTSCR) & kFineUpdate) != 0;
    const uint64_t step = reg_(PTPSSIR) & 0xFF;
    if (step == 0 || (fine && addend_ == 0)) return;
    const uint64_t left = std::min<uint64_t>(wanted - seconds, 2) * rollover() + wanted_part - subseconds;
    const uint64_t needed = std::min<uint64_t>((left + step - 1) / step, 0xFFFF'FFFF);
    const uint64_t ticks = fine ? std::max<uint64_t>((needed << 32) / addend_, 1) : needed;
    alarm_at_ = chip_.now() + ticks_to_ns(ticks, clock_hz());
  }

  void check_alarm() {
    const auto [seconds, subseconds] = time_now();
    const uint64_t wanted = reg_(PTPTTHR), wanted_part = reg_(PTPTTLR) & 0x7FFF'FFFF;
    if (seconds < wanted || (seconds == wanted && subseconds < wanted_part)) return find_alarm();
    alarm_at_ = kNever;
    reg_(PTPTSCR) &= ~kAlarmOn;
    reg_(PTPTSSR) |= bit(1);
  }

  // ── Time and interrupts ─────────────────────────────────────────────

  void reschedule() { chip_.schedule(*this, std::min({sent_at_, delayed_interrupt_at_, mdio_done_at_, alarm_at_})); }

  void on_time() override {
    const Time now = chip_.now();
    if (mdio_done_at_ <= now) finish_mdio();
    if (sent_at_ <= now) finish_frame();
    if (delayed_interrupt_at_ <= now) {
      delayed_interrupt_at_ = kNever;
      raise(kReceived);
    }
    if (alarm_at_ <= now) check_alarm();
    reschedule();
    update();
  }

  void raise(uint32_t events) {
    reg_(DMASR) |= events;
    const uint32_t enabled = events & reg_(DMAIER);
    if ((enabled & kNormalEvents) != 0) reg_(DMASR) |= kNormal;
    if ((enabled & kAbnormalEvents) != 0) reg_(DMASR) |= kAbnormal;
  }

  void update() {
    const bool dma = (reg_(DMASR) & reg_(DMAIER) & (kNormal | kAbnormal)) != 0;
    const bool mac = (value(MACSR) & ~reg_(MACIMR) & (bit(3) | bit(9))) != 0;
    set_irq(0, dma || mac);
  }

  Phy phy_;
  Exti* exti_ = nullptr;

  Frame frame_;                 // being gathered or sent
  Descriptor sending_;          // its last descriptor
  uint32_t first_control_ = 0;  // word 0 of its first
  Time sent_at_ = kNever;
  Time delayed_interrupt_at_ = kNever;
  Time mdio_done_at_ = kNever;
  Time alarm_at_ = kNever;
  Engine transmit_ = Engine::Stopped;
  Engine receive_ = Engine::Stopped;
  std::deque<Frame> fifo_;      // received, waiting for descriptors
  uint32_t last_received_ = 0;  // the descriptor used last, within store_frame()

  uint64_t seconds_ = 0;        // the 1588 time at clock_.start
  uint64_t subseconds_ = 0;
  uint32_t addend_ = 0;
  TickClock clock_;
};

}  // namespace

std::unique_ptr<Peripheral> make_eth(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Eth>(chip, spec); }

}  // namespace costar::target::stm32

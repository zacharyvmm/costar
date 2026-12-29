// The Ethernet MAC of the H7 with its DMA (RM0433 ch. 58) and a PHY on its MDIO
// bus, on a costar channel device of the same name.  A channel frame is an Ethernet
// frame without preamble, FCS or padding, as in costar's Zephyr driver.
//
// A frame is sent when the MAC starts to send it, and its descriptor is closed
// when its last bit (and the gap after it) is out, at 10 or 100 Mbit/s.  A frame
// that arrives is stored at once; with no descriptor free it waits in the 2 KB
// FIFO, and is lost when that is full.
//
// Modelled: descriptor rings with their tail pointers, address filters, checksum
// offload, source address insertion, IEEE 1588 time (coarse and fine) with time stamps of sent and received
// frames, magic-packet wake-up, MMC counters.  Unsupported: half duplex, pause and
// ARP frames that the MAC sends by itself, segmentation offload, VLAN tag
// insertion, filters for VLANs and ports, wake-up frame filters, and
// the outputs and inputs of the 1588 clock.
//
// Board: `irqs` = the interrupt (the wake-up goes to EXTI line 86).  Parameters:
//   phy, phy_address, link_up_ms   eth_phy.hpp
// Device `<name>-phy`, register 0: 1 pulls the cable out.
#include <algorithm>
#include <array>
#include <deque>
#include <format>
#include <optional>
#include <vector>

#include "costar/target/stm32/eth_frame.hpp"
#include "costar/target/stm32/eth_phy.hpp"
#include "costar/target/stm32/exti.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

enum : uint32_t {
  MACCR = 0x000, MACECR = 0x004, MACPFR = 0x008, MACWTR = 0x00C, MACHT0R = 0x010, MACHT1R = 0x014, MACVTR = 0x050, MACVHTR = 0x058,
  MACVIR = 0x060, MACIVIR = 0x064, MACTFCR = 0x070, MACRFCR = 0x090, MACISR = 0x0B0, MACIER = 0x0B4, MACRXTXSR = 0x0B8,
  MACPCSR = 0x0C0, MACRWKPFR = 0x0C4, MACLCSR = 0x0D0, MACLTCR = 0x0D4, MACLETR = 0x0D8, MAC1USTCR = 0x0DC, MACVR = 0x110,
  MACDR = 0x114, MACHWF0R = 0x11C, MACHWF1R = 0x120, MACHWF2R = 0x124, MACMDIOAR = 0x200, MACMDIODR = 0x204, MACARPAR = 0x210,
  MACA0HR = 0x300, MMCCR = 0x700, MMCRIR = 0x704, MMCTIR = 0x708, MMCRIMR = 0x70C, MMCTIMR = 0x710, MMCTSCGPR = 0x74C,
  MMCTMCGPR = 0x750, MMCTPCGR = 0x768, MMCRCRCEPR = 0x794, MMCRAEPR = 0x798, MMCRUPGR = 0x7C4, MACL3L4C0R = 0x900, MACTSCR = 0xB00,
  MACSSIR = 0xB04, MACSTSR = 0xB08, MACSTNR = 0xB0C, MACSTSUR = 0xB10, MACSTNUR = 0xB14, MACTSAR = 0xB18, MACTSSR = 0xB20,
  MACTTSSNR = 0xB30, MACTTSSSR = 0xB34, MACACR = 0xB40, MACTSIACR = 0xB50, MACTSEACR = 0xB54, MACTSICNR = 0xB58, MACTSECNR = 0xB5C,
  MACPPSCR = 0xB70, MACPPSTTSR = 0xB80, MACPPSTTNR = 0xB84, MACPPSIR = 0xB88, MACPPSWR = 0xB8C, MACPOCR = 0xBC0, MTLOMR = 0xC00,
  MTLISR = 0xC20, MTLTQOMR = 0xD00, MTLTQUR = 0xD04, MTLTQDR = 0xD08, MTLQICSR = 0xD2C, MTLRQOMR = 0xD30, MTLRQMPOCR = 0xD34,
  MTLRQDR = 0xD38, DMAMR = 0x1000, DMASBMR = 0x1004, DMAISR = 0x1008, DMADSR = 0x100C, DMACCR = 0x1100, DMACTCR = 0x1104,
  DMACRCR = 0x1108, DMACTDLAR = 0x1114, DMACRDLAR = 0x111C, DMACTDTPR = 0x1120, DMACRDTPR = 0x1128, DMACTDRLR = 0x112C,
  DMACRDRLR = 0x1130, DMACIER = 0x1134, DMACRIWTR = 0x1138, DMACSFCSR = 0x113C, DMACCATDR = 0x1144, DMACCARDR = 0x114C,
  DMACCATBR = 0x1154, DMACCARBR = 0x115C, DMACSR = 0x1160, DMACMFCR = 0x116C,
};
// MACCR
constexpr uint32_t kReceive = bit(0), kTransmit = bit(1), kLoopback = bit(12), kFullDuplex = bit(13), kFast = bit(14),
                   kStripPad = bit(20), kStripCrc = bit(21), kCheckReceived = bit(27), kAnswersArp = bit(31);
// MACPFR
constexpr uint32_t kPromiscuous = bit(0), kHashUnicast = bit(1), kHashMulticast = bit(2), kInverse = bit(3), kAllMulticast = bit(4),
                   kNoBroadcast = bit(5), kSourceInverse = bit(8), kSourceFilter = bit(9), kHashOrPerfect = bit(10),
                   kVlanFilter = bit(16), kLayer4Filter = bit(20) | bit(21), kReceiveAll = bit(31);
// MACISR
constexpr uint32_t kWokenUp = bit(4), kStampEvent = bit(12);
// MACPCSR
constexpr uint32_t kPowerDown = bit(0), kMagicOn = bit(1), kWakeupFrameOn = bit(2), kMagicSeen = bit(5);
// MACTSCR
constexpr uint32_t kStampOn = bit(0), kFineUpdate = bit(1), kInitTime = bit(2), kUpdateTime = bit(3), kUpdateAddend = bit(5),
                   kStampAll = bit(8), kDecimal = bit(9), kStampMessages = bits(~0u, 0, 6) << 10;
constexpr uint32_t kTransmitStamp = bit(15);  // MACTSSR
// MTLTQOMR, MTLRQOMR
constexpr uint32_t kFlushTransmit = bit(0), kForwardErrors = bit(4), kKeepChecksumErrors = bit(6);
constexpr uint32_t kSoftReset = bit(0);  // DMAMR
constexpr uint32_t kStart = bit(0), kSegmentation = bit(12);  // DMACTCR, DMACRCR
// DMACSR, and DMACIER's enables
constexpr uint32_t kSent = bit(0), kSendStopped = bit(1), kNothingToSend = bit(2), kReceived = bit(6), kNoReceiveBuffer = bit(7),
                   kReceiveStopped = bit(8), kBusError = bit(12), kContextError = bit(13), kAbnormal = bit(14), kNormal = bit(15);
constexpr uint32_t kNormalEvents = kSent | kNothingToSend | kReceived | bit(11);
constexpr uint32_t kAbnormalEvents = kSendStopped | kNoReceiveBuffer | kReceiveStopped | bit(9) | bit(10) | kBusError | kContextError;

// Word 3 of a descriptor
constexpr uint32_t kOwn = bit(31), kContext = bit(30), kFirst = bit(29), kLast = bit(28);
constexpr uint32_t kRxInterrupt = bit(30), kRxSecondBuffer = bit(25), kRxFirstBuffer = bit(24), kTxSegmentation = bit(18),
                   kTxStamped = bit(17), kRxStatus1 = bit(26), kRxStatus2 = bit(27), kRxNoRoom = bit(21), kRxError = bit(15);
// Word 2 of a descriptor to send
constexpr uint32_t kTxInterrupt = bit(31), kTxStamp = bit(30);

constexpr size_t kFifoBytes = 2048;
constexpr uint32_t kDescriptorBytes = 16;

Registers table() {
  Registers all = {
      {MACCR, "MACCR"}, {MACECR, "MACECR"}, {MACPFR, "MACPFR"}, {MACWTR, "MACWTR"}, {MACHT0R, "MACHT0R"}, {MACHT1R, "MACHT1R"},
      {MACVTR, "MACVTR"}, {MACVHTR, "MACVHTR"}, {MACVIR, "MACVIR"}, {MACIVIR, "MACIVIR"}, {MACTFCR, "MACQTxFCR"},
      {MACRFCR, "MACRxFCR"}, {MACISR, "MACISR"}, {MACIER, "MACIER"}, {MACRXTXSR, "MACRxTxSR"}, {MACPCSR, "MACPCSR"},
      {MACRWKPFR, "MACRWKPFR"}, {MACLCSR, "MACLCSR"}, {MACLTCR, "MACLTCR", 0x03E8'0000}, {MACLETR, "MACLETR"},
      {MAC1USTCR, "MAC1USTCR"}, {MACVR, "MACVR", 0x3041}, {MACDR, "MACDR"}, {MACHWF0R, "MACHWF0R", 0x0A0D'73F7},
      {MACHWF1R, "MACHWF1R", 0x1184'1904}, {MACHWF2R, "MACHWF2R", 0x4100'0000}, {MACMDIOAR, "MACMDIOAR"},
      {MACMDIODR, "MACMDIODR"}, {MACARPAR, "MACARPAR"}, {MMCCR, "MMC_CONTROL"}, {MMCRIR, "MMC_RX_INTERRUPT"},
      {MMCTIR, "MMC_TX_INTERRUPT"}, {MMCRIMR, "MMC_RX_INTERRUPT_MASK"}, {MMCTIMR, "MMC_TX_INTERRUPT_MASK"},
      {MMCTSCGPR, "TX_SINGLE_COLLISION_GOOD_PACKETS"}, {MMCTMCGPR, "TX_MULTIPLE_COLLISION_GOOD_PACKETS"},
      {MMCTPCGR, "TX_PACKET_COUNT_GOOD"}, {MMCRCRCEPR, "RX_CRC_ERROR_PACKETS"}, {MMCRAEPR, "RX_ALIGNMENT_ERROR_PACKETS"},
      {MMCRUPGR, "RX_UNICAST_PACKETS_GOOD"}, {0x7EC, "TX_LPI_USEC_CNTR"}, {0x7F0, "TX_LPI_TRAN_CNTR"},
      {0x7F4, "RX_LPI_USEC_CNTR"}, {0x7F8, "RX_LPI_TRAN_CNTR"}, {MACTSCR, "MACTSCR", 0x200}, {MACSSIR, "MACSSIR"},
      {MACSTSR, "MACSTSR"}, {MACSTNR, "MACSTNR"}, {MACSTSUR, "MACSTSUR"}, {MACSTNUR, "MACSTNUR"}, {MACTSAR, "MACTSAR"},
      {MACTSSR, "MACTSSR"}, {MACTTSSNR, "MACTxTSSNR"}, {MACTTSSSR, "MACTxTSSSR"}, {MACACR, "MACACR"}, {0xB48, "MACATSNR"},
      {0xB4C, "MACATSSR"}, {MACTSIACR, "MACTSIACR"}, {MACTSEACR, "MACTSEACR"}, {MACTSICNR, "MACTSICNR"}, {MACTSECNR, "MACTSECNR"},
      {MACPPSCR, "MACPPSCR"}, {MACPPSTTSR, "MACPPSTTSR"}, {MACPPSTTNR, "MACPPSTTNR"}, {MACPPSIR, "MACPPSIR"},
      {MACPPSWR, "MACPPSWR"}, {MACPOCR, "MACPOCR"}, {0xBC4, "MACSPI0R"}, {0xBC8, "MACSPI1R"}, {0xBCC, "MACSPI2R"},
      {0xBD0, "MACLMIR"}, {MTLOMR, "MTLOMR"}, {MTLISR, "MTLISR"}, {MTLTQOMR, "MTLTxQOMR", 0x7'0008}, {MTLTQUR, "MTLTxQUR"},
      {MTLTQDR, "MTLTxQDR"}, {MTLQICSR, "MTLQICSR"}, {MTLRQOMR, "MTLRxQOMR", 0x70'0000}, {MTLRQMPOCR, "MTLRxQMPOCR"},
      {MTLRQDR, "MTLRxQDR"}, {DMAMR, "DMAMR"}, {DMASBMR, "DMASBMR", 0x0101'0000}, {DMAISR, "DMAISR"}, {DMADSR, "DMADSR"},
      {DMACCR, "DMACCR"}, {DMACTCR, "DMACTxCR"}, {DMACRCR, "DMACRxCR"}, {DMACTDLAR, "DMACTxDLAR"}, {DMACRDLAR, "DMACRxDLAR"},
      {DMACTDTPR, "DMACTxDTPR"}, {DMACRDTPR, "DMACRxDTPR"}, {DMACTDRLR, "DMACTxRLR"}, {DMACRDRLR, "DMACRxRLR"},
      {DMACIER, "DMACIER"}, {DMACRIWTR, "DMACRxIWTR"}, {DMACSFCSR, "DMACSFCSR"}, {DMACCATDR, "DMACCATxDR"},
      {DMACCARDR, "DMACCARxDR"}, {DMACCATBR, "DMACCATxBR"}, {DMACCARBR, "DMACCARxBR"}, {DMACSR, "DMACSR", 0, 0xFFFF},
      {DMACMFCR, "DMACMFCR"}};
  for (uint32_t n = 0; n < 4; ++n) {
    all.push_back({MACA0HR + 8 * n, std::format("MACA{}HR", n), n == 0 ? 0x8000'FFFFu : 0xFFFFu});
    all.push_back({MACA0HR + 8 * n + 4, std::format("MACA{}LR", n), 0xFFFF'FFFF});
  }
  for (uint32_t n = 0; n < 2; ++n) {
    all.push_back({MACL3L4C0R + 0x30 * n, std::format("MACL3L4C{}R", n)});
    all.push_back({MACL3L4C0R + 0x30 * n + 4, std::format("MACL4A{}R", n)});
    for (uint32_t i = 0; i < 4; ++i) all.push_back({MACL3L4C0R + 0x30 * n + 0x10 + 4 * i, std::format("MACL3A{}{}R", i, n)});
  }
  return all;
}

// What one half of the DMA is doing.
enum class Engine : uint32_t { Stopped, Running, Suspended };

class EthV2 final : public Model {
 public:
  EthV2(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, table()), phy_(spec) {}

  std::vector<DeviceSpec> devices() const override {
    return {{.name = name(), .kind = DeviceKind::Channel}, {.name = name() + "-phy", .kind = DeviceKind::Registers}};
  }

  void input(std::string_view, uint32_t reg, uint32_t value) override {
    if (reg == 0) phy_.plug(value == 0, chip_.now());
  }

  void receive(std::string_view, Frame frame) override {
    if (!phy_.link(chip_.now()) || !works()) return;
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
    first_words_ = {};
    sent_at_ = delayed_interrupt_at_ = mdio_done_at_ = kNever;
    transmit_ = receive_ = Engine::Stopped;
    tail_moved_ = false;
    fifo_.clear();
    seconds_ = subseconds_ = 0;
    addend_ = 0;
    clock_ = {.start = chip_.now(), .hz = clock_hz()};
  }

  void on_state(StateIo& io) override {
    io(frame_, sending_.address, sending_.words, first_words_, sent_at_, delayed_interrupt_at_, mdio_done_at_, transmit_, receive_,
       tail_moved_, seconds_, subseconds_, addend_, clock_);
    const size_t waiting = io.count(fifo_.size());
    if (io.restoring()) fifo_.assign(waiting, {});
    for (Frame& frame : fifo_) io(frame);
    phy_.state(io);
  }

  void on_clock() override {
    set_clock_base();
    reschedule();
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case MACSTSR: return static_cast<uint32_t>(time_now().first);
      case MACSTNR: return time_now().second;
      case MACISR: return reg_(MACISR) | ((reg_(MACTSSR) & kTransmitStamp) != 0 ? kStampEvent : 0);
      case DMADSR: {
        static constexpr std::array<uint32_t, 3> kReceiving{0, 3, 4}, kSending{0, 1, 6};  // by Engine
        return kReceiving[static_cast<size_t>(receive_)] << 8 | kSending[static_cast<size_t>(transmit_)] << 12;
      }
      case DMAISR: return (dma_interrupt() ? 1 : 0) | (mac_interrupt() ? bit(17) : 0);
      default: return reg_(reg);
    }
  }

  std::optional<Time> steady_until(uint32_t reg) const override {
    const bool polled = reg == DMAMR || reg == DMACSR || reg == DMADSR || reg == MACMDIOAR || reg == MACMDIODR || reg == MACISR ||
                        reg == MTLTQOMR;
    return polled ? std::optional(kNever) : std::nullopt;
  }

  uint32_t on_read(uint32_t reg) override {
    const uint32_t result = value(reg);
    const bool counter = reg >= MMCTSCGPR && reg <= MMCRUPGR;
    if (reg == MACPCSR) {
      reg_(MACPCSR) &= ~(kMagicSeen | bit(6));
      reg_(MACISR) &= ~kWokenUp;
      update();
    } else if (reg == MACTTSSSR) {
      reg_(MACTSSR) &= ~kTransmitStamp;
      update();
    } else if (reg == DMACMFCR || (counter && (reg_(MMCCR) & bit(2)) != 0)) {
      reg_(reg) = 0;
    }
    return result;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case MACCR:
        if ((value & kAnswersArp) != 0) return unsupported("answering ARP requests (MACCR.ARP)");
        reg_(MACCR) = value;
        break;
      case MACPFR:
        if ((value & (kVlanFilter | kLayer4Filter)) != 0) return unsupported("filters for VLANs, IP addresses and ports (MACPFR)");
        reg_(MACPFR) = value;
        break;
      case MACTFCR:
        if ((value & bit(0)) != 0) return unsupported("sending pause frames (MACQTxFCR.FCB)");
        reg_(MACTFCR) = value;
        break;
      case MACMDIOAR: start_mdio(value); break;
      case MACPCSR:
        if ((value & kWakeupFrameOn) != 0) return unsupported("wake-up frame filters (MACPCSR.RWKPKTEN)");
        reg_(MACPCSR) = (reg_(MACPCSR) & kMagicSeen) | (value & (kPowerDown | kMagicOn | bit(9)));
        break;
      case MACLCSR:
        if (value != 0) return unsupported("low-power idle (MACLCSR)");
        break;
      case MMCCR:
        if ((value & bit(0)) != 0) {
          for (const uint32_t counter : {MMCTSCGPR, MMCTMCGPR, MMCTPCGR, MMCRCRCEPR, MMCRAEPR, MMCRUPGR}) reg_(counter) = 0;
        }
        reg_(MMCCR) = value & 0x13E;
        break;
      case MACTSCR: write_time_control(value); break;
      case MACACR:
        if ((value & 0xF0) != 0) return unsupported("time stamps of pins (MACACR)");
        break;
      case MACPPSCR:
        if ((value & 0xF) != 0) return unsupported("the pulse-per-second output (MACPPSCR)");
        reg_(MACPPSCR) = value;
        break;
      case MTLTQOMR: reg_(MTLTQOMR) = value & ~kFlushTransmit; break;
      case DMAMR:
        if ((value & kSoftReset) != 0) return software_reset();
        reg_(DMAMR) = value;
        break;
      case DMACTCR: write_transmit_control(value); break;
      case DMACRCR: write_receive_control(value); break;
      case DMACTDLAR: case DMACRDLAR:
        reg_(reg) = value & ~3u;
        reg_(reg == DMACTDLAR ? DMACCATDR : DMACCARDR) = value & ~3u;
        break;
      case DMACTDTPR:
        reg_(DMACTDTPR) = value & ~3u;
        if (transmit_ == Engine::Suspended) transmit_ = Engine::Running;
        tail_moved_ = true;
        transmit_next();
        break;
      case DMACRDTPR:
        reg_(DMACRDTPR) = value & ~3u;
        if (receive_ == Engine::Suspended) receive_ = Engine::Running;
        store_waiting();
        break;
      case DMACSR: reg_(DMACSR) &= ~(value & 0xFFFF); break;
      case DMACTDRLR: case DMACRDRLR: reg_(reg) = value & 0x3FF; break;
      case MACVR: case MACDR: case MACHWF0R: case MACHWF1R: case MACHWF2R: case MACISR: case MACRXTXSR: case MMCRIR: case MMCTIR:
      case MMCTSCGPR: case MMCTMCGPR: case MMCTPCGR: case MMCRCRCEPR: case MMCRAEPR: case MMCRUPGR: case MACSTSR: case MACSTNR:
      case MACTSSR: case MACTTSSNR: case MACTTSSSR: case MTLISR: case MTLTQUR: case MTLTQDR: case MTLRQMPOCR: case MTLRQDR:
      case DMAISR: case DMADSR: case DMACCATDR: case DMACCARDR: case DMACCATBR: case DMACCARBR: case DMACMFCR:
        return warn_once(reg | 1, register_name(reg) + " is written, but it is read-only");
      default: reg_(reg) = value;
    }
    if (reg == MACCR) transmit_next();
    reschedule();
    update();
  }

  // DMAMR.SWR resets the MAC, but not the PHY, which has a reset of its own.
  void software_reset() { reset(); }

  void write_transmit_control(uint32_t value) {
    if ((value & kSegmentation) != 0) return unsupported("segmentation offload (DMACTxCR.TSE)");
    const bool was_on = (reg_(DMACTCR) & kStart) != 0, on = (value & kStart) != 0;
    reg_(DMACTCR) = value;
    if (on == was_on) return;
    transmit_ = on ? Engine::Running : Engine::Stopped;
    if (on) transmit_next(); else raise(kSendStopped);
  }

  void write_receive_control(uint32_t value) {
    const bool was_on = (reg_(DMACRCR) & kStart) != 0, on = (value & kStart) != 0;
    reg_(DMACRCR) = value & ~bit(31);
    if (on == was_on) return;
    receive_ = on ? Engine::Running : Engine::Stopped;
    if (on) store_waiting(); else raise(kReceiveStopped);
  }

  // ── MDIO ────────────────────────────────────────────────────────────

  void start_mdio(uint32_t value) {
    if ((reg_(MACMDIOAR) & 1) != 0) return warn_once(MACMDIOAR | 1, "MDIO is started while it is busy: ignored");
    if ((value & 1) != 0 && ((value & bit(1)) != 0 || bits(value, 2, 2) == 2)) {
      return unsupported("clause 45 access to the PHY (MACMDIOAR.C45E)");
    }
    reg_(MACMDIOAR) = value;
    if ((value & 1) == 0) return;
    static constexpr std::array<unsigned, 16> kDividers{42, 62, 16, 26, 102, 124, 42, 42, 4, 6, 8, 10, 12, 14, 16, 18};
    const uint64_t rate = std::max<uint64_t>(clock_hz() / kDividers[bits(value, 8, 4)], 1);
    if (rate > 2'500'000) warn_once(MACMDIOAR | 2, std::format("MDC runs at {} Hz: at most 2.5 MHz is allowed", rate));
    mdio_done_at_ = time_add(chip_.now(), ticks_to_ns(64, rate));
  }

  void finish_mdio() {
    mdio_done_at_ = kNever;
    const uint32_t request = reg_(MACMDIOAR);
    const unsigned reg = bits(request, 16, 5);
    const bool there = bits(request, 21, 5) == phy_.address();
    if (bits(request, 2, 2) == 3) {
      reg_(MACMDIODR) = there ? phy_.read(reg, chip_.now()) : 0xFFFF;  // nobody pulls MDIO low
    } else if (there) {
      phy_.write(reg, static_cast<uint16_t>(reg_(MACMDIODR)), chip_.now());
    }
    reg_(MACMDIOAR) &= ~1u;
  }

  // ── Descriptors ─────────────────────────────────────────────────────

  std::optional<uint32_t> load(uint32_t address) {
    std::array<uint8_t, 4> bytes{};
    if (!bus_read(address, bytes)) return bus_error(address), std::nullopt;
    return uint32_t{bytes[0]} | uint32_t{bytes[1]} << 8 | uint32_t{bytes[2]} << 16 | uint32_t{bytes[3]} << 24;
  }
  bool store(uint32_t address, uint32_t value) {
    const std::array<uint8_t, 4> bytes{static_cast<uint8_t>(value), static_cast<uint8_t>(value >> 8),
                                       static_cast<uint8_t>(value >> 16), static_cast<uint8_t>(value >> 24)};
    return bus_write(address, bytes) || (bus_error(address), false);
  }
  void bus_error(uint32_t address) {
    warn_once(DMACSR | 1, std::format("the DMA met an address where nothing answers (0x{:08x})", address));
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

  // The descriptor after this one on its ring.
  uint32_t after(uint32_t address, uint32_t list, uint32_t last) const {
    const uint32_t stride = kDescriptorBytes + 4 * bits(reg_(DMACCR), 18, 3);
    return address >= reg_(list) + stride * reg_(last) ? reg_(list) : address + stride;
  }
  uint32_t after_receive(uint32_t address) const { return after(address, DMACRDLAR, DMACRDRLR); }

  // ── Sending ─────────────────────────────────────────────────────────

  // Descriptors up to the tail pointer are the DMA's.  A tail pointer that is where
  // the DMA is stands for a whole ring of them if it was just written.
  void transmit_next() {
    const bool able = (reg_(MACCR) & kTransmit) != 0 && (reg_(MACPCSR) & kPowerDown) == 0;
    while (transmit_ == Engine::Running && sent_at_ == kNever && able) {
      if (reg_(DMACCATDR) == reg_(DMACTDTPR) && !tail_moved_) return suspend_transmit();
      tail_moved_ = false;
      const auto descriptor = fetch(reg_(DMACCATDR));
      if (!descriptor) { transmit_ = Engine::Stopped; return; }
      const uint32_t control = descriptor->words[3];
      if ((control & kOwn) == 0) return suspend_transmit();
      reg_(DMACCATDR) = after(descriptor->address, DMACTDLAR, DMACTDRLR);
      if ((control & kContext) != 0) {  // the maximum segment size, or a VLAN tag to insert
        store(descriptor->address + 12, control & ~kOwn);
        continue;
      }
      if ((control & kFirst) != 0) {
        if ((control & kTxSegmentation) != 0) return unsupported("segmentation offload (TDES3.TSE)");
        frame_.clear();
        first_words_ = descriptor->words;
      }
      const uint32_t sizes = descriptor->words[2];
      if (bits(sizes, 14, 2) != 0) return unsupported("inserting or replacing VLAN tags (TDES2.VTIR)");
      if (!gather(descriptor->words[0], bits(sizes, 0, 14)) || !gather(descriptor->words[1], bits(sizes, 16, 14))) {
        transmit_ = Engine::Stopped;
        return;
      }
      if ((control & kLast) != 0) send_frame(*descriptor); else store(descriptor->address + 12, control & ~kOwn);
    }
  }

  void suspend_transmit() {
    transmit_ = Engine::Suspended;
    raise(kNothingToSend);
  }

  bool gather(uint32_t address, uint32_t size) {
    if (size == 0) return true;
    const size_t at = frame_.size();
    reg_(DMACCATBR) = address;
    frame_.resize(at + size);
    return bus_read(address, std::span(frame_).subspan(at)) || (bus_error(address), false);
  }

  void send_frame(const Descriptor& last) {
    sending_ = last;
    put_source_address();
    const uint64_t on_wire = 8 + std::max<uint64_t>(frame_.size() + 4, 64) + 12;
    const uint64_t rate = (reg_(MACCR) & kFast) != 0 ? 100'000'000 : 10'000'000;
    sent_at_ = time_add(chip_.now(), ticks_to_ns(8 * on_wire, rate));
    reschedule();
    offload_checksums();
    if ((reg_(MACCR) & kLoopback) != 0) return accept(frame_);
    if ((reg_(MACCR) & kFullDuplex) == 0) warn_once(MACCR | 3, "half duplex (MACCR.DM): no collisions happen here");
    if (phy_.link(chip_.now())) chip_.send(name(), frame_);
  }

  // MACCR.SARC says it for every frame, or else a frame's first descriptor for
  // that one (TDES3.SAIC, whose two codes are one lower).
  void put_source_address() {
    const uint32_t for_all = bits(reg_(MACCR), 28, 3), for_this = bits(first_words_[3], 23, 3);
    const bool all = (for_all & 2) != 0;
    const bool inserts = all ? (for_all & 3) == 2 : (for_this & 3) == 1;
    const bool replaces = all ? (for_all & 3) == 3 : (for_this & 3) == 2;
    if (!inserts && !replaces) return;
    if (frame_.size() < (inserts ? 6 : 12)) return;
    if (inserts) frame_.insert(frame_.begin() + 6, 6, 0);
    const uint64_t source = address(((all ? for_all : for_this) & 4) != 0 ? 1 : 0);
    for (unsigned byte = 0; byte < 6; ++byte) frame_[6 + byte] = static_cast<uint8_t>(source >> 8 * byte);
  }

  void offload_checksums() {
    const unsigned mode = bits(first_words_[3], 16, 2);
    const auto ip = mode != 0 ? find_ip(frame_) : std::nullopt;
    if (!ip) return;
    insert_header_checksum(frame_, *ip);
    if (mode >= 2) insert_payload_checksum(frame_, *ip, mode == 3);
  }

  void finish_frame() {
    sent_at_ = kNever;
    const bool stamped = (first_words_[2] & kTxStamp) != 0 && (reg_(MACTSCR) & kStampOn) != 0;
    if (stamped) {
      const auto [seconds, subseconds] = time_now();
      store(sending_.address, subseconds);
      store(sending_.address + 4, static_cast<uint32_t>(seconds));
      reg_(MACTTSSNR) = subseconds;
      reg_(MACTTSSSR) = static_cast<uint32_t>(seconds);
      reg_(MACTSSR) |= kTransmitStamp;
    }
    store(sending_.address + 12, (sending_.words[3] & (kFirst | kLast)) | (stamped ? kTxStamped : 0));
    frame_.clear();
    count(MMCTPCGR);
    if ((sending_.words[2] & kTxInterrupt) != 0) raise(kSent);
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
    return (reg_(index < 32 ? MACHT0R : MACHT1R) >> index % 32 & 1) != 0;
  }

  bool destination_passes(const Frame& frame) const {
    const uint32_t filter = reg_(MACPFR);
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
    const uint32_t filter = reg_(MACPFR);
    return (filter & kSourceFilter) == 0 || matches(frame, 6, true) != ((filter & kSourceInverse) != 0);
  }

  void accept(Frame frame) {
    if ((reg_(MACCR) & kReceive) == 0) return;
    if (frame.size() < 14) return warn_once(MACCR | 2, "a frame too short for Ethernet arrives: ignored");
    if (frame.size() < 60) frame.resize(60, 0);  // as its sender had to
    if ((reg_(MACPCSR) & kPowerDown) != 0) return look_for_magic(frame);
    if (!(destination_passes(frame) && source_passes(frame)) && (reg_(MACPFR) & kReceiveAll) == 0) return;
    if ((frame[0] & 1) == 0) count(MMCRUPGR);
    size_t bytes = frame.size();
    for (const Frame& waiting : fifo_) bytes += waiting.size();
    if (bytes > kFifoBytes) {
      reg_(MTLRQMPOCR) = (reg_(MTLRQMPOCR) & ~0x7FFu) | std::min(bits(reg_(MTLRQMPOCR), 0, 11) + 1, 0x7FFu);
      return;
    }
    fifo_.push_back(std::move(frame));
    store_waiting();
  }

  void store_waiting() {
    while (!fifo_.empty() && store_frame(fifo_.front())) fifo_.pop_front();
  }

  // The next descriptor that software has given to the DMA.
  std::optional<Descriptor> next_receive_descriptor() {
    if (reg_(DMACCARDR) == reg_(DMACRDTPR)) return std::nullopt;
    const auto descriptor = fetch(reg_(DMACCARDR));
    if (!descriptor || (descriptor->words[3] & kOwn) == 0) return std::nullopt;
    return descriptor;
  }

  // False if there are no descriptors for all of it: it has to wait.
  bool store_frame(const Frame& frame) {
    if (receive_ != Engine::Running) return false;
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
    if ((header_bad || payload_bad) && (reg_(MTLRQOMR) & (kForwardErrors | kKeepChecksumErrors)) == 0) return true;  // dropped

    size_t at = 0;
    uint32_t position = kFirst;
    while (true) {
      const auto descriptor = next_receive_descriptor();
      if (!descriptor) {
        receive_ = Engine::Suspended;
        raise(kNoReceiveBuffer);
        if (at == 0) return false;
        // The frame lost its end: the last descriptor it got says so.
        store(last_received_ + 12, kLast | kRxError | kRxNoRoom | static_cast<uint32_t>(at));
        return true;
      }
      const uint32_t control = descriptor->words[3];
      const uint32_t size = bits(reg_(DMACRCR), 1, 14) & ~3u;
      if ((control & kRxFirstBuffer) != 0) at += scatter(bytes, at, descriptor->words[0], size);
      if ((control & kRxSecondBuffer) != 0) at += scatter(bytes, at, descriptor->words[2], size);
      reg_(DMACCARDR) = after_receive(descriptor->address);
      last_received_ = descriptor->address;
      if (at < bytes.size()) {
        store(descriptor->address + 12, position | static_cast<uint32_t>(at));
        position = 0;
        continue;
      }
      const uint32_t length_type = type == 0x8100 ? 4 : type >= 0x600 ? 1 : 0;
      const bool stamped = stamps();
      store(descriptor->address + 4, checksum_status(ip, header_bad, payload_bad) | (stamped ? bit(14) : 0));
      store(descriptor->address + 8, (destination_passes(frame) ? 0 : bit(17)) | (source_passes(frame) ? 0 : bit(16)));
      store(descriptor->address + 12, position | kLast | kRxStatus1 | kRxStatus2 | length_type << 16 |
                                          (header_bad || payload_bad ? kRxError : 0) | static_cast<uint32_t>(bytes.size()));
      if (stamped) write_stamp();
      signal_reception((control & kRxInterrupt) != 0);
      return true;
    }
  }

  static uint32_t checksum_status(const std::optional<IpPacket>& ip, bool header_bad, bool payload_bad) {
    if (!ip) return 0;
    const unsigned type = ip->fragment ? 0 : ip->protocol == 17 ? 1 : ip->protocol == 6 ? 2 : ip->protocol == 1 || ip->protocol == 58 ? 3 : 0;
    return type | (header_bad ? bit(3) : 0) | (ip->v6 ? bit(5) : bit(4)) | (type == 0 ? bit(6) : 0) | (payload_bad ? bit(7) : 0);
  }

  size_t scatter(const std::vector<uint8_t>& bytes, size_t at, uint32_t address, uint32_t size) {
    const size_t part = std::min<size_t>(size, bytes.size() - at);
    if (part == 0) return 0;
    reg_(DMACCARBR) = address;
    if (!bus_write(address, std::span(bytes).subspan(at, part))) bus_error(address);
    return part;
  }

  void signal_reception(bool at_once) {
    if (at_once) return raise(kReceived);
    const uint32_t wait = reg_(DMACRIWTR) & 0xFF;
    if (wait == 0 || clock_hz() == 0) return;
    delayed_interrupt_at_ = time_add(chip_.now(), ticks_to_ns(256 * uint64_t{wait}, clock_hz()));
    reschedule();
  }

  // Six times 0xFF, then this station's address 16 times, anywhere.
  void look_for_magic(const Frame& frame) {
    if ((reg_(MACPCSR) & kMagicOn) == 0) return;
    std::vector<uint8_t> magic(6, 0xFF);
    for (int i = 0; i < 16; ++i) {
      for (unsigned byte = 0; byte < 6; ++byte) magic.push_back(static_cast<uint8_t>(address(0) >> 8 * byte));
    }
    if (std::search(frame.begin(), frame.end(), magic.begin(), magic.end()) == frame.end()) return;
    reg_(MACPCSR) = (reg_(MACPCSR) & ~kPowerDown) | kMagicSeen;
    reg_(MACISR) |= kWokenUp;
    if (exti_ != nullptr) {
      exti_->set_line(86, true);
      exti_->set_line(86, false);
    }
  }

  void count(uint32_t counter) {
    if ((reg_(MMCCR) & bit(3)) == 0) ++reg_(counter);  // not frozen
  }

  // ── IEEE 1588 time ──────────────────────────────────────────────────

  bool stamps() {
    if ((reg_(MACTSCR) & kStampOn) == 0) return false;
    if ((reg_(MACTSCR) & kStampAll) != 0) return true;
    if ((reg_(MACTSCR) & kStampMessages) != 0) {
      warn_once(MACTSCR | 1, "received frames are only stamped with MACTSCR.TSENALL: costar does not look for PTP messages");
    }
    return false;
  }

  // A received frame's time is in a descriptor of its own, after it.
  void write_stamp() {
    const auto descriptor = next_receive_descriptor();
    if (!descriptor) return;
    const auto [seconds, subseconds] = time_now();
    store(descriptor->address, subseconds);
    store(descriptor->address + 4, static_cast<uint32_t>(seconds));
    store(descriptor->address + 12, kContext);
    reg_(DMACCARDR) = after_receive(descriptor->address);
  }

  uint32_t rollover() const { return (reg_(MACTSCR) & kDecimal) != 0 ? 1'000'000'000 : 0x8000'0000; }

  // How often the subseconds were incremented since the time was last set:
  // each HCLK cycle, or each overflow of the addend's accumulator.
  uint64_t increments() const {
    const uint64_t ticks = clock_.ticks(chip_.now());
    if ((reg_(MACTSCR) & kFineUpdate) == 0) return ticks;
    return (ticks >> 32) * addend_ + ((ticks & 0xFFFF'FFFF) * addend_ >> 32);
  }

  std::pair<uint64_t, uint32_t> time_now() const {
    if ((reg_(MACTSCR) & kStampOn) == 0) return {seconds_, static_cast<uint32_t>(subseconds_)};
    const uint64_t subseconds = subseconds_ + increments() * bits(reg_(MACSSIR), 16, 8);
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
    const uint64_t part = reg_(MACSTNUR) & 0x7FFF'FFFF;
    if ((value & kUpdateAddend) != 0) addend_ = reg_(MACTSAR);
    if ((value & kInitTime) != 0) {
      seconds_ = reg_(MACSTSUR);
      subseconds_ = part;
    }
    reg_(MACTSCR) = value & ~(kUpdateAddend | kInitTime | kUpdateTime);
    if ((value & kUpdateTime) == 0) return;
    if ((reg_(MACSTNUR) & bit(31)) == 0) {
      seconds_ += reg_(MACSTSUR);
      subseconds_ += part;
      return;
    }
    // To subtract, software writes the complements: 2^32 - seconds, and rollover - subseconds.
    const uint32_t less_seconds = 0u - reg_(MACSTSUR);
    const uint64_t less_part = part == 0 ? 0 : rollover() - part;
    const bool borrows = subseconds_ < less_part;
    seconds_ -= less_seconds + (borrows ? 1 : 0);
    subseconds_ += (borrows ? rollover() : 0) - less_part;
  }

  // ── Time and interrupts ─────────────────────────────────────────────

  std::vector<Time*> deadlines() override { return {&sent_at_, &delayed_interrupt_at_, &mdio_done_at_}; }
  void deadlines_moved() override { reschedule(); }

  void reschedule() { chip_.schedule(*this, std::min({sent_at_, delayed_interrupt_at_, mdio_done_at_})); }

  void on_time() override {
    const Time now = chip_.now();
    if (mdio_done_at_ <= now) finish_mdio();
    if (sent_at_ <= now) finish_frame();
    if (delayed_interrupt_at_ <= now) {
      delayed_interrupt_at_ = kNever;
      raise(kReceived);
    }
    reschedule();
    update();
  }

  void raise(uint32_t events) {
    reg_(DMACSR) |= events;
    const uint32_t enabled = events & reg_(DMACIER);
    if ((enabled & kNormalEvents) != 0) reg_(DMACSR) |= kNormal;
    if ((enabled & kAbnormalEvents) != 0) reg_(DMACSR) |= kAbnormal;
  }

  bool dma_interrupt() const { return (reg_(DMACSR) & reg_(DMACIER) & (kNormal | kAbnormal)) != 0; }
  bool mac_interrupt() const { return (value(MACISR) & reg_(MACIER) & (kWokenUp | kStampEvent)) != 0; }
  void update() { set_irq(0, dma_interrupt() || mac_interrupt()); }

  Phy phy_;
  Exti* exti_ = nullptr;

  Frame frame_;                              // being gathered or sent
  Descriptor sending_;                       // its last descriptor
  std::array<uint32_t, 4> first_words_{};    // its first one
  Time sent_at_ = kNever;
  Time delayed_interrupt_at_ = kNever;
  Time mdio_done_at_ = kNever;
  Engine transmit_ = Engine::Stopped;
  Engine receive_ = Engine::Stopped;
  bool tail_moved_ = false;                  // it was written since the DMA last looked at it
  std::deque<Frame> fifo_;                   // received, waiting for descriptors
  uint32_t last_received_ = 0;               // the descriptor used last, within store_frame()

  uint64_t seconds_ = 0, subseconds_ = 0;    // when the clock was last set
  uint64_t addend_ = 0;
  TickClock clock_;
};

}  // namespace

std::unique_ptr<Peripheral> make_eth_v2(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<EthV2>(chip, spec); }

}  // namespace costar::target::stm32

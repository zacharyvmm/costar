// RADIO: Bluetooth LE (1M, 2M, coded), IEEE 802.15.4 and Nordic's own packets, on
// a costar channel device of the same name that carries the transmissions of
// include/costar_radio.h.  Without a [[radio]] around it, nobody hears it.
//
// A packet is read from RAM and sent when START is given, though its bits then
// take their time on the air.  A receiver decides at the end of a packet's
// address whether it receives it: it must have listened since the preamble, on
// the same frequency, in the same mode, for that address, and nothing else may
// have been too strong beside it.  What disturbs the packet later spoils its CRC.
//
// The delays between events and the air are those that Zephyr's controller takes
// off again (its radio_nrf52840.h), so packets start where the specifications
// want them.
//
// A transmission is known here only after the medium's latency, 16 us: energy
// detection, CCA and RSSI don't see younger ones, and what starts in a packet's
// last microseconds doesn't disturb it.
//
// Parameters:
//   coded      whether it has the coded PHY (false)
//   ieee802154 whether it has IEEE 802.15.4 (false)
//   rxidle_tx_ramp_ns fast 802.15.4 TXEN to TXREADY from RXIDLE (40100)
#include <algorithm>
#include <array>
#include <format>
#include <utility>

#include "costar/radio.hpp"
#include "costar/target/nrf/clock.hpp"
#include "costar/target/nrf/crypto.hpp"
#include "costar/target/nrf/types.hpp"

namespace costar::target::nrf {

namespace {

enum : uint32_t {
  TXEN = 0x000, RXEN = 0x004, START = 0x008, STOP = 0x00C, DISABLE = 0x010, RSSISTART = 0x014, RSSISTOP = 0x018,
  BCSTART = 0x01C, BCSTOP = 0x020, EDSTART = 0x024, EDSTOP = 0x028, CCASTART = 0x02C, CCASTOP = 0x030,
  READY = 0x100, ADDRESS = 0x104, PAYLOAD = 0x108, END = 0x10C, DISABLED = 0x110, DEVMATCH = 0x114, DEVMISS = 0x118,
  RSSIEND = 0x11C, BCMATCH = 0x128, CRCOK = 0x130, CRCERROR = 0x134, FRAMESTART = 0x138, EDEND = 0x13C, EDSTOPPED = 0x140,
  CCAIDLE = 0x144, CCABUSY = 0x148, CCASTOPPED = 0x14C, RATEBOOST = 0x150, TXREADY = 0x154, RXREADY = 0x158, MHRMATCH = 0x15C,
  SYNC = 0x168, PHYEND = 0x16C,
  CRCSTATUS = 0x400, RXMATCH = 0x408, RXCRC = 0x40C, DAI = 0x410, PDUSTAT = 0x414,
  PACKETPTR = 0x504, FREQUENCY = 0x508, TXPOWER = 0x50C, MODE = 0x510, PCNF0 = 0x514, PCNF1 = 0x518, BASE0 = 0x51C, BASE1 = 0x520,
  PREFIX0 = 0x524, PREFIX1 = 0x528, TXADDRESS = 0x52C, RXADDRESSES = 0x530, CRCCNF = 0x534, CRCPOLY = 0x538, CRCINIT = 0x53C,
  TIFS = 0x544, RSSISAMPLE = 0x548, STATE = 0x550, DATAWHITEIV = 0x554, BCC = 0x560, DAB = 0x600, DAP = 0x620, DACNF = 0x640,
  MHRMATCHCONF = 0x644, MHRMATCHMAS = 0x648, MODECNF0 = 0x650, SFD = 0x660, EDCNT = 0x664, EDSAMPLE = 0x668, CCACTRL = 0x66C,
  POWER = 0xFFC,
};

const Registers kRegisters{
    {TXEN, "TASKS_TXEN"}, {RXEN, "TASKS_RXEN"}, {START, "TASKS_START"}, {STOP, "TASKS_STOP"}, {DISABLE, "TASKS_DISABLE"},
    {RSSISTART, "TASKS_RSSISTART"}, {RSSISTOP, "TASKS_RSSISTOP"}, {BCSTART, "TASKS_BCSTART"}, {BCSTOP, "TASKS_BCSTOP"},
    {EDSTART, "TASKS_EDSTART"}, {EDSTOP, "TASKS_EDSTOP"}, {CCASTART, "TASKS_CCASTART"}, {CCASTOP, "TASKS_CCASTOP"},
    {READY, "EVENTS_READY"}, {ADDRESS, "EVENTS_ADDRESS"}, {PAYLOAD, "EVENTS_PAYLOAD"}, {END, "EVENTS_END"},
    {DISABLED, "EVENTS_DISABLED"}, {DEVMATCH, "EVENTS_DEVMATCH"}, {DEVMISS, "EVENTS_DEVMISS"}, {RSSIEND, "EVENTS_RSSIEND"},
    {BCMATCH, "EVENTS_BCMATCH"}, {CRCOK, "EVENTS_CRCOK"}, {CRCERROR, "EVENTS_CRCERROR"}, {FRAMESTART, "EVENTS_FRAMESTART"},
    {EDEND, "EVENTS_EDEND"}, {EDSTOPPED, "EVENTS_EDSTOPPED"}, {CCAIDLE, "EVENTS_CCAIDLE"}, {CCABUSY, "EVENTS_CCABUSY"},
    {CCASTOPPED, "EVENTS_CCASTOPPED"}, {RATEBOOST, "EVENTS_RATEBOOST"}, {TXREADY, "EVENTS_TXREADY"},
    {RXREADY, "EVENTS_RXREADY"}, {MHRMATCH, "EVENTS_MHRMATCH"}, {SYNC, "EVENTS_SYNC"}, {PHYEND, "EVENTS_PHYEND"},
    {CRCSTATUS, "CRCSTATUS"}, {RXMATCH, "RXMATCH"}, {RXCRC, "RXCRC"}, {DAI, "DAI"}, {PDUSTAT, "PDUSTAT"},
    {PACKETPTR, "PACKETPTR"}, {FREQUENCY, "FREQUENCY", 2}, {TXPOWER, "TXPOWER"}, {MODE, "MODE"}, {PCNF0, "PCNF0"},
    {PCNF1, "PCNF1"}, {BASE0, "BASE0"}, {BASE1, "BASE1"}, {PREFIX0, "PREFIX0"}, {PREFIX1, "PREFIX1"}, {TXADDRESS, "TXADDRESS"},
    {RXADDRESSES, "RXADDRESSES"}, {CRCCNF, "CRCCNF"}, {CRCPOLY, "CRCPOLY"}, {CRCINIT, "CRCINIT"}, {TIFS, "TIFS"},
    {RSSISAMPLE, "RSSISAMPLE", 127}, {STATE, "STATE"}, {DATAWHITEIV, "DATAWHITEIV", 0x40}, {BCC, "BCC"}, {DAB, "DAB", 0, 8},
    {DAP, "DAP", 0, 8}, {DACNF, "DACNF"}, {MHRMATCHCONF, "MHRMATCHCONF"}, {MHRMATCHMAS, "MHRMATCHMAS"},
    {MODECNF0, "MODECNF0", 0x200}, {SFD, "SFD", 0xA7}, {EDCNT, "EDCNT"}, {EDSAMPLE, "EDSAMPLE"},
    {CCACTRL, "CCACTRL", 0x052D'0000}, {POWER, "POWER", 1}};

// SHORTS that something here asks about.
constexpr unsigned kReadyStart = 0, kDisabledTxen = 2, kDisabledRxen = 3, kTxreadyStart = 18, kRxreadyStart = 19;

// What STATE says.
enum class State : uint32_t {
  Disabled = 0, RxRampUp = 1, RxIdle = 2, Rx = 3, RxDisable = 4, TxRampUp = 9, TxIdle = 10, Tx = 11, TxDisable = 12,
};

// How far the events are from the air, and how long the radio takes to start and
// stop, in nanoseconds.
struct Timing {
  Time ramp_up;       // ... unless MODECNF0.RU is Fast
  Time start_to_air;  // from START to the preamble
  Time to_air;        // from an event of the transmitter to the bit on the air
  Time from_air;      // from a bit on the air to the receiver's event
  Time tx_disable;
  Time late;          // a receiver may start this long after the preamble
};
constexpr Time kFastRampUp = 40'100;
constexpr Timing kTimings[] = {
    /* BLE 1M    */ {140'100, 800, 600, 9'400, 6'000, 4'000},
    /* BLE 2M    */ {144'600, 0, 600, 5'000, 4'000, 4'000},
    /* coded, S8 */ {120'000, 2'200, 600, 29'600, 10'000, 40'000},
    /* coded, S2 */ {130'000, 2'200, 600, 24'600, 10'000, 40'000},
    /* 802.15.4  */ {130'000, 800, 600, 9'400, 21'000, 96'000},
    /* Nordic 1M */ {140'100, 800, 600, 9'400, 6'000, 4'000},
    /* Nordic 2M */ {144'600, 0, 600, 5'000, 4'000, 2'000},
};
const Timing& timing(Phy phy) { return kTimings[static_cast<size_t>(phy) - 1]; }

constexpr Time kRssiPeriod = 250;
constexpr Time kCcaTime = microseconds(128), kEdPeriod = microseconds(128);
// A receiver that the interframe spacing starts listens a little before it.
constexpr Time kEarly = microseconds(2);
constexpr int kEdOffset = -92;  // dBm at 0 in EDSAMPLE and CCACTRL.CCAEDTHRES
constexpr size_t kNoMatch = ~size_t{0};

bool is_coded(Phy phy) { return phy == Phy::BleCodedS8 || phy == Phy::BleCodedS2; }

class Radio final : public Model, public PacketReceiver {
 public:
  Radio(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, kRegisters,
              {{kReadyStart, READY, START}, {1, END, DISABLE}, {kDisabledTxen, DISABLED, TXEN}, {kDisabledRxen, DISABLED, RXEN},
               {4, ADDRESS, RSSISTART}, {5, END, START}, {6, ADDRESS, BCSTART}, {8, DISABLED, RSSISTOP}, {11, RXREADY, CCASTART},
               {12, CCAIDLE, TXEN}, {13, CCABUSY, DISABLE}, {14, FRAMESTART, BCSTART}, {15, READY, EDSTART}, {16, EDEND, DISABLE},
               {17, CCAIDLE, STOP}, {kTxreadyStart, TXREADY, START}, {kRxreadyStart, RXREADY, START}, {20, PHYEND, DISABLE},
               {21, PHYEND, START}}),
        has_coded_(param<bool>("coded", false)),
        has_ieee802154_(param<bool>("ieee802154", false)),
        rxidle_tx_ramp_(has_ieee802154_ ? param<int64_t>("rxidle_tx_ramp_ns", kFastRampUp) : kFastRampUp) {
    if (rxidle_tx_ramp_ == 0 || rxidle_tx_ramp_ > UINT32_MAX) {
      throw std::invalid_argument(spec.name + ": rxidle_tx_ramp_ns must be from 1 to 4294967295");
    }
    accept({0x73C, 0x740, 0x774});  // erratum 102's, 106's, 107's, 158's and 164's workarounds
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }

  void receive(std::string_view, Frame frame) override {
    std::optional<Transmission> heard = air_.hear(frame, chip_.now());
    if (!heard) return;
    forget_passed();
    passing_.push_back(std::move(*heard));
    schedule_next();
  }

  bool receives_into(uint32_t address) const override { return state_ == State::Rx && pointer_ == address; }
  void add_listener(PacketListener& listener) override { listeners_.push_back(&listener); }

 private:
  // The part of a packet that EasyDMA has in RAM: S0, LENGTH and S1, each in
  // bytes of its own, and the payload.
  struct Layout {
    std::vector<uint8_t> bytes;
    std::vector<uint16_t> complete;  // after how many bits of the body each is
    size_t body_bits = 0;            // without the CRC
    size_t header_bits = 0;
    bool too_long = false;           // its LENGTH is more than MAXLEN
  };
  // An event that comes when a bit has been sent or received.
  struct Mark {
    Time at;
    uint32_t event;
  };

  void connect() override { clock_ = part<Clock>("clock"); }

  // ── Configuration ───────────────────────────────────────────────────

  std::optional<Phy> phy() const {
    switch (reg_(MODE)) {
      case 0: return Phy::Nrf1M;
      case 1: return Phy::Nrf2M;
      case 3: return Phy::Ble1M;
      case 4: return Phy::Ble2M;
      case 5: return has_coded_ ? std::optional(Phy::BleCodedS8) : std::nullopt;
      case 6: return has_coded_ ? std::optional(Phy::BleCodedS2) : std::nullopt;
      case 15: return has_ieee802154_ ? std::optional(Phy::Ieee802154) : std::nullopt;
      default: return std::nullopt;
    }
  }

  uint16_t megahertz() const {
    const bool below_2400 = (reg_(FREQUENCY) & bit(8)) != 0;
    return static_cast<uint16_t>((below_2400 ? 2360 : 2400) + (reg_(FREQUENCY) & 0x7F));
  }

  unsigned crc_bits() const { return 8 * bits(reg_(CRCCNF), 0, 2); }
  bool msb_first() const { return (reg_(PCNF1) & bit(24)) != 0; }
  uint8_t whitening() const {
    const bool whitens = (reg_(PCNF1) & bit(25)) != 0;
    return whitens ? static_cast<uint8_t>((reg_(DATAWHITEIV) & 0x7F) | 0x40) : 0;
  }

  // Logical address `n` as it is on the air: the base address, of which BALEN
  // bytes count, then the prefix.
  AirBits address(unsigned n) const {
    AirBits on_air;
    if (*phy() == Phy::Ieee802154) {
      on_air.push(reg_(SFD), 8);
      return on_air;
    }
    const unsigned base_bytes = std::min(bits(reg_(PCNF1), 16, 3), 4u);
    const uint32_t base = reg_(n == 0 ? BASE0 : BASE1);
    if (base_bytes != 0) on_air.push(base >> 8 * (4 - base_bytes), 8 * base_bytes);
    on_air.push(reg_(n < 4 ? PREFIX0 : PREFIX1) >> 8 * (n % 4), 8);
    return on_air;
  }

  Time preamble_time() const {
    static constexpr unsigned kPreambleBits[] = {8, 16, 32};
    const uint32_t length = bits(reg_(PCNF0), 24, 2);
    if (is_coded(*phy())) return microseconds(80);
    return kPreambleBits[std::min(length, 2u)] * bit_time(*phy());
  }
  static Time address_bit_time(Phy phy) { return bit_time(is_coded(phy) ? Phy::BleCodedS8 : phy); }

  uint32_t crc(const AirBits& on_air, const AirBits& body, size_t body_bits) const {
    const unsigned width = crc_bits();
    const uint32_t mask = width == 0 ? 0 : (1u << width) - 1;
    uint32_t shift = reg_(CRCINIT) & mask;
    const auto add = [&](bool in) {
      const bool out = (shift >> (width - 1) & 1) != 0;
      shift = shift << 1 & mask;
      if (in != out) shift ^= reg_(CRCPOLY) & mask;
    };
    if (width == 0) return 0;
    constexpr uint32_t kIncludesAddress = 0, kSkipsLengthToo = 2;
    const uint32_t skips = bits(reg_(CRCCNF), 8, 2);
    if (skips == kIncludesAddress) {
      for (size_t n = 0; n < on_air.size(); ++n) add(on_air[n]);
    }
    for (size_t n = skips == kSkipsLengthToo ? 8 : 0; n < body_bits; ++n) add(body[n]);
    return shift;
  }

  // ── Tasks ───────────────────────────────────────────────────────────

  // The moment of what is happening: on_time() can come up to a cycle late.
  Time moment() const { return exact_.value_or(chip_.now()); }

  void on_task(uint32_t task) override {
    if ((reg_(POWER) & 1) == 0) return warn_once(task | 2, register_name(task) + " while POWER is 0 does nothing");
    switch (task) {
      case TXEN: enable(State::TxRampUp); break;
      case RXEN: enable(State::RxRampUp); break;
      case START: start(); break;
      case STOP: stop(); break;
      case DISABLE: disable(); break;
      case RSSISTART: rssi_at_ = moment() + kRssiPeriod; break;
      case RSSISTOP: rssi_at_ = kNever; break;
      case BCSTART: start_bit_counter(); break;
      case BCSTOP: bit_counter_ = kNoMatch, bit_match_at_ = kNever; break;
      case EDSTART: measure(Measuring::Energy, (Time{reg_(EDCNT)} + 1) * kEdPeriod); break;
      case CCASTART: measure(Measuring::Channel, kCcaTime); break;
      case EDSTOP: measuring_ = Measuring::Nothing; event(EDSTOPPED); break;
      case CCASTOP: measuring_ = Measuring::Nothing; event(CCASTOPPED); break;
      default: return;
    }
    if (!exact_) schedule_next();
  }

  bool ignores(std::string_view what) {
    warn_once(STATE | 1, std::format("{} in state {} does nothing", what, static_cast<uint32_t>(state_)));
    return true;
  }

  void enable(State ramp_up) {
    const std::optional<Phy> mode = phy();
    if (!mode) return unsupported(std::format("MODE = {}, which this chip doesn't have", reg_(MODE)));
    refuse_header_search();
    const bool transmits = ramp_up == State::TxRampUp;
    const bool from_idle = state_ == State::RxIdle || state_ == State::TxIdle;
    if (state_ != State::Disabled && !from_idle) {
      ignores(transmits ? "TASKS_TXEN" : "TASKS_RXEN");
      return;
    }
    if (clock_ != nullptr && !clock_->hfxo_runs()) {
      warn_once(TXEN | 3, "is enabled while the 32 MHz crystal is off: a real radio is off its frequency then");
    }
    const bool fast = (reg_(MODECNF0) & 1) != 0;
    const bool turnaround = transmits && state_ == State::RxIdle && *mode == Phy::Ieee802154;
    const Time fast_ramp = turnaround ? rxidle_tx_ramp_ : kFastRampUp;
    const Time ramp = fast ? fast_ramp : timing(*mode).ramp_up;
    state_ = ramp_up;
    changes_at_ = moment() + ramp;

    // TIFS holds back a START that follows from the last packet by shortcuts
    // alone.
    const bool starts = short_enabled(kReadyStart) || short_enabled(transmits ? kTxreadyStart : kRxreadyStart);
    if (!follows_ || !starts || reg_(TIFS) == 0) return;
    const Time next_packet = last_end_ + microseconds(reg_(TIFS));
    const Time early = transmits ? timing(*mode).start_to_air : kEarly;
    changes_at_ = std::max(changes_at_, next_packet - early);
  }

  void start() {
    if (state_ == State::TxIdle) return transmit();
    if (state_ != State::RxIdle) {
      ignores("TASKS_START");
      return;
    }
    state_ = State::Rx;
    pointer_ = reg_(PACKETPTR);
    listens_since_ = moment();
    marks_.clear();
    packet_.reset();
  }

  void stop() {
    if (state_ == State::Tx) cut_short();
    if (state_ == State::Tx) state_ = State::TxIdle;
    if (state_ == State::Rx) state_ = State::RxIdle;
    abandon_packet();
  }

  void disable() {
    if (state_ == State::TxDisable || state_ == State::RxDisable) return;
    if (state_ == State::Tx) cut_short();
    const bool transmitter = state_ == State::Tx || state_ == State::TxIdle || state_ == State::TxRampUp;
    abandon_packet();
    measuring_ = Measuring::Nothing;
    state_ = transmitter ? State::TxDisable : State::RxDisable;
    const Time takes = transmitter && phy() ? timing(*phy()).tx_disable : 0;
    changes_at_ = moment() + takes;
  }

  void abandon_packet() {
    marks_.clear();
    packet_.reset();
    bit_counter_ = kNoMatch;
    bit_match_at_ = kNever;
  }

  // The state that ramping up or down leads to.
  void change_state() {
    changes_at_ = kNever;
    switch (state_) {
      case State::TxRampUp:
        state_ = State::TxIdle;
        event(READY);
        return event(TXREADY);
      case State::RxRampUp:
        state_ = State::RxIdle;
        event(READY);
        return event(RXREADY);
      default:
        state_ = State::Disabled;
        follows_ = true;
        event(DISABLED);
        follows_ = false;
    }
  }

  // ── Transmitting ────────────────────────────────────────────────────

  void transmit() {
    const Phy mode = *phy();
    pointer_ = reg_(PACKETPTR);
    const std::optional<AirBits> pdu = read_packet();
    if (!pdu) return;
    AirBits body = *pdu;
    const AirBits to = address(reg_(TXADDRESS) & 7);
    body.push(crc(to, body, body.size()), crc_bits(), true);

    Transmission t{.phy = mode,
                   .megahertz = megahertz(),
                   .dbm = static_cast<int8_t>(reg_(TXPOWER)),
                   .start = moment() + timing(mode).start_to_air,
                   .address_time = preamble_time() + to.size() * address_bit_time(mode),
                   .address_bits = static_cast<uint8_t>(to.size()),
                   .whitening = whitening(),
                   .crc_bits = static_cast<uint8_t>(crc_bits()),
                   .body = std::move(body)};
    std::ranges::copy(to.bytes(), t.address.begin());
    chip_.send(name(), t.encode());

    state_ = State::Tx;
    last_end_ = t.end();
    const auto mark = [&](Time on_air, uint32_t event) { marks_.push_back({on_air - timing(mode).to_air, event}); };
    marks_.clear();
    mark(t.address_end(), ADDRESS);
    if (mode == Phy::Ieee802154) mark(t.body_time(8), FRAMESTART);
    mark(t.body_time(t.body.size() - t.crc_bits), PAYLOAD);
    mark(t.body_time(t.body.size()), END);
    if (is_coded(mode) || mode == Phy::Ieee802154) mark(t.end(), PHYEND);
    packet_ = std::move(t);
  }

  // The packet in RAM as it goes on the air, without its CRC.
  std::optional<AirBits> read_packet() {
    AirBits body;
    uint32_t from = pointer_;
    const auto next = [&](unsigned bit_count) -> std::optional<uint32_t> {
      uint8_t byte = 0;
      if (!dma_read(from++, {&byte, 1})) return std::nullopt;
      body.push(byte, bit_count, msb_first());
      return byte & ((1u << bit_count) - 1);
    };
    const uint32_t format = reg_(PCNF0);
    const unsigned s0_bits = 8 * bits(format, 8, 1), length_bits = bits(format, 0, 4), s1_bits = bits(format, 16, 4);
    if (length_bits > 8 || s1_bits > 8) return unsupported("a LENGTH or S1 of more than 8 bits"), std::nullopt;
    uint32_t length = 0;
    if (s0_bits != 0 && !next(s0_bits)) return std::nullopt;
    if (length_bits != 0) {
      const std::optional<uint32_t> field = next(length_bits);
      if (!field) return std::nullopt;
      length = *field;
    }
    if (s1_bits != 0 && !next(s1_bits)) return std::nullopt;
    if (s1_bits == 0 && s1_in_ram()) ++from;
    for (uint32_t left = payload_bytes(length); left != 0; --left) {
      if (!next(8)) return std::nullopt;
    }
    return body;
  }

  bool s1_in_ram() const { return (reg_(PCNF0) & bit(20)) != 0; }

  // How many bytes the payload has if the LENGTH field says `length`.
  uint32_t payload_bytes(uint32_t length) const {
    const bool includes_crc = (reg_(PCNF0) & bit(26)) != 0;
    const uint32_t crc_bytes = crc_bits() / 8;
    const uint32_t without_crc = !includes_crc ? length : length < crc_bytes ? 0 : length - crc_bytes;
    return std::min(without_crc, reg_(PCNF1) & 0xFF) + bits(reg_(PCNF1), 8, 8);
  }

  // Nobody hears the rest of what is being sent.
  void cut_short() {
    const Time off = moment() + timing(packet_->phy).to_air;
    if (off >= packet_->end()) return;
    Transmission cut = *packet_;
    cut.cut = off > cut.start ? off - cut.start : 0;
    last_end_ = std::max(off, cut.start);
    chip_.send(name(), cut.encode());
  }

  // ── Receiving ───────────────────────────────────────────────────────

  static Time known_at(const Transmission& t) { return t.address_end() + timing(t.phy).from_air; }

  void forget_passed() {
    std::erase_if(passing_, [&](const Transmission& t) { return known_at(t) + kNsPerSecond / 1'000'000 < chip_.now(); });
  }

  // The logical address that a transmission has, if it is one to receive.
  std::optional<unsigned> matches(const Transmission& t) const {
    const Phy mode = *phy();
    const bool same_mode = t.phy == mode || (is_coded(t.phy) && is_coded(mode));
    const bool heard_from_start = listens_since_ <= t.start + timing(mode).late;
    if (!same_mode || t.megahertz != megahertz() || !heard_from_start) return std::nullopt;
    const std::vector<uint8_t> sent(t.address.begin(), t.address.begin() + (t.address_bits + 7) / 8);
    if (mode == Phy::Ieee802154) return address(0).bytes() == sent ? std::optional(0u) : std::nullopt;
    for (unsigned n = 0; n < 8; ++n) {
      if ((reg_(RXADDRESSES) & bit(n)) != 0 && address(n).bytes() == sent) return n;
    }
    return std::nullopt;
  }

  // The next end of an address that could be ours.
  Time next_address() const {
    if (state_ != State::Rx || packet_) return kNever;
    Time next = kNever;
    for (const Transmission& t : passing_) next = std::min(next, known_at(t));
    return next;
  }

  // An address has been on the air.
  void address_passed() {
    const auto passed = std::ranges::min_element(passing_, {}, known_at);
    Transmission t = std::move(*passed);
    passing_.erase(passed);
    const std::optional<unsigned> to = matches(t);
    if (!to || !air_.is_clear(t, t.start, t.address_end())) return;

    // Its bits as this receiver's whitening makes them.
    whiten(t.body, t.whitening);
    whiten(t.body, whitening());
    layout_ = lay_out(t.body);
    stored_ = 0;
    reg_(RXMATCH) = *to;
    const Phy mode = t.phy;
    const auto mark = [&](Time on_air, uint32_t event) { marks_.push_back({on_air + timing(mode).from_air, event}); };
    marks_.clear();
    if (is_coded(mode) || mode == Phy::Ieee802154) mark(t.address_end(), SYNC);
    mark(t.address_end(), ADDRESS);
    if (mode == Phy::BleCodedS2) mark(t.body_time(0), RATEBOOST);
    if (mode == Phy::Ieee802154) mark(t.body_time(8), FRAMESTART);
    const size_t device_address_end = layout_.header_bits + 48;
    if ((reg_(DACNF) & 0xFF) != 0 && layout_.body_bits >= device_address_end) mark(t.body_time(device_address_end), DEVMATCH);
    mark(t.body_time(layout_.body_bits), PAYLOAD);
    const size_t all_bits = layout_.body_bits + crc_bits();
    mark(t.body_time(all_bits), END);
    constexpr size_t kTerminator = 3;
    if (is_coded(mode)) mark(t.body_time(all_bits + kTerminator), PHYEND);
    if (mode == Phy::Ieee802154) mark(t.body_time(all_bits), PHYEND);
    packet_ = std::move(t);
  }

  Layout lay_out(const AirBits& body) const {
    Layout layout;
    size_t position = 0;
    const auto next = [&](unsigned bit_count) {
      const uint32_t field = body.take(position, bit_count, msb_first());
      layout.body_bits += bit_count;
      layout.bytes.push_back(static_cast<uint8_t>(field));
      layout.complete.push_back(static_cast<uint16_t>(layout.body_bits));
      return field;
    };
    const uint32_t format = reg_(PCNF0);
    const unsigned s0_bits = 8 * bits(format, 8, 1), length_bits = bits(format, 0, 4), s1_bits = bits(format, 16, 4);
    if (s0_bits != 0) next(s0_bits);
    const uint32_t length = length_bits != 0 ? next(length_bits) : 0;
    if (s1_bits != 0 || s1_in_ram()) next(s1_bits);
    layout.header_bits = layout.body_bits;
    layout.too_long = length > (reg_(PCNF1) & 0xFF);
    for (uint32_t left = payload_bytes(length); left != 0; --left) next(8);
    return layout;
  }

  // EasyDMA stores what has been received once `bit_count` bits have.
  void store(size_t bit_count) {
    size_t end = stored_;
    while (end < layout_.bytes.size() && layout_.complete[end] <= bit_count) ++end;
    dma_write(pointer_ + static_cast<uint32_t>(stored_), std::span(layout_.bytes).subspan(stored_, end - stored_));
    stored_ = end;
  }

  void compare_device_address() {
    // Bits 0 to 47 of the payload, and TxAdd, bit 6 of S0.
    uint64_t sent = 0;
    const size_t payload = layout_.bytes.size() - (layout_.body_bits - layout_.header_bits) / 8;
    for (size_t n = 0; n < 6; ++n) sent |= uint64_t{layout_.bytes[payload + n]} << 8 * n;
    const uint32_t is_random = layout_.bytes[0] >> 6 & 1;
    for (unsigned n = 0; n < 8; ++n) {
      const uint64_t wanted = uint64_t{reg_(DAP + 4 * n) & 0xFFFF} << 32 | reg_(DAB + 4 * n);
      const bool enabled = (reg_(DACNF) & bit(n)) != 0;
      if (!enabled || wanted != sent || (reg_(DACNF) >> (8 + n) & 1) != is_random) continue;
      reg_(DAI) = n;
      return event(DEVMATCH);
    }
    event(DEVMISS);
  }

  void packet_received() {
    const Transmission t = std::move(*packet_);
    packet_.reset();
    state_ = State::RxIdle;
    last_end_ = t.end();
    const bool spoiled = t.corrupted || !air_.is_clear(t, t.address_end(), t.body_time(layout_.body_bits + crc_bits()));
    AirBits body = t.body;
    if (spoiled && !layout_.bytes.empty()) {
      // The bits before the CRC, which stands for wherever the damage is.
      const uint32_t last = pointer_ + static_cast<uint32_t>(layout_.bytes.size()) - 1;
      layout_.bytes.back() ^= 0xFF;
      dma_write(last, {&layout_.bytes.back(), 1});
      for (size_t n = layout_.body_bits - std::min<size_t>(layout_.body_bits, 8); n < layout_.body_bits; ++n) {
        if (n < body.size()) body.flip(n);
      }
    }
    size_t position = layout_.body_bits;
    const bool complete = layout_.body_bits + crc_bits() <= body.size();
    const uint32_t sent = body.take(position, crc_bits(), true);
    const bool good = complete && sent == crc(address(reg_(RXMATCH)), body, layout_.body_bits);
    reg_(RXCRC) = sent;
    reg_(CRCSTATUS) = good;
    reg_(PDUSTAT) = (layout_.too_long ? 1 : 0) | (t.phy == Phy::BleCodedS2 ? 1u << 1 : 0);
    if (t.phy == Phy::Ieee802154) {
      // The link quality, from 0 to 63, is where the FCS would begin.
      const auto quality = static_cast<uint8_t>(std::clamp(t.dbm - sensitivity(t.phy), 0, 63));
      dma_write(pointer_ + static_cast<uint32_t>(layout_.bytes.size()), {&quality, 1});
    }
    event(good ? CRCOK : CRCERROR);
    for (PacketListener* listener : listeners_) listener->packet_received(pointer_);
  }

  // ── Events of a packet ──────────────────────────────────────────────

  void next_mark() {
    const uint32_t what = marks_.front().event;
    marks_.erase(marks_.begin());
    const bool receives = state_ == State::Rx;
    if (what == DEVMATCH) return compare_device_address();
    if (what == RATEBOOST && *phy() != Phy::BleCodedS8) return;
    if (what == PAYLOAD && receives) store(layout_.body_bits);
    if (what == END && receives) packet_received();
    if (what == END && state_ == State::Tx) {
      state_ = State::TxIdle;
      packet_.reset();
    }
    // IEEE 802.15.4's PHYEND comes together with END, whatever END's shortcuts do.
    const bool ends_together = what == END && !marks_.empty() && marks_.front().at == *exact_;
    if (ends_together) marks_.erase(marks_.begin());
    if (what == END) bit_counter_ = kNoMatch, bit_match_at_ = kNever;
    event(what);
    if (ends_together) event(PHYEND);
  }

  // The bit counter counts the bits after the address, or after BCSTART if that
  // is later.
  Time bit_event_time(size_t bit_count) const {
    const Timing& delays = timing(packet_->phy);
    const Time on_air = packet_->body_time(bit_count);
    return state_ == State::Rx ? on_air + delays.from_air : on_air - delays.to_air;
  }

  void start_bit_counter() {
    if (!packet_) return;
    bit_counter_ = 0;
    while (bit_event_time(bit_counter_ + 1) <= moment()) ++bit_counter_;
    if (bit_event_time(0) > moment()) bit_counter_ = 0;
    plan_bit_match();
  }

  void plan_bit_match() {
    bit_match_at_ = kNever;
    if (bit_counter_ == kNoMatch || !packet_ || reg_(BCC) == 0) return;
    const size_t target = bit_counter_ + reg_(BCC);
    const Time at = bit_event_time(target);
    if (at > moment()) bit_match_at_ = at;
  }

  void bits_match() {
    bit_match_at_ = kNever;
    if (state_ == State::Rx) store(bit_counter_ + reg_(BCC));
    event(BCMATCH);
  }

  // ── Energy, clear channel, RSSI ─────────────────────────────────────

  enum class Measuring : uint8_t { Nothing, Energy, Channel };

  void measure(Measuring what, Time takes) {
    if (state_ != State::RxIdle && state_ != State::Rx) {
      ignores(what == Measuring::Energy ? "TASKS_EDSTART" : "TASKS_CCASTART");
      return;
    }
    measuring_ = what;
    measured_since_ = moment();
    measured_at_ = moment() + takes;
  }

  void measured() {
    const Measuring what = std::exchange(measuring_, Measuring::Nothing);
    const int strongest = air_.strongest(megahertz(), 2, measured_since_, measured_at_);
    const auto level = static_cast<uint32_t>(std::clamp(strongest - kEdOffset, 0, 127));
    if (what == Measuring::Energy) {
      reg_(EDSAMPLE) = level;
      return event(EDEND);
    }
    const uint32_t control = reg_(CCACTRL);
    const bool energy = level > bits(control, 8, 8);
    const bool carrier = air_.carries(Phy::Ieee802154, megahertz(), measured_since_, measured_at_);
    bool busy = energy;
    switch (bits(control, 0, 3)) {
      case 0: break;
      case 1: busy = carrier; break;
      case 2: busy = carrier && energy; break;
      case 3: busy = carrier || energy; break;
      default: return unsupported(std::format("CCACTRL.CCAMODE = {}", bits(control, 0, 3)));
    }
    event(busy ? CCABUSY : CCAIDLE);
  }

  void sample_rssi() {
    const Time now = std::exchange(rssi_at_, kNever);
    const unsigned width = phy() ? bandwidth_mhz(*phy()) : 1;
    reg_(RSSISAMPLE) = static_cast<uint32_t>(-air_.strongest(megahertz(), width, now - kRssiPeriod, now)) & 0x7F;
    event(RSSIEND);
  }

  // ── Time ────────────────────────────────────────────────────────────

  struct Due {
    Time at;
    void (Radio::*act)();
  };

  // What happens next; of two things at one time, the first here.
  Due next_due() const {
    const Due all[] = {{changes_at_, &Radio::change_state},
                       {bit_match_at_, &Radio::bits_match},
                       {marks_.empty() ? kNever : marks_.front().at, &Radio::next_mark},
                       {next_address(), &Radio::address_passed},
                       {measuring_ != Measuring::Nothing ? measured_at_ : kNever, &Radio::measured},
                       {rssi_at_, &Radio::sample_rssi}};
    return *std::ranges::min_element(all, {}, &Due::at);
  }

  void schedule_next() { chip_.schedule(*this, next_due().at); }

  void on_time() override {
    for (Due due = next_due(); due.at <= chip_.now(); due = next_due()) {
      exact_ = due.at;
      (this->*due.act)();
    }
    exact_.reset();
    schedule_next();
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override { return reg == STATE ? static_cast<uint32_t>(state_) : reg_(reg); }
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case CRCSTATUS: case RXMATCH: case RXCRC: case DAI: case PDUSTAT: case RSSISAMPLE: case STATE: case EDSAMPLE: return;
      case POWER:
        if ((value & 1) == 0) {
          reset();
        }
        break;
      default: break;
    }
    reg_(reg) = value;
    if (reg != BCC) return;
    plan_bit_match();
    if (!exact_) schedule_next();
  }

  void on_control() override { refuse_header_search(); }

  // Firmware may set the pattern and never ask for the event.
  void refuse_header_search() {
    if (is_awaited(MHRMATCH)) unsupported("EVENTS_MHRMATCH, the search for a MAC header");
  }

  void on_reset() override {
    if (state_ == State::Tx) cut_short();
    state_ = State::Disabled;
    changes_at_ = rssi_at_ = kNever;
    measuring_ = Measuring::Nothing;
    abandon_packet();
    // What is on the air stays there.
  }

  static void transmission_state(StateIo& io, Transmission& t) {
    Frame frame = io.restoring() ? Frame{} : t.encode();
    io(frame);
    if (io.restoring()) t = Transmission::decode(frame).value_or(Transmission{});
  }

  void on_state(StateIo& io) override {
    io(state_, changes_at_, pointer_, listens_since_, last_end_, marks_, layout_.bytes, layout_.complete, layout_.too_long);
    uint64_t counts[] = {layout_.body_bits, layout_.header_bits, stored_, bit_counter_, packet_ ? 1u : 0u};
    io(counts);
    const size_t passing = io.count(passing_.size());
    if (io.restoring()) {
      layout_.body_bits = counts[0];
      layout_.header_bits = counts[1];
      stored_ = counts[2];
      bit_counter_ = counts[3];
      passing_.resize(passing);
      packet_ = counts[4] != 0 ? std::optional(Transmission{}) : std::nullopt;
    }
    for (Transmission& t : passing_) transmission_state(io, t);
    if (packet_) transmission_state(io, *packet_);
    io(bit_match_at_, measuring_, measured_since_, measured_at_, rssi_at_);
    air_.state(io);
  }

  const bool has_coded_, has_ieee802154_;
  const Time rxidle_tx_ramp_;
  Clock* clock_ = nullptr;
  std::vector<PacketListener*> listeners_;

  State state_ = State::Disabled;
  Time changes_at_ = kNever;     // when ramping up or down ends
  std::optional<Time> exact_;    // during on_time()
  bool follows_ = false;         // while EVENTS_DISABLED happens
  uint32_t pointer_ = 0;         // PACKETPTR at START
  Time listens_since_ = 0;
  Time last_end_ = 0;            // of a packet, on the air

  Airwaves air_;
  std::vector<Transmission> passing_;   // whose address may still be on the air
  std::optional<Transmission> packet_;  // being sent or received
  std::vector<Mark> marks_;             // its events to come
  Layout layout_;                       // of the one being received
  size_t stored_ = 0;                   // how many of layout_.bytes are in RAM

  size_t bit_counter_ = kNoMatch;  // the bit it counts from, or that it is off
  Time bit_match_at_ = kNever;

  Measuring measuring_ = Measuring::Nothing;
  Time measured_since_ = 0, measured_at_ = 0;
  Time rssi_at_ = kNever;
};

}  // namespace

std::unique_ptr<Model> make_radio(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Radio>(chip, spec); }

}  // namespace costar::target::nrf

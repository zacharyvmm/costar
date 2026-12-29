// The serial peripherals that share an address: ENABLE makes one an SPI master
// (SPI, SPIM) or slave (SPIS), or a TWI (I2C) master (TWI, TWIM) or slave
// (TWIS).  SPI is on one costar channel device, with the frames of
// include/costar_spi.h, and TWI on another, with those of include/costar_i2c.h.
//
// SPIM sends a transfer as one request when it starts, and needs the answer
// before it ends.  A chip select is a GPIO pin of the board's (or PSEL.CSN),
// which this model watches.
//
// As a TWI master, every bus event is a request that holds the bus: the address,
// each byte, the stop.  So a part acknowledges or refuses each one when it is
// on the bus, and until its answer arrives the clock is stretched.  A frame that
// is lost leaves the master waiting, so firmware needs a timeout.
//
// Parameters:
//   spi, i2c     the channel devices' names (none: that mode is unsupported)
//   cs           the chip selects, in order: GPIO pins, or `low` for a part that
//                is always selected: "gpio0.17 low"
//   loopback     MISO is wired to MOSI
//   slave_hz     the bit rate of an SPI master elsewhere (1000000)
//   i2c_slave_hz the bit rate of a TWI master elsewhere (100000)
#include <algorithm>
#include <array>
#include <deque>
#include <format>
#include <optional>
#include <stdexcept>

#include "costar/target/nrf/gpio.hpp"
#include "costar/target/nrf/types.hpp"
#include "costar/target/spi_wire.hpp"
#include "costar_i2c.h"
#include "costar_spi.h"

namespace costar::target::nrf {

namespace {

enum : uint32_t {
  STARTRX = 0x000, STARTTX = 0x008, START = 0x010, STOP = 0x014, SUSPEND = 0x01C, RESUME = 0x020, ACQUIRE = 0x024,
  RELEASE = 0x028, PREPARERX = 0x030, PREPARETX = 0x034,
  STOPPED = 0x104, READY = 0x108, ENDRX = 0x110, END = 0x118, TXDSENT = 0x11C, ENDTX = 0x120, ERROR = 0x124, ACQUIRED = 0x128,
  BB = 0x138, SUSPENDED = 0x148, RXSTARTED = 0x14C, TXSTARTED = 0x150, LASTRX = 0x15C, LASTTX = 0x160, WRITE = 0x164,
  READ = 0x168,
  STALLSTAT = 0x400, SEMSTAT = 0x400, STATUS = 0x440, ERRORSRC = 0x4C4, ERRORSRC_SLAVE = 0x4D0, MATCH = 0x4D4,
  PSEL0 = 0x508, PSEL_CSN = 0x514, RXD = 0x518, TXD = 0x51C, FREQUENCY = 0x524, RXD_PTR = 0x534, RXD_MAXCNT = 0x538,
  RXD_AMOUNT = 0x53C, RXD_LIST = 0x540, TXD_PTR = 0x544, TXD_MAXCNT = 0x548, TXD_AMOUNT = 0x54C, TXD_LIST = 0x550,
  CONFIG = 0x554, DEF = 0x55C, IFTIMING_RXDELAY = 0x560, IFTIMING_CSNDUR = 0x564, CSNPOL = 0x568, PSELDCX = 0x56C,
  DCXCNT = 0x570, ADDRESS = 0x588, CONFIG_SLAVE = 0x594, ORC = 0x5C0,
};
enum Mode : uint32_t { Off = 0, Spi = 1, Spis = 2, Twi = 5, Twim = 6, Spim = 7, Twis = 9 };
constexpr uint32_t kNotConnected = ~0u;
// ERRORSRC
constexpr uint32_t kOverrun = bit(0), kAddressNack = bit(1), kDataNack = bit(2);
// ERRORSRC of TWIS
constexpr uint32_t kSlaveOverflow = bit(0), kSlaveOverread = bit(3);
// SEMSTAT
constexpr uint32_t kFree = 0, kCpu = 1, kSpis = 2;
// STATUS
constexpr uint32_t kStatusOverread = bit(0), kStatusOverflow = bit(1);

const Registers kRegisters{
    {STARTRX, "TASKS_STARTRX"}, {STARTTX, "TASKS_STARTTX"}, {START, "TASKS_START"}, {STOP, "TASKS_STOP"},
    {SUSPEND, "TASKS_SUSPEND"}, {RESUME, "TASKS_RESUME"}, {ACQUIRE, "TASKS_ACQUIRE"}, {RELEASE, "TASKS_RELEASE"},
    {PREPARERX, "TASKS_PREPARERX"}, {PREPARETX, "TASKS_PREPARETX"},
    {STOPPED, "EVENTS_STOPPED"}, {READY, "EVENTS_READY"}, {ENDRX, "EVENTS_ENDRX"}, {END, "EVENTS_END"},
    {TXDSENT, "EVENTS_TXDSENT"}, {ENDTX, "EVENTS_ENDTX"}, {ERROR, "EVENTS_ERROR"}, {ACQUIRED, "EVENTS_ACQUIRED"},
    {BB, "EVENTS_BB"}, {SUSPENDED, "EVENTS_SUSPENDED"}, {RXSTARTED, "EVENTS_RXSTARTED"}, {TXSTARTED, "EVENTS_TXSTARTED"},
    {LASTRX, "EVENTS_LASTRX"}, {LASTTX, "EVENTS_LASTTX"}, {WRITE, "EVENTS_WRITE"}, {READ, "EVENTS_READ"},
    {SEMSTAT, "SEMSTAT", kCpu}, {STATUS, "STATUS"}, {ERRORSRC, "ERRORSRC"}, {ERRORSRC_SLAVE, "ERRORSRC"}, {MATCH, "MATCH"},
    {ENABLE, "ENABLE"}, {PSEL0, "PSEL", kNotConnected, 4}, {RXD, "RXD"}, {TXD, "TXD"}, {FREQUENCY, "FREQUENCY", 0x0400'0000},
    {RXD_PTR, "RXD.PTR"}, {RXD_MAXCNT, "RXD.MAXCNT"}, {RXD_AMOUNT, "RXD.AMOUNT"}, {RXD_LIST, "RXD.LIST"}, {TXD_PTR, "TXD.PTR"},
    {TXD_MAXCNT, "TXD.MAXCNT"}, {TXD_AMOUNT, "TXD.AMOUNT"}, {TXD_LIST, "TXD.LIST"}, {CONFIG, "CONFIG"}, {DEF, "DEF"},
    {IFTIMING_RXDELAY, "IFTIMING.RXDELAY", 2}, {IFTIMING_CSNDUR, "IFTIMING.CSNDUR", 2}, {CSNPOL, "CSNPOL"},
    {PSELDCX, "PSELDCX", kNotConnected}, {DCXCNT, "DCXCNT"}, {ADDRESS, "ADDRESS", 0, 2}, {CONFIG_SLAVE, "CONFIG", 1},
    {ORC, "ORC"}};

const Shorts kShorts{{0, BB, SUSPEND},      {1, BB, STOP},          {2, STOPPED, ACQUIRE},  {7, LASTTX, STARTRX},
                     {8, LASTTX, SUSPEND},  {9, LASTTX, STOP},      {10, LASTRX, STARTTX},  {11, LASTRX, SUSPEND},
                     {12, LASTRX, STOP},    {13, WRITE, SUSPEND},   {14, READ, SUSPEND},    {17, END, START}};

uint8_t reversed(uint8_t byte) {
  uint8_t result = 0;
  for (unsigned i = 0; i < 8; ++i) result = static_cast<uint8_t>(result << 1 | (byte >> i & 1));
  return result;
}

class Serial final : public Model, private PinListener {
 public:
  Serial(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, kRegisters, kShorts),
        spi_(param<std::string>("spi", "")),
        i2c_(param<std::string>("i2c", "")),
        loopback_(param<bool>("loopback", false)),
        slave_hz_(static_cast<uint64_t>(std::max<int64_t>(param<int64_t>("slave_hz", 1'000'000), 1))),
        i2c_slave_hz_(static_cast<uint64_t>(std::max<int64_t>(param<int64_t>("i2c_slave_hz", 100'000), 1))) {
    for (const std::string& text : words(param<std::string>("cs", ""))) {
      if (text == "low") tied_ = static_cast<uint8_t>(pins_.size());
      pins_.push_back(text == "low" ? PinName{} : parse_pin(text, name() + ": cs"));
    }
    accept({0xC04});  // SPIM3's workarounds
  }

  std::vector<DeviceSpec> devices() const override {
    std::vector<DeviceSpec> all;
    if (!spi_.empty()) all.push_back({.name = spi_, .kind = DeviceKind::Channel, .quantum = kSpiQuantum});
    if (!i2c_.empty()) all.push_back({.name = i2c_, .kind = DeviceKind::Channel});
    return all;
  }

  void receive(std::string_view device, Frame frame) override {
    if (device == spi_) return mode() == Spis ? serve_spi_master(frame) : spi_answered(frame);
    if (mode() == Twis) return serve_twi_master(std::move(frame));
    twi_answered(frame);
  }

  void pin_changed(const Gpio& port, unsigned pin, bool level) override {
    for (size_t i = 0; i < pins_.size(); ++i) {
      if (pins_[i].port == port.name() && pins_[i].pin == pin) select(static_cast<uint8_t>(i), !level);
    }
  }

 private:
  // What EasyDMA works on: PTR and MAXCNT may be rewritten once a transfer has started.
  struct Buffer {
    uint32_t address = 0, size = 0;
  };

  Mode mode() const { return static_cast<Mode>(reg_(ENABLE)); }

  void connect() override {
    for (const PinName& pin : pins_) {
      if (pin.port.empty()) continue;
      Gpio* gpio = part<Gpio>(pin.port);
      if (gpio == nullptr) throw std::invalid_argument(name() + ": cs names " + pin.port + ", which the board lacks");
      gpio->add_listener(*this);
      gpio->pull_up(pin.pin);  // not selected until firmware drives it
    }
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override {
    if (reg == RXD) return received_.empty() ? last_read_ : received_.front();
    return reg_(reg);
  }

  std::optional<Time> steady_until(uint32_t reg) const override {
    return reg == RXD ? std::nullopt : std::optional(kNever);  // reading RXD takes a byte
  }

  uint32_t on_read(uint32_t reg) override {
    if (reg != RXD || received_.empty()) return value(reg);
    last_read_ = received_.front();
    received_.pop_front();
    if (mode() == Spi) {
      if (!received_.empty()) event(READY);
      if (!shifting_) next_spi_byte(chip_.now());
    } else {
      twi_go_on();
    }
    return last_read_;
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case ENABLE: return enable(value & 0xF);
      case RXD: case RXD_AMOUNT: case TXD_AMOUNT: return;
      case SEMSTAT:
        if (mode() != Spim) return;
        break;
      case ERRORSRC: case ERRORSRC_SLAVE: case STATUS: reg_(reg) &= ~value; return;
      case RXD_MAXCNT: case TXD_MAXCNT: value &= 0xFFFF; break;
      case RXD_LIST: case TXD_LIST: value &= 3; break;
      case TXD:
        reg_(TXD) = value & 0xFF;
        return mode() == Spi ? load_spi(static_cast<uint8_t>(value)) : load_twi(static_cast<uint8_t>(value));
      case PSELDCX:
        if (value != kNotConnected) return unsupported("a D/CX line (PSELDCX)");
        break;
      default: break;
    }
    reg_(reg) = value;
  }

  void enable(uint32_t value) {
    static constexpr Mode kModes[] = {Off, Spi, Spis, Twi, Twim, Spim, Twis};
    if (std::ranges::find(kModes, value) == std::end(kModes)) return unsupported(std::format("ENABLE = {}", value));
    const bool is_twi = value == Twi || value == Twim || value == Twis;
    if (value != Off && (is_twi ? i2c_ : spi_).empty()) {
      return unsupported(std::format("ENABLE = {}, which this chip doesn't have here", value));
    }
    if (value == reg_(ENABLE)) return;
    stop_at_once();
    reg_(ENABLE) = value;
    if (value == Spis) reg_(SEMSTAT) = kCpu;
  }

  void on_task(uint32_t task) override {
    switch (mode()) {
      case Off: return warn_once(task | 2, register_name(task) + " while ENABLE is 0 does nothing");
      case Spi: return;
      case Spim: return spim_task(task);
      case Spis: return spis_task(task);
      case Twi: case Twim: return twi_task(task);
      case Twis: return twis_task(task);
    }
  }

  // ── Time ────────────────────────────────────────────────────────────

  // The rate that FREQUENCY stands for, in bits per second.
  uint64_t bit_rate() const {
    const uint32_t frequency = reg_(FREQUENCY);
    if (frequency == 0x0A00'0000) return 16'000'000;  // SPIM3's two that the rule doesn't give
    if (frequency == 0x1400'0000) return 32'000'000;
    return uint64_t{frequency} * kClockHz >> 32;
  }

  Time bit_times(uint64_t count) const { return ticks_to_ns(count, std::max<uint64_t>(bit_rate(), 1)); }

  void run_until(Time at) {
    done_at_ = at;
    chip_.schedule(*this, at);
  }

  void on_time() override {
    switch (mode()) {
      case Off: return;
      case Spi: return spi_byte_done();
      case Spim: return finish_spim(static_cast<uint32_t>(miso_.size()));
      case Spis: return spis_done();
      case Twi: case Twim: return twi_step();
      case Twis: return twis_step();
    }
  }

  void stop_at_once() {
    if (opened_) release(*opened_);
    if (open_) request_twi(COSTAR_I2C_MSG_STOP, std::nullopt, 0);
    if (slave_ != Slave::Off) {  // the master reads 1s, or finds its byte refused
      const bool only_reads = (message_flags_ & COSTAR_I2C_MSG_READ) != 0 && slave_position_ == request_.size();
      reply_.resize(only_reads ? reply_.size() + left_ : COSTAR_I2C_REPLY_HEADER, 0xFF);
      reply_[3] = only_reads ? COSTAR_I2C_ACK : COSTAR_I2C_NACK_DATA;
      chip_.send(i2c_, reply_);
    }
    shifting_ = awaiting_ = loaded_ = in_list_ = false;
    received_.clear();
    miso_.clear();
    bus_ = Bus::Quiet;
    open_ = stop_asked_ = suspend_asked_ = suspended_ = refused_ = false;
    start_asked_ = Direction::None;
    ending_ = acquire_asked_ = false;
    request_.clear();
    slave_ = Slave::Off;
    slave_open_ = false;
    prepared_receive_ = prepared_transmit_ = false;
    run_until(kNever);
  }

  void on_reset() override {
    last_read_ = 0;
    stop_at_once();
  }

  void on_state(StateIo& io) override {
    io(done_at_, transmit_, receive_, tag_, awaiting_, received_, last_read_, loaded_, holding_);
    io(shifting_, started_at_, selected_, opened_, miso_, in_list_, receive_list_, transmit_list_);
    io(spis_in_, spis_out_, ending_, acquire_asked_);
    io(bus_, open_, address_, direction_, position_, stop_asked_, suspend_asked_, suspended_, refused_, start_asked_, status_,
       data_in_);
    io(slave_, request_, reply_, slave_position_, left_, message_flags_, slave_open_, prepared_receive_, prepared_transmit_,
       slave_in_, slave_out_);
  }

  // ── Chip selects ────────────────────────────────────────────────────

  void select(uint8_t index, bool active) {
    if (active) {
      if (selected_ && *selected_ != index) warn_once(PSEL0 | 1, "two chip selects are active: only the last gets the data");
      selected_ = index;
      return;
    }
    if (opened_ == index) release(index);
    if (selected_ == index) selected_.reset();
  }

  void release(uint8_t index) {
    opened_.reset();
    chip_.send(spi_, {index, ++tag_, COSTAR_SPI_DESELECT, 0, 0, 0, 0});
  }

  // The chip select that PSEL.CSN names, which SPIM drives itself.
  std::optional<uint8_t> hardware_select() const {
    const uint32_t csn = reg_(PSEL_CSN);
    if (mode() != Spim || csn == kNotConnected) return std::nullopt;
    const std::string port = bits(csn, 5, 1) != 0 ? "gpio1" : "gpio0";
    for (size_t i = 0; i < pins_.size(); ++i) {
      if (pins_[i].port == port && pins_[i].pin == bits(csn, 0, 5)) return static_cast<uint8_t>(i);
    }
    return std::nullopt;
  }

  std::optional<uint8_t> active_select() const { return selected_ ? selected_ : tied_; }

  // ── SPI ─────────────────────────────────────────────────────────────

  uint8_t in_order(uint8_t byte) const { return (reg_(CONFIG) & 1) != 0 ? reversed(byte) : byte; }

  // Clock `out` through the part that is selected.  Its answer goes to miso_.
  void clock_spi(std::vector<uint8_t> out, Time at) {
    const size_t length = out.size();
    shifting_ = true;
    started_at_ = at;
    miso_ = loopback_ ? out : std::vector<uint8_t>(length, 0xFF);
    run_until(at + bit_times(8 * length));
    const std::optional<uint8_t> part = active_select();
    if (!part || length == 0) return;
    const bool opens = opened_ != part;
    opened_ = part;
    const auto high = static_cast<uint8_t>(length >> 8), low = static_cast<uint8_t>(length);
    Frame request{*part, ++tag_, static_cast<uint8_t>(opens ? COSTAR_SPI_SELECT : 0), high, low, high, low};
    for (const uint8_t byte : out) request.push_back(in_order(byte));
    awaiting_ = !loopback_;
    chip_.send(spi_, std::move(request));
  }

  void spi_answered(const Frame& frame) {
    const bool answers = frame.size() >= COSTAR_SPI_REPLY_HEADER && frame[1] == tag_ && awaiting_;
    if (!answers) {
      if (frame.size() == COSTAR_SPI_REPLY_HEADER || loopback_) return;  // to a chip select that was released
      return warn_once(RXD | 1, "an answer arrives after its transfer ended: the wire's latency is too long for SPI, or the slave's slave_hz is "
                                   "less than this clock");
    }
    awaiting_ = false;
    if (frame[2] != COSTAR_SPI_OK) return unsupported("the SPI part refused a request");
    const size_t count = std::min(miso_.size(), frame.size() - COSTAR_SPI_REPLY_HEADER);
    for (size_t i = 0; i < count; ++i) miso_[i] = in_order(frame[COSTAR_SPI_REPLY_HEADER + i]);
  }

  // SPI without DMA: TXD and RXD each have room for a second byte.
  void load_spi(uint8_t data) {
    if (loaded_) warn_once(TXD | 1, "TXD is written while two bytes wait: one is lost");
    holding_ = data;
    loaded_ = true;
    if (!shifting_) next_spi_byte(chip_.now());
  }

  void next_spi_byte(Time at) {
    if (!loaded_ || received_.size() >= 2) return;
    loaded_ = false;
    clock_spi({holding_}, at);
  }

  void spi_byte_done() {
    const Time end = done_at_;
    shifting_ = awaiting_ = false;
    received_.push_back(miso_[0]);
    if (received_.size() == 1) event(READY);
    if (!shifting_) next_spi_byte(end);
  }

  void spim_task(uint32_t task) {
    if (task == START) return start_spim();
    if (task == SUSPEND || task == RESUME) return unsupported(register_name(task) + " of SPIM");
    if (task != STOP) return;
    if (shifting_) {
      run_until(kNever);
      const uint64_t bits_sent = (chip_.now() - started_at_) * bit_rate() / kNsPerSecond;
      finish_spim(static_cast<uint32_t>(bits_sent / 8));
    }
    event(STOPPED);
  }

  // With LIST set, each transfer's buffer follows the last one's.
  uint32_t buffer_start(uint32_t pointer, uint32_t list_register, uint32_t next_in_list) const {
    return in_list_ && reg_(list_register) != 0 ? next_in_list : pointer;
  }

  void start_spim() {
    if (shifting_) return warn_once(START | 1, "TASKS_START during a transfer: ignored");
    transmit_ = {buffer_start(reg_(TXD_PTR), TXD_LIST, transmit_list_), reg_(TXD_MAXCNT)};
    receive_ = {buffer_start(reg_(RXD_PTR), RXD_LIST, receive_list_), reg_(RXD_MAXCNT)};
    transmit_list_ = transmit_.address + transmit_.size;
    receive_list_ = receive_.address + receive_.size;
    in_list_ = true;
    std::vector<uint8_t> out(transmit_.size);
    if (!dma_read(transmit_.address, out)) return;
    out.resize(std::max(transmit_.size, receive_.size), static_cast<uint8_t>(reg_(ORC)));
    if (const auto part = hardware_select()) select(*part, true);
    clock_spi(std::move(out), chip_.now());
    event(RXSTARTED);  // SPIM's EVENTS_STARTED
  }

  void finish_spim(uint32_t bytes_clocked) {
    shifting_ = awaiting_ = false;
    reg_(RXD_AMOUNT) = std::min(receive_.size, bytes_clocked);
    reg_(TXD_AMOUNT) = std::min(transmit_.size, bytes_clocked);
    if (!dma_write(receive_.address, std::span(miso_).first(reg_(RXD_AMOUNT)))) return;
    if (const auto part = hardware_select()) select(*part, false);
    event(ENDRX);
    event(ENDTX);
    event(END);
  }

  // ── SPI slave ───────────────────────────────────────────────────────
  //
  // A semaphore says who owns the buffers: the CPU, or SPIS from TASKS_RELEASE to
  // the end of the next transaction.

  void spis_task(uint32_t task) {
    if (task == ACQUIRE) {
      acquire_asked_ = true;
      if (!opened_slave()) grant();
    } else if (task == RELEASE) {
      if (reg_(SEMSTAT) != kCpu) return;
      reg_(SEMSTAT) = kSpis;
      spis_in_ = spis_out_ = 0;
    }
  }

  bool opened_slave() const { return ending_ || (reg_(SEMSTAT) == kSpis && (spis_in_ | spis_out_) != 0); }

  void grant() {
    if (!acquire_asked_) return;
    acquire_asked_ = false;
    reg_(SEMSTAT) = kCpu;
    event(ACQUIRED);
  }

  // The master gets its answer at once: it knows how long its bytes take.
  void serve_spi_master(const Frame& request) {
    if (request.size() < COSTAR_SPI_REQUEST_HEADER) return;
    const size_t length = request[3] << 8 | request[4];
    const size_t wanted = request[5] << 8 | request[6];
    const bool ready = reg_(SEMSTAT) == kSpis && !ending_;
    Frame reply{request[0], request[1], COSTAR_SPI_OK};
    for (size_t i = 0; i < length; ++i) {
      const size_t at = COSTAR_SPI_REQUEST_HEADER + i;
      const uint8_t in = in_order(at < request.size() ? request[at] : 0);
      const uint8_t out = ready ? exchange(in) : static_cast<uint8_t>(reg_(DEF));
      if (i < wanted) reply.push_back(in_order(out));
    }
    chip_.send(spi_, std::move(reply));
    if (!ready || (request[2] & COSTAR_SPI_DESELECT) == 0) return;
    ending_ = true;
    run_until(chip_.now() + ticks_to_ns(8 * length, slave_hz_));
  }

  uint8_t exchange(uint8_t in) {
    if (spis_in_ < reg_(RXD_MAXCNT)) {
      dma_write(reg_(RXD_PTR) + spis_in_++, {&in, 1});
    } else {
      reg_(STATUS) |= kStatusOverflow;
    }
    auto out = static_cast<uint8_t>(reg_(ORC));
    if (spis_out_ < reg_(TXD_MAXCNT)) {
      dma_read(reg_(TXD_PTR) + spis_out_++, {&out, 1});
    } else {
      reg_(STATUS) |= kStatusOverread;
    }
    return out;
  }

  void spis_done() {
    ending_ = false;
    reg_(RXD_AMOUNT) = spis_in_;
    reg_(TXD_AMOUNT) = spis_out_;
    spis_in_ = spis_out_ = 0;
    reg_(SEMSTAT) = kFree;
    event(ENDRX);
    event(STOPPED);  // EVENTS_END of SPIS
    grant();
  }

  // ── TWI master ──────────────────────────────────────────────────────

  enum class Bus : uint8_t { Quiet, Address, DataOut, DataIn, Stop };
  enum class Direction : uint8_t { None, Out, In };

  void twi_task(uint32_t task) {
    switch (task) {
      case STARTTX:
        start_asked_ = Direction::Out;
        transmit_ = {reg_(TXD_PTR), reg_(TXD_MAXCNT)};
        break;
      case STARTRX:
        start_asked_ = Direction::In;
        receive_ = {reg_(RXD_PTR), reg_(RXD_MAXCNT)};
        break;
      case STOP: stop_asked_ = true; break;
      case SUSPEND: suspend_asked_ = true; break;
      case RESUME:
        suspended_ = suspend_asked_ = false;
        break;
      default: return;
    }
    if (task == STARTTX && mode() == Twim) event(TXSTARTED);
    if (task == STARTRX && mode() == Twim) event(RXSTARTED);
    twi_go_on();
  }

  void load_twi(uint8_t data) {
    if (mode() != Twi) return warn_once(TXD | 2, "TXD is written while TWI is off: the byte is lost");
    if (loaded_) warn_once(TXD | 1, "TXD is written before EVENTS_TXDSENT: a byte is lost");
    holding_ = data;
    loaded_ = true;
    twi_go_on();
  }

  // One request that keeps the bus: a (repeated) start or a stop, if it has no bytes.
  void request_twi(uint8_t flags, std::optional<uint8_t> data, uint8_t length) {
    const uint8_t read = direction_ == Direction::In ? COSTAR_I2C_MSG_READ : 0;
    Frame frame{0, static_cast<uint8_t>(address_), ++tag_, static_cast<uint8_t>(flags | read), 0, length};
    if (data) frame.push_back(*data);
    awaiting_ = (flags & COSTAR_I2C_MSG_STOP) == 0;  // the answer to a stop says nothing
    status_ = COSTAR_I2C_ACK;
    data_in_ = 0xFF;
    chip_.send(i2c_, std::move(frame));
  }

  void begin(Bus what, unsigned bits) {
    bus_ = what;
    run_until(chip_.now() + bit_times(bits));
  }

  // Start whatever is asked for and possible now that the bus is quiet.
  void twi_go_on() {
    if (bus_ != Bus::Quiet) return;
    if (stop_asked_) {
      suspended_ = suspend_asked_ = false;
      return begin(Bus::Stop, 1);
    }
    if (suspend_asked_) {
      suspend_asked_ = false;
      suspended_ = true;
      event(SUSPENDED);
    }
    if (suspended_) return;
    if (start_asked_ != Direction::None) {
      direction_ = start_asked_;
      start_asked_ = Direction::None;
      address_ = reg_(ADDRESS) & 0x7F;
      position_ = 0;
      refused_ = false;
      open_ = true;
      begin(Bus::Address, 10);  // the start, 8 bits, the acknowledge
      return request_twi(COSTAR_I2C_MSG_HOLD | COSTAR_I2C_MSG_RESTART, std::nullopt, 0);
    }
    if (!open_ || refused_ || direction_ == Direction::None) return;
    if (direction_ == Direction::Out) send_twi_byte(); else receive_twi_byte();
  }

  void send_twi_byte() {
    if (mode() == Twi) {
      if (!loaded_) return;
      loaded_ = false;
    } else {
      if (position_ >= transmit_.size) return;
      if (!dma_read(transmit_.address + position_, {&holding_, 1})) return;
    }
    begin(Bus::DataOut, 9);
    request_twi(COSTAR_I2C_MSG_HOLD, holding_, 1);
    ++position_;
    if (mode() == Twim && position_ == transmit_.size) event(LASTTX);
  }

  void receive_twi_byte() {
    if (mode() == Twi ? !received_.empty() : position_ >= receive_.size) return;  // the clock is stretched
    begin(Bus::DataIn, 9);
    request_twi(COSTAR_I2C_MSG_HOLD, std::nullopt, 1);
    ++position_;
    if (mode() == Twim && position_ == receive_.size) event(LASTRX);
  }

  void twi_answered(const Frame& frame) {
    if (frame.size() < COSTAR_I2C_REPLY_HEADER || !awaiting_ || frame[2] != tag_) return;
    awaiting_ = false;
    status_ = frame[3];
    if (frame.size() > COSTAR_I2C_REPLY_HEADER) data_in_ = frame[COSTAR_I2C_REPLY_HEADER];
    if (status_ == COSTAR_I2C_BAD_REQUEST) return unsupported("whatever is on the TWI bus refused a request as malformed");
    twi_step();
  }

  // An address or a byte is over when its time is, and its answer here.
  void twi_step() {
    if (bus_ == Bus::Quiet || awaiting_ || done_at_ > chip_.now()) return;
    const Bus finished = bus_;
    bus_ = Bus::Quiet;
    run_until(kNever);
    switch (finished) {
      case Bus::Address:
        if (status_ != COSTAR_I2C_ACK) {
          twi_refused(kAddressNack);
        } else if (mode() == Twim && (direction_ == Direction::Out ? transmit_ : receive_).size == 0) {
          event(direction_ == Direction::Out ? LASTTX : LASTRX);  // nothing to wait for
        }
        break;
      case Bus::DataOut:
        if (mode() == Twim) reg_(TXD_AMOUNT) = position_;
        if (status_ != COSTAR_I2C_ACK) {
          twi_refused(kDataNack);
        } else if (mode() == Twi) {
          event(TXDSENT);
          event(BB);
        }
        break;
      case Bus::DataIn: twi_byte_arrived(); break;
      case Bus::Stop:
        if (open_) request_twi(COSTAR_I2C_MSG_STOP, std::nullopt, 0);
        open_ = stop_asked_ = refused_ = loaded_ = false;
        event(STOPPED);
        break;
      case Bus::Quiet: break;
    }
    twi_go_on();
  }

  void twi_byte_arrived() {
    if (mode() == Twim) {
      if (!dma_write(receive_.address + position_ - 1, {&data_in_, 1})) return;
      reg_(RXD_AMOUNT) = position_;
      return;
    }
    event(BB);
    received_.push_back(data_in_);
    event(READY);  // EVENTS_RXDREADY
  }

  void twi_refused(uint32_t error) {
    refused_ = true;
    reg_(ERRORSRC) |= error;
    event(ERROR);
  }

  // ── TWI slave ───────────────────────────────────────────────────────
  //
  // It answers a request once firmware has said where the bytes are (PREPARERX,
  // PREPARETX); the clock is stretched until then.

  enum class Slave : uint8_t { Off, WaitForBuffer, Moving };

  void twis_task(uint32_t task) {
    switch (task) {
      case PREPARERX: prepared_receive_ = true; break;
      case PREPARETX: prepared_transmit_ = true; break;
      case SUSPEND: suspended_ = true; return;
      case RESUME: suspended_ = false; break;
      default: return;
    }
    twis_step();
  }

  bool answers_to(uint8_t address) {
    for (unsigned n = 0; n < 2; ++n) {
      const bool enabled = (reg_(CONFIG_SLAVE) & bit(n)) != 0;
      if (!enabled || (reg_(ADDRESS + 4 * n) & 0x7F) != address) continue;
      reg_(MATCH) = n;
      return true;
    }
    return false;
  }

  void serve_twi_master(Frame request) {
    if (request.size() < COSTAR_I2C_REQUEST_HEADER + COSTAR_I2C_MESSAGE_HEADER) return;
    const bool only_stop = (request[3] & COSTAR_I2C_MSG_STOP) != 0 && request[4] == 0 && request[5] == 0;
    if (slave_ != Slave::Off && only_stop && request[0] == request_[0] && request[1] == request_[1]) {
      // The master has given up waiting for the byte that is on the bus.
      slave_ = Slave::Off;
      request_.clear();
      run_until(kNever);
      return twis_stopped();
    }
    if (slave_ != Slave::Off || request[0] != 0 || !answers_to(request[1])) {
      return chip_.send(i2c_, {request[0], request[1], request[2], COSTAR_I2C_NACK_ADDRESS});
    }
    reply_ = {request[0], request[1], request[2], COSTAR_I2C_ACK};
    request_ = std::move(request);
    slave_position_ = COSTAR_I2C_REQUEST_HEADER;
    next_message();
  }

  void next_message() {
    if (slave_position_ + COSTAR_I2C_MESSAGE_HEADER > request_.size()) {
      const bool ends = (message_flags_ & (COSTAR_I2C_MSG_HOLD | COSTAR_I2C_MSG_STOP)) == 0;
      if (ends) twis_stopped();
      slave_ = Slave::Off;
      request_.clear();
      return chip_.send(i2c_, reply_);
    }
    const uint8_t before = message_flags_;
    message_flags_ = request_[slave_position_];
    left_ = static_cast<uint32_t>(request_[slave_position_ + 1] << 8 | request_[slave_position_ + 2]);
    slave_position_ += COSTAR_I2C_MESSAGE_HEADER;
    const bool reads = (message_flags_ & COSTAR_I2C_MSG_READ) != 0;
    const bool turned = ((before ^ message_flags_) & COSTAR_I2C_MSG_READ) != 0;
    const bool starts = !slave_open_ || turned || (message_flags_ & COSTAR_I2C_MSG_RESTART) != 0;
    const bool only_stops = left_ == 0 && (message_flags_ & COSTAR_I2C_MSG_STOP) != 0;
    slave_ = Slave::WaitForBuffer;
    if (starts && !only_stops) {
      slave_open_ = true;
      slave_in_ = slave_out_ = 0;
      event(reads ? READ : WRITE);
    }
    twis_step();
  }

  void twis_step() {
    if (slave_ == Slave::Moving && done_at_ <= chip_.now()) {
      if ((message_flags_ & COSTAR_I2C_MSG_STOP) != 0) twis_stopped();
      return next_message();
    }
    if (slave_ != Slave::WaitForBuffer || suspended_) return;
    const bool reads = (message_flags_ & COSTAR_I2C_MSG_READ) != 0;
    const bool first = (reads ? slave_out_ : slave_in_) == 0;
    bool& prepared = reads ? prepared_transmit_ : prepared_receive_;
    if (left_ != 0 && first) {
      if (!prepared) return;
      prepared = false;
      event(reads ? TXSTARTED : RXSTARTED);
    }
    const uint64_t bit_count = 9 * uint64_t{left_};
    for (; left_ != 0; --left_) {
      if (reads) {
        reply_.push_back(give_byte());
        continue;
      }
      // A fault on the wire can make a message longer than the request it is in.
      take_byte(slave_position_ < request_.size() ? request_[slave_position_] : 0);
      ++slave_position_;
    }
    slave_ = Slave::Moving;
    run_until(chip_.now() + ticks_to_ns(bit_count, i2c_slave_hz_));
  }

  uint8_t give_byte() {
    auto data = static_cast<uint8_t>(reg_(ORC));
    if (slave_out_ < reg_(TXD_MAXCNT)) {
      dma_read(reg_(TXD_PTR) + slave_out_, {&data, 1});
    } else {
      reg_(ERRORSRC_SLAVE) |= kSlaveOverread;
      event(ERROR);
    }
    ++slave_out_;
    reg_(TXD_AMOUNT) = std::min(slave_out_, reg_(TXD_MAXCNT));
    return data;
  }

  void take_byte(uint8_t data) {
    if (slave_in_ < reg_(RXD_MAXCNT)) {
      dma_write(reg_(RXD_PTR) + slave_in_, {&data, 1});
    } else {
      reg_(ERRORSRC_SLAVE) |= kSlaveOverflow;
      reply_[3] = COSTAR_I2C_NACK_DATA;
      event(ERROR);
    }
    ++slave_in_;
    reg_(RXD_AMOUNT) = std::min(slave_in_, reg_(RXD_MAXCNT));
  }

  void twis_stopped() {
    if (!slave_open_) return;
    slave_open_ = false;
    event(STOPPED);
  }

  const std::string spi_, i2c_;
  const bool loopback_;
  const uint64_t slave_hz_, i2c_slave_hz_;
  std::vector<PinName> pins_;  // the chip selects; an empty port is `tied_`
  std::optional<uint8_t> tied_;

  Time done_at_ = kNever;
  Buffer transmit_, receive_;  // as they were when the transfer started
  uint8_t tag_ = 0;
  bool awaiting_ = false;
  uint8_t last_read_ = 0;
  uint8_t holding_ = 0;  // TXD
  bool loaded_ = false;
  std::deque<uint8_t> received_;  // RXD

  // SPI master
  bool shifting_ = false;
  std::optional<uint8_t> selected_;  // the chip select that is active
  std::optional<uint8_t> opened_;    // the one with a transaction open
  std::vector<uint8_t> miso_;
  Time started_at_ = 0;
  bool in_list_ = false;  // a transfer has set the lists' positions
  uint32_t receive_list_ = 0, transmit_list_ = 0;

  // SPI slave
  uint32_t spis_in_ = 0, spis_out_ = 0;
  bool ending_ = false, acquire_asked_ = false;

  // TWI master
  Bus bus_ = Bus::Quiet;
  Direction direction_ = Direction::None, start_asked_ = Direction::None;
  bool open_ = false;
  uint32_t address_ = 0;
  uint32_t position_ = 0;
  bool stop_asked_ = false, suspend_asked_ = false, suspended_ = false;
  bool refused_ = false;
  uint8_t status_ = 0, data_in_ = 0;

  // TWI slave
  Slave slave_ = Slave::Off;
  Frame request_, reply_;
  uint64_t slave_position_ = 0;
  uint32_t left_ = 0;
  uint8_t message_flags_ = 0;
  bool slave_open_ = false;
  bool prepared_receive_ = false, prepared_transmit_ = false;
  uint32_t slave_in_ = 0, slave_out_ = 0;
};

}  // namespace

std::unique_ptr<Model> make_serial(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Serial>(chip, spec); }

}  // namespace costar::target::nrf

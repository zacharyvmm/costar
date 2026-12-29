#include "costar/target/stm32/spi_bus.hpp"

#include <algorithm>
#include <format>
#include <stdexcept>
#include <utility>

#include "costar_spi.h"

namespace costar::target::stm32 {

namespace {

uint8_t reversed(uint8_t byte) {
  uint8_t result = 0;
  for (unsigned i = 0; i < 8; ++i) result = static_cast<uint8_t>(result << 1 | (byte >> i & 1));
  return result;
}

// Warnings about data name the register it is in (DR, except on the H7).  All three keys are taken.
constexpr uint32_t kData = 0x0C;

uint32_t frame_mask(unsigned data_bits) { return data_bits == 32 ? ~0u : (1u << data_bits) - 1; }

}  // namespace

SpiBus::SpiBus(Chip& chip, const PeripheralSpec& spec, Registers registers)
    : Model(chip, spec, std::move(registers)),
      loopback_(flag_param(spec, "loopback", false)),
      slave_hz_(static_cast<uint64_t>(std::max<int64_t>(int_param(spec, "slave_hz", 1'000'000), 1))) {
  for (const std::string& text : words(text_param(spec, "cs", ""))) {
    const auto index = static_cast<uint8_t>(pins_.size());
    if (text == "low") tied_ = index;
    if (text == "nss") nss_ = index;
    const bool is_pin = text != "low" && text != "nss";
    pins_.push_back(is_pin ? parse_pin(text, name() + ": cs") : PinName{});
  }
  selected_ = tied_;
}

void SpiBus::connect() {
  for (const PinName& pin : pins_) {
    if (pin.port.empty()) continue;
    Gpio* gpio = part<Gpio>(pin.port);
    if (gpio == nullptr) throw std::invalid_argument(name() + ": cs names " + pin.port + ", which the board lacks");
    gpio->add_listener(pin.pin, *this);
    gpio->pull_up(pin.pin);  // not selected until firmware drives it
  }
}

void SpiBus::on_reset() {
  if (opened_) release(*opened_);
  shifting_ = awaiting_ = pausing_ = false;
  done_at_ = left_ = kNever;
  miso_ = ~0u;
  mosi_ = 0;
  if (!request_.empty()) answer_master();
  reply_.clear();
  position_ = 0;
}

void SpiBus::on_state(StateIo& io) {
  io(selected_, opened_, tag_, awaiting_, shifting_, pausing_, done_at_, left_, miso_, mosi_, request_, reply_, position_);
}

// ── Chip selects ──────────────────────────────────────────────────────

void SpiBus::pin_changed(const Gpio& port, unsigned pin, bool level) {
  for (size_t i = 0; i < pins_.size(); ++i) {
    if (pins_[i].port == port.name() && pins_[i].pin == pin) select(static_cast<uint8_t>(i), !level);
  }
}

void SpiBus::select(uint8_t index, bool active) {
  if (active) {
    if (selected_ && selected_ != tied_ && *selected_ != index) warn_once(1, "two chip selects are active: only the last gets the data");
    selected_ = index;
    return;
  }
  if (opened_ == index) release(index);
  if (selected_ == index) selected_ = tied_;
}

void SpiBus::drive_nss(bool active) {
  if (nss_ && active != (selected_ == nss_)) select(*nss_, active);
}

void SpiBus::pulse_nss() {
  if (nss_ && opened_ == nss_) release(*nss_);
}

void SpiBus::release(uint8_t index) {
  opened_.reset();
  chip_.send(name(), {index, ++tag_, COSTAR_SPI_DESELECT, 0, 0, 0, 0});
}

// ── Data frames ───────────────────────────────────────────────────────

// The bytes of a data frame in the order they are clocked out, as a part that
// takes the most significant bit first sees them.
Frame SpiBus::on_wire(uint32_t data) const {
  Frame bytes;
  for (unsigned i = 0; i < data_bytes(); ++i) {
    const unsigned place = lsb_first() ? i : data_bytes() - 1 - i;
    const auto byte = static_cast<uint8_t>(data >> 8 * place);
    bytes.push_back(lsb_first() ? reversed(byte) : byte);
  }
  return bytes;
}

uint32_t SpiBus::from_wire(const uint8_t* bytes) const {
  uint32_t data = 0;
  for (unsigned i = 0; i < data_bytes(); ++i) {
    const unsigned place = lsb_first() ? i : data_bytes() - 1 - i;
    data |= uint32_t{lsb_first() ? reversed(bytes[i]) : bytes[i]} << 8 * place;
  }
  return data;
}

void SpiBus::shift_out(uint32_t data, Time at, Time duration) {
  data &= frame_mask(data_bits());
  shifting_ = true;
  done_at_ = time_add(at, duration);
  miso_ = loopback_ ? data : ~0u;
  if (selected_) request_part(data);
  chip_.schedule(*this, done_at_);
}

void SpiBus::pause(Time at, Time duration) {
  pausing_ = true;
  done_at_ = time_add(at, duration);
  chip_.schedule(*this, done_at_);
}

void SpiBus::stop_shifting() {
  shifting_ = awaiting_ = pausing_ = false;
  done_at_ = left_ = kNever;
  chip_.schedule(*this, kNever);
  if (!request_.empty()) answer_master();  // which reads 1s from here on
}

void SpiBus::request_part(uint32_t data) {
  if (data_bits() % 8 != 0) {
    if (loopback_) return;
    return unsupported(std::format("a data frame of {} bits to a part: costar's frames are whole bytes", data_bits()));
  }
  const bool opens = opened_ != selected_;
  opened_ = selected_;
  const auto length = static_cast<uint8_t>(data_bytes());
  Frame request{*selected_, ++tag_, static_cast<uint8_t>(opens ? COSTAR_SPI_SELECT : 0), 0, length, 0, length};
  const Frame bytes = on_wire(data);
  request.insert(request.end(), bytes.begin(), bytes.end());
  awaiting_ = !loopback_;
  chip_.send(name(), std::move(request));
}

void SpiBus::receive(std::string_view, Frame frame) {
  if (!master()) return serve_master(std::move(frame));
  const bool answers = frame.size() >= COSTAR_SPI_REPLY_HEADER && frame[1] == tag_ && awaiting_;
  if (!answers) {
    if (!frame.empty() && frame.size() == COSTAR_SPI_REPLY_HEADER) return;  // to a chip select that was released
    return warn_once(kData | 1, on() ? "an answer arrives after its data frame ended: the wire's latency is too long for SPI"
                             : "SPI was turned off before the end of a data frame: its answer is lost");
  }
  awaiting_ = false;
  if (frame[2] != COSTAR_SPI_OK) return unsupported("the SPI part refused a request");
  frame.resize(COSTAR_SPI_REPLY_HEADER + data_bytes(), 0xFF);
  miso_ = from_wire(frame.data() + COSTAR_SPI_REPLY_HEADER);
}

// ── As a slave ────────────────────────────────────────────────────────

void SpiBus::serve_master(Frame request) {
  if (request.size() < COSTAR_SPI_REQUEST_HEADER) return;
  // The master has begun another data frame or raised its chip select, so the last one is over,
  // whatever slave_hz says.
  if (shifting_ && request_.empty()) {
    slave_frame_done();
    update();
  }
  const size_t length = request[3] << 8 | request[4];
  if (length == 0) {
    // Only chip select moves (DESELECT).  A request that wasn't over ends with it, unanswered, and
    // so does the data frame it was in.
    if ((request[2] & COSTAR_SPI_DESELECT) != 0 && !request_.empty()) {
      request_.clear();
      reply_.clear();
      stop_shifting();
      update();
    }
    return chip_.send(name(), {request[0], request[1], COSTAR_SPI_OK});
  }
  if (!on() || !works()) {
    warn_once(kData | 2, "a master's data arrives while SPI is off or has no clock: lost, and the master reads 1s");
    Frame reply{request[0], request[1], COSTAR_SPI_OK};
    reply.resize(reply.size() + (request[5] << 8 | request[6]), 0xFF);
    return chip_.send(name(), std::move(reply));
  }
  if (!request_.empty()) {
    warn_once(kData | 3, "a master's request arrives during another: refused");
    return chip_.send(name(), {request[0], request[1], COSTAR_SPI_BAD_REQUEST});
  }
  if (data_bits() % 8 != 0 || length % data_bytes() != 0) {
    return unsupported("a master's data frames are of another size than the slave's");
  }
  request_ = std::move(request);
  request_.resize(COSTAR_SPI_REQUEST_HEADER + length, 0);
  reply_.clear();
  position_ = 0;
  next_slave_frame();
  update();
}

bool SpiBus::slave_frame_left() const {
  return COSTAR_SPI_REQUEST_HEADER + position_ + data_bytes() <= request_.size();
}

// What goes out leaves the transmitter as the frame begins, and what comes in is there when it
// ends.  The master needs its answer by then, so that is sent as the last one begins.  Without a
// clock nothing goes out, while the master clocks its bytes all the same.
void SpiBus::next_slave_frame() {
  if (slave_frame_left()) {
    const Frame out = works() ? on_wire(slave_data()) : Frame(data_bytes(), 0xFF);
    reply_.insert(reply_.end(), out.begin(), out.end());
    mosi_ = from_wire(request_.data() + COSTAR_SPI_REQUEST_HEADER + position_);
    position_ += data_bytes();
    shifting_ = true;
    done_at_ = time_add(chip_.now(), ticks_to_ns(8 * data_bytes(), slave_hz_));
    chip_.schedule(*this, done_at_);
  }
  if (!slave_frame_left()) answer_master();
}

// The master clocks its frame to the end whatever happens here.  What comes in is taken over
// at the end, and lost without a clock then.
void SpiBus::slave_frame_done() {
  shifting_ = false;
  done_at_ = kNever;
  chip_.schedule(*this, kNever);  // the master may have ended it earlier
  if (works()) frame_done(mosi_, chip_.now());
  if (!request_.empty()) next_slave_frame();
}

void SpiBus::answer_master() {
  const size_t wanted = request_[5] << 8 | request_[6];
  Frame reply{request_[0], request_[1], COSTAR_SPI_OK};
  reply_.resize(std::max(reply_.size(), wanted), 0xFF);
  reply.insert(reply.end(), reply_.begin(), reply_.begin() + static_cast<std::ptrdiff_t>(wanted));
  request_.clear();
  chip_.send(name(), std::move(reply));
}

// ── Time ──────────────────────────────────────────────────────────────

void SpiBus::on_time() {
  if (std::exchange(pausing_, false)) {
    pause_over(std::exchange(done_at_, kNever));
  } else if (master()) {
    const Time end = std::exchange(done_at_, kNever);
    shifting_ = awaiting_ = false;
    frame_done(miso_ & frame_mask(data_bits()), end);
  } else {
    slave_frame_done();
  }
  update();
}

// A master's data frame stands still while the clock is off.
void SpiBus::on_clock() {
  if (!works() && master() && done_at_ != kNever) {
    left_ = std::max(done_at_, chip_.now()) - chip_.now();
    done_at_ = kNever;
    chip_.schedule(*this, kNever);
  } else if (works() && left_ != kNever) {
    done_at_ = time_add(chip_.now(), std::exchange(left_, kNever));
    chip_.schedule(*this, done_at_);
  }
  update();
}

}  // namespace costar::target::stm32

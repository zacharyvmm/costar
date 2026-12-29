#include "costar/lin.hpp"

#include <algorithm>
#include <format>
#include <numeric>
#include <optional>
#include <utility>

#include "costar/world.hpp"
#include "costar_uart.h"

namespace costar {

namespace {

constexpr uint8_t kSync = 0x55, kIdMask = 0x3F;
// Headers have a break of 13 bits or more; responders notice one from 11 on.
constexpr uint32_t kBreakBits = 13, kShortestBreak = 11;
// A frame that is slower than the standard lets it be is over: its response may
// take 40 % longer than its bits, which is 36 for one of 8 bytes, and each byte
// takes 10.
constexpr uint64_t kSilentBits = 50;

class LinNode final : public Model {
 public:
  explicit LinNode(LinSpec spec) : spec_(std::move(spec)) {
    for (const LinFrame& frame : spec_.frames) {
      if (frame.response) responses_[frame.id] = *frame.response;
    }
  }

  void begin(World& world, uint32_t self) override {
    self_ = self;
    for (uint32_t i = 0; i < spec_.frames.size(); ++i) {
      if (spec_.frames[i].period) world.start_model_timer(self_, kSlots, i, 0, time_add(world.now(), spec_.frames[i].first));
    }
  }

  void receive(const Frame& frame, World& world) override { receive_flagged(frame, 0, world); }

  void receive_flagged(const Frame& frame, uint32_t flags, World& world) override {
    const uint32_t low = COSTAR_UART_BREAK_LENGTH(flags);
    if ((flags & COSTAR_UART_BREAK) != 0 && (low == 0 || low >= kShortestBreak)) {
      if (state_ != State::Idle && state_ != State::Header) end_frame(world);
      state_ = State::Break;
    } else {
      for (const uint8_t byte : frame) take_byte(byte, flags, world);
    }
    if (state_ == State::Idle) return send_next(world);
    const Time silence = kSilentBits * 1'000'000'000 / spec_.bits_per_second;
    world.start_model_timer(self_, kSilence, 0, ++heard_, time_add(world.now(), silence));
  }

  void wake(uint32_t part, uint32_t timer, uint64_t start, World& world) override {
    if (part == kSlots) {
      headers_.push_back(spec_.frames[timer].id);
      world.start_model_timer(self_, kSlots, timer, 0, time_add(world.now(), *spec_.frames[timer].period));
    } else if (start == heard_ && state_ != State::Idle) {
      end_frame(world);
    }
    send_next(world);
  }

  bool changed(const World& world) const override {
    return machine(world).has_received("send") || machine(world).has_received("respond");
  }

  void look(World& world) override {
    while (const std::optional<Frame> frame = machine(world).receive("respond")) {
      if (frame->empty()) continue;
      const uint8_t id = frame->front() & kIdMask;
      responses_.erase(id);
      if (frame->size() > 1) responses_[id] = Frame(frame->begin() + 1, frame->end());
    }
    while (const std::optional<Frame> frame = machine(world).receive("send")) {
      if (frame->empty()) continue;
      const uint8_t id = frame->front() & kIdMask;
      headers_.push_back(id);
      if (frame->size() > 1) once_.emplace_back(id, Frame(frame->begin() + 1, frame->end()));
    }
    send_next(world);
  }

  bool can_save() const override { return true; }
  void state(target::StateIo& io) override {
    io(state_, id_, mine_, data_, wrong_, heard_, headers_, responses_);
    const size_t waiting = io.count(once_.size());
    if (io.restoring()) once_.resize(waiting);
    for (auto& [id, data] : once_) io(id, data);
  }

 private:
  enum class State : uint8_t {
    Idle,
    Header,    // the node's own is on its way
    Break,     // was heard; the sync byte is next
    Sync,      // was heard; the identifier is next
    Response,  // the rest
  };
  enum : uint32_t { kSlots, kSilence };

  Machine& machine(World& world) const { return world.machine(spec_.machine); }
  const Machine& machine(const World& world) const { return world.machine(spec_.machine); }

  // The next header, if the bus is free.
  void send_next(World& world) {
    if (state_ != State::Idle || headers_.empty()) return;
    const uint8_t id = headers_.front();
    headers_.pop_front();
    // The node hears it like everyone else, and answers its own if it has to.
    machine(world).send("bus", {0}, COSTAR_UART_BREAK | COSTAR_UART_BREAK_BITS(kBreakBits));
    machine(world).send("bus", {kSync, lin_protected_id(id)});
    state_ = State::Header;
    mine_ = id;
    const Time header = (kBreakBits + 1 + kSilentBits) * 1'000'000'000 / spec_.bits_per_second;
    world.start_model_timer(self_, kSilence, 0, ++heard_, time_add(world.now(), header));
  }

  // What the receiver says of a byte (COSTAR_UART_*; a break that is too short to
  // begin a frame is a byte without its stop bit).
  static std::string error_of(uint32_t flags) {
    if ((flags & (COSTAR_UART_FRAMING | COSTAR_UART_BREAK)) != 0) return "framing error";
    if ((flags & COSTAR_UART_PARITY) != 0) return "parity error";
    if ((flags & COSTAR_UART_OVERRUN) != 0) return "overrun";
    return (flags & COSTAR_UART_NOISE) != 0 ? "noise" : "";
  }

  void take_byte(uint8_t byte, uint32_t flags, World& world) {
    const std::string error = error_of(flags);
    switch (state_) {
      case State::Idle:
      case State::Header: return;  // not a frame's
      case State::Break:
        if (!error.empty()) return give_up(error + " in the sync byte", byte, world);
        if (byte != kSync) return give_up(std::format("sync byte 0x{:02x}", byte), byte, world);
        state_ = State::Sync;
        return;
      case State::Sync:
        if (!error.empty()) return give_up(error + " in the identifier", byte, world);
        id_ = byte & kIdMask;
        if (byte != lin_protected_id(id_)) return give_up(std::format("0x{:02x} wrong parity 0x{:02x}", id_, byte), id_, world);
        state_ = State::Response;
        data_.clear();
        wrong_.clear();
        return respond(world);
      case State::Response: break;
    }
    if (wrong_.empty() && !error.empty()) wrong_ = error + " in byte " + std::to_string(data_.size() + 1);
    data_.push_back(byte);
    const std::optional<uint8_t> length = this->length();
    if (data_.size() == 9 || (length && data_.size() == *length + 1u)) end_frame(world);
  }

  // The answer that the node has for this header, if any.
  const Frame* response() const {
    const auto once = std::ranges::find(once_, id_, &std::pair<uint8_t, Frame>::first);
    if (once != once_.end()) return &once->second;
    const auto always = responses_.find(id_);
    return always == responses_.end() ? nullptr : &always->second;
  }

  void respond(World& world) {
    const Frame* data = response();
    if (data == nullptr) return;
    Frame bytes = *data;
    bytes.push_back(lin_checksum(id_, *data, classic()));
    machine(world).send("bus", std::move(bytes));
  }

  const LinFrame* known() const {
    const auto found = std::ranges::find(spec_.frames, id_, &LinFrame::id);
    return found == spec_.frames.end() ? nullptr : &*found;
  }
  std::optional<uint8_t> length() const {
    if (const Frame* data = response()) return static_cast<uint8_t>(data->size());
    return known() != nullptr ? known()->length : std::nullopt;
  }
  bool classic() const { return known() != nullptr ? known()->classic.value_or(spec_.classic) : spec_.classic; }

  // At a break, or when the bus is silent.
  void end_frame(World& world) {
    if (state_ != State::Response) return give_up("a break without a header", 0, world);
    state_ = State::Idle;
    if (data_.empty()) return note(id_, std::format("0x{:02x} no response", id_), world);
    const uint8_t checksum = data_.back();
    data_.pop_back();
    std::string text = std::format("0x{:02x} [{}]", id_, data_.size());
    for (const uint8_t byte : data_) text += std::format(" {:02x}", byte);
    const std::optional<uint8_t> length = this->length();
    if (!wrong_.empty()) {
      text += " " + wrong_;
    } else if (length && data_.size() != *length) {
      text += std::format(" too short, of {}", *length);
    } else if (checksum != lin_checksum(id_, data_, classic())) {
      text += std::format(" wrong checksum {:02x}", checksum);
    }
    note(id_, std::move(text), world);
    drop_once(id_);
  }

  // A header went wrong.  If it was the node's own, so did the response for it.
  void give_up(std::string why, uint32_t value, World& world) {
    state_ = State::Idle;
    note(value, std::move(why), world);
    if (mine_) drop_once(*mine_);
  }

  void drop_once(uint8_t id) {
    const auto once = std::ranges::find(once_, id, &std::pair<uint8_t, Frame>::first);
    if (once != once_.end()) once_.erase(once);
    if (mine_ == id) mine_.reset();
  }

  void note(uint32_t value, std::string text, World& world) { machine(world).note("lin", value, std::move(text)); }

  const LinSpec spec_;
  uint32_t self_ = 0;
  State state_ = State::Idle;
  uint8_t id_ = 0;
  std::optional<uint8_t> mine_;                      // the node's last header, until its frame ends
  Frame data_;                                       // the response so far, with its checksum
  std::string wrong_;                                // with a byte of it
  uint64_t heard_ = 0;                               // which silence counts
  std::deque<uint8_t> headers_;                      // to send
  std::map<uint8_t, Frame> responses_;               // by identifier
  std::vector<std::pair<uint8_t, Frame>> once_;      // for the next header only
};

}  // namespace

uint8_t lin_protected_id(uint8_t id) {
  const auto bit = [id](unsigned n) { return id >> n & 1; };
  const int even = bit(0) ^ bit(1) ^ bit(2) ^ bit(4);
  const int odd = (bit(1) ^ bit(3) ^ bit(4) ^ bit(5)) ^ 1;
  return static_cast<uint8_t>((id & kIdMask) | even << 6 | odd << 7);
}

uint8_t lin_checksum(uint8_t id, const Frame& data, bool classic) {
  // Diagnostic frames (0x3C, 0x3D) have the classic one always.
  uint32_t sum = classic || (id & kIdMask) >= 0x3C ? 0 : lin_protected_id(id);
  for (const uint8_t byte : data) {
    sum += byte;
    if (sum > 0xFF) sum -= 0xFF;
  }
  return static_cast<uint8_t>(~sum);
}

std::unique_ptr<Model> make_lin_node(LinSpec spec) { return std::make_unique<LinNode>(std::move(spec)); }

std::vector<DeviceSpec> lin_devices() {
  return {{.name = "bus", .kind = DeviceKind::Channel},
          {.name = "send", .kind = DeviceKind::Channel},
          {.name = "respond", .kind = DeviceKind::Channel}};
}

}  // namespace costar

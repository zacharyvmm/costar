#include "costar/can_bus.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <format>
#include <optional>
#include <string_view>
#include <utility>

#include "costar/chance.hpp"
#include "costar_can.h"

namespace costar {

namespace {

constexpr size_t kHeader = 5;
constexpr uint32_t kExtended = 1u << 31, kRemote = 1u << 30, kFd = 1u << 29;
constexpr uint32_t kFastFlag = 0x80;  // beside the DLC

// The ends of a frame, in bits.
constexpr uint32_t kAckSlot = 1, kAckDelimiter = 1, kEndOfFrame = 7, kIntermission = 3;
constexpr uint32_t kErrorFlags = 12;  // one node's, and those it causes
constexpr uint32_t kErrorDelimiter = 8;
constexpr uint32_t kSuspension = 8;   // of an error-passive node after it sent
constexpr uint32_t kIdle = 11;        // recessive bits that say that nobody is sending
constexpr uint64_t kRecovery = 128;   // times that a node must see those to recover
constexpr uint32_t kWarning = 96, kPassive = 128, kBusOff = 256;

uint32_t identifier(const Frame& frame) {
  return uint32_t{frame[0]} << 24 | uint32_t{frame[1]} << 16 | uint32_t{frame[2]} << 8 | frame[3];
}

uint32_t big_endian(const Frame& bytes, size_t at) {
  return uint32_t{bytes[at]} << 24 | uint32_t{bytes[at + 1]} << 16 | uint32_t{bytes[at + 2]} << 8 | bytes[at + 3];
}

bool is_frame(const Frame& frame) { return frame.size() >= kHeader; }

// Counts bits as they go out, with the opposite bit that follows five equal ones
// (and counts for the next five).
class BitCounter {
 public:
  void put(uint32_t value, unsigned count) {
    for (unsigned i = count; i-- > 0;) put((value >> i & 1) != 0);
  }
  uint32_t count() const { return count_; }
  // Of the bits so far, without the stuff bits.
  uint32_t crc15() const { return crc_; }

 private:
  void put(bool bit) {
    crc_ = (crc_ << 1 & 0x7FFF) ^ (bit != ((crc_ & 0x4000) != 0) ? 0x4599u : 0u);
    ++count_;
    run_ = bit == last_ ? run_ + 1 : 1;
    last_ = bit;
    if (run_ < 5) return;
    ++count_;
    last_ = !last_;
    run_ = 1;
  }

  uint32_t count_ = 0, crc_ = 0, run_ = 0;
  bool last_ = true;
};

void put_data(BitCounter& bits, const Frame& frame) {
  for (size_t i = kHeader; i < frame.size(); ++i) bits.put(frame[i], 8);
}

CanLength fd_length(const Frame& frame) {
  const uint32_t id = identifier(frame);
  const bool switches = (frame[4] & kFastFlag) != 0;
  BitCounter bits;
  bits.put(0, 1);  // start of frame
  if ((id & kExtended) != 0) {
    bits.put(id >> 18 & 0x7FF, 11);
    bits.put(3, 2);  // SRR, IDE
    bits.put(id & 0x3'FFFF, 18);
    bits.put(0, 1);  // RRS
  } else {
    bits.put(id & 0x7FF, 11);
    bits.put(0, 2);  // RRS, IDE
  }
  bits.put(2, 2);  // FDF, a reserved bit
  bits.put(switches ? 1 : 0, 1);
  const uint32_t before = bits.count();
  bits.put(0, 1);  // ESI
  bits.put(frame[4] & 0xF, 4);
  put_data(bits, frame);
  // The stuff count and the CRC have a stuff bit first and after every 4 bits.
  const uint32_t check = 4 + (frame.size() - kHeader > 16 ? 21 : 17);
  const uint32_t after_data = check + 1 + check / 4 + /*delimiter=*/1;
  const uint32_t fast = bits.count() - before + after_data;
  const uint32_t after = kAckSlot + kAckDelimiter + kEndOfFrame + kIntermission;
  return switches ? CanLength{before, fast, after} : CanLength{before + fast + after, 0, 0};
}

// Close enough for a receiver to follow.
bool near(uint64_t a, uint64_t b) { return (a > b ? a - b : b - a) * 100 <= b; }

const char* name_of_error(uint32_t error) {
  constexpr std::array kNames{"none", "stuff", "form", "ack", "bit1", "bit0", "crc"};
  return error < kNames.size() ? kNames[error] : "?";
}

const char* name_of_state(uint32_t state) {
  constexpr std::array kNames{"active", "warning", "passive", "bus-off"};
  return state < kNames.size() ? kNames[state] : "?";
}

}  // namespace

CanLength can_length(const Frame& frame) {
  if (!is_frame(frame)) return {};
  const uint32_t id = identifier(frame);
  if ((id & kFd) != 0) return fd_length(frame);
  const uint32_t remote = (id & kRemote) != 0 ? 1 : 0;
  BitCounter bits;
  bits.put(0, 1);  // start of frame
  if ((id & kExtended) != 0) {
    bits.put(id >> 18 & 0x7FF, 11);
    bits.put(3, 2);  // SRR, IDE
    bits.put(id & 0x3'FFFF, 18);
    bits.put(remote << 2, 3);  // RTR, r1, r0
  } else {
    bits.put(id & 0x7FF, 11);
    bits.put(remote << 2, 3);  // RTR, IDE, r0
  }
  bits.put(frame[4] & 0xF, 4);
  if (remote == 0) put_data(bits, frame);
  bits.put(bits.crc15(), 15);
  return {bits.count() + /*delimiter=*/1 + kAckSlot + kAckDelimiter + kEndOfFrame + kIntermission, 0, 0};
}

uint32_t can_priority(const Frame& frame) {
  if (!is_frame(frame)) return ~0u;
  const uint32_t id = identifier(frame);
  const uint32_t remote = (id & kRemote) != 0 ? 1 : 0;
  // As the bits follow each other: 11 of the identifier, RTR or SRR, IDE, 18 more, RTR.
  if ((id & kExtended) == 0) return (id & 0x7FF) << 21 | remote << 20;
  return (id >> 18 & 0x7FF) << 21 | 1u << 20 | 1u << 19 | (id & 0x3'FFFF) << 1 | remote;
}

std::string describe_can(const Frame& frame) {
  if (!is_frame(frame)) return "a malformed frame";
  const uint32_t id = identifier(frame);
  std::string out = (id & kExtended) != 0 ? std::format("{:08x}", id & 0x1FFF'FFFF) : std::format("{:03x}", id & 0x7FF);
  if ((id & kFd) != 0) out += (frame[4] & kFastFlag) != 0 ? " fd brs" : " fd";
  if ((id & kRemote) != 0) return out + std::format(" remote [{}]", frame[4] & 0xF);
  out += std::format(" [{}]", frame.size() - kHeader);
  for (size_t i = kHeader; i < frame.size(); ++i) out += std::format(" {:02x}", frame[i]);
  return out;
}

std::string describe_can_message(uint32_t flags, const Frame& message) {
  const uint32_t kind = COSTAR_CAN_KIND(flags);
  switch (kind) {
    case COSTAR_CAN_JOIN:
      if (message.size() < COSTAR_CAN_JOIN_SIZE) return "join";
      return std::format("join {}{}", big_endian(message, 0), (message[8] & COSTAR_CAN_JOIN_SILENT) != 0 ? " silent" : "");
    case COSTAR_CAN_LEAVE: return "leave";
    case COSTAR_CAN_WITHDRAW: return "withdraw";
    case COSTAR_CAN_RECOVER: return "recover";
    default: break;
  }
  if (message.size() < COSTAR_CAN_NEWS_SIZE) return "message " + std::to_string(kind);
  std::string what;
  switch (kind) {
    case COSTAR_CAN_SENT: what = "sent"; break;
    case COSTAR_CAN_LOST: what = "lost arbitration"; break;
    case COSTAR_CAN_FAILED: what = std::string("error ") + name_of_error(message[1]); break;
    case COSTAR_CAN_NEWS: what = "state"; break;
    case COSTAR_CAN_WITHDRAWN: what = "withdrawn"; break;
    default: what = "message " + std::to_string(kind);
  }
  return std::format("{} {} tec={} rec={}", what, name_of_state(message[0]), message[2], message[3]);
}

CanBus::CanBus(CanWire wire)
    : wire_(std::move(wire)),
      nodes_(wire_.endpoints.size()),
      spoilt_(wire_.endpoints.size()),
      deaf_(wire_.endpoints.size()) {}

// ── Time ──────────────────────────────────────────────────────────────

Time CanBus::nominal(uint64_t bits) const { return bits * 1'000'000'000 / wire_.bits_per_second; }

Time CanBus::time_of(const CanLength& length, uint32_t bits) const {
  const uint32_t fast = std::min(bits - std::min(bits, length.before), length.fast);
  return nominal(bits - fast) + uint64_t{fast} * 1'000'000'000 / data_rate();
}

Time CanBus::next() const {
  if (phase_ == Phase::Sending) return ends_;
  Time next = kNever;
  for (const Node& node : nodes_) next = std::min(next, recovers_at(node));
  // Whoever has recovered by the start of a frame takes part in it, also where one
  // follows another and the bus is never idle.
  return phase_ == Phase::Arbitrating && next > start_ ? start_ + nominal(1) : next;
}

void CanBus::step(Time now) {
  const Time next = this->next();
  if (now < next) return;
  if (phase_ == Phase::Sending) return finish(now);
  if (phase_ == Phase::Arbitrating && next > start_) return start();
  for (size_t n = 0; n < nodes_.size(); ++n) {
    if (recovers_at(nodes_[n]) <= now) recover(n, now);
  }
  arrange();
}

// ── What nodes do ─────────────────────────────────────────────────────

void CanBus::restart(size_t node, bool plain, Time at) {
  nodes_[node] = {};
  nodes_[node].member = plain;
  nodes_[node].listens_from = phase_ == Phase::Sending ? kNever : std::max(at, idle_from_) + nominal(kIdle);
}

void CanBus::hear(size_t n, const Frame& frame, uint32_t flags, Time at) {
  Node& node = nodes_[n];
  const uint32_t slot = COSTAR_CAN_SLOT(flags);
  switch (COSTAR_CAN_KIND(flags)) {
    case 0:
      if (!node.member || !is_frame(frame)) return;
      node.offers.push_back({.frame = frame, .slot = COSTAR_CAN_NO_SLOT, .at = at, .plain = true});
      break;
    case COSTAR_CAN_JOIN: {
      if (frame.size() < COSTAR_CAN_JOIN_SIZE) return;
      if (!node.member) node.listens_from = phase_ == Phase::Sending ? kNever : std::max(at, idle_from_) + nominal(kIdle);
      node.member = node.joined = true;
      node.bit_rate = big_endian(frame, 0);
      node.data_bit_rate = big_endian(frame, 4);
      node.has_fd = node.data_bit_rate != 0;
      node.silent = (frame[8] & COSTAR_CAN_JOIN_SILENT) != 0;
      node.in_order = (frame[8] & COSTAR_CAN_JOIN_FIFO) != 0;
      node.sends_from = std::max(node.sends_from, at);
      begin_recovery(node, at);
      break;
    }
    case COSTAR_CAN_LEAVE:
      node.member = node.joined = false;
      node.offers.clear();
      break;
    case COSTAR_CAN_OFFER:
      if (!node.joined || !is_frame(frame)) return;
      node.offers.push_back({.frame = frame, .slot = slot, .at = at, .one_shot = (flags & COSTAR_CAN_ONE_SHOT) != 0});
      break;
    case COSTAR_CAN_WITHDRAW: {
      const auto offer = std::ranges::find_if(node.offers, [&](const Offer& o) { return !o.plain && o.slot == slot; });
      if (offer == node.offers.end()) return;  // it got through meanwhile
      if (offer->on_bus) {
        offer->withdrawn = true;
        return;
      }
      node.offers.erase(offer);
      tell(n, COSTAR_CAN_WITHDRAWN, slot, COSTAR_CAN_ERROR_NONE, at + shortest_transit());
      break;
    }
    case COSTAR_CAN_RECOVER: begin_recovery(node, at); break;
    case COSTAR_CAN_RESET: restart(n, (flags & COSTAR_CAN_PLAIN) != 0, at); break;
    default: return;
  }
  if (phase_ != Phase::Sending) arrange();
}

void CanBus::begin_recovery(Node& node, Time at) {
  if (!node.bus_off || node.recovering) return;
  node.recovering = true;
  node.recovery_left = kRecovery;
  node.recovery_from = std::max(at, idle_from_);
}

// If the bus stays idle.
Time CanBus::recovers_at(const Node& node) const {
  return node.recovering ? node.recovery_from + nominal(node.recovery_left * kIdle) : kNever;
}

void CanBus::recover(size_t n, Time at) {
  Node& node = nodes_[n];
  node.bus_off = node.recovering = false;
  node.tec = node.rec = 0;
  node.sends_from = at;
  tell(n, COSTAR_CAN_NEWS, COSTAR_CAN_NO_SLOT, COSTAR_CAN_ERROR_NONE, at);
}

// ── Frames ────────────────────────────────────────────────────────────

CanBus::Offer* CanBus::offer_on_bus(Node& node) {
  const auto offer = std::ranges::find(node.offers, true, &Offer::on_bus);
  return offer == node.offers.end() ? nullptr : &*offer;
}

CanBus::Offer* CanBus::best_offer(Node& node, Time before) const {
  Offer* best = nullptr;
  for (Offer& offer : node.offers) {
    if (offer.at >= before) break;
    if (best == nullptr || (!node.in_order && can_priority(offer.frame) < can_priority(best->frame))) best = &offer;
  }
  return best;
}

Time CanBus::ready_at(const Node& node) const {
  if (!takes_part(node) || node.silent || node.offers.empty()) return kNever;
  return std::max({idle_from_, node.listens_from, node.sends_from, node.offers.front().at});
}

// The next frame starts when the bus is free and somebody has one.
void CanBus::arrange() {
  start_ = kNever;
  for (const Node& node : nodes_) start_ = std::min(start_, ready_at(node));
  phase_ = start_ == kNever ? Phase::Idle : Phase::Arbitrating;
}

double CanBus::draw(size_t fault, uint64_t what) const { return chance({wire_.seed, 0xCA, frames_, fault, what}); }

bool CanBus::fits(const Node& node, const Frame& frame) const {
  if (node.bit_rate != 0 && !near(node.bit_rate, wire_.bits_per_second)) return false;
  return node.has_fd || (identifier(frame) & kFd) == 0;
}

bool CanBus::fits_after_switch(const Node& node, const Frame& frame) const {
  const bool switches = (identifier(frame) & kFd) != 0 && (frame[4] & kFastFlag) != 0;
  return !switches || node.data_bit_rate == 0 || near(node.data_bit_rate, data_rate());
}

// The bit in which nodes could still join in has passed: who wins, and what
// becomes of the frame.
void CanBus::start() {
  const Time others_until = start_ + nominal(1);
  uint32_t first = ~0u;
  std::vector<std::pair<uint32_t, Offer*>> contenders;
  for (uint32_t n = 0; n < nodes_.size(); ++n) {
    if (ready_at(nodes_[n]) >= others_until) continue;
    Offer* offer = best_offer(nodes_[n], others_until);
    contenders.emplace_back(n, offer);
    first = std::min(first, can_priority(offer->frame));
  }
  ++frames_;
  phase_ = Phase::Sending;
  senders_.clear();
  std::optional<uint32_t> error;  // that all see
  uint32_t error_bit = 0;
  const auto goes_wrong = [&](uint32_t what, uint32_t bit) {
    if (error && error_bit <= bit) return;
    error = what;
    error_bit = bit;
  };
  constexpr uint32_t kEarly = 20;  // the 6 equal bits that make a mess of an identifier
  constexpr uint32_t kSoon = 6;    // the same, after the bit rate has changed
  for (const auto& [n, offer] : contenders) {
    const uint32_t differs = can_priority(offer->frame) ^ first;
    if (differs != 0) {
      const auto bit = static_cast<uint32_t>(std::countl_zero(differs)) + 2;  // the start of frame comes first
      const bool over = offer->one_shot;
      tell(n, COSTAR_CAN_LOST, offer->slot, COSTAR_CAN_ERROR_NONE, start_ + nominal(std::max(kArbitration, bit)),
           over ? COSTAR_CAN_OVER : 0);
      if (over) nodes_[n].offers.erase(nodes_[n].offers.begin() + (offer - &nodes_[n].offers.front()));
      continue;
    }
    if (senders_.empty()) frame_ = offer->frame;
    if (offer->frame != frame_) goes_wrong(COSTAR_CAN_ERROR_BIT1, kArbitration + kEarly);
    if (!fits(nodes_[n], frame_)) goes_wrong(COSTAR_CAN_ERROR_BIT0, kEarly);
    if (!fits_after_switch(nodes_[n], frame_)) goes_wrong(COSTAR_CAN_ERROR_BIT0, can_length(frame_).before + kSoon);
    offer->on_bus = true;
    senders_.push_back(n);
  }

  const CanLength length = can_length(frame_);
  const uint32_t total = length.total();
  const uint32_t acknowledged = total - kIntermission - kEndOfFrame - kAckDelimiter;
  bool repeated = false;
  std::ranges::fill(spoilt_, 0);
  std::ranges::fill(deaf_, 0);
  for (size_t f = 0; f < wire_.faults.size(); ++f) {
    const auto& [fault, nodes] = wire_.faults[f];
    if (!fault.applies(frame_, start_)) continue;
    double probability = fault.probability.value_or(1);
    // A frame with any bit flipped is spoilt; `bits` of 0 is a rate instead.
    if (fault.kind == WireFault::Kind::Flip && fault.bits == 0) probability *= 1 - std::pow(1 - fault.bit_rate, total);
    if (draw(f, 0) >= probability) continue;
    switch (fault.kind) {
      case WireFault::Kind::Corrupt:
      case WireFault::Kind::Flip: {
        for (const uint32_t n : nodes) spoilt_[n] = 1;
        if (!nodes.empty()) break;
        const uint32_t from = kArbitration + 1;
        const auto bit = from + static_cast<uint32_t>(draw(f, 1) * static_cast<double>(acknowledged - from));
        goes_wrong(draw(f, 2) < 0.5 ? COSTAR_CAN_ERROR_BIT0 : COSTAR_CAN_ERROR_BIT1, bit);
        break;
      }
      case WireFault::Kind::Drop:
        for (const uint32_t n : nodes) deaf_[n] = 1;
        if (nodes.empty()) std::ranges::fill(deaf_, 1);
        break;
      case WireFault::Kind::Duplicate: repeated = true; break;
      case WireFault::Kind::Delay:
      case WireFault::Kind::Line: break;  // the parser refuses them
    }
  }

  bool heard = false;
  for (uint32_t n = 0; n < nodes_.size(); ++n) {
    const Node& node = nodes_[n];
    const bool sends = std::ranges::find(senders_, n) != senders_.end();
    if (sends || !takes_part(node) || node.listens_from > start_ || deaf_[n] != 0) continue;
    const bool is_passive = state_of(node) == COSTAR_CAN_STATE_PASSIVE;
    const bool follows = this->follows(node, frame_);
    if (!follows) spoilt_[n] = 1;
    if (node.silent) continue;  // it neither objects nor acknowledges
    if (!follows) {
      // Its error flags are what the others can't make sense of.
      if (!is_passive) goes_wrong(COSTAR_CAN_ERROR_BIT1, fits(node, frame_) ? length.before + kSoon : kEarly);
    } else if (spoilt_[n] != 0) {
      if (!is_passive) goes_wrong(COSTAR_CAN_ERROR_FORM, acknowledged + kAckDelimiter);
    } else {
      heard = true;
    }
  }
  // Nodes that heard it well acknowledge it before one that didn't objects.
  if (!heard && (!error || error_bit >= acknowledged)) {
    error.reset();
    goes_wrong(COSTAR_CAN_ERROR_ACK, acknowledged);
    outcome_ = Outcome::Unacknowledged;
  } else if (error) {
    outcome_ = Outcome::Bad;
  } else {
    outcome_ = repeated ? Outcome::Repeated : Outcome::Good;
    if (repeated) error = COSTAR_CAN_ERROR_FORM;
  }
  error_ = error.value_or(COSTAR_CAN_ERROR_NONE);
  const bool whole = outcome_ == Outcome::Good || outcome_ == Outcome::Repeated;
  ends_ = start_ + (whole ? time_of(length, total - kIntermission) : time_of(length, error_bit) + nominal(kErrorFlags));
}

// All nodes know what became of the frame.
void CanBus::finish(Time now) {
  const bool whole = outcome_ == Outcome::Good || outcome_ == Outcome::Repeated;
  idle_from_ = now + nominal(outcome_ == Outcome::Good       ? kIntermission
                             : outcome_ == Outcome::Repeated ? kErrorFlags + kErrorDelimiter + kIntermission
                                                             : kErrorDelimiter + kIntermission);
  for (Node& node : nodes_) {
    if (node.recovering && node.recovery_from < start_) {
      node.recovery_left -= std::min(node.recovery_left, (start_ - node.recovery_from) / std::max<Time>(nominal(kIdle), 1));
    }
    // The end of a frame is another 11 recessive bits.
    if (node.recovering) node.recovery_left -= std::min<uint64_t>(node.recovery_left, 1);
    node.recovery_from = idle_from_;
    if (node.listens_from == kNever) node.listens_from = idle_from_;
  }
  for (uint32_t n = 0; n < nodes_.size(); ++n) {
    Node& node = nodes_[n];
    if (std::ranges::find(senders_, n) != senders_.end()) {
      if (outcome_ != Outcome::Good) {
        frame_failed(n, now);
        continue;
      }
      if (node.tec > 0) --node.tec;
      if (state_of(node) == COSTAR_CAN_STATE_PASSIVE) node.sends_from = idle_from_ + nominal(kSuspension);
      const Offer* offer = offer_on_bus(node);
      if (offer == nullptr) continue;  // it left the bus meanwhile
      const uint32_t slot = offer->slot;
      node.offers.erase(node.offers.begin() + (offer - &node.offers.front()));
      tell(n, COSTAR_CAN_SENT, slot, COSTAR_CAN_ERROR_NONE, now);
      continue;
    }
    if (!takes_part(node) || node.listens_from > start_ || deaf_[n] != 0) continue;
    const bool spoilt = spoilt_[n] != 0;
    if (whole && !spoilt) {
      frame_arrives(n, now);
    } else if (!node.silent && outcome_ != Outcome::Unacknowledged) {
      // Whoever sees an error first also sees the others' flags after its own.
      const bool passive = state_of(node) == COSTAR_CAN_STATE_PASSIVE;
      if (spoilt && passive && !follows(node, frame_)) continue;
      node.rec = std::min(node.rec + (spoilt && !passive ? 9 : 1), kBusOff - 1);
      tell(n, COSTAR_CAN_FAILED, COSTAR_CAN_NO_SLOT, spoilt ? COSTAR_CAN_ERROR_CRC : COSTAR_CAN_ERROR_STUFF, now);
    }
  }
  arrange();
}

void CanBus::frame_arrives(size_t n, Time now) {
  Node& node = nodes_[n];
  deliver(n, frame_, now);
  if (node.silent || node.rec == 0) return;
  node.rec = node.rec >= kPassive ? kPassive - 1 : node.rec - 1;
  tell(n, COSTAR_CAN_NEWS, COSTAR_CAN_NO_SLOT, COSTAR_CAN_ERROR_NONE, now);
}

void CanBus::frame_failed(uint32_t n, Time now) {
  Node& node = nodes_[n];
  // An error-passive node that is alone counts no further, or it would turn
  // itself off.
  const bool alone = outcome_ == Outcome::Unacknowledged && state_of(node) == COSTAR_CAN_STATE_PASSIVE;
  if (!alone) node.tec += 8;
  if (state_of(node) == COSTAR_CAN_STATE_PASSIVE) node.sends_from = idle_from_ + nominal(kSuspension);
  if (node.tec >= kBusOff) {
    node.bus_off = true;
    // A plain device has nobody to ask for it.
    if (!node.joined) begin_recovery(node, idle_from_);
  }
  Offer* offer = offer_on_bus(node);
  if (offer == nullptr) return;  // it left the bus meanwhile
  const bool over = offer->one_shot || offer->withdrawn;
  tell(n, COSTAR_CAN_FAILED, offer->slot, error_, now, over ? COSTAR_CAN_OVER : 0);
  offer->on_bus = false;
  if (over) node.offers.erase(node.offers.begin() + (offer - &node.offers.front()));
}

// ── Telling them ──────────────────────────────────────────────────────

uint32_t CanBus::state_of(const Node& node) const {
  if (node.bus_off) return COSTAR_CAN_STATE_BUS_OFF;
  const uint32_t worst = std::max(node.tec, node.rec);
  return worst >= kPassive ? COSTAR_CAN_STATE_PASSIVE : worst >= kWarning ? COSTAR_CAN_STATE_WARNING : COSTAR_CAN_STATE_ACTIVE;
}

void CanBus::tell(size_t n, uint32_t kind, uint32_t slot, uint32_t error, Time at, uint32_t more) {
  const Node& node = nodes_[n];
  if (!node.joined) return;
  const auto shown = [](uint32_t counter) { return static_cast<uint8_t>(std::min(counter, 255u)); };
  Frame news{static_cast<uint8_t>(state_of(node)), static_cast<uint8_t>(error), shown(node.tec), shown(node.rec)};
  deliveries_.push_back({at, wire_.endpoints[n], std::move(news), COSTAR_CAN_FLAGS(kind, slot) | more});
}

void CanBus::deliver(size_t n, const Frame& frame, Time at) { deliveries_.push_back({at, wire_.endpoints[n], frame, 0}); }

// ── Snapshots ─────────────────────────────────────────────────────────

void CanBus::state(target::StateIo& io) {
  for (Node& node : nodes_) {
    io(node.member, node.joined, node.silent, node.in_order, node.has_fd, node.bit_rate, node.data_bit_rate, node.tec,
       node.rec, node.bus_off, node.recovering, node.recovery_left, node.recovery_from, node.listens_from, node.sends_from);
    const size_t offers = io.count(node.offers.size());
    if (io.restoring()) node.offers.resize(offers);
    for (Offer& offer : node.offers) {
      io(offer.frame, offer.slot, offer.at, offer.one_shot, offer.plain, offer.withdrawn, offer.on_bus);
    }
  }
  io(phase_, idle_from_, start_, ends_, frames_, senders_, frame_, outcome_, error_, spoilt_, deaf_);
}

}  // namespace costar

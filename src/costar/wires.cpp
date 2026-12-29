#include "costar/wires.hpp"

#include <algorithm>
#include <ranges>
#include <set>
#include <utility>

#include "costar/chance.hpp"
#include "costar/usb_packets.hpp"
#include "costar_radio.h"
#include "costar_uart.h"

namespace costar {

namespace {

// An unsigned 128-bit number as two 64-bit halves: 32-bit hosts have no
// 128-bit integers.
struct Wide {
  uint64_t hi, lo;
};

// a * b, exactly, from 32-bit halves.
Wide multiply(uint64_t a, uint64_t b) {
  const uint64_t a_lo = a & 0xffffffff, a_hi = a >> 32, b_lo = b & 0xffffffff, b_hi = b >> 32;
  const uint64_t low = a_lo * b_lo, cross1 = a_lo * b_hi, cross2 = a_hi * b_lo;
  const uint64_t mid = (low >> 32) + (cross1 & 0xffffffff) + (cross2 & 0xffffffff);
  return {.hi = a_hi * b_hi + (cross1 >> 32) + (cross2 >> 32) + (mid >> 32), .lo = (mid << 32) | (low & 0xffffffff)};
}

// n / d and n % d, for d > 0 and a quotient that fits in 64 bits (n.hi < d):
// long division, bit by bit, with the remainder left in n.hi.
std::pair<uint64_t, uint64_t> divide(Wide n, uint64_t d) {
  uint64_t quotient = 0;
  for (int bit = 0; bit < 64; ++bit) {
    const bool carry = n.hi >> 63;
    n.hi = n.hi << 1 | n.lo >> 63;
    n.lo <<= 1;
    quotient <<= 1;
    if (carry || n.hi >= d) {
      n.hi -= d;
      quotient |= 1;
    }
  }
  return {quotient, n.hi};
}

// How long so many bits take, rounded up to a whole ns (kNever if that is not
// representable).
Time time_of(Wide bits, uint64_t bits_per_second) {
  if (bits_per_second == 0) return 0;
  // ceil(bits * 10^9 / bits_per_second) ns, where bits takes up to 96 bits.
  // In whole seconds and a remainder, bits = seconds * bits_per_second + rest,
  // that is seconds * 10^9 + ceil(rest * 10^9 / bits_per_second), with
  // rest < bits_per_second.
  if (bits.hi >= bits_per_second) return kNever;  // 2^64 s or more
  const auto [seconds, rest] = divide(bits, bits_per_second);
  const auto [ns, ns_rest] = divide(multiply(rest, 1'000'000'000), bits_per_second);  // ns < 10^9
  uint64_t whole;
  if (__builtin_mul_overflow(seconds, uint64_t{1'000'000'000}, &whole)) return kNever;
  return time_add(whole, ns + (ns_rest != 0));
}

}  // namespace

bool Wire::attaches(const Endpoint& endpoint) const {
  return std::ranges::find(endpoints, endpoint) != endpoints.end();
}

bool WireFault::applies(const Frame& frame, Time sent) const {
  if (sent < from || sent >= until || frame.size() < match.size()) return false;
  return std::ranges::equal(match, frame | std::views::take(match.size()));
}

double Wire::draw(size_t sender, size_t fault, size_t piece, size_t bit) const {
  uint64_t wire = 0;
  for (const Endpoint& endpoint : endpoints) wire = hashed({wire, endpoint.machine, hashed_name(endpoint.device)});
  return chance({seed, wire, sender, sent_by[sender], fault, piece, bit});
}

std::optional<std::vector<Delivery>> Wire::transmit(const Endpoint& from, Frame frame, Time now, uint32_t flags,
                                                    size_t* lost) {
  if (radio) return transmit_by_radio(from, frame, now);
  const bool spared = usb && usb::is_line_state(frame);
  const bool by_chance = !spared && std::ranges::any_of(faults, [](const WireFault& fault) { return !fault.certain(); });
  const Frame whole = by_chance ? frame : Frame{};
  Time delay = 0;
  bool twice = false;
  if (!faults.empty() && !spared) {
    const Frame sent = frame;  // faults match the frame as it was sent
    for (const WireFault& fault : faults) {
      if (!fault.certain() || !fault.applies(sent, now)) continue;
      switch (fault.kind) {
        case WireFault::Kind::Drop: return std::nullopt;
        case WireFault::Kind::Corrupt:
          if (!frame.empty()) frame[0] = ~frame[0];
          break;
        case WireFault::Kind::Delay: delay = time_add(delay, fault.delay); break;
        case WireFault::Kind::Duplicate: twice = true; break;
        case WireFault::Kind::Flip:
        case WireFault::Kind::Line: break;  // never certain
      }
    }
  }

  struct Piece {
    Frame frame;
    uint32_t flags = 0;
    Time delay = 0;
    bool lost = false;
  };
  std::vector<Piece> pieces;
  if (byte_stream) {
    for (uint8_t byte : frame) pieces.push_back({{byte}, flags, delay});
  } else {
    pieces.push_back({std::move(frame), flags, delay});
  }
  if (twice) {
    const std::vector<Piece> once = pieces;
    pieces.insert(pieces.end(), once.begin(), once.end());
  }
  if (by_chance) {
    const auto sender = static_cast<size_t>(std::ranges::find(endpoints, from) - endpoints.begin());
    sent_by.resize(endpoints.size());
    ++sent_by[sender];
    std::vector<Piece> after;
    for (size_t p = 0; p < pieces.size(); ++p) {
      Piece piece = std::move(pieces[p]);
      bool again = false;
      for (size_t f = 0; f < faults.size(); ++f) {
        const WireFault& fault = faults[f];
        if (fault.certain() || !fault.applies(whole, now) || draw(sender, f, p) >= fault.probability.value_or(1)) continue;
        switch (fault.kind) {
          case WireFault::Kind::Drop: piece.lost = true; break;
          case WireFault::Kind::Corrupt:
            if (!piece.frame.empty()) piece.frame[0] = ~piece.frame[0];
            break;
          case WireFault::Kind::Delay: piece.delay = time_add(piece.delay, fault.delay); break;
          case WireFault::Kind::Duplicate: again = true; break;
          case WireFault::Kind::Line:
            piece.flags |= fault.line;
            if ((fault.line & COSTAR_UART_BREAK) != 0) piece.frame.assign(1, 0);
            break;
          case WireFault::Kind::Flip: {
            const size_t bits = 8 * piece.frame.size();
            std::set<size_t> flipped;
            for (size_t bit = 0; bit < bits && fault.bit_rate > 0; ++bit) {
              if (draw(sender, f, p, bit + 1) < fault.bit_rate) flipped.insert(bit);
            }
            for (size_t n = 1; flipped.size() < std::min<size_t>(fault.bits, bits); ++n) {
              flipped.insert(static_cast<size_t>(draw(sender, f, p, n) * static_cast<double>(bits)));
            }
            for (const size_t bit : flipped) piece.frame[bit / 8] ^= static_cast<uint8_t>(1u << bit % 8);
            break;
          }
        }
      }
      after.push_back(piece);
      if (again) after.push_back(std::move(piece));
    }
    pieces = std::move(after);
  }

  // Each piece occupies the transmitter (or the whole medium) while it is sent.
  std::vector<Delivery> deliveries;
  Time& busy = busy_until(from);
  size_t arriving = 0;
  for (const Piece& piece : pieces) {
    const Time start = std::max(now, busy);
    // A break may be longer than a byte, and its stop bit follows.
    const uint32_t low = (piece.flags & COSTAR_UART_BREAK) != 0 ? COSTAR_UART_BREAK_LENGTH(piece.flags) : 0;
    const Time takes = low > bits_per_byte ? time_of({0, uint64_t{low} + 1}, bits_per_second)
                                           : transmission_time(piece.frame.size());
    busy = time_add(start, takes);
    if (piece.lost) {
      if (lost != nullptr) *lost += piece.frame.size();
      continue;
    }
    ++arriving;
    for (const Endpoint& to : endpoints) {
      if (echo || to != from) deliveries.push_back({time_add(time_add(busy, latency), piece.delay), to, piece.frame, piece.flags});
    }
  }
  if (arriving == 0 && !pieces.empty()) return std::nullopt;
  return deliveries;
}

std::optional<std::vector<Delivery>> Wire::transmit_by_radio(const Endpoint& from, const Frame& frame, Time now) {
  const auto sender = static_cast<size_t>(std::ranges::find(endpoints, from) - endpoints.begin());
  const bool is_packet = frame.size() >= COSTAR_RADIO_HEADER && frame[0] == COSTAR_RADIO_PACKET;
  bool spoiled = false;
  if (is_packet) {
    radio->sent.resize(endpoints.size());
    ++radio->sent[sender];
    const Frame packet(frame.begin() + COSTAR_RADIO_HEADER, frame.end());
    for (size_t f = 0; f < faults.size(); ++f) {
      const WireFault& fault = faults[f];
      if (!fault.applies(packet, now)) continue;
      if (fault.probability && chance({seed, radio->seed, sender, radio->sent[sender], f}) >= *fault.probability) continue;
      if (fault.kind == WireFault::Kind::Drop) return std::nullopt;
      if (fault.kind == WireFault::Kind::Corrupt) spoiled = true;
    }
  }
  std::vector<Delivery> deliveries;
  for (size_t to = 0; to < endpoints.size(); ++to) {
    if (to == sender) continue;
    std::optional<Frame> heard = radio->pass(frame, sender, to, spoiled);
    if (heard) deliveries.push_back({time_add(now, latency), endpoints[to], std::move(*heard)});
  }
  if (deliveries.empty()) return std::nullopt;
  return deliveries;
}

Time Wire::transmission_time(uint64_t bytes) const {
  return time_of(multiply(bytes, bits_per_byte), bits_per_second);
}

Time& Wire::busy_until(const Endpoint& sender) {
  if (shared_medium) return medium_busy_until;
  for (auto& [endpoint, until] : sender_busy_until) {
    if (endpoint == sender) return until;
  }
  return sender_busy_until.emplace_back(sender, 0).second;
}

}  // namespace costar

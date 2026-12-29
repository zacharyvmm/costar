#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <utility>
#include <vector>

#include "costar/devices.hpp"
#include "costar/target/state_io.hpp"
#include "costar/time.hpp"
#include "costar/wires.hpp"

namespace costar {

// The bits a CAN frame (costar_can.h) takes on the bus, from its first to the
// end of the intermission after it, stuff bits included.
struct CanLength {
  uint32_t before = 0;  // at the nominal bit rate, up to a bit rate switch
  uint32_t fast = 0;    // at the data bit rate
  uint32_t after = 0;   // at the nominal bit rate again

  uint32_t total() const { return before + fast + after; }
};
CanLength can_length(const Frame& frame);
// Which of two frames that start together goes on: the one with the lower number.
uint32_t can_priority(const Frame& frame);
// "0x123 [2] 01 02", "0x12345678x fd [16] ...", for records.
std::string describe_can(const Frame& frame);
// A message between a controller and its bus: "join 500000", "error ack, tec 8, rec 0".
std::string describe_can_message(uint32_t flags, const Frame& message);

// What goes wrong on a CAN bus.  Of a WireFault, Corrupt and Flip spoil a bit
// for everyone: the sender notices, and sends an error frame.  Drop: nobody
// hears the frame.  Duplicate spoils its very last bit, after the receivers took
// it: the sender sends it again.
struct CanFault {
  WireFault fault;
  // Only these nodes: of theirs alone a bit is spoilt (they send the error frame),
  // or they alone don't hear it.  Empty: all.
  std::vector<uint32_t> nodes = {};
};

// A CAN bus as a scenario describes it.
struct CanWire {
  std::string name = {};
  std::vector<Endpoint> endpoints;
  uint64_t bits_per_second = 0;
  uint64_t data_bits_per_second = 0;  // of CAN FD frames that switch; 0: the same
  uint64_t seed = 0;
  std::vector<CanFault> faults = {};
};

// A CAN bus at run time: which frame is on it, and each controller's error
// counters.  Hears what controllers say (costar_can.h) and says what they hear.
//
// It is exact to a bit where firmware can tell: who wins, when frames end, what
// the counters count.  Error frames are as long as they are when everybody joins
// in, and the bits within a frame are not simulated.
class CanBus {
 public:
  explicit CanBus(CanWire wire);

  const CanWire& wire() const { return wire_; }
  // What a node does at a time is felt nowhere before this has passed: the
  // arbitration of a base identifier, less the bit in which others may still join.
  Time shortest_transit() const { return nominal(kArbitration - 1); }

  // `node` (an index of the wire's endpoints) will join by itself, and isn't on the
  // bus before.
  void expect_to_join(size_t node) { nodes_[node].member = false; }
  // A frame or message from it.  In the order of time.
  void hear(size_t node, const Frame& frame, uint32_t flags, Time at);
  // When something happens on the bus next, and to have it happen.
  Time next() const;
  void step(Time now);
  // What is to be delivered since this was last asked.
  std::vector<Delivery> take_deliveries() { return std::exchange(deliveries_, {}); }

  void state(target::StateIo& io);

 private:
  static constexpr uint32_t kArbitration = 12;  // the start of frame and a base identifier

  struct Offer {
    Frame frame;
    uint32_t slot = 0;
    Time at = 0;
    bool one_shot = false;
    bool plain = false;  // from a node that isn't told
    bool withdrawn = false;
    bool on_bus = false;
  };
  struct Node {
    bool member = true;   // on the bus: joined, or a device that never does
    bool joined = false;
    bool silent = false;
    bool in_order = false;
    bool has_fd = true;
    uint64_t bit_rate = 0;       // 0: whatever the bus has
    uint64_t data_bit_rate = 0;  // of frames that switch; 0: the same
    uint32_t tec = 0, rec = 0;
    bool bus_off = false;
    bool recovering = false;
    uint64_t recovery_left = 0;  // how many times the bus must still be idle for 11 bits
    Time recovery_from = 0;      // since when that is counted
    Time listens_from = 0;       // it needs 11 recessive bits to find its place
    Time sends_from = 0;
    std::deque<Offer> offers;
  };
  enum class Phase : uint8_t { Idle, Arbitrating, Sending };
  enum class Outcome : uint8_t { Good, Repeated, Bad, Unacknowledged };

  Time nominal(uint64_t bits) const;
  uint64_t data_rate() const { return wire_.data_bits_per_second != 0 ? wire_.data_bits_per_second : wire_.bits_per_second; }
  // From a frame's start to the end of its bit number `bits`.
  Time time_of(const CanLength& length, uint32_t bits) const;
  // Whether the node can make sense of the frame up to a switch of the bit rate,
  // and after it.
  bool fits(const Node& node, const Frame& frame) const;
  bool fits_after_switch(const Node& node, const Frame& frame) const;
  bool follows(const Node& node, const Frame& frame) const { return fits(node, frame) && fits_after_switch(node, frame); }
  bool takes_part(const Node& node) const { return node.member && !node.bus_off; }
  uint32_t state_of(const Node& node) const;

  static Offer* offer_on_bus(Node& node);
  Offer* best_offer(Node& node, Time before) const;
  Time ready_at(const Node& node) const;
  void arrange();
  void start();
  void finish(Time now);
  void frame_failed(uint32_t node, Time now);
  void frame_arrives(size_t node, Time now);
  void restart(size_t node, bool plain, Time at);
  void begin_recovery(Node& node, Time at);
  void recover(size_t node, Time at);
  Time recovers_at(const Node& node) const;
  double draw(size_t fault, uint64_t what) const;
  void tell(size_t node, uint32_t kind, uint32_t slot, uint32_t error, Time at, uint32_t more = 0);
  void deliver(size_t node, const Frame& frame, Time at);

  CanWire wire_;
  std::vector<Node> nodes_;
  std::vector<Delivery> deliveries_;

  Phase phase_ = Phase::Idle;
  Time idle_from_ = 0;            // the end of the last intermission
  Time start_ = 0;                // of the frame that is on the bus, or about to be
  Time ends_ = 0;                 // when its fate is known to all
  uint64_t frames_ = 0;           // that were started
  std::vector<uint32_t> senders_;  // which nodes send it: one, or several that send the same
  Frame frame_;
  Outcome outcome_ = Outcome::Good;
  uint32_t error_ = 0;             // what the senders see go wrong (COSTAR_CAN_ERROR_*)
  std::vector<uint8_t> spoilt_;    // which nodes see an error of their own
  std::vector<uint8_t> deaf_;
};

}  // namespace costar

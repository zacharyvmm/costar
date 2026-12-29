#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "costar/target/stm32/model.hpp"

namespace costar::target::stm32 {

// A peripheral that wants to know when the DMA has made the last transfer of its request.
class DmaUser {
 public:
  virtual void dma_done() = 0;

 protected:
  ~DmaUser() = default;
};

// What a peripheral's request lines lead to: a DMA controller whose streams
// serve fixed requests, or a multiplexer (DMAMUX) in front of one.
class DmaController : public Model {
 public:
  struct Route {
    unsigned stream;
    unsigned channel;
  };
  // Where the request `name` goes.
  virtual std::vector<Route> routes(std::string_view request) const = 0;

  // A request line of a peripheral.  A level is served for as long as it is
  // high; a pulse once, and only if its stream is running.
  virtual void set_request(Route route, bool level) = 0;
  virtual void pulse_request(Route route) = 0;
  // Items left if this request's stream is running, else 0.
  virtual uint32_t remaining(Route route) const = 0;
  // This request's stream goes on by itself after its last item (circular).
  virtual bool repeats(Route route) const { return (void)route, false; }
  // The peripheral that controls the flow (SDIO) sent its last item.
  virtual void finish(Route route) { (void)route; }

  // From Model::connect(): `user` hears of every transfer that this request completes, right
  // after its last item is where it goes, but not of one that a bus error ends.
  void tell_when_done(Route route, DmaUser& user) { users_.push_back({route, &user}); }

 protected:
  using Model::Model;
  // In every family, only writes and items that move change the registers.
  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  void done(Route route) {
    for (const User& u : users_) {
      if (u.route.stream == route.stream && u.route.channel == route.channel) u.user->dma_done();
    }
  }

 private:
  struct User {
    Route route;
    DmaUser* user;
  };
  std::vector<User> users_;
};

// One request line of a peripheral, connected to the streams that name it.
class DmaRequest {
 public:
  // From Model::connect(): the board's DMA controllers know "usart2_tx".
  void connect(Chip& chip, std::string_view request, DmaUser* user = nullptr);
  void set(bool level);
  void pulse();
  void finish();
  uint32_t remaining() const;
  bool repeats() const;
  bool level() const { return level_; }
  void state(StateIo& io) { io(level_); }
  void reset() { set(false); }

 private:
  struct Target {
    DmaController* dma;
    DmaController::Route route;
  };
  std::vector<Target> targets_;
  bool level_ = false;
};

// The DMA controller of the F2, F4 and F7 (RM0090 ch. 10): 8 streams, each
// serving one of 8 request channels (of 16 on some F7s), with FIFOs, circular and double-buffer
// modes, and memory-to-memory copies on the second controller.
//
// A transfer happens at the instant of its request.  A memory-to-memory copy
// moves a FIFO's worth (16 bytes) every kCyclesPerFifo cycles.  Streams that
// can go at the same instant do so in order of priority, then number.
//
// Board: `irqs` are the streams' lines.  `memory_to_memory` says whether the
// controller can copy memory (only DMA2 can).  Parameters `stream0` to `stream7`
// give the request on each channel as in the manual's table, 8 or 16
// words each: "spi3_rx i2c1_rx tim4_ch1 - ...".  "+" joins requests that share a
// channel.  `second_port` is what the peripheral port reaches, where that isn't what the memory
// port does.
//
// A stream's transfer-complete flag is a request too, `<name>_stream<n>_tc`: the H7's
// MDMA goes on from there.
class Dma final : public DmaController {
 public:
  Dma(Chip& chip, const PeripheralSpec& spec);

  std::vector<Route> routes(std::string_view request) const override;
  void set_request(Route route, bool level) override;
  void pulse_request(Route route) override;
  uint32_t remaining(Route route) const override;
  bool repeats(Route route) const override;
  void finish(Route route) override;

 private:
  struct Stream {
    uint32_t reload = 0;         // NDTR when it was enabled
    uint32_t peripheral = 0;     // the addresses in use
    uint32_t memory = 0;
    std::array<uint8_t, 16> fifo{};
    uint32_t fill = 0;           // bytes in the FIFO
    uint32_t requested = 0;      // channels with a request, one bit each
    uint32_t pulsed = 0;         // of those, the ones served once
    uint32_t moved = 0;          // items under peripheral flow control
    bool last_item = false;      // the peripheral said the item being moved is the last
  };
  static constexpr unsigned kCyclesPerFifo = 16;

  void connect() override;
  uint32_t value(uint32_t reg) const override;
  void on_write(uint32_t reg, uint32_t value) override;
  void on_reset() override;
  void on_time() override;
  void on_clock() override { schedule_copy(); }
  void clocks_settled() override { serve(); }
  std::vector<Time*> deadlines() override { return {&next_copy_}; }
  void deadlines_moved() override { schedule_copy(); }
  void on_state(StateIo& io) override {
    for (Stream& s : streams_) {
      io(s.reload, s.peripheral, s.memory, s.fifo, s.fill, s.requested, s.pulsed, s.moved, s.last_item);
    }
    for (DmaRequest& done : done_) done.state(io);
    io(next_copy_);
  }

  unsigned channel_of(uint32_t control) const { return bits(control, 25, channel_bits_); }
  uint32_t& control(unsigned stream);
  uint32_t control(unsigned stream) const;
  uint32_t& count(unsigned stream);
  bool enabled(unsigned stream) const;
  bool running(Route route) const;
  uint32_t flags(unsigned stream) const;
  void raise(unsigned stream, uint32_t flags);
  void update_interrupt(unsigned stream);

  void write_control(unsigned stream, uint32_t value);
  void start(unsigned stream);
  void stop(unsigned stream);
  bool check(unsigned stream);
  void serve();
  void serve(unsigned stream);
  bool move_item(unsigned stream);
  bool from_peripheral(unsigned stream);
  bool to_peripheral(unsigned stream);
  bool write_memory(unsigned stream, bool everything);
  bool read_memory(unsigned stream, uint32_t bytes);
  void item_done(unsigned stream);
  void finish_block(unsigned stream);
  void bus_error(unsigned stream);
  void copy_chunk(unsigned stream);
  void schedule_copy();

  const bool copies_memory_;
  std::array<std::vector<std::string>, 8> requests_;  // by stream, then channel
  unsigned channel_bits_ = 3;
  std::array<Stream, 8> streams_{};
  std::array<DmaRequest, 8> done_;
  Time next_copy_ = kNever;
  bool serving_ = false;  // within serve(): requests that change now are seen by its loop
};

}  // namespace costar::target::stm32

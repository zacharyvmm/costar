#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

#include "costar/target/state_io.hpp"
#include "costar/time.hpp"

namespace costar::target::stm32 {

// An SDHC memory card (SD Physical Layer Specification 2.0), as the other end
// of SDIO's command and data lines.  It starts erased, and its contents live as
// long as the machine: a chip reset leaves them alone.
class SdCard {
 public:
  using Block = std::array<uint8_t, 512>;
  struct Times {
    Time access;   // from a read command to its first data
    Time program;  // busy after each block written
  };

  SdCard(uint32_t megabytes, Times times) : blocks_(megabytes * 2048), times_(times) {}

  struct Response {
    bool is_long = false;
    bool has_crc = true;  // the OCR comes without one
    uint8_t index = 0;    // what the response says it answers
    std::array<uint32_t, 4> words{};
  };
  // nullopt: the card does not answer.
  std::optional<Response> command(unsigned index, uint32_t argument, Time now);

  // The card's side of the data lines.
  bool has_data() const { return !data_.empty(); }
  Time data_at() const { return data_at_; }
  std::vector<uint8_t> take_data(Time now);
  // False if the card is not waiting for one.
  bool receive_block(const std::vector<uint8_t>& block, Time now);
  Time busy_until() const { return busy_until_; }
  unsigned bus_width() const { return wide_ ? 4 : 1; }
  bool identified() const { return state_ >= Standby; }

  void state(StateIo& io);

 private:
  enum State : uint32_t { Idle, Ready, Identification, Standby, Transfer, Sending, Receiving, Programming };

  std::optional<Response> application_command(unsigned index, uint32_t argument, Time now);
  std::optional<Response> illegal();
  Response status_response(unsigned index);
  bool select_block(uint32_t block);
  void send_data(std::vector<uint8_t> data, Time now);
  std::vector<uint8_t> stored(uint32_t block) const;
  void settle(Time now);

  static constexpr uint16_t kAddress = 0x1234;

  const uint32_t blocks_;
  const Times times_;

  std::map<uint32_t, Block> contents_;  // blocks ever written
  State state_ = Idle;
  bool powered_up_ = false;       // ACMD41 was answered with "ready"
  bool application_ = false;      // the next command is an ACMD
  bool wide_ = false;
  bool high_speed_ = false;
  uint32_t errors_ = 0;           // status bits for the next response
  uint32_t block_ = 0;            // the next one to read or write
  bool several_ = false;          // until CMD12
  uint32_t erase_from_ = 0, erase_to_ = 0;
  std::vector<uint8_t> data_;     // the block being offered
  Time data_at_ = 0;
  Time busy_until_ = 0;
};

}  // namespace costar::target::stm32

#include "costar/target/stm32/sd_card.hpp"

#include <algorithm>

namespace costar::target::stm32 {

namespace {

// Card status
constexpr uint32_t kApplication = 1u << 5, kReadyForData = 1u << 8, kIllegal = 1u << 22, kEraseSequence = 1u << 28,
                   kBlockLength = 1u << 29, kOutOfRange = 1u << 31;

std::array<uint32_t, 4> pack(std::array<uint8_t, 16> bytes) {
  uint8_t crc = 0;
  for (size_t i = 0; i < 15; ++i) {
    for (int bit = 7; bit >= 0; --bit) {
      const bool invert = ((crc >> 6 ^ bytes[i] >> bit) & 1) != 0;
      crc = static_cast<uint8_t>((crc << 1 & 0x7F) ^ (invert ? 0x09 : 0));
    }
  }
  bytes[15] = static_cast<uint8_t>(crc << 1);  // the end bit is not kept by the controller
  std::array<uint32_t, 4> words{};
  for (size_t i = 0; i < 16; ++i) words[i / 4] = words[i / 4] << 8 | bytes[i];
  return words;
}

}  // namespace

std::optional<SdCard::Response> SdCard::illegal() {
  errors_ |= kIllegal;
  return std::nullopt;
}

SdCard::Response SdCard::status_response(unsigned index) {
  const uint32_t status = errors_ | static_cast<uint32_t>(state_) << 9 | (state_ == Programming ? 0 : kReadyForData) |
                          (application_ ? kApplication : 0);
  errors_ = 0;
  return {.index = static_cast<uint8_t>(index), .words = {status}};
}

// Programming ends by itself.
void SdCard::settle(Time now) {
  if (state_ == Programming && now >= busy_until_) state_ = Transfer;
}

bool SdCard::select_block(uint32_t block) {
  if (block >= blocks_) errors_ |= kOutOfRange;
  block_ = block;
  return block < blocks_;
}

std::vector<uint8_t> SdCard::stored(uint32_t block) const {
  const auto it = contents_.find(block);
  return it == contents_.end() ? std::vector<uint8_t>(512, 0) : std::vector<uint8_t>(it->second.begin(), it->second.end());
}

void SdCard::send_data(std::vector<uint8_t> data, Time now) {
  data_ = std::move(data);
  data_at_ = time_add(now, times_.access);
  state_ = Sending;
}

std::optional<SdCard::Response> SdCard::command(unsigned index, uint32_t argument, Time now) {
  settle(now);
  if (application_) {
    application_ = false;
    if (index == 6 || index == 13 || index == 22 || index == 23 || index == 41 || index == 42 || index == 51) {
      application_ = true;  // so says the response's status
      const std::optional<Response> response = application_command(index, argument, now);
      application_ = false;
      return response;
    }
  }
  const bool addressed = argument >> 16 == kAddress;
  switch (index) {
    case 0:
      state_ = Idle;
      powered_up_ = wide_ = high_speed_ = several_ = false;
      errors_ = 0;
      data_.clear();
      return std::nullopt;
    case 2: {
      if (state_ != Ready) return illegal();
      state_ = Identification;
      // Manufacturer 0, "CO", product "STAR0", revision 1.0, serial 1, January 2024
      return Response{.is_long = true,
                      .index = 0x3F,
                      .words = pack({0x00, 'C', 'O', 'S', 'T', 'A', 'R', '0', 0x10, 0, 0, 0, 1, 0x01, 0x81, 0})};
    }
    case 3: {
      if (state_ != Identification && state_ != Standby) return illegal();
      const uint32_t status = static_cast<uint32_t>(state_) << 9 | kReadyForData;
      state_ = Standby;
      return Response{.index = 3, .words = {uint32_t{kAddress} << 16 | status}};
    }
    case 6: {
      if (state_ != Transfer) return illegal();
      const uint32_t wanted = argument & 0xF;
      const bool switches = argument >> 31 != 0;
      const uint8_t speed = wanted == 0xF ? high_speed_ : wanted <= 1 ? static_cast<uint8_t>(wanted) : 0xF;
      if (switches && speed <= 1) high_speed_ = speed == 1;
      std::vector<uint8_t> status(64, 0);
      status[1] = 100;  // mA
      for (size_t group = 6; group > 1; --group) status[2 + 2 * (6 - group)] = 0x80, status[3 + 2 * (6 - group)] = 0x01;
      status[12] = 0x80;
      status[13] = 0x03;
      status[16] = speed;
      const Response response = status_response(index);
      send_data(std::move(status), now);
      several_ = false;
      return response;
    }
    case 7: {
      const State before = state_;
      if (before < Standby) return illegal();
      if (!addressed) {
        if (before != Programming) state_ = Standby;
        return std::nullopt;
      }
      if (before != Standby) return illegal();
      const Response response = status_response(index);
      state_ = Transfer;
      return response;
    }
    case 8:
      if (state_ != Idle) return illegal();
      if ((argument >> 8 & 0xF) != 1) return std::nullopt;  // only 2.7 to 3.6 V
      return Response{.index = 8, .words = {argument & 0xFFF}};
    case 9: {
      if (state_ != Standby || !addressed) return addressed ? illegal() : std::nullopt;
      const uint32_t size = blocks_ / 1024 - 1;  // in units of 512 KB
      return Response{.is_long = true,
                      .index = 0x3F,
                      .words = pack({0x40, 0x0E, 0x00, 0x32, 0x5B, 0x59, 0x00, static_cast<uint8_t>(size >> 16 & 0x3F),
                                     static_cast<uint8_t>(size >> 8), static_cast<uint8_t>(size), 0x7F, 0x80, 0x0A, 0x40, 0, 0})};
    }
    case 10: {
      if (state_ != Standby || !addressed) return addressed ? illegal() : std::nullopt;
      state_ = Ready;
      const std::optional<Response> identity = command(2, 0, now);
      state_ = Standby;
      return identity;
    }
    case 12: {
      if (state_ != Sending && state_ != Receiving && state_ != Programming) return illegal();
      const Response response = status_response(index);
      data_.clear();
      several_ = false;
      state_ = now < busy_until_ ? Programming : Transfer;
      return response;
    }
    case 13: {
      if (state_ < Standby || !addressed) return addressed ? illegal() : std::nullopt;
      return status_response(index);
    }
    case 16: {
      if (state_ != Transfer) return illegal();
      // It counts for no command of a high-capacity card, but ST's HAL sends 64 and 8 before
      // it reads the card's status and configuration.
      if (argument > 512) errors_ |= kBlockLength;
      return status_response(index);
    }
    case 17:
    case 18: {
      if (state_ != Transfer) return illegal();
      const bool exists = select_block(argument);
      const Response response = status_response(index);
      several_ = index == 18;
      if (exists) send_data(stored(block_++), now);
      return response;
    }
    case 24:
    case 25: {
      if (state_ != Transfer) return illegal();
      const bool exists = select_block(argument);
      const Response response = status_response(index);
      several_ = index == 25;
      if (exists) state_ = Receiving;
      return response;
    }
    case 32:
    case 33: {
      if (state_ != Transfer) return illegal();
      if (argument >= blocks_) errors_ |= kOutOfRange;
      (index == 32 ? erase_from_ : erase_to_) = argument;
      return status_response(index);
    }
    case 38: {
      if (state_ != Transfer) return illegal();
      if (erase_to_ < erase_from_) errors_ |= kEraseSequence;
      const Response response = status_response(index);
      contents_.erase(contents_.lower_bound(erase_from_), contents_.upper_bound(std::max(erase_from_, erase_to_)));
      busy_until_ = time_add(now, times_.program);
      state_ = Programming;
      return response;
    }
    case 55: {
      if (state_ >= Standby && !addressed) return std::nullopt;
      application_ = true;
      return status_response(index);
    }
    default: return illegal();
  }
}

std::optional<SdCard::Response> SdCard::application_command(unsigned index, uint32_t argument, Time now) {
  if (index == 41) {
    if (state_ != Idle && state_ != Ready) return illegal();
    const bool inquiry = (argument & 0xFF'FFFF) == 0;
    // A host that doesn't know high-capacity cards never sees it ready.
    const bool host_knows = (argument & 1u << 30) != 0;
    const bool ready = powered_up_ && host_knows;
    if (!inquiry) powered_up_ = true;
    if (!inquiry && ready) state_ = Ready;
    const uint32_t conditions = 0x00FF'8000 | (ready ? 0xC000'0000 : 0);
    return Response{.has_crc = false, .index = 0x3F, .words = {conditions}};
  }
  if (state_ != Transfer) return illegal();
  const Response response = status_response(index);
  switch (index) {
    case 6: wide_ = (argument & 3) == 2; break;
    case 13: {
      std::vector<uint8_t> status(64, 0);
      status[0] = wide_ ? 0x80 : 0;
      status[8] = 4;      // speed class 10
      status[10] = 0x90;  // allocation units of 4 MB
      status[12] = 1;     // erased one at a time
      status[13] = 1 << 2;
      send_data(std::move(status), now);
      break;
    }
    case 22: send_data({0, 0, 0, 1}, now); break;
    case 51: send_data({0x02, 0x35, 0, 0, 0, 0, 0, 0}, now); break;  // version 2.0, 1 and 4 data lines
    default: break;                                                 // 23: a hint; 42: the pull-up on DAT3
  }
  several_ = false;
  return response;
}

std::vector<uint8_t> SdCard::take_data(Time now) {
  std::vector<uint8_t> data = std::move(data_);
  data_.clear();
  if (!several_) {
    state_ = Transfer;
  } else if (block_ < blocks_) {
    data_ = stored(block_++);
    data_at_ = now;
  }
  // After the last block nothing more comes.  The specification lets a card
  // report "out of range" for that, but ST's HAL takes it for a failure.
  return data;
}

bool SdCard::receive_block(const std::vector<uint8_t>& block, Time now) {
  if (state_ == Programming && several_ && now >= busy_until_) state_ = Receiving;
  if (state_ != Receiving || block.size() != 512) return false;
  if (block_ >= blocks_) {
    errors_ |= kOutOfRange;
    return false;
  }
  std::ranges::copy(block, contents_[block_++].begin());
  busy_until_ = time_add(now, times_.program);
  if (!several_) state_ = Programming;
  return true;
}

void SdCard::state(StateIo& io) {
  std::vector<uint32_t> numbers;
  std::vector<Block> blocks;
  for (const auto& [number, block] : contents_) {
    numbers.push_back(number);
    blocks.push_back(block);
  }
  io(numbers, blocks);
  if (io.restoring()) {
    contents_.clear();
    for (size_t i = 0; i < numbers.size(); ++i) contents_[numbers[i]] = blocks[i];
  }
  io(state_, powered_up_, application_, wide_, high_speed_, errors_, block_, several_, erase_from_, erase_to_, data_, data_at_,
     busy_until_);
}

}  // namespace costar::target::stm32

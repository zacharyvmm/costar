// QSPI, with the flash chip that is on it: a Macronix MX25R6435F (8 MB), as on
// Nordic's development kits.
//
// The chip keeps its contents through a reset.  Its typical times apply: 0.85 ms
// to program 256 bytes, 40, 240 or 480 ms to erase 4, 32 or 64 KB, 50 s for all.
// Like the peripheral, a read, write or erase waits for the last write or erase
// to end.
//
// Two peripherals: `nrf-qspi`, which must be the part `qspi`, and
// `nrf-qspi-xip`, the addresses at which the CPU sees the chip.  Those can be read;
// running code from them is unsupported.
#include <algorithm>
#include <array>
#include <format>
#include <map>
#include <optional>

#include "costar/target/nrf/types.hpp"

namespace costar::target::nrf {

namespace {

enum : uint32_t {
  ACTIVATE = 0x000, READSTART = 0x004, WRITESTART = 0x008, ERASESTART = 0x00C, DEACTIVATE = 0x010, READY = 0x100,
  READ_SRC = 0x504, READ_DST = 0x508, READ_CNT = 0x50C, WRITE_DST = 0x510, WRITE_SRC = 0x514, WRITE_CNT = 0x518,
  ERASE_PTR = 0x51C, ERASE_LEN = 0x520, PSEL_SCK = 0x524, PSEL_CSN = 0x528, PSEL_IO = 0x530, XIPOFFSET = 0x540,
  IFCONFIG0 = 0x544, IFCONFIG1 = 0x600, STATUS = 0x604, DPMDUR = 0x614, ADDRCONF = 0x624, CINSTRCONF = 0x634,
  CINSTRDAT0 = 0x638, CINSTRDAT1 = 0x63C, IFTIMING = 0x640,
};
// CINSTRCONF
constexpr uint32_t kWaits = bit(14), kEnablesWrites = bit(15), kLongFrame = bit(16), kLastOfLongFrame = bit(17);

// ── The flash chip ────────────────────────────────────────────────────
class FlashChip {
 public:
  static constexpr uint32_t kSize = 8 << 20, kSector = 4096, kPage = 256;

  void read(uint32_t address, std::span<uint8_t> to) const {
    for (uint8_t& byte : to) {
      const uint32_t at = address++ % kSize;
      const auto sector = sectors_.find(at / kSector);
      byte = sector == sectors_.end() ? 0xFF : sector->second[at % kSector];
    }
  }

  // Bits go from 1 to 0.
  Time program(uint32_t address, std::span<const uint8_t> from) {
    for (const uint8_t byte : from) {
      const uint32_t at = address++ % kSize;
      auto [sector, is_new] = sectors_.try_emplace(at / kSector);
      if (is_new) sector->second.assign(kSector, 0xFF);
      sector->second[at % kSector] &= byte;
    }
    return (from.size() + kPage - 1) / kPage * Time{850'000};
  }

  Time erase(uint32_t address, uint32_t size) {
    const uint32_t first = address % kSize / size * size;
    sectors_.erase(sectors_.lower_bound(first / kSector), sectors_.lower_bound((first + size) / kSector));
    switch (size) {
      case kSector: return 40'000'000;
      case 0x8000: return 240'000'000;
      case 0x1'0000: return 480'000'000;
      default: return 50'000'000'000;
    }
  }

  void state(StateIo& io) { io(sectors_, status_, sleeps_); }

  uint8_t status_ = 0;  // without WIP
  bool sleeps_ = false;

 private:
  std::map<uint32_t, std::vector<uint8_t>> sectors_;  // those that were written
};

constexpr uint8_t kWriteInProgress = 1, kWriteEnabled = 2, kKeptStatus = 0xFC;

// The JEDEC parameters (JESD216): a header, and the basic table.
constexpr auto kSfdp = std::to_array<uint8_t>({
    'S',  'F',  'D',  'P',  0x06, 0x01, 0x00, 0xFF, 0x00, 0x06, 0x01, 0x10, 0x10, 0x00, 0x00, 0xFF,
    0xE5, 0x20, 0xF1, 0xFF, 0xFF, 0xFF, 0xFF, 0x03, 0x44, 0xEB, 0x08, 0x6B, 0x08, 0x3B, 0x04, 0xBB,
    0xEE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF, 0xFF, 0xFF, 0x00, 0xFF, 0x0C, 0x20, 0x0F, 0x52,
    0x10, 0xD8, 0x00, 0xFF, 0x23, 0x72, 0xF5, 0x00, 0x82, 0xED, 0x04, 0xCC, 0x44, 0x83, 0x68, 0x44,
    0x30, 0xB0, 0x30, 0xB0, 0xF7, 0xC4, 0xD5, 0x5C, 0x00, 0xBE, 0x29, 0xFF, 0xF0, 0xD0, 0xFF, 0xFF});

class Qspi final : public Model {
 public:
  Qspi(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{ACTIVATE, "TASKS_ACTIVATE"}, {READSTART, "TASKS_READSTART"}, {WRITESTART, "TASKS_WRITESTART"},
               {ERASESTART, "TASKS_ERASESTART"}, {DEACTIVATE, "TASKS_DEACTIVATE"}, {READY, "EVENTS_READY"}, {ENABLE, "ENABLE"},
               {READ_SRC, "READ.SRC"}, {READ_DST, "READ.DST"}, {READ_CNT, "READ.CNT"}, {WRITE_DST, "WRITE.DST"},
               {WRITE_SRC, "WRITE.SRC"}, {WRITE_CNT, "WRITE.CNT"}, {ERASE_PTR, "ERASE.PTR"}, {ERASE_LEN, "ERASE.LEN"},
               {PSEL_SCK, "PSEL.SCK", ~0u}, {PSEL_CSN, "PSEL.CSN", ~0u}, {PSEL_IO, "PSEL.IO", ~0u, 4}, {XIPOFFSET, "XIPOFFSET"},
               {IFCONFIG0, "IFCONFIG0"}, {IFCONFIG1, "IFCONFIG1", 0x0004'0480}, {STATUS, "STATUS"}, {DPMDUR, "DPMDUR", ~0u},
               {ADDRCONF, "ADDRCONF", 0xB7}, {CINSTRCONF, "CINSTRCONF", 0x2000}, {CINSTRDAT0, "CINSTRDAT0"},
               {CINSTRDAT1, "CINSTRDAT1"}, {IFTIMING, "IFTIMING", 0x200}}) {
    accept({0x054, 0x5E0});  // workarounds
  }

  // What the CPU finds at `offset` of the chip's window.
  std::optional<uint8_t> mapped(uint32_t offset) const {
    if (!active_) return std::nullopt;
    uint8_t byte = 0;
    flash_.read(offset + reg_(XIPOFFSET), {&byte, 1});
    return byte;
  }

 private:
  // ── Tasks ───────────────────────────────────────────────────────────

  void on_task(uint32_t task) override {
    const bool enabled = reg_(ENABLE) != 0;
    if (task == ACTIVATE) {
      // READY comes even while ENABLE is 0: Nordic's driver waits for it like that,
      // before it configures the peripheral (its workaround of anomaly 215).
      active_ = enabled;
      return ready_at(chip_.now() + 10'000);
    }
    if (!enabled) return warn_once(task | 2, register_name(task) + " while ENABLE is 0 does nothing");
    if (task == DEACTIVATE) {
      active_ = false;
      return;
    }
    if (!active_) return warn_once(task | 1, register_name(task) + " before TASKS_ACTIVATE does nothing");
    if (flash_.sleeps_) return warn_once(task | 3, register_name(task) + " while the flash chip is in deep power-down does nothing");
    const Time start = std::max(chip_.now(), busy_until_);
    switch (task) {
      case READSTART: {
        std::vector<uint8_t> data(reg_(READ_CNT) & 0x3'FFFC);
        flash_.read(reg_(READ_SRC), data);
        if (!dma_write(reg_(READ_DST), data)) return;
        return ready_at(start + clocks(40 + data.size() * 8 / lanes(bits(reg_(IFCONFIG0), 0, 3))));
      }
      case WRITESTART: {
        std::vector<uint8_t> data(reg_(WRITE_CNT) & 0x3'FFFC);
        if (!dma_read(reg_(WRITE_SRC), data)) return;
        const Time sent = start + clocks(32 + data.size() * 8 / lanes(bits(reg_(IFCONFIG0), 3, 3)));
        busy_until_ = sent + flash_.program(reg_(WRITE_DST), data);
        // Each page waits for the one before, so only the last is still being
        // programmed when the data is out.
        const Time last_page = std::min<Time>(busy_until_ - sent, 850'000);
        return ready_at(busy_until_ - last_page);
      }
      default: {
        static constexpr uint32_t kSizes[] = {FlashChip::kSector, 0x1'0000, FlashChip::kSize, FlashChip::kSize};
        busy_until_ = start + clocks(40) + flash_.erase(reg_(ERASE_PTR), kSizes[reg_(ERASE_LEN) & 3]);
        return ready_at(start + clocks(40));
      }
    }
  }

  static unsigned lanes(uint32_t opcode) { return opcode == 0 ? 1 : opcode <= 2 ? 2 : 4; }

  Time clocks(uint64_t count) const {
    const uint64_t hz = 32'000'000 / (bits(reg_(IFCONFIG1), 28, 4) + 1);
    return ticks_to_ns(count, hz);
  }

  void ready_at(Time at) {
    ready_ = false;
    chip_.schedule(*this, at);
  }

  void on_time() override {
    ready_ = true;
    event(READY);
  }

  // ── Registers ───────────────────────────────────────────────────────

  uint32_t value(uint32_t reg) const override {
    if (reg != STATUS) return reg_(reg);
    return uint32_t{shown_status_} << 24 | (ready_ ? bit(3) : 0) | (flash_.sleeps_ ? bit(2) : 0);
  }

  std::optional<Time> steady_until(uint32_t) const override { return kNever; }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == STATUS) return;
    if (reg == IFCONFIG1 && (value & bit(24)) != (reg_(IFCONFIG1) & bit(24))) flash_.sleeps_ = (value & bit(24)) != 0;
    reg_(reg) = value;
    if (reg == ENABLE && value == 0) on_reset();
    if (reg == CINSTRCONF) custom_instruction(value);
  }

  // Firmware's own instruction to the chip: an opcode, and up to 8 bytes each way.
  void custom_instruction(uint32_t config) {
    if (reg_(ENABLE) == 0) return;
    const uint32_t length = std::max(1u, bits(config, 8, 4)) - 1;
    std::array<uint8_t, 8> data;
    for (size_t i = 0; i < 8; ++i) data[i] = static_cast<uint8_t>(reg_(i < 4 ? CINSTRDAT0 : CINSTRDAT1) >> 8 * (i % 4));
    const Time start = (config & kWaits) != 0 ? std::max(chip_.now(), busy_until_) : chip_.now();
    if ((config & kLongFrame) != 0) {
      long_frame(static_cast<uint8_t>(config), std::span(data).first(std::min(length, 8u)));
      if ((config & kLastOfLongFrame) != 0) frame_.clear();
    } else {
      if ((config & kEnablesWrites) != 0) flash_.status_ |= kWriteEnabled;
      instruction(static_cast<uint8_t>(config), std::span(data).first(std::min(length, 8u)), start);
    }
    for (size_t i = 0; i < 8; ++i) {
      uint32_t& reg = reg_(i < 4 ? CINSTRDAT0 : CINSTRDAT1);
      const unsigned shift = 8 * (i % 4);
      reg = (reg & ~(0xFFu << shift)) | uint32_t{data[i]} << shift;
    }
    ready_at(start + clocks(8 + 8 * length));
  }

  void instruction(uint8_t opcode, std::span<uint8_t> data, Time at) {
    if (flash_.sleeps_ && opcode != 0xAB) return;
    const auto answer = [&](std::initializer_list<uint8_t> bytes) {
      std::copy_n(bytes.begin(), std::min(bytes.size(), data.size()), data.begin());
    };
    switch (opcode) {
      case 0x9F: return answer({0xC2, 0x28, 0x17});
      case 0x05:
        shown_status_ = static_cast<uint8_t>(flash_.status_ | (at < busy_until_ ? kWriteInProgress : 0));
        return answer({shown_status_});
      case 0x15: return answer({0, 0});     // configuration
      case 0x2B: return answer({0});        // security
      case 0x01:
        if ((flash_.status_ & kWriteEnabled) != 0 && !data.empty()) flash_.status_ = data[0] & kKeptStatus;
        busy_until_ = at + 5'000'000;
        return;
      case 0x06: flash_.status_ |= kWriteEnabled; return;
      case 0x04: flash_.status_ &= static_cast<uint8_t>(~kWriteEnabled); return;
      case 0x66: case 0x99: return;         // software reset: nothing to lose
      case 0xB9: flash_.sleeps_ = true; return;
      case 0xAB: flash_.sleeps_ = false; return;
      case 0xC7: case 0x60: busy_until_ = at + flash_.erase(0, FlashChip::kSize); return;
      default: return unsupported(std::format("the flash chip's instruction 0x{:02x}", opcode));
    }
  }

  // An instruction in pieces: SFDP is read like this.
  void long_frame(uint8_t opcode, std::span<uint8_t> data) {
    constexpr uint8_t kReadSfdp = 0x5A;
    if (opcode != kReadSfdp) return unsupported(std::format("the flash chip's instruction 0x{:02x} in a long frame", opcode));
    constexpr size_t kAddressAndDummy = 4;
    for (uint8_t& byte : data) {
      if (frame_.size() >= kAddressAndDummy) {
        const size_t address = size_t{frame_[0]} << 16 | frame_[1] << 8 | frame_[2];
        const size_t at = address + frame_.size() - kAddressAndDummy;
        byte = at < kSfdp.size() ? kSfdp[at] : 0xFF;
      }
      frame_.push_back(byte);
    }
  }

  void on_reset() override {
    active_ = false;
    ready_ = true;
    shown_status_ = 0;
    busy_until_ = 0;
    frame_.clear();
    chip_.schedule(*this, kNever);
  }

  void on_state(StateIo& io) override {
    flash_.state(io);
    io(active_, ready_, shown_status_, busy_until_, frame_);
  }

  FlashChip flash_;
  bool active_ = false;
  bool ready_ = true;
  uint8_t shown_status_ = 0;
  Time busy_until_ = 0;  // the flash chip, with a write or an erase
  std::vector<uint8_t> frame_;
};

class QspiWindow final : public Peripheral {
 public:
  QspiWindow(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name) {}

  uint32_t read(uint32_t offset, unsigned width) override {
    const std::optional<uint32_t> value = peek(offset, width);
    if (!value) chip_.unsupported(name() + ": a read of the external flash while QSPI is not active: the CPU would wait forever");
    return value.value_or(0);
  }
  std::optional<uint32_t> peek(uint32_t offset, unsigned width) const override {
    uint32_t value = 0;
    for (unsigned i = 0; i < width; ++i) {
      const std::optional<uint8_t> byte = qspi_ != nullptr ? qspi_->mapped(offset + i) : std::nullopt;
      if (!byte) return std::nullopt;
      value |= uint32_t{*byte} << 8 * i;
    }
    return value;
  }
  void write(uint32_t offset, uint32_t, unsigned) override {
    chip_.trace("warning", offset, name() + ": a store to the external flash does nothing");
  }
  void reset() override { qspi_ = dynamic_cast<Qspi*>(chip_.find("qspi")); }
  void state(StateIo&) override {}

 private:
  Qspi* qspi_ = nullptr;
};

}  // namespace

std::unique_ptr<Model> make_qspi(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Qspi>(chip, spec); }
std::unique_ptr<Peripheral> make_qspi_window(Chip& chip, const PeripheralSpec& spec) {
  return std::make_unique<QspiWindow>(chip, spec);
}

}  // namespace costar::target::nrf

#pragma once

#include <algorithm>
#include <cstdint>
#include <format>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "costar/target/stm32/model.hpp"
#include "costar/target/stm32/modes.hpp"
#include "costar/target/stm32/rcc.hpp"
#include "costar/time.hpp"

namespace costar::target::stm32 {

// What the loaded option bytes say about the low-power modes: nRST_STOP, nRST_STDBY, nRST_SHDW,
// IWDG_STOP and IWDG_STDBY.  All of them are 1 as a chip is delivered.
struct LowPowerOptions {
  bool stop = true, standby = true, shutdown = true;                // may be entered; else the chip is reset
  bool watchdog_in_stop = true, watchdog_in_standby = true;        // the IWDG goes on

  bool resets_at(Mode mode) const {
    if (mode == Mode::Shutdown) return !shutdown;
    return mode == Mode::Standby ? !standby : !stop;
  }
  bool freezes_watchdog(Mode mode) const { return mode == Mode::Standby ? !watchdog_in_standby : !watchdog_in_stop; }
};

// The embedded flash's controller, as the chip's other parts see it.  Each
// family has its own (flash_f4.cpp, ...).
class Flash : public Model {
 public:
  virtual uint32_t base() const = 0;
  virtual uint32_t size() const = 0;
  virtual unsigned wait_states() const = 0;
  // A store by firmware (or DMA) to an address in flash.
  virtual void program(uint32_t address, uint32_t value, unsigned width) = 0;
  virtual LowPowerOptions low_power() const { return {}; }
  // The chip loses its power (standby, shutdown).
  virtual void lose_power() { reset(); }

 protected:
  using Model::Model;

  // Programs or erases memory.  `seen_` is when all cores see it.  False if the board has no
  // memory there, or not for all of it: nothing has changed, and the operation has to fail.
  [[nodiscard]] bool change(uint32_t address, std::span<const uint8_t> bytes) {
    const std::optional<Time> seen = chip_.program(address, bytes);
    if (!seen) {
      warn_once(kReachesNothing, std::format("{} bytes at 0x{:08x} are to be programmed or erased, where the board has no flash: "
                                             "nothing happens", bytes.size(), address));
      return false;
    }
    seen_ = std::max(seen_, *seen);
    return true;
  }
  [[nodiscard]] bool erase(uint32_t address, uint32_t size, uint8_t erased = 0xFF) {
    if (!change(address, std::vector<uint8_t>(size, erased))) return false;
    std::erase_if(programmed_with_ones_, [&](uint32_t word) { return word - address < size; });
    return true;
  }

  // Whether a word that has ECC bits was programmed since its erase, which its cells don't tell
  // if it was with ones: ECC bits of 0 went with those.
  bool is_programmed(uint32_t address, std::span<const uint8_t> cells) const {
    const bool blank = std::ranges::all_of(cells, [](uint8_t cell) { return cell == 0xFF; });
    return !blank || std::ranges::find(programmed_with_ones_, address) != programmed_with_ones_.end();
  }
  [[nodiscard]] bool program_with_ecc(uint32_t address, std::span<const uint8_t> cells) {
    if (!change(address, cells)) return false;
    if (!is_programmed(address, cells)) programmed_with_ones_.push_back(address);
    return true;
  }
  // The end of an operation that takes `duration`, after the one that lasts until
  // `busy_until` (a chip makes a store wait for that), and lasts at least until all
  // cores see what it did.
  Time end_of(Time duration, Time busy_until) {
    return std::max(time_add(std::max(busy_until, chip_.now()), duration), std::exchange(seen_, 0));
  }

  // OBL_LAUNCH: the option bytes are loaded under a reset.
  void reset_to_load_options() {
    if (rcc() == nullptr) return chip_.request_reset();
    rcc()->reset_chip(Rcc::ResetCause::OptionBytes);
  }

  Time seen_ = 0;
  // A part whose words have ECC has these in its state.  Only a power cycle of the whole machine
  // forgets them.
  std::vector<uint32_t> programmed_with_ones_;

 private:
  static constexpr uint32_t kReachesNothing = 0xFFFF'0000;  // no register: for warn_once()
};

// The flash as stores see it.
class FlashArray final : public Peripheral {
 public:
  FlashArray(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name), base_(spec.base) {}
  uint32_t read(uint32_t, unsigned) override { return 0; }  // memory answers reads
  void write(uint32_t offset, uint32_t value, unsigned width) override {
    if (flash_ == nullptr) return chip_.unsupported(name() + ": the board has no `flash` peripheral to program it");
    flash_->program(base_ + offset, value, width);
  }
  void reset() override { flash_ = dynamic_cast<Flash*>(chip_.find("flash")); }
  void state(StateIo&) override {}

 private:
  const uint32_t base_;
  Flash* flash_ = nullptr;
};

}  // namespace costar::target::stm32

// COMP and LPCOMP, which share an address: ENABLE says which one it is.  They
// compare a voltage at an analog input (registers of the board's part `saadc`)
// with a reference, or with another input.
//
// Parameter: lpcomp_only, for a chip that has no COMP (false).
#include <algorithm>
#include <format>
#include <stdexcept>

#include "costar/target/nrf/saadc.hpp"
#include "costar/target/nrf/types.hpp"

namespace costar::target::nrf {

namespace {

enum : uint32_t {
  START = 0x000, STOP = 0x004, SAMPLE = 0x008, READY = 0x100, DOWN = 0x104, UP = 0x108, CROSS = 0x10C, RESULT = 0x400,
  PSEL = 0x504, REFSEL = 0x508, EXTREFSEL = 0x50C, ANADETECT = 0x520, TH = 0x530, MODE = 0x534, HYST = 0x538, ISOURCE = 0x53C,
};
constexpr uint32_t kLpcomp = 1, kComp = 2;  // ENABLE
constexpr double kHysteresis = 50;          // millivolts

class Comparator final : public Model, private AnalogListener {
 public:
  Comparator(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec,
              {{START, "TASKS_START"}, {STOP, "TASKS_STOP"}, {SAMPLE, "TASKS_SAMPLE"}, {READY, "EVENTS_READY"},
               {DOWN, "EVENTS_DOWN"}, {UP, "EVENTS_UP"}, {CROSS, "EVENTS_CROSS"}, {RESULT, "RESULT"}, {ENABLE, "ENABLE"},
               {PSEL, "PSEL"}, {REFSEL, "REFSEL", 4}, {EXTREFSEL, "EXTREFSEL"}, {ANADETECT, "ANADETECT"}, {TH, "TH"},
               {MODE, "MODE"}, {HYST, "HYST"}, {ISOURCE, "ISOURCE"}},
              {{0, READY, SAMPLE}, {1, READY, STOP}, {2, DOWN, STOP}, {3, UP, STOP}, {4, CROSS, STOP}}),
        lpcomp_only_(param<bool>("lpcomp_only", false)) {
    accept({0x540});  // erratum 12's calibration value; system_nrf52.c
  }

 private:
  struct Thresholds {
    double down, up;
  };

  void connect() override {
    inputs_ = part<Saadc>("saadc");
    if (inputs_ == nullptr) throw std::invalid_argument(name() + ": the board has no part named saadc");
    inputs_->add_listener(*this);
  }

  bool is_comp() const { return reg_(ENABLE) == kComp; }
  double external_reference() const { return inputs_->millivolts(reg_(EXTREFSEL) & 7); }

  Thresholds thresholds() const {
    if (!is_comp()) {
      constexpr uint32_t kExternal = 7;
      const uint32_t selection = reg_(REFSEL) & 0xF;
      const double supply = inputs_->millivolts(Saadc::kVdd);
      const double reference = selection == kExternal ? external_reference()
                               : selection < kExternal ? supply * (selection + 1) / 8
                                                       : supply * (2 * (selection - 8) + 1) / 16;
      const double margin = (reg_(HYST) & 1) != 0 ? kHysteresis / 2 : 0;
      return {reference - margin, reference + margin};
    }
    const bool differential = (reg_(MODE) & bit(8)) != 0;
    if (differential) {
      const double margin = (reg_(HYST) & 1) != 0 ? kHysteresis / 2 : 0;
      return {external_reference() - margin, external_reference() + margin};
    }
    double reference = 0;
    switch (reg_(REFSEL) & 7) {
      case 0: reference = 1200; break;
      case 1: reference = 1800; break;
      case 2: reference = 2400; break;
      case 4: reference = inputs_->millivolts(Saadc::kVdd); break;
      default: reference = external_reference();
    }
    return {(bits(reg_(TH), 0, 6) + 1) / 64. * reference, (bits(reg_(TH), 8, 6) + 1) / 64. * reference};
  }

  void on_task(uint32_t task) override {
    if (reg_(ENABLE) == 0) return warn_once(task | 2, register_name(task) + " while ENABLE is 0 does nothing");
    if (task == START) {
      if (running_) return;
      static constexpr Time kStartUp[] = {20'000, 5'000, 5'000, 5'000};  // by COMP's speed; a reference needs a little more
      chip_.schedule(*this, chip_.now() + (is_comp() ? kStartUp[reg_(MODE) & 3] : 140'000));
    } else if (task == STOP) {
      running_ = false;
      chip_.schedule(*this, kNever);
    } else if (running_) {
      reg_(RESULT) = above_;
    }
  }

  void on_time() override {
    running_ = true;
    const double voltage = inputs_->millivolts(reg_(PSEL) & 7);
    above_ = voltage > thresholds().up;
    event(READY);
  }

  void voltages_changed() override {
    if (!running_) return;
    const double voltage = inputs_->millivolts(reg_(PSEL) & 7);
    const auto [down, up] = thresholds();
    const bool now_above = above_ ? voltage >= down : voltage > up;
    if (now_above == above_) return;
    above_ = now_above;
    event(above_ ? UP : DOWN);
    event(CROSS);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg == RESULT) return;
    if (reg == ENABLE) {
      const bool known = value == 0 || value == kLpcomp || (value == kComp && !lpcomp_only_);
      if (!known) return unsupported(std::format("ENABLE = {}", value));
      running_ = false;
      chip_.schedule(*this, kNever);
    }
    reg_(reg) = value;
  }

  void on_reset() override { running_ = above_ = false; }
  void on_state(StateIo& io) override { io(running_, above_); }

  const bool lpcomp_only_;
  Saadc* inputs_ = nullptr;
  bool running_ = false;
  bool above_ = false;
};

}  // namespace

std::unique_ptr<Model> make_comp(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Comparator>(chip, spec); }

}  // namespace costar::target::nrf

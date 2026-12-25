#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include "costar/target/nrf/model.hpp"

namespace costar::target::nrf {

class AnalogListener {
 public:
  virtual void voltages_changed() = 0;

 protected:
  ~AnalogListener() = default;
};

// The successive approximation ADC, and the voltages of the analog inputs, which
// the comparators see too.
//
// Registers device `<name>`: registers 0 to 7 are the voltages at AIN0 to AIN7 in
// millivolts, 8 is VDD, and 9 VDDH.  They stay as they are while a conversion
// goes on, so each sample is exact: no noise, and oversampling only takes time.
//
// Parameters: vdd_mv, where registers 8 and 9 start (3000).
class Saadc final : public Model {
 public:
  Saadc(Chip& chip, const PeripheralSpec& spec);

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Registers}}; }
  void input(std::string_view device, uint32_t reg, uint32_t value) override;

  static constexpr unsigned kVdd = 8, kVddh = 9;
  // At AIN0 to AIN7, VDD or VDDH.
  int32_t millivolts(unsigned input) const { return millivolts_[input]; }
  void add_listener(AnalogListener& listener) { listeners_.push_back(&listener); }

 private:
  static constexpr unsigned kChannels = 8;

  void on_task(uint32_t task) override;
  void on_write(uint32_t reg, uint32_t value) override;
  void on_time() override;
  void on_reset() override;
  void on_state(StateIo& io) override;

  void sample();
  void convert_next(unsigned from);
  void channel_done();
  void store(int16_t result);
  int16_t result(unsigned channel) const;
  double selected_millivolts(uint32_t selection) const;
  Time conversion_time(unsigned channel) const;
  void schedule_next();
  bool on() const { return reg_(0x500) != 0; }

  std::array<int32_t, 10> millivolts_{};
  std::vector<AnalogListener*> listeners_;

  // The buffer that START took.
  bool started_ = false;
  uint32_t buffer_ = 0, room_ = 0;

  std::optional<uint8_t> converting_;  // a channel
  unsigned accumulated_ = 0;           // samples that wait for the rest of an oversampled one
  Time converted_at_ = kNever, calibrated_at_ = kNever;
  Time next_sample_ = kNever;  // of SAMPLERATE's timer
};

}  // namespace costar::target::nrf

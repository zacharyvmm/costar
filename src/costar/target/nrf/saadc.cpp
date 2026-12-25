#include "costar/target/nrf/saadc.hpp"

#include <algorithm>
#include <cmath>
#include <format>

#include "costar/target/nrf/types.hpp"

namespace costar::target::nrf {

namespace {

enum : uint32_t {
  START = 0x000, SAMPLE = 0x004, STOP = 0x008, CALIBRATEOFFSET = 0x00C, STARTED = 0x100, END = 0x104, DONE = 0x108,
  RESULTDONE = 0x10C, CALIBRATEDONE = 0x110, STOPPED = 0x114, LIMITH = 0x118, LIMITL = 0x11C, STATUS = 0x400, PSELP = 0x510,
  PSELN = 0x514, CONFIG = 0x518, LIMIT = 0x51C, RESOLUTION = 0x5F0, OVERSAMPLE = 0x5F4, SAMPLERATE = 0x5F8, PTR = 0x62C,
  MAXCNT = 0x630, AMOUNT = 0x634,
};
constexpr uint32_t kBurst = bit(24), kDifferential = bit(20), kVddReference = bit(12);  // CONFIG
constexpr uint32_t kTimer = bit(12);                                                    // SAMPLERATE
constexpr Time kCalibration = 40'000;

}  // namespace

Saadc::Saadc(Chip& chip, const PeripheralSpec& spec)
    : Model(chip, spec,
            {{START, "TASKS_START"}, {SAMPLE, "TASKS_SAMPLE"}, {STOP, "TASKS_STOP"}, {CALIBRATEOFFSET, "TASKS_CALIBRATEOFFSET"},
             {STARTED, "EVENTS_STARTED"}, {END, "EVENTS_END"}, {DONE, "EVENTS_DONE"}, {RESULTDONE, "EVENTS_RESULTDONE"},
             {CALIBRATEDONE, "EVENTS_CALIBRATEDONE"}, {STOPPED, "EVENTS_STOPPED"}, {LIMITH, "EVENTS_CH.LIMITH", 0, kChannels, 8},
             {LIMITL, "EVENTS_CH.LIMITL", 0, kChannels, 8}, {STATUS, "STATUS"}, {ENABLE, "ENABLE"},
             {PSELP, "CH.PSELP", 0, kChannels, 0x10}, {PSELN, "CH.PSELN", 0, kChannels, 0x10},
             {CONFIG, "CH.CONFIG", 0x0002'0000, kChannels, 0x10}, {LIMIT, "CH.LIMIT", 0x7FFF'8000, kChannels, 0x10},
             {RESOLUTION, "RESOLUTION", 1}, {OVERSAMPLE, "OVERSAMPLE"}, {SAMPLERATE, "SAMPLERATE"}, {PTR, "RESULT.PTR"},
             {MAXCNT, "RESULT.MAXCNT"}, {AMOUNT, "RESULT.AMOUNT"}}) {
  millivolts_[kVdd] = millivolts_[kVddh] = static_cast<int32_t>(param<int64_t>("vdd_mv", 3000));
  accept({0x63C, 0x640, 0x644, 0x648, 0xFFC});  // its anomalies' workarounds
}

void Saadc::input(std::string_view, uint32_t reg, uint32_t value) {
  if (reg >= millivolts_.size()) return;
  millivolts_[reg] = static_cast<int32_t>(value);
  for (AnalogListener* listener : listeners_) listener->voltages_changed();
}

void Saadc::on_write(uint32_t reg, uint32_t value) {
  if (reg == STATUS || reg == AMOUNT) return;
  reg_(reg) = value;
  if (reg == ENABLE && value == 0) on_reset();
}

void Saadc::on_task(uint32_t task) {
  if (!on()) return warn_once(task | 2, register_name(task) + " while ENABLE is 0 does nothing");
  switch (task) {
    case START:
      started_ = true;
      buffer_ = reg_(PTR);
      room_ = reg_(MAXCNT) & 0x7FFF;
      reg_(AMOUNT) = 0;
      return event(STARTED);
    case SAMPLE:
      if ((reg_(SAMPLERATE) & kTimer) != 0) {
        const uint32_t interval = std::max(1u, bits(reg_(SAMPLERATE), 0, 11));
        next_sample_ = chip_.now() + ticks_to_ns(interval, kClockHz);
      }
      return sample();
    case STOP:
      converting_.reset();
      converted_at_ = next_sample_ = kNever;
      started_ = false;
      accumulated_ = 0;
      schedule_next();
      return event(STOPPED);
    default:
      calibrated_at_ = chip_.now() + kCalibration;
      schedule_next();
  }
}

void Saadc::sample() {
  if (converting_) return warn_once(SAMPLE, "TASKS_SAMPLE before the last conversion was done: ignored");
  convert_next(0);
}

// The channels that are connected are converted one after the other.
void Saadc::convert_next(unsigned from) {
  converting_.reset();
  converted_at_ = kNever;
  for (unsigned channel = from; channel < kChannels; ++channel) {
    if (reg_(PSELP + 0x10 * channel) == 0) continue;
    converting_ = static_cast<uint8_t>(channel);
    converted_at_ = chip_.now() + conversion_time(channel);
    break;
  }
  schedule_next();
}

Time Saadc::conversion_time(unsigned channel) const {
  static constexpr Time kAcquisition[] = {3'000, 5'000, 10'000, 15'000, 20'000, 40'000, 40'000, 40'000};
  const uint32_t config = reg_(CONFIG + 0x10 * channel);
  const Time once = kAcquisition[bits(config, 16, 3)] + 2'000;
  return (config & kBurst) != 0 ? once << std::min(bits(reg_(OVERSAMPLE), 0, 4), 8u) : once;
}

double Saadc::selected_millivolts(uint32_t selection) const {
  constexpr uint32_t kVddSelection = 9, kVddhDividedBy5 = 13;
  if (selection >= 1 && selection <= 8) return millivolts_[selection - 1];
  if (selection == kVddSelection) return millivolts_[kVdd];
  if (selection == kVddhDividedBy5) return millivolts_[kVddh] / 5.0;
  return 0;
}

int16_t Saadc::result(unsigned channel) const {
  static constexpr double kGain[] = {1. / 6, 1. / 5, 1. / 4, 1. / 3, 1. / 2, 1, 2, 4};
  const uint32_t config = reg_(CONFIG + 0x10 * channel);
  const bool differential = (config & kDifferential) != 0;
  const double reference = (config & kVddReference) != 0 ? millivolts_[kVdd] / 4.0 : 600;
  const double negative = differential ? selected_millivolts(reg_(PSELN + 0x10 * channel) & 0x1F) : 0;
  const double positive = selected_millivolts(reg_(PSELP + 0x10 * channel) & 0x1F);
  const int width = static_cast<int>(8 + 2 * std::min(bits(reg_(RESOLUTION), 0, 3), 3u)) - (differential ? 1 : 0);
  const double full_scale = std::ldexp(1.0, width);
  const double value = std::floor((positive - negative) * kGain[bits(config, 8, 3)] / reference * full_scale + 0.5);
  return static_cast<int16_t>(std::clamp(value, differential ? -full_scale : 0, full_scale - 1));
}

void Saadc::channel_done() {
  const unsigned channel = *converting_;
  converted_at_ = kNever;
  event(DONE);
  const unsigned wanted = 1u << std::min(bits(reg_(OVERSAMPLE), 0, 4), 8u);
  const bool burst = (reg_(CONFIG + 0x10 * channel) & kBurst) != 0;
  if (!burst && ++accumulated_ < wanted) return convert_next(channel + 1);
  accumulated_ = 0;
  const int16_t value = result(channel);
  event(RESULTDONE);
  store(value);
  const uint32_t limits = reg_(LIMIT + 0x10 * channel);
  if (value >= static_cast<int16_t>(limits >> 16)) event(LIMITH + 8 * channel);
  if (value <= static_cast<int16_t>(limits)) event(LIMITL + 8 * channel);
  if (converting_) convert_next(channel + 1);
}

void Saadc::store(int16_t value) {
  if (!started_ || reg_(AMOUNT) >= room_) return warn_once(PTR, "a sample is done, but there is no buffer for it: it is lost");
  const uint8_t bytes[] = {static_cast<uint8_t>(value), static_cast<uint8_t>(value >> 8)};
  if (!dma_write(buffer_ + 2 * reg_(AMOUNT), bytes)) return;
  if (++reg_(AMOUNT) < room_) return;
  started_ = false;
  event(END);
}

void Saadc::schedule_next() {
  reg_(STATUS) = converting_.has_value();
  chip_.schedule(*this, std::min({converted_at_, calibrated_at_, next_sample_}));
}

void Saadc::on_time() {
  const Time now = chip_.now();
  if (converted_at_ <= now) channel_done();
  if (calibrated_at_ <= now) {
    calibrated_at_ = kNever;
    event(CALIBRATEDONE);
  }
  if (next_sample_ <= now) {
    next_sample_ += ticks_to_ns(std::max(1u, bits(reg_(SAMPLERATE), 0, 11)), kClockHz);
    sample();
  }
  schedule_next();
}

void Saadc::on_reset() {
  started_ = false;
  converting_.reset();
  accumulated_ = 0;
  converted_at_ = calibrated_at_ = next_sample_ = kNever;
  schedule_next();
}

void Saadc::on_state(StateIo& io) {
  io(millivolts_, started_, buffer_, room_, converting_, accumulated_, converted_at_, calibrated_at_, next_sample_);
}

std::unique_ptr<Model> make_saadc(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Saadc>(chip, spec); }

}  // namespace costar::target::nrf

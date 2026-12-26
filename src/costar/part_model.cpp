#include "costar/part_model.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <stdexcept>
#include <utility>

#include "costar/world.hpp"

namespace costar {

namespace {

constexpr int64_t kNeverDriven = -1;

uint32_t shift_of(const PartType::Register& reg, uint32_t lane) {
  return 8 * (reg.little_endian ? lane : reg.bytes - 1 - lane);
}
uint64_t all_bits(const PartType::Register& reg) {
  return reg.bytes == 8 ? ~uint64_t{0} : (uint64_t{1} << 8 * reg.bytes) - 1;
}
uint32_t to_counts(double value) {
  if (std::isnan(value)) return 0;
  const double limit = 2147483648.0;
  const double whole = std::trunc(value), rest = value - whole;
  const double rounded = rest >= 0.5 ? whole + 1 : rest <= -0.5 ? whole - 1 : whole;
  return static_cast<uint32_t>(static_cast<int32_t>(std::clamp(rounded, -limit, limit - 1)));
}

}  // namespace

PartModel::PartModel(PartSpec spec) : spec_(std::move(spec)) {
  if (spec_.spi ? !type().spi : !type().i2c) {
    throw std::invalid_argument(std::format("{} can't be on {}", type().name, spec_.spi ? "SPI" : "I2C"));
  }
  for (const PartPin& pin : spec_.pins) {
    if (!type().find_pin(pin.name)) throw std::invalid_argument(type().name + " has no pin " + pin.name);
  }
  for (const auto& [name, _] : spec_.initial) {
    if (!type().find_quantity(name)) throw std::invalid_argument(type().name + " doesn't measure " + name);
  }
  for (const PartType::Variable& variable : type().variables) variables_.push_back(variable.initial);
  timers_.resize(type().timers.size());
  fifos_.resize(type().fifos.size());
  levels_.assign(spec_.pins.size(), kNeverDriven);
}

std::vector<uint32_t> PartModel::drives() const {
  std::vector<uint32_t> machines;
  for (const PartPin& pin : spec_.pins) machines.push_back(pin.to.machine);
  return machines;
}

void PartModel::begin(World& world, uint32_t model, uint32_t part) {
  world_ = &world;
  model_ = model;
  part_ = part;
  measured_ = measured(world);
  run(type().on_reset);
  update();
}

void PartModel::wake(uint32_t index, uint64_t start, World&) {
  Timer& timer = timers_[index];
  if (timer.running != start) return;  // stopped or started again since
  timer.running = 0;
  run(type().timers[index].run);
  update();
}

bool PartModel::changed(const World& world) const { return measured(world) != measured_; }

void PartModel::look(World& world) {
  measured_ = measured(world);
  update();
}

void PartModel::state(target::StateIo& io) {
  io(pointer_, address_, address_left_, increments_, reads_, lane_, reading_, writing_, is_writing_,
     written_, previous_);
  for (Value& variable : variables_) io(variable.integer, variable.number);
  for (Timer& timer : timers_) io(timer.start, timer.running);
  io(fifos_, measured_, levels_);
}

// ── The bus ───────────────────────────────────────────────────────────

bool PartModel::start(uint16_t, bool read, World&) {
  commit();  // a repeated start ends a partly written register
  lane_ = 0;
  address_ = 0;
  address_left_ = read ? 0 : bus().address_bytes;
  if (!read) return true;
  const PartType::Register* reg = type().register_at(pointer_);
  return reg == nullptr || !reg->ready || reg->ready->evaluate(*this).truth();
}

bool PartModel::write(uint8_t byte, World&) {
  address_left_ > 0 ? take_address_byte(byte) : take_data_byte(byte);
  return true;
}

uint8_t PartModel::read(World&) { return next_byte(); }

void PartModel::stop(World&) {
  commit();
  lane_ = 0;
  address_left_ = 0;
  if (type().on_stop.empty()) return;
  run(type().on_stop);
  update();
}

void PartModel::select(World&) {
  lane_ = 0;
  address_ = 0;
  address_left_ = bus().address_bytes;
}

uint8_t PartModel::exchange(uint8_t mosi, World&) {
  if (address_left_ > 0) {
    take_address_byte(mosi);
    return 0xFF;
  }
  if (reads_) return next_byte();
  take_data_byte(mosi);
  return 0xFF;
}

// Only a whole register address moves the pointer: a part interrupted within
// one keeps the last.
void PartModel::take_address_byte(uint8_t byte) {
  address_ = address_ << 8 | byte;
  if (--address_left_ == 0) address_complete();
}

void PartModel::address_complete() {
  pointer_ = address_ & bus().address_mask;
  reads_ = (address_ & bus().read_bit) != 0;
  increments_ = bus().increment_bit == 0 || (address_ & bus().increment_bit) != 0;
  const PartType::Register* reg = type().register_at(pointer_);
  if (reg == nullptr || reg->on_select.empty()) return;
  run(reg->on_select);
  update();
}

void PartModel::take_data_byte(uint8_t byte) {
  const PartType::Register* reg = type().register_at(pointer_);
  if (reg == nullptr) return go_on();
  if (lane_ == 0) writing_ = reg->kept ? kept(*reg) : 0;
  const uint32_t shift = shift_of(*reg, lane_);
  writing_ = (writing_ & ~(uint64_t{0xFF} << shift)) | uint64_t{byte} << shift;
  is_writing_ = true;
  if (++lane_ < reg->bytes) return;
  commit();
  go_on();
}

// The register written so far: a transaction that ends within it leaves its
// other bytes as they were.
void PartModel::commit() {
  if (!is_writing_) return;
  is_writing_ = false;
  lane_ = 0;
  const PartType::Register* reg = type().register_at(pointer_);
  if (reg == nullptr) return;
  previous_ = reg->kept ? kept(*reg) : reads_as(*reg);
  written_ = writing_;
  if (reg->kept) keep(*reg, (previous_ & ~reg->writable) | (written_ & reg->writable));
  run(reg->on_write);
  update();
}

uint8_t PartModel::next_byte() {
  const PartType::Register* reg = type().register_at(pointer_);
  if (reg == nullptr) {
    go_on();
    return 0;
  }
  if (lane_ == 0) reading_ = reads_as(*reg);  // its bytes belong together
  const auto byte = static_cast<uint8_t>(reading_ >> shift_of(*reg, lane_));
  if (++lane_ < reg->bytes) return byte;
  lane_ = 0;
  if (!reg->on_read.empty()) {
    run(reg->on_read);
    update();
  }
  go_on();
  return byte;
}

void PartModel::go_on() {
  if (!increments_ || (bus().increment && !bus().increment->evaluate(*this).truth())) return;
  const PartType::Register* reg = type().register_at(pointer_);
  const auto next = reg != nullptr && reg->next ? static_cast<uint32_t>(reg->next->evaluate(*this).integer) : pointer_ + 1;
  pointer_ = next & bus().address_mask;
}

void PartModel::update() {
  for (const PartType::Output& output : type().outputs) {
    const uint32_t counts = to_counts(output.value.evaluate(*this).as_real() * output.per_unit);
    const auto found = device().values.find(output.reg);
    if ((found == device().values.end() ? 0 : found->second) == counts) continue;
    world_->machine(spec_.device.machine).set_register(spec_.device.device, output.reg, counts);
  }
  for (size_t i = 0; i < spec_.pins.size(); ++i) {
    const PartPin& pin = spec_.pins[i];
    const bool level = type().pins[*type().find_pin(pin.name)].level.evaluate(*this).truth();
    if (levels_[i] == level) continue;
    levels_[i] = level;
    world_->change_register(pin.to, pin.reg, pin.mask, level ? pin.mask : 0);
  }
}

// ── Its device ────────────────────────────────────────────────────────

const Registers& PartModel::device() const {
  return world_->machine(spec_.device.machine).devices().get<Registers>(spec_.device.device);
}

uint32_t PartModel::kept(const PartType::Register& reg) const {
  const auto& values = device().values;
  const auto found = values.find(kPartRegisters + reg.addresses[0]);
  return static_cast<uint32_t>((found == values.end() ? reg.reset : found->second) & all_bits(reg));
}

void PartModel::keep(const PartType::Register& reg, uint64_t value) {
  value &= all_bits(reg);
  if (value == kept(reg)) return;
  world_->machine(spec_.device.machine)
      .set_register(spec_.device.device, kPartRegisters + reg.addresses[0], static_cast<uint32_t>(value));
}

uint64_t PartModel::reads_as(const PartType::Register& reg) const {
  if (!reg.value) return kept(reg);
  return static_cast<uint64_t>(reg.value->evaluate(*this).integer) & all_bits(reg);
}

std::vector<uint32_t> PartModel::measured(const World& world) const {
  const Devices& devices = world.machine(spec_.device.machine).devices();
  const auto& values = devices.get<Registers>(devices.find(spec_.device.device))->values;
  std::vector<uint32_t> counts;
  for (const PartType::Quantity& quantity : type().quantities) {
    const auto found = values.find(quantity.reg);
    if (found != values.end()) {
      counts.push_back(found->second);
      continue;
    }
    const auto initial = spec_.initial.find(quantity.name);
    counts.push_back(to_counts((initial == spec_.initial.end() ? quantity.initial : initial->second) * quantity.per_unit));
  }
  return counts;
}

// ── What scripts see ──────────────────────────────────────────────────

Value PartModel::get(int name) const {
  const PartType::Name& what = type().names[static_cast<size_t>(name)];
  switch (what.kind) {
    case PartType::Name::Kind::Quantity: {
      const auto counts = static_cast<int32_t>(measured_[what.index]);
      return Value::of(counts / type().quantities[what.index].per_unit);
    }
    case PartType::Name::Kind::Variable: return variables_[what.index];
    case PartType::Name::Kind::Register: return Value::of(int64_t{kept(type().registers[what.index])});
    case PartType::Name::Kind::Field:
      return Value::of(static_cast<int64_t>(kept(type().registers[what.index]) >> what.shift & what.mask));
    case PartType::Name::Kind::Value: return type().values[what.index].value.evaluate(*this);
    case PartType::Name::Kind::Pointer: return Value::of(int64_t{pointer_});
    case PartType::Name::Kind::Written: return Value::of(static_cast<int64_t>(written_));
    case PartType::Name::Kind::Previous: return Value::of(static_cast<int64_t>(previous_));
  }
  return {};
}

void PartModel::set(int name, Value value) {
  const PartType::Name& what = type().names[static_cast<size_t>(name)];
  if (what.kind == PartType::Name::Kind::Variable) {
    variables_[what.index] = value;
    return;
  }
  const PartType::Register& reg = type().registers[what.index];
  const auto bits = static_cast<uint64_t>(value.integer);
  if (what.kind == PartType::Name::Kind::Register) return keep(reg, bits);
  keep(reg, (kept(reg) & ~(what.mask << what.shift)) | (bits & what.mask) << what.shift);
}

int64_t PartModel::time_us() const { return static_cast<int64_t>(world_->now() / 1000); }

void PartModel::start_timer(int index, double microseconds) {
  Timer& timer = timers_[static_cast<size_t>(index)];
  timer.running = ++timer.start;
  // At least a nanosecond: a timer that starts itself again lets time pass.
  constexpr double kLongest = 9e18;
  const double wait = std::isnan(microseconds) ? 1 : std::clamp(std::round(microseconds * 1000), 1.0, kLongest);
  world_->start_model_timer(model_, part_, static_cast<uint32_t>(index), timer.start,
                            time_add(world_->now(), static_cast<Time>(wait)));
}

void PartModel::stop_timer(int timer) { timers_[static_cast<size_t>(timer)].running = 0; }

int64_t PartModel::fifo_front(int index, size_t value) const {
  const auto& fifo = fifos_[static_cast<size_t>(index)];
  return fifo.empty() || value >= fifo.front().size() ? 0 : fifo.front()[value];
}

void PartModel::fifo_push(int index, std::vector<int64_t> entry) {
  auto& fifo = fifos_[static_cast<size_t>(index)];
  const PartType::Fifo& what = type().fifos[static_cast<size_t>(index)];
  if (fifo.size() == what.depth) {
    if (what.keeps_oldest) return;
    fifo.erase(fifo.begin());
  }
  fifo.push_back(std::move(entry));
}

void PartModel::fifo_pop(int index) {
  auto& fifo = fifos_[static_cast<size_t>(index)];
  if (!fifo.empty()) fifo.erase(fifo.begin());
}

// As after power-on, but for what it measures and the register address.
void PartModel::reset() {
  if (resetting_) return;  // on_reset resets it
  resetting_ = true;
  for (const PartType::Register& reg : type().registers) {
    if (reg.kept) keep(reg, reg.reset);
  }
  for (size_t i = 0; i < variables_.size(); ++i) variables_[i] = type().variables[i].initial;
  for (Timer& timer : timers_) timer.running = 0;
  for (auto& fifo : fifos_) fifo.clear();
  run(type().on_reset);
  resetting_ = false;
}

}  // namespace costar

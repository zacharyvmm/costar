#include "costar/fingerprint.hpp"

#include <bit>
#include <concepts>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>

#include "costar/part_file.hpp"
#include "costar/target/state_io.hpp"
#include "costar/target/svd.hpp"
#include "costar/target/translate/digest.hpp"

namespace costar {

namespace {

// A digest of values.  Each struct names all of its members, so that a new one
// doesn't compile before someone has decided whether runs depend on it.
class Print {
 public:
  template <class... T>
  static std::string of(const T&... values) {
    Print print;
    print.all(values...);
    return print.digest_.hex();
  }

 private:
  template <class... T>
  void all(const T&... values) {
    (put(values), ...);
  }

  // ── Values ──────────────────────────────────────────────────────────

  template <class T>
    requires(std::integral<T> || std::is_enum_v<T>)
  void put(T value) {
    const auto wide = static_cast<uint64_t>(value);
    digest_.add(static_cast<uint32_t>(wide)).add(static_cast<uint32_t>(wide >> 32));
  }
  void put(double value) { put(std::bit_cast<uint64_t>(value)); }
  void put(const std::string& text) { digest_.add(std::string_view(text)); }
  void put(const std::vector<uint8_t>& bytes) {
    put(bytes.size());
    digest_.add(std::span<const uint8_t>(bytes));
  }
  template <class T>
  void put(const std::vector<T>& items) {
    put(items.size());
    for (const T& item : items) put(item);
  }
  template <class T>
  void put(const std::optional<T>& item) {
    put(item.has_value());
    if (item) put(*item);
  }
  template <class T>
  void put(const std::shared_ptr<T>& item) {
    put(item != nullptr);
    if (item) put(*item);
  }
  template <class A, class B>
  void put(const std::pair<A, B>& both) {
    all(both.first, both.second);
  }
  template <class Key, class Value, class Less>
  void put(const std::map<Key, Value, Less>& items) {
    put(items.size());
    for (const auto& item : items) put(item);
  }
  template <class... T>
  void put(const std::variant<T...>& value) {
    put(value.index());
    std::visit([this](const auto& v) { put(v); }, value);
  }
  // What names its own members, for snapshots.
  template <class T>
  void put_state(T value) {
    target::StateIo io;
    value.state(io);
    put(io.take());
  }

  // ── The world ───────────────────────────────────────────────────────

  void put(const Endpoint& endpoint) {
    const auto& [machine, device] = endpoint;
    all(machine, device);
  }
  void put(const WireFault& fault) {
    const auto& [kind, from, until, delay, match, probability, bits, bit_rate, line] = fault;
    all(kind, from, until, delay, match, probability, bits, bit_rate, line);
  }
  void put(const RadioMedium::Link& link) {
    const auto& [path_loss_db, loss, corrupt] = link;
    all(path_loss_db, loss, corrupt);
  }
  void put(const RadioMedium::Pair& pair) {
    const auto& [from, to, link] = pair;
    all(from, to, link);
  }
  void put(const RadioMedium& radio) {
    const auto& [seed, everywhere, pairs, sent] = radio;
    all(seed, everywhere, pairs);
    (void)sent;  // state
  }
  void put(const Wire& wire) {
    const auto& [endpoints, latency, bits_per_second, bits_per_byte, byte_stream, shared_medium, protocol, usb, faults, echo,
                 seed, radio, quantum, medium_busy_until, sender_busy_until, sent_by] = wire;
    all(endpoints, latency, bits_per_second, bits_per_byte, byte_stream, shared_medium, usb, faults, echo, seed, radio);
    (void)protocol;  // for captures
    (void)quantum;   // its devices have it
    (void)medium_busy_until, (void)sender_busy_until, (void)sent_by;  // state
  }
  void put(const WiredPin& pin) {
    const auto& [kind, device, number, drives, listens, open_drain, adds_itself] = pin;
    all(kind, device, number, drives, listens, open_drain, adds_itself);
  }
  void put(const ContactBounce& bounce) {
    const auto& [time, edges, seed] = bounce;
    all(time, edges, seed);
  }
  void put(const GpioWire& wire) {
    const auto& [name, pins, invert, pull, delay, bounce] = wire;
    all(name, pins, invert, pull, delay, bounce);
  }
  void put(const CanFault& fault) {
    const auto& [what, nodes] = fault;
    all(what, nodes);
  }
  void put(const CanWire& wire) {
    const auto& [name, endpoints, bits_per_second, data_bits_per_second, seed, faults] = wire;
    all(name, endpoints, bits_per_second, data_bits_per_second, seed, faults);
  }
  void put(const LinFrame& frame) {
    const auto& [id, length, classic, response, period, first] = frame;
    all(id, length, classic, response, period, first);
  }
  void put(const LinSpec& lin) {
    const auto& [machine, bits_per_second, classic, frames] = lin;
    all(machine, bits_per_second, classic, frames);
  }
  void put(const UsbHostSpec& host) {
    const auto& [machine, attached] = host;
    all(machine, attached);
  }
  void put(const Input& input) { put_state(input); }
  void put(const PlantSpec& plant) {
    const auto& [type, period, params] = plant;
    all(type, period, params);
  }

  void put(const NackWindow& window) {
    const auto& [from, until] = window;
    all(from, until);
  }
  void put(const I2cBusSpec&) {}  // the variant tag identifies the bus
  void put(const I2cRegistersSpec& part) {
    const auto& [address, registers, address_bytes, register_bytes, little_endian, auto_increment, nacks] = part;
    all(address, registers, address_bytes, register_bytes, little_endian, auto_increment, nacks);
  }
  void put(const I2cEepromSpec& part) {
    const auto& [address, memory, address_bytes, page_size, write_time, nacks] = part;
    all(address, memory, address_bytes, page_size, write_time, nacks);
  }
  void put(const SpiNorSpec& part) {
    const auto& [chip_select, memory, jedec_id, page_size, program_time, erase_time] = part;
    all(chip_select, memory, jedec_id, page_size, program_time, erase_time);
  }
  void put(const PartPin& pin) {
    const auto& [name, to, reg, mask] = pin;
    all(name, to, reg, mask);
  }
  void put(const PartSpec& part) {
    const auto& [type, spi, address, device, pins, initial, nacks] = part;
    all(type != nullptr ? type->source : "", spi, address, device, pins, initial, nacks);
  }
  void put(const ModelSpec& model) {
    const auto& [bus, part] = model;
    all(bus, part);
  }

  // ── A machine ───────────────────────────────────────────────────────

  void put(const DeviceSpec& device) {
    const auto& [name, kind, irq, size, watchdog, pins, first_pin_register, quantum] = device;
    all(name, kind, irq, size, watchdog, pins, first_pin_register, quantum);
  }
  void put(const target::CoreSpec& core) {
    const auto& [type, hz, irq_lines, params, name, held_in_reset] = core;
    all(type, hz, irq_lines, params, name, held_in_reset);  // hooks say the name
  }
  void put(const target::MemorySpec& memory) {
    const auto& [name, base, size, writable, persistent, cores, erased] = memory;
    all(name, base, size, writable, persistent, cores, erased);
  }
  void put(const target::AliasSpec& alias) {
    const auto& [base, target, size, cores] = alias;
    all(base, target, size, cores);
  }
  void put(const target::StubRegister& reg) {
    const auto& [name, offset, value, writable, set, clear, after_reads, after, after_write] = reg;
    all(name, offset, value, writable, set, clear, after_reads, after, after_write);
  }
  void put(const target::PeripheralSpec& peripheral) {
    const auto& [type, name, base, size, irqs, params, cores, irq_cores, registers] = peripheral;
    all(type, name, base, size, irqs, params, cores, irq_cores, registers);
  }
  void put(const target::Svd::Field& field) {
    const auto& [name, bit, width, values] = field;
    all(name, bit, width, values);
  }
  void put(const target::Svd::Register& reg) {
    const auto& [peripheral, name, address, width, reset, writable, clears, sets, toggles, fields] = reg;
    all(peripheral, name, address, width, reset, writable, clears, sets, toggles, fields);
  }
  void put(const target::Svd::Block& block) {
    const auto& [peripheral, address, size] = block;
    all(peripheral, address, size);
  }
  void put(const target::Svd& svd) { all(svd.registers(), svd.blocks()); }
  void put(const target::BoardSpec& board) {
    const auto& [name, core, other_cores, memories, aliases, peripherals, svd, unmodelled, serial, quantum] = board;
    all(core, other_cores, memories, aliases, peripherals, svd, unmodelled, serial, quantum);
    (void)name;  // for messages
  }
  void put(const target::ElfImage::Segment& segment) {
    const auto& [address, bytes, executable] = segment;
    all(address, bytes, executable);
  }
  void put(const target::ElfImage::Symbol& symbol) {
    const auto& [name, address, size, kind, module, code_end] = symbol;
    all(name, address, size, kind, module, code_end);
  }
  void put(const target::ElfImage& image) {
    const auto& [machine, arm_profile, entry, segments, symbols, modules] = image;
    (void)arm_profile;  // checked when loading, no effect on execution
    all(machine, entry, segments, symbols, modules);
  }
  void put(const target::Hook& hook) { put_state(hook); }

  target::translate::Digest digest_;
};

}  // namespace

std::vector<FingerprintPart> fingerprint(const Scenario& scenario, World& world) {
  const auto& [name, file, overrides, duration, stall_limit, quantum, stack_check, machines, wires, gpio_wires, can_wires, lins,
               usb_hosts, models, inputs, plants, bridges, expected_trace, golden_filter, expectations, profile, sweeps,
               max_runs] = scenario;
  std::vector<FingerprintPart> parts;
  for (uint32_t id = 0; id < machines.size(); ++id) {
    // Those with block_ps, stack_check or qemu have no state to go on from.
    const auto& [machine, image, devices, own_stack_check, block_ps, target, qemu, console] = machines[id];
    const std::string its = "machine '" + machine + "' has ";
    parts.push_back({its + "other devices", Print::of(devices)});
    if (!target) continue;
    const auto& [board, device_names, types, translate, images, symbols, hooks, entry] = *target;
    parts.push_back({its + "another board", Print::of(board, device_names)});
    parts.push_back({its + "other firmware", Print::of(world.machine(id).target_cpu().firmware().image)});  // images, symbols and entry
    parts.push_back({its + "other hooks, calls to log or expected calls", Print::of(hooks)});
  }
  parts.push_back({"it has other wires", Print::of(wires, gpio_wires, can_wires, lins, usb_hosts)});
  parts.push_back({"it has other models", Print::of(models)});
  parts.push_back({"it has other plants", Print::of(plants)});
  parts.push_back({"it has other inputs", Print::of(inputs)});
  parts.push_back({"it has another quantum", Print::of(quantum.value_or(kDefaultQuantum))});
  return parts;
}

}  // namespace costar

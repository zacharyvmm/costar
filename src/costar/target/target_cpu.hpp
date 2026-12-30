#pragma once

#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "costar/cpu.hpp"
#include "costar/target/board.hpp"
#include "costar/target/elf.hpp"
#include "costar/target/hooks.hpp"
#include "costar/target/image_file.hpp"
#include "costar/target/system.hpp"

namespace costar::target {

// What a target binary runs on.
struct TargetSpec {
  BoardSpec board;
  // The machine's names for devices of the board, if not the board's own.
  std::map<std::string, std::string, std::less<>> device_names = {};
  const Catalog* types = &catalog();
  translate::Mode translate = translate::Mode::Off;
  // All that is in its memories at first; none: only the firmware it is made
  // with, in the format that its contents say.
  std::vector<ImageFile> images = {};
  std::vector<SymbolFile> symbols = {};
  std::vector<Hook> hooks = {};
  std::optional<uint32_t> entry = {};  // RISC-V reset PC, overriding the firmware's entry
};

// `firmware` as TargetSpec::images and symbols say.
Firmware load_firmware(const std::filesystem::path& firmware, const TargetSpec& spec);

// The board's devices, under the machine's names.
std::vector<DeviceSpec> devices_of(const TargetSpec& spec);

// Who needs to know a TargetCpu's Systems, which come and go: debuggers and
// observers (Core::observe()).
class SystemWatcher {
 public:
  virtual ~SystemWatcher() = default;
  // The power came on, or a snapshot was restored: nothing has been executed yet.
  virtual void started(System& system) = 0;
  // The power went, or another System is about to replace it.  It stays as it
  // was then for as long as the watcher keeps it.
  virtual void ended(std::unique_ptr<System>) {}
};

// A machine's CPU that runs a target binary: a System, built again at every
// power-on.  Persistent memories and the levels the world drives on inputs
// outlive it.
class TargetCpu final : public Cpu, private Outside, private CpuMemory {
 public:
  TargetCpu(const std::filesystem::path& firmware, TargetSpec spec, Outside& machine);

  void power_on(Time now) override;
  void power_off() override;
  bool has_reset_pin() const override { return true; }
  bool joins_medium(std::string_view device) const override;
  void hold_in_reset(bool held) override;

  State run(Time horizon) override;
  void advance_to(Time now) override;
  State state() const override;
  Time next_event() const override { return system_ ? system_->next_event() : kNever; }
  Time clock() const override { return system_ ? system_->now() : 0; }

  std::vector<DeviceSpec> devices() const override { return devices_of(spec_); }
  void receive(std::string_view device, Frame frame) override { receive_flagged(device, std::move(frame), 0); }
  void receive_flagged(std::string_view device, Frame frame, uint32_t flags) override;
  void input(std::string_view device, uint32_t reg, uint32_t value) override;
  std::optional<std::string> failure() const override;

  bool can_save() const override { return true; }
  std::vector<uint8_t> save() override;
  void restore(std::span<const uint8_t> snapshot) override;

  CpuMemory* memory() override { return system_ ? this : nullptr; }
  std::vector<CpuRegister> registers() override;
  void write_register(std::string_view name, uint64_t value) override;
  void set_breakpoint(uint64_t address, bool on) override;
  bool at_breakpoint() const override { return at_breakpoint_; }
  void pass_breakpoint() override { if (system_) system_->pass_breakpoints(); }
  size_t present_core() const override { return system_ ? system_->present_core() : 0; }

  // Hooks besides TargetSpec::hooks.  Snapshots have them all.  Throws
  // std::invalid_argument if the hook's names mean nothing in this firmware.
  void check_hook(const Hook& hook) const;
  void add_hook(const Hook& hook);
  void remove_hook(std::string_view name) { if (hooks_) hooks_->remove(name); }
  void add_first_hook(const Hook& hook);  // Hooks::add_first()
  // At the first instruction of a function: go back to its caller at once, as if
  // it had returned `value`.  Throws std::invalid_argument elsewhere, and where
  // the function can't return a number.
  void return_from_call(int64_t value);
  void check_return() const;
  // What the function that is about to start was called with; nullopt: none is.
  struct Call {
    std::string function;
    std::vector<std::pair<std::string, std::string>> arguments;  // names and values, as text
  };
  std::optional<Call> call() const;

  // For debuggers: nullptr when off.
  System* system() { return system_.get(); }
  // Its symbols, and the ELF files that they are from.
  const Firmware& firmware() const { return firmware_; }
  // nullptr: before the first power-on, or there is to be none.
  const translate::Translation* translation() const { return translation_.get(); }
  // Tell `watcher` (nullptr: nobody any more) about each System from now on,
  // and about the one there is, if there is one.
  void watch(SystemWatcher* watcher);

 private:
  std::string kind() const override { return "a target binary"; }

  // Outside, under the board's names.
  void send(Time at, std::string_view device, Frame frame) override { send_flagged(at, device, std::move(frame), 0); }
  void send_flagged(Time at, std::string_view device, Frame frame, uint32_t flags) override;
  void drive_pins(Time at, std::string_view device, const PinDrive& drive) override;
  bool pins_wired(std::string_view device) const override { return machine_.pins_wired(machine_name(device)); }
  uint32_t medium_of(std::string_view device) const override { return machine_.medium_of(machine_name(device)); }
  void set_output(Time at, std::string_view device, uint32_t reg, uint32_t value) override;
  void trace(Time at, std::string_view label, uint32_t value, std::string text) override;
  void log(Time at, std::string_view text) override;

  Symbol symbol(std::string_view name) const override;
  bool read(uint64_t address, std::span<uint8_t> to) const override;
  bool write(uint64_t address, std::span<const uint8_t> from) override;
  bool can_write(uint64_t address, size_t size) const override;
  bool fixed_addresses() const override { return true; }

  void translate();
  std::string_view machine_name(std::string_view board_device) const;
  std::string_view board_name(std::string_view machine_device) const;
  void report_stop();
  void end_system();
  std::unique_ptr<Hooks> make_hooks() const;
  void with_hooks(const std::function<void(Hooks&)>& add);
  void start_system();

  const std::string firmware_name_;
  const TargetSpec spec_;
  const Firmware firmware_;
  Outside& machine_;
  std::unique_ptr<System> system_;
  std::unique_ptr<Hooks> hooks_;  // nullptr: there never were any.  Goes before system_
  std::shared_ptr<translate::Translation> translation_;  // once the first power-on has asked for it
  SystemWatcher* watcher_ = nullptr;
  // Everything that starts before this has been executed (0: unknown, as
  // after a frame was sent).
  Time executed_to_ = 0;
  bool stop_reported_ = false;
  bool at_breakpoint_ = false;
  bool restoring_ = false;
  std::set<uint32_t> breakpoints_;
  System::Contents persistent_;  // memories, while the power is off
  std::map<std::pair<std::string, uint32_t>, uint32_t> inputs_;  // (board device, register) → what the world set
};

}  // namespace costar::target

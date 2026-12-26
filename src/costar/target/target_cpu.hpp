#pragma once

#include <filesystem>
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
#include "costar/target/system.hpp"

namespace costar::target {

// What a target binary runs on.
struct TargetSpec {
  BoardSpec board;
  // The machine's names for devices of the board, if not the board's own.
  std::map<std::string, std::string, std::less<>> device_names = {};
  const Catalog* types = &catalog();
  translate::Mode translate = translate::Mode::Off;
};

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

  State run(Time horizon) override;
  void advance_to(Time now) override;
  State state() const override;
  Time next_event() const override { return system_ ? system_->next_event() : kNever; }
  Time clock() const override { return system_ ? system_->now() : 0; }

  std::vector<DeviceSpec> devices() const override { return devices_of(spec_); }
  void receive(std::string_view device, Frame frame) override;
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

  // For debuggers: nullptr when off.
  System* system() { return system_.get(); }
  // nullptr: before the first power-on, or there is to be none.
  const translate::Translation* translation() const { return translation_.get(); }
  // Tell `watcher` (nullptr: nobody any more) about each System from now on,
  // and about the one there is, if there is one.
  void watch(SystemWatcher* watcher);

 private:
  std::string kind() const override { return "a target binary"; }

  // Outside, under the board's names.
  void send(Time at, std::string_view device, Frame frame) override;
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
  void start_system();

  const std::string firmware_name_;
  const ElfImage firmware_;
  const TargetSpec spec_;
  Outside& machine_;
  std::unique_ptr<System> system_;
  std::shared_ptr<translate::Translation> translation_;  // once the first power-on has asked for it
  SystemWatcher* watcher_ = nullptr;
  // Everything that starts before this has been executed (0: unknown, as
  // after a frame was sent).
  Time executed_to_ = 0;
  bool stop_reported_ = false;
  bool at_breakpoint_ = false;
  bool restoring_ = false;
  std::set<uint32_t> breakpoints_;
  std::map<std::string, std::vector<uint8_t>, std::less<>> persistent_;  // memories, while the power is off
  std::map<std::pair<std::string, uint32_t>, uint32_t> inputs_;  // (board device, register) → what the world set
};

}  // namespace costar::target

#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "costar/can_bus.hpp"
#include "costar/devices.hpp"
#include "costar/events.hpp"
#include "costar/gpio_wires.hpp"
#include "costar/host.hpp"
#include "costar/lookahead.hpp"
#include "costar/machine.hpp"
#include "costar/models.hpp"
#include "costar/next_events.hpp"
#include "costar/plant.hpp"
#include "costar/target/state_io.hpp"
#include "costar/time.hpp"
#include "costar/trace.hpp"
#include "costar/wires.hpp"

namespace costar {

// A machine stopped as stalled (see kDefaultStallLimit).
struct Stall {
  Time at;
  uint32_t machine;

  bool operator==(const Stall&) const = default;
};

// How finely machines that run ahead see each other over wires that take no
// time (World::set_quantum()).
constexpr Time kDefaultQuantum = microseconds(1);

// An exact point in a run: the same one however the run was sliced.
struct Position {
  // Where run_to_breakpoint() stopped a machine, which hasn't gone on since.  Its
  // hooks have been told that it is there.
  struct Stop {
    static constexpr uint64_t kNone = ~uint64_t{0};
    uint64_t machine = kNone;
    uint64_t core = 0;  // several may come to the same address at the same time
    uint64_t address = 0;
    uint64_t steps = 0;  // taken by then
    Time at = 0;

    explicit operator bool() const { return machine != kNone; }
    bool operator==(const Stop&) const = default;
  };

  uint64_t steps = 0;
  Time now = 0;
  Time ahead_to = 0;  // machines that run ahead have executed everything before this
  Stop stop = {};

  bool operator==(const Position&) const = default;
  // Whether a run that is here still comes to `other`.
  bool leads_to(const Position& other) const {
    return steps <= other.steps && now <= other.now && ahead_to <= other.ahead_to &&
           (!stop || stop == other.stop || ahead_to < other.ahead_to);
  }
};

// Machines, the wires between them, and the plant around them, sharing one
// virtual clock.
//
// Some machines run firmware at the world's instants, others ahead of them
// (see Cpu).  The world lets one run ahead to its horizon: the earliest time
// that anything outside it could reach it.  So nothing ever happens in a
// machine's past, and no result depends on how far ahead a machine ran.
class World {
 public:
  World() = default;
  World(const World&) = delete;
  World& operator=(const World&) = delete;

  // ── Building ────────────────────────────────────────────────────────
  // A machine that runs an image built for the host.
  Machine& add_machine(const std::filesystem::path& image, const std::vector<DeviceSpec>& devices = {});
  // A machine that runs a target binary on a board, whose devices it has.
  Machine& add_machine(const std::filesystem::path& firmware, target::TargetSpec target);
  // A machine on any other CPU that runs ahead (a QEMU guest, say).
  Machine& add_machine(const MakeCpu& make_cpu);
  // A machine with devices but no firmware: an endpoint the host drives.
  Machine& add_passive_machine(const std::vector<DeviceSpec>& devices);
  void connect(Wire wire);
  // Its pins' level is there from now on, its changes after its delay.
  void connect_pins(GpioWire wire);
  void connect_can(CanWire wire);
  // Answer the frames that arrive on `endpoint`, a channel, with `model`
  // (a device model; see models.hpp).  One model per endpoint.  Neither the
  // endpoint nor what the model touches may be on a machine that runs ahead:
  // put the model on a passive one, and wire that to it.
  void add_model(Endpoint endpoint, std::unique_ptr<Model> model);
  // For models: have Model::wake() called at `at`, before the frames that arrive
  // then are answered.
  void start_model_timer(uint32_t model, uint32_t part, uint32_t timer, uint64_t start, Time at);
  // For models: set the bits `mask` of a register to those of `value`: a pin that
  // the model drives.  A machine that runs ahead sees it at the next multiple of
  // the quantum, as a frame on a wire that takes no time.
  void change_register(const Endpoint& to, uint32_t reg, uint32_t mask, uint32_t value);
  // Step `plant` now and then every `period`.
  void add_plant(std::unique_ptr<Plant> plant, Time period);
  // Run a host action at `at` (for example, inject a frame or set a sensor).
  // It may act on any machine.
  void at(Time when, std::function<void()> action);
  // The same, but `action` acts only on `machine`: the others needn't wait
  // for it.
  void at(Time when, uint32_t machine, std::function<void()> action);
  // Run `stop`, a debugger's break, at `when`.  It is no part of the run: actions
  // have the same numbers with and without it, and a restored state forgets it.
  void break_at(Time when, std::function<void()> stop);
  // Connect a channel to the real host.  Not deterministic: see run_realtime().
  void bridge(Endpoint endpoint, std::unique_ptr<HostLink> link);
  // Firmware calls at one instant before a machine stops as stalled (see
  // kDefaultStallLimit); 0 never stops one.  For every machine, now and later.
  void set_stall_limit(uint64_t limit);
  // How much stack each thread may use (see StackCheck).  For every machine
  // whose image was built for the host, now and later;
  // Machine::set_stack_check overrides it for one.
  void set_stack_check(const StackCheck& check);
  // A frame on a wire with no latency and no transmission time reaches a
  // machine that runs ahead at the next multiple of `quantum`, not at once:
  // the sender would otherwise have to be waited for after every
  // instruction.  Machines that don't run ahead still get it at once.  Wires of
  // devices whose answers can't wait that long have a shorter one
  // (DeviceSpec::quantum).
  void set_quantum(Time quantum);
  // Called with each trace record as it is recorded (streaming output, say).
  void on_record(Trace::Sink sink) { trace_.set_sink(std::move(sink)); }

  // ── Running ─────────────────────────────────────────────────────────
  // Run until `until`, or until nothing is left to happen.  Time then reads
  // `until` (if finite), even if the last event was earlier.
  void run_until(Time until);
  void run() { run_until(kNever); }
  // Run every event up to `until`, leaving time at the last one.
  void run_events_until(Time until);
  // Steps taken so far.  A step handles everything due at one instant (host
  // events, then models, then CPUs, then routing); the sequence of steps is
  // the same however a run is sliced.  Executing machines ahead takes none.
  uint64_t steps() const { return steps_; }
  // Take steps until `count` have been taken.
  void run_steps(uint64_t count);
  // Let time pass to `until` without running anything: events due at
  // `until` stay pending.  Throws if anything is due before then.
  void idle_until(Time until);
  // Where the run is, and running to such a point, in a world built the same
  // way and given the same inputs at the same points.
  Position position() const { return {steps_, now_, ahead_to_, stop_.at == ahead_to_ ? stop_ : Position::Stop{}}; }
  void run_to(const Position& position);
  // Run until `machine` is about to execute the instruction at `address`:
  // true, with every machine that runs ahead stopped at that time.  False:
  // that didn't happen by `until`, where time now is.  From such a stop it goes
  // on, to the next time.  Throws if the machine
  // can't stop there (an image built for the host).
  bool run_to_breakpoint(uint32_t machine, uint64_t address, Time until);
  // For debuggers: do everything that starts before `limit`, and what the
  // world itself has to do at `limit`.  If the firmware of `leader`, a machine
  // that runs a target binary, stops at a breakpoint or watchpoint, or ends,
  // that is as far as every machine goes.  Returns the time reached: `limit`
  // if nothing stopped it.
  Time run_led_by(uint32_t leader, Time limit);
  // For debuggers: something was done to `machine`'s CPU behind the world's back.
  void touched(uint32_t machine) { touched_.add(machine); }
  // When the next event is due (nullopt: nothing will ever happen).
  std::optional<Time> next_event_time() const;
  // Run until `until`, keeping virtual time in step with wall-clock time and
  // taking frames from host links as they arrive.  Ends early once `stop`
  // returns true; it's asked about every millisecond.
  void run_realtime(Time until, const std::function<bool()>& stop = {});
  // Deliver frames that host links received, at the current virtual time.
  void poll_host();
  // From now on, deliver them at instants at which nothing else was due, and
  // tell `sink` each: delivered again at those times (at()), they make the same
  // run, without the host.
  using HostSink = std::function<void(Time, const Endpoint&, const Frame&)>;
  void record_host(HostSink sink) { host_sink_ = std::move(sink); }

  Time now() const { return now_; }
  // True when nothing is left to happen: no events, no timers, no awake CPU.
  bool quiescent() const { return !next_event_time().has_value(); }
  size_t machine_count() const { return machines_.size(); }
  Machine& machine(uint32_t id) { return *machines_.at(id); }
  const Machine& machine(uint32_t id) const { return *machines_.at(id); }
  // Whether any machine runs ahead.
  bool runs_ahead() const { return !ahead_.empty(); }
  // The last instant of the quantum that `at` is in.
  Time quantum_end(Time at) const { return next_quantum(at, quantum_) - 1; }
  const Trace& trace() const { return trace_; }
  // Every time a machine was stopped as stalled, in time order.
  std::vector<Stall> stalls() const;
  // Every thread that overran its stack, in time order.
  std::vector<StackOverrun> stack_overruns() const;
  // Every machine costar couldn't go on with, in time order.
  std::vector<CpuFailure> failures() const;
  // Machine::check_stacks() for every machine: at the end of a run, say.
  void check_stacks();
  // Each bridged channel, and where the host can reach its link (if it listens).
  std::vector<std::pair<Endpoint, std::string>> bridge_addresses() const;

  // ── Snapshots ───────────────────────────────────────────────────────
  // Between runs.  Only if every machine, model and plant can (an image
  // built for the host can't), no channel is bridged, and no host action has
  // scheduled another.
  bool can_save() const;
  // The world but for its trace: a part for the world itself and one for
  // each machine.
  using Saved = std::vector<std::vector<uint8_t>>;
  Saved save();
  // Go to a saved point, in a world built the same way and given the same
  // inputs (at()) in the same order, that hasn't run yet.  An action that
  // was skipped (skip_action()) is dropped from what is left to happen; without
  // any other that is, it throws std::runtime_error.
  // `before` is the trace until that point.
  void restore(const Saved& saved, std::vector<TraceRecord> before);
  // Leave out one at(), so that those after it are still the same ones.
  void skip_action();
  // From now on, before running, remember host actions once they have run, so
  // that rewind() can go back to before them.
  void remember_actions();
  // restore(), in the very world that was saved, whatever it did since: its
  // trace then ends after `records`.
  void rewind(const Saved& saved, size_t records);

 private:
  struct RunningPlant {
    std::unique_ptr<Plant> plant;
    Time period;
  };

  void restore_state(const Saved& saved);
  HostEvent::Action remembered(HostEvent::Action action);
  Machine& add(const std::optional<std::filesystem::path>& image, const std::vector<DeviceSpec>& devices,
               std::optional<target::TargetSpec> target);
  Machine& add(std::unique_ptr<Machine> built);

  // Do everything that starts before `limit`, in at most `count` steps.
  // Returns the limit, or the time run_to_breakpoint()'s machine stopped at.
  Time advance(Time limit, uint64_t count = ~uint64_t{0});
  // The same, until `machine` is about to execute the instruction at `address`.
  Time advance_to_breakpoint(uint32_t machine, uint64_t address, Time limit, uint64_t count = ~uint64_t{0});
  // Whether the world itself has something to do at `at`, the time of the next
  // event, before machines that run ahead go on from there.
  bool instant_due(Time at) const;
  bool step_due(Time at) const;
  void take_step(Time at);
  void step(Time at);
  void run_due_events();
  void catch_up(uint32_t machine);
  void run_models();
  void step_ahead(Time at);
  void route_outputs(Machine& sender);
  void apply(const HostEvent::RegisterChange& change);
  void route_pins(Machine& sender);
  void route_can(const Endpoint& from, const Frame& frame, uint32_t flags, Time sent);
  // What it said goes to its nodes, and it gets its next turn.
  void follow_up(uint32_t bus);
  // Tell the pins on a wire of the level that it has from `at` on.
  void send_levels(uint32_t wire, Time at);
  void apply(const HostEvent::PinLevel& level);
  void record_contentions();
  Time transit(const GpioWire& wire) const;
  void record_frame(const Endpoint& endpoint, Frame frame);
  // Let machines that run ahead do so, as far as nothing can reach them.
  // `limit`: as advance()'s.
  void run_ahead(Time at, Time& limit);

  // When a frame sent at `sent` over a wire that takes no time reaches a
  // machine that runs ahead.
  Time next_quantum(Time sent, Time quantum) const;
  // When the first of what is sent at `sent` or later can reach `machine` over
  // paths that take no time.  Each has a quantum, and no multiple of one need be
  // a multiple of another.
  Time first_quantum(uint32_t machine, Time sent) const;
  Time horizon_of(uint32_t machine, Time at, Time limit);
  // The first time that something which is planned already reaches `machine`: an
  // event of its own, or the next turn of a CAN bus that it is on.
  Time next_for(uint32_t machine) const;
  // The first time that `machine` might do something to others.
  Time next_act(uint32_t machine) const;
  // Look up again when the machines that were touched have something to do.
  void settle() const {
    if (!touched_.empty()) settle_touched();
  }
  void settle_touched() const;
  // Whether so many machines' times change at once that rebuilding a
  // NextEvents is faster than setting each.
  bool many_of(size_t changed) const { return changed > machines_.size() / 8 && machines_.size() > 1; }
  void changed_wiring() { influences_.assign(machines_.size(), std::nullopt); }
  void state(target::StateIo& io);

  Time now_ = 0;
  uint64_t steps_ = 0;
  Time ahead_to_ = 0;
  Position::Stop stop_;  // the last one, if its machine hasn't run since
  Time quantum_ = kDefaultQuantum;
  uint64_t stall_limit_ = kDefaultStallLimit;
  StackCheck stack_check_;
  Trace trace_;
  EventQueue events_;
  uint64_t actions_ = 0;       // scheduled so far
  std::set<uint64_t> skipped_;  // of these
  uint64_t breaks_ = 0;
  bool in_step_ = false;
  bool actions_nest_ = false;  // one scheduled another
  bool remembers_actions_ = false;
  std::map<uint64_t, std::function<void()>> past_actions_;  // every action, by number, if remembered
  std::vector<Wire> wires_;
  std::vector<std::vector<size_t>> wires_on_;  // each machine's
  std::vector<GpioNet> gpio_wires_;
  std::vector<CanBus> can_buses_;
  std::vector<Time> can_steps_;  // when each has a turn that is scheduled
  std::vector<std::vector<uint32_t>> can_on_;  // each machine's
  std::vector<uint32_t> gpio_changed_;  // wires with a new level at this instant
  std::vector<std::pair<Endpoint, std::unique_ptr<HostLink>>> bridges_;
  HostSink host_sink_;
  std::vector<RunningPlant> plants_;
  std::vector<std::pair<Endpoint, std::unique_ptr<Model>>> models_;

  // When machines next have something to do.  Machines report what is done to
  // them in `touched_`, and settle() brings the rest up to date.
  mutable Touched touched_;
  mutable NextEvents instants_;    // those that don't run ahead: 0 if a frame waits to be routed or answered
  mutable NextEvents ahead_times_;  // those that do: when they next execute something
  mutable NextEvents ahead_sends_;  // and when the first of their frames to route was sent
  mutable std::set<size_t> models_waiting_;  // models with a frame to answer, or a change to look at
  std::vector<std::vector<size_t>> models_on_;  // each machine's
  std::vector<uint32_t> ahead_;    // machines that run ahead
  std::vector<uint32_t> active_;   // machines that take part in the current step
  std::vector<uint32_t> senders_;  // those of them that sent something
  std::vector<std::optional<std::vector<Influence>>> influences_;  // on each machine; found when needed
  std::vector<std::pair<uint32_t, uint32_t>> touches_;  // a model on the first acts on the second
  std::optional<uint32_t> leader_;  // the machine that stops everything, at a breakpoint
  bool ends_with_leader_ = false;   // or when its firmware ends

  std::vector<std::unique_ptr<Machine>> machines_;  // Last: destroyed first.
};

}  // namespace costar

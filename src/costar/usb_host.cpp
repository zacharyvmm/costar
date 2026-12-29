#include "costar/usb_host.hpp"

#include <algorithm>
#include <array>
#include <deque>
#include <format>
#include <optional>
#include <utility>

#include "costar/usb_packets.hpp"
#include "costar/world.hpp"

namespace costar {

namespace {

using usb::Bus;
using usb::Pid;

constexpr const char* kCable = "usb";
constexpr const char* kPort = "port";
enum PortRegister : uint32_t { kPlugged, kSuspend, kState, kAddress, kProduct, kLineState, kBitRate, kBlocks, kBlockSize };

// USB 2.0 7.1.7 and 9.2.6, and what Linux waits on top.
constexpr Time kDebounce = milliseconds(100), kResetTime = milliseconds(50), kRecovery = milliseconds(10);
constexpr Time kAddressRecovery = milliseconds(2), kResumeTime = milliseconds(20);
// A device answers within 18 bit times; one whose controller runs ahead, a quantum later.
constexpr Time kNoAnswer = microseconds(100);
constexpr unsigned kTries = 3;
// A Nak that a device takes back with Ready, should that get lost.
constexpr Time kAskAgain = milliseconds(100);

constexpr uint8_t kIn = usb::kDirectionIn;
constexpr uint8_t kGetDescriptor = 6, kSetAddress = 5, kSetConfiguration = 9, kSetFeature = 3, kClearFeature = 1, kSetInterface = 11;
constexpr uint8_t kDeviceDescriptor = 1, kConfigurationDescriptor = 2, kStringDescriptor = 3, kInterfaceDescriptor = 4,
                  kEndpointDescriptor = 5, kBosDescriptor = 15, kReportDescriptor = 0x22;
constexpr uint8_t kHaltFeature = 0, kWakeFeature = 1;

using Setup = std::array<uint8_t, 8>;

Setup setup(uint8_t type, uint8_t request, uint32_t value, uint32_t index, size_t length) {
  const auto byte = [](size_t v, unsigned n) { return static_cast<uint8_t>(v >> 8 * n); };
  return {type, request, byte(value, 0), byte(value, 1), byte(index, 0), byte(index, 1), byte(length, 0), byte(length, 1)};
}

uint32_t little_endian(const Frame& bytes, size_t at, unsigned count) {
  uint32_t value = 0;
  for (unsigned i = 0; i < count && at + i < bytes.size(); ++i) value |= uint32_t{bytes[at + i]} << 8 * i;
  return value;
}
uint32_t big_endian(const Frame& bytes, size_t at) {
  uint32_t value = 0;
  for (unsigned i = 0; i < 4 && at + i < bytes.size(); ++i) value = value << 8 | bytes[at + i];
  return value;
}
void append(Frame& bytes, uint32_t value, unsigned count) {
  for (unsigned i = 0; i < count; ++i) bytes.push_back(static_cast<uint8_t>(value >> 8 * i));
}

std::string hex(std::span<const uint8_t> bytes) {
  std::string out;
  for (const uint8_t byte : bytes) out += std::format("{:02x}", byte);
  return out;
}

// What a transfer is for, and so who gets its result.
enum class Purpose : uint8_t {
  // Enumeration, in its order
  DeviceHead, Address, Device, BosHead, Bos, ConfigurationHead, Configuration, Languages, Manufacturer, Product, Serial, Configure,
  // Classes
  LineCoding, LineState, TtyIn, TtyOut, TtyNotice, HidIdle, HidDescriptor, HidIn, HidOut,
  DiskUnits, DiskCommand, DiskData, DiskStatus, DiskReset, Unstall,
  AllowWakeUp,
  Test,
};

struct Transfer {
  Purpose purpose = Purpose::Test;
  uint32_t tag = 0;
  Setup request{};      // on endpoint 0
  Frame data = {};      // to write; or what was read
  uint32_t length = 0;  // to read
  uint32_t done = 0;    // of the data to write
  uint8_t stage = 0;    // on endpoint 0
};

// An endpoint of the device's, and what waits for its turn there.
struct Pipe {
  uint8_t endpoint = 0;  // with its direction
  uint8_t type = 0;      // as in its descriptor: 0 control, 2 bulk, 3 interrupt
  uint16_t packet = 64;
  Time interval = 0;
  std::deque<Transfer> queue = {};
  bool toggle = false;
  Time not_before = 0;  // it said Nak, or has its interval to wait for
};

struct Interface {
  uint8_t number = 0, kind = 0, subclass = 0, protocol = 0;
  uint32_t report_descriptor = 0;  // HID: its length
  std::vector<uint8_t> endpoints = {};
};

// A SCSI command on its way through the bulk-only transport.
struct DiskJob {
  enum class For : uint8_t { Inquiry, Ready, Capacity, Sense, Test };
  For purpose = For::Test;
  Frame command = {};
  Frame data = {};      // to write; or what was read
  uint32_t length = 0;  // to read
};

class UsbHost final : public Model {
 public:
  explicit UsbHost(UsbHostSpec spec) : spec_(spec) {}

  void begin(World& world, uint32_t self) override {
    world_ = &world;
    self_ = self;
    write_port(kPlugged, spec_.attached);
    if (spec_.attached) plug(true);
  }

  bool can_save() const override { return true; }

  void receive(const Frame& frame, World&) override {
    if (frame.empty()) return;
    switch (static_cast<Bus>(frame[0])) {
      case Bus::Attached: return attached();
      case Bus::Detached: return detached();
      case Bus::WakeUp:
        if (state() == UsbState::Suspended && !resuming_) {
          note(0, "port woken");
          resume();
        }
        return;
      case Bus::Ready:
        if (frame.size() < 2) return;
        if (Pipe* pipe = pipe_of(frame[1])) pipe->not_before = std::min(pipe->not_before, now());
        // Endpoint 0 has one pipe for both directions.
        if ((frame[1] & 0xF) == 0) pipes_[0].not_before = std::min(pipes_[0].not_before, now());
        return next_turn();
      default: answer(frame);
    }
    next_turn();
  }

  void wake(uint32_t, uint32_t timer, uint64_t start, World&) override {
    if (timer == kPhase) {
      if (start == phase_) phase_over();
    } else if (start == asked_) {
      if (awaited_ != kNobody) no_answer();
    }
    next_turn();
  }

  bool changed(const World& world) const override {
    const Machine& machine = world.machine(spec_.machine);
    if (read_port(world, kPlugged, spec_.attached) != plugged_ || read_port(world, kSuspend, 0) != wants_suspend_) return true;
    if (tty_ != kNobody && (read_port(world, kLineState, 3) != line_state_ || read_port(world, kBitRate, 115'200) != bit_rate_)) return true;
    return machine.has_received("tty") || machine.has_received("hid") || machine.has_received("disk") || machine.has_received("transfers");
  }

  void look(World&) override {
    const bool plugged = read_port(*world_, kPlugged, spec_.attached) != 0;
    if (plugged != plugged_) plug(plugged);
    const bool suspend = read_port(*world_, kSuspend, 0) != 0;
    if (suspend != wants_suspend_) {
      wants_suspend_ = suspend;
      if (suspend) start_suspend(); else if (state() == UsbState::Suspended && !resuming_) resume();
    }
    if (tty_ != kNobody) set_line();
    Machine& machine = this->machine();
    while (std::optional<Frame> bytes = machine.receive("tty")) tty_waiting_.insert(tty_waiting_.end(), bytes->begin(), bytes->end());
    while (std::optional<Frame> report = machine.receive("hid")) reports_.push_back(std::move(*report));
    while (const std::optional<Frame> request = machine.receive("disk")) add_disk_request(*request);
    while (const std::optional<Frame> request = machine.receive("transfers")) add_test_transfer(*request);
    if (state() == UsbState::Configured) serve_classes();
    next_turn();
  }

  void state(target::StateIo& io) override {
    io(plugged_, wants_suspend_, resuming_, address_, failures_, phase_, asked_, awaited_, turn_, frames_from_, first_frame_);
    items(io, pipes_, [&](Pipe& p) {
      io(p.endpoint, p.type, p.packet, p.interval, p.toggle, p.not_before);
      items(io, p.queue, [&](Transfer& t) { io(t.purpose, t.tag, t.request, t.data, t.length, t.done, t.stage); });
    });
    items(io, interfaces_, [&](Interface& i) { io(i.number, i.kind, i.subclass, i.protocol, i.report_descriptor, i.endpoints); });
    items(io, jobs_, [&](DiskJob& j) { io(j.purpose, j.command, j.data, j.length); });
    io(device_, bos_, configuration_, language_, names_, tty_, tty_in_, tty_out_, line_state_, bit_rate_, tty_waiting_, reports_, disk_,
       disk_in_, disk_out_, disk_tag_, disk_ready_, disk_tries_, disk_errors_, disk_status_, enumerations_failed_);
  }

 private:
  static constexpr uint8_t kNobody = 0xFF;
  enum Timer : uint32_t { kPhase, kTurn };

  template <class Items, class F>
  static void items(target::StateIo& io, Items& all, F&& each) {
    const size_t count = io.count(all.size());
    if (io.restoring()) all.resize(count);
    for (auto& item : all) each(item);
  }

  Machine& machine() { return world_->machine(spec_.machine); }
  Time now() const { return world_->now(); }
  void send(Frame frame) { machine().send(kCable, std::move(frame)); }
  void note(uint32_t value, std::string text) { machine().note("usb", value, std::move(text)); }

  // ── The port's registers ────────────────────────────────────────────

  uint32_t read_port(const World& world, uint32_t reg, uint32_t otherwise) const {
    const Devices& devices = world.machine(spec_.machine).devices();
    const auto& values = devices.get<Registers>(devices.find(kPort))->values;
    const auto found = values.find(reg);
    return found == values.end() ? otherwise : found->second;
  }
  void write_port(uint32_t reg, uint32_t value) { machine().devices().get<Registers>(kPort).values[reg] = value; }
  UsbState state() const { return static_cast<UsbState>(read_port(*world_, kState, 0)); }
  void change_state(UsbState state) { write_port(kState, static_cast<uint32_t>(state)); }

  // ── The port ────────────────────────────────────────────────────────

  void plug(bool in) {
    plugged_ = in;
    send(usb::packet(in ? Bus::Power : Bus::NoPower));
    if (!in) forget("port unplugged");
  }

  void attached() {
    if (!plugged_ || state() != UsbState::None) return;
    note(0, "port attached");
    change_state(UsbState::Attached);
    failures_ = 0;
    wait(kDebounce);
  }

  void detached() {
    forget("port detached");
    // It may have been without power itself, and not know of the cable's.
    send(usb::packet(plugged_ ? Bus::Power : Bus::NoPower));
  }

  void forget(const char* why) {
    if (state() != UsbState::None) note(0, why);
    change_state(UsbState::None);
    ++phase_;
    resuming_ = false;
    device_.clear();
    stop_frames();
    fail_tests();
    reset_device();
  }

  // As after a bus reset: only endpoint 0, at address 0.
  void reset_device() {
    awaited_ = kNobody;
    ++asked_;
    address_ = 0;
    write_port(kAddress, 0);
    pipes_.assign(1, Pipe{});
    interfaces_.clear();
    tty_ = disk_ = kNobody;
    disk_ready_ = false;
    write_port(kBlocks, 0);
    std::erase_if(jobs_, [](const DiskJob& job) { return job.purpose != DiskJob::For::Test; });
  }

  void wait(Time time) { world_->start_model_timer(self_, 0, kPhase, ++phase_, time_add(now(), time)); }

  // Debounced, reset, recovered from a reset or a resume.
  void phase_over() {
    switch (state()) {
      case UsbState::Attached: return start_reset();
      case UsbState::Default:
        if (!frames_run()) {
          run_frames(Bus::Running);
          return wait(kRecovery);
        }
        return device_.empty() ? get_descriptor(Purpose::DeviceHead, kDeviceDescriptor, 0, 64) : set_address();
      case UsbState::Addressed: return get_descriptor(Purpose::Device, kDeviceDescriptor, 0, 18);
      case UsbState::Suspended:
        if (!frames_run()) {
          run_frames(Bus::Resumed);
          return wait(kRecovery);
        }
        resuming_ = false;
        change_state(UsbState::Configured);
        note(0, "port resumed");
        serve_classes();
        return start_suspend();
      default: return;
    }
  }

  void start_reset() {
    reset_device();
    stop_frames();
    change_state(UsbState::Default);
    send(usb::packet(Bus::Reset));
    wait(kResetTime);
  }

  bool frames_run() const { return frames_from_ != kNever; }
  uint32_t frame_number() const {
    return (first_frame_ + (frames_run() ? static_cast<uint32_t>((now() - frames_from_) / usb::kFrameTime) : 0)) & 0x7FF;
  }
  void run_frames(Bus how) {
    frames_from_ = now();
    send(usb::packet(how, {static_cast<uint8_t>(first_frame_), static_cast<uint8_t>(first_frame_ >> 8)}));
  }
  void stop_frames() {
    first_frame_ = frame_number();
    frames_from_ = kNever;
  }

  // ── Suspending ──────────────────────────────────────────────────────

  // If it is asked to, and can: else once the device is configured or awake.
  void start_suspend() {
    if (!wants_suspend_ || state() != UsbState::Configured) return;
    const bool wakes = configuration_.size() > 7 && (configuration_[7] & 0x20) != 0;
    if (wakes) return control(Purpose::AllowWakeUp, setup(0, kSetFeature, kWakeFeature, 0, 0));
    suspend();
  }

  void suspend() {
    if (!wants_suspend_ || state() != UsbState::Configured) return;
    stop_frames();
    // A transaction that is on its way is asked for again afterwards.
    awaited_ = kNobody;
    ++asked_;
    change_state(UsbState::Suspended);
    note(0, "port suspended");
    send(usb::packet(Bus::Suspended));
  }

  void resume() {
    resuming_ = true;
    wants_suspend_ = false;
    write_port(kSuspend, 0);
    send(usb::packet(Bus::Resuming));
    wait(kResumeTime);
  }

  // ── Transfers ───────────────────────────────────────────────────────

  Pipe* pipe_of(uint8_t endpoint) {
    const auto found = std::ranges::find(pipes_, endpoint, &Pipe::endpoint);
    return found == pipes_.end() ? nullptr : &*found;
  }

  void control(Purpose purpose, const Setup& request, Frame data = {}, uint32_t tag = 0) {
    Transfer transfer{.purpose = purpose, .tag = tag, .request = request, .data = std::move(data)};
    if ((request[0] & kIn) != 0) transfer.length = request[6] | uint32_t{request[7]} << 8;
    pipes_[0].queue.push_back(std::move(transfer));
  }
  void read(Purpose purpose, uint8_t endpoint, uint32_t length, uint32_t tag = 0) {
    pipe_of(endpoint)->queue.push_back({.purpose = purpose, .tag = tag, .length = length});
  }
  void write(Purpose purpose, uint8_t endpoint, Frame data, uint32_t tag = 0) {
    pipe_of(endpoint)->queue.push_back({.purpose = purpose, .tag = tag, .data = std::move(data)});
  }

  bool transacts() const {
    const UsbState state = this->state();
    return frames_run() && (state == UsbState::Default || state == UsbState::Addressed || state == UsbState::Configured);
  }

  // The bus is free: ask the next endpoint that has something to do.
  void next_turn() {
    if (awaited_ != kNobody || !transacts()) return;
    Time soonest = kNever;
    for (size_t i = 1; i <= pipes_.size(); ++i) {
      const size_t at = (turn_ + i) % pipes_.size();
      const Pipe& pipe = pipes_[at];
      if (pipe.queue.empty()) continue;
      if (about_to_restart(pipe)) continue;
      soonest = std::min(soonest, pipe.not_before);
      if (pipe.not_before > now()) continue;
      turn_ = static_cast<uint8_t>(at);
      return ask(pipe);
    }
    if (soonest != kNever) world_->start_model_timer(self_, 0, kTurn, ++asked_, soonest);
  }

  // Whether the endpoint begins with DATA0 again once the device has done this
  // request (USB 2.0, 9.1.1.5 and 9.4.5), whoever makes it.
  bool restarts(const Setup& request, uint8_t endpoint) const {
    if (request[0] == 2 && request[1] == kClearFeature && request[2] == kHaltFeature) return request[4] == endpoint;
    if (request[0] == 0 && request[1] == kSetConfiguration) return true;
    if (request[0] != 1 || request[1] != kSetInterface) return false;
    const auto interface = std::ranges::find(interfaces_, request[4], &Interface::number);
    return interface != interfaces_.end() && std::ranges::find(interface->endpoints, endpoint) != interface->endpoints.end();
  }
  // While such a request waits or runs, nobody knows which toggle counts.
  bool about_to_restart(const Pipe& pipe) const {
    return pipe.type != 0 && std::ranges::any_of(pipes_[0].queue, [&](const Transfer& t) { return restarts(t.request, pipe.endpoint); });
  }

  enum Stage : uint8_t { kSetup, kData, kStatus };

  // Whether the device sends the data of what is next on this pipe.
  static bool reads(const Pipe& pipe) {
    const Transfer& transfer = pipe.queue.front();
    if (pipe.type != 0) return (pipe.endpoint & kIn) != 0;
    const bool in = (transfer.request[0] & kIn) != 0 && transfer.length != 0;
    return transfer.stage == kStatus ? !in : in;
  }

  void ask(const Pipe& pipe) {
    const Transfer& transfer = pipe.queue.front();
    const uint8_t endpoint = pipe.endpoint & 0xF;
    awaited_ = turn_;
    if (pipe.type == 0 && transfer.stage == kSetup) {
      send(usb::packet(Pid::Setup, {address_, endpoint}, transfer.request));
    } else if (reads(pipe)) {
      send(usb::packet(Pid::In, {address_, endpoint}));
    } else {
      const auto data = std::span(transfer.data).subspan(transfer.done, piece(pipe));
      const Pid pid = usb::data_pid(pipe.toggle);
      send(usb::packet(Pid::Out, {address_, endpoint, static_cast<uint8_t>(pid)}, data));
    }
    // Longer than any packet and its answer take.
    world_->start_model_timer(self_, 0, kTurn, ++asked_, time_add(now(), kNoAnswer + 2 * (pipe.packet + 16) * 8 * Time{84}));
  }

  // How much of its data goes into the next packet.
  static size_t piece(const Pipe& pipe) {
    const Transfer& transfer = pipe.queue.front();
    if (pipe.type == 0 && transfer.stage == kStatus) return 0;
    return std::min<size_t>(pipe.packet, transfer.data.size() - transfer.done);
  }

  void no_answer() {
    Pipe& pipe = pipes_[std::exchange(awaited_, kNobody)];
    if (++failures_ < kTries) return;  // its turn comes again
    failures_ = 0;
    complete(pipe, UsbStatus::NoAnswer);
  }

  void answer(const Frame& frame) {
    if (awaited_ == kNobody || frame.size() < 2) return;
    Pipe& pipe = pipes_[awaited_];
    const uint8_t endpoint = pipe.type == 0 ? static_cast<uint8_t>(reads(pipe) && !is_setup(pipe) ? kIn : 0) : pipe.endpoint;
    if (frame[1] != endpoint) return;
    const auto pid = static_cast<Pid>(frame[0]);
    const bool data = pid == Pid::Data0 || pid == Pid::Data1;
    if (!data && pid != Pid::Ack && pid != Pid::Nak && pid != Pid::Stall) return;  // spoilt on the way
    if (data != ((endpoint & kIn) != 0) && pid != Pid::Nak && pid != Pid::Stall) return;
    awaited_ = kNobody;
    ++asked_;
    failures_ = 0;
    switch (pid) {
      case Pid::Nak: pipe.not_before = time_add(now(), kAskAgain); break;
      case Pid::Stall: complete(pipe, UsbStatus::Stall); break;
      case Pid::Ack: written(pipe); break;
      default:
        send(usb::packet(Pid::Ack, {address_, endpoint}));
        // A packet that comes again was heard: only the Ack got lost.
        if ((pid == Pid::Data1) == pipe.toggle) arrived(pipe, std::span(frame).subspan(2));
    }
  }

  static bool is_setup(const Pipe& pipe) { return pipe.type == 0 && pipe.queue.front().stage == kSetup; }

  void written(Pipe& pipe) {
    Transfer& transfer = pipe.queue.front();
    if (is_setup(pipe)) {
      pipe.toggle = true;
      const bool has_data = transfer.length != 0 || !transfer.data.empty();
      transfer.stage = has_data ? kData : kStatus;
      return;
    }
    if (pipe.type == 0 && transfer.stage == kStatus) return complete(pipe, UsbStatus::Ok);
    transfer.done += static_cast<uint32_t>(piece(pipe));
    pipe.toggle = !pipe.toggle;
    if (transfer.done < transfer.data.size()) return;
    if (pipe.type != 0) return complete(pipe, UsbStatus::Ok);
    transfer.stage = kStatus;
    pipe.toggle = true;
  }

  void arrived(Pipe& pipe, std::span<const uint8_t> data) {
    Transfer& transfer = pipe.queue.front();
    if (pipe.type == 0 && transfer.stage == kStatus) return complete(pipe, UsbStatus::Ok);
    pipe.toggle = !pipe.toggle;
    transfer.data.insert(transfer.data.end(), data.begin(), data.end());
    if (data.size() >= pipe.packet && transfer.data.size() < transfer.length) return;
    if (transfer.data.size() > transfer.length) transfer.data.resize(transfer.length);
    if (pipe.type != 0) return complete(pipe, UsbStatus::Ok);
    transfer.stage = kStatus;
    pipe.toggle = true;
  }

  void complete(Pipe& pipe, UsbStatus status) {
    Transfer transfer = std::move(pipe.queue.front());
    pipe.queue.pop_front();
    pipe.not_before = pipe.type == 3 ? time_add(now(), pipe.interval) : now();
    if (pipe.type == 0 && status == UsbStatus::Ok) {
      for (Pipe& other : pipes_) {
        if (other.type != 0 && restarts(transfer.request, other.endpoint)) other.toggle = false;
      }
    }
    const uint32_t size = static_cast<uint32_t>(transfer.data.size());
    static constexpr const char* kTypes[] = {"control", "isochronous", "bulk", "interrupt"};
    const std::string where = pipe.type == 0 ? hex(transfer.request) : std::format("{:02x}", pipe.endpoint);
    std::string text = std::format("{} {} {} {}", address_, kTypes[pipe.type], where, name_of(status));
    if (size != 0) text += " " + hex(transfer.data);
    note(size, std::move(text));
    done(std::move(transfer), pipe.endpoint, status);
  }

  void done(Transfer transfer, uint8_t endpoint, UsbStatus status) {
    if (transfer.purpose <= Purpose::Configure) return enumerated(transfer.purpose, transfer.data, status);
    const bool ok = status == UsbStatus::Ok;
    switch (transfer.purpose) {
      case Purpose::TtyIn:
        if (!ok) return;
        if (!transfer.data.empty()) machine().send("tty", std::move(transfer.data));
        return read(Purpose::TtyIn, endpoint, pipe_of(endpoint)->packet);
      case Purpose::TtyNotice:
        if (ok) read(Purpose::TtyNotice, endpoint, pipe_of(endpoint)->packet);
        return;
      case Purpose::HidIn:
        if (!ok) return;
        if (!transfer.data.empty()) machine().send("hid", std::move(transfer.data));
        return read(Purpose::HidIn, endpoint, pipe_of(endpoint)->packet);
      case Purpose::DiskUnits:
      case Purpose::DiskCommand:
      case Purpose::DiskData:
      case Purpose::DiskStatus:
      case Purpose::DiskReset: return disk_step(transfer, endpoint, status);
      case Purpose::Unstall:
        if (transfer.tag != 0) read(Purpose::DiskStatus, disk_in_, 13);
        return serve_classes();
      case Purpose::TtyOut: return serve_classes();
      case Purpose::AllowWakeUp: return suspend();
      case Purpose::Test: {
        Frame result{static_cast<uint8_t>(transfer.tag), static_cast<uint8_t>(status)};
        const bool in = (endpoint & kIn) != 0 || (endpoint == 0 && (transfer.request[0] & kIn) != 0);
        if (in) result.insert(result.end(), transfer.data.begin(), transfer.data.end());
        return machine().send("transfers", std::move(result));
      }
      default: return;
    }
  }

  // ── Enumeration ─────────────────────────────────────────────────────

  void get_descriptor(Purpose purpose, uint8_t type, uint8_t index, uint32_t length, uint32_t language = 0) {
    control(purpose, setup(kIn, kGetDescriptor, uint32_t{type} << 8 | index, language, length));
  }

  void set_address() { control(Purpose::Address, setup(0, kSetAddress, 1, 0, 0)); }

  void enumerated(Purpose step, const Frame& data, UsbStatus status) {
    const bool ok = status == UsbStatus::Ok;
    // Devices may do without these.
    const bool optional = step == Purpose::BosHead || step == Purpose::Bos || (step >= Purpose::Languages && step <= Purpose::Serial);
    if (!ok && !optional) return failed(step);
    switch (step) {
      case Purpose::DeviceHead:
        if (data.size() < 8) return failed(step);
        device_ = data;
        reset_device();
        pipes_[0].packet = std::max<uint16_t>(device_[7], 8);
        stop_frames();
        send(usb::packet(Bus::Reset));
        return wait(kResetTime);
      case Purpose::Address:
        address_ = 1;
        write_port(kAddress, address_);
        change_state(UsbState::Addressed);
        return wait(kAddressRecovery);
      case Purpose::Device:
        if (data.size() < 18) return failed(step);
        device_ = data;
        write_port(kProduct, little_endian(data, 8, 2) << 16 | little_endian(data, 10, 2));
        names_.assign(3, "");
        if (little_endian(data, 2, 2) > 0x200) return get_descriptor(Purpose::BosHead, kBosDescriptor, 0, 5);
        return get_descriptor(Purpose::ConfigurationHead, kConfigurationDescriptor, 0, 9);
      case Purpose::BosHead:
        if (ok && data.size() >= 5) return get_descriptor(Purpose::Bos, kBosDescriptor, 0, little_endian(data, 2, 2));
        [[fallthrough]];
      case Purpose::Bos:
        bos_ = step == Purpose::Bos ? data : Frame{};
        return get_descriptor(Purpose::ConfigurationHead, kConfigurationDescriptor, 0, 9);
      case Purpose::ConfigurationHead:
        if (data.size() < 9) return failed(step);
        return get_descriptor(Purpose::Configuration, kConfigurationDescriptor, 0, little_endian(data, 2, 2));
      case Purpose::Configuration:
        configuration_ = data;
        if (data.size() < 9 || !parse_configuration()) return failed(step);
        if (device_[14] == 0 && device_[15] == 0 && device_[16] == 0) return configure();
        return get_descriptor(Purpose::Languages, kStringDescriptor, 0, 255);
      case Purpose::Languages:
        language_ = data.size() >= 4 ? little_endian(data, 2, 2) : 0;
        return data.size() >= 4 ? next_name(0) : configure();
      case Purpose::Manufacturer:
      case Purpose::Product:
      case Purpose::Serial: {
        const auto n = static_cast<size_t>(step) - static_cast<size_t>(Purpose::Manufacturer);
        for (size_t i = 2; i + 1 < data.size(); i += 2) {
          const uint32_t unit = little_endian(data, i, 2);
          names_[n] += unit >= 0x20 && unit < 0x7F ? static_cast<char>(unit) : '?';
        }
        return next_name(n + 1);
      }
      case Purpose::Configure: return configured();
      default: return;
    }
  }

  void next_name(size_t n) {
    for (; n < 3; ++n) {
      if (device_[14 + n] == 0) continue;
      return get_descriptor(static_cast<Purpose>(static_cast<size_t>(Purpose::Manufacturer) + n), kStringDescriptor, device_[14 + n], 255,
                            language_);
    }
    configure();
  }

  void configure() { control(Purpose::Configure, setup(0, kSetConfiguration, configuration_[5], 0, 0)); }

  void failed(Purpose step) {
    static constexpr const char* kSteps[] = {"device descriptor", "address", "device descriptor", "BOS", "BOS", "configuration descriptor",
                                             "configuration descriptor", "languages", "string", "string", "string", "configuration"};
    note(0, std::string("port failed: ") + kSteps[static_cast<size_t>(step)]);
    device_.clear();
    if (++enumerations_failed_ < kTries) return start_reset();
    enumerations_failed_ = 0;
    ++phase_;
    change_state(UsbState::Failed);
    fail_tests();
    reset_device();
  }

  bool parse_configuration() {
    interfaces_.clear();
    pipes_.resize(1);
    bool alternate = false;  // costar uses the first setting of each interface
    for (size_t at = 0; at + 2 <= configuration_.size();) {
      const uint8_t length = configuration_[at], type = configuration_[at + 1];
      if (length < 2 || at + length > configuration_.size()) return false;
      const auto byte = [&](size_t n) { return n < length ? configuration_[at + n] : uint8_t{0}; };
      if (type == kInterfaceDescriptor) {
        alternate = byte(3) != 0;
        if (!alternate) interfaces_.push_back({.number = byte(2), .kind = byte(5), .subclass = byte(6), .protocol = byte(7)});
      } else if (type == kEndpointDescriptor && !alternate && !interfaces_.empty()) {
        const auto kind = static_cast<uint8_t>(byte(3) & 3);
        const auto packet = static_cast<uint16_t>((byte(4) | byte(5) << 8) & 0x7FF);
        interfaces_.back().endpoints.push_back(byte(2));
        if (packet == 0) return false;
        if (kind == 2 || kind == 3) {
          pipes_.push_back({.endpoint = byte(2), .type = kind, .packet = packet, .interval = milliseconds(std::max<uint8_t>(byte(6), 1))});
        }
      } else if (type == 0x21 && !alternate && !interfaces_.empty() && interfaces_.back().kind == 3) {
        interfaces_.back().report_descriptor = byte(7) | uint32_t{byte(8)} << 8;
      }
      at += length;
    }
    return true;
  }

  void configured() {
    change_state(UsbState::Configured);
    enumerations_failed_ = 0;
    std::string names;
    for (const std::string& name : names_) names += name.empty() ? "" : " " + name;
    note(read_port(*world_, kProduct, 0), std::format("port configured {:04x}:{:04x}{}", little_endian(device_, 8, 2), little_endian(device_, 10, 2), names));
    device_.clear();  // for the next time
    for (uint8_t i = 0; i < interfaces_.size(); ++i) {
      const Interface& interface = interfaces_[i];
      if (interface.kind == 2 && interface.subclass == 2) start_tty(i);
      if (interface.kind == 3) start_hid(interface);
      if (interface.kind == 8 && interface.subclass == 6 && interface.protocol == 0x50) start_disk(i);
    }
    serve_classes();
    start_suspend();
  }

  // An endpoint of the interface's: bulk or interrupt, in or out.
  uint8_t endpoint_of(const Interface& interface, uint8_t type, bool in) {
    for (const uint8_t endpoint : interface.endpoints) {
      const Pipe* pipe = pipe_of(endpoint);
      if (pipe != nullptr && pipe->type == type && ((endpoint & kIn) != 0) == in) return endpoint;
    }
    return kNobody;
  }

  // Send what waits for the drivers.
  void serve_classes() {
    if (state() != UsbState::Configured) return;
    if (tty_ != kNobody && !tty_waiting_.empty() && pipe_of(tty_out_)->queue.empty()) {
      write(Purpose::TtyOut, tty_out_, Frame(tty_waiting_.begin(), tty_waiting_.end()));
      tty_waiting_.clear();
    }
    for (; !reports_.empty(); reports_.pop_front()) write_report(reports_.front());
    start_disk_job();
  }

  // ── CDC ACM ─────────────────────────────────────────────────────────

  void start_tty(uint8_t index) {
    if (tty_ != kNobody || index + 1u >= interfaces_.size()) return;
    const Interface &control_interface = interfaces_[index], &data = interfaces_[index + 1];
    if (data.kind != 10) return;
    tty_in_ = endpoint_of(data, 2, true);
    tty_out_ = endpoint_of(data, 2, false);
    if (tty_in_ == kNobody || tty_out_ == kNobody) return;
    tty_ = control_interface.number;
    line_state_ = bit_rate_ = 0;
    set_line();
    read(Purpose::TtyIn, tty_in_, pipe_of(tty_in_)->packet);
    const uint8_t notices = endpoint_of(control_interface, 3, true);
    if (notices != kNobody) read(Purpose::TtyNotice, notices, pipe_of(notices)->packet);
  }

  void set_line() {
    if (state() != UsbState::Configured) return;
    if (const uint32_t rate = read_port(*world_, kBitRate, 115'200); rate != bit_rate_) {
      bit_rate_ = rate;
      Frame coding;
      append(coding, rate, 4);
      coding.insert(coding.end(), {0, 0, 8});  // 8N1
      control(Purpose::LineCoding, setup(0x21, 0x20, 0, tty_, coding.size()), coding);
    }
    if (const uint32_t lines = read_port(*world_, kLineState, 3); lines != line_state_) {
      line_state_ = lines;
      control(Purpose::LineState, setup(0x21, 0x22, lines, tty_, 0));
    }
  }

  // ── HID ─────────────────────────────────────────────────────────────

  void start_hid(const Interface& interface) {
    const uint8_t in = endpoint_of(interface, 3, true);
    if (in == kNobody) return;
    control(Purpose::HidIdle, setup(0x21, 0x0A, 0, interface.number, 0));
    if (interface.report_descriptor != 0) {
      control(Purpose::HidDescriptor, setup(kIn | 1, kGetDescriptor, kReportDescriptor << 8, interface.number, interface.report_descriptor));
    }
    read(Purpose::HidIn, in, pipe_of(in)->packet);
  }

  // To the first HID interface that takes reports on an endpoint, or else to the
  // first by a request.
  void write_report(const Frame& report) {
    const Interface* first = nullptr;
    for (const Interface& interface : interfaces_) {
      if (interface.kind != 3) continue;
      if (first == nullptr) first = &interface;
      const uint8_t out = endpoint_of(interface, 3, false);
      if (out != kNobody) return write(Purpose::HidOut, out, report);
    }
    if (first == nullptr) return note(0, "port has no HID device for a report");
    control(Purpose::HidOut, setup(0x21, 9, 0x200, first->number, report.size()), report);
  }

  // ── Mass storage ────────────────────────────────────────────────────

  void start_disk(uint8_t index) {
    if (disk_ != kNobody) return;
    const Interface& interface = interfaces_[index];
    disk_in_ = endpoint_of(interface, 2, true);
    disk_out_ = endpoint_of(interface, 2, false);
    if (disk_in_ == kNobody || disk_out_ == kNobody) return;
    disk_ = interface.number;
    disk_tries_ = 0;
    control(Purpose::DiskUnits, setup(0xA1, 0xFE, 0, disk_, 1));
  }

  void add_disk_request(const Frame& request) {
    const size_t length = request.size() > 4 ? request[4] : 0;
    if (length == 0 || length > 16 || request.size() < 5 + length) return note(0, "port got a malformed disk request");
    jobs_.push_back({.command = Frame(request.begin() + 5, request.begin() + 5 + static_cast<ptrdiff_t>(length)),
                     .data = Frame(request.begin() + 5 + static_cast<ptrdiff_t>(length), request.end()),
                     .length = little_endian(request, 0, 4)});
  }

  // Before those that wait: the tests' wait for the disk.
  void add_job(DiskJob job) { jobs_.push_front(std::move(job)); }

  void start_disk_job() {
    if (disk_ == kNobody || jobs_.empty() || disk_busy()) return;
    if (jobs_.front().purpose == DiskJob::For::Test && !disk_ready_) return;
    const DiskJob& job = jobs_.front();
    Frame wrapper{'U', 'S', 'B', 'C'};
    append(wrapper, ++disk_tag_, 4);
    append(wrapper, job.length != 0 ? job.length : static_cast<uint32_t>(job.data.size()), 4);
    wrapper.push_back(job.length != 0 ? kIn : 0);
    wrapper.push_back(0);  // unit
    wrapper.push_back(static_cast<uint8_t>(job.command.size()));
    wrapper.insert(wrapper.end(), job.command.begin(), job.command.end());
    wrapper.resize(31);
    disk_errors_ = 0;
    write(Purpose::DiskCommand, disk_out_, std::move(wrapper));
  }

  bool disk_busy() {
    const auto is_disk = [](const Transfer& t) { return t.purpose >= Purpose::DiskUnits && t.purpose <= Purpose::Unstall; };
    return std::ranges::any_of(pipes_, [&](const Pipe& pipe) { return std::ranges::any_of(pipe.queue, is_disk); });
  }

  // And then, if asked to, read the command's status.
  void unstall(uint8_t endpoint, bool then_status) {
    control(Purpose::Unstall, setup(2, kClearFeature, kHaltFeature, endpoint, 0), {}, then_status ? 1 : 0);
  }

  void disk_step(const Transfer& transfer, uint8_t endpoint, UsbStatus status) {
    switch (transfer.purpose) {
      case Purpose::DiskUnits:  // devices with one unit may stall this
        add_job({.purpose = DiskJob::For::Inquiry, .command = {0x12, 0, 0, 0, 36, 0}, .length = 36});
        return start_disk_job();
      case Purpose::DiskCommand: {
        if (status != UsbStatus::Ok) return reset_disk();
        const DiskJob& job = jobs_.front();
        if (job.length != 0) return read(Purpose::DiskData, disk_in_, job.length);
        if (!job.data.empty()) return write(Purpose::DiskData, disk_out_, job.data);
        return read(Purpose::DiskStatus, disk_in_, 13);
      }
      case Purpose::DiskData:
        if (status == UsbStatus::NoAnswer) return reset_disk();
        if ((endpoint & kIn) != 0) jobs_.front().data = transfer.data;
        if (status == UsbStatus::Stall) return unstall(endpoint, /*then_status=*/true);
        return read(Purpose::DiskStatus, disk_in_, 13);
      case Purpose::DiskStatus:
        if (status == UsbStatus::Stall && disk_errors_++ == 0) return unstall(endpoint, /*then_status=*/true);
        if (status != UsbStatus::Ok || transfer.data.size() != 13 || little_endian(transfer.data, 0, 4) != 0x5342'5355 ||
            little_endian(transfer.data, 4, 4) != disk_tag_ || transfer.data[12] > 1) {
          return reset_disk();
        }
        return disk_job_done(transfer.data[12]);
      case Purpose::DiskReset: return disk_job_done(2);
      default: return;
    }
  }

  void reset_disk() {
    control(Purpose::DiskReset, setup(0x21, 0xFF, 0, disk_, 0));
    unstall(disk_in_, /*then_status=*/false);
    unstall(disk_out_, /*then_status=*/false);
  }

  void disk_job_done(uint8_t status) {
    DiskJob job = std::move(jobs_.front());
    jobs_.pop_front();
    using For = DiskJob::For;
    switch (job.purpose) {
      case For::Inquiry: add_job({.purpose = For::Ready, .command = {0, 0, 0, 0, 0, 0}}); break;
      case For::Ready:
        if (status == 0) {
          add_job({.purpose = For::Capacity, .command = {0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0}, .length = 8});
        } else if (++disk_tries_ < 5) {
          // Reading why it isn't ready clears that.
          add_job({.purpose = For::Ready, .command = {0, 0, 0, 0, 0, 0}});
          add_job({.purpose = For::Sense, .command = {3, 0, 0, 0, 18, 0}, .length = 18});
        }
        break;
      case For::Capacity:
        if (status != 0 || job.data.size() < 8) break;
        write_port(kBlocks, big_endian(job.data, 0) + 1);
        write_port(kBlockSize, big_endian(job.data, 4));
        disk_ready_ = true;
        note(0, std::format("port disk {} blocks of {}", big_endian(job.data, 0) + 1, big_endian(job.data, 4)));
        break;
      case For::Sense:
        if (disk_status_) disk_result(*std::exchange(disk_status_, std::nullopt), job.data, {});
        break;
      case For::Test:
        if (status == 1) {
          disk_status_ = status;
          add_job({.purpose = For::Sense, .command = {3, 0, 0, 0, 18, 0}, .length = 18});
        } else {
          disk_result(status, {}, job.length != 0 ? job.data : Frame{});
        }
        break;
    }
    start_disk_job();
  }

  void disk_result(uint8_t status, const Frame& sense, const Frame& data) {
    const auto byte = [&](size_t n) { return n < sense.size() ? sense[n] : uint8_t{0}; };
    Frame result{status, static_cast<uint8_t>(byte(2) & 0xF), byte(12), byte(13)};
    result.insert(result.end(), data.begin(), data.end());
    machine().send("disk", std::move(result));
  }

  // ── Transfers of the test's own ─────────────────────────────────────

  void add_test_transfer(const Frame& request) {
    if (request.size() < 3) return note(0, "port got a malformed transfer");
    const uint8_t tag = request[0];
    if (state() != UsbState::Configured) return refuse(tag);
    if (request[1] == 0) {
      if (request.size() < 10) return note(0, "port got a malformed transfer");
      Setup setup{};
      std::copy_n(request.begin() + 2, 8, setup.begin());
      return control(Purpose::Test, setup, Frame(request.begin() + 10, request.end()), tag);
    }
    const uint8_t endpoint = request[2];
    if ((endpoint & 0xF) == 0 || pipe_of(endpoint) == nullptr) return refuse(tag);
    if ((endpoint & kIn) != 0) return read(Purpose::Test, endpoint, little_endian(request, 3, 4), tag);
    write(Purpose::Test, endpoint, Frame(request.begin() + 3, request.end()), tag);
  }

  void refuse(uint8_t tag) { machine().send("transfers", {tag, static_cast<uint8_t>(UsbStatus::NoDevice)}); }

  // Nobody is left to answer them.
  void fail_tests() {
    for (const Pipe& pipe : pipes_) {
      for (const Transfer& transfer : pipe.queue) {
        if (transfer.purpose == Purpose::Test) refuse(static_cast<uint8_t>(transfer.tag));
      }
    }
    for (const DiskJob& job : jobs_) {
      if (job.purpose == DiskJob::For::Test) disk_result(static_cast<uint8_t>(UsbStatus::NoDevice), {}, {});
    }
    jobs_.clear();
    disk_status_.reset();
  }

  const UsbHostSpec spec_;
  World* world_ = nullptr;
  uint32_t self_ = 0;

  bool plugged_ = false;
  bool wants_suspend_ = false;
  bool resuming_ = false;
  uint8_t address_ = 0;
  uint32_t failures_ = 0;             // of the transaction, in a row
  uint32_t enumerations_failed_ = 0;  // in a row
  uint64_t phase_ = 0, asked_ = 0;    // which timers count
  uint8_t awaited_ = kNobody;         // whose answer: an index of pipes_
  uint8_t turn_ = 0;                  // who was asked last
  Time frames_from_ = kNever;
  uint32_t first_frame_ = 0;

  std::vector<Pipe> pipes_ = std::vector<Pipe>(1);
  std::vector<Interface> interfaces_;
  Frame device_, bos_, configuration_;
  uint32_t language_ = 0;
  std::vector<std::string> names_;

  uint8_t tty_ = kNobody, tty_in_ = 0, tty_out_ = 0;  // the interface's number, and its endpoints
  uint32_t line_state_ = 0, bit_rate_ = 0;
  std::vector<uint8_t> tty_waiting_;
  std::deque<Frame> reports_;

  uint8_t disk_ = kNobody, disk_in_ = 0, disk_out_ = 0;
  uint32_t disk_tag_ = 0;
  bool disk_ready_ = false;
  uint32_t disk_tries_ = 0, disk_errors_ = 0;
  std::optional<uint8_t> disk_status_;  // of the test's command, whose sense data is read
  std::deque<DiskJob> jobs_;
};

}  // namespace

const char* name_of(UsbStatus status) {
  switch (status) {
    case UsbStatus::Ok: return "ok";
    case UsbStatus::Stall: return "stall";
    case UsbStatus::NoAnswer: return "no-answer";
    case UsbStatus::NoDevice: break;
  }
  return "no-device";
}

std::unique_ptr<Model> make_usb_host(UsbHostSpec spec) { return std::make_unique<UsbHost>(spec); }

std::vector<DeviceSpec> usb_host_devices() {
  std::vector<DeviceSpec> devices;
  for (const char* name : {kCable, "tty", "hid", "disk", "transfers"}) devices.push_back({.name = name, .kind = DeviceKind::Channel});
  devices.push_back({.name = kPort, .kind = DeviceKind::Registers});
  return devices;
}

}  // namespace costar

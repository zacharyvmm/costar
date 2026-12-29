#include "costar/qemu/guest_cpu.hpp"

#include <algorithm>
#include <format>
#include <map>
#include <stdexcept>
#include <utility>

#include "costar/qemu/board.hpp"

namespace costar::qemu {

namespace {

class GuestCpu final : public Cpu {
 public:
  GuestCpu(std::string name, Spec spec, std::vector<DeviceSpec> devices, std::optional<std::string> console,
           Outside& machine)
      : Cpu(/*runs_ahead=*/true), name_(std::move(name)), attachments_(spec.attachments),
        devices_(std::move(devices)), console_(std::move(console)), machine_(machine),
        board_(named([&] { return Board(std::move(spec), name_); })) {}

  void power_on(Time now) override {
    if (on_) return;
    named([&] { boot(now); });
    on_ = true;
  }

  void power_off() override {
    board_.power_off();
    on_ = false;
    failure_.reset();
  }

  // Only a frame makes it return early, not GPIO levels or a reset.
  State run(Time horizon) override {
    while (next_event() < horizon) {
      if (go_on(horizon)) break;
    }
    return state();
  }

  void advance_to(Time now) override {
    if (!board_.alive()) return;
    // The world's horizons rule this out, unless something reached into this
    // machine that the world doesn't know can.
    if (granted_ > now && granted_ - now > 1) {
      throw std::logic_error(std::format("something acts on machine '{}' at {} ns, which has already run to {} ns: a "
                                         "model or plant must reach it over a wire, or in an event of its own",
                                         name_, now, granted_));
    }
    while (next_event() < now) go_on(now);
    clock_ = std::max(clock_, now);
  }

  State state() const override {
    if (!board_.alive()) return State::Exited;
    return next_event() <= clock_ ? State::Awake : State::Halted;
  }
  Time next_event() const override { return board_.alive() ? board_.next_event() : kNever; }
  Time clock() const override { return clock_; }

  std::vector<DeviceSpec> devices() const override { return devices_; }

  void receive(std::string_view device, Frame frame) override {
    reach([&] { board_.send(attachment_of(device), frame); });
  }

  // Register 0 has the levels of the guest's input lines.
  void input(std::string_view device, uint32_t reg, uint32_t value) override {
    if (reg != 0) return;
    const size_t attachment = attachment_of(device);
    levels_[attachment] = value;
    reach([&] { board_.set_levels(attachment, value); });
  }

  std::optional<std::string> failure() const override { return failure_; }

 private:
  std::string kind() const override { return "a machine that QEMU emulates"; }

  // What `work` throws, with this machine's name.
  template <class F>
  auto named(F&& work) const -> decltype(work()) {
    try {
      return work();
    } catch (const std::exception& error) {
      throw std::runtime_error("machine '" + name_ + "': " + error.what());
    }
  }

  void boot(Time now) {
    board_.power_on(now);
    for (const auto& [attachment, value] : levels_) board_.set_levels(attachment, value);
    console_line_.clear();
    clock_ = now;
    granted_ = 0;
  }

  // Have QEMU do something: whatever goes wrong there ends the guest.
  template <class F>
  void guarded(F&& work) {
    try {
      work();
    } catch (const std::exception& error) {
      board_.power_off();
      failure_ = error.what();
    }
  }

  // Run to `horizon` or until it did something.  Whether that was to send.
  bool go_on(Time horizon) {
    bool sent = false;
    guarded([&] {
      board_.run(horizon);
      clock_ = board_.asleep_since().value_or(board_.now());
      granted_ = horizon;
      for (Board::Output& output : board_.take_outputs()) {
        sent |= pass_on(std::move(output));
        granted_ = 0;  // it stopped to say so
      }
      if (board_.ending()) end(*board_.ending());
    });
    return sent;
  }

  bool pass_on(Board::Output output) {
    const std::string& device = attachments_[output.attachment].device;
    if (attachments_[output.attachment].kind == Attachment::Kind::Gpio) {
      machine_.set_output(clock_, device, 1, output.levels);
      return machine_.pins_wired(device);
    }
    if (device == console_) log_lines(output.frame);
    machine_.send(clock_, device, std::move(output.frame));
    return true;
  }

  void log_lines(const Frame& printed) {
    for (const uint8_t byte : printed) {
      if (byte == '\n') {
        machine_.log(clock_, std::exchange(console_line_, {}));
      } else if (byte != '\r' && byte != '\0') {
        console_line_ += static_cast<char>(byte);
      }
    }
  }

  void end(Board::Ending how) {
    switch (how) {
      case Board::Ending::PowerOff: machine_.trace(clock_, "stop", 0, {}); break;
      case Board::Ending::Panic: machine_.trace(clock_, "panic", 0, {}); break;
      case Board::Ending::Reset:
        machine_.trace(clock_, "reset", 0, {});
        boot(clock_);
        return;
    }
    board_.power_off();
  }

  // Something reaches the guest at clock().  Asleep, QEMU is still where the
  // guest went to sleep.
  template <class F>
  void reach(F&& deliver) {
    if (!board_.alive()) return;
    guarded([&] {
      if (board_.now() < clock_) board_.run(clock_);
      deliver();
    });
  }

  size_t attachment_of(std::string_view device) const {
    return static_cast<size_t>(std::ranges::find(attachments_, device, &Attachment::device) - attachments_.begin());
  }

  const std::string name_;
  const std::vector<Attachment> attachments_;
  const std::vector<DeviceSpec> devices_;
  const std::optional<std::string> console_;
  Outside& machine_;
  Board board_;
  bool on_ = false;
  Time clock_ = 0;
  Time granted_ = 0;  // it has executed what starts before this (0: up to clock_)
  std::map<size_t, uint32_t> levels_;  // attachment → what the world drives
  std::string console_line_;           // printed so far
  std::optional<std::string> failure_;
};

}  // namespace

std::unique_ptr<Cpu> make_guest_cpu(std::string name, Spec spec, std::vector<DeviceSpec> devices,
                                    std::optional<std::string> console, Outside& machine) {
  return std::make_unique<GuestCpu>(std::move(name), std::move(spec), std::move(devices), std::move(console), machine);
}

}  // namespace costar::qemu

#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <utility>

#include "costar.h"
#include "costar/target/peripheral.hpp"
#include "costar/usb_packets.hpp"

namespace costar::target {

// What a device controller has to do with its cable: a channel of its name.
//
// The controller answers each transaction that is for its address at once, as
// the hardware does, from what firmware prepared.
class UsbController {
 public:
  enum class Handshake { None, Ack, Nak, Stall };

  virtual void usb_power(bool on) = 0;
  // The host resets the bus, and stops doing so.
  virtual void usb_reset(bool starts) = 0;
  // Nothing has come for 3 ms, or the host drives a resume.
  virtual void usb_suspended() = 0;
  virtual void usb_resumed() = 0;
  virtual bool usb_answers_to(uint8_t address) const = 0;
  virtual Handshake usb_setup(uint8_t endpoint, const std::array<uint8_t, 8>& request) = 0;
  // Ack: the packet was taken, now or (another toggle than expected) the last time:
  // then it comes again because the host missed the Ack.  That takes no room, so
  // it doesn't wait for any.
  virtual Handshake usb_out(uint8_t endpoint, bool toggle, std::span<const uint8_t> data) = 0;
  // Ack: `data` and `toggle` are what to send.
  virtual Handshake usb_in(uint8_t endpoint, bool& toggle, Frame& data) = 0;
  // The host has it.
  virtual void usb_in_acknowledged(uint8_t endpoint) = 0;

 protected:
  ~UsbController() = default;
};

class UsbPort {
 public:
  UsbPort(Chip& chip, std::string device, UsbController& controller)
      : chip_(chip), device_(std::move(device)), controller_(controller) {}

  bool powered() const { return powered_; }
  bool suspended() const { return suspended_; }

  void pull_up(bool on) {
    if (on == pulled_up_) return;
    pulled_up_ = on;
    say(on ? usb::Bus::Attached : usb::Bus::Detached);
    if (on) return;
    forget_transactions();
    sof_from_ = sleeps_at_ = kNever;
    suspended_ = false;
  }
  void wake_host() { say(usb::Bus::WakeUp); }

  // The controller would no longer answer Nak: `endpoint` with its direction.
  void ready(uint8_t endpoint) {
    const uint32_t mask = 1u << bit_of(endpoint);
    if ((naked_ & mask) == 0) return;
    naked_ &= ~mask;
    send(usb::packet(usb::Bus::Ready, {endpoint}));
  }

  // ── Starts of frame ─────────────────────────────────────────────────
  bool frames_run() const { return sof_from_ != kNever; }
  // 11 bits.  The last start of frame's.
  uint32_t frame_number(Time now) const {
    if (!frames_run() || now < sof_from_) return first_frame_ & 0x7FF;
    return static_cast<uint32_t>(first_frame_ + (now - sof_from_) / usb::kFrameTime) & 0x7FF;
  }
  // The first after `now` (kNever: they don't come).
  Time next_frame(Time now) const {
    if (!frames_run()) return kNever;
    if (now < sof_from_) return sof_from_;
    return sof_from_ + ((now - sof_from_) / usb::kFrameTime + 1) * usb::kFrameTime;
  }

  // When on_time() has to be called, for the end of an idle bus' first 3 ms.
  Time deadline() const { return sleeps_at_; }
  void on_time(Time now) {
    if (now < sleeps_at_) return;
    sleeps_at_ = kNever;
    suspended_ = true;
    controller_.usb_suspended();
  }

  void receive(const Frame& frame) {
    if (frame.empty()) return;
    const uint8_t first = frame[0];
    if (first <= static_cast<uint8_t>(usb::Bus::Resumed)) return change(static_cast<usb::Bus>(first), frame);
    if (!pulled_up_ || frame.size() < 3) return;
    const uint8_t endpoint = frame[2];
    switch (static_cast<usb::Pid>(first)) {
      case usb::Pid::Setup: {
        if (!controller_.usb_answers_to(frame[1]) || frame.size() != 3 + 8) return;
        std::array<uint8_t, 8> request{};
        std::copy_n(frame.begin() + 3, 8, request.begin());
        naked_ &= ~(1u << bit_of(endpoint) | 1u << bit_of(endpoint | usb::kDirectionIn));
        unheard_ = false;
        return answer(controller_.usb_setup(endpoint, request), endpoint);
      }
      case usb::Pid::Out: {
        if (!controller_.usb_answers_to(frame[1]) || frame.size() < 4) return;
        // It got the last data of endpoint 0, or it would ask again instead of
        // starting the status stage: its Ack was lost (USB 2.0, 8.5.3.3).
        if (endpoint == 0 && std::exchange(unheard_, false)) controller_.usb_in_acknowledged(0);
        const bool toggle = frame[3] == static_cast<uint8_t>(usb::Pid::Data1);
        return answer(controller_.usb_out(endpoint, toggle, std::span(frame).subspan(4)), endpoint);
      }
      case usb::Pid::In: {
        if (!controller_.usb_answers_to(frame[1])) return;
        Frame data;
        bool toggle = false;
        const UsbController::Handshake handshake = controller_.usb_in(endpoint, toggle, data);
        const auto with_direction = static_cast<uint8_t>(endpoint | usb::kDirectionIn);
        if (handshake != UsbController::Handshake::Ack) return answer(handshake, with_direction);
        if (endpoint == 0) unheard_ = true;
        return send(usb::packet(usb::data_pid(toggle), {with_direction}, data));
      }
      case usb::Pid::Ack:
        // For the address that the In had, though a Set Address may have ended with it.
        if ((endpoint & 0xF) == 0) unheard_ = false;
        return controller_.usb_in_acknowledged(endpoint & 0xF);
      default: return;  // spoilt on the way
    }
  }

  void state(StateIo& io) { io(powered_, pulled_up_, suspended_, naked_, unheard_, sof_from_, first_frame_, sleeps_at_); }
  // The chip is reset, and lets go of the pull-up; the cable stays.  One that was
  // off doesn't know yet whether there is power on it: the host then says so.
  void chip_reset() {
    if (pulled_up_ || !powered_) say(usb::Bus::Detached);
    pulled_up_ = suspended_ = false;
    forget_transactions();
    sof_from_ = sleeps_at_ = kNever;
  }

 private:
  void forget_transactions() {
    naked_ = 0;
    unheard_ = false;
  }
  static unsigned bit_of(uint8_t endpoint) { return (endpoint & 0xF) + ((endpoint & usb::kDirectionIn) != 0 ? 0 : 16); }

  // Nothing is at the other end of a port without a host.
  void send(Frame frame) {
    if (chip_.medium_of(device_) == COSTAR_MEDIUM_USB) chip_.send(device_, std::move(frame));
  }
  void say(usb::Bus what) { send(usb::packet(what)); }

  void answer(UsbController::Handshake handshake, uint8_t endpoint) {
    usb::Pid pid = usb::Pid::Ack;
    switch (handshake) {
      case UsbController::Handshake::None: return;
      case UsbController::Handshake::Ack: break;
      case UsbController::Handshake::Nak:
        naked_ |= 1u << bit_of(endpoint);
        pid = usb::Pid::Nak;
        break;
      case UsbController::Handshake::Stall: pid = usb::Pid::Stall; break;
    }
    send(usb::packet(pid, {endpoint}));
  }

  void change(usb::Bus what, const Frame& frame) {
    const auto start_frames = [&] {
      if (frame.size() < 3) return;
      sof_from_ = chip_.now();
      first_frame_ = frame[1] | uint32_t{frame[2]} << 8;
      sleeps_at_ = kNever;
    };
    const auto stop_frames = [&] {
      first_frame_ = frame_number(chip_.now());
      sof_from_ = kNever;
    };
    switch (what) {
      case usb::Bus::Power:
      case usb::Bus::NoPower:
        powered_ = what == usb::Bus::Power;
        stop_frames();
        forget_transactions();
        sleeps_at_ = kNever;
        controller_.usb_power(powered_);
        // A controller that stayed attached meanwhile shows itself to the new host.
        if (powered_ && pulled_up_) say(usb::Bus::Attached);
        break;
      case usb::Bus::Reset:
        stop_frames();
        forget_transactions();
        suspended_ = false;
        sleeps_at_ = kNever;
        controller_.usb_reset(true);
        break;
      case usb::Bus::Running:
        start_frames();
        controller_.usb_reset(false);
        break;
      case usb::Bus::Suspended:
        stop_frames();
        sleeps_at_ = time_add(chip_.now(), 3 * Time{usb::kFrameTime});
        break;
      case usb::Bus::Resuming:
        sleeps_at_ = kNever;
        if (suspended_) {
          suspended_ = false;
          controller_.usb_resumed();
        }
        break;
      case usb::Bus::Resumed: start_frames(); break;
      default: break;
    }
  }

  Chip& chip_;
  const std::string device_;
  UsbController& controller_;

  bool powered_ = false;
  bool pulled_up_ = false;
  bool suspended_ = false;
  uint32_t naked_ = 0;  // endpoints that answered Nak: IN in bits 0 to 15, OUT above
  bool unheard_ = false;  // endpoint 0 sent data, and no Ack came for it
  Time sof_from_ = kNever;
  uint32_t first_frame_ = 0;
  Time sleeps_at_ = kNever;
};

}  // namespace costar::target

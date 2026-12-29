// The USB device controller, USBD (nRF52840 product specification, 6.35), on a
// costar channel device of the same name: a full-speed device's end of a cable
// ([[usb]] in a scenario, usb_packets.hpp).
//
// Tokens are answered from the endpoints' buffers at the time they arrive, and
// EasyDMA moves data between those and RAM, one transfer at a time, as the chip
// wants it.  Set Address is handled by itself, with its status stage.  The power
// on the cable is the POWER peripheral's USBDETECTED and USBPWRRDY.
//
// Of the undocumented registers, the pair with which Nordic's code takes a packet
// back out of an endpoint (0x800, 0x804) works; the errata's are accepted.
//
// Parameters:
//   power   the peripheral with the VBUS events ("clock")
#include <algorithm>
#include <array>
#include <map>
#include <utility>

#include "costar/target/nrf/clock.hpp"
#include "costar/target/nrf/types.hpp"
#include "costar/target/usb_port.hpp"

namespace costar::target::nrf {

namespace {

constexpr unsigned kEndpoints = 8;  // in each direction, and an isochronous one
constexpr unsigned kIso = 8;

enum : uint32_t {
  STARTEPIN = 0x004, STARTISOIN = 0x024, STARTEPOUT = 0x028, STARTISOOUT = 0x048, EP0RCVOUT = 0x04C, EP0STATUS = 0x050,
  EP0STALL = 0x054, DPDMDRIVE = 0x058, DPDMNODRIVE = 0x05C,
  USBRESET = 0x100, STARTED = 0x104, ENDEPIN = 0x108, EP0DATADONE = 0x128, ENDISOIN = 0x12C, ENDEPOUT = 0x130,
  ENDISOOUT = 0x150, SOF = 0x154, USBEVENT = 0x158, EP0SETUP = 0x15C, EPDATA = 0x160,
  EVENTCAUSE = 0x400, HALTED_IN = 0x420, HALTED_OUT = 0x444, EPSTATUS = 0x468, EPDATASTATUS = 0x46C, USBADDR = 0x470,
  BMREQUESTTYPE = 0x480, SIZE_EPOUT = 0x4A0, SIZE_ISOOUT = 0x4C0, USBPULLUP = 0x504, DPDMVALUE = 0x508, DTOGGLE = 0x50C,
  EPINEN = 0x510, EPOUTEN = 0x514, EPSTALL = 0x518, ISOSPLIT = 0x51C, FRAMECNTR = 0x520, LOWPOWER = 0x52C, ISOINCONFIG = 0x530,
  EPIN = 0x600, EPOUT = 0x700, UNDOCUMENTED_SELECT = 0x800, UNDOCUMENTED_VALUE = 0x804, UNDOCUMENTED_DMA = 0xC1C,
};
constexpr uint32_t kPtr = 0, kMaxCnt = 4, kAmount = 8, kChannelSize = 0x14;
// EVENTCAUSE
constexpr uint32_t kSuspend = bit(8), kResume = bit(9), kWakeUpAllowed = bit(10), kReady = bit(11);
constexpr uint32_t kZeroLength = bit(16);  // SIZE.ISOOUT
constexpr uint32_t kResumeState = 1;       // DPDMVALUE
constexpr uint8_t kSetAddress = 5;

Registers table() {
  return {{STARTEPIN, "TASKS_STARTEPIN", 0, 8},
          {STARTISOIN, "TASKS_STARTISOIN"},
          {STARTEPOUT, "TASKS_STARTEPOUT", 0, 8},
          {STARTISOOUT, "TASKS_STARTISOOUT"},
          {EP0RCVOUT, "TASKS_EP0RCVOUT"},
          {EP0STATUS, "TASKS_EP0STATUS"},
          {EP0STALL, "TASKS_EP0STALL"},
          {DPDMDRIVE, "TASKS_DPDMDRIVE"},
          {DPDMNODRIVE, "TASKS_DPDMNODRIVE"},
          {USBRESET, "EVENTS_USBRESET"},
          {STARTED, "EVENTS_STARTED"},
          {ENDEPIN, "EVENTS_ENDEPIN", 0, 8},
          {EP0DATADONE, "EVENTS_EP0DATADONE"},
          {ENDISOIN, "EVENTS_ENDISOIN"},
          {ENDEPOUT, "EVENTS_ENDEPOUT", 0, 8},
          {ENDISOOUT, "EVENTS_ENDISOOUT"},
          {SOF, "EVENTS_SOF"},
          {USBEVENT, "EVENTS_USBEVENT"},
          {EP0SETUP, "EVENTS_EP0SETUP"},
          {EPDATA, "EVENTS_EPDATA"},
          {SHORTS, "SHORTS"},
          {INTEN, "INTEN"},
          {INTENSET, "INTENSET"},
          {INTENCLR, "INTENCLR"},
          {EVENTCAUSE, "EVENTCAUSE"},
          {HALTED_IN, "HALTED.EPIN", 0, 8},
          {HALTED_OUT, "HALTED.EPOUT", 0, 8},
          {EPSTATUS, "EPSTATUS"},
          {EPDATASTATUS, "EPDATASTATUS"},
          {USBADDR, "USBADDR"},
          {BMREQUESTTYPE, "SETUP", 0, 8},
          {SIZE_EPOUT, "SIZE.EPOUT", 0, 8},
          {SIZE_ISOOUT, "SIZE.ISOOUT", kZeroLength},
          {ENABLE, "ENABLE"},
          {USBPULLUP, "USBPULLUP"},
          {DPDMVALUE, "DPDMVALUE"},
          {DTOGGLE, "DTOGGLE", 0x100},
          {EPINEN, "EPINEN", 1},
          {EPOUTEN, "EPOUTEN", 1},
          {EPSTALL, "EPSTALL"},
          {ISOSPLIT, "ISOSPLIT"},
          {FRAMECNTR, "FRAMECNTR"},
          {LOWPOWER, "LOWPOWER"},
          {ISOINCONFIG, "ISOINCONFIG"},
          {EPIN + kPtr, "EPIN.PTR", 0, 9, kChannelSize},
          {EPIN + kMaxCnt, "EPIN.MAXCNT", 0, 9, kChannelSize},
          {EPIN + kAmount, "EPIN.AMOUNT", 0, 9, kChannelSize},
          {EPOUT + kPtr, "EPOUT.PTR", 0, 9, kChannelSize},
          {EPOUT + kMaxCnt, "EPOUT.MAXCNT", 0, 9, kChannelSize},
          {EPOUT + kAmount, "EPOUT.AMOUNT", 0, 9, kChannelSize},
          {UNDOCUMENTED_SELECT, "0x800"},
          {UNDOCUMENTED_VALUE, "0x804"}};
}

Shorts shortcuts() {
  return {{0, EP0DATADONE, STARTEPIN}, {1, EP0DATADONE, STARTEPOUT}, {2, EP0DATADONE, EP0STATUS}, {3, ENDEPOUT, EP0STATUS}, {4, ENDEPOUT, EP0RCVOUT}};
}

class Usbd final : public Model, private UsbController {
 public:
  Usbd(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table(), shortcuts()), power_name_(param<std::string>("power", "clock")), port_(chip, name(), *this) {
    accept({UNDOCUMENTED_DMA});
  }

  std::vector<DeviceSpec> devices() const override { return {{.name = name(), .kind = DeviceKind::Channel}}; }
  void receive(std::string_view, Frame frame) override {
    port_.receive(frame);
    schedule_next();
  }

 private:
  struct Endpoint {
    Frame data;
    bool full = false;    // IN: there is a packet to send.  OUT: one to be fetched
    bool opens = false;   // OUT: takes a packet
    bool toggle = false;  // of the next one
  };
  // EasyDMA's one transfer.
  struct Transfer {
    Time done_at = kNever;
    uint32_t end = 0;  // the event
  };

  void connect() override { power_ = part<Clock>(power_name_); }

  void on_reset() override {
    port_.chip_reset();
    in_ = {};
    out_ = {};
    iso_arriving_ = {};
    transfer_ = {};
    forget_request();
    asleep_ = false;
  }

  void on_state(StateIo& io) override {
    port_.state(io);
    for (Endpoint& e : in_) io(e.data, e.full, e.opens, e.toggle);
    for (Endpoint& e : out_) io(e.data, e.full, e.opens, e.toggle);
    io(iso_arriving_.data, iso_arriving_.full, transfer_.done_at, transfer_.end, request_, requested_, status_allowed_, stalled_,
       ends_, asleep_);
  }

  bool on() const { return reg_(ENABLE) != 0; }

  // ── Registers ───────────────────────────────────────────────────────

  std::optional<Time> steady_until(uint32_t reg) const override {
    return reg == FRAMECNTR ? port_.next_frame(chip_.now()) : kNever;
  }

  uint32_t value(uint32_t reg) const override {
    if (reg == FRAMECNTR) return port_.frame_number(chip_.now());
    if (reg == DTOGGLE) {
      const uint32_t selected = reg_(DTOGGLE) & 0x87;
      const Endpoint& endpoint = (selected & 0x80) != 0 ? in_[selected & 7] : out_[selected & 7];
      return selected | (endpoint.toggle ? 2u : 1u) << 8;
    }
    return reg_(reg);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (reg >= HALTED_IN && reg < EPSTATUS) return;
    if (reg >= SIZE_EPOUT && reg < SIZE_ISOOUT) return open_out((reg - SIZE_EPOUT) / 4);
    if (reg >= EPIN && reg < UNDOCUMENTED_SELECT) {
      const uint32_t field = (reg & 0xFF) % kChannelSize;
      if (field != kAmount) reg_(reg) = field == kMaxCnt ? value & 0x3FF : value;
      return;
    }
    switch (reg) {
      case EVENTCAUSE: case EPSTATUS: case EPDATASTATUS: reg_(reg) &= ~value; return;
      case USBADDR: case SIZE_ISOOUT: case FRAMECNTR: return;
      case ENABLE: return enable((value & 1) != 0);
      case USBPULLUP:
        reg_(reg) = value & 1;
        port_.pull_up(on() && reg_(reg) != 0);
        return schedule_next();
      case DTOGGLE: {
        reg_(DTOGGLE) = value;
        const uint32_t to = bits(value, 8, 2);
        if (to != 0) ((value & 0x80) != 0 ? in_ : out_)[value & 7].toggle = to == 2;
        return;
      }
      case EPSTALL: return stall((value & 0x80) != 0, value & 7, (value & bit(8)) != 0);
      case LOWPOWER: return set_low_power((value & 1) != 0);
      case UNDOCUMENTED_VALUE: return disarm(value);
      default:
        if (reg >= BMREQUESTTYPE && reg < SIZE_EPOUT) return;
        reg_(reg) = value;
    }
  }

  void enable(bool on) {
    if (on == this->on()) return;
    reg_(ENABLE) = on;
    if (on) {
      cause(kReady);
      if (reg_(USBPULLUP) != 0) port_.pull_up(true);
    } else {
      port_.pull_up(false);
      transfer_ = {};
      reset_endpoints();
    }
    schedule_next();
  }

  void cause(uint32_t what) {
    reg_(EVENTCAUSE) |= what;
    event(USBEVENT);
  }

  // Asleep, the registers of a suspended controller can't be used; its forced
  // awakening allows it to wake the host.
  void set_low_power(bool low) {
    reg_(LOWPOWER) = low;
    if (low) {
      asleep_ = true;
    } else if (asleep_) {
      asleep_ = false;
      if (port_.suspended()) cause(kWakeUpAllowed);
    }
  }

  void stall(bool in, uint32_t n, bool on) {
    reg_((in ? HALTED_IN : HALTED_OUT) + 4 * n) = on;
    if (on) port_.ready(static_cast<uint8_t>(n | (in ? 0x80 : 0)));
  }

  void open_out(uint32_t n) {
    out_[n].full = false;
    reg_(SIZE_EPOUT + 4 * n) = 0;
    if (n == 0) return;
    out_[n].opens = true;
    port_.ready(static_cast<uint8_t>(n));
  }

  // Nordic's way to take back what an endpoint has.
  void disarm(uint32_t value) {
    const uint32_t selected = reg_(UNDOCUMENTED_SELECT) - 0x7B6;
    if (selected >= 0x20 || (value & 2) == 0) return;
    const uint32_t n = (selected & 0xF) / 2 + 1;
    if (n >= kEndpoints) return;
    if (selected < 0x10) {
      in_[n].full = false;
    } else {
      out_[n].opens = out_[n].full = false;
    }
  }

  // ── EasyDMA ─────────────────────────────────────────────────────────

  void on_task(uint32_t task) override {
    if (!on()) return warn_once(task | 2, register_name(task) + " while ENABLE is 0 does nothing");
    if (task >= STARTEPIN && task <= STARTISOIN) {
      load_in((task - STARTEPIN) / 4);
    } else if (task >= STARTEPOUT && task <= STARTISOOUT) {
      fetch_out((task - STARTEPOUT) / 4);
    } else if (task == EP0RCVOUT) {
      out_[0].opens = true;
      port_.ready(0);
    } else if (task == EP0STATUS) {
      status_allowed_ = true;
      ready_for_control();
    } else if (task == EP0STALL) {
      stalled_ = true;
      ready_for_control();
    } else if (task == DPDMDRIVE) {
      if (reg_(DPDMVALUE) != kResumeState) return unsupported("drives the USB lines by hand, other than to resume (DPDMVALUE)");
      port_.wake_host();
    }
    schedule_next();
  }

  void ready_for_control() {
    port_.ready(0);
    port_.ready(0x80);
  }

  bool start_transfer(uint32_t channel, uint32_t size, uint32_t end, uint32_t status) {
    if (transfer_.done_at != kNever) {
      unsupported("EasyDMA is started while it still moves another endpoint's data");
      return false;
    }
    reg_(channel + kAmount) = size;
    transfer_ = {chip_.now() + ticks_to_ns(2 + (size + 3) / 4, kClockHz), end};
    reg_(EPSTATUS) |= status;
    event(STARTED);
    return true;
  }

  void load_in(uint32_t n) {
    const uint32_t channel = EPIN + n * kChannelSize;
    Frame data(reg_(channel + kMaxCnt));
    if (!data.empty() && !dma_read(reg_(channel + kPtr), data)) return;
    if (!start_transfer(channel, static_cast<uint32_t>(data.size()), n == kIso ? uint32_t{ENDISOIN} : ENDEPIN + 4 * n, bit(n))) return;
    in_[n].data = std::move(data);
  }

  void fetch_out(uint32_t n) {
    const uint32_t channel = EPOUT + n * kChannelSize;
    const Endpoint& from = out_[n];
    const size_t size = std::min<size_t>(from.data.size(), reg_(channel + kMaxCnt));
    if (size != 0 && !dma_write(reg_(channel + kPtr), std::span(from.data).first(size))) return;
    start_transfer(channel, static_cast<uint32_t>(size), n == kIso ? uint32_t{ENDISOOUT} : ENDEPOUT + 4 * n, bit(16 + n));
  }

  void end_transfer() {
    const uint32_t end = transfer_.end;
    transfer_ = {};
    if ((end >= ENDEPIN && end < EP0DATADONE) || end == ENDISOIN) {
      const uint32_t n = end == ENDISOIN ? kIso : (end - ENDEPIN) / 4;
      in_[n].full = true;
      port_.ready(static_cast<uint8_t>(n | 0x80));
    } else if (end >= ENDEPOUT && end < ENDISOOUT) {
      // The endpoint takes the next packet, whether firmware waits for one or not.
      const uint32_t n = (end - ENDEPOUT) / 4;
      out_[n].full = false;
      if (n != 0) {
        out_[n].opens = true;
        port_.ready(static_cast<uint8_t>(n));
      }
    }
    event(end);
  }

  // ── Time ────────────────────────────────────────────────────────────

  void schedule_next() {
    chip_.schedule(*this, std::min({transfer_.done_at, port_.deadline(), port_.next_frame(frame_seen_)}));
  }

  void on_time() override {
    const Time now = chip_.now();
    if (now >= port_.next_frame(frame_seen_)) {
      frame_seen_ = now;
      const auto size = static_cast<uint32_t>(iso_arriving_.data.size());
      reg_(SIZE_ISOOUT) = iso_arriving_.full && size == 0 ? kZeroLength : size;  // 0: no packet came
      out_[kIso].data = std::exchange(iso_arriving_, {}).data;
      event(SOF);
    }
    if (now >= transfer_.done_at) end_transfer();
    port_.on_time(now);
    schedule_next();
  }

  // ── The cable ───────────────────────────────────────────────────────

  void usb_power(bool on) override {
    if (power_ != nullptr) power_->input(power_->name(), 0, on);
  }

  void reset_endpoints() {
    in_ = {};
    out_ = {};
    iso_arriving_ = {};
    forget_request();
    for (uint32_t n = 0; n < kEndpoints; ++n) reg_(HALTED_IN + 4 * n) = reg_(HALTED_OUT + 4 * n) = reg_(SIZE_EPOUT + 4 * n) = 0;
    reg_(EPDATASTATUS) = reg_(USBADDR) = 0;
    reg_(EPINEN) = reg_(EPOUTEN) = 1;
  }

  void usb_reset(bool starts) override {
    if (!on()) return;
    if (!starts) {
      frame_seen_ = chip_.now();
      return;
    }
    reset_endpoints();
    event(USBRESET);
  }

  void usb_suspended() override {
    if (on()) cause(kSuspend);
  }
  void usb_resumed() override {
    asleep_ = false;
    if (on()) cause(kResume);
  }
  bool usb_answers_to(uint8_t address) const override { return address == reg_(USBADDR); }

  // ── Endpoint 0 ──────────────────────────────────────────────────────

  bool device_sends() const { return (request_[0] & 0x80) != 0 && (request_[6] | request_[7]) != 0; }
  bool sets_address() const { return requested_ && request_[0] == 0 && request_[1] == kSetAddress; }

  void forget_request() {
    request_ = {};
    requested_ = status_allowed_ = stalled_ = ends_ = false;
  }

  Handshake usb_setup(uint8_t endpoint, const std::array<uint8_t, 8>& request) override {
    if (!on() || endpoint != 0) return Handshake::None;
    forget_request();
    request_ = request;
    requested_ = true;
    for (uint32_t i = 0; i < 8; ++i) reg_(BMREQUESTTYPE + 4 * i) = request[i];
    in_[0] = {.data = {}, .toggle = true};
    out_[0] = {.data = {}, .toggle = true};
    event(EP0SETUP);
    return Handshake::Ack;
  }

  Handshake control_out(bool toggle, std::span<const uint8_t> data) {
    if (stalled_) return Handshake::Stall;
    if (device_sends()) return status_allowed_ ? Handshake::Ack : Handshake::Nak;
    Endpoint& endpoint = out_[0];
    if (toggle != endpoint.toggle) return Handshake::Ack;
    if (!endpoint.opens) return Handshake::Nak;
    endpoint.opens = false;
    endpoint.toggle = !endpoint.toggle;
    endpoint.data.assign(data.begin(), data.end());
    reg_(SIZE_EPOUT) = static_cast<uint32_t>(data.size());
    event(EP0DATADONE);
    return Handshake::Ack;
  }

  Handshake control_in(bool& toggle, Frame& data) {
    if (stalled_) return Handshake::Stall;
    if (device_sends()) {
      if (!in_[0].full) return status_allowed_ ? Handshake::Stall : Handshake::Nak;
      toggle = in_[0].toggle;
      data = in_[0].data;
      return Handshake::Ack;
    }
    if (!requested_ || (!status_allowed_ && !sets_address())) return Handshake::Nak;
    ends_ = toggle = true;
    return Handshake::Ack;
  }

  // ── Transactions ────────────────────────────────────────────────────

  Handshake usb_out(uint8_t n, bool toggle, std::span<const uint8_t> data) override {
    if (!on() || n > kIso || (reg_(EPOUTEN) & bit(n)) == 0) return Handshake::None;
    if (n == 0) return control_out(toggle, data);
    if (n == kIso) {
      iso_arriving_ = {.data = Frame(data.begin(), data.end()), .full = true};
      return Handshake::None;
    }
    if (reg_(HALTED_OUT + 4 * n) != 0) return Handshake::Stall;
    Endpoint& endpoint = out_[n];
    if (toggle != endpoint.toggle) return Handshake::Ack;
    if (!endpoint.opens) return Handshake::Nak;
    endpoint.toggle = !toggle;
    endpoint.opens = false;
    endpoint.full = true;
    endpoint.data.assign(data.begin(), data.end());
    reg_(SIZE_EPOUT + 4 * n) = static_cast<uint32_t>(data.size());
    reg_(EPDATASTATUS) |= bit(16 + n);
    event(EPDATA);
    return Handshake::Ack;
  }

  Handshake usb_in(uint8_t n, bool& toggle, Frame& data) override {
    if (!on() || n > kIso || (reg_(EPINEN) & bit(n)) == 0) return Handshake::None;
    if (n == 0) return control_in(toggle, data);
    Endpoint& endpoint = in_[n];
    if (n == kIso) {
      toggle = false;
      if (!endpoint.full) return (reg_(ISOINCONFIG) & 1) != 0 ? Handshake::Ack : Handshake::None;
      endpoint.full = false;
      data = endpoint.data;
      return Handshake::Ack;
    }
    if (reg_(HALTED_IN + 4 * n) != 0) return Handshake::Stall;
    if (!endpoint.full) return Handshake::Nak;
    toggle = endpoint.toggle;
    data = endpoint.data;
    return Handshake::Ack;
  }

  void usb_in_acknowledged(uint8_t n) override {
    if (n >= kEndpoints) return;
    if (n == 0 && std::exchange(ends_, false)) {
      if (sets_address()) reg_(USBADDR) = request_[2] & 0x7F;
      requested_ = false;
      return;
    }
    Endpoint& endpoint = in_[n];
    if (!std::exchange(endpoint.full, false)) return;
    endpoint.toggle = !endpoint.toggle;
    if (n == 0) return event(EP0DATADONE);
    reg_(EPDATASTATUS) |= bit(n);
    event(EPDATA);
  }

  const std::string power_name_;
  Clock* power_ = nullptr;
  UsbPort port_;

  std::array<Endpoint, kEndpoints + 1> in_, out_;
  Endpoint iso_arriving_;  // shown from the next start of frame
  Transfer transfer_;
  Time frame_seen_ = 0;
  // Of endpoint 0
  std::array<uint8_t, 8> request_{};
  bool requested_ = false;
  bool status_allowed_ = false;
  bool stalled_ = false;
  bool ends_ = false;  // the status stage's packet was sent
  bool asleep_ = false;
};

// Registers next to it that Nordic's code for the errata 171, 187 and 211 writes:
// they keep what is written, which is all it looks at.
class UsbdTrim final : public Peripheral {
 public:
  UsbdTrim(Chip& chip, const PeripheralSpec& spec) : Peripheral(chip, spec.name) {}
  uint32_t read(uint32_t offset, unsigned width) override { return *peek(offset, width); }
  void write(uint32_t offset, uint32_t value, unsigned) override { values_[offset / 4] = value; }
  std::optional<uint32_t> peek(uint32_t offset, unsigned) const override {
    const auto found = values_.find(offset / 4);
    return found == values_.end() ? 0 : found->second;
  }
  void reset() override { values_.clear(); }
  void state(StateIo& io) override { io(values_); }

 private:
  std::map<uint32_t, uint32_t> values_;
};

}  // namespace

std::unique_ptr<Model> make_usbd(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Usbd>(chip, spec); }
std::unique_ptr<Peripheral> make_usbd_trim(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<UsbdTrim>(chip, spec); }

}  // namespace costar::target::nrf

#pragma once

#include <cstdint>
#include <stdexcept>
#include <string>

#include "costar/target/stm32/model.hpp"

namespace costar::target::stm32 {

// The transceiver, as software sees it over MDIO (IEEE 802.3 clause 22).
// Parameters of the board's Ethernet part:
//   phy          "lan8742" (default), "lan8720" or "dp83848"
//   phy_address  0
//   link_up_ms   1000: how long auto-negotiation takes
class Phy {
 public:
  explicit Phy(const PeripheralSpec& spec)
      : model_(text_param(spec, "phy", "lan8742")),
        address_(static_cast<unsigned>(int_param(spec, "phy_address", 0))),
        negotiation_(static_cast<Time>(int_param(spec, "link_up_ms", 1000)) * 1'000'000) {
    if (model_ != "lan8742" && model_ != "lan8720" && model_ != "dp83848") {
      throw std::invalid_argument(spec.name + ": phy must be \"lan8742\", \"lan8720\" or \"dp83848\"");
    }
    write(kControl, 0x3100, 0);
  }

  unsigned address() const { return address_; }
  void plug(bool in, Time now) {
    if (plugged_ == in) return;
    plugged_ = in;
    up_at_ = now + negotiation_;
  }
  bool link(Time now) const { return plugged_ && (control_ & (kPowerDownPhy | kIsolate)) == 0 && now >= up_at_; }

  uint16_t read(unsigned reg, Time now) const {
    const bool up = link(now);
    const bool lan = model_ != "dp83848";
    switch (reg) {
      case kControl: return control_;
      case 1: return static_cast<uint16_t>(0x7809 | (up ? 0x24 : 0));
      case 2: return lan ? 0x0007 : 0x2000;
      case 3: return model_ == "lan8742" ? 0xC131 : lan ? 0xC0F1 : 0x5C90;
      case 4: return advertised_;
      case 5: return up ? 0x45E1 : 0;  // the partner: everything, and pause
      case 6: return up ? 1 : 0;
      case 16: return lan ? 0 : static_cast<uint16_t>((up ? 1 : 0) | (fast() ? 0 : 2) | (full_duplex() ? 4 : 0) | (up ? 0x10 : 0));
      case 31: {
        if (!lan) return 0;
        const unsigned speed = (fast() ? 2 : 1) | (full_duplex() ? 4 : 0);
        return static_cast<uint16_t>((up ? bit(12) : 0) | speed << 2);
      }
      default: return 0;
    }
  }

  void write(unsigned reg, uint16_t value, Time now) {
    if (reg == 4) advertised_ = value;
    if (reg != kControl) return;
    if ((value & kResetPhy) != 0) {
      value = 0x3100;
      advertised_ = 0x01E1;
    }
    const uint16_t restarts = kRestart | kPowerDownPhy | kNegotiate;
    if (((control_ ^ value) & restarts) != 0 || (value & kRestart) != 0) up_at_ = now + ((value & kNegotiate) != 0 ? negotiation_ : 0);
    control_ = value & ~kRestart;
  }

  void state(StateIo& io) { io(control_, advertised_, up_at_, plugged_); }

 private:
  static constexpr unsigned kControl = 0;
  static constexpr uint16_t kResetPhy = 0x8000, kFastPhy = 0x2000, kNegotiate = 0x1000, kPowerDownPhy = 0x0800, kIsolate = 0x0400,
                            kRestart = 0x0200, kFullDuplex = 0x0100;

  bool negotiated() const { return (control_ & kNegotiate) != 0; }
  bool fast() const { return negotiated() ? (advertised_ & 0x180) != 0 : (control_ & kFastPhy) != 0; }
  bool full_duplex() const { return negotiated() ? (advertised_ & (fast() ? 0x100 : 0x40)) != 0 : (control_ & kFullDuplex) != 0; }

  const std::string model_;
  const unsigned address_;
  const Time negotiation_;

  uint16_t control_ = 0;
  uint16_t advertised_ = 0x01E1;
  Time up_at_ = 0;
  bool plugged_ = true;
};

}  // namespace costar::target::stm32

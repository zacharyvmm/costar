// The real-time clock of the G0, G4, L5 and WL (RM0444 ch. 30, RM0440 ch. 35): the one
// that rtc.hpp has, with its registers at other places, and the flags in one of their
// own (SR, cleared through SCR).  Tampering and the backup registers are a
// part of their own, TAMP.
//
// Unsupported, besides what rtc.hpp says: internal tamper events and time stamps of
// the backup supply (nothing ever causes them), the calibration output.
#include <array>
#include <format>
#include <optional>

#include "costar/target/stm32/pwr.hpp"
#include "costar/target/stm32/rtc.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

namespace v3 {
enum : uint32_t {
  TR = 0x00, DR = 0x04, SSR = 0x08, ICSR = 0x0C, PRER = 0x10, WUTR = 0x14, CR = 0x18, WPR = 0x24, CALR = 0x28, SHIFTR = 0x2C,
  TSTR = 0x30, TSDR = 0x34, TSSSR = 0x38, ALRMAR = 0x40, ALRMASSR = 0x44, ALRMBR = 0x48, ALRMBSSR = 0x4C, SR = 0x50,
  MISR = 0x54, SCR = 0x5C,
};
}  // namespace v3

// ICSR has the lower byte of the old ISR, and SR its flags from bit 8 on.
constexpr uint32_t kStatusBits = 0xFF;
constexpr unsigned kFirstFlag = 8;
constexpr uint32_t kFlags = 0x1F;  // ALRAF, ALRBF, WUTF, TSF, TSOVF
constexpr uint32_t kStampOnTamper = bit(25);  // CR

class RtcV3 final : public Rtc {
 public:
  RtcV3(Chip& chip, const PeripheralSpec& spec) : Rtc(chip, spec, table()) {}

 private:
  static Registers table() {
    return {{v3::TR, "TR"}, {v3::DR, "DR", 0x2101}, {v3::SSR, "SSR"}, {v3::ICSR, "ICSR", 7}, {v3::PRER, "PRER", 0x007F'00FF},
            {v3::WUTR, "WUTR", 0xFFFF}, {v3::CR, "CR"}, {v3::WPR, "WPR"}, {v3::CALR, "CALR"}, {v3::SHIFTR, "SHIFTR"},
            {v3::TSTR, "TSTR"}, {v3::TSDR, "TSDR"}, {v3::TSSSR, "TSSSR"}, {v3::ALRMAR, "ALRMAR"}, {v3::ALRMASSR, "ALRMASSR"},
            {v3::ALRMBR, "ALRMBR"}, {v3::ALRMBSSR, "ALRMBSSR"}, {v3::SR, "SR"}, {v3::MISR, "MISR"}, {v3::SCR, "SCR"}};
  }

  // Registers that only moved.
  static std::optional<uint32_t> moved(uint32_t reg) {
    switch (reg) {
      case v3::TR: return TR;
      case v3::DR: return DR;
      case v3::SSR: return SSR;
      case v3::PRER: return PRER;
      case v3::WUTR: return WUTR;
      case v3::CR: return CR;
      case v3::WPR: return WPR;
      case v3::CALR: return CALR;
      case v3::SHIFTR: return SHIFTR;
      case v3::TSTR: return TSTR;
      case v3::TSDR: return TSDR;
      case v3::TSSSR: return TSSSR;
      case v3::ALRMAR: return ALRMAR;
      case v3::ALRMASSR: return ALRMASSR;
      case v3::ALRMBR: return ALRMBR;
      case v3::ALRMBSSR: return ALRMBSSR;
      default: return std::nullopt;
    }
  }

  uint32_t value(uint32_t reg) const override {
    if (const auto old = moved(reg)) return Rtc::value(*old);
    const uint32_t status = Rtc::value(ISR);
    const uint32_t flags = status >> kFirstFlag & kFlags;
    // CR's enables are in the order of the flags, from ALRAIE on; TSOVF goes with TSIE.
    const uint32_t enables = bits(Rtc::value(CR), 12, 4);
    switch (reg) {
      case v3::ICSR: return status & kStatusBits;
      case v3::SR: return flags;
      case v3::MISR: return flags & (enables | (enables & bit(3)) << 1);
      default: return 0;
    }
  }

  bool stamps_tampers() const override { return (Rtc::value(CR) & kStampOnTamper) != 0; }

  std::optional<Time> steady_until(uint32_t reg) const override {
    const bool shows_status = reg == v3::ICSR || reg == v3::SR || reg == v3::MISR;
    return Rtc::steady_until(shows_status ? uint32_t{ISR} : moved(reg).value_or(TR));
  }

  uint32_t on_read(uint32_t reg) override {
    const auto old = moved(reg);
    return old ? Rtc::on_read(*old) : value(reg);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (const auto old = moved(reg)) return Rtc::on_write(*old, value);
    // The old ISR's flags are cleared by writing 0, and its other bits need the key.
    if (reg == v3::ICSR) Rtc::on_write(ISR, value | 0xFF00);
    if (reg == v3::SCR) Rtc::on_write(ISR, (Rtc::value(ISR) & 0xFF) | (0xFF00 & ~(value << kFirstFlag)));
  }
};

// ── TAMP ──────────────────────────────────────────────────────────────
//
// A view of the RTC's tamper inputs and backup registers.  Board: `irqs` = the
// interrupt, where the RTC doesn't have it.  Parameters: backups (5).
class Tamp final : public Model {
 public:
  Tamp(Chip& chip, const PeripheralSpec& spec)
      : Model(chip, spec, table(spec)), backups_(static_cast<uint32_t>(int_param(spec, "backups", 5))) {}

 private:
  enum : uint32_t { CR1 = 0x00, CR2 = 0x04, FLTCR = 0x0C, IER = 0x2C, SR = 0x30, MISR = 0x34, SCR = 0x3C, BKP0R = 0x100 };
  static constexpr uint32_t kInputs = 7;

  static Registers table(const PeripheralSpec& spec) {
    Registers all = {{CR1, "CR1", static_cast<uint32_t>(int_param(spec, "reset_CR1", 0xFFFF'0000))}, {CR2, "CR2"}, {FLTCR, "FLTCR"},
                     {IER, "IER"}, {SR, "SR"}, {MISR, "MISR"}, {SCR, "SCR"}};
    for (uint32_t i = 0; i < int_param(spec, "backups", 5); ++i) all.push_back({BKP0R + 4 * i, std::format("BKP{}R", i)});
    return all;
  }

  void connect() override {
    rtc_ = part<Rtc>("rtc");
    pwr_ = part<Pwr>("pwr");
  }
  bool in_backup_domain(uint32_t) const override { return true; }
  void backup_domain_reset() override {
    for (const uint32_t reg : {uint32_t{CR2}, uint32_t{FLTCR}, uint32_t{IER}}) reg_(reg) = 0;
    reg_(CR1) = registers().front().reset;
  }

  std::optional<Time> steady_until(uint32_t) const override { return kNever; }
  uint32_t value(uint32_t reg) const override {
    if (rtc_ == nullptr) return 0;
    if (reg >= BKP0R) return rtc_->backup((reg - BKP0R) / 4);
    if (reg == SR) return rtc_->tamper_flags();
    if (reg == MISR) return rtc_->tamper_flags() & reg_(IER);
    return reg == SCR ? 0 : reg_(reg);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    if (rtc_ == nullptr) return;
    if (pwr_ != nullptr && !pwr_->backup_writable()) {
      return warn_once(reg | 1, register_name(reg) + " is written while the backup domain is protected (PWR_CR1.DBP): ignored");
    }
    if (reg >= BKP0R) return rtc_->write_backup((reg - BKP0R) / 4, value);
    if (reg == SCR) return rtc_->clear_tamper_flags(value & kInputs);
    if (reg == SR || reg == MISR) return;
    reg_(reg) = value;
    rtc_->write_tamper_control(as_old_control());
  }

  // The registers as the one that older RTCs have (RTC_TAMPCR).
  uint32_t as_old_control() const {
    static constexpr unsigned kFields[] = {0, 3, 5};
    uint32_t control = (reg_(FLTCR) & 0xFF) << 8;
    for (unsigned i = 0; i < 3; ++i) {
      const auto one = [&](uint32_t reg, unsigned from, unsigned to) { control |= bits(reg_(reg), from, 1) << to; };
      one(CR1, i, kFields[i]);
      one(CR2, 24 + i, kFields[i] + 1);
      one(IER, i, 16 + 3 * i);
      one(CR2, i, 17 + 3 * i);
      one(CR2, 16 + i, 18 + 3 * i);
    }
    return control;
  }

  const uint32_t backups_;
  Rtc* rtc_ = nullptr;
  Pwr* pwr_ = nullptr;
};

}  // namespace

std::unique_ptr<Peripheral> make_rtc_v3(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<RtcV3>(chip, spec); }
std::unique_ptr<Peripheral> make_tamp(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Tamp>(chip, spec); }

}  // namespace costar::target::stm32

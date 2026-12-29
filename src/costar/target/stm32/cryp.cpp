// The cryptographic processor of the H753 (RM0433, "Cryptographic processor"): AES in ECB, CBC, CTR,
// GCM (with GMAC) and CCM, with keys of 128, 192 and 256 bits.
//
// Words go through an input and an output FIFO of 8 each.  The core takes a block when the input has
// one and the output has room for it.  What a block does is worked out when the core takes it, and
// can be seen when the core is done, some cycles of HCLK later.
//
// As in silicon revision V, which the board's DBGMCU reports: what goes in during CCM's init phase and
// the final phases is not swapped by DATATYPE (it was before revision B), and NPBLB works.
//
// Not modelled: DES and TDES, which stop the machine.  The cycles for a block are approximate for GCM,
// CCM and key preparation.  What the context swap registers hold is not documented: here it is the
// running hash, the first counter block and the hash key, so that a message can be suspended and resumed,
// but the values differ from a chip's.
//
// Board: `irqs` is its one line.  DMA requests: `<name>_in` and `<name>_out`.
#include <algorithm>
#include <array>
#include <format>
#include <stdexcept>
#include <utility>

#include "costar/target/stm32/cryp_aes.hpp"
#include "costar/target/stm32/dma.hpp"
#include "costar/target/stm32/types.hpp"

namespace costar::target::stm32 {

namespace {

constexpr uint32_t kBlockWords = 4;
using Words = std::array<uint32_t, kBlockWords>;

AesBlock to_block(const Words& words) {
  AesBlock block;
  for (size_t i = 0; i < block.size(); ++i) block[i] = static_cast<uint8_t>(words[i / 4] >> (24 - 8 * (i % 4)));
  return block;
}

Words to_words(const AesBlock& block) {
  Words words{};
  for (size_t i = 0; i < block.size(); ++i) words[i / 4] |= uint32_t{block[i]} << (24 - 8 * (i % 4));
  return words;
}

AesBlock sum(AesBlock a, const AesBlock& b) {
  for (size_t i = 0; i < a.size(); ++i) a[i] ^= b[i];
  return a;
}

// CR.DATATYPE: words, halfwords, bytes or bits.  Swapping twice changes nothing.
uint32_t swapped(uint32_t word, uint32_t data_type) {
  if (data_type >= 1) word = word << 16 | word >> 16;
  if (data_type >= 2) word = (word & 0x00FF'00FF) << 8 | (word >> 8 & 0x00FF'00FF);
  if (data_type == 3) {
    word = (word & 0x0F0F'0F0F) << 4 | (word >> 4 & 0x0F0F'0F0F);
    word = (word & 0x3333'3333) << 2 | (word >> 2 & 0x3333'3333);
    word = (word & 0x5555'5555) << 1 | (word >> 1 & 0x5555'5555);
  }
  return word;
}

class Fifo {
 public:
  uint32_t size() const { return count_; }
  uint32_t room() const { return static_cast<uint32_t>(words_.size()) - count_; }
  uint32_t front() const { return count_ == 0 ? 0 : words_[0]; }
  void push(uint32_t word) { words_[count_++] = word; }
  uint32_t pop() {
    const uint32_t word = words_[0];
    std::shift_left(words_.begin(), words_.end(), 1);
    --count_;
    return word;
  }
  void clear() { count_ = 0; }
  void state(StateIo& io) {
    io(words_, count_);
    if (count_ > words_.size()) throw std::runtime_error("snapshot: damaged");
  }

 private:
  std::array<uint32_t, 8> words_{};
  uint32_t count_ = 0;
};

class Cryp final : public Model {
 public:
  Cryp(Chip& chip, const PeripheralSpec& spec) : Model(chip, spec, table()) {}

 private:
  enum : uint32_t {
    CR = 0x00, SR = 0x04, DIN = 0x08, DOUT = 0x0C, DMACR = 0x10, IMSCR = 0x14, RISR = 0x18, MISR = 0x1C,
    K0LR = 0x20, K3RR = 0x3C, IV0LR = 0x40, IV1RR = 0x4C, CSGCMCCM0R = 0x50, CSGCM0R = 0x70,
    kHash = CSGCMCCM0R, kFirstCounter = CSGCMCCM0R + 0x10, kHashKey = CSGCM0R,  // 4 words each
  };
  // CR
  static constexpr uint32_t kDecrypt = bit(2), kFlush = bit(14), kEnable = bit(15), kCrBits = 0x00FB'83FC;
  // SR
  static constexpr uint32_t kInEmpty = bit(0), kInNotFull = bit(1), kOutNotEmpty = bit(2), kOutFull = bit(3), kBusy = bit(4);
  // DMACR, IMSCR, RISR, MISR
  static constexpr uint32_t kIn = bit(0), kOut = bit(1);

  enum Algorithm : uint32_t { kAesEcb = 4, kAesCbc, kAesCtr, kAesKey, kAesGcm, kAesCcm };
  enum Phase : uint32_t { kInit, kHeader, kPayload, kFinal };

  static Registers table() {
    Registers all = {{CR, "CR"}, {SR, "SR", 3}, {DIN, "DIN"}, {DOUT, "DOUT"}, {DMACR, "DMACR"}, {IMSCR, "IMSCR"},
                     {RISR, "RISR", 1}, {MISR, "MISR"}};
    for (uint32_t i = 0; i < 8; ++i) all.push_back({K0LR + 4 * i, std::format("K{}{}R", i / 2, i % 2 == 0 ? 'L' : 'R')});
    for (uint32_t i = 0; i < 4; ++i) all.push_back({IV0LR + 4 * i, std::format("IV{}{}R", i / 2, i % 2 == 0 ? 'L' : 'R')});
    for (uint32_t i = 0; i < 8; ++i) all.push_back({CSGCMCCM0R + 4 * i, std::format("CSGCMCCM{}R", i)});
    for (uint32_t i = 0; i < 8; ++i) all.push_back({CSGCM0R + 4 * i, std::format("CSGCM{}R", i)});
    return all;
  }

  uint32_t algorithm() const { return bits(reg_(CR), 3, 3) | bits(reg_(CR), 19, 1) << 3; }
  uint32_t phase() const { return bits(reg_(CR), 16, 2); }
  uint32_t data_type() const { return bits(reg_(CR), 6, 2); }
  bool authenticates() const { return algorithm() == kAesGcm || algorithm() == kAesCcm; }
  bool enabled() const { return (reg_(CR) & kEnable) != 0; }
  bool decrypts() const { return (reg_(CR) & kDecrypt) != 0; }
  bool busy() const { return done_at_ != kNever; }

  // ── Registers ───────────────────────────────────────────────────────

  void connect() override {
    in_request_.connect(chip_, name() + "_in");
    out_request_.connect(chip_, name() + "_out");
  }

  uint32_t value(uint32_t reg) const override {
    switch (reg) {
      case SR:
        return (in_.size() == 0 ? kInEmpty : 0) | (in_.room() != 0 ? kInNotFull : 0) | (out_.size() != 0 ? kOutNotEmpty : 0) |
               (out_.room() == 0 ? kOutFull : 0) | (busy() ? kBusy : 0);
      case DOUT: return out_.front();
      case RISR: return (in_.size() < kBlockWords ? kIn : 0) | (out_.size() != 0 ? kOut : 0);
      case MISR: return value(RISR) & reg_(IMSCR) & (enabled() ? kIn | kOut : kOut);
      default: return reg == DIN || (reg >= K0LR && reg <= K3RR) ? 0 : reg_(reg);  // the keys can't be read
    }
  }

  std::optional<Time> steady_until(uint32_t reg) const override {
    return reg == DIN || reg == DOUT ? std::nullopt : std::optional(done_at_);
  }

  uint32_t on_read(uint32_t reg) override {
    if (reg == DOUT) {
      if (out_.size() == 0) {
        warn_once(DOUT | 1, "DOUT is read while the output FIFO is empty");
        return 0;
      }
      const uint32_t word = out_.pop();
      work();
      return word;
    }
    if (reg == DIN && !enabled() && in_.size() != 0) {
      const uint32_t word = in_.pop();
      update();
      return word;
    }
    return value(reg);
  }

  void on_write(uint32_t reg, uint32_t value) override {
    switch (reg) {
      case SR: case DOUT: case RISR: case MISR: return;
      case CR: return write_control(value);
      case DIN:
        if (access_width() != 4) warn_once(DIN | 2, "DIN is not written as a word");
        if (in_.room() == 0) return warn_once(DIN | 1, "DIN is written while the input FIFO is full: ignored");
        in_.push(value);
        return work();
      case DMACR: case IMSCR:
        reg_(reg) = value & (kIn | kOut);
        return update();
      default:
        if (busy()) return warn_once(reg | 1, register_name(reg) + " is written while BUSY is set: ignored");
        if (reg <= K3RR) prepared_ = false;
        reg_(reg) = value;
    }
  }

  void write_control(uint32_t value) {
    const bool starts = (value & kEnable) != 0 && !enabled();
    reg_(CR) = value & kCrBits;
    if ((value & kFlush) != 0 && !enabled()) {
      in_.clear();
      out_.clear();
    }
    if (starts && !can_do()) return;
    work();
  }

  bool can_do() {
    if (algorithm() < kAesEcb) return unsupported("DES and TDES"), false;
    if (algorithm() > kAesCcm) return unsupported(std::format("ALGOMODE {}", algorithm())), false;
    if (bits(reg_(CR), 8, 2) == 3) return unsupported("KEYSIZE 3"), false;
    if (algorithm() == kAesKey) return true;
    // Key preparation leaves the last round key in the key registers, where decryption begins.
    const bool needs_prepared = decrypts() && (algorithm() == kAesEcb || algorithm() == kAesCbc);
    if (needs_prepared && !prepared_) return unsupported("ECB and CBC decryption without key preparation"), false;
    if (!needs_prepared && prepared_) return unsupported("encryption with a key prepared for decryption"), false;
    return true;
  }

  // ── The core ────────────────────────────────────────────────────────

  AesBlock block_at(uint32_t reg) const { return to_block({reg_(reg), reg_(reg + 4), reg_(reg + 8), reg_(reg + 12)}); }
  void set_block(uint32_t reg, const AesBlock& block) {
    for (const uint32_t word : to_words(block)) reg_(std::exchange(reg, reg + 4)) = word;
  }

  uint32_t key_words() const { return 4 + 2 * bits(reg_(CR), 8, 2); }
  Aes aes() const {
    std::vector<uint8_t> key;
    for (uint32_t reg = K3RR + 4 - 4 * key_words(); reg <= K3RR; reg += 4) {
      for (const unsigned shift : {24, 16, 8, 0}) key.push_back(static_cast<uint8_t>(reg_(reg) >> shift));
    }
    return Aes(key);
  }

  // Take what there is to do, and tell everybody about the FIFOs.
  void work() {
    if (enabled() && !busy() && clock_hz() != 0) begin();
    update();
  }

  void begin() {
    const uint32_t rounds_and_ends = key_words() + 10;  // 14, 16 or 18 cycles for a block
    if (algorithm() == kAesKey) {
      prepared_ = true;
      ends_ = true;
      return take(rounds_and_ends);
    }
    const Aes aes = this->aes();
    const bool gcm = algorithm() == kAesGcm;
    if (gcm && phase() == kInit) {
      set_block(kHashKey, aes.encrypt({}));
      set_block(kHash, {});
      // The counter starts at the one after that of the tag.
      set_block(kFirstCounter, block_at(IV0LR));
      --reg_(kFirstCounter + 12);
      ends_ = true;
      return take(rounds_and_ends);
    }
    if (in_.size() < kBlockWords) return;
    const bool answers = !authenticates() || phase() >= kPayload;
    if (answers && out_.room() < kBlockWords) return;

    const bool swaps = !authenticates() || phase() == kHeader || phase() == kPayload;
    Words words;
    for (uint32_t& word : words) word = swapped(in_.pop(), swaps ? data_type() : 0);
    const AesBlock in = to_block(words);
    if (answers) {
      result_ = to_words(authenticates() ? authenticated(aes, in) : plain(aes, in));
      for (uint32_t& word : result_) word = swapped(word, data_type());
    } else {
      absorb(aes, in);
    }
    answers_ = answers;
    ends_ = authenticates() && phase() == kInit;
    const bool twice = algorithm() == kAesCcm && phase() == kPayload;  // the counter and the hash
    take(twice ? 2 * rounds_and_ends : rounds_and_ends);
  }

  void take(uint32_t cycles) {
    done_at_ = chip_.now() + std::max<Time>(1, ticks_to_ns(cycles, clock_hz()));
    chip_.schedule(*this, done_at_);
  }

  AesBlock plain(const Aes& aes, const AesBlock& in) {
    if (algorithm() == kAesCtr) return sum(in, next_key(aes));
    const bool chains = algorithm() == kAesCbc;
    const AesBlock last = chains ? block_at(IV0LR) : AesBlock{};
    const AesBlock out = decrypts() ? sum(aes.decrypt(in), last) : aes.encrypt(sum(in, last));
    if (chains) set_block(IV0LR, decrypts() ? in : out);
    return out;
  }

  // The payload and final phases of GCM and CCM.
  AesBlock authenticated(const Aes& aes, const AesBlock& in) {
    const bool gcm = algorithm() == kAesGcm;
    if (phase() == kFinal) {
      if (!gcm) return sum(block_at(kHash), aes.encrypt(in));  // `in` is the counter block 0
      absorb(aes, in);                                         // the lengths
      return sum(block_at(kHash), aes.encrypt(block_at(kFirstCounter)));
    }
    const AesBlock out = sum(in, next_key(aes));
    // GCM hashes the cipher text, and CCM the clear text.  When that is what comes out, NPBLB says how
    // many of its last bytes don't count.
    const bool hashes_output = gcm != decrypts();
    AesBlock hashed = hashes_output ? out : in;
    if (hashes_output) std::fill(hashed.end() - bits(reg_(CR), 20, 4), hashed.end(), uint8_t{0});
    absorb(aes, hashed);
    return out;
  }

  void absorb(const Aes& aes, const AesBlock& block) {
    const AesBlock hash = sum(block_at(kHash), block);
    if (algorithm() == kAesGcm) return set_block(kHash, gcm_product(hash, block_at(kHashKey)));
    // CCM's first block starts a new hash.
    set_block(kHash, aes.encrypt(phase() == kInit ? block : hash));
  }

  AesBlock next_key(const Aes& aes) {
    const AesBlock key = aes.encrypt(block_at(IV0LR));
    ++reg_(IV1RR);
    return key;
  }

  void on_time() override {
    if (!busy() || chip_.now() < done_at_) return;
    done_at_ = kNever;
    if (std::exchange(answers_, false)) {
      for (const uint32_t word : result_) out_.push(word);
    }
    if (std::exchange(ends_, false)) reg_(CR) &= ~kEnable;
    work();
  }

  // ── Interrupts and DMA ──────────────────────────────────────────────

  // The DMA moves words within set(), which comes back here: each level is worked out when it is set.
  void update() {
    in_request_.set(enabled() && (reg_(DMACR) & kIn) != 0 && in_.room() >= kBlockWords);
    out_request_.set(enabled() && (reg_(DMACR) & kOut) != 0 && out_.size() != 0);
    set_irq(0, value(MISR) != 0);
  }

  std::vector<Time*> deadlines() override { return {&done_at_}; }
  void deadlines_moved() override { chip_.schedule(*this, done_at_); }

  void on_reset() override {
    in_.clear();
    out_.clear();
    prepared_ = answers_ = ends_ = false;
    done_at_ = kNever;
    chip_.schedule(*this, kNever);
    update();
  }

  void on_state(StateIo& io) override {
    in_.state(io);
    out_.state(io);
    in_request_.state(io);
    out_request_.state(io);
    io(result_, answers_, ends_, prepared_, done_at_);
  }

  Fifo in_, out_;
  DmaRequest in_request_, out_request_;
  Words result_{};         // of the block that the core works on
  bool answers_ = false;   // and whether it goes to the output
  bool ends_ = false;      // it clears CRYPEN: key preparation and the init phases
  bool prepared_ = false;  // the key registers hold a key for decryption
  Time done_at_ = kNever;  // busy until then
};

}  // namespace

std::unique_ptr<Peripheral> make_cryp(Chip& chip, const PeripheralSpec& spec) { return std::make_unique<Cryp>(chip, spec); }

}  // namespace costar::target::stm32

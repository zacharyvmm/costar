#include "costar/target/unmodelled.hpp"

#include <format>
#include <utility>

namespace costar::target {

std::optional<Unmodelled> parse_unmodelled(std::string_view name) {
  if (name == "stop") return Unmodelled::Stop;
  if (name == "warn") return Unmodelled::Warn;
  if (name == "svd") return Unmodelled::Svd;
  return std::nullopt;
}

UnmodelledRegisters::UnmodelledRegisters(Chip& chip, const BoardSpec& board, const ElfImage& firmware,
                                         std::function<uint32_t()> pc)
    : chip_(chip), mode_(board.unmodelled), svd_(board.svd), firmware_(firmware), pc_(std::move(pc)) {
  // An Arm core's peripherals have a region of their own.  Others can be anywhere
  // but around address 0, where a null pointer leads.
  const bool riscv = board.core.type.starts_with("rv");
  first_ = riscv ? 0x1000 : 0x4000'0000;
  last_ = riscv ? 0x7fff'ffff : 0x5fff'ffff;
}

UnmodelledRegisters::Word UnmodelledRegisters::word_at(uint32_t address) const {
  Word word;
  const Svd::Register* first = svd_ == nullptr ? nullptr : svd_->in_word(address);
  if (first == nullptr) return word;
  word.writable = 0;
  const Svd::Register* const end = svd_->registers().data() + svd_->registers().size();
  for (const Svd::Register* reg = first; reg != end && reg->address - address < 4; ++reg) {
    const unsigned shift = 8 * (reg->address - address);
    word.reset |= reg->reset << shift;
    word.writable |= reg->writable << shift;
    word.clears |= reg->clears << shift;
    word.sets |= reg->sets << shift;
    word.toggles |= reg->toggles << shift;
  }
  return word;
}

std::string UnmodelledRegisters::name_of(uint32_t address) const {
  const Svd::Register* reg = svd_ == nullptr ? nullptr : svd_->at(address);
  if (reg != nullptr) return std::format("{} (0x{:08x})", reg->full_name(), address);
  const std::string_view peripheral = svd_ == nullptr ? std::string_view() : svd_->peripheral_at(address);
  return peripheral.empty() ? std::format("0x{:08x}", address) : std::format("0x{:08x} in {}", address, peripheral);
}

std::string UnmodelledRegisters::where() const {
  const uint32_t pc = pc_();
  const ElfImage::Symbol* function = firmware_.at(pc);
  return function != nullptr ? "in " + function->name : std::format("at 0x{:08x}", pc);
}

bool UnmodelledRegisters::goes_on(uint32_t address, unsigned width, const char* does) {
  if (address % width != 0) return false;
  const bool known = svd_ != nullptr && svd_->in_word(address & ~3u) != nullptr;
  if (mode_ == Unmodelled::Stop) {
    if (!known) return false;
    chip_.unsupported(std::format("firmware {} {}, which nothing models, {}: unmodelled = \"svd\" lets it go on", does,
                                  name_of(address), where()));
    return true;
  }
  if (known || (mode_ == Unmodelled::Warn && address >= first_ && address <= last_)) return true;
  if (svd_ == nullptr || svd_->peripheral_at(address).empty()) return false;
  chip_.unsupported(std::format("firmware {} {}, a register that the SVD file doesn't have, {}: unmodelled = \"warn\" lets it "
                                "go on",
                                does, name_of(address), where()));
  return true;
}

void UnmodelledRegisters::say_once(uint32_t address, bool writes, uint32_t value) {
  const Svd::Register* reg = svd_ == nullptr ? nullptr : svd_->at(address);
  uint8_t& said = said_[reg == nullptr ? address : reg->address];
  const uint8_t what = writes ? 2 : 1;
  if (said & what) return;
  said |= what;
  const std::string fields = reg == nullptr ? "" : describe_fields(*reg, value);
  chip_.trace("unmodelled", address, std::format("{} {} = 0x{:x}{}, {}", writes ? "write" : "read", name_of(address), value,
                                                 fields.empty() ? "" : " [" + fields + "]", where()));
}

bool UnmodelledRegisters::read(uint32_t address, unsigned width, uint32_t& value) {
  if (!goes_on(address, width, "reads")) return false;
  value = mode_ == Unmodelled::Stop ? 0 : peek(address, width).value_or(0);
  if (mode_ != Unmodelled::Stop) say_once(address, false, value);
  return true;
}

std::optional<uint32_t> UnmodelledRegisters::peek(uint32_t address, unsigned width) const {
  if (mode_ == Unmodelled::Stop || address % width != 0) return std::nullopt;
  const bool known = svd_ != nullptr && svd_->in_word(address & ~3u) != nullptr;
  if (!known && (mode_ == Unmodelled::Svd || address < first_ || address > last_)) return std::nullopt;
  const auto written = words_.find(address & ~3u);
  const uint32_t word = written != words_.end() ? written->second : word_at(address & ~3u).reset;
  const uint32_t mask = width == 4 ? UINT32_MAX : (1u << 8 * width) - 1;
  return word >> 8 * (address % 4) & mask;
}

bool UnmodelledRegisters::write(uint32_t address, unsigned width, uint32_t value) {
  if (!goes_on(address, width, "writes")) return false;
  if (mode_ == Unmodelled::Stop) return true;
  const Word word = word_at(address & ~3u);
  uint32_t& now = words_.try_emplace(address & ~3u, word.reset).first->second;
  const unsigned shift = 8 * (address % 4);
  const uint32_t written = (width == 4 ? UINT32_MAX : (1u << 8 * width) - 1) << shift;
  const uint32_t bits = value << shift & written;
  now = (now & ~(word.writable & written)) | (bits & word.writable);
  now = ((now & ~(bits & word.clears)) | (bits & word.sets)) ^ (bits & word.toggles);
  say_once(address, true, value & (written >> shift));
  return true;
}

}  // namespace costar::target

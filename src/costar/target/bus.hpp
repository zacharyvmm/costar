#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "costar/target/peripheral.hpp"
#include "costar/target/state_io.hpp"

namespace costar::target {

class Sharing;

// The 32-bit address space of one chip: memories that are read and written
// directly, and peripherals.  Little-endian.
//
// Memory is found through a two-level page table, so a direct access costs two
// loads, aliases (flash at 0 on an STM32) are free, and they can change at run
// time.
//
// On a chip with several cores each has a Bus, its view of the address space.
// They show the same memories and peripherals where the cores share them, and
// direct accesses are limited to what no other core can notice (sharing.hpp).
class Bus {
 public:
  static constexpr uint32_t kPageBits = 10;
  static constexpr uint32_t kPageSize = 1u << kPageBits;

  // Who uses a page of memory, on a chip with several cores: see sharing.hpp.
  struct PageUse {
    uint8_t* bytes;
    uint32_t address;
    bool writable;
    bool monitored = false;  // there was an exclusive load: every store has to be seen
    int8_t owner = 0;        // a core's number, or one of Sharing's names for several
    uint8_t code = 0;        // the cores that hold decoded instructions from it, by bit
    uint8_t last_user = 0;
    uint8_t patience = 0;
    uint32_t streak = 0, reads = 0;
  };
  struct Memory {
    std::string name;
    uint32_t base;
    uint32_t size;
    bool writable;  // by the core's stores (RAM); flash is programmed through load()
    std::vector<uint8_t> bytes;
    std::vector<PageUse> uses = {};  // by page; empty with one core
    const Bus* saved_by = nullptr;   // the one whose state() has the contents
  };

  Bus();
  Bus(const Bus&) = delete;
  Bus& operator=(const Bus&) = delete;

  // ── Building ────────────────────────────────────────────────────────
  // Bases and sizes are multiples of kPageSize.  Throws if ranges overlap.
  void add_memory(std::string name, uint32_t base, uint32_t size, bool writable, uint8_t fill = 0);
  // One that another core's Bus has, too.
  void add_memory(std::shared_ptr<Memory> memory);
  void add_peripheral(uint32_t base, uint32_t size, Peripheral& peripheral);
  // Show `size` bytes of memory from `target` at `base` too, replacing what
  // was mapped there.  May be called while running.
  void map_alias(uint32_t base, uint32_t target, uint32_t size);

  // Asked where nothing else is.  False: nothing is there either.  nullptr: nobody.
  class Elsewhere {
   public:
    virtual bool read(uint32_t address, unsigned width, uint32_t& value) = 0;
    virtual bool write(uint32_t address, unsigned width, uint32_t value) = 0;
    virtual std::optional<uint32_t> peek(uint32_t address, unsigned width) const = 0;

   protected:
    ~Elsewhere() = default;
  };
  void set_elsewhere(Elsewhere* elsewhere) { elsewhere_ = elsewhere; }
  Elsewhere* elsewhere() const { return elsewhere_; }
  // Let `by` answer in the place of `peripheral` from now on: one that passes
  // the accesses on, to see them.
  void replace_peripheral(const Peripheral& peripheral, Peripheral& by);
  // Every peripheral there is, with its base.
  std::vector<std::pair<uint32_t, Peripheral*>> peripherals() const;

  // ── Access ──────────────────────────────────────────────────────────
  // Host address of [address, address + size) if it lies in one page of
  // memory (that is writable, for direct_write); else nullptr.
  const uint8_t* direct_read(uint32_t address, uint32_t size) const { return direct(address, size, &Page::read); }
  uint8_t* direct_write(uint32_t address, uint32_t size) const { return direct(address, size, &Page::write); }

  // One access of 1, 2 or 4 bytes, by the core or a DMA controller.
  // False: nothing answers there, or a store to read-only memory.
  // Unaligned accesses work in memory and fail on peripherals.
  bool read(uint32_t address, unsigned width, uint32_t& value);
  bool write(uint32_t address, unsigned width, uint32_t value);
  // Memory only, of any length and alignment, whichever core uses it.
  bool read_block(uint32_t address, std::span<uint8_t> to) const;
  bool write_block(uint32_t address, std::span<const uint8_t> from);
  // As write_block, read-only memory included: loading images, programming
  // flash, debuggers.
  bool load(uint32_t address, std::span<const uint8_t> from);
  // Without side effects, for debuggers: peripherals by peek().
  std::optional<uint32_t> peek(uint32_t address, unsigned width) const;
  // Peripheral::steady() of the one that answers there, until another core's turn.
  std::optional<Steady> steady(uint32_t address, unsigned width) const;

  // Host address of [address, address + size) in one page of memory, to fetch
  // code from: also where data accesses aren't direct because of another core.
  const uint8_t* fetch(uint32_t address, uint32_t size) const { return direct(address, size, &Page::bytes); }
  bool is_memory(uint32_t address, size_t size) const;
  // The offset in `peripheral` if it is the one that answers at `address`.
  std::optional<uint32_t> offset_in(const Peripheral& peripheral, uint32_t address) const;
  // The same for memory that stores can change, and whether an address is in some.
  const uint8_t* stored(uint32_t address, uint32_t size) const { return direct(address, size, &Page::stores); }
  bool stores_reach(uint32_t address) const { return stored(address, 1) != nullptr; }

  // Called after memory changed other than by the core's own stores through
  // direct_write(): write(), write_block(), load() and map_alias().  The core
  // drops code it decoded there.
  void on_change(std::function<void(uint32_t address, uint32_t size)> listener) { changed_ = std::move(listener); }

  // ── Several cores (all of it does nothing on a chip with one) ───────
  // Be the view of core `lane`.  Memories come after this.
  void share(Sharing& sharing, unsigned lane);
  bool shared() const { return sharing_ != nullptr; }
  // Whether everything that other cores did before the next instruction has
  // been executed.  If not, or if another core uses the memory it reaches, an
  // access is held: it fails, held() says why, and the core has to execute the
  // instruction again in its next run(), as if it had never started.
  enum class Held : uint8_t {
    No,
    Turn,   // until the other cores have come as far
    Epoch,  // until the end of the epoch
  };
  void start_run(bool has_turn) { turn_ = has_turn, held_ = Held::No; }
  Held held() const { return held_; }
  // Whether the next accesses to memory in this range won't be held.
  bool claim(uint32_t address, uint32_t size, bool write) { return sharing_ == nullptr || claim_pages(address, size, write); }
  // Whether another bus master may access memory there now.  If not, it will at the epoch's end.
  bool free_for_dma(uint32_t address, uint32_t size, bool write);
  // The core has decoded code from this page: it wants to know what others store there.
  void holds_code(uint32_t address);
  // The core has an exclusive reservation, until another one stores there.
  void reserve(uint32_t address, uint32_t size);
  // To be asked first, as claim(): another core that is ahead may have stored
  // there by now, or not yet.
  bool claim_reservation() { return sharing_ == nullptr || claim_pages(reserved_, 1, /*write=*/false); }
  bool reservation_lost() const { return sharing_ != nullptr && reserved_size_ == 0; }
  // on_change() is called because of who may access memory: its contents are the same.
  bool only_shown() const { return showing_; }

  const std::vector<std::shared_ptr<Memory>>& memories() const { return memories_; }
  Memory* memory(std::string_view name) const;

  // The contents of writable memory (flash is saved too) and the aliases.
  void state(StateIo& io);

 private:
  friend class Sharing;
  struct Page {
    uint8_t* read = nullptr;
    uint8_t* write = nullptr;
    uint8_t* bytes = nullptr;   // the memory, whoever may access it directly,
    uint8_t* stores = nullptr;  // and if it is writable
    PageUse* use = nullptr;
  };
  static constexpr uint32_t kLeafBits = 11;
  using Leaf = std::array<Page, 1u << kLeafBits>;
  struct Range {
    uint32_t base;
    uint32_t size;
    Peripheral* peripheral;
  };
  struct Alias {
    uint32_t base;
    uint32_t target;
    uint32_t size;
  };

  const Page& page(uint32_t address) const {
    return (*table_[address >> (kPageBits + kLeafBits)])[(address >> kPageBits) & ((1u << kLeafBits) - 1)];
  }
  uint8_t* direct(uint32_t address, uint32_t size, uint8_t* Page::* side) const {
    uint8_t* base = page(address).*side;
    const uint32_t offset = address & (kPageSize - 1);
    return base == nullptr || offset + size > kPageSize ? nullptr : base + offset;
  }
  Page& page_to_change(uint32_t address);
  const Range* range(uint32_t address) const;
  bool is_elsewhere(uint32_t address, unsigned width) const;
  bool copy_in(uint32_t address, std::span<const uint8_t> from, uint8_t* Page::* side);
  void map(const Memory& memory);
  bool claim_pages(uint32_t address, uint32_t size, bool write);
  bool hold(Held why) { return held_ = why, false; }
  bool is_private(uint32_t first, uint32_t last) const;  // to this core, as its model says
  void changed(uint32_t address, uint32_t size) {
    if (changed_) changed_(address, size);
  }

  static const Leaf kEmptyLeaf;
  std::vector<const Leaf*> table_;
  std::vector<std::unique_ptr<Leaf>> leaves_;
  std::vector<std::shared_ptr<Memory>> memories_;
  std::vector<Range> ranges_;  // by base
  std::vector<Alias> aliases_;
  mutable size_t last_range_ = 0;
  Elsewhere* elsewhere_ = nullptr;
  std::function<void(uint32_t, uint32_t)> changed_;

  Sharing* sharing_ = nullptr;  // with several cores
  unsigned lane_ = 0;
  bool turn_ = true;
  bool showing_ = false;
  Held held_ = Held::No;
  uint32_t reserved_ = 0, reserved_size_ = 0;
};

}  // namespace costar::target

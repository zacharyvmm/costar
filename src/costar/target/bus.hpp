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

// The 32-bit address space of one chip: memories that are read and written
// directly, and peripherals.  Little-endian.
//
// Memory is found through a two-level page table, so a direct access costs two
// loads, aliases (flash at 0 on an STM32) are free, and they can change at run
// time.
class Bus {
 public:
  static constexpr uint32_t kPageBits = 10;
  static constexpr uint32_t kPageSize = 1u << kPageBits;

  struct Memory {
    std::string name;
    uint32_t base;
    uint32_t size;
    bool writable;  // by the core's stores (RAM); flash is programmed through load()
    std::vector<uint8_t> bytes;
  };

  Bus();
  Bus(const Bus&) = delete;
  Bus& operator=(const Bus&) = delete;

  // ── Building ────────────────────────────────────────────────────────
  // Bases and sizes are multiples of kPageSize.  Throws if ranges overlap.
  void add_memory(std::string name, uint32_t base, uint32_t size, bool writable, uint8_t fill = 0);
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
  // Memory only, of any length and alignment.
  bool read_block(uint32_t address, std::span<uint8_t> to) const;
  bool write_block(uint32_t address, std::span<const uint8_t> from);
  // As write_block, read-only memory included: loading images, programming
  // flash, debuggers.
  bool load(uint32_t address, std::span<const uint8_t> from);
  // Without side effects, for debuggers: peripherals by peek().
  std::optional<uint32_t> peek(uint32_t address, unsigned width) const;

  // Called after memory changed other than by the core's own stores through
  // direct_write(): write(), write_block(), load() and map_alias().  The core
  // drops code it decoded there.
  void on_change(std::function<void(uint32_t address, uint32_t size)> listener) { changed_ = std::move(listener); }

  const std::vector<std::unique_ptr<Memory>>& memories() const { return memories_; }
  Memory* memory(std::string_view name) const;

  // The contents of writable memory (flash is saved too) and the aliases.
  void state(StateIo& io);

 private:
  struct Page {
    uint8_t* read = nullptr;
    uint8_t* write = nullptr;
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
  void changed(uint32_t address, uint32_t size) {
    if (changed_) changed_(address, size);
  }

  static const Leaf kEmptyLeaf;
  std::vector<const Leaf*> table_;
  std::vector<std::unique_ptr<Leaf>> leaves_;
  std::vector<std::unique_ptr<Memory>> memories_;
  std::vector<Range> ranges_;  // by base
  std::vector<Alias> aliases_;
  mutable size_t last_range_ = 0;
  Elsewhere* elsewhere_ = nullptr;
  std::function<void(uint32_t, uint32_t)> changed_;
};

}  // namespace costar::target

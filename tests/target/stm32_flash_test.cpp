// The flash of the families that program it by double words, and which three things are kept
// apart there: the page number that a register has, the bank and address that it stands for, and
// whether a double word was programmed since its erase.
#include <doctest/doctest.h>

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

#include "costar/target/stm32/flash.hpp"
#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kFlash = 0x0800'0000, kErased = 0xFFFF'FFFF;
// CR
constexpr uint32_t kPageErase = 1u << 1, kMassErase1 = 1u << 2, kMassErase2 = 1u << 15, kStart = 1u << 16;
// SR
constexpr uint32_t kOperationError = 1u << 1, kProgramError = 1u << 3, kBusy = 3u << 16, kErrors = 0xC3FA;

void unlock(TestBoard& board) {
  board.write("flash.KEYR", 0x4567'0123);
  board.write("flash.KEYR", 0xCDEF'89AB);
}
// These return the errors, and clear them.
uint32_t end(TestBoard& board) {
  board.wait("flash.SR", kBusy, 0);
  const uint32_t errors = board.read("flash.SR") & kErrors;
  board.write("flash.SR", kErrors);
  return errors;
}
uint32_t program(TestBoard& board, uint32_t address, uint32_t low, uint32_t high) {
  board.write("flash.CR", 1);
  board.write(address, low);
  board.write(address + 4, high);
  const uint32_t errors = end(board);
  board.write("flash.CR", 0);
  return errors;
}
uint32_t program(TestBoard& board, uint32_t address, uint32_t value) { return program(board, address, value, value); }
// `selection`: PNB and BKER, in place.
uint32_t erase_page(TestBoard& board, uint32_t selection) {
  board.write("flash.CR", kPageErase | selection);
  board.write("flash.CR", kPageErase | selection | kStart);
  const uint32_t errors = end(board);
  board.write("flash.CR", 0);
  return errors;
}
void load_options(TestBoard& board, uint32_t options) {
  board.write("flash.OPTKEYR", 0x0819'2A3B);
  board.write("flash.OPTKEYR", 0x4C5D'6E7F);
  board.write("flash.OPTR", options);
  board.write("flash.CR", 1u << 17);
  board.wait("flash.SR", kBusy, 0);
  board.write("flash.CR", 1u << 27);
  board.run_us(1);
  unlock(board);
}

struct Bank {
  uint32_t base, size;
};
// Flash in the pieces that the chip has it in.
TestBoard::Change with_flash(int64_t size_kb, const std::vector<Bank>& pieces) {
  return [=](BoardSpec& spec) {
    part_of(spec, "flash").params["size_kb"] = size_kb;
    PeripheralSpec array = part_of(spec, "flash_array");
    MemorySpec memory = *std::ranges::find(spec.memories, "flash", &MemorySpec::name);
    std::erase_if(spec.peripherals, [](const PeripheralSpec& part) { return part.name == "flash_array"; });
    std::erase_if(spec.memories, [](const MemorySpec& m) { return m.name == "flash"; });
    for (AliasSpec& alias : spec.aliases) alias.size = pieces[0].size;
    for (size_t i = 0; i < pieces.size(); ++i) {
      array.name = "flash_array" + std::to_string(i);
      memory.name = "flash" + std::to_string(i);
      array.base = memory.base = pieces[i].base;
      array.size = memory.size = pieces[i].size;
      spec.peripherals.push_back(array);
      spec.memories.push_back(memory);
    }
  };
}

}  // namespace

// ── The page number ───────────────────────────────────────────────────

// Zephyr's erase_page() (flash_stm32g0x.c) sets BKER for the second bank, and counts its pages
// from 256 on.  RM0444, 3.7.5: PNB has seven bits, and what is above it is reserved.
TEST_CASE("stm32g0 flash: Zephyr's driver erases each page of a G0B1's second bank") {
  constexpr uint32_t kSecond = kFlash + 0x4'0000, kPage = 0x800;
  for (const uint32_t page : {0u, 1u, 96u, 127u}) {
    CAPTURE(page);
    TestBoard board("nucleo_g0b1re");
    unlock(board);
    const uint32_t address = kSecond + page * kPage;
    const std::vector<uint32_t> others = {kFlash + page * kPage, page > 0 ? address - 8 : address + kPage};
    for (const uint32_t other : others) program(board, other, 1);
    CHECK(program(board, address, 0x1234'5678) == 0);
    CHECK(program(board, address + kPage - 8, 0x1234'5678) == 0);
    CHECK(erase_page(board, 1u << 13 | (256 + page) << 3) == 0);
    CHECK(board.read(address) == kErased);
    CHECK(board.read(address + kPage - 8) == kErased);
    for (const uint32_t other : others) CHECK(board.read(other) == 1);
    CHECK(board.warnings() == 0);
  }
}

// The width of PNB: RM0351, 3.7.6; RM0394, 3.7.5; RM0440, 3.7.6; RM0444, 3.7.5; RM0434, 3.10.6.
TEST_CASE("stm32 flash: a page number has the bits that the chip's register has, and has to be one of its pages") {
  struct Case {
    std::string board;
    uint32_t page_size, bank_bit;  // 0: one bank
    uint32_t last;                 // page of a bank
    uint32_t reserved;             // bits of CR next to PNB, which mean nothing
    bool has_more;                 // the field can name pages that the chip lacks
  };
  for (const Case& c : {Case{"nucleo_l476rg", 0x800, 1u << 11, 255, 0, false}, Case{"nucleo_l432kc", 0x800, 0, 127, 1u << 10, false},
                        Case{"nucleo_g474re", 0x800, 1u << 11, 127, 1u << 10, false}, Case{"nucleo_g0b1re", 0x800, 1u << 13, 127, 7u << 10, false},
                        Case{"nucleo_g071rb", 0x800, 0, 63, 7u << 10, true}, Case{"nucleo_wb55rg", 0x1000, 0, 255, 1u << 11, false}}) {
    CAPTURE(c.board);
    TestBoard board(c.board);
    unlock(board);
    std::vector<std::pair<uint32_t, uint32_t>> banks = {{0, kFlash}};  // the bit that chooses it, and where it is
    if (c.bank_bit != 0) banks.push_back({c.bank_bit, kFlash + (c.last + 1) * c.page_size});
    for (const auto& [chosen, base] : banks) {
      const uint32_t address = base + c.last * c.page_size;
      CHECK(program(board, address, 5) == 0);
      CHECK(program(board, address - 8, 5) == 0);
      CHECK(erase_page(board, chosen | c.last << 3 | c.reserved) == 0);
      CHECK(board.read(address) == kErased);
      CHECK(board.read(address - 8) == 5);
    }
    if (!c.has_more) continue;
    CHECK(board.warnings() == 0);
    CHECK(erase_page(board, (c.last + 1) << 3) == kOperationError);
    CHECK(board.warnings("doesn't have") == 1);
  }
}

// ── Banks and addresses ───────────────────────────────────────────────

// RM0440, tables 7 and 8: a G474 of 256 KB has its second bank where that of 512 KB is, and with
// DBANK = 0 its flash is in one piece.  RM0351, table 10, and RM0444, table 10: an L4's and a G0's
// second half follows the first.
TEST_CASE("stm32 flash: the second bank of a smaller chip is where its manual has it") {
  struct Case {
    std::string board;
    int64_t size_kb;
    uint32_t bank_bit, second;
  };
  for (const Case& c : {Case{"nucleo_g474re", 256, 1u << 11, 0x4'0000}, Case{"nucleo_g474re", 128, 1u << 11, 0x4'0000},
                        Case{"nucleo_l476rg", 512, 1u << 11, 0x4'0000}, Case{"nucleo_l476rg", 256, 1u << 11, 0x2'0000},
                        Case{"nucleo_g0b1re", 256, 1u << 13, 0x2'0000}}) {
    CAPTURE(c.board);
    CAPTURE(c.size_kb);
    const auto half = static_cast<uint32_t>(c.size_kb * 512);
    TestBoard board(c.board, with_flash(c.size_kb, {{kFlash, half}, {kFlash + c.second, half}}));
    unlock(board);
    if (c.board == "nucleo_l476rg") load_options(board, board.read("flash.OPTR") | 1u << 21);  // DUALBANK
    const uint32_t last = half / 0x800 - 1;
    for (const uint32_t page : {0u, last}) {
      CAPTURE(page);
      const uint32_t first = kFlash + page * 0x800, second = first + c.second;
      CHECK(program(board, first, 1) == 0);
      CHECK(program(board, second, 2) == 0);
      CHECK(erase_page(board, c.bank_bit | page << 3) == 0);
      CHECK(board.read(first) == 1);
      CHECK(board.read(second) == kErased);
      CHECK(program(board, second, 2) == 0);
      board.write("flash.CR", kMassErase2 | kStart);
      CHECK(end(board) == 0);
      CHECK(board.read(first) == 1);
      CHECK(board.read(second) == kErased);
    }
    CHECK(board.warnings() == 0);
    CHECK(erase_page(board, c.bank_bit | (last + 1) << 3) == kOperationError);
    CHECK(board.warnings("doesn't have") == 1);
  }
}

TEST_CASE("stm32 flash: an erase or a program that reaches no flash fails, and says so") {
  constexpr uint32_t kSize = 0x4'0000;
  SUBCASE("a G4's second bank on a board with its flash in one piece") {
    TestBoard board("nucleo_g474re", with_flash(256, {{kFlash, kSize}}));
    unlock(board);
    CHECK(program(board, kFlash + 0x2'0000, 1) == kProgramError);  // the gap between its banks
    CHECK(board.warnings("where neither bank is") == 1);
    CHECK(erase_page(board, 1u << 11) == kOperationError);
    CHECK(board.warnings("where the board has no flash") == 1);
    board.write("flash.CR", kMassErase1 | kMassErase2 | kStart);
    CHECK(end(board) == kOperationError);
    // Which it is with DBANK = 0.
    load_options(board, board.read("flash.OPTR") & ~(1u << 22));
    CHECK(program(board, kFlash + 0x2'0000, 1) == 0);
    CHECK(erase_page(board, 32u << 3) == 0);
    CHECK(board.read(kFlash + 0x2'0000) == kErased);
  }
  SUBCASE("a board with less flash than its controller has") {
    struct Case {
      std::string board;
      int64_t size_kb;
      uint32_t bank_bit, last_page;
    };
    for (const Case& c : {Case{"nucleo_l476rg", 1024, 1u << 11, 255}, Case{"nucleo_wb55rg", 1024, 0, 255}, Case{"nucleo_g0b1re", 512, 1u << 13, 127}}) {
      CAPTURE(c.board);
      TestBoard board(c.board, with_flash(c.size_kb, {{kFlash, kSize}}));
      unlock(board);
      CHECK(erase_page(board, c.bank_bit | c.last_page << 3) == kOperationError);
      CHECK(board.warnings("where the board has no flash") == 1);
    }
  }
  SUBCASE("an L0") {
    TestBoard board("nucleo_l073rz", with_flash(192, {{kFlash, 0x1'0000}}));
    board.write("flash.PEKEYR", 0x89AB'CDEF);
    board.write("flash.PEKEYR", 0x0203'0405);
    board.write("flash.PRGKEYR", 0x8C9D'AEBF);
    board.write("flash.PRGKEYR", 0x1314'1516);
    board.write("flash.PECR", 1u << 9 | 1u << 3);
    dynamic_cast<stm32::Flash&>(*board.system().find("flash")).program(kFlash + 0x1'0000, 0, 4);
    CHECK((board.read("flash.SR") & (1 | 1u << 9)) == 1u << 9);
    CHECK(board.warnings("where the board has no flash") == 1);
  }
  SUBCASE("an F1") {
    TestBoard board("nucleo_f103rb", with_flash(128, {{kFlash, 0x1'0000}}));
    unlock(board);
    board.write("flash.AR", kFlash + 0x1'0000);
    board.write("flash.CR", 1u << 1);
    board.write("flash.CR", 1u << 1 | 1u << 6);
    CHECK((board.read("flash.SR") & 1) == 0);
    CHECK(board.warnings("where the board has no flash") == 1);
  }
  SUBCASE("an F4") {
    TestBoard board("stm32f4_disco", with_flash(1024, {{kFlash, 0x8'0000}}));
    unlock(board);
    board.write("flash.CR", 1u << 1 | 11u << 3);
    board.write("flash.CR", 1u << 1 | 11u << 3 | kStart);
    CHECK((board.read("flash.SR") & (kOperationError | 1u << 16)) == kOperationError);
    CHECK(board.warnings("where the board has no flash") == 1);
    board.write("flash.SR", kOperationError);
    board.write("flash.CR", kMassErase2);
    board.write("flash.CR", kMassErase2 | kStart);  // MER1, of a second bank
    CHECK((board.read("flash.SR") & (kOperationError | 1u << 16)) == kOperationError);
    CHECK(board.warnings("a bank that this chip doesn't have") == 1);
  }
  SUBCASE("an H7") {
    constexpr uint32_t kSecond = kFlash + 0x10'0000, kNothingThere = 1u << 22;
    TestBoard board("nucleo_h743zi", with_flash(2048, {{kFlash, 0x10'0000}}));
    board.write("flash.KEYR2", 0x4567'0123);
    board.write("flash.KEYR2", 0xCDEF'89AB);
    const auto fails = [&] {
      CHECK((board.read("flash.SR2") & (kNothingThere | 7)) == kNothingThere);  // nor is it busy
      CHECK(board.irq(4));
      board.write("flash.CCR2", kNothingThere);
      board.run_ms(20'000);
      CHECK(board.read("flash.SR2") == 0);  // no end either
      CHECK_FALSE(board.irq(4));
    };
    constexpr uint32_t kInterrupts = kNothingThere | 1u << 16;
    board.write("flash.CR2", 1u << 2 | 3u << 8 | kInterrupts);
    board.set("flash.CR2", 1u << 7);
    fails();
    CHECK(board.warnings("where the board has no flash") == 1);
    board.write("flash.CR2", 1u << 3 | kInterrupts);
    board.set("flash.CR2", 1u << 7);
    fails();
    board.write("flash.CR2", 1u << 1 | kInterrupts);
    auto& flash = dynamic_cast<stm32::Flash&>(*board.system().find("flash"));
    for (uint32_t i = 0; i < 32; i += 4) flash.program(kSecond + i, i, 4);
    fails();
    // The first bank is there.
    CHECK(board.read("flash.SR1") == 0);
    CHECK(board.read(kFlash) == kErased);
  }
}

// ── Whether a double word is programmed ───────────────────────────────

// RM0351, 3.3.7: "Programming in a previously programmed address is not allowed except if the data
// to write is full zero", and its ECC bits were programmed with it, so that ones only don't leave
// it as an erase does (3.3.2: there, a read corrects an error).
TEST_CASE("stm32 flash: a double word of ones is programmed, until it is erased") {
  constexpr uint32_t kAt = kFlash + 0x1'0000;
  for (const char* name : {"nucleo_l476rg", "nucleo_l432kc", "nucleo_g071rb", "nucleo_g0b1re", "nucleo_g474re", "nucleo_wb55rg"}) {
    CAPTURE(name);
    const uint32_t page = 0x1'0000 / (std::string(name) == "nucleo_wb55rg" ? 0x1000 : 0x800);
    TestBoard board(name);
    unlock(board);
    CHECK(program(board, kAt, kErased) == 0);
    CHECK(program(board, kAt, 5) == kProgramError);
    CHECK(board.read(kAt) == kErased);
    CHECK(program(board, kAt + 8, 5) == 0);  // the next one isn't

    // Zeros may follow at any time.
    CHECK(program(board, kAt + 16, kErased) == 0);
    CHECK(program(board, kAt + 16, 0) == 0);
    CHECK(program(board, kAt + 16, 5) == kProgramError);

    // It outlasts a snapshot,
    const std::vector<uint8_t> saved = board.system().save();
    TestBoard other(name);
    other.system().restore(saved);
    CHECK(program(other, kAt, 5) == kProgramError);

    // and a reset,
    board.system().hold_in_reset(true);
    board.system().hold_in_reset(false);
    board.run_us(1);
    unlock(board);
    CHECK(program(board, kAt, 5) == kProgramError);

    // but not an erase of its page or bank.
    CHECK(erase_page(board, (page + 1) << 3) == 0);
    CHECK(program(board, kAt, 5) == kProgramError);
    CHECK(erase_page(board, page << 3) == 0);
    CHECK(program(board, kAt, 5) == 0);
    CHECK(board.read(kAt) == 5);
    CHECK(program(other, kAt, 5) == kProgramError);
    other.write("flash.CR", kMassErase1 | kStart);
    CHECK(end(other) == 0);
    CHECK(program(other, kAt, 5) == 0);
  }
}

// ── What a reset does to SRAM2 ────────────────────────────────────────

// RM0351, 3.4.1: "0: SRAM2 erased when a system reset occurs".  The end of standby is a power
// reset (6.1.1).
TEST_CASE("stm32 flash: SRAM2_RST has each system reset erase SRAM2, or the G4's CCM SRAM, and nothing else") {
  struct Case {
    std::string board;
    uint32_t first, size;
  };
  constexpr uint32_t kMarker = 0xCAFE'0001;
  for (const Case& c : {Case{"nucleo_l476rg", 0x1000'0000, 0x8000}, Case{"nucleo_l432kc", 0x2000'C000, 0x4000},
                        Case{"nucleo_g474re", 0x2001'8000, 0x8000}, Case{"nucleo_wb55rg", 0x2003'0000, 0x1'0000}}) {
    CAPTURE(c.board);
    TestBoard board(c.board);
    const std::vector<uint32_t> its = {c.first, c.first + c.size - 4};
    const auto mark = [&] {
      for (const uint32_t address : its) board.write(address, kMarker);
      board.write(0x2000'0000, kMarker);
    };
    const auto pull_reset = [&] {
      board.system().hold_in_reset(true);
      board.system().hold_in_reset(false);
      board.run_us(1);
    };
    unlock(board);
    load_options(board, board.read("flash.OPTR") | 1u << 25);
    mark();
    pull_reset();
    for (const uint32_t address : its) CHECK(board.read(address) == kMarker);

    unlock(board);
    load_options(board, board.read("flash.OPTR") & ~(1u << 25));  // and the reset that this is
    for (const uint32_t address : its) CHECK(board.read(address) == 0);
    CHECK(board.read(0x2000'0000) == kMarker);
    mark();
    pull_reset();
    for (const uint32_t address : its) CHECK(board.read(address) == 0);
    CHECK(board.read(0x2000'0000) == kMarker);
    CHECK_FALSE(board.system().stopped());

    if (c.board != "nucleo_l476rg") continue;
    mark();
    board.clock({"pwr"});
    board.set("pwr.CR3", 1u << 8 | 1u << 1);  // RRS, WKUP2: PC13
    board.set("pwr.CR4", 1u << 1);
    board.write("pwr.CR1", 3);
    board.sleep_deeply();
    board.input("gpioc", 0, 0);
    board.run_us(1);
    REQUIRE(board.core().resets == 6);
    CHECK(board.read(c.first) == kMarker);
  }
  // The G0 has nothing of the kind, and bit 25 is another option (nBOOT1).
  TestBoard board("nucleo_g071rb");
  board.write(0x2000'0000, kMarker);
  unlock(board);
  load_options(board, board.read("flash.OPTR") & ~(1u << 25));
  CHECK(board.read(0x2000'0000) == kMarker);
}

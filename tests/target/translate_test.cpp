// Translated code against the interpreter: after any number of cycles, all that
// a snapshot holds has to be the same.
#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <thread>

#include "costar/target/riscv/decode.hpp"
#include "costar/target/riscv/isa.hpp"
#include "riscv_program.hpp"
#include "translate.hpp"

using namespace costar;
using namespace costar::target;
using namespace costar::target::riscv::test;
namespace fs = std::filesystem;

namespace {

using Translated = TranslatedSystem<Recorder>;

constexpr uint32_t jal(Reg rd, int32_t offset) {
  const auto imm = static_cast<uint32_t>(offset);
  return (imm >> 20 & 1) << 31 | (imm >> 1 & 0x3FF) << 21 | (imm >> 11 & 1) << 20 | (imm >> 12 & 0xFF) << 12 |
         uint32_t{rd} << 7 | 0x6F;
}
constexpr uint32_t kReturn = jalr(zero, ra);
constexpr uint32_t blt(Reg a, Reg b, int32_t offset) { return b_type(4, a, b, offset); }

constexpr uint32_t kMain = 0x8000'0200, kSum = 0x8000'0300, kFib = 0x8000'0400;

// Sums an array it fills, calls a recursive function, and does it all again.
// `faults`: raises some exceptions on the way, which a handler has to skip.
Program busy_program(bool faults = false) {
  Program program;
  program({jal(zero, kMain - kCode)});
  program.at(kMain).li(sp, 0x8000'F000).li(s0, kData)({addi(s1, zero, 0)});
  const uint32_t again = program.here();
  program({addi(a0, s0, 0), addi(a1, zero, 100)});
  program({jal(ra, static_cast<int32_t>(kSum - program.here()))});
  program({sw(a0, s0, 1024), addi(a0, zero, 9)});
  program({jal(ra, static_cast<int32_t>(kFib - program.here()))});
  program({sw(a0, s0, 1028), addi(s1, s1, 1), sw(s1, s0, 1032)});
  if (faults) program({lw(a2, s0, 2), sw(a0, zero, 0), addi(a3, a2, 1), kEcall});
  program({jal(zero, static_cast<int32_t>(again - program.here()))});

  program.at(kSum)({addi(t0, a0, 0), addi(t1, a1, 0), addi(a0, zero, 0),
                    // loop: write, read back in two sizes
                    mul(t2, t1, a1), sw(t2, t0, 0), lh(a2, t0, 0), lbu(a3, t0, 1), add(a0, a0, a2), add(a0, a0, a3),
                    addi(t0, t0, 4), addi(t1, t1, -1), bne(t1, zero, -32), kReturn});

  program.at(kFib)({addi(t0, zero, 2), blt(a0, t0, 64), addi(sp, sp, -16), sw(ra, sp, 12), sw(s0, sp, 8), sw(s1, sp, 4),
                    addi(s0, a0, 0), addi(a0, a0, -1)});
  program({jal(ra, static_cast<int32_t>(kFib - program.here())), addi(s1, a0, 0), addi(a0, s0, -2)});
  program({jal(ra, static_cast<int32_t>(kFib - program.here())), add(a0, a0, s1), lw(ra, sp, 12), lw(s0, sp, 8),
           lw(s1, sp, 4), addi(sp, sp, 16), kReturn});
  return program;
}
const Functions kBusyFunctions = {kCode, kMain, kSum, kFib};

// `program` that begins with `start`, and has `handler` at kHandler.
ElfImage with_start_and_handler(const Program& program, const Program& start, const Program& handler) {
  ElfImage image = program.image();
  const std::vector<uint8_t> first = start.image().segments.front().bytes;
  REQUIRE(kCode + first.size() <= kMain);
  std::ranges::copy(first, image.segments.front().bytes.begin());
  image.segments.push_back({kHandler, handler.image().segments.front().bytes, true});
  return image;
}

}  // namespace

TEST_CASE("translate: SHA-256 is that of FIPS 180-4") {
  const auto digest = [](std::string_view text) {
    return translate::Digest().add(std::span(reinterpret_cast<const uint8_t*>(text.data()), text.size())).hex();
  };
  CHECK(digest("") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  CHECK(digest("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  CHECK(digest("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") ==
        "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
  CHECK(digest(std::string(1'000'000, 'a')) == "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
}

TEST_CASE("translate: calls, loops and memory are the same at any budget") {
  if (!can_translate()) return;
  const ElfImage image = with_functions(busy_program().image(), kBusyFunctions);
  for (const Time slice : {Time{1}, Time{7}, Time{100}, Time{50'000}}) {
    CAPTURE(slice);
    Recorder out;
    System interpreted(board(), image, out);
    Translated translated(image, board());
    check_same(interpreted, translated.system, slice, slice * 1'000);
  }
}

TEST_CASE("translate: random programs are the same at any budget") {
  if (!can_translate()) return;
  constexpr uint32_t kStreams = 0x8000'2000;
  constexpr unsigned kTranslated = 2'000, kInFunction = 80;  // instructions
  const std::string name = "rv32imafdc_zicsr_zifencei_zba_zbb_zbc_zbs_zbkb_zcb_zicond";
  ElfImage image = load_elf(COSTAR_TARGET_TEST_DATA "/riscv_random.elf");
  // Its code has no symbols: any instruction can begin a function.
  Functions functions;
  const auto& code = image.segments.front();
  for (uint32_t at = kStreams, count = 0; count < kTranslated; ++count) {
    if (count % kInFunction == 0) functions.push_back(at);
    uint32_t bits;
    std::memcpy(&bits, &code.bytes[at - code.address], 4);
    at += riscv::instruction_length(bits);
  }
  image = with_functions(std::move(image), functions);

  const BoardSpec virt = riscv::qemu_virt({.isa = name});
  constexpr Time kCycle = 8;
  for (const Time slice : {kCycle, 7 * kCycle, 100 * kCycle, Time{1'000'000'000}}) {
    CAPTURE(slice);
    Recorder out;
    System interpreted(virt, image, out);
    Translated translated(image, virt);
    // Snapshots of its 128 MiB take long: compare registers all along, and
    // everything at the end.
    while (!interpreted.stopped()) {
      const Time until = interpreted.now() + slice;
      interpreted.run(until);
      translated.system.run(until);
      REQUIRE(translated.system.core().cycles() == interpreted.core().cycles());
      REQUIRE(translated.system.core().pc() == interpreted.core().pc());
      for (size_t index = 0; index < interpreted.core().registers().size(); ++index) {
        const uint64_t expected = interpreted.core().read_register(index);
        if (translated.system.core().read_register(index) == expected) continue;
        FAIL("register ", interpreted.core().registers()[index].name, " differs at ", interpreted.now(), " ns");
      }
    }
    CHECK(translated.system.status() == interpreted.status());
    CHECK(state_of(translated.system) == state_of(interpreted));
  }
}

TEST_CASE("translate: interrupts, exceptions and device accesses come at the same instruction") {
  if (!can_translate()) return;
  // The handler sets the next timer interrupt and sends a byte; or it skips the
  // instruction that raised an exception.
  Program start;
  start.li(t0, kHandler)({csrw(kMtvec, t0)}).li(t0, kClint + 0x4000)({sw(zero, t0, 0), sw(zero, t0, 4)});
  start.li(t0, 0x80)({csrw(kMie, t0), addi(t0, zero, 8), csrrs(zero, kMstatus, t0)});
  start({jal(zero, static_cast<int32_t>(kMain - start.here()))});
  Program handler;
  handler({csrr(a4, kMcause), blt(a4, zero, 20), csrr(a4, kMepc), addi(a4, a4, 4), csrw(kMepc, a4), kMret});
  handler.li(gp, kClint + 0xC000)({lw(a4, gp, -8), addi(a4, a4, 7)}).li(gp, kClint + 0x4000)({sw(a4, gp, 0), sw(zero, gp, 4)});
  handler.li(gp, kUart)({sb(a4, gp, 0)}).li(gp, kData + 0x500)({lw(a4, gp, 0), addi(a4, a4, 1), sw(a4, gp, 0), kMret});
  const ElfImage image = with_functions(with_start_and_handler(busy_program(true), start, handler),
                                        {kCode, kMain, kSum, kFib, kHandler});
  BoardSpec spec = board();
  for (const Time slice : {Time{1}, Time{7}, Time{100}, Time{20'000}}) {
    CAPTURE(slice);
    Recorder out;
    System interpreted(spec, image, out);
    Translated translated(image, spec);
    check_same(interpreted, translated.system, slice, slice * 1'500);
    CHECK(translated.out.events == out.events);
    if (slice == 20'000) CHECK(out.events.size() > 100);
  }
}

TEST_CASE("translate: breakpoints, watchpoints and observers see every instruction") {
  if (!can_translate()) return;
  const ElfImage image = with_functions(busy_program().image(), kBusyFunctions);
  Recorder out;
  System interpreted(board(), image, out);
  Translated translated(image, board());
  const std::vector<System*> both = {&interpreted, &translated.system};
  const auto run_both = [&](Time end) {
    for (int stops = 0; interpreted.now() < end; ++stops) {
      REQUIRE(stops < 10'000);
      const System::Stop stop = interpreted.run(end);
      REQUIRE(translated.system.run(end) == stop);
      REQUIRE(translated.system.core().at_breakpoint() == interpreted.core().at_breakpoint());
      REQUIRE(translated.system.core().watch_hit() == interpreted.core().watch_hit());
      REQUIRE(translated.system.core().cycles() == interpreted.core().cycles());
      REQUIRE(translated.system.core().pc() == interpreted.core().pc());
    }
    REQUIRE(state_of(translated.system) == state_of(interpreted));
  };
  run_both(10'000);
  for (System* system : both) system->core().set_breakpoint(kSum + 20, true);
  run_both(40'000);
  for (System* system : both) system->core().set_breakpoint(kSum + 20, false);
  run_both(50'000);
  for (System* system : both) REQUIRE(system->core().set_watchpoint(kData + 40, 4, Core::Watch::Write, true));
  run_both(80'000);
  for (System* system : both) REQUIRE(system->core().set_watchpoint(kData + 40, 4, Core::Watch::Write, false));
  run_both(90'000);

  struct Observer final : InstructionObserver {
    void executed(uint32_t pc, uint32_t next) override { all.push_back(uint64_t{pc} << 32 | next); }
    std::vector<uint64_t> all;
  } first, second;
  REQUIRE(interpreted.core().observe(&first));
  REQUIRE(translated.system.core().observe(&second));
  run_both(95'000);
  CHECK(first.all.size() == 5'000);
  CHECK(first.all == second.all);
  for (System* system : both) system->core().observe(nullptr);
  run_both(150'000);
}

TEST_CASE("translate: a snapshot of either goes on in the other") {
  if (!can_translate()) return;
  const ElfImage image = with_functions(busy_program().image(), kBusyFunctions);
  Recorder out;
  System interpreted(board(), image, out), reference(board(), image, out);
  Translated translated(image, board());
  reference.run(77'777);
  translated.system.run(33'333);
  interpreted.restore(translated.system.save());
  interpreted.run(55'555);
  translated.system.restore(interpreted.save());
  translated.system.run(77'777);
  CHECK(state_of(translated.system) == state_of(reference));
}

TEST_CASE("translate: changed code runs as it is now") {
  if (!can_translate()) return;
  // kSum adds 1 to s1; the program makes that 2, 3, ... in the function itself
  // and calls it again.
  Program program;
  program.li(sp, 0x8000'F000).li(s0, kSum)({addi(s1, zero, 0), lw(s2, s0, 4)}).li(s3, 1u << 20);
  const uint32_t again = program.here();
  program({jal(ra, static_cast<int32_t>(kSum - program.here())), jal(ra, static_cast<int32_t>(kSum - program.here() - 4)),
           add(s2, s2, s3), sw(s2, s0, 4), kFenceI});
  program({jal(zero, static_cast<int32_t>(again - program.here()))});
  program.at(kSum)({addi(a0, zero, 1), addi(s1, s1, 1), kReturn});
  const ElfImage image = with_functions(program.image(), {kCode, kSum});
  for (const Time slice : {Time{1}, Time{7}, Time{100}, Time{10'000}}) {
    CAPTURE(slice);
    Recorder out;
    System interpreted(board(), image, out);
    Translated translated(image, board());
    check_same(interpreted, translated.system, slice, slice * 1'000);
  }

  // From outside, too: a debugger or DMA.
  Recorder out;
  System interpreted(board(), with_functions(busy_program().image(), kBusyFunctions), out);
  Translated translated(interpreted.firmware(), board());
  for (System* system : {&interpreted, &translated.system}) {
    system->run(5'000);
    const uint32_t other = add(a0, a0, a0);
    std::vector<uint8_t> bytes(4);
    std::memcpy(bytes.data(), &other, 4);
    REQUIRE(system->bus().load(kSum + 28, bytes));
    system->run(90'000);
  }
  CHECK(state_of(translated.system) == state_of(interpreted));
}

TEST_CASE("translate: recursion deeper than the host's stack allows") {
  if (!can_translate()) return;
  Program program;
  program.li(sp, 0x8000'F000).li(a0, 8'000)({addi(a1, zero, 0)});
  program({jal(ra, static_cast<int32_t>(kSum - program.here())), kSelf});
  program.at(kSum)({beq(a0, zero, 32), addi(sp, sp, -4), sw(ra, sp, 0), addi(a0, a0, -1), jal(ra, -16),
                    addi(a1, a1, 1), lw(ra, sp, 0), addi(sp, sp, 4), kReturn});
  const ElfImage image = with_functions(program.image(), {kCode, kSum});
  Recorder out;
  System interpreted(board(), image, out);
  Translated translated(image, board());
  check_same(interpreted, translated.system, 30'000, 90'000);
  CHECK(interpreted.core().read_register(a1) == 8'000);
}

TEST_CASE("translate: the PMP and user mode hold for translated code") {
  if (!can_translate()) return;
  // Locked regions: no stores to the data's second KiB; and in one case, no
  // fetches from kFib, a call of which the handler ends at once.
  Program handler;
  handler({csrr(a4, kMcause), addi(a5, zero, 1), beq(a4, a5, 20), csrr(a4, kMepc), addi(a4, a4, 4), csrw(kMepc, a4), kMret,
           csrw(kMepc, ra), kMret});
  bool with_code = false;
  SUBCASE("data") {}
  SUBCASE("data and code") { with_code = true; }
  Program start;
  start.li(t0, kHandler)({csrw(kMtvec, t0)});
  start.li(t0, (kData + 1024) >> 2 | 0x7F)({csrw(kPmpaddr0, t0)}).li(t0, kFib >> 2 | 0xF)({csrw(kPmpaddr0 + 1, t0)});
  start.li(t0, with_code ? 0x9999 : 0x99)({csrw(kPmpcfg0, t0)});
  start({jal(zero, static_cast<int32_t>(kMain - start.here()))});
  const ElfImage image = with_functions(with_start_and_handler(busy_program(), start, handler),
                                        {kCode, kMain, kSum, kFib, kHandler});
  for (const Time slice : {Time{1}, Time{7}, Time{100}, Time{20'000}}) {
    CAPTURE(slice);
    Recorder out;
    System interpreted(board(), image, out);
    Translated translated(image, board());
    check_same(interpreted, translated.system, slice, slice * 1'000);
    if (slice == 20'000) CHECK(interpreted.bus().peek(kData + 1028, 4) == 0u);
  }
}

// ── The cache ─────────────────────────────────────────────────────────

TEST_CASE("translate: what doesn't work is said, and the interpreter runs") {
  const ElfImage image = with_functions(busy_program().image(), kBusyFunctions);
  Recorder out;
  {
    const Setting none("COSTAR_CXX", "no-such-compiler"), empty("COSTAR_CACHE_DIR", kCache + "/never");
    System system(board(), image, out);
    const auto translation = translation_of(system);
    CHECK(translation->failure().find("no C++ compiler") != std::string::npos);
    CHECK(translation->poll(0) == nullptr);
    CHECK_FALSE(translation->pending());
    system.use(translation);
    system.run(1'000);
    CHECK(system.core().cycles() == 1'000);
  }
  System stripped(board(), busy_program().image(), out);
  CHECK(translation_of(stripped)->failure().find("no symbols") != std::string::npos);
  CHECK(translation_of(stripped, translate::Mode::Off) == nullptr);
#ifndef _WIN32
  if (!can_translate()) return;
  const fs::path open_to_all = kCache + "/open";
  fs::create_directories(open_to_all);
  fs::permissions(open_to_all, fs::perms::all);
  const Setting cache("COSTAR_CACHE_DIR", open_to_all.string());
  System system(board(), image, out);
  CHECK(translation_of(system)->failure().find("only you can write") != std::string::npos);
#endif
}

TEST_CASE("translate: a resumed build may have different functions in the same file") {
  if (!can_translate()) return;
  const fs::path directory = kCache + "/resume";
  fs::remove_all(directory);
  const auto compiler = translate::Compiler::find();
  const std::atomic<bool> stop = false;
  const std::string first = "int first() { return 1; }";
  const std::string second = "int second() { return 2; }";
  REQUIRE(compiler->compile({first}, directory, 1, stop).has_value());
  // A stale object for file 0 would give the linker two definitions of first.
  CHECK(compiler->compile({second, first}, directory, 1, stop).has_value());
  fs::remove_all(directory);
}

TEST_CASE("translate: the cache gives back only what was put there") {
  if (!can_translate()) return;
  const fs::path directory = kCache + "/small";
  fs::remove_all(directory);
  const Setting cache("COSTAR_CACHE_DIR", directory.string());
  const ElfImage image = with_functions(busy_program().image(), {kCode, kSum});
  Recorder out;
  System system(board(), image, out);
  // Whether it was compiled just now.
  const auto made = [&] {
    const auto translation = translation_of(system);
    REQUIRE(translation->failure() == "");
    REQUIRE(translation->poll(0) != nullptr);
    return translation->instructions() != 0;
  };
  const auto entry = [&] {
    std::vector<fs::path> found;
    for (const auto& file : fs::directory_iterator(directory)) {
      if (!file.path().has_extension()) found.push_back(file.path());
    }
    REQUIRE(found.size() == 1);
    return found.front();
  };
  CHECK(made());
  CHECK_FALSE(made());
#ifndef _WIN32
  CHECK((fs::status(directory).permissions() & fs::perms::all) == fs::perms::owner_all);
  CHECK((fs::status(entry()).permissions() & fs::perms::all) == fs::perms::owner_all);
#endif

  // Damaged, cut off, or of another key.
  const auto change = [&](const char* name, const auto& edit) {
    std::ifstream in(entry() / name, std::ios::binary);
    std::string text{std::istreambuf_iterator<char>(in), {}};
    in.close();
    edit(text);
    std::ofstream(entry() / name, std::ios::binary) << text;
  };
  change("library.so", [](std::string& text) { text[text.size() / 2] ^= 1; });
  CHECK(made());
  change("library.so", [](std::string& text) { text.resize(text.size() - 100); });
  CHECK(made());
  change("manifest", [](std::string& text) { text[text.find("key ") + 40] ^= 1; });
  CHECK(made());
  CHECK_FALSE(made());

  // Without a compiler, what another one made will do.
  {
    const Setting none("COSTAR_CXX", "no-such-compiler");
    CHECK_FALSE(made());
  }
  // It is what was not used for longest, once there is no room for another.
  const Setting size("COSTAR_CACHE_SIZE", "0");
  Program other = busy_program();
  other({kNop});
  System second(board(), with_functions(other.image(), {kCode}), out);
  CHECK(translation_of(second)->failure() == "");
  CHECK(std::ranges::count_if(fs::directory_iterator(directory), [](const auto& file) { return !file.path().has_extension(); }) == 1);
}

TEST_CASE("translate: a machine changes over to translated code while it runs") {
  if (!can_translate()) return;
  const ElfImage image = with_functions(busy_program().image(), kBusyFunctions);
  Recorder out;
  System interpreted(board(), image, out), changing(board(), image, out);
  // Not in the cache, so that it starts in the interpreter.
  const Setting cache("COSTAR_CACHE_DIR", kCache + "/background");
  fs::remove_all(kCache + "/background");
  const auto translation = translation_of(changing, translate::Mode::Auto);
  CHECK(translation->poll(0) == nullptr);
  changing.use(translation);
  // First what it was seen in, then everything, each while it goes on.
  const auto run_both = [&](Time end) {
    changing.run(end), interpreted.run(end);
    CHECK(state_of(changing) == state_of(interpreted));
  };
  const auto wait_for = [&](unsigned made) {
    for (int tries = 0; translation->made() < made && translation->failure().empty() && tries < 60'000; ++tries) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    CHECK(translation->failure() == "");
    REQUIRE(translation->made() == made);
    return translation->poll(0)->table->function_count;
  };
  run_both(25'000'000);
  const uint32_t hottest = wait_for(1);
  run_both(50'000'000);
  CHECK(changing.core().cycles() == 50'000'000);
  run_both(110'000'000);
  CHECK(wait_for(2) >= hottest);
  run_both(120'000'000);

  // The next machine begins with everything, or with as much as there is.
  CHECK_FALSE(translation->pending());
  System next(board(), image, out);
  CHECK(translation_of(next, translate::Mode::Auto) == translation);
}

TEST_CASE("translate: only the functions that a program was seen in, if it says where") {
  const ElfImage image = with_functions(busy_program().image(), kBusyFunctions);
  Recorder out;
  System system(board(), image, out);
  const auto frontend = system.core().translator();
  const auto functions = [&](std::vector<uint32_t> seen_at, uint32_t most_bytes = 100'000) {
    return translate::translate(image, *frontend, "key", {.seen_at = std::move(seen_at), .most_bytes = most_bytes}).functions;
  };
  const uint32_t one = kBusyFunctions.at(0), other = kBusyFunctions.at(1);
  CHECK(functions({}) == kBusyFunctions.size());
  CHECK(functions({one, one + 4}) == 1);
  CHECK(functions({one, other, other + 4}) == 2);
  CHECK(functions({one, other, other + 4}, 1) == 1);  // there is always room for the hottest
  CHECK(functions({0}) == 0);
  std::vector<uint32_t> mostly_one(100, one);
  mostly_one.push_back(other);
  CHECK(functions(mostly_one) == 1);
}

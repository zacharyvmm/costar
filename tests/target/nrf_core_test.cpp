// nRF52: clocks, events, PPI, timers, GPIO, flash and the small peripherals.
#include <doctest/doctest.h>

#include <algorithm>

#include "costar/target/nrf/crypto.hpp"
#include "nrf_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint32_t kRam = NrfBoard::kRam;

nrf::Block block(std::string_view text) {
  nrf::Block result;
  std::ranges::copy(from_hex(text), result.begin());
  return result;
}

}  // namespace

// ── CLOCK and RTC ─────────────────────────────────────────────────────

TEST_CASE("nrf clock: the crystals take their time to start") {
  NrfBoard board;
  board.task("clock.TASKS_HFCLKSTART");
  CHECK_FALSE(board.happened("clock.EVENTS_HFCLKSTARTED"));
  board.run_us(361);
  CHECK(board.happened("clock.EVENTS_HFCLKSTARTED"));
  CHECK(board.read("clock.HFCLKSTAT") == 0x1'0001);

  board.write("clock.INTENSET", 2);
  board.write("clock.LFCLKSRC", 1);
  board.task("clock.TASKS_LFCLKSTART");
  board.run_ms(249);
  CHECK_FALSE(board.irq(0));
  board.run_ms(2);
  CHECK(board.irq(0));
  board.write("clock.EVENTS_LFCLKSTARTED", 0);
  CHECK_FALSE(board.irq(0));
  CHECK(board.read("clock.LFCLKSTAT") == 0x1'0001);
}

TEST_CASE("nrf rtc: compare events at whole ticks of 32768 Hz") {
  NrfBoard board;
  board.task("clock.TASKS_LFCLKSTART");
  board.run_ms(1);
  board.write("rtc1.CC[0]", 100);
  board.write("rtc1.INTENSET", 1u << 16);
  board.task("rtc1.TASKS_START");
  const Time start = board.now();
  while (!board.irq(17)) board.run_us(1);
  CHECK(board.now() - start == doctest::Approx(100e9 / 32768).epsilon(0.02));
  CHECK(board.read("rtc1.COUNTER") == 100);
  board.task("rtc1.TASKS_CLEAR");
  CHECK(board.read("rtc1.COUNTER") == 0);
  board.run_ms(1000);
  CHECK(board.read("rtc1.COUNTER") == doctest::Approx(32768).epsilon(0.0001));
}

TEST_CASE("nrf rtc: events are asked for and given up while it counts") {
  NrfBoard board;
  constexpr uint32_t kCompare0 = 1u << 16, kCompare1 = 1u << 17, kTick = 1;
  board.task("clock.TASKS_LFCLKSTART");
  board.run_ms(1);
  board.task("rtc1.TASKS_START");
  board.write("rtc1.CC[0]", 100);
  board.write("rtc1.CC[1]", 200);
  board.run_ms(1);
  board.write("rtc1.INTENSET", kCompare0);
  board.write("rtc1.EVTENSET", kCompare1);
  board.run_ms(3);  // 131 ticks
  CHECK(board.happened("rtc1.EVENTS_COMPARE[0]"));
  CHECK_FALSE(board.happened("rtc1.EVENTS_COMPARE[1]"));
  board.write("rtc1.EVTENCLR", kCompare1);
  board.run_ms(3);
  CHECK_FALSE(board.happened("rtc1.EVENTS_COMPARE[1]"));
  board.write("rtc1.CC[1]", 300);  // before anybody asks
  board.write("rtc1.INTENSET", kCompare1);
  board.run_ms(3);
  CHECK(board.happened("rtc1.EVENTS_COMPARE[1]"));
  board.write("rtc1.INTENSET", kTick);
  board.run_us(31);
  CHECK(board.happened("rtc1.EVENTS_TICK"));
  board.write("rtc1.INTENCLR", kTick);
  board.write("rtc1.EVENTS_TICK", 0);
  board.run_ms(1);
  CHECK_FALSE(board.happened("rtc1.EVENTS_TICK"));

  // The same after going back to when it was asked for.
  board.write("rtc1.CC[0]", 500);
  board.write("rtc1.EVENTS_COMPARE[0]", 0);
  const std::vector<uint8_t> before = board.system().save();
  board.write("rtc1.INTENCLR", kCompare0);
  board.system().restore(before);
  board.write("rtc1.INTENCLR", kCompare0);
  board.run_ms(10);
  CHECK(board.read("rtc1.COUNTER") > 500);
  CHECK_FALSE(board.happened("rtc1.EVENTS_COMPARE[0]"));
}

TEST_CASE("nrf rtc: COUNTER says exactly how long it stays") {
  NrfBoard board;
  board.task("clock.TASKS_LFCLKSTART");
  board.run_ms(1);
  board.write("rtc1.PRESCALER", 2);
  board.task("rtc1.TASKS_START");
  Peripheral& rtc = *board.system().find("rtc1");
  constexpr uint32_t kCounter = 0x504;
  for (uint32_t count = 0; count < 20; ++count) {
    const std::optional<Steady> found = rtc.steady(kCounter, 4);
    REQUIRE(found);
    CHECK(found->value == count);
    REQUIRE(found->until > board.now());
    REQUIRE(found->until <= board.now() + 92'000);  // three ticks
    board.system().run(found->until - 100);
    CHECK(board.read("rtc1.COUNTER") == count);
    board.system().run(found->until + 100);
  }
}

// ── TIMER and PPI ─────────────────────────────────────────────────────

TEST_CASE("nrf timer: compares, shortcuts and captures") {
  NrfBoard board;
  board.write("timer0.PRESCALER", 4);  // 1 MHz
  board.write("timer0.BITMODE", 3);
  board.write("timer0.CC[0]", 250);
  board.write("timer0.SHORTS", 1);  // COMPARE0 clears
  board.write("timer0.INTENSET", 1u << 16);
  board.task("timer0.TASKS_START");
  board.run_us(249);
  CHECK_FALSE(board.irq(8));
  board.run_us(2);
  CHECK(board.irq(8));
  board.write("timer0.EVENTS_COMPARE[0]", 0);
  board.run_us(248);  // to 499 us; the second one comes at 500
  CHECK_FALSE(board.irq(8));
  board.task("timer0.TASKS_CAPTURE[1]");
  CHECK(board.read("timer0.CC[1]") == 249);

  // STOP holds the count, and SHUTDOWN forgets it.
  const auto count_after = [&](const char* task) {
    board.task(task);
    board.task("timer0.TASKS_START");
    board.run_us(10);
    board.task("timer0.TASKS_CAPTURE[1]");
    return board.read("timer0.CC[1]");
  };
  board.write("timer0.CC[0]", 1000);
  CHECK(count_after("timer0.TASKS_STOP") >= 258);
  CHECK(count_after("timer0.TASKS_SHUTDOWN") <= 11);
}

TEST_CASE("nrf timer and rtc: what PPI does to them in the cycle of a compare doesn't lose it") {
  NrfBoard board;
  // timer0, which comes first, captures timer1 when both compare.
  board.write("ppi.CH.EEP[0]", board.address("timer0.EVENTS_COMPARE[0]"));
  board.write("ppi.CH.TEP[0]", board.address("timer1.TASKS_CAPTURE[1]"));
  board.write("ppi.CH.EEP[1]", board.address("egu0.EVENTS_TRIGGERED[0]"));
  board.write("ppi.CH.TEP[1]", board.address("timer0.TASKS_START"));
  board.write("ppi.FORK.TEP[1]", board.address("timer1.TASKS_START"));
  board.write("ppi.CHENSET", 3);
  for (const std::string timer : {"timer0", "timer1"}) {
    board.write(timer + ".PRESCALER", 0);
    board.write(timer + ".CC[0]", 160);
  }
  board.task("egu0.TASKS_TRIGGER[0]");
  board.run_us(11);
  CHECK(board.read("timer1.CC[1]") == 160);
  CHECK(board.happened("timer1.EVENTS_COMPARE[0]"));
}

TEST_CASE("nrf ppi: an event starts tasks elsewhere, also in counter mode") {
  NrfBoard board;
  const uint32_t compare = board.address("timer0.EVENTS_COMPARE[0]");
  board.write("ppi.CH.EEP[3]", compare);
  board.write("ppi.CH.TEP[3]", board.address("timer1.TASKS_COUNT"));
  board.write("ppi.FORK.TEP[3]", board.address("egu0.TASKS_TRIGGER[5]"));
  board.write("ppi.CHENSET", 1u << 3);
  board.write("egu0.INTENSET", 1u << 5);
  board.write("timer1.MODE", 1);
  board.task("timer1.TASKS_START");
  board.write("timer0.CC[0]", 160);  // 10 us at 16 MHz
  board.write("timer0.PRESCALER", 0);
  board.write("timer0.SHORTS", 1);
  board.task("timer0.TASKS_START");
  board.run_us(105);
  CHECK(board.irq(20));
  board.task("timer1.TASKS_CAPTURE[0]");
  CHECK(board.read("timer1.CC[0]") == 10);
  // A group switches channels by tasks.
  board.write("ppi.CHG[0]", 1u << 3);
  board.task("ppi.TASKS_CHG.DIS[0]");
  CHECK((board.read("ppi.CHEN") & 1u << 3) == 0);
}

// ── GPIO and GPIOTE ───────────────────────────────────────────────────

TEST_CASE("nrf gpio: outputs, inputs, pulls and the second port") {
  NrfBoard board;
  board.write("gpio0.DIRSET", 1u << 13);
  board.write("gpio0.OUTSET", 1u << 13);
  CHECK(board.output("gpio0", 1) == 1u << 13);
  board.write("gpio0.OUTCLR", 1u << 13);
  CHECK(board.output("gpio0", 1) == 0);
  board.write("gpio0.PIN_CNF[11]", 3u << 2);  // input, pulled up
  CHECK((board.read("gpio0.IN") & 1u << 11) != 0);
  board.input("gpio0", 16 + 11, 0);
  CHECK((board.read("gpio0.IN") & 1u << 11) == 0);
  board.write("gpio1.DIRSET", 1u << 2);
  board.write(0x5000'0808, 1u << 2);  // P1.OUTSET
  CHECK(board.output("gpio1", 1) == 1u << 2);
}

TEST_CASE("nrf gpiote: edges, tasks and PORT") {
  NrfBoard board;
  board.write("gpio0.PIN_CNF[11]", 3u << 2);
  board.write("gpiote.CONFIG[0]", 1 | 11u << 8 | 2u << 16);  // event on falling edges
  board.write("gpiote.INTENSET", 1);
  board.input("gpio0", 16 + 11, 0);
  CHECK(board.irq(6));
  board.write("gpiote.EVENTS_IN[0]", 0);
  board.input("gpio0", 16 + 11, 1);
  CHECK_FALSE(board.irq(6));

  board.write("gpiote.CONFIG[1]", 3 | 14u << 8 | 3u << 16);  // a task that toggles
  board.task("gpiote.TASKS_OUT[1]");
  CHECK((board.output("gpio0", 1) & 1u << 14) != 0);
  board.task("gpiote.TASKS_OUT[1]");
  CHECK((board.output("gpio0", 1) & 1u << 14) == 0);

  board.write("gpiote.INTENSET", 1u << 31);
  board.write("gpio0.PIN_CNF[12]", 3u << 2 | 3u << 16);  // sense low
  CHECK_FALSE(board.irq(6));
  board.input("gpio0", 16 + 12, 0);
  CHECK(board.irq(6));
}

// ── Flash ─────────────────────────────────────────────────────────────

TEST_CASE("nrf nvmc: programs words, erases pages, and needs CONFIG") {
  NrfBoard board;
  constexpr uint32_t kPage = 0x8'0000;
  board.write(kPage, 0x1234'5678);
  CHECK(board.read(kPage) == ~0u);
  CHECK(board.warnings("CONFIG.WEN") == 1);
  board.write("nvmc.CONFIG", 1);
  board.write(kPage, 0x1234'5678);
  CHECK(board.read("nvmc.READY") == 0);
  board.run_us(42);
  CHECK(board.read("nvmc.READY") == 1);
  CHECK(board.read(kPage) == 0x1234'5678);
  board.write(kPage, 0xFF00'FF00);
  CHECK(board.read(kPage) == 0x1200'5600);  // bits only go to 0
  board.write("nvmc.CONFIG", 2);
  board.write("nvmc.ERASEPAGE", kPage);
  CHECK(board.read(kPage) == ~0u);
  board.run_ms(84);
  CHECK(board.read("nvmc.READY") == 0);
  board.run_ms(2);
  CHECK(board.read("nvmc.READY") == 1);
}

TEST_CASE("nrf nvmc: a page is erased in parts, and ACL protects one") {
  NrfBoard board;
  constexpr uint32_t kPage = 0x8'0000;
  board.write("nvmc.CONFIG", 1);
  board.write(kPage, 0);
  board.run_ms(1);
  board.write("nvmc.CONFIG", 2);
  board.write("nvmc.ERASEPAGEPARTIALCFG", 30);
  for (int part = 0; part < 2; ++part) {
    board.write("nvmc.ERASEPAGEPARTIAL", kPage);
    board.run_ms(31);
    CHECK(board.read(kPage) == 0);
  }
  board.write("nvmc.ERASEPAGEPARTIAL", kPage);
  CHECK(board.read(kPage) == ~0u);
  board.run_ms(31);

  board.write("nvmc.ACL.ADDR[0]", kPage);
  board.write("nvmc.ACL.SIZE[0]", 4096);
  board.write("nvmc.ACL.PERM[0]", 2);
  board.write("nvmc.CONFIG", 1);
  board.write(kPage + 4, 0);
  CHECK(board.read(kPage + 4) == ~0u);
  CHECK(board.warnings("ACL") == 1);
}

// ── Small ones ────────────────────────────────────────────────────────

TEST_CASE("nrf rng and ficr: machines of one board differ, runs don't") {
  const auto identity = [](uint64_t serial) {
    NrfBoard board([&](BoardSpec& b) { b.serial = serial; });
    std::vector<uint32_t> all{board.read(0x1000'00A4), board.read(0x1000'0060)};
    board.task("rng.TASKS_START");
    for (int i = 0; i < 4; ++i) {
      board.wait("rng.EVENTS_VALRDY", 1, 1);
      all.push_back(board.read("rng.VALUE"));
      board.write("rng.EVENTS_VALRDY", 0);
    }
    return all;
  };
  CHECK(identity(0) == identity(0));
  CHECK(identity(0) != identity(1));
  NrfBoard board;
  CHECK(board.read(0x1000'0100) == 0x52840);
}

TEST_CASE("nrf ficr: a board may choose just the Bluetooth address") {
  const auto with_address = [](int64_t address) {
    return [address](BoardSpec& b) { part_of(b, "ficr").params["device_address"] = address; };
  };
  NrfBoard board(with_address(0xC000'AABB'CCDD));
  CHECK(board.read(0x1000'00A4) == 0xAABB'CCDD);
  CHECK(board.read(0x1000'00A8) == 0xC000);
  CHECK(board.read(0x1000'0060) == NrfBoard().read(0x1000'0060));
  CHECK_THROWS_AS(NrfBoard{with_address(-1)}, std::invalid_argument);
  CHECK_THROWS_AS(NrfBoard{with_address(1LL << 48)}, std::invalid_argument);
}

TEST_CASE("nrf temp: quarters of a degree") {
  NrfBoard board;
  board.input("temp", 0, static_cast<uint32_t>(-10'250));
  board.task("temp.TASKS_START");
  board.run_us(37);
  CHECK(board.happened("temp.EVENTS_DATARDY"));
  CHECK(static_cast<int32_t>(board.read("temp.TEMP")) == -41);
}

TEST_CASE("nrf wdt: resets the chip unless every channel asks") {
  NrfBoard board;
  board.write("wdt.CRV", 32'767);  // 1 s
  board.write("wdt.RREN", 3);
  board.task("wdt.TASKS_START");
  board.write("gpio0.OUT", 1);
  for (int i = 0; i < 3; ++i) {
    board.run_ms(900);
    board.write("wdt.RR[0]", 0x6E52'4635);
    board.write("wdt.RR[1]", 0x6E52'4635);
  }
  CHECK(board.read("gpio0.OUT") == 1);
  board.write("clock.RESETREAS", ~0u);
  board.run_ms(900);
  board.write("wdt.RR[0]", 0x6E52'4635);
  board.run_ms(101);
  CHECK(board.read("gpio0.OUT") == 0);
  CHECK(board.read("clock.RESETREAS") == 2);
  CHECK(board.read("wdt.RUNSTATUS") == 0);
}

TEST_CASE("nrf: what isn't modelled stops the machine, and registers that don't exist warn") {
  NrfBoard board;
  board.read(0x4000'8FF0);
  CHECK(board.warnings("no register") == 1);
  board.write(0x4000'5500, 1);
  CHECK(board.unsupported("doesn't model NFC"));
}

// ── Cryptography ──────────────────────────────────────────────────────

TEST_CASE("nrf aes: FIPS 197's example") {
  const nrf::Aes aes(block("000102030405060708090a0b0c0d0e0f"));
  CHECK(aes.encrypt(block("00112233445566778899aabbccddeeff")) == block("69c4e0d86a7b0430d8cdb78070b4c55a"));
}

TEST_CASE("nrf ccm: the sample data of the Bluetooth specification") {
  // Core, vol. 6 part C, 1: LL_START_ENC_RSP from the central, then from the
  // peripheral.
  const nrf::Aes session(block("99AD1B5226A37E3E058E3B8E27C2C666"));
  nrf::Nonce from_central{0, 0, 0, 0, 0x80, 0x24, 0xAB, 0xDC, 0xBA, 0xBE, 0xBA, 0xAF, 0xDE};
  CHECK(nrf::ccm_encrypt(session, from_central, 0x0F, from_hex("06")) == from_hex("9FCDA7F448"));
  nrf::Nonce from_peripheral = from_central;
  from_peripheral[4] = 0;
  CHECK(nrf::ccm_encrypt(session, from_peripheral, 0x07, from_hex("06")) == from_hex("A34C13A415"));
  const auto [clear, authentic] = nrf::ccm_decrypt(session, from_central, 0x0F, from_hex("9FCDA7F448"));
  CHECK(clear == from_hex("06"));
  CHECK(authentic);
  CHECK_FALSE(nrf::ccm_decrypt(session, from_central, 0x0F, from_hex("9FCDA7F449")).authentic);
}

TEST_CASE("nrf ecb and ccm: through their registers") {
  NrfBoard board;
  board.store(kRam, from_hex("000102030405060708090a0b0c0d0e0f00112233445566778899aabbccddeeff"));
  board.write("ecb.ECBDATAPTR", kRam);
  board.task("ecb.TASKS_STARTECB");
  board.wait("ecb.EVENTS_ENDECB", 1, 1);
  CHECK(board.load(kRam + 32, 16) == from_hex("69c4e0d86a7b0430d8cdb78070b4c55a"));

  constexpr uint32_t kConfig = kRam + 0x100, kIn = kRam + 0x200, kOut = kRam + 0x300;
  board.store(kConfig, from_hex("99AD1B5226A37E3E058E3B8E27C2C666 0000000000000000 01 24ABDCBABEBAAFDE"));
  board.store(kIn, from_hex("0F010006"));
  board.write("ccm.ENABLE", 2);
  board.write("ccm.MODE", 0);
  board.write("ccm.CNFPTR", kConfig);
  board.write("ccm.INPTR", kIn);
  board.write("ccm.OUTPTR", kOut);
  board.write("ccm.SHORTS", 1);
  board.task("ccm.TASKS_KSGEN");
  board.wait("ccm.EVENTS_ENDCRYPT", 1, 1);
  CHECK(board.load(kOut, 8) == from_hex("0F05009FCDA7F448"));
}

TEST_CASE("nrf aar: resolves a private address with the right key") {
  // Core, vol. 3 part H, D.7: ah(ec0234a357c8ad05341010a60a397d9b, 708194) = 0dfbaa.
  NrfBoard board;
  board.store(kRam, from_hex("00112233445566778899aabbccddeeff ec0234a357c8ad05341010a60a397d9b"));
  board.store(kRam + 0x100, from_hex("000000 aafb0d 948170"));
  board.write("ccm.ENABLE", 3);
  board.write("ccm.MODE", 2);  // NIRK
  board.write("ccm.CNFPTR", kRam);
  board.write("ccm.OUTPTR", kRam + 0x100);
  board.task("ccm.TASKS_KSGEN");
  board.run_us(13);
  CHECK(board.happened("ccm.EVENTS_ENDCRYPT"));  // RESOLVED
  CHECK(board.read("ccm.STATUS") == 1);
}

// The nRF52840's RADIO, alone and between boards that share the air.
#include <doctest/doctest.h>

#include <initializer_list>
#include <list>
#include <memory>

#include "costar/radio.hpp"
#include "costar/wires.hpp"
#include "costar_radio.h"
#include "nrf_board.hpp"

namespace costar::target {
namespace {

// SHORTS.
constexpr uint32_t kReadyStart = 1u << 0, kEndDisable = 1u << 1, kDisabledTxen = 1u << 2, kDisabledRxen = 1u << 3,
                   kAddressRssistart = 1u << 4, kAddressBcstart = 1u << 6;
constexpr uint32_t kTx = NrfBoard::kRam, kRx = NrfBoard::kRam + 0x400;
constexpr uint32_t kBle1M = 3, kBle2M = 4, kCodedS8 = 5, kCodedS2 = 6, kIeee802154 = 15;

// Boards within reach of each other.
struct Air {
  explicit Air(size_t count, const RadioMedium& medium = {}) {
    for (size_t n = 0; n < count; ++n) {
      boards.push_back(std::make_unique<NrfBoard>());
      wire.endpoints.push_back({static_cast<uint32_t>(n), "radio"});
      boards.back()->task("clock.TASKS_HFCLKSTART");
    }
    wire.latency = microseconds(16);
    wire.radio = medium;
    run_us(400);
  }
  NrfBoard& operator[](size_t n) { return *boards[n]; }

  void run_us(Time time) {
    for (const Time end = now + time * 1'000; now < end;) {
      now += 500;
      for (size_t n = 0; n < boards.size(); ++n) {
        boards[n]->run_until(now);
        std::vector<TestBoard::Sent>& sent = boards[n]->sent("radio");
        for (; taken[n] < sent.size(); ++taken[n]) {
          const auto& [at, frame] = sent[taken[n]];
          for (Delivery& d : wire.transmit(wire.endpoints[n], frame, at).value_or(std::vector<Delivery>{})) on_the_way.push_back(d);
        }
      }
      for (auto d = on_the_way.begin(); d != on_the_way.end();) {
        if (d->at > now) {
          ++d;
          continue;
        }
        boards[d->to.machine]->receive("radio", d->frame);
        d = on_the_way.erase(d);
      }
    }
  }

  Wire wire;
  std::vector<std::unique_ptr<NrfBoard>> boards;
  std::map<size_t, size_t> taken;
  std::list<Delivery> on_the_way;
  Time now = 0;
};

// As a Bluetooth LE controller sets it up: advertising channel 37.
void set_up_ble(NrfBoard& board, uint32_t mode = kBle1M) {
  const bool coded = mode == kCodedS8 || mode == kCodedS2;
  const uint32_t coding = coded ? 2u << 22 | 3u << 29 : 0;
  const uint32_t preamble = coded ? 3 : mode == kBle2M ? 1 : 0;
  board.write("radio.MODE", mode);
  board.write("radio.PCNF0", 8 | 1u << 8 | coding | preamble << 24);
  board.write("radio.PCNF1", 255 | 3u << 16 | 1u << 25);
  board.write("radio.BASE0", 0x89BED600);
  board.write("radio.PREFIX0", 0x8E);
  board.write("radio.RXADDRESSES", 1);
  board.write("radio.CRCCNF", 3 | 1u << 8);
  board.write("radio.CRCPOLY", 0x65B);
  board.write("radio.CRCINIT", 0x555555);
  board.write("radio.FREQUENCY", 2);
  board.write("radio.DATAWHITEIV", 37);
  board.write("radio.MODECNF0", 1 | 2u << 8);  // fast ramp-up
  board.write("radio.SHORTS", kReadyStart | kEndDisable);
}

void set_up_ieee802154(NrfBoard& board) {
  board.write("radio.MODE", kIeee802154);
  board.write("radio.PCNF0", 8 | 2u << 24 | 1u << 26);
  board.write("radio.PCNF1", 127);
  board.write("radio.CRCCNF", 2 | 2u << 8);
  board.write("radio.CRCPOLY", 0x11021);
  board.write("radio.CRCINIT", 0);
  board.write("radio.FREQUENCY", 5);
  board.write("radio.MODECNF0", 1 | 2u << 8);
  board.write("radio.SHORTS", kReadyStart | kEndDisable);
}

void listen(NrfBoard& board) {
  board.write("radio.PACKETPTR", kRx);
  board.task("radio.TASKS_RXEN");
}

void send(NrfBoard& board, std::span<const uint8_t> packet) {
  board.store(kTx, packet);
  board.write("radio.PACKETPTR", kTx);
  board.task("radio.TASKS_TXEN");
}

const std::vector<uint8_t> kAdvertisement = from_hex("42 09 0605040302C1 020106");

}  // namespace

// ── Bits ──────────────────────────────────────────────────────────────

TEST_CASE("radio: whitening is Bluetooth's") {
  // The first bits of channel 37's sequence.
  AirBits bits(std::vector<uint8_t>(16), 128);
  whiten(bits, 37 | 0x40);
  CHECK(bits.bytes() == from_hex("8DD257A13DA766B0753111489677F8E3"));
  whiten(bits, 37 | 0x40);
  CHECK(bits.bytes() == std::vector<uint8_t>(16));
}

TEST_CASE("nrf radio: the CRCs are those of the specifications") {
  // The catalogue's check values for CRC-24/BLE and CRC-16/KERMIT.
  const std::string digits = "123456789";
  const auto crc_of = [&](bool ble) {
    NrfBoard board;
    ble ? set_up_ble(board) : set_up_ieee802154(board);
    std::vector<uint8_t> packet;
    if (!ble) packet = {static_cast<uint8_t>(digits.size() + 2)};
    packet.insert(packet.end(), digits.begin(), digits.end());
    if (ble) {
      // Nothing but the digits: no header, and a payload of fixed length.
      board.write("radio.PCNF0", 0);
      board.write("radio.PCNF1", 255 | 9u << 8 | 3u << 16);
    }
    send(board, packet);
    board.run_us(100);
    const Transmission t = Transmission::decode(board.sent("radio").at(0).frame).value();
    return std::vector<uint8_t>(t.body.bytes().end() - (ble ? 3 : 2), t.body.bytes().end());
  };
  CHECK(crc_of(true) == from_hex("565AC2"));
  CHECK(crc_of(false) == from_hex("8921"));
}

// ── A packet ──────────────────────────────────────────────────────────

TEST_CASE("nrf radio: a Bluetooth packet from one board to another") {
  struct Case {
    uint32_t mode;
    Time address, bit;  // us and ns: preamble and address, and a bit after it
    Time tail;          // us: what coding adds
  };
  for (const Case& c : {Case{kBle1M, 40, 1'000, 0}, Case{kBle2M, 24, 500, 0}, Case{kCodedS8, 336, 8'000, 64}, Case{kCodedS2, 336, 2'000, 46}}) {
    CAPTURE(c.mode);
    Air air(2);
    for (size_t n : {0, 1}) set_up_ble(air[n], c.mode);
    air[1].set("radio.SHORTS", kAddressRssistart);
    air[0].write("radio.TXPOWER", 4);
    listen(air[1]);
    air.run_us(50);
    CHECK(air[1].read("radio.STATE") == 3);
    const Time start = air[0].now();
    send(air[0], kAdvertisement);
    CHECK(air[0].read("radio.STATE") == 9);
    while (!air[1].happened("radio.EVENTS_ADDRESS") && air.now < start + milliseconds(2)) air.run_us(1);
    // 40 us of ramp-up, and at most 35 us through the two radios.
    CHECK(air.now - start >= microseconds(40 + c.address));
    CHECK(air.now - start < microseconds(40 + c.address + 35));
    CHECK_FALSE(air[1].happened("radio.EVENTS_END"));
    const Time packet = (kAdvertisement.size() + 3) * 8 * c.bit + microseconds(c.tail);
    air.run_us(packet / 1'000 + 2);
    CHECK(air[1].happened("radio.EVENTS_END"));
    CHECK(air[1].happened("radio.EVENTS_CRCOK"));
    CHECK(air[1].happened("radio.EVENTS_DISABLED"));
    CHECK(air[1].happened("radio.EVENTS_RSSIEND"));
    CHECK(air[1].read("radio.CRCSTATUS") == 1);
    CHECK(air[1].read("radio.RSSISAMPLE") == 46);  // 4 dBm less 50
    CHECK(air[1].load(kRx, kAdvertisement.size()) == kAdvertisement);
    air.run_us(20);
    CHECK(air[0].read("radio.STATE") == 0);
    CHECK(air[0].warnings() == 0);
    CHECK(air[1].warnings() == 0);
  }
}

TEST_CASE("nrf radio: what a receiver doesn't hear") {
  using Setting = std::function<void(NrfBoard&)>;
  const auto received = [](const Setting& change, Time late_us = 0) {
    Air air(2);
    for (size_t n : {0, 1}) set_up_ble(air[n]);
    change(air[1]);
    if (late_us == 0) listen(air[1]);
    air.run_us(100);
    send(air[0], kAdvertisement);
    if (late_us != 0) {
      air.run_us(late_us);
      listen(air[1]);
    }
    air.run_us(400);
    return air[1].happened("radio.EVENTS_ADDRESS");
  };
  CHECK(received([](NrfBoard&) {}));
  CHECK_FALSE(received([](NrfBoard& b) { b.write("radio.FREQUENCY", 4); }));
  CHECK_FALSE(received([](NrfBoard& b) { b.write("radio.PREFIX0", 0x8F); }));
  CHECK_FALSE(received([](NrfBoard& b) { b.write("radio.RXADDRESSES", 2); }));
  CHECK_FALSE(received([](NrfBoard& b) { set_up_ble(b, kBle2M); }));
  CHECK(received([](NrfBoard&) {}, 2));         // it listens when the preamble starts
  CHECK_FALSE(received([](NrfBoard&) {}, 20));  // too late for the preamble
}

TEST_CASE("nrf radio: a packet with the wrong whitening or too long a payload has a wrong CRC") {
  Air air(3);
  for (size_t n : {0, 1, 2}) set_up_ble(air[n]);
  air[1].write("radio.DATAWHITEIV", 38);
  air[2].write("radio.PCNF1", 5 | 3u << 16 | 1u << 25);
  listen(air[1]);
  listen(air[2]);
  air[2].write(kRx + 7, 0xAAAA, 2);
  air.run_us(50);
  send(air[0], kAdvertisement);
  air.run_us(3'000);
  CHECK(air[1].happened("radio.EVENTS_CRCERROR"));
  CHECK(air[2].happened("radio.EVENTS_CRCERROR"));
  CHECK(air[2].read("radio.PDUSTAT") == 1);
  CHECK(air[2].read(kRx + 7, 2) == 0xAAAA);  // MAXLEN protects what follows
}

TEST_CASE("nrf radio: the bit counter lets firmware look at a packet's beginning") {
  Air air(2);
  for (size_t n : {0, 1}) set_up_ble(air[n]);
  air[1].set("radio.SHORTS", kAddressBcstart);
  air[1].write("radio.BCC", 64);
  air[1].write("radio.INTENSET", 1u << 10);
  listen(air[1]);
  air.run_us(50);
  send(air[0], kAdvertisement);
  while (!air[1].irq(1)) air.run_us(1);
  CHECK_FALSE(air[1].happened("radio.EVENTS_PAYLOAD"));
  CHECK(air[1].load(kRx, 8) == std::vector<uint8_t>(kAdvertisement.begin(), kAdvertisement.begin() + 8));
  CHECK(air[1].load(kRx + 8, 3) == std::vector<uint8_t>(3));
  // It counts on, to a new number.
  air[1].write("radio.EVENTS_BCMATCH", 0);
  air[1].write("radio.BCC", 80);
  air.run_us(17);
  CHECK(air[1].happened("radio.EVENTS_BCMATCH"));
}

TEST_CASE("nrf radio: a device address is matched") {
  for (const uint32_t wanted : {0x03040506u, 0x03040507u}) {
    Air air(2);
    for (size_t n : {0, 1}) set_up_ble(air[n]);
    air[1].write("radio.DAB[3]", wanted);
    air[1].write("radio.DAP[3]", 0xC102);
    air[1].write("radio.DACNF", 1u << 3 | 1u << 11);  // TxAdd is 1
    listen(air[1]);
    air.run_us(50);
    send(air[0], kAdvertisement);
    air.run_us(300);
    const bool ours = wanted == 0x03040506;
    CHECK(air[1].happened("radio.EVENTS_DEVMATCH") == ours);
    CHECK(air[1].happened("radio.EVENTS_DEVMISS") == !ours);
    if (ours) CHECK(air[1].read("radio.DAI") == 3);
  }
}

TEST_CASE("nrf radio: an answer starts 150 us after the end of a packet") {
  Air air(2);
  for (size_t n : {0, 1}) {
    set_up_ble(air[n]);
    air[n].write("radio.TIFS", 150);
  }
  air[0].set("radio.SHORTS", kDisabledRxen);
  air[1].set("radio.SHORTS", kDisabledTxen);
  listen(air[1]);
  air.run_us(50);
  send(air[0], kAdvertisement);
  air.run_us(60);
  air[0].write("radio.PACKETPTR", kRx);  // of the answer
  const std::vector<uint8_t> answer = from_hex("03 02 1234");
  air[1].store(kTx, answer);
  while (!air[1].happened("radio.EVENTS_END")) air.run_us(1);
  air[1].write("radio.PACKETPTR", kTx);
  air[1].clear("radio.SHORTS", kDisabledTxen);
  air.run_us(5);
  air[1].write("radio.SHORTS", kReadyStart | kEndDisable);
  air.run_us(400);
  CHECK(air[0].load(kRx, 4) == answer);
  const Transmission question = Transmission::decode(air[0].sent("radio").at(0).frame).value();
  const Transmission reply = Transmission::decode(air[1].sent("radio").at(0).frame).value();
  CHECK(reply.start - question.end() >= microseconds(150) - 100);
  CHECK(reply.start - question.end() <= microseconds(150) + 100);
}

TEST_CASE("nrf radio: a transmission that is stopped arrives broken") {
  Air air(2);
  for (size_t n : {0, 1}) set_up_ble(air[n]);
  listen(air[1]);
  air.run_us(50);
  send(air[0], kAdvertisement);
  air.run_us(120);
  CHECK(air[1].happened("radio.EVENTS_ADDRESS"));
  air[0].task("radio.TASKS_DISABLE");
  air.run_us(300);
  CHECK(air[1].happened("radio.EVENTS_CRCERROR"));
  CHECK_FALSE(air[0].happened("radio.EVENTS_END"));
  CHECK(air[0].happened("radio.EVENTS_DISABLED"));
}

// ── The medium ────────────────────────────────────────────────────────

TEST_CASE("nrf radio: overlapping packets spoil each other, unless one is much stronger") {
  // Boards 0 and 1 send, `apart` later; board 2 listens.
  const auto outcome = [](Time apart_us, int second_loss_db, uint32_t second_frequency = 2) {
    RadioMedium medium;
    medium.pairs = {{1, 2, {.path_loss_db = second_loss_db}}};
    Air air(3, medium);
    for (size_t n : {0, 1, 2}) set_up_ble(air[n]);
    air[1].write("radio.FREQUENCY", second_frequency);
    listen(air[2]);
    air.run_us(50);
    send(air[0], kAdvertisement);
    air.run_us(apart_us);
    send(air[1], kAdvertisement);
    air.run_us(500);
    return !air[2].happened("radio.EVENTS_ADDRESS") ? "nothing" : air[2].happened("radio.EVENTS_CRCOK") ? "good" : "broken";
  };
  CHECK(outcome(300, 50) == std::string("good"));  // one after the other
  CHECK(outcome(5, 50) == std::string("nothing"));
  CHECK(outcome(80, 50) == std::string("broken"));
  CHECK(outcome(80, 80) == std::string("good"));   // 30 dB weaker
  CHECK(outcome(5, 20) == std::string("good"));    // the second is received
  CHECK(outcome(80, 50, 8) == std::string("good"));  // on another channel
}

TEST_CASE("radio: loss and corruption are the seed's, and independent between pairs") {
  Transmission t{.address_time = 40'000, .address_bits = 32, .crc_bits = 24};
  t.body.push(0, 32);
  const Frame frame = t.encode();
  const auto heard = [&](uint64_t seed, double elsewhere) {
    Wire air{.endpoints = {{0, "radio"}, {1, "radio"}, {2, "radio"}}, .latency = microseconds(16)};
    air.radio = RadioMedium{.seed = seed, .everywhere = {.loss = 0.25, .corrupt = 0.5}, .pairs = {{0, 2, {.loss = elsewhere}}}};
    std::string story;
    for (int n = 0; n < 1'000; ++n) {
      char what = '-';
      for (const Delivery& d : air.transmit({0, "radio"}, frame, 0).value_or(std::vector<Delivery>{})) {
        CHECK(d.at == microseconds(16));
        if (d.to.machine == 1) what = Transmission::decode(d.frame)->corrupted ? 'x' : 'o';
      }
      story += what;
    }
    return story;
  };
  const std::string first = heard(1, 0);
  CHECK(first == heard(1, 0));
  CHECK(first == heard(1, 1));
  CHECK(first != heard(2, 0));
  CHECK(std::ranges::count(first, '-') == doctest::Approx(250).epsilon(0.2));
  CHECK(std::ranges::count(first, 'x') == doctest::Approx(375).epsilon(0.2));
}

TEST_CASE("radio: a wire's faults apply to packets, by their contents and time") {
  Transmission t{.address_time = 40'000, .address_bits = 32, .crc_bits = 24};
  t.body.push(0x0940, 16);
  Wire air{.endpoints = {{0, "radio"}, {1, "radio"}}, .latency = microseconds(16)};
  air.faults = {{.kind = WireFault::Kind::Corrupt, .from = 10, .until = 20}, {.kind = WireFault::Kind::Drop, .match = {0x40}}};
  air.radio = RadioMedium{};
  CHECK_FALSE(air.transmit({0, "radio"}, t.encode(), 0));
  t.body = {};
  t.body.push(0x0941, 16);
  t.crc_bits = 0;
  const auto corrupted = [&](Time at) { return Transmission::decode(air.transmit({0, "radio"}, t.encode(), at)->at(0).frame)->corrupted; };
  CHECK_FALSE(corrupted(0));
  CHECK(corrupted(10));
  CHECK_FALSE(corrupted(20));
}

TEST_CASE("radio: transmissions as captures have them") {
  Transmission t{.phy = Phy::Ble1M, .megahertz = 2'480, .dbm = -8, .address_time = 40'000, .address = {0xD6, 0xBE, 0x89, 0x8E},
                 .address_bits = 32, .whitening = 0x65, .crc_bits = 24};
  for (const uint8_t byte : from_hex("40 02 AA BB 01 02 03")) t.body.push(byte, 8);
  const std::optional<CapturedPacket> bluetooth = capture(t);
  REQUIRE(bluetooth);
  CHECK(bluetooth->link_type == 256);
  // Channel 39, -8 dBm, dewhitened with a known power.
  CHECK(bluetooth->bytes == from_hex("27 F8 00 00 00000000 0300 D6BE898E 40 02 AA BB 01 02 03"));

  t.phy = Phy::BleCodedS2;
  CHECK(capture(t)->bytes == from_hex("27 F8 00 00 00000000 0380 D6BE898E 01 40 02 AA BB 01 02 03"));
  t.phy = Phy::Nrf1M;
  CHECK_FALSE(capture(t));

  t.phy = Phy::Ieee802154;
  t.body = {};
  for (const uint8_t byte : from_hex("05 02 00 2A 12 34")) t.body.push(byte, 8);
  CHECK(capture(t)->link_type == 195);
  CHECK(capture(t)->bytes == from_hex("02 00 2A 12 34"));
  t.cut = 1'000;
  CHECK_FALSE(capture(t));
}

// ── IEEE 802.15.4 ─────────────────────────────────────────────────────

TEST_CASE("nrf radio: an IEEE 802.15.4 frame, with its link quality") {
  Air air(2);
  for (size_t n : {0, 1}) set_up_ieee802154(air[n]);
  listen(air[1]);
  air.run_us(50);
  const std::vector<uint8_t> frame = from_hex("07 4188 2A CDAB");
  const Time start = air.now;
  send(air[0], frame);
  while (!air[1].happened("radio.EVENTS_END")) air.run_us(1);
  // Ramp-up, 5 bytes of preamble and SFD, and 8 more bytes of 32 us each.
  CHECK(air.now - start >= microseconds(40 + 13 * 32));
  CHECK(air.now - start < microseconds(40 + 13 * 32 + 15));
  CHECK(air[1].happened("radio.EVENTS_CRCOK"));
  CHECK(air[1].happened("radio.EVENTS_FRAMESTART"));
  CHECK(air[1].happened("radio.EVENTS_PHYEND"));
  CHECK(air[1].load(kRx, 6) == frame);
  CHECK(air[1].read(kRx + 6, 1) == 50);  // -50 dBm, 50 dB over the weakest
}

TEST_CASE("nrf radio: clear channel assessment and energy detection") {
  Air air(2);
  for (size_t n : {0, 1}) {
    set_up_ieee802154(air[n]);
    air[n].write("radio.SHORTS", kReadyStart);
  }
  const auto assess = [&](uint32_t control) {
    air[1].write("radio.SHORTS", 0);
    air[1].write("radio.CCACTRL", control);
    if (air[1].read("radio.STATE") == 0) air[1].task("radio.TASKS_RXEN");
    air.run_us(45);
    air[1].write("radio.EVENTS_CCAIDLE", 0);
    air[1].write("radio.EVENTS_CCABUSY", 0);
    air[1].task("radio.TASKS_CCASTART");
    air.run_us(130);
    CHECK(air[1].happened("radio.EVENTS_CCAIDLE") != air[1].happened("radio.EVENTS_CCABUSY"));
    return air[1].happened("radio.EVENTS_CCABUSY");
  };
  const auto energy = [&] {
    air[1].write("radio.EVENTS_EDEND", 0);
    air[1].write("radio.EDCNT", 1);
    air[1].task("radio.TASKS_EDSTART");
    air.run_us(258);
    CHECK(air[1].happened("radio.EVENTS_EDEND"));
    return air[1].read("radio.EDSAMPLE");
  };
  constexpr uint32_t kEnergy = 0, kCarrier = 1;
  constexpr uint32_t kOver50dBm = 42u << 8, kOver40dBm = 52u << 8;
  CHECK_FALSE(assess(kEnergy | kOver50dBm));
  CHECK_FALSE(assess(kCarrier));
  CHECK(energy() == 0);
  std::vector<uint8_t> longest(128, 0x55);
  longest[0] = 127;
  send(air[0], longest);
  air.run_us(100);
  CHECK(assess(kCarrier));
  CHECK_FALSE(assess(kEnergy | kOver40dBm));
  CHECK(assess(kEnergy | (kOver50dBm - (2u << 8))));
  CHECK(energy() == 42);  // -50 dBm
}

// ── States ────────────────────────────────────────────────────────────

TEST_CASE("nrf radio: without its crystal it warns, and with a mode it lacks it stops") {
  NrfBoard board;
  set_up_ble(board);
  board.task("radio.TASKS_RXEN");
  CHECK(board.warnings("32 MHz crystal is off") == 1);
  board.task("radio.TASKS_START");
  CHECK(board.warnings("TASKS_START in state 1") == 1);
  board.write("radio.POWER", 0);
  board.write("radio.POWER", 1);
  CHECK(board.read("radio.STATE") == 0);
  CHECK(board.read("radio.MODE") == 0);
  board.write("radio.MODE", 9);
  board.task("radio.TASKS_TXEN");
  board.run_us(1);
  CHECK(board.unsupported("radio: MODE = 9"));
}

TEST_CASE("nrf radio: a board can time fast IEEE 802.15.4 turnaround from RXIDLE") {
  const auto ramp = [](int64_t ns) {
    return [ns](BoardSpec& b) { part_of(b, "radio").params["rxidle_tx_ramp_ns"] = ns; };
  };
  CHECK_THROWS_AS(NrfBoard{ramp(0)}, std::invalid_argument);
  CHECK_THROWS_AS(NrfBoard{ramp(-1)}, std::invalid_argument);
  CHECK_THROWS_AS(NrfBoard{ramp(1LL << 32)}, std::invalid_argument);

  NrfBoard::Change change = ramp(32'000);
  Time delay = 32'000;
  bool receive = true, fast = true;
  uint32_t mode = kIeee802154;
  SUBCASE("configured") {}
  SUBCASE("default") { change = {}; delay = 40'100; }
  SUBCASE("from DISABLED") { receive = false; delay = 40'100; }
  SUBCASE("BLE") { mode = kBle1M; delay = 40'100; }
  SUBCASE("normal ramp") { fast = false; delay = 130'000; }
  NrfBoard board(change);
  board.task("clock.TASKS_HFCLKSTART");
  board.run_us(400);
  board.write("radio.MODE", mode);
  board.write("radio.MODECNF0", fast ? 0x201 : 0x200);
  if (receive) {
    board.task("radio.TASKS_RXEN");
    board.run_ns(fast ? 40'100 : 130'000);
    REQUIRE(board.read("radio.STATE") == 2);
  }
  board.task("radio.TASKS_TXEN");
  CHECK(board.system().next_event() == board.now() + delay);
  board.run_ns(delay - 100);
  CHECK_FALSE(board.happened("radio.EVENTS_TXREADY"));
  board.run_ns(100);
  CHECK(board.happened("radio.EVENTS_TXREADY"));
}

TEST_CASE("nrf radio: the pattern of a MAC header can be set, but not waited for") {
  NrfBoard board;
  board.task("clock.TASKS_HFCLKSTART");
  board.run_us(400);
  set_up_ieee802154(board);
  board.write("radio.MHRMATCHMAS", 0xFF0007FF);
  listen(board);
  board.run_us(100);
  CHECK_FALSE(board.unsupported("MHRMATCH"));
  board.write("radio.INTENSET", 1u << 23);
  CHECK(board.unsupported("MHRMATCH"));
}

TEST_CASE("nrf radio: a snapshot in the middle of a packet continues the same") {
  const auto story = [](bool snapshot) {
    Air air(2);
    for (size_t n : {0, 1}) set_up_ble(air[n]);
    air[1].set("radio.SHORTS", kAddressBcstart);
    air[1].write("radio.BCC", 80);
    listen(air[1]);
    air.run_us(50);
    send(air[0], kAdvertisement);
    air.run_us(130);
    if (snapshot) {
      auto receiver = std::make_unique<NrfBoard>();
      receiver->system().restore(air[1].system().save());
      air.boards[1] = std::move(receiver);
    }
    air.run_us(60);
    const bool matched = air[1].happened("radio.EVENTS_BCMATCH");
    const bool ended = air[1].happened("radio.EVENTS_CRCOK");
    air.run_us(100);
    return std::tuple(matched, ended, air[1].happened("radio.EVENTS_CRCOK"), air[1].load(kRx, 11));
  };
  CHECK(story(true) == story(false));
  CHECK(std::get<2>(story(true)));
}

}  // namespace costar::target

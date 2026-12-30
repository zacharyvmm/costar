// The H753's CRYP, driven as ST's HAL drives it, with published test vectors: FIPS 197 appendix C,
// SP 800-38A appendix F, the GCM specification's test cases (McGrew and Viega) and RFC 3610.
#include <doctest/doctest.h>

#include <algorithm>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "stm32_board.hpp"

using namespace costar;
using namespace costar::target;

namespace {

using Bytes = std::vector<uint8_t>;

constexpr uint32_t kAxiSram = 0x2400'0000;
constexpr unsigned kIrq = 79;
// CR
constexpr uint32_t kDecrypt = 1u << 2, kEcb = 4u << 3, kCbc = 5u << 3, kCtr = 6u << 3, kKey = 7u << 3, kGcm = 1u << 19,
                   kCcm = 1u << 19 | 1u << 3, kFlush = 1u << 14, kEnable = 1u << 15, kByteSwap = 2u << 6;
constexpr uint32_t kInit = 0u << 16, kHeader = 1u << 16, kPayload = 2u << 16, kFinal = 3u << 16;
// SR
constexpr uint32_t kInEmpty = 1, kInNotFull = 2, kOutNotEmpty = 4, kOutFull = 8, kBusy = 16;
constexpr uint32_t kIn = 1, kOut = 2;  // DMACR, IMSCR, RISR, MISR

Bytes hex(std::string_view text) {
  Bytes bytes;
  for (size_t i = 0; i + 1 < text.size(); i += 2) bytes.push_back(static_cast<uint8_t>(std::stoul(std::string(text.substr(i, 2)), nullptr, 16)));
  return bytes;
}

// The n-th word as a CPU loads it, or as the key and IV registers want it.
uint32_t loaded(const Bytes& bytes, size_t n) {
  uint32_t word = 0;
  for (size_t i = 0; i < 4 && 4 * n + i < bytes.size(); ++i) word |= uint32_t{bytes[4 * n + i]} << 8 * i;
  return word;
}
uint32_t big_endian(const Bytes& bytes, size_t n) { return __builtin_bswap32(loaded(bytes, n)); }

const std::string kPlain =
    "6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51"
    "30c81c46a35ce411e5fbc1191a0a52eff69f2445df4f9b17ad2b417be66c3710";
const std::string kKey128 = "2b7e151628aed2a6abf7158809cf4f3c";
const std::string kIv = "000102030405060708090a0b0c0d0e0f";
const std::string kCbc128 =
    "7649abac8119b246cee98e9b12e9197d5086cb9b507219ee95db113a917678b2"
    "73bed6b8e3c1743b7116e69e222295163ff1caa1681fac09120eca307586e1a7";

struct CrypBoard : TestBoard {
  CrypBoard() : TestBoard("nucleo_h753zi") { clock({"cryp"}); }

  static uint32_t key_size(const Bytes& key) { return static_cast<uint32_t>(key.size() / 8 - 2) << 8; }
  void set_key(const Bytes& key) {
    const std::vector<std::string> all{"K0LR", "K0RR", "K1LR", "K1RR", "K2LR", "K2RR", "K3LR", "K3RR"};
    const size_t words = key.size() / 4;
    for (size_t i = 0; i < words; ++i) write("cryp." + all[8 - words + i], big_endian(key, i));
  }
  void set_iv(const Bytes& iv) {
    size_t n = 0;
    for (const char* reg : {"cryp.IV0LR", "cryp.IV0RR", "cryp.IV1LR", "cryp.IV1RR"}) write(reg, big_endian(iv, n++));
  }
  void put(const Bytes& bytes, size_t block) {
    for (size_t i = 0; i < 4; ++i) write("cryp.DIN", loaded(bytes, 4 * block + i));
  }
  Bytes take() {
    wait("cryp.SR", kOutNotEmpty, kOutNotEmpty, 100);
    Bytes bytes;
    for (int i = 0; i < 4; ++i) {
      const uint32_t word = read("cryp.DOUT");
      for (int shift = 0; shift < 32; shift += 8) bytes.push_back(static_cast<uint8_t>(word >> shift));
    }
    return bytes;
  }
  void until_disabled() { wait("cryp.CR", kEnable, 0, 100); }

  // Key, IV and key preparation; then it is enabled.
  void begin(uint32_t mode, const Bytes& key, const Bytes& iv = {}) {
    write("cryp.CR", mode | key_size(key) | kByteSwap);
    set_key(key);
    if (mode == (kEcb | kDecrypt) || mode == (kCbc | kDecrypt)) {
      write("cryp.CR", kKey | kDecrypt | key_size(key) | kByteSwap | kEnable);
      CHECK((read("cryp.SR") & kBusy) != 0);
      until_disabled();
      CHECK((read("cryp.SR") & kBusy) == 0);
      write("cryp.CR", mode | key_size(key) | kByteSwap);
    }
    if (!iv.empty()) set_iv(iv);
    set("cryp.CR", kFlush);
    set("cryp.CR", kEnable);
  }
  Bytes run(uint32_t mode, const Bytes& key, const Bytes& iv, const Bytes& in) {
    begin(mode, key, iv);
    Bytes out;
    for (size_t block = 0; block < in.size() / 16; ++block) {
      put(in, block);
      const Bytes part = take();
      out.insert(out.end(), part.begin(), part.end());
    }
    clear("cryp.CR", kEnable);
    return out;
  }

  struct Sealed {
    Bytes text, tag;
  };
  void next_phase(uint32_t phase, uint32_t padding = 0) {
    clear("cryp.CR", kEnable);
    write("cryp.CR", (read("cryp.CR") & ~(3u << 16 | 15u << 20)) | phase | padding << 20);
    set("cryp.CR", kEnable);
  }
  void header(const Bytes& bytes) {
    if (bytes.empty()) return;
    next_phase(kHeader);
    for (size_t block = 0; 16 * block < bytes.size(); ++block) {
      put(bytes, block);
      wait("cryp.SR", kInEmpty, kInEmpty, 100);
    }
    wait("cryp.SR", kBusy, 0, 100);
  }
  // `pads`: NPBLB is needed for the last block.
  Bytes payload(const Bytes& in, bool pads) {
    Bytes out;
    next_phase(kPayload);
    for (size_t block = 0; 16 * block < in.size(); ++block) {
      const size_t rest = in.size() - 16 * block;
      if (rest < 16 && pads) next_phase(kPayload, static_cast<uint32_t>(16 - rest));
      put(in, block);
      const Bytes part = take();
      out.insert(out.end(), part.begin(), part.begin() + static_cast<long>(std::min<size_t>(rest, 16)));
    }
    return out;
  }
  void last_phase() {
    next_phase(kFinal);
    clear("cryp.CR", kDecrypt);
  }

  void begin_gcm(uint32_t direction, const Bytes& key, Bytes iv) {
    iv.insert(iv.end(), {0, 0, 0, 2});
    begin(kGcm | kInit | direction, key, iv);
    until_disabled();
  }
  Bytes gcm_tag(size_t header_bytes, size_t text_bytes) {
    last_phase();
    for (const size_t word : {size_t{0}, 8 * header_bytes, size_t{0}, 8 * text_bytes}) write("cryp.DIN", static_cast<uint32_t>(word));
    Bytes tag = take();
    clear("cryp.CR", kEnable);
    return tag;
  }
  Sealed gcm(uint32_t direction, const Bytes& key, const Bytes& iv, const Bytes& aad, const Bytes& in) {
    begin_gcm(direction, key, iv);
    header(aad);
    Sealed result;
    if (!in.empty()) result.text = payload(in, direction == 0);
    result.tag = gcm_tag(aad.size(), in.size());
    return result;
  }
  // With 13 bytes of nonce and up to 14 of additional data.
  Sealed ccm(uint32_t direction, const Bytes& key, const Bytes& nonce, const Bytes& aad, const Bytes& in, size_t tag_bytes) {
    Bytes b0{static_cast<uint8_t>((aad.empty() ? 0 : 0x40) | (tag_bytes - 2) / 2 << 3 | 1)}, counter{1};
    for (Bytes* block : {&b0, &counter}) block->insert(block->end(), nonce.begin(), nonce.end());
    b0.insert(b0.end(), {0, static_cast<uint8_t>(in.size())});
    counter.insert(counter.end(), {0, 1});

    write("cryp.CR", kCcm | direction | key_size(key) | kByteSwap | kInit);
    set_key(key);
    set_iv(counter);
    set("cryp.CR", kEnable);
    for (size_t i = 0; i < 4; ++i) write("cryp.DIN", big_endian(b0, i));  // not swapped
    until_disabled();
    if (!aad.empty()) {
      Bytes with_length{0, static_cast<uint8_t>(aad.size())};
      with_length.insert(with_length.end(), aad.begin(), aad.end());
      header(with_length);
    }
    Sealed result{payload(in, direction != 0), {}};
    last_phase();
    counter.back() = 0;
    for (size_t i = 0; i < 4; ++i) write("cryp.DIN", big_endian(counter, i));
    result.tag = take();
    result.tag.resize(tag_bytes);
    clear("cryp.CR", kEnable);
    return result;
  }
};

// McGrew and Viega, test case 4.
const Bytes kGcmKey = hex("feffe9928665731c6d6a8f9467308308"), kGcmIv = hex("cafebabefacedbaddecaf888"),
            kGcmHeader = hex("feedfacedeadbeeffeedfacedeadbeefabaddad2"),
            kGcmClear = hex("d9313225f88406e5a55909c5aff5269a86a7a9531534f7da2e4c303d8a318a72"
                            "1c3c0c95956809532fcf0e2449a6b525b16aedf5aa0de657ba637b39"),
            kGcmCipher = hex("42831ec2217774244b7221b784d0d49ce3aa212f2c02a4e035c17e2329aca12e"
                             "21d514b25466931c7d8f6a5aac84aa051ba30b396a0aac973d58e091"),
            kGcmTag = hex("5bc94fbc3221a5db94fae95ae7121a47");

}  // namespace

TEST_CASE("stm32h7 cryp: ECB with every key size (FIPS 197)") {
  CrypBoard board;
  const Bytes clear = hex("00112233445566778899aabbccddeeff");
  const struct {
    const char* key;
    const char* cipher;
  } cases[] = {
      {"000102030405060708090a0b0c0d0e0f", "69c4e0d86a7b0430d8cdb78070b4c55a"},
      {"000102030405060708090a0b0c0d0e0f1011121314151617", "dda97ca4864cdfe06eaf70a0ec0d7191"},
      {"000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f", "8ea2b7ca516745bfeafc49904b496089"},
  };
  for (const auto& c : cases) {
    CAPTURE(c.key);
    CHECK(board.run(kEcb, hex(c.key), {}, clear) == hex(c.cipher));
    CHECK(board.run(kEcb | kDecrypt, hex(c.key), {}, hex(c.cipher)) == clear);
  }
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32h7 cryp: CBC and CTR (SP 800-38A)") {
  CrypBoard board;
  CHECK(board.run(kCbc, hex(kKey128), hex(kIv), hex(kPlain)) == hex(kCbc128));
  CHECK(board.read("cryp.IV0LR") == 0x3FF1'CAA1);  // the last block, for the next one
  CHECK(board.run(kCbc | kDecrypt, hex(kKey128), hex(kIv), hex(kCbc128)) == hex(kPlain));
  const Bytes key = hex("603deb1015ca71be2b73aef0857d77811f352c073b6108d72d9810a30914dff4");
  const Bytes counter = hex("f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff");
  const Bytes cipher = hex(
      "601ec313775789a5b7a7f504bbf3d228f443e3ca4d62b59aca84e990cacaf5c5"
      "2b0930daa23de94ce87017ba2d84988ddfc9c58db67aada613c2dd08457941a6");
  CHECK(board.run(kCtr, key, counter, hex(kPlain)) == cipher);
  CHECK(board.read("cryp.IV1RR") == 0xFCFD'FF03);
  CHECK(board.run(kCtr | kDecrypt, key, counter, cipher) == hex(kPlain));
}

TEST_CASE("stm32h7 cryp: DATATYPE says how words are swapped") {
  for (uint32_t type = 0; type < 4; ++type) {
    CAPTURE(type);
    CrypBoard board;
    const auto swapped = [&](uint32_t word) {
      if (type == 0) return word;
      if (type == 1) return word << 16 | word >> 16;
      if (type == 2) return __builtin_bswap32(word);
      uint32_t reversed = 0;
      for (int i = 0; i < 32; ++i) reversed |= (word >> i & 1) << (31 - i);
      return reversed;
    };
    const Bytes in = hex("00112233445566778899aabbccddeeff"), out = hex("69c4e0d86a7b0430d8cdb78070b4c55a");
    board.write("cryp.CR", kEcb | type << 6);
    board.set_key(hex("000102030405060708090a0b0c0d0e0f"));
    board.set("cryp.CR", kEnable);
    for (size_t i = 0; i < 4; ++i) board.write("cryp.DIN", swapped(big_endian(in, i)));
    board.wait("cryp.SR", kOutNotEmpty, kOutNotEmpty, 100);
    for (size_t i = 0; i < 4; ++i) CHECK(board.read("cryp.DOUT") == swapped(big_endian(out, i)));
  }
}

TEST_CASE("stm32h7 cryp: GCM, with a last block that NPBLB cuts short, and GMAC") {
  CrypBoard board;
  const auto sealed = board.gcm(0, kGcmKey, kGcmIv, kGcmHeader, kGcmClear);
  CHECK(sealed.text == kGcmCipher);
  CHECK(sealed.tag == kGcmTag);
  const auto opened = board.gcm(kDecrypt, kGcmKey, kGcmIv, kGcmHeader, kGcmCipher);
  CHECK(opened.text == kGcmClear);
  CHECK(opened.tag == kGcmTag);
  // Test cases 1 and 2: nothing at all, and one block without a header.
  const Bytes zeros(16), no_iv(12);
  CHECK(board.gcm(0, zeros, no_iv, {}, {}).tag == hex("58e2fccefa7e3061367f1d57a4e7455a"));
  const auto one = board.gcm(0, zeros, no_iv, {}, zeros);
  CHECK(one.text == hex("0388dace60b6a392f328c2b971b2fe78"));
  CHECK(one.tag == hex("ab6e47d42cec13bdf53a67b21257bddf"));
  CHECK(board.warnings() == 0);
}

TEST_CASE("stm32h7 cryp: CCM (RFC 3610, packet vector 1)") {
  CrypBoard board;
  const Bytes key = hex("c0c1c2c3c4c5c6c7c8c9cacbcccdcecf"), nonce = hex("00000003020100a0a1a2a3a4a5"), aad = hex("0001020304050607"),
              clear = hex("08090a0b0c0d0e0f101112131415161718191a1b1c1d1e"),
              cipher = hex("588c979a61c663d2f066d0c2c0f989806d5f6b61dac384"), tag = hex("17e8d12cfdf926e0");
  const auto sealed = board.ccm(0, key, nonce, aad, clear, 8);
  CHECK(sealed.text == cipher);
  CHECK(sealed.tag == tag);
  const auto opened = board.ccm(kDecrypt, key, nonce, aad, cipher, 8);
  CHECK(opened.text == clear);
  CHECK(opened.tag == tag);
}

TEST_CASE("stm32h7 cryp: the FIFOs, their flags and interrupts") {
  CrypBoard board;
  CHECK(board.read("cryp.SR") == (kInEmpty | kInNotFull));
  CHECK(board.read("cryp.RISR") == kIn);
  board.write("cryp.IMSCR", kIn | kOut);
  CHECK(board.read("cryp.MISR") == 0);  // disabled, it asks for nothing
  CHECK_FALSE(board.irq(kIrq));
  board.begin(kEcb, hex(kKey128));
  CHECK(board.read("cryp.MISR") == kIn);
  CHECK(board.irq(kIrq));

  // Two blocks of output fill it, then two more stay in the input.
  const Bytes plain = hex(kPlain);
  for (size_t block = 0; block < 4; ++block) {
    board.put(plain, block);
    board.run_us(1);
  }
  CHECK(board.read("cryp.SR") == (kOutNotEmpty | kOutFull));
  CHECK(board.read("cryp.MISR") == kOut);
  board.write("cryp.DIN", 1);
  CHECK(board.warnings("full") == 1);
  CHECK(board.peek("cryp.DOUT") == board.peek("cryp.DOUT"));
  CHECK(board.take() == hex("3ad77bb40d7a3660a89ecaf32466ef97"));
  CHECK((board.read("cryp.SR") & kBusy) != 0);  // there is room for the third
  CHECK(board.take() == hex("f5d3d58503b9699de785895a96fdbaaf"));
  CHECK(board.take() == hex("43b1cd7f598ece23881b00e3ed030688"));
  CHECK(board.take() == hex("7b0c785e27e8ad3f8223207104725dd4"));
  board.write("cryp.IMSCR", kOut);
  CHECK_FALSE(board.irq(kIrq));

  // A flush only while it is disabled.
  board.write("cryp.DIN", 1);
  board.set("cryp.CR", kFlush);
  CHECK((board.read("cryp.SR") & kInEmpty) == 0);
  board.clear("cryp.CR", kEnable);
  board.set("cryp.CR", kFlush);
  CHECK(board.read("cryp.SR") == (kInEmpty | kInNotFull));
  CHECK((board.read("cryp.CR") & kFlush) == 0);
  CHECK(board.read("cryp.K3RR") == 0);  // write-only
}

TEST_CASE("stm32h7 cryp: DMA moves the text, word by word or in bursts") {
  for (const bool bursts : {false, true}) {
    CAPTURE(bursts);
    CrypBoard board;
    board.clock({"dma1"});
    const Bytes plain = hex(kPlain), cipher = hex(kCbc128);
    for (size_t i = 0; i < 16; ++i) board.write(kAxiSram + 4 * i, loaded(plain, i));
    board.write("dmamux1.C0CR", 76);
    board.write("dmamux1.C1CR", 77);
    // Words, memory increment, transfer-complete interrupt; bursts of 4 with a full FIFO.
    const uint32_t control = 2u << 13 | 2u << 11 | 1u << 10 | 1u << 4 | (bursts ? 1u << 23 | 1u << 21 : 0);
    unsigned stream = 0;
    for (const uint32_t direction : {1u << 6, 0u}) {
      const std::string s = "dma1.S" + std::to_string(stream);
      board.write(s + "PAR", board.address(stream == 0 ? "cryp.DIN" : "cryp.DOUT"));
      board.write(s + "M0AR", kAxiSram + 0x100 * stream);
      board.write(s + "NDTR", 16);
      board.write(s + "FCR", bursts ? 7 : 0);
      board.write(s + "CR", control | direction | 1);
      ++stream;
    }
    board.begin(kCbc, hex(kKey128), hex(kIv));
    board.write("cryp.DMACR", kIn | kOut);
    board.run_us(20);
    CHECK(board.irq(11));
    CHECK(board.irq(12));
    for (size_t i = 0; i < 16; ++i) CHECK(board.read(kAxiSram + 0x100 + 4 * i) == loaded(cipher, i));
    CHECK(board.read("cryp.SR") == (kInEmpty | kInNotFull));
  }
}

TEST_CASE("stm32h7 cryp: a snapshot in the middle of a block, and of a message") {
  CrypBoard board, other;
  board.begin_gcm(0, kGcmKey, kGcmIv);
  board.header(kGcmHeader);
  board.next_phase(kPayload);
  board.put(kGcmClear, 0);
  REQUIRE((board.read("cryp.SR") & kBusy) != 0);
  other.system().restore(board.system().save());
  for (CrypBoard* b : {&board, &other}) {
    CHECK(b->take() == Bytes(kGcmCipher.begin(), kGcmCipher.begin() + 16));
    b->put(kGcmClear, 1);
    CHECK(b->take() == Bytes(kGcmCipher.begin() + 16, kGcmCipher.begin() + 32));
  }
  CHECK(board.gcm_tag(20, 32) == other.gcm_tag(20, 32));
}

TEST_CASE("stm32h7 cryp: a message suspended for another goes on from the context swap registers") {
  CrypBoard board;
  board.begin_gcm(0, kGcmKey, kGcmIv);
  board.header(kGcmHeader);
  board.next_phase(kPayload);
  board.put(kGcmClear, 0);
  board.take();
  board.clear("cryp.CR", kEnable);
  std::vector<std::string> context{"IV0LR", "IV0RR", "IV1LR", "IV1RR"};
  for (int i = 0; i < 8; ++i) {
    context.push_back("CSGCMCCM" + std::to_string(i) + "R");
    context.push_back("CSGCM" + std::to_string(i) + "R");
  }
  std::vector<uint32_t> saved{board.read("cryp.CR")};
  for (const std::string& reg : context) saved.push_back(board.read("cryp." + reg));

  board.run(kCbc | kDecrypt, hex(kKey128), hex(kIv), hex(kCbc128));

  board.write("cryp.CR", saved[0]);
  board.set_key(kGcmKey);
  for (size_t i = 0; i < context.size(); ++i) board.write("cryp." + context[i], saved[i + 1]);
  board.set("cryp.CR", kEnable);
  const Bytes rest(kGcmClear.begin() + 16, kGcmClear.end());
  CHECK(board.payload(rest, true) == Bytes(kGcmCipher.begin() + 16, kGcmCipher.end()));
  CHECK(board.gcm_tag(kGcmHeader.size(), kGcmClear.size()) == kGcmTag);
}

TEST_CASE("stm32h7 cryp: what it can't do stops the machine") {
  SUBCASE("TDES") {
    CrypBoard board;
    board.write("cryp.CR", kEnable);
    board.run_us(1);
    CHECK(board.unsupported("DES"));
  }
  SUBCASE("decryption without key preparation") {
    CrypBoard board;
    board.write("cryp.CR", kEcb | kDecrypt);
    board.set_key(hex(kKey128));
    board.set("cryp.CR", kEnable);
    board.run_us(1);
    CHECK(board.unsupported("key preparation"));
  }
}

// FreeRTOS's own Cortex-M4F port (freertos/main.c), with and without tickless
// idle, against what it did on QEMU.

#include <doctest/doctest.h>

#include "arm/boards.hpp"

using namespace costar;
using namespace costar::target;

namespace {

constexpr uint64_t kHz = 25'000'000;
constexpr Time kMillisecond = 1'000'000;

struct Ended {
  Time at;
  std::vector<uint8_t> state;
};

Ended run(const std::string& image, uint64_t slice) {
  CAPTURE(image);
  CAPTURE(slice);
  const std::vector<uint8_t> expected = read_bytes(arm_data(image + ".txt"));
  BoardSpec board = plain_board("m4");
  board.core.hz = kHz;
  Console console;
  System system(board, load_elf(arm_data(image + ".elf")), console);
  run_to_end(system, slice, kHz);
  CHECK(console.problem == "");
  CHECK(console.text == std::string(expected.begin(), expected.end()));
  CHECK(system.status() == 0);
  return {system.now(), system.save()};
}

}  // namespace

TEST_CASE("arm: FreeRTOS keeps its state and time") {
  for (const std::string image : {"freertos", "freertos-tickless"}) {
    CAPTURE(image);
    const Ended whole = run(image, 0);
    // A thousand ticks of a millisecond, after clearing 32 KB (1.7 ms).  Tickless
    // idle loses the cycles SysTick is stopped for.
    CHECK(whole.at > 1000 * kMillisecond);
    CHECK(whole.at < (image == "freertos" ? 1002 : 1006) * kMillisecond);
    for (const uint64_t slice : {1, 7, 100}) {
      const Ended sliced = run(image, slice);
      CHECK(sliced.at == whole.at);
      CHECK(difference(sliced.state, whole.state) == "");
    }
  }
}

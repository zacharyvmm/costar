#include <doctest/doctest.h>

#include <algorithm>
#include <deque>
#include <format>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "costar/pcap.hpp"
#include "costar/scenario.hpp"
#include "costar/usb_host.hpp"
#include "costar/usb_packets.hpp"
#include "costar/world.hpp"

using namespace costar;
using usb::Bus;
using usb::Pid;

namespace {

Frame joined(std::initializer_list<Frame> parts) {
  Frame all;
  for (const Frame& part : parts) all.insert(all.end(), part.begin(), part.end());
  return all;
}

// A device that is a serial port, a mouse and a disk of 8 blocks: what the host
// has to get right about packets, without a controller in between.
class ToyDevice final : public Model {
 public:
  Frame terminal;                  // what the host wrote
  std::vector<Frame> reports;      // SET_REPORT's
  std::vector<uint8_t> disk = std::vector<uint8_t>(8 * 512);
  std::vector<std::string> requests;
  unsigned resets = 0, not_ready = 0;
  bool broken_configuration = false;

  explicit ToyDevice(uint32_t machine) : machine_(machine) {}

  void queue(World& world, uint8_t endpoint, Frame data) {
    in_[endpoint].push_back(std::move(data));
    if (std::exchange(naked_[endpoint | 0x80], false)) send(world, usb::packet(Bus::Ready, {static_cast<uint8_t>(endpoint | 0x80)}));
  }
  void detach(World& world) { send(world, usb::packet(Bus::Detached)); }
  void wake_host(World& world) { send(world, usb::packet(Bus::WakeUp)); }

  void receive(const Frame& frame, World& world) override {
    REQUIRE(!frame.empty());
    if (frame[0] == static_cast<uint8_t>(Bus::Power)) return send(world, usb::packet(Bus::Attached));
    if (frame[0] == static_cast<uint8_t>(Bus::Reset)) {
      ++resets;
      address_ = 0;
      toggles_.clear();
      return;
    }
    if (usb::is_line_state(frame)) return;
    REQUIRE(frame.size() >= 3);
    if (frame[1] != address_) return;
    const uint8_t endpoint = frame[2];
    switch (static_cast<Pid>(frame[0])) {
      case Pid::Setup: {
        const Frame setup(frame.begin() + 3, frame.end());
        REQUIRE(setup.size() == 8);
        toggles_[0] = toggles_[0x80] = true;
        return control(setup, world);
      }
      case Pid::Out: {
        const bool toggle = frame.at(3) == static_cast<uint8_t>(Pid::Data1);
        if (stalled_[endpoint]) return send(world, usb::packet(Pid::Stall, {endpoint}));
        if (toggle == std::exchange(toggles_[endpoint], !toggle)) written(endpoint, Frame(frame.begin() + 4, frame.end()), world);
        return send(world, usb::packet(Pid::Ack, {endpoint}));
      }
      case Pid::In: {
        const auto from = static_cast<uint8_t>(endpoint | 0x80);
        if (stalled_[from]) return send(world, usb::packet(Pid::Stall, {from}));
        if (in_[endpoint].empty()) {
          naked_[from] = true;
          return send(world, usb::packet(Pid::Nak, {from}));
        }
        return send(world, usb::packet(usb::data_pid(toggles_[from]), {from}, in_[endpoint].front()));
      }
      case Pid::Ack: {
        const auto from = static_cast<uint8_t>(endpoint | 0x80);
        toggles_[from] = !toggles_[from];
        in_[endpoint & 0xF].pop_front();
        if (new_address_ && (endpoint & 0xF) == 0) address_ = *std::exchange(new_address_, std::nullopt);
        return;
      }
      default: FAIL("an unexpected packet");
    }
  }

 private:
  void send(World& world, Frame frame) { world.machine(machine_).send("usb", std::move(frame)); }

  void answer(Frame data, size_t length) {
    data.resize(std::min(data.size(), length));
    in_[0].clear();
    for (size_t at = 0; at < data.size() || at == 0; at += 64) {
      in_[0].push_back(Frame(data.begin() + static_cast<ptrdiff_t>(at), data.begin() + static_cast<ptrdiff_t>(std::min(at + 64, data.size()))));
    }
  }
  static Frame text(const std::string& text) {
    Frame descriptor{static_cast<uint8_t>(2 + 2 * text.size()), 3};
    for (const char c : text) descriptor.insert(descriptor.end(), {static_cast<uint8_t>(c), 0});
    return descriptor;
  }
  Frame configuration() const {
    Frame all = joined({{9, 2, 0, 0, 4, 1, 0, 0xA0, 50},
                        {9, 4, 0, 0, 1, 2, 2, 1, 0}, {7, 5, 0x81, 3, 8, 0, 16},                                  // CDC's control
                        {9, 4, 1, 0, 2, 10, 0, 0, 0}, {7, 5, 0x82, 2, 64, 0, 0}, {7, 5, 0x02, 2, 64, 0, 0},      // and data
                        {9, 4, 2, 0, 1, 3, 1, 2, 0}, {9, 0x21, 0x11, 1, 0, 1, 0x22, 4, 0}, {7, 5, 0x83, 3, 8, 0, 10},  // a mouse
                        {9, 4, 3, 0, 2, 8, 6, 0x50, 0}, {7, 5, 0x84, 2, 64, 0, 0}, {7, 5, 0x04, 2, 64, 0, 0}});  // a disk
    all[2] = static_cast<uint8_t>(all.size() + (broken_configuration ? 1 : 0));
    if (broken_configuration) all[9] = 1;
    return all;
  }

  void control(const Frame& setup, World& world) {
    const size_t length = setup[6] | setup[7] << 8;
    out_ = {};
    send(world, usb::packet(Pid::Ack, {0}));
    std::string request;
    for (const uint8_t byte : setup) request += std::format("{:02x}", byte);
    requests.push_back(request);
    if (setup[0] == 0x80 && setup[1] == 6) {
      switch (setup[3]) {
        case 1: return answer({18, 1, 0, 2, 0, 0, 0, 64, 0xE3, 0x2F, 1, 0, 0, 1, 1, 2, 0, 1}, length);
        case 2: return answer(configuration(), length);
        case 3: return answer(setup[2] == 0 ? Frame{4, 3, 9, 4} : text(setup[2] == 1 ? "Toys" : "Trio"), length);
        default: break;
      }
    } else if (setup[0] == 0x81) {
      return answer({5, 1, 9, 2}, length);
    } else if (setup[0] == 0x00 && setup[1] == 5) {
      new_address_ = setup[2];
      return answer({}, 0);
    } else if (setup[0] == 0xC0) {
      return answer(Frame(200, 7), length);
    } else if (setup[0] == 0x02) {
      stalled_[setup[4]] = false;
      toggles_[setup[4]] = false;
      return answer({}, 0);
    } else if ((setup[0] & 0x80) == 0 && setup[1] != 0x77) {
      report_ = setup[1] == 9 && setup[0] == 0x21;
      // Another configuration or setting of an interface starts its endpoints' toggles again.
      if (setup[0] == 0 && setup[1] == 9) std::erase_if(toggles_, [](const auto& toggle) { return (toggle.first & 0xF) != 0; });
      if (setup[0] == 1 && setup[1] == 11 && setup[4] == 1) toggles_[0x82] = toggles_[0x02] = false;
      return answer({}, 0);
    }
    stalled_[0x80] = stalled_[0] = true;  // until the next one
    world.at(world.now() + 20'000, machine_, [this] { stalled_[0x80] = stalled_[0] = false; });
  }

  void written(uint8_t endpoint, const Frame& data, World& world) {
    if (endpoint == 0) {
      out_.insert(out_.end(), data.begin(), data.end());
      if (std::exchange(report_, false)) reports.push_back(data);
    } else if (endpoint == 2) {
      terminal.insert(terminal.end(), data.begin(), data.end());
    } else if (writing_ != 0) {
      std::ranges::copy(data, disk.begin() + static_cast<ptrdiff_t>(at_));
      at_ += data.size();
      writing_ -= data.size();
      if (writing_ == 0) status(world, 0);
    } else {
      command(data, world);
    }
  }

  void status(World& world, uint8_t result) {
    Frame wrapper{'U', 'S', 'B', 'S'};
    wrapper.insert(wrapper.end(), tag_.begin(), tag_.end());
    wrapper.insert(wrapper.end(), {0, 0, 0, 0, result});
    queue(world, 4, std::move(wrapper));
  }

  void command(const Frame& wrapper, World& world) {
    REQUIRE(wrapper.size() == 31);
    tag_ = Frame(wrapper.begin() + 4, wrapper.begin() + 8);
    const uint8_t* scsi = &wrapper[15];
    const auto block = [&] { return size_t{scsi[5]} * 512; };
    const auto reply = [&](Frame data) {
      for (size_t at = 0; at < data.size(); at += 64) {
        queue(world, 4, Frame(data.begin() + static_cast<ptrdiff_t>(at), data.begin() + static_cast<ptrdiff_t>(std::min(at + 64, data.size()))));
      }
      status(world, 0);
    };
    switch (scsi[0]) {
      case 0x00:
        if (not_ready == 0) return status(world, 0);
        --not_ready;
        return status(world, 1);
      case 0x03: return reply({0x70, 0, 6, 0, 0, 0, 0, 10, 0, 0, 0, 0, 0x28, 0, 0, 0, 0, 0});
      case 0x12: return reply(Frame(36, ' '));
      case 0x25: return reply({0, 0, 0, 7, 0, 0, 2, 0});
      case 0x28: return reply(Frame(disk.begin() + static_cast<ptrdiff_t>(block()), disk.begin() + static_cast<ptrdiff_t>(block() + 512)));
      case 0x2A:
        at_ = block();
        writing_ = 512;
        return;
      default:  // unknown, with data to read: it has none
        stalled_[0x84] = true;
        return status(world, 1);
    }
  }

  const uint32_t machine_;
  uint8_t address_ = 0;
  std::optional<uint8_t> new_address_;
  std::map<uint8_t, bool> toggles_, naked_, stalled_;
  std::map<uint8_t, std::deque<Frame>> in_;
  Frame out_, tag_;
  bool report_ = false;
  size_t writing_ = 0, at_ = 0;
};

const std::string kCable = "[[machine]]\nname = \"toy\"\ndevices = [{ name = \"usb\", kind = \"channel\" }]\n"
                           "[[usb]]\nname = \"pc\"\ndevice = \"toy.usb\"\n";

struct Bench {
  Scenario scenario;
  World world;
  ToyDevice* toy;
  explicit Bench(const std::string& more = "") : scenario(parse_scenario(kCable + more, "usb.toml")) {
    build_world(scenario, world);
    auto model = std::make_unique<ToyDevice>(0);
    toy = model.get();
    world.add_model({0, "usb"}, std::move(model));
  }
  Machine& pc() { return world.machine(1); }
  uint32_t port(uint32_t reg) { return pc().devices().get<Registers>("port").values[reg]; }
  void at(Time time, std::string device, Frame frame) {
    world.at(time, 1, [this, device = std::move(device), frame = std::move(frame)] { pc().deliver(device, frame); });
  }
  void set(Time time, uint32_t reg, uint32_t value) {
    world.at(time, 1, [this, reg, value] { pc().set_register("port", reg, value); });
  }
  std::vector<Frame> sent(const std::string& device) {
    std::vector<Frame> all;
    for (const TraceRecord& r : world.trace().records()) {
      if (r.machine != 1 || r.label != "tx" || !(*r.text).starts_with(device + " ")) continue;
      Frame bytes;
      const std::string hex = (*r.text).substr(device.size() + 1);
      for (size_t i = 0; i + 1 < hex.size(); i += 2) bytes.push_back(static_cast<uint8_t>(std::stoul(hex.substr(i, 2), nullptr, 16)));
      all.push_back(std::move(bytes));
    }
    return all;
  }
  std::string records(const std::string& kind) {
    std::string all;
    for (const TraceRecord& r : world.trace().records()) {
      if (r.label == "usb" && (*r.text).find(kind) != std::string::npos) all += *r.text + "\n";
    }
    return all;
  }
};

Frame disk_request(uint32_t length, Frame command, const Frame& data = {}) {
  Frame request{static_cast<uint8_t>(length), static_cast<uint8_t>(length >> 8), 0, 0, static_cast<uint8_t>(command.size())};
  request.insert(request.end(), command.begin(), command.end());
  request.insert(request.end(), data.begin(), data.end());
  return request;
}

}  // namespace

TEST_CASE("usb: the host resets a device, reads what it is, and configures it") {
  Bench bench;
  bench.world.run_until(milliseconds(150));
  CHECK(bench.port(2) == static_cast<uint32_t>(UsbState::Default));  // debounced for 100 ms, and in its first reset
  CHECK(bench.toy->resets == 1);
  bench.world.run_until(milliseconds(400));
  CHECK(bench.records("port") == "port attached\nport configured 2fe3:0001 Toys Trio\nport disk 8 blocks of 512\n");
  CHECK(bench.port(2) == static_cast<uint32_t>(UsbState::Configured));
  CHECK(bench.port(3) == 1);
  CHECK(bench.port(4) == 0x2FE3'0001);
  CHECK(bench.port(7) == 8);
  CHECK(bench.port(8) == 512);
  CHECK(bench.toy->resets == 2);
  const std::vector<std::string>& requests = bench.toy->requests;
  REQUIRE(requests.size() > 10);
  CHECK(requests[0] == "8006000100004000");
  CHECK(requests[1] == "0005010000000000");
  CHECK(requests[2] == "8006000100001200");
  CHECK(requests[3] == "8006000200000900");
  CHECK(requests[4].starts_with("80060002"));
  CHECK(requests[5] == "800600030000ff00");
  CHECK(requests[8] == "0009010000000000");
  CHECK(std::ranges::find(requests, "2120000000000700") != requests.end());  // 115200 baud
  CHECK(std::ranges::find(requests, "2122030000000000") != requests.end());  // DTR and RTS
}

TEST_CASE("usb: a serial port's bytes, both ways") {
  Bench bench;
  Frame line(150, 'x');
  bench.at(milliseconds(10), "tty", {'a', 'b'});  // waits until there is a device
  bench.at(milliseconds(300), "tty", line);
  bench.world.at(milliseconds(310), 0, [&] {
    bench.toy->queue(bench.world, 2, {'o', 'k'});
    bench.toy->queue(bench.world, 2, Frame(64, 'y'));
    bench.toy->queue(bench.world, 2, {});
    bench.toy->queue(bench.world, 2, {'!'});
  });
  bench.set(milliseconds(320), 6, 9600);
  bench.world.run_until(milliseconds(350));
  Frame expected{'a', 'b'};
  expected.insert(expected.end(), line.begin(), line.end());
  CHECK(bench.toy->terminal == expected);
  CHECK(bench.sent("tty") == std::vector<Frame>{{'o', 'k'}, Frame(64, 'y'), {'!'}});
  CHECK(bench.records("control 2120").find("ok 80250000000008") != std::string::npos);
}

TEST_CASE("usb: a mouse's reports come at its interval; reports for it go as requests") {
  Bench bench;
  bench.world.at(milliseconds(300), 0, [&] {
    for (uint8_t i = 0; i < 3; ++i) bench.toy->queue(bench.world, 3, {i, 1, 2, 3});
  });
  bench.at(milliseconds(310), "hid", {5});
  bench.world.run_until(milliseconds(350));
  CHECK(bench.sent("hid") == std::vector<Frame>{{0, 1, 2, 3}, {1, 1, 2, 3}, {2, 1, 2, 3}});
  std::vector<Time> times;
  for (const TraceRecord& r : bench.world.trace().records()) {
    if (r.label == "usb" && (*r.text).find("interrupt 83 ok") != std::string::npos) times.push_back(r.at);
  }
  REQUIRE(times.size() == 3);
  CHECK(times[1] - times[0] >= milliseconds(10));
  CHECK(times[1] - times[0] < milliseconds(11));
  CHECK(bench.toy->reports == std::vector<Frame>{{5}});
}

TEST_CASE("usb: a disk's blocks, its errors, and one that needs time to be ready") {
  Bench bench;
  bench.toy->not_ready = 2;
  Frame block(512);
  for (size_t i = 0; i < block.size(); ++i) block[i] = static_cast<uint8_t>(i * 7);
  bench.at(milliseconds(5), "disk", disk_request(0, {0x2A, 0, 0, 0, 0, 3, 0, 0, 1, 0}, block));  // waits for the disk
  bench.at(milliseconds(6), "disk", disk_request(512, {0x28, 0, 0, 0, 0, 3, 0, 0, 1, 0}));
  bench.at(milliseconds(7), "disk", disk_request(20, {0xEE, 0, 0, 0, 0, 0}));
  bench.at(milliseconds(8), "disk", disk_request(512, {0x28, 0, 0, 0, 0, 0, 0, 0, 1, 0}));
  bench.world.run_until(milliseconds(400));
  CHECK(std::equal(block.begin(), block.end(), bench.toy->disk.begin() + 3 * 512));
  const std::vector<Frame> results = bench.sent("disk");
  REQUIRE(results.size() == 4);
  CHECK(results[0] == Frame{0, 0, 0, 0});
  CHECK(results[1] == joined({{0, 0, 0, 0}, block}));
  CHECK(results[2] == Frame{1, 6, 0x28, 0});
  CHECK(results[3] == joined({{0, 0, 0, 0}, Frame(512, 0)}));
}

TEST_CASE("usb: transfers of the test's own") {
  Bench bench;
  bench.at(milliseconds(10), "transfers", {1, 0, 0xC0, 1, 0, 0, 0, 0, 200, 0});  // nobody there yet
  bench.at(milliseconds(300), "transfers", {2, 0, 0xC0, 1, 0, 0, 0, 0, 150, 0});
  bench.at(milliseconds(300), "transfers", {3, 0, 0x40, 0x77, 0, 0, 0, 0, 0, 0});
  bench.at(milliseconds(301), "transfers", {4, 1, 0x02, 'h', 'i'});
  bench.at(milliseconds(301), "transfers", {5, 1, 0x05, 0});
  bench.world.run_until(milliseconds(350));
  const std::vector<Frame> results = bench.sent("transfers");
  REQUIRE(results.size() == 5);
  CHECK(results[0] == Frame{1, 3});
  CHECK(results[1] == joined({{2, 0}, Frame(150, 7)}));
  CHECK(results[2] == Frame{3, 1});
  CHECK(results[3] == Frame{5, 3});
  CHECK(results[4] == Frame{4, 0});
  CHECK(bench.toy->terminal == Frame{'h', 'i'});
}

TEST_CASE("usb: a request of the test's that restarts an endpoint's toggle does so on both ends") {
  const Frame clear_halt_out{2, 0, 2, 1, 0, 0, 0x02, 0, 0, 0}, clear_halt_in{2, 0, 2, 1, 0, 0, 0x82, 0, 0, 0};
  const Frame set_interface{2, 0, 1, 11, 0, 0, 1, 0, 0, 0}, set_configuration{2, 0, 0, 9, 1, 0, 0, 0, 0, 0};
  for (const Frame& request : {clear_halt_out, clear_halt_in, set_interface, set_configuration}) {
    for (const Time apart : {Time{0}, milliseconds(1)}) {  // also when all wait for their turn together
      CAPTURE(static_cast<int>(request[3]));
      CAPTURE(static_cast<int>(request[6]));
      CAPTURE(apart);
      Bench bench;
      bench.at(milliseconds(300), "transfers", {1, 1, 0x02, 'a'});
      bench.world.at(milliseconds(300), 0, [&] { bench.toy->queue(bench.world, 2, {'x'}); });
      bench.at(milliseconds(302), "transfers", request);
      bench.at(milliseconds(302) + apart, "transfers", {3, 1, 0x02, 'b'});
      bench.at(milliseconds(302) + 2 * apart, "transfers", {4, 1, 0x02, 'c'});
      bench.world.at(milliseconds(302) + apart, 0, [&] { bench.toy->queue(bench.world, 2, {'y'}); });
      bench.world.run_until(milliseconds(350));
      std::vector<Frame> results = bench.sent("transfers");
      std::ranges::sort(results);  // other endpoints need not wait for the request
      CHECK(results == std::vector<Frame>{{1, 0}, {2, 0}, {3, 0}, {4, 0}});
      CHECK(bench.toy->terminal == Frame{'a', 'b', 'c'});
      CHECK(bench.sent("tty") == std::vector<Frame>{{'x'}, {'y'}});
    }
  }
}

TEST_CASE("usb: a device that leaves in the middle of a transfer ends it, once") {
  // At every point of a control transfer and a bulk one that follows it.
  for (Time after = 0; after < microseconds(900); after += 7'000) {
    CAPTURE(after);
    Bench bench;
    bench.at(milliseconds(300), "transfers", {1, 0, 0xC0, 1, 0, 0, 0, 0, 150, 0});
    bench.at(milliseconds(300), "transfers", {2, 1, 0x02, 'h', 'i'});
    bench.at(milliseconds(300), "disk", disk_request(512, {0x28, 0, 0, 0, 0, 1, 0, 0, 1, 0}));
    const bool pulled = after % 2'000 == 0;
    if (pulled) {
      bench.set(milliseconds(300) + after, 0, 0);
      bench.set(milliseconds(400), 0, 1);
    } else {
      bench.world.at(milliseconds(300) + after, 0, [&] { bench.toy->detach(bench.world); });
    }
    bench.at(milliseconds(800), "transfers", {3, 1, 0x02, '!'});
    bench.world.run_until(milliseconds(810));
    std::map<uint8_t, int> answers;
    for (const Frame& result : bench.sent("transfers")) ++answers[result.at(0)];
    CHECK(answers == std::map<uint8_t, int>{{1, 1}, {2, 1}, {3, 1}});
    CHECK(bench.sent("transfers").back() == Frame{3, 0});
    CHECK(bench.sent("disk").size() == 1);
    CHECK(bench.toy->terminal.back() == '!');
  }
}

TEST_CASE("usb: a device that leaves, or whose cable is pulled, comes back as new") {
  Bench bench;
  bench.world.at(milliseconds(300), 0, [&] { bench.toy->detach(bench.world); });  // and the host's power brings it back
  bench.set(milliseconds(700), 0, 0);
  bench.set(milliseconds(800), 0, 1);
  bench.world.run_until(milliseconds(1200));
  const std::string configured = "port attached\nport configured 2fe3:0001 Toys Trio\nport disk 8 blocks of 512\n";
  CHECK(bench.records("port") == configured + "port detached\n" + configured + "port unplugged\n" + configured);
}

TEST_CASE("usb: the bus suspends and resumes, by the host or the device") {
  Bench bench;
  bench.set(milliseconds(300), 1, 1);
  bench.set(milliseconds(400), 1, 0);
  bench.set(milliseconds(500), 1, 1);
  bench.world.at(milliseconds(600), 0, [&] { bench.toy->wake_host(bench.world); });
  bench.world.at(milliseconds(700), 0, [&] { bench.toy->queue(bench.world, 2, {'z'}); });
  bench.world.run_until(milliseconds(800));
  std::string port = bench.records("port");
  port = port.substr(port.find("port disk"));
  CHECK(port == "port disk 8 blocks of 512\nport suspended\nport resumed\nport suspended\nport woken\nport resumed\n");
  CHECK(bench.sent("tty") == std::vector<Frame>{{'z'}});
}

TEST_CASE("usb: a bus that is asked to suspend too early does so when it can") {
  Bench bench;
  bench.set(microseconds(10), 1, 1);
  bench.world.run_until(milliseconds(300));
  std::string port = bench.records("port");
  CHECK(port == "port attached\nport configured 2fe3:0001 Toys Trio\nport suspended\n");
  // While it resumes, too.
  bench.set(milliseconds(400), 1, 0);
  bench.set(milliseconds(405), 1, 1);
  bench.world.run_until(milliseconds(500));
  port = bench.records("port");
  CHECK(port.ends_with("port suspended\nport resumed\nport suspended\n"));
  bench.set(milliseconds(600), 1, 0);
  bench.set(milliseconds(700), 1, 0);
  bench.world.run_until(milliseconds(800));
  CHECK(bench.records("port") == port + "port resumed\nport disk 8 blocks of 512\n");  // which had to wait
}

TEST_CASE("usb: a broken descriptor fails the port after three attempts") {
  Bench bench;
  bench.toy->broken_configuration = true;
  bench.world.run_until(milliseconds(1500));
  const std::string failed = "port failed: configuration descriptor\n";
  CHECK(bench.records("port") == "port attached\n" + failed + failed + failed);
  CHECK(bench.port(2) == static_cast<uint32_t>(UsbState::Failed));
}

TEST_CASE("usb: lost packets are sent again, and nothing arrives twice") {
  for (const std::string fault : {"drop", "corrupt"}) {
    Bench bench("seed = 3\nfaults = [{ kind = \"" + fault + "\", probability = 0.03 }]\n");
    Frame all;
    for (uint8_t i = 0; i < 100; ++i) {
      bench.at(milliseconds(600 + i), "tty", {i, 1, 2});
      all.insert(all.end(), {i, 1, 2});
    }
    bench.world.run_until(milliseconds(900));
    CHECK(bench.toy->terminal == all);
    CHECK(std::ranges::any_of(bench.world.trace().records(), [](const TraceRecord& r) { return r.label == "drop"; }));
  }
}

TEST_CASE("usb: a capture has the transfers as usbmon does") {
  Bench bench;
  bench.world.run_until(milliseconds(300));
  const PacketCapture capture(bench.scenario);
  std::string first;
  for (const TraceRecord& r : bench.world.trace().records()) {
    if (first.empty()) first = capture.packet(r);
  }
  // Two enhanced packet blocks: the request without data, and its result with 18 bytes.
  const size_t header = 28, event = 64, end = 4;
  REQUIRE(first.size() == 2 * (header + event + end) + 20);
  const std::string submitted = first.substr(header, event), completed = first.substr(2 * header + event + end, event);
  CHECK(submitted[8] == 'S');
  CHECK(completed[8] == 'C');
  CHECK(submitted.substr(0, 8) == completed.substr(0, 8));
  CHECK(submitted.substr(9, 2) == "\x02\x80");
  CHECK(submitted.substr(14, 2) == std::string("\0<", 2));
  CHECK(completed.substr(14, 2) == std::string("-\0", 2));
  CHECK(submitted.substr(40, 8) == std::string("\x80\x06\x00\x01\x00\x00\x40\x00", 8));
  CHECK(completed[32] == 18);
}

TEST_CASE("usb: the parser says what is wrong with a cable") {
  const auto error = [](const std::string& text) {
    try {
      parse_scenario(text, "usb.toml");
    } catch (const std::exception& e) {
      return std::string(e.what());
    }
    return std::string();
  };
  CHECK(error(kCable + "[[usb]]\nname = \"pc2\"\ndevice = \"toy.usb\"\n").find("toy.usb is on another wire") != std::string::npos);
  CHECK(error(kCable + "faults = [{ kind = \"flip\" }]\n").find("use drop or corrupt") != std::string::npos);
  CHECK(error(kCable + "speed = 1\n").find("speed") != std::string::npos);
}

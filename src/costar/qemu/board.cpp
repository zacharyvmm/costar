#include "costar/qemu/board.hpp"

#include <dlfcn.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <format>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <utility>

#include "costar/qemu/protocol.h"

namespace costar::qemu {

namespace fs = std::filesystem;

namespace {

// The plugin's own limit on time: QEMU's clocks are signed.
constexpr Time kLastHorizon = INT64_MAX;

[[noreturn]] void throw_errno(const std::string& what) {
  throw std::system_error(errno, std::generic_category(), what);
}

// A file with no name, which goes when its last user does.
Fd unnamed_file() {
  const std::string directory = fs::temp_directory_path().string();
  Fd file(open(directory.c_str(), O_TMPFILE | O_RDWR | O_CLOEXEC, 0600));
  if (file.get() >= 0) return file;
  std::string name = directory + "/costar-drive-XXXXXX";  // a filesystem without O_TMPFILE
  file = Fd(mkostemp(name.data(), O_CLOEXEC));
  if (file.get() < 0) throw_errno("a temporary file in " + directory);
  unlink(name.c_str());
  return file;
}

// A private copy of a disk image.  Holes stay holes: images are mostly empty.
Fd copy_drive(const fs::path& path) {
  const Fd from(open(path.c_str(), O_RDONLY | O_CLOEXEC));
  struct stat info{};
  if (from.get() < 0 || fstat(from.get(), &info) != 0) throw_errno("cannot read " + path.string());
  Fd to = unnamed_file();
  if (ftruncate(to.get(), info.st_size) != 0) throw_errno("copying " + path.string());
  off_t start = 0;
  while ((start = lseek(from.get(), start, SEEK_DATA)) >= 0) {
    const off_t end = lseek(from.get(), start, SEEK_HOLE);
    std::vector<char> block(size_t{1} << 20);
    while (start < end) {
      const size_t wanted = std::min<size_t>(block.size(), static_cast<size_t>(end - start));
      const ssize_t n = pread(from.get(), block.data(), wanted, start);
      if (n <= 0) throw_errno("cannot read " + path.string());
      const ssize_t written = pwrite(to.get(), block.data(), static_cast<size_t>(n), start);
      if (written <= 0) {
        throw_errno("copying " + path.string() + " to " + fs::temp_directory_path().string() + " ($TMPDIR)");
      }
      start += written;
    }
  }
  if (errno != ENXIO) throw_errno("copying " + path.string());  // ENXIO: no data after `start`
  return to;
}

// costar's plugin: $COSTAR_QEMU_PLUGIN, or where costar was built or
// installed.
fs::path find_plugin() {
  if (const char* path = std::getenv("COSTAR_QEMU_PLUGIN")) return path;
  std::vector<fs::path> candidates;
  Dl_info self{};
  if (dladdr(reinterpret_cast<void*>(&find_binary), &self) != 0 && self.dli_fname != nullptr) {
    std::error_code error;
    const fs::path program = fs::canonical(self.dli_fname, error);
    candidates.push_back(program.parent_path() / COSTAR_QEMU_PLUGIN_NAME);
    candidates.push_back(program.parent_path().parent_path() / COSTAR_QEMU_PLUGIN_DIR / COSTAR_QEMU_PLUGIN_NAME);
  }
  candidates.push_back(COSTAR_QEMU_PLUGIN_BUILT);
  for (const fs::path& candidate : candidates) {
    if (fs::is_regular_file(candidate)) return candidate;
  }
  const bool left_out = std::string_view(COSTAR_QEMU_PLUGIN_BUILT).empty();
  throw std::runtime_error(std::format("costar's QEMU plugin, {}, {}: set $COSTAR_QEMU_PLUGIN to its path",
                                       COSTAR_QEMU_PLUGIN_NAME,
                                       left_out ? "was left out of this build" : "isn't next to costar"));
}

// Whether it says that it is a version before 9.0.  One that says nothing, or
// something else, isn't.
bool is_too_old(const fs::path& binary) {
  std::string quoted = "'";
  for (const char c : binary.string()) quoted += c == '\'' ? std::string("'\\''") : std::string(1, c);
  FILE* output = popen((quoted + "' --version 2>/dev/null").c_str(), "r");
  if (output == nullptr) return false;
  int major = 0;
  const bool answered = std::fscanf(output, "QEMU emulator version %d", &major) == 1;
  pclose(output);
  return answered && major < 9;
}

// `text` as the value of a QEMU option, where a comma separates options.
std::string option_value(std::string_view text) {
  std::string out;
  for (const char c : text) {
    out += c;
    if (c == ',') out += c;
  }
  return out;
}

// costar's own environment, with a library loaded before all others.
std::vector<std::string> environment_preloading(const std::string& library) {
  constexpr std::string_view kPreload = "LD_PRELOAD=";
  std::vector<std::string> out;
  std::string preload = std::string(kPreload) + library;
  for (char** variable = environ; *variable != nullptr; ++variable) {
    const std::string_view text = *variable;
    if (text.starts_with(kPreload)) {
      preload += ":" + std::string(text.substr(kPreload.size()));
    } else {
      out.emplace_back(text);
    }
  }
  out.push_back(std::move(preload));
  return out;
}

std::string descriptor_path(int fd) { return std::format("/proc/self/fd/{}", fd); }

// Locally administered, and different for every device of every machine.
std::string made_up_mac(const std::string& machine, const std::string& device) {
  uint32_t hash = 0x811c9dc5;
  for (const char c : machine + "." + device) hash = (hash ^ static_cast<uint8_t>(c)) * 0x01000193;
  return std::format("52:54:{:02x}:{:02x}:{:02x}:{:02x}", hash >> 24, hash >> 16 & 0xff, hash >> 8 & 0xff,
                     hash & 0xff);
}

size_t padded(size_t size) { return (size + 7) & ~size_t{7}; }

}  // namespace

fs::path find_binary(const Spec& spec) {
  if (!spec.binary.empty()) return spec.binary;
  const std::string name = "qemu-system-" + spec.system;
  std::string directories;
  if (const char* own = std::getenv("COSTAR_QEMU_DIR")) directories = std::string(own) + ":";
  if (const char* path = std::getenv("PATH")) directories += path;
  for (size_t start = 0; start <= directories.size();) {
    const size_t end = std::min(directories.find(':', start), directories.size());
    const fs::path candidate = fs::path(directories.substr(start, end - start)) / name;
    if (end > start && access(candidate.c_str(), X_OK) == 0) return candidate;
    start = end + 1;
  }
  throw std::runtime_error(name + " is not in $COSTAR_QEMU_DIR or $PATH: install QEMU 9.0 or later");
}

Board::Board(Spec spec, std::string name) : spec_(std::move(spec)), name_(std::move(name)) {
  for (const Drive& drive : spec_.drives) {
    Fd file = drive.readonly ? Fd(open(drive.file.c_str(), O_RDONLY | O_CLOEXEC)) : copy_drive(drive.file);
    if (file.get() < 0) throw_errno("cannot read " + drive.file.string());
    drives_.push_back(std::move(file));
  }
}

Board::~Board() = default;

// ── Power ─────────────────────────────────────────────────────────────

void Board::power_on(Time now) {
  power_off();
  powered_on_at_ = now_ = now;

  int ends[2];
  if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, ends) != 0) throw_errno("a socket pair for QEMU");
  socket_ = Fd(ends[0]);
  std::vector<Fd> inherited;
  inherited.push_back(Fd(ends[1]));
  const fs::path plugin = find_plugin();
  const std::vector<std::string> argv = command(plugin, ends[1], inherited);
  // Preloaded by descriptor, as LD_PRELOAD can't quote a path.
  inherited.push_back(Fd(open(plugin.c_str(), O_RDONLY | O_CLOEXEC)));
  if (inherited.back().get() < 0) throw_errno("cannot read " + plugin.string());
  const std::vector<std::string> environment = environment_preloading(descriptor_path(inherited.back().get()));
  std::vector<int> numbers;
  for (const Fd& fd : inherited) numbers.push_back(fd.get());
  for (const Fd& drive : drives_) numbers.push_back(drive.get());
  process_ = std::make_unique<Process>(argv, environment, numbers);
  inherited.clear();  // so that the socket ends when QEMU does

  read_report();  // it's held before its first instruction
}

void Board::power_off() {
  process_.reset();
  socket_ = Fd();
  inputs_.clear();
  outputs_.clear();
  ending_.reset();
  next_event_ = asleep_since_ = 0;
  settling_points_ = 0;
  fingerprint_ = 0;
}

// QEMU's command line.  Descriptors made for it are added to `inherited`.
std::vector<std::string> Board::command(const fs::path& plugin, int socket, std::vector<Fd>& inherited) const {
  std::string plugin_option = std::format("file={},socket={},quantum={}", option_value(plugin.string()), socket,
                                          spec_.quantum);
  std::vector<std::string> devices;
  const auto add = [&devices](std::string option, std::string value) {
    devices.push_back(std::move(option));
    devices.push_back(std::move(value));
  };

  bool has_virtio_serial = false;
  for (size_t i = 0; i < spec_.attachments.size(); ++i) {
    const Attachment& attachment = spec_.attachments[i];
    const std::string id = std::format("costar{}", i);
    switch (attachment.kind) {
      case Attachment::Kind::Serial:
      case Attachment::Kind::PciSerial:
      case Attachment::Kind::VirtioSerial: {
        // The guest's output goes to a file in memory, which never makes it
        // wait.  The plugin empties it, and gives the guest its input.
        const int output = memfd_create("costar-serial", MFD_CLOEXEC);
        if (output < 0) throw_errno("a file in memory");
        inherited.push_back(Fd(output));
        add("-chardev", std::format("file,id={},path={},append=on", id, descriptor_path(output)));
        plugin_option += std::format(",device=serial:{}:{}", id, output);
        if (attachment.kind == Attachment::Kind::Serial) add("-serial", "chardev:" + id);
        if (attachment.kind == Attachment::Kind::PciSerial) add("-device", "pci-serial,chardev=" + id);
        if (attachment.kind == Attachment::Kind::VirtioSerial) {
          if (!std::exchange(has_virtio_serial, true)) add("-device", "virtio-serial-pci,id=costar-virtio-serial");
          add("-device", std::format("virtserialport,chardev={},name={}", id, option_value(attachment.device)));
        }
        break;
      }
      case Attachment::Kind::Net: {
        int ends[2];
        if (socketpair(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0, ends) != 0) throw_errno("a socket pair for QEMU");
        inherited.push_back(Fd(ends[0]));
        inherited.push_back(Fd(ends[1]));
        add("-netdev", std::format("dgram,id={},local.type=fd,local.str={}", id, ends[0]));
        const std::string mac = attachment.mac.empty() ? made_up_mac(name_, attachment.device) : attachment.mac;
        const bool on_pci = attachment.model.ends_with("-pci");
        add("-device", std::format("{},netdev={},mac={}{}", attachment.model, id, mac, on_pci ? ",romfile=" : ""));
        plugin_option += std::format(",device=net:{}:{}", id, ends[1]);
        break;
      }
      case Attachment::Kind::Can: {
        const std::string property = attachment.model == "ctucan_pci" ? "canbus0" : "canbus";
        add("-object", "can-bus,id=" + id);
        add("-device", std::format("{},{}={}", attachment.model, property, id));
        plugin_option += std::format(",device=can:{}", id);
        break;
      }
      case Attachment::Kind::Gpio: plugin_option += std::format(",device=gpio:{}", attachment.model); break;
    }
  }
  for (size_t i = 0; i < spec_.drives.size(); ++i) {
    const Drive& drive = spec_.drives[i];
    const bool flash = drive.device == "pflash";
    add("-drive", std::format("file={},format={},if={},id=drive{}{}", descriptor_path(drives_[i].get()), drive.format,
                              flash ? "pflash" : "none", i, drive.readonly ? ",readonly=on" : ""));
    if (!flash) add("-device", std::format("{},drive=drive{}", drive.device, i));
  }

  std::vector<std::string> out{find_binary(spec_).string(), "-nodefaults", "-no-user-config", "-display", "none",
                               "-M", spec_.machine, "-smp", std::to_string(spec_.cpus), "-m",
                               std::format("{}M", spec_.memory_mb)};
  const auto add_if = [&out](const std::string& option, const std::string& value) {
    if (value.empty()) return;
    out.push_back(option);
    out.push_back(value);
  };
  add_if("-cpu", spec_.cpu);
  add_if("-kernel", spec_.kernel.value_or("").string());
  add_if("-dtb", spec_.dtb.value_or("").string());
  add_if("-initrd", spec_.initrd.value_or("").string());
  add_if("-bios", spec_.bios.value_or("").string());
  add_if("-append", spec_.append);
  // Virtual time only: instructions, and a clock and random numbers that
  // start the same on every run.  Disk requests one at a time (see the
  // plugin).  A guest that resets ends QEMU, and costar starts it again.
  out.insert(out.end(), {"-accel", "tcg,thread=single", "-icount",
                         std::format("shift={},sleep=off", spec_.icount_shift), "-rtc",
                         std::format("base={},clock=vm", spec_.clock_base), "-seed", std::to_string(spec_.seed),
                         "-object", "main-loop,id=costar-main-loop,thread-pool-min=1,thread-pool-max=1",
                         "-action", "reboot=shutdown,shutdown=poweroff,panic=shutdown", "-global",
                         "virtio-pci.ioeventfd=off", "-global", "virtio-mmio.ioeventfd=off", "-plugin", plugin_option});
  out.insert(out.end(), devices.begin(), devices.end());
  out.insert(out.end(), spec_.args.begin(), spec_.args.end());
  return out;
}

// ── Running ───────────────────────────────────────────────────────────

void Board::run(Time horizon) {
  if (!alive()) return;
  exchange(std::max(horizon, now_));
}

void Board::send(size_t attachment, const Frame& frame) {
  if (alive()) queue_input(attachment, frame.data(), frame.size());
}

void Board::set_levels(size_t attachment, uint32_t levels) {
  const costar_qemu_levels data{levels};
  if (alive()) queue_input(attachment, reinterpret_cast<const uint8_t*>(&data), sizeof(data));
}

void Board::queue_input(size_t attachment, const uint8_t* data, size_t size) {
  const costar_qemu_record record{static_cast<uint32_t>(attachment), static_cast<uint32_t>(size)};
  const auto* header = reinterpret_cast<const uint8_t*>(&record);
  inputs_.insert(inputs_.end(), header, header + sizeof(record));
  inputs_.insert(inputs_.end(), data, data + size);
  inputs_.resize(padded(inputs_.size()));
  next_event_ = now_;
}

void Board::exchange(Time horizon) {
  const costar_qemu_grant grant{.horizon = std::min(horizon - powered_on_at_, kLastHorizon),
                                .payload = static_cast<uint32_t>(inputs_.size()),
                                .reserved = 0};
  write_all(&grant, sizeof(grant));
  write_all(inputs_.data(), inputs_.size());
  inputs_.clear();
  read_report();
}

void Board::read_report() {
  costar_qemu_report report{};
  read_all(&report, sizeof(report));
  if (report.protocol != COSTAR_QEMU_PROTOCOL) fail("costar's QEMU plugin is of another version of costar");
  std::vector<uint8_t> payload(report.payload);
  read_all(payload.data(), payload.size());
  if (report.state == COSTAR_QEMU_FAILED) fail(std::string(payload.begin(), payload.end()));

  now_ = time_add(powered_on_at_, report.now);
  next_event_ = report.next == UINT64_MAX ? kNever : time_add(powered_on_at_, report.next);
  asleep_since_ = time_add(powered_on_at_, report.asleep_since);
  settling_points_ = report.settling_points;
  fingerprint_ = report.fingerprint;
  for (size_t at = 0; at < payload.size();) {
    costar_qemu_record record;
    std::memcpy(&record, payload.data() + at, sizeof(record));
    at += sizeof(record);
    Output output{.attachment = record.device, .frame = {}};
    if (spec_.attachments.at(record.device).kind == Attachment::Kind::Gpio) {
      std::memcpy(&output.levels, payload.data() + at, sizeof(output.levels));
    } else {
      output.frame.assign(payload.begin() + static_cast<ptrdiff_t>(at),
                          payload.begin() + static_cast<ptrdiff_t>(at + record.size));
    }
    outputs_.push_back(std::move(output));
    at += padded(record.size);
  }

  if (report.state != COSTAR_QEMU_ENDED) return;
  if (report.cause == COSTAR_QEMU_HOST) fail("something on the host ended it");
  ending_ = report.cause == COSTAR_QEMU_RESET   ? Ending::Reset
            : report.cause == COSTAR_QEMU_PANIC ? Ending::Panic
                                                : Ending::PowerOff;
  // Let it write its drives' caches.
  if (!process_->wait(spec_.patience)) fail("it didn't end after the guest did");
}

// ── The socket ────────────────────────────────────────────────────────

void Board::write_all(const void* data, size_t size) {
  const auto* at = static_cast<const uint8_t*>(data);
  while (size > 0) {
    const ssize_t n = ::send(socket_.get(), at, size, MSG_NOSIGNAL);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) fail("");
    at += n;
    size -= static_cast<size_t>(n);
  }
}

void Board::read_all(void* data, size_t size) {
  auto* at = static_cast<uint8_t*>(data);
  while (size > 0) {
    const ssize_t n = recv(socket_.get(), at, size, MSG_DONTWAIT);
    if (n < 0 && errno == EINTR) continue;
    if (n < 0 && errno == EAGAIN) {
      pollfd readable{socket_.get(), POLLIN, 0};
      const auto patience = std::chrono::milliseconds(spec_.patience).count();
      if (poll(&readable, 1, static_cast<int>(patience)) == 0) {
        fail(std::format("no answer in {} s of real time, {} ns into its run: a very slow host, or a run too long for "
                         "its reply_timeout_s", spec_.patience.count(), now_ - powered_on_at_));
      }
      continue;
    }
    if (n <= 0) fail("");
    at += n;
    size -= static_cast<size_t>(n);
  }
}

// `what`, or, if empty, that QEMU ended by itself; with what QEMU said.
void Board::fail(const std::string& what) {
  std::string message = "QEMU: " + what;
  if (what.empty()) {
    const std::optional<std::string> ending = process_->wait(std::chrono::seconds(5));
    message = "QEMU ended: " + ending.value_or("it closed its socket");
    if (now_ == powered_on_at_ && is_too_old(find_binary(spec_))) message += "\ncostar needs QEMU 9.0 or later";
  }
  if (const std::string errors = process_->errors(); !errors.empty()) message += "\n" + errors;
  power_off();
  throw std::runtime_error(message);
}

}  // namespace costar::qemu

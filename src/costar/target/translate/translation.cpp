#include "costar/target/translate/translation.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <format>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <utility>

#include "costar/os.hpp"
#include "costar/target/translate/compiler.hpp"
#include "costar/target/translate/digest.hpp"

namespace costar::target::translate {

namespace fs = std::filesystem;

namespace {

// Interpreting takes a second for some of these, and compiling a few.
constexpr uint64_t kWorthTranslating = 100'000'000;

// All that the generated code depends on.
std::string digest_of(const ElfImage& firmware, const Frontend& frontend) {
  Digest digest;
  digest.add(translator_digest());
  digest.add(frontend.configuration());
  // Not only its key: a library is of no use on another kind of host.
#if defined(__x86_64__)
  digest.add("x86-64");
#elif defined(__aarch64__)
  digest.add("arm64");
#else
  digest.add("other");
#endif
#if defined(_WIN32)
  digest.add("windows");
#elif defined(__APPLE__)
  digest.add("macos");
#else
  digest.add("linux");
#endif
  for (const ElfImage::Segment& segment : firmware.segments) {
    digest.add(segment.address).add(uint32_t{segment.executable}).add(static_cast<uint32_t>(segment.bytes.size()));
    digest.add(std::span<const uint8_t>(segment.bytes));
  }
  for (const ElfImage::Symbol& symbol : firmware.symbols) {
    if (symbol.kind == ElfImage::Symbol::Kind::Function) digest.add(symbol.address).add(symbol.size);
  }
  return digest.hex();
}

}  // namespace

std::optional<Mode> parse_mode(std::string_view text) {
  if (text == "off") return Mode::Off;
  if (text == "auto") return Mode::Auto;
  if (text == "wait") return Mode::Wait;
  return std::nullopt;
}

std::shared_ptr<Translation> Translation::of(const ElfImage& firmware, std::string_view name,
                                             std::shared_ptr<const Frontend> frontend, Mode mode) {
  if (mode == Mode::Off || frontend == nullptr) return nullptr;
  static std::mutex mutex;
  static std::map<std::string, std::weak_ptr<Translation>> all;
  std::shared_ptr<Translation> translation;
  {
    std::unique_ptr<Translation> made(new Translation(firmware, name, std::move(frontend)));
    const std::lock_guard lock(mutex);
    std::weak_ptr<Translation>& known = all[made->source_digest_];
    translation = known.lock();
    if (translation == nullptr) {
      made->look_in_cache();
      translation = std::move(made);
      known = translation;
    }
  }
  if (mode == Mode::Wait) translation->finish();
  return translation;
}

Translation::Translation(const ElfImage& firmware, std::string_view name, std::shared_ptr<const Frontend> frontend)
    : name_(name), frontend_(std::move(frontend)), firmware_(firmware), source_digest_(digest_of(firmware_, *frontend_)) {}

Translation::~Translation() {
  stop_ = true;
  if (worker_.joinable()) worker_.join();
}

// ── For the machines ──────────────────────────────────────────────────

std::shared_ptr<const Library> Translation::poll(uint64_t instructions) {
  const State state = state_;
  if (state == State::Failed || state == State::Working) return nullptr;
  if (state == State::NotStarted) {
    if (interpreted_.fetch_add(instructions) + instructions < kWorthTranslating) return nullptr;
    // Half of the host is for simulating.
    const std::lock_guard lock(mutex_);
    if (state_ != State::NotStarted) return nullptr;
    state_ = State::Working;
    worker_ = std::thread([this] { work(std::max(1u, std::thread::hardware_concurrency() / 2)); });
    return nullptr;
  }
  const std::lock_guard lock(mutex_);
  return library_;
}

void Translation::finish() {
  std::unique_lock lock(mutex_);
  if (state_ == State::NotStarted) {
    state_ = State::Working;
    worker_ = std::thread([this] { work(std::max(1u, std::thread::hardware_concurrency())); });
  }
  lock.unlock();
  while (state_ == State::Working) state_.wait(State::Working);
}

std::string Translation::failure() const {
  const std::lock_guard lock(mutex_);
  return failure_;
}

// ── Making it ─────────────────────────────────────────────────────────

void Translation::look_in_cache() {
  try {
    const std::optional<Compiler> compiler = Compiler::find();
    if (load({source_digest_, compiler ? compiler->digest() : ""})) state_ = State::Ready;
  } catch (const std::exception&) {
    // Said by make(), if it comes to that.
  }
}

bool Translation::load(const CacheKey& key) {
  std::shared_ptr<void> loaded = Cache().load(key);
  if (loaded == nullptr) return false;
  const auto* table = static_cast<const LibraryTable*>(os::library_symbol(loaded.get(), "costar_translation"));
  if (table == nullptr || table->key != source_digest_) return false;
  auto library = std::make_shared<Library>();
  library->table = table;
  library->loaded = std::move(loaded);
  std::ranges::copy_if(firmware_.segments, std::back_inserter(library->code), &ElfImage::Segment::executable);
  const std::lock_guard lock(mutex_);
  library_ = std::move(library);
  return true;
}

void Translation::work(unsigned jobs) {
  State end = State::Failed;
  try {
    make(jobs);
    end = State::Ready;
  } catch (const std::exception& error) {
    if (!stop_) fail(error.what());
  }
  state_ = end;
  state_.notify_all();
}

void Translation::make(unsigned jobs) {
  const auto is_function = [](const ElfImage::Symbol& symbol) { return symbol.kind == ElfImage::Symbol::Kind::Function; };
  if (std::ranges::none_of(firmware_.symbols, is_function)) {
    throw std::runtime_error("it has no symbols, which say where its functions are (it was stripped)");
  }
  const std::optional<Compiler> compiler = Compiler::find();
  if (!compiler) throw std::runtime_error("there is no C++ compiler (install one, or set COSTAR_CXX)");
  const Cache cache;
  const CacheKey key{source_digest_, compiler->digest()};

  // Another process may be at it.
  std::optional<host::FileLock> lock;
  while (!(lock = cache.try_lock(key))) {
    if (stop_) throw std::runtime_error("stopped");
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  if (load(key)) return;

  const Source source = translate(firmware_, *frontend_, source_digest_);
  if (source.files.empty()) throw std::runtime_error("none of its functions is where it runs");
  const fs::path directory = cache.work(key);
  if (!host::make_private_directory(directory)) throw std::runtime_error("cannot write to " + directory.string());
  const std::optional<fs::path> library = compiler->compile(source.files, directory, jobs, stop_);
  if (!library) throw std::runtime_error("stopped");
  cache.store(key, *library);
  if (!load(key)) throw std::runtime_error("what " + compiler->name() + " made can't be loaded here");
  instructions_ = source.instructions;
}

void Translation::fail(const std::string& reason) {
  {
    const std::lock_guard lock(mutex_);
    failure_ = reason;
  }
  // Once, however many machines and scenarios have this firmware.
  static std::mutex mutex;
  static std::set<std::string> said;
  const std::string message = std::format("costar: {} runs slower than it could, in the interpreter: {}\n", name_, reason);
  const std::lock_guard lock(mutex);
  if (said.insert(message).second) std::fputs(message.c_str(), stderr);
}

}  // namespace costar::target::translate

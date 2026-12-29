#include "costar/target/coverage.hpp"

#include <algorithm>
#include <format>
#include <map>

#include "costar/target/state_io.hpp"

namespace costar::target {

namespace {

struct Branch {
  uint32_t address;
  uint64_t went_on, jumped;
  bool reached;
};
struct Line {
  uint64_t count = 0;
  std::vector<Branch> branches;
};
struct Function {
  uint32_t line;
  uint64_t count;
};
struct File {
  std::map<uint32_t, Line> lines;
  std::map<std::string, Function> functions;
};

// Constants between the instructions, by the mapping symbols of the Arm and
// RISC-V ABIs: $d starts data; $t, $a and $x instructions.
std::vector<std::pair<uint32_t, bool>> data_marks(const ElfImage& firmware) {
  std::vector<std::pair<uint32_t, bool>> marks;
  for (const ElfImage::Symbol& symbol : firmware.symbols) {
    const bool is_mark = symbol.name.size() >= 2 && symbol.name[0] == '$' && std::string_view("dtax").find(symbol.name[1]) != std::string_view::npos;
    if (is_mark) marks.emplace_back(symbol.address, symbol.name[1] == 'd');
  }
  return marks;
}

bool is_data(const std::vector<std::pair<uint32_t, bool>>& marks, uint32_t address) {
  const auto after = std::ranges::upper_bound(marks, address, {}, &std::pair<uint32_t, bool>::first);
  return after != marks.begin() && std::prev(after)->second;
}

void write_file(std::ostream& out, const std::string& path, const File& file) {
  const auto reached = [](const auto& items) {
    return std::ranges::count_if(items, [](const auto& item) { return item.second.count != 0; });
  };
  out << "TN:\nSF:" << path << '\n';
  for (const auto& [name, function] : file.functions) out << std::format("FN:{},{}\n", function.line, name);
  for (const auto& [name, function] : file.functions) out << std::format("FNDA:{},{}\n", function.count, name);
  out << std::format("FNF:{}\nFNH:{}\n", file.functions.size(), reached(file.functions));

  size_t branches = 0, taken = 0;
  for (const auto& [number, line] : file.lines) {
    unsigned index = 0;
    for (const Branch& branch : line.branches) {
      for (const uint64_t count : {branch.went_on, branch.jumped}) {
        out << std::format("BRDA:{},0,{},{}\n", number, index++, branch.reached ? std::to_string(count) : "-");
        ++branches;
        taken += count != 0;
      }
    }
  }
  if (branches != 0) out << std::format("BRF:{}\nBRH:{}\n", branches, taken);
  for (const auto& [number, line] : file.lines) out << std::format("DA:{},{}\n", number, line.count);
  out << std::format("LF:{}\nLH:{}\nend_of_record\n", file.lines.size(), reached(file.lines));
}

}  // namespace

InstructionShape shape_of(std::span<const uint8_t> code, uint16_t machine) {
  const auto half = [&](size_t at) { return at + 1 < code.size() ? static_cast<uint32_t>(code[at] | code[at + 1] << 8) : 0; };
  const uint32_t first = half(0), second = half(2);
  if (machine == ElfImage::kRiscv) {
    const bool compressed = (first & 3) != 3;
    const bool branches = compressed ? (first & 3) == 1 && first >> 14 == 3 : (first & 0x7F) == 0x63;  // c.beqz, c.bnez; B-type
    return {compressed ? 2u : 4u, branches};
  }
  const auto is_condition = [](uint32_t code) { return code < 14; };  // 14 and 15 are always, or other instructions
  if (first < 0xE800) {
    const bool conditional = first >> 12 == 0xD && is_condition(first >> 8 & 0xF);
    const bool compares_with_zero = (first & 0xF500) == 0xB100;
    return {2, conditional || compares_with_zero};
  }
  return {4, (first & 0xF800) == 0xF000 && (second & 0xD000) == 0x8000 && is_condition(first >> 6 & 0xF)};
}

// ── Coverage ──────────────────────────────────────────────────────────

void Coverage::select_page(uint32_t number) {
  std::unique_ptr<Page>& page = pages_[number];
  if (page == nullptr) page = std::make_unique<Page>();
  page_ = page.get();
  page_number_ = number;
}

Coverage::Counts Coverage::counts(uint32_t pc) const {
  const auto page = pages_.find(pc / (2 * kSlots));
  return page == pages_.end() ? Counts{} : (*page->second)[pc / 2 % kSlots];
}

uint64_t Coverage::count(uint32_t pc) const { return counts(pc).executed; }

void Coverage::add(const Coverage& other) {
  for (const auto& [number, page] : other.pages_) {
    select_page(number);
    for (uint32_t slot = 0; slot < kSlots; ++slot) (*page_)[slot] += (*page)[slot];
  }
}

// Only what was executed: most of a page rarely is.
std::vector<uint8_t> Coverage::save() const {
  std::map<uint32_t, Counts> executed;
  for (const auto& [number, page] : pages_) {
    for (uint32_t slot = 0; slot < kSlots; ++slot) {
      if ((*page)[slot].executed != 0) executed.emplace(number * kSlots + slot, (*page)[slot]);
    }
  }
  StateIo io;
  io(executed);
  return io.take();
}

void Coverage::add(std::span<const uint8_t> saved) {
  std::map<uint32_t, Counts> executed;
  StateIo io(saved);
  io(executed);
  for (const auto& [place, counts] : executed) page_of(2 * place)[place % kSlots] += counts;
}

void Coverage::write_lcov(std::ostream& out, const ElfImage& firmware, const LineTable& lines) const {
  const auto marks = data_marks(firmware);
  std::map<std::string, File> files;  // sorted: the report must not depend on hashes
  for (const LineTable::Code& code : lines.code) {
    for (uint32_t offset = 0; offset + 1 < code.bytes.size();) {
      const uint32_t address = code.address + offset;
      if (is_data(marks, address)) {
        offset += 2;
        continue;
      }
      const InstructionShape shape = shape_of(std::span(code.bytes).subspan(offset), firmware.machine);
      offset += shape.length;
      const LineTable::Row* row = lines.at(address);
      if (row == nullptr || row->line == 0) continue;
      const Counts counted = counts(address);
      Line& line = files[lines.files[row->file]].lines[row->line];
      line.count = std::max(line.count, counted.executed);
      if (!shape.conditional_branch) continue;
      const uint64_t went_on = shape.length == 2 ? counted.next_after_2 : counted.next_after_4;
      line.branches.push_back({address, went_on, counted.executed - went_on, counted.executed != 0});
    }
  }
  for (const ElfImage::Symbol& symbol : firmware.symbols) {
    if (symbol.kind != ElfImage::Symbol::Kind::Function) continue;
    const LineTable::Row* row = lines.at(symbol.address);
    if (row == nullptr || row->line == 0) continue;
    const auto [function, is_new] = files[lines.files[row->file]].functions.try_emplace(symbol.name, Function{row->line, 0});
    function->second.count += count(symbol.address);  // static ones can share a name
  }
  for (const auto& [path, file] : files) write_file(out, path, file);
}

// ── Trace ─────────────────────────────────────────────────────────────

void ExecutionTrace::executed(uint32_t pc, uint32_t next) {
  if (run_ && pc != behind_) end_run();
  if (!run_) run_ = Run{.started = system_.core(core_).cycles() - 1, .first = pc, .last = pc, .times = 1};
  run_->last = pc;
  const uint32_t half = system_.bus(core_).peek(pc, 2).value_or(0);
  const std::array code{static_cast<uint8_t>(half), static_cast<uint8_t>(half >> 8)};
  behind_ = pc + shape_of(code, system_.firmware().machine).length;
  if (next != behind_) end_run();
}

void ExecutionTrace::end_run() {
  if (repeated_ && repeated_->first == run_->first && repeated_->last == run_->last) {
    ++repeated_->times;
  } else {
    if (repeated_) write(*repeated_);
    repeated_ = run_;
  }
  run_.reset();
}

void ExecutionTrace::finish() {
  if (run_) end_run();
  if (repeated_) write(*repeated_);
  repeated_.reset();
}

void ExecutionTrace::write(const Run& run) {
  if (system_.cores() > 1) out_ << system_.core_name(core_) << ' ';
  out_ << std::format("{} {:08x}-{:08x}", run.started, run.first, run.last);
  if (const ElfImage::Symbol* symbol = system_.firmware().at(run.first)) {
    out_ << std::format(" {}+0x{:x}", symbol->name, run.first - symbol->address);
  }
  if (const LineTable::Row* row = lines_.at(run.first); row != nullptr && row->line != 0) {
    out_ << std::format(" {}:{}", lines_.files[row->file], row->line);
  }
  if (run.times > 1) out_ << std::format(" x{}", run.times);
  out_ << '\n';
}

}  // namespace costar::target

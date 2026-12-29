#include "costar/target/svd.hpp"

#include <algorithm>
#include <cctype>
#include <format>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <mutex>
#include <optional>
#include <stdexcept>

namespace costar::target {

namespace {

// ── XML ───────────────────────────────────────────────────────────────
//
// As much as SVD files use: elements, attributes and text.  Comments,
// declarations and namespaces are skipped.

struct Element {
  std::string name;
  std::vector<std::pair<std::string, std::string>> attributes = {};
  std::string text = {};
  std::vector<Element> children = {};

  const Element* child(std::string_view wanted) const {
    const auto found = std::ranges::find(children, wanted, &Element::name);
    return found == children.end() ? nullptr : &*found;
  }
  std::optional<std::string> value(std::string_view wanted) const {
    const Element* found = child(wanted);
    return found == nullptr ? std::nullopt : std::optional(found->text);
  }
  std::string attribute(std::string_view wanted) const {
    for (const auto& [key, value] : attributes) {
      if (key == wanted) return value;
    }
    return {};
  }
};

class XmlReader {
 public:
  XmlReader(std::string_view text, const std::string& name) : text_(text), name_(name) {}

  Element document() {
    skip_misc();
    if (!text_.substr(at_).starts_with('<')) fail("is not XML");
    return element(0);
  }

 private:
  [[noreturn]] void fail(const std::string& why) const {
    const auto line = std::ranges::count(text_.substr(0, std::min(at_, text_.size())), '\n') + 1;
    throw std::runtime_error(std::format("{}:{}: {}", name_, line, why));
  }

  bool skip(std::string_view token) {
    if (!text_.substr(at_).starts_with(token)) return false;
    at_ += token.size();
    return true;
  }
  void skip_past(std::string_view token) {
    const size_t end = text_.find(token, at_);
    if (end == std::string_view::npos) fail(std::format("no {} follows", token));
    at_ = end + token.size();
  }
  void skip_space() {
    while (at_ < text_.size() && std::isspace(static_cast<unsigned char>(text_[at_]))) ++at_;
  }
  void skip_misc() {
    skip("\xef\xbb\xbf");
    for (;;) {
      skip_space();
      if (skip("<?")) skip_past("?>");
      else if (skip("<!--")) skip_past("-->");
      else if (skip("<!")) skip_past(">");
      else return;
    }
  }

  std::string name() {
    const size_t start = at_;
    while (at_ < text_.size() && !std::isspace(static_cast<unsigned char>(text_[at_])) &&
           std::string_view("<>/=").find(text_[at_]) == std::string_view::npos) {
      ++at_;
    }
    if (at_ == start) fail("a name is missing");
    return std::string(text_.substr(start, at_ - start));
  }

  void add_text(std::string& to, std::string_view raw) const {
    static constexpr std::pair<std::string_view, char> kEntities[] = {
        {"&lt;", '<'}, {"&gt;", '>'}, {"&amp;", '&'}, {"&quot;", '"'}, {"&apos;", '\''}};
    for (size_t i = 0; i < raw.size(); ++i) {
      const auto entity = std::ranges::find_if(kEntities, [&](const auto& e) { return raw.substr(i).starts_with(e.first); });
      if (entity == std::end(kEntities)) {
        to += raw[i];
      } else {
        to += entity->second;
        i += entity->first.size() - 1;
      }
    }
  }

  Element element(unsigned depth) {
    if (depth > 100) fail("elements are nested too deep");
    if (!skip("<")) fail("an element is missing");
    Element made{.name = name()};
    for (;;) {
      skip_space();
      if (skip("/>")) return made;
      if (skip(">")) break;
      std::string key = name();
      skip_space();
      if (!skip("=")) fail("an attribute has no value");
      skip_space();
      const char quote = at_ < text_.size() ? text_[at_] : '\0';
      if (quote != '"' && quote != '\'') fail("an attribute's value has no quotes");
      const size_t end = text_.find(quote, ++at_);
      if (end == std::string_view::npos) fail("an attribute's value does not end");
      std::string value;
      add_text(value, text_.substr(at_, end - at_));
      at_ = end + 1;
      made.attributes.emplace_back(std::move(key), std::move(value));
    }
    for (;;) {
      const size_t next = text_.find('<', at_);
      if (next == std::string_view::npos) fail("<" + made.name + "> does not end");
      add_text(made.text, text_.substr(at_, next - at_));
      at_ = next;
      if (skip("</")) {
        if (name() != made.name) fail("another element ends than <" + made.name + ">");
        skip_past(">");
        trim(made.text);
        return made;
      }
      if (skip("<!--")) {
        skip_past("-->");
      } else if (skip("<![CDATA[")) {
        const size_t start = at_;
        skip_past("]]>");
        made.text += text_.substr(start, at_ - 3 - start);
      } else if (skip("<?")) {
        skip_past("?>");
      } else {
        made.children.push_back(element(depth + 1));
      }
    }
  }

  static void trim(std::string& text) {
    const auto is_space = [](char c) { return std::isspace(static_cast<unsigned char>(c)) != 0; };
    text.erase(std::ranges::find_if_not(text.rbegin(), text.rend(), is_space).base(), text.end());
    text.erase(text.begin(), std::ranges::find_if_not(text, is_space));
  }

  std::string_view text_;
  const std::string& name_;
  size_t at_ = 0;
};

// ── What it means ─────────────────────────────────────────────────────

// What registers have unless they say otherwise, from what they are in.
struct Defaults {
  uint32_t width = 32;
  uint32_t reset = 0;
  std::string access = "read-write";
};

struct Tree {
  std::string peripheral;
  std::string prefix;  // of names: "CH[0]."
  uint64_t base;
  Defaults defaults;
};

}  // namespace

// Not in the unnamed namespace, as Svd's friend's helper: it fills the lists.
class SvdReader {
 public:
  SvdReader(const std::string& name, std::vector<Svd::Register>& registers, std::vector<Svd::Block>& blocks)
      : name_(name), registers_(registers), blocks_(blocks) {}

  void device(const Element& root) {
    if (root.name != "device") fail("is not an SVD file: it is a <" + root.name + ">");
    const Element* peripherals = root.child("peripherals");
    if (peripherals == nullptr) fail("has no peripherals");
    const Defaults defaults = defaults_of(root, {});
    for (const Element& child : peripherals->children) {
      if (child.name == "peripheral") peripheral(child, *peripherals, defaults);
    }
    std::ranges::stable_sort(registers_, {}, &Svd::Register::address);
    const auto again = std::ranges::unique(registers_, {}, &Svd::Register::address);
    registers_.erase(again.begin(), again.end());
  }

 private:
  [[noreturn]] void fail(const std::string& why) const { throw std::runtime_error(name_ + ": " + why); }

  // "0x1F", "31", "#1010", "0b1010"; x in a binary number is 0.
  std::optional<uint64_t> number(std::string_view text) const {
    unsigned base = 10;
    if (text.starts_with('+')) text.remove_prefix(1);
    if (text.starts_with("0x") || text.starts_with("0X")) base = 16, text.remove_prefix(2);
    else if (text.starts_with('#')) base = 2, text.remove_prefix(1);
    else if (text.starts_with("0b") || text.starts_with("0B")) base = 2, text.remove_prefix(2);
    if (text.empty()) return std::nullopt;
    uint64_t value = 0;
    for (const char c : text) {
      const char lower = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
      unsigned digit = 99;
      if (c >= '0' && c <= '9') digit = static_cast<unsigned>(c - '0');
      else if (lower >= 'a' && lower <= 'f') digit = static_cast<unsigned>(lower - 'a' + 10);
      else if (base == 2 && lower == 'x') digit = 0;
      if (digit >= base || value > UINT64_MAX / base) return std::nullopt;
      value = value * base + digit;
    }
    return value;
  }
  std::optional<uint64_t> number(const Element& of, std::string_view key) const {
    const std::optional<std::string> text = of.value(key);
    if (!text) return std::nullopt;
    const std::optional<uint64_t> value = number(*text);
    if (!value) fail(std::format("<{}> of {} is \"{}\", not a number", key, of.value("name").value_or(of.name), *text));
    return value;
  }

  Defaults defaults_of(const Element& of, Defaults otherwise) const {
    if (const auto size = number(of, "size")) otherwise.width = static_cast<uint32_t>(*size);
    if (const auto reset = number(of, "resetValue")) otherwise.reset = static_cast<uint32_t>(*reset);
    if (const auto access = of.value("access")) otherwise.access = *access;
    return otherwise;
  }

  // An element of a kind that can be derivedFrom another: that one's children,
  // where it has none of its own.
  Element whole(const Element& of, const Element& siblings, unsigned depth = 0) const {
    std::string from = of.attribute("derivedFrom");
    if (from.empty()) return of;
    if (depth > 20) fail(from + " is derived from itself");
    const Element* base = nullptr;
    const auto look = [&](const Element& in, std::string_view name) {
      for (const Element& child : in.children) {
        if (child.name == of.name && child.value("name") == name) base = &child;
      }
    };
    look(siblings, from);
    if (base == nullptr) {  // a path: its last part, among what has been seen
      const auto known = named_.find(from.substr(from.rfind('.') + 1));
      if (known != named_.end() && known->second.name == of.name) base = &known->second;
    }
    if (base == nullptr) fail(std::format("{} is derived from {}, which is not there", of.value("name").value_or(of.name), from));
    const Element inherited = whole(*base, siblings, depth + 1);
    Element made = of;
    for (const Element& child : inherited.children) {
      const bool repeated = child.name == "dim" || child.name == "dimIncrement" || child.name == "dimIndex";
      if (!repeated && made.child(child.name) == nullptr) made.children.push_back(child);
    }
    return made;
  }

  // Runs `f(name, offset)` for each of an array's elements, or once.
  void each(const Element& of, const std::function<void(std::string, uint64_t)>& f) const {
    const std::string name = of.value("name").value_or("");
    const std::optional<uint64_t> count = number(of, "dim");
    if (!count) return f(name, 0);
    const uint64_t step = number(of, "dimIncrement").value_or(0);
    const std::vector<std::string> indices = index_names(of.value("dimIndex").value_or(""), *count);
    if (*count > 65536) fail(name + " has too many elements");
    for (uint64_t i = 0; i < *count; ++i) {
      std::string one = name;
      if (const size_t place = one.find("%s"); place != std::string::npos) one.replace(place, 2, indices[i]);
      f(std::move(one), i * step);
    }
  }

  // "A,B,C", "3-6", or none: from 0.
  std::vector<std::string> index_names(const std::string& text, uint64_t count) const {
    std::vector<std::string> names;
    if (text.find(',') != std::string::npos) {
      for (size_t at = 0; at <= text.size();) {
        const size_t end = std::min(text.find(',', at), text.size());
        names.push_back(text.substr(at, end - at));
        at = end + 1;
      }
    } else if (const size_t dash = text.find('-'); dash != std::string::npos) {
      const auto first = number(text.substr(0, dash));
      if (first) {
        for (uint64_t i = 0; i < count && i < 65536; ++i) names.push_back(std::to_string(*first + i));
      } else if (dash == 1) {  // "A-D"
        for (char c = text[0]; c <= text.back(); ++c) names.emplace_back(1, c);
      }
    } else if (count == 1 && !text.empty()) {
      names.push_back(text);
    }
    for (uint64_t i = names.size(); i < count && i < 65536; ++i) names.push_back(std::to_string(i));
    return names;
  }

  void peripheral(const Element& element, const Element& siblings, const Defaults& above) {
    const Element of = whole(element, siblings);
    const std::optional<uint64_t> base = number(of, "baseAddress");
    if (!base) fail("peripheral " + of.value("name").value_or("?") + " has no baseAddress");
    const Defaults defaults = defaults_of(of, above);
    each(of, [&](const std::string& name, uint64_t offset) {
      for (const Element& child : of.children) {
        if (child.name != "addressBlock") continue;
        const uint64_t from = *base + offset + number(child, "offset").value_or(0), size = number(child, "size").value_or(0);
        if (from + size <= uint64_t{1} << 32) blocks_.push_back({name, static_cast<uint32_t>(from), static_cast<uint32_t>(size)});
      }
      if (const Element* registers = of.child("registers")) tree(*registers, {name, "", *base + offset, defaults}, 0);
    });
  }

  // A peripheral's registers, or a cluster's.
  void tree(const Element& in, const Tree& at, unsigned depth) {
    for (const Element& child : in.children) {
      if (child.name != "register" && child.name != "cluster") continue;
      if (const auto name = child.value("name")) named_.try_emplace(*name, child);
      const Element of = whole(child, in);
      const Defaults defaults = defaults_of(of, at.defaults);
      const uint64_t offset = number(of, "addressOffset").value_or(0);
      each(of, [&](const std::string& name, uint64_t more) {
        if (child.name == "cluster") {
          tree(of, {at.peripheral, at.prefix + name + ".", at.base + offset + more, defaults}, depth + 1);
        } else {
          add_register(of, at, name, at.base + offset + more, defaults);
        }
      });
    }
  }

  void add_register(const Element& of, const Tree& at, const std::string& name, uint64_t address, const Defaults& defaults) {
    if (address > UINT32_MAX) return;
    Svd::Register made{.peripheral = at.peripheral,
                       .name = at.prefix + name,
                       .address = static_cast<uint32_t>(address),
                       .width = defaults.width <= 8 ? 1u : defaults.width <= 16 ? 2u : 4u,
                       .reset = defaults.reset};
    if (made.address % made.width != 0) made.width = made.address % 2 == 0 ? 2 : 1;
    const uint32_t all = made.width == 4 ? UINT32_MAX : (1u << 8 * made.width) - 1;
    made.reset &= all;
    write_bits(made, of, defaults.access, all);
    if (const Element* fields = of.child("fields")) {
      for (const Element& child : fields->children) {
        if (child.name != "field") continue;
        const Element field = whole(child, *fields);
        each(field, [&](const std::string& field_name, uint64_t more) { add_field(made, field, field_name, more, defaults); });
      }
      std::ranges::stable_sort(made.fields, {}, &Svd::Field::bit);
    }
    registers_.push_back(std::move(made));
  }

  void add_field(Svd::Register& to, const Element& of, const std::string& name, uint64_t more, const Defaults& defaults) const {
    std::optional<uint64_t> low = number(of, "bitOffset"), high;
    if (low) high = *low + number(of, "bitWidth").value_or(1) - 1;
    if (const auto lsb = number(of, "lsb")) low = lsb, high = number(of, "msb");
    if (const auto range = of.value("bitRange")) {  // "[7:4]"
      const size_t colon = range->find(':'), close = range->find(']');
      if (colon != std::string::npos && close != std::string::npos && close > colon) {
        high = number(std::string_view(*range).substr(1, colon - 1));
        low = number(std::string_view(*range).substr(colon + 1, close - colon - 1));
      }
    }
    if (!low || !high || *high < *low) fail(std::format("field {} of {} has no bits", name, to.full_name()));
    if (*low + more >= 32) return;  // of a wider register
    Svd::Field made{.name = name, .bit = static_cast<unsigned>(*low + more), .width = static_cast<unsigned>(*high - *low + 1)};
    made.width = std::min(made.width, 32 - made.bit);
    const uint32_t mask = (made.width == 32 ? UINT32_MAX : (1u << made.width) - 1) << made.bit;
    if (of.child("access") != nullptr || of.child("modifiedWriteValues") != nullptr) {
      to.writable &= ~mask, to.clears &= ~mask, to.sets &= ~mask, to.toggles &= ~mask;
      write_bits(to, of, of.value("access").value_or(defaults.access), mask);
    }
    for (const Element& values : of.children) {
      if (values.name != "enumeratedValues") continue;
      for (const Element& value : values.children) {
        const auto number_of = value.name == "enumeratedValue" ? number(value, "value") : std::nullopt;
        if (number_of) made.values.emplace_back(static_cast<uint32_t>(*number_of), value.value("name").value_or(""));
      }
    }
    to.fields.push_back(std::move(made));
  }

  static void write_bits(Svd::Register& to, const Element& of, const std::string& access, uint32_t mask) {
    if (access == "read-only") return;
    const std::string how = of.value("modifiedWriteValues").value_or("modify");
    if (how == "oneToClear") to.clears |= mask;
    else if (how == "oneToSet") to.sets |= mask;
    else if (how == "oneToToggle") to.toggles |= mask;
    else to.writable |= mask;
  }

  const std::string& name_;
  std::vector<Svd::Register>& registers_;
  std::vector<Svd::Block>& blocks_;
  std::map<std::string, Element> named_;  // registers and clusters, for those derived from them elsewhere
};

const Svd::Register* Svd::at(uint32_t address) const {
  const auto after = std::ranges::upper_bound(registers_, address, {}, &Register::address);
  if (after == registers_.begin()) return nullptr;
  const Register& found = *std::prev(after);
  return address - found.address < found.width ? &found : nullptr;
}

const Svd::Register* Svd::in_word(uint32_t address) const {
  if (const Register* found = at(address)) return found;
  const auto after = std::ranges::upper_bound(registers_, address, {}, &Register::address);
  return after != registers_.end() && after->address - address < 4 ? &*after : nullptr;
}

std::string_view Svd::peripheral_at(uint32_t address) const {
  if (const Register* found = at(address)) return found->peripheral;
  const auto found = std::ranges::find_if(blocks_, [&](const Block& block) { return address - block.address < block.size; });
  return found == blocks_.end() ? std::string_view() : found->peripheral;
}

std::string describe_fields(const Svd::Register& reg, uint32_t value) {
  std::string text;
  for (const Svd::Field& field : reg.fields) {
    const uint32_t part = value >> field.bit & (field.width == 32 ? UINT32_MAX : (1u << field.width) - 1);
    if (part == 0) continue;
    const auto named = std::ranges::find(field.values, part, [](const auto& v) { return v.first; });
    text += std::format("{}{}={}", text.empty() ? "" : " ", field.name, part);
    if (named != field.values.end() && !named->second.empty()) text += " (" + named->second + ")";
  }
  return text;
}

Svd parse_svd(std::string_view xml, const std::string& name) {
  Svd svd;
  SvdReader(name, svd.registers_, svd.blocks_).device(XmlReader(xml, name).document());
  return svd;
}

Svd load_svd(const std::filesystem::path& file) {
  std::ifstream in(file, std::ios::binary);
  if (!in) throw std::runtime_error(file.string() + ": can't be read");
  const std::string text{std::istreambuf_iterator<char>(in), {}};
  return parse_svd(text, file.string());
}

std::shared_ptr<const Svd> shared_svd(const std::filesystem::path& file) {
  static std::mutex mutex;
  static std::map<std::filesystem::path, std::weak_ptr<const Svd>> all;
  const std::lock_guard lock(mutex);
  std::weak_ptr<const Svd>& known = all[std::filesystem::absolute(file)];
  std::shared_ptr<const Svd> svd = known.lock();
  if (svd == nullptr) known = svd = std::make_shared<const Svd>(load_svd(file));
  return svd;
}

}  // namespace costar::target

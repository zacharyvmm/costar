#include "costar/target/stm32/rcc.hpp"

#include <algorithm>
#include <format>
#include <stdexcept>
#include <utility>

namespace costar::target::stm32 {

void Rcc::attach(Model& client) {
  if (client.has_own_clock()) (void)kernel_rate(client);
  clients_.push_back(&client);
  for (const unsigned line : client.irq_lines()) {
    if (line >= by_line_.size()) by_line_.resize(line + 1);
    by_line_[line].push_back(&client);
  }
  client.set_clock(client_clock(client));
}

bool Rcc::any_drives(unsigned line) const {
  if (line >= by_line_.size()) return false;
  return std::ranges::any_of(by_line_[line], [line](const Model* m) { return m->drives(line); });
}

void Rcc::unknown_clock(const Model& part) const {
  throw std::invalid_argument(std::format("{} doesn't know which clock {} works with: its name isn't one that this family has", name(), part.name()));
}

void Rcc::set_client_clocks() { change_clocks(false); }

void Rcc::tell_clients() { change_clocks(true); }

void Rcc::change_clocks(bool others_too) {
  const bool within_another = std::exchange(changes_clocks_, true);  // whose last step comes after this
  std::vector<Model*> changed;
  for (Model* client : clients_) {
    if (client->take_clock(client_clock(*client))) changed.push_back(client);
  }
  Model::follow_clocks(clients_);
  for (Model* client : changed) client->on_clock();
  if (others_too) {
    for (Model* client : clients_) client->clocks_changed();
  }
  if (within_another) return;
  changes_clocks_ = false;
  for (Model* client : clients_) client->clocks_settled();
}

void Rcc::reset_clients(Gate::Bus bus, uint32_t rising) {
  for (Model* client : clients_) {
    const Gate& gate = client->reset_gate();
    if (gate.bus == bus && gate.bit >= 0 && (rising & bit(static_cast<unsigned>(gate.bit))) != 0) {
      client->before_reset_alone();
      client->reset();
    }
  }
}

}  // namespace costar::target::stm32

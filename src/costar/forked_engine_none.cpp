// Where processes can't be split.
#include "costar/forked_engine.hpp"

#include <stdexcept>

namespace costar {

std::unique_ptr<ForkServer> ForkServer::start(PlantFactories, const BoardSource&) { return nullptr; }
ForkServer::~ForkServer() = default;
bool ForkServer::suits(const Scenario&) { return false; }
SessionEngine::Maker ForkServer::engine(Text) { throw std::logic_error("no ForkServer was started"); }

}  // namespace costar

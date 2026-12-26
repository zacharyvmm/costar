#pragma once

#include <memory>
#include <string>

#include <grpcpp/grpcpp.h>

#include "costar/forked_engine.hpp"
#include "costar/scenario.hpp"
#include "costar/v1/costar.grpc.pb.h"

namespace costar::grpc_server {

// The costar.v1.Costar service: a registry of sessions, and the translation
// between protobuf messages and Session calls.
// `boards` must outlive it, and so must `processes`, for sessions in processes
// of their own (none: they are all in this one).
std::unique_ptr<v1::Costar::Service> make_service(PlantFactories plants, const BoardSource& boards = board_files(),
                                                  ForkServer* processes = nullptr);

struct ServeOptions {
  const BoardSource& boards = board_files();
  // Keep every session in this process.  Otherwise those whose images can't be
  // saved have processes of their own, if this one has no other threads yet:
  // they go back faster, and a crash ends only the session.
  bool in_process = false;
  // Shut down when standard input ends, as for SIGTERM.
  bool until_stdin_ends = false;
};

// Serve the API at `address` (for example "127.0.0.1:9321", or port 0 for
// any free port) until SIGINT or SIGTERM, then close every session.  Prints
// "costar-grpc: listening on <address>" to stderr, with the port it got.
// Returns non-zero if the server could not start.
int serve(const std::string& address, PlantFactories plants, const ServeOptions& options = {});

}  // namespace costar::grpc_server

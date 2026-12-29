#include "costar_grpc/server.hpp"

#include <signal.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <future>
#include <iostream>
#include <map>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

#include "costar/forked_engine.hpp"
#include "costar/os.hpp"
#include "costar/pcap.hpp"
#include "costar/saved_state.hpp"
#include "costar/session.hpp"
#include "costar/session_engine.hpp"

namespace costar::grpc_server {

namespace {

using grpc::ServerContext;
using grpc::StatusCode;

// ── Messages ──────────────────────────────────────────────────────────

void to_proto(uint64_t id, const Session& session, const SessionStatus& status, v1::SessionStatus* out) {
  out->set_session(id);
  out->set_name(session.name());
  out->set_now_ns(status.now);
  out->set_running(status.running);
  out->set_run_until_ns(status.run_until);
  out->set_trace_length(status.trace_length);
  out->set_error(status.error);
  out->set_realtime(status.realtime);
  out->set_at_symbol(status.at_symbol);
  out->set_symbol_hits(status.symbol_hits);
  out->set_inputs(status.inputs);
}

void to_proto(const Snapshot& snapshot, v1::Snapshot* out) {
  out->set_now_ns(snapshot.now);
  for (const MachineSnapshot& machine : snapshot.machines) {
    v1::MachineState* m = out->add_machines();
    m->set_id(machine.id);
    m->set_name(machine.name);
    m->set_cpu_state(machine.cpu_state);
    m->set_failure(machine.failure.value_or(""));
    m->set_firmware(machine.firmware);
    for (const DeviceSnapshot& device : machine.devices) {
      v1::DeviceState* d = m->add_devices();
      d->set_name(device.name);
      d->set_kind(static_cast<v1::DeviceState::Kind>(device.kind));
      d->set_irq(device.irq);
      d->set_queued_frames(static_cast<uint32_t>(device.queued_frames));
      d->set_pins(device.pins);
      d->set_first_pin_register(device.first_pin_register);
      for (const auto& [reg, value] : device.registers) (*d->mutable_registers())[reg] = value;
      d->set_memory(std::string(device.memory.begin(), device.memory.end()));
    }
    for (const ThreadStack& thread : machine.threads) {
      v1::ThreadState* t = m->add_threads();
      t->set_name(thread.name);
      t->set_declared_bytes(thread.declared);
      t->set_limit_bytes(thread.limit);
      t->set_used_bytes(thread.used);
    }
  }
}

void to_proto(uint64_t index, const TraceRecord& record, v1::TraceRecord* out) {
  out->set_index(index);
  out->set_at_ns(record.at);
  out->set_machine(record.machine);
  out->set_label(record.label);
  out->set_value(record.value);
  if (record.text) out->set_text(*record.text);
}

void to_proto(const FoundVariable& found, v1::Variable* out) {
  out->set_name(found.name);
  out->set_offset(found.offset);
  out->set_address(found.address);
  out->set_size(found.size);
  out->set_bit_offset(found.bit_offset);
  out->set_bit_size(found.bit_size);
  for (const FlatType& type : found.types) {
    v1::DataType* t = out->add_types();
    // The names and numbers are DataType::Kind's; an Alias is never there.
    static_assert(static_cast<int>(DataType::Kind::Array) == static_cast<int>(v1::DataType::ARRAY));
    static_assert(static_cast<int>(DataType::Kind::Struct) == static_cast<int>(v1::DataType::STRUCT));
    static_assert(static_cast<int>(DataType::Kind::Character) == static_cast<int>(v1::DataType::CHARACTER));
    t->set_kind(static_cast<v1::DataType::Kind>(type.kind));
    t->set_name(type.name);
    t->set_size(type.size);
    t->set_is_signed(type.is_signed);
    t->set_element(type.element);
    t->set_count(type.count);
    for (const FlatType::Field& field : type.fields) {
      v1::DataType::Field* f = t->add_fields();
      f->set_name(field.name);
      f->set_offset(field.offset);
      f->set_type(field.type);
      f->set_bit_offset(field.bit_offset);
      f->set_bit_size(field.bit_size);
    }
    for (const auto& [name, value] : type.values) {
      v1::DataType::Enumerator* e = t->add_values();
      e->set_name(name);
      e->set_value(value);
    }
  }
}

Frame bytes(const std::string& data) { return Frame(data.begin(), data.end()); }

target::Hook from_proto(const v1::Hook& hook) {
  using On = target::Hook::On;
  static_assert(static_cast<int>(On::Interrupt) == static_cast<int>(v1::Hook::INTERRUPT));
  static_assert(static_cast<int>(On::Access) == static_cast<int>(v1::Hook::ACCESS));
  if (!v1::Hook::On_IsValid(hook.on())) throw std::invalid_argument("unknown kind of hook");
  target::Hook out{.on = static_cast<On>(hook.on()), .what = {hook.what().begin(), hook.what().end()}, .name = hook.name()};
  out.after = hook.skip();
  out.times = hook.times();
  for (const v1::Hook::Named& a : hook.arguments()) out.arguments.push_back({a.name(), a.value()});
  if (hook.has_returned()) out.returned = hook.returned();
  out.reads = !hook.no_reads();
  out.writes = !hook.no_writes();
  out.size = hook.bytes();
  out.log = !hook.silent();
  out.log_return = hook.log_return();
  if (hook.has_result()) out.result = hook.result();
  for (const v1::Hook::Named& r : hook.registers()) out.set.push_back({r.name(), r.value()});
  return out;
}

Input from_proto(const v1::InputRequest& request, const Scenario& scenario) {
  const std::string& target = request.target();
  if (request.action_case() == v1::InputRequest::kPower) {
    if (target.find('.') != std::string::npos) throw std::invalid_argument("a power input's target is a machine");
    Input input{.kind = Input::Kind::Power, .at = request.at_ns(), .target = {scenario.machine_id(target), ""}};
    switch (request.power()) {
      case v1::POWER_RESET: input.power = Input::Power::Reset; break;
      case v1::POWER_OFF: input.power = Input::Power::Off; break;
      case v1::POWER_ON: input.power = Input::Power::On; break;
      default: throw std::invalid_argument("unknown power action " + std::to_string(request.power()));
    }
    return input;
  }
  if (request.action_case() == v1::InputRequest::kWriteVariable) {
    if (target.find('.') != std::string::npos) throw std::invalid_argument("a variable's target is a machine");
    const v1::VariableWrite& write = request.write_variable();
    return {.kind = Input::Kind::WriteVariable,
            .at = request.at_ns(),
            .target = {scenario.machine_id(target), ""},
            .data = bytes(write.data()),
            .offset = write.offset(),
            .symbol = write.name()};
  }
  if (request.action_case() == v1::InputRequest::kWriteRegister) {
    if (target.find('.') != std::string::npos) throw std::invalid_argument("a CPU register's target is a machine");
    Input input{.kind = Input::Kind::WriteCpuRegister,
                .at = request.at_ns(),
                .target = {scenario.machine_id(target), ""},
                .symbol = request.write_register().name()};
    for (unsigned i = 0; i < 8; ++i) input.data.push_back(static_cast<uint8_t>(request.write_register().value() >> 8 * i));
    return input;
  }
  const auto of_firmware = [&](Input::Kind kind) {
    if (target.find('.') != std::string::npos) throw std::invalid_argument("a hook's target is a machine");
    return Input{.kind = kind, .at = request.at_ns(), .target = {scenario.machine_id(target), ""}};
  };
  if (request.action_case() == v1::InputRequest::kAddHook) {
    Input input = of_firmware(Input::Kind::AddHook);
    input.hook = std::make_shared<const target::Hook>(from_proto(request.add_hook()));
    return input;
  }
  if (request.action_case() == v1::InputRequest::kRemoveHook) {
    Input input = of_firmware(Input::Kind::RemoveHook);
    input.symbol = request.remove_hook();
    return input;
  }
  if (request.action_case() == v1::InputRequest::kReturnFromCall) {
    Input input = of_firmware(Input::Kind::ReturnFromCall);
    input.result = request.return_from_call();
    return input;
  }
  const size_t dot = target.find('.');
  if (dot == std::string::npos) throw std::invalid_argument("target should be machine.device");
  Input input{.kind = Input::Kind::Deliver,
              .at = request.at_ns(),
              .target = {scenario.machine_id(target.substr(0, dot)), target.substr(dot + 1)},
              .flags = request.flags()};
  switch (request.action_case()) {
    case v1::InputRequest::kDeliver: input.data = bytes(request.deliver()); break;
    case v1::InputRequest::kSend:
      input.kind = Input::Kind::Send;
      input.data = bytes(request.send());
      break;
    case v1::InputRequest::kSetRegister:
      input.kind = Input::Kind::SetRegister;
      input.reg = request.set_register().reg();
      input.value = request.set_register().value();
      break;
    case v1::InputRequest::kWriteMemory:
      input.kind = Input::Kind::WriteMemory;
      input.offset = request.write_memory().offset();
      input.data = bytes(request.write_memory().data());
      break;
    case v1::InputRequest::kPower:
    case v1::InputRequest::kWriteVariable:
    case v1::InputRequest::kWriteRegister:
    case v1::InputRequest::kAddHook:
    case v1::InputRequest::kRemoveHook:
    case v1::InputRequest::kReturnFromCall: break;  // handled above
    case v1::InputRequest::ACTION_NOT_SET: throw std::invalid_argument("an input needs an action");
  }
  return input;
}

TraceMatch from_proto(const v1::TraceMatch& match, const Scenario& scenario) {
  TraceMatch out;
  if (!match.machine().empty()) out.machine = scenario.machine_id(match.machine());
  if (!match.label().empty()) out.label = match.label();
  if (match.has_value()) out.value = match.value();
  if (!match.device().empty()) out.device = match.device();
  if (match.has_reg()) out.reg = match.reg();
  out.contains = bytes(match.contains());
  return out;
}

// ── Service ───────────────────────────────────────────────────────────

class Service final : public v1::Costar::Service {
 public:
  Service(PlantFactories plants, const BoardSource& boards, ForkServer* processes)
      : plants_(std::move(plants)), boards_(boards), processes_(processes) {}

  grpc::Status CreateSession(ServerContext*, const v1::CreateSessionRequest* request, v1::SessionStatus* reply) override {
    return guarded([&] {
      std::vector<std::filesystem::path> image_dirs(request->image_dirs().begin(), request->image_dirs().end());
      const std::string path = request->scenario_path().empty() ? "scenario.toml" : request->scenario_path();
      Scenario scenario = parse_scenario(request->scenario_toml(), path, image_dirs, {}, boards_);
      if (!request->state_path().empty()) {
        auto state = std::make_shared<const SavedState>(read_state(request->state_path()));
        add(std::make_shared<Session>(std::make_shared<const SessionSetup>(SessionSetup{std::move(scenario), plants_, true, std::move(state)})),
            reply);
        return;
      }
      // A debugger that is attached to this process looks for the world here.
      if (processes_ != nullptr && ForkServer::suits(scenario) && !os::debugger_attached()) {
        auto setup = std::make_shared<const SessionSetup>(SessionSetup{std::move(scenario), plants_});
        add(std::make_shared<Session>(std::move(setup), processes_->engine({request->scenario_toml(), path, image_dirs})), reply);
        return;
      }
      // Listed for debuggers: costar-grpc runs under GDB (docs/DEBUGGING.md).
      add(std::make_shared<Session>(std::move(scenario), plants_, /*debuggable=*/true), reply);
    });
  }

  grpc::Status CloneSession(ServerContext*, const v1::SessionRef* request, v1::SessionStatus* reply) override {
    const std::shared_ptr<Session> original = find(request->session());
    if (!original) return not_found(request->session());
    return guarded([&] { add(original->clone(), reply); });
  }

  // Closes the session at once, even while Watch calls still hold it, and
  // cancels those calls (a Write blocked on a slow client included).
  grpc::Status DestroySession(ServerContext*, const v1::SessionRef* request, v1::Empty*) override {
    std::shared_ptr<Session> session;
    {
      std::lock_guard lock(mutex_);
      const auto it = sessions_.find(request->session());
      if (it == sessions_.end()) return not_found(request->session());
      session = std::move(it->second);
      sessions_.erase(it);
      const auto [first, last] = watchers_.equal_range(request->session());
      for (auto watcher = first; watcher != last; ++watcher) watcher->second->TryCancel();
    }
    session->close();
    return grpc::Status::OK;
  }

  grpc::Status ListSessions(ServerContext*, const v1::Empty*, v1::SessionList* reply) override {
    std::map<uint64_t, std::shared_ptr<Session>> sessions;
    {
      std::lock_guard lock(mutex_);
      sessions = sessions_;
    }
    return guarded([&] {
      for (const auto& [id, session] : sessions) to_proto(id, *session, session->status(), reply->add_sessions());
    });
  }

  grpc::Status Run(ServerContext* context, const v1::RunRequest* request, v1::SessionStatus* reply) override {
    bool cancelled = false;
    const grpc::Status status = on_session(request->session(), reply, [&](Session& s) {
      SessionStatus status = start_run(*request, s);
      if (!request->wait()) return status;
      std::future<SessionStatus> stopped = s.stopped();
      while (stopped.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
        if (context->IsCancelled()) {  // the client gave up (a deadline, say); the run goes on
          cancelled = true;
          return status;
        }
      }
      return stopped.get();
    });
    if (cancelled) return {StatusCode::CANCELLED, "run cancelled while waiting"};
    return status;
  }

  grpc::Status Pause(ServerContext*, const v1::SessionRef* request, v1::SessionStatus* reply) override {
    return on_session(request->session(), reply, [](Session& s) { return s.pause(); });
  }

  grpc::Status Status(ServerContext*, const v1::SessionRef* request, v1::SessionStatus* reply) override {
    return on_session(request->session(), reply, [](Session& s) { return s.status(); });
  }

  grpc::Status Input(ServerContext*, const v1::InputRequest* request, v1::SessionStatus* reply) override {
    return on_session(request->session(), reply, [&](Session& s) { return s.input(from_proto(*request, s.scenario())); });
  }

  grpc::Status Seek(ServerContext*, const v1::SeekRequest* request, v1::SessionStatus* reply) override {
    return on_session(request->session(), reply, [&](Session& s) { return s.seek(request->time_ns()); });
  }

  grpc::Status Inspect(ServerContext*, const v1::SessionRef* request, v1::Snapshot* reply) override {
    const std::shared_ptr<Session> session = find(request->session());
    if (!session) return not_found(request->session());
    return guarded([&] { to_proto(session->inspect(), reply); });
  }

  grpc::Status ReadVariable(ServerContext*, const v1::ReadVariableRequest* request,
                            v1::ReadVariableReply* reply) override {
    const std::shared_ptr<Session> session = find(request->session());
    if (!session) return not_found(request->session());
    return guarded([&] {
      const uint32_t machine = session->scenario().machine_id(request->machine());
      const Frame data = session->read_variable(machine, request->name(), request->offset(), request->size());
      reply->set_data(std::string(data.begin(), data.end()));
    });
  }

  grpc::Status FindVariable(ServerContext*, const v1::FindVariableRequest* request, v1::Variable* reply) override {
    const std::shared_ptr<Session> session = find(request->session());
    if (!session) return not_found(request->session());
    return guarded([&] {
      const uint32_t machine = session->scenario().machine_id(request->machine());
      const FoundVariable found = session->find_variable(machine, request->expression());
      to_proto(found, reply);
      if (found.size == 0) return;
      const Frame data = session->read_variable(machine, found.name, found.offset, found.size);
      reply->set_data(std::string(data.begin(), data.end()));
    });
  }

  grpc::Status ReadCall(ServerContext*, const v1::MachineRef* request, v1::Call* reply) override {
    return with_session(request->session(), [&](Session& s) {
      const auto call = s.read_call(s.scenario().machine_id(request->machine()));
      if (!call) return;
      reply->set_function(call->function);
      for (const auto& [name, value] : call->arguments) {
        v1::Hook::Named* argument = reply->add_arguments();
        argument->set_name(name);
        argument->set_value(value);
      }
    });
  }

  grpc::Status SaveState(ServerContext*, const v1::FileRequest* request, v1::Empty*) override {
    return with_session(request->session(), [&](Session& s) { s.save_state(request->path()); });
  }

  grpc::Status StartProfile(ServerContext*, const v1::ProfileRequest* request, v1::Empty*) override {
    return with_session(request->session(), [&](Session& s) {
      s.start_profile({.files = {request->paths().begin(), request->paths().end()}, .shortest = request->shortest_ns()});
    });
  }

  grpc::Status StopProfile(ServerContext*, const v1::SessionRef* request, v1::Empty*) override {
    return with_session(request->session(), [](Session& s) { s.stop_profile(); });
  }

  grpc::Status ReadRegisters(ServerContext*, const v1::MachineRef* request, v1::RegisterValues* reply) override {
    const std::shared_ptr<Session> session = find(request->session());
    if (!session) return not_found(request->session());
    return guarded([&] {
      for (const CpuRegister& reg : session->read_registers(session->scenario().machine_id(request->machine()))) {
        v1::RegisterValues::Register* r = reply->add_registers();
        r->set_name(reg.name);
        r->set_bits(reg.bits);
        r->set_value(reg.value);
      }
    });
  }

  grpc::Status ReadTrace(ServerContext*, const v1::WatchRequest* request, v1::TraceRecords* reply) override {
    const std::shared_ptr<Session> session = find(request->session());
    if (!session) return not_found(request->session());
    return guarded([&] {
      constexpr size_t kMost = 4096;
      constexpr size_t kMostText = 1024 * 1024;  // clients refuse messages of more than 4 MiB, unless told otherwise
      const Session::TracePart part = session->read_trace(request->from_index(), kMost);
      size_t text = 0;
      for (size_t i = 0; i < part.records.size() && text < kMostText; ++i) {
        v1::TraceRecord* const record = reply->add_records();
        to_proto(request->from_index() + i, part.records[i], record);
        text += record->text().size();
      }
      reply->set_length(part.length);
      reply->set_rewinds(part.rewinds);
    });
  }

  grpc::Status SavePoint(ServerContext*, const v1::SessionRef* request, v1::Point* reply) override {
    const std::shared_ptr<Session> session = find(request->session());
    if (!session) return not_found(request->session());
    return guarded([&] {
      reply->set_session(request->session());
      reply->set_point(session->save_point());
    });
  }

  grpc::Status RestorePoint(ServerContext*, const v1::Point* request, v1::SessionStatus* reply) override {
    return on_session(request->session(), reply, [&](Session& s) { return s.restore_point(request->point()); });
  }

  grpc::Status CapturePackets(ServerContext* context, const v1::SessionRef* request,
                              grpc::ServerWriter<v1::FilePiece>* writer) override {
    const std::shared_ptr<Session> session = find(request->session());
    if (!session) return not_found(request->session());
    return guarded([&] {
      const PacketCapture capture(session->scenario());
      constexpr size_t kPiece = 256 * 1024;
      v1::FilePiece piece;
      piece.set_data(capture.begin());
      Session::TraceCursor cursor;
      const auto records = session->wait_trace(cursor, std::chrono::milliseconds(0));
      if (!records) throw std::runtime_error("the session was closed or went back");
      for (const TraceRecord& record : *records) {
        piece.mutable_data()->append(capture.packet(record));
        if (piece.data().size() < kPiece) continue;
        if (context->IsCancelled() || !writer->Write(piece)) return;
        piece.clear_data();
      }
      writer->Write(piece);
    });
  }

  grpc::Status Watch(ServerContext* context, const v1::WatchRequest* request,
                     grpc::ServerWriter<v1::TraceRecord>* writer) override {
    // Look the session up and register in one step, so DestroySession either
    // sees this watcher or this watcher doesn't see the session.
    const WatcherRegistration registration(*this, request->session(), context);
    const std::shared_ptr<Session>& session = registration.session();
    if (!session) return not_found(request->session());

    Session::TraceCursor cursor{.next = request->from_index()};
    while (!context->IsCancelled()) {
      const size_t first = cursor.next;
      const auto records = session->wait_trace(cursor, std::chrono::milliseconds(100));
      if (!records) {
        if (!find(request->session())) return grpc::Status::OK;  // the session was destroyed
        return {StatusCode::ABORTED, "a seek rewound the trace; watch again from 0"};
      }
      for (size_t i = 0; i < records->size(); ++i) {
        v1::TraceRecord record;
        to_proto(first + i, (*records)[i], &record);
        if (!writer->Write(record)) return grpc::Status::OK;  // the client went away
      }
      if (!find(request->session())) return grpc::Status::OK;
    }
    return {StatusCode::CANCELLED, "watch cancelled"};
  }

 private:
  // A Watch call, known to DestroySession while it runs.
  class WatcherRegistration {
   public:
    WatcherRegistration(Service& service, uint64_t id, ServerContext* context) : service_(service) {
      std::lock_guard lock(service_.mutex_);
      const auto it = service_.sessions_.find(id);
      if (it == service_.sessions_.end()) return;
      session_ = it->second;
      entry_ = service_.watchers_.emplace(id, context);
    }
    ~WatcherRegistration() {
      std::lock_guard lock(service_.mutex_);
      if (session_) service_.watchers_.erase(entry_);
    }
    const std::shared_ptr<Session>& session() const { return session_; }
    WatcherRegistration(const WatcherRegistration&) = delete;
    WatcherRegistration& operator=(const WatcherRegistration&) = delete;

   private:
    Service& service_;
    std::shared_ptr<Session> session_;  // null: no such session
    std::multimap<uint64_t, ServerContext*>::iterator entry_;
  };

  static SessionStatus start_run(const v1::RunRequest& request, Session& session) {
    const Time until = request.has_until_ns() ? request.until_ns() : kNever;
    RunGoal goal{.until = until, .realtime = request.realtime()};
    if (request.has_run_to()) {
      goal.stop_at = SymbolStop{.machine = session.scenario().machine_id(request.run_to().machine()),
                                .symbol = request.run_to().symbol(),
                                .hits = std::max<uint64_t>(request.run_to().hits(), 1)};
    }
    if (request.has_stop_on()) goal.stop_on.push_back(from_proto(request.stop_on(), session.scenario()));
    for (const v1::TraceMatch& match : request.stop_on_any()) {
      goal.stop_on.push_back(from_proto(match, session.scenario()));
    }
    return session.run(goal);
  }

  // Register a new session.
  void add(std::shared_ptr<Session> session, v1::SessionStatus* reply) {
    uint64_t id;
    {
      std::lock_guard lock(mutex_);
      id = next_id_++;
      sessions_[id] = session;
    }
    to_proto(id, *session, session->status(), reply);
  }

  std::shared_ptr<Session> find(uint64_t id) {
    std::lock_guard lock(mutex_);
    const auto it = sessions_.find(id);
    return it == sessions_.end() ? nullptr : it->second;
  }

  static grpc::Status not_found(uint64_t id) {
    return {StatusCode::NOT_FOUND, "no session " + std::to_string(id)};
  }

  // Run `f`, turning exceptions into gRPC errors.
  template <class F>
  static grpc::Status guarded(F f) {
    try {
      f();
      return grpc::Status::OK;
    } catch (const std::invalid_argument& error) {
      return {StatusCode::INVALID_ARGUMENT, error.what()};
    } catch (const std::out_of_range& error) {
      return {StatusCode::INVALID_ARGUMENT, error.what()};
    } catch (const std::exception& error) {
      return {StatusCode::FAILED_PRECONDITION, error.what()};
    }
  }

  template <class F>
  grpc::Status with_session(uint64_t id, F f) {
    const std::shared_ptr<Session> session = find(id);
    if (!session) return not_found(id);
    return guarded([&] { f(*session); });
  }

  template <class F>
  grpc::Status on_session(uint64_t id, v1::SessionStatus* reply, F f) {
    const std::shared_ptr<Session> session = find(id);
    if (!session) return not_found(id);
    return guarded([&] { to_proto(id, *session, f(*session), reply); });
  }

  const PlantFactories plants_;
  const BoardSource& boards_;
  ForkServer* const processes_;  // nullptr: every session is in this process
  std::mutex mutex_;  // guards the registry; sessions are actors
  std::map<uint64_t, std::shared_ptr<Session>> sessions_;
  std::multimap<uint64_t, ServerContext*> watchers_;
  uint64_t next_id_ = 1;
};

}  // namespace

std::unique_ptr<v1::Costar::Service> make_service(PlantFactories plants, const BoardSource& boards, ForkServer* processes) {
  return std::make_unique<Service>(std::move(plants), boards, processes);
}

int serve(const std::string& address, PlantFactories plants, const ServeOptions& options) {
  // Before anything starts a thread.
  const std::unique_ptr<ForkServer> processes = options.in_process ? nullptr : ForkServer::start(plants, options.boards);

  // SIGINT and SIGTERM shut the server down cleanly: sessions are closed and
  // their images unloaded (coverage data written, image copies removed).
  // Blocked here, before gRPC starts its threads, so they all inherit the
  // mask and only sigwait() below sees the signals.
  sigset_t signals;
  sigemptyset(&signals);
  sigaddset(&signals, SIGINT);
  sigaddset(&signals, SIGTERM);
  pthread_sigmask(SIG_BLOCK, &signals, nullptr);

  const std::unique_ptr<v1::Costar::Service> service = make_service(std::move(plants), options.boards, processes.get());
  int port = 0;
  grpc::ServerBuilder builder;
  builder.AddListeningPort(address, grpc::InsecureServerCredentials(), &port);
  builder.RegisterService(service.get());
  const std::unique_ptr<grpc::Server> server = builder.BuildAndStart();
  if (!server) {
    std::cerr << "costar-grpc: cannot listen on " << address << '\n';
    return 1;
  }
  // With port 0 the system picks one: say which, so a client can connect.
  std::string listening = address;
  if (listening.ends_with(":0")) listening.replace(listening.size() - 1, 1, std::to_string(port));
  std::cerr << "costar-grpc: listening on " << listening << std::endl;

  if (options.until_stdin_ends) {
    std::thread([] {  // waits for ever if the server is stopped otherwise
      char ignored[256];
      ssize_t size = 0;
      do {
        size = read(STDIN_FILENO, ignored, sizeof ignored);
      } while (size > 0 || (size < 0 && errno == EINTR));
      kill(getpid(), SIGTERM);
    }).detach();
  }
  std::thread stopper([&] {
    int signal = 0;
    sigwait(&signals, &signal);
    // Calls still running after a second (Watch streams, waiting runs) are
    // cancelled.
    server->Shutdown(std::chrono::system_clock::now() + std::chrono::seconds(1));
  });
  server->Wait();
  stopper.join();
  return 0;  // destroys the server, then the service and its sessions
}

}  // namespace costar::grpc_server

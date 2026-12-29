"""Sessions on a costar-grpc server (proto/costar/v1/costar.proto).

A Session is one simulated world on the server.  Everything here is in
virtual time, so a test that drives a session the same way gets the same
trace every run: waits stop at trace records, not after wall-clock delays,
and inputs land at virtual times.
"""
from __future__ import annotations

import copy
import heapq
import os
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Iterable, List, Optional, Pattern, Sequence, Union

import grpc

from costar.v1 import costar_pb2 as pb
from costar.v1 import costar_pb2_grpc as pb_grpc
from costar.values import Variable

Patterns = Union[str, int, Sequence[Union[str, int]]]
Data = Union[str, bytes]

# ── Virtual time: integers in nanoseconds ─────────────────────────────


def us(n: float) -> int:
    """Microseconds, in nanoseconds."""
    return round(n * 1_000)


def ms(n: float) -> int:
    """Milliseconds, in nanoseconds."""
    return round(n * 1_000_000)


def seconds(n: float) -> int:
    """Seconds, in nanoseconds."""
    return round(n * 1_000_000_000)


# How long wait_for() waits by default, in virtual time.
DEFAULT_WAIT = seconds(10)

# How much of the trace a failure's message ends with.
RECENT_RECORDS = 12


class CostarError(Exception):
    """A call the server refused, or a simulation that failed."""

    def __init__(self, message: str, code: Optional[grpc.StatusCode] = None):
        super().__init__(message)
        self.code = code


class WaitTimeout(CostarError, AssertionError):
    """What a test waited for didn't happen by its virtual-time deadline."""


class ExpectationFailed(CostarError, AssertionError):
    """Something happened, and it wasn't what the test expected."""


def _call(method, request, **kwargs):
    try:
        return method(request, **kwargs)
    except grpc.RpcError as error:
        raise CostarError(f"{error.code().name}: {error.details()}", error.code()) from None


def _bytes(data: Data) -> bytes:
    return data.encode() if isinstance(data, str) else bytes(data)


def _hook_value(value: Any) -> str:
    """As costar writes values: true, 5, "text"."""
    return str(value).lower() if isinstance(value, bool) else str(value)


def _symbol(name: Union[str, int]) -> str:
    return hex(name) if isinstance(name, int) else name


# ── What the server returns ───────────────────────────────────────────


@dataclass(frozen=True)
class Record:
    """One trace record.  ``text`` is set for text records (console output,
    frames as "<device> <hex>", ...); ``value`` for the others."""

    index: int
    at: int
    machine: str
    machine_id: int
    label: str
    value: int
    text: Optional[str]

    @property
    def device(self) -> str:
        """The device of a frame (tx, rx), a drop, a write to memory (mem) or a
        register (reg, set); "" for other records."""
        if self.label in ("reg", "set"):
            return (self.text or "").rpartition("[")[0]
        if self.label in ("tx", "rx"):
            return (self.text or "").rpartition(" ")[0]
        return (self.text or "").partition("+" if self.label == "mem" else " ")[0] if self.label in ("drop", "mem") else ""

    @property
    def data(self) -> bytes:
        """A frame's bytes (tx, rx), or those written to memory (mem)."""
        return bytes.fromhex(self.text.rpartition(" ")[2]) if self.text and self.label in ("tx", "rx", "mem") else b""

    @property
    def register(self) -> Optional[int]:
        """The register written (reg, set); its value is ``value``."""
        if self.label not in ("reg", "set") or not self.text:
            return None
        return int(self.text[self.text.rindex("[") + 1:self.text.rindex("]=")])

    def __str__(self) -> str:
        """The record as costar's trace files write it."""
        if self.text is None:
            return f"{self.at} m{self.machine_id} {self.label} {self.value}"
        if not self.text:
            return f"{self.at} m{self.machine_id} {self.label}"
        return f"{self.at} m{self.machine_id} {self.label} {self.text}"


@dataclass(frozen=True)
class Status:
    session: int
    name: str
    now: int
    running: bool
    run_until: int
    trace_length: int
    error: str
    realtime: bool
    at_symbol: bool = False  # stopped where run_to() asked, and still there
    symbol_hits: int = 0  # how often the last run_to() came to its symbol
    inputs: int = 0  # how many it was ever given

    @staticmethod
    def _of(status: pb.SessionStatus) -> "Status":
        return Status(status.session, status.name, status.now_ns, status.running, status.run_until_ns,
                      status.trace_length, status.error, status.realtime, status.at_symbol, status.symbol_hits, status.inputs)


@dataclass(frozen=True)
class Device:
    name: str
    kind: str  # "channel", "registers" or "memory"
    irq: Optional[int]
    queued_frames: int = 0
    registers: dict = field(default_factory=dict)  # register -> value
    memory: bytes = b""
    pins: int = 0  # a chip's GPIO port: how many it has
    first_pin_register: int = 0  # ... and the register that drives pin 0 from outside


@dataclass(frozen=True)
class Thread:
    """A live RTOS thread and its use of its stack, in bytes."""

    name: str  # the RTOS's name, or "thread <n>"
    declared: int  # the stack size its RTOS gave it (0: unknown)
    limit: int  # what costar's stack check allows (0: not checked)
    used: int  # the most it has used so far


@dataclass(frozen=True)
class Machine:
    id: int
    name: str
    cpu_state: str  # "awake", "halted", "busy", "stopped" (by firmware) or "off"
    devices: dict  # name -> Device
    threads: list = field(default_factory=list)  # Thread, in creation order
    failure: str = ""  # why costar couldn't go on with its firmware, if it couldn't
    firmware: str = ""  # "target" (a target binary), "host" (an image built for the host), "qemu" or "" (none)


@dataclass(frozen=True)
class Snapshot:
    """A session's machines and devices at one instant."""

    now: int
    machines: dict  # name -> Machine

    def device(self, target: str) -> Device:
        """The device "machine.device"."""
        machine, _, device = target.partition(".")
        return self.machines[machine].devices[device]

    def register(self, target: str, reg: int) -> int:
        """A register of the registers device "machine.device" (0 if never written)."""
        return self.device(target).registers.get(reg, 0)

    @staticmethod
    def _of(snapshot: pb.Snapshot) -> "Snapshot":
        kinds = {pb.DeviceState.CHANNEL: "channel", pb.DeviceState.REGISTERS: "registers",
                 pb.DeviceState.MEMORY: "memory"}
        machines = {}
        for m in snapshot.machines:
            devices = {d.name: Device(d.name, kinds[d.kind], None if d.irq < 0 else d.irq, d.queued_frames,
                                      dict(d.registers), bytes(d.memory), d.pins, d.first_pin_register)
                       for d in m.devices}
            threads = [Thread(t.name, t.declared_bytes, t.limit_bytes, t.used_bytes) for t in m.threads]
            machines[m.name] = Machine(m.id, m.name, m.cpu_state, devices, threads, m.failure, m.firmware)
        return Snapshot(snapshot.now_ns, machines)


# ── The server ────────────────────────────────────────────────────────


class Client:
    """A connection to a costar-grpc server.  A context manager."""

    def __init__(self, address: str, *, connect_timeout: float = 10.0,
                 data: Optional[Iterable[Union[str, os.PathLike]]] = None):
        """``data``: where boards and parts are that scenarios name (default: those
        that come with costar, see costar.server.shipped_files())."""
        if data is None:
            from costar.server import shipped_files
            data = shipped_files()
        self.address = address
        self.data = [Path(d).resolve() for d in data]
        self._channel = grpc.insecure_channel(address)
        try:
            grpc.channel_ready_future(self._channel).result(timeout=connect_timeout)
        except grpc.FutureTimeoutError:
            self._channel.close()
            raise CostarError(f"cannot connect to costar-grpc at {address}") from None
        self._stub = pb_grpc.CostarStub(self._channel)

    def create_session(self, scenario: Union[str, os.PathLike, None] = None, *, text: Optional[str] = None,
                       images: Iterable[Union[str, os.PathLike]] = (),
                       state: Union[str, os.PathLike, None] = None) -> "Session":
        """A new session from a scenario file, or from ``text`` (then
        ``scenario``, if given, only names it: relative paths in it resolve
        from its directory).  Images, boards and parts are looked up next to the
        scenario, then in ``images``.  The server reads the files, so paths are the server's.
        With ``state``, a file from Session.save_state(), ``costar run --save-state``
        or the artifacts of a scenario that failed, the session starts from there."""
        if text is None:
            if scenario is None:
                raise ValueError("create_session() needs a scenario file or text")
            text = Path(scenario).read_text()
        request = pb.CreateSessionRequest(scenario_toml=text, image_dirs=[str(Path(d).resolve()) for d in (*images, *self.data)])
        if scenario is not None:
            request.scenario_path = str(Path(scenario).resolve())
        if state is not None:
            request.state_path = str(Path(state).resolve())
        return Session(self, Status._of(_call(self._stub.CreateSession, request)))

    def sessions(self) -> list:
        """The status of every session on the server."""
        return [Status._of(s) for s in _call(self._stub.ListSessions, pb.Empty()).sessions]

    def close(self) -> None:
        self._channel.close()

    def __enter__(self) -> "Client":
        return self

    def __exit__(self, *exc) -> None:
        self.close()


# ── Sessions ──────────────────────────────────────────────────────────


@dataclass(frozen=True)
class SavePoint:
    """An exact point in a session's run (Session.save())."""

    session: int
    point: int
    now: int
    cursors: tuple = field(repr=False, default=())
    parts: tuple = field(repr=False, default=())


@dataclass(frozen=True)
class Call:
    """A function call that is about to start: Session.call()."""

    function: str
    arguments: tuple  # of (name, value as text)

    def __str__(self) -> str:
        return f"{self.function}({', '.join(f'{n}={v}' if n else v for n, v in self.arguments)})"


class Hook:
    """What Session.hook() makes."""

    def __init__(self, session: "Session", machine: str, name: str, start: int, added: int,
                 then: Optional[Callable[[Record], None]]):
        self.session, self.machine, self.name = session, machine, name
        self._cursor = start
        self._added = added
        self._then = then

    def _made(self, record: Record) -> bool:
        if record.label != "hook" or record.machine != self.machine:
            return False
        return (record.text or "").startswith(self.name + ": ")

    def _match(self) -> pb.TraceMatch:
        return pb.TraceMatch(machine=self.machine, label="hook", contains=(self.name + ": ").encode())

    def records(self) -> list:
        """The trace's records of each time it happened."""
        return [r for r in self.session.trace() if self._made(r)]

    def wait(self, timeout: int = DEFAULT_WAIT) -> Record:
        """Run until it happens (again, after what the last wait() returned), and
        return the record.  Raises WaitTimeout if it doesn't within ``timeout``."""
        found = self.session._find(self._cursor, self._made, [self._match()], timeout)
        if not isinstance(found, Record):
            self.session.fail(f"{self.name} did not happen by {found} ns (waited {timeout} ns of virtual time)",
                              WaitTimeout)
        self._cursor = found.index + 1
        return found

    def remove(self) -> None:
        self.session._input(self.machine, 0, remove_hook=self.name)
        if self in self.session._hooks:
            self.session._hooks.remove(self)


class Session:
    """One simulated world on the server.  A context manager that destroys
    the session on exit."""

    def __init__(self, client: Client, status: Status):
        self.client = client
        self.id = status.session
        self.name = status.name
        self._stub = client._stub
        snapshot = self.inspect()
        self._machines = sorted(snapshot.machines.values(), key=lambda m: m.id)
        self._records: List[Record] = []  # the trace, as far as it was fetched
        self._rewinds: Optional[int] = None
        # wait_for() looks at records from here on: after its last match.
        self._cursor = 0
        self._readers: dict = {}  # consoles, channels, pins: each with a cursor of its own
        self._parts: dict = {}  # endpoint -> PythonPart
        self._parts_cursor = 0
        self._timers: list = []  # (time, number, function)
        self._timer_count = 0
        self._hooks: list = []

    def __repr__(self) -> str:
        return f"<costar.Session {self.id} {self.name!r}>"

    def __enter__(self) -> "Session":
        return self

    def __exit__(self, *exc) -> None:
        self.destroy()

    def destroy(self) -> None:
        _call(self._stub.DestroySession, pb.SessionRef(session=self.id))

    def save_state(self, file: Union[str, os.PathLike]) -> None:
        """Write this exact point of the run to a file, for Client.create_session(...,
        state=file) or ``costar run --from-state``, by the same version of costar.
        Only if every machine with firmware runs a target binary."""
        _call(self._stub.SaveState, pb.FileRequest(session=self.id, path=str(Path(file).resolve())))

    def start_profile(self, *files: Union[str, os.PathLike], shortest: int = 1000) -> None:
        """Find out where the time of the machines that run target binaries goes, from
        here to stop_profile(), which writes the files: ``*.folded`` has collapsed
        stacks, for flame graphs; ``*.json`` a timeline for Perfetto, without calls
        that are shorter than ``shortest``; anything else is a report.  Until then the
        session can't go back."""
        paths = [str(Path(f).resolve()) for f in files]
        _call(self._stub.StartProfile, pb.ProfileRequest(session=self.id, paths=paths, shortest_ns=shortest))

    def stop_profile(self) -> None:
        _call(self._stub.StopProfile, self._ref())

    def clone(self) -> "Session":
        """A new, paused session with this one's history, at this one's exact
        point in the run: a branch.  It has copies of this one's Python parts;
        what a test gave to at() stays with this one, and so do the Hook objects,
        though the branch's firmware goes on with what they do."""
        branch = Session(self.client, Status._of(_call(self._stub.CloneSession, self._ref())))
        branch._cursor = self._cursor
        branch._parts_cursor = self._parts_cursor
        for key, reader in self._readers.items():
            twin = copy.copy(reader)
            twin.session = branch
            twin._restore(reader._save())
            branch._readers[key] = twin
        for endpoint, part in self._parts.items():
            branch._parts[endpoint] = part.copy_for(branch)
        # Parts' own timers go along with them.
        twins = {id(part): branch._parts[endpoint] for endpoint, part in self._parts.items()}
        for time, _, function in sorted(self._timers, key=lambda timer: timer[:2]):
            twin = twins.get(id(getattr(function, "__self__", None)))
            if twin is not None:
                branch.at(time, getattr(twin, function.__name__))
        return branch

    # ── Running ───────────────────────────────────────────────────────

    def status(self) -> Status:
        return Status._of(_call(self._stub.Status, self._ref()))

    @property
    def now(self) -> int:
        """Virtual time, in nanoseconds."""
        return self.status().now

    def run(self, until: Optional[int] = None, *, realtime: bool = False) -> Status:
        """Start running in the background toward ``until`` (None: until
        nothing is left to happen); see pause() and status()."""
        if self._timers or self._serves_records():
            raise CostarError("a session with parts, timers or hooks in Python can't run in the background: "
                               "use run_until()")
        return self._run(until, realtime=realtime, wait=False)

    def run_until(self, until: Optional[int]) -> Status:
        """Run to virtual time ``until`` and return once there (or once
        nothing is left to happen, for None).  Raises if the simulation fails."""
        return self._advance(until)

    def run_for(self, duration: int) -> Status:
        """Run for ``duration`` more of virtual time."""
        return self.run_until(self.now + duration)

    def pause(self) -> Status:
        return Status._of(_call(self._stub.Pause, self._ref()))

    def at(self, time: int, function: Callable[[], None]) -> None:
        """Call ``function`` once the session reaches virtual time ``time``, while
        something runs it: for a test's own actions that depend on what they see.
        What the world itself does at that time comes first."""
        self._timer_count += 1
        heapq.heappush(self._timers, (max(time, self.now), self._timer_count, function))

    def seek(self, time: int) -> Status:
        """Rebuild the world and replay its history to ``time``; inputs
        after ``time`` are dropped.  wait_for() then looks at records after
        ``time`` only.  Python parts keep the state they have: save() and
        restore() bring theirs back too."""
        status = Status._of(_call(self._stub.Seek, pb.SeekRequest(session=self.id, time_ns=time)))
        self._go_back(status)
        return status

    def save(self) -> SavePoint:
        """Remember this exact point of the run, for restore()."""
        point = _call(self._stub.SavePoint, self._ref()).point
        cursors = (self._cursor, self._parts_cursor, {key: reader._save() for key, reader in self._readers.items()})
        parts = {endpoint: part.copy_for(self) for endpoint, part in self._parts.items()}
        hooks = [(hook, hook._cursor) for hook in self._hooks]
        return SavePoint(self.id, point, self.now, cursors, (parts, list(self._timers), hooks))

    def restore(self, saved: SavePoint) -> Status:
        """Go back to a save(), as often as wanted.  Everything is as it was then:
        the world, Python parts, and what consoles and wait_for() have read."""
        if saved.session != self.id:
            raise ValueError("that point is another session's")
        status = Status._of(_call(self._stub.RestorePoint, pb.Point(session=self.id, point=saved.point)))
        self._go_back(status)
        self._cursor, self._parts_cursor, readers = saved.cursors
        for key, reader in self._readers.items():
            if key in readers:
                reader._restore(readers[key])
        parts, timers, hooks = saved.parts
        self._hooks = [hook for hook, _ in hooks]
        for hook, cursor in hooks:
            hook._cursor = cursor
        for endpoint, part in parts.items():
            # The test may hold on to the part itself: give it its old state.
            if endpoint in self._parts:
                self._parts[endpoint].restore_from(part)
            else:
                self._parts[endpoint] = part.copy_for(self)
        for endpoint in [e for e in self._parts if e not in parts]:
            del self._parts[endpoint]
        self._timers = list(timers)
        return status

    # ── Running to a function ─────────────────────────────────────────
    # Only for a machine that runs a target binary.

    def run_to(self, machine: str, symbol: Union[str, int], *, hits: int = 1, timeout: int = DEFAULT_WAIT) -> Status:
        """Run until ``machine`` is about to execute ``symbol`` (a function's
        name, or an address), and return there; with ``hits``, when it is there
        for that time.  Called again, it goes on to the next time.  Raises
        WaitTimeout if that doesn't happen within ``timeout`` of virtual time
        (the session is then at the deadline)."""
        status = self._run_to(machine, symbol, hits, timeout)
        if not status.at_symbol:
            count = f" {hits} times (only {status.symbol_hits})" if hits > 1 else ""
            self.fail(f"{machine} did not reach {_symbol(symbol)}{count} by {status.now} ns "
                      f"(waited {timeout} ns of virtual time)", WaitTimeout)
        return status

    def count_calls(self, machine: str, symbol: Union[str, int], duration: int) -> int:
        """Run for ``duration`` of virtual time, and return how often ``machine``
        came to ``symbol``."""
        return self._run_to(machine, symbol, (1 << 64) - 1, duration).symbol_hits

    def run_until_return(self, machine: str, *, timeout: int = DEFAULT_WAIT) -> int:
        """At a function's first instruction (after run_to()): run until it returns
        to its caller.  Returns what it returned, if that is an integer that fits
        in a register."""
        registers = self.registers(machine)
        link = next((registers[name] for name in ("lr", "ra") if name in registers), None)
        if link is None:
            raise CostarError(f"{machine}'s CPU has no register for a return address")
        self.run_to(machine, link & ~1, timeout=timeout)
        registers = self.registers(machine)
        return registers["a0" if "a0" in registers else "r0"]

    def call(self, machine: str) -> Optional["Call"]:
        """The function that ``machine`` is about to start, after run_to(), and what
        it was called with: names and values as text (without debug information, the
        registers' values, without names).  None if it isn't at the start of one."""
        call = _call(self._stub.ReadCall, pb.MachineRef(session=self.id, machine=machine))
        return Call(call.function, tuple((a.name, a.value) for a in call.arguments)) if call.function else None

    def return_from_call(self, machine: str, value: int = 0) -> Status:
        """At a function's first instruction, after run_to(): have it left out, as if
        it had returned ``value`` at once."""
        return self._input(machine, 0, return_from_call=value)

    # ── Hooks ─────────────────────────────────────────────────────────

    def hook(self, machine: str, *, call: Patterns = (), at: Union[str, int, None] = None,
             watch: Union[str, int, None] = None, interrupt: Patterns = (), access: Patterns = (),
             arguments: Optional[dict] = None, returning: Any = None, skip: int = 0, times: int = 0,
             returns: Optional[int] = None, registers: Optional[dict] = None,
             log_return: bool = False, reads: bool = True, writes: bool = True, bytes: int = 0,
             then: Optional[Callable[[Record], None]] = None) -> "Hook":
        """Note, from now on, whenever ``machine`` comes to one of these:

        - ``call``: a function, by name; ``*`` and ``?`` are wildcards, and a list has
          several.  Only with these ``arguments`` ({parameter's name or number: value}),
          and only if it returns ``returning``.
        - ``at``: an instruction, such as "main+0x10" or an address.
        - ``watch``: a read or write of a variable, or of ``bytes`` at an address.
        - ``interrupt``: a handler's start, by the interrupt's name ("usart2",
          "SysTick") or number, or the handler's name.
        - ``access``: a read or write of a peripheral, "usart2" or "usart2.CR1".

        ``returns`` has the function return that value instead of being executed:
        ``hook("node", call="k_malloc", returns=0, skip=2, times=1)`` lets the third
        allocation fail.  ``registers`` sets CPU registers.  ``skip`` leaves out the
        first times, and ``times`` ends it after some.

        Each time is a trace record, in Hook.records(); a run goes on by itself, unless
        Hook.wait() waits for it.  ``then`` is called with each record soon after, while
        the session runs."""
        kinds = {"CALL": call, "ADDRESS": at, "WATCH": watch, "INTERRUPT": interrupt, "ACCESS": access}
        given = [(kind, what) for kind, what in kinds.items() if what is not None and what != () and what != []]
        if len(given) != 1:
            raise ValueError("hook() needs one of call, at, watch, interrupt and access")
        kind, what = given[0]
        names = [_symbol(what)] if isinstance(what, (str, int)) else [_symbol(w) for w in what]
        named = [pb.Hook.Named(name=str(n), value=_hook_value(v)) for n, v in (arguments or {}).items()]
        message = pb.Hook(on=pb.Hook.On.Value(kind), what=names, skip=skip, times=times, no_reads=not reads,
                          no_writes=not writes, bytes=bytes, log_return=log_return, result=returns,
                          returned=None if returning is None else _hook_value(returning),
                          arguments=named,
                          registers=[pb.Hook.Named(name=n, value=str(v)) for n, v in (registers or {}).items()])
        start = len(self.trace())
        if then is not None and not self._serves_records():
            self._parts_cursor = start
        added = self._input(machine, 0, add_hook=message)
        hook = Hook(self, machine, f"hook {added.inputs} of {machine}", start, added.now, then)
        self._hooks.append(hook)
        return hook

    # ── Waiting for the firmware ──────────────────────────────────────

    def wait_for(self, label: Optional[str] = None, text: Union[str, Pattern, None] = None, *,
                 machine: Optional[str] = None, value: Optional[int] = None,
                 timeout: int = DEFAULT_WAIT) -> Record:
        """Run until a trace record matches, and return it.

        A record matches if it has the label, ``text`` (a regular expression,
        searched for in the record's text: a console line, a frame's
        "<device> <hex>"), the machine (by name) and the value given.  The
        search starts after the record the previous wait_for() returned, so
        records that are already there count.  The session stops at the
        instant of the record, so what the test does next lands at a
        deterministic point.  Raises WaitTimeout if nothing matches within
        ``timeout`` of virtual time (the session is then at the deadline).
        """
        pattern = re.compile(text) if isinstance(text, str) else text
        machine_id = self._machine_id(machine) if machine is not None else None

        def matches(r: Record) -> bool:
            return ((label is None or r.label == label) and (machine_id is None or r.machine_id == machine_id)
                    and (value is None or r.value == value)
                    and (pattern is None or (r.text is not None and pattern.search(r.text) is not None)))

        # Stop at each record that could match; the server can't test the
        # regular expression.
        stop = pb.TraceMatch(machine=machine or "", label=label or "", value=value)
        found = self._find(self._cursor, matches, [stop], timeout)
        if isinstance(found, Record):
            self._cursor = found.index + 1
            return found
        what = ", ".join(f"{k}={v!r}" for k, v in
                         (("label", label), ("text", text), ("machine", machine), ("value", value)) if v is not None)
        self.fail(f"no record with {what or 'anything'} by {found} ns (waited {timeout} ns of virtual time)", WaitTimeout)

    def trace(self, start: int = 0, end: Optional[int] = None) -> list:
        """Trace records ``start`` to ``end`` (default: all so far)."""
        self._fetch()
        return self._records[start:end]

    def recent(self, count: int = RECENT_RECORDS, *, machine: Optional[str] = None) -> str:
        """The trace's last records, as lines of text."""
        records = [r for r in self.trace() if machine is None or r.machine == machine]
        lines = [f"  {r.at / 1e6:.6f} ms {r.machine} {r.label} {_shortened(r)}".rstrip() for r in records[-count:]]
        return "\n".join(lines) if lines else "  (nothing)"

    def fail(self, what: str, kind: type = None, *, machine: Optional[str] = None) -> None:
        """Raise an error (ExpectationFailed) that ends with the recent trace."""
        raise (kind or ExpectationFailed)(f"{self.name}: {what}\nThe trace until {self.now} ns ended with:\n"
                                          f"{self.recent(machine=machine)}")

    # ── What is on a machine ──────────────────────────────────────────

    def console(self, source: str, **options) -> "Console":
        """The text that a machine prints: "machine" for what its firmware logs, or
        "machine.device" for a UART's (see costar.console.Console)."""
        from costar.console import Console
        return self._reader(("console", source), lambda: Console(self, source, **options))

    def pin(self, device: str, number: int, **options) -> "Pin":
        """Pin ``number`` of the GPIO device "machine.device" (see costar.pins.Pin)."""
        from costar.pins import Pin
        return self._reader(("pin", device, number), lambda: Pin(self, device, number, **options))

    def led(self, device: str, number: int, *, active_low: bool = False) -> "Pin":
        """A pin with an LED: on when it is high, or low with ``active_low``."""
        return self.pin(device, number, active_low=active_low)

    def pwm(self, device: str, channel: int = 0) -> "PwmChannel":
        """A channel of the PWM device "machine.device" (see costar.pins.PwmChannel)."""
        from costar.pins import PwmChannel
        return self._reader(("pwm", device, channel), lambda: PwmChannel(self, device, channel))

    def channel(self, endpoint: str) -> "FrameReader":
        """What arrives at the channel "machine.device", and sending from it (see
        costar.buses.FrameReader)."""
        from costar.buses import FrameReader
        return self._reader(("channel", endpoint), lambda: FrameReader(self, endpoint))

    def can(self, endpoint: str) -> "CanChannel":
        """A CAN controller of the test's: a channel of a machine without firmware
        that is on the bus (see costar.buses.CanChannel)."""
        from costar.buses import CanChannel
        return self._reader(("can", endpoint), lambda: CanChannel(self, endpoint))

    def usb(self, host: str) -> "UsbHost":
        """costar's host at the other end of a USB cable: the name of the scenario's
        [[usb]] (see costar.usb.UsbHost)."""
        from costar.usb import UsbHost
        return self._reader(("usb", host), lambda: UsbHost(self, host))

    def i2c(self, controller: str) -> "I2cMonitor":
        """The transactions of an I2C controller, the channel "machine.device" (see
        costar.buses.I2cMonitor)."""
        from costar.buses import I2cMonitor
        return self._reader(("i2c", controller), lambda: I2cMonitor(self, controller))

    def spi(self, controller: str) -> "SpiMonitor":
        """The same for a SPI controller (see costar.buses.SpiMonitor)."""
        from costar.buses import SpiMonitor
        return self._reader(("spi", controller), lambda: SpiMonitor(self, controller))

    def attach(self, endpoint: str, part: "PythonPart") -> "PythonPart":
        """Have ``part`` (costar.parts.PythonPart) answer the frames that arrive
        at the channel "machine.device" from now on, while something runs the
        session.  Its answers are recorded as inputs, so seek() and clone() replay
        them exactly."""
        if endpoint in self._parts:
            raise CostarError(f"{endpoint} has a part already")
        self._machine_id(endpoint.partition(".")[0])
        if not self._serves_records():
            self._parts_cursor = len(self.trace())
        self._parts[endpoint] = part
        part.attached(self, endpoint)
        return part

    # ── Inputs ────────────────────────────────────────────────────────
    # Each takes effect at virtual time ``at``, or now if that is earlier
    # (the default), and is recorded: seek() and clone() replay it exactly.

    def deliver(self, endpoint: str, data: Data, *, at: int = 0, line: Union[str, Iterable[str]] = ()) -> Status:
        """A frame arrives at the channel "machine.device", as if the host
        typed ``data`` into a UART.  ``line`` is what is wrong with a UART's bytes:
        any of "noise", "framing", "parity", "break" and "overrun"."""
        return self._input(endpoint, at, deliver=_bytes(data), flags=_line_flags(line))

    write = deliver

    def send(self, endpoint: str, data: Data, *, at: int = 0, line: Union[str, Iterable[str]] = ()) -> Status:
        """The channel "machine.device" transmits a frame onto its wires
        (from a passive machine standing for a host, say).  ``line``: as deliver()'s."""
        return self._input(endpoint, at, send=_bytes(data), flags=_line_flags(line))

    def set_register(self, target: str, reg: int, value: int, *, at: int = 0) -> Status:
        return self._input(target, at, set_register=pb.RegisterWrite(reg=reg, value=value & 0xFFFF_FFFF))

    def write_memory(self, target: str, offset: int, data: Data, *, at: int = 0) -> Status:
        return self._input(target, at, write_memory=pb.MemoryWrite(offset=offset, data=_bytes(data)))

    def power(self, machine: str, action: str, *, at: int = 0) -> Status:
        """Switch a machine "off" or "on", or "reset" it."""
        actions = {"reset": pb.POWER_RESET, "off": pb.POWER_OFF, "on": pb.POWER_ON}
        if action not in actions:
            raise ValueError(f"power action must be one of {', '.join(actions)}")
        return self._input(machine, at, power=actions[action])

    def play(self, file: Union[str, os.PathLike], columns: dict, **options) -> int:
        """Play recorded data, a CSV file, into registers from now on; returns the
        time of its last row (see costar.recording.play)."""
        from costar.recording import play
        return play(self, file, columns, **options)

    # ── The firmware's variables ──────────────────────────────────────

    def variable(self, machine: str, expression: str) -> Variable:
        """A variable of the firmware's as it is now, with its type from the
        firmware's debug information (build it with -g).  ``expression`` may lead
        on into it: "settings.offsets[1].x", "current->mode"; "file.c:name" tells
        static ones of the same name apart."""
        request = pb.FindVariableRequest(session=self.id, machine=machine, expression=expression)
        return Variable(_call(self._stub.FindVariable, request), expression)

    def read(self, machine: str, expression: str) -> Any:
        """The value of variable(): a number, str, list or dict."""
        return self.variable(machine, expression).value

    def set(self, machine: str, expression: str, value: Any, *, at: int = 0) -> Status:
        """Give a variable a value of its type; a dict or list changes only the
        members it has.  An input: where the expression leads is found out now, and
        so are the other bits of a bit field's bytes."""
        variable = self.variable(machine, expression)
        found = variable._found
        for offset, data in variable.changes(value):
            self.write_variable(machine, found.name, data, offset=found.offset + offset, at=at)
        return self.status()

    def wait_until(self, condition: Callable[[], Any], *, every: int = ms(1), timeout: int = DEFAULT_WAIT) -> Any:
        """Run until ``condition()`` is true, asked at every ``every`` of virtual
        time from now on, and return what it returned."""
        deadline = self.now + timeout
        while True:
            result = condition()
            if result:
                return result
            now = self.now
            if now >= deadline:
                self.fail(f"the condition was still {result!r} at {now} ns (waited {timeout} ns of virtual time)", WaitTimeout)
            self.run_until(min(now + every, deadline))

    def read_variable(self, machine: str, name: Union[str, int], size: int = 0, *, offset: int = 0) -> bytes:
        """``size`` bytes (0: all) of a variable of the firmware's, as they
        are in its memory now.  ``name`` is a global or static variable, or,
        for a target binary, an address."""
        request = pb.ReadVariableRequest(session=self.id, machine=machine, name=_symbol(name), offset=offset, size=size)
        return _call(self._stub.ReadVariable, request).data

    def read_int(self, machine: str, name: Union[str, int], size: int = 0, *, offset: int = 0,
                 signed: bool = False) -> int:
        """The same, as a little-endian integer."""
        return int.from_bytes(self.read_variable(machine, name, size, offset=offset), "little", signed=signed)

    def write_variable(self, machine: str, name: Union[str, int], data: Data, *, offset: int = 0,
                       at: int = 0) -> Status:
        """Change a variable's bytes.  An input, as those above."""
        return self._input(machine, at, write_variable=pb.VariableWrite(name=_symbol(name), offset=offset,
                                                                        data=_bytes(data)))

    def registers(self, machine: str) -> dict:
        """The CPU's registers by GDB's names for them ("pc", "a0", "r0"): only of
        a machine that runs a target binary."""
        reply = _call(self._stub.ReadRegisters, pb.MachineRef(session=self.id, machine=machine))
        return {r.name: r.value for r in reply.registers}

    def set_cpu_register(self, machine: str, name: str, value: int, *, at: int = 0) -> Status:
        """Change a register of the CPU's.  An input, as those above."""
        return self._input(machine, at, write_register=pb.CpuRegisterWrite(name=name, value=value & (1 << 64) - 1))

    def inspect(self) -> Snapshot:
        return Snapshot._of(_call(self._stub.Inspect, self._ref()))

    # ── Files ─────────────────────────────────────────────────────────

    def write_trace(self, file: Union[str, os.PathLike]) -> None:
        """The trace so far, as costar's trace files are."""
        Path(file).write_text("".join(f"{r}\n" for r in self.trace()))

    def write_pcap(self, file: Union[str, os.PathLike]) -> None:
        """What the scenario's wires carried so far, for Wireshark: a pcapng file
        with an interface for each wire (Ethernet, CAN, or raw frames)."""
        try:
            with open(file, "wb") as out:
                for piece in self._stub.CapturePackets(self._ref()):
                    out.write(piece.data)
        except grpc.RpcError as error:
            raise CostarError(f"{error.code().name}: {error.details()}", error.code()) from None

    # ── Plants in Python ──────────────────────────────────────────────

    def lockstep(self, period: int, until: int, step: Callable[["PlantStep"], None]) -> Status:
        """Run to ``until``, calling ``step`` every ``period`` of virtual
        time from now on, as the world steps a built-in plant.

        Each call gets a PlantStep for its time t: the devices as they are
        just before t, and inputs that take effect at t, before the firmware
        runs at t.  The firmware can't tell it from a compiled plant, and
        since the inputs are recorded, seek() and clone() replay them.  (The
        plant's own Python state isn't rewound by a seek.)  The first step is
        at the current time; if the session already ran to it, the world's
        own events at that instant come first.
        """
        if period <= 0:
            raise ValueError("a plant's period must be positive")
        t = self.now
        while t <= until:
            if t > self.now:
                self.run_until(t - 1)
            step(PlantStep(self, t, self.inspect()))
            t += period
        return self.run_until(until)

    # ── Internals ─────────────────────────────────────────────────────

    def _ref(self) -> pb.SessionRef:
        return pb.SessionRef(session=self.id)

    def _machine_id(self, name: str) -> int:
        return self._machine(name).id

    def _machine(self, name: str) -> Machine:
        for m in self._machines:
            if m.name == name:
                return m
        raise ValueError(f"{self.name} has no machine named {name!r}")

    def _endpoint(self, target: str, kind: str) -> tuple:
        """"machine.device" apart, if there is such a device."""
        name, _, device = target.partition(".")
        machine = self._machine(name)
        if device not in machine.devices or machine.devices[device].kind != kind:
            names = ", ".join(d for d in machine.devices if machine.devices[d].kind == kind)
            raise ValueError(f"{name} has no {kind} device {device!r} (it has {names or 'none'})")
        return name, device

    def _reader(self, key: tuple, make: Callable) -> Any:
        if key not in self._readers:
            self._readers[key] = make()
        return self._readers[key]

    def _run(self, until: Optional[int], *, realtime: bool = False, wait: bool,
             stop_on: Sequence[pb.TraceMatch] = ()) -> Status:
        request = pb.RunRequest(session=self.id, realtime=realtime, wait=wait, stop_on_any=stop_on)
        if until is not None:
            request.until_ns = until
        return Status._of(_call(self._stub.Run, request))

    def _run_to(self, machine: str, symbol: Union[str, int], hits: int, timeout: int) -> Status:
        if self._parts or self._timers:
            raise CostarError("running to a symbol doesn't serve parts or timers in Python: use wait_for()")
        location = pb.CodeLocation(machine=machine, symbol=_symbol(symbol), hits=hits)
        request = pb.RunRequest(session=self.id, until_ns=self.now + timeout, wait=True, run_to=location)
        status = self._checked(Status._of(_call(self._stub.Run, request)))
        if self._serves_records():
            self._serve_parts()
        return status

    def _advance(self, until: Optional[int], stop_on: Sequence[pb.TraceMatch] = ()) -> Status:
        """Run to ``until``, or to a record that matches one of ``stop_on``,
        serving Python parts and timers on the way.  With ``stop_on`` it may stop
        elsewhere too: look, and go on."""
        if not self._timers and not self._serves_records():
            return self._checked(self._run(until, wait=True, stop_on=stop_on))
        self._serve_parts()  # what arrived in runs that didn't
        while True:
            timer = self._timers[0][0] if self._timers else None
            limit = until if timer is None or (until is not None and until < timer) else timer
            stops = list(stop_on) + [self._arrival(endpoint) for endpoint in self._parts]
            stops += [hook._match() for hook in self._hooks if hook._then is not None]
            before = self.now
            status = self._checked(self._run(limit, wait=True, stop_on=stops))
            served = self._serve_parts()
            while self._timers and self._timers[0][0] <= status.now:
                heapq.heappop(self._timers)[2]()
                served = True
            if until is not None and status.now >= until:
                # What parts answered at the very end still happens then.
                return self._checked(self._run(until, wait=True)) if served else status
            if stop_on or (not served and limit is None) or (not served and status.now == before and limit == status.now):
                return self.status() if served else status

    def _arrival(self, endpoint: str) -> pb.TraceMatch:
        machine, _, device = endpoint.partition(".")
        return pb.TraceMatch(machine=machine, label="rx", device=device)

    def _serves_records(self) -> bool:
        return bool(self._parts) or any(hook._then is not None for hook in self._hooks)

    def _serve_parts(self) -> bool:
        """Give parts the frames, and hooks the records, that arrived since the last time."""
        served = False
        records = self.trace(self._parts_cursor)
        self._parts_cursor += len(records)
        for record in records:
            for hook in list(self._hooks):
                if hook._then is not None and hook._made(record):
                    hook._then(record)
                    served = True
            if record.label != "rx":
                continue
            part = self._parts.get(f"{record.machine}.{record.device}")
            if part is not None:
                part.receive(record.data, record.at)
                served = True
        return served

    def _find(self, start: int, matches: Callable[[Record], bool], stop_on: Sequence[pb.TraceMatch],
              timeout: int) -> Union[Record, int]:
        """Run until a record from ``start`` on matches, and return it; or, if none
        does, the deadline."""
        status = self.status()
        deadline = status.now + timeout
        checked = start
        while True:
            for record in self.trace(checked):
                if matches(record):
                    return record
                checked = record.index + 1
            self._checked(status)
            if status.now >= deadline:
                return deadline
            status = self._advance(deadline, stop_on)

    def _fetch(self) -> None:
        """Bring ``_records`` up to date."""
        while True:
            request = pb.WatchRequest(session=self.id, from_index=len(self._records))
            reply = _call(self._stub.ReadTrace, request)
            if reply.rewinds != self._rewinds:
                self._rewinds = reply.rewinds
                if self._records:
                    self._records.clear()
                    continue
            for r in reply.records:
                self._records.append(Record(r.index, r.at_ns, self._machines[r.machine].name, r.machine, r.label, r.value,
                                            r.text if r.HasField("text") else None))
            if len(self._records) >= reply.length:
                return

    def _go_back(self, status: Status) -> None:
        self._cursor = self._parts_cursor = status.trace_length
        for reader in self._readers.values():
            reader._rewound(status)
        self._hooks = [hook for hook in self._hooks if hook._added <= status.now]
        for hook in self._hooks:
            hook._cursor = min(hook._cursor, status.trace_length)
        self._timers = [t for t in self._timers if t[0] > status.now]
        heapq.heapify(self._timers)

    def _checked(self, status: Status) -> Status:
        if status.error:
            raise CostarError(f"{self.name}: the simulation failed at {status.now} ns: {status.error}\n"
                              f"The trace ended with:\n{self.recent()}")
        return status

    def _input(self, target: str, at: int, **action) -> Status:
        return Status._of(_call(self._stub.Input, pb.InputRequest(session=self.id, target=target, at_ns=at, **action)))


# include/costar_uart.h
_LINE_ERRORS = {"parity": 0x01, "framing": 0x02, "noise": 0x04, "overrun": 0x08, "break": 0x10}


def _line_flags(errors: Union[str, Iterable[str]]) -> int:
    flags = 0
    for error in [errors] if isinstance(errors, str) else errors:
        if error not in _LINE_ERRORS:
            raise ValueError(f"line must be of {', '.join(_LINE_ERRORS)}, not {error!r}")
        flags |= _LINE_ERRORS[error]
    return flags


def _shortened(record: Record) -> str:
    """A record's value or text, on part of a line."""
    text = str(record.value) if record.text is None else record.text
    if record.label in ("tx", "rx"):
        data = record.data
        text = f"{record.device} {data.hex()}"
        if data and all(32 <= b < 127 or b in (9, 10, 13) for b in data):
            text = f"{record.device} {data.decode()!r}"
    text = text.replace("\n", "\\n")
    return text if len(text) <= 100 else text[:97] + "..."


class PlantStep:
    """What a Python plant sees at one step (see Session.lockstep)."""

    def __init__(self, session: Session, time: int, snapshot: Snapshot):
        self.session = session
        self.time = time
        self.snapshot = snapshot  # just before ``time``

    def register(self, target: str, reg: int) -> int:
        return self.snapshot.register(target, reg)

    def set_register(self, target: str, reg: int, value: int) -> None:
        self.session.set_register(target, reg, value, at=self.time)

    def deliver(self, endpoint: str, data: Data) -> None:
        self.session.deliver(endpoint, data, at=self.time)

    def send(self, endpoint: str, data: Data) -> None:
        self.session.send(endpoint, data, at=self.time)

    def write_memory(self, target: str, offset: int, data: Data) -> None:
        self.session.write_memory(target, offset, data, at=self.time)

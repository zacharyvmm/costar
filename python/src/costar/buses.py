"""What goes over a machine's channels: raw frames, CAN, and the transactions of I2C
and SPI controllers (include/costar_i2c.h, include/costar_spi.h)."""
from __future__ import annotations

import re
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Union

from costar.can import CanFrame
from costar.client import DEFAULT_WAIT, Record, WaitTimeout
from costar.v1 import costar_pb2 as pb

I2C_ACK, I2C_NACK_ADDRESS, I2C_NACK_DATA, I2C_BAD_REQUEST = 0, 1, 2, 3
SPI_OK, SPI_BAD_REQUEST = 0, 1

# ── Frames ────────────────────────────────────────────────────────────


class FrameReader:
    """The frames that arrive at a channel, "machine.device", each read once
    (Session.channel()), and sending from there: for a machine without firmware
    that stands for a peer."""

    def __init__(self, session, endpoint: str):
        self.session = session
        self.endpoint = endpoint
        self.machine, self.device = session._endpoint(endpoint, "channel")
        self._cursor = 0
        self._took: Optional[Record] = None

    @property
    def now(self) -> int:
        return self.session.now

    def send(self, data: bytes, *, at: int = 0) -> None:
        self.session.send(self.endpoint, data, at=at)

    def receive(self, *, timeout: int = DEFAULT_WAIT) -> bytes:
        """The next frame."""
        frame = self.poll(until=self.now + timeout)
        if frame is None:
            self.timed_out("no frame", self.now)
        return frame

    def poll(self, *, until: Optional[int]) -> Optional[bytes]:
        """The next frame, if one arrives until then (None: until nothing is left to happen)."""
        record = self._next(lambda data: True, until)
        return None if record is None else record.data

    def flush(self) -> None:
        """Skip what arrived until now."""
        self._cursor = len(self.session.trace())

    def timed_out(self, what: str, at: Optional[int]) -> None:
        self.session.fail(f"{what} at {self.endpoint}" + (f" by {at} ns" if at is not None else ""), WaitTimeout,
                          machine=self.machine)

    def _next(self, wanted, until: Optional[int]) -> Optional[Record]:
        """The next frame that is ``wanted``; those before it are skipped."""
        stop = pb.TraceMatch(machine=self.machine, label="rx", device=self.device)
        while True:
            for record in self.session.trace(self._cursor):
                self._cursor = record.index + 1
                if (record.label == "rx" and record.machine == self.machine and record.device == self.device
                        and wanted(record.data)):
                    return record
            now = self.now
            if until is not None and now >= until:
                return None
            before = len(self.session.trace())
            self.session._advance(until, [stop])
            if until is None and len(self.session.trace()) == before:
                return None

    def _save(self):
        return self._cursor

    def _restore(self, saved) -> None:
        self._cursor = saved

    def _rewound(self, status) -> None:
        self._cursor = status.trace_length


CAN_STATES = ("active", "warning", "passive", "bus-off")
_CAN_NEWS = re.compile(r"(?P<device>\S+) (?:error (?P<error>.*)|sent|lost arbitration|state|withdrawn) "
                       rf"(?P<state>{'|'.join(CAN_STATES)}) tec=(?P<tec>\d+) rec=(?P<rec>\d+)")


@dataclass(frozen=True)
class CanState:
    """What a [[can]] bus told a controller."""

    at: int  # ns
    state: str  # one of CAN_STATES
    tec: int  # its transmit error counter
    rec: int  # its receive error counter
    error: str = ""  # what went wrong with its frame: "ack", "bit0", "stuff", ...


class CanChannel(FrameReader):
    """A CAN controller of the test's (Session.can()): costar.can.CanFrames instead of
    bytes."""

    def send(self, frame: Union[CanFrame, int], data: bytes = b"", *, at: int = 0, **options) -> CanFrame:
        """Send a frame, or an identifier and data: send(0x123, b"\\1\\2")."""
        if not isinstance(frame, CanFrame):
            frame = CanFrame(frame, data, **options)
        super().send(frame.encode(), at=at)
        return frame

    def receive(self, id: Optional[int] = None, *, timeout: int = DEFAULT_WAIT) -> CanFrame:
        """The next frame (with this identifier: others are skipped)."""
        deadline = self.now + timeout
        record = self._next(lambda data: id is None or CanFrame.decode(data).id == id, deadline)
        if record is None:
            self.timed_out("no CAN frame" + (f" {id:#x}" if id is not None else ""), deadline)
        return CanFrame.decode(record.data)

    def wait_state(self, state: str, *, timeout: int = DEFAULT_WAIT) -> "CanState":
        """Run until this controller on a [[can]] bus is "active", "warning",
        "passive" or "bus-off", by what the bus told it last: at once if it is."""
        if state not in CAN_STATES:
            raise ValueError(f"state must be one of {', '.join(CAN_STATES)}")
        news = [n for n in map(self._news, self.session.trace()) if n is not None]
        if news and news[-1].state == state:
            return news[-1]

        def comes(record: Record) -> bool:
            told = self._news(record)
            return told is not None and told.state == state

        stop = pb.TraceMatch(machine=self.machine, label="can")
        found = self.session._find(len(self.session.trace()), comes, [stop], timeout)
        if isinstance(found, int):
            self.timed_out(f"no {state} CAN controller", found)
        return self._news(found)

    def errors(self) -> List["CanState"]:
        """What the bus told this controller of its errors so far."""
        return [n for n in map(self._news, self.session.trace()) if n is not None and n.error]

    def _news(self, record: Record) -> Optional["CanState"]:
        if record.label != "can" or record.machine != self.machine or not record.text:
            return None
        match = _CAN_NEWS.fullmatch(record.text)
        if match is None or match["device"] != self.device:
            return None
        return CanState(record.at, match["state"], int(match["tec"]), int(match["rec"]), match["error"] or "")

    def poll(self, *, until: Optional[int]) -> Optional[CanFrame]:
        data = super().poll(until=until)
        return None if data is None else CanFrame.decode(data)


# ── I2C ───────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class I2cMessage:
    read: bool
    length: int
    data: bytes = b""  # a write's
    stop: bool = False
    restart: bool = False
    hold: bool = False


@dataclass(frozen=True)
class I2cRequest:
    address: int
    ten_bits: bool
    messages: List[I2cMessage]

    @staticmethod
    def decode(frame: bytes) -> Optional["I2cRequest"]:
        """None: it isn't one."""
        if len(frame) < 3:
            return None
        word, left, messages = int.from_bytes(frame[:2], "big"), frame[3:], []
        while left:
            if len(left) < 3 or left[0] & ~0x0F:
                return None
            flags, length = left[0], int.from_bytes(left[1:3], "big")
            read = bool(flags & 1)
            data = b"" if read else left[3:3 + length]
            if not read and len(data) < length:
                return None
            left = left[3 + len(data):]
            messages.append(I2cMessage(read, length, data, bool(flags & 2), bool(flags & 4), bool(flags & 8)))
        return I2cRequest(word & 0x3FF, bool(word & 0x8000), messages) if messages else None


@dataclass(frozen=True)
class I2cTransaction:
    """A transfer on an I2C bus, with its answer."""

    at: int
    address: int
    written: bytes  # what the controller wrote, all messages together
    read: bytes  # what it got
    acknowledged: bool
    messages: List[I2cMessage] = field(default_factory=list, repr=False)

    def __str__(self) -> str:
        parts = [f"{self.address:#04x}"]
        if self.written:
            parts.append(f"write {self.written.hex(' ')}")
        if self.read or any(m.read for m in self.messages):
            parts.append(f"read {self.read.hex(' ')}")
        return " ".join(parts) + ("" if self.acknowledged else " (not acknowledged)")


@dataclass(frozen=True)
class I2cExpected:
    """What a transaction should look like: only what is given counts."""

    address: Optional[int] = None
    written: Optional[bytes] = None
    read: Optional[bytes] = None
    acknowledged: Optional[bool] = None

    def matches(self, t: I2cTransaction) -> bool:
        return all(wanted is None or wanted == getattr(t, name) for name, wanted in vars(self).items())

    def __str__(self) -> str:
        return ", ".join(f"{name} {value:#04x}" if name == "address" else f"{name} {value.hex(' ') if isinstance(value, bytes) else value}"
                         for name, value in vars(self).items() if value is not None) or "any transaction"


class _Monitor:
    """The transactions of a controller: its requests, each with the reply that
    comes back."""

    def __init__(self, session, controller: str):
        self.session = session
        self.controller = controller
        self.machine, self.device = session._endpoint(controller, "channel")
        self._cursor = 0
        self._request: Optional[Record] = None
        self._tail: tuple = ()  # what a subclass keeps from one record to the next

    def transactions(self) -> list:
        """Those that ended since the last call or wait."""
        out = []
        for record in self.session.trace(self._cursor):
            self._cursor = record.index + 1
            done = self._look(record)
            if done is not None:
                out.append(done)
        return out

    def flush(self) -> None:
        """Skip those that ended until now."""
        self.transactions()

    def _wait(self, matches, what: str, timeout: int):
        """The next transaction that matches; those before it are skipped."""
        deadline = self.session.now + timeout
        stop = pb.TraceMatch(machine=self.machine, label="rx", device=self.device)
        seen = []
        while True:
            for record in self.session.trace(self._cursor):
                self._cursor = record.index + 1
                done = self._look(record)
                if done is None:
                    continue
                if matches(done):
                    return done
                seen.append(done)
            if self.session.now >= deadline:
                shown = "".join(f"\n  {t.at} ns: {t}" for t in seen[-8:])
                self.session.fail(f"{self.controller} had no transaction with {what} by {deadline} ns (waited {timeout} ns "
                                  f"of virtual time).  " + (f"It had:{shown}" if seen else "It had none."), WaitTimeout,
                                  machine=self.machine)
            self.session._advance(deadline, [stop])

    def _expect(self, expected: Sequence, timeout: int) -> list:
        """The next transactions are these, one after another, with no others."""
        deadline = self.session.now + timeout
        out = []
        for number, one in enumerate(expected, 1):
            done = self._wait(lambda t: True, str(one), max(deadline - self.session.now, 0))
            if not one.matches(done):
                self.session.fail(f"transaction {number} of {self.controller} should have {one}, and was {done} at "
                                  f"{done.at} ns", machine=self.machine)
            out.append(done)
        return out

    def _look(self, record: Record):
        if record.machine != self.machine or record.label not in ("tx", "rx") or record.device != self.device:
            return None
        if record.label == "tx":
            self._request = record
            return None
        request, self._request = self._request, None
        return None if request is None else self._pair(request, record)

    def _pair(self, request: Record, reply: Record):
        raise NotImplementedError

    def _save(self):
        return self._cursor, self._request, self._tail

    def _restore(self, saved) -> None:
        self._cursor, self._request, self._tail = saved

    def _rewound(self, status) -> None:
        self._cursor, self._request, self._tail = status.trace_length, None, ()


class I2cMonitor(_Monitor):
    def _pair(self, request: Record, reply: Record) -> Optional[I2cTransaction]:
        asked, answer = I2cRequest.decode(request.data), reply.data
        if asked is None or len(answer) < 4 or answer[:3] != request.data[:3]:
            return None
        written = b"".join(m.data for m in asked.messages)
        return I2cTransaction(request.at, asked.address, written, answer[4:], answer[3] == I2C_ACK, asked.messages)

    def wait(self, address: Optional[int] = None, *, written: Optional[bytes] = None, read: Optional[bytes] = None,
             acknowledged: Optional[bool] = None, timeout: int = DEFAULT_WAIT) -> I2cTransaction:
        """The next transaction with all that is given; others are skipped."""
        expected = I2cExpected(address, written, read, acknowledged)
        return self._wait(expected.matches, str(expected), timeout)

    def expect(self, *expected: I2cExpected, timeout: int = DEFAULT_WAIT) -> List[I2cTransaction]:
        """The next transactions are exactly these."""
        return self._expect(expected, timeout)


# ── SPI ───────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class SpiRequest:
    chip_select: int
    select: bool
    deselect: bool
    length: int
    wanted: int
    data: bytes

    @staticmethod
    def decode(frame: bytes) -> Optional["SpiRequest"]:
        """None: it isn't one."""
        if len(frame) < 7:
            return None
        length, wanted = int.from_bytes(frame[3:5], "big"), int.from_bytes(frame[5:7], "big")
        if frame[2] & ~3 or wanted > length or len(frame) - 7 > length:
            return None
        return SpiRequest(frame[0], bool(frame[2] & 1), bool(frame[2] & 2), length, wanted, frame[7:])


@dataclass(frozen=True)
class SpiTransaction:
    """From a chip select's going active to its release."""

    at: int
    chip_select: int
    sent: bytes
    received: bytes  # what the controller kept of it: a write's answer may be left out

    def __str__(self) -> str:
        return f"chip select {self.chip_select}, sent {self.sent.hex(' ')}, received {self.received.hex(' ')}"


@dataclass(frozen=True)
class SpiExpected:
    """What a transaction should look like: only what is given counts."""

    chip_select: Optional[int] = None
    sent: Optional[bytes] = None  # all of it
    command: Optional[bytes] = None  # how it begins
    received: Optional[bytes] = None

    def matches(self, t: SpiTransaction) -> bool:
        return ((self.chip_select is None or self.chip_select == t.chip_select) and (self.sent is None or self.sent == t.sent)
                and (self.command is None or t.sent.startswith(self.command))
                and (self.received is None or self.received == t.received))

    def __str__(self) -> str:
        return ", ".join(f"{name.replace('_', ' ')} {value.hex(' ') if isinstance(value, bytes) else value}"
                         for name, value in vars(self).items() if value is not None) or "any transaction"


class SpiMonitor(_Monitor):
    def _pair(self, request: Record, reply: Record) -> Optional[SpiTransaction]:
        asked, answer = SpiRequest.decode(request.data), reply.data
        if asked is None or len(answer) < 3 or answer[:2] != request.data[:2] or answer[2] != SPI_OK:
            return None
        ended = None
        if self._tail and (asked.select or self._tail[0].chip_select != asked.chip_select):
            ended, self._tail = self._tail[0], ()
        begun = self._tail[0] if self._tail else SpiTransaction(request.at, asked.chip_select, b"", b"")
        begun = SpiTransaction(begun.at, begun.chip_select, begun.sent + asked.data.ljust(asked.length, b"\0"),
                               begun.received + answer[3:])
        if not asked.deselect:
            self._tail = (begun,)
            return ended
        self._tail = ()
        # One that was cut short by this one, if any, is of no more interest.
        return begun if begun.sent else ended

    def wait(self, chip_select: Optional[int] = None, *, sent: Optional[bytes] = None, command: Optional[bytes] = None,
             received: Optional[bytes] = None, timeout: int = DEFAULT_WAIT) -> SpiTransaction:
        """The next transaction with all that is given; others are skipped."""
        expected = SpiExpected(chip_select, sent, command, received)
        return self._wait(expected.matches, str(expected), timeout)

    def expect(self, *expected: SpiExpected, timeout: int = DEFAULT_WAIT) -> List[SpiTransaction]:
        """The next transactions are exactly these."""
        return self._expect(expected, timeout)

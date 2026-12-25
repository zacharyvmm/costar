"""ISO-TP (ISO 15765-2): messages longer than a CAN frame.

IsoTp is the protocol alone: it takes frames and the time, and says what to
send and when.  IsoTpLink runs one from a test, over a channel; a PythonPart
that simulates an ECU can use an IsoTp of its own.

    link = IsoTpLink(session.can("tester.can"), tx_id=0x7E0, rx_id=0x7E8)
    link.send(bytes(100))
    answer = link.receive(timeout=costar.ms(50))
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Deque, List, Optional

from costar.can import CanFrame, fd_length
from costar.client import CostarError, ms

# Kinds of frames: the first byte's high nibble.
_SINGLE, _FIRST, _CONSECUTIVE, _FLOW = 0, 1, 2, 3
# Flow control's status.
_CONTINUE, _WAIT, _OVERFLOW = 0, 1, 2


class IsoTpError(CostarError):
    """The other side broke the protocol, or stopped answering."""


@dataclass(frozen=True)
class IsoTpConfig:
    tx_id: int
    rx_id: int
    extended_ids: bool = False  # 29-bit identifiers
    # Extended addressing: a target address before the protocol's own bytes.
    tx_address: Optional[int] = None
    rx_address: Optional[int] = None
    fd: bool = False
    frame_size: int = 0  # of the frames sent; 0: 8, or 64 with CAN FD
    padding: Optional[int] = 0xCC  # fills frames to 8 bytes; None: short frames stay short
    # What this side asks of a sender: consecutive frames between flow controls
    # (0: all of them), and the least time between them.
    block_size: int = 0
    separation_time: int = 0  # ns
    timeout: int = ms(1000)  # N_Bs, N_Cr: for the other side's next frame
    max_waits: int = 10  # flow controls in a row that say "wait"
    max_length: int = 0xFFFF_FFFF  # of a message received; a longer one is refused

    def size(self) -> int:
        return self.frame_size or (64 if self.fd else 8)


def _encode_separation(time: int) -> int:
    """STmin: 0 to 127 ms, or 100 to 900 us; never less than asked for."""
    if time <= 0:
        return 0
    hundreds = -(-time // 100_000)
    if hundreds <= 9:
        return 0xF0 + hundreds
    return min(-(-time // 1_000_000), 0x7F)


def _decode_separation(byte: int) -> int:
    if byte <= 0x7F:
        return byte * 1_000_000
    if 0xF1 <= byte <= 0xF9:
        return (byte - 0xF0) * 100_000
    return 0x7F * 1_000_000  # reserved: the longest


@dataclass
class _Sending:
    data: bytes
    sent: int
    sequence: int = 1
    left_in_block: Optional[int] = None  # None: no flow control has come yet
    separation: int = 0
    waits: int = 0


@dataclass
class _Receiving:
    length: int
    data: bytearray = field(default_factory=bytearray)
    sequence: int = 1
    left_in_block: int = 0  # 0: no limit


class IsoTp:
    """One side of a connection.  Give it frames with receive() and the time with
    poll(); each returns what to send now.  next_time is when to poll() again."""

    def __init__(self, config: IsoTpConfig):
        self.config = config
        self.messages: Deque[bytes] = deque()  # whole messages received
        self.next_time: Optional[int] = None
        self._waiting: Deque[bytes] = deque()
        self._sending: Optional[_Sending] = None
        self._receiving: Optional[_Receiving] = None
        self._send_at: Optional[int] = None  # the next consecutive frame
        self._answer_by: Optional[int] = None  # its flow control
        self._more_by: Optional[int] = None  # the sender's next consecutive frame

    @property
    def idle(self) -> bool:
        """Nothing is being sent."""
        return self._sending is None and not self._waiting

    def send(self, data: bytes, now: int) -> List[CanFrame]:
        """Send a message, after those already waiting."""
        if not data:
            raise ValueError("an ISO-TP message has at least one byte")
        self._waiting.append(bytes(data))
        return self._start_next(now)

    def receive(self, frame: CanFrame, now: int) -> List[CanFrame]:
        """A frame arrived.  Other identifiers' are ignored."""
        c = self.config
        if frame.id != c.rx_id or frame.extended != c.extended_ids or frame.remote:
            return []
        data = frame.data
        if c.rx_address is not None:
            if not data or data[0] != c.rx_address:
                return []
            data = data[1:]
        if not data:
            return []
        kind = data[0] >> 4
        if kind == _SINGLE:
            out = self._single(data)
        elif kind == _FIRST:
            out = self._first(data, now)
        elif kind == _CONSECUTIVE:
            out = self._consecutive(data, now)
        elif kind == _FLOW:
            out = self._flow(data, now)
        else:
            out = []  # reserved: ignored
        self._note_time()
        return out

    def poll(self, now: int) -> List[CanFrame]:
        """What is due by now.  Raises IsoTpError if the other side is late."""
        out = []
        if self._answer_by is not None and now >= self._answer_by:
            self.reset()
            raise IsoTpError(f"ISO-TP: no flow control from {self.config.rx_id:#x} within {self.config.timeout} ns")
        if self._more_by is not None and now >= self._more_by:
            self._receiving = self._more_by = None
            self._note_time()
            raise IsoTpError(f"ISO-TP: no consecutive frame from {self.config.rx_id:#x} within {self.config.timeout} ns")
        if self._send_at is not None and now >= self._send_at:
            out = self._continue(now)
        self._note_time()
        return out

    def reset(self) -> None:
        """Give up on what is being sent and received."""
        self._waiting.clear()
        self._sending = self._receiving = None
        self._send_at = self._answer_by = self._more_by = self.next_time = None

    # ── Sending ───────────────────────────────────────────────────────

    def _start_next(self, now: int) -> List[CanFrame]:
        if self._sending is not None or not self._waiting:
            return []
        data = self._waiting.popleft()
        room = self.config.size() - (0 if self.config.tx_address is None else 1)
        if len(data) <= min(7, room - 1):
            out = [self._frame(bytes([len(data)]) + data)] + self._start_next(now)
        elif len(data) <= room - 2 and self.config.size() > 8:
            out = [self._frame(bytes([0, len(data)]) + data)] + self._start_next(now)
        else:
            if len(data) <= 0xFFF:
                head = bytes([_FIRST << 4 | len(data) >> 8, len(data) & 0xFF])
            else:
                head = bytes([_FIRST << 4, 0]) + len(data).to_bytes(4, "big")
            count = room - len(head)
            self._sending = _Sending(data, count)
            self._answer_by = now + self.config.timeout
            out = [self._frame(head + data[:count])]
        self._note_time()
        return out

    def _flow(self, data: bytes, now: int) -> List[CanFrame]:
        sending = self._sending
        if sending is None or self._answer_by is None or len(data) < 3:
            return []  # nobody asked
        status = data[0] & 0x0F
        if status == _WAIT:
            sending.waits += 1
            if sending.waits > self.config.max_waits:
                self.reset()
                raise IsoTpError(f"ISO-TP: {self.config.rx_id:#x} asked to wait more than {self.config.max_waits} times")
            self._answer_by = now + self.config.timeout
            return []
        if status != _CONTINUE:
            self.reset()
            raise IsoTpError(f"ISO-TP: {self.config.rx_id:#x} " +
                             ("has no room for the message" if status == _OVERFLOW else f"sent flow status {status}"))
        sending.waits = 0
        sending.left_in_block = data[1] or None
        sending.separation = _decode_separation(data[2])
        self._answer_by = None
        return self._continue(now)

    def _continue(self, now: int) -> List[CanFrame]:
        """Consecutive frames, until the block ends or time must pass."""
        out, sending = [], self._sending
        self._send_at = None
        room = self.config.size() - (0 if self.config.tx_address is None else 1) - 1
        while True:
            piece = sending.data[sending.sent:sending.sent + room]
            out.append(self._frame(bytes([_CONSECUTIVE << 4 | sending.sequence]) + piece))
            sending.sent += len(piece)
            sending.sequence = (sending.sequence + 1) & 0x0F
            if sending.sent == len(sending.data):
                self._sending = None
                return out + self._start_next(now)
            if sending.left_in_block is not None:
                sending.left_in_block -= 1
                if sending.left_in_block == 0:
                    self._answer_by = now + self.config.timeout
                    return out
            if sending.separation > 0:
                self._send_at = now + sending.separation
                return out

    # ── Receiving ─────────────────────────────────────────────────────

    def _single(self, data: bytes) -> List[CanFrame]:
        length, start = data[0] & 0x0F, 1
        if length == 0 and len(data) > 7:  # CAN FD's longer ones
            length, start = data[1], 2
        if 0 < length <= len(data) - start:
            self._receiving = self._more_by = None  # it ends an unfinished message
            self.messages.append(data[start:start + length])
        return []

    def _first(self, data: bytes, now: int) -> List[CanFrame]:
        if len(data) < 7:
            return []
        length, start = (data[0] & 0x0F) << 8 | data[1], 2
        if length == 0:
            length, start = int.from_bytes(data[2:6], "big"), 6
        if length > self.config.max_length:
            return [self._frame(bytes([_FLOW << 4 | _OVERFLOW, 0, 0]))]
        if length <= len(data) - start:
            return []  # it would have fitted in a single frame
        self._receiving = _Receiving(length, bytearray(data[start:]))
        return [self._ask_for_more(now)]

    def _ask_for_more(self, now: int) -> CanFrame:
        self._receiving.left_in_block = self.config.block_size
        self._more_by = now + self.config.timeout
        separation = _encode_separation(self.config.separation_time)
        return self._frame(bytes([_FLOW << 4 | _CONTINUE, self.config.block_size, separation]))

    def _consecutive(self, data: bytes, now: int) -> List[CanFrame]:
        receiving = self._receiving
        if receiving is None:
            return []
        sequence = data[0] & 0x0F
        if sequence != receiving.sequence:
            self._receiving = self._more_by = None
            self._note_time()
            raise IsoTpError(f"ISO-TP: consecutive frame {sequence} from {self.config.rx_id:#x}, not {receiving.sequence}")
        receiving.sequence = (sequence + 1) & 0x0F
        receiving.data += data[1:]
        self._more_by = now + self.config.timeout
        if len(receiving.data) >= receiving.length:
            self.messages.append(bytes(receiving.data[:receiving.length]))
            self._receiving = self._more_by = None
            return []
        if receiving.left_in_block > 0:
            receiving.left_in_block -= 1
            if receiving.left_in_block == 0:
                return [self._ask_for_more(now)]
        return []

    # ── Frames ────────────────────────────────────────────────────────

    def _frame(self, data: bytes) -> CanFrame:
        c = self.config
        if c.tx_address is not None:
            data = bytes([c.tx_address]) + data
        length = max(len(data), 8) if c.padding is not None else len(data)
        if c.fd:
            length = fd_length(length)
        data = data.ljust(length, bytes([c.padding if c.padding is not None else 0xCC]))
        return CanFrame(c.tx_id, data, extended=c.extended_ids, fd=c.fd)

    def _note_time(self) -> None:
        times = [t for t in (self._send_at, self._answer_by, self._more_by) if t is not None]
        self.next_time = min(times) if times else None


class IsoTpLink:
    """An ISO-TP connection that a test uses: ``can`` is where it sends and
    receives (Session.can()).  Everything it does is an input at a virtual time,
    so it is the same in every run."""

    def __init__(self, can, tx_id: int, rx_id: int, **config):
        self.can = can
        self.protocol = IsoTp(IsoTpConfig(tx_id, rx_id, **config))

    def send(self, data: bytes) -> None:
        """Send a message, and return when its last frame is sent."""
        self._transmit(self.protocol.send(bytes(data), self.can.now))
        while not self.protocol.idle:
            self._step(None)

    def receive(self, timeout: int = ms(1000)) -> bytes:
        """The next whole message.  Raises WaitTimeout if none *starts* within
        ``timeout``."""
        deadline = self.can.now + timeout
        while not self.protocol.messages:
            self._step(deadline)
        return self.protocol.messages.popleft()

    def request(self, data: bytes, timeout: int = ms(1000)) -> bytes:
        """Send a message and return the next one received."""
        self.send(data)
        return self.receive(timeout)

    def flush(self) -> None:
        """Forget messages and frames received so far."""
        self.protocol.messages.clear()
        self.can.flush()

    def _step(self, deadline: Optional[int]) -> None:
        """To the next frame that arrives, or time that the protocol waits for."""
        due = self.protocol.next_time
        limit = deadline if due is None else due
        frame = self.can.poll(until=limit)
        if frame is not None:
            self._transmit(self.protocol.receive(frame, self.can.now))
        elif due is not None:
            self._transmit(self.protocol.poll(self.can.now))
        else:
            self.can.timed_out(f"no ISO-TP message from {self.protocol.config.rx_id:#x}", deadline)

    def _transmit(self, frames: List[CanFrame]) -> None:
        for frame in frames:
            self.can.send(frame)

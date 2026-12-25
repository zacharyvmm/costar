"""Off-chip parts written in Python, for tests.

    class Echo(PythonPart):
        def receive(self, frame, at):
            self.send(bytes(reversed(frame)))

    session.attach("board.uart", Echo())

A part is on a channel of a machine without firmware, wired to the firmware's
controller.  The session stops when a frame arrives there, the part answers, and
the answer is recorded as an input: so runs are the same every time, and seek()
and clone() replay the answers without the part.  An answer leaves at the instant
that the request arrived; with target binaries, at the end of that quantum (1 us,
unless the scenario says otherwise).

I2cBus and SpiBus take the bus's frames apart, for parts that see bytes: I2cPart,
RegisterPart, SpiPart.  Common parts also come as data files, which need no Python
(docs/ARCHITECTURE.md, "Parts described by data").
"""
from __future__ import annotations

import copy
from typing import Any, Dict, List, Optional

from costar.buses import (I2C_ACK, I2C_BAD_REQUEST, I2C_NACK_ADDRESS, I2C_NACK_DATA, SPI_BAD_REQUEST, SPI_OK, I2cRequest,
                          SpiRequest)
from costar.can import CanFrame
from costar.isotp import IsoTp, IsoTpConfig, IsoTpError


class PythonPart:
    """Something that answers frames.  Override receive()."""

    session: Any = None
    endpoint: str = ""

    def attached(self, session, endpoint: str) -> None:
        """Session.attach() calls this."""
        self.session = session
        self.endpoint = endpoint

    def receive(self, frame: bytes, at: int) -> None:
        """A frame arrived at virtual time ``at``."""
        raise NotImplementedError

    def send(self, frame: bytes, *, after: int = 0) -> None:
        """Send a frame from the part's channel, now or ``after`` that long."""
        self.session.send(self.endpoint, frame, at=self.session.now + after)

    def copy_for(self, session) -> "PythonPart":
        """A copy of the part and its state, for another session or a save point."""
        twin = copy.copy(self)
        twin.restore_from(self)
        twin.session = session
        return twin

    def restore_from(self, other: "PythonPart") -> None:
        """Take over another's state: everything but its session.  Objects that must
        not be copied (a log that a test reads) can be kept by overriding this."""
        state = {k: v for k, v in other.__dict__.items() if k != "session"}
        # Deeply, but never the session, which a member may know too.
        memo = {id(other.session): self.session if self.session is not None else other.session}
        self.__dict__.update(copy.deepcopy(state, memo))


# ── I2C ───────────────────────────────────────────────────────────────


class I2cPart:
    """A part on an I2C bus.  Override what it does."""

    def start(self, read: bool) -> bool:
        """It is addressed, for reading or writing; False: it doesn't acknowledge."""
        return True

    def write(self, byte: int) -> bool:
        """A byte is written to it; False: it doesn't acknowledge."""
        return False

    def read(self) -> int:
        """A byte is read from it."""
        return 0xFF

    def stop(self) -> None:
        """The transaction ends."""


class RegisterPart(I2cPart):
    """An I2C part with registers of one or more bytes behind an address, as most
    sensors are.  ``registers`` maps addresses to values; on_write() and on_read()
    can be overridden."""

    def __init__(self, registers: Optional[Dict[int, int]] = None, *, address_bytes: int = 1, register_bytes: int = 1,
                 little_endian: bool = False, auto_increment: bool = True):
        self.registers = dict(registers or {})
        self.address_bytes = address_bytes
        self.register_bytes = register_bytes
        self.order = "little" if little_endian else "big"
        self.auto_increment = auto_increment
        self.pointer = 0
        self._address: List[int] = []
        self._written: List[int] = []
        self._to_read: List[int] = []

    def on_read(self, register: int) -> int:
        """The value of a register that is being read."""
        return self.registers.get(register, 0)

    def on_write(self, register: int, value: int) -> None:
        self.registers[register] = value

    def start(self, read: bool) -> bool:
        self._address, self._written, self._to_read = [], [], []
        self._addressed = read
        return True

    def write(self, byte: int) -> bool:
        if not self._addressed:
            self._address.append(byte)
            if len(self._address) == self.address_bytes:
                self.pointer = int.from_bytes(bytes(self._address), "big")
                self._addressed = True
            return True
        self._written.append(byte)
        if len(self._written) == self.register_bytes:
            self.on_write(self.pointer, int.from_bytes(bytes(self._written), self.order))
            self._written = []
            self._next()
        return True

    def read(self) -> int:
        if not self._to_read:
            mask = (1 << 8 * self.register_bytes) - 1
            self._to_read = list((self.on_read(self.pointer) & mask).to_bytes(self.register_bytes, self.order))
            self._next()
        return self._to_read.pop(0)

    def _next(self) -> None:
        if self.auto_increment:
            self.pointer = (self.pointer + 1) % (1 << 8 * self.address_bytes)


class I2cBus(PythonPart):
    """The parts on an I2C bus, by their 7-bit addresses:

        session.attach("sensors.i2c", I2cBus({0x48: RegisterPart({0: 0x1900}, register_bytes=2)}))
    """

    def __init__(self, parts: Dict[int, I2cPart]):
        self.parts = dict(parts)
        self._open: Optional[int] = None  # a transaction that a request left open

    def receive(self, frame: bytes, at: int) -> None:
        request = I2cRequest.decode(frame)
        if request is None:
            if len(frame) >= 3:
                self.send(frame[:3] + bytes([I2C_BAD_REQUEST]))
            return
        status, data = self._transfer(request)
        self.send(frame[:3] + bytes([status]) + (data if status == I2C_ACK else b""))

    def _transfer(self, request: I2cRequest) -> tuple:
        continues = self._open is not None and self._open == request.address
        if self._open is not None and not continues:
            self.parts[self._open].stop()
        self._open = None
        part = None if request.ten_bits else self.parts.get(request.address)
        if part is None:
            return I2C_NACK_ADDRESS, b""
        data, started, reading = bytearray(), continues, None
        for message in request.messages:
            if not started or message.restart or (reading is not None and message.read != reading):
                if not part.start(message.read):
                    if started:
                        part.stop()
                    return I2C_NACK_ADDRESS, b""
                started = True
            reading = message.read
            if message.read:
                data += bytes(part.read() & 0xFF for _ in range(message.length))
            else:
                for byte in message.data:
                    if not part.write(byte):
                        part.stop()
                        return I2C_NACK_DATA, b""
            if message.stop:
                part.stop()
                started = False
        if started and request.messages[-1].hold:
            self._open = request.address
        elif started:
            part.stop()
        return I2C_ACK, bytes(data)


# ── SPI ───────────────────────────────────────────────────────────────


class SpiPart:
    """A part on a SPI bus.  Override what it does."""

    def select(self) -> None:
        """Its chip select goes active: a transaction starts."""

    def exchange(self, byte: int) -> int:
        """A byte from the controller; returns the one clocked back."""
        return 0xFF

    def deselect(self) -> None:
        """Its chip select is released."""


class SpiBus(PythonPart):
    """The parts on a SPI bus, by their chip selects."""

    def __init__(self, parts: Dict[int, SpiPart]):
        self.parts = dict(parts)
        self._open: Optional[int] = None

    def receive(self, frame: bytes, at: int) -> None:
        request = SpiRequest.decode(frame)
        if request is None:
            if len(frame) >= 3:
                self.send(frame[:2] + bytes([SPI_BAD_REQUEST]))
            return
        chip = request.chip_select
        if self._open is not None and (request.select or self._open != chip):
            self._release()
        part = self.parts.get(chip)
        if self._open is None:
            self._open = chip
            if part is not None:
                part.select()
        out = request.data.ljust(request.length, b"\0")
        back = bytes(part.exchange(byte) & 0xFF if part is not None else 0xFF for byte in out)
        if request.deselect:
            self._release()
        self.send(frame[:2] + bytes([SPI_OK]) + back[:request.wanted])

    def _release(self) -> None:
        part = self.parts.get(self._open)
        self._open = None
        if part is not None:
            part.deselect()


# ── CAN ───────────────────────────────────────────────────────────────


class IsoTpPart(PythonPart):
    """An ECU that speaks ISO-TP: override answer(), which gets each whole message
    and returns the one to send back (or None).  ``requests`` keeps what came, and
    ``errors`` what went wrong: a message that broke off is forgotten, as an ECU does."""

    def __init__(self, tx_id: int, rx_id: int, **config):
        self.protocol = IsoTp(IsoTpConfig(tx_id, rx_id, **config))
        self.requests: List[bytes] = []
        self.errors: List[IsoTpError] = []
        self._due: Optional[int] = None

    def answer(self, message: bytes) -> Optional[bytes]:
        return None

    def reply(self, message: bytes) -> None:
        """Send a message."""
        self._transmit(self.protocol.send(message, self.session.now))

    def receive(self, frame: bytes, at: int) -> None:
        self._protocol(lambda: self.protocol.receive(CanFrame.decode(frame), self.session.now))
        while self.protocol.messages:
            message = self.protocol.messages.popleft()
            self.requests.append(message)
            back = self.answer(message)
            if back is not None:
                self.reply(back)

    def _transmit(self, frames: List[CanFrame]) -> None:
        for frame in frames:
            self.send(frame.encode())
        due = self.protocol.next_time
        if due is not None and due != self._due:
            self._due = due
            self.session.at(due, self._on_time)

    def _on_time(self) -> None:
        if self._due is None or self.session.now < self._due:
            return  # it waits for another time by now, and has a timer for that
        self._due = None
        self._protocol(lambda: self.protocol.poll(self.session.now))

    def _protocol(self, act) -> None:
        try:
            frames = act()
        except IsoTpError as error:
            self.errors.append(error)
            frames = []
        self._transmit(frames)

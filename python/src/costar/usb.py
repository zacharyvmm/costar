"""costar's USB host, as a test sees it (Session.usb()): what a computer does with the
device that is plugged into it (src/costar/usb_host.hpp)."""
from __future__ import annotations

import re
from dataclasses import dataclass
from typing import List, Optional

from costar.client import DEFAULT_WAIT, CostarError, Record, WaitTimeout
from costar.v1 import costar_pb2 as pb

# Registers of its `port` device.
_PLUGGED, _SUSPENDED, _STATE, _ADDRESS, _PRODUCT, _LINES, _BIT_RATE, _BLOCKS, _BLOCK_SIZE = range(9)
_STATES = ("none", "attached", "default", "addressed", "configured", "suspended", "failed")
_STATUS = ("ok", "stall", "no-answer", "no-device")
_TRANSFER = re.compile(r"(?P<address>\d+) (?P<type>control|bulk|interrupt) (?P<where>[0-9a-f]+) (?P<status>\S+)"
                       r"(?: (?P<data>[0-9a-f]+))?")
_IN = 0x80


class UsbError(CostarError):
    """A transfer or a disk's command failed.  ``status`` says how: "stall",
    "no-answer" or "no-device"; for a disk, "sense" with its ``sense``."""

    def __init__(self, what: str, status: str, sense: tuple = ()):
        super().__init__(f"{what}: {status}" + (" {:#x}/{:#04x}/{:#04x}".format(*sense) if sense else ""))
        self.status = status
        self.sense = sense  # key, code, qualifier


@dataclass(frozen=True)
class UsbTransfer:
    """A transfer on the cable, by the host's drivers or the test."""

    at: int  # when it ended, in ns
    address: int
    type: str  # "control", "bulk" or "interrupt"
    endpoint: int  # with 0x80 if the device sends
    setup: bytes  # of a control transfer
    status: str  # "ok", "stall", "no-answer" or "no-device"
    data: bytes  # either way

    @staticmethod
    def of(record: Record) -> Optional["UsbTransfer"]:
        match = _TRANSFER.fullmatch(record.text or "") if record.label == "usb" else None
        if match is None:
            return None
        where = bytes.fromhex(match["where"])
        control = match["type"] == "control"
        return UsbTransfer(record.at, int(match["address"]), match["type"], where[0] & _IN if control else where[0],
                           where if control else b"", match["status"], bytes.fromhex(match["data"] or ""))


class UsbHost:
    """The host at the end of a [[usb]] cable, which enumerates the device by itself."""

    def __init__(self, session, name: str):
        self.session = session
        self.name = name
        session._endpoint(f"{name}.usb", "channel")
        self._tag = 0
        self._cursor = 0

    # ── The port ──────────────────────────────────────────────────────

    @property
    def state(self) -> str:
        """"none" (nothing is attached), "attached", "default", "addressed",
        "configured", "suspended" or "failed"."""
        return _STATES[self._port(_STATE)]

    @property
    def product(self) -> tuple:
        """The vendor's and the product's number (0, 0: not known)."""
        both = self._port(_PRODUCT)
        return both >> 16, both & 0xFFFF

    def wait_state(self, state: str, *, timeout: int = DEFAULT_WAIT) -> None:
        """Run until the device is in this state: at once if it is."""
        if state not in _STATES:
            raise ValueError(f"state must be one of {', '.join(_STATES)}")
        deadline = self.session.now + timeout
        while self.state != state:
            if self.session.now >= deadline:
                self._timed_out(f"was not {state} but {self.state}", deadline)
            self.session._advance(deadline, [pb.TraceMatch(machine=self.name, label="usb")])

    def wait_configured(self, *, timeout: int = DEFAULT_WAIT) -> tuple:
        """Run until the device can be used; returns its ``product``."""
        self.wait_state("configured", timeout=timeout)
        return self.product

    def plug(self, *, at: int = 0) -> None:
        self._set(_PLUGGED, 1, at)

    def unplug(self, *, at: int = 0) -> None:
        self._set(_PLUGGED, 0, at)

    def suspend(self, *, at: int = 0) -> None:
        self._set(_SUSPENDED, 1, at)

    def resume(self, *, at: int = 0) -> None:
        self._set(_SUSPENDED, 0, at)

    # ── Transfers ─────────────────────────────────────────────────────

    def control(self, request_type: int, request: int, value: int = 0, index: int = 0, data: bytes = b"", *,
                length: int = 0, timeout: int = DEFAULT_WAIT) -> bytes:
        """A control transfer with ``data`` to write, or, with 0x80 in ``request_type``,
        up to ``length`` bytes to read.  Raises UsbError unless it succeeds."""
        reads = bool(request_type & _IN)
        setup = bytes([request_type, request]) + b"".join(
            word.to_bytes(2, "little") for word in (value, index, length if reads else len(data)))
        return self._transfer(f"request {setup.hex()}", b"\0" + setup + data, timeout)

    def read(self, endpoint: int, length: int, *, timeout: int = DEFAULT_WAIT) -> bytes:
        """Up to ``length`` bytes from a bulk or interrupt endpoint, until a short packet."""
        return self._transfer(f"endpoint {endpoint | _IN:#04x}", bytes([1, endpoint | _IN]) + length.to_bytes(4, "little"), timeout)

    def write(self, endpoint: int, data: bytes, *, timeout: int = DEFAULT_WAIT) -> None:
        """To a bulk or interrupt endpoint."""
        self._transfer(f"endpoint {endpoint:#04x}", bytes([1, endpoint]) + data, timeout)

    def transfers(self) -> List[UsbTransfer]:
        """Every transfer so far that ended, the drivers' too."""
        found = (UsbTransfer.of(r) for r in self.session.trace() if r.machine == self.name)
        return [transfer for transfer in found if transfer is not None]

    def wait_transfer(self, *, endpoint: Optional[int] = None, status: Optional[str] = None, data: Optional[bytes] = None,
                      timeout: int = DEFAULT_WAIT) -> UsbTransfer:
        """The next transfer that is as given, after the one that the last
        wait_transfer() returned."""
        def matches(record: Record) -> bool:
            transfer = UsbTransfer.of(record) if record.machine == self.name else None
            return (transfer is not None and (endpoint is None or transfer.endpoint == endpoint)
                    and (status is None or transfer.status == status) and (data is None or transfer.data == data))

        found = self.session._find(self._cursor, matches, [pb.TraceMatch(machine=self.name, label="usb")], timeout)
        if isinstance(found, int):
            self._timed_out("had no such transfer", found)
        self._cursor = found.index + 1
        return UsbTransfer.of(found)

    # ── Classes ───────────────────────────────────────────────────────

    def console(self, **options):
        """The device's serial port (CDC ACM): a costar.console.Console."""
        return self.session.console(f"{self.name}.tty", **options)

    def set_line(self, *, dtr: Optional[bool] = None, rts: Optional[bool] = None, bit_rate: Optional[int] = None) -> None:
        """What the terminal on that port sets.  Both lines are on from the start."""
        lines = self.session.inspect().device(f"{self.name}.port").registers.get(_LINES, 3)
        for bit, on in ((1, dtr), (2, rts)):
            if on is not None:
                lines = lines | bit if on else lines & ~bit
        self._set(_LINES, lines, 0)
        if bit_rate is not None:
            self._set(_BIT_RATE, bit_rate, 0)

    def reports(self) -> List[bytes]:
        """The HID reports that came so far."""
        return [r.data for r in self.session.trace() if r.label == "tx" and r.machine == self.name and r.device == "hid"]

    def wait_report(self, *, timeout: int = DEFAULT_WAIT) -> bytes:
        """The next HID report from now on."""
        return self._answer("hid", lambda data: True, len(self.session.trace()), timeout, "sent no HID report")

    def send_report(self, report: bytes, *, at: int = 0) -> None:
        self.session.deliver(f"{self.name}.hid", report, at=at)

    @property
    def disk_size(self) -> tuple:
        """Of mass storage: the number of blocks, and their size (0, 0: not known yet)."""
        return self._port(_BLOCKS), self._port(_BLOCK_SIZE)

    def scsi(self, command: bytes, data: bytes = b"", *, length: int = 0, timeout: int = DEFAULT_WAIT) -> bytes:
        """A command for the disk, with data to write, or ``length`` bytes to read."""
        start = len(self.session.trace())
        self.session.deliver(f"{self.name}.disk", length.to_bytes(4, "little") + bytes([len(command)]) + command + data)
        result = self._answer("disk", lambda answer: True, start, timeout, "did not finish the disk's command")
        if result[0] == 1:
            raise UsbError(f"disk command {command.hex()}", "sense", tuple(result[1:4]))
        if result[0] != 0:
            raise UsbError(f"disk command {command.hex()}", "failed" if result[0] == 2 else _STATUS[result[0]])
        return result[4:]

    def read_blocks(self, first: int, count: int = 1, *, timeout: int = DEFAULT_WAIT) -> bytes:
        size = self._disk_block_size(timeout)
        return self.scsi(self._read_write(0x28, first, count), length=count * size, timeout=timeout)

    def write_blocks(self, first: int, data: bytes, *, timeout: int = DEFAULT_WAIT) -> None:
        size = self._disk_block_size(timeout)
        if not data or len(data) % size:
            raise ValueError(f"the disk's blocks have {size} bytes")
        self.scsi(self._read_write(0x2A, first, len(data) // size), data, timeout=timeout)

    # ── Internals ─────────────────────────────────────────────────────

    @staticmethod
    def _read_write(code: int, first: int, count: int) -> bytes:
        return bytes([code, 0]) + first.to_bytes(4, "big") + b"\0" + count.to_bytes(2, "big") + b"\0"

    def _disk_block_size(self, timeout: int) -> int:
        deadline = self.session.now + timeout
        while not self.disk_size[1]:
            if self.session.now >= deadline:
                self._timed_out("found no disk", deadline)
            self.session._advance(deadline, [pb.TraceMatch(machine=self.name, label="usb")])
        return self.disk_size[1]

    def _transfer(self, what: str, request: bytes, timeout: int) -> bytes:
        self._tag = self._tag % 255 + 1
        tag = self._tag
        start = len(self.session.trace())
        self.session.deliver(f"{self.name}.transfers", bytes([tag]) + request)
        result = self._answer("transfers", lambda answer: answer[0] == tag, start, timeout, f"did not finish {what}")
        if result[1] != 0:
            raise UsbError(what, _STATUS[result[1]])
        return result[2:]

    def _answer(self, device: str, wanted, start: int, timeout: int, problem: str) -> bytes:
        def matches(record: Record) -> bool:
            return (record.label == "tx" and record.machine == self.name and record.device == device
                    and wanted(record.data))

        found = self.session._find(start, matches, [pb.TraceMatch(machine=self.name, label="tx", device=device)], timeout)
        if isinstance(found, int):
            self._timed_out(problem, found)
        return found.data

    def _port(self, register: int) -> int:
        return self.session.inspect().register(f"{self.name}.port", register)

    def _set(self, register: int, value: int, at: int) -> None:
        self.session.set_register(f"{self.name}.port", register, value, at=at)

    def _timed_out(self, problem: str, at: int) -> None:
        self.session.fail(f"USB host {self.name} {problem} by {at} ns", WaitTimeout, machine=self.name)

    def _save(self):
        return self._cursor, self._tag

    def _restore(self, saved) -> None:
        self._cursor, self._tag = saved

    def _rewound(self, status) -> None:
        self._cursor = status.trace_length

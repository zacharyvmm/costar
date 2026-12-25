"""UDS (ISO 14229-1): a diagnostic client for an ECU, over ISO-TP.

    ecu = UdsClient(IsoTpLink(session.can("tester.can"), tx_id=0x7E0, rx_id=0x7E8))
    ecu.change_session(EXTENDED_SESSION)
    serial = ecu.read_data(0xF18C)
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, List, Optional

from costar.client import CostarError, ms

DEFAULT_SESSION, PROGRAMMING_SESSION, EXTENDED_SESSION = 0x01, 0x02, 0x03
HARD_RESET, KEY_OFF_ON_RESET, SOFT_RESET = 0x01, 0x02, 0x03

_NEGATIVE = 0x7F
_ANSWER = 0x40  # added to the service's number
_SUPPRESS = 0x80  # in a sub-function: no positive answer, please

RESPONSE_CODES = {
    0x10: "general reject",
    0x11: "service not supported",
    0x12: "sub-function not supported",
    0x13: "incorrect message length or invalid format",
    0x14: "response too long",
    0x21: "busy, repeat request",
    0x22: "conditions not correct",
    0x24: "request sequence error",
    0x25: "no response from subnet component",
    0x26: "failure prevents execution of requested action",
    0x31: "request out of range",
    0x33: "security access denied",
    0x34: "authentication required",
    0x35: "invalid key",
    0x36: "exceeded number of attempts",
    0x37: "required time delay not expired",
    0x70: "upload/download not accepted",
    0x71: "transfer data suspended",
    0x72: "general programming failure",
    0x73: "wrong block sequence counter",
    0x78: "request correctly received, response pending",
    0x7E: "sub-function not supported in active session",
    0x7F: "service not supported in active session",
}


class UdsError(CostarError):
    """An answer that doesn't fit the request."""


class NegativeResponse(UdsError):
    """The ECU refused a request; ``reason`` is its response code."""

    def __init__(self, service: int, reason: int):
        name = RESPONSE_CODES.get(reason, "unknown response code")
        super().__init__(f"UDS: service {service:#04x} refused: {name} ({reason:#04x})")
        self.service = service
        self.reason = reason


@dataclass(frozen=True)
class TroubleCode:
    """A diagnostic trouble code and its status bits."""

    code: int  # 24 bits
    status: int

    @property
    def failed(self) -> bool:
        return bool(self.status & 0x01)

    @property
    def confirmed(self) -> bool:
        return bool(self.status & 0x08)

    def __str__(self) -> str:
        """As SAE J2012 writes it: P0123-45."""
        high = self.code >> 8
        return f"{'PCBU'[high >> 14]}{high >> 12 & 3}{high & 0xFFF:03X}-{self.code & 0xFF:02X}"


class UdsClient:
    """Asks an ECU over ``link``, an IsoTpLink.  Times are virtual: ``timeout``
    (P2) for an answer to begin, and ``pending_timeout`` (P2*) after the ECU said
    that it needs longer."""

    def __init__(self, link, *, timeout: int = ms(50), pending_timeout: int = ms(5000)):
        self.link = link
        self.timeout = timeout
        self.pending_timeout = pending_timeout

    def request(self, service: int, data: bytes = b"") -> bytes:
        """Send a request and return its positive answer, without the service's
        number.  Raises NegativeResponse if the ECU refuses."""
        self.link.send(bytes([service]) + data)
        timeout = self.timeout
        while True:
            answer = self.link.receive(timeout)
            if answer[0] == service + _ANSWER:
                return answer[1:]
            if answer[0] != _NEGATIVE or len(answer) < 3 or answer[1] != service:
                raise UdsError(f"UDS: {answer.hex(' ')} doesn't answer service {service:#04x}")
            if answer[2] != 0x78:
                raise NegativeResponse(service, answer[2])
            timeout = self.pending_timeout

    def _echoed(self, service: int, echo: bytes, data: bytes = b"") -> bytes:
        """A request whose answer begins with the request's first bytes."""
        answer = self.request(service, echo + data)
        if not answer.startswith(echo):
            raise UdsError(f"UDS: service {service:#04x} was asked for {echo.hex(' ')} and answered {answer.hex(' ')}")
        return answer[len(echo):]

    # ── Services ──────────────────────────────────────────────────────

    def change_session(self, session: int) -> bytes:
        """DiagnosticSessionControl.  Takes over the ECU's response times."""
        answer = self._echoed(0x10, bytes([session]))
        if len(answer) >= 4:
            self.timeout = ms(int.from_bytes(answer[0:2], "big"))
            self.pending_timeout = ms(10 * int.from_bytes(answer[2:4], "big"))
        return answer

    def reset(self, kind: int = HARD_RESET) -> bytes:
        return self._echoed(0x11, bytes([kind]))

    def tester_present(self, *, answer: bool = True) -> None:
        if answer:
            self._echoed(0x3E, b"\0")
        else:
            self.link.send(bytes([0x3E, _SUPPRESS]))

    def read_data(self, identifier: int) -> bytes:
        """ReadDataByIdentifier, of one."""
        return self._echoed(0x22, identifier.to_bytes(2, "big"))

    def write_data(self, identifier: int, data: bytes) -> None:
        self._echoed(0x2E, identifier.to_bytes(2, "big"), data)

    def read_memory(self, address: int, size: int, *, address_bytes: int = 4, size_bytes: int = 2) -> bytes:
        return self.request(0x23, _memory(address, size, address_bytes, size_bytes))

    def write_memory(self, address: int, data: bytes, *, address_bytes: int = 4, size_bytes: int = 2) -> None:
        self._echoed(0x3D, _memory(address, len(data), address_bytes, size_bytes), data)

    def unlock(self, key: Callable[[bytes], bytes], *, level: int = 1) -> None:
        """SecurityAccess: ask for the seed of ``level`` (odd) and send ``key`` of it."""
        seed = self._echoed(0x27, bytes([level]))
        if any(seed):  # zeros: unlocked already
            self._echoed(0x27, bytes([level + 1]), key(seed))

    def start_routine(self, routine: int, data: bytes = b"") -> bytes:
        return self._echoed(0x31, b"\x01" + routine.to_bytes(2, "big"), data)

    def stop_routine(self, routine: int, data: bytes = b"") -> bytes:
        return self._echoed(0x31, b"\x02" + routine.to_bytes(2, "big"), data)

    def routine_results(self, routine: int) -> bytes:
        return self._echoed(0x31, b"\x03" + routine.to_bytes(2, "big"))

    def read_trouble_codes(self, status_mask: int = 0xFF) -> List[TroubleCode]:
        """ReadDTCInformation, by status mask."""
        records = self._echoed(0x19, b"\x02", bytes([status_mask]))[1:]
        if len(records) % 4 != 0:
            raise UdsError(f"UDS: {records.hex(' ')} isn't a list of trouble codes")
        return [TroubleCode(int.from_bytes(records[i:i + 3], "big"), records[i + 3]) for i in range(0, len(records), 4)]

    def clear_trouble_codes(self, group: int = 0xFFFFFF) -> None:
        self.request(0x14, group.to_bytes(3, "big"))

    def control_trouble_codes(self, on: bool) -> None:
        self._echoed(0x85, bytes([0x01 if on else 0x02]))

    def control_communication(self, control: int, kind: int = 0x01) -> None:
        self._echoed(0x28, bytes([control]), bytes([kind]))

    def download(self, address: int, data: bytes, *, data_format: int = 0, address_bytes: int = 4, size_bytes: int = 4,
                 block: Optional[int] = None) -> None:
        """RequestDownload, TransferData and RequestTransferExit: ``data`` into the
        ECU's memory, in blocks as long as it allows (or ``block`` bytes)."""
        answer = self.request(0x34, bytes([data_format]) + _memory(address, len(data), address_bytes, size_bytes))
        width = answer[0] >> 4
        longest = int.from_bytes(answer[1:1 + width], "big") - 2  # it counts the service and the counter
        size = min(longest, block or longest)
        if size <= 0:
            raise UdsError(f"UDS: the ECU allows no data in a block ({answer.hex(' ')})")
        for number, start in enumerate(range(0, len(data), size), 1):
            self._echoed(0x36, bytes([number & 0xFF]), data[start:start + size])
        self.request(0x37)


def _memory(address: int, size: int, address_bytes: int, size_bytes: int) -> bytes:
    widths = bytes([size_bytes << 4 | address_bytes])
    return widths + address.to_bytes(address_bytes, "big") + size.to_bytes(size_bytes, "big")

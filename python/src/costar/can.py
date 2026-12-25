"""CAN frames, as costar's CAN controllers put them on a wire.

A channel frame is the identifier (4 bytes, big endian, with a flag for 29-bit
identifiers, remote frames and CAN FD in its top bits), a byte with the length
code and the bit rate switch, and the data.
"""
from __future__ import annotations

from dataclasses import dataclass

_EXTENDED, _RTR, _FD = 0x8000_0000, 0x4000_0000, 0x2000_0000
_BRS = 0x80
# What a length code (DLC) stands for in CAN FD.
_FD_LENGTHS = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)


def fd_length(length: int) -> int:
    """The shortest CAN FD data length that holds ``length`` bytes."""
    for possible in _FD_LENGTHS:
        if possible >= length:
            return possible
    raise ValueError(f"{length} bytes don't fit in a CAN FD frame")


@dataclass(frozen=True)
class CanFrame:
    id: int
    data: bytes = b""
    extended: bool = False  # a 29-bit identifier
    remote: bool = False  # a request for `length` bytes, without data
    fd: bool = False
    bit_rate_switch: bool = False
    length: int = -1  # of a remote frame; else len(data)

    def __post_init__(self):
        if self.length < 0:
            object.__setattr__(self, "length", len(self.data))
        if not 0 <= self.id < (1 << 29 if self.extended else 1 << 11):
            raise ValueError(f"identifier {self.id:#x} doesn't fit in {29 if self.extended else 11} bits")
        if self.remote and (self.data or self.fd):
            raise ValueError("a remote frame has no data, and CAN FD has no remote frames")
        if not self.remote and self.length != len(self.data):
            raise ValueError("only a remote frame has another length than its data")
        if self.fd and self.length not in _FD_LENGTHS or not self.fd and self.length > 8:
            raise ValueError(f"no {'CAN FD' if self.fd else 'CAN'} frame has {self.length} bytes")

    def encode(self) -> bytes:
        """The channel frame."""
        flags = (_EXTENDED if self.extended else 0) | (_RTR if self.remote else 0) | (_FD if self.fd else 0)
        code = _FD_LENGTHS.index(self.length) | (_BRS if self.bit_rate_switch else 0)
        return (self.id | flags).to_bytes(4, "big") + bytes([code]) + self.data

    @staticmethod
    def decode(frame: bytes) -> "CanFrame":
        if len(frame) < 5:
            raise ValueError(f"not a CAN frame: {frame.hex()}")
        word = int.from_bytes(frame[:4], "big")
        fd, remote = bool(word & _FD), bool(word & _RTR)
        length = _FD_LENGTHS[frame[4] & 0x0F]
        if not fd:
            length = min(length, 8)
        return CanFrame(word & 0x1FFF_FFFF, frame[5:], extended=bool(word & _EXTENDED), remote=remote, fd=fd,
                        bit_rate_switch=bool(frame[4] & _BRS), length=length if remote else -1)

    def __str__(self) -> str:
        what = f"remote, {self.length} bytes" if self.remote else self.data.hex(" ") or "no data"
        return f"{self.id:0{8 if self.extended else 3}x}{' FD' if self.fd else ''} [{what}]"

"""A firmware's variables as Python values, by their types in its debug information."""
from __future__ import annotations

import struct
from typing import Any, List, Set, Tuple

from costar.v1 import costar_pb2 as pb

_FLOATS = {2: "<e", 4: "<f", 8: "<d"}
_INTEGERS = (pb.DataType.SIGNED, pb.DataType.UNSIGNED, pb.DataType.CHARACTER, pb.DataType.POINTER, pb.DataType.UNKNOWN)


class Variable:
    """A variable, or a part of one, as it was when it was read (Session.variable()).

    ``value`` is an int, float or bool; the name of an enum's value, or its number
    if it has no name; a str for an array of char, up to its first NUL; a list for
    another array; and a dict for a struct or union.
    """

    def __init__(self, found: pb.Variable, expression: str):
        self.expression = expression
        self.address = found.address or None  # None: not the same in every run
        self.size = found.size
        self.data = found.data
        self._found = found

    @property
    def type(self) -> str:
        """Its type's name ("struct settings"); "" if the firmware has no debug information."""
        return type_name(self._found.types, 0) if self._found.types else ""

    @property
    def value(self) -> Any:
        found = self._found
        if not found.types:  # only its size is known
            return int.from_bytes(self.data, "little") if self.size in (1, 2, 4, 8) else self.data
        return decode(found.types, 0, self.data, found.bit_offset, found.bit_size)

    def changes(self, value: Any) -> List[Tuple[int, bytes]]:
        """What to write, and where in the variable, to give it ``value``.  A dict or
        list may leave members out: nothing is written there."""
        found = self._found
        if isinstance(value, (bytes, bytearray)):
            if self.size and len(value) != self.size:
                raise ValueError(f"{self.expression} has {self.size} bytes, not {len(value)}")
            return [(0, bytes(value))]
        if not found.types:
            if not self.size:
                raise ValueError(f"{self.expression}: say how many bytes to write (write_variable())")
            return [(0, int(value).to_bytes(self.size, "little", signed=value < 0))]
        data = _Bytes(self.data)
        _encode(found.types, 0, data, 0, value, found.bit_offset, found.bit_size, self.expression)
        written = sorted(data.written)
        starts = [at for at in written if at - 1 not in data.written]
        ends = [at + 1 for at in written if at + 1 not in data.written]
        return [(start, bytes(data[start:end])) for start, end in zip(starts, ends)]

    def __repr__(self) -> str:
        return f"<{self.type or 'variable'} {self.expression} = {self.value!r}>"


class _Bytes(bytearray):
    """A variable's bytes, that remember which were written."""

    def __init__(self, data: bytes):
        super().__init__(data)
        self.written: Set[int] = set()

    def put(self, at: int, data: bytes) -> None:
        self[at:at + len(data)] = data
        self.written.update(range(at, at + len(data)))


def type_name(types: List[pb.DataType], index: int) -> str:
    kind = types[index]
    if kind.name:
        return kind.name
    if kind.kind == pb.DataType.ARRAY:
        return f"{type_name(types, kind.element)}[{kind.count}]"
    return pb.DataType.Kind.Name(kind.kind).lower()


def _bits(data: bytes, offset: int, size: int) -> int:
    return int.from_bytes(data, "little") >> offset & (1 << size) - 1


def _signed(value: int, bits: int) -> int:
    return value - (1 << bits) if value >> (bits - 1) & 1 else value


def decode(types: List[pb.DataType], index: int, data: bytes, bit_offset: int = 0, bit_size: int = 0) -> Any:
    kind = types[index]
    data = bytes(data[:max(kind.size, (bit_offset + bit_size + 7) // 8)])
    if kind.kind == pb.DataType.FLOAT:
        return struct.unpack(_FLOATS[kind.size], data)[0] if kind.size in _FLOATS else data
    if kind.kind == pb.DataType.ARRAY:
        element = types[kind.element]
        items = [decode(types, kind.element, data[i * element.size:]) for i in range(kind.count)]
        if element.kind == pb.DataType.CHARACTER and element.size == 1:
            return data[:kind.count].split(b"\0")[0].decode("utf-8", "backslashreplace")
        return items
    if kind.kind in (pb.DataType.STRUCT, pb.DataType.UNION):
        out: dict = {}
        for member in kind.fields:
            value = decode(types, member.type, data[member.offset:], member.bit_offset, member.bit_size)
            if member.name:
                out[member.name] = value
            elif isinstance(value, dict):  # an unnamed struct's members are this one's
                out.update(value)
        return out
    bits = bit_size or 8 * kind.size
    if bits == 0:
        return data
    number = _bits(data, bit_offset, bits)
    if kind.kind == pb.DataType.BOOLEAN:
        return bool(number)
    if kind.kind == pb.DataType.SIGNED or (kind.kind == pb.DataType.ENUM and kind.is_signed):
        number = _signed(number, bits)
    if kind.kind == pb.DataType.ENUM:
        return next((v.name for v in kind.values if v.value == number), number)
    if kind.kind == pb.DataType.UNKNOWN and kind.size not in (1, 2, 4, 8):
        return data
    return number


def _encode(types: List[pb.DataType], index: int, data: _Bytes, at: int, value: Any, bit_offset: int, bit_size: int,
            where: str) -> None:
    kind = types[index]
    size = kind.size
    if kind.kind == pb.DataType.FLOAT:
        if size not in _FLOATS:
            raise ValueError(f"{where}: a {type_name(types, index)} can only be written as bytes")
        data.put(at, struct.pack(_FLOATS[size], value))
        return
    if kind.kind == pb.DataType.ARRAY:
        _encode_array(types, kind, data, at, value, where)
        return
    if kind.kind in (pb.DataType.STRUCT, pb.DataType.UNION):
        if not isinstance(value, dict):
            raise TypeError(f"{where} is a {type_name(types, index)}: give a dict")
        members = dict(_members(types, kind, 0))
        for name, part in value.items():
            if name not in members:
                raise KeyError(f"{where} has no member {name!r}")
            offset, member = members[name]
            _encode(types, member.type, data, at + offset, part, member.bit_offset, member.bit_size, f"{where}.{name}")
        return
    if isinstance(value, str) and kind.kind == pb.DataType.ENUM:
        numbers = {v.name: v.value for v in kind.values}
        if value not in numbers:
            raise ValueError(f"{where}: {type_name(types, index)} has no value {value!r}")
        value = numbers[value]
    if isinstance(value, str) and kind.kind == pb.DataType.CHARACTER:
        value = ord(value)
    if not isinstance(value, int):
        raise TypeError(f"{where} is a {type_name(types, index)}: it can't be {value!r}")
    bits = bit_size or 8 * size
    if not -(1 << (bits - 1)) <= value < 1 << bits:
        raise OverflowError(f"{where}: {value} doesn't fit in {bits} bits")
    # Of a bit field only its own bytes: its type's could reach into what follows it.
    count = (bit_offset + bits + 7) // 8
    mask = (1 << bits) - 1
    word = int.from_bytes(data[at:at + count], "little") & ~(mask << bit_offset) | (value & mask) << bit_offset
    data.put(at, word.to_bytes(count, "little"))


def _encode_array(types, kind, data: _Bytes, at: int, value: Any, where: str) -> None:
    element = types[kind.element]
    if isinstance(value, str) and element.kind == pb.DataType.CHARACTER:
        text = value.encode()
        if len(text) > kind.count:
            raise OverflowError(f"{where}: {value!r} doesn't fit in {kind.count} bytes")
        data.put(at, text.ljust(kind.count, b"\0"))
        return
    items = value.items() if isinstance(value, dict) else enumerate(value)
    for i, item in items:
        if not 0 <= i < kind.count:
            raise IndexError(f"{where} has {kind.count} elements")
        _encode(types, kind.element, data, at + i * element.size, item, 0, 0, f"{where}[{i}]")


def _members(types, kind, base: int):
    for member in kind.fields:
        if member.name:
            yield member.name, (base + member.offset, member)
        else:
            yield from _members(types, types[member.type], base + member.offset)

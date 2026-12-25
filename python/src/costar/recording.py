"""Recorded data played into a session: a CSV file's rows, at their times.

    session.play("drive.csv", {"accel_x": Column("board.imu", 0, scale=1000), "vbat": Column("board.adc", 2)},
                 time="t", time_unit=costar.seconds(1))

Scenarios can do the same without Python: [[input]] with `csv`
(docs/ARCHITECTURE.md, "Recorded data").
"""
from __future__ import annotations

import csv
import os
import math
from dataclasses import dataclass
from typing import Dict, Optional, Union

from costar.client import ms


@dataclass(frozen=True)
class Column:
    """Where a column's values go: a register of the registers device
    "machine.device", as value * scale + offset, rounded."""

    target: str
    register: int = 0
    scale: float = 1.0
    offset: float = 0.0

    def convert(self, text: str) -> int:
        try:
            value = int(text, 0)
        except ValueError:
            value = float(text)
        if self.scale == 1 and self.offset == 0 and isinstance(value, int):
            return value
        return _rounded(value * self.scale + self.offset)


def _rounded(value: float) -> int:
    """Halves go away from zero, as in scenarios."""
    whole = math.trunc(value)
    return whole + int(math.copysign(1, value)) if abs(value - whole) >= 0.5 else whole


def play(session, file: Union[str, os.PathLike], columns: Dict[str, Column], *, time: str = "time",
         time_unit: int = ms(1), start: Optional[int] = None) -> int:
    """Set registers from a CSV file with a header.  The column ``time`` has each
    row's time, in units of ``time_unit`` ns, counted from ``start`` (default: now).
    An empty field, or a value that the register has already from the row before,
    changes nothing.  Returns the time of the last row."""
    start = session.now if start is None else start
    last: dict = {}
    at = start
    with open(file, newline="") as source:
        rows = csv.DictReader(source, skipinitialspace=True)
        missing = [name for name in (time, *columns) if name not in (rows.fieldnames or [])]
        if missing:
            raise ValueError(f"{file} has no column {', '.join(missing)} (it has {', '.join(rows.fieldnames or [])})")
        for row in rows:
            when = start + _rounded(float(row[time]) * time_unit)
            if when < at:
                raise ValueError(f"{file}:{rows.line_num}: times go backwards")
            at = when
            for name, column in columns.items():
                if not (row[name] or "").strip():
                    continue
                value = column.convert(row[name].strip())
                if last.get(name) == value:
                    continue
                if not -(1 << 31) <= value < 1 << 32:
                    raise ValueError(f"{file}:{rows.line_num}: column {name} gives {value}, which doesn't fit in a register")
                last[name] = value
                session.set_register(column.target, column.register, value, at=at)
    return at

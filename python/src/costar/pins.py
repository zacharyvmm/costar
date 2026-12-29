"""GPIO pins, LEDs and PWM outputs: their levels over virtual time."""
from __future__ import annotations

import re
from dataclasses import dataclass
from typing import List, Optional

from costar.client import DEFAULT_WAIT, WaitTimeout, seconds
from costar.v1 import costar_pb2 as pb

# A GPIO device's registers.
_INPUTS, _OUTPUTS = 0, 1


def within(value: float, expected: float, tolerance: float) -> bool:
    """Whether ``value`` is ``expected``, give or take ``tolerance`` of it (0.05: 5 %)."""
    return abs(value - expected) <= abs(expected) * tolerance


@dataclass(frozen=True)
class Edge:
    at: int  # ns
    level: bool  # from then on


@dataclass(frozen=True)
class Waveform:
    """A pin over some time, from ``start`` to ``end``."""

    start: int
    end: int
    first: bool  # the level at the start
    edges: List[Edge]

    @property
    def rises(self) -> List[int]:
        return [e.at for e in self.edges if e.level]

    @property
    def period(self) -> Optional[float]:
        """The mean time from one rise to the next, in ns (None: fewer than two)."""
        rises = self.rises
        return (rises[-1] - rises[0]) / (len(rises) - 1) if len(rises) > 1 else None

    @property
    def frequency(self) -> float:
        """In Hz; 0 with fewer than two rises."""
        return seconds(1) / self.period if self.period else 0.0

    @property
    def high_time(self) -> int:
        """How long it was high, in ns."""
        return self._high(self.start, self.end)

    @property
    def duty(self) -> float:
        """The part of the time it was high, over whole periods if there are any."""
        rises = self.rises
        start, end = (rises[0], rises[-1]) if len(rises) > 1 else (self.start, self.end)
        return self._high(start, end) / (end - start) if end > start else float(self.first)

    def level_at(self, time: int) -> bool:
        level = self.first
        for edge in self.edges:
            if edge.at > time:
                break
            level = edge.level
        return level

    def _high(self, start: int, end: int) -> int:
        total, level, since = 0, self.level_at(start), start
        for edge in self.edges:
            if start < edge.at <= end:
                total += edge.at - since if level else 0
                level, since = edge.level, edge.at
        return total + (end - since if level else 0)


class Pin:
    """A pin of a GPIO device (Session.pin()): what the firmware drives it to, and
    driving it from outside.

    ``level`` and the waits are about the output, in the pin's logic: with
    ``active_low``, "on" is a low level.
    """

    def __init__(self, session, device: str, number: int, *, active_low: bool = False, drive: Optional[int] = None):
        """``drive`` is the register that drives this pin alone (0: low, 1: high, 2:
        released; a wire also has 3 and 4: pulled low and high), where the device has
        one; found out for the boards that costar ships."""
        self.session = session
        self.target = device
        self.number = number
        self.active_low = active_low
        self.machine, self.device = session._endpoint(device, "registers")
        port = session._machine(self.machine).devices[self.device]
        if port.pins and number >= port.pins:
            raise ValueError(f"{device} has pins 0 to {port.pins - 1}")
        if drive is None and port.pins:
            drive = port.first_pin_register + number
        self._drive = drive
        self._cursor = 0  # wait_edge() looks at records from here on
        self._input_cursor = 0  # and wait_input_edge()

    # ── The output ────────────────────────────────────────────────────

    @property
    def level(self) -> bool:
        """Whether the firmware drives it on, now."""
        return self._logic(self.session.inspect().register(self.target, _OUTPUTS))

    def edges(self, start: int = 0, end: Optional[int] = None) -> List[Edge]:
        """Changes of the output from ``start`` (exclusive) to ``end`` (default: now)."""
        return self.waveform(start, end).edges

    def waveform(self, start: int = 0, end: Optional[int] = None) -> Waveform:
        """The output from ``start`` to ``end`` (default: now), as far as it ran."""
        end = self.session.now if end is None else end
        first = level = self._logic(0)
        edges = []
        for record in self.session.trace():
            if record.at > end or not self._is_output(record):
                continue
            now = self._logic(record.value)
            if now == level:
                continue
            level = now
            if record.at <= start:
                first = level
            else:
                edges.append(Edge(record.at, level))
        return Waveform(start, end, first, edges)

    def measure(self, duration: int) -> Waveform:
        """Run for ``duration`` and return the output over that time."""
        start = self.session.now
        self.session.run_for(duration)
        return self.waveform(start)

    def wait(self, on: bool = True, *, timeout: int = DEFAULT_WAIT) -> int:
        """Run until the output is on (or off): at once if it is.  Returns the time."""
        if self.level == on:
            return self.session.now
        return self._wait_edge(on, timeout, len(self.session.trace())).at

    def wait_edge(self, on: Optional[bool] = None, *, timeout: int = DEFAULT_WAIT) -> Edge:
        """The next change of the output (to on, or off) after the one that the last
        wait_edge() returned."""
        edge = self._wait_edge(on, timeout, self._cursor)
        return edge

    def _wait_edge(self, on: Optional[bool], timeout: int, start: int) -> Edge:
        level = self._logic(0)
        for record in self.session.trace(0, start):
            if self._is_output(record):
                level = self._logic(record.value)

        def changes(record) -> bool:
            nonlocal level
            if not self._is_output(record):
                return False
            before, level = level, self._logic(record.value)
            return level != before and (on is None or level == on)

        stop = pb.TraceMatch(machine=self.machine, label="reg", device=self.device, reg=_OUTPUTS)
        found = self.session._find(start, changes, [stop], timeout)
        if isinstance(found, int):
            what = "change" if on is None else f"turn {'on' if on else 'off'}"
            self.session.fail(f"{self} did not {what} by {found} ns (waited {timeout} ns of virtual time)", WaitTimeout,
                              machine=self.machine)
        self._cursor = found.index + 1
        return Edge(found.at, level)

    # ── Assertions ────────────────────────────────────────────────────

    def expect_pulse(self, duration: int, *, on: bool = True, tolerance: float = 0.05, timeout: int = DEFAULT_WAIT) -> Edge:
        """The next time it turns on (or off), it stays so for ``duration``, give or
        take ``tolerance`` of it.  Returns when it began."""
        begin = self.wait_edge(on, timeout=timeout)
        end = self.wait_edge(not on, timeout=max(timeout, 2 * duration))
        if not within(end.at - begin.at, duration, tolerance):
            self.session.fail(f"{self} was {'on' if on else 'off'} for {end.at - begin.at} ns from {begin.at} ns, not "
                              f"{duration} ns ± {tolerance:.1%}", machine=self.machine)
        return begin

    def expect_blinking(self, *, period: Optional[int] = None, duty: Optional[float] = None, cycles: int = 3,
                        tolerance: float = 0.05, timeout: int = DEFAULT_WAIT) -> Waveform:
        """Run for ``cycles`` cycles, and check that each takes ``period`` and is on
        for ``duty`` of it, give or take ``tolerance`` (of the period)."""
        starts = [self.wait_edge(True, timeout=timeout)]
        for _ in range(cycles):
            starts.append(self.wait_edge(True, timeout=timeout))
        wave = self.waveform(starts[0].at, starts[-1].at)
        for begin, end in zip(starts, starts[1:]):
            took = end.at - begin.at
            high = wave._high(begin.at, end.at)
            if period is not None and not within(took, period, tolerance):
                self.session.fail(f"{self} blinked with a period of {took} ns from {begin.at} ns, not {period} ns ± "
                                  f"{tolerance:.1%}", machine=self.machine)
            if duty is not None and abs(high / took - duty) > tolerance:
                self.session.fail(f"{self} was on for {high / took:.1%} of the cycle from {begin.at} ns, not {duty:.1%} ± "
                                  f"{tolerance:.1%}", machine=self.machine)
        return Waveform(starts[0].at, starts[-1].at, True, wave.edges)

    def expect_steady(self, duration: int, on: Optional[bool] = None) -> None:
        """Run for ``duration`` and check that it doesn't change (and is ``on``)."""
        wave = self.measure(duration)
        if wave.edges:
            edge = wave.edges[0]
            self.session.fail(f"{self} turned {'on' if edge.level else 'off'} at {edge.at} ns, and should not have changed",
                              machine=self.machine)
        if on is not None and wave.first != on:
            self.session.fail(f"{self} was {'on' if wave.first else 'off'}", machine=self.machine)

    # ── The input ─────────────────────────────────────────────────────

    def drive(self, on: bool = True, *, at: int = 0) -> None:
        """Drive the pin from outside: a button pressed, or a signal."""
        level = bool(on) != self.active_low
        session = self.session
        if self._drive is not None:
            session.set_register(self.target, self._drive, int(level), at=at)
            return
        port = session._reader(("port", self.target), lambda: _Port(session, self.target))
        port.drive(self.number, level, max(at, session.now))

    def release(self, *, at: int = 0) -> None:
        """Leave the pin to its pull resistor; where it has none, that is off."""
        if self._drive is not None:
            self.session.set_register(self.target, self._drive, 2, at=at)
        else:
            self.drive(False, at=at)

    def pulse(self, duration: int, *, at: int = 0) -> None:
        """Drive it on for ``duration``: press a button and let it go."""
        start = max(at, self.session.now)
        self.drive(True, at=start)
        self.drive(False, at=start + duration)

    def wait_input_edge(self, on: Optional[bool] = None, *, timeout: int = DEFAULT_WAIT) -> Edge:
        """The next change of what drives the pin from outside (to on, or off): a
        [[gpio]] wire, a part, or the test; after the one that the last
        wait_input_edge() returned."""
        level = self._logic(0)
        register = _INPUTS if self._drive is None else self._drive

        def changes(record) -> bool:
            nonlocal level
            if not (record.label == "set" and record.machine == self.machine and record.device == self.device
                    and record.register == register):
                return False
            now = self._logic(record.value) if self._drive is None else (record.value in (1, 4)) != self.active_low
            before, level = level, now
            return level != before and record.index >= self._input_cursor and (on is None or level == on)

        stop = pb.TraceMatch(machine=self.machine, label="set", device=self.device, reg=register)
        found = self.session._find(0, changes, [stop], timeout)
        if isinstance(found, int):
            what = "change" if on is None else f"go {'on' if on else 'off'}"
            self.session.fail(f"what drives {self} did not {what} by {found} ns (waited {timeout} ns of virtual time)",
                              WaitTimeout, machine=self.machine)
        self._input_cursor = found.index + 1
        return Edge(found.at, level)

    # ── Internals ─────────────────────────────────────────────────────

    def __str__(self) -> str:
        return f"pin {self.number} of {self.target}"

    def _logic(self, outputs: int) -> bool:
        return bool(outputs >> self.number & 1) != self.active_low

    def _is_output(self, record) -> bool:
        return (record.label == "reg" and record.machine == self.machine and record.device == self.device
                and record.register == _OUTPUTS)

    def _save(self):
        return self._cursor, self._input_cursor

    def _restore(self, saved) -> None:
        self._cursor, self._input_cursor = saved

    def _rewound(self, status) -> None:
        self._cursor = self._input_cursor = status.trace_length


class _Port:
    """The inputs of a GPIO device that has them all in one register."""

    def __init__(self, session, target: str):
        self.session = session
        self.target = target
        self._changes: List[tuple] = []  # (time, pin, level), by time: those still to come

    def drive(self, pin: int, level: bool, at: int) -> None:
        now = self.session.now
        value = self.session.inspect().register(self.target, _INPUTS)
        # One for now may not have happened yet; if it has, it does no harm again.
        self._changes = [change for change in self._changes if change[0] >= now]
        self._changes.append((at, pin, level))
        self._changes.sort(key=lambda change: change[0])  # one at the same time comes after those before it
        writes = {}
        for time, number, high in self._changes:
            value = value & ~(1 << number) | int(high) << number
            writes[time] = value
        # Later writes, already asked for, have to know of this change too: the
        # last one asked for at a time counts.
        for time, value in writes.items():
            if time >= at:
                self.session.set_register(self.target, _INPUTS, value, at=time)

    def _save(self):
        return list(self._changes)

    def _restore(self, saved) -> None:
        self._changes = list(saved)

    def _rewound(self, status) -> None:
        self._changes = [change for change in self._changes if change[0] <= status.now]


class PwmChannel:
    """A channel of a PWM device (Session.pwm()): its period and pulse as the
    firmware set them, in ns."""

    def __init__(self, session, device: str, channel: int):
        self.session = session
        self.target = device
        self.channel = channel
        self.machine, self.device = session._endpoint(device, "registers")

    @property
    def period(self) -> int:
        return self._registers()[0]

    @property
    def pulse(self) -> int:
        return self._registers()[1]

    @property
    def frequency(self) -> float:
        """In Hz; 0 while it is off."""
        period = self.period
        return seconds(1) / period if period else 0.0

    @property
    def duty(self) -> float:
        """The part of a period that the pulse lasts, whatever its polarity."""
        period, pulse = self._registers()
        return pulse / period if period else 0.0

    def wait_duty(self, duty: float, *, tolerance: float = 0.02, timeout: int = DEFAULT_WAIT) -> int:
        """Run until the duty cycle is ``duty`` ± ``tolerance``; returns the time."""
        return self._wait(lambda: abs(self.duty - duty) <= tolerance, f"a duty cycle of {duty:.1%} ± {tolerance:.1%}", timeout)

    def wait_frequency(self, frequency: float, *, tolerance: float = 0.02, timeout: int = DEFAULT_WAIT) -> int:
        """Run until the frequency is ``frequency`` Hz, give or take ``tolerance`` of it."""
        return self._wait(lambda: within(self.frequency, frequency, tolerance), f"{frequency} Hz ± {tolerance:.1%}", timeout)

    def _registers(self) -> tuple:
        snapshot = self.session.inspect()
        return tuple(snapshot.register(self.target, 3 * self.channel + i) for i in range(2))

    def _wait(self, reached, what: str, timeout: int) -> int:
        deadline = self.session.now + timeout
        stop = pb.TraceMatch(machine=self.machine, label="reg", device=self.device)
        while not reached():
            now = self.session.now
            if now >= deadline:
                self.session.fail(f"channel {self.channel} of {self.target} did not get to {what} by {now} ns: it has "
                                  f"{self.duty:.1%} at {self.frequency:g} Hz", WaitTimeout, machine=self.machine)
            self.session._advance(deadline, [stop])
        return self.session.now

    def _save(self):
        return None

    def _restore(self, saved) -> None:
        pass

    def _rewound(self, status) -> None:
        pass

"""What a machine prints, line by line, and typing back."""
from __future__ import annotations

import re
from dataclasses import dataclass
from typing import List, Match, Optional, Pattern, Union

from costar.client import DEFAULT_WAIT, CostarError, Record, WaitTimeout, us
from costar.v1 import costar_pb2 as pb


@dataclass(frozen=True)
class Line:
    """A line of output, without its line end."""

    text: str
    at: int  # when its line end was printed, in ns
    match: Optional[Match] = None  # of the pattern that it was waited for with

    def __str__(self) -> str:
        return self.text


class Console:
    """The text that a machine prints, read once from front to back (Session.console()).

    ``source`` is "machine", for what its firmware logs (costar_log(), Zephyr's
    console, semihosting), or "machine.device", for what a UART sends.  Each wait
    goes on from where the last one ended, so output that is already there counts.
    Patterns are regular expressions, searched for; times are virtual.
    """

    def __init__(self, session, source: str, *, input: Optional[str] = None, prompt: Optional[str] = None,
                 newline: str = "\n", interval: int = us(87)):
        """``input`` is the UART that write() types on (default: ``source``, if it is
        one).  ``interval`` is the time between characters typed: a character at
        115200 baud, so that a UART's FIFO doesn't overflow at once.  ``prompt`` is
        what command() waits for, and ``newline`` what write_line() ends with."""
        self.session = session
        self.source = source
        self.machine, _, self.device = source.partition(".")
        if self.device:
            session._endpoint(source, "channel")
        else:
            session._machine_id(self.machine)
        self.input = input or (source if self.device else None)
        self.prompt = prompt
        self.newline = newline
        self.interval = interval
        self._next = 0  # the next trace record to look at
        self._unread = ""  # read from the trace, and not by the test
        self._times: List[tuple] = []  # (how much of _unread there was after a record, its time)
        self._partial = b""  # bytes of an unfinished character
        self._typed_until = 0

    # ── Reading ───────────────────────────────────────────────────────

    def wait_line(self, pattern: Union[str, Pattern, None] = None, *, timeout: int = DEFAULT_WAIT) -> Line:
        """The next line that matches ``pattern`` (None: any line).  Lines before
        it are skipped."""
        regex = re.compile(pattern) if isinstance(pattern, str) else pattern
        skipped: List[str] = []

        def look() -> Optional[Line]:
            while "\n" in self._unread:
                end = self._unread.index("\n")
                text, at = self._unread[:end].rstrip("\r"), self._time_of(end)
                self._consume(end + 1)
                match = regex.search(text) if regex is not None else None
                if regex is None or match:
                    return Line(text, at, match)
                skipped.append(text)
            return None

        found = self._wait(look, b"\n", timeout)
        if found is None:
            what = f"no line matching {regex.pattern!r}" if regex is not None else "no line"
            self._fail(f"{what} from {self.source}", timeout, skipped)
        return found

    def read_line(self, *, timeout: int = DEFAULT_WAIT) -> str:
        """The next line's text."""
        return self.wait_line(timeout=timeout).text

    def wait_lines(self, *patterns: Union[str, Pattern], timeout: int = DEFAULT_WAIT) -> List[Line]:
        """Lines that match ``patterns``, in that order, with others in between."""
        deadline = self.session.now + timeout
        return [self.wait_line(p, timeout=max(deadline - self.session.now, 0)) for p in patterns]

    def wait_text(self, pattern: Union[str, Pattern], *, timeout: int = DEFAULT_WAIT) -> Match:
        """Wait until the output matches ``pattern``, also within a line that isn't
        finished, and go on after the match."""
        regex = re.compile(pattern) if isinstance(pattern, str) else pattern

        def look() -> Optional[Match]:
            match = regex.search(self._unread)
            if match:
                self._consume(match.end())
            return match

        found = self._wait(look, b"", timeout)
        if found is None:
            self._fail(f"no {regex.pattern!r} from {self.source}", timeout, self._unread.split("\n"))
        return found

    def wait_prompt(self, prompt: Optional[str] = None, *, timeout: int = DEFAULT_WAIT) -> str:
        """Wait for a prompt (the console's own by default), exactly as given, at the
        start of a line.  Returns the output before it."""
        prompt = prompt or self.prompt
        if not prompt:
            raise ValueError("wait_prompt() needs a prompt: give it here, or to Session.console()")
        before = ""

        def look() -> bool:
            nonlocal before
            match = re.search(r"(?:^|\n)" + re.escape(prompt), self._unread)
            if match:
                before = self._unread[:match.start()]
                self._consume(match.end())
            return match is not None or None

        if self._wait(look, prompt[-1:].encode(), timeout) is None:
            self._fail(f"no prompt {prompt!r} from {self.source}", timeout, self._unread.split("\n"))
        return before.replace("\r", "")

    def expect_nothing(self, duration: int, pattern: Union[str, Pattern, None] = None) -> None:
        """Run for ``duration``, and fail if output (that matches ``pattern``)
        comes, or was there already."""
        regex = re.compile(pattern if pattern is not None else r"(?s).") if not isinstance(pattern, re.Pattern) else pattern
        self.session.run_for(duration)
        self._pull()
        match = regex.search(self._unread)
        if match:
            line = self._unread[self._unread.rfind("\n", 0, match.start()) + 1:].split("\n")[0]
            self.session.fail(f"{self.source} printed {line!r} at {self._time_of(match.start())} ns, "
                              "and should have printed " + ("nothing" if pattern is None else f"no {regex.pattern!r}"))

    @property
    def unread(self) -> str:
        """What was printed until now and not read yet."""
        self._pull()
        return self._unread

    def flush(self) -> None:
        """Skip what was printed until now."""
        self._pull()
        self._consume(len(self._unread))

    # ── Typing ────────────────────────────────────────────────────────

    def write(self, text: Union[str, bytes], *, interval: Optional[int] = None) -> None:
        """Type ``text``: its characters arrive one after another from now on, after
        those already typed."""
        if self.input is None:
            raise CostarError(f"{self.source} is what its firmware logs, which nobody can type on: name a UART "
                              "(session.console(..., input=\"machine.device\"))")
        interval = self.interval if interval is None else interval
        data = text.encode() if isinstance(text, str) else bytes(text)
        start = max(self.session.now, self._typed_until)
        if interval == 0:
            self.session.deliver(self.input, data, at=start)
            return
        for i, byte in enumerate(data):
            self.session.deliver(self.input, bytes([byte]), at=start + i * interval)
        self._typed_until = start + len(data) * interval

    def write_line(self, text: Union[str, bytes] = "", **options) -> None:
        end = self.newline.encode()
        self.write((text.encode() if isinstance(text, str) else bytes(text)) + end, **options)

    def command(self, line: str, *, timeout: int = DEFAULT_WAIT) -> str:
        """Type a line at a shell and return what it prints until its next prompt,
        without the echo of the line."""
        self.flush()
        self.write_line(line)
        output = self.wait_prompt(timeout=timeout)
        echo, end, rest = output.partition("\n")
        return (rest if end else "") if echo.strip() == line.strip() else output

    # ── Internals ─────────────────────────────────────────────────────

    def _is_mine(self, record: Record) -> bool:
        if record.machine != self.machine:
            return False
        return record.label == "tx" and record.device == self.device if self.device else record.label == "log"

    def _pull(self) -> None:
        records = self.session.trace(self._next)
        self._next += len(records)
        for record in records:
            if not self._is_mine(record):
                continue
            if self.device:
                data = self._partial + record.data
                # The bytes of an unfinished UTF-8 character wait for the rest.
                cut = next((i for i in range(1, min(4, len(data) + 1)) if data[-i] >= 0xC0), 0)
                whole = {0xC0: 2, 0xE0: 3, 0xF0: 4}.get(data[-cut] & 0xF0 if data[-cut] < 0xF8 else 0, 2) if cut else 0
                keep = cut if cut and cut < whole else 0
                self._partial = data[len(data) - keep:] if keep else b""
                self._unread += (data[:len(data) - keep] if keep else data).decode("utf-8", "backslashreplace")
            else:
                self._unread += (record.text or "") + "\n"
            self._times.append((len(self._unread), record.at))

    def _time_of(self, position: int) -> int:
        return next((at for end, at in self._times if end > position), self.session.now)

    def _consume(self, count: int) -> None:
        self._unread = self._unread[count:]
        self._times = [(end - count, at) for end, at in self._times if end > count]

    def _wait(self, look, last: bytes, timeout: int):
        """What ``look()`` finds, looked for whenever output with the bytes ``last``
        comes; None at the deadline."""
        session = self.session
        deadline = session.now + timeout
        stop = (pb.TraceMatch(machine=self.machine, label="tx", device=self.device, contains=last) if self.device
                else pb.TraceMatch(machine=self.machine, label="log"))
        while True:
            self._pull()
            found = look()
            if found is not None:
                return found
            if session.now >= deadline:
                return None
            session._advance(deadline, [stop])

    def _fail(self, what: str, timeout: int, printed: List[str]) -> None:
        shown = [f"  {text!r}" for text in printed[-8:] + ([self._unread] if self._unread and printed[-1:] != [self._unread] else [])]
        self.session.fail(f"{what} by {self.session.now} ns (waited {timeout} ns of virtual time).  "
                          + ("It printed:\n" + "\n".join(shown) if shown else "It printed nothing."),
                          WaitTimeout, machine=self.machine)

    def _save(self):
        return self._next, self._unread, list(self._times), self._partial, self._typed_until

    def _restore(self, saved) -> None:
        self._next, self._unread, times, self._partial, self._typed_until = saved
        self._times = list(times)

    def _rewound(self, status) -> None:
        self._restore((status.trace_length, "", [], b"", 0))

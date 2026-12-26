#!/usr/bin/env python3
"""Translated code in whole processes: side by side, killed, and by the costar command.

The firmware is made here, so that no cross compiler is needed.
"""
import argparse
import concurrent.futures
import os
import pathlib
import shutil
import signal
import struct
import subprocess
import sys
import time

FUNCTIONS = {"start": 0x40, "work": 0x60}


def firmware(base: int) -> bytes:
    """An ELF file for a Cortex-M4 whose code is at `base`: it calls work() for ever."""
    code = bytearray(0x70)
    struct.pack_into("<II", code, 0, 0x2000_1000, base + FUNCTIONS["start"] + 1)
    offset = FUNCTIONS["work"] - (0x44 + 4)
    call = (0xF000 | offset >> 12 & 0x3FF, 0xF800 | offset >> 1 & 0x7FF)
    # movs r0, #0; movs r4, #0; again: bl work; adds r4, #1; b again
    struct.pack_into("<6H", code, 0x40, 0x2000, 0x2400, *call, 0x3401, 0xE7FB)
    # movs r1, #100; again: adds r0, r0, r1; eors r0, r1; subs r1, #1; bne again; bx lr
    struct.pack_into("<6H", code, 0x60, 0x2164, 0x1840, 0x4048, 0x3901, 0xD1FB, 0x4770)

    names = b"\0" + b"".join(name.encode() + b"\0" for name in FUNCTIONS)
    symbols = bytes(16) + b"".join(
        struct.pack("<IIIBBH", names.index(name.encode()), base + at + 1, 12, 0x12, 0, 1) for name, at in FUNCTIONS.items())
    header_size, segment_size, section_size = 52, 32, 40
    code_at = header_size + segment_size
    symbols_at = code_at + len(code)
    names_at = symbols_at + len(symbols)
    sections_at = names_at + len(names) + -len(names) % 4
    header = b"\x7fELF\x01\x01\x01" + bytes(9) + struct.pack(
        "<HHIIIIIHHHHHH", 2, 40, 1, base + 0x41, header_size, sections_at, 0x0500_0000, header_size, segment_size, 1,
        section_size, 4, 3)
    segment = struct.pack("<IIIIIIII", 1, code_at, base, base, len(code), len(code), 5, 4)
    sections = bytes(section_size)
    sections += struct.pack("<10I", 0, 1, 6, base, code_at, len(code), 0, 0, 4, 0)
    sections += struct.pack("<10I", 0, 2, 0, 0, symbols_at, len(symbols), 3, 1, 4, 16)
    sections += struct.pack("<10I", 0, 3, 0, 0, names_at, len(names), 0, 0, 1, 0)
    return header + segment + bytes(code) + symbols + names + bytes(-len(names) % 4) + sections


SCENARIO = """
name = "two-of-a-kind"
duration_ms = 5
[[machine]]
name = "one"
image = "work.elf"
board = "nucleo_f401re"
translate = "%s"
[[machine]]
name = "two"
image = "work.elf"
board = "nucleo_f401re"
translate = "%s"
"""


class Tests:
    def __init__(self, options):
        self.run_elf, self.costar = options.run, options.costar
        self.out = pathlib.Path(options.out)
        shutil.rmtree(self.out, ignore_errors=True)
        self.out.mkdir(parents=True)
        self.elf = self.out / "plain.elf"
        self.elf.write_bytes(firmware(0))
        (self.out / "work.elf").write_bytes(firmware(0x0800_0000))
        self.environment = {name: value for name, value in os.environ.items() if not name.startswith("COSTAR_CACHE")}

    def command(self, *arguments, cache="cache", **environment):
        return {"args": [str(argument) for argument in arguments],
                "env": self.environment | {"COSTAR_CACHE_DIR": str(self.out / cache)} | environment}

    def start(self, *arguments, **settings):
        return subprocess.run(**self.command(*arguments, **settings), capture_output=True, text=True, timeout=300)

    def hash_of(self, mode, *arguments, **settings):
        done = self.start(self.run_elf, "--board", "cortex-m4", "--translate", mode, "--hash", "--for-ms", "20",
                          *arguments, self.elf, **settings)
        lines = [line for line in done.stdout.splitlines() if line.startswith("state ")]
        assert len(lines) == 1, done
        return lines[0], done.stderr

    def entries(self, cache):
        return sorted(path.name for path in (self.out / cache).iterdir() if not path.suffix)

    # ── The tests ─────────────────────────────────────────────────────

    def same_in_any_slices(self):
        expected, _ = self.hash_of("off")
        for slice in ("10", "70", "1000", "20000000"):
            state, said = self.hash_of("wait", "--slice", slice)
            assert state == expected and "slower" not in said, (slice, said)

    def processes_share_the_work(self):
        expected, _ = self.hash_of("off")
        with concurrent.futures.ThreadPoolExecutor(6) as pool:
            for state, said in pool.map(lambda _: self.hash_of("wait", cache="shared"), range(6)):
                assert state == expected and "slower" not in said, said
        assert len(self.entries("shared")) == 1, self.entries("shared")

    def killed_while_it_compiles(self):
        expected, _ = self.hash_of("off")
        cache = self.out / "killed"
        for _ in range(3):
            victim = subprocess.Popen(**self.command(self.run_elf, "--board", "cortex-m4", "--translate", "wait",
                                                     "--for-ms", "20", self.elf, cache="killed"),
                                      stdout=subprocess.DEVNULL, start_new_session=True)
            while victim.poll() is None and not list(cache.glob("*.work/*.cpp")):
                time.sleep(0.001)
            # The compilers too, as when a machine loses power.
            os.killpg(victim.pid, signal.SIGKILL)
            victim.wait()
        state, said = self.hash_of("wait", cache="killed")
        assert state == expected and "slower" not in said, said

    def scenarios_choose(self):
        for mode in ("off", "auto", "wait"):
            (self.out / f"{mode}.toml").write_text(SCENARIO % (mode, mode))
        runs = [self.start(self.costar, "run", self.out / f"{mode}.toml") for mode in ("off", "auto", "wait")]
        runs.append(self.start(self.costar, "run", self.out / "off.toml", "--translate", "wait"))
        for done in runs:
            assert done.returncode == 0 and done.stderr == "" and done.stdout == runs[0].stdout, done
        (self.out / "wrong.toml").write_text(SCENARIO % ("fast", "off"))
        wrong = self.start(self.costar, "run", self.out / "wrong.toml")
        assert wrong.returncode != 0 and 'translate is "off", "auto" or "wait", not "fast"' in wrong.stderr, wrong

    def cache_filled_beforehand(self):
        scenario = self.out / "off.toml"
        first = self.start(self.costar, "translate", scenario, cache="filled")
        assert first.returncode == 0 and "two-of-a-kind, one: 11 instructions translated" in first.stdout, first
        assert "two-of-a-kind, two: in the cache already" in first.stdout, first
        # A compiler is no longer needed.
        second = self.start(self.costar, "translate", scenario, cache="filled", COSTAR_CXX="no-such-compiler")
        assert second.returncode == 0 and second.stdout.count("in the cache already") == 2, second

    def without_a_compiler(self):
        done = self.start(self.costar, "translate", self.out / "off.toml", cache="empty", COSTAR_CXX="no-such-compiler")
        assert done.returncode == 1 and done.stdout.count("not translated") == 2, done
        assert done.stderr.count("slower") == 1 and "there is no C++ compiler" in done.stderr, done


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", required=True, help="costar_run_elf")
    parser.add_argument("--costar", required=True, help="the costar command")
    parser.add_argument("--out", required=True, help="a directory of its own")
    options = parser.parse_args()
    if not any(map(shutil.which, ("c++", "g++", "clang++"))) or not hasattr(os, "killpg"):
        print("skipped: there is no C++ compiler, or no POSIX")
        sys.exit(77)
    tests = Tests(options)
    for test in (tests.same_in_any_slices, tests.processes_share_the_work, tests.killed_while_it_compiles,
                 tests.scenarios_choose, tests.cache_filled_beforehand, tests.without_a_compiler):
        test()
        print("passed:", test.__name__, flush=True)


if __name__ == "__main__":
    main()

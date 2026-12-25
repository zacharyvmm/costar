#!/usr/bin/env python3
"""The costar command's tools for target binaries: --gdb, --coverage, --execution-trace, --pcap and --record.

  cli_tools.py --costar COSTAR_BOARDS --data DIR --out DIR TEST

`--costar` has the hifive1 board built in (costar_boards.cpp); `--data` holds tooling.elf.  The tests
of Arm boards take the costar command itself, which has them in files, and stm32_boots.elf with
debugging information.
Exits with 77 (skipped) if TEST needs a program that isn't here, 1 if a check fails.
"""
import argparse
import pathlib
import re
import shutil
import struct
import subprocess
import sys

SCENARIO = """
name = "tools"
duration_ms = 120
[[machine]]
name = "node"
image = "tooling.elf"
board = "hifive1"
[[machine]]
name = "other"
image = "tooling.elf"
board = "hifive1"
[[machine]]
name = "tester"
devices = [{ name = "port", kind = "channel" }]
[[wire]]
endpoints = ["node.uart0", "tester.port"]
protocol = "uart"
[[input]]
at_ms = 20
target = "tester.port"
send = "measure\\n"
"""

ALONE = """
name = "alone"
duration_ms = 120
[[machine]]
name = "node"
image = "tooling.elf"
board = "hifive1"
"""


ARM = """
name = "boots"
duration_ms = 30
[[machine]]
name = "node"
image = "stm32_boots.elf"
board = "nucleo_f401re"
[[machine]]
name = "tester"
devices = [{ name = "port", kind = "channel" }]
[[wire]]
endpoints = ["node.usart1", "tester.port"]
protocol = "uart"
[[input]]
at_ms = 20
target = "tester.port"
send = "hi\\n"
"""


class Tools:
    def __init__(self, args):
        self.costar = args.costar
        self.gdb = args.gdb
        self.data = args.data
        self.out = args.out / args.test
        shutil.rmtree(self.out, ignore_errors=True)
        self.out.mkdir(parents=True)

    def scenario(self, name, text):
        file = self.out / f"{name}.toml"
        file.write_text(text)
        return file

    def run(self, *args, status=0, **kwargs):
        done = subprocess.run([self.costar, *map(str, args), "--images", str(self.data)], capture_output=True, text=True,
                              timeout=60, **kwargs)
        if done.returncode != status:
            raise AssertionError(f"status {done.returncode} of {args}, not {status}:\n{done.stdout}{done.stderr}")
        return done

    def debug(self, scenario, machine, commands, elf):
        """The trace of a run with GDB on `machine`, and what GDB said."""
        server = subprocess.Popen([self.costar, "run", str(scenario), "--images", str(self.data), "--gdb", "0",
                                   "--gdb-machine", machine], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            port = re.search(r":(\d+)", server.stderr.readline())[1]
            options = [word for command in commands.replace("PORT", port).splitlines() for word in ("-ex", command)]
            output = subprocess.run([self.gdb, "-nx", "-batch", *options, str(elf)], capture_output=True, text=True,
                                    timeout=60, stdin=subprocess.DEVNULL)
            traced, errors = server.communicate(timeout=30)
        finally:
            server.kill()
        return traced, output.stdout + output.stderr + errors


def check(condition, what):
    if not condition:
        raise AssertionError(what)


# ── The tests ────────────────────────────────────────────────────────


GDB_COMMANDS = """
set pagination off
set confirm off
set width 0
target remote :PORT
break measure
continue
printf "stopped: %d %d\\n", input, ticks > 15
backtrace
watch ticks
continue
printf "ticked: %d\\n", ticks
set $ticks = ticks
delete
reverse-stepi 3
printf "back: %d\\n", $ticks - ticks
continue
""".strip()


def gdb(tools):
    """GDB on one machine of three: the run's trace is what it is without GDB."""
    if shutil.which(tools.gdb) is None:
        return 77
    scenario = tools.scenario("tools", SCENARIO)
    alone = tools.run("run", scenario).stdout
    check(" stop 0" not in alone, "the firmware ran")
    traced, text = tools.debug(scenario, "node", GDB_COMMANDS, tools.data / "tooling.elf")
    check("stopped: 10 1\n" in text, f"no stop in measure():\n{text}")
    check(re.search(r"#1 .*\bcommand \(", text), f"no backtrace:\n{text}")
    check(re.search(r"^ticked: \d+$", text, re.MULTILINE), f"no watchpoint:\n{text}")
    check("back: 1\n" in text, f"no step back:\n{text}")
    check(traced == alone, f"debugging changed the trace\n--- alone\n{alone}\n--- with GDB\n{traced}\n{text}")
    return 0


def gdb_errors(tools):
    """What --gdb can't do is said."""
    scenario = tools.scenario("tools", SCENARIO)
    several = tools.run("run", scenario, "--gdb", 0, status=1)
    check("--gdb-machine (node, other)" in several.stderr, several.stderr)
    passive = tools.run("run", scenario, "--gdb", 0, "--gdb-machine", "tester", status=1)
    check("has no firmware" in passive.stderr, passive.stderr)
    alone = tools.run("run", scenario, "--gdb", 0, "--gdb-machine", "node", "--coverage", tools.out / "c.info", status=2)
    check("--coverage" in alone.stderr, alone.stderr)
    none = tools.scenario("none", 'name = "none"\nduration_ms = 1\n[[machine]]\nname = "m"\n')
    for option in ("--coverage", "--execution-trace"):
        done = tools.run("run", none, option, tools.out / "x", status=1)
        check("target binary" in done.stderr, done.stderr)


def functions(text):
    """An lcov file's calls of each function."""
    return {name: int(count) for count, name in re.findall(r"^FNDA:(\d+),(.*)$", text, re.MULTILINE)}


def coverage(tools):
    """lcov, added up over machines and over the scenarios of costar test."""
    alone = tools.scenario("alone", ALONE)
    both = tools.scenario("tools", SCENARIO + '[expect]\n[[expect.event]]\nmachine = "node"\nlabel = "tx"\nbefore_ms = 100\n')
    plain = tools.run("run", alone).stdout
    one, two = tools.out / "one.info", tools.out / "two.info"
    check(tools.run("run", alone, "--coverage", one).stdout == plain, "--coverage changed the trace")
    tools.run("run", both, "--coverage", two)
    first, second = functions(one.read_text()), functions(two.read_text())
    check(first["main"] == 1 and second["main"] == 2, f"calls of main: {first} {second}")
    check(first["measure"] == 0 and second["measure"] == 1, f"calls of measure: {first} {second}")
    check(re.search(r"^SF:.*main\\.c$|^SF:.*main\.c$", one.read_text(), re.MULTILINE), "no source file")

    # Both scenarios, in processes of their own: the same as one after the other.
    tests = tools.out / "tests"
    tests.mkdir()
    expectation = '[expect]\n[[expect.event]]\nmachine = "node"\nlabel = "tx"\nbefore_ms = 100\n'
    (tests / "alone.toml").write_text(ALONE + expectation)
    (tests / "tools.toml").write_text(both.read_text())
    sums = []
    for jobs in (1, 2):
        merged = tools.out / f"merged{jobs}.info"
        tools.run("test", tests, "-j", jobs, "--coverage", merged)
        sums.append(merged.read_text())
    check(sums[0] == sums[1], "coverage depends on -j")
    total = functions(sums[0])
    check(total == {name: first[name] + second[name] for name in first}, f"{total} is not {first} + {second}")

    # Two binaries: one file each.
    shutil.copy(tools.data / "tooling.elf", tools.out / "another.elf")
    mixed = tools.scenario("mixed", ALONE.replace("alone", "mixed") +
                           '[[machine]]\nname = "second"\nimage = "another.elf"\nboard = "hifive1"\n')
    tools.run("run", mixed, "--coverage", tools.out / "mixed.info")
    check((tools.out / "mixed-tooling.info").read_text() == (tools.out / "mixed-another.info").read_text() == one.read_text(),
          "one file per binary")


def execution_trace(tools):
    alone = tools.scenario("alone", ALONE.replace("120", "3"))
    file = tools.out / "trace.txt"
    plain = tools.run("run", alone).stdout
    check(tools.run("run", alone, "--execution-trace", file).stdout == plain, "--execution-trace changed the trace")
    text = file.read_text()
    check(text.startswith("# 0 ns: power on\n"), text[:200])
    check("main" in text and "print" in text, text[:2000])
    # A reset starts it again.
    reset = tools.scenario("reset", ALONE.replace("120", "3") +
                           '[[input]]\nat_ms = 2\ntarget = "node"\npower = "reset"\n')
    tools.run("run", reset, "--execution-trace", file)
    check("\n# 2000000 ns: power on\n" in file.read_text(), "no second power on")
    several = tools.scenario("tools", SCENARIO.replace("120", "2"))
    tools.run("run", several, "--execution-trace", file)
    check((tools.out / "trace-node.txt").exists() and (tools.out / "trace-other.txt").exists(), "one file per machine")


def pcap(tools):
    scenario = tools.scenario("tools", SCENARIO)
    file = tools.out / "wire.pcapng"
    trace = tools.run("run", scenario, "--pcap", file).stdout
    data, blocks = file.read_bytes(), []
    while data:
        kind, length = struct.unpack_from("<II", data)
        check(struct.unpack_from("<I", data, length - 4)[0] == length and length % 4 == 0, "a block's lengths")
        blocks.append((kind, data[8:length - 4]))
        data = data[length:]
    check([kind for kind, _ in blocks[:2]] == [0x0A0D0D0A, 1], f"{[kind for kind, _ in blocks[:4]]}")
    link_type = struct.unpack_from("<H", blocks[1][1])[0]
    check(link_type == 147, f"link type {link_type}")
    packets = []
    for kind, body in blocks[2:]:
        check(kind == 6, f"block {kind}")
        _, high, low, size, _ = struct.unpack_from("<IIIII", body)
        packets.append(((high << 32) + low, body[20:20 + size]))
    sent = [(int(at), bytes.fromhex(data)) for at, data in
            re.findall(r"^(\d+) m[02] tx (?:uart0|port) ([0-9a-f]+)$", trace, re.MULTILINE)]
    check(packets == sent and b"sum 210" in b"".join(data for _, data in sent), "the packets are not the frames sent")


def record(tools):
    """A live session becomes a test with the same trace."""
    alone = tools.scenario("alone", ALONE.replace("120", "3000"))
    recorded = tools.out / "session.toml"
    keys = tools.out / "keys"
    keys.write_bytes(b"\n\nticks\n")  # as text, Windows would send \r\n: more than the UART's 8 bytes hold
    with keys.open("rb") as typed:
        live = tools.run("run", alone, "--console", "node.uart0", "--record", recorded,
                         "--trace", tools.out / "live.trace", stdin=typed)
    check("ticks " in live.stdout, live.stdout)
    text = recorded.read_text()
    check('extends = "alone.toml"' in text and "deliver_hex" in text, text)
    replay = tools.run("run", recorded).stdout
    check(replay == (tools.out / "live.trace").read_text(), "the replay's trace is not the live one's")
    check("PASS" in tools.run("test", recorded).stdout, "costar test")
    useless = tools.run("run", alone, "--record", recorded, status=1)
    check("nothing comes from the host" in useless.stderr, useless.stderr)
    # Neither the trace nor the scenario that runs may be overwritten.
    before = alone.read_text()
    for taken, why in [(tools.out / "session.trace", "is where the trace would go"), (alone, "is the scenario that runs")]:
        refused = tools.run("run", alone, "--console", "node.uart0", "--record", taken, status=2)
        check(why in refused.stderr, refused.stderr)
    check(alone.read_text() == before and recorded.read_text() == text, "a refused recording changed a file")


def packets_of(file):
    """The bytes of each packet of a pcapng file."""
    data, packets = file.read_bytes(), []
    while data:
        kind, length = struct.unpack_from("<II", data)
        if kind == 6:
            packets.append(data[28:28 + struct.unpack_from("<I", data, 20)[0]])
        data = data[length:]
    return packets


def arm(tools):
    """A board that comes with costar: coverage, execution trace and pcap leave the run as it is."""
    scenario = tools.scenario("boots", ARM)
    plain = tools.run("run", scenario).stdout
    info, trace, wire = tools.out / "boots.info", tools.out / "boots.txt", tools.out / "boots.pcapng"
    traced = tools.run("run", scenario, "--coverage", info, "--execution-trace", trace, "--pcap", wire).stdout
    check(traced == plain, f"the tools changed the trace:\n{plain}\n{traced}")
    calls = functions(info.read_text())
    # Three bytes came, each with an interrupt.
    expected = {"reset": 1, "main": 1, "count_boot": 1, "start_usart": 2, "usart1_interrupt": 3, "button_interrupt": 0}
    check({name: calls.get(name) for name in expected} == expected, f"{calls}")
    check("usart1_interrupt" in trace.read_text(), "no interrupt in the execution trace")
    sent = b"".join(packets_of(wire))
    check(sent == b"boot 1\nhi\n", f"the wire carried {sent}")


ARM_GDB_COMMANDS = """
set pagination off
set confirm off
set width 0
target remote :PORT
break count_boot
continue
backtrace
finish
break usart1_interrupt
continue
set $before = $pc
stepi
reverse-stepi
printf "back %d\\n", $pc == $before
info registers xpsr
delete
continue
""".strip()


def arm_gdb(tools):
    """GDB on a board that comes with costar."""
    if shutil.which(tools.gdb) is None:
        return 77
    scenario = tools.scenario("boots", ARM)
    alone = tools.run("run", scenario).stdout
    traced, text = tools.debug(scenario, "node", ARM_GDB_COMMANDS, tools.data / "stm32_boots.elf")
    check(re.search(r"^#1 .*\bmain \(", text, re.MULTILINE), f"no backtrace:\n{text}")
    check(re.search(r"^Value returned is \$\d+ = 1$", text, re.MULTILINE), f"no finish:\n{text}")
    check("back 1\n" in text, f"no step back:\n{text}")
    # In the handler of interrupt 37, exception 53.
    status = re.search(r"^xpsr\s+0x([0-9a-f]+)", text, re.MULTILINE)
    check(status and int(status[1], 16) & 0x1FF == 53, f"not in the interrupt:\n{text}")
    check(traced == alone, f"debugging changed the trace\n--- alone\n{alone}\n--- with GDB\n{traced}\n{text}")


TESTS = {test.__name__: test for test in (gdb, gdb_errors, coverage, execution_trace, pcap, record, arm, arm_gdb)}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--costar", required=True)
    parser.add_argument("--gdb", default="riscv-none-elf-gdb")
    parser.add_argument("--data", type=pathlib.Path, required=True)
    parser.add_argument("--out", type=pathlib.Path, required=True)
    parser.add_argument("test", choices=TESTS)
    args = parser.parse_args()
    try:
        status = TESTS[args.test](Tools(args)) or 0
    except AssertionError as problem:
        print(f"FAILED: {problem}")
        return 1
    print("skipped: a program it needs isn't here" if status == 77 else "ok")
    return status


if __name__ == "__main__":
    sys.exit(main())

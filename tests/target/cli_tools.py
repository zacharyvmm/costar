#!/usr/bin/env python3
"""The costar command's tools for target binaries: --gdb, --coverage, --execution-trace, --pcap, --record,
--from-state, --log-calls and --profile.

  cli_tools.py --costar COSTAR_BOARDS --data DIR --out DIR TEST

`--costar` has the hifive1 board built in (costar_boards.cpp); `--data` holds tooling.elf.  The tests
of Arm boards take the costar command itself, which has them in files, and stm32_boots.elf or
arm_freertos.elf with debugging information.
Exits with 77 (skipped) if TEST needs a program that isn't here, 1 if a check fails.
"""
import argparse
import json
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

    def debug(self, scenario, machine, commands, elf, *options):
        """The trace of a run with GDB on `machine`, and what GDB said."""
        server = subprocess.Popen([self.costar, "run", str(scenario), "--images", str(self.data), "--gdb", "0",
                                   "--gdb-machine", machine, *map(str, options)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            port = next(found[1] for found in (re.search(r"remote :(\d+)", line) for line in server.stderr) if found)
            commands = [word for command in commands.replace("PORT", port).splitlines() for word in ("-ex", command)]
            output = subprocess.run([self.gdb, "-nx", "-batch", *commands, str(elf)], capture_output=True, text=True,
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
    # The scenario's profile is no other than the option's.
    window = '[profile]\nfile = "window.folded"\n'
    for text, options, what in ((SCENARIO, ("--profile", tools.out / "p.txt"), "--profile"), (SCENARIO + window, (), "tools's [profile]")):
        profiled = tools.run("run", tools.scenario("tools", text), "--gdb", 0, "--gdb-machine", "node", *options, status=2)
        check(f"not with {what}" in profiled.stderr, profiled.stderr)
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


def arm_hooks(tools):
    """Calls, accesses, interrupts and a profile on a board that comes with costar."""
    scenario = tools.scenario("boots", ARM)
    alone = tools.run("run", scenario).stdout
    files = [tools.out / f"cpu.{kind}" for kind in ("folded", "json", "txt")]
    logs = ["--log-calls", "send", "--log-returns", "count_boot", "--log-accesses", "usart1.CR1"]
    logged = tools.run("run", scenario, *logs, *(word for file in files for word in ("--profile", file))).stdout
    check(re.sub(r"^\d+ m0 (call|return|access) .*\n", "", logged, flags=re.MULTILINE) == alone, logged)
    # The compiler may leave `usart` out of a send() that it made for one of them.
    check(re.search(r"^\d+ m0 call send\S*\(.*c='b'\)", logged, re.MULTILINE), logged)
    check(re.search(r"^\d+ m0 return count_boot = 1 after \d+ ns", logged, re.MULTILINE), logged)
    check(re.search(r"^\d+ m0 access write usart1\.CR1 = 0x202c, in start_usart", logged, re.MULTILINE), logged)

    folded, report = files[0].read_text(), files[2].read_text()
    check(re.search(r"^node;startup;reset;main;count_boot \d+$", folded, re.MULTILINE), folded)
    check(re.search(r"^node;\[usart1\];usart1_interrupt(;send\S*)? \d+$", folded, re.MULTILINE), folded)
    waits = re.search(r"^\s+3\s+(\d+)\s+(\d+)\s+(\d+)\s+\d+\s+\d+\s+usart1$", report, re.MULTILINE)
    check(waits and int(waits[1]) <= int(waits[2]) <= int(waits[3]) < 5000, report)
    check("[usart1]" in files[1].read_text(), "no interrupt on the timeline")

    changed = tools.scenario("changed", ARM + """
[[hook]]
machine = "node"
name = "it"
interrupt = "usart1"
times = 1
[[hook]]
machine = "node"
call = "count_boot"
return = 7
[[expect.call]]
machine = "node"
function = "usart1_interrupt"
times = 3
after_ms = 20
""")
    done = tools.run("run", changed, "--format", "jsonl")
    sent = bytes.fromhex("".join(re.findall(r'"label":"tx","value":1,"device":"usart1","hex":"(..)"', done.stdout)))
    check(sent.startswith(b"boot 7\n"), f"{sent}")
    check(done.stdout.count('it: usart1 (53)') == 1, done.stdout)


THREADS = """
name = "threads"
duration_ms = 1000
[[machine]]
name = "node"
image = "arm_freertos.elf"
board = "m4.toml"
"""

PLAIN_M4 = """
[core]
type = "cortex-m4"
hz = 100_000_000
fpu = "sp"
priority_bits = 8
bitband = true
[memory.code]
base = 0
size = 0x400000
[memory.ram]
base = 0x20000000
size = 0x400000
"""


def arm_threads(tools):
    """A profile of FreeRTOS (arm/freertos/main.c) has its tasks and interrupts apart."""
    (tools.out / "m4.toml").write_text(PLAIN_M4)
    files = [tools.out / f"cpu.{kind}" for kind in ("folded", "txt")]
    done = tools.run("run", tools.scenario("threads", THREADS), *(word for file in files for word in ("--profile", file)))
    check("queue in order=1" in done.stdout, done.stdout)
    folded, report = (file.read_text() for file in files)
    stacks = {stack: int(time) for stack, time in (line.rsplit(" ", 1) for line in folded.splitlines())}
    # Each task has its own function on the outside, and the scheduler is in none of them.
    for task, function in {"float": "float_task", "send": "producer", "receive": "consumer", "main": "main_task",
                           "irq": "interrupt_task", "Tmr Svc": "prvTimerTask"}.items():
        of_task = [stack for stack in stacks if stack.startswith(f"node;{task};")]
        check(of_task and all(stack.split(";")[2] == function for stack in of_task), f"{task}: {of_task}")
    check("node;[PendSV];PendSV_Handler;vTaskSwitchContext" in stacks, folded)
    check(not any("PendSV_Handler" in stack for stack in stacks if "[PendSV]" not in stack), folded)
    # Every nanosecond of the run is somewhere.
    whole = float(re.search(r"^node: ([\d.]+) ms, of which 0.000000 ms", report, re.MULTILINE)[1])
    check(round(whole * 1e6) == sum(stacks.values()), f"{whole} ms, but {sum(stacks.values())} ns")
    check(re.search(r"^\s+62(\s+\d+){5}\s+interrupt 20$", report, re.MULTILINE), report)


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


STATE_GDB_COMMANDS = """
set pagination off
set confirm off
set width 0
target remote :PORT
printf "at the end: %d\\n", ticks
break measure
continue
printf "stopped: %d\\n", input
""".strip()


def state(tools):
    """A failure's state opens again: it goes on like the run that was not cut, and GDB looks at it."""
    never = '[expect]\n[[expect.event]]\nmachine = "node"\nlabel = "never"\n'
    failing = tools.scenario("failing", SCENARIO.replace("120", "15") + never)
    whole = tools.run("run", failing, "--until-ms", "120", status=1).stdout
    first = tools.run("run", failing, status=1).stdout
    failed = tools.run("test", failing, "--artifacts", tools.out / "art", status=1).stdout
    art = pathlib.Path(re.search(r"artifacts: (.*)", failed)[1])
    summary = (art / "summary.txt").read_text()
    check("state: state.costar, at 15000000 ns" in summary and "--from-state" in summary and "--gdb 3333" in summary, summary)
    saved = art / "state.costar"
    rest = tools.run("run", failing, "--from-state", saved, "--until-ms", "120", status=1)
    check(first and first + rest.stdout == whole, f"going on differs:\n{first}--- rest\n{rest.stdout}--- whole\n{whole}")
    check("state.costar is at 15000000 ns" in rest.stderr, rest.stderr)
    # Again from a state of a run that started from one, and in two halves.
    later = tools.out / "later.costar"
    second = tools.run("run", failing, "--from-state", saved, "--until-ms", "50", "--save-state", later, status=1).stdout
    third = tools.run("run", failing, "--from-state", later, "--until-ms", "120", status=1).stdout
    check(first + second + third == whole, "two states in a row differ")
    # A state has what the command that saved it logs, and no record comes twice if it is asked for again.
    logs = ("--log-calls", "node:*")
    logged = tools.run("run", failing, "--until-ms", "120", *logs, status=1).stdout
    begun = tools.run("run", failing, "--until-ms", "15", "--save-state", later, *logs, status=1).stdout
    check(" call measure(" in logged, logged)
    for more in ((), logs):
        gone_on = tools.run("run", failing, "--from-state", later, "--until-ms", "120", *more, status=1).stdout
        check(begun + gone_on == logged, f"{more}:\n{gone_on}")

    # Nothing is written over the scenario, or over what the same command writes.
    text = failing.read_text()
    for clash, why in [(("--trace", failing), "is the scenario that runs"), (("--save-state", failing), "is the scenario that runs"),
                       (("--trace", tools.out / "x", "--save-state", tools.out / "x"), "--trace and --save-state are the same file")]:
        check(why in tools.run("run", failing, *clash, status=2).stderr, why)
    check(failing.read_text() == text and not (tools.out / "x").exists(), "a refused command wrote a file")

    # What doesn't fit is said.
    def refused(why, scenario, *options, file=saved):
        done = tools.run("run", scenario, "--from-state", file, *options, status=1)
        check(why in done.stderr, f"{why!r} not in: {done.stderr}")
    (tools.out / "another.elf").write_bytes((tools.data / "tooling.elf").read_bytes().replace(b"ticks ", b"tocks "))
    refused("machine 'node' has other firmware", failing, "--set", "machine.node.image=another.elf")
    refused("it has other machines", tools.scenario("alone", ALONE))
    refused("it has other inputs", tools.scenario("less", SCENARIO[:SCENARIO.index("[[input]]")]))
    refused("it has other inputs", tools.scenario("said", SCENARIO.replace("measure", "measurf")))  # still to come
    other = tools.out / "other.costar"
    content = saved.read_bytes()
    other.write_bytes(re.sub(rb"format \d+, costar ", b"format 0, costar ", content, count=1))
    refused("was saved by another costar (format 0", failing, file=other)
    other.write_bytes(content[:-100] + bytes(100))
    refused("is damaged", failing, file=other)
    refused("is not a state that costar saved", failing, file=failing)

    # However the code is executed before and after, also between a call and its return.
    logs = ("--log-returns", "node:measure")
    whole = tools.run("run", failing, *logs, "--until-ms", "120", status=1).stdout
    called, returned = (int(re.search(rf"^(\d+) m0 {what} measure\b", whole, re.MULTILINE)[1]) for what in ("call", "return"))
    check(called + 10 < returned, whole)
    middle = tools.scenario("middle", failing.read_text().replace("duration_ms = 15", f"duration_ns = {called + 5}"))
    for before, after in (("wait", "off"), ("off", "wait")):
        half = tools.out / f"{before}.costar"
        first = tools.run("run", middle, *logs, "--save-state", half, "--set", f"machine.node.translate={before}", status=1).stdout
        check("call measure" in first and "return measure" not in first, first)
        rest = tools.run("run", middle, "--from-state", half, "--until-ms", "120", "--set", f"machine.node.translate={after}", status=1)
        check(first + rest.stdout == whole, f"translate {before}, then {after}:\n{first}--- rest\n{rest.stdout}--- whole\n{whole}")

    # What a run has written is whole, also if the run then fails.
    timeline = tools.out / "timeline.json"
    tools.run("run", failing, "--perfetto", timeline, "--save-state", tools.out / "nowhere" / "x.costar", status=1)
    check(json.loads(timeline.read_text()), "an empty timeline")

    if shutil.which(tools.gdb) is None:
        return
    traced, text = tools.debug(failing, "node", STATE_GDB_COMMANDS, tools.data / "tooling.elf",
                               "--from-state", saved, "--until-ms", "120")
    check(re.search(r"^at the end: \d+$", text, re.MULTILINE), text)
    check("stopped: 10\n" in text, f"no stop in measure():\n{text}")


HOOKS = """
[[hook]]
machine = "node"
name = "second"
call = "measure"
arguments = { input = 10 }
skip = 1
return = 5
[[hook]]
machine = "node"
watch = "presses"
"""


def hooks(tools):
    """Calls and accesses in the trace, a function that is left out, and [[expect.call]]."""
    twice = SCENARIO + '[[input]]\nat_ms = 40\ntarget = "tester.port"\nsend = "measure\\n"\n'
    plain = tools.scenario("plain", twice)
    alone = tools.run("run", plain).stdout
    logs = ("--log-calls", "node:measure", "--log-returns", "node:same", "--log-accesses", "node:uart0+0x8")
    logged = tools.run("run", plain, *logs).stdout
    labels = r"^\d+ m0 (call|return|access) .*\n"
    check(re.sub(labels, "", logged, flags=re.MULTILINE) == alone, f"logs changed the rest of the trace:\n{logged}")
    check(len(re.findall(r"^\d+ m0 call measure\(input=10\)", logged, re.MULTILINE)) == 2, logged)
    check(re.search(r'^\d+ m0 call same\(a="measure", b="ticks"\)', logged, re.MULTILINE), logged)
    check(re.search(r"^\d+ m0 return same = false after \d+ ns", logged, re.MULTILINE), logged)
    check(re.search(r"^\d+ m0 access write uart0\+0x8 = 0x1, in main", logged, re.MULTILINE), logged)
    for how in ("off", "wait"):
        other = tools.run("run", plain, *logs, "--set", f"machine.node.translate={how}").stdout
        check(other == logged, f"translate = {how} logs something else:\n{other}")

    changed = tools.run("run", tools.scenario("hooks", twice + HOOKS)).stdout
    check("hook second: measure(input=10)" in changed, changed)
    said = b"".join(bytes.fromhex(data) for data in re.findall(r"^\d+ m0 tx uart0 ([0-9a-f]+)$", changed, re.MULTILINE))
    check(b"sum 210\n" in said and b"sum 5\n" in said, f"{said}")

    def expect(name, text, status, *says):
        expected = tools.scenario(name, twice + '[expect]\n[[expect.call]]\nmachine = "node"\n' + text)
        done = tools.run("test", expected, status=status)
        for say in says:
            check(say in done.stdout + done.stderr, f"{name}: no {say!r} in\n{done.stdout}{done.stderr}")
    expect("called", 'function = "measure"\narguments = { input = 10 }\nreturns = 210\ntimes = 2\n', 0)
    expect("window", 'function = "measure"\nafter_ms = 30\nbefore_ms = 50\ntimes = 1\n', 0)
    expect("never", 'function = "measure"\narguments = { 0 = 11 }\ntimes = 0\n', 0)
    expect("other", 'function = "measure"\narguments = { input = 11 }\n', 1, "measure(input=11)")
    expect("twice", 'function = "measure"\ntimes = 3\n', 1, "measure()", "3", "2")
    expect("nothing", 'function = "nothing_like_it"\n', 1, "nothing_like_it")

    # A hook that answers the call is after those that only look.
    answered = '[[hook]]\nmachine = "node"\ncall = "measure"\nreturn = 0\n[[expect.call]]\nmachine = "node"\nfunction = "measure"\n'
    seen = tools.run("run", tools.scenario("answered", twice + answered), "--log-calls", "node:measure").stdout
    check(len(re.findall(r"^\d+ m0 call measure\(input=10\)", seen, re.MULTILINE)) == 2, seen)
    refused = tools.run("run", tools.scenario("unexpected", twice + answered + "times = 0\n"), status=1).stderr
    check("expected no node to call measure()" in refused, refused)

    # A pattern that nothing matches would log nothing, for ever.
    for more, why in [(("--log-accesses", "usrat*"), "--log-accesses: usrat*: no peripheral"),
                      (("--set", "machine.node.log_accesses=uatr0"), "uatr0: no peripheral")]:
        done = tools.run("run", plain, *more, status=1)
        check(why in done.stderr, done.stderr)


def profile(tools):
    """Every nanosecond is somewhere, whatever way the code is executed, and the run is the same."""
    scenario = tools.scenario("tools", SCENARIO)
    alone = tools.run("run", scenario).stdout
    files = [tools.out / f"cpu.{kind}" for kind in ("folded", "json", "txt")]
    options = [word for file in files for word in ("--profile", file)]
    check(tools.run("run", scenario, *options).stdout == alone, "--profile changed the trace")
    first = [file.read_text() for file in files]
    tools.run("run", scenario, *options, "--set", "machine.node.translate=off")
    check(first == [file.read_text() for file in files], "a second run measured something else")
    stacks = {stack: int(time) for stack, time in (line.rsplit(" ", 1) for line in first[0].splitlines())}
    check(any(re.fullmatch(r"node;.*main;measure", stack) for stack in stacks), first[0])
    check(not any(re.fullmatch(r"other;.*measure", stack) for stack in stacks), first[0])
    # Each file that is asked for is there, also two of a kind.
    twice = [tools.out / "one.json", tools.out / "two.json"]
    tools.run("run", scenario, "--profile", twice[0], "--profile", twice[1])
    check([file.read_text() for file in twice] == [first[1]] * 2, "two timelines aren't both there")
    events = json.loads(first[1])["traceEvents"]
    check(any(event["name"] == "measure" and event["ph"] == "X" for event in events), "measure isn't on the timeline")
    # Awake and asleep add up to the run, also if it ends in the middle of a sleep.
    def adds_up(folded, report, whole_ns):
        for machine in ("node", "other"):
            asleep = re.search(rf"^{machine}: [\d.]+ ms, of which ([\d.]+) ms ", report, re.MULTILINE)
            awake = sum(int(line.rsplit(" ", 1)[1]) for line in folded.splitlines() if line.startswith(machine + ";"))
            total = awake + round(float(asleep[1]) * 1e6)
            check(abs(total - whole_ns) <= 1, f"{machine}: {total} ns of {whole_ns}\n{report}")
    adds_up(first[0], first[2], 120_000_000)
    check(SCENARIO.count("duration_ms = 120") == 1, SCENARIO)
    tools.run("run", tools.scenario("cut", SCENARIO.replace("duration_ms = 120", "duration_us = 119_300")), *options)
    adds_up(files[0].read_text(), files[2].read_text(), 119_300_000)
    # A window, from the scenario.
    windowed = tools.scenario("window", SCENARIO + '[profile]\nfile = "window.folded"\nfrom_ms = 0\nuntil_ms = 10\n')
    tools.run("run", windowed)
    text = (tools.out / "window.folded").read_text()
    check(text and "measure" not in text, text)


TESTS = {test.__name__: test for test in (gdb, gdb_errors, coverage, execution_trace, pcap, record, state, hooks, profile, arm,
                                          arm_hooks, arm_threads, arm_gdb)}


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

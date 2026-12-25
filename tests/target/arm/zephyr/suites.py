#!/usr/bin/env python3
"""Zephyr's kernel test suites on costar's Cortex-M cores, compared with QEMU.

    suites.py --runner build/tests/target/costar_arm_zephyr_run [--build DIR] [--board B]... [--suite S]...

Builds each suite with Zephyr's own build system for a board QEMU has, runs it on costar and on QEMU, and
compares what every test case reported: its verdict, and how long it took by the guest's clock.  A suite must
succeed on costar whatever QEMU makes of it.  On costar it runs twice, the second time in slices of 1 us, and
must end in the same state.

Needs ZEPHYR_BASE, arm-none-eabi-gcc ($CROSS, a prefix) and west's Python on PATH; qemu-system-arm ($QEMU) is
optional.  ZEPHYR_MODULES lists the modules needed (cmsis_6, and hal_nordic for the micro:bit).  Without
Zephyr or the compiler it exits with status 77: skipped.
"""

import argparse
import concurrent.futures
import os
import pathlib
import re
import shlex
import shutil
import subprocess
import sys

# Zephyr's name for a board: (its name in boards.hpp, QEMU's options).  The virtual time an instruction takes in
# QEMU (2^shift ns) is the nearest there is to the board's clock.
BOARDS = {
    "qemu_cortex_m3": ("lm3s6965evb", "-M lm3s6965evb -icount shift=6,sleep=off"),
    "mps2/an386": ("mps2-an386", "-M mps2-an386 -icount shift=5,sleep=off"),
    "mps2/an521/cpu0": ("mps2-an521", "-M mps2-an521 -icount shift=5,sleep=off"),
    # QEMU's nRF51 timer misbehaves with -icount, as Zephyr's board file says.
    "qemu_cortex_m0": ("microbit", "-M microbit"),
}
M0, M3, M4, M33 = "qemu_cortex_m0", "qemu_cortex_m3", "mps2/an386", "mps2/an521/cpu0"
# Suite: (its directory in tests/kernel, options for CMake, the boards that can run it).  The micro:bit's 16 KB are
# too few for mutex, and need smaller stacks for sched; Zephyr has no memory protection for the lm3s6965evb, leaves
# the AN386's off unless asked, and has no FPU for the AN521.
SUITES = {
    "semaphore": ("semaphore/semaphore", [], [M0, M3, M4, M33]),
    "mutex": ("mutex/mutex_api", [], [M3, M4, M33]),
    "sched": ("sched/schedule_api", [], [M3, M4, M33]),
    "sched-small": ("sched/schedule_api", ["-DCONFIG_ISR_STACK_SIZE=1024"], [M0]),
    "timer": ("timer/timer_api", [], [M0, M3, M4, M33]),
    "fatal": ("fatal/exception", [], [M0, M3, M4, M33]),
    "fatal-fpu": ("fatal/exception", ["-DCONF_FILE=prj_arm_fpu_sharing.conf"], [M4]),
    "fatal-mpu": ("fatal/exception", ["-DCONFIG_ARM_MPU=y"], [M4]),
    "mem_protect": ("mem_protect/mem_protect", [], [M33]),
    "mem_protect-v7m": ("mem_protect/mem_protect", ["-DCONFIG_ARM_MPU=y"], [M4]),
    "fpu_sharing": ("fpu_sharing/generic", ["-DPI_NUM_ITERATIONS=70000"], [M4]),
}
CASE = re.compile(r"^ *(PASS|FAIL|SKIP) - (?:\[[\w.]+\] )?(\w+) in ([\d.]+) seconds", re.M)


def build(board, suite, directory):
    source, options, _ = SUITES[suite]
    out = directory / board.replace("/", "_") / suite
    elf = out / "zephyr" / "zephyr.elf"
    if elf.exists():
        return elf
    environment = dict(os.environ, ZEPHYR_TOOLCHAIN_VARIANT="cross-compile", CROSS_COMPILE=cross())
    log = out.with_suffix(".log")
    log.parent.mkdir(parents=True, exist_ok=True)
    with open(log, "w") as output:
        for command in (
            ["cmake", "-G", "Ninja", "-S", f"{os.environ['ZEPHYR_BASE']}/tests/kernel/{source}", "-B", str(out),
             f"-DBOARD={board}", f"-DUSER_CACHE_DIR={directory}/cache", *options],
            ["ninja", "-j3", "-C", str(out), "zephyr/zephyr.elf"],
        ):
            if subprocess.run(command, env=environment, stdout=output, stderr=output).returncode != 0:
                raise RuntimeError(f"{board} {suite}: doesn't build, see {log}")
    return elf


def cross():
    prefix = os.environ.get("CROSS", "arm-none-eabi-")
    found = shutil.which(prefix + "gcc")
    return found[: -len("gcc")] if found else None


def cases(text):
    return {name: (verdict, float(seconds)) for verdict, name, seconds in CASE.findall(text)}


def on_costar(runner, machine, elf, limit, slice_ns=0):
    ran = subprocess.run([runner, machine, elf, str(limit * 1000), str(slice_ns)], capture_output=True, text=True,
                         errors="replace")
    return ran.returncode, ran.stdout, ran.stderr


def on_qemu(options, elf, limit):
    qemu = shlex.split(os.environ.get("QEMU", "qemu-system-arm"))
    if not shutil.which(qemu[0]):
        return None
    command = [*qemu, *shlex.split(options), "-display", "none", "-monitor", "none", "-serial", "stdio", "-kernel", elf]
    process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               start_new_session=True)
    # It never ends by itself: watch for the verdict.
    timer = concurrent.futures.ThreadPoolExecutor(1)
    text = ""

    def read():
        nonlocal text
        for line in process.stdout:
            text += line.decode(errors="replace")
            if "PROJECT EXECUTION" in text:
                return

    try:
        timer.submit(read).result(limit)
    except concurrent.futures.TimeoutError:
        pass
    os.killpg(process.pid, 15)
    process.wait()
    timer.shutdown()
    return text


def check(board, suite, arguments):
    """The lines to print about a suite, and whether it is fine."""
    machine, options = BOARDS[board]
    elf = str(build(board, suite, arguments.build))
    status, text, message = on_costar(arguments.runner, machine, elf, arguments.limit)
    sliced = on_costar(arguments.runner, machine, elf, arguments.limit, 1000)
    here = cases(text)
    good = status == 0
    lines = [f"{board} {suite}: {len(here)} cases, {message.strip()}"]
    if (status, text, message) != sliced:
        good = False
        lines.append(f"  in slices of 1 us: {sliced[2].strip()}")
    if not good:
        lines.append(text[-3000:])
    there_text = on_qemu(options, elf, arguments.limit)
    if there_text is None:
        return [*lines, "  no QEMU to compare with"], good
    there = cases(there_text)
    differing = [n for n in sorted(here.keys() | there.keys()) if here.get(n, "-")[0] != there.get(n, "-")[0]]
    for name in differing:
        lines.append(f"  {name}: {here.get(name, 'nothing')} here, {there.get(name, 'nothing')} on QEMU")
    for name in sorted(here.keys() & there.keys()):
        ours, theirs = here[name][1], there[name][1]
        if abs(ours - theirs) > max(arguments.seconds, arguments.fraction * theirs):
            lines.append(f"  {name}: {ours:.3f} s here, {theirs:.3f} s on QEMU")
    lines.append(f"  all cases: {sum(t for _, t in here.values()):.3f} s here, "
                 f"{sum(t for _, t in there.values()):.3f} s on QEMU")
    # QEMU's own failures don't count: without -icount its time is the host's, and some cases need a quiet one.
    worse = [n for n in differing if there.get(n, ("", 0))[0] == "PASS"]
    for where, found in (("here", here), ("on QEMU", there)):
        if not any(verdict == "PASS" for verdict, _ in found.values()):
            good = False
            lines.append(f"  no case passed {where}: nothing was compared")
    return lines, good and not worse


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--runner", required=True)
    parser.add_argument("--build", type=pathlib.Path, default=pathlib.Path("zephyr-arm"))
    parser.add_argument("--board", action="append", choices=BOARDS)
    parser.add_argument("--suite", action="append", choices=SUITES)
    parser.add_argument("--limit", type=int, default=120, help="seconds a suite may take, guest's here, ours on QEMU")
    parser.add_argument("--seconds", type=float, default=0.02, help="differences in time below this aren't shown")
    parser.add_argument("--fraction", type=float, default=0.1, help="nor below this part of QEMU's")
    parser.add_argument("--jobs", type=int, default=2)
    arguments = parser.parse_args()
    if "ZEPHYR_BASE" not in os.environ or cross() is None:
        print("skipped: needs ZEPHYR_BASE and arm-none-eabi-gcc")
        return 77
    work = [(b, s) for b in arguments.board or BOARDS for s in arguments.suite or SUITES if b in SUITES[s][2]]
    fine = True
    with concurrent.futures.ThreadPoolExecutor(arguments.jobs) as pool:
        for future in [pool.submit(check, board, suite, arguments) for board, suite in work]:
            try:
                lines, good = future.result()
            except RuntimeError as error:
                lines, good = [str(error)], False
            print("\n".join(lines), flush=True)
            fine &= good
    return 0 if fine else 1


if __name__ == "__main__":
    sys.exit(main())

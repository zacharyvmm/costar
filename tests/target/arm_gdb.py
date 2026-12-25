#!/usr/bin/env python3
"""Debugs FreeRTOS on costar's Cortex-M4 with a real GDB.

  arm_gdb.py --run COSTAR_RUN_ELF --gdb arm-none-eabi-gdb --elf FREERTOS_ELF

Exits with 77 (skipped) without a GDB for Arm or the firmware, 1 if a check fails.
"""
import argparse
import pathlib
import re
import shutil
import subprocess
import sys

from riscv_gdb import expect

# Every line shown as "NAME: VALUE" is checked below.
COMMANDS = r"""
set pagination off
set confirm off
set width 0
target remote :PORT
printf "reset: %d %d\n", $pc == ((unsigned)&reset & ~1), $xpsr >> 24 & 1
tbreak main_task
continue
printf "task: %s %d\n", (char *)pxCurrentTCB->pcTaskName, ($control >> 1) & 1
printf "stacks: %d %d\n", $sp == $psp, $msp > $psp
watch received
continue
continue
printf "written: %d\n", received
set $written_pc = $pc
set $written_sp = $sp
monitor time
stepi
stepi
stepi
printf "stepped: %d\n", $pc != $written_pc
reverse-stepi 3
printf "back: %d %d\n", $pc == $written_pc, $sp == $written_sp
monitor time
reverse-continue
printf "before: %d\n", received
continue
printf "again: %d %d\n", received, $pc == $written_pc
monitor time
delete
tbreak interrupt
continue
printf "handler: %d %d\n", $xpsr & 0x1ff, interrupts
backtrace
printf "float: %d\n", $s0 == $s0 && sizeof($d0) == 8
finish
printf "interrupted: %d\n", interrupts
tbreak producer
reverse-continue
printf "earlier: %d %s\n", received, (char *)pxCurrentTCB->pcTaskName
monitor run-until 100ms
maintenance flush register-cache
break finish
continue
printf "end: %d %d\n", received >= 990, xTickCount
backtrace
delete
set var timer_calls = 77
printf "set: %d\n", timer_calls
set $r7 = 0x1234567
printf "register: %x\n", $r7
set $s5 = 1.5
printf "single: %.2f\n", $s5
continue
"""


def check(gdb_output, firmware_output, alone):
    problems = []
    for name, wanted in (("reset", "1 1"), ("task", "main 1"), ("stacks", "1 1"), ("written", "2"), ("stepped", "1"),
                         ("back", "1 1"), ("before", "1"), ("again", "2 1"), ("handler", "36 0"), ("float", "1"),
                         ("interrupted", "1"), ("earlier", "0 send"), ("end", "1 1000"), ("set", "77"), ("register", "1234567"),
                         ("single", "1.50")):
        expect(problems, gdb_output, name, wanted)
    times = re.findall(r"^(\d+) ns, cycle \d+$", gdb_output, re.MULTILINE)
    if len(times) != 4 or len(set(times[:3])) != 1 or times[3] != "100000000":
        problems.append(f"virtual times {times}")
    if "exited normally" not in gdb_output:
        problems.append("the firmware didn't exit under GDB")
    if "<signal handler called>" not in gdb_output:
        problems.append("no backtrace through the interrupt")
    if not re.search(r"^#1 .*\bmain_task \(", gdb_output, re.MULTILINE):
        problems.append("no backtrace through main_task()")
    if firmware_output != alone or "delayed until" not in alone:
        problems.append(f"the firmware's output changed: {firmware_output!r}, alone {alone!r}")
    return problems


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--run", required=True)
    parser.add_argument("--gdb", required=True)
    parser.add_argument("--elf", type=pathlib.Path, required=True)
    args = parser.parse_args()
    if shutil.which(args.gdb) is None or not args.elf.exists():
        print("skipped: needs a GDB for Arm and the FreeRTOS firmware")
        return 77
    command = [args.run, "--board", "cortex-m4", "--hz", "25000000", str(args.elf)]
    alone = subprocess.run(command, capture_output=True, text=True, timeout=60).stdout
    server = subprocess.Popen([*command, "--gdb", "0"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        port = re.search(r":(\d+)", server.stderr.readline())[1]
        options = [word for line in COMMANDS.replace("PORT", port).strip().splitlines() for word in ("-ex", line)]
        gdb = subprocess.run([args.gdb, "-nx", "-batch", *options, str(args.elf)], capture_output=True, text=True, timeout=120,
                             stdin=subprocess.DEVNULL)
        firmware_output = server.communicate(timeout=20)[0]
    finally:
        server.kill()
    problems = check(gdb.stdout + gdb.stderr, firmware_output, alone)
    if problems:
        print(gdb.stdout, gdb.stderr, *problems, sep="\n")
        return 1
    print("GDB: breakpoints, watchpoints, stepping, going backwards and virtual time all as expected")
    return 0


if __name__ == "__main__":
    sys.exit(main())

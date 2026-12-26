#!/usr/bin/env python3
"""Debugs the FreeRTOS firmware on costar with a real GDB.

  riscv_gdb.py --run COSTAR_RUN_ELF --gdb riscv-none-elf-gdb --elf FREERTOS_ELF

Exits with 77 (skipped) without a GDB for RISC-V or the firmware, 1 if a check fails.
"""
import argparse
import pathlib
import re
import shutil
import subprocess
import sys

# Every line shown as "NAME: VALUE" is checked below.
COMMANDS = r"""
set pagination off
set confirm off
set width 0
target remote :PORT
printf "xlen: %d\n", 8 * sizeof($sp)
break main
continue
printf "start: %d %d\n", $pc - (unsigned)&main < 32, shared
delete
break squarer
continue
delete
printf "task: %s\n", (char *)pxCurrentTCB->pcTaskName
watch shared
continue
continue
printf "written: %d\n", shared
set $written_pc = $pc
set $written_cycle = $mcycle
monitor time
stepi
stepi
stepi
printf "stepped: %d\n", $mcycle - $written_cycle
reverse-stepi 3
printf "back: %d %d\n", $pc == $written_pc, $mcycle == $written_cycle
monitor time
reverse-continue
printf "before: %d\n", shared
continue
printf "again: %d %d %d\n", shared, $pc == $written_pc, $mcycle == $written_cycle
monitor time
delete
tbreak collector
reverse-continue
printf "earlier: %d %s\n", shared, (char *)pxCurrentTCB->pcTaskName
monitor run-until 100ms
maintenance flush register-cache
break finish
continue
printf "end: %d %d\n", shared, status
backtrace
delete
set var timer_calls = 77
printf "set: %d\n", timer_calls
set $t6 = 0x1234567
printf "register: %x\n", $t6
continue
"""


def expect(problems, output, name, wanted):
    found = re.findall(rf"^{name}: (.*)$", output, re.MULTILINE)
    if found != [wanted]:
        problems.append(f"{name}: {found}, not {wanted!r}")


def check(gdb_output, firmware_output, alone):
    problems = []
    for name, wanted in (("xlen", "32"), ("start", "1 0"), ("task", "square"), ("written", "2"), ("stepped", "3"), ("back", "1 1"),
                         ("before", "1"), ("again", "2 1 1"), ("earlier", "0 collect"), ("end", "1000 0"), ("set", "77"),
                         ("register", "1234567")):
        expect(problems, gdb_output, name, wanted)
    times = re.findall(r"^(\d+) ns, cycle \d+$", gdb_output, re.MULTILINE)
    if len(times) != 4 or len(set(times[:3])) != 1 or times[3] != "100000000":
        problems.append(f"virtual times {times}")
    if "exited normally" not in gdb_output:
        problems.append("the firmware didn't exit under GDB")
    if not re.search(r"^#1 .*\bchecker \(", gdb_output, re.MULTILINE):
        problems.append("no backtrace through checker()")
    if firmware_output != alone:
        problems.append(f"the firmware's output changed: {firmware_output!r}, alone {alone!r}")
    return problems


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--run", required=True)
    parser.add_argument("--gdb", required=True)
    parser.add_argument("--elf", type=pathlib.Path, required=True)
    args = parser.parse_args()
    if shutil.which(args.gdb) is None or not args.elf.exists():
        print("skipped: needs a GDB for RISC-V and the FreeRTOS firmware")
        return 77
    alone = subprocess.run([args.run, "--board", "qemu-virt", str(args.elf)], capture_output=True, text=True, timeout=60).stdout
    server = subprocess.Popen([args.run, "--board", "qemu-virt", "--gdb", "0", str(args.elf)], stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, text=True)
    try:
        port = re.search(r":(\d+)", server.stderr.readline())[1]
        options = [word for line in COMMANDS.replace("PORT", port).strip().splitlines() for word in ("-ex", line)]
        gdb = subprocess.run([args.gdb, "-nx", "-batch", *options, str(args.elf)], capture_output=True, text=True, timeout=60,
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

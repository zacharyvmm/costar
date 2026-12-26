#!/usr/bin/env python3
"""Checks the coverage report and the trace of FreeRTOS on costar's Cortex-M4.

  arm_coverage.py --run COSTAR_RUN_ELF --addr2line arm-none-eabi-addr2line --out DIR --elf FREERTOS_ELF

Every address in the trace must have the source line that binutils finds, and
the report the counts that follow from the firmware's source.  Exits with 77
(skipped) without addr2line or the firmware, 1 if something is wrong.
"""
import argparse
import pathlib
import shutil
import subprocess
import sys

from riscv_coverage import counts_of, wrong_lines


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--run", required=True)
    parser.add_argument("--addr2line", required=True)
    parser.add_argument("--out", type=pathlib.Path, required=True)
    parser.add_argument("--elf", type=pathlib.Path, required=True)
    args = parser.parse_args()
    if shutil.which(args.addr2line) is None or not args.elf.exists():
        print("skipped: needs addr2line for Arm and the FreeRTOS firmware")
        return 77
    args.out.mkdir(parents=True, exist_ok=True)
    report, trace = args.out / "coverage.info", args.out / "trace.txt"
    command = [args.run, "--board", "cortex-m4", "--hz", "25000000", str(args.elf)]
    alone = subprocess.run(command, capture_output=True, text=True, timeout=60)
    watched = subprocess.run([*command, "--coverage", str(report)], capture_output=True, text=True, timeout=120)
    subprocess.run([*command, "--trace", str(trace), "--for-ms", "15"], capture_output=True, timeout=120, check=False)
    problems = []
    if (watched.returncode, watched.stdout) != (alone.returncode, alone.stdout) or alone.returncode != 0:
        problems.append(f"watching changed the run: {watched.stdout} {watched.stderr}")

    checked, wrong = wrong_lines(args.addr2line, args.elf, trace)
    problems += wrong[:10]
    if checked < 100:
        problems.append(f"only {checked} addresses in the trace")
    source = pathlib.Path(__file__).resolve().parent / "arm/freertos/main.c"
    lines, functions = counts_of(report, source)
    numbered = list(enumerate(source.read_text().splitlines(), 1))
    for text, wanted in (("xTaskDelayUntil(&wake, 250);", 4), ("inherited = uxTaskPriorityGet(NULL);", 1),
                         ('field("failed", (uint32_t)line);', 0)):
        [number] = [number for number, line in numbered if text in line]
        if lines.get(number) != wanted:
            problems.append(f"line {number} ({text}): {lines.get(number)}, not {wanted}")
    # A tick each millisecond, a timer each ten, and an item in sixteen interrupts.
    for name, wanted in (("reset", 1), ("failed", 0), ("main_task", 1), ("float_task", 3), ("timer_call", 100), ("interrupt", 62)):
        if functions.get(name) != wanted:
            problems.append(f"{name}(): {functions.get(name)}, not {wanted}")
    trace.unlink()
    if problems:
        print(*problems, sep="\n")
        return 1
    print(f"the source lines of {checked} addresses and the counts are right")
    return 0


if __name__ == "__main__":
    sys.exit(main())

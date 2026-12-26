#!/usr/bin/env python3
"""Checks the coverage report and the trace of firmware that a compiler built.

  riscv_coverage.py --run COSTAR_RUN_ELF --addr2line riscv-none-elf-addr2line --out DIR --elf FREERTOS_ELF

Every address in the trace must have the source line that binutils finds, and
the report the counts that follow from the FreeRTOS firmware's source.  Exits
with 77 (skipped) without addr2line or the firmware, 1 if something is wrong.
"""
import argparse
import os
import pathlib
import re
import shutil
import subprocess
import sys


def wrong_lines(addr2line, elf, trace):
    """Addresses whose source line isn't what binutils says."""
    ours = {}
    with trace.open() as lines:  # too long to read at once
        for line in lines:
            if match := re.match(r"\d+ ([0-9a-f]+)-\S+(?: \S+\+0x\S+)? (\S+:\d+)(?: x\d+)?$", line):
                ours[match[1]] = match[2]
    asked = sorted(ours)
    answers = subprocess.run([addr2line, "-e", str(elf)], input="\n".join(asked), capture_output=True, text=True, check=True)
    problems = []
    for address, answer in zip(asked, answers.stdout.splitlines(), strict=True):
        file, _, line = answer.split(" ")[0].rpartition(":")
        theirs = f"{os.path.normpath(file)}:{line}"
        if ours[address] != theirs:
            problems.append(f"{address}: {ours[address]}, not {theirs}")
    return len(asked), problems


def counts_of(report, source):
    """The report's line and function counts of one file."""
    for record in report.read_text().split("end_of_record\n"):
        if f"SF:{source}\n" in record:
            lines = {int(line): int(count) for line, count in re.findall(r"^DA:(\d+),(\d+)$", record, re.MULTILINE)}
            functions = {name: int(count) for count, name in re.findall(r"^FNDA:(\d+),(.+)$", record, re.MULTILINE)}
            return lines, functions
    raise RuntimeError(f"no {source} in the report")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--run", required=True)
    parser.add_argument("--addr2line", required=True)
    parser.add_argument("--out", type=pathlib.Path, required=True)
    parser.add_argument("--elf", type=pathlib.Path, required=True)
    args = parser.parse_args()
    if shutil.which(args.addr2line) is None or not args.elf.exists():
        print("skipped: needs addr2line for RISC-V and the FreeRTOS firmware")
        return 77
    args.out.mkdir(parents=True, exist_ok=True)
    report, trace = args.out / "coverage.info", args.out / "trace.txt"
    command = [args.run, "--board", "qemu-virt", str(args.elf)]
    alone = subprocess.run(command, capture_output=True, text=True, timeout=60)
    watched = subprocess.run([*command, "--coverage", str(report)], capture_output=True, text=True, timeout=120)
    # Each iteration of a longer loop is written: a trace of the whole run would take gigabytes.
    subprocess.run([*command, "--trace", str(trace), "--for-ms", "15"], capture_output=True, timeout=120, check=False)
    problems = []
    if (watched.returncode, watched.stdout) != (alone.returncode, alone.stdout):
        problems.append(f"watching changed the run: {watched.stdout} {watched.stderr}")

    checked, wrong = wrong_lines(args.addr2line, args.elf, trace)
    problems += wrong[:10]
    source = pathlib.Path(__file__).resolve().parent / "firmware/riscv_freertos/main.c"
    lines, functions = counts_of(report, source)
    numbered = list(enumerate(source.read_text().splitlines(), 1))
    for text, wanted in (("value *= value;", 20), ("xSemaphoreGive(mutex);", 1000), ("shared = before + 1;", 1000), ("vTaskDelay(100);", 1),
                         ('print("FAILED ")', 0)):
        [number] = [number for number, line in numbered if text in line]
        if lines.get(number) != wanted:
            problems.append(f"line {number} ({text}): {lines.get(number)}, not {wanted}")
    for name, wanted in (("main", 1), ("failed", 0), ("producer", 1), ("adder", 2)):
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

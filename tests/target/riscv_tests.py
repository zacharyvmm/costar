#!/usr/bin/env python3
"""Runs riscv-software-src/riscv-tests on costar's RISC-V core.

  riscv_tests.py --run COSTAR_RUN_ELF --suite CHECKOUT --cc riscv-none-elf-gcc --out DIR [NAME ...]

Builds every RV32 test of the extensions the core has, for the physical
environment, and runs it.  Exits with 77 (skipped) without the suite or a
compiler, 1 if a test fails.
"""
import argparse
import concurrent.futures
import os
import pathlib
import shutil
import subprocess
import sys

# Suite directory -> the ISA to assemble for.
SUITES = {
    "rv32ui": "rv32g", "rv32um": "rv32g", "rv32ua": "rv32g", "rv32uf": "rv32g", "rv32ud": "rv32g", "rv32uc": "rv32g",
    "rv32mi": "rv32g", "rv32uzba": "rv32g_zba", "rv32uzbb": "rv32g_zbb", "rv32uzbc": "rv32g_zbc", "rv32uzbs": "rv32g_zbs",
    "rv32uzbkb": "rv32g_zbkb", "rv32uzicond": "rv32g_zicond", "rv32uzcb": "rv32g_zcb_zbb",
}
CORE = "rv32imafdc_zba_zbb_zbc_zbs_zbkb_zcb_zicond"
# Tests of what the core doesn't have.
SKIP = {"rv32ud/move": "uses Zilsd"}


def build_and_run(args, suite, source):
    name = f"{suite}/{source.stem}"
    elf = args.out / f"{suite}-{source.stem}"
    env = args.suite / "env"
    build = [args.cc, f"-march={SUITES[suite]}", "-mabi=ilp32", "-static", "-mcmodel=medany", "-fvisibility=hidden",
             "-nostdlib", "-nostartfiles", f"-I{env / 'p'}", f"-I{args.suite / 'isa/macros/scalar'}",
             f"-T{env / 'p/link.ld'}", str(source), "-o", str(elf)]
    built = subprocess.run(build, capture_output=True, text=True)
    if built.returncode != 0:
        return name, "doesn't build: " + built.stderr.strip()[-400:]
    misaligned = "false" if source.stem.startswith("ma_addr") else "true"
    ran = subprocess.run([args.run, "--board", "bare", "--isa", CORE, "--param", f"misaligned={misaligned}",
                          "--param", "semihosting=false", "--for-ms", "100", *args.option, str(elf)],
                         capture_output=True, text=True, timeout=60)
    return name, "" if ran.returncode == 0 else f"status {ran.returncode} (the number of the failing test) {ran.stderr.strip()}"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--run", required=True)
    parser.add_argument("--suite", type=pathlib.Path, required=True)
    parser.add_argument("--cc", required=True)
    parser.add_argument("--out", type=pathlib.Path, required=True)
    parser.add_argument("--option", action="append", default=[], help="passed on to costar_run_elf")
    parser.add_argument("names", nargs="*")
    args = parser.parse_args()
    if not (args.suite / "isa").is_dir() or shutil.which(args.cc) is None:
        print("skipped: needs a riscv-tests checkout with its env submodule, and a RISC-V compiler")
        return 77
    args.out.mkdir(parents=True, exist_ok=True)
    tests = [(suite, source) for suite in SUITES for source in sorted((args.suite / "isa" / suite).glob("*.S"))
             if f"{suite}/{source.stem}" not in SKIP
             and (not args.names or f"{suite}/{source.stem}" in args.names or suite in args.names)]
    with concurrent.futures.ThreadPoolExecutor(min(3, os.cpu_count() or 1)) as pool:
        results = list(pool.map(lambda test: build_and_run(args, *test), tests))
    failures = [(name, why) for name, why in results if why]
    for name, why in failures:
        print(f"FAIL {name}: {why}")
    print(f"{len(results) - len(failures)} of {len(results)} passed")
    return 1 if failures or not results else 0


if __name__ == "__main__":
    sys.exit(main())

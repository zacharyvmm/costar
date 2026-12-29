"""Build MCUboot and three signed applications for an nRF52840 board, unmodified,
and run them on costar: one update that is swapped in and taken back, and one that
confirms itself and stays.

    run_mcuboot.py ZEPHYR COSTAR WORK [options]

ZEPHYR is a Zephyr tree whose west modules are installed, or named with --module;
the compiler is the one ZEPHYR_TOOLCHAIN_VARIANT names.  This Python must have
what MCUboot's imgtool.py needs.  COSTAR is the costar command, and WORK a
directory for the builds and traces.  --only build and --only run do one half.

Each run is done interpreted and translated, and both must leave the same trace.
Exit status: 0 if every run passed, 77 without a compiler.
"""
import argparse
import os
import pathlib
import re
import shlex
import shutil
import subprocess
import sys

HERE = pathlib.Path(__file__).resolve().parent
SLOT_SIZE = "0x76000"  # of Zephyr's nrf52840dk

# The update, and what the console says, in this order.
RUNS = {
    "reverted": ("app2.pad.bin", ["Swap type: test", "Image version: v2.0.0", "application 2, on trial", "resetting",
                                  "Swap type: revert", "Image version: v1.0.0", "application 1, "]),
    "confirmed": ("app3.pad.bin", ["Swap type: test", "Image version: v3.0.0", "application 3, on trial", "confirming: 0",
                                   "resetting", "Swap type: none", "Image version: v3.0.0", "application 3, confirmed"]),
}


def checked(command, log, **options):
    with open(log, "w") as file:
        if subprocess.run(list(map(str, command)), stdout=file, stderr=file, **options).returncode != 0:
            sys.exit(f"{pathlib.Path(log).stem} failed, see {log}")


def build(args, mcuboot):
    modules = [f"-DZEPHYR_MODULES={';'.join(map(str, args.module))}"] if args.module else []
    environment = dict(os.environ, ZEPHYR_BASE=str(args.zephyr))
    # Swapped with a move, an update waits at the very start of its slot, where swap.toml puts it.
    options = ["-DCONFIG_BOOT_SIGNATURE_TYPE_ECDSA_P256=y", "-DCONFIG_BOOT_SWAP_USING_MOVE=y"]
    builds = {"mcuboot": (mcuboot / "boot/zephyr", options)}
    builds |= {f"app{n}": (HERE / "app", [f"-DAPP={n}"]) for n in (1, 2, 3)}
    for name, (source, options) in builds.items():
        tree = args.work / name
        checked(["cmake", "-GNinja", "-S", source, "-B", tree, "-DBOARD=nrf52840dk/nrf52840", *modules, *options],
                args.work / f"{name}-configure.log", env=environment)
        checked([*shlex.split(args.wrapper), "ninja", f"-j{args.threads}", "-C", tree], args.work / f"{name}-build.log",
                env=environment)
        shutil.copy(tree / "zephyr/zephyr.elf", args.work / f"{name}.elf")
    shutil.copy(args.work / "mcuboot/zephyr/zephyr.hex", args.work / "mcuboot.hex")
    for n in (1, 2, 3):
        for kind, options in (("signed", []), ("pad", ["--pad"])):  # padded: as an update that waits to be tried
            checked([sys.executable, mcuboot / "scripts/imgtool.py", "sign", "--key", mcuboot / "root-ec-p256.pem",
                     "--header-size", "0x200", "--align", "4", "--slot-size", SLOT_SIZE, "--version", f"{n}.0.0", *options,
                     args.work / f"app{n}/zephyr/zephyr.bin", args.work / f"app{n}.{kind}.bin"], args.work / f"sign{n}.log")


def run(name, args):
    update, expected = RUNS[name]
    traces = []
    for mode in ("off", "wait"):
        trace = args.work / f"{name}-{mode}.trace"
        command = [args.costar, "run", HERE / "swap.toml", "--images", args.work, "--trace", trace,
                   "--set", f"machine.board.images.3.file={update}", "--set", f"machine.board.translate={mode}"]
        done = subprocess.run(list(map(str, command)), capture_output=True, text=True, stdin=subprocess.DEVNULL,
                              timeout=args.timeout)
        if done.returncode != 0:
            return f"exit {done.returncode}: {done.stderr.strip()}"
        traces.append(trace.read_text())
    sent = "".join(re.findall(r"^\s*\d+ m0 tx uart0 ([0-9a-f]+)$", traces[0], re.M))
    console = re.sub(r"\x1b\[[0-9;]*m", "", bytes.fromhex(sent).decode(errors="replace"))
    (args.work / f"{name}.log").write_text(console)
    if traces[0] != traces[1]:
        return "the traces of interpreted and translated code differ"
    at = 0
    for words in expected:
        found = console.find(words, at)
        if found < 0:
            return f"never said {words!r}"
        at = found + len(words)
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("zephyr", type=pathlib.Path)
    parser.add_argument("costar", type=pathlib.Path)
    parser.add_argument("work", type=pathlib.Path)
    parser.add_argument("--mcuboot", type=pathlib.Path, help="its tree, if not bootloader/mcuboot next to ZEPHYR")
    parser.add_argument("--module", type=lambda path: pathlib.Path(path).resolve(), action="append", default=[],
                        help="a Zephyr module, if west has not installed them")
    parser.add_argument("--only", choices=["build", "run"])
    parser.add_argument("--threads", type=int, default=2, help="ninja's -j")
    parser.add_argument("--timeout", type=int, default=300, help="seconds a run may take")
    parser.add_argument("--wrapper", default="", help="a command to run compilers under")
    args = parser.parse_args()
    args.zephyr, args.costar, args.work = args.zephyr.resolve(), args.costar.resolve(), args.work.resolve()
    args.work.mkdir(parents=True, exist_ok=True)
    if args.only != "run":
        if not (shutil.which("arm-none-eabi-gcc") or "ZEPHYR_TOOLCHAIN_VARIANT" in os.environ):
            print("skipped: no arm-none-eabi-gcc")
            return 77
        build(args, (args.mcuboot or args.zephyr.parent / "bootloader/mcuboot").resolve())
    failed = 0
    if args.only != "build":
        for name in RUNS:
            problem = run(name, args)
            print(f"{name:12} {'pass, translated alike' if problem is None else 'FAIL: ' + problem}", flush=True)
            failed += problem is not None
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())

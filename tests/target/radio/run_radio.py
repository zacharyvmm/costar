"""Build other people's radio firmware for nRF52840 boards, unmodified, and run
it in worlds of several boards that share the air.

    run_radio.py ZEPHYR COSTAR WORK [NAME...] [options]

ZEPHYR is a Zephyr tree whose west modules are installed; the compiler for the
boards is the one ZEPHYR_TOOLCHAIN_VARIANT names.  COSTAR is the costar command.
WORK is a directory for the builds and traces.  NAME is part of a run's name in
radio.toml.  --only build and --only run do one half of the work.

An image with a `recipe` is not built here: tests/target/os/run_systems.py makes
it, and WORK must have it.  A run without one of those is skipped.

Each run is done --times times, and all of them must leave the same trace.
Prints one line per run.  Exit status: 0 if every run passed, 77 without a
compiler.
"""
import argparse
import concurrent.futures
import hashlib
import os
import pathlib
import re
import shlex
import shutil
import subprocess
import sys
import tomllib

HERE = pathlib.Path(__file__).resolve().parent
MODULE = HERE.parents[2] / "ports/zephyr/module"


class Failed(Exception):
    pass


def build(name, image, args):
    work = args.work / name
    work.mkdir(parents=True, exist_ok=True)
    options = [f"-DBOARD={image['board']}", *(f"-D{setting}" for setting in image.get("config", [])), *args.cmake]
    for_the_host = image["board"].startswith("native_sim")
    if for_the_host:
        options += [f"-DZEPHYR_EXTRA_MODULES={MODULE}", f"-DCOSTAR_EXECUTABLE={args.costar}"]
    if "config_file" in image:
        options.append(f"-DEXTRA_CONF_FILE={image['config_file']}")
    if "overlay" in image:
        (work / "costar.overlay").write_text(image["overlay"])
        options.append(f"-DEXTRA_DTC_OVERLAY_FILE={work / 'costar.overlay'}")
    environment = dict(os.environ, ZEPHYR_BASE=str(args.zephyr))
    if for_the_host:
        environment["ZEPHYR_TOOLCHAIN_VARIANT"] = "host"
    configure = ["cmake", "-GNinja", "-S", args.zephyr / image["app"], "-B", work / "build", *options]
    compile_ = [*shlex.split(args.wrapper), "ninja", f"-j{args.threads}", "-C", work / "build"]
    for step, command in (("configure", configure), ("build", compile_)):
        log = work / f"{step}.log"
        with open(log, "w") as file:
            if subprocess.run(command, stdout=file, stderr=file, env=environment).returncode != 0:
                raise Failed(f"{name}: {step} failed, see {log}")
    result = "zephyr.so" if for_the_host else "zephyr.elf"
    shutil.copy(work / "build/zephyr" / result, args.work / f"{name}{pathlib.Path(result).suffix}")


def images_of(run):
    scenario = tomllib.loads((HERE / run["scenario"]).read_text())
    return {pathlib.Path(machine["image"]).stem for machine in scenario["machine"]}, [m["name"] for m in scenario["machine"]]


def consoles(trace, names):
    """What each channel sent, by "machine.device", from a costar trace."""
    said = {}
    for line in trace.splitlines():
        found = re.match(r"\s*\d+ m(\d+) tx (\S+) ([0-9a-f ]+)$", line)
        if found:
            machine, device, data = found.groups()
            said.setdefault(f"{names[int(machine)]}.{device}", bytearray()).extend(bytes.fromhex(data))
    return {name: re.sub(r"\x1b\[[0-9;]*[A-Za-z]", "", data.decode(errors="replace")) for name, data in said.items()}


def one_run(run, number, args):
    trace = args.work / f"{re.sub(r'[^a-z0-9]+', '-', run['name'])}.{number}.trace"
    changes = [option for change in run.get("set", []) for option in ("--set", change)]
    command = [args.costar, "run", HERE / run["scenario"], "--images", args.work, "--trace", trace, *changes]
    done = subprocess.run(command, capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=args.timeout)
    if done.returncode != 0:
        raise Failed(f"exit {done.returncode}: {(done.stderr or done.stdout).strip().splitlines()[-1:]}")
    return trace


def check(run, args):
    _, names = images_of(run)
    traces = [one_run(run, number, args) for number in range(args.times)]
    digests = {hashlib.sha256(trace.read_bytes()).hexdigest() for trace in traces}
    if len(digests) != 1:
        raise Failed(f"the traces of {args.times} runs differ")
    text = traces[0].read_text()
    for trace in traces[1:]:
        trace.unlink()
    said = consoles(text, names)
    for name, console in said.items():
        (args.work / f"{traces[0].stem}.{name}.log").write_text(console)
    for name, expected in run["says"].items():
        at = 0
        for words in expected:
            found = said.get(name, "").find(words, at)
            if found < 0:
                raise Failed(f"{name} never said {words!r}")
            at = found + len(words)
    unsupported = re.search(r"^.* unsupported .*$", text, re.M)
    if unsupported:
        raise Failed(unsupported.group(0))
    packets = len(re.findall(r"^\s*\d+ m\d+ tx radio 01", text, re.M))
    return f"pass, {args.times} runs alike, {packets} packets"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("zephyr", type=pathlib.Path)
    parser.add_argument("costar", type=pathlib.Path)
    parser.add_argument("work", type=pathlib.Path)
    parser.add_argument("names", nargs="*")
    parser.add_argument("--only", choices=["build", "run"])
    parser.add_argument("--times", type=int, default=5)
    parser.add_argument("--jobs", type=int, default=1, help="scenarios at a time")
    parser.add_argument("--threads", type=int, default=2, help="ninja's -j")
    parser.add_argument("--timeout", type=int, default=300, help="seconds a run may take")
    parser.add_argument("--cmake", action="append", default=[], help="an option for Zephyr's configuration")
    parser.add_argument("--wrapper", default="", help="a command to run compilers under")
    args = parser.parse_args()
    args.zephyr, args.costar, args.work = args.zephyr.resolve(), args.costar.resolve(), args.work.resolve()

    description = tomllib.loads((HERE / "radio.toml").read_text())
    runs = [run for run in description["run"] if not args.names or any(name in run["name"] for name in args.names)]
    if args.only != "run":
        if not (shutil.which("arm-none-eabi-gcc") or "ZEPHYR_TOOLCHAIN_VARIANT" in os.environ):
            print("skipped: no arm-none-eabi-gcc")
            return 77
        needed = set().union(*(images_of(run)[0] for run in runs))
        for name in sorted(name for name in needed if "recipe" not in description["image"][name]):
            try:
                build(name, description["image"][name], args)
            except Failed as problem:
                print(problem, flush=True)
                return 1
    if args.only == "build":
        return 0

    def result(run):
        missing = [name for name in images_of(run)[0]
                   if "recipe" in description["image"][name] and not (args.work / f"{name}.elf").exists()]
        if missing:
            return True, f"skipped: no {missing[0]}.elf"
        try:
            return True, check(run, args)
        except (Failed, subprocess.TimeoutExpired) as problem:
            return False, str(problem)

    failed = 0
    with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        for run, (passed, text) in zip(runs, pool.map(result, runs)):
            failed += not passed
            print(f"{run['name']:32} {text}", flush=True)
    return 1 if failed or not runs else 0


if __name__ == "__main__":
    sys.exit(main())

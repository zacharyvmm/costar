"""Build other people's operating systems for STM32F4 and nRF52840 boards from
their own sources, unmodified, and run them on costar.

    run_systems.py RUN_BOARD WORK [NAME...] [options]

RUN_BOARD is the built costar_run_board.  WORK is a directory for the sources,
which are fetched at the commits systems.toml names, and the images.  NAME is
part of a system's name.  --only fetch, build or run does one part of the work.

The compiler is arm-none-eabi-gcc.  A system that needs more tools says so in
systems.toml, and is left out if they are missing.

Each image runs --runs times, and all runs must print the same at the same
instruction.  Prints one line per system; consoles are in WORK/<name>.log.  Exit
status: 0 if every system passed, 77 if there was nothing to do.
"""
import argparse
import os
import pathlib
import re
import shutil
import subprocess
import sys
import tomllib

HERE = pathlib.Path(__file__).resolve().parent
BOARDS = HERE.parents[2] / "boards"


class Failed(Exception):
    pass


def git(*arguments, **options):
    done = subprocess.run(["git", *map(str, arguments)], capture_output=True, text=True, **options)
    if done.returncode != 0:
        raise Failed(f"git {arguments[0]}: {done.stderr.strip()}")
    return done.stdout.strip()


def fetch(name, source, sources):
    """One commit of a repository, or only the paths that are needed of it."""
    tree = sources / name
    if not (tree / ".git").exists():
        git("init", "--quiet", tree)
        git("-C", tree, "remote", "add", "origin", source["url"])
        if "paths" in source:
            git("-C", tree, "config", "core.sparseCheckout", "true")
            (tree / ".git/info/sparse-checkout").write_text("\n".join(source["paths"]) + "\n")
    has = subprocess.run(["git", "-C", tree, "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    if has != source["commit"]:
        only_needed = ["--filter=blob:none"] if "paths" in source else []
        git("-C", tree, "fetch", "--quiet", "--depth", "1", *only_needed, "origin", source["commit"])
        git("-C", tree, "-c", "advice.detachedHead=false", "checkout", "--quiet", source["commit"])


def build(system, args):
    environment = dict(os.environ, SOURCES=str(args.work / "src"), OUT=str(args.work / "build" / system["name"]),
                       HERE=str(HERE), ELF=str(elf_of(system, args)), JOBS=str(args.threads), WRAPPER=args.wrapper)
    pathlib.Path(environment["OUT"]).mkdir(parents=True, exist_ok=True)
    log = args.work / f"{system['name']}.build.log"
    with open(log, "w") as file:
        done = subprocess.run(["bash", "-euo", "pipefail", "-c", system["build"]], stdout=file, stderr=file, env=environment)
    if done.returncode != 0:
        raise Failed(f"build failed, see {log}")


def elf_of(system, args):
    return args.work / f"{system['name']}.elf"


def run_once(system, args):
    command = [args.run_board, BOARDS / f"{system['board']}.toml", elf_of(system, args), "--trace",
               "--until", system["until"], "--ms", str(system.get("ms", 20000)), *system.get("run", [])]
    done = subprocess.run(command, capture_output=True, timeout=args.timeout)
    console = done.stdout.decode(errors="replace")
    count = re.search(r"\[[\d.]+ s of virtual time, [\d.]+ million", done.stderr.decode(errors="replace"))
    return done.returncode, console, count.group(0) if count else ""


def run(system, args):
    runs = [run_once(system, args) for _ in range(args.runs)]
    status, console, count = runs[0]
    (args.work / f"{system['name']}.log").write_text(console + count + "\n")
    if any(other != runs[0] for other in runs):
        return False, "runs differ"
    if status != 0:
        return False, f"exit {status}"
    missing = [line for line in system.get("says", []) if line not in console]
    if missing:
        return False, f"never said {missing[0]!r}"
    seen = {kind: len(re.findall(rf"^\[[^]]* ms\] {kind} ", console, re.M)) for kind in ("warning", "unsupported")}
    notes = "".join(f", {n} {kind}" for kind, n in seen.items() if n)
    return not seen["unsupported"], f"pass, {args.runs} runs alike{notes}"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run_board", type=pathlib.Path)
    parser.add_argument("work", type=pathlib.Path)
    parser.add_argument("names", nargs="*")
    parser.add_argument("--only", choices=["fetch", "build", "run"])
    parser.add_argument("--runs", type=int, default=2)
    parser.add_argument("--threads", type=int, default=4, help="make's -j")
    parser.add_argument("--timeout", type=int, default=120, help="seconds a run may take")
    parser.add_argument("--wrapper", default="", help="a command to run compilers under")
    args = parser.parse_args()
    args.run_board, args.work = args.run_board.resolve(), args.work.resolve()

    description = tomllib.loads((HERE / "systems.toml").read_text())
    systems = [s for s in description["system"] if not args.names or any(name in s["name"] for name in args.names)]
    (args.work / "src").mkdir(parents=True, exist_ok=True)
    failed = ran = 0
    for system in systems:
        try:
            if args.only != "run":
                tools = ["arm-none-eabi-gcc", *system.get("tools", [])]
                missing = [tool for tool in tools if not shutil.which(tool)]
                if missing:
                    print(f"{system['name']:28} skipped: no {', '.join(missing)}", flush=True)
                    continue
                if args.only != "build":
                    for name in system["sources"]:
                        fetch(name, description["source"][name], args.work / "src")
                if args.only != "fetch":
                    build(system, args)
            passed, result = (True, "done") if args.only in ("fetch", "build") else run(system, args)
        except (Failed, subprocess.TimeoutExpired) as problem:
            passed, result = False, str(problem)
        ran += 1
        failed += not passed
        print(f"{system['name']:28} {result}", flush=True)
    return 77 if ran == 0 else 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())

"""Run other people's firmware for STM32F4, nRF52 and RP2040 boards on costar: Zephyr's
driver tests, or the examples of ST's STM32CubeF4 or of Raspberry Pi, all unmodified.

    run_suites.py zephyr ZEPHYR   RUN_BOARD WORK [NAME...] [options]
    run_suites.py cube   CUBE_F4  RUN_BOARD WORK [NAME...] [options]
    run_suites.py pico   EXAMPLES RUN_BOARD WORK [NAME...] [options]

ZEPHYR is a Zephyr tree whose west modules are installed; the compiler is the
one ZEPHYR_TOOLCHAIN_VARIANT names.  CUBE_F4 is a clone of STM32CubeF4 with its
submodules; the compiler is arm-none-eabi-gcc.  EXAMPLES is a clone of
pico-examples; PICO_SDK_PATH says where the SDK is.  RUN_BOARD is the built
costar_run_board, WORK a directory for the builds, which are kept.  NAME is part
of a suite's name.  --only build and --only run do one half of the work.

With --renode, the Zephyr suites for stm32f4_disco also run on Renode's
stm32f4_discovery, without the wires.

Prints one line per suite; the consoles are in WORK/<suite>/costar.log.  Exit
status: 0 if every suite passed on costar, 77 without a compiler.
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
import tomllib
import xml.etree.ElementTree

HERE = pathlib.Path(__file__).resolve().parent
BOARDS = HERE.parents[2] / "boards"
SUCCESS, FAILURE = "PROJECT EXECUTION SUCCESSFUL", "PROJECT EXECUTION FAILED"


class Failed(Exception):
    pass


def check(command, log, **options):
    """Run one step of a build."""
    with open(log, "w") as file:
        if subprocess.run(command, stdout=file, stderr=file, **options).returncode != 0:
            raise Failed(f"build failed, see {log}")


class ZephyrTest:
    def __init__(self, suite, args):
        # Zephyr may want the SoC too: "nrf52840dk/nrf52840".
        self.suite, self.args, self.board = suite, args, suite["board"].split("/")[0]
        self.name = f"{suite['name']}@{self.board}"
        self.work = args.work / f"{suite['name']}-{self.board}"
        self.elf = self.work / "build/zephyr/zephyr.elf"
        self.until = suite.get("until", SUCCESS)

    def build(self):
        suite, args, work = self.suite, self.args, self.work
        test = suite["test"]
        source = args.source / test[1:] if test.startswith("/") else args.source / "tests/drivers" / test
        options = [f"-DBOARD={suite['board']}", *args.cmake]
        overlays = [suite["test_overlay"]] if "test_overlay" in suite else []
        if "overlay" in suite:
            (work / "costar.overlay").write_text(suite["overlay"])
            overlays.append(str(work / "costar.overlay"))
        if overlays:
            options.append(f"-DEXTRA_DTC_OVERLAY_FILE={';'.join(overlays)}")
        if "overlay_file" in suite:
            options.append(f"-DDTC_OVERLAY_FILE={suite['overlay_file']}")
        if "config_file" in suite:
            options.append(f"-DEXTRA_CONF_FILE={suite['config_file']}")
        if "config" in suite:
            (work / "costar.conf").write_text("\n".join(suite["config"]) + "\n")
            options.append(f"-DEXTRA_CONF_FILE={work / 'costar.conf'}")
        env = dict(os.environ, ZEPHYR_BASE=str(args.source))
        check(["cmake", "-GNinja", "-S", source, "-B", work / "build", *options], work / "configure.log", env=env)
        check([*shlex.split(args.wrapper), "ninja", f"-j{args.threads}", "-C", work / "build"], work / "build.log", env=env)

    def options(self):
        return ["--until", self.until, "--fail", FAILURE, "--ms", "60000", *self.suite.get("run", [])]


class CubeExample:
    """An example and its board: the LED it reports on and its button."""
    PROJECTS = {
        "STM32F4-Discovery": ("stm32f4_disco", "gpiod.28", ("gpioa.16", 1)),
        "STM32F429ZI-Nucleo": ("nucleo_f429zi", "gpiob.16", ("gpioc.29", 1)),
        "STM32F411RE-Nucleo": ("nucleo_f411re", "gpioa.21", ("gpioc.29", 0)),
        "STM32F401RE-Nucleo": ("nucleo_f401re", "gpioa.21", ("gpioc.29", 0)),
    }
    CONSOLES = {"nucleo_f429zi": "usart3"}

    def __init__(self, suite, args):
        self.suite, self.args = suite, args
        project, *_, example = suite["example"].split("/")
        self.board, self.led, self.button = self.PROJECTS[project]
        self.name = f"{example}@{self.board}"
        if "_LL/" in suite["example"]:
            self.name = "LL_" + self.name
        self.work = args.work / self.name.replace("@", "-")
        self.elf, self.peer = self.work / "example.elf", self.work / "peer.elf"

    def build(self):
        ide = self.args.source / "Projects" / self.suite["example"] / "STM32CubeIDE"
        locations = [link.findtext("locationURI") or link.findtext("location")
                     for link in xml.etree.ElementTree.parse(ide / ".project").iter("link")]
        sources = [self.resolve(ide, location) for location in locations if location.endswith(".c")]
        sources += [path for path in sorted(ide.glob("[!RD]*/**/*")) if path.suffix in (".c", ".s")]

        # The last configuration is Release.
        release = list(xml.etree.ElementTree.parse(ide / ".cproject").iter("cconfiguration"))[-1]
        def values(option):
            return [value.get("value") for found in release.iter("option")
                    if (found.get("superClass") or "").endswith("tool.c.compiler.option." + option)
                    for value in found.iter("listOptionValue")]
        # Relative to the configuration's directory, a sibling of the project file.
        includes = [os.path.normpath(ide / "Release" / path.strip('"')) for path in values("includepaths")]
        flags = ["-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard", "-Os", "-g", "-w",
                 "-ffunction-sections", "-fdata-sections", *[f"-D{name}" for name in values("definedsymbols")],
                 *[f"-I{path}" for path in includes]]
        script = next(ide.glob("*.ld"))
        self.compile(self.elf, flags, sources, script)
        if self.has_peer():
            self.compile(self.peer, *self.for_the_peer(flags, sources), script)

    def has_peer(self):
        return "peer_with" in self.suite or "peer_without" in self.suite

    def for_the_peer(self, flags, sources):
        """The other board's program is the same one with a #define more, or
        with the one in main.c commented out, as the example's readme says."""
        if "peer_with" in self.suite:
            return [*flags, f"-D{self.suite['peer_with']}"], sources
        original = next(path for path in sources if path.name == "main.c")
        edited = self.work / "peer_main.c"
        text, found = re.subn(rf"^#define {self.suite['peer_without']}\b", r"// \g<0>", original.read_text(errors="replace"), flags=re.M)
        if found != 1:
            raise Failed(f"{original} has {found} #defines of {self.suite['peer_without']}")
        edited.write_text(text)
        return flags, [edited if path == original else path for path in sources]

    def compile(self, elf, flags, sources, script):
        command = ["arm-none-eabi-gcc", *flags, *sources, "-T", script, "--specs=nano.specs", "--specs=nosys.specs",
                   "-Wl,--gc-sections,--no-warnings", "-o", elf]
        done, now = elf.with_suffix(".command"), "\n".join(map(str, command))
        if done.exists() and elf.exists() and done.read_text() == now:
            if all(path.stat().st_mtime < elf.stat().st_mtime for path in sources):
                return
        check([*shlex.split(self.args.wrapper), *command], self.work / "build.log")
        done.write_text(now)

    @staticmethod
    def resolve(ide, location):
        up, path = re.fullmatch(r"PARENT-(\d+)-PROJECT_LOC/(.*)", location).groups()
        return ide.parents[int(up) - 1] / path

    def options(self):
        sees = {"led on": ["--until", f"{self.led} = 1 ", "--steady", "2500"],
                "led off": ["--until", f"{self.led} = 0 ", "--steady", "2500"],
                "led toggles": ["--until", f"{self.led} = 1 (#4)"], "says": [], "runs": []}[self.suite["sees"]]
        options = ["--console", self.CONSOLES.get(self.board, "usart2"), "--ms", "15000", *sees]
        if sees:
            options += ["--watch", self.led]
        if self.has_peer():
            options += ["--peer", str(self.peer)]
        button, pressed = self.button
        if pressed == 0:  # an active low button has a pull-up on the board
            options += ["--at", f"0:{button}=1", *(["--at", f"0:peer:{button}=1"] if self.has_peer() else [])]
        for prefix, key in (("", "press"), ("peer:", "peer_press")):
            times = [100 * (n + 1) for n in range(self.suite.get("presses", 0))] if key == "press" else []
            for at in [*self.suite.get(key, []), *times]:
                options += ["--at", f"{at}:{prefix}{button}={pressed}", "--at", f"{at + 50}:{prefix}{button}={1 - pressed}"]
        run = self.suite.get("run", [])
        if not sees and not {"--until", "--expect"} & set(run):
            raise Failed("TESTS NOTHING: nothing in its `run` says how to tell that it works")
        return options + run


class PicoExample:
    """One of Raspberry Pi's examples.  All share one build directory."""
    board = "rpi_pico"

    def __init__(self, suite, args):
        self.suite, self.args = suite, args
        self.target = suite.get("target", pathlib.Path(suite["example"]).name)
        self.name = f"{self.target}@{self.board}"
        self.work = args.work / self.target
        self.built = args.work / "build"
        self.elf = self.elf_of(suite["example"], self.target)
        self.peer = pathlib.Path(suite["peer"]).name if "peer" in suite else None

    def elf_of(self, example, target):
        return self.built / example / f"{target}.elf"

    @staticmethod
    def configure(args):
        if not (args.work / "build/build.ninja").exists():
            args.work.mkdir(parents=True, exist_ok=True)
            check(["cmake", "-GNinja", "-S", args.source, "-B", args.work / "build", "-DPICO_BOARD=pico",
                   "-DPICO_NO_PICOTOOL=1", f"-DFREERTOS_KERNEL_PATH={BOARDS.parent / 'third_party/FreeRTOS-Kernel'}",
                   *args.cmake], args.work / "configure.log")

    def build(self):
        targets = [self.target, *([self.peer] if self.peer else [])]
        check([*shlex.split(self.args.wrapper), "ninja", f"-j{self.args.threads}", "-C", self.built, *targets],
              self.work / "build.log")

    def options(self):
        peer = ["--peer", self.elf_of(self.suite["peer"], self.peer)] if self.peer else []
        return ["--until", self.suite["until"], "--ms", "20000", *peer, *self.suite.get("run", [])]


def run_on_costar(test, args):
    command = [args.run_board, BOARDS / f"{test.board}.toml", test.elf, "--trace", *test.options()]
    log = test.work / "costar.log"
    limit = test.suite.get("timeout", args.timeout)
    with open(log, "w") as file:
        try:
            status = subprocess.run(command, stdout=file, stderr=file, timeout=limit).returncode
        except subprocess.TimeoutExpired:
            return False, f"no end after {limit} s"
    console = log.read_text(errors="replace")
    result = {0: "pass", 1: "FAIL", 3: "NO END"}.get(status, f"exit {status}") + cases(console)
    for kind in ("warning", "unsupported"):
        found = len(re.findall(rf"^\[[^]]* ms\] {kind} ", console, re.M))
        result += f", {found} {kind}" if found else ""
    if re.search(r"^ - SKIP - \[", console, re.M) and not re.search(r"^ - PASS - \[", console, re.M):
        return False, "TESTS NOTHING" + cases(console)
    known = set(test.suite.get("fails", {}))
    if not known:
        return status == 0, result
    failed = set(re.findall(r"^ - FAIL - \[[^.]*\.(\w+)\]", console, re.M))
    as_expected = status == 1 and failed == known
    return as_expected, result.replace("FAIL", "as expected" if as_expected else "FAIL", 1)


def cases(console):
    """' (12 passed, 1 skipped)' from ztest's summary, if there is one."""
    results = re.findall(r"^ - (PASS|FAIL|SKIP) - \[", console, re.M)
    names = {"PASS": "passed", "FAIL": "failed", "SKIP": "skipped"}
    counts = ", ".join(f"{results.count(key)} {name}" for key, name in names.items() if key in results)
    return f" ({counts})" if counts else ""


def run_on_renode(test, args):
    log = test.work / "renode.log"
    log.unlink(missing_ok=True)
    script = test.work / "costar.resc"
    script.write_text(f"""mach create
machine LoadPlatformDescription @platforms/boards/stm32f4_discovery-kit.repl
sysbus.usart2 CreateFileBackend @{log} true
sysbus LoadELF @{test.elf}
emulation RunFor "60"
quit
""")
    command = [*shlex.split(args.renode), "--disable-xwt", "--console", "--plain", script]
    with open(test.work / "renode.out", "w") as file:
        try:
            subprocess.run(command, stdout=file, stderr=file, stdin=subprocess.DEVNULL, timeout=args.timeout)
        except subprocess.TimeoutExpired:
            pass
    console = log.read_text(errors="replace") if log.exists() else ""
    result = "pass" if test.until in console else "FAIL" if FAILURE in console else "NO END"
    return result + cases(console)


def run(test, args):
    test.work.mkdir(parents=True, exist_ok=True)
    if args.only != "run":
        try:
            test.build()
        except Failed as problem:
            return test.name, False, str(problem), ""
    if args.only == "build":
        return test.name, True, "built", ""
    if not test.elf.exists():
        return test.name, False, "not built", ""
    try:
        passed, result = run_on_costar(test, args)
    except Failed as problem:
        return test.name, False, str(problem), ""
    on_renode = args.renode and args.kind == "zephyr" and test.board == "stm32f4_disco"
    return test.name, passed, result, run_on_renode(test, args) if on_renode else ""


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("kind", choices=["zephyr", "cube", "pico"])
    parser.add_argument("source", type=pathlib.Path)
    parser.add_argument("run_board", type=pathlib.Path)
    parser.add_argument("work", type=pathlib.Path)
    parser.add_argument("names", nargs="*")
    parser.add_argument("--only", choices=["build", "run"])
    parser.add_argument("--jobs", type=int, default=1, help="suites at a time")
    parser.add_argument("--threads", type=int, default=2, help="ninja's -j")
    parser.add_argument("--timeout", type=int, default=120, help="seconds a run may take")
    parser.add_argument("--renode", help="Renode's command")
    parser.add_argument("--cmake", action="append", default=[], help="an option for Zephyr's configuration")
    parser.add_argument("--wrapper", default="", help="a command to run compilers under")
    args = parser.parse_args()
    has_compiler = shutil.which("arm-none-eabi-gcc") or (args.kind == "zephyr" and "ZEPHYR_TOOLCHAIN_VARIANT" in os.environ)
    if not has_compiler and args.only != "run":
        print("skipped: no arm-none-eabi-gcc")
        return 77
    args.source, args.run_board, args.work = args.source.resolve(), args.run_board.resolve(), args.work.resolve()

    if args.kind == "pico" and args.only != "run":
        PicoExample.configure(args)
        args.jobs = 1  # ninja works for one of them at a time
    kind = {"zephyr": ZephyrTest, "cube": CubeExample, "pico": PicoExample}[args.kind]
    tests = [kind(suite, args) for suite in tomllib.loads((HERE / f"{args.kind}.toml").read_text())["suite"]]
    tests = [test for test in tests if not args.names or any(name in test.name for name in args.names)]
    failed = 0
    with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        for name, passed, result, renode in pool.map(lambda test: run(test, args), tests):
            failed += not passed
            print(f"{name:56} {result}" + (f"   Renode: {renode}" if renode else ""), flush=True)
    print(f"{len(tests) - failed} of {len(tests)} {'built' if args.only == 'build' else 'passed'}")
    return 1 if failed or not tests else 0


if __name__ == "__main__":
    sys.exit(main())

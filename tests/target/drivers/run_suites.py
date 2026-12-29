"""Run other people's firmware for STM32, nRF52 and RP2040 boards on costar: Zephyr's
driver tests, or the examples of ST's STM32Cube packages (F4, F7, H7, L4, G0, F1) or
of Raspberry Pi, all unmodified.

    run_suites.py zephyr ZEPHYR   RUN_BOARD WORK [NAME...] [options]
    run_suites.py cube   CUBE     RUN_BOARD WORK [NAME...] [options]
    run_suites.py pico   EXAMPLES RUN_BOARD WORK [NAME...] [options]

ZEPHYR is a Zephyr tree whose west modules are installed; the compiler is the
one ZEPHYR_TOOLCHAIN_VARIANT names.  CUBE is a clone of STM32CubeF4 or another
of these with its submodules; the compiler is arm-none-eabi-gcc.  EXAMPLES is a clone of
pico-examples; PICO_SDK_PATH says where the SDK is.  RUN_BOARD is the built
costar_run_board, WORK a directory for the builds, which are kept.  NAME is part
of a suite's name.  --only build and --only run do one half of the work.

With --renode, the Zephyr suites also run on Renode's platform for the board's chip,
where it has one (RENODE_PLATFORMS), without the wires.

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
    CONSOLES = {"nucleo_g474re": "lpuart1", "nucleo_wb55rg": "usart1", "stm32_min_dev": "usart1", "nucleo_f746zg": "usart3",
                "nucleo_f767zi": "usart3", "nucleo_h743zi": "usart3", "nucleo_h753zi": "usart3"}

    @staticmethod
    def variants(suite, args):
        boards = suite["board"] if isinstance(suite["board"], list) else [suite["board"]]
        return [suite | {"board": board} for board in boards]

    def __init__(self, suite, args):
        # Zephyr may want the SoC too: "nrf52840dk/nrf52840".
        self.suite, self.args, self.board = suite, args, suite["board"].split("/")[0]
        self.name = f"{suite['name']}@{self.board}"
        self.work = args.work / f"{suite['name']}-{self.board}"
        self.elf, self.peer = self.work / "build/zephyr/zephyr.elf", self.work / "peer/zephyr/zephyr.elf"
        until = suite.get("until", SUCCESS)
        self.until = until if isinstance(until, list) else [until]

    def build(self):
        if "peer" in self.suite:
            self.build_app({"test": self.suite["peer"], "board": self.suite["board"], "overlay": self.suite["peer_overlay"]}, "peer")
        self.build_app(self.suite, "build")

    def build_app(self, suite, directory):
        args, work = self.args, self.work
        test = suite["test"]
        source = args.source / test[1:] if test.startswith("/") else args.source / "tests/drivers" / test
        options = [f"-DBOARD={suite['board']}", *args.cmake]
        overlays = [suite["test_overlay"]] if "test_overlay" in suite else []
        if "overlay" in suite:
            (work / f"{directory}.overlay").write_text(suite["overlay"])
            overlays.append(str(work / f"{directory}.overlay"))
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
        check(["cmake", "-GNinja", "-S", source, "-B", work / directory, *options], work / f"{directory}-configure.log", env=env)
        check([*shlex.split(args.wrapper), "ninja", f"-j{args.threads}", "-C", work / directory], work / f"{directory}.log", env=env)

    def options(self):
        console = ["--console", self.CONSOLES[self.board]] if self.board in self.CONSOLES else []
        peer = ["--peer", str(self.peer)] if "peer" in self.suite else []
        until, *too = self.until
        until = ["--until", until, *(option for text in too for option in ("--and", text))]
        return [*until, "--fail", FAILURE, "--ms", "60000", *console, *peer, *self.suite.get("run", [])]


class CubeExample:
    """An example and its board: the LED it reports on and its button."""
    @staticmethod
    def variants(suite, args):
        """The same example in the projects of other boards too, as far as this package has them."""
        project, example = suite["example"].split("/", 1)
        others = [other if isinstance(other, dict) else {"project": other} for other in suite.get("also", [])]
        return [suite | differs | {"example": f"{differs['project']}/{example}"} for differs in [{"project": project}, *others]
                if (args.source / "Projects" / differs["project"]).exists()]

    PROJECTS = {
        "STM32F4-Discovery": ("stm32f4_disco", "gpiod.28", ("gpioa.16", 1)),
        "STM32F429ZI-Nucleo": ("nucleo_f429zi", "gpiob.16", ("gpioc.29", 1)),
        "STM32F411RE-Nucleo": ("nucleo_f411re", "gpioa.21", ("gpioc.29", 0)),
        "STM32F401RE-Nucleo": ("nucleo_f401re", "gpioa.21", ("gpioc.29", 0)),
        "NUCLEO-L476RG": ("nucleo_l476rg", "gpioa.21", ("gpioc.29", 0)),
        "NUCLEO-G071RB": ("nucleo_g071rb", "gpioa.21", ("gpioc.29", 0)),
        "STM32F103RB-Nucleo": ("nucleo_f103rb", "gpioa.21", ("gpioc.29", 0)),
        "STM32F767ZI-Nucleo": ("nucleo_f767zi", "gpiob.16", ("gpioc.29", 1)),
        "NUCLEO-H743ZI": ("nucleo_h743zi", "gpiob.16", ("gpioc.29", 1)),
    }
    M7 = ["-mcpu=cortex-m7", "-mfpu=fpv5-d16", "-mfloat-abi=hard"]
    CPUS = {"nucleo_g071rb": ["-mcpu=cortex-m0plus"], "nucleo_f103rb": ["-mcpu=cortex-m3"], "nucleo_f767zi": M7, "nucleo_h743zi": M7}
    CONSOLES = {"nucleo_f429zi": "usart3", "nucleo_f767zi": "usart3", "nucleo_h743zi": "usart3"}

    def __init__(self, suite, args):
        self.suite, self.args = suite, args
        project, *_, example = suite["example"].split("/")
        self.board, self.led, self.button = self.PROJECTS[project]
        self.name = f"{example}@{self.board}"
        for kind in ("LL", "MIX"):  # which may have the same names
            if f"_{kind}/" in suite["example"]:
                self.name = f"{kind}_{self.name}"
        self.work = args.work / self.name.replace("@", "-")
        self.elf, self.peer = self.work / "example.elf", self.work / "peer.elf"

    def build(self):
        example = self.args.source / "Projects" / self.suite["example"]
        ide = example / "STM32CubeIDE"
        if not ide.exists():  # System Workbench's, which is like it
            ide = next(example.glob("SW4STM32/*/.project")).parent
        locations = [link.findtext("locationURI") or link.findtext("location")
                     for link in xml.etree.ElementTree.parse(ide / ".project").iter("link")]
        sources = [self.resolve(ide, location) for location in locations if location.endswith((".c", ".s"))]
        sources += [path for path in sorted(ide.glob("[!RD]*/**/*")) if path.suffix in (".c", ".s")]

        # The last configuration is Release.
        release = list(xml.etree.ElementTree.parse(ide / ".cproject").iter("cconfiguration"))[-1]
        def values(option):
            return [value.get("value") for found in release.iter("option")
                    if re.search(r"\.c\.compiler\.option\." + option, found.get("superClass") or "")
                    for value in found.iter("listOptionValue")]
        # Relative to the configuration's directory, a sibling of the project file.
        includes = [os.path.normpath(ide / "Release" / path.strip('"')) for path in values(r"include\.?paths")]
        cpu = self.CPUS.get(self.board, ["-mcpu=cortex-m4", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"])
        flags = [*cpu, "-mthumb", "-Os", "-g", "-w",
                 "-ffunction-sections", "-fdata-sections", *[f"-D{name}" for name in values(r"(definedsymbols|preprocessor\.def)") if name],
                 *[f"-I{path}" for path in includes]]
        script = next(ide.glob("*.ld"))
        main_flags = flags
        if "peer_without" in self.suite and not self.peer_define(sources):
            main_flags = [*flags, f"-D{self.suite['peer_without']}"]
        self.compile(self.elf, main_flags, sources, script)
        if self.has_peer():
            self.compile(self.peer, *self.for_the_peer(flags, sources), script)

    def has_peer(self):
        return "peer_with" in self.suite or "peer_without" in self.suite

    def peer_define(self, sources):
        """Whether main.c has the #define of `peer_without`; some have it commented out."""
        main = next(path for path in sources if path.name == "main.c").read_text(errors="replace")
        return re.search(rf"^#define {self.suite['peer_without']}\b", main, re.M) is not None

    def for_the_peer(self, flags, sources):
        """The other board's program is the same one with a #define more or less,
        as the example's readme says."""
        if "peer_with" in self.suite:
            return [*flags, f"-D{self.suite['peer_with']}"], sources
        if not self.peer_define(sources):
            return flags, sources
        original = next(path for path in sources if path.name == "main.c")
        edited = self.work / "peer_main.c"
        edited.write_text(re.sub(rf"^#define {self.suite['peer_without']}\b", r"// \g<0>", original.read_text(errors="replace"), flags=re.M))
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
        up, path = re.fullmatch(r"(?:\$%7B)?PARENT-(\d+)-PROJECT_LOC(?:%7D)?/(.*)", location).groups()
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

    @staticmethod
    def variants(suite, args):
        return [suite]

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


# Renode's own platforms for these chips.
RENODE_PLATFORMS = {
    "stm32f4_disco": "boards/stm32f4_discovery-kit.repl",
    "nucleo_f103rb": "cpus/stm32f103.repl",
    "nucleo_g071rb": "cpus/stm32g0.repl",
    "nucleo_f072rb": "cpus/stm32f072.repl",
    "nucleo_l073rz": "cpus/stm32l072.repl",
    "nucleo_f767zi": "boards/nucleo_f767zi.repl",
    "nucleo_h743zi": "boards/nucleo_h753zi.repl",  # the same chip but for its cryptography
}


def run_on_renode(test, args):
    log = test.work / "renode.log"
    log.unlink(missing_ok=True)
    script = test.work / "costar.resc"
    console = test.CONSOLES.get(test.board, "usart2")
    script.write_text(f"""mach create
machine LoadPlatformDescription @platforms/{RENODE_PLATFORMS[test.board]}
sysbus.{console} CreateFileBackend @{log} true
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
    result = "pass" if all(text in console for text in test.until) else "FAIL" if FAILURE in console else "NO END"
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
    on_renode = args.renode and args.kind == "zephyr" and test.board in RENODE_PLATFORMS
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
    suites = tomllib.loads((HERE / f"{args.kind}.toml").read_text())["suite"]
    tests = []
    for suite in suites:
        tests += [kind(variant, args) for variant in kind.variants(suite, args)]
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

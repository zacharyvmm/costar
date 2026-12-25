#!/usr/bin/env python3
"""A costar board file from a Zephyr build's devicetree, for STM32 and nRF52 chips.

    from_devicetree.py BUILD                 # print a board file
    from_devicetree.py BUILD --check BOARD   # does BOARD.toml agree with it?

BUILD is a Zephyr build directory or its edt.pickle.  Reading it takes Zephyr's
`devicetree` package: from ZEPHYR_BASE, or the Zephyr the build was made with.

The devicetree knows where the chip's parts are, their interrupts and clocks,
and what is on the board.  It doesn't know what is inside them: DMA request
mapping, timer kinds, reset values.  Those come from the chip files next to
costar's boards, so a board file made here includes the one of its chip, and
says only what differs.  For a chip without a file, it says all the devicetree
does, and lists what is left to fill in from the reference manual.
"""

import argparse
import os
import pathlib
import pickle
import re
import sys
import tomllib

BOARDS = [pathlib.Path(__file__).resolve().parents[2] / "boards"]  # the source tree's, and an installed costar's

# Zephyr's STM32_CLOCK_BUS_* are offsets into the RCC, the same for a series.
F4_BUSES = {0x30: "ahb1", 0x34: "ahb2", 0x38: "ahb3", 0x40: "apb1", 0x44: "apb2"}

# compatible -> (costar's type, whether the node's label or its kind names it)
TYPES = {
    "st,stm32-rcc": "stm32-rcc",
    "st,stm32f4-rcc": "stm32-rcc",
    "st,stm32-pwr": "stm32-pwr",
    "st,stm32f4-pwr": "stm32-pwr",
    "st,stm32f4-flash-controller": "stm32-flash",
    "st,stm32-gpio": "stm32-gpio",
    "st,stm32-syscfg": "stm32-syscfg",
    "st,stm32-exti": "stm32-exti",
    "st,stm32-dma-v1": "stm32-dma",
    "st,stm32-timers": "stm32-timer",
    "st,stm32-usart": "stm32-usart",
    "st,stm32-uart": "stm32-usart",
    "st,stm32-spi": "stm32-spi",
    "st,stm32-i2c-v1": "stm32-i2c",
    "st,stm32-adc": "stm32-adc",
    "st,stm32f4-adc": "stm32-adc",
    "st,stm32-dac": "stm32-dac",
    "st,stm32-watchdog": "stm32-iwdg",
    "st,stm32-window-watchdog": "stm32-wwdg",
    "st,stm32-rtc": "stm32-rtc",
    "st,stm32-bxcan": "stm32-can",
    "st,stm32-rng": "stm32-rng",
    "st,stm32-sdmmc": "stm32-sdio",
    "st,stm32-ethernet": "stm32-eth",
    "st,stm32-ethernet-controller": "stm32-eth",
}
# Where a peripheral's part of the address space ends, when the devicetree
# gives less or more than its registers.
SIZES = {"stm32-eth": 0x1400, "stm32-adc": 0x100}
# Parts that Zephyr's devicetrees have and the chips don't (RM0368, RM0383, RM0090).
ABSENT = {"stm32f401": {"gpiof", "gpiog"}, "stm32f411": {"gpiof", "gpiog"}, "stm32f405": {"spi4"}, "stm32f407": {"spi4"}}
# Lines the devicetree gives to another node than costar does.
IRQS_ELSEWHERE = {"stm32-exti", "stm32-rtc", "stm32-rcc", "stm32-syscfg"}
# ... and clocks: Zephyr's EXTI node has the clock of SYSCFG.
CLOCKS_ELSEWHERE = {"stm32-exti", "stm32-rtc"}

# Nordic's: compatible -> (costar's type, the part's name or None for the label's)
NORDIC = {
    "nordic,nrf-clock": ("nrf-clock", "clock"),
    "nordic,nrf-power": ("nrf-clock", "clock"),
    "nordic,nrf-radio": ("nrf-radio", "radio"),
    "nordic,nrf-uarte": ("nrf-uart", None),
    "nordic,nrf-uart": ("nrf-uart", None),
    "nordic,nrf-gpiote": ("nrf-gpiote", "gpiote"),
    "nordic,nrf-saadc": ("nrf-saadc", "saadc"),
    "nordic,nrf-timer": ("nrf-timer", None),
    "nordic,nrf-rtc": ("nrf-rtc", None),
    "nordic,nrf-temp": ("nrf-temp", "temp"),
    "nordic,nrf-rng": ("nrf-rng", "rng"),
    "nordic,nrf-ecb": ("nrf-ecb", "ecb"),
    "nordic,nrf-ccm": ("nrf-ccm-aar", "ccm"),
    "nordic,nrf-wdt": ("nrf-wdt", "wdt"),
    "nordic,nrf-comp": ("nrf-comp", "comp"),
    "nordic,nrf-lpcomp": ("nrf-comp", "comp"),
    "nordic,nrf-egu": ("nrf-egu", None),
    "nordic,nrf-swi": ("nrf-egu", None),
    "nordic,nrf-pwm": ("nrf-pwm", None),
    "nordic,nrf52-flash-controller": ("nrf-nvmc", "nvmc"),
    "nordic,nrf-ppi": ("nrf-ppi", "ppi"),
    "nordic,nrf-qspi": ("nrf-qspi", "qspi"),
    "nordic,nrf-gpio": ("nrf-gpio", None),
    "nordic,nrf-ficr": ("nrf-ficr", "ficr"),
}
# SPI and TWI share addresses; this chip's serial blocks, by address.
NORDIC_SERIAL = {0x40003000: "serial0", 0x40004000: "serial1", 0x40023000: "serial2", 0x4002F000: "serial3"}


def load_edt(where):
    path = pathlib.Path(where)
    if path.is_dir():
        found = [p for p in (path / "zephyr/edt.pickle", path / "edt.pickle") if p.exists()]
        if not found:
            sys.exit(f"{path}: no edt.pickle in this build directory")
        path = found[0]
    bases = [os.environ.get("ZEPHYR_BASE")]
    cache = path.parent.parent / "CMakeCache.txt"
    if cache.exists():
        match = re.search(r"^ZEPHYR_BASE:\w+=(.*)$", cache.read_text(), re.M)
        bases.insert(0, match and match[1])
    for base in filter(None, bases):
        sys.path.append(str(pathlib.Path(base) / "scripts/dts/python-devicetree/src"))
    try:
        with open(path, "rb") as file:
            return pickle.load(file)
    except ModuleNotFoundError as error:
        sys.exit(f"{path}: reading it needs {error.name}: set ZEPHYR_BASE")


def costar_name(kind, label):
    """What costar's models call a part: "timers3" is tim3, "sdmmc1" is sdio."""
    if kind == "stm32-timer":
        return label.replace("timers", "tim")
    if kind in ("stm32-rcc", "stm32-pwr", "stm32-flash", "stm32-exti", "stm32-syscfg", "stm32-sdio", "stm32-eth", "stm32-rtc",
                "stm32-rng", "stm32-iwdg", "stm32-wwdg"):
        return kind.removeprefix("stm32-")
    return label


def gate(node):
    """ "apb1:17" of the first clock that is a bus enable bit."""
    clocks = node.props.get("clocks")
    for clock in clocks.val if clocks else []:
        bus, bits = clock.data.get("bus"), clock.data.get("bits")
        if bus in F4_BUSES and bits:
            return f"{F4_BUSES[bus]}:{(bits & -bits).bit_length() - 1 if kind_of(node) != 'stm32-can' else bits.bit_length() - 1}"
    return None


def kind_of(node):
    return next((TYPES[c] for c in node.compats if c in TYPES), None)


def cs_pins(node):
    pins = node.props.get("cs-gpios")
    return " ".join(f"{pin.controller.labels[0]}.{pin.data['pin']}" for pin in (pins.val if pins else []) if pin)


def describe(edt):
    """The board as this devicetree has it: a dict in the shape of a board file."""
    board = {"core": {}, "memory": {}, "peripheral": {}}
    for node in edt.nodes:
        kind = kind_of(node)
        if kind == "stm32-adc" and node.children:  # the block: its converters are inside
            board["peripheral"]["adc_common"] = {"type": "stm32-adc-common", "base": node.regs[0].addr + 0x300, "size": 0x100}
            for converter in node.children.values():
                if converter.regs and converter.labels:
                    part = {"type": kind, "base": converter.regs[0].addr, "size": SIZES[kind],
                            "irqs": [irq.data["irq"] for irq in converter.interrupts], "clock": gate(converter)}
                    board["peripheral"][converter.labels[0]] = part
        elif kind and node.regs and node.labels:
            part = {"type": kind, "base": node.regs[0].addr, "size": SIZES.get(kind, node.regs[0].size)}
            irqs = [irq.data["irq"] for irq in node.interrupts]
            if kind == "stm32-can" and len(irqs) == 4:
                names = [irq.name for irq in node.interrupts]
                irqs = [irqs[names.index(n)] for n in ("TX", "RX0", "RX1", "SCE")]
            if irqs and kind not in IRQS_ELSEWHERE:
                part["irqs"] = irqs
            clock = gate(node)
            if clock and kind not in CLOCKS_ELSEWHERE:
                part["clock"] = clock
            if kind == "stm32-spi" and cs_pins(node):
                part["cs"] = cs_pins(node)
            board["peripheral"][costar_name(kind, node.labels[0])] = part
        if "soc-nv-flash" in node.compats and node.regs:
            board["memory"]["flash"] = {"base": node.regs[0].addr, "size": node.regs[0].size, "writable": False, "persistent": True}
    for name in ABSENT.get(chip_name(edt), ()):
        board["peripheral"].pop(name, None)
    rcc = board["peripheral"].setdefault("rcc", {})
    for label, key in (("clk_hse", "hse_hz"), ("clk_lse", "lse_hz")):
        node = edt.label2node.get(label)
        # Switched off, it may still be on the board: Zephyr's port doesn't use it.
        if node and node.status == "okay":
            rcc[key] = node.props["clock-frequency"].val
    names = {"sram0": "sram", "ccm0": "ccm", "backup_sram": "backup_sram"}
    for label, name in names.items():
        if (node := edt.label2node.get(label)) and node.regs:
            board["memory"][name] = {"base": node.regs[0].addr, "size": sum(r.size for r in node.regs)}
    if (rng := board["peripheral"].get("flash")) and "flash" in board["memory"]:
        rng["size_kb"] = board["memory"]["flash"]["size"] // 1024
    cpu = next((n for n in edt.nodes if n.path.startswith("/cpus/cpu@")), None)
    core = next((c for c in (cpu.compats if cpu else []) if c.startswith("arm,cortex-m")), "arm,cortex-m4f")
    board["core"] = {"type": core.removeprefix("arm,").removesuffix("f"), "fpu": core.endswith("f")}
    nvic = next((n for n in edt.nodes if any("nvic" in c for c in n.compats)), None)
    if nvic and "arm,num-irq-priority-bits" in nvic.props:
        board["core"]["priority_bits"] = nvic.props["arm,num-irq-priority-bits"].val
    return board


def describe_nordic(edt):
    """The same for an nRF52, whose peripherals need no clocks and are one part
    if they share an address."""
    chip = nordic_chip(edt)
    board = {"core": {}, "memory": {}, "peripheral": {}}
    parts = board["peripheral"]
    for node in edt.nodes:
        if not node.regs or not node.labels:
            continue
        base = node.regs[0].addr
        irqs = [irq.data["irq"] for irq in node.interrupts]
        if base in NORDIC_SERIAL:
            part = parts.setdefault(NORDIC_SERIAL[base], {"type": "nrf-serial", "base": base, "size": 0x1000, "irqs": irqs})
            label = next(name for name in node.labels if re.fullmatch(r"(spi|i2c)\d", name))
            part[label[:3]] = label
            if cs_pins(node):
                part["cs"] = cs_pins(node)
            continue
        kind, name = next((NORDIC[c] for c in node.compats if c in NORDIC), (None, None))
        if kind == "nrf-gpio":
            # Its registers begin at 0x500; port 1 shares the page of port 0.
            port = int(node.labels[0][-1])
            parts[f"gpio{port}"] = {"type": kind, "base": 0x50000800 if port else 0x50000000, "size": 0x400 if port else 0x800}
            if port:
                parts["gpio1"] |= {"first": base - 0x50000000 + 0x200, "pins": node.props["ngpios"].val}
        elif kind:
            name = name or next(n for n in node.labels if re.fullmatch(r"[a-z]+\d", n))
            part = parts.setdefault(name, {"type": kind, "base": base, "size": 0x1000})
            if irqs:
                part["irqs"] = irqs
            if kind == "nrf-rtc" and node.props["cc-num"].val != 4 or kind == "nrf-timer" and node.props["cc-num"].val != 4:
                part["channels"] = node.props["cc-num"].val
        if "soc-nv-flash" in node.compats:
            size = node.regs[0].size
            board["memory"]["flash"] = {"base": base, "size": size, "writable": False, "persistent": True}
            parts["flash_array"] = {"type": "nrf-flash-array", "base": base, "size": size}
            parts.setdefault("nvmc", {})["flash_kb"] = size // 1024
    board["memory"]["sram"] = {"base": 0x20000000, "size": edt.label2node["sram0"].regs[0].size}
    board["memory"]["uicr"] = {"base": 0x10001000, "size": 0x1000, "writable": False, "persistent": True}
    nvic = next(n for n in edt.nodes if any("nvic" in c for c in n.compats))
    board["core"] = {"type": "cortex-m4", "fpu": True, "priority_bits": nvic.props["arm,num-irq-priority-bits"].val,
                     "irq_lines": {"nrf52832": 39, "nrf52840": 48}.get(chip, 48)}
    return board


def nordic_chip(edt):
    """ "nrf52840", from what it has: a devicetree of Nordic's doesn't say.  None for other makers' chips."""
    if not any("nordic,nrf52-flash-controller" in node.compats for node in edt.nodes):
        return None
    return "nrf52840" if "qspi" in edt.label2node else "nrf52832"


def load_board(path):
    """A board file with its includes, as costar reads it (which checks it strictly)."""
    with open(path, "rb") as file:
        text = tomllib.load(file)
    includes = text.pop("include", [])
    merged = {"core": {}, "memory": {}, "peripheral": {}, "alias": {}}
    for name in [includes] if isinstance(includes, str) else includes:
        merged = load_board(pathlib.Path(path).parent / name)
    merged["name"] = text.pop("name", pathlib.Path(path).stem)
    merged["core"] |= text.pop("core", {})
    for kind, entries in text.items():
        for name, entry in entries.items():
            if entry.get("remove"):
                del merged[kind][name]
            else:
                merged[kind][name] = merged[kind].get(name, {}) | entry
    return merged


def chip_name(edt):
    """ "stm32f407" """
    compats = edt.get_node("/soc").compats
    return next((c.removeprefix("st,") for c in compats if re.fullmatch(r"st,stm32[a-z]\d\d\d", c)), None) or nordic_chip(edt)


def chip_file(edt):
    """The shipped file of this chip."""
    chip = chip_name(edt)
    for boards in BOARDS:
        for path in sorted(boards.glob("chips/*.toml")):
            if chip and path.stem.startswith(chip):
                return path
    return None


def show(value):
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return f"0x{value:08X}" if value >= 0x100 and value % 0x100 == 0 and value % 1000 else f"{value:_}" if value > 9999 else str(value)
    return f"[{', '.join(map(str, value))}]" if isinstance(value, list) else f'"{value}"'


def differences(board, known, path=""):
    """What `board` says that `known` doesn't."""
    found = {}
    for key, value in board.items():
        if isinstance(value, dict):
            if inner := differences(value, known.get(key, {})):
                found[key] = inner
        elif known.get(key) != value:
            found[key] = value
    return found


def write(board, include, source):
    lines = [f"# From {source}, by costar's tools/boards/from_devicetree.py"]
    if include:
        lines.append(f'include = "{include}"')
        board = differences(board, load_board(include))
    else:
        lines += ["#", "# There is no file for this chip, so what the devicetree doesn't know is missing: rcc's max_hclk_mhz and PLLs,",
                  "# the dma parts' stream0 to stream7, the timers' channels, bits, triggers and advanced, reset values, and the",
                  "# types stm32-flash-array, stm32-adc-common, stm32-dbgmcu and stm32-device-info.  See the shipped chips."]
    if board.get("core"):
        lines += ["", "[core]"] + [f"{key} = {show(value)}" for key, value in board["core"].items()]
    for kind in ("memory", "peripheral"):
        for name, entry in board.get(kind, {}).items():
            lines += ["", f"[{kind}.{name}]"] + [f"{key} = {show(value)}" for key, value in entry.items()]
    return "\n".join(lines) + "\n"


def check(board, file):
    """What the devicetree says and the board file contradicts, one line each."""
    known = load_board(file)
    problems = []
    for kind in ("core", "memory", "peripheral"):
        for name, entry in ({"": board["core"]} if kind == "core" else board[kind]).items():
            where = f"[{kind}{'.' * bool(name)}{name}]"
            have = known["core"] if kind == "core" else known[kind].get(name)
            if have is None:
                problems.append(f"{where} is missing")
                continue
            for key, value in entry.items():
                have_value = have.get(key, {"writable": True, "persistent": False}.get(key))
                if key == "irqs" and have_value is None and have["type"] == "nrf-nvmc":
                    agrees = True  # the devicetree gives it one, and the chip doesn't
                elif key == "size" and kind == "peripheral":
                    agrees = have_value <= max(value, 0x400) or kind_size(have)
                elif key == "cs":
                    agrees = set(value.split()) <= set(str(have_value or "").split())
                else:
                    agrees = have_value == value
                if not agrees:
                    problems.append(f"{where} {key}: the devicetree says {show(value)}, the board file {have_value!r}")
    return problems


def kind_size(entry):
    return entry["type"] in SIZES and entry["size"] == SIZES[entry["type"]]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("build", help="a Zephyr build directory, or its edt.pickle")
    parser.add_argument("--check", metavar="BOARD.toml", help="compare a board file with the devicetree instead")
    arguments = parser.parse_args()
    edt = load_edt(arguments.build)
    board = describe_nordic(edt) if nordic_chip(edt) else describe(edt)
    if not nordic_chip(edt) and not board["peripheral"].get("rcc", {}).get("type"):
        sys.exit(f"{arguments.build}: this is not a board with an STM32 or an nRF52")
    if arguments.check:
        problems = check(board, arguments.check)
        print("\n".join(problems) or f"{arguments.check} agrees with the devicetree")
        return 1 if problems else 0
    print(write(board, chip_file(edt), arguments.build), end="")
    return 0


if __name__ == "__main__":
    sys.exit(main())

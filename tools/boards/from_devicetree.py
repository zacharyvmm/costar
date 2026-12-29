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
says only what differs.  For a chip without a file, it starts from the most similar
one of its series: it takes away the parts that the devicetree lacks, and says which of
the others to check in the reference manual.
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
F1_BUSES = {0x14: "ahb1", 0x18: "apb2", 0x1C: "apb1"}
F4_BUSES = {0x30: "ahb1", 0x34: "ahb2", 0x38: "ahb3", 0x40: "apb1", 0x44: "apb2"}
L4_BUSES = {0x48: "ahb1", 0x4C: "ahb2", 0x50: "ahb3", 0x58: "apb1", 0x5C: "apb1h", 0x60: "apb2"}
BUSES = {
    "f0": F1_BUSES, "f1": F1_BUSES, "f3": F1_BUSES,
    "f4": F4_BUSES, "f7": F4_BUSES,
    "h7": {0xD4: "ahb3", 0xD8: "ahb1", 0xDC: "ahb2", 0xE0: "ahb4", 0xE4: "apb3", 0xE8: "apb1", 0xEC: "apb1h", 0xF0: "apb2", 0xF4: "apb4"},
    "g0": {0x34: "iop", 0x38: "ahb1", 0x3C: "apb1", 0x40: "apb2"},
    "l0": {0x2C: "iop", 0x30: "ahb1", 0x34: "apb2", 0x38: "apb1"},
    "l4": L4_BUSES, "g4": L4_BUSES, "wb": L4_BUSES,
}

# compatible -> costar's type, for the F4 and wherever SERIES_TYPES has nothing else.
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
    "st,stm32-dma-v2": "stm32-dma-v1",
    "st,stm32-dma-v2bis": "stm32-dma-v1",
    "st,stm32-dmamux": "stm32-dmamux",
    "st,stm32-spi-fifo": "stm32-spi-v2",
    "st,stm32-i2c-v2": "stm32-i2c-v2",
    "st,stm32-lpuart": "stm32-usart-v2",
    "st,stm32-lptim": "stm32-lptim",
    "st,stm32-fdcan": "stm32-fdcan",
}
# What the compatible doesn't tell: "exti" and the like are a series' own.
_NEWER = {"st,stm32-exti": "stm32-exti-v2", "st,stm32g0-exti": "stm32-exti-v2", "st,stm32-adc": "stm32-adc-v3",
          "st,stm32-usart": "stm32-usart-v2", "st,stm32-uart": "stm32-usart-v2", "st,stm32-crc": "stm32-crc-v2",
          "st,stm32-qspi": "stm32-quadspi"}  # the F446's isn't modelled
_F1 = {"st,stm32-rcc": "stm32-rcc-f1", "st,stm32f0-rcc": "stm32-rcc-f1", "st,stm32-pwr": "stm32-pwr-v1",
       "st,stm32-flash-controller": "stm32-flash-f1"}
_L4 = {"st,stm32-rcc": "stm32-rcc-l4", "st,stm32wb-rcc": "stm32-rcc-l4", "st,stm32-pwr": "stm32-pwr-l4",
       "st,stm32-flash-controller": "stm32-flash-l4"}
SERIES_TYPES = {
    "f7": _NEWER | {"st,stm32f4-rcc": "stm32-rcc-f7", "st,stm32-pwr": "stm32-pwr-f7", "st,stm32f7-flash-controller": "stm32-flash-f7",
                    "st,stm32-syscfg": "stm32-syscfg-f7", "st,stm32-adc": "stm32-adc", "st,stm32f4-adc": "stm32-adc"},
    "h7": _NEWER | {"st,stm32h7-rcc": "stm32-rcc-h7", "st,stm32h7-pwr": "stm32-pwr-h7", "st,stm32h7-flash-controller": "stm32-flash-h7",
                    "st,stm32-syscfg": "stm32-syscfg-h7", "st,stm32h7-spi": "stm32-spi-v3", "st,stm32h7-fdcan": "stm32-fdcan",
                    "st,stm32-sdmmc": "stm32-sdmmc-v2", "st,stm32-bdma": "stm32-dma-v1", "st,stm32h7-ethernet": "stm32-eth-v2"},
    "f0": _NEWER | _F1,
    "f1": _F1 | {"st,stm32-exti": "stm32-exti-v2", "st,stm32-gpio": "stm32-gpio-f1", "st,stm32f1-adc": "stm32-adc",
                 "st,stm32-rtc": "stm32-rtc-f1", "st,stm32-crc": "stm32-crc"},
    "f3": _NEWER | _F1,
    "l0": _NEWER | {"st,stm32-rcc": "stm32-rcc-l0", "st,stm32-pwr": "stm32-pwr-v1", "st,stm32-flash-controller": "stm32-flash-l0"},
    "l4": _NEWER | _L4,
    "wb": _NEWER | _L4,
    "g4": _NEWER | _L4 | {"st,stm32-rtc": "stm32-rtc-v3"},
    "g0": _NEWER | {"st,stm32f0-rcc": "stm32-rcc-g0", "st,stm32-pwr": "stm32-pwr-l4", "st,stm32-flash-controller": "stm32-flash-l4",
                    "st,stm32-rtc": "stm32-rtc-v3"},
}
# Where a peripheral's part of the address space ends, when the devicetree
# gives less or more than its registers.
SIZES = {"stm32-eth": 0x1400, "stm32-adc": 0x100, "stm32-adc-v3": 0x100}
# Parts that Zephyr's devicetrees have and the chips don't (RM0368, RM0383, RM0090).
ABSENT = {"stm32f401": {"gpiof", "gpiog"}, "stm32f411": {"gpiof", "gpiog"}, "stm32f405": {"spi4"}, "stm32f407": {"spi4"},
          "stm32l432": {"adc2"}}
# Series whose flash controller has another interrupt than Zephyr's devicetrees say (RM0008, RM0440: 4).
WRONG_FLASH_IRQ = {"f1", "g4"}
# Lines the devicetree gives to another node than costar does.
IRQS_ELSEWHERE = {"stm32-exti", "stm32-exti-v2", "stm32-rtc", "stm32-rtc-v3", "stm32-rtc-f1", "stm32-rcc", "stm32-syscfg"}
# ... and clocks: Zephyr's EXTI node has the clock of SYSCFG, the flash has one that is always on, and either DMA's switches DMAMUX on.
CLOCKS_ELSEWHERE = {"stm32-exti", "stm32-exti-v2", "stm32-rtc", "stm32-rtc-v3", "stm32-rtc-f1", "stm32-flash-f1", "stm32-flash-l4",
                    "stm32-dmamux"}

# The types of which a devicetree has every part.
DESCRIBED = (set(TYPES.values()) | {kind for types in SERIES_TYPES.values() for kind in types.values()}) - {
    "stm32-syscfg", "stm32-exti", "stm32-exti-v2", "stm32-pwr", "stm32-pwr-v1", "stm32-pwr-l4", "stm32-adc", "stm32-adc-v3",
    "stm32-crc", "stm32-crc-v2", "stm32-sdio", "stm32-syscfg-f7", "stm32-syscfg-h7", "stm32-pwr-f7", "stm32-pwr-h7", "stm32-sdmmc-v2"}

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


def costar_name(kind, label, series):
    """What costar's models call a part: "timers3" is tim3, "sdmmc1" is sdio."""
    if kind == "stm32-timer":
        return label.replace("timers", "tim")
    name = kind.removeprefix("stm32-").split("-")[0]
    if name in ("rcc", "pwr", "flash", "exti", "syscfg", "eth", "rtc", "rng", "iwdg", "wwdg", "crc"):
        return name
    if kind == "stm32-sdio" and label == "sdmmc1" and series == "f4":
        return "sdio"
    return label


def series_of(edt):
    """ "f4" """
    compats = edt.get_node("/soc").compats
    return next((c.removeprefix("st,stm32") for c in compats if re.fullmatch(r"st,stm32[a-z][a-z0-9]", c)), None)


def gate(node, buses):
    """ "apb1:17" of the first clock that is a bus enable bit."""
    clocks = node.props.get("clocks")
    for clock in clocks.val if clocks else []:
        bus, bits = clock.data.get("bus"), clock.data.get("bits")
        if bus in buses and bits:
            return f"{buses[bus]}:{(bits & -bits).bit_length() - 1 if 'st,stm32-bxcan' not in node.compats else bits.bit_length() - 1}"
    return None


def kind_of(node, types):
    return next((types[c] for c in node.compats if c in types), None)


def cs_pins(node):
    pins = node.props.get("cs-gpios")
    return " ".join(f"{pin.controller.labels[0]}.{pin.data['pin']}" for pin in (pins.val if pins else []) if pin)


def describe(edt):
    """The board as this devicetree has it: a dict in the shape of a board file."""
    board = {"core": {}, "memory": {}, "alias": {}, "peripheral": {}}
    series = series_of(edt)
    buses = BUSES.get(series, {})
    types = TYPES | SERIES_TYPES.get(series, {})
    for node in edt.nodes:
        kind = kind_of(node, types)
        if kind in ("stm32-adc", "stm32-adc-v3") and node.children:  # the block: its converters are inside
            if series != "f1":
                name = node.labels[0] if series in ("f3", "g4") else "adc_common"
                if series == "h7" and node.regs[0].addr == 0x58026000:
                    name = "adc3_common"
                board["peripheral"][name] = {"type": kind.replace("adc", "adc-common"), "base": node.regs[0].addr + 0x300, "size": 0x100}
            for converter in node.children.values():
                if converter.regs and converter.labels:
                    part = {"type": kind, "base": converter.regs[0].addr, "size": SIZES[kind],
                            "irqs": [irq.data["irq"] for irq in converter.interrupts], "clock": gate(converter, buses) or gate(node, buses)}
                    board["peripheral"][converter.labels[0]] = part
        elif kind and node.regs and node.labels:
            part = {"type": kind, "base": node.regs[0].addr, "size": SIZES.get(kind, node.regs[0].size)}
            irqs = [irq.data["irq"] for irq in node.interrupts]
            if kind == "stm32-can" and len(irqs) == 4:
                names = [irq.name for irq in node.interrupts]
                irqs = [irqs[names.index(n)] for n in ("TX", "RX0", "RX1", "SCE")]
            if kind == "stm32-fdcan":
                irqs = irqs[:2]  # the H7's third is the clock calibration's
            if irqs and kind not in IRQS_ELSEWHERE:
                part["irqs"] = irqs
            if kind.startswith("stm32-flash") and series in WRONG_FLASH_IRQ:
                part.pop("irqs", None)
            clock = gate(node, buses)
            if clock and kind not in CLOCKS_ELSEWHERE:
                part["clock"] = clock
            if kind in ("stm32-spi", "stm32-spi-v2", "stm32-spi-v3") and cs_pins(node):
                part["cs"] = cs_pins(node)
            board["peripheral"][costar_name(kind, node.labels[0], series)] = part
        if "soc-nv-flash" in node.compats and node.regs:
            base, size = node.regs[0].addr, node.regs[0].size
            board["memory"]["flash"] = {"base": base, "size": size, "writable": False, "persistent": True}
            if series not in ("f7", "h7"):  # they have the ITCM at 0
                board["alias"]["boot"] = {"base": 0, "target": base, "size": size}
            board["peripheral"]["flash_array"] = {"type": "stm32-flash-array", "base": base, "size": size}
    for name in ABSENT.get(chip_name(edt), ()):
        board["peripheral"].pop(name, None)
    rcc = board["peripheral"].setdefault("rcc", {})
    for label, key in (("clk_hse", "hse_hz"), ("clk_lse", "lse_hz")):
        node = edt.label2node.get(label)
        # Switched off, it may still be on the board: Zephyr's port doesn't use it.
        if node and node.status == "okay":
            rcc[key] = node.props["clock-frequency"].val
    names = {"sram0": "sram", "ccm0": "ccm", "backup_sram": "backup_sram", "itcm": "itcm", "dtcm": "dtcm", "sram4": "sram4"}
    for label, name in names.items():
        if (node := edt.label2node.get(label)) and node.regs:
            board["memory"][name] = {"base": node.regs[0].addr, "size": sum(r.size for r in node.regs)}
    if (rng := board["peripheral"].get("flash")) and "flash" in board["memory"]:
        rng["size_kb"] = board["memory"]["flash"]["size"] // 1024
    if eeprom := edt.label2node.get("eeprom"):
        board["memory"]["eeprom"] = {"base": eeprom.regs[0].addr, "size": eeprom.regs[0].size, "writable": False, "persistent": True}
    cpu = next((n for n in edt.nodes if n.path.startswith("/cpus/cpu@")), None)
    core = next((c for c in (cpu.compats if cpu else []) if c.startswith("arm,cortex-m")), "arm,cortex-m4f")
    board["core"] = {"type": core.removeprefix("arm,").removesuffix("f").replace("+", "plus"), "fpu": core.endswith("f")}
    if board["core"]["type"] == "cortex-m7":  # of which it says nothing
        del board["core"]["fpu"]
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
    return next((c.removeprefix("st,") for c in compats if re.fullmatch(r"st,stm32[a-z0-9]{4}", c)), None) or nordic_chip(edt)


def chip_file(edt, board):
    """The shipped file of this chip, or of the most similar one of its series, and whether it is this chip's."""
    def difference(path):
        known = load_board(path)
        ours = {(name, part.get("base")) for name, part in board["peripheral"].items()}
        theirs = {(name, part["base"]) for name, part in known["peripheral"].items() if part["type"] in DESCRIBED}
        sizes = [abs(known["memory"][name]["size"] - board["memory"][name]["size"]) for name in ("flash", "sram") if name in board["memory"]]
        return len(ours ^ theirs), sizes, path.stem

    files = [path for boards in BOARDS for path in boards.glob("chips/*.toml")]
    for name, exact in ((chip_name(edt), True), (f"stm32{series_of(edt)}", False)):
        if found := [path for path in files if name and path.stem.startswith(name)]:
            return min(found, key=difference), exact
    return None, False


def show(key, value):
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return f"0x{value:08X}" if key in ("base", "target", "size", "first") else f"{value:_}" if value > 9999 else str(value)
    return f"[{', '.join(map(str, value))}]" if isinstance(value, list) else f'"{value}"'


def with_radio_memory(board, known):
    """On a WB the devicetree leaves out the flash and SRAM that the radio core's firmware takes.

    So the board file may give the memories more room than the devicetree, and nothing else:
    where they are, and that all parts of the flash agree on its size, is still compared.
    """
    flash, sram = (max(board["memory"][name]["size"], known["memory"][name]["size"]) for name in ("flash", "sram"))
    board["memory"]["flash"]["size"] = board["alias"]["boot"]["size"] = board["peripheral"]["flash_array"]["size"] = flash
    board["peripheral"]["flash"]["size_kb"] = flash // 1024
    board["memory"]["sram"]["size"] = sram
    return board


DEFAULTS = {"writable": True, "persistent": False, "fpu": False, "priority_bits": 2}


def agrees(kind, key, value, have):
    """Whether the entry `have` of a board file says what the devicetree does, or as much."""
    known = have.get(key, DEFAULTS.get(key))
    if key == "irqs" and have.get("type") == "nrf-nvmc" and known is None:
        return True  # the devicetree gives it one, and the chip doesn't
    if key == "irqs" and len(value) == 1:
        return set(known or []) == set(value)  # one for several signals
    if key == "size" and have.get("type") == "stm32-flash-array":
        return known == value  # memory that it programs, not a range of registers
    if key == "size" and kind == "peripheral" and known is not None:
        return known <= max(value, 0x400) or kind_size(have)
    if key == "cs":
        return set(value.split()) <= set(str(known or "").split())
    return known == value


def differences(board, known):
    """What `board` says that `known` doesn't."""
    found = {"core": {key: value for key, value in board["core"].items() if not agrees("core", key, value, known["core"])}}
    for kind in ("memory", "alias", "peripheral"):
        found[kind] = {}
        for name, entry in board.get(kind, {}).items():
            have = known[kind].get(name, {})
            if more := {key: value for key, value in entry.items() if not agrees(kind, key, value, have)}:
                found[kind][name] = more
    return found


def like_its_siblings(part, known):
    """`part` with what all others of its type have in `known`, such as the family's layout."""
    siblings = [other for other in known["peripheral"].values() if other["type"] == part["type"]]
    own = {"base", "size", "irqs", "clock", "cs", "internal"} | ({"triggers"} if part["type"] == "stm32-timer" else set())
    common = {key: value for key, value in (siblings[0] if siblings else {}).items()
              if key not in own and not key.startswith("reset_") and all(other.get(key) == value for other in siblings)}
    return common | part


def fitted(board, known):
    """What follows from this chip's memories and parts, which the devicetree has, for parts of `known` that it hasn't."""
    size = board["memory"].get("sram", {}).get("size")
    pwr = known["peripheral"].get("pwr", {})
    if size and size != known["memory"]["sram"]["size"] and len(pwr.get("sram", "").split()) == 1:
        board["peripheral"].setdefault("pwr", {})["sram"] = f"{pwr['sram'].split(':')[0]}:0x{size:x}"
    if "wakeup" in pwr:  # not by pins of ports that this chip lacks
        pins = [pin if pin.split(".")[0] in board["peripheral"] else "-" for pin in pwr["wakeup"].split()]
        board["peripheral"].setdefault("pwr", {})["wakeup"] = " ".join(pins)
    if known["peripheral"].get("rcc", {}).get("family") == "l4" and "i2c4" in board["peripheral"]:
        board["peripheral"]["rcc"]["ccipr2"] = True
    if "device_info" in known["peripheral"] and "flash" in board["memory"]:
        board["peripheral"]["device_info"] = {"flash_kb": board["memory"]["flash"]["size"] // 1024}
    return board


def lost_aliases(board, known):
    """The aliases of `known` whose target isn't in one of this chip's memories."""
    memories = [entry | board["memory"].get(name, {}) for name, entry in (known["memory"] | board["memory"]).items()]
    def is_there(alias):
        return any(m["base"] <= alias["target"] and alias["target"] + alias["size"] <= m["base"] + m["size"] for m in memories)
    return [name for name, alias in known["alias"].items() if not is_there(alias | board["alias"].get(name, {}))]


def write(board, include, exact, chip, source):
    lines = [f"# From {source}, by costar's tools/boards/from_devicetree.py"]
    if include:
        known = load_board(include)
        if exact and chip.startswith("stm32wb"):
            board = with_radio_memory(board, known)
        absent = [] if exact else [name for name, part in known["peripheral"].items()
                                   if part["type"] in DESCRIBED and name not in board["peripheral"]]
        lost = [] if exact else lost_aliases(board, known)
        board = differences(fitted(board, known), known)
        if not exact:
            added = [name for name in board["peripheral"] if name not in known["peripheral"]]
            lines += ["#", f"# There is no file for the {chip}: this starts from the most similar one, {include.stem}.",
                      "# Compare with the reference manual: DMA requests, the timers' triggers, the ADC's triggers and internal",
                      "# channels, RCC's limits and PLLs, other addresses of the memories, and the interrupts of rcc, exti and rtc."]
            for name in added:
                board["peripheral"][name] = like_its_siblings(board["peripheral"][name], known)
            if added:
                lines.append(f"# Parts that {include.stem} lacks, without what the devicetree doesn't know: {', '.join(added)}.")
            if lost:
                lines.append(f"# Aliases of {include.stem} left out, as this chip has less memory: {', '.join(lost)}.")
        lines.append(f'include = "{include}"')
        board["peripheral"] |= {name: {"remove": True} for name in absent}
        board["alias"] |= {name: {"remove": True} for name in lost}
    else:
        lines += ["#", "# There is no file for a chip of this series, so what the devicetree doesn't know is missing: rcc's max_hclk_mhz",
                  "# and PLLs, the DMA's requests, the timers' channels, bits, triggers and advanced, reset values, and the",
                  "# types stm32-dbgmcu and stm32-device-info.  See the shipped chips."]
    if board.get("core"):
        lines += ["", "[core]"] + [f"{key} = {show(key, value)}" for key, value in board["core"].items()]
    for kind in ("memory", "alias", "peripheral"):
        for name, entry in board.get(kind, {}).items():
            lines += ["", f"[{kind}.{name}]"] + [f"{key} = {show(key, value)}" for key, value in entry.items()]
    return "\n".join(lines) + "\n"


def check(board, chip, file):
    """What the devicetree says and the board file contradicts, one line each."""
    known = load_board(file)
    if chip.startswith("stm32wb"):
        board = with_radio_memory(board, known)
    problems = []
    for kind in ("core", "memory", "alias", "peripheral"):
        for name, entry in ({"": board["core"]} if kind == "core" else board.get(kind, {})).items():
            where = f"[{kind}{'.' * bool(name)}{name}]"
            have = known["core"] if kind == "core" else known[kind].get(name)
            if have is None:
                problems.append(f"{where} is missing")
                continue
            for key, value in entry.items():
                if not agrees(kind, key, value, have):
                    known_value = have.get(key, DEFAULTS.get(key))
                    problems.append(f"{where} {key}: the devicetree says {show(key, value)}, the board file {known_value!r}")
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
        problems = check(board, chip_name(edt), arguments.check)
        print("\n".join(problems) or f"{arguments.check} agrees with the devicetree")
        return 1 if problems else 0
    include, exact = chip_file(edt, board)
    print(write(board, include, exact, chip_name(edt), arguments.build), end="")
    return 0


if __name__ == "__main__":
    sys.exit(main())

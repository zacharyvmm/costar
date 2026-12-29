#!/usr/bin/env python3
"""What a vendor's CMSIS-SVD file says about a chip's registers.

    svd.py CHIP.svd PART [REGISTER]    # a part's registers, offsets and reset values
    svd.py CHIP.svd --names TRACE      # name the addresses in a trace or log
    svd.py CHIP.svd --check DUMP       # compare costar's models with it

DUMP is the output of costar's costar_dump_registers for a board: one line
"<part> <base> <offset> <name> <reset value>" per register.  Registers that only
one side has, other names and other reset values are printed, and the exit
status is 1, except for those listed in KNOWN with the reason.

SVD files come from the chip's vendor and are not part of costar.
"""

import argparse
import re
import sys
import xml.etree.ElementTree as ElementTree

# Where ST's SVD files and its reference manuals disagree, the manual is right.
# (part, register) patterns -> why
KNOWN = [
    (r"rcc", r"CR", "the HSI calibration bits and HSIRDY differ from chip to chip"),
    (r"rcc", r".*LPENR", "the SVDs of all F4 chips give the F405's values"),
    (r"dbgmcu", r"IDCODE", "the SVDs of all F4 chips give one that no chip has"),
    (r"flash", r"OPTCR1?|CR", "option bytes as shipped; the SVD gives other bits"),
    (r"pwr", r"CR", "the regulator's reset scale (VOS) is missing in some SVDs"),
    (r"tim\d+", r"ARR", "the counter reloads from all ones after reset"),
    (r"u?s?art\d", r"SR", "TC and TXE are bits 6 and 7, not 22 and 23"),
    (r"uart\d", r"GTPR", "the UARTs have the IrDA prescaler"),
    (r"spi\d", r"I2SPR", "RM0090: 0x0002"),
    (r"sdio", r"FIFO", "one register in the SVD, 32 addresses in the manual"),
    (r"can1", r"BTR", "RM0090: 0x01230000"),
    (r"can2", r"BTR|F.*", "CAN2 has no filter registers: it uses CAN1's"),
    (r"i2c\d", r"FLTR", "missing in some SVDs"),
    (r"syscfg", r"CFGR", "missing in the F446's"),
    (r"rcc", r"DCKCFGR", "missing in the F401's and F411's (it has TIMPRE)"),
    (r"eth", r"MACRWUFFR", "missing in the SVDs"),
    (r"eth", r"MACA0HR|DMABMR", "typing errors: MO is bit 31, and 0x2101 would be a burst length of 33"),
    (r"gpio[ab]", r"OSPEEDR", "PA13's reset speed is missing in the SVDs"),
    (r"usb_otg_[fh]s", r"HFIR|HFNUM|HPTXSTS|HAINT(MSK)?|HC(CHAR|SPLT|INT|INTMSK|TSIZ|DMA)\d+", "host mode has no model"),
    (r"usb_otg_[fh]s", r"GOTGCTL|GRSTCTL|GUSBCFG|CID|DIEPTXF\d+|D[IO]EPCTL\d+|D[IO]EPINT\d+",
     "the SVDs have an earlier core's reset values, and only the endpoints that a chip has"),
    (r"usb_otg_[fh]s", r"GRXSTSP|GI2CCTL|GSNPSID|GHWCFG\d|GLPMCFG|GDFIFOCFG|DTHRCTL|DEACHINT(MSK)?|D[IO]EPEACHMSK1|"
                       r"D[IO]EP(DMA|TSIZ)\d+|DTXFSTS\d+", "of the core, whether or not a chip's SVD lists them"),
    # Raspberry Pi's RP2040: what the SVD leaves at 0, and the datasheet's text has
    (r"sysinfo", r"PLATFORM", "1 on FPGAs, 2 on chips"),
    (r"busctrl", r"BUS_PRIORITY_ACK", "set as soon as the priorities are in effect"),
    (r"rosc", r"DIV", "0xaa0 and a divider of 16"),
    (r"vreg", r"CHIP_RESET", "says that the last reset was from power-on"),
    (r"dma", r"N_CHANNELS", "12"),
    (r"clocks", r"CLK_PERI_DIV", "reads as 0, and the Pico SDK reads it"),
    (r"usb", r".*", "has no model: firmware can only leave it off"),
    (r"pio\d", r"DBG_CFGINFO", "32 instructions, 4 state machines, FIFOs of 4"),
    # Nordic's nRF52840
    (r".*", r"INTEN", "INTENSET and INTENCLR show it; the SVD lists it for a few parts"),
    (r"clock", r"RAM\.POWER(SET|CLR)\[\d\]", "reads as RAM.POWER does"),
    (r"clock", r"FORCEPROTECT|DISABLE", "the debugger's access protection, which has no effect"),
    (r"comp", r"ISOURCE", "of the nRF52832"),
    (r"nvmc", r"READY(NEXT)?", "computed when it is read"),
    (r"nvmc", r"ERASEPCR0", "an old register that the SVD leaves out"),
    (r"radio", r"RSSISAMPLE", "the product specification: 0x7F"),
    (r"serial\d", r"PSEL\[\d\]", "what each of the four is depends on ENABLE"),
    (r"serial[23]", r".*", "SPIM2 and SPIM3 share the model of those that are TWIs too"),
    (r"temp", r"[ABT]\[\d\]", "the coefficients, which the model doesn't use, differ between the chips"),
    (r"timer[012]", r".*\[[45]\]", "these have four compare registers"),
    (r"usbd", r"0x80[04]", "without a name: drivers write them for an erratum"),
    (r"uart1", r"RXD|TXD|TASKS_SUSPEND", "UARTE1 shares the model of UARTE0, which is a UART too"),
]
# The same register under another name.
SAME_NAME = [
    (r"^(MEMRM)$", "MEMRMP"),
    (r"^BKP(\d+)R$", r"BKP\1R"),
    (r"_Output|_Input", ""),
    (r"^DBGMCU_", ""),
    (r"^([A-Z_]+)(\[\d+\])(\.\w+)$", r"\1\3\2"),  # an array of clusters: CH[3].PSELP is CH.PSELP[3]
    (r"^(OTG_)?[FH]S_", ""),
    (r"^(GRXSTS[RP])_(Device|Host)$", r"\1"),
    (r"^GNPTXSTS$", "HNPTXSTS"),
    (r"^PCGCR$", "PCGCCTL"),
    (r"^SETUP\[\d\]$|^BMREQUESTTYPE$|^BREQUEST$|^W(VALUE|INDEX|LENGTH)[LH]$", "SETUP"),
    (r"^EP(IN|OUT)(\.\w+)\[8\]$", r"ISO\1\2"),
    (r"^PSEL\.IO\[(\d)\]$", r"PSEL.IO\1"),
]


def number(text, otherwise=0):
    """SVD numbers: 0x1F, #101, or decimal with leading zeros."""
    text = (text or "").strip()
    if not text:
        return otherwise
    if text.startswith("#"):
        return int(text[1:], 2)
    return int(text, 16) if text.lower().startswith("0x") else int(text)


def registers_of(element, base=0, prefix=""):
    """(offset, name, reset value) of the registers in an element, also those in
    its clusters ("PSEL.TXD") and arrays ("CC[2]")."""
    for item in element if element is not None else ():
        if item.tag not in ("register", "cluster"):
            continue
        for index in range(number(item.findtext("dim"), 1)):
            name = prefix + item.findtext("name").replace("%s", str(index))
            offset = base + number(item.findtext("addressOffset")) + index * number(item.findtext("dimIncrement"))
            if item.tag == "register":
                yield offset, name, number(item.findtext("resetValue"))
            else:
                yield from registers_of(item, offset, name + ".")


class Svd:
    def __init__(self, path):
        self.parts = {}  # name -> (base, {offset: (name, reset)})
        root = ElementTree.parse(path).getroot()
        elements = {p.findtext("name"): p for p in root.iter("peripheral")}
        for name, element in elements.items():
            source = elements.get(element.get("derivedFrom"), element)
            base = number(element.findtext("baseAddress"))
            registers = {}
            for offset, name_, reset in registers_of(source.find("registers")):
                # A register with several modes comes several times: the first is enough.
                registers.setdefault(offset, (name_, reset))
            self.parts[name] = (base, registers)

    def register_at(self, address):
        """("USART2", "CR1") or None."""
        inside = [(base, name) for name, (base, _) in self.parts.items() if base <= address < base + 0x400]
        for base, name in sorted(inside, reverse=True):
            if register := self.parts[name][1].get((address - base) & ~3):
                return name, register[0]
        return None


def show_part(svd, part, only):
    base, registers = svd.parts.get(part.upper(), (None, None))
    if registers is None:
        sys.exit(f"no part {part}; it has {', '.join(sorted(svd.parts))}")
    for offset, (name, reset) in sorted(registers.items()):
        if only in (None, name):
            print(f"0x{base + offset:08x}  0x{offset:03x}  {name:12}  0x{reset:08x}")


def name_addresses(svd, path):
    """Every 0x........ in peripheral space gets its register's name after it."""

    def named(match):
        found = svd.register_at(int(match[0], 16))
        return f"{match[0]} ({found[0]}.{found[1]})" if found else match[0]

    with open(path) as file:
        for line in file:
            print(re.sub(r"0x[4-5aAeE][0-9a-fA-F]{7}\b", named, line), end="")


def plain(name):
    for pattern, replacement in SAME_NAME:
        name = re.sub(pattern, replacement, name)
    return name


def known(part, register):
    return any(re.fullmatch(p, part) and re.fullmatch(r, register) for p, r, _ in KNOWN)


def check(svd, path):
    models = {}  # base -> (part, {offset: (name, reset)})
    with open(path) as file:
        for line in file:
            part, base, offset, name, reset = line.split()
            models.setdefault(int(base, 0), (part, {}))[1][int(offset, 0)] = (name, int(reset, 0))
    problems = 0
    for base, (part, registers) in models.items():
        # The SVD may split what costar has as one part (the Ethernet MAC), but not
        # all that follows is of this part (the nRF52840's P0 and P1).
        end = min([base + max(registers) + 4, *(other for other in models if other > base)])
        theirs = {}  # offset -> [(name, reset)], more than one if parts share the address, as Nordic's do
        for b, regs in svd.parts.values():
            if base <= b < end:
                for offset, register in regs.items():
                    theirs.setdefault(b - base + offset, []).append(register)
        if not theirs:
            print(f"{part}: the SVD has no such part")
            continue
        for offset in sorted(registers.keys() | theirs.keys()):
            ours, all_svds = registers.get(offset), theirs.get(offset, [])
            same_name = [svds for svds in all_svds if ours is not None and plain(ours[0]) == plain(svds[0])]
            svds = next(iter(same_name or all_svds), None)
            if ours is None:
                message = f"{part}: no register {svds[0]} at 0x{offset:03x}"
            elif svds is None:
                message = f"{part}.{ours[0]} at 0x{offset:03x} is not in the SVD"
            elif ours[1] != svds[1]:
                message = f"{part}.{ours[0]} resets to 0x{ours[1]:08x}, the SVD says 0x{svds[1]:08x}"
            elif plain(ours[0]) != plain(svds[0]):
                message = f"{part}.{ours[0]} at 0x{offset:03x} is called {svds[0]} in the SVD"
            else:
                continue
            if not known(part, plain((ours or svds)[0])):
                print(message)
                problems += 1
    return 1 if problems else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("svd")
    parser.add_argument("part", nargs="?")
    parser.add_argument("register", nargs="?")
    parser.add_argument("--names", metavar="TRACE")
    parser.add_argument("--check", metavar="DUMP")
    arguments = parser.parse_args()
    svd = Svd(arguments.svd)
    if arguments.names:
        name_addresses(svd, arguments.names)
    elif arguments.check:
        return check(svd, arguments.check)
    elif arguments.part:
        show_part(svd, arguments.part, arguments.register)
    else:
        print("\n".join(f"0x{base:08x}  {name}" for name, (base, _) in sorted(svd.parts.items(), key=lambda p: p[1][0])))
    return 0


if __name__ == "__main__":
    sys.exit(main())

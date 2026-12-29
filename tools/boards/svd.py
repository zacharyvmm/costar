#!/usr/bin/env python3
"""What a vendor's CMSIS-SVD file says about a chip's registers.

    svd.py CHIP.svd PART [REGISTER]    # a part's registers, offsets and reset values
    svd.py CHIP.svd --names TRACE      # name the addresses in a trace or log
    svd.py CHIP.svd --check DUMP       # compare costar's models with it

DUMP is the output of costar's costar_dump_registers for a board: one line
"<part> <base> <offset> <name> <reset value>" per register.  Registers that only
one side has, other names and other reset values are printed, and the exit
status is 1, except for those listed in KNOWN and KNOWN_IN with the reason.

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
# The same for the STM32 families beyond the F4: (chips, part, register) -> why
KNOWN_IN = [
    (r"G0", r".*", r"(\w+_)?(IP_)?(HWCFGR\d*|VERR|IPIDR|SIDR)",
     "ST's design identification, which no manual mentions"),
    (r"(F0|F3|L4)", r"adc\d", r"CR|CFGR2?|TR\d?",
     "the manuals: DEEPPWD and JQDIS are set, and the watchdogs' thresholds let all through"),
    (r"G4", r"adc[35]", r"CR",
     "the manual: 0x20000000"),
    (r"F1", r"bkp", r"DR(1[1-9]|[2-4]\d)",
     "of the high-density chips (RM0008: the others have 10)"),
    (r"F[01]", r"can1", r"MCR|MSR|TSR|FMR",
     "zero in the SVDs; the manuals' values are bxCAN's in all families"),
    (r"(F[013]|G|L|WB)", r"can1", r"F(1[4-9]|2\d)R\d",
     "of the chips with CAN2: the others have 14 filter banks"),
    (r"F0", r"crc", r"INIT|POL",
     "at another offset in the SVDs; POL is missing"),
    (r"L4", r"dac1", r"SHRR",
     "RM0351: 0x00010001"),
    (r"F0", r"dac1", r"DHR12[LR][D2]|DHR8R[D2]|DOR2",
     "missing in the SVDs: these have both channels"),
    (r"G4", r"dac\d", r"(DAC_)?(STR\d|STMODR)",
     "the sawtooth generator, which costar doesn't model"),
    (r"(F0|F3|G|L4)", r"dbgmcu", r"AP?B.*FZ.*",
     "which clocks stop with the core: each SVD has other names for them"),
    (r"F091", r"dma2|usart5", r"",
     "missing in the SVD"),
    (r"F091", r"dma1", r"CSELR",
     "missing in the SVD"),
    (r"F091", r"syscfg", r"CSR",
     "of other chips"),
    (r"(F3|G0)", r"dma2", r"(DMA_)?C(CR|NDTR|PAR|MAR)[67]",
     "DMA2 has five channels"),
    (r"G0B1", r"dmamux1", r"C\d+CR",
     "the SVD has the channels of the G071"),
    (r"F3", r"exti", r"(IMR|EMR|RTSR|FTSR|SWIER|PR)2",
     "at another offset in the SVD: ST's headers and RM0316 agree"),
    (r"G071", r"exti", r"[IE]MR[12]",
     "missing in the SVD"),
    (r"G", r"fdcan[23]", r"(FDCAN_)?CKDIV",
     "one register for all, in FDCAN1"),
    (r"(F[013]|G|L|WB)", r"flash", r"OBR|OPTR|WRP.*|PCROP.*|SEC[12]?R|ECC2R",
     "option bytes as shipped; the SVDs give other bits or names"),
    (r"L0", r"flash", r"SR",
     "RM0367: ENDHV and READY are set"),
    (r"(F3|L4)", r"gpio[a-h]", r"MODER|PUPDR",
     "the manuals: the L4's pins start analog, and PA15, PB3 and PB4 as the debugger's"),
    (r"L4x2", r"gpio[a-h]", r"BRR",
     "missing in the SVD"),
    (r"(G4|L4)", r"lptim\d", r"OR|CFGR2",
     "missing, or CFGR2 in its place"),
    (r"G071", r"adc1", r"CHSELR",
     "called CHSELRMOD0, after one of its two modes"),
    (r"L4x2", r"adc_common", r"",
     "missing in the SVD"),
    (r"L4", r"sdmmc1", r"FIFO",
     "one register in the SVD, 32 addresses in the manual"),
    (r"G", r"(lpu|u)s?art\d", r"ISR",
     "TXFE is set only with the FIFOs on; zero in the G4's"),
    (r"(G|L4)", r"pwr", r"CR1|SR2",
     "RM0444: 0x208 in all G0; the flash and the low-power regulator are ready (SR2)"),
    (r"G071", r"pwr", r"P[UD]CRE",
     "port E, which this chip doesn't have: they stay zero"),
    (r"(G|L4)", r"rcc", r"ICSCR|CSR|CRRCR|PLLCFGR|AHBENR|APB1ENR1",
     "calibration, the power-on reset's flags, and the clocks of the flash and the RTC's registers"),
    (r"(G|L)", r"rcc", r"\w*SMENR\d?",
     "every clock that ST's headers name goes on in sleep; the SVDs have some too many or too few"),
    (r"F0", r"rtc", r"WUTR|ALRMBR|ALRMBSSR|OR",
     "missing in the SVDs"),
    (r"F3", r"rtc", r"OR|BKP(1[6-9]|[23]\d)R",
     "of the F303xC; the xE has 16 backup registers"),
    (r"L0", r"rtc", r"DR|ISR|PRER|WUTR",
     "zero in the SVD"),
    (r"G0B1", r"crs", r"",
     "RM0444 and ST's header have it"),
    (r"G0B1", r"rtc", r"TR",
     "RM0444: 0"),
    (r"(F[013]|G|L|WB)", r"spi\d", r"CR[12]",
     "CR2 starts with 8 bits a frame (0x700), which the SVDs leave out or have in CR1"),
    (r"L4", r"spi\d", r"I2SCFGR",
     "these have no I2S; it stays zero"),
    (r"(F[013]|G|L|WB)", r"syscfg", r"CFGR\d|(COMP|OPAMP)\d_CSR|VREFBUF_.*|ITLINE\d+",
     "the comparators, amplifiers and VREFBUF are parts of their own; some registers are missing"),
    (r"(F3|G|L4)", r"tim\d+", r"(TIM\d+_)?(AF[12]|OR[123]?|TISEL|DTR2|CCR[2-6]|CCMR3.*|SMCR|RCR|BDTR)",
     "copied from timers of another kind; the break input is on after reset (BKINE)"),
    (r"F7x.", r"exti", r"(IMR|EMR|RTSR|FTSR|SWIER|PR)1", "without the 1, as there is one bank"),
    (r"F7x.", r"gpio.", r"BRR", "a port has none, by the manual and ST's header"),
    (r"F7x.", r"gpio.", r"OSPEEDR", "called GPIOB_OSPEEDR for all ports"),
    (r"F7x.", r"rcc", r"DCKCFGR[12]", "RM0410: 0, the SVD repeats PLLI2SCFGR's value"),
    (r"(F7x.|H7)", r"tim[18]", r"CCR6", "CRR6 is a typing error"),
    (r"F7x7", r"tim[18]", r"AF[12]", "RM0410: BKINE is 1 after a reset"),
    (r"F7x.", r"tim[23]", r"OR[12]", "RM0410: TIM2 has one option register, OR, and TIM3 none"),
    (r"F7x.", r"tim5", r"OR", "missing in the SVD"),
    (r"F7x.", r"tim1[034]", r"OR", "RM0410: only TIM11 has one"),
    (r"F7x.", r"tim1[0134]", r"SMCR", "RM0410: these timers of one channel have none"),
    (r"F7x.", r"iwdg", r"WINR", "RM0410: 0xFFF"),
    (r"F7x.", r"crc", r"INIT|POL", "RM0410: at 0x10 and 0x14, and neither is 0 after a reset"),
    (r"F7x.", r"sdmmc\d", r"FIFO", "one register in the SVD, 32 addresses in the manual"),
    (r"F7x.", r"can3", r"BTR|F(1[4-9]|2\d)R[12]", "14 filters, and RM0410: 0x01230000"),
    (r"F7x7", r"syscfg", r"CBR", "missing"),
    (r"F7x.", r"eth", r"MACRWUFFE?R", "a typing error"),
    (r"H7", r"rcc", r"HSICFGR|CSICFGR", "one register, ICSCR, in revision Y; the models are of revision V"),
    (r"H7", r"flash", r"ACR_?|CR[12]|OPTCR_?|OPTSR_(CUR|PRG)_?|(PRAR|SCAR|WPSN)_(CUR|PRG)[12]|BOOT_(CUR|PRG)",
     "RM0433: locked, with the option bytes as shipped; 0 in the SVD"),
    (r"H7", r"flash", r"CRC[SE]ADD[12]|CRCDATA|ECC_FA[12]", "CRCSADD1R and so on in the SVD"),
    (r"H7", r"syscfg", r"PMCR", "RM0433: 0x0F000000, the analog switches are closed"),
    (r"H7", r"exti", r"(IMR|EMR|PR)[123]", "CPUIMR1 in the SVD, and RM0433 has the direct lines on after a reset"),
    (r"H7", r"gpioa", r"PUPDR", "RM0433: 0x64000000"),
    (r"H7", r"gpio[b-k]", r"MODER|OSPEEDR|PUPDR", "the SVD gives port A's for all"),
    (r"H7", r"tim([18]|1[567])", r"AF1", "RM0433: BKINE is 1 after a reset"),
    (r"H7", r"tim[18]", r"AF2", "RM0433: BK2INE is 1 after a reset"),
    (r"H7", r"tim12", r"CCMR2_Output|CCR[34]|DCR|DMAR|AF1", "the SVD gives it another timer's registers"),
    (r"H7", r"tim1[34]", r"CR2|SMCR|CCMR2_Output|CCR[234]|DCR|DMAR|AF1", "the SVD gives them another timer's registers"),
    (r"H7", r"adc\d", r"CR|CFGR|LTR1|HTR[123]", "of the F3's ADC in the SVD; the values are RM0433's"),
    (r"H7", r"adc3?_common", r"CDR2", "of dual mode, which isn't modelled"),
    (r"H7", r"crc", r"INIT|POL", "at 0x10 and 0x14 in RM0433, and not 0 after a reset"),
    (r"H7", r"iwdg", r"WINR", "RM0433: 0xFFF"),
    (r"H7", r"fdcan\d", r"(FD)?CAN_T(T\w+|UR(CF|NA))", "time-triggered CAN isn't modelled"),
    (r"H7", r"fdcan\d", r"CREL|ENDN|DBTP|CCCR|NBTP|TOCC|TOCV|PSR|XIDAM", "0 in the SVD, RM0433 has values"),
    (r"H7", r"fdcan_ccu", r"CCFG|CSTAT", "0 in the SVD, RM0433 has values"),
    (r"H7", r"sdmmc\d", r"FIFO|VER|ID", "one FIFO register in the SVD, 16 addresses in the manual, which has no ID"),
    (r"H7", r"sdmmc\d", r"RESPCMD", "RM0433: 0"),
    (r"H7", r"eth", r"MACHWF0R|MACARPAR|DMACSFCSR", "missing or elsewhere: these are where ST's header has them"),
    (r"F7x7", r"adc_common", r"", "missing in the SVD"),
    (r"F7x.", r"rcc", r"PLLSAICFGR", "RM0410: 0x24003000"),
    (r"H7", r"lpuart1", r"GTPR|RTOR", "of a USART: an LPUART has neither"),
    (r"H7", r"exti", r"D3PCR3L", "in ST's header, not in the SVD"),
    (r"(F7x7|H7)", r"dbgmcu", r"", "missing in the SVD"),
]
# The same register under another name.
SAME_NAME = [
    (r"^(MEMRM)$", "MEMRMP"),
    (r"^BKP(\d+)R$", r"BKP\1R"),
    (r"_Output|_Input", ""),
    (r"^(ADC|CAN|CRC|DAC|DBG|DBGMCU|DMA|DMAMUX|FDCAN|FLASH|I2C|IWDG|LPTIM|LPUART|PWR|RCC|RTC|SPI|SYSCFG|TAMP"
     r"|TIM\d+|USART|WWDG)_", ""),
    (r"(_FIFO)?_(EN|DIS)ABLED$|_(ALTERNATE\d*|INPUT|OUTPUT)$", ""),
    (r"^(IMR|EMR|RTSR|FTSR|SWIER|PR)$", r"\g<1>1"),  # of an EXTI with one bank
    (r"^TAFCR$", "TAMPCR"),
    (r"^OR1$", "OR"),
    (r"^SWTRGR$", "SWTRIGR"),
    (r"^([A-Z_]+)(\[\d+\])(\.\w+)$", r"\1\3\2"),  # an array of clusters: CH[3].PSELP is CH.PSELP[3]
    (r"^(OTG_)?[FH]S_", ""),
    (r"^(GRXSTS[RP])_(Device|Host)$", r"\1"),
    (r"^GNPTXSTS$", "HNPTXSTS"),
    (r"^PCGCR$", "PCGCCTL"),
    (r"^SETUP\[\d\]$|^BMREQUESTTYPE$|^BREQUEST$|^W(VALUE|INDEX|LENGTH)[LH]$", "SETUP"),
    (r"^EP(IN|OUT)(\.\w+)\[8\]$", r"ISO\1\2"),
    (r"^PSEL\.IO\[(\d)\]$", r"PSEL.IO\1"),
    (r"^(MDMA|HSEM)_", ""),
    (r"^(ARG|CMD|RESP\d|ACKTIME|DLEN|MASK|STA|IDMABASE\d|IDMABSIZE|IDMACTRL)R$", r"\1"),  # SDMMC's
    (r"^DCNTR$", "DCOUNT"),
    (r"^C1(ICR|IER|ISR|MISR)$", r"\1"),  # HSEM's for the first core
    (r"^(MACL3A\d0)R$", r"\1"),
    (r"^CGFR$", "I2SCFGR"),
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
        self.name = root.findtext("name") or ""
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
        name = re.sub(pattern, replacement, name, flags=re.IGNORECASE)
    return name.upper()


def known(chip, part, register):
    """Whether KNOWN or KNOWN_IN tells of the difference; `chip` is the SVD's name."""
    rules = [(p, r) for p, r, _ in KNOWN]
    rules += [(p, r) for chips, p, r, _ in KNOWN_IN if re.match(f"STM32{chips}", chip)]
    return any(re.fullmatch(p, part) and re.fullmatch(r, register) for p, r in rules)


def check(svd, path):
    models = {}  # base -> (part, {offset: (name, reset)})
    with open(path) as file:
        for line in file:
            part, base, offset, name, reset = line.split()
            models.setdefault(int(base, 0), (part, {}))[1][int(offset, 0)] = (name, int(reset, 0))
    modelled = {base + offset for base, (_, registers) in models.items() for offset in registers}
    problems = 0
    for base, (part, registers) in models.items():
        # The SVD may split what costar has as one part (the Ethernet MAC) or have as one
        # what costar splits (the ADCs' common registers), but not all that follows is of
        # this part (the nRF52840's P0 and P1).
        end = min([base + max(registers) + 4, *(other for other in models if other > base)])
        theirs = {}  # offset -> [(name, reset)], more than one if parts share the address, as Nordic's do
        for b, regs in svd.parts.values():
            for offset, register in regs.items():
                in_model = b + offset - base in registers
                if in_model or (base <= b < end and b + offset not in modelled):
                    theirs.setdefault(b + offset - base, []).append(register)
        if not theirs:
            if not known(svd.name, part, ""):
                print(f"{part}: the SVD has no such part")
                problems += 1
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
            name = (ours or svds)[0]
            if not known(svd.name, part, name) and not known(svd.name, part, plain(name)):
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

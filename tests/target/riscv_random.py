#!/usr/bin/env python3
"""Runs random RISC-V programs on costar's core and on QEMU, and compares them.

  riscv_random.py --run COSTAR_RUN_ELF --qemu QEMU_SYSTEM_RISCV32 --out DIR [--seed N] [--rounds N] [--streams N]
  riscv_random.py --qemu QEMU_SYSTEM_RISCV32 --out DIR --corpus FILE   (writes FILE.elf and FILE.expected)

A program is a sequence of streams of 40 random instructions: valid ones of all
extensions, with operands that are likely to be special, and words that only
look like instructions.  Exceptions are logged and skipped.  After each stream
the program saves all registers; those records, the log and the memory it wrote
must be the same on both.  riscv_replay_test.cpp runs the committed corpus,
which has one hash per record, without QEMU.

With --time the programs busy-wait, sleep and are interrupted by the CLINT's
timer instead, and log mtime, mcycle and where each interrupt came.  QEMU runs
them with `-icount shift=0,sleep=off`, which makes it count time as costar does: one
instruction a nanosecond.

Exits with 77 (skipped) without QEMU, 1 if something differs.
"""
import argparse
import json
import pathlib
import random
import shutil
import struct
import subprocess
import sys

ISA = "rv32imafdc_zicsr_zifencei_zba_zbb_zbc_zbs_zbkb_zcb_zicond"
QEMU_CPU = "rv32i,pmp=on,u=on,m=on,a=on,f=on,d=on,c=on," + ",".join(
    f"{name}=on" for name in "zicsr zifencei zba zbb zbc zbs zbkb zca zcf zcd zcb zicond".split())

BASE = 0x8000_0000
HANDLER, AREA, STREAMS = BASE + 0x400, BASE + 0x800, BASE + 0x2000
WINDOW = BASE + 0x1000  # sp points to its middle
LOG, RECORDS = BASE + 0x20_0000, BASE + 0x30_0000
WINDOW_SIZE, RECORD_SIZE, LOG_ENTRY = 0x1000, 0x184, 12
FINISHER = 0x10_0000
SP = 2

MCAUSE, MEPC, MTVAL, MSCRATCH, MTVEC, MSTATUS = 0x342, 0x341, 0x343, 0x340, 0x305, 0x300


def r(opcode, funct3, funct7, rd, rs1, rs2):
    return funct7 << 25 | rs2 << 20 | rs1 << 15 | funct3 << 12 | rd << 7 | opcode


def i(opcode, funct3, rd, rs1, imm):
    return (imm & 0xFFF) << 20 | rs1 << 15 | funct3 << 12 | rd << 7 | opcode


def s(opcode, funct3, rs2, rs1, imm):
    return (imm >> 5 & 0x7F) << 25 | rs2 << 20 | rs1 << 15 | funct3 << 12 | (imm & 0x1F) << 7 | opcode


def b(funct3, rs1, rs2, offset):
    return ((offset >> 12 & 1) << 31 | (offset >> 5 & 0x3F) << 25 | rs2 << 20 | rs1 << 15 | funct3 << 12
            | (offset >> 1 & 0xF) << 8 | (offset >> 11 & 1) << 7 | 0x63)


def jal(rd, offset):
    return ((offset >> 20 & 1) << 31 | (offset >> 1 & 0x3FF) << 21 | (offset >> 11 & 1) << 20
            | (offset >> 12 & 0xFF) << 12 | rd << 7 | 0x6F)


def addi(rd, rs1, imm): return i(0x13, 0, rd, rs1, imm)
def lw(rd, base, offset): return i(0x03, 2, rd, base, offset)
def sw(value, base, offset): return s(0x23, 2, value, base, offset)
def csrrw(rd, csr, rs1): return i(0x73, 1, rd, rs1, csr)
def csrr(rd, csr): return i(0x73, 2, rd, 0, csr)


def li(rd, value):
    return [((value + 0x800) & 0xFFFF_F000) | rd << 7 | 0x37, addi(rd, rd, value)]


ECALL, MRET = 0x73, 0x3020_0073


def start_code():
    """Clears the registers too: QEMU's boot ROM leaves some set."""
    clear = [addi(x, 0, 0) for x in range(1, 32)] + [r(0x53, 0, 0x78, f, 0, 0) for f in range(32)]
    return [*li(5, HANDLER), csrrw(0, MTVEC, 5), *li(5, AREA), csrrw(0, MSCRATCH, 5), *li(5, 0x6000), csrrw(0, MSTATUS, 5), *clear,
            *li(SP, WINDOW + WINDOW_SIZE // 2), *li(5, STREAMS), i(0x67, 0, 0, 5, 0)]


def handler_code():
    """AREA: x5, x6, the next record, the end of the log."""
    log = [lw(6, 4, 12), sw(5, 6, 0), csrr(5, MEPC), sw(5, 6, 4), csrr(5, MTVAL), sw(5, 6, 8), addi(6, 6, LOG_ENTRY), sw(6, 4, 12),
           csrr(5, MEPC), i(0x03, 5, 6, 5, 0), i(0x13, 7, 6, 6, 3), addi(6, 6, -3), addi(5, 5, 2), b(1, 6, 0, 8), addi(5, 5, 2),
           csrrw(0, MEPC, 5), lw(5, 4, 0), lw(6, 4, 4), csrrw(4, MSCRATCH, 4), MRET]
    save = [lw(6, 4, 8), lw(5, 4, 12), sw(5, 6, 0)]
    save += [sw(x, 6, 4 * x) for x in range(1, 32) if x not in (4, 5, 6)]
    for x, get in ((4, csrr(5, MSCRATCH)), (5, lw(5, 4, 0)), (6, lw(5, 4, 4))):
        save += [get, sw(5, 6, 4 * x)]
    save += [s(0x27, 3, f, 6, 128 + 8 * f) for f in range(32)]
    save += [csrr(5, 0x003), sw(5, 6, 384), addi(6, 6, RECORD_SIZE), sw(6, 4, 8), csrr(5, MEPC), addi(5, 5, 4), csrrw(0, MEPC, 5),
             lw(5, 4, 0), lw(6, 4, 4), csrrw(4, MSCRATCH, 4), MRET]
    enter = [csrrw(4, MSCRATCH, 4), sw(5, 4, 0), sw(6, 4, 4), csrr(5, MCAUSE), addi(6, 0, 11), b(0, 5, 6, 4 + 4 * len(log))]
    return enter + log + save


SPECIAL_WORDS = [0, 1, 2, 0x7F, 0x80, 0xFF, 0x7FFF, 0x8000, 0xFFFF, 0x7FFF_FFFF, 0x8000_0000, 0xFFFF_FFFF, 0xFFFF_FFFE, 0x5555_5555]
SPECIAL_SINGLES = [0, 0x8000_0000, 1, 0x807F_FFFF, 0x0080_0000, 0x7F7F_FFFF, 0x7F80_0000, 0xFF80_0000, 0x7FC0_0000, 0x7F80_0001,
                   0x3F80_0000, 0xBF80_0000, 0x3F80_0001, 0x4F00_0000, 0xCF00_0000, 0x4F7F_FFFF, 0x3F00_0000, 0x0080_0001]
SPECIAL_DOUBLES = [0, 1 << 63, 1, 0x800F_FFFF_FFFF_FFFF, 0x0010_0000_0000_0000, 0x7FEF_FFFF_FFFF_FFFF, 0x7FF0_0000_0000_0000,
                   0xFFF0_0000_0000_0000, 0x7FF8_0000_0000_0000, 0x7FF0_0000_0000_0001, 0x3FF0_0000_0000_0000, 0x3FF0_0000_0000_0001,
                   0x41DF_FFFF_FFC0_0000, 0xC1E0_0000_0000_0000, 0x41EF_FFFF_FFE0_0000, 0x3810_0000_0000_0000, 0x36A0_0000_0000_0000,
                   0x47EF_FFFF_E000_0000, 0x3FE0_0000_0000_0000]


class Generator:
    def __init__(self, seed):
        self.random = random.Random(seed)
        self.code = bytearray()

    def emit(self, *words):
        for word in words:
            self.code += struct.pack("<I", word)

    def half(self, bits):
        self.code += struct.pack("<H", bits)

    def x(self):
        """A register that may be written."""
        return self.random.choice([n for n in range(32) if n != SP])

    def any(self):
        return self.random.randrange(32)

    def bits(self, count):
        return self.random.getrandbits(count)

    def word(self):
        value = self.random.choice(SPECIAL_WORDS) if self.random.random() < 0.4 else self.bits(32)
        return (value + self.random.choice([0, 0, 0, 1, -1])) & 0xFFFF_FFFF

    def offset(self, alignment=1):
        """From sp, inside the window."""
        limit = WINDOW_SIZE // 2 - 16
        return self.random.randrange(-limit, limit) // alignment * alignment

    # ── Operands ──────────────────────────────────────────────────────

    def seed_integer(self):
        self.emit(*li(self.x(), self.word()))

    def seed_float(self):
        """Special and random numbers, and singles that aren't boxed, through memory."""
        kind = self.random.random()
        if kind < 0.45:
            single = self.random.choice(SPECIAL_SINGLES) if self.random.random() < 0.6 else self.bits(32)
            value = 0xFFFF_FFFF << 32 | single
        elif kind < 0.9:
            value = self.random.choice(SPECIAL_DOUBLES) if self.random.random() < 0.6 else self.bits(64)
        else:
            value = self.bits(64)
        temporary, slot = self.x() or 1, self.offset(8)
        for half in (0, 1):
            self.emit(*li(temporary, value >> 32 * half & 0xFFFF_FFFF), sw(temporary, SP, slot + 4 * half))
        self.emit(i(0x07, 3, self.any(), SP, slot))

    # ── Instructions ──────────────────────────────────────────────────

    def operation(self):
        """Any OP, OP-IMM or OP-FP word, half of them with a funct7 that is used."""
        opcode = self.random.choice([0x33, 0x33, 0x13, 0x53, 0x53, 0x53])
        used = {0x33: [0, 0x20, 1, 4, 5, 7, 0x10, 0x14, 0x24, 0x30, 0x34], 0x13: [0, 0x20, 0x14, 0x24, 0x30, 0x34],
                0x53: [0, 1, 4, 5, 8, 9, 0xC, 0xD, 0x10, 0x11, 0x14, 0x15, 0x20, 0x21, 0x2C, 0x2D, 0x50, 0x51, 0x60, 0x61, 0x68, 0x69,
                       0x70, 0x71, 0x78]}
        funct7 = self.random.choice(used[opcode]) if self.random.random() < 0.9 else self.bits(7)
        second = self.random.choice([0, 1]) if opcode == 0x53 and funct7 >= 0x20 and self.random.random() < 0.7 else self.any()
        if opcode == 0x13 and funct7 == 0x30 and self.random.random() < 0.6:
            second = self.random.randrange(8)
        rounding = self.random.choice([0, 1, 2, 3, 4, 7, 7, self.bits(3)])
        self.emit(r(opcode, rounding if opcode == 0x53 else self.bits(3), funct7, self.x(), self.any(), second))

    def immediate(self):
        if self.random.random() < 0.2:
            self.emit(self.bits(20) << 12 | self.x() << 7 | self.random.choice([0x17, 0x37]))
        else:
            self.emit(i(0x13, self.random.choice([0, 2, 3, 4, 6, 7]), self.x(), self.any(), self.bits(12)))

    def fused(self):
        """A multiply-add; format 2 and 3 don't exist."""
        rounding = self.random.choice([0, 1, 2, 3, 4, 7, 7, self.bits(3)])
        funct7 = self.any() << 2 | self.random.choice([0, 0, 0, 0, 1, 1, 1, 1, 2, 3])
        self.emit(r(self.random.choice([0x43, 0x47, 0x4B, 0x4F]), rounding, funct7, self.any(), self.any(), self.any()))

    def memory(self):
        opcode = self.random.choice([0x03, 0x23, 0x07, 0x27])
        funct3 = self.random.choice({0x03: [0, 1, 2, 4, 5, 3], 0x23: [0, 1, 2, 3], 0x07: [2, 3, 1], 0x27: [2, 3, 0]}[opcode])
        offset = self.offset(self.random.choice([1, 4, 8]))
        if opcode in (0x03, 0x07):
            self.emit(i(opcode, funct3, self.x(), SP, offset))
        else:
            self.emit(s(opcode, funct3, self.any(), SP, offset))

    def atomic(self):
        """Aligned: QEMU raises the wrong exception for a misaligned AMO, load address misaligned."""
        address = self.x() or 1
        self.emit(addi(address, SP, self.offset(4)))
        used = [0, 1, 4, 8, 0xC, 0x10, 0x14, 0x18, 0x1C, 2, 3]
        funct5 = self.random.choice(used) if self.random.random() < 0.95 else self.bits(5)
        second = 0 if funct5 == 2 and self.random.random() < 0.9 else self.any()
        if funct5 == 2:  # and its SC
            self.emit(r(0x2F, 2, funct5 << 2, self.random.choice([n for n in range(1, 32) if n not in (SP, address)]), address, second))
            funct5, second = 3, self.any()
        self.emit(r(0x2F, 2, funct5 << 2 | self.bits(2), self.x(), address, second))

    def control(self):
        """Over at most three instructions of two words each."""
        kind = self.random.randrange(5)
        skipped = Generator(self.bits(64))
        for _ in range(self.random.randrange(1, 4)):
            self.random.choice([skipped.immediate, skipped.operation])()
        size = len(skipped.code)
        if kind < 3:
            self.emit(b(self.bits(3), self.any(), self.any(), 4 + size))
        elif kind == 3:
            self.emit(jal(self.x(), 4 + size))
        else:
            target = self.x() or 1
            self.emit(0x17 | target << 7, i(0x67, 0, self.x(), target, 8 + size + self.bits(1)))
        self.code += skipped.code

    def float_state(self):
        csr = self.random.choice([1, 2, 3])
        if self.random.random() < 0.5:
            self.emit(i(0x73, self.random.choice([5, 6, 7]), self.x(), self.bits(5), csr))
        else:
            value = self.x() or 1
            self.emit(addi(value, 0, self.random.randrange(5) << 5 | self.bits(5)), i(0x73, self.random.choice([1, 2, 3]), self.x(), value, csr))

    def compressed(self):
        """A random halfword, unless it would write sp, jump, or use an unknown address."""
        while True:
            bits = self.bits(16)
            quadrant, funct3, rd = bits & 3, bits >> 13, bits >> 7 & 31
            if quadrant == 3 or bits == 0:
                continue
            if quadrant == 0:
                if funct3 == 0:
                    break  # c.addi4spn
                base = 8 + (bits >> 7 & 7)
                self.emit(addi(base, SP, self.offset(8) // 2))
                break
            jumps = quadrant == 1 and funct3 in (1, 5, 6, 7)
            jumps = jumps or quadrant == 2 and funct3 == 4 and (bits >> 2 & 31) == 0 and rd != 0
            writes_sp = rd == SP and (quadrant == 1 and funct3 < 4 or quadrant == 2 and funct3 in (0, 2, 4))
            if not jumps and not writes_sp:
                break
        self.half(bits)

    def stream(self):
        for _ in range(3):
            self.seed_integer()
        for _ in range(3):
            self.seed_float()
        kinds = [self.operation] * 9 + [self.compressed] * 6 + [self.immediate, self.memory, self.memory, self.fused, self.fused,
                                                               self.atomic, self.control, self.control, self.float_state]
        for _ in range(40):
            self.random.choice(kinds)()
        if len(self.code) % 4 != 0:
            self.half(0x0001)  # c.nop
        self.emit(ECALL)


def program(seed, streams):
    """The image from BASE on."""
    generator = Generator(seed)
    for _ in range(streams):
        generator.stream()
    generator.emit(*li(5, FINISHER), *li(6, 0x5555), sw(6, 5, 0), jal(0, 0))
    image = bytearray(STREAMS - BASE)
    for address, code in ((BASE, start_code()), (HANDLER, handler_code())):
        packed = struct.pack(f"<{len(code)}I", *code)
        image[address - BASE:address - BASE + len(packed)] = packed
    image[AREA - BASE + 8:AREA - BASE + 16] = struct.pack("<II", RECORDS, LOG)
    if STREAMS + len(generator.code) > LOG:
        raise ValueError("too many streams")
    return bytes(image + generator.code)


CLINT_COMPARE, CLINT_TIME = 0x0200_4000, 0x0200_BFF8
MCYCLE, MIE = 0xB00, 0x304
START_CYCLES = 15  # instructions before time_program() reads mcycle
TICK = 100  # of mtime, in nanoseconds


def time_program(seed, rounds, start=0):
    """`start` is what mcycle lacks to be the time.  x3 is the end of the log, x8 and x9 the CLINT's registers,
    x15 and x16 the mcycle and mtime it started with, x17 is `start`."""
    choose = random.Random(seed)
    x_log, x_compare, x_time = 3, 8, 9

    def log(*registers):
        return [sw(x, x_log, 4 * n) for n, x in enumerate(registers)] + [addi(x_log, x_log, 4 * len(registers))]

    def now(time, cycle):
        """Since the start."""
        return [lw(time, x_time, 0), csrr(cycle, MCYCLE), r(0x33, 0, 0x20, time, time, 16), r(0x33, 0, 0x20, cycle, cycle, 15)]

    handler = [csrr(10, MEPC), csrr(11, MCAUSE), *now(12, 13), sw(14, x_compare, 4), *log(10, 11, 12, 13), MRET]
    code = [*li(5, HANDLER), csrrw(0, MTVEC, 5), *li(x_log, LOG), *li(x_compare, CLINT_COMPARE), *li(x_time, CLINT_TIME),
            *li(17, AREA), lw(17, 17, 0), csrr(15, MCYCLE), lw(16, x_time, 0), *log(15), addi(14, 0, -1), sw(14, x_compare, 4), *li(5, 0x80), 
            csrrw(0, MIE, 5)]

    def busy_wait(loops):
        return [addi(5, 0, loops), addi(5, 5, -1), b(1, 5, 0, -4)]

    def awake():
        """Starts just after a tick and doesn't end near one: a timer interrupt due in the last instruction before
        the program disables them would be one that QEMU, an instruction late, never takes."""
        loops = choose.randrange(1, 8) * TICK // 2 + choose.randrange(TICK // 10, TICK * 2 // 5)
        return busy_wait(loops)

    def next_tick():
        """Until mtime has just changed.  QEMU sets its timer that many whole ticks after the write to mtimecmp,
        so it is late by what the write is late in its tick.  An instruction more or less before this doesn't matter,
        for at a tick (phase 0, taken as 100) it waits for the next, not the one after."""
        ahead = [csrr(5, MCYCLE), r(0x33, 0, 0, 5, 5, 17), addi(5, 5, -1), addi(6, 0, TICK), r(0x33, 7, 1, 5, 5, 6),
                 i(0x13, 1, 5, 5, 2), 6 << 7 | 0x17, r(0x33, 0, 0, 5, 5, 6), i(0x67, 0, 0, 5, 12 + 4)]
        return ahead + [addi(0, 0, 0)] * (2 * TICK - len(ahead))

    for _ in range(rounds):
        code += busy_wait(choose.randrange(1, 400)) + now(6, 7) + log(6, 7)
        code += [lw(6, x_time, 0), addi(6, 6, choose.randrange(4, 44)), sw(6, x_compare, 0), *next_tick(), sw(0, x_compare, 4)]
        enable, disable = i(0x73, 6, 0, 8, MSTATUS), i(0x73, 7, 0, 8, MSTATUS)
        sleep = [0x1050_0073] if choose.random() < 0.5 else awake()
        code += [enable, *sleep, disable] if choose.random() < 0.7 else [*sleep, enable, disable]
        # QEMU is an instruction late after a wake: lose that here, where the tick is still young, or the next
        # next_tick() could end a whole tick apart.
        code += [sw(14, x_compare, 4), *now(6, 7), *log(6, 7), *next_tick()]
    code += [*li(5, FINISHER), *li(6, 0x5555), sw(6, 5, 0), jal(0, 0)]
    image = bytearray(STREAMS - BASE)
    for address, part in ((BASE, [*li(5, STREAMS), i(0x67, 0, 0, 5, 0)]), (HANDLER, handler)):
        packed = struct.pack(f"<{len(part)}I", *part)
        image[address - BASE:address - BASE + len(packed)] = packed
    image[AREA - BASE:AREA - BASE + 4] = struct.pack("<I", start)
    return bytes(image + struct.pack(f"<{len(code)}I", *code))


def elf(image):
    header = struct.pack("<16sHHIIIIIHHHHHH", b"\x7fELF\x01\x01\x01", 2, 243, 1, BASE, 52, 0, 5, 52, 32, 1, 0, 0, 0)
    segment = struct.pack("<IIIIIIII", 1, 0x1000, BASE, BASE, len(image), len(image), 7, 0x1000)
    return (header + segment).ljust(0x1000, b"\0") + image


def regions(streams):
    return [(WINDOW, WINDOW_SIZE), (RECORDS, streams * RECORD_SIZE), (LOG, RECORDS - LOG)]


def run_on_qemu(qemu, file, streams, out, options=()):
    """Memory contents when the program has finished."""
    command = [qemu, "-M", "virt", "-cpu", QEMU_CPU, "-m", "16M", "-bios", "none", "-kernel", str(file), "-nographic", "-serial", "null",
               "-monitor", "none", "-action", "shutdown=pause", "-no-reboot", "-qmp", "stdio", *options]
    with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as process:
        def call(name, **arguments):
            print(json.dumps({"execute": name, "arguments": arguments}), file=process.stdin, flush=True)

        def wait_for(key):
            for line in process.stdout:
                message = json.loads(line)
                if "error" in message:
                    raise RuntimeError(f"QEMU: {message['error']['desc']}")
                if key in message and (key != "event" or message["event"] == "STOP"):
                    return
            raise RuntimeError("QEMU ended")

        try:
            wait_for("QMP")
            call("qmp_capabilities")
            stopped = False
            while not stopped:
                message = json.loads(process.stdout.readline() or '{"event": "STOP"}')
                stopped = message.get("event") == "STOP"
            contents = []
            for address, size in regions(streams):
                dump = out / "qemu.bin"
                call("pmemsave", val=address, size=size, filename=str(dump))
                wait_for("return")
                contents.append(dump.read_bytes())
            call("quit")
        finally:
            process.kill()
    return contents


def run_on_costar(run, file, streams, out, slice_ns, more=()):
    dumps = [out / f"costar{n}.bin" for n in range(3)]
    options = [option for (address, size), dump in zip(regions(streams), dumps) for option in ("--dump", f"{address}:{size}:{dump}")]
    if slice_ns:
        options += ["--slice", str(slice_ns)]
    done = subprocess.run([run, "--board", "qemu-virt", "--isa", ISA, *options, *more, str(file)], capture_output=True, text=True)
    if done.returncode != 0:
        raise RuntimeError(f"costar: status {done.returncode} {done.stderr}")
    return [dump.read_bytes() for dump in dumps]


def words(data):
    return struct.unpack(f"<{len(data) // 4}I", data)


def first_exception(ours, theirs):
    """The first that only one of them raises, or raises differently."""
    for at in range(0, len(ours) // LOG_ENTRY * LOG_ENTRY, LOG_ENTRY):
        mine, other = (words(side[at:at + LOG_ENTRY]) for side in (ours, theirs))
        if mine != other:
            return "; exception {} at {:08x} with {:08x}, not {} at {:08x} with {:08x}".format(*mine, *other)
    return ""


def difference(ours, theirs):
    """The first record, log entry or word of memory that differs, in words."""
    names = ["log end"] + [f"x{n}" for n in range(1, 32)] + [f"f{n // 2}{'hl'[n % 2 == 0]}" for n in range(64)] + ["fcsr"]
    for stream in range(len(ours[1]) // RECORD_SIZE):
        mine, other = (words(side[1][stream * RECORD_SIZE:(stream + 1) * RECORD_SIZE]) for side in (ours, theirs))
        if mine != other:
            wrong = [f"{name} {a:08x}, not {c:08x}" for name, a, c in zip(names, mine, other) if a != c]
            return f"stream {stream}: " + ", ".join(wrong[:8]) + first_exception(ours[2], theirs[2])
    for (address, _), mine, other in zip(regions(0), ours, theirs):
        for index, (a, c) in enumerate(zip(words(mine), words(other))):
            if a != c:
                return f"memory at {address + 4 * index:08x}: {a:08x}, not {c:08x}"
    return None


def compare_time(args, seed):
    file = args.out / f"time-{seed}.elf"
    file.write_bytes(elf(time_program(seed, args.streams)))
    theirs = run_on_qemu(args.qemu, file, 1, args.out, ("-icount", "shift=0,sleep=off"))[2]
    # The first entry is mcycle: QEMU's clock has run for a while by then.
    start = words(theirs[:4])[0] - START_CYCLES
    file.write_bytes(elf(time_program(seed, args.streams, start)))
    ours = run_on_costar(args.run, file, 1, args.out, seed % 3 * 137, ("--hz", "1000000000", "--start-ns", str(start)))[2]
    ours = theirs[:4] + ours[4:]
    wrong = time_difference(words(ours), words(theirs))
    if wrong is None:
        file.unlink()
        return None
    return f"{wrong}; see {file}"


def time_difference(ours, theirs):
    """QEMU takes a timer interrupt one instruction after its time.  If that woke the core, the rest is late too,
    until the program next waits for a tick.  Everything else must be equal."""
    at = 1
    while theirs[at] != 0:
        in_handler = theirs[at] & 0x8000_0000 != 0
        size = 4 if in_handler else 2
        mine, other = ours[at:at + size], theirs[at:at + size]
        late = other[-1] - mine[-1]
        crossed = other[-2] - mine[-2]  # in ticks
        same = late in (0, 1) and crossed in (0, late)
        if in_handler:
            same = same and mine[1] == other[1] and other[0] - mine[0] in (-4, 0, 4)  # the wait is a loop of two
        if not same:
            return f"log entry {at}: {[hex(x) for x in mine]}, not {[hex(x) for x in other]}"
        at += size
    return None if ours[at] == 0 else f"{at} log entries, and QEMU has no more"


def fnv(data):
    value = 0xCBF2_9CE4_8422_2325
    for byte in data:
        value = (value ^ byte) * 0x100_0000_01B3 & 0xFFFF_FFFF_FFFF_FFFF
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--run")
    parser.add_argument("--qemu", required=True)
    parser.add_argument("--out", type=pathlib.Path, required=True)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--rounds", type=int, default=20)
    parser.add_argument("--streams", type=int, default=1000)
    parser.add_argument("--time", action="store_true")
    parser.add_argument("--corpus", type=pathlib.Path)
    args = parser.parse_args()
    if shutil.which(args.qemu) is None:
        print("skipped: needs qemu-system-riscv32")
        return 77
    args.out = args.out.resolve()
    args.out.mkdir(parents=True, exist_ok=True)
    if args.corpus:
        file = args.corpus.with_suffix(".elf")
        file.write_bytes(elf(program(args.seed, args.streams)))
        window, records, log = run_on_qemu(args.qemu, file, args.streams, args.out)
        parts = [records[at:at + RECORD_SIZE] for at in range(0, len(records), RECORD_SIZE)] + [log, window]
        args.corpus.with_suffix(".expected").write_text("".join(f"{fnv(part):016x}\n" for part in parts))
        return 0
    for seed in range(args.seed, args.seed + args.rounds):
        if args.time:
            wrong = compare_time(args, seed)
            if wrong:
                print(f"seed {seed}: {wrong}")
                return 1
            continue
        file = args.out / f"random-{seed}.elf"
        file.write_bytes(elf(program(seed, args.streams)))
        theirs = run_on_qemu(args.qemu, file, args.streams, args.out)
        ours = run_on_costar(args.run, file, args.streams, args.out, slice_ns=seed % 3 * 137)
        wrong = difference(ours, theirs)
        if wrong:
            print(f"seed {seed}: {wrong}; see {file}")
            return 1
        file.unlink()
    print(f"{args.rounds} programs of {args.streams} {'waits' if args.time else 'streams'}: the same")
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Random Cortex-M instruction blocks, and what each leaves behind on QEMU.

  generate.py image CORE SEED BLOCKS OUT.elf [--classes a,b]   make an image
  generate.py expect CORE IMAGE.elf OUT.expected               run it on QEMU, keep a hash per block
  generate.py compare CORE IMAGE.elf RECORDS                   run it on QEMU, show where RECORDS differ
  generate.py show CORE IMAGE.elf BLOCK...                         a block's code and starting registers

CORE is m0, m3, m4, m7 or m33.  Set QEMU to qemu-system-arm (10.2 made the
committed files) and CROSS to the toolchain's prefix (arm-none-eabi-).

The encodings below are written from the architecture manuals, not from
costar's decoder, so that a mistake there isn't repeated here.
"""

import os
import random
import re
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
CROSS = os.environ.get("CROSS", "arm-none-eabi-")
QEMU = os.environ.get("QEMU", "qemu-system-arm").split()

RECORD_BYTES = 0x200
REGISTERS_AT = 0x100
REGISTER_NAMES = (["pc", "xpsr", "sp", "cfsr", "far", "exc_return"] + [f"r{n}" for n in range(13)] + ["lr", "fpscr"]
                  + [f"s{n}" for n in range(32)])
CONTEXTS = 48
FILL_WORDS = 64


class Core:
    def __init__(self, machine, march, features, code=0, ram=0x20000000):
        self.machine, self.march, self.features = machine, march, set(features.split())
        self.code, self.ram = code, ram
        self.buffer = ram + 0x400


CORES = {
    "m0": Core("microbit", "armv6s-m", "v6"),
    "m3": Core("mps2-an385", "armv7-m", "v6 v7"),
    "m4": Core("mps2-an386", "armv7e-m", "v6 v7 dsp fp"),
    "m7": Core("mps2-an500", "armv7e-m", "v6 v7 dsp fp fp5 dp"),
    "m33": Core("mps2-an505", "armv8-m.main", "v6 v7 v8 dsp fp fp5", 0x10000000, 0x38000000),
}

# One line per encoding: class, feature, bits, and options.  Letters are
# fields.  Registers:
#   d destination   n m a operands   t destination of a load   u value stored
#   b base address  o small offset   D second destination (differs from d)
#   T second destination of a load
# Capital letters F G H J are FP registers (F: destination), with f g h the
# bits that extend them.  c is a condition, s sets flags, and any other letter
# is random, or what the options say.
ENCODINGS = r"""
alu v6 00000iiiiimmmddd
alu v6 00001iiiiimmmddd
alu v6 00010iiiiimmmddd
alu v6 0001100mmmnnnddd
alu v6 0001101mmmnnnddd
alu v6 0001110iiinnnddd
alu v6 0001111iiinnnddd
alu v6 00100dddiiiiiiii
alu v6 00101dddiiiiiiii
alu v6 00110dddiiiiiiii
alu v6 00111dddiiiiiiii
alu v6 010000iiiimmmddd
alu v6 010000iiiimmmddd
alu v6 010000iiiimmmddd
alu v6 01000100emmmmddd e=0
alu v6 010001101mmmmddd d=0,2,3,6
alu v6 010001001mmmmddd d=0,2,3,6
alu v6 010001010mmmmddd m=8-12
alu v6 010001100mmmmddd
alu v6 1011001000mmmddd
alu v6 1011001001mmmddd
alu v6 1011001010mmmddd
alu v6 1011001011mmmddd
alu v6 1011101000mmmddd
alu v6 1011101001mmmddd
alu v6 1011101011mmmddd
alu v6 10101dddiiiiiiii
alu v6 10100dddiiiiiiii
sys v6 1111001111101111 1000ddddjjjjjjjj j=0,1,2,3
sys v7 1111001110iinnnn 1000kk0000000000 i=0 k=2
sys dsp 1111001110iinnnn 1000kk0000000000 i=0 k=1,2,3
sys v7 1111001111101111 1000ddddjjjjjjjj j=5,6,7,16,17,19,20
imm v7 11110i00000snnnn 0iiiddddiiiiiiii expand
imm v7 11110i000001nnnn 0iii1111iiiiiiii expand
imm v7 11110i00001snnnn 0iiiddddiiiiiiii expand
imm v7 11110i00010snnnn 0iiiddddiiiiiiii expand
imm v7 11110i00010s1111 0iiiddddiiiiiiii expand
imm v7 11110i00011snnnn 0iiiddddiiiiiiii expand
imm v7 11110i00011s1111 0iiiddddiiiiiiii expand
imm v7 11110i00100snnnn 0iiiddddiiiiiiii expand
imm v7 11110i001001nnnn 0iii1111iiiiiiii expand
imm v7 11110i01000snnnn 0iiiddddiiiiiiii expand
imm v7 11110i010001nnnn 0iii1111iiiiiiii expand
imm v7 11110i01010snnnn 0iiiddddiiiiiiii expand
imm v7 11110i01011snnnn 0iiiddddiiiiiiii expand
imm v7 11110i01101snnnn 0iiiddddiiiiiiii expand
imm v7 11110i011011nnnn 0iii1111iiiiiiii expand
imm v7 11110i01110snnnn 0iiiddddiiiiiiii expand
imm v7 11110i100000nnnn 0iiiddddiiiiiiii
imm v7 11110i101010nnnn 0iiiddddiiiiiiii
imm v7 11110i1000001111 0iiiddddiiiiiiii
imm v7 11110i1010101111 0iiiddddiiiiiiii
imm v7 11110i100100iiii 0iiiddddiiiiiiii
imm v7 11110i101100iiii 0iiiddddiiiiiiii
reg v7 11101010000snnnn 0iiiddddiittmmmm t=any
reg v7 111010100001nnnn 0iii1111iittmmmm t=any
reg v7 11101010001snnnn 0iiiddddiittmmmm t=any
reg v7 11101010010snnnn 0iiiddddiittmmmm t=any
reg v7 11101010010s1111 0iiiddddiittmmmm t=any
reg v7 11101010011snnnn 0iiiddddiittmmmm t=any
reg v7 11101010011s1111 0iiiddddiittmmmm t=any
reg v7 11101010100snnnn 0iiiddddiittmmmm t=any
reg v7 111010101001nnnn 0iii1111iittmmmm t=any
reg v7 11101011000snnnn 0iiiddddiittmmmm t=any
reg v7 111010110001nnnn 0iii1111iittmmmm t=any
reg v7 11101011010snnnn 0iiiddddiittmmmm t=any
reg v7 11101011011snnnn 0iiiddddiittmmmm t=any
reg v7 11101011101snnnn 0iiiddddiittmmmm t=any
reg v7 111010111011nnnn 0iii1111iittmmmm t=any
reg v7 11101011110snnnn 0iiiddddiittmmmm t=any
reg v7 11111010000snnnn 1111dddd0000mmmm
reg v7 11111010001snnnn 1111dddd0000mmmm
reg v7 11111010010snnnn 1111dddd0000mmmm
reg v7 11111010011snnnn 1111dddd0000mmmm
bits v7 111100110110nnnn 0iiiddddii0wwwww bfi
bits v7 1111001101101111 0iiiddddii0wwwww bfi
bits v7 111100110100nnnn 0iiiddddii0wwwww bfx
bits v7 111100111100nnnn 0iiiddddii0wwwww bfx
bits v7 111110101011nnnn 1111dddd1000mmmm same
bits v7 111110101001nnnn 1111dddd1010mmmm same
bits v7 111110101001nnnn 1111dddd1000mmmm same
bits v7 111110101001nnnn 1111dddd1001mmmm same
bits v7 111110101001nnnn 1111dddd1011mmmm same
bits v7 1111101000001111 1111dddd10rrmmmm
bits v7 1111101000011111 1111dddd10rrmmmm
bits v7 1111101001001111 1111dddd10rrmmmm
bits v7 1111101001011111 1111dddd10rrmmmm
bits dsp 111110100000nnnn 1111dddd10rrmmmm
bits dsp 111110100001nnnn 1111dddd10rrmmmm
bits dsp 111110100100nnnn 1111dddd10rrmmmm
bits dsp 111110100101nnnn 1111dddd10rrmmmm
bits dsp 111110100010nnnn 1111dddd10rrmmmm
bits dsp 111110100011nnnn 1111dddd10rrmmmm
bits dsp 1111101000101111 1111dddd10rrmmmm
bits dsp 1111101000111111 1111dddd10rrmmmm
bits dsp 111110101010nnnn 1111dddd1000mmmm
bits dsp 111010101100nnnn 0iiiddddii00mmmm
bits dsp 111010101100nnnn 0iiiddddii10mmmm
sat v7 1111001100z0nnnn 0iiiddddii0wwwww z=0
sat v7 111100110010nnnn 0iiiddddii0wwwww nz
sat v7 111100111000nnnn 0iiiddddii0wwwww
sat v7 111100111010nnnn 0iiiddddii0wwwww nz
sat dsp 111100110010nnnn 0000dddd0000wwww
sat dsp 111100111010nnnn 0000dddd0000wwww
sat dsp 111110101000nnnn 1111dddd1000mmmm
sat dsp 111110101000nnnn 1111dddd1001mmmm
sat dsp 111110101000nnnn 1111dddd1010mmmm
sat dsp 111110101000nnnn 1111dddd1011mmmm
par dsp 111110101iiinnnn 1111dddd0jkkmmmm i=0,1,2,4,5,6 k=0,1,2
par dsp 111110101iiinnnn 1111dddd0jkkmmmm i=0,1,2,4,5,6 k=0,1,2
par dsp 111110110111nnnn 1111dddd0000mmmm
par dsp 111110110111nnnn aaaadddd0000mmmm
mul v6 0100001101nnnddd
mul v7 111110110000nnnn 1111dddd0000mmmm
mul v7 111110110000nnnn aaaadddd0000mmmm
mul v7 111110110000nnnn aaaadddd0001mmmm
mul v7 111110111001nnnn 1111dddd1111mmmm
mul v7 111110111011nnnn 1111dddd1111mmmm
mul v7 111110111000nnnn ddddDDDD0000mmmm
mul v7 111110111010nnnn ddddDDDD0000mmmm
mul v7 111110111100nnnn ddddDDDD0000mmmm
mul v7 111110111110nnnn ddddDDDD0000mmmm
mul dsp 111110111110nnnn ddddDDDD0110mmmm
mul dsp 111110110001nnnn 1111dddd00jjmmmm
mul dsp 111110110001nnnn aaaadddd00jjmmmm
mul dsp 111110110010nnnn 1111dddd000jmmmm
mul dsp 111110110010nnnn aaaadddd000jmmmm
mul dsp 111110110011nnnn 1111dddd000jmmmm
mul dsp 111110110011nnnn aaaadddd000jmmmm
mul dsp 111110110100nnnn 1111dddd000jmmmm
mul dsp 111110110100nnnn aaaadddd000jmmmm
mul dsp 111110110101nnnn 1111dddd000jmmmm
mul dsp 111110110101nnnn aaaadddd000jmmmm
mul dsp 111110110110nnnn aaaadddd000jmmmm
mul dsp 111110111100nnnn ddddDDDD10jjmmmm
mul dsp 111110111100nnnn ddddDDDD110jmmmm
mul dsp 111110111101nnnn ddddDDDD110jmmmm
mem v6 0101jjj11obbbttt low o=1
mem v6 0101jjjooobbbttt low o=7
mem v6 01100iiiiibbbuuu low i=0-8
mem v6 01101iiiiibbbttt low i=0-8
mem v6 01110iiiiibbbuuu low
mem v6 01111iiiiibbbttt low
mem v6 10000iiiiibbbuuu low
mem v6 10001iiiiibbbttt low
mem v6 10010uuuiiiiiiii low i=0-8
mem v6 10011tttiiiiiiii low i=0-8
mem v6 01001tttiiiiiiii low
mem v6 11000bbbllllllll low nobase
mem v6 11001bbbllllllll low loads
mem v6 1011010mllllllll some
mem v6 10111100llllllll loads
mem v6 101100000000iiii i=0-4
mem v6 101100001000iiii i=0-4
mem v7 111110000100bbbb uuuu1pjwiiiiiiii idx
mem v7 111110000101bbbb tttt1pjwiiiiiiii idx
mem v7 111110000000bbbb uuuu1pjwiiiiiiii idx
mem v7 111110000001bbbb tttt1pjwiiiiiiii idx
mem v7 111110000010bbbb uuuu1pjwiiiiiiii idx
mem v7 111110000011bbbb tttt1pjwiiiiiiii idx
mem v7 111110010001bbbb tttt1pjwiiiiiiii idx
mem v7 111110010011bbbb tttt1pjwiiiiiiii idx
mem v7 111110001100bbbb uuuuiiiiiiiiiiii i=0-60
mem v7 111110001101bbbb ttttiiiiiiiiiiii i=0-60
mem v7 111110001000bbbb uuuuiiiiiiiiiiii i=0-60
mem v7 111110001001bbbb ttttiiiiiiiiiiii i=0-60
mem v7 111110001010bbbb uuuuiiiiiiiiiiii i=0-60
mem v7 111110001011bbbb ttttiiiiiiiiiiii i=0-60
mem v7 111110011001bbbb ttttiiiiiiiiiiii i=0-60
mem v7 111110011011bbbb ttttiiiiiiiiiiii i=0-60
mem v7 111110000100bbbb uuuu000000rroooo
mem v7 111110000101bbbb tttt000000rroooo
mem v7 111110000000bbbb uuuu000000rroooo
mem v7 111110000001bbbb tttt000000rroooo
mem v7 111110000010bbbb uuuu000000rroooo
mem v7 111110000011bbbb tttt000000rroooo
mem v7 111110010001bbbb tttt000000rroooo
mem v7 111110010011bbbb tttt000000rroooo
mem v7 11111000w1011111 tttt0000iiiiiiii
mem v7 11111000w0011111 tttt0000iiiiiiii
mem v7 11111001w0111111 tttt0000iiiiiiii
mem v7 1110100pj1w0bbbb uuuuUUUUiiiiiiii dual i=0-20
mem v7 1110100pj1w1bbbb ttttTTTTiiiiiiii dual i=0-20
mem v7 1110100100w0bbbb 0l0lllllllllllll nobase
mem v7 1110100010w0bbbb 0l0lllllllllllll nobase
mem v7 1110100100w1bbbb 0l0lllllllllllll loads
mem v7 1110100010w1bbbb 0l0lllllllllllll loads
excl v8 111010001101bbbb tttt11111000jjjj j=15
excl v8 111010001101bbbb tttt11111001jjjj j=15
excl v8 111010001101bbbb tttt11111010jjjj j=15
excl v8 111010001100bbbb uuuu11111000jjjj j=15
excl v8 111010001100bbbb uuuu11111001jjjj j=15
excl v8 111010001100bbbb uuuu11111010jjjj j=15
fpa fp 111011100f11GGGG FFFF1010g0h0HHHH
fpa fp 111011100f11GGGG FFFF1010g1h0HHHH
fpa fp 111011100f10GGGG FFFF1010g0h0HHHH
fpa fp 111011100f10GGGG FFFF1010g1h0HHHH
fpa fp 111011100f00GGGG FFFF1010g0h0HHHH
fpa fp 111011100f00GGGG FFFF1010g1h0HHHH
fpa fp 111011100f01GGGG FFFF1010g0h0HHHH
fpa fp 111011100f01GGGG FFFF1010g1h0HHHH
fpa fp 111011101f00GGGG FFFF1010g0h0HHHH
fpa fp 111011101f10GGGG FFFF1010g0h0HHHH
fpa fp 111011101f10GGGG FFFF1010g1h0HHHH
fpa fp 111011101f01GGGG FFFF1010g0h0HHHH
fpa fp 111011101f01GGGG FFFF1010g1h0HHHH
fpc fp 111011101f110000 FFFF101011h0HHHH
fpc fp 111011101f110001 FFFF101001h0HHHH
fpc fp 111011101f110001 FFFF101011h0HHHH
fpc fp 111011101f110000 FFFF101001h0HHHH
fpc fp 111011101f11iiii FFFF10100000iiii
fpc fp 111011101f110100 FFFF1010j1h0HHHH
fpc fp 111011101f110101 FFFF1010j1000000
fpc fp 111011101f11001k FFFF1010j1h0HHHH
fpc fp 111011101f111000 FFFF1010j1h0HHHH
fpc fp 111011101f11110k FFFF1010j1h0HHHH
fpc fp 111011101f111i1k FFFF1010j1h0HHHH fix
fpc fp 111011101f111i1k FFFF1010j1h0HHHH fix
fpc fp5 111011101f110110 FFFF1010j1h0HHHH
fpc fp5 111011101f110111 FFFF101001h0HHHH
fpc fp5 111111101f1110kk FFFF101001h0HHHH
fpc fp5 111111101f1111kk FFFF1010j1h0HHHH
fpa fp5 111111100fjjGGGG FFFF1010g0h0HHHH
fpa fp5 111111101f00GGGG FFFF1010gjh0HHHH
fpx fp 1110111011110001 nnnn101000010000 n=0-12,15
fpx fp 111011100000GGGG uuuu1010g0010000
fpx fp 111011100001GGGG tttt1010g0010000
fpx fp 111011000100nnnn uuuu101000h1HHHH notlast
fpx fp 111011000101TTTT tttt101000h1HHHH notlast
fpx fp 111011000100nnnn uuuu1011000jHHHH j=1 even
fpx fp 111011000101TTTT tttt1011000jHHHH j=1 even
fpx fp 11101110000kGGGG uuuu10110001j000 j=0 k=0 even
fpm fp 11101101jf00bbbb FFFF101000iiiiii i=0-20
fpm fp 11101101jf01bbbb FFFF101000iiiiii i=0-20
fpm fp 11101101jf00bbbb EEEE101100iiiiii i=0-20 f=0
fpm fp 11101101jf01bbbb EEEE101100iiiiii i=0-20 f=0
fpm fp 111011001fw0bbbb FFFF1010iiiiiiii vm
fpm fp 111011001fw1bbbb FFFF1010iiiiiiii vm
fpm fp 111011010f10bbbb FFFF1010iiiiiiii vm
fpm fp 111011010f11bbbb FFFF1010iiiiiiii vm
fpm fp 111011010f101101 FFFF1010iiiiiiii vm
fpm fp 111011001f111101 FFFF1010iiiiiiii vm
fpda dp 111011100011GGGG FFFF101100h0HHHH d
fpda dp 111011100011GGGG FFFF101101h0HHHH d
fpda dp 111011100010GGGG FFFF101100h0HHHH d
fpda dp 111011100010GGGG FFFF101101h0HHHH d
fpda dp 111011100000GGGG FFFF101100h0HHHH d
fpda dp 111011100000GGGG FFFF101101h0HHHH d
fpda dp 111011100001GGGG FFFF101100h0HHHH d
fpda dp 111011100001GGGG FFFF101101h0HHHH d
fpda dp 111011101000GGGG FFFF101100h0HHHH d
fpda dp 111011101010GGGG FFFF101100h0HHHH d
fpda dp 111011101010GGGG FFFF101101h0HHHH d
fpda dp 111011101001GGGG FFFF101100h0HHHH d
fpda dp 111011101001GGGG FFFF101101h0HHHH d
fpda dp 1111111000jjGGGG FFFF101100h0HHHH d
fpda dp 111111101000GGGG FFFF10110jh0HHHH d
fpdc dp 1110111010110000 FFFF101111h0HHHH d
fpdc dp 1110111010110001 FFFF101101h0HHHH d
fpdc dp 1110111010110001 FFFF101111h0HHHH d
fpdc dp 1110111010110000 FFFF101101h0HHHH d
fpdc dp 111011101011iiii FFFF10110000iiii d
fpdc dp 1110111010110100 FFFF1011j1h0HHHH d
fpdc dp 1110111010110101 FFFF1011j1000000 d
fpdc dp 1110111010110010 FFFF1011j1h0HHHH hs
fpdc dp 1110111010110011 FFFF1011j1h0HHHH hd fs
fpdc dp 1110111010110111 FFFF101011h0HHHH hs
fpdc dp 1110111010110111 FFFF101111h0HHHH hd fs
fpdc dp 1110111010111000 FFFF1011j1h0HHHH hs
fpdc dp 111011101f11110k FFFF1011j1h0HHHH hd fs
fpdc dp 1110111010111i1k FFFF1011j1h0HHHH d fix
fpdc dp 1110111010110110 FFFF1011j1h0HHHH d
fpdc dp 1110111010110111 FFFF101101h0HHHH d
fpdc dp 11111110101110kk FFFF101101h0HHHH d
fpdc dp 111111101f1111kk FFFF1011j1h0HHHH hd fs
"""

ALL = list(range(13)) + [14]
LOW = list(range(8))
BASES, OFFSETS, FREE = [1, 3, 5, 9], [7, 12], [0, 2, 4, 6, 8, 10, 11, 14]


def parse(line):
    kind, feature, first, *rest = line.split()
    bits = first
    if rest and re.fullmatch(r"[01A-Za-z]{16}", rest[0]):
        bits += rest.pop(0)
    options = {}
    for option in rest:
        key, _, value = option.partition("=")
        options[key] = value
    return kind, feature, bits, options


TABLE = [parse(line) for line in ENCODINGS.strip().splitlines()]


def choices(text):
    values = []
    for part in text.split(","):
        first, _, last = part.partition("-")
        values += range(int(first), int(last or first) + 1)
    return values


def encode(rng, bits, options, keep_bases):
    """The halfwords of one instruction, or None if the draw isn't defined.

    keep_bases: don't change registers that loads and stores use as addresses,
    so that a block writes only near its buffer.
    """
    widths = {}
    for bit in bits:
        if bit not in "01":
            widths[bit] = widths.get(bit, 0) + 1
    value = {letter: rng.getrandbits(width) for letter, width in widths.items()}
    for letter, wanted in options.items():
        if letter in value and wanted not in ("any", ""):
            value[letter] = rng.choice(choices(wanted))

    def register(letter, wide, narrow):
        if letter in value and options.get(letter, "") == "":
            value[letter] = rng.choice(wide if widths[letter] == 4 else narrow)

    changed, changed_low = (FREE, [0, 2, 4, 6]) if keep_bases else (ALL, LOW)
    for letter in "nma":
        register(letter, ALL, LOW)
    for letter in "dD":
        register(letter, changed, changed_low)
    register("t", FREE, [0, 2, 4, 6])
    register("T", FREE, LOW)
    register("u", ALL, LOW)
    register("U", ALL, LOW)
    register("b", BASES + [13], [1, 3, 5])
    if "o" in value and widths["o"] == 4:
        value["o"] = rng.choice(OFFSETS)
    if "D" in value and "d" in value and value["D"] == value["d"]:
        return None
    if "T" in value and "t" in value and value["T"] == value["t"]:
        return None
    if "same" in options:
        value["m"] = value["n"]
    if "nz" in options and value["i"] == 0:
        return None
    if "expand" in options and value["i"] & 0xFF == 0 and value["i"] >> 8 & 0xF in (1, 2, 3):
        return None  # a repeated byte may not be 0
    if "bfi" in options and value["w"] < value["i"]:
        return None
    if "bfx" in options and value["i"] + value["w"] > 31:
        return None
    if "idx" in options:
        if not value["p"]:
            value["w"] = 1
        if value["p"] and value["j"] and not value["w"]:
            return None  # LDRT
        value["i"] = rng.choice([value["i"], value["i"] & 0x3F, value["i"] & 0x3C])
        if value["w"] and value.get("u") == value["b"]:
            return None
    if "dual" in options:
        if not value["p"] and not value["w"]:
            return None
        if value["w"] and value["b"] in (value.get("u"), value.get("U")):
            return None
    if "low" in options and "o" in value:
        value["o"] = int(options["o"])
    if "l" in value:
        if "loads" in options:
            keep = sum(1 << r for r in FREE if r != 14) | 0x4000 if widths["l"] > 8 else 0b01010101
            if widths["l"] > 8:
                keep = 0b0101_0101 | 1 << 8 | 1 << 10 | 1 << 11 | (1 << 13)  # the top field bit is LR
            value["l"] &= keep
        count = bin(value["l"]).count("1")
        if "nobase" in options and "b" in value:
            value["l"] &= ~(1 << value["b"])
            count = bin(value["l"]).count("1")
        if count < (2 if widths["l"] > 8 else 1):
            return None
    if "some" in options and value["l"] == 0:
        return None
    if "w" in value and "l" in value and value.get("b") == 13 and rng.random() < 0.5:
        value["w"] = 1
    if "fix" in options:
        size = 32 if value["j"] else 16
        fraction = rng.randrange(0, size + 1)
        imm5 = size - fraction
        value["h"], value["H"] = imm5 & 1, imm5 >> 1
        if imm5 > 31:
            return None
    if "vm" in options:
        first = value["F"] << 1 | value["f"]
        value["i"] = rng.randrange(1, 9)
        if first + value["i"] > 32:
            return None
    if "notlast" in options and value["H"] == 15 and value["h"] == 1:
        return None
    if "d" in options and "h" in value or "hd" in options:
        value["h"] = 0
    if "even" in options and "h" in value:
        value["h"] = 0
    if "E" in value:
        value["E"] = rng.randrange(16)

    taken = dict.fromkeys(widths, 0)
    word = 0
    for bit in bits:
        if bit not in "01":
            taken[bit] += 1
            bit = value[bit] >> (widths[bit] - taken[bit]) & 1
        word = word << 1 | int(bit)
    return [word] if len(bits) == 16 else [word >> 16, word & 0xFFFF]


def one(rng, table, keep_bases=False, first=False):
    keep_bases = keep_bases or any(kind in ("mem", "excl", "fpm") for kind, *_ in table)
    while True:
        _, _, bits, options = rng.choice(table)
        code = encode(rng, bits, options, keep_bases)
        # If a division traps, QEMU has lost what an earlier instruction wrote
        # to the register it would have changed.
        divides = code and code[0] & 0xFFD0 == 0xFB90
        if code and (first or not divides):
            return code


def movw(register, value):
    return [0xF240 | value >> 12 | (value >> 11 & 1) << 10, (value >> 8 & 7) << 12 | register << 8 | value & 0xFF]


def branches(rng, core, table):
    """A few jumps between short pieces of code; wherever they end, a UDF."""
    code = [0xBF00 if "v7" in core.features else 0x46C0] * rng.randrange(2)
    condition = rng.randrange(14)
    kind = rng.choice(["cond", "b", "bl", "bx", "blx"]
                      + (["cbz", "cond32", "b32", "tbb", "tbh", "movpc", "it"] if "v7" in core.features else [])
                      + (["cbz", "b32"] if "v8" in core.features else []))
    filler, starts = [], []
    for _ in range(rng.randrange(1, 4)):
        starts.append(len(filler))
        filler += one(rng, table)
    length = len(filler)
    if kind == "cond":
        code += one(rng, table) + [0xD000 | condition << 8 | (length - 1) & 0xFF]
    elif kind == "b":
        code += [0xE000 | (length - 1) & 0x7FF]
    elif kind == "b32":
        code += [0xF000, 0xB800 | length & 0x7FF]
    elif kind == "cond32":
        code += one(rng, table) + [0xF000 | condition << 6, 0x8000 | length & 0x7FF]
    elif kind == "bl":
        code += [0xF000, 0xF800 | length & 0x7FF]
    elif kind == "cbz":
        code += [0xB100 | rng.getrandbits(1) << 11 | max(length - 1, 0) << 3 | rng.randrange(8)]
    elif kind in ("bx", "blx", "movpc"):
        # ADR r, target; ADDS r, #1
        register = rng.randrange(8)
        if len(code) % 2:
            code += [0x46C0]
        jump = {"bx": 0x4700, "blx": 0x4780, "movpc": 0x4687}[kind] | register << 3
        words = (length + 3 + 1) // 2 - 1
        filler += [0x46C0] * (2 * (words + 2) - 3 - length)
        code += [0xA000 | register << 8 | words, 0x3000 | register << 8 | 1, jump]
        if kind == "movpc":
            code[-1] = 0x4687 | register << 3
    elif kind in ("tbb", "tbh"):
        register = rng.randrange(8)
        index = rng.randrange(4)
        code += [0x2000 | register << 8 | index]
        targets = [2 + rng.choice(starts) for _ in range(4)]
        if kind == "tbb":
            code += [0xE8DF, 0xF000 | register, targets[1] << 8 | targets[0], targets[3] << 8 | targets[2]]
        else:
            code += [0xE8DF, 0xF010 | register] + [t + 2 for t in targets]
    elif kind == "it":
        # A branch as the last instruction of an IT block.
        code += [0xBF08 | condition << 4, 0xE000 | (length - 1) & 0x7FF]
    code += filler + [0xDE01] * rng.randrange(2) + one(rng, table)
    return code


def exclusives(rng, core, table):
    """Load-exclusive, perhaps something else, store-exclusive.

    Only pairs that match in address and size: whether others succeed is up to
    the implementation, and QEMU then differs from Cortex-M processors.
    """
    if "v7" not in core.features:
        return one(rng, table)
    base = rng.choice([1, 13])
    loaded, status, stored = rng.sample(FREE, 3)
    size = rng.choice(["b", "h", "w"])
    acquire = 0x80 if "v8" in core.features and rng.random() < 0.5 else 0
    offset = 0 if acquire else rng.randrange(0, 17)
    if size == "w" and not acquire:
        load = [0xE850 | base, loaded << 12 | 0xF00 | offset]
        store = [0xE840 | base, stored << 12 | status << 8 | offset]
    else:
        code = {"b": 0x40, "h": 0x50, "w": 0x60}[size] | acquire
        load = [0xE8D0 | base, loaded << 12 | 0xF0F | code]
        store = [0xE8C0 | base, stored << 12 | 0xF00 | code | status]
    clear = [0xF3BF, 0x8F2F]
    loads = [row for row in table if row[2].startswith("111110001") and "t" in row[2] and "b" in row[2]]
    between = rng.choice([[], [], clear, one(rng, loads), one(rng, loads)])
    code = rng.choice([[], load, load, load]) + between + store
    if rng.random() < 0.3:
        code += store
    return code + one(rng, table)


def it_block(rng, table):
    condition = rng.randrange(15)
    count = rng.randrange(1, 5)
    mask = 0
    for n in range(count - 1):
        other = 0 if condition == 14 else rng.getrandbits(1)
        mask |= ((condition & 1) ^ other) << (3 - n)
    mask |= 1 << (4 - count)
    code = [0xBF00 | condition << 4 | mask]
    for _ in range(count):
        while True:
            inner = one(rng, table)
            if inner[0] >> 8 not in (0xBF, 0xFE) and inner[0] >> 6 != 0:  # not defined in an IT block
                break
        code += inner
    return code


CLASSES = {
    "alu": ["alu"], "imm": ["imm"], "reg": ["reg"], "bits": ["bits"], "sat": ["sat"], "par": ["par"], "mul": ["mul"],
    "sys": ["sys", "alu"], "mem": ["mem"], "excl": [], "fpa": ["fpa"], "fpc": ["fpc"],
    "fpx": ["fpx"], "fpm": ["fpm"], "fpda": ["fpda"], "fpdc": ["fpdc"],
    "mix": ["alu", "imm", "reg", "bits", "sat", "mul", "mem", "fpa", "fpx"],
    "it": [], "branch": [],
}


def table_for(core, kinds):
    return [row for kind in kinds for row in TABLE if row[0] == kind and row[1] in core.features]


def block(rng, core, kind):
    plain = table_for(core, ["alu", "imm", "reg", "bits"])
    if kind == "it":
        everything = table_for(core, ["alu", "imm", "reg", "bits", "sat", "mul", "mem", "fpa"])
        return it_block(rng, everything) + one(rng, plain, keep_bases=True) + (it_block(rng, everything) if rng.random() < 0.3 else [])
    if kind == "excl":
        return exclusives(rng, core, table_for(core, ["excl", "mem"]))
    if kind == "branch":
        return branches(rng, core, plain)
    table = table_for(core, CLASSES[kind])
    code = []
    for _ in range(rng.choice([1, 2, 3, 5, 8])):
        code += one(rng, table, first=not code)
        if kind == "sat" and rng.random() < 0.2:
            code += [0xF3EF, 0x8000 | rng.choice(ALL) << 8]
    return code


INTEGERS = [0, 1, 2, 0x7F, 0x80, 0xFF, 0x7FFF, 0x8000, 0xFFFF, 0x7FFFFFFF, 0x80000000, 0x80000001, 0xFFFFFFFF, 0xFFFFFFFE,
            0x7FFF7FFF, 0x80008000, 0x80807F7F, 0xFFFF0000, 0x55555555, 31, 32, 33]
SINGLES = [0, 0x80000000, 0x3F800000, 0xBF800000, 0x7F800000, 0xFF800000, 0x7FC00000, 0x7FC12345, 0xFFC00001, 0x7F812345,
           0xFFA00000, 1, 0x80000001, 0x007FFFFF, 0x807FFFFF, 0x00800000, 0x80800000, 0x7F7FFFFF, 0xFF7FFFFF, 0x3F000000,
           0x3FC00000, 0x40200000, 0xC0200000, 0x4F000000, 0xCF000000, 0x4F800000, 0x4EFFFFFF, 0x33000000, 0x38800000,
           0x387FC000, 0x33800000, 0x477FE000, 0x477FF000, 0x3F7FFFFF, 0x3F800001, 0x34000000, 0x7E00, 0x7D00, 0xFC007C00,
           0x03FF0001, 0x5F000000, 0x1F800000]
DOUBLES = [0, 1 << 63, 0x3FF0000000000000, 0xBFF0000000000000, 0x7FF0000000000000, 0xFFF0000000000000, 0x7FF8000000000000,
           0x7FF0000000000001, 0xFFF4000000012345, 1, 0x000FFFFFFFFFFFFF, 0x8010000000000000, 0x7FEFFFFFFFFFFFFF,
           0x3FE0000000000000, 0x4004000000000000, 0xC004000000000000, 0x41E0000000000000, 0xC1E0000000000000,
           0x41EFFFFFFFE00000, 0x41DFFFFFFFE00000, 0x47EFFFFFE0000000, 0x47EFFFFFF0000000, 0x380FFFFFFFFFFFFF,
           0x36A0000000000000, 0x3690000000000000, 0x3CA0000000000000, 0x3FF0000010000000, 0x3FF0000030000000,
           0x3E70000000000000, 0x3E60000000000000, 0x40EFFC0000000000, 0x40EFFE0000000000]


def context(rng, core):
    def integer():
        return rng.choice([rng.getrandbits(32), rng.getrandbits(32), rng.choice(INTEGERS), rng.randrange(256)])

    registers = [integer() for _ in range(14)]  # r0-r12, lr
    middle = core.buffer + 128
    aligned = rng.random() < 0.6
    for base in BASES:
        registers[base] = middle + (rng.randrange(-8, 9) * 4 if aligned or base == 1 else rng.randrange(-32, 33))
    for offset in OFFSETS:
        registers[offset] = rng.randrange(0, 32) & (~3 if aligned else ~0) & 0xFFFFFFFF
    if rng.random() < 0.3:
        registers[7] = -rng.randrange(1, 9) * 4 & 0xFFFFFFFF
    sp = middle + rng.randrange(-4, 9) * 4
    # Flags, Q, GE, and the Thumb bit.  With TrustZone, bit 20 says that the
    # floating-point registers are the Secure state's.
    xpsr = rng.getrandbits(4) << 28 | 1 << 24
    if "v7" in core.features:
        xpsr |= rng.getrandbits(1) << 27
    if "dsp" in core.features:
        xpsr |= rng.getrandbits(4) << 16
    if "v8" in core.features:
        xpsr |= 1 << 20
    ccr = 0x200 | rng.choice([0, 0, 0, 8, 16, 24])
    fpscr = rng.getrandbits(4) << 28 | rng.choice([0, 0, rng.getrandbits(5)]) << 22 | rng.choice([0, 0, 0x9F])
    words = registers + [sp, xpsr, ccr, fpscr]

    def single():
        near = rng.choice(SINGLES) + rng.randrange(-2, 3) & 0xFFFFFFFF
        ordinary = rng.getrandbits(1) << 31 | rng.randrange(100, 160) << 23 | rng.getrandbits(23)
        sparse = rng.getrandbits(1) << 31 | rng.randrange(120, 135) << 23 | rng.getrandbits(4) << 19
        return rng.choice([rng.choice(SINGLES), near, ordinary, sparse, rng.getrandbits(32)])

    def double():
        ordinary = rng.getrandbits(1) << 63 | rng.randrange(1000, 1060) << 52 | rng.getrandbits(52)
        narrow = rng.getrandbits(1) << 63 | rng.randrange(860, 1160) << 52 | rng.getrandbits(26) << 26
        return rng.choice([rng.choice(DOUBLES), rng.choice(DOUBLES), ordinary, narrow, rng.getrandbits(64)])

    if "fp" in core.features:
        fp = [single() for _ in range(32)]
        if "dp" in core.features and rng.random() < 0.5:
            fp = [half for _ in range(16) for half in struct.unpack("<II", struct.pack("<Q", double()))]
        words += fp
    return struct.pack(f"<{len(words)}I", *words)


def assemble(core):
    with tempfile.TemporaryDirectory() as directory:
        elf, raw = os.path.join(directory, "h.elf"), os.path.join(directory, "h.bin")
        defines = [f"-Wa,--defsym,RAM={core.ram}"]
        defines += ["-Wa,--defsym,FP=1", "-mfloat-abi=softfp", "-mfpu=fpv4-sp-d16"] if "fp" in core.features else []
        defines += ["-Wa,--defsym,MAINLINE=1"] if "v7" in core.features else []
        subprocess.run([CROSS + "gcc", "-march=" + core.march, "-mthumb", "-nostdlib", *defines,
                        f"-Wl,-Ttext={core.code:#x}", "-Wl,-e,vectors", os.path.join(HERE, "harness.S"), "-o", elf], check=True)
        subprocess.run([CROSS + "objcopy", "-O", "binary", elf, raw], check=True)
        symbols = subprocess.run([CROSS + "nm", elf], check=True, capture_output=True, text=True).stdout
        tables = next(int(line.split()[0], 16) for line in symbols.splitlines() if line.endswith(" tables"))
        with open(raw, "rb") as file:
            return bytearray(file.read()), tables - core.code


def make_image(core, seed, count, kinds):
    rng = random.Random(seed)
    image, tables = assemble(core)
    while len(image) % 4:
        image += b"\0"
    fill = len(image)
    image += struct.pack(f"<{FILL_WORDS}I", *(rng.getrandbits(32) for _ in range(FILL_WORDS)))
    contexts = len(image)
    for _ in range(CONTEXTS):
        image += context(rng, core)
    blocks = len(image)
    image[tables:tables + 12] = struct.pack("<III", core.code + fill, core.code + contexts, core.code + blocks)
    kinds = kinds or [kind for kind, rows in CLASSES.items() if not rows or table_for(core, rows[:1])]
    if "v7" not in core.features:
        kinds = [kind for kind in kinds if kind not in ("it", "excl")]
    for _ in range(count):
        code = block(rng, core, rng.choice(kinds))
        code += [0xDE00] * (2 + len(code) % 2)
        image += struct.pack(f"<HH{len(code)}H", rng.randrange(CONTEXTS), 2 * len(code), *code)
    return bytes(image + b"\xff\xff\xff\xff")


def write_elf(core, image, path):
    header = b"\x7fELF" + bytes([1, 1, 1, 0]) + bytes(8)
    header += struct.pack("<HHIIIIIHHHHHH", 2, 40, 1, core.code, 52, 0, 0x5000200, 52, 32, 1, 40, 0, 0)
    header += struct.pack("<IIIIIIII", 1, 84, core.code, core.code, len(image), len(image), 5, 4)
    with open(path, "wb") as file:
        file.write(header + image)


def read_elf(path):
    with open(path, "rb") as file:
        return file.read()[84:]


def run_qemu(core, path):
    command = [*QEMU, "-M", core.machine, "-display", "none", "-monitor", "none", "-serial", "none", "-kernel", path,
               "-semihosting-config", "enable=on,target=native"]
    return subprocess.run(command, check=True, capture_output=True, stdin=subprocess.DEVNULL).stdout


def fnv(data):
    value = 0x811C9DC5
    for byte in data:
        value = (value ^ byte) * 0x01000193 & 0xFFFFFFFF
    return value


def find_blocks(image, core):
    at = next(struct.unpack_from("<III", image, n)[2] for n in range(64, 65, 4)) - core.code
    found = []
    while True:
        which, size = struct.unpack_from("<HH", image, at)
        if which == 0xFFFF:
            return found
        found.append((which, at + 4, image[at + 4:at + 4 + size]))
        at += 4 + size


def disassemble(core, code, address):
    with tempfile.TemporaryDirectory() as directory:
        raw = os.path.join(directory, "code.bin")
        with open(raw, "wb") as file:
            file.write(code)
        text = subprocess.run([CROSS + "objdump", "-D", "-b", "binary", "-marm", "-Mforce-thumb",
                               f"--adjust-vma={address}", raw], check=True, capture_output=True, text=True).stdout
    return "\n".join(line for line in text.splitlines()[7:])


def registers_of(record):
    count = (RECORD_BYTES - REGISTERS_AT) // 4
    return dict(zip(REGISTER_NAMES, struct.unpack_from(f"<{count}I", record, REGISTERS_AT)))


def compare(core, path, expected, records, limit=int(os.environ.get("SHOW", 12))):
    image = read_elf(path)
    blocks = find_blocks(image, core)
    with open(records, "rb") as file:
        got = file.read()
    # Record 0 is the harness's own: every block has to have left one after it.
    if len(expected) != (len(blocks) + 1) * RECORD_BYTES:
        sys.exit(f"QEMU wrote {len(expected)} bytes, not {len(blocks) + 1} records: did it run?")
    if len(expected) != len(got):
        print(f"QEMU wrote {len(expected)} bytes, {records} has {len(got)}")
    shown = 0
    different = -(-abs(len(expected) - len(got)) // RECORD_BYTES)
    for n in range(1, min(len(expected), len(got)) // RECORD_BYTES):
        want, have = (data[n * RECORD_BYTES:(n + 1) * RECORD_BYTES] for data in (expected, got))
        if want == have:
            continue
        different += 1
        if shown == limit:
            continue
        shown += 1
        which, at, code = blocks[n - 1]
        print(f"\nblock {n}, context {which}:\n{disassemble(core, code, core.code + at)}")
        a, b = registers_of(want), registers_of(have)
        print("  " + ", ".join(f"{name}: QEMU {a[name]:08x} costar {b[name]:08x}" for name in a if a[name] != b[name]))
        memory = [m for m in range(0, REGISTERS_AT, 4) if want[m:m + 4] != have[m:m + 4]]
        print("  " + ", ".join(f"[{core.buffer + m:08x}]: QEMU {want[m:m + 4][::-1].hex()} costar {have[m:m + 4][::-1].hex()}"
                               for m in memory))
        base = struct.unpack_from("<III", image, 64)[1] - core.code
        size = (18 + (32 if "fp" in core.features else 0)) * 4
        words = struct.unpack_from(f"<{size // 4}I", image, base + which * size)
        names = [f"r{r}" for r in range(13)] + ["lr", "sp", "xpsr", "ccr", "fpscr"] + [f"s{r}" for r in range(32)]
        print("  from " + " ".join(f"{name}={word:08x}" for name, word in zip(names, words)))
    print(f"{different} of {len(expected) // RECORD_BYTES - 1} blocks differ")
    return different


def main():
    arguments = sys.argv[1:]
    kinds = None
    if "--classes" in arguments:
        at = arguments.index("--classes")
        kinds = arguments[at + 1].split(",")
        del arguments[at:at + 2]
    command, core, *rest = arguments
    core = CORES[core]
    if command == "image":
        seed, count, out = rest
        write_elf(core, make_image(core, int(seed), int(count), kinds), out)
    elif command == "expect":
        path, out = rest
        records = run_qemu(core, path)
        hashes = [fnv(records[at:at + RECORD_BYTES]) for at in range(0, len(records), RECORD_BYTES)]
        with open(out, "wb") as file:
            file.write(struct.pack(f"<{len(hashes)}I", *hashes))
    elif command == "compare":
        path, records = rest
        sys.exit(1 if compare(core, path, run_qemu(core, path), records) else 0)
    elif command == "records":  # as compare, with what QEMU wrote earlier
        path, earlier, records = rest
        with open(earlier, "rb") as file:
            sys.exit(1 if compare(core, path, file.read(), records) else 0)
    elif command == "show":
        path, *numbers = rest
        blocks = find_blocks(read_elf(path), core)
        for number in numbers:
            which, at, code = blocks[int(number) - 1]
            print(f"block {number}, context {which}:\n{disassemble(core, code, core.code + at)}")
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()

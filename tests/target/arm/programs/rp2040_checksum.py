#!/usr/bin/env python3
"""Put the checksum that the RP2040's ROM wants into an ELF file's second stage,
where the program has the word 0xC4C5C5C4 instead: rp2040_checksum.py FILE.elf"""
import struct
import sys

HOLDER = struct.pack("<I", 0xC4C5C5C4)

data = bytearray(open(sys.argv[1], "rb").read())
at = data.index(HOLDER)
assert data.count(HOLDER) == 1
crc = 0xFFFFFFFF
for byte in data[at - 252:at]:
    crc ^= byte << 24
    for _ in range(8):
        crc = (crc << 1 ^ (0x04C11DB7 if crc >> 31 else 0)) & 0xFFFFFFFF
data[at:at + 4] = struct.pack("<I", crc)
open(sys.argv[1], "wb").write(data)

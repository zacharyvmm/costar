#!/usr/bin/env python3
"""Build rom_image.inc, the boot ROM's bytes that costar's RP2040 has.

    python3 build.py [arm-none-eabi-gcc]

Run it after a change to rom.S, rom.c or rom.ld, with any recent GCC for Arm.
`--check` only tells whether rom_image.inc belongs to the present sources.
"""
import hashlib
import pathlib
import subprocess
import sys
import tempfile

HERE = pathlib.Path(__file__).resolve().parent
SOURCES = ["rom.S", "rom.c", "rom.ld"]
IMAGE = HERE / "rom_image.inc"


def digest():
    total = hashlib.sha256()
    for name in SOURCES:
        total.update((HERE / name).read_bytes().replace(b"\r\n", b"\n"))
    return total.hexdigest()


def build(gcc):
    with tempfile.TemporaryDirectory() as directory:
        elf, raw = pathlib.Path(directory, "rom.elf"), pathlib.Path(directory, "rom.bin")
        subprocess.run([gcc, "-mcpu=cortex-m0plus", "-mthumb", "-Os", "-std=c11", "-Wall", "-Wextra", "-ffreestanding",
                        "-fno-tree-loop-distribute-patterns", "-nostdlib", f"-T{HERE / 'rom.ld'}", HERE / "rom.S", HERE / "rom.c",
                        "-o", elf], check=True)
        subprocess.run([gcc.replace("gcc", "objcopy"), "-O", "binary", elf, raw], check=True)
        return raw.read_bytes()


def check_functions(data):
    """Every function that firmware can look up is Thumb code."""
    at = int.from_bytes(data[0x14:0x16], "little")
    while data[at:at + 2] != b"\0\0":
        if data[at + 2] % 2 == 0:
            sys.exit(f"function {data[at:at + 2]} has an even address")
        at += 4


def main():
    first = f"// Made by build.py from sources with SHA-256 {digest()}"
    if sys.argv[1:] == ["--check"]:
        if IMAGE.read_text(encoding="utf-8").splitlines()[0] != first:
            sys.exit("rom_image.inc is older than its sources: run build.py")
        return
    data = build(sys.argv[1] if len(sys.argv) > 1 else "arm-none-eabi-gcc")
    check_functions(data)
    data += bytes(-len(data) % 4)
    lines = [first]
    for at in range(0, len(data), 32):
        lines.append("".join(f"{byte}," for byte in data[at:at + 32]))
    IMAGE.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"{IMAGE.name}: {len(data)} bytes")


main()

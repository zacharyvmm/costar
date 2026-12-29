#!/usr/bin/env python3
"""costar_run_board ends well only when all that it was told to wait for has come.

    run_board_test.py RUN_BOARD WORK
"""

import pathlib
import struct
import subprocess
import sys

BOARD = pathlib.Path(__file__).resolve().parents[2] / "boards" / "stm32f4_disco.toml"

FLASH, STACK = 0x0800_0000, 0x2000_8000
RCC_AHB1ENR, RCC_APB1ENR = 0x4002_3830, 0x4002_3840
GPIOD_MODER, GPIOD_BSRR = 0x4002_0C00, 0x4002_0C18
USART2_DR, USART2_BRR, USART2_CR1 = 0x4000_4404, 0x4000_4408, 0x4000_440C
END, DELAY = 0, 1

# r0 goes through a table of pairs: an address and what to store there, DELAY and a count, or END.
CODE = [
    0xA005,  #       adr  r0, table
    0xC806,  # next: ldmia r0!, {r1, r2}
    0x2900,  #       cmp  r1, #0
    0xD0FE,  # end:  beq  end
    0x2901,  #       cmp  r1, #1
    0xD001,  #       beq  delay
    0x600A,  #       str  r2, [r1]
    0xE7F8,  #       b    next
    0x3A01,  # delay: subs r2, #1
    0xD1FD,  #       bne  delay
    0xE7F5,  #       b    next
    0xBF00,  #       nop
]


def firmware(steps: list[tuple[int, int]]) -> bytes:
    """An ELF file whose reset handler does these steps, and then stands still."""
    vectors = struct.pack("<2I", STACK, FLASH + 8 + 1)
    table = b"".join(struct.pack("<2I", *step) for step in [*steps, (END, 0)])
    code = struct.pack(f"<{len(CODE)}H", *CODE)
    image = vectors + code + table
    header = struct.pack("<16sHHIIIIIHHHHHH", b"\x7fELF\x01\x01\x01", 2, 40, 1, FLASH + 9, 52, 0, 0x0500_0000, 52, 32, 1, 40, 0, 0)
    segment = struct.pack("<8I", 1, 84, FLASH, FLASH, len(image), len(image), 5, 4)
    return header + segment + image


def main() -> int:
    run_board, work = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
    work.mkdir(parents=True, exist_ok=True)
    led_on = [(RCC_AHB1ENR, 1 << 3), (GPIOD_MODER, 1 << 24), (GPIOD_BSRR, 1 << 12)]
    says_x = [(RCC_APB1ENR, 1 << 17), (USART2_BRR, 139), (USART2_CR1, 1 << 13 | 1 << 3), (USART2_DR, ord("x"))]
    images = {"silent": led_on, "says x": led_on + says_x, "says x late": [*led_on, (DELAY, 80_000), *says_x]}

    until = ["--until", "gpiod.28 = 1", "--watch", "gpiod.28"]
    steady = ["--steady", "1"]
    failed = 0
    for image, options, expected in [
        ("silent", [], 0),
        ("silent", steady, 0),
        ("silent", ["--and", "x"], 3),
        ("silent", [*steady, "--and", "x"], 3),
        ("says x", ["--and", "x"], 0),
        ("says x", [*steady, "--and", "x"], 0),
        ("says x", [*steady, "--and", "x", "--and", "y"], 3),
        ("says x late", [*steady, "--and", "x"], 0),
    ]:
        elf = work / f"{image.replace(' ', '-')}.elf"
        elf.write_bytes(firmware(images[image]))
        command = [run_board, BOARD, elf, *until, *options, "--ms", "60"]
        done = subprocess.run(command, capture_output=True, text=True, timeout=120)
        if done.returncode == expected:
            continue
        failed += 1
        print(f"{image}, {' '.join(options)}: exit {done.returncode} instead of {expected}\n{done.stdout}{done.stderr}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())

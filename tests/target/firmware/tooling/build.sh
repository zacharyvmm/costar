#!/bin/sh
# Builds ../../tooling/tooling.elf.  Needs a bare-metal RISC-V GCC, riscv-none-elf-gcc or $CC.
set -e
cd "$(dirname "$0")"
CC=${CC:-riscv-none-elf-gcc}
headers=$(cd "$(dirname "$("$CC" -print-file-name=include/stdint.h)")" && pwd)  # leave out where the compiler is
"$CC" -march=rv32imac_zicsr -mabi=ilp32 -mcmodel=medany -O1 -g -Wall -Wextra \
  -ffreestanding -nostdlib -ffile-prefix-map="$PWD"=tooling \
  -ffile-prefix-map="$headers"=include -T link.ld -Wl,--no-warn-rwx-segments \
  start.S main.c -lgcc -o ../../tooling/tooling.elf

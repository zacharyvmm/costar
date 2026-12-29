#!/bin/sh
# Builds the ELFs in ../../calls: the same program for several ABIs.  Needs
# bare-metal GCCs for RISC-V and Arm: riscv-none-elf-gcc and arm-none-eabi-gcc,
# or $RISCV_CC and $ARM_CC.
set -e
cd "$(dirname "$0")"
build() {
  out=$1 cc=$2 code=$3 data=$4
  shift 4
  "$cc" "$@" -O1 -g -Wall -Wextra -ffreestanding -nostdlib -ffile-prefix-map="$PWD"=calls \
    -T link.ld -Wl,--defsym=ORIGIN_OF_CODE="$code",--defsym=ORIGIN_OF_DATA="$data",--no-warn-rwx-segments,--build-id=none \
    start.S main.c -lgcc -o "../../calls/$out.elf"
}
riscv() { build "$1" "${RISCV_CC:-riscv-none-elf-gcc}" 0x80000000 0x80004000 -march="$2" -mabi="$3" -mcmodel=medany -msmall-data-limit=0; }
arm() { build "$1" "${ARM_CC:-arm-none-eabi-gcc}" 0 0x20000000 -mthumb -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi="$2"; }
riscv riscv_ilp32d rv32imafdc_zicsr ilp32d
riscv riscv_ilp32f rv32imafc_zicsr ilp32f
riscv riscv_ilp32 rv32imac_zicsr ilp32
arm arm_hard hard
arm arm_soft softfp

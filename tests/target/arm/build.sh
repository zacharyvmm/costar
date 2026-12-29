#!/bin/sh
# Makes the files in data/: images, and what they do on QEMU 10.2.  Only
# needed after a change to conformance/ or programs/; the tests read data/.
#
#   CROSS=arm-none-eabi- QEMU=qemu-system-arm tests/target/arm/build.sh [NAME...]
#
# The files committed were made with GCC 15.2.1 (xPack arm-none-eabi).
set -eu
cd "$(dirname "$0")"
: "${CROSS:=arm-none-eabi-}" "${QEMU:=qemu-system-arm}"
export CROSS QEMU PYTHONDONTWRITEBYTECODE=1
mkdir -p data

# corpus CORE SEED BLOCKS
corpus() {
  python3 conformance/generate.py image "$1" "$2" "$3" "data/$1.elf"
  python3 conformance/generate.py expect "$1" "data/$1.elf" "data/$1.expected"
}

# program NAME SOURCE MACHINE CODE RAM FLAGS...
program() {
  name=$1 source=$2 machine=$3 code=$4 ram=$5
  shift 5
  # shellcheck disable=SC2086
  "${CROSS}gcc" "$@" -mthumb -masm-syntax-unified -Os -s -ffreestanding -fno-common -nostdlib -Wall -Wextra \
    -T programs/program.ld -Wl,--defsym,CODE="$code",--defsym,RAM="$ram",--build-id=none,-n,--no-warn-rwx-segments \
    "programs/$source.c" -lgcc -o "data/$name.elf"
  $QEMU -M "$machine" -display none -monitor none -serial none -kernel "data/$name.elf" \
    -semihosting-config enable=on,target=native </dev/null >"data/$name.txt" 2>&1
}

# freertos NAME FLAGS...: the kernel, its ARM_CM4F port, and freertos/main.c
freertos() {
  name=$1 kernel=../../../third_party/FreeRTOS-Kernel
  shift
  "${CROSS}gcc" "$@" -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -Os -s -ffunction-sections -fno-common \
    -Wall -Wextra -nostartfiles --specs=nano.specs -Ifreertos -I$kernel/include -I$kernel/portable/GCC/ARM_CM4F \
    -T programs/program.ld -Wl,--defsym,CODE=0,--defsym,RAM=0x20000000,--build-id=none,-n,--gc-sections,--no-warn-rwx-segments \
    freertos/main.c $kernel/tasks.c $kernel/queue.c $kernel/list.c $kernel/timers.c \
    $kernel/portable/MemMang/heap_4.c $kernel/portable/GCC/ARM_CM4F/port.c -o "data/$name.elf"
  $QEMU -M mps2-an386 -icount shift=5,sleep=off -display none -monitor none -serial none -kernel "data/$name.elf" \
    -semihosting-config enable=on,target=native </dev/null >"data/$name.txt" 2>&1
}

# stm32 NAME [SOURCE FLAGS...]: firmware for an STM32 board, which QEMU doesn't have
stm32() {
  name=$1 source=${2:-$1}
  shift; [ $# -eq 0 ] || shift
  "${CROSS}gcc" -mcpu=cortex-m4 -Wl,--defsym,RAM=0x20000000 "$@" -mthumb -Os -s -ffreestanding -fno-common -nostdlib -Wall -Wextra \
    -T programs/program.ld -Wl,--defsym,CODE=0x08000000,--build-id=none,-n,--no-warn-rwx-segments \
    "programs/$source.c" -lgcc -o "data/$name.elf"
}

# rp2040 NAME [SOURCE]: firmware for an RP2040, which QEMU doesn't have either
rp2040() {
  source=${2:-$1}
  "${CROSS}gcc" -mcpu=cortex-m0plus -mthumb -Os -s -ffreestanding -fno-common -nostdlib -Wall -Wextra --param=min-pagesize=0 \
    -T programs/rp2040.ld -Wl,--build-id=none,-n,--no-warn-rwx-segments "programs/$source.c" -lgcc -o "data/$1.elf"
  python3 programs/rp2040_checksum.py "data/$1.elf"
}

make_one() {
  case $1 in
    m0) corpus m0 100 1200 ;;
    m3) corpus m3 100 800 ;;
    m4) corpus m4 100 2000 ;;
    m7) corpus m7 100 2500 ;;
    m33) corpus m33 100 1500 ;;
    exceptions-m0) program "$1" exceptions_v6m microbit 0 0x20000000 -mcpu=cortex-m0 ;;
    exceptions-m3) program "$1" exceptions mps2-an385 0 0x20000000 -mcpu=cortex-m3 ;;
    exceptions-m4) program "$1" exceptions mps2-an386 0 0x20000000 -mcpu=cortex-m4 -mfloat-abi=softfp -mfpu=fpv4-sp-d16 ;;
    exceptions-m7) program "$1" exceptions mps2-an500 0 0x20000000 -mcpu=cortex-m7 -mfloat-abi=softfp -mfpu=fpv5-d16 ;;
    exceptions-m33)
      program "$1" exceptions mps2-an505 0x10000000 0x38000000 -mcpu=cortex-m33 -DV8M -mfloat-abi=softfp -mfpu=fpv5-sp-d16 ;;
    trustzone-m33)
      program "$1" trustzone mps2-an505 0x10000000 0x38000000 -mcpu=cortex-m33 -mcmse -mfloat-abi=softfp -mfpu=fpv5-sp-d16 ;;
    freertos) freertos "$1" ;;
    stm32_boots) stm32 "$1" ;;
    rp2040_cores) rp2040 "$1" ;;
    links-rp2040) rp2040 "$1" links ;;
    links-stm32) stm32 "$1" links -DSTM32 ;;
    links-stm32g) stm32 "$1" links -DSTM32G -mcpu=cortex-m0plus ;;
    links-stm32f7) stm32 "$1" links -DSTM32F7 -mcpu=cortex-m7 ;;
    links-stm32h7) stm32 "$1" links -DSTM32H7 -mcpu=cortex-m7 -Wl,--defsym,RAM=0x24000000 ;;
    freertos-tickless) freertos "$1" -DconfigUSE_TICKLESS_IDLE=1 ;;
    *) echo "nothing called $1" >&2; exit 2 ;;
  esac
}

[ $# -gt 0 ] || set -- m0 m3 m4 m7 m33 exceptions-m0 exceptions-m3 exceptions-m4 exceptions-m7 exceptions-m33 trustzone-m33 \
  freertos freertos-tickless stm32_boots rp2040_cores \
  links-rp2040 links-stm32 links-stm32g links-stm32f7 links-stm32h7
for name; do make_one "$name"; done

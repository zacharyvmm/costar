#!/bin/sh
# fetch_images.sh DIR: Alpine Linux's kernels and initramfs images for the
# qemu_linux_* tests, checked against their hashes.  Then configure costar with
# -DCOSTAR_QEMU_IMAGES=DIR.
set -eu
[ $# = 1 ] || { echo "usage: $0 DIR" >&2; exit 2; }
mirror=https://dl-cdn.alpinelinux.org/alpine/v3.23/releases
mkdir -p "$1/aarch64" "$1/riscv64"
cd "$1"

fetch() { # URL FILE SHA256
  [ -f "$2" ] && echo "$3  $2" | sha256sum --check --status && return
  curl --fail --location --silent --show-error --output "$2.part" "$1"
  echo "$3  $2.part" | sha256sum --check --quiet || { rm "$2.part"; exit 1; }
  mv "$2.part" "$2"
}

fetch $mirror/aarch64/netboot-3.23.8/vmlinuz-virt aarch64/vmlinuz-virt \
  4ac63d06e6cf5820905ffa7741292cfbe90fb0cf1edba4c42e871f6daf699437
fetch $mirror/aarch64/netboot-3.23.8/initramfs-virt aarch64/initramfs-virt \
  a497b544282f1e0558e03529ce99d515aabdf3cea06011fbbcc48604f482cacc
fetch $mirror/riscv64/alpine-uboot-3.23.8-riscv64.tar.gz riscv64/alpine.tar.gz \
  cd96d0249297ad9ae5a5b840183af8dc3c4c5107d646b020f3790a446346a0bf
tar -xzOf riscv64/alpine.tar.gz ./boot/initramfs-lts >riscv64/initramfs-lts
# QEMU doesn't decompress RISC-V kernels.
tar -xzOf riscv64/alpine.tar.gz ./boot/vmlinuz-lts | gunzip >riscv64/Image

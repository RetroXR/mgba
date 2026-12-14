#!/bin/sh
# Builds multi.gba with clang and lld: sh build.sh OUTDIR
set -e
cd "$(dirname "$0")"
out=${1:-.}
CC="clang-21 --target=armv4t-none-eabi -marm -O2 -ffreestanding -nostdlib -fno-builtin"
$CC -c crt0.s -o "$out/crt0.o"
$CC -c multi.c -o "$out/multi.o"
ld.lld -T link.ld "$out/crt0.o" "$out/multi.o" -o "$out/multi.elf"
/usr/lib/llvm-21/bin/llvm-objcopy -O binary "$out/multi.elf" "$out/multi.gba"

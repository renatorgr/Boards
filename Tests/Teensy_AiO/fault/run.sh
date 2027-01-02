#!/bin/bash
# The firmware's crash hook (faultHook, zSafety.ino) on a pretend Cortex-M7: README, "The crash hook".
# Needs: apt-get install gcc-arm-none-eabi qemu-system-arm. A zSafety.ino may be given (another version of it).
# SPDX-License-Identifier: GPL-3.0-or-later
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
src=${1:-$(ls -d "$here"/../../../Firmware/v*_AiO_WEB | sort -V | tail -1)/zSafety.ino}
out=${BUILD:-$(mktemp -d)}
mkdir -p "$out"
python3 - "$src" > "$out/hook.inc" <<'P'
import re, sys
s = open(sys.argv[1], encoding='utf-8').read().replace('\r\n', '\n')
stack = re.search(r'^extern "C" \{ DMAMEM .*faultStack\[.*$', s, re.M)
hook = re.search(r'^static void faultHook\(\) __attribute__\(\(naked\)\);\n.*?^\}\n', s, re.M | re.S)
if not hook: sys.exit('faultHook not found in ' + sys.argv[1])
print(stack.group(0) if stack else '')
print(hook.group(0))
P
arm-none-eabi-g++ -mcpu=cortex-m7 -mthumb -mfloat-abi=soft -O2 -ffreestanding -fno-exceptions -fno-rtti -nostdlib -Wno-pmf-conversions \
    -I"$out" -T "$here/fault.ld" "$here/fault.cpp" -o "$out/fault.elf"
timeout 20 qemu-system-arm -M mps2-an500 -display none -monitor none -serial none -semihosting-config enable=on,target=native -kernel "$out/fault.elf"

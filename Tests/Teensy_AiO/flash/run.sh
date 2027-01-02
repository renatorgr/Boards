#!/bin/bash
# The last copy of an update (flash_move, FlashTxx.c) on a pretend flash: README, "The last copy of an update".
# Needs g++-multilib. A FlashTxx.c may be given (another version of it, its FlashTxx.h beside it).
# SPDX-License-Identifier: GPL-3.0-or-later
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
src=${1:-$(ls -d "$here"/../../../Firmware/v*_AiO_WEB | sort -V | tail -1)/FlashTxx.c}
out=${BUILD:-$(mktemp -d)}
mkdir -p "$out"
flags=(-m32 -no-pie -fno-pie -O2 -D__IMXRT1062__ -DARDUINO_TEENSY41 -I"$here" -I"$(dirname "$src")")
gcc "${flags[@]}" -Wno-int-to-pointer-cast -c "$src" -o "$out/FlashTxx.o"
g++ "${flags[@]}" -std=c++17 "$here/flash.cpp" "$out/FlashTxx.o" -o "$out/flash"
"$out/flash"

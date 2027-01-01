#!/usr/bin/env bash
# run.sh - builds the real program of the wheel IMU node (Firmware/WheelImu_Node) for the PC and runs every scenario.
# Arguments go to the harness (--only <text>, --list). Part of the wheel IMU node's test harness (folder Tests/WheelImu_Node
# of the Boards repository). Needs g++ with 32-bit support (Ubuntu: apt install g++-multilib): the ESP32-C3 is a 32-bit chip.
# SANITIZE=0 builds without the address / undefined-behaviour checks (faster, less found).
# Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
# SPDX-License-Identifier: GPL-3.0-or-later
set -euo pipefail
cd "$(dirname "$0")"
SKETCH=$(cd ../../Firmware/WheelImu_Node && pwd)
BUILD=${BUILD:-build}
mkdir -p "$BUILD"
FLAGS=(-m32 -std=gnu++17 -funsigned-char -g -O1 -Wall -Wextra -Wno-unused-parameter)
if [ "${SANITIZE:-1}" = "1" ]; then FLAGS+=(-fsanitize=address,undefined -fno-omit-frame-pointer); fi

# the sketch as the Arduino IDE builds it, its two functions under names the bench can find
{
    echo "#line 1 \"$SKETCH/WheelImu_Node.ino\""
    cat "$SKETCH/WheelImu_Node.ino"
    echo 'extern "C" void node_setup() { setup(); }'
    echo 'extern "C" void node_loop() { loop(); }'
} > "$BUILD/node.cpp"
# a shared library: loaded again at every start of the node, so its variables start fresh
g++ "${FLAGS[@]}" -fPIC -shared -fno-gnu-unique -Ifake "$BUILD/node.cpp" -o "$BUILD/node.so" & a=$!
g++ "${FLAGS[@]}" -rdynamic -Ifake harness/*.cpp -ldl -o "$BUILD/harness" & b=$!
failed=0
wait $a || failed=1
wait $b || failed=1
if [ "$failed" = 1 ]; then echo "build failed" >&2; exit 2; fi

export WIMU_LIB_DIR="$BUILD" ASAN_OPTIONS=${ASAN_OPTIONS:-detect_leaks=0} UBSAN_OPTIONS=${UBSAN_OPTIONS:-halt_on_error=1:print_stacktrace=1}
exec "$BUILD/harness" --report "$BUILD/report.txt" "$@"

#!/usr/bin/env bash
# run.sh - the firmware's RFC 2217 code (zRfc2217.h, the receiver bridge) against pyserial's client on a real socket.
# Needs g++ and python3 with pyserial (pip install pyserial).
# Part of the Teensy test harness (folder Tests/Teensy_AiO of the Boards repository).
# Written 2026 by Claude (Anthropic) for renatorgr. The history of changes is in the README changelog and in the git log.
# Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
# SPDX-License-Identifier: GPL-3.0-or-later
set -euo pipefail
cd "$(dirname "$0")"
SKETCH=${SKETCH:-../../../Firmware/v4.5_AiO_WEB}
mkdir -p ../build
g++ -std=gnu++17 -O1 -Wall -Wextra -fsanitize=address,undefined -I"$SKETCH" server.cpp -o ../build/rfc2217-server
python3 test.py ../build/rfc2217-server

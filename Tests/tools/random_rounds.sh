#!/usr/bin/env bash
# random_rounds.sh <harness folder> <first round> <rounds> : the random careless user (harness/user_random.cpp), many rounds
# For example: Tests/tools/random_rounds.sh Tests/Teensy_AiO 1000 300
# Builds without the memory checks (five times faster; run.sh's own 24 rounds have them), runs the rounds on every
# processor, and cuts each one that broke a rule down to the events needed for it (shrink.py). Exit code 1 then.
# Part of the test harnesses (folder Tests of the Boards repository).
# Written 2026 by Claude (Anthropic) for renatorgr. The history of changes is in the README changelogs and in the git log.
# Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
# SPDX-License-Identifier: GPL-3.0-or-later
set -euo pipefail
TOOLS=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$TOOLS/../.." && pwd)
cd "$1"
FIRST=$2 ROUNDS=$3 B=build/random JOBS=$(nproc)
mkdir -p "$B"
SANITIZE=0 BUILD=$B RANDOM_ROUNDS=0 ./run.sh --list > /dev/null 2> "$B/build.txt" || { tail -20 "$B/build.txt"; exit 2; }

export TEENSY_LIB_DIR=$B MODULE_LIB_DIR=$B XIAO_LIB_DIR=$B BOARDS_REPO=$REPO TEENSY_HEX=$REPO/Firmware/v4.5_AiO_WEB/v4.5_AiO_WEB.ino.hex
EACH=$(( (ROUNDS + JOBS - 1) / JOBS ))
rm -f "$B"/rounds-*.txt
for ((j = 0; j < JOBS; j++)); do
    RANDOM_FIRST=$((FIRST + j * EACH)) RANDOM_ROUNDS=$EACH "$B/harness" --known known-bugs.txt --only random- --report "$B/rounds-$j.md" > "$B/rounds-$j.txt" 2>&1 &
done
wait || true
grep -h "checks passed" "$B"/rounds-*.txt | sed 's/, report:.*//'
BROKEN=$(grep -hE "^(BUG|CRASH)" "$B"/rounds-*.txt | sed -E 's/^(BUG|CRASH) +random-([0-9]+)-.*/\2/' || true)
[ "$(grep -l "checks passed" "$B"/rounds-*.txt | wc -l)" = "$JOBS" ] || { echo "a part of the rounds did not end"; exit 2; }
if [ -z "$BROKEN" ]; then echo "$((EACH * JOBS)) rounds from $FIRST on: every rule held"; exit 0; fi
for r in $(echo "$BROKEN" | head -10); do python3 "$TOOLS/shrink.py" . "$r" "$B"; done
echo "$(echo "$BROKEN" | wc -l) of $((EACH * JOBS)) rounds broke a rule: $(echo $BROKEN)"
exit 1

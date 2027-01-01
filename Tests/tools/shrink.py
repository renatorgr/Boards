#!/usr/bin/env python3
# shrink.py - a random round that broke a rule (a harness's harness/user_random.cpp), cut down to the events that are needed for it.
# Part of the test harnesses (folders Tests/Teensy_AiO, ESP32_Modules, XIAO_ESP32 and WheelImu_Node of the Boards repository).
# Written 2026 by Claude (Anthropic) for renatorgr. The history of changes is in the README changelog and in the git log.
# Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
# SPDX-License-Identifier: GPL-3.0-or-later
"""Tests/tools/shrink.py <harness folder> <round> [<build folder>]   (after the folder's run.sh, which builds it; default: build)
For example: Tests/tools/shrink.py Tests/Teensy_AiO 3010

Takes the round's events away one at a time and keeps each one away whose absence still breaks the same rule.
Prints what is left and how to run it."""
import os
import re
import subprocess
import sys


def run(here, build, number, keep):
    repo = os.path.dirname(os.path.dirname(here))
    sketch = os.path.join(repo, "Firmware", "v4.5_AiO_WEB")
    env = dict(os.environ, TEENSY_LIB_DIR=build, MODULE_LIB_DIR=build, XIAO_LIB_DIR=build, WIMU_LIB_DIR=build, RANDOM_ROUNDS="1", RANDOM_FIRST=str(number),
               ASAN_OPTIONS="detect_leaks=0", BOARDS_REPO=repo, TEENSY_HEX=os.path.join(sketch, "v4.5_AiO_WEB.ino.hex"))
    if keep is not None:
        env["RANDOM_KEEP"] = ",".join(map(str, keep)) or "none"     # (none: no number in it, so no event)
    report = os.path.join(build, "shrink.md")
    out = subprocess.run([os.path.join(build, "harness"), "--known", "known-bugs.txt", "--only", f"random-{number}-", "--report", report],
                         cwd=here, env=env, capture_output=True, text=True).stdout
    broken = sorted({re.sub(r":.*", "", l.strip()) for l in out.splitlines() if l.startswith("      BUG")} | ({"CRASH"} if "\nCRASH" in "\n" + out else set()))
    with open(os.path.join(here, report), encoding="utf-8") as f:
        events = re.search(r"events (.*)", f.read())
    return broken, out, events.group(1) if events else ""


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    here, number, build = os.path.abspath(sys.argv[1]), int(sys.argv[2]), sys.argv[3] if len(sys.argv) > 3 else "build"
    broken, out, events = run(here, build, number, None)
    if not broken:
        sys.exit(f"round {number} breaks nothing")
    listed = re.split(r"; (?=\[\d+\])", events)
    for rule in broken:
        keep = list(range(len(listed)))
        for e in list(reversed(keep)):
            less = [k for k in keep if k != e]
            if rule in run(here, build, number, less)[0]:
                keep = less
        _, out, _ = run(here, build, number, keep)
        print(f"{rule}\n  needs {len(keep)} of {len(listed)}:")
        for k in keep:
            print("   ", listed[k])
        print("  " + next((l.strip() for l in out.splitlines() if l.strip().startswith(rule)), "")[:600])
        print(f"  RANDOM_FIRST={number} RANDOM_ROUNDS=1 RANDOM_KEEP={','.join(map(str, keep)) or 'none'} ./run.sh --only random-")


if __name__ == "__main__":
    main()

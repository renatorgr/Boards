#!/usr/bin/env python3
# test.py - pyserial's RFC 2217 client (the reference COM-port-over-the-network client) against the firmware's
# RFC 2217 code (zRfc2217.h, on a real socket in server.cpp): the way a COM port program on the PC uses it during a
# u-blox firmware update. Speed 460800, data with 0xFF bytes in it, speed to 9600 (the receiver's safeboot), more
# data, back to 460800, the modem lines, a buffer purge. Exit code 1 on a failure.
# Part of the Teensy test harness (folder Tests/Teensy_AiO of the Boards repository).
# Written 2026 by Claude (Anthropic) for renatorgr. The history of changes is in the README changelog and in the git log.
# Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
# SPDX-License-Identifier: GPL-3.0-or-later
import os
import subprocess
import sys
import tempfile
import time

import serial

here = os.path.dirname(os.path.abspath(__file__))
server = sys.argv[1]
fails = []


def check(ok, what):
    print(("ok   " if ok else "FAIL ") + what)
    if not ok:
        fails.append(what)


def read_exact(s, n, timeout=5.0):
    got = b""
    end = time.time() + timeout
    while len(got) < n and time.time() < end:
        got += s.read(n - len(got))
    return got


with tempfile.TemporaryDirectory() as tmp:
    pfile, lfile = os.path.join(tmp, "port"), os.path.join(tmp, "log")
    proc = subprocess.Popen([server, pfile, lfile])
    for _ in range(100):
        if os.path.exists(pfile) and open(pfile).read().strip():
            break
        time.sleep(0.05)
    port = int(open(pfile).read())

    # opening sets 460800 8N1 and waits for each answer: pyserial raises if one does not come
    s = serial.serial_for_url(f"rfc2217://127.0.0.1:{port}?timeout=3", baudrate=460800, timeout=1)
    check(True, "pyserial opened the port at 460800 8N1 (every setting answered)")

    block1 = bytes(range(256)) * 4 + b"\xff\xff\xb5\x62"           # every byte value, 0xFF doubled on the way
    s.write(block1)
    back = read_exact(s, len(block1))
    check(back == block1, f"{len(block1)} bytes with 0xFF in them through and back unchanged")

    s.baudrate = 9600                                               # waits for the server's answer
    check(True, "speed 9600 answered")
    block2 = b"\x55\x55" + bytes([0xFF, 0x00, 0xFF]) * 50          # a training sequence and more 0xFF
    s.write(block2)
    check(read_exact(s, len(block2)) == block2, "data after the speed change through and back")

    s.baudrate = 460800
    check(True, "speed 460800 answered")
    check(s.cts and s.dsr and s.cd, "modem lines CTS, DSR and CD read on")
    s.reset_input_buffer()
    s.reset_output_buffer()
    s.write(b"end")
    check(read_exact(s, 3) == b"end", "data after the purge")
    s.close()
    proc.wait(timeout=5)

    log = open(lfile).read().split("\n")
    print("server log:", log)
    check(f"BAUD 9600 after {len(block1)}" in log, "9600 applied after the first block, before the second")
    check(f"BAUD 460800 after {len(block1) + len(block2)}" in log, "460800 applied after the second block")
    purges = [l.split() for l in log if l.startswith("PURGE")]
    check(any(p[1] == "1" for p in purges) and any(p[2] == "1" for p in purges),
          "both purges seen: receive buffer (reset_input_buffer) and transmit buffer (reset_output_buffer)")
    end = [l for l in log if l.startswith("END")]
    check(bool(end) and " rfc 1" in end[0] and " unknown 0" in end[0] and " lost 0" in end[0],
          "client agreed to RFC 2217, no unknown command, no answer lost")
    check(bool(end) and f"data {len(block1) + len(block2) + 3}" in end[0], "every data byte arrived once")

print("RFC 2217 interop:", "FAILED " + str(len(fails)) if fails else "all passed")
sys.exit(1 if fails else 0)

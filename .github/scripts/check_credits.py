#!/usr/bin/env python3
# check_credits.py - what of others is in the programs is named in a README's credits.
# Fails on a library a program includes, or a link to another GitHub project in a program, a page or a board's script,
# that no "Credits" part of a README names. What nobody says came from somewhere it can't see: that is the writer's.
# A new library: add its header below with the name its credits use, and its line (who, link, licence) to the README.
# Usage: python3 .github/scripts/check_credits.py [folder]
# Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING).
# SPDX-License-Identifier: GPL-3.0-or-later
import re
import subprocess
import sys
from pathlib import Path

ESP32, TEENSY, C = "arduino-esp32", "Teensy core", None  # C: the language's own headers
LIBRARIES = {
    "FlexCAN_T4.h": "FlexCAN_T4", "NativeEthernet.h": "NativeEthernet", "NativeEthernetUdp.h": "NativeEthernet",
    "EtherCard.h": "EtherCard",
    "Arduino.h": TEENSY, "WProgram.h": TEENSY, "kinetis.h": TEENSY, "Wire.h": TEENSY, "SPI.h": TEENSY,
    "EEPROM.h": TEENSY, "IPAddress.h": TEENSY,
    **{h: ESP32 for h in ("WiFi.h", "WiFiUdp.h", "WebServer.h", "DNSServer.h", "ESPmDNS.h", "ETH.h", "Preferences.h",
                          "Update.h", "sdkconfig.h", "lwip/sockets.h", "driver/gpio.h", "driver/twai.h")},
    **{h + ".h": C for h in ("errno", "limits", "malloc", "math", "stdarg", "stddef", "stdint", "stdio", "stdlib", "string")},
}
OWN = ("renatorgr/", "agopengps-official/")
# A link in a comment of SparkFun's own library, to a discussion of theirs.
NOT_A_CREDIT = {"sparkfun/sparkfun_mpu-9250-dmp_arduino_library"}
PROGRAMS = (".ino", ".h", ".cpp", ".c")
SOURCE = PROGRAMS + (".py", ".js", ".html", ".scad")
LINK = re.compile(r"(?<!api\.)github\.com/([\w.-]+/[\w.-]+)", re.I)


def files(root):
    try:
        out = subprocess.run(["git", "ls-files", "-z"], cwd=root, capture_output=True, check=True).stdout.decode()
        return [n for n in out.split("\0") if n]
    except (subprocess.CalledProcessError, FileNotFoundError):
        return [p.relative_to(root).as_posix() for p in root.rglob("*") if p.is_file()]


def read(path):
    return path.read_text(encoding="utf-8", errors="replace")


def credits_of(root, names):
    """The text of every README's parts titled Credits."""
    parts = []
    for name in names:
        if name.endswith("README.md"):
            on = False
            for line in read(root / name).split("\n"):
                if re.match(r"#{1,2} ", line):
                    on = "credit" in line.lower()
                elif on:
                    parts.append(line)
    return "\n".join(parts).lower()


def problems(root):
    names = files(root)
    known = credits_of(root, names)
    own = {n.rsplit("/", 1)[-1] for n in names if not n.startswith("Tests/")}  # Tests/ has pretend libraries of the same names
    for name in sorted(names):
        if not name.endswith(SOURCE) or name.startswith(("Tests/", ".github/")):
            continue
        for n, line in enumerate(read(root / name).split("\n"), 1):
            inc = re.match(r"\s*#\s*include\s*[<\"]([^>\"]+)[>\"]", line)
            if inc and name.endswith(PROGRAMS) and inc.group(1) not in own:
                header = inc.group(1)
                if header not in LIBRARIES and not re.match(r"esp_\w+\.h$", header):
                    yield name, n, f"the library {header} is not known: say whose it is in the README's credits and in check_credits.py"
                elif LIBRARIES.get(header, ESP32) and LIBRARIES.get(header, ESP32).lower() not in known:
                    yield name, n, f"{LIBRARIES.get(header, ESP32)} ({header}) is in no README's credits"
            for m in LINK.finditer(line):
                repo = m.group(1).lower().rstrip("/.").removesuffix(".git")
                if not repo.startswith(OWN) and repo not in NOT_A_CREDIT and "github.com/" + repo not in known:
                    yield name, n, f"github.com/{m.group(1)} is in no README's credits"


def main():
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[2]
    bad = list(problems(root))
    for name, line, what in bad:
        print(f"::error file={name},line={line}::{what}")
    print(f"{len(bad)} thing(s) of others without their credit." if bad else "Every library and project linked in the programs is in a README's credits.")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())

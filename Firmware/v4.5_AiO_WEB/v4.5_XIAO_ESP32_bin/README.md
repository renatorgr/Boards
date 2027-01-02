# The XIAO program, already compiled (v4.5)

The same program (`v4.5_XIAO_ESP32`, for the Teensy firmware v4.5_AiO_WEB), compiled for both XIAO boards.

The ESP32C3 and the ESP32S3 are different chips: each needs its own file.

**Built:** 2 Jan 2027 (C3 00:12, S3 00:12 UTC). This build has:

- rates written in Hz on the page, in Messages and in Status ("PGN 254 100 Hz", not "100/s")
- the WiFi bridge: a tablet with no network cable runs the program on the XIAO's network (off from new, switched on in the WiFi tab)
- the link task: a slow browser no longer holds up the bridge or the link to the Teensy
- the bridge's part for the section modules on the XIAO's WiFi
- the XIAO's own network on the module's numbers (192.168.5.x) while the bridge is on
- the module's (Teensy's) page through the XIAO (port 8080; it needs the Teensy firmware of the same day)
- the section modules on its WiFi passed to the Teensy for its Machine tab (Teensy firmware of 22 Nov evening)
- the module's page that waits when the XIAO is short of memory
- «Done on this device» for the sign-in notice
- the dot at the top of the page in three colours: green, orange when no program talks, red
- a note when the XIAO is short of memory: when, and what it was doing (Status, and Messages a line each)
- an install (the XIAO's or the module's firmware) that checks the password before the file is sent: a wrong one is said at once
- a green dot on the Firmware button when a newer XIAO or module firmware is on GitHub
- the module's page that, short of memory, still lets go of a phone that left
- a restart that waits while a tablet steers through the WiFi bridge
- the official machine module heard on the XIAO's WiFi (for the Teensy's Machine tab)
- the search for the other network that stops within half a second of a program starting, also while the page waits for a slow browser
- the WiFi bridge that takes only what comes in on the XIAO's own WiFi (nothing from the other network, whatever address it claims)
- a restart that waits for a tablet that steers also when the bridge was just saved as off
- the module's page refused to the other network also when asked to the XIAO's own address
- the page's readings that go pale when the XIAO or the module stops answering

Compiled in the cloud with the ESP32 core 3.3.12 (arduino-cli, the board's default settings, the same as in the program's README).

When the program in `v4.5_XIAO_ESP32` changes:

- Compile these files again and upload them over the old ones, with the same names.
- **Install from GitHub** on the XIAO page offers a file when it was compiled later than the program running on the XIAO (the date is read from the file).

| File | What for |
|---|---|
| `v4.5_XIAO_ESP32C3.bin` | XIAO ESP32C3: update over WiFi (XIAO page → Firmware) |
| `v4.5_XIAO_ESP32S3.bin` | XIAO ESP32S3: update over WiFi (XIAO page → Firmware) |
| `v4.5_XIAO_ESP32C3_USB.bin` | XIAO ESP32C3: first install over USB-C, at address 0x0 |
| `v4.5_XIAO_ESP32S3_USB.bin` | XIAO ESP32S3: first install over USB-C, at address 0x0 |

If you choose the file for the other XIAO, the page refuses it before sending it.

## First install over USB-C, without the Arduino IDE

On the computer, with Chrome or Edge:

1. XIAO **off the AiO board**, connected to the computer over USB-C.
2. Open https://espressif.github.io/esptool-js/
3. Baudrate 921600 → **Connect** → choose the XIAO's port.
   - If the port does not show up: unplug the cable, hold the XIAO's **BOOT** button, plug the cable in with BOOT held, then let go.
4. In **Flash Address** type `0x0` (the page may show another value) and choose the `…_USB.bin` file for your XIAO (C3 or S3).
5. **Program**. When it is done, press the XIAO's **RESET** button (or unplug the cable and plug it in again).
6. The XIAO creates the network `XIAO-xxxx`, password `agopengps`.

It can also be installed from the Arduino IDE, by compiling the program (see the program's README).

## Later: update over WiFi

1. Phone on the XIAO's network → page → **Firmware** → **Install from a file…**
2. Choose the `.bin` **without** "_USB" for your XIAO. A `_USB.bin` is refused there.
3. The box says what is inside → password → **Install**.

- The WiFi settings are kept.
- Or, when the phone has internet: **Firmware → Install from GitHub** downloads the right file from github.com/renatorgr/Boards by itself (see the program's README).

## Credits and licence

- Program written by Claude (Anthropic) for renatorgr.
- The link to the Teensy uses the protocol of the ESP32 bridge of the official AgOpenGPS firmware v26.
- **Licence:** GNU GPL v3 or later (file `COPYING` in the program folder `v4.5_XIAO_ESP32`), WITHOUT ANY WARRANTY.

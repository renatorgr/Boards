# The wheel IMU node, already compiled

The program in [`../WheelImu_XIAO`](../WheelImu_XIAO) (node v1), compiled for both XIAO boards: each chip needs its own
file. How to install it: that folder's README, [Install (USB-C)](../WheelImu_XIAO/README.md#install-usb-c).

**Built:** 17 Dec 2026, 23:36 UTC, with the ESP32 core 3.3.12 (arduino-cli, the board's default settings).

| File | What for |
|---|---|
| `WheelImu_XIAO_C3_USB.bin` | XIAO ESP32-C3: install over USB-C, at address 0x0 |
| `WheelImu_XIAO_S3_USB.bin` | XIAO ESP32-S3: install over USB-C, at address 0x0 |

Each file holds the start-up loader, the partition table and the program, so the XIAO needs nothing else. When the
program changes, compile these again and put them here under the same names.

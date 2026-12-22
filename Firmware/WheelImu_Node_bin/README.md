# The wheel IMU node, already compiled

The program in [`../WheelImu_Node`](../WheelImu_Node) (node v3), compiled for the wheel IMU board's ESP32-C3. How to
install it: that folder's README, [Install (USB-C)](../WheelImu_Node/README.md#install-usb-c).

**Built:** 22 Dec 2026, 09:34 UTC, with the ESP32 core 3.3.12 (arduino-cli, board XIAO_ESP32C3, its default settings).

| File | What for |
|---|---|
| `WheelImu_Node.bin` | the wheel IMU board: install over USB-C, at address 0x0 |

The file holds the start-up loader, the partition table and the program, so the board needs nothing else. When the
program changes, compile it again and put it here under the same name.

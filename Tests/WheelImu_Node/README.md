# Wheel IMU node harness

Runs the real **program of the wheel IMU board** (`Firmware/WheelImu_Node`) on a PC, with no board. Around it:

- the board's own IMU, an LSM6DSK320X on SPI: its registers, its fusion, its gyro;
- a TM171 (25 or 100 Hz) or a BNO085 (UART-RVC) on J5, fitted upright or upside down;
- the CAN bus, and the AiO board that listens on it;
- the steered wheel's knuckle, which turns with the tractor and the wheels.

What the AiO board makes of those frames (the wheel angle, steering by it) is the [Teensy harness](../Teensy_AiO)'s, with a wheel IMU in a third of its random rounds.

This is not a compile for the ESP32-C3: the program is built for the PC, with a pretend core.

## Changelog

One row per day, in short; the details are in the sections of this file (the links). Older changes are in the git history.

| Date | What changed |
|---|---|
| 1 Jan 2027 | First version: a careful user with five boards, and mistakes and failures drawn at random ([What is checked](#what-is-checked)). One fault [found](#what-it-found) and fixed. |

## Running it

On Linux (or in a cloud session) with a 32-bit capable compiler:

```sh
sudo apt install g++-multilib                          # once
Tests/WheelImu_Node/run.sh                             # build it and run everything (20 seconds)
Tests/WheelImu_Node/run.sh --only random-7-            # some of it
Tests/tools/random_rounds.sh Tests/WheelImu_Node 1 20000     # many rounds, quickly (a minute)
```

One line per scenario (`ok`, `BUG`, `CRASH`); the details are in `build/report.txt`. The exit code is 1 when something that must hold does not.

On GitHub the **Wheel IMU node harness** check runs it on every pull request that changes the program or this folder, and the **Random careless user** plays 20,000 new rounds every night.

## What is checked

The AiO board takes the changes of the yaw while the frames say "valid", and starts again after one that does not, or after 0.2 s without any. So, in every scenario:

- from one valid frame to the next ones the yaw changes as the knuckle turned, to half a degree;
- "valid" only with a yaw of the last 0.1 s;
- the same IMU from one start to the next;
- with the bus right, a frame at least every 60 ms;
- its rate: standing, under 0.5 °/s; turning, the turn;
- nothing holds the program up for 0.1 s.

**The careful user** starts each board (its own IMU, a TM171 at 25 or 100 Hz, a BNO085, a TM171 beside a dead IMU), upright and upside down, and drives 5 minutes of turns and stops.

**The random rounds** are 32 s of driving with 2 to 8 of these, drawn from the round's number, then everything put right, and within 5 s it must send valid yaws again with no restart:

- the plug of J5 out, rubbish on J5, bytes wrong on the way;
- the board's IMU without its settings (a dip of its supply), or not answering;
- the AiO board off or the CAN plug out, the CAN wires on each other, the CAN controller that does not start;
- the node without power.

## What it found

| | What | |
|---|---|---|
| 1 | The board's IMU was asked only at power-up. One that did not answer then left the node without an IMU until its power was taken off and on again. | fixed in node v4, 1 Jan 2027 |

## What it does not show

- The real chips: the LSM6DSK320X, the TM171 and the BNO085 are written from their documents and from what the Teensy firmware reads.
- Two bytes wrong in one BNO085 frame can leave its sum right. The AiO board judges that yaw, by how far it jumps.

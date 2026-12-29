# 1. Overview

This specification describes `pico_lsm6ds3_ros2` completely enough to write it again without seeing
the code. Each chapter from 2 on is one work package. Agents (or people) can work on different
chapters at the same time, because the interfaces between them are fixed here, word for word.

| Chapter | Files it owns | Needs the interface of |
|---|---|---|
| [2. Build and packaging](02-build-and-packaging.md) | `CMakeLists.txt`, `package.xml`, `setup.cfg`, `.clang-format` | all file names below |
| [3. Report](03-report.md) | `src/report.{hpp,cpp}` | |
| [4. Time mapping](04-time-mapping.md) | `src/timesync.{hpp,cpp}`, `src/ring_buffer.hpp` | 3 |
| [5. Rest and gyro bias](05-rest-and-bias.md) | `src/stationary.{hpp,cpp}` | 3, 4 (`RingBuffer`) |
| [6. Pipeline](06-pipeline.md) | `src/imu_pipeline.{hpp,cpp}` | 3, 4, 5 |
| [7. Event device](07-event-device.md) | `src/evdev_device.{hpp,cpp}` | |
| [8. Driver node](08-driver-node.md) | `src/imu_driver.{hpp,cpp}` | 3, 5, 6, 7 |
| [9. Launch and fusion](09-launch-and-fusion.md) | `launch/`, `config/`, `rviz/` | 8 (names, parameters) |
| [10. Python driver](10-python-driver.md) | `pico_lsm6ds3_ros2/` | behaviour of 3, 4, 5, 6, 8 |
| [11. Tests](11-tests.md) | `test/` | 3 to 8, 10 |

## How to read it

- **Must** marks a requirement. Text under *Why* gives the reason, so that nobody simplifies the
  requirement away.
- A header shown in full is the interface: names, types, defaults and order of public members are
  fixed. Private members are one that works; an implementation can change them.
- A chapter is done when its *Acceptance* section holds.
- When the code changes, the chapter changes in the same commit.

## What it is

A ROS 2 Jazzy driver for an IMU made of a Raspberry Pi Pico and an LSM6DS3 or LSM6DS3TR-C sensor. The
Pico runs the firmware [pico-lsm6ds3-hid](https://github.com/teknoman117/pico-lsm6ds3-hid) and is a
USB HID device; Linux shows it as an event device (evdev). The driver publishes angular velocity and
linear acceleration, about 210 times a second, with

- stamps from the Pico's clock, mapped to ROS time, without the jitter of USB, and
- the gyro's offset measured at rest and removed.

`imu_filter_madgwick`, a package from elsewhere, adds the orientation.

The driver exists twice, with the same behaviour: a C++ component, `pico_lsm6ds3_ros2::ImuDriver`
(also an executable, `driver_node`), and a Python node (`driver`). The C++ one is the default. The
Python one is a fallback and the reference for the tests.

## Requirements that shape the design

1. **Nothing here may end the process, or block it.** Other nodes live in it.
2. **The executor never waits for the device.** A thread of the node reads it.
3. **Nothing is polled.** The reader sleeps in the kernel until a report arrives, the device goes away
   or the node stops.
4. **The device can come and go**, and after each power-up its clock, its sequence and its gyro offset
   are new.
5. **The host's clock can step**, forward and back. The stamps follow it at once.
6. **The logic is free of ROS and of the device**, so that tests can feed it recorded or synthetic
   events, and both languages can be compared.
7. **No process-wide state**: no signal handlers, no `static` variables that change, no
   `RCLCPP_*_THROTTLE` (its state is a `static`, shared by all nodes of the class).

## Structure

```
      imu_core (static library, no ROS)                    pico_lsm6ds3_driver (shared library)
 ┌───────────────────────────────────────────┐       ┌───────────────────────────────────────────┐
 │ EvdevDevice ── events ──> ReportAssembler │       │ ImuDriver                                 │
 │                                │          │       │   reader thread: device, assembler,       │
 │                            RawReport      │<──────│     pipeline, publishers                  │
 │                                v          │       │   executor: odometry, diagnostics         │
 │ ImuPipeline: SequenceTracker,             │       └───────────────────────────────────────────┘
 │   TimestampMapper, Scaler,                │
 │   ImuStationaryDetector, GyroBiasEstimator│
 └───────────────────────────────────────────┘
```

## Life of a report

1. The kernel turns a HID report into events: one for each value that changed, then `SYN_REPORT`, all
   with the time the USB transfer completed.
2. `ReportAssembler` keeps the last value of every field, and gives a `RawReport` at `SYN_REPORT`.
3. `ImuPipeline` counts losses and flags, maps the Pico's time to host time, converts to SI units,
   decides whether the IMU is at rest, updates the bias and subtracts it.
4. `ImuDriver` logs, and publishes the message.

## Clocks

| Clock | Used for |
|---|---|
| the Pico's, µs modulo 2^31 | what a stamp is made from |
| `CLOCK_REALTIME`, the kernel's event times | mapping the Pico's time; the stamps; the age of the odometry. It can step |
| `steady_clock` (Python: `time.monotonic()`) | every timeout, period and rate |

No decision uses the node's ROS clock, which can be simulated. (Only the timer of the diagnostics
runs on it.)

## Conventions

- Units are SI: rad/s, m/s², seconds, °C. Axes are the sensor's.
- The code styles are in `.claude/rules/`, and `.clang-format`.
- Every source file starts with an `SPDX-License-Identifier: Apache-2.0` comment.
- C++ is in the namespace `pico_lsm6ds3_ros2`. Headers stay in `src/`: none is installed.

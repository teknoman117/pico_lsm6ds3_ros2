# 11. Tests

**Owns:** `test/`. **Needs:** the interfaces of chapters [3](03-report.md) to [8](08-driver-node.md)
and [10](10-python-driver.md).

No test needs the device. They are written against the interfaces, so they can be written before the
code.

| File | Tests |
|---|---|
| `test_report.{cpp,py}`, `test_timesync.{cpp,py}`, `test_stationary.{cpp,py}` | the *Acceptance* lists of chapters 3, 4 and 5, the same cases in both languages |
| `test_imu_driver.cpp` | the component without a device |
| `replay.cpp`, `test_cpp_matches_python.py` | both languages on the same events |
| `virtual_imu.py`, `test_virtual_device.py` | both drivers on a virtual device |

## `test_imu_driver`

`device` is a path that does not exist, intra-process communication is on.

- Stopping: with `reconnect_interval` 3600, the destructor returns within 0.5 s.
- Refused: `stationary_source` `lidar`; `samples_per_report` 0; two variances; `reconnect_interval` 0;
  −1 for `stationary_window`, `time_sync_window` and `time_sync_drift_window`; an integer `frame_id`.
- Unloading: a multi-threaded executor with 4 threads, odometry every 100 µs, diagnostics every 0.5 ms
  (`diagnostic_updater.period`), retries every 1 ms. 30 times: create a node, add it, wait 20 ms,
  remove it, destroy it. Nothing may crash.

## `test_cpp_matches_python`

It makes 130 s of events with a fixed random seed, one report every 4756 µs, and gives them to
`replay` and to the Python driver's own `_stream()` on a fake device, once for each stationary source.
The stream has: the timestamp's wrap after 15 s, a clock drift of −60 ppm, latencies from 0.2 to 1.7 ms
and rarely 30 ms more, only the values that changed, odometry at 50 Hz, motion, and once each

| At | What |
|---|---|
| 20 s | 3 reports lost |
| 30 s | `SYN_DROPPED` in a report |
| 35 s | 0.1 s of sensor errors |
| 55 s | the Pico restarts, after 0.6 s of silence |
| 70 s, 80 s | the host's clock steps by +2 s, and by −0.25 s |
| 90 s | the device is opened again after 3 s |

Same number of messages and the same counters, with 3 restarts of the time mapping. Stamps differ by
at most 0.5 µs, all else by at most 1e-9. *Why not 0:* Python's `sum()` corrects rounding errors.

**`replay`** reads commands from stdin, one per line:

```
source imu|odom|both
open <steady s> <10 axis values, in the order of kFieldCodes>
state <10 axis values>                       the device's current values, for a resync
odom <host s> <vx> <vy> <wz>
ev <steady s> <sec> <usec> <type> <code> <value>
```

It prints `imu <stamp> <3 rates> <3 accelerations>` for each message, with `%.17g`, and at the end
`status` with: reports, published, lost, gaps, samples missed, USB busy, errors, time sync restarts,
bias initialized (0 or 1), stationary (0 or 1), drift in ppm, latency in s, and the three biases.

## `virtual_imu.py`

A program that makes a device with `/dev/uinput`: the firmware's axes, name `LSM6DS3`, vendor `2e8a`, a
report every 4756 µs, at rest with a gyro offset and noise. Its first argument is a link that it makes
to the event node; `--fuzz` gives the gyro axes a fuzz of 16. It prints one line when it is ready. Then
it takes commands on stdin: `gap`, `flags <n>`, `restart`, `burst <n>`, `silence`, `resume`, `unplug`,
`plug`. In a container without udev it makes the event node itself, if it is root.

## `test_virtual_device`

Runs `driver` and `driver_node` on it, one after the other. **It must be skipped** unless
`PICO_LSM6DS3_UINPUT` is `1`, because it adds an input device to the computer.

For each: the rate, increasing stamps, the message's fields, rates of 0 and an acceleration of 9.81 at
rest; the diagnostics' level and message after each command; that the bias is measured again after
`restart` and after `plug`; that unplugging is noticed while the device is silent. For the full queue,
the driver is stopped (`SIGSTOP`) during a burst of 200 reports: a running one can be fast enough to
lose nothing. Then: both drivers
have logged the same texts and have the same diagnostics keys. The comparison leaves out the numbers, and
takes `device node removed` for `No such device` (chapter 10, *Differences*).

## Acceptance

`colcon test --packages-select pico_lsm6ds3_ros2` passes, and with access to `/dev/uinput` also with
`PICO_LSM6DS3_UINPUT=1`.

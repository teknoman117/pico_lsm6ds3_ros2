# 10. Python driver

**Owns:** `pico_lsm6ds3_ros2/`: `__init__.py`, `report.py`, `timesync.py`, `stationary.py`,
`driver_node.py`, `measure_noise.py`. **Needs:** the behaviour in chapters [3](03-report.md),
[4](04-time-mapping.md), [5](05-rest-and-bias.md), [6](06-pipeline.md) and [8](08-driver-node.md).

The same driver in Python, with `rclpy` and `python3-evdev`, always in its own process. Those chapters
hold for it: the same steps in the same order, the same formulas in the same order of operations, the
same topics, parameters, logs and diagnostics. This chapter gives the Python names, and the
differences.

The names are part of the interface, private ones too: `test_cpp_matches_python.py` runs the driver's
own methods without a node.

## `report.py`

- The kernel's codes: `EV_SYN` 0, `EV_ABS` 3, `SYN_REPORT` 0, `SYN_DROPPED` 3, and `ABS_X`, `ABS_Y`,
  `ABS_Z`, `ABS_RX`, `ABS_RY`, `ABS_RZ`, `ABS_THROTTLE`, `ABS_RUDDER`, `ABS_WHEEL`, `ABS_MISC`. They are
  defined here, so that the tests need no `evdev`.
- `CODE_GYRO`, `CODE_ACCEL` (tuples, x y z), `CODE_TIMESTAMP`, `CODE_SEQUENCE`, `CODE_TEMPERATURE`,
  `CODE_FLAGS`; `ALL_CODES` is all of them in that order.
- `FLAG_SAMPLE_MISSED` 1, `FLAG_USB_BUSY` 2, `FLAG_ERROR` 4; `WRAP` 2^31;
  `TEMPERATURE_LSB_PER_DEGC`, a dictionary by device name.
- `RawReport`, a dataclass: `gyro`, `accel` (tuples), `timestamp`, `sequence`, `temperature`, `flags`,
  `host_time`.
- `ReportAssembler(initial=None)`: `feed(etype, code, value, host_time)` returns a report or `None`;
  attribute `dropped`; `resync(values)`. `initial` and `values` are dictionaries by code; other codes in
  them are ignored.
- `Scaler(samples_per_report=8, gyro_mdps_per_lsb=17.50, accel_mg_per_lsb=0.122,
  temperature_lsb_per_degc=16.0)`: `gyro(sums)`, `accel(sums)` (tuples of any length),
  `temperature(raw)`; the attribute `temperature_lsb_per_degc` can be set. `ValueError` if N ≤ 0.
- `SequenceTracker()`: `update(sequence)`, `reset()`; attributes `lost`, `gaps`, `restarts`.
- `describe_flags(flags)`.

## `timesync.py`

- `WRAP`.
- `TimestampMapper(window=5.0, drift_window=60.0, block=1.0, min_blocks=5, max_step=1.0,
  max_latency=0.5, max_early=0.1)`: `update(raw_timestamp, host_time)`, `unwrap(raw)` (`None` after a
  jump), `reset()`; attributes `drift_ppm`, `latency`, `resets`, and `host0` and `last_stamp`, whose sum
  is the last stamp in host seconds.

## `stationary.py`

- `ImuStationaryDetector(window=1.0, gyro_std=0.01, accel_std=0.05, gyro_mean=0.01)`:
  `update(t, gyro, accel, bias=None)`, `stationary(bias=None)`, `mean(axis)`, `var(axis)`, `reset()`;
  attribute `window`.
- `OdomStationaryDetector(linear=0.005, angular=0.01, hold=1.0, timeout=0.5)`: `update(t, vx, vy, wz)`,
  `stationary(t)`.
- `GyroBiasEstimator(init_duration=2.5, time_constant=10.0)`: `update(t, gyro, stationary)`, `reset()`;
  attributes `bias` (list of 3), `initialized`, `init_duration`.

## `driver_node.py`

`ImuDriver(Node)` and `main()`. Module-level names that the tests replace: `time`, and
`to_time_msg(seconds)`, which every stamp goes through. `evdev` is imported in the reader thread only.

| Method | Chapter 8 calls it |
|---|---|
| `_run()` | the reader thread, daemon, named `imu_reader` |
| `_check_axes(dev)` | checking the axes. `dev` is an `evdev.InputDevice`: `capabilities()`, `set_absinfo()`, `path`, `name` |
| `_initial_values(dev)` | the axes' current values, a dictionary by code, from `dev.absinfo(code).value` |
| `_stream(dev, path)` | stream |
| `_restart_bias()` | restart the bias (chapter 6) |
| `_handle(r)` | handling a report, with the pipeline's steps, without the temperature |
| `_publish_temperature(r)` | |
| `_diagnose(stat)` | the diagnostics |

There is no pipeline object: the parts are attributes of the node, `scaler`, `timesync`, `sequence`,
`imu_still`, `odom_still`, `bias`. So are the publishers `imu_pub` and `temp_pub` (`None` without
temperature), `frame_id`, `gyro_var`, `accel_var`, `stationary_source`, `bias_init_timeout`, `zero_fuzz`,
`temp_sens_param`, the counters `reports`, `published` and `flag_counts` (a dictionary by flag),
`stationary` (the last decision), `updater`, `stop`, a `threading.Event`, and the node's own
`get_logger()`.

`_stream()` waits with `select()` on `dev.fd`, for 0.5 s at a time, then iterates over `dev.read()`,
whose events have `type`, `code`, `value`, `sec` and `usec`. It takes the steady time with
`time.monotonic()`. It ends with an `OSError` when the device is gone. After each `_handle()` it calls
`_publish_temperature()` if there is a publisher, the error flag is not set and the time has come. It
sets the hardware id with `updater.setHardwareID()`, from `dev.name`, `dev.uniq` and the path.

`_stream()`, `_check_axes()`, `_initial_values()`, `_handle()` and `_restart_bias()` **must** use no
other attributes or methods of the node than those named here, and set any that are new to them before
they read them: the test gives them an object that only has these.

`main()` spins until Ctrl-C or an external shutdown, then sets `stop`, joins the thread for at most 2 s
and destroys the node.

### Differences from the C++ driver

- When `select()` times out, so twice a second while no reports arrive, it looks whether the opened
  path still exists. If not, it raises `ENODEV`, `device node removed`.
- It has no lock: the diagnostics read plain values under Python's global lock.
- It uses rclpy's `throttle_duration_sec` for the logs, and the updater's own timer: it has its process
  for itself.
- Only a wrong `stationary_source` and a wrong `samples_per_report` are refused at once (`ValueError`).
  The classes do not check their windows, and the node does not check the number of variances or
  `reconnect_interval`, which it uses as it is.
- Only an `OSError` is caught in the reader thread. Any other exception ends the thread, not the node.

## `measure_noise.py`

Node `imu_measure_noise`, parameter `duration` (60.0 s). It collects `imu/data_raw` for that long, by
the stamps, then prints: the number of messages and the rate; mean and standard deviation of each
axis; the length of the mean acceleration; and the two variance parameters as lines for
`config/driver.yaml`. The variance is `mean(x²) − mean(x)²`, the rate (messages − 1) / time. The layout
is free. Ctrl-C ends it early, with the result so far; fewer than 2 messages give `no messages on
imu/data_raw`.

## Acceptance

`test_report`, `test_timesync`, `test_stationary`, `test_cpp_matches_python` and `test_virtual_device`
pass. `flake8`, as in `.claude/rules/python.md`, reports nothing.

# 6. Pipeline

**Owns:** `src/imu_pipeline.hpp`, `src/imu_pipeline.cpp`. **Needs:** the interfaces of chapters
[3](03-report.md), [4](04-time-mapping.md) and [5](05-rest-and-bias.md).

Everything between a report and a message, without ROS, device or clock: the caller passes the time.

## Interface

```cpp
// SPDX-License-Identifier: Apache-2.0
// Everything between a firmware report and a message: sequence and flag counting, the stamp, the
// gyro bias. No ROS and no device here, so the tests can feed it synthetic reports. The
// counterpart of ImuDriver._handle in pico_lsm6ds3_ros2/driver_node.py.
#ifndef IMU_PIPELINE_HPP_
#define IMU_PIPELINE_HPP_

#include <cstdint>

#include "report.hpp"
#include "stationary.hpp"
#include "timesync.hpp"

namespace pico_lsm6ds3_ros2
{

/// What decides "at rest" for the gyro bias.
enum class StationarySource
{
  kImu,
  kOdom,
  kBoth
};

struct PipelineConfig
{
  std::int64_t samples_per_report = 8;
  double gyro_sensitivity_mdps = 17.50;
  double accel_sensitivity_mg = 0.122;
  double time_sync_window = 5.0;
  double time_sync_drift_window = 60.0;
  StationarySource stationary_source = StationarySource::kImu;
  double stationary_window = 1.0;
  double stationary_gyro_std = 0.01;
  double stationary_accel_std = 0.05;
  double stationary_gyro_mean = 0.01;
  double bias_init_duration = 2.5;
  double bias_init_timeout = 10.0;
  double bias_time_constant = 10.0;
};

/// What the diagnostics report. Plain values, so the reader thread can hand over a copy.
struct PipelineStatus
{
  std::int64_t reports = 0;
  std::int64_t published = 0;
  std::int64_t lost = 0;
  std::int64_t gaps = 0;
  std::int64_t samples_missed = 0;
  std::int64_t usb_busy = 0;
  std::int64_t errors = 0;
  std::int64_t time_sync_restarts = 0;
  double drift_ppm = 0.0;
  double latency = 0.0;
  Vector3 bias{};
  bool bias_initialized = false;
  bool stationary = false;
};

struct PipelineResult
{
  std::int64_t missing = 0;       // reports lost before this one
  bool pico_restarted = false;    // the sequence went backwards
  double stamp = 0.0;             // host seconds
  bool bias_estimated = false;    // this report completed the startup estimate
  bool publish = false;           // the values below are valid and to be published
  bool uncorrected = false;       // published without a bias: the startup estimate timed out
  Vector3 angular_velocity{};     // rad/s, bias removed
  Vector3 linear_acceleration{};  // m/s^2
};

class ImuPipeline
{
public:
  /// Throws std::invalid_argument for values that cannot work.
  explicit ImuPipeline(const PipelineConfig & config);

  /// The device was opened. Restarts the time mapping and the bias estimate; keeps the counters.
  /// now: seconds on any steady clock.
  void connect(double now);

  /// odom_still: whether the odometry is at rest (ignored with StationarySource::kImu).
  /// now: seconds, on the clock of connect().
  PipelineResult process(const RawReport & report, bool odom_still, double now);

  PipelineStatus status() const;
  const ImuStationaryDetector & detector() const { return imu_still_; }

private:
  /// The offset of the gyro changes at every power-up. An old bias would not only be wrong: at
  /// rest, the detector would take the difference for a slow turn, and never correct it.
  void restart_bias(double now);

  PipelineConfig config_;
  Scaler scaler_;
  TimestampMapper timesync_;
  SequenceTracker sequence_;
  ImuStationaryDetector imu_still_;
  GyroBiasEstimator bias_;
  double connected_at_ = 0.0;  // or when the Pico restarted
  std::int64_t reports_ = 0;
  std::int64_t published_ = 0;
  std::int64_t samples_missed_ = 0;
  std::int64_t usb_busy_ = 0;
  std::int64_t errors_ = 0;
  bool stationary_ = false;
};

}  // namespace pico_lsm6ds3_ros2

#endif  // IMU_PIPELINE_HPP_
```

## `connect(now)`

The device was opened. Reset the time mapping, the sequence and the bias (*restart the bias*). Keep
all counters.

**Restart the bias:** reset the estimator and the detector, and set the start of the timeout to `now`.
*Why:* the gyro's offset is a new one after each power-up. If the old one were kept, the difference
would look like a slow turn. The detector would then never see rest, and the bias would never be
corrected.

## `process(report, odom_still, now)`

In this order:

1. Count the report. Update the sequence; `missing` is what it returns.
2. If the sequence restarted: `pico_restarted`, and restart the bias.
3. Count each flag that is set.
4. Map the time: `stamp`. This happens for every report, also for one with an error.
5. With `kFlagError`: return, with `publish` false. The data is 0 and goes nowhere, not into the
   detector either.
6. Scale gyro and acceleration.
7. Update the detector, always, with the stamp as its time, and with the bias only if it is
   initialized.
8. At rest is what the source says: `kImu` the detector, `kOdom` `odom_still`, `kBoth` both.
9. Update the estimator. `bias_estimated` is what it returns.
10. Not initialized yet: if `now − start < bias_init_timeout`, return with `publish` false. Else
    `uncorrected` is true, and the bias is zero.
11. `publish` is true, with the gyro minus the bias, and the acceleration. Count it as published.

The report that completes the estimate is itself published, corrected.

## `status()`

A copy of the counters and of the state of the parts. `time_sync_restarts` is `resets()` of the time
mapping, `latency` is in seconds, `stationary` is the last decision of step 8 (`connect()` and a
restart do not change it).

## Errors

The constructor passes on the `std::invalid_argument` of its parts. Nothing else throws.

## Acceptance

`test_cpp_matches_python` passes: over 130 s of synthetic events, with each of the three sources, the
pipeline gives the same number of messages and the same counters as the Python driver, and values that
differ by at most 0.5 µs (stamp) and 1e-9 (rates and accelerations). See [chapter 11](11-tests.md).
`test_stationary_cpp` has a test of the bias after a power-up.

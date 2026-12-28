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

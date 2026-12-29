// SPDX-License-Identifier: Apache-2.0
// Stationary detection and the gyro bias estimate. No ROS here. The counterpart of
// pico_lsm6ds3_ros2/stationary.py: keep the two the same.
#ifndef STATIONARY_HPP_
#define STATIONARY_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "report.hpp"
#include "ring_buffer.hpp"

namespace pico_lsm6ds3_ros2
{

/// Stationary when, over the last `window` seconds, every gyro and accel axis's standard
/// deviation is at most its threshold and (once a bias is known) every gyro axis's mean is within
/// `gyro_mean` of the bias. The mean check catches slow, steady rotation, which has no more
/// variance than rest.
class ImuStationaryDetector
{
public:
  /// Throws std::invalid_argument if the window is negative or not finite.
  explicit ImuStationaryDetector(
    double window = 1.0, double gyro_std = 0.01, double accel_std = 0.05, double gyro_mean = 0.01);

  void reset();

  /// t: seconds. bias: null while unknown. Returns whether the device is stationary now.
  bool update(double t, const Vector3 & gyro, const Vector3 & accel, const Vector3 * bias);
  bool stationary(const Vector3 * bias) const;

  double window() const { return window_; }
  double mean(std::size_t axis) const;  // axes: gyro x y z, accel x y z
  double variance(std::size_t axis) const;

private:
  static constexpr std::size_t kAxes = 6;
  struct Sample
  {
    double t = 0.0;
    std::array<double, kAxes> x{};
  };

  bool full() const;
  void recompute_sums();

  double window_;
  double gyro_variance_;
  double accel_variance_;
  double gyro_mean_;
  RingBuffer<Sample> samples_;
  std::array<double, kAxes> sum_{};
  std::array<double, kAxes> sum_squares_{};
  int updates_ = 0;
};

/// Stationary when the odometry's twist has been near zero for `hold` seconds and the last
/// message is at most `timeout` old. Times are host seconds. Not synchronised: the driver updates
/// it from the executor and reads it from the reader thread, under its own mutex.
class OdomStationaryDetector
{
public:
  explicit OdomStationaryDetector(
    double linear = 0.005, double angular = 0.01, double hold = 1.0, double timeout = 0.5)
  : linear_(linear), angular_(angular), hold_(hold), timeout_(timeout)
  {
  }

  void update(double t, double vx, double vy, double wz);
  bool stationary(double t) const;

private:
  double linear_;
  double angular_;
  double hold_;
  double timeout_;
  std::optional<double> still_since_;
  std::optional<double> last_message_;
};

/// The gyro bias: averaged over `init_duration` seconds of continuous rest at startup, then
/// followed while stationary with a first-order filter of time constant `time_constant`
/// (0 disables the updates).
class GyroBiasEstimator
{
public:
  explicit GyroBiasEstimator(double init_duration = 2.5, double time_constant = 10.0)
  : init_duration_(init_duration), time_constant_(time_constant)
  {
  }

  /// Forget the bias, and average it again as at startup.
  void reset();

  /// Returns true when this sample completed the initial estimate.
  bool update(double t, const Vector3 & gyro, bool stationary);

  bool initialized() const { return initialized_; }
  const Vector3 & bias() const { return bias_; }  // zero until initialized
  double init_duration() const { return init_duration_; }

private:
  double init_duration_;
  double time_constant_;
  Vector3 bias_{};
  bool initialized_ = false;
  Vector3 sum_{};
  std::int64_t count_ = 0;
  double start_ = 0.0;   // of the rest being averaged, if count_ > 0
  double last_t_ = 0.0;  // of the last sample, once initialized
};

}  // namespace pico_lsm6ds3_ros2

#endif  // STATIONARY_HPP_

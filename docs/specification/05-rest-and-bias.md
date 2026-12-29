# 5. Rest and gyro bias

**Owns:** `src/stationary.hpp`, `src/stationary.cpp`. **Needs:** `Vector3` of
[chapter 3](03-report.md), `RingBuffer` of [chapter 4](04-time-mapping.md).

The gyro shows a turn of several degrees per second at rest, and a different one after each power-up.
It can only be measured while the IMU does not move. This chapter decides when that is, and measures.

## Interface

```cpp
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
```

## `ImuStationaryDetector`: rest, from the IMU itself

It keeps the samples of the last `window` seconds: `t` and six values (gyro, acceleration).

`update(t, ...)`:

1. If `t` is before the last sample's, empty the window: the time mapping has restarted.
2. Append the sample. Drop those older than `t − window`.
3. Return `stationary(bias)`.

`stationary(bias)` is true if all of these hold:

- There are at least 2 samples, and they span at least 0.9 × `window`.
- The variance of every gyro axis is at most `gyro_std²`, and of every acceleration axis at most
  `accel_std²`. The variance is `mean(x²) − mean(x)²`, not below 0.
- If `bias` is not null: the mean of every gyro axis is within `gyro_mean` of it. *Why:* a slow, steady
  turn varies no more than rest. Without a known bias nobody can tell them apart.

Keep the sums of `x` and `x²` and update them, so that a report costs the same for any window. Compute
them anew every 4096 updates, because rounding errors add up.

`mean()` and `variance()` are 0 without samples. The constructor throws `std::invalid_argument` for a
negative or not finite window, with `stationary_window` in the text.

## `OdomStationaryDetector`: rest, from the wheels

Times are host seconds, on the clock of the events.

`update(t, vx, vy, wz)`:

1. If the last message is more than `timeout` ago, or `t` is before it, forget since when it was at
   rest. *Why:* nobody knows what the robot did meanwhile, so `hold` starts again.
2. Remember `t`.
3. At rest means `hypot(vx, vy) <= linear` and `|wz| <= angular`. If not, forget since when. If so,
   and it was not before, it is since `t`.

`stationary(t)`: there is a message, it is at most `timeout` old, and it has been at rest for at least
`hold` seconds.

It has no lock. The driver guards it.

## `GyroBiasEstimator`

**Until it is initialized,** it averages one uninterrupted rest: a sample that is not stationary
empties the sum. When the rest has lasted `init_duration` (from its first sample) and has at least 2
samples, the bias is the average, `initialized()` is true, and `update()` returns true, this once.

**After that,** `dt` is the time since the last sample, limited to 0 to 0.1 s. While stationary, and if
`time_constant` is greater than 0, each axis moves by `dt / time_constant × (gyro − bias)`. The time
of the last sample is also kept while it is not stationary, so that motion does not count as rest later.

`bias()` is zero until initialized. `reset()` starts over, with the same settings.

## Acceptance

`test_stationary_cpp` passes. With samples at 208 Hz, a bias of (0.026, −0.149, 0.003) rad/s and noise
of 0.003 rad/s and 0.01 m/s² it checks:

- At rest: not stationary at the first sample, and always after 1 s. After one bump, not again until it
  has left the window.
- A turn of 0.05 rad/s looks like rest without a bias, and not with one.
- Time that goes back empties the window. A negative window throws.
- Odometry: not at rest before `hold`, at rest after it, not when messages stop, not when moving. After
  an outage, or if time goes back, `hold` starts again.
- The bias: ready between 2.5 and 2.6 s, within 0.001 rad/s. A shift of 0.01 rad/s is followed within
  30 s. It stays exactly the same while not stationary. Motion before 2.5 s starts the average again.
- The pipeline (chapter 6) measures the bias again after a connection and after a restart of the Pico.

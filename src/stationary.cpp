// SPDX-License-Identifier: Apache-2.0
#include "stationary.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace pico_lsm6ds3_ros2
{

ImuStationaryDetector::ImuStationaryDetector(
  double window, double gyro_std, double accel_std, double gyro_mean)
: window_(window),
  gyro_variance_(gyro_std * gyro_std),
  accel_variance_(accel_std * accel_std),
  gyro_mean_(gyro_mean)
{
  if (!std::isfinite(window) || window < 0.0) {
    throw std::invalid_argument("stationary_window must be zero or more seconds");
  }
}

void ImuStationaryDetector::recompute_sums()
{
  sum_.fill(0.0);
  sum_squares_.fill(0.0);
  for (std::size_t s = 0; s < samples_.size(); ++s) {
    const Sample & sample = samples_[s];
    for (std::size_t i = 0; i < kAxes; ++i) {
      sum_[i] += sample.x[i];
      sum_squares_[i] += sample.x[i] * sample.x[i];
    }
  }
  updates_ = 0;
}

void ImuStationaryDetector::reset()
{
  samples_.clear();
  recompute_sums();
}

bool ImuStationaryDetector::update(
  double t, const Vector3 & gyro, const Vector3 & accel, const Vector3 * bias)
{
  if (!samples_.empty() && t < samples_.back().t) {
    reset();  // time went backwards (a new time mapping)
  }
  const Sample sample{t, {gyro[0], gyro[1], gyro[2], accel[0], accel[1], accel[2]}};
  samples_.push_back(sample);
  for (std::size_t i = 0; i < kAxes; ++i) {
    sum_[i] += sample.x[i];
    sum_squares_[i] += sample.x[i] * sample.x[i];
  }
  while (samples_.front().t < t - window_) {
    const Sample & old = samples_.front();
    for (std::size_t i = 0; i < kAxes; ++i) {
      sum_[i] -= old.x[i];
      sum_squares_[i] -= old.x[i] * old.x[i];
    }
    samples_.pop_front();
  }
  if (++updates_ >= 4096) {
    recompute_sums();  // drop the rounding error the running sums collect
  }
  return stationary(bias);
}

bool ImuStationaryDetector::full() const
{
  return samples_.size() >= 2 && samples_.back().t - samples_.front().t >= 0.9 * window_;
}

double ImuStationaryDetector::mean(std::size_t axis) const
{
  return samples_.empty() ? 0.0 : sum_[axis] / static_cast<double>(samples_.size());
}

double ImuStationaryDetector::variance(std::size_t axis) const
{
  if (samples_.empty()) {
    return 0.0;
  }
  const double m = mean(axis);
  return std::max(0.0, sum_squares_[axis] / static_cast<double>(samples_.size()) - m * m);
}

bool ImuStationaryDetector::stationary(const Vector3 * bias) const
{
  if (!full()) {
    return false;
  }
  for (std::size_t i = 0; i < 3; ++i) {
    if (variance(i) > gyro_variance_ || variance(3 + i) > accel_variance_) {
      return false;
    }
    if (bias != nullptr && std::abs(mean(i) - (*bias)[i]) > gyro_mean_) {
      return false;
    }
  }
  return true;
}

void OdomStationaryDetector::update(double t, double vx, double vy, double wz)
{
  if (last_message_ && (t - *last_message_ > timeout_ || t < *last_message_)) {
    still_since_.reset();  // nobody knows what it did in between
  }
  last_message_ = t;
  const bool still = std::hypot(vx, vy) <= linear_ && std::abs(wz) <= angular_;
  if (!still) {
    still_since_.reset();
  } else if (!still_since_) {
    still_since_ = t;
  }
}

bool OdomStationaryDetector::stationary(double t) const
{
  if (!last_message_ || !still_since_ || t - *last_message_ > timeout_) {
    return false;
  }
  return t - *still_since_ >= hold_;
}

void GyroBiasEstimator::reset() { *this = GyroBiasEstimator(init_duration_, time_constant_); }

bool GyroBiasEstimator::update(double t, const Vector3 & gyro, bool stationary)
{
  if (!initialized_) {
    if (!stationary) {
      sum_.fill(0.0);
      count_ = 0;
      return false;
    }
    if (count_ == 0) {
      start_ = t;
    }
    for (std::size_t i = 0; i < 3; ++i) {
      sum_[i] += gyro[i];
    }
    ++count_;
    if (t - start_ < init_duration_ || count_ < 2) {
      return false;
    }
    for (std::size_t i = 0; i < 3; ++i) {
      bias_[i] = sum_[i] / static_cast<double>(count_);
    }
    initialized_ = true;
    last_t_ = t;
    return true;
  }

  const double dt = std::clamp(t - last_t_, 0.0, 0.1);
  last_t_ = t;
  if (!stationary || time_constant_ <= 0.0) {
    return false;
  }
  const double k = dt / time_constant_;
  for (std::size_t i = 0; i < 3; ++i) {
    bias_[i] += k * (gyro[i] - bias_[i]);
  }
  return false;
}

}  // namespace pico_lsm6ds3_ros2

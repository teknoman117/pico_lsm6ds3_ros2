// SPDX-License-Identifier: Apache-2.0
#include "timesync.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "report.hpp"

namespace pico_lsm6ds3_ros2
{

namespace
{
constexpr double kBlock = 1.0;         // seconds per block minimum
constexpr std::size_t kMinBlocks = 5;  // block minima needed before fitting the drift
// A device-time step larger than this (or backwards) restarts the mapping: the Pico restarted, or
// a long outage.
constexpr std::int64_t kMaxStepUs = 1000000;
// So does an arrival this many seconds after its stamp: the host clock stepped forward, or the
// estimate is stale.
constexpr double kMaxLatency = 0.5;
// And an arrival this many seconds before its stamp: the host clock stepped backwards. Much more
// than the latency varies.
constexpr double kMaxEarly = 0.1;

double checked_window(double seconds, const char * name)
{
  if (!std::isfinite(seconds) || seconds < 0.0) {
    throw std::invalid_argument(std::string(name) + " must be zero or more seconds");
  }
  return seconds;
}

std::size_t blocks_in(double window)
{
  return static_cast<std::size_t>(std::clamp(window / kBlock, 1.0, 1e9));
}
}  // namespace

void SlidingMin::push(const OffsetPoint & point)
{
  while (!items_.empty() && items_.back().offset >= point.offset) {
    items_.pop_back();
  }
  items_.push_back(point);
  while (items_.front().t < point.t - span_) {
    items_.pop_front();
  }
}

TimestampMapper::TimestampMapper(double window, double drift_window)
: drift_window_(checked_window(drift_window, "time_sync_drift_window")),
  envelope_blocks_(blocks_in(checked_window(window, "time_sync_window"))),
  recent_(window)
{
}

void TimestampMapper::reset()
{
  last_raw_.reset();
  device_us_ = 0;
  host0_.reset();
  recent_.clear();
  blocks_.clear();
  block_start_.reset();
  block_min_.reset();
  slope_ = 0.0;
  intercept_.reset();
  last_stamp_.reset();
  latency_ = 0.0;
}

std::optional<std::int64_t> TimestampMapper::unwrap(std::int32_t raw)
{
  if (!last_raw_) {
    last_raw_ = raw;
    return 0;
  }
  const std::int64_t step = wrapped_step(*last_raw_, raw);
  if (step > kMaxStepUs) {
    return std::nullopt;
  }
  last_raw_ = raw;
  device_us_ += step;
  return device_us_;
}

double TimestampMapper::update(std::int32_t raw_timestamp, double host_time)
{
  if (const auto stamp = try_update(raw_timestamp, host_time)) {
    return *stamp;
  }
  ++resets_;
  reset();
  return *try_update(raw_timestamp, host_time);  // the first report always maps
}

std::optional<double> TimestampMapper::try_update(std::int32_t raw_timestamp, double host_time)
{
  if (!host0_) {
    host0_ = host_time;
  }
  const auto device_us = unwrap(raw_timestamp);
  if (!device_us) {
    return std::nullopt;
  }
  const double device = static_cast<double>(*device_us) * 1e-6;
  const double host = host_time - *host0_;
  const double offset = host - device;

  // Before this report gets into the fit, which would follow it.
  if (intercept_ && *intercept_ + slope_ * device - offset > kMaxEarly) {
    return std::nullopt;
  }

  recent_.push({device, offset});
  add_to_block({device, offset});

  if (!intercept_) {
    intercept_ = offset;
  }
  double estimate = *intercept_ + slope_ * device;
  if (offset < estimate) {
    // Arrived earlier than the estimate allows: lower the line through this report.
    intercept_ = offset - slope_ * device;
    estimate = offset;
  }

  double stamp = device + estimate;
  if (host - stamp > kMaxLatency) {
    return std::nullopt;
  }
  if (last_stamp_ && stamp <= *last_stamp_) {
    stamp = *last_stamp_ + 1e-6;
  }
  last_stamp_ = stamp;
  latency_ = host - stamp;
  return *host0_ + stamp;
}

void TimestampMapper::add_to_block(const OffsetPoint & point)
{
  if (!block_start_) {
    block_start_ = point.t;
  }
  if (!block_min_ || point.offset < block_min_->offset) {
    block_min_ = point;
  }
  if (point.t - *block_start_ < kBlock) {
    return;
  }
  blocks_.push_back(*block_min_);
  while (!blocks_.empty() && blocks_.front().t < point.t - drift_window_) {
    blocks_.pop_front();
  }
  block_start_ = point.t;
  block_min_.reset();
  fit();
}

void TimestampMapper::fit()
{
  const std::size_t n = blocks_.size();
  if (n < kMinBlocks) {
    // Not enough history for a slope: the sliding minimum, as a constant.
    slope_ = 0.0;
    intercept_ = recent_.min().offset;
    return;
  }
  double mean_t = 0.0;
  double mean_offset = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    mean_t += blocks_[i].t;
    mean_offset += blocks_[i].offset;
  }
  mean_t /= static_cast<double>(n);
  mean_offset /= static_cast<double>(n);
  double var_t = 0.0;
  double cov = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    const double dt = blocks_[i].t - mean_t;
    var_t += dt * dt;
    cov += dt * (blocks_[i].offset - mean_offset);
  }
  if (var_t <= 0.0) {
    return;
  }
  slope_ = cov / var_t;
  // Lower envelope: the line with this slope that no recent offset lies below. The sliding
  // window's minimum keeps it anchored to the last few seconds.
  double intercept = recent_.min().offset - slope_ * recent_.min().t;
  for (std::size_t i = n - std::min(n, envelope_blocks_); i < n; ++i) {
    intercept = std::min(intercept, blocks_[i].offset - slope_ * blocks_[i].t);
  }
  intercept_ = intercept;
}

}  // namespace pico_lsm6ds3_ros2

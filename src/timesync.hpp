// SPDX-License-Identifier: Apache-2.0
// Maps the Pico's microsecond timestamps to host (ROS) time. The method is described in README.md
// ("Timestamps") and in pico_lsm6ds3_ros2/timesync.py, whose counterpart this is: keep the two the
// same.
#ifndef TIMESYNC_HPP_
#define TIMESYNC_HPP_

#include <cstdint>
#include <optional>

#include "ring_buffer.hpp"

namespace pico_lsm6ds3_ros2
{

/// A clock offset seen at a device time. Both in seconds since the first report.
struct OffsetPoint
{
  double t = 0.0;
  double offset = 0.0;
};

/// Minimum offset over the last `span` seconds (a monotonic deque).
class SlidingMin
{
public:
  explicit SlidingMin(double span) : span_(span) {}

  void clear() { items_.clear(); }
  void push(const OffsetPoint & point);
  const OffsetPoint & min() const { return items_.front(); }  // after at least one push()

private:
  double span_;
  RingBuffer<OffsetPoint> items_;
};

class TimestampMapper
{
public:
  /// window: seconds, the sliding minimum used until the drift is known.
  /// drift_window: seconds of block minima the drift fit uses.
  /// Throws std::invalid_argument if either is negative or not finite.
  explicit TimestampMapper(double window = 5.0, double drift_window = 60.0);

  /// Forget everything (a new connection).
  void reset();

  /// raw_timestamp: the report's timestamp field (us mod 2^31). host_time: arrival, s.
  /// Returns the stamp in host seconds. After a jump in either clock the mapping starts again
  /// from this report.
  double update(std::int32_t raw_timestamp, double host_time);

  /// Unwrapped device time in us since the first report, or nothing after a jump.
  std::optional<std::int64_t> unwrap(std::int32_t raw);

  double drift_ppm() const { return slope_ * 1e6; }
  double latency() const { return latency_; }      // host receive time - stamp, last report, s
  std::int64_t resets() const { return resets_; }  // restarts forced by the data (not reset())

private:
  std::optional<double> try_update(std::int32_t raw_timestamp, double host_time);
  void add_to_block(const OffsetPoint & point);
  void fit();

  double drift_window_;
  std::size_t envelope_blocks_;  // block minima the fitted line must not lie above

  std::int64_t resets_ = 0;
  std::optional<std::int32_t> last_raw_;
  std::int64_t device_us_ = 0;   // unwrapped device time since the first report
  std::optional<double> host0_;  // host time of the first report (keeps the doubles small)
  SlidingMin recent_;
  RingBuffer<OffsetPoint> blocks_;
  std::optional<double> block_start_;
  std::optional<OffsetPoint> block_min_;
  double slope_ = 0.0;               // drift: d(offset)/d(device time)
  std::optional<double> intercept_;  // offset at device time 0, s
  std::optional<double> last_stamp_;
  double latency_ = 0.0;
};

}  // namespace pico_lsm6ds3_ros2

#endif  // TIMESYNC_HPP_

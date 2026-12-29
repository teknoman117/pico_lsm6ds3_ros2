# 4. Time mapping

**Owns:** `src/timesync.hpp`, `src/timesync.cpp`, `src/ring_buffer.hpp`. **Needs:** `kWrap` and
`wrapped_step()` of [chapter 3](03-report.md).

Turns a report's Pico time into host time.

## Interface

```cpp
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
```

```cpp
// SPDX-License-Identifier: Apache-2.0
#ifndef RING_BUFFER_HPP_
#define RING_BUFFER_HPP_

#include <cstddef>
#include <vector>

namespace pico_lsm6ds3_ros2
{

/// The deque of the sliding windows. std::deque allocates and frees a block every few elements
/// as a window slides; this one only allocates when it grows, so a full window costs no heap.
template <typename T>
class RingBuffer
{
public:
  bool empty() const { return size_ == 0; }
  std::size_t size() const { return size_; }
  void clear() { head_ = size_ = 0; }

  /// Element i, counted from the front (the oldest).
  const T & operator[](std::size_t i) const { return data_[(head_ + i) & (data_.size() - 1)]; }
  const T & front() const { return (*this)[0]; }
  const T & back() const { return (*this)[size_ - 1]; }

  void push_back(const T & value)
  {
    if (size_ == data_.size()) {
      grow();
    }
    data_[(head_ + size_) & (data_.size() - 1)] = value;
    ++size_;
  }

  void pop_back() { --size_; }

  void pop_front()
  {
    head_ = (head_ + 1) & (data_.size() - 1);
    --size_;
  }

private:
  void grow()
  {
    std::vector<T> larger(data_.size() * 2);
    for (std::size_t i = 0; i < size_; ++i) {
      larger[i] = (*this)[i];
    }
    data_.swap(larger);
    head_ = 0;
  }

  std::vector<T> data_ = std::vector<T>(16);  // the size stays a power of two
  std::size_t head_ = 0;
  std::size_t size_ = 0;
};

}  // namespace pico_lsm6ds3_ros2

#endif  // RING_BUFFER_HPP_
```

## Idea

For every report, `offset = arrival − device time`. That is the difference of the two clocks plus the
delivery's latency, which varies and is never negative. So the *smallest* offsets show the difference
of the clocks (plus the shortest latency, which cannot be seen). The Pico's clock also runs up to tens
of ppm faster or slower, so the smallest offsets lie along a line, not at a constant.

`stamp = device time + line(device time)` is then as even as the Pico's clock.

## Constants

| Name | Value | |
|---|---|---|
| `window` | parameter, 5 s | sliding minimum, and the anchor of the line |
| `drift_window` | parameter, 60 s | how far back the line's slope looks |
| block | 1 s | one minimum is kept for each |
| fewest blocks | 5 | before that, no slope |
| largest device step | 1 s | more: restart |
| latest arrival | 0.5 s after its stamp | more: restart |
| earliest arrival | 0.1 s before its stamp | more: restart |

The constructor throws `std::invalid_argument` if a window is negative or not finite, with the
parameter's name in the text (`time_sync_window`, `time_sync_drift_window`).

## `unwrap(raw)`

The first call returns 0. After that, `step = (raw − last) mod 2^31`. A step of more than 1 000 000 µs
returns `nullopt` and changes nothing: the Pico restarted (a step back is a huge step modulo 2^31), or
there was a long outage. Else the sum of the steps, as a 64-bit integer.

## `update(raw, arrival)`

All in `double` seconds, relative to the first report: `host0` is the first arrival, `device` the
unwrapped time. *Why:* seconds since 1970 leave a double only 0.24 µs of resolution.

1. No `host0` yet: set it to `arrival`.
2. `unwrap()`. `nullopt`: **restart**.
3. `host = arrival − host0`, `offset = host − device`.
4. If there is a line and `line(device) − offset > 0.1`: **restart**. The host's clock stepped back.
   This check **must** come before the next steps, or the line would follow the step and the stamps
   would stand still.
5. Push `(device, offset)` into the sliding minimum.
6. Add it to the block (below), which can fit a new line.
7. No line yet: `intercept = offset`, slope 0.
8. `estimate = intercept + slope × device`. If `offset < estimate`, lower the line so that it goes
   through this report: `intercept = offset − slope × device`, `estimate = offset`. So a stamp is
   never later than its arrival.
9. `stamp = device + estimate`. If `host − stamp > 0.5`: **restart**. The host's clock stepped
   forward, or the line is stale.
10. If `stamp` is not greater than the last one: `stamp = last + 1e-6`.
11. Remember it, `latency = host − stamp`, return `host0 + stamp`.

**Restart:** count it in `resets()`, `reset()`, and do the same report again as the first. That always
succeeds. `reset()` forgets everything but the count, and is not counted itself.

## Blocks

- The first point starts a block. Keep the point with the smallest offset; of equal ones, the first.
- When a point is at least 1 s after the block's start, it is that block's last one. Append the block's
  minimum to the list, drop the minima older than `drift_window` before this point, start the next
  block at this point's time (without the point), and fit.

## Fit

- Fewer than 5 minima: slope 0, `intercept` = the sliding minimum.
- Else the slope of the least-squares line through the minima (offset over time, computed relative to
  their means). If all times are equal, change nothing.
- `intercept` = the smallest `offset − slope × t` of the last `window / 1 s` minima (rounded down, at least 1) and of
  the sliding minimum's point. So no recent offset lies below the line.

## `SlidingMin`

The minimum of the last `span` seconds, as a monotonic queue: drop from the back all points whose
offset is not smaller than the new one, append it, then drop from the front those older than
`t − span`. The front is the minimum.

## `RingBuffer`

A queue on a vector whose size stays a power of two, starting with 16, doubled when full. *Why not
`std::deque`:* it allocates and frees memory all the time while a window slides.

`pop_*`, `front()`, `back()` and `[]` need an element; they do not check.

## Accuracy

With latencies from 0.2 to 1.7 ms: stamps at most 0.35 ms after the true time and never before it, the
step between two stamps even to 30 µs, and the drift within 5 ppm after two minutes.

A step back of the host's clock of less than 0.1 s does not restart the mapping. The stamps then stand
still for that long, and the error fades within `drift_window`.

## Acceptance

`test_timesync_cpp` passes. With reports every 4756 µs and random latencies it checks: `unwrap()`,
also across the wrap and backwards; the accuracy above, for −60 and +40 ppm; that stamps increase and
are never later than the arrival; no restart at the wrap; exactly one restart if the Pico's time starts
again, and for host clock steps of +2, −0.25, −3 and −60 s, with every stamp after it within 2 ms of
the truth; windows of −1 and NaN throw.

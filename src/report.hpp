// SPDX-License-Identifier: Apache-2.0
// The firmware's report as it arrives over evdev, and its conversion to SI units. No ROS and no
// device here. The counterpart of pico_lsm6ds3_ros2/report.py: keep the two the same.
#ifndef REPORT_HPP_
#define REPORT_HPP_

#include <linux/input-event-codes.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

namespace pico_lsm6ds3_ros2
{

using Vector3 = std::array<double, 3>;

/// The fields of a report, as indexes into FieldValues.
enum Field : std::size_t
{
  kGyroX,
  kGyroY,
  kGyroZ,
  kAccelX,
  kAccelY,
  kAccelZ,
  kTimestamp,
  kSequence,
  kTemperature,
  kFlags,
  kFieldCount
};

/// The evdev code of each field (the HID usages are in the firmware's src/report.c).
constexpr std::array<std::uint16_t, kFieldCount> kFieldCodes{
  ABS_RX,       ABS_RY, ABS_RZ,  // sums of raw gyro samples
  ABS_X,        ABS_Y,  ABS_Z,   // sums of raw accel samples
  ABS_MISC,                      // window midpoint, Pico us mod 2^31
  ABS_RUDDER,                    // +1 per report, mod 2^31
  ABS_THROTTLE,                  // OUT_TEMP raw
  ABS_WHEEL,                     // kFlag*
};

using FieldValues = std::array<std::int32_t, kFieldCount>;

// The firmware's src/report.h
constexpr std::int32_t kFlagSampleMissed = 0x01;  // a sample gap > 1.5 periods in this window
constexpr std::int32_t kFlagUsbBusy = 0x02;       // an earlier report was replaced before sending
constexpr std::int32_t kFlagError = 0x04;         // sensor missing, unknown or failed; data is 0

constexpr std::int64_t kWrap = std::int64_t{1} << 31;  // timestamp and sequence wrap

/// (to - from) mod 2^31, never negative.
constexpr std::int64_t wrapped_step(std::int64_t from, std::int64_t to)
{
  return (to - from) & (kWrap - 1);
}

/// One firmware report, as integers.
struct RawReport
{
  std::array<std::int32_t, 3> gyro{};  // sums of N raw samples, sensor axes
  std::array<std::int32_t, 3> accel{};
  std::int32_t timestamp = 0;
  std::int32_t sequence = 0;
  std::int32_t temperature = 0;
  std::int32_t flags = 0;
  double host_time = 0.0;  // kernel timestamp of the SYN_REPORT, s (CLOCK_REALTIME)
};

/// Turns a stream of evdev events into complete reports. The input core sends no event for an
/// unchanged field, so this keeps the last value of every field.
class ReportAssembler
{
public:
  /// initial: the value of every field when the device was opened (EVIOCGABS).
  explicit ReportAssembler(const FieldValues & initial = {}) : values_(initial) {}

  /// Feed one event. Returns a report at SYN_REPORT.
  std::optional<RawReport> feed(
    std::uint16_t type, std::uint16_t code, std::int32_t value, double host_time);

  /// SYN_DROPPED was seen: the packet up to the next SYN_REPORT is skipped. When that has passed,
  /// the values are stale and the caller must resync() them.
  bool dropped() const { return dropped_; }

  void resync(const FieldValues & values) { values_ = values; }

private:
  FieldValues values_;
  bool dropped_ = false;
};

/// Sums of raw counts to SI units: sum / N * sensitivity.
class Scaler
{
public:
  /// Throws std::invalid_argument if samples_per_report is not positive.
  explicit Scaler(
    std::int64_t samples_per_report = 8, double gyro_mdps_per_lsb = 17.50,
    double accel_mg_per_lsb = 0.122);

  Vector3 gyro(const std::array<std::int32_t, 3> & sums) const;   // rad/s
  Vector3 accel(const std::array<std::int32_t, 3> & sums) const;  // m/s^2

private:
  double gyro_scale_;
  double accel_scale_;
};

/// LSB/degC of the sensor with this device name.
double temperature_lsb_per_degc(const std::string & device_name);

/// OUT_TEMP to degC.
double temperature_degc(std::int32_t raw, double lsb_per_degc);

/// Counts reports lost between consecutive sequence numbers (mod 2^31).
class SequenceTracker
{
public:
  void reset() { last_.reset(); }

  /// Returns the number of reports missing before this one (0 normally).
  std::int64_t update(std::int32_t sequence);

  std::int64_t lost() const { return lost_; }
  std::int64_t gaps() const { return gaps_; }
  std::int64_t restarts() const { return restarts_; }

private:
  std::optional<std::int32_t> last_;
  std::int64_t lost_ = 0;
  std::int64_t gaps_ = 0;
  std::int64_t restarts_ = 0;
};

std::string describe_flags(std::int32_t flags);

}  // namespace pico_lsm6ds3_ros2

#endif  // REPORT_HPP_

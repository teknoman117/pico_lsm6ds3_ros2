// SPDX-License-Identifier: Apache-2.0
#include "report.hpp"

#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>

namespace pico_lsm6ds3_ros2
{

namespace
{
constexpr double kStandardGravity = 9.80665;

// A sequence step this large is the counter going backwards (the Pico restarted), not a gap.
constexpr std::int64_t kMaxGap = std::int64_t{1} << 30;
}  // namespace

std::optional<RawReport> ReportAssembler::feed(
  std::uint16_t type, std::uint16_t code, std::int32_t value, double host_time)
{
  if (type == EV_ABS) {
    for (std::size_t i = 0; i < kFieldCount; ++i) {
      if (kFieldCodes[i] == code) {
        values_[i] = value;
        break;
      }
    }
    return std::nullopt;
  }
  if (type != EV_SYN) {
    return std::nullopt;
  }
  if (code == SYN_DROPPED) {
    // The kernel's buffer overflowed: the events up to the next SYN_REPORT are incomplete.
    dropped_ = true;
    return std::nullopt;
  }
  if (code != SYN_REPORT) {
    return std::nullopt;
  }
  if (dropped_) {
    dropped_ = false;
    return std::nullopt;
  }
  RawReport report;
  report.gyro = {values_[kGyroX], values_[kGyroY], values_[kGyroZ]};
  report.accel = {values_[kAccelX], values_[kAccelY], values_[kAccelZ]};
  report.timestamp = values_[kTimestamp];
  report.sequence = values_[kSequence];
  report.temperature = values_[kTemperature];
  report.flags = values_[kFlags];
  report.host_time = host_time;
  return report;
}

Scaler::Scaler(std::int64_t samples_per_report, double gyro_mdps_per_lsb, double accel_mg_per_lsb)
{
  if (samples_per_report <= 0) {
    throw std::invalid_argument("samples_per_report must be positive");
  }
  const auto n = static_cast<double>(samples_per_report);
  gyro_scale_ = gyro_mdps_per_lsb * 1e-3 * M_PI / 180.0 / n;
  accel_scale_ = accel_mg_per_lsb * 1e-3 * kStandardGravity / n;
}

Vector3 Scaler::gyro(const std::array<std::int32_t, 3> & sums) const
{
  return {sums[0] * gyro_scale_, sums[1] * gyro_scale_, sums[2] * gyro_scale_};
}

Vector3 Scaler::accel(const std::array<std::int32_t, 3> & sums) const
{
  return {sums[0] * accel_scale_, sums[1] * accel_scale_, sums[2] * accel_scale_};
}

double temperature_lsb_per_degc(const std::string & device_name)
{
  return device_name == "LSM6DS3TR-C" ? 256.0 : 16.0;
}

double temperature_degc(std::int32_t raw, double lsb_per_degc) { return 25.0 + raw / lsb_per_degc; }

std::int64_t SequenceTracker::update(std::int32_t sequence)
{
  std::int64_t missing = 0;
  if (last_) {
    const std::int64_t step = wrapped_step(*last_, sequence);
    if (step > kMaxGap) {
      ++restarts_;
    } else if (step > 0) {  // 0 is a repeat; not expected from the firmware
      missing = step - 1;
    }
  }
  last_ = sequence;
  if (missing > 0) {
    ++gaps_;
    lost_ += missing;
  }
  return missing;
}

std::string describe_flags(std::int32_t flags)
{
  std::string names;
  const auto add = [&names](const std::string & name) {
    names += (names.empty() ? "" : ", ") + name;
  };
  if (flags & kFlagSampleMissed) {
    add("sample missed");
  }
  if (flags & kFlagUsbBusy) {
    add("report dropped (USB busy)");
  }
  if (flags & kFlagError) {
    add("sensor error");
  }
  const std::int32_t rest = flags & ~(kFlagSampleMissed | kFlagUsbBusy | kFlagError);
  if (rest != 0) {
    char text[32];
    std::snprintf(text, sizeof(text), "unknown flags 0x%02x", static_cast<unsigned>(rest));
    add(text);
  }
  return names;
}

}  // namespace pico_lsm6ds3_ros2

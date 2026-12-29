# 3. Report

**Owns:** `src/report.hpp`, `src/report.cpp`. **Needs:** nothing, not even ROS.

The firmware's report: its fields as events, its conversion to SI units, and its sequence number.

## Interface

```cpp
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
```

## The device

The firmware reads the sensor at 1666 Hz, and sends the sums of 8 samples in each report, 210 times a
second. Every field is an absolute axis of the event device:

| Code | Field | Value |
|---|---|---|
| `ABS_RX`, `ABS_RY`, `ABS_RZ` (3, 4, 5) | gyro x, y, z | sum of 8 raw samples, 17.50 mdps for each count |
| `ABS_X`, `ABS_Y`, `ABS_Z` (0, 1, 2) | acceleration x, y, z | sum of 8 raw samples, 0.122 mg for each count |
| `ABS_MISC` (0x28) | timestamp | middle of the 8 samples, µs of the Pico, modulo 2^31 |
| `ABS_RUDDER` (7) | sequence | 1 more in each report, modulo 2^31 |
| `ABS_THROTTLE` (6) | temperature | raw |
| `ABS_WHEEL` (8) | flags | bit 0: a sample was missed; bit 1: an earlier report was dropped, USB was busy; bit 2: sensor error, all data is 0 |

## `ReportAssembler`

The kernel sends no event for a value that did not change. So the assembler starts with the axes'
current values, and keeps the last value of each.

| Event | Effect |
|---|---|
| `EV_ABS` with a known code | store the value. Unknown codes are ignored |
| `EV_SYN` / `SYN_REPORT` | return a report of all the stored values, with this event's time |
| `EV_SYN` / `SYN_DROPPED` | the kernel's queue overflowed: `dropped()` is true from now on |
| `SYN_REPORT` while dropped | no report; `dropped()` is false again. The caller then calls `resync()` with the device's current values |
| anything else | ignored |

Values that arrive while dropped are stored too; `resync()` replaces them.

## `Scaler`

- gyro: `sum × (mdps × 1e-3 × π / 180 / N)` in rad/s
- acceleration: `sum × (mg × 1e-3 × 9.80665 / N)` in m/s²
- The two factors are computed once, in the constructor, in this order of operations. *Why:* the C++ and
  Python results are compared to the last bits.
- N ≤ 0 throws `std::invalid_argument`.

Temperature: `25 + raw / lsb_per_degc` °C. The divisor is 256 if the device's name is exactly
`LSM6DS3TR-C`, and 16 for every other name. The names that the kernel gives are `LSM6DS3` and
`LSM6DS3TR-C`, without a manufacturer.

## `SequenceTracker`

With `step = (sequence − last) mod 2^31`:

| Step | Meaning | Effect |
|---|---|---|
| no last one | first report | 0 missing |
| 0 | repeated | 0 missing |
| 1 to 2^30 | `step − 1` reports lost | if more than 0: `gaps` + 1, `lost` + missing |
| more than 2^30 | the counter went back: the Pico restarted | `restarts` + 1, 0 missing |

`reset()` forgets the last sequence, and keeps the counters.

## `describe_flags`

The names of the set bits, joined with `, `: `sample missed`, `report dropped (USB busy)`,
`sensor error`, and for all other bits together `unknown flags 0x%02x`. No flags give an empty text.

## Acceptance

`test_report_cpp` passes: scaling with the defaults (8000 counts are 17.5 °/s; 65 576 are 1 g within
0.1 %) and with N = 4; N = 0 throws; both temperature scales (−80 is 20 °C, 512 is 27 °C); unchanged
values are kept, initial ones too; the packet after `SYN_DROPPED` is skipped, and the values of
`resync()` are used; other codes and types are ignored; gaps, repeats, the wrap and a restart of the
sequence; the flags' names.

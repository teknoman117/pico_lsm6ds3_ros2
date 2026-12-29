# 8. Driver node

**Owns:** `src/imu_driver.hpp`, `src/imu_driver.cpp`. **Needs:** the interfaces of chapters
[3](03-report.md), [5](05-rest-and-bias.md) (`OdomStationaryDetector`), [6](06-pipeline.md) and
[7](07-event-device.md).

The component `pico_lsm6ds3_ros2::ImuDriver`, registered with `RCLCPP_COMPONENTS_REGISTER_NODE`.

## Interface

```cpp
// SPDX-License-Identifier: Apache-2.0
#ifndef IMU_DRIVER_HPP_
#define IMU_DRIVER_HPP_

#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "evdev_device.hpp"
#include "imu_pipeline.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/temperature.hpp"

namespace pico_lsm6ds3_ros2
{

/// The driver as a component. README.md describes its topics and parameters.
///
/// Threads: the reader thread owns the device and the pipeline, and publishes. The executor runs
/// the odometry callback and the diagnostics timer. They meet only in Shared, under its mutex,
/// which nobody holds while logging, publishing or waiting.
class ImuDriver : public rclcpp::Node
{
public:
  /// Returns at once; the reader thread finds and opens the device. Throws for an invalid
  /// parameter.
  explicit ImuDriver(const rclcpp::NodeOptions & options);

  /// Stops and joins the reader thread, which wakes immediately.
  ~ImuDriver() override;

private:
  struct Shared;

  /// Limits a log message to one per period. RCLCPP_*_THROTTLE keeps its state in a static, which
  /// all the drivers in the process would share, unsynchronised.
  class Throttle
  {
  public:
    explicit Throttle(std::chrono::seconds period) : period_(period) {}
    bool ready();

  private:
    std::chrono::seconds period_;
    std::optional<std::chrono::steady_clock::time_point> last_;
  };

  template <typename T>
  T declare(const std::string & name, const T & default_value, const std::string & description);
  void start_diagnostics();

  // The reader thread
  void run() noexcept;
  void connect_and_stream(bool & warned);
  void check_axes(EvdevDevice & device);
  void stream(EvdevDevice & device);
  void handle(const RawReport & report);
  void publish_temperature(const RawReport & report, double stamp);
  void update_status();

  // Set in the constructor, then only read
  std::string device_param_;
  std::string frame_id_;
  double temperature_sensitivity_ = 0.0;
  std::vector<double> gyro_variance_;
  std::vector<double> accel_variance_;
  bool zero_fuzz_ = true;
  std::chrono::milliseconds reconnect_interval_{};
  double reconnect_interval_s_ = 0.0;
  double temperature_period_ = 0.0;
  bool uses_odometry_ = false;
  double stationary_window_ = 0.0;
  double bias_init_duration_ = 0.0;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr temperature_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  std::shared_ptr<Shared> shared_;

  // The reader thread's own
  std::unique_ptr<ImuPipeline> pipeline_;
  double lsb_per_degc_ = 16.0;
  double next_temperature_ = 0.0;  // steady clock: the host clock can step
  Throttle dropped_log_{std::chrono::seconds(5)};
  Throttle lost_log_{std::chrono::seconds(5)};
  Throttle restart_log_{std::chrono::seconds(5)};
  Throttle error_log_{std::chrono::seconds(5)};
  Throttle flags_log_{std::chrono::seconds(5)};
  Throttle uncorrected_log_{std::chrono::seconds(10)};

  StopEvent stop_;
  std::thread reader_;
};

}  // namespace pico_lsm6ds3_ros2

#endif  // IMU_DRIVER_HPP_
```

## Topics

Node name: `pico_lsm6ds3_driver`.

| Topic | Type | QoS | |
|---|---|---|---|
| `imu/data_raw` | `sensor_msgs/msg/Imu` | reliable, volatile, keep last 50 | published |
| `imu/temperature` | `sensor_msgs/msg/Temperature` | keep last 10 | published, if `publish_temperature` |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | of `diagnostic_updater` | published |
| `odom_topic` | `nav_msgs/msg/Odometry` | keep last 10 | subscribed, only if `stationary_source` is `odom` or `both` |

**`Imu`:** the stamp, `frame_id`, the rates and accelerations of the pipeline. The diagonals (elements
0, 4, 8) of the two covariances are the variance parameters. `orientation_covariance[0]` is −1: there
is no orientation. All else keeps the message's defaults (0, and 1 for `orientation.w`).

**`Temperature`:** the stamp of the same report, `frame_id`, °C, variance 0. The first good report after
an opening, then one every `1 / max(temperature_rate, 0.001)` s on the steady clock: the next one is due that long after this one
was published. It does not wait for the bias.

Messages are published as `std::unique_ptr`, so that a subscriber in the process gets them without a
copy. A stamp is `llrint(seconds * 1e9)` nanoseconds.

## Parameters

Read once, in the constructor. Each has a description.

| Parameter | Type | Default | |
|---|---|---|---|
| `device` | string | empty | event device; empty: the first match of `/dev/input/by-id/usb-2e8a_LSM6DS3*-event-*` |
| `frame_id` | string | `imu_link` | |
| `samples_per_report` | integer | 8 | |
| `gyro_sensitivity_mdps` | double | 17.50 | |
| `accel_sensitivity_mg` | double | 0.122 | |
| `temperature_sensitivity` | double | 0.0 | counts for each °C. 0: by the device's name; any other value is used as it is |
| `angular_velocity_variance` | double[] | 3.2e-6, 1.0e-5, 2.7e-6 | (rad/s)² |
| `linear_acceleration_variance` | double[] | 1.6e-4, 1.2e-4, 1.2e-4 | (m/s²)² |
| `zero_fuzz` | bool | true | |
| `reconnect_interval` | double | 1.0 | s between attempts to open |
| `publish_temperature` | bool | true | |
| `temperature_rate` | double | 1.0 | Hz |
| `time_sync_window` | double | 5.0 | s |
| `time_sync_drift_window` | double | 60.0 | s |
| `stationary_source` | string | `imu` | `imu`, `odom` or `both` |
| `stationary_window` | double | 1.0 | s |
| `stationary_gyro_std` | double | 0.01 | rad/s |
| `stationary_accel_std` | double | 0.05 | m/s² |
| `stationary_gyro_mean` | double | 0.01 | rad/s |
| `odom_topic` | string | `/omni_wheel_drive_controller/odom` | |
| `odom_linear_threshold` | double | 0.005 | m/s |
| `odom_angular_threshold` | double | 0.01 | rad/s |
| `odom_hold_time` | double | 1.0 | s |
| `odom_timeout` | double | 0.5 | s |
| `bias_init_duration` | double | 2.5 | s |
| `bias_init_timeout` | double | 10.0 | s |
| `bias_time_constant` | double | 10.0 | s; 0: the bias stays as it is after the start |

The constructor **must** throw for: another `stationary_source`; fewer than 3 variances; a
`reconnect_interval` that is not finite and positive; and everything the pipeline refuses. It throws
before the thread starts. Loading then fails, and the container goes on. *Why here:* later it would
fail in the reader thread, again and again.

The pause between attempts is `reconnect_interval`, limited to 1 ms to 1 day.

## Threads

| Thread | Runs |
|---|---|
| `imu_reader`, one per node | the device, the assembler, the pipeline, both publishers, the logs |
| the executor's | constructor, destructor, the odometry callback, the diagnostics timer |

They share one object, `Shared`, behind its mutex: the odometry detector, the device's description
(connected, path, name, hardware id, fuzz), a copy of the pipeline's status, the last temperature, and
what the diagnostics remember from their last run. Nobody logs, publishes or waits with the mutex held.

**The callbacks must not use the node.** They hold `Shared` through a `shared_ptr`. *Why:* a
multi-threaded container can destroy the node while one of its callbacks still runs.

`diagnostic_updater::Updater` breaks that rule: its own timer calls it through a raw pointer. So the
node keeps the updater in a `shared_ptr`, sets the updater's period to a century, and creates its own
timer with the original period (`getPeriod()`, 1 s or the parameter `diagnostic_updater.period`)
whose callback owns the updater and calls `force_update()`.

The destructor sets the `StopEvent` and joins the reader, which wakes at once from any wait.

## Reader thread

No exception may leave it.

```
warned = false
do:
    open the device (parameter, or first match)
        failed: WARN once, until an opening succeeds
    stream(device)
        ENODEV, EIO, ENOENT: WARN disconnected.  Other device errors: ERROR
    any other exception: ERROR
    connected = false
while the stop event is not set within reconnect_interval
```

**`stream(device)`**

1. Check the axes. All ten codes must exist, else an `EINVAL` device error that names the missing ones.
   If an axis has fuzz or flat, the kernel hides small changes: warn, and if `zero_fuzz`, set both to 0
   on each such axis, and change nothing else (read its `input_absinfo` again just before). If that
   fails, log an error and go on.
2. Choose the temperature scale. Log the opening.
3. Make the assembler from the axes' current values. `pipeline.connect(steady now)`. Set the device's
   description, `connected` true. The hardware id is `<name> <uniq> <path>`.
4. `while device.wait(stop)`: read up to 256 events, and feed each to the assembler, with
   `sec + usec * 1e-6` as its time. If `dropped()` went from true to false, log it and `resync()` with
   the axes' current values. Handle each report. After each batch copy the pipeline's status to
   `Shared`.

**Handling a report**

1. With an odometry source: whether it is at rest at the report's arrival (`host_time`, not the stamp),
   from `Shared`.
2. `pipeline.process(report, odom_still, steady now)`.
3. Log what is to be logged, in this order: lost reports, a restart, the flags, the bias, uncorrected
   rates. With the error flag, stop after the flags.
4. If `publish`: publish the `Imu`. If the temperature is due: publish it.

**The odometry callback** passes `twist.linear.x`, `.y` and `twist.angular.z` to the detector with
`std::chrono::system_clock::now()`. It **must not** use the node's clock. *Why:* the detector compares
it with the events' times, which are never simulated.

## Logs

Both drivers log the same texts; `test_virtual_device` compares them. "5 s" means at most one in 5 s,
for each line of the table separately. A changed text does not pass earlier. Axes are listed in the
order of `kFieldCodes`. "At rest over the last" gives `stationary_window`. The interval and `bias_init_duration` are the parameters' values, not limited.

| Level | Text | When |
|---|---|---|
| WARN | `cannot open the IMU (<error>); retrying every <interval, %g> s` | first failure in a row. No match for the pattern is error 2, `no device matches`, with the pattern as path |
| INFO | `opened <path> -> <real path> (<name>)` | |
| WARN | `IMU disconnected (<error>); waiting for it` | |
| ERROR | `IMU read failed (<error>); reopening` | |
| ERROR | `IMU reader failed (<error>); reopening` | an exception that is no `DeviceError` (C++ only) |
| WARN | `axes with fuzz/flat (code: (fuzz, flat)): {3: (16, 0), 4: (16, 0)}. The kernel drops small changes on these. Fix the firmware: declare the HID application collection a Multi-axis Controller (Generic Desktop 0x08), not a Gamepad/Joystick.` | |
| INFO | `fuzz and flat set to 0 (EVIOCSABS)` | |
| ERROR | `cannot zero fuzz (<error>): the node needs write access to <path>. Small gyro and accel changes will be lost.` | |
| WARN | `evdev buffer overflow (SYN_DROPPED)` | 5 s |
| WARN | `<n> report(s) lost (sequence gap); <total> so far` | 5 s |
| WARN | `sequence went backwards: the Pico restarted` | 5 s |
| ERROR | `firmware flags 0x%02x: <names>; data is invalid, not published` | error flag, 5 s |
| WARN | `firmware flags 0x%02x: <names>` | other flags, 5 s |
| INFO | `gyro bias (rad/s): x %.5f y %.5f z %.5f. At rest over the last %.1f s, variance gyro (rad/s)^2 %.2e %.2e %.2e, accel (m/s^2)^2 %.2e %.2e %.2e` | `bias_estimated` |
| WARN | `no gyro bias yet (the IMU has not been at rest for <bias_init_duration, %g> s): publishing uncorrected rates` | `uncorrected`, 10 s |

Missing axes are a `DeviceError` with an empty path, because the text has it already:
`<path> (<name>) lacks ABS codes [<codes>]; is it the LSM6DS3 firmware?`.

## Diagnostics

One status, `IMU` (published as `pico_lsm6ds3_driver: IMU`). The hardware id is `pico_lsm6ds3` until a
device was open. "Since the last update" is, for the first one, since the constructor. The first line
that applies:

| Level | Message | If |
|---|---|---|
| ERROR | `device not connected` | |
| ERROR | `firmware reports a sensor error` | error flags since the last update |
| ERROR | `no reports` | fewer than 1 a second since the last update |
| WARN | `lost <n> reports, <n> missed samples, <n> USB busy since the last update` | any of them is not 0 |
| WARN | `axes have fuzz; small changes are dropped` | fuzz that was not set to 0 |
| WARN | `estimating the gyro bias (keep it still)` | no bias yet |
| OK | `ok` | |

Values, in this order: `device` (`<path> (<name>)`, `None (None)` before the first), `rate (Hz)` %.1f,
`reports`, `published`, `reports lost (sequence gaps)`, `sequence gaps`, `flag: sample missed`,
`flag: USB busy`, `flag: error`, `fuzz/flat found` (as in the log, or `none`), `gyro bias (rad/s)`
three %.5f with spaces between, `gyro bias estimated` and `stationary` (`True` or `False`), `stationary source`,
`clock drift (ppm)` %.2f, `latency (ms)` %.3f, `time sync restarts`, and, once there is one,
`temperature (degC)` %.2f.

## Acceptance

- `test_imu_driver` passes: it stops within 0.5 s during a pause of an hour; it refuses the invalid
  parameters; 30 nodes are destroyed one after the other while four threads run their callbacks.
- `test_virtual_device` passes.
- With the device: 210 messages a second, stamps 4.75 to 4.76 ms apart, `ok` about 4 s after the start.

// SPDX-License-Identifier: Apache-2.0
// ROS 2 driver for the Pico + LSM6DS3 USB HID IMU (evdev), as a component. The C++ counterpart of
// pico_lsm6ds3_ros2/driver_node.py: the same topics, parameters, diagnostics and log messages.
#include "imu_driver.hpp"

#include <pthread.h>
#include <stdlib.h>

#include <algorithm>
#include <cerrno>
#include <cinttypes>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace pico_lsm6ds3_ros2
{

namespace
{
using diagnostic_msgs::msg::DiagnosticStatus;
using diagnostic_updater::DiagnosticStatusWrapper;

constexpr char kDeviceGlob[] = "/dev/input/by-id/usb-2e8a_LSM6DS3*-event-*";

// Measured on the first device; see README, "Covariance".
const std::vector<double> kDefaultGyroVariance{3.2e-06, 1.0e-05, 2.7e-06};   // (rad/s)^2
const std::vector<double> kDefaultAccelVariance{1.6e-04, 1.2e-04, 1.2e-04};  // (m/s^2)^2

// More than the kernel queues for this device, so one read() empties the queue.
constexpr std::size_t kReadBatch = 256;

[[gnu::format(printf, 1, 2)]] std::string format(const char * pattern, ...)
{
  char text[512];
  va_list args;
  va_start(args, pattern);
  std::vsnprintf(text, sizeof(text), pattern, args);
  va_end(args);
  return text;
}

double steady_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

builtin_interfaces::msg::Time to_time_msg(double seconds)
{
  const std::int64_t ns = std::llrint(seconds * 1e9);
  builtin_interfaces::msg::Time time;
  time.sec = static_cast<std::int32_t>(ns / 1000000000);
  time.nanosec = static_cast<std::uint32_t>(ns % 1000000000);
  return time;
}

std::string real_path(const std::string & path)
{
  char * resolved = ::realpath(path.c_str(), nullptr);
  const std::string result = resolved != nullptr ? resolved : path;
  ::free(resolved);
  return result;
}

FieldValues current_values(const EvdevDevice & device)
{
  FieldValues values{};
  for (std::size_t i = 0; i < kFieldCount; ++i) {
    values[i] = device.absinfo(kFieldCodes[i]).value;
  }
  return values;
}

StationarySource parse_stationary_source(const std::string & name)
{
  if (name == "imu") {
    return StationarySource::kImu;
  }
  if (name == "odom") {
    return StationarySource::kOdom;
  }
  if (name == "both") {
    return StationarySource::kBoth;
  }
  throw std::invalid_argument("stationary_source must be one of imu, odom, both");
}

const char * yes_no(bool value) { return value ? "True" : "False"; }
}  // namespace

/// What the reader thread and the executor share. The callbacks own it (and the updater) through
/// shared pointers instead of using the node: a multi-threaded container can unload the node while
/// one of them still runs.
struct ImuDriver::Shared
{
  struct Device
  {
    bool connected = false;
    std::string path = "None";
    std::string name = "None";
    std::string hardware_id = "pico_lsm6ds3";
    std::string fuzz_found = "none";
    bool fuzz_unhandled = false;
  };

  explicit Shared(const OdomStationaryDetector & detector) : odom_still(detector) {}

  void diagnose(DiagnosticStatusWrapper & stat);

  std::mutex mutex;  // guards everything below
  OdomStationaryDetector odom_still;
  Device device;
  PipelineStatus status;
  std::optional<double> temperature;

  // At the last diagnostics update
  double previous_time = steady_seconds();
  PipelineStatus previous;

  std::string stationary_source;  // constant
};

bool ImuDriver::Throttle::ready()
{
  const auto now = std::chrono::steady_clock::now();
  if (last_ && now - *last_ < period_) {
    return false;
  }
  last_ = now;
  return true;
}

template <typename T>
T ImuDriver::declare(
  const std::string & name, const T & default_value, const std::string & description)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = description;
  return declare_parameter<T>(name, default_value, descriptor);
}

ImuDriver::ImuDriver(const rclcpp::NodeOptions & options) : Node("pico_lsm6ds3_driver", options)
{
  using std::string;
  PipelineConfig config;
  device_param_ =
    declare<string>("device", "", string("evdev node; empty: the first ") + kDeviceGlob);
  frame_id_ = declare<string>("frame_id", "imu_link", "frame_id of the messages");
  config.samples_per_report = declare<std::int64_t>(
    "samples_per_report", 8, "samples summed per report (firmware IMU_AVERAGE_N)");
  config.gyro_sensitivity_mdps =
    declare<double>("gyro_sensitivity_mdps", 17.50, "gyro mdps/LSB (firmware IMU_GY_FS: 500 dps)");
  config.accel_sensitivity_mg =
    declare<double>("accel_sensitivity_mg", 0.122, "accel mg/LSB (firmware IMU_XL_FS: 4 g)");
  temperature_sensitivity_ = declare<double>(
    "temperature_sensitivity", 0.0,
    "LSB/degC; 0: from the device name (LSM6DS3 16, LSM6DS3TR-C 256)");
  gyro_variance_ = declare<std::vector<double>>(
    "angular_velocity_variance", kDefaultGyroVariance,
    "diagonal of angular_velocity_covariance, (rad/s)^2, x y z");
  accel_variance_ = declare<std::vector<double>>(
    "linear_acceleration_variance", kDefaultAccelVariance,
    "diagonal of linear_acceleration_covariance, (m/s^2)^2, x y z");
  zero_fuzz_ = declare<bool>("zero_fuzz", true, "set fuzz and flat to 0 on axes that have them");
  reconnect_interval_s_ =
    declare<double>("reconnect_interval", 1.0, "seconds between open attempts");
  const bool publish_temperature =
    declare<bool>("publish_temperature", true, "publish imu/temperature");
  const double temperature_rate =
    declare<double>("temperature_rate", 1.0, "imu/temperature rate, Hz");

  config.time_sync_window =
    declare<double>("time_sync_window", 5.0, "seconds: the sliding minimum of the offset");
  config.time_sync_drift_window =
    declare<double>("time_sync_drift_window", 60.0, "seconds: the clock drift fit");

  const string stationary_source = declare<string>(
    "stationary_source", "imu", "what decides \"at rest\" for the gyro bias: imu, odom or both");
  config.stationary_source = parse_stationary_source(stationary_source);
  config.stationary_window =
    declare<double>("stationary_window", 1.0, "imu: seconds of samples judged together");
  config.stationary_gyro_std =
    declare<double>("stationary_gyro_std", 0.01, "imu: max gyro std per axis, rad/s");
  config.stationary_accel_std =
    declare<double>("stationary_accel_std", 0.05, "imu: max accel std per axis, m/s^2");
  config.stationary_gyro_mean = declare<double>(
    "stationary_gyro_mean", 0.01,
    "imu: max |gyro mean - bias| per axis, rad/s (slow steady turns)");
  const string odom_topic =
    declare<string>("odom_topic", "/omni_wheel_drive_controller/odom", "odom: the topic");
  const double odom_linear =
    declare<double>("odom_linear_threshold", 0.005, "odom: max speed at rest, m/s");
  const double odom_angular =
    declare<double>("odom_angular_threshold", 0.01, "odom: max turn rate at rest, rad/s");
  const double odom_hold =
    declare<double>("odom_hold_time", 1.0, "odom: seconds at rest before it counts");
  const double odom_timeout =
    declare<double>("odom_timeout", 0.5, "odom: older than this, not at rest, s");

  config.bias_init_duration =
    declare<double>("bias_init_duration", 2.5, "seconds of rest averaged for the startup bias");
  config.bias_init_timeout = declare<double>(
    "bias_init_timeout", 10.0, "seconds; publish without a bias estimate after this");
  config.bias_time_constant = declare<double>(
    "bias_time_constant", 10.0,
    "seconds; the bias follows the gyro at rest with this time constant; "
    "0 freezes it after startup");

  // Refuse here what would only fail, or spin, in the reader thread.
  if (gyro_variance_.size() < 3 || accel_variance_.size() < 3) {
    throw std::invalid_argument(
      "angular_velocity_variance and linear_acceleration_variance need 3 values");
  }
  if (!std::isfinite(reconnect_interval_s_) || reconnect_interval_s_ <= 0.0) {
    throw std::invalid_argument("reconnect_interval must be positive");
  }
  // At least 1 ms; at most a day, so that it fits the clock's integers.
  reconnect_interval_ =
    std::chrono::milliseconds(std::llrint(std::clamp(reconnect_interval_s_, 1e-3, 86400.0) * 1e3));
  temperature_period_ = 1.0 / std::max(temperature_rate, 1e-3);
  uses_odometry_ = config.stationary_source != StationarySource::kImu;
  stationary_window_ = config.stationary_window;
  bias_init_duration_ = config.bias_init_duration;
  pipeline_ = std::make_unique<ImuPipeline>(config);
  shared_ = std::make_shared<Shared>(
    OdomStationaryDetector(odom_linear, odom_angular, odom_hold, odom_timeout));
  shared_->stationary_source = stationary_source;

  // Volatile and keep-last, which intra-process communication requires.
  imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data_raw", rclcpp::QoS(50).reliable());
  if (publish_temperature) {
    temperature_pub_ =
      create_publisher<sensor_msgs::msg::Temperature>("imu/temperature", rclcpp::QoS(10));
  }
  if (uses_odometry_) {
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::QoS(10), [shared = shared_](const nav_msgs::msg::Odometry & msg) {
        // The clock of the event stamps it is compared with, also if ROS time is simulated.
        const double now =
          std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch())
            .count();
        const auto & twist = msg.twist.twist;
        std::lock_guard<std::mutex> lock(shared->mutex);
        shared->odom_still.update(now, twist.linear.x, twist.linear.y, twist.angular.z);
      });
  }
  start_diagnostics();

  // Last: from here on nothing may throw, and the thread uses everything above.
  reader_ = std::thread(&ImuDriver::run, this);
}

ImuDriver::~ImuDriver()
{
  stop_.set();
  if (reader_.joinable()) {
    reader_.join();
  }
}

void ImuDriver::start_diagnostics()
{
  auto updater = std::make_shared<diagnostic_updater::Updater>(this);
  updater->setHardwareID("pico_lsm6ds3");  // until a device is open; see diagnose()
  updater->add(
    "IMU", [shared = shared_](DiagnosticStatusWrapper & stat) { shared->diagnose(stat); });

  // The updater's own timer calls it through a raw pointer, so a multi-threaded executor could
  // still be running it while the node is unloaded. Park that timer (a century), and call the
  // updater from one that shares its ownership.
  const rclcpp::Duration period = updater->getPeriod();
  updater->setPeriod(rclcpp::Duration::from_seconds(4e9));
  diagnostics_timer_ =
    rclcpp::create_timer(this, get_clock(), period, [updater] { updater->force_update(); });
}

// --- the reader thread ----------------------------------------------------------------------

void ImuDriver::run() noexcept
{
  try {
    ::pthread_setname_np(::pthread_self(), "imu_reader");
    bool warned = false;
    do {
      try {
        connect_and_stream(warned);
      } catch (const std::exception & e) {
        RCLCPP_ERROR(get_logger(), "IMU reader failed (%s); reopening", e.what());
      }
      std::lock_guard<std::mutex> lock(shared_->mutex);
      shared_->device.connected = false;
    } while (!stop_.wait_for(reconnect_interval_));
  } catch (...) {
    // Not even the error could be logged. An exception that left the thread would end the process,
    // and with it every other node in the container.
  }
}

void ImuDriver::connect_and_stream(bool & warned)
{
  std::unique_ptr<EvdevDevice> device;
  try {
    const std::string path = device_param_.empty() ? first_match(kDeviceGlob) : device_param_;
    if (path.empty()) {
      throw DeviceError(ENOENT, "no device matches", kDeviceGlob);
    }
    device = std::make_unique<EvdevDevice>(path);
  } catch (const DeviceError & e) {
    if (!warned) {
      RCLCPP_WARN(
        get_logger(), "cannot open the IMU (%s); retrying every %g s", e.what(),
        reconnect_interval_s_);
      warned = true;
    }
    return;
  }
  warned = false;
  try {
    stream(*device);
  } catch (const DeviceError & e) {
    if (e.error() == ENODEV || e.error() == EIO || e.error() == ENOENT) {
      RCLCPP_WARN(get_logger(), "IMU disconnected (%s); waiting for it", e.what());
    } else {
      RCLCPP_ERROR(get_logger(), "IMU read failed (%s); reopening", e.what());
    }
  }
}

/// Reports fuzz and flat (the kernel's hysteresis), and zeroes them if allowed.
void ImuDriver::check_axes(EvdevDevice & device)
{
  std::string missing;
  for (const std::uint16_t code : kFieldCodes) {
    if (!device.has_axis(code)) {
      missing += (missing.empty() ? "" : ", ") + std::to_string(code);
    }
  }
  if (!missing.empty()) {
    throw DeviceError(
      EINVAL,
      device.path() + " (" + device.name() + ") lacks ABS codes [" + missing +
        "]; is it the LSM6DS3 firmware?",
      "");
  }

  std::string found;
  std::vector<std::uint16_t> codes;
  for (const std::uint16_t code : kFieldCodes) {
    const input_absinfo info = device.absinfo(code);
    if (info.fuzz != 0 || info.flat != 0) {
      codes.push_back(code);
      found += format("%s%d: (%d, %d)", found.empty() ? "" : ", ", code, info.fuzz, info.flat);
    }
  }
  bool zeroed = false;
  if (!codes.empty()) {
    found = "{" + found + "}";
    RCLCPP_WARN(
      get_logger(),
      "axes with fuzz/flat (code: (fuzz, flat)): %s. The kernel drops small changes on these. Fix "
      "the firmware: declare the HID application collection a Multi-axis Controller (Generic "
      "Desktop 0x08), not a Gamepad/Joystick.",
      found.c_str());
    if (zero_fuzz_) {
      try {
        for (const std::uint16_t code : codes) {
          input_absinfo info = device.absinfo(code);
          info.fuzz = 0;
          info.flat = 0;
          device.set_absinfo(code, info);
        }
        zeroed = true;
        RCLCPP_INFO(get_logger(), "fuzz and flat set to 0 (EVIOCSABS)");
      } catch (const DeviceError & e) {
        RCLCPP_ERROR(
          get_logger(),
          "cannot zero fuzz (%s): the node needs write access to %s. Small gyro and "
          "accel changes will be lost.",
          e.what(), device.path().c_str());
      }
    }
  }
  std::lock_guard<std::mutex> lock(shared_->mutex);
  shared_->device.fuzz_found = codes.empty() ? "none" : found;
  shared_->device.fuzz_unhandled = !codes.empty() && !zeroed;
}

void ImuDriver::stream(EvdevDevice & device)
{
  check_axes(device);
  lsb_per_degc_ = temperature_sensitivity_ != 0.0 ? temperature_sensitivity_
                                                  : temperature_lsb_per_degc(device.name());
  RCLCPP_INFO(
    get_logger(), "opened %s -> %s (%s)", device.path().c_str(), real_path(device.path()).c_str(),
    device.name().c_str());

  ReportAssembler assembler(current_values(device));
  pipeline_->connect(steady_seconds());
  next_temperature_ = 0.0;
  {
    std::lock_guard<std::mutex> lock(shared_->mutex);
    shared_->device.path = device.path();
    shared_->device.name = device.name();
    shared_->device.hardware_id = device.name() + " " + device.uniq() + " " + device.path();
    shared_->device.connected = true;
  }

  std::vector<input_event> events(kReadBatch);
  while (device.wait(stop_)) {
    const std::size_t count = device.read(events);
    for (std::size_t i = 0; i < count; ++i) {
      const input_event & event = events[i];
      const bool dropped = assembler.dropped();
      const auto report = assembler.feed(
        event.type, event.code, event.value,
        static_cast<double>(event.input_event_sec) +
          static_cast<double>(event.input_event_usec) * 1e-6);
      if (dropped && !assembler.dropped()) {
        // SYN_DROPPED: the kernel's buffer overflowed. Its packet is skipped; take the current
        // values from the device (evdev documentation).
        if (dropped_log_.ready()) {
          RCLCPP_WARN(get_logger(), "evdev buffer overflow (SYN_DROPPED)");
        }
        assembler.resync(current_values(device));
      }
      if (report) {
        handle(*report);
      }
    }
    update_status();
  }
}

void ImuDriver::handle(const RawReport & report)
{
  bool odom_still = false;
  if (uses_odometry_) {
    std::lock_guard<std::mutex> lock(shared_->mutex);
    odom_still = shared_->odom_still.stationary(report.host_time);
  }
  const double now = steady_seconds();
  const PipelineResult result = pipeline_->process(report, odom_still, now);

  if (result.missing > 0 && lost_log_.ready()) {
    RCLCPP_WARN(
      get_logger(), "%" PRId64 " report(s) lost (sequence gap); %" PRId64 " so far", result.missing,
      pipeline_->status().lost);
  }
  if (result.pico_restarted && restart_log_.ready()) {
    RCLCPP_WARN(get_logger(), "sequence went backwards: the Pico restarted");
  }
  if ((report.flags & kFlagError) != 0) {
    if (error_log_.ready()) {
      RCLCPP_ERROR(
        get_logger(), "firmware flags 0x%02x: %s; data is invalid, not published",
        static_cast<unsigned>(report.flags), describe_flags(report.flags).c_str());
    }
    return;
  }
  if (report.flags != 0 && flags_log_.ready()) {
    RCLCPP_WARN(
      get_logger(), "firmware flags 0x%02x: %s", static_cast<unsigned>(report.flags),
      describe_flags(report.flags).c_str());
  }
  if (result.bias_estimated) {
    const Vector3 bias = pipeline_->status().bias;
    const ImuStationaryDetector & d = pipeline_->detector();
    RCLCPP_INFO(
      get_logger(),
      "gyro bias (rad/s): x %.5f y %.5f z %.5f. At rest over the last %.1f s, "
      "variance gyro (rad/s)^2 %.2e %.2e %.2e, accel (m/s^2)^2 %.2e %.2e %.2e",
      bias[0], bias[1], bias[2], stationary_window_, d.variance(0), d.variance(1), d.variance(2),
      d.variance(3), d.variance(4), d.variance(5));
  }
  if (result.uncorrected && uncorrected_log_.ready()) {
    RCLCPP_WARN(
      get_logger(),
      "no gyro bias yet (the IMU has not been at rest for %g s): publishing "
      "uncorrected rates",
      bias_init_duration_);
  }

  if (result.publish) {
    // A unique_ptr, so a subscriber in the same process gets this very message.
    auto msg = std::make_unique<sensor_msgs::msg::Imu>();
    msg->header.stamp = to_time_msg(result.stamp);
    msg->header.frame_id = frame_id_;
    msg->orientation_covariance[0] = -1.0;  // no orientation
    msg->angular_velocity.x = result.angular_velocity[0];
    msg->angular_velocity.y = result.angular_velocity[1];
    msg->angular_velocity.z = result.angular_velocity[2];
    msg->linear_acceleration.x = result.linear_acceleration[0];
    msg->linear_acceleration.y = result.linear_acceleration[1];
    msg->linear_acceleration.z = result.linear_acceleration[2];
    for (std::size_t i = 0; i < 3; ++i) {
      msg->angular_velocity_covariance[4 * i] = gyro_variance_[i];
      msg->linear_acceleration_covariance[4 * i] = accel_variance_[i];
    }
    imu_pub_->publish(std::move(msg));
  }

  if (temperature_pub_ && now >= next_temperature_) {
    next_temperature_ = now + temperature_period_;
    publish_temperature(report, result.stamp);
  }
}

void ImuDriver::publish_temperature(const RawReport & report, double stamp)
{
  auto msg = std::make_unique<sensor_msgs::msg::Temperature>();
  msg->header.stamp = to_time_msg(stamp);
  msg->header.frame_id = frame_id_;
  msg->temperature = temperature_degc(report.temperature, lsb_per_degc_);
  msg->variance = 0.0;
  {
    std::lock_guard<std::mutex> lock(shared_->mutex);
    shared_->temperature = msg->temperature;
  }
  temperature_pub_->publish(std::move(msg));
}

void ImuDriver::update_status()
{
  const PipelineStatus status = pipeline_->status();
  std::lock_guard<std::mutex> lock(shared_->mutex);
  shared_->status = status;
}

// --- diagnostics (the executor) -------------------------------------------------------------

void ImuDriver::Shared::diagnose(DiagnosticStatusWrapper & stat)
{
  std::lock_guard<std::mutex> lock(mutex);
  const double now = steady_seconds();
  const double rate =
    static_cast<double>(status.reports - previous.reports) / std::max(now - previous_time, 1e-3);
  const auto lost = static_cast<int>(status.lost - previous.lost);
  const auto missed = static_cast<int>(status.samples_missed - previous.samples_missed);
  const auto busy = static_cast<int>(status.usb_busy - previous.usb_busy);
  const bool errors = status.errors != previous.errors;
  previous_time = now;
  previous = status;

  // Here, not with Updater::setHardwareID() when the device opens: that is not synchronised.
  stat.hardware_id = device.hardware_id;

  if (!device.connected) {
    stat.summary(DiagnosticStatus::ERROR, "device not connected");
  } else if (errors) {
    stat.summary(DiagnosticStatus::ERROR, "firmware reports a sensor error");
  } else if (rate < 1.0) {
    stat.summary(DiagnosticStatus::ERROR, "no reports");
  } else if (lost != 0 || missed != 0 || busy != 0) {
    stat.summary(
      DiagnosticStatus::WARN,
      format(
        "lost %d reports, %d missed samples, %d USB busy since the last update", lost, missed,
        busy));
  } else if (device.fuzz_unhandled) {
    stat.summary(DiagnosticStatus::WARN, "axes have fuzz; small changes are dropped");
  } else if (!status.bias_initialized) {
    stat.summary(DiagnosticStatus::WARN, "estimating the gyro bias (keep it still)");
  } else {
    stat.summary(DiagnosticStatus::OK, "ok");
  }

  const Vector3 & bias = status.bias;
  stat.add("device", device.path + " (" + device.name + ")");
  stat.add("rate (Hz)", format("%.1f", rate));
  stat.add("reports", std::to_string(status.reports));
  stat.add("published", std::to_string(status.published));
  stat.add("reports lost (sequence gaps)", std::to_string(status.lost));
  stat.add("sequence gaps", std::to_string(status.gaps));
  stat.add("flag: sample missed", std::to_string(status.samples_missed));
  stat.add("flag: USB busy", std::to_string(status.usb_busy));
  stat.add("flag: error", std::to_string(status.errors));
  stat.add("fuzz/flat found", device.fuzz_found);
  stat.add("gyro bias (rad/s)", format("%.5f %.5f %.5f", bias[0], bias[1], bias[2]));
  stat.add("gyro bias estimated", yes_no(status.bias_initialized));
  stat.add("stationary", yes_no(status.stationary));
  stat.add("stationary source", stationary_source);
  stat.add("clock drift (ppm)", format("%.2f", status.drift_ppm));
  stat.add("latency (ms)", format("%.3f", status.latency * 1e3));
  stat.add("time sync restarts", std::to_string(status.time_sync_restarts));
  if (temperature) {
    stat.add("temperature (degC)", format("%.2f", *temperature));
  }
}

}  // namespace pico_lsm6ds3_ros2

RCLCPP_COMPONENTS_REGISTER_NODE(pico_lsm6ds3_ros2::ImuDriver)

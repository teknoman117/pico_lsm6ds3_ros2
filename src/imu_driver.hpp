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

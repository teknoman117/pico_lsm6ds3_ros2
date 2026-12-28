// SPDX-License-Identifier: Apache-2.0
// The component without a device: parameters, starting and stopping.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "imu_driver.hpp"

using namespace std::chrono_literals;  // NOLINT(build/namespaces)
using pico_lsm6ds3_ros2::ImuDriver;
using Clock = std::chrono::steady_clock;

namespace
{
rclcpp::NodeOptions options(std::vector<rclcpp::Parameter> parameters = {})
{
  parameters.emplace_back("device", "/dev/input/no-such-device");
  return rclcpp::NodeOptions().parameter_overrides(parameters).use_intra_process_comms(true);
}
}  // namespace

class ImuDriverTest : public testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(ImuDriverTest, StopsAtOnceWhileWaitingForTheDevice)
{
  auto node = std::make_shared<ImuDriver>(options({{"reconnect_interval", 3600.0}}));
  std::this_thread::sleep_for(200ms);  // the reader is in its wait now
  const auto start = Clock::now();
  node.reset();
  EXPECT_LT(Clock::now() - start, 500ms);
}

TEST_F(ImuDriverTest, RefusesInvalidParameters)
{
  const std::vector<rclcpp::Parameter> invalid{
    {"stationary_source", "lidar"},
    {"samples_per_report", 0},
    {"angular_velocity_variance", std::vector<double>{1.0, 1.0}},
    {"reconnect_interval", 0.0},
    {"stationary_window", -1.0},
    {"time_sync_window", -1.0},
    {"time_sync_drift_window", -1.0},
    {"frame_id", 5},
  };
  for (const auto & parameter : invalid) {
    EXPECT_ANY_THROW(ImuDriver(options({parameter}))) << parameter.get_name();
  }
}

TEST_F(ImuDriverTest, UnloadsWhileItsCallbacksRun)
{
  // As in component_container_mt: other threads run the node's callbacks while it is destroyed.
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  auto odometry = std::make_shared<rclcpp::Node>("odometry", options());
  auto publisher = odometry->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
  executor.add_node(odometry);
  std::atomic<bool> done{false};
  std::thread spinner([&executor] { executor.spin(); });
  std::thread source([&] {
    while (!done) {
      publisher->publish(std::make_unique<nav_msgs::msg::Odometry>());
      std::this_thread::sleep_for(100us);
    }
  });
  for (int i = 0; i < 30; ++i) {
    auto node = std::make_shared<ImuDriver>(options(
      {{"stationary_source", "both"},
       {"odom_topic", "odom"},
       {"reconnect_interval", 0.001},
       {"diagnostic_updater.period", 0.0005}}));
    executor.add_node(node);
    std::this_thread::sleep_for(20ms);
    executor.remove_node(node);
    node.reset();
  }
  done = true;
  source.join();
  executor.cancel();
  spinner.join();
}

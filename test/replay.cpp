// SPDX-License-Identifier: Apache-2.0
// Runs a recorded or synthetic event stream (stdin) through the C++ logic and prints what the
// driver would publish, for test_cpp_matches_python.py. One command per line:
//   source imu|odom|both           before anything else
//   open <steady s> <10 values>    the device was opened, with these axis values (kFieldCodes)
//   state <10 values>              the device's current values, for the resync after SYN_DROPPED
//   odom <host s> <vx> <vy> <wz>
//   ev <steady s> <sec> <usec> <type> <code> <value>
#include <cstdio>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>

#include "imu_pipeline.hpp"

using namespace pico_lsm6ds3_ros2;  // NOLINT(build/namespaces)

int main()
{
  PipelineConfig config;
  std::unique_ptr<ImuPipeline> pipeline;
  ReportAssembler assembler;
  OdomStationaryDetector odom;
  FieldValues state{};
  const auto read_values = [&state](std::istream & in) {
    for (auto & value : state) {
      in >> value;
    }
  };

  for (std::string line; std::getline(std::cin, line);) {
    std::istringstream in(line);
    std::string command;
    in >> command;
    if (command == "source") {
      std::string source;
      in >> source;
      config.stationary_source = std::map<std::string, StationarySource>{
        {"imu", StationarySource::kImu},
        {"odom", StationarySource::kOdom},
        {"both",
         StationarySource::kBoth}}.at(source);
      pipeline = std::make_unique<ImuPipeline>(config);
    } else if (command == "open") {
      double now;
      in >> now;
      read_values(in);
      assembler = ReportAssembler(state);
      pipeline->connect(now);
    } else if (command == "state") {
      read_values(in);
    } else if (command == "odom") {
      double t, vx, vy, wz;
      in >> t >> vx >> vy >> wz;
      odom.update(t, vx, vy, wz);
    } else if (command == "ev") {
      double now;
      std::int64_t sec, usec;
      std::uint16_t type, code;
      std::int32_t value;
      in >> now >> sec >> usec >> type >> code >> value;
      const bool dropped = assembler.dropped();
      const auto report = assembler.feed(
        type, code, value, static_cast<double>(sec) + static_cast<double>(usec) * 1e-6);
      if (dropped && !assembler.dropped()) {
        assembler.resync(state);
      }
      if (!report) {
        continue;
      }
      const auto r = pipeline->process(*report, odom.stationary(report->host_time), now);
      if (r.publish) {
        std::printf(
          "imu %.17g %.17g %.17g %.17g %.17g %.17g %.17g\n", r.stamp, r.angular_velocity[0],
          r.angular_velocity[1], r.angular_velocity[2], r.linear_acceleration[0],
          r.linear_acceleration[1], r.linear_acceleration[2]);
      }
    }
  }
  const PipelineStatus s = pipeline->status();
  std::printf(
    "status %ld %ld %ld %ld %ld %ld %ld %ld %d %d %.17g %.17g %.17g %.17g %.17g\n",
    static_cast<long>(s.reports), static_cast<long>(s.published),          // NOLINT(runtime/int)
    static_cast<long>(s.lost), static_cast<long>(s.gaps),                  // NOLINT(runtime/int)
    static_cast<long>(s.samples_missed), static_cast<long>(s.usb_busy),    // NOLINT(runtime/int)
    static_cast<long>(s.errors), static_cast<long>(s.time_sync_restarts),  // NOLINT(runtime/int)
    s.bias_initialized, s.stationary, s.drift_ppm, s.latency, s.bias[0], s.bias[1], s.bias[2]);
  return 0;
}

// SPDX-License-Identifier: Apache-2.0
#include "imu_pipeline.hpp"

namespace pico_lsm6ds3_ros2
{

ImuPipeline::ImuPipeline(const PipelineConfig & config)
: config_(config),
  scaler_(config.samples_per_report, config.gyro_sensitivity_mdps, config.accel_sensitivity_mg),
  timesync_(config.time_sync_window, config.time_sync_drift_window),
  imu_still_(
    config.stationary_window, config.stationary_gyro_std, config.stationary_accel_std,
    config.stationary_gyro_mean),
  bias_(config.bias_init_duration, config.bias_time_constant)
{
}

void ImuPipeline::connect(double now)
{
  timesync_.reset();
  sequence_.reset();
  restart_bias(now);
}

void ImuPipeline::restart_bias(double now)
{
  bias_.reset();
  imu_still_.reset();
  connected_at_ = now;
}

PipelineResult ImuPipeline::process(const RawReport & report, bool odom_still, double now)
{
  PipelineResult result;
  ++reports_;
  const std::int64_t restarts = sequence_.restarts();
  result.missing = sequence_.update(report.sequence);
  result.pico_restarted = sequence_.restarts() != restarts;
  if (result.pico_restarted) {
    restart_bias(now);
  }
  samples_missed_ += (report.flags & kFlagSampleMissed) != 0;
  usb_busy_ += (report.flags & kFlagUsbBusy) != 0;
  errors_ += (report.flags & kFlagError) != 0;

  result.stamp = timesync_.update(report.timestamp, report.host_time);
  if (report.flags & kFlagError) {
    return result;  // the data is 0
  }

  const Vector3 gyro = scaler_.gyro(report.gyro);
  const Vector3 accel = scaler_.accel(report.accel);
  const bool imu_still =
    imu_still_.update(result.stamp, gyro, accel, bias_.initialized() ? &bias_.bias() : nullptr);
  switch (config_.stationary_source) {
    case StationarySource::kImu:
      stationary_ = imu_still;
      break;
    case StationarySource::kOdom:
      stationary_ = odom_still;
      break;
    case StationarySource::kBoth:
      stationary_ = odom_still && imu_still;
      break;
  }
  result.bias_estimated = bias_.update(result.stamp, gyro, stationary_);

  if (!bias_.initialized()) {
    if (now - connected_at_ < config_.bias_init_timeout) {
      return result;
    }
    result.uncorrected = true;
  }
  const Vector3 & bias = bias_.bias();
  result.publish = true;
  result.angular_velocity = {gyro[0] - bias[0], gyro[1] - bias[1], gyro[2] - bias[2]};
  result.linear_acceleration = accel;
  ++published_;
  return result;
}

PipelineStatus ImuPipeline::status() const
{
  PipelineStatus status;
  status.reports = reports_;
  status.published = published_;
  status.lost = sequence_.lost();
  status.gaps = sequence_.gaps();
  status.samples_missed = samples_missed_;
  status.usb_busy = usb_busy_;
  status.errors = errors_;
  status.time_sync_restarts = timesync_.resets();
  status.drift_ppm = timesync_.drift_ppm();
  status.latency = timesync_.latency();
  status.bias = bias_.bias();
  status.bias_initialized = bias_.initialized();
  status.stationary = stationary_;
  return status;
}

}  // namespace pico_lsm6ds3_ros2

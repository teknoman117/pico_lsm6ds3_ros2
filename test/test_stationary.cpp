// SPDX-License-Identifier: Apache-2.0
// The cases of test_stationary.py.
#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <stdexcept>
#include <vector>

#include "imu_pipeline.hpp"
#include "stationary.hpp"

using namespace pico_lsm6ds3_ros2;  // NOLINT(build/namespaces)

namespace
{
constexpr double kDt = 1.0 / 208.0;
constexpr Vector3 kBias{0.026, -0.149, 0.003};

int steps(double seconds) { return static_cast<int>(seconds / kDt); }

/// An IMU at rest, or turning at a constant rate about z.
class Imu
{
public:
  explicit Imu(unsigned seed) : rng_(seed) {}

  Vector3 gyro(double rate_z = 0.0)
  {
    return {
      kBias[0] + 0.003 * normal_(rng_), kBias[1] + 0.003 * normal_(rng_),
      kBias[2] + rate_z + 0.003 * normal_(rng_)};
  }
  Vector3 accel()
  {
    return {0.01 * normal_(rng_), 0.01 * normal_(rng_), 9.81 + 0.01 * normal_(rng_)};
  }

private:
  std::mt19937 rng_;
  std::normal_distribution<double> normal_;
};
}  // namespace

TEST(ImuStationaryDetector, RestAndMotion)
{
  Imu imu(0);
  ImuStationaryDetector d(1.0);
  double t = 0.0;
  for (int i = 0; i < steps(3); ++i, t += kDt) {
    const bool still = d.update(t, imu.gyro(), imu.accel(), nullptr);
    if (i == 0) {
      EXPECT_FALSE(still);  // the window is not full yet
    } else if (i > steps(1)) {
      EXPECT_TRUE(still) << i;
    }
  }
  // A bump: a sharp gyro and accel spike. Not stationary until it has left the window.
  Vector3 g = imu.gyro();
  Vector3 a = imu.accel();
  g[0] += 1.0;
  a[0] += 3.0;
  EXPECT_FALSE(d.update(t, g, a, nullptr));
  t += kDt;
  bool still = false;
  for (int i = 0; i < steps(2); ++i, t += kDt) {
    still = d.update(t, imu.gyro(), imu.accel(), nullptr);
    if (i < steps(0.9)) {
      EXPECT_FALSE(still) << i;
    }
  }
  EXPECT_TRUE(still);
}

TEST(ImuStationaryDetector, SlowSteadyTurn)
{
  // A slow steady turn has no more variance than rest: only the mean check sees it.
  Imu imu(1);
  ImuStationaryDetector d(1.0);
  bool still = false;
  for (int i = 0; i < steps(2); ++i) {
    still = d.update(i * kDt, imu.gyro(0.05), imu.accel(), nullptr);
  }
  EXPECT_TRUE(still);                  // without a bias reference: looks stationary
  EXPECT_FALSE(d.stationary(&kBias));  // with one: turning at 0.05 rad/s
}

TEST(ImuStationaryDetector, TimeGoingBackwardsEmptiesTheWindow)
{
  Imu imu(4);
  ImuStationaryDetector d(1.0);
  bool still = false;
  for (int i = 0; i < steps(2); ++i) {
    still = d.update(i * kDt, imu.gyro(), imu.accel(), nullptr);
  }
  EXPECT_TRUE(still);
  EXPECT_FALSE(d.update(0.5, imu.gyro(), imu.accel(), nullptr));
}

TEST(ImuStationaryDetector, RejectsBadWindow)
{
  EXPECT_THROW(ImuStationaryDetector(-1.0), std::invalid_argument);
}

TEST(OdomStationaryDetector, HoldTimeoutAndMotion)
{
  OdomStationaryDetector d(0.005, 0.01, 1.0, 0.5);
  EXPECT_FALSE(d.stationary(0.0));
  double t = 0.0;
  for (; t < 0.9; t += 0.02) {
    d.update(t, 0.0, 0.0, 0.0);
  }
  EXPECT_FALSE(d.stationary(t));  // not still for 1 s yet
  for (; t < 1.5; t += 0.02) {
    d.update(t, 0.001, 0.0, 0.002);
  }
  EXPECT_TRUE(d.stationary(t));
  EXPECT_FALSE(d.stationary(t + 1.0));  // odometry stopped arriving
  d.update(t, 0.2, 0.0, 0.0);           // moving
  EXPECT_FALSE(d.stationary(t));
}

TEST(GyroBiasEstimator, StartupAndTracking)
{
  Imu imu(2);
  GyroBiasEstimator b(2.5, 5.0);
  double t = 0.0;
  double done_at = -1.0;
  for (int i = 0; i < steps(3); ++i, t += kDt) {
    if (b.update(t, imu.gyro(), true)) {
      done_at = t;
    }
  }
  ASSERT_TRUE(b.initialized());
  EXPECT_GE(done_at, 2.5);
  EXPECT_LT(done_at, 2.6);
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(b.bias()[i], kBias[i], 0.001);
  }
  // The bias shifts by 0.01 rad/s on z; at rest the estimate follows.
  for (int i = 0; i < steps(30); ++i, t += kDt) {
    b.update(t, imu.gyro(0.01), true);
  }
  EXPECT_NEAR(b.bias()[2], kBias[2] + 0.01, 0.001);
  // Not stationary: the estimate holds.
  const Vector3 held = b.bias();
  for (int i = 0; i < 200; ++i, t += kDt) {
    b.update(t, {1.0, 1.0, 1.0}, false);
  }
  EXPECT_EQ(b.bias(), held);
}

TEST(GyroBiasEstimator, RestartsOnMotion)
{
  Imu imu(3);
  GyroBiasEstimator b(2.5);
  double t = 0.0;
  for (int i = 0; i < steps(2); ++i, t += kDt) {
    b.update(t, imu.gyro(), true);
  }
  b.update(t, {0.5, 0.5, 0.5}, false);  // moved before 2.5 s of rest
  t += kDt;
  for (int i = 0; i < steps(2); ++i, t += kDt) {
    b.update(t, imu.gyro(), true);
  }
  EXPECT_FALSE(b.initialized());  // needs 2.5 s of continuous rest
}

TEST(OdomStationaryDetector, AnOutageIsNotRest)
{
  for (const double back_at : {20.0, -20.0}) {  // messages return later, or the clock stepped back
    OdomStationaryDetector d(0.005, 0.01, 1.0, 0.5);
    for (int i = 0; i < 100; ++i) {
      d.update(i * 0.02, 0.0, 0.0, 0.0);
    }
    EXPECT_TRUE(d.stationary(1.98));
    d.update(back_at, 0.0, 0.0, 0.0);
    EXPECT_FALSE(d.stationary(back_at));  // it may have moved: the hold time starts again
    for (int i = 0; i < 51; ++i) {
      d.update(back_at + i * 0.02, 0.0, 0.0, 0.0);
    }
    EXPECT_TRUE(d.stationary(back_at + 1.0 + 1e-6));
  }
}

// The offset of the gyro changes at every power-up, by more than the detector takes for rest.
TEST(ImuPipeline, MeasuresTheBiasAgainAfterAPowerUp)
{
  for (const bool reconnected : {true, false}) {
    ImuPipeline pipeline{PipelineConfig{}};
    RawReport report;
    report.sequence = 100000;
    report.accel = {0, 0, 65574};
    double t = 0.0;
    PipelineResult result;
    const auto rest = [&](double seconds, int offset) {
      report.gyro = {0, 0, offset};
      for (const double end = t + seconds; t < end; t += kDt) {
        ++report.sequence;
        report.timestamp += static_cast<std::int32_t>(kDt * 1e6);
        report.host_time = 1.8e9 + t;
        result = pipeline.process(report, false, t);
      }
    };
    pipeline.connect(t);
    rest(5.0, 100);
    ASSERT_TRUE(result.publish);
    EXPECT_NEAR(result.angular_velocity[2], 0.0, 1e-4);

    if (reconnected) {
      pipeline.connect(t);
    } else {
      report.sequence = 0;  // the Pico restarted, and the device stayed open
    }
    rest(1.0, 3000);
    EXPECT_FALSE(result.publish);  // not with the old bias
    rest(4.0, 3000);
    ASSERT_TRUE(result.publish);
    EXPECT_FALSE(result.uncorrected);
    EXPECT_NEAR(result.angular_velocity[2], 0.0, 1e-4);
  }
}

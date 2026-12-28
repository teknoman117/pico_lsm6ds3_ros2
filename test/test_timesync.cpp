// SPDX-License-Identifier: Apache-2.0
// The cases of test_timesync.py.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

#include "report.hpp"
#include "timesync.hpp"

using namespace pico_lsm6ds3_ros2;  // NOLINT(build/namespaces)

namespace
{
constexpr std::int64_t kPeriodUs = 4756;  // the measured report period
constexpr double kPeriod = kPeriodUs * 1e-6;

struct Sample
{
  double truth;  // host time of the window midpoint
  double stamp;
  double arrival;
};

struct Stream
{
  std::int64_t start_raw = 0;
  double offset = 1.8e9;
  double drift_ppm = 0.0;
  unsigned seed = 1;
  double start_device = 0.0;
};

std::vector<Sample> simulate(TimestampMapper & mapper, int n, const Stream & s = {})
{
  std::mt19937 rng(s.seed);
  std::uniform_real_distribution<double> latency(2e-4, 1.7e-3);  // never below 0.2 ms
  std::vector<Sample> out;
  for (int i = 0; i < n; ++i) {
    const std::int64_t device_us = i * kPeriodUs;
    const double device = s.start_device + device_us * 1e-6;
    const double truth = s.offset + device * (1.0 + s.drift_ppm * 1e-6);
    const double arrival = truth + latency(rng);
    const auto raw = static_cast<std::int32_t>((s.start_raw + device_us) % kWrap);
    out.push_back({truth, mapper.update(raw, arrival), arrival});
  }
  return out;
}

/// The smallest and largest error of the stamps, leaving out the first `skip`.
std::pair<double, double> errors(const std::vector<Sample> & samples, std::size_t skip)
{
  double low = std::numeric_limits<double>::infinity();
  double high = -low;
  for (std::size_t i = skip; i < samples.size(); ++i) {
    low = std::min(low, samples[i].stamp - samples[i].truth);
    high = std::max(high, samples[i].stamp - samples[i].truth);
  }
  return {low, high};
}
}  // namespace

TEST(TimestampMapper, Unwrap)
{
  TimestampMapper m;
  EXPECT_EQ(m.unwrap(static_cast<std::int32_t>(kWrap - 1000)), 0);
  EXPECT_EQ(m.unwrap(static_cast<std::int32_t>(kWrap - 10)), 990);
  EXPECT_EQ(m.unwrap(5), 1005);  // across the 2^31 wrap
  EXPECT_EQ(m.unwrap(5005), 6005);
}

TEST(TimestampMapper, UnwrapRejectsBackwardsJump)
{
  TimestampMapper m;
  m.unwrap(1000000);
  EXPECT_EQ(m.unwrap(500000), std::nullopt);
}

TEST(TimestampMapper, StampsFollowDeviceClockNotArrivalJitter)
{
  TimestampMapper m;
  const auto out = simulate(m, 3000);
  const auto [low, high] = errors(out, 300);
  EXPECT_LT(high, 0.3e-3);
  EXPECT_GE(low, 0.0);
  double shortest = 1.0;
  double longest = 0.0;
  for (std::size_t i = 301; i < out.size(); ++i) {
    shortest = std::min(shortest, out[i].stamp - out[i - 1].stamp);
    longest = std::max(longest, out[i].stamp - out[i - 1].stamp);
  }
  EXPECT_LT(longest - shortest, 30e-6);
}

TEST(TimestampMapper, NeverLaterThanArrivalAndMonotonic)
{
  TimestampMapper m;
  Stream s;
  s.drift_ppm = -60.0;
  const auto out = simulate(m, 2000, s);
  for (std::size_t i = 0; i < out.size(); ++i) {
    EXPECT_LE(out[i].stamp, out[i].arrival + 1e-9);
    if (i > 0) {
      EXPECT_GT(out[i].stamp, out[i - 1].stamp);
    }
  }
}

TEST(TimestampMapper, TracksDrift)
{
  for (const double drift : {-60.0, 40.0}) {
    TimestampMapper m(5.0, 60.0);
    Stream s;
    s.drift_ppm = drift;
    const auto out = simulate(m, static_cast<int>(120 / kPeriod), s);
    EXPECT_NEAR(m.drift_ppm(), drift, 5.0);
    const auto [low, high] = errors(out, out.size() - 12000);
    EXPECT_LT(high, 0.35e-3);
    EXPECT_GT(low, 0.0);
  }
}

TEST(TimestampMapper, AcrossWrap)
{
  TimestampMapper m;
  Stream s;
  s.start_raw = kWrap - 2000000;  // wraps after ~2 s
  EXPECT_LT(errors(simulate(m, 2000, s), 300).second, 0.3e-3);
  EXPECT_EQ(m.resets(), 0);
}

TEST(TimestampMapper, RestartOnDeviceReset)
{
  TimestampMapper m;
  Stream s;
  s.start_raw = 50000000;
  simulate(m, 500, s);
  s.start_raw = 0;
  s.start_device = 500 * kPeriod;
  s.seed = 2;
  const auto out = simulate(m, 500, s);
  EXPECT_EQ(m.resets(), 1);
  EXPECT_LT(std::abs(out.back().stamp - out.back().truth), 2e-3);
}

TEST(TimestampMapper, RestartOnHostClockStep)
{
  for (const double step : {2.0, -0.25, -3.0, -60.0}) {
    TimestampMapper m;
    simulate(m, 5000);
    Stream s;
    s.start_raw = 5000 * kPeriodUs;
    s.offset += step;
    s.start_device = 5000 * kPeriod;
    const auto out = simulate(m, 500, s);
    EXPECT_EQ(m.resets(), 1) << step;
    for (const auto & sample : out) {
      ASSERT_LT(std::abs(sample.stamp - sample.truth), 2e-3) << step;
    }
  }
}

TEST(TimestampMapper, RejectsBadWindows)
{
  EXPECT_THROW(TimestampMapper(-1.0, 60.0), std::invalid_argument);
  EXPECT_THROW(TimestampMapper(5.0, std::nan("")), std::invalid_argument);
}

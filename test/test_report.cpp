// SPDX-License-Identifier: Apache-2.0
// The cases of test_report.py.
#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <stdexcept>

#include "report.hpp"

using namespace pico_lsm6ds3_ros2;  // NOLINT(build/namespaces)

namespace
{
constexpr double kDegree = M_PI / 180.0;

std::optional<RawReport> packet(
  ReportAssembler & assembler, const std::map<int, int> & values, double t)
{
  for (const auto & [code, value] : values) {
    EXPECT_FALSE(assembler.feed(EV_ABS, code, value, t));
  }
  return assembler.feed(EV_SYN, SYN_REPORT, 0, t);
}

using Ints = std::array<std::int32_t, 3>;
}  // namespace

TEST(Scaler, Gyro)
{
  // 8 samples of 1000 counts at 17.50 mdps/LSB = 17.5 dps
  const Vector3 v = Scaler().gyro({8000, -8000, 0});
  EXPECT_NEAR(v[0], 17.5 * kDegree, 1e-12);
  EXPECT_NEAR(v[1], -17.5 * kDegree, 1e-12);
  EXPECT_EQ(v[2], 0.0);
}

TEST(Scaler, AccelOneG)
{
  // 0.122 mg/LSB: 1 g = 8197 counts, 65574 in a sum of 8
  EXPECT_NEAR(Scaler().accel({0, 0, 8 * 8197})[2], 9.80665, 9.80665e-3);
}

TEST(Scaler, Custom)
{
  const Scaler s(4, 70.0, 0.488);
  EXPECT_NEAR(s.gyro({4, 0, 0})[0], 0.070 * kDegree, 1e-12);
  EXPECT_NEAR(s.accel({4, 0, 0})[0], 0.488e-3 * 9.80665, 1e-12);
}

TEST(Scaler, BadDivisor) { EXPECT_THROW(Scaler(0), std::invalid_argument); }

TEST(Temperature, BothSensors)
{
  EXPECT_DOUBLE_EQ(temperature_degc(-80, temperature_lsb_per_degc("LSM6DS3")), 20.0);
  EXPECT_DOUBLE_EQ(temperature_degc(512, temperature_lsb_per_degc("LSM6DS3TR-C")), 27.0);
  EXPECT_DOUBLE_EQ(temperature_lsb_per_degc("something else"), 16.0);
}

TEST(ReportAssembler, KeepsUnchangedValues)
{
  FieldValues initial{};
  initial[kAccelX] = 1;
  initial[kAccelY] = 2;
  initial[kAccelZ] = 3;
  ReportAssembler assembler(initial);
  auto r = packet(
    assembler,
    {{ABS_RX, 10},
     {ABS_RY, 20},
     {ABS_RZ, 30},
     {ABS_MISC, 1000},
     {ABS_RUDDER, 5},
     {ABS_THROTTLE, -7}},
    1.5);
  ASSERT_TRUE(r);
  EXPECT_EQ(r->gyro, (Ints{10, 20, 30}));
  EXPECT_EQ(r->accel, (Ints{1, 2, 3}));  // never sent: the initial values
  EXPECT_EQ(r->timestamp, 1000);
  EXPECT_EQ(r->sequence, 5);
  EXPECT_EQ(r->temperature, -7);
  EXPECT_EQ(r->flags, 0);
  EXPECT_EQ(r->host_time, 1.5);
  // Only the timestamp, sequence and gyro x change: the rest keep their last values.
  r = packet(assembler, {{ABS_RX, 11}, {ABS_MISC, 5800}, {ABS_RUDDER, 6}}, 1.6);
  ASSERT_TRUE(r);
  EXPECT_EQ(r->gyro, (Ints{11, 20, 30}));
  EXPECT_EQ(r->accel, (Ints{1, 2, 3}));
  EXPECT_EQ(r->timestamp, 5800);
  EXPECT_EQ(r->sequence, 6);
  EXPECT_EQ(r->temperature, -7);
}

TEST(ReportAssembler, SkipsDroppedPacket)
{
  ReportAssembler assembler;
  assembler.feed(EV_ABS, ABS_RX, 5, 0.0);
  EXPECT_FALSE(assembler.feed(EV_SYN, SYN_DROPPED, 0, 0.0));
  EXPECT_TRUE(assembler.dropped());
  assembler.feed(EV_ABS, ABS_RX, 6, 0.0);
  EXPECT_FALSE(assembler.feed(EV_SYN, SYN_REPORT, 0, 0.0));  // the packet after SYN_DROPPED
  EXPECT_FALSE(assembler.dropped());
  FieldValues values{};
  values[kGyroX] = 9;
  assembler.resync(values);
  EXPECT_EQ(packet(assembler, {{ABS_MISC, 1}}, 0.1)->gyro[0], 9);
}

TEST(ReportAssembler, IgnoresOtherCodes)
{
  ReportAssembler assembler;
  EXPECT_FALSE(assembler.feed(EV_ABS, ABS_HAT0X, 99, 0.0));
  EXPECT_FALSE(assembler.feed(EV_KEY, KEY_A, 1, 0.0));
  EXPECT_FALSE(assembler.feed(EV_SYN, SYN_CONFIG, 0, 0.0));
  EXPECT_EQ(packet(assembler, {}, 0.0)->gyro, (Ints{0, 0, 0}));
}

TEST(SequenceTracker, GapsAndWrap)
{
  SequenceTracker seq;
  EXPECT_EQ(seq.update(10), 0);
  EXPECT_EQ(seq.update(11), 0);
  EXPECT_EQ(seq.update(14), 2);
  EXPECT_EQ(seq.gaps(), 1);
  EXPECT_EQ(seq.lost(), 2);
  EXPECT_EQ(seq.update(14), 0);  // a repeat
  seq.reset();
  seq.update(static_cast<std::int32_t>(kWrap - 2));
  EXPECT_EQ(seq.update(static_cast<std::int32_t>(kWrap - 1)), 0);
  EXPECT_EQ(seq.update(0), 0);  // wraps mod 2^31
  EXPECT_EQ(seq.update(2), 1);
}

TEST(SequenceTracker, Restart)
{
  SequenceTracker seq;
  seq.update(5000);
  EXPECT_EQ(seq.update(0), 0);  // backwards: the Pico restarted, not a gap
  EXPECT_EQ(seq.restarts(), 1);
  EXPECT_EQ(seq.lost(), 0);
}

TEST(DescribeFlags, Names)
{
  EXPECT_EQ(describe_flags(0), "");
  EXPECT_EQ(
    describe_flags(kFlagSampleMissed | kFlagUsbBusy), "sample missed, report dropped (USB busy)");
  EXPECT_EQ(describe_flags(kFlagError | 0x80), "sensor error, unknown flags 0x80");
}

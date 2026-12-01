#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "core/safety/fault_monitor.hpp"

using core::safety::CommsWatchdog;
using core::safety::FaultInputs;
using core::safety::FaultMonitor;
using core::timing::DeadlineVerdict;
namespace s = core::safety;

namespace {
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

FaultInputs nominal() {
  return {true, {0.0f, 0.0f, 9.81f}, {0.0f, 0.0f, 0.0f}, 0.0f, 12.0f, DeadlineVerdict::kOk};
}
}  // namespace

TEST(FaultMonitor, NominalHasNoFaults) {
  FaultMonitor fm;
  EXPECT_EQ(fm.update(nominal()), s::kFaultNone);
}

TEST(FaultMonitor, FallAbove45Deg) {
  FaultMonitor fm;
  auto in = nominal();
  in.pitch_rad = config::kFallPitch_rad - 0.001f;
  EXPECT_EQ(fm.update(in), s::kFaultNone);
  in.pitch_rad = -(config::kFallPitch_rad + 0.001f);  // backwards too
  EXPECT_EQ(fm.update(in), s::kFaultFall);
}

TEST(FaultMonitor, ImuInvalidOnlyAfterMoreThan3Consecutive) {
  FaultMonitor fm;
  auto in = nominal();
  in.imu_valid = false;
  for (int i = 0; i < 3; ++i) EXPECT_EQ(fm.update(in), s::kFaultNone) << i;
  EXPECT_EQ(fm.update(in), s::kFaultImuInvalid);   // 4th
  EXPECT_EQ(fm.update(nominal()), s::kFaultNone);  // a valid sample clears the count
  for (int i = 0; i < 3; ++i) EXPECT_EQ(fm.update(in), s::kFaultNone);
}

TEST(FaultMonitor, ImuInvalidCounterSaturates) {
  FaultMonitor fm;
  auto in = nominal();
  in.imu_valid = false;
  for (int i = 0; i < 100'000; ++i) fm.update(in);
  EXPECT_EQ(fm.update(in), s::kFaultImuInvalid);
}

TEST(FaultMonitor, ImplausibleImuValues) {
  FaultMonitor fm;
  auto in = nominal();
  in.accel_mps2[0] = config::kImuAccelFullScale_mps2;  // saturated
  EXPECT_EQ(fm.update(in), s::kFaultImuImplausible);
  in = nominal();
  in.gyro_rad_s[2] = -config::kImuGyroFullScale_rad_s;
  EXPECT_EQ(fm.update(in), s::kFaultImuImplausible);
  in = nominal();
  in.accel_mps2[1] = kNaN;
  EXPECT_EQ(fm.update(in), s::kFaultImuImplausible);
  in = nominal();
  in.gyro_rad_s[0] = std::numeric_limits<float>::infinity();
  EXPECT_EQ(fm.update(in), s::kFaultImuImplausible);
}

TEST(FaultMonitor, NonFinitePitchIsImplausibleNotSilentlyOk) {
  // |NaN| > 45 deg is false, so a NaN estimate must be caught explicitly.
  FaultMonitor fm;
  auto in = nominal();
  in.pitch_rad = kNaN;
  EXPECT_EQ(fm.update(in), s::kFaultImuImplausible);
}

TEST(FaultMonitor, InvalidSampleSkipsPlausibilityCheck) {
  FaultMonitor fm;
  auto in = nominal();
  in.imu_valid = false;
  in.accel_mps2[0] = kNaN;  // garbage in an invalid sample is expected
  EXPECT_EQ(fm.update(in), s::kFaultNone);
}

TEST(FaultMonitor, DeadlineFaultPassesThroughWarningDoesNot) {
  FaultMonitor fm;
  auto in = nominal();
  in.deadline = DeadlineVerdict::kWarning;
  EXPECT_EQ(fm.update(in), s::kFaultNone);
  in.deadline = DeadlineVerdict::kFault;
  EXPECT_EQ(fm.update(in), s::kFaultDeadline);
}

TEST(FaultMonitor, BatteryLowIsDebounced) {
  FaultMonitor fm;
  auto in = nominal();
  in.battery_v = config::kBatteryCutoff_v - 0.1f;
  for (uint32_t i = 1; i < config::kBatteryDebounce_ticks; ++i) {
    ASSERT_EQ(fm.update(in), s::kFaultNone) << i;
  }
  EXPECT_EQ(fm.update(in), s::kFaultBatteryLow);
}

TEST(FaultMonitor, BatterySagShorterThanDebounceIsIgnored) {
  FaultMonitor fm;
  auto low = nominal();
  low.battery_v = 9.0f;
  for (uint32_t i = 0; i < config::kBatteryDebounce_ticks - 1; ++i) fm.update(low);
  fm.update(nominal());  // recovers for one tick
  for (uint32_t i = 0; i < config::kBatteryDebounce_ticks - 1; ++i) {
    ASSERT_EQ(fm.update(low), s::kFaultNone);
  }
}

TEST(FaultMonitor, NaNBatteryCountsAsLow) {
  FaultMonitor fm;
  auto in = nominal();
  in.battery_v = kNaN;
  uint32_t f = 0;
  for (uint32_t i = 0; i < config::kBatteryDebounce_ticks; ++i) f = fm.update(in);
  EXPECT_EQ(f, s::kFaultBatteryLow);
}

TEST(FaultMonitor, MultipleFaultsCombine) {
  FaultMonitor fm;
  auto in = nominal();
  in.pitch_rad = 1.0f;
  in.deadline = DeadlineVerdict::kFault;
  EXPECT_EQ(fm.update(in), s::kFaultFall | s::kFaultDeadline);
  EXPECT_EQ(fm.active(), s::kFaultFall | s::kFaultDeadline);
}

TEST(CommsWatchdog, InactiveUntilFirstCommand) {
  const CommsWatchdog wd;
  EXPECT_FALSE(wd.stale(10'000'000));
}

TEST(CommsWatchdog, StaleAfterTimeout) {
  CommsWatchdog wd;
  wd.feed(1'000'000);
  EXPECT_FALSE(wd.stale(1'000'000 + config::kCommsTimeout_us));
  EXPECT_TRUE(wd.stale(1'000'000 + config::kCommsTimeout_us + 1));
  wd.feed(2'000'000);
  EXPECT_FALSE(wd.stale(2'000'100));
  wd.disable();
  EXPECT_FALSE(wd.stale(9'000'000));
}

TEST(CommsWatchdog, MicrosWrapIsHandled) {
  CommsWatchdog wd;
  wd.feed(UINT32_MAX - 100'000);
  EXPECT_FALSE(wd.stale(200'000));  // 300'001 us later, across the wrap
  EXPECT_TRUE(wd.stale(500'000));
}

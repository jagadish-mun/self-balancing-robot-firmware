#include <gtest/gtest.h>

#include <cmath>

#include "core/estimation/imu_calibration.hpp"
#include "synthetic_imu.hpp"

using core::estimation::CalStatus;
using core::estimation::GyroCalibration;
using core::estimation::LevelCalibration;
using core::math::deg_to_rad;
using core::math::Vec3;

namespace {
constexpr uint32_t kN = config::kCalSamples;
const Vec3 kBias{0.01f, -0.02f, 0.03f};
}  // namespace

TEST(GyroCalibration, StillRobotEstimatesBias) {
  synth::Noise noise;
  GyroCalibration cal;
  for (uint32_t i = 0; i + 1 < kN; ++i) {
    ASSERT_EQ(cal.add(synth::add(kBias, noise.vec(0.002f))), CalStatus::kInProgress);
  }
  ASSERT_EQ(cal.add(synth::add(kBias, noise.vec(0.002f))), CalStatus::kDone);
  for (size_t i = 0; i < 3; ++i) EXPECT_NEAR(cal.bias_rad_s()[i], kBias[i], 0.001f);
}

TEST(GyroCalibration, MovingRobotIsRejectedThenRetries) {
  synth::Noise noise;
  GyroCalibration cal;
  CalStatus st = CalStatus::kInProgress;
  for (uint32_t i = 0; i < kN; ++i) st = cal.add(synth::add(kBias, noise.vec(0.05f)));
  EXPECT_EQ(st, CalStatus::kRejected);
  EXPECT_FALSE(cal.done());
  // Robot put down and left still: the retry succeeds after another full window.
  for (uint32_t i = 0; i < kN; ++i) st = cal.add(synth::add(kBias, noise.vec(0.002f)));
  EXPECT_EQ(st, CalStatus::kDone);
  EXPECT_NEAR(cal.bias_rad_s()[1], kBias[1], 0.001f);
}

TEST(GyroCalibration, DoneIsStickyUntilRestart) {
  GyroCalibration cal;
  for (uint32_t i = 0; i < kN; ++i) cal.add(kBias);
  ASSERT_TRUE(cal.done());
  EXPECT_EQ(cal.add({1.0f, 1.0f, 1.0f}), CalStatus::kDone);
  EXPECT_FLOAT_EQ(cal.bias_rad_s()[0], kBias[0]);  // later samples ignored
  cal.restart();
  EXPECT_FALSE(cal.done());
  EXPECT_EQ(cal.add(kBias), CalStatus::kInProgress);
}

TEST(LevelCalibration, HeldAtBalancePointGivesOffset) {
  synth::Noise noise;
  LevelCalibration cal;
  CalStatus st = CalStatus::kInProgress;
  for (uint32_t i = 0; i < kN; ++i) {
    st = cal.add(synth::add(synth::gravity_accel(deg_to_rad(2.0f)), noise.vec(0.1f)));
  }
  ASSERT_EQ(st, CalStatus::kDone);
  EXPECT_NEAR(cal.offset_rad(), deg_to_rad(2.0f), deg_to_rad(0.1f));
}

TEST(LevelCalibration, WobblingIsRejected) {
  LevelCalibration cal;
  CalStatus st = CalStatus::kInProgress;
  for (uint32_t i = 0; i < kN; ++i) {
    const float wobble = deg_to_rad(3.0f) * std::sin(static_cast<float>(i) * 0.05f);
    st = cal.add(synth::gravity_accel(wobble));
  }
  EXPECT_EQ(st, CalStatus::kRejected);
  EXPECT_FALSE(cal.done());
}

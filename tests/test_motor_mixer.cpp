#include <gtest/gtest.h>

#include <cmath>

#include "core/control/motor_mixer.hpp"

using core::control::mix;
using core::control::MixerParams;

namespace {
// Nominal battery and no deadband: isolates the steer/saturation logic.
constexpr MixerParams kPlain{0.0f, 12.0f};
}  // namespace

TEST(MotorMixer, SteerIsDifferential) {
  const auto d = mix(0.3f, 0.1f, 12.0f, kPlain);
  EXPECT_FLOAT_EQ(d.left, 0.4f);
  EXPECT_FLOAT_EQ(d.right, 0.2f);
}

TEST(MotorMixer, BalanceHasPriorityOverSteer) {
  const auto d = mix(0.9f, 0.5f, 12.0f, kPlain);  // only 0.1 headroom for steering
  EXPECT_FLOAT_EQ(d.left, 1.0f);
  EXPECT_FLOAT_EQ(d.right, 0.8f);
  EXPECT_FLOAT_EQ(0.5f * (d.left + d.right), 0.9f);  // balance component preserved
}

TEST(MotorMixer, SaturatedBalanceAllowsNoSteer) {
  const auto d = mix(1.5f, 0.3f, 12.0f, kPlain);
  EXPECT_FLOAT_EQ(d.left, 1.0f);
  EXPECT_FLOAT_EQ(d.right, 1.0f);
}

TEST(MotorMixer, DeadbandAddsMinimumDutyInCommandDirection) {
  const MixerParams p{0.05f, 12.0f};
  EXPECT_FLOAT_EQ(mix(0.1f, 0.0f, 12.0f, p).left, 0.05f + 0.95f * 0.1f);
  EXPECT_FLOAT_EQ(mix(-0.1f, 0.0f, 12.0f, p).left, -(0.05f + 0.95f * 0.1f));
  EXPECT_FLOAT_EQ(mix(1.0f, 0.0f, 12.0f, p).left, 1.0f);  // full scale stays full scale
}

TEST(MotorMixer, ZeroCommandIsExactlyZero) {
  const MixerParams p{0.05f, 12.0f};
  const auto d = mix(0.0f, 0.0f, 12.0f, p);
  EXPECT_EQ(d.left, 0.0f);
  EXPECT_EQ(d.right, 0.0f);
  EXPECT_EQ(mix(0.0005f, 0.0f, 12.0f, p).left, 0.0f);
}

TEST(MotorMixer, BatteryCompensationScalesByNominalOverMeasured) {
  EXPECT_FLOAT_EQ(mix(0.5f, 0.0f, 10.0f, kPlain).left, 0.5f * 12.0f / 10.0f);
  EXPECT_FLOAT_EQ(mix(0.5f, 0.0f, 12.6f, kPlain).left, 0.5f * 12.0f / 12.6f);
}

TEST(MotorMixer, BatteryCompensationIsBoundedAndIgnoresBrokenSense) {
  EXPECT_FLOAT_EQ(mix(0.2f, 0.0f, 3.0f, kPlain).left, 0.4f);  // scale capped at 2
  EXPECT_FLOAT_EQ(mix(0.2f, 0.0f, 0.0f, kPlain).left, 0.2f);  // 0 V reading: no scaling
  EXPECT_FLOAT_EQ(mix(0.2f, 0.0f, std::nanf(""), kPlain).left, 0.2f);
}

TEST(MotorMixer, OutputNeverExceedsUnity) {
  const MixerParams p{0.05f, 12.0f};
  for (int i = -20; i <= 20; ++i) {
    for (int j = -10; j <= 10; ++j) {
      const auto d = mix(0.1f * static_cast<float>(i), 0.1f * static_cast<float>(j), 9.0f, p);
      ASSERT_LE(std::fabs(d.left), 1.0f);
      ASSERT_LE(std::fabs(d.right), 1.0f);
    }
  }
}

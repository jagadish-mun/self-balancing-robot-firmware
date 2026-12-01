#include <gtest/gtest.h>

#include "core/control/pid.hpp"
#include "core/math/scalar.hpp"

using core::control::Pid;
using core::control::PidLimits;

namespace {
constexpr float kDt = 0.002f;
constexpr PidLimits kWide{-100.0f, 100.0f, 100.0f, 0.0f};  // effectively unlimited, no D filter
}  // namespace

// ---- core/math -------------------------------------------------------------------------------

TEST(Math, DegRadRoundTrip) {
  EXPECT_NEAR(core::math::deg_to_rad(180.0f), core::math::kPi, 1e-6f);
  EXPECT_NEAR(core::math::rad_to_deg(core::math::deg_to_rad(37.0f)), 37.0f, 1e-4f);
}

TEST(Math, WrapPi) {
  using core::math::kPi;
  using core::math::wrap_pi;
  EXPECT_NEAR(wrap_pi(0.5f), 0.5f, 1e-6f);
  EXPECT_NEAR(wrap_pi(3.0f * kPi), -kPi, 1e-5f);
  EXPECT_NEAR(wrap_pi(-0.5f - 4.0f * kPi), -0.5f, 1e-5f);
  EXPECT_NEAR(wrap_pi(1000.0f), 1000.0f - 159.0f * 2.0f * kPi, 1e-3f);
}

TEST(Math, LowPassConvergesAndPassThrough) {
  EXPECT_EQ(core::math::lowpass_alpha(0.0f, kDt), 1.0f);
  core::math::LowPass lp;
  const float a = core::math::lowpass_alpha(10.0f, kDt);
  for (int i = 0; i < 2000; ++i) lp.step(1.0f, a);
  EXPECT_NEAR(lp.value(), 1.0f, 1e-5f);
}

// ---- PID -------------------------------------------------------------------------------------

TEST(Pid, ProportionalOnly) {
  Pid pid(kWide, {2.0f, 0.0f, 0.0f});
  EXPECT_FLOAT_EQ(pid.step(1.0f, 0.25f, kDt), 1.5f);
}

TEST(Pid, IntegralAccumulates) {
  Pid pid(kWide, {0.0f, 1.0f, 0.0f});
  float u = 0.0f;
  for (int i = 0; i < 10; ++i) u = pid.step(1.0f, 0.0f, 0.1f);
  EXPECT_NEAR(u, 1.0f, 1e-5f);
}

TEST(Pid, NoDerivativeKickOnSetpointStep) {
  Pid pid(kWide, {0.0f, 0.0f, 1.0f});
  pid.step(0.0f, 0.0f, kDt);
  EXPECT_FLOAT_EQ(pid.step(10.0f, 0.0f, kDt), 0.0f);  // setpoint jumped, measurement did not
}

TEST(Pid, DerivativeOnMeasurement) {
  Pid pid(kWide, {0.0f, 0.0f, 0.5f});
  pid.step(0.0f, 0.0f, kDt);
  // measurement rising at 1 unit/s -> D = -kd * 1
  EXPECT_NEAR(pid.step(0.0f, 1.0f * kDt, kDt), -0.5f, 1e-4f);
}

TEST(Pid, ExternalRateInput) {
  Pid pid(kWide, {1.0f, 0.0f, 0.1f});
  // error 0.2 -> P = 0.2; rate 3 -> D = -0.3
  EXPECT_NEAR(pid.step_with_rate(0.2f, 0.0f, 3.0f, kDt), -0.1f, 1e-6f);
}

TEST(Pid, DerivativeLowPassFilter) {
  const PidLimits lim{-100.0f, 100.0f, 100.0f, 10.0f};
  Pid pid(lim, {0.0f, 0.0f, 1.0f});
  const float a = core::math::lowpass_alpha(10.0f, kDt);
  pid.step_with_rate(0.0f, 0.0f, 0.0f, kDt);
  EXPECT_NEAR(pid.step_with_rate(0.0f, 0.0f, 1.0f, kDt), -a, 1e-6f);  // one filter step
  float u = 0.0f;
  for (int i = 0; i < 1000; ++i) u = pid.step_with_rate(0.0f, 0.0f, 1.0f, kDt);
  EXPECT_NEAR(u, -1.0f, 1e-4f);  // converges to the unfiltered value
}

TEST(Pid, OutputClamped) {
  Pid pid({-1.0f, 1.0f, 100.0f, 0.0f}, {10.0f, 0.0f, 0.0f});
  EXPECT_FLOAT_EQ(pid.step(1.0f, 0.0f, kDt), 1.0f);
  EXPECT_FLOAT_EQ(pid.step(-1.0f, 0.0f, kDt), -1.0f);
}

TEST(Pid, AntiWindupStopsIntegratingInSaturation) {
  Pid pid({-1.0f, 1.0f, 100.0f, 0.0f}, {0.5f, 5.0f, 0.0f});
  for (int i = 0; i < 5000; ++i) pid.step(10.0f, 0.0f, kDt);  // saturated high for 10 s
  EXPECT_LE(pid.integral(), 1.0f);  // would hit the 100 cap without anti-windup
  // Error reverses: output must leave saturation immediately, not after unwinding.
  EXPECT_LT(pid.step(-1.0f, 0.0f, kDt), 1.0f);
}

TEST(Pid, IntegralLimitIndependentOfOutputLimit) {
  Pid pid({-100.0f, 100.0f, 0.3f, 0.0f}, {0.0f, 1.0f, 0.0f});
  float u = 0.0f;
  for (int i = 0; i < 1000; ++i) u = pid.step(1.0f, 0.0f, 0.01f);
  EXPECT_FLOAT_EQ(pid.integral(), 0.3f);
  EXPECT_FLOAT_EQ(u, 0.3f);
}

TEST(Pid, ResetClearsState) {
  Pid pid(kWide, {0.0f, 1.0f, 1.0f});
  for (int i = 0; i < 100; ++i) pid.step(1.0f, static_cast<float>(i) * 0.01f, kDt);
  pid.reset();
  EXPECT_EQ(pid.integral(), 0.0f);
  // First step after reset: no stale derivative from the old measurement, only ki*e*dt.
  EXPECT_FLOAT_EQ(pid.step(0.0f, 5.0f, kDt), -5.0f * kDt);
}

TEST(Pid, BumplessGainChange) {
  Pid pid(kWide, {1.0f, 0.5f, 0.2f});
  float u = 0.0f;
  for (int i = 0; i < 50; ++i) u = pid.step_with_rate(1.0f, 0.4f, 0.3f, kDt);
  pid.set_gains({3.0f, 0.5f, 0.05f});
  const float u_after = pid.step_with_rate(1.0f, 0.4f, 0.3f, kDt);
  // Only the one extra integration step (ki * e * dt) may separate them.
  EXPECT_NEAR(u_after, u + 0.5f * 0.6f * kDt, 1e-5f);
  EXPECT_FLOAT_EQ(pid.gains().kp, 3.0f);
}

TEST(Pid, FeedForwardAdds) {
  Pid pid(kWide, {1.0f, 0.0f, 0.0f});
  EXPECT_FLOAT_EQ(pid.step(1.0f, 0.0f, kDt, 0.25f), 1.25f);
}

TEST(Pid, FeedForwardRespectsClamp) {
  Pid pid({-1.0f, 1.0f, 1.0f, 0.0f}, {1.0f, 0.0f, 0.0f});
  EXPECT_FLOAT_EQ(pid.step(0.5f, 0.0f, kDt, 0.8f), 1.0f);
}

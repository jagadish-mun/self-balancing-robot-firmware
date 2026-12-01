#include <gtest/gtest.h>

#include "core/control/balance_controller.hpp"
#include "core/math/scalar.hpp"

using core::control::BalanceController;
using core::control::BalanceGains;
using core::control::BalanceInputs;
using core::math::deg_to_rad;

namespace {
constexpr float kDt = config::kControlDt_s;
constexpr BalanceGains kGains{{10.0f, 0.0f, 0.5f}, {0.5f, 0.0f, 0.0f}, {0.1f, 0.0f, 0.0f}};

BalanceInputs upright() { return {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}; }
}  // namespace

TEST(BalanceController, ForwardLeanDrivesWheelsForward) {
  BalanceController c(kGains);
  BalanceInputs in = upright();
  in.pitch_rad = deg_to_rad(3.0f);
  EXPECT_GT(c.step(in, false, kDt).balance_duty, 0.0f);
  in.pitch_rad = deg_to_rad(-3.0f);
  EXPECT_LT(c.step(in, false, kDt).balance_duty, 0.0f);
}

TEST(BalanceController, FallingForwardRateDrivesWheelsForward) {
  BalanceController c(kGains);
  BalanceInputs in = upright();
  in.pitch_rate_rad_s = 1.0f;  // D term from the gyro rate
  EXPECT_NEAR(c.step(in, false, kDt).balance_duty, 0.5f, 1e-5f);
}

TEST(BalanceController, WantingToGoForwardLeansForward) {
  BalanceController c(kGains);
  BalanceInputs in = upright();
  in.velocity_sp_mps = 0.2f;
  const auto out = c.step(in, true, kDt);
  EXPECT_GT(out.pitch_sp_rad, 0.0f);
  // Non-minimum phase: with the body upright and a forward-lean setpoint, the wheels first
  // drive BACKWARD so the body tips forward.
  EXPECT_LT(out.balance_duty, 0.0f);
}

TEST(BalanceController, PitchSetpointClampedTo8Deg) {
  BalanceController c(kGains);
  BalanceInputs in = upright();
  // Large measured velocity error (the setpoint itself is slew-limited).
  in.velocity_mps = -100.0f;
  EXPECT_NEAR(c.step(in, true, kDt).pitch_sp_rad, config::kMaxPitchSetpoint_rad, 1e-6f);
  in.velocity_mps = 100.0f;
  c.reset();
  EXPECT_NEAR(c.step(in, true, kDt).pitch_sp_rad, -config::kMaxPitchSetpoint_rad, 1e-6f);
}

TEST(BalanceController, OuterLoopOnlyUpdatesOnOuterTicks) {
  BalanceController c(kGains);
  BalanceInputs in = upright();
  in.velocity_sp_mps = 0.1f;
  EXPECT_EQ(c.step(in, false, kDt).pitch_sp_rad, 0.0f);
  const float sp = c.step(in, true, kDt).pitch_sp_rad;
  EXPECT_GT(sp, 0.0f);
  in.velocity_sp_mps = 0.0f;  // change not seen until the next outer tick
  EXPECT_EQ(c.step(in, false, kDt).pitch_sp_rad, sp);
}

TEST(BalanceController, SteerFollowsYawRateError) {
  BalanceController c(kGains);
  BalanceInputs in = upright();
  in.yaw_rate_sp_rad_s = 1.0f;
  EXPECT_NEAR(c.step(in, true, kDt).steer_duty, 0.1f, 1e-6f);
}

TEST(BalanceController, ResetClearsSetpointsAndIntegrators) {
  BalanceController c({{10.0f, 1.0f, 0.0f}, {0.5f, 1.0f, 0.0f}, {0.1f, 0.0f, 0.0f}});
  BalanceInputs in = upright();
  in.velocity_sp_mps = 0.2f;
  in.pitch_rad = 0.05f;
  for (int i = 0; i < 100; ++i) c.step(in, i % 5 == 0, kDt);
  c.reset();
  const auto out = c.step(upright(), false, kDt);
  EXPECT_EQ(out.pitch_sp_rad, 0.0f);
  EXPECT_FLOAT_EQ(out.balance_duty, 0.0f);
}

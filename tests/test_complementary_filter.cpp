#include <gtest/gtest.h>

#include <cmath>

#include "core/estimation/complementary_filter.hpp"
#include "synthetic_imu.hpp"

using core::estimation::ComplementaryFilter;
using core::math::deg_to_rad;
using synth::Sample;

namespace {
constexpr float kG = config::kGravity_mps2;

Sample still(float pitch_rad) { return {synth::gravity_accel(pitch_rad), {}, pitch_rad}; }
}  // namespace

TEST(ComplementaryFilter, SignConventionForwardLeanIsPositive) {
  // Leaning forward tips the sensor x axis down, so gravity's reaction projects negative on x.
  ComplementaryFilter cf;
  const auto e = cf.update({-0.2f * kG, 0.0f, 0.98f * kG}, {}, config::kControlDt_s);
  EXPECT_GT(e.angle_rad, 0.0f);
}

TEST(ComplementaryFilter, SeedsFromAccelOnFirstSample) {
  ComplementaryFilter cf;
  const auto e = cf.update(synth::gravity_accel(deg_to_rad(10.0f)), {}, config::kControlDt_s);
  EXPECT_NEAR(e.angle_rad, deg_to_rad(10.0f), 1e-5f);
}

TEST(ComplementaryFilter, ConvergesToStaticTilt) {
  ComplementaryFilter cf;
  cf.set_angle(0.0f);  // start 10 deg wrong
  float last = 0.0f;
  synth::run(
      cf, 6.0f * config::kCfTau_s, [](float) { return still(deg_to_rad(10.0f)); },
      [&](float, const Sample&, const auto& e) { last = e.angle_rad; });
  EXPECT_NEAR(last, deg_to_rad(10.0f), deg_to_rad(0.05f));  // 6 tau -> e^-6 of 10 deg
}

TEST(ComplementaryFilter, TracksConstantRate) {
  constexpr float kRate = 0.17f;  // ~10 deg/s
  ComplementaryFilter cf;
  const float rms = synth::rms_error(cf, 1.0f, 0.0f, [](float t) {
    const float p = -0.1f + kRate * t;
    return Sample{synth::gravity_accel(p), {0.0f, kRate, 0.0f}, p};
  });
  EXPECT_LT(rms, deg_to_rad(0.05f));
}

TEST(ComplementaryFilter, RateOutputIsGyroY) {
  ComplementaryFilter cf;
  cf.update(still(0.0f).accel_mps2, {}, config::kControlDt_s);
  EXPECT_FLOAT_EQ(cf.update(still(0.0f).accel_mps2, {0.3f, -1.25f, 0.7f}, 0.002f).rate_rad_s,
                  -1.25f);
}

TEST(ComplementaryFilter, UncorrectedGyroBiasGivesBoundedError) {
  // Steady-state error of a CF with gyro bias b is b * tau (here 0.02 * 0.5 = 0.01 rad).
  // Pure integration would have drifted 0.2 rad by t = 10 s.
  constexpr float kBias = 0.02f;
  ComplementaryFilter cf;
  float last = 0.0f;
  synth::run(
      cf, 10.0f, [](float) { return Sample{synth::gravity_accel(0.0f), {0, kBias, 0}, 0}; },
      [&](float, const Sample&, const auto& e) { last = e.angle_rad; });
  EXPECT_NEAR(last, kBias * config::kCfTau_s, 0.001f);
}

TEST(ComplementaryFilter, RejectsSensorNoise) {
  synth::Noise noise;
  const float pitch = deg_to_rad(5.0f);
  const auto noisy = [&](float) {
    return Sample{synth::add(synth::gravity_accel(pitch), noise.vec(0.3f)), noise.vec(0.01f),
                  pitch};
  };
  // Raw accel-only pitch error, for comparison.
  float raw_sq = 0.0f;
  for (int i = 0; i < 1000; ++i) {
    const float err = core::estimation::accel_pitch_rad(noisy(0.0f).accel_mps2) - pitch;
    raw_sq += err * err;
  }
  const float raw_rms = std::sqrt(raw_sq / 1000.0f);

  ComplementaryFilter cf;
  const float est_rms = synth::rms_error(cf, 6.0f, 1.0f, noisy);
  EXPECT_LT(est_rms, raw_rms / 5.0f) << "raw " << raw_rms << " est " << est_rms;
}

TEST(ComplementaryFilter, AccelGatingRejectsLinearAcceleration) {
  // Robot upright, base jolted at 1 g for 200 ms: |a| = 1.41 g, so the gate must trip.
  // (A 0.5 g jolt gives |a| = 1.12 g and is NOT caught by magnitude gating at 0.15 g.)
  auto lurch = [](float t) {
    Sample s = still(0.0f);
    if (t > 1.0f && t < 1.2f) s.accel_mps2[0] += 1.0f * kG;
    return s;
  };
  const auto max_err = [&](ComplementaryFilter cf) {
    float worst = 0.0f;
    synth::run(cf, 2.0f, lurch, [&](float, const Sample& s, const auto& e) {
      worst = std::max(worst, std::fabs(e.angle_rad - s.true_pitch_rad));
    });
    return worst;
  };
  EXPECT_LT(max_err(ComplementaryFilter{}), deg_to_rad(0.2f));
  // Control: with the gate effectively disabled the same input corrupts the estimate badly.
  EXPECT_GT(max_err(ComplementaryFilter({config::kCfTau_s, 100.0f})), deg_to_rad(3.0f));
}

TEST(ImuRemap, Rotated180AboutZRecoversBodyFrame) {
  // Chip mounted rotated 180 deg about z: sensor x,y are body -x,-y.
  constexpr core::math::Mat3 kRemap{{{-1, 0, 0}, {0, -1, 0}, {0, 0, 1}}};
  const auto body_accel = synth::gravity_accel(deg_to_rad(7.0f));
  const core::math::Vec3 sensor_accel{-body_accel[0], -body_accel[1], body_accel[2]};
  const auto remapped = core::math::mul(kRemap, sensor_accel);
  for (size_t i = 0; i < 3; ++i) EXPECT_FLOAT_EQ(remapped[i], body_accel[i]);
  // Default config is identity.
  EXPECT_EQ(core::math::mul(config::kImuToBody, body_accel), body_accel);
}

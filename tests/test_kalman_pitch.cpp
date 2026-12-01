#include <gtest/gtest.h>

#include <cmath>

#include "core/estimation/kalman_pitch.hpp"
#include "synthetic_imu.hpp"

using core::estimation::KalmanPitch;
using core::math::deg_to_rad;
using synth::Sample;

namespace {
constexpr float kG = config::kGravity_mps2;

Sample still(float pitch_rad, float gyro_bias = 0.0f) {
  return {synth::gravity_accel(pitch_rad), {0.0f, gyro_bias, 0.0f}, pitch_rad};
}
}  // namespace

TEST(KalmanPitch, SeedsFromAccelOnFirstSample) {
  KalmanPitch kf;
  const auto e = kf.update(synth::gravity_accel(deg_to_rad(-8.0f)), {}, config::kControlDt_s);
  EXPECT_NEAR(e.angle_rad, deg_to_rad(-8.0f), 1e-5f);
}

TEST(KalmanPitch, ConvergesToStaticTilt) {
  KalmanPitch kf;
  kf.set_angle(0.0f);
  float last = 0.0f;
  synth::run(
      kf, 3.0f, [](float) { return still(deg_to_rad(10.0f)); },
      [&](float, const Sample&, const auto& e) { last = e.angle_rad; });
  EXPECT_NEAR(last, deg_to_rad(10.0f), deg_to_rad(0.2f));
}

TEST(KalmanPitch, EstimatesGyroBias) {
  constexpr float kBias = 0.05f;  // ~2.9 deg/s residual bias, far above a good boot calibration
  KalmanPitch kf;
  float last_angle = 0.0f;
  float last_rate = 0.0f;
  synth::run(
      kf, 30.0f, [](float) { return still(deg_to_rad(5.0f), kBias); },
      [&](float, const Sample&, const auto& e) {
        last_angle = e.angle_rad;
        last_rate = e.rate_rad_s;
      });
  EXPECT_NEAR(kf.bias_rad_s(), kBias, 0.005f);
  EXPECT_NEAR(last_angle, deg_to_rad(5.0f), deg_to_rad(0.2f));
  EXPECT_NEAR(last_rate, 0.0f, 0.005f);  // rate output is bias-corrected
}

TEST(KalmanPitch, TracksConstantRate) {
  constexpr float kRate = 0.17f;
  KalmanPitch kf;
  const float rms = synth::rms_error(kf, 1.0f, 0.0f, [](float t) {
    const float p = -0.1f + kRate * t;
    return Sample{synth::gravity_accel(p), {0.0f, kRate, 0.0f}, p};
  });
  EXPECT_LT(rms, deg_to_rad(0.1f));
}

TEST(KalmanPitch, RejectsSensorNoise) {
  synth::Noise noise;
  const float pitch = deg_to_rad(5.0f);
  const auto noisy = [&](float) {
    return Sample{synth::add(synth::gravity_accel(pitch), noise.vec(0.3f)), noise.vec(0.01f),
                  pitch};
  };
  float raw_sq = 0.0f;
  for (int i = 0; i < 1000; ++i) {
    const float err = core::estimation::accel_pitch_rad(noisy(0.0f).accel_mps2) - pitch;
    raw_sq += err * err;
  }
  const float raw_rms = std::sqrt(raw_sq / 1000.0f);

  KalmanPitch kf;
  const float est_rms = synth::rms_error(kf, 6.0f, 1.0f, noisy);
  EXPECT_LT(est_rms, raw_rms / 3.0f) << "raw " << raw_rms << " est " << est_rms;
}

TEST(KalmanPitch, AccelGatingRejectsLinearAcceleration) {
  auto lurch = [](float t) {
    Sample s = still(0.0f);
    if (t > 1.0f && t < 1.2f) s.accel_mps2[0] += 1.0f * kG;
    return s;
  };
  const auto max_err = [&](KalmanPitch kf) {
    float worst = 0.0f;
    synth::run(kf, 2.0f, lurch, [&](float, const Sample& s, const auto& e) {
      worst = std::max(worst, std::fabs(e.angle_rad - s.true_pitch_rad));
    });
    return worst;
  };
  EXPECT_LT(max_err(KalmanPitch{}), deg_to_rad(0.2f));
  KalmanPitch::Params ungated;
  ungated.accel_gate_g = 100.0f;
  EXPECT_GT(max_err(KalmanPitch(ungated)), deg_to_rad(3.0f));
}

TEST(KalmanPitch, CovarianceStaysPositive) {
  synth::Noise noise;
  KalmanPitch kf;
  synth::run(kf, 20.0f, [&](float) {
    return Sample{synth::add(synth::gravity_accel(0.0f), noise.vec(0.3f)), noise.vec(0.01f), 0.0f};
  });
  EXPECT_GT(kf.angle_variance(), 0.0f);
  EXPECT_GT(kf.bias_variance(), 0.0f);
  EXPECT_TRUE(std::isfinite(kf.bias_rad_s()));
}

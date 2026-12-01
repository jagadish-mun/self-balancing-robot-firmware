#pragma once
// Synthetic IMU signals for estimator/calibration tests. Deterministic (fixed seed).
#include <cmath>
#include <random>

#include "config/robot_config.hpp"
#include "core/math/scalar.hpp"

namespace synth {

using core::math::Vec3;

// Specific force measured at rest with the given pitch (body frame of robot_config.hpp).
inline Vec3 gravity_accel(float pitch_rad) {
  const float g = config::kGravity_mps2;
  return {-g * std::sin(pitch_rad), 0.0f, g * std::cos(pitch_rad)};
}

struct Noise {
  std::mt19937 rng{42};
  std::normal_distribution<float> unit{0.0f, 1.0f};
  float operator()(float sigma) { return sigma * unit(rng); }
  Vec3 vec(float sigma) { return {(*this)(sigma), (*this)(sigma), (*this)(sigma)}; }
};

inline Vec3 add(const Vec3& a, const Vec3& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }

struct Sample {
  Vec3 accel_mps2;
  Vec3 gyro_rad_s;
  float true_pitch_rad;
};

// Runs `est` for `seconds` at the control rate. gen(t) -> Sample. on_step(t, sample, estimate).
template <class Est, class Gen, class OnStep>
void run(Est& est, float seconds, Gen&& gen, OnStep&& on_step) {
  const float dt = config::kControlDt_s;
  const int steps = static_cast<int>(seconds / dt);
  for (int i = 0; i < steps; ++i) {
    const float t = static_cast<float>(i) * dt;
    const Sample s = gen(t);
    on_step(t, s, est.update(s.accel_mps2, s.gyro_rad_s, dt));
  }
}

template <class Est, class Gen>
void run(Est& est, float seconds, Gen&& gen) {
  run(est, seconds, gen, [](float, const Sample&, const auto&) {});
}

// Root-mean-square of the estimate error over the window t >= from_s.
template <class Est, class Gen>
float rms_error(Est& est, float seconds, float from_s, Gen&& gen) {
  float sum_sq = 0.0f;
  int n = 0;
  run(est, seconds, gen, [&](float t, const Sample& s, const auto& e) {
    if (t < from_s) return;
    const float err = e.angle_rad - s.true_pitch_rad;
    sum_sq += err * err;
    ++n;
  });
  return std::sqrt(sum_sq / static_cast<float>(n));
}

}  // namespace synth

#pragma once
// Shared by both pitch estimators. Inputs are in the body frame of config/robot_config.hpp,
// with the calibrated gyro bias already subtracted.
#include <cmath>

#include "config/robot_config.hpp"
#include "core/math/scalar.hpp"

namespace core::estimation {

struct PitchEstimate {
  float angle_rad;
  float rate_rad_s;  // straight from the (bias-corrected) gyro, never a differentiated angle
};

// Pitch implied by gravity alone. Positive = leaning forward.
inline float accel_pitch_rad(const math::Vec3& accel_mps2) {
  const float ay = accel_mps2[1];
  const float az = accel_mps2[2];
  return std::atan2(-accel_mps2[0], std::sqrt(ay * ay + az * az));
}

// False when linear acceleration makes the accel a bad gravity reference (CLAUDE.md 7.1 gating).
inline bool accel_trustworthy(const math::Vec3& accel_mps2, float gate_g) {
  const float norm_mps2 = math::norm(accel_mps2);
  return std::fabs(norm_mps2 - config::kGravity_mps2) <= gate_g * config::kGravity_mps2;
}

}  // namespace core::estimation

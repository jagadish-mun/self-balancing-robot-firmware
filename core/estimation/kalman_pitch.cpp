#include "core/estimation/kalman_pitch.hpp"

namespace core::estimation {

void KalmanPitch::reset() {
  initialized_ = false;
  bias_rad_s_ = 0.0f;
}

void KalmanPitch::set_angle(float angle_rad) {
  angle_rad_ = angle_rad;
  // Angle known to measurement accuracy; bias unknown at the scale of a residual gyro bias.
  p00_ = params_.r_measure;
  p01_ = p10_ = 0.0f;
  p11_ = params_.q_bias;
  initialized_ = true;
}

PitchEstimate KalmanPitch::update(const math::Vec3& accel_mps2, const math::Vec3& gyro_rad_s,
                                  float dt_s) {
  if (!initialized_) {
    set_angle(accel_pitch_rad(accel_mps2));
    return {angle_rad_, gyro_rad_s[1] - bias_rad_s_};
  }

  // Predict: x = F x + B u, P = F P F' + Q, with F = [1 -dt; 0 1].
  const float rate_rad_s = gyro_rad_s[1] - bias_rad_s_;
  angle_rad_ += rate_rad_s * dt_s;
  p00_ += dt_s * (dt_s * p11_ - p01_ - p10_ + params_.q_angle);
  p01_ -= dt_s * p11_;
  p10_ -= dt_s * p11_;
  p11_ += params_.q_bias * dt_s;

  // Update with the accel angle, H = [1 0].
  if (accel_trustworthy(accel_mps2, params_.accel_gate_g)) {
    const float s = p00_ + params_.r_measure;
    const float k0 = p00_ / s;
    const float k1 = p10_ / s;
    const float innovation_rad = accel_pitch_rad(accel_mps2) - angle_rad_;
    angle_rad_ += k0 * innovation_rad;
    bias_rad_s_ += k1 * innovation_rad;

    const float p00 = p00_;
    const float p01 = p01_;
    p00_ -= k0 * p00;
    p01_ -= k0 * p01;
    p10_ -= k1 * p00;
    p11_ -= k1 * p01;
  }
  return {angle_rad_, gyro_rad_s[1] - bias_rad_s_};
}

}  // namespace core::estimation

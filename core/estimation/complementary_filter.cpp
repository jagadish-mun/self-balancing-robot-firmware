#include "core/estimation/complementary_filter.hpp"

namespace core::estimation {

PitchEstimate ComplementaryFilter::update(const math::Vec3& accel_mps2,
                                          const math::Vec3& gyro_rad_s, float dt_s) {
  const float rate_rad_s = gyro_rad_s[1];
  if (!initialized_) {
    // Boot calibration guarantees the robot is still here, so the accel angle is valid.
    set_angle(accel_pitch_rad(accel_mps2));
    return {angle_rad_, rate_rad_s};
  }

  const float predicted_rad = angle_rad_ + rate_rad_s * dt_s;
  if (accel_trustworthy(accel_mps2, params_.accel_gate_g)) {
    const float alpha = params_.tau_s / (params_.tau_s + dt_s);
    angle_rad_ = alpha * predicted_rad + (1.0f - alpha) * accel_pitch_rad(accel_mps2);
  } else {
    angle_rad_ = predicted_rad;  // gyro-only for this sample
  }
  return {angle_rad_, rate_rad_s};
}

}  // namespace core::estimation

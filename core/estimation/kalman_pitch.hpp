#pragma once
#include "config/robot_config.hpp"
#include "core/estimation/pitch_common.hpp"

namespace core::estimation {

// 2-state Kalman filter, state [angle_rad, gyro_bias_rad_s]. Gyro is the input, accel pitch the
// measurement. 2x2 math written out by hand. Same update() signature as ComplementaryFilter.
class KalmanPitch {
 public:
  struct Params {
    float q_angle = config::kKfQAngle;
    float q_bias = config::kKfQBias;
    float r_measure = config::kKfRMeasure;
    float accel_gate_g = config::kAccelGate_g;
  };

  KalmanPitch() = default;
  explicit KalmanPitch(const Params& params) : params_(params) {}

  PitchEstimate update(const math::Vec3& accel_mps2, const math::Vec3& gyro_rad_s, float dt_s);

  void reset();
  void set_angle(float angle_rad);
  [[nodiscard]] float bias_rad_s() const { return bias_rad_s_; }
  [[nodiscard]] float angle_variance() const { return p00_; }
  [[nodiscard]] float bias_variance() const { return p11_; }

 private:
  Params params_{};
  float angle_rad_ = 0.0f;
  float bias_rad_s_ = 0.0f;
  float p00_ = 0.0f, p01_ = 0.0f, p10_ = 0.0f, p11_ = 0.0f;
  bool initialized_ = false;
};

}  // namespace core::estimation

#pragma once
#include "config/robot_config.hpp"
#include "core/estimation/pitch_common.hpp"

namespace core::estimation {

// pitch = alpha * (pitch + gyro_y * dt) + (1 - alpha) * accel_pitch,  alpha = tau / (tau + dt).
// The accel term is skipped for samples that fail the gate.
class ComplementaryFilter {
 public:
  struct Params {
    float tau_s = config::kCfTau_s;
    float accel_gate_g = config::kAccelGate_g;
  };

  ComplementaryFilter() = default;
  explicit ComplementaryFilter(const Params& params) : params_(params) {}

  // First call after construction/reset() seeds the angle from the accel.
  PitchEstimate update(const math::Vec3& accel_mps2, const math::Vec3& gyro_rad_s, float dt_s);

  void reset() { initialized_ = false; }
  void set_angle(float angle_rad) {
    angle_rad_ = angle_rad;
    initialized_ = true;
  }

 private:
  Params params_{};
  float angle_rad_ = 0.0f;
  bool initialized_ = false;
};

}  // namespace core::estimation

#pragma once
// Planar wheeled inverted pendulum (CLAUDE.md section 10). Host-only plant model.
//
// Generalised coordinates: x = axle position (m), theta = body pitch (rad, + = leaning forward).
// Body CoM at (x + l sin(theta), r + l cos(theta)). Motor torque tau acts between body and
// wheels: +tau drives the wheels forward and pushes the body backward. Lagrange gives
//   (M + m + Iw/r^2) x''  + M l cos(theta) theta''  = tau/r + M l sin(theta) theta'^2 + F
//   M l cos(theta) x''    + (M l^2 + Ib) theta''    = -tau + M g l sin(theta) + F l cos(theta)
// with F a horizontal push at the CoM. No wheel slip. The body rests on the ground at +-90 deg.
//
// Motor (per side, inductance neglected): i = (V - Ke*G*w_rel)/R, tau_wheel = eta*G*Kt*i,
// with w_rel = x'/r - theta' (wheel speed relative to the body, which is what the encoder sees).
#include "config/robot_config.hpp"

namespace sim {

struct PendulumParams {
  float body_mass_kg = config::kBodyMass_kg;
  float wheel_mass_kg = config::kWheelMass_kg;
  float wheel_radius_m = config::kWheelRadius_m;
  float com_height_m = config::kComHeight_m;
  float body_inertia_kgm2 = config::kBodyInertia_kgm2;
  float wheel_inertia_kgm2 = 0.5f * config::kWheelMass_kg * config::kWheelRadius_m *
                             config::kWheelRadius_m;  // solid discs
  float kt_nm_per_a = config::kMotorKt_nm_per_a;
  float ke_v_s_per_rad = config::kMotorKe_v_s_per_rad;
  float resistance_ohm = config::kMotorResistance_ohm;
  float gear_ratio = config::kGearRatio;
  float gear_efficiency = config::kGearEfficiency;
  float bearing_friction_nm_s = 0.0005f;  // viscous, per side, on the relative wheel rotation
};

struct PendulumState {
  float wheel_pos_m = 0.0f;
  float wheel_vel_mps = 0.0f;
  float pitch_rad = 0.0f;
  float pitch_rate_rad_s = 0.0f;
};

struct PendulumInputs {
  float voltage_left_v = 0.0f;
  float voltage_right_v = 0.0f;
  float push_force_n = 0.0f;  // horizontal, at the body CoM, + = forward
};

struct PendulumAccel {
  float wheel_acc_mps2;
  float pitch_acc_rad_s2;
};

class PendulumModel {
 public:
  explicit PendulumModel(const PendulumParams& params = {}) : p_(params) {}

  void step_rk4(float dt_s, const PendulumInputs& u);
  [[nodiscard]] PendulumAccel accel(const PendulumState& s, const PendulumInputs& u) const;
  [[nodiscard]] float wheel_torque_nm(const PendulumState& s, const PendulumInputs& u) const;

  [[nodiscard]] const PendulumState& state() const { return s_; }
  void set_state(const PendulumState& s) { s_ = s; }
  // Wheel angle relative to the body (what a body-mounted encoder measures).
  [[nodiscard]] float wheel_rel_angle_rad() const {
    return s_.wheel_pos_m / p_.wheel_radius_m - s_.pitch_rad;
  }
  [[nodiscard]] const PendulumParams& params() const { return p_; }

 private:
  PendulumParams p_;
  PendulumState s_{};
};

}  // namespace sim

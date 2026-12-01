#include "sim/pendulum_model.hpp"

#include <cmath>

#include "core/math/scalar.hpp"

namespace sim {

namespace {
constexpr float kGroundPitch_rad = 0.5f * core::math::kPi;

struct Deriv {
  float dx, dv, dth, dw;
};

PendulumState add(const PendulumState& s, const Deriv& d, float h) {
  return {s.wheel_pos_m + h * d.dx, s.wheel_vel_mps + h * d.dv, s.pitch_rad + h * d.dth,
          s.pitch_rate_rad_s + h * d.dw};
}
}  // namespace

float PendulumModel::wheel_torque_nm(const PendulumState& s, const PendulumInputs& u) const {
  const float w_rel = s.wheel_vel_mps / p_.wheel_radius_m - s.pitch_rate_rad_s;
  const float w_motor = p_.gear_ratio * w_rel;
  const auto side = [&](float v) {
    const float current_a = (v - p_.ke_v_s_per_rad * w_motor) / p_.resistance_ohm;
    return p_.gear_efficiency * p_.gear_ratio * p_.kt_nm_per_a * current_a -
           p_.bearing_friction_nm_s * w_rel;
  };
  return side(u.voltage_left_v) + side(u.voltage_right_v);
}

PendulumAccel PendulumModel::accel(const PendulumState& s, const PendulumInputs& u) const {
  const float M = p_.body_mass_kg;
  const float l = p_.com_height_m;
  const float r = p_.wheel_radius_m;
  const float c = std::cos(s.pitch_rad);
  const float sn = std::sin(s.pitch_rad);
  const float tau = wheel_torque_nm(s, u);
  const float w = s.pitch_rate_rad_s;

  const float a11 = M + p_.wheel_mass_kg + p_.wheel_inertia_kgm2 / (r * r);
  const float a12 = M * l * c;
  const float a22 = M * l * l + p_.body_inertia_kgm2;
  const float b1 = tau / r + M * l * sn * w * w + u.push_force_n;
  const float b2 = -tau + M * config::kGravity_mps2 * l * sn + u.push_force_n * l * c;
  const float det = a11 * a22 - a12 * a12;  // > 0 always (Ib > 0)
  return {(b1 * a22 - a12 * b2) / det, (a11 * b2 - a12 * b1) / det};
}

void PendulumModel::step_rk4(float dt_s, const PendulumInputs& u) {
  const auto f = [&](const PendulumState& s) {
    const PendulumAccel a = accel(s, u);
    return Deriv{s.wheel_vel_mps, a.wheel_acc_mps2, s.pitch_rate_rad_s, a.pitch_acc_rad_s2};
  };
  const Deriv k1 = f(s_);
  const Deriv k2 = f(add(s_, k1, 0.5f * dt_s));
  const Deriv k3 = f(add(s_, k2, 0.5f * dt_s));
  const Deriv k4 = f(add(s_, k3, dt_s));
  const float h6 = dt_s / 6.0f;
  s_.wheel_pos_m += h6 * (k1.dx + 2.0f * k2.dx + 2.0f * k3.dx + k4.dx);
  s_.wheel_vel_mps += h6 * (k1.dv + 2.0f * k2.dv + 2.0f * k3.dv + k4.dv);
  s_.pitch_rad += h6 * (k1.dth + 2.0f * k2.dth + 2.0f * k3.dth + k4.dth);
  s_.pitch_rate_rad_s += h6 * (k1.dw + 2.0f * k2.dw + 2.0f * k3.dw + k4.dw);

  // Ground contact: the body lies on the floor, it does not rotate through it.
  if (std::fabs(s_.pitch_rad) >= kGroundPitch_rad) {
    s_.pitch_rad = std::copysign(kGroundPitch_rad, s_.pitch_rad);
    s_.pitch_rate_rad_s = 0.0f;
  }
}

}  // namespace sim

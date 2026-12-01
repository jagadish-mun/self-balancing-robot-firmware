#include "core/control/pid.hpp"

#include <algorithm>

namespace core::control {

float Pid::step(float setpoint, float measurement, float dt_s, float feedforward) {
  const float rate = primed_ ? (measurement - prev_measurement_) / dt_s : 0.0f;
  prev_measurement_ = measurement;
  return update(setpoint - measurement, rate, dt_s, feedforward);
}

float Pid::step_with_rate(float setpoint, float measurement, float measurement_rate, float dt_s,
                          float feedforward) {
  prev_measurement_ = measurement;
  return update(setpoint - measurement, measurement_rate, dt_s, feedforward);
}

float Pid::update(float error, float measurement_rate, float dt_s, float feedforward) {
  if (!primed_) {
    d_filter_.reset(measurement_rate);  // start the filter at the signal, not at zero
    primed_ = true;
  }
  const float rate_f =
      d_filter_.step(measurement_rate, math::lowpass_alpha(limits_.d_cutoff_hz, dt_s));

  const float p = gains_.kp * error;
  const float d = -gains_.kd * rate_f;  // on measurement: setpoint steps do not kick

  // Conditional integration: skip the update when it would push further into saturation.
  const float di = gains_.ki * error * dt_s;
  const float i_new = std::clamp(i_term_ + di, -limits_.i_limit, limits_.i_limit);
  const float u_unsat = p + i_new + d + feedforward;
  const bool winding_up =
      (u_unsat > limits_.out_max && di > 0.0f) || (u_unsat < limits_.out_min && di < 0.0f);
  if (!winding_up) i_term_ = i_new;

  last_error_ = error;
  return std::clamp(p + i_term_ + d + feedforward, limits_.out_min, limits_.out_max);
}

void Pid::set_gains(const PidGains& gains) {
  if (primed_) {
    const float rate_f = d_filter_.value();
    const float old_pd = gains_.kp * last_error_ - gains_.kd * rate_f;
    const float new_pd = gains.kp * last_error_ - gains.kd * rate_f;
    i_term_ = std::clamp(i_term_ + old_pd - new_pd, -limits_.i_limit, limits_.i_limit);
  }
  gains_ = gains;
}

void Pid::reset() {
  i_term_ = 0.0f;
  prev_measurement_ = 0.0f;
  last_error_ = 0.0f;
  d_filter_.reset();
  primed_ = false;
}

}  // namespace core::control

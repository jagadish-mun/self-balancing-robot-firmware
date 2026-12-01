#pragma once
// PID with derivative on measurement, filtered D, conditional-integration anti-windup,
// independent integral limit, bumpless gain changes and feed-forward (CLAUDE.md 7.2).
#include "core/math/scalar.hpp"

namespace core::control {

struct PidGains {
  float kp = 0.0f;
  float ki = 0.0f;  // per second
  float kd = 0.0f;  // seconds
};

struct PidLimits {
  float out_min;
  float out_max;
  float i_limit;      // |integral term| cap, in output units
  float d_cutoff_hz;  // derivative low-pass cutoff; <= 0 disables the filter
};

class Pid {
 public:
  Pid(const PidLimits& limits, const PidGains& gains) : limits_(limits), gains_(gains) {}

  // Derivative from the finite difference of the measurement (no derivative kick).
  float step(float setpoint, float measurement, float dt_s, float feedforward = 0.0f);

  // Derivative from an external rate of the measurement, e.g. the gyro rate for the angle loop.
  float step_with_rate(float setpoint, float measurement, float measurement_rate, float dt_s,
                       float feedforward = 0.0f);

  // Bumpless: the integrator absorbs the P/D change so the output does not jump.
  // Call only between steps; use core::sync::DoubleBuffer to hand gains across contexts.
  void set_gains(const PidGains& gains);
  void reset();

  [[nodiscard]] const PidGains& gains() const { return gains_; }
  [[nodiscard]] float integral() const { return i_term_; }

 private:
  float update(float error, float measurement_rate, float dt_s, float feedforward);

  PidLimits limits_;
  PidGains gains_;
  math::LowPass d_filter_;
  float i_term_ = 0.0f;  // stored in output units so ki changes are bumpless by construction
  float prev_measurement_ = 0.0f;
  float last_error_ = 0.0f;
  bool primed_ = false;
};

}  // namespace core::control

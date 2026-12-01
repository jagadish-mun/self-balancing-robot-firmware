#pragma once
// balance + steer -> left/right duty, with saturation priority, deadband and battery
// compensation (CLAUDE.md 7.3). Pure function.
#include "config/robot_config.hpp"

namespace core::control {

struct MixerParams {
  float deadband_duty = config::kMotorDeadband_duty;
  float battery_nominal_v = config::kBatteryNominal_v;
};

struct MotorDuty {
  float left;
  float right;
};

// 1. Balance has priority: steer is clipped to the headroom left by |balance|, so turning can
//    never steal the torque that keeps the robot upright.
// 2. Deadband: |d| -> deadband + (1 - deadband)|d| in the direction of the command (|d| < 1e-3
//    maps to exactly 0, so a zero command really stops the motor).
// 3. Battery: scale by V_nominal / V_measured (clamped to 0.5..2; no scaling if V <= 1 V, i.e.
//    the sense line is broken -- the fault monitor reports that separately).
// Output is always within [-1, 1].
MotorDuty mix(float balance_duty, float steer_duty, float battery_v, const MixerParams& p = {});

}  // namespace core::control

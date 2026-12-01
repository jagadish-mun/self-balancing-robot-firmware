#pragma once
// Cascaded balance controller (CLAUDE.md 7.3). Hardware-free.
//
//   velocity_sp -> [slew limit] -> [velocity PI @100 Hz] -> pitch_sp (clamped +-8 deg)
//   pitch_sp    -> [angle PD  @500 Hz, D from gyro] -> + back-EMF ff -> balance_duty
//   yaw_rate_sp -> [yaw P     @100 Hz] -> steer_duty
//
// SIGN CONVENTION (tested in sim): positive duty drives the wheels forward. Pitch > 0 is leaning
// forward, so the wheels must drive forward to catch it: balance_duty = +kp*(pitch - pitch_sp) +
// kd*rate, implemented as the negated output of a standard PID on (pitch_sp - pitch).
// To MOVE forward the robot must LEAN forward first: velocity_sp > velocity gives pitch_sp > 0.
// The velocity integral is the integral of velocity error, i.e. position: it gives position hold.
#include "config/robot_config.hpp"
#include "core/control/pid.hpp"
#include "core/math/scalar.hpp"

namespace core::control {

struct BalanceGains {
  PidGains angle;     // duty per rad, per rad*s, per rad/s
  PidGains velocity;  // rad of pitch setpoint per m/s, per m, per m/s^2
  PidGains yaw;       // differential duty per rad/s of yaw-rate error
  // Back-EMF feed-forward: duty per m/s of MEASURED (filtered) ground speed. Physical value is
  // G*Ke/(r*V_nominal) = config::kBackEmfDutyPerMps. Without it, the velocity integrator must
  // hold a pitch-setpoint offset to supply the cruising duty, and when the robot stops that stored
  // offset drives it backward until it unwinds. Measured speed, not setpoint: a setpoint
  // feed-forward would jerk the wheels forward on a step and tip the body backward.
  float velocity_ff = 0.0f;
};

struct BalanceInputs {
  float pitch_rad;         // level-offset corrected
  float pitch_rate_rad_s;  // bias-corrected gyro
  float velocity_mps;      // ground speed (only read on outer ticks)
  float yaw_rate_rad_s;
  float velocity_sp_mps;
  float yaw_rate_sp_rad_s;
};

struct BalanceOutput {
  float balance_duty;
  float steer_duty;
  float pitch_sp_rad;
  float velocity_filtered_mps;
};

class BalanceController {
 public:
  explicit BalanceController(const BalanceGains& gains);

  // Call every inner tick (dt_s = 2 ms). On outer ticks it also runs the velocity and yaw loops
  // with dt = dt_s * config::kOuterLoopDivider.
  BalanceOutput step(const BalanceInputs& in, bool outer_tick, float dt_s);

  void set_gains(const BalanceGains& gains);  // bumpless (see Pid::set_gains)
  void reset();                               // integrators, filters, setpoints

 private:
  Pid angle_;
  Pid velocity_;
  Pid yaw_;
  math::LowPass velocity_filter_;
  bool velocity_primed_ = false;
  float pitch_sp_rad_ = 0.0f;
  float steer_duty_ = 0.0f;
  float velocity_sp_ramped_mps_ = 0.0f;
  float velocity_ff_ = 0.0f;
};

}  // namespace core::control
